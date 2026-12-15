// Point3DAlg_Regist.cpp —— 配准算法层实现（纯函数，零 UI）。
// 底层 ICP 家族走 ShapelyAlg::CloudProcessor（已封装 PCL 配准），
// PCA 粗配准在此自行实现（PCL 无现成的 PCA 配准，1.9.1/1.15.1 同）。
//
// G2 / E1：对外全部是 extern "C" + POD；PCL / Eigen / std::string 只在本 TU 内部使用。

#include "Point3DAlg_Regist.h"

#include "Shapely3DCore.h"                             // 基础算子库（CloudProcessor）
#include "CommonAlg/include/CommonAlg_FileUtil.h"   // C ABI 文件读写

#include <pcl/common/transforms.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/ndt.h>
#include <pcl/registration/ia_ransac.h>
#include <pcl/features/fpfh.h>
#include <pcl/features/normal_3d.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/filters/voxel_grid.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;

// 异常兜底：禁止 C++ 异常跨 DLL；bad_alloc 单独映射 ALGO_ERR_MEM。
template <typename Fn>
int Protected(Fn fn)
{
    try {
        return fn();
    } catch (const std::bad_alloc&) {
        return ALGO_ERR_MEM;
    } catch (...) {
        return ALGO_ERR_EXCEPTION;
    }
}

// 单位阵
void SetIdentity(float T[16])
{
    for (int i = 0; i < 16; ++i)
        T[i] = 0.0f;
    T[0] = T[5] = T[10] = T[15] = 1.0f;
}

// 4x4 行主序 → Eigen（PCL 变换用）
Eigen::Matrix4f ToEigen(const float T[16])
{
    Eigen::Matrix4f m;
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            m(r, c) = T[r * 4 + c];
    return m;
}

void FromEigen(const Eigen::Matrix4f& m, float T[16])
{
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            T[r * 4 + c] = m(r, c);
}

// 轴号归一化：与日志显示保持一致（日志也用这个轴号）
int NormalizeAxis(int axis)
{
    if (axis < 0 || axis > 2)
        return 2;
    return axis;
}

// 绕单个世界轴的旋转矩阵（右手系，角度为度）
Eigen::Matrix4f RotationAxis(int axis, double angle_deg)
{
    const double a = angle_deg * kPi / 180.0;
    const double c = std::cos(a), s = std::sin(a);
    Eigen::Matrix4f m = Eigen::Matrix4f::Identity();
    switch (NormalizeAxis(axis)) {
    case 0:   // X
        m(1, 1) = (float)c; m(1, 2) = (float)-s;
        m(2, 1) = (float)s; m(2, 2) = (float)c;
        break;
    case 1:   // Y
        m(0, 0) = (float)c; m(0, 2) = (float)s;
        m(2, 0) = (float)-s; m(2, 2) = (float)c;
        break;
    default:  // Z
        m(0, 0) = (float)c; m(0, 1) = (float)-s;
        m(1, 0) = (float)s; m(1, 1) = (float)c;
        break;
    }
    return m;
}

void SetMessage(char* dst, size_t cap, const char* src)
{
    if (cap == 0)
        return;
    std::snprintf(dst, cap, "%s", src ? src : "");
}

// 把新变换写入 next 并更新迭代计数
void Commit(Point3DAlg_RegistStep& step, const Point3DAlg_RegistSession& s,
            const Eigen::Matrix4f& T, const char* what)
{
    step.next = s;
    FromEigen(T, step.next.transform);
    ++step.next.iteration;
    SetMessage(step.message, sizeof(step.message), what);
    step.fitness = -1.0;
    step.inlier_rmse = -1.0;
    step.improved = 0;
}

// C owning 点云 → PCL（本 TU 内部一次性拷贝；只读入参）
pcl::PointCloud<pcl::PointXYZ>::ConstPtr ToPcl(const Point3DAlg_PointCloud* c)
{
    if (!c || c->count <= 0 || !c->xyz)
        return nullptr;
    pcl::PointCloud<pcl::PointXYZ>::Ptr out(new pcl::PointCloud<pcl::PointXYZ>);
    out->resize((size_t)c->count);
    for (int32_t i = 0; i < c->count; ++i)
        (*out)[(size_t)i] = pcl::PointXYZ(c->xyz[i * 3], c->xyz[i * 3 + 1], c->xyz[i * 3 + 2]);
    out->width = (uint32_t)out->size();
    out->height = 1;
    return out;
}

// PCL → C owning 点云（malloc；调用方 Point3DAlg_FreeCloud 释放）
int FromPcl(const pcl::PointCloud<pcl::PointXYZ>& src, Point3DAlg_PointCloud* out)
{
    if (!out)
        return ALGO_ERR_NULL;
    out->xyz = nullptr;
    out->count = 0;
    if (src.empty())
        return ALGO_ERR_EMPTY;
    float* p = (float*)malloc(src.size() * 3 * sizeof(float));
    if (!p)
        return ALGO_ERR_MEM;
    for (size_t i = 0; i < src.size(); ++i) {
        p[i * 3]     = src[i].x;
        p[i * 3 + 1] = src[i].y;
        p[i * 3 + 2] = src[i].z;
    }
    out->xyz = p;
    out->count = (int32_t)src.size();
    return ALGO_OK;
}

// 用 kd-tree 统计对应点，算 fitness（局内点占比，0~1 越大越好）与 rmse。
void EvaluateFitness(const pcl::PointCloud<pcl::PointXYZ>& src,
                     const pcl::PointCloud<pcl::PointXYZ>& dst,
                     const Eigen::Matrix4f& T, double max_dist,
                     double& fitness, double& rmse)
{
    pcl::PointCloud<pcl::PointXYZ> aligned;
    pcl::transformPointCloud(src, aligned, T);

    pcl::KdTreeFLANN<pcl::PointXYZ> kdt;
    pcl::PointCloud<pcl::PointXYZ>::Ptr dstPtr(new pcl::PointCloud<pcl::PointXYZ>(dst));
    kdt.setInputCloud(dstPtr);

    std::vector<int> idx(1);
    std::vector<float> d2(1);
    int inliers = 0;
    double sum2 = 0.0;
    for (const auto& p : aligned.points) {
        if (kdt.nearestKSearch(p, 1, idx, d2) == 1 && std::sqrt(d2[0]) <= max_dist) {
            ++inliers;
            sum2 += d2[0];
        }
    }
    fitness = aligned.empty() ? 0.0 : (double)inliers / (double)aligned.size();
    rmse = inliers ? std::sqrt(sum2 / inliers) : -1.0;
}

// PCA 主轴粗配准：质心对齐 + 主轴对齐。
bool RunPca(const pcl::PointCloud<pcl::PointXYZ>& src,
            const pcl::PointCloud<pcl::PointXYZ>& dst,
            Eigen::Matrix4f& T_out, std::string& msg)
{
    if (src.size() < 10 || dst.size() < 10) {
        msg = "PCA 需要至少 10 个点";
        return false;
    }

    auto axes_of = [](const pcl::PointCloud<pcl::PointXYZ>& c, Eigen::Vector3f& centroid,
                      Eigen::Matrix3f& axes) {
        centroid = Eigen::Vector3f::Zero();
        for (const auto& p : c.points)
            centroid += Eigen::Vector3f(p.x, p.y, p.z);
        centroid /= (float)c.size();

        Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
        for (const auto& p : c.points) {
            const Eigen::Vector3f d = Eigen::Vector3f(p.x, p.y, p.z) - centroid;
            cov += d * d.transpose();
        }
        cov /= (float)c.size();

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
        axes.col(0) = es.eigenvectors().col(2);
        axes.col(1) = es.eigenvectors().col(1);
        axes.col(2) = es.eigenvectors().col(0);

        Eigen::Vector3f skew = Eigen::Vector3f::Zero();
        for (const auto& p : c.points) {
            const Eigen::Vector3f proj = axes.transpose() *
                (Eigen::Vector3f(p.x, p.y, p.z) - centroid);
            skew += proj.cwiseProduct(proj).cwiseProduct(proj);
        }
        for (int i = 0; i < 3; ++i)
            if (skew[i] < 0.0f)
                axes.col(i) = -axes.col(i);
    };

    Eigen::Vector3f cs, cd;
    Eigen::Matrix3f as, ad;
    axes_of(src, cs, as);
    axes_of(dst, cd, ad);

    const Eigen::Matrix3f R = ad * as.transpose();
    const Eigen::Vector3f t = cd - R * cs;

    T_out = Eigen::Matrix4f::Identity();
    T_out.block<3, 3>(0, 0) = R;
    T_out.block<3, 1>(0, 3) = t;
    msg = "PCA 主轴粗配准完成（无 fitness，请接 ICP 精修）";
    return true;
}

// FPFH + RANSAC（SAC-IA）
bool RunFpfhRansac(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& src,
                   const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& dst,
                   double max_dist,
                   Eigen::Matrix4f& T_out, double& fitness, double& rmse, std::string& msg)
{
    const float voxel = (float)std::max(max_dist * 0.5, 0.1);

    pcl::PointCloud<pcl::PointXYZ>::Ptr s_down(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr d_down(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setLeafSize(voxel, voxel, voxel);
    vg.setInputCloud(src); vg.filter(*s_down);
    vg.setInputCloud(dst); vg.filter(*d_down);

    if (s_down->size() < 20 || d_down->size() < 20) {
        msg = "FPFH 下采样后点数不足";
        return false;
    }

    auto normals_of = [voxel](const pcl::PointCloud<pcl::PointXYZ>::Ptr& c) {
        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
        ne.setInputCloud(c);
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        ne.setSearchMethod(tree);
        ne.setRadiusSearch(voxel * 5.0);
        pcl::PointCloud<pcl::Normal>::Ptr n(new pcl::PointCloud<pcl::Normal>);
        ne.compute(*n);
        return n;
    };
    auto fpfh_of = [voxel](const pcl::PointCloud<pcl::PointXYZ>::Ptr& c,
                           const pcl::PointCloud<pcl::Normal>::Ptr& n) {
        pcl::FPFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::FPFHSignature33> f;
        f.setInputCloud(c);
        f.setInputNormals(n);
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        f.setSearchMethod(tree);
        f.setRadiusSearch(voxel * 5.0);
        pcl::PointCloud<pcl::FPFHSignature33>::Ptr out(new pcl::PointCloud<pcl::FPFHSignature33>);
        f.compute(*out);
        return out;
    };

    auto ns = normals_of(s_down);
    auto nd = normals_of(d_down);
    auto fs = fpfh_of(s_down, ns);
    auto fd = fpfh_of(d_down, nd);

    pcl::SampleConsensusInitialAlignment<pcl::PointXYZ, pcl::PointXYZ, pcl::FPFHSignature33> sac;
    sac.setInputSource(s_down);
    sac.setSourceFeatures(fs);
    sac.setInputTarget(d_down);
    sac.setTargetFeatures(fd);
    sac.setMinSampleDistance((float)(max_dist * 0.5));
    sac.setMaxCorrespondenceDistance((float)(max_dist * 2.0));
    sac.setMaximumIterations(500);

    pcl::PointCloud<pcl::PointXYZ> aligned;
    sac.align(aligned);
    if (!sac.hasConverged()) {
        msg = "FPFH+RANSAC 未收敛（点云特征不足？）";
        return false;
    }
    T_out = sac.getFinalTransformation();
    fitness = sac.getFitnessScore(max_dist * 2.0);
    rmse = -1.0;
    msg = "FPFH+RANSAC 完成（建议接 ICP 精修）";
    return true;
}

// 全局特征配准（1.12.0，策略 10）：体素下采样 → 半径法线 → FPFH → SAC-IA。
// 全链路走 3DCore 门面（filterVoxelGrid / featureNormalEstimationRadius /
// featureFPFH / registFeatureMatching），不在此重复实现特征与采样一致性。
// 与策略 4 的差别：4 是旧的自建 PCL 流水线（KSearch/半径混用、不含退化拦截），
// 本策略用 Open3D Hybrid 语义的半径法线 + 门面的 NaN 特征拦截，且不使用
// s->transform 初值（纯全局粗配准，结果接 1/3/7 精修）。
bool RunGlobalFeature(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& src,
                      const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& dst,
                      double max_dist, Eigen::Matrix4f& T_out, std::string& msg)
{
    using CP = shapely::CloudProcessor<pcl::PointXYZ>;

    // 粗配准只关心大尺度结构：体素边长取对应距离的一半（与策略 4 同口径，
    // 下限 0.1 防极小阈值把点云降成个位数点）。
    const double voxel = std::max(max_dist * 0.5, 0.1);
    CP::CloudPtr s_down = CP::filterVoxelGrid(src, voxel);
    CP::CloudPtr d_down = CP::filterVoxelGrid(dst, voxel);
    if (!s_down || !d_down || s_down->size() < 20 || d_down->size() < 20) {
        msg = "全局配准下采样后点数不足";
        return false;
    }

    // 法线 / FPFH 半径：体素 × 5（点云平均间距的 5~10 倍是 Open3D/PCL 的典型取值）
    const double radius = voxel * 5.0;
    auto ns = CP::featureNormalEstimationRadius(s_down, radius, 30);
    auto nd = CP::featureNormalEstimationRadius(d_down, radius, 30);
    if (!ns || !nd) {
        msg = "全局配准法线估计失败";
        return false;
    }
    auto fs = CP::featureFPFH(s_down, ns, radius);
    auto fd = CP::featureFPFH(d_down, nd, radius);
    if (!fs || !fd) {
        msg = "全局配准 FPFH 特征退化（法线无效或点云过稀）";
        return false;
    }

    // 采样最小间距 = 体素；对应点阈值放宽到 max_dist × 3：粗配准阶段配准残差
    // 天然大于精配准阈值，收得太紧会拒掉正确候选。
    float T16[16];
    if (!CP::registFeatureMatching(s_down, d_down, fs, fd, voxel, max_dist * 3.0, T16)) {
        msg = "全局特征配准未收敛（特征区分度不足？）";
        return false;
    }
    T_out = ToEigen(T16);
    msg = "GlobalFeature 全局粗配准完成（建议接 ICP 精修）";
    return true;
}

} // namespace

extern "C" {

// =====================================================================
// 策略名 / 参数默认值 / 会话默认值
// =====================================================================

int Point3DAlg_RegistStrategyName(int strategy, char* buf, int32_t cap)
{
    if (!buf || cap <= 0)
        return ALGO_ERR_NULL;
    const char* name = "Unknown";
    switch (strategy) {
    case POINT3DALG_REGIST_ICP_P2P:     name = "ICP-PointToPoint"; break;
    case POINT3DALG_REGIST_ICP_P2PL:    name = "ICP-PointToPlane"; break;
    case POINT3DALG_REGIST_GICP:        name = "GICP"; break;
    case POINT3DALG_REGIST_FPFH_RANSAC: name = "FPFH+RANSAC"; break;
    case POINT3DALG_REGIST_NDT:         name = "NDT"; break;
    case POINT3DALG_REGIST_PCA:         name = "PCA-主轴粗配准"; break;
    case POINT3DALG_REGIST_MULTISCALE:  name = "MultiscaleICP-金字塔"; break;
    case POINT3DALG_REGIST_ICP_ROBUST_HUBER: name = "RobustICP-Huber"; break;
    case POINT3DALG_REGIST_ICP_ROBUST_TUKEY: name = "RobustICP-Tukey"; break;
    case POINT3DALG_REGIST_GLOBAL_FEATURE:   name = "GlobalFeature-全局粗配准"; break;
    default: break;
    }
    SetMessage(buf, (size_t)cap, name);
    return ALGO_OK;
}

int Point3DAlg_RegistSessionInit(Point3DAlg_RegistSession* out)
{
    if (!out)
        return ALGO_ERR_NULL;
    std::memset(out, 0, sizeof(*out));
    SetIdentity(out->transform);
    out->strategy = POINT3DALG_REGIST_ICP_P2P;
    out->iteration = 0;
    out->best_fitness = -1.0;
    out->best_rmse = -1.0;
    return ALGO_OK;
}

int Point3DAlg_RegistParamsInit(Point3DAlg_RegistParams* out)
{
    if (!out)
        return ALGO_ERR_NULL;
    std::memset(out, 0, sizeof(*out));
    out->max_correspondence_dist = 0.0;   // 0 = 按点云间距自适应
    out->max_iteration = 60;
    out->transform_epsilon = 1e-8;
    out->fitness_epsilon = 1e-6;
    return ALGO_OK;
}

// =====================================================================
// 手动微调
// =====================================================================

int Point3DAlg_RegistTranslate(const Point3DAlg_RegistSession* s,
                               double dx, double dy, double dz,
                               Point3DAlg_RegistStep* out)
{
    if (!s || !out)
        return ALGO_ERR_NULL;
    return Protected([&]() -> int {
        Eigen::Matrix4f d = Eigen::Matrix4f::Identity();
        d(0, 3) = (float)dx;
        d(1, 3) = (float)dy;
        d(2, 3) = (float)dz;

        Point3DAlg_RegistStep step;
        std::memset(&step, 0, sizeof(step));
        Commit(step, *s, d * ToEigen(s->transform), "");
        char buf[128];
        std::snprintf(buf, sizeof(buf), "平移 (%+.3f, %+.3f, %+.3f)", dx, dy, dz);
        SetMessage(step.message, sizeof(step.message), buf);
        *out = step;
        return ALGO_OK;
    });
}

int Point3DAlg_RegistRotate(const Point3DAlg_RegistSession* s, int axis, double angle_deg,
                            Point3DAlg_RegistStep* out)
{
    if (!s || !out)
        return ALGO_ERR_NULL;
    return Protected([&]() -> int {
        Point3DAlg_RegistStep step;
        std::memset(&step, 0, sizeof(step));
        Commit(step, *s, RotationAxis(axis, angle_deg) * ToEigen(s->transform), "");
        char buf[128];
        std::snprintf(buf, sizeof(buf), "绕 %c 旋转 %+.2f°", "XYZ"[NormalizeAxis(axis)], angle_deg);
        SetMessage(step.message, sizeof(step.message), buf);
        *out = step;
        return ALGO_OK;
    });
}

int Point3DAlg_RegistRotateAround(const Point3DAlg_RegistSession* s, const double pivot[3],
                                  int axis, double angle_deg,
                                  Point3DAlg_RegistStep* out)
{
    if (!s || !pivot || !out)
        return ALGO_ERR_NULL;
    return Protected([&]() -> int {
        // T = Translate(+pivot) · R · Translate(-pivot) · 当前变换
        Eigen::Matrix4f tp = Eigen::Matrix4f::Identity();
        tp(0, 3) = (float)pivot[0];
        tp(1, 3) = (float)pivot[1];
        tp(2, 3) = (float)pivot[2];
        Eigen::Matrix4f tn = Eigen::Matrix4f::Identity();
        tn(0, 3) = (float)-pivot[0];
        tn(1, 3) = (float)-pivot[1];
        tn(2, 3) = (float)-pivot[2];

        Point3DAlg_RegistStep step;
        std::memset(&step, 0, sizeof(step));
        Commit(step, *s, tp * RotationAxis(axis, angle_deg) * tn * ToEigen(s->transform), "");
        char buf[160];
        std::snprintf(buf, sizeof(buf), "绕 (%.2f,%.2f,%.2f) 的 %c 轴旋转 %+.2f°",
                     pivot[0], pivot[1], pivot[2],
                     "XYZ"[NormalizeAxis(axis)], angle_deg);
        SetMessage(step.message, sizeof(step.message), buf);
        *out = step;
        return ALGO_OK;
    });
}

int Point3DAlg_RegistReset(const Point3DAlg_RegistSession* s, Point3DAlg_RegistStep* out)
{
    if (!s || !out)
        return ALGO_ERR_NULL;
    Point3DAlg_RegistStep step;
    std::memset(&step, 0, sizeof(step));
    step.next = *s;
    SetIdentity(step.next.transform);
    step.next.iteration = 0;
    step.next.best_fitness = -1.0;
    step.next.best_rmse = -1.0;
    step.fitness = -1.0;
    step.inlier_rmse = -1.0;
    step.improved = 0;
    SetMessage(step.message, sizeof(step.message), "已复位为单位阵");
    *out = step;
    return ALGO_OK;
}

int Point3DAlg_RegistSetStrategy(const Point3DAlg_RegistSession* s, int strategy,
                                 Point3DAlg_RegistStep* out)
{
    if (!s || !out)
        return ALGO_ERR_NULL;
    Point3DAlg_RegistStep step;
    std::memset(&step, 0, sizeof(step));
    step.next = *s;
    step.next.strategy = strategy;
    step.fitness = -1.0;
    step.inlier_rmse = -1.0;
    step.improved = 0;
    char name[128];
    Point3DAlg_RegistStrategyName(strategy, name, (int32_t)sizeof(name));
    char buf[192];
    std::snprintf(buf, sizeof(buf), "策略切换为 %s", name);
    SetMessage(step.message, sizeof(step.message), buf);
    *out = step;
    return ALGO_OK;
}

// =====================================================================
// 配准（策略分派）
// =====================================================================

int Point3DAlg_RegistRun(const Point3DAlg_RegistSession* s,
                         const Point3DAlg_PointCloud* source,
                         const Point3DAlg_PointCloud* target,
                         const Point3DAlg_RegistParams* params,
                         Point3DAlg_RegistStep* out)
{
    if (!s || !source || !target || !params || !out)
        return ALGO_ERR_NULL;

    return Protected([&]() -> int {
        Point3DAlg_RegistStep step;
        std::memset(&step, 0, sizeof(step));
        step.next = *s;
        step.fitness = -1.0;
        step.inlier_rmse = -1.0;
        step.improved = 0;

        auto finish = [&](int rc) -> int {
            *out = step;
            return rc;
        };

        const pcl::PointCloud<pcl::PointXYZ>::ConstPtr src = ToPcl(source);
        const pcl::PointCloud<pcl::PointXYZ>::ConstPtr dst = ToPcl(target);
        if (!src || !dst) {
            SetMessage(step.message, sizeof(step.message), "点云为空，无法配准");
            return finish(ALGO_ERR_EMPTY);
        }

        // 自适应阈值：max_corr=0 时按目标点云间距 ×4
        double max_dist = params->max_correspondence_dist;
        if (max_dist <= 0.0) {
            double spacing = 1.0;
            if (Point3DAlg_RegistEstimateSpacing(target, &spacing) != ALGO_OK)
                spacing = 1.0;
            max_dist = std::min(std::max(spacing * 4.0, 0.05), 20.0);
        }

        const Eigen::Matrix4f init = ToEigen(s->transform);
        Eigen::Matrix4f T = init;
        double fitness = -1.0, rmse = -1.0;
        std::string msg;

        switch (s->strategy) {
        case POINT3DALG_REGIST_ICP_P2P: {
            float T16[16];
            std::memcpy(T16, s->transform, sizeof(T16));
            if (!shapely::CloudProcessor<pcl::PointXYZ>::registICP_PointToPoint(
                    src, dst, max_dist, T16, s->transform)) {
                msg = "ICP 点到点未收敛";
                break;
            }
            T = ToEigen(T16);
            msg = "ICP-PointToPoint";
            break;
        }
        case POINT3DALG_REGIST_ICP_P2PL: {
            pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
            ne.setInputCloud(dst);
            pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
            ne.setSearchMethod(tree);
            ne.setKSearch(20);
            pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
            ne.compute(*normals);

            float T16[16];
            std::memcpy(T16, s->transform, sizeof(T16));
            if (!shapely::CloudProcessor<pcl::PointXYZ>::registICP_PointToPlane(
                    src, dst, normals, max_dist, T16, s->transform)) {
                msg = "ICP 点到面未收敛";
                break;
            }
            T = ToEigen(T16);
            msg = "ICP-PointToPlane";

            double f = 0.0, r = 0.0;
            EvaluateFitness(*src, *dst, T, max_dist, f, r);
            if (f < 0.05) {
                float Tfall[16];
                std::memcpy(Tfall, s->transform, sizeof(Tfall));
                if (shapely::CloudProcessor<pcl::PointXYZ>::registICP_PointToPoint(
                        src, dst, max_dist, Tfall, s->transform)) {
                    T = ToEigen(Tfall);
                    msg = "ICP-PointToPlane 退化(平坦区奇异)，已回退点到点";
                }
            }
            break;
        }
        case POINT3DALG_REGIST_GICP: {
            pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
            gicp.setInputSource(src);
            gicp.setInputTarget(dst);
            gicp.setMaxCorrespondenceDistance(max_dist);
            gicp.setMaximumIterations(params->max_iteration);
            gicp.setTransformationEpsilon(params->transform_epsilon);
            gicp.setEuclideanFitnessEpsilon(params->fitness_epsilon);
            pcl::PointCloud<pcl::PointXYZ> aligned;
            gicp.align(aligned, init);
            if (!gicp.hasConverged()) {
                msg = "GICP 未收敛";
                break;
            }
            T = gicp.getFinalTransformation();
            msg = "GICP";
            break;
        }
        case POINT3DALG_REGIST_FPFH_RANSAC: {
            if (!RunFpfhRansac(src, dst, max_dist, T, fitness, rmse, msg)) {
                SetMessage(step.message, sizeof(step.message), msg.c_str());
                return finish(ALGO_ERR_EMPTY);
            }
            break;
        }
        case POINT3DALG_REGIST_NDT: {
            pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
            ndt.setInputSource(src);
            ndt.setInputTarget(dst);
            ndt.setResolution((float)std::max(max_dist, 1.0));
            ndt.setMaximumIterations(params->max_iteration);
            ndt.setTransformationEpsilon(params->transform_epsilon);
            pcl::PointCloud<pcl::PointXYZ> aligned;
            ndt.align(aligned, init);
            if (!ndt.hasConverged()) {
                msg = "NDT 未收敛";
                break;
            }
            T = ndt.getFinalTransformation();
            msg = "NDT";
            break;
        }
        case POINT3DALG_REGIST_PCA: {
            if (!RunPca(*src, *dst, T, msg)) {
                SetMessage(step.message, sizeof(step.message), msg.c_str());
                return finish(ALGO_ERR_EMPTY);
            }
            break;
        }
        case POINT3DALG_REGIST_MULTISCALE: {
            const std::vector<double> voxels = { max_dist * 2.0, max_dist * 0.8, max_dist * 0.3 };
            const std::vector<int> iters(3, std::max(params->max_iteration, 1));
            float T16[16];
            std::memcpy(T16, s->transform, sizeof(T16));
            if (!shapely::CloudProcessor<pcl::PointXYZ>::registMultiscaleICP(
                    src, dst, voxels, iters, 1.5, T16, s->transform)) {
                msg = "MultiscaleICP 未收敛";
                break;
            }
            T = ToEigen(T16);
            msg = "MultiscaleICP";
            break;
        }
        case POINT3DALG_REGIST_ICP_ROBUST_HUBER:
        case POINT3DALG_REGIST_ICP_ROBUST_TUKEY: {
            const int kernel = (s->strategy == POINT3DALG_REGIST_ICP_ROBUST_HUBER) ? 0 : 1;
            float T16[16];
            std::memcpy(T16, s->transform, sizeof(T16));
            // median_factor：复用 fitness_epsilon 通道无语义关联——按约定固定
            // 3.0（中位距离×3 截断），依赖 params->max_correspondence_dist 硬截断
            if (!shapely::CloudProcessor<pcl::PointXYZ>::registICPRobust(
                    src, dst, max_dist, kernel, 3.0, T16, s->transform,
                    params->max_iteration)) {
                msg = (kernel == 0) ? "稳健 ICP(Huber) 未收敛" : "稳健 ICP(Tukey) 未收敛";
                break;
            }
            T = ToEigen(T16);
            msg = (kernel == 0) ? "RobustICP-Huber" : "RobustICP-Tukey";
            break;
        }
        case POINT3DALG_REGIST_GLOBAL_FEATURE: {
            // 纯全局粗配准：不使用 s->transform 初值（大位姿未知场景），
            // 失败按 ALGO_ERR_EMPTY 报（与策略 4/6 的失败口径一致）
            if (!RunGlobalFeature(src, dst, max_dist, T, msg)) {
                SetMessage(step.message, sizeof(step.message), msg.c_str());
                return finish(ALGO_ERR_EMPTY);
            }
            fitness = -1.0;   // 下面统一用全量云 EvaluateFitness 评估
            rmse = -1.0;
            break;
        }
        default:
            SetMessage(step.message, sizeof(step.message), "未知策略");
            return finish(ALGO_ERR_PARAM);
        }

        // 变换有限性守卫：NaN 统一拦截
        if (!T.allFinite()) {
            char buf[192];
            std::snprintf(buf, sizeof(buf), "%s：变换含非有限值，判失败", msg.empty() ? "配准失败" : msg.c_str());
            SetMessage(step.message, sizeof(step.message), buf);
            return finish(ALGO_ERR_EMPTY);   // next 保持初值，不写入 NaN
        }

        if (fitness < 0.0)
            EvaluateFitness(*src, *dst, T, max_dist, fitness, rmse);

        step.fitness = fitness;
        step.inlier_rmse = rmse;

        char buf[192];
        if (rmse >= 0.0)
            std::snprintf(buf, sizeof(buf), "%s: fitness=%.4f rmse=%.4f", msg.c_str(), fitness, rmse);
        else
            std::snprintf(buf, sizeof(buf), "%s: fitness=%.4f", msg.c_str(), fitness);
        SetMessage(step.message, sizeof(step.message), buf);

        FromEigen(T, step.next.transform);
        ++step.next.iteration;
        if (fitness > step.next.best_fitness) {
            step.next.best_fitness = fitness;
            step.next.best_rmse = rmse;
            step.improved = 1;
        }
        return finish(ALGO_OK);
    });
}

// =====================================================================
// 工具函数
// =====================================================================

int Point3DAlg_RegistApplyTransform(const Point3DAlg_PointCloud* cloud,
                                    const float transform[16],
                                    Point3DAlg_PointCloud* out)
{
    if (!out)
        return ALGO_ERR_NULL;
    out->xyz = nullptr;
    out->count = 0;
    if (!cloud || !transform)
        return ALGO_ERR_NULL;
    return Protected([&]() -> int {
        const pcl::PointCloud<pcl::PointXYZ>::ConstPtr p = ToPcl(cloud);
        if (!p)
            return ALGO_ERR_EMPTY;
        pcl::PointCloud<pcl::PointXYZ> aligned;
        pcl::transformPointCloud(*p, aligned, ToEigen(transform));
        return FromPcl(aligned, out);
    });
}

int Point3DAlg_RegistIsIdentity(const float transform[16], double eps, int* out)
{
    if (!transform || !out)
        return ALGO_ERR_NULL;
    float I[16];
    SetIdentity(I);
    for (int i = 0; i < 16; ++i)
        if (std::fabs((double)transform[i] - (double)I[i]) > eps) {
            *out = 0;
            return ALGO_OK;
        }
    *out = 1;
    return ALGO_OK;
}

int Point3DAlg_RegistEstimateSpacing(const Point3DAlg_PointCloud* cloud, double* out)
{
    if (!out)
        return ALGO_ERR_NULL;
    *out = 1.0;
    if (!cloud)
        return ALGO_ERR_NULL;
    return Protected([&]() -> int {
        const pcl::PointCloud<pcl::PointXYZ>::ConstPtr p = ToPcl(cloud);
        if (!p || p->size() < 2)
            return ALGO_OK;   // 退化返回 1.0（沿用原语义）
        pcl::KdTreeFLANN<pcl::PointXYZ> kdt;
        kdt.setInputCloud(p);

        const size_t step = std::max<size_t>(1, p->size() / 2000);
        std::vector<float> dists;
        dists.reserve(p->size() / step + 1);
        std::vector<int> idx(2);
        std::vector<float> d2(2);
        for (size_t i = 0; i < p->size(); i += step) {
            if (kdt.nearestKSearch((*p)[i], 2, idx, d2) == 2 && d2[1] > 0.0f)
                dists.push_back(std::sqrt(d2[1]));
        }
        if (dists.empty())
            return ALGO_OK;
        std::nth_element(dists.begin(), dists.begin() + dists.size() / 2, dists.end());
        *out = (double)dists[dists.size() / 2];
        return ALGO_OK;
    });
}

// =====================================================================
// 变换文件读写
// =====================================================================

int Point3DAlg_RegistSaveTransform(const char* path, const float transform[16])
{
    if (!path || !path[0] || !transform)
        return ALGO_ERR_PARAM;
    char buf[1024];
    int n = 0;
    for (int r = 0; r < 4; ++r) {
        n += std::snprintf(buf + n, sizeof(buf) - (size_t)n, "%.8f %.8f %.8f %.8f\n",
                           transform[r * 4], transform[r * 4 + 1],
                           transform[r * 4 + 2], transform[r * 4 + 3]);
    }
    const int rc = CommonAlg_WriteFileBytes(path, buf, (int32_t)n);
    return rc == ALGO_OK ? ALGO_OK : ALGO_ERR_EMPTY;
}

int Point3DAlg_RegistSaveTransformFlat(const char* path, const float transform[16])
{
    if (!path || !path[0] || !transform)
        return ALGO_ERR_PARAM;
    char flat[512];
    if (Point3DAlg_RegistFormatFlat(transform, flat, (int32_t)sizeof(flat)) != ALGO_OK)
        return ALGO_ERR_PARAM;
    const size_t n = std::strlen(flat);
    flat[n] = '\n';
    flat[n + 1] = '\0';
    const int rc = CommonAlg_WriteFileBytes(path, flat, (int32_t)(n + 1));
    return rc == ALGO_OK ? ALGO_OK : ALGO_ERR_EMPTY;
}

int Point3DAlg_RegistFormatFlat(const float transform[16], char* buf, int32_t cap)
{
    if (!buf || cap <= 0 || !transform)
        return ALGO_ERR_NULL;
    size_t used = 0;
    char item[64];
    for (int i = 0; i < 16; ++i) {
        std::snprintf(item, sizeof(item), "%.6f", transform[i]);
        const size_t len = std::strlen(item);
        const size_t need = len + (i ? 1u : 0u) + 1u;   /* +1 = 结尾 NUL */
        if (used + need > (size_t)cap)
            return ALGO_ERR_PARAM;
        if (i)
            buf[used++] = ',';
        std::memcpy(buf + used, item, len);
        used += len;
    }
    buf[used] = '\0';
    return ALGO_OK;
}

int Point3DAlg_RegistParseTransformText(const char* text, float transform[16])
{
    if (!text || !text[0] || !transform)
        return ALGO_ERR_PARAM;

    // 把所有非数字字符视为分隔符（兼容 4x4 矩阵、逗号/空格扁平、带键名的整行）
    std::vector<double> vals;
    const char* p = text;
    while (*p && vals.size() < 16) {
        if (std::isdigit((unsigned char)*p) || *p == '-' || *p == '+' || *p == '.') {
            char* end = nullptr;
            const double v = std::strtod(p, &end);
            if (end != p) {
                vals.push_back(v);
                p = end;
                continue;
            }
        }
        ++p;
    }
    if (vals.size() != 16)
        return ALGO_ERR_PARAM;
    for (int i = 0; i < 16; ++i)
        transform[i] = (float)vals[(size_t)i];
    return ALGO_OK;
}

int Point3DAlg_RegistLoadTransform(const char* path, float transform[16])
{
    if (!path || !path[0] || !transform)
        return ALGO_ERR_PARAM;
    char* textBuf = nullptr;
    int32_t textLen = 0;
    if (CommonAlg_ReadFileAlloc(path, &textBuf, &textLen) != ALGO_OK)
        return ALGO_ERR_EMPTY;
    const int rc = Point3DAlg_RegistParseTransformText(textBuf ? textBuf : "", transform);
    CommonAlg_FreeString(textBuf);
    return rc;
}

} // extern "C"
