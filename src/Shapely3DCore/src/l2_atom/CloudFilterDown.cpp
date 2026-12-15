// [L2 原子 / G5 下沉] CloudFilter 的 PCL 直调算子实现载体。
// 来源：能力层 Point3DAlg_CloudOps.cpp 的 FilterCloud method 11/12/13（Q15）。
// 只搬代码不改参数：同一 PCL 对象、同一阈值口径，结果逐位一致（§6.2 / K9）。
// 成员声明在 CloudProcessorImpl.h；本 TU 只显式实例化新增成员，不重复实例化整类。
#include "CloudProcessorImpl.h"
#include "AlgoTypes.h"

#include <pcl/filters/conditional_removal.h>
#include <pcl/filters/median_filter.h>
#include <pcl/filters/grid_minimum.h>
#include <pcl/filters/local_maximum.h>
#include <pcl/filters/frustum_culling.h>
#include <pcl/filters/crop_hull.h>
#include <pcl/filters/model_outlier_removal.h>
#include <pcl/filters/fast_bilateral.h>
#include <pcl/filters/shadowpoints.h>
#include <pcl/filters/voxel_grid_occlusion_estimation.h>
#include <pcl/filters/morphological_filter.h>
#include <pcl/filters/project_inliers.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <vector>

namespace shapely {

// ---------------------------------------------------------------------------
// FilterCloud method 11：复合条件去除（PCL ConditionalRemoval）
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::filterConditionalRemoval(const CloudConstPtr& src, int op,
                                                         const double bounds[6], CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (!bounds || (op != 0 && op != 1))
        return ALGO_ERR_PARAM;

    // 与能力层同款校验：min 侧 = 有限值或 -HUGE_VAL，max 侧 = 有限值或 +HUGE_VAL。
    for (int a = 0; a < 3; ++a) {
        const double lo = bounds[(size_t)a * 2];
        const double hi = bounds[(size_t)a * 2 + 1];
        if (!(std::isfinite(lo) || lo == -HUGE_VAL))
            return ALGO_ERR_PARAM;
        if (!(std::isfinite(hi) || hi == HUGE_VAL))
            return ALGO_ERR_PARAM;
        if (std::isfinite(lo) && std::isfinite(hi) && lo > hi)
            return ALGO_ERR_PARAM;
    }

    // PCL 的 GT/LT 是严格比较；ε 补偿得到闭区间口径（见 api.h 表注）。
    const double kEps = 1e-6;
    typename pcl::ConditionBase<PointT>::Ptr cond;
    if (op == 0) {
        typename pcl::ConditionAnd<PointT>::Ptr c(new pcl::ConditionAnd<PointT>);
        cond = c;
    } else {
        typename pcl::ConditionOr<PointT>::Ptr c(new pcl::ConditionOr<PointT>);
        cond = c;
    }
    static const char* kFields[3] = { "x", "y", "z" };
    for (int a = 0; a < 3; ++a) {
        const double lo = bounds[(size_t)a * 2];
        const double hi = bounds[(size_t)a * 2 + 1];
        if (std::isfinite(lo))
            cond->addComparison(typename pcl::ComparisonBase<PointT>::Ptr(
                new pcl::FieldComparison<PointT>(kFields[a], pcl::ComparisonOps::GT, lo - kEps)));
        if (std::isfinite(hi))
            cond->addComparison(typename pcl::ComparisonBase<PointT>::Ptr(
                new pcl::FieldComparison<PointT>(kFields[a], pcl::ComparisonOps::LT, hi + kEps)));
    }

    pcl::ConditionalRemoval<PointT> f;
    f.setCondition(cond);
    f.setKeepOrganized(false);   // 无序输入：剔除即移除（非置 NaN 占位）
    f.setInputCloud(src);
    CloudPtr dst(new pcl::PointCloud<PointT>);
    f.filter(*dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// FilterCloud method 12：中值滤波（PCL MedianFilter）
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::filterMedianFilter(const CloudConstPtr& src, int window_size,
                                                   CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    int win = window_size;
    if (win < 3)
        return ALGO_ERR_PARAM;
    if (win % 2 == 0)
        ++win;   // 偶数自动 +1（与 api.h 表注口径一致）

    // applyFilter 要求有序点云（1.9.1/1.15.1 同，median_filter.hpp 的 isOrganized 检查）；
    // 按"1 列 × N 行"伪有序化呈递：
    // 窗口沿输入点序滑动，仅平滑 z（x/y 保持不变）；非有限中心点原样保留、
    // 非有限邻点不参与取中值。
    CloudPtr org(new pcl::PointCloud<PointT>(*src));
    org->width = 1;
    org->height = (uint32_t)org->size();
    org->is_dense = false;
    pcl::MedianFilter<PointT> f;
    f.setInputCloud(org);
    f.setWindowSize(win);
    CloudPtr dst(new pcl::PointCloud<PointT>);
    f.filter(*dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// FilterCloud method 13：格网最低点（PCL GridMinimum）
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::filterGridMinimum(const CloudConstPtr& src, double resolution,
                                                  CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (!(resolution > 0.0))
        return ALGO_ERR_PARAM;

    // 格网分辨率在构造时给定（PCL 无默认构造）；setResolution 与构造器同值。
    pcl::GridMinimum<PointT> f((float)resolution);
    f.setInputCloud(src);
    f.setResolution((float)resolution);
    CloudPtr dst(new pcl::PointCloud<PointT>);
    f.filter(*dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// 只显式实例化本 TU 新增的三个成员；其余成员的实例化留在 CloudProcessor.cpp。
template int CloudProcessorImpl<pcl::PointXYZ>::filterConditionalRemoval(
    const CloudConstPtr&, int, const double[6], CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterConditionalRemoval(
    const CloudConstPtr&, int, const double[6], CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterConditionalRemoval(
    const CloudConstPtr&, int, const double[6], CloudPtr&);

template int CloudProcessorImpl<pcl::PointXYZ>::filterMedianFilter(
    const CloudConstPtr&, int, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterMedianFilter(
    const CloudConstPtr&, int, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterMedianFilter(
    const CloudConstPtr&, int, CloudPtr&);

template int CloudProcessorImpl<pcl::PointXYZ>::filterGridMinimum(
    const CloudConstPtr&, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterGridMinimum(
    const CloudConstPtr&, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterGridMinimum(
    const CloudConstPtr&, double, CloudPtr&);

// ---------------------------------------------------------------------------
// 1.10.0 批次（Q16）：FilterCloud method 14~18 的 PCL 直调。
// 同 K9 口径：同一 PCL 对象、同一阈值，结果与直调逐位一致。
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// FilterCloud method 14：局部最高点剔除（PCL LocalMaximum）
// 语义：XY 投影半径圆柱邻域内 z 严格最大的点被**剔除**、其余保留（PCL
// negative_ 默认 false 的口径，类名即"剔除局部最大"）；孤立点（半径内
// 无邻居）保留。用于凸起顶点预剔除/减点。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::filterLocalMaximum(const CloudConstPtr& src, double radius,
                                                   CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (!(radius > 0.0))
        return ALGO_ERR_PARAM;

    pcl::LocalMaximum<PointT> f;
    f.setInputCloud(src);
    f.setRadius((float)radius);
    CloudPtr dst(new pcl::PointCloud<PointT>);
    f.filter(*dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// FilterCloud method 15：视锥裁剪（PCL FrustumCulling）
// pose 为 4x4 行主序相机位姿（相机 → 世界）；keep_inside=false 时
// setNegative 反选（保留视锥外点）。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::filterFrustumCulling(const CloudConstPtr& src,
                                                     const double pose[16],
                                                     double hfov, double vfov,
                                                     double near_d, double far_d,
                                                     bool keep_inside, CloudPtr& out)
{
    if (!src || !pose)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    // PCL setHorizontalFOV/setVerticalFOV 对 0<fov<180 之外的值抛 PCLException
    // ——入口先拦成参数错（否则会落到 -99 异常兜底）；near>=0（=0 时退化为
    // 四棱锥）、far>near 与 PCL setter 校验同口径。
    if (!(hfov > 0.0) || hfov >= 180.0 || !(vfov > 0.0) || vfov >= 180.0 ||
        !(near_d >= 0.0) || !(far_d > near_d))
        return ALGO_ERR_PARAM;
    for (int i = 0; i < 16; ++i)
        if (!std::isfinite(pose[i]))
            return ALGO_ERR_PARAM;

    Eigen::Matrix4f m;
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            m(r, c) = (float)pose[(size_t)r * 4 + (size_t)c];

    pcl::FrustumCulling<PointT> f;
    f.setInputCloud(src);
    f.setCameraPose(m);
    f.setHorizontalFOV((float)hfov);
    f.setVerticalFOV((float)vfov);
    f.setNearPlaneDistance((float)near_d);
    f.setFarPlaneDistance((float)far_d);
    if (!keep_inside)
        f.setNegative(true);
    CloudPtr dst(new pcl::PointCloud<PointT>);
    f.filter(*dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// FilterCloud method 16：任意多面体裁剪（PCL CropHull，dim=3）
// vertices/faces 构成闭合多面体（凸/凹均可）；keep_inside=false =
// setCropOutside(false) 反选（保留多面体外点）。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::filterCropHull(const CloudConstPtr& src,
                                               const std::vector<Point3d>& vertices,
                                               const std::vector<int>& faces,
                                               bool keep_inside, CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (vertices.size() < 4 || faces.size() < 3 || faces.size() % 3 != 0)
        return ALGO_ERR_PARAM;
    for (const Point3d& v : vertices)
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
            return ALGO_ERR_PARAM;
    for (int idx : faces)
        if (idx < 0 || idx >= (int)vertices.size())
            return ALGO_ERR_PARAM;

    // 顶点云（hull_cloud_ 引用的点集）
    CloudPtr hullCloud(new pcl::PointCloud<PointT>);
    hullCloud->resize(vertices.size());
    for (size_t i = 0; i < vertices.size(); ++i) {
        PointT p{};   // 值初始化（附加字段清零——PointXYZI/RGB 不能用 XYZ 赋值）
        p.x = (float)vertices[i].x;
        p.y = (float)vertices[i].y;
        p.z = (float)vertices[i].z;
        (*hullCloud)[i] = p;
    }
    hullCloud->width = (uint32_t)hullCloud->size();
    hullCloud->height = 1;
    hullCloud->is_dense = true;

    std::vector<pcl::Vertices> polys;
    polys.reserve(faces.size() / 3);
    for (size_t i = 0; i + 2 < faces.size(); i += 3) {
        pcl::Vertices poly;
        poly.vertices = { faces[i], faces[i + 1], faces[i + 2] };
        polys.push_back(std::move(poly));
    }

    pcl::CropHull<PointT> f;
    f.setInputCloud(src);
    f.setHullCloud(hullCloud);
    f.setHullIndices(polys);
    f.setDim(3);
    // PCL 语义：crop_outside=true 剔除盒外（保留盒内）= keep_inside；
    // crop_outside=false 剔除盒内（保留盒外）= !keep_inside。
    f.setCropOutside(keep_inside);
    CloudPtr dst(new pcl::PointCloud<PointT>);
    f.filter(*dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// FilterCloud method 17：模型离群剔除（PCL ModelOutlierRemoval）
// sac_model 仅开放 PCL initSACModel 支持**且无需法线**的 7 个模型（其余模型
// 或未处理、或需要 normals 云——SoA 容器传不了法线，PCL 会静默退化为"全点
// 直通"，语义错误）；coeffs 长度必须等于模型的 model_size_——PCL 的
// getDistancesToModel 校验失败后 distances 为空而 applyFilterIndices 仍按下
// 标访问 → 段错误（实测复现），必须入口先拦。
// ---------------------------------------------------------------------------
namespace {
// model 枚举 → 系数个数（与 PCL sac_model_*.h 的 model_size_ 逐一核对）
int sacModelCoeffCount(int model)
{
    switch (model) {
    case 0: return 4;    // SACMODEL_PLANE            a,b,c,d
    case 1: return 6;    // SACMODEL_LINE             线上点 + 方向
    case 2: return 3;    // SACMODEL_CIRCLE2D         圆心 + 半径
    case 4: return 4;    // SACMODEL_SPHERE           球心 + 半径
    case 8: return 6;    // SACMODEL_PARALLEL_LINE    线上点 + 方向
    case 9: return 4;    // SACMODEL_PERPENDICULAR_PLANE a,b,c,d
    case 15: return 4;   // SACMODEL_PARALLEL_PLANE   a,b,c,d
    default: return 0;   // 未开放（含需法线的 CYLINDER/CONE/NORMAL_* 等）——0 个系数非法，调用方据 0 判参数错
    }
}
} // namespace

template <typename PointT>
int CloudProcessorImpl<PointT>::filterModelOutlierRemoval(const CloudConstPtr& src,
                                                          int sac_model,
                                                          const std::vector<double>& coeffs,
                                                          double threshold, CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    const int needCoeffs = sacModelCoeffCount(sac_model);
    if (needCoeffs <= 0)
        return ALGO_ERR_PARAM;   // 未开放的模型枚举（含需法线/未实现族）
    if ((int)coeffs.size() != needCoeffs)
        return ALGO_ERR_PARAM;   // 系数个数与模型不符（PCL 该路径段错误，先拦）
    if (!(threshold > 0.0))
        return ALGO_ERR_PARAM;

    pcl::ModelCoefficients mc;
    mc.values.reserve(coeffs.size());
    for (double v : coeffs) {
        if (!std::isfinite(v))
            return ALGO_ERR_PARAM;
        mc.values.push_back((float)v);
    }

    pcl::ModelOutlierRemoval<PointT> f;
    f.setInputCloud(src);
    f.setModelType((pcl::SacModel)sac_model);
    f.setModelCoefficients(mc);
    f.setThreshold((float)threshold);
    CloudPtr dst(new pcl::PointCloud<PointT>);
    f.filter(*dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// FilterCloud method 18：快速双边滤波（PCL FastBilateralFilter）
// 硬性要求有序点云（isOrganized）——仿 method 12 中值滤波先例按
// "1 列 × N 行"伪有序化呈递，窗口沿输入点序推进。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::filterFastBilateral(const CloudConstPtr& src, double sigma_s,
                                                    double sigma_r, CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (!(sigma_s > 0.0) || !(sigma_r > 0.0))
        return ALGO_ERR_PARAM;

    // 伪有序化（与 filterMedianFilter 同口径）：1 列 × N 行，点序不变。
    CloudPtr org(new pcl::PointCloud<PointT>(*src));
    org->width = 1;
    org->height = (uint32_t)org->size();
    org->is_dense = src->is_dense;

    pcl::FastBilateralFilter<PointT> f;
    f.setInputCloud(org);
    f.setSigmaS((float)sigma_s);
    f.setSigmaR((float)sigma_r);
    CloudPtr dst(new pcl::PointCloud<PointT>);
    f.filter(*dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// FilterCloud method 19：阴影点去除（PCL ShadowPoints）
// 需法线——SoA 容器无法传，内部 KNN 自动估计（ReconstructSurface 先例）。
// 法线非有限的点直接剔除（与表面重建入口同一口径）。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::filterShadowPoints(const CloudConstPtr& src, double threshold,
                                                   int k, CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (!(threshold > 0.0) || k < 3)
        return ALGO_ERR_PARAM;

    typename pcl::PointCloud<pcl::Normal>::Ptr normals = featureNormalEstimation(src, k);
    if (!normals || normals->size() != src->size())
        return ALGO_ERR_EMPTY;

    pcl::ShadowPoints<PointT, pcl::Normal> f;
    f.setInputCloud(src);
    f.setNormals(normals);
    f.setThreshold((float)threshold);
    CloudPtr dst(new pcl::PointCloud<PointT>);
    f.filter(*dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// FilterCloud method 20：体素遮挡感知降采样（PCL VoxelGridOcclusionEstimation）
// 语义（实测 PCL 源码与直调验证）：occlusionEstimationAll 只遍历**自由体素**
// （getCentroidIndexAt==-1），判出的"被遮挡体素"必然无点——按它剔点恒为
// no-op。真正有意义的遮挡口径是反其道行之：对体素过滤云的每个质心点（=
// 占用体素），从传感器原点（未设置 = (0,0,0)，SoA 容器无 sensor_origin
// 通道，与 PCL 默认一致）做 ray traversal（occlusionEstimation 逐体素版），
// 射线中途被其他占用体素挡住（state=1）→ 该点被前景遮挡，剔除；直达
// （state=0）→ 可见，保留。即"只留各视线方向第一层表面点"。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::filterVoxelOcclusion(const CloudConstPtr& src, double leaf_size,
                                                     CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (!(leaf_size > 0.0))
        return ALGO_ERR_PARAM;

    pcl::VoxelGridOcclusionEstimation<PointT> vg;
    vg.setInputCloud(src);
    vg.setLeafSize((float)leaf_size, (float)leaf_size, (float)leaf_size);
    // 内部会 filter 出体素云并建格（initializeVoxelGrid 返回 void；
    // 失败路径由后续空云检查兜底）。
    vg.initializeVoxelGrid();

    // 体素过滤云为底（每点 = 一个占用体素的质心）。getFilteredPointCloud
    // 按值返回点云 → 移入 Ptr。
    CloudPtr voxelCloud(new pcl::PointCloud<PointT>(vg.getFilteredPointCloud()));
    if (!voxelCloud || voxelCloud->empty())
        return ALGO_ERR_EMPTY;

    // 逐点做射线可见性判定：从原点到该点所在体素，中途撞上其他占用体素
    // （state=1）→ 被前景遮挡，剔除；直达（state=0）→ 保留。
    CloudPtr dst(new pcl::PointCloud<PointT>);
    dst->reserve(voxelCloud->size());
    for (const auto& p : voxelCloud->points) {
        const Eigen::Vector3i ijk = vg.getGridCoordinates(p.x, p.y, p.z);
        int state = -1;
        if (vg.occlusionEstimation(state, ijk) != 0)
            return ALGO_ERR_EMPTY;   // 射线遍历失败（bounding box 不交等）
        if (state == 0)
            dst->push_back(p);
    }
    dst->width = (uint32_t)dst->size();
    dst->height = 1;
    dst->is_dense = voxelCloud->is_dense;
    if (dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// 只显式实例化本 TU 新增的成员；其余成员的实例化留在 CloudProcessor.cpp。
template int CloudProcessorImpl<pcl::PointXYZ>::filterConditionalRemoval(
    const CloudConstPtr&, int, const double[6], CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterConditionalRemoval(
    const CloudConstPtr&, int, const double[6], CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterConditionalRemoval(
    const CloudConstPtr&, int, const double[6], CloudPtr&);

template int CloudProcessorImpl<pcl::PointXYZ>::filterLocalMaximum(
    const CloudConstPtr&, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterLocalMaximum(
    const CloudConstPtr&, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterLocalMaximum(
    const CloudConstPtr&, double, CloudPtr&);

template int CloudProcessorImpl<pcl::PointXYZ>::filterFrustumCulling(
    const CloudConstPtr&, const double[16], double, double, double, double, bool, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterFrustumCulling(
    const CloudConstPtr&, const double[16], double, double, double, double, bool, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterFrustumCulling(
    const CloudConstPtr&, const double[16], double, double, double, double, bool, CloudPtr&);

template int CloudProcessorImpl<pcl::PointXYZ>::filterCropHull(
    const CloudConstPtr&, const std::vector<Point3d>&, const std::vector<int>&, bool, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterCropHull(
    const CloudConstPtr&, const std::vector<Point3d>&, const std::vector<int>&, bool, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterCropHull(
    const CloudConstPtr&, const std::vector<Point3d>&, const std::vector<int>&, bool, CloudPtr&);

template int CloudProcessorImpl<pcl::PointXYZ>::filterModelOutlierRemoval(
    const CloudConstPtr&, int, const std::vector<double>&, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterModelOutlierRemoval(
    const CloudConstPtr&, int, const std::vector<double>&, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterModelOutlierRemoval(
    const CloudConstPtr&, int, const std::vector<double>&, double, CloudPtr&);

// FastBilateralFilter 只对 XYZ/XYZRGB/XYZRGBA 预编译（pcl_filters.dll 导出表
// 实证）——PointXYZI 无符号，白名单实例化会在链接期报 LNK2001，故跳过 I。
template int CloudProcessorImpl<pcl::PointXYZ>::filterFastBilateral(
    const CloudConstPtr&, double, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterFastBilateral(
    const CloudConstPtr&, double, double, CloudPtr&);

template int CloudProcessorImpl<pcl::PointXYZ>::filterShadowPoints(
    const CloudConstPtr&, double, int, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterShadowPoints(
    const CloudConstPtr&, double, int, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterShadowPoints(
    const CloudConstPtr&, double, int, CloudPtr&);

template int CloudProcessorImpl<pcl::PointXYZ>::filterVoxelOcclusion(
    const CloudConstPtr&, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterVoxelOcclusion(
    const CloudConstPtr&, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterVoxelOcclusion(
    const CloudConstPtr&, double, CloudPtr&);

// ---------------------------------------------------------------------------
// FilterCloud method 21：点云形态学（PCL applyMorphologicalOperator）
// XY 分格（resolution 为格窗边长），对窗内 z 做最小/最大替换：
//   dilate = 窗内 z 最大、erode = 窗内 z 最小、open = 先 erode 后 dilate、
//   close = 先 dilate 后 erode。输出与输入点数/点序一致（原点保留，仅改 z）
//   ——背景抑制/载台剥离（PMF 底层基元，PMF 即 open 迭代 + 高度阈值）。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::filterMorphological(const CloudConstPtr& src, int op,
                                                    double resolution, CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (op < 0 || op > 3)
        return ALGO_ERR_PARAM;   // PCL MORPH_OPEN/CLOSE/DILATE/ERODE = 0..3
    if (!(resolution > 0.0))
        return ALGO_ERR_PARAM;

    CloudPtr dst(new pcl::PointCloud<PointT>);
    // PCL 该函数为 void 返回；格窗不覆盖（resolution 过小致 octree 空窗）时
    // 输出与输入相同——无失败路径，结果正确性由后续有限性检查兜底。
    pcl::applyMorphologicalOperator<PointT>(src, (float)resolution, op, *dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// FilterCloud method 22：任意 SAC 模型投影（PCL ProjectInliers）
// 与 filterModelOutlierRemoval 同布局先例：仅开放免法线模型 + 系数个数
// 精确匹配（PCL 长度不符时 isModelValid 失败 → projectPoints 空转 → 空结果，
// 与 method 17 同源风险，入口先拦）。copy_all_data=false：输出只含投影点
// （N 点进 N 点出，点数不变、顺序一致）。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::filterProjectModel(const CloudConstPtr& src, int sac_model,
                                                   const std::vector<double>& coeffs,
                                                   CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    const int needCoeffs = sacModelCoeffCount(sac_model);
    if (needCoeffs <= 0)
        return ALGO_ERR_PARAM;   // 未开放的模型枚举（含需法线/未实现族）
    if ((int)coeffs.size() != needCoeffs)
        return ALGO_ERR_PARAM;

    pcl::ModelCoefficients mc;
    mc.values.reserve(coeffs.size());
    for (double v : coeffs) {
        if (!std::isfinite(v))
            return ALGO_ERR_PARAM;
        mc.values.push_back((float)v);
    }

    pcl::ProjectInliers<PointT> f;
    f.setInputCloud(src);   // 缺此调用 → initCompute 报 "No input set"，输出 0 点
    f.setModelType(sac_model);
    f.setModelCoefficients(pcl::ModelCoefficientsConstPtr(new pcl::ModelCoefficients(mc)));
    f.setCopyAllData(false);   // 输出 = 全部点的投影（点数不变）
    CloudPtr dst(new pcl::PointCloud<PointT>);
    f.filter(*dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// 只显式实例化本 TU 新增的成员。
template int CloudProcessorImpl<pcl::PointXYZ>::filterMorphological(
    const CloudConstPtr&, int, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterMorphological(
    const CloudConstPtr&, int, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterMorphological(
    const CloudConstPtr&, int, double, CloudPtr&);

template int CloudProcessorImpl<pcl::PointXYZ>::filterProjectModel(
    const CloudConstPtr&, int, const std::vector<double>&, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::filterProjectModel(
    const CloudConstPtr&, int, const std::vector<double>&, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::filterProjectModel(
    const CloudConstPtr&, int, const std::vector<double>&, CloudPtr&);

} // namespace shapely
