// Point3DAlg_CloudOps.cpp
// 点云算子 C 封装（1.1.0 新增）：LoadCloud / SaveCloudEx / FilterCloud /
// ExtractCloud / TransformCloud。
// 1.2.0 追加（P1+P2 批次）：FitModel / SegmentCloud / KnnSearch /
// RadiusSearch / MeasureCloud / EstimateNormals / ComputeFeature /
// DetectKeypoints / ReconstructSurface / MeshOp / CloudToHeightMap /
// HeightMapToCloud / ThicknessMap + FreeClouds / FreeSearchResult /
// FreeMesh / FreeHeightMap。底层走 ShapelyAlg::CloudIO / CloudProcessor
// （点型固定 pcl::PointXYZ，显式实例化白名单），本层只做容器转换
// （SoA float 数组 ↔ pcl::PointCloud<pcl::PointXYZ>）与参数/错误码翻译。
// 两处经登记的组合管线（非新算法）：
//   * 表面重建（type 3~7）内部"KNN 估法线 + MST 朝向一致化"后再进底层
//     （§9.12 强制约束：Poisson 前必须统一法线朝向；SoA 容器无法传法线）；
//   * 凸包/凹包（type 0/1）直接调 PCL ConvexHull/ConcaveHull 取回面片
//     ——CloudProcessor 同名算子只回顶点云，无法满足 Mesh 出参契约。
//
// 依赖与守卫：本文件依赖 PCL 头与 ShapelyAlg（CloudProcessor 显式实例化），
// 由 CMakeLists.txt 按 PCL_FOUND 条件编入（与 tools/ 配准层同策略）——
// 无 PCL 构建时本文件不编译，上述符号不导出（见 Point3DAlg_api.h 守卫说明）。
//
// 错误码口径（本文件全部接口）：0 成功；-1 参数/空指针（含空点云输入）；
// -2 空结果/退化（含文件打不开/写失败）；-3 参数越界（method 枚举、params
// 数量与取值、索引越界）；-4 内存分配失败；-99 PCL 异常（C 边界兜底）。
// 与 params 布局表逐 method 的语义见 Point3DAlg_api.h 注释（权威口径）。

#include "include/Point3DAlg_api.h"

#include "CloudIO.h"        // Shapely3DCore L4
#include "CloudProcessor.h"  // Shapely3DCore 兼容聚合别名（弃用）

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/surface/convex_hull.h>
#include <pcl/surface/concave_hull.h>
// 1.7.0 缺陷修复：FitModel method 7/8/9 不再经 PCL SAC 直调（sac_segmentation/
// ransac/sac_model_stick 头已摘除），改为手写确定性搜索——PCA 精化需特征分解
// 1.8.0 追加：FitModel method 10 = ellipsoid 椭球拟合（全自研手写 RANSAC——
// PCL 无椭球模型（1.15.1 只有 SACMODEL_ELLIPSE3D 椭圆面，非椭球）：9 点最小样本二次方程 JacobiSVD 零空间求解 + 3x3 特征
// 分解取参 + Sampson 一阶近似内点，见 FitEllipsoidRansac 注；同样依赖 Eigen）
#include <Eigen/Dense>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace {

using CloudXYZ = pcl::PointCloud<pcl::PointXYZ>;
using CloudPtr = CloudXYZ::Ptr;
using CP = shapely::CloudProcessor<pcl::PointXYZ>;
using CIO = shapely::CloudIO<pcl::PointXYZ>;

// ---------------- G5 算法优化开关（A1 / A2 可独立回退）----------------
// ALG_G5_A1_SUBSAMPLE       = 1：FitPlaneConstrained 搜索阶段在 n > 20000 时
//                              固定种子子采样至 20000（A1，§7.3）。
// ALG_G5_A2_ADAPTIVE_TRIALS = 1：FitPlaneConstrained 按 200 次一块评估 T 并早停
//                              （A2，§7.3 / R-ALG3）。
// 两项彼此独立：可只关其一单独回归。外部构建机用
//   -DALG_G5_A1_SUBSAMPLE=0 / -DALG_G5_A2_ADAPTIVE_TRIALS=0
// 覆盖默认值（两个 #ifndef 保证默认开启、可单独关闭）。
#ifndef ALG_G5_A1_SUBSAMPLE
#define ALG_G5_A1_SUBSAMPLE 1
#endif
#ifndef ALG_G5_A2_ADAPTIVE_TRIALS
#define ALG_G5_A2_ADAPTIVE_TRIALS 1
#endif
static const int kG5SearchCap = 20000;      // A1：搜索总体上限（仅 n > 该值时抽样）
static const int kG5BlockSize = 200;        // A2：块大小，仅块末评估 T
static const double kG5Confidence = 0.01;   // A2：失败概率，T = ceil(log(0.01)/log(1-w^3))

// SoA float 数组 → PCL 点云（整段复制；NaN/Inf 原样保留）。
// G5 A3：reserve+push_back 改为 resize+直写；is_dense 在**同一次遍历**内按
// 有限性计算（原实现无条件 false）。每个点仍由 pcl::PointXYZ(x,y,z) 构造后
// 写入，坐标与填充字段口径与 push_back 路径完全一致（逐位一致）。
CloudPtr ToPcl(const Point3DAlg_PointCloud* in)
{
    CloudPtr c(new CloudXYZ);
    c->resize((size_t)in->count);            // A3：一次分配，避免逐点 push_back 扩容
    bool dense = true;                       // A3：同一遍历计算 is_dense
    for (int i = 0; i < in->count; ++i) {
        const float x = in->xyz[(size_t)i * 3 + 0];
        const float y = in->xyz[(size_t)i * 3 + 1];
        const float z = in->xyz[(size_t)i * 3 + 2];
        (*c)[(size_t)i] = pcl::PointXYZ(x, y, z);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
            dense = false;
    }
    c->width = (uint32_t)c->size();
    c->height = 1;
    c->is_dense = dense;                     // A3：原实现无条件 false
    return c;
}

// PCL 点云 → SoA float 数组（malloc；失败返回 -4，out 保持已清零状态）。
// 空云（n=0）直接输出 {NULL,0} 而非 malloc(0)：malloc(0) 是否返回非空指针
// 平台相关，若返回 NULL 会被误判成 -4——空段是 SegmentCloud"恒 2 段"契约的
// 合法输出，不能让内存分配的口癖影响它。
int FromPcl(const CloudPtr& cloud, Point3DAlg_PointCloud* out)
{
    const size_t n = cloud->size();
    if (n == 0) {
        out->xyz = nullptr;
        out->count = 0;
        return 0;
    }
    float* xyz = (float*)malloc(n * 3 * sizeof(float));
    if (!xyz)
        return -4;
    for (size_t i = 0; i < n; ++i) {
        xyz[i * 3 + 0] = (*cloud)[i].x;
        xyz[i * 3 + 1] = (*cloud)[i].y;
        xyz[i * 3 + 2] = (*cloud)[i].z;
    }
    out->xyz = xyz;
    out->count = (int)n;
    return 0;
}

// 出参容器统一"先清零再填充"（见 api.h 容器注释）
void ResetOut(Point3DAlg_PointCloud* out)
{
    out->xyz = nullptr;
    out->count = 0;
}

// 输入容器基础校验：-1 = 参数/空指针/空点云/in 与 out 同指针（出参清零会
// 破坏输入，禁止别名传入）
int CheckIn(const Point3DAlg_PointCloud* in, Point3DAlg_PointCloud* out)
{
    if (!in || !out || in == out || !in->xyz || in->count <= 0)
        return -1;
    ResetOut(out);
    return 0;
}

// params 取整数参数（四舍五入）；越界语义由调用方各自校验
int ParamInt(const double* p, int i)
{
    return (int)std::lround(p[i]);
}

// ---------------- 1.2.0 P1/P2 容器转换辅助 ----------------

// Mesh 出参统一"先清零再填充"（同 ResetOut 契约）
void ResetMesh(Point3DAlg_Mesh* m)
{
    m->vertices = nullptr;
    m->vertex_count = 0;
    m->faces = nullptr;
    m->face_count = 0;
}

// HeightMap 出参统一"先清零再填充"
void ResetHm(Point3DAlg_HeightMap* h)
{
    h->width = 0;
    h->height = 0;
    h->x0 = 0.0;
    h->y0 = 0.0;
    h->cell = 0.0;
    h->cells = nullptr;
    h->mask = nullptr;
    h->valid = 0;
}

// shapely::Mesh3d → C Mesh（double 顶点转 float；三角面摊平 3F）。
// 返回 0 成功；-4 malloc 失败（out 保持已清零状态）。
int MeshToC(const shapely::Mesh3d& mesh, Point3DAlg_Mesh* out)
{
    const size_t nv = mesh.vertices.size();
    const size_t nf = mesh.triangles.size();
    float* verts = (float*)malloc(nv * 3 * sizeof(float));
    int* faces = (int*)malloc(nf * 3 * sizeof(int));
    if ((!verts && nv > 0) || (!faces && nf > 0)) {
        free(verts);
        free(faces);
        return -4;
    }
    for (size_t i = 0; i < nv; ++i) {
        verts[i * 3 + 0] = (float)mesh.vertices[i].x;
        verts[i * 3 + 1] = (float)mesh.vertices[i].y;
        verts[i * 3 + 2] = (float)mesh.vertices[i].z;
    }
    for (size_t i = 0; i < nf; ++i) {
        faces[i * 3 + 0] = mesh.triangles[i][0];
        faces[i * 3 + 1] = mesh.triangles[i][1];
        faces[i * 3 + 2] = mesh.triangles[i][2];
    }
    out->vertices = verts;
    out->vertex_count = (int)nv;
    out->faces = faces;
    out->face_count = (int)nf;
    return 0;
}

// C Mesh（只读输入）→ shapely::Mesh3d（float 顶点转 double）。
// 无效网格（字段缺失/空）返回 valid=false 的空结构，由调用方决定错误码。
shapely::Mesh3d MeshFromC(const Point3DAlg_Mesh* in)
{
    shapely::Mesh3d out;
    if (!in || !in->vertices || in->vertex_count <= 0 ||
        !in->faces || in->face_count <= 0)
        return out;
    out.vertices.reserve((size_t)in->vertex_count);
    for (int i = 0; i < in->vertex_count; ++i)
        out.vertices.push_back(shapely::Point3d{ (double)in->vertices[(size_t)i * 3 + 0],
                                                 (double)in->vertices[(size_t)i * 3 + 1],
                                                 (double)in->vertices[(size_t)i * 3 + 2] });
    out.triangles.reserve((size_t)in->face_count);
    for (int i = 0; i < in->face_count; ++i)
        out.triangles.push_back({ in->faces[(size_t)i * 3 + 0],
                                  in->faces[(size_t)i * 3 + 1],
                                  in->faces[(size_t)i * 3 + 2] });
    out.valid = true;
    return out;
}

// shapely::HeightMap → C HeightMap（vector → malloc 副本）。
// 返回 0 成功；-4 malloc 失败（out 保持已清零状态）。
int HeightMapToC(const shapely::HeightMap& hm, Point3DAlg_HeightMap* out)
{
    const size_t n = (size_t)hm.width * (size_t)hm.height;
    float* cells = (float*)malloc(n * sizeof(float));
    unsigned char* mask = (unsigned char*)malloc(n);
    if (!cells || !mask) {
        free(cells);
        free(mask);
        return -4;
    }
    std::copy(hm.cells.begin(), hm.cells.end(), cells);
    std::copy(hm.mask.begin(), hm.mask.end(), mask);
    out->width = hm.width;
    out->height = hm.height;
    out->x0 = hm.x0;
    out->y0 = hm.y0;
    out->cell = hm.cell;
    out->cells = cells;
    out->mask = mask;
    out->valid = hm.valid ? 1 : 0;
    return 0;
}

// C HeightMap（只读输入）→ shapely::HeightMap（malloc 副本 → vector）。
// 结构不一致（字段缺失/宽高非法）返回 false。
bool HeightMapFromC(const Point3DAlg_HeightMap* in, shapely::HeightMap& out)
{
    if (!in || in->width <= 0 || in->height <= 0 || !in->cells || !in->mask)
        return false;
    const size_t n = (size_t)in->width * (size_t)in->height;
    out.width = in->width;
    out.height = in->height;
    out.x0 = in->x0;
    out.y0 = in->y0;
    out.cell = in->cell;
    out.cells.assign(in->cells, in->cells + n);
    out.mask.assign(in->mask, in->mask + n);
    out.valid = in->valid != 0;
    return true;
}

// 表面重建统一法线管线：KNN k=10 估计 + MST 朝向一致化（k=30）。
// §9.12 强制约束（Poisson 前必须统一法线朝向）；SoA 容器无法传法线，
// 固定口径。失败返回 nullptr（由调用方映射 -2）。
// 说明：输入含非有限点时，对应点的法线为 NaN（KdTree 对 NaN 查询点的
// 邻域结果未定义，含 NaN 邻居的协方差直接 NaN）——不在此剔除：底层重建
// 入口（makePointNormalCloud）会统一剔除 NaN/Inf/零长法线的点，有效占比
// <50% 时整体拒绝（valid=false → 本层 -2），不会静默产出坏网格。
pcl::PointCloud<pcl::Normal>::Ptr EstimateOrientedNormals(const CloudPtr& src)
{
    if (!src || src->empty())
        return nullptr;
    pcl::PointCloud<pcl::Normal>::Ptr normals = CP::featureNormalEstimation(src, 10);
    if (!normals || normals->size() != src->size())
        return nullptr;
    pcl::PointCloud<pcl::Normal>::Ptr oriented =
        CP::featureOrientNormalsConsistentTangentPlane(src, normals, 30);
    // MST 仅在输入为空/规模不符时返回 nullptr（此处已排除）——防御性回退用
    // 未定向法线继续（重建仍可进行，朝向可能局部翻转），不映射 -2
    return oriented ? oriented : normals;
}

// PCL 凸包/凹包 reconstruct(points, polygons) 结果 → shapely::Mesh3d
//（>3 顶点多边形扇形三角化，与 CloudProcessor::meshFromPolygonMesh 同口径）。
// 绕向外向化：qhhull 输出面绕向不保证一致（实测凸包 divergence 体积失真），
// 按"面法向背离顶点质心"统一翻转（凸包质心恒在内部，外向化数学上成立；
// 凹包为尽力口径）。属容器转换级修正，不引入新算法。
shapely::Mesh3d HullMeshFromResult(const pcl::PointCloud<pcl::PointXYZ>& pts,
                                   const std::vector<pcl::Vertices>& polys)
{
    shapely::Mesh3d out;
    out.vertices.reserve(pts.size());
    for (const pcl::PointXYZ& v : pts.points)
        out.vertices.push_back(shapely::Point3d{ (double)v.x, (double)v.y, (double)v.z });
    const int nv = (int)out.vertices.size();
    for (const pcl::Vertices& poly : polys) {
        if (poly.vertices.size() < 3)
            continue;
        bool ok = true;
        for (uint32_t idx : poly.vertices)
            if ((int)idx < 0 || (int)idx >= nv) {
                ok = false;
                break;
            }
        if (!ok)
            continue;
        for (size_t k = 1; k + 1 < poly.vertices.size(); ++k)
            out.triangles.push_back({ (int)poly.vertices[0],
                                      (int)poly.vertices[k],
                                      (int)poly.vertices[k + 1] });
    }
    out.valid = !out.vertices.empty() && !out.triangles.empty();
    if (out.valid) {
        // 顶点质心 → 每面按外向判定翻转绕向
        double gx = 0, gy = 0, gz = 0;
        for (const shapely::Point3d& v : out.vertices) {
            gx += v.x;
            gy += v.y;
            gz += v.z;
        }
        const double inv = 1.0 / (double)out.vertices.size();
        gx *= inv;
        gy *= inv;
        gz *= inv;
        for (std::array<int, 3>& t : out.triangles) {
            const shapely::Point3d& A = out.vertices[(size_t)t[0]];
            const shapely::Point3d& B = out.vertices[(size_t)t[1]];
            const shapely::Point3d& C = out.vertices[(size_t)t[2]];
            const double ax = B.x - A.x, ay = B.y - A.y, az = B.z - A.z;
            const double bx = C.x - A.x, by = C.y - A.y, bz = C.z - A.z;
            const double nx = ay * bz - az * by;
            const double ny = az * bx - ax * bz;
            const double nz = ax * by - ay * bx;
            const double fx = (A.x + B.x + C.x) / 3.0 - gx;
            const double fy = (A.y + B.y + C.y) / 3.0 - gy;
            const double fz = (A.z + B.z + C.z) / 3.0 - gz;
            if (nx * fx + ny * fy + nz * fz < 0.0)
                std::swap(t[1], t[2]);
        }
    }
    return out;
}

// 输入点云基础校验（无 PointCloud 出参的重载；出参指针另由各接口自检）
int CheckInOnly(const Point3DAlg_PointCloud* in)
{
    if (!in || !in->xyz || in->count <= 0)
        return -1;
    return 0;
}

// ---------------- 1.7.0 轴约束平面/线段拟合公共段（FitModel method 7/8/9） ----------------
//
// 1.7.0 缺陷修复（测试实测暴露，原 PCL 直调路径整体重写为手写确定性搜索）：
//   * method 7/8 原实现经 pcl::SACSegmentation（setAxis(+Z)+setEpsAngle(5°)）
//     直调，在含共线点对的云上产生**零法向退化模型**：网格采样抽到 3 个共线
//     点 → 法向候选 (0,0,0)；ParallelPlane 的 isModelValid 只校验 |axis·n|
//     （0 < sin(5°) 判"合法"，零法向不被拒绝），点到模型距离 |0·p+d|/0 → 0
//     → 全点命中 → 零候选内点计数必胜真解（实测混合云 140/140 全内点、
//     coeffs=[0,0,0,−0]），optimize 对全点 PCA 亦无法挽回 → FitPlaneConstrained。
//   * method 9 原实现经 SampleConsensusModelStick + RandomSampleConsensus
//     直调，其 isSampleGood 要求两采样点三坐标全不等——纯线段点云（全部
//     线内点）没有任何合法样本对，RANSAC 只能产出"线点×远点"垃圾段（实测
//     ~10 内点垃圾方向，真解 = 30 点 ±X 线）→ FitStickRansac 重写（函数名
//     保留 RANSAC 字样仅为 api.h 注释引用兼容，实现已非随机共识）。
// 两函数均沿用原非有限点剔除与原始行号映射口径（clean 行 j = 原始行
// global[j]，inlierIdx 相对 in->xyz）。轴固定 +Z、eps 固定 5°（1.7.0 简化
// 契约，任意轴待后续扩展）。

// method 7/8 公共段：轴向约束平面拟合（手写约束搜索，替代 PCL SAC 直调）。
//   1. 固定种子随机采样 3 点三元组 min(2000, C(n,3)) 次（穷举 C(n,3) 在中等
//      规模即爆量（n=200 已 ~1.3e6）——统一随机采样，三元组重复无害）；
//   2. 法向 n = (p2−p1)×(p3−p1) 归一；|n| < 1e-6 跳过（共线/重合——零法向
//      候选在此被天然拒绝，不复现 PCL 的退化路径）；
//   3. 约束校验（eps = 5°，弧度角口径同原 setEpsAngle）：
//        PARALLEL（法向 ⊥ 轴）     ：|n·axis| <= sin(5°)
//        PERPENDICULAR（法向 ∥ 轴）：|n·axis| >= cos(5°)
//   4. 评分：内点 = |n·p + d| <= threshold（d = −n·p1）的计数——RANSAC/MSAC/
//      LMEDS 三种 fit 统一内点计数评分（api.h 注明"手写搜索对三 fit 统一
//      计数评分"：精确数据下三者同解，fit 取值不影响结果）；
//   5. 最优候选 → 内点 PCA 精化（质心 + 协方差最小特征向量，Eigen 已有）→
//      按 d = −n·c 重算内点；法向符号任意（平面二义性）；精化后法向若越出
//      5° 容差（极端倾斜内点集）→ -2（同原 PCL 精化口径）。
// 复杂度 O(采样数·n)（≤2000·n 次点积，n=5000 时 ~1e7 量级），内存 O(n)。
// G5 A1/A2（§7.3，独立回退开关见文件头匿名 namespace）：
//   A1：仅 n > 20000 时把搜索总体固定种子子采样至 20000，试验次数不变，
//       最优模型对全量 n 分类一次；复杂度 O(2000·min(n,20000)+n)。
//       n <= 20000 时抽样总体与随机序列均不变（A2 关闭下逐位一致）。
//   A2：每 200 次为一块，块末按 T = min(2000, ceil(log(0.01)/log(1-w^3)))
//       判定早停；平局保持先到候选（R-ALG3）。
//   A1/A2 均关闭时本函数与 1.7.0 实现逐位一致。
// 返回 0 成功：coeffs = [nx,ny,nz,d]（与 PCL 平面系数同布局），inlierIdx =
// 局内点相对 in->xyz 的原始行号；-2 = 剔除后无点/点数 <3/无满足约束的候选/
// 精化退化/精化后无局内点。
int FitPlaneConstrained(const CloudPtr& src, bool perpendicular, double threshold,
                        std::vector<float>& coeffs, std::vector<int>& inlierIdx)
{
    return CP::fitPlaneConstrained(src, perpendicular, threshold, coeffs, inlierIdx);
}

// method 9 公共段：线段拟合（手写点对枚举/采样搜索；函数名保留 RANSAC 字样
// 仅为 api.h 注释引用兼容，实现已非随机共识，原 PCL 路径缺陷见本段头部注）。
//   1. 非有限点剔除（同 FitPlaneConstrained 口径）；
//   2. n <= 400：穷举全部 C(n,2) 点对；n > 400：固定种子随机采样 40000 对
//      （复杂度上限策略：穷举 O(n²) 随规模平方膨胀，400 点 ~8 万对封顶后转
//      固定对数采样——评分 O(对数·n) 有界，n=5000 时 ~2e8 次距离计算封顶）；
//   3. 每对：方向 = (p2−p1) 归一（重合点对跳过）；评分 = 到直线正交距离
//      <= threshold 的点数（点到线正交距离 |(p−p1)×dir|，端点截断不参与——
//      与原本层口径一致，见 api.h 支持度表；平方距离比较免 sqrt）；
//   4. 最优对 → 内点 PCA 精化（质心 + 协方差主特征向量）→ 按精化线以同一
//      正交距离口径重选内点 → 输出 [px,py,pz(质心), dx,dy,dz(单位方向)]
//      （布局同 line3D；PCL stick 系数第 7 值 line_width 本接口不输出）；
//   5. 内点 < 3 → -2（调用方转 -2）；方向退化（内点共点/PCA 退化）→ -2。
// 注：本搜索与 fit 取值无关（api.h 口径：仅 RANSAC，fit 1/2 回退且参数被
// 忽略——三种 fit 同结果，调用点无需传 fit）。
int FitStickRansac(const CloudPtr& src, double threshold,
                   std::vector<float>& coeffs, std::vector<int>& inlierIdx)
{
    return CP::fitStickRansac(src, threshold, coeffs, inlierIdx);
}

// method 10 公共段：椭球拟合（手写 RANSAC，1.8.0 自研——PCL 无椭球模型，
// 无底层包装可直调）。两阶段（固定种子，同 FitPlaneConstrained/FitStickRansac
// 先例；fit 取值无关——仅 RANSAC，fit 1/2 回退且参数被忽略）。
//   一般二次方程（系数含 2 的约定，与设计行/解码一一对应）：
//     F(x) = a·x² + b·y² + c·z² + 2f·yz + 2g·zx + 2h·xy
//            + 2p·x + 2q·y + 2r·z + d = 0
//   阶段 1 候选生成 + Sampson 内点评分：
//   1. 非有限点剔除（同 1.7.0 两先例口径），剔除后 <9 点 → -2（一般二次
//      曲面 10 系数，最小样本 9 点）；
//   2. 固定种子 mt19937 采样 9 个互异点为一组，组数 = min(2000, C(n,9))
//      （n <= 13 精确计算 C(n,9)，n >= 14 时 C(n,9) >= 2002 恒取 2000——
//      大 n 组合数直接展开会溢出；重复点会产生秩亏系统，与共面/共线同属
//      退化，故互异采样）；
//   3. 每组 9 点解 10 系数齐次线性系统：设计行 [x²,y²,z²,2yz,2zx,2xy,
//      2x,2y,2z,1]，JacobiSVD（double，ComputeFullV）取最小奇异右奇异
//      向量 V.col(9)（9x10 时第 10 个奇异值恒 0——V 末列即零空间方向）；
//      唯一性校验：sv[8] < 1e-10·sv[0] → 零空间维数 >= 2（9 点共面/共线/
//      重复）→ 解不唯一 → 跳过该组（"第二小奇异值"按含恒零位的 10 维
//      奇异谱计——9 行时 sv[8] 即列示最小值，>=10 行时 sv[9] 在精确拟合
//      时合法塌陷为 0、判据取第二小 sv[8]，两种行数下统一为 sv[8]）；
//   4. 二次矩阵 M = [[a,h,g],[h,b,f],[g,f,c]] 特征分解：正定即椭球候选；
//      负定整体取反（θ 与 −θ 同一曲面）；不定（取反后仍非正定——半虚轴/
//      圆柱/抛物面/双曲面/平面族）→ 非椭球候选跳过；
//   5. 中心 c = −M⁻¹·p_vec（p_vec = [p,q,r]）；k = F(c) = d − p·M⁻¹·p
//      （有真实表面点时恒 < 0）；M' = M/|k| → (x−c)ᵀM'(x−c) = 1 →
//      半轴_i = sqrt(1/λ_i(M'))（λ 升序 → 半轴降序，coeffs[3] 恒最长）；
//   6. 候选评分：逐点 Sampson 一阶近似距离 |F(p)|/||∇F(p)||（∇F =
//      2(Mx + p_vec)，与 (x−c)ᵀM'(x−c) − 1 形式正比缩放不变——点到椭球
//      面精确距离需解四次方程，内点判定统一用一阶近似口径，见 api.h 支持
//      度表），<= threshold 计内点；内点数最大者为最优候选（平局保持先到，
//      确定序；样本点自身残差恒 0 → 最优候选内点数 >= 9）。
//   阶段 2 精化：最优候选内点重解二次方程（同一设计行整体代数最小二乘 +
//      同一唯一性校验）→ 仍须为合法椭球 → 重算内点；迭代两轮，任一轮
//      求解退化/非椭球/内点减少 → 沿用上一轮结果。
//   输出 coeffs 12 值：[cx,cy,cz, a,b,c, rx,ry,rz, 保留×3]（[9..11] 恒 0）；
//      rx,ry,rz = 把 +Z 轴转到第一半轴方向（最长半轴，特征向量 col(0)）的
//      Rodrigues 旋转向量（右手系最小旋转 ω = unit(ez×v)·acos(ez·v)；
//      特征向量符号规范化为分量绝对值最大者取正——半轴方向是无向直线，
//      特征向量符号任意）。
//   全部候选退化（无正定候选）/最优候选仍退化（半轴 <= 0 或非有限等）→ -2。
int FitEllipsoidRansac(const CloudPtr& src, double threshold,
                       std::vector<float>& coeffs, std::vector<int>& inlierIdx)
{
    return CP::fitEllipsoidRansac(src, threshold, coeffs, inlierIdx);
}

// method 12 公共段：一般二次曲面拟合（1.12.0 新增，Families A）。
// 与 FitEllipsoidRansac 逐字共用内核（9 点最小样本二次方程 SVD 零空间 +
// Sampson 一阶近似距离评分 + 两轮内点 LS 精化），唯一差别是**不做椭球合法性
// 判定**——椭球/双曲面/抛物面/圆柱/圆锥/平面都属二次曲面族，全部为合法输出。
// 输出 coeffs 10 值 = θ 本体 [a,b,c,f,g,h,p,q,r,d]（‖θ‖=1），对应
//   a·x²+b·y²+c·z²+2f·yz+2g·zx+2h·xy+2p·x+2q·y+2r·z+d = 0
// θ 与 −θ 是同一曲面，符号不稳定（调用方比较时需容忍整体翻转）。
// 仅 RANSAC：fit 取值无关（fit 1/2 回退且参数被忽略，同 method 9/10 先例）。
// 返回 0 成功；-2 = 剔除后 <9 点 / 全部候选退化 / 精化后内点不足 9。
int FitQuadricSurface(const CloudPtr& src, double threshold,
                      std::vector<float>& coeffs, std::vector<int>& inlierIdx)
{
    return CP::fitQuadricSurface(src, threshold, coeffs, inlierIdx);
}

} // namespace

// =====================================================================
// 点云文件读写
// =====================================================================

// 加载点云文件（0=PCD 1=PLY 2=TXT；TXT 分隔符 NULL/空串 = 连续空白切分；
// 错误码 -1 参数/-2 打不开或格式错/-3 type 越界/-4 内存/-99，见 api.h 注）
int Point3DAlg_LoadCloud(const char* path, int type,
                         const char* delimiter,
                         Point3DAlg_PointCloud* out)
{
    if (!path || !path[0] || !out)
        return -1;
    ResetOut(out);
    if (type < 0 || type > 3)
        return -3;
    try {
        // TXT 分隔符：NULL/空串传 " "（CloudIO 语义 = 按连续空白切分）
        const std::string delim = (delimiter && delimiter[0]) ? std::string(delimiter)
                                                              : std::string(" ");
        CloudPtr cloud;
        switch (type) {
        case 0: cloud = CIO::ioLoadPCD(path); break;
        case 1: cloud = CIO::ioLoadPLY(path); break;
        case 2: cloud = CIO::ioLoadTXT(path, delim); break;
        default: cloud = CIO::ioLoadMesh(path); break;   // type=3：网格顶点转点云
        }
        if (!cloud || cloud->empty())
            return -2;   // 文件打不开/格式错误/无有效数据（CloudIO 统一 nullptr）
        const int rc = FromPcl(cloud, out);
        return (rc == 0) ? 0 : rc;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 保存点云文件（0=PCD 恒二进制 1=PLY（binary 生效）2=TXT 恒文本空格分隔；
// 错误码 -1 参数/空点云/-2 写失败/-3 type 越界/-99，见 api.h 注）
int Point3DAlg_SaveCloudEx(const char* path, int type,
                           const Point3DAlg_PointCloud* cloud,
                           int binary /*0=ASCII 1=二进制（仅 PLY 生效）*/)
{
    if (!path || !path[0] || !cloud)
        return -1;
    if (type < 0 || type > 2)
        return -3;
    if (!cloud->xyz || cloud->count <= 0)
        return -1;   // 空点云（与"参数错"同口径，见 api.h 注释）
    try {
        CloudPtr src = ToPcl(cloud);
        bool ok = false;
        switch (type) {
        case 0: ok = CIO::ioSavePCD(path, src); break;                    // 恒二进制
        case 1: ok = CIO::ioSavePLY(path, src, binary == 1); break;       // binary 仅 PLY 生效
        default: ok = CIO::ioSaveTXT(path, src, std::string(" ")); break; // 恒文本，空格分隔
        }
        return ok ? 0 : -2;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// =====================================================================
// 滤波与降采样（method/params 布局表见 api.h）
// =====================================================================

// 滤波/降采样 14 method（0=voxel 1=random 2=uniform 3=farthest 4=removeNonFinite
// 5=removeDuplicates 6=passThrough 7=statisticalOutlier 8=radiusOutlier
// 9=conditionalXYZ 10=approxVoxel 11=conditionalRemoval 12=medianFilter
// 13=gridMinimum；params 布局与取值范围以 api.h 表为准）
int Point3DAlg_FilterCloud(const Point3DAlg_PointCloud* in, int method,
                           const double* params, int param_count,
                           Point3DAlg_PointCloud* out)
{
    const int rcIn = CheckIn(in, out);
    if (rcIn != 0)
        return rcIn;
    const double* p = params;
    const int n = param_count;
    try {
        CloudPtr src = ToPcl(in);
        CloudPtr dst;
        switch (method) {
        case 0: {   // voxel：leaf（>0）+ 可选 min_points_per_voxel（>=0）
            if (!p || n < 1 || n > 2) return -3;
            if (!(p[0] > 0.0)) return -3;
            const int minPts = (n >= 2) ? ParamInt(p, 1) : 0;
            if (minPts < 0) return -3;
            dst = CP::filterVoxelGrid(src, p[0], minPts);
            break;
        }
        case 1: {   // random：sample_size（>0）+ 可选 seed（>=0）
            if (!p || n < 1 || n > 2) return -3;
            const int sample = ParamInt(p, 0);
            if (sample <= 0) return -3;
            unsigned int seed = 0u;
            if (n >= 2) {
                if (p[1] < 0.0) return -3;
                seed = (unsigned int)ParamInt(p, 1);
            }
            dst = CP::filterRandomSample(src, sample, seed);
            break;
        }
        case 2: {   // uniform：every_k（>0）
            if (!p || n != 1) return -3;
            const int everyK = ParamInt(p, 0);
            if (everyK <= 0) return -3;
            dst = CP::filterUniformSample(src, everyK);
            break;
        }
        case 3: {   // farthest：num_samples（>0）+ 可选 start_index（>=0）
            if (!p || n < 1 || n > 2) return -3;
            const int num = ParamInt(p, 0);
            if (num <= 0) return -3;
            const int start = (n >= 2) ? ParamInt(p, 1) : 0;
            if (start < 0) return -3;
            dst = CP::filterFarthestPointSample(src, num, start);
            break;
        }
        case 4:     // removeNonFinite：无参数
            if (n != 0) return -3;
            dst = CP::filterRemoveNonFinite(src);
            break;
        case 5: {   // removeDuplicates：可选 tolerance（>=0，默认 0）
            if (n < 0 || n > 1) return -3;
            const double tol = (n >= 1) ? p[0] : 0.0;
            if (!(tol >= 0.0)) return -3;
            dst = CP::filterRemoveDuplicates(src, tol);
            break;
        }
        case 6: {   // passThrough：field(0=x 1=y 2=z) + min + max（闭区间）
            if (!p || n != 3) return -3;
            const int field = ParamInt(p, 0);
            if (field < 0 || field > 2) return -3;
            if (p[1] > p[2]) return -3;
            static const char* kFields[3] = { "x", "y", "z" };
            dst = CP::filterPassThrough(src, kFields[field], p[1], p[2]);
            break;
        }
        case 7: {   // statisticalOutlier：mean_k（>=1）+ std_dev_mul（>=0）
            if (!p || n != 2) return -3;
            const int meanK = ParamInt(p, 0);
            if (meanK < 1) return -3;
            if (!(p[1] >= 0.0)) return -3;
            dst = CP::filterStatisticalOutlier(src, meanK, p[1]);
            break;
        }
        case 8: {   // radiusOutlier：radius（>0）+ min_neighbors（>=0）
            if (!p || n != 2) return -3;
            if (!(p[0] > 0.0)) return -3;
            const int minN = ParamInt(p, 1);
            if (minN < 0) return -3;
            dst = CP::filterRadiusOutlier(src, p[0], minN);
            break;
        }
        case 9: {   // conditionalXYZ：6 边界值（开区间；任一 min>max → -3）
            if (!p || n != 6) return -3;
            if (p[0] > p[1] || p[2] > p[3] || p[4] > p[5]) return -3;
            dst = CP::filterConditionalXYZ(src, p[0], p[1], p[2], p[3], p[4], p[5]);
            break;
        }
        case 10: {  // approxVoxel：近似体素降采样（1.3.0 新增；大点云快速，格点质心
                    // 与精确 voxel 可有微小偏差/格数相差 1~2%）
            if (!p || n < 1) return -3;
            if (!(p[0] > 0.0)) return -3;
            dst = CP::filterApproxVoxelGrid(src, p[0]);
            break;
        }
        case 11: {  // conditionalRemoval：复合条件去除（PCL 算法已下沉 3DCore，R11）
            if (!p || n != 7) return -3;
            const int op = ParamInt(p, 0);
            double bounds[6];
            for (int a = 0; a < 6; ++a)
                bounds[a] = p[1 + (size_t)a];
            const int rc = CP::filterConditionalRemoval(src, op, bounds, dst);
            if (rc != ALGO_OK) return rc;
            break;   // 汇聚到末尾 FromPcl(dst, out)，不得跳过输出转换
        }
        case 12: {  // medianFilter：中值滤波（PCL 算法已下沉 3DCore，R11）
            if (!p || n != 1) return -3;
            const int rc = CP::filterMedianFilter(src, ParamInt(p, 0), dst);
            if (rc != ALGO_OK) return rc;
            break;   // 汇聚到末尾 FromPcl(dst, out)，不得跳过输出转换
        }
        case 13: {  // gridMinimum：格网最低点（PCL 算法已下沉 3DCore，R11）
            if (!p || n != 1) return -3;
            const int rc = CP::filterGridMinimum(src, p[0], dst);
            if (rc != ALGO_OK) return rc;
            break;   // 汇聚到末尾 FromPcl(dst, out)，不得跳过输出转换
        }
        case 14: {  // localMaximum：局部最高点（1.10.0 新增，PCL 直调下沉 3DCore）
            if (!p || n != 1) return -3;
            const int rc = CP::filterLocalMaximum(src, p[0], dst);
            if (rc != ALGO_OK) return rc;
            break;
        }
        case 15: {  // frustumCulling：视锥裁剪（1.10.0 新增；pose16+hfov+vfov+near+far+可选 keep）
            if (!p || n < 20 || n > 21) return -3;
            for (int i = 0; i < 16; ++i)
                if (!std::isfinite(p[i])) return -3;
            double pose[16];
            for (int i = 0; i < 16; ++i)
                pose[i] = p[i];
            const bool keep = (n >= 21) ? (p[20] != 0.0) : true;
            const int rc = CP::filterFrustumCulling(src, pose, p[16], p[17], p[18], p[19],
                                                    keep, dst);
            if (rc != ALGO_OK) return rc;
            break;
        }
        case 16: {  // cropHull：任意多面体裁剪（1.10.0 新增；V+F+顶点+索引+可选 keep）
            if (!p || n < 2) return -3;
            const int nv = ParamInt(p, 0);
            const int nf = ParamInt(p, 1);
            if (nv < 4 || nf < 1) return -3;
            const long long need = 2 + 3LL * nv + 3LL * nf;
            if (n < need || n > need + 1) return -3;
            std::vector<shapely::Point3d> verts;
            verts.reserve((size_t)nv);
            for (int i = 0; i < nv; ++i) {
                const double* v = p + 2 + (size_t)i * 3;
                if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2]))
                    return -3;
                verts.push_back(shapely::Point3d{ v[0], v[1], v[2] });
            }
            std::vector<int> faces;
            faces.reserve((size_t)nf * 3);
            for (int i = 0; i < nf * 3; ++i) {
                const int idx = ParamInt(p, 2 + nv * 3 + i);
                if (idx < 0 || idx >= nv) return -3;
                faces.push_back(idx);
            }
            const bool keep = (n > need) ? (p[(size_t)need] != 0.0) : true;
            const int rc = CP::filterCropHull(src, verts, faces, keep, dst);
            if (rc != ALGO_OK) return rc;
            break;
        }
        case 17: {  // modelOutlierRemoval：按已知模型剔离群（1.10.0 新增；model+C 系数+阈值）
            if (!p || n < 3) return -3;
            const int model = ParamInt(p, 0);
            const int nc = ParamInt(p, 1);
            if (nc < 1 || n != 3 + nc) return -3;
            std::vector<double> coeffs;
            coeffs.reserve((size_t)nc);
            for (int i = 0; i < nc; ++i) {
                if (!std::isfinite(p[2 + (size_t)i])) return -3;
                coeffs.push_back(p[2 + (size_t)i]);
            }
            if (!(p[2 + (size_t)nc] > 0.0)) return -3;
            const int rc = CP::filterModelOutlierRemoval(src, model, coeffs,
                                                         p[2 + (size_t)nc], dst);
            if (rc != ALGO_OK) return rc;
            break;
        }
        case 18: {  // fastBilateral：快速双边平滑（1.10.0 新增；sigma_s + sigma_r）
            if (!p || n != 2) return -3;
            const int rc = CP::filterFastBilateral(src, p[0], p[1], dst);
            if (rc != ALGO_OK) return rc;
            break;
        }
        case 19: {  // shadowPoints：阴影点去除（1.10.0 新增；threshold + k，法线内部估计）
            if (!p || n != 2) return -3;
            const int k = ParamInt(p, 1);
            if (k < 3) return -3;
            const int rc = CP::filterShadowPoints(src, p[0], k, dst);
            if (rc != ALGO_OK) return rc;
            break;
        }
        case 20: {  // voxelOcclusion：体素遮挡感知降采样（1.10.0 新增；leaf_size）
            if (!p || n != 1) return -3;
            const int rc = CP::filterVoxelOcclusion(src, p[0], dst);
            if (rc != ALGO_OK) return rc;
            break;
        }
        case 21: {  // morphological：点云形态学（1.11.0 新增；op + resolution）
            if (!p || n != 2) return -3;
            const int op = ParamInt(p, 0);
            if (op < 0 || op > 3) return -3;
            const int rc = CP::filterMorphological(src, op, p[1], dst);
            if (rc != ALGO_OK) return rc;
            break;
        }
        case 22: {  // projectModel：任意 SAC 模型投影（1.11.0 新增；model+C 系数）
            if (!p || n < 3) return -3;
            const int model = ParamInt(p, 0);
            const int nc = ParamInt(p, 1);
            if (nc < 1 || n != 2 + nc) return -3;
            std::vector<double> coeffs;
            coeffs.reserve((size_t)nc);
            for (int i = 0; i < nc; ++i) {
                if (!std::isfinite(p[2 + (size_t)i])) return -3;
                coeffs.push_back(p[2 + (size_t)i]);
            }
            const int rc = CP::filterProjectModel(src, model, coeffs, dst);
            if (rc != ALGO_OK) return rc;
            break;
        }

        default:
            return -3;
        }
        if (!dst || dst->empty())
            return -2;   // 滤波后 0 点（全部被剔除）
        const int rc = FromPcl(dst, out);
        return (rc == 0) ? 0 : rc;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// =====================================================================
// 提取与裁剪（method/indices/params 布局表见 api.h）
// =====================================================================

// 校验索引数组全部落在 [0, count)：-3 = 越界
static int CheckIndices(const int* indices, int indices_count, int count)
{
    for (int i = 0; i < indices_count; ++i)
        if (indices[i] < 0 || indices[i] >= count)
            return -3;
    return 0;
}

// 提取/裁剪 7 method（0=byIndices 1=byIndicesInverted 2=cropBox 3=cropOBB
// 4=cropPolygonROI 5=polygonalPrism 6=boundaryPoints；indices/params 布局以 api.h 表为准）
int Point3DAlg_ExtractCloud(const Point3DAlg_PointCloud* in, int method,
                            const int* indices, int indices_count,
                            const double* params, int param_count,
                            Point3DAlg_PointCloud* out)
{
    const int rcIn = CheckIn(in, out);
    if (rcIn != 0)
        return rcIn;
    const double* p = params;
    const int n = param_count;
    try {
        CloudPtr src = ToPcl(in);
        CloudPtr dst;
        switch (method) {
        case 0: {   // byIndices：索引必填
            if (!indices || indices_count <= 0)
                return -1;
            const int rcIdx = CheckIndices(indices, indices_count, in->count);
            if (rcIdx != 0)
                return rcIdx;
            dst = CP::extractByIndices(src,
                                       std::vector<int>(indices, indices + indices_count));
            break;
        }
        case 1: {   // byIndicesInverted：索引可选（空 = 保留全部的副本）
            if (indices && indices_count > 0) {
                const int rcIdx = CheckIndices(indices, indices_count, in->count);
                if (rcIdx != 0)
                    return rcIdx;
                dst = CP::extractByIndicesInverted(
                    src, std::vector<int>(indices, indices + indices_count));
            } else {
                dst.reset(new CloudXYZ(*src));
            }
            break;
        }
        case 2: {   // cropBox：min/max 闭区间（任一 min>max → -3）
            if (!p || n != 6) return -3;
            if (p[0] > p[3] || p[1] > p[4] || p[2] > p[5]) return -3;
            const float minCorner[3] = { (float)p[0], (float)p[1], (float)p[2] };
            const float maxCorner[3] = { (float)p[3], (float)p[4], (float)p[5] };
            dst = CP::extractCropBox(src, minCorner, maxCorner);
            break;
        }
        case 3: {   // cropOBB：center3 + extents3(半长) + rotation9(行主序) + 可选 invert
            if (!p || n < 15 || n > 16) return -3;
            if (!(p[3] > 0.0) || !(p[4] > 0.0) || !(p[5] > 0.0)) return -3;
            const bool invert = (n >= 16) ? (p[15] != 0.0) : false;
            shapely::OBB3d box;
            box.center = shapely::Point3d{ p[0], p[1], p[2] };
            box.extents[0] = p[3];
            box.extents[1] = p[4];
            box.extents[2] = p[5];
            for (int i = 0; i < 9; ++i)
                box.rotation[i] = p[6 + i];
            box.valid = true;
            dst = CP::extractCropOBB(src, box, invert);
            break;
        }
        case 4: {   // cropPolygonROI：XY 顶点对（>=3 点，param_count = 2×顶点数）
            if (!p || n < 6 || (n % 2) != 0) return -3;
            std::vector<shapely::Point2d> poly;
            poly.reserve((size_t)(n / 2));
            for (int i = 0; i + 1 < n; i += 2)
                poly.push_back(shapely::Point2d{ p[i], p[i + 1] });
            dst = CP::extractByPolygonROI(src, poly);
            break;
        }
        case 5: {   // polygonalPrism：多边形棱柱提取（1.10.0 新增；底面多边形 + 高度带）
                    // 布局 = 2V 顶点值 + z_min + z_max（V>=3 → param_count 恒为偶数 >=8）
            if (!p || n < 8 || (n % 2) != 0) return -3;
            const int nv = (n - 2) / 2;
            if (nv < 3) return -3;
            if (!(p[(size_t)nv * 2] < p[(size_t)nv * 2 + 1])) return -3;
            std::vector<shapely::Point2d> poly;
            poly.reserve((size_t)nv);
            for (int i = 0; i < nv; ++i) {
                if (!std::isfinite(p[(size_t)i * 2]) || !std::isfinite(p[(size_t)i * 2 + 1]))
                    return -3;
                poly.push_back(shapely::Point2d{ p[(size_t)i * 2], p[(size_t)i * 2 + 1] });
            }
            const int rc = CP::extractPolygonalPrism(src, poly, p[(size_t)nv * 2],
                                                     p[(size_t)nv * 2 + 1], dst);
            if (rc != ALGO_OK) return rc;
            break;
        }
        case 6: {   // boundaryPoints：边界点提取（1.11.0 新增；radius + angle_deg）
                    // 输出 = 边界点子云（复用点云通道：索引在内部 extractByIndices
                    // 提取为点云，宿主如需索引可对比输入点序推断——与 crop 系同
                    // "点云出"契约；索引数组跨 C ABI 另需 v2 blob 通道）
            if (!p || n != 2) return -3;
            std::vector<int> bnd;
            const int rc = CP::extractBoundaryPoints(src, p[0], p[1], bnd);
            if (rc != ALGO_OK) return rc;
            dst = CP::extractByIndices(src, bnd);
            break;
        }
        default:
            return -3;
        }
        if (!dst || dst->empty())
            return -2;   // 提取后 0 点
        const int rc = FromPcl(dst, out);
        return (rc == 0) ? 0 : rc;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// =====================================================================
// 空间变换（method/params 布局表见 api.h）
// =====================================================================

// 空间变换 7 method（0=applyMatrix 1=translate 2=rotate 3=rotateAround
// 4=scale 5=scaleAround 6=project；params 布局以 api.h 表为准，点数不因变换改变）
int Point3DAlg_TransformCloud(const Point3DAlg_PointCloud* in, int method,
                              const double* params, int param_count,
                              Point3DAlg_PointCloud* out)
{
    const int rcIn = CheckIn(in, out);
    if (rcIn != 0)
        return rcIn;
    const double* p = params;
    const int n = param_count;
    try {
        CloudPtr src = ToPcl(in);
        CloudPtr dst;
        switch (method) {
        case 0: {   // applyMatrix：4x4 行主序（与 RegistApplyTransform 同约定）
            if (!p || n != 16) return -3;
            float m[16];
            for (int i = 0; i < 16; ++i)
                m[i] = (float)p[i];
            dst = CP::transApplyMatrix(src, m);
            break;
        }
        case 1:     // translate：dx,dy,dz
            if (!p || n != 3) return -3;
            dst = CP::transTranslate(src, p[0], p[1], p[2]);
            break;
        case 2: {   // rotate：axis xyz（过原点，零向量/含非有限分量 → -3）+ angle（弧度）
            if (!p || n != 4) return -3;
            // 零向量经 fabs 求和恒为 0；NaN 求和为 NaN、==0 判定不成立会漏过
            // ——NaN 轴在底层归一化后产出全 NaN 点云且返回 0（静默垃圾），故
            // 改用"!(sum > 0)"判定：零向量与 NaN 分量同按参数非法报 -3
            if (!(std::fabs(p[0]) + std::fabs(p[1]) + std::fabs(p[2]) > 0.0)) return -3;
            if (!std::isfinite(p[3])) return -3;   // NaN/Inf 角度同样只产出 NaN 点云
            dst = CP::transRotate(src, p[0], p[1], p[2], p[3]);
            break;
        }
        case 3: {   // rotateAround：pivot xyz + axis xyz + angle（轴零向量/非有限 → -3）
            if (!p || n != 7) return -3;
            if (!(std::fabs(p[3]) + std::fabs(p[4]) + std::fabs(p[5]) > 0.0)) return -3;
            if (!std::isfinite(p[6])) return -3;
            const float pivot[3] = { (float)p[0], (float)p[1], (float)p[2] };
            dst = CP::transRotateAround(src, pivot, p[3], p[4], p[5], p[6]);
            break;
        }
        case 4: {   // scale：sx,sy,sz
            if (!p || n != 3) return -3;
            const double s[3] = { p[0], p[1], p[2] };
            dst = CP::transScale(src, s);
            break;
        }
        case 5: {   // scaleAround：scale xyz + center xyz（p' = c + s·(p - c)）
            if (!p || n != 6) return -3;
            const double s[3] = { p[0], p[1], p[2] };
            const float center[3] = { (float)p[3], (float)p[4], (float)p[5] };
            dst = CP::transScaleAround(src, s, center);
            break;
        }
        case 6: {   // project：平面 a,b,c,d（法向零向量/含非有限分量 → -3）
            if (!p || n != 4) return -3;
            // 同 rotate：NaN 法向会被 ==0 判定漏过，底层除 |n|² 产出全 NaN 点云
            if (!(std::fabs(p[0]) + std::fabs(p[1]) + std::fabs(p[2]) > 0.0)) return -3;
            const float plane[4] = { (float)p[0], (float)p[1], (float)p[2], (float)p[3] };
            dst = CP::transProject(src, plane);
            break;
        }
        default:
            return -3;
        }
        if (!dst || dst->empty())
            return -2;
        const int rc = FromPcl(dst, out);
        return (rc == 0) ? 0 : rc;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// =====================================================================
// 通用几何拟合（1.2.0 P1；method/fit 枚举与 out_coeffs 布局表见 api.h）
// =====================================================================

// 通用几何拟合 11 method × 3 fit（out_coeffs 布局/支持度表以 api.h 注为准；
// 两段式 capacity：不足 → -3 并回填所需长度；out_inliers 库 malloc，FreeBuffer 释放）
int Point3DAlg_FitModel(const Point3DAlg_PointCloud* in, int method, int fit,
                        double distance_threshold,
                        double* out_coeffs, int coeffs_capacity,
                        int** out_inliers, int* out_inlier_count)
{
    if (!out_inlier_count)
        return -1;
    *out_inlier_count = 0;
    if (out_inliers)
        *out_inliers = nullptr;
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (method < 0 || method > 12 || fit < 0 || fit > 2)
        return -3;
    // method 11（robustPlane）允许 distance_threshold == 0：MathOptim 取 3 × scale 自适应。
    // 其余 method 要求 threshold > 0，保持原口径。
    if (method != 11 && !(distance_threshold > 0.0))
        return -3;
    // 系数布局长度：plane/sphere/parallelPlane/perpendicularPlane = 4，
    // line3D/stick = 6，torus = 8，ellipsoid = 12，cylinder/circle3D/cone = 7（见 api.h 表）
    int needed;
    switch (method) {
    case 0:
    case 1:
    case 7:
    case 8: needed = 4; break;
    case 5:
    case 9: needed = 6; break;
    case 6: needed = 8; break;
    case 10: needed = 12; break;
    case 11: needed = 4; break;   // robustPlane：a,b,c,d，布局同 method 0
    case 12: needed = 10; break;   // quadricSurface：θ 10 系数（1.12.0）
    default: needed = 7; break;   // method 2/3/4
    }
    if (!out_coeffs || coeffs_capacity < needed) {
        *out_inlier_count = needed;   // 两段式：先查所需长度再分配重调
        return -3;
    }
    // fit 枚举映射：C 口径 0=RANSAC/1=MSAC/2=LMS → shapely RANSAC/MSAC/LMEDS
    const shapely::FitMethod fm = (fit == 0) ? shapely::FitMethod::RANSAC
                                  : (fit == 1) ? shapely::FitMethod::MSAC
                                               : shapely::FitMethod::LMEDS;
    try {
        CloudPtr src = ToPcl(in);
        std::vector<int> inlierIdx;
        switch (method) {
        case 0: {   // plane：[a,b,c,d]
            std::vector<float> coeffs;
            if (!CP::fitPlane(src, fm, distance_threshold, coeffs, inlierIdx) ||
                coeffs.size() < 4)
                return -2;
            for (int i = 0; i < 4; ++i)
                out_coeffs[i] = (double)coeffs[(size_t)i];
            break;
        }
        case 1: {   // sphere：[cx,cy,cz,r]（MSAC 底层回退 RANSAC，不报错）
            std::vector<float> center;
            double radius = 0.0;
            if (!CP::fitSphere(src, fm, distance_threshold, center, radius, inlierIdx) ||
                center.size() < 3)
                return -2;
            out_coeffs[0] = (double)center[0];
            out_coeffs[1] = (double)center[1];
            out_coeffs[2] = (double)center[2];
            out_coeffs[3] = radius;
            break;
        }
        case 2: {   // cylinder：[px,py,pz, dx,dy,dz, r]（仅 RANSAC，fit 被忽略）
            std::vector<float> axis, point;
            double radius = 0.0;
            if (!CP::fitCylinder(src, fm, distance_threshold, axis, point, radius,
                                 inlierIdx) ||
                axis.size() < 3 || point.size() < 3)
                return -2;
            for (int i = 0; i < 3; ++i) {
                out_coeffs[i] = (double)point[(size_t)i];        // 轴上一点
                out_coeffs[3 + i] = (double)axis[(size_t)i];     // 单位轴方向
            }
            out_coeffs[6] = radius;
            break;
        }
        case 3: {   // circle3D：[cx,cy,cz, nx,ny,nz, r]（底层圆周 RMS 未暴露）
            shapely::Point3d center;
            float normal[3] = { 0.f, 0.f, 0.f };
            double radius = 0.0, rms = 0.0;
            if (!CP::fitCircle3D(src, fm, distance_threshold, center, normal, radius,
                                 inlierIdx, rms))
                return -2;
            out_coeffs[0] = center.x;
            out_coeffs[1] = center.y;
            out_coeffs[2] = center.z;
            out_coeffs[3] = (double)normal[0];
            out_coeffs[4] = (double)normal[1];
            out_coeffs[5] = (double)normal[2];
            out_coeffs[6] = radius;
            break;
        }
        case 5: {   // line3D：[px,py,pz, dx,dy,dz]（1.3.0 新增；三种 fit 均支持）
            std::vector<float> point, dir;
            if (!CP::fitLine3D(src, fm, distance_threshold, point, dir, inlierIdx) ||
                point.size() < 3 || dir.size() < 3)
                return -2;
            for (int i = 0; i < 3; ++i) {
                out_coeffs[i] = (double)point[(size_t)i];        // 线上一点
                out_coeffs[3 + i] = (double)dir[(size_t)i];      // 单位方向
            }
            break;
        }
        case 6: {   // torus：[cx,cy,cz, dx,dy,dz, R, r]（1.4.0 新增；全自研实现——
                    // 1.9.1 只有枚举无模型类，1.15.1 有模型类但 SACSegmentation 未接
                    // 该分支且依赖法线；三种 fit 均支持：0/1 走采样稳健层、
                    // 2 走确定性多候选 LM，见 CloudProcessor::fitTorus 注释）
            std::vector<float> center, axis;
            double majorR = 0.0, tubeR = 0.0;
            if (!CP::fitTorus(src, fm, distance_threshold, center, axis, majorR, tubeR,
                              inlierIdx) ||
                center.size() < 3 || axis.size() < 3)
                return -2;
            for (int i = 0; i < 3; ++i) {
                out_coeffs[i] = (double)center[(size_t)i];       // 环面中心
                out_coeffs[3 + i] = (double)axis[(size_t)i];     // 单位轴方向（符号不定）
            }
            out_coeffs[6] = majorR;                              // 主半径（管心圆）
            out_coeffs[7] = tubeR;                               // 管半径
            break;
        }
        case 7: {   // parallelPlane：[a,b,c,d]（1.7.0 新增；轴固定 +Z：法向 ⊥ Z
                    // 的竖直平面（墙面/立面），eps 固定 5°；三种 fit 均支持——
                    // 手写约束搜索对三 fit 统一计数评分，见 FitPlaneConstrained 注）
            std::vector<float> coeffs;
            if (FitPlaneConstrained(src, false, distance_threshold,
                                    coeffs, inlierIdx) != 0 ||
                coeffs.size() < 4)
                return -2;
            for (int i = 0; i < 4; ++i)
                out_coeffs[i] = (double)coeffs[(size_t)i];
            break;
        }
        case 8: {   // perpendicularPlane：[a,b,c,d]（1.7.0 新增；轴固定 +Z：法向
                    // ∥ Z 的水平面（台面/端面），eps 固定 5°；三种 fit 均支持，
                    // 见 FitPlaneConstrained 注）
            std::vector<float> coeffs;
            if (FitPlaneConstrained(src, true, distance_threshold,
                                    coeffs, inlierIdx) != 0 ||
                coeffs.size() < 4)
                return -2;
            for (int i = 0; i < 4; ++i)
                out_coeffs[i] = (double)coeffs[(size_t)i];
            break;
        }
        case 9: {   // stick：[px,py,pz, dx,dy,dz]（1.7.0 新增；布局同 line3D——
                    // PCL stick 系数第 7 值 line_width 本接口不输出。仅 RANSAC：
                    // fit 1/2 回退（参数被忽略，三 fit 同结果）——实现为手写
                    // 点对搜索，见 api.h 支持度表与 FitStickRansac 注。
                    // 1.15.1 已把 SACMODEL_STICK 标为 deprecated，为后续移除留提示）
            std::vector<float> coeffs;
            if (FitStickRansac(src, distance_threshold, coeffs, inlierIdx) != 0 ||
                coeffs.size() < 6)
                return -2;
            for (int i = 0; i < 6; ++i)
                out_coeffs[i] = (double)coeffs[(size_t)i];
            break;
        }
        case 10: {  // ellipsoid：[cx,cy,cz, a,b,c, rx,ry,rz, 保留×3]（1.8.0 新增；
                    // 全自研手写 RANSAC——PCL 无椭球模型（1.9.1/1.15.1 同）。9 点最小样本二次
                    // 方程 SVD 零空间求解 + 特征分解椭球参数提取；内点判定为
                    // Sampson 一阶近似口径；仅 RANSAC：fit 1/2 回退（fit 取值
                    // 不影响结果）；半轴降序（coeffs[3] 恒最长）、rx/ry/rz =
                    // 把 +Z 轴转到第一半轴方向的 Rodrigues 旋转向量，见 api.h
                    // 布局表与支持度表）
            std::vector<float> coeffs;
            if (FitEllipsoidRansac(src, distance_threshold, coeffs, inlierIdx) != 0 ||
                coeffs.size() < 12)
                return -2;
            for (int i = 0; i < 12; ++i)
                out_coeffs[i] = (double)coeffs[(size_t)i];
            break;
        }
        case 11: {  // robustPlane：[a,b,c,d]（稳健平面拟合，LTS/MAD_TRIM/MM）
                    // 参数复用现有 C ABI（N3）：fit 解释 estimator 0=LTS/1=MAD_TRIM/
                    // 2=MM；distance_threshold 为内点距离阈值（0 = 3 × scale 自适应）；
                    // 迭代上限取 MathOptim §5.2 契约默认值。算法在 Core 的
                    // CloudFit::fitPlaneRobust，本层只做映射与封包（R11）。
            const shapely::RobustPlaneMethod rpm =
                (fit == 0) ? shapely::RobustPlaneMethod::LTS
              : (fit == 1) ? shapely::RobustPlaneMethod::MAD_TRIM
                           : shapely::RobustPlaneMethod::MM;
            std::vector<float> coeffs;
            if (!CP::fitPlaneRobust(src, rpm, distance_threshold, 0, coeffs, inlierIdx) ||
                coeffs.size() < 4)
                return -2;
            for (int i = 0; i < 4; ++i)
                out_coeffs[i] = (double)coeffs[(size_t)i];
            break;
        }
        case 12: {  // quadricSurface：[a,b,c,f,g,h,p,q,r,d]（1.12.0 新增；
                    // 一般二次曲面（椭球/双曲面/抛物面/圆柱/圆锥/平面族），
                    // 与 method 10 共用 9 点 SVD 零空间 + Sampson 内核但不做椭球
                    // 合法性判定；输出 θ 本体（‖θ‖=1，θ 与 −θ 同一曲面）；
                    // 仅 RANSAC：fit 1/2 回退，见 api.h 表与方法说明）
            std::vector<float> coeffs;
            if (FitQuadricSurface(src, distance_threshold, coeffs, inlierIdx) != 0 ||
                coeffs.size() < 10)
                return -2;
            for (int i = 0; i < 10; ++i)
                out_coeffs[i] = (double)coeffs[(size_t)i];
            break;
        }
        default: {  // cone：[ax,ay,az, dx,dy,dz, 半开角弧度]（仅 RANSAC）
            std::vector<float> apex, axis;
            double angle = 0.0;
            if (!CP::fitCone(src, fm, distance_threshold, apex, axis, angle, inlierIdx) ||
                apex.size() < 3 || axis.size() < 3)
                return -2;
            for (int i = 0; i < 3; ++i) {
                out_coeffs[i] = (double)apex[(size_t)i];
                out_coeffs[3 + i] = (double)axis[(size_t)i];
            }
            out_coeffs[6] = angle;
            break;
        }
        }
        *out_inlier_count = (int)inlierIdx.size();
        if (out_inliers && !inlierIdx.empty()) {
            int* idx = (int*)malloc(inlierIdx.size() * sizeof(int));
            if (!idx) {
                // 出错路径出参归零（*out_inlier_count 仅在 0 成功与 -3 两段式
                // 回填时承载有效数据，避免调用方把 -4 配上非零计数误用）
                *out_inlier_count = 0;
                return -4;
            }
            std::copy(inlierIdx.begin(), inlierIdx.end(), idx);
            *out_inliers = idx;
        }
        return 0;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// =====================================================================
// 分割与聚类（1.2.0 P1；method/params 布局表见 api.h）
// =====================================================================

// 分割/聚类 8 method（0=planeRANSAC 1=euclideanCluster 2=dbscan 3=regionGrowing
// 4=planesMulti 5=conditionalEuclidean 6=groundPlane 7=minCut；段数组库 malloc，
// FreeClouds 释放；逐 method 段语义以 api.h out_segments 注为准）
int Point3DAlg_SegmentCloud(const Point3DAlg_PointCloud* in, int method,
                            const Point3DAlg_PointCloud* other,
                            const double* params, int param_count,
                            Point3DAlg_PointCloud** out_segments,
                            int* out_segment_count)
{
    if (!out_segments || !out_segment_count)
        return -1;
    *out_segments = nullptr;
    *out_segment_count = 0;
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (method < 0 || method > 9)
        return -3;
    const double* p = params;
    const int n = param_count;
    try {
        CloudPtr src = ToPcl(in);
        std::vector<CloudPtr> parts;   // 候选段列表（空段不入列）
        switch (method) {
        case 0: {   // planeRANSAC：局内点 + 其余点，恒 2 段
            if (!p || n != 1) return -3;
            if (!(p[0] > 0.0)) return -3;
            CloudPtr inl, outl;
            std::vector<float> coeffs;
            if (!CP::segmentPlaneRANSAC(src, p[0], inl, outl, coeffs))
                return -2;
            // 契约"恒 2 段"（api.h）：[0]=局内点（底层拟合成功保证非空）、
            // [1]=其余点。outl 允许为空（全部点都在平面上）——空段照常入列，
            // 保证调用方按下标取段不需要"段数可能为 1"的分支（FromPcl 对空云
            // 输出 {NULL,0}，FreeClouds NULL 安全）
            if (!inl || inl->empty())
                return -2;   // 防御：底层契约外情形按"无有效结果"报
            parts.push_back(inl);
            // outl 契约"空时输出空点云而非 nullptr"——仍做 nullptr 防御，
            // C 边界不允许空指针入列（FromPcl 会解引用）
            parts.push_back(outl ? outl : CloudPtr(new CloudXYZ));
            break;
        }
        case 1: {   // euclideanCluster：每簇一段（点数降序）
            if (!p || n != 3) return -3;
            if (!(p[0] > 0.0)) return -3;
            const int minS = ParamInt(p, 1);
            const int maxS = ParamInt(p, 2);
            if (minS < 1 || maxS < minS) return -3;
            parts = CP::segmentEuclideanCluster(src, p[0], minS, maxS);
            break;
        }
        case 2: {   // dbscan：每簇一段（噪声点丢弃；标签按簇大小降序编号）
            if (!p || n != 2) return -3;
            if (!(p[0] > 0.0)) return -3;
            const int minPts = ParamInt(p, 1);
            if (minPts < 1) return -3;
            // 底层 segmentDBSCAN 的 out_labels 与"剔除非有限点后的 clean 云"
            // 对齐（fitInputClean 语义），并不与 src 等长——含 NaN/Inf 输入时
            // 直接传 src 会因长度不符报 -2。本层先自行剔除并记录 clean 行 →
            // src 行的映射，再把簇索引映射回原始坐标提取段，与其他 method
            // （planeRANSAC/euclidean/planesMulti 内部做同样剔除+映射）行为对齐
            CloudPtr clean(new CloudXYZ);
            std::vector<int> map2src;
            clean->reserve((size_t)in->count);
            map2src.reserve((size_t)in->count);
            for (int i = 0; i < in->count; ++i) {
                const float x = in->xyz[(size_t)i * 3 + 0];
                const float y = in->xyz[(size_t)i * 3 + 1];
                const float z = in->xyz[(size_t)i * 3 + 2];
                if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
                    clean->push_back(pcl::PointXYZ(x, y, z));
                    map2src.push_back(i);
                }
            }
            if (clean->empty())
                return -2;   // 全部点非有限 → 无有效结果
            std::vector<int> labels;
            const int nCluster = CP::segmentDBSCAN(clean, p[0], minPts, labels);
            if (nCluster <= 0 || labels.size() != clean->size())
                return -2;
            for (int c = 0; c < nCluster; ++c) {
                std::vector<int> idx;
                for (size_t i = 0; i < labels.size(); ++i)
                    if (labels[i] == c)
                        idx.push_back(map2src[i]);
                if (!idx.empty())
                    parts.push_back(CP::extractByIndices(src, idx));
            }
            break;
        }
        case 3: {   // regionGrowing：法线内部估计（KNN k=k_neighbors）后分割
            if (!p || n != 5) return -3;
            const int k = ParamInt(p, 0);
            const int minS = ParamInt(p, 3);
            const int maxS = ParamInt(p, 4);
            if (k < 3 || !(p[1] > 0.0) || !(p[2] >= 0.0) || minS < 1 || maxS < minS)
                return -3;
            pcl::PointCloud<pcl::Normal>::Ptr normals = CP::featureNormalEstimation(src, k);
            if (!normals || normals->size() != src->size())
                return -2;
            for (std::vector<int>& idx :
                 CP::segmentRegionGrowing(src, normals, k, p[1], p[2], minS, maxS))
                if (!idx.empty())
                    parts.push_back(CP::extractByIndices(src, idx));
            break;
        }
        case 4: {   // planesMulti：每平面局内点一段（检出顺序）
            if (!p || n != 3) return -3;
            if (!(p[0] > 0.0)) return -3;
            const int maxPlanes = ParamInt(p, 1);
            const int minInl = ParamInt(p, 2);
            if (maxPlanes < 1 || minInl < 3) return -3;
            std::vector<std::vector<float>> coeffs;
            std::vector<std::vector<int>> inliers;
            const int found = CP::segmentPlanesMulti(src, p[0], maxPlanes, minInl,
                                                     coeffs, inliers);
            (void)found;
            for (std::vector<int>& idx : inliers)
                if (!idx.empty())
                    parts.push_back(CP::extractByIndices(src, idx));
            break;
        }
        case 5: {   // conditionalEuclidean：高度差约束条件欧氏聚类（1.6.0 新增；
                    // 底层 KdTree+并查集手工实现——真正原因是 SoA 容器无法传
                    // 法线/颜色且需确定性洪泛（PCL 1.9.1 起就有可捕获参数的
                    // function 重载），见 CloudProcessor::segmentConditionalEuclidean）
            if (!p || n != 4) return -3;
            if (!(p[0] > 0.0)) return -3;
            const int minS = ParamInt(p, 1);
            const int maxS = ParamInt(p, 2);
            if (minS < 1 || maxS < minS) return -3;
            if (!(p[3] > 0.0)) return -3;
            parts = CP::segmentConditionalEuclidean(src, p[0], minS, maxS, p[3]);
            break;
        }
        case 6: {   // groundPlane：PMF 地面分割（PCL 算法已下沉 3DCore，R11）
            if (!p || n != 5) return -3;
            const int win = ParamInt(p, 0);
            if (win < 1 || !(p[1] > 0.0) || !(p[2] > 0.0) || !(p[3] > 0.0) ||
                !(p[4] > 0.0))
                return -3;
            const int rc = CP::segmentGroundPlane(src, win, p[1], p[2], p[3], p[4], parts);
            if (rc != ALGO_OK) return rc;
            break;   // 汇聚到末尾 ToParts(parts, out)，不得跳过输出封包
        }
        case 7: {   // minCut：图割前景分割（PCL 算法已下沉 3DCore，R11）
            if (!p || n < 6 || (n - 6) % 3 != 0) return -3;
            if (!(p[0] > 0.0) || !(p[1] > 0.0) || !(p[2] > 0.0)) return -3;
            const int nSeeds = (n - 6) / 3 + 1;
            std::vector<shapely::Point3d> seeds;
            seeds.reserve((size_t)nSeeds);
            for (int k = 0; k < nSeeds; ++k) {
                const double* sv = p + 3 + (size_t)k * 3;
                if (!std::isfinite(sv[0]) || !std::isfinite(sv[1]) || !std::isfinite(sv[2]))
                    return -3;
                seeds.push_back(shapely::Point3d{ sv[0], sv[1], sv[2] });
            }
            CloudPtr fg;
            const int rc = CP::segmentMinCut(src, p[0], p[1], p[2], seeds, fg);
            if (rc != ALGO_OK) return rc;
            parts.push_back(fg);
            break;
        }

        case 8: {   // segmentDifferences：双云差异分割（1.10.0 新增；other 入参 + 阈值）
            // 双云入参：method 6/7 的 in/other 复用通道（other = other 云；
            // 与 MeasureCloud 的 method 6/7 同一入参约定）
            if (!other || !other->xyz || other->count <= 0) return -1;
            if (!p || n != 1) return -3;
            if (!(p[0] > 0.0)) return -3;
            CloudPtr target = ToPcl(other);
            CloudPtr diff;
            const int rc = CP::segmentDifferences(src, target, p[0], diff);
            if (rc != ALGO_OK) return rc;
            parts.push_back(diff);
            break;
        }

        case 9: {   // otsuHeight：Otsu 高度自动分割（1.11.0 新增；bins）
                    // 恒 2 段：[0]=阈值上层（z >= threshold），[1]=下层（允许空段，
                    // 与 method 0 的 [1] 空段契约同型）；threshold 并入消息通道
                    // 由调用方从 vals 拿——本层用 params 回填约定外的第三出参无
                    // ABI 空间，阈值经 [0]/[1] 段点数与消息诊断即可推断
            if (!p || n != 1) return -3;
            const int bins = ParamInt(p, 0);
            if (bins < 2 || bins > 1024) return -3;
            CloudPtr above, below;
            double thr = 0.0;
            const int rc = CP::segmentOtsuHeight(src, bins, above, below, thr);
            if (rc != ALGO_OK) return rc;
            (void)thr;   // 阈值暂不外传（ABI v1 无标量通道）；分段语义已完整
            parts.push_back(above);
            parts.push_back(below);   // 空段照常入列（FromPcl 输出 {NULL,0}）
            break;
        }

        default:    // method 5~9 已在上方显式处理；此处不可达（入口已拦截）
            return -3;
        }
        if (parts.empty())
            return -2;
        Point3DAlg_PointCloud* arr = (Point3DAlg_PointCloud*)malloc(
            parts.size() * sizeof(Point3DAlg_PointCloud));
        if (!arr)
            return -4;
        for (size_t i = 0; i < parts.size(); ++i) {
            arr[i].xyz = nullptr;
            arr[i].count = 0;
        }
        int filled = 0;
        for (size_t i = 0; i < parts.size(); ++i) {
            const int rcF = FromPcl(parts[i], &arr[i]);
            if (rcF != 0) {
                // 半途失败：回滚已分配段后报 -4（FreeClouds 按 filled 清理）
                Point3DAlg_FreeClouds(arr, filled);
                free(arr);
                return -4;
            }
            ++filled;
        }
        *out_segments = arr;
        *out_segment_count = filled;
        return 0;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 释放 SegmentCloud 输出：逐段 free xyz 后 free 数组本身（NULL 安全）。
// segments 必须是 SegmentCloud 出参（本库 malloc 的数组 + 段内 xyz）；
// count = SegmentCloud 返回的段数（free(ptr, size) 同型契约）。
void Point3DAlg_FreeClouds(Point3DAlg_PointCloud* segments, int count)
{
    if (!segments || count <= 0)
        return;
    for (int i = 0; i < count; ++i) {
        free(segments[i].xyz);
        segments[i].xyz = nullptr;
        segments[i].count = 0;
    }
    free(segments);
}

// =====================================================================
// 空间索引与近邻搜索（1.2.0 P1；距离口径见 api.h——欧氏距离非平方）
// =====================================================================

// 搜索结果按距离升序稳定重排（indices/dists 同步，保持对应）；n<=1 免排
static void SortResultByDist(std::vector<int>& idx, std::vector<float>& dist)
{
    const size_t n = idx.size();
    if (n <= 1)
        return;
    std::vector<size_t> order(n);
    for (size_t i = 0; i < n; ++i)
        order[i] = i;
    std::sort(order.begin(), order.end(),
              [&dist](size_t a, size_t b) { return dist[a] < dist[b]; });
    std::vector<int> idxSorted(n);
    std::vector<float> distSorted(n);
    for (size_t i = 0; i < n; ++i) {
        idxSorted[i] = idx[order[i]];
        distSorted[i] = dist[order[i]];
    }
    idx.swap(idxSorted);
    dist.swap(distSorted);
}

// 搜索输出通道统一尾段（tree 组六接口共用，api.h §9.9 口径）：idx/dist 按
// 需 malloc 填充；out_count 恒回填；任一分配失败 → -4（另一缓冲回收，出参保持 NULL）
static int EmitResult(std::vector<int>& idx, std::vector<float>& dist,
                      int** out_indices, float** out_dists, int* out_count)
{
    const size_t n = idx.size();
    int* idxOut = nullptr;
    float* distOut = nullptr;
    if (out_indices && n > 0) {
        idxOut = (int*)malloc(n * sizeof(int));
        if (!idxOut)
            return -4;
    }
    if (out_dists && n > 0) {
        distOut = (float*)malloc(n * sizeof(float));
        if (!distOut) {
            free(idxOut);
            return -4;
        }
    }
    for (size_t i = 0; i < n; ++i) {
        if (idxOut)
            idxOut[i] = idx[i];
        if (distOut)
            distOut[i] = dist[i];
    }
    if (idxOut)
        *out_indices = idxOut;
    if (distOut)
        *out_dists = distOut;
    *out_count = (int)n;
    return 0;
}

// KNN/半径搜索公共实现（mode: 0=KNN 1=radius；param = k 或 radius）
static int SearchCommon(const Point3DAlg_PointCloud* in, const double query[3],
                        int mode, double param,
                        int** out_indices, float** out_dists, int* out_count)
{
    if (!out_count || !query)
        return -1;
    *out_count = 0;
    if (out_indices)
        *out_indices = nullptr;
    if (out_dists)
        *out_dists = nullptr;
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (mode == 0 && (int)param <= 0)
        return -3;   // k<=0
    if (mode == 1 && !(param > 0.0))
        return -3;   // radius<=0
    try {
        CloudPtr src = ToPcl(in);
        const float q[3] = { (float)query[0], (float)query[1], (float)query[2] };
        std::vector<int> idx;
        std::vector<float> dist;
        if (mode == 0)
            CP::treeKdTreeKNN(src, q, (int)param, idx, dist);
        else
            CP::treeKdTreeRadiusSearch(src, q, param, idx, dist);
        const size_t n = idx.size();
        // 底层 KdTree 返回平方距离 → 本层开方为欧氏距离（api.h 口径）
        for (size_t i = 0; i < n; ++i)
            dist[i] = (float)std::sqrt((double)dist[i]);
        // 契约"按距离升序"（api.h，tree 组共用）：KNN 底层 nearestKSearch 保证
        // 升序；但 radiusSearch 走 FLANN 半径搜索**不保证有序**（按树遍历序），
        // 本层对半径模式按距离升序稳定排序
        if (mode == 1)
            SortResultByDist(idx, dist);
        return EmitResult(idx, dist, out_indices, out_dists, out_count);
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// KNN 搜索（k<=0 → -3；dist = 欧氏距离升序，indices/dists 库 malloc，FreeSearchResult 释放）
int Point3DAlg_KnnSearch(const Point3DAlg_PointCloud* in,
                         const double query[3], int k,
                         int** out_indices, float** out_dists, int* out_count)
{
    return SearchCommon(in, query, 0, (double)k, out_indices, out_dists, out_count);
}

// 半径搜索（radius<=0 → -3；FLANN 原生无序，本层按距离升序稳定排序，其余同 KnnSearch）
int Point3DAlg_RadiusSearch(const Point3DAlg_PointCloud* in,
                            const double query[3], double radius,
                            int** out_indices, float** out_dists, int* out_count)
{
    return SearchCommon(in, query, 1, radius, out_indices, out_dists, out_count);
}

// =====================================================================
// 八叉树/体素空间检索（1.8.0；输出通道与 KdTree 组同口径，见 api.h §9.9）
// =====================================================================

// 体素检索：查询点所在体素（边长 resolution）内全部点。dist = 到查询点
// 欧氏距离（本层计算），升序；resolution<=0 → -3（octree 非法分辨率
// 内部挂死，入口即拒，与底层 treeOctreeVoxelSearch 的钳制双保险）
int Point3DAlg_OctreeVoxelSearch(const Point3DAlg_PointCloud* in,
                                 const double query[3], double resolution,
                                 int** out_indices, float** out_dists, int* out_count)
{
    if (!out_count || !query)
        return -1;
    *out_count = 0;
    if (out_indices)
        *out_indices = nullptr;
    if (out_dists)
        *out_dists = nullptr;
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (!(resolution > 0.0))
        return -3;
    try {
        CloudPtr src = ToPcl(in);
        const float q[3] = { (float)query[0], (float)query[1], (float)query[2] };
        std::vector<int> idx;
        CP::treeOctreeVoxelSearch(src, q, idx, resolution);
        // dists = 命中点到查询点欧氏距离（api.h §9.9 口径），升序
        std::vector<float> dist(idx.size());
        for (size_t i = 0; i < idx.size(); ++i) {
            const pcl::PointXYZ& p = src->points[idx[i]];
            const double dx = (double)p.x - query[0];
            const double dy = (double)p.y - query[1];
            const double dz = (double)p.z - query[2];
            dist[i] = (float)std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        SortResultByDist(idx, dist);
        return EmitResult(idx, dist, out_indices, out_dists, out_count);
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 盒检索：轴对齐盒 [box_min, box_max] 内全部点（含边界）。dist = 到盒中心
// 欧氏距离（本层计算），升序；任一维 min >= max（含 NaN 比较 false）→ -3
int Point3DAlg_OctreeBoxSearch(const Point3DAlg_PointCloud* in,
                               const double box_min[3], const double box_max[3],
                               int** out_indices, float** out_dists, int* out_count)
{
    if (!out_count || !box_min || !box_max)
        return -1;
    *out_count = 0;
    if (out_indices)
        *out_indices = nullptr;
    if (out_dists)
        *out_dists = nullptr;
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    for (int i = 0; i < 3; ++i) {
        if (!(box_min[i] < box_max[i]))
            return -3;
    }
    try {
        CloudPtr src = ToPcl(in);
        const float bmin[3] = { (float)box_min[0], (float)box_min[1], (float)box_min[2] };
        const float bmax[3] = { (float)box_max[0], (float)box_max[1], (float)box_max[2] };
        std::vector<int> idx;
        CP::treeOctreeBoxSearch(src, bmin, bmax, idx);
        // dists = 命中点到盒中心欧氏距离（api.h §9.9 口径），升序
        const double c[3] = { (box_min[0] + box_max[0]) * 0.5,
                              (box_min[1] + box_max[1]) * 0.5,
                              (box_min[2] + box_max[2]) * 0.5 };
        std::vector<float> dist(idx.size());
        for (size_t i = 0; i < idx.size(); ++i) {
            const pcl::PointXYZ& p = src->points[idx[i]];
            const double dx = (double)p.x - c[0];
            const double dy = (double)p.y - c[1];
            const double dz = (double)p.z - c[2];
            dist[i] = (float)std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        SortResultByDist(idx, dist);
        return EmitResult(idx, dist, out_indices, out_dists, out_count);
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 变化检测：in_cmp 相对 in_base 新占体素的点索引，保持体素遍历序（不排序）。
// dists 无距离语义恒填 0 占位（api.h 口径）。in_base 空云 {NULL,0} 合法
//（"无历史基准，全部新增"），xyz 缺失但 count>0 → -1；in_cmp 空点云 → -1
//（无可比对象）；min_resolution<=0 → -3
int Point3DAlg_OctreeChangeDetection(const Point3DAlg_PointCloud* in_base,
                                     const Point3DAlg_PointCloud* in_cmp,
                                     double min_resolution,
                                     int** out_indices, float** out_dists, int* out_count)
{
    if (!out_count)
        return -1;
    *out_count = 0;
    if (out_indices)
        *out_indices = nullptr;
    if (out_dists)
        *out_dists = nullptr;
    if (!in_base || in_base->count < 0 || (in_base->count > 0 && !in_base->xyz))
        return -1;
    if (!in_cmp || !in_cmp->xyz || in_cmp->count <= 0)
        return -1;
    if (!(min_resolution > 0.0))
        return -3;
    try {
        CloudPtr base = ToPcl(in_base);
        CloudPtr cmp = ToPcl(in_cmp);
        std::vector<int> idx;
        CP::treeOctreeChangeDetection(base, cmp, min_resolution, idx);
        std::vector<float> dist(idx.size(), 0.0f);
        return EmitResult(idx, dist, out_indices, out_dists, out_count);
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 释放 tree 组（Knn/Radius/Octree 三族）输出（NULL 安全；只用于本库分配的缓冲）
void Point3DAlg_FreeSearchResult(int* indices, float* dists)
{
    free(indices);
    free(dists);
}

// =====================================================================
// 通用度量（1.2.0 P1；method/params/输出布局表见 api.h §9.10）
// =====================================================================

// 两个平面方程（8 double）→ float[4] ×2；返回 false = params 缺失
static bool ParseTwoPlanes(const double* p, int n, float plane1[4], float plane2[4])
{
    if (!p || n != 8)
        return false;
    for (int i = 0; i < 4; ++i) {
        plane1[i] = (float)p[i];
        plane2[i] = (float)p[4 + i];
    }
    return true;
}

// 基准平面 + 拟合阈值（5 double）→ float[4] + threshold；返回 false = params 缺失
static bool ParseOnePlaneAndThreshold(const double* p, int n, float plane[4],
                                      double& threshold)
{
    if (!p || n != 5)
        return false;
    for (int i = 0; i < 4; ++i)
        plane[i] = (float)p[i];
    threshold = p[4];
    return true;
}

// 平面方程归一化（params 允许非单位法向：残差口径要求 |n| = 1，否则峰峰值被
// |n| 缩放）；返回 false = 法向零/非有限。
static bool NormalizePlane4(float plane[4])
{
    const double l = std::sqrt((double)plane[0] * (double)plane[0] +
                               (double)plane[1] * (double)plane[1] +
                               (double)plane[2] * (double)plane[2]);
    if (!(l >= 1e-12) || !std::isfinite(l))
        return false;
    for (int i = 0; i < 4; ++i)
        plane[i] = (float)((double)plane[i] / l);
    return true;
}

// 有符号残差的峰峰值（= 公差带宽度；跳过非有限残差）；false = 无有效点
static bool PeakToPeak(const std::vector<float>& residuals, double& pv)
{
    bool any = false;
    double lo = 0.0, hi = 0.0;
    for (float r : residuals) {
        const double v = (double)r;
        if (!std::isfinite(v))
            continue;
        if (!any) {
            lo = hi = v;
            any = true;
        } else {
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
    }
    if (!any)
        return false;
    pv = hi - lo;
    return true;
}

// 通用度量 8 method（0=AABB 1=OBB 2=质心 3=均值协方差 4=点云距离 5=平面度
// 6=平面夹角 7=平面交线 8=平行度 9=垂直度；out_values 布局以 api.h §9.10
// 表为准，两段式 capacity）
int Point3DAlg_MeasureCloud(const Point3DAlg_PointCloud* in,
                            const Point3DAlg_PointCloud* other,
                            int method, const double* params, int param_count,
                            double* out_values, int values_capacity,
                            int* out_value_count)
{
    if (!out_value_count)
        return -1;
    *out_value_count = 0;
    if (method < 0 || method > 9)
        return -3;
    // method 6/7 用 params 传两面方程，in/other 忽略（可 NULL）；其余必须有 in
    //（入参校验先于 capacity 检查——空指针优先报 -1）
    if (method != 6 && method != 7) {
        const int rcIn = CheckInOnly(in);
        if (rcIn != 0)
            return rcIn;
    }
    // 各 method 所需输出长度（method 4 = 逐点距离，长度 = in 点数）
    int needed = 0;
    if (method == 0) needed = 6;
    else if (method == 1) needed = 15;
    else if (method == 2) needed = 3;
    else if (method == 3) needed = 12;
    else if (method == 4) needed = in->count;
    else if (method == 5) needed = 3;
    else if (method == 8 || method == 9) needed = 3;   // 平行度/垂直度（1.12.0）
    else needed = (method == 6) ? 1 : 6;
    if (!out_values || values_capacity < needed) {
        *out_value_count = needed;   // 两段式：先查所需长度再分配重调
        return -3;
    }
    const double* p = params;
    const int n = param_count;
    try {
        switch (method) {
        case 0: {   // AABB：[minx,miny,minz,maxx,maxy,maxz]
            const shapely::AABB3d box = CP::measureAABB(ToPcl(in));
            if (!box.valid)
                return -2;   // 全部点非有限
            out_values[0] = box.min_x;
            out_values[1] = box.min_y;
            out_values[2] = box.min_z;
            out_values[3] = box.max_x;
            out_values[4] = box.max_y;
            out_values[5] = box.max_z;
            break;
        }
        case 1: {   // OBB：[cx,cy,cz, ex,ey,ez, R9 行主序]（点数 >=3）
            if (in->count < 3)
                return -1;
            const shapely::OBB3d obb = CP::measureOBB(ToPcl(in));
            if (!obb.valid)
                return -2;
            out_values[0] = obb.center.x;
            out_values[1] = obb.center.y;
            out_values[2] = obb.center.z;
            out_values[3] = obb.extents[0];
            out_values[4] = obb.extents[1];
            out_values[5] = obb.extents[2];
            for (int i = 0; i < 9; ++i)
                out_values[6 + i] = obb.rotation[i];
            break;
        }
        case 2: {   // centroid：[cx,cy,cz]
            shapely::Point3d c;
            if (!CP::measureCentroid(ToPcl(in), c))
                return -2;
            out_values[0] = c.x;
            out_values[1] = c.y;
            out_values[2] = c.z;
            break;
        }
        case 3: {   // meanCovariance：[mx,my,mz, c00..c22 行主序]（点数 >=2）
            if (in->count < 2)
                return -1;
            shapely::Point3d mean;
            double cov[9] = { 0 };
            if (!CP::measureMeanAndCovariance(ToPcl(in), mean, cov))
                return -2;
            out_values[0] = mean.x;
            out_values[1] = mean.y;
            out_values[2] = mean.z;
            for (int i = 0; i < 9; ++i)
                out_values[3 + i] = cov[i];
            break;
        }
        case 4: {   // pointCloudDistance：in→other 逐点最近欧氏距离
            if (!other || !other->xyz || other->count <= 0)
                return -1;
            const std::vector<float> dists =
                CP::measurePointCloudDistance(ToPcl(in), ToPcl(other));
            if (dists.size() != (size_t)in->count)
                return -2;
            for (size_t i = 0; i < dists.size(); ++i)
                out_values[i] = (double)dists[i];
            break;
        }
        case 5: {   // flatness：[pv 峰峰值, sigma 局内点残差标准差, inlier_count]
            if (!p || n != 1) return -3;
            if (!(p[0] > 0.0)) return -3;
            CloudPtr src = ToPcl(in);
            double pv = 0.0;
            std::vector<float> coeffs;
            if (!CP::measureFlatness(src, p[0], pv, coeffs) || coeffs.size() < 4)
                return -2;
            // sigma/inlier_count 本层复算（api.h 注释口径）：全部点对该平面
            // 的 |残差| <= threshold 者计入，sigma 为其残差标准差
            float plane[4] = { coeffs[0], coeffs[1], coeffs[2], coeffs[3] };
            std::vector<float> residuals;
            int inlierCnt = 0;
            double ss = 0.0, mean = 0.0;
            if (CP::planeResiduals(src, plane, residuals)) {
                for (float r : residuals) {
                    if (!std::isfinite((double)r) || std::fabs((double)r) > p[0])
                        continue;
                    ss += (double)r * (double)r;
                    mean += (double)r;
                    ++inlierCnt;
                }
            }
            double sigma = 0.0;
            if (inlierCnt > 0) {
                mean /= (double)inlierCnt;
                // 方差 = E[r²] − E[r]²（浮点误差可能出负 → 钳 0）
                const double var = ss / (double)inlierCnt - mean * mean;
                sigma = std::sqrt(var > 0.0 ? var : 0.0);
            }
            out_values[0] = pv;
            out_values[1] = sigma;
            out_values[2] = (double)inlierCnt;
            break;
        }
        case 6: {   // planeAngle：[angle_deg]（锐角口径 [0,90]）
            float plane1[4], plane2[4];
            if (!ParseTwoPlanes(p, n, plane1, plane2))
                return -3;
            const double ang = CP::measurePlaneAngle(plane1, plane2);
            if (ang < 0.0)
                return -3;   // 法向非有限/零向量
            out_values[0] = ang;
            break;
        }
        case 8:     // 平行度（1.12.0，GD&T 简化口径）
        case 9: {   // 垂直度（1.12.0，GD&T 简化口径）
            // params = [基准平面 a,b,c,d, 拟合阈值]（5 double）；in = 待评曲面点云
            // 输出 [角度偏差 deg, 对拟合面残差峰峰值 pv, 内点数]
            //   8 平行度：角度偏差 = 拟合面与基准面夹角（锐角 [0,90]）
            //   9 垂直度：角度偏差 = |90 − 锐角夹角|
            // pv 为待评面对**自身拟合平面**的残差峰峰值（形位公差带宽度的一半
            // 来源）；不自动合成"角度×跨度 + pv"的总公差带——跨度口径随零件
            // 定义变化，本接口只给原始两量（api.h §9.10 口径）。
            float datum[4], fitPlane[4];
            double threshold = 0.0;
            if (!ParseOnePlaneAndThreshold(p, n, datum, threshold) ||
                !NormalizePlane4(datum) || !(threshold > 0.0))
                return -3;
            CloudPtr src = ToPcl(in);
            std::vector<float> coeffs;
            std::vector<int> inliers;
            if (!CP::fitPlane(src, shapely::FitMethod::RANSAC, threshold, coeffs, inliers) ||
                coeffs.size() < 4)
                return -2;
            for (int i = 0; i < 4; ++i)
                fitPlane[i] = coeffs[(size_t)i];
            const double angle = CP::measurePlaneAngle(datum, fitPlane);
            if (angle < 0.0)
                return -2;   // 拟合面法向非有限/零向量
            const double deviation = (method == 8) ? angle : std::fabs(90.0 - angle);
            std::vector<float> residuals;
            double pv = 0.0;
            if (!CP::planeResiduals(src, fitPlane, residuals) || !PeakToPeak(residuals, pv))
                return -2;
            out_values[0] = deviation;
            out_values[1] = pv;
            out_values[2] = (double)inliers.size();
            break;
        }
        default: {  // planeIntersection：[px,py,pz, dx,dy,dz]
            float plane1[4], plane2[4];
            if (!ParseTwoPlanes(p, n, plane1, plane2))
                return -3;
            // 法向零向量/非有限 → -3（api.h"同 method 6"的 params 口径）：
            // 与 method 6 的 measurePlaneAngle 同判定（长度 <1e-12 或非有限）。
            // 底层 measurePlaneIntersection 对这两类输入一律返回 false，本层
            // 若不预判会把"参数非法"误报成 -2 近平行
            for (int k = 0; k < 2; ++k) {
                const float* pl = (k == 0) ? plane1 : plane2;
                const double l = std::sqrt((double)pl[0] * pl[0] + (double)pl[1] * pl[1] +
                                           (double)pl[2] * pl[2]);
                if (!(l >= 1e-12))
                    return -3;
            }
            float pt[3] = { 0, 0, 0 }, dir[3] = { 0, 0, 0 };
            if (!CP::measurePlaneIntersection(plane1, plane2, pt, dir))
                return -2;   // 近平行（|n1×n2| < 1e-9，无有限交线）
            for (int i = 0; i < 3; ++i) {
                out_values[i] = (double)pt[i];
                out_values[3 + i] = (double)dir[i];
            }
            break;
        }
        }
        *out_value_count = needed;
        return 0;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// =====================================================================
// GD&T 几何公差组（1.5.0；底层 CloudProcessor::measure* 既有算子，
// 本层只做 C 边界封装，见 api.h §9.10a。Mesh 面积/体积/无符号逐点
// 距离由 MeshOp op 3/4/5 覆盖，不重复）
// =====================================================================

// fit 取值映射（同 Point3DAlg_FitModel 口径）：0=RANSAC 1=MSAC 2=LMS。
// 非法 fit 由调用方先行拒绝，本辅助仅供 GD&T 组复用。
static shapely::FitMethod GdtFitMethod(int fit)
{
    return (fit == 0) ? shapely::FitMethod::RANSAC
                      : (fit == 1) ? shapely::FitMethod::MSAC
                                   : shapely::FitMethod::LMEDS;
}

// 圆度（GD&T 简化口径；out_values 9 值 = roundness + circle3D 拟合参数，见 api.h 注）
int Point3DAlg_MeasureCircleRoundness(const Point3DAlg_PointCloud* in,
                                      int fit, double distance_threshold,
                                      double* out_values, int values_capacity,
                                      int* out_value_count)
{
    if (!out_value_count)
        return -1;
    *out_value_count = 0;
    constexpr int kNeeded = 9;   // [roundness, cx,cy,cz, nx,ny,nz, r]
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (fit < 0 || fit > 2)
        return -3;
    if (!(distance_threshold > 0.0))
        return -3;
    if (!out_values || values_capacity < kNeeded) {
        *out_value_count = kNeeded;   // 两段式
        return -3;
    }
    try {
        CloudPtr src = ToPcl(in);
        shapely::Point3d center;
        float normal[3] = { 0, 0, 0 };
        double roundness = 0.0, radius = 0.0;
        if (!CP::measureCircleRoundness(src, GdtFitMethod(fit), distance_threshold,
                                        roundness, center, normal, radius))
            return -2;
        out_values[0] = roundness;
        out_values[1] = center.x;
        out_values[2] = center.y;
        out_values[3] = center.z;
        out_values[4] = (double)normal[0];
        out_values[5] = (double)normal[1];
        out_values[6] = (double)normal[2];
        out_values[7] = radius;
        *out_value_count = kNeeded;
        return 0;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 圆柱度（GD&T 简化口径；out_values 8 值 = form + cylinder 拟合参数，PCL 仅 RANSAC）
int Point3DAlg_MeasureCylinderForm(const Point3DAlg_PointCloud* in,
                                   int fit, double distance_threshold,
                                   double* out_values, int values_capacity,
                                   int* out_value_count)
{
    if (!out_value_count)
        return -1;
    *out_value_count = 0;
    constexpr int kNeeded = 8;   // [form, px,py,pz, dx,dy,dz, r]
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (fit < 0 || fit > 2)
        return -3;
    if (!(distance_threshold > 0.0))
        return -3;
    if (!out_values || values_capacity < kNeeded) {
        *out_value_count = kNeeded;   // 两段式
        return -3;
    }
    try {
        CloudPtr src = ToPcl(in);
        std::vector<float> axis, point;
        double form = 0.0, radius = 0.0;
        if (!CP::measureCylinderForm(src, GdtFitMethod(fit), distance_threshold,
                                     form, axis, point, radius) ||
            axis.size() < 3 || point.size() < 3)
            return -2;
        out_values[0] = form;
        out_values[1] = (double)point[0];
        out_values[2] = (double)point[1];
        out_values[3] = (double)point[2];
        out_values[4] = (double)axis[0];
        out_values[5] = (double)axis[1];
        out_values[6] = (double)axis[2];
        out_values[7] = radius;
        *out_value_count = kNeeded;
        return 0;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 位置度偏差表（params = [match_radius, 理论孔位 x0,y0,...]；out_values 4T/位，
// 按理论位顺序 [dx,dy,dist,measured_idx]，未配对 idx=-1，见 api.h 注）
int Point3DAlg_MeasurePositionDeviation(const Point3DAlg_PointCloud* measured,
                                        const double* params, int param_count,
                                        double* out_values, int values_capacity,
                                        int* out_value_count)
{
    if (!out_value_count)
        return -1;
    *out_value_count = 0;
    const int rcIn = CheckInOnly(measured);
    if (rcIn != 0)
        return rcIn;
    // params = [match_radius, x0,y0, ...]：1 + 2T（T = 理论孔位数，>=1）
    if (!params || param_count < 3 || (param_count - 1) % 2 != 0)
        return -3;
    const int tCnt = (param_count - 1) / 2;
    if (!(params[0] >= 0.0))
        return -3;
    std::vector<shapely::Point2d> theoretical;
    theoretical.reserve((size_t)tCnt);
    for (int i = 0; i < tCnt; ++i) {
        const double x = params[1 + (size_t)i * 2];
        const double y = params[2 + (size_t)i * 2];
        if (!std::isfinite(x) || !std::isfinite(y))
            return -3;
        theoretical.push_back({ x, y });
    }
    constexpr int kPerItem = 4;   // [dx, dy, dist, measured_idx]
    const int needed = tCnt * kPerItem;
    if (!out_values || values_capacity < needed) {
        *out_value_count = needed;   // 两段式
        return -3;
    }
    try {
        // 实测圆心点云 → 2D 列表：逐点取 XY；非有限坐标剔除（不参与配对），
        // 全部被剔除 → -2（无有效实测）
        CloudPtr src = ToPcl(measured);
        std::vector<shapely::Point2d> measuredPts;
        measuredPts.reserve(src->size());
        for (const auto& q : src->points) {
            if (std::isfinite(q.x) && std::isfinite(q.y))
                measuredPts.push_back({ (double)q.x, (double)q.y });
        }
        if (measuredPts.empty())
            return -2;
        std::vector<shapely::PositionDeviation> pairs;
        const int matched =
            CP::measurePositionDeviation(theoretical, measuredPts, params[0], pairs);
        if (matched < 0)
            return -3;   // 底层唯一失败口径 = match_radius<0（入口已拒，防御）
        // 输出按理论位顺序；unpaired（measured=-1）→ dx/dy/dist = 0 + idx = -1
        for (size_t i = 0; i < pairs.size(); ++i) {
            const shapely::PositionDeviation& it = pairs[i];
            const size_t base = i * (size_t)kPerItem;
            out_values[base + 0] = (it.measured >= 0) ? it.dx : 0.0;
            out_values[base + 1] = (it.measured >= 0) ? it.dy : 0.0;
            out_values[base + 2] = (it.measured >= 0) ? it.dist : 0.0;
            out_values[base + 3] = (double)it.measured;
        }
        *out_value_count = needed;
        return 0;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 平面有符号残差数组（residual = n·p + d 逐点，n 不归一时内部除 |n|；
// out_residuals 库 malloc 长度 = in->count，非有限点输出 NaN）
int Point3DAlg_PlaneResiduals(const Point3DAlg_PointCloud* in,
                              const double* params, int param_count,
                              float** out_residuals, int* out_residual_count)
{
    if (!out_residuals || !out_residual_count)
        return -1;
    *out_residuals = nullptr;
    *out_residual_count = 0;
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (!params || param_count != 4)
        return -3;
    const double len = std::sqrt(params[0] * params[0] + params[1] * params[1] +
                                 params[2] * params[2]);
    if (!(len >= 1e-12))
        return -3;   // 法向零向量
    for (int i = 0; i < 4; ++i) {
        if (!std::isfinite(params[i]))
            return -3;
    }
    try {
        const float plane[4] = { (float)params[0], (float)params[1],
                                 (float)params[2], (float)params[3] };
        std::vector<float> residuals;
        if (!CP::planeResiduals(ToPcl(in), plane, residuals))
            return -2;
        float* buf = (float*)malloc(residuals.size() * sizeof(float));
        if (!buf)
            return -4;
        std::copy(residuals.begin(), residuals.end(), buf);
        *out_residuals = buf;
        *out_residual_count = (int)residuals.size();
        return 0;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 点到闭合网格带符号距离（内负外正，斜射线穿越奇偶定符号；out_distances
// 库 malloc 长度 = in->count，非有限点输出 NaN；暴力 O(n·f)，见 api.h 注）
int Point3DAlg_MeasurePointToMeshSignedDistance(const Point3DAlg_PointCloud* in,
                                                const Point3DAlg_Mesh* mesh,
                                                float** out_distances, int* out_distance_count)
{
    if (!out_distances || !out_distance_count)
        return -1;
    *out_distances = nullptr;
    *out_distance_count = 0;
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    const shapely::Mesh3d m = MeshFromC(mesh);
    if (!m.valid)
        return -1;   // mesh 缺失/字段缺失/空 → 参数错误（与 MeshOp 同判定）
    try {
        const std::vector<float> dists =
            CP::measurePointToMeshSignedDistance(ToPcl(in), m);
        if (dists.empty())
            return -2;
        float* buf = (float*)malloc(dists.size() * sizeof(float));
        if (!buf)
            return -4;
        std::copy(dists.begin(), dists.end(), buf);
        *out_distances = buf;
        *out_distance_count = (int)dists.size();
        return 0;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// =====================================================================
// 法线估计（1.2.0 P2；输出 N×4 [nx,ny,nz,curvature]，见 api.h §9.11a）
// =====================================================================

// 法线估计（0=KNN k>=3 1=radius>0 邻居上限 100；out_normals 库 malloc，
// N×4 布局 [nx,ny,nz,curvature]，与输入逐点一一对应，FreeBuffer 释放）
int Point3DAlg_EstimateNormals(const Point3DAlg_PointCloud* in, int method,
                               double param, float** out_normals, int* out_count)
{
    if (!out_normals || !out_count)
        return -1;
    *out_normals = nullptr;
    *out_count = 0;
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (method < 0 || method > 1)
        return -3;
    try {
        CloudPtr src = ToPcl(in);
        pcl::PointCloud<pcl::Normal>::Ptr normals;
        if (method == 0) {          // KNN：param = k（>=3）
            const int k = (int)std::lround(param);
            if (k < 3)
                return -3;
            normals = CP::featureNormalEstimation(src, k);
        } else {                    // radius：param = 半径（>0），邻居上限 100
            if (!(param > 0.0))
                return -3;
            normals = CP::featureNormalEstimationRadius(src, param, 100);
        }
        if (!normals || normals->size() != (size_t)in->count)
            return -2;
        const size_t nCnt = normals->size();
        float* buf = (float*)malloc(nCnt * 4 * sizeof(float));
        if (!buf)
            return -4;
        for (size_t i = 0; i < nCnt; ++i) {
            const pcl::Normal& n = (*normals)[i];
            buf[i * 4 + 0] = n.normal_x;
            buf[i * 4 + 1] = n.normal_y;
            buf[i * 4 + 2] = n.normal_z;
            buf[i * 4 + 3] = n.curvature;
        }
        *out_normals = buf;
        *out_count = (int)nCnt;
        return 0;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// =====================================================================
// 特征描述（1.2.0 P2；desc_type/param/out_dim 布局表见 api.h §9.11b）
// =====================================================================

// 特征描述（0=FPFH dim33 1=逐点协方差 dim9 2=马氏距离 dim1 3=最近邻距离 dim1；
// out_features 库 malloc count*dim 个，FreeBuffer 释放；布局见 api.h §9.11b 表）
int Point3DAlg_ComputeFeature(const Point3DAlg_PointCloud* in, int desc_type,
                              double param, float** out_features,
                              int* out_dim, int* out_count)
{
    if (!out_features || !out_dim || !out_count)
        return -1;
    *out_features = nullptr;
    *out_dim = 0;
    *out_count = 0;
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (desc_type < 0 || desc_type > 3)
        return -3;
    try {
        CloudPtr src = ToPcl(in);
        const size_t nCnt = src->size();
        std::vector<float> feats;
        int dim = 1;
        switch (desc_type) {
        case 0: {   // FPFH：33 维/点；法线内部 KNN k=10 估计（固定口径）
            if (!(param > 0.0))
                return -3;
            pcl::PointCloud<pcl::Normal>::Ptr normals = CP::featureNormalEstimation(src, 10);
            if (!normals || normals->size() != nCnt)
                return -2;
            pcl::PointCloud<pcl::FPFHSignature33>::Ptr fpfh =
                CP::featureFPFH(src, normals, param);
            if (!fpfh || fpfh->size() != nCnt)
                return -2;
            dim = 33;
            feats.resize(nCnt * 33);
            for (size_t i = 0; i < nCnt; ++i)
                for (int d = 0; d < 33; ++d)
                    feats[i * 33 + (size_t)d] = (*fpfh)[i].histogram[d];
            break;
        }
        case 1: {   // 协方差：9 维/点（3x3 行主序）
            const int k = (int)std::lround(param);
            if (k < 3)
                return -3;
            std::vector<std::array<float, 9>> covs;
            if (!CP::featureCovariances(src, k, covs) || covs.size() != nCnt)
                return -2;
            dim = 9;
            feats.resize(nCnt * 9);
            for (size_t i = 0; i < nCnt; ++i)
                for (int d = 0; d < 9; ++d)
                    feats[i * 9 + (size_t)d] = covs[i][(size_t)d];
            break;
        }
        case 2: {   // 马氏距离：1 维/点（点数 >=4 且全有限，否则底层拒绝）
            std::vector<double> dists;
            if (!CP::featureMahalanobisDistance(src, dists) || dists.size() != nCnt)
                return -2;
            dim = 1;
            feats.resize(nCnt);
            for (size_t i = 0; i < nCnt; ++i)
                feats[i] = (float)dists[i];
            break;
        }
        default: {  // 最近邻距离：1 维/点（param = 第 k 近邻，>=1）
            const int k = (int)std::lround(param);
            if (k < 1)
                return -3;
            const std::vector<float> d = CP::featureNearestNeighborDistance(src, k);
            if (d.size() != nCnt)
                return -2;
            dim = 1;
            feats = d;
            break;
        }
        }
        float* buf = (float*)malloc(feats.size() * sizeof(float));
        if (!buf)
            return -4;
        std::copy(feats.begin(), feats.end(), buf);
        *out_features = buf;
        *out_dim = dim;
        *out_count = (int)nCnt;
        return 0;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// =====================================================================
// 关键点检测（1.2.0 P2；type/参数映射见 api.h §9.11c）
// =====================================================================

// 关键点检测（0=Harris3D：radius>0/threshold>=0；1=ISS3D：radius=salient>0/
// threshold=non_max>0；0 检出 → -2，out 点云 FreeCloud 释放）
int Point3DAlg_DetectKeypoints(const Point3DAlg_PointCloud* in, int type,
                               double radius, double threshold,
                               Point3DAlg_PointCloud* out)
{
    // in == out 别名传入 → -1（与 FilterCloud 等的 CheckIn 口径一致）。
    // 必须在 ResetOut 之前判：先清零会把 in->xyz 置空且指针丢失（泄漏），
    // 输入数据在返回 -1 前就被破坏
    if (!out || in == out)
        return -1;
    ResetOut(out);
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (type < 0 || type > 1)
        return -3;
    // Harris3D：radius>0 / threshold>=0；ISS3D：radius=salient>0 /
    // threshold=non_max>0（见 api.h 参数映射表）
    if (type == 0) {
        if (!(radius > 0.0) || !(threshold >= 0.0))
            return -3;
    } else {
        if (!(radius > 0.0) || !(threshold > 0.0))
            return -3;
    }
    try {
        CloudPtr src = ToPcl(in);
        CloudPtr kp = (type == 0) ? CP::keypointHarris3D(src, radius, threshold)
                                  : CP::keypointISS3D(src, radius, threshold);
        if (!kp || kp->empty())
            return -2;   // 0 关键点
        const int rc = FromPcl(kp, out);
        return (rc == 0) ? 0 : rc;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// =====================================================================
// 表面重建（1.2.0 P2；type/params 布局表见 api.h §9.12）
// =====================================================================

// 表面重建 9 type（0=convexHull 1=concaveHull 2=MLS 3=Poisson 4=greedyProjection
// 5/6=marchingCubes 7=gridProjection 8=organizedFastMesh 恒 -2；type3~7 内部
// 自动估法线 + MST 朝向一致化；params 布局以 api.h §9.12 表为准）
int Point3DAlg_ReconstructSurface(const Point3DAlg_PointCloud* in, int type,
                                  const double* params, int param_count,
                                  Point3DAlg_Mesh* out_mesh)
{
    if (!out_mesh)
        return -1;
    ResetMesh(out_mesh);
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (type < 0 || type > 8)
        return -3;
    const double* p = params;
    const int n = param_count;
    try {
        CloudPtr src = ToPcl(in);
        shapely::Mesh3d mesh;   // valid=false 默认 → 映射 -2
        switch (type) {
        case 0: {   // convexHull：本层直接调 PCL（CloudProcessor 同名算子只回顶点云）
            // api.h §9.12：params 数量不符 → -3；type 0 为"无参数"，多传参数
            // 同样属于布局不符（缺陷实测：原实现未校验 n，传 1 个参数仍返回 0）。
            if (n != 0) return -3;
            pcl::ConvexHull<pcl::PointXYZ> hull;   // M10 白名单：Q15 二期下沉项
            hull.setInputCloud(src);
            pcl::PointCloud<pcl::PointXYZ> hullPts;
            std::vector<pcl::Vertices> polys;
            hull.reconstruct(hullPts, polys);
            mesh = HullMeshFromResult(hullPts, polys);
            break;
        }
        case 1: {   // concaveHull：[alpha] 必填（>0）
            if (!p || n != 1) return -3;
            if (!(p[0] > 0.0)) return -3;
            pcl::ConcaveHull<pcl::PointXYZ> hull;  // M10 白名单：Q15 二期下沉项
            hull.setInputCloud(src);
            hull.setAlpha(p[0]);
            pcl::PointCloud<pcl::PointXYZ> hullPts;
            std::vector<pcl::Vertices> polys;
            hull.reconstruct(hullPts, polys);
            mesh = HullMeshFromResult(hullPts, polys);
            break;
        }
        case 2: {   // MLS：[radius] 必填 + [order]/[voxel] 可选；输出仅顶点
            if (!p || n < 1 || n > 3) return -3;
            if (!(p[0] > 0.0)) return -3;
            const int order = (n >= 2) ? ParamInt(p, 1) : 2;
            if (order < 1) return -3;
            const double voxel = (n >= 3) ? p[2] : 0.0;
            CloudPtr smooth = CP::surfaceSmoothMLS(src, p[0], order, voxel, nullptr);
            if (!smooth || smooth->empty())
                return -2;
            // MLS 是点云算子：Mesh 出参只装顶点（face_count=0，api.h 已注明）
            for (const pcl::PointXYZ& q : smooth->points)
                mesh.vertices.push_back(shapely::Point3d{ (double)q.x, (double)q.y,
                                                          (double)q.z });
            mesh.valid = !mesh.vertices.empty();
            break;
        }
        case 3: {   // Poisson：法线自动估计 + 朝向一致化（§9.12 强制约束）
            if (n < 0 || n > 3) return -3;
            const int depth = (n >= 1) ? ParamInt(p, 0) : 9;
            const int isoDivide = (n >= 2) ? ParamInt(p, 1) : 8;
            const double samples = (n >= 3) ? p[2] : 1.0;
            if (depth < 2) return -3;
            if (isoDivide < 1) return -3;
            if (!(samples > 0.0)) return -3;
            pcl::PointCloud<pcl::Normal>::Ptr normals = EstimateOrientedNormals(src);
            if (!normals)
                return -2;
            mesh = CP::surfacePoisson(src, normals, depth, isoDivide, samples);
            break;
        }
        case 4: {   // greedyProjection：[search_radius] 必填 + [mu]/[max_nb] 可选
            if (!p || n < 1 || n > 3) return -3;
            if (!(p[0] > 0.0)) return -3;
            const double mu = (n >= 2) ? p[1] : 2.5;
            const int maxNb = (n >= 3) ? ParamInt(p, 2) : 100;
            if (!(mu > 0.0) || maxNb < 3) return -3;
            pcl::PointCloud<pcl::Normal>::Ptr normals = EstimateOrientedNormals(src);
            if (!normals)
                return -2;
            mesh = CP::surfaceGreedyProjection(src, normals, p[0], mu, maxNb);
            break;
        }
        case 5: {   // marchingCubes（Hoppe）：[resolution] 可选（>=8，默认 64）
            if (n < 0 || n > 1) return -3;
            const int res = (n >= 1) ? ParamInt(p, 0) : 64;
            if (res < 8) return -3;
            pcl::PointCloud<pcl::Normal>::Ptr normals = EstimateOrientedNormals(src);
            if (!normals)
                return -2;
            mesh = CP::surfaceMarchingCubes(src, normals, res);
            break;
        }
        case 6: {   // marchingCubesRBF：[resolution]/[off_surface_epsilon] 可选
            if (n < 0 || n > 2) return -3;
            const int res = (n >= 1) ? ParamInt(p, 0) : 64;
            const double eps = (n >= 2) ? p[1] : 0.1;
            if (res < 8) return -3;
            if (!(eps > 0.0)) return -3;
            pcl::PointCloud<pcl::Normal>::Ptr normals = EstimateOrientedNormals(src);
            if (!normals)
                return -2;
            mesh = CP::surfaceMarchingCubesRBF(src, normals, res, eps);
            break;
        }
        case 7: {   // gridProjection：[resolution] 必填（>0）+ [padding] 可选
            if (!p || n < 1 || n > 2) return -3;
            if (!(p[0] > 0.0)) return -3;
            const int padding = (n >= 2) ? ParamInt(p, 1) : 1;
            if (padding < 0 || padding > 3) return -3;
            pcl::PointCloud<pcl::Normal>::Ptr normals = EstimateOrientedNormals(src);
            if (!normals)
                return -2;
            mesh = CP::surfaceGridProjection(src, normals, p[0], padding);
            break;
        }
        default: {  // organizedFastMesh：SoA 容器恒无序（height=1）→ 底层必拒绝
            if (n < 0 || n > 2) return -3;
            const int tps = (n >= 1) ? ParamInt(p, 0) : 1;
            const bool adaptive = (n >= 2) ? (p[1] != 0.0) : true;
            if (tps < 1) return -3;
            mesh = CP::surfaceOrganizedFastMesh(src, tps, adaptive);
            break;
        }
        }
        if (!mesh.valid || mesh.vertices.empty())
            return -2;   // 重建失败/空网格（含 type 8 有序点云限制）
        const int rcM = MeshToC(mesh, out_mesh);
        return (rcM == 0) ? 0 : rcM;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 释放 Point3DAlg_Mesh（NULL 安全；只用于本库分配的缓冲）
void Point3DAlg_FreeMesh(Point3DAlg_Mesh* mesh)
{
    if (!mesh)
        return;
    free(mesh->vertices);
    free(mesh->faces);
    ResetMesh(mesh);
}

// =====================================================================
// 网格处理与度量（1.2.0 P2；op/params/出参分流表见 api.h）
// =====================================================================

// 网格处理与度量 8 op（0=平滑 1=抽稀 2=OBB 裁剪 → out_mesh；3=面积 4=体积 →
// out_scalar；5=点距 6=面法线 7=顶点法线 → out_array；出参分流表见 api.h 注）
int Point3DAlg_MeshOp(const Point3DAlg_Mesh* in, int op,
                      const double* params, int param_count,
                      Point3DAlg_Mesh* out_mesh, double* out_scalar,
                      float** out_array, int* out_array_count)
{
    // 入参统一预清零（出参按 op 只填相关项；错误路径保持已清零状态）
    if (out_mesh)
        ResetMesh(out_mesh);
    if (out_array)
        *out_array = nullptr;
    if (out_array_count)
        *out_array_count = 0;
    if (!in)
        return -1;
    if (op < 0 || op > 7)
        return -3;
    // 输入网格有效性（api.h 口径：无效网格 → -2；NULL → -1）
    if (!in->vertices || in->vertex_count <= 0 || !in->faces || in->face_count <= 0)
        return -2;
    // op 所需出参就位检查
    if ((op <= 2 && !out_mesh) ||
        ((op == 3 || op == 4) && !out_scalar) ||
        (op >= 5 && (!out_array || !out_array_count)))
        return -1;
    const double* p = params;
    const int n = param_count;
    try {
        switch (op) {
        case 0: {   // laplacianSmooth：[iterations>=1, lambda(0,1)] 必填 2 个
            if (!p || n != 2) return -3;
            const int iters = ParamInt(p, 0);
            if (iters < 1 || !(p[1] > 0.0) || p[1] > 1.0) return -3;
            const shapely::Mesh3d smooth =
                CP::surfaceMeshLaplacianSmooth(MeshFromC(in), iters, p[1]);
            if (!smooth.valid || smooth.triangles.empty())
                return -2;
            const int rcM = MeshToC(smooth, out_mesh);
            return (rcM == 0) ? 0 : rcM;
        }
        case 1: {   // clusterDecimate：[cell>0] 必填 1 个
            if (!p || n != 1) return -3;
            if (!(p[0] > 0.0)) return -3;
            const shapely::Mesh3d dec = CP::surfaceMeshClusterDecimate(MeshFromC(in), p[0]);
            if (!dec.valid || dec.triangles.empty())
                return -2;
            const int rcM = MeshToC(dec, out_mesh);
            return (rcM == 0) ? 0 : rcM;
        }
        case 2: {   // cropByOBB：15 个 = center3 + extents3(半长>0) + rot9
            if (!p || n != 15) return -3;
            if (!(p[3] > 0.0) || !(p[4] > 0.0) || !(p[5] > 0.0)) return -3;
            shapely::OBB3d box;
            box.center = shapely::Point3d{ p[0], p[1], p[2] };
            box.extents[0] = p[3];
            box.extents[1] = p[4];
            box.extents[2] = p[5];
            for (int i = 0; i < 9; ++i)
                box.rotation[i] = p[6 + i];
            box.valid = true;
            const shapely::Mesh3d cropped = CP::meshCropByOBB(MeshFromC(in), box);
            if (!cropped.valid || cropped.triangles.empty())
                return -2;
            const int rcM = MeshToC(cropped, out_mesh);
            return (rcM == 0) ? 0 : rcM;
        }
        case 3:     // area：总表面积
            *out_scalar = CP::measureMeshArea(MeshFromC(in));
            return 0;
        case 4:     // volume：有向体积（仅闭合水密网格有物理意义）
            *out_scalar = CP::measureMeshVolume(MeshFromC(in));
            return 0;
        case 5: {   // pointToMeshDistance：params=查询点 [x,y,z,...]（3N 个）
            if (!p || n < 3 || (n % 3) != 0) return -3;
            const int nPts = n / 3;
            CloudPtr query(new CloudXYZ);
            query->reserve((size_t)nPts);
            for (int i = 0; i < nPts; ++i)
                query->push_back(pcl::PointXYZ((float)p[(size_t)i * 3 + 0],
                                               (float)p[(size_t)i * 3 + 1],
                                               (float)p[(size_t)i * 3 + 2]));
            const std::vector<float> dists =
                CP::measurePointToMeshDistance(query, MeshFromC(in));
            if (dists.size() != (size_t)nPts)
                return -2;
            float* buf = (float*)malloc(dists.size() * sizeof(float));
            if (!buf)
                return -4;
            std::copy(dists.begin(), dists.end(), buf);
            *out_array = buf;
            *out_array_count = nPts;
            return 0;
        }
        case 6: {   // faceNormals：3F 个 float（每面 [nx,ny,nz]，退化面 = 0）
            const std::vector<float> fn = CP::meshFaceNormals(MeshFromC(in));
            if (fn.empty())
                return -2;
            const int nFaces = (int)(fn.size() / 3);
            float* buf = (float*)malloc(fn.size() * sizeof(float));
            if (!buf)
                return -4;
            std::copy(fn.begin(), fn.end(), buf);
            *out_array = buf;
            *out_array_count = nFaces;
            return 0;
        }
        default: {  // vertexNormals：3V 个 float（面积加权平均）
            const std::vector<float> vn = CP::meshVertexNormals(MeshFromC(in));
            if (vn.empty())
                return -2;
            const int nVerts = (int)(vn.size() / 3);
            float* buf = (float*)malloc(vn.size() * sizeof(float));
            if (!buf)
                return -4;
            std::copy(vn.begin(), vn.end(), buf);
            *out_array = buf;
            *out_array_count = nVerts;
            return 0;
        }
        }
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// =====================================================================
// 3D→2D 桥接（1.2.0 P2；HeightMap 容器布局见 api.h §9.13）
// =====================================================================

// 点云 XY 栅格化高度图（mode 0=最高 z 1=最低 2=均值 3=点计数密度；cell>0，
// 上限 2000 万格；out cells/mask 库 malloc，FreeHeightMap 释放）
int Point3DAlg_CloudToHeightMap(const Point3DAlg_PointCloud* in,
                                double cell, int mode,
                                Point3DAlg_HeightMap* out)
{
    if (!out)
        return -1;
    ResetHm(out);
    const int rcIn = CheckInOnly(in);
    if (rcIn != 0)
        return rcIn;
    if (!(cell > 0.0))
        return -3;
    if (mode < 0 || mode > 3)
        return -3;
    try {
        const shapely::HeightMap hm = CP::cloudToHeightMap(ToPcl(in), cell, mode);
        if (!hm.valid)
            return -2;   // 无有效点 / 超 2000 万格上限
        const int rcH = HeightMapToC(hm, out);
        return (rcH == 0) ? 0 : rcH;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 高度图反向点云化（每有效格一格心点：x=x0+(col+0.5)*cell、y=y0+(row+0.5)*cell、
// z=cells 值；out 用 FreeCloud 释放）
int Point3DAlg_HeightMapToCloud(const Point3DAlg_HeightMap* hm,
                                Point3DAlg_PointCloud* out)
{
    if (!out)
        return -1;
    ResetOut(out);
    if (!hm)
        return -1;
    if (!hm->cells || !hm->mask)
        return -1;   // 结构字段不一致
    if (hm->valid == 0 || hm->width <= 0 || hm->height <= 0)
        return -2;
    try {
        shapely::HeightMap cppHm;
        if (!HeightMapFromC(hm, cppHm))
            return -1;
        CloudPtr cloud = CP::heightMapToCloud(cppHm);
        if (!cloud || cloud->empty())
            return -2;   // 无有效格
        const int rc = FromPcl(cloud, out);
        return (rc == 0) ? 0 : rc;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 厚度图（上云每格最高 z − 下云每格最低 z，栅格范围 = 两云 XY 包围盒并集；
// 负厚度保留不钳制；cell>0，上限同 CloudToHeightMap）
int Point3DAlg_ThicknessMap(const Point3DAlg_PointCloud* top,
                            const Point3DAlg_PointCloud* bottom,
                            double cell, Point3DAlg_HeightMap* out)
{
    if (!out)
        return -1;
    ResetHm(out);
    const int rcTop = CheckInOnly(top);
    if (rcTop != 0)
        return rcTop;
    const int rcBot = CheckInOnly(bottom);
    if (rcBot != 0)
        return rcBot;
    if (!(cell > 0.0))
        return -3;
    try {
        const shapely::HeightMap hm = CP::thicknessMap(ToPcl(top), ToPcl(bottom), cell);
        if (!hm.valid)
            return -2;
        const int rcH = HeightMapToC(hm, out);
        return (rcH == 0) ? 0 : rcH;
    } catch (const std::exception&) {
        return -99;
    } catch (...) {
        return -99;
    }
}

// 释放 Point3DAlg_HeightMap（NULL 安全；只用于本库分配的缓冲）
void Point3DAlg_FreeHeightMap(Point3DAlg_HeightMap* hm)
{
    if (!hm)
        return;
    free(hm->cells);
    free(hm->mask);
    ResetHm(hm);
}
