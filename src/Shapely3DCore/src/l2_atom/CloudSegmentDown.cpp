// [L2 原子 / G5 下沉] CloudSegment 的 PCL 直调分割算子实现载体。
// 来源：能力层 Point3DAlg_CloudOps.cpp 的 SegmentCloud method 6/7（Q15）。
// 只搬代码不改参数：同一 PCL 对象、同一阈值口径，结果逐位一致（§6.2 / K9）。
#include "CloudProcessorImpl.h"
#include "AlgoTypes.h"

#include <pcl/segmentation/progressive_morphological_filter.h>
#include <pcl/segmentation/min_cut_segmentation.h>
#include <pcl/segmentation/segment_differences.h>
#include <pcl/segmentation/extract_polygonal_prism_data.h>

#include <pcl/features/boundary.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

namespace shapely {

// ---------------------------------------------------------------------------
// SegmentCloud method 6：PMF 渐进形态学地面分割
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::segmentGroundPlane(const CloudConstPtr& src,
                                                   int max_window_size, double slope,
                                                   double initial_distance, double max_distance,
                                                   double cell_size,
                                                   std::vector<CloudPtr>& out_parts)
{
    out_parts.clear();
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (max_window_size < 1 || !(slope > 0.0) || !(initial_distance > 0.0) ||
        !(max_distance > 0.0) || !(cell_size > 0.0))
        return ALGO_ERR_PARAM;

    pcl::ProgressiveMorphologicalFilter<PointT> pmf;
    pmf.setInputCloud(src);
    pmf.setMaxWindowSize(max_window_size);
    pmf.setSlope((float)slope);
    pmf.setInitialDistance((float)initial_distance);
    pmf.setMaxDistance((float)max_distance);
    pmf.setCellSize((float)cell_size);
    std::vector<int> groundIdx;
    pmf.extract(groundIdx);
    if (groundIdx.empty())
        return ALGO_ERR_EMPTY;   // 全部点被判非地面（或全空）→ 地面段为空无意义

    std::vector<char> isGround((size_t)src->size(), 0);
    for (int i : groundIdx) {
        if (i < 0 || (size_t)i >= src->size())
            return ALGO_ERR_EMPTY;   // 契约外索引（防御，与能力层同口径）
        isGround[(size_t)i] = 1;
    }
    std::vector<int> ground, nonground;
    ground.reserve(groundIdx.size());
    nonground.reserve(src->size() - groundIdx.size());
    for (size_t i = 0; i < src->size(); ++i)
        (isGround[i] ? ground : nonground).push_back((int)i);

    CloudPtr g = extractByIndices(src, ground);
    if (!g)
        return ALGO_ERR_EMPTY;
    out_parts.push_back(g);
    // 非地面段允许为空（全部点都是地面）——空段照常入列；extractByIndices 对空
    // 索引返回 nullptr，必须兜底为空云（能力层 FromPcl 不接受空指针）。
    CloudPtr rest = extractByIndices(src, nonground);
    out_parts.push_back(rest ? rest : CloudPtr(new pcl::PointCloud<PointT>));
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// SegmentCloud method 7：MinCut 图割前景分割
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::segmentMinCut(const CloudConstPtr& src, double sigma,
                                              double source_weight, double search_radius,
                                              const std::vector<Point3d>& foreground_seeds,
                                              CloudPtr& out_foreground)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (!(sigma > 0.0) || !(source_weight > 0.0) || !(search_radius > 0.0) ||
        foreground_seeds.empty())
        return ALGO_ERR_PARAM;
    for (const Point3d& s : foreground_seeds)
        if (!std::isfinite(s.x) || !std::isfinite(s.y) || !std::isfinite(s.z))
            return ALGO_ERR_PARAM;

    // 无独立 compute()（1.9.1/1.15.1 同）——extract() 即启动算法；clusters[0]=背景、
    // clusters[1]=前景；多个种子仍归一个 object 簇，只输出 clusters[1]。
    pcl::MinCutSegmentation<PointT> mc;
    mc.setInputCloud(src);
    mc.setSigma(sigma);
    mc.setSourceWeight(source_weight);
    mc.setRadius(search_radius);   // 参数名是 setRadius（非 setSearchRadius；两版同）
    CloudPtr seeds(new pcl::PointCloud<PointT>);
    seeds->reserve(foreground_seeds.size());
    for (const Point3d& s : foreground_seeds) {
        PointT p{};
        p.x = (float)s.x;
        p.y = (float)s.y;
        p.z = (float)s.z;
        seeds->push_back(p);
    }
    seeds->width = (uint32_t)seeds->size();
    seeds->height = 1;
    mc.setForegroundPoints(seeds);
    std::vector<pcl::PointIndices> clusters;
    mc.extract(clusters);
    if (clusters.size() < 2 || clusters[1].indices.empty())
        return ALGO_ERR_EMPTY;   // 图割 0 前景点（种子落在空区域/图构建失败）

    CloudPtr fg = extractByIndices(src, clusters[1].indices);
    if (!fg)
        return ALGO_ERR_EMPTY;
    out_foreground = fg;
    return ALGO_OK;
}

// 只显式实例化本 TU 新增的两个成员；其余成员的实例化留在 CloudProcessor.cpp。
template int CloudProcessorImpl<pcl::PointXYZ>::segmentGroundPlane(
    const CloudConstPtr&, int, double, double, double, double, std::vector<CloudPtr>&);
template int CloudProcessorImpl<pcl::PointXYZI>::segmentGroundPlane(
    const CloudConstPtr&, int, double, double, double, double, std::vector<CloudPtr>&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::segmentGroundPlane(
    const CloudConstPtr&, int, double, double, double, double, std::vector<CloudPtr>&);

template int CloudProcessorImpl<pcl::PointXYZ>::segmentMinCut(
    const CloudConstPtr&, double, double, double, const std::vector<Point3d>&, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::segmentMinCut(
    const CloudConstPtr&, double, double, double, const std::vector<Point3d>&, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::segmentMinCut(
    const CloudConstPtr&, double, double, double, const std::vector<Point3d>&, CloudPtr&);

// ---------------------------------------------------------------------------
// 1.10.0 批次（Q16）：SegmentCloud method 8 / ExtractCloud method 5 的 PCL 直调。
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// SegmentCloud method 8：双云差异分割（PCL SegmentDifferences）
// 保留 source 中与 target 最近邻距离 > threshold 的点（阈值 = 欧氏距离，
// PCL 内部比较的是平方距离——setDistanceThreshold 传的即平方值）。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::segmentDifferences(const CloudConstPtr& source,
                                                   const CloudConstPtr& target,
                                                   double threshold, CloudPtr& out)
{
    if (!source || !target)
        return ALGO_ERR_NULL;
    if (source->empty() || target->empty())
        return ALGO_ERR_EMPTY;
    if (!(threshold > 0.0))
        return ALGO_ERR_PARAM;

    pcl::SegmentDifferences<PointT> sd;
    sd.setInputCloud(source);
    sd.setTargetCloud(target);
    sd.setDistanceThreshold(threshold * threshold);
    CloudPtr dst(new pcl::PointCloud<PointT>);
    sd.segment(*dst);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// ExtractCloud method 5：多边形棱柱提取（PCL ExtractPolygonalPrismData）
// polygon_xy 为底面多边形顶点（XY 投影构造 2D 平面凸包式棱柱底面，
// 点序任意——PCL 只要求平面点序列）；z_min/z_max 为相对底面平面的**有向**
// 高度带（z_max > z_min；PCL 按视点 (0,0,0) 翻转法线后取带符号距离，
// 底面在 z=0、物体朝 +Z 时 viewpoint 默认即正确朝向）。输出棱柱内点云。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::extractPolygonalPrism(const CloudConstPtr& src,
                                                      const std::vector<Point2d>& polygon_xy,
                                                      double z_min, double z_max,
                                                      CloudPtr& out)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (polygon_xy.size() < 3)
        return ALGO_ERR_PARAM;
    if (!(z_max > z_min))
        return ALGO_ERR_PARAM;
    for (const Point2d& v : polygon_xy)
        if (!std::isfinite(v.x) || !std::isfinite(v.y))
            return ALGO_ERR_PARAM;

    // 棱柱底面：把 XY 顶点以 z=0 落成平面点云（PCL 要求 planar hull 点序列）
    CloudPtr hull(new pcl::PointCloud<PointT>);
    hull->resize(polygon_xy.size());
    for (size_t i = 0; i < polygon_xy.size(); ++i) {
        PointT p{};   // 值初始化（附加字段清零——PointXYZI/RGB 不能用 XYZ 赋值）
        p.x = (float)polygon_xy[i].x;
        p.y = (float)polygon_xy[i].y;
        p.z = 0.0f;
        (*hull)[i] = p;
    }
    hull->width = (uint32_t)hull->size();
    hull->height = 1;
    hull->is_dense = true;

    pcl::ExtractPolygonalPrismData<PointT> prism;
    prism.setInputCloud(src);
    prism.setInputPlanarHull(hull);
    prism.setHeightLimits(z_min, z_max);
    pcl::PointIndices inliers;
    prism.segment(inliers);
    if (inliers.indices.empty())
        return ALGO_ERR_EMPTY;

    CloudPtr dst = extractByIndices(src, inliers.indices);
    if (!dst || dst->empty())
        return ALGO_ERR_EMPTY;
    out = dst;
    return ALGO_OK;
}

// 只显式实例化本 TU 新增的成员。
template int CloudProcessorImpl<pcl::PointXYZ>::segmentDifferences(
    const CloudConstPtr&, const CloudConstPtr&, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::segmentDifferences(
    const CloudConstPtr&, const CloudConstPtr&, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::segmentDifferences(
    const CloudConstPtr&, const CloudConstPtr&, double, CloudPtr&);

template int CloudProcessorImpl<pcl::PointXYZ>::extractPolygonalPrism(
    const CloudConstPtr&, const std::vector<Point2d>&, double, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZI>::extractPolygonalPrism(
    const CloudConstPtr&, const std::vector<Point2d>&, double, double, CloudPtr&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::extractPolygonalPrism(
    const CloudConstPtr&, const std::vector<Point2d>&, double, double, CloudPtr&);

// ---------------------------------------------------------------------------
// ExtractCloud method 6：边界点提取（PCL BoundaryEstimation）
// 角度准则：每点在半径邻域内，邻点相对该点视角张开的最大角 >= 阈值 → 边界
// （表面边缘处邻点扇区只覆盖半平面，最大张角大；平面内部邻点环绕四周，
// 最大张角小）。法线内部 KNN 估计（ShadowPoints 同先例——SoA 容器无法传），
// 法线 NaN 的点 PCL 会跳过（boundary_point 置 NaN 标志 → 非边界）。
// 输出 = 边界点索引（升序）。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::extractBoundaryPoints(const CloudConstPtr& src,
                                                      double radius, double angle_deg,
                                                      std::vector<int>& out_indices)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (!(radius > 0.0) || !(angle_deg > 0.0) || angle_deg > 180.0)
        return ALGO_ERR_PARAM;

    typename pcl::PointCloud<pcl::Normal>::Ptr normals = featureNormalEstimation(src, 10);
    if (!normals || normals->size() != src->size())
        return ALGO_ERR_EMPTY;

    pcl::BoundaryEstimation<PointT, pcl::Normal, pcl::Boundary> be;
    be.setInputCloud(src);
    be.setInputNormals(normals);
    be.setRadiusSearch((float)radius);
    be.setAngleThreshold((float)(angle_deg * 3.14159265358979323846 / 180.0));
    typename pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
    be.setSearchMethod(tree);
    pcl::PointCloud<pcl::Boundary> flags;
    be.compute(flags);
    if (flags.size() != src->size())
        return ALGO_ERR_EMPTY;

    out_indices.clear();
    for (size_t i = 0; i < flags.size(); ++i)
        if (flags[i].boundary_point)
            out_indices.push_back((int)i);
    if (out_indices.empty())
        return ALGO_ERR_EMPTY;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// SegmentCloud method 9：Otsu 高度自动分割（自研，无 PCL 对应类）
// z 值 256 格直方图（忽略非有限点）→ 类间方差 σ_B²(t) = ω0·ω1·(μ0−μ1)²
// 最大化 → 阈值。输出阈值上/下两层（各层允许为空——全同高度时阈值 = 该值，
// 与 SegmentCloud method 0 的 [1] 空段契约一致，由能力层兜底入列）。
// 直方图口径与 Image2DAlg OTSU 同核（类间方差最大化），但空间是连续 z 值。
// ---------------------------------------------------------------------------
template <typename PointT>
int CloudProcessorImpl<PointT>::segmentOtsuHeight(const CloudConstPtr& src, int bins,
                                                  CloudPtr& out_above, CloudPtr& out_below,
                                                  double& out_threshold)
{
    if (!src)
        return ALGO_ERR_NULL;
    if (src->empty())
        return ALGO_ERR_EMPTY;
    if (bins < 2 || bins > 1024)
        return ALGO_ERR_PARAM;

    // 有限 z 的 min/max（无有效点 → 无有效结果）
    double zMin = 0.0, zMax = 0.0;
    bool hasFinite = false;
    for (const auto& p : src->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            continue;
        if (!hasFinite) { zMin = zMax = p.z; hasFinite = true; }
        else {
            if (p.z < zMin) zMin = p.z;
            if (p.z > zMax) zMax = p.z;
        }
    }
    if (!hasFinite)
        return ALGO_ERR_EMPTY;

    // 直方图（zMax==zMin 退化：全部点落 0 格，Otsu 阈值 = zMin，上层空）
    std::vector<long long> hist((size_t)bins, 0);
    const double scale = (zMax > zMin)
        ? (double)(bins - 1) / (zMax - zMin) : 0.0;
    for (const auto& p : src->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            continue;
        int b = (int)std::lround((p.z - zMin) * scale);
        if (b < 0) b = 0;
        if (b > bins - 1) b = bins - 1;
        ++hist[(size_t)b];
    }

    // 类间方差最大化（Otsu 1979）：全点数 N、全均值 μT，遍历阈值 t 拆分
    // [0..t]/[t+1..bins-1] 两类，σ_B² = ω0·ω1·(μ0−μ1)² 取最大者。
    const long long total = std::accumulate(hist.begin(), hist.end(), 0LL);
    if (total <= 0)
        return ALGO_ERR_EMPTY;
    double sumAll = 0.0;
    for (int b = 0; b < bins; ++b)
        sumAll += (double)hist[(size_t)b] * (zMin + (double)b / (scale > 0.0 ? scale : 1.0));
    double w0 = 0.0, sum0 = 0.0;
    double bestVar = -1.0;
    int bestT = 0;
    for (int t = 0; t < bins - 1; ++t) {
        w0 += (double)hist[(size_t)t];
        if (w0 <= 0.0) continue;
        const double w1 = (double)total - w0;
        if (w1 <= 0.0) break;
        const double zStep = (scale > 0.0) ? 1.0 / scale : 0.0;
        sum0 += (double)hist[(size_t)t] * (zMin + (double)t * zStep);
        const double mu0 = sum0 / w0;
        const double mu1 = (sumAll - sum0) / w1;
        const double var = (w0 / (double)total) * (w1 / (double)total) * (mu0 - mu1) * (mu0 - mu1);
        if (var > bestVar) { bestVar = var; bestT = t; }
    }
    // 阈值落在 bestT 与 bestT+1 格之间（连续值口径，取格上界）
    const double zStep = (scale > 0.0) ? 1.0 / scale : 0.0;
    out_threshold = zMin + (double)(bestT + 1) * zStep;

    // 两层提取（阈值含边界：z >= threshold 入上层）
    std::vector<int> above, below;
    for (size_t i = 0; i < src->size(); ++i) {
        const auto& p = (*src)[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            continue;
        ((double)p.z >= out_threshold ? above : below).push_back((int)i);
    }
    CloudPtr up = extractByIndices(src, above);
    CloudPtr dn = extractByIndices(src, below);
    if (!up && !dn)
        return ALGO_ERR_EMPTY;
    out_above = up ? up : CloudPtr(new pcl::PointCloud<PointT>);
    out_below = dn ? dn : CloudPtr(new pcl::PointCloud<PointT>);
    return ALGO_OK;
}

// 只显式实例化本 TU 新增的成员。BoundaryEstimation 在 pcl_features.dll 只
// 预编译 PointXYZ/PointXYZI/PointXYZRGBA（导出表实证，PointXYZRGB 无符号
// ——同 FastBilateralFilter 先例），故 RGB 跳过。
template int CloudProcessorImpl<pcl::PointXYZ>::extractBoundaryPoints(
    const CloudConstPtr&, double, double, std::vector<int>&);
template int CloudProcessorImpl<pcl::PointXYZI>::extractBoundaryPoints(
    const CloudConstPtr&, double, double, std::vector<int>&);

template int CloudProcessorImpl<pcl::PointXYZ>::segmentOtsuHeight(
    const CloudConstPtr&, int, CloudPtr&, CloudPtr&, double&);
template int CloudProcessorImpl<pcl::PointXYZI>::segmentOtsuHeight(
    const CloudConstPtr&, int, CloudPtr&, CloudPtr&, double&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::segmentOtsuHeight(
    const CloudConstPtr&, int, CloudPtr&, CloudPtr&, double&);

} // namespace shapely
