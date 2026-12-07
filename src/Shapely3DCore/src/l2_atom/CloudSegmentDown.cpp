// [L2 原子 / G5 下沉] CloudSegment 的 PCL 直调分割算子实现载体。
// 来源：能力层 Point3DAlg_CloudOps.cpp 的 SegmentCloud method 6/7（Q15）。
// 只搬代码不改参数：同一 PCL 对象、同一阈值口径，结果逐位一致（§6.2 / K9）。
#include "CloudProcessorImpl.h"
#include "AlgoTypes.h"

#include <pcl/segmentation/progressive_morphological_filter.h>
#include <pcl/segmentation/min_cut_segmentation.h>

#include <cmath>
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

} // namespace shapely
