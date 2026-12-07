// [L2 原子 / G5 下沉] CloudFilter 的 PCL 直调算子实现载体。
// 来源：能力层 Point3DAlg_CloudOps.cpp 的 FilterCloud method 11/12/13（Q15）。
// 只搬代码不改参数：同一 PCL 对象、同一阈值口径，结果逐位一致（§6.2 / K9）。
// 成员声明在 CloudProcessorImpl.h；本 TU 只显式实例化新增成员，不重复实例化整类。
#include "CloudProcessorImpl.h"
#include "AlgoTypes.h"

#include <pcl/filters/conditional_removal.h>
#include <pcl/filters/median_filter.h>
#include <pcl/filters/grid_minimum.h>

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

} // namespace shapely
