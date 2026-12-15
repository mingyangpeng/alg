// BusinessAlg_BumpNgCheck.cpp —— bump 高度 NG 判定（业务编排）。
// 原则：本文件不含任何点云拟合/匹配算法，全部调用 Point3DAlg 的 tools 层内核。

#include "include/BusinessAlg_api.h"
#include "Shapely3DCore.h"                        // CloudAdapter：AlgoCloudSpan → pcl::PointCloud
#include "Point3DAlg/tools/Point3DAlg_DomeFit.h"  // DomeFit / BumpCompare 内核（tools 层，非 C ABI）
#include "Point3DAlg/include/Point3DAlg_api.h"

#include <cstdlib>
#include <vector>

namespace {

// 入口参数校验（与头文件 §5.11「失败状态」逐项对应；NaN 一律按非法处理）。
bool BumpNgParamsValid(const float* ref_xyz, int ref_count,
                       const float* test_xyz, int test_count,
                       double ng_threshold, double match_radius,
                       double height_threshold, double cluster_tolerance)
{
    if (!ref_xyz || !test_xyz)
        return false;
    if (ref_count <= 0 || test_count <= 0)
        return false;
    if (!(match_radius > 0.0))        // 半径必须为正；NaN 在此被拦
        return false;
    if (!(ng_threshold >= 0.0))       // 阈值可为 0（任一偏差即 NG）
        return false;
    if (!(cluster_tolerance > 0.0))
        return false;
    if (!(height_threshold >= 0.0))
        return false;
    return true;
}

} // namespace

int BusinessAlg_BumpNgCheck(const float* ref_xyz, int ref_count,
                            const float* test_xyz, int test_count,
                            double ng_threshold, double match_radius,
                            double height_threshold, double cluster_tolerance,
                            float** out_xyz, int* out_count,
                            BusinessAlg_BumpNgStats* out_stats)
{
    // 宿主未调用 Init 时在此补做一次握手（std::once_flag 保证只执行一次）。
    if (BusinessAlg_Init() != ALGO_OK)
        return ALGO_ERR_PARAM;
    // 输出三路必填；-1 一律不写任何输出（保持调用方初值）。
    if (!out_xyz || !out_count || !out_stats)
        return ALGO_ERR_NULL;
    if (!BumpNgParamsValid(ref_xyz, ref_count, test_xyz, test_count,
                           ng_threshold, match_radius, height_threshold, cluster_tolerance))
        return ALGO_ERR_NULL;

    // 入口统一初始化：校验通过后的任何失败路径都保持这三个值（不交付半截点云）。
    *out_xyz = NULL;
    *out_count = 0;
    BusinessAlg_BumpNgStats zero = {};
    *out_stats = zero;

    // 1) SoA float[3N] → PCL 点云（CloudAdapter 边界，显式拷贝 O(n)，点型固定 XYZ）
    AlgoCloudSpan refSpan;
    refSpan.xyz = ref_xyz;
    refSpan.count = ref_count;
    refSpan.strideBytes = 12;
    AlgoCloudSpan testSpan;
    testSpan.xyz = test_xyz;
    testSpan.count = test_count;
    testSpan.strideBytes = 12;

    const pcl::PointCloud<pcl::PointXYZ>::Ptr refCloud =
        shapely::CloudAdapter::fromSpan<pcl::PointXYZ>(refSpan);
    const pcl::PointCloud<pcl::PointXYZ>::Ptr testCloud =
        shapely::CloudAdapter::fromSpan<pcl::PointXYZ>(testSpan);
    if (refCloud->empty() || testCloud->empty())
        return 2;   // 无效检测：一侧无可用点（点数不足也是这一档）

    // 2) 两侧各拟合一次拱形球顶，共用同一套拟合参数以保证可比
    Point3DAlg_DomeFitParams fitParams;
    fitParams.height_threshold = height_threshold;
    fitParams.cluster_tolerance = cluster_tolerance;

    std::vector<Point3DAlg_DomeBump> refBumps;
    std::vector<Point3DAlg_DomeBump> testBumps;
    const bool refFitOk = Point3DAlg_DomeFit(refCloud, fitParams, refBumps);
    const bool testFitOk = Point3DAlg_DomeFit(testCloud, fitParams, testBumps);
    if (!refFitOk || !testFitOk)
        return 2;   // 无效检测：至少一侧未检出 valid bump

    // 3) 一对一匹配 + 高度差 NG 判定（几何全在内核，本层只定参数与口径）
    Point3DAlg_BumpCompareParams cmpParams;
    cmpParams.match_radius = match_radius;
    cmpParams.ng_threshold = ng_threshold;

    Point3DAlg_BumpCompareResult cmp;
    if (!Point3DAlg_BumpCompare(refBumps, testBumps, cmpParams, cmp))
        return 2;   // 两侧 bump 全 valid=false（防御：DomeFit 已保证 >=1 valid）

    // 4) NG 差异点云：每配对一点（apex XY + 高度差 dh）；先分配再回填统计，
    //    分配失败时三路输出仍保持全 0（-4 口径）。内核契约保证
    //    diff_xy.size() == 2 × matched、diff_h.size() == matched，无需再校验。
    const int n = cmp.matched;
    if (n > 0) {
        float* xyz = (float*)malloc((size_t)n * 3 * sizeof(float));
        if (!xyz)
            return ALGO_ERR_MEM;
        for (int i = 0; i < n; ++i) {
            xyz[i * 3]     = (float)cmp.diff_xy[(size_t)i * 2];      // apex X（mm）
            xyz[i * 3 + 1] = (float)cmp.diff_xy[(size_t)i * 2 + 1];  // apex Y（mm）
            xyz[i * 3 + 2] = (float)cmp.diff_h[(size_t)i];           // 高度差 dh（mm）
        }
        *out_xyz = xyz;
        *out_count = n;
    }

    // 5) 判定统计（数值走节点消息通道；ABI v1 无数值输出端口）
    out_stats->matched = cmp.matched;
    out_stats->unmatched_ref = cmp.unmatched_ref;
    out_stats->unmatched_test = cmp.unmatched_test;
    out_stats->ng_count = cmp.ng_count;
    out_stats->ng_ratio = cmp.ng_ratio;
    out_stats->dh_mean = cmp.dh_mean;
    out_stats->dh_rms = cmp.dh_rms;
    out_stats->dh_max_abs = cmp.dh_max_abs;
    return 0;   // matched == 0 也是成功：两侧漏配数已回填，属有效业务结论
}
