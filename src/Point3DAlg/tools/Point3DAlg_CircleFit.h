#ifndef POINT3DALG_CIRCLEFIT_H
#define POINT3DALG_CIRCLEFIT_H

// Point3DAlg_CircleFit —— 高度切片圆/孔位量测（纯函数，零 UI）。
//
// 场景：定位孔/螺孔/圆柱 boss 在点云中是**竖直圆壁**——取高度带 [z_low, z_high]
// 切片（壁点保留、基面/顶面点被切掉），切片点聚类后每簇做 XY 平面圆拟合，
// 得到孔位圆心/孔径与拟合质量。
//
// 算法：
//   1. 切片：z ∈ [z_low, z_high] 的点（含端点）；
//   2. 欧式聚类（复用 shapely::CloudProcessor::segmentEuclideanCluster）；
//   3. 每簇 Kåsa 代数圆拟合（x²+y² = 2a·x + 2b·y + k，中心化 3x3 法方程），
//      残差 |dist−R| 双侧 MAD 修剪后重拟合（与 DomeFit 球拟合同构）；
//   4. 半径越界 / 残差超限 / 非有限 → valid=false（保留在结果里，调用方过滤）。
//
// 注：
//   * 圆壁点应尽量覆盖整圆——部分弧（<180°）时半径误差被放大（Kåsa 对短弧
//     病态），rms_max 守卫可拦但圆心仍存在偏移风险；孔壁采样不足时调大高度带；
//   * z 带为绝对高度：调用方可用 DomeFit 的 base.heightOf 或 RegionPlane 的
//     height 先标定基面再换算。

#include "AlgExport.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <string>
#include <vector>

// ---------------- 参数 ----------------
struct POINT3DALG_EXPORT Point3DAlg_CircleFitParams {
    double cluster_tolerance;   // 切片点聚类连通距离 mm（默认 0.2）
    int    min_points;          // 每簇最少点数（默认 20；Kåsa 3x3 至少 3，留余量滤噪）
    double radius_min;          // 半径合理下限 mm（默认 0.05）
    double radius_max;          // 半径合理上限 mm（默认 50）
    double mad_factor;          // 圆拟合残差修剪因子（默认 3.0）
    int    iterations;          // 修剪重拟合轮数（默认 3）
    double rms_max;             // 拟合残差 RMS 上限 mm（默认 0.02；超出判非圆）

    Point3DAlg_CircleFitParams();
};

// ---------------- 单个圆/孔位结果 ----------------
struct POINT3DALG_EXPORT Point3DAlg_CircleFitResult {
    double center[2];       // 圆心 XY（mm）
    double radius;          // 半径 mm
    double rms;             // 圆拟合残差 RMS mm（质量指标）
    double mean_z;          // 簇内点平均 z（孔位 z 参考）
    int    point_count;     // 簇内点数
    bool   valid;           // false = 半径越界/残差超限/拟合失败

    Point3DAlg_CircleFitResult();
};

/// 单簇圆拟合核心（XY 平面内），长度单位 mm。
/// 独立暴露：调用方已有轮廓点/边缘点时直接用，不必走高度切片。
/// [in]  xy           double 数组，长度 2*count，按 x0,y0,x1,y1,... 交替存放（mm）
/// [in]  count        点数，必须 >= 3（Kåsa 3x3 法方程至少需要 3 点）
/// [in]  mad_factor   残差修剪倍数（无量纲，默认 3.0；剔除 |残差−中位数| 超限点）
/// [in]  iterations   修剪重拟合轮数（次，默认 3；<=0 按 1 轮执行）
/// [in]  radius_min   半径合理下限（mm，默认 0.05）
/// [in]  radius_max   半径合理上限（mm，默认 50，须 >= radius_min）
/// [in]  rms_max      拟合残差 RMS 上限（mm，默认 0.02；超出判 invalid）
/// [out] out          先重置为默认结构再写入；失败时保留已算数据供诊断
/// 返回 true = 拟合通过有效性检查；false = xy 为 NULL / count < 3 / 法方程退化 /
///        半径越界 / rms 超限。out.valid 与返回值一致，调用方直接读 out.valid 即可。
POINT3DALG_EXPORT bool Point3DAlg_FitCircle2D(const double* xy, int count,
                                              double mad_factor, int iterations,
                                              double radius_min, double radius_max,
                                              double rms_max,
                                              Point3DAlg_CircleFitResult& out);

/// 高度切片圆/孔位检测：z ∈ [z_low, z_high] 切片 → 聚类 → 逐簇圆拟合。
/// [in]  cloud      输入点云（mm），ConstPtr 非空；NaN 点被跳过
/// [in]  z_low      切片高度下限（mm，含端点）
/// [in]  z_high     切片高度上限（mm，含端点），须 >= z_low
/// [in]  params     cluster_tolerance（mm，须 >0）、min_points、radius_min/max（mm）、
///                 mad_factor、iterations、rms_max（mm）
/// [out] circles    先清空再写入，按簇点数降序；valid=false 的簇同样保留
///                  （含失败数据供诊断）
/// 返回：>=0 检出的簇总数（含 valid=false 的簇）；-1 参数非法（cloud 为空 /
///        z_low > z_high / cluster_tolerance <= 0）；0 无切片点或无簇。
/// 调用示例：
///   Point3DAlg_CircleFitParams p;   // 默认 cluster_tolerance=0.2mm, min_points=20
///   std::vector<Point3DAlg_CircleFitResult> cs;
///   int n = Point3DAlg_DetectCircles(cloud, 1.0, 1.5, p, cs);
///   // cs[i].center[0/1] = 孔心 XY(mm)；cs[i].radius*2 = 孔径(mm)，仅 valid=true 可信
POINT3DALG_EXPORT int Point3DAlg_DetectCircles(
    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud,
    double z_low, double z_high,
    const Point3DAlg_CircleFitParams& params,
    std::vector<Point3DAlg_CircleFitResult>& circles);

#endif // POINT3DALG_CIRCLEFIT_H
