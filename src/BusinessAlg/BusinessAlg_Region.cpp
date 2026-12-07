// BusinessAlg_Region.cpp —— 业务层示例算子实现。
// 原则：本文件不含任何几何/点云/图像算法细节，全部调用基础模块。

#include "include/BusinessAlg_api.h"
#include "Shapely3DCore.h"   // L1 StereoCore::convexHullXY（纯数学 XY 降维）
#include "Geom.h"            // Shapely2DCore L2：BusinessAlg 负责构造 Geom 对象
#include "Image2DAlg/include/Image2DAlg_api.h"
#include "Point3DAlg/include/Point3DAlg_api.h"
#include "CommonAlg/include/CommonAlg_api.h"
#include "CommonAlg/include/CommonAlg_Log.h"

#include <cmath>
#include <cstring>
#include <mutex>
#include <vector>

namespace {

// §3.4 同构建矩阵握手：ABI 版本逐项比对 + 构建信息串逐字比对。
int CheckDependency(const char* dep, uint32_t actualAbi, const char* actualInfo)
{
    if (actualAbi != (uint32_t)ALGO_ABI_VERSION) {
        CommonAlg_LogWrite(CommonAlg_LogLevel::Error, __FILE__, __LINE__,
                           "Init 握手失败：%s ABI=%u 期望=%u", dep, actualAbi,
                           (uint32_t)ALGO_ABI_VERSION);
        return ALGO_ERR_PARAM;
    }
    const char* expectedInfo = BusinessAlg_GetBuildInfo();
    if (!actualInfo || !expectedInfo || std::strcmp(actualInfo, expectedInfo) != 0) {
        CommonAlg_LogWrite(CommonAlg_LogLevel::Error, __FILE__, __LINE__,
                           "Init 握手失败：%s 构建信息串不一致", dep);
        return ALGO_ERR_PARAM;
    }
    return ALGO_OK;
}

std::once_flag g_initOnce;
int g_initRc = ALGO_ERR_EXCEPTION;

} // namespace

uint32_t BusinessAlg_GetAbiVersion(void)
{
    return ALGO_ABI_VERSION;
}

const char* BusinessAlg_GetBuildInfo(void)
{
#ifdef _DEBUG
    return "compiler=MSVC2019+;runtime=/MDd;cpp=17;OpenCV=4.4.0;PCL=1.15.1;GEOS=3.15.0;Boost=1.87;Eigen=3.4.0;ABI=1";
#else
    return "compiler=MSVC2019+;runtime=/MD;cpp=17;OpenCV=4.4.0;PCL=1.15.1;GEOS=3.15.0;Boost=1.87;Eigen=3.4.0;ABI=1";
#endif
}

int BusinessAlg_Init(void)
{
    std::call_once(g_initOnce, []() {
        g_initRc = ALGO_OK;
        if (CheckDependency("Image2DAlg", Image2DAlg_GetAbiVersion(),
                            Image2DAlg_GetBuildInfo()) != ALGO_OK)
            g_initRc = ALGO_ERR_PARAM;
        else if (CheckDependency("Point3DAlg", Point3DAlg_GetAbiVersion(),
                                 Point3DAlg_GetBuildInfo()) != ALGO_OK)
            g_initRc = ALGO_ERR_PARAM;
    });
    return g_initRc;
}

int BusinessAlg_ComputeRegionRatio(const float* xyz, int count,
                                   double min_z, double max_z,
                                   double roi_x, double roi_y,
                                   double roi_w, double roi_h,
                                   double* out_defect_ratio,
                                   double* out_area)
{
    // 宿主未调用 Init 时在此补做一次握手（std::once_flag 保证只执行一次）。
    if (BusinessAlg_Init() != ALGO_OK)
        return ALGO_ERR_PARAM;
    if (!xyz || !out_defect_ratio || !out_area)
        return ALGO_ERR_NULL;
    // 接口文档 §9.4 / 错误码表：本接口仅两档返回值——-1 参数非法、2 无有效点。
    // ROI 宽高与 count 非法属参数非法，返回 -1（不套用点云计算族的 -3 口径）。
    if (count <= 0 || roi_w <= 0 || roi_h <= 0)
        return ALGO_ERR_NULL;
    *out_defect_ratio = 0.0;
    *out_area = 0.0;

    // 1) SoA float[3N] → StereoCore（3D Core 的原生 3D 容器）
    std::vector<shapely::Point3d> pts;
    pts.reserve((size_t)count);
    for (int i = 0; i < count; ++i)
        pts.push_back(shapely::Point3d{ (double)xyz[i * 3],
                                        (double)xyz[i * 3 + 1],
                                        (double)xyz[i * 3 + 2] });
    const shapely::StereoCore cloud = shapely::StereoCore::createFromPoints(pts);

    // 2) 高度区间过滤（3D Core L1）
    const shapely::StereoCore band = cloud.filterByZRange(min_z, max_z);

    // 3) XY 降维 → 点列（3D Core L1 纯数学桥接），几何对象在业务层构造（R5）
    const std::vector<shapely::Point2d> hull = band.convexHullXY();
    if (hull.empty())
        return 2;
    const shapely::Geom projected = shapely::Geom::createPolygon(hull);

    // 4) 与 ROI 求交，算有效投影面积（基础模块：ROI 四角点 → 面）
    const std::vector<shapely::Point2d> roiCorners = {
        { roi_x,         roi_y },
        { roi_x + roi_w, roi_y },
        { roi_x + roi_w, roi_y + roi_h },
        { roi_x,         roi_y + roi_h },
    };
    const shapely::Geom roi = shapely::Geom::createPolygon(roiCorners);
    const double area = projected.intersection(roi).area();

    // 5) 业务语义：占比
    *out_area = area;
    *out_defect_ratio = area / (roi_w * roi_h);
    return 0;
}
