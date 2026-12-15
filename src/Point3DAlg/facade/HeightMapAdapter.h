// [P3 桥接] HeightMapAdapter：HeightMap → cv::Mat 灰度图（跨维桥接，内部不导出）。
// 来源：旧聚合库 ShapelyAlg 的 HeightMapAdapter（G5 迁入本目录；旧源码保留但不构建，待删）。
// 3D 链去 OpenCV 属二期决策 12-3；一期 Point3DAlg 允许 OpenCV（架构 §5.6 / §3.6）。
// 实现为头文件内联函数：Shapely3DCore_test.exe 直接 include 同一份实现，
// 不经 DLL 边界，也不让 Core 测试反向链接 Point3DAlg.dll（R8 依赖方向）。
#ifndef POINT3DALG_FACADE_HEIGHT_MAP_ADAPTER_H
#define POINT3DALG_FACADE_HEIGHT_MAP_ADAPTER_H

// PCL 必选（Shapely3DCore 无 PCL_FOUND 降级）；Point3DAlg 无 PCL 构建时本适配层不编入。
// Shapely3DCore_test 定义 SHAPELY3DCORE_TEST_HAS_PCL=1，与本宏等价。
#if defined(POINT3DALG_HAS_PCL) || defined(SHAPELY3DCORE_TEST_HAS_PCL)

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include <opencv2/core.hpp>

#include "HeightMapIO.h"   // shapely::HeightMap（L4 边界类型，经 CloudProcessorImpl.h）

namespace shapely {

class HeightMapAdapter
{
public:
    /// 高度图 → 灰度图（行序与 HeightMap 一致：row 0 = y 最小，即图像 top）。
    /// 空格（mask=0）与 NaN 一律输出 0。
    /// [in] preserve16  false（默认）= CV_8U，有效格 min-max 归一化到 [0,255]
    ///                  （zmax==zmin 时全 0）；true = CV_16U，z 原值截断到 [0,65535]
    /// 返回：invalid/空图返回空 Mat（无错误码，沿用原版契约）。
    static cv::Mat toImage(const HeightMap& hm, bool preserve16 = false)
    {
        cv::Mat out;
        if (!hm.valid || hm.width <= 0 || hm.height <= 0 ||
            hm.cells.size() != (size_t)hm.width * (size_t)hm.height ||
            hm.mask.size() != hm.cells.size())
            return out;
        if (preserve16) {
            out = cv::Mat(hm.height, hm.width, CV_16U, cv::Scalar(0));
            for (int r = 0; r < hm.height; ++r)
                for (int c = 0; c < hm.width; ++c) {
                    const size_t i = (size_t)r * (size_t)hm.width + (size_t)c;
                    if (!hm.mask[i] || std::isnan((double)hm.cells[i]))
                        continue;
                    double z = (double)hm.cells[i];
                    z = z < 0 ? 0 : (z > 65535.0 ? 65535.0 : z);
                    out.at<uint16_t>(r, c) = (uint16_t)(z + 0.5);
                }
            return out;
        }
        double zmin = 1e300, zmax = -1e300;
        for (size_t i = 0; i < hm.cells.size(); ++i) {
            if (!hm.mask[i] || std::isnan((double)hm.cells[i]))
                continue;
            zmin = (std::min)(zmin, (double)hm.cells[i]);
            zmax = (std::max)(zmax, (double)hm.cells[i]);
        }
        out = cv::Mat(hm.height, hm.width, CV_8U, cv::Scalar(0));
        const double range = zmax - zmin;
        for (int r = 0; r < hm.height; ++r)
            for (int c = 0; c < hm.width; ++c) {
                const size_t i = (size_t)r * (size_t)hm.width + (size_t)c;
                if (!hm.mask[i] || std::isnan((double)hm.cells[i]) || range <= 0)
                    continue;
                out.at<uint8_t>(r, c) =
                    (uint8_t)(((double)hm.cells[i] - zmin) / range * 255.0 + 0.5);
            }
        return out;
    }
};

} // namespace shapely

#endif // PCL 守卫

#endif // POINT3DALG_FACADE_HEIGHT_MAP_ADAPTER_H
