#ifndef POINT3DALG_FITUTIL_H
#define POINT3DALG_FITUTIL_H

// Point3DAlg_FitUtil —— 薄封装（G3 下沉）。
// 数值内核已迁入 MathCore（src/MathCore/include/MathCore/MathCore_Fit.h / MathCore_Stats.h）。
// 本头保留导出名与签名：point3d_fit::MedianOf / point3d_fit::FitPlaneZ，
// 供 DomeFit / RegionPlane / BumpReport / CloudDiff / Profile 原样调用。
//
// include 路径说明：Point3DAlg/CMakeLists.txt 不在 G3 授权修改范围内，
// 故此处用相对路径直达 MathCore 的 header-only 头；G4/G5 接入 MathCore target 后
// 可替换为 #include "MathCore/MathCore.h"。

#include "../../MathCore/include/MathCore/MathCore.h"

#include <cstddef>
#include <vector>

namespace point3d_fit {

// 中位数（形参按值传入，允许重排；偶数取中间两值均值，与 numpy 语义一致）。
inline double MedianOf(std::vector<double> v)
{
    return mathcore::median(v.data(), v.size());
}

// 最小二乘平面 z = a·x + b·y + c（对 [begin,end) 区间的点）。
// 返回 false = 点数 < 3 或法方程退化（点共线/坐标全相同）。
inline bool FitPlaneZ(const std::vector<double>& px, const std::vector<double>& py,
                      const std::vector<double>& pz, std::size_t begin, std::size_t end,
                      double& a, double& b, double& c)
{
    return mathcore::fitPlaneZ(px, py, pz, begin, end, a, b, c);
}

} // namespace point3d_fit

#endif // POINT3DALG_FITUTIL_H
