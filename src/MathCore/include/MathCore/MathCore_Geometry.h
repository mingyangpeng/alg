#ifndef MATHCORE_GEOMETRY_H
#define MATHCORE_GEOMETRY_H

// MathCore_Geometry —— 纯数学几何原语（无 GEOS/PCL/OpenCV 依赖）。
//   * Plane 规范化规则：‖(a,b,c)‖ == 1，且 a、b、c 中第一个 |·| > 1e-15 的分量为正。
//   * pointPlaneDistance 返回带符号距离（要求 Plane 已规范化）。
//   * convexHull2D 单调链，O(n log n)；输出逆时针、不重复首点；
//     有限点 < 3 或全部共线时返回空 vector（与 G4 convexHullXY 契约一致）。
//   * obbFromPoints 用 3x3 协方差 Jacobi 分解取主轴；rotation 第 d 行 = 第 d 主轴。
// 全部 inline，无进程级可变状态。

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "MathCore_Linear.h"
#include "MathCore_Numeric.h"
#include "MathCore_Types.h"

namespace mathcore {

// 带符号点到平面距离；pl 须已规范化（‖n‖ == 1）。
inline double pointPlaneDistance(const Plane& pl, double x, double y, double z)
{
    return pl.a * x + pl.b * y + pl.c * z + pl.d;
}

// 三点定平面；退化（共线或坐标非有限）返回 false。
// 法向 = (p2 - p1) × (p3 - p1)，随后统一走 Plane::normalize 的符号规范化。
inline bool planeFrom3Points(double x1, double y1, double z1,
                             double x2, double y2, double z2,
                             double x3, double y3, double z3,
                             Plane& out)
{
    const double ux = x2 - x1, uy = y2 - y1, uz = z2 - z1;
    const double vx = x3 - x1, vy = y3 - y1, vz = z3 - z1;
    Plane pl;
    pl.a = uy * vz - uz * vy;
    pl.b = uz * vx - ux * vz;
    pl.c = ux * vy - uy * vx;
    const double norm2 = pl.a * pl.a + pl.b * pl.b + pl.c * pl.c;
    if (!std::isfinite(norm2) || norm2 <= 1e-30)
        return false;
    pl.d = -(pl.a * x1 + pl.b * y1 + pl.c * z1);
    if (!pl.normalize())
        return false;
    out = pl;
    return true;
}

// 单调链凸包；输入副本排序，不修改 pts。输出逆时针、无重复首点。
inline void convexHull2D(const std::vector<Point2>& pts, std::vector<Point2>& out)
{
    out.clear();
    std::vector<Point2> p;
    p.reserve(pts.size());
    for (const Point2& q : pts) {
        if (std::isfinite(q.x) && std::isfinite(q.y))
            p.push_back(q);
    }
    if (p.size() < 3)
        return;
    std::sort(p.begin(), p.end(), [](const Point2& a, const Point2& b) {
        return (a.x < b.x) || (a.x == b.x && a.y < b.y);
    });
    p.erase(std::unique(p.begin(), p.end(), [](const Point2& a, const Point2& b) {
        return a.x == b.x && a.y == b.y;
    }), p.end());
    if (p.size() < 3)
        return;

    const std::size_t n = p.size();
    std::vector<Point2> lower, upper;
    lower.reserve(n);
    upper.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        while (lower.size() >= 2) {
            const std::size_t k = lower.size();
            const double cr = (lower[k - 1].x - lower[k - 2].x) * (p[i].y - lower[k - 2].y)
                            - (lower[k - 1].y - lower[k - 2].y) * (p[i].x - lower[k - 2].x);
            if (cr > 0.0)
                break;
            lower.pop_back();
        }
        lower.push_back(p[i]);
    }
    for (std::size_t i = n; i-- > 0;) {
        while (upper.size() >= 2) {
            const std::size_t k = upper.size();
            const double cr = (upper[k - 1].x - upper[k - 2].x) * (p[i].y - upper[k - 2].y)
                            - (upper[k - 1].y - upper[k - 2].y) * (p[i].x - upper[k - 2].x);
            if (cr > 0.0)
                break;
            upper.pop_back();
        }
        upper.push_back(p[i]);
    }
    lower.pop_back();
    upper.pop_back();
    lower.insert(lower.end(), upper.begin(), upper.end());
    // 全部共线 ⇒ 凸包仅 2 点 ⇒ 按契约返回空。
    if (lower.size() < 3)
        return;
    out.swap(lower);
}

// 轴对齐包围盒；空输入或全部非有限点时 out.valid = false。
inline void aabbFromPoints(const std::vector<Point3>& pts, AABB3& out)
{
    out = AABB3();
    for (const Point3& p : pts) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            continue;
        if (!out.valid) {
            out.min_x = out.max_x = p.x;
            out.min_y = out.max_y = p.y;
            out.min_z = out.max_z = p.z;
            out.valid = true;
            continue;
        }
        out.min_x = (std::min)(out.min_x, p.x);
        out.min_y = (std::min)(out.min_y, p.y);
        out.min_z = (std::min)(out.min_z, p.z);
        out.max_x = (std::max)(out.max_x, p.x);
        out.max_y = (std::max)(out.max_y, p.y);
        out.max_z = (std::max)(out.max_z, p.z);
    }
}

// PCA 有向包围盒；有限点 < 2 或协方差非有限时返回 false。
inline bool obbFromPoints(const std::vector<Point3>& pts, OBB3& out)
{
    out = OBB3();
    std::vector<Point3> q;
    q.reserve(pts.size());
    for (const Point3& p : pts) {
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
            q.push_back(p);
    }
    if (q.size() < 2)
        return false;
    const double inv = 1.0 / (double)q.size();
    double cx = 0.0, cy = 0.0, cz = 0.0;
    for (const Point3& p : q) {
        cx += p.x;
        cy += p.y;
        cz += p.z;
    }
    cx *= inv;
    cy *= inv;
    cz *= inv;
    double sxx = 0.0, sxy = 0.0, sxz = 0.0, syy = 0.0, syz = 0.0, szz = 0.0;
    for (const Point3& p : q) {
        const double dx = p.x - cx, dy = p.y - cy, dz = p.z - cz;
        sxx += dx * dx;
        sxy += dx * dy;
        sxz += dx * dz;
        syy += dy * dy;
        syz += dy * dz;
        szz += dz * dz;
    }
    const double cov[9] = {
        sxx * inv, sxy * inv, sxz * inv,
        sxy * inv, syy * inv, syz * inv,
        sxz * inv, syz * inv, szz * inv,
    };
    double values[3];
    double vectors[9];
    if (!jacobiSym3(cov, values, vectors))
        return false;
    out.center.x = cx;
    out.center.y = cy;
    out.center.z = cz;
    // 特征值升序 ⇒ 主轴按列 2、1、0 取（方差从大到小）。
    const int colOfAxis[3] = { 2, 1, 0 };
    for (int d = 0; d < 3; ++d) {
        const int col = colOfAxis[d];
        const double ax = vectors[0 * 3 + col];
        const double ay = vectors[1 * 3 + col];
        const double az = vectors[2 * 3 + col];
        out.rotation[d * 3 + 0] = ax;
        out.rotation[d * 3 + 1] = ay;
        out.rotation[d * 3 + 2] = az;
        double ext = 0.0;
        for (const Point3& p : q) {
            const double proj = (p.x - cx) * ax + (p.y - cy) * ay + (p.z - cz) * az;
            ext = (std::max)(ext, std::fabs(proj));
        }
        out.extents[d] = ext;
    }
    out.valid = true;
    return true;
}

} // namespace mathcore

#endif // MATHCORE_GEOMETRY_H
