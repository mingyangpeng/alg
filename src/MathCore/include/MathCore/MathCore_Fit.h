#ifndef MATHCORE_FIT_H
#define MATHCORE_FIT_H

// MathCore_Fit —— 从 Point3DAlg/tools 下沉的最小二乘数值内核。
//   * fitPlaneZ：z = a·x + b·y + c，中心化 2x2 法方程（数值稳定性与原实现一致）。
//   * fitCircle2D：Kåsa 代数圆拟合 x²+y² = 2a·x + 2b·y + k，中心化 3x3 法方程 +
//     部分主元高斯消元；MAD 修剪等编排逻辑仍留在 tools 薄封装中。
// 数值步骤与基线 cb9a5f5c 逐行等价（同一运算顺序），保证下沉后逐位一致。
// 全部 inline，无进程级可变状态。

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace mathcore {

// 最小二乘平面 z = a·x + b·y + c（对 [begin,end) 区间）。
// 返回 false ⇔ 点数 < 3 或法方程退化（点共线/坐标全相同）或结果非有限。
inline bool fitPlaneZ(const std::vector<double>& px, const std::vector<double>& py,
                      const std::vector<double>& pz, std::size_t begin, std::size_t end,
                      double& a, double& b, double& c)
{
    const std::size_t n = end - begin;
    if (n < 3)
        return false;
    double sx = 0.0, sy = 0.0, sz = 0.0;
    for (std::size_t i = begin; i < end; ++i) {
        sx += px[i];
        sy += py[i];
        sz += pz[i];
    }
    const double mx = sx / (double)n, my = sy / (double)n, mz = sz / (double)n;
    double sxx = 0.0, sxy = 0.0, syy = 0.0, sxz = 0.0, syz = 0.0;
    for (std::size_t i = begin; i < end; ++i) {
        const double dx = px[i] - mx, dy = py[i] - my, dz = pz[i] - mz;
        sxx += dx * dx;
        sxy += dx * dy;
        syy += dy * dy;
        sxz += dx * dz;
        syz += dy * dz;
    }
    const double det = sxx * syy - sxy * sxy;
    if (std::fabs(det) < 1e-15)
        return false;
    a = (sxz * syy - syz * sxy) / det;
    b = (syz * sxx - sxz * sxy) / det;
    c = mz - a * mx - b * my;
    return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

// Kåsa 代数圆拟合（对 [begin,end) 的 xy 分量）。
// 返回 false ⇔ 点数 < 3 / 法方程奇异 / r² <= 0 / 结果非有限。
// cx/cy/R 为输出；R > 0。
inline bool fitCircle2D(const std::vector<double>& xs, const std::vector<double>& ys,
                        std::size_t begin, std::size_t end,
                        double& cx, double& cy, double& R)
{
    const std::size_t n = end - begin;
    if (n < 3)
        return false;
    double mx = 0.0, my = 0.0;
    for (std::size_t i = begin; i < end; ++i) {
        mx += xs[i];
        my += ys[i];
    }
    mx /= (double)n;
    my /= (double)n;
    // 中心化法方程 3x3：[Σu² Σuv Σu; Σuv Σv² Σv; Σu Σv n]·[2a,2b,k'] = [Σu·s, Σv·s, Σs]
    double S[3][3] = { { 0.0 } };
    double rhs[3] = { 0.0 };
    for (std::size_t i = begin; i < end; ++i) {
        const double u = xs[i] - mx, v = ys[i] - my;
        const double s = u * u + v * v;
        const double row[3] = { u, v, 1.0 };
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c)
                S[r][c] += row[r] * row[c];
            rhs[r] += row[r] * s;
        }
    }
    for (int col = 0; col < 3; ++col) {
        int piv = col;
        for (int r = col + 1; r < 3; ++r)
            if (std::fabs(S[r][col]) > std::fabs(S[piv][col]))
                piv = r;
        if (std::fabs(S[piv][col]) < 1e-15)
            return false;
        if (piv != col) {
            for (int c = 0; c < 3; ++c)
                std::swap(S[col][c], S[piv][c]);
            std::swap(rhs[col], rhs[piv]);
        }
        for (int r = col + 1; r < 3; ++r) {
            const double f = S[r][col] / S[col][col];
            if (f == 0.0)
                continue;
            for (int c = col; c < 3; ++c)
                S[r][c] -= f * S[col][c];
            rhs[r] -= f * rhs[col];
        }
    }
    double sol[3] = { 0.0, 0.0, 0.0 };
    for (int r = 2; r >= 0; --r) {
        double t = rhs[r];
        for (int c = r + 1; c < 3; ++c)
            t -= S[r][c] * sol[c];
        sol[r] = t / S[r][r];
        if (!std::isfinite(sol[r]))
            return false;
    }
    const double ccx = 0.5 * sol[0], ccy = 0.5 * sol[1];
    const double r2 = sol[2] + ccx * ccx + ccy * ccy;
    if (!(r2 > 0.0))
        return false;
    cx = ccx + mx;
    cy = ccy + my;
    R = std::sqrt(r2);
    return std::isfinite(cx) && std::isfinite(cy) && std::isfinite(R);
}

} // namespace mathcore

#endif // MATHCORE_FIT_H
