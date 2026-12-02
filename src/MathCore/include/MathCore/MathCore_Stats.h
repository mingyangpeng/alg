#ifndef MATHCORE_STATS_H
#define MATHCORE_STATS_H

// MathCore_Stats —— 描述统计与稳健尺度原语。
// 口径：
//   * mean/stddev/covariance 使用总体分母 n（不是 n-1）。
//   * median/mad/madn 用 std::nth_element，单次 O(n)，并对输入做本地副本（不修改调用方数组）。
//   * mad(v) = median(|v - median(v)|)；madn(v) = MADN × mad(v)，MADN = 1.4826。
//   * quantile 使用线性插值（顺序统计量类型 7），q ∈ [0,1]。
// 全部 inline，无进程级可变状态。

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "MathCore_Numeric.h"

namespace mathcore {

inline double mean(const double* v, std::size_t n)
{
    if (v == nullptr || n == 0)
        return 0.0;
    double sum = 0.0;
    for (std::size_t i = 0; i < n; ++i)
        sum += v[i];
    return sum / (double)n;
}

// 总体标准差：sqrt(Σ(v - mean)² / n)。空输入返回 0.0。
inline double stddev(const double* v, std::size_t n)
{
    if (v == nullptr || n == 0)
        return 0.0;
    const double mu = mean(v, n);
    double sum = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double d = v[i] - mu;
        sum += d * d;
    }
    return std::sqrt(sum / (double)n);
}

// 中位数（偶数取中间两值均值，与 numpy 语义一致）。输入不变。
inline double median(const double* v, std::size_t n)
{
    if (v == nullptr || n == 0)
        return 0.0;
    std::vector<double> tmp(v, v + n);
    const std::size_t m = n / 2;
    std::nth_element(tmp.begin(), tmp.begin() + (long)m, tmp.end());
    const double hi = tmp[m];
    if (n % 2 == 1)
        return hi;
    const double lo = *std::max_element(tmp.begin(), tmp.begin() + (long)m);
    return 0.5 * (lo + hi);
}

// 中位绝对偏差：center == nullptr 时先求 median(v)。
inline double mad(const double* v, std::size_t n, const double* center = nullptr)
{
    if (v == nullptr || n == 0)
        return 0.0;
    const double c = (center != nullptr) ? *center : median(v, n);
    std::vector<double> dev(n);
    for (std::size_t i = 0; i < n; ++i)
        dev[i] = std::fabs(v[i] - c);
    return median(dev.data(), n);
}

// 尺度一致估计：MADN × mad；MADN = 1.4826。
inline double madn(const double* v, std::size_t n, const double* center = nullptr)
{
    return MADN * mad(v, n, center);
}

// q ∈ [0,1]；q < 0 / q > 1 截断到端点。空输入返回 0.0。
inline double quantile(const double* v, std::size_t n, double q)
{
    if (v == nullptr || n == 0)
        return 0.0;
    if (q <= 0.0)
        q = 0.0;
    else if (q >= 1.0)
        q = 1.0;
    std::vector<double> tmp(v, v + n);
    std::sort(tmp.begin(), tmp.end());
    const double pos = q * (double)(n - 1);
    const std::size_t lo = (std::size_t)std::floor(pos);
    const std::size_t hi = (std::size_t)std::ceil(pos);
    if (lo == hi)
        return tmp[lo];
    const double frac = pos - (double)lo;
    return tmp[lo] + frac * (tmp[hi] - tmp[lo]);
}

// 中心化协方差（总体分母 n）：sxx = Var(x)，syy = Var(y)，sxy = Cov(x,y)。
inline void covariance(const double* x, const double* y, std::size_t n,
                       double& sxx, double& sxy, double& syy)
{
    sxx = 0.0;
    sxy = 0.0;
    syy = 0.0;
    if (x == nullptr || y == nullptr || n == 0)
        return;
    const double mx = mean(x, n), my = mean(y, n);
    for (std::size_t i = 0; i < n; ++i) {
        const double dx = x[i] - mx, dy = y[i] - my;
        sxx += dx * dx;
        sxy += dx * dy;
        syy += dy * dy;
    }
    sxx /= (double)n;
    sxy /= (double)n;
    syy /= (double)n;
}

} // namespace mathcore

#endif // MATHCORE_STATS_H
