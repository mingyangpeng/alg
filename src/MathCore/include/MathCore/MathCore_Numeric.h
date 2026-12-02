#ifndef MATHCORE_NUMERIC_H
#define MATHCORE_NUMERIC_H

// MathCore_Numeric —— 数值基础原语与随机数发生器。
// 硬规则 R6：makeRng 按调用返回实例；本文件无全局/静态可变量、无静态缓存。

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "MathCore_Types.h"

namespace mathcore {

// 钉死常量（《稳健统计学习指南》口径，架构设计 §5.2）：
//   MADN = 1.4826 —— MAD → 尺度的一致估计量换算因子。
constexpr double MADN = 1.4826;
static_assert(MADN == 1.4826, "MADN must stay 1.4826");

inline bool isFinite(double v)
{
    return std::isfinite(v);
}

// 区间截断到 [lo,hi]：v < lo 返回 lo；v > hi 返回 hi；否则返回 v。
// 调用方须保证 lo <= hi；lo > hi 时返回值取决于 v 与 lo 的比较，语义未定义。
inline double clamp(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

// 绝对误差 <= absTol 或相对误差 <= relTol 时返回 true。
inline bool nearEqual(double a, double b, double absTol = 1e-9, double relTol = 1e-9)
{
    if (a == b)
        return true;
    if (!std::isfinite(a) || !std::isfinite(b))
        return false;
    const double diff = std::fabs(a - b);
    if (diff <= absTol)
        return true;
    const double scale = (std::max)(std::fabs(a), std::fabs(b));
    return diff <= relTol * scale;
}

// xorshift64*：state 为实例字段；同 seed 逐位一致。
inline uint64_t Rng::next()
{
    uint64_t x = state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    state = x;
    return x * 2685821657736338717ULL;
}

inline double Rng::uniform()
{
    // 53 位尾数 → [0, 1)，与 std::mt19937_64 的精度口径一致。
    return (double)(next() >> 11) * (1.0 / 9007199254740992.0);
}

inline bool Rng::uniformInt(int n, int& out)
{
    if (n <= 0)
        return false;
    // 取模无偏化：拒绝末尾不足一个完整区间的样本，保证每值等概率。
    const uint64_t range = (uint64_t)n;
    const uint64_t limit = (UINT64_MAX / range) * range;   // 接受区间 [0, limit)
    uint64_t r = next();
    while (r >= limit)
        r = next();
    out = (int)(r % range);
    return true;
}

// 按调用创建 RNG；seed == 0 映射到固定非零常量，避免退化状态。
inline Rng makeRng(uint64_t seed)
{
    return Rng(seed);
}

inline bool Plane::normalize()
{
    const double norm = std::sqrt(a * a + b * b + c * c);
    if (!std::isfinite(norm) || norm <= 0.0)
        return false;
    a /= norm;
    b /= norm;
    c /= norm;
    d /= norm;
    // 符号规范化：a、b、c 中第一个 |·| > 1e-15 的分量为正。
    const double comp[3] = { a, b, c };
    for (int i = 0; i < 3; ++i) {
        if (std::fabs(comp[i]) <= 1e-15)
            continue;
        if (comp[i] < 0.0) {
            a = -a;
            b = -b;
            c = -c;
            d = -d;
        }
        break;
    }
    return std::isfinite(a) && std::isfinite(b) && std::isfinite(c) && std::isfinite(d);
}

inline bool Plane::valid() const
{
    if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) || !std::isfinite(d))
        return false;
    const double norm = std::sqrt(a * a + b * b + c * c);
    return norm >= 1.0 - 1e-9 && norm <= 1.0 + 1e-9;
}

} // namespace mathcore

#endif // MATHCORE_NUMERIC_H
