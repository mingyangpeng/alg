#ifndef MATHOPTIM_LOSS_H
#define MATHOPTIM_LOSS_H

// MathOptim_Loss —— 稳健损失 ρ(u) 与 IRLS 权重 ψ(u)/u。
//   * Huber：ρ(u) = u²/2（|u| <= k），k·|u| - k²/2（|u| > k）；ψ(u)/u = 1 或 k/|u|。
//   * Bisquare：ρ(u) = 1 - (1 - (u/c)²)³（|u| <= c），1（|u| > c）；
//              ψ(u)/u = (1 - (u/c)²)² 或 0。
//   * 默认调谐：Huber k = 1.345；bisquare c = MM_BISQUARE_C1 = 3.44（MM 终段）。
//     S 估计显式传 S_BISQUARE_C0 = 1.56。
// 全部 inline，无进程级可变状态。

#include <cmath>

#include "MathOptim/MathOptim_Types.h"

namespace mathoptim {

constexpr double HUBER_K = 1.345;

inline double huberRho(double u, double k = HUBER_K)
{
    if (!(k > 0.0))
        return 0.0;
    const double au = std::fabs(u);
    if (au <= k)
        return 0.5 * u * u;
    return k * au - 0.5 * k * k;
}

// ψ(u)/u；u == 0 时取极限值 1。
inline double huberPsiOverU(double u, double k = HUBER_K)
{
    if (!(k > 0.0))
        return 0.0;
    const double au = std::fabs(u);
    if (au <= k)
        return 1.0;
    return k / au;
}

inline double bisquareRho(double u, double c = MM_BISQUARE_C1)
{
    if (!(c > 0.0))
        return 0.0;
    const double t = u / c;
    if (std::fabs(t) >= 1.0)
        return 1.0;
    const double s = 1.0 - t * t;
    return 1.0 - s * s * s;
}

inline double bisquarePsiOverU(double u, double c = MM_BISQUARE_C1)
{
    if (!(c > 0.0))
        return 0.0;
    const double t = u / c;
    if (std::fabs(t) >= 1.0)
        return 0.0;
    const double s = 1.0 - t * t;
    return s * s;
}

} // namespace mathoptim

#endif // MATHOPTIM_LOSS_H
