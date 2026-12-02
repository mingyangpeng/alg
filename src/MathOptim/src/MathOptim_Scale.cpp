#include "MathOptim/MathOptim_Scale.h"

#include <cmath>
#include <cstddef>
#include <vector>

#include "MathCore/MathCore_Stats.h"
#include "MathOptim/MathOptim_Loss.h"

namespace mathoptim {

double medianScale(const double* v, int n, const double* center)
{
    if (v == nullptr || n <= 0)
        return 0.0;
    const double c = (center != nullptr) ? *center : mathcore::median(v, (std::size_t)n);
    std::vector<double> dev((std::size_t)n);
    for (int i = 0; i < n; ++i)
        dev[(std::size_t)i] = std::fabs(v[i] - c);
    return mathcore::median(dev.data(), dev.size());
}

double madScale(const double* v, int n, const double* center)
{
    const double raw = medianScale(v, n, center);
    return (raw > 0.0) ? (MADN * raw) : 0.0;
}

double madnScale(const double* v, int n, const double* center)
{
    return madScale(v, n, center);
}

double bisquareMScale(const double* v, int n, const double* center, double c, int maxIter)
{
    if (v == nullptr || n <= 0 || !(c > 0.0))
        return 0.0;
    const double mu = (center != nullptr) ? *center : mathcore::median(v, (std::size_t)n);
    double s = madScale(v, n, &mu);
    if (!(s > 0.0) || !std::isfinite(s))
        return 0.0;
    if (maxIter < 1)
        maxIter = 1;
    if (maxIter > 50)
        maxIter = 50;
    for (int iter = 0; iter < maxIter; ++iter) {
        double sumRho = 0.0;
        for (int i = 0; i < n; ++i)
            sumRho += bisquareRho((v[i] - mu) / (c * s), 1.0);
        const double f = sumRho / (double)n;
        if (!std::isfinite(f) || f <= 0.0)
            break;
        // ρ(u) ~ u² 近零 ⇒ mean ρ 随 S 按 1/S² 收缩；定点更新 S ← S·sqrt(f/0.5)。
        const double sNew = s * std::sqrt(f / 0.5);
        if (!std::isfinite(sNew) || sNew <= 0.0)
            break;
        const double delta = std::fabs(sNew - s);
        s = sNew;
        if (delta <= 1e-10 * s)
            break;
    }
    return s;
}

} // namespace mathoptim
