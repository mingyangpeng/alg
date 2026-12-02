#include "MathOptim/MathOptim_Iter.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "MathCore/MathCore_Stats.h"
#include "MathOptim/MathOptim_Loss.h"
#include "MathOptim/MathOptim_Scale.h"

namespace mathoptim {
namespace {

// ‖Δβ‖ / ‖β‖ < tol；β ≈ 0 时退化为 ‖Δβ‖ <= tol。
bool relativeConverged(const double* a, const double* b, int p, double tol)
{
    double num = 0.0;
    double den = 0.0;
    for (int i = 0; i < p; ++i) {
        const double d = a[i] - b[i];
        num += d * d;
        den += b[i] * b[i];
    }
    if (!std::isfinite(num) || !std::isfinite(den))
        return false;
    if (den <= 1e-30)
        return std::sqrt(num) <= tol;
    return std::sqrt(num) <= tol * std::sqrt(den);
}

// 统一残差求值：subset == nullptr 或 count == n 时走全量回调；
// 否则优先走可选子集回调，回退时做一次全量求值 + 收集（次数受调用方契约约束）。
void evalResiduals(const Problem& pr, const int* subset, int count,
                   const double* beta, double* out)
{
    if (subset != nullptr && count < pr.n && pr.residualsOnSubset != nullptr) {
        pr.residualsOnSubset(beta, subset, count, out, pr.user);
        return;
    }
    if (subset != nullptr && count < pr.n) {
        std::vector<double> all((std::size_t)pr.n);
        pr.residuals(beta, all.data(), pr.user);
        for (int i = 0; i < count; ++i)
            out[i] = all[(std::size_t)subset[i]];
        return;
    }
    pr.residuals(beta, out, pr.user);
}

// 取 count 个局部残差中 |r| 最小的 h 个，输出局部下标。
void selectSmallest(const double* res, int count, int h, std::vector<int>& keep)
{
    keep.resize((std::size_t)count);
    for (int i = 0; i < count; ++i)
        keep[(std::size_t)i] = i;
    if (h >= count)
        return;
    std::nth_element(keep.begin(), keep.begin() + h, keep.end(),
                     [res](int a, int b) {
                         return std::fabs(res[a]) < std::fabs(res[b]);
                     });
    keep.resize((std::size_t)h);
}

// 全量 n 长度权重：仅 count 个局部下标中的 keep 项置 1，其余置 0。
void buildWeights(const Problem& pr, const int* subset, const std::vector<int>& keep,
                  std::vector<double>& w)
{
    w.assign((std::size_t)pr.n, 0.0);
    for (int idx : keep) {
        const int global = (subset != nullptr) ? subset[idx] : idx;
        if (global >= 0 && global < pr.n)
            w[(std::size_t)global] = 1.0;
    }
}

} // namespace

int irls(const Problem& pr, double scale, double* beta,
         int maxIter, double tol, bool* converged)
{
    if (pr.p <= 0 || pr.n <= 0 || beta == nullptr ||
        pr.residuals == nullptr || pr.solveWeighted == nullptr ||
        !(scale > 0.0) || !(tol > 0.0))
        return ALGO_ERR_PARAM;
    if (maxIter < 1)
        maxIter = 1;
    if (maxIter > MM_IRWLS_MAX)
        maxIter = MM_IRWLS_MAX;
    if (converged != nullptr)
        *converged = false;

    std::vector<double> res((std::size_t)pr.n);
    std::vector<double> w((std::size_t)pr.n);
    std::vector<double> next((std::size_t)pr.p);
    int iter = 0;
    for (; iter < maxIter; ++iter) {
        pr.residuals(beta, res.data(), pr.user);
        for (int i = 0; i < pr.n; ++i)
            w[(std::size_t)i] = bisquarePsiOverU(res[(std::size_t)i] / scale,
                                                 MM_BISQUARE_C1);
        for (int j = 0; j < pr.p; ++j)
            next[(std::size_t)j] = beta[j];
        if (!pr.solveWeighted(w.data(), next.data(), pr.user))
            return ALGO_ERR_PARAM;
        const bool ok = relativeConverged(beta, next.data(), pr.p, tol);
        for (int j = 0; j < pr.p; ++j)
            beta[j] = next[(std::size_t)j];
        if (ok) {
            if (converged != nullptr)
                *converged = true;
            ++iter;
            break;
        }
    }
    return iter;
}

int cStep(const Problem& pr,
          const int* initSubset, int initCount,
          const int* evalSubset, int evalCount,
          double* beta, double* scaleOut, double* objectiveOut,
          int maxIter, double tol, bool* converged)
{
    const bool useInitialEstimate = (initSubset != nullptr);
    if (pr.p <= 0 || pr.n <= 0 || beta == nullptr ||
        pr.residuals == nullptr || pr.solveWeighted == nullptr || !(tol > 0.0))
        return ALGO_ERR_PARAM;
    if (useInitialEstimate) {
        if (pr.initialEstimate == nullptr || initCount < pr.p + 1 || initCount > pr.n)
            return ALGO_ERR_PARAM;
    } else if (initCount != 0) {
        return ALGO_ERR_PARAM;
    }
    if (evalSubset != nullptr && (evalCount < pr.p + 1 || evalCount > pr.n))
        return ALGO_ERR_PARAM;
    const int nEff = (evalSubset != nullptr) ? evalCount : pr.n;
    if (nEff < pr.p + 1)
        return ALGO_ERR_PARAM;
    if (maxIter < 1)
        maxIter = 1;
    if (maxIter > MM_IRWLS_MAX)
        maxIter = MM_IRWLS_MAX;   // 防御上限；robustFit 的搜索/终段均传 LTS_CSTEP_MAX == 10
    if (converged != nullptr)
        *converged = false;

    if (useInitialEstimate) {
        std::vector<double> start((std::size_t)pr.p);
        if (!pr.initialEstimate(initSubset, initCount, start.data(), pr.user))
            return ALGO_ERR_PARAM;
        for (int j = 0; j < pr.p; ++j)
            beta[j] = start[(std::size_t)j];
    }

    int h = ltsH(nEff, pr.p);
    if (h < pr.p + 1)
        h = pr.p + 1;
    if (h > nEff)
        h = nEff;

    // 求值总体：nullptr ⇒ 全量 n（构造 0..n-1）；否则用调用方的 1500 点子集。
    std::vector<int> evalIdx;
    if (evalSubset == nullptr) {
        evalIdx.resize((std::size_t)pr.n);
        for (int i = 0; i < pr.n; ++i)
            evalIdx[(std::size_t)i] = i;
    } else {
        evalIdx.assign(evalSubset, evalSubset + evalCount);
    }

    std::vector<double> res((std::size_t)nEff);
    std::vector<double> w;
    std::vector<double> next((std::size_t)pr.p);
    std::vector<int> keep;
    int iter = 0;
    for (; iter < maxIter; ++iter) {
        evalResiduals(pr, evalIdx.data(), nEff, beta, res.data());
        selectSmallest(res.data(), nEff, h, keep);
        buildWeights(pr, evalIdx.data(), keep, w);
        for (int j = 0; j < pr.p; ++j)
            next[(std::size_t)j] = beta[j];
        if (!pr.solveWeighted(w.data(), next.data(), pr.user))
            return ALGO_ERR_PARAM;
        const bool ok = relativeConverged(beta, next.data(), pr.p, tol);
        for (int j = 0; j < pr.p; ++j)
            beta[j] = next[(std::size_t)j];
        if (ok) {
            if (converged != nullptr)
                *converged = true;
            ++iter;
            break;
        }
    }

    evalResiduals(pr, evalIdx.data(), nEff, beta, res.data());
    selectSmallest(res.data(), nEff, h, keep);
    std::vector<double> inlierRes((std::size_t)h);
    double sumSq = 0.0;
    for (int k = 0; k < h; ++k) {
        const double r = res[(std::size_t)keep[(std::size_t)k]];
        inlierRes[(std::size_t)k] = r;
        sumSq += r * r;
    }
    if (scaleOut != nullptr)
        *scaleOut = madScale(inlierRes.data(), h);
    if (objectiveOut != nullptr)
        *objectiveOut = sumSq;
    return iter;
}

int madTrim(const Problem& pr, double* beta, double* scaleOut,
            int maxIter, double threshold, bool* converged)
{
    if (pr.p <= 0 || pr.n <= 0 || beta == nullptr ||
        pr.residuals == nullptr || pr.solveWeighted == nullptr)
        return ALGO_ERR_PARAM;
    if (maxIter < 1)
        maxIter = 1;
    if (maxIter > MAD_TRIM_MAX)
        maxIter = MAD_TRIM_MAX;
    if (converged != nullptr)
        *converged = false;

    std::vector<double> res((std::size_t)pr.n);
    std::vector<double> w((std::size_t)pr.n);
    std::vector<double> next((std::size_t)pr.p);
    double scale = 0.0;
    int iter = 0;
    for (; iter < maxIter; ++iter) {
        pr.residuals(beta, res.data(), pr.user);
        scale = madScale(res.data(), pr.n);
        if (!(scale > 0.0))
            scale = mathcore::stddev(res.data(), res.size());
        if (!(scale > 0.0))
            break;
        const double cut = (threshold > 0.0) ? threshold : (3.0 * scale);
        int inliers = 0;
        for (int i = 0; i < pr.n; ++i) {
            const bool keep = std::fabs(res[(std::size_t)i]) <= cut;
            w[(std::size_t)i] = keep ? 1.0 : 0.0;
            if (keep)
                ++inliers;
        }
        if (inliers < pr.p + 1)
            break;
        for (int j = 0; j < pr.p; ++j)
            next[(std::size_t)j] = beta[j];
        if (!pr.solveWeighted(w.data(), next.data(), pr.user))
            return ALGO_ERR_PARAM;
        const bool ok = relativeConverged(beta, next.data(), pr.p, MM_TOL);
        for (int j = 0; j < pr.p; ++j)
            beta[j] = next[(std::size_t)j];
        if (ok) {
            if (converged != nullptr)
                *converged = true;
            ++iter;
            break;
        }
    }
    if (scaleOut != nullptr)
        *scaleOut = scale;
    return iter;
}

} // namespace mathoptim
