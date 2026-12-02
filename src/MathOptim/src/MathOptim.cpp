#include "MathOptim/MathOptim.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "MathCore/MathCore_Stats.h"
#include "MathOptim/MathOptim_Scale.h"

namespace mathoptim {
namespace {

struct Candidate {
    std::vector<double> beta;
    std::vector<int> evalSubset;   // 空 ⇒ 全量 n
    double objective = 0.0;
};

// 按 objective 升序保留前 LTS_KEEP_BEST 个候选。
void insertCandidate(std::vector<Candidate>& top, const Candidate& c)
{
    if (top.size() < LTS_KEEP_BEST) {
        top.push_back(c);
    } else if (c.objective >= top.back().objective) {
        return;
    } else {
        top.back() = c;
    }
    std::sort(top.begin(), top.end(),
              [](const Candidate& a, const Candidate& b) {
                  return a.objective < b.objective;
              });
}

// LTS 搜索阶段：n <= 1500 ⇒ 500 个 (p+1) 点子样（全量 n 求值）；
// n > 1500 ⇒ 5 个 1500 点随机子集（子集内求值）。每个 C-step <= 10 步；
// 保留最优 10 个继续至收敛；doFinalFullStep == true 时再做 1 次全量 C-step。
// 成功返回 true；任一回调失败返回 false。
bool ltsSearch(const Problem& pr, mathcore::Rng& rng, bool doFinalFullStep,
               std::vector<double>& beta, double& scale,
               int& iterations, bool& converged)
{
    const bool smallN = (pr.n <= LTS_N_THRESHOLD);
    const int trials = smallN ? LTS_TRIALS_SMALL : LTS_TRIALS_LARGE;
    const int initCount = smallN ? (pr.p + 1) : (std::min)(LTS_SUBSET_SIZE, pr.n);
    std::vector<int> sample((std::size_t)initCount);
    const int* evalPtr = smallN ? nullptr : sample.data();
    const int evalN = smallN ? pr.n : initCount;

    std::vector<Candidate> top;
    iterations = 0;
    converged = false;
    for (int t = 0; t < trials; ++t) {
        if (!sampleSubset(rng, pr.n, initCount, sample.data()))
            return false;
        Candidate c;
        c.beta.assign((std::size_t)pr.p, 0.0);
        if (!smallN)
            c.evalSubset.assign(sample.begin(), sample.end());
        double s = 0.0;
        bool conv = false;
        const int it = cStep(pr, sample.data(), initCount, evalPtr, evalN,
                             c.beta.data(), &s, &c.objective,
                             LTS_CSTEP_MAX, MM_TOL, &conv);
        if (it < 0)
            return false;
        iterations += it;
        insertCandidate(top, c);
    }
    if (top.empty())
        return false;

    for (std::size_t k = 0; k < top.size(); ++k) {
        const int* cEval = top[k].evalSubset.empty() ? nullptr : top[k].evalSubset.data();
        const int cEvalN = top[k].evalSubset.empty() ? pr.n : (int)top[k].evalSubset.size();
        double s = 0.0;
        bool conv = false;
        const int it = cStep(pr, nullptr, 0, cEval, cEvalN,
                             top[k].beta.data(), &s, &top[k].objective,
                             LTS_CSTEP_MAX, MM_TOL, &conv);
        if (it < 0)
            return false;
        iterations += it;
        if (k == 0)
            converged = conv;
    }
    std::sort(top.begin(), top.end(),
              [](const Candidate& a, const Candidate& b) {
                  return a.objective < b.objective;
              });
    beta = top[0].beta;
    scale = 0.0;

    if (doFinalFullStep) {
        double s = 0.0;
        double obj = 0.0;
        bool conv = false;
        const int it = cStep(pr, nullptr, 0, nullptr, pr.n,
                             beta.data(), &s, &obj, LTS_CSTEP_MAX, MM_TOL, &conv);
        if (it < 0)
            return false;
        iterations += it;
        converged = conv;
        scale = s;
    }
    return true;
}

// 按最终 beta 在全量 n 上统一回填 scale / inlierMask / objective。
void finalize(const Problem& pr, const Options& opt, const std::vector<double>& beta,
              double methodScale, int iterations, bool converged, Result& result)
{
    std::vector<double> res((std::size_t)pr.n, 0.0);
    pr.residuals(beta.data(), res.data(), pr.user);
    double scale = methodScale;
    if (!(scale > 0.0) || !std::isfinite(scale))
        scale = madScale(res.data(), pr.n);
    const double threshold = (opt.threshold > 0.0) ? opt.threshold : (3.0 * scale);
    double objective = 0.0;
    result.inlierMask.assign((std::size_t)pr.n, 0);
    for (int i = 0; i < pr.n; ++i) {
        const double r = res[(std::size_t)i];
        if (std::fabs(r) <= threshold) {
            result.inlierMask[(std::size_t)i] = 1;
            objective += r * r;
        }
    }
    result.beta = beta;
    result.scale = scale;
    result.iterations = iterations;
    result.converged = converged;
    result.objective = objective;
}

} // namespace

int robustFit(const Problem& pr, const Options& opt, Result& result)
{
    // 后端：一期只 CPU；AUTO 在无 CUDA 时回落 CPU；显式 CUDA 不可用返回 ALGO_ERR_PARAM。
    if (opt.backend == ALGO_BACKEND_CUDA)
        return ALGO_ERR_PARAM;
    if (opt.backend != ALGO_BACKEND_AUTO && opt.backend != ALGO_BACKEND_CPU)
        return ALGO_ERR_PARAM;

    if (pr.p <= 0 || pr.n < pr.p + 1 ||
        pr.residuals == nullptr || pr.initialEstimate == nullptr ||
        pr.solveWeighted == nullptr)
        return ALGO_ERR_PARAM;
    if (opt.method != MO_LTS && opt.method != MO_MAD_TRIM &&
        opt.method != MO_MM && opt.method != MO_RANSAC)
        return ALGO_ERR_PARAM;

    result = Result();
    result.beta.assign((std::size_t)pr.p, 0.0);
    result.inlierMask.assign((std::size_t)pr.n, 0);

    mathcore::Rng rng = makeRng(opt.seed);   // 按调用创建，无进程级状态
    std::vector<double> beta((std::size_t)pr.p, 0.0);
    int totalIter = 0;
    bool converged = false;
    double methodScale = 0.0;

    if (opt.method == MO_LTS) {
        if (!ltsSearch(pr, rng, true, beta, methodScale, totalIter, converged))
            return ALGO_ERR_PARAM;
    } else if (opt.method == MO_MM) {
        // S 初值：同 LTS 抽样规模（500 或 5 个子集），保留最优 10 个继续至收敛；
        // 不做 LTS 终段全量 C-step，直接进入 S 尺度 + bisquare IRWLS。
        if (!ltsSearch(pr, rng, false, beta, methodScale, totalIter, converged))
            return ALGO_ERR_PARAM;
        std::vector<double> res((std::size_t)pr.n, 0.0);
        pr.residuals(beta.data(), res.data(), pr.user);
        // S 估计尺度：c0 = 1.56，由 bisquareMScale 解 (1/n)Σρ = 0.5。
        const double sScale = bisquareMScale(res.data(), pr.n, nullptr, S_BISQUARE_C0);
        if (sScale > 0.0) {
            bool conv = false;
            const int it = irls(pr, sScale, beta.data(), MM_IRWLS_MAX, MM_TOL, &conv);
            if (it < 0)
                return ALGO_ERR_PARAM;
            totalIter += it;
            converged = conv;
            methodScale = sScale;
        }
        // sScale == 0 表示残差全零（如无噪声的合成圆/平面），此时 ltsSearch
        // 得到的 beta 已是精确解：跳过 IRWLS（除以零无意义），保留该解并标记
        // 已收敛。原实现直接返回 ALGO_ERR_PARAM，导致零噪声数据被判为失败。
    } else if (opt.method == MO_MAD_TRIM) {
        // 无搜索阶段：1 个 2×(p+1) 点子样初值 + MAD 修剪重拟合（上限 20 轮）。
        // 外点率 <= 50% 时中位数把内点聚簇保留，单次修剪即可剔除离群点。
        const int m = (std::min)(2 * (pr.p + 1), pr.n);
        std::vector<int> sample((std::size_t)m);
        if (!sampleSubset(rng, pr.n, m, sample.data()))
            return ALGO_ERR_PARAM;
        if (!pr.initialEstimate(sample.data(), m, beta.data(), pr.user))
            return ALGO_ERR_PARAM;
        double s = 0.0;
        bool conv = false;
        const int it = madTrim(pr, beta.data(), &s, MAD_TRIM_MAX, opt.threshold, &conv);
        if (it < 0)
            return ALGO_ERR_PARAM;
        totalIter = it;
        converged = conv;
        methodScale = s;
    } else if (opt.method == MO_RANSAC) {
        // T = min(T_max, ⌈log(1-p) / log(1-w^m)⌉)，p = 0.99，m = p+1。
        const int m = pr.p + 1;
        int tMax = opt.ransacMaxTrials;
        if (tMax < 1)
            tMax = RANSAC_DEFAULT_MAX_TRIALS;
        double bestInlierRatio = 0.0;
        int bestCount = 0;
        std::vector<double> bestBeta = beta;
        std::vector<int> bestMask((std::size_t)pr.n, 0);
        std::vector<double> res((std::size_t)pr.n, 0.0);
        std::vector<int> sample((std::size_t)m);
        int trialsDone = 0;

        // RANSAC 内点阈值：首个有效模型确定后即固定，后续候选沿用同一阈值。
        // 若每次按各自残差 MAD 取阈值，坏模型的残差散布大 → 阈值膨胀到几十
        // → 全点通过 → count 挤掉正确模型（实测正确模型 count=120 先出现，
        // 却被阈值 78 的坏模型 count=199 覆盖并触发错误早停）。
        double fixedThreshold = opt.threshold;
        if (!(fixedThreshold > 0.0))
            fixedThreshold = 0.0;   // 待首个有效候选确定
        const double thresholdFactor = 3.0;

        for (int t = 0; t < tMax; ++t) {
            if (!sampleSubset(rng, pr.n, m, sample.data()))
                continue;
            std::vector<double> cand((std::size_t)pr.p, 0.0);
            // 退化最小样本拟合失败不计入试验，继续抽样。
            if (!pr.initialEstimate(sample.data(), m, cand.data(), pr.user))
                continue;
            pr.residuals(cand.data(), res.data(), pr.user);
            const double localScale = madScale(res.data(), pr.n);
            const double candidateThreshold = thresholdFactor
                * (localScale > 0.0 ? localScale : 1.0);
            // 未锁定时（首个候选）用自己的阈值；一旦锁定，所有候选统一阈值。
            const double threshold = (fixedThreshold > 0.0)
                ? fixedThreshold : candidateThreshold;
            std::vector<int> mask((std::size_t)pr.n, 0);
            int count = 0;
            for (int i = 0; i < pr.n; ++i) {
                if (std::fabs(res[(std::size_t)i]) <= threshold) {
                    mask[(std::size_t)i] = 1;
                    ++count;
                }
            }
            ++trialsDone;
            // 首个内点数 >= p+1 的候选视为有效模型，锁定其阈值供后续统一比较。
            if (fixedThreshold <= 0.0 && count >= pr.p + 1)
                fixedThreshold = threshold;
            if (count > bestCount) {
                bestCount = count;
                bestBeta = cand;
                bestMask.swap(mask);
            }
            bestInlierRatio = (double)bestCount / (double)pr.n;
            if (bestInlierRatio <= 0.0 || bestInlierRatio >= 1.0)
                continue;
            const double wm = std::pow(bestInlierRatio, (double)m);
            if (!(wm > 0.0) || wm >= 1.0)
                continue;
            const double need = std::ceil(std::log(1.0 - opt.ransacConfidence)
                                          / std::log(1.0 - wm));
            if (std::isfinite(need) && t + 1 >= (int)need)
                break;
        }
        if (bestCount < pr.p + 1)
            return ALGO_ERR_PARAM;
        std::vector<double> w((std::size_t)pr.n, 0.0);
        for (int i = 0; i < pr.n; ++i)
            w[(std::size_t)i] = (double)bestMask[(std::size_t)i];
        if (!pr.solveWeighted(w.data(), beta.data(), pr.user))
            return ALGO_ERR_PARAM;
        totalIter = trialsDone;
        converged = false;
        methodScale = 0.0;
    }

    finalize(pr, opt, beta, methodScale, totalIter, converged, result);
    return ALGO_OK;
}

} // namespace mathoptim
