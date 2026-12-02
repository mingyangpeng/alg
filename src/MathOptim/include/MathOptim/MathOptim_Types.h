#ifndef MATHOPTIM_TYPES_H
#define MATHOPTIM_TYPES_H

// MathOptim_Types —— 回调式问题接口、选项、结果、钉死常量。
//
// 常量口径（《稳健统计学习指南》，架构设计 §5.2）：
//   MADN = 1.4826          MAD → 尺度一致估计量
//   S_BISQUARE_C0 = 1.56   S 估计 Tukey bisquare 调谐常数
//   MM_BISQUARE_C1 = 3.44  MM 终段 bisquare 调谐常数
//   LTS h = (n + p + 1) / 2（constexpr ltsH，整数除法）
//
// 后端（一期）：CPU 唯一实现；AUTO 在无 CUDA 时回落 CPU；显式 CUDA 返回 ALGO_ERR_PARAM。
//
// 错误码与 AlgoBackend 取自 src/AlgoTypes.h（G1 已落地，架构设计 §4.2 唯一权威源）；
// 本文件不重复定义。robustFit 返回 ALGO_OK / ALGO_ERR_PARAM。

#include <cstdint>
#include <vector>

#include "AlgoTypes.h"

namespace mathoptim {

// ---- 钉死常量 --------------------------------------------------------------
constexpr double MADN = 1.4826;
constexpr double S_BISQUARE_C0 = 1.56;
constexpr double MM_BISQUARE_C1 = 3.44;

static_assert(MADN == 1.4826, "MADN must stay 1.4826");
static_assert(S_BISQUARE_C0 == 1.56, "S-estimate c0 must stay 1.56");
static_assert(MM_BISQUARE_C1 == 3.44, "MM final-stage c1 must stay 3.44");

// 搜索规模与迭代上限（复杂度契约，详见 MathOptim.h 头注释）。
constexpr int LTS_N_THRESHOLD = 1500;
constexpr int LTS_TRIALS_SMALL = 500;
constexpr int LTS_TRIALS_LARGE = 5;
constexpr int LTS_SUBSET_SIZE = 1500;
constexpr int LTS_CSTEP_MAX = 10;
constexpr int LTS_KEEP_BEST = 10;
constexpr int MM_IRWLS_MAX = 50;
constexpr double MM_TOL = 1e-8;
constexpr int MAD_TRIM_MAX = 20;
constexpr int RANSAC_DEFAULT_MAX_TRIALS = 2000;
constexpr double RANSAC_CONFIDENCE = 0.99;

static_assert(LTS_N_THRESHOLD == 1500, "LTS small-N threshold must stay 1500");
static_assert(LTS_TRIALS_SMALL == 500, "LTS small-N trial count must stay 500");
static_assert(LTS_TRIALS_LARGE == 5, "LTS large-N trial count must stay 5");
static_assert(LTS_SUBSET_SIZE == 1500, "LTS subset size must stay 1500");
static_assert(LTS_CSTEP_MAX == 10, "LTS C-step cap must stay 10");
static_assert(LTS_KEEP_BEST == 10, "LTS kept candidates must stay 10");
static_assert(MM_IRWLS_MAX == 50, "MM IRWLS cap must stay 50");
static_assert(MM_TOL == 1e-8, "MM tolerance must stay 1e-8");
static_assert(MAD_TRIM_MAX == 20, "MAD_TRIM cap must stay 20");
static_assert(RANSAC_CONFIDENCE == 0.99, "RANSAC confidence must stay 0.99");

// LTS 截断：h = (n + p + 1) / 2（整数除法，架构设计 §5.2 钉死）。
constexpr int ltsH(int n, int p)
{
    return (n + p + 1) / 2;
}

// ---- 方法枚举 --------------------------------------------------------------
enum MathOptimMethod {
    MO_LTS = 0,
    MO_MAD_TRIM = 1,
    MO_MM = 2,
    MO_RANSAC = 3,
};

// ---- 回调式问题接口（不写死平面）------------------------------------------

// 所有回调可通过 user 携带上下文；函数指针为 nullptr 时 robustFit 返回 ALGO_ERR_PARAM。
struct Problem {
    int p = 0;   // 参数维，> 0
    int n = 0;   // 点数，>= p + 1

    // 残差：写入 out[0..n-1]（长度 n）。
    void (*residuals)(const double* beta, double* out, void* user) = nullptr;

    // 最小子样初值：subset 为 count 个互异下标，写入 beta[0..p-1]。
    bool (*initialEstimate)(const int* subset, int count, double* beta, void* user) = nullptr;

    // 加权最小二乘：weights 长度 n（1 = 采用，0 = 剔除），写入 beta[0..p-1]。
    bool (*solveWeighted)(const double* weights, double* beta, void* user) = nullptr;

    // 可选子集残差加速：写入 out[0..count-1]。为 nullptr 时回退到 residuals + 收集，
    // 该回退的全量求值次数由契约上限约束（LTS 搜索 <= 5 × 10 次，终段 1 次）。
    void (*residualsOnSubset)(const double* beta, const int* subset, int count,
                              double* out, void* user) = nullptr;

    void* user = nullptr;
};

struct Options {
    MathOptimMethod method = MO_MM;             // 推荐默认 MM
    AlgoBackend backend = ALGO_BACKEND_CPU;     // 一期只 CPU；AUTO 无 CUDA 回落 CPU
    uint64_t seed = 20261122;                   // R-ALG3 固定种子
    double threshold = 0.0;                     // > 0：绝对残差内点阈值；== 0：3 × scale
    int ransacMaxTrials = RANSAC_DEFAULT_MAX_TRIALS;  // T_max
    double ransacConfidence = RANSAC_CONFIDENCE;      // p = 0.99
};

struct Result {
    std::vector<double> beta;        // 长度 p
    double scale = 0.0;              // 稳健尺度估计
    std::vector<uint8_t> inlierMask; // 长度 n；1 = 内点
    int iterations = 0;              // 实际迭代/试验次数（供上限断言）
    bool converged = false;          // 是否因收敛提前退出
    double objective = 0.0;          // 最终目标函数值（残差平方和，仅内点）
};

} // namespace mathoptim

#endif // MATHOPTIM_TYPES_H
