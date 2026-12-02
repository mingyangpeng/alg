#ifndef MATHOPTIM_ITER_H
#define MATHOPTIM_ITER_H

// MathOptim_Iter —— 三种迭代驱动：bisquare IRWLS、LTS C-step、MAD 修剪重拟合。
//
// 复杂度契约（架构设计 §5.2，调用方须遵守；robustFit 内已钉死上限）：
//   * irls：上限 50 轮（MM_IRWLS_MAX），收敛阈值 ‖Δβ‖/‖β‖ < MM_TOL = 1e-8；每轮 O(n·p²)。
//   * cStep：单次 C-step 上限 10 步（LTS_CSTEP_MAX）；保留最优 10 个候选继续至收敛；
//     终段 1 次全量 C-step；LTS 截断 h = (n_eff + p + 1) / 2。
//   * madTrim：上限 20 轮（MAD_TRIM_MAX），每轮 O(n)。
//   * n_sub <= 1500：n <= 1500 时 500 个 (p+1) 点子样；n > 1500 时 5 个 1500 点随机子集；
//     禁止对全量 n 做 500 次子样搜索。
//
// 所有函数无进程级可变状态（R6）；RNG 由调用方以实例传入。

#include "MathOptim/MathOptim_Types.h"

namespace mathoptim {

// bisquare IRWLS（MM 终段，c1 = 3.44）。
// scale > 0；maxIter ∈ [1,50]（超出截断为 50）；tol > 0（建议 MM_TOL）。
// 成功返回实际迭代轮数 ∈ [0,maxIter]；converged 非 nullptr 时写入是否提前收敛；
// 参数非法或回调失败返回 ALGO_ERR_PARAM（== -3）。
int irls(const Problem& problem, double scale, double* beta,
         int maxIter, double tol, bool* converged);

// LTS C-step（初值子样与求值总体分离）：
//   initSubset != nullptr ⇒ initCount ∈ [p+1,n] 传给 initialEstimate；
//   initSubset == nullptr ⇒ initCount == 0，直接从传入的 beta 继续迭代；
//   evalSubset == nullptr ⇒ 在全量 n 上求残差，否则在 evalCount 个下标上求残差；
//   h = (n_eff + p + 1) / 2，n_eff = (evalSubset == nullptr) ? n : evalCount。
// 每步做硬权重 1/0 重拟合，最多 maxIter 步。maxIter ∈ [1,10] 用于搜索阶段；
// 终段可传更大值（如 50）以继续至收敛。
// scaleOut 输出内点残差的 MADN 尺度；objectiveOut 输出 h 个最小平方残差之和。
// 成功返回实际步数 ∈ [0,maxIter]；converged 非 nullptr 时写入是否提前收敛；
// 参数非法或回调失败返回 ALGO_ERR_PARAM（== -3）。
int cStep(const Problem& problem,
          const int* initSubset, int initCount,
          const int* evalSubset, int evalCount,
          double* beta, double* scaleOut, double* objectiveOut,
          int maxIter, double tol, bool* converged);

// MAD 修剪 + 重拟合：threshold > 0 时为绝对残差阈值，== 0 时用 3 × MADN 尺度。
// maxIter ∈ [1,20]（超出截断为 20）。
// 成功返回实际轮数 ∈ [0,maxIter]；scaleOut 输出最后一轮尺度；
// converged 非 nullptr 时写入收敛标志；参数非法或回调失败返回 ALGO_ERR_PARAM（== -3）。
int madTrim(const Problem& problem, double* beta, double* scaleOut,
            int maxIter, double threshold, bool* converged);

} // namespace mathoptim

#endif // MATHOPTIM_ITER_H
