#ifndef MATHOPTIM_H
#define MATHOPTIM_H

// MathOptim —— 稳健拟合驱动（静态库；回调式问题接口，不写死平面）。
// 命名空间：mathoptim；无进程级可变状态（R6），RNG 由 seed 按调用创建。
//
// 接口族（架构设计 §5.2）：
//   尺度   medianScale / madScale / madnScale / bisquareMScale
//   损失   huberRho / huberPsiOverU / bisquareRho / bisquarePsiOverU
//   抽样   makeRng / sampleSubset / shuffle
//   迭代   irls / cStep / madTrim
//   方法   robustFit(problem, options, result)
//
// 钉死常量：MADN = 1.4826；S 估计 c0 = 1.56；MM 终段 c1 = 3.44；
//           LTS h = (n + p + 1) / 2（整数除法）。定义见 MathOptim_Types.h。
//
// 复杂度契约（写进头注释并由 MathOptim_test 断言迭代上限）：
// +----------+-----------------------------+------------------+---------------------------+
// | 方法     | 搜索阶段                    | 终段             | 约束                      |
// +----------+-----------------------------+------------------+---------------------------+
// | LTS      | n <= 1500：500 个 (p+1) 点  | 保留最优 10 个   | 每个 C-step <= 10 步；    |
// |          | 子样；n > 1500：5 个 1500   | 继续至收敛，再 1 | n_sub <= 1500；禁止全量 n |
// |          | 点随机子集                  | 次全量 C-step    | 做 500 次子样搜索         |
// | MM       | S 初值（同 LTS 抽样规模）   | bisquare IRWLS   | <= 50 轮；‖Δβ‖/‖β‖<1e-8    |
// | MAD_TRIM | —                           | MAD 修剪 + 重拟合| <= 20 轮；每轮 O(n)       |
// | RANSAC   | T = min(T_max, ⌈log(1-p)/   | 最优内点集重拟合 | p = 0.99；m = p+1；       |
// |          | log(1-w^m)⌉)                |                  | T_max 由调用方给          |
// +----------+-----------------------------+------------------+---------------------------+
// 可复现性：同 seed + 同后端 → 逐位一致；跨后端只保证容差一致（G7）。
// 后端：一期只 CPU；AUTO 在无 CUDA 时回落 CPU；显式 CUDA 返回 ALGO_ERR_PARAM。
//
// 错误码与 AlgoBackend 来自 src/AlgoTypes.h（G1 已落地，唯一权威源）。

#include "MathOptim/MathOptim_Types.h"
#include "MathOptim/MathOptim_Loss.h"
#include "MathOptim/MathOptim_Scale.h"
#include "MathOptim/MathOptim_Random.h"
#include "MathOptim/MathOptim_Iter.h"

namespace mathoptim {

// 稳健拟合总入口。
// 成功返回 ALGO_OK；参数非法/显式 CUDA 不可用返回 ALGO_ERR_PARAM；
// 回调失败返回 ALGO_ERR_PARAM。result 含 beta[p]、scale、inlierMask[n]、
// iterations（实际迭代/试验次数）、converged、objective。
int robustFit(const Problem& problem, const Options& options, Result& result);

} // namespace mathoptim

#endif // MATHOPTIM_H
