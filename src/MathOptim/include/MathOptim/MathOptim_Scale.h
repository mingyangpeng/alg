#ifndef MATHOPTIM_SCALE_H
#define MATHOPTIM_SCALE_H

// MathOptim_Scale —— 残差尺度估计。
//   * medianScale(v) = median(|v - center|)，center 缺省为 median(v)：原始 MAD。
//   * madScale(v) = MADN × medianScale(v)：尺度一致估计量，MADN = 1.4826。
//   * madnScale(v) 与 madScale(v) 同值，显式命名版（便于调用点区分口径）。
//   * bisquareMScale(v) 解 Tukey bisquare S 估计方程 (1/n)Σρ((vᵢ-center)/(c₀·S)) = 0.5，
//     c₀ = S_BISQUARE_C0 = 1.56，定点迭代上限 50 轮（收敛阈值 1e-10 × S）。
// 全部函数中无进程级可变状态（R6）。

#include "MathOptim/MathOptim_Types.h"

namespace mathoptim {

// v 长度 n；center == nullptr 时先求 median(v)。n <= 0 返回 0.0。
double medianScale(const double* v, int n, const double* center = nullptr);

// MADN × medianScale；n <= 0 或 MAD == 0 返回 0.0。
double madScale(const double* v, int n, const double* center = nullptr);

// madScale 的显式命名别名（同值）。
double madnScale(const double* v, int n, const double* center = nullptr);

// bisquare S 估计尺度；c 默认 1.56；maxIter ∈ [1,50]，超出截断为 50。
double bisquareMScale(const double* v, int n, const double* center = nullptr,
                      double c = S_BISQUARE_C0, int maxIter = 50);

} // namespace mathoptim

#endif // MATHOPTIM_SCALE_H
