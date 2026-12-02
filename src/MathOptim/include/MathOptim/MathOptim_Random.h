#ifndef MATHOPTIM_RANDOM_H
#define MATHOPTIM_RANDOM_H

// MathOptim_Random —— 按调用创建的随机抽样（硬规则 R6：无全局/静态 RNG）。
//   * makeRng(seed) 返回 mathcore::Rng 实例；同 seed 逐位一致。
//   * sampleSubset(rng, n, m, out) 取 m 个互异下标。先构造 [0,n) 索引表再做
//     Fisher-Yates 部分洗牌：时间 O(n)、额外空间 O(n)。
//   * shuffle(rng, first, count) 原地 Fisher-Yates，时间 O(count)、空间 O(1)。
// 所有函数只操作传入的 rng 实例，不触碰进程级状态。

#include <cstdint>

#include "MathCore/MathCore_Types.h"
#include "MathCore/MathCore_Numeric.h"   // makeRng 定义在此（非 Types.h）
#include "MathOptim/MathOptim_Types.h"

namespace mathoptim {

inline mathcore::Rng makeRng(uint64_t seed)
{
    return mathcore::makeRng(seed);
}

// 成功返回 true；m <= 0 或 m > n 或 n <= 0 返回 false。out 长度 >= m。
bool sampleSubset(mathcore::Rng& rng, int n, int m, int* out);

// first 为长度 count 的 int 数组；count <= 1 直接返回。
void shuffle(mathcore::Rng& rng, int* first, int count);

} // namespace mathoptim

#endif // MATHOPTIM_RANDOM_H
