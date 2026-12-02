// 算子示例公共工具：自检断言、计数、结果打印。
// 独立头文件，不依赖算法库；各 example 只 include 本文件与对外 api.h。
#ifndef ALG_EXAMPLE_UTIL_H
#define ALG_EXAMPLE_UTIL_H

#include <cstdio>

namespace alg_example {

// 全局断言计数：每个 example 进程独占一份（各自编译为独立 exe）。
inline int g_checks = 0;
inline int g_fails = 0;

// 断言：cond 为 true 记 PASS，否则记 FAIL 并打印文件名与行号。
inline void check(bool cond, const char* what, const char* file, int line)
{
    ++g_checks;
    if (cond) {
        std::printf("  [PASS] %s\n", what);
    } else {
        ++g_fails;
        std::printf("  [FAIL] %s  (%s:%d)\n", what, file, line);
    }
}

// 打印一组算子的自检汇总；返回 0 = 全通过，1 = 有失败。
inline int summary(const char* group)
{
    std::printf("[%s] %d checks, %d failed\n", group, g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}

} // namespace alg_example

#define ALG_CHECK(cond, what) alg_example::check((cond), (what), __FILE__, __LINE__)

#endif // ALG_EXAMPLE_UTIL_H
