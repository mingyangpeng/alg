#include "MathOptim/MathOptim_Random.h"

#include <vector>

namespace mathoptim {

bool sampleSubset(mathcore::Rng& rng, int n, int m, int* out)
{
    if (out == nullptr || n <= 0 || m <= 0 || m > n)
        return false;
    // 部分 Fisher-Yates：先构造 [0,n) 的索引表，前 m 次交换后取前 m 项。
    std::vector<int> pool((std::size_t)n);
    for (int i = 0; i < n; ++i)
        pool[(std::size_t)i] = i;
    for (int i = 0; i < m; ++i) {
        int j = 0;
        if (!rng.uniformInt(n - i, j))
            return false;
        const int swapIdx = i + j;
        const int tmp = pool[(std::size_t)i];
        pool[(std::size_t)i] = pool[(std::size_t)swapIdx];
        pool[(std::size_t)swapIdx] = tmp;
        out[i] = pool[(std::size_t)i];
    }
    return true;
}

void shuffle(mathcore::Rng& rng, int* first, int count)
{
    if (first == nullptr || count <= 1)
        return;
    for (int i = count - 1; i > 0; --i) {
        int j = 0;
        if (!rng.uniformInt(i + 1, j))
            return;
        if (j == i)
            continue;
        const int tmp = first[i];
        first[i] = first[j];
        first[j] = tmp;
    }
}

} // namespace mathoptim
