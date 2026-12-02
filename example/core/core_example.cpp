// 核心层示例：CommonAlg C ABI + MathCore（纯头文件内联） + MathOptim（内联实现）。
// 本文件使用中文注释与说明文字；演示各层接口的基本功能与自检。
#include "example_util.h"                 // ALG_CHECK 断言宏 / alg_example::summary 汇总
#include "CommonAlg_api.h"                // CommonAlg C 语言 ABI 接口
#include "MathCore/MathCore.h"            // MathCore 纯头文件内联工具
#include "MathOptim/MathOptim_Loss.h"     // Huber / bisquare 内联损失函数
#include "MathOptim/MathOptim_Random.h"   // makeRng 内联随机数工厂
#include <cmath>
#include <cstring>

namespace {

constexpr double kTol = 1e-6;

bool mat4Near(const double a[16], const double b[16])
{
    for (int i = 0; i < 16; ++i) {
        if (!mathcore::nearEqual(a[i], b[i], kTol, 0.0))
            return false;
    }
    return true;
}

// ---- CommonAlg C ABI 接口 --------------------------------------------------
void testCommonAlg()
{
    std::printf("[CommonAlg] C ABI 接口\n");

    const uint32_t abi = CommonAlg_GetAbiVersion();
    ALG_CHECK(abi == ALGO_ABI_VERSION, "CommonAlg_GetAbiVersion 返回的版本与 ABI 版本一致");

    const char* info = CommonAlg_GetBuildInfo();
    ALG_CHECK(info != nullptr, "CommonAlg_GetBuildInfo 返回非空指针");
    ALG_CHECK(info != nullptr && std::strlen(info) > 0, "CommonAlg_GetBuildInfo 返回非空字符串");
    ALG_CHECK(info != nullptr && std::strstr(info, "ABI=1") != nullptr,
              "CommonAlg_GetBuildInfo 包含 ABI=1 字段");

    CommonAlg_FreeString(nullptr);
    ALG_CHECK(CommonAlg_GetAbiVersion() == abi, "CommonAlg_FreeString(nullptr) 安全无副作用");
}

// ---- MathCore 4x4 矩阵 -----------------------------------------------------
void testMathCoreLinear()
{
    std::printf("[MathCore] mat4Identity / mat4Multiply / mat4Inverse / mat4TransformPoint\n");

    double ident[16];
    mathcore::mat4Identity(ident);
    bool identityOk = true;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            const double expect = (r == c) ? 1.0 : 0.0;
            if (!mathcore::nearEqual(ident[r * 4 + c], expect, kTol, 0.0))
                identityOk = false;
        }
    }
    ALG_CHECK(identityOk, "mat4Identity 生成 4x4 单位矩阵");

    // 对角元素为 (2,3,4) 且平移量为 (1,2,3) 的矩阵
    const double m[16] = {
        2.0, 0.0, 0.0, 1.0,
        0.0, 3.0, 0.0, 2.0,
        0.0, 0.0, 4.0, 3.0,
        0.0, 0.0, 0.0, 1.0,
    };
    double inv[16];
    ALG_CHECK(mathcore::mat4Inverse(m, inv), "mat4Inverse 求逆成功返回 true");

    double product[16];
    mathcore::mat4Multiply(m, inv, product);
    ALG_CHECK(mat4Near(product, ident), "mat4Multiply 满足 M*Inv == I");

    mathcore::mat4Multiply(m, ident, product);
    ALG_CHECK(mat4Near(product, m), "mat4Multiply 满足 M*I == M");

    double singular[16];
    mathcore::mat4Identity(singular);
    singular[5] = 0.0;
    double unused[16];
    ALG_CHECK(!mathcore::mat4Inverse(singular, unused), "mat4Inverse 奇异矩阵求逆失败返回 false");

    double ox = 0.0, oy = 0.0, oz = 0.0;
    mathcore::mat4TransformPoint(m, 1.0, 1.0, 1.0, ox, oy, oz);
    ALG_CHECK(mathcore::nearEqual(ox, 3.0, kTol, 0.0) &&
              mathcore::nearEqual(oy, 5.0, kTol, 0.0) &&
              mathcore::nearEqual(oz, 7.0, kTol, 0.0),
              "mat4TransformPoint 将点 (1,1,1) 变换为 (3,5,7)");
}

// ---- MathCore Rodrigues 旋转 ----------------------------------------------
void testMathCoreRotation()
{
    std::printf("[MathCore] rodrigues\n");

    double zeroR[9];
    mathcore::rodrigues(0.0, 0.0, 0.0, zeroR);
    bool zeroOk = true;
    for (int i = 0; i < 9; ++i) {
        const double expect = (i == 0 || i == 4 || i == 8) ? 1.0 : 0.0;
        if (!mathcore::nearEqual(zeroR[i], expect, kTol, 0.0))
            zeroOk = false;
    }
    ALG_CHECK(zeroOk, "rodrigues 零旋转角生成 3x3 单位矩阵");

    const double pi = std::acos(-1.0);
    double rz[9];
    mathcore::rodrigues(0.0, 0.0, pi / 2.0, rz);
    // R = [[0,-1,0],[1,0,0],[0,0,1]]：将 X 轴 (1,0,0) 映射到 Y 轴 (0,1,0)。
    ALG_CHECK(mathcore::nearEqual(rz[0], 0.0, kTol, 0.0) &&
              mathcore::nearEqual(rz[3], 1.0, kTol, 0.0) &&
              mathcore::nearEqual(rz[6], 0.0, kTol, 0.0),
              "rodrigues 绕 Z 轴旋转 90 度将 X 轴映射到 Y 轴");

    double generalR[9];
    mathcore::rodrigues(0.3, -0.5, 0.2, generalR);
    bool unitCols = true;
    bool orthogonal = true;
    for (int c = 0; c < 3; ++c) {
        double norm2 = 0.0;
        for (int r = 0; r < 3; ++r)
            norm2 += generalR[r * 3 + c] * generalR[r * 3 + c];
        if (!mathcore::nearEqual(norm2, 1.0, kTol, 0.0))
            unitCols = false;
        for (int c2 = c + 1; c2 < 3; ++c2) {
            double dot = 0.0;
            for (int r = 0; r < 3; ++r)
                dot += generalR[r * 3 + c] * generalR[r * 3 + c2];
            if (!mathcore::nearEqual(dot, 0.0, kTol, 0.0))
                orthogonal = false;
        }
    }
    ALG_CHECK(unitCols, "rodrigues 各列向量长度为 1");
    ALG_CHECK(orthogonal, "rodrigues 各列向量两两正交");
}

// ---- MathCore 统计 ---------------------------------------------------------
void testMathCoreStats()
{
    std::printf("[MathCore] mean / stddev / median / mad / madn / quantile\n");

    const double v[5] = { 1.0, 2.0, 3.0, 4.0, 5.0 };
    ALG_CHECK(mathcore::nearEqual(mathcore::mean(v, 5), 3.0, kTol, 0.0),
              "1..5 的均值等于 3");
    ALG_CHECK(mathcore::nearEqual(mathcore::stddev(v, 5), std::sqrt(2.0), kTol, 0.0),
              "1..5 的总体标准差等于 sqrt(2)");
    ALG_CHECK(mathcore::nearEqual(mathcore::median(v, 5), 3.0, kTol, 0.0),
              "1..5 的中位数等于 3");
    ALG_CHECK(mathcore::nearEqual(mathcore::mad(v, 5), 1.0, kTol, 0.0),
              "1..5 的中位数绝对偏差等于 1");
    ALG_CHECK(mathcore::nearEqual(mathcore::madn(v, 5), mathcore::MADN, kTol, 0.0),
              "madn 等于 mad 乘以 MADN 常数");

    const double even[4] = { 1.0, 2.0, 3.0, 4.0 };
    ALG_CHECK(mathcore::nearEqual(mathcore::median(even, 4), 2.5, kTol, 0.0),
              "偶数个元素序列 1..4 的中位数等于 2.5");
    ALG_CHECK(mathcore::nearEqual(mathcore::quantile(even, 4, 0.5), 2.5, kTol, 0.0),
              "1..4 在 q=0.5 处的分位数等于 2.5");
    ALG_CHECK(mathcore::nearEqual(mathcore::quantile(v, 5, 0.0), 1.0, kTol, 0.0) &&
              mathcore::nearEqual(mathcore::quantile(v, 5, 1.0), 5.0, kTol, 0.0),
              "q=0 时分位数取最小值，q=1 时分位数取最大值");
}

// ---- MathOptim 内联工具 ----------------------------------------------------
void testMathOptimPure()
{
    std::printf("[MathOptim] makeRng / ltsH / huberRho / huberPsiOverU / bisquareRho / bisquarePsiOverU\n");

    mathcore::Rng rngA = mathoptim::makeRng(20261122ULL);
    mathcore::Rng rngB = mathoptim::makeRng(20261122ULL);
    const double uA = rngA.uniform();
    const double uB = rngB.uniform();
    ALG_CHECK(uA == uB, "makeRng 相同种子生成相同序列");
    ALG_CHECK(uA >= 0.0 && uA < 1.0, "Rng uniform 取值落在 [0,1) 区间");

    ALG_CHECK(mathoptim::ltsH(10, 2) == 6, "ltsH(10,2) 等于 6");

    const double k = mathoptim::HUBER_K;
    ALG_CHECK(mathcore::nearEqual(mathoptim::huberRho(0.0), 0.0, kTol, 0.0),
              "huberRho 在 u=0 处等于 0");
    ALG_CHECK(mathcore::nearEqual(mathoptim::huberRho(2.0), k * 2.0 - 0.5 * k * k, kTol, 0.0),
              "当 |u|>k 时 huberRho 等于 k|u|-k^2/2");
    ALG_CHECK(mathcore::nearEqual(mathoptim::huberPsiOverU(0.0), 1.0, kTol, 0.0) &&
              mathcore::nearEqual(mathoptim::huberPsiOverU(2.0), k / 2.0, kTol, 0.0),
              "huberPsiOverU 在 u=0 处等于 1，当 |u|>k 时等于 k/|u|");

    ALG_CHECK(mathcore::nearEqual(mathoptim::bisquareRho(0.0), 0.0, kTol, 0.0) &&
              mathcore::nearEqual(mathoptim::bisquareRho(mathoptim::MM_BISQUARE_C1), 1.0, kTol, 0.0),
              "bisquareRho 在 u=0 处等于 0，在 |u|=c 处等于 1");
    ALG_CHECK(mathcore::nearEqual(mathoptim::bisquarePsiOverU(0.0), 1.0, kTol, 0.0) &&
              mathcore::nearEqual(mathoptim::bisquarePsiOverU(mathoptim::MM_BISQUARE_C1), 0.0, kTol, 0.0),
              "bisquarePsiOverU 在 u=0 处等于 1，在 |u|=c 处等于 0");
}

} // 匿名命名空间

int main()
{
    std::printf("=== 核心层与 CommonAlg 示例 ===\n");
    testCommonAlg();
    testMathCoreLinear();
    testMathCoreRotation();
    testMathCoreStats();
    testMathOptimPure();
    return alg_example::summary("Core");
}
