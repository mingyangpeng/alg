// Core layer example: CommonAlg C ABI + MathCore (header-only) + MathOptim (inline).
// Pure ASCII source to avoid encoding issues; all descriptions in English.
#include "example_util.h"                 // ALG_CHECK / alg_example::summary
#include "CommonAlg_api.h"                // CommonAlg C ABI
#include "MathCore/MathCore.h"            // MathCore header-only inline helpers
#include "MathOptim/MathOptim_Loss.h"     // Huber / bisquare inline loss
#include "MathOptim/MathOptim_Random.h"   // makeRng inline helper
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

// ---- CommonAlg C ABI -------------------------------------------------------
void testCommonAlg()
{
    std::printf("[CommonAlg] C ABI\n");

    const uint32_t abi = CommonAlg_GetAbiVersion();
    ALG_CHECK(abi == ALGO_ABI_VERSION, "CommonAlg_GetAbiVersion matches ABI");

    const char* info = CommonAlg_GetBuildInfo();
    ALG_CHECK(info != nullptr, "CommonAlg_GetBuildInfo non-null");
    ALG_CHECK(info != nullptr && std::strlen(info) > 0, "CommonAlg_GetBuildInfo non-empty");
    ALG_CHECK(info != nullptr && std::strstr(info, "ABI=1") != nullptr,
              "CommonAlg_GetBuildInfo contains ABI=1");

    CommonAlg_FreeString(nullptr);
    ALG_CHECK(CommonAlg_GetAbiVersion() == abi, "CommonAlg_FreeString(nullptr) is safe");
}

// ---- MathCore 4x4 matrix ---------------------------------------------------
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
    ALG_CHECK(identityOk, "mat4Identity gives 4x4 identity");

    // diag(2,3,4) with translation (1,2,3)
    const double m[16] = {
        2.0, 0.0, 0.0, 1.0,
        0.0, 3.0, 0.0, 2.0,
        0.0, 0.0, 4.0, 3.0,
        0.0, 0.0, 0.0, 1.0,
    };
    double inv[16];
    ALG_CHECK(mathcore::mat4Inverse(m, inv), "mat4Inverse succeeds returns true");

    double product[16];
    mathcore::mat4Multiply(m, inv, product);
    ALG_CHECK(mat4Near(product, ident), "mat4Multiply M*Inv == I");

    mathcore::mat4Multiply(m, ident, product);
    ALG_CHECK(mat4Near(product, m), "mat4Multiply M*I == M");

    double singular[16];
    mathcore::mat4Identity(singular);
    singular[5] = 0.0;
    double unused[16];
    ALG_CHECK(!mathcore::mat4Inverse(singular, unused), "mat4Inverse singular returns false");

    double ox = 0.0, oy = 0.0, oz = 0.0;
    mathcore::mat4TransformPoint(m, 1.0, 1.0, 1.0, ox, oy, oz);
    ALG_CHECK(mathcore::nearEqual(ox, 3.0, kTol, 0.0) &&
              mathcore::nearEqual(oy, 5.0, kTol, 0.0) &&
              mathcore::nearEqual(oz, 7.0, kTol, 0.0),
              "mat4TransformPoint maps (1,1,1) to (3,5,7)");
}

// ---- MathCore Rodrigues rotation ------------------------------------------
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
    ALG_CHECK(zeroOk, "rodrigues zero angle gives 3x3 identity");

    const double pi = std::acos(-1.0);
    double rz[9];
    mathcore::rodrigues(0.0, 0.0, pi / 2.0, rz);
    // R = [[0,-1,0],[1,0,0],[0,0,1]]: maps X axis (1,0,0) to Y axis (0,1,0).
    ALG_CHECK(mathcore::nearEqual(rz[0], 0.0, kTol, 0.0) &&
              mathcore::nearEqual(rz[3], 1.0, kTol, 0.0) &&
              mathcore::nearEqual(rz[6], 0.0, kTol, 0.0),
              "rodrigues Z axis 90deg maps X to Y");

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
    ALG_CHECK(unitCols, "rodrigues columns have unit length");
    ALG_CHECK(orthogonal, "rodrigues columns are orthogonal");
}

// ---- MathCore statistics --------------------------------------------------
void testMathCoreStats()
{
    std::printf("[MathCore] mean / stddev / median / mad / madn / quantile\n");

    const double v[5] = { 1.0, 2.0, 3.0, 4.0, 5.0 };
    ALG_CHECK(mathcore::nearEqual(mathcore::mean(v, 5), 3.0, kTol, 0.0),
              "mean of 1..5 is 3");
    ALG_CHECK(mathcore::nearEqual(mathcore::stddev(v, 5), std::sqrt(2.0), kTol, 0.0),
              "stddev population of 1..5 is sqrt(2)");
    ALG_CHECK(mathcore::nearEqual(mathcore::median(v, 5), 3.0, kTol, 0.0),
              "median of 1..5 is 3");
    ALG_CHECK(mathcore::nearEqual(mathcore::mad(v, 5), 1.0, kTol, 0.0),
              "median absolute deviation of 1..5 is 1");
    ALG_CHECK(mathcore::nearEqual(mathcore::madn(v, 5), mathcore::MADN, kTol, 0.0),
              "madn is mad scaled by MADN constant");

    const double even[4] = { 1.0, 2.0, 3.0, 4.0 };
    ALG_CHECK(mathcore::nearEqual(mathcore::median(even, 4), 2.5, kTol, 0.0),
              "median of even count 1..4 is 2.5");
    ALG_CHECK(mathcore::nearEqual(mathcore::quantile(even, 4, 0.5), 2.5, kTol, 0.0),
              "quantile q=0.5 of 1..4 is 2.5");
    ALG_CHECK(mathcore::nearEqual(mathcore::quantile(v, 5, 0.0), 1.0, kTol, 0.0) &&
              mathcore::nearEqual(mathcore::quantile(v, 5, 1.0), 5.0, kTol, 0.0),
              "quantile q=0 gives min and q=1 gives max");
}

// ---- MathOptim inline helpers ---------------------------------------------
void testMathOptimPure()
{
    std::printf("[MathOptim] makeRng / ltsH / huberRho / huberPsiOverU / bisquareRho / bisquarePsiOverU\n");

    mathcore::Rng rngA = mathoptim::makeRng(20261122ULL);
    mathcore::Rng rngB = mathoptim::makeRng(20261122ULL);
    const double uA = rngA.uniform();
    const double uB = rngB.uniform();
    ALG_CHECK(uA == uB, "makeRng same seed gives same sequence");
    ALG_CHECK(uA >= 0.0 && uA < 1.0, "Rng uniform in [0,1)");

    ALG_CHECK(mathoptim::ltsH(10, 2) == 6, "ltsH(10,2) is 6");

    const double k = mathoptim::HUBER_K;
    ALG_CHECK(mathcore::nearEqual(mathoptim::huberRho(0.0), 0.0, kTol, 0.0),
              "huberRho at u=0 is 0");
    ALG_CHECK(mathcore::nearEqual(mathoptim::huberRho(2.0), k * 2.0 - 0.5 * k * k, kTol, 0.0),
              "huberRho for |u|>k is k|u|-k^2/2");
    ALG_CHECK(mathcore::nearEqual(mathoptim::huberPsiOverU(0.0), 1.0, kTol, 0.0) &&
              mathcore::nearEqual(mathoptim::huberPsiOverU(2.0), k / 2.0, kTol, 0.0),
              "huberPsiOverU is 1 at u=0 and k/|u| for |u|>k");

    ALG_CHECK(mathcore::nearEqual(mathoptim::bisquareRho(0.0), 0.0, kTol, 0.0) &&
              mathcore::nearEqual(mathoptim::bisquareRho(mathoptim::MM_BISQUARE_C1), 1.0, kTol, 0.0),
              "bisquareRho is 0 at u=0 and 1 at |u|=c");
    ALG_CHECK(mathcore::nearEqual(mathoptim::bisquarePsiOverU(0.0), 1.0, kTol, 0.0) &&
              mathcore::nearEqual(mathoptim::bisquarePsiOverU(mathoptim::MM_BISQUARE_C1), 0.0, kTol, 0.0),
              "bisquarePsiOverU is 1 at u=0 and 0 at |u|=c");
}

} // namespace

int main()
{
    std::printf("=== Core and CommonAlg examples ===\n");
    testCommonAlg();
    testMathCoreLinear();
    testMathCoreRotation();
    testMathCoreStats();
    testMathOptimPure();
    return alg_example::summary("Core");
}
