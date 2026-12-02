#ifndef MATHCORE_TYPES_H
#define MATHCORE_TYPES_H

// MathCore_Types —— 数学底座的 POD 类型与不变量。
// 设计约束（架构设计 §5.1 / 硬规则 R6）：
//   * 本模块 header-only；全部函数 inline；无进程级可变状态（无全局/静态可变量、无静态缓存）。
//   * 无第三方依赖；仅用 C++17 标准头文件。
//   * 矩阵约定：4x4 为 double[16] 行主序，列向量 v' = M·v；平移位于索引 3/7/11。
//     与 Stereo::composeTransform（Stereo.cpp:634，out = B·A，先应用 A 再应用 B）一致。
//   * Plane 符号规范化：‖(a,b,c)‖ == 1，且 a、b、c 中第一个 |·| > 1e-15 的分量为正。
//   * Rng 为实例状态（xorshift64*）；随机数发生器必须按调用创建，禁止进程级共享 RNG。

#include <cstdint>

namespace mathcore {

// ---- 轻量几何 POD ---------------------------------------------------------

struct Point2 {
    double x = 0.0;
    double y = 0.0;
};

struct Point3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// 平面 a·x + b·y + c·z + d == 0。
// 不变量：normalize() 成功后 ‖(a,b,c)‖ == 1 且 a、b、c 中第一个
// |·| > 1e-15 的分量为正；pointPlaneDistance 直接返回带符号距离。
struct Plane {
    double a = 0.0;
    double b = 0.0;
    double c = 1.0;
    double d = 0.0;

    // 成功：返回 true，写入规范化的 (a,b,c,d)。
    // 失败：法向模长为 0 或非有限；返回 false，*this 不变。
    inline bool normalize();

    // true ⇔ 四个系数均有限且 ‖(a,b,c)‖ ∈ [1 - 1e-9, 1 + 1e-9]。
    inline bool valid() const;
};

struct AABB2 {
    double min_x = 0.0, min_y = 0.0;
    double max_x = 0.0, max_y = 0.0;
    bool valid = false;
};

struct AABB3 {
    double min_x = 0.0, min_y = 0.0, min_z = 0.0;
    double max_x = 0.0, max_y = 0.0, max_z = 0.0;
    bool valid = false;
};

// PCA 有向包围盒：rotation 为 3x3 行主序，第 d 行 = 第 d 主轴方向；
// extents[d] 为对应主轴半长。
struct OBB3 {
    Point3 center;
    double extents[3] = { 0.0, 0.0, 0.0 };
    double rotation[9] = {
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0,
    };
    bool valid = false;
};

// ---- 实例级随机数发生器（xorshift64*）------------------------------------

// 非进程级状态：每个 Rng 实例独立；同 seed 产生逐位一致的序列。
struct Rng {
    uint64_t state;

    explicit Rng(uint64_t seed) : state(seed == 0 ? 0x9E3779B97F4A7C15ULL : seed) {}

    inline uint64_t next();

    // 返回 [0, 1) 内的 double。
    inline double uniform();

    // n > 0 时返回 true 并写入 [0, n) 内整数；n <= 0 返回 false。
    inline bool uniformInt(int n, int& out);
};

} // namespace mathcore

#endif // MATHCORE_TYPES_H
