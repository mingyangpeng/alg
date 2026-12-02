#ifndef MATHCORE_LINEAR_H
#define MATHCORE_LINEAR_H

// MathCore_Linear —— 4x4 变换矩阵、Rodrigues、对称阵 Jacobi 特征分解。
// 约定：
//   * 矩阵为 double[16] 行主序；列向量 v' = M·v；平移位于索引 3/7/11。
//   * mat4Multiply(out = A·B) 与 Stereo::composeTransform(B, A, out) 语义一致：
//     out = B·A 表示先应用 A 再应用 B。
//   * jacobiSym3/jacobiSym4 的特征值升序排列；特征向量矩阵按列存放
//     （第 j 列 = 第 j 个特征值对应向量）。
// 全部 inline，无进程级可变状态。

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace mathcore {

inline void mat4Identity(double out[16])
{
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            out[r * 4 + c] = (r == c) ? 1.0 : 0.0;
}

// 高斯-约当消元 + 部分主元（[A | I] → [I | A⁻¹]）。
// 成功返回 true；奇异或非有限输入返回 false，此时 out 不变。
inline bool mat4Inverse(const double m[16], double out[16])
{
    double a[4][8];
    double scale = 0.0;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            a[r][c] = m[r * 4 + c];
            if (!std::isfinite(a[r][c]))
                return false;
            scale = (std::max)(scale, std::fabs(a[r][c]));
        }
        for (int c = 4; c < 8; ++c)
            a[r][c] = (c == 4 + r) ? 1.0 : 0.0;
    }
    if (!(scale > 0.0))
        return false;
    for (int col = 0; col < 4; ++col) {
        int piv = col;
        for (int r = col + 1; r < 4; ++r)
            if (std::fabs(a[r][col]) > std::fabs(a[piv][col]))
                piv = r;
        if (!(std::fabs(a[piv][col]) > 1e-12 * scale))
            return false;
        if (piv != col)
            for (int c = 0; c < 8; ++c)
                std::swap(a[col][c], a[piv][c]);
        const double inv = 1.0 / a[col][col];
        for (int c = 0; c < 8; ++c)
            a[col][c] *= inv;
        for (int r = 0; r < 4; ++r) {
            if (r == col)
                continue;
            const double f = a[r][col];
            if (f == 0.0)
                continue;
            for (int c = 0; c < 8; ++c)
                a[r][c] -= f * a[col][c];
        }
    }
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) {
            if (!std::isfinite(a[r][4 + c]))
                return false;
            out[r * 4 + c] = a[r][4 + c];
        }
    return true;
}

// 行主序矩阵乘：out[r*4+c] = Σ_k A[r*4+k] * B[k*4+c]。
inline void mat4Multiply(const double A[16], const double B[16], double out[16])
{
    double tmp[16];
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k)
                s += A[r * 4 + k] * B[k * 4 + c];
            tmp[r * 4 + c] = s;
        }
    for (int i = 0; i < 16; ++i)
        out[i] = tmp[i];
}

// 列向量变换：v' = M·(x,y,z,1)ᵀ。输出允许与输入别名无关（输出为独立引用）。
inline void mat4TransformPoint(const double m[16], double x, double y, double z,
                               double& ox, double& oy, double& oz)
{
    ox = m[0] * x + m[1] * y + m[2] * z + m[3];
    oy = m[4] * x + m[5] * y + m[6] * z + m[7];
    oz = m[8] * x + m[9] * y + m[10] * z + m[11];
}

// Rodrigues：旋转向量 (wx,wy,wz) → 3x3 行主序旋转矩阵 R。
// ‖w‖ < 1e-8 时用二阶展开 R ≈ I + [w]× + 0.5·[w]×²，避免 sinθ/θ 消去误差。
inline void rodrigues(double wx, double wy, double wz, double R[9])
{
    const double th2 = wx * wx + wy * wy + wz * wz;
    if (!(th2 > 0.0) || !std::isfinite(th2)) {
        R[0] = R[4] = R[8] = 1.0;
        R[1] = R[2] = R[3] = R[5] = R[6] = R[7] = 0.0;
        return;
    }
    // Rodrigues：R = c·I + a·[w]× + b·w wᵀ
    //   a = sin(θ)/θ，b = (1-cos θ)/θ²。a、b 的系数配**未归一化**的 w：
    //   若把 w 先归一化成 u，b 必须改为 (1-cos θ)，不能混用。
    // 小角分支用泰勒稳定值 a=1、b=1/2（避免 θ→0 时 0/0）。
    double a, b, c;
    if (th2 < 1e-16) {
        a = 1.0;
        b = 0.5;
        c = 1.0 - 0.5 * th2;
    } else {
        const double th = std::sqrt(th2);
        const double invTh = 1.0 / th;
        a = std::sin(th) * invTh;
        c = std::cos(th);
        b = (1.0 - c) * invTh * invTh;
    }
    R[0] = c + b * wx * wx;
    R[1] = a * (-wz) + b * wx * wy;
    R[2] = a * wy + b * wx * wz;
    R[3] = a * wz + b * wy * wx;
    R[4] = c + b * wy * wy;
    R[5] = a * (-wx) + b * wy * wz;
    R[6] = a * (-wy) + b * wz * wx;
    R[7] = a * wx + b * wz * wy;
    R[8] = c + b * wz * wz;
}

// 循环 Jacobi 特征分解（对称正定/半正定/不定均可），对称阵按行主序 N×N 存放。
// 输出特征值升序；特征向量按列存放；sweeps ∈ [0,50]，收敛阈值 1e-14 × ‖A‖。
inline bool jacobiSym3(const double A[9], double values[3], double vectors[9])
{
    double a[3][3];
    double v[3][3];
    double norm = 0.0;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            a[i][j] = A[i * 3 + j];
            if (!std::isfinite(a[i][j]))
                return false;
            norm = (std::max)(norm, std::fabs(a[i][j]));
            v[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    for (int sweep = 0; sweep < 50; ++sweep) {
        double off = 0.0;
        for (int i = 0; i < 3; ++i)
            for (int j = i + 1; j < 3; ++j)
                off += std::fabs(a[i][j]);
        if (off <= 1e-14 * norm)
            break;
        for (int p = 0; p < 2; ++p) {
            for (int q = p + 1; q < 3; ++q) {
                const double apq = a[p][q];
                if (std::fabs(apq) <= 1e-300)
                    continue;
                const double tau = (a[q][q] - a[p][p]) / (2.0 * apq);
                const double t = (tau >= 0.0)
                    ? 1.0 / (tau + std::sqrt(1.0 + tau * tau))
                    : -1.0 / (-tau + std::sqrt(1.0 + tau * tau));
                const double cs = 1.0 / std::sqrt(1.0 + t * t);
                const double sn = t * cs;
                for (int k = 0; k < 3; ++k) {
                    if (k == p || k == q)
                        continue;
                    const double akp = a[k][p], akq = a[k][q];
                    a[k][p] = a[p][k] = cs * akp - sn * akq;
                    a[k][q] = a[q][k] = sn * akp + cs * akq;
                }
                const double app = a[p][p], aqq = a[q][q];
                a[p][p] = cs * cs * app - 2.0 * sn * cs * apq + sn * sn * aqq;
                a[q][q] = sn * sn * app + 2.0 * sn * cs * apq + cs * cs * aqq;
                a[p][q] = a[q][p] = 0.0;
                for (int k = 0; k < 3; ++k) {
                    const double vkp = v[k][p], vkq = v[k][q];
                    v[k][p] = cs * vkp - sn * vkq;
                    v[k][q] = sn * vkp + cs * vkq;
                }
            }
        }
    }
    int order[3] = { 0, 1, 2 };
    for (int i = 0; i < 3; ++i)
        for (int j = i + 1; j < 3; ++j)
            if (a[order[j]][order[j]] < a[order[i]][order[i]])
                std::swap(order[i], order[j]);
    for (int j = 0; j < 3; ++j) {
        values[j] = a[order[j]][order[j]];
        if (!std::isfinite(values[j]))
            return false;
        for (int i = 0; i < 3; ++i)
            vectors[i * 3 + j] = v[i][order[j]];
    }
    return true;
}

// 4x4 对称阵版本；约定同 jacobiSym3。
inline bool jacobiSym4(const double A[16], double values[4], double vectors[16])
{
    double a[4][4];
    double v[4][4];
    double norm = 0.0;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            a[i][j] = A[i * 4 + j];
            if (!std::isfinite(a[i][j]))
                return false;
            norm = (std::max)(norm, std::fabs(a[i][j]));
            v[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    for (int sweep = 0; sweep < 50; ++sweep) {
        double off = 0.0;
        for (int i = 0; i < 4; ++i)
            for (int j = i + 1; j < 4; ++j)
                off += std::fabs(a[i][j]);
        if (off <= 1e-14 * norm)
            break;
        for (int p = 0; p < 3; ++p) {
            for (int q = p + 1; q < 4; ++q) {
                const double apq = a[p][q];
                if (std::fabs(apq) <= 1e-300)
                    continue;
                const double tau = (a[q][q] - a[p][p]) / (2.0 * apq);
                const double t = (tau >= 0.0)
                    ? 1.0 / (tau + std::sqrt(1.0 + tau * tau))
                    : -1.0 / (-tau + std::sqrt(1.0 + tau * tau));
                const double cs = 1.0 / std::sqrt(1.0 + t * t);
                const double sn = t * cs;
                for (int k = 0; k < 4; ++k) {
                    if (k == p || k == q)
                        continue;
                    const double akp = a[k][p], akq = a[k][q];
                    a[k][p] = a[p][k] = cs * akp - sn * akq;
                    a[k][q] = a[q][k] = sn * akp + cs * akq;
                }
                const double app = a[p][p], aqq = a[q][q];
                a[p][p] = cs * cs * app - 2.0 * sn * cs * apq + sn * sn * aqq;
                a[q][q] = sn * sn * app + 2.0 * sn * cs * apq + cs * cs * aqq;
                a[p][q] = a[q][p] = 0.0;
                for (int k = 0; k < 4; ++k) {
                    const double vkp = v[k][p], vkq = v[k][q];
                    v[k][p] = cs * vkp - sn * vkq;
                    v[k][q] = sn * vkp + cs * vkq;
                }
            }
        }
    }
    int order[4] = { 0, 1, 2, 3 };
    for (int i = 0; i < 4; ++i)
        for (int j = i + 1; j < 4; ++j)
            if (a[order[j]][order[j]] < a[order[i]][order[i]])
                std::swap(order[i], order[j]);
    for (int j = 0; j < 4; ++j) {
        values[j] = a[order[j]][order[j]];
        if (!std::isfinite(values[j]))
            return false;
        for (int i = 0; i < 4; ++i)
            vectors[i * 4 + j] = v[i][order[j]];
    }
    return true;
}

// 4x4 对称阵最小特征值对应单位特征向量（列 0）。
inline bool smallestEigenVector(const double A[16], double out[4])
{
    double values[4];
    double vectors[16];
    if (!jacobiSym4(A, values, vectors))
        return false;
    for (int i = 0; i < 4; ++i)
        out[i] = vectors[i * 4 + 0];
    return true;
}

// 3x3 对称阵最小特征值对应单位特征向量（列 0）；PCA/OBB 用。
inline bool smallestEigenVector3(const double A[9], double out[3])
{
    double values[3];
    double vectors[9];
    if (!jacobiSym3(A, values, vectors))
        return false;
    for (int i = 0; i < 3; ++i)
        out[i] = vectors[i * 3 + 0];
    return true;
}

} // namespace mathcore

#endif // MATHCORE_LINEAR_H
