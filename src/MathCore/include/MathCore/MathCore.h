#ifndef MATHCORE_H
#define MATHCORE_H

// MathCore —— 纯数学底座（header-only，零第三方依赖，硬规则 R6 无进程级可变状态）。
// 命名空间：mathcore
//
// 接口族（架构设计 §5.1）：
//   线代   mat4Identity / mat4Inverse / mat4Multiply / mat4TransformPoint
//          rodrigues / jacobiSym3 / jacobiSym4 / smallestEigenVector / smallestEigenVector3
//   统计   mean / stddev / median / mad / madn / quantile / covariance
//   几何   Plane / pointPlaneDistance / planeFrom3Points
//          convexHull2D / aabbFromPoints / obbFromPoints
//   数值   isFinite / clamp / nearEqual / makeRng（Rng 实例）
//   下沉   fitPlaneZ / fitCircle2D
//
// 矩阵约定：double[16] 行主序，列向量 v' = M·v，平移位于索引 3/7/11；
// mat4Multiply(A,B,out) ⇒ out = A·B，与 Stereo::composeTransform 一致。
// 符号约定：Plane 规范化后 ‖(a,b,c)‖ == 1 且 a、b、c 中第一个 |·| > 1e-15 的分量为正。

#include "MathCore_Types.h"
#include "MathCore_Numeric.h"
#include "MathCore_Linear.h"
#include "MathCore_Stats.h"
#include "MathCore_Geometry.h"
#include "MathCore_Fit.h"

#endif // MATHCORE_H
