// [总入口] Shapely2DCore.h —— 2D Core 唯一公共入口（L1–L4 门面全在这里）。
// 只依赖 GEOS / OpenCV / MathCore / MathOptim / AlgoTypes；零 PCL、零 3DCore。
#ifndef SHAPELY2DCORE_H
#define SHAPELY2DCORE_H

#include <stdint.h>

#include "Shapely2DCore_export.h"
#include "Types.h"
#include "Geom.h"
#include "PreparedGeom.h"
#include "GeomCVAdapter.hpp"
#include "ImageProcessor.h"
#include "ImageFit.h"
#include "ImageMatch.h"
#include "ImagePipeline.h"
#include "ImageAdapter.hpp"

#ifdef __cplusplus
extern "C" {
#endif

/* §3.4 同构建矩阵握手：返回 ALGO_ABI_VERSION。 */
SHAPELY2DCORE_EXPORT uint32_t Shapely2DCore_GetAbiVersion(void);

/* §3.4 同构建矩阵握手：静态字符串，无需释放。 */
SHAPELY2DCORE_EXPORT const char* Shapely2DCore_GetBuildInfo(void);

/* 语义版本：1.0.0。版本历史最新条目在文件末尾。 */
SHAPELY2DCORE_EXPORT const char* Shapely2DCore_GetVersion(void);

#ifdef __cplusplus
}
#endif

#endif // SHAPELY2DCORE_H

/*
 * 版本历史（check_version_sync.py 的权威源）：
 * 1.0.0 + 从 ShapelyAlg 拆出 2D 几何与图像算子，按 L1–L4 分级建门面。
 */
