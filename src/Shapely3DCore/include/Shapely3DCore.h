// [总入口] Shapely3DCore.h —— 3D Core 唯一公共入口（L1–L4 门面全在这里）。
// PCL 必选；零 GEOS、零 Shapely2DCore、零 OpenCV（OpenCV 只在能力层与测试 exe）。
#ifndef SHAPELY3DCORE_H
#define SHAPELY3DCORE_H

#include <stdint.h>

#include "Shapely3DCore_export.h"
#include "Types.h"
#include "CloudIndex.h"
#include "StereoCore.h"
#include "CloudFilter.h"
#include "CloudExtract.h"
#include "CloudTransform.h"
#include "CloudFeature.h"
#include "CloudKeypoint.h"
#include "CloudFit.h"
#include "CloudSegment.h"
#include "CloudMeasure.h"
#include "CloudMesh.h"
#include "CloudRegistration.h"
#include "CloudSurface.h"
#include "CloudBridge.h"
#include "CloudIO.h"
#include "MeshIO.h"
#include "HeightMapIO.h"
#include "CloudAdapter.hpp"
// 兼容别名（弃用，G4 后一个发布周期删除）
#include "CloudProcessor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* §3.4 同构建矩阵握手：返回 ALGO_ABI_VERSION。 */
SHAPELY3DCORE_EXPORT uint32_t Shapely3DCore_GetAbiVersion(void);

/* §3.4 同构建矩阵握手：静态字符串，无需释放。 */
SHAPELY3DCORE_EXPORT const char* Shapely3DCore_GetBuildInfo(void);

/* 语义版本：1.0.0。版本历史最新条目在文件末尾。 */
SHAPELY3DCORE_EXPORT const char* Shapely3DCore_GetVersion(void);

#ifdef __cplusplus
}
#endif

#endif // SHAPELY3DCORE_H

/*
 * 版本历史（check_version_sync.py 的权威源）：
 * 1.0.0 + 从 ShapelyAlg 拆出 3D 点云算子，按 L1–L4 分级建门面。
 */
