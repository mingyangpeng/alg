// [L3 组合] CloudSurface 门面：surfacePoisson / surfaceGreedyProjection / surfaceMarchingCubes / surfaceMarchingCubesRBF / surfaceGridProjection / surfaceOrganizedFastMesh。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDSURFACE_H
#define SHAPELY3DCORE_CLOUDSURFACE_H

#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudSurface = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDSURFACE_H
