// [L2 原子] CloudMesh 门面：surfaceConvexHull / surfaceConcaveHull / surfaceSmoothMLS / meshCropByOBB / meshVertexNormals / meshFaceNormals / surfaceMeshClusterDecimate / surfaceMeshLaplacianSmooth / measureMeshArea / measureMeshVolume。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDMESH_H
#define SHAPELY3DCORE_CLOUDMESH_H

#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudMesh = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDMESH_H
