// [L1 基座] CloudIndex 门面：KdTree3 / treeKdTreeKNN / treeKdTreeRadiusSearch / treeOctreeVoxelSearch / treeOctreeBoxSearch / treeOctreeChangeDetection。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDINDEX_H
#define SHAPELY3DCORE_CLOUDINDEX_H

#include "StereoCore.h"
#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudIndex = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDINDEX_H
