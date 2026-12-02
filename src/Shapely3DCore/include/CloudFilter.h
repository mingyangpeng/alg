// [L2 原子] CloudFilter 门面：filterVoxelGrid / filterApproxVoxelGrid / filterRandomSample / filterUniformSample / filterFarthestPointSample / filterRemoveNonFinite / filterRemoveDuplicates / filterPassThrough / filterStatisticalOutlier / filterRadiusOutlier / filterConditionalXYZ / filterVoxelGridAndTrace。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDFILTER_H
#define SHAPELY3DCORE_CLOUDFILTER_H

#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudFilter = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDFILTER_H
