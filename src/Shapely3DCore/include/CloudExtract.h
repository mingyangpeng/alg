// [L2 原子] CloudExtract 门面：extractByIndices / extractByIndicesInverted / extractCropBox / extractCropOBB / extractByPolygonROI。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDEXTRACT_H
#define SHAPELY3DCORE_CLOUDEXTRACT_H

#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudExtract = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDEXTRACT_H
