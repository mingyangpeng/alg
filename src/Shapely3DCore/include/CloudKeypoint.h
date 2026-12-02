// [L2 原子] CloudKeypoint 门面：keypointHarris3D / keypointISS3D。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDKEYPOINT_H
#define SHAPELY3DCORE_CLOUDKEYPOINT_H

#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudKeypoint = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDKEYPOINT_H
