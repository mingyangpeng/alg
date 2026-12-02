// [L2 原子] CloudTransform 门面：transApplyMatrix / transProject / transTranslate / transRotate / transRotateAround / transScale / transScaleAround。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDTRANSFORM_H
#define SHAPELY3DCORE_CLOUDTRANSFORM_H

#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudTransform = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDTRANSFORM_H
