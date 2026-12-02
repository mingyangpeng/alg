// [L3 组合] CloudRegistration 门面：registICP_PointToPoint / registICP_PointToPlane / registGICP / registNDT / registPCA / registMultiscaleICP / registFeatureMatching / registEvaluate / registInformationMatrix。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDREGISTRATION_H
#define SHAPELY3DCORE_CLOUDREGISTRATION_H

#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudRegistration = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDREGISTRATION_H
