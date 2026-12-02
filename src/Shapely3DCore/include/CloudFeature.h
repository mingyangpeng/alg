// [L2 原子] CloudFeature 门面：featureNormalEstimation / featureNormalEstimationRadius / featureOrientNormalsToDirection / featureOrientNormalsTowardsPoint / featureOrientNormalsConsistentTangentPlane / featureFPFH / featureCovariances / featureMahalanobisDistance / featureNearestNeighborDistance。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDFEATURE_H
#define SHAPELY3DCORE_CLOUDFEATURE_H

#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudFeature = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDFEATURE_H
