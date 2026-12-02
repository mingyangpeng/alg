// [L2 原子] CloudMeasure 门面：measureMinMax / measureAABB / measureOBB / measureCentroid / measureMeanAndCovariance / measurePointCloudDistance / measureFlatness / measurePlaneAngle / measurePlaneIntersection / measurePointToMeshDistance / measurePointToMeshSignedDistance / measurePositionDeviation。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDMEASURE_H
#define SHAPELY3DCORE_CLOUDMEASURE_H

#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudMeasure = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDMEASURE_H
