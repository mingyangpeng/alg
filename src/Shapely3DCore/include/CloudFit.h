// [L2 原子] CloudFit 门面：fitPlane / fitSphere / fitLine3D / fitCylinder / fitCircle3D / fitCone / fitTorus / fitPlaneConstrained / fitStickRansac / fitEllipsoidRansac / fitQuadricSurface / planeResiduals / measureCircleRoundness / measureCylinderForm。
// G5 新增：fitPlaneRobust(LTS/MAD_TRIM/MM，内部调 MathOptim::robustFit) 与 fitCircle3DRobust（仅 Core 侧）。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDFIT_H
#define SHAPELY3DCORE_CLOUDFIT_H

#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudFit = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDFIT_H
