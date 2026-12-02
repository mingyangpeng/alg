// [L2 原子] CloudSegment 门面：segmentPlaneRANSAC / segmentEuclideanCluster / segmentDBSCAN / segmentRegionGrowing / segmentPlanesMulti / segmentConditionalEuclidean。
// G5 下沉：segmentGroundPlane（PMF）/ segmentMinCut（能力层 SegmentCloud method 6/7）。
// 迁移期采用 using 别名指向 CloudProcessorImpl 的既有实现，签名与数值结果逐位不变。
#ifndef SHAPELY3DCORE_CLOUDSEGMENT_H
#define SHAPELY3DCORE_CLOUDSEGMENT_H

#include "CloudProcessorImpl.h"

namespace shapely {

template <typename PointT>
using CloudSegment = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUDSEGMENT_H
