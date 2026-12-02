// [兼容 / 弃用] CloudProcessor<PointT> 聚合别名。
// 迁移期保留，保证现有调用方（Point3DAlg tools / 测试 / bench）继续编译；
// 新代码按族使用 CloudFilter / CloudExtract / ... / CloudRegistration 门面。
// G4 完成并稳定一个发布周期后删除本文件。
#ifndef SHAPELY3DCORE_CLOUD_PROCESSOR_ALIAS_H
#define SHAPELY3DCORE_CLOUD_PROCESSOR_ALIAS_H

#include "CloudProcessorImpl.h"

namespace shapely {

// 弃用：聚合别名只指向唯一实现载体 CloudProcessorImpl；分级门面见各同名头文件。
template <typename PointT>
using CloudProcessor [[deprecated("use per-family facades, e.g. CloudFilter/CloudFit")]]
    = CloudProcessorImpl<PointT>;

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUD_PROCESSOR_ALIAS_H
