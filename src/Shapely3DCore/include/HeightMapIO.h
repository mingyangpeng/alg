// [L4 边界] HeightMapIO：基线无导出函数，本阶段只承载 HeightMap 结构定义。
// HeightMap 定义位于 CloudProcessorImpl.h（Mesh3d 同文件）。
#ifndef SHAPELY3DCORE_HEIGHT_MAP_IO_H
#define SHAPELY3DCORE_HEIGHT_MAP_IO_H

#include "CloudIO_impl.h"

namespace shapely {

using HeightMapIO = HeightMapIO_Impl;

} // namespace shapely

#endif // SHAPELY3DCORE_HEIGHT_MAP_IO_H
