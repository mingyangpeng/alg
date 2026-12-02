#ifndef SHAPELY2DCORE_TYPES_H
#define SHAPELY2DCORE_TYPES_H

// [L1 基座 / L2 原子共用] 二维 POD 薄封装（docs/架构设计.md §4.4）。
// 只继承 AlgoTypes.h 的 AlgoPoint2d / AlgoAABB2，不新增数据成员；
// 默认值由构造函数恢复，sizeof 与 POD 严格相等。

#include <cstddef>
#include <type_traits>

#include "AlgoTypes.h"

namespace shapely {

// 与 Shapely3DCore/include/Types.h 共享的 2D POD 定义守卫：两个 Core 各自
// 提供逐字相同的 Point2d / BoundingBox2d，BusinessAlg 等同时依赖两个 Core
// 的 TU 会先后 include 两份 Types.h，用本宏确保只定义一次（定义相同，不违反 ODR）。
#ifndef SHAPELY_POINT2D_DEFINED
#define SHAPELY_POINT2D_DEFINED

struct Point2d : AlgoPoint2d {
    Point2d() : AlgoPoint2d{ 0.0, 0.0 } {}
    Point2d(double x_, double y_) : AlgoPoint2d{ x_, y_ } {}
};

struct BoundingBox2d : AlgoAABB2 {
    BoundingBox2d() : AlgoAABB2{ 0.0, 0.0, 0.0, 0.0, 0 } {}

    double width()  const { return max_x - min_x; }
    double height() const { return max_y - min_y; }
};
#endif // SHAPELY_POINT2D_DEFINED

static_assert(std::is_trivially_copyable<Point2d>::value &&
              std::is_standard_layout<Point2d>::value,
              "Point2d must stay trivially copyable / standard layout");
static_assert(std::is_trivially_copyable<BoundingBox2d>::value &&
              std::is_standard_layout<BoundingBox2d>::value,
              "BoundingBox2d must stay trivially copyable / standard layout");
static_assert(sizeof(Point2d) == sizeof(double) * 2, "Point2d layout drift");
static_assert(sizeof(BoundingBox2d) == 40, "BoundingBox2d must be 40B");
static_assert(sizeof(Point2d) == sizeof(AlgoPoint2d), "Point2d must equal AlgoPoint2d");
static_assert(sizeof(BoundingBox2d) == sizeof(AlgoAABB2), "BoundingBox2d must equal AlgoAABB2");

} // namespace shapely

#endif // SHAPELY2DCORE_TYPES_H
