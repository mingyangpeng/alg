// [L1 基座 / L4 边界共用] 三维 POD 薄封装（docs/架构设计.md §4.4）。
#ifndef SHAPELY3DCORE_TYPES_H
#define SHAPELY3DCORE_TYPES_H

// shapely 库内部轻量数据结构（公共头文件，零第三方依赖）。
// G1 起为 src/AlgoTypes.h 的薄封装：只继承 AlgoTypes POD，追加默认构造函数、
// 值构造函数与成员函数；不新增数据成员，sizeof 与 POD 严格相等。
// 所有对外输出统一使用这些结构与 double 精度，不绑定 GEOS/OpenCV/PCL/Eigen。
//
// 值构造函数的作用：POD 无默认成员初始化，默认值由本文件的构造函数恢复；
// 同时保持现有 Point2d{x,y} / Point3d{x,y,z} / AABB3d{...} 等调用语法不变。

#include <cstddef>
#include <type_traits>
#include <vector>

#include "Shapely3DCore_export.h"
#include "AlgoTypes.h"

namespace shapely {

// 二维点（double，单位由使用方约定，本项目惯例 mm）。
// 也作为 Geom 顶点输出的载体。
// G4：2DCore 的 Types.h 含逐字相同的 Point2d / BoundingBox2d 定义。
// BusinessAlg 等同时依赖两个 Core 的 TU 会先后 include 两份 Types.h，
// 用共享宏确保只定义一次（定义完全一致，不违反 ODR）。
#ifndef SHAPELY_POINT2D_DEFINED
#define SHAPELY_POINT2D_DEFINED
struct Point2d : AlgoPoint2d {
    Point2d() : AlgoPoint2d{ 0.0, 0.0 } {}
    Point2d(double x_, double y_) : AlgoPoint2d{ x_, y_ } {}
};

// 三维点（double）。Stereo 点集的原生载体；鸭子类型工厂也输出到此结构。
struct Point3d : AlgoPoint3d {
    Point3d() : AlgoPoint3d{ 0.0, 0.0, 0.0 } {}
    Point3d(double x_, double y_, double z_) : AlgoPoint3d{ x_, y_, z_ } {}
};

// 二维轴对齐包围盒（AABB）。
struct BoundingBox2d : AlgoAABB2 {
    BoundingBox2d() : AlgoAABB2{ 0.0, 0.0, 0.0, 0.0, 0 } {}

    double width()  const { return max_x - min_x; }   // X 向边长
    double height() const { return max_y - min_y; }   // Y 向边长
};
#endif // SHAPELY_POINT2D_DEFINED 已提供同款 2D POD

// 三维轴对齐包围盒（AABB，三轴与世界坐标系平行）。
struct AABB3d : AlgoAABB3 {
    AABB3d() : AlgoAABB3{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0 } {}
    AABB3d(double min_x_, double min_y_, double min_z_,
           double max_x_, double max_y_, double max_z_, int32_t valid_)
        : AlgoAABB3{ min_x_, min_y_, min_z_, max_x_, max_y_, max_z_, valid_ } {}

    /// 体积 = 三边长乘积（单位立方）。无效盒返回 0 或负数（未校验）。
    double volume() const { return (max_x - min_x) * (max_y - min_y) * (max_z - min_z); }

    /// 是否与 o 空间重叠（三轴投影区间均重叠；边界接触算相交）。
    /// 任一方 invalid 返回 false。
    bool intersects(const AABB3d& o) const
    {
        return valid && o.valid &&
               min_x <= o.max_x && o.min_x <= max_x &&
               min_y <= o.max_y && o.min_y <= max_y &&
               min_z <= o.max_z && o.min_z <= max_z;
    }

    /// 是否完全包含 o（o 全部落在本盒内部，边界接触算包含）。
    bool contains(const AABB3d& o) const
    {
        return valid && o.valid &&
               min_x <= o.min_x && max_x >= o.max_x &&
               min_y <= o.min_y && max_y >= o.max_y &&
               min_z <= o.min_z && max_z >= o.max_z;
    }
};

// 三维有向包围盒（OBB，PCA 主轴对齐，比 AABB 更贴合真实物体）。
struct SHAPELY3DCORE_EXPORT OBB3d : AlgoOBB3 {
    OBB3d()
        : AlgoOBB3{ AlgoPoint3d{ 0.0, 0.0, 0.0 },
                    { 0.0, 0.0, 0.0 },
                    { 1.0, 0.0, 0.0,
                      0.0, 1.0, 0.0,
                      0.0, 0.0, 1.0 },
                    0 } {}
    OBB3d(const AlgoPoint3d& center_,
          const double (&extents_)[3],
          const double (&rotation_)[9],
          int32_t valid_)
        : AlgoOBB3{ center_,
                    { extents_[0], extents_[1], extents_[2] },
                    { rotation_[0], rotation_[1], rotation_[2],
                      rotation_[3], rotation_[4], rotation_[5],
                      rotation_[6], rotation_[7], rotation_[8] },
                    valid_ } {}

    /// 体积 = 8 × 三半长乘积（恒 ≤ 同点集的 AABB 体积）。
    double volume() const { return 8.0 * extents[0] * extents[1] * extents[2]; }

    /// 是否与 o 空间重叠。SAT 分离轴判定：A 三轴 + B 三轴 + 9 叉积轴，共 15 轴，
    /// 任一轴投影分离即不相交。O(n) 常数较大，适合少量盒间的精确判定。
    bool intersects(const OBB3d& o) const;

    /// 是否完全包含 o：o 的 8 个角点全部变换到本盒主轴系内判定。
    bool contains(const OBB3d& o) const;
};

// ---- 结构契约静态断言 ----------------------------------------------------
// 这些结构是与宿主/PCL 交换数据的布局契约（按值传参、memcpy/PCL 点云互转）。
// 薄封装不得引入虚函数、vtable、新增数据成员或布局漂移；编译期即失败。
// 迁移时把原 <= / < 上限断言收紧为 == 实测基准值（MSVC x64 / C++17）。

static_assert(std::is_trivially_copyable<Point2d>::value &&
              std::is_standard_layout<Point2d>::value,
              "Point2d must stay trivially copyable / standard layout");
static_assert(std::is_trivially_copyable<Point3d>::value &&
              std::is_standard_layout<Point3d>::value,
              "Point3d must stay trivially copyable / standard layout");
static_assert(std::is_trivially_copyable<BoundingBox2d>::value &&
              std::is_standard_layout<BoundingBox2d>::value,
              "BoundingBox2d must stay trivially copyable / standard layout");
static_assert(std::is_trivially_copyable<AABB3d>::value &&
              std::is_standard_layout<AABB3d>::value,
              "AABB3d must stay trivially copyable / standard layout");
static_assert(std::is_trivially_copyable<OBB3d>::value &&
              std::is_standard_layout<OBB3d>::value,
              "OBB3d must stay trivially copyable / standard layout");

static_assert(sizeof(Point2d) == sizeof(double) * 2, "Point2d layout drift");
static_assert(sizeof(Point3d) == sizeof(double) * 3, "Point3d layout drift");
static_assert(sizeof(BoundingBox2d) == 40, "BoundingBox2d must be 40B (4 double + int32_t)");
static_assert(sizeof(AABB3d) == 56, "AABB3d must be 56B (6 double + int32_t)");
static_assert(sizeof(OBB3d) == 128, "OBB3d must be 128B");

// 薄封装与 AlgoTypes POD 严格同宽；不新增数据成员。
static_assert(sizeof(Point2d) == sizeof(AlgoPoint2d), "Point2d must equal AlgoPoint2d");
static_assert(sizeof(Point3d) == sizeof(AlgoPoint3d), "Point3d must equal AlgoPoint3d");
static_assert(sizeof(BoundingBox2d) == sizeof(AlgoAABB2), "BoundingBox2d must equal AlgoAABB2");
static_assert(sizeof(AABB3d) == sizeof(AlgoAABB3), "AABB3d must equal AlgoAABB3");
static_assert(sizeof(OBB3d) == sizeof(AlgoOBB3), "OBB3d must equal AlgoOBB3");

} // namespace shapely

#endif // SHAPELY3DCORE_TYPES_H
