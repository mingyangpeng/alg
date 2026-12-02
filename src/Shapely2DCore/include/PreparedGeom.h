// [L2 原子·几何] PreparedGeom 门面：ROI 空间索引缓存。
#ifndef SHAPELY2DCORE_PREPARED_GEOM_H
#define SHAPELY2DCORE_PREPARED_GEOM_H

#include "Geom.h"

namespace shapely {

// =====================================================================
// PreparedGeom —— 预处理几何（空间索引缓存）
// =====================================================================
// 场景：一个几何（如 ROI 面）面对成百上千个其他几何反复做相交/包含判定。
// 普通谓词每次都重建被测几何的索引；Prepared 把索引构建一次缓存，
// 重复判定快约一个数量级。
//
// 生命周期：内部持有源几何的移动入副本（GEOS prepared 结构内部引用基础
// 几何指针，要求基础几何保活——由成员 base_ 自动保证）。
// 用法：
//   PreparedGeom roi = PreparedGeom::prepare(roiPoly);
//   for (const Geom& defect : defects)
//       if (roi.intersects(defect)) { ... }        // 判定走缓存索引
//
// 线程安全：与 Geom 相同——单个对象不可跨线程并发调用。

class SHAPELY2DCORE_EXPORT PreparedGeom
{
public:
    ~PreparedGeom();
    PreparedGeom(PreparedGeom&& other) noexcept;
    PreparedGeom& operator=(PreparedGeom&& other) noexcept;
    PreparedGeom(const PreparedGeom&) = delete;
    PreparedGeom& operator=(const PreparedGeom&) = delete;

    /// 从 Geom 构建预处理对象（内部克隆源几何并建索引）。
    /// 源几何为空对象时返回空 PreparedGeom（各判定恒 false）。
    static PreparedGeom prepare(const Geom& g);

    /// 是否构建成功。空对象的全部判定恒返回 false / -1。
    bool isEmpty() const;

    /// 快速相交判定（语义与 Geom::intersects 完全一致）。
    bool intersects(const Geom& other) const;

    /// 快速包含判定（语义与 Geom::contains 一致：躺卧在边界上的几何不算）。
    bool contains(const Geom& other) const;

    /// 快速覆盖判定（含边界：躺卧在边界上的几何算 covers=true，与 contains 互补）。
    bool covers(const Geom& other) const;

    /// 快速距离（语义与 Geom::distanceTo 一致；空对象/失败返回 -1）。
    double distanceTo(const Geom& other) const;

private:
    PreparedGeom();                       // 空对象
    explicit PreparedGeom(void* prep);    // 接管底层句柄（内部）

    Geom base_;                           // 持有源几何（prepared 内部引用它，必须保活）
    const void* prep_ = nullptr;          // GEOSPreparedGeometry*（隐藏在 .cpp）
};

} // namespace shapely

#endif // SHAPELY2DCORE_PREPARED_GEOM_H
