#ifndef SHAPELY_BOOST_COMPAT_H
#define SHAPELY_BOOST_COMPAT_H

// Boost iostreams + MSVC STL 兼容垫片（踩坑记录，详见 memory/project-shapely-geos.md）。
//
// 问题（历史）：1.9.1 时代的 pcl/io/boost.h → boost/iostreams/device/mapped_file.hpp
//   → positioning.hpp 的 streampos_to_fpos_t() 调 std::fpos::seekpos()，该非标成员
//   已被新 MSVC STL 移除（STL4019），编译报 C2039 "seekpos 不是 std::fpos 的成员"。
//
// 现状（PCL 1.15.1 + Boost 1.87）：
//   * PCL 1.15 的 pcl/io/ 下已没有 boost.h，全库无 #include <boost/iostreams/...>，
//     即已不可能触发该头；
//   * Boost 1.87 的 detail/config/fpos.hpp 在 `_MSVC_STL_VERSION >= 141` 时不再定义
//     BOOST_IOSTREAMS_HAS_DINKUMWARE_FPOS，本源就不再走 seekpos() 分支。
//   因此本垫片对当前工具链是空操作，仅作为旧工具集（< 141）/旧 Boost 的兜底保留。
//
// 用法：任何 .cpp 在 include <pcl/io/*.h> 之前先 include 本头（保持这一习惯，
//   使代码在旧工具集上同样可编译）：
//     #include "BoostCompat.h"
//     #include <pcl/io/pcd_io.h>
//
// 原理：把 positioning.hpp 的两个守卫宏预置为"已包含"（跳过其 Dinkumware 实现），
//   并提供等价实现（streambuf 只用这几个；_Fpos 恒为 0，streamoff 即完整位置）。

#if !defined(_MSVC_STL_VERSION) || _MSVC_STL_VERSION < 141

#include <istream>   // 完整 fpos / streampos 定义

#define BOOST_IOSTREAMS_DETAIL_CONFIG_FPOS_HPP_INCLUDED
#define BOOST_IOSTREAMS_POSITIONING_HPP_INCLUDED

#include <boost/cstdint.hpp>

namespace boost { namespace iostreams {

typedef boost::intmax_t stream_offset;

// 以下三者与旧 STL 语义等价的平凡转换：_Fpos 恒为 0，streamoff 即完整位置。
inline std::streamoff stream_offset_to_streamoff(stream_offset off) { return off; }
inline std::streampos offset_to_position(stream_offset off) { return off; }

// 修正版：不再调用已删除的 fpos::seekpos()/get_fpos_t()
inline stream_offset position_to_offset(std::streampos pos)
{
    return static_cast<stream_offset>(static_cast<std::streamoff>(pos));
}

// 模板重载：与 Boost 在非 Dinkumware 分支提供的 position_to_offset<PosType> 对齐，
// 避免自定义 pos_type 找不到匹配（1.87 的模板版本会随 positioning.hpp 一起被跳过）。
template <typename PosType>
inline stream_offset position_to_offset(PosType pos)
{
    return static_cast<stream_offset>(std::streamoff(pos));
}

} } // namespace boost::iostreams

#endif // !_MSVC_STL_VERSION || _MSVC_STL_VERSION < 141

#endif // SHAPELY_BOOST_COMPAT_H