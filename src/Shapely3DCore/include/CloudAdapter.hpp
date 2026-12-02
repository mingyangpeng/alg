// [L4 边界] CloudAdapter：AlgoCloudSpan ↔ pcl::PointCloud（显式拷贝并标注成本），
// 以及 StereoPCLAdapter（从 ShapelyAlg.h:155 迁入）。PCL 头只在本头出现。
#ifndef SHAPELY3DCORE_CLOUD_ADAPTER_HPP
#define SHAPELY3DCORE_CLOUD_ADAPTER_HPP

#include "AlgoTypes.h"
#include "StereoCore.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace shapely {

class CloudAdapter
{
public:
    CloudAdapter() = delete;

    // 宿主交错缓冲 → PCL 点云。显式拷贝 O(n)，strideBytes 只接受 12 或 16。
    // 无效输入返回空指针点云（size = 0）。
    template <typename PointT>
    static typename pcl::PointCloud<PointT>::Ptr fromSpan(const AlgoCloudSpan& span)
    {
        typename pcl::PointCloud<PointT>::Ptr out(new pcl::PointCloud<PointT>);
        if (!span.xyz || span.count <= 0 ||
            (span.strideBytes != 12 && span.strideBytes != 16))
            return out;
        out->reserve(static_cast<std::size_t>(span.count));
        const char* base = reinterpret_cast<const char*>(span.xyz);
        for (int i = 0; i < span.count; ++i) {
            const float* p = reinterpret_cast<const float*>(base +
                static_cast<std::size_t>(i) * static_cast<std::size_t>(span.strideBytes));
            PointT pt{};
            pt.x = p[0];
            pt.y = p[1];
            pt.z = p[2];
            out->push_back(pt);
        }
        out->width = static_cast<std::uint32_t>(out->size());
        out->height = 1;
        return out;
    }

    // pcl::PointXYZ → AlgoCloudSpan（仅 16B 布局可零拷贝；返回只读视图）。
    static AlgoCloudSpan toSpan(const pcl::PointCloud<pcl::PointXYZ>& cloud)
    {
        AlgoCloudSpan span = { 0, 0, 0 };
        if (cloud.empty())
            return span;
        span.xyz = reinterpret_cast<const float*>(&cloud.points[0].x);
        span.count = static_cast<int32_t>(cloud.size());
        span.strideBytes = 16;
        return span;
    }
};

// pcl::PointCloud（任意点型）→ StereoCore 点集：只提取 x/y/z。
class StereoPCLAdapter
{
public:
    template <typename PointT>
    static StereoCore createFromCloud(const pcl::PointCloud<PointT>& cloud)
    {
        std::vector<Point3d> pts;
        pts.reserve(cloud.size());
        for (const PointT& p : cloud.points)
            pts.push_back(Point3d{ (double)p.x, (double)p.y, (double)p.z });
        return StereoCore::makeFromPoints(std::move(pts));
    }

    template <typename PointT>
    static StereoCore createFromCloud(const typename pcl::PointCloud<PointT>::Ptr& cloud)
    {
        return cloud ? createFromCloud(*cloud) : StereoCore();
    }
};

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUD_ADAPTER_HPP
