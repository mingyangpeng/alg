// [L4 边界] CloudIO 门面：ioLoadPCD / ioLoadPLY / ioLoadTXT / ioSavePCD /
// ioSavePLY / ioSaveTXT，以及按扩展名分派的 load / save。
#ifndef SHAPELY3DCORE_CLOUD_IO_H
#define SHAPELY3DCORE_CLOUD_IO_H

#include "CloudIO_impl.h"

#include <cctype>
#include <string>

namespace shapely {

template <typename PointT>
using CloudIO = CloudIO_Impl<PointT>;

// 按扩展名分派：.pcd / .ply / .txt / .obj / .stl，其他扩展名返回 nullptr。
// .ply 由 ioLoadPLY 读取（PCL reader 会忽略 face 元素，故带面 PLY 可读为顶点云）；
// .obj / .stl 走 ioLoadMesh（取三角网格顶点）。
template <typename PointT>
typename pcl::PointCloud<PointT>::Ptr loadCloudByExtension(const std::string& filename)
{
    const size_t dot = filename.rfind('.');
    if (dot == std::string::npos)
        return typename pcl::PointCloud<PointT>::Ptr();
    std::string ext = filename.substr(dot);
    for (char& c : ext)
        c = (char)std::tolower((unsigned char)c);
    if (ext == ".pcd") return CloudIO<PointT>::ioLoadPCD(filename);
    if (ext == ".ply") return CloudIO<PointT>::ioLoadPLY(filename);
    if (ext == ".txt") return CloudIO<PointT>::ioLoadTXT(filename, " ");
    if (ext == ".obj" || ext == ".stl") return CloudIO<PointT>::ioLoadMesh(filename);
    return typename pcl::PointCloud<PointT>::Ptr();
}

// 按扩展名分派保存：.pcd / .ply / .txt，其他扩展名返回 false。
template <typename PointT>
bool saveCloudByExtension(const std::string& filename,
                          const typename pcl::PointCloud<PointT>::Ptr& cloud)
{
    const size_t dot = filename.rfind('.');
    if (dot == std::string::npos)
        return false;
    const std::string ext = filename.substr(dot);
    if (ext == ".pcd") return CloudIO<PointT>::ioSavePCD(filename, cloud);
    if (ext == ".ply") return CloudIO<PointT>::ioSavePLY(filename, cloud, true);
    if (ext == ".txt") return CloudIO<PointT>::ioSaveTXT(filename, cloud, " ");
    return false;
}

} // namespace shapely

#endif // SHAPELY3DCORE_CLOUD_IO_H
