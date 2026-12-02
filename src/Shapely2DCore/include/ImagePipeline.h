// [L3 组合] ImagePipeline：buildGaussianPyramid / buildTilePyramid /
// splitIntoTiles。转发到 ImageProcessor 的既有实现，瓦片浅拷贝语义不变。
#ifndef SHAPELY2DCORE_IMAGE_PIPELINE_H
#define SHAPELY2DCORE_IMAGE_PIPELINE_H

#include "ImageProcessor.h"

#include <vector>

namespace shapely {

class ImagePipeline
{
public:
    ImagePipeline() = delete;

    static void buildGaussianPyramid(const cv::Mat& src,
                                     std::vector<cv::Mat>& out_pyramid, int maxlevel)
    {
        ImageProcessor::buildGaussianPyramid(src, out_pyramid, maxlevel);
    }

    static void buildTilePyramid(const cv::Mat& src, cv::Size tile_size, int max_level,
                                 std::vector<std::vector<Tile>>& out_tiles)
    {
        ImageProcessor::buildTilePyramid(src, tile_size, max_level, out_tiles);
    }

    static void splitIntoTiles(const cv::Mat& src, cv::Size tile_size, int overlap,
                               std::vector<Tile>& out_tiles)
    {
        ImageProcessor::splitIntoTiles(src, tile_size, overlap, out_tiles);
    }
};

} // namespace shapely

#endif // SHAPELY2DCORE_IMAGE_PIPELINE_H
