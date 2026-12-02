// [L4 边界] ImageAdapter：AlgoImageBuffer ↔ cv::Mat 紧排零拷贝包装。
// 不复制像素；调用方保证 buffer 生命周期覆盖返回的 cv::Mat。
#ifndef SHAPELY2DCORE_IMAGE_ADAPTER_HPP
#define SHAPELY2DCORE_IMAGE_ADAPTER_HPP

#include "AlgoTypes.h"

#include <opencv2/core/mat.hpp>

namespace shapely {

class ImageAdapter
{
public:
    ImageAdapter() = delete;

    // AlgoImageBuffer → cv::Mat（外部像素零拷贝；channels ∈ {1,3,4}）。
    static cv::Mat wrap(const AlgoImageBuffer& buf)
    {
        if (buf.width <= 0 || buf.height <= 0 || !buf.data ||
            (buf.channels != 1 && buf.channels != 3 && buf.channels != 4))
            return cv::Mat();
        return cv::Mat(buf.height, buf.width, CV_MAKETYPE(CV_8U, buf.channels), buf.data);
    }

    // cv::Mat → AlgoImageBuffer（只读视图；仅接受连续紧排 CV_8UC1/3/4）。
    // buf.data 指向 const Mat 的像素，调用方不得写入。
    static AlgoImageBuffer viewReadOnly(const cv::Mat& img)
    {
        AlgoImageBuffer out = { 0, 0, 0, 0 };
        if (img.empty() || !img.isContinuous())
            return out;
        const int ch = img.channels();
        if ((img.type() & CV_MAT_DEPTH_MASK) != CV_8U ||
            (ch != 1 && ch != 3 && ch != 4))
            return out;
        out.width = img.cols;
        out.height = img.rows;
        out.channels = ch;
        out.data = const_cast<uint8_t*>(img.ptr<uint8_t>(0));
        return out;
    }
};

} // namespace shapely

#endif // SHAPELY2DCORE_IMAGE_ADAPTER_HPP
