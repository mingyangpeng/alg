// [L2 原子·拟合] ImageFit：fitCircle / fitCircleRobust / fitCircleBatch /
// fitEllipse / fitLine。转发到 ImageProcessor 的既有实现，数值结果逐位不变。
// G5 追加 fitLineRobust / fitEllipseRobust（内部调 MathOptim），本阶段不声明未实现函数。
#ifndef SHAPELY2DCORE_IMAGE_FIT_H
#define SHAPELY2DCORE_IMAGE_FIT_H

#include "ImageProcessor.h"

#include <vector>

namespace shapely {

class ImageFit
{
public:
    ImageFit() = delete;   // 无状态静态门面

    static bool fitCircle(const std::vector<cv::Point2f>& points,
                          cv::Point2f& out_center, double& out_radius, double& out_rms)
    {
        return ImageProcessor::fitCircle(points, out_center, out_radius, out_rms);
    }

    static bool fitCircle(const std::vector<cv::Point>& points,
                          cv::Point2f& out_center, double& out_radius, double& out_rms)
    {
        return ImageProcessor::fitCircle(points, out_center, out_radius, out_rms);
    }

    static bool fitCircleRobust(const std::vector<cv::Point2f>& points, double threshold,
                                cv::Point2f& out_center, double& out_radius, double& out_rms,
                                std::vector<int>& out_inliers,
                                unsigned int seed = 0, int max_iters = 1000)
    {
        return ImageProcessor::fitCircleRobust(points, threshold, out_center, out_radius,
                                               out_rms, out_inliers, seed, max_iters);
    }

    static int fitCircleBatch(const std::vector<std::vector<cv::Point2f>>& contours,
                              double threshold,
                              std::vector<cv::Point2f>& out_centers,
                              std::vector<double>& out_radii, std::vector<double>& out_rmss,
                              std::vector<unsigned char>& out_valid,
                              unsigned int seed = 0, int max_iters = 1000)
    {
        return ImageProcessor::fitCircleBatch(contours, threshold, out_centers, out_radii,
                                              out_rmss, out_valid, seed, max_iters);
    }

    static cv::RotatedRect fitEllipse(const std::vector<cv::Point>& points)
    {
        return ImageProcessor::fitEllipse(points);
    }

    static void fitLine(const std::vector<cv::Point>& points, std::vector<float>& out_line,
                        int dist_type, double param = 0, double reps = 0.01, double aeps = 0.01)
    {
        ImageProcessor::fitLine(points, out_line, dist_type, param, reps, aeps);
    }
};

} // namespace shapely

#endif // SHAPELY2DCORE_IMAGE_FIT_H
