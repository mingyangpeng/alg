// [L3 组合] ImageMatch：matchTemplate / matchTemplateMasked / findAllMatches /
// findBestMatch / findBestMatchSubPix / findRotatedMatch / matchShapes。
// 转发到 ImageProcessor 的既有实现，得分口径与排序不变。
#ifndef SHAPELY2DCORE_IMAGE_MATCH_H
#define SHAPELY2DCORE_IMAGE_MATCH_H

#include "ImageProcessor.h"

#include <vector>

namespace shapely {

class ImageMatch
{
public:
    ImageMatch() = delete;

    static void matchTemplate(const cv::Mat& image, const cv::Mat& templ,
                              cv::Mat& result, int method)
    {
        ImageProcessor::matchTemplate(image, templ, result, method);
    }

    static void matchTemplateMasked(const cv::Mat& image, const cv::Mat& templ,
                                    const cv::Mat& mask, cv::Mat& result, int method)
    {
        ImageProcessor::matchTemplateMasked(image, templ, mask, result, method);
    }

    static void findAllMatches(const cv::Mat& result, int method, double score_threshold,
                               int max_matches, int nms_radius,
                               std::vector<Match2d>& out_matches)
    {
        ImageProcessor::findAllMatches(result, method, score_threshold, max_matches,
                                       nms_radius, out_matches);
    }

    static void findBestMatch(const cv::Mat& result, int method,
                              cv::Point& out_loc, double& out_score)
    {
        ImageProcessor::findBestMatch(result, method, out_loc, out_score);
    }

    static void findBestMatchSubPix(const cv::Mat& result, int method,
                                    cv::Point2f& out_loc, double& out_score)
    {
        ImageProcessor::findBestMatchSubPix(result, method, out_loc, out_score);
    }

    static RotatedMatch2d findRotatedMatch(const cv::Mat& image, const cv::Mat& templ,
                                           double angle_start, double angle_end,
                                           double angle_step, int method = 5)
    {
        return ImageProcessor::findRotatedMatch(image, templ, angle_start, angle_end,
                                                angle_step, method);
    }

    static double matchShapes(const std::vector<cv::Point>& contour1,
                              const std::vector<cv::Point>& contour2,
                              int method, double parameter = 0.0)
    {
        return ImageProcessor::matchShapes(contour1, contour2, method, parameter);
    }
};

} // namespace shapely

#endif // SHAPELY2DCORE_IMAGE_MATCH_H
