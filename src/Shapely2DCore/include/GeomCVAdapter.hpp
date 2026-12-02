// [L1 基座] GeomCVAdapter：cv::Point ↔ Point2d、cv::Mat 轮廓 ↔ Geom。
// 从 ShapelyAlg.h:98-141 迁出；header-only，零新增导出符号。
#ifndef SHAPELY2DCORE_GEOM_CV_ADAPTER_HPP
#define SHAPELY2DCORE_GEOM_CV_ADAPTER_HPP

#include "Geom.h"

#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>

#include <vector>

namespace shapely {

class GeomCVAdapter
{
public:
    // cv::Point / cv::Point2f / cv::Point3f → Point2d（3D 输入丢 Z）。
    template <typename P>
    static Point2d toPoint2d(const P& p)
    {
        return Point2d{ (double)p.x, (double)p.y };
    }

    // cv::Mat 轮廓（N×1 或 1×N，CV_32S/CV_32F）→ Point2d 序列。
    static std::vector<Point2d> toPoints(const cv::Mat& contour)
    {
        std::vector<Point2d> out;
        if (contour.empty())
            return out;
        const int n = contour.total();
        out.reserve((size_t)n);
        if (contour.type() == CV_32SC2 || contour.type() == CV_32SC1) {
            const int channels = contour.channels();
            // 单通道 Mat 的元素是 int；按连续缓冲逐段读取两个 int。
            if (channels == 1) {
                const int* data = contour.ptr<int>(0);
                for (int i = 0; i + 1 < n; i += 2)
                    out.push_back(Point2d{ (double)data[i], (double)data[i + 1] });
            } else {
                const cv::Point* data = contour.ptr<cv::Point>(0);
                for (int i = 0; i < n; ++i)
                    out.push_back(toPoint2d(data[i]));
            }
        } else if (contour.type() == CV_32FC2 || contour.type() == CV_32FC1) {
            if (contour.channels() == 1) {
                const float* data = contour.ptr<float>(0);
                for (int i = 0; i + 1 < n; i += 2)
                    out.push_back(Point2d{ (double)data[i], (double)data[i + 1] });
            } else {
                const cv::Point2f* data = contour.ptr<cv::Point2f>(0);
                for (int i = 0; i < n; ++i)
                    out.push_back(toPoint2d(data[i]));
            }
        }
        return out;
    }

    // cv::Mat 轮廓 → Geom 面（点数不足由 Geom::createPolygon 返回空对象）。
    static Geom fromContour(const cv::Mat& contour)
    {
        return Geom::createPolygon(toPoints(contour));
    }

    // cv::Rect 系列 → 矩形面（四角点自动闭合）。
    template <typename R>
    static Geom createRect(const R& r)
    {
        const double x = (double)r.x, y = (double)r.y;
        const double w = (double)r.width, h = (double)r.height;
        const std::vector<Point2d> corners = {
            { x,     y },
            { x + w, y },
            { x + w, y + h },
            { x,     y + h },
        };
        return Geom::createPolygon(corners);
    }

    // cv::Rect2d 显式重载（坐标本身已是 double，与模板版行为一致）。
    static Geom createRect(const cv::Rect2d& r)
    {
        return createRect<cv::Rect2d>(r);
    }

    // cv::RotatedRect → 椭圆面（center/size/angle 离散化）。
    static Geom createEllipse(const cv::RotatedRect& rr,
                              double max_error = 1e-4, int segments = 0)
    {
        return Geom::createEllipse((double)rr.center.x, (double)rr.center.y,
                                   (double)rr.size.width * 0.5,
                                   (double)rr.size.height * 0.5,
                                   (double)rr.angle, max_error, segments);
    }
};

} // namespace shapely

#endif // SHAPELY2DCORE_GEOM_CV_ADAPTER_HPP
