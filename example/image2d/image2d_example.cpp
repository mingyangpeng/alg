// 2D 图像算子接口调用示例 + 自检程序。
// 输入图像全部在内存中构造，不依赖外部图片文件；输出缓冲统一用 Image2DAlg_FreeImage 释放。
#include "Image2DAlg_api.h"
#include "example_util.h"

#include <cstdint>
#include <cstddef>

namespace {

const int kWidth = 32;
const int kHeight = 32;

// 构造 32x32 三通道 BGR 渐变图：行主序紧排，B/G/R 均为 x * 8。
void MakeGradientBgr(Image2DAlg_Image* image, uint8_t* storage)
{
    image->width = kWidth;
    image->height = kHeight;
    image->channels = 3;
    image->data = storage;
    for (int y = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x) {
            const uint8_t value = static_cast<uint8_t>(x * 8);
            uint8_t* pixel = storage + (static_cast<std::size_t>(y) * kWidth + x) * 3;
            pixel[0] = value;
            pixel[1] = value;
            pixel[2] = value;
        }
    }
}

// 构造 32x32 单通道图：黑底 + 中央白色矩形（x、y 均在 [8, 24) 内为 255）。
void MakeRectGray(Image2DAlg_Image* image, uint8_t* storage)
{
    image->width = kWidth;
    image->height = kHeight;
    image->channels = 1;
    image->data = storage;
    for (int y = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x) {
            const bool inside = (x >= 8 && x < 24 && y >= 8 && y < 24);
            storage[static_cast<std::size_t>(y) * kWidth + x] = inside ? 255 : 0;
        }
    }
}

// 检查整幅图的像素只取 0 或 255（二值输出的稳定属性）。
bool IsBinary(const Image2DAlg_Image& image)
{
    const std::size_t count =
        static_cast<std::size_t>(image.width) * image.height * image.channels;
    for (std::size_t i = 0; i < count; ++i) {
        if (image.data[i] != 0 && image.data[i] != 255) return false;
    }
    return true;
}

// 检查二值图中同时存在 0 与 255。
bool HasBothValues(const Image2DAlg_Image& image)
{
    const std::size_t count =
        static_cast<std::size_t>(image.width) * image.height * image.channels;
    bool has_zero = false;
    bool has_255 = false;
    for (std::size_t i = 0; i < count; ++i) {
        if (image.data[i] == 0) has_zero = true;
        if (image.data[i] == 255) has_255 = true;
    }
    return has_zero && has_255;
}

// 检查二值图中至少存在一个 255 像素（白色矩形必然产生边缘）。
bool HasForeground(const Image2DAlg_Image& image)
{
    const std::size_t count =
        static_cast<std::size_t>(image.width) * image.height * image.channels;
    for (std::size_t i = 0; i < count; ++i) {
        if (image.data[i] == 255) return true;
    }
    return false;
}

} // namespace

int main()
{
    ALG_CHECK(Image2DAlg_Init() == 0, "Init：初始化返回 0。");

    const char* version = Image2DAlg_GetVersion();
    ALG_CHECK(version != nullptr && version[0] != '\0', "GetVersion：返回非空版本字符串。");
    const uint32_t abi = Image2DAlg_GetAbiVersion();
    ALG_CHECK(abi > 0, "GetAbiVersion：返回有效 ABI 版本号。");
    const char* build = Image2DAlg_GetBuildInfo();
    ALG_CHECK(build != nullptr && build[0] != '\0', "GetBuildInfo：返回非空构建信息。");

    uint8_t gradient_storage[kWidth * kHeight * 3] = {};
    Image2DAlg_Image gradient = {};
    MakeGradientBgr(&gradient, gradient_storage);

    uint8_t rect_storage[kWidth * kHeight] = {};
    Image2DAlg_Image rect = {};
    MakeRectGray(&rect, rect_storage);

    // 1. ToGray：3 通道 -> 1 通道，尺寸不变。
    Image2DAlg_Image gray = {};
    int rc = Image2DAlg_ToGray(&gradient, &gray);
    ALG_CHECK(rc == 0, "ToGray：返回码为 0。");
    ALG_CHECK(gray.width == kWidth, "ToGray：输出宽度保持 32。");
    ALG_CHECK(gray.height == kHeight, "ToGray：输出高度保持 32。");
    ALG_CHECK(gray.channels == 1, "ToGray：输出通道数为 1。");
    ALG_CHECK(gray.data != nullptr, "ToGray：输出缓冲非空。");

    // 2. Threshold：固定阈值二值化，输出只含 0/255。
    Image2DAlg_Image binary = {};
    rc = Image2DAlg_Threshold(&gray, 0, 128.0, 255.0, 3, 0.0, &binary);
    ALG_CHECK(rc == 0, "Threshold：返回码为 0。");
    ALG_CHECK(binary.width == kWidth, "Threshold：输出宽度保持 32。");
    ALG_CHECK(binary.height == kHeight, "Threshold：输出高度保持 32。");
    ALG_CHECK(binary.channels == 1, "Threshold：输出通道数为 1。");
    ALG_CHECK(binary.data != nullptr, "Threshold：输出缓冲非空。");
    if (binary.data != nullptr && binary.width == kWidth && binary.height == kHeight) {
        ALG_CHECK(IsBinary(binary), "Threshold：输出像素只取 0 或 255。");
        ALG_CHECK(HasBothValues(binary), "Threshold：渐变图产生前景与背景两类像素。");
    }
    Image2DAlg_FreeImage(&binary);
    ALG_CHECK(binary.data == nullptr, "Threshold：FreeImage 后 data 置空。");

    Image2DAlg_FreeImage(&gray);
    ALG_CHECK(gray.data == nullptr, "ToGray：FreeImage 后 data 置空。");

    // 3. Blur：method 0（高斯），输出尺寸与通道数不变。
    Image2DAlg_Image blurred = {};
    rc = Image2DAlg_Blur(&gradient, 0, 3, 0.0, 0.0, &blurred);
    ALG_CHECK(rc == 0, "Blur：返回码为 0。");
    ALG_CHECK(blurred.width == kWidth, "Blur：输出宽度保持 32。");
    ALG_CHECK(blurred.height == kHeight, "Blur：输出高度保持 32。");
    ALG_CHECK(blurred.channels == 3, "Blur：输出通道数与输入一致。");
    ALG_CHECK(blurred.data != nullptr, "Blur：输出缓冲非空。");
    Image2DAlg_FreeImage(&blurred);
    ALG_CHECK(blurred.data == nullptr, "Blur：FreeImage 后 data 置空。");

    // 4. Resize：缩放到 16x16，验证目标尺寸。
    Image2DAlg_Image resized = {};
    rc = Image2DAlg_Resize(&gradient, 16, 16, 1, &resized);
    ALG_CHECK(rc == 0, "Resize：返回码为 0。");
    ALG_CHECK(resized.width == 16, "Resize：输出宽度为 16。");
    ALG_CHECK(resized.height == 16, "Resize：输出高度为 16。");
    ALG_CHECK(resized.channels == 3, "Resize：输出通道数与输入一致。");
    ALG_CHECK(resized.data != nullptr, "Resize：输出缓冲非空。");
    Image2DAlg_FreeImage(&resized);
    ALG_CHECK(resized.data == nullptr, "Resize：FreeImage 后 data 置空。");

    // 5. Canny：黑底白矩形产生边缘，输出 1 通道 0/255。
    Image2DAlg_Image edges = {};
    rc = Image2DAlg_Canny(&rect, 50.0, 150.0, &edges);
    ALG_CHECK(rc == 0, "Canny：返回码为 0。");
    ALG_CHECK(edges.width == kWidth, "Canny：输出宽度保持 32。");
    ALG_CHECK(edges.height == kHeight, "Canny：输出高度保持 32。");
    ALG_CHECK(edges.channels == 1, "Canny：输出通道数为 1。");
    ALG_CHECK(edges.data != nullptr, "Canny：输出缓冲非空。");
    if (edges.data != nullptr && edges.width == kWidth && edges.height == kHeight) {
        ALG_CHECK(IsBinary(edges), "Canny：输出像素只取 0 或 255。");
        ALG_CHECK(HasForeground(edges), "Canny：白色矩形检出边缘像素。");
    }
    Image2DAlg_FreeImage(&edges);
    ALG_CHECK(edges.data == nullptr, "Canny：FreeImage 后 data 置空。");

    Image2DAlg_Cleanup();
    return alg_example::summary("Image2DAlg");
}
