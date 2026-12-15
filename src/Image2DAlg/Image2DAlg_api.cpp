#include "include/Image2DAlg_api.h"
#include "CommonAlg/include/CommonAlg_api.h"
#include "CommonAlg/include/CommonAlg_Log.h"
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include <stdlib.h>
#include <string.h>

using namespace cv;

static int g_initialized = 0;

namespace {

// §3.4 同构建矩阵握手：ABI 版本逐项比对 + 构建信息串逐字比对。
// 不等即返回 ALGO_ERR_PARAM 并写日志（REL4），调用方拒绝服务。
int CheckDependency(const char* dep, uint32_t actualAbi, const char* actualInfo)
{
    if (actualAbi != (uint32_t)ALGO_ABI_VERSION) {
        CommonAlg_LogWrite(CommonAlg_LogLevel::Error, __FILE__, __LINE__,
                           "Init 握手失败：%s ABI=%u 期望=%u", dep, actualAbi,
                           (uint32_t)ALGO_ABI_VERSION);
        return ALGO_ERR_PARAM;
    }
    const char* expectedInfo = Image2DAlg_GetBuildInfo();
    if (!actualInfo || !expectedInfo || strcmp(actualInfo, expectedInfo) != 0) {
        CommonAlg_LogWrite(CommonAlg_LogLevel::Error, __FILE__, __LINE__,
                           "Init 握手失败：%s 构建信息串不一致", dep);
        return ALGO_ERR_PARAM;
    }
    return ALGO_OK;
}

} // namespace

// 返回库版本号（静态字符串，与版本历史/check_version_sync 五源门禁锁定）
const char* Image2DAlg_GetVersion(void) {
    return "2.8.1";
}

// ABI 握手与同构建矩阵核对（§3.4）：返回常量，静态字符串无需释放。
uint32_t Image2DAlg_GetAbiVersion(void) {
    return ALGO_ABI_VERSION;
}

const char* Image2DAlg_GetBuildInfo(void) {
#ifdef _DEBUG
    return "compiler=MSVC2019+;runtime=/MDd;cpp=17;OpenCV=4.4.0;PCL=1.15.1;GEOS=3.15.0;Boost=1.87;Eigen=3.4.0;ABI=1";
#else
    return "compiler=MSVC2019+;runtime=/MD;cpp=17;OpenCV=4.4.0;PCL=1.15.1;GEOS=3.15.0;Boost=1.87;Eigen=3.4.0;ABI=1";
#endif
}

// 初始化（§3.4）：先与本 DLL 的全部依赖 DLL 握手，不等即拒绝服务。
// 注：ShapelyAlg 在 G4 拆分为 2D/3D Core 后才具备模块级 C ABI，本阶段握手覆盖 CommonAlg。
int Image2DAlg_Init(void) {
    if (g_initialized) return ALGO_OK;
    if (CheckDependency("CommonAlg", CommonAlg_GetAbiVersion(),
                        CommonAlg_GetBuildInfo()) != ALGO_OK)
        return ALGO_ERR_PARAM;
    g_initialized = 1;
    return ALGO_OK;
}

// 反初始化占位：清标志（与 Init 配对，无实际副作用）
void Image2DAlg_Cleanup(void) {
    g_initialized = 0;
}

// 释放图像缓冲（free + data 置 NULL；NULL/空 data 安全）
void Image2DAlg_FreeImage(Image2DAlg_Image* image) {
    if (image && image->data) {
        free(image->data);
        image->data = NULL;
    }
}

// 图像文件读取：固定输出 BGRA 4 通道（宿主契约）；-3 = 源图通道数/位深不支持
//
// 位深：本接口的输出契约是 8 位 BGRA，**16 位/浮点图（深度图、HDR）不支持**——
// imread 用 IMREAD_UNCHANGED 会返回 CV_16U/CV_32F，直接 cvtColor 得 16U×4，
// 而 Image2DAlg_Image.data 是 uint8_t*、按 w*h*4 字节拷贝 → 只拷了 1/2（16 位）
// 或 1/4（32 位）字节，像素错位。故此处显式拒绝非 8 位输入（-3），
// 深度图请走 Point3DAlg_LoadDepthImage（16 位 TIFF/PNG 专用通道）。
int Image2DAlg_ReadImage(const char* img_path, Image2DAlg_Image* out_image) {
    if (!img_path || !out_image) return ALGO_ERR_NULL;
    Mat img = imread(img_path, IMREAD_UNCHANGED);
    if (img.empty()) return ALGO_ERR_EMPTY;
    if (img.depth() != CV_8U) return ALGO_ERR_PARAM;   // 16U/16S/32F：深度图/HDR，本接口不支持
    Mat bgra;
    if (img.channels() == 4) {
        bgra = img;
        if (!bgra.isContinuous()) {
            bgra = bgra.clone();
        }
    } else if (img.channels() == 3) {
        cvtColor(img, bgra, COLOR_BGR2BGRA);
    } else if (img.channels() == 1) {
        cvtColor(img, bgra, COLOR_GRAY2BGRA);
    } else {
        return ALGO_ERR_PARAM;
    }
    if (!bgra.isContinuous()) {
        bgra = bgra.clone();
    }
    out_image->width = bgra.cols;
    out_image->height = bgra.rows;
    out_image->channels = 4;
    size_t sz = (size_t)bgra.cols * (size_t)bgra.rows * 4;
    out_image->data = (unsigned char*)malloc(sz);
    if (!out_image->data) return ALGO_ERR_MEM;
    memcpy(out_image->data, bgra.data, sz);
    return 0;
}
