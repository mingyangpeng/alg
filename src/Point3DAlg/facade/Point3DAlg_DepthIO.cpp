// Point3DAlg_DepthIO.cpp
// 深度图 ↔ 点云（1.9.0 新增，声明与换算式见 Point3DAlg_api.h §9.13a）。
//
// 四个接口分两级：
//   ① 一步到位：LoadDepthImage（16 位 TIFF/PNG、32 位浮点 TIFF + 文件内标定）
//      → DepthImageToCloud → 点云；FreeDepthImage 释放。
//   ② 底层：DepthToCloud（已解码 float 数组 + 显式换算参数）→ 点云。
//
// 依赖划分：
//   * DepthToCloud / DepthImageToCloud / FreeDepthImage —— 纯算术，无 PCL、无 OpenCV，
//     任何构建配置下都导出（与 SICK 族同）；
//   * LoadDepthImage —— 依赖 OpenCV 解码（imdecode）+ 本文件内的 TIFF IFD 元数据
//     解析（OpenCV 不解 ImageDescription，且 16 位有符号会读成 CV_16U——符号位
//     必须由 SampleFormat 标记自行判定）。无 OpenCV 构建（POINT3DALG_NO_OPENCV）
//     时返回 -9，其余三个接口不受影响。
//
// 为什么不用 cv::imread 直接读路径：OpenCV 4.4 的 imread 按 ANSI 打开文件，
// 本机真实数据路径含中文（`.../OUT1_16位有符号TIFF_0.005129_...tif`）会静默
// 返回空 Mat。本文件因此自行把文件读成字节再 imdecode，并按「UTF-8 优先、
// ANSI 回退」两级尝试打开（API 文本参数按 ABI 契约是 UTF-8）。

#include "include/Point3DAlg_api.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#ifndef POINT3DALG_NO_OPENCV
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#endif

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>   // MultiByteToWideChar（UTF-8 路径回退）
#endif

namespace {

const float kNaN = std::numeric_limits<float>::quiet_NaN();

// 无 OpenCV 构建的错误码（既有 -9 口径，SICK 族 SaveDepthView/DrawFovBoxes 同）
const int kNoOpenCv = -9;

bool Finite(double v) { return std::isfinite(v); }

// ---------------------------------------------------------------------
// 文件读取（UTF-8 优先 → ANSI 回退）
//
// API 文本参数按 ABI 契约是 UTF-8；Windows 的 fopen 按 CP_ACP(GBK) 解释路径，
// 含中文的 UTF-8 路径会解成乱码而打不开。故先把入参按 UTF-8 转宽字符用
// _wfopen 试（UTF-8 合法即走这条），失败再退回 ANSI fopen（纯 ASCII/GBK 传参）。
// ---------------------------------------------------------------------
bool ReadFileBytes(const char* path, std::vector<unsigned char>& out)
{
    std::FILE* f = nullptr;
#ifdef _WIN32
    {
        const int n = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, path, -1,
                                          nullptr, 0);
        if (n > 1) {
            std::vector<wchar_t> w((size_t)n);
            if (MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, path, -1,
                                    w.data(), n) == n)
                f = _wfopen(w.data(), L"rb");
        }
    }
#endif
    if (!f)
        f = std::fopen(path, "rb");
    if (!f)
        return false;
    out.clear();
    unsigned char buf[65536];
    size_t got = 0;
    while ((got = std::fread(buf, 1, sizeof(buf), f)) > 0)
        out.insert(out.end(), buf, buf + got);
    std::fclose(f);
    return true;
}

// ---------------------------------------------------------------------
// 极简 TIFF IFD 解析（只取标定/符号所需的 tag）
//
// 只读第 1 个 IFD（深度图恒单页）；压缩/预测器/Strip 布局一律交给 OpenCV。
// 支持 little/big endian，取值类型 SHORT(3)/LONG(4)/DOUBLE(12)/ASCII(2)/BYTE(1)。
// ---------------------------------------------------------------------
struct TiffMeta {
    int    width = 0;
    int    height = 0;
    int    bits = 0;          // 258 BitsPerSample
    int    samples = 1;       // 277 SamplesPerPixel
    int    sampleFormat = 1;  // 339：1=UINT 2=INT 3=IEEEFP
    int    compression = 1;   // 259（仅诊断用）
    std::string desc;         // 270 ImageDescription
    std::vector<double> pixScale;   // 33550 ModelPixelScale (sx,sy,sz)
    std::vector<double> tiepoint;   // 33922 ModelTiepoint (i,j,k,x,y,z)
    bool   valid = false;
};

class TiffReader
{
public:
    explicit TiffReader(const std::vector<unsigned char>& buf) : b_(buf) {}

    bool Parse(TiffMeta& m)
    {
        if (b_.size() < 8)
            return false;
        if (b_[0] == 'I' && b_[1] == 'I')
            le_ = true;
        else if (b_[0] == 'M' && b_[1] == 'M')
            le_ = false;
        else
            return false;
        if (U16(2) != 42)
            return false;
        const uint32_t ifd = U32(4);
        if (ifd + 2 > b_.size())
            return false;
        const uint16_t n = U16(ifd);
        for (uint16_t i = 0; i < n; ++i) {
            const size_t pos = ifd + 2 + (size_t)i * 12;
            if (pos + 12 > b_.size())
                return false;
            const uint16_t tag = U16(pos);
            const uint16_t type = U16(pos + 2);
            const uint32_t count = U32(pos + 4);
            const size_t typeSize = TypeSize(type);
            if (!typeSize || (size_t)count * typeSize > b_.size())
                continue;

            // 值字段：count*typeSize <= 4 为内联，否则是偏移
            const size_t inlineOrOff = pos + 8;
            size_t valuePos = inlineOrOff;
            if ((size_t)count * typeSize > 4) {
                const uint32_t off = U32(inlineOrOff);
                if (off >= b_.size())
                    continue;
                valuePos = off;
            }
            if (valuePos + (size_t)count * typeSize > b_.size())
                continue;

            switch (tag) {
            case 256: m.width = (int)AsU32(valuePos, type); break;
            case 257: m.height = (int)AsU32(valuePos, type); break;
            case 258: m.bits = (int)AsU32(valuePos, type); break;
            case 259: m.compression = (int)AsU32(valuePos, type); break;
            case 277: m.samples = (int)AsU32(valuePos, type); break;
            case 339: m.sampleFormat = (int)AsU32(valuePos, type); break;
            case 270: {   // ASCII：多个 NUL 分隔串，取第一个非空段
                std::string s;
                for (uint32_t k = 0; k < count && valuePos + k < b_.size(); ++k) {
                    const char c = (char)b_[valuePos + k];
                    if (c == '\0')
                        break;
                    s.push_back(c);
                }
                // 个别写出器把整段（含后续键值）放在一个 ASCII 值里且不逐段 NUL：
                // 遇不到 NUL 就一直读到 count 结尾，语义不变。
                m.desc = s;
                break;
            }
            case 33550:
                if (type == 12)
                    for (uint32_t k = 0; k < count; ++k)
                        m.pixScale.push_back(Dbl(valuePos + k * 8));
                break;
            case 33922:
                if (type == 12)
                    for (uint32_t k = 0; k < count; ++k)
                        m.tiepoint.push_back(Dbl(valuePos + k * 8));
                break;
            default: break;
            }
        }
        m.valid = m.width > 0 && m.height > 0 && m.bits > 0;
        return m.valid;
    }

private:
    static size_t TypeSize(uint16_t t)
    {
        switch (t) {
        case 1: case 2: case 6: case 7: return 1;   // BYTE/ASCII/SBYTE/UNDEFINED
        case 3: case 8: return 2;                   // SHORT/SSHORT
        case 4: case 9: case 11: return 4;          // LONG/SLONG/FLOAT
        case 12: case 10: return 8;                 // DOUBLE/SRATIONAL
        default: return 0;
        }
    }

    uint16_t U16(size_t p) const
    {
        return le_ ? (uint16_t)(b_[p] | (b_[p + 1] << 8))
                   : (uint16_t)((b_[p] << 8) | b_[p + 1]);
    }
    uint32_t U32(size_t p) const
    {
        return le_ ? ((uint32_t)b_[p] | ((uint32_t)b_[p + 1] << 8) |
                      ((uint32_t)b_[p + 2] << 16) | ((uint32_t)b_[p + 3] << 24))
                   : (((uint32_t)b_[p] << 24) | ((uint32_t)b_[p + 1] << 16) |
                      ((uint32_t)b_[p + 2] << 8) | (uint32_t)b_[p + 3]);
    }
    uint32_t AsU32(size_t p, uint16_t type) const
    {
        return (type == 3 || type == 8) ? (uint32_t)U16(p) : U32(p);
    }
    double Dbl(size_t p) const
    {
        uint64_t v = 0;
        if (le_) {
            for (int k = 7; k >= 0; --k)
                v = (v << 8) | b_[p + (size_t)k];
        } else {
            for (int k = 0; k < 8; ++k)
                v = (v << 8) | b_[p + (size_t)k];
        }
        double d;
        std::memcpy(&d, &v, sizeof(d));
        return d;
    }

    const std::vector<unsigned char>& b_;
    bool le_ = true;
};

// ---------------------------------------------------------------------
// LMI Gocator/GoPxL ImageDescription 键值解析
//
// 形如（逐行 key=value）：
//   LMI_Gocator_Metadata / Unit=mm / XResolution_mm=... / YResolution_mm=...
//   ZResolution_mm=... / XOffset_mm=... / YOffset_mm=... / ZOffset_mm=...
//   EqualIntervals=True / OriginalYResolution_mm=... / Storage=Int16Raw
// 官方换算式（见 ReadLmiData.h）：X = xOff + xRes·col、Y = yOff + yRes·row、
// Z = zOff + zRes·raw。
// ---------------------------------------------------------------------
struct LmiMeta {
    bool   found = false;
    bool   unitOk = false;
    bool   equalIntervals = true;
    double xRes = 0, yRes = 0, zRes = 0;
    double xOff = 0, yOff = 0, zOff = 0;
};

std::string Trim(const std::string& s)
{
    size_t a = 0, b = s.size();
    while (a < b && (unsigned char)s[a] <= ' ')
        ++a;
    while (b > a && (unsigned char)s[b - 1] <= ' ')
        --b;
    return s.substr(a, b - a);
}

bool ParseLmiDescription(const std::string& desc, LmiMeta& out)
{
    size_t pos = 0;
    while (pos <= desc.size()) {
        size_t nl = desc.find('\n', pos);
        if (nl == std::string::npos)
            nl = desc.size();
        const std::string line = Trim(desc.substr(pos, nl - pos));
        pos = nl + 1;
        if (line.empty())
            continue;
        // 首行是魔术串（无 '='）：`LMI_Gocator_Metadata`
        if (line.compare(0, 19, "LMI_Gocator_Metadat") == 0) {
            out.found = true;
            continue;
        }
        const size_t eq = line.find('=');
        if (eq == std::string::npos)
            continue;
        const std::string key = Trim(line.substr(0, eq));
        const std::string val = Trim(line.substr(eq + 1));
        char* end = nullptr;
        const double num = std::strtod(val.c_str(), &end);
        const bool isNum = end && end != val.c_str();
        if (key == "LMI_Gocator_Metadata") {
            out.found = true;
        } else if (key == "Unit") {
            out.unitOk = (val == "mm");
        } else if (key == "XResolution_mm" && isNum) {
            out.xRes = num;
        } else if (key == "YResolution_mm" && isNum) {
            out.yRes = num;
        } else if (key == "ZResolution_mm" && isNum) {
            out.zRes = num;
        } else if (key == "XOffset_mm" && isNum) {
            out.xOff = num;
        } else if (key == "YOffset_mm" && isNum) {
            out.yOff = num;
        } else if (key == "ZOffset_mm" && isNum) {
            out.zOff = num;
        } else if (key == "EqualIntervals") {
            out.equalIntervals = !(val == "False" || val == "false" || val == "0");
        }
    }
    // 没写 Unit 的写出器按 mm 处理；写了且非 mm 则不采信。
    if (out.found && !out.unitOk)
        out.unitOk = (desc.find("Unit=") == std::string::npos);
    return out.found;
}

} // namespace

// =====================================================================
// LoadDepthImage
// =====================================================================
int Point3DAlg_LoadDepthImage(const char* path, int flags, Point3DAlg_DepthImage* out)
{
    if (!out)
        return ALGO_ERR_NULL;
    out->width = 0;
    out->height = 0;
    out->depth = nullptr;
    out->x_step = 0.0;
    out->y_step = 0.0;
    out->x_origin = 0.0;
    out->y_origin = 0.0;
    out->z_scale = 0.0;
    out->z_offset = 0.0;
    out->has_calib = 0;
    out->src_bits = 0;
    out->src_signed = 0;
    out->valid = 0;

    if (!path || !path[0])
        return ALGO_ERR_NULL;
    if (flags & ~(POINT3DALG_DEPTHIMG_NO_ZERO_INVALID | POINT3DALG_DEPTHIMG_FFFF_INVALID))
        return ALGO_ERR_PARAM;

#ifndef POINT3DALG_NO_OPENCV
    std::vector<unsigned char> bytes;
    if (!ReadFileBytes(path, bytes) || bytes.size() < 8)
        return ALGO_ERR_EMPTY;

    // TIFF：自行解析 IFD（符号位 + 标定），像素解码仍交 OpenCV
    const bool isTiff = (bytes[0] == 'I' && bytes[1] == 'I') ||
                        (bytes[0] == 'M' && bytes[1] == 'M');
    TiffMeta meta;
    if (isTiff && !TiffReader(bytes).Parse(meta))
        return ALGO_ERR_EMPTY;

    cv::Mat raw = cv::imdecode(bytes, cv::IMREAD_UNCHANGED);
    if (raw.empty())
        return ALGO_ERR_EMPTY;
    if (raw.channels() != 1)
        return ALGO_ERR_EMPTY;   // 深度图恒单通道

    const int depthType = raw.depth();
    int bits = 0;
    bool srcSigned = false;
    if (isTiff) {
        bits = meta.bits;
        // 16 位符号位：SampleFormat=2(INT)。OpenCV 4.4 的 TIFF 解码不透传符号，
        // 一律产出 CV_16U——符号必须由 tag 自行判定后强制转换。
        srcSigned = (bits == 16 && meta.sampleFormat == 2);
        if (bits == 32 && meta.sampleFormat != 3 && depthType != CV_32F)
            return ALGO_ERR_EMPTY;
    } else {
        if (depthType == CV_16U || depthType == CV_16S) bits = 16;
        else if (depthType == CV_32F) bits = 32;
        srcSigned = (depthType == CV_16S);
    }
    if (bits != 16 && bits != 32)
        return ALGO_ERR_EMPTY;   // 8 位等位深不是深度图
    if ((bits == 16 && depthType != CV_16U && depthType != CV_16S) ||
        (bits == 32 && depthType != CV_32F))
        return ALGO_ERR_EMPTY;   // 文件位深与解码结果不一致

    const int w = raw.cols;
    const int h = raw.rows;
    if (w <= 0 || h <= 0)
        return ALGO_ERR_PARAM;
    const long long total = (long long)w * (long long)h;
    if (total > (long long)(2147483647 / 3))
        return ALGO_ERR_PARAM;

    float* dst = (float*)malloc((size_t)total * sizeof(float));
    if (!dst)
        return ALGO_ERR_MEM;

    const bool zeroInvalid = (flags & POINT3DALG_DEPTHIMG_NO_ZERO_INVALID) == 0;
    const bool ffffInvalid = (flags & POINT3DALG_DEPTHIMG_FFFF_INVALID) != 0;
    long long validCount = 0;
    for (int r = 0; r < h; ++r) {
        float* o = dst + (size_t)r * (size_t)w;
        if (bits == 32) {
            const float* p = raw.ptr<float>(r);
            for (int c = 0; c < w; ++c) {
                const float v = p[c];
                if (!std::isfinite(v)) {
                    o[c] = kNaN;
                } else {
                    o[c] = v;
                    ++validCount;
                }
            }
        } else if (srcSigned) {
            // 有符号 16 位：-32768 = 无效（LMI k16S_NULL 约定）；
            // OpenCV 可能给 CV_16U（值即二进制补码），也可能给 CV_16S。
            if (depthType == CV_16U) {
                const unsigned short* p = raw.ptr<unsigned short>(r);
                for (int c = 0; c < w; ++c) {
                    const short v = (short)p[c];
                    if (v == (short)-32768) {
                        o[c] = kNaN;
                    } else {
                        o[c] = (float)v;
                        ++validCount;
                    }
                }
            } else {
                const short* p = raw.ptr<short>(r);
                for (int c = 0; c < w; ++c) {
                    if (p[c] == (short)-32768) {
                        o[c] = kNaN;
                    } else {
                        o[c] = (float)p[c];
                        ++validCount;
                    }
                }
            }
        } else {
            const unsigned short* p = raw.ptr<unsigned short>(r);
            for (int c = 0; c < w; ++c) {
                const unsigned short v = p[c];
                if ((zeroInvalid && v == 0) || (ffffInvalid && v == 65535)) {
                    o[c] = kNaN;
                } else {
                    o[c] = (float)v;
                    ++validCount;
                }
            }
        }
    }
    (void)validCount;   // 全无效不是错误：容器照常返回（点云化时才报 -2）

    // ---- 标定：LMI ImageDescription 优先，GeoTIFF 兜底 ----
    double xStep = 0, yStep = 0, xOrg = 0, yOrg = 0, zScale = 0, zOff = 0;
    int hasCalib = 0;
    LmiMeta lmi;
    if (isTiff && ParseLmiDescription(meta.desc, lmi) && lmi.unitOk &&
        lmi.xRes != 0.0 && lmi.yRes != 0.0) {
        xStep = lmi.xRes;
        yStep = lmi.yRes;
        xOrg = lmi.xOff;
        yOrg = lmi.yOff;
        zScale = lmi.zRes;
        zOff = lmi.zOff;
        hasCalib = lmi.equalIntervals ? 1 : 2;
    } else if (isTiff && meta.pixScale.size() >= 3 && meta.tiepoint.size() >= 6) {
        // GeoTIFF 标准（north-up）：X = tx + (i-i0)·sx，Y = ty − (j-j0)·sy
        const double sx = meta.pixScale[0];
        const double sy = meta.pixScale[1];
        const double sz = meta.pixScale[2];
        const double ti = meta.tiepoint[0], tj = meta.tiepoint[1], tk = meta.tiepoint[2];
        const double tx = meta.tiepoint[3], ty = meta.tiepoint[4], tz = meta.tiepoint[5];
        xStep = sx;
        yStep = -sy;
        xOrg = tx - sx * ti;
        yOrg = ty + sy * tj;
        zScale = sz;
        zOff = tz - sz * tk;
        hasCalib = 1;
    }

    out->width = w;
    out->height = h;
    out->depth = dst;
    out->x_step = xStep;
    out->y_step = yStep;
    out->x_origin = xOrg;
    out->y_origin = yOrg;
    out->z_scale = zScale;
    out->z_offset = zOff;
    out->has_calib = hasCalib;
    out->src_bits = bits;
    out->src_signed = srcSigned ? 1 : 0;
    out->valid = 1;
    return ALGO_OK;

#else
    (void)flags;
    return kNoOpenCv;   // 无 OpenCV 构建不支持解码
#endif
}

void Point3DAlg_FreeDepthImage(Point3DAlg_DepthImage* img)
{
    if (!img)
        return;
    free(img->depth);
    img->width = 0;
    img->height = 0;
    img->depth = nullptr;
    img->x_step = 0.0;
    img->y_step = 0.0;
    img->x_origin = 0.0;
    img->y_origin = 0.0;
    img->z_scale = 0.0;
    img->z_offset = 0.0;
    img->has_calib = 0;
    img->src_bits = 0;
    img->src_signed = 0;
    img->valid = 0;
}

// =====================================================================
// DepthToCloud（底层；纯算术）
// =====================================================================
int Point3DAlg_DepthToCloud(const float* depth, int rows, int cols,
                            double x_step, double y_step,
                            double x_origin, double y_origin,
                            double z_scale, double z_offset,
                            int flags,
                            Point3DAlg_PointCloud* out)
{
    if (!out)
        return ALGO_ERR_NULL;
    out->xyz = nullptr;
    out->count = 0;

    if (!depth || rows <= 0 || cols <= 0)
        return ALGO_ERR_NULL;

    // 点数必须装进 int（xyz 为 3N float）——超上限按参数越界处理，
    // 不静默截断（截断会输出半个点云且调用方无从察觉）。
    const long long total = (long long)rows * (long long)cols;
    if (total > (long long)(2147483647 / 3))
        return ALGO_ERR_PARAM;

    if (!Finite(x_step) || x_step == 0.0 ||
        !Finite(y_step) || y_step == 0.0 ||
        !Finite(x_origin) || !Finite(y_origin) ||
        !Finite(z_scale) || !Finite(z_offset))
        return ALGO_ERR_PARAM;
    if (flags & ~(POINT3DALG_DEPTH_ROW_DESC | POINT3DALG_DEPTH_KEEP_ZERO))
        return ALGO_ERR_PARAM;

    const bool rowDesc = (flags & POINT3DALG_DEPTH_ROW_DESC) != 0;
    const bool keepZero = (flags & POINT3DALG_DEPTH_KEEP_ZERO) != 0;

    // 第一遍只数有效点：避免为全部 rows×cols 预分配（稀疏深度图常见）。
    long long n = 0;
    for (long long i = 0; i < total; ++i) {
        const float z = depth[i];
        if (!std::isfinite(z))
            continue;
        if (z == 0.0f && !keepZero)
            continue;
        ++n;
    }
    if (n == 0)
        return ALGO_ERR_EMPTY;

    float* xyz = (float*)malloc((size_t)n * 3 * sizeof(float));
    if (!xyz)
        return ALGO_ERR_MEM;

    const double ySign = rowDesc ? -1.0 : 1.0;
    long long k = 0;
    for (int row = 0; row < rows; ++row) {
        const double y = y_origin + ySign * (double)row * y_step;
        const long long base = (long long)row * (long long)cols;
        for (int col = 0; col < cols; ++col) {
            const float z = depth[base + col];
            if (!std::isfinite(z))
                continue;
            if (z == 0.0f && !keepZero)
                continue;
            xyz[k * 3 + 0] = (float)(x_origin + (double)col * x_step);
            xyz[k * 3 + 1] = (float)y;
            xyz[k * 3 + 2] = (float)((double)z * z_scale + z_offset);
            ++k;
        }
    }

    out->xyz = xyz;
    out->count = (int)n;
    return ALGO_OK;
}

// =====================================================================
// DepthImageToCloud（用容器自带标定）
// =====================================================================
int Point3DAlg_DepthImageToCloud(const Point3DAlg_DepthImage* img,
                                 Point3DAlg_PointCloud* out)
{
    if (!out)
        return ALGO_ERR_NULL;
    out->xyz = nullptr;
    out->count = 0;
    if (!img || !img->depth || img->width <= 0 || img->height <= 0)
        return ALGO_ERR_NULL;
    if (img->has_calib != 1)
        return ALGO_ERR_PARAM;

    // 无效点已在加载阶段归一为 NaN，剩余的 0 都是合法深度 → KEEP_ZERO。
    // y 轴向由 img->y_step 的符号携带（LMI 为正、GeoTIFF north-up 为负），
    // 故不再叠加 ROW_DESC（叠加会二次翻转）。
    return Point3DAlg_DepthToCloud(img->depth, img->height, img->width,
                                    img->x_step, img->y_step,
                                    img->x_origin, img->y_origin,
                                    img->z_scale, img->z_offset,
                                    POINT3DALG_DEPTH_KEEP_ZERO, out);
}