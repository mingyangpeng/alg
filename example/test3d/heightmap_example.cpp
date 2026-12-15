// test3d/heightmap_example.cpp
// 3D 高度图 / SICK 读取接口逐项自检（退出码 0 = 全部通过）。
// 样本点云与 SICK 扫描数据由本文件写入系统临时目录，退出前统一清理，
// 不依赖仓库外的现成数据文件。
#include "Point3DAlg_api.h"
#include "Point3DAlg_SickReader.h"   // SaveDepth（16 位 PNG 写出，用于 PNG 读回自检）
#include "example_util.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

namespace {

constexpr double kTol = 1e-3;

bool near(double a, double b)
{
    return std::fabs(a - b) <= kTol;
}

struct Pt {
    double x;
    double y;
    double z;
};

// 调用方自备缓冲的输入点云：库只读这些坐标，不交给 FreeCloud 释放。
Point3DAlg_PointCloud makeCloud(std::vector<float>& storage,
                                const std::vector<Pt>& pts)
{
    storage.clear();
    storage.reserve(pts.size() * 3);
    for (const Pt& p : pts) {
        storage.push_back(static_cast<float>(p.x));
        storage.push_back(static_cast<float>(p.y));
        storage.push_back(static_cast<float>(p.z));
    }
    Point3DAlg_PointCloud cloud = {0};
    cloud.xyz = storage.data();
    cloud.count = static_cast<int>(pts.size());
    return cloud;
}

bool hmCleared(const Point3DAlg_HeightMap& hm)
{
    return hm.width == 0 && hm.height == 0 && hm.x0 == 0.0 && hm.y0 == 0.0 &&
           hm.cell == 0.0 && hm.cells == nullptr && hm.mask == nullptr &&
           hm.valid == 0;
}

void writeText(const std::filesystem::path& path, const char* text)
{
    std::FILE* f = std::fopen(path.string().c_str(), "wb");
    if (f) {
        std::fwrite(text, 1, std::strlen(text), f);
        std::fclose(f);
    }
}

// 合成 SICK .dat（布局与 Point3DAlg_SickSynthTest.cpp 一致）：
// [N × 2560 × uint16 高度图][N × 5 × int32 编码器记录（A, 0x40000000, 0, 0, 0）]
void writeSickDat(const std::filesystem::path& path, int lines,
                  int32_t aMin, int step, int baseRaw)
{
    std::FILE* f = std::fopen(path.string().c_str(), "wb");
    if (!f)
        return;
    for (int i = 0; i < lines; ++i)
        for (int c = 0; c < 2560; ++c) {
            const uint16_t v = static_cast<uint16_t>(baseRaw + i);
            std::fwrite(&v, sizeof(v), 1, f);
        }
    for (int i = 0; i < lines; ++i) {
        const int32_t rec[5] = { aMin + static_cast<int32_t>(i) * step,
                                 0x40000000, 0, 0, 0 };
        std::fwrite(rec, sizeof(int32_t), 5, f);
    }
    std::fclose(f);
}

// ---------------- 合成 16 位灰度 TIFF（8. 深度图文件自检用） ----------------
// 只写 OpenCV 与 LoadDepthImage 都需要的 tag：无压缩、MINISBLACK、单通道、
// BitsPerSample=16、SampleFormat（1=UINT / 2=INT）、可选 270 描述与
// GeoTIFF 33550/33922。像素按样本值的补码小端写入（16 位有符号即两补码）。
void putU16LE(std::vector<unsigned char>& out, uint16_t v)
{
    out.push_back(static_cast<unsigned char>(v & 0xFF));
    out.push_back(static_cast<unsigned char>(v >> 8));
}
void putU32LE(std::vector<unsigned char>& out, uint32_t v)
{
    for (int i = 0; i < 4; ++i)
        out.push_back(static_cast<unsigned char>((v >> (8 * i)) & 0xFF));
}
void putDblLE(std::vector<unsigned char>& out, double v)
{
    unsigned char b[8];
    std::memcpy(b, &v, 8);
    out.insert(out.end(), b, b + 8);
}

bool writeTiff16Gray(const std::filesystem::path& path,
                     int w, int h, const std::vector<int>& samples,
                     int sampleFormat, const char* desc,
                     const double* geoScale, const double* geoTiepoint)
{
    struct Entry {
        uint16_t tag;
        uint16_t type;
        uint32_t count;
        std::vector<unsigned char> data;   // 4 字节以内内联，否则为外部偏移占位
    };
    std::vector<Entry> entries;

    auto addShort = [&](uint16_t tag, uint32_t value) {
        Entry e{ tag, 3, 1, {} };
        putU16LE(e.data, static_cast<uint16_t>(value));
        entries.push_back(e);
    };
    auto addLong = [&](uint16_t tag, uint32_t value) {
        Entry e{ tag, 4, 1, {} };
        putU32LE(e.data, value);
        entries.push_back(e);
    };

    addLong(256, static_cast<uint32_t>(w));             // ImageWidth
    addLong(257, static_cast<uint32_t>(h));             // ImageLength
    addShort(258, 16);                                 // BitsPerSample
    addShort(259, 1);                                  // Compression = none
    addShort(262, 1);                                  // Photometric = MINISBLACK
    addShort(277, 1);                                  // SamplesPerPixel
    addShort(284, 1);                                  // PlanarConfig
    addShort(339, static_cast<uint32_t>(sampleFormat));
    addLong(278, static_cast<uint32_t>(h));             // RowsPerStrip

    if (desc && desc[0]) {
        Entry e{ 270, 2, 0, {} };
        for (const char* p = desc; *p; ++p)
            e.data.push_back(static_cast<unsigned char>(*p));
        e.data.push_back(0);
        e.count = static_cast<uint32_t>(e.data.size());
        entries.push_back(e);
    }
    if (geoScale) {
        Entry e{ 33550, 12, 3, {} };
        for (int i = 0; i < 3; ++i)
            putDblLE(e.data, geoScale[i]);
        entries.push_back(e);
    }
    if (geoTiepoint) {
        Entry e{ 33922, 12, 6, {} };
        for (int i = 0; i < 6; ++i)
            putDblLE(e.data, geoTiepoint[i]);
        entries.push_back(e);
    }
    // StripOffsets/ByteCounts 的偏移依赖后续布局，先占位
    const size_t iStripOff = entries.size();
    addLong(273, 0);
    const size_t iStripLen = entries.size();
    addLong(279, static_cast<uint32_t>(w) * static_cast<uint32_t>(h) * 2);

    std::sort(entries.begin(), entries.end(),
              [](const Entry& a, const Entry& b) { return a.tag < b.tag; });
    // sort 后重新定位 273/279 下标
    size_t idxOff = 0, idxLen = 0;
    for (size_t i = 0; i < entries.size(); ++i) {
        if (entries[i].tag == 273) idxOff = i;
        if (entries[i].tag == 279) idxLen = i;
    }
    (void)iStripOff;
    (void)iStripLen;

    const uint32_t ifdOff = 8;
    const uint32_t ifdBytes = 2 + static_cast<uint32_t>(entries.size()) * 12 + 4;
    uint32_t cursor = ifdOff + ifdBytes;

    // 外部数据区（>4 字节的 tag）
    std::vector<uint32_t> extOff(entries.size(), 0);
    std::vector<unsigned char> ext;
    for (size_t i = 0; i < entries.size(); ++i) {
        if (entries[i].data.size() > 4) {
            extOff[i] = cursor + static_cast<uint32_t>(ext.size());
            ext.insert(ext.end(), entries[i].data.begin(), entries[i].data.end());
        }
    }
    const uint32_t pixelOff = cursor + static_cast<uint32_t>(ext.size());
    entries[idxOff].data.clear();
    putU32LE(entries[idxOff].data, pixelOff);
    entries[idxLen].data.clear();
    putU32LE(entries[idxLen].data,
             static_cast<uint32_t>(w) * static_cast<uint32_t>(h) * 2);

    std::vector<unsigned char> out;
    out.push_back('I');
    out.push_back('I');
    putU16LE(out, 42);
    putU32LE(out, ifdOff);
    putU16LE(out, static_cast<uint16_t>(entries.size()));
    for (size_t i = 0; i < entries.size(); ++i) {
        putU16LE(out, entries[i].tag);
        putU16LE(out, entries[i].type);
        putU32LE(out, entries[i].count);
        if (entries[i].data.size() > 4)
            putU32LE(out, extOff[i]);
        else {
            std::vector<unsigned char> pad = entries[i].data;
            pad.resize(4, 0);
            out.insert(out.end(), pad.begin(), pad.end());
        }
    }
    putU32LE(out, 0);        // 下一个 IFD = 无
    out.insert(out.end(), ext.begin(), ext.end());
    for (int v : samples) {
        if (sampleFormat == 2)
            putU16LE(out, static_cast<uint16_t>(static_cast<int16_t>(v)));
        else
            putU16LE(out, static_cast<uint16_t>(v));
    }

    std::FILE* f = std::fopen(path.string().c_str(), "wb");
    if (!f)
        return false;
    const bool ok = std::fwrite(out.data(), 1, out.size(), f) == out.size();
    std::fclose(f);
    return ok;
}

} // namespace

int main()
{
    std::printf("== 3D 高度图 / SICK 接口自检 ==\n");

    // -----------------------------------------------------------------
    // 1. CloudToHeightMap：规则网格 z = x + 2y，4 种 mode
    // -----------------------------------------------------------------
    {
        std::vector<Pt> pts;
        for (int iy = 0; iy < 3; ++iy)
            for (int ix = 0; ix < 4; ++ix) {
                const double x = ix, y = iy;
                pts.push_back({x, y, x + 2.0 * y});
            }
        std::vector<float> store;
        const Point3DAlg_PointCloud cloud = makeCloud(store, pts);

        // mode 0/1/2：每格仅 1 点，三种取值应完全相同
        for (int mode = 0; mode <= 2; ++mode) {
            Point3DAlg_HeightMap hm = {0};
            const int rc = Point3DAlg_CloudToHeightMap(&cloud, 1.0, mode, &hm);
            ALG_CHECK(rc == 0, "规则网格 CloudToHeightMap 返回 0（mode 0~2）");
            ALG_CHECK(hm.valid == 1 && hm.width == 4 && hm.height == 3,
                      "规则网格高度图 4×3 且 valid=1");
            ALG_CHECK(near(hm.x0, 0.0) && near(hm.y0, 0.0) && near(hm.cell, 1.0),
                      "规则网格 x0/y0/cell 与输入一致");
            ALG_CHECK(hm.cells != nullptr && hm.mask != nullptr,
                      "规则网格 cells/mask 已分配");
            if (rc == 0 && hm.cells && hm.mask) {
                int bad = 0;
                for (int row = 0; row < hm.height; ++row)
                    for (int col = 0; col < hm.width; ++col) {
                        const size_t i = (size_t)row * (size_t)hm.width + (size_t)col;
                        if (!hm.mask[i] || !near(hm.cells[i], col + 2.0 * row))
                            ++bad;
                    }
                ALG_CHECK(bad == 0, "规则网格每格 z 等于 x+2y、mask 全 1");
            }
            Point3DAlg_FreeHeightMap(&hm);
            ALG_CHECK(hmCleared(hm), "FreeHeightMap 清零全部字段（规则网格）");
        }

        // mode 3：点计数密度，每格 1 点 → 全为 1
        {
            Point3DAlg_HeightMap hm = {0};
            const int rc = Point3DAlg_CloudToHeightMap(&cloud, 1.0, 3, &hm);
            ALG_CHECK(rc == 0, "密度图 CloudToHeightMap 返回 0");
            if (rc == 0 && hm.cells && hm.mask) {
                int bad = 0;
                for (int i = 0; i < hm.width * hm.height; ++i)
                    if (!hm.mask[i] || !near(hm.cells[i], 1.0))
                        ++bad;
                ALG_CHECK(bad == 0, "密度图每格计数 = 1");
            }
            Point3DAlg_FreeHeightMap(&hm);
        }
    }

    // -----------------------------------------------------------------
    // 2. CloudToHeightMap：同格多点的 mode 语义（max/min/mean/count）
    // -----------------------------------------------------------------
    {
        const std::vector<Pt> pts = {
            {0.2, 0.3, 10.0}, {1.5, 1.6, 20.0}, {3.0, 0.5, 7.0}
        };
        std::vector<float> store;
        const Point3DAlg_PointCloud cloud = makeCloud(store, pts);
        const double expect[4][2] = { {20.0, 7.0}, {10.0, 7.0},
                                       {15.0, 7.0}, {2.0, 1.0} };
        for (int mode = 0; mode <= 3; ++mode) {
            Point3DAlg_HeightMap hm = {0};
            const int rc = Point3DAlg_CloudToHeightMap(&cloud, 2.0, mode, &hm);
            ALG_CHECK(rc == 0, "同格多点 CloudToHeightMap 返回 0");
            ALG_CHECK(hm.valid == 1 && hm.width == 2 && hm.height == 1,
                      "同格多点高度图 2×1（cell=2）");
            if (rc == 0 && hm.cells && hm.mask && hm.width == 2 && hm.height == 1) {
                ALG_CHECK(near(hm.cells[0], expect[mode][0]) &&
                          near(hm.cells[1], expect[mode][1]),
                          "mode 0/1/2/3 的 max/min/mean/count 取值正确");
            }
            Point3DAlg_FreeHeightMap(&hm);
        }
    }

    // -----------------------------------------------------------------
    // 2b. 浮点步长边界：cell=0.1f、x=0..1（11 列）不应并格
    // -----------------------------------------------------------------
    {
        std::vector<Pt> pts;
        for (int i = 0; i <= 10; ++i)
            pts.push_back({i * 0.1, 0.0, (double)i});
        std::vector<float> store;
        const Point3DAlg_PointCloud cloud = makeCloud(store, pts);
        const float cellF = 0.1f;   // float 步长：0.1f→double 为 0.10000000149
        Point3DAlg_HeightMap hm = {0};
        const int rc = Point3DAlg_CloudToHeightMap(&cloud, cellF, 0, &hm);
        ALG_CHECK(rc == 0 && hm.width == 11 && hm.height == 1,
                  "cell=0.1f 网格宽度 = 11（边界不并格）");
        if (rc == 0 && hm.cells && hm.mask && hm.width == 11) {
            int bad = 0;
            for (int i = 0; i < 11; ++i)
                if (!hm.mask[i] || !near(hm.cells[i], i))
                    ++bad;
            ALG_CHECK(bad == 0, "cell=0.1f 每格独立且 z = 点序号（末格未与 0.9 合并）");
        }
        Point3DAlg_FreeHeightMap(&hm);
    }

    // -----------------------------------------------------------------
    // 3. 棋盘格（稀疏）栅格 + HeightMapToCloud 往返
    // -----------------------------------------------------------------
    {
        std::vector<Pt> pts;
        for (int row = 0; row < 4; ++row)
            for (int col = 0; col < 4; ++col)
                if ((col + row) % 2 == 0)
                    pts.push_back({(double)col, (double)row, col + 2.0 * row});
        std::vector<float> store;
        const Point3DAlg_PointCloud cloud = makeCloud(store, pts);
        Point3DAlg_HeightMap hm = {0};
        int rc = Point3DAlg_CloudToHeightMap(&cloud, 1.0, 0, &hm);
        ALG_CHECK(rc == 0 && hm.width == 4 && hm.height == 4 && hm.valid == 1,
                  "棋盘格栅格化 4×4 成功");
        if (rc == 0 && hm.cells && hm.mask && hm.width == 4) {
            int nMask = 0, badEmpty = 0;
            for (int i = 0; i < hm.width * hm.height; ++i) {
                if (hm.mask[i])
                    ++nMask;
                else if (!std::isnan(hm.cells[i]))
                    ++badEmpty;
            }
            ALG_CHECK(nMask == 8, "棋盘格有效格数 = 8");
            ALG_CHECK(badEmpty == 0, "棋盘格空格 cells 为 NaN");

            Point3DAlg_PointCloud out = {0};
            const int rc2 = Point3DAlg_HeightMapToCloud(&hm, &out);
            ALG_CHECK(rc2 == 0 && out.xyz != nullptr && out.count == 8,
                      "HeightMapToCloud 输出 8 个格心点");
            if (rc2 == 0 && out.xyz && out.count == 8) {
                int bad = 0;
                for (int i = 0; i < out.count; ++i) {
                    const int col = (int)std::lround(out.xyz[i * 3 + 0] - 0.5);
                    const int row = (int)std::lround(out.xyz[i * 3 + 1] - 0.5);
                    if (col < 0 || col >= 4 || row < 0 || row >= 4 ||
                        !near(out.xyz[i * 3 + 0], col + 0.5) ||
                        !near(out.xyz[i * 3 + 1], row + 0.5) ||
                        !near(out.xyz[i * 3 + 2], col + 2.0 * row) ||
                        !hm.mask[(size_t)row * 4 + (size_t)col])
                        ++bad;
                }
                ALG_CHECK(bad == 0, "往返点坐标 = 格心，z = 原高度，顺序按行主序");
            }
            Point3DAlg_FreeCloud(&out);
            ALG_CHECK(out.xyz == nullptr && out.count == 0,
                      "FreeCloud 清零往返点云容器");
        }
        Point3DAlg_FreeHeightMap(&hm);
        ALG_CHECK(hmCleared(hm), "FreeHeightMap 清零字段（棋盘格）");
    }

    // -----------------------------------------------------------------
    // 4. 负原点栅格 + 往返（x0/y0 与格心公式）
    // -----------------------------------------------------------------
    {
        std::vector<Pt> pts;
        for (int y = -1; y <= 1; ++y)
            for (int x = -2; x <= 0; ++x)
                pts.push_back({(double)x, (double)y, x + 2.0 * y});
        std::vector<float> store;
        const Point3DAlg_PointCloud cloud = makeCloud(store, pts);
        Point3DAlg_HeightMap hm = {0};
        int rc = Point3DAlg_CloudToHeightMap(&cloud, 1.0, 2, &hm);
        ALG_CHECK(rc == 0, "负原点栅格化返回 0");
        ALG_CHECK(hm.valid == 1 && hm.width == 3 && hm.height == 3 &&
                  near(hm.x0, -2.0) && near(hm.y0, -1.0),
                  "负原点 x0=-2/y0=-1，尺寸 3×3");
        if (rc == 0 && hm.cells && hm.mask) {
            Point3DAlg_PointCloud out = {0};
            const int rc2 = Point3DAlg_HeightMapToCloud(&hm, &out);
            ALG_CHECK(rc2 == 0 && out.count == 9, "负原点往返点数 = 9");
            if (rc2 == 0 && out.xyz && out.count == 9) {
                int bad = 0;
                for (int i = 0; i < 9; ++i) {
                    const int ix = i % 3, iy = i / 3;
                    if (!near(out.xyz[i * 3 + 0], -2.0 + ix + 0.5) ||
                        !near(out.xyz[i * 3 + 1], -1.0 + iy + 0.5) ||
                        !near(out.xyz[i * 3 + 2], (-2.0 + ix) + 2.0 * (-1.0 + iy)))
                        ++bad;
                }
                ALG_CHECK(bad == 0, "负原点格心坐标与 z 正确");
            }
            Point3DAlg_FreeCloud(&out);
        }
        Point3DAlg_FreeHeightMap(&hm);
    }

    // -----------------------------------------------------------------
    // 5. 非有限点剔除 + 边界/非法参数（CloudToHeightMap）
    // -----------------------------------------------------------------
    {
        const float nanF = std::numeric_limits<float>::quiet_NaN();
        const float infF = std::numeric_limits<float>::infinity();
        const float xyzBad[6] = { nanF, 0.0f, 1.0f, infF, 1.0f, 2.0f };
        Point3DAlg_PointCloud cloud = {0};
        cloud.xyz = const_cast<float*>(xyzBad);
        cloud.count = 2;
        Point3DAlg_HeightMap hm = {0};
        ALG_CHECK(Point3DAlg_CloudToHeightMap(&cloud, 1.0, 0, &hm) == -2,
                  "全部点非有限 → -2");
        ALG_CHECK(hmCleared(hm), "无有效点时出参已清零");

        float dummyCell = 1.0f;
        unsigned char dummyMask = 0;
        const auto dirty = [&]() {
            Point3DAlg_HeightMap h = {7, 9, 1.0, 2.0, 3.0,
                                      &dummyCell, &dummyMask, 1};
            return h;
        };
        Point3DAlg_PointCloud empty = {0};
        Point3DAlg_PointCloud noData = {0};
        noData.count = 3;

        ALG_CHECK(Point3DAlg_CloudToHeightMap(nullptr, 1.0, 0, &hm) == -1,
                  "in=NULL → -1");
        ALG_CHECK(hmCleared(hm), "in=NULL 出参清零");
        hm = dirty();
        ALG_CHECK(Point3DAlg_CloudToHeightMap(&empty, 1.0, 0, &hm) == -1,
                  "空点云（xyz=NULL,count=0）→ -1");
        ALG_CHECK(hmCleared(hm), "空点云出参清零");
        hm = dirty();
        ALG_CHECK(Point3DAlg_CloudToHeightMap(&noData, 1.0, 0, &hm) == -1,
                  "xyz=NULL 但 count>0 → -1");
        ALG_CHECK(hmCleared(hm), "xyz=NULL 出参清零");
        hm = dirty();
        ALG_CHECK(Point3DAlg_CloudToHeightMap(nullptr, 1.0, 0, nullptr) == -1,
                  "out=NULL → -1（不崩）");

        std::vector<float> store;
        const Point3DAlg_PointCloud good = makeCloud(store, {{0, 0, 1}, {1, 1, 2}});
        hm = dirty();
        ALG_CHECK(Point3DAlg_CloudToHeightMap(&good, 0.0, 0, &hm) == -3,
                  "cell=0 → -3");
        ALG_CHECK(hmCleared(hm), "cell=0 出参清零");
        hm = dirty();
        ALG_CHECK(Point3DAlg_CloudToHeightMap(&good, -1.0, 0, &hm) == -3,
                  "cell<0 → -3");
        ALG_CHECK(hmCleared(hm), "cell<0 出参清零");
        hm = dirty();
        ALG_CHECK(Point3DAlg_CloudToHeightMap(&good, 1.0, -1, &hm) == -3,
                  "mode=-1 → -3");
        ALG_CHECK(hmCleared(hm), "mode=-1 出参清零");
        hm = dirty();
        ALG_CHECK(Point3DAlg_CloudToHeightMap(&good, 1.0, 4, &hm) == -3,
                  "mode=4 → -3");
        ALG_CHECK(hmCleared(hm), "mode=4 出参清零");
        hm = dirty();
        const float span[6] = {0.0f, 0.0f, 0.0f, 100000.0f, 100000.0f, 0.0f};
        Point3DAlg_PointCloud huge = {0};
        huge.xyz = const_cast<float*>(span);
        huge.count = 2;
        ALG_CHECK(Point3DAlg_CloudToHeightMap(&huge, 1e-6, 0, &hm) == -2,
                  "超过 2000 万格上限 → -2");
        ALG_CHECK(hmCleared(hm), "超限出参清零");
    }

    // -----------------------------------------------------------------
    // 6. HeightMapToCloud 错误路径 + FreeHeightMap(NULL)
    // -----------------------------------------------------------------
    {
        float dummyOut = 0.0f;
        Point3DAlg_PointCloud out = {&dummyOut, 3};
        ALG_CHECK(Point3DAlg_HeightMapToCloud(nullptr, &out) == -1,
                  "hm=NULL → -1");
        ALG_CHECK(out.xyz == nullptr && out.count == 0, "hm=NULL 出参清零");
        ALG_CHECK(Point3DAlg_HeightMapToCloud(nullptr, nullptr) == -1,
                  "hm/out 均 NULL → -1（不崩）");

        float cells[2] = {1.0f, 2.0f};
        unsigned char mask[2] = {1, 0};
        Point3DAlg_HeightMap hm = {0};
        hm.width = 2; hm.height = 1; hm.cell = 1.0;
        hm.cells = cells; hm.mask = mask; hm.valid = 1;

        out.count = 3; out.xyz = reinterpret_cast<float*>(cells);
        ALG_CHECK(Point3DAlg_HeightMapToCloud(&hm, nullptr) == -1,
                  "out=NULL → -1（不崩）");

        Point3DAlg_HeightMap bad = hm;
        bad.cells = nullptr;
        ALG_CHECK(Point3DAlg_HeightMapToCloud(&bad, &out) == -1,
                  "cells=NULL → -1");
        ALG_CHECK(out.xyz == nullptr && out.count == 0, "cells=NULL 出参清零");
        bad = hm;
        bad.mask = nullptr;
        ALG_CHECK(Point3DAlg_HeightMapToCloud(&bad, &out) == -1,
                  "mask=NULL → -1");
        ALG_CHECK(out.xyz == nullptr && out.count == 0, "mask=NULL 出参清零");
        bad = hm;
        bad.valid = 0;
        ALG_CHECK(Point3DAlg_HeightMapToCloud(&bad, &out) == -2,
                  "valid=0 → -2");
        bad = hm;
        bad.width = 0;
        ALG_CHECK(Point3DAlg_HeightMapToCloud(&bad, &out) == -2,
                  "width=0 → -2");
        bad = hm;
        mask[0] = 0; mask[1] = 0;
        ALG_CHECK(Point3DAlg_HeightMapToCloud(&bad, &out) == -2,
                  "无有效格 → -2");
        mask[0] = 1;

        Point3DAlg_FreeHeightMap(nullptr);
        ALG_CHECK(true, "FreeHeightMap(NULL) 安全返回");
    }

    // -----------------------------------------------------------------
    // 6b. DepthToCloud（1.9.0）：换算口径 + 无效点跳过 + 参数/错误路径
    // -----------------------------------------------------------------
    {
        // 3 行 × 4 列，row 0 在最上；0 与 NaN 视为无效
        const float inf = std::numeric_limits<float>::infinity();
        float depth[12] = {
            10.0f, 0.0f,       12.0f, std::numeric_limits<float>::quiet_NaN(),
            0.0f,  21.0f,      0.0f,  inf,
            31.0f, 32.0f,      0.0f,  0.0f,
        };
        // x_step=0.5、y_step=1.0、x0=100、y0=200、z_scale=2、z_offset=1、ROW_DESC
        Point3DAlg_PointCloud cloud = {nullptr, 0};
        int rc = Point3DAlg_DepthToCloud(depth, 3, 4, 0.5, 1.0, 100.0, 200.0,
                                        2.0, 1.0, POINT3DALG_DEPTH_ROW_DESC, &cloud);
        ALG_CHECK(rc == 0, "DepthToCloud 有效图返回 0");
        ALG_CHECK(cloud.count == 5, "DepthToCloud 跳过 0/NaN/Inf 后点数 = 5");
        if (rc == 0 && cloud.xyz && cloud.count == 5) {
            // 点序 = 行主序：(r0,c0)=10, (r0,c2)=12, (r1,c1)=21, (r2,c0)=31, (r2,c1)=32
            const double ex[5][3] = {
                {100.0 + 0 * 0.5, 200.0 - 0 * 1.0, 10.0 * 2.0 + 1.0},
                {100.0 + 2 * 0.5, 200.0 - 0 * 1.0, 12.0 * 2.0 + 1.0},
                {100.0 + 1 * 0.5, 200.0 - 1 * 1.0, 21.0 * 2.0 + 1.0},
                {100.0 + 0 * 0.5, 200.0 - 2 * 1.0, 31.0 * 2.0 + 1.0},
                {100.0 + 1 * 0.5, 200.0 - 2 * 1.0, 32.0 * 2.0 + 1.0},
            };
            int bad = 0;
            for (int i = 0; i < 5; ++i)
                for (int k = 0; k < 3; ++k)
                    if (!near(cloud.xyz[i * 3 + k], ex[i][k]))
                        ++bad;
            ALG_CHECK(bad == 0, "DepthToCloud 坐标逐点符合 X=x0+c*step / Y=y0-r*step / Z=z*s+o");
        }
        Point3DAlg_FreeCloud(&cloud);
        ALG_CHECK(cloud.xyz == nullptr && cloud.count == 0,
                  "FreeCloud 后 DepthToCloud 出参清零");

        // 不置 ROW_DESC 时 Y 递增；负步距合法（轴向反向）
        rc = Point3DAlg_DepthToCloud(depth, 3, 4, -0.5, 1.0, 100.0, 200.0,
                                     1.0, 0.0, 0, &cloud);
        ALG_CHECK(rc == 0 && cloud.count == 5, "无 ROW_DESC / x_step<0 合法");
        if (rc == 0 && cloud.xyz && cloud.count == 5) {
            ALG_CHECK(near(cloud.xyz[3 + 1], 200.0) && near(cloud.xyz[4 * 3 + 1], 202.0),
                      "无 ROW_DESC 时 Y=200+row*step（row 递增 Y 递增）");
            ALG_CHECK(near(cloud.xyz[3], 100.0 - 2 * 0.5),
                      "x_step<0 时 X 随列号递减");
        }
        Point3DAlg_FreeCloud(&cloud);

        // KEEP_ZERO：depth=0 视为合法深度，只有 NaN/Inf 被跳过 → 10 点
        rc = Point3DAlg_DepthToCloud(depth, 3, 4, 0.5, 1.0, 100.0, 200.0,
                                     1.0, 0.0,
                                     POINT3DALG_DEPTH_KEEP_ZERO, &cloud);
        ALG_CHECK(rc == 0 && cloud.count == 10,
                  "KEEP_ZERO 时 0 深度合法（跳过 NaN/Inf 后 10 点）");
        Point3DAlg_FreeCloud(&cloud);

        // 错误路径：参数
        const float good1[1] = {1.0f};
        ALG_CHECK(Point3DAlg_DepthToCloud(nullptr, 1, 1, 1, 1, 0, 0, 1, 0, 0, &cloud) == -1,
                  "depth=NULL → -1");
        ALG_CHECK(Point3DAlg_DepthToCloud(good1, 1, 1, 1, 1, 0, 0, 1, 0, 0, nullptr) == -1,
                  "out=NULL → -1");
        ALG_CHECK(Point3DAlg_DepthToCloud(good1, 0, 1, 1, 1, 0, 0, 1, 0, 0, &cloud) == -1,
                  "rows=0 → -1");
        ALG_CHECK(Point3DAlg_DepthToCloud(good1, 1, -1, 1, 1, 0, 0, 1, 0, 0, &cloud) == -1,
                  "cols<0 → -1");
        ALG_CHECK(Point3DAlg_DepthToCloud(good1, 1, 1, 0.0, 1, 0, 0, 1, 0, 0, &cloud) == -3,
                  "x_step=0 → -3");
        ALG_CHECK(Point3DAlg_DepthToCloud(good1, 1, 1, 1, 0.0, 0, 0, 1, 0, 0, &cloud) == -3,
                  "y_step=0 → -3");
        ALG_CHECK(Point3DAlg_DepthToCloud(good1, 1, 1, 1, 1, 0, 0, 1, 0, 4, &cloud) == -3,
                  "flags 保留位（4）→ -3");
        ALG_CHECK(Point3DAlg_DepthToCloud(good1, 1, 1, 1, 1,
                                          std::numeric_limits<double>::quiet_NaN(),
                                          0, 1, 0, 0, &cloud) == -3,
                  "x_origin=NaN → -3");
        // 全无效 → -2
        const float zeros[4] = {0, 0, 0, 0};
        ALG_CHECK(Point3DAlg_DepthToCloud(zeros, 2, 2, 1, 1, 0, 0, 1, 0, 0, &cloud) == -2,
                  "全 0 深度图（默认判无效）→ -2（出参清零）");
        ALG_CHECK(cloud.xyz == nullptr && cloud.count == 0, "-2 时出参已清零");
        // 行×列 超上限（不真分配）：1e6 × 1e6
        ALG_CHECK(Point3DAlg_DepthToCloud(good1, 1000000, 1000000, 1, 1, 0, 0, 1, 0, 0,
                                          &cloud) == -3,
                  "rows×cols 超 INT_MAX/3 → -3（不分配）");
        ALG_CHECK(cloud.xyz == nullptr && cloud.count == 0, "超上限时出参已清零");
    }

    // -----------------------------------------------------------------
    // 6c. LoadDepthImage / DepthImageToCloud（1.9.0）：16 位 TIFF 标定与无效值
    //     （依赖 OpenCV 解码；无 OpenCV 构建时 -9 → 打印 SKIP 段）
    // -----------------------------------------------------------------
    {
        const std::filesystem::path tmpDir =
            std::filesystem::temp_directory_path() / "alg_test3d_depthimg";
        std::error_code ec;
        std::filesystem::remove_all(tmpDir, ec);
        std::filesystem::create_directories(tmpDir, ec);

        // 3 行 × 4 列有符号 16 位：-32768 = 无效（LMI 口径），0 是合法深度
        const int w = 4, h = 3;
        // samples 顺序 = row 主序；r1c2 = -32768（无效）
        std::vector<int> s16 = {
            -100, 0, 200, 300,
            400, 500, -32768, 700,
            800, 900, -1000, -32768,
        };
        // LMI 元数据（含首行魔术串，验证"无等号首行"也能识别）
        const char* lmiDesc =
            "LMI_Gocator_Metadata\nUnit=mm\nXResolution_mm=0.005\n"
            "YResolution_mm=0.010\nZResolution_mm=0.000004\n"
            "XOffset_mm=-2.5\nYOffset_mm=-4.5\nZOffset_mm=-0.2\n"
            "EqualIntervals=True\nStorage=Int16Raw\n";
        const std::filesystem::path lmiTif = tmpDir / "lmi16.tif";
        ALG_CHECK(writeTiff16Gray(lmiTif, w, h, s16, 2, lmiDesc, nullptr, nullptr),
                  "合成 16 位有符号 TIFF（LMI 元数据）写入成功");

        Point3DAlg_DepthImage img = {0};
        int rc = Point3DAlg_LoadDepthImage(lmiTif.string().c_str(), 0, &img);
        if (rc == -9) {
            ALG_CHECK(true, "无 OpenCV 构建：LoadDepthImage 返回 -9（SKIP 后续）");
        } else {
            ALG_CHECK(rc == 0, "LoadDepthImage 读合成 TIFF 返回 0");
            ALG_CHECK(img.valid == 1 && img.width == w && img.height == h,
                      "DepthImage 尺寸 4×3 且 valid=1");
            ALG_CHECK(img.has_calib == 1, "LMI 元数据 → has_calib=1");
            ALG_CHECK(near(img.x_step, 0.005) && near(img.y_step, 0.010) &&
                      near(img.x_origin, -2.5) && near(img.y_origin, -4.5) &&
                      near(img.z_scale, 0.000004) && near(img.z_offset, -0.2),
                      "六个标定字段取自 ImageDescription");
            ALG_CHECK(img.src_bits == 16 && img.src_signed == 1,
                      "位深 16 且识别为有符号");
            if (rc == 0 && img.depth) {
                // 有符号值原样保留（负值不被当成无效），仅有 -32768 → NaN
                int bad = 0, nanCount = 0;
                const int expect[12] = { -100, 0, 200, 300, 400, 500, 0, 700,
                                         800, 900, -1000, 0 };
                for (int i = 0; i < w * h; ++i) {
                    const bool wantNaN = (s16[(size_t)i] == -32768);
                    const bool isNaN = !std::isfinite(img.depth[i]);
                    if (wantNaN != isNaN)
                        ++bad;
                    if (wantNaN)
                        ++nanCount;
                    else if (!near(img.depth[i], expect[i]))
                        ++bad;
                }
                ALG_CHECK(bad == 0 && nanCount == 2,
                          "16S 采样原样保留、-32768 归一为 NaN（且 0 保留为合法值）");

                // DepthImageToCloud：无效点跳过，z 用文件标定换算
                Point3DAlg_PointCloud cloud = {0};
                const int rc2 = Point3DAlg_DepthImageToCloud(&img, &cloud);
                ALG_CHECK(rc2 == 0 && cloud.count == 10,
                          "DepthImageToCloud 跳过 2 个无效点后 10 点");
                if (rc2 == 0 && cloud.xyz && cloud.count == 10) {
                    // 首点 = (r0,c0)=(-100)：X=-2.5, Y=-4.5, Z=-100*4e-6-0.2
                    ALG_CHECK(near(cloud.xyz[0], -2.5) && near(cloud.xyz[1], -4.5) &&
                              near(cloud.xyz[2], -100.0 * 0.000004 - 0.2),
                              "首点坐标 = x0/y0 + raw*zRes+zOff（Y 递增，LMI 口径）");
                    // 末点 = (r2,c3) 无效跳过，倒数第二 = (r2,c2)=-1000
                    ALG_CHECK(near(cloud.xyz[9 * 3 + 0], -2.5 + 2 * 0.005) &&
                              near(cloud.xyz[9 * 3 + 1], -4.5 + 2 * 0.010) &&
                              near(cloud.xyz[9 * 3 + 2], -1000.0 * 0.000004 - 0.2),
                              "末点坐标按行列步距推进");
                }
                Point3DAlg_FreeCloud(&cloud);
            }
            Point3DAlg_FreeDepthImage(&img);
            ALG_CHECK(img.valid == 0 && img.depth == nullptr,
                      "FreeDepthImage 后容器清零");
        }

        // GeoTIFF 兜底：无 ImageDescription，仅 ModelPixelScale + ModelTiepoint
        // → y_step 取负（标准 north-up），原点 = tiepoint − scale×tie(i,j)
        const double geoScale[3] = { 0.02, 0.03, 0.001 };        // sx, sy, sz
        const double geoTie[6] = { 1.0, 2.0, 3.0, 10.0, 20.0, 30.0 };  // i,j,k,x,y,z
        const std::vector<int> u16(12, 100);                     // 全 100（合法）
        const std::filesystem::path geo = tmpDir / "geo16.tif";
        ALG_CHECK(writeTiff16Gray(geo, w, h, u16, 1, nullptr, geoScale, geoTie),
                  "合成 GeoTIFF（无 ImageDescription）写入成功");
        rc = Point3DAlg_LoadDepthImage(geo.string().c_str(), 0, &img);
        if (rc != -9) {
            ALG_CHECK(rc == 0 && img.has_calib == 1, "GeoTIFF → has_calib=1");
            ALG_CHECK(near(img.x_step, 0.02) && near(img.y_step, -0.03),
                      "GeoTIFF north-up：x_step=+sx、y_step=−sy");
            ALG_CHECK(near(img.x_origin, 10.0 - 0.02 * 1.0) &&
                      near(img.y_origin, 20.0 + 0.03 * 2.0),
                      "GeoTIFF 原点 = tiepoint −/+ scale×tie");
            ALG_CHECK(near(img.z_scale, 0.001) && near(img.z_offset, 30.0 - 0.001 * 3.0),
                      "GeoTIFF z 换算 = tie(z) − sz×tie(k)");
            Point3DAlg_FreeDepthImage(&img);

            // EqualIntervals=False → has_calib=2，点云化拒绝（-3）
            const char* anisotropic =
                "LMI_Gocator_Metadata\nUnit=mm\nXResolution_mm=0.005\n"
                "YResolution_mm=0.01\nZResolution_mm=0.000004\n"
                "XOffset_mm=0\nYOffset_mm=0\nZOffset_mm=0\n"
                "EqualIntervals=False\n";
            const std::filesystem::path aniso = tmpDir / "aniso16.tif";
            writeTiff16Gray(aniso, w, h, u16, 2, anisotropic, nullptr, nullptr);
            rc = Point3DAlg_LoadDepthImage(aniso.string().c_str(), 0, &img);
            ALG_CHECK(rc == 0 && img.has_calib == 2,
                      "EqualIntervals=False → has_calib=2（Y 非等距）");
            Point3DAlg_PointCloud cloud = {0};
            ALG_CHECK(Point3DAlg_DepthImageToCloud(&img, &cloud) == -3,
                      "has_calib=2 时 DepthImageToCloud 拒绝（-3）");
            Point3DAlg_FreeDepthImage(&img);

            // 单位不是 mm → 不采信标定
            const char* inchDesc =
                "LMI_Gocator_Metadata\nUnit=inch\nXResolution_mm=0.005\n"
                "YResolution_mm=0.01\nZResolution_mm=0.000004\n";
            const std::filesystem::path inch = tmpDir / "inch16.tif";
            writeTiff16Gray(inch, w, h, u16, 2, inchDesc, nullptr, nullptr);
            rc = Point3DAlg_LoadDepthImage(inch.string().c_str(), 0, &img);
            ALG_CHECK(rc == 0 && img.has_calib == 0,
                      "Unit≠mm → has_calib=0（不采信）");
            ALG_CHECK(Point3DAlg_DepthImageToCloud(&img, &cloud) == -3,
                      "has_calib=0 时 DepthImageToCloud 返回 -3");
            Point3DAlg_FreeDepthImage(&img);

            // 16 位无符号：默认 0 判无效；NO_ZERO_INVALID 后 0 合法
            std::vector<int> u16z = { 0, 1, 2, 3, 0, 5, 6, 65535, 0, 9, 10, 11 };
            const std::filesystem::path un = tmpDir / "u16.tif";
            writeTiff16Gray(un, w, h, u16z, 1, nullptr, nullptr, nullptr);
            rc = Point3DAlg_LoadDepthImage(un.string().c_str(), 0, &img);
            int nanDefault = 0;
            if (rc == 0 && img.depth)
                for (int i = 0; i < w * h; ++i)
                    if (!std::isfinite(img.depth[i]))
                        ++nanDefault;
            ALG_CHECK(rc == 0 && nanDefault == 3,
                      "16U 默认：3 个 0 判无效（65535 仍合法）");
            Point3DAlg_FreeDepthImage(&img);

            rc = Point3DAlg_LoadDepthImage(un.string().c_str(),
                                           POINT3DALG_DEPTHIMG_NO_ZERO_INVALID |
                                               POINT3DALG_DEPTHIMG_FFFF_INVALID,
                                           &img);
            int nanFlags = 0;
            if (rc == 0 && img.depth)
                for (int i = 0; i < w * h; ++i)
                    if (!std::isfinite(img.depth[i]))
                        ++nanFlags;
            ALG_CHECK(rc == 0 && nanFlags == 1,
                      "NO_ZERO_INVALID|FFFF_INVALID：仅 65535 判无效");
            Point3DAlg_FreeDepthImage(&img);

            // 错误路径
            ALG_CHECK(Point3DAlg_LoadDepthImage(nullptr, 0, &img) == -1,
                      "LoadDepthImage path=NULL → -1");
            ALG_CHECK(Point3DAlg_LoadDepthImage("", 0, &img) == -1,
                      "LoadDepthImage path 空串 → -1");
            ALG_CHECK(Point3DAlg_LoadDepthImage(lmiTif.string().c_str(), 0, nullptr) == -1,
                      "LoadDepthImage out=NULL → -1");
            ALG_CHECK(Point3DAlg_LoadDepthImage(lmiTif.string().c_str(), 4, &img) == -3,
                      "LoadDepthImage flags 保留位 → -3");
            ALG_CHECK(Point3DAlg_LoadDepthImage((tmpDir / "no_such.tif").string().c_str(),
                                                0, &img) == -2,
                      "LoadDepthImage 文件不存在 → -2");
            ALG_CHECK(img.valid == 0 && img.depth == nullptr, "-2 时容器已清零");
            const std::filesystem::path junk = tmpDir / "junk.dat";
            writeText(junk, "not an image");
            ALG_CHECK(Point3DAlg_LoadDepthImage(junk.string().c_str(), 0, &img) == -2,
                      "LoadDepthImage 非图像文件 → -2");
            ALG_CHECK(Point3DAlg_DepthImageToCloud(nullptr, &cloud) == -1,
                      "DepthImageToCloud img=NULL → -1");
            ALG_CHECK(Point3DAlg_DepthImageToCloud(&img, nullptr) == -1,
                      "DepthImageToCloud out=NULL → -1");
            Point3DAlg_FreeDepthImage(nullptr);
            ALG_CHECK(true, "FreeDepthImage(NULL) 安全返回");

            // 16 位 PNG（SaveDepth 产物）：能读、位深识别正确、无标定
            // 值域 1..65535 是 SaveDepth 的线性映射，0 = 无效 —— 加载后
            // 0 归一为 NaN，raw 保留映射值（业务换算由调用方给）。
            const float pngDepth[12] = { 1.0f, 0.0f, 3.0f, 4.0f,
                                         5.0f, 6.0f, 7.0f, 8.0f,
                                         9.0f, 10.0f, 11.0f, 0.0f };
            const std::filesystem::path png = tmpDir / "save_depth.png";
            ALG_CHECK(Point3DAlg_SaveDepth(png.string().c_str(), pngDepth, h, w,
                                           0.0, 0.0) == 0,
                      "SaveDepth 写出 16 位 PNG");
            rc = Point3DAlg_LoadDepthImage(png.string().c_str(), 0, &img);
            ALG_CHECK(rc == 0 && img.width == w && img.height == h,
                      "LoadDepthImage 读 16 位 PNG 尺寸正确");
            ALG_CHECK(img.src_bits == 16 && img.src_signed == 0,
                      "PNG 位深 16、无符号");
            ALG_CHECK(img.has_calib == 0, "PNG 无标定 → has_calib=0");
            if (rc == 0 && img.depth) {
                int nanCount = 0, finite = 0;
                for (int i = 0; i < w * h; ++i) {
                    if (!std::isfinite(img.depth[i]))
                        ++nanCount;
                    else
                        ++finite;
                }
                ALG_CHECK(nanCount == 2 && finite == 10,
                          "PNG 0 值判无效（2 个 NaN，10 个有效）");
            }
            Point3DAlg_FreeDepthImage(&img);
        }
        std::filesystem::remove_all(tmpDir, ec);
    }

    // -----------------------------------------------------------------
    // 7. ReadSickCloud：参数错误 / 无 .dat / 帧越界 / 配置缺失 / 合成成功读
    // -----------------------------------------------------------------
    {
        const std::filesystem::path tmpDir = std::filesystem::temp_directory_path();
        const std::filesystem::path root = tmpDir / "alg_test3d_heightmap_sick";
        const std::filesystem::path scanDir = root / "scan";
        const std::filesystem::path emptyDir = root / "empty";
        const std::filesystem::path recipe = root / "recipe.json";
        const std::filesystem::path common = root / "common.json";
        std::error_code ec;
        std::filesystem::remove_all(root, ec);
        std::filesystem::create_directories(scanDir, ec);
        std::filesystem::create_directories(emptyDir, ec);

        float* xyz = nullptr;
        int count = 0;
        const std::string folder = scanDir.string();
        const std::string noFolder = (root / "no_such_dir").string();

        ALG_CHECK(Point3DAlg_ReadSickCloud(nullptr, -1, nullptr, nullptr,
                                           &xyz, &count) == -1,
                  "ReadSickCloud folder=NULL → -1");
        ALG_CHECK(Point3DAlg_ReadSickCloud("", -1, nullptr, nullptr,
                                           &xyz, &count) == -1,
                  "ReadSickCloud folder 空串 → -1");
        ALG_CHECK(Point3DAlg_ReadSickCloud(folder.c_str(), -1, nullptr, nullptr,
                                           nullptr, &count) == -1,
                  "ReadSickCloud out_xyz=NULL → -1");
        ALG_CHECK(Point3DAlg_ReadSickCloud(folder.c_str(), -1, nullptr, nullptr,
                                           &xyz, nullptr) == -1,
                  "ReadSickCloud out_count=NULL → -1");
        ALG_CHECK(Point3DAlg_ReadSickCloud(emptyDir.string().c_str(), -1, nullptr,
                                           nullptr, &xyz, &count) == -2,
                  "无 .dat 文件夹 → -2");
        ALG_CHECK(xyz == nullptr && count == 0, "无 .dat 时出参已清零");
        ALG_CHECK(Point3DAlg_ReadSickCloud(noFolder.c_str(), -1, nullptr, nullptr,
                                           &xyz, &count) == -2,
                  "文件夹不存在 → -2");
        ALG_CHECK(xyz == nullptr && count == 0, "文件夹不存在时出参已清零");

        // 仅放一个空 .dat 供预检计数，不触发真实解析
        writeText(scanDir / "scan.dat", "");
        ALG_CHECK(Point3DAlg_ReadSickCloud(folder.c_str(), 1, nullptr, nullptr,
                                           &xyz, &count) == -3,
                  "1 个 .dat 时 frame=1 → -3");
        ALG_CHECK(xyz == nullptr && count == 0, "帧越界时出参已清零");
        ALG_CHECK(Point3DAlg_ReadSickCloud(folder.c_str(), 0,
                                           noFolder.c_str(), noFolder.c_str(),
                                           &xyz, &count) == -4,
                  "配置 json 不存在 → -4");
        ALG_CHECK(xyz == nullptr && count == 0, "配置缺失时出参已清零");

        // 合成完整可读数据：1 相机、8 行、扫描步距 30 脉冲
        writeSickDat(scanDir / "scan.dat", 8, 3000, 30, 1000);
        writeText(recipe,
                  "{\"scanpulses\":0.006,\"scaleXYZ\":[0,0.0035,0.001,0],"
                  "\"LensRatio\":\"5x\"}");
        writeText(common,
                  "{\"mmPulse\":0.0002,\"compensate_All\":[[1000,0],[1000,0]],"
                  "\"compensateValue_All\":[[0,0],[0,0]]}");
        const int rc = Point3DAlg_ReadSickCloud(folder.c_str(), -1,
                                                 recipe.string().c_str(),
                                                 common.string().c_str(),
                                                 &xyz, &count);
        ALG_CHECK(rc == 0, "合成 SICK 数据 ReadSickCloud 返回 0");
        ALG_CHECK(rc == 0 && xyz != nullptr && count > 0,
                  "合成 SICK 点云非空（count > 0）");
        if (rc == 0 && xyz && count > 0) {
            int bad = 0;
            for (int i = 0; i < count * 3; ++i)
                if (!std::isfinite(xyz[i]))
                    ++bad;
            ALG_CHECK(bad == 0, "合成 SICK 点云坐标全部有限");
            ALG_CHECK(count == 8 * 2560,
                      "合成 SICK 点数 = 8 行 × 2560 列");
        }
        Point3DAlg_FreeBuffer(xyz);
        xyz = nullptr;
        ALG_CHECK(true, "FreeBuffer 释放 SICK 点云缓冲");

        std::filesystem::remove_all(root, ec);
    }

    return alg_example::summary("test3d_heightmap");
}
