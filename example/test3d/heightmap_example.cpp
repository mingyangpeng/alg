// test3d/heightmap_example.cpp
// 3D 高度图 / SICK 读取接口逐项自检（退出码 0 = 全部通过）。
// 样本点云与 SICK 扫描数据由本文件写入系统临时目录，退出前统一清理，
// 不依赖仓库外的现成数据文件。
#include "Point3DAlg_api.h"
#include "example_util.h"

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
