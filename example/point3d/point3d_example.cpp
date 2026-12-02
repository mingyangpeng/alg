// 3D 算子接口调用示例 + 自检程序。
// 每个算子打印 [PASS]/[FAIL]，末尾汇总；退出码 0 表示全部通过。
// 样本数据由本文件写入系统临时目录，退出前统一清理，不依赖外部数据文件。
#include "Point3DAlg_api.h"
#include "example_util.h"

#include <cmath>
#include <cstdio>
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

bool coordsMatch(const Point3DAlg_PointCloud& cloud, const std::vector<Pt>& expected)
{
    if (!cloud.xyz || cloud.count != static_cast<int>(expected.size()))
        return false;
    for (int i = 0; i < cloud.count; ++i) {
        if (!near(cloud.xyz[i * 3 + 0], expected[i].x) ||
            !near(cloud.xyz[i * 3 + 1], expected[i].y) ||
            !near(cloud.xyz[i * 3 + 2], expected[i].z)) {
            return false;
        }
    }
    return true;
}

} // namespace

int main()
{
    const std::filesystem::path tmpDir = std::filesystem::temp_directory_path();
    const std::filesystem::path txtPath = tmpDir / "alg_point3d_example_cloud.txt";
    const std::filesystem::path plyPath = tmpDir / "alg_point3d_example_roundtrip.ply";
    const std::filesystem::path missingPath = tmpDir / "alg_point3d_example_missing.txt";

    // ---------------------------------------------------------------------
    // 1. 版本、ABI 与生命周期
    // ---------------------------------------------------------------------
    const char* version = Point3DAlg_GetVersion();
    ALG_CHECK(version != nullptr && version[0] != '\0', "GetVersion 返回非空版本字符串");

    const unsigned int abi = Point3DAlg_GetAbiVersion();
    ALG_CHECK(abi > 0u, "GetAbiVersion 返回正数 ABI 版本");

    const char* buildInfo = Point3DAlg_GetBuildInfo();
    ALG_CHECK(buildInfo != nullptr && buildInfo[0] != '\0', "GetBuildInfo 返回非空构建信息");

    const int initRc = Point3DAlg_Init();
    ALG_CHECK(initRc == 0, "Init 初始化成功");

    // ---------------------------------------------------------------------
    // 2. LoadCloud：写 TXT 再加载，并覆盖两条错误路径
    // ---------------------------------------------------------------------
    std::vector<Pt> txtExpected = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0},
        {0.0, 1.0, 0.0}, {0.0, 0.0, 2.0}
    };
    std::FILE* txtFile = std::fopen(txtPath.string().c_str(), "wb");
    ALG_CHECK(txtFile != nullptr, "LoadCloud 临时 TXT 样本写出成功");
    if (txtFile != nullptr) {
        std::fputs("# point3d example cloud\n", txtFile);
        std::fputs("0 0 0\n1 0 0\n2 0 0\n0 1 0\n0 0 2\n", txtFile);
        std::fclose(txtFile);
    }

    {
        Point3DAlg_PointCloud cloud = {0};
        const int rc = Point3DAlg_LoadCloud(txtPath.string().c_str(), 2, nullptr, &cloud);
        ALG_CHECK(rc == 0, "LoadCloud type=2 加载 TXT 返回 0");
        ALG_CHECK(cloud.xyz != nullptr, "LoadCloud 输出缓冲非空");
        ALG_CHECK(cloud.count == 5, "LoadCloud 点数等于 5");
        if (rc == 0 && cloud.xyz != nullptr && cloud.count == 5) {
            ALG_CHECK(near(cloud.xyz[0], 0.0) && near(cloud.xyz[1], 0.0) &&
                      near(cloud.xyz[2], 0.0), "LoadCloud 首点坐标为 (0,0,0)");
            ALG_CHECK(near(cloud.xyz[12], 0.0) && near(cloud.xyz[13], 0.0) &&
                      near(cloud.xyz[14], 2.0), "LoadCloud 末点坐标为 (0,0,2)");
        }
        Point3DAlg_FreeCloud(&cloud);
        ALG_CHECK(cloud.xyz == nullptr && cloud.count == 0, "FreeCloud 将容器字段清零");
    }

    {
        std::error_code ec;
        std::filesystem::remove(missingPath, ec);
        Point3DAlg_PointCloud bad = {0};
        const int rcMissing = Point3DAlg_LoadCloud(missingPath.string().c_str(), 2,
                                                   nullptr, &bad);
        ALG_CHECK(rcMissing == -2, "LoadCloud 文件不存在返回 -2");
        const int rcType = Point3DAlg_LoadCloud(txtPath.string().c_str(), 99,
                                                nullptr, &bad);
        ALG_CHECK(rcType == -3, "LoadCloud type 越界返回 -3");
        Point3DAlg_FreeCloud(&bad);
    }

    // ---------------------------------------------------------------------
    // 3. SaveCloudEx 与 LoadCloud 的 PLY 往返
    // ---------------------------------------------------------------------
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud src = makeCloud(storage, std::vector<Pt>{
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0},
            {0.0, 1.0, 0.0}, {0.0, 0.0, 2.0}
        });
        const int saveRc = Point3DAlg_SaveCloudEx(plyPath.string().c_str(), 1, &src, 0);
        ALG_CHECK(saveRc == 0, "SaveCloudEx type=1 写出 ASCII PLY 返回 0");

        Point3DAlg_PointCloud roundTrip = {0};
        const int loadRc = Point3DAlg_LoadCloud(plyPath.string().c_str(), 1,
                                                nullptr, &roundTrip);
        ALG_CHECK(loadRc == 0, "LoadCloud type=1 读回 PLY 返回 0");
        ALG_CHECK(roundTrip.count == src.count, "PLY 往返后点数一致");
        ALG_CHECK(coordsMatch(roundTrip, txtExpected), "PLY 往返后坐标逐点一致");
        Point3DAlg_FreeCloud(&roundTrip);
        ALG_CHECK(roundTrip.xyz == nullptr && roundTrip.count == 0,
                  "PLY 往返点云用 FreeCloud 正确释放");
    }

    // ---------------------------------------------------------------------
    // 4. FilterCloud：剔除非有限点与体素降采样
    // ---------------------------------------------------------------------
    {
        std::vector<float> storage = {
            0.0f, 0.0f, 0.0f,
            1.0f, 0.0f, 0.0f,
            std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f,
            0.0f, 0.0f, 2.0f
        };
        Point3DAlg_PointCloud in = {storage.data(), 4};
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_FilterCloud(&in, 4, nullptr, 0, &out);
        ALG_CHECK(rc == 0, "FilterCloud method=4 剔除非有限点返回 0");
        ALG_CHECK(out.count == 3, "FilterCloud 剔除非有限点后点数等于 3");
        ALG_CHECK(coordsMatch(out, {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 2.0}}),
                  "FilterCloud 输出保留三个有限点的原始坐标");
        Point3DAlg_FreeCloud(&out);
        ALG_CHECK(out.xyz == nullptr && out.count == 0,
                  "FilterCloud 输出用 FreeCloud 正确释放");
    }

    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {0.5, 0.5, 0.5}, {2.5, 0.5, 0.5}, {4.5, 0.5, 0.5}, {6.5, 0.5, 0.5},
            {0.5, 2.5, 0.5}, {2.5, 2.5, 0.5}, {4.5, 2.5, 0.5}, {6.5, 2.5, 0.5}
        });
        const double params[] = {1.0};
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_FilterCloud(&in, 0, params, 1, &out);
        ALG_CHECK(rc == 0, "FilterCloud method=0 体素降采样返回 0");
        ALG_CHECK(out.count > 0 && out.count <= in.count,
                  "FilterCloud 体素输出点数不超过输入点数且非空");
        ALG_CHECK(out.count == 8, "FilterCloud 八点各占一体素时输出点数等于 8");
        Point3DAlg_FreeCloud(&out);
        ALG_CHECK(out.xyz == nullptr && out.count == 0,
                  "体素输出用 FreeCloud 正确释放");
    }

    // ---------------------------------------------------------------------
    // 5. TransformCloud：method=1 平移
    // ---------------------------------------------------------------------
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {0.0, 0.0, 0.0}, {1.0, 2.0, 3.0}, {10.0, 20.0, 30.0}
        });
        const double params[] = {1.0, 2.0, 3.0};
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_TransformCloud(&in, 1, params, 3, &out);
        ALG_CHECK(rc == 0, "TransformCloud method=1 平移返回 0");
        ALG_CHECK(out.count == in.count, "TransformCloud 平移后点数不变");
        ALG_CHECK(coordsMatch(out, {{1.0, 2.0, 3.0}, {2.0, 4.0, 6.0}, {11.0, 22.0, 33.0}}),
                  "TransformCloud 三点坐标均按 (1,2,3) 平移");
        Point3DAlg_FreeCloud(&out);
        ALG_CHECK(out.xyz == nullptr && out.count == 0,
                  "变换输出用 FreeCloud 正确释放");
    }

    // ---------------------------------------------------------------------
    // 6. MeasureCloud：method=0 AABB
    // ---------------------------------------------------------------------
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {0.0, 20.0, 0.0}, {0.0, 0.0, 30.0}
        });
        double values[32] = {0};
        int need = 0;
        const int rc = Point3DAlg_MeasureCloud(&in, nullptr, 0, nullptr, 0,
                                               values, 32, &need);
        ALG_CHECK(rc == 0, "MeasureCloud method=0 AABB 返回 0");
        ALG_CHECK(need == 6, "MeasureCloud AABB 所需输出长度为 6");
        ALG_CHECK(near(values[0], 0.0), "MeasureCloud AABB minx 等于 0");
        ALG_CHECK(near(values[1], 0.0), "MeasureCloud AABB miny 等于 0");
        ALG_CHECK(near(values[2], 0.0), "MeasureCloud AABB minz 等于 0");
        ALG_CHECK(near(values[3], 10.0), "MeasureCloud AABB maxx 等于 10");
        ALG_CHECK(near(values[4], 20.0), "MeasureCloud AABB maxy 等于 20");
        ALG_CHECK(near(values[5], 30.0), "MeasureCloud AABB maxz 等于 30");
    }

    // ---------------------------------------------------------------------
    // 7. FitModel：method=0 完美平面拟合
    // ---------------------------------------------------------------------
    std::vector<float> planeStorage;
    std::vector<Pt> planePts;
    for (int ix = -2; ix <= 2; ++ix) {
        for (int iy = -2; iy <= 2; ++iy) {
            planePts.push_back({static_cast<double>(ix), static_cast<double>(iy), 2.0});
        }
    }
    const Point3DAlg_PointCloud planeCloud = makeCloud(planeStorage, planePts);

    double coeffs[4] = {0};
    int* inliers = nullptr;
    int inlierCount = 0;
    {
        int need = 0;
        const int probeRc = Point3DAlg_FitModel(&planeCloud, 0, 0, 0.05,
                                                nullptr, 0, nullptr, &need);
        ALG_CHECK(probeRc == -3 && need == 4,
                  "FitModel 两段式首段返回 -3 并回填系数长度 4");

        const int rc = Point3DAlg_FitModel(&planeCloud, 0, 0, 0.05,
                                           coeffs, need, &inliers, &inlierCount);
        ALG_CHECK(rc == 0, "FitModel method=0 平面拟合返回 0");
        ALG_CHECK(inlierCount == 25, "FitModel 平面内点数等于 25");
        ALG_CHECK(near(coeffs[0], 0.0) && near(coeffs[1], 0.0),
                  "FitModel 平面法向 x,y 分量接近 0");
        ALG_CHECK(near(std::fabs(coeffs[2]), 1.0),
                  "FitModel 平面法向 z 分量绝对值为 1");
        ALG_CHECK(near(coeffs[3] / coeffs[2], -2.0),
                  "FitModel 平面方程 z 截距等于 2");

        double maxResidual = 0.0;
        for (int i = 0; i < planeCloud.count; ++i) {
            const double x = planeCloud.xyz[i * 3 + 0];
            const double y = planeCloud.xyz[i * 3 + 1];
            const double z = planeCloud.xyz[i * 3 + 2];
            const double residual = coeffs[0] * x + coeffs[1] * y +
                                    coeffs[2] * z + coeffs[3];
            if (std::fabs(residual) > maxResidual)
                maxResidual = std::fabs(residual);
        }
        ALG_CHECK(maxResidual < kTol, "FitModel 拟合平面逐点残差小于 1e-3");
        Point3DAlg_FreeBuffer(inliers);
        inliers = nullptr;
    }

    // ---------------------------------------------------------------------
    // 8. PlaneResiduals：给定平面方程的有符号残差
    // ---------------------------------------------------------------------
    {
        const double plane[] = {0.0, 0.0, 1.0, -2.0};
        float* residuals = nullptr;
        int residualCount = 0;
        const int rc = Point3DAlg_PlaneResiduals(&planeCloud, plane, 4,
                                                 &residuals, &residualCount);
        ALG_CHECK(rc == 0, "PlaneResiduals 残差计算返回 0");
        ALG_CHECK(residualCount == planeCloud.count,
                  "PlaneResiduals 残差数量等于输入点数");
        ALG_CHECK(residuals != nullptr, "PlaneResiduals 输出缓冲非空");
        if (rc == 0 && residuals != nullptr && residualCount == planeCloud.count) {
            float maxAbs = 0.0f;
            for (int i = 0; i < residualCount; ++i) {
                if (std::fabs(residuals[i]) > maxAbs)
                    maxAbs = std::fabs(residuals[i]);
            }
            ALG_CHECK(maxAbs < 1e-3f, "PlaneResiduals 平面上各点残差接近 0");
        }
        Point3DAlg_FreeBuffer(residuals);
        residuals = nullptr;
    }

    // ---------------------------------------------------------------------
    // 9. SegmentCloud：主平面分割，演示 FreeClouds 的规范释放
    // ---------------------------------------------------------------------
    {
        const double params[] = {0.05};
        Point3DAlg_PointCloud* segments = nullptr;
        int segmentCount = 0;
        const int rc = Point3DAlg_SegmentCloud(&planeCloud, 0, params, 1,
                                               &segments, &segmentCount);
        ALG_CHECK(rc == 0, "SegmentCloud method=0 主平面分割返回 0");
        ALG_CHECK(segmentCount == 2, "SegmentCloud 主平面分割恒输出 2 段");
        if (rc == 0 && segmentCount == 2 && segments != nullptr) {
            ALG_CHECK(segments[0].count == 25, "SegmentCloud 平面段包含 25 个点");
            ALG_CHECK(segments[1].count == 0, "SegmentCloud 其余段为空段");
        }
        Point3DAlg_FreeClouds(segments, segmentCount);
        segments = nullptr;
    }

    // ---------------------------------------------------------------------
    // 收尾：清理临时文件与库生命周期
    // ---------------------------------------------------------------------
    std::error_code ec;
    std::filesystem::remove(txtPath, ec);
    std::filesystem::remove(plyPath, ec);
    std::filesystem::remove(missingPath, ec);
    Point3DAlg_Cleanup();
    return alg_example::summary("Point3DAlg");
}
