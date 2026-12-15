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
    // 7b. FitModel method=12：一般二次曲面（1.12.0）
    // 单位球面 x²+y²+z²=4 采样（纬度环 × 经度），期望 θ ∝ [1,1,1,0,0,0,0,0,0,−4]
    // ---------------------------------------------------------------------
    std::vector<float> sphereStorage;
    std::vector<Pt> spherePts;
    {
        const double kPi = 3.14159265358979323846;
        const double R = 2.0;
        for (int iLat = 1; iLat <= 5; ++iLat) {
            const double phi = kPi * iLat / 6.0;   // 避开两极（极点重复点秩亏）
            for (int iLon = 0; iLon < 12; ++iLon) {
                const double lam = 2.0 * kPi * iLon / 12.0;
                spherePts.push_back({R * std::sin(phi) * std::cos(lam),
                                     R * std::sin(phi) * std::sin(lam),
                                     R * std::cos(phi)});
            }
        }
    }
    const Point3DAlg_PointCloud sphereCloud = makeCloud(sphereStorage, spherePts);
    {
        double qcoeffs[10] = {0};
        int need = 0;
        int* qInliers = nullptr;
        int qInlierCount = 0;
        const int probeRc = Point3DAlg_FitModel(&sphereCloud, 12, 0, 0.05,
                                               nullptr, 0, nullptr, &need);
        ALG_CHECK(probeRc == -3 && need == 10,
                  "FitModel method=12 两段式首段回填系数长度 10");

        const int rc = Point3DAlg_FitModel(&sphereCloud, 12, 0, 0.05,
                                           qcoeffs, 10, &qInliers, &qInlierCount);
        ALG_CHECK(rc == 0, "FitModel method=12 二次曲面拟合返回 0");
        ALG_CHECK(qInlierCount == sphereCloud.count,
                  "FitModel method=12 全部球面点为内点");
        // θ 与 −θ 同一曲面：逐项按绝对值比对归一化系数
        // 期望 θ ∝ [1,1,1,0,0,0,0,0,0,−4]，‖·‖ = sqrt(19)
        const double expected[10] = {1, 1, 1, 0, 0, 0, 0, 0, 0, -4};
        const double norm = std::sqrt(19.0);
        bool coeffOk = true;
        for (int i = 0; i < 10; ++i) {
            if (std::fabs(std::fabs(qcoeffs[i]) - std::fabs(expected[i]) / norm) > 1e-2)
                coeffOk = false;
        }
        ALG_CHECK(coeffOk, "FitModel method=12 归一化系数与球面期望一致");

        // Sampson 一阶近似距离：球面点上应接近 0
        double maxSampson = 0.0;
        for (int i = 0; i < sphereCloud.count; ++i) {
            const double x = sphereCloud.xyz[i * 3 + 0];
            const double y = sphereCloud.xyz[i * 3 + 1];
            const double z = sphereCloud.xyz[i * 3 + 2];
            const double a = qcoeffs[0], b = qcoeffs[1], c = qcoeffs[2];
            const double f = qcoeffs[3], g = qcoeffs[4], h = qcoeffs[5];
            const double p = qcoeffs[6], q = qcoeffs[7], r = qcoeffs[8];
            const double d = qcoeffs[9];
            const double F = a * x * x + b * y * y + c * z * z +
                              2.0 * f * y * z + 2.0 * g * z * x + 2.0 * h * x * y +
                              2.0 * p * x + 2.0 * q * y + 2.0 * r * z + d;
            const double gx = 2.0 * (a * x + h * y + g * z + p);
            const double gy = 2.0 * (h * x + b * y + f * z + q);
            const double gz = 2.0 * (g * x + f * y + c * z + r);
            const double gn = std::sqrt(gx * gx + gy * gy + gz * gz);
            const double s = (gn > 1e-12) ? std::fabs(F) / gn : 1e9;
            if (s > maxSampson)
                maxSampson = s;
        }
        ALG_CHECK(maxSampson < kTol, "FitModel method=12 球面点 Sampson 距离小于 1e-3");
        Point3DAlg_FreeBuffer(qInliers);

        // 错误路径：method 越界（13）→ -3
        double dummy[10] = {0};
        int cnt = 0;
        ALG_CHECK(Point3DAlg_FitModel(&planeCloud, 13, 0, 0.05, dummy, 10, nullptr, &cnt) == -3,
                  "FitModel method=13 越界返回 -3");
    }

    // ---------------------------------------------------------------------
    // 7c. MeasureCloud method=8/9：平行度 / 垂直度（1.12.0）
    // planeCloud 是 z=2 平面；基准面给 x=0（法向 X）→ 平行度偏差 90°；
    // 基准面给 z=0（法向 Z）→ 平行度偏差 0°、垂直度偏差 90°
    // ---------------------------------------------------------------------
    {
        double vals[8] = {0};
        int vcount = 0;
        double p8[] = {0.0, 0.0, 1.0, 0.0, 0.05};   // 基准 z=0 平面
        ALG_CHECK(Point3DAlg_MeasureCloud(&planeCloud, nullptr, 8, p8, 5,
                                          vals, 8, &vcount) == 0 &&
                      vcount == 3,
                  "MeasureCloud method=8 平行度返回 3 值");
        ALG_CHECK(near(vals[0], 0.0), "MeasureCloud method=8 与 z=0 平行角度偏差为 0");
        ALG_CHECK(vals[1] < kTol, "MeasureCloud method=8 残差峰峰值接近 0");

        double p9[] = {1.0, 0.0, 0.0, 0.0, 0.05};   // 基准 x=0 平面
        ALG_CHECK(Point3DAlg_MeasureCloud(&planeCloud, nullptr, 9, p9, 5,
                                          vals, 8, &vcount) == 0 &&
                      vcount == 3,
                  "MeasureCloud method=9 垂直度返回 3 值");
        ALG_CHECK(near(vals[0], 0.0), "MeasureCloud method=9 对 x=0 垂直度偏差为 0");

        double p8x[] = {1.0, 0.0, 0.0, 0.0, 0.05};   // 基准 x=0，待评面 z=2 → 平行度 90°
        ALG_CHECK(Point3DAlg_MeasureCloud(&planeCloud, nullptr, 8, p8x, 5,
                                          vals, 8, &vcount) == 0,
                  "MeasureCloud method=8 对 x=0 基准返回 0");
        ALG_CHECK(near(vals[0], 90.0), "MeasureCloud method=8 对垂直基准角度偏差为 90°");

        // 错误路径
        ALG_CHECK(Point3DAlg_MeasureCloud(&planeCloud, nullptr, 8, p8, 4,
                                          vals, 8, &vcount) == -3,
                  "MeasureCloud method=8 param_count=4 返回 -3");
        ALG_CHECK(Point3DAlg_MeasureCloud(&planeCloud, nullptr, 8, nullptr, 5,
                                          vals, 8, &vcount) == -3,
                  "MeasureCloud method=8 params=NULL 返回 -3");
        double p8bad[] = {0.0, 0.0, 0.0, 0.0, 0.05};   // 法向零向量
        ALG_CHECK(Point3DAlg_MeasureCloud(&planeCloud, nullptr, 8, p8bad, 5,
                                          vals, 8, &vcount) == -3,
                  "MeasureCloud method=8 法向零向量返回 -3");
        ALG_CHECK(Point3DAlg_MeasureCloud(&planeCloud, nullptr, 10, nullptr, 0,
                                          vals, 8, &vcount) == -3,
                  "MeasureCloud method=10 越界返回 -3");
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
        const int rc = Point3DAlg_SegmentCloud(&planeCloud, 0, nullptr, params, 1,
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
    // 10. FilterCloud 1.10.0 批次：method 14~20
    // ---------------------------------------------------------------------

    // 10a. method 14 localMaximum：XY 投影半径圆柱内 z 最大的点被剔除
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {0.0, 0.0, 1.0},   // 半径 0.5 内 z 最大 → 被剔除
            {0.1, 0.1, 0.5},   // 同圆柱内较低点 → 保留
            {5.0, 5.0, 2.0}    // 与 1.0 点 XY 距离 ~7 > 0.5（孤立）→ 保留
        });
        const double params[] = {0.5};
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_FilterCloud(&in, 14, params, 1, &out);
        ALG_CHECK(rc == 0 && out.count == 2,
                  "FilterCloud method=14 剔除圆柱内最高点后剩 2 点");
        if (rc == 0 && out.count == 2) {
            bool hasHigh = false;
            bool hasLow = false;
            for (int i = 0; i < out.count; ++i) {
                const float z = out.xyz[(size_t)i * 3 + 2];
                if (near(z, 1.0)) hasHigh = true;
                if (near(z, 0.5)) hasLow = true;
            }
            ALG_CHECK(!hasHigh, "FilterCloud method=14 圆柱内 z 最大点被剔除");
            ALG_CHECK(hasLow, "FilterCloud method=14 圆柱内较低点保留");
        }
        Point3DAlg_FreeCloud(&out);

        const double badRadius[] = {0.0};
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 14, badRadius, 1, &out) == -3,
                  "FilterCloud method=14 半径 0 返回 -3");
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 14, nullptr, 0, &out) == -3,
                  "FilterCloud method=14 缺参数返回 -3");
    }

    // 10b. method 15 frustumCulling：X 前向视锥内点保留、外点剔除；反选与 FOV 越界
    {
        std::vector<float> storage;
        // 位姿 = 单位阵：相机在原点、视线沿 +X（PCL X 前/Y 上/Z 右）
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {5.0, 0.0, 0.0},    // 正前方 → 视锥内
            {-5.0, 0.0, 0.0},   // 相机背后 → 视锥外
            {5.0, 0.0, 100.0},  // 远超 vfov → 视锥外
            {50.0, 0.0, 0.0}    // 超出 far=10 → 视锥外
        });
        const double params[20] = {
            1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1,   // 单位位姿
            60.0, 45.0, 0.0, 10.0                  // hfov/vfov/near/far
        };
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_FilterCloud(&in, 15, params, 20, &out);
        ALG_CHECK(rc == 0 && out.count == 1, "FilterCloud method=15 视锥内仅保留正前方点");
        if (rc == 0 && out.count == 1) {
            ALG_CHECK(near(out.xyz[0], 5.0) && near(out.xyz[2], 0.0),
                      "FilterCloud method=15 保留点为 (5,0,0)");
        }
        Point3DAlg_FreeCloud(&out);

        const double paramsKeepOut[21] = {
            1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1,
            60.0, 45.0, 0.0, 10.0, 0.0              // keep_inside=0 反选
        };
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 15, paramsKeepOut, 21, &out) == 0 &&
                  out.count == 3,
                  "FilterCloud method=15 反选保留视锥外 3 点");
        Point3DAlg_FreeCloud(&out);

        const double badFov[20] = {
            1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1,
            190.0, 45.0, 0.0, 10.0                  // hfov >= 180 → -3
        };
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 15, badFov, 20, &out) == -3,
                  "FilterCloud method=15 hfov>=180 返回 -3（PCL setter 抛异常先拦）");
        const double badFar[20] = {
            1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1,
            60.0, 45.0, 10.0, 5.0                   // far <= near → -3
        };
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 15, badFar, 20, &out) == -3,
                  "FilterCloud method=15 far<=near 返回 -3");
    }

    // 10c. method 16 cropHull：单位立方体内/外点 + 反选
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {0.5, 0.5, 0.5},    // 盒内
            {1.5, 0.5, 0.5},    // 盒外
            {0.5, 0.5, 1.5}     // 盒外
        });
        // 立方体 8 顶点 + 12 三角面（每面 2 个）
        const double params[] = {
            8.0, 12.0,
            0,0,0, 1,0,0, 1,1,0, 0,1,0, 0,0,1, 1,0,1, 1,1,1, 0,1,1,
            0,2,1, 0,1,3,  4,5,6, 4,6,7,  0,1,5, 0,5,4,  1,2,6, 1,6,5,
            2,3,7, 2,7,6,  3,0,4, 3,4,7
        };
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_FilterCloud(&in, 16, params, 2 + 24 + 36, &out);
        ALG_CHECK(rc == 0 && out.count == 1, "FilterCloud method=16 多面体裁剪保留盒内 1 点");
        if (rc == 0 && out.count == 1) {
            ALG_CHECK(near(out.xyz[0], 0.5) && near(out.xyz[1], 0.5) && near(out.xyz[2], 0.5),
                      "FilterCloud method=16 保留点为 (0.5,0.5,0.5)");
        }
        Point3DAlg_FreeCloud(&out);

        // 反选：保留盒外 2 点（params 尾部追加 keep_inside=0）
        std::vector<double> paramsOut(params, params + 2 + 24 + 36);
        paramsOut.push_back(0.0);
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 16, paramsOut.data(),
                                         (int)paramsOut.size(), &out) == 0 &&
                  out.count == 2,
                  "FilterCloud method=16 反选保留盒外 2 点");
        Point3DAlg_FreeCloud(&out);

        std::vector<double> badFace(params, params + 2 + 24 + 36);
        badFace[2 + 24] = 8.0;   // 面索引越界
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 16, badFace.data(),
                                         (int)badFace.size(), &out) == -3,
                  "FilterCloud method=16 面索引越界返回 -3");
    }

    // 10d. method 17 modelOutlierRemoval：z=0 平面模型，阈值内保留
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {0.0, 0.0, 0.0}, {1.0, 1.0, 0.0},   // 平面上（距离 0）
            {2.0, 0.0, 0.4},                     // 距平面 0.4 < 0.5 → 保留
            {3.0, 0.0, 2.0}                      // 距平面 2.0 > 0.5 → 剔除
        });
        // SACMODEL_PLANE(0)：a,b,c,d = 0,0,1,0；threshold=0.5
        const double params[] = {0.0, 4.0, 0.0, 0.0, 1.0, 0.0, 0.5};
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_FilterCloud(&in, 17, params, 7, &out);
        ALG_CHECK(rc == 0 && out.count == 3, "FilterCloud method=17 平面模型阈值内保留 3 点");
        if (rc == 0 && out.count == 3) {
            bool hasFar = false;
            for (int i = 0; i < out.count; ++i)
                if (near(out.xyz[(size_t)i * 3 + 2], 2.0)) hasFar = true;
            ALG_CHECK(!hasFar, "FilterCloud method=17 阈值外点被剔除");
        }
        Point3DAlg_FreeCloud(&out);

        const double badModel[] = {19.0, 4.0, 0.0, 0.0, 1.0, 0.0, 0.5};
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 17, badModel, 7, &out) == -3,
                  "FilterCloud method=17 模型枚举越界返回 -3");
        const double badLen[] = {0.0, 3.0, 0.0, 0.0, 1.0, 0.5};
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 17, badLen, 6, &out) == -3,
                  "FilterCloud method=17 参数数量与系数不符返回 -3");
    }

    // 10e. method 18 fastBilateral：平面点云平滑后坐标不变（保边平滑不动平面）
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {2.0, 0.0, 1.0},
            {0.0, 1.0, 1.0}, {1.0, 1.0, 1.0}, {2.0, 1.0, 1.0}
        });
        const double params[] = {1.0, 0.5};
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_FilterCloud(&in, 18, params, 2, &out);
        ALG_CHECK(rc == 0 && out.count == 6, "FilterCloud method=18 双边平滑返回 0 且点数不变");
        if (rc == 0 && out.count == 6) {
            bool samePlane = true;
            for (int i = 0; i < out.count; ++i)
                if (!near(out.xyz[(size_t)i * 3 + 0], in.xyz[(size_t)i * 3 + 0]) ||
                    !near(out.xyz[(size_t)i * 3 + 1], in.xyz[(size_t)i * 3 + 1]) ||
                    !near(out.xyz[(size_t)i * 3 + 2], 1.0)) {
                    samePlane = false;
                }
            ALG_CHECK(samePlane, "FilterCloud method=18 常值平面平滑后坐标逐点不变");
        }
        Point3DAlg_FreeCloud(&out);

        const double badSigma[] = {1.0, 0.0};
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 18, badSigma, 2, &out) == -3,
                  "FilterCloud method=18 sigma_r=0 返回 -3");
    }

    // 10f. method 19 shadowPoints：PCL 口径 = 保留 |法线·点| >= threshold
    // （世界系点积）。z=5 平面（法线 ±Z，|n·p|≈5）全保留；z=0 平面
    // （|n·p|≈0 < 阈值）被剔——这是 ShadowPoints 的视向遮挡判定语义
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {-1.0, -1.0, 5.0}, {0.0, -1.0, 5.0}, {1.0, -1.0, 5.0},
            {-1.0, 0.0, 5.0}, {0.0, 0.0, 5.0}, {1.0, 0.0, 5.0},
            {-1.0, 1.0, 5.0}, {0.0, 1.0, 5.0}, {1.0, 1.0, 5.0}
        });
        const double params[] = {0.5, 3};
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_FilterCloud(&in, 19, params, 2, &out);
        ALG_CHECK(rc == 0 && out.count == 9,
                  "FilterCloud method=19 z=5 平面各点 |n·p|>=阈值 全保留");
        Point3DAlg_FreeCloud(&out);

        const double badK[] = {0.5, 2};
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 19, badK, 2, &out) == -3,
                  "FilterCloud method=19 k<3 返回 -3");
        const double badThr[] = {0.0, 3};
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 19, badThr, 2, &out) == -3,
                  "FilterCloud method=19 阈值 0 返回 -3");
    }

    // 10g. method 20 voxelOcclusion：传感器在原点，只留各视线第一层表面点
    {
        std::vector<float> storage;
        // x=3 与 x=7 各一块 3x3 板（leaf=1）：x=7 板在 x=3 板的视线后方 → 被剔
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {3.0, -1.0, -1.0}, {3.0, 0.0, -1.0}, {3.0, 1.0, -1.0},
            {3.0, -1.0, 0.0}, {3.0, 0.0, 0.0}, {3.0, 1.0, 0.0},
            {3.0, -1.0, 1.0}, {3.0, 0.0, 1.0}, {3.0, 1.0, 1.0},
            {7.0, -1.0, -1.0}, {7.0, 0.0, -1.0}, {7.0, 1.0, -1.0},
            {7.0, -1.0, 0.0}, {7.0, 0.0, 0.0}, {7.0, 1.0, 0.0},
            {7.0, -1.0, 1.0}, {7.0, 0.0, 1.0}, {7.0, 1.0, 1.0}
        });
        const double params[] = {1.0};
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_FilterCloud(&in, 20, params, 1, &out);
        ALG_CHECK(rc == 0 && out.count == 9,
                  "FilterCloud method=20 仅保留第一层板 9 点");
        if (rc == 0) {
            bool hasBack = false;
            for (int i = 0; i < out.count; ++i)
                if (out.xyz[(size_t)i * 3] > 5.0) hasBack = true;
            ALG_CHECK(!hasBack, "FilterCloud method=20 被前景遮挡的第二层板被剔除");
        }
        Point3DAlg_FreeCloud(&out);

        const double badLeaf[] = {0.0};
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 20, badLeaf, 1, &out) == -3,
                  "FilterCloud method=20 leaf=0 返回 -3");
    }

    // ---------------------------------------------------------------------
    // 11. ExtractCloud method=5：多边形棱柱提取（底面 z=0 + 高度带）
    // ---------------------------------------------------------------------
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {0.5, 0.5, 1.0},    // XY 在多边形内、高度带内 → 提取
            {0.5, 0.5, 3.0},    // XY 在内、高于 z_max → 剔除
            {5.0, 5.0, 1.0}     // XY 在外 → 剔除
        });
        // 方形底面 (0..2)x(0..2) + 高度带 [0,2]
        const double params[] = {0.0, 0.0, 2.0, 0.0, 2.0, 2.0, 0.0, 2.0, 0.0, 2.0};
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_ExtractCloud(&in, 5, nullptr, 0, params, 10, &out);
        ALG_CHECK(rc == 0 && out.count == 1, "ExtractCloud method=5 棱柱内保留 1 点");
        if (rc == 0 && out.count == 1) {
            ALG_CHECK(near(out.xyz[0], 0.5) && near(out.xyz[1], 0.5) && near(out.xyz[2], 1.0),
                      "ExtractCloud method=5 保留点为 (0.5,0.5,1.0)");
        }
        Point3DAlg_FreeCloud(&out);

        const double badBand[] = {0.0, 0.0, 2.0, 0.0, 2.0, 2.0, 0.0, 2.0, 2.0, 0.0};
        ALG_CHECK(Point3DAlg_ExtractCloud(&in, 5, nullptr, 0, badBand, 10, &out) == -3,
                  "ExtractCloud method=5 z_min>=z_max 返回 -3");
        const double badCount[] = {0.0, 0.0, 2.0, 0.0, 2.0, 2.0, 0.0};   // 缺 z_max
        ALG_CHECK(Point3DAlg_ExtractCloud(&in, 5, nullptr, 0, badCount, 7, &out) == -3,
                  "ExtractCloud method=5 参数数量 < 2V+2 返回 -3");
    }

    // ---------------------------------------------------------------------
    // 12. SegmentCloud method=8：双云差异分割（比基准云找差异区）
    // ---------------------------------------------------------------------
    {
        std::vector<float> srcBuf;
        const Point3DAlg_PointCloud src = makeCloud(srcBuf, std::vector<Pt>{
            {0.0, 0.0, 0.0},    // 与基准重合 → 剔除
            {1.0, 0.0, 0.0},    // 与基准重合 → 剔除
            {5.0, 5.0, 5.0}     // 离基准远 → 差异点
        });
        std::vector<float> refBuf;
        const Point3DAlg_PointCloud ref = makeCloud(refBuf, std::vector<Pt>{
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}
        });
        const double params[] = {0.5};
        Point3DAlg_PointCloud* segments = nullptr;
        int segmentCount = 0;
        const int rc = Point3DAlg_SegmentCloud(&src, 8, &ref, params, 1,
                                               &segments, &segmentCount);
        ALG_CHECK(rc == 0 && segmentCount == 1, "SegmentCloud method=8 差异分割返回 0 且 1 段");
        if (rc == 0 && segmentCount == 1 && segments != nullptr) {
            ALG_CHECK(segments[0].count == 1, "SegmentCloud method=8 差异段仅含离群点");
            if (segments[0].count == 1) {
                ALG_CHECK(near(segments[0].xyz[0], 5.0) && near(segments[0].xyz[2], 5.0),
                          "SegmentCloud method=8 差异点为 (5,5,5)");
            }
        }
        Point3DAlg_FreeClouds(segments, segmentCount);
        segments = nullptr;

        // other 缺失 → -1；无差异点 → -2
        ALG_CHECK(Point3DAlg_SegmentCloud(&src, 8, nullptr, params, 1,
                                          &segments, &segmentCount) == -1,
                  "SegmentCloud method=8 缺基准云返回 -1");
        ALG_CHECK(Point3DAlg_SegmentCloud(&ref, 8, &ref, params, 1,
                                          &segments, &segmentCount) == -2,
                  "SegmentCloud method=8 无差异点返回 -2");
        const double badThr[] = {0.0};
        ALG_CHECK(Point3DAlg_SegmentCloud(&src, 8, &ref, badThr, 1,
                                          &segments, &segmentCount) == -3,
                  "SegmentCloud method=8 阈值 0 返回 -3");
    }

    // ---------------------------------------------------------------------
    // 13. FilterCloud 1.11.0 批次：method 21~22
    // ---------------------------------------------------------------------

    // 13a. method 21 morphological：erode 取窗内 z 最小（台阶压平为低层）
    {
        std::vector<float> storage;
        // XY 两格（0 与 2），每格两层高度；格窗 1.0 → 各点只看本格
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {0.0, 0.0, 5.0}, {0.1, 0.0, 5.1}, {0.0, 0.1, 4.9},   // 格 A：z≈5
            {2.0, 0.0, 1.0}, {2.1, 0.0, 1.2}, {2.0, 0.1, 0.8}    // 格 B：z≈1
        });
        const double params[] = {3.0, 1.0};   // op=3 erode，resolution=1
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_FilterCloud(&in, 21, params, 2, &out);
        ALG_CHECK(rc == 0 && out.count == 6, "FilterCloud method=21 erode 返回 0 且点数不变");
        if (rc == 0 && out.count == 6) {
            bool allLow = true;
            for (int i = 0; i < out.count; ++i) {
                const float x = out.xyz[(size_t)i * 3];
                const float z = out.xyz[(size_t)i * 3 + 2];
                if (x < 1.0f && z > 4.95f) allLow = false;   // 格 A 全被压到窗内最小
                if (x > 1.0f && z > 1.25f) allLow = false;   // 格 B 全被压到窗内最小
            }
            ALG_CHECK(allLow, "FilterCloud method=21 erode 各格 z 压到窗内最小值");
        }
        Point3DAlg_FreeCloud(&out);

        const double badOp[] = {4.0, 1.0};
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 21, badOp, 2, &out) == -3,
                  "FilterCloud method=21 op=4 返回 -3");
        const double badRes[] = {0.0, 0.0};
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 21, badRes, 2, &out) == -3,
                  "FilterCloud method=21 resolution=0 返回 -3");
    }

    // 13b. method 22 projectModel：全部点投影到 z=0 平面
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {1.0, 2.0, 3.0}, {4.0, 5.0, 6.0}
        });
        // SACMODEL_PLANE(0)：a,b,c,d = 0,0,1,0
        const double params[] = {0.0, 4.0, 0.0, 0.0, 1.0, 0.0};
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_FilterCloud(&in, 22, params, 6, &out);
        ALG_CHECK(rc == 0 && out.count == 2, "FilterCloud method=22 平面投影返回 0 且点数不变");
        if (rc == 0 && out.count == 2) {
            bool okXY = true;
            for (int i = 0; i < out.count; ++i) {
                if (!near(out.xyz[(size_t)i * 3 + 0], in.xyz[(size_t)i * 3 + 0]) ||
                    !near(out.xyz[(size_t)i * 3 + 1], in.xyz[(size_t)i * 3 + 1]) ||
                    !near(out.xyz[(size_t)i * 3 + 2], 0.0)) {
                    okXY = false;
                }
            }
            ALG_CHECK(okXY, "FilterCloud method=22 投影点 XY 不变、z=0");
        }
        Point3DAlg_FreeCloud(&out);

        const double badModel[] = {19.0, 4.0, 0.0, 0.0, 1.0, 0.0};
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 22, badModel, 6, &out) == -3,
                  "FilterCloud method=22 模型枚举越界返回 -3");
        const double badLen[] = {0.0, 3.0, 0.0, 0.0, 1.0};
        ALG_CHECK(Point3DAlg_FilterCloud(&in, 22, badLen, 5, &out) == -3,
                  "FilterCloud method=22 系数个数不符返回 -3");
    }

    // ---------------------------------------------------------------------
    // 14. ExtractCloud method=6：边界点提取（外围 8 点选出、中心内点不选）
    //     注：PCL BoundaryEstimation 对"半径内无邻居"的孤立点不置边界标记，
    //     故本用例只用一张完整 3x3 网格（间距 1、搜索半径 1.5）验证内外之分。
    // ---------------------------------------------------------------------
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0},
            {0.0, 1.0, 0.0}, {1.0, 1.0, 0.0}, {2.0, 1.0, 0.0},
            {0.0, 2.0, 0.0}, {1.0, 2.0, 0.0}, {2.0, 2.0, 0.0}
        });
        const double params[] = {1.5, 90.0};
        Point3DAlg_PointCloud out = {0};
        const int rc = Point3DAlg_ExtractCloud(&in, 6, nullptr, 0, params, 2, &out);
        ALG_CHECK(rc == 0 && out.count == 8, "ExtractCloud method=6 边界提取恰好 8 个外圈点");
        if (rc == 0) {
            bool hasCenter = false;
            for (int i = 0; i < out.count; ++i) {
                if (near(out.xyz[(size_t)i * 3], 1.0) &&
                    near(out.xyz[(size_t)i * 3 + 1], 1.0))
                    hasCenter = true;
            }
            ALG_CHECK(!hasCenter, "ExtractCloud method=6 中心内点不算边界");
        }
        Point3DAlg_FreeCloud(&out);

        const double badAng[] = {1.5, 0.0};
        ALG_CHECK(Point3DAlg_ExtractCloud(&in, 6, nullptr, 0, badAng, 2, &out) == -3,
                  "ExtractCloud method=6 角度 0 返回 -3");
        const double badRad[] = {0.0, 90.0};
        ALG_CHECK(Point3DAlg_ExtractCloud(&in, 6, nullptr, 0, badRad, 2, &out) == -3,
                  "ExtractCloud method=6 半径 0 返回 -3");
        const double badCnt[] = {1.5};
        ALG_CHECK(Point3DAlg_ExtractCloud(&in, 6, nullptr, 0, badCnt, 1, &out) == -3,
                  "ExtractCloud method=6 缺参数返回 -3");
    }

    // ---------------------------------------------------------------------
    // 15. SegmentCloud method=9：Otsu 高度自动分割（双峰两层）
    // ---------------------------------------------------------------------
    {
        std::vector<float> storage;
        const Point3DAlg_PointCloud in = makeCloud(storage, std::vector<Pt>{
            {0.0, 0.0, 1.0}, {1.0, 0.0, 1.1}, {0.0, 1.0, 0.9}, {1.0, 1.0, 1.0},
            {0.0, 0.0, 5.0}, {1.0, 0.0, 5.1}, {0.0, 1.0, 4.9}, {1.0, 1.0, 5.0}
        });
        const double params[] = {16.0};
        Point3DAlg_PointCloud* segments = nullptr;
        int segmentCount = 0;
        const int rc = Point3DAlg_SegmentCloud(&in, 9, nullptr, params, 1,
                                               &segments, &segmentCount);
        ALG_CHECK(rc == 0 && segmentCount == 2, "SegmentCloud method=9 Otsu 返回 0 且恒 2 段");
        if (rc == 0 && segmentCount == 2 && segments != nullptr) {
            ALG_CHECK(segments[0].count == 4, "SegmentCloud method=9 上层（z≈5）4 点");
            ALG_CHECK(segments[1].count == 4, "SegmentCloud method=9 下层（z≈1）4 点");
        }
        Point3DAlg_FreeClouds(segments, segmentCount);
        segments = nullptr;

        const double badBins[] = {1.0};
        ALG_CHECK(Point3DAlg_SegmentCloud(&in, 9, nullptr, badBins, 1,
                                          &segments, &segmentCount) == -3,
                  "SegmentCloud method=9 bins<2 返回 -3");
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
