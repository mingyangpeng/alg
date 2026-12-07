// 3D 量测类接口自检：圆度 / 圆柱度 / 位置偏差 / 厚度图。
// 输入全部在内存中按解析构造，核对数值而不只是返回码；每个算子打印
// [PASS]/[FAIL]，末尾汇总；退出码 0 表示全部通过。
#include "Point3DAlg_api.h"
#include "example_util.h"

#include <cmath>
#include <cstdio>
#include <limits>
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

// 调用方自备缓冲的输入点云（库只读坐标，不交给 FreeCloud 释放）。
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

} // namespace

int main()
{
    std::printf("=== 3D measure APIs ===\n");
    Point3DAlg_Init();

    // -----------------------------------------------------------------
    // 1. Point3DAlg_MeasureCircleRoundness：完美空间圆（z=3 平面）
    // -----------------------------------------------------------------
    {
        std::printf("[MeasureCircleRoundness]\n");
        std::vector<Pt> pts;
        constexpr double cx = 1.0, cy = 2.0, cz = 3.0, radius = 5.0;
        constexpr int kN = 72;
        for (int i = 0; i < kN; ++i) {
            const double a = 2.0 * 3.14159265358979323846 * i / kN;
            pts.push_back({cx + radius * std::cos(a), cy + radius * std::sin(a), cz});
        }
        std::vector<float> storage;
        const Point3DAlg_PointCloud cloud = makeCloud(storage, pts);
        double vals[16] = {0.0};
        int count = -1;

        const int rcQuery = Point3DAlg_MeasureCircleRoundness(&cloud, 0, 0.05,
                                                              nullptr, 0, &count);
        ALG_CHECK(rcQuery == -3 && count == 9,
                  "圆度两段式空查询返回 -3 并回填所需长度 9");
        count = 0;
        const int rc = Point3DAlg_MeasureCircleRoundness(&cloud, 0, 0.05,
                                                         vals, 16, &count);
        ALG_CHECK(rc == 0, "完美圆圆度计算返回 0");
        ALG_CHECK(count == 9, "圆度输出值数量为 9");
        if (rc == 0 && count == 9) {
            ALG_CHECK(std::fabs(vals[0]) < 1e-2,
                      "完美圆圆度峰峰值接近 0");
            ALG_CHECK(near(vals[1], cx) && near(vals[2], cy) && near(vals[3], cz),
                      "圆度输出圆心接近解析圆心 (1,2,3)");
            ALG_CHECK(std::fabs(std::fabs(vals[6]) - 1.0) < kTol &&
                      std::fabs(vals[4]) < kTol && std::fabs(vals[5]) < kTol,
                      "圆度输出法向接近 ±Z");
            ALG_CHECK(near(vals[7], radius), "圆度输出半径接近 5");
        }

        // fit=1/2 映射 MSAC/LMEDS，对完美圆同样应成功
        for (int f = 1; f <= 2; ++f) {
            double fv[9] = {0.0};
            int fn = 0;
            const int fr = Point3DAlg_MeasureCircleRoundness(&cloud, f, 0.05,
                                                             fv, 9, &fn);
            ALG_CHECK(fr == 0 && fn == 9 && std::fabs(fv[0]) < 1e-2,
                      "完美圆在 fit=MSAC/LMEDS 下圆度仍接近 0");
        }

        // 含单点径向偏差 0.3：圆度应反映该残差量级（而非恒返回 0）
        {
            std::vector<Pt> rough = pts;
            rough[0] = {cx + radius + 0.3, cy, cz};
            std::vector<float> roughStorage;
            const Point3DAlg_PointCloud roughCloud = makeCloud(roughStorage, rough);
            double rv[9] = {0.0};
            int rn = 0;
            const int rr = Point3DAlg_MeasureCircleRoundness(&roughCloud, 0, 0.5,
                                                             rv, 9, &rn);
            ALG_CHECK(rr == 0 && rn == 9, "含偏差圆圆度计算返回 0 且长度 9");
            if (rr == 0 && rn == 9)
                ALG_CHECK(rv[0] > 0.2 && rv[0] < 0.4,
                          "含 0.3 径向偏差圆的圆度落在 0.2~0.4");
        }

        // 参数与空指针边界
        count = 0;
        ALG_CHECK(Point3DAlg_MeasureCircleRoundness(nullptr, 0, 0.05,
                                                    vals, 16, &count) == -1,
                  "圆度 in 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_MeasureCircleRoundness(&cloud, 0, 0.05,
                                                    vals, 16, nullptr) == -1,
                  "圆度 out_value_count 为 NULL 返回 -1");
        Point3DAlg_PointCloud emptyCloud = {storage.data(), 0};
        ALG_CHECK(Point3DAlg_MeasureCircleRoundness(&emptyCloud, 0, 0.05,
                                                    vals, 16, &count) == -1,
                  "圆度 count<=0 返回 -1");
        Point3DAlg_PointCloud noXyz = {nullptr, cloud.count};
        ALG_CHECK(Point3DAlg_MeasureCircleRoundness(&noXyz, 0, 0.05,
                                                    vals, 16, &count) == -1,
                  "圆度 xyz 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_MeasureCircleRoundness(&cloud, 3, 0.05,
                                                    vals, 16, &count) == -3,
                  "圆度 fit 越界返回 -3");
        ALG_CHECK(Point3DAlg_MeasureCircleRoundness(&cloud, 0, 0.0,
                                                    vals, 16, &count) == -3,
                  "圆度 distance_threshold=0 返回 -3");
        count = 0;
        ALG_CHECK(Point3DAlg_MeasureCircleRoundness(&cloud, 0, 0.05,
                                                    vals, 8, &count) == -3 && count == 9,
                  "圆度容量不足返回 -3 并回填所需长度 9");

        std::vector<Pt> few = {{0, 0, 0}, {1, 0, 0}};
        std::vector<float> fewStorage;
        const Point3DAlg_PointCloud fewCloud = makeCloud(fewStorage, few);
        ALG_CHECK(Point3DAlg_MeasureCircleRoundness(&fewCloud, 0, 0.05,
                                                    vals, 16, &count) == -2,
                  "圆度点数不足（2 点）返回 -2");

        std::vector<Pt> nanPts = {
            {std::numeric_limits<double>::quiet_NaN(), 0, 0},
            {0, std::numeric_limits<double>::quiet_NaN(), 0},
            {0, 0, std::numeric_limits<double>::quiet_NaN()}
        };
        std::vector<float> nanStorage;
        const Point3DAlg_PointCloud nanCloud = makeCloud(nanStorage, nanPts);
        ALG_CHECK(Point3DAlg_MeasureCircleRoundness(&nanCloud, 0, 0.05,
                                                    vals, 16, &count) == -2,
                  "圆度全非有限点返回 -2");
    }

    // -----------------------------------------------------------------
    // 2. Point3DAlg_MeasureCylinderForm：完美 Z 轴圆柱
    // -----------------------------------------------------------------
    {
        std::printf("[MeasureCylinderForm]\n");
        std::vector<Pt> pts;
        constexpr double radius = 3.0;
        constexpr int kAng = 16, kZ = 6;
        for (int j = 0; j < kZ; ++j) {
            const double z = -2.5 + j;
            for (int i = 0; i < kAng; ++i) {
                const double a = 2.0 * 3.14159265358979323846 * i / kAng;
                pts.push_back({radius * std::cos(a), radius * std::sin(a), z});
            }
        }
        std::vector<float> storage;
        const Point3DAlg_PointCloud cloud = makeCloud(storage, pts);
        double vals[16] = {0.0};
        int count = -1;

        const int rcQuery = Point3DAlg_MeasureCylinderForm(&cloud, 0, 0.05,
                                                           nullptr, 0, &count);
        ALG_CHECK(rcQuery == -3 && count == 8,
                  "圆柱度两段式空查询返回 -3 并回填所需长度 8");
        count = 0;
        const int rc = Point3DAlg_MeasureCylinderForm(&cloud, 0, 0.05,
                                                      vals, 16, &count);
        ALG_CHECK(rc == 0, "完美圆柱圆柱度计算返回 0");
        ALG_CHECK(count == 8, "圆柱度输出值数量为 8");
        if (rc == 0 && count == 8) {
            ALG_CHECK(std::fabs(vals[0]) < 1e-2,
                      "完美圆柱圆柱度峰峰值接近 0");
            ALG_CHECK(near(vals[1], 0.0) && near(vals[2], 0.0),
                      "圆柱度轴上一点的 X/Y 接近 0");
            ALG_CHECK(std::fabs(std::fabs(vals[6]) - 1.0) < kTol &&
                      std::fabs(vals[4]) < kTol && std::fabs(vals[5]) < kTol,
                      "圆柱度轴向接近 ±Z");
            ALG_CHECK(near(vals[7], radius), "圆柱度输出半径接近 3");
        }

        // 圆柱模型仅支持 RANSAC：fit=1/2 被忽略，结果仍应成功
        for (int f = 1; f <= 2; ++f) {
            double fv[8] = {0.0};
            int fn = 0;
            const int fr = Point3DAlg_MeasureCylinderForm(&cloud, f, 0.05,
                                                          fv, 8, &fn);
            ALG_CHECK(fr == 0 && fn == 8 && std::fabs(fv[0]) < 1e-2,
                      "完美圆柱在 fit=1/2 下圆柱度仍接近 0");
        }

        // 含单点径向偏差 0.3：圆柱度应反映该残差量级
        {
            std::vector<Pt> rough = pts;
            rough[0] = {radius + 0.3, 0.0, -2.5};
            std::vector<float> roughStorage;
            const Point3DAlg_PointCloud roughCloud = makeCloud(roughStorage, rough);
            double rv[8] = {0.0};
            int rn = 0;
            const int rr = Point3DAlg_MeasureCylinderForm(&roughCloud, 0, 0.5,
                                                          rv, 8, &rn);
            ALG_CHECK(rr == 0 && rn == 8, "含偏差圆柱圆柱度计算返回 0 且长度 8");
            if (rr == 0 && rn == 8)
                ALG_CHECK(rv[0] > 0.2 && rv[0] < 0.4,
                          "含 0.3 径向偏差圆柱的圆柱度落在 0.2~0.4");
        }

        ALG_CHECK(Point3DAlg_MeasureCylinderForm(nullptr, 0, 0.05,
                                                 vals, 16, &count) == -1,
                  "圆柱度 in 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_MeasureCylinderForm(&cloud, 0, 0.05,
                                                 vals, 16, nullptr) == -1,
                  "圆柱度 out_value_count 为 NULL 返回 -1");
        Point3DAlg_PointCloud emptyCloud = {storage.data(), 0};
        ALG_CHECK(Point3DAlg_MeasureCylinderForm(&emptyCloud, 0, 0.05,
                                                 vals, 16, &count) == -1,
                  "圆柱度 count<=0 返回 -1");
        Point3DAlg_PointCloud noXyz = {nullptr, cloud.count};
        ALG_CHECK(Point3DAlg_MeasureCylinderForm(&noXyz, 0, 0.05,
                                                 vals, 16, &count) == -1,
                  "圆柱度 xyz 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_MeasureCylinderForm(&cloud, -1, 0.05,
                                                 vals, 16, &count) == -3,
                  "圆柱度 fit 越界返回 -3");
        ALG_CHECK(Point3DAlg_MeasureCylinderForm(&cloud, 0, -0.1,
                                                 vals, 16, &count) == -3,
                  "圆柱度负阈值返回 -3");
        count = 0;
        ALG_CHECK(Point3DAlg_MeasureCylinderForm(&cloud, 0, 0.05,
                                                 vals, 7, &count) == -3 && count == 8,
                  "圆柱度容量不足返回 -3 并回填所需长度 8");

        std::vector<Pt> few = {{1, 0, 0}, {0, 1, 0}};
        std::vector<float> fewStorage;
        const Point3DAlg_PointCloud fewCloud = makeCloud(fewStorage, few);
        const int rcFew = Point3DAlg_MeasureCylinderForm(&fewCloud, 0, 0.05,
                                                         vals, 16, &count);
        ALG_CHECK(rcFew != 0, "圆柱度点数不足时返回非 0 错误码");
    }

    // -----------------------------------------------------------------
    // 3. Point3DAlg_MeasurePositionDeviation：已知孔位偏移
    // -----------------------------------------------------------------
    {
        std::printf("[MeasurePositionDeviation]\n");
        std::vector<Pt> centers = {
            {1.02, 2.01, 9.0},   // Z 忽略
            {5.00, 6.00, -3.0},
            {0.10, 0.00, 0.0}
        };
        std::vector<float> storage;
        const Point3DAlg_PointCloud measured = makeCloud(storage, centers);
        // T=3：theory0 匹配 measured0，theory1 匹配 measured1，theory2 超出配对半径
        const double params[] = {0.5, 1.0, 2.0, 5.0, 6.0, 20.0, 20.0};
        constexpr int kT = 3, kNeeded = 4 * kT;
        double vals[16] = {0.0};
        int count = -1;

        const int rcQuery = Point3DAlg_MeasurePositionDeviation(&measured, params, 7,
                                                                nullptr, 0, &count);
        ALG_CHECK(rcQuery == -3 && count == kNeeded,
                  "位置度两段式空查询返回 -3 并回填所需长度 4T");
        count = 0;
        const int rc = Point3DAlg_MeasurePositionDeviation(&measured, params, 7,
                                                           vals, 16, &count);
        ALG_CHECK(rc == 0, "位置度计算返回 0");
        ALG_CHECK(count == kNeeded, "位置度输出值数量为 4T");
        if (rc == 0 && count == kNeeded) {
            ALG_CHECK(near(vals[0], 0.02) && near(vals[1], 0.01),
                      "位置度孔位 0 的 dx/dy 等于已知偏移 (0.02,0.01)");
            ALG_CHECK(near(vals[2], std::sqrt(0.02 * 0.02 + 0.01 * 0.01)),
                      "位置度孔位 0 的距离等于偏移模长");
            ALG_CHECK(near(vals[3], 0.0), "位置度孔位 0 匹配实测行号 0");
            ALG_CHECK(near(vals[4], 0.0) && near(vals[5], 0.0) &&
                      near(vals[6], 0.0) && near(vals[7], 1.0),
                      "位置度孔位 1 精确重合且匹配实测行号 1");
            ALG_CHECK(near(vals[8], 0.0) && near(vals[9], 0.0) &&
                      near(vals[10], 0.0) && near(vals[11], -1.0),
                      "位置度未配对理论位的偏差清零且行号为 -1");
        }

        // 贪心就近：理论位 0 匹配较近的 measured0(0.10)，理论位 1 只能配剩余的 measured1(0.20)
        {
            std::vector<Pt> nearPts = {{0.10, 0.0, 0.0}, {0.20, 0.0, 0.0}};
            std::vector<float> nearStorage;
            const Point3DAlg_PointCloud m = makeCloud(nearStorage, nearPts);
            const double p[] = {0.5, 0.0, 0.0, 0.15, 0.0};
            double v[8] = {0.0};
            int n = 0;
            const int r = Point3DAlg_MeasurePositionDeviation(&m, p, 5, v, 8, &n);
            ALG_CHECK(r == 0 && n == 8, "位置度多理论位贪心配对返回 0 且长度 8");
            if (r == 0 && n == 8) {
                ALG_CHECK(near(v[0], 0.10) && near(v[3], 0.0),
                          "位置度理论位 0 就近匹配行 0");
                ALG_CHECK(near(v[4], 0.05) && near(v[7], 1.0),
                          "位置度理论位 1 匹配剩余行 1");
            }
        }

        // match_radius=0：仅精确重合可配对
        {
            const double exact[] = {0.0, 5.0, 6.0};
            double v[4] = {0.0};
            int n = 0;
            const int r = Point3DAlg_MeasurePositionDeviation(&measured, exact, 3,
                                                              v, 4, &n);
            ALG_CHECK(r == 0 && n == 4 && near(v[0], 0.0) && near(v[1], 0.0) &&
                      near(v[2], 0.0) && near(v[3], 1.0),
                      "位置度 match_radius=0 时仅精确重合配对成功");
        }

        Point3DAlg_PointCloud noXyz = {nullptr, measured.count};
        ALG_CHECK(Point3DAlg_MeasurePositionDeviation(&noXyz, params, 7,
                                                      vals, 16, &count) == -1,
                  "位置度 xyz 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_MeasurePositionDeviation(nullptr, params, 7,
                                                      vals, 16, &count) == -1,
                  "位置度 measured 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_MeasurePositionDeviation(&measured, params, 7,
                                                      vals, 16, nullptr) == -1,
                  "位置度 out_value_count 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_MeasurePositionDeviation(&measured, nullptr, 7,
                                                      vals, 16, &count) == -3,
                  "位置度 params 为 NULL 返回 -3");
        ALG_CHECK(Point3DAlg_MeasurePositionDeviation(&measured, params, 2,
                                                      vals, 16, &count) == -3,
                  "位置度 param_count 非 1+2T 返回 -3");
        const double badRadius[] = {-0.1, 1.0, 2.0};
        ALG_CHECK(Point3DAlg_MeasurePositionDeviation(&measured, badRadius, 3,
                                                      vals, 16, &count) == -3,
                  "位置度负 match_radius 返回 -3");
        const double badTheory[] = {0.5,
            std::numeric_limits<double>::quiet_NaN(), 0.0};
        ALG_CHECK(Point3DAlg_MeasurePositionDeviation(&measured, badTheory, 3,
                                                      vals, 16, &count) == -3,
                  "位置度理论位含非有限值返回 -3");
        count = 0;
        ALG_CHECK(Point3DAlg_MeasurePositionDeviation(&measured, params, 7,
                                                      vals, 7, &count) == -3 &&
                  count == kNeeded,
                  "位置度容量不足返回 -3 并回填所需长度 4T");

        std::vector<Pt> allNan = {
            {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}
        };
        std::vector<float> nanStorage;
        const Point3DAlg_PointCloud nanCloud = makeCloud(nanStorage, allNan);
        const double oneTheory[] = {0.5, 0.0, 0.0};
        ALG_CHECK(Point3DAlg_MeasurePositionDeviation(&nanCloud, oneTheory, 3,
                                                      vals, 16, &count) == -2,
                  "位置度实测点全非有限返回 -2");
    }

    // -----------------------------------------------------------------
    // 4. Point3DAlg_ThicknessMap：已知上下表面厚度
    // -----------------------------------------------------------------
    {
        std::printf("[ThicknessMap]\n");
        std::vector<Pt> top, bottom;
        for (int iy = 0; iy < 3; ++iy) {
            for (int ix = 0; ix < 3; ++ix) {
                const double x = 0.5 + ix, y = 0.5 + iy;
                top.push_back({x, y, 5.0});
                bottom.push_back({x, y, 2.0});
            }
        }
        // (0,0) 格：上取最高 5.25，下取最低 1.75 → 厚度 3.5
        top.push_back({0.6, 0.6, 5.25});
        bottom.push_back({0.6, 0.6, 1.75});
        std::vector<float> storageTop, storageBottom;
        const Point3DAlg_PointCloud topCloud = makeCloud(storageTop, top);
        const Point3DAlg_PointCloud botCloud = makeCloud(storageBottom, bottom);
        Point3DAlg_HeightMap hm = {0};

        const int rc = Point3DAlg_ThicknessMap(&topCloud, &botCloud, 1.0, &hm);
        ALG_CHECK(rc == 0, "厚度图计算返回 0");
        ALG_CHECK(hm.valid == 1, "厚度图输出 valid=1");
        ALG_CHECK(hm.width == 3 && hm.height == 3, "厚度图栅格尺寸为 3x3");
        ALG_CHECK(near(hm.x0, 0.5) && near(hm.y0, 0.5) && near(hm.cell, 1.0),
                  "厚度图栅格原点与 cell 正确");
        ALG_CHECK(hm.cells != nullptr && hm.mask != nullptr,
                  "厚度图 cells/mask 缓冲非空");
        if (rc == 0 && hm.cells != nullptr && hm.mask != nullptr &&
            hm.width == 3 && hm.height == 3) {
            int validCells = 0;
            for (int i = 0; i < hm.width * hm.height; ++i)
                validCells += (hm.mask[i] != 0) ? 1 : 0;
            ALG_CHECK(validCells == 9, "厚度图 9 格全部有效");
            ALG_CHECK(near(hm.cells[0], 3.5), "厚度图同格取上最高/下最低得 3.5");
            ALG_CHECK(near(hm.cells[1], 3.0) && near(hm.cells[8], 3.0),
                      "厚度图其余格厚度等于解析值 3.0");
        }
        Point3DAlg_FreeHeightMap(&hm);
        ALG_CHECK(hm.cells == nullptr && hm.mask == nullptr &&
                  hm.width == 0 && hm.height == 0 && hm.valid == 0,
                  "FreeHeightMap 将容器字段清零");

        // 浮点步长边界回归：cell=0.1、x=0..1 应为 11 列，末列不与 0.9 并格。
        // 缺陷复现：(x1-x0)/cell = 9.99999985，直接 floor 只得 10 列。
        {
            std::vector<Pt> t, b;
            for (int i = 0; i <= 10; ++i) {
                t.push_back({i * 0.1, 0.0, 5.0 + i});
                b.push_back({i * 0.1, 0.0, 2.0});
            }
            std::vector<float> st, sb;
            const Point3DAlg_PointCloud tc = makeCloud(st, t);
            const Point3DAlg_PointCloud bc = makeCloud(sb, b);
            Point3DAlg_HeightMap fine = {0};
            const int fr = Point3DAlg_ThicknessMap(&tc, &bc, 0.1, &fine);
            ALG_CHECK(fr == 0 && fine.valid == 1 && fine.width == 11 && fine.height == 1,
                      "厚度图 cell=0.1 的 0..1 得到 11 列（不并格）");
            if (fr == 0 && fine.cells != nullptr && fine.width == 11) {
                ALG_CHECK(near(fine.cells[10], 13.0),
                          "厚度图末列 (x=1.0) 厚度 13.0 未被 x=0.9 覆盖");
            }
            Point3DAlg_FreeHeightMap(&fine);
        }

        // 负厚度不钳制
        {
            std::vector<Pt> t = {{0.5, 0.5, 1.0}};
            std::vector<Pt> b = {{0.5, 0.5, 2.0}};
            std::vector<float> tmpTop, tmpBottom;
            const Point3DAlg_PointCloud tc = makeCloud(tmpTop, t);
            const Point3DAlg_PointCloud bc = makeCloud(tmpBottom, b);
            Point3DAlg_HeightMap neg = {0};
            const int r = Point3DAlg_ThicknessMap(&tc, &bc, 1.0, &neg);
            ALG_CHECK(r == 0 && neg.valid == 1 && neg.cells != nullptr &&
                      near(neg.cells[0], -1.0),
                      "厚度图负厚度保留为 -1 不钳制");
            Point3DAlg_FreeHeightMap(&neg);
            ALG_CHECK(neg.cells == nullptr && neg.mask == nullptr,
                      "负厚度图用 FreeHeightMap 正确释放");
        }

        Point3DAlg_PointCloud noXyz = {nullptr, topCloud.count};
        ALG_CHECK(Point3DAlg_ThicknessMap(&noXyz, &botCloud, 1.0, &hm) == -1,
                  "厚度图 xyz 为 NULL 返回 -1");
        Point3DAlg_PointCloud emptyCloud = {storageTop.data(), 0};
        ALG_CHECK(Point3DAlg_ThicknessMap(&emptyCloud, &botCloud, 1.0, &hm) == -1,
                  "厚度图 count<=0 返回 -1");
        ALG_CHECK(Point3DAlg_ThicknessMap(&topCloud, &botCloud, 1e-6, &hm) == -2,
                  "厚度图栅格数超上限返回 -2");
        Point3DAlg_FreeHeightMap(&hm);

        ALG_CHECK(Point3DAlg_ThicknessMap(nullptr, &botCloud, 1.0, &hm) == -1,
                  "厚度图 top 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_ThicknessMap(&topCloud, nullptr, 1.0, &hm) == -1,
                  "厚度图 bottom 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_ThicknessMap(&topCloud, &botCloud, 1.0, nullptr) == -1,
                  "厚度图 out 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_ThicknessMap(&topCloud, &botCloud, 0.0, &hm) == -3,
                  "厚度图 cell=0 返回 -3");
        ALG_CHECK(Point3DAlg_ThicknessMap(&topCloud, &botCloud, -0.5, &hm) == -3,
                  "厚度图负 cell 返回 -3");

        std::vector<Pt> nanPts = {
            {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}
        };
        std::vector<float> nanStorage;
        const Point3DAlg_PointCloud nanCloud = makeCloud(nanStorage, nanPts);
        ALG_CHECK(Point3DAlg_ThicknessMap(&nanCloud, &nanCloud, 1.0, &hm) == -2,
                  "厚度图全非有限点返回 -2");
        Point3DAlg_FreeHeightMap(&hm);
    }

    Point3DAlg_Cleanup();
    return alg_example::summary("test3d_measure");
}
