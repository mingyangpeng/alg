// 业务层算子接口调用示例 + 自检程序（BusinessAlg）。
// 合成两片"倾斜基面 + 3×3 拱形球顶 bump"点云（真值高度已知），核对 bump 高度
// NG 判定的每一个输出与返回码；每个算子打印 [PASS]/[FAIL]，末尾汇总；
// 退出码 0 表示全部通过。样本全部在内存中合成，不依赖外部数据文件。
#include "BusinessAlg_api.h"
#include "Point3DAlg_api.h"
#include "example_util.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

namespace {

// ---------------- 合成数据 ----------------
// 模拟 moi_wafer 形态：倾斜基面 + 高斯噪声 + 3×3 拱形球冠 bump。
// bump 顶部为球冠：球心在基面下方 R−h 处，apex 高度 = h（必须 h < 2R）。
// hList 给出 9 个 bump 的高度（mm）；xyOffset 把整片 bump 网格整体平移（mm）。
// 固定随机种子 + 固定遍历顺序 → 两片云的基面噪声序列完全一致，只剩真值高度差。
void makeBumpCloud(std::vector<float>& storage, const std::vector<double>& hList,
                   double xyOffset)
{
    storage.clear();
    std::mt19937 rng(2026u);
    std::normal_distribution<double> noise(0.0, 0.003);   // σ=3µm

    const double tiltA = -0.0001, tiltB = 0.0002;         // 基面倾斜（弧度近似）
    const double step = 0.036;                            // 点距 ≈ 实测网格
    const double x0 = 0.0, x1 = 6.0, y0 = 0.0, y1 = 6.0;

    std::vector<double> cx, cy, hh, rr;
    for (int bi = 0; bi < 3; ++bi)
        for (int bj = 0; bj < 3; ++bj) {
            const size_t k = (size_t)(bi * 3 + bj);
            cx.push_back(1.5 + bi * 1.5 + xyOffset);
            cy.push_back(1.5 + bj * 1.5 + xyOffset);
            hh.push_back(hList[k]);
            rr.push_back(hList[k] / 1.45);                // h/R ≈ 1.45（实测形态）
        }

    for (double x = x0; x <= x1 + 1e-9; x += step)
        for (double y = y0; y <= y1 + 1e-9; y += step) {
            double z = tiltA * x + tiltB * y + 0.5 + noise(rng);
            for (size_t b = 0; b < hh.size(); ++b) {
                const double dx = x - cx[b], dy = y - cy[b];
                const double r2 = dx * dx + dy * dy;
                const double capR2 = 2.0 * rr[b] * hh[b] - hh[b] * hh[b];
                if (r2 < capR2 && capR2 > 0) {
                    const double baseZ = tiltA * cx[b] + tiltB * cy[b] + 0.5;
                    const double cz = baseZ + hh[b] - rr[b];
                    const double dz2 = rr[b] * rr[b] - r2;
                    if (dz2 > 0) {
                        const double zb = cz + std::sqrt(dz2);
                        if (zb > z)
                            z = zb + noise(rng) * 0.5;
                    }
                }
            }
            storage.push_back((float)x);
            storage.push_back((float)y);
            storage.push_back((float)z);
        }
}

// 纯平面（无 bump）：DomeFit 应判定"无有效簇"。
void makeFlatCloud(std::vector<float>& storage)
{
    storage.clear();
    for (double x = 0.0; x <= 6.0 + 1e-9; x += 0.1)
        for (double y = 0.0; y <= 6.0 + 1e-9; y += 0.1) {
            storage.push_back((float)x);
            storage.push_back((float)y);
            storage.push_back(0.5f);
        }
}

bool near(double a, double b, double tol)
{
    return std::fabs(a - b) <= tol;
}

} // namespace

int main()
{
    // 真值：9 个 bump，高度 0.12~0.24mm
    std::vector<double> refH;
    for (int i = 0; i < 9; ++i)
        refH.push_back(0.12 + 0.015 * i);

    // 被测：索引 0/2/4/6/8 各抬高 +0.05mm（NG，共 5 个）；1/3/5/7 与基准相同（OK）
    const int kNgIdx[5] = {0, 2, 4, 6, 8};
    std::vector<double> testH = refH;
    for (int k = 0; k < 5; ++k)
        testH[(size_t)kNgIdx[k]] += 0.05;

    std::vector<float> refStore, testStore, flatStore;
    makeBumpCloud(refStore, refH, 0.0);
    makeBumpCloud(testStore, testH, 0.0);
    makeFlatCloud(flatStore);

    const int nRef = (int)(refStore.size() / 3);
    const int nTest = (int)(testStore.size() / 3);
    const int nFlat = (int)(flatStore.size() / 3);
    const float* ref = refStore.data();
    const float* test = testStore.data();

    // 默认口径：NG 阈值 0.02mm、匹配半径 0.3mm、bump 判定高度 0.02mm、聚类 0.25mm
    const double kNg = 0.02, kRadius = 0.3, kHeight = 0.02, kCluster = 0.25;

    std::printf("== business.bump_ng_check：合成自检 ==\n");
    std::printf("基准 %d 点 / 被测 %d 点 / 平面 %d 点\n", nRef, nTest, nFlat);

    // ---------------- A. 基本判定：9 对匹配、5 个 NG ----------------
    {
        float* diff = nullptr;
        int nDiff = 0;
        BusinessAlg_BumpNgStats st;
        const int rc = BusinessAlg_BumpNgCheck(ref, nRef, test, nTest,
                                              kNg, kRadius, kHeight, kCluster,
                                              &diff, &nDiff, &st);
        ALG_CHECK(rc == 0, "基准 vs 被测：返回 0");
        ALG_CHECK(st.matched == 9, "配对数 = 9");
        ALG_CHECK(nDiff == st.matched && diff != nullptr, "out_count 恒等于 matched，点云非空");
        ALG_CHECK(st.unmatched_ref == 0 && st.unmatched_test == 0, "两侧无漏配");
        ALG_CHECK(st.ng_count == 5, "NG 数 = 5（抬高 +0.05mm 的 5 个）");
        ALG_CHECK(near(st.ng_ratio, 5.0 / 9.0, 1e-9), "ng_ratio = 5/9");
        ALG_CHECK(near(st.dh_mean, 5.0 * 0.05 / 9.0, 0.008), "dh_mean ≈ +0.0278mm");
        ALG_CHECK(near(st.dh_max_abs, 0.05, 0.015), "dh_max_abs ≈ 0.05mm");
        ALG_CHECK(near(st.dh_rms, std::sqrt(5.0 * 0.05 * 0.05 / 9.0), 0.01),
                  "dh_rms ≈ 0.0373mm");

        int ngPts = 0, okPts = 0, inRange = 0;
        for (int i = 0; i < nDiff; ++i) {
            const double z = diff[i * 3 + 2];
            if (z > 0.035) ++ngPts;
            if (std::fabs(z) < 0.015) ++okPts;
            if (diff[i * 3] > 1.4 && diff[i * 3] < 4.6 &&
                diff[i * 3 + 1] > 1.4 && diff[i * 3 + 1] < 4.6)
                ++inRange;
        }
        ALG_CHECK(ngPts == 5, "z 为高度差：5 点 z ≈ +0.05mm");
        ALG_CHECK(okPts == 4, "其余 4 点 z ≈ 0（未超阈值）");
        ALG_CHECK(inRange == nDiff, "x/y 为 apex 坐标（落在 bump 网格范围内）");
        ALG_CHECK(diff[0] != 0.0f && std::fabs(diff[2]) < 0.1,
                  "z 是高度差而非绝对高度（|z| < 0.1mm）");
        Point3DAlg_FreeBuffer(diff);
    }

    // ---------------- B. 方向：交换基准/被测 → dh 取负 ----------------
    {
        float* diff = nullptr;
        int nDiff = 0;
        BusinessAlg_BumpNgStats st;
        const int rc = BusinessAlg_BumpNgCheck(test, nTest, ref, nRef,
                                              kNg, kRadius, kHeight, kCluster,
                                              &diff, &nDiff, &st);
        ALG_CHECK(rc == 0 && st.matched == 9, "交换顺序：仍配成 9 对");
        ALG_CHECK(st.ng_count == 5, "交换顺序：NG 数仍为 5（|dh| 判定）");
        ALG_CHECK(st.dh_mean < 0.0 && near(st.dh_mean, -5.0 * 0.05 / 9.0, 0.008),
                  "交换顺序：dh_mean 变为负（dh = 被测 − 基准）");
        int negPts = 0;
        for (int i = 0; i < nDiff; ++i)
            if (diff[i * 3 + 2] < -0.035)
                ++negPts;
        ALG_CHECK(negPts == 5, "交换顺序：5 点 z ≈ −0.05mm");
        Point3DAlg_FreeBuffer(diff);
    }

    // ---------------- C. 全漏配：matched = 0 仍是成功 ----------------
    {
        std::vector<float> shiftedStore;
        makeBumpCloud(shiftedStore, testH, 1.0);   // 整体平移 1mm >> match_radius
        float* diff = nullptr;
        int nDiff = -1;
        BusinessAlg_BumpNgStats st;
        st.matched = -99;
        const int rc = BusinessAlg_BumpNgCheck(ref, nRef, shiftedStore.data(),
                                              (int)(shiftedStore.size() / 3),
                                              kNg, kRadius, kHeight, kCluster,
                                              &diff, &nDiff, &st);
        ALG_CHECK(rc == 0, "错位超半径：仍返回 0（有效业务结论）");
        ALG_CHECK(st.matched == 0 && nDiff == 0 && diff == nullptr,
                  "错位超半径：无配对、点云为 NULL");
        ALG_CHECK(st.unmatched_ref == 9 && st.unmatched_test == 9,
                  "错位超半径：两侧漏配各 9");
        ALG_CHECK(st.ng_count == 0 && st.ng_ratio == 0.0 &&
                  st.dh_mean == 0.0 && st.dh_rms == 0.0 && st.dh_max_abs == 0.0,
                  "错位超半径：NG 与高度差统计全 0");
    }

    // ---------------- D. 无效检测：一侧无 bump → 2 ----------------
    {
        float sentinel = 1.0f;   // 哨兵：入口初始化应把它清成 NULL
        float* diff = &sentinel;
        int nDiff = -1;
        BusinessAlg_BumpNgStats st;
        st.matched = -99;
        const int rc = BusinessAlg_BumpNgCheck(ref, nRef, flatStore.data(), nFlat,
                                              kNg, kRadius, kHeight, kCluster,
                                              &diff, &nDiff, &st);
        ALG_CHECK(rc == 2, "被测为纯平面（无 bump）→ 返回 2");
        ALG_CHECK(diff == nullptr && nDiff == 0 && st.matched == 0,
                  "返回 2：三路输出已清零");
    }

    // ---------------- E. 指针/参数非法 → -1，输出完全不写 ----------------
    {
        float dummy = 0.0f;
        float* diff = &dummy;
        int nDiff = 123;
        BusinessAlg_BumpNgStats st;
        st.matched = -99;
        const int rc = BusinessAlg_BumpNgCheck(nullptr, nRef, test, nTest,
                                              kNg, kRadius, kHeight, kCluster,
                                              &diff, &nDiff, &st);
        ALG_CHECK(rc == -1, "ref_xyz = NULL → -1");
        ALG_CHECK(diff == &dummy && nDiff == 123 && st.matched == -99,
                  "返回 -1：三路输出完全不写");
    }
    {
        float* diff = nullptr;
        int nDiff = 0;
        BusinessAlg_BumpNgStats st;
        ALG_CHECK(BusinessAlg_BumpNgCheck(ref, 0, test, nTest, kNg, kRadius,
                                          kHeight, kCluster, &diff, &nDiff, &st) == -1,
                  "ref_count = 0 → -1");
        ALG_CHECK(BusinessAlg_BumpNgCheck(ref, nRef, test, -5, kNg, kRadius,
                                          kHeight, kCluster, &diff, &nDiff, &st) == -1,
                  "test_count < 0 → -1");
        ALG_CHECK(BusinessAlg_BumpNgCheck(ref, nRef, test, nTest, kNg, 0.0,
                                          kHeight, kCluster, &diff, &nDiff, &st) == -1,
                  "match_radius = 0 → -1");
        ALG_CHECK(BusinessAlg_BumpNgCheck(ref, nRef, test, nTest, -0.01, kRadius,
                                          kHeight, kCluster, &diff, &nDiff, &st) == -1,
                  "ng_threshold < 0 → -1");
        ALG_CHECK(BusinessAlg_BumpNgCheck(ref, nRef, test, nTest, kNg, kRadius,
                                          kHeight, 0.0, &diff, &nDiff, &st) == -1,
                  "cluster_tolerance = 0 → -1");
        ALG_CHECK(BusinessAlg_BumpNgCheck(ref, nRef, test, nTest,
                                          std::nan(""), kRadius, kHeight, kCluster,
                                          &diff, &nDiff, &st) == -1,
                  "NaN 阈值 → -1");
        ALG_CHECK(BusinessAlg_BumpNgCheck(ref, nRef, test, nTest, kNg, kRadius,
                                          kHeight, kCluster, &diff, &nDiff, nullptr) == -1,
                  "out_stats = NULL → -1");
        ALG_CHECK(BusinessAlg_BumpNgCheck(ref, nRef, test, nTest, kNg, kRadius,
                                          kHeight, kCluster, nullptr, &nDiff, &st) == -1,
                  "out_xyz = NULL → -1");
    }

    // ---------------- F. 点数过少：DomeFit 无有效簇 → 2 ----------------
    {
        const float tiny[15] = {0, 0, 0, 0.1f, 0, 0, 0, 0.1f, 0, 0.1f, 0.1f, 0,
                                0.05f, 0.05f, 0.002f};
        float* diff = nullptr;
        int nDiff = -1;
        BusinessAlg_BumpNgStats st;
        const int rc = BusinessAlg_BumpNgCheck(ref, nRef, tiny, 5, kNg, kRadius,
                                              kHeight, kCluster, &diff, &nDiff, &st);
        ALG_CHECK(rc == 2, "被测仅 5 点（无法拟合）→ 2");
        ALG_CHECK(diff == nullptr && nDiff == 0, "点数不足：输出已清零");
    }

    // ---------------- G. 阈值放宽 → 无 NG ----------------
    {
        float* diff = nullptr;
        int nDiff = 0;
        BusinessAlg_BumpNgStats st;
        const int rc = BusinessAlg_BumpNgCheck(ref, nRef, test, nTest, 0.2,
                                              kRadius, kHeight, kCluster,
                                              &diff, &nDiff, &st);
        ALG_CHECK(rc == 0 && st.matched == 9, "阈值放宽到 0.2mm：仍配成 9 对");
        ALG_CHECK(st.ng_count == 0 && st.ng_ratio == 0.0,
                  "阈值放宽到 0.2mm：无 NG（|dh| ≈ 0.05 < 0.2）");
        ALG_CHECK(near(st.dh_max_abs, 0.05, 0.015),
                  "阈值不影响 dh 统计（dh_max_abs 仍 ≈ 0.05mm）");
        Point3DAlg_FreeBuffer(diff);
    }

    // ---------------- H. 区域缺陷率统计（同层另一算子，一并自检） ----------------
    // 纯平面云 z ≡ 0.5、xy ∈ [0,6]² → 过滤带 [0,10] 内全部点是平面满方形，凸包 = 36mm²
    {
        double ratio = -1.0, area = -1.0;
        int rc = BusinessAlg_ComputeRegionRatio(flatStore.data(), nFlat, 0.0, 10.0,
                                               1.0, 1.0, 2.0, 2.0, &ratio, &area);
        ALG_CHECK(rc == 0, "区域占比：返回 0");
        ALG_CHECK(std::fabs(area - 4.0) < 0.05, "区域占比：凸包∩ROI 面积 ≈ 4mm²");
        ALG_CHECK(std::fabs(ratio - 1.0) < 0.02, "区域占比：占比 ≈ 1（ROI 全落在点云内）");

        rc = BusinessAlg_ComputeRegionRatio(flatStore.data(), nFlat, 0.0, 10.0,
                                            0.0, 0.0, 100.0, 100.0, &ratio, &area);
        ALG_CHECK(rc == 0 && std::fabs(area - 36.0) < 0.2,
                  "区域占比：大 ROI 下面积 = 凸包自身 ≈ 36mm²");
        ALG_CHECK(std::fabs(ratio - 0.0036) < 1e-4, "区域占比：占比 = 36/10000");

        rc = BusinessAlg_ComputeRegionRatio(flatStore.data(), nFlat, 0.0, 10.0,
                                            7.0, 7.0, 2.0, 2.0, &ratio, &area);
        ALG_CHECK(rc == 0 && area == 0.0 && ratio == 0.0,
                  "区域占比：ROI 在点云外 → 面积/占比均为 0（不是失败）");

        ratio = -1.0; area = -1.0;
        rc = BusinessAlg_ComputeRegionRatio(flatStore.data(), nFlat, 2.0, 1.0,
                                            0.0, 0.0, 100.0, 100.0, &ratio, &area);
        ALG_CHECK(rc == 2, "区域占比：min_z > max_z（高度带为空）→ 2");
        ALG_CHECK(area == 0.0 && ratio == 0.0, "区域占比：高度带为空 → 输出已清零");

        ratio = -1.0; area = -1.0;
        ALG_CHECK(BusinessAlg_ComputeRegionRatio(nullptr, nFlat, 0.0, 10.0, 0.0, 0.0,
                                                100.0, 100.0, &ratio, &area) == -1,
                  "区域占比：xyz = NULL → -1");
        ALG_CHECK(ratio == -1.0 && area == -1.0, "区域占比：返回 -1 时输出不写");
    }

    return alg_example::summary("business_example");
}
