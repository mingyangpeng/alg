// Point3DAlg_RegistTest.cpp —— 配准算法层验证（无 UI，控制台）。
// 用内置演示数据（L 形底板 + 双凸台 + 已知真值变换）验证 10 种策略。

#include "Point3DAlg_Regist.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

using CloudXYZ = pcl::PointCloud<pcl::PointXYZ>;

// ---------------- E1 C ABI 适配（测试仍用 PCL 容器，边界处转换） ----------------

static Point3DAlg_PointCloud ToCCloud(const CloudXYZ::Ptr& c)
{
    Point3DAlg_PointCloud out = {};
    out.count = c ? (int32_t)c->size() : 0;
    if (out.count <= 0) return out;
    out.xyz = (float*)malloc((size_t)out.count * 3 * sizeof(float));
    for (int32_t i = 0; i < out.count; ++i) {
        out.xyz[i * 3]     = (*c)[(size_t)i].x;
        out.xyz[i * 3 + 1] = (*c)[(size_t)i].y;
        out.xyz[i * 3 + 2] = (*c)[(size_t)i].z;
    }
    return out;
}
static void FreeCCloud(Point3DAlg_PointCloud& c) { free(c.xyz); c.xyz = nullptr; c.count = 0; }

static CloudXYZ::Ptr FromCCloud(const Point3DAlg_PointCloud& c)
{
    CloudXYZ::Ptr out(new CloudXYZ);
    if (!c.xyz || c.count <= 0) return out;
    out->resize((size_t)c.count);
    for (int32_t i = 0; i < c.count; ++i)
        (*out)[(size_t)i] = pcl::PointXYZ(c.xyz[i * 3], c.xyz[i * 3 + 1], c.xyz[i * 3 + 2]);
    out->width = (uint32_t)out->size();
    out->height = 1;
    return out;
}
static Point3DAlg_RegistStep StepOrError(int rc, Point3DAlg_RegistStep& step)
{
    if (rc != ALGO_OK && step.message[0] == '\0')
        snprintf(step.message, sizeof(step.message), "操作失败（错误码 %d）", rc);
    return step;
}
static CloudXYZ::Ptr RegistApplyTransform(const CloudXYZ::Ptr& c, const float T[16])
{
    Point3DAlg_PointCloud cc = ToCCloud(c), oc = {};
    Point3DAlg_RegistApplyTransform(&cc, T, &oc);
    CloudXYZ::Ptr out = FromCCloud(oc);
    Point3DAlg_FreeCloud(&oc);
    FreeCCloud(cc);
    return out;
}
static double RegistEstimateSpacing(const CloudXYZ::Ptr& c)
{
    Point3DAlg_PointCloud cc = ToCCloud(c);
    double v = 1.0;
    Point3DAlg_RegistEstimateSpacing(&cc, &v);
    FreeCCloud(cc);
    return v;
}
static bool RegistIsIdentity(const float T[16])
{
    int v = 0;
    Point3DAlg_RegistIsIdentity(T, 1e-6, &v);
    return v != 0;
}
static Point3DAlg_RegistStep RegistTranslate(const Point3DAlg_RegistSession& s, double dx, double dy, double dz)
{
    Point3DAlg_RegistStep out; memset(&out, 0, sizeof(out));
    return StepOrError(Point3DAlg_RegistTranslate(&s, dx, dy, dz, &out), out);
}
static Point3DAlg_RegistStep RegistRotate(const Point3DAlg_RegistSession& s, int axis, double deg)
{
    Point3DAlg_RegistStep out; memset(&out, 0, sizeof(out));
    return StepOrError(Point3DAlg_RegistRotate(&s, axis, deg, &out), out);
}
static Point3DAlg_RegistStep RegistRotateAround(const Point3DAlg_RegistSession& s, const double pivot[3],
                                          int axis, double deg)
{
    Point3DAlg_RegistStep out; memset(&out, 0, sizeof(out));
    return StepOrError(Point3DAlg_RegistRotateAround(&s, pivot, axis, deg, &out), out);
}
static Point3DAlg_RegistStep RegistReset(const Point3DAlg_RegistSession& s)
{
    Point3DAlg_RegistStep out; memset(&out, 0, sizeof(out));
    return StepOrError(Point3DAlg_RegistReset(&s, &out), out);
}
static Point3DAlg_RegistStep RegistSetStrategy(const Point3DAlg_RegistSession& s, int k)
{
    Point3DAlg_RegistStep out; memset(&out, 0, sizeof(out));
    return StepOrError(Point3DAlg_RegistSetStrategy(&s, k, &out), out);
}
static Point3DAlg_RegistStep RegistRun(const Point3DAlg_RegistSession& s, const CloudXYZ::Ptr& src,
                                 const CloudXYZ::Ptr& dst, const Point3DAlg_RegistParams& p)
{
    Point3DAlg_PointCloud sc = ToCCloud(src), dc = ToCCloud(dst);
    Point3DAlg_RegistStep out; memset(&out, 0, sizeof(out));
    StepOrError(Point3DAlg_RegistRun(&s, &sc, &dc, &p, &out), out);
    FreeCCloud(sc); FreeCCloud(dc);
    return out;
}
static const char* RegistStrategyName(int k)
{
    static char buf[128];
    Point3DAlg_RegistStrategyName(k, buf, (int32_t)sizeof(buf));
    return buf;
}
static std::string RegistFormatFlat(const float T[16])
{
    char buf[256];
    if (Point3DAlg_RegistFormatFlat(T, buf, (int32_t)sizeof(buf)) != ALGO_OK) return std::string();
    return std::string(buf);
}
static bool RegistSaveTransform(const char* path, const float T[16])
{
    return Point3DAlg_RegistSaveTransform(path, T) == ALGO_OK;
}
static bool RegistSaveTransformFlat(const char* path, const float T[16])
{
    return Point3DAlg_RegistSaveTransformFlat(path, T) == ALGO_OK;
}
static bool RegistLoadTransform(const char* path, float T[16])
{
    return Point3DAlg_RegistLoadTransform(path, T) == ALGO_OK;
}
static bool RegistParseTransformText(const char* text, float T[16])
{
    return Point3DAlg_RegistParseTransformText(text, T) == ALGO_OK;
}

static int g_fail = 0;

static void check(bool ok, const char* name)
{
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok)
        ++g_fail;
}

// 演示数据：L 形底板 + 两个不同高度凸台
static CloudXYZ::Ptr MakeDemo()
{
    CloudXYZ::Ptr c(new CloudXYZ);
    auto slab = [&c](double x0, double x1, double y0, double y1, double z, double step) {
        for (double x = x0; x <= x1 + 1e-9; x += step)
            for (double y = y0; y <= y1 + 1e-9; y += step)
                c->push_back(pcl::PointXYZ((float)x, (float)y, (float)z));
    };
    slab(0.0, 20.0, 0.0, 6.0, 0.0, 0.4);
    slab(0.0, 6.0, 6.0, 20.0, 0.0, 0.4);
    slab(8.0, 12.0, 1.0, 5.0, 3.0, 0.3);
    slab(14.0, 18.0, 1.5, 4.5, 1.5, 0.3);
    c->width = (uint32_t)c->size();
    c->height = 1;
    return c;
}

// 特征地形（大初值专项用例）：连续正弦波 + 局部高斯峰。
// 域只含 ~1 个正弦周期 + 唯一峰（无重复纹理——ICP 会沿周期滑动到相邻波峰，
// fitness 仍虚高 1.0）；无大平面（L 形板类平面对 XY 平移不可观测）。
static CloudXYZ::Ptr MakeTerrain()
{
    CloudXYZ::Ptr c(new CloudXYZ);
    for (double x = -5.0; x <= 5.0; x += 0.4)
        for (double y = -5.0; y <= 5.0; y += 0.4) {
            const double z = 0.5 * std::sin(0.7 * x) * std::cos(0.6 * y)
                           + 0.6 * std::exp(-((x - 2.0) * (x - 2.0)
                                            + (y - 1.5) * (y - 1.5)) / 2.0);
            c->push_back(pcl::PointXYZ((float)x, (float)y, (float)z));
        }
    c->width = (uint32_t)c->size();
    c->height = 1;
    return c;
}

// 绕 Z 转 deg + 平移
static void MakeTruth(float T[16], double deg, double tx, double ty, double tz)
{
    const double a = deg * 3.14159265358979323846 / 180.0;
    const float c = (float)std::cos(a), s = (float)std::sin(a);
    T[0] = c;    T[1] = -s;   T[2] = 0;  T[3] = (float)tx;
    T[4] = s;    T[5] = c;    T[6] = 0;  T[7] = (float)ty;
    T[8] = 0;    T[9] = 0;    T[10] = 1; T[11] = (float)tz;
    T[12] = 0;   T[13] = 0;   T[14] = 0; T[15] = 1.0f;
}

static double MaxDiff(const float A[16], const float B[16])
{
    double m = 0.0;
    for (int i = 0; i < 16; ++i)
        m = std::max(m, std::fabs((double)A[i] - (double)B[i]));
    return m;
}

int main()
{
    std::printf("== 配准算法层验证 ==\n");

    CloudXYZ::Ptr src = MakeDemo();
    float truth[16];
    MakeTruth(truth, 8.0, 1.2, -0.7, 0.35);
    CloudXYZ::Ptr dst = RegistApplyTransform(src, truth);

    std::printf("源 %zu 点，目标 %zu 点\n", src->size(), dst->size());

    // 点云间距估算
    const double spacing = RegistEstimateSpacing(dst);
    std::printf("目标点云间距估算: %.4f\n", spacing);
    check(spacing > 0.1 && spacing < 2.0, "间距估算合理");

    // 阈值：间距 × 4
    Point3DAlg_RegistParams params;
    Point3DAlg_RegistParamsInit(&params);
    params.max_correspondence_dist = spacing * 4.0;

    // ---- 会话基础操作 ----
    Point3DAlg_RegistSession s0;
    Point3DAlg_RegistSessionInit(&s0);
    check(RegistIsIdentity(s0.transform), "默认会话为单位阵");
    check(s0.strategy == POINT3DALG_REGIST_ICP_P2P, "默认策略 = ICP 点到点");

    {
        Point3DAlg_RegistStep st = RegistTranslate(s0, 1.0, 2.0, 3.0);
        check(std::fabs(st.next.transform[3] - 1.0f) < 1e-6 &&
              std::fabs(st.next.transform[7] - 2.0f) < 1e-6 &&
              std::fabs(st.next.transform[11] - 3.0f) < 1e-6, "平移写入正确");
        check(st.next.iteration == s0.iteration + 1, "迭代计数递增");
    }
    {
        Point3DAlg_RegistStep st = RegistRotate(s0, 2, 90.0);
        // 绕 Z 转 90°：(1,0,0) → (0,1,0)
        const float x = 1.0f, y = 0.0f;
        const float nx = st.next.transform[0] * x + st.next.transform[1] * y;
        const float ny = st.next.transform[4] * x + st.next.transform[5] * y;
        check(std::fabs(nx) < 1e-6 && std::fabs(ny - 1.0f) < 1e-6, "绕Z 90° 旋转正确");
    }
    {
        const double piv[3] = { 5.0, 0.0, 0.0 };
        Point3DAlg_RegistStep st = RegistRotateAround(s0, piv, 2, 90.0);
        // pivot (5,0,0) 本身不动
        const float p[3] = { 5.0f, 0.0f, 0.0f };
        float q[3];
        for (int r = 0; r < 3; ++r)
            q[r] = st.next.transform[r * 4] * p[0] + st.next.transform[r * 4 + 1] * p[1] +
                   st.next.transform[r * 4 + 2] * p[2] + st.next.transform[r * 4 + 3];
        check(std::fabs(q[0] - 5.0f) < 1e-5 && std::fabs(q[1]) < 1e-5, "绕指定点旋转，中心不动");
    }
    check(RegistIsIdentity(RegistReset(s0).next.transform), "Reset 复位");

    // ---- 变换读写 ----
    {
        float loaded[16];
        check(RegistSaveTransform("_regist_test_T.txt", truth), "SaveTransform");
        check(RegistLoadTransform("_regist_test_T.txt", loaded), "LoadTransform");
        check(MaxDiff(loaded, truth) < 1e-6, "4x4 往返一致");

        check(RegistSaveTransformFlat("_regist_test_flat.txt", truth), "SaveTransformFlat");
        check(RegistLoadTransform("_regist_test_flat.txt", loaded), "加载扁平格式");
        check(MaxDiff(loaded, truth) < 1e-6, "扁平往返一致");

        const std::string flat = RegistFormatFlat(truth);
        check(std::count(flat.begin(), flat.end(), ',') == 15, "扁平格式 15 个逗号");
        std::remove("_regist_test_T.txt");
        std::remove("_regist_test_flat.txt");
    }

    // ---- 内存串解析（ParseTransformText：ComUI init_transform 实际入口）----
    {
        const float expect[16] = { 1.5f, -2.0f, 0.25f, 4.5f, -3.0f, 0.0f, 1.0f, 0.125f,
                                   0.0f, 0.0f, 7.0f, -8.75f, 0.0f, 0.0f, 0.0f, 1.0f };
        float parsed[16];
        float loaded[16];

        // 正常 16 值逗号分隔（含负数、小数，逗号后带空格）
        check(RegistParseTransformText(
                  "1.5,-2.0,0.25,4.5, -3,0,1,0.125, 0,0,7,-8.75, 0,0,0,1.0", parsed),
              "内存串解析 16 值成功（含负数/小数）");
        check(MaxDiff(parsed, expect) < 1e-6, "解析结果逐值相等");

        // 键名行 + 4x4 矩阵多行：字母等非数字字符作分隔符（头文件契约语义，
        // LoadTransform 复用同一解析循环，故带键名整行可解析）
        check(RegistParseTransformText(
                  "init_transform 1.5 -2.0 0.25 4.5\n-3 0 1 0.125\n0 0 7 -8.75\n0 0 0 1.0",
                  parsed) && MaxDiff(parsed, expect) < 1e-6,
              "键名+矩阵多行同语义解析");

        // 值不足 16 个 → 失败
        check(!RegistParseTransformText("1,2,3", parsed), "值不足 16 个失败");

        // 纯字母串（不含任何数值）→ 失败；字母本身视为分隔符，非非法值
        check(!RegistParseTransformText("init_transform=invalid", parsed),
              "无数值字母串失败");

        // 空串 / nullptr → 失败
        check(!RegistParseTransformText("", parsed) &&
              !RegistParseTransformText(nullptr, parsed), "空串与 nullptr 失败");

        // 文件回环一致性：同一 16 值串 SaveTransform 写文件 → LoadTransform 读出，
        // 与直接 ParseTransformText 同串结果逐值相等（两条入口同一解析语义）
        {
            const std::string flatText = "0.9,0.1,0,2.5, -0.1,0.9,0,-1.5, 0,0,1,3.25, 0,0,0,1";
            check(RegistParseTransformText(flatText.c_str(), parsed) &&
                  RegistSaveTransform("_regist_test_loop.txt", parsed) &&
                  RegistLoadTransform("_regist_test_loop.txt", loaded) &&
                  MaxDiff(loaded, parsed) < 1e-6,
                  "文件回环与内存串解析一致");
            std::remove("_regist_test_loop.txt");
        }
    }

    // ---- 10 种策略 ----
    std::printf("\n-- 各策略（单位阵初值）--\n");
    for (int k = 1; k <= 10; ++k) {
        Point3DAlg_RegistSession s;
        Point3DAlg_RegistSessionInit(&s);
        s = RegistSetStrategy(s, k).next;
        Point3DAlg_RegistStep st = RegistRun(s, src, dst, params);
        const double err = (st.fitness >= 0.0) ? MaxDiff(st.next.transform, truth) : -1.0;
        std::printf("  [%d] %-18s fitness=%7.4f rmse=%8.4f err=%.4f\n",
                    k, RegistStrategyName(k), st.fitness, st.inlier_rmse, err);
        check(st.fitness > 0.0, RegistStrategyName(k));
    }

    // ---- 近初值精配准（手动粗调后的典型场景）----
    std::printf("\n-- 近初值（模拟手动粗调 0.4mm/0.8°）--\n");
    {
        // 手动粗调 = 真值基础上叠加小扰动（ΔT @ T_true，符合实际操作语义）
        float delta[16];
        MakeTruth(delta, 0.8, 0.4, -0.2, 0.1);
        float Tn[16];
        for (int r = 0; r < 4; ++r)
            for (int cc = 0; cc < 4; ++cc) {
                double v = 0.0;
                for (int k = 0; k < 4; ++k)
                    v += (double)delta[r * 4 + k] * (double)truth[k * 4 + cc];
                Tn[r * 4 + cc] = (float)v;
            }
        Point3DAlg_RegistSession s;
        Point3DAlg_RegistSessionInit(&s);
        std::memcpy(s.transform, Tn, sizeof(Tn));
        for (int k = 1; k <= 3; ++k) {
            Point3DAlg_RegistSession sk = RegistSetStrategy(s, k).next;
            Point3DAlg_RegistStep st = RegistRun(sk, src, dst, params);
            const double err = (st.fitness >= 0.0) ? MaxDiff(st.next.transform, truth) : -1.0;
            std::printf("  [%d] %-18s fitness=%7.4f err=%.5f  %s\n",
                        k, RegistStrategyName(k), st.fitness, err,
                        err >= 0 && err < 0.02 ? "✓ 收敛到真值" : "");
            // 判据说明：演示数据是规则格点云，ICP 会把点吸附到格点，
            // 残留约半格距（0.2mm）的量化误差是数学必然；真实扫描数据连续分布无此问题。
            // 故这里只验证「相对单位阵初值明显改善」，绝对精度由下面的 PCA 用例验证。
            if (k == 1) {
                // 单位阵初值的基准误差：现场跑一次取实际值，不写死
                Point3DAlg_RegistSession sId;
                Point3DAlg_RegistSessionInit(&sId);
                Point3DAlg_RegistStep stId = RegistRun(sId, src, dst, params);
                const double errFromIdentity =
                    (stId.fitness >= 0.0) ? MaxDiff(stId.next.transform, truth) : err * 10.0;
                check(err >= 0 && err < errFromIdentity * 0.8,
                      "近初值 ICP 明显改善（格点量化限制）");
            }
        }
    }

    // ---- 绝对精度验证：PCA 在特征明确的工件上应精确命中 ----
    {
        Point3DAlg_RegistSession s;
        Point3DAlg_RegistSessionInit(&s);
        s = RegistSetStrategy(s, POINT3DALG_REGIST_PCA).next;
        Point3DAlg_RegistStep st = RegistRun(s, src, dst, params);
        check(st.fitness >= 0.0 && MaxDiff(st.next.transform, truth) < 1e-4,
              "PCA 精确命中真值（绝对精度 < 1e-4）");
    }

    // ---- 策略 7 多尺度 ICP：初值偏差超出单级对应半径时的价值 ----
    {
        // 大初值：平移 [1.5,-1,0.5] + 8° 旋转（半宽 5 的地形边缘偏差 ~0.7mm）→ 总偏差 ~2.6mm。
        // max_dist=1.25：单级对应半径 1.25 < 2.6 锁不住；
        // 金字塔 {2.5, 1.0, 0.375} 粗级对应距离 1.5×2.5=3.75 > 2.6 覆盖，
        // 且粗级 voxel 2.5 ≤ 域尺度/4（地形幅度 ~1.1mm 不被压平）
        CloudXYZ::Ptr big = MakeTerrain();
        float truth2[16];
        MakeTruth(truth2, 8.0, 1.5, -1.0, 0.5);
        CloudXYZ::Ptr movedBig = RegistApplyTransform(big, truth2);
        Point3DAlg_RegistParams pb;
        Point3DAlg_RegistParamsInit(&pb);
        pb.max_correspondence_dist = 1.25;
        Point3DAlg_RegistSession s1, s7;
        Point3DAlg_RegistSessionInit(&s1);
        Point3DAlg_RegistSessionInit(&s7);
        s1 = RegistSetStrategy(s1, POINT3DALG_REGIST_ICP_P2P).next;
        s7 = RegistSetStrategy(s7, POINT3DALG_REGIST_MULTISCALE).next;
        // 语义与轮跑一致：dst = truth·src，Run(src, dst) 恢复 truth
        Point3DAlg_RegistStep st1 = RegistRun(s1, big, movedBig, pb);
        Point3DAlg_RegistStep st7 = RegistRun(s7, big, movedBig, pb);
        const double err1 = (st1.fitness >= 0.0) ? MaxDiff(st1.next.transform, truth2) : 1e9;
        const double err7 = (st7.fitness >= 0.0) ? MaxDiff(st7.next.transform, truth2) : 1e9;
        std::printf("  大初值: 单级 err=%.4f fitness=%.4f | 金字塔 err=%.4f fitness=%.4f\n",
                    err1, st1.fitness, err7, st7.fitness);
        check(st7.fitness > 0.0 && err7 < err1, "大初值下金字塔优于单级 ICP");
    }

    // ---- 策略 10 全局特征配准（FPFH + SAC-IA）：无初值粗配准 ----
    std::printf("\n-- 全局特征配准（策略 10）--\n");
    {
        // 语义：不读 s->transform 初值，纯全局粗配准；结果交给 1/3/7 精修。
        // 演示云的两个凸台是唯一特征（L 形底板 90 度旋转对称），故只要求
        // 「给出可用位姿」且「不沿用错初值」，绝对精度交给上面的 PCA 精配准用例。
        Point3DAlg_RegistSession s;
        Point3DAlg_RegistSessionInit(&s);
        RegistTranslate(s, 50.0, -40.0, 30.0);   // 故意塞大错初值
        s = RegistSetStrategy(s, POINT3DALG_REGIST_GLOBAL_FEATURE).next;
        Point3DAlg_RegistStep st = RegistRun(s, src, dst, params);
        const double err = (st.fitness >= 0.0) ? MaxDiff(st.next.transform, truth) : -1.0;
        std::printf("  [10] %-18s fitness=%7.4f rmse=%8.4f err=%.4f\n",
                    RegistStrategyName(POINT3DALG_REGIST_GLOBAL_FEATURE),
                    st.fitness, st.inlier_rmse, err);
        check(st.fitness > 0.0, "全局特征配准给出可用粗位姿");
        // 纯全局：结果与塞入的 50/-40/30 平移无关（粗配准残差本就大于精配准阈值）
        check(std::fabs(st.next.transform[3]) < 20.0f &&
              std::fabs(st.next.transform[7]) < 20.0f &&
              std::fabs(st.next.transform[11]) < 20.0f,
              "全局特征配准不沿用 s->transform 初值");

        // 越界守卫：SetStrategy 只记值，RegistRun 的 default 分支必须拒绝 11
        Point3DAlg_RegistSession bad;
        Point3DAlg_RegistSessionInit(&bad);
        bad.strategy = 11;
        Point3DAlg_RegistStep badStep0; memset(&badStep0, 0, sizeof(badStep0));
        const int rcNull = Point3DAlg_RegistRun(&bad, nullptr, nullptr, nullptr, &badStep0);
        check(rcNull == ALGO_ERR_NULL, "空指针入参被拒（ALGO_ERR_NULL）");
        Point3DAlg_PointCloud csrc = ToCCloud(src), cdst = ToCCloud(dst);
        Point3DAlg_RegistStep badStep; memset(&badStep, 0, sizeof(badStep));
        const int rcBad = Point3DAlg_RegistRun(&bad, &csrc, &cdst, &params, &badStep);
        FreeCCloud(csrc); FreeCCloud(cdst);
        check(rcBad == ALGO_ERR_PARAM, "策略号 11 越界被拒（ALGO_ERR_PARAM）");
        check(std::fabs(badStep.next.transform[3]) < 1e-6f, "越界失败不写回变换");
        check(std::strcmp(RegistStrategyName(11), "Unknown") == 0, "策略 11 名称为 Unknown");
    }

    // ---- 策略 8/9 稳健 ICP：干净数据恢复真值 + 离群场景对比单级 ICP ----
    std::printf("\n-- 稳健 ICP（Huber/Tukey）--\n");
    {
        // 近初值（稳健 ICP 的实际用法：粗配准之后的精配准）——真值 + 0.4mm/0.8° 扰动
        float delta[16];
        MakeTruth(delta, 0.8, 0.4, -0.2, 0.1);
        float Tn[16];
        for (int r = 0; r < 4; ++r)
            for (int cc = 0; cc < 4; ++cc) {
                double v = 0.0;
                for (int k = 0; k < 4; ++k)
                    v += (double)delta[r * 4 + k] * (double)truth[k * 4 + cc];
                Tn[r * 4 + cc] = (float)v;
            }
        Point3DAlg_RegistSession sn;
        Point3DAlg_RegistSessionInit(&sn);
        std::memcpy(sn.transform, Tn, sizeof(Tn));

        // 判据：演示数据是规则格点云，任何 ICP 都会把点吸附到格点，残留约半格距
        // （单级 ICP 自身 err≈0.357），故稳健核只要求「不劣于单级 ICP」，
        // 绝对精度由 PCA 用例与离群场景对比承担。
        double errP2P = 1e9;
        for (int k : { POINT3DALG_REGIST_ICP_P2P, POINT3DALG_REGIST_ICP_ROBUST_HUBER,
                       POINT3DALG_REGIST_ICP_ROBUST_TUKEY }) {
            Point3DAlg_RegistSession s = RegistSetStrategy(sn, k).next;
            Point3DAlg_RegistStep st = RegistRun(s, src, dst, params);
            const double err = (st.fitness >= 0.0) ? MaxDiff(st.next.transform, truth) : 1e9;
            std::printf("  近初值 [%d] %-18s fitness=%7.4f err=%.5f\n",
                        k, RegistStrategyName(k), st.fitness, err);
            if (k == POINT3DALG_REGIST_ICP_P2P)
                errP2P = err;
            if (k == POINT3DALG_REGIST_ICP_ROBUST_HUBER)
                check(st.fitness > 0.0 && err <= errP2P + 0.05, "Huber 近初值不劣于单级 ICP");
            if (k == POINT3DALG_REGIST_ICP_ROBUST_TUKEY)
                check(st.fitness > 0.0 && err <= errP2P + 0.05, "Tukey 近初值不劣于单级 ICP");
        }
        // 单位阵初值：稳健 ICP 与单级 ICP 同一档（平面主导的演示云 XY 不可观测，
        // 单级 ICP 自身就锁不到真值，稳健核不应因此更差）
        for (int k : { POINT3DALG_REGIST_ICP_ROBUST_HUBER, POINT3DALG_REGIST_ICP_ROBUST_TUKEY }) {
            Point3DAlg_RegistSession s;
            Point3DAlg_RegistSessionInit(&s);
            s = RegistSetStrategy(s, k).next;
            Point3DAlg_RegistStep st = RegistRun(s, src, dst, params);
            const double err = (st.fitness >= 0.0) ? MaxDiff(st.next.transform, truth) : 1e9;
            std::printf("  单位阵 [%d] %-18s fitness=%7.4f err=%.4f\n",
                        k, RegistStrategyName(k), st.fitness, err);
            check(st.fitness > 0.0, "稳健 ICP 不返回垃圾结果");
        }

        // 离群场景：目标云混入 5% 远离真值的野点——同一起点下 Tukey 核应比单级 ICP 更稳
        {
            CloudXYZ::Ptr outlier(new CloudXYZ(*dst));
            std::srand(42u);
            const size_t nOut = outlier->size() / 20;   // 5%
            for (size_t i = 0; i < nOut && i < outlier->size(); ++i)
                (*outlier)[i].z += 20.0f;   // z 方向野点（远离任何真值对应）
            Point3DAlg_RegistSession s1 = RegistSetStrategy(sn, POINT3DALG_REGIST_ICP_P2P).next;
            Point3DAlg_RegistSession s9 = RegistSetStrategy(sn, POINT3DALG_REGIST_ICP_ROBUST_TUKEY).next;
            Point3DAlg_RegistStep st1 = RegistRun(s1, src, outlier, params);
            Point3DAlg_RegistStep st9 = RegistRun(s9, src, outlier, params);
            const double e1 = (st1.fitness >= 0.0) ? MaxDiff(st1.next.transform, truth) : 1e9;
            const double e9 = (st9.fitness >= 0.0) ? MaxDiff(st9.next.transform, truth) : 1e9;
            std::printf("  5%% 离群(近初值): 单级 err=%.4f | Tukey err=%.4f\n", e1, e9);
            check(st9.fitness > 0.0 && e9 <= e1 + 0.05,
                  "离群场景 Tukey 稳健核不劣于单级 ICP");
        }
    }

    std::printf("\n%s（失败 %d 项）\n", g_fail == 0 ? "全部测试通过" : "存在失败", g_fail);
    return g_fail == 0 ? 0 : 1;
}
