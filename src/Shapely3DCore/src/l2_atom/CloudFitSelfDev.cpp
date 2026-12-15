// [L2 原子 / G5 新增] 自研拟合算子下沉实现载体。
// fitPlaneConstrained / fitStickRansac / fitEllipsoidRansac 三个函数体逐字迁移自
// Point3DAlg_CloudOps.cpp（1.7.0 / 1.8.0 实现）；G5 A1 子采样与 A2 自适应试验
// 次数（§7.3）随函数体一并迁移并逐字保留，独立回退开关沿用
// ALG_G5_A1_SUBSAMPLE / ALG_G5_A2_ADAPTIVE_TRIALS。
// 仅两处机械替换：错误码字面量改为 AlgoTypes.h 的 ALGO_OK / ALGO_ERR_EMPTY
// 枚举名（数值 0 / -2 与返回语义不变）；pcl::PointXYZ 改为模板参数 PointT。
// 成员声明在 CloudProcessorImpl.h；本 TU 只显式实例化新增的三个成员。
#include "CloudProcessorImpl.h"
#include "AlgoTypes.h"

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <Eigen/Dense>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <random>
#include <utility>
#include <vector>

namespace shapely {
namespace {

// ---------------- G5 算法优化开关（A1 / A2 可独立回退）----------------
// ALG_G5_A1_SUBSAMPLE       = 1：FitPlaneConstrained 搜索阶段在 n > 20000 时
//                              固定种子子采样至 20000（A1，§7.3）。
// ALG_G5_A2_ADAPTIVE_TRIALS = 1：FitPlaneConstrained 按 200 次一块评估 T 并早停
//                              （A2，§7.3 / R-ALG3）。
// 两项彼此独立：可只关其一单独回归。外部构建机用
//   -DALG_G5_A1_SUBSAMPLE=0 / -DALG_G5_A2_ADAPTIVE_TRIALS=0
// 覆盖默认值（两个 #ifndef 保证默认开启、可单独关闭）。
#ifndef ALG_G5_A1_SUBSAMPLE
#define ALG_G5_A1_SUBSAMPLE 1
#endif
#ifndef ALG_G5_A2_ADAPTIVE_TRIALS
#define ALG_G5_A2_ADAPTIVE_TRIALS 1
#endif
static const int kG5SearchCap = 20000;      // A1：搜索总体上限（仅 n > 该值时抽样）
static const int kG5BlockSize = 200;        // A2：块大小，仅块末评估 T
static const double kG5Confidence = 0.01;   // A2：失败概率，T = ceil(log(0.01)/log(1-w^3))

} // namespace

// ---------------------------------------------------------------------------
// fitPlaneConstrained：轴向约束平面拟合（FitModel method 7/8 公共段）
// ---------------------------------------------------------------------------
// 1.7.0 缺陷修复（测试实测暴露，原 PCL 直调路径整体重写为手写确定性搜索）：
//   * method 7/8 原实现经 pcl::SACSegmentation（setAxis(+Z)+setEpsAngle(5°)）
//     直调，在含共线点对的云上产生零法向退化模型；
//   * method 9 原实现经 SampleConsensusModelStick + RandomSampleConsensus
//     直调，其 isSampleGood 要求两采样点三坐标全不等——纯线段点云无法产生合法
//     样本对 → 重写为手写点对搜索（fitStickRansac）。
// 两函数均沿用原非有限点剔除与原始行号映射口径（clean 行 j = 原始行
// global[j]，inlierIdx 相对 in->xyz）。轴固定 +Z、eps 固定 5°。
//
//   1. 固定种子随机采样 3 点三元组 min(2000, C(n,3)) 次（穷举 C(n,3) 在中等
//      规模即爆量（n=200 已 ~1.3e6）——统一随机采样，三元组重复无害）；
//   2. 法向 n = (p2−p1)×(p3−p1) 归一；|n| < 1e-6 跳过（共线/重合——零法向
//      候选在此被天然拒绝，不复现 PCL 的退化路径）；
//   3. 约束校验（eps = 5°，弧度角口径同原 setEpsAngle）：
//        PARALLEL（法向 ⊥ 轴）     ：|n·axis| <= sin(5°)
//        PERPENDICULAR（法向 ∥ 轴）：|n·axis| >= cos(5°)
//   4. 评分：内点 = |n·p + d| <= threshold（d = −n·p1）的计数——RANSAC/MSAC/
//      LMEDS 三种 fit 统一内点计数评分；
//   5. 最优候选 → 内点 PCA 精化（质心 + 协方差最小特征向量，Eigen 已有）→
//      按 d = −n·c 重算内点；法向符号任意（平面二义性）；精化后法向若越出
//      5° 容差（极端倾斜内点集）→ ALGO_ERR_EMPTY（同原 PCL 精化口径）。
// G5 A1/A2（§7.3，独立回退开关见本文件匿名 namespace）：
//   A1：仅 n > 20000 时把搜索总体固定种子子采样至 20000，试验次数不变，
//       最优模型对全量 n 分类一次做 PCA 精化与输出；复杂度 O(2000·min(n,20000)+n)。
//       n <= 20000 时抽样总体与随机序列均不变（A2 关闭下逐位一致）。
//   A2：每 200 次为一块，块末按 T = min(2000, ceil(log(0.01)/log(1-w^3)))
//       判定早停；平局保持先到候选（R-ALG3）。
//   A1/A2 均关闭时本函数与 1.7.0 实现逐位一致。
// 返回 ALGO_OK：coeffs = [nx,ny,nz,d]（与 PCL 平面系数同布局），inlierIdx =
// 局内点相对 in->xyz 的原始行号；ALGO_ERR_EMPTY = 剔除后无点/点数 <3/无满足
// 约束的候选/精化退化/精化后无局内点。
template <typename PointT>
int CloudProcessorImpl<PointT>::fitPlaneConstrained(const CloudConstPtr& src, bool perpendicular,
                                                    double threshold, std::vector<float>& coeffs,
                                                    std::vector<int>& inlierIdx)
{
    CloudPtr clean(new pcl::PointCloud<PointT>);
    std::vector<int> global;
    clean->reserve(src->size());
    global.reserve(src->size());
    for (size_t i = 0; i < src->size(); ++i) {
        const PointT& pt = (*src)[i];
        if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
            clean->push_back(pt);
            global.push_back((int)i);
        }
    }
    if (clean->size() < 3)
        return ALGO_ERR_EMPTY;   // 剔除非有限点后不足三点（无法定面）
    const int n = (int)clean->size();

    // 采样次数 = min(2000, C(n,3))：n 较小时按组合数封顶（等效穷举）；n >= 48
    // 时 C(n,3) 必然 > 2000（C(47,3)=16215），无需精确计算也避免溢出
    long long trials = 2000;
    if (n < 48) {
        const long long cn3 = (long long)n * (n - 1) * (n - 2) / 6;
        if (cn3 < trials)
            trials = cn3;
    }

    const Eigen::Vector3f axis(0.f, 0.f, 1.f);
    const double sinEps = std::sin(5.0 * M_PI / 180.0);   // PARALLEL：|n·axis| <= sin(5°)
    const double cosEps = std::cos(5.0 * M_PI / 180.0);   // PERPENDICULAR：|n·axis| >= cos(5°)

    // ==================== A1 开始（搜索总体；§7.3）====================
    // n <= kG5SearchCap：不抽样，search 直接指向 clean，抽样总体与随机序列
    //   与原实现逐位一致，配合 A2 关闭时结果逐位一致。
    // n >  kG5SearchCap：固定种子 20261122 无放回抽 kG5SearchCap 点作搜索总体；
    //   试验次数仍按**原始 n** 计（此时恒为 2000），不改变；最优模型对全量
    //   clean（n 点）分类一次做 PCA 精化与输出（见循环后代码，未被 A1 改写）。
    // 独立回退：#define ALG_G5_A1_SUBSAMPLE 0（本段整体不参与编译）。
    const pcl::PointCloud<PointT>* search = clean.get();
    int nSearch = n;
#if ALG_G5_A1_SUBSAMPLE
    pcl::PointCloud<PointT> sampled;
    if (n > kG5SearchCap) {
        sampled.resize((size_t)kG5SearchCap);
        std::vector<int> perm((size_t)n);
        for (int i = 0; i < n; ++i)
            perm[(size_t)i] = i;
        std::mt19937 subRng(20261122u);   // 与 R-ALG3 同种子，独立于搜索 RNG
        for (int i = 0; i < kG5SearchCap; ++i) {
            std::uniform_int_distribution<int> range(i, n - 1);
            const int j = range(subRng);
            std::swap(perm[(size_t)i], perm[(size_t)j]);
            sampled[(size_t)i] = (*clean)[perm[(size_t)i]];
        }
        search = &sampled;
        nSearch = kG5SearchCap;
    }
#endif
    // ==================== A1 结束 ====================

    std::mt19937 rng(20261122u);   // 固定种子：结果确定、可复现
    std::uniform_int_distribution<int> pick(0, nSearch - 1);

    int bestCnt = 0;
    Eigen::Vector3f bestN(Eigen::Vector3f::Zero());
    double bestD = 0.0;
    for (long long t = 0; t < trials; ++t) {
        const int i = pick(rng);
        const int j = pick(rng);
        const int k = pick(rng);
        if (i == j || i == k || j == k)
            continue;
        const Eigen::Vector3f p1((*search)[i].x, (*search)[i].y, (*search)[i].z);
        const Eigen::Vector3f p2((*search)[j].x, (*search)[j].y, (*search)[j].z);
        const Eigen::Vector3f p3((*search)[k].x, (*search)[k].y, (*search)[k].z);
        const Eigen::Vector3f nv = (p2 - p1).cross(p3 - p1);
        const float nn = nv.norm();
        if (!(nn > 1e-6f))
            continue;   // 共线/重合：零法向候选直接拒绝
        const Eigen::Vector3f nrm = nv / nn;
        const double dot = (double)std::fabs(nrm.dot(axis));
        if (perpendicular ? (dot < cosEps) : (dot > sinEps))
            continue;   // 违反轴约束
        const double d = -(double)nrm.dot(p1);
        int cnt = 0;
        for (int q = 0; q < nSearch; ++q) {
            const Eigen::Vector3f pq((*search)[q].x, (*search)[q].y, (*search)[q].z);
            if (std::fabs((double)nrm.dot(pq) + d) <= threshold)
                ++cnt;
        }
        if (cnt > bestCnt) {   // 平局保持先到候选（确定序，R-ALG3）
            bestCnt = cnt;
            bestN = nrm;
            bestD = d;
        }

        // ==================== A2 开始（块末早停；§7.3 / R-ALG3）====================
        // T = min(trials, ceil(log(0.01)/log(1-w^3)))，w = 当前最优内点率
        //   （bestCnt / nSearch；A1 关闭时 nSearch == n）。
        // 每 kG5BlockSize=200 次为一块，**仅块末**评估；达 T 即停。
        // w == 0：无内点信息，不早停；w >= 1：理论 T=0，块末必停；
        // w ∈ (0,1)：按公式算 T；need <= 0 时由 std::min 与 t+1>=T 保护。
        // 平局保持先到候选由上方严格 "cnt > bestCnt" 保证，早停不改变该口径。
        // 独立回退：#define ALG_G5_A2_ADAPTIVE_TRIALS 0（本段整体不参与编译）。
#if ALG_G5_A2_ADAPTIVE_TRIALS
        if ((t + 1) % kG5BlockSize == 0) {
            const double w = (double)bestCnt / (double)nSearch;
            bool stop = false;
            if (w >= 1.0) {
                stop = true;
            } else if (w > 0.0) {
                const double w3 = w * w * w;
                const double denom = std::log(1.0 - w3);
                if (denom < 0.0) {
                    const long long need =
                        (long long)std::ceil(std::log(kG5Confidence) / denom);
                    const long long T = std::min(trials, need);
                    if (t + 1 >= T)
                        stop = true;
                }
            }
            if (stop)
                break;
        }
#endif
        // ==================== A2 结束 ====================
    }
    if (bestCnt < 3)
        return ALGO_ERR_EMPTY;   // 无满足约束的候选（或内点不足三点）

    // 最优候选内点 → PCA 精化：质心 + 协方差最小特征向量（特征值升序 → col(0)）
    std::vector<int> inl;
    inl.reserve((size_t)bestCnt);
    for (int q = 0; q < n; ++q) {
        const Eigen::Vector3f pq((*clean)[q].x, (*clean)[q].y, (*clean)[q].z);
        if (std::fabs((double)bestN.dot(pq) + bestD) <= threshold)
            inl.push_back(q);
    }
    Eigen::Vector3f ctr(Eigen::Vector3f::Zero());
    for (int q : inl)
        ctr += Eigen::Vector3f((*clean)[q].x, (*clean)[q].y, (*clean)[q].z);
    ctr /= (float)inl.size();
    Eigen::Matrix3f cov(Eigen::Matrix3f::Zero());
    for (int q : inl) {
        const Eigen::Vector3f dv =
            Eigen::Vector3f((*clean)[q].x, (*clean)[q].y, (*clean)[q].z) - ctr;
        cov += dv * dv.transpose();
    }
    cov /= (float)inl.size();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
    const Eigen::Vector3f nrm = es.eigenvectors().col(0);   // 最小特征向量 = 平面法向
    if (!(nrm.allFinite() && nrm.norm() > 1e-8f))
        return ALGO_ERR_EMPTY;   // 协方差退化（防御）
    const double dot = (double)std::fabs(nrm.dot(axis));
    if (perpendicular ? (dot < cosEps) : (dot > sinEps))
        return ALGO_ERR_EMPTY;   // 精化后法向越出 5° 容差（极端倾斜内点集，同原口径）
    const double dRef = -(double)nrm.dot(ctr);
    inlierIdx.clear();
    inlierIdx.reserve(inl.size());
    for (int q = 0; q < n; ++q) {
        const Eigen::Vector3f pq((*clean)[q].x, (*clean)[q].y, (*clean)[q].z);
        if (std::fabs((double)nrm.dot(pq) + dRef) <= threshold)
            inlierIdx.push_back(global[(size_t)q]);
    }
    if (inlierIdx.empty())
        return ALGO_ERR_EMPTY;   // 精化后无局内点（防御）
    coeffs.assign(4, 0.0f);
    coeffs[0] = nrm[0];
    coeffs[1] = nrm[1];
    coeffs[2] = nrm[2];
    coeffs[3] = (float)dRef;
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// fitStickRansac：线段拟合（FitModel method 9 公共段）
// ---------------------------------------------------------------------------
// 手写点对枚举/采样搜索；函数名保留 RANSAC 字样仅为 api.h 注释引用兼容，
// 实现已非随机共识，原 PCL 路径缺陷见 fitPlaneConstrained 段头注。
//   1. 非有限点剔除（同 fitPlaneConstrained 口径）；
//   2. n <= 400：穷举全部 C(n,2) 点对；n > 400：固定种子随机采样 40000 对
//      （复杂度上限策略：穷举 O(n²) 随规模平方膨胀，400 点 ~8 万对封顶后转
//      固定对数采样——评分 O(对数·n) 有界，n=5000 时 ~2e8 次距离计算封顶）；
//   3. 每对：方向 = (p2−p1) 归一（重合点对跳过）；评分 = 到直线正交距离
//      <= threshold 的点数（点到线正交距离 |(p−p1)×dir|，端点截断不参与——
//      与原本层口径一致，见 api.h 支持度表；平方距离比较免 sqrt）；
//   4. 最优对 → 内点 PCA 精化（质心 + 协方差主特征向量）→ 按精化线以同一
//      正交距离口径重选内点 → 输出 [px,py,pz(质心), dx,dy,dz(单位方向)]
//      （布局同 line3D；PCL stick 系数第 7 值 line_width 本接口不输出）；
//   5. 内点 < 3 → ALGO_ERR_EMPTY（调用方转 -2）；方向退化（内点共点/PCA 退化）
//      → ALGO_ERR_EMPTY。
// 注：本搜索与 fit 取值无关（api.h 口径：仅 RANSAC，fit 1/2 回退且参数被
// 忽略——三种 fit 同结果）。
template <typename PointT>
int CloudProcessorImpl<PointT>::fitStickRansac(const CloudConstPtr& src, double threshold,
                                               std::vector<float>& coeffs,
                                               std::vector<int>& inlierIdx)
{
    CloudPtr clean(new pcl::PointCloud<PointT>);
    std::vector<int> global;
    clean->reserve(src->size());
    global.reserve(src->size());
    for (size_t i = 0; i < src->size(); ++i) {
        const PointT& pt = (*src)[i];
        if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
            clean->push_back(pt);
            global.push_back((int)i);
        }
    }
    if (clean->size() < 2)
        return ALGO_ERR_EMPTY;   // 不足两点（内点 <3 的退化口径由下方统一拒绝）
    const int n = (int)clean->size();

    // 候选点对生成：n <= 400 穷举 C(n,2)；否则固定种子随机采 40000 对
    // （i==j 跳过；重复对无害——仅多花一次评分）
    std::vector<std::pair<int, int>> pairs;
    if (n <= 400) {
        pairs.reserve((size_t)((long long)n * (n - 1) / 2));
        for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j)
                pairs.emplace_back(i, j);
    } else {
        pairs.reserve(40000);
        std::mt19937 rng(20261122u);   // 固定种子：结果确定、可复现
        std::uniform_int_distribution<int> pick(0, n - 1);
        for (int t = 0; t < 40000; ++t) {
            const int i = pick(rng);
            const int j = pick(rng);
            if (i != j)
                pairs.emplace_back(i, j);
        }
    }

    const double thr2 = threshold * threshold;   // 平方距离比较（免 sqrt）
    int bestCnt = 0;
    int bi = -1, bj = -1;
    for (const std::pair<int, int>& pr : pairs) {
        const Eigen::Vector3f p1((*clean)[pr.first].x, (*clean)[pr.first].y,
                                 (*clean)[pr.first].z);
        const Eigen::Vector3f p2((*clean)[pr.second].x, (*clean)[pr.second].y,
                                 (*clean)[pr.second].z);
        const Eigen::Vector3f dv = p2 - p1;
        if (!(dv.norm() > 1e-6f))
            continue;   // 两点重合
        const Eigen::Vector3f dir = dv.normalized();
        int cnt = 0;
        for (int q = 0; q < n; ++q) {
            const Eigen::Vector3f pq((*clean)[q].x, (*clean)[q].y, (*clean)[q].z);
            if ((double)(pq - p1).cross(dir).squaredNorm() <= thr2)
                ++cnt;
        }
        if (cnt > bestCnt) {   // 平局保持先到候选（确定序）
            bestCnt = cnt;
            bi = pr.first;
            bj = pr.second;
        }
    }
    if (bestCnt < 3)
        return ALGO_ERR_EMPTY;   // 无有效候选（全重合点云）/内点 <3（调用方转 -2）

    // 最优点对内点 → PCA 精化：质心 + 协方差主特征向量（特征值升序 → col(2)）
    const Eigen::Vector3f p1((*clean)[bi].x, (*clean)[bi].y, (*clean)[bi].z);
    const Eigen::Vector3f p2((*clean)[bj].x, (*clean)[bj].y, (*clean)[bj].z);
    const Eigen::Vector3f dir0 = (p2 - p1).normalized();
    std::vector<int> inl;
    inl.reserve((size_t)bestCnt);
    for (int q = 0; q < n; ++q) {
        const Eigen::Vector3f pq((*clean)[q].x, (*clean)[q].y, (*clean)[q].z);
        if ((double)(pq - p1).cross(dir0).squaredNorm() <= thr2)
            inl.push_back(q);
    }
    Eigen::Vector3f ctr(Eigen::Vector3f::Zero());
    for (int q : inl)
        ctr += Eigen::Vector3f((*clean)[q].x, (*clean)[q].y, (*clean)[q].z);
    ctr /= (float)inl.size();
    Eigen::Matrix3f cov(Eigen::Matrix3f::Zero());
    for (int q : inl) {
        const Eigen::Vector3f dvq =
            Eigen::Vector3f((*clean)[q].x, (*clean)[q].y, (*clean)[q].z) - ctr;
        cov += dvq * dvq.transpose();
    }
    cov /= (float)inl.size();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
    Eigen::Vector3f dir = es.eigenvectors().col(2);   // 主特征向量 = 线方向
    if (!(dir.allFinite() && dir.norm() > 1e-8f))
        return ALGO_ERR_EMPTY;   // 方向退化（内点共点/PCA 退化，同原口径）
    dir.normalize();
    // 按精化后直线以同一正交距离口径重选内点
    inlierIdx.clear();
    inlierIdx.reserve(inl.size());
    for (int q = 0; q < n; ++q) {
        const Eigen::Vector3f pq((*clean)[q].x, (*clean)[q].y, (*clean)[q].z);
        if ((double)(pq - ctr).cross(dir).squaredNorm() <= thr2)
            inlierIdx.push_back(global[(size_t)q]);
    }
    if ((int)inlierIdx.size() < 3)
        return ALGO_ERR_EMPTY;   // 精化后内点 <3（原口径）
    coeffs.assign(6, 0.0f);
    coeffs[0] = ctr[0];
    coeffs[1] = ctr[1];
    coeffs[2] = ctr[2];
    coeffs[3] = dir[0];
    coeffs[4] = dir[1];
    coeffs[5] = dir[2];
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// fitEllipsoidRansac：椭球拟合（FitModel method 10 公共段）
// ---------------------------------------------------------------------------
// 全自研手写 RANSAC——PCL 无椭球模型（1.9.1/1.15.1 同），无底层包装可直调。两阶段（固定种子，
// 同 fitPlaneConstrained / fitStickRansac 先例；fit 取值无关——仅 RANSAC，
// fit 1/2 回退且参数被忽略）。
//   一般二次方程（系数含 2 的约定，与设计行/解码一一对应）：
//     F(x) = a·x² + b·y² + c·z² + 2f·yz + 2g·zx + 2h·xy
//            + 2p·x + 2q·y + 2r·z + d = 0
//   阶段 1 候选生成 + Sampson 内点评分：
//   1. 非有限点剔除（同 1.7.0 两先例口径），剔除后 <9 点 → ALGO_ERR_EMPTY
//      （一般二次曲面 10 系数，最小样本 9 点）；
//   2. 固定种子 mt19937 采样 9 个互异点为一组，组数 = min(2000, C(n,9))
//      （n <= 13 精确计算 C(n,9)，n >= 14 时 C(n,9) >= 2002 恒取 2000——
//      大 n 组合数直接展开会溢出；重复点会产生秩亏系统，与共面/共线同属
//      退化，故互异采样）；
//   3. 每组 9 点解 10 系数齐次线性系统：设计行 [x²,y²,z²,2yz,2zx,2xy,
//      2x,2y,2z,1]，JacobiSVD（double，ComputeFullV）取最小奇异右奇异
//      向量 V.col(9)（9x10 时第 10 个奇异值恒 0——V 末列即零空间方向）；
//      唯一性校验：sv[8] < 1e-10·sv[0] → 零空间维数 >= 2（9 点共面/共线/
//      重复）→ 解不唯一 → 跳过该组；
//   4. 二次矩阵 M = [[a,h,g],[h,b,f],[g,f,c]] 特征分解：正定即椭球候选；
//      负定整体取反（θ 与 −θ 同一曲面）；不定 → 非椭球候选跳过；
//   5. 中心 c = −M⁻¹·p_vec（p_vec = [p,q,r]）；k = F(c) = d − p·M⁻¹·p
//      （有真实表面点时恒 < 0）；M' = M/|k| → (x−c)ᵀM'(x−c) = 1 →
//      半轴_i = sqrt(1/λ_i(M'))（λ 升序 → 半轴降序，coeffs[3] 恒最长）；
//   6. 候选评分：逐点 Sampson 一阶近似距离 |F(p)|/||∇F(p)||（∇F =
//      2(Mx + p_vec)，与 (x−c)ᵀM'(x−c) − 1 形式正比缩放不变——点到椭球
//      面精确距离需解四次方程，内点判定统一用一阶近似口径，见 api.h 支持
//      度表），<= threshold 计内点；内点数最大者为最优候选（平局保持先到，
//      确定序；样本点自身残差恒 0 → 最优候选内点数 >= 9）。
//   阶段 2 精化：最优候选内点重解二次方程（同一设计行整体代数最小二乘 +
//      同一唯一性校验）→ 仍须为合法椭球 → 重算内点；迭代两轮，任一轮
//      求解退化/非椭球/内点减少 → 沿用上一轮结果。
//   输出 coeffs 12 值：[cx,cy,cz, a,b,c, rx,ry,rz, 保留×3]（[9..11] 恒 0）；
//      rx,ry,rz = 把 +Z 轴转到第一半轴方向（最长半轴，特征向量 col(0)）的
//      Rodrigues 旋转向量（右手系最小旋转 ω = unit(ez×v)·acos(ez·v)；
//      特征向量符号规范化为分量绝对值最大者取正——半轴方向是无向直线，
//      特征向量符号任意）。
//   全部候选退化（无正定候选）/最优候选仍退化（半轴 <= 0 或非有限等）→
//   ALGO_ERR_EMPTY。
template <typename PointT>
int CloudProcessorImpl<PointT>::fitEllipsoidRansac(const CloudConstPtr& src, double threshold,
                                                   std::vector<float>& coeffs,
                                                   std::vector<int>& inlierIdx)
{
    coeffs.clear();
    inlierIdx.clear();
    // 非有限点剔除 + 原始行号映射（同 fitPlaneConstrained / fitStickRansac 口径）
    CloudPtr clean(new pcl::PointCloud<PointT>);
    std::vector<int> global;
    clean->reserve(src->size());
    global.reserve(src->size());
    for (size_t i = 0; i < src->size(); ++i) {
        const PointT& pt = (*src)[i];
        if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
            clean->push_back(pt);
            global.push_back((int)i);
        }
    }
    if (clean->size() < 9)
        return ALGO_ERR_EMPTY;   // 一般二次曲面 10 系数，最小样本 9 点
    const int n = (int)clean->size();

    // 设计行（系数含 2 的约定）：[x², y², z², 2yz, 2zx, 2xy, 2x, 2y, 2z, 1]
    // ↔ θ = [a,b,c,f,g,h,p,q,r,d]——由此 M = [[a,h,g],[h,b,f],[g,f,c]]
    // 即二次型矩阵（2M 的非对角 = 交叉项系数）、pv = [p,q,r] 为线性半向量，
    // 中心 = −M⁻¹·pv（∇F = 2(Mx + pv) = 0）。注意设计行若省略 2（如
    // [.., yz, zx, xy, x, y, z, ..]）则 M/pv 与多项式不一致，中心会错。
    auto designRow = [](const PointT& pt) {
        const double x = pt.x, y = pt.y, z = pt.z;
        Eigen::Matrix<double, 1, 10> row;
        row << x * x, y * y, z * z,
               2.0 * y * z, 2.0 * z * x, 2.0 * x * y,
               2.0 * x, 2.0 * y, 2.0 * z, 1.0;
        return row;
    };

    // 10 系数齐次系统求解：rows（每行 = designRow）→ 最小奇异右奇异向量
    // V.col(9)（9 行 = 零空间方向；>=10 行 = 代数最小二乘方向）。
    // 返回 false = 零空间维数 >= 2（第二小奇异值 < 1e-10·最大——共面/共线/
    // 重复点等退化，解不唯一）或结果非有限。
    auto solveQuadric = [](const Eigen::MatrixXd& rows,
                           Eigen::Matrix<double, 10, 1>& q) -> bool {
        if (rows.rows() < 9 || rows.cols() != 10)
            return false;
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(rows, Eigen::ComputeFullV);
        const Eigen::VectorXd& sv = svd.singularValues();   // 长度 = min(m,10) ∈ {9,10}
        if (sv.size() < 9 || !(sv[0] > 0.0))
            return false;
        // 唯一性校验（"第二小奇异值"按含恒零位的 10 维奇异谱计）：秩 <= 8
        // → 零空间维数 >= 2 → 解不唯一 → 跳过。9 行时列示奇异值共 9 个、
        // sv[8] 即最小（第 10 个恒 0）；>=10 行时 sv[9] 在精确拟合（秩 9）
        // 时合法塌陷为 0、判据取第二小 sv[8]——两种行数下判据统一为 sv[8]。
        if (!(sv[8] >= 1e-10 * sv[0]))
            return false;
        q = svd.matrixV().col(9);
        const double qn = q.norm();
        if (!(qn > 1e-12))
            return false;
        q /= qn;
        return q.allFinite();
    };

    // θ → 椭球参数解码：M 特征分解正定（负定整体取反——θ 与 −θ 同一曲面）
    // → 中心/半轴/方向列 + 归一化二次矩阵 Mp（(x−c)ᵀMp(x−c) = 1，Sampson
    // 评分用）。返回 false = 非椭球候选（不定/半退化）或半轴退化（<=0/非有限）。
    struct EllipsoidShape
    {
        Eigen::Vector3d center;
        Eigen::Vector3d axes;   // 半轴（λ 升序 → sqrt(1/λ) 降序：axes[0] 最长）
        Eigen::Matrix3d dirs;   // 列 i = 第 i 半轴方向（单位特征向量）
    };
    auto decodeEllipsoid = [](const Eigen::Matrix<double, 10, 1>& q,
                              EllipsoidShape& out, Eigen::Matrix3d& outMp) -> bool {
        const double a = q[0], b = q[1], c = q[2], f = q[3], g = q[4], h = q[5];
        double d = q[9];
        Eigen::Matrix3d M;
        M << a, h, g, h, b, f, g, f, c;
        Eigen::Vector3d pv(q[6], q[7], q[8]);
        if (!M.allFinite() || !pv.allFinite() || !std::isfinite(d))
            return false;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(M);
        if (es.info() != Eigen::Success)
            return false;
        Eigen::Vector3d lam = es.eigenvalues();   // 升序
        if (lam[0] <= 1e-12) {   // 存在特征值 <= 0（非正定）
            if (lam[2] < -1e-12) {   // 负定 → 整体取反（同一曲面）
                M = -M;
                pv = -pv;
                d = -d;
                es.compute(M);
                lam = es.eigenvalues();
            } else {
                return false;   // 不定/半退化（圆柱/抛物面/双曲面/平面族）→ 非椭球
            }
        }
        const Eigen::LLT<Eigen::Matrix3d> llt(M);   // 正定三角分解求 M⁻¹·pv
        if (llt.info() != Eigen::Success)
            return false;
        const Eigen::Vector3d mInvP = llt.solve(pv);
        if (!mInvP.allFinite())
            return false;
        const double k = d - pv.dot(mInvP);   // F(c)——有真实表面点时恒 < 0
        // k >= 0（含数值退化）= 无实曲面的幻影候选：其表面与采样数据无关，
        // 内点计数可虚高误胜真解——与 fabs 判据不同，此处强制拒绝
        if (!std::isfinite(k) || !(k < -1e-12))
            return false;
        const Eigen::Matrix3d Mp = M / std::fabs(k);   // (x−c)ᵀMp(x−c) = 1
        Eigen::Vector3d axes;
        for (int i = 0; i < 3; ++i) {
            axes[i] = std::sqrt(1.0 / (lam[i] / std::fabs(k)));
            if (!std::isfinite(axes[i]) || !(axes[i] > 0.0))
                return false;   // 半轴退化（<= 0 或非有限）
        }
        out.center = -mInvP;
        out.axes = axes;
        out.dirs = es.eigenvectors();
        outMp = Mp;
        return true;
    };

    // 采样组数 = min(2000, C(n,9))：n <= 13 精确计算（C(13,9) = 715），
    // n >= 14 时 C(n,9) >= C(14,9) = 2002 恒取 2000（同 fitPlaneConstrained
    // 的组合数封顶策略——大 n 组合数直接展开会溢出，不精确计算）
    long long trials = 2000;
    if (n < 14) {
        long long cn9 = 1;
        for (long long kk = 1; kk <= 9; ++kk)
            cn9 = cn9 * (n - 9 + kk) / kk;   // 逐步得 C(n,kk)，每步整除恒成立
        if (cn9 < trials)
            trials = cn9;
    }

    std::mt19937 rng(20261122u);   // 固定种子：结果确定、可复现（同 1.7.0 先例）
    std::uniform_int_distribution<int> pick(0, n - 1);

    long long bestCnt = -1;
    Eigen::Matrix<double, 10, 1> bestQ = Eigen::Matrix<double, 10, 1>::Zero();
    for (long long t = 0; t < trials; ++t) {
        // 采 9 个互异下标（有界重试；n >= 9 恒可满足，拥挤时放弃本组）
        int s9[9];
        bool sampled = true;
        for (int k = 0; k < 9 && sampled; ++k) {
            bool uniq = false;
            for (int r = 0; r < 64 && !uniq; ++r) {
                const int v = pick(rng);
                uniq = true;
                for (int j = 0; j < k; ++j) {
                    if (s9[j] == v) {
                        uniq = false;
                        break;
                    }
                }
                if (uniq)
                    s9[k] = v;
            }
            if (!uniq)
                sampled = false;
        }
        if (!sampled)
            continue;

        Eigen::MatrixXd A(9, 10);
        for (int r = 0; r < 9; ++r)
            A.row(r) = designRow((*clean)[(size_t)s9[r]]);
        Eigen::Matrix<double, 10, 1> q;
        if (!solveQuadric(A, q))
            continue;   // 9 点共面/共线/重复 → 零空间维数 >= 2，解不唯一
        EllipsoidShape sh;
        Eigen::Matrix3d Mp;
        if (!decodeEllipsoid(q, sh, Mp))
            continue;   // 非正定（圆柱/抛物面/双曲面/平面族）或半轴退化
        // 内点计数（Sampson 一阶近似，(x−c)ᵀMp(x−c) − 1 形式——与 F 正比，
        // Sampson 距离缩放不变）；样本点自身残差恒 0 → cnt >= 9
        long long cnt = 0;
        for (int i = 0; i < n; ++i) {
            const Eigen::Vector3d p((*clean)[(size_t)i].x, (*clean)[(size_t)i].y,
                                    (*clean)[(size_t)i].z);
            const Eigen::Vector3d yv = p - sh.center;
            const Eigen::Vector3d Myv = Mp * yv;
            const double gn = 2.0 * Myv.norm();
            if (!(gn > 1e-12))
                continue;
            const double Fv = yv.dot(Myv) - 1.0;
            if (std::fabs(Fv) / gn <= threshold)
                ++cnt;
        }
        if (cnt > bestCnt) {   // 平局保持先到候选（确定序）
            bestCnt = cnt;
            bestQ = q;
        }
    }
    if (bestCnt < 9)
        return ALGO_ERR_EMPTY;   // 全部候选退化（无正定候选）/防御（样本点恒内点，cnt >= 9）

    // 阶段 2 精化：内点整体代数最小二乘重解 + 重算内点（两轮迭代；任一轮
    // 求解退化/非椭球/内点减少 → 沿用上一轮结果）
    Eigen::Matrix<double, 10, 1> q = bestQ;
    auto collectInliers = [&](const Eigen::Matrix<double, 10, 1>& qq,
                              std::vector<int>& outIdx) -> bool {
        EllipsoidShape sh;
        Eigen::Matrix3d Mp;
        if (!decodeEllipsoid(qq, sh, Mp))
            return false;   // 非椭球/半轴退化
        for (int i = 0; i < n; ++i) {
            const Eigen::Vector3d p((*clean)[(size_t)i].x, (*clean)[(size_t)i].y,
                                    (*clean)[(size_t)i].z);
            const Eigen::Vector3d yv = p - sh.center;
            const Eigen::Vector3d Myv = Mp * yv;
            const double gn = 2.0 * Myv.norm();
            if (!(gn > 1e-12))
                continue;
            const double Fv = yv.dot(Myv) - 1.0;
            if (std::fabs(Fv) / gn <= threshold)
                outIdx.push_back(i);
        }
        return true;
    };
    std::vector<int> inl;
    if (!collectInliers(q, inl))
        return ALGO_ERR_EMPTY;   // 最优候选解码退化（防御——候选阶段已验过）
    for (int round = 0; round < 2 && (int)inl.size() >= 9; ++round) {
        Eigen::MatrixXd A((Eigen::Index)inl.size(), 10);
        for (size_t r = 0; r < inl.size(); ++r)
            A.row((Eigen::Index)r) = designRow((*clean)[(size_t)inl[r]]);
        Eigen::Matrix<double, 10, 1> q2;
        if (!solveQuadric(A, q2))
            break;   // 精化退化（内点共面等）→ 沿用上一轮
        std::vector<int> inl2;
        if (!collectInliers(q2, inl2))
            break;   // 精化结果非椭球/半轴退化 → 沿用上一轮
        if ((int)inl2.size() < (int)inl.size())
            break;   // 精化后内点减少 → 沿用上一轮
        q = q2;
        inl = std::move(inl2);
    }
    if ((int)inl.size() < 9)
        return ALGO_ERR_EMPTY;   // 内点不足最小样本（防御）

    // 终解 → 参数提取（12 值：中心 + 半轴（降序）+ rvec + 保留×3）
    EllipsoidShape sh;
    Eigen::Matrix3d Mp;
    if (!decodeEllipsoid(q, sh, Mp))
        return ALGO_ERR_EMPTY;   // 最优候选仍退化
    Eigen::Vector3d v = sh.dirs.col(0);   // 第一半轴（最长）方向
    // 特征向量符号规范化（分量绝对值最大者取正——半轴方向是无向直线，符号
    // 任意；规范化使同一椭球输出确定）
    int dom = 0;
    for (int i = 1; i < 3; ++i)
        if (std::fabs(v[i]) > std::fabs(v[dom]))
            dom = i;
    if (v[dom] < 0.0)
        v = -v;
    // Rodrigues（右手系最小旋转）：ω = unit(ez×v)·acos(ez·v)——+Z 轴转到
    // 第一半轴方向（规格约定，见 api.h）。规范化后 v ∥ −ez 不可达；v ∥ +ez
    // 时恒等旋转（rvec = 0）。
    const Eigen::Vector3d ez(0.0, 0.0, 1.0);
    const double cd = std::max(-1.0, std::min(1.0, ez.dot(v)));
    const Eigen::Vector3d kv = ez.cross(v);
    const double kn = kv.norm();
    Eigen::Vector3d rvec(Eigen::Vector3d::Zero());
    if (kn > 1e-12)
        rvec = kv / kn * std::acos(cd);
    coeffs.assign(12, 0.0f);
    coeffs[0] = (float)sh.center[0];
    coeffs[1] = (float)sh.center[1];
    coeffs[2] = (float)sh.center[2];
    coeffs[3] = (float)sh.axes[0];   // 半轴降序：coeffs[3] 恒最长
    coeffs[4] = (float)sh.axes[1];
    coeffs[5] = (float)sh.axes[2];
    coeffs[6] = (float)rvec[0];
    coeffs[7] = (float)rvec[1];
    coeffs[8] = (float)rvec[2];
    // coeffs[9..11] 保留位恒 0（缓冲 12 值，见 api.h 布局表）

    inlierIdx.reserve(inl.size());
    for (int i : inl)
        inlierIdx.push_back(global[(size_t)i]);   // clean 行 → 原始行号
    return ALGO_OK;
}

// ---------------------------------------------------------------------------
// fitQuadricSurface：一般二次曲面拟合（FitModel method 12 公共段，1.12.0）
// ---------------------------------------------------------------------------
// 与 fitEllipsoidRansac 同一内核（设计行 / SVD 零空间 / Sampson 评分三件套逐字
// 复用），唯一差别是**不做椭球合法性判定**（decodeEllipsoid）：
//   椭球（正定）、双曲面/抛物面/圆柱/圆锥（不定/退化）、平面（二次项全零）都
//   属于二次曲面族，全部作为合法候选参与内点计数。于是：
//   1. 非有限点剔除（同前），剔除后 <9 点 → ALGO_ERR_EMPTY（10 系数最小样本 9）；
//   2. 固定种子 mt19937 采样 9 个互异点，组数 = min(2000, C(n,9))；
//   3. 每组解 10 系数齐次系统（设计行 [x²,y²,z²,2yz,2zx,2xy,2x,2y,2z,1]，
//      JacobiSVD ComputeFullV 取 V.col(9)）；第二小奇异值塌陷（9 点共面/共线/
//      重复 → 零空间维数 >= 2）→ 跳过；
//   4. 评分口径 Sampson 一阶近似 |F|/‖∇F‖，F = xᵀMx + 2·pvᵀx + d、
//      ∇F = 2(Mx + pv)（θ 已归一 → 度量对 θ 整体缩放不变，结果是与坐标同单位
//      的近似几何距离）；‖∇F‖ ≈ 0（全常数多项式等退化）→ 该点不计内点；
//      内点数最大者胜（平局保持先到，确定序）；
//   5. 两轮内点代数最小二乘精化（同一唯一性校验；任一轮求解退化 → 沿用上一轮），
//      精化后内点减少同样沿用上一轮。
// 输出 coeffs 10 值 = θ 本体 [a,b,c,f,g,h,p,q,r,d]（‖θ‖=1），对应
//   a·x²+b·y²+c·z²+2f·yz+2g·zx+2h·xy+2p·x+2q·y+2r·z+d = 0
// 注意 θ 与 −θ 是同一曲面（齐次方程），本实现按 SVD 右奇异向量符号输出，符号
// 不稳定——调用方比较系数时必须容忍整体符号翻转。
template <typename PointT>
int CloudProcessorImpl<PointT>::fitQuadricSurface(const CloudConstPtr& src, double threshold,
                                                  std::vector<float>& coeffs,
                                                  std::vector<int>& inlierIdx)
{
    coeffs.clear();
    inlierIdx.clear();
    // 非有限点剔除 + 原始行号映射（同 fitEllipsoidRansac 口径）
    CloudPtr clean(new pcl::PointCloud<PointT>);
    std::vector<int> global;
    clean->reserve(src->size());
    global.reserve(src->size());
    for (size_t i = 0; i < src->size(); ++i) {
        const PointT& pt = (*src)[i];
        if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
            clean->push_back(pt);
            global.push_back((int)i);
        }
    }
    if (clean->size() < 9)
        return ALGO_ERR_EMPTY;   // 10 系数最小样本 9 点
    const int n = (int)clean->size();

    // 设计行（系数含 2 的约定）：[x², y², z², 2yz, 2zx, 2xy, 2x, 2y, 2z, 1]
    auto designRow = [](const PointT& pt) {
        const double x = pt.x, y = pt.y, z = pt.z;
        Eigen::Matrix<double, 1, 10> row;
        row << x * x, y * y, z * z,
               2.0 * y * z, 2.0 * z * x, 2.0 * x * y,
               2.0 * x, 2.0 * y, 2.0 * z, 1.0;
        return row;
    };

    // 10 系数齐次系统求解（同 fitEllipsoidRansac）：V.col(9) 为单位零空间方向
    auto solveQuadric = [](const Eigen::MatrixXd& rows,
                           Eigen::Matrix<double, 10, 1>& q) -> bool {
        if (rows.rows() < 9 || rows.cols() != 10)
            return false;
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(rows, Eigen::ComputeFullV);
        const Eigen::VectorXd& sv = svd.singularValues();
        if (sv.size() < 9 || !(sv[0] > 0.0))
            return false;
        if (!(sv[8] >= 1e-10 * sv[0]))
            return false;   // 零空间维数 >= 2：解不唯一
        q = svd.matrixV().col(9);
        const double qn = q.norm();
        if (!(qn > 1e-12))
            return false;
        q /= qn;
        return q.allFinite();
    };

    // Sampson 一阶近似距离：|F|/‖∇F‖（θ 已归一 → 对整体缩放不变）
    Eigen::Matrix3d M;
    Eigen::Vector3d pv;
    double d = 0.0;
    auto unpack = [&](const Eigen::Matrix<double, 10, 1>& th) {
        M << th[0], th[5], th[4],
             th[5], th[1], th[3],
             th[4], th[3], th[2];
        pv << th[6], th[7], th[8];
        d = th[9];
    };
    auto sampson = [&](const Eigen::Vector3d& p) -> double {
        const Eigen::Vector3d gx = M * p + pv;
        const double gn = 2.0 * gx.norm();
        if (!(gn > 1e-12))
            return std::numeric_limits<double>::quiet_NaN();   // 梯度退化：不计内点
        const double fv = p.dot(gx) + d;
        return std::fabs(fv) / gn;
    };

    // 采样组数 = min(2000, C(n,9))（同 fitEllipsoidRansac 封顶策略）
    long long trials = 2000;
    if (n < 14) {
        long long cn9 = 1;
        for (long long kk = 1; kk <= 9; ++kk)
            cn9 = cn9 * (n - 9 + kk) / kk;
        if (cn9 < trials)
            trials = cn9;
    }

    std::mt19937 rng(20261210u);   // 固定种子（1.12.0 批次种子，结果可复现）
    std::uniform_int_distribution<int> pick(0, n - 1);

    long long bestCnt = -1;
    Eigen::Matrix<double, 10, 1> bestTheta = Eigen::Matrix<double, 10, 1>::Zero();
    for (long long t = 0; t < trials; ++t) {
        int s9[9];
        bool sampled = true;
        for (int k = 0; k < 9 && sampled; ++k) {
            bool uniq = false;
            for (int r = 0; r < 64 && !uniq; ++r) {
                const int v = pick(rng);
                uniq = true;
                for (int j = 0; j < k; ++j) {
                    if (s9[j] == v) {
                        uniq = false;
                        break;
                    }
                }
                if (uniq)
                    s9[k] = v;
            }
            if (!uniq)
                sampled = false;
        }
        if (!sampled)
            continue;
        Eigen::MatrixXd A(9, 10);
        for (int r = 0; r < 9; ++r)
            A.row(r) = designRow((*clean)[(size_t)s9[r]]);
        Eigen::Matrix<double, 10, 1> th;
        if (!solveQuadric(A, th))
            continue;
        unpack(th);
        long long cnt = 0;
        for (int i = 0; i < n; ++i) {
            const Eigen::Vector3d p((*clean)[(size_t)i].x, (*clean)[(size_t)i].y,
                                    (*clean)[(size_t)i].z);
            const double dist = sampson(p);
            if (std::isfinite(dist) && dist <= threshold)
                ++cnt;
        }
        if (cnt > bestCnt) {   // 平局保持先到（确定序）
            bestCnt = cnt;
            bestTheta = th;
        }
    }
    if (bestCnt < 9)
        return ALGO_ERR_EMPTY;   // 全部候选退化（样本点自身残差恒 0，正常 cnt >= 9）

    // 阶段 2：内点代数最小二乘再解 + 重算内点（两轮；退化/内点减少 → 沿用上一轮）
    auto collectInliers = [&](const Eigen::Matrix<double, 10, 1>& th,
                              std::vector<int>& outIdx) {
        unpack(th);
        for (int i = 0; i < n; ++i) {
            const Eigen::Vector3d p((*clean)[(size_t)i].x, (*clean)[(size_t)i].y,
                                    (*clean)[(size_t)i].z);
            const double dist = sampson(p);
            if (std::isfinite(dist) && dist <= threshold)
                outIdx.push_back(i);
        }
    };
    Eigen::Matrix<double, 10, 1> theta = bestTheta;
    std::vector<int> inl;
    collectInliers(theta, inl);
    for (int round = 0; round < 2 && (int)inl.size() >= 9; ++round) {
        Eigen::MatrixXd A((Eigen::Index)inl.size(), 10);
        for (size_t r = 0; r < inl.size(); ++r)
            A.row((Eigen::Index)r) = designRow((*clean)[(size_t)inl[r]]);
        Eigen::Matrix<double, 10, 1> th2;
        if (!solveQuadric(A, th2))
            break;   // 精化退化（内点共面等）→ 沿用上一轮
        std::vector<int> inl2;
        collectInliers(th2, inl2);
        if ((int)inl2.size() < (int)inl.size())
            break;   // 精化后内点减少 → 沿用上一轮
        theta = th2;
        inl = std::move(inl2);
    }
    if ((int)inl.size() < 9)
        return ALGO_ERR_EMPTY;

    coeffs.assign(10, 0.0f);
    for (int i = 0; i < 10; ++i)
        coeffs[(size_t)i] = (float)theta[i];

    inlierIdx.reserve(inl.size());
    for (int i : inl)
        inlierIdx.push_back(global[(size_t)i]);   // clean 行 → 原始行号
    return ALGO_OK;
}

// 只显式实例化本 TU 新增的成员；其余成员的实例化留在 CloudProcessor.cpp。
template int CloudProcessorImpl<pcl::PointXYZ>::fitPlaneConstrained(
    const CloudConstPtr&, bool, double, std::vector<float>&, std::vector<int>&);
template int CloudProcessorImpl<pcl::PointXYZI>::fitPlaneConstrained(
    const CloudConstPtr&, bool, double, std::vector<float>&, std::vector<int>&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::fitPlaneConstrained(
    const CloudConstPtr&, bool, double, std::vector<float>&, std::vector<int>&);

template int CloudProcessorImpl<pcl::PointXYZ>::fitStickRansac(
    const CloudConstPtr&, double, std::vector<float>&, std::vector<int>&);
template int CloudProcessorImpl<pcl::PointXYZI>::fitStickRansac(
    const CloudConstPtr&, double, std::vector<float>&, std::vector<int>&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::fitStickRansac(
    const CloudConstPtr&, double, std::vector<float>&, std::vector<int>&);

template int CloudProcessorImpl<pcl::PointXYZ>::fitEllipsoidRansac(
    const CloudConstPtr&, double, std::vector<float>&, std::vector<int>&);
template int CloudProcessorImpl<pcl::PointXYZI>::fitEllipsoidRansac(
    const CloudConstPtr&, double, std::vector<float>&, std::vector<int>&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::fitEllipsoidRansac(
    const CloudConstPtr&, double, std::vector<float>&, std::vector<int>&);

template int CloudProcessorImpl<pcl::PointXYZ>::fitQuadricSurface(
    const CloudConstPtr&, double, std::vector<float>&, std::vector<int>&);
template int CloudProcessorImpl<pcl::PointXYZI>::fitQuadricSurface(
    const CloudConstPtr&, double, std::vector<float>&, std::vector<int>&);
template int CloudProcessorImpl<pcl::PointXYZRGB>::fitQuadricSurface(
    const CloudConstPtr&, double, std::vector<float>&, std::vector<int>&);

} // namespace shapely
