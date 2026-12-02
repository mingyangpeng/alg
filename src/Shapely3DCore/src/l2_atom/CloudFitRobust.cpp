// [L2 原子 / G5 新增] CloudFit 的稳健拟合实现载体。
// fitPlaneRobust：回调式平面问题交给 MathOptim::robustFit（LTS / MAD_TRIM / MM）。
// fitCircle3DRobust：稳健主平面 + 平面内 Kåsa 圆拟合 + MAD 修剪（仅 Core 侧）。
// 成员声明在 CloudProcessorImpl.h；本 TU 只显式实例化新增成员。
#include "CloudProcessorImpl.h"
#include "AlgoTypes.h"
#include "FitUtil.h"

#include "MathCore/MathCore.h"
#include "MathOptim/MathOptim.h"

#include <cmath>
#include <vector>

namespace shapely {
namespace {

// 回调上下文：把平面写成"因变量 = b0·u + b1·v + b2"。
// 因变量取三轴中方差最小者（≈ 平面法向轴），避免竖直平面在 z=f(x,y) 下退化。
// 所有回调为无状态静态函数，上下文经 user 传入（R6）。
struct PlaneProblem {
    std::vector<double> u;
    std::vector<double> v;
    std::vector<double> w;

    static void residuals(const double* beta, double* out, void* user)
    {
        const PlaneProblem* p = static_cast<const PlaneProblem*>(user);
        for (size_t i = 0; i < p->w.size(); ++i)
            out[i] = p->w[i] - (beta[0] * p->u[i] + beta[1] * p->v[i] + beta[2]);
    }

    static void residualsOnSubset(const double* beta, const int* subset, int count,
                                  double* out, void* user)
    {
        const PlaneProblem* p = static_cast<const PlaneProblem*>(user);
        for (int i = 0; i < count; ++i) {
            const size_t k = (size_t)subset[i];
            out[i] = p->w[k] - (beta[0] * p->u[k] + beta[1] * p->v[k] + beta[2]);
        }
    }

    static bool initialEstimate(const int* subset, int count, double* beta, void* user)
    {
        if (count < 3)
            return false;
        const PlaneProblem* p = static_cast<const PlaneProblem*>(user);
        // 用全部 count 个点的最小二乘初值，而不是只取前 3 个点。
        // MathOptim 的小样本尺度用 initCount=p+1=4 抽样：仅取前 3 点时，
        // 若其中含外点或近似共线，3x3 直接求解失败并令整个 ltsSearch 报
        // ALGO_ERR_PARAM；4 点法方程对外点更稳健且与其他模块口径一致。
        double m[3][3] = { { 0.0 } };
        double rhs[3] = { 0.0 };
        for (int i = 0; i < count; ++i) {
            const size_t k = (size_t)subset[i];
            const double row[3] = { p->u[k], p->v[k], 1.0 };
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c)
                    m[r][c] += row[r] * row[c];
                rhs[r] += row[r] * p->w[k];
            }
        }
        return detail::solve3x3(m, rhs, beta);
    }

    static bool solveWeighted(const double* weights, double* beta, void* user)
    {
        const PlaneProblem* p = static_cast<const PlaneProblem*>(user);
        double m[3][3] = { { 0.0 } };
        double rhs[3] = { 0.0 };
        for (size_t i = 0; i < p->w.size(); ++i) {
            const double wt = weights[i];
            if (wt == 0.0)
                continue;
            const double row[3] = { p->u[i], p->v[i], 1.0 };
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c)
                    m[r][c] += wt * row[r] * row[c];
                rhs[r] += wt * row[r] * p->w[i];
            }
        }
        return detail::solve3x3(m, rhs, beta);
    }

    mathoptim::Problem problem() const
    {
        mathoptim::Problem pr;
        pr.p = 3;
        pr.n = (int)w.size();
        pr.residuals = &PlaneProblem::residuals;
        pr.residualsOnSubset = &PlaneProblem::residualsOnSubset;
        pr.initialEstimate = &PlaneProblem::initialEstimate;
        pr.solveWeighted = &PlaneProblem::solveWeighted;
        pr.user = const_cast<PlaneProblem*>(this);
        return pr;
    }
};

// 与 CloudProcessor.cpp::fitInputClean 同语义的局部副本（跨 TU 不共享匿名命名空间）：
// 剔除非有限点并保留 global 映射，out_clean[j] 对应原始 src 行 global[j]。
template <typename PointT>
bool localClean(const typename CloudProcessorImpl<PointT>::CloudConstPtr& src,
                typename CloudProcessorImpl<PointT>::CloudPtr& out_clean,
                std::vector<int>& out_global)
{
    out_global.clear();
    if (!src || src->empty())
        return false;
    out_global.reserve(src->size());
    for (size_t i = 0; i < src->size(); ++i) {
        const PointT& p = (*src)[i];
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
            out_global.push_back((int)i);
    }
    if (out_global.size() < 3)
        return false;
    out_clean = CloudProcessorImpl<PointT>::extractByIndices(src, out_global);
    return out_clean && !out_clean->empty();
}

inline void cross3(const double a[3], const double b[3], double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

} // namespace

// ---------------------------------------------------------------------------
// fitPlaneRobust
// ---------------------------------------------------------------------------
template <typename PointT>
bool CloudProcessorImpl<PointT>::fitPlaneRobust(const CloudConstPtr& src, RobustPlaneMethod method,
                                               double threshold, int max_iter,
                                               std::vector<float>& out_coeffs,
                                               std::vector<int>& out_inliers)
{
    out_coeffs.clear();
    out_inliers.clear();
    if (!src || src->size() < 3)
        return false;

    CloudPtr clean;
    std::vector<int> global;
    if (!localClean<PointT>(src, clean, global))
        return false;

    // 选方差最小的轴作为因变量：平面对该轴的斜率良态（竖直平面也能拟合）。
    const size_t n = clean->size();
    double s[3] = { 0.0, 0.0, 0.0 };
    double ss[3] = { 0.0, 0.0, 0.0 };
    for (size_t i = 0; i < n; ++i) {
        const PointT& p = (*clean)[i];
        const double xyz[3] = { (double)p.x, (double)p.y, (double)p.z };
        for (int k = 0; k < 3; ++k) {
            s[k] += xyz[k];
            ss[k] += xyz[k] * xyz[k];
        }
    }
    double var[3];
    for (int k = 0; k < 3; ++k) {
        const double mu = s[k] / (double)n;
        var[k] = ss[k] / (double)n - mu * mu;
        if (!(var[k] >= 0.0))
            var[k] = 0.0;
    }
    const int dep = (var[0] <= var[1] && var[0] <= var[2])
                        ? 0 : ((var[1] <= var[2]) ? 1 : 2);

    PlaneProblem prob;
    prob.u.reserve(n);
    prob.v.reserve(n);
    prob.w.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const PointT& p = (*clean)[i];
        const double xyz[3] = { (double)p.x, (double)p.y, (double)p.z };
        if (dep == 0) {
            prob.u.push_back(xyz[1]); prob.v.push_back(xyz[2]); prob.w.push_back(xyz[0]);
        } else if (dep == 1) {
            prob.u.push_back(xyz[0]); prob.v.push_back(xyz[2]); prob.w.push_back(xyz[1]);
        } else {
            prob.u.push_back(xyz[0]); prob.v.push_back(xyz[1]); prob.w.push_back(xyz[2]);
        }
    }

    mathoptim::Options opt;
    opt.method = (method == RobustPlaneMethod::LTS) ? mathoptim::MO_LTS
               : (method == RobustPlaneMethod::MAD_TRIM) ? mathoptim::MO_MAD_TRIM
                                                         : mathoptim::MO_MM;
    opt.backend = ALGO_BACKEND_CPU;
    opt.threshold = threshold;   // ==0 时 MathOptim 取 3×scale（R-ALG1）
    // max_iter：LTS/MAD_TRIM/MM 受 §5.2 固定上限约束；>0 暂不覆盖契约上限。
    (void)max_iter;

    mathoptim::Result result;
    if (mathoptim::robustFit(prob.problem(), opt, result) != ALGO_OK || result.beta.size() != 3)
        return false;

    // 3 参数模型 → 平面 [a,b,c,d]（|n|=1，布局同 fitPlane / method 0）。
    double a = 0.0, b = 0.0, c = 0.0, d = 0.0;
    if (dep == 2) {
        a = result.beta[0]; b = result.beta[1]; c = -1.0; d = result.beta[2];
    } else if (dep == 0) {
        a = -1.0; b = result.beta[0]; c = result.beta[1]; d = result.beta[2];
    } else {
        a = result.beta[0]; b = -1.0; c = result.beta[1]; d = result.beta[2];
    }
    const double nn = std::sqrt(a * a + b * b + c * c);
    if (!(nn > 0.0) || !std::isfinite(nn))
        return false;
    a /= nn; b /= nn; c /= nn; d /= nn;
    out_coeffs.push_back((float)a);
    out_coeffs.push_back((float)b);
    out_coeffs.push_back((float)c);
    out_coeffs.push_back((float)d);

    if (result.inlierMask.size() != n)
        return false;
    out_inliers.reserve(n);
    for (size_t j = 0; j < n; ++j)
        if (result.inlierMask[j])
            out_inliers.push_back(global[j]);
    return !out_inliers.empty();
}

// ---------------------------------------------------------------------------
// fitCircle3DRobust
// ---------------------------------------------------------------------------
template <typename PointT>
bool CloudProcessorImpl<PointT>::fitCircle3DRobust(const CloudConstPtr& src,
                                                   RobustPlaneMethod plane_method,
                                                   double threshold, Point3d& out_center,
                                                   float out_normal[3], double& out_radius,
                                                   std::vector<int>& out_inliers,
                                                   double& out_rms)
{
    out_center = Point3d();
    out_inliers.clear();
    out_radius = 0.0;
    out_rms = 0.0;
    if (out_normal) {
        out_normal[0] = out_normal[1] = out_normal[2] = 0.f;
    }
    if (!src || src->size() < 3)
        return false;

    CloudPtr clean;
    std::vector<int> global;
    if (!localClean<PointT>(src, clean, global))
        return false;

    std::vector<float> coeffs;
    std::vector<int> planeInliers;
    if (!fitPlaneRobust(clean, plane_method, threshold, 0, coeffs, planeInliers) ||
        planeInliers.size() < 3 || coeffs.size() < 4)
        return false;

    // 平面正交基：u ⊥ n，v = n × u；投影 q = p − (n·p+d)·n。
    const double n[3] = { (double)coeffs[0], (double)coeffs[1], (double)coeffs[2] };
    const double d0 = (double)coeffs[3];
    const double axX[3] = { 1.0, 0.0, 0.0 };
    const double axY[3] = { 0.0, 1.0, 0.0 };
    const double* aux = (std::fabs(n[0]) < 0.9) ? axX : axY;
    double u[3];
    cross3(n, aux, u);
    const double un = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
    if (!(un > 0.0))
        return false;
    u[0] /= un; u[1] /= un; u[2] /= un;
    double v[3];
    cross3(n, u, v);

    std::vector<double> xy;
    xy.reserve(planeInliers.size() * 2);
    for (int idx : planeInliers) {
        const PointT& p = (*clean)[(size_t)idx];
        const double px = (double)p.x, py = (double)p.y, pz = (double)p.z;
        const double dist = n[0] * px + n[1] * py + n[2] * pz + d0;
        const double qx = px - dist * n[0];
        const double qy = py - dist * n[1];
        const double qz = pz - dist * n[2];
        xy.push_back(u[0] * qx + u[1] * qy + u[2] * qz);
        xy.push_back(v[0] * qx + v[1] * qy + v[2] * qz);
    }

    // 平面内 Kåsa 圆拟合 + 双侧 MAD 修剪重拟合（最多 5 轮，口径同 tools/CircleFit）。
    double cu = 0.0, cv = 0.0, r = 0.0, rms = 0.0;
    std::vector<size_t> idx(planeInliers.size());
    for (size_t i = 0; i < idx.size(); ++i)
        idx[i] = i;
    for (int it = 0; it < 5; ++it) {
        std::vector<double> sub;
        sub.reserve(idx.size() * 2);
        for (size_t k : idx) {
            sub.push_back(xy[k * 2]);
            sub.push_back(xy[k * 2 + 1]);
        }
        if (!detail::fitCircle2D(sub, cu, cv, r, rms))
            return false;
        std::vector<double> resid(idx.size());
        for (size_t k = 0; k < idx.size(); ++k) {
            const double dx = sub[k * 2] - cu, dy = sub[k * 2 + 1] - cv;
            resid[k] = std::sqrt(dx * dx + dy * dy) - r;
        }
        const double med = mathcore::median(resid.data(), resid.size());
        const double mad = mathcore::mad(resid.data(), resid.size(), &med);
        const double hi = med + 3.0 * mad + 1e-12;
        const double lo = med - 3.0 * mad - 1e-12;
        std::vector<size_t> keep;
        keep.reserve(idx.size());
        for (size_t k = 0; k < idx.size(); ++k)
            if (resid[k] >= lo && resid[k] <= hi)
                keep.push_back(idx[k]);
        if (keep.size() < 3)
            break;
        const bool converged = keep.size() == idx.size();
        idx = keep;
        if (converged)
            break;
    }
    {
        std::vector<double> sub;
        sub.reserve(idx.size() * 2);
        for (size_t k : idx) {
            sub.push_back(xy[k * 2]);
            sub.push_back(xy[k * 2 + 1]);
        }
        if (!detail::fitCircle2D(sub, cu, cv, r, rms))
            return false;
    }

    // 回投 3D：圆心在平面上（n·center + d0 = 0）。
    const double cx = cu * u[0] + cv * v[0] - d0 * n[0];
    const double cy = cu * u[1] + cv * v[1] - d0 * n[1];
    const double cz = cu * u[2] + cv * v[2] - d0 * n[2];
    out_center = Point3d{ cx, cy, cz };
    if (out_normal) {
        out_normal[0] = (float)n[0];
        out_normal[1] = (float)n[1];
        out_normal[2] = (float)n[2];
    }
    out_radius = r;

    double ss = 0.0;
    for (size_t k = 0; k < planeInliers.size(); ++k) {
        const double du = xy[k * 2] - cu, dv = xy[k * 2 + 1] - cv;
        const double res = std::fabs(std::sqrt(du * du + dv * dv) - r);
        if (res <= threshold) {
            out_inliers.push_back(global[(size_t)planeInliers[k]]);
            ss += res * res;
        }
    }
    if (out_inliers.size() < 3)
        return false;
    out_rms = std::sqrt(ss / (double)out_inliers.size());
    return true;
}

// 只显式实例化本 TU 新增的两个成员；其余成员的实例化留在 CloudProcessor.cpp。
template bool CloudProcessorImpl<pcl::PointXYZ>::fitPlaneRobust(
    const CloudConstPtr&, RobustPlaneMethod, double, int, std::vector<float>&, std::vector<int>&);
template bool CloudProcessorImpl<pcl::PointXYZI>::fitPlaneRobust(
    const CloudConstPtr&, RobustPlaneMethod, double, int, std::vector<float>&, std::vector<int>&);
template bool CloudProcessorImpl<pcl::PointXYZRGB>::fitPlaneRobust(
    const CloudConstPtr&, RobustPlaneMethod, double, int, std::vector<float>&, std::vector<int>&);

template bool CloudProcessorImpl<pcl::PointXYZ>::fitCircle3DRobust(
    const CloudConstPtr&, RobustPlaneMethod, double, Point3d&, float[3], double&,
    std::vector<int>&, double&);
template bool CloudProcessorImpl<pcl::PointXYZI>::fitCircle3DRobust(
    const CloudConstPtr&, RobustPlaneMethod, double, Point3d&, float[3], double&,
    std::vector<int>&, double&);
template bool CloudProcessorImpl<pcl::PointXYZRGB>::fitCircle3DRobust(
    const CloudConstPtr&, RobustPlaneMethod, double, Point3d&, float[3], double&,
    std::vector<int>&, double&);

} // namespace shapely
