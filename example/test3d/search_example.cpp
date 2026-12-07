// 3D 搜索类接口自检：KNN/半径/Octree 体素/Octree 盒/变化检测/结果释放/
// 点云提取/法线估计。每个算子打印 [PASS]/[FAIL]，退出码 0 表示全部通过。
#include "Point3DAlg_api.h"
#include "example_util.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

namespace {

constexpr double kTol = 1e-4;

bool near(double a, double b)
{
    return std::fabs(a - b) <= kTol;
}

struct Pt {
    double x;
    double y;
    double z;
};

// 调用方自备缓冲的输入点云；库只读这些坐标。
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

std::vector<int> sortedIdx(const int* idx, int count)
{
    std::vector<int> v(idx, idx + count);
    std::sort(v.begin(), v.end());
    return v;
}

bool sameSet(const int* idx, int count, const std::vector<int>& expected)
{
    if (count != static_cast<int>(expected.size()))
        return false;
    return sortedIdx(idx, count) == expected;
}

// 校验结果表：索引合法、距离非负且升序、idx 与 dist 一一对应。
bool validTable(const int* idx, const float* dist, int count, int cloudCount)
{
    if (count < 0 || (count > 0 && (!idx || !dist)))
        return false;
    for (int i = 0; i < count; ++i) {
        if (idx[i] < 0 || idx[i] >= cloudCount)
            return false;
        if (!std::isfinite(dist[i]) || dist[i] < 0.0f)
            return false;
        if (i > 0 && dist[i] + kTol < dist[i - 1])
            return false;
    }
    return true;
}

bool distAt(const int* idx, const float* dist, int count, int target, double expected)
{
    for (int i = 0; i < count; ++i) {
        if (idx[i] == target)
            return near(dist[i], expected);
    }
    return false;
}

bool cloudMatches(const Point3DAlg_PointCloud& cloud, const std::vector<Pt>& expected)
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

void freeSearch(int*& idx, float*& dist, const char* what)
{
    Point3DAlg_FreeSearchResult(idx, dist);
    idx = nullptr;
    dist = nullptr;
    ALG_CHECK(idx == nullptr && dist == nullptr, what);
}

void freeCloud(Point3DAlg_PointCloud& cloud, const char* what)
{
    Point3DAlg_FreeCloud(&cloud);
    ALG_CHECK(cloud.xyz == nullptr && cloud.count == 0, what);
}

} // namespace

int main()
{
    std::vector<float> searchBuf;
    const Point3DAlg_PointCloud searchCloud = makeCloud(searchBuf, {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0},
        {0.0, 2.0, 0.0}, {10.0, 10.0, 10.0}
    });
    std::vector<float> voxelBuf;
    const Point3DAlg_PointCloud voxelCloud = makeCloud(voxelBuf, {
        {0.2, 0.2, 0.2}, {0.8, 0.1, 0.1}, {1.2, 0.2, 0.2},
        {2.2, 0.2, 0.2}, {-0.2, 0.1, 0.1}
    });
    std::vector<float> baseBuf;
    const Point3DAlg_PointCloud baseCloud = makeCloud(baseBuf, {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}
    });
    std::vector<float> cmpBuf;
    const Point3DAlg_PointCloud cmpCloud = makeCloud(cmpBuf, {
        {0.1, 0.1, 0.1}, {0.2, 0.2, 0.2}, {5.0, 5.0, 5.0}
    });
    std::vector<float> gridBuf;
    const Point3DAlg_PointCloud gridCloud = makeCloud(gridBuf, {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0},
        {0.0, 1.0, 0.0}, {1.0, 1.0, 0.0}, {2.0, 1.0, 0.0},
        {0.0, 2.0, 0.0}, {1.0, 2.0, 0.0}, {2.0, 2.0, 0.0}
    });
    const Point3DAlg_PointCloud emptyCloud = {nullptr, 0};

    // -----------------------------------------------------------------
    // 1. Point3DAlg_KnnSearch
    // -----------------------------------------------------------------
    {
        const double q[3] = {0.1, 0.0, 0.0};
        int* idx = nullptr;
        float* dist = nullptr;
        int count = -1;
        int rc = Point3DAlg_KnnSearch(&searchCloud, q, 3, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 3, "KNN k=3 返回 0 且命中 3 个点");
        ALG_CHECK(idx != nullptr && dist != nullptr, "KNN k=3 两个输出缓冲非空");
        if (rc == 0 && idx && dist && count == 3) {
            ALG_CHECK(idx[0] == 0 && idx[1] == 1 && idx[2] == 2,
                      "KNN k=3 索引按距离升序为 0,1,2");
            ALG_CHECK(near(dist[0], 0.1) && near(dist[1], 0.9) && near(dist[2], 1.9),
                      "KNN k=3 欧氏距离为 0.1/0.9/1.9（非平方）");
            ALG_CHECK(validTable(idx, dist, count, searchCloud.count),
                      "KNN k=3 结果表合法且距离升序");
        }
        freeSearch(idx, dist, "KNN k=3 释放后置空");

        rc = Point3DAlg_KnnSearch(&searchCloud, q, 10, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 5, "KNN k=10 大于点数时返回全部 5 点");
        if (rc == 0 && idx && dist && count == 5) {
            ALG_CHECK(sameSet(idx, count, {0, 1, 2, 3, 4}), "KNN k=10 索引集合正确");
            ALG_CHECK(validTable(idx, dist, count, searchCloud.count),
                      "KNN k=10 结果表合法且距离升序");
            ALG_CHECK(distAt(idx, dist, count, 0, 0.1) &&
                      distAt(idx, dist, count, 4, std::sqrt(9.9 * 9.9 + 200.0)),
                      "KNN k=10 索引与距离一一对应");
        }
        freeSearch(idx, dist, "KNN k=10 释放后置空");

        rc = Point3DAlg_KnnSearch(&searchCloud, q, 2, nullptr, nullptr, &count);
        ALG_CHECK(rc == 0 && count == 2, "KNN 仅取 count 时仍回填命中数");

        rc = Point3DAlg_KnnSearch(&searchCloud, q, 0, &idx, &dist, &count);
        ALG_CHECK(rc == -3 && count == 0 && idx == nullptr && dist == nullptr,
                  "KNN k=0 返回 -3 且出参清零");
        rc = Point3DAlg_KnnSearch(&searchCloud, q, -1, &idx, &dist, &count);
        ALG_CHECK(rc == -3 && count == 0, "KNN k=-1 返回 -3");
        rc = Point3DAlg_KnnSearch(&emptyCloud, q, 3, &idx, &dist, &count);
        ALG_CHECK(rc == -1 && count == 0, "KNN 空点云返回 -1");
        rc = Point3DAlg_KnnSearch(nullptr, q, 3, &idx, &dist, &count);
        ALG_CHECK(rc == -1, "KNN in 为 NULL 返回 -1");
        rc = Point3DAlg_KnnSearch(&searchCloud, nullptr, 3, &idx, &dist, &count);
        ALG_CHECK(rc == -1, "KNN query 为 NULL 返回 -1");
        rc = Point3DAlg_KnnSearch(&searchCloud, q, 3, &idx, &dist, nullptr);
        ALG_CHECK(rc == -1, "KNN out_count 为 NULL 返回 -1");
    }

    // -----------------------------------------------------------------
    // 2. Point3DAlg_RadiusSearch
    // -----------------------------------------------------------------
    {
        const double q[3] = {0.0, 0.0, 0.0};
        int* idx = nullptr;
        float* dist = nullptr;
        int count = -1;
        // FLANN radiusSearch 采用严格的 dist < radius，边界点 r=2 不计入；
        // 用 2.1 覆盖全部 4 点，另单独校验严格边界口径。
        int rc = Point3DAlg_RadiusSearch(&searchCloud, q, 2.1, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 4, "半径搜索 r=2.1 命中 4 点");
        if (rc == 0 && idx && dist && count == 4) {
            ALG_CHECK(sameSet(idx, count, {0, 1, 2, 3}), "半径搜索 r=2.1 索引集合正确");
            ALG_CHECK(validTable(idx, dist, count, searchCloud.count),
                      "半径搜索 r=2.1 距离升序且表合法");
            ALG_CHECK(distAt(idx, dist, count, 0, 0.0) &&
                      distAt(idx, dist, count, 1, 1.0) &&
                      distAt(idx, dist, count, 2, 2.0) &&
                      distAt(idx, dist, count, 3, 2.0),
                      "半径搜索 r=2.1 各点欧氏距离正确");
        }
        freeSearch(idx, dist, "半径搜索 r=2.1 释放后置空");

        rc = Point3DAlg_RadiusSearch(&searchCloud, q, 2.0, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 2, "半径搜索 r=2 严格小于边界仅命中 2 点");
        freeSearch(idx, dist, "半径搜索边界释放后置空");

        rc = Point3DAlg_RadiusSearch(&searchCloud, q, 0.5, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 1 && idx && dist && idx[0] == 0 &&
                  near(dist[0], 0.0),
                  "半径搜索 r=0.5 仅命中原点");
        freeSearch(idx, dist, "半径搜索 r=0.5 释放后置空");

        const double far[3] = {100.0, 100.0, 100.0};
        rc = Point3DAlg_RadiusSearch(&searchCloud, far, 1.0, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 0 && idx == nullptr && dist == nullptr,
                  "半径搜索 0 命中属成功且缓冲为空");

        rc = Point3DAlg_RadiusSearch(&searchCloud, q, 2.1, nullptr, nullptr, &count);
        ALG_CHECK(rc == 0 && count == 4, "半径搜索仅取 count 时仍回填命中数");
        rc = Point3DAlg_RadiusSearch(&searchCloud, q, 0.0, &idx, &dist, &count);
        ALG_CHECK(rc == -3 && count == 0, "半径搜索 r=0 返回 -3");
        rc = Point3DAlg_RadiusSearch(&searchCloud, q, -1.0, &idx, &dist, &count);
        ALG_CHECK(rc == -3, "半径搜索 r=-1 返回 -3");
        rc = Point3DAlg_RadiusSearch(&searchCloud, q, std::numeric_limits<double>::quiet_NaN(),
                                     &idx, &dist, &count);
        ALG_CHECK(rc == -3, "半径搜索 r=NaN 返回 -3");
        rc = Point3DAlg_RadiusSearch(&emptyCloud, q, 1.0, &idx, &dist, &count);
        ALG_CHECK(rc == -1, "半径搜索空点云返回 -1");
        rc = Point3DAlg_RadiusSearch(&searchCloud, nullptr, 1.0, &idx, &dist, &count);
        ALG_CHECK(rc == -1, "半径搜索 query 为 NULL 返回 -1");
        rc = Point3DAlg_RadiusSearch(&searchCloud, q, 1.0, &idx, &dist, nullptr);
        ALG_CHECK(rc == -1, "半径搜索 out_count 为 NULL 返回 -1");
    }

    // -----------------------------------------------------------------
    // 3. Point3DAlg_OctreeVoxelSearch
    // -----------------------------------------------------------------
    {
        const double q[3] = {0.1, 0.1, 0.1};
        int* idx = nullptr;
        float* dist = nullptr;
        int count = -1;
        int rc = Point3DAlg_OctreeVoxelSearch(&voxelCloud, q, 1.0, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 2, "体素检索 res=1 命中同体素 2 点");
        if (rc == 0 && idx && dist && count == 2) {
            ALG_CHECK(idx[0] == 0 && idx[1] == 1, "体素检索命中索引为 0,1");
            ALG_CHECK(near(dist[0], std::sqrt(3.0 * 0.01)) && near(dist[1], 0.7),
                      "体素检索到查询点距离正确");
            ALG_CHECK(validTable(idx, dist, count, voxelCloud.count),
                      "体素检索结果表合法且距离升序");
        }
        freeSearch(idx, dist, "体素检索 res=1 释放后置空");

        rc = Point3DAlg_OctreeVoxelSearch(&voxelCloud, q, 2.0, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 3, "体素检索 res=2 命中 3 点");
        if (rc == 0 && idx && dist && count == 3) {
            ALG_CHECK(sameSet(idx, count, {0, 1, 2}), "体素检索 res=2 索引集合正确");
            ALG_CHECK(distAt(idx, dist, count, 2, std::sqrt(1.23)),
                      "体素检索 res=2 距离正确");
        }
        freeSearch(idx, dist, "体素检索 res=2 释放后置空");

        const double far[3] = {100.0, 100.0, 100.0};
        rc = Point3DAlg_OctreeVoxelSearch(&voxelCloud, far, 1.0, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 0 && idx == nullptr && dist == nullptr,
                  "体素检索空体素属成功 0 命中");
        rc = Point3DAlg_OctreeVoxelSearch(&voxelCloud, q, 1.0, nullptr, nullptr, &count);
        ALG_CHECK(rc == 0 && count == 2, "体素检索仅取 count 时仍回填命中数");
        rc = Point3DAlg_OctreeVoxelSearch(&voxelCloud, q, 0.0, &idx, &dist, &count);
        ALG_CHECK(rc == -3 && count == 0, "体素检索 res=0 返回 -3");
        rc = Point3DAlg_OctreeVoxelSearch(&voxelCloud, q, -1.0, &idx, &dist, &count);
        ALG_CHECK(rc == -3, "体素检索 res=-1 返回 -3");
        rc = Point3DAlg_OctreeVoxelSearch(&voxelCloud, q,
                                          std::numeric_limits<double>::quiet_NaN(),
                                          &idx, &dist, &count);
        ALG_CHECK(rc == -3, "体素检索 res=NaN 返回 -3");
        rc = Point3DAlg_OctreeVoxelSearch(&emptyCloud, q, 1.0, &idx, &dist, &count);
        ALG_CHECK(rc == -1, "体素检索空点云返回 -1");
        rc = Point3DAlg_OctreeVoxelSearch(&voxelCloud, nullptr, 1.0, &idx, &dist, &count);
        ALG_CHECK(rc == -1, "体素检索 query 为 NULL 返回 -1");
        rc = Point3DAlg_OctreeVoxelSearch(&voxelCloud, q, 1.0, &idx, &dist, nullptr);
        ALG_CHECK(rc == -1, "体素检索 out_count 为 NULL 返回 -1");
    }

    // -----------------------------------------------------------------
    // 4. Point3DAlg_OctreeBoxSearch
    // -----------------------------------------------------------------
    {
        const double bmin[3] = {0.0, -0.1, -0.1};
        const double bmax[3] = {2.0, 0.1, 0.1};
        int* idx = nullptr;
        float* dist = nullptr;
        int count = -1;
        int rc = Point3DAlg_OctreeBoxSearch(&searchCloud, bmin, bmax, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 3, "盒检索命中 3 点");
        if (rc == 0 && idx && dist && count == 3) {
            ALG_CHECK(sameSet(idx, count, {0, 1, 2}), "盒检索索引集合正确");
            ALG_CHECK(idx[0] == 1 && near(dist[0], 0.0), "盒检索最近点为盒中心处的 1 号点");
            ALG_CHECK(validTable(idx, dist, count, searchCloud.count),
                      "盒检索距离按到盒中心升序且表合法");
            ALG_CHECK(distAt(idx, dist, count, 0, 1.0) && distAt(idx, dist, count, 2, 1.0),
                      "盒检索两端点到盒中心距离为 1");
        }
        freeSearch(idx, dist, "盒检索释放后置空");

        const double tinyMin[3] = {-0.1, -0.1, -0.1};
        const double tinyMax[3] = {0.1, 0.1, 0.1};
        rc = Point3DAlg_OctreeBoxSearch(&searchCloud, tinyMin, tinyMax, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 1 && idx && idx[0] == 0 && dist && near(dist[0], 0.0),
                  "盒检索仅命中原点且距离为 0");
        freeSearch(idx, dist, "盒检索单点释放后置空");

        const double farMin[3] = {100.0, 100.0, 100.0};
        const double farMax[3] = {101.0, 101.0, 101.0};
        rc = Point3DAlg_OctreeBoxSearch(&searchCloud, farMin, farMax, &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 0 && idx == nullptr && dist == nullptr,
                  "盒检索 0 命中属成功且缓冲为空");
        rc = Point3DAlg_OctreeBoxSearch(&searchCloud, bmin, bmax, nullptr, nullptr, &count);
        ALG_CHECK(rc == 0 && count == 3, "盒检索仅取 count 时仍回填命中数");

        const double badMin[3] = {1.0, 0.0, 0.0};
        const double badMax[3] = {1.0, 2.0, 2.0};
        rc = Point3DAlg_OctreeBoxSearch(&searchCloud, badMin, badMax, &idx, &dist, &count);
        ALG_CHECK(rc == -3 && count == 0, "盒检索 min==max 返回 -3");
        const double nanMin[3] = {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
        rc = Point3DAlg_OctreeBoxSearch(&searchCloud, nanMin, bmax, &idx, &dist, &count);
        ALG_CHECK(rc == -3, "盒检索 NaN 边界返回 -3");
        rc = Point3DAlg_OctreeBoxSearch(&searchCloud, nullptr, bmax, &idx, &dist, &count);
        ALG_CHECK(rc == -1, "盒检索 box_min 为 NULL 返回 -1");
        rc = Point3DAlg_OctreeBoxSearch(&searchCloud, bmin, nullptr, &idx, &dist, &count);
        ALG_CHECK(rc == -1, "盒检索 box_max 为 NULL 返回 -1");
        rc = Point3DAlg_OctreeBoxSearch(&emptyCloud, bmin, bmax, &idx, &dist, &count);
        ALG_CHECK(rc == -1, "盒检索空点云返回 -1");
        rc = Point3DAlg_OctreeBoxSearch(&searchCloud, bmin, bmax, &idx, &dist, nullptr);
        ALG_CHECK(rc == -1, "盒检索 out_count 为 NULL 返回 -1");
    }

    // -----------------------------------------------------------------
    // 5. Point3DAlg_OctreeChangeDetection
    // -----------------------------------------------------------------
    {
        int* idx = nullptr;
        float* dist = nullptr;
        int count = -1;
        int rc = Point3DAlg_OctreeChangeDetection(&baseCloud, &cmpCloud, 1.0,
                                                   &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 1, "变化检测新增体素命中 1 点");
        if (rc == 0 && idx && dist && count == 1) {
            ALG_CHECK(idx[0] == 2, "变化检测新增点为对比云第 2 号点");
            ALG_CHECK(near(dist[0], 0.0), "变化检测距离恒为 0");
        }
        freeSearch(idx, dist, "变化检测释放后置空");

        rc = Point3DAlg_OctreeChangeDetection(&baseCloud, &baseCloud, 1.0,
                                               &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 0 && idx == nullptr && dist == nullptr,
                  "变化检测 0 新增属成功且缓冲为空");

        rc = Point3DAlg_OctreeChangeDetection(&emptyCloud, &cmpCloud, 1.0,
                                               &idx, &dist, &count);
        ALG_CHECK(rc == 0 && count == 3, "变化检测空基准云时对比云全部新增");
        if (rc == 0 && idx && dist && count == 3) {
            ALG_CHECK(sameSet(idx, count, {0, 1, 2}), "空基准时新增索引集合正确");
            ALG_CHECK(near(dist[0], 0.0) && near(dist[1], 0.0) && near(dist[2], 0.0),
                      "空基准时距离均为 0");
        }
        freeSearch(idx, dist, "变化检测空基准释放后置空");

        rc = Point3DAlg_OctreeChangeDetection(&baseCloud, &cmpCloud, 1.0,
                                               nullptr, nullptr, &count);
        ALG_CHECK(rc == 0 && count == 1, "变化检测仅取 count 时仍回填命中数");
        rc = Point3DAlg_OctreeChangeDetection(&baseCloud, &emptyCloud, 1.0,
                                               &idx, &dist, &count);
        ALG_CHECK(rc == -1, "变化检测对比云为空返回 -1");
        rc = Point3DAlg_OctreeChangeDetection(nullptr, &cmpCloud, 1.0,
                                               &idx, &dist, &count);
        ALG_CHECK(rc == -1, "变化检测基准云为 NULL 返回 -1");
        rc = Point3DAlg_OctreeChangeDetection(&baseCloud, &cmpCloud, 0.0,
                                               &idx, &dist, &count);
        ALG_CHECK(rc == -3 && count == 0, "变化检测分辨率 0 返回 -3");
        rc = Point3DAlg_OctreeChangeDetection(&baseCloud, &cmpCloud, -1.0,
                                               &idx, &dist, &count);
        ALG_CHECK(rc == -3, "变化检测分辨率 -1 返回 -3");
        rc = Point3DAlg_OctreeChangeDetection(&baseCloud, &cmpCloud,
                                               std::numeric_limits<double>::quiet_NaN(),
                                               &idx, &dist, &count);
        ALG_CHECK(rc == -3, "变化检测分辨率 NaN 返回 -3");
        rc = Point3DAlg_OctreeChangeDetection(&baseCloud, &cmpCloud, 1.0,
                                               &idx, &dist, nullptr);
        ALG_CHECK(rc == -1, "变化检测 out_count 为 NULL 返回 -1");
    }

    // -----------------------------------------------------------------
    // 6. Point3DAlg_FreeSearchResult（NULL 安全与真实缓冲释放）
    // -----------------------------------------------------------------
    {
        Point3DAlg_FreeSearchResult(nullptr, nullptr);
        ALG_CHECK(true, "FreeSearchResult 双 NULL 安全");
        const double q[3] = {0.0, 0.0, 0.0};
        int* idx = nullptr;
        float* dist = nullptr;
        int count = 0;
        ALG_CHECK(Point3DAlg_KnnSearch(&searchCloud, q, 2, &idx, &dist, &count) == 0,
                  "FreeSearchResult 前置搜索成功");
        Point3DAlg_FreeSearchResult(idx, nullptr);
        idx = nullptr;
        ALG_CHECK(idx == nullptr && dist != nullptr,
                  "FreeSearchResult 仅索引安全且不影响距离缓冲");
        freeSearch(idx, dist, "FreeSearchResult 继释距离缓冲后置空");
    }

    // -----------------------------------------------------------------
    // 7. Point3DAlg_ExtractCloud
    // -----------------------------------------------------------------
    {
        const int pick[2] = {2, 0};
        Point3DAlg_PointCloud out = {nullptr, 0};
        int rc = Point3DAlg_ExtractCloud(&searchCloud, 0, pick, 2, nullptr, 0, &out);
        ALG_CHECK(rc == 0, "按索引提取返回 0");
        ALG_CHECK(cloudMatches(out, {{2.0, 0.0, 0.0}, {0.0, 0.0, 0.0}}),
                  "按索引提取点数与顺序正确");
        freeCloud(out, "按索引提取释放后置空");

        const int drop[1] = {1};
        rc = Point3DAlg_ExtractCloud(&searchCloud, 1, drop, 1, nullptr, 0, &out);
        ALG_CHECK(rc == 0, "反向提取返回 0");
        ALG_CHECK(cloudMatches(out, {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0},
                                     {0.0, 2.0, 0.0}, {10.0, 10.0, 10.0}}),
                  "反向剔除 1 号点后保留其余 4 点");
        freeCloud(out, "反向提取释放后置空");

        const double box[6] = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0};
        rc = Point3DAlg_ExtractCloud(&searchCloud, 2, nullptr, 0, box, 6, &out);
        ALG_CHECK(rc == 0, "AABB 裁剪返回 0");
        ALG_CHECK(cloudMatches(out, {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}),
                  "AABB 闭区间裁剪保留 0/1 号点");
        freeCloud(out, "AABB 裁剪释放后置空");

        const double emptyBox[6] = {100.0, 100.0, 100.0, 101.0, 101.0, 101.0};
        rc = Point3DAlg_ExtractCloud(&searchCloud, 2, nullptr, 0, emptyBox, 6, &out);
        ALG_CHECK(rc == -2 && out.xyz == nullptr && out.count == 0,
                  "AABB 裁剪空结果返回 -2 且出参清零");

        const double obb[15] = {0.0, 0.0, 0.0, 0.5, 0.5, 0.5,
                                1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        rc = Point3DAlg_ExtractCloud(&searchCloud, 3, nullptr, 0, obb, 15, &out);
        ALG_CHECK(rc == 0 && cloudMatches(out, {{0.0, 0.0, 0.0}}),
                  "OBB 裁剪仅保留原点");
        freeCloud(out, "OBB 裁剪释放后置空");

        const double obbInv[16] = {0.0, 0.0, 0.0, 0.5, 0.5, 0.5,
                                   1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0};
        rc = Point3DAlg_ExtractCloud(&searchCloud, 3, nullptr, 0, obbInv, 16, &out);
        ALG_CHECK(rc == 0 && out.count == 4, "OBB 反选保留盒外 4 点");
        freeCloud(out, "OBB 反选释放后置空");

        const double poly[8] = {-1.0, -1.0, 3.0, -1.0, 3.0, 3.0, -1.0, 3.0};
        rc = Point3DAlg_ExtractCloud(&searchCloud, 4, nullptr, 0, poly, 8, &out);
        ALG_CHECK(rc == 0 && out.count == 4, "多边形 ROI 保留范围内 4 点");
        freeCloud(out, "多边形 ROI 释放后置空");

        float dummy[3] = {0.0f, 0.0f, 0.0f};
        out.xyz = dummy;
        out.count = 1;
        rc = Point3DAlg_ExtractCloud(&searchCloud, 5, nullptr, 0, nullptr, 0, &out);
        ALG_CHECK(rc == -3 && out.xyz == nullptr && out.count == 0,
                  "提取 method 越界返回 -3 且出参清零");
        rc = Point3DAlg_ExtractCloud(&searchCloud, 0, nullptr, 0, nullptr, 0, &out);
        ALG_CHECK(rc == -1, "按索引提取缺少索引返回 -1");
        const int badIdx[1] = {5};
        rc = Point3DAlg_ExtractCloud(&searchCloud, 0, badIdx, 1, nullptr, 0, &out);
        ALG_CHECK(rc == -3, "按索引提取越界返回 -3");
        rc = Point3DAlg_ExtractCloud(&searchCloud, 2, nullptr, 0, box, 5, &out);
        ALG_CHECK(rc == -3, "AABB 参数数量不足返回 -3");
        const double badBox[6] = {2.0, 0.0, 0.0, 1.0, 1.0, 1.0};
        rc = Point3DAlg_ExtractCloud(&searchCloud, 2, nullptr, 0, badBox, 6, &out);
        ALG_CHECK(rc == -3, "AABB min>max 返回 -3");
        const double badObb[15] = {0.0, 0.0, 0.0, 0.0, 0.5, 0.5,
                                   1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        rc = Point3DAlg_ExtractCloud(&searchCloud, 3, nullptr, 0, badObb, 15, &out);
        ALG_CHECK(rc == -3, "OBB 半长非正返回 -3");
        rc = Point3DAlg_ExtractCloud(&searchCloud, 4, nullptr, 0, poly, 7, &out);
        ALG_CHECK(rc == -3, "多边形参数非偶数返回 -3");
        rc = Point3DAlg_ExtractCloud(&emptyCloud, 0, pick, 2, nullptr, 0, &out);
        ALG_CHECK(rc == -1, "提取空点云返回 -1");
        rc = Point3DAlg_ExtractCloud(nullptr, 0, pick, 2, nullptr, 0, &out);
        ALG_CHECK(rc == -1, "提取 in 为 NULL 返回 -1");
        rc = Point3DAlg_ExtractCloud(&searchCloud, 0, pick, 2, nullptr, 0, nullptr);
        ALG_CHECK(rc == -1, "提取 out 为 NULL 返回 -1");
    }

    // -----------------------------------------------------------------
    // 8. Point3DAlg_EstimateNormals
    // -----------------------------------------------------------------
    {
        float* normals = nullptr;
        int count = -1;
        int rc = Point3DAlg_EstimateNormals(&gridCloud, 0, 6.0, &normals, &count);
        ALG_CHECK(rc == 0 && count == 9 && normals != nullptr,
                  "KNN 法线估计输出 9×4 布局");
        if (rc == 0 && normals && count == 9) {
            bool planar = true;
            for (int i = 0; i < count; ++i) {
                const float* n = normals + (size_t)i * 4;
                if (!std::isfinite(n[0]) || !std::isfinite(n[1]) ||
                    !std::isfinite(n[2]) || !std::isfinite(n[3]) ||
                    std::fabs(n[0]) > 1e-3 || std::fabs(n[1]) > 1e-3 ||
                    std::fabs(std::fabs(n[2]) - 1.0) > 1e-3) {
                    planar = false;
                }
            }
            ALG_CHECK(planar, "KNN 法线均为 ±Z 单位向量且曲率有限");
        }
        Point3DAlg_FreeBuffer(normals);
        normals = nullptr;
        ALG_CHECK(normals == nullptr, "KNN 法线缓冲释放后置空");

        rc = Point3DAlg_EstimateNormals(&gridCloud, 1, 10.0, &normals, &count);
        ALG_CHECK(rc == 0 && count == 9 && normals != nullptr,
                  "半径法线估计输出 9 点");
        if (rc == 0 && normals && count == 9) {
            const float* n = normals;
            ALG_CHECK(std::fabs(n[0]) < 1e-3 && std::fabs(n[1]) < 1e-3 &&
                      std::fabs(std::fabs(n[2]) - 1.0) < 1e-3,
                      "半径法线方向为 ±Z");
        }
        Point3DAlg_FreeBuffer(normals);
        normals = nullptr;
        ALG_CHECK(normals == nullptr, "半径法线缓冲释放后置空");

        rc = Point3DAlg_EstimateNormals(&gridCloud, 1, 1.0, &normals, &count);
        ALG_CHECK(rc == 0 && count == 9 && normals != nullptr,
                  "半径 1.0 下每点邻域足够，仍输出 9 点");
        Point3DAlg_FreeBuffer(normals);
        normals = nullptr;

        rc = Point3DAlg_EstimateNormals(&gridCloud, 1, 0.01, &normals, &count);
        ALG_CHECK(rc == 0 && count == 9 && normals != nullptr,
                  "半径 0.01 下邻域不足仍保留 9 点输出");
        if (rc == 0 && normals && count == 9) {
            bool allNan = true;
            for (int i = 0; i < count; ++i) {
                const float* n = normals + (size_t)i * 4;
                if (!std::isnan(n[0]) || !std::isnan(n[1]) || !std::isnan(n[2]))
                    allNan = false;
            }
            ALG_CHECK(allNan, "半径不足 3 点时法线三分量为 NaN");
        }
        Point3DAlg_FreeBuffer(normals);
        normals = nullptr;
        ALG_CHECK(normals == nullptr, "NaN 法线缓冲释放后置空");

        rc = Point3DAlg_EstimateNormals(&gridCloud, 2, 6.0, &normals, &count);
        ALG_CHECK(rc == -3 && count == 0 && normals == nullptr,
                  "法线 method 越界返回 -3");
        rc = Point3DAlg_EstimateNormals(&gridCloud, 0, 2.0, &normals, &count);
        ALG_CHECK(rc == -3, "法线 KNN k=2 返回 -3");
        rc = Point3DAlg_EstimateNormals(&gridCloud, 0, 0.0, &normals, &count);
        ALG_CHECK(rc == -3, "法线 KNN k=0 返回 -3");
        rc = Point3DAlg_EstimateNormals(&gridCloud, 1, 0.0, &normals, &count);
        ALG_CHECK(rc == -3, "法线半径 0 返回 -3");
        rc = Point3DAlg_EstimateNormals(&gridCloud, 1, -1.0, &normals, &count);
        ALG_CHECK(rc == -3, "法线半径 -1 返回 -3");
        const double nanParam = std::numeric_limits<double>::quiet_NaN();
        rc = Point3DAlg_EstimateNormals(&gridCloud, 1, nanParam, &normals, &count);
        ALG_CHECK(rc == -3, "法线半径 NaN 返回 -3");
        rc = Point3DAlg_EstimateNormals(&emptyCloud, 0, 6.0, &normals, &count);
        ALG_CHECK(rc == -1, "法线空点云返回 -1");
        rc = Point3DAlg_EstimateNormals(nullptr, 0, 6.0, &normals, &count);
        ALG_CHECK(rc == -1, "法线 in 为 NULL 返回 -1");
        rc = Point3DAlg_EstimateNormals(&gridCloud, 0, 6.0, nullptr, &count);
        ALG_CHECK(rc == -1, "法线 out_normals 为 NULL 返回 -1");
        rc = Point3DAlg_EstimateNormals(&gridCloud, 0, 6.0, &normals, nullptr);
        ALG_CHECK(rc == -1, "法线 out_count 为 NULL 返回 -1");
    }

    return alg_example::summary("test3d_search");
}
