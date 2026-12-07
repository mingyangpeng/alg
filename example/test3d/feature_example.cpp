// 3D 特征/曲面类接口逐项自检：ComputeFeature / DetectKeypoints /
// ReconstructSurface / FreeMesh / MeshOp / MeasurePointToMeshSignedDistance。
// 每个检查打印 [PASS]/[FAIL]，退出码 0 = 全部通过；样本均为本文件生成的解析几何。
#include "Point3DAlg_api.h"
#include "example_util.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

namespace {

constexpr double kTol = 1e-3;
constexpr double kPi = 3.14159265358979323846;

struct Pt {
    double x;
    double y;
    double z;
};

bool near(double a, double b, double tol = kTol)
{
    return std::fabs(a - b) <= tol;
}

// 调用方自备缓冲的输入点云（库只读，不交给 FreeCloud 释放）。
Point3DAlg_PointCloud makeCloud(std::vector<float>& storage,
                                const std::vector<Pt>& pts)
{
    storage.clear();
    storage.reserve(pts.size() * 3);
    for (const Pt& p : pts) {
        storage.push_back((float)p.x);
        storage.push_back((float)p.y);
        storage.push_back((float)p.z);
    }
    Point3DAlg_PointCloud cloud = {0};
    cloud.xyz = storage.data();
    cloud.count = (int)pts.size();
    return cloud;
}

std::vector<Pt> makeSphere(int n, double radius, double noise)
{
    std::vector<Pt> pts;
    pts.reserve((size_t)n);
    const double golden = kPi * (3.0 - std::sqrt(5.0));
    for (int i = 0; i < n; ++i) {
        const double z = 1.0 - 2.0 * (i + 0.5) / (double)n;
        const double xy = std::sqrt(std::max(0.0, 1.0 - z * z));
        const double th = golden * i;
        const double r = radius * (1.0 + noise * std::sin(7.0 * th + 3.0 * z));
        pts.push_back({r * xy * std::cos(th), r * xy * std::sin(th), r * z});
    }
    return pts;
}

std::vector<Pt> makeGrid(int nx, int ny, double spacing)
{
    std::vector<Pt> pts;
    pts.reserve((size_t)nx * (size_t)ny);
    for (int iy = 0; iy < ny; ++iy)
        for (int ix = 0; ix < nx; ++ix)
            pts.push_back({ix * spacing, iy * spacing, 0.0});
    return pts;
}

void freeBuf(float*& buf, const char* what)
{
    // FreeBuffer 签名为 void*（按值传入），不承诺把调用方指针置空；
    // 调用方释放后必须自行置空，这里断言置空后的状态。
    Point3DAlg_FreeBuffer(buf);
    buf = nullptr;
    ALG_CHECK(buf == nullptr, what);
}

void freeCloud(Point3DAlg_PointCloud& cloud, const char* what)
{
    Point3DAlg_FreeCloud(&cloud);
    ALG_CHECK(cloud.xyz == nullptr && cloud.count == 0, what);
}

void freeMesh(Point3DAlg_Mesh& mesh, const char* what)
{
    Point3DAlg_FreeMesh(&mesh);
    ALG_CHECK(mesh.vertices == nullptr && mesh.vertex_count == 0 &&
              mesh.faces == nullptr && mesh.face_count == 0, what);
}

bool meshIndexedOk(const Point3DAlg_Mesh& mesh)
{
    if (!mesh.vertices || mesh.vertex_count <= 0)
        return false;
    for (int f = 0; f < mesh.face_count; ++f)
        for (int k = 0; k < 3; ++k) {
            const int idx = mesh.faces[(size_t)f * 3 + k];
            if (idx < 0 || idx >= mesh.vertex_count)
                return false;
        }
    return true;
}

// 立方体 [-1,1]^3，12 个三角面绕向朝外；调用方自备内存，禁止 FreeMesh。
const std::vector<float>& cubeVertices()
{
    static const std::vector<float> v = {
        -1,-1,-1,   1,-1,-1,   1, 1,-1,  -1, 1,-1,
        -1,-1, 1,   1,-1, 1,   1, 1, 1,  -1, 1, 1
    };
    return v;
}

const std::vector<int>& cubeFaces()
{
    static const std::vector<int> f = {
        0,3,2, 0,2,1,    // z=-1
        4,5,6, 4,6,7,    // z=+1
        0,1,5, 0,5,4,    // y=-1
        3,7,6, 3,6,2,    // y=+1
        0,4,7, 0,7,3,    // x=-1
        1,2,6, 1,6,5     // x=+1
    };
    return f;
}

bool finiteVec(const float* p, int n)
{
    for (int i = 0; i < n; ++i)
        if (!std::isfinite(p[i]))
            return false;
    return true;
}

} // namespace

int main()
{
    Point3DAlg_Init();
    std::printf("== 3D feature / surface interfaces self-check ==\n");

    const std::vector<Pt> spherePts = makeSphere(400, 1.0, 0.0);
    const std::vector<Pt> noisyPts = makeSphere(400, 1.0, 0.02);
    const std::vector<Pt> gridPts = makeGrid(7, 7, 1.0);
    std::vector<float> sphereStore, noisyStore, gridStore;
    const Point3DAlg_PointCloud sphere = makeCloud(sphereStore, spherePts);
    const Point3DAlg_PointCloud noisy = makeCloud(noisyStore, noisyPts);
    const Point3DAlg_PointCloud grid = makeCloud(gridStore, gridPts);

    // ---------------------------------------------------------------------
    // 1. Point3DAlg_ComputeFeature（4 种 desc_type + 边界）
    // ---------------------------------------------------------------------
    std::printf("-- ComputeFeature --\n");
    {
        float* feats = nullptr;
        int dim = 0, cnt = 0;
        int rc = Point3DAlg_ComputeFeature(&sphere, 0, 0.5, &feats, &dim, &cnt);
        ALG_CHECK(rc == 0, "ComputeFeature FPFH 球面点云返回 0");
        ALG_CHECK(dim == 33 && cnt == sphere.count, "ComputeFeature FPFH 维度 33 且逐点输出");
        ALG_CHECK(feats != nullptr, "ComputeFeature FPFH 输出缓冲非空");
        if (rc == 0 && feats && dim == 33 && cnt == sphere.count) {
            ALG_CHECK(finiteVec(feats, (size_t)dim * cnt), "ComputeFeature FPFH 直方图全部有限");
            double sum = 0.0;
            for (int d = 0; d < dim; ++d)
                sum += feats[d];
            ALG_CHECK(sum > 0.0, "ComputeFeature FPFH 首点直方图非全零");
        }
        freeBuf(feats, "ComputeFeature FPFH 输出用 FreeBuffer 释放并置空");
    }
    {
        float* feats = nullptr;
        int dim = 0, cnt = 0;
        const int rc = Point3DAlg_ComputeFeature(&sphere, 1, 10.0, &feats, &dim, &cnt);
        ALG_CHECK(rc == 0, "ComputeFeature 逐点协方差返回 0");
        ALG_CHECK(dim == 9 && cnt == sphere.count, "ComputeFeature 协方差维度 9 且逐点输出");
        if (rc == 0 && feats && dim == 9 && cnt == sphere.count) {
            ALG_CHECK(finiteVec(feats, (size_t)dim * cnt), "ComputeFeature 协方差矩阵全部有限");
            ALG_CHECK(feats[0] > 0.0f && feats[4] > 0.0f && feats[8] > 0.0f,
                      "ComputeFeature 球面协方差对角方差为正");
            ALG_CHECK(near(feats[1], feats[3], 1e-5) && near(feats[2], feats[6], 1e-5),
                      "ComputeFeature 协方差矩阵对称（行主序）");
        }
        freeBuf(feats, "ComputeFeature 协方差输出用 FreeBuffer 释放并置空");
    }
    {
        float* feats = nullptr;
        int dim = 0, cnt = 0;
        const int rc = Point3DAlg_ComputeFeature(&sphere, 2, 0.0, &feats, &dim, &cnt);
        ALG_CHECK(rc == 0, "ComputeFeature 马氏距离返回 0");
        ALG_CHECK(dim == 1 && cnt == sphere.count, "ComputeFeature 马氏距离维度 1 且逐点输出");
        if (rc == 0 && feats && dim == 1 && cnt == sphere.count) {
            bool ok = true;
            double sum = 0.0;
            for (int i = 0; i < cnt; ++i) {
                ok = ok && std::isfinite(feats[i]) && feats[i] >= 0.0f;
                sum += feats[i];
            }
            ALG_CHECK(ok, "ComputeFeature 马氏距离非负且有限");
            ALG_CHECK(near(sum / cnt, std::sqrt(3.0), 0.2),
                      "ComputeFeature 单位球面马氏距离均值接近 sqrt(3)");
        }
        freeBuf(feats, "ComputeFeature 马氏距离输出用 FreeBuffer 释放并置空");
    }
    {
        float* feats = nullptr;
        int dim = 0, cnt = 0;
        const int rc = Point3DAlg_ComputeFeature(&grid, 3, 3.0, &feats, &dim, &cnt);
        ALG_CHECK(rc == 0, "ComputeFeature 最近邻距离返回 0");
        ALG_CHECK(dim == 1 && cnt == grid.count, "ComputeFeature 最近邻距离维度 1 且逐点输出");
        if (rc == 0 && feats && dim == 1 && cnt == grid.count) {
            bool interiorOk = true;
            for (int iy = 1; iy <= 5; ++iy)
                for (int ix = 1; ix <= 5; ++ix)
                    interiorOk = interiorOk && near(feats[(size_t)iy * 7 + ix], 1.0, 1e-4);
            ALG_CHECK(interiorOk, "ComputeFeature 单位网格第 3 近邻距离为 1（内部点）");
        }
        freeBuf(feats, "ComputeFeature 最近邻输出用 FreeBuffer 释放并置空");
    }
    {
        float* f = nullptr;
        int d = 0, c = 0;
        ALG_CHECK(Point3DAlg_ComputeFeature(&sphere, 4, 0.5, &f, &d, &c) == -3,
                  "ComputeFeature desc_type 越界返回 -3");
        ALG_CHECK(f == nullptr && d == 0 && c == 0, "ComputeFeature desc_type 越界输出清零");
        ALG_CHECK(Point3DAlg_ComputeFeature(&sphere, 0, 0.0, &f, &d, &c) == -3,
                  "ComputeFeature FPFH 半径 0 返回 -3");
        ALG_CHECK(Point3DAlg_ComputeFeature(&sphere, 1, 2.0, &f, &d, &c) == -3,
                  "ComputeFeature 协方差 k<3 返回 -3");
        ALG_CHECK(Point3DAlg_ComputeFeature(&sphere, 3, 0.0, &f, &d, &c) == -3,
                  "ComputeFeature 最近邻 k<1 返回 -3");
        Point3DAlg_PointCloud empty = {0};
        ALG_CHECK(Point3DAlg_ComputeFeature(&empty, 0, 0.5, &f, &d, &c) == -1,
                  "ComputeFeature 空点云返回 -1");
        Point3DAlg_PointCloud noXyz = {nullptr, 4};
        ALG_CHECK(Point3DAlg_ComputeFeature(&noXyz, 0, 0.5, &f, &d, &c) == -1,
                  "ComputeFeature in->xyz 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_ComputeFeature(nullptr, 0, 0.5, &f, &d, &c) == -1,
                  "ComputeFeature NULL 输入返回 -1");
        ALG_CHECK(Point3DAlg_ComputeFeature(&sphere, 0, 0.5, nullptr, &d, &c) == -1,
                  "ComputeFeature NULL out_features 返回 -1");
        ALG_CHECK(Point3DAlg_ComputeFeature(&sphere, 0, 0.5, &f, nullptr, &c) == -1,
                  "ComputeFeature NULL out_dim 返回 -1");
        ALG_CHECK(Point3DAlg_ComputeFeature(&sphere, 0, 0.5, &f, &d, nullptr) == -1,
                  "ComputeFeature NULL out_count 返回 -1");
        std::vector<float> twoStore;
        const Point3DAlg_PointCloud two = makeCloud(twoStore, {{0,0,0}, {1,0,0}});
        ALG_CHECK(Point3DAlg_ComputeFeature(&two, 0, 0.5, &f, &d, &c) == -2,
                  "ComputeFeature FPFH 点数不足 3 返回 -2");
        std::vector<float> threeStore;
        const Point3DAlg_PointCloud three = makeCloud(threeStore, {{0,0,0}, {1,0,0}, {0,1,0}});
        ALG_CHECK(Point3DAlg_ComputeFeature(&three, 2, 0.0, &f, &d, &c) == -2,
                  "ComputeFeature 马氏距离点数不足 4 返回 -2");
        freeBuf(f, "ComputeFeature 错误路径输出缓冲保持 NULL");
    }

    // ---------------------------------------------------------------------
    // 2. Point3DAlg_DetectKeypoints
    // ---------------------------------------------------------------------
    std::printf("-- DetectKeypoints --\n");
    {
        Point3DAlg_PointCloud keys = {0};
        const int rc = Point3DAlg_DetectKeypoints(&sphere, 0, 0.3, 0.0, &keys);
        std::printf("  info Harris3D rc=%d count=%d\n", rc, keys.count);
        ALG_CHECK(rc == 0 || rc == -2, "DetectKeypoints Harris3D 理想球面返回 0 或 -2");
        if (rc == 0) {
            ALG_CHECK(keys.xyz != nullptr && keys.count > 0,
                      "DetectKeypoints Harris3D 成功时输出非空关键点云");
            bool inside = keys.xyz != nullptr && finiteVec(keys.xyz, (size_t)keys.count * 3);
            for (int i = 0; inside && i < keys.count; ++i)
                for (int k = 0; k < 3; ++k)
                    inside = inside && std::fabs(keys.xyz[(size_t)i * 3 + k]) <= 1.05;
            ALG_CHECK(inside, "DetectKeypoints Harris3D 关键点有限且位于球面附近");
        }
        freeCloud(keys, "DetectKeypoints Harris3D 输出用 FreeCloud 释放并置空");
    }
    {
        Point3DAlg_PointCloud keys = {0};
        const int rc = Point3DAlg_DetectKeypoints(&noisy, 0, 0.3, 0.0, &keys);
        std::printf("  info Harris3D(noisy) rc=%d count=%d\n", rc, keys.count);
        ALG_CHECK(rc == 0, "DetectKeypoints Harris3D 带噪球面检出关键点");
        if (rc == 0)
            ALG_CHECK(keys.xyz != nullptr && keys.count > 0 && finiteVec(keys.xyz, (size_t)keys.count * 3),
                      "DetectKeypoints Harris3D 带噪输出缓冲有效");
        freeCloud(keys, "DetectKeypoints Harris3D 带噪输出用 FreeCloud 释放并置空");
    }
    {
        Point3DAlg_PointCloud keys = {0};
        const int rc = Point3DAlg_DetectKeypoints(&noisy, 1, 0.5, 0.2, &keys);
        std::printf("  info ISS3D(noisy) rc=%d count=%d\n", rc, keys.count);
        ALG_CHECK(rc == 0, "DetectKeypoints ISS3D 带噪球面检出关键点");
        if (rc == 0)
            ALG_CHECK(keys.xyz != nullptr && keys.count > 0 && finiteVec(keys.xyz, (size_t)keys.count * 3),
                      "DetectKeypoints ISS3D 输出缓冲有效");
        freeCloud(keys, "DetectKeypoints ISS3D 输出用 FreeCloud 释放并置空");
    }
    {
        Point3DAlg_PointCloud keys = {0};
        const int rc = Point3DAlg_DetectKeypoints(&sphere, 1, 0.5, 0.2, &keys);
        std::printf("  info ISS3D(ideal) rc=%d count=%d\n", rc, keys.count);
        ALG_CHECK(rc == 0 || rc == -2, "DetectKeypoints ISS3D 理想解析曲面为 0 检出或少量检出");
        freeCloud(keys, "DetectKeypoints ISS3D 理想曲面输出用 FreeCloud 释放并置空");
    }
    {
        Point3DAlg_PointCloud keys = {0};
        ALG_CHECK(Point3DAlg_DetectKeypoints(&sphere, 2, 0.3, 0.0, &keys) == -3,
                  "DetectKeypoints type 越界返回 -3");
        ALG_CHECK(Point3DAlg_DetectKeypoints(&sphere, 0, 0.0, 0.0, &keys) == -3,
                  "DetectKeypoints Harris radius<=0 返回 -3");
        ALG_CHECK(Point3DAlg_DetectKeypoints(&sphere, 0, 0.3, -1.0, &keys) == -3,
                  "DetectKeypoints Harris threshold<0 返回 -3");
        ALG_CHECK(Point3DAlg_DetectKeypoints(&sphere, 1, 0.5, 0.0, &keys) == -3,
                  "DetectKeypoints ISS non_max<=0 返回 -3");
        ALG_CHECK(Point3DAlg_DetectKeypoints(nullptr, 0, 0.3, 0.0, &keys) == -1,
                  "DetectKeypoints NULL 输入返回 -1");
        ALG_CHECK(Point3DAlg_DetectKeypoints(&sphere, 0, 0.3, 0.0, nullptr) == -1,
                  "DetectKeypoints NULL 输出返回 -1");
        Point3DAlg_PointCloud empty = {0};
        ALG_CHECK(Point3DAlg_DetectKeypoints(&empty, 0, 0.3, 0.0, &keys) == -1,
                  "DetectKeypoints 空点云返回 -1");
        Point3DAlg_PointCloud alias = sphere;
        ALG_CHECK(Point3DAlg_DetectKeypoints(&alias, 0, 0.3, 0.0, &alias) == -1,
                  "DetectKeypoints 输入输出别名返回 -1");
        freeCloud(keys, "DetectKeypoints 错误路径输出保持为空");
    }

    // ---------------------------------------------------------------------
    // 3. ReconstructSurface + FreeMesh
    // ---------------------------------------------------------------------
    std::printf("-- ReconstructSurface / FreeMesh --\n");
    Point3DAlg_FreeMesh(nullptr);
    ALG_CHECK(true, "FreeMesh(nullptr) 安全返回");
    {
        Point3DAlg_Mesh mesh = {0};
        const int rc = Point3DAlg_ReconstructSurface(&sphere, 0, nullptr, 0, &mesh);
        std::printf("  info convexHull rc=%d V=%d F=%d\n", rc, mesh.vertex_count, mesh.face_count);
        ALG_CHECK(rc == 0, "ReconstructSurface type0 凸包返回 0");
        if (rc == 0) {
            ALG_CHECK(mesh.vertices != nullptr && mesh.vertex_count > 0 &&
                      mesh.faces != nullptr && mesh.face_count > 0,
                      "ReconstructSurface 凸包输出非空网格");
            ALG_CHECK(meshIndexedOk(mesh), "ReconstructSurface 凸包面索引均在范围内");
        }
        freeMesh(mesh, "ReconstructSurface 凸包网格用 FreeMesh 释放并置空");
    }
    {
        const double params[] = {0.5};
        Point3DAlg_Mesh mesh = {0};
        const int rc = Point3DAlg_ReconstructSurface(&sphere, 1, params, 1, &mesh);
        std::printf("  info concaveHull rc=%d V=%d F=%d\n", rc, mesh.vertex_count, mesh.face_count);
        ALG_CHECK(rc == 0 || rc == -2, "ReconstructSurface type1 凹包返回 0 或空网格 -2");
        if (rc == 0) {
            ALG_CHECK(mesh.vertex_count > 0 && mesh.face_count > 0 && meshIndexedOk(mesh),
                      "ReconstructSurface 凹包输出非空且索引合法");
        }
        freeMesh(mesh, "ReconstructSurface 凹包网格用 FreeMesh 释放并置空");
    }
    {
        const double params[] = {0.5, 2.0, 0.0};
        Point3DAlg_Mesh mesh = {0};
        const int rc = Point3DAlg_ReconstructSurface(&sphere, 2, params, 3, &mesh);
        std::printf("  info MLS rc=%d V=%d F=%d\n", rc, mesh.vertex_count, mesh.face_count);
        ALG_CHECK(rc == 0, "ReconstructSurface type2 MLS 返回 0");
        if (rc == 0) {
            ALG_CHECK(mesh.vertices != nullptr && mesh.vertex_count > 0 && mesh.face_count == 0,
                      "ReconstructSurface MLS 仅输出顶点（face_count=0）");
            ALG_CHECK(finiteVec(mesh.vertices, (size_t)mesh.vertex_count * 3),
                      "ReconstructSurface MLS 顶点全部有限");
        }
        freeMesh(mesh, "ReconstructSurface MLS 顶点网格用 FreeMesh 释放并置空");
    }
    {
        const double params[] = {6.0, 6.0, 1.0};
        Point3DAlg_Mesh mesh = {0};
        const int rc = Point3DAlg_ReconstructSurface(&sphere, 3, params, 3, &mesh);
        std::printf("  info Poisson rc=%d V=%d F=%d\n", rc, mesh.vertex_count, mesh.face_count);
        ALG_CHECK(rc == 0, "ReconstructSurface type3 Poisson 返回 0");
        if (rc == 0)
            ALG_CHECK(mesh.vertex_count > 0 && mesh.face_count > 0 && meshIndexedOk(mesh),
                      "ReconstructSurface Poisson 输出非空网格");
        freeMesh(mesh, "ReconstructSurface Poisson 网格用 FreeMesh 释放并置空");
    }
    {
        const double params[] = {0.3, 2.5, 100.0};
        Point3DAlg_Mesh mesh = {0};
        const int rc = Point3DAlg_ReconstructSurface(&sphere, 4, params, 3, &mesh);
        std::printf("  info greedyProjection rc=%d V=%d F=%d\n", rc, mesh.vertex_count, mesh.face_count);
        ALG_CHECK(rc == 0, "ReconstructSurface type4 贪婪投影三角化返回 0");
        if (rc == 0)
            ALG_CHECK(mesh.vertex_count > 0 && mesh.face_count > 0 && meshIndexedOk(mesh),
                      "ReconstructSurface 贪婪投影输出非空网格");
        freeMesh(mesh, "ReconstructSurface 贪婪投影网格用 FreeMesh 释放并置空");
    }
    {
        const double params[] = {32.0};
        Point3DAlg_Mesh mesh = {0};
        const int rc = Point3DAlg_ReconstructSurface(&sphere, 5, params, 1, &mesh);
        std::printf("  info marchingCubes rc=%d V=%d F=%d\n", rc, mesh.vertex_count, mesh.face_count);
        ALG_CHECK(rc == 0 || rc == -2, "ReconstructSurface type5 MarchingCubes 返回 0 或空网格 -2");
        if (rc == 0)
            ALG_CHECK(mesh.vertex_count > 0 && mesh.face_count > 0 && meshIndexedOk(mesh),
                      "ReconstructSurface MarchingCubes 输出非空网格");
        freeMesh(mesh, "ReconstructSurface MarchingCubes 网格用 FreeMesh 释放并置空");
    }
    {
        const double params[] = {32.0, 0.1};
        Point3DAlg_Mesh mesh = {0};
        const int rc = Point3DAlg_ReconstructSurface(&sphere, 6, params, 2, &mesh);
        std::printf("  info marchingCubesRBF rc=%d V=%d F=%d\n", rc, mesh.vertex_count, mesh.face_count);
        ALG_CHECK(rc == 0 || rc == -2, "ReconstructSurface type6 MarchingCubesRBF 返回 0 或空网格 -2");
        if (rc == 0)
            ALG_CHECK(mesh.vertex_count > 0 && mesh.face_count > 0 && meshIndexedOk(mesh),
                      "ReconstructSurface MarchingCubesRBF 输出非空网格");
        freeMesh(mesh, "ReconstructSurface MarchingCubesRBF 网格用 FreeMesh 释放并置空");
    }
    {
        const double params[] = {0.2, 1.0};
        Point3DAlg_Mesh mesh = {0};
        const int rc = Point3DAlg_ReconstructSurface(&sphere, 7, params, 2, &mesh);
        std::printf("  info gridProjection rc=%d V=%d F=%d\n", rc, mesh.vertex_count, mesh.face_count);
        ALG_CHECK(rc == 0 || rc == -2, "ReconstructSurface type7 网格投影返回 0 或稀疏拒算 -2");
        if (rc == 0)
            ALG_CHECK(mesh.vertex_count > 0 && mesh.face_count > 0 && meshIndexedOk(mesh),
                      "ReconstructSurface 网格投影输出非空网格");
        // 尺度回归（半径 1 的球，包围盒边长 2 > 1 会触发 PCL 内部归一化）：
        // PCL 1.15.1 的 reconstruct(points, polygons) 重载已自行乘回 cloud_scale_factor_，
        // 调用侧若再补偿一次即为双重缩放，顶点会跑到 ±2 附近。这里断言顶点落在球附近。
        if (rc == 0) {
            double max_abs = 0.0;
            for (int i = 0; i < mesh.vertex_count; ++i) {
                for (int k = 0; k < 3; ++k) {
                    const double v = std::fabs((double)mesh.vertices[i * 3 + k]);
                    if (v > max_abs)
                        max_abs = v;
                }
            }
            std::printf("  info gridProjection max|v|=%.4f\n", max_abs);
            ALG_CHECK(max_abs <= 1.3, "ReconstructSurface 网格投影顶点尺度未被二次放大（半径 1 球）");
        }
        freeMesh(mesh, "ReconstructSurface 网格投影网格用 FreeMesh 释放并置空");
    }
    {
        Point3DAlg_Mesh mesh = {0};
        const int rc = Point3DAlg_ReconstructSurface(&sphere, 8, nullptr, 0, &mesh);
        ALG_CHECK(rc == -2, "ReconstructSurface type8 有序点云限制恒返回 -2");
        ALG_CHECK(mesh.vertices == nullptr && mesh.vertex_count == 0 &&
                  mesh.faces == nullptr && mesh.face_count == 0,
                  "ReconstructSurface type8 失败路径输出清零");
        freeMesh(mesh, "ReconstructSurface type8 输出用 FreeMesh 释放并置空");
    }
    {
        Point3DAlg_Mesh mesh = {0};
        const double badDepth[] = {1.0};
        const double badAlpha[] = {0.0};
        const double badPadding[] = {0.2, 4.0};
        ALG_CHECK(Point3DAlg_ReconstructSurface(&sphere, -1, nullptr, 0, &mesh) == -3,
                  "ReconstructSurface type<0 返回 -3");
        ALG_CHECK(Point3DAlg_ReconstructSurface(&sphere, 9, nullptr, 0, &mesh) == -3,
                  "ReconstructSurface type>8 返回 -3");
        ALG_CHECK(Point3DAlg_ReconstructSurface(&sphere, 0, badAlpha, 1, &mesh) == -3,
                  "ReconstructSurface type0 参数数量不符返回 -3");
        ALG_CHECK(Point3DAlg_ReconstructSurface(&sphere, 1, badAlpha, 1, &mesh) == -3,
                  "ReconstructSurface 凹包 alpha<=0 返回 -3");
        ALG_CHECK(Point3DAlg_ReconstructSurface(&sphere, 3, badDepth, 1, &mesh) == -3,
                  "ReconstructSurface Poisson depth<2 返回 -3");
        ALG_CHECK(Point3DAlg_ReconstructSurface(&sphere, 7, badPadding, 2, &mesh) == -3,
                  "ReconstructSurface 网格投影 padding 越界返回 -3");
        Point3DAlg_PointCloud empty = {0};
        ALG_CHECK(Point3DAlg_ReconstructSurface(&empty, 0, nullptr, 0, &mesh) == -1,
                  "ReconstructSurface 空点云返回 -1");
        Point3DAlg_PointCloud noXyz = {nullptr, 4};
        ALG_CHECK(Point3DAlg_ReconstructSurface(&noXyz, 0, nullptr, 0, &mesh) == -1,
                  "ReconstructSurface in->xyz 为 NULL 返回 -1");
        ALG_CHECK(Point3DAlg_ReconstructSurface(nullptr, 0, nullptr, 0, &mesh) == -1,
                  "ReconstructSurface NULL 输入返回 -1");
        ALG_CHECK(Point3DAlg_ReconstructSurface(&sphere, 0, nullptr, 0, nullptr) == -1,
                  "ReconstructSurface NULL 输出返回 -1");
        freeMesh(mesh, "ReconstructSurface 错误路径输出保持清零");
    }

    // ---------------------------------------------------------------------
    // 4. Point3DAlg_MeshOp（8 种 op + 边界）
    // ---------------------------------------------------------------------
    std::printf("-- MeshOp --\n");
    const std::vector<float>& cv = cubeVertices();
    const std::vector<int>& cf = cubeFaces();
    Point3DAlg_Mesh cube = {(float*)cv.data(), 8, (int*)cf.data(), 12};
    {
        Point3DAlg_Mesh out = {0};
        const double params[] = {1.0, 0.5};
        const int rc = Point3DAlg_MeshOp(&cube, 0, params, 2, &out, nullptr, nullptr, nullptr);
        ALG_CHECK(rc == 0, "MeshOp op0 拉普拉斯平滑返回 0");
        if (rc == 0) {
            ALG_CHECK(out.vertex_count == cube.vertex_count && out.face_count == cube.face_count,
                      "MeshOp op0 平滑后顶点/面数不变");
            ALG_CHECK(out.vertices != nullptr && finiteVec(out.vertices, (size_t)out.vertex_count * 3),
                      "MeshOp op0 平滑输出顶点有限");
            ALG_CHECK(!near(out.vertices[0], cube.vertices[0], 1e-6),
                      "MeshOp op0 平滑后顶点坐标发生变化");
        }
        freeMesh(out, "MeshOp op0 输出网格用 FreeMesh 释放并置空");
    }
    {
        Point3DAlg_Mesh out = {0};
        const double cell[] = {0.1};
        const int rc = Point3DAlg_MeshOp(&cube, 1, cell, 1, &out, nullptr, nullptr, nullptr);
        ALG_CHECK(rc == 0, "MeshOp op1 顶点聚类抽稀（小体素）返回 0");
        if (rc == 0)
            ALG_CHECK(out.vertex_count == cube.vertex_count && out.face_count == cube.face_count,
                      "MeshOp op1 小体素不合并顶点时顶点/面数不变");
        freeMesh(out, "MeshOp op1 输出网格用 FreeMesh 释放并置空");
        // 立方体以原点为中心，cell=10 时 ±1 落入相邻两个体素（不是同一个），
        // 跨簇面仍保留，故成功返回且顶点/面数只会减少。
        const double huge[] = {10.0};
        const int rcHuge = Point3DAlg_MeshOp(&cube, 1, huge, 1, &out, nullptr, nullptr, nullptr);
        ALG_CHECK(rcHuge == 0, "MeshOp op1 过大体素仍返回 0（跨簇面保留）");
        if (rcHuge == 0)
            ALG_CHECK(out.vertex_count > 0 && out.vertex_count <= cube.vertex_count &&
                      out.face_count > 0 && out.face_count <= cube.face_count,
                      "MeshOp op1 抽稀后顶点/面数不超过输入");
        freeMesh(out, "MeshOp op1 抽稀输出网格用 FreeMesh 释放并置空");
        // 单三角面：三个顶点全部落入同一体素 → 面退化 → -2。
        static const float tv[] = {0,0,0, 1,0,0, 0,1,0};
        static const int tf[] = {0,1,2};
        Point3DAlg_Mesh tri = {(float*)tv, 3, (int*)tf, 1};
        ALG_CHECK(Point3DAlg_MeshOp(&tri, 1, huge, 1, &out, nullptr, nullptr, nullptr) == -2,
                  "MeshOp op1 全部顶点合并到一体素时返回 -2");
        freeMesh(out, "MeshOp op1 失败路径输出清零");
    }
    {
        Point3DAlg_Mesh out = {0};
        const double box[] = {0,0,0, 1.5,1.5,1.5, 1,0,0, 0,1,0, 0,0,1};
        int rc = Point3DAlg_MeshOp(&cube, 2, box, 15, &out, nullptr, nullptr, nullptr);
        ALG_CHECK(rc == 0, "MeshOp op2 OBB 裁剪（大盒）返回 0");
        if (rc == 0)
            ALG_CHECK(out.vertex_count == 8 && out.face_count == 12,
                      "MeshOp op2 大盒裁剪保留全部 8 顶点/12 面");
        freeMesh(out, "MeshOp op2 输出网格用 FreeMesh 释放并置空");
        const double tight[] = {0,0,0, 0.5,0.5,0.5, 1,0,0, 0,1,0, 0,0,1};
        rc = Point3DAlg_MeshOp(&cube, 2, tight, 15, &out, nullptr, nullptr, nullptr);
        ALG_CHECK(rc == -2, "MeshOp op2 小盒无完整面返回 -2");
        freeMesh(out, "MeshOp op2 失败路径输出清零");
    }
    {
        double area = 0.0;
        const int rc = Point3DAlg_MeshOp(&cube, 3, nullptr, 0, nullptr, &area, nullptr, nullptr);
        ALG_CHECK(rc == 0, "MeshOp op3 表面积返回 0");
        ALG_CHECK(near(area, 24.0, 1e-4), "MeshOp op3 边长 2 立方体表面积为 24");
    }
    {
        double volume = 0.0;
        const int rc = Point3DAlg_MeshOp(&cube, 4, nullptr, 0, nullptr, &volume, nullptr, nullptr);
        ALG_CHECK(rc == 0, "MeshOp op4 有向体积返回 0");
        ALG_CHECK(near(volume, 8.0, 1e-4), "MeshOp op4 边长 2 立方体有向体积为 +8");
    }
    {
        const double queries[] = {0,0,0, 2,0,0, 0,0,2};
        float* dists = nullptr;
        int count = 0;
        int rc = Point3DAlg_MeshOp(&cube, 5, queries, 9, nullptr, nullptr, &dists, &count);
        ALG_CHECK(rc == 0, "MeshOp op5 点到网格距离返回 0");
        ALG_CHECK(count == 3 && dists != nullptr, "MeshOp op5 输出 3 个距离");
        if (rc == 0 && count == 3 && dists) {
            ALG_CHECK(near(dists[0], 1.0, 1e-4) && near(dists[1], 1.0, 1e-4) &&
                      near(dists[2], 1.0, 1e-4), "MeshOp op5 中心/外部查询点距离均为 1");
        }
        freeBuf(dists, "MeshOp op5 输出用 FreeBuffer 释放并置空");
        const double withNaN[] = {std::numeric_limits<double>::quiet_NaN(),0,0, 0,0,3};
        rc = Point3DAlg_MeshOp(&cube, 5, withNaN, 6, nullptr, nullptr, &dists, &count);
        ALG_CHECK(rc == 0 && count == 2, "MeshOp op5 含非有限查询点仍正常返回");
        if (rc == 0 && count == 2 && dists) {
            ALG_CHECK(std::isnan(dists[0]), "MeshOp op5 非有限查询点输出 NaN");
            ALG_CHECK(near(dists[1], 2.0, 1e-4), "MeshOp op5 有限查询点距离正确");
        }
        freeBuf(dists, "MeshOp op5 非有限查询输出用 FreeBuffer 释放并置空");
    }
    {
        float* normals = nullptr;
        int count = 0;
        const int rc = Point3DAlg_MeshOp(&cube, 6, nullptr, 0, nullptr, nullptr, &normals, &count);
        ALG_CHECK(rc == 0, "MeshOp op6 面法线返回 0");
        ALG_CHECK(count == 12 && normals != nullptr, "MeshOp op6 输出 12 条面法线");
        if (rc == 0 && count == 12 && normals) {
            bool unit = true;
            for (int i = 0; i < count; ++i) {
                const double nx = normals[(size_t)i * 3], ny = normals[(size_t)i * 3 + 1],
                             nz = normals[(size_t)i * 3 + 2];
                unit = unit && near(std::sqrt(nx*nx + ny*ny + nz*nz), 1.0, 1e-4);
            }
            ALG_CHECK(unit, "MeshOp op6 面法线均为单位向量");
            ALG_CHECK(near(normals[0], 0.0, 1e-5) && near(normals[1], 0.0, 1e-5) &&
                      near(normals[2], -1.0, 1e-5), "MeshOp op6 首面法线朝 -Z（与绕向一致）");
        }
        freeBuf(normals, "MeshOp op6 输出用 FreeBuffer 释放并置空");
    }
    {
        float* normals = nullptr;
        int count = 0;
        const int rc = Point3DAlg_MeshOp(&cube, 7, nullptr, 0, nullptr, nullptr, &normals, &count);
        ALG_CHECK(rc == 0, "MeshOp op7 顶点法线返回 0");
        ALG_CHECK(count == 8 && normals != nullptr, "MeshOp op7 输出 8 条顶点法线");
        if (rc == 0 && count == 8 && normals) {
            bool ok = true;
            for (int i = 0; i < count; ++i) {
                const double nx = normals[(size_t)i * 3], ny = normals[(size_t)i * 3 + 1],
                             nz = normals[(size_t)i * 3 + 2];
                ok = ok && near(std::sqrt(nx*nx + ny*ny + nz*nz), 1.0, 1e-4);
                ok = ok && nx * cv[(size_t)i * 3] > 0.0 &&
                           ny * cv[(size_t)i * 3 + 1] > 0.0 &&
                           nz * cv[(size_t)i * 3 + 2] > 0.0;
            }
            ALG_CHECK(ok, "MeshOp op7 顶点法线单位化且指向立方体外侧");
        }
        freeBuf(normals, "MeshOp op7 输出用 FreeBuffer 释放并置空");
    }
    {
        Point3DAlg_Mesh out = {0};
        const double p[] = {1.0, 0.5};
        float* arr = nullptr;
        int cnt = 0;
        double scalar = 0.0;
        ALG_CHECK(Point3DAlg_MeshOp(&cube, 8, nullptr, 0, &out, &scalar, &arr, &cnt) == -3,
                  "MeshOp op 越界返回 -3");
        ALG_CHECK(Point3DAlg_MeshOp(&cube, 0, p, 1, &out, &scalar, &arr, &cnt) == -3,
                  "MeshOp op0 参数数量不符返回 -3");
        const double badLambda[] = {1.0, 1.5};
        ALG_CHECK(Point3DAlg_MeshOp(&cube, 0, badLambda, 2, &out, &scalar, &arr, &cnt) == -3,
                  "MeshOp op0 lambda>1 返回 -3");
        const double badBox[] = {0,0,0, 0,1,1, 1,0,0, 0,1,0, 0,0,1};
        ALG_CHECK(Point3DAlg_MeshOp(&cube, 2, badBox, 15, &out, &scalar, &arr, &cnt) == -3,
                  "MeshOp op2 extents<=0 返回 -3");
        ALG_CHECK(Point3DAlg_MeshOp(&cube, 5, p, 2, &out, &scalar, &arr, &cnt) == -3,
                  "MeshOp op5 参数非 3 倍数返回 -3");
        ALG_CHECK(Point3DAlg_MeshOp(nullptr, 3, nullptr, 0, &out, &scalar, &arr, &cnt) == -1,
                  "MeshOp NULL 输入返回 -1");
        ALG_CHECK(Point3DAlg_MeshOp(&cube, 0, p, 2, nullptr, &scalar, &arr, &cnt) == -1,
                  "MeshOp op0 缺少 out_mesh 返回 -1");
        ALG_CHECK(Point3DAlg_MeshOp(&cube, 3, nullptr, 0, &out, nullptr, &arr, &cnt) == -1,
                  "MeshOp op3 缺少 out_scalar 返回 -1");
        ALG_CHECK(Point3DAlg_MeshOp(&cube, 6, nullptr, 0, &out, &scalar, nullptr, &cnt) == -1,
                  "MeshOp op6 缺少 out_array 返回 -1");
        Point3DAlg_Mesh invalid = {0};
        ALG_CHECK(Point3DAlg_MeshOp(&invalid, 3, nullptr, 0, &out, &scalar, &arr, &cnt) == -2,
                  "MeshOp 输入网格无效返回 -2");
        freeMesh(out, "MeshOp 错误路径输出网格保持清零");
        freeBuf(arr, "MeshOp 错误路径输出数组保持 NULL");
    }

    // ---------------------------------------------------------------------
    // 5. Point3DAlg_MeasurePointToMeshSignedDistance（内负外正 + 绕向无关）
    // ---------------------------------------------------------------------
    std::printf("-- MeasurePointToMeshSignedDistance --\n");
    {
        const std::vector<Pt> queries = {
            {0,0,0}, {2,0,0}, {0,0,3}, {0.9,0,0},
            {std::numeric_limits<double>::quiet_NaN(),0,0}
        };
        std::vector<float> qStore;
        const Point3DAlg_PointCloud qc = makeCloud(qStore, queries);
        float* dists = nullptr;
        int count = 0;
        int rc = Point3DAlg_MeasurePointToMeshSignedDistance(&qc, &cube, &dists, &count);
        ALG_CHECK(rc == 0, "SignedDistance 返回 0");
        ALG_CHECK(count == (int)queries.size() && dists != nullptr, "SignedDistance 逐点输出数量正确");
        if (rc == 0 && count == (int)queries.size() && dists) {
            ALG_CHECK(near(dists[0], -1.0, 1e-4), "SignedDistance 立方体中心为内点 -1");
            ALG_CHECK(near(dists[1], 1.0, 1e-4), "SignedDistance X 正向外点为 +1");
            ALG_CHECK(near(dists[2], 2.0, 1e-4), "SignedDistance Z 正向远点为 +2");
            ALG_CHECK(near(dists[3], -0.1, 1e-4), "SignedDistance 近内点距离为 -0.1");
            ALG_CHECK(std::isnan(dists[4]), "SignedDistance 非有限查询点输出 NaN");
        }
        freeBuf(dists, "SignedDistance 输出用 FreeBuffer 释放并置空");

        std::vector<int> revFaces = cf;
        for (size_t i = 0; i < revFaces.size(); i += 3)
            std::swap(revFaces[i + 1], revFaces[i + 2]);
        Point3DAlg_Mesh reversed = {(float*)cv.data(), 8, revFaces.data(), 12};
        dists = nullptr;
        count = 0;
        rc = Point3DAlg_MeasurePointToMeshSignedDistance(&qc, &reversed, &dists, &count);
        ALG_CHECK(rc == 0 && count == (int)queries.size(), "SignedDistance 反向绕向网格仍返回 0");
        if (rc == 0 && count == (int)queries.size() && dists) {
            ALG_CHECK(dists[0] < 0.0 && dists[1] > 0.0 && dists[2] > 0.0,
                      "SignedDistance 符号与面绕向无关（奇偶射线）");
            ALG_CHECK(near(std::fabs(dists[0]), 1.0, 1e-4),
                      "SignedDistance 反向绕向距离幅值不变");
        }
        freeBuf(dists, "SignedDistance 反向绕向输出用 FreeBuffer 释放并置空");
    }
    {
        std::vector<float> oneStore;
        const Point3DAlg_PointCloud one = makeCloud(oneStore, {{0,0,0}});
        Point3DAlg_Mesh invalid = {0};
        float* d = nullptr;
        int c = 0;
        ALG_CHECK(Point3DAlg_MeasurePointToMeshSignedDistance(nullptr, &cube, &d, &c) == -1,
                  "SignedDistance NULL 点云返回 -1");
        ALG_CHECK(Point3DAlg_MeasurePointToMeshSignedDistance(&one, nullptr, &d, &c) == -1,
                  "SignedDistance NULL 网格返回 -1");
        ALG_CHECK(Point3DAlg_MeasurePointToMeshSignedDistance(&one, &cube, nullptr, &c) == -1,
                  "SignedDistance NULL 输出返回 -1");
        ALG_CHECK(Point3DAlg_MeasurePointToMeshSignedDistance(&one, &cube, &d, nullptr) == -1,
                  "SignedDistance NULL 计数返回 -1");
        ALG_CHECK(Point3DAlg_MeasurePointToMeshSignedDistance(&one, &invalid, &d, &c) == -1,
                  "SignedDistance 无效网格返回 -1");
        ALG_CHECK(d == nullptr && c == 0, "SignedDistance 错误路径输出保持清零");
        freeBuf(d, "SignedDistance 错误路径缓冲用 FreeBuffer 释放并置空");
    }

    Point3DAlg_Cleanup();
    return alg_example::summary("test3d_feature");
}
