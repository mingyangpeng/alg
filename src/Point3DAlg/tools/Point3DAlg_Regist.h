#ifndef POINT3DALG_REGIST_H
#define POINT3DALG_REGIST_H

// Point3DAlg_Regist —— 点云配准算法层（纯函数，零 UI）。
//
// 设计要点：
//   * 纯函数：所有操作显式传入/返回状态，便于测试、回放、undo，也天然兼容
//     ComUI 算子"每次执行新建实例"的约束；
//   * 变换统一 4x4 行主序 float[16]，与 CloudProcessor::transApplyMatrix
//     和 ComUI 节点参数格式一致，零转换；
//   * 底层算子走 ShapelyAlg::CloudProcessor，不重复实现；
//   * 本文件不 include 任何 visualization / PCL / STL 头（UI 在 RegistTool.cpp）。
//
// 边界口径（G2 / E1）：15 个函数 + 3 个结构全部 C 化。
//   - 函数返回 int 错误码（AlgoTypes.h 的 ALGO_OK / ALGO_ERR_*）；
//   - 结构体一律指针传入/传出，去构造函数、去 std::string；
//   - 点云用 const Point3DAlg_PointCloud* 入参；结果点云由本函数 malloc，
//     调用方用 Point3DAlg_FreeCloud 释放；
//   - 字符串用 (char* buf, int32_t cap) 调用方缓冲；
//   - 函数名不变、C++ 修饰名消失，新增同名 extern "C" 符号。

#include "AlgExport.h"
#include "AlgoTypes.h"
#include "../include/Point3DAlg_api.h"   /* Point3DAlg_PointCloud / FreeCloud */

#ifdef __cplusplus
extern "C" {
#endif

// ---------------- 配准策略（键盘 1..7 直接映射） ----------------
enum Point3DAlg_RegistStrategy {
    POINT3DALG_REGIST_ICP_P2P    = 1,
    POINT3DALG_REGIST_ICP_P2PL   = 2,
    POINT3DALG_REGIST_GICP       = 3,
    POINT3DALG_REGIST_FPFH_RANSAC= 4,
    POINT3DALG_REGIST_NDT        = 5,
    POINT3DALG_REGIST_PCA        = 6,
    POINT3DALG_REGIST_MULTISCALE = 7
};

// ---------------- POD 结构（C 兼容，无构造函数） ----------------

typedef struct Point3DAlg_RegistSession {
    float  transform[16];       /* 当前累积变换（源 → 目标），行主序 */
    int    strategy;
    int    iteration;
    double best_fitness;        /* 历史最优 fitness（0~1；-1 = 未评估） */
    double best_rmse;
} Point3DAlg_RegistSession;

typedef struct Point3DAlg_RegistStep {
    Point3DAlg_RegistSession next;
    double fitness;             /* <0 表示本次无有效结果 */
    double inlier_rmse;
    int    improved;            /* 1 = 刷新历史最优 */
    char   message[128];        /* 人话描述，UTF-8，超出截断 */
} Point3DAlg_RegistStep;

typedef struct Point3DAlg_RegistParams {
    double max_correspondence_dist;  /* <=0 时按点云间距自适应 */
    int    max_iteration;
    double transform_epsilon;
    double fitness_epsilon;
} Point3DAlg_RegistParams;

// ---------------- 默认值（替代原构造函数） ----------------

/* 单位阵 / 策略 1 / fitness=-1。返回 ALGO_OK 或 ALGO_ERR_NULL。 */
POINT3DALG_EXPORT int Point3DAlg_RegistSessionInit(Point3DAlg_RegistSession* out);

/* max_correspondence_dist=0 / max_iteration=60 / 1e-8 / 1e-6。 */
POINT3DALG_EXPORT int Point3DAlg_RegistParamsInit(Point3DAlg_RegistParams* out);

// =====================================================================
// 操作（全部纯函数：不改入参，结果写入 out）
// =====================================================================

/* 策略名写入调用方缓冲（截断到 cap-1 字符，含结尾 NUL）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistStrategyName(int strategy, char* buf, int32_t cap);

/* 手动平移（目标坐标系下增量左乘）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistTranslate(const Point3DAlg_RegistSession* s,
                                                double dx, double dy, double dz,
                                                Point3DAlg_RegistStep* out);

/* 手动旋转（目标坐标系下绕世界轴；axis 0=X 1=Y 2=Z）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistRotate(const Point3DAlg_RegistSession* s,
                                             int axis, double angle_deg,
                                             Point3DAlg_RegistStep* out);

/* 绕指定中心点旋转（pivot 为 3 元素数组）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistRotateAround(const Point3DAlg_RegistSession* s,
                                                   const double pivot[3],
                                                   int axis, double angle_deg,
                                                   Point3DAlg_RegistStep* out);

/* 重置为单位阵。 */
POINT3DALG_EXPORT int Point3DAlg_RegistReset(const Point3DAlg_RegistSession* s,
                                            Point3DAlg_RegistStep* out);

/* 切换策略。 */
POINT3DALG_EXPORT int Point3DAlg_RegistSetStrategy(const Point3DAlg_RegistSession* s,
                                                  int strategy,
                                                  Point3DAlg_RegistStep* out);

/* 执行一次配准（以 s->transform 为初值）。source/target 只读；
 * out->next.transform 为配准后的新变换。 */
POINT3DALG_EXPORT int Point3DAlg_RegistRun(const Point3DAlg_RegistSession* s,
                                          const Point3DAlg_PointCloud* source,
                                          const Point3DAlg_PointCloud* target,
                                          const Point3DAlg_RegistParams* params,
                                          Point3DAlg_RegistStep* out);

// =====================================================================
// 工具函数
// =====================================================================

/* 应用变换到点云：out 由本函数 malloc（float xyz），用 Point3DAlg_FreeCloud 释放。 */
POINT3DALG_EXPORT int Point3DAlg_RegistApplyTransform(const Point3DAlg_PointCloud* cloud,
                                                     const float transform[16],
                                                     Point3DAlg_PointCloud* out);

/* 单位阵判定：结果写入 *out（1/0）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistIsIdentity(const float transform[16], double eps, int* out);

/* 点云平均最近邻间距（退化/空云返回 1.0）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistEstimateSpacing(const Point3DAlg_PointCloud* cloud,
                                                      double* out);

// ---------------- 变换文件读写 ----------------

POINT3DALG_EXPORT int Point3DAlg_RegistSaveTransform(const char* path, const float transform[16]);
POINT3DALG_EXPORT int Point3DAlg_RegistSaveTransformFlat(const char* path, const float transform[16]);
POINT3DALG_EXPORT int Point3DAlg_RegistLoadTransform(const char* path, float transform[16]);
POINT3DALG_EXPORT int Point3DAlg_RegistParseTransformText(const char* text, float transform[16]);

/* 格式化为一行 16 值逗号分隔串，写入调用方缓冲（含结尾 NUL）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistFormatFlat(const float transform[16], char* buf, int32_t cap);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif // POINT3DALG_REGIST_H
