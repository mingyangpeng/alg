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

// ---------------- 配准策略（键盘 1..10 直接映射；int 取值 1..10） ----------------
//
// 策略清单：Point3DAlg_RegistRun 依据 session->strategy（或
// Point3DAlg_RegistSetStrategy 的 strategy 入参）选择算法，取值必须是下表之一。
//
//  值 | 枚举名                          | 算法（底层调用）             | 输入要求 / 适用场景
//  1 | POINT3DALG_REGIST_ICP_P2P       | ICP 点到点                  | 初值接近真值、重叠区大；通用精配准
//  2 | POINT3DALG_REGIST_ICP_P2PL      | ICP 点到面（K=20 估法向）   | 面状重叠；平坦区奇异时自动回退到值 1
//  3 | POINT3DALG_REGIST_GICP          | 广义 ICP（协方差）          | 点密度不均 / 有噪声；使用全部 RegistParams
//  4 | POINT3DALG_REGIST_FPFH_RANSAC   | FPFH 描述子 + RANSAC        | 初值偏差较大的粗配准；需足够重叠区
//  5 | POINT3DALG_REGIST_NDT           | 正态分布变换（NDT）         | 大初值偏差、密度不均；体素边长 = max(对应距离, 1.0) mm
//  6 | POINT3DALG_REGIST_PCA           | PCA 主轴对齐                | 仅方向粗对齐，不保证精细配准
//  7 | POINT3DALG_REGIST_MULTISCALE    | 多尺度（金字塔）ICP         | 大位移 + 精细收尾；三级体素 = 对应距离 × {2, 0.8, 0.3} mm
//  8 | POINT3DALG_REGIST_ICP_ROBUST_HUBER | 稳健 ICP（Huber 核，1.11.0） | 离群点混合场景（软降权）；对应距离硬截断 = max_corr
//  9 | POINT3DALG_REGIST_ICP_ROBUST_TUKEY | 稳健 ICP（Tukey 核，1.11.0） | 重离群场景（超核带宽对应点当轮剔除）
// 10 | POINT3DALG_REGIST_GLOBAL_FEATURE | 全局特征配准（1.12.0）    | 无初值/大位姿未知；体素下采样→半径法线→FPFH→SAC-IA，
//    |                                    |                             | 只求粗位姿，结果仍需 1/3/7 精修
//
// 说明：值 1/2/3/5/7 以 s->transform 为初值做迭代精配准，受
// Point3DAlg_RegistParams 全部字段约束；值 4/6/10 为粗配准（不使用 s->transform
// 初值），结果仍需用值 1/3/7 精修。表中"对应距离"= params.max_correspondence_dist
// （mm）。表外取值：RegistRun 返回 ALGO_ERR_PARAM；RegistStrategyName 写入 "Unknown"。
enum Point3DAlg_RegistStrategy {
    POINT3DALG_REGIST_ICP_P2P    = 1,
    POINT3DALG_REGIST_ICP_P2PL   = 2,
    POINT3DALG_REGIST_GICP       = 3,
    POINT3DALG_REGIST_FPFH_RANSAC= 4,
    POINT3DALG_REGIST_NDT        = 5,
    POINT3DALG_REGIST_PCA        = 6,
    POINT3DALG_REGIST_MULTISCALE = 7,
    POINT3DALG_REGIST_ICP_ROBUST_HUBER = 8,   /* 1.11.0：稳健 ICP（Huber 核）——离群混合场景 */
    POINT3DALG_REGIST_ICP_ROBUST_TUKEY = 9,   /* 1.11.0：稳健 ICP（Tukey 核，硬降权重）——重离群场景 */
    POINT3DALG_REGIST_GLOBAL_FEATURE   = 10   /* 1.12.0：全局特征配准（FPFH + SAC-IA 粗配准） */
};

// ---------------- POD 结构（C 兼容，无构造函数） ----------------

typedef struct Point3DAlg_RegistSession {
    float  transform[16];       /* 当前累积变换（源 → 目标），4x4 行主序 float[16]：
                                   元素 transform[row*4+col]；左上 3x3 为旋转（无量纲），
                                   transform[3]/[7]/[11] 为平移 X/Y/Z（mm） */
    int    strategy;            /* 配准策略，取值 1..10（见上方策略清单表） */
    int    iteration;           /* 已完成的配准步数（次）；由 RegistRun 递增 */
    double best_fitness;        /* 历史最优 fitness（0~1；-1 = 未评估） */
    double best_rmse;           /* 历史最优内点 RMSE（mm；-1 = 未评估） */
} Point3DAlg_RegistSession;

typedef struct Point3DAlg_RegistStep {
    Point3DAlg_RegistSession next;  /* 本步之后的会话状态（纯函数，不改入参 s） */
    double fitness;             /* 本步 fitness（0~1）；<0 表示本次无有效结果 */
    double inlier_rmse;         /* 本步内点 RMSE（mm；<0 = 未评估） */
    int    improved;            /* 1 = 刷新历史最优；0 = 未刷新 */
    char   message[128];        /* 结果描述，UTF-8，固定 128 字节，超出截断并含结尾 NUL */
} Point3DAlg_RegistStep;

typedef struct Point3DAlg_RegistParams {
    double max_correspondence_dist;  /* 对应点搜索半径（mm），须 >0；<=0 时按目标点云
                                      最近邻间距×4 自适应，并夹到 [0.05, 20] mm */
    int    max_iteration;       /* 最大迭代次数（次），须 >=1；默认 60 */
    double transform_epsilon;   /* 相邻变换差收敛阈值（无量纲，对应矩阵元素差），默认 1e-8 */
    double fitness_epsilon;     /* 适应度收敛阈值（无量纲，fitness 变化量），默认 1e-6 */
} Point3DAlg_RegistParams;

// ---------------- 默认值（替代原构造函数） ----------------

/* 初始化会话为单位阵 / 策略 1（ICP_P2P）/ iteration=0 / fitness=-1 / rmse=-1。
 * [out] out 非空即被整体覆盖写入；调用方无需预先初始化。
 * 返回：ALGO_OK=成功；ALGO_ERR_NULL=out 为 NULL。 */
POINT3DALG_EXPORT int Point3DAlg_RegistSessionInit(Point3DAlg_RegistSession* out);

/* 初始化配准参数：max_correspondence_dist=0（自适应）/ max_iteration=60 /
 * transform_epsilon=1e-8 / fitness_epsilon=1e-6。
 * [out] out 非空即被整体覆盖写入；调用方可在返回后按需改写各字段。
 * 返回：ALGO_OK=成功；ALGO_ERR_NULL=out 为 NULL。 */
POINT3DALG_EXPORT int Point3DAlg_RegistParamsInit(Point3DAlg_RegistParams* out);

// =====================================================================
// 操作（全部纯函数：不改入参，结果写入 out）
// =====================================================================

/* 策略名写入调用方缓冲（截断到 cap-1 字符，含结尾 NUL）。
 * [in]  strategy  策略值，取值 1..10（见上方策略清单表）；表外值写入 "Unknown"
 * [out] buf       调用方提供的 char 缓冲，长度至少 cap 字节，接收 UTF-8 策略名
 * [in]  cap       buf 容量（字节数），必须 >0；不足时名字被截断
 * 返回：ALGO_OK=成功（含表外值，写 "Unknown"）；ALGO_ERR_NULL=buf 为 NULL 或 cap<=0。
 * 示例：char name[32]; Point3DAlg_RegistStrategyName(POINT3DALG_REGIST_GICP, name, sizeof(name));
 *       // name = "GICP" */
POINT3DALG_EXPORT int Point3DAlg_RegistStrategyName(int strategy, char* buf, int32_t cap);

/* 手动平移（目标坐标系下增量左乘 s->transform）。
 * [in]  s      当前会话（只读），其 transform 作为基准
 * [in]  dx,dy,dz  沿目标坐标系 X/Y/Z 的平移增量（mm），正值沿轴正向
 * [out] out    输出步骤；out->next.transform = T(dx,dy,dz) × s->transform
 * 返回：ALGO_OK=成功；ALGO_ERR_NULL=s 或 out 为 NULL；
 *       ALGO_ERR_MEM=内存不足；ALGO_ERR_EXCEPTION=未预期异常（Protected 兜底）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistTranslate(const Point3DAlg_RegistSession* s,
                                                double dx, double dy, double dz,
                                                Point3DAlg_RegistStep* out);

/* 手动旋转（目标坐标系下绕世界轴，右手定则，左乘 s->transform）。
 * [in]  s          当前会话（只读）
 * [in]  axis       旋转轴编号：0=X，1=Y，2=Z；表外值按 2（Z 轴）处理
 * [in]  angle_deg  旋转角度（度），正值按右手定则绕 axis 正向
 * [out] out        输出步骤；out->next.transform = R(axis, angle_deg) × s->transform
 * 返回：ALGO_OK=成功；ALGO_ERR_NULL=s 或 out 为 NULL；
 *       ALGO_ERR_MEM=内存不足；ALGO_ERR_EXCEPTION=未预期异常（Protected 兜底）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistRotate(const Point3DAlg_RegistSession* s,
                                             int axis, double angle_deg,
                                             Point3DAlg_RegistStep* out);

/* 绕指定中心点旋转（T(pivot) × R × T(-pivot) × s->transform）。
 * [in]  s          当前会话（只读）
 * [in]  pivot      3 元素 double 数组，旋转中心 XYZ（mm）；数组长度必须 >=3
 * [in]  axis       旋转轴编号：0=X，1=Y，2=Z；表外值按 2（Z 轴）处理
 * [in]  angle_deg  旋转角度（度），正值按右手定则
 * [out] out        输出步骤
 * 返回：ALGO_OK=成功；ALGO_ERR_NULL=s / pivot / out 任一为 NULL；
 *       ALGO_ERR_MEM=内存不足；ALGO_ERR_EXCEPTION=未预期异常（Protected 兜底）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistRotateAround(const Point3DAlg_RegistSession* s,
                                                   const double pivot[3],
                                                   int axis, double angle_deg,
                                                   Point3DAlg_RegistStep* out);

/* 重置为单位阵（平移 0 mm、旋转恒等），strategy/iteration 沿用入参 s 的值。
 * [in]  s   当前会话（只读）
 * [out] out 输出步骤；out->next.transform 为单位阵
 * 返回：ALGO_OK=成功；ALGO_ERR_NULL=s 或 out 为 NULL；
 *       ALGO_ERR_MEM=内存不足；ALGO_ERR_EXCEPTION=未预期异常（Protected 兜底）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistReset(const Point3DAlg_RegistSession* s,
                                            Point3DAlg_RegistStep* out);

/* 切换策略（仅改写 out->next.strategy，其余字段沿用 s）。
 * [in]  s        当前会话（只读）
 * [in]  strategy 新策略，取值 1..10（见上方策略清单表）；表外值仍写入 out->next.strategy，
 *                后续 RegistRun 会以 ALGO_ERR_PARAM 拒绝
 * [out] out      输出步骤
 * 返回：ALGO_OK=成功（含表外值）；ALGO_ERR_NULL=s 或 out 为 NULL；
 *       ALGO_ERR_MEM=内存不足；ALGO_ERR_EXCEPTION=未预期异常（Protected 兜底）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistSetStrategy(const Point3DAlg_RegistSession* s,
                                                  int strategy,
                                                  Point3DAlg_RegistStep* out);

/* 执行一次配准（迭代类策略以 s->transform 为初值；strategy 4=FPFH+RANSAC /
 * 6=PCA-主轴 / 10=GlobalFeature 属纯粗配准，**不读**该初值，由点云自身特征/
 * 主轴估计初始位姿）。source/target 只读。
 * 功能：求"源点云 → 目标点云"的最优刚体变换，输出变换矩阵与配准质量指标；
 *   本函数**不产出变换后的点云**——需要变换后点云时，另调
 *   Point3DAlg_RegistApplyTransform(source, out->next.transform, &cloud)。
 *   拆成两步是为了保持本函数为纯函数（不改入参 s、易回放/undo），且让同一
 *   矩阵可套用到任意点云（不只是 source）。
 * 输出总览（out 的各个字段，一次调用全部回填）：
 *   out->next.transform  4x4 行主序 float[16]，源→目标；平移项单位 mm
 *   out->next.iteration  已完成的配准步数（次）
 *   out->fitness         0~1，越接近 1 配准越好；<0 = 本次无有效结果
 *   out->inlier_rmse     内点均方根误差（mm）；<0 = 未评估
 *   out->improved        1 = 刷新历史最优，0 = 未刷新
 *   out->message         结果描述（UTF-8，128 字节定长）
 *   内存：out 为调用方栈上结构体，本函数不 malloc；失败时 out->next 保持
 *   入参 s 的值、fitness/rmse 置 -1，调用方按返回码判别后再取用。
 * [in]  s       当前会话，提供初值 transform 与 strategy（1..10，见策略清单表）
 * [in]  source  源点云（待配准），xyz 为 float[count*3]，单位 mm，非空
 * [in]  target  目标点云（基准），xyz 为 float[count*3]，单位 mm，非空
 * [in]  params  配准参数（用 RegistParamsInit 取默认值后按需改写），非空
 * [out] out     输出步骤：next.transform=新变换，fitness=0~1，inlier_rmse=mm，
 *               improved=1 表示刷新历史最优；失败时 next 保持入参 s 的初值
 * 返回：ALGO_OK=成功；ALGO_ERR_NULL=s/source/target/params/out 任一为 NULL；
 *       ALGO_ERR_EMPTY=点云为空 / FPFH+RANSAC 或 PCA 失败 / 变换含 NaN；
 *       ALGO_ERR_PARAM=strategy 为表外值；
 *       ALGO_ERR_MEM=内存不足；ALGO_ERR_EXCEPTION=未预期异常（Protected 兜底）。
 * 示例：
 *   Point3DAlg_RegistSession s; Point3DAlg_RegistSessionInit(&s);
 *   Point3DAlg_RegistParams p;  Point3DAlg_RegistParamsInit(&p);
 *   s.strategy = POINT3DALG_REGIST_GICP;
 *   Point3DAlg_RegistStep step;
 *   int rc = Point3DAlg_RegistRun(&s, &src_cloud, &dst_cloud, &p, &step);
 *   if (rc == ALGO_OK) {
 *     s = step.next;                    // 累积；纯函数不改入参 s
 *     printf("fitness=%f rmse=%fmm\n", step.fitness, step.inlier_rmse);
 *     Point3DAlg_PointCloud aligned;
 *     rc = Point3DAlg_RegistApplyTransform(&src_cloud, step.next.transform,
 *                                          &aligned);   // 求变换后的点云
 *     if (rc == ALGO_OK) { ...使用 aligned...; Point3DAlg_FreeCloud(&aligned); }
 *   } */
POINT3DALG_EXPORT int Point3DAlg_RegistRun(const Point3DAlg_RegistSession* s,
                                          const Point3DAlg_PointCloud* source,
                                          const Point3DAlg_PointCloud* target,
                                          const Point3DAlg_RegistParams* params,
                                          Point3DAlg_RegistStep* out);

// =====================================================================
// 工具函数
// =====================================================================

/* 应用变换到点云（ICP 链路的第二步：把 RegistRun 求得的矩阵套到点云上）。
 * 输入 transform：ICP 链路中直接传 Point3DAlg_RegistRun 的
 *   step.next.transform；也可传 RegistTool 导出的任意 4x4 行主序矩阵。
 * 本函数只做矩阵乘法，不做配准；与 RegistRun 组合才得到"变换后的点云"。
 * out 由本函数 malloc（float xyz，mm），必须用 Point3DAlg_FreeCloud 释放。
 * [in]  cloud     输入点云，xyz 为 float[count*3]（mm），非空
 * [in]  transform 4x4 行主序 float[16]，旋转无量纲、平移项单位 mm
 * [out] out       非空即被覆盖；成功时 out->xyz 为 malloc 副本、out->count 为点数；
 *                 失败时 out->xyz=NULL、out->count=0
 * 返回：ALGO_OK=成功；ALGO_ERR_NULL=cloud / transform / out 任一为 NULL；
 *       ALGO_ERR_EMPTY=输入点云为空；ALGO_ERR_MEM=内存不足；
 *       ALGO_ERR_EXCEPTION=未预期异常（Protected 兜底）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistApplyTransform(const Point3DAlg_PointCloud* cloud,
                                                     const float transform[16],
                                                     Point3DAlg_PointCloud* out);

/* 单位阵判定：逐元素比较 |transform[i] - I[i]| <= eps，结果写入 *out（1=是，0=否）。
 * [in]  transform 4x4 行主序 float[16]；旋转无量纲、平移项单位 mm
 * [in]  eps       逐元素容差（与矩阵元素同量纲；建议 1e-6，传 0 = 精确相等）
 * [out] out       非空即被覆盖为 1 或 0
 * 返回：ALGO_OK=成功；ALGO_ERR_NULL=transform 或 out 为 NULL。 */
POINT3DALG_EXPORT int Point3DAlg_RegistIsIdentity(const float transform[16], double eps, int* out);

/* 点云平均最近邻间距（取抽样最近邻距离的中位数，单位 mm）。
 * [in]  cloud  输入点云，xyz 为 float[count*3]（mm）
 * [out] out    非空即先写入 1.0 mm；点数 < 2 / 最近邻距离为 0 的退化情形
 *              保持 1.0 mm 并返回 ALGO_OK
 * 返回：ALGO_OK=成功（含退化情形）；ALGO_ERR_NULL=cloud 或 out 为 NULL（*out 已写 1.0）；
 *       ALGO_ERR_MEM=内存不足；ALGO_ERR_EXCEPTION=未预期异常（Protected 兜底）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistEstimateSpacing(const Point3DAlg_PointCloud* cloud,
                                                      double* out);

// ---------------- 变换文件读写 ----------------
// 两种文件格式均由 Save/Load 对称支持，可互相读取：
//   SaveTransform   → 4 行文本，每行 4 个空格分隔的 %.8f（行主序 4x4）
//   SaveTransformFlat → 1 行文本，16 个逗号分隔的 %.6f（行主序展平）
// LoadTransform / ParseTransformText 把所有非数字字符当作分隔符，兼容上述两种
// 格式以及带键名的整行（只取前 16 个数值），不足或超过 16 个数值均判失败。

/* 保存变换为 4 行文本（每行 4 个 %.8f，空格分隔，行主序）。
 * [in] path      输出文件路径，非空非空串；文件被覆盖创建
 * [in] transform 4x4 行主序 float[16]；旋转无量纲、平移项单位 mm
 * 返回：ALGO_OK=写入成功；ALGO_ERR_PARAM=path / transform 为 NULL 或 path 空串；
 *       ALGO_ERR_EMPTY=文件写入失败。 */
POINT3DALG_EXPORT int Point3DAlg_RegistSaveTransform(const char* path, const float transform[16]);

/* 保存变换为单行扁平文本（16 个 %.6f，逗号分隔，行主序），末尾附换行。
 * [in] path      输出文件路径，非空非空串；文件被覆盖创建
 * [in] transform 4x4 行主序 float[16]；旋转无量纲、平移项单位 mm
 * 返回：ALGO_OK=写入成功；ALGO_ERR_PARAM=path / transform 为 NULL 或 path 空串、
 *                          缓冲容量不足；ALGO_ERR_EMPTY=文件写入失败。 */
POINT3DALG_EXPORT int Point3DAlg_RegistSaveTransformFlat(const char* path, const float transform[16]);

/* 从文件读取变换（兼容上面两种格式及带键名的整行，取前 16 个数值）。
 * [in]  path      输入文件路径，非空非空串
 * [out] transform 4x4 行主序 float[16]，旋转无量纲、平移项单位 mm；
 *                 解析失败时本数组内容未定义，调用方不应使用
 * 返回：ALGO_OK=解析成功；ALGO_ERR_PARAM=path / transform 为 NULL 或 path 空串；
 *       ALGO_ERR_EMPTY=文件读取失败；其余错误码来自 ParseTransformText。 */
POINT3DALG_EXPORT int Point3DAlg_RegistLoadTransform(const char* path, float transform[16]);

/* 从内存文本解析变换（非数字字符视为分隔符，取前 16 个数值）。
 * [in]  text      以 NUL 结尾的文本，非空非空串
 * [out] transform 4x4 行主序 float[16]，旋转无量纲、平移项单位 mm；
 *                 数值个数 != 16 时不写入
 * 返回：ALGO_OK=解析成功；ALGO_ERR_PARAM=text / transform 为 NULL、text 空串、
 *       或解析出的数值个数 != 16（少于或多于均失败）。 */
POINT3DALG_EXPORT int Point3DAlg_RegistParseTransformText(const char* text, float transform[16]);

/* 格式化为一行 16 值逗号分隔串（%.6f），写入调用方缓冲（含结尾 NUL）。
 * [in]  transform 4x4 行主序 float[16]；旋转无量纲、平移项单位 mm
 * [out] buf       调用方 char 缓冲，接收 ASCII 串；失败时内容未定义
 * [in]  cap       buf 容量（字节数），必须 >0；不足时返回 ALGO_ERR_PARAM
 * 返回：ALGO_OK=成功；ALGO_ERR_NULL=transform / buf 为 NULL 或 cap<=0；
 *       ALGO_ERR_PARAM=cap 不足以容纳全部 16 个值及结尾 NUL。 */
POINT3DALG_EXPORT int Point3DAlg_RegistFormatFlat(const float transform[16], char* buf, int32_t cap);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif // POINT3DALG_REGIST_H
