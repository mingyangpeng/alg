#ifndef BUSINESSALG_API_H
#define BUSINESSALG_API_H

#include "AlgExport.h"
#include "AlgoTypes.h"

#ifdef __cplusplus
extern "C" {
#endif

// 业务层公共 C 接口。
//
// 定位：本模块只做"业务流程编排"——原子能力（几何运算 / 点云算子 / 图像算子）
//       全部来自基础模块：
//         Shapely2DCore —— 二维几何 / 图像基础算子（GEOS + OpenCV，零 PCL）
//         Shapely3DCore —— 三维点云基础算子（PCL）
//         Point3DAlg    —— SICK 扫描读取、点云生成与 3D 量测
//         Image2DAlg    —— 图像读取与 2D 量测
//       业务层负责：参数校验、流程串联、业务语义判定、结果组装。
//
// 新增算子步骤：
//   1. 在本头文件加 BUSINESSALG_EXPORT 声明，并在声明上方紧邻加 @comui-node 标注
//      （method 必须与导出名逐字一致）；
//   2. 在 src/BusinessAlg/*.cpp 实现——只编排既有能力（Point3DAlg / Image2DAlg /
//      Shapely2DCore / Shapely3DCore），算法一行不写；
//   3. 同步 docs/接口文档.md、docs/_coverage_matrix.md 与 docs/待开发接口.md。
//
// 现有算子：
//   BusinessAlg_ComputeRegionRatio  实现见 src/BusinessAlg/BusinessAlg_Region.cpp
//   BusinessAlg_BumpNgCheck        实现见 src/BusinessAlg/BusinessAlg_BumpNgCheck.cpp
// 本仓库不含 ComUI 集成层运行时代码：@comui-node 标注是节点声明的唯一事实源，
// 参数解包与输出打包由宿主侧完成；不生成 *.node.json。

// ---------------- 同构建矩阵握手（G2 / §3.4） ----------------

/* Init 握手：调用本模块运行时实际加载的两个能力层 DLL（Image2DAlg、Point3DAlg）
 * 的 GetAbiVersion / GetBuildInfo，任一不等即返回 ALGO_ERR_PARAM 并写日志（REL4）。
 * CommonAlg 与两个 Core（Shapely2DCore / Shapely3DCore）未逐项比对，其 ABI 一致性
 * 由同构建矩阵整组发布保障（架构设计 §3.4）。幂等（std::once_flag 只跑一次并缓存
 * 结果）；宿主未调用时，ComputeRegionRatio 入口补做一次。 */
BUSINESSALG_EXPORT int BusinessAlg_Init(void);

/* 本 DLL 编译时锁定的 ABI 版本（ALGO_ABI_VERSION，初始 1）。
 * 宿主/能力层 Init 握手逐项比对；不等即拒绝服务（REL4）。 */
BUSINESSALG_EXPORT uint32_t BusinessAlg_GetAbiVersion(void);

/* 构建信息静态字符串（编译器版本、运行时库、C++ 标准、第三方版本、ABI 版本）。
 * 静态存储，无需释放；同构建矩阵下 6 个 DLL 的串逐项一致（§3.4）。 */
BUSINESSALG_EXPORT const char* BusinessAlg_GetBuildInfo(void);

// @comui-node-begin
// {
//   "node": {"id":"business.region.ratio","name":"区域缺陷率统计","group":"业务算子","category":"处理","description":"点云按高度区间(Z 向切片带)过滤后 XY 凸包，与 ROI 矩形求交计算缺陷面积占比；ABI v1 无数值输出端口，结果并入节点消息输出"},
//   "method": "BusinessAlg_ComputeRegionRatio",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"min_z","label":"高度下限(mm)","type":"number","default":0.0,"description":"缺陷高度过滤下限（mm；Z 向切片带）"},
//     {"name":"max_z","label":"高度上限(mm)","type":"number","default":10.0,"description":"缺陷高度过滤上限（mm）"},
//     {"name":"roi_x","label":"ROI 左下角X(mm)","type":"number","default":0.0,"description":"ROI 矩形左下角 X（mm；与点云 XY 同系）"},
//     {"name":"roi_y","label":"ROI 左下角Y(mm)","type":"number","default":0.0,"description":"ROI 矩形左下角 Y（mm；与点云 XY 同系）"},
//     {"name":"roi_w","label":"ROI 宽(mm)","type":"number","default":100.0,"min":0.001,"description":"ROI 宽（mm）"},
//     {"name":"roi_h","label":"ROI 高(mm)","type":"number","default":100.0,"min":0.001,"description":"ROI 高（mm）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/BusinessAlg/include/BusinessAlg_api.h", "src/BusinessAlg/BusinessAlg_Region.cpp", "src/AlgExport.h", "src/Shapely3DCore/include/StereoCore.h", "src/Shapely2DCore/include/Geom.h", "src/Shapely2DCore/include/Types.h", "src/Shapely3DCore/include/Types.h", "src/Image2DAlg/include/Image2DAlg_api.h", "src/Point3DAlg/include/Point3DAlg_api.h", "src/CommonAlg/include/CommonAlg_api.h", "src/CommonAlg/include/CommonAlg_Log.h"], "includes": ["src","src/Shapely2DCore/include","src/Shapely3DCore/include","src/BusinessAlg"]}
// }
// @comui-node-end

// ---------------- 算子：区域缺陷率统计 ----------------
/* 区域缺陷率统计：点云按 Z 高度带切片 → XY 投影凸包 → 与 ROI 矩形求交 → 交面积与占比。
 * 本模块的跨维编排范式（3D 点云 → L1 凸包点列 → L2 GEOS 面运算），用于验证跨模块组合与链接。
 *
 * 功能：保留 z ∈ [min_z,max_z] 的点，投影到 XY 取凸包，再与轴对齐 ROI 矩形求交，
 *   输出交面积及其占 ROI 名义面积的比例。ROI 的 roi_x/roi_y 是矩形**左下角**（mm，
 *   与点云 XY 同系同单位）。**不做**：不判缺陷连通域（凸包把离散点之间的空隙一并
 *   包入面积，得到的是包络占比而非缺陷点数占比）、不输出缺陷点云或凸包顶点、
 *   不区分 ROI 内外点（求交已隐含裁剪）、不按点数归一。
 *
 * 输出总览（两输出均为调用方提供的 double 出参）：
 *   out_defect_ratio  无量纲 ∈ [0,1] = area / (roi_w × roi_h)；分母用名义矩形面积，
 *                     与有效点数无关；凸包与 ROI 无交集时为 0。
 *   out_area          mm² ∈ [0, roi_w × roi_h] = area(凸包 ∩ ROI)；
 *                     **是与 ROI 求交后的面积，不是原始凸包面积**。
 *   两值在函数入口按 0 初始化后按上述口径回填；凸包与 ROI 无交集不是失败
 *   （0 面积 + 返回 0）。
 *
 * 内存所有权：xyz 为调用方数组，函数只读、不接管；out_defect_ratio / out_area 指向
 *   调用方存储，本函数**不 malloc、不产生任何缓冲**，无需 Free* 释放。
 *
 * 失败状态：
 *   -3   BusinessAlg_Init() 握手失败（依赖 DLL 的 ABI 版本或构建信息不一致）
 *        → 两个输出**均不写**，保持调用方初值，不得据此使用输出。
 *   -1   xyz 或任一输出指针为 NULL，或 count <= 0、roi_w <= 0、roi_h <= 0
 *        → 两个输出**均不写**，保持调用方初值。
 *    2   高度带内无有效点：过滤后点数 < 3 或 XY 全共线，凸包为空
 *        → 两个输出**已被写成 0**，可安全读取（min_z > max_z 也落到这一档，
 *          不单独报错：切片为空即无有效点）。
 *    0   成功，两个输出均已回填。
 *   注：本模块沿用历史约定，-1 同时承载空指针与参数非法（不套用点云计算族的 -3 口径）；
 *   返回值 2 是本接口私有语义，不属全局 -N 错误码族。
 *
 * 调用链示例（读 SICK 点云 → 算区域占比 → 释放）：
 *   float* xyz = NULL;
 *   int n = 0;
 *   if (Point3DAlg_ReadSickCloud("D:/scan/part01", -1, NULL, NULL, &xyz, &n) != 0)
 *       return -1;
 *   double ratio = -1.0, area = -1.0;
 *   int rc = BusinessAlg_ComputeRegionRatio(xyz, n, 0.0, 10.0,
 *                                           0.0, 0.0, 100.0, 100.0,
 *                                           &ratio, &area);
 *   // rc == 0：ratio/area 有效；rc == 2：ratio == area == 0；rc < 0：两值未写
 *   Point3DAlg_FreeBuffer(xyz);
 *   xyz = NULL;
 */
BUSINESSALG_EXPORT int BusinessAlg_ComputeRegionRatio(const float* xyz, int count,
                                                      double min_z, double max_z,
                                                      double roi_x, double roi_y,
                                                      double roi_w, double roi_h,
                                                      double* out_defect_ratio,
                                                      double* out_area);

// ---------------- 算子：bump 高度 NG 判定（基准 vs 被测） ----------------
/* 判定统计（BusinessAlg_BumpNgCheck 的输出结构，宿主把字段并入节点消息）。
 * 全部高度量单位 mm；@comui-node 端口只有 NG 差异点云，数值走消息通道（ABI v1 无数值端口）。 */
typedef struct BusinessAlg_BumpNgStats {
    int    matched;         // 一对一配对数（= 差异点云点数 N）
    int    unmatched_ref;   // 基准中未配上的 bump 数（被测漏测）
    int    unmatched_test;  // 被测中未配上的 bump 数（多出/异物）
    int    ng_count;        // |高度差| > ng_threshold 的配对数
    double ng_ratio;        // ng_count / matched；matched = 0 时为 0
    double dh_mean;         // 高度差均值（h_test − h_ref，正 = 被测偏高）；无配对时为 0
    double dh_rms;          // 高度差 RMS；无配对时为 0
    double dh_max_abs;      // 最大绝对高度差；无配对时为 0
} BusinessAlg_BumpNgStats;

// @comui-node-begin
// {
//   "node": {"id":"business.bump_ng_check","name":"bump高度NG判定","group":"业务算子","category":"处理","description":"业务编排：基准/被测点云各自拟合拱形球顶 bump（Point3DAlg_DomeFit），一对一匹配后按高度差判 NG（Point3DAlg_BumpCompare）；输出每配对一点（z=高度偏差），判定统计（配对数/漏配/NG数/高度差）并入节点消息"},
//   "method": "BusinessAlg_BumpNgCheck",
//   "inputs": [
//     {"name":"基准点云","type":"cloud"},
//     {"name":"被测点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"ng_threshold","label":"NG阈值(mm)","type":"number","default":0.02,"min":0.0,"description":"高度差 NG 阈值（mm；|dh| > 阈值判 NG）"},
//     {"name":"match_radius","label":"XY匹配半径(mm)","type":"number","default":0.3,"min":0.01,"description":"bump 一对一配对搜索半径（mm；两片云 XY 需大致对齐）"},
//     {"name":"height_threshold","label":"bump判定高度(mm)","type":"number","default":0.02,"min":0.0,"description":"球顶拟合的基面分离高度阈值（mm）"},
//     {"name":"cluster_tolerance","label":"bump聚类连通距离(mm)","type":"number","default":0.25,"min":0.01,"description":"球顶拟合的聚类邻域半径（mm）"}
//   ],
//   "outputs": [
//     {"name":"NG差异点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/BusinessAlg/include/BusinessAlg_api.h", "src/BusinessAlg/BusinessAlg_BumpNgCheck.cpp", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_DomeFit.h", "src/Point3DAlg/tools/Point3DAlg_DomeFit.cpp", "src/Shapely3DCore/include/CloudAdapter.hpp", "src/Shapely3DCore/include/Types.h"], "includes": ["src","src/BusinessAlg/include","src/Point3DAlg/tools","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* bump 高度 NG 判定（业务编排）：两片点云各自拟合拱形球顶 bump，一对一匹配后按高度差判 NG。
 * 跨维编排范式之二（3D 点云 → tools 层 bump 语义 → 业务判定）：内核全在 Point3DAlg，
 * 本函数只做参数适配、两路调用与结果打包，算法一行不写。
 *
 * 功能：对 ref_xyz / test_xyz 分别调用 Point3DAlg_DomeFit（共用同一套
 *   height_threshold / cluster_tolerance 拟合拱形球顶）得到两组 bump；再由
 *   Point3DAlg_BumpCompare 按 XY 最近贪心一对一匹配（半径 match_radius），逐对算
 *   高度差 dh = h_test − h_ref，|dh| > ng_threshold 判 NG。边界：
 *   - **不做配准**：两片云 XY 必须已大致对齐（对齐应由宿主前置节点完成），错位超过
 *     match_radius 就整片漏配（unmatched_* 会显著上升，可据此发现）；
 *   - 不做 bump 形状/面积/位置度判定（那是 point3d.bump_report 的口径）；
 *   - 不缓存基准金标准：每次调用现场拟合 ref（同一输入结果确定，可自行缓存上线结果）；
 *   - 不输出单 bump 拟合诊断（球心/半径/RMS 只在 tools 层契约里，业务层不转出）。
 *
 * 输出总览（一次调用全部回填）：
 *   out_xyz   NG 差异点云（float × 3N，x/y/z 交错，点 i = xyz[3i..3i+2]），单位 mm。
 *             **每个配对一点**：x/y = 该配对基准 bump 的 apex XY（mm，与输入同系），
 *             z = 该对高度差 dh（mm，被测 − 基准，正 = 被测偏高）。z **不是**绝对
 *             高度——按 |z| > ng_threshold 上色即得 NG 可视化，也能看整体偏差分布。
 *             配对顺序 = XY 匹配距离升序（最近的对在前，便于取前 N 个最可疑对）。
 *             matched = 0 时为 NULL（0 长度），不是失败（见返回码 0）。
 *   out_count out_xyz 的点数 N（单位：个），恒等于 out_stats->matched。
 *   out_stats 判定统计（BusinessAlg_BumpNgStats）：matched / unmatched_ref /
 *             unmatched_test / ng_count / ng_ratio / dh_mean / dh_rms / dh_max_abs。
 *             matched = 0 时 ng_ratio 与 dh_* 三项均为 0（无配对即无高度差样本）；
 *             漏配两侧分别计数，**不是** NG——NG 只看配上的对。
 *   三路输出分两段：matched = 0 时 out_xyz 仍为 NULL、out_count = 0、out_stats 已回填；
 *   指针/参数非法或 Init 失败时三路一律不写（见「失败状态」）。
 *
 * 内存所有权：ref_xyz / test_xyz 为调用方数组（float × 3count，x/y/z 交错），函数
 *   只读、不接管、不释放；out_stats 指向调用方存储，只写。out_xyz **由本函数
 *   malloc（float × 3N）**，N > 0 时必须用 Point3DAlg_FreeBuffer 释放（NULL 安全；
 *   与 Point3DAlg_ReadSickCloud 的缓冲同族，同一 CRT）。
 *
 * 失败状态（返回码 != 0 时逐输出被置成什么）：
 *   入口动作：指针与参数校验通过后立即把三路输出统一初始化为
 *   {NULL, 0, 全 0 结构}；此后的任何失败都保持这三个值——**不交付半截点云**。
 *   指针/参数非法（-1）与 Init 握手失败（-3）在初始化之前就返回，三路输出
 *   **完全不写**，保持调用方初值。判成功请看返回码 0。
 *   0    成功，三路输出均已回填。matched = 0（两侧都拟合出 bump 但两两超出
 *        match_radius）也走这一档：out_xyz = NULL、out_count = 0，
 *        out_stats.unmatched_ref/unmatched_test 给出两侧漏配数——**这是有效
 *        业务结论，不是失败**，勿按返回码 2 处理。
 *   2    无效检测：ref 与 test 至少一侧 Point3DAlg_DomeFit 未检出任何 valid bump
 *        （空云 / 点数 < 10 / 无高度超阈值点 / 基面拟合失败）→ 三路输出保持全 0；
 *        该档位不区分"哪一侧空"，需要诊断请直接调 Point3DAlg_DomeFit。
 *   -1   指针为 NULL 或参数非法：任一输入/输出指针为 NULL、ref_count <= 0、
 *        test_count <= 0、match_radius <= 0、ng_threshold < 0、height_threshold < 0、
 *        cluster_tolerance <= 0（NaN 亦按非法处理，落入本档）→ 三路输出不写。
 *   -3   BusinessAlg_Init() 握手失败（依赖 DLL 的 ABI 版本或构建信息不一致）
 *        → 三路输出不写。
 *   -4   内存不足：差异点云 malloc 失败 → 三路输出保持全 0（中间缓冲已回收）。
 *   注：本模块沿用历史约定，-1 同时承载空指针与参数非法（不套用点云计算族的 -3
 *   口径）；返回值 2 是本算子私有语义，不属全局 -N 错误码族。
 *
 * 调用链示例（读两片点云 → NG 判定 → 释放差异点云）：
 *   float* ref = NULL;  int n_ref = 0;
 *   float* test = NULL; int n_test = 0;
 *   Point3DAlg_ReadSickCloud("D:/scan/golden", -1, NULL, NULL, &ref, &n_ref);
 *   Point3DAlg_ReadSickCloud("D:/scan/part01", -1, NULL, NULL, &test, &n_test);
 *   float* diff = NULL; int n_diff = 0;
 *   BusinessAlg_BumpNgStats st;
 *   int rc = BusinessAlg_BumpNgCheck(ref, n_ref, test, n_test,
 *                                    0.02, 0.3, 0.02, 0.25,
 *                                    &diff, &n_diff, &st);
 *   // rc == 0 && st.ng_count > 0 → 有 NG 对，diff[3i+2] 为第 i 对高度差 mm
 *   Point3DAlg_FreeBuffer(diff);
 *   Point3DAlg_FreeBuffer(ref);
 *   Point3DAlg_FreeBuffer(test);
 */
BUSINESSALG_EXPORT int BusinessAlg_BumpNgCheck(const float* ref_xyz, int ref_count,
                                              const float* test_xyz, int test_count,
                                              double ng_threshold, double match_radius,
                                              double height_threshold, double cluster_tolerance,
                                              float** out_xyz, int* out_count,
                                              BusinessAlg_BumpNgStats* out_stats);

#ifdef __cplusplus
}
#endif

#endif // BUSINESSALG_API_H
