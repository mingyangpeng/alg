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
//         ShapelyAlg  —— 二/三维几何、图像、点云基础算子
//         Point3DAlg  —— SICK 扫描读取与点云生成
//         Image2DAlg  —— 图像读取
//       业务层负责：参数校验、流程串联、业务语义判定、结果组装。
//
// 新增算子步骤：
//   1. 在 BusinessAlg_comui.cpp 增加 BusinessAlg_ComuiXxx 入口（可编排调用
//      Point3DAlg / Image2DAlg / ShapelyAlg 的工具层与 C 接口）；
//   2. 在此加声明（若需 C 级复用）；
//   3. 添加对应 *.node.json 声明。
//
// 现有算子见 BusinessAlg_comui.cpp 的"算子入口"分隔区。

// ---------------- 同构建矩阵握手（G2 / §3.4） ----------------

/* Init 握手：逐一调用依赖 DLL 的 GetAbiVersion / GetBuildInfo，任一不等
 * 即返回 ALGO_ERR_PARAM 并写日志（REL4）。幂等；宿主未调用时，
 * ComputeRegionRatio 入口用 std::once_flag 补做一次。 */
BUSINESSALG_EXPORT int BusinessAlg_Init(void);

/* 本 DLL 编译时锁定的 ABI 版本（ALGO_ABI_VERSION，初始 1）。
 * 宿主/能力层 Init 握手逐项比对；不等即拒绝服务（REL4）。 */
BUSINESSALG_EXPORT uint32_t BusinessAlg_GetAbiVersion(void);

/* 构建信息静态字符串（编译器版本、运行时库、C++ 标准、第三方版本、ABI 版本）。
 * 静态存储，无需释放；同构建矩阵下 6 个 DLL 的串逐项一致（§3.4）。 */
BUSINESSALG_EXPORT const char* BusinessAlg_GetBuildInfo(void);

// @comui-node-begin
// {
//   "node": {"id":"business.region.ratio","name":"区域缺陷率统计","group":"业务算子","category":"处理","description":"点云按高度区间过滤后 2.5D 投影，与 ROI 求交计算缺陷面积占比；结果并入节点消息输出"},
//   "method": "BusinessAlg_ComputeRegionRatio",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"min_z","label":"高度下限(mm)","type":"number","default":0.0,"description":"缺陷高度过滤下限（mm；Z 向切片带）"},
//     {"name":"max_z","label":"高度上限(mm)","type":"number","default":10.0,"description":"缺陷高度过滤上限（mm）"},
//     {"name":"roi_x","label":"ROI 左上角X(mm)","type":"number","default":0.0,"description":"ROI 左上角 X（mm）"},
//     {"name":"roi_y","label":"ROI 左上角Y(mm)","type":"number","default":0.0,"description":"ROI 左上角 Y（mm）"},
//     {"name":"roi_w","label":"ROI 宽(mm)","type":"number","default":100.0,"min":0.001,"description":"ROI 宽（mm）"},
//     {"name":"roi_h","label":"ROI 高(mm)","type":"number","default":100.0,"min":0.001,"description":"ROI 高（mm）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/BusinessAlg/include/BusinessAlg_api.h", "src/BusinessAlg/BusinessAlg_Region.cpp", "src/AlgExport.h", "src/ShapelyAlg/ShapelyAlg.h", "src/ShapelyAlg/Stereo.h", "src/ShapelyAlg/Geom.h", "src/ShapelyAlg/Types.h", "src/ShapelyAlg/Stereo.cpp", "src/ShapelyAlg/Geom.cpp"], "includes": ["src","src/ShapelyAlg","src/BusinessAlg"]}
// }
// @comui-node-end

// ---------------- 示例算子：区域缺陷率统计 ----------------
// 流程：点云 → 高度过滤(StereoCore) → convexHullXY 点列 → Geom 面 → 区域面积/占比
// 说明：这是骨架示例，用于验证跨模块组合与链接；实际业务算子请按上述步骤追加。
//
// 参数：xyz       交错点云 [x0,y0,z0,x1,y1,z1,...]，长度 == count*3，单位 mm；
//                 调用方持有，函数只读；count 为点数 ∈ [1,+∞)
//       min_z     高度过滤下界（mm），须满足 min_z <= max_z
//       max_z     高度过滤上界（mm），闭区间 [min_z,max_z]
//       roi_x/y   ROI 矩形左下角坐标（mm，分别与 x/y 轴同单位）
//       roi_w/h   ROI 矩形宽/高（mm），均须 > 0
// 输出：out_defect_ratio  ROI 内有效点凸包面积 / ROI 面积，值域 [0,1]；
//                         无有效点时返回 0
//       out_area         有效点投影凸包面积（mm²）；凸包与 ROI 无交集时为 0
// 返回：0   成功
//      -1   空指针或参数非法（xyz/输出指针为 NULL、count <= 0、min_z > max_z、
//           roi_w <= 0 或 roi_h <= 0；本模块沿用历史约定，-1 同时承载空指针与参数非法）
//       2   高度带内无有效点（filterByZRange 后 projectTo2D 为空）
//     凸包与 ROI 无交集不报错，area 为 0 且仍返回 0（本接口沿用历史正值约定，
//     非全局 -N 错误码族）
BUSINESSALG_EXPORT int BusinessAlg_ComputeRegionRatio(const float* xyz, int count,
                                                      double min_z, double max_z,
                                                      double roi_x, double roi_y,
                                                      double roi_w, double roi_h,
                                                      double* out_defect_ratio,
                                                      double* out_area);

#ifdef __cplusplus
}
#endif

#endif // BUSINESSALG_API_H


// ==========================================================================
// ComUI 节点声明（无独立 C API，由业务层组合实现）
// 以下节点标注从 integration/comui 迁移至此，作为节点声明的唯一事实源。
// ==========================================================================

// @comui-node-begin
// {
//   "node": {"id":"business.bump_ng_check","name":"bump高度NG判定","group":"业务算子","category":"处理","description":"业务编排示例：基准/被测点云各自拟合拱形球顶 bump（Point3DAlg_DomeFit），一对一匹配后按高度差判 NG（Point3DAlg_BumpCompare）；输出每配对一点（z=高度偏差）+ 判定统计"},
//   "method": "BusinessAlg_ComuiBumpNgCheck",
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
//   "source": {"files": ["src/BusinessAlg/include/BusinessAlg_api.h", "src/AlgExport.h", "src/BusinessAlg/BusinessAlg_Region.cpp", "src/Point3DAlg/tools/Point3DAlg_DomeFit.h", "src/Point3DAlg/tools/Point3DAlg_DomeFit.cpp", "src/Point3DAlg/tools/Point3DAlg_FitUtil.h", "src/ShapelyAlg/ShapelyAlg.h"], "includes": ["src","src/Point3DAlg/tools","src/ShapelyAlg"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end
