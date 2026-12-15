#ifndef IMAGE2DALG_CALIB_H
#define IMAGE2DALG_CALIB_H

// Image2DAlg_Calib —— 相机标定（单目 / 双目立体校正 / 鱼眼 Mei 除法模型）。
// 纯 C++ 手写实现：Eigen 做线性代数，OpenCV 仅提供 cv::Mat / cv::Point2f / cv::Size 容器与
// cv::norm（不调 cv::calibrateCamera / calib3d / Rodrigues，标定与立体校正求解全部手写）。
//
// Mei 模型（Mei et al. 2007, "Single View Point Omnidirectional Camera Calibration
// from Planar Grids"）—— 统一球面除法模型：
//   世界点 X → 单位球面投影 x_s = X/||X||（以镜面中心为原点）
//   → 除法模型投影 u−c = f·s/(ξ+cosθ)（各向异性 fx/fy：u−cx = fx·sx/(ξ+cosθ)、
//     v−cy = fy·sy/(ξ+cosθ)；θ = atan2(√(x²+y²), z) 为球面入射角）
//   → 广义畸变 meiC/D/E 多项式（1 + C·r² + D·r⁴ + E·r⁶，初值与默认值均为 0）→ 像素
// ξ ∈ [0,1]：0=理想针孔，1=纯双曲面镜。
//
// 单目：张正友法求初值 → 非线性最小二乘（Levenberg-Marquardt）精化（含 Mei 鱼眼）。
// 双目：左右各自标定 → 立体对齐（逐帧相对位姿平均得右→左 R,t）→ 立体校正（Bouguet 半旋转）。
//
// 标定结果持久化：纯文本 key=value（易读易解析），save/load 对称。

#include "AlgExport.h"

#include <opencv2/core.hpp>   // cv::Mat / cv::Point2f / cv::Size

#include <string>
#include <vector>

namespace image2d {

// ---------------- 相机内参（针孔 + 畸变） ----------------
struct IMAGE2DALG_EXPORT CameraIntrinsics {
    cv::Size  imageSize;                 // 图像尺寸
    double    fx = 0, fy = 0;            // 焦距（像素）
    double    cx = 0, cy = 0;            // 光心
    double    k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0;   // 针孔畸变系数
    double    xi = 0;                    // Mei 鱼眼参数（0=针孔，1=双曲面）
    double    meiC = 0, meiD = 0, meiE = 0;   // Mei 广义相机畸变参数
    // 无 K() 访问器：3x3 内参矩阵仅 fx/fy/cx/cy 参与，由调用方自行组装（cv::Mat::eye 后填 [0][0],[1][1],[0][2],[1][2]）。
};

// ---------------- 外参（双目） ----------------
struct IMAGE2DALG_EXPORT StereoExtrinsics {
    cv::Mat R;    // 3x3：target(右) 相机坐标系 → 参考(左)相机坐标系 的旋转
    cv::Mat t;    // 3x1：右→左平移，p_left = R·p_right + t（X 分量 ≈ -基线；长度单位同标定板 squareSize）
};

// ---------------- 立体校正输出 ----------------
struct IMAGE2DALG_EXPORT StereoRectify {
    cv::Mat R1, R2;                      // 各自校正旋转（Bouguet 半旋转：R1 = +r/2、R2 = -r/2，r = ext.R 的旋转向量）
    cv::Mat P1, P2;                      // 3x4 投影矩阵，核心实现取原始 KL/KR：P1=[KL|0]、P2=[KR|-KR.fx·tx]（未做 alpha 缩放）
    cv::Mat Q;                           // 4x4 视差→深度矩阵（Q[3][2] = -1/|tx|；tx=0 即无基线时该元退化，调用方须保证基线非零）
    cv::Size rectSize;                   // 校正后图像尺寸（当前 = 传入 imageSize，未做 alpha 裁剪）
};

// ---------------- Mei 除法模型：投影 / 反投影 ----------------

/// 世界点（相机系）→ 像素坐标。
/// [in]  X       相机系世界点 [x,y,z]（零向量或 z 落在 ξ+cosθ ≈ 0 的奇异侧 → false）
/// [in]  K       内参（xi / mei 参数参与投影）
/// [out] out_uv  像素坐标 [u,v]（false 时不写，保持调用方初值）
IMAGE2DALG_EXPORT bool MeiProjectPoint(
    const double X[3], const CameraIntrinsics& K, double out_uv[2]);

/// 像素坐标 → 归一化方向（相机系单位向量，Mei 反投影）。
/// [in]  u/v      像素坐标
/// [in]  K        内参
/// [out] out_dir  相机系单位方向向量（false 时不写）
/// 迭代求解（Mei 模型反投影无闭式解，牛顿迭代上限 30 次、|Δθ|<1e-12 判收敛）；
/// 返回 false = θ 求解不收敛或奇异分母近零（像素超出有效视场）。
IMAGE2DALG_EXPORT bool MeiUnprojectPixel(
    double u, double v, const CameraIntrinsics& K, double out_dir[3]);

/// 鱼眼去畸变：像素 → 矫正后像素（映射到理想针孔图像）。
/// [in]  u/v     鱼眼图上的像素坐标
/// [in]  K       内参（fx/fy/cx/cy/xi 参与解算）
/// [out] out_uv  理想针孔图像上的像素坐标 [u,v]（false 时不写）
/// 返回 false = 反投影不收敛 / 方向 z 分量近零（像素超出有效视场）。
IMAGE2DALG_EXPORT bool MeiUndistortPixel(
    double u, double v, const CameraIntrinsics& K, double out_uv[2]);

/// 针孔 → 鱼眼重投影（去畸变的逆映射，用于生成去畸变查表）。
/// [in]  u_undist/v_undist  理想针孔图像上的像素坐标（fx/fy 广义焦距直接当针孔焦距）
/// [in]  K                  内参
/// [out] out_uv              对应的 Mei 鱼眼像素坐标 [u,v]（false 时不写）
/// 返回 false = 投影奇异（denom = ξ+cosθ 近零；中心点恒返回 true）。
IMAGE2DALG_EXPORT bool MeiDistortPixel(
    double u_undist, double v_undist, const CameraIntrinsics& K, double out_uv[2]);

// ---------------- 标定板：内角点世界坐标生成 ----------------

/// 生成标定板单个视图的内角点世界坐标（Z=0 平面，棋盘格方格边长 squareSize）。
/// [in] corners  内角点行列数（如 9x6 的棋盘 → 9,6）
/// 输出行主序：先沿 width 递增再沿 height（与常见角点检测顺序一致）；
/// corners 任一维 <= 0 时返回空 vector（无失败返回通道）。
IMAGE2DALG_EXPORT std::vector<cv::Point3f> CalibBoardWorldPoints(
    cv::Size corners, double squareSize);

// ---------------- 单目标定（张正友 + LM 精化） ----------------

/// 单目标定（针孔模型 + 畸变）。
/// [in] imagePoints   每张图的内角点像素坐标（>=3 张；每张点数须 == worldPoints.size() 且 >= 4，否则 false）
/// [in] worldPoints   对应的世界坐标（每张一致；由 CalibBoardWorldPoints 生成）
/// [in] imageSize     图像尺寸
/// [in,out] K        入：fx > 0 时该内参作为额外初值候选（cx/cy 同步采用，畸变仍从 0 学起）；
///                   出：fx/fy/cx/cy/k1/k2/p1/p2 写满，k3/xi/meiC/meiD/meiE 原样保留（不参与优化）
/// [out] rvecs/tvecs 每张图的外参（旋转向量 / 平移），成功时长度 == 视图数
/// [out] outRms      重投影 RMS 误差（像素）；失败或无法统计时置 -1；可为 nullptr
/// 返回 false = 视图 < 3 张、worldPoints 为空、各视图角点数不一致（或 < 4）、单应退化、全部候选失败；
///             失败时 K 保持调用方初值，rvecs/tvecs 已清空。
IMAGE2DALG_EXPORT bool CalibrateMono(
    const std::vector<std::vector<cv::Point2f>>& imagePoints,
    const std::vector<cv::Point3f>& worldPoints,
    cv::Size imageSize,
    CameraIntrinsics& K,
    std::vector<cv::Mat>& rvecs, std::vector<cv::Mat>& tvecs,
    double* outRms = nullptr);

// ---------------- 单目鱼眼标定（Mei 模型） ----------------

/// 鱼眼单目标定（Mei 除法模型）：针孔/Zhang 多候选初值 → LM 精化 fx,fy,cx,cy,xi（5 参数）。
/// k1..k3 / p1 / p2 不参与（Mei 投影不用针孔畸变多项式）；meiC/meiD/meiE 亦不优化，沿用调用方 K。
/// 盒约束 ξ∈[0,0.999]、f>0（无约束时 ξ 曾优化到 -0.84 的非物理区）。
/// [in,out] K   入：fx > 0 时为外部初值候选（xi 取 (0,1) 内值，否则 0.5）；出：fx/fy/cx/cy/xi 写满
/// [in] imagePoints  每张图内角点，**每张点数须 == worldPoints.size() 且 >= 4**（单应 DLT 下限；
///                   不一致或不足 4 点时该视图单应求解失败 → 整体返回 false）
/// [out] outRms 重投影 RMS（像素）；成功但存在视场外点致统计不可完成时置 -1；可为 nullptr
/// 返回 false = 视图 < 3 张、worldPoints 为空、单应/外参初值求解失败；
///             失败时 K 与 outRms 均不被写（保持调用方初值）。
IMAGE2DALG_EXPORT bool CalibrateFisheyeMei(
    const std::vector<std::vector<cv::Point2f>>& imagePoints,
    const std::vector<cv::Point3f>& worldPoints,
    cv::Size imageSize,
    CameraIntrinsics& K,
    double* outRms = nullptr);

// ---------------- 双目标定 + 立体校正 ----------------

/// 双目标定：左右各自单目标定 → 立体对齐 → Bouguet 立体校正。
/// [in] leftPoints/rightPoints   左右图像角点（张数一致、每张点数一致）
/// [out] KL/KR                   左右内参 + 畸变（口径同 CalibrateMono）
/// [out] ext                     右→左外参：R 为 3x3 旋转、t 为 3x1 平移，
///                               满足 p_left = R·p_right + t（逐帧相对位姿算术平均得到）
/// [out] rect                    立体校正输出：R1/R2 为 ±半旋转；P1/P2 取原始 KL/KR（不做 alpha 缩放）；
///                               Q 按 |tx| 构造（丢符号）；rectSize = 传入 imageSize（未裁剪）
/// [out] outRms                  左右单目重投影 RMS 的均值（像素）；失败返回时不写（保持初值）；可为 nullptr
/// 返回 false = 左图 < 3 张、左右张数不一致、左或右单目标定失败；
///             失败时 KL/KR/ext/rect 均不被写（内部副本求解，成功才回写）。
IMAGE2DALG_EXPORT bool CalibrateStereo(
    const std::vector<std::vector<cv::Point2f>>& leftPoints,
    const std::vector<std::vector<cv::Point2f>>& rightPoints,
    const std::vector<cv::Point3f>& worldPoints,
    cv::Size imageSize,
    CameraIntrinsics& KL, CameraIntrinsics& KR,
    StereoExtrinsics& ext, StereoRectify& rect,
    double* outRms = nullptr);

// ---------------- 标定结果持久化 ----------------

/// 保存为 key=value 文本（易读易解析）。
/// [in] path  目标文件（父目录须已存在，路径为空串直接失败）；ext/rect 为 nullptr 时该段不写
/// 内参段恒写：model / image_width / image_height / fx / fy / cx / cy / k1 / k2 / p1 / p2 / k3 /
///            xi / mei_c / mei_d / mei_e
/// 外参段（ext 非空）：R0/R1/R2 各 3 值（键名即 R0、R1、R2，此处 R1/R2 是旋转行）+ t 3 值
/// 校正段（rect 非空）：P1_0..2（各 4 值）、P2_0..2（各 4 值）、Q_0..3（各 4 值）、
///                    rect_width / rect_height
/// 注意：StereoRectify::R1/R2 两个校正旋转矩阵**不持久化**（文件中无对应键），往返后需重算或另存。
/// 返回 false = 路径无效或写文件失败（失败时磁盘内容不做保证）。
IMAGE2DALG_EXPORT bool CalibSave(const char* path, const CameraIntrinsics& K,
                                 const StereoExtrinsics* ext = nullptr,
                                 const StereoRectify* rect = nullptr);

/// 加载（ext/rect 为 nullptr 时该段不读）。
/// K 先整体重置为默认值再按文件键填充；ext/rect **只写文件里出现的键**，
/// 其余字段保持调用方传入值（传未初始化的结构会留下脏值——建议传默认构造对象）。
/// 缺省段不报错：缺外参段 → ext 不被触碰；缺校正段 → rect 不被触碰。
/// 返回 false = 路径无效、打开/读取失败，或内参缺失（解析后 fx/fy <= 0）。
IMAGE2DALG_EXPORT bool CalibLoad(const char* path, CameraIntrinsics& K,
                                 StereoExtrinsics* ext = nullptr,
                                 StereoRectify* rect = nullptr);

} // namespace image2d

#endif // IMAGE2DALG_CALIB_H
