#ifndef IMAGE2DALG_API_H
#define IMAGE2DALG_API_H

// ============================================================================
// Image2DAlg —— 通用 2D 图像算法库 C 接口（本头文件即接口权威文档）
// ============================================================================
// 定位：shapely::ImageProcessor（Shapely2DCore L2）的上层封装——图像算子一律复用基础库实现，
//       本层只负责参数语义（通道/尺寸/模式）、C 容器与 cv::Mat 转换、
//       测量结果结构组装。运行期依赖 Shapely2DCore.dll（及其 GEOS/OpenCV 运行时，零 PCL）。
//
// 版本历史：
//   1.0.0  基础层（GetVersion / Init / Cleanup / FreeImage / ReadImage）
//   1.1.0  通用处理 10 算子 + 测量 3 算子（ToGray..Enhance / CC / Contours / MatchTemplate）
//   1.2.0  + Sobel
//   1.3.0  + FitCircle / FitLine / HSVThreshold / AbsDiff
//   1.4.0  + MatchShapes / ConvexityDefects / MatchTemplateMulti
//   1.5.0  + ConnectedComponentsROI / AnalyzeContoursROI / FitCirclesFromBinary
//   1.6.0  + ContourPoints（轮廓原始点集导出）
//   1.7.0  + WarpAffine / WarpPerspective / HSVThresholdWrap
//   1.8.0  + 模板匹配增强（Masked/Rotated/FindAllMatches/Ex 尺度×角度）+
//            拟合扩展（FitCircleEx/Robust/Ellipse/Rect/Poly）——封装
//            ImageProcessor（Shapely2DCore）20/21 节新算子，本层零重复实现
//   1.9.0  + HoughLinesP / HoughCircles（封装 23 节霍夫检测）
//   1.10.0 + FindAllMatchesEx（多目标×旋转×尺度阵列全检，全局 NMS）+
//            MatchTemplateSubPix（亚像素对位）
//   1.11.0 + FitEllipsesFromBinary（多目标椭圆拟合）
//   1.12.0 + ROI 族补全（HoughLinesPROI / HoughCirclesROI / MatchTemplateROI /
//            FindAllMatchesROI——结果坐标平移回全图系，同 CCROI 先例）
//   1.13.0 + MatchTemplatePyramid（金字塔粗搜 + 逐级精化的对位提速版）
//   1.14.0 + RegionStats / Histogram / CompareHist（批次灰度一致性监控）
//   1.15.0 + Binarize（统一二值化：单阈值[含 TRUNC/TOZERO]/OTSU/自适应/双阈值 + 反转）
//   2.0.0  + 特征点族（HarrisCorners / GoodFeatures / CornerSubPix）+
//            ORBAlign（ORB 特征匹配 + RANSAC 仿射对位——大形变对位）+
//            ApproxPolyDP（多边形拟合）/ FitRectsFromBinary（多目标旋转矩形）
//   2.1.0  + 特征链路拆分（FastFeatures FAST 检测 / ComputeDescriptors 描述子计算
//            ORB·BRISK·AKAZE·SIFT / MatchFeatures Lowe 比率匹配 /
//            EstimateAffinePartial 部分仿射 / FindHomography 单应）——
//            与 ORBAlign 一站式并存，检测/描述/匹配/几何估计可独立复用
//   2.2.0  + 特征扩展（BriskFeatures / AkazeFeatures / SiftFeatures 检测+描述
//            一次完成 / BlobDetect 斑点检测 + BlobFeature + FreeBlobFeatures /
//            DetectAndMatch 一站式检测+描述+匹配，复用 OrbMatch）+
//            跟踪配准立体族（CalcOpticalFlowPyrLK 光流 / FindTransformECC 对齐 /
//            PhaseCorrelate 平移估计 / StereoMatch 双目视差 / SolvePnP 位姿）
//
//   2.3.0  + 滤波扩展（Laplacian 算子 / Filter2D 自定义卷积核——中值/双边/
//            高斯已由 Blur method 0/1/2 覆盖，不另设入口避免语义漂移）+
//            DenoiseNLMeans 非局部均值降噪
//
//   2.4.0  + GD&T 几何测量扩展 6 算子：DistanceTransform 距离变换 /
//            FloodFill 泛洪填充（孔洞封闭）/ Remap 任意重映射（畸变校正
//            通用底座）/ WarpPolar 极坐标展开（环形工件检测）/
//            ContourHausdorff 双轮廓 Hausdorff 距离（形状偏差量化）/
//            FitCircleBatch 批量圆拟合（焊盘/孔阵列）
//
//   2.5.0  + 对位拼接扩展 5 算子：PhaseCorrelateBatch 批量局部相位配准（大图
//            分瓦片错位检测）/ OffsetRemap 偏移重采样（对位后内容回正）/
//            MaskShiftRecheck 掩膜平移复核（缺陷确认/新增/消失统计）/
//            StitchBlend 两图拼接融合（重叠区 X 向线性渐变混合）/
//            TemplateAffineAlign 模板复合仿射对位（模板匹配粗对位 + ORB 精修）
//            ——客户场景：对位/拼接流水线（golden align/缺陷复核/拼接 merge）
//
//   2.6.0  + 频域缺陷检测 / 匹配链路强化 5 算子：FourierSpectrum 幅度谱显示图
//            （周期纹理的频域选点依据）/ PeriodicNotchFilter 陷波滤波去周期
//            纹理（残差即缺陷增强图）/ MatchFeaturesFlann FLANN 大集合匹配
//            （数千级描述子加速）/ MatchFeaturesSymmetric 双向互为最近匹配
//            （交叉校验压误匹配）/ EstimateAffineFull 全仿射估计（6 DOF，
//            含剪切/各向异性缩放）——批次 C：频域缺陷检测 + 匹配链路强化
//
//   2.7.0  + 标定域扩展 5 算子（全部 C API only——多位姿/多维数组输入 ABI v1
//            节点无法承载，节点化需 ABI v2）：HandEyeCalib 手眼标定 AX=XB
//            （5 方法直传 cv 枚举）/ ProjectPoints 3D→2D 投影 /
//            UndistortImagePoints 图像点去畸变（迭代法）/ UndistortRectifyMap
//            去畸变映射表（X 坐标图 CV_32F 位流，同 Remap map 输入口径）/
//            CalibReprojectionStats 重投影误差统计
//            ——来源：批次 C 4.3/4.4：手眼标定与标定增强
//
//   2.8.0  + 稳健拟合变体 3 算子（OpenCV 现成函数透传）：FitLineRobust 稳健
//            直线拟合（cv::fitLine distType/param 全透传，M-estimator 稳健族）/
//            FitEllipseAMS 椭圆 AMS 拟合（近似均方，对噪声/离群更稳）/
//            FitEllipseDirect 椭圆 Direct 拟合（Fitzgibbon 直接最小二乘，
//            偏心修正）——来源：批次 D 5.4：2D 稳健拟合变体
//
//   2.8.1  + ReadImage 位深守卫（缺陷修复，无新导出）：拒绝非 8 位输入
//            （位深 != CV_8U → -3）。旧实现在 IMREAD_UNCHANGED 下读 16 位 TIFF/PNG 会得到
//            CV_16U×4 的 Mat，而输出容器 data 是 uint8_t*、按 w*h*4 字节拷贝
//            → 只拷了 1/2 数据、像素按字节错位且 rc=0 静默返回畸形图。深度图
//            （16 位 TIFF/PNG）请走 Point3DAlg_LoadDepthImage（§9.13a）。
//
// 【通道语义】Image2DAlg_Image.channels 支持 1（灰度）/ 3（BGR）/ 4（BGRA），
//   data 为紧排像素（行步长 = width * channels，无对齐填充）：
//   * 通用算子保持输入真实通道数（1→1、3→3、4→4，alpha 随通道参与运算）；
//   * 自然单通道算子（ToGray / Threshold / Canny / Sobel / Enhance-均衡 /
//     HSVThreshold）输出 1 通道，彩色输入内部先转灰度 / HSV；
//   * 唯一例外 ReadImage 固定输出 BGRA（既有宿主契约，不改）。
//
// 【坐标系】原点在左上角，x 向右、y 向下（图像约定）；位置/尺寸单位均为像素。
//
// 【错误码】（除 Free* / GetVersion 外统一返回 int）
//   0    成功
//   -1   空指针或空图（in/out 为 NULL、data 为空、宽高 <= 0）
//   -2   特征/匹配/估计不足（特征族：无检出关键点、匹配对数过少、几何估计
//        无法求解；跟踪配准族：ECC 不收敛或相关性不足、PnP 求解失败；
//        ReadImage 例外——-2 为打开失败）
//   -3   通道数 / 模式枚举 / 参数取值不支持（如 2 通道、mode 越界、ROI 为空）
//   -4   内存不足（malloc 失败）
//   -99  OpenCV 内部异常（已在 C 边界统一捕获，异常不跨 DLL）
//
// 【内存规则】
//   * out_image->data 与结果数组由本库 malloc 分配；少数「调用方预分配缓冲」接口
//     不 malloc（如 FitCircleBatch 的 out_fits/out_valid、ProjectPoints 与
//     CalibReprojectionStats 的 out_pts/out_errors），其注释逐个注明；
//   * 图像缓冲用 Image2DAlg_FreeImage 释放（free data 并置空 data；NULL 安全）；
//   * 结果数组用各自的 per-type Free* 释放（free 指针本身，调用方自行置空）：
//     FreeBlobs / FreeBlobFeatures / FreeContours / FreeDefects / FreeCircles /
//     FreeCirclesHough / FreeEllipses / FreeRectFits / FreeLineFits / FreeLines /
//     FreeInliers / FreePoint2f / FreeMatches / FreeMatchesEx / FreeOrbMatches；
//   * 两个特例：FreeContourPoints 取 (xy, offsets) **两个**指针；FreeDescriptors 取
//     结构体指针、只 free 其 data/fdata（结构体本身归调用方）；
//   * 输入容器仅作只读视图，算子不修改输入，生命周期归调用方。
//
// 【线程性】算子无共享状态，可多线程并发调用（Init/Cleanup 仅维护占位标志，
//   不参与算子行为）。
//
// 【最小示例】
//   Image2DAlg_Image src, bin;
//   Image2DAlg_ReadImage("board.png", &src);              // BGRA
//   Image2DAlg_Threshold(&src, 0, 128, 255, 0, 0, &bin);  // 二值化 → 1 通道
//   Image2DAlg_Blob* blobs = NULL;  int count = 0;
//   Image2DAlg_ConnectedComponents(&bin, 8, 10, 0, &blobs, &count);
//   // ... 遍历 blobs[i].area / left / top ...
//   Image2DAlg_FreeBlobs(blobs);
//   Image2DAlg_FreeImage(&bin);
//   Image2DAlg_FreeImage(&src);
// ============================================================================

#include "AlgExport.h"
#include "AlgoTypes.h"

#ifdef __cplusplus
extern "C" {
#endif

// ---------------- 基础层 ----------------

/// 返回库版本号（语义化 "主.次.补丁"，如 "2.8.1"）。
/// 新增接口 → 次版本 +1；行为修正 → 补丁 +1。
/// 返回：非 NULL 静态字符串常量（当前 "2.8.1"），进程生存期内有效，调用方不得 free。
IMAGE2DALG_EXPORT const char* Image2DAlg_GetVersion(void);

/// 返回本 DLL 编译时锁定的 ABI 版本（ALGO_ABI_VERSION，初始 1）。
/// 宿主/能力层 Init 握手逐项比对；不等即拒绝服务（REL4）。
/// 返回：编译期常量（当前 1），恒有值、无失败路径。
IMAGE2DALG_EXPORT uint32_t Image2DAlg_GetAbiVersion(void);

/// 返回构建信息静态字符串：编译器版本、运行时库、C++ 标准、第三方版本、ABI 版本。
/// 无需释放；同构建矩阵下 6 个 DLL 的串逐项一致（§3.4）。
/// 返回：非 NULL 静态字符串常量（形如 "MSVC 19.4x/x64/.../ABI=1"），进程生存期内有效，
///       调用方不得 free；仅用于诊断与握手比对，不承载业务语义。
IMAGE2DALG_EXPORT const char* Image2DAlg_GetBuildInfo(void);

/// 初始化：与本 DLL 的唯一依赖 CommonAlg 做同构建矩阵握手——逐项比对 ABI 版本与
/// 构建信息串（不等即写 Error 日志并拒绝服务，§3.4）。
/// 算子本身无共享状态，不调 Init 也能直接调用；Init 只负责依赖一致性把关。
/// 幂等：握手只在首次调用执行（g_initialized 缓存结果）。
/// @return 0 成功；-3（ALGO_ERR_PARAM）依赖 CommonAlg 的 ABI 版本或构建信息串与本 DLL
///         不一致——此时其他算子不应继续调用，须先同步部署同一构建矩阵的 DLL。
IMAGE2DALG_EXPORT int Image2DAlg_Init(void);

/// 反初始化：只清除 Init 的记录，使下一次 Init 重新握手。
/// 不卸载 DLL、不释放任何算子资源（算子无全局缓冲），故无返回值、无失败路径。
IMAGE2DALG_EXPORT void Image2DAlg_Cleanup(void);

/// 图像容器（紧排，行主序）。
///   width/height  像素尺寸（>0）
///   channels      1 = 灰度 / 3 = BGR / 4 = BGRA（本库不使用 2 通道，传 -3）
///   data          像素缓冲（本库 malloc 的输出，或调用方提供的输入）
/// G1 起等价于 AlgoImageBuffer（§4.3）：typedef 化消除重复布局定义；
/// 字段、顺序、sizeof == 24 与 offsetof 完全不变。
typedef AlgoImageBuffer Image2DAlg_Image;

/// 释放图像缓冲（free + data 置 NULL）。
/// image 为 NULL 或 data 已空时为 no-op；可与重复调用、NULL 调用安全混用。
IMAGE2DALG_EXPORT void Image2DAlg_FreeImage(Image2DAlg_Image* image);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.read","name":"图像读取","group":"2D 图像","category":"源","description":"读取图像（PNG/TIFF/JPG/JPEG）输出BGRA"},
//   "method": "Image2DAlg_ReadImage",
//   "inputs": [],
//   "params": [
//     {"name":"img_path","label":"图像路径","type":"path","default":"","description":"图像文件路径（png/tiff/jpg/jpeg，ANSI 编码）；错误码 1=未设置路径、2=读取失败"}
//   ],
//   "outputs": [
//     {"name":"image","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 图像文件读取。
/// [in]  img_path   文件路径（ANSI 编码；支持 png / tiff / jpg / jpeg）
/// [out] out_image  固定输出 BGRA 4 通道（模块唯一强制 4 通道的接口，宿主契约）
/// @return 0 成功；-1 空指针；-2 打开失败（路径不存在/格式不支持）；
///         -3 源图通道数不支持（如 2 通道）**或位深不是 8 位**（16 位 TIFF/PNG、
///            32 位浮点图等深度图/HDR——本接口输出契约是 8 位 BGRA，16 位数据
///            会被截断/错位；深度图请用 Point3DAlg_LoadDepthImage）；
///         -4 内存不足。
IMAGE2DALG_EXPORT int Image2DAlg_ReadImage(const char* img_path, Image2DAlg_Image* out_image);

// ---------------- 通用处理（image → image） ----------------

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.to_gray","name":"灰度化","group":"2D 图像","category":"处理","description":"BGR(A) → 灰度（输出转 BGRA 显示）"},
//   "method": "Image2DAlg_ToGray",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 灰度化。BGR → 灰度（OpenCV 系数 0.114B + 0.587G + 0.299R）；BGRA 丢弃 alpha。
/// 输入 1 通道时原样拷贝输出。输出 1 通道。
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足（输出缓冲 malloc 失败）；
///       -99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_ToGray(const Image2DAlg_Image* in, Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.gamma","name":"Gamma 校正","group":"2D 图像","category":"处理","description":"图像 Gamma 非线性校正（>1 提亮、<1 压暗，LUT 实现）；输出 alpha 强制 255"},
//   "method": "Image2DAlg_Gamma",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"gamma","label":"Gamma 值","type":"number","default":1.0,"min":0.1,"max":5.0,"description":"Gamma 系数：>1 提亮、<1 压暗、=1 原图（<0.05 核心层钳制；LUT 实现）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// Gamma 校正（LUT 一次查表，O(1)/像素）。
/// [in]  gamma   曲线指数（输出 = 255*(v/255)^(1/gamma)）；< 0.05 时钳制为 0.05；
///               1.0 = 恒等；>1 提亮、<1 压暗。
/// 输出通道与输入一致（每通道独立查表）。
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足（输出缓冲 malloc 失败）；
///       -99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Gamma(const Image2DAlg_Image* in, double gamma,
                                       Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.threshold","name":"阈值化","group":"2D 图像","category":"处理","description":"灰度阈值二值化：mode 0 固定二值/1 反二值/2 OTSU/3 自适应均值/4 自适应高斯"},
//   "method": "Image2DAlg_Threshold",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"mode","label":"模式","type":"int","default":0,"min":0,"max":4,"description":"0 固定二值 / 1 反二值 / 2 OTSU / 3 自适应均值 / 4 自适应高斯"},
//     {"name":"thresh","label":"阈值","type":"number","default":128,"min":0,"max":255,"description":"固定阈值（仅 mode 0/1 有效）"},
//     {"name":"maxval","label":"最大值","type":"number","default":255,"min":0,"max":255,"description":"前景赋值灰度"},
//     {"name":"block_size","label":"自适应窗口","type":"int","default":3,"min":3,"max":51,"description":"自适应窗口边长（偶数自动补奇；仅 mode 3/4 有效）"},
//     {"name":"c","label":"自适应偏移C","type":"number","default":0,"min":-100,"max":100,"description":"自适应偏移常数（仅 mode 3/4 有效）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 阈值化（输出 1 通道 0/maxval）。
/// [in]  mode        0 固定二值 / 1 固定反二值 / 2 OTSU 自动阈值 /
///                   3 自适应均值 / 4 自适应高斯
/// [in]  thresh      固定阈值（mode 0/1 有效；2~4 忽略；判定为 cv::THRESH_BINARY
///                   严格大于口径，v == thresh 计入背景）
/// [in]  maxval      超阈值赋值（常用 255）
/// [in]  block_size  自适应窗口边长（mode 3/4 有效；偶数自动补奇，最小 3）
/// [in]  C           自适应偏移常数（从邻域均值/加权均值中减去）
/// 彩色输入内部先转灰度。光照不均场景用 3/4，双峰直方图用 2。
/// 返回：0 成功；-1 空指针/空图；-3 mode 不在 0~4 或通道数非 1/3/4；
///       -4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Threshold(const Image2DAlg_Image* in, int mode,
                                           double thresh, double maxval,
                                           int block_size, double C,
                                           Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.binarize","name":"二值化","group":"2D 图像","category":"处理","description":"统一二值化：0 二值/1 反二值/2 OTSU/3 自适应均值/4 自适应高斯/5 TRUNC/6 TOZERO/7 TOZERO_INV/8 双阈值区间内/9 双阈值区间外/10 双阈值三值化；支持反转"},
//   "method": "Image2DAlg_Binarize",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"mode","label":"模式","type":"int","default":0,"min":0,"max":10,"description":"0 二值 / 1 反二值 / 2 OTSU / 3 自适应均值 / 4 自适应高斯 / 5 TRUNC / 6 TOZERO / 7 TOZERO_INV / 8 双阈值区间内 / 9 双阈值区间外 / 10 双阈值三值化"},
//     {"name":"thresh","label":"阈值/下限low","type":"number","default":128,"min":0,"max":255,"description":"固定阈值；双阈值模式时为下限 low"},
//     {"name":"thresh2","label":"上限high","type":"number","default":200,"min":0,"max":255,"description":"双阈值上限 high（须 ≥ low）"},
//     {"name":"maxval","label":"最大值","type":"number","default":255,"min":0,"max":255,"description":"前景赋值（mode 10 为高值端）"},
//     {"name":"mid_val","label":"三值中间值","type":"number","default":128,"min":0,"max":255,"description":"三值化中间灰度（仅 mode 10 有效）"},
//     {"name":"block_size","label":"自适应窗口","type":"int","default":3,"min":3,"max":51,"description":"自适应窗口边长（自动补奇；mode 3/4 有效）"},
//     {"name":"c","label":"自适应偏移C","type":"number","default":0,"min":-100,"max":100,"description":"自适应偏移常数（mode 3/4 有效）"},
//     {"name":"invert","label":"反转","type":"int","default":0,"min":0,"max":1,"description":"非 0 对结果取反"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 统一二值化（输出 1 通道）。相比 Threshold：补全 TRUNC/TOZERO、双阈值，且统一支持反转。
/// 与 Threshold 的关系：本接口独立新增，不改变旧接口行为；mode 0~4 与 Threshold 语义一致。
/// [in] mode
///   0 固定二值      v > thresh  -> maxval，否则 0（cv::THRESH_BINARY 严格大于，
///                   v == thresh 计入背景；mode 1 同口径）
///   1 固定反二值    v > thresh  -> 0，否则 maxval
///   2 OTSU 自动阈值（双峰直方图；thresh 忽略）
///   3 自适应均值    光照不均场景（block_size/C 有效）
///   4 自适应高斯    光照不均场景（block_size/C 有效）
///   5 TRUNC 截断    v > thresh -> thresh，否则 v（保留灰度层次）
///   6 TOZERO        v > thresh -> v，否则 0（保留超阈值灰度层次）
///   7 TOZERO_INV    v > thresh -> 0，否则 v
///   8 双阈值·区间内前景  low <= v <= high -> maxval，否则 0（高亮带提取 / 背景抑制）
///   9 双阈值·区间外前景  v < low 或 v > high -> maxval，否则 0（暗/亮异常同时标记）
///  10 双阈值·三值化      v < low -> 0；low <= v <= high -> mid_val；v > high -> maxval
/// [in] thresh     固定阈值（mode 0/1/5/6/7 有效；mode 8/9/10 作为下限 low）
/// [in] thresh2    双阈值上限 high（mode 8/9/10 有效；须 >= thresh，否则 -3）
/// [in] maxval     前景赋值（常用 255；mode 10 为高值端；钳制到 [0,255]）
/// [in] mid_val    三值化中间值（仅 mode 10 有效；钳制到 [0,255]）
/// [in] block_size 自适应窗口边长（mode 3/4 有效；偶数自动补奇，最小 3）
/// [in] C          自适应偏移常数（mode 3/4 有效）
/// [in] invert     0 不反转；非 0 对最终结果逐像素取反（v -> 255 - v），对所有 mode 生效
/// 彩色输入内部先转灰度（保持 ToGray 现有方法不变）。输出 1 通道。
/// 返回：0 成功；-1 空指针/空图；-3 mode 不在 0~10、mode 8/9/10 下 thresh2 < thresh、
///       通道数非 1/3/4；-4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Binarize(const Image2DAlg_Image* in, int mode,
                                          double thresh, double thresh2,
                                          double maxval, double mid_val,
                                          int block_size, double C, int invert,
                                          Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.blur","name":"模糊降噪","group":"2D 图像","category":"处理","description":"模糊降噪：0 高斯 / 1 中值 / 2 双边（通道保持）"},
//   "method": "Image2DAlg_Blur",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"method","label":"方法","type":"int","default":0,"min":0,"max":2,"description":"0 高斯 / 1 中值 / 2 双边"},
//     {"name":"ksize","label":"核尺寸","type":"int","default":3,"min":1,"max":51,"description":"核尺寸（自动补奇；双边滤波时=邻域直径）"},
//     {"name":"sigma1","label":"Sigma1","type":"number","default":0,"min":0,"max":100,"description":"高斯 X 方向 sigma；双边滤波时=颜色 sigma"},
//     {"name":"sigma2","label":"Sigma2","type":"number","default":0,"min":0,"max":100,"description":"高斯 Y 方向 sigma；双边滤波时=空间 sigma"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 模糊 / 降噪（输出通道与输入一致）。
/// [in]  method   0 高斯 / 1 中值 / 2 双边
/// [in]  ksize    核尺寸（高斯/中值自动补奇；双边=邻域直径，<=0 取 5）
/// [in]  sigma1   高斯：X 方向 sigma（0 = 由 ksize 推导）；双边：sigmaColor
/// [in]  sigma2   高斯：Y 方向 sigma（0 = 同 sigma1）；双边：sigmaSpace
/// 4 通道双边内部拆 BGR 处理并保留 alpha（OpenCV 双边不支持 4 通道）。
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~2 或通道数非 1/3/4；
///       -4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Blur(const Image2DAlg_Image* in, int method, int ksize,
                                      double sigma1, double sigma2, Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.morphology","name":"形态学","group":"2D 图像","category":"处理","description":"op 0 腐蚀/1 膨胀/2 开/3 闭/4 梯度/5 顶帽/6 黑帽；shape 0 矩形/1 十字/2 椭圆"},
//   "method": "Image2DAlg_Morphology",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"op","label":"操作","type":"int","default":2,"min":0,"max":6,"description":"0 腐蚀 / 1 膨胀 / 2 开 / 3 闭 / 4 梯度 / 5 顶帽 / 6 黑帽"},
//     {"name":"shape","label":"结构元","type":"int","default":0,"min":0,"max":2,"description":"结构元形状：0 矩形 / 1 十字 / 2 椭圆"},
//     {"name":"ksize","label":"核尺寸","type":"int","default":3,"min":1,"max":51,"description":"结构元边长"},
//     {"name":"iterations","label":"迭代次数","type":"int","default":1,"min":1,"max":20,"description":"重复次数"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 形态学（输出通道与输入一致）。
/// [in]  op          0 腐蚀 / 1 膨胀 / 2 开 / 3 闭 / 4 梯度 / 5 顶帽 / 6 黑帽
///                   （与 cv::MORPH_* 枚举同值：2~6 直接透传）
/// [in]  shape       0 矩形 / 1 十字 / 2 椭圆
/// [in]  ksize       结构元边长（自动补奇，>= 1）
/// [in]  iterations  重复次数（< 1 按 1 处理）
/// 开运算去噪点、闭运算填小孔、梯度取轮廓、顶帽/黑帽提亮/暗细节。
/// 返回：0 成功；-1 空指针/空图；-3 op 不在 0~6、shape 不在 0~2 或通道数非 1/3/4；
///       -4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Morphology(const Image2DAlg_Image* in, int op, int shape,
                                            int ksize, int iterations, Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.canny","name":"Canny 边缘","group":"2D 图像","category":"处理","description":"Canny 边缘检测，输出二值边缘图"},
//   "method": "Image2DAlg_Canny",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"threshold1","label":"低阈值","type":"number","default":50,"min":0,"max":1000,"description":"滞后阈值下限"},
//     {"name":"threshold2","label":"高阈值","type":"number","default":150,"min":0,"max":1000,"description":"滞后阈值上限（经验取 2~3 倍 threshold1）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// Canny 边缘检测（输出 1 通道 0/255）。
/// [in]  threshold1  滞后阈值下限（弱边缘）
/// [in]  threshold2  滞后阈值上限（强边缘）；经验取 2~3 倍 threshold1
/// 彩色输入先转灰度。
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足（输出缓冲 malloc 失败）；
///       -99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Canny(const Image2DAlg_Image* in,
                                       double threshold1, double threshold2,
                                       Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.sobel","name":"Sobel 梯度","group":"2D 图像","category":"处理","description":"Sobel 梯度幅值（|梯度| 灰度图）"},
//   "method": "Image2DAlg_Sobel",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"dx","label":"X 阶数","type":"int","default":1,"min":0,"max":2,"description":"X 方向求导阶数（dx+dy ≥ 1）"},
//     {"name":"dy","label":"Y 阶数","type":"int","default":0,"min":0,"max":2,"description":"Y 方向求导阶数（dx+dy ≥ 1）"},
//     {"name":"ksize","label":"核边长","type":"int","default":3,"min":1,"max":7,"description":"核边长（1/3/5/7）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// Sobel 梯度（输出 1 通道灰度 = |梯度| 缩放到 0~255）。
/// [in]  dx/dy   求导阶数（dx + dy >= 1，否则 OpenCV 异常 → -99）
/// [in]  ksize   核边长 1/3/5/7，其他取值 → -99
/// 内部 CV_16S 求导后取绝对值缩放，避免负梯度截断。彩色输入先转灰度。
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足（输出缓冲 malloc
///       失败）；-99 OpenCV 异常（dx+dy < 1 或 ksize 非 1/3/5/7 亦落此档——
///       OpenCV 断言经 C 边界统一捕获）。
IMAGE2DALG_EXPORT int Image2DAlg_Sobel(const Image2DAlg_Image* in,
                                       int dx, int dy, int ksize,
                                       Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.resize","name":"缩放","group":"2D 图像","category":"处理","description":"缩放到目标尺寸（插值 0 近邻/1 线性/2 立方/3 面积/4 Lanczos4）"},
//   "method": "Image2DAlg_Resize",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"out_width","label":"目标宽","type":"int","default":640,"min":1,"max":10000,"description":"目标宽（像素）"},
//     {"name":"out_height","label":"目标高","type":"int","default":480,"min":1,"max":10000,"description":"目标高（像素）"},
//     {"name":"interpolation","label":"插值(0近邻/1线性/2立方/3面积/4Lanczos)","type":"int","default":1,"min":0,"max":4,"description":"0 近邻 / 1 线性 / 2 立方 / 3 面积 / 4 Lanczos4"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 缩放。
/// [in]  out_width/out_height  目标尺寸（<= 0 → -3）
/// [in]  interpolation         cv::InterpolationFlags：0 近邻 / 1 线性（默认）/
///                             2 立方 / 3 面积 / 4 Lanczos4
/// 返回：0 成功；-1 空指针/空图；-3 out_width/out_height <= 0 或通道数非 1/3/4；
///       -4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Resize(const Image2DAlg_Image* in,
                                        int out_width, int out_height, int interpolation,
                                        Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.crop","name":"裁剪","group":"2D 图像","category":"处理","description":"ROI 裁剪（越界自动钳制）"},
//   "method": "Image2DAlg_Crop",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"x","label":"X","type":"int","default":0,"min":0,"max":100000,"description":"左上角 X"},
//     {"name":"y","label":"Y","type":"int","default":0,"min":0,"max":100000,"description":"左上角 Y"},
//     {"name":"width","label":"宽","type":"int","default":100,"min":1,"max":100000,"description":"宽（越界自动钳制到图内）"},
//     {"name":"height","label":"高","type":"int","default":100,"min":1,"max":100000,"description":"高（越界自动钳制到图内）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 裁剪 ROI（输出通道与输入一致）。
/// [in]  x/y/width/height  目标区域；越界部分自动钳制到图内；
///                         与图像无交集（空结果）→ -3。
/// 返回：0 成功；-1 空指针/空图；-3 ROI 钳制后与图像无交集（空结果）或通道数非 1/3/4；
///       -4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Crop(const Image2DAlg_Image* in,
                                      int x, int y, int width, int height,
                                      Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.rotate","name":"旋转","group":"2D 图像","category":"处理","description":"绕图像中心旋转并缩放（输出同尺寸）"},
//   "method": "Image2DAlg_Rotate",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"angle","label":"角度(度)","type":"number","default":0,"min":-360,"max":360,"description":"逆时针角度（度）"},
//     {"name":"scale","label":"缩放","type":"number","default":1,"min":0.01,"max":10,"description":"缩放系数"},
//     {"name":"interpolation","label":"插值","type":"int","default":1,"min":0,"max":4,"description":"0 近邻 / 1 线性 / 2 立方 / 3 面积 / 4 Lanczos4"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 旋转：绕图像中心旋转 angle 度并缩放 scale，输出与原图同尺寸。
/// [in]  angle           逆时针角度（度，OpenCV 约定）
/// [in]  scale           缩放系数（> 0 才有意义；本接口不校验——0 = 输出全黑、
///                       负值 = 中心对称翻转）
/// [in]  interpolation  同 Resize
/// 旋转后超出原图范围的部分填 0（黑）。
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足（输出缓冲 malloc 失败）；
///       -99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Rotate(const Image2DAlg_Image* in, double angle, double scale,
                                        int interpolation, Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.enhance","name":"灰度增强","group":"2D 图像","category":"处理","description":"method 0 直方图均衡 / 1 CLAHE（彩色走 Lab 亮度）"},
//   "method": "Image2DAlg_Enhance",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"method","label":"方法","type":"int","default":1,"min":0,"max":1,"description":"0 直方图均衡 / 1 CLAHE（彩色走 Lab 亮度）"},
//     {"name":"clip_limit","label":"对比度上限","type":"number","default":2,"min":0.1,"max":10,"description":"CLAHE 对比度上限"},
//     {"name":"tile_size","label":"分块边长","type":"int","default":8,"min":2,"max":64,"description":"CLAHE 分块边长"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 灰度增强。
/// [in]  method     0 全局直方图均衡 / 1 CLAHE（限制对比度自适应均衡）
/// [in]  clip_limit CLAHE 对比度上限（典型 2.0~4.0，越大越接近全局均衡）
/// [in]  tile_size  CLAHE 分块边长（<= 0 取 8）
/// 通道行为：method 0 彩色先转灰度、输出 1 通道；method 1 输出与输入同通道
///（彩色走 Lab 亮度通道，4 通道保留 alpha 不参与增强）。
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~1 或通道数非 1/3/4；
///       -4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Enhance(const Image2DAlg_Image* in, int method,
                                         double clip_limit, int tile_size,
                                         Image2DAlg_Image* out);

// ---------------- 测量 / 缺陷检测 ----------------

/// 连通域（AOI 缺陷计数 / 面积过滤）。
/// [in]  in            二值语义：非零像素为前景（彩色先转灰度）
/// [in]  connectivity  邻域定义，只能 4 或 8（否则 -3）
/// [in]  min_area      面积过滤下限（像素，闭区间）
/// [in]  max_area      面积过滤上限（<= 0 表示不设上限）
/// [out] out_blobs     malloc 数组（调用方用 Image2DAlg_FreeBlobs 释放）
/// [out] out_count     数量；无结果时 *out_blobs = NULL、*out_count = 0、仍返回 0
/// 返回：0 成功；-1 空指针/空图；-3 connectivity 非 4/8 或通道数非 1/3/4；
///       -4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_Blob* blobs = NULL;  int nb = 0;
///   int rc = Image2DAlg_ConnectedComponents(&bin, 8, 20, 0, &blobs, &nb);
///   if (rc == 0) {
///       for (int i = 0; i < nb; ++i) {
///           // blobs[i].area 面积；blobs[i].cx/cy 质心；left/top/width/height 包围盒
///       }
///   }
///   Image2DAlg_FreeBlobs(blobs);   // NULL 安全；无检出时 blobs 仍为 NULL、nb 为 0
typedef struct Image2DAlg_Blob {
    int label;                       // 连通域编号（1 起，与标记图对应）
    int area;                        // 像素面积
    int left, top, width, height;    // 包围盒（左上角 + 宽高）
    double cx, cy;                   // 质心（亚像素，像素单位）
} Image2DAlg_Blob;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.connected_components","name":"连通域统计","group":"2D 图像","category":"处理","description":"二值前景连通域计数与定位：输出叠加包围框，结果（数量/面积/位置）并入节点消息"},
//   "method": "Image2DAlg_ConnectedComponents",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"connectivity","label":"连通性","type":"int","default":8,"min":4,"max":8,"description":"邻域定义（4 或 8）"},
//     {"name":"min_area","label":"最小面积","type":"number","default":1,"min":0,"max":10000000,"description":"面积过滤下限（像素²，闭区间）"},
//     {"name":"max_area","label":"最大面积(0不限)","type":"number","default":0,"min":0,"max":10000000,"description":"面积过滤上限（≤0 不设上限）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

IMAGE2DALG_EXPORT int Image2DAlg_ConnectedComponents(const Image2DAlg_Image* in,
                                                     int connectivity,
                                                     int min_area, int max_area,
                                                     Image2DAlg_Blob** out_blobs,
                                                     int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.connected_components_roi","name":"连通域(ROI)","group":"2D 图像","category":"处理","description":"ROI 内连通域统计（结果坐标为全图系）：输出绿框标注，结果并入节点消息"},
//   "method": "Image2DAlg_ConnectedComponentsROI",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"roi_x","label":"ROI X","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 X"},
//     {"name":"roi_y","label":"ROI Y","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 Y"},
//     {"name":"roi_w","label":"ROI 宽(0=全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 宽（≤0 = 全图）"},
//     {"name":"roi_h","label":"ROI 高(0=全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 高（≤0 = 全图）"},
//     {"name":"connectivity","label":"连通性","type":"int","default":8,"min":4,"max":8,"description":"邻域定义（4 或 8）"},
//     {"name":"min_area","label":"最小面积","type":"number","default":1,"min":0,"max":10000000,"description":"面积过滤下限（像素²）"},
//     {"name":"max_area","label":"最大面积(0不限)","type":"number","default":0,"min":0,"max":10000000,"description":"面积过滤上限（≤0 不设上限）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 连通域（ROI 版）：仅在 ROI 内统计，结果坐标平移回全图坐标系（bbox 左上角与
/// 质心均已加 ROI 原点，调用方无需二次换算）。
/// [in]  roi_x/y/w/h  目标区域；w 或 h <= 0 表示全图（等价 ConnectedComponents）；
///                    ROI 与图像无交集 → -3
/// [in]  connectivity/min_area/max_area  同 ConnectedComponents
/// [out] out_blobs     malloc 数组（调用方用 Image2DAlg_FreeBlobs 释放）
/// [out] out_count     数量；无结果时 *out_blobs = NULL、*out_count = 0、仍返回 0
/// 返回：0 成功；-1 空指针/空图；-3 connectivity 非 4/8、通道数非 1/3/4 或 ROI 与图像无交集；
///       -4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_Blob* blobs = NULL;  int nb = 0;
///   int rc = Image2DAlg_ConnectedComponentsROI(&bin, 100, 80, 400, 300,
///                                              8, 20, 0, &blobs, &nb);
///   if (rc == 0) { /* 同 ConnectedComponents：blobs[0..nb) 为 ROI 内连通域 */ }
///   Image2DAlg_FreeBlobs(blobs);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_ConnectedComponentsROI(const Image2DAlg_Image* in,
                                                        int roi_x, int roi_y,
                                                        int roi_w, int roi_h,
                                                        int connectivity,
                                                        int min_area, int max_area,
                                                        Image2DAlg_Blob** out_blobs,
                                                        int* out_count);

/// 轮廓测量（一次得到每个轮廓的全部常用几何量）。
/// [in]  in            二值语义：非零像素为前景
/// [in]  external_only != 0 只取最外层轮廓（RETR_EXTERNAL）；0 = 全部（RETR_LIST）
/// [in]  min_area      面积过滤（轮廓面积 < min_area 的跳过）
/// [out] out_contours  malloc 数组（用 Image2DAlg_FreeContours 释放）
/// [out] out_count     数量；无结果时 *out_contours = NULL、*out_count = 0、仍返回 0
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_ContourInfo* ct = NULL;  int nct = 0;
///   int rc = Image2DAlg_AnalyzeContours(&bin, 1, 10, &ct, &nct);
///   if (rc == 0) {
///       for (int i = 0; i < nct; ++i) {
///           // ct[i].area / perimeter / circularity；center_x/cy；min_rect_* 旋转矩形
///       }
///   }
///   Image2DAlg_FreeContours(ct);   // NULL 安全；无轮廓时 ct 仍为 NULL、nct 为 0
typedef struct Image2DAlg_ContourInfo {
    double area;                     // 轮廓面积（像素²；顶点在像素中心，10x10 方块约 81）
    double perimeter;                // 周长（闭合 arcLength）
    double circularity;              // 圆度 4πA/P²：1 ≈ 圆，0.785 ≈ 方；P=0 时为 0
    int bbox_x, bbox_y, bbox_w, bbox_h;
    double center_x, center_y;       // 质心（矩；m00=0 时退化为包围盒中心）
    double min_rect_cx, min_rect_cy; // 最小外接矩形中心
    double min_rect_w, min_rect_h, min_rect_angle;  // 宽/高/角度（OpenCV RotatedRect 约定）
    double circle_cx, circle_cy, circle_r;          // 最小外接圆（注意：非最小二乘拟合）
} Image2DAlg_ContourInfo;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.analyze_contours","name":"轮廓测量","group":"2D 图像","category":"处理","description":"轮廓几何量测量：输出叠加包围框(绿)+最小外接圆(黄)，结果并入节点消息"},
//   "method": "Image2DAlg_AnalyzeContours",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"external_only","label":"只取外轮廓","type":"int","default":1,"min":0,"max":1,"description":"1=只取最外层轮廓"},
//     {"name":"min_area","label":"最小面积","type":"number","default":1,"min":0,"max":10000000,"description":"面积过滤（像素²）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

IMAGE2DALG_EXPORT int Image2DAlg_AnalyzeContours(const Image2DAlg_Image* in,
                                                 int external_only, int min_area,
                                                 Image2DAlg_ContourInfo** out_contours,
                                                 int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.analyze_contours_roi","name":"轮廓测量(ROI)","group":"2D 图像","category":"处理","description":"ROI 内轮廓测量（结果坐标为全图系）：输出绿框+黄圆标注，结果并入节点消息"},
//   "method": "Image2DAlg_AnalyzeContoursROI",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"roi_x","label":"ROI X","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 X"},
//     {"name":"roi_y","label":"ROI Y","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 Y"},
//     {"name":"roi_w","label":"ROI 宽(0=全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 宽（≤0 = 全图）"},
//     {"name":"roi_h","label":"ROI 高(0=全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 高（≤0 = 全图）"},
//     {"name":"external_only","label":"只取外轮廓","type":"int","default":1,"min":0,"max":1,"description":"1=只取最外层轮廓"},
//     {"name":"min_area","label":"最小面积","type":"number","default":1,"min":0,"max":10000000,"description":"面积过滤（像素²）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 轮廓测量（ROI 版）：仅在 ROI 内提取轮廓，结果坐标（包围盒/质心/最小外接矩形/
/// 最小外接圆）平移回全图坐标系。
/// [in]  roi_x/y/w/h  同 ConnectedComponentsROI（w 或 h <= 0 = 全图；无交集 → -3）
/// [in]  external_only/min_area  同 AnalyzeContours
/// [out] out_contours  malloc 数组（调用方用 Image2DAlg_FreeContours 释放）
/// [out] out_count     数量；无结果时 *out_contours = NULL、*out_count = 0、仍返回 0
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4 或 ROI 与图像无交集；
///       -4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_ContourInfo* ct = NULL;  int nct = 0;
///   int rc = Image2DAlg_AnalyzeContoursROI(&bin, 100, 80, 400, 300,
///                                          1, 10, &ct, &nct);
///   if (rc == 0) { /* 同 AnalyzeContours：ct[0..nct) 为 ROI 内轮廓量测 */ }
///   Image2DAlg_FreeContours(ct);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_AnalyzeContoursROI(const Image2DAlg_Image* in,
                                                    int roi_x, int roi_y,
                                                    int roi_w, int roi_h,
                                                    int external_only, int min_area,
                                                    Image2DAlg_ContourInfo** out_contours,
                                                    int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.contour_cloud","name":"轮廓点云","group":"2D 图像","category":"处理","description":"轮廓原始点集导出为 z=0 点云（宿主 3D 工作台查看轮廓）"},
//   "method": "Image2DAlg_ContourPoints",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"external_only","label":"只取外轮廓","type":"int","default":1,"min":0,"max":1,"description":"1=只取最外层轮廓"},
//     {"name":"min_area","label":"最小面积","type":"number","default":1,"min":0,"max":10000000,"description":"面积过滤（像素²）"}
//   ],
//   "outputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 轮廓原始点集导出（供宿主绘制轮廓 / 上层二次处理）。
/// [in]  in             二值语义：非零像素为前景
/// [in]  external_only != 0 只取最外层轮廓；0 = 全部
/// [in]  min_area      面积过滤（同 AnalyzeContours）
/// [out] out_xy        全部轮廓点扁平拼接 [x0,y0,x1,y1,...]（float，malloc；
///                     缓冲共 2*out_points 个 float）
/// [out] out_points    点个数（每个点占 2 个 float）
/// [out] out_offsets   每条轮廓的起始"点索引"（int 数组，长度 = 轮廓数；malloc）
///                     第 k 条轮廓的点 = out_xy[out_offsets[k]*2 .. 终点*2)——
///                     终点在 k+1 < out_contours 时取 out_offsets[k+1]、末条
///                     轮廓取 out_points（offsets 无哨兵项，勿读 offsets[轮廓数]）
/// [out] out_contours  轮廓条数
/// 点序与 cv::findContours 一致（CHAIN_APPROX_SIMPLE 压缩拐点）；
/// 无结果时各出参置 NULL/0、返回 0。
/// 释放：两个数组必须成对交给 Image2DAlg_FreeContourPoints(*out_xy, *out_offsets)
///       ——它内部对两个指针各 free 一次（free(NULL) 是空操作，无结果时的 NULL
///       数组也可直接传）；释放后调用方自行把两个变量置 NULL（本函数不回写）。
/// 调用链示例：
///   float* xy = NULL;  int npts = 0;
///   int*   off = NULL; int ncont = 0;
///   int rc = Image2DAlg_ContourPoints(bin, 1, 10, &xy, &npts, &off, &ncont);
///   if (rc == 0) {
///       for (int k = 0; k < ncont; ++k) {
///           int beg = off[k];
///           int end = (k + 1 < ncont) ? off[k + 1] : npts;   // offsets 无哨兵项
///           // 第 k 条轮廓点 = (xy[2*i], xy[2*i+1])，i ∈ [beg, end)
///       }
///   }
///   Image2DAlg_FreeContourPoints(xy, off);   // 两个指针一次交出
/// 返回：0 成功（含无结果）；-1 空指针/空图；-3 通道数非 1/3/4；
///       -4 内存不足；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_ContourPoints(const Image2DAlg_Image* in,
                                               int external_only, int min_area,
                                               float** out_xy, int* out_points,
                                               int** out_offsets, int* out_contours);

/// 释放轮廓点集（两个数组各自 free，均 NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeContourPoints(float* xy, int* offsets);

/// 模板匹配（滑动窗口相似度）。
/// [in]  image/templ  两图通道数必须一致（否则 -3），模板不得大于图像（否则 -3）
/// [in]  method       cv::TemplateMatchModes 0~5（0/1 = SQDIFF 系）
/// [out] out_score    得分：SQDIFF 系越小越好（0=完全一致），其余越大越好（1=归一化满值）
/// [out] out_x/out_y  最佳匹配的模板左上角（图像坐标系）
/// 无独立节点，语义由 alg.image2d.match_template_subpix 节点覆盖（其为严格超集）。
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~5、通道不一致、通道数非 1/3/4；
///       -99 OpenCV 异常。输出均为标量出参，不 malloc。
/// 调用链示例：
///   double score = 0;  int mx = 0, my = 0;
///   int rc = Image2DAlg_MatchTemplate(&img, &tpl, 3, &score, &mx, &my);
///   if (rc == 0) { /* 命中左上角 (mx,my)，得分 score（语义随 method） */ }
///   // 三个标量出参由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_MatchTemplate(const Image2DAlg_Image* image,
                                               const Image2DAlg_Image* templ, int method,
                                               double* out_score, int* out_x, int* out_y);

/// 多尺度模板匹配：在 [scale_lo, scale_hi] 内以 scale_step 步进缩放模板逐一匹配，
/// 取跨尺度最佳的位置 / 得分 / 尺度。
/// [in]  scale_lo/hi/step  尺度范围与步进（step <= 0、scale_lo <= 0 或 lo > hi → -3；
///                         遍历次数 = (hi-lo)/step + 1，注意范围别开太大）
/// [out] out_score/out_x/out_y  最佳位置的得分与模板左上角（图像坐标系）
/// [out] out_scale         最佳尺度（实际使用的缩放系数）
/// 某尺度下模板缩放后越出图像则跳过该尺度；所有尺度均越界 → -3。
/// 结果坐标在图像坐标系（模板按该尺度缩放后贴上的左上角）。
/// 无独立节点，语义由 alg.image2d.match_template_ex 节点覆盖（angle_lo=angle_hi
/// 退化为纯尺度搜索，结果等价）。
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~5、通道不一致、scale_step <= 0、
///       scale_lo <= 0、scale_lo > scale_hi、通道数非 1/3/4，或所有尺度下模板都放不进图像；
///       -99 OpenCV 异常。输出均为标量出参，不 malloc。
/// 调用链示例：
///   double score = 0, scale = 0;  int mx = 0, my = 0;
///   int rc = Image2DAlg_MatchTemplateMulti(&img, &tpl, 3, 0.8, 1.2, 0.1,
///                                          &score, &mx, &my, &scale);
///   if (rc == 0) { /* 命中左上角 (mx,my)、命中尺度 scale、得分 score */ }
///   // 四个标量出参由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_MatchTemplateMulti(const Image2DAlg_Image* image,
                                                    const Image2DAlg_Image* templ, int method,
                                                    double scale_lo, double scale_hi,
                                                    double scale_step,
                                                    double* out_score, int* out_x, int* out_y,
                                                    double* out_scale);

// ---------------- 模板匹配增强（封装 ImageProcessor（Shapely2DCore）20 节） ----------------

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.match_template_masked","name":"掩膜匹配","group":"2D 图像","category":"处理","description":"带掩膜模板匹配（遮挡/干扰背景鲁棒；method 仅 0/3）：输出命中外框，得分并入节点消息"},
//   "method": "Image2DAlg_MatchTemplateMasked",
//   "inputs": [
//     {"name":"搜索图","type":"image"},
//     {"name":"模板","type":"image"},
//     {"name":"掩膜","type":"image"}
//   ],
//   "params": [
//     {"name":"method","label":"匹配方法(仅0/3)","type":"int","default":3,"min":0,"max":5,"description":"匹配方法（仅 0/3 支持，默认 3=CCORR_NORMED）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 带掩膜的模板匹配：只统计 mask 非零区域（遮挡/干扰背景下的鲁棒匹配）。
/// [in]  mask    与 templ 同尺寸 1 通道图（非 0 = 参与匹配；2/3/4 通道 → -3）
/// [in]  method  仅 0（TM_SQDIFF）/ 3（TM_CCORR_NORMED）支持掩膜（OpenCV 4.4
///               限制），其他 method → -3
/// 输出语义同 MatchTemplate（左上角坐标；SQDIFF 越小越好）。
/// 返回：0 成功；-1 空指针/空图；-3 method 非 0/3、mask 通道非 1、两图通道不一致、
///       模板与 mask 尺寸不等、模板大于图像、通道数非 1/3/4，或匹配结果为空；
///       -99 OpenCV 异常。输出均为标量出参，不 malloc。
/// 调用链示例：
///   double score = 0;  int mx = 0, my = 0;
///   int rc = Image2DAlg_MatchTemplateMasked(&img, &tpl, &mask, 3,
///                                           &score, &mx, &my);
///   if (rc == 0) { /* 仅掩膜非 0 区域参与评分；命中左上角 (mx,my) */ }
///   // 三个标量出参由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_MatchTemplateMasked(const Image2DAlg_Image* image,
                                                     const Image2DAlg_Image* templ,
                                                     const Image2DAlg_Image* mask, int method,
                                                     double* out_score, int* out_x, int* out_y);

/// 旋转模板搜索（Mark 点带角度对位）：逐角度旋转模板匹配，取全局最优。
/// [in]  angle_start/end/step  角度范围（度，end >= start；step > 0，否则 -3）
/// [out] out_cx/out_cy  模板**中心**落在 image 上的位置（亚像素——注意与
///                      MatchTemplate 的左上角语义不同）
/// [out] out_angle      命中角度（度，逆时针）；[out] out_score 得分
/// 两图通道必须一致。代价：每角度一次全图匹配，大图建议先粗搜。
/// 无独立节点，语义由 alg.image2d.match_template_ex 节点覆盖（scale_lo=scale_hi
/// 退化；Ex 输出模板中心坐标语义相同）。
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~5、通道不一致、angle_step <= 0、
///       angle_end < angle_start，或通道数非 1/3/4；-99 OpenCV 异常。输出均为标量出参，不 malloc。
/// 调用链示例：
///   double score = 0, cx = 0, cy = 0, angle = 0;
///   int rc = Image2DAlg_MatchTemplateRotated(&img, &tpl, -10.0, 10.0, 1.0, 3,
///                                            &score, &cx, &cy, &angle);
///   if (rc == 0) { /* 命中模板中心 (cx,cy)、命中角度 angle（度）、得分 score */ }
///   // 四个标量出参由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_MatchTemplateRotated(const Image2DAlg_Image* image,
                                                      const Image2DAlg_Image* templ,
                                                      double angle_start, double angle_end,
                                                      double angle_step, int method,
                                                      double* out_score, double* out_cx,
                                                      double* out_cy, double* out_angle);

/// 多目标模板匹配：按得分从优到劣提取至多 max_matches 个目标（NMS 去重）。
/// [in]  score_threshold  SQDIFF 系 = "得分 <= 阈值"命中，其余 = "得分 >= 阈值"
/// [in]  max_matches      最多输出数（>= 1，否则 -3）
/// [in]  nms_radius       非极大值抑制半径（像素，>= 0）
/// [out] out_matches      malloc 数组（用 Image2DAlg_FreeMatches 释放）；loc = 模板左上角
/// [out] out_count        数量；无命中时 *out_matches = NULL、*out_count = 0、返回 0
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~5、通道不一致、模板大于图像、
///       max_matches < 1 或 nms_radius < 0；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_Match* ms = NULL;  int nm = 0;
///   int rc = Image2DAlg_FindAllMatches(&img, &tpl, 3, 0.8, 10, 5, &ms, &nm);
///   if (rc == 0) {
///       for (int i = 0; i < nm; ++i) { /* ms[i].x/y 左上角，ms[i].score 得分 */ }
///   }
///   Image2DAlg_FreeMatches(ms);   // NULL 安全；无命中时 ms 仍为 NULL、nm 为 0
typedef struct Image2DAlg_Match {
    double x, y;      // 模板左上角（图像坐标系）
    double score;     // 得分（语义随 method）
} Image2DAlg_Match;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.find_matches","name":"多目标匹配","group":"2D 图像","category":"处理","description":"多目标模板匹配（NMS 去重）：输出命中外框标注，位置/得分并入节点消息"},
//   "method": "Image2DAlg_FindAllMatches",
//   "inputs": [
//     {"name":"搜索图","type":"image"},
//     {"name":"模板","type":"image"}
//   ],
//   "params": [
//     {"name":"method","label":"匹配方法","type":"int","default":5,"min":0,"max":5,"description":"cv::TemplateMatchModes（默认 5=归一化相关）"},
//     {"name":"score_threshold","label":"得分阈值","type":"number","default":0.8,"min":0,"max":1,"description":"得分阈值（SQDIFF 系=得分≤阈值命中，其余=≥）"},
//     {"name":"max_matches","label":"最大目标数","type":"int","default":10,"min":1,"max":100,"description":"最多输出数"},
//     {"name":"nms_radius","label":"NMS 半径","type":"int","default":5,"min":0,"max":100,"description":"非极大值抑制半径（像素）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

IMAGE2DALG_EXPORT int Image2DAlg_FindAllMatches(const Image2DAlg_Image* image,
                                                const Image2DAlg_Image* templ, int method,
                                                double score_threshold, int max_matches,
                                                int nms_radius,
                                                Image2DAlg_Match** out_matches, int* out_count);

/// 释放匹配结果数组（直接 free 指针本身；NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeMatches(Image2DAlg_Match* matches);

/// 模板匹配（ROI 版）：仅在 ROI 内匹配，命中左上角平移回全图坐标系。
/// [in]  roi_x/y/w/h  同 ConnectedComponentsROI（w/h <= 0 = 全图；无交集 → -3）；
///                    模板大于 ROI → -3
/// [out] out_score    最佳匹配得分（语义随 method，同 MatchTemplate；标量出参）
/// [out] out_x/out_y  命中左上角坐标（已平移回全图坐标系；标量出参）
/// 无独立节点，语义由 alg.image2d.find_matches_roi 节点覆盖（max_matches=1 即
/// 单目标 ROI 匹配）。
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~5、通道不一致、通道数非 1/3/4、
///       ROI 与图像无交集或模板大于 ROI；-99 OpenCV 异常。
/// 内存：三个标量出参由调用方提供，本函数不 malloc。失败状态：-1/-3 时不写入
///       （保持调用方原值），调用方须以返回码为准、勿读旧值当结果。
/// 调用链示例：
///   double score = 0;  int mx = 0, my = 0;
///   int rc = Image2DAlg_MatchTemplateROI(&img, 100, 80, 400, 300, &tpl, 3,
///                                        &score, &mx, &my);
///   if (rc == 0) { /* (mx,my) 已平移回全图坐标系 */ }
///   // 三个标量出参由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_MatchTemplateROI(const Image2DAlg_Image* image,
                                                  int roi_x, int roi_y, int roi_w, int roi_h,
                                                  const Image2DAlg_Image* templ, int method,
                                                  double* out_score, int* out_x, int* out_y);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.find_matches_roi","name":"多目标模板匹配ROI","group":"2D 图像","category":"处理","description":"仅在 ROI 内提取多目标（NMS 在 ROI 内进行，命中坐标平移回全图系）：限区搜索省时并屏蔽区外干扰，Mark 阵列区域全检"},
//   "method": "Image2DAlg_FindAllMatchesROI",
//   "inputs": [
//     {"name":"搜索图","type":"image"},
//     {"name":"模板","type":"image"}
//   ],
//   "params": [
//     {"name":"roi_x","label":"ROI X","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 X"},
//     {"name":"roi_y","label":"ROI Y","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 Y"},
//     {"name":"roi_w","label":"ROI 宽(0全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 宽（<=0 = 全图，同 find_matches）"},
//     {"name":"roi_h","label":"ROI 高(0全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 高（<=0 = 全图）"},
//     {"name":"method","label":"匹配方法","type":"int","default":5,"min":0,"max":5,"description":"cv::TemplateMatchModes（5=CCOEFF_NORMED 归一化相关）"},
//     {"name":"score_threshold","label":"得分阈值","type":"number","default":0.8,"min":0,"max":1,"description":"SQDIFF 系 = 得分<=阈值命中，其余 = >=阈值"},
//     {"name":"max_matches","label":"最多输出数","type":"int","default":10,"min":1,"max":100,"description":"最多输出目标数（按得分从优到劣）"},
//     {"name":"nms_radius","label":"NMS半径","type":"int","default":5,"min":0,"max":100,"description":"非极大值抑制半径（像素，ROI 内）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 多目标模板匹配（ROI 版）：仅在 ROI 内匹配，命中左上角平移回全图坐标系，
/// NMS 在 ROI 内进行。模板大于 ROI → -3。
/// [in]  method/score_threshold/max_matches/nms_radius  同 FindAllMatches
/// [out] out_matches   malloc 数组（调用方用 Image2DAlg_FreeMatches 释放）；loc = 模板左上角
/// [out] out_count     数量；无命中时 *out_matches = NULL、*out_count = 0、仍返回 0
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~5、通道不一致、max_matches < 1、
///       nms_radius < 0、ROI 与图像无交集或模板大于 ROI；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_Match* ms = NULL;  int nm = 0;
///   int rc = Image2DAlg_FindAllMatchesROI(&img, 100, 80, 400, 300, &tpl, 3,
///                                         0.8, 10, 5, &ms, &nm);
///   if (rc == 0) { /* 同 FindAllMatches，坐标已平移回全图坐标系 */ }
///   Image2DAlg_FreeMatches(ms);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_FindAllMatchesROI(const Image2DAlg_Image* image,
                                                   int roi_x, int roi_y, int roi_w, int roi_h,
                                                   const Image2DAlg_Image* templ, int method,
                                                   double score_threshold, int max_matches,
                                                   int nms_radius,
                                                   Image2DAlg_Match** out_matches, int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.match_template_ex","name":"Mark 点对位","group":"2D 图像","category":"处理","description":"多尺度×多角度模板匹配对位：输出中心十字标注，score/中心/尺度/角度并入节点消息"},
//   "method": "Image2DAlg_MatchTemplateEx",
//   "inputs": [
//     {"name":"搜索图","type":"image"},
//     {"name":"模板","type":"image"}
//   ],
//   "params": [
//     {"name":"method","label":"匹配方法","type":"int","default":5,"min":0,"max":5,"description":"cv::TemplateMatchModes（默认 5=CCOEFF_NORMED 归一化相关）"},
//     {"name":"scale_lo","label":"尺度下限","type":"number","default":0.8,"min":0.01,"max":10,"description":"尺度搜索下限"},
//     {"name":"scale_hi","label":"尺度上限","type":"number","default":1.2,"min":0.01,"max":10,"description":"尺度搜索上限"},
//     {"name":"scale_step","label":"尺度步进","type":"number","default":0.05,"min":0.001,"max":10,"description":"尺度步距"},
//     {"name":"angle_lo","label":"角度下限(度)","type":"number","default":-15,"min":-360,"max":360,"description":"角度搜索下限（度，逆时针）"},
//     {"name":"angle_hi","label":"角度上限(度)","type":"number","default":15,"min":-360,"max":360,"description":"角度搜索上限（度）"},
//     {"name":"angle_step","label":"角度步进(度)","type":"number","default":1,"min":0.01,"max":90,"description":"角度步距（度）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 多尺度 × 多角度组合模板匹配（Mark 点缩放+旋转对位）：
/// 在 [scale_lo,scale_hi] 步进 scale_slot 的每个尺度上做旋转搜索
///（[angle_lo,angle_hi] 步进 angle_step），取跨尺度全局最优。
/// [out] out_score      最佳得分
/// [out] out_cx/out_cy  模板**中心**落点（亚像素）；[out] out_scale/out_angle
/// [out] out_scale / out_angle  命中尺度与角度（度，逆时针）
/// 参数校验同 MatchTemplateMulti / MatchTemplateRotated；某尺度下模板越界跳过。
/// 代价 = 尺度数 × 角度数 次全图匹配——先粗后精属调用方优化。
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~5、通道不一致、scale_step/angle_step <= 0、
///       scale_lo <= 0、scale_lo > scale_hi、angle_hi < angle_lo、通道数非 1/3/4，
///       或所有尺度下模板都放不进图像；-99 OpenCV 异常。输出均为标量出参，不 malloc。
/// 调用链示例：
///   double score = 0, cx = 0, cy = 0, scale = 0, angle = 0;
///   int rc = Image2DAlg_MatchTemplateEx(&img, &tpl, 3, 0.8, 1.2, 0.1,
///                                       -10.0, 10.0, 1.0,
///                                       &score, &cx, &cy, &scale, &angle);
///   if (rc == 0) { /* 命中模板中心 (cx,cy)、尺度 scale、角度 angle */ }
///   // 五个标量出参由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_MatchTemplateEx(const Image2DAlg_Image* image,
                                                 const Image2DAlg_Image* templ, int method,
                                                 double scale_lo, double scale_hi,
                                                 double scale_step,
                                                 double angle_lo, double angle_hi,
                                                 double angle_step,
                                                 double* out_score, double* out_cx,
                                                 double* out_cy, double* out_scale,
                                                 double* out_angle);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.match_template_pyramid","name":"金字塔对位","group":"2D 图像","category":"处理","description":"金字塔粗搜加速的旋转+尺度模板匹配（match_template_ex 提速版，2~3 层典型提速 4~10 倍）：输出模板中心落点，语义与 ex 一致"},
//   "method": "Image2DAlg_MatchTemplatePyramid",
//   "inputs": [
//     {"name":"搜索图","type":"image"},
//     {"name":"模板","type":"image"}
//   ],
//   "params": [
//     {"name":"method","label":"匹配方法","type":"int","default":5,"min":0,"max":5,"description":"建议归一化类（SQDIFF 系得分跨层不可比）"},
//     {"name":"scale_lo","label":"尺度下限","type":"number","default":0.8,"min":0.01,"max":10,"description":"尺度搜索范围下限"},
//     {"name":"scale_hi","label":"尺度上限","type":"number","default":1.2,"min":0.01,"max":10,"description":"尺度搜索范围上限"},
//     {"name":"scale_step","label":"尺度步进","type":"number","default":0.05,"min":0.001,"max":10,"description":"尺度步进（范围勿开过大：代价=尺度数×角度数）"},
//     {"name":"angle_lo","label":"角度下限","type":"number","default":-15,"min":-360,"max":360,"description":"角度下限（度，逆时针）"},
//     {"name":"angle_hi","label":"角度上限","type":"number","default":15,"min":-360,"max":360,"description":"角度上限（度，逆时针）"},
//     {"name":"angle_step","label":"角度步进","type":"number","default":1,"min":0.01,"max":90,"description":"角度步进（度）"},
//     {"name":"levels","label":"金字塔层数","type":"int","default":2,"min":1,"max":6,"description":">6 自动截断；模板最小边<12 或图像最小边<32 时自动截断（小模板用 ex）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 金字塔粗搜加速的旋转+尺度模板匹配（Ex 的提速版，单目标）。
/// 两段式：在顶层粗化图上做全范围粗搜 → 逐级回原图，仅在粗解 ±1 步进邻域内精化。
/// [in]  levels  金字塔层数（>= 1，否则 -3；> 6 自动截断；1 = 等价 MatchTemplateEx）。
///               层数同时受"模板最小边 >= 12 / 图像最小边 >= 32"约束自动截断
///               （粗层模板过小会丧失角度判别力——小模板请直接用 MatchTemplateEx）
/// [out] 语义同 MatchTemplateEx（cx/cy = 模板中心落点，已映射回原图坐标系）
/// 注意：粗搜在低分辨率进行——弱纹理/低对比模板在粗层判别力不足，定位精度低于 Ex 接口（先用 Ex 验证再切本接口）；
///       SQDIFF 系得分跨层不可比，建议归一化类 method（CCORR/CCOEFF_NORMED）。
/// 耗时 ≈ 顶层全范围搜索 + 每层 9 次精化匹配——层数 2~3 时典型提速 4~10 倍。
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~5、通道不一致、scale_step/angle_step <= 0、
///       scale_lo <= 0、scale_lo > scale_hi、angle_hi < angle_lo、levels < 1、通道数非 1/3/4，
///       或所有尺度下模板都放不进图像；-99 OpenCV 异常。输出均为标量出参，不 malloc。
/// 调用链示例：
///   double score = 0, cx = 0, cy = 0, scale = 0, angle = 0;
///   int rc = Image2DAlg_MatchTemplatePyramid(&img, &tpl, 3, 0.8, 1.2, 0.1,
///                                            -10.0, 10.0, 1.0, 4,
///                                            &score, &cx, &cy, &scale, &angle);
///   if (rc == 0) { /* levels 层金字塔逐层细化后的中心/尺度/角度 */ }
///   // 五个标量出参由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_MatchTemplatePyramid(const Image2DAlg_Image* image,
                                                      const Image2DAlg_Image* templ, int method,
                                                      double scale_lo, double scale_hi,
                                                      double scale_step,
                                                      double angle_lo, double angle_hi,
                                                      double angle_step, int levels,
                                                      double* out_score, double* out_cx,
                                                      double* out_cy, double* out_scale,
                                                      double* out_angle);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.match_template_subpix","name":"亚像素对位","group":"2D 图像","category":"处理","description":"模板匹配 + 三分点抛物线亚像素细化（±0.5px）：输出中心十字标注，score/位置并入节点消息"},
//   "method": "Image2DAlg_MatchTemplateSubPix",
//   "inputs": [
//     {"name":"搜索图","type":"image"},
//     {"name":"模板","type":"image"}
//   ],
//   "params": [
//     {"name":"method","label":"匹配方法","type":"int","default":5,"min":0,"max":5,"description":"cv::TemplateMatchModes（默认 5=归一化相关）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 亚像素模板匹配：整像素峰 + 三分点抛物线插值（±0.5 像素修正）。
/// [out] out_x/out_y  亚像素左上角坐标；[out] out_score 插值后得分
/// 其余语义同 MatchTemplate（封装 ImageProcessor::findBestMatchSubPix）。
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~5、通道不一致、模板大于图像、
///       通道数非 1/3/4；-99 OpenCV 异常。输出均为标量出参，不 malloc。
/// 调用链示例：
///   double score = 0;  double px = 0, py = 0;
///   int rc = Image2DAlg_MatchTemplateSubPix(&img, &tpl, 3, &score, &px, &py);
///   if (rc == 0) { /* 亚像素命中左上角 (px,py)，精度 ±0.5 像素 */ }
///   // 三个标量出参由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_MatchTemplateSubPix(const Image2DAlg_Image* image,
                                                     const Image2DAlg_Image* templ, int method,
                                                     double* out_score, double* out_x,
                                                     double* out_y);

/// 多目标 × 旋转 × 尺度组合搜索（Mark 阵列全检）：
/// 在每个 (scale, angle) 组合上做多目标匹配，跨组合合并做全局 NMS
///（中心距离 > nms_radius 去重），按得分从优到劣输出至多 max_matches 个目标。
/// [in]  score_threshold  SQDIFF 系 = "得分 <= 阈值"命中，其余 = "得分 >= 阈值"
/// [in]  max_matches      最多输出数（>= 1，否则 -3）
/// [in]  nms_radius       全局 NMS 半径（像素，>= 0；以模板中心为准）
/// [in]  scale_lo/hi/step、angle_lo/hi/step  校验同 MatchTemplateEx
/// [out] out_matches      malloc 数组（用 Image2DAlg_FreeMatchesEx 释放）；cx/cy = 模板
///                        **中心**落点（整数精度，亚像素精化接 MatchTemplateSubPix）
/// [out] out_count        数量；无命中时 *out_matches = NULL、*out_count = 0、返回 0
/// 代价 = 尺度数 × 角度数 次全图匹配 + 每次多目标提取——范围勿开过大。
/// 返回：0 成功；-1 空指针/空图；-3 method 不在 0~5、通道不一致、max_matches < 1、
///       nms_radius < 0、scale_lo/hi/step 或 angle_lo/hi/step 取值非法；-4 内存不足；
///       -99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_MatchEx* ms = NULL;  int nm = 0;
///   int rc = Image2DAlg_FindAllMatchesEx(&img, &tpl, 3, 0.8, 10, 5,
///                                        0.8, 1.2, 0.1, -10.0, 10.0, 1.0,
///                                        &ms, &nm);
///   if (rc == 0) {
///       for (int i = 0; i < nm; ++i) {
///           // ms[i].cx/cy 为模板中心；scale/angle 为命中尺度与角度
///       }
///   }
///   Image2DAlg_FreeMatchesEx(ms);   // NULL 安全；无命中时 ms 仍为 NULL
typedef struct Image2DAlg_MatchEx {
    double cx, cy;    // 模板中心落点（图像坐标系，整数精度）
    double score;     // 得分（语义随 method）
    double scale;     // 命中尺度
    double angle;     // 命中角度（度，逆时针）
} Image2DAlg_MatchEx;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.find_matches_ex","name":"Mark 阵列全检","group":"2D 图像","category":"处理","description":"多目标×旋转×尺度组合模板匹配（Mark 阵列全检，全局 NMS）：输出中心十字标注，位置/尺度/角度/得分并入节点消息"},
//   "method": "Image2DAlg_FindAllMatchesEx",
//   "inputs": [
//     {"name":"搜索图","type":"image"},
//     {"name":"模板","type":"image"}
//   ],
//   "params": [
//     {"name":"method","label":"匹配方法","type":"int","default":5,"min":0,"max":5,"description":"cv::TemplateMatchModes（默认 5=归一化相关）"},
//     {"name":"score_threshold","label":"得分阈值","type":"number","default":0.6,"min":0,"max":1,"description":"得分阈值（SQDIFF 系=得分≤阈值命中，其余=≥）"},
//     {"name":"max_matches","label":"最大目标数","type":"int","default":50,"min":1,"max":200,"description":"最多输出数"},
//     {"name":"nms_radius","label":"NMS 半径","type":"int","default":10,"min":0,"max":200,"description":"全局 NMS 半径（模板中心距，像素）"},
//     {"name":"scale_lo","label":"尺度下限","type":"number","default":0.9,"min":0.01,"max":10,"description":"尺度搜索下限"},
//     {"name":"scale_hi","label":"尺度上限","type":"number","default":1.1,"min":0.01,"max":10,"description":"尺度搜索上限"},
//     {"name":"scale_step","label":"尺度步进","type":"number","default":0.05,"min":0.001,"max":10,"description":"尺度步距"},
//     {"name":"angle_lo","label":"角度下限(度)","type":"number","default":-5,"min":-360,"max":360,"description":"角度搜索下限（度）"},
//     {"name":"angle_hi","label":"角度上限(度)","type":"number","default":5,"min":-360,"max":360,"description":"角度搜索上限（度）"},
//     {"name":"angle_step","label":"角度步进(度)","type":"number","default":1,"min":0.01,"max":90,"description":"角度步距（度）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

IMAGE2DALG_EXPORT int Image2DAlg_FindAllMatchesEx(const Image2DAlg_Image* image,
                                                  const Image2DAlg_Image* templ, int method,
                                                  double score_threshold, int max_matches,
                                                  int nms_radius,
                                                  double scale_lo, double scale_hi,
                                                  double scale_step,
                                                  double angle_lo, double angle_hi,
                                                  double angle_step,
                                                  Image2DAlg_MatchEx** out_matches,
                                                  int* out_count);

/// 释放扩展匹配结果数组（直接 free 指针本身；NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeMatchesEx(Image2DAlg_MatchEx* matches);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.hsv_threshold","name":"HSV 分割","group":"2D 图像","category":"处理","description":"HSV 色彩阈值分割，输出 0/255 掩膜"},
//   "method": "Image2DAlg_HSVThreshold",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"h_lo","label":"色相下限","type":"number","default":0,"min":0,"max":180,"description":"色调下限 [0,180]（红色跨 0 需两节点取并集）"},
//     {"name":"h_hi","label":"色相上限","type":"number","default":180,"min":0,"max":180,"description":"色调上限 [0,180]"},
//     {"name":"s_lo","label":"饱和下限","type":"number","default":0,"min":0,"max":255,"description":"饱和度下限 [0,255]"},
//     {"name":"s_hi","label":"饱和上限","type":"number","default":255,"min":0,"max":255,"description":"饱和度上限 [0,255]"},
//     {"name":"v_lo","label":"明度下限","type":"number","default":0,"min":0,"max":255,"description":"明度下限 [0,255]"},
//     {"name":"v_hi","label":"明度上限","type":"number","default":255,"min":0,"max":255,"description":"明度上限 [0,255]"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// HSV 色彩阈值分割（输出 1 通道 0/255 掩膜）。
/// [in]  h_lo/h_hi  色相范围 [0,180]（OpenCV HSV；红色跨 0 需两次调用取并集）
/// [in]  s_lo/hi    饱和度范围 [0,255]
/// [in]  v_lo/hi    明度范围 [0,255]
/// 输入须为彩色（3/4 通道，灰度图 → -3）；4 通道先去 alpha。
/// 返回：0 成功；-1 空指针/空图；-3 输入为灰度（1 通道无 HSV 语义）或通道数非法
///       （2 通道等）；-4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_HSVThreshold(const Image2DAlg_Image* in,
                                              double h_lo, double h_hi,
                                              double s_lo, double s_hi,
                                              double v_lo, double v_hi,
                                              Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.hsv_threshold_wrap","name":"HSV 分割(跨0)","group":"2D 图像","category":"处理","description":"HSV 阈值分割 wrap 版：h_lo>h_hi 自动环绕区间（红色跨 0）"},
//   "method": "Image2DAlg_HSVThresholdWrap",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"h_lo","label":"色相下限","type":"number","default":170,"min":0,"max":180,"description":"色调下限（h_lo > h_hi 自动按环绕区间 [h_lo,180]∪[0,h_hi]，红色跨 0 无需并集）"},
//     {"name":"h_hi","label":"色相上限","type":"number","default":10,"min":0,"max":180,"description":"色调上限"},
//     {"name":"s_lo","label":"饱和下限","type":"number","default":0,"min":0,"max":255,"description":"饱和度下限 [0,255]"},
//     {"name":"s_hi","label":"饱和上限","type":"number","default":255,"min":0,"max":255,"description":"饱和度上限 [0,255]"},
//     {"name":"v_lo","label":"明度下限","type":"number","default":0,"min":0,"max":255,"description":"明度下限 [0,255]"},
//     {"name":"v_hi","label":"明度上限","type":"number","default":255,"min":0,"max":255,"description":"明度上限 [0,255]"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// HSV 色彩阈值分割（wrap 版）：h_lo > h_hi 时自动按环绕区间处理
///（即 [h_lo,180] ∪ [0,h_hi]，专治红色跨 0；h_lo <= h_hi 时与 HSVThreshold 等价）。
/// s/v 区间语义不变。其余同 HSVThreshold。
/// 返回：0 成功；-1 空指针/空图；-3 输入为灰度（1 通道无 HSV 语义）或通道数非法
///       （2 通道等）；-4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_HSVThresholdWrap(const Image2DAlg_Image* in,
                                                  double h_lo, double h_hi,
                                                  double s_lo, double s_hi,
                                                  double v_lo, double v_hi,
                                                  Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.absdiff","name":"批板差分","group":"2D 图像","category":"处理","description":"基准板与待检板逐像素差的绝对值（尺寸/通道须一致）——再接阈值化节点即缺陷检出链"},
//   "method": "Image2DAlg_AbsDiff",
//   "inputs": [
//     {"name":"基准板","type":"image"},
//     {"name":"待检板","type":"image"}
//   ],
//   "params": [],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 批板差分：两图逐像素差的绝对值（AOI 检出核心手段，差值图再阈值即缺陷区）。
/// [in]  in1/in2  尺寸与通道必须一致（否则 -3）
/// 返回：0 成功；-1 空指针/空图；-3 两图尺寸或类型（深度/通道数）不一致，或通道数
///       非 1/3/4；-4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_AbsDiff(const Image2DAlg_Image* in1,
                                         const Image2DAlg_Image* in2,
                                         Image2DAlg_Image* out);

// ---------------- 点集拟合（xy 为交错数组 [x0,y0,x1,y1,...]，count 为点数） ----------------

/// 最小二乘圆拟合（Kåsa 代数法，SVD 求解）。
/// [in]  xy/count  点集（count >= 3，否则 -3）
/// [out] out       圆心 / 半径 / 残差
/// 退化输入口径：无解或 r² <= 0（完全重合等）→ -3；点近共线时有解但半径无几何约束，
/// 输出大半径圆且不返回错误，调用方应结合 rms 判断质量；
/// 典型合格拟合 rms 与输入噪声同量级。
/// 返回：0 成功；-1 xy 或 out 为 NULL；-3 count < 3 或退化（无解 / r² <= 0，完全重合等）；
///       -99 OpenCV 异常。out 四个字段（cx/cy/r/rms）成功时写满，不 malloc、无需 Free*；
///       失败时 out 不被写，保持调用方初值。
typedef struct Image2DAlg_CircleFit {
    double cx, cy;    // 圆心（像素）
    double r;         // 半径（像素）
    double rms;       // 残差均方根（像素）：sqrt(Σ(|p-c|-r)²/N)
} Image2DAlg_CircleFit;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.fit_circle","name":"单目标圆拟合","group":"2D 图像","category":"处理","description":"点集最小二乘圆拟合（Kåsa 代数法 + SVD）：圆心/半径/残差 rms 并入节点消息，无端口输出；输入点集可来自 contour_cloud / corner_sub_pix 等节点"},
//   "method": "Image2DAlg_FitCircle",
//   "inputs": [
//     {"name":"点集","type":"cloud"}
//   ],
//   "params": [],
//   "outputs": [],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

IMAGE2DALG_EXPORT int Image2DAlg_FitCircle(const float* xy, int count,
                                           Image2DAlg_CircleFit* out);

/// 直线拟合（DIST_L2 最小二乘；内部按像素取整——输入来自图像坐标）。
/// [in]  xy/count  点集（count >= 2，否则 -3）
/// [out] out       方向 / 线上一点 / 残差
typedef struct Image2DAlg_LineFit {
    double vx, vy;    // 单位方向向量
    double x0, y0;    // 线上一点（像素）
    double rms;       // 点到直线垂直距离 RMS（像素）
} Image2DAlg_LineFit;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.fit_line","name":"单目标直线拟合","group":"2D 图像","category":"处理","description":"点集 DIST_L2 最小二乘直线拟合：线上点/方向向量/残差 rms 并入节点消息，无端口输出；输入点集可来自 contour_cloud 等节点"},
//   "method": "Image2DAlg_FitLine",
//   "inputs": [
//     {"name":"点集","type":"cloud"}
//   ],
//   "params": [],
//   "outputs": [],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 返回：0 成功；-1 xy 或 out 为 NULL；-3 count < 2（含 count 为负）；
///       -99 OpenCV 异常。out 的五个字段由本函数**写满**（不 malloc，无需 Free*）；
///       -1/-3/-99 时 out **不被写**，保持调用方初值。
IMAGE2DALG_EXPORT int Image2DAlg_FitLine(const float* xy, int count,
                                         Image2DAlg_LineFit* out);

// ---------------- 拟合扩展（封装 ImageProcessor 21 节 + 多项式） ----------------

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.fit_circle_ex","name":"单目标圆拟合Ex","group":"2D 图像","category":"处理","description":"高精度圆拟合（Kåsa 初值 + Gauss-Newton 几何精化）：圆心/半径/残差 rms 并入消息，并输出单点云（x=圆心x y=圆心y z=半径）；与 fit_circle（Kåsa 纯代数版）的分工：本节点几何精化后残差更小，适合高精度孔径/定位测量；共线/点数<3 报错"},
//   "method": "Image2DAlg_FitCircleEx",
//   "inputs": [
//     {"name":"点集","type":"cloud"}
//   ],
//   "params": [],
//   "outputs": [
//     {"name":"圆心点","type":"cloud"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 圆拟合（高精度版）：Kåsa 初值 + Gauss-Newton 几何精化（比 FitCircle 的
/// 纯代数解残差更小）。
/// [in]  xy    点列，xy[2i]/xy[2i+1] = 第 i 点 (x, y)（像素坐标）
/// [in]  count 点数（须 >= 3）
/// [out] out   由本函数**写满**四个字段：cx/cy = 圆心（像素）、r = 半径、
///             rms = 点到圆周垂直距离的 RMS（几何残差，非代数拟合残差）。
///             **不 malloc**，无需 Free*；-1/-3/-99 失败时 out **不被写**，
///             保持调用方初值，不得据此使用。
/// 返回：0 成功；-1 xy 或 out 为 NULL；-3 count < 3 或退化（点共线/近共线，拟合不可解）；
///       -99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_FitCircleEx(const float* xy, int count,
                                             Image2DAlg_CircleFit* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.fit_circle_robust","name":"单目标圆拟合(抗外点)","group":"2D 图像","category":"处理","description":"RANSAC 抗外点圆拟合：毛刺/粘连外点场景（纯最小二乘会被拉偏），threshold 为内点判定像素距离（点到圆周 ≤ threshold），内点数并入消息；输出单点云（x=圆心x y=圆心y z=半径）；与 fit_circle（无参最小二乘）的分工：本节点需设 threshold/迭代/种子，对含外点点集更稳"},
//   "method": "Image2DAlg_FitCircleRobust",
//   "inputs": [
//     {"name":"点集","type":"cloud"}
//   ],
//   "params": [
//     {"name":"threshold","label":"内点阈值(px)","type":"number","default":2,"min":0.01,"max":1000,"description":"内点判定：点到圆周距离 ≤ threshold（像素；≤0 → 参数非法）"},
//     {"name":"max_iters","label":"迭代上限","type":"int","default":1000,"min":1,"max":100000,"description":"RANSAC 迭代上限（<1 由核心层按 1000 处理）"},
//     {"name":"seed","label":"随机种子","type":"int","default":42,"min":0,"max":2147483647,"description":"随机种子（固定值结果可复现）"}
//   ],
//   "outputs": [
//     {"name":"圆心点","type":"cloud"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 圆拟合（RANSAC 抗外点）：毛刺/粘连外点场景（纯最小二乘会被外点拉偏）。
/// [in]  threshold    内点判定：点到圆周距离 <= threshold（像素；<= 0 → -3）
/// [in]  max_iters    RANSAC 迭代上限（< 1 按 1000）
/// [in]  seed         随机种子（固定可复现）
/// [out] out         圆参数（cx/cy/r/rms，单位像素）；调用方栈上结构体，本函数不 malloc
/// [out] out_inliers 内点索引数组（malloc，用 Image2DAlg_FreeInliers 释放；可为 NULL 不接收）
///       （out_inlier_count 必填，NULL → -1）
/// 返回：0 成功；-1 空指针；-3 count < 3 / threshold <= 0 / 无有效圆（内点 < 3）；
///       -4 内存不足；-99 OpenCV 异常。
/// 失败状态：-1/-3 时 out 与 *out_inliers / *out_inlier_count 均不被写；
///       -4（仅内点数组 malloc 失败）时 out 的圆参数已写入（数值有效），但
///       *out_inliers 为 NULL、*out_inlier_count 为 0——整体按失败处理。
/// 调用链示例：
///   Image2DAlg_CircleFit fit = {0};  int* inl = NULL;  int ninl = 0;
///   int rc = Image2DAlg_FitCircleRobust(xy, npts, 2.0, 200, 1234u,
///                                       &fit, &inl, &ninl);
///   if (rc == 0) { /* fit.cx/cy/r/rms；inl[0..ninl) 为内点索引 */ }
///   Image2DAlg_FreeInliers(inl);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_FitCircleRobust(const float* xy, int count, double threshold,
                                                 int max_iters, unsigned int seed,
                                                 Image2DAlg_CircleFit* out,
                                                 int** out_inliers, int* out_inlier_count);

/* 释放 Image2DAlg_FitCircleRobust 等输出的局内点索引数组（库 malloc）。
 * inliers 为 NULL 时为空操作；释放后该指针失效，禁止再次使用或重复释放。 */
IMAGE2DALG_EXPORT void Image2DAlg_FreeInliers(int* inliers);

/// 椭圆拟合（cv::fitEllipse 代数拟合）。
/// [in]  count >= 5（否则 -3）
/// [out] out   中心 / 全轴长（非半轴）/ 旋转角（OpenCV RotatedRect 约定）；
///             调用方栈上结构体，本函数不 malloc（本算子无配套 Free*）
typedef struct Image2DAlg_EllipseFit {
    double cx, cy;        // 中心（像素）
    double width, height; // 长短轴全长（像素）
    double angle;         // 旋转角（度，OpenCV 约定）
} Image2DAlg_EllipseFit;

/* 椭圆拟合：cv::fitEllipse 输出中心、轴长与角度。
 * [in]  xy    点集，float[count*2]，x/y 交错，单位像素
 * [in]  count 点数，>= 5；xy 坐标先取整后拟合
 * [out] out   椭圆参数（中心 cx/cy、轴长 width/height、角度 angle），单位像素
 *              （angle 为度）；调用方栈上结构体，本函数不 malloc。
 * 返回：0 成功；-1 xy 或 out 为 NULL；-3 count < 5 或拟合结果轴长 <= 0；
 *       -99 OpenCV 异常。失败时 out 字段不被写（保持调用方原值）。 */
IMAGE2DALG_EXPORT int Image2DAlg_FitEllipse(const float* xy, int count,
                                             Image2DAlg_EllipseFit* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.fit_ellipses","name":"多目标椭圆拟合","group":"2D 图像","category":"处理","description":"二值前景逐轮廓椭圆拟合（椭圆焊盘/异形孔）：输出椭圆标注，中心/轴长/角度并入节点消息"},
//   "method": "Image2DAlg_FitEllipsesFromBinary",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"min_area","label":"最小面积","type":"number","default":10,"min":0,"max":10000000,"description":"面积过滤下限（像素²）"},
//     {"name":"max_area","label":"最大面积(0不限)","type":"number","default":0,"min":0,"max":10000000,"description":"面积过滤上限（≤0 不限）"},
//     {"name":"min_axis","label":"最小全轴长","type":"number","default":0,"min":0,"max":10000,"description":"全轴长过滤下限（像素）"},
//     {"name":"max_axis","label":"最大全轴长(0不限)","type":"number","default":0,"min":0,"max":10000,"description":"全轴长过滤上限（≤0 不限）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 多目标椭圆拟合（椭圆焊盘 / 异形孔测量）：二值前景逐外轮廓做
/// cv::fitEllipse 代数拟合（少 5 点的轮廓静默跳过）。
/// [in]  in            二值语义：非零像素为前景
/// [in]  min/max_area  面积过滤（像素²，同 ConnectedComponents）
/// [in]  min_axis/max_axis  全轴长过滤（像素；对 width/height 的较大者判定；
///                         max_axis <= 0 表示不设上限）
/// [out] out_ellipses  malloc 数组（用 Image2DAlg_FreeEllipses 释放）
/// [out] out_count     数量；无结果时 *out_ellipses = NULL、*out_count = 0、返回 0
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_EllipseFit* el = NULL;  int nel = 0;
///   int rc = Image2DAlg_FitEllipsesFromBinary(&bin, 20, 0, 5.0, 0.0, &el, &nel);
///   if (rc == 0) { /* el[i].cx/cy 中心，width/height 长短轴全长，angle 旋转角 */ }
///   Image2DAlg_FreeEllipses(el);   // NULL 安全；无结果时 el 仍为 NULL
IMAGE2DALG_EXPORT int Image2DAlg_FitEllipsesFromBinary(const Image2DAlg_Image* in,
                                                       int min_area, int max_area,
                                                       double min_axis, double max_axis,
                                                       Image2DAlg_EllipseFit** out_ellipses,
                                                       int* out_count);

/// 释放椭圆拟合结果数组（直接 free 指针本身；NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeEllipses(Image2DAlg_EllipseFit* ellipses);

/// 最小外接矩形拟合（旋转矩形）。
/// [in]  count >= 3（否则 -3）；零面积退化（有效点重合）→ -3
typedef struct Image2DAlg_RectFit {
    double cx, cy;        // 中心（像素）
    double width, height; // 边长（像素）
    double angle;         // 旋转角（度，OpenCV RotatedRect 约定）
} Image2DAlg_RectFit;

/* 最小外接矩形拟合：输出中心、宽高与旋转角。
 * [in]  xy    点集，float[count*2]，x/y 交错，单位像素
 * [in]  count 点数，>= 3；xy 坐标先取整后拟合
 * [out] out   矩形参数（中心 cx/cy、宽 width、高 height、角度 angle）
 * 返回：0 成功；-1 xy 或 out 为 NULL；-3 count < 3 或结果轴长 <= 0（点共线）；
 *       -99 OpenCV 异常。 */
IMAGE2DALG_EXPORT int Image2DAlg_FitRect(const float* xy, int count, Image2DAlg_RectFit* out);

/// 多项式拟合 y = Σ coef[i]·x^i（最小二乘，SVD 求解）。
/// [in]  degree  1~5（越界 → -3）；count >= degree + 1（否则 -3）
/// [out] out     coef 升幂（coef[0] + coef[1]x + ... ），未用项为 0；rms 残差
/// 用途：边缘直线度 / 翘曲趋势线。
typedef struct Image2DAlg_PolyFit {
    double coef[6];   // 升幂系数 coef[i]·x^i
    int degree;       // 实际拟合阶数
    double rms;       // 残差均方根（y 方向，与坐标同单位）
} Image2DAlg_PolyFit;

/* 多项式曲线拟合：最小二乘解 y = coef[0] + coef[1]x + ... + coef[degree]·x^degree。
 * [in]  xy    点集，float[count*2]，x/y 交错，单位像素
 * [in]  count 点数，>= degree + 1
 * [in]  degree 多项式次数，取值 1~5；超出返回 -3
 * [out] out   系数数组 coef[6]（仅前 degree+1 项有效）、degree、拟合 RMS 残差 rms
 * 返回：0 成功；-1 xy 或 out 为 NULL；-3 degree 不在 1~5、count < degree+1
 *       或 SVD 求解失败；-99 OpenCV 异常。 */
IMAGE2DALG_EXPORT int Image2DAlg_FitPoly(const float* xy, int count, int degree,
                                          Image2DAlg_PolyFit* out);

// ---------------- 霍夫检测（封装 ImageProcessor 23 节） ----------------

/// 概率霍夫直线检测（线段端点输出）。
/// [in]  in               二值/边缘图（先 Canny）
/// [in]  rho              距离分辨率（像素，典型 1；rho <= 0 或 theta_deg <= 0 → -3）
/// [in]  theta_deg        角度分辨率（度，典型 1 → 内部转弧度）
/// [in]  threshold        投票阈值（越大越严）
/// [in]  min_line_length  最短线长（<= 0 不限）
/// [in]  max_line_gap     线最大断距（<= 0 不限）
/// [out] out_lines        malloc 数组（用 Image2DAlg_FreeLines 释放）
/// [out] out_count        数量；无检出时 *out_lines = NULL、*out_count = 0、返回 0
/// 返回：0 成功；-1 空指针/空图；-3 rho <= 0、theta_deg <= 0 或通道数非 1/3/4；
///       -4 内存不足；-99 OpenCV 异常。
typedef struct Image2DAlg_Line4 {
    int x1, y1, x2, y2;   // 线段端点
} Image2DAlg_Line4;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.hough_lines","name":"霍夫直线","group":"2D 图像","category":"处理","description":"概率霍夫直线检测：输入边缘图，输出检出线段标注，端点并入节点消息"},
//   "method": "Image2DAlg_HoughLinesP",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"rho","label":"距离分辨率","type":"number","default":1,"min":0.1,"max":10,"description":"距离分辨率（像素）"},
//     {"name":"theta_deg","label":"角度分辨率(度)","type":"number","default":1,"min":0.1,"max":10,"description":"角度分辨率（度）"},
//     {"name":"threshold","label":"投票阈值","type":"int","default":50,"min":1,"max":10000,"description":"投票阈值"},
//     {"name":"min_line_length","label":"最短线长(0不限)","type":"int","default":20,"min":0,"max":10000,"description":"最短线长（0 不限）"},
//     {"name":"max_line_gap","label":"最大断距(0不限)","type":"int","default":5,"min":0,"max":10000,"description":"线最大断距（0 不限）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 概率霍夫直线检测（完整注释见上方 Image2DAlg_Line4 定义段：out_lines 用
/// Image2DAlg_FreeLines 释放，无检出时 *out_lines = NULL / *out_count = 0 / 返回 0）。
/// 调用链示例：
///   Image2DAlg_Line4* ls = NULL;  int nl = 0;
///   int rc = Image2DAlg_HoughLinesP(&edges, 1.0, 1.0, 50, 20, 5, &ls, &nl);
///   if (rc == 0) {
///       for (int i = 0; i < nl; ++i) { /* 线段 (ls[i].x1,y1)-(ls[i].x2,y2) */ }
///   }
///   Image2DAlg_FreeLines(ls);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_HoughLinesP(const Image2DAlg_Image* in,
                                             double rho, double theta_deg, int threshold,
                                             int min_line_length, int max_line_gap,
                                             Image2DAlg_Line4** out_lines, int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.hough_lines_proi","name":"霍夫直线ROI","group":"2D 图像","category":"处理","description":"概率霍夫直线检测 ROI 版：仅在 ROI 内检测（线段端点平移回全图坐标系），roi_w/roi_h ≤0 = 全图；限区检测省时并屏蔽区外干扰；与 hough_lines（全图版）的分工：输入/参数语义相同，本节点多 roi_x/y/w/h 四个 ROI 参数；消息含端点与角度（票数 C API 不回传）"},
//   "method": "Image2DAlg_HoughLinesPROI",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"roi_x","label":"ROI X","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 X"},
//     {"name":"roi_y","label":"ROI Y","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 Y"},
//     {"name":"roi_w","label":"ROI 宽(0全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 宽（<=0 = 全图，同 connected_components_roi）"},
//     {"name":"roi_h","label":"ROI 高(0全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 高（<=0 = 全图）"},
//     {"name":"rho","label":"距离分辨率","type":"number","default":1,"min":0.1,"max":10,"description":"距离分辨率（像素）"},
//     {"name":"theta_deg","label":"角度分辨率(度)","type":"number","default":1,"min":0.1,"max":10,"description":"角度分辨率（度）"},
//     {"name":"threshold","label":"投票阈值","type":"int","default":50,"min":1,"max":10000,"description":"投票阈值"},
//     {"name":"min_line_length","label":"最短线长(0不限)","type":"int","default":20,"min":0,"max":10000,"description":"最短线长（0 不限）"},
//     {"name":"max_line_gap","label":"最大断距(0不限)","type":"int","default":5,"min":0,"max":10000,"description":"线最大断距（0 不限）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 概率霍夫直线（ROI 版）：仅在 ROI 内检测，线段端点平移回全图坐标系。
/// [in]  roi_x/y/w/h  同 ConnectedComponentsROI（w/h <= 0 = 全图；无交集 → -3）
/// [in]  rho/theta_deg/threshold/min_line_length/max_line_gap  同 HoughLinesP
/// [out] out_lines     malloc 数组（调用方用 Image2DAlg_FreeLines 释放）
/// [out] out_count     数量；无检出时 *out_lines = NULL、*out_count = 0、仍返回 0
/// 返回：0 成功；-1 空指针/空图；-3 rho/theta_deg <= 0、通道数非 1/3/4 或 ROI 与图像无交集；
///       -4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_Line4* ls = NULL;  int nl = 0;
///   int rc = Image2DAlg_HoughLinesPROI(&edges, 100, 80, 400, 300,
///                                      1.0, 1.0, 50, 20, 5, &ls, &nl);
///   if (rc == 0) { /* 端点已平移回全图坐标系 */ }
///   Image2DAlg_FreeLines(ls);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_HoughLinesPROI(const Image2DAlg_Image* in,
                                                int roi_x, int roi_y, int roi_w, int roi_h,
                                                double rho, double theta_deg, int threshold,
                                                int min_line_length, int max_line_gap,
                                                Image2DAlg_Line4** out_lines, int* out_count);

/// 霍夫圆检测（HOUGH_GRADIENT）。
/// [in]  in          灰度语义图（彩色先转灰度；本接口不做预模糊——
///                   锐利二值图无梯度过渡、检出圆数为 0，调用方先接 Blur 节点）
/// [in]  dp          分辨率倒数（1 = 与源图同分辨率；dp <= 0 或 min_dist <= 0 → -3）
/// [in]  min_dist    圆心最小间距（防重复检出）
/// [in]  param1      内部 Canny 高阈值
/// [in]  param2      圆心投票阈值（越小圆越多）
/// [in]  min_r/max_r 半径范围（max_r <= 0 = 不限）
/// [out] out_circles malloc 数组（用 Image2DAlg_FreeCirclesHough 释放；元素为
///                   POD，无内层指针，只需释放数组本身）
/// [out] out_count   数量；无检出时 *out_circles = NULL、*out_count = 0、仍返回 0
/// 返回：0 成功；-1 空指针/空图；-3 dp <= 0、min_dist <= 0 或通道数非 1/3/4；
///       -4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_HoughCircle* cs = NULL;  int ncs = 0;
///   int rc = Image2DAlg_HoughCircles(&gray, 1.0, 10.0, 50.0, 20.0, 5.0, 0.0,
///                                    &cs, &ncs);
///   if (rc == 0) {
///       for (int i = 0; i < ncs; ++i) { /* 圆心 (cs[i].cx,cs[i].cy)，半径 cs[i].r */ }
///   }
///   Image2DAlg_FreeCirclesHough(cs);   // NULL 安全；POD 数组，无内层指针
typedef struct Image2DAlg_HoughCircle {
    double cx, cy, r;
} Image2DAlg_HoughCircle;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.hough_circles","name":"霍夫圆","group":"2D 图像","category":"处理","description":"霍夫圆检测（内部不做预模糊，锐利二值图请先接 Blur 节点）：输出检出圆标注，圆心/半径并入节点消息"},
//   "method": "Image2DAlg_HoughCircles",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"dp","label":"分辨率倒数","type":"number","default":1,"min":0.1,"max":4,"description":"分辨率倒数"},
//     {"name":"min_dist","label":"圆心最小间距","type":"number","default":10,"min":1,"max":10000,"description":"圆心最小间距（像素）"},
//     {"name":"param1","label":"Canny高阈值","type":"number","default":50,"min":1,"max":1000,"description":"内部 Canny 高阈值"},
//     {"name":"param2","label":"投票阈值","type":"number","default":20,"min":1,"max":1000,"description":"圆心投票阈值（越小检出圆越多）"},
//     {"name":"min_r","label":"最小半径","type":"number","default":5,"min":0,"max":10000,"description":"最小半径（像素）"},
//     {"name":"max_r","label":"最大半径(0不限)","type":"number","default":0,"min":0,"max":10000,"description":"最大半径（≤0 不限）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 霍夫圆检测（完整注释见上方 Image2DAlg_HoughCircle 定义段：out_circles 用
/// Image2DAlg_FreeCirclesHough 释放，无检出时 *out_circles = NULL / *out_count = 0 / 返回 0）。
IMAGE2DALG_EXPORT int Image2DAlg_HoughCircles(const Image2DAlg_Image* in,
                                              double dp, double min_dist,
                                              double param1, double param2,
                                              double min_r, double max_r,
                                              Image2DAlg_HoughCircle** out_circles,
                                              int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.hough_circles_roi","name":"霍夫圆ROI","group":"2D 图像","category":"处理","description":"霍夫圆检测 ROI 版（内部不做预模糊，同 hough_circles）：仅在 ROI 内检测（圆心平移回全图坐标系），roi_w/roi_h ≤0 = 全图；限区检测省时并屏蔽区外干扰；与 hough_circles（全图版）的分工：输入/参数语义相同，本节点多 roi_x/y/w/h 四个 ROI 参数"},
//   "method": "Image2DAlg_HoughCirclesROI",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"roi_x","label":"ROI X","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 X"},
//     {"name":"roi_y","label":"ROI Y","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 Y"},
//     {"name":"roi_w","label":"ROI 宽(0全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 宽（<=0 = 全图，同 connected_components_roi）"},
//     {"name":"roi_h","label":"ROI 高(0全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 高（<=0 = 全图）"},
//     {"name":"dp","label":"分辨率倒数","type":"number","default":1,"min":0.1,"max":4,"description":"分辨率倒数"},
//     {"name":"min_dist","label":"圆心最小间距","type":"number","default":10,"min":1,"max":10000,"description":"圆心最小间距（像素）"},
//     {"name":"param1","label":"Canny高阈值","type":"number","default":50,"min":1,"max":1000,"description":"内部 Canny 高阈值"},
//     {"name":"param2","label":"投票阈值","type":"number","default":20,"min":1,"max":1000,"description":"圆心投票阈值（越小检出圆越多）"},
//     {"name":"min_r","label":"最小半径","type":"number","default":5,"min":0,"max":10000,"description":"最小半径（像素）"},
//     {"name":"max_r","label":"最大半径(0不限)","type":"number","default":0,"min":0,"max":10000,"description":"最大半径（≤0 不限）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 霍夫圆（ROI 版）：仅在 ROI 内检测，圆心平移回全图坐标系。
/// [in]  roi_x/y/w/h  同 ConnectedComponentsROI（w/h <= 0 = 全图；无交集 → -3）
/// [in]  dp/min_dist/param1/param2/min_r/max_r  同 HoughCircles（本接口同样不做预模糊）
/// [out] out_circles   malloc 数组（调用方用 Image2DAlg_FreeCirclesHough 释放；
///                     元素为 POD，只需释放数组本身），圆心已加 ROI 原点
/// [out] out_count     数量；无检出时 *out_circles = NULL、*out_count = 0、仍返回 0
/// 返回：0 成功；-1 空指针/空图；-3 dp/min_dist <= 0、通道数非 1/3/4 或 ROI 与图像无交集；
///       -4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_HoughCircle* cs = NULL;  int ncs = 0;
///   int rc = Image2DAlg_HoughCirclesROI(&gray, 100, 80, 400, 300,
///                                       1.0, 10.0, 50.0, 20.0, 5.0, 0.0,
///                                       &cs, &ncs);
///   if (rc == 0) { /* 圆心已平移回全图坐标系 */ }
///   Image2DAlg_FreeCirclesHough(cs);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_HoughCirclesROI(const Image2DAlg_Image* in,
                                                 int roi_x, int roi_y, int roi_w, int roi_h,
                                                 double dp, double min_dist,
                                                 double param1, double param2,
                                                 double min_r, double max_r,
                                                 Image2DAlg_HoughCircle** out_circles,
                                                 int* out_count);

/// 释放霍夫线段数组（直接 free 指针本身；NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeLines(Image2DAlg_Line4* lines);

/// 释放霍夫圆数组（直接 free 指针本身；NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeCirclesHough(Image2DAlg_HoughCircle* circles);

// ---------------- 区域统计（封装 ImageProcessor 17/22 节，批次一致性监控） ----------------

/// 区域灰度统计（均值/标准差/最值；ROI 内建，w/h <= 0 = 全图）。
/// [in]  in            灰度语义：彩色先转灰度
/// [in]  roi_x/y/w/h   目标区域（越界钳制；与图像无交集 → -3）
/// [out] out           mean/stddev（OpenCV 定义）/ min / max（灰度 0~255）
typedef struct Image2DAlg_GrayStats {
    double mean;
    double stddev;
    int min;
    int max;
} Image2DAlg_GrayStats;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.region_stats","name":"区域灰度统计","group":"2D 图像","category":"处理","description":"ROI 内灰度均值/标准差/最值统计（批次一致性监控）：结果并入节点消息，无图像输出"},
//   "method": "Image2DAlg_RegionStats",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"roi_x","label":"ROI X","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 X"},
//     {"name":"roi_y","label":"ROI Y","type":"int","default":0,"min":0,"max":100000,"description":"ROI 左上角 Y"},
//     {"name":"roi_w","label":"ROI 宽(0=全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 宽（≤0 = 全图）"},
//     {"name":"roi_h","label":"ROI 高(0=全图)","type":"int","default":0,"min":0,"max":100000,"description":"ROI 高（≤0 = 全图）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 返回：0 成功；-1 空指针/空图（含 out 为 NULL）；-3 通道数非 1/3/4 或 ROI
///       与图像无交集（钳制后为空）；-99 OpenCV 异常。
///       out 的四个字段由本函数**写满**（不 malloc）；失败时 out **不被写**，
///       保持调用方初值，不得据此使用。
IMAGE2DALG_EXPORT int Image2DAlg_RegionStats(const Image2DAlg_Image* in,
                                             int roi_x, int roi_y, int roi_w, int roi_h,
                                             Image2DAlg_GrayStats* out);

/// 灰度直方图（256 bins，无掩膜）。
/// [out] out_hist  调用方分配的 int[256]，各灰度级像素计数
/// 彩色输入先转灰度。
/// C API only（节点无法持有容器缓冲，节点化需 ABI v2）。
/// 返回：0 成功；-1 空指针/空图（含 out_hist 为 NULL）；-3 通道数非 1/3/4；
///       -99 OpenCV 异常。out_hist 是调用方预分配的 int[256]，成功时 256 项全部
///       写满（不 malloc，无需 Free*）；失败时 **256 项均不被写**。
IMAGE2DALG_EXPORT int Image2DAlg_Histogram(const Image2DAlg_Image* in, int out_hist[256]);

/// 直方图相似度（cv::compareHist）。
/// [in]  hist1/hist2  各自由 Histogram 输出的 256 bins 计数
/// [in]  method       0 相关 CORREL（1=同）/ 1 卡方 CHISQR（0=同）/
///                    2 相交 INTERSECT（越大越像）/ 3 巴氏 BHATTACHARYYA（0=同）
///                    越界 → -3
/// C API only（节点无法持有容器缓冲，节点化需 ABI v2）。
/// [out] out_score  相似度标量；方向随 method 变——method 0（相关）/2（相交）越大越像，
///                   method 1（卡方）/3（巴氏）越接近 0 越像
/// 返回：0 成功；-1 空指针（hist1/hist2/out_score 任一为 NULL）；-3 method 不在 0~3；
///       -99 OpenCV 异常。out_score 只在成功时写入（失败保持调用方初值）。
IMAGE2DALG_EXPORT int Image2DAlg_CompareHist(const int* hist1, const int* hist2, int method,
                                             double* out_score);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.match_shapes","name":"形状相似度","group":"2D 图像","category":"处理","description":"Hu 矩形状匹配：两组轮廓点集的相似度（Hu 距离越小越相似，0=完全一致），结果并入节点消息，无端口输出"},
//   "method": "Image2DAlg_MatchShapes",
//   "inputs": [
//     {"name":"轮廓 A","type":"cloud"},
//     {"name":"轮廓 B","type":"cloud"}
//   ],
//   "params": [
//     {"name":"method","label":"匹配方法","type":"int","default":1,"min":1,"max":3,"description":"1/2/3 = cv::CONTOURS_MATCH_I1~I3（常用 1）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 形状相似度（Hu 矩距离，越小越相似，0 = 完全一致）。
/// [in]  xy1/count1, xy2/count2  两组轮廓点（各 >= 3，内部按像素取整）
/// [in]  method   1/2/3 对应 cv::CONTOURS_MATCH_I1~I3（常用 1；越界 → -3）
/// [out] out_score
/// 返回：0 成功；-1 空指针（xy1/xy2/out_score 任一为 NULL）；-3 count1 或 count2 < 3、
///       method 不在 1~3；-99 OpenCV 异常。out_score 只在成功时写入
///       （Hu 距离，越小越相似，0 = 完全一致）。
IMAGE2DALG_EXPORT int Image2DAlg_MatchShapes(const float* xy1, int count1,
                                             const float* xy2, int count2,
                                             int method, double* out_score);

/// 凸性缺陷（凸包与轮廓间的凹陷）：引脚变形 / 缺料检测——深度超阈值即缺陷。
/// [in]  xy/count      轮廓点集（count >= 3，否则 -3）
/// [out] out_defects   malloc 数组（用 Image2DAlg_FreeDefects 释放）
/// [out] out_count     数量；无凹陷（凸形）时 *out_defects = NULL、*out_count = 0、仍返回 0
/// 点序自适应：内部按有向面积归一化遍历方向（顺时针轮廓先反转再计算），
/// 返回的 *index 已统一映射回【输入点序】（start/end/farthest 皆然，可安全用于回切输入点集）。
/// 输入须为简单多边形遍历序（findContours 输出天然满足）；自交/乱序点集会触发
/// OpenCV 断言、以 -99 返回（见错误码）。共线等退化输入（凸包 <3 点）按无凹陷
/// 返回 0/NULL/0。整数轮廓上深度 <~0.5px 的微缺陷属取整噪声，可按 depth 过滤。
/// 返回：0 成功（含无凹陷）；-1 空指针；-3 count < 3；-4 内存不足；
///       -99 OpenCV 异常（自交/乱序点集的断言亦归一为 -99）。
/// 调用链示例：
///   // xy 须为单条轮廓的简单多边形遍历序（ContourPoints 的 off[k]..off[k+1] 段）
///   Image2DAlg_Defect* df = NULL;  int ndf = 0;
///   int rc = Image2DAlg_ConvexityDefects(xy + 2 * beg, cnt, &df, &ndf);
///   if (rc == 0) {
///       for (int i = 0; i < ndf; ++i) {
///           // df[i].depth 凹陷深度；fx/fy 最深点；start/end/farthest_index 顶点索引
///       }
///   }
///   Image2DAlg_FreeDefects(df);   // NULL 安全；无凹陷时 df 仍为 NULL、ndf 为 0
typedef struct Image2DAlg_Defect {
    int start_index;       // 凹陷段起始顶点（输入点序）
    int end_index;         // 凹陷段结束顶点
    int farthest_index;    // 最深点顶点
    double depth;          // 凹陷深度（像素，已由 OpenCV 定点数 /256 还原）
    double fx, fy;         // 最深点坐标
} Image2DAlg_Defect;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.convexity_defects","name":"凸性缺陷","group":"2D 图像","category":"处理","description":"凸包与轮廓间凹陷检测（引脚变形/缺料）：输入轮廓点集（如 contour_cloud 输出），输出各缺陷最深点 z=0 点云，深度/顶点索引并入节点消息"},
//   "method": "Image2DAlg_ConvexityDefects",
//   "inputs": [
//     {"name":"轮廓点集","type":"cloud"}
//   ],
//   "params": [],
//   "outputs": [
//     {"name":"缺陷点","type":"cloud"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 凸性缺陷（完整注释见上方 Image2DAlg_Defect 定义段：out_defects 用
/// Image2DAlg_FreeDefects 释放，无凹陷时 *out_defects = NULL / *out_count = 0 / 返回 0）。
IMAGE2DALG_EXPORT int Image2DAlg_ConvexityDefects(const float* xy, int count,
                                                  Image2DAlg_Defect** out_defects,
                                                  int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.fit_circles","name":"多目标圆拟合","group":"2D 图像","category":"处理","description":"二值前景逐轮廓最小二乘圆拟合（孔位/焊球阵列）：输出叠加拟合圆(绿)，结果(圆心/半径/rms)并入节点消息"},
//   "method": "Image2DAlg_FitCirclesFromBinary",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"min_area","label":"最小面积","type":"number","default":10,"min":0,"max":10000000,"description":"面积过滤下限（像素²）"},
//     {"name":"max_area","label":"最大面积(0不限)","type":"number","default":0,"min":0,"max":10000000,"description":"面积过滤上限（≤0 不限）"},
//     {"name":"min_r","label":"最小半径","type":"number","default":0,"min":0,"max":10000,"description":"半径过滤下限（像素）"},
//     {"name":"max_r","label":"最大半径(0不限)","type":"number","default":0,"min":0,"max":10000,"description":"半径过滤上限（≤0 不限）"},
//     {"name":"subpixel","label":"亚像素细化","type":"int","default":1,"min":0,"max":1,"description":"1=灰度梯度亚像素细化（约 0.3 像素精度）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 多目标圆拟合（AOI 孔位 / 焊球阵列测量）：二值前景逐外轮廓做 Kåsa 拟合。
/// [in]  in           二值语义：非零像素为前景；subpixel != 0 时另用其灰度梯度细化边缘
/// [in]  min/max_area 面积过滤（像素，闭区间；同 ConnectedComponents）
/// [in]  min_r/max_r  半径过滤（像素；max_r <= 0 表示不设上限）
/// [in]  subpixel     != 0 启用灰度梯度亚像素边缘细化：内部 3x3 高斯预平滑 →
///                    Sobel 梯度 → 沿梯度方向 3 点抛物线插值取 |梯度| 峰值 →
///                    亚像素边缘点重新拟合（抗锯齿边缘典型精度 ~0.3 像素）
/// [out] out_circles  malloc 数组（用 Image2DAlg_FreeCircles 释放）
/// [out] out_count    数量；无结果时 *out_circles = NULL、*out_count = 0、仍返回 0
/// 退化轮廓（共线/重合、点数 < 3）静默跳过，不判错误。
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_CircleFit* cs = NULL;  int ncs = 0;
///   int rc = Image2DAlg_FitCirclesFromBinary(&bin, 20, 0, 5.0, 0.0, 1, &cs, &ncs);
///   if (rc == 0) { /* cs[i].cx/cy/r 最小二乘圆，rms 为残差 RMS */ }
///   Image2DAlg_FreeCircles(cs);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_FitCirclesFromBinary(const Image2DAlg_Image* in,
                                                      int min_area, int max_area,
                                                      double min_r, double max_r,
                                                      int subpixel,
                                                      Image2DAlg_CircleFit** out_circles,
                                                      int* out_count);

/// 释放圆拟合结果数组（直接 free 指针本身；NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeCircles(Image2DAlg_CircleFit* circles);

/// 释放测量结果数组（直接 free 指针本身；NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeBlobs(Image2DAlg_Blob* blobs);

/// 释放轮廓信息数组（Image2DAlg_AnalyzeContours / AnalyzeContoursROI 输出；
/// 直接 free 指针本身；NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeContours(Image2DAlg_ContourInfo* contours);

/// 释放凸缺陷数组（Image2DAlg_ConvexityDefects 输出；free 指针本身；NULL 安全）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeDefects(Image2DAlg_Defect* defects);

// ---------------- 几何变换（标定对齐 / 坐标校正用） ----------------

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.warp_affine","name":"仿射变换","group":"2D 图像","category":"处理","description":"仿射变换 dst(x,y)=src(M·[x,y,1]ᵀ)：矩阵可取 estimate_transform/feature_align 消息里的 m=[...]（6 值抄入 text 参数），输出画布默认同输入"},
//   "method": "Image2DAlg_WarpAffine",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"m","label":"仿射矩阵(6值)","type":"text","default":"1,0,0,0,1,0","description":"2x3 行主序 6 值逗号分隔（m00,m01,m02,m10,m11,m12）；错误码 3=非 6 个数值"},
//     {"name":"out_width","label":"输出宽(0同输入)","type":"int","default":0,"min":0,"max":10000,"description":"输出画布宽（<=0 = 同输入宽）"},
//     {"name":"out_height","label":"输出高(0同输入)","type":"int","default":0,"min":0,"max":10000,"description":"输出画布高（<=0 = 同输入高）"},
//     {"name":"interpolation","label":"插值方式","type":"int","default":1,"min":0,"max":4,"description":"0 近邻 / 1 线性 / 2 立方 / 3 面积 / 4 Lanczos4"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 仿射变换：M 为 src→dst 的前向映射（cv::warpAffine 默认语义，非 WARP_INVERSE_MAP）——
///                      dst(x,y) 采样自 src(M⁻¹·[x,y,1]ᵀ)，越界填 0。可直接使用
/// [in]  m              2x3 矩阵行主序 [m00,m01,m02,m10,m11,m12]（6 元素，可为
///                      cv::getRotationMatrix2D / getAffineTransform 的输出）
/// [in]  out_w/out_h   输出画布尺寸（<= 0 → -3）
/// [in]  interpolation  同 Resize
/// 越出源图的部分填 0（黑）。输出通道与输入一致。
/// 返回：0 成功；-1 空指针/空图；-3 out_w/out_h <= 0 或通道数非 1/3/4；
///       -4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_WarpAffine(const Image2DAlg_Image* in,
                                            const double* m,   /* 6 元素 */
                                            int out_width, int out_height,
                                            int interpolation,
                                            Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.warp_perspective","name":"透视变换","group":"2D 图像","category":"处理","description":"透视变换 dst(x,y)=齐次投影 src(M·[x,y,1]ᵀ)：矩阵可取 estimate_transform(motion=1) 消息里的 h=[...]（9 值抄入 text 参数），输出画布默认同输入"},
//   "method": "Image2DAlg_WarpPerspective",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"m","label":"透视矩阵(9值)","type":"text","default":"1,0,0,0,1,0,0,0,1","description":"3x3 行主序 9 值逗号分隔（h[8] 归一为 1）；错误码 3=非 9 个数值"},
//     {"name":"out_width","label":"输出宽(0同输入)","type":"int","default":0,"min":0,"max":10000,"description":"输出画布宽（<=0 = 同输入宽）"},
//     {"name":"out_height","label":"输出高(0同输入)","type":"int","default":0,"min":0,"max":10000,"description":"输出画布高（<=0 = 同输入高）"},
//     {"name":"interpolation","label":"插值方式","type":"int","default":1,"min":0,"max":4,"description":"0 近邻 / 1 线性 / 2 立方 / 3 面积 / 4 Lanczos4"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 透视变换：M 为 src→dst 前向映射（cv::warpPerspective 默认语义，非
///                      WARP_INVERSE_MAP）——dst(x,y) 采样自
///                      src(M⁻¹·[x,y,1]ᵀ 齐次归一化)，越界填 0。
/// [in]  m              3x3 矩阵行主序（9 元素，可为 cv::getPerspectiveTransform 输出）
/// [in]  out_w/out_h   输出画布尺寸（<= 0 → -3）
/// [in]  interpolation  同 Resize
/// 越出源图的部分填 0（黑）。输出通道与输入一致。
/// 返回：0 成功；-1 空指针/空图；-3 out_w/out_h <= 0 或通道数非 1/3/4；
///       -4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_WarpPerspective(const Image2DAlg_Image* in,
                                                 const double* m,   /* 9 元素 */
                                                 int out_width, int out_height,
                                                 int interpolation,
                                                 Image2DAlg_Image* out);

// ---------------- 特征点查找（Mark 点自动定位 / 大形变对位前置） ----------------

/// 二维浮点点集容器（角点/特征点/多边形顶点）。
typedef struct Image2DAlg_Point2f {
    float x, y;
} Image2DAlg_Point2f;

/// 释放点集数组（直接 free 指针本身；NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreePoint2f(Image2DAlg_Point2f* pts);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.harris_corners","name":"Harris 角点","group":"2D 图像","category":"处理","description":"Harris 角点检测（Mark 点自动定位）：输出角点十字标注，坐标并入节点消息"},
//   "method": "Image2DAlg_HarrisCorners",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"block_size","label":"邻域窗口","type":"int","default":5,"min":3,"max":51,"description":"角点检测邻域窗口（奇数自动补）"},
//     {"name":"ksize","label":"Sobel核","type":"int","default":3,"min":3,"max":7,"description":"Sobel 梯度核边长（3~7）"},
//     {"name":"k","label":"Harris常数","type":"number","default":0.04,"min":0.01,"max":0.1,"description":"Harris 响应常数（经验 0.04~0.06）"},
//     {"name":"thresh_ratio","label":"响应阈值比例","type":"number","default":0.05,"min":0,"max":1,"description":"响应阈值比例（相对最大响应，越小角点越多）"},
//     {"name":"subpix","label":"亚像素细化","type":"int","default":1,"min":0,"max":1,"description":"1=角点亚像素细化"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// Harris 角点检测（响应阈值取相对最大响应的比例，3x3 邻域 NMS 去重）。
/// [in]  block_size   邻域窗口边长（奇数，>= 3，典型 5）
/// [in]  ksize        Sobel 求导核边长（奇数，>= 3，典型 3）
/// [in]  k            Harris 常数（典型 0.04~0.06）
/// [in]  thresh_ratio 响应阈值比例 [0,1]：仅保留响应 >= ratio*最大响应 的角点
///                    （0 = 保留全部局部极大值；典型 0.01~0.1）
/// [in]  subpix       != 0 做角点亚像素细化（±0.5px，需图内有梯度结构）
/// [out] out_points   malloc 数组（用 Image2DAlg_FreePoint2f 释放）；
///                    无检出时 *out_points = NULL、*out_count = 0、仍返回 0
///                    （纯平坦图无梯度结构无检出属正常）。彩色输入先转灰度。
/// 返回：0 成功；-1 空指针/空图；-3 block_size/ksize < 3、thresh_ratio 不在 [0,1]
///       或通道数非 1/3/4；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_Point2f* pts = NULL;  int np = 0;
///   int rc = Image2DAlg_HarrisCorners(&gray, 5, 3, 0.04, 0.05, 1, &pts, &np);
///   if (rc == 0 && np > 0) {
///       // 关键点可直接作 ComputeDescriptors 输入：pts/np 与 MatchFeatures 同口径
///   }
///   Image2DAlg_FreePoint2f(pts);   // NULL 安全；无检出时 pts 仍为 NULL
IMAGE2DALG_EXPORT int Image2DAlg_HarrisCorners(const Image2DAlg_Image* in,
                                               int block_size, int ksize, double k,
                                               double thresh_ratio, int subpix,
                                               Image2DAlg_Point2f** out_points, int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.good_features","name":"Shi-Tomasi 角点","group":"2D 图像","category":"处理","description":"Shi-Tomasi（goodFeaturesToTrack）角点检测：输出角点十字标注，坐标并入节点消息（与 Harris 角点同构，作为 corner_sub_pix 的初始点）"},
//   "method": "Image2DAlg_GoodFeatures",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"max_corners","label":"最大角点数","type":"int","default":100,"min":1,"max":10000,"description":"最多输出的角点数（按质量降序保留）"},
//     {"name":"quality_level","label":"质量系数","type":"number","default":0.01,"min":0.001,"max":1,"description":"相对最强角点响应的比例（典型 0.01~0.1，越小角点越多）"},
//     {"name":"min_distance","label":"最小间距(像素)","type":"number","default":10,"min":1,"max":10000,"description":"角点最小间距（像素，内置 NMS 去重）"},
//     {"name":"subpix","label":"亚像素细化","type":"int","default":1,"min":0,"max":1,"description":"1=角点亚像素细化"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// Shi-Tomasi 角点（goodFeaturesToTrack）：按质量降序、内置最小间距 NMS。
/// [in]  max_corners    最大角点数（>= 1，否则 -3）
/// [in]  quality_level  质量系数 (0,1]：相对最强角点响应的比例（典型 0.01~0.1）
/// [in]  min_distance   角点最小间距（像素，>= 1）
/// [in]  subpix         同 HarrisCorners
/// [out] out_points     malloc 数组（用 Image2DAlg_FreePoint2f 释放）；
///                      无检出时 *out_points = NULL、*out_count = 0、仍返回 0
///                      （平坦图属正常）；*out_count 为本次检出点数
/// 返回：0 成功；-1 空指针/空图；-3 max_corners < 1、quality_level 不在 (0,1]、
///       min_distance < 1 或通道数非 1/3/4；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_Point2f* pts = NULL;  int np = 0;
///   int rc = Image2DAlg_GoodFeatures(&gray, 100, 0.01, 10.0, 1, &pts, &np);
///   if (rc == 0 && np > 0) { /* pts[0..np) 按质量降序排列 */ }
///   Image2DAlg_FreePoint2f(pts);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_GoodFeatures(const Image2DAlg_Image* in, int max_corners,
                                              double quality_level, double min_distance,
                                              int subpix,
                                              Image2DAlg_Point2f** out_points, int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.corner_sub_pix","name":"角点亚像素细化","group":"2D 图像","category":"处理","description":"对初始角点做梯度法亚像素细化（约 ±0.5px）：输出细化点集点云(z=0)与十字标注图，坐标并入节点消息；初始点可来自 good_features/harris_corners 消息坐标或 contour_cloud 轮廓点云"},
//   "method": "Image2DAlg_CornerSubPix",
//   "inputs": [
//     {"name":"图像","type":"image"},
//     {"name":"初始点集","type":"cloud"}
//   ],
//   "params": [
//     {"name":"win_size","label":"搜索窗口","type":"int","default":11,"min":3,"max":51,"description":"亚像素搜索窗口边长（典型 5~11）"}
//   ],
//   "outputs": [
//     {"name":"标注图","type":"image"},
//     {"name":"细化点集","type":"cloud"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 角点亚像素细化（梯度法，需初始角点附近有梯度结构）。
/// [in]  pts/count   初始角点（如 HarrisCorners/GoodFeatures 的输出）
/// [in]  win_size    搜索窗口边长（仅校验 >= 3，否则 -3；当前实现固定 5x5
///                   求解窗——该参数暂不影响细化行为，调大不等于更稳）
/// [out] out_points  malloc 数组（用 Image2DAlg_FreePoint2f 释放）；异常结果兜底为负坐标
///                   钳 0（不保证逐点还原原值，调用方可按需校验输出）；
///                   输出点数恒等于 count（结构同为通用约定）
/// 返回：0 成功；-1 空指针/空图；-3 count < 1、win_size < 3 或通道数非 1/3/4；
///       -4 内存不足；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_CornerSubPix(const Image2DAlg_Image* in,
                                              const Image2DAlg_Point2f* pts, int count,
                                              int win_size, Image2DAlg_Point2f** out_points);

// ---------------- 多边形拟合（形状判定基础） ----------------

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.approx_poly_dp","name":"多边形顶点逼近","group":"2D 图像","category":"处理","description":"Douglas-Peucker 轮廓顶点逼近（epsilon 像素容差）：输出多边形顶点点集(z=0)，形状判定前置（如矩形轮廓→4 角点）；输入点集可来自 contour_cloud 等节点"},
//   "method": "Image2DAlg_ApproxPolyDP",
//   "inputs": [
//     {"name":"轮廓点集","type":"cloud"}
//   ],
//   "params": [
//     {"name":"epsilon","label":"逼近容差(像素)","type":"number","default":3,"min":0,"max":10000,"description":"Douglas-Peucker 容差（0=仅去除共线冗余；过大会退化到 <3 顶点）"},
//     {"name":"closed","label":"闭合轮廓","type":"int","default":1,"min":0,"max":1,"description":"1=闭合轮廓（findContours 输出）"}
//   ],
//   "outputs": [
//     {"name":"多边形点集","type":"cloud"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 轮廓顶点逼近（Douglas-Peucker，epsilon 为像素容差）：矩形/多边形形状判定——
/// epsilon 内删冗余顶点（矩形轮廓 → 4 角点）。
/// [in]  xy/count   轮廓点（count >= 3，否则 -3）
/// [in]  epsilon    逼近容差（像素；0 = 仅去除共线冗余）
/// [in]  closed     != 0 = 闭合轮廓（findContours 输出）
/// [out] out_xy     malloc 扁平点集 [x0,y0,...]，单缓冲；用 free() 释放——不要
///                  传 Image2DAlg_FreeContourPoints，后者要求 (xy, offsets) 两个
///                  非空指针（本算子不产出 offsets）
/// [out] out_count  逼近后顶点个数
/// 逼近过度退化（epsilon 过大致结果 < 3 顶点）→ -3。
/// 返回：0 成功；-1 空指针；-3 count < 3、epsilon < 0 或逼近后顶点 < 3；
///       -4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   float* ap = NULL;  int nap = 0;
///   int rc = Image2DAlg_ApproxPolyDP(xy, npts, 2.0, 1, &ap, &nap);
///   if (rc == 0) { /* 顶点 (ap[2*i], ap[2*i+1])，i ∈ [0,nap) */ }
///   free(ap);   // 单块缓冲，用 free 释放；切勿传给 Image2DAlg_FreeContourPoints
IMAGE2DALG_EXPORT int Image2DAlg_ApproxPolyDP(const float* xy, int count, double epsilon,
                                              int closed, float** out_xy, int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.fit_rects","name":"多目标旋转矩形","group":"2D 图像","category":"处理","description":"二值前景逐轮廓旋转矩形拟合（异形件/料口）：输出矩形标注，中心/尺寸/角度并入节点消息"},
//   "method": "Image2DAlg_FitRectsFromBinary",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"min_area","label":"最小面积","type":"number","default":10,"min":0,"max":10000000,"description":"面积过滤下限（像素²）"},
//     {"name":"max_area","label":"最大面积(0不限)","type":"number","default":0,"min":0,"max":10000000,"description":"面积过滤上限（≤0 不限）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 多目标旋转矩形拟合（异形件 / 料口测量）：二值前景逐外轮廓 minAreaRect。
/// [in]  in          二值语义：非零像素为前景
/// [in]  min/max_area 面积过滤（同 ConnectedComponents）
/// [out] out_rects   malloc 数组（用 Image2DAlg_FreeRectFits 释放）；无结果时 NULL/0/返回 0
/// [out] out_count   元素个数。失败状态：两个出参在参数校验通过后先置 NULL/0 再检测，
///                   故 0/-4 路径下 *out_rects 恒为 NULL、*out_count 恒为 0（-1/-3 不写）
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_RectFit* rs = NULL;  int nrs = 0;
///   int rc = Image2DAlg_FitRectsFromBinary(&bin, 20, 0, &rs, &nrs);
///   if (rc == 0) { /* rs[i].cx/cy 中心，width/height 边长，angle 旋转角 */ }
///   Image2DAlg_FreeRectFits(rs);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_FitRectsFromBinary(const Image2DAlg_Image* in,
                                                    int min_area, int max_area,
                                                    Image2DAlg_RectFit** out_rects,
                                                    int* out_count);

/// 释放矩形拟合结果数组（Image2DAlg_FitRectsFromBinary 等输出；free 指针本身；NULL 安全）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeRectFits(Image2DAlg_RectFit* rects);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.fit_lines","name":"多目标直线拟合","group":"2D 图像","category":"处理","description":"二值前景逐轮廓直线拟合（板边/边缘线）：输出拟合线标注，方向/RMS 并入节点消息"},
//   "method": "Image2DAlg_FitLinesFromBinary",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"min_area","label":"最小面积","type":"number","default":10,"min":0,"max":10000000,"description":"面积过滤下限（像素²）"},
//     {"name":"max_area","label":"最大面积(0不限)","type":"number","default":0,"min":0,"max":10000000,"description":"面积过滤上限（≤0 不限）"},
//     {"name":"min_length","label":"最小跨度(0不限)","type":"number","default":0,"min":0,"max":10000,"description":"轮廓跨度过滤下限（像素；≤0 不限）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 多目标直线拟合（板边 / 边缘线测量）：二值前景逐外轮廓做 DIST_L2 直线拟合。
/// [in]  in          二值语义：非零像素为前景（彩色先转灰度）
/// [in]  min/max_area 面积过滤（同 ConnectedComponents）
/// [in]  min_length   直线覆盖跨度过滤（像素：轮廓点在方向上的投影跨度；
///                    <= 0 表示不设下限）
/// [out] out_lines    malloc 数组（用 Image2DAlg_FreeLineFits 释放）；无结果时 NULL/0/返回 0
/// [out] out_count    元素个数。失败状态：两个出参在参数校验通过后先置 NULL/0 再检测，
///                    故 0/-4 路径下 *out_lines 恒为 NULL、*out_count 恒为 0（-1/-3 不写）
/// [out] LineFit.rms  点到直线垂直距离的 RMS（直线度指标）
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_LineFit* ls = NULL;  int nls = 0;
///   int rc = Image2DAlg_FitLinesFromBinary(&bin, 20, 0, 10.0, &ls, &nls);
///   if (rc == 0) { /* ls[i].vx/vy 单位方向，x0/y0 线上一点，rms 直线度 */ }
///   Image2DAlg_FreeLineFits(ls);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_FitLinesFromBinary(const Image2DAlg_Image* in,
                                                    int min_area, int max_area,
                                                    double min_length,
                                                    Image2DAlg_LineFit** out_lines,
                                                    int* out_count);

/// 释放直线拟合结果数组（Image2DAlg_FitLinesFromBinary 输出；直接 free 指针
/// 本身；NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeLineFits(Image2DAlg_LineFit* lines);


// ---------------- 特征匹配对位（ORB，大形变场景） ----------------

/// ORB 特征对位：特征点查找 + 描述子匹配（Hamming + Lowe 比率测试）+
/// RANSAC 仿射估计——弥补模板匹配（只适合小形变），旋转/尺度/亮度变化鲁棒。
/// [in]  in1/in2       两张灰度语义图（彩色先转灰度）
/// [in]  n_features    ORB 特征点上限（典型 500，<= 0 → -3）
/// [in]  ratio         Lowe 比率测试系数（典型 0.7~0.8；(0,1) 越界 → -3）
/// [out] m             仿射 2x3 行主序（in1 → in2，RANSAC 内点最小二乘）
/// [out] out_matches   malloc 匹配点对数组（用 Image2DAlg_FreeOrbMatches 释放）：
///                     x1/y1 = 图1 特征点，x2/y2 = 图2 对应点，distance = Hamming
/// [out] out_count     比率测试后匹配对数。失败状态：-1/-3 路径不写任何输出；
///                     参数校验通过后先置 *out_matches = NULL、*out_count = 0、
///                     *out_inliers = 0 再开工，故 -2 与 -4 路径下 out_matches 仍为 NULL、
///                     out_count 仍为 0（-4 时 inliers 已回填、可用返回码区分）；
///                     m[6] 只在完全成功时写入，任何失败均保持调用方初值
/// [out] out_inliers   RANSAC 内点数（仿射质量指标：>= 10 视为可靠）
/// 返回：0 成功；-1 空指针（m 或 out_matches/out_count/out_inliers 任一为 NULL）
///       或空图；-3 n_features <= 0、ratio 不在 (0,1)、通道数非 1/3/4；
///       -2 特征/匹配不足（任一侧特征点 < 4、比率测试后匹配 < 3 对、仿射不可解——
///          平坦/无纹理图属正常业务结果，不是配置错误）；
///       -4 匹配数组 malloc 失败；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_OrbMatch* mt = NULL;  int nc = 0, ni = 0;
///   double m[6] = {1,0,0, 0,1,0};       // 失败时保持此初值
///   int rc = Image2DAlg_ORBAlign(&in1, &in2, 500, 0.7, m, &mt, &nc, &ni);
///   if (rc == 0) {
///       Image2DAlg_Image aligned = {0};
///       // m 方向为 in1 → in2：把 in1 重采样到 in2 帧
///       int rc2 = Image2DAlg_WarpAffine(&in1, m, in2.width, in2.height, 1, &aligned);
///       if (rc2 == 0) Image2DAlg_FreeImage(&aligned);
///   }
///   Image2DAlg_FreeOrbMatches(mt);   // NULL 安全；-2/-4 时 mt 仍为 NULL
typedef struct Image2DAlg_OrbMatch {
    double x1, y1;    // 图1 特征点
    double x2, y2;    // 图2 对应特征点
    double distance;  // 描述子 Hamming 距离（越小越相似）
} Image2DAlg_OrbMatch;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.orb_align","name":"ORB 特征对位","group":"2D 图像","category":"处理","description":"ORB 特征匹配 + RANSAC 仿射对位（大形变/旋转/亮度鲁棒）：输出匹配点十字标注，仿射矩阵/内点数并入节点消息"},
//   "method": "Image2DAlg_ORBAlign",
//   "inputs": [
//     {"name":"基准图","type":"image"},
//     {"name":"待对位图","type":"image"}
//   ],
//   "params": [
//     {"name":"n_features","label":"特征点上限","type":"int","default":500,"min":50,"max":2000,"description":"ORB 特征点数量上限（越大匹配越稳、越慢）"},
//     {"name":"ratio","label":"Lowe比率","type":"number","default":0.7,"min":0.1,"max":0.9,"description":"Lowe 比率测试阈值（越大匹配越多、误配也随之增多）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

IMAGE2DALG_EXPORT int Image2DAlg_ORBAlign(const Image2DAlg_Image* in1,
                                          const Image2DAlg_Image* in2,
                                          int n_features, double ratio,
                                          double m[6],
                                          Image2DAlg_OrbMatch** out_matches, int* out_count,
                                          int* out_inliers);

/// 释放 ORB 特征匹配结果数组（各 Match 系列输出；free 指针本身；NULL 安全）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeOrbMatches(Image2DAlg_OrbMatch* matches);


// ---------------- 特征链路拆分（检测 / 描述 / 匹配 / 几何估计，2.1.0 新增） ----------------

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.fast_features","name":"FAST 角点","group":"2D 图像","category":"处理","description":"FAST 角点检测（比 Harris 快一个数量级，实时/视频前处理）：输出角点十字标注图与点集点云(z=0)，坐标并入节点消息；无检出(平坦图)属正常"},
//   "method": "Image2DAlg_FastFeatures",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"threshold","label":"灰度差阈值","type":"int","default":20,"min":1,"max":255,"description":"圆周连续像素比较的灰度差阈值（典型 10~40，越大角点越少越稳）"},
//     {"name":"nonmax","label":"非极大值抑制","type":"int","default":1,"min":0,"max":1,"description":"1=开启 3x3 非极大值抑制去重"}
//   ],
//   "outputs": [
//     {"name":"标注图","type":"image"},
//     {"name":"点集","type":"cloud"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// FAST 角点检测（圆周连续像素比较，比 Harris 快一个数量级，适合实时/视频前处理）。
/// 彩色输入先转灰度。
/// [in]  threshold           灰度差阈值（典型 10~40；<= 0 → -3）
/// [in]  nonmax_suppression  非极大值抑制开关（0 关闭；非 0 开启去重）
/// [out] out_points          malloc 数组（用 Image2DAlg_FreePoint2f 释放）；
///                           无检出时 *out_points = NULL、*out_count = 0、仍返回 0
///                           （纯平坦图无检出属正常，不是错误）
/// [out] out_count           检出点数
/// 返回：0 成功；-1 空指针/空图；-3 参数越界；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_Point2f* pts = NULL;  int np = 0;
///   int rc = Image2DAlg_FastFeatures(&gray, 20, 1, &pts, &np);
///   if (rc == 0 && np > 0) { /* 可作 ComputeDescriptors 的关键点输入 */ }
///   Image2DAlg_FreePoint2f(pts);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_FastFeatures(const Image2DAlg_Image* in,
                                              int threshold, int nonmax_suppression,
                                              Image2DAlg_Point2f** out_points, int* out_count);

/// 描述子容器（Image2DAlg_ComputeDescriptors 的输出；data/fdata 由本库 malloc）。
///   type      0=ORB 1=BRISK 2=AKAZE 3=SIFT（与 ComputeDescriptors 的 type 参数一致）
///   dim       单描述子字节数（二进制）或 float 维数（SIFT 浮点）
///   is_float  1 = 浮点描述子（SIFT，读 fdata）；0 = 二进制描述子（读 data）
///   count     描述子个数（= 输入关键点数）
///   data      is_float=0 时有效：count*dim 字节
///   fdata     is_float=1 时有效：count*dim 个 float
typedef struct Image2DAlg_Descriptors {
    int type;             // 0=ORB 1=BRISK 2=AKAZE 3=SIFT
    int dim;              // 单描述子字节数（二进制）或 float 维数（SIFT）
    int is_float;         // 1=SIFT 浮点描述子
    int count;            // 描述子个数（= 输入关键点数）
    unsigned char* data;  // is_float=0：count*dim 字节
    float* fdata;         // is_float=1：count*dim 个 float（与 data 二选一）
} Image2DAlg_Descriptors;

/// 关键点描述子计算（检测与描述解耦：关键点可来自 FAST/Harris/GoodFeatures
/// 或外部跟踪器；一次检测可多次匹配）。彩色输入先转灰度。
/// [in]  in          灰度语义图
/// [in]  pts/count   关键点（count >= 1，否则 -3；坐标须在图像内，越界 → -2；
///                   贴边点由本库复制边框扩图计算，可正常出描述子——-2 仅在
///                   算子仍丢弃关键点时返回）
/// [in]  type        0=ORB(二进制 32 字节) / 1=BRISK(二进制 64 字节) /
///                   2=AKAZE(二进制 61 字节) / 3=SIFT(浮点 128 维)；
///                   越界 → -3。注意：匹配时两套描述子 type 必须严格一致
/// [in]  n_features  仅 ORB 有效（<= 0 取默认 500，同 ORBAlign）；其他类型忽略
/// [out] out         调用方分配的结构体，本库填充字段；data/fdata 用
///                   Image2DAlg_FreeDescriptors 释放（结构体本身归调用方）。
///                   内存归属注记：重复调用前须先 Image2DAlg_FreeDescriptors（本库不释放
///                   旧缓冲，否则泄漏）；校验失败（-1/-2/-3）不动 out 原有内容
/// 返回：0 成功；-1 空指针/空图；-2 关键点越界/算子丢弃导致无法计算描述子；
///       -3 参数/枚举越界；-4 内存不足；-99 OpenCV 异常。
/// 注：SIFT 自 OpenCV 4.4.0 起进入主库 features2d（专利到期），本库
///     opencv_world440 已导出 cv::SIFT::create，可直接使用（无需 contrib/nonfree）；
///     AKAZE 对输入关键点统一按基尺度（原始分辨率尺度空间层）计算描述子。
/// C API only（节点无法持有容器缓冲，节点化需 ABI v2）。
IMAGE2DALG_EXPORT int Image2DAlg_ComputeDescriptors(const Image2DAlg_Image* in,
                                                    const Image2DAlg_Point2f* pts, int count,
                                                    int type, int n_features,
                                                    Image2DAlg_Descriptors* out);

/// 释放描述子缓冲（free data/fdata 并各自置空；结构体本身由调用方管理；
/// NULL 安全，可重复调用）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeDescriptors(Image2DAlg_Descriptors* d);

/// 描述子匹配：BFMatcher kNN(k=2) + Lowe 比率测试（保留 d1 < ratio*d2 的配对）。
/// 二进制描述子（ORB/BRISK/AKAZE）用 Hamming 距离，浮点（SIFT）用 L2 距离。
/// [in]  d1/d2        两套描述子（type/dim/is_float 必须一致，否则 -3）
/// [in]  pts1/pts2    与 d1/d2 行序一一对应的关键点（pts1[i] 即 d1 第 i 行的
///                   关键点，pts2[i] 即 d2 第 i 行——即 ComputeDescriptors 的输入
///                   点集；数组长度须 >= d1/d2 的 count，本库无法校验，不足属
///                   调用方错误）
/// [in]  ratio        Lowe 比率系数（典型 0.7~0.8；不在 (0,1) → -3）
/// [out] out_matches  malloc 匹配点对数组（复用 Image2DAlg_OrbMatch 结构，
///                   用 Image2DAlg_FreeOrbMatches 释放）：
///                   x1/y1 = 图1 关键点，x2/y2 = 图2 对应点，
///                   distance = 描述子距离（Hamming 或 L2，随 is_float）
/// [out] out_count    比率测试后匹配对数
/// 返回：0 成功；-1 空指针；-2 匹配对数 < 2（平坦图属正常）；
///       -3 参数越界或两描述子 type/dim/is_float 不一致；-4 内存不足；-99 OpenCV 异常。
/// C API only（节点无法持有容器缓冲，节点化需 ABI v2）。
/// 调用链示例：
///   Image2DAlg_OrbMatch* mt = NULL;  int nc = 0;
///   int rc = Image2DAlg_MatchFeatures(&d1, &d2, p1, p2, 0.7, &mt, &nc);
///   if (rc == 0) {
///       double m[6] = {1,0,0, 0,1,0};  int ni = 0;
///       if (Image2DAlg_EstimateAffinePartial(mt, nc, 3.0, m, &ni) == 0) {
///           Image2DAlg_Image aligned = {0};
///           int rc2 = Image2DAlg_WarpAffine(&in1, m, in2.width, in2.height, 1, &aligned);
///           if (rc2 == 0) Image2DAlg_FreeImage(&aligned);
///       }
///   }
///   Image2DAlg_FreeOrbMatches(mt);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_MatchFeatures(const Image2DAlg_Descriptors* d1,
                                               const Image2DAlg_Descriptors* d2,
                                               const Image2DAlg_Point2f* pts1,
                                               const Image2DAlg_Point2f* pts2,
                                               double ratio,
                                               Image2DAlg_OrbMatch** out_matches,
                                               int* out_count);

/// 部分仿射估计（4 自由度：旋转 + 各向同性尺度 + 平移）——比 ORBAlign 的
/// 全仿射（6 DOF）约束更强、抗误匹配更稳，工业视觉对位首选。
/// [in]  matches/count            匹配点对（如 MatchFeatures / ORBAlign 输出；
///                                  count >= 3，否则 -2）
/// [in]  ransac_reproj_threshold  RANSAC 重投影阈值（像素，典型 3.0；<= 0 → -3）
/// [out] m                        2x3 行主序，方向 in1 → in2（与 ORBAlign 一致：
///                                  图1 点 → 图2 点，可直接接 WarpAffine）；
///                                  返回非 0 时不写入（保持调用方原值）
/// [out] out_inliers              RANSAC 内点数（>= 10 视为可靠）；校验通过后
///                                  清零，求解失败/异常时为 0
/// 返回：0 成功；-1 空指针；-2 点数不足或无法求解；-3 参数越界；
///       -99 OpenCV 异常。
/// 调用链示例：
///   double m[6] = {1,0,0, 0,1,0};       // 失败时保持此初值
///   int ni = 0;
///   int rc = Image2DAlg_EstimateAffinePartial(mt, nc, 3.0, m, &ni);
///   if (rc == 0) {
///       Image2DAlg_Image aligned = {0};
///       int rc2 = Image2DAlg_WarpAffine(&in1, m, out_w, out_h, 1, &aligned);
///       if (rc2 == 0) Image2DAlg_FreeImage(&aligned);
///   }
///   // m 为定长 6 元素数组、ni 为标量，均由调用方持有，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_EstimateAffinePartial(const Image2DAlg_OrbMatch* matches,
                                                       int count,
                                                       double ransac_reproj_threshold,
                                                       double m[6], int* out_inliers);

/// 单应矩阵估计（3x3 透视变换，配合 WarpPerspective 做平面拼接/大视角对位）。
/// [in]  matches/count            匹配点对（count >= 4，否则 -2）
/// [in]  ransac_reproj_threshold  同 EstimateAffinePartial（<= 0 → -3）
/// [out] h                        3x3 行主序，方向 in1 → in2（h[8] 归一为 1）；
///                                  返回非 0 时不写入（保持调用方原值）
/// [out] out_inliers              RANSAC 内点数；校验通过后清零，
///                                  求解失败/异常时为 0
/// 返回：0 成功；-1 空指针；-2 点数不足或退化（如所有点共线）；-3 参数越界；
///       -99 OpenCV 异常。
/// 调用链示例：
///   double h[9] = {1,0,0, 0,1,0, 0,0,1};   // 失败时保持此初值
///   int ni = 0;
///   int rc = Image2DAlg_FindHomography(mt, nc, 3.0, h, &ni);
///   if (rc == 0) {
///       Image2DAlg_Image aligned = {0};
///       int rc2 = Image2DAlg_WarpPerspective(&in1, h, out_w, out_h, 1, &aligned);
///       if (rc2 == 0) Image2DAlg_FreeImage(&aligned);
///   }
///   // h 为定长 9 元素数组、ni 为标量，均由调用方持有，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_FindHomography(const Image2DAlg_OrbMatch* matches,
                                                int count,
                                                double ransac_reproj_threshold,
                                                double h[9], int* out_inliers);


// ---------------- 特征扩展（BRISK / AKAZE / SIFT 检测+描述、斑点、一站式匹配，2.2.0 新增） ----------------

// 【contrast_threshold 映射表】三个检测+描述一次完成接口的同一参数：
//   BriskFeatures -> BRISK::create 的 thresh（int，典型 30；<= 0 取默认 30）
//   AkazeFeatures -> AKAZE::create 的 threshold（float，典型 0.001；<= 0 取默认
//                    0.001，值越小检出越多）
//   SiftFeatures  -> SIFT::create 的 contrastThreshold（典型 0.04；<= 0 取默认
//                    0.04，越大检出越少）

/// BRISK 特征（检测 + 描述一次完成：尺度空间极值 + 二进制 64 字节描述子，
/// 旋转/尺度鲁棒、速度快）。彩色输入先转灰度。
/// [in]  n_features         特征点上限——本接口忽略（BRISK 无上限参数）
/// [in]  contrast_threshold 见上方映射表（BRISK thresh，int 取整）
/// [out] out_points         malloc 数组（用 Image2DAlg_FreePoint2f 释放）；
///                          无检出时 *out_points = NULL、*out_count = 0、仍返回 0
///                          （平坦图无检出属正常，不是错误）
/// [out] out_count          检出点数
/// [out] out_desc           调用方分配的结构体，本库填充字段（data/fdata 缓冲用
///                          Image2DAlg_FreeDescriptors 释放，结构体本身归调用方）；
///                          传 NULL = 只检测不取描述子
/// 内存契约：out_points 为二级指针（本库 malloc 配 Image2DAlg_FreePoint2f）；out_desc 为
/// 一级结构体指针（调用方分配，其 data/fdata 缓冲由本库 malloc 配 Image2DAlg_FreeDescriptors）。
/// 失败语义：-1 校验失败不写任何输出；-4/-99 时 *out_points/*out_count 已置
/// NULL/0、out_desc 已清零（本库保证失败出口无残留缓冲）。
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足；-99 OpenCV 异常。
/// C API only（节点无法持有容器缓冲，节点化需 ABI v2）。
/// 调用链示例：
///   Image2DAlg_Point2f* pts = NULL;  int np = 0;
///   Image2DAlg_Descriptors desc = {0};
///   int rc = Image2DAlg_BriskFeatures(&in, 500, 0.02, &pts, &np, &desc);
///   if (rc == 0 && np > 0) {
///       // pts[0..np) 关键点，desc.data 为 np*dim 字节，可直接喂 MatchFeatures
///   }
///   Image2DAlg_FreePoint2f(pts);        // 一级出参：库内 malloc 的点数组
///   Image2DAlg_FreeDescriptors(&desc);  // 二级出参：清 data/fdata（struct 本身归调用方）
IMAGE2DALG_EXPORT int Image2DAlg_BriskFeatures(const Image2DAlg_Image* in, int n_features,
                                               double contrast_threshold,
                                               Image2DAlg_Point2f** out_points, int* out_count,
                                               Image2DAlg_Descriptors* out_desc);

/// AKAZE 特征（检测 + 描述一次完成：非线性扩散尺度空间 + 二进制 61 字节描述子，
/// 弱纹理/模糊场景优于 ORB）。彩色输入先转灰度。
/// [in]  n_features         特征点上限——本接口忽略（AKAZE 无上限参数）
/// [in]  contrast_threshold 见上方映射表（AKAZE threshold，float）
/// 其余同 BriskFeatures（out_desc 为 AKAZE 描述子；关键点由 detectAndCompute
/// 自产，无 ComputeDescriptors 对外部关键点的 class_id 约束）。
/// 内存契约：out_points malloc 配 Image2DAlg_FreePoint2f；无检出时 *out_points = NULL、
/// *out_count = 0、out_desc 已清零、仍返回 0（平坦图属正常）；out_desc 结构体归调用方，
/// 其 data/fdata 缓冲配 Image2DAlg_FreeDescriptors。
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足；-99 OpenCV 异常。
/// C API only（节点无法持有容器缓冲，节点化需 ABI v2）。
/// 调用链示例：
///   Image2DAlg_Point2f* pts = NULL;  int np = 0;
///   Image2DAlg_Descriptors desc = {0};
///   int rc = Image2DAlg_AkazeFeatures(&in, 500, 0.001, &pts, &np, &desc);
///   if (rc == 0 && np > 0) { /* desc.data 为 np*dim 字节 */ }
///   Image2DAlg_FreePoint2f(pts);        // 一级出参释放
///   Image2DAlg_FreeDescriptors(&desc);  // 二级出参释放（两处都不可漏）
IMAGE2DALG_EXPORT int Image2DAlg_AkazeFeatures(const Image2DAlg_Image* in, int n_features,
                                               double contrast_threshold,
                                               Image2DAlg_Point2f** out_points, int* out_count,
                                               Image2DAlg_Descriptors* out_desc);

/// SIFT 特征（检测 + 描述一次完成：DoG 尺度空间 + 浮点 128 维描述子，
/// 匹配质量最高、视角/尺度变化最稳）。彩色输入先转灰度。
/// [in]  n_features         特征点上限 -> SIFT::create 的 nfeatures（<= 0 不限）
/// [in]  contrast_threshold 见上方映射表（SIFT contrastThreshold）
/// 其余同 BriskFeatures（out_desc 为浮点描述子：is_float=1、fdata 有效）。
/// 注：SIFT 自 OpenCV 4.4.0 起进入主库 features2d（同 ComputeDescriptors 的说明）。
/// 内存契约：out_points malloc 配 Image2DAlg_FreePoint2f；无检出时 *out_points = NULL、
/// *out_count = 0、out_desc 已清零、仍返回 0（平坦图属正常）；out_desc 结构体归调用方，
/// 其 fdata 缓冲配 Image2DAlg_FreeDescriptors。
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；-4 内存不足；-99 OpenCV 异常。
/// C API only（节点无法持有容器缓冲，节点化需 ABI v2）。
/// 调用链示例：
///   Image2DAlg_Point2f* pts = NULL;  int np = 0;
///   Image2DAlg_Descriptors desc = {0};
///   int rc = Image2DAlg_SiftFeatures(&in, 500, 0.04, &pts, &np, &desc);
///   if (rc == 0 && np > 0) { /* is_float=1，浮点描述子在 desc.fdata */ }
///   Image2DAlg_FreePoint2f(pts);        // 一级出参释放
///   Image2DAlg_FreeDescriptors(&desc);  // 二级出参释放（fdata 走同函数）
IMAGE2DALG_EXPORT int Image2DAlg_SiftFeatures(const Image2DAlg_Image* in, int n_features,
                                              double contrast_threshold,
                                              Image2DAlg_Point2f** out_points, int* out_count,
                                              Image2DAlg_Descriptors* out_desc);

/// 斑点检测（SimpleBlobDetector：灰度多阈值二值化 -> 连通域 -> 形状过滤聚合）。
/// 与 FitCirclesFromBinary 的语义区分：本接口 = 连通域形状过滤（多阈值聚合，
/// 按面积/圆度/凸性/惯性比筛选，快速定位圆点/焊盘）；FitCirclesFromBinary =
/// 二值前景逐轮廓最小二乘圆拟合（精度更高、可选亚像素细化）。快速定位用本
/// 接口，精密测量用拟合接口。
/// [in]  min_area          面积过滤下限（像素²；<= 0 = 无下限）
/// [in]  max_area          面积过滤上限（<= 0 = 不设上限，同 ConnectedComponents 约定）
/// [in]  min_circularity   最小圆度 [0,1]（> 0 启用圆度过滤；<= 0 显式关闭圆度过滤）
/// [in]  min_convexity     最小凸性 [0,1]（> 0 启用凸性过滤；<= 0 显式关闭凸性过滤）
///       其余参数用 SimpleBlobDetector 默认：暗斑（blobColor=0，亮斑请先反转）、
///       灰度阈值 50~220 步进 10、惯性比过滤 >= 0.1、重复性 >= 2。
///       注：4.4 默认 Params 的凸性过滤开启（minConvexity=0.95，会滤掉一般
///       光栅化圆的锯齿轮廓），故圆度/凸性过滤状态由本接口的参数显式决定
/// [out] out_blobs         malloc 数组（用 Image2DAlg_FreeBlobFeatures 释放）；
///                         无检出时 *out_blobs = NULL、*out_count = 0、仍返回 0；
///                         -4/-99 时同样置空（-1 校验失败不写输出）
/// [out] out_count         斑点数
/// 返回：0 成功；-1 空指针/空图；-3 通道不支持；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_BlobFeature* bl = NULL;  int nbl = 0;
///   int rc = Image2DAlg_BlobDetect(&gray, 10.0, 1000.0, 0.5, 0.9, &bl, &nbl);
///   if (rc == 0) { /* bl[i].x/y 中心，bl[i].radius 半径（直径/2） */ }
///   Image2DAlg_FreeBlobFeatures(bl);   // NULL 安全
typedef struct Image2DAlg_BlobFeature {
    float x, y;      // 斑点中心（像素）
    float radius;    // 斑点半径（像素，直径/2——SimpleBlobDetector 的尺寸为斑点
                     // 直径，含 1~2px 光栅化偏差）
} Image2DAlg_BlobFeature;

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.blob_detect","name":"斑点检测","group":"2D 图像","category":"处理","description":"SimpleBlobDetector 斑点检测（圆点/焊盘快速定位：灰度多阈值二值化+连通域形状过滤聚合）：输出圆标注图，圆心/半径并入节点消息；圆度/凸性 <=0 显式关闭对应过滤；精密测量请接 fit_circles（逐轮廓最小二乘拟合）"},
//   "method": "Image2DAlg_BlobDetect",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"min_area","label":"面积下限","type":"number","default":100,"min":0,"max":10000000,"description":"面积过滤下限（像素²，<=0 = 无下限）"},
//     {"name":"max_area","label":"面积上限","type":"number","default":0,"min":0,"max":10000000,"description":"面积过滤上限（<=0 = 不设上限）"},
//     {"name":"min_circularity","label":"最小圆度","type":"number","default":0,"min":0,"max":1,"description":"最小圆度 [0,1]（<=0 显式关闭圆度过滤）"},
//     {"name":"min_convexity","label":"最小凸性","type":"number","default":0,"min":0,"max":1,"description":"最小凸性 [0,1]（<=0 显式关闭凸性过滤；OpenCV 4.4 默认 Params 凸性过滤开启 0.95，会滤掉光栅化圆的锯齿轮廓）"}
//   ],
//   "outputs": [
//     {"name":"标注图","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

IMAGE2DALG_EXPORT int Image2DAlg_BlobDetect(const Image2DAlg_Image* in,
                                            double min_area, double max_area,
                                            double min_circularity, double min_convexity,
                                            Image2DAlg_BlobFeature** out_blobs, int* out_count);

/// 释放斑点检测结果数组（直接 free 指针本身；NULL 安全；调用方自行置空）。
IMAGE2DALG_EXPORT void Image2DAlg_FreeBlobFeatures(Image2DAlg_BlobFeature* blobs);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.detect_and_match","name":"特征检测匹配","group":"2D 图像","category":"处理","description":"一站式特征检测+描述+匹配（type 0=ORB/1=BRISK/2=AKAZE/3=SIFT，检测描述一次完成+BFMatcher 比率匹配）：输出匹配点标注图，匹配对样例并入节点消息；与 feature_align 的边界——本节点不做 RANSAC 几何估计、不输出变换矩阵，需矩阵时接 feature_align 或把匹配对交 estimate_transform 二次求解"},
//   "method": "Image2DAlg_DetectAndMatch",
//   "inputs": [
//     {"name":"基准图","type":"image"},
//     {"name":"待对位图","type":"image"}
//   ],
//   "params": [
//     {"name":"type","label":"特征类型","type":"int","default":0,"min":0,"max":3,"description":"0=ORB(二进制32字节) 1=BRISK(二进制64字节) 2=AKAZE(二进制61字节) 3=SIFT(浮点128维)"},
//     {"name":"n_features","label":"特征点上限","type":"int","default":500,"min":50,"max":2000,"description":"仅 ORB（<=0 取默认 500）/ SIFT（<=0 不限）有效；BRISK/AKAZE 无上限参数，忽略"},
//     {"name":"ratio","label":"Lowe比率","type":"number","default":0.7,"min":0.1,"max":0.9,"description":"Lowe 比率测试阈值（典型 0.7~0.8；越大匹配越多、误配也随之增多）"}
//   ],
//   "outputs": [
//     {"name":"标注图","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 一站式特征检测 + 描述 + 匹配（ORBAlign 的泛化版：ORB/BRISK/AKAZE/SIFT 四选一）。
/// 内部 = 检测（detectAndCompute）+ 描述（ComputeDescriptors 同款算子工厂）+
/// 匹配（MatchFeatures 同款 BFMatcher kNN + Lowe 比率）；给不想管理描述子
/// 生命周期的调用方——需要复用描述子/关键点时用拆分版接口。
/// [in]  type        0=ORB / 1=BRISK / 2=AKAZE / 3=SIFT（同 ComputeDescriptors
///                   枚举；越界 -> -3）
/// [in]  n_features  特征点上限：ORB 有效（<= 0 取默认 500，与 ORBAlign 内部
///                   参数一致——ORBAlign 本身要求 > 0）；SIFT 有效（<= 0 不限）；
///                   BRISK/AKAZE 无上限参数，忽略
/// [in]  ratio       Lowe 比率系数（典型 0.7~0.8；不在 (0,1) -> -3）
/// [out] out_matches  malloc 匹配点对数组（复用 Image2DAlg_OrbMatch 结构，
///                   用 Image2DAlg_FreeOrbMatches 释放）：
///                   x1/y1 = 图1 关键点，x2/y2 = 图2 对应点，distance = 描述子距离；
///                   -4/-99 时 *out_matches/*out_count 已置 NULL/0
/// [out] out_count   比率测试后匹配对数
/// 返回：0 成功；-1 空指针/空图；-2 特征/匹配不足（任一图无检出关键点或
///       比率测试后 < 2 对——平坦图属正常）；-3 参数越界；-4 内存不足；
///       -99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_OrbMatch* mt = NULL;  int nc = 0;
///   int rc = Image2DAlg_DetectAndMatch(&in1, &in2, 0, 500, 0.7, &mt, &nc);
///   if (rc == 0) { /* type 决定检测器（0=ORB 1=BRISK 2=AKAZE 3=SIFT） */ }
///   Image2DAlg_FreeOrbMatches(mt);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_DetectAndMatch(const Image2DAlg_Image* in1,
                                                const Image2DAlg_Image* in2,
                                                int type, int n_features, double ratio,
                                                Image2DAlg_OrbMatch** out_matches,
                                                int* out_count);


// ---------------- 跟踪、配准与立体（2.2.0 新增） ----------------

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.optical_flow_lk","name":"LK 光流跟踪","group":"2D 图像","category":"处理","description":"金字塔 LK 光流跟踪（视频/序列帧间点跟踪）：前帧+后帧+初始点 → 跟踪后点云（仅保留跟踪成功的点，z=0），tracked/lost 计数与点坐标并入节点消息；初始点可来自 fast_features/harris_corners 的点集输出"},
//   "method": "Image2DAlg_CalcOpticalFlowPyrLK",
//   "inputs": [
//     {"name":"前帧","type":"image"},
//     {"name":"后帧","type":"image"},
//     {"name":"初始点","type":"cloud"}
//   ],
//   "params": [
//     {"name":"win_size","label":"搜索窗边长","type":"int","default":21,"min":5,"max":101,"description":"LK 搜索窗边长（典型 21；偶数由核心层自动 +1）"},
//     {"name":"max_level","label":"金字塔层数","type":"int","default":3,"min":0,"max":10,"description":"金字塔层数（典型 3；越大越能处理大位移，越慢）"}
//   ],
//   "outputs": [
//     {"name":"跟踪点","type":"cloud"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 金字塔 LK 光流跟踪（视频帧间点跟踪、运动分析；cv::calcOpticalFlowPyrLK）。
/// [in]  prev/next   前后两帧（彩色先转灰度；尺寸须一致，否则 -3）
/// [in]  pts/count   待跟踪点（count >= 1，否则 -3）
/// [in]  win_size    搜索窗边长（典型 21；<= 0 -> -3；偶数自动 +1）
/// [in]  max_level   金字塔层数（典型 3；< 0 -> -3）
/// [out] out_pts     跟踪后的新位置（malloc 数组，用 Image2DAlg_FreePoint2f 释放）；
///                   跟踪失败的点位置无意义，以 out_status 为准；
///                   -1/-3 校验失败不写任何输出，-4/-99 时 *out_pts 已置 NULL
/// [out] out_status  一级指针契约——调用方预分配 count 字节（本库不分配该缓冲）；
///                   status[i] 非 0 = 第 i 点跟踪成功、0 = 丢失；NULL -> -1；
///                   仅返回 0 时写入（非 0 返回保持调用方原值，不应采信）
/// 返回：0 成功；-1 空指针/空图（含 out_status 为 NULL）；-2 无（本接口不判
///       特征不足）；-3 参数越界（win_size <= 0 / max_level < 0 / count < 1 /
///       两图尺寸不一致）；-4 内存不足；-99 OpenCV 异常。
/// 调用链示例：
///   Image2DAlg_Point2f* next_pts = NULL;
///   unsigned char* status = (unsigned char*)calloc((size_t)count, 1);  // 调用方按 count 字节预分配
///   int rc = Image2DAlg_CalcOpticalFlowPyrLK(&prev, &next, pts, count, 21, 3,
///                                            &next_pts, status);
///   if (rc == 0) {
///       for (int i = 0; i < count; ++i) {
///           if (status[i]) { /* next_pts[i] 为第 i 点跟踪结果 */ }
///       }
///   }
///   Image2DAlg_FreePoint2f(next_pts);   // 库内 malloc，必须释放
///   free(status);                       // 调用方缓冲，自行释放
IMAGE2DALG_EXPORT int Image2DAlg_CalcOpticalFlowPyrLK(const Image2DAlg_Image* prev,
                                                      const Image2DAlg_Image* next,
                                                      const Image2DAlg_Point2f* pts, int count,
                                                      int win_size, int max_level,
                                                      Image2DAlg_Point2f** out_pts,
                                                      unsigned char* out_status);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.ecc_align","name":"ECC 图像对齐","group":"2D 图像","category":"处理","description":"ECC 迭代最大化增强相关系数对齐（cv::findTransformECC，亚像素精度、对光照变化较稳）：输入模板图/待配准图（尺寸须一致）；变换矩阵（m 方向=模板坐标取 input(m·x)，即 warpAffine(input, m, WARP_INVERSE_MAP) 对齐到模板）与相关系数并入节点消息；不收敛/相关性<0.5 报错（两图无结构或形变过大属正常，可重试）"},
//   "method": "Image2DAlg_FindTransformECC",
//   "inputs": [
//     {"name":"模板图","type":"image"},
//     {"name":"待配准图","type":"image"}
//   ],
//   "params": [
//     {"name":"motion","label":"变换模型","type":"int","default":1,"min":0,"max":2,"description":"0=平移(2x3) 1=仿射(2x3) 2=单应(3x3)（注意与 cv::MOTION_* 原生枚举取值不同：cv 的 1 是欧氏，本 API 未暴露欧氏模型）"},
//     {"name":"max_iters","label":"迭代上限","type":"int","default":50,"min":1,"max":500,"description":"ECC 迭代上限（越大越慢、越可能收敛）"},
//     {"name":"epsilon","label":"收敛阈值","type":"number","default":1e-05,"min":1e-09,"max":0.1,"description":"收敛阈值（相邻迭代相关系数增量，典型 1e-5）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// ECC 图像对齐（迭代最大化增强相关系数，亚像素精度、对光照变化较稳；
/// cv::findTransformECC）。
/// [in]  templ/input   模板图与输入图（彩色先转灰度、内部转 CV_32F；
///                     尺寸须一致，否则 -3）
/// [in]  motion_type   0=平移(2x3) / 1=仿射(2x3) / 2=单应(3x3)；越界 -> -3
///                     （注意与 cv::MOTION_* 原生枚举取值不同：cv 的 1 是
///                     MOTION_EUCLIDEAN，本 API 未暴露欧氏模型）
/// [in]  max_iters     迭代上限（< 1 -> -3）
/// [in]  epsilon       收敛阈值（相邻迭代相关系数增量，典型 1e-5；<= 0 -> -3）
/// [out] m             变换矩阵行主序，OpenCV ECC 方向：模板坐标 x 处取
///                     input(m·x)——即 warpAffine(input, m, WARP_INVERSE_MAP)
///                     可将 input 对齐到 templ（单应接 WarpPerspective 同理）；
///                     motion_type 0/1 为 2x3——仅前 6 个有效，m[6..8] 清零
///                     （防误按 3x3 使用时读到残留值）；返回非 0 时 m 不写入
/// [out] out_correlation  对齐后相关系数（越接近 1 越好）；返回非 0 时不写入
/// 返回：0 成功；-1 空指针/空图；-2 不收敛/相关性不足（判定口径：OpenCV 抛出
///       ECC 不收敛异常，或返回相关系数 < 0.5——两图无结构/形变过大属正常，
///       调用方可重试）；-3 参数越界；-99 其余 OpenCV 异常。
/// 调用链示例：
///   double m[9] = {1,0,0, 0,1,0, 0,0,1};   // 失败时保持此初值
///   double corr = 0;
///   int rc = Image2DAlg_FindTransformECC(&templ, &input, 1, 50, 1e-5, m, &corr);
///   // m 为 ECC 方向（等价 cv::warpAffine(input, m, WARP_INVERSE_MAP)）：
///   //   本库 WarpAffine/WarpPerspective 只做正向映射，串联前须先求逆
///   //   （motion_type 0/1 取 m[0..5] 求 2x3 逆；motion_type 2 求 3x3 逆）。
///   // m 与 corr 均由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_FindTransformECC(const Image2DAlg_Image* templ,
                                                  const Image2DAlg_Image* input,
                                                  int motion_type, int max_iters,
                                                  double epsilon, double m[9],
                                                  double* out_correlation);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.phase_correlate","name":"相位相关平移","group":"2D 图像","category":"处理","description":"相位相关平移估计（FFT 频域互功率谱，对光照/亮度变化极稳、亚像素精度）：输入基准图/平移后图（尺寸须一致）；dx/dy（b 相对 a 的位移）与峰值响应（5x5 质心区域能量占比，>0.3 可信）并入节点消息；不启用窗口函数，强边缘效应场景先接模糊节点平滑"},
//   "method": "Image2DAlg_PhaseCorrelate",
//   "inputs": [
//     {"name":"基准图","type":"image"},
//     {"name":"平移后图","type":"image"}
//   ],
//   "params": [],
//   "outputs": [],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 相位相关平移估计（FFT 频域互功率谱相位斜率，对光照/亮度变化极稳、亚像素
/// 精度；cv::phaseCorrelate）。
/// [in]  a/b          两张图（彩色先转灰度、内部转 CV_32F；尺寸须一致否则 -3）
/// [out] out_dx/out_dy  平移量（b 内容相对 a 移动的像素数：b = a 平移
///                     (dx,dy) 后的图 -> 输出 (dx,dy)）；返回非 0 时不写入
/// [out] out_response  峰值响应 [0,1]（5x5 质心区域能量占比，越接近 1 越
///                     单峰可信；典型 > 0.3 可信）
/// 返回：0 成功；-1 空指针/空图；-3 尺寸不一致；-99 OpenCV 异常。
/// 注：不启用窗口函数（cv 默认 noArray），强边缘效应场景由调用方先平滑。
/// 调用链示例：
///   double dx = 0, dy = 0, resp = 0;
///   int rc = Image2DAlg_PhaseCorrelate(&g1, &g2, &dx, &dy, &resp);
///   if (rc == 0) { /* 平移估计 (dx,dy)；resp 为峰值可信度（> 0.3 典型可信） */ }
///   // 三个标量出参由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_PhaseCorrelate(const Image2DAlg_Image* a,
                                                const Image2DAlg_Image* b,
                                                double* out_dx, double* out_dy,
                                                double* out_response);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.stereo_match","name":"双目立体匹配","group":"2D 图像","category":"处理","description":"SGBM 半全局块匹配输出视差图（输入已校正的左右灰度图，尺寸须一致，视差=xL-xR>=0）：输出视差灰度图（像素值=整数视差，8U=/16 定标，无效视差为 0），配合 Image2DAlg_Calib.h 立体校正结果可转深度；num_disparity 须为 16 的倍数；左图 x<min_disparity+num_disparity 条带内视差不可靠（SGBM 特性）"},
//   "method": "Image2DAlg_StereoMatch",
//   "inputs": [
//     {"name":"左图","type":"image"},
//     {"name":"右图","type":"image"}
//   ],
//   "params": [
//     {"name":"min_disparity","label":"视差起点","type":"int","default":0,"min":-128,"max":128,"description":"视差起点（可为负，通常 0）"},
//     {"name":"num_disparity","label":"视差搜索数","type":"int","default":64,"min":16,"max":512,"description":"视差搜索数（须为 16 的倍数，否则报参数错）"},
//     {"name":"block_size","label":"匹配块边长","type":"int","default":11,"min":3,"max":51,"description":"匹配块边长（奇数，偶数自动补奇；P1/P2 平滑惩罚按 8/32·block² 自动设定）"}
//   ],
//   "outputs": [
//     {"name":"视差图","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 双目立体匹配（SGBM 半全局块匹配输出视差图；配合 Image2DAlg_Calib.h 的立体
/// 校正结果可转深度；cv::StereoSGBM）。
/// [in]  left/right      已校正的左右灰度图（彩色先转灰度；尺寸须一致否则 -3；
///                       视差约定 = xL - xR >= 0，右图内容相对左图向左偏移）
/// [in]  min_disparity   视差起点（可为负；默认 0）
/// [in]  num_disparities 视差搜索数（> 0 且须为 16 的倍数，否则 -3）
/// [in]  block_size      匹配块边长（奇数 >= 3；偶数自动补奇、< 3 按 3）；
///                       P1/P2 平滑惩罚按 OpenCV 推荐 8/32·block² 自动设定
/// [out] out_disparity   一级指针契约——调用方预分配并初始化的容器（沿用 ToGray
///                       的容器约定，不新增 Free 函数）：
///                       width/height 须与左右图一致、channels 须为 1、data 容量
///                       足够（width*height 字节）；不匹配 -> -3，data 为 NULL -> -1
///                       定标口径：输出 8U 灰度，像素值 = 整数视差（SGBM 的
///                       CV_16S 定点值 / 16 四舍五入，钳到 [0,255]）；无效视差
///                       （SGBM 以 (min_disparity-1)*16 填充）-> 0——按标记值
///                       显式比对，任意 min_disparity 下无效像素恒为 0；
///                       返回非 0 时 out_disparity->data 保持调用方内容未写
/// 返回：0 成功；-1 空指针/空图（含 out_disparity->data 为 NULL）；-3 参数越界
///       （num_disparities <= 0 或非 16 倍数、block_size 非法、两图尺寸/通道不一致、
///       out 容器尺寸/通道不匹配）；-99 OpenCV 异常。
///       无 -4：视差直写调用方预分配的 out_disparity->data，本函数不 malloc。
/// 注：SGBM 搜索窗随视差数向左越出右图边界——左图 x < min_disparity +
///     num_disparities 的条带内视差不可靠（OpenCV SGBM 特性），可靠视差区
///     大致从 x >= min_disparity + num_disparities 开始。
IMAGE2DALG_EXPORT int Image2DAlg_StereoMatch(const Image2DAlg_Image* left,
                                             const Image2DAlg_Image* right,
                                             int min_disparity, int num_disparities,
                                             int block_size,
                                             Image2DAlg_Image* out_disparity);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.solve_pnp","name":"PnP 位姿估计","group":"2D 图像","category":"处理","description":"2D-3D 位姿估计（solvePnP 迭代法）：输入 3D 物点与 2D 像点两组点集（数量相等、>=4 点一一对应）；camera_matrix 内参 9 值逗号分隔（fx,0,cx,0,fy,cy,0,0,1），畸变系数可选（4/5/8/12/14 值，空=无畸变）；rvec/tvec 与 Rodrigues 旋转矩阵 9 值并入节点消息（世界系→相机系）"},
//   "method": "Image2DAlg_SolvePnP",
//   "inputs": [
//     {"name":"3D物点","type":"cloud"},
//     {"name":"2D像点","type":"cloud"}
//   ],
//   "params": [
//     {"name":"camera_matrix","label":"相机内参(9值)","type":"text","default":"","description":"内参 3x3 行主序 9 值逗号分隔：fx,0,cx,0,fy,cy,0,0,1"},
//     {"name":"dist_coeffs","label":"畸变系数(可选)","type":"text","default":"","description":"畸变系数（空 = 无畸变）：4/5/8/12/14 值逗号分隔（OpenCV 畸变模型）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 2D-3D 位姿估计（已知 3D 物点与 2D 投影 + 相机内参求相机位姿；cv::solvePnP，
/// 采用默认迭代法 SOLVEPNP_ITERATIVE）。
/// [in]  object_points  3N 扁平 double [x0,y0,z0,x1,y1,z1,...]（物点，世界系）
/// [in]  image_points   对应 2D 投影（与 object_points 按序一一对应）
/// [in]  count          点数（>= 4，否则 -2；3 点欠定）
/// [in]  camera_matrix  内参 3x3 行主序 [fx,0,cx, 0,fy,cy, 0,0,1]
/// [in]  dist_coeffs    畸变系数（可为 NULL；dist_count <= 0 视为无畸变）
/// [in]  dist_count     畸变系数个数（0 = 无畸变；OpenCV 4/5/8/12/14 项模型，
///                      其余正值 → -3）
/// [out] rvec/tvec      旋转向量（Rodrigues，可用 calib3d::Rodrigues 转矩阵）
///                      与平移（世界系 -> 相机系）；返回非 0 时不写入
/// 返回：0 成功；-1 空指针；-2 点数不足（< 4）或求解失败（退化配置）；
///       -3 dist_count 非 0/4/5/8/12/14；-99 OpenCV 异常。
/// 调用链示例：
///   double rvec[3] = {0}, tvec[3] = {0};
///   int rc = Image2DAlg_SolvePnP(obj3N, img_pts, n, kmat, dist, 5, rvec, tvec);
///   if (rc == 0) { /* rvec 旋转向量（Rodrigues），tvec 世界系 -> 相机系平移 */ }
///   // 两个定长出参数组由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_SolvePnP(const double* object_points,  /* 3N */
                                          const Image2DAlg_Point2f* image_points,
                                          int count, const double camera_matrix[9],
                                          const double* dist_coeffs, int dist_count,
                                          double rvec[3], double tvec[3]);

// ---------------- 滤波扩展（2.3.0 新增） ----------------
// 注：中值/双边/高斯已由 Image2DAlg_Blur 的 method 0/1/2 覆盖（含 4ch 双边
// 内部拆 BGR 保 alpha），本节只补 Blur 未覆盖的导数类、自定义核滤波与非局部
// 均值降噪（NLMeans 块匹配加权去噪，语义不同于局部滤波），避免同一语义
// 多入口漂移。

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.laplacian","name":"Laplacian 边缘增强","group":"2D 图像","category":"处理","description":"Laplacian 二阶导边缘/纹理增强：输出 |响应| 灰度图（边缘亮、平坦黑）。与 Sobel（一阶导幅值）互补——对孤立点/细线更敏感、对噪声也更敏感，强噪声输入先接 blur；8U/16U 输入 CV_16S 中间取绝对值×scale 饱和回原深度（负响应折叠为正，工业边缘增强常用口径），浮点输入同深度保符号；ksize 1/3/5/7"},
//   "method": "Image2DAlg_Laplacian",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"ksize","label":"核边长","type":"int","default":3,"min":1,"max":7,"description":"核边长（1/3/5/7，其余报参数错）"},
//     {"name":"scale","label":"响应缩放","type":"number","default":1.0,"min":0.001,"max":1000,"description":"响应缩放系数（1 = 原始值；弱边缘可放大，强噪声场景可衰减）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// Laplacian 算子（二阶导：边缘/纹理增强）。
/// [in]  ksize   核边长（1/3/5/7，奇数；其余 -> -3）
/// [in]  scale   结果缩放系数（>0；1 = 原始值）
/// [out] out     同 MedianBlur 容器约定：malloc 新紧排缓冲（width/height/channels
///               同输入），用 Image2DAlg_FreeImage 释放；返回非 0 时 out->data
///               保持调用方内容未写。深度规则：浮点输入 -> 同深度（保留
///               符号）；8U/16U 输入 -> CV_16S 中间结果取绝对值 × scale 后
///               饱和回原深度（负响应折叠为正，工业边缘增强常用口径）
/// 返回：0 成功；-1 空指针；-3 ksize 非法/scale <= 0/容器不匹配（含通道数非 1/3/4）；
///       -4 内存不足；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Laplacian(const Image2DAlg_Image* in, int ksize,
                                           double scale, Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.filter2d","name":"自定义卷积核滤波","group":"2D 图像","category":"处理","description":"filter2D 任意线性滤波（k×k 行主序卷积核，锚点=核中心）：锐化核 0,-1,0,-1,5,-1,0,-1,0、高斯平滑核（须预归一化 ÷16）0.0625,0.125,0.0625,0.125,0.25,0.125,0.0625,0.125,0.0625——未归一化核会把亮度整体放大至饱和；默认恒等核（原图直通）。8U/16U 输入 CV_16S 中间取绝对值饱和回原深度，浮点输入同深度保符号；ksize 1~51 奇数，kernel 值个数须 = ksize×ksize"},
//   "method": "Image2DAlg_Filter2D",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"kernel","label":"卷积核","type":"text","default":"0,0,0,0,1,0,0,0,0","description":"ksize×ksize 个逗号分隔数值，行主序（锚点=核中心）；3×3 即 9 值"},
//     {"name":"ksize","label":"核边长","type":"int","default":3,"min":1,"max":51,"description":"核边长（奇数 1~51，偶数报参数错）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 自定义卷积核（filter2D：任意线性滤波，锐化/模板匹配核/边缘核）。
/// [in]  kernel   float 数组，ksize*ksize 个元素行主序（锚点 = 核中心）
/// [in]  ksize    核边长（奇数，1~51；核元素全 0 也合法——输出全 0 图）
/// [out] out      同 MedianBlur 容器约定：malloc 新紧排缓冲（width/height/channels
///                同输入），用 Image2DAlg_FreeImage 释放；返回非 0 时 out->data
///                保持调用方内容未写。深度规则：8U/16U 输入 -> CV_16S
///                中间结果取绝对值后饱和回原深度；浮点输入 -> 同深度（保留符号）
/// 返回：0 成功；-1 空指针；-3 ksize 非法（<1、>51、偶数）/kernel 为 NULL/
///       容器不匹配（含通道数非 1/3/4）；-4 内存不足；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_Filter2D(const Image2DAlg_Image* in,
                                          const float* kernel, int ksize,
                                          Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.denoise_nlmeans","name":"非局部均值降噪","group":"2D 图像","category":"处理","description":"NLMeans 非局部均值降噪：搜索窗内找相似块加权平均去高斯白噪声，孤立噪声点权重趋 0、结构块权重高——保细节优于局部滤波（1/3ch 分别走 fastNlMeansDenoising/Colored，4ch 拆 BGR 后回贴 alpha）；h 越大去噪越强、细节损失越多；search_window 越大越慢"},
//   "method": "Image2DAlg_DenoiseNLMeans",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"h","label":"亮度强度","type":"number","default":3.0,"min":0.1,"max":100,"description":"亮度分量滤波强度（常用 3~10；大 = 去噪强但细节损失多）"},
//     {"name":"h_color","label":"彩色强度","type":"number","default":3.0,"min":0.1,"max":100,"description":"彩色分量强度（仅 3/4 通道生效，通常 = h）"},
//     {"name":"template_window","label":"模板窗","type":"int","default":7,"min":3,"max":15,"description":"模板窗边长（奇数；偶数/过小自动补奇，下限 3）"},
//     {"name":"search_window","label":"搜索窗","type":"int","default":21,"min":5,"max":51,"description":"搜索窗边长（奇数；须 > 模板窗，偶数自动补奇；性能随其线性下降）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 非局部均值降噪（NLMeans：cv::fastNlMeansDenoising / fastNlMeansDenoisingColored，
/// 块匹配加权平均去高斯白噪声，保细节优于局部滤波——与 Blur 双边互补的另一条
/// 降噪路径，Blur 未覆盖此语义故单设入口）。
/// [in]  in              输入图（1 灰度 / 3 BGR / 4 BGRA；其余 -> -3）
/// [in]  h               亮度分量滤波强度（>0；常用 3~10：大 = 去噪强但细节损失
///                       多，小 = 保细节但有残留噪声；建议默认 3）
/// [in]  h_color         彩色分量强度（>0；仅 3/4 通道生效——内部转 CIELAB 后
///                       L 分量用 h、AB 分量用 h_color；默认取 h_color = h）
/// [in]  template_window 模板窗边长（块尺寸；奇数，偶数/过小自动补奇下限 3，
///                       默认建议 7）
/// [in]  search_window   搜索窗边长（取相似块的搜索范围；奇数，偶数自动补奇；
///                       调用值须 > template_window，补奇后仍保证严格大于；
///                       默认建议 21，性能随其线性下降）
/// [out] out             同 MedianBlur 容器约定：malloc 新紧排缓冲（width/height/
///                       channels 同输入），用 Image2DAlg_FreeImage 释放；返回
///                       非 0 时 out->data 保持调用方内容未写。路由规则：
///                       1 通道 -> fastNlMeansDenoising；3 通道 ->
///                       fastNlMeansDenoisingColored；4 通道 BGRA 内部拆 BGR 走
///                       Colored 后回贴原 alpha（同 Blur 4ch 双边先例）。
///                       输入容器恒 8U 紧排（data 为 unsigned char*，全模块统一
///                       口径；cv photo 模块 NLMeans 支持 CV_8U/CV_16U，32F 不适用）
/// 返回：0 成功；-1 空指针/空图（in/out 为 NULL、data 为空、宽高 <= 0）；
///       -3 h <= 0、h_color <= 0、search_window <= template_window 或容器不匹配
///       （通道非 1/3/4）；-4 内存不足；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_DenoiseNLMeans(const Image2DAlg_Image* in,
                                                double h, double h_color,
                                                int template_window, int search_window,
                                                Image2DAlg_Image* out);

// ---------------- 2.4.0 批次：距离变换 / 泛洪填充 / 重映射 / 极坐标 / Hausdorff / 批量圆拟合 ----------------

/// 距离变换（cv::distanceTransform 透传）：每个前景像素的值 = 到最近背景
/// 像素的距离（背景 0）——骨架提取、自适应腐蚀半径、焊球内切圆半径估计。
/// [in]  in             8U 单通道二值图（非 0 视为前景；其余深度/通道 -> -3）
/// [in]  distance_type  1 = DIST_L1（快）/ 2 = DIST_L2（欧氏，精确）/ 3 = DIST_C
///                      （棋盘距离；其他 -> -3）
/// [in]  mask_size      3 / 5 = 近似掩膜（5 仅 L2 更准）；0 = DIST_MASK_PRECISE
///                      （精确欧氏算法，仅 L2 支持）。distance_type 非 L2 时
///                      必须为 3（否则 -3）
/// [in]  dst_type       输出深度：5 = CV_32F（浮点距离，推荐）/ 0 = CV_8U
///                      （整型距离，仅 L1 近似组合受 cv 支持）。mask_size = 0
///                      时必须 5（否则 -3）
/// [out] out            距离图：width/height 同输入、1 通道、data 为 dst_type
///                      深度的紧排缓冲（CV_32F 时按 float 位流解读），用
///                      Image2DAlg_FreeImage 释放
/// 返回：0 成功；-1 空指针/空图；-3 参数/组合非法（distance_type、mask_size、
///       dst_type 取值或与 distance_type 的搭配不支持）；-4 内存不足；
///       -99 OpenCV 异常。
/// 暂未节点化（后续按需，见 coverage matrix §五）。
IMAGE2DALG_EXPORT int Image2DAlg_DistanceTransform(const Image2DAlg_Image* in, int distance_type,
                                                   int mask_size, int dst_type,
                                                   Image2DAlg_Image* out);

/// 泛洪填充（cv::floodFill 透传）：从种子点出发，把与当前像素差在
/// [lo_diff, up_diff] 容差内的连通同色区域重绘为 new_val——二值图孔洞封闭
/// /区域填充的经典入口。
/// [in]  in               仅支持 8U 单通道（其余 -> -3；cv::floodFill 的多通道
///                        差值语义在工业孔洞封闭场景无稳定口径，不开放）
/// [in]  seed_x/seed_y    种子点（像素坐标；越界 -> -3）
/// [in]  new_val          重绘值（任意值合法，不做校验）
/// [in]  lo_diff/up_diff  允许差下/上限（任意值合法，可为负/0）
/// [out] out              填充后的图（width/height/channels 同输入，malloc 新
///                        紧排缓冲，用 Image2DAlg_FreeImage 释放）
/// [out] out_rect         被填充区域包围盒 [x, y, w, h]（cv::Rect 口径；可为
///                        NULL 不接收）
/// [out] out_filled       重绘像素个数（必填，NULL -> -1）
/// 输入不被修改（内部拷贝工作副本后就地填充）。
/// 返回：0 成功；-1 空指针/空图（含 out_filled）；-2 填充失败（底层返回 -1）；
///       -3 非 1 通道/种子越界；-4 内存不足（输出图 malloc 失败——此时 out 的
///       width/height/channels 已回填、data 仍为 NULL，用 FreeImage 释放安全）；
///       -99 OpenCV 异常。
/// 暂未节点化（后续按需，见 coverage matrix §五）。
/// 调用链示例：
///   Image2DAlg_Image filled = {0};
///   int rect[4] = {0};  int nfill = 0;
///   int rc = Image2DAlg_FloodFill(&bin, 100, 120, 255.0, 2.0, 2.0,
///                                &filled, rect, &nfill);
///   if (rc == 0) { /* rect = {x,y,w,h} 填充区包围盒；nfill 为填充像素数 */ }
///   Image2DAlg_FreeImage(&filled);   // -4 时 data 为 NULL，释放安全；rect/nfill 已写
IMAGE2DALG_EXPORT int Image2DAlg_FloodFill(const Image2DAlg_Image* in, int seed_x, int seed_y,
                                           double new_val, double lo_diff, double up_diff,
                                           Image2DAlg_Image* out, int out_rect[4], int* out_filled);

/// 任意重映射（cv::remap 透传）：out(x, y) = in(map1(x, y), map2(x, y))——
/// 标定畸变校正（initUndistortRectifyMap 输出直接喂入）、自定义几何变换的
/// 通用底座。
/// [in]  in             输入图（1/3/4 通道）
/// [in]  map1/map2      每像素源坐标 X/Y 图。契约：channels == 1 且 data 为
///                      CV_32F 位流（w*h 个连续 float，缓冲长度 w*h*4 字节，
///                      由调用方保证）——内部按 (h, w, CV_32F) 零拷贝视图
///                      解读，不能经 Wrap 当 8U 读；channels 仅作契约校验
/// [in]  interpolation  0 = INTER_NEAREST / 1 = INTER_LINEAR / 2 = INTER_CUBIC
///                      （其他 -> -3；与 cv 枚举同值直传）
/// [out] out            尺寸与通道数同输入（malloc 新紧排缓冲，用
///                      Image2DAlg_FreeImage 释放；-4 时 data 为 NULL）
/// in/map1/map2 宽高必须一致（否则 -3）。
/// 返回：0 成功；-1 空指针/空图（in/map1/map2/out 任一为 NULL 或空容器）；
///       -3 宽高不一致 / interpolation 非法 / map 契约不符（channels != 1）；
///       -4 内存不足；-99 OpenCV 异常。
/// 暂未节点化（后续按需，见 coverage matrix §五）。
/// 调用链示例：
///   Image2DAlg_Image dst = {0};
///   int rc = Image2DAlg_Remap(&src, &map1, &map2, 1, &dst);
///   if (rc == 0) { /* dst 为重映射结果（与 src 同尺寸同通道） */ }
///   Image2DAlg_FreeImage(&dst);   // -4 时 data 为 NULL，释放安全
IMAGE2DALG_EXPORT int Image2DAlg_Remap(const Image2DAlg_Image* in, const Image2DAlg_Image* map1,
                                       const Image2DAlg_Image* map2, int interpolation,
                                       Image2DAlg_Image* out);

/// 极坐标展开（cv::warpPolar 透传）：以圆心为中心、max_radius 为最大半径的
/// 圆形区域展开为 dsize_w×dsize_h 矩形图——环形工件（点阵 COB/圆形基板）
/// 检测展开：圆上等角度缺陷在展开图中等间距分布，便于条带式检测。
/// [in]  dsize_w/dsize_h  输出宽/高（均须 > 0，否则 -3）
/// [in]  center_x/center_y  展开圆心（像素坐标；不做越界校验，cv 允许圆心在图外）
/// [in]  max_radius      最大展开半径（须 > 0，否则 -3）
/// [in]  flags           0 = WARP_POLAR_LINEAR（直角极坐标条带）/
///                       1 = WARP_POLAR_LOG（对数极坐标，径向尺度不变；
///                       其他 -> -3）
/// [out] out             dsize_w×dsize_h，通道数同输入（malloc 新紧排缓冲）
/// 返回：0 成功；-1 空指针/空图；-3 flags/dsize/max_radius 非法；-4 内存不足；
///       -99 OpenCV 异常。
/// 暂未节点化（后续按需，见 coverage matrix §五）。
IMAGE2DALG_EXPORT int Image2DAlg_WarpPolar(const Image2DAlg_Image* in, int dsize_w, int dsize_h,
                                           double center_x, double center_y, double max_radius,
                                           int flags, Image2DAlg_Image* out);

/// 双轮廓 Hausdorff 距离（2D 双向最大-最小距离，暴力 O(n·m)）：
/// max(max_a min_b ||a-b||, max_b min_a ||b-a||)——实测轮廓 vs 理论轮廓的
/// 形状偏差量化（轮廓度评估的直接口径，matchShapes 的 Hu 矩之外的数值解）。
/// [in]  xy_a/xy_b     扁平点数组 [x0,y0,x1,y1,...]（同 FitCircleEx 风格；
///                     长度 count*2 个 float 由调用方保证）
/// [in]  count_a/count_b  各自点数（均 >= 1，否则 -3）
/// [out] out_distance  双向 Hausdorff 距离（像素；必填，NULL -> -1）
/// 返回：0 成功；-1 空指针；-3 点数 < 1；-99 OpenCV 异常。
/// 暂未节点化（后续按需，见 coverage matrix §五）。
IMAGE2DALG_EXPORT int Image2DAlg_ContourHausdorff(const float* xy_a, int count_a,
                                                  const float* xy_b, int count_b,
                                                  double* out_distance);

/// 批量圆拟合（焊盘阵列/孔阵列一次完成）：group_count 个独立点集逐组拟合，
/// 组间互不影响；单组语义同 FitCircleRobust（threshold > 0，RANSAC 抗外点）/
/// FitCircleEx（threshold <= 0，最小二乘）。
/// [in]  xy             全部点扁平数组 [x0,y0,x1,y1,...]（按组顺序拼接；覆盖
///                      group_offsets 末值个点，长度由调用方保证）
/// [in]  group_offsets  长度 group_count+1 的前缀偏移数组：组 k 的点 =
///                      xy[group_offsets[k]*2 .. group_offsets[k+1]*2)；
///                      要求 group_offsets[0] == 0、单调不减（否则 -3）；末值 =
///                      总点数由调用方保证（本接口无总点数入参，越界无从校验）
/// [in]  group_count    组数（<= 0 -> -3）
/// [in]  threshold      RANSAC 内点阈值（像素）：> 0 逐组走抗外点拟合，
///                      <= 0 逐组走纯最小二乘
/// [in]  seed           RANSAC 随机种子（固定可复现）
/// [in]  max_iters      RANSAC 迭代上限（< 1 按 1000）
/// [out] out_fits       每组拟合结果 {cx, cy, r, rms}（单位像素，rms 为点到圆
///                      周残差 RMS）；调用方预分配 group_count 个元素，本函数不
///                      malloc；无效组各字段显式置 0
/// [out] out_valid      每组有效性 1/0（点数 < 3 或拟合失败 = 0）；调用方预分配
///                      group_count 个元素，本函数不 malloc
/// 失败状态：-1/-3 时 out_fits 与 out_valid 均不被写（保持调用方原值）；返回 0 时
///       两块缓冲整组写满（无效组亦显式清零/置 0），无残留旧值。
/// 返回：0 成功（模块统一口径；成功组数 = out_valid 中 1 的个数，
///       不承载在返回值上）；-1 空指针；-3 group_count <= 0
///       或 group_offsets 非法（非 0 起/不单调/末值超界）；-99 OpenCV 异常。
/// 暂未节点化（后续按需，见 coverage matrix §五）。
/// 调用链示例：
///   const int G = 3;
///   int off[4] = {0, 40, 90, 140};        // 0 起、单调递增、末值 = 总点数
///   Image2DAlg_CircleFit fits[3];
///   unsigned char valid[3] = {0};
///   int rc = Image2DAlg_FitCircleBatch(xy, off, G, 2.0, fits, valid, 1234u, 200);
///   if (rc == 0) {
///       for (int g = 0; g < G; ++g) if (valid[g]) { /* fits[g].cx/cy/r/rms */ }
///   }
///   // 两组出参由调用方按 group_count 预分配，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_FitCircleBatch(const float* xy, const int* group_offsets,
                                                int group_count, double threshold,
                                                Image2DAlg_CircleFit* out_fits,
                                                unsigned char* out_valid,
                                                unsigned int seed, int max_iters);

// ---------------- 2.5.0 批次：批量相位配准 / 偏移重采样 / 掩膜复核 / 拼接融合 / 模板复合对位 ----------------

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.phase_correlate_batch","name":"批量局部相位配准","group":"2D 图像","category":"处理","description":"批量局部相位配准（相位相关平移的瓦片版）：两图按统一网格切 tile_w×tile_h 瓦片逐瓦片相位配准（灰度+CV_32F+默认窗），检测晶圆/面板大图的局部错位分布；瓦片行主序 index=r*cols+c、起点 (c*tile_w, r*tile_h)，网格整除向下取整、余数边缘条带裁掉；逐瓦片 dx/dy/峰值响应（4 位小数，最多列前 8 组）并入节点消息，低响应瓦片未过滤需自行取舍；tile 需 >=16 且不超图尺寸，两图尺寸/通道须一致"},
//   "method": "Image2DAlg_PhaseCorrelateBatch",
//   "inputs": [
//     {"name":"参考图","type":"image"},
//     {"name":"待配图","type":"image"}
//   ],
//   "params": [
//     {"name":"tile_w","label":"瓦片宽(px)","type":"number","default":64,"min":16,"max":100000,"description":"瓦片宽（像素；>=16 且 <= 图宽，否则参数非法）"},
//     {"name":"tile_h","label":"瓦片高(px)","type":"number","default":64,"min":16,"max":100000,"description":"瓦片高（像素；>=16 且 <= 图高，否则参数非法）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 批量局部相位配准（大图局部错位检测）：两图按统一网格切 tile_w×tile_h 瓦片，
/// 逐瓦片相位配准（口径同 Image2DAlg_PhaseCorrelate：灰度 + CV_32F + 默认窗），
/// 每次瓦片 (dx,dy) 各异——晶圆/面板大图的局部错位分布检测。
/// [in]  ref/moved      两张图（同尺寸同通道，否则 -3；彩色先转灰度）
/// [in]  tile_w/tile_h  瓦片尺寸（>= 16 且 <= 图宽/高，否则 -3）。网格 cols =
///                      width/tile_w、rows = height/tile_h（整除向下取整，余数
///                      边缘条带裁掉不参与）；tile 索引行主序 index = r*cols + c，
///                      瓦片起点 (c*tile_w, r*tile_h)
/// [out] out_dx/out_dy/out_response  各 tile_count 个 double 的调用方预分配数组
///                      （任一 NULL -> -1）：逐瓦片平移量与峰值响应 [0,1]；
///                      response 低的瓦片原样输出，由调用方自行过滤
/// [out] out_count      两段式容量契约（必填，NULL -> -1）：传入 = 三个输出数组
///                      各自的容量；tile_count = cols*rows > 容量 -> -3 且
///                      *out_count = tile_count（扩容后重调）；成功 *out_count =
///                      tile_count
/// 返回：0 成功；-1 空指针/空图；-3 tile 参数非法 / 两图尺寸通道不符 / 容量不足；
///       -99 OpenCV 异常。
/// 调用链示例：
///   const int CAP = 64;
///   double dx[CAP], dy[CAP], resp[CAP];
///   int ncap = CAP;                     // 入参 = 容量；出参 = 实际 tile 数
///   int rc = Image2DAlg_PhaseCorrelateBatch(&g1, &g2, 128, 128,
///                                           dx, dy, resp, &ncap);
///   if (rc == 0) {
///       for (int i = 0; i < ncap; ++i) { /* 第 i tile 的 dx/dy/resp */ }
///   } else if (rc == -3 && ncap > CAP) {
///       // 容量不足：ncap 已回填为所需 tile 数，扩容后重调本函数
///   }
///   // 三个数组由调用方预分配，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_PhaseCorrelateBatch(const Image2DAlg_Image* ref,
                                                     const Image2DAlg_Image* moved,
                                                     int tile_w, int tile_h,
                                                     double* out_dx, double* out_dy,
                                                     double* out_response, int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.offset_remap","name":"偏移重采样","group":"2D 图像","category":"处理","description":"偏移重采样（对位后内容回正）：dst(x,y)=src(x−dx, y−dy)——把\"内容平移了 (dx,dy)\"的图搬回原位，对位节点输出 (dx,dy) 后接本节点内容回到参考帧坐标；越界区域补 0；interpolation 0=最近邻（掩膜/二值图，避免插值产生非 0/255 的灰度过渡）/1=双线性（灰度/连续图）；dx/dy 亚像素合法；输出与输入同尺寸同通道"},
//   "method": "Image2DAlg_OffsetRemap",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"dx","label":"X 平移(px)","type":"number","default":0,"min":-100000,"max":100000,"description":"X 平移量（像素，亚像素合法；通常取对位节点输出的 dx）"},
//     {"name":"dy","label":"Y 平移(px)","type":"number","default":0,"min":-100000,"max":100000,"description":"Y 平移量（像素，亚像素合法；通常取对位节点输出的 dy）"},
//     {"name":"interpolation","label":"插值方式","type":"int","default":1,"min":0,"max":1,"description":"0=最近邻（掩膜/二值图）/ 1=双线性（灰度/连续图；其他值参数非法）"}
//   ],
//   "outputs": [
//     {"name":"校正后图像","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 偏移重采样（对位后内容回正）：dst(x, y) = src(x−dx, y−dy)——把"内容平移了
/// (dx,dy)"的图搬回原位（对位流水线：对位输出 (dx,dy) 后按本口径重采样，内容
/// 回到参考帧坐标）；越界区域补 0（BORDER_CONSTANT）。
/// [in]  in             输入图（1/3/4 通道；输出与输入同尺寸同通道）
/// [in]  dx/dy          平移量（像素，亚像素合法——插值口径见 interpolation）
/// [in]  interpolation  0 = INTER_NEAREST（掩膜/二值图，避免插值产生非 0/255 的
///                      灰度过渡）/ 1 = INTER_LINEAR（灰度/连续图；其他 -> -3）
/// [out] out            同尺寸同通道（malloc 新紧排缓冲，用 Image2DAlg_FreeImage
///                      释放）
/// 返回：0 成功；-1 空指针/空图；-3 interpolation 非法；-4 内存不足；
///       -99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_OffsetRemap(const Image2DAlg_Image* in, double dx, double dy,
                                             int interpolation, Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.mask_shift_recheck","name":"掩膜平移复核","group":"2D 图像","category":"处理","description":"掩膜平移复核（缺陷确认/新增/消失统计）：golden 掩膜按对位输出 (dx,dy) 平移采样（最近邻，掩膜不做亚像素插值）后与当前掩膜逐像素比对——matched=缺陷在预期偏移处复现（确认）、new=新增缺陷（golden 没有、current 新出现）、missed=消失缺陷；new>0 = 出现 golden 没有的新增缺陷，建议下游按 new>0 判 NG；掩膜须 8U 单通道语义（非 0 = 前景）且两帧同尺寸；三类计数与 dx/dy 回显并入节点消息"},
//   "method": "Image2DAlg_MaskShiftRecheck",
//   "inputs": [
//     {"name":"golden掩膜","type":"image"},
//     {"name":"当前掩膜","type":"image"}
//   ],
//   "params": [
//     {"name":"dx","label":"X 平移(px)","type":"number","default":0,"min":-100000,"max":100000,"description":"X 平移量（像素；来自对位结果，符号语义 = golden 内容相对 current 平移 (dx,dy)）"},
//     {"name":"dy","label":"Y 平移(px)","type":"number","default":0,"min":-100000,"max":100000,"description":"Y 平移量（像素；来自对位结果，符号语义 = golden 内容相对 current 平移 (dx,dy)）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 掩膜平移复核（缺陷确认/新增/消失统计）：golden 掩膜的缺陷点 q 在 current 帧
/// 出现在 q+(dx,dy)——先把 golden 掩膜平移采样 shifted(x, y) = golden(x−dx,
/// y−dy)（最近邻，掩膜不做亚像素插值），再与 current 逐像素比对：
///   out_matched = shifted≠0 且 current≠0（缺陷在预期偏移处复现——确认）
///   out_new     = shifted==0 且 current≠0（golden 没有、current 新出现——新增）
///   out_missed  = shifted≠0 且 current==0（golden 有、current 没有——消失）
/// 与对位输出配套：dx/dy 来自对位结果（PhaseCorrelate/ORBAlign/ECCAlign 等），
/// 符号语义 = golden 内容相对 current 平移 (dx,dy)。
/// [in]  golden_mask/current_mask  两帧掩膜（均须 8U 单通道且同尺寸，否则 -3；
///                      非 0 像素视为缺陷前景）
/// [out] out_matched/out_new/out_missed  三类像素计数（必填，任一 NULL -> -1）
/// 返回：0 成功；-1 空指针/空图；-3 非 8U 单通道/尺寸不一致；-99 OpenCV 异常。
/// 调用链示例：
///   int matched = 0, fresh = 0, missed = 0;
///   int rc = Image2DAlg_MaskShiftRecheck(&golden_mask, &current_mask, dx, dy,
///                                        &matched, &fresh, &missed);
///   if (rc == 0) { /* 三类像素计数：确认 / 新增 / 消失 */ }
///   // 三个标量出参由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_MaskShiftRecheck(const Image2DAlg_Image* golden_mask,
                                                  const Image2DAlg_Image* current_mask,
                                                  double dx, double dy,
                                                  int* out_matched, int* out_new,
                                                  int* out_missed);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.stitch_blend","name":"两图拼接融合","group":"2D 图像","category":"处理","description":"两图拼接融合（拼接 merge）：next 的内容相对 base 平移了 (dx,dy)，next 的 (0,0) 放置在 base 坐标系 (floor(dx),floor(dy)) 处——与相位相关平移节点的输出直接配套（亚像素精拼先接偏移重采样预对齐再拼）；画布 = 两图矩形并集的包围盒，重叠区沿 X 方向线性渐变融合（起点列全 base、渐变到 next 侧），非重叠区直接拷贝来源图，空隙为 0；origin（base 原点在画布中的位置）与画布尺寸并入节点消息，供下游坐标换算"},
//   "method": "Image2DAlg_StitchBlend",
//   "inputs": [
//     {"name":"基准图","type":"image"},
//     {"name":"拼接图","type":"image"}
//   ],
//   "params": [
//     {"name":"dx","label":"X 平移(px)","type":"number","default":0,"min":-100000,"max":100000,"description":"next 相对 base 的 X 平移量（像素；floor 取整后整数拼接，通常取 PhaseCorrelate(base,next) 的 dx）"},
//     {"name":"dy","label":"Y 平移(px)","type":"number","default":0,"min":-100000,"max":100000,"description":"next 相对 base 的 Y 平移量（像素；floor 取整后整数拼接，通常取 PhaseCorrelate(base,next) 的 dy）"}
//   ],
//   "outputs": [
//     {"name":"拼接画布","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 两图拼接融合（拼接 merge）：next 的内容相对 base 平移了 (dx,dy)——next 的
/// (0,0) 放置在 base 坐标系的 (floor(dx), floor(dy)) 处（与 PhaseCorrelate(base,
/// next) 输出直接配套）。dx/dy 按 floor 取整后整数平移拼接（亚像素精拼先走
/// OffsetRemap 预对齐再拼）。画布 = base 矩形 [0,w_b)×[0,h_b) ∪ next 矩形
/// [fx,fx+w_n)×[fy,fy+h_n) 的包围盒（fx=(int)floor(dx), fy=(int)floor(dy)）。
/// 融合规则：两图重叠区内沿 X 方向线性渐变——重叠列区间 [x0,x1)（x0 = 重叠
/// 起点列，x1 = 重叠终点边界），weight_base(x) = (x1−x)/(x1−x0)，dst =
/// base·w + next·(1−w)（逐像素按通道混合：起点列 w=1 全 base，沿 X 渐变到
/// next 侧；重叠宽 1 像素时 w=0.5）；非重叠区直接拷贝来源图；矩形
/// 不相交 = 直接放置（画布空隙为 0）。
/// [in]  base/next      两张同通道图（通道数不一致 -> -3；尺寸可不同）
/// [in]  dx/dy          next 相对 base 的平移量（像素；floor 取整后整数拼接）
/// [out] out_origin_x/out_origin_y  base 的 (0,0) 在输出画布中的位置（像素；
///                      必填，任一 NULL -> -1）；负值表示 base 的左上部分被画布
///                      边界裁掉；调用方栈上标量，本函数不 malloc
/// [out] out            画布（malloc 新紧排缓冲，用 Image2DAlg_FreeImage 释放；
///                      通道数同输入；画布尺寸按输入动态确定，调用方读
///                      out->width/height 使用）
/// 返回：0 成功；-1 空指针/空图；-3 通道数不一致；-4 画布内存不足；-99 OpenCV 异常。
/// 失败状态：-1/-3 时 out_origin_x/out_origin_y 与 out 均不被写；-4（画布 malloc
///       失败）时两个原点已写入、out 的 width/height/channels 已回填但 out->data
///       为 NULL（用 Image2DAlg_FreeImage 释放安全）——按返回码整体判失败，勿用
///       这张半成品画布。
/// 调用链示例：
///   int ox = 0, oy = 0;
///   Image2DAlg_Image canvas = {0};
///   int rc = Image2DAlg_StitchBlend(&base, &next, 100.0, 40.0, &ox, &oy, &canvas);
///   if (rc == 0) {
///       // next 原点落在画布 (ox,oy)：next(x,y) 对应 canvas(x+ox, y+oy)
///   }
///   Image2DAlg_FreeImage(&canvas);   // -4 时 data 为 NULL，释放安全；原点多已写入
IMAGE2DALG_EXPORT int Image2DAlg_StitchBlend(const Image2DAlg_Image* base,
                                             const Image2DAlg_Image* next,
                                             double dx, double dy,
                                             int* out_origin_x, int* out_origin_y,
                                             Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.template_affine_align","name":"模板复合仿射对位","group":"2D 图像","category":"处理","description":"模板复合仿射对位（golden EB align / scan area align 二合一）：金样模板对位三步复合——模板匹配粗对位（多尺度×多角度 TM_CCOEFF_NORMED，步进 0.05，抗重复图案；lo==hi 只算单尺度/单角度）→ golden warp 到 current 帧 → ORB+RANSAC 精修，合成 golden→current 的 2x3 仿射（行主序，与 ORB 对位/估计变换同向）；矩阵 m=[...]、tx/ty（下游最常用平移量）、RANSAC 内点数（>=10 可靠）、粗对位得分并入节点消息；贴回当前图用仿射变换节点抄入 m；粗对位无有效落点/精修匹配不足报错（平坦图属正常失败，可调宽区间重试）"},
//   "method": "Image2DAlg_TemplateAffineAlign",
//   "inputs": [
//     {"name":"金样模板","type":"image"},
//     {"name":"当前图","type":"image"}
//   ],
//   "params": [
//     {"name":"rough_scale_lo","label":"粗对位尺度下限","type":"number","default":1.0,"min":0.01,"max":100,"description":"粗对位尺度区间下限（0 < lo <= hi；lo==hi = 只算单尺度）"},
//     {"name":"rough_scale_hi","label":"粗对位尺度上限","type":"number","default":1.0,"min":0.01,"max":100,"description":"粗对位尺度区间上限（0 < lo <= hi；lo==hi = 只算单尺度；区间非退化时步进 0.05）"},
//     {"name":"rough_angle_lo","label":"粗对位角度下限(度)","type":"number","default":0,"min":-360,"max":360,"description":"粗对位角度区间下限（度，lo <= hi；lo==hi = 只算单角度）"},
//     {"name":"rough_angle_hi","label":"粗对位角度上限(度)","type":"number","default":0,"min":-360,"max":360,"description":"粗对位角度区间上限（度，lo <= hi；lo==hi = 只算单角度；区间非退化时步进 0.05）"},
//     {"name":"n_features","label":"ORB特征点上限","type":"number","default":500,"min":100,"max":10000,"description":"ORB 特征点上限（>= 100，给足特征量）"},
//     {"name":"ratio","label":"Lowe比率系数","type":"number","default":0.8,"min":0.01,"max":1,"description":"Lowe 比率测试系数（(0,1]；越小匹配越严格）"},
//     {"name":"ransac_threshold","label":"RANSAC阈值(px)","type":"number","default":3.0,"min":0.01,"max":1000,"description":"RANSAC 重投影阈值（像素，> 0）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 模板复合仿射对位（golden EB align / scan area align 二合一）：金样模板对位，
/// 模板匹配粗对位（抗重复图案，限定搜索范围）+ ORB 精修三步复合，输出
/// golden→current 的 2x3 仿射（行主序，与 ORBAlign/EstimateAffinePartial 同向：
/// 图1 点 → 图2 点，可直接接 WarpAffine）。实现配方：
///   1. 粗对位：多尺度×多角度模板匹配（口径同 MatchTemplateEx，TM_CCOEFF_NORMED；
///      步进 = 区间非退化时 0.05 / 退化区间（lo==hi）只算单尺度/单角度），得
///      (cx, cy, scale, angle, score)——cx/cy 为 golden 中心在 current 上的落点；
///      旋转外接画布超出 current 尺寸的角度跳过（模板与 current 尺寸接近时
///      大角度必然越界，属正常搜索边界而非失败；全尺度全角度无效 -> -2）；
///   2. 粗变换：M_rough = T(cx,cy)·R(angle)·S(scale)·T(−golden 中心)，把 golden
///      warpAffine 到 current 帧（尺寸 = current，INTER_LINEAR，越界补 0）；
///   3. 精修：对 (warpedGolden, current) 做 ORB 匹配 + RANSAC 仿射估计（内部
///      口径同 ORBAlign），得残差 m_local（warpedGolden → current）；
///   合成：M_total = M_local ∘ M_rough（A = A_l·A_r，b = A_l·b_r + b_l）写入 m[6]。
/// [in]  golden/current      金样模板图与当前图（彩色先转灰度）
/// [in]  rough_scale_lo/hi   粗对位尺度区间（0 < lo <= hi，否则 -3；lo==hi 允许
///                           = 只算单尺度）
/// [in]  rough_angle_lo/hi   粗对位角度区间（度，lo <= hi，否则 -3；lo==hi 允许
///                           = 只算单角度）
/// [in]  n_features    ORB 特征点上限（>= 100，否则 -3——给足特征量）
/// [in]  ratio         Lowe 比率测试系数（(0,1]，否则 -3）
/// [in]  ransac_reproj_threshold  RANSAC 重投影阈值（像素，> 0，否则 -3）
/// [out] m             2x3 行主序 golden→current（必填，NULL -> -1）
/// [out] out_inliers   精修 RANSAC 内点数（仿射质量指标：>= 10 视为可靠；必填）
/// [out] out_rough_score  粗对位得分（TM_CCOEFF_NORMED，越大越好；必填）
/// 返回：0 成功；-1 空指针/空图；-2 粗对位失败（模板全尺度越界/得分无效）或
///       精修匹配不足（< 3 对/内点 < 8——小样本仿射解不可信）或求解失败
///       ——平坦图属正常失败；-3 参数越界；-99 OpenCV 异常。
/// 调用链示例：
///   double m[6] = {1,0,0, 0,1,0};       // 失败时保持此初值
///   int ni = 0;  double rough = 0;
///   int rc = Image2DAlg_TemplateAffineAlign(&golden, &cur, 0.95, 1.05, -5.0, 5.0,
///                                           500, 0.7, 3.0, m, &ni, &rough);
///   if (rc == 0) {
///       Image2DAlg_Image aligned = {0};
///       int rc2 = Image2DAlg_WarpAffine(&golden, m, cur.width, cur.height, 1, &aligned);
///       if (rc2 == 0) Image2DAlg_FreeImage(&aligned);   // golden 落入 current 帧
///   }
///   // m 为定长数组、ni/rough 为标量，均由调用方持有，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_TemplateAffineAlign(const Image2DAlg_Image* golden,
                                                     const Image2DAlg_Image* current,
                                                     double rough_scale_lo, double rough_scale_hi,
                                                     double rough_angle_lo, double rough_angle_hi,
                                                     int n_features, double ratio,
                                                     double ransac_reproj_threshold,
                                                     double m[6], int* out_inliers,
                                                     double* out_rough_score);

// ---------------- 2.6.0 批次：频域缺陷检测 / 匹配链路强化 ----------------

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.fourier_spectrum","name":"幅度谱","group":"2D 图像","category":"处理","description":"幅度谱显示图（频域缺陷检测底座）：灰度→0 补边到最优 DFT 尺寸→DFT→log(1+幅度) min-max 归一化→象限重排（DC 居中）→裁剪回输入尺寸的 8U 单通道谱图；未加窗，补边区边缘能量会进入谱图；周期纹理（布纹/网纹/摩尔纹）在谱上呈关于 DC 对称的亮点对，是陷波滤波节点选陷波点的直接依据——亮点对坐标（相对 DC 中心偏移）抄入其 notch_points；无参数"},
//   "method": "Image2DAlg_FourierSpectrum",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [],
//   "outputs": [
//     {"name":"谱图","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 幅度谱显示图（频域缺陷检测底座）：灰度 → CV_32F → 0 补边到最优 DFT 尺寸
/// （cv::getOptimalDFTSize，宽高各自）→ 双通道复数 DFT（DFT_COMPLEX_OUTPUT）→
/// 幅度 → log(1+mag) → min-max 归一化 [0,255]（全图同值时输出全 0）→ 象限重排
/// （DC 居中）→ 裁剪回输入尺寸 → 8U 单通道。工业谱显示口径：未加窗，补边区
/// 引入的边缘能量会进入谱图；裁剪只影响显示范围，DC 恒在中心——周期纹理
/// （布纹/网纹/摩尔纹）在谱上呈关于 DC 对称的亮点对，是 PeriodicNotchFilter
/// 选陷波点的直接依据。
/// [in]  in    输入图（1/3/4 通道；彩色先转灰度）
/// [out] out   与输入同尺寸的 8U 单通道谱显示图（malloc 新紧排缓冲，用
///             Image2DAlg_FreeImage 释放）
/// 返回：0 成功；-1 空指针/空图；-3 通道数非 1/3/4；
///       -4 内存不足（输出缓冲 malloc 失败）；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_FourierSpectrum(const Image2DAlg_Image* in, Image2DAlg_Image* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.periodic_notch_filter","name":"陷波滤波去周期纹理","group":"2D 图像","category":"处理","description":"陷波滤波去周期纹理（频域缺陷增强）：对每个陷波点及其共轭镜像点清除半径 notch_radius 圆内频谱（DC 重叠点自动跳过——保亮度与低频轮廓），抑制布纹/网纹/摩尔纹等周期性成分，输出去纹理 clean 图；被抑制残差即缺陷增强（defect），其统计（defect_max/defect_mean）并入节点消息——缺陷增强图暂以统计消息提供，双图输出待 ABI 扩展；notch_points 为相对 DC 中心的偏移坐标对（取 fourier_spectrum 谱上关于 DC 对称的亮点对），notch_radius 过大会伤及低频致图像发虚"},
//   "method": "Image2DAlg_PeriodicNotchFilter",
//   "inputs": [
//     {"name":"输入","type":"image"}
//   ],
//   "params": [
//     {"name":"notch_points","label":"陷波点(相对DC)","type":"text","default":"","description":"陷波点偏移坐标对，逗号分隔偶数个数值：cx0,cy0,cx1,cy1,...（相对 DC 中心的偏移量，像素，可负；取 fourier_spectrum 谱上关于 DC 对称的亮点对；至少 1 对、最多 32 对；为空/奇数个/含非数字 → 参数非法）"},
//     {"name":"notch_radius","label":"抑制半径(px)","type":"number","default":3.0,"min":0.1,"max":1000,"description":"陷波抑制圆半径（像素，> 0；过大会伤及低频致图像发虚）"}
//   ],
//   "outputs": [
//     {"name":"去纹理图","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]}
// }
// @comui-node-end

/// 陷波滤波去周期纹理（频域缺陷增强）：频域陷波抑制周期性成分（布纹/网纹/
/// 摩尔纹等规则纹理），被抑制掉的残差即缺陷增强——clean 图周期纹理消失、
/// defect 图只剩缺陷响应。频域流程同 FourierSpectrum（0 补边 + DFT + DC 居中），
/// 对每个陷波点 (cx,cy)（相对 DC 中心的偏移量，像素，可为负）及其共轭镜像点
/// (−cx,−cy)（实信号频谱共轭对称；两点重合只清一次）清除半径 notch_radius
/// 圆内的复数频谱（与 DC 中心重叠的陷波点自动跳过——保亮度与低频轮廓），
/// 反重排 + IDFT（DFT_REAL_OUTPUT | DFT_SCALE，输出即实部）后裁剪回原尺寸。
/// [in]  in            输入图（1/3/4 通道；彩色先转灰度）
/// [in]  notch_xy      陷波点扁平数组 [cx0,cy0,cx1,cy1,...]（相对 DC 中心的
///                     偏移量；选点依据 = FourierSpectrum 谱上关于 DC 对称的
///                     亮点对），长度 notch_count*2 由调用方保证
/// [in]  notch_count   陷波点个数（>= 1，否则 -3）
/// [in]  notch_radius  抑制圆半径（像素，> 0，否则 -3；过大会伤及低频致图像发虚）
/// [out] out_clean     去周期纹理图（与输入同尺寸 8U 单通道；IDFT 结果超出 [0,255]
///                     时由 saturate_cast 钳制；malloc 新紧排缓冲，用
///                     Image2DAlg_FreeImage 释放）
/// [out] out_defect    缺陷增强显示图（同尺寸 8U 单通道）：|原灰度 − clean|
///                     逐像素绝对差按全图最大差归一化 ×255（最大差为 0 时
///                     全黑——无周期成分被滤除）；与 out_clean 同样由本库
///                     malloc，用 Image2DAlg_FreeImage 释放（两图各自释放）
/// 返回：0 成功；-1 空指针/空图（in/out_clean/out_defect）；-3 notch 参数非法
///       （notch_xy 空 / notch_count < 1 / notch_radius <= 0）；-4 内存不足；
///       -99 OpenCV 异常。
/// 失败状态：-1/-3 时两出参容器不被写；-4 时可能已写 out_clean 而未写
///       out_defect（按返回码逐个判断后再释放已写出的那一个）。
/// 调用链示例：
///   Image2DAlg_Image clean = {0}, defect = {0};
///   int rc = Image2DAlg_PeriodicNotchFilter(&in, notch_xy, notch_count, 6.0,
///                                           &clean, &defect);
///   if (rc == 0) { /* clean 去周期纹理，defect 为缺陷增强显示图 */ }
///   Image2DAlg_FreeImage(&clean);    // 两图各自释放；-1/-3 时未被写（data 为 NULL）
///   Image2DAlg_FreeImage(&defect);   // -4 时可能未写，释放安全
IMAGE2DALG_EXPORT int Image2DAlg_PeriodicNotchFilter(const Image2DAlg_Image* in,
                                                     const double* notch_xy, int notch_count,
                                                     double notch_radius,
                                                     Image2DAlg_Image* out_clean,
                                                     Image2DAlg_Image* out_defect);

/// 描述子匹配（FLANN 加速版，契约同 MatchFeatures：kNN(2) + Lowe 比率过滤、
/// 结果数组归 Image2DAlg_FreeOrbMatches 释放），匹配器换 FLANN 近似最近邻
/// ——大描述子集合（数千级）显著快于暴力 BF。浮点描述子（SIFT）用 KD-Tree
/// 索引，二进制（ORB/BRISK/AKAZE）用 LSH 索引；LSH 属近似检索、不保证返回
/// 满 k 个邻居，邻居不足 2 的对与被比率过滤的对一样直接丢弃。
/// [in]  d1/d2        两套描述子（type/dim/is_float 必须一致，否则 -3）
/// [in]  pts1/pts2    与 d1/d2 行序一一对应的关键点（pts1[i] 即 d1 第 i 行的
///                   关键点，pts2[i] 即 d2 第 i 行；数组长度须 >= d1/d2 的
///                   count，本库无法校验，不足属调用方错误——同 MatchFeatures）
/// [in]  ratio        Lowe 比率系数（(0,1]，越界 → -3）
/// [out] out_matches  malloc 匹配点对数组（复用 Image2DAlg_OrbMatch 结构，用
///                   Image2DAlg_FreeOrbMatches 释放）：x1/y1 = 图1 关键点，
///                   x2/y2 = 图2 对应点，distance = 描述子距离（Hamming 或
///                   L2，随 is_float）；比率过滤后 0 命中不是错误
///                   （*out_matches = NULL、*out_count = 0、仍返回 0——LSH
///                   近似 + 严比率下属正常，与 MatchFeatures 的 -2 出口不同）
/// [out] out_count    匹配对数
/// 返回：0 成功；-1 空指针/空描述子缓冲/描述子数为 0；-3 参数越界或两描述子
///       type/dim/is_float 不一致；-4 内存不足；-99 OpenCV 异常。
/// C API only（节点无法持有容器缓冲，节点化需 ABI v2）。
/// 调用链示例：
///   Image2DAlg_OrbMatch* mt = NULL;  int nc = 0;
///   int rc = Image2DAlg_MatchFeaturesFlann(&d1, &d2, p1, p2, 0.7, &mt, &nc);
///   if (rc == 0) { /* 后续可接 EstimateAffinePartial / FindHomography */ }
///   Image2DAlg_FreeOrbMatches(mt);   // NULL 安全；与 MatchFeatures 同释放函数
IMAGE2DALG_EXPORT int Image2DAlg_MatchFeaturesFlann(const Image2DAlg_Descriptors* d1,
                                                    const Image2DAlg_Descriptors* d2,
                                                    const Image2DAlg_Point2f* pts1,
                                                    const Image2DAlg_Point2f* pts2,
                                                    double ratio,
                                                    Image2DAlg_OrbMatch** out_matches,
                                                    int* out_count);

/// 描述子匹配（双向互为最近版）：正向 d1→d2 与反向 d2→d1 各做 BF kNN(k=2) +
/// Lowe 比率过滤，只保留"互为最近"的配对——match m=(q→t) 保留当且仅当反向中
/// t 的 Lowe 过滤后最优匹配是 q。交叉校验比单向比率测试更严（误匹配率更低，
/// 代价是召回下降），其余契约（校验/输出/0 命中/内存归属）同 MatchFeaturesFlann
/// （BF 匹配器：二进制 Hamming / 浮点 L2，同 MatchFeatures）。
/// [in]  d1/d2        两套描述子（type/dim/is_float 必须一致，否则 -3）
/// [in]  pts1/pts2    与 d1/d2 行序一一对应的关键点（同 MatchFeatures 口径）
/// [in]  ratio        Lowe 比率系数（(0,1]，越界 → -3）
/// [out] out_matches  malloc 匹配点对数组（复用 Image2DAlg_OrbMatch 结构，用
///                   Image2DAlg_FreeOrbMatches 释放；0 命中 = NULL/0/返回 0）
/// [out] out_count    匹配对数
/// 返回：0 成功；-1 空指针/空描述子缓冲/描述子数为 0；-3 参数越界或两描述子
///       type/dim/is_float 不一致；-4 内存不足；-99 OpenCV 异常。
/// C API only（节点无法持有容器缓冲，节点化需 ABI v2）。
/// 调用链示例：
///   Image2DAlg_OrbMatch* mt = NULL;  int nc = 0;
///   int rc = Image2DAlg_MatchFeaturesSymmetric(&d1, &d2, p1, p2, 0.7, &mt, &nc);
///   if (rc == 0) { /* 双向一致性过滤后的匹配对 */ }
///   Image2DAlg_FreeOrbMatches(mt);   // NULL 安全
IMAGE2DALG_EXPORT int Image2DAlg_MatchFeaturesSymmetric(const Image2DAlg_Descriptors* d1,
                                                        const Image2DAlg_Descriptors* d2,
                                                        const Image2DAlg_Point2f* pts1,
                                                        const Image2DAlg_Point2f* pts2,
                                                        double ratio,
                                                        Image2DAlg_OrbMatch** out_matches,
                                                        int* out_count);

/// 全仿射估计（6 自由度：平移 + 旋转 + 各向异性缩放 + 剪切）——比
/// EstimateAffinePartial（4 DOF）能表达剪切/各向异性形变（如视角倾斜的平面
/// 工件），约束更弱、对误匹配更敏感；求解口径同 EstimateAffinePartial，
/// 几何估计换 6 DOF 的 cv::estimateAffine2D（RANSAC）。
/// [in]  matches/count            匹配点对（如 MatchFeatures / ORBAlign 输出；
///                                 count >= 3，否则 -2）
/// [in]  ransac_reproj_threshold  RANSAC 重投影阈值（像素，典型 3.0；<= 0 → -3）
/// [out] m                        2x3 行主序，方向 in1 → in2（与 ORBAlign /
///                                 EstimateAffinePartial 一致：图1 点 → 图2 点，
///                                 可直接接 WarpAffine）；返回非 0 时不写入
///                                 （保持调用方原值）
/// [out] out_inliers              RANSAC 内点数（仿射质量指标：>= 10 视为可靠）；
///                                 校验通过后清零，求解失败/异常时为 0
/// 返回：0 成功；-1 空指针；-2 点数不足或无法求解；-3 参数越界；-99 OpenCV 异常。
/// C API only（节点无法持有容器缓冲，节点化需 ABI v2）。
/// 调用链示例：
///   double m[6] = {1,0,0, 0,1,0};       // 失败时保持此初值
///   int ni = 0;
///   int rc = Image2DAlg_EstimateAffineFull(mt, nc, 3.0, m, &ni);
///   if (rc == 0) {
///       Image2DAlg_Image aligned = {0};
///       int rc2 = Image2DAlg_WarpAffine(&in1, m, out_w, out_h, 1, &aligned);
///       if (rc2 == 0) Image2DAlg_FreeImage(&aligned);
///   }
///   // m 为定长 6 元素数组、ni 为标量，均由调用方持有，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_EstimateAffineFull(const Image2DAlg_OrbMatch* matches,
                                                    int count,
                                                    double ransac_reproj_threshold,
                                                    double m[6], int* out_inliers);

// ---------------- 2.7.0 批次：手眼标定 / 投影 / 去畸变 / 重投影统计 ----------------
// （来源：批次 C 4.3/4.4 手眼标定与标定增强；本批全部为标定域 C API only——
//  多位姿/多维数组输入 ABI v1 节点无法承载，节点化需 ABI v2。kmat 均为 3x3
//  行主序 9 值扁平数组；dist_coeffs 均为 cv 口径 (4/5/8/12/14) 项，
//  dist_count == 0 表示无畸变（可传 NULL）。）

/// 手眼标定 AX=XB（cv::calibrateHandEye 透传）：由机械手位姿链求解相机→机械手
/// 固定变换。AX=XB 中 A = gripper2base（机械手控制器读取的位姿），B = target2cam
/// （标定板位姿求解，如 SolvePnP）；X = cam2gripper。每位姿来源：gripper2base
/// 来自机械手控制器，target2cam 来自标定板位姿求解（如 PnP）。
/// [in]  gripper2base_rt  pose_count×6 扁平数组，每位姿 [rvec3, tvec3]
///                        （旋转向量——cv 的 R 输入接受旋转向量，内部 Rodrigues
///                        转矩阵；平移长度单位与控制器一致）
/// [in]  target2cam_rt    pose_count×6 扁平数组，每位姿 [rvec3, tvec3]
///                        （旋转向量 + 平移，平移长度单位与标定板坐标一致）
/// [in]  pose_count       位姿组数（最少 3 组不同位姿，>= 10 组更稳；< 3 → -2）
/// [in]  method           0=TSAI 1=PARK 2=HORAUD 3=ANDREFF 4=DANIILIDIS
///                        （直传 cv::HandEyeCalibrationMethod，已核对
///                        opencv2/calib3d.hpp 枚举数值恰好同值；其他 → -3）
/// [out] out_cam2gripper_rt  6 值 [rvec3, tvec3]：相机→机械手（cv 输出 3x3
///                        旋转矩阵经 Rodrigues 转回旋转向量）
/// 标定域 C API only，节点化需 ABI v2。
/// 返回：0 成功；-1 空指针；-2 位姿组数不足；-3 method 越界；-99 OpenCV 异常
/// （位姿共线/退化时 cv 内部求解抛异常）。
IMAGE2DALG_EXPORT int Image2DAlg_HandEyeCalib(const double* gripper2base_rt,
                                              const double* target2cam_rt, int pose_count,
                                              int method, double* out_cam2gripper_rt);

/// 3D→2D 投影（cv::projectPoints 透传）：世界点经 [R(rvec)|tvec] 变换、针孔
/// 投影、畸变模型加畸变后落到像素坐标——靶标理论点 → 图像期望点（标定复核、
/// 重投影误差统计的投影侧）。
/// [in]  obj_pts      count×3 扁平点数组（X,Y,Z 逐点紧排，世界坐标系）
/// [in]  count        点数（<= 0 → -3）
/// [in]  rvec/tvec    3 值旋转向量 / 3 值平移
/// [in]  kmat         3x3 内参（行主序 9 值）
/// [in]  dist_coeffs  畸变系数（cv 口径 4/5/8/12/14 项）；dist_count == 0 =
///                    无畸变（可传 NULL）
/// [in]  dist_count   畸变系数个数（非 {0,4,5,8,12,14} → -3）
/// [out] out_pts      count×2 扁平像素点（调用方预分配）
/// [out] out_count    成功时回写 count；调用方栈上标量
/// 内存：out_pts 由调用方预分配 count*2 个 double（本函数不 malloc，也不校验
///       缓冲长度）；out_count 为调用方标量。
/// 标定域 C API only，节点化需 ABI v2。
/// 返回：0 成功；-1 空指针；-3 count/dist_count 非法；-99 OpenCV 异常。
/// 失败状态：-1/-3 时 out_pts 与 out_count 均不被写；-99 可能已逐点写入部分
///       out_pts（回填循环中抛异常）——按返回码整体判失败，勿读半成品。
/// 调用链示例：
///   double obj[3 * 4] = {0,0,0, 10,0,0, 10,10,0, 0,10,0};   // 3N 扁平物点
///   double proj[2 * 4];                  // 调用方按 count*2 预分配
///   int nproj = 0;
///   int rc = Image2DAlg_ProjectPoints(obj, 4, rvec, tvec, kmat, dist, 5,
///                                     proj, &nproj);
///   if (rc == 0) { for (int i = 0; i < nproj; ++i) { /* (proj[2*i],proj[2*i+1]) */ } }
///   // 出参缓冲由调用方预分配，本函数不 malloc；-99 可能只写一部分，按返回码整体判失败
IMAGE2DALG_EXPORT int Image2DAlg_ProjectPoints(const double* obj_pts, int count,
                                               const double* rvec, const double* tvec,
                                               const double* kmat, const double* dist_coeffs,
                                               int dist_count, double* out_pts, int* out_count);

/// 图像点去畸变（单点/多点）：畸变像素坐标 → 理想（无畸变）像素坐标——
/// 标定后的点级复核（如角点回验）。内部为 cv::undistortPoints 迭代法去畸变
/// （默认 5 次迭代收敛阈值 0.01；OpenCV 4.4.0 无 undistortImagePoints 入口，
/// 此即等价实现），P 传 kmat 使输出保持像素坐标口径（P 空则输出归一化坐标）。
/// [in]  src_pts      count×2 扁平像素点（u,v 逐点紧排）
/// [in]  count        点数（<= 0 → -3）
/// [in]  kmat         3x3 内参（行主序 9 值）
/// [in]  dist_coeffs/dist_count  同 ProjectPoints 口径
/// [out] out_pts      count×2 扁平去畸变像素点（调用方预分配）
/// 标定域 C API only，节点化需 ABI v2。
/// 返回：0 成功；-1 空指针；-3 count/dist_count 非法；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_UndistortImagePoints(const double* src_pts, int count,
                                                      const double* kmat, const double* dist_coeffs,
                                                      int dist_count, double* out_pts);

/// 去畸变映射表（cv::initUndistortRectifyMap 透传）：生成 new_w×new_h 网格的
/// 畸变校正查表——R = 单位阵；new_kmat 为 NULL 时用 kmat（纯去畸变、不重投影）。
/// [in]  kmat         3x3 内参（行主序 9 值）
/// [in]  dist_coeffs/dist_count  同 ProjectPoints 口径
/// [in]  new_kmat     重投影新内参（NULL = 用 kmat）
/// [in]  new_w/new_h  输出映射表尺寸（<= 0 → -3）
/// [out] out_map1     X（水平）坐标图：width=new_w、height=new_h、channels=1、
///                    data 为 new_w*new_h 个 float 的 CV_32F 位流（w*h*4 字节，
///                    按 (h, w, CV_32F) 解读）——与 Remap map 输入同构的 32F
///                    位流口径；用 Image2DAlg_FreeImage 释放
/// [out] out_map2     Y（垂直）坐标图（同口径；**必填**——cv::remap 断言
///                    map1+map2 成对，缺一不可驱动 Remap）
/// 注意：cv::initUndistortRectifyMap 的 CV_32FC1 模式同时产出 X/Y 两张坐标图
/// （map2 为空仅发生在 CV_32FC2 打包模式，已核对 OpenCV 4.4.0 源码）。
/// 链路：UndistortRectifyMap → (map1+map2) → Image2DAlg_Remap 畸变校正查表，
/// 完全对称直接来源。
/// 标定域 C API only，节点化需 ABI v2。
/// 返回：0 成功；-1 空指针；-3 new_w/h、dist_count 非法；-4 内存不足；
///       -99 OpenCV 异常。
/// 调用链示例：
///   double kmat[9] = {0,0,0, 0,0,0, 0,0,1};  // [fx,0,cx, 0,fy,cy, 0,0,1]
///   double dist[5] = {0,0,0,0,0};            // [k1,k2,p1,p2,k3]
///   Image2DAlg_Image map1 = {0}, map2 = {0}, und = {0};
///   int rc = Image2DAlg_UndistortRectifyMap(kmat, dist, 5, NULL, 1280, 1024,
///                                           &map1, &map2);
///   if (rc == 0) {
///       // src 须为 new_w × new_h：map1/map2 为 32F 位流，成对接 Remap
///       int rc2 = Image2DAlg_Remap(&src, &map1, &map2, 1, &und);
///       if (rc2 == 0) Image2DAlg_FreeImage(&und);
///   }
///   Image2DAlg_FreeImage(&map1);   // 两张映射图各自释放
///   Image2DAlg_FreeImage(&map2);
IMAGE2DALG_EXPORT int Image2DAlg_UndistortRectifyMap(const double* kmat, const double* dist_coeffs,
                                                     int dist_count, const double* new_kmat,
                                                     int new_w, int new_h,
                                                     Image2DAlg_Image* out_map1, Image2DAlg_Image* out_map2);

/// 重投影误差统计：obj_pts 经 [R|t]+K+畸变投影（内部直接调 cv::projectPoints）
/// 后与实测 img_pts 逐点欧氏距离 = 重投影误差——标定质量闭环（mean 观察系统
/// 偏差，rms/max 定位粗差点）。
/// [in]  obj_pts      count×3 扁平点数组（同 ProjectPoints）
/// [in]  img_pts      count×2 扁平实测像素点
/// [in]  count        点数（<= 0 → -3）
/// [in]  rvec/tvec/kmat/dist_coeffs/dist_count  同 ProjectPoints 口径
/// [out] out_errors   count 个逐点欧氏距离（单位像素；调用方预分配 count 个
///                    double，本函数不 malloc）
/// [out] out_mean     误差均值（= sum/count，像素；调用方栈上标量）
/// [out] out_rms      均方根误差（= sqrt(sum(e^2)/count)，像素）
/// [out] out_max      最大误差（像素）
/// 标定域 C API only，节点化需 ABI v2。
/// 返回：0 成功；-1 空指针；-3 count/dist_count 非法；-99 OpenCV 异常。
/// 失败状态：-1/-3 时四个出参均不被写；-99 可能已写入部分 out_errors 而三个
///       统计量未写——按返回码整体判失败，勿读半成品。
/// 调用链示例：
///   double errs[4];                      // 调用方按 count 预分配
///   double mean = 0, rms = 0, max_e = 0;
///   int rc = Image2DAlg_CalibReprojectionStats(obj, img_pts, 4, rvec, tvec,
///                                             kmat, dist, 5,
///                                             errs, &mean, &rms, &max_e);
///   if (rc == 0) { /* errs[i] 逐点重投影误差；mean/rms/max_e 统计量 */ }
///   // 出参缓冲与三个标量均由调用方持有，本函数不 malloc，无需 Free*
IMAGE2DALG_EXPORT int Image2DAlg_CalibReprojectionStats(const double* obj_pts, const double* img_pts,
                                                        int count, const double* rvec, const double* tvec,
                                                        const double* kmat, const double* dist_coeffs,
                                                        int dist_count, double* out_errors,
                                                        double* out_mean, double* out_rms, double* out_max);

// ---------------- 2.8.0 批次：稳健直线 / AMS·Direct 椭圆拟合 ----------------
// （来源：批次 D 5.4：2D 稳健拟合变体。三算子均为 OpenCV 现成函数透传；
//  点集输入为扁平 float 数组 [x0,y0,x1,y1,...]。与 FitLine / FitEllipse 经
//  ImageProcessor 整数点接口（内部按像素取整）不同，本批直接透传 cv 接口、
//  保留浮点精度。）

/// 稳健直线拟合（cv::fitLine 透传，distType/param 全透传）。
/// 与 FitLine 的差异：FitLine 固定 cv 默认 DIST_L2（最小二乘，外点会拉偏
/// 结果）；本接口透传 M-estimator 稳健距离族——HUBER/WELSCH/FAIR 等低崩溃
/// 代价函数迭代加权（按残差反比调权重），毛刺/离群点场景结果更稳。
/// [in]  xy/count   点集（count >= 2，否则 -3）
/// [in]  dist_type  M-estimator 距离类型，直传 cv::fitLine 的 distType
///                  （已核对 opencv2/imgproc.hpp enum DistTypes 实测数值）：
///                  1=DIST_L1 2=DIST_L2 3=DIST_C 4=DIST_L12 5=DIST_FAIR
///                  6=DIST_WELSCH 7=DIST_HUBER；其他 → -3
///                  （DIST_USER=-1 为用户自定义代价，本库不支持；枚举到
///                  DIST_HUBER=7 为止，无 TRUNC）
/// [in]  param      稳健代价函数参数 C（FAIR/C/WELSCH/HUBER 用；0 = cv 自动
///                  取最优默认——FAIR 1.3998 / WELSCH 2.9846 / HUBER 1.345）
/// [out] out        方向 / 线上一点 / 残差（结构同 FitLine；rms 复算口径同
///                  FitLine——全体点到直线垂直距离（叉积模）的 RMS，反映
///                  全体点（含离群点）对拟合直线的残差水平）
/// 返回：0 成功；-1 空指针；-3 count < 2 或 dist_type 非 1~7；-99 OpenCV 异常。
IMAGE2DALG_EXPORT int Image2DAlg_FitLineRobust(const float* xy, int count, int dist_type,
                                               double param, Image2DAlg_LineFit* out);

/// 椭圆拟合（AMS 法，cv::fitEllipseAMS 透传）：AMS = "Approximate Mean Square"
/// 近似均方——在代数拟合代价上叠加一阶导数矩阵约束做广义特征值求解，对
/// 噪声 / 离群点比 FitEllipse 的标准代数拟合更稳。
/// [in]  xy/count  点集（count >= 5，否则 -3）
/// [out] out       中心 / 全轴长（非半轴）/ 旋转角（转换口径同 FitEllipse：
///                 cv RotatedRect 的 center/size/angle 直取）
/// 注意：点近共线等退化输入触发 cv 内部断言时抛异常，捕获后返回 -99（同 FitEllipse 先例）。
/// 返回：0 成功；-1 空指针；-3 count < 5 或拟合结果轴长 <= 0；-99 OpenCV 异常（退化输入）。
IMAGE2DALG_EXPORT int Image2DAlg_FitEllipseAMS(const float* xy, int count,
                                               Image2DAlg_EllipseFit* out);

/// 椭圆拟合（Direct 法，cv::fitEllipseDirect 透传）：Fitzgibbon 直接最小二乘
/// （偏心修正，4·Axx·Ayy − Axy² > 0 椭圆性约束），高偏心（细长）椭圆比标准
/// 代数拟合残差更小。其余契约同 FitEllipseAMS。
/// 返回：0 成功；-1 空指针；-3 count < 5 或拟合结果轴长 <= 0；-99 OpenCV 异常（退化输入）。
IMAGE2DALG_EXPORT int Image2DAlg_FitEllipseDirect(const float* xy, int count,
                                                  Image2DAlg_EllipseFit* out);

#ifdef __cplusplus
}
#endif

#endif // IMAGE2DALG_API_H


// ==========================================================================
// ComUI 节点声明（无独立 C API，由业务层组合实现）
// 以下节点标注从 integration/comui 迁移至此，作为节点声明的唯一事实源。
// ==========================================================================

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.feature_align","name":"特征对位","group":"2D 图像","category":"处理","description":"特征链路一站式对位（ORBAlign 泛化版）：内部串联 FAST 检测→描述子(ORB/BRISK/AKAZE/SIFT)→Lowe 比率匹配→RANSAC 几何估计（部分仿射 4DOF/单应 8DOF）；输出匹配连线标注，变换矩阵/内点数/匹配对数并入节点消息"},
//   "method": "Image2DAlg_ComuiFeatureAlign",
//   "inputs": [
//     {"name":"基准图","type":"image"},
//     {"name":"待对位图","type":"image"}
//   ],
//   "params": [
//     {"name":"type","label":"描述子类型","type":"int","default":0,"min":0,"max":3,"description":"0=ORB(二进制,最快) 1=BRISK(二进制) 2=AKAZE(二进制) 3=SIFT(浮点128维,最稳)；两图使用同类型"},
//     {"name":"n_features","label":"特征点上限","type":"int","default":500,"min":50,"max":2000,"description":"仅 ORB 有效（同 ORBAlign）；其他类型忽略"},
//     {"name":"ratio","label":"Lowe比率","type":"number","default":0.7,"min":0.1,"max":0.9,"description":"Lowe 比率测试系数（越大匹配越多、误配也随之增多）"},
//     {"name":"motion","label":"运动模型","type":"int","default":0,"min":0,"max":1,"description":"0=部分仿射 4DOF（旋转+等比缩放+平移，约束强抗误配，工业对位推荐） 1=单应 8DOF（平面/大视角透视）"},
//     {"name":"ransac_threshold","label":"RANSAC阈值(px)","type":"number","default":3.0,"min":0.1,"max":100,"description":"RANSAC 重投影阈值（像素，典型 3.0；内点数 >= 10 视为可靠）"},
//     {"name":"fast_threshold","label":"FAST阈值","type":"int","default":20,"min":1,"max":255,"description":"内部 FAST 检测的灰度差阈值（典型 10~40；特征过密/误配时调大）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"image"}
//   ],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.image2d.estimate_transform","name":"对应点变换估计","group":"2D 图像","category":"测量","description":"两组数量相等的 2D 对应点做 RANSAC 几何估计（0=部分仿射 4DOF / 1=单应 8DOF）；xy 取自点云 xyz（z 忽略），矩阵与内点数并入节点消息；供已有外部对应点的调用方独立复用几何估计"},
//   "method": "Image2DAlg_ComuiEstimateTransform",
//   "inputs": [
//     {"name":"对应点A","type":"cloud"},
//     {"name":"对应点B","type":"cloud"}
//   ],
//   "params": [
//     {"name":"motion","label":"运动模型","type":"int","default":0,"min":0,"max":1,"description":"0=部分仿射 4DOF（旋转+等比缩放+平移，>=3 点） 1=单应 8DOF（平面/透视，>=4 点）"},
//     {"name":"ransac_threshold","label":"RANSAC阈值(px)","type":"number","default":3.0,"min":0.1,"max":100,"description":"RANSAC 重投影阈值（像素，典型 3.0）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Image2DAlg/include/Image2DAlg_api.h", "src/AlgExport.h", "src/Image2DAlg/Image2DAlg_api.cpp", "src/Image2DAlg/Image2DAlg_Ops.cpp"], "includes": ["src","src/Image2DAlg/include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end
