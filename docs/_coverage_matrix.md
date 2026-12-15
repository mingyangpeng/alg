# C API ↔ ComUI 节点覆盖矩阵审计（2026-11-19 初版；2026-11-20 起后续批次增补见 §五）

范围：`src/Image2DAlg/include/Image2DAlg_api.h`（初版审计覆盖 2.0.0~2.2.0 全部注释，2.3.0 起新增见 §五增补）、
`src/Point3DAlg/include/Point3DAlg_api.h` + `Point3DAlg_SickApi.h`、
`src/BusinessAlg/include/BusinessAlg_api.h`，对照各 api.h 中的 `@comui-node` 标注（node.json 已删除）。
排除基础设施：GetVersion / Init / Cleanup / FreeImage / ReadImage（节点化用途保留）/ 各 Free* / FreePoint2f 等。

分类定义：**A**=值得补且 ABI 可行（真实管线价值、输入输出能映射 image/cloud/text 参数）；
**B**=ABI 不可行（中间结果无法跨节点流转、需要句柄状态、多输出组数不定等）；
**C**=价值存疑（被现有节点覆盖 / 管线需求弱）。

---

## 一、Image2DAlg 完整矩阵（73 个业务 C API，2026-11-19 初版快照；当前 100 个业务 API，见 §五）

### 1.1 已节点化（55 / 73，本次补缺后）

| C API | 节点 id / method | 备注 |
|---|---|---|
| ReadImage（基础设施） | alg.image2d.read / Image2DAlg_ComuiRead | 输出恒 BGRA |
| ToGray | alg.image2d.to_gray | |
| Gamma | alg.image2d.gamma | |
| Threshold | alg.image2d.threshold | |
| Binarize | alg.image2d.binarize | 2.2.0 统一二值化（含反转/双阈值/三值化） |
| Blur | alg.image2d.blur | |
| Morphology | alg.image2d.morphology | |
| Canny | alg.image2d.canny | |
| Sobel | alg.image2d.sobel | |
| Resize | alg.image2d.resize | |
| Crop | alg.image2d.crop | |
| Rotate | alg.image2d.rotate | |
| Enhance | alg.image2d.enhance | |
| HSVThreshold | alg.image2d.hsv_threshold | |
| HSVThresholdWrap | alg.image2d.hsv_threshold_wrap | |
| AbsDiff | alg.image2d.absdiff | |
| ConnectedComponents | alg.image2d.connected_components | |
| ConnectedComponentsROI | alg.image2d.connected_components_roi | |
| AnalyzeContours | alg.image2d.analyze_contours | |
| AnalyzeContoursROI | alg.image2d.analyze_contours_roi | |
| ContourPoints | alg.image2d.contour_cloud | 点集导出为 z=0 点云 |
| MatchTemplateMasked | alg.image2d.match_template_masked | |
| MatchTemplateEx | alg.image2d.match_template_ex | 尺度×角度 Mark 对位 |
| MatchTemplateSubPix | alg.image2d.match_template_subpix | |
| FindAllMatches | alg.image2d.find_matches | |
| FindAllMatchesEx | alg.image2d.find_matches_ex | 阵列全检 |
| **FindAllMatchesROI** | **alg.image2d.find_matches_roi（本次补）** | |
| **MatchTemplatePyramid** | **alg.image2d.match_template_pyramid（本次补）** | |
| HoughLinesP | alg.image2d.hough_lines | |
| HoughCircles | alg.image2d.hough_circles | |
| RegionStats | alg.image2d.region_stats | |
| MatchShapes | alg.image2d.match_shapes | |
| FitCircle | alg.image2d.fit_circle | 点集 Kåsa |
| FitLine | alg.image2d.fit_line | |
| FitCirclesFromBinary | alg.image2d.fit_circles | |
| FitEllipsesFromBinary | alg.image2d.fit_ellipses | |
| FitRectsFromBinary | alg.image2d.fit_rects | |
| FitLinesFromBinary | alg.image2d.fit_lines | |
| WarpAffine | **alg.image2d.warp_affine（本次补）** | 矩阵 text 参数 |
| WarpPerspective | **alg.image2d.warp_perspective（本次补）** | 矩阵 text 参数 |
| HarrisCorners | alg.image2d.harris_corners | |
| GoodFeatures | alg.image2d.good_features | |
| CornerSubPix | alg.image2d.corner_sub_pix | |
| ApproxPolyDP | alg.image2d.approx_poly_dp | |
| ORBAlign | alg.image2d.orb_align | |
| FastFeatures | alg.image2d.fast_features | |
| EstimateAffinePartial | alg.image2d.estimate_transform（motion=0）/ alg.image2d.feature_align（内部） | |
| FindHomography | alg.image2d.estimate_transform（motion=1）/ alg.image2d.feature_align（内部） | |
| BlobDetect | alg.image2d.blob_detect | |
| DetectAndMatch | alg.image2d.detect_and_match | |
| CalcOpticalFlowPyrLK | alg.image2d.optical_flow_lk | |
| FindTransformECC | alg.image2d.ecc_align | |
| PhaseCorrelate | alg.image2d.phase_correlate | |
| StereoMatch | alg.image2d.stereo_match | |
| SolvePnP | alg.image2d.solve_pnp | |
| （编排）FastFeatures→ComputeDescriptors→MatchFeatures→EstimateAffinePartial/FindHomography | alg.image2d.feature_align | 一站式，描述子不拆节点（B 类原因） |
| **ConvexityDefects** | **alg.image2d.convexity_defects（本次补）** | 输入须为 contour_cloud（findContours 点序）来源 |

> 节点数 51（补缺前）= read + 49 个 API 直映节点 + feature_align（编排）。
> 本次 +5 → 56 节点，Image2DAlg.dll 导出 56 个 ComUI 入口 + algo_free，method 全部可解析。

### 1.2 未节点化（18 / 73，补缺后剩余）

| C API | 分类 | 理由 |
|---|---|---|
| MatchTemplate | C | match_template_subpix 是其严格超集（同一相似度面 + 抛物线插值，输出亚像素 score/x/y） |
| MatchTemplateMulti | C | match_template_ex 以 angle_lo=angle_hi 退化为纯尺度搜索，结果等价 |
| MatchTemplateRotated | C | match_template_ex 以 scale_lo=scale_hi 退化；Ex 输出模板中心坐标语义相同 |
| MatchTemplateROI | C | find_matches_roi（本次补）max_matches=1 即单目标 ROI 匹配 |
| FitCircleEx | A（未入选） | 点集入→消息出，与 fit_circle 同形态；Kåsa+Gauss-Newton 精化提升精度。名额 ≤5 未入选，下一批首选 |
| FitCircleRobust | A（未入选） | RANSAC 抗外点（毛刺/粘连）；out_inliers 索引无跨节点意义，随消息回显即可 |
| HoughLinesPROI | A（未入选） | hough_lines 已有全图版；ROI 版沿用 cc_roi 的坐标平移回全图先例，中价值 |
| HoughCirclesROI | A（未入选） | 同上 |
| Histogram | B | 256 bins int 数组无数值端口；消息通道 900 字节截断装不下；编码成 256×1 图像丢计数精度 |
| CompareHist | B | 依赖 Histogram 的 256 数组在节点间无损流转，ABI v1（image/cloud/消息）不可承载 |
| ComputeDescriptors | B | 描述子为二进制/浮点块，无 image/cloud 端口可载——feature_align 注释已显式声明不拆节点 |
| MatchFeatures | B | 输入 Descriptors 结构无法跨节点流转（同上） |
| BriskFeatures | B | 检测+描述一次完成，描述子输出无法流转；仅出点集则下游无描述子可匹配 |
| AkazeFeatures | B | 同上 |
| SiftFeatures | B | 同上 |

剩余 18 = A 4 + B 7 + C 7。（MatchTemplatePyramid / FindAllMatchesROI / WarpAffine / WarpPerspective / ConvexityDefects 原列 A，本次已补。）

---

## 二、Point3DAlg 汇总矩阵（api.h 19 业务 + SickApi.h 9 = 28；只审不补）

### 2.1 已节点化

| C API / 能力 | 节点 |
|---|---|
| ReadSickCloud | alg.point3d.read_sick |
| LoadCloud | alg.point3d.load_cloud |
| FilterCloud | alg.point3d.filter_cloud |
| ExtractCloud | alg.point3d.extract_cloud |
| TransformCloud | alg.point3d.transform_cloud（apply_transform 覆盖 method=0 语义，走 Regist 工具） |
| FitModel | alg.point3d.fit_model |
| SegmentCloud | alg.point3d.segment_cloud |
| MeasureCloud | alg.point3d.measure_cloud |
| DetectKeypoints | alg.point3d.detect_keypoints |
| CloudToHeightMap | alg.point3d.height_map |
| （编排，走 tools，非 api.h 直映） | voxel_downsample、manual_regist、dome_fit、dome_fit_base、bump_report、region_plane、cloud_diff、circle_fit、profile、fit_circle_2d、apply_transform、save_transform |

### 2.2 未节点化（18）

| C API | 分类 | 理由 |
|---|---|---|
| SaveCloudEx | A（并行任务候选） | cloud 入 + path text 参数即可；落盘输出节点（与 save_transform 的变换文件保存不同物） |
| KnnSearch | A（并行任务候选） | query 点 3 个 number 参数承载；命中点可作 z=0 点云输出 + 索引/距离进消息 |
| RadiusSearch | A（并行任务候选） | 同上 |
| ThicknessMap | A（并行任务候选） | 2 点云入 → 入口内栅格化 → 渲染 8U BGRA 显示 + 厚度统计消息（height_map 节点同款先例）；板厚/锡膏测量有真实价值 |
| StitchQuality | A（并行任务候选） | 一次性封装可行：folder 入 → 入口内 Create/LoadRawInto/StitchQuality/Free → 统计进消息；多相机衔接带自检 |
| GetFovBoxes | A（并行任务候选） | 一次性封装可行：矩形坐标随消息/点云输出 |
| EstimateNormals | B | N×4 法线数组无端口可流转 |
| ComputeFeature | B | count×dim 特征数组无端口 |
| ReconstructSurface | B | Mesh 容器（顶点+面索引）无对应输出端口；只出顶点点云会丢面片 |
| MeshOp | B | 输入 Mesh 无端口 |
| HeightMapToCloud | B | HeightMap 容器无法跨节点流转（height_map 节点输出为 8U 显示图，float cells+mask 丢失） |
| CreateSickReader / LoadRawInto / FreeSickReader | B | 不透明句柄状态无法跨节点 |
| GetSickInfo | C | 诊断信息查询，价值低 |
| GetSickRowY | C | 运动表数组输出（数组端口问题 + 调试用） |
| GetSickRaw | C | uint16 原始高度图中间数据，调试用 |
| GetSickIntensity | C | 强度图中间数据，调试用 |

剩余 18 = A- 6 + B 8 + C 4。**补缺由并行任务负责，本次未改 Point3D 侧任何文件。**

---

## 三、BusinessAlg 汇总

| C API / 能力 | 节点 | 状态 |
|---|---|---|
| ComputeRegionRatio | business.region.ratio | ✓ 直映（结果并入消息通道——ABI v1 无数值端口） |
| `BumpNgCheck`（编排 DomeFit×2 + BumpCompare） | business.bump_ng_check | ✓ 直映（三输出：NG 差异点云走 cloud 端口，`matched`/`unmatched_*`/`ng_count`/`ng_ratio`/`dh_*` 并入消息通道——ABI v1 无数值端口） |

2 个 C API 全覆盖（`ComputeRegionRatio` / `BumpNgCheck`），两个业务节点均已实现并各有示例自检（`example/business/business_example.cpp`，48 断言）——**无缺口**。

---

## 四、审计意外发现

1. **Image2DAlg_ConvexityDefects 的"点序自适应"仅覆盖 findContours 点序**（即 contour_cloud 来源）。手工密集轮廓点（顺/逆时针两种序均实测）得不到凹口缺陷，而是四角伪缺陷（depth 77~108）；ShapelyAlg 单测同款 L 形点集经 C API 调用直接 -99（cv::convexityDefects 对非单调凸包索引抛异常）。疑似 contourArea(oriented=true) 反转分支与 convexHull(clockwise=false) 的方向约定不匹配（src/** 本次只读未改，建议核心层复核）。冒烟脚本因此改走 contour_cloud → convexity_defects 真实链路验证（凹口深度 30.0 精确命中）。
2. **WarpAffine 头注释与实现语义表述不一致**：头文件写 dst(x,y)=src(M·[x,y,1]ᵀ)，实现为 cv::warpAffine 默认语义（M 为前向映射 src→dst，按 M 的逆采样）。已在新增节点注释按实现语义写明。
3. **一致性校验**：83 个 node.json（含并行任务新增 3 个 point3d）id 全局唯一；Image2DAlg.dll 56 个声明 method 全部可解析导出。
4. build_s2 的 deploy_runtime_dlls 曾在并行任务 Point3DAlg CMake 中间态下重生成失败（"Cannot specify compile definitions for target Point3DAlg"），60s 后重试成功。

---

## 五、增补（2026-11-20 滤波拟合完善批）

本轮覆盖矩阵后续交付的节点化与新 C API 落地记录：

| 项 | 交付 | 状态 |
|---|---|---|
| FitCircleEx / FitCircleRobust / HoughLinesPROI / HoughCirclesROI | §一 "A（未入选）下一批首选" 4 项全部节点化：alg.image2d.fit_circle_ex / fit_circle_robust / hough_lines_proi / hough_circles_roi（适配层 2.4.0 段） | ✅ 已闭环 |
| Image2DAlg_Laplacian / Image2DAlg_Filter2D / Image2DAlg_DenoiseNLMeans | 2.3.0 新增 3 个 C API（总数 95→98：Laplacian/Filter2D/DenoiseNLMeans，api.h:1298/1308/1336），当批节点化 alg.image2d.laplacian / filter2d / denoise_nlmeans；中值/双边/高斯经审计由 Blur method 0/1/2 覆盖，不另设入口 | ✅ A 类新增即闭环 |
| Point3DAlg FitModel method 5 = line3D / FilterCloud method 10 = approxVoxel | 1.3.0 无新导出（既有接口扩取值域，C ABI 42 不变）；节点 point3d_fit_model / point3d_filter_cloud 扩 method 上限并登记 | ✅ 已闭环 |
| Point3DAlg SaveCloudEx / KnnSearch / RadiusSearch / ThicknessMap | §二 A- 类 4 项节点化：alg.point3d.save_cloud_ex / knn_search / radius_search / thickness_map（T2 交付） | ✅ 已闭环 |
| 节点计数 | 83 → 93（image2d 62 + point3d 29 + business 2）；id 全局唯一复核通过；声明 method 全部可在 DLL 导出表解析（Laplacian/Filter2D 核心 + 62 Comui 入口实测） | ✅ |
| Point3DAlg FitModel method 6 = torus | 1.4.0 无新导出（既有接口扩取值域，C ABI 42 不变）；底层新增 CloudProcessor::fitTorus 全自研（PCL 1.9 无 SACMODEL_TORUS——分布初值多候选 + LM 数值雅可比，残差为点到环面面精确距离、不需要法线；fit 0/1=采样稳健层、2=确定性多候选 LM）；节点 point3d_fit_model method 上限 5→6 并登记，out_coeffs 预分配 8=布局最长；测试 +9 用例（含 25% 外点恢复、退化路径） | ✅ 已闭环 |
| 节点计数 | 93 → 94（image2d 63 + point3d 29 + business 2，2026-11-21 复核）；sick_fov 为批次 0 唯一剩余缺项 | ✅ |
| Point3DAlg GD&T 几何公差组（批次 B 3.1） | 1.5.0 新增 5 C API（C ABI 42→47）：MeasureCircleRoundness / MeasureCylinderForm / MeasurePositionDeviation / PlaneResiduals（§9.10a）+ MeasurePointToMeshSignedDistance（§9.12a，Mesh typedef 顺序约束）；底层 measure* 系列基础库既有算子，纯 C 边界封装；Mesh 面积/体积/无符号点距由 MeshOp op 3/4/5 覆盖不重复；节点化 alg.point3d.gdt（method 0~3，汇总消息）→ 节点 94→95；测试 +22 用例 | ✅ 已闭环 |
| Image2DAlg ImageProcessor 剩余封装（批次 B 3.3） | 2.4.0 新增 6 C API（C ABI 98→104）：DistanceTransform / FloodFill / Remap / WarpPolar / ContourHausdorff / FitCircleBatch（§6 末批声明 + Ops.cpp 实现，Wrap/CopyOut 样例风格）；WarpPolar 轴序实测校准（列 X = rho 半径轴、行 Y = 角度轴——合成数据证伪"行 0 = rho 0"假设）；FitCircleBatch 返回口径统一 0=成功（成功组数经 out_valid 统计）；节点化未含（后续按需），测试 +58 用例（Image2DAlg_test 602/602） | ✅ 已闭环 |
| Point3DAlg 聚类/分割扩展（批次 D 5.2 部分） | 1.6.0 无新导出（SegmentCloud method 0~4 → 0~7）：5=conditionalEuclidean 条件欧氏聚类·高度差约束（底层新增 CloudProcessor::segmentConditionalEuclidean——PCL 1.9 条件函数是函数指针无法捕获参数，KdTree 邻域+条件洪泛 BFS 手工实现）；6=groundPlane PMF 渐进形态学（本层组合管线直调，恒 2 段、空段兜底——修复 extractByIndices 空索引返回 nullptr 进 parts 致 FromPcl 解引用空 shared_ptr 的崩溃，Debug CRT 断言定位）；7=minCut 图割（PCL MinCutSegmentation extract，clusters[1]=前景口径）；regionGrowingRGB（需 rgb 容器）与 supervoxel（标签载荷需 v2）暂缓；节点 segment_cloud method 0~7 + 参数集 13→25；测试 +11 用例（Point3DAlg_test 246/246） | ✅ 已闭环 |
| Image2DAlg 对位/拼接流水线（客户场景批，源自 golden align/缺陷复核/拼接 merge 接口清单） | 2.5.0 新增 5 C API（C ABI 104→109）：PhaseCorrelateBatch 批量局部相位配准（瓦片行主序+两段式容量）/ OffsetRemap 偏移重采样（dst(x,y)=src(x−dx,y−dy)，WARP_INVERSE_MAP 口径）/ MaskShiftRecheck 掩膜平移复核（确认/新增/消失三计数）/ StitchBlend 拼接融合（包围盒画布+重叠沿 X 线性渐变，out_origin=base 原点在画布中的位置——A/B 双 agent 符号冲突由集成方裁决）/ TemplateAffineAlign 模板复合仿射对位（golden EB/scan area 二合一：模板匹配粗对位限定 ROI + ORB 精修，内点<8→-2）；源清单映射：2 项已有（WarpAffine/PhaseCorrelate）、DftInit 并入、NeighborRTInit 需 v2、CUDA 去除；节点 +5（phase_correlate_batch/offset_remap/mask_shift_recheck/stitch_blend/template_affine_align）→ 节点 100；测试 +71 用例（Image2DAlg_test 671/671，phaseCorrelate 符号与 StitchBlend 渐变端点由合成数据钉死） | ✅ 已闭环 |
| Image2DAlg 频域缺陷 + 匹配强化（批次 C 4.1/4.2） | 2.6.0 新增 5 C API（C ABI 109→114）：FourierSpectrum 幅度谱（log(1+mag) 归一化 + DC 居中循环移位——纠正规格"flip 两轴=180°旋转"错误）+ PeriodicNotchFilter 陷波滤波（共轭镜像自动抑制、DC 跳过、clean/defect 双图）+ MatchFeaturesFlann（LSH/KDTree 双路径，近似索引召回口径裁决：与精确 BF 允许分歧、已知对应硬断言）+ MatchFeaturesSymmetric（双向互为最近交叉校验）+ EstimateAffineFull（6 DOF estimateAffine2D，剪切恢复对照 Partial 4 DOF）；匹配 3 个为 Descriptors/OrbMatch 容器接口（v1 节点无法持有，C API only 同 ComputeFeature 先例）；节点 +2（fourier_spectrum/periodic_notch_filter，defect 双图输出待 ABI 扩展——无多图输出先例）→ 节点 102；测试 +62 用例（Image2DAlg_test 733/733） | ✅ 已闭环 |
| Point3DAlg 高级滤波 + 拟合扩展（批次 D 5.1 + 5.4 部分） | 1.7.0 无新导出：FilterCloud method 11=conditionalRemoval 复合条件（AND/OR 逐轴闭区间 ±inf 无界）12=medianFilter 13=gridMinimum（格网最低点地面提取）；FitModel method 7=parallelPlane 8=perpendicularPlane（SACMODEL_PARALLEL/PERPENDICULAR_PLANE，**轴约束简化契约 +Z 固定 + eps 5°**——FitModel 签名无 params 无法传任意轴，台阶/端面工业口径足够，任意轴待 v2/新接口）9=stick（SACMODEL_STICK，布局同 line3D）；节点 filter_cloud method 0~13（参数集 20→23）+ fit_model method 0~9 | ✅ 已闭环 |
| Image2DAlg 标定域扩展（批次 C 4.3/4.4 部分） | 2.7.0 新增 5 C API（C ABI 114→119，全部 C API only——标定域多数组/多位姿输入 v1 节点无法承载）：HandEyeCalibrate AX=XB（cv::calibrateHandEye，5 method TSAI/PARK/HORAUD/ANDREFF/DEVIGNAT，位姿 rvec+tvec 扁平数组，≥3 组位姿）/ ProjectPoints 3D→2D / UndistortImagePoints 迭代去畸变 / UndistortRectifyMap（CV_32FC1 位流契约——与 Remap map 输入对称，可直接喂 Remap）/ CalibReprojectionStats 逐点误差+mean/rms/max | ✅ 已闭环 |
| Point3DAlg 椭球拟合（批次 D 5.4 收官） | 1.8.0 无新导出：FitModel method 10 = ellipsoid（out_coeffs 12 值 [cx,cy,cz, a,b,c, rx,ry,rz]，半轴不排序随方向对应）——自研：9 点最小样本二次方程 SVD 零空间求解 + 特征分解椭球参数提取 + Sampson 一阶近似内点判定 + 手写 RANSAC（仅 RANSAC，fit 1/2 回退）；退化校验（半轴非正/共面采样跳过）| ✅ 已闭环 |
| Image2DAlg 2D 稳健拟合变体（批次 D 5.4 收官） | 2.8.0 新增 3 C API（C ABI 119→122）：FitLineRobust（cv::fitLine distType 全透传 L1/HUBER/WELSCH/FAIR/CAUCHY 等，param 开放，LineFit.rms 复算口径同 FitLine）+ FitEllipseAMS / FitEllipseDirect（cv 4.4.0 已有——4.5+ 函数在 4.4.0 同样存在，RotatedRect→EllipseFit 转换同 FitEllipse）；点集容器接口（xy 扁平数组）——节点化视 fit_circle_ex 先例 | ✅ 已闭环 |
| Point3DAlg 八叉树/体素空间检索（批次 B 3.4） | 1.8.0 新增 3 C API（C ABI 47→50）：OctreeVoxelSearch 体素检索（查询点所在体素全部点）/ OctreeBoxSearch 盒检索（轴对齐盒闭区间——KdTree 无对应查询）/ OctreeChangeDetection 双云变化检测（相对基准云新占体素索引，dists 恒 0 占位）——复用 §9.9 既有索引/距离输出通道与 FreeSearchResult（待开发清单旧注"索引数组需 ABI v2 blob"已过时，该通道 1.2.0 已存在）；底层 treeOctreeVoxelSearch/treeOctreeChangeDetection 既有、新增 treeOctreeBoxSearch（PCL 1.9 boxSearch 入参为 Eigen::Vector3f 非点型）；八叉树 KNN/半径与 KdTree 结果全同不重复封装；待开发清单原名 TreeOctree* 改 Octree*（对齐 §9.9 已发布命名）；节点 +3（octree_voxel_search/octree_box_search/octree_change_detection，双云输入先例 cloud_diff）→ 节点 102→105（point3d 30→33）；测试 +18 用例（A9b 段：同体素命中/空体素 0 成功/边界闭区间/dists 升序对应/变化检测新增点/in_base 空云全部新增/参数非法） | ✅ 已闭环 |
| Point3DAlg 八叉树/体素空间检索组（1.8.0，值守会话交付，归属注明；与上行"批次 B 3.4"为同一批交付的两个登记视角） | 3 新导出（C ABI 47→50）：OctreeVoxelSearch 体素检索 / OctreeBoxSearch 盒检索（底层新增 CloudProcessor::treeOctreeBoxSearch）/ OctreeChangeDetection 双云变化检测——复用 KnnSearch/RadiusSearch 的索引/距离输出通道与 FreeSearchResult 释放；comui 3 入口 + 3 node.json（point3d 33）+ verify_point3d.cmd 导出清单同步；测试 A9b 段（原登记曾重复两行，2026-11-22 盘点去重） | ✅ 已闭环 |
| Point3DAlg 深度图→点云（1.9.0，清单外） | 4 个新导出（C ABI 50→54）：`LoadDepthImage`（16 位 TIFF/PNG、32F TIFF → `Point3DAlg_DepthImage`；16S 按 -32768 判无效、16U 按 0 判无效（flags 可关）、浮点按非有限判无效，无效统一归一 NaN；标定优先取 LMI ImageDescription 键值（X/Y/ZResolution_mm + X/Y/ZOffset_mm + EqualIntervals），无则 GeoTIFF ModelPixelScale+ModelTiepoint（north-up，y 步距为负），皆无 → has_calib=0；路径 UTF-8 优先打开 + imdecode 解码，含中文文件名可用；依赖 OpenCV，无 OpenCV 构建 -9）/ `DepthImageToCloud`（容器自带标定一步出点云，has_calib≠1 → -3）/ `DepthToCloud`（底层：float 数组 + 显式参数，纯算术无 PCL/OpenCV）/ `FreeDepthImage`（释放容器）；实现 `src/Point3DAlg/facade/Point3DAlg_DepthIO.cpp`；自检 test3d_heightmap 6b/6c 段 55 项（换算口径/无效哨兵/标定优先级/GeoTIFF/Unit 非 mm/Y 非等距/PNG 往返/错误路径）；**真实数据实测**：10 个 LMI Gocator 16S LZW TIFF（960×1754）与 PIL 逐采样一致、点云与元数据公式偏差 < 2e-4 mm；**C API only**——ABI v1 图像通道 8 位会量化深度，节点化待 v2 | ✅ 已闭环 |
| Point3DAlg PCL 1.15.1 补缺 method 扩展（1.10.0，清单外） | 无新导出（`api.h` 42 导出不变；全库 73 个纯 C 名不变）：FilterCloud method 14~20（localMaximum 局部最高点剔除/frustumCulling 视锥裁剪/cropHull 任意多面体裁剪/modelOutlierRemoval 模型离群剔除/fastBilateral 快速双边平滑/shadowPoints 阴影点去除/voxelOcclusion 体素遮挡降采样——前三经 PCL 直调下沉 3DCore CloudFilterDown.cpp，模型离群仅开放免法线 7 模型且系数个数精确匹配（PCL 长度不符路径段错误，入口先拦 -3）、体素遮挡改逐点 occlusionEstimation 可见性口径（PCL occlusionEstimationAll 按其剔点为 no-op，实测确认））；ExtractCloud method 5=polygonalPrism 多边形棱柱提取（底面多边形+z_min/z_max 有向高度带，CloudSegmentDown.cpp）；SegmentCloud method 8=segmentDifferences 双云差异分割（**签名新增 other 基准云参数**，全部调用点同步）；节点声明 filter_cloud/extract_cloud/segment_cloud 的 method 上限与参数集同步 @comui-node 注释（部署侧 node.json 待宿主重生成）；自检 example_point3d 90 checks（新批 10a~10g/11/12 段成功路径+参数非法路径）；AI/recognition/tracking/ml/rgb 容器依赖项登记 docs/待开发接口.md §5.5（用户指示只登记不开发） | ✅ 已闭环 |
| Point3DAlg PCL 1.15.1 二批 + Open3D 对标批 method/策略扩展（1.11.0，清单外） | 无新导出（`api.h` 42 导出不变；全库 73 个纯 C 名不变）：FilterCloud method 21=morphological 点云形态学（op 0=open 1=close 2=dilate 3=erode + resolution 格窗边长；输出点数/点序不变仅改 z，背景抑制/载台剥离）/ 22=projectModel 任意模型投影（sac_model + 系数，与 method 17 同开放集——仅免法线的 7 种模型且系数个数精确匹配，输出=全部点投影、点数不变）；ExtractCloud method 6=boundaryPoints 边界点提取（radius + angle_deg 角度准则，法线内部 KNN 估计，输出边界点子云）；SegmentCloud method 9=otsuHeight Otsu 高度自动分割（自研 z 直方图类间方差最大化，bins 2~1024，恒 2 段：[0]=阈值以上 [1]=以下，空段照常入列）；Regist 策略 8=稳健 ICP Huber 核 / 9=稳健 ICP Tukey 核（自研 Open3D 口径——逐迭代中位距离截断 + 核权重 + 加权 SVD）；全部为既有接口的 method/策略枚举扩展（无新 C 导出，C ABI 53 不变）；回归 7 个 exe 全绿 | ✅ 已闭环 |
| Point3DAlg PCL 1.15.1 三批 + GD&T 简化口径 + 全局粗配准（1.12.0，清单外） | 无新导出（`api.h` 42 导出不变；全库 73 个纯 C 名不变；节点总数 34——本批只在既有节点上扩取值域，`fit_model`/`measure_cloud`/`manual_regist` 均非新节点）：FitModel method 12=quadricSurface 一般二次曲面（out_coeffs 10 值 θ=[a,b,c,f,g,h,p,q,r,d]，‖θ‖=1，方程 a·x²+b·y²+c·z²+2f·yz+2g·zx+2h·xy+2p·x+2q·y+2r·z+d=0；与 method 10 ellipsoid 共用 9 点最小样本 SVD 零空间 + Sampson 一阶近似 + 两轮内点精化内核，差别是**不做椭球合法性判定**——椭球/双曲面/抛物面/圆柱/圆锥/平面族全域；仅 RANSAC，fit 1/2 回退；θ 与 −θ 同曲面符号不稳定，调用方比较系数须容忍整体翻转）/ MeasureCloud method 8=parallelism 平行度 9=perpendicularity 垂直度（GD&T 简化口径：params=[基准面 a,b,c,d, 拟合阈值]=5 值，in=待评曲面点云，out 3 值 [角度偏差 deg, 待评面对自身拟合面残差峰峰值 pv, 内点数]；平行度=锐角夹角 θ∈[0,90]，垂直度=|90−θ|；**不自动合成"角度×跨度 + pv"总公差带、不判超差**（无公差输入通道，宿主侧自行组合））/ Regist 策略 10=GlobalFeature 全局特征粗配准（Open3D 对标：体素=voxel=max(0.5·max_corr,0.1) → 半径法线 r=5·voxel/k=30（NaN 特征拦截）→ FPFH → SAC-IA 采样一致性（sample spacing=voxel，对应距离阈=3·max_corr）；**不读 s->transform**，纯全局粗配准，结果接策略 1/3/7 精修；下采样后 <20 点或特征区分度不足 → -2/ALGO_ERR_EMPTY；PCL 1.15.1 无 FGR，4PCS/Super4PCS 未封装）；节点 fit_model method 上限 11→12 / measure_cloud 上限 7→9 + plane_params 语义扩为"基准面 4 值 + 阈值 1 值" / manual_regist 策略上限 9→10（@comui-node 注释同步，部署侧 node.json 待宿主重生成）；自检 example_point3d 124 checks（7b 二次曲面两段式+球面系数归一化比对+Sampson<1e-3、7c 平行度/垂直度三工况+4 条参数非法路径）；文档 接口文档.md/README.md/待开发接口.md/_coverage_matrix.md 同步 | ✅ 已闭环 |
| BusinessAlg BumpNgCheck（2026-12-10，清单外） | `BusinessAlg.dll` 导出 4→5（`Init`/`GetAbiVersion`/`GetBuildInfo`/`ComputeRegionRatio` 之外新增 `BumpNgCheck`）；纯跨维编排（基准/被测各一次 `Point3DAlg_DomeFit` 求 bump apex → `Point3DAlg_BumpCompare` XY 一对一配对 → 逐配对高度差 dh 按 `ng_threshold` 判 NG），本文件不含拟合/匹配算法；三路输出 = NG 差异点云（cloud 端口，z 为 dh 非绝对高度）+ 八个统计（走消息通道）；matched=0 为有效业务结论（rc=0）、「无效检测」另返回 2；`@comui-node` 标注从 `extern "C"` 守卫外移入守卫内并与导出表逐字一致；新增 `example/business/business_example.cpp` 48 断言 → 回归 9 个 exe / 821 断言；节点数不变（business 仍 2 个，未新增节点）

---
