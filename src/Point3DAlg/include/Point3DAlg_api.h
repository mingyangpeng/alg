#ifndef POINT3DALG_API_H
#define POINT3DALG_API_H

#include "AlgExport.h"
#include "AlgoTypes.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =====================================================================
 * Point3DAlg C API（1.1.0 起）
 *
 * 术语：本头文件历史称 3N 交错 float 布局为 "SoA"；严格术语应为 AoS
 *   （Array of Structures，一条记录存一个点的 x,y,z）。下文 "SoA" 仅作
 *   历史别名，一律指该交错布局，与文档 "交错 xyz（AoS）" 同义。
 *
 * 版本历史：
 *   1.0.0  ReadSickCloud / FreeBuffer（一步式 SICK 读取）
 *          （LoadSickConfig / SaveCloud / SaveDepth / SaveDepthView /
 *           DrawFovBoxes 见 Point3DAlg_SickReader.h，同期存在）
 *   1.1.0  版本/生命周期接口、通用点云容器、点云文件读写、滤波/裁剪/变换
 *          算子（PCL）、SICK 深层接口（句柄族，见 Point3DAlg_SickApi.h）
 *   1.2.0  P1 批次：通用几何拟合 FitModel、分割聚类 SegmentCloud、
 *          KNN/半径搜索 + FreeSearchResult、通用度量 MeasureCloud；
 *          P2 批次：法线估计 EstimateNormals、特征描述 ComputeFeature、
 *          关键点 DetectKeypoints、表面重建 ReconstructSurface + Mesh
 *          容器/FreeMesh、网格处理 MeshOp、3D→2D 桥接 CloudToHeightMap/
 *          HeightMapToCloud/ThicknessMap + HeightMap 容器/FreeHeightMap、
 *          多段点云 FreeClouds（全部 PCL 守卫，实现见 Point3DAlg_CloudOps.cpp）
 *   1.3.0  滤波拟合完善批（无新导出，既有签名扩展取值域）：
 *          FitModel method 5 = line3D 空间直线拟合（out_coeffs 6 值
 *          [px,py,pz, dx,dy,dz]，底层 CloudProcessor::fitLine3D，
 *          SACMODEL_LINE，三种 fit 均支持）；
 *          FilterCloud method 10 = approxVoxel 近似体素降采样
 *          （params [0]=leaf>0，底层 CloudProcessor::filterApproxVoxelGrid，
 *          PCL ApproximateVoxelGrid 大点云快速版）
 *   1.4.0  拟合族补全（无新导出，既有签名扩展取值域）：
 *          FitModel method 6 = torus 圆环面拟合（out_coeffs 8 值
 *          [cx,cy,cz, dx,dy,dz, R, r]，底层 CloudProcessor::fitTorus——
 *          PCL 1.9.1 只有 SACMODEL_TORUS 枚举、无模型类；1.15.1 补了模型类但
 *          SACSegmentation 未接该分支且残差依赖法线——本项目仍走自研：分布初值多候选 → LM
 *          数值雅可比精化，残差为点到环面面的精确距离；fit 0=RANSAC/
 *          1=MSAC 走随机采样+内点评分稳健层，fit 2=LMS 走确定性多候选
 *          LM 中值择优，三种 fit 均支持；剔除非有限点后 <8 点 → -2）
 *   1.5.0  GD&T 几何公差组（§9.10a，5 新导出——底层算子均为基础库
 *          既有实现，本版本只补 C 边界）：MeasureCircleRoundness 圆度 /
 *          MeasureCylinderForm 圆柱度 / MeasurePositionDeviation 位置度
 *          偏差表 / PlaneResiduals 平面有符号残差数组 /
 *          MeasurePointToMeshSignedDistance 点到闭合网格带符号距离
 *          （Mesh 面积/体积/无符号逐点距离已由 MeshOp op 3/4/5 覆盖，
 *          不重复）
 *   1.6.0  聚类/分割扩展（无新导出，既有签名扩展取值域）：
 *          SegmentCloud method 5 = conditionalEuclidean 条件欧氏聚类
 *          （params [tolerance,min,max,height_diff]；高度差约束连通，
 *          底层 CloudProcessor::segmentConditionalEuclidean——本层 SoA 容器
 *          无法传法线/颜色且需确定性洪泛（PCL 1.9.1 起就有可捕获参数的
 *          function 重载），KdTree+并查集手工实现）；
 *          method 6 = groundPlane 地面分割（params [window,slope,
 *          initial,max,cell]，底层 PCL ProgressiveMorphologicalFilter，
 *          本层组合管线直调）；method 7 = minCut 图割前景分割（params
 *          [sigma,weight,radius, 种子点 xyz...]，底层 PCL
 *          MinCutSegmentation extract，本层组合管线直调）。
 *          regionGrowingRGB（需 rgb 容器扩展）与 supervoxel（标签载荷
 *          需 ABI v2）暂缓，见待开发清单。
 *   1.7.0  滤波/拟合扩展 II（无新导出，既有签名扩展取值域）：
 *          FilterCloud method 11 = conditionalRemoval 复合条件去除
 *          （params [op,x_min,x_max,y_min,y_max,z_min,z_max]——op 0=AND
 *          三轴全满足才保留/1=OR 任一轴满足即保留，逐轴闭区间，±INFINITY
 *          = 该侧无界，非有限点恒剔除，底层 PCL ConditionalRemoval 组合
 *          管线直调）；method 12 = medianFilter 中值滤波（params [window]，
 *          PCL MedianFilter——1.9 硬性要求有序点云，本层按"1 列 × N 行"
 *          伪有序化呈递，窗口沿输入点序滑动、仅平滑 z）；method 13 =
 *          gridMinimum 格网最低点（params [cell]，PCL GridMinimum，每
 *          XY 格保留 z 最低点——地面提取）。
 *          FitModel method 7 = parallelPlane 平行平面（out_coeffs 4 值
 *          [a,b,c,d]，PCL SACMODEL_PARALLEL_PLANE——轴固定 +Z：法向 ⊥ Z
 *          的竖直平面/墙面，eps 固定 5°，任意轴待后续扩展）；method 8 =
 *          perpendicularPlane 垂直平面（[a,b,c,d]，SACMODEL_PERPENDICULAR_
 *          PLANE——法向 ∥ Z 的水平面/台面）。两者 PCL SACSegmentation
 *          组合管线直调（本层实现，不经 CloudProcessor fit*），三种 fit
 *          均支持；method 9 = stick 线段（out_coeffs 6 值 [px,py,pz,
 *          dx,dy,dz]，SACMODEL_STICK 有限长线段，布局同 line3D）——仅
 *          RANSAC（fit 1/2 回退，PCL stick 距离口径缺陷 1.9.1/1.15.1 同，
 *          见 9.7 支持度表），RANSAC 直调 + 内点 PCA 精化 + 本层点到线重选内点。
 *   1.8.0  八叉树/体素空间检索组（§9.9 扩展，3 新导出——复用既有
 *          索引/距离输出通道与 FreeSearchResult）：OctreeVoxelSearch
 *          体素检索（查询点所在体素内全部点，底层
 *          CloudProcessor::treeOctreeVoxelSearch）/ OctreeBoxSearch 盒
 *          检索（轴对齐盒内全部点，底层新增 treeOctreeBoxSearch）/
 *          OctreeChangeDetection 双云变化检测（相对基准云新占体素的点，
 *          底层 treeOctreeChangeDetection）。八叉树 KNN/半径与 KdTree
 *          版结果全同，不重复封装。
 *          FitModel method 10 = ellipsoid 椭球拟合（来源 批次 D 5.4：椭球
 *          拟合（自研）——PCL 无椭球模型（1.15.1 仅有 SACMODEL_ELLIPSE3D 椭圆，非椭球）：out_coeffs 12 值 [cx,cy,cz,
 *          a,b,c, rx,ry,rz, 保留×3]，半轴与主轴方向一一对应、不保证排序
 *          （特征分解自然顺序，本实现降序 a>=b>=c），rx,ry,rz = 把 +Z 轴
 *          转到第一半轴方向的 Rodrigues 旋转向量（右手系；仅 RANSAC，fit
 *          1/2 回退，参数被忽略）；最小样本 9 点，剔除非有限点后 <9 → -2；
 *          内点判定为 Sampson 一阶近似口径，见 9.7 支持度表）。
 *   1.9.0  深度图→点云四件套（§9.13a，4 新导出——出口总数见 README 实测口径）：
 *          LoadDepthImage —— 读 16 位 TIFF/PNG（32 位浮点 TIFF 亦支持）为
 *            Point3DAlg_DepthImage 容器：16 位有符号按 -32768 判无效
 *            （LMI Int16Raw 口径）、16 位无符号按 0 判无效、浮点按非有限判
 *            无效，无效点一律归一为 NaN；标定优先取 LMI ImageDescription
 *            键值（XResolution_mm 等 6 项 + EqualIntervals），无则取
 *            GeoTIFF ModelPixelScale/ModelTiepoint（north-up，y 步距为负），
 *            都没有则 has_calib=0。依赖 OpenCV 解码（路径按 ANSI→UTF-8
 *            两级打开、字节流走 imdecode），无 OpenCV 构建返 -9；
 *          DepthImageToCloud —— 用容器自带标定一步出点云（has_calib≠1 → -3）；
 *          DepthToCloud —— 底层：已解码 float 数组 + 显式换算参数，纯算术
 *            无 PCL/OpenCV，任何构建下都导出（SICK GetDepth / 外部深度图入口）。
 *          FreeDepthImage 释放容器。
 *          flags 位：DepthToCloud 的 ROW_DESC(1)/KEEP_ZERO(2)、LoadDepthImage
 *          的 NO_ZERO_INVALID(1)/FFFF_INVALID(2)，保留位置位 → -3。
 *          C API only——ABI v1 图像通道仅 8 位 BGRA，float/16 位深度经节点
 *          流转会被量化，节点化待 ABI v2（同 HeightMapToCloud 处境）。
 *   1.10.0 PCL 1.15.1 补全批（§9.6 Filter 扩 method 14~20、§9.8 Segment 扩
 *          method 8（签名加 other 入参——与 MeasureCloud 的双云通道同约定，
 *          其余 method 传 NULL）、§9.6b Extract 扩 method 5；无新导出，
 *          C ABI 不变）：
 *          FilterCloud method 14=localMaximum 局部最高点（PCL
 *          LocalMaximum——半径邻域内 z 严格最大者保留，凸起预筛）/
 *          15=frustumCulling 视锥裁剪（pose16+hfov+vfov+near+far+可选
 *          keep_inside）/ 16=cropHull 任意多面体裁剪（顶点+三角面+可选
 *          keep_inside，dim=3）/ 17=modelOutlierRemoval 按已知模型剔离群
 *          （sac_model 0..18 + 系数 + 阈值）/ 18=fastBilateral 快速双边
 *          平滑（sigma_s+sigma_r，"1 列×N 行"伪有序化同 method 12 先例；
 *          底层仅 XYZ/XYZRGB/XYZRGBA 预编译）/ 19=shadowPoints 阴影点去除
 *          （threshold+k，法线内部估计）/ 20=voxelOcclusion 体素遮挡感知
 *          降采样（leaf_size，剔除被遮挡自由空间体素内的点）；
 *          SegmentCloud method 8=segmentDifferences 双云差异分割（与基准云
 *          比对输出差异区——AOI 金标准比对的直接算子）；ExtractCloud
 *          method 5=polygonalPrism 多边形棱柱提取（底面多边形+高度带，
 *          台面上工件）。全部 PCL 直调下沉 3DCore（CloudFilterDown/
 *          CloudSegmentDown.cpp），C 层只做参数翻译。
 *   1.11.0 PCL 1.15.1 二批 + Open3D 对标批（§9.6 Filter 扩 method 21~22、
 *          §9.8 Segment 扩 method 9、§9.6b Extract 扩 method 6、Regist 扩
 *          策略 8~9；无新导出，C ABI 不变）：
 *          FilterCloud method 21=morphological 点云形态学（PCL
 *          applyMorphologicalOperator——op 0=open 1=close 2=dilate 3=erode
 *          + resolution 格窗边长；输出点数/点序不变仅改 z，背景抑制/载台
 *          剥离）/ 22=projectModel 任意 SAC 模型投影（PCL ProjectInliers——
 *          model+C 系数，与 method 17 同布局同开放集：仅免法线 7 模型且
 *          系数个数精确匹配；输出=全部点的投影，点数不变）；
 *          SegmentCloud method 9=otsuHeight Otsu 高度自动分割（自研——
 *          z 直方图类间方差最大化求阈值，恒 2 段：[0]=阈值以上 [1]=以下，
 *          空段照常入列；锡膏/叠层/工件-载具分离免手调阈值）；
 *          ExtractCloud method 6=boundaryPoints 边界点提取（PCL
 *          BoundaryEstimation——radius+angle_deg 角度准则，法线内部 KNN
 *          估计，输出=边界点子云；工件轮廓/孔边提取）；
 *          Regist 策略 8=稳健 ICP Huber 核 / 9=稳健 ICP Tukey 核（自研，
 *          Open3D robust kernel ICP 口径——逐迭代中位距离截断 + 核权重 +
 *          加权 SVD；PCL 1.15.1 无 ICP 稳健核直挂件）。全部为既有接口的
 *          method/策略枚举扩展。
 *   1.12.0 PCL 1.15.1 三批（§9.5 FitModel 扩 method 12、§9.10 MeasureCloud
 *          扩 method 8~9、Regist 扩策略 10；无新导出，C ABI 不变）：
 *          FitModel method 12=quadricSurface 一般二次曲面拟合（自研——
 *          θ=[a,b,c,f,g,h,p,q,r,d]（‖θ‖=1），方程
 *          a·x²+b·y²+c·z²+2f·yz+2g·zx+2h·xy+2p·x+2q·y+2r·z+d=0
 *          （设计行系数含 2 的约定）；9 点最小样本 SVD 零空间 + Sampson 一阶
 *          近似 + 两轮内点精化，与 method 10 共用内核但不做椭球合法性判定
 *          （椭球/双曲面/抛物面/圆柱/圆锥/平面族全域合法）；仅 RANSAC
 *          （fit 1/2 回退），不需要法线；输出 θ 本体而非点到面距离，θ 与 −θ
 *          同一曲面、符号不稳定；）
 *          MeasureCloud method 8=parallelism 平行度 / 9=perpendicularity
 *          垂直度（GD&T 形位公差——datum 入参给基准面法线 + 被测面拟合
 *          阈值内取点拟合；输出 3 值：角度偏差(deg)/残差峰峰值 pv/内点数）；
 *          Regist 策略 10=GlobalFeature 全局特征粗配准（体素下采样 + 半径
 *          法线 + FPFH + SAC-IA，不读 s->transform 初值，结果接 1/3/7 精修；
 *          PCL 1.15.1 无 FGR，故走 FPFH+SAC-IA 路线）。
 *
 * 错误码全局约定（§8.3）：
 *   点云计算族（LoadCloud/SaveCloudEx/Filter/Extract/Transform 等）：
 *     0 成功；-1 参数/空指针错误（含空点云输入）；-2 空结果/退化
 *     （含文件打不开/格式错误/无有效数据）；-3 参数越界（枚举/数值非法、
 *     params 数量或取值不符）；-4 内存分配失败；-99 PCL 异常（C 边界兜底）。
 *   SICK 读取族（既有 ReadSickCloud 与新句柄族）沿用各自已占用口径：
 *     ReadSickCloud：-1 参数错；-2 无 .dat；-3 帧号越界；-4 配置/数据错误。
 *     两者在同一 DLL 内并存，**调用方必须按接口查各自的错误码注释**，
 *     不得跨族套用（如 ReadSickCloud 的 -3 是"帧号越界"而非"参数越界"）。
 *
 * 依赖守卫：点云计算族依赖 PCL（经 shapely::CloudProcessor，点型固定
 *   pcl::PointXYZ），按 CMake PCL_FOUND 守卫——无 PCL 构建时整组符号
 *   **不编译进 DLL（不导出）**（与 tools/ 配准层同策略；错误码返回 -3 的
 *   降级方案不采用，避免与真实参数越界混淆）。SICK 族与版本/生命周期
 *   接口不依赖 PCL，任何构建下都存在。
 * ===================================================================== */

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.read_sick","name":"SICK 扫描读取","group":"IO","category":"源","description":"读取 SICK Ranger3 扫描文件夹（*.dat+*.xml+Scan3DPart*.json）生成点云(mm)，换算参数自动从数据文件读取"},
//   "method": "Point3DAlg_ReadSickCloud",
//   "inputs": [],
//   "params": [
//     {"name":"folder","label":"扫描数据文件夹","type":"path","default":"","description":"扫描数据文件夹（*.dat + *.xml + Scan3DPart*.json）；mm 换算参数自动从数据文件读取"},
//     {"name":"frame","label":"指定帧(-1=全部)","type":"int","default":-1,"min":-1,"description":"指定帧号（<0 = 全部帧合并）"}
//   ],
//   "outputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/facade/Point3DAlg_SickIO.cpp", "src/Point3DAlg/sick/Point3DAlg_SickReader.cpp", "src/Point3DAlg/include/Point3DAlg_SickReader.h", "src/CommonAlg/include/CommonAlg_Json.h", "third/nlohmann_json/single_include/nlohmann/json.hpp"], "includes": ["src","src/Point3DAlg/include","src/CommonAlg/include","third/nlohmann_json/single_include"]}
// }
// @comui-node-end

/* SICK Ranger3 扫描数据读取（一步式 C 接口）。
 * 类接口（推荐）见 include/Point3DAlg_SickReader.h，本接口内部同样走 SickReader。
 *
 * 功能：一次调用把 SICK 扫描文件夹（*.dat + 同名 .xml + Scan3DPart*.json）读成
 *   点云。边界：
 *   - 只读文件、**只出几何**——不返回深度图/强度通道/颜色法线，需要这些或需要
 *     多帧分开取数时改用类接口（SickReader::GetDepth/GetIntensity/
 *     GetCloudIntensity，见 include/Point3DAlg_SickReader.h）；
 *   - 不做配准/滤波/量测（后续链见 §7.5 配准、§9.6 滤波）；
 *   - **SICK 读取族错误码独立于点云计算族**：本接口的 -3 是"帧号越界"，
 *     不是"参数越界"，禁止跨族套用（见文件头 §错误码全局约定）。
 *
 * folder：扫描数据文件夹（*.dat + 同名 .xml + Scan3DPart*.json）。
 * frame：帧选择。<0 读取全部 .dat 文件；>=0 只读第 frame 帧（按文件名顺序，从 0 计）。
 * recipe_path / common_path：换算参数 json 路径。传 NULL 或空串 = 默认路径
 *   （recipe：Z:\Calibrate\3D\MtxJuxin60003D.dll.user.json，
 *    common：Z:\Juxin60003D_CommonParams.json）。提取不到必需值报错。
 *
 * 输出总览（一次调用全部回填）：
 *   out_xyz    点坐标（float × 3N，x/y/z 交错，点 i = xyz[3i..3i+2]），单位 mm；
 *              只含有效点（SICK 深度 0 的缺口不占位）。
 *   out_count  点数 N（单位：个）；N = 0 属**正常成功**（该帧全无效），此时
 *              out_xyz 为 0 长度缓冲，仍须 FreeBuffer 释放。
 * 内存所有权：out_xyz / out_count 都是必填出参（任一 NULL → -1）。
 *   out_xyz **由本函数 malloc（float × 3N）**，用 Point3DAlg_FreeBuffer 释放
 *   （NULL 安全）；out_count 为调用方栈上 int，本函数只写。
 * 失败状态（返回码 != 0 时逐输出被置成什么）：
 *   入口统一动作（任何路径最先执行）：*out_xyz = NULL；*out_count = 0。
 *   任何失败都保持这两个值——**不交付半截点云**；判成功请看返回码 0，不要
 *   只看 out_count。
 *
 * 错误码（SICK 读取族口径，与本文件其余"点云计算族"不同）：
 *   0 成功；
 *   -1 folder/out_xyz/out_count 为 NULL 或 folder 为空串；
 *   -2 文件夹内无 .dat；
 *   -3 **帧号越界**（frame >= .dat 文件数）；
 *   -4 配置/数据错误（recipe/common 缺必需值、.dat 解码失败、内存不足）；
 *      异常一律收口到 -4（不向 C 边界抛异常）。
 *
 * 调用链示例（完整链路：读 → 用（可直接喂各算子）→ FreeBuffer）：
 *   float* xyz = NULL;
 *   int n = 0;
 *   int rc = Point3DAlg_ReadSickCloud("D:/scan/part01", -1, NULL, NULL, &xyz, &n);
 *   if (rc == 0) { }   // 此时 xyz[3i..3i+2] 为 mm 口径点，可直接作 in 传给算子
 *   Point3DAlg_FreeBuffer(xyz);
 */
POINT3DALG_EXPORT int Point3DAlg_ReadSickCloud(const char* folder, int frame,
                                               const char* recipe_path, const char* common_path,
                                               float** out_xyz, int* out_count);

/* 释放库 malloc 的一维数值缓冲（ReadSickCloud 的 xyz、EstimateNormals 的
 * normals、ComputeFeature 的 features、PlaneResiduals 的 residuals、
 * MeasurePointToMeshSignedDistance 的 distances、MeshOp op 5/6/7 的 out_array
 * 等——凡 FreeCloud/FreeClouds/FreeMesh/FreeHeightMap/FreeSearchResult/
 * FreeDepthImage 之外的库分配缓冲都用它）。
 *
 * 功能：free 一个本库 malloc 的裸缓冲；只 free、**不回写调用方指针**（本函数
 *   拿不到指针变量的地址，释放后请自行置 NULL）。
 * 输出总览：**无输出端口**（void 返回，无出参）——释放结果只能靠调用方自己
 *   的指针变量体现。
 * 内存所有权：free 的正是本库 malloc 的缓冲；调用方自备缓冲**不得**用它释放
 *   （跨 CRT 释放会崩）。
 * 失败状态：无失败路径（NULL 直接返回），故无返回码；**重复释放同一指针属
 *   调用方错误**（本函数不做去重）。
 * 调用链示例（用完即放，随后手动置 NULL）：
 *   int rc = 0;
 *   float* res = NULL;
 *   Point3DAlg_PlaneResiduals(&in, plane, 4, &res, &rc);
 *   // ... 读 res[0..in.count-1] ...
 *   Point3DAlg_FreeBuffer(res);
 *   res = NULL;
 */
POINT3DALG_EXPORT void Point3DAlg_FreeBuffer(void* p);

/* =====================================================================
 * 版本与生命周期（1.1.0 新增，对齐 Image2DAlg）
 * ===================================================================== */

/* 返回 DLL 版本字符串（静态存储，调用方不得释放）。当前 "1.12.0"。
 *
 * 功能：查询本 DLL 的语义版本号（"X.Y.Z"），供宿主记录与兼容性判断。
 * 输出总览：返回值 = 静态 const char*（成功恒非 NULL，当前 "1.12.0"）。
 * 内存所有权：静态存储，**不要 free**；有效至进程结束。
 * 失败状态：无入参、无错误码，不存在失败路径。
 * 调用链示例：
 *   const char* ver = Point3DAlg_GetVersion();   // "1.12.0"
 */
POINT3DALG_EXPORT const char* Point3DAlg_GetVersion(void);

/* 返回本 DLL 编译时锁定的 ABI 版本（ALGO_ABI_VERSION，初始 1）。
 * 宿主/能力层 Init 握手逐项比对；不等即拒绝服务（REL4）。
 *
 * 功能：查询编译期锁定的 ABI 版本号（结构体布局契约版本），供握手比对。
 * 输出总览：返回值 = ABI 版本（uint32_t，当前 1；无量纲）。
 * 内存所有权：纯值返回，无缓冲、无需释放。
 * 失败状态：无入参、无错误码，不存在失败路径。
 * 调用链示例：
 *   if (Point3DAlg_GetAbiVersion() != host_abi) { }   // 握手失败，拒绝服务
 */
POINT3DALG_EXPORT uint32_t Point3DAlg_GetAbiVersion(void);

/* 返回构建信息静态字符串：编译器版本、运行时库、C++ 标准、第三方版本、ABI 版本。
 * 无需释放；同构建矩阵下 6 个 DLL 的串逐项一致（§3.4）。
 *
 * 功能：查询构建矩阵信息（编译器/运行时库/C++ 标准/第三方版本/ABI 版本），
 *   供现场问题定位。
 * 输出总览：返回值 = 静态 const char*（成功恒非 NULL，格式见实现）。
 * 内存所有权：静态存储，**不要 free**；有效至进程结束。
 * 失败状态：无入参、无错误码，不存在失败路径。
 * 调用链示例：
 *   printf("%s\n", Point3DAlg_GetBuildInfo());   // 现场报告可直接粘贴
 */
POINT3DALG_EXPORT const char* Point3DAlg_GetBuildInfo(void);

/* 初始化（宿主统一生命周期入口）：做一次 CommonAlg ABI 握手，不是空操作。
 * 返回 0 成功；CommonAlg 与本 DLL 期望不一致 → -3 ALGO_ERR_PARAM。
 *
 * 功能：宿主统一生命周期入口。本模块自身无全局状态，但会校验**依赖的
 *   CommonAlg**：GetAbiVersion() 是否等于本 DLL 编译期的 ALGO_ABI_VERSION，
 *   GetBuildInfo() 字符串是否与本 DLL 的 Point3DAlg_GetBuildInfo() 逐字相同
 *   （防新旧 DLL 混装导致跨模块结构体错位）。不一致即失败并写日志。
 * 输出总览：返回值 = 返回码（0 或 -3，无出参）。
 * 内存所有权：无缓冲、无需释放。
 * 失败状态：无「部分成功」——要么 0（握手通过），要么 -3（不一致）。
 *   **返回 -3 后不要继续调用本模块任何接口**：CommonAlg 可能已被错配的旧版
 *   占据，后续调用的结构体/枚举语义都不可信；应先修正部署目录后重试。
 * 错误码（本接口口径）：
 *   0 成功（CommonAlg ABI + 构建信息串均一致）；
 *   -3 CommonAlg_GetAbiVersion / CommonAlg_GetBuildInfo 返回与本 DLL 编译期
 *      期望不一致（详见日志）。
 * 调用链示例：
 *   int rc = Point3DAlg_Init();
 *   if (rc != 0) return rc;      // 握手失败：不再调用本模块任何接口
 *   // ... 业务调用 ...
 *   Point3DAlg_Cleanup();
 */
POINT3DALG_EXPORT int Point3DAlg_Init(void);

/* 清理（占位实现：无全局状态，空操作）。
 *
 * 功能：与 Init 配对的释放钩子（占位）；本模块无全局状态，故不做事。
 * 输出总览：**无输出端口**（void 返回）。
 * 内存所有权：无缓冲、无需释放。
 * 失败状态：不存在失败路径（无入参、无返回码）。
 * 调用链示例：见 Point3DAlg_Init（成对出现在进程退出前）。
 */
POINT3DALG_EXPORT void Point3DAlg_Cleanup(void);

/* =====================================================================
 * 通用点云容器（SoA 契约，与 ReadSickCloud 输出一致）
 * ===================================================================== */

/* 通用点云容器：xyz 为 3N 个 float，x/y/z 交错（点 i = xyz[i*3..i*3+2]）。
 * 由本库输出的 xyz 一律 malloc，用 Point3DAlg_FreeCloud 释放。
 * 调用方作为输出参数传入时无需预置字段（实现统一先清零再填充，
 * 不接管调用方预置的指针——重复传入旧指针属调用方泄漏）。 */
typedef struct Point3DAlg_PointCloud {
    float* xyz;    /* 3N，x/y/z 交错 */
    int    count;  /* 点数 N */
} Point3DAlg_PointCloud;

/* owning 句柄保持独立定义（§4.3）：不与 AlgoCloudView/Span typedef 合并。
 * 布局契约：16 B，xyz 偏移 0，count 偏移 sizeof(void*) == 8。 */
ALGO_STATIC_ASSERT(sizeof(Point3DAlg_PointCloud) == 16, "Point3DAlg_PointCloud must be 16B");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_PointCloud, xyz) == 0, "Point3DAlg_PointCloud.xyz offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_PointCloud, count) == sizeof(void*),
                   "Point3DAlg_PointCloud.count offset");

/* 释放 Point3DAlg_PointCloud（NULL 安全）：free xyz 后把两个字段清零。
 * 只用于本库分配的缓冲；调用方自备缓冲不得用它释放。
 *
 * 功能：释放库 malloc 的 xyz 并复位容器（xyz=NULL、count=0）；可重复调用
 *   （第二次因 xyz 已是 NULL 变成空操作）。
 * 输出总览：**无输出端口**（void 返回）——容器是入参兼被复位对象。
 * 内存所有权：free 的正是本库 malloc 的 xyz；调用方自备缓冲不得用它释放。
 * 失败状态：无失败路径（NULL 直接返回），故无返回码。
 * 调用链示例（FreeCloud 自带清零，无需再手动置 NULL）：
 *   Point3DAlg_PointCloud cloud = {0};
 *   Point3DAlg_LoadCloud("part.ply", 0, &cloud);
 *   // ... 用 cloud ...
 *   Point3DAlg_FreeCloud(&cloud);   // cloud.xyz = NULL, cloud.count = 0
 */
POINT3DALG_EXPORT void Point3DAlg_FreeCloud(Point3DAlg_PointCloud* cloud);

/* =====================================================================
 * 点云文件读写（1.1.0 新增；封装 shapely::CloudIO，点型 pcl::PointXYZ）
 * ===================================================================== */

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.load_cloud","name":"点云文件加载","group":"IO","category":"源","description":"加载 PCD/PLY/TXT/MESH 点云文件：TXT 每行 x<分隔符>y<分隔符>z，'#' 注释行跳过、非数字/NaN/Inf 行整行跳过；MESH 按扩展名读 OBJ/STL/带面 PLY 的顶点；点数并入节点消息"},
//   "method": "Point3DAlg_LoadCloud",
//   "inputs": [],
//   "params": [
//     {"name":"path","label":"点云文件路径","type":"path","default":"","description":"点云文件路径（.pcd / .ply / .txt / .obj / .stl）"},
//     {"name":"type","label":"文件类型","type":"int","default":0,"min":0,"max":3,"description":"0=PCD(PCL 原生) 1=PLY 2=TXT(每行 x<分隔符>y<分隔符>z) 3=MESH(按扩展名读 OBJ/STL/带面 PLY 顶点)"},
//     {"name":"delimiter","label":"TXT分隔符","type":"text","default":"","description":"仅 TXT 生效：字段分隔符（如 \" \" 或 \",\"；空 = 按连续空白切分）"}
//   ],
//   "outputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudIO.h", "src/Shapely3DCore/src/l4_boundary/CloudIO.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.load_mesh","name":"网格文件加载","group":"IO","category":"源","description":"加载三角网格文件（OBJ/STL/带面 PLY）并提取顶点为点云：按扩展名自动分派（大小写不敏感），OBJ 取 v 行顶点、STL 取三角面顶点（二进制/ASCII 自动识别）、带面 PLY 只读 vertex 元素忽略 face 元素；坐标单位与原文件一致（mm），点数并入节点消息"},
//   "method": "Point3DAlg_LoadCloud",
//   "inputs": [],
//   "params": [
//     {"name":"path","label":"网格文件路径","type":"path","default":"","description":"三角网格文件路径（.obj / .stl / .ply，按扩展名分派格式）"}
//   ],
//   "outputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudIO.h", "src/Shapely3DCore/include/CloudIO_impl.h", "src/Shapely3DCore/src/l4_boundary/CloudIO.cpp"], "includes": ["src","src/Shapely3DCore/include","src/Point3DAlg/include"]}
// }
// @comui-node-end

/* 加载点云文件。
 *
 * 功能：把点云/网格文件读成点云容器（PCD/PLY/TXT 直读；OBJ/STL/带面 PLY
 *   取顶点）。边界：
 *   - 只读文件与解析，**不做去重/降采样/滤波/配准**（STL/OBJ 按面存储的重复
 *     顶点需要时用 FilterCloud method 5 去重）；
 *   - 只出坐标——**无颜色/法线/强度通道**；单位原样透传（本项目惯例 mm）；
 *   - type=3 只取顶点、**丢弃面片**（要网格请走 ReconstructSurface/MeshOp）。
 * path：文件路径（ANSI，与既有 SaveCloud 一致）。
 * type：0=PCD（PCL 原生）1=PLY 2=TXT（每行 "x<分隔符>y<分隔符>z"）
 *       3=MESH（三角网格顶点转点云，见下）。
 * delimiter：仅 TXT 生效——字段分隔符（如 " " / "," / "\t"）；NULL 或空串 =
 *   按连续空白切分（CloudIO 语义）；'#' 开头行跳过；非数字/NaN/Inf 行整行跳过；
 *   PCD/PLY/MESH 时忽略。
 * type=3（MESH）：按扩展名分派（大小写不敏感）——
 *   .obj → 取 OBJ 的 v 行顶点；.stl → 取 STL 三角面顶点（二进制/ASCII 自动
 *   识别，按面存储故含重复顶点，需要时用 FilterCloud method 5 去重）；
 *   .ply → PCL PLY reader 只读 vertex 元素、忽略 face 元素（即带面 PLY）。
 *   顶点顺序 = 文件内顺序，坐标单位与原文件一致（本项目惯例 mm）。
 * 输出总览：
 *   out->xyz    点坐标（float × 3N，x/y/z 交错，点 i = xyz[3i..3i+2]），单位与
 *               原文件一致（本项目惯例 mm）。
 *   out->count  点数 N（>=1；0 个有效点 → -2，不交付空云）。
 * 内存所有权：out 为调用方栈上结构体，其 xyz **由本库 malloc** —— 成功（含
 *   后续失败）都必须用 Point3DAlg_FreeCloud(out) 释放；调用方自备缓冲不得用它
 *   释放。path/delimiter 只读，本函数不接管。
 * 失败状态：入口先 ResetOut(out)（xyz=NULL、count=0）——**调用前 out 中若有
 *   旧缓冲须先自行 FreeCloud**（清零会丢指针）；任何失败都保持全零状态。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 path/out 为 NULL、path 空串；
 *   -2 文件打不开（不存在/无权限）、格式错误、无有效数据行（CloudIO 统一
 *      返回 nullptr，本层不再细分）；MESH 时另含网格无有效顶点/无有效面；
 *   -3 type 不是 0/1/2/3；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 *
 * 调用链示例（完整链路：加载 → 用 → FreeCloud）：
 *   // type=0 加载 PCD（delimiter 传 NULL）
 *   Point3DAlg_PointCloud cloud0 = {0};
 *   int r0 = Point3DAlg_LoadCloud("scan.pcd", 0, NULL, &cloud0);
 *   Point3DAlg_FreeCloud(&cloud0);
 *   // type=1 加载 PLY
 *   Point3DAlg_PointCloud cloud1 = {0};
 *   int r1 = Point3DAlg_LoadCloud("scan.ply", 1, NULL, &cloud1);
 *   Point3DAlg_FreeCloud(&cloud1);
 *   // type=2 加载 TXT，分隔符逗号（传空串 = 按连续空白切分）
 *   Point3DAlg_PointCloud cloud2 = {0};
 *   int r2 = Point3DAlg_LoadCloud("scan.txt", 2, ",", &cloud2);
 *   Point3DAlg_FreeCloud(&cloud2);
 *   // type=3 加载 MESH（.obj/.stl/带面 .ply 按扩展名分派，取顶点为点云）
 *   Point3DAlg_PointCloud cloud3 = {0};
 *   int r3 = Point3DAlg_LoadCloud("part.stl", 3, NULL, &cloud3);
 *   Point3DAlg_FreeCloud(&cloud3);
 */
POINT3DALG_EXPORT int Point3DAlg_LoadCloud(const char* path, int type,
                                           const char* delimiter,
                                           Point3DAlg_PointCloud* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.save_cloud_ex","name":"点云文件保存","group":"IO","category":"输出","description":"保存点云到文件（PCD/PLY/TXT 泛化版，load_cloud 的反向闭环：处理结果落盘交付）：type 0=PCD（恒二进制）1=PLY（binary 参数生效）2=TXT（恒文本，分隔符固定单空格）；无输出端口，落盘确认（点数/格式/路径）并入节点消息"},
//   "method": "Point3DAlg_SaveCloudEx",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"path","label":"保存路径","type":"path","default":"","description":"输出文件路径（必填；目录不存在/无权限/磁盘满报保存失败）"},
//     {"name":"type","label":"文件类型","type":"int","default":1,"min":0,"max":2,"description":"0=PCD(PCL 原生，恒二进制) 1=PLY 2=TXT(每行 \"x y z\" 单空格分隔)"},
//     {"name":"binary","label":"二进制(仅PLY生效)","type":"int","default":1,"min":0,"max":1,"description":"1=二进制 0=ASCII；仅 PLY 生效（PCD 恒二进制、TXT 恒文本，其他值按 0 处理）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudIO.h", "src/Shapely3DCore/src/l4_boundary/CloudIO.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* 保存点云文件（既有 Point3DAlg_SaveCloud 只写 PLY，本接口为泛化版）。
 * path：文件路径（ANSI）。
 * type：0=PCD 1=PLY 2=TXT。
 * cloud：输入点云（只读；xyz 为 NULL 或 count<=0 视为空点云）。
 * binary：1=二进制 0=ASCII。**仅 PLY 生效**（PCD 恒二进制——CloudIO::ioSavePCD
 *   用 savePCDFileBinary；TXT 恒文本，分隔符固定为单个空格）。其他值按 0
 *   （ASCII）处理。
 * 功能：把点云落盘（LoadCloud 的反向闭环）。边界：本接口**没有输出端口**——
 *   只产生文件副作用，不回传任何数据；cloud 只读，不改点、不改顺序。
 *   落盘格式差异见上（PCD 恒二进制 / TXT 恒文本单空格 / binary 仅 PLY 生效）。
 *
 * 输出总览：**无输出端口**（节点 outputs 为空）。成功判定只看返回码 0，没有
 *   可回填的字段；需要核对落盘结果就重新 LoadCloud 读回。
 * 内存所有权：只读入参 cloud，本函数不 malloc、不接管任何缓冲，调用方无需释放。
 * 失败状态：无出参可置——返回码是唯一结果。**失败后目标文件可能不存在或处于
 *   半写状态**（写入中途失败），调用方不得假设文件完整，交付前须自行删除/重写。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 path/cloud 为 NULL、path 空串、空点云（xyz NULL 或 count<=0）；
 *   -2 写文件失败（路径不存在/无权限/磁盘满）或格式器拒绝；
 *   -3 type 不是 0/1/2；
 *   -99 PCL 异常。
 *
 * 调用链示例（完整链路：处理产物 → 落盘 → 返回码即结论）：
 *   // cloud 为已有点云；type=0 写 PCD（恒二进制，binary 传 0 被忽略）
 *   int r0 = Point3DAlg_SaveCloudEx("out.pcd", 0, &cloud, 0);
 *   // type=1 写 PLY：binary=1 二进制 / binary=0 ASCII（仅 PLY 生效）
 *   int r1 = Point3DAlg_SaveCloudEx("out_binary.ply", 1, &cloud, 1);
 *   int r2 = Point3DAlg_SaveCloudEx("out_ascii.ply", 1, &cloud, 0);
 *   // type=2 写 TXT（恒文本，单空格分隔，binary 传 0 被忽略）
 *   int r3 = Point3DAlg_SaveCloudEx("out.txt", 2, &cloud, 0);
 */
POINT3DALG_EXPORT int Point3DAlg_SaveCloudEx(const char* path, int type,
                                             const Point3DAlg_PointCloud* cloud,
                                             int binary /*0=ASCII 1=二进制（仅 PLY 生效）*/);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.filter_cloud","name":"点云滤波","group":"3D 点云","category":"处理","description":"点云滤波/降采样（PCL，method 0~22 全量）：体素质心/随机/等间隔/最远点采样、剔除非有限点、去重、直通/条件滤波、统计/半径离群剔除、近似体素降采样、复合条件滤波（1.7.0）、中值滤波（1.7.0）、格网最低点（1.7.0）、局部最高点剔除/视锥裁剪/任意多面体裁剪/模型离群剔除/快速双边平滑/阴影点去除/体素遮挡降采样（1.10.0）、点云形态学/任意模型投影（1.11.0）；未用参数保持默认跳过；输出无颜色（查看器按高度伪彩上色），in/out 点数并入节点消息"},
//   "method": "Point3DAlg_FilterCloud",
//   "inputs": [
//     {"name":"输入","type":"cloud"}
//   ],
//   "params": [
//     {"name":"method","label":"滤波方法","type":"int","default":0,"min":0,"max":22,"description":"0=voxel体素质心降采样 1=random随机采样 2=uniform等间隔采样 3=farthest最远点采样 4=removeNonFinite剔除非有限点 5=removeDuplicates去重 6=passThrough直通滤波 7=statisticalOutlier统计离群剔除 8=radiusOutlier半径离群剔除 9=conditionalXYZ条件滤波 10=approxVoxel近似体素降采样（大点云快速） 11=conditionalRemoval复合条件滤波（1.7.0，cond_op+六值区间，闭区间） 12=medianFilter中值滤波（1.7.0） 13=gridMinimum格网最低点（1.7.0，地面提取） 14=localMaximum局部最高点剔除（1.10.0） 15=frustumCulling视锥裁剪（1.10.0） 16=cropHull任意多面体裁剪（1.10.0） 17=modelOutlierRemoval模型离群剔除（1.10.0） 18=fastBilateral快速双边平滑（1.10.0） 19=shadowPoints阴影点去除（1.10.0） 20=voxelOcclusion体素遮挡降采样（1.10.0） 21=morphological点云形态学（1.11.0） 22=projectModel任意模型投影（1.11.0）"},
//     {"name":"leaf_size","label":"体素边长(method 0/10)","type":"number","default":0.01,"min":0.0001,"max":1000000,"description":"method 0/10：体素边长（三轴同值，>0；method 0 每格输出质心，method 10 近似体素）"},
//     {"name":"min_points_per_voxel","label":"格最少点数(method 0)","type":"number","default":0,"min":0,"max":1000000,"description":"method 0 可选：每体素最少点数（0 = 不过滤）"},
//     {"name":"sample_size","label":"采样点数(method 1)","type":"number","default":10000,"min":1,"max":100000000,"description":"method 1：随机采样目标点数（>= 点数时返回副本）"},
//     {"name":"seed","label":"随机种子(method 1)","type":"number","default":0,"min":0,"max":2147483647,"description":"method 1 可选：随机种子（固定可复现）"},
//     {"name":"every_k","label":"间隔k(method 2)","type":"number","default":10,"min":1,"max":1000000,"description":"method 2：每 k 点保留 1 个（>0）"},
//     {"name":"num_samples","label":"采样点数(method 3)","type":"number","default":10000,"min":1,"max":100000000,"description":"method 3：最远点采样目标点数"},
//     {"name":"start_index","label":"首采样点(method 3)","type":"number","default":0,"min":0,"max":100000000,"description":"method 3 可选：首采样点索引（默认 0）"},
//     {"name":"tolerance","label":"去重容差(method 5)","type":"number","default":0,"min":0,"max":1000000,"description":"method 5 可选：去重容差（0 = 坐标完全相等才去重）"},
//     {"name":"field","label":"滤波字段(method 6)","type":"int","default":2,"min":0,"max":2,"description":"method 6：直通滤波字段 0=x 1=y 2=z"},
//     {"name":"limit_min","label":"下限(method 6)","type":"number","default":-1000000,"min":-1000000,"max":1000000,"description":"method 6：保留 [下限,上限] 闭区间（默认全量 = 不裁）"},
//     {"name":"limit_max","label":"上限(method 6)","type":"number","default":1000000,"min":-1000000,"max":1000000,"description":"method 6：上限（min > max 报参数错）"},
//     {"name":"mean_k","label":"近邻个数(method 7)","type":"number","default":10,"min":1,"max":1000,"description":"method 7：统计离群剔除的近邻个数（>=1）"},
//     {"name":"std_dev_mul","label":"标准差倍数(method 7)","type":"number","default":1.0,"min":0,"max":100,"description":"method 7：距离均值超过 倍数×σ 判离群（典型 1~2）"},
//     {"name":"radius","label":"搜索半径(method 8)","type":"number","default":0.5,"min":0.0001,"max":1000000,"description":"method 8：半径离群剔除的搜索半径（>0）"},
//     {"name":"min_neighbors","label":"最少邻居(method 8)","type":"number","default":10,"min":0,"max":1000000,"description":"method 8：半径内邻居数低于该值的点剔除"},
//     {"name":"x_min","label":"X下限(method 9)","type":"number","default":-1000000,"min":-1000000,"max":1000000,"description":"method 9：条件滤波 x 下限（开区间，默认全量 = 不裁）"},
//     {"name":"x_max","label":"X上限(method 9)","type":"number","default":1000000,"min":-1000000,"max":1000000,"description":"method 9：x 上限（任一 min>max 报参数错）"},
//     {"name":"y_min","label":"Y下限(method 9)","type":"number","default":-1000000,"min":-1000000,"max":1000000,"description":"method 9：y 下限"},
//     {"name":"y_max","label":"Y上限(method 9)","type":"number","default":1000000,"min":-1000000,"max":1000000,"description":"method 9：y 上限"},
//     {"name":"z_min","label":"Z下限(method 9)","type":"number","default":-1000000,"min":-1000000,"max":1000000,"description":"method 9：z 下限"},
//     {"name":"z_max","label":"Z上限(method 9/11)","type":"number","default":1000000,"min":-1000000,"max":1000000,"description":"method 9：z 上限（开区间，不含）；method 11：z 上界（闭区间，含；大于该值的点被剔除）"},
//     {"name":"cond_op","label":"条件组合(方法11)","type":"number","default":0,"min":0,"max":1,"description":"method 11：0=AND 三轴全部满足才保留 1=OR 任一轴满足即保留（复用方法 9 的六值区间参数，闭区间，±inf 无界）"},
//     {"name":"median_window","label":"中值窗口(方法12)","type":"number","default":5,"min":3,"max":1000,"description":"method 12：中值滤波窗口（>=3，偶数自动 +1；椒盐噪声/有序点云平滑）"},
//     {"name":"grid_cell","label":"格网边长(方法13)","type":"number","default":1.0,"min":0.0001,"max":1000000,"description":"method 13：格网边长（>0，与坐标同单位；每格保留 z 最低点——地面提取）"},
//     {"name":"lm_radius","label":"邻域半径(方法14)","type":"number","default":1.0,"min":0.0001,"max":1000000,"description":"method 14：局部最高点剔除的 XY 投影半径（>0，与坐标同单位；半径圆柱内 z 最大的点被剔除）"},
//     {"name":"frustum_pose","label":"相机位姿(方法15)","type":"text","default":"1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1","description":"method 15：4x4 行主序相机位姿（相机→世界）16 值逗号分隔；旋转第 1 列 = 视线方向（PCL X 前/Y 上/Z 右约定）"},
//     {"name":"hfov","label":"水平视场角(方法15)","type":"number","default":60,"min":0.0001,"max":179.9,"description":"method 15：水平视场角（度，0<hfov<180）"},
//     {"name":"vfov","label":"垂直视场角(方法15)","type":"number","default":45,"min":0.0001,"max":179.9,"description":"method 15：垂直视场角（度，0<vfov<180）"},
//     {"name":"near_d","label":"近平面距离(方法15)","type":"number","default":0,"min":0,"max":1000000,"description":"method 15：近平面距离（>=0，0=不设近平面→四棱锥）"},
//     {"name":"far_d","label":"远平面距离(方法15)","type":"number","default":100,"min":0.0001,"max":1000000,"description":"method 15：远平面距离（> near）"},
//     {"name":"keep_inside","label":"保留内侧(方法15/16)","type":"int","default":1,"min":0,"max":1,"description":"method 15/16：1=保留视锥/多面体内（默认） 0=反选保留外侧"},
//     {"name":"hull_vertices","label":"多面体顶点(方法16)","type":"text","default":"0,0,0,1,0,0,1,1,0,0,1,0,0,0,1","description":"method 16：顶点 xyz 三元组逗号分隔（>=4 个顶点；闭合多面体，凸/凹均可）"},
//     {"name":"hull_faces","label":"多面体面索引(方法16)","type":"text","default":"0,1,2,0,2,3,0,1,4,1,2,4,2,3,4,3,0,4","description":"method 16：逐面 3 个顶点索引逗号分隔（每面三角面，索引 < 顶点数）"},
//     {"name":"sac_model","label":"模型枚举(方法17/22)","type":"int","default":0,"min":0,"max":15,"description":"method 17/22：PCL SacModel 枚举（仅开放免法线 7 个）0=PLANE 1=LINE 2=CIRCLE2D 4=SPHERE 8=PARALLEL_LINE 9=PERPENDICULAR_PLANE 15=PARALLEL_PLANE（其余 → -3）"},
//     {"name":"model_coeffs","label":"模型系数(方法17/22)","type":"text","default":"0,0,1,0","description":"method 17/22：模型系数逗号分隔（平面 4 值 ax+by+cz+d=0；线 6、圆 2D 3、球 4；个数须与 sac_model 精确匹配，不符 → -3）；method 22 把全部点投影到该模型（输出点数不变）"},
//     {"name":"model_threshold","label":"距离阈值(方法17)","type":"number","default":0.5,"min":0.0001,"max":1000000,"description":"method 17：到模型的距离阈值（>0，阈值内保留）"},
//     {"name":"sigma_s","label":"空间核带宽(方法18)","type":"number","default":1.0,"min":0.0001,"max":1000000,"description":"method 18：快速双边滤波空间核带宽（>0，与坐标同单位）"},
//     {"name":"sigma_r","label":"值域核带宽(方法18)","type":"number","default":0.1,"min":0.0001,"max":1000000,"description":"method 18：快速双边滤波值域核带宽（>0，与 z 同单位）"},
//     {"name":"shadow_threshold","label":"阴影阈值(方法19)","type":"number","default":0.05,"min":0.0001,"max":1000000,"description":"method 19：阴影点去除阈值（>0，法线与视向点积绝对值低于该值判阴影）"},
//     {"name":"shadow_k","label":"法线近邻数(方法19)","type":"int","default":10,"min":3,"max":1000,"description":"method 19：内部法线估计的 KNN 数（>=3）"},
//     {"name":"occ_leaf","label":"体素边长(方法20)","type":"number","default":0.5,"min":0.0001,"max":1000000,"description":"method 20：体素遮挡降采样的体素边长（>0；从原点 (0,0,0) 做射线可见性判定，保留各视线方向第一层表面点）"},
//     {"name":"morph_op","label":"形态学操作(方法21)","type":"int","default":0,"min":0,"max":3,"description":"method 21：0=open 开运算（先去小峰） 1=close 闭运算（先填小坑） 2=dilate 膨胀 3=erode 腐蚀（其余 → -3）"},
//     {"name":"morph_resolution","label":"形态学格窗(方法21)","type":"number","default":0.1,"min":0.0001,"max":1000000,"description":"method 21：格窗边长（>0，与坐标同单位；XY 分格后对窗内 z 做最小/最大替换，点数与点序不变仅改 z）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* =====================================================================
 * 点云滤波与降采样（1.1.0 新增；封装 CloudProcessor::filter*，点型 PointXYZ；
 * method 11/12/13 为 1.7.0、14~20 为 1.10.0、21/22 为 1.11.0 新增。1.7.0 那三个
 * 曾在 api 层直调 PCL 组合管线，现已下沉 Shapely3DCore（CloudFilterDown.cpp：
 * filterConditionalRemoval / filterMedianFilter / filterGridMinimum）；14~22
 * 同样走 3DCore 包装，见逐 method 注）
 *
 * 功能：按 method 做一次滤波/降采样，输出新点云。边界：
 *   - 只滤波，**不做配准/拟合/量测/分割**（见 §7.5 / §9.7 / §9.10 / §9.8）；
 *   - 坐标语义：剔除/下采样类（0~11、13~17、19、20）输出点是输入点的子集
 *     副本，坐标逐位不变；**只有改值类会重写坐标**——12（中值）与 18（双边）
 *     与 21（形态学）仅重写 z（x/y 原值保留），22（模型投影）重写三轴但点数
 *     与点序不变（逐点投影，N 进 N 出）；
 *   - 法线：**只有 19（shadowPoints）需要法线**，内部按 [1]=k 自动估计，调用方
 *     无需准备；8/14/17/20/22 只用到坐标，不建法线索引；
 *   - 只输出点坐标——无颜色/法线通道（点型固定 PointXYZ）。
 * 输入契约（method 与 params 布局表；params 为 double 数组，param_count = 有效个数；
 * param_count 少于"必填"数或超出"必填+可选"数 → -3；可选参数靠把数组
 * 加长到对应索引传入真实值，不传（数组更短）用默认值，不用 0/NaN 占位）：
 *   method  语义                params 布局
 *   0  voxel 体素质心降采样    [0]=leaf_size 体素边长（三轴同值，>0）
 *                              [1]=min_points_per_voxel 可选（>=0，默认
 *                              0=不过滤；<0 → -3）
 *                              param_count ∈ [1,2]
 *   1  random 随机采样         [0]=sample_size 目标点数（>0；>=点数时返回
 *                              副本）
 *                              [1]=seed 可选（随机种子，>=0，默认 0）
 *                              param_count ∈ [1,2]
 *   2  uniform 等间隔采样      [0]=every_k 每 k 点保留 1 个（>0）  param_count == 1
 *   3  farthest 最远点采样     [0]=num_samples 目标点数（>0）
 *                              [1]=start_index 可选（首采样点索引，>=0，
 *                              默认 0）
 *                              param_count ∈ [1,2]
 *   4  removeNonFinite         无参数（剔除 NaN/Inf 点）          param_count == 0
 *   5  removeDuplicates        [0]=tolerance 可选（去重容差，默认 0=坐标完全相等）
 *                              param_count ∈ [0,1]
 *   6  passThrough 直通滤波    [0]=field 字段号（0=x 1=y 2=z）
 *                              [1]=limit_min 下限  [2]=limit_max 上限
 *                              （保留 [min,max] 闭区间；min>max → -3）
 *                              param_count == 3
 *   7  statisticalOutlier      [0]=mean_k 近邻个数（>=1）
 *                              [1]=std_dev_mul 标准差倍数（>=0）
 *                              param_count == 2
 *   8  radiusOutlier           [0]=radius 搜索半径（>0）
 *                              [1]=min_neighbors 最少邻居数（>=0）
 *                              param_count == 2
 *   9  conditionalXYZ 条件滤波 [0..5]=x_min,x_max,y_min,y_max,z_min,z_max
 *                              （开区间 (min,max)，GT/LT 严格比较；任一
 *                              min>max → -3）                    param_count == 6
 *   10 approxVoxel  近似体素降采样（1.3.0 新增；PCL ApproximateVoxelGrid，
 *                              大点云快速，格点质心与 method 0 可有微小偏差）
 *                              [0]=leaf 体素边长（>0）            param_count == 1
 *                              （param_count 仅做下限校验：<1 → -3；>1 不
 *                              拦截、多余忽略——实现较"超出即 -3"总则宽松，
 *                              漂移登记见交付报告）
 *   11 conditionalRemoval  [0]=op 复合方式（0=AND 三轴全满足才保留，
 *      复合条件去除        1=OR 任一轴满足即保留；其余 → -3）
 *      （1.7.0 新增）      [1..6]=x_min,x_max,y_min,y_max,z_min,z_max
 *                              逐轴闭区间保留条件。±INFINITY = 该侧无界：
 *                              min 侧仅接受有限值或 -INFINITY、max 侧仅
 *                              接受有限值或 +INFINITY（NaN/方向错误的
 *                              INFINITY → -3）；每轴有限值时 min>max → -3。
 *                              非有限点（NaN/Inf）恒剔除。闭区间实现：PCL 比较
 *                              子（GT/LT）为严格大于/小于，以 ε=1e-6 补偿
 *                              （min 侧 GT(min−ε)、max 侧 LT(max+ε)——
 *                              恰好等于 min/max 的点保留，min/max 界外
 *                              ε 内的边缘带也保留）
 *                              param_count == 7
 *   12 medianFilter 中值滤波 [0]=window 窗口（>=3，奇数；偶数自动 +1，
 *      （1.7.0 新增）      <3 → -3）                            param_count == 1
 *                              PCL MedianFilter——1.9 硬性要求有序点云
 *                              （无序输入报错空出），本层按"1 列 × N 行"
 *                              伪有序化呈递：窗口沿输入点序滑动、仅平滑
 *                              z（x/y 保持不变）；非有限中心点原样保留，
 *                              非有限邻点不参与取中值。椒盐噪声/平滑
 *   13 gridMinimum 格网最低点 [0]=cell 格网边长（>0，<=0 → -3）
 *      （1.7.0 新增）      param_count == 1
 *                              PCL GridMinimum——XY 平面分格，每格保留
 *                              z 最低点（地面提取/粗下采样）；非有限点由
 *                              PCL 按 is_dense=false 自行剔除
 *   14 localMaximum 局部最高 [0]=radius 邻域半径（>0，与坐标同单位）
 *      点剔除（1.10.0 新增）param_count == 1
 *                              PCL LocalMaximum——XY 投影半径圆柱邻域内 z
 *                              严格最大的点被**剔除**、其余保留（类名即
 *                              "剔除局部最大"，PCL negative_=false 口径）；
 *                              半径内无邻居的孤立点保留。凸起顶点预剔除，
 *                              配合 dome_fit/bump_report 前置减点
 *   15 frustumCulling 视锥裁剪 [0..15]=4x4 行主序相机位姿（相机 → 世界，
 *      （1.10.0 新增）    与 TransformCloud method 0 同约定；PCL 约定 X 前、
 *                          Y 上、Z 右——位姿旋转第 1 列 = 视线方向）
 *                          [16]=hfov 水平视场角（度，0<hfov<180）
 *                          [17]=vfov 垂直视场角（度，0<vfov<180）
 *                          [18]=near 近平面距离（>=0，0=不设近平面→四棱锥）
 *                          [19]=far 远平面距离（> near）
 *                          [20]=keep_inside 可选（非 0=保留视锥内（默认），
 *                              0=反选保留视锥外）
 *                              param_count ∈ [20,21]
 *                              PCL FrustumCulling——按相机位姿+FOV 剔除
 *                              视锥外点（SICK FOV/相机位姿配套裁点）；FOV
 *                              超 180 时 PCL setter 抛异常——入口先拦 -3
 *   16 cropHull 任意多面体裁剪 [0]=n_vertices 顶点数 V（>=4）
 *      （1.10.0 新增）    [1]=n_faces 三角面数 F（>=1，面顶点索引数=3F）
 *                          [2..2+3V-1]=顶点 xyz 三元组序列
 *                          [2+3V .. 2+3V+3F-1]=面顶点索引（逐面 3 个，
 *                              越界 → -3）
 *                          [2+3V+3F]=keep_inside 可选（非 0=保留多面体内
 *                              （默认），0=反选保留盒外）
 *                              param_count ∈ [2+3V+3F, 3+3V+3F]
 *                              PCL CropHull（dim=3）——闭合多面体（凸/凹均可）
 *                              内外的点裁剪（cropPolygonROI 的 3D 升级）
 *   17 modelOutlierRemoval [0]=sac_model 模型枚举（仅开放免法线且 PCL
 *      模型离群剔除        支持的 7 个：0=PLANE 1=LINE 2=CIRCLE2D 4=SPHERE
 *      （1.10.0 新增）    8=PARALLEL_LINE 9=PERPENDICULAR_PLANE
 *                          15=PARALLEL_PLANE；其余（含需法线的 CYLINDER/
 *                          CONE/NORMAL_* 族与未支持的 CIRCLE3D/TORUS/
 *                          ELLIPSE3D/REGISTRATION）→ -3）
 *                          [1]=n_coeffs 系数个数 C（必须与模型精确匹配——
 *                              平面 4、线 6、圆 2D 3、球 4；个数不符时 PCL
 *                              getDistancesToModel 返回空 distances 而
 *                              applyFilterIndices 仍按下标访问 → 段错误，
 *                              入口必须先拦成 -3）
 *                          [2..2+C-1]=模型系数（全须有限）
 *                          [2+C]=threshold 距离阈值（>0）
 *                              param_count == 3+C
 *                              PCL ModelOutlierRemoval——按已知模型系数保留
 *                              阈值内点（质检返修：已知模型剔工艺偏差）
 *   18 fastBilateral 快速双边 [0]=sigma_s 空间核带宽（>0，与坐标同单位）
 *      平滑（1.10.0 新增）[1]=sigma_r 值域核带宽（>0，与 z 同单位）
 *                              param_count == 2
 *                              PCL FastBilateralFilter——保边平滑；硬性要求
 *                              有序点云，本层按"1 列 × N 行"伪有序化呈递
 *                              （与 method 12 中值滤波同先例）
 *   19 shadowPoints 阴影点去除 [0]=threshold 阈值（>0，与坐标同单位）
 *      （1.10.0 新增）    [1]=k 法线估计近邻数（>=3）
 *                              param_count == 2
 *                              PCL ShadowPoints——剔除激光入射方向被近邻
 *                              遮挡的伪影点；需法线，内部 KNN 自动估计
 *                              （ReconstructSurface 先例），法线非有限的点
 *                              直接剔除
 *   20 voxelOcclusion 体素遮挡 [0]=leaf_size 体素边长（>0）
 *      降采样（1.10.0 新增）param_count == 1
 *                              PCL VoxelGridOcclusionEstimation——体素化后
 *                              从传感器原点（未设置 = (0,0,0)，SoA 容器无
 *                              sensor_origin 通道）对体素过滤云逐点做 ray
 *                              traversal：射线直达（可见）保留、中途被其他
 *                              占用体素挡住（被前景遮挡）剔除——即"只留
 *                              各视线方向第一层表面点"（遮挡感知降采样；
 *                              注意 PCL occlusionEstimationAll 只判自由
 *                              体素遮挡，按其剔点为 no-op，故本层改逐点
 *                              occlusionEstimation 可见性口径）
 *   21 morphological 点云形态学 [0]=op 操作枚举（0=open 1=close 2=dilate
 *      （1.11.0 新增）    3=erode，其余 → -3）
 *                          [1]=resolution 格窗边长（>0，与坐标同单位）
 *                              param_count == 2
 *                              PCL applyMorphologicalOperator——XY 分格对 z
 *                              做窗内最小/最大替换（open=erode→dilate、
 *                              close=dilate→erode）；输出点数/点序不变仅改 z
 *                              （背景抑制/载台剥离，PMF 底层基元）
 *   22 projectModel 任意模型投影 [0]=sac_model 模型枚举（同 method 17 的
 *      （1.11.0 新增）        开放集：仅免法线 7 个，其余 → -3）
 *                          [1]=n_coeffs 系数个数 C（与模型精确匹配——
 *                              平面 4、线 6、圆 2D 3、球 4；不符 → -3）
 *                          [2..2+C-1]=模型系数（全须有限）
 *                              param_count == 2+C
 *                              PCL ProjectInliers——把全部点投影到给定模型上
 *                              （输出=投影点，点数不变、顺序一致；现有
 *                              transProject 仅平面，本 method 补圆柱/球/线）
 *
 * 与既有 ComuiVoxel（ComUI 适配层内联体素）的关系：本接口 method=0 是 PCL
 * VoxelGrid 版（CloudProcessor::filterVoxelGrid，体素内质心），ComuiVoxel 是
 * 等价简化实现（哈希格网质心）——**语义一致、数值口径有差异**（一致性直查
 * 实测：逐格质心差 ≤~1.7e-5，PCL 为 float32(Vector4f) 顺序累加、ComuiVoxel
  * 为 double 累加；当 leaf 非 2 的幂且坐标恰为 leaf 整数倍时，两者分格不同，
  * 故优先选 2 的幂 leaf）。节点与本接口可择一使用，避免语义漂移。
 *
 * 输出总览（一次调用全部回填）：
 *   out->xyz    滤波后的点坐标（float × 3N，x/y/z 交错），单位 mm；只含坐标，
 *               **不带颜色/法线**（查看器按高度伪彩上色）。
 *   out->count  输出点数 N（>=1；滤波后 0 点 → -2，不交付空云）。
 *   点序：保序算子（1/2/4/5/6/7/8/9/11/12/14/15/16/17/18/19/21/22——剔除类
 *   按原索引过滤、改值类逐点改写）沿用输入点序；重排算子
 *   （0/3/10/13/20——体素格索引排序、最远点选取顺序、直方图灌序、格索引排序、
 *   体素遍历顺序）按算法自身顺序重排。
 *
 * 内存所有权：out 为调用方栈上结构体，其 xyz **由本库 malloc** → 用
 *   Point3DAlg_FreeCloud(out) 释放。in/params 只读，本函数不改写、不释放。
 *
 * 失败状态（返回码 != 0 时逐输出被置成什么）：
 *   入口先校验 in/out 再清零：**in == out 别名传入 → -1，且此时不清零**（避免
 *     清空输入指针造成泄漏）；正常路径先 ResetOut(out)（xyz=NULL、count=0）。
 *   任何失败都保持全零状态——**不交付半截或空点云**。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 in/out 为 NULL、in->xyz 为 NULL、in->count<=0；
 *   -2 method 越界之外的空结果（滤波后 0 点，如全部被剔除）；
 *   -3 method 不是 0~22、param_count 与布局表不符、参数值非法（见上表逐项）；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 *
 * 调用链示例（完整链路：滤波 → 用 → **每次调用后 FreeCloud**）：
 *   Point3DAlg_PointCloud in  = {0};   // 由 LoadCloud / ReadSickCloud 备好
 *   Point3DAlg_PointCloud out = {0};
 *   // method 0 体素下采样：leaf=0.5，min_points=2
 *   double p0[] = {0.5, 2.0};
 *   int r0 = Point3DAlg_FilterCloud(&in, 0, p0, 2, &out);
 *   // r0 == 0 时 out.xyz[3i..3i+2] 为 mm 口径，可直接作下游算子的 in
 *   Point3DAlg_FreeCloud(&out);   // **复用 out 前必须先放**：入口 ResetOut 只置
 *                                 // NULL 不释放，上一次结果会泄漏
 *   // method 4 剔除非有限点：无参数，params 传 NULL、param_count=0
 *   int r1 = Point3DAlg_FilterCloud(&in, 4, NULL, 0, &out);
 *   Point3DAlg_FreeCloud(&out);
 *   // method 8 半径离群剔除：radius=0.5，min_neighbors=10
 *   double p8[] = {0.5, 10.0};
 *   int r8 = Point3DAlg_FilterCloud(&in, 8, p8, 2, &out);
 *   Point3DAlg_FreeCloud(&out);
 *   // method 11 复合条件去除：op=0(AND)，x∈[-10,10]，y∈[-10,10]，z∈[0,100]
 *   double p11[] = {0.0, -10.0, 10.0, -10.0, 10.0, 0.0, 100.0};
 *   int r11 = Point3DAlg_FilterCloud(&in, 11, p11, 7, &out);
 *   Point3DAlg_FreeCloud(&out);
 *   // method 12 中值滤波：window=5（偶数自动 +1）
 *   double p12[] = {5.0};
 *   int r12 = Point3DAlg_FilterCloud(&in, 12, p12, 1, &out);
 *   Point3DAlg_FreeCloud(&out);
 */
POINT3DALG_EXPORT int Point3DAlg_FilterCloud(const Point3DAlg_PointCloud* in, int method,
                                             const double* params, int param_count,
                                             Point3DAlg_PointCloud* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.extract_cloud","name":"点云裁剪","group":"3D 点云","category":"处理","description":"点云几何裁剪（PCL）：2=AABB 盒裁剪（6 参数） 3=有向盒裁剪（obb_params 15 值文本，可反选盒外） 4=多边形 ROI 裁剪（polygon_xy 顶点对文本，XY 投影射线法） 5=多边形棱柱提取（1.10.0——底面多边形顶点+z_min/z_max 高度带，台面上工件提取） 6=边界点提取（1.11.0——按邻域半径/夹角阈值挑出轮廓边缘点）；按索引提取不开放（节点间无点集索引来源）；裁剪后点数并入节点消息"},
//   "method": "Point3DAlg_ExtractCloud",
//   "inputs": [
//     {"name":"输入","type":"cloud"}
//   ],
//   "params": [
//     {"name":"method","label":"裁剪方法","type":"int","default":2,"min":2,"max":6,"description":"2=cropBox AABB 盒裁剪(闭区间) 3=cropOBB 有向盒裁剪 4=cropPolygonROI 多边形裁剪 5=polygonalPrism 多边形棱柱提取(1.10.0，底面多边形+z_min/z_max 高度带) 6=boundaryPoints 边界点提取(1.11.0，输出边界点子云)；与 C API method 编号一致（0/1 按索引提取不开放）"},
//     {"name":"box_min_x","label":"盒X下限(method 2)","type":"number","default":-1000000,"min":-1000000,"max":1000000,"description":"method 2：AABB 盒 x 下限（默认全量 = 不裁）"},
//     {"name":"box_min_y","label":"盒Y下限(method 2)","type":"number","default":-1000000,"min":-1000000,"max":1000000,"description":"method 2：AABB 盒 y 下限"},
//     {"name":"box_min_z","label":"盒Z下限(method 2)","type":"number","default":-1000000,"min":-1000000,"max":1000000,"description":"method 2：AABB 盒 z 下限（任一 min>max 报参数错）"},
//     {"name":"box_max_x","label":"盒X上限(method 2)","type":"number","default":1000000,"min":-1000000,"max":1000000,"description":"method 2：AABB 盒 x 上限"},
//     {"name":"box_max_y","label":"盒Y上限(method 2)","type":"number","default":1000000,"min":-1000000,"max":1000000,"description":"method 2：AABB 盒 y 上限"},
//     {"name":"box_max_z","label":"盒Z上限(method 2)","type":"number","default":1000000,"min":-1000000,"max":1000000,"description":"method 2：AABB 盒 z 上限"},
//     {"name":"obb_params","label":"有向盒参数(method 3)","type":"text","default":"0,0,0,1000,1000,1000,1,0,0,0,1,0,0,0,1","description":"method 3：15 值逗号分隔 = 盒中心 xyz + 三主轴半长 xyz(>0) + 旋转 3x3 行主序（第 d 行 = 第 d 主轴方向）"},
//     {"name":"obb_invert","label":"反选盒外(method 3)","type":"int","default":0,"min":0,"max":1,"description":"method 3 可选：1=保留盒外点"},
//     {"name":"polygon_xy","label":"多边形顶点(method 4)","type":"text","default":"","description":"method 4：顶点 XY 对逗号分隔 \"x0,y0,x1,y1,...\"（>= 3 个顶点，XY 投影 + 射线法）"},
//     {"name":"prism_polygon_xy","label":"棱柱底面顶点(method 5)","type":"text","default":"","description":"method 5：底面多边形顶点 XY 对逗号分隔（>= 3 个顶点，底面落在 z=0 平面）"},
//     {"name":"prism_z_min","label":"高度带下限(method 5)","type":"number","default":0,"min":-1000000,"max":1000000,"description":"method 5：相对底面平面的高度带下限（z_max > z_min）"},
//     {"name":"prism_z_max","label":"高度带上限(method 5)","type":"number","default":100,"min":-1000000,"max":1000000,"description":"method 5：相对底面平面的高度带上限"},
//     {"name":"bnd_radius","label":"边界搜索半径(method 6)","type":"number","default":1.5,"min":0.0001,"max":1000000,"description":"method 6：边界判定邻域搜索半径（>0，与坐标同单位；半径内无邻居的孤立点不置边界标记）"},
//     {"name":"bnd_angle_deg","label":"边界角阈值(度, method 6)","type":"number","default":90,"min":0.0001,"max":179.999,"description":"method 6：边界角阈值（度，0<angle<180；邻域协方差主轴与该点方向夹角超过阈值判边界，常用 90）"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* =====================================================================
 * 点云提取与裁剪（1.1.0 新增；封装 CloudProcessor::extract*，点型 PointXYZ）
 *
 * 功能：按 method 用几何体（盒/多边形/棱柱）或索引裁剪出子点云。边界：
 *   - 只提取，**不做盒/OBB 拟合**（有向盒参数须调用方给出，可从 §9.7 FitModel
 *     或分割结果来）；不做重采样/去重/滤波（见 §9.6 FilterCloud）；
 *   - 坐标原样复制（cropOBB **不旋转到盒坐标系**，只做包含判定）；
 *   - 反向（保留盒外）由 method 3 的 invert 参数表达；按索引提取不跨节点开放。
 * 输入契约（method 与 indices/params 布局表；数量不符 → -3）：
 *   method  语义                indices / params 布局
 *   0  byIndices 按索引提取     indices/indices_count 必填（NULL 或 <=0 → -1）；
 *                              无 params。索引越界（<0 或 >=count）→ -3
 *   1  byIndicesInverted        indices 可选（NULL/0 = 保留全部点的副本）；
 *      反向提取（剔除给定索引）无 params。索引越界 → -3
 *   2  cropBox AABB 盒裁剪      params[0..5]=min_x,min_y,min_z,max_x,max_y,max_z
 *                              （保留 [min,max] 闭区间；任一 min>max → -3）
 *                              param_count == 6，无 indices
 *   3  cropOBB 有向盒裁剪       params[0..2]=center xyz（盒中心）
 *                              params[3..5]=extents xyz（三主轴半长，>0）
 *                              params[6..14]=rotation 3x3 行主序（第 d 行 =
 *                              第 d 主轴方向，与 CloudProcessor OBB3d 一致）
 *                              params[15]=invert 可选（非 0=保留盒外点，
 *                              默认 0）
 *                              param_count ∈ [15,16]
 *   4  cropPolygonROI 多边形裁剪 params=顶点 XY 对 [x0,y0,x1,y1,...]（XY 投影
 *                              + 射线法；顶点数 >=3，param_count=2×顶点数）；
 *                              无 indices
 *   5  polygonalPrism 多边形棱柱提取（1.10.0 新增，PCL
 *      ExtractPolygonalPrismData）：params=底面多边形顶点 XY 对
 *                              [x0,y0,...]+高度带 [z_min,z_max]——
 *                              param_count = 2V+2（V>=3 顶点，z_max>z_min；
 *                              高度带相对底面平面的**有向**距离，PCL 按视点
 *                              (0,0,0) 翻转法线——底面 z=0、物体朝 +Z 时
 *                              默认视点即正确朝向）。台面上工件提取
 *                              （底面多边形 + 上下高度限）；无 indices
 *   6  boundaryPoints 边界点提取（1.11.0 新增，PCL BoundaryEstimation）：
 *                              params[0]=radius 邻域搜索半径（>0）
 *                              params[1]=angle_deg 边界角阈值（度，0 < angle_deg <= 180；
 *                              仅 >180 判参数错，180 合法=只留共面性最强的点）
 *                              param_count == 2；无 indices
 *                              先内部估算法线（KNN=10），再按半径邻域内点
 *                              方向分布的协方差主轴与"该点→邻域点"方向
 *                              夹角判定：夹角超过阈值 → 边界点。输出 = 边界
 *                              点子云（点云出，索引不跨 ABI v1）；
 *                              **半径内无邻居的孤立点不置边界标记**（PCL 语义），
 *                              故孤立噪点不会被选出——需先做半径离群剔除
 *
 * 输出总览（一次调用全部回填）：
 *   out->xyz    裁剪后的点坐标（float × 3N，x/y/z 交错），单位 mm；点内容与
 *               in 同点**逐位一致**（无插值/无合成点）。
 *   out->count  输出点数 N（>=1；0 点 → -2，不交付空云）。
 *   点序：恒沿用输入点序（裁剪=子集选择，不重排）。
 *
 * 内存所有权：out 为调用方栈上结构体，其 xyz **由本库 malloc** → 用
 *   Point3DAlg_FreeCloud(out) 释放。in/indices/params 只读。
 *
 * 失败状态：入口先校验 in/out 再清零——**in == out 别名传入 → -1 且不清零**；
 *   正常路径先 ResetOut(out)（xyz=NULL、count=0），任何失败都保持全零状态
 *   （不交付半截或空点云）。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 in/out 为 NULL、in->xyz 为 NULL、in->count<=0、byIndices 的 indices
 *      缺失（NULL 或 indices_count<=0）；
 *   -2 空结果（裁剪/提取后 0 点，如盒外全空、ROI 内无点）；
 *   -3 method 不是 0~6、索引越界、params 数量或取值不符（见上表逐项）；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 *
 * 调用链示例（完整链路：裁剪 → 用 → **每次调用后 FreeCloud**）：
 *   Point3DAlg_PointCloud in  = {0};   // 由 LoadCloud / ReadSickCloud 备好
 *   Point3DAlg_PointCloud out = {0};
 *   // method 0 按索引提取：提取第 0/1/2 号点，无 params
 *   int idx[] = {0, 1, 2};
 *   int r0 = Point3DAlg_ExtractCloud(&in, 0, idx, 3, NULL, 0, &out);
 *   // r0 == 0 时 out 为输入点的子集副本，坐标逐位不变
 *   Point3DAlg_FreeCloud(&out);   // **复用 out 前必须先放**（入口 ResetOut 只
 *                                 // 置 NULL 不释放）
 *   // method 2 AABB 盒裁剪：min=(-10,-10,0)，max=(10,10,100)，无 indices
 *   double box[] = {-10.0, -10.0, 0.0, 10.0, 10.0, 100.0};
 *   int r2 = Point3DAlg_ExtractCloud(&in, 2, NULL, 0, box, 6, &out);
 *   Point3DAlg_FreeCloud(&out);
 *   // method 3 有向盒裁剪：中心原点、半长 (10,10,10)、单位旋转矩阵
 *   double obb[] = {0,0,0, 10,10,10, 1,0,0, 0,1,0, 0,0,1};
 *   int r3 = Point3DAlg_ExtractCloud(&in, 3, NULL, 0, obb, 15, &out);
 *   Point3DAlg_FreeCloud(&out);
 *   // method 4 多边形 ROI：三角形 (0,0)-(10,0)-(10,10)，param_count=2×顶点数
 *   double poly[] = {0,0, 10,0, 10,10};
 *   int r4 = Point3DAlg_ExtractCloud(&in, 4, NULL, 0, poly, 6, &out);
 *   Point3DAlg_FreeCloud(&out);
 */
POINT3DALG_EXPORT int Point3DAlg_ExtractCloud(const Point3DAlg_PointCloud* in, int method,
                                              const int* indices, int indices_count,
                                              const double* params, int param_count,
                                              Point3DAlg_PointCloud* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.transform_cloud","name":"点云变换","group":"3D 点云","category":"处理","description":"点云空间变换（PCL，method 0~6 全量）：应用 4x4 矩阵（文本，manual_regist 同款）/平移/绕轴旋转/绕点轴旋转/三轴缩放/绕点缩放/投影到平面；角度单位为弧度（API 口径）；变换前后点数并入节点消息"},
//   "method": "Point3DAlg_TransformCloud",
//   "inputs": [
//     {"name":"输入","type":"cloud"}
//   ],
//   "params": [
//     {"name":"method","label":"变换方法","type":"int","default":1,"min":0,"max":6,"description":"0=applyMatrix 应用4x4矩阵 1=translate平移 2=rotate绕轴旋转(过原点) 3=rotateAround绕点轴旋转 4=scale三轴缩放 5=scaleAround绕点缩放 6=project投影到平面"},
//     {"name":"transform_matrix","label":"4x4矩阵(method 0)","type":"text","default":"1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1","description":"method 0：4x4 行主序 16 值逗号分隔（[r00 r01 r02 tx | r10 r11 r12 ty | r20 r21 r22 tz | 0 0 0 1]，manual_regist init_transform 同款）"},
//     {"name":"dx","label":"平移dx(method 1)","type":"number","default":0,"description":"method 1：X 平移量"},
//     {"name":"dy","label":"平移dy(method 1)","type":"number","default":0,"description":"method 1：Y 平移量"},
//     {"name":"dz","label":"平移dz(method 1)","type":"number","default":0,"description":"method 1：Z 平移量"},
//     {"name":"axis_x","label":"旋转轴X(method 2/3)","type":"number","default":0,"description":"method 2/3：旋转轴 x 分量（过原点/pivot，不需单位化，内部归一；零向量报参数错）"},
//     {"name":"axis_y","label":"旋转轴Y(method 2/3)","type":"number","default":0,"description":"method 2/3：旋转轴 y 分量"},
//     {"name":"axis_z","label":"旋转轴Z(method 2/3)","type":"number","default":1,"description":"method 2/3：旋转轴 z 分量（默认绕 Z 轴）"},
//     {"name":"rotate_angle","label":"旋转角弧度(method 2/3)","type":"number","default":0,"description":"method 2/3：旋转角（弧度，右手系；度×π/180 换算）"},
//     {"name":"pivot_x","label":"轴过点X(method 3)","type":"number","default":0,"description":"method 3：旋转轴所过点 x（pivot）"},
//     {"name":"pivot_y","label":"轴过点Y(method 3)","type":"number","default":0,"description":"method 3：旋转轴所过点 y"},
//     {"name":"pivot_z","label":"轴过点Z(method 3)","type":"number","default":0,"description":"method 3：旋转轴所过点 z"},
//     {"name":"scale_x","label":"缩放sx(method 4/5)","type":"number","default":1,"description":"method 4/5：X 缩放系数"},
//     {"name":"scale_y","label":"缩放sy(method 4/5)","type":"number","default":1,"description":"method 4/5：Y 缩放系数"},
//     {"name":"scale_z","label":"缩放sz(method 4/5)","type":"number","default":1,"description":"method 4/5：Z 缩放系数"},
//     {"name":"center_x","label":"缩放中心X(method 5)","type":"number","default":0,"description":"method 5：缩放中心 x（p' = c + s·(p - c)）"},
//     {"name":"center_y","label":"缩放中心Y(method 5)","type":"number","default":0,"description":"method 5：缩放中心 y"},
//     {"name":"center_z","label":"缩放中心Z(method 5)","type":"number","default":0,"description":"method 5：缩放中心 z"},
//     {"name":"plane_a","label":"平面a(method 6)","type":"number","default":0,"description":"method 6：投影平面 ax+by+cz+d=0 的 a（法向 (a,b,c) 零向量报参数错）"},
//     {"name":"plane_b","label":"平面b(method 6)","type":"number","default":0,"description":"method 6：平面方程系数 b"},
//     {"name":"plane_c","label":"平面c(method 6)","type":"number","default":1,"description":"method 6：平面方程系数 c（默认投影到 z=0 平面）"},
//     {"name":"plane_d","label":"平面d(method 6)","type":"number","default":0,"description":"method 6：平面方程常数 d"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* =====================================================================
 * 点云空间变换（1.1.0 新增；封装 CloudProcessor::trans*，点型 PointXYZ）
 *
 * 功能：按 method 对坐标做一次刚体/仿射变换或平面投影，输出变换后的点云。边界：
 *   - 只变换坐标，**不做配准求解**（4x4 从哪来见 §7.5 配准 / manual_regist）；
 *   - 无法线/颜色随动通道（点型固定 PointXYZ），法线需在变换后重估（§9.11a）；
 *   - 点数与点序恒定不变（投影也不删点）；角度单位一律**弧度**（度→弧度由
 *     调用方/UI 层换算）。
 * 输入契约（method 与 params 布局表；数量不符 → -3）：
 *   method  语义                params 布局
 *   0  applyMatrix 应用 4x4    params[0..15]=4x4 行主序（与 RegistApplyTransform /
 *                              CloudProcessor::transApplyMatrix 同约定：
 *                              [r00 r01 r02 tx | r10 r11 r12 ty | r20 r21 r22 tz | 0 0 0 1]）
 *                              param_count == 16
 *   1  translate 平移          params[0..2]=dx,dy,dz                    param_count == 3
 *   2  rotate 绕轴旋转         params[0..2]=axis xyz（过原点，不需单位化，
 *                              内部归一；零向量 → -3）
 *                              params[3]=angle 旋转角（弧度，右手系）   param_count == 4
 *   3  rotateAround 绕点轴旋转 params[0..2]=pivot xyz（轴过此点）
 *                              params[3..5]=axis xyz；params[6]=angle（弧度）
 *                              param_count == 7
 *   4  scale 三轴缩放          params[0..2]=sx,sy,sz                    param_count == 3
 *   5  scaleAround 绕点缩放    params[0..2]=scale xyz；params[3..5]=center xyz
 *                              （p' = c + s·(p - c)）                   param_count == 6
 *   6  project 投影到平面      params[0..3]=a,b,c,d（平面 ax+by+cz+d=0；
 *                              法向零向量 → -3）                        param_count == 4
 *
 * 输出总览（一次调用全部回填）：
 *   out->xyz    变换后的点坐标（float × 3N，x/y/z 交错），单位 mm；
 *               applyMatrix 按 [R|t] 施加（内部以 double 计算后转 float）。
 *   out->count  输出点数 N，**恒等于 in->count**（变换不删点、不重排）。
 * 内存所有权：out 为调用方栈上结构体，其 xyz **由本库 malloc** → 用
 *   Point3DAlg_FreeCloud(out) 释放。in/params 只读。
 * 失败状态：入口先校验 in/out 再清零——**in == out 别名传入 → -1 且不清零**；
 *   正常路径先 ResetOut(out)（xyz=NULL、count=0）；任何失败都保持全零状态。
 *   注：-2 为预留口径（点数不因变换改变，当前实现不会返回）。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 in/out 为 NULL、in->xyz 为 NULL、in->count<=0；
 *   -2 空结果（点数不会因变换改变，当前实现不会返回；预留口径）；
 *   -3 method 不是 0~6、param_count 与布局表不符、旋转轴/平面法向零向量
 *      或含非有限分量（NaN/Inf 轴与零向量同样产出垃圾点云，本层按参数
 *      非法拦截）、rotate 的 angle 非有限；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 *
 * 调用链示例（完整链路：变换 → 用 → **每次调用后 FreeCloud**）：
 *   Point3DAlg_PointCloud in  = {0};   // 由 LoadCloud / ReadSickCloud 备好
 *   Point3DAlg_PointCloud out = {0};
 *   // method 0 应用 4x4 矩阵（行主序，平移 tx=1,ty=2,tz=3）
 *   double m[] = {1,0,0,1, 0,1,0,2, 0,0,1,3, 0,0,0,1};
 *   int r0 = Point3DAlg_TransformCloud(&in, 0, m, 16, &out);
 *   // r0 == 0 时点数与输入一致，坐标已变换
 *   Point3DAlg_FreeCloud(&out);   // **复用 out 前必须先放**（入口 ResetOut 只
 *                                 // 置 NULL 不释放）
 *   // method 1 平移：dx=1, dy=2, dz=3
 *   double p1[] = {1.0, 2.0, 3.0};
 *   int r1 = Point3DAlg_TransformCloud(&in, 1, p1, 3, &out);
 *   Point3DAlg_FreeCloud(&out);
 *   // method 2 绕轴旋转：绕 Z 轴转 90°（弧度，右手系）
 *   double p2[] = {0.0, 0.0, 1.0, 1.5707963267948966};
 *   int r2 = Point3DAlg_TransformCloud(&in, 2, p2, 4, &out);
 *   Point3DAlg_FreeCloud(&out);
 *   // method 6 投影到平面：z=0（a=0,b=0,c=1,d=0）
 *   double p6[] = {0.0, 0.0, 1.0, 0.0};
 *   int r6 = Point3DAlg_TransformCloud(&in, 6, p6, 4, &out);
 *   Point3DAlg_FreeCloud(&out);
 */
POINT3DALG_EXPORT int Point3DAlg_TransformCloud(const Point3DAlg_PointCloud* in, int method,
                                                const double* params, int param_count,
                                                Point3DAlg_PointCloud* out);

/* =====================================================================
 * P1 批次（1.2.0 新增）：拟合 / 分割 / 空间索引 / 通用度量
 * ---------------------------------------------------------------------
 * 全部封装 shapely::CloudProcessor（点型固定 pcl::PointXYZ），本层只做
 * 容器转换与参数/错误码翻译（例外：FitModel method 7/8/9 为 1.7.0 新增，
 * 本层手写确定性搜索不经 CloudProcessor——1.7.0 缺陷修复：原 PCL SAC
 * 直调路径在共线采样/纯线段云上产出退化/垃圾模型，整体重写，见 9.7 支持
 * 度表；FitModel method 10 = ellipsoid 为 1.8.0 新增，同为不经
 * CloudProcessor 的本层实现——全自研手写 RANSAC）。错误码
 * 为点云计算族口径（见文件头全局约定），
 * 各接口注释写明本接口细化语义；依赖守卫同 1.1.0（无 PCL 不导出）。
 * 输出数组内存约定：一级指针输出缓冲（out_coeffs/out_values）由调用方
 * 预分配（capacity 不足 → -3 并经 out_*_count 回填所需长度，两段式调用）；
 * 二级指针输出（out_inliers/out_segments/out_indices/out_dists 等）由本库
 * malloc，配套 Free* 释放（全部 NULL 安全）。
 * ===================================================================== */

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.fit_model","name":"通用几何拟合","group":"3D 点云","category":"处理","description":"通用几何拟合（RANSAC/MSAC/LMS）：method 0=平面[a,b,c,d] 1=球[cx,cy,cz,r] 2=圆柱[轴点+单位轴向+半径] 3=3D圆[圆心+圆平面法向+半径] 4=圆锥[顶点+单位轴向+半开角弧度] 5=空间直线[线上一点+单位方向] 6=圆环面[中心+单位轴+主半径R+管半径r] 7=平行平面·轴约束+Z[a,b,c,d]（1.7.0——竖直墙面，eps 5°） 8=垂直平面·轴约束+Z[a,b,c,d]（1.7.0——水平台面/端面） 9=线段[线上一点+单位方向]（1.7.0，SACMODEL_STICK） 10=椭球[中心+三半轴+主轴旋转向量]（1.8.0） 11=稳健平面[a,b,c,d]（LTS/MAD_TRIM/MM） 12=一般二次曲面[θ 10 系数]（1.12.0，仅 RANSAC；椭球/双曲面/抛物面/圆柱/圆锥/平面均可）；系数布局与内点数并入节点消息（圆柱/圆锥仅 RANSAC——PCL 限制，fit 参数被忽略；球 MSAC 自动回退 RANSAC；平面/空间直线/圆环面三种 fit 均支持——圆环面为自研实现，LMS=确定性多候选 LM，高外点比例建议 RANSAC/MSAC）"},
//   "method": "Point3DAlg_FitModel",
//   "inputs": [
//     {"name":"输入","type":"cloud"}
//   ],
//   "params": [
//     {"name":"method","label":"拟合模型","type":"int","default":0,"min":0,"max":12,"description":"0=plane 平面 1=sphere 球 2=cylinder 圆柱 3=circle3D 三维圆 4=cone 圆锥 5=line3D 空间直线 6=torus 圆环面（1.4.0 新增） 7=parallelPlane 平行平面·轴约束+Z（1.7.0） 8=perpendicularPlane 垂直平面·轴约束+Z（1.7.0） 9=stick 线段（1.7.0） 10=ellipsoid 椭球（1.8.0，仅 RANSAC） 11=robustPlane 稳健平面（fit 复用为 estimator：0=LTS 1=MAD_TRIM 2=MM；阈值允许 0 取 3×scale） 12=quadricSurface 一般二次曲面（1.12.0，仅 RANSAC；10 系数 θ=[a,b,c,f,g,h,p,q,r,d]，椭球/双曲面/抛物面/圆柱/圆锥/平面均为合法输出）"},
//     {"name":"fit","label":"拟合方法","type":"int","default":0,"min":0,"max":2,"description":"0=RANSAC 1=MSAC 2=LMS(LMEDS)；sphere 不支持 MSAC（回退 RANSAC），cylinder/cone 仅 RANSAC，torus 三种均支持（LMS=确定性多候选 LM）"},
//     {"name":"distance_threshold","label":"内点距离阈值","type":"number","default":0.05,"min":0,"max":1000000,"description":"局内点判定距离阈值（与坐标同单位）。method≠11 须 >0；method=11 robustPlane 允许 0 = 3×scale 自适应（scale 取点云包围盒对角尺度）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* ---------------------------------------------------------------------
 * 9.7 通用几何拟合（fit 组）
 *
 * 功能：对 in 拟合一族几何模型，输出模型系数与局内点索引。本函数只做拟合：
 *   - 不做几何公差评定（圆度/圆柱度见 §9.10a，平面度见 §9.10 method 5，
 *     平行度/垂直度见 §9.10 method 8/9）；
 *   - 不做分割（把点云拆成多模型见 §9.8 SegmentCloud）；
 *   - 不做坐标变换（配准见 §7.5）。
 *   系数语义随 method 变化：**不同 method 的系数长度与含义不同，禁止跨
 *   method 复用同一缓冲解读**（逐 method 布局见下方 输出总览）。
 * method：0=plane 1=sphere 2=cylinder 3=circle3D 4=cone 5=line3D 6=torus
 *         7=parallelPlane 8=perpendicularPlane 9=stick（7~9 为 1.7.0 新增）
 *         10=ellipsoid（1.8.0 新增） 11=robustPlane（稳健平面拟合）
 *         12=quadricSurface 一般二次曲面（1.12.0 新增）
 * fit   ：0=RANSAC 1=MSAC 2=LMS(LMEDS)
 *         （映射 shapely::FitMethod RANSAC/LMEDS/MSAC——注意与底层枚举
 *          顺序不同，本接口以 0=RANSAC/1=MSAC/2=LMS 为准）
 *         method 11 复用 fit 作为 estimator：0=LTS / 1=MAD_TRIM / 2=MM
 *         （默认 MM）；distance_threshold 为内点距离阈值，允许 0（取
 *         3 × scale 自适应）。迭代上限取 MathOptim §5.2 契约默认值。
 *
 * 输出总览（一次调用全部回填；逐输出的语义 / 单位 / 布局 / 有效值域）：
 *   out_coeffs        模型系数（double 数组）。成功时写入个数 = 下表由 method
 *                     唯一确定的长度（想先查长度就传 coeffs_capacity=0，见
 *                     失败状态 -3）。单位：点位/半径/半轴 mm，方向与法向为
 *                     **无量纲单位向量**，圆锥半开角为弧度；成功时全部有限
 *                     ——拟合失败走返回码，不用 NaN 占位。
 *   out_inliers       局内点索引（int 数组）：元素 = 相对 in->xyz 的**行号**
 *                     （0..in->count-1，单位：无）；仅在传入非 NULL 时产出，
 *                     长度 = 局内点数；局内点为空时**不 malloc**。
 *   out_inlier_count  必填（int）：成功 = 局内点数；-3 容量不足 = 所需系数
 *                     长度（两段式查询口径）；其余失败 = 0。
 *   coeffs_capacity   入参：调用方声明的 out_coeffs 元素容量；成功写入数
 *                     恒 <= 容量（不足即 -3，且不改写 out_coeffs 内容）。
 *
 *   out_coeffs 布局（权威口径，对齐 CloudProcessor fitPlane/fitSphere/
 * fitCylinder/fitCircle3D/fitCone/fitTorus 的输出注释；§13 输出字典欠账在此结清）：
 *   method  模型       out_coeffs 布局（double，长度由 method 唯一确定，见下文
 *                      「内存所有权」段末的长度表；**与内点数无关**）
 *   0  plane    4  [a,b,c,d]  平面 ax+by+cz+d=0，|n|=1
 *   1  sphere   4  [cx,cy,cz,r]  球心 + 半径
 *   2  cylinder 7  [px,py,pz, dx,dy,dz, r]  轴上一点 + 单位轴方向
 *              （PCL SampleConsensusModelCylinder 系数顺序）+ 半径
 *   3  circle3D 7  [cx,cy,cz, nx,ny,nz, r]  圆心(3D) + 圆平面单位法向
 *              + 半径（底层另有圆周残差 RMS，本接口未暴露——可用
 *              out_inliers 自行复算）
 *   4  cone     7  [ax,ay,az, dx,dy,dz, angle]  锥顶点 + 单位轴方向
 *              + 半开角（弧度，0~π/2）
 *   5  line3D  6  [px,py,pz, dx,dy,dz]  线上一点 + 单位方向（1.3.0 新增，
 *              PCL SACMODEL_LINE；三种 fit 均支持）
 *   6  torus    8  [cx,cy,cz, dx,dy,dz, R, r]  环面中心 + 单位轴方向
 *              （符号不定：â 与 −â 同一环面）+ 主半径 R（管心圆）+
 *              管半径 r（1.4.0 新增，底层 CloudProcessor::fitTorus 全自研——
 *              （PCL 1.9.1 无 SACMODEL_TORUS，1.15.1 新增但本层沿用自研）；残差为点到环面面的精确距离，
 *              不需要法线；三种 fit 均支持）
 *   7  parallelPlane 4  [a,b,c,d]  平面 ax+by+cz+d=0（1.7.0 新增；
 *              PCL SACMODEL_PARALLEL_PLANE——轴固定 +Z（1.7.0 简化契约，
 *              任意轴待后续扩展）：找法向 ⊥ Z 的竖直平面（墙面/立面），
 *              eps 固定 5°）
 *   8  perpendicularPlane 4  [a,b,c,d]（1.7.0 新增；PCL
 *              SACMODEL_PERPENDICULAR_PLANE——轴固定 +Z、eps 5°：找法向
 *              ∥ Z 的水平面（台面/端面））
 *   9  stick    6  [px,py,pz, dx,dy,dz]  线上一点 + 单位方向（1.7.0 新增，
 *              PCL SACMODEL_STICK 有限长线段；布局同 line3D——PCL 系数
 *              第 7 值 line_width 本接口不输出；内点 <3 → -2 退化）
 *   10 ellipsoid 12 [cx,cy,cz, a,b,c, rx,ry,rz, 保留×3]（1.8.0 新增，全
 *              自研——PCL 无椭球模型——1.15.1 的 SACMODEL_ELLIPSE3D 是椭圆面非椭球）：[0..2]=椭球中心；[3..5]=三条
 *              半轴 a/b/c——不保证排序（特征分解自然顺序，本实现为降序
 *              a>=b>=c），与 [6..8] 的主轴方向一一对应；[6..8]=rx,ry,rz
 *              Rodrigues 旋转向量（右手系，把 +Z 轴转到第一半轴 a 的
 *              方向；半轴方向为无向直线、特征向量符号任意 → 同一椭球的
 *              rvec 不唯一）；[9..11]=保留位恒 0（缓冲按 12 值分配）
 *   11 robustPlane 4 [a,b,c,d]（稳健平面拟合，‖n‖=1）：fit 复用为 estimator
 *              0=LTS / 1=MAD_TRIM / 2=MM（默认 2）；distance_threshold 为
 *              内点距离阈值，允许 0（取 3 × scale 自适应）。迭代上限取
 *              MathOptim §5.2 契约默认值。算法在 Core 的
 *              CloudFit::fitPlaneRobust，本层只做参数映射与封包。
 *   12 quadricSurface 10 [a,b,c,f,g,h,p,q,r,d]（1.12.0 新增，全自研）：
 *              θ 本体（‖θ‖=1），对应
 *                a·x²+b·y²+c·z²+2f·yz+2g·zx+2h·xy+2p·x+2q·y+2r·z+d = 0
 *              （系数**含 2 的约定**：二次型矩阵 M=[[a,h,g],[h,b,f],[g,f,c]]、
 *              线性半向量 pv=[p,q,r]，中心 = −M⁻¹·pv（M 非奇异时））。
 *              **θ 与 −θ 表示同一曲面，符号不稳定**（SVD 零空间方向任意），
 *              调用方比较系数时需容忍整体翻转（如逐项比对前按首非零分量
 *              归正）。不做椭球合法性判定——椭球/双曲面/抛物面/圆柱/圆锥/
 *              平面都是合法二次曲面输出。
 * 模型支持度（本层策略，底层自动回退，不报错）：
 *   plane/line3D/torus 三种 fit 均支持（torus 的 fit 0/1 = 采样稳健层：
 *   RANSAC 内点计数最大 / MSAC 截断平方残差最小，fit 2 = 确定性多候选 LM
 *   残差中值择优——高外点比例建议 0/1）；sphere 支持 RANSAC/LMEDS
 *   （MSAC 回退 RANSAC）；cylinder/cone 固定 RANSAC（fit 参数被忽略；
 *   PCL 两版模型层都实现了 getDistancesToModel、MSAC/LMEDS 理论可跑，
 *   本层为避免法线角度项与评分口径差异主动不切换）；
 *   circle3D 的 fit/threshold 复用其内部平面拟合口径。
 *   1.7.0 新增支持度表（method 7/8/9，本层手写确定性搜索——1.7.0 缺陷修复
 *   后原 PCL SAC 直调路径整体弃用，实现见 Point3DAlg_CloudOps.cpp
 *   FitPlaneConstrained / FitStickRansac——轴固定 +Z、eps 固定 5°）：
 *     parallelPlane（7） / perpendicularPlane（8）：三种 fit 均支持——手写
 *     约束搜索对三 fit 统一内点计数评分（精确数据下三者同解，fit 取值不
 *     影响结果）：固定种子随机采样 3 点组 min(2000, C(n,3)) 次 → 法向叉积
 *     归一（|n|<1e-6 即共线/重合直接跳过——零法向退化候选被天然拒绝，不
 *     复现 PCL 退化路径）→ 轴约束校验（|n·axis| <= sin(5°) 为 PARALLEL /
 *     >= cos(5°) 为 PERPENDICULAR，弧度角口径同原 setEpsAngle）→ 最优候选
 *     内点 PCA 精化（质心 + 协方差最小特征向量）；精化后法向越出 5° 容差
 *     （极端倾斜内点集）→ -2。
 *     stick（9）：仅 RANSAC（fit 1/2 回退，参数被忽略）——弃用 PCL 直调的
 *     原因（头文件实测）：PCL 1.9.1 与 1.15.1 同为 SampleConsensusModelStick
 *     系数口径缺陷
 *     （getDistancesToModel 把 [3..5] 当"自原点方向"、countWithinDistance/
 *     selectWithinDistance 按"两点差向"解析，MSAC/LMEDS 评分基于前者不可
 *     信），且 isSampleGood 要求两采样点三坐标全不等——纯线段点云没有任何
 *     合法样本对，只能产出"线点×远点"垃圾段。本层实现（函数名保留 RANSAC
 *     字样仅为注释引用兼容，已非随机共识）：点对候选搜索（n<=400 穷举
 *     C(n,2)，否则固定种子随机 40000 对）→ 内点（>=3）PCA 精化（质心 +
 *     主特征向量）→ 按精化线以点到线正交距离重选内点；距离口径为点到
 *     直线距离（端点截断不参与）；内点 <3 或方向退化 → -2。
 *   1.8.0 新增支持度表（method 10，全自研，实现见 Point3DAlg_CloudOps.cpp
 *   FitEllipsoidRansac——PCL 无椭球模型，1.15.1 亦无）：
 *     ellipsoid（10）：仅 RANSAC（fit 1/2 回退 RANSAC，参数被忽略）。
 *     两阶段自研：固定种子随机采样 9 点最小样本 min(2000, C(n,9)) 组 →
 *     每组解一般二次方程 10 系数齐次线性系统（Eigen JacobiSVD 零空间；
 *     第二小奇异值比率塌陷 = 9 点共面/共线/重复 → 解不唯一 → 跳过）→
 *     二次矩阵特征分解非正定（圆柱/抛物面/双曲面/平面等）→ 跳过 →
 *     Sampson 一阶近似内点计数取最优 → 内点代数最小二乘精化两轮（每轮
 *     退化则沿用上一轮）。点到椭球面的精确距离需解四次方程，**内点判定
 *     为 Sampson 一阶近似口径**（delta ≈ |F|/||∇F||，F 为二次型值、
 *     ∇F = 2(Aq+p)，threshold 与坐标同单位、近似几何距离口径）；半轴
 *     任一 <= 0 或非有限、最优候选仍退化 → -2。
 *   1.12.0 新增支持度表（method 12，全自研，实现见 3DCore
 *   CloudProcessorImpl::fitQuadricSurface）：
 *     quadricSurface（12）：仅 RANSAC（fit 1/2 回退 RANSAC，参数被忽略）。
 *     与 method 10 逐字共用内核（9 点最小样本 min(2000, C(n,9)) 组 SVD 零
 *     空间 + 唯一性校验 + Sampson 一阶近似内点计数 + 两轮内点 LS 精化），
 *     唯一差别是**跳过椭球合法性判定**——不定二次型（圆柱/圆锥/抛物面/
 *     双曲面/平面）不再被丢弃，直接输出 θ。剔除非有限点后 <9 点 / 全部候选
 *     退化（零空间维数 >= 2）/ 精化后内点 <9 → -2。
 *
 * distance_threshold：局内点判定距离阈值（与坐标同单位，>0；method 11
 *   允许 0 = 3×scale 自适应）。
 *
 * 内存所有权：
 *   out_coeffs        调用方预分配（double × coeffs_capacity），本函数只写，
 *                     **不 malloc、不接管所有权**。
 *   out_inliers       **库 malloc（int × 局内点数），经二级指针交回调用方**，
 *                     用 Point3DAlg_FreeBuffer 释放（只释放成功回来的那个
 *                     指针）；传 NULL 表示不需要内点，此时不 malloc。
 *   out_inlier_count  调用方栈上 int，本函数只写。
 *   系数长度无需另查（由 method 唯一确定）：plane/sphere=4、line3D=6、
 *   torus=8、parallel/perpendicular=4、stick=6、ellipsoid=12、
 *   quadricSurface=10、cylinder/cone/circle3D=7。
 *
 * 失败状态（返回码 != 0 时逐输出被置成什么，调用方无需猜测）：
 *   入口统一动作（任何路径最先执行）：*out_inlier_count = 0；
 *     out_inliers != NULL 时 *out_inliers = NULL。
 *   -1 / -2（入参缺失 / 拟合失败）：out_coeffs **保持调用方原值不变**
 *     （各 method 都是拟合成功后才写入），*out_inliers = NULL，count = 0。
 *   -3（method/fit/阈值越界 或 容量不足）：同上；**其中容量不足这一种会把
 *     *out_inlier_count 回填为所需系数长度**（两段式查询，唯一非零非成功
 *     的回填），此时 out_inliers 必为 NULL。
 *   -4（malloc 局内点数组失败）：count 归 0、*out_inliers = NULL——**不交付
 *     半截结果**；out_coeffs 此时可能已写入系数，一并按 -4 丢弃。
 *   -99（PCL 异常）：同 -4 的丢弃口径（out_coeffs 可能部分写入）。
 * 错误码含义（本接口口径）：
 *   0 成功；
 *   -1 in/out_inlier_count 为 NULL、in->xyz 为 NULL、in->count<=0；
 *    -2 拟合失败/无局内点/退化（点数不足、投影点共线、圆锥不收敛、
 *      环面剔除非有限点后 <8 点或精化后内点 <8、stick 内点 <3 或方向
 *      退化、椭球/二次曲面剔除非有限点后 <9 点/全部候选退化/精化后仍
 *      退化等）；
 *   -3 method 不是 0~12、fit 不是 0~2（method 11 时 0=LTS/1=MAD_TRIM/2=MM；
 *      其余 method 的 fit 映射见上表）、distance_threshold<=0（method 11
 *      允许 0，取 3×scale 自适应）、out_coeffs 为 NULL 或 coeffs_capacity
 *      不足（*out_inlier_count = 所需系数长度，两段式回填）；
 *   -4 内存分配失败（出参全部保持 NULL/0，不承载任何有效数据）；
 *   -99 PCL 异常。
 *
 * 调用链示例（完整链路：查长度 → 分配 → 再调 → 释放内点）：
 *   // 两段式第一段：capacity=0 查所需系数长度，返回 -3 且 need 回填为 4
 *   int need = 0;
 *   Point3DAlg_FitModel(&in, 0, 0, 0.05, NULL, 0, NULL, &need);
 *   double coeffs[4] = {0};
 *   int* inliers = NULL;
 *   int inlier_count = 0;
 *   // method 0 平面：fit=0 RANSAC，阈值 0.05，系数 [a,b,c,d]
 *   int r0 = Point3DAlg_FitModel(&in, 0, 0, 0.05, coeffs, need, &inliers, &inlier_count);
 *   Point3DAlg_FreeBuffer(inliers);
 *   // method 1 球：fit=0 RANSAC，系数 [cx,cy,cz,r]（同样 4 值）
 *   inliers = NULL;
 *   int r1 = Point3DAlg_FitModel(&in, 1, 0, 0.05, coeffs, need, &inliers, &inlier_count);
 *   Point3DAlg_FreeBuffer(inliers);
 *   // method 11 稳健平面：fit=2 选 MM 估计器，阈值 0 取 3×scale 自适应
 *   inliers = NULL;
 *   int r11 = Point3DAlg_FitModel(&in, 11, 2, 0.0, coeffs, need, &inliers, &inlier_count);
 *   Point3DAlg_FreeBuffer(inliers);
 *   // method 12 一般二次曲面：10 系数（仅 RANSAC，fit 传 0 即可）
 *   double qcoeffs[10] = {0};
 *   inliers = NULL;
 *   int r12 = Point3DAlg_FitModel(&in, 12, 0, 0.05, qcoeffs, 10, &inliers, &inlier_count);
 *   Point3DAlg_FreeBuffer(inliers);
 *   // 如需与真值比对：先按首非零分量把 θ 归正（θ 与 −θ 同一曲面）
 */
POINT3DALG_EXPORT int Point3DAlg_FitModel(const Point3DAlg_PointCloud* in, int method, int fit,
                                          double distance_threshold,
                                          double* out_coeffs, int coeffs_capacity,
                                          int** out_inliers, int* out_inlier_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.segment_cloud","name":"点云分割聚类","group":"3D 点云","category":"处理","description":"点云分割/聚类（method 0~9）：0=主平面RANSAC分割(恒2段：平面内点+其余) 1=欧式聚类 2=DBSCAN密度聚类(噪声丢弃) 3=区域生长(内部自动估计法线) 4=多平面迭代 5=条件欧氏聚类·高度差约束(1.6.0——台阶/叠层按高度分层) 6=地面分割PMF(1.6.0——恒2段：地面+非地面) 7=minCut图割前景分割(1.6.0——需前景种子点) 8=双云差异分割(1.10.0——比基准云找差异区，基准云接第二输入端口) 9=Otsu高度分割(1.11.0——z 直方图最大类间方差自动定阈，恒2段：高层+低层)；输出点数最多的一段点云（输出端口静态、无法声明可变段数），总段数与各段点数并入节点消息；平面方程等详情接 fit_model 另取；未用参数保持默认跳过"},
//   "method": "Point3DAlg_SegmentCloud",
//   "inputs": [
//     {"name":"输入","type":"cloud"},
//     {"name":"基准云(方法8)","type":"cloud","optional":true}
//   ],
//   "params": [
//     {"name":"method","label":"分割方法","type":"int","default":1,"min":0,"max":9,"description":"0=planeRANSAC主平面分割 1=euclideanCluster欧式聚类 2=dbscan密度聚类 3=regionGrowing区域生长 4=planesMulti多平面迭代 5=conditionalEuclidean条件欧氏聚类(高度差约束) 6=groundPlane地面分割(PMF) 7=minCut图割前景分割 8=segmentDifferences双云差异分割(1.10.0，基准云必接) 9=otsuHeight Otsu高度分割(1.11.0，恒 2 段=高层+低层)"},
//     {"name":"distance_threshold","label":"平面距离阈值(方法0/4)","type":"number","default":0.05,"min":0.0001,"max":1000000,"description":"method 0/4：平面分割距离阈值（>0）"},
//     {"name":"cluster_tolerance","label":"聚类容差(方法1)","type":"number","default":0.2,"min":0.0001,"max":1000000,"description":"method 1：欧式聚类容差（>0，典型 2~5 倍点距）"},
//     {"name":"min_size","label":"最小簇点数(方法1)","type":"number","default":10,"min":1,"max":100000000,"description":"method 1：最小簇点数（>=1）"},
//     {"name":"max_size","label":"最大簇点数(方法1)","type":"number","default":1000000,"min":1,"max":100000000,"description":"method 1：最大簇点数（>= 最小簇点数）"},
//     {"name":"eps","label":"邻域半径(方法2)","type":"number","default":0.2,"min":0.0001,"max":1000000,"description":"method 2：DBSCAN eps 邻域半径（>0）"},
//     {"name":"min_points","label":"核心点邻居数(方法2)","type":"number","default":5,"min":1,"max":100000000,"description":"method 2：核心点最小邻居数（>=1，含自身）"},
//     {"name":"k_neighbors","label":"近邻个数(方法3)","type":"number","default":10,"min":3,"max":1000,"description":"method 3：区域生长近邻个数（>=3，兼作内部法线估计的 KNN 数）"},
//     {"name":"smoothness_deg","label":"法线夹角阈值(方法3)","type":"number","default":10,"min":0.001,"max":180,"description":"method 3：相邻点法线夹角阈值（度，>0，越小区域越平）"},
//     {"name":"curvature_thresh","label":"曲率阈值(方法3)","type":"number","default":1,"min":0,"max":1000000,"description":"method 3：曲率阈值（>=0，超过则不并入区域）"},
//     {"name":"min_size_rg","label":"最小区域点数(方法3)","type":"number","default":10,"min":1,"max":100000000,"description":"method 3：最小区域点数（>=1）"},
//     {"name":"max_size_rg","label":"最大区域点数(方法3)","type":"number","default":1000000,"min":1,"max":100000000,"description":"method 3：最大区域点数（>= 最小区域点数）"},
//     {"name":"max_planes","label":"最多平面数(方法4)","type":"number","default":2,"min":1,"max":1000,"description":"method 4：最多检出的平面数（>=1）"},
//     {"name":"min_inliers","label":"最少平面内点(方法4)","type":"number","default":100,"min":3,"max":100000000,"description":"method 4：每个平面最少内点数（>=3）"},
//     {"name":"max_height_diff","label":"最大高度差(方法5)","type":"number","default":1.0,"min":0.0001,"max":1000000,"description":"method 5：相邻连通点的最大高度差（>0；z 差超过该值的相邻点不连通——台阶/叠层分层口径）"},
//     {"name":"pmf_window","label":"窗口上限(方法6)","type":"number","default":20,"min":1,"max":1000,"description":"method 6：PMF 渐进形态学最大窗口尺寸（>=1，网格单位）"},
//     {"name":"pmf_slope","label":"坡度(方法6)","type":"number","default":1.0,"min":0.0001,"max":1000,"description":"method 6：PMF 地形坡度系数（>0，越大保留越陡地形）"},
//     {"name":"pmf_initial","label":"初始距离(方法6)","type":"number","default":0.5,"min":0.0001,"max":1000000,"description":"method 6：PMF 初始高度阈值（>0，与坐标同单位）"},
//     {"name":"pmf_max_dist","label":"最大距离(方法6)","type":"number","default":3.0,"min":0.0001,"max":1000000,"description":"method 6：PMF 最终高度阈值（>0，与坐标同单位）"},
//     {"name":"pmf_cell","label":"格网边长(方法6)","type":"number","default":1.0,"min":0.0001,"max":1000000,"description":"method 6：PMF 格网 cell 边长（>0，与坐标同单位）"},
//     {"name":"mc_sigma","label":"sigma(方法7)","type":"number","default":0.5,"min":0.0001,"max":1000000,"description":"method 7：minCut 高斯平滑 sigma（>0，与坐标同单位）"},
//     {"name":"mc_weight","label":"源点权重(方法7)","type":"number","default":3.0,"min":0.0001,"max":1000000,"description":"method 7：minCut 源点权重（>0，越大前景越收紧）"},
//     {"name":"mc_radius","label":"图构建半径(方法7)","type":"number","default":1.0,"min":0.0001,"max":1000000,"description":"method 7：minCut 图构建邻域半径（>0，与坐标同单位，PCL setRadius）"},
//     {"name":"seed_x","label":"种子X(方法7)","type":"number","default":0,"min":-1000000000,"max":1000000000,"description":"method 7：前景种子点 X（须落在前景物体上）"},
//     {"name":"seed_y","label":"种子Y(方法7)","type":"number","default":0,"min":-1000000000,"max":1000000000,"description":"method 7：前景种子点 Y"},
//     {"name":"seed_z","label":"种子Z(方法7)","type":"number","default":0,"min":-1000000000,"max":1000000000,"description":"method 7：前景种子点 Z"},
//     {"name":"diff_threshold","label":"差异阈值(方法8)","type":"number","default":0.1,"min":0.0001,"max":1000000,"description":"method 8：与基准云（第二输入端口）最近邻距离超过该值的点保留为差异点（>0，欧氏距离口径）"},
//     {"name":"otsu_bins","label":"直方图分箱(方法9)","type":"int","default":64,"min":2,"max":1024,"description":"method 9：z 直方图分箱数（2~1024；最大类间方差定阈，输出恒 2 段：[0]=高于阈值(高层) [1]=低于阈值(低层)；非有限点不参与统计）"}
//   ],
//   "outputs": [
//     {"name":"最大段","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* ---------------------------------------------------------------------
 * 9.8 分割与聚类（segment 组）
 *
 * 功能：按 method 指定策略把一个点云拆成若干子点云（段），输出段数组。边界：
 *   - 只做分割，**不做模型拟合**（主平面/圆柱方程用 §9.7 FitModel 另取）、
 *     **不做量测**（平面度见 §9.10 method 5，面积/体积见 §9.12a MeshOp）；
 *   - 不改变坐标：段内 xyz 是输入点的**副本**（非有限点按各 method 口径剔除，
 *     不做插补/重采样）；
 *   - method 8 需要基准云 other，其余 method 传 NULL。
 *
 * 输入契约（method 与 params 布局表；params 为 double 数组，数量不符 → -3）：
 *   method  语义                 params 布局
 *   0  planeRANSAC 主平面分割   [0]=distance_threshold（>0）      param_count == 1
 *   1  euclideanCluster 欧式聚类 [0]=cluster_tolerance（>0）
 *                              [1]=min_size（>=1）  [2]=max_size（>=min）
 *                              param_count == 3
 *   2  dbscan 密度聚类          [0]=eps 邻域半径（>0）
 *                              [1]=min_points 核心点最小邻居数（>=1，含自身）
 *                              param_count == 2
 *   3  regionGrowing 区域生长  [0]=k_neighbors（>=3，兼作内部法线估计的
 *                              KNN 数） [1]=smoothness_deg 法线夹角阈值
 *                              （度，>0） [2]=curvature_thresh（>=0）
 *                              [3]=min_size（>=1） [4]=max_size（>=min）
 *                              param_count == 5
 *   4  planesMulti 多平面迭代  [0]=distance_threshold（>0）
 *                              [1]=max_planes（>=1） [2]=min_inliers（>=3）
 *                              param_count == 3
 *   5  conditionalEuclidean   [0]=cluster_tolerance（>0）
 *      条件欧氏聚类（高度差  [1]=min_size（>=1） [2]=max_size（>=min）
 *      约束，1.6.0 新增）    [3]=max_height_diff 相邻连通点最大高度差（>0）
 *                              param_count == 4（邻点对同时满足欧氏距离与高度差
 *                              才连通——台阶/叠层工件按高度分层）
 *   6  groundPlane 地面分割   [0]=max_window_size（>=1，窗口上限）
 *      （PMF 渐进形态学，    [1]=slope 坡度（>0）
 *      1.6.0 新增）          [2]=initial_distance（>0） [3]=max_distance（>0）
 *                              [4]=cell_size（>0）
 *                              param_count == 5
 *   7  minCut 图割前景分割   [0]=sigma（>0） [1]=source_weight（>0）
 *      （1.6.0 新增）        [2]=radius 图构建邻域半径（>0，PCL setRadius）
 *                              [3..5]=前景种子点 xyz
 *                              param_count ∈ [6,+∞)，且 (param_count-6)%3 == 0
 *                              （6 为 1 个种子，每追加 1 个种子加 3）
 *   8  segmentDifferences 双云差异分割（1.10.0 新增）：
 *                              与基准云（other 入参，count<=0 → -1）比对，
 *                              保留被测云中与基准最近邻距离 > 阈值的点
 *                              （AOI"比金标准找差异区"）；
 *                              [0]=threshold 距离阈值（>0，欧氏距离口径）
 *                              param_count == 1（other 必填——签名与
 *                              MeasureCloud 的 other 通道同一约定，其余
 *                              method 传 NULL）
 *   9  otsuHeight Otsu 高度分割（1.11.0 新增）：
 *                              z 值直方图（bin 数 [0]）、类间方差最大化
 *                              自动定阈，按阈值切成高层/低层两组——
 *                              无需人工给高度阈值（AOI 叠层件自动分层）；
 *                              [0]=bins 直方图分箱数（整数口径 2~1024）
 *                              param_count == 1；无 other
 *
 * 输出总览（一次调用全部回填）：
 *   out_segments       段数组（Point3DAlg_PointCloud × N，库 malloc），每段自带
 *                      xyz（float，单位 mm）与 count；**空段合法**（count=0，
 *                      见下逐 method 语义），段数与顺序语义逐 method 不同。
 *   out_segment_count  必填（int）：成功 = 段数 N（>=1）。
 *   逐 method 段语义（out_segments 的段数 / 顺序 / 空段许可）：
 *   0 → 恒 2 段：[0]=主平面局内点（恒非空），[1]=其余点——**允许为空段
 *       （count=0）**，如全部点都落在平面上；按下标配段无需判段数分支
 *       （平面方程可用 FitModel 另取）
 *   1 → 每簇一段（点数降序）
 *   2 → 每簇一段（点数降序编号；噪声点丢弃；输入含 NaN/Inf 点时按剔除后
 *       的有效点参与聚类——与其他 method 的入口剔除行为一致，段索引映射
 *       回原始坐标）
 *   3 → 每区域一段（点数降序；法线由本接口内部按 k_neighbors KNN 估计）
 *   4 → 每平面局内点一段（按检出顺序 = 点数降序趋势）
 *   5 → 每簇一段（点数降序；高度差条件连通，见上表）
 *   6 → 恒 2 段：[0]=地面点（PMF 局内），[1]=非地面点——[1] 允许为空段
 *       （全部点被判为地面时）；地面段为空（全部点被判非地面）→ -2，
 *       不输出空地面段（实现口径，与 method 0 的 [1] 空段契约不同）
 *   7 → 前景段 1 段（minCut 图割 object 簇——PCL 口径 clusters[1]；多种子
 *       仍归同一前景簇；背景不输出）
 *   8 → 差异段 1 段（被测云中与基准云距离 > 阈值的点；无差异点 → -2）
 *   9 → 恒 2 段：[0]=高层（z >= 阈值），[1]=低层（z < 阈值）——两段均
 *       允许为空段（全部点同高时阈值=该高度，全部落高层、[1] 为空）；
 *       非有限点不参与直方图统计、也不进任何段（直接丢弃）；阈值本身
 *       不出参（ABI v1 无数值输出通道，需复现时用同 bins 重算直方图）
 * 内存所有权：
 *   out_segments       **库 malloc（段数组 + 每段 xyz）**，必须用
 *                      Point3DAlg_FreeClouds(out_segments, *out_segment_count)
 *                      一次释放（内部逐段 free 再 free 数组，NULL 安全）；
 *                      **不要**对段数组用 FreeBuffer，也不要把段内 xyz 单独
 *                      free（二次释放）。
 *   out_segment_count  调用方栈上 int，本函数只写。
 *   两者均必填，NULL → -1；无有效段 → -2（见下）。
 *
 * 失败状态（返回码 != 0 时逐输出被置成什么）：
 *   入口统一动作：*out_segment_count = 0；out_segments != NULL 时
 *     *out_segments = NULL。
 *   -1（入参缺失，含 method 8 的 other 缺失）：*out_segments = NULL、count=0。
 *   -2（无有效段）：同上——**不交付空数组**。
 *   -3（method / param_count / 参数值非法）：同上。
 *   -4（内存不足）：同上——半途产出的段已在内部逐段回滚，不泄漏。
 *   -99（PCL 异常）：同上。
 * 错误码含义（本接口口径）：
 *   0 成功；
 *   -1 in/other/out_segments/out_segment_count 为 NULL、in->xyz 为 NULL、
 *      in->count<=0（method 8 另含 other 缺失）；
 *   -2 无有效结果（分割 0 段，如 DBSCAN 全噪声、平面拟合失败、minCut
 *      图割 0 前景点）；
 *   -3 method 不是 0~9、param_count 与布局表不符、参数值非法（见上表）；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 *
 * 调用链示例（完整链路：分割 → 用完 → FreeClouds 一次性释放）：
 *   Point3DAlg_PointCloud* segs = NULL;
 *   int nseg = 0;
 *   // method 0 主平面分割：distance_threshold=0.05，恒 2 段
 *   double p0[] = {0.05};
 *   int r0 = Point3DAlg_SegmentCloud(&in, 0, NULL, p0, 1, &segs, &nseg);
 *   Point3DAlg_FreeClouds(segs, nseg);
 *   // method 1 欧式聚类：tolerance=0.2，min_size=10，max_size=1000000
 *   double p1[] = {0.2, 10.0, 1000000.0};
 *   segs = NULL;
 *   int r1 = Point3DAlg_SegmentCloud(&in, 1, NULL, p1, 3, &segs, &nseg);
 *   Point3DAlg_FreeClouds(segs, nseg);
 *   // method 5 条件欧氏聚类：容差=0.2，min=10，max=1000000，最大高度差=1.0
 *   double p5[] = {0.2, 10.0, 1000000.0, 1.0};
 *   segs = NULL;
 *   int r5 = Point3DAlg_SegmentCloud(&in, 5, NULL, p5, 4, &segs, &nseg);
 *   Point3DAlg_FreeClouds(segs, nseg);
 *   // method 6 地面分割 PMF：窗口=20，坡度=1，初始=0.5，最大=3，cell=1
 *   double p6[] = {20.0, 1.0, 0.5, 3.0, 1.0};
 *   segs = NULL;
 *   int r6 = Point3DAlg_SegmentCloud(&in, 6, NULL, p6, 5, &segs, &nseg);
 *   Point3DAlg_FreeClouds(segs, nseg);
 *   // method 8 双云差异分割：other=基准云（必填），threshold=0.1，输出 1 段差异点
 *   double p8[] = {0.1};
 *   segs = NULL;
 *   int r8 = Point3DAlg_SegmentCloud(&in, 8, &baseline, p8, 1, &segs, &nseg);
 *   Point3DAlg_FreeClouds(segs, nseg);
 */
POINT3DALG_EXPORT int Point3DAlg_SegmentCloud(const Point3DAlg_PointCloud* in, int method,
                                              const Point3DAlg_PointCloud* other,
                                              const double* params, int param_count,
                                              Point3DAlg_PointCloud** out_segments,
                                              int* out_segment_count);

/* 释放 SegmentCloud 的输出（NULL 安全）：逐段 free xyz 后 free 数组本身。
 * segments 必须是 SegmentCloud 出参（本库 malloc 的数组）；count = 调用方
 * 从 SegmentCloud 拿到的段数（数组长度随 count 传入，与 free(ptr, size)
 * 同型契约）；segments 为 NULL 时忽略（count 可为任意值）。
 *
 * 功能：一次释放 SegmentCloud 的整棵输出（count 段 xyz + 段数组本身）；可
 *   重复调用（segments 为 NULL 时变空操作）。
 * 输出总览：**无输出端口**（void 返回），且**不回写调用方 segments 指针**
 *   ——释放后请自行置 NULL。
 * 内存所有权：free 的正是本库 malloc 的段数组与逐段 xyz；**count 必须等于
 *   SegmentCloud 回填的段数**（不一致属调用方错误，本层无从校验）。
 * 失败状态：无失败路径（NULL 直接返回），故无返回码。
 * 调用链示例（count 必须原样传 SegmentCloud 回填的段数）：
 *   Point3DAlg_PointCloud* segs = NULL;
 *   int nseg = 0;
 *   Point3DAlg_SegmentCloud(&in, 2, NULL, &p2, 2, &segs, &nseg);
 *   // ... 遍历 segs[0..nseg-1] ...
 *   Point3DAlg_FreeClouds(segs, nseg);
 *   segs = NULL;
 */
POINT3DALG_EXPORT void Point3DAlg_FreeClouds(Point3DAlg_PointCloud* segments, int count);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.knn_search","name":"K近邻搜索","group":"3D 点云","category":"处理","description":"KdTree K 近邻搜索（query 查询点 + k）：返回按欧氏距离升序的最近邻列表（距离为核心层开方口径，非 PCL 平方距离原始值）；无输出端口，消息恒以 knn k/hits 开头并列出全部命中组 idx:dist（k 上限 30——消息通道 900 字节截断安全，超出按 30 取）；定位：估点距选参（voxel leaf / 聚类 tolerance）/ 局部诊断"},
//   "method": "Point3DAlg_KnnSearch",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"query_x","label":"查询点X","type":"number","default":0.0,"description":"查询点 X 坐标（与点云同单位）"},
//     {"name":"query_y","label":"查询点Y","type":"number","default":0.0,"description":"查询点 Y 坐标"},
//     {"name":"query_z","label":"查询点Z","type":"number","default":0.0,"description":"查询点 Z 坐标"},
//     {"name":"k","label":"近邻个数","type":"int","default":10,"min":1,"max":30,"description":"K 近邻个数（>=1；上限 30，超出按 30 取——消息通道截断安全）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* ---------------------------------------------------------------------
 * 9.9 空间索引与近邻搜索（tree 组，KdTree + Octree/体素）
 *
 * 功能：对 in 临时建索引（每次调用自建，库内不缓存索引）并做一次查询，输出
 *   命中点行号与欧氏距离。本组只做检索：**不做半径滤波 / 降采样**（见
 *   FilterCloud）、**不返回点坐标**（用行号回查 in->xyz）、不改变 in。
 * query：查询点 [x,y,z]（double，本层转 float 进树索引）。
 *
 * 输出总览（五接口共用同一出参通道，一次调用全部回填）：
 *   out_indices  命中点行号（int 数组，库 malloc）：元素 = 相对 in->xyz 的
 *                行号（0..in->count-1，单位：无），**按距离升序**。
 *   out_dists    与 out_indices **一一对应**的欧氏距离（float 数组，库
 *                malloc），单位 mm（与坐标同单位）；按距离升序。距离参照点
 *                见各接口声明；OctreeChangeDetection 无距离语义，恒填 0。
 *   out_count    必填（int）：成功 = 命中个数（**0 命中合法**，见失败状态）。
 *   两个数组出参可各传 NULL 表示不需要（此时不 malloc），out_count 仍回填。
 *   注：KdTree 底层返回平方距离，本层已开方——**不是 PCL 原始口径**。
 *
 * 内存所有权：out_indices / out_dists 均为**库 malloc**，用
 *   Point3DAlg_FreeSearchResult(out_indices, out_dists) 一次收两个缓冲
 *   （**不复用 FreeBuffer**，避免二次释放歧义；本文件其后各算子沿用此先例）。
 *
 * 失败状态（五接口同一口径；入口动作：*out_count = 0、两个指针出参置 NULL）：
 *   **0 命中不是失败**——返回 0 且 *out_count = 0、两个指针均为 NULL。
 * 错误码（五接口相同口径）：
 *   0 成功（含 0 命中：邻域/体素/盒内无点或变化检测 0 新增 → 0 成功 +
 *     *out_count=0）；
 *   -1 in（OctreeChangeDetection 为 in_base/in_cmp）/out_count 为 NULL、
 *      xyz 为 NULL、count<=0（ChangeDetection 的 in_base 空云例外——
 *      "无历史基准，全部新增"合法，见其声明）；
 *   -2 不使用（无空结果语义——0 命中属正常成功）；
 *   -3 KnnSearch：k<=0；RadiusSearch：radius<=0；OctreeVoxelSearch：
 *      resolution<=0；OctreeBoxSearch：box 逐维 min>=max；
 *      OctreeChangeDetection：min_resolution<=0；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 *
 * 调用链示例（完整链路：查询 → 用行号回查 in->xyz → FreeSearchResult 一次收两个）：
 *   double q[3] = {1.0, 2.0, 3.0};
 *   int* idx = NULL;
 *   float* dists = NULL;
 *   int hit = 0;
 *   // 查询点 (1,2,3) 的 10 个最近邻，out_indices/out_dists 按距离升序
 *   int r = Point3DAlg_KnnSearch(&cloud, q, 10, &idx, &dists, &hit);
 *   // 一次调用同时释放索引与距离两个缓冲
 *   Point3DAlg_FreeSearchResult(idx, dists);
 */
POINT3DALG_EXPORT int Point3DAlg_KnnSearch(const Point3DAlg_PointCloud* in,
                                           const double query[3], int k,
                                           int** out_indices, float** out_dists, int* out_count);
// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.radius_search","name":"半径搜索","group":"3D 点云","category":"处理","description":"KdTree 半径搜索（query 查询点 + radius）：返回半径内全部近邻，按欧氏距离升序（距离为核心层开方口径）；无输出端口，消息恒以 radius/hits 开头并列出前 30 组 idx:dist；半径内无点属正常成功（hits=0，不报错）；定位：局部密度/邻域诊断"},
//   "method": "Point3DAlg_RadiusSearch",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"query_x","label":"查询点X","type":"number","default":0.0,"description":"查询点 X 坐标（与点云同单位）"},
//     {"name":"query_y","label":"查询点Y","type":"number","default":0.0,"description":"查询点 Y 坐标"},
//     {"name":"query_z","label":"查询点Z","type":"number","default":0.0,"description":"查询点 Z 坐标"},
//     {"name":"radius","label":"搜索半径","type":"number","default":0.5,"min":1e-06,"description":"搜索半径（>0，与点云坐标同单位；<=0 报参数非法）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* 半径搜索（KdTree）：查询点 query 半径 radius 内的全部点，按距离升序。
 * 功能：对 in 临时建 KdTree 并做一次半径球域查询（含球面点），只回行号+距离。
 * 输出总览 / 内存所有权 / 失败状态 / 调用链示例：五接口共用，见上方 §9.9
 *   组首（本接口差异：命中判据 = 到 query 的欧氏距离 <= radius）。
 * 本接口错误码差异：radius<=0 → -3。
 */
POINT3DALG_EXPORT int Point3DAlg_RadiusSearch(const Point3DAlg_PointCloud* in,
                                              const double query[3], double radius,
                                              int** out_indices, float** out_dists, int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.octree_voxel_search","name":"体素检索","group":"3D 点云","category":"处理","description":"Octree 体素检索（query 查询点 + resolution 体素边长）：返回查询点所在体素内全部点，按到查询点的欧氏距离升序（体素归属按 floor 划分）；查询体素无点属正常成功（hits=0，不报错）；无输出端口，消息恒以 octree_voxel res/hits 开头并列出前 30 组 idx:dist；定位：同体素点集提取 / 局部密度诊断 / voxel leaf 选参辅助"},
//   "method": "Point3DAlg_OctreeVoxelSearch",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"query_x","label":"查询点X","type":"number","default":0.0,"description":"查询点 X 坐标（与点云同单位）"},
//     {"name":"query_y","label":"查询点Y","type":"number","default":0.0,"description":"查询点 Y 坐标"},
//     {"name":"query_z","label":"查询点Z","type":"number","default":0.0,"description":"查询点 Z 坐标"},
//     {"name":"resolution","label":"体素边长","type":"number","default":1.0,"min":1e-06,"description":"体素边长（>0，与点云坐标同单位；<=0 报参数非法）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* Octree 体素检索（1.8.0）：查询点 query 所在体素（边长 resolution，与点云
 * 同单位）内的全部点索引。底层 CloudProcessor::treeOctreeVoxelSearch
 * （PCL OctreePointCloudSearch::voxelSearch，体素归属按 floor 划分）。
 * out_dists：各命中点到 query 的欧氏距离（本层计算），升序。
 * resolution<=0 → -3（octree 非法分辨率会内部挂死，入口即拒）。
 * 功能 / 输出总览 / 内存所有权 / 失败状态 / 调用链示例：五段共用上方 §9.9
 *   组首（同一入参/出参通道与 Point3DAlg_FreeSearchResult），差异仅命中判据。
 */
POINT3DALG_EXPORT int Point3DAlg_OctreeVoxelSearch(const Point3DAlg_PointCloud* in,
                                                   const double query[3], double resolution,
                                                   int** out_indices, float** out_dists, int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.octree_box_search","name":"盒检索","group":"3D 点云","category":"处理","description":"Octree 盒检索（轴对齐盒 box_min~box_max）：返回盒内全部点（闭区间，含边界点），按到盒中心的欧氏距离升序；盒内无点属正常成功（hits=0，不报错）；无输出端口，消息恒以 octree_box hits/box 开头并列出前 30 组 idx:dist；定位：区域取点 / 盒域 AOI 裁选（半径球域之外的轴对齐盒查询，KdTree 无对应接口）"},
//   "method": "Point3DAlg_OctreeBoxSearch",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"min_x","label":"盒下限X","type":"number","default":0.0,"description":"盒最小 X（每维须 min < max，含等值/NaN 报参数非法）"},
//     {"name":"min_y","label":"盒下限Y","type":"number","default":0.0,"description":"盒最小 Y"},
//     {"name":"min_z","label":"盒下限Z","type":"number","default":0.0,"description":"盒最小 Z"},
//     {"name":"max_x","label":"盒上限X","type":"number","default":10.0,"description":"盒最大 X"},
//     {"name":"max_y","label":"盒上限Y","type":"number","default":10.0,"description":"盒最大 Y"},
//     {"name":"max_z","label":"盒上限Z","type":"number","default":10.0,"description":"盒最大 Z"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* Octree 盒检索（1.8.0）：轴对齐盒 [box_min, box_max]（各分量 double[3]，
 * 与点云同单位）内全部点索引，含边界点。底层 CloudProcessor::treeOctree
 * BoxSearch（PCL boxSearch）——KdTree 无对应查询（半径球域 ≠ 轴对齐盒）。
 * out_dists：各命中点到盒中心的欧氏距离（本层计算），升序。
 * box_min/box_max 任一为 NULL → -1；任一维 min >= max（含 NaN）→ -3。
 * 功能 / 输出总览 / 内存所有权 / 失败状态 / 调用链示例：五段共用上方 §9.9
 *   组首（同一入参/出参通道与 Point3DAlg_FreeSearchResult），差异仅命中判据。
 */
POINT3DALG_EXPORT int Point3DAlg_OctreeBoxSearch(const Point3DAlg_PointCloud* in,
                                                 const double box_min[3], const double box_max[3],
                                                 int** out_indices, float** out_dists, int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.octree_change_detection","name":"变化检测","group":"3D 点云","category":"处理","description":"Octree 变化检测（基准云 vs 对比云，双点云输入）：返回对比云中相对基准云新占体素（min_resolution 体素粒度）的点索引（0 新增属正常成功）；基准云为空时对比云全部点视为新增；无输出端口，消息恒以 octree_change res/base/cmp/new 开头并列出前 30 个索引；定位：双帧比对 / 上料位检测 / 工件进出场判定"},
//   "method": "Point3DAlg_OctreeChangeDetection",
//   "inputs": [
//     {"name":"基准云","type":"cloud"},
//     {"name":"对比云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"min_resolution","label":"体素分辨率","type":"number","default":1.0,"min":1e-06,"description":"体素分辨率（>0，决定变化判定的空间粒度；<=0 报参数非法）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* Octree 变化检测（1.8.0）：in_cmp 相对 in_base 新占体素（分辨率
 * min_resolution 粒度下的体素差集）的点索引，保持 PCL 变化检测输出序
 * （体素遍历序，不排序）。底层 CloudProcessor::treeOctreeChangeDetection
 * （PCL OctreePointCloudChangeDetector 双缓冲）。
 * out_dists：无距离语义，恒填 0（占位以共用输出通道）。
 * in_base->count==0 合法（无历史基准 → in_cmp 全部点为"新增"）；
 * in_cmp->count<=0 → -1（无可比对象，参数无效）。min_resolution<=0 → -3。
 * 功能 / 输出总览 / 内存所有权 / 失败状态 / 调用链示例：五段共用上方 §9.9
 *   组首（同一入参/出参通道与 Point3DAlg_FreeSearchResult），差异仅命中判据。
 */
POINT3DALG_EXPORT int Point3DAlg_OctreeChangeDetection(const Point3DAlg_PointCloud* in_base,
                                                       const Point3DAlg_PointCloud* in_cmp,
                                                       double min_resolution,
                                                       int** out_indices, float** out_dists,
                                                       int* out_count);

/* 释放本组（KnnSearch/RadiusSearch/OctreeVoxelSearch/OctreeBoxSearch/
 * OctreeChangeDetection 五接口）的输出（NULL 安全）：
 * free indices + free dists。只用于本库分配的缓冲。
 *
 * 功能：一次收本组查询的两个缓冲；两个入参可各传 NULL（表示该缓冲不需要）。
 * 输出总览：**无输出端口**（void 返回），且**不回写调用方指针**——释放后请
 *   自行置 NULL。
 * 内存所有权：free 的正是本库 malloc 的 indices/dists；**不复用 FreeBuffer**
 *   （两缓冲一次收，避免二次释放歧义）。
 * 失败状态：无失败路径（两参 NULL 直接返回），故无返回码。
 * 调用链示例（成对收两缓冲，不必各自 FreeBuffer）：
 *   Point3DAlg_PointCloud in = {0};    // 由 LoadCloud 备好
 *   double q[3] = {0.0, 0.0, 0.0};
 *   int*   idx  = NULL;
 *   float* d    = NULL;
 *   int    hits = 0;
 *   int rc = Point3DAlg_KnnSearch(&in, q, 10, &idx, &d, &hits);
 *   // ... idx[0..hits-1] 为行号、d[] 为其距离 ...
 *   Point3DAlg_FreeSearchResult(idx, d);
 *   idx = NULL; d = NULL;
 */
POINT3DALG_EXPORT void Point3DAlg_FreeSearchResult(int* indices, float* dists);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.measure_cloud","name":"通用点云度量","group":"3D 点云","category":"处理","description":"通用点云度量（method 0~9）：0=AABB 1=OBB(中心+半长+旋转3x3行主序，>=3点) 2=质心 3=均值协方差(>=2点) 4=逐点到目标云最近距离（需第二片点云，消息给 min/max/均值汇总） 5=平面度[pv,σ,内点数]（distance_threshold） 6=两平面夹角 7=两平面交线（plane_params 两面方程 8 值逗号分隔 a1,b1,c1,d1,a2,b2,c2,d2） 8=平行度[角度偏差,残差峰峰值,内点数]（1.12.0，plane_params 给基准面 4 值 + 拟合阈值 1 值） 9=垂直度（1.12.0，同 method 8 布局）；结果并入节点消息"},
//   "method": "Point3DAlg_MeasureCloud",
//   "inputs": [
//     {"name":"输入","type":"cloud"},
//     {"name":"目标点云(方法4)","type":"cloud"}
//   ],
//   "params": [
//     {"name":"method","label":"度量方法","type":"int","default":0,"min":0,"max":9,"description":"0=AABB 1=OBB 2=质心 3=均值协方差 4=逐点最近距离(需目标云) 5=平面度 6=两平面夹角 7=两平面交线(6/7 忽略点云输入) 8=平行度 9=垂直度(8/9 需待评点云 + 基准面参数)"},
//     {"name":"distance_threshold","label":"内点阈值(方法5)","type":"number","default":0.05,"min":0.0001,"max":1000000,"description":"method 5：平面度局内点距离阈值（>0）"},
//     {"name":"plane_params","label":"平面参数(方法6~9)","type":"text","default":"","description":"method 6/7：两面方程 8 值逗号分隔 a1,b1,c1,d1,a2,b2,c2,d2（法向零向量报错；方法 7 近平行无交线报业务失败）；method 8/9：基准面 4 值 + 拟合阈值 1 值 = a,b,c,d,threshold（1.12.0）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* ---------------------------------------------------------------------
 * 9.10 通用度量（measure 组）
 *
 * 功能：按 method 做"无模型"或"给定模型"的基础度量，输出定长数值数组。边界：
 *   - 只度量、**不拟合输出模型**——method 5/8/9 内部会拟合平面，但只把
 *     pv/inlier_count 这类派生量交出去，平面方程请另调 §9.7 FitModel；
 *   - 方法 6/7 纯算式，**in/other 被忽略**（可传 NULL，含 in=NULL）；
 *   - 不是 GD&T 评定入口（圆度/圆柱度/位置度见 §9.10a）；
 *   - 不改输入、不返回点坐标（method 4 只给逐点距离，行号即 in 的行序）。
 *
 * 输出总览（一次调用全部回填；单位：长度/距离 mm，角度 deg，计数 无量纲）：
 *   out_values        度量结果（double 数组）：成功写入个数 = 下表 needed
 *                     （method 4 为 N = in->count，其余为定长 6/15/3/12/3/1/
 *                     6/3/3）；想先查长度就传 values_capacity = 0。
 *   out_value_count   必填（int）：成功 = 实际写入个数；-3 容量不足 = 所需
 *                     长度（两段式查询）；其余失败 = 0。
 *   values_capacity   入参：调用方声明的 out_values 元素容量；不足即 -3，
 *                     且不改写 out_values（含 method 4 的 N 通路）。
 *   method 5 的 sigma 为**本层复算口径**（|残差| <= threshold 的点集残差
 *   标准差，非 PCL 内部口径）；method 8/9 的 pv 为待评面对**自身**拟合面
 *   的残差峰峰值（不合成"角度×跨度 + pv"的总公差带——跨度口径随零件定义
 *   变化，本接口只给原始两量）。
 *
 * 输入/params/输出布局表（§13 输出字典口径）：
 *   method  语义          输入            params                    out_values 布局
 *   0  AABB               in=点云         无                        6 [minx,miny,minz,
 *                                                                    maxx,maxy,maxz]
 *   1  OBB                in=点云（>=3 点）无                      15 [cx,cy,cz,
 *                                                                    ex,ey,ez(半长),
 *                                                                    R9 行主序(行=主轴)]
 *   2  centroid           in=点云         无                        3 [cx,cy,cz]
 *   3  meanCovariance     in=点云（>=2 点）无                       12 [mx,my,mz,
 *                                                                    c00..c22 行主序]
 *   4  pointCloudDistance in=源点云       无                        N（=in->count）
 *      （逐点最近距离）   other=目标点云（必填，NULL → -1）
 *                          每点到 other 最近点的欧氏距离（非平方）
 *   5  flatness 平面度    in=点云         [0]=distance_threshold    3 [pv 峰峰值,
 *                          （局内点阈值>0） param_count == 1                  sigma 局内点残差
 *                                                                    标准差(本层复算:
 *                                                                    |残差|<=threshold
 *                                                                    者口径),
 *                                                                    inlier_count]
 *   6  planeAngle 两平面   in/other 忽略   [0..3]=平面1 [a,b,c,d]     1 [angle_deg 锐角
 *      夹角              （可 NULL）     [4..7]=平面2 [a,b,c,d]        [0,90]]
 *                                        param_count == 8（法向零向量 → -3）
 *   7  planeIntersection  同 method 6     同 method 6（法向零向量 →   6 [px,py,pz 交线上
 *      交线              （可 NULL）     -3；近平行 → -2）             一点(最近原点),
 *                                                                    dx,dy,dz 单位方向]
 *   8  parallelism 平行度 in=待评点云     [0..3]=基准面 [a,b,c,d]      3 [angle_dev_deg
 *                          （必填）      [4]=拟合阈值(>0)              角度偏差(锐角
 *                                        param_count == 5（1.12.0）     [0,90]),
 *                                                                    pv 待评面对自身
 *                                                                    拟合面残差峰峰值,
 *                                                                    inlier_count]
 *   9  perpendicularity   同 method 8     同 method 8（1.12.0）         3 [angle_dev_deg
 *      垂直度                                                          = |90−夹角|,
 *                                                                    pv, inlier_count]
 * 内存所有权：
 *   out_values        调用方预分配（double × values_capacity），本函数只写，
 *                     **不 malloc、不接管所有权**；本组全部 method 无二级
 *                     指针出参，故**不需要任何 Free***（与方法 4 的逐点距离
 *                     数组同：长度固定 = in->count，仍由调用方提供缓冲）。
 *   out_value_count   调用方栈上 int，本函数只写（必填，NULL → -1）。
 *   in/other          只读入参，本函数不改写、不释放。
 *
 * 失败状态（返回码 != 0 时逐输出被置成什么）：
 *   入口统一动作：*out_value_count = 0。
 *   -1（in/other 缺失，或方法 1/3 点数不足）：count = 0，out_values 保持
 *     调用方原值（未写入）。
 *   -2（拟合失败 / 近平行无交线 / 无内点等）：同上。
 *   -3（method/param_count 不符、参数值非法、容量不足）：除容量不足这一种
 *     外 out_values 不变；**容量不足时 *out_value_count = 所需长度**（两段式
 *     查询，唯一非零非成功的回填）。
 *   -4 / -99：count = 0；out_values 可能被部分写入 —— **按返回码整体丢弃**。
 * 错误码含义（本接口口径）：
 *   0 成功；
 *   -1 in/out_value_count 为 NULL、方法 6/7 之外的 in 缺失（in->xyz 为
 *      NULL、in->count<=0；方法 1 需 >=3 点、3 需 >=2 点）、方法 4 的
 *      other 缺失（NULL/空）；
 *   -2 方法 7 两平面近平行（无有限交线）、方法 5 平面拟合失败/局内点<2
 *      （方法 1/3 点数不足按 -1 报，见 -1 行——原 -2 行"方法 3 点数不足"
 *      与实现不符，实现恒 -1，漂移已登记）、方法 8/9 待评面拟合失败
 *      （阈值下无内点）/ 拟合面法向非有限 / 残差全非有限；
 *   -3 method 不是 0~9、param_count 与布局表不符（方法 5 需 1 个、6/7 需
 *      8 个、8/9 需 5 个）、参数值非法（阈值<=0、法向零向量或含非有限分量等）、
 *      out_values 为 NULL 或 values_capacity 不足（*out_value_count = 所需
 *      长度，两段式回填）；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 *
 * 调用链示例（完整链路：查所需长度 → 分配 → 再调 → 直接用（无 Free））：
 *   double vals[32] = {0};
 *   // 两段式第一段：values_capacity=0 查所需长度（method 0 回填 6）
 *   int need0 = 0;
 *   Point3DAlg_MeasureCloud(&in, NULL, 0, NULL, 0, NULL, 0, &need0);
 *   int need = 0;
 *   // method 0 AABB：无参数，输出 6 值 [minx,miny,minz,maxx,maxy,maxz]
 *   int r0 = Point3DAlg_MeasureCloud(&in, NULL, 0, NULL, 0, vals, 32, &need);
 *   // method 4 逐点到目标云最近距离：other 必填，输出 N 个距离（此处 in 为 32 点）
 *   int r4 = Point3DAlg_MeasureCloud(&in, &target, 4, NULL, 0, vals, 32, &need);
 *   // method 5 平面度：distance_threshold=0.05，输出 3 值 [pv,sigma,inlier_count]
 *   double p5[] = {0.05};
 *   int r5 = Point3DAlg_MeasureCloud(&in, NULL, 5, p5, 1, vals, 32, &need);
 *   // method 6 两平面夹角：两面方程各 4 值，输出 1 值 [angle_deg]，in/other 忽略
 *   double p6[] = {0,0,1,0, 1,0,0,0};
 *   int r6 = Point3DAlg_MeasureCloud(NULL, NULL, 6, p6, 8, vals, 32, &need);
 *   // method 8 平行度：基准面 4 值 + 拟合阈值，输出 [角度偏差, pv, 内点数]
 *   double p8[] = {0,0,1,-2, 0.05};
 *   int r8 = Point3DAlg_MeasureCloud(&in, NULL, 8, p8, 5, vals, 32, &need);
 */
POINT3DALG_EXPORT int Point3DAlg_MeasureCloud(const Point3DAlg_PointCloud* in,
                                              const Point3DAlg_PointCloud* other,
                                              int method, const double* params, int param_count,
                                              double* out_values, int values_capacity,
                                              int* out_value_count);

/* ---------------------------------------------------------------------
 * 9.10a GD&T 几何公差组（1.5.0 新增；底层 CloudProcessor::measure*
 * 系列，算子自基础库既有实现——本组只做 C 边界封装，无新算法）。
 * Mesh 面积/体积/无符号逐点距离已由 MeshOp op 3/4/5 覆盖，不重复；
 * 点到网格带符号距离（第 5 项）依赖 Mesh 容器入参，声明见 §9.12a
 * （MeshOp 之后——Point3DAlg_Mesh typedef 在 P2 段才定义）。
 *
 * 错误码遵循本文件全局约定（0/-1/-2/-3/-4/-99）。fit 参数映射同
 * FitModel（0=RANSAC/1=MSAC/2=LMS）。
 *
 * 本组五项的共同输出约定（逐项差异见各自声明）：
 *   输出总览：均为**定长 double 数值数组**——调用方预分配 out_values，
 *     out_value_count 回填实际写入个数（容量不足 → -3 并回填所需长度，
 *     两段式：先 capacity=0 查长度再分配）。单位：公差值/长度/距离 mm，
 *     法向与轴向为**无量纲单位向量**，角度 deg，计数 无量纲。
 *   内存所有权：out_values 由**调用方预分配**，本组数值输出函数不 malloc；
 *     唯一例外是 PlaneResiduals 的 out_residuals（**库 malloc**，用
 *     Point3DAlg_FreeBuffer 释放）。
 *   失败状态：入口先置 *out_value_count = 0（PlaneResiduals 同时置
 *     *out_residuals = NULL）；失败时 out_values 保持调用方原值，唯一的
 *     非零回填是 -3 的容量不足（= 所需长度）。
 *   调用链示例：见各函数下方；典型链 = FitModel 取圆心/轴向 → 喂给
 *     MeasurePositionDeviation 作实测点。 */

/* 圆度（GD&T 简化口径）：3D 空间圆拟合 → 圆周局内点径向残差峰峰值。
 * 底层 CloudProcessor::measureCircleRoundness（fitCircle3D 内嵌口径）。
 * fit：同 FitModel 映射（circle3D 的 fit/threshold 复用其内部平面拟合
 * 口径，与 FitModel method 3 一致）。
 * 功能：圆度（GD&T 简化口径）——圆拟合后取圆周局内点径向残差的峰峰值，同时
 *   回填圆心/法向/半径。边界：只做圆拟合与径向残差统计，**不做平面度/位置度/
 *   同轴度评估**（位置度见 MeasurePositionDeviation）；局内点由
 *   distance_threshold 界定，不做额外离群剔除；不改 in。
 * 输出总览（9 值 = roundness 1 + 圆心 3 + 法向 3 + 半径 1）：
 *   [0]=roundness 圆度峰峰值（mm，径向残差 max−min；圆周局内点口径）
 *   [1..3]=cx,cy,cz 圆心（mm）  [4..6]=nx,ny,nz 单位法向（无量纲）
 *   [7]=r 半径（mm）
 *   （拟合参数同 FitModel method 3 circle3D 布局）。
 * 内存所有权：out_values 调用方预分配，本函数不 malloc；out_value_count
 *   调用方栈上 int（必填，NULL → -1）。
 * 失败状态：入口先置 *out_value_count = 0；成功 = 9；容量不足（-3）时
 *   回填 9（两段式）；其余失败 out_values 保持调用方原值、count = 0。
 * 错误码：0 成功；-1 in/out_value_count 为 NULL、in 缺失（xyz NULL/
 *   count<=0）；-2 拟合失败/圆周局内点<2/退化；-3 fit 越界、
 *   distance_threshold<=0、out_values NULL 或容量不足（回填所需长度
 *   9，两段式）；-4/-99 同全局约定。
 *
 * 调用链示例（两段式：先查所需长度 → 预分配 9 → 再取值）：
 *   double vals[9];
 *   int n = 0;
 *   int r = Point3DAlg_MeasureCircleRoundness(&in, 0, 0.05, vals, 9, &n);
 *   // 成功：n == 9；vals[0]=圆度 [1..3]=圆心 [4..6]=单位法向 [7]=半径
 */
POINT3DALG_EXPORT int Point3DAlg_MeasureCircleRoundness(const Point3DAlg_PointCloud* in,
                                                        int fit, double distance_threshold,
                                                        double* out_values, int values_capacity,
                                                        int* out_value_count);

/* 圆柱度（GD&T 简化口径）：fitCylinder 局内点到轴距离与半径之差峰峰值。
 * 底层 CloudProcessor::measureCylinderForm。注意：圆柱模型仅
 * 在本层固定走 RANSAC，fit 参数被忽略（与 FitModel method 2 同限制）。
 * 功能：圆柱度（GD&T 简化口径）——圆柱拟合后取局内点到轴距离与半径之差的
 *   峰峰值，同时回填轴上点/轴向/半径。边界：只做圆柱拟合与形位统计，**不做
 *   圆度/同轴度/垂直度**（垂直度见 MeasureCloud method 9）；圆柱拟合在本层
 *   固定走 RANSAC（fit 参数被忽略）；局内点由 distance_threshold 界定。
 * 输出总览（8 值 = form 1 + 轴上点 3 + 轴向 3 + 半径 1）：
 *   [0]=form 圆柱度峰峰值（mm，|点到轴距离 − r| 的 max−min）
 *   [1..3]=px,py,pz 轴上一点（mm）  [4..6]=dx,dy,dz 单位轴向（无量纲）
 *   [7]=r 半径（mm）（拟合参数同 FitModel method 2 cylinder 布局，PCL 顺序）
 * 内存所有权：out_values 调用方预分配，本函数不 malloc；out_value_count
 *   调用方栈上 int（必填，NULL → -1）。
 * 失败状态：入口先置 *out_value_count = 0；成功 = 8；容量不足（-3）时
 *   回填 8（两段式）；其余失败 out_values 保持调用方原值、count = 0。
 * 错误码：0 成功；-1 in/out_value_count 为 NULL、in 缺失（xyz NULL/
 *   count<=0）；-2 拟合失败/圆柱局内点<2/退化；-3 fit 越界、
 *   distance_threshold<=0、out_values NULL 或容量不足（回填所需长度
 *   8，两段式）；-4 内存不足；-99 内部异常。
 *
 * 调用链示例（两段式：先查所需长度 → 预分配 8 → 再取值）：
 *   double vals[8];
 *   int n = 0;
 *   int r = Point3DAlg_MeasureCylinderForm(&in, 0, 0.05, vals, 8, &n);
 *   // 成功：n == 8；vals[0]=圆柱度 [1..3]=轴上点 [4..6]=单位轴向 [7]=半径
 */
POINT3DALG_EXPORT int Point3DAlg_MeasureCylinderForm(const Point3DAlg_PointCloud* in,
                                                     int fit, double distance_threshold,
                                                     double* out_values, int values_capacity,
                                                     int* out_value_count);

/* 位置度（孔位偏差表）：理论孔位列表 vs 实测圆心点云，逐理论位就近贪心
 * 配对（每实测点至多配一位，配对距离 <= match_radius）。
 * 底层 CloudProcessor::measurePositionDeviation。
 * measured：实测圆心点云（逐点取 XY；典型来源 = 各孔 FitModel method 3
 *   circle3D 的圆心；非有限坐标点剔除，不参与配对）。
 * params 布局（1+2T 个）：[0]=match_radius 配对半径（>=0；0 = 仅精确
 *   重合）+ T 组理论孔位 [x0,y0, x1,y1, ...]（T>=1，全须有限）。
 * 功能：按理论孔位表评估位置度——每个理论位就近贪心配一个实测圆心，回填
 *   dx/dy/dist 与该实测点行号。边界：只做**理论位 vs 实测点**的一对一配对与
 *   偏差统计（配对半径 match_radius 内），**不做孔拟合/圆心提取**（实测圆心
 *   来源见 FitModel method 3 circle3D：逐孔 ExtractCloud + FitModel）；不做
 *   基准坐标系换算；不改 measured/params。
 * 输出总览（4T 个 = 每个理论孔位 4 值，**按理论位顺序**排列，T 由
 *   param_count 决定）：
 *   [4k+0]=dx 实测−理论 X（mm）  [4k+1]=dy 实测−理论 Y（mm）
 *   [4k+2]=dist = sqrt(dx²+dy²)（mm，即该孔位置度偏差）
 *   [4k+3]=measured_idx 该理论位配到的实测点**行号**（无配到 = -1，此时
 *     dx/dy/dist 均为 0——注意与"恰好重合"的区别靠 idx 判别）
 * 内存所有权：out_values 调用方预分配，本函数不 malloc；out_value_count
 *   调用方栈上 int（必填，NULL → -1）；measured/params 只读。
 * 失败状态：入口先置 *out_value_count = 0；成功 = 4T；容量不足（-3）时
 *   回填 4T（两段式）；其余失败 out_values 保持调用方原值、count = 0。
 * 错误码：0 成功；-1 measured/out_value_count 为 NULL、measured 缺失
 *   （xyz NULL/count<=0）；-2 无有效实测点（全部被剔除）；-3 params
 *   NULL、param_count != 1+2T、match_radius<0 或理论位坐标含非有限值、
 *   out_values NULL 或容量不足（两段式回填 4T）；-4/-99 同全局约定。
 *
 * 调用链示例（完整链路：理论位表 + 实测圆心 → 偏差表 → 判定）：
 *   // params = [match_radius, x0,y0, x1,y1]（2 个理论位 → T=2 → 需要 4T=8 值）
 *   double ps[5] = {1.0, 10.0, 20.0, 30.0, 20.0};
 *   double vals[8];
 *   int n = 0;
 *   int r = Point3DAlg_MeasurePositionDeviation(&centers, ps, 5, vals, 8, &n);
 *   // 成功：n == 8；理论位 k = vals[4k]=dx [4k+1]=dy [4k+2]=dist [4k+3]=实测行号(-1 未配)
 */
POINT3DALG_EXPORT int Point3DAlg_MeasurePositionDeviation(
    const Point3DAlg_PointCloud* measured, const double* params, int param_count,
    double* out_values, int values_capacity, int* out_value_count);

/* 点云对给定平面方程的有符号残差数组（residual = n·p + d，逐点；
 * n 不归一时内部除 |n|，残差恒为真实距离口径）。非有限点输出 NaN。
 * 底层 CloudProcessor::planeResiduals。
 * params 布局（4 个）：[a,b,c,d] 平面方程（法向零向量或含非有限分量 → -3）。
 * 功能：把点云逐点代入给定平面方程，输出有符号距离数组（面形细查 / 自定义公
 *   差带统计的底层口径）。边界：只做**代入与符号归一**（n 不归一时内部除
 *   |n|，残差恒为真实距离）；**不做平面拟合**（平面从哪来见 FitModel
 *   method 11/12 或 MeasureCloud method 5）、不做离群剔除与统计——残差数组
 *   原样交给调用方。
 * 输出总览：
 *   out_residuals     残差数组（float × in->count）：out_residuals[i] 对应
 *                     in->xyz 第 i 行，**逐行对齐**；符号口径见上（法向哪侧
 *                     为正由 n 决定）；非有限点对应元素为 NaN；单位 mm。
 *   out_residual_count 必填（int）：成功 = 数组长度 = in->count。
 * 内存所有权：out_residuals **库 malloc（float × in->count）**，用
 *   Point3DAlg_FreeBuffer 释放；out_residual_count 调用方栈上 int。
 * 失败状态：入口先置 *out_residuals = NULL、*out_residual_count = 0；
 *   任何失败都保持这两个值（**不交付半截数组**）。
 * 错误码：0 成功；-1 in/out_residuals/out_residual_count 为 NULL、in
 *   缺失；-2 底层残差计算失败（防御路径，正常输入不触发）；-3 params
 *   不是 4 个或法向非法；-4/-99 同全局约定。
 *
 * 调用链示例（完整链路：算残差 → 统计/判超差 → FreeBuffer）：
 *   double plane[4] = {0.0, 0.0, 1.0, -5.0};   // z = 5 平面
 *   float* res = NULL;
 *   int rc = 0;
 *   int r = Point3DAlg_PlaneResiduals(&in, plane, 4, &res, &rc);
 *   // 成功：res[i] = in 第 i 点到平面的有符号距离（mm），逐行对齐
 *   Point3DAlg_FreeBuffer(res);
 */
POINT3DALG_EXPORT int Point3DAlg_PlaneResiduals(const Point3DAlg_PointCloud* in,
                                                const double* params, int param_count,
                                                float** out_residuals, int* out_residual_count);

/* =====================================================================
 * P2 批次（1.2.0 新增）：特征 / 关键点 / 表面重建 / 3D→2D 桥接
 * ===================================================================== */

/* ---------------------------------------------------------------------
 * 9.11a 法线估计（feature 组）
 * method：0=KNN（param = 近邻个数 k，>=3）
 *         1=radius（param = 搜索半径，>0；邻居上限固定 100，Open3D
 *           max_nn 语义；半径内不足 3 点 → 该点法线 = NaN，保留在输出中）
 * 功能：为每个点估计单位法向（顺手带出曲率），供重建/配准/特征描述使用。边界：
 *   - 只估计，**不做朝向一致化**（法向朝向未统一，需一致朝向时由下游重建/
 *     特征管线自行处理）；不改 in；
 *   - 只出法线+曲率，**不返回点坐标**（与 in 逐点对齐，用行号回查）；
 *   - 逐点邻居不足不构成失败（NaN 占位，见失败状态）。
 * 输出总览：
 *   out_normals  法线数组（float，**N×4 布局**）：每点连续 4 个 float
 *                [nx, ny, nz, curvature]——nx/ny/nz 为**单位法向**（无量纲，
 *                朝向未统一，需要一致朝向时用 ComputeFeature 前的
 *                orientNormals 管线或 ReconstructSurface 内部处理）；
 *                curvature 为曲率（1/mm，PCL pcl::Normal 字段顺手带出，
 *                选 N×4 而非 N×3）。点 i 的数据 = out_normals[4i .. 4i+3]。
 *                用 Point3DAlg_FreeBuffer 释放。
 *   out_count    必填（int）：成功 = 点数 N（与 in 一一对应）。
 * 内存所有权：out_normals **库 malloc（float × N×4）**，用
 *   Point3DAlg_FreeBuffer 释放；out_count 调用方栈上 int。
 * 失败状态：入口先置 *out_normals = NULL、*out_count = 0；任何失败都保持
 *   这两个值（不交付半截数组）。**逐点非法不构成失败**：radius 模式下
 *   邻居不足 3 点的点其三分量为 NaN 但仍占位（数组长度仍是 N）。
 *   输入含非有限坐标的点：法线逐点保留输出；radius 模式下半径内不足 3 点
 *   时法线三分量为 NaN；KNN 模式下 NaN 点的邻域结果未定义——下游重建/配准前先
 *   FilterCloud(method=4) 剔除，或交给 ReconstructSurface 入口自动剔除。
 * out_count：必填（NULL → -1）；成功 = 点数 N（与输入一一对应）。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 in/out_normals/out_count 为 NULL、in->xyz 为 NULL、in->count<=0；
 *   -2 法线估计失败（底层返回空，理论上不发生——输入非空即有输出）；
 *   -3 method 不是 0/1、param 非法（k<3、radius<=0）；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 * 注：C API only（容器无法经 ABI v1 端口流转）。
 *
 * 调用链示例（完整链路：估计 → 用 → 释放）：
 *   float* normals = NULL;
 *   int n = 0;
 *   // method 0 KNN：近邻个数 k=10，输出 N×4 [nx,ny,nz,curvature]
 *   int r0 = Point3DAlg_EstimateNormals(&in, 0, 10.0, &normals, &n);
 *   Point3DAlg_FreeBuffer(normals);
 *   // method 1 radius：搜索半径=0.5（半径内不足 3 点时法线三分量为 NaN）
 *   normals = NULL;
 *   int r1 = Point3DAlg_EstimateNormals(&in, 1, 0.5, &normals, &n);
 *   Point3DAlg_FreeBuffer(normals);
 */
POINT3DALG_EXPORT int Point3DAlg_EstimateNormals(const Point3DAlg_PointCloud* in, int method,
                                                 double param, float** out_normals, int* out_count);

/* ---------------------------------------------------------------------
 * 9.11b 特征描述（feature 组）
 * desc_type 与 param/out_dim 布局表：
 *   desc_type  语义             param                        out_dim
 *   0  FPFH 33 维直方图      特征计算半径（>0）             33
 *      （内部先按 KNN k=10 估计法线——SoA 容器无法传入法线，固定口径）
 *   1  逐点协方差            K 近邻个数（>=3）              9（3x3 行主序）
 *   2  马氏距离              忽略（传 0 即可）              1
 *      （要求点数>=4 且全有限，否则 -2）
 *   3  最近邻距离            取第 k 近邻（>=1）             1
 *      （每点到第 k 近邻的欧氏距离，可用均值估计点距）
 * 功能：按 desc_type 算逐点描述子（FPFH / 协方差 / 马氏距离 / 最近邻距离），
 *   供匹配、配准、点距估计与异常检测使用。边界：
 *   - 只算描述子，**不做匹配/配准/相似度检索**；不改 in；
 *   - 不返回点坐标（与 in 逐点对齐，用行号回查）；
 *   - FPFH 的法线在本函数内部固定按 KNN k=10 估计（SoA 容器传不进法线），
 *     调用方无法自定义；需要自定义法线时改用重建侧管线。
 * 输出总览：
 *   out_features  描述子数组（float，count×dim 个）：**行主序按点连续**——
 *                 点 i 的描述子 = out_features[(size_t)i*dim .. +dim-1]。
 *                 dim 由 desc_type 定（0→33、1→9、2→1、3→1）；单位：FPFH
 *                 直方图为无量纲、协方差为 mm²、马氏距离与最近邻距离为
 *                 mm 尺度（马氏为无量纲统计量）。
 *   out_dim       必填（int）：成功 = 每点维度（33/9/1/1）。
 *   out_count     必填（int）：成功 = 点数 N（与 in 一一对应）。
 * 内存所有权：out_features **库 malloc（float × N×dim）**，用
 *   Point3DAlg_FreeBuffer 释放；out_dim/out_count 调用方栈上 int。
 * 失败状态：入口先置 *out_features = NULL、*out_dim = 0、*out_count = 0；
 *   任何失败都保持这三个值（不交付半截数组）。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 in/out_features/out_dim/out_count 为 NULL、in->xyz 为 NULL、
 *      in->count<=0；
 *   -2 特征计算失败（FPFH 点数<3 或法线全无效；马氏点数<4 或含非有限点）；
 *   -3 desc_type 不是 0~3、param 非法（FPFH 半径<=0、协方差 k<3、
 *      最近邻距离 k<1）；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 * 注：C API only（容器无法经 ABI v1 端口流转）。
 *
 * 调用链示例（完整链路：算 → 用 → 释放）：
 *   float* feats = NULL;
 *   int dim = 0, n = 0;
 *   // desc_type 0 FPFH：param=特征半径 0.5，输出 33 维
 *   int r0 = Point3DAlg_ComputeFeature(&in, 0, 0.5, &feats, &dim, &n);
 *   Point3DAlg_FreeBuffer(feats);
 *   // desc_type 1 逐点协方差：param=K 近邻数 10，输出 9 值（3x3 行主序）
 *   feats = NULL;
 *   int r1 = Point3DAlg_ComputeFeature(&in, 1, 10.0, &feats, &dim, &n);
 *   Point3DAlg_FreeBuffer(feats);
 *   // desc_type 2 马氏距离：param 忽略传 0，输出 1 值（点数>=4 且全有限）
 *   feats = NULL;
 *   int r2 = Point3DAlg_ComputeFeature(&in, 2, 0.0, &feats, &dim, &n);
 *   Point3DAlg_FreeBuffer(feats);
 *   // desc_type 3 最近邻距离：param=取第 k=3 近邻，输出 1 值
 *   feats = NULL;
 *   int r3 = Point3DAlg_ComputeFeature(&in, 3, 3.0, &feats, &dim, &n);
 *   Point3DAlg_FreeBuffer(feats);
 */
POINT3DALG_EXPORT int Point3DAlg_ComputeFeature(const Point3DAlg_PointCloud* in, int desc_type,
                                                double param, float** out_features,
                                                int* out_dim, int* out_count);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.detect_keypoints","name":"点云关键点","group":"3D 点云","category":"处理","description":"点云关键点检测：type 0=Harris3D（radius=邻域搜索半径，threshold=响应阈值>=0 越小保留越多，NMS 恒开）1=ISS3D（radius=显著性半径>0 典型点距数倍，threshold=非极大值抑制半径>0 典型<radius）；输出关键点云（无颜色，查看器按高度伪彩上色），数量并入节点消息；理想解析曲面 ISS3D 恒 0 检出属已知限制"},
//   "method": "Point3DAlg_DetectKeypoints",
//   "inputs": [
//     {"name":"输入","type":"cloud"}
//   ],
//   "params": [
//     {"name":"type","label":"关键点类型","type":"int","default":0,"min":0,"max":1,"description":"0=Harris3D 1=ISS3D"},
//     {"name":"radius","label":"半径","type":"number","default":0.5,"min":0.0001,"max":1000000,"description":"Harris3D：邻域搜索半径（>0）/ ISS3D：显著性半径（>0，典型取点距数倍）"},
//     {"name":"threshold","label":"阈值","type":"number","default":0,"min":0,"max":1000000,"description":"Harris3D：响应阈值（>=0，越小保留越多）/ ISS3D：非极大值抑制半径（须 >0，典型 < radius）"}
//   ],
//   "outputs": [
//     {"name":"关键点","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* ---------------------------------------------------------------------
 * 9.11c 关键点检测（keypoint 组）
 * type：0=Harris3D  1=ISS3D
 * type 语义与参数映射（radius/threshold 双参数按 type 复用）：
 *   0  Harris3D   radius = 邻域搜索半径（>0）；threshold = 响应阈值
 *                 （>=0，越小保留越多；非极大值抑制恒开启）
 *   1  ISS3D      radius = salient_radius 显著性半径（>0，典型取点距
 *                 数倍）；threshold = non_max_radius 非极大值抑制半径
 *                 （>0，典型 < salient_radius）
 * 功能：按 type 检出点云关键点（0=Harris3D 1=ISS3D），输出关键点子集云。边界：
 *   - 只检关键点，**不做描述子/匹配**（描述子见 ComputeFeature）；
 *   - 输出点是 in 中选中点的**副本**（坐标原样，不重排、不合成）；
 *   - 0 关键点即 -2（不交付空云）；理想解析曲面上 ISS3D 恒 0 属已知限制。
 * 输出总览：
 *   out->xyz    关键点坐标（float × 3×count，库 malloc），单位 mm；内容为
 *               in 中选中点的**副本**（不带颜色/法线，只有 xyz）。
 *   out->count  关键点个数（>=1；0 个 → -2，不交付空云）。
 * 内存所有权：out 为调用方栈上结构体，但其 xyz **由本函数 malloc** ——
 *   成功（含后续失败）都必须用 Point3DAlg_FreeCloud(out) 释放。
 * 失败状态：**入口先 ResetOut(out)**（xyz=NULL、count=0，调用方原值被
 *   丢弃，若其中有旧缓冲需在调用前自行释放）；失败时保持 xyz=NULL、
 *   count=0。**in == out 别名传入 → -1，且此时不 ResetOut**（避免清空
 *   输入指针造成泄漏）。
 * 数据注记（ISS3D）：显著性条件要求邻域散布矩阵最小特征值严格 > 0——
 *   无噪声的精确解析曲面（如理想圆柱/平面）上邻域严格共面 → e3 恒 0 →
 *   恒 0 关键点（-2）；真实扫描或带噪合成数据不受影响（实现时实测定位）。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 in/out 为 NULL、in->xyz 为 NULL、in->count<=0；
 *   -2 无关键点（0 检出）；
 *   -3 type 不是 0/1、radius/threshold 非法（见上表）；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 *
 * 调用链示例（完整链路：检测 → 用 → FreeCloud）：
 *   // type 0 Harris3D：radius=邻域搜索半径 0.5，threshold=响应阈值 0.0
 *   Point3DAlg_PointCloud keys = {0};
 *   int r0 = Point3DAlg_DetectKeypoints(&in, 0, 0.5, 0.0, &keys);
 *   Point3DAlg_FreeCloud(&keys);
 *   // type 1 ISS3D：radius=显著性半径 1.0，threshold=非极大值抑制半径 0.3
 *   Point3DAlg_PointCloud keys2 = {0};
 *   int r1 = Point3DAlg_DetectKeypoints(&in, 1, 1.0, 0.3, &keys2);
 *   Point3DAlg_FreeCloud(&keys2);
 */
POINT3DALG_EXPORT int Point3DAlg_DetectKeypoints(const Point3DAlg_PointCloud* in, int type,
                                                 double radius, double threshold,
                                                 Point3DAlg_PointCloud* out);

/* ---------------------------------------------------------------------
 * 9.12 表面重建（surface 组）
 *
 * 功能：把一个点云重建为三角网格（Point3DAlg_Mesh），按 type 选重建算法。边界：
 *   - 只重建，**不做网格后处理**（平滑/抽稀/裁剪/面积体积见 §9.12a MeshOp）；
 *   - 不改输入点云；不做配准（§7.5）、不做分段拟合（§9.7/§9.8）；
 *   - type 2（MLS）在语义上不是网格算子——**只出顶点，face_count 恒 0**；
 *   - type 8（organizedFastMesh）**恒返回 -2**：SoA 容器表达不了有序点云
 *     （height 恒 1），保留枚举与报错口径供宿主显式感知；
 *   - type 0/1 的凸/凹包只回顶点+面片，不含原云中间点。
 * Point3DAlg_Mesh 容器（SoA POD，见下方结构体注释）；faces 为三角面索引
 * （每面连续 3 个 int），底层四边形面已统一扇形三角化（CloudProcessor
 * meshFromPolygonMesh 同口径）。 */
typedef struct Point3DAlg_Mesh {
    float* vertices;      /* 3V，x/y/z 交错 */
    int    vertex_count;  /* 顶点数 V */
    int*   faces;         /* 3F，每面连续 3 个顶点索引 */
    int    face_count;    /* 三角面数 F */
} Point3DAlg_Mesh;

/* owning 句柄保持独立定义（§4.3）。布局契约：32 B。 */
ALGO_STATIC_ASSERT(sizeof(Point3DAlg_Mesh) == 32, "Point3DAlg_Mesh must be 32B");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_Mesh, vertices) == 0, "Point3DAlg_Mesh.vertices offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_Mesh, vertex_count) == 8, "Point3DAlg_Mesh.vertex_count offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_Mesh, faces) == 16, "Point3DAlg_Mesh.faces offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_Mesh, face_count) == 24, "Point3DAlg_Mesh.face_count offset");

/* 功能：见上方 §9.12 组首（点云 → 三角网格，按 type 选重建算法 + 边界）；
 * 本段只补 type 分派、法线自动管线与 NaN 输入口径。
 * type 与 params 布局表（params 为 double 数组，数量不符 → -3）：
 *   type  语义                 params 布局
 *   0  convexHull 凸包         无参数（本层直接调 PCL ConvexHull 取面片——
 *                              CloudProcessor::surfaceConvexHull 只回顶点云）
 *   1  concaveHull 凹包        [0]=alpha（>0，越小越贴合）      param_count == 1
 *                              （本层直接调 PCL ConcaveHull；与 type 0
 *                              相同，CloudProcessor 同名算子只回顶点云）
 *   2  MLS 平滑重采样          [0]=radius（>0，须大于点距）
 *                              [1]=polynomial_order 可选（>=1，默认 2）
 *                              [2]=voxel_size 可选（>0 开启体素膨胀
 *                              上采样，<=0 仅投影平滑，默认 0）
 *                              param_count ∈ [1,3]。输出仅顶点
 *                              （face_count=0，MLS 是点云算子非网格算子）
 *   3  Poisson 泊松重建        [0]=depth 可选（八叉树深度，默认 9）
 *                              [1]=iso_divide 可选（>=1，否则 -3；默认 8；
 *                              >depth 时底层自动钳到 depth，不报错）
 *                              [2]=samples_per_node 可选（>0，否则 -3；
 *                              默认 1.0）
 *                              param_count ∈ [0,3]。法线由本接口内部估计并强制
 *                              朝向一致化（见下），depth<2 → -3
 *   4  greedyProjection 贪婪   [0]=search_radius（>0，典型点距 2~5 倍）
 *      投影三角化              [1]=mu 可选（默认 2.5）  [2]=max_neighbors
 *                              可选（默认 100，>=3）
 *                              param_count ∈ [1,3]
 *   5  marchingCubes Hoppe     [0]=resolution 可选（>=8，默认 64）
 *   6  marchingCubesRBF        [0]=resolution 可选（>=8，默认 64）
 *                              [1]=off_surface_epsilon 可选（离面绝对
 *                              位移，与坐标同单位，>0，默认 0.1）
 *   7  gridProjection 网格投影 [0]=resolution（>0，体素边长）  param_count == 1
 *                              [1]=padding_size 可选（0~3，默认 1；
 *                              每体素邻域需 >=10 点——稀疏云返回 -2）
 *   8  organizedFastMesh       [0]=triangle_pixel_size 可选（>=1，默认 1）
 *                              [1]=adaptive_cut 可选（1=自适应对角线，
 *                              默认 1）。**恒 -2**：SoA 容器表达不了
 *                              有序点云（height 恒 1），保留枚举与报错
 *                              口径供宿主显式感知
 *
 * 法线自动管线（type 3~7）：本接口内部先按 KNN k=10 估计法线，再经
 * orientNormalsConsistentTangentPlane（MST 传播，k=30）统一朝向后传入
 * 底层重建——§9.12 强制约束"Poisson 前必须统一法线朝向"，对同样吃法线的
 * greedy/marchingCubes/gridProjection 一并执行。
 * NaN 输入口径：输入含非有限坐标点/法线邻域退化点时，底层重建入口统一
 * 剔除 NaN/Inf 坐标与 NaN/零长法线的点再重建（有效点占比 <50% → 整体
 * 拒绝，本层报 -2），不会静默产出坏网格——输出顶点数 = 有效点数 <= 输入
 * 点数（被剔除点不参与重建）。
 * 输出总览（一次调用全部回填）：
 *   out_mesh->vertices       顶点坐标（float，3V 个，x/y/z 交错），单位 mm。
 *   out_mesh->vertex_count   顶点数 V >= 1。
 *   out_mesh->faces          三角面顶点索引（int，3F 个，每面连续 3 个索引，
 *                            取值 0..V-1，单位：无）。
 *   out_mesh->face_count     三角面数 F；**type 2（MLS）恒 0**，其余 >= 1。
 *   网格自洽：vertices 与 faces 恒配套（F=0 只发生在 MLS）；重建输出顶点
 *   数 = 有效点数 <= in->count（被剔除点不参与重建，见 NaN 输入口径）。
 *
 * 内存所有权：out_mesh 为调用方栈上结构体，但其 vertices/faces **由本函数
 *   malloc**——成功（含后续失败）都必须用 Point3DAlg_FreeMesh(&mesh) 释放
 *   （内部先 free 两缓冲再全部清零，NULL 安全）。调用方自备缓冲**不得**用它
 *   释放。
 *
 * 失败状态（返回码 != 0 时逐输出被置成什么）：
 *   入口统一动作：先清零 out_mesh（vertices=NULL、vertex_count=0、faces=NULL、
 *     face_count=0）——**调用方原有缓冲不释放就调本函数会泄漏**，请先自行
 *     FreeMesh 或保证容器为空。
 *   任何失败（-1/-2/-3/-4/-99）：保持上面的全零状态——**不交付半截网格**。
 *   成功判定请用返回码；vertex_count>0 且（type==2 或 face_count>0）即有效网格。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 in/out_mesh 为 NULL、in->xyz 为 NULL、in->count<=0；
 *   -2 重建失败/空网格（含 type 8 有序点云限制、gridProjection 稀疏拒算）；
 *   -3 type 不是 0~8、param_count 与布局表不符、参数值非法（见上表）；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 * 注：C API only（容器无法经 ABI v1 端口流转）。
 *
 * 调用链示例（完整链路：重建 → 用（MeshOp）→ FreeMesh；每次调前容器须为空）：
 *   Point3DAlg_Mesh mesh = {0};
 *   // type 0 凸包：无参数
 *   int r0 = Point3DAlg_ReconstructSurface(&in, 0, NULL, 0, &mesh);
 *   Point3DAlg_FreeMesh(&mesh);
 *   // type 1 凹包：alpha=0.5
 *   double p1[] = {0.5};
 *   int r1 = Point3DAlg_ReconstructSurface(&in, 1, p1, 1, &mesh);
 *   Point3DAlg_FreeMesh(&mesh);
 *   // type 3 泊松重建：depth=9，iso_divide=8，samples_per_node=1.0
 *   double p3[] = {9.0, 8.0, 1.0};
 *   int r3 = Point3DAlg_ReconstructSurface(&in, 3, p3, 3, &mesh);
 *   Point3DAlg_FreeMesh(&mesh);
 *   // type 4 贪婪投影三角化：search_radius=0.5，mu=2.5，max_neighbors=100
 *   double p4[] = {0.5, 2.5, 100.0};
 *   int r4 = Point3DAlg_ReconstructSurface(&in, 4, p4, 3, &mesh);
 *   Point3DAlg_FreeMesh(&mesh);
 */
POINT3DALG_EXPORT int Point3DAlg_ReconstructSurface(const Point3DAlg_PointCloud* in, int type,
                                                    const double* params, int param_count,
                                                    Point3DAlg_Mesh* out_mesh);

/* 释放 Point3DAlg_Mesh（NULL 安全）：free vertices + free faces 后全部清零。
 * 只用于本库分配的缓冲；调用方自备缓冲不得用它释放。
 *
 * 功能：释放库 malloc 的顶点/面片两缓冲并复位四个字段（两个指针 NULL、两个
 *   计数 0）；可重复调用（第二次变空操作）。
 * 输出总览：**无输出端口**（void 返回）——网格容器是入参兼被复位对象。
 * 内存所有权：free 的正是本库 malloc 的两缓冲；调用方自备缓冲不得用它释放。
 * 失败状态：无失败路径（NULL 直接返回），故无返回码。
 * 调用链示例（每次重建/网格操作前容器须为空）：
 *   Point3DAlg_Mesh mesh = {0};
 *   Point3DAlg_ReconstructSurface(&in, 0, &p1, 1, &mesh);
 *   // ... 用 mesh，或先 Point3DAlg_FreeMesh(&mesh) 再喂给 MeshOp ...
 *   Point3DAlg_FreeMesh(&mesh);
 */
POINT3DALG_EXPORT void Point3DAlg_FreeMesh(Point3DAlg_Mesh* mesh);

/* ---------------------------------------------------------------------
 * 网格处理与度量（MeshOp；输入 in 为只读网格，输出按 op 分流）
 *
 * 功能：对输入网格做一次处理或度量，按 op 选动作。边界：
 *   - 输入网格**只读**，op 0/1/2 的结果写入 out_mesh（不改 in）；
 *   - op 3/4 是纯度量（面积/体积），op 5/6/7 是纯计算（距离/法线），均不产出
 *     新网格；体积仅对**闭合水密**网格有物理意义；
 *   - 不做重建（网格从哪来见 §9.12），不做配准/拟合；
 *   - op 5 的查询点走 params（3N 个 double），面向少量点；整片点云 vs 网格
 *     见 §9.12a MeasurePointToMeshSignedDistance。
 * op 与 params/出参分流表（数量不符 → -3；所需出参为 NULL → -1）：
 *   op  语义                  params 布局                出参
 *   0  laplacianSmooth        [0]=iterations（>=1）      out_mesh（顶点/
 *      网格拉普拉斯平滑       [1]=lambda（(0,1] 步长）      面数不变）
 *                             param_count == 2
 *   1  clusterDecimate        [0]=cell（>0 体素边长）    out_mesh
 *      网格顶点聚类抽稀       param_count == 1
 *   2  cropByOBB 网格裁剪     params[0..14]=center xyz + out_mesh（保留三顶点
 *                             extents xyz(半长>0) +        全在盒内的面，
 *                             rotation 9 行主序（行=主轴， 重编号）
 *                             与 ExtractCloud cropOBB 同约定）
 *                             param_count == 15
 *   3  area 总表面积          无参数                     out_scalar（双精度）
 *   4  volume 有向体积        无参数                     out_scalar（仅闭合
 *                                                          水密网格有物理意义）
 *   5  pointToMeshDistance    params=查询点列表           out_array/out_array_
 *      点到网格最近距离       [x0,y0,z0, x1,y1,z1, ...]    count：N 个距离
 *                             （param_count=3N，N>=1）     （欧氏，FreeBuffer
 *                                                          释放；非有限查询点
 *                                                          → NaN）
 *   6  faceNormals 面法线     无参数                     out_array=3F 个
 *                                                          float（out_array_
 *                                                          count=F 条，每条
 *                                                          3 个单位分量，退化
 *                                                          面=(0,0,0)）
 *   7  vertexNormals 顶点法线 无参数                     out_array=3V 个
 *                                                          float（out_array_
 *                                                          count=V 条；相邻面
 *                                                          面积加权平均）
 * 法线输出处理说明（9.12 实施决策）：Mesh 容器无顶点属性位，法线"写回
 * out_mesh 顶点属性"不可行——op 6/7 改为输出到独立 float 数组（out_array，
 * FreeBuffer 释放），op 5 的逐点距离同走 out_array。
 *
 * 输出总览（按 op 只回填其中一组，其余保持失败状态的全零；单位 mm，法线为
 *   无量纲单位分量）：
 *   op 0/1/2 → out_mesh：语义同 §9.12 的容器（vertices 3V 交错 / vertex_count /
 *     faces 3F / face_count）。cropByOBB 只保留**三顶点全在盒内**的面并重编号。
 *   op 3     → *out_scalar：总表面积（mm²，各三角面面积求和）。
 *   op 4     → *out_scalar：有向体积（mm³，散度定理；闭合水密才有意义，
 *     非水密时的数值无物理含义）。
 *   op 5     → out_array（float × N，N = param_count/3）：第 i 个 = 第 i 个查询
 *     点（params[3i..3i+2]）到网格的**无符号最近距离**（mm）；非有限查询点
 *     → NaN。out_array_count = N。
 *   op 6     → out_array（float × 3F）：每面 3 个单位法向分量；退化面 = (0,0,0)。
 *     out_array_count = F（**面数条**，不是 float 个数）。
 *   op 7     → out_array（float × 3V）：每顶点 3 个面积加权单位法向分量；
 *     out_array_count = V（**顶点数条**）。
 *
 * 内存所有权：
 *   out_mesh    调用方栈上结构体，其 vertices/faces **由本函数 malloc** → 用
 *               Point3DAlg_FreeMesh 释放（op 0/1/2）。
 *   out_scalar  调用方栈上 double，只写不 malloc（op 3/4）。
 *   out_array   **库 malloc（float 数组）**→ 用 Point3DAlg_FreeBuffer 释放
 *               （op 5/6/7）；out_array_count 调用方栈上 int。
 *
 * 失败状态（返回码 != 0 时逐输出被置成什么）：
 *   入口统一动作：**先清零 out_mesh（同 §9.12）+ 置 out_array=NULL、
 *     *out_array_count=0**，然后才校验入参（顺序有意：先清后判，失败时出参
 *     已是干净状态）。out_scalar 不预置（仅 op 3/4 成功时写入）。
 *   任何失败：保持上述全零/不写状态——**不交付半截网格或半截数组**。
 *   调用方传入非空 out_mesh 前须自行 FreeMesh（其旧缓冲会被清零丢弃）。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 in 或 op 所需出参为 NULL（0/1/2 需 out_mesh，3/4 需 out_scalar，
 *      5/6/7 需 out_array+out_array_count）；
 *   -2 结果为空（0/1/2 输出网格无面片、输入网格无效）；
 *   -3 op 不是 0~7、param_count 与布局表不符（含 op 5 的 params 缺失/
 *      非 3 倍数）、参数值非法（见上表）；
 *   -4 内存分配失败；
 *   -99 PCL 异常。
 * 注：C API only（容器无法经 ABI v1 端口流转）。
 *
 * 调用链示例（完整链路：处理/度量 → 用 → 按 op 选释放函数）：
 *   // op 0 拉普拉斯平滑：iterations=10，lambda=0.5，输出网格
 *   double p0[] = {10.0, 0.5};
 *   Point3DAlg_Mesh smoothed = {0};
 *   int r0 = Point3DAlg_MeshOp(&mesh, 0, p0, 2, &smoothed, NULL, NULL, NULL);
 *   Point3DAlg_FreeMesh(&smoothed);
 *   // op 3 总表面积：无参数，输出标量到 out_scalar
 *   double area = 0.0;
 *   int r3 = Point3DAlg_MeshOp(&mesh, 3, NULL, 0, NULL, &area, NULL, NULL);
 *   // op 5 点到网格距离：两个查询点 (0,0,0) 与 (1,2,3)，输出 2 个 float 距离
 *   double q[] = {0,0,0, 1,2,3};
 *   float* dists = NULL;
 *   int dcount = 0;
 *   int r5 = Point3DAlg_MeshOp(&mesh, 5, q, 6, NULL, NULL, &dists, &dcount);
 *   Point3DAlg_FreeBuffer(dists);
 *   // op 6 面法线：无参数，输出 3F 个 float（每面 3 个单位分量）
 *   float* normals = NULL;
 *   int fcount = 0;
 *   int r6 = Point3DAlg_MeshOp(&mesh, 6, NULL, 0, NULL, NULL, &normals, &fcount);
 *   Point3DAlg_FreeBuffer(normals);
 */
POINT3DALG_EXPORT int Point3DAlg_MeshOp(const Point3DAlg_Mesh* in, int op,
                                        const double* params, int param_count,
                                        Point3DAlg_Mesh* out_mesh, double* out_scalar,
                                        float** out_array, int* out_array_count);

/* ---------------------------------------------------------------------
 * 9.12a 点到闭合网格带符号距离（GD&T 组第 5 项，1.5.0 新增——声明置于
 * MeshOp 之后因 Point3DAlg_Mesh typedef 在本段定义；组内其余 4 接口见
 * §9.10a）
 * 带符号距离数组（内负外正；距离 = 点到三角面精确最近距离，符号 = 固定
 * 斜向射线穿越三角面次数奇偶——奇为内，与面绕向无关）。仅闭合（水密）
 * 网格符号有物理意义，非水密网格距离仍准、符号无意义。
 * 底层 CloudProcessor::measurePointToMeshSignedDistance（暴力 O(n·f)，
 * 网格大时调用方先用 MeshOp op 1 减面）。非有限点输出 NaN。
 * MeshOp op 5（无符号逐点距离，params 承载查询点）已覆盖"少量查询点"
 * 场景；本接口面向"整片点云 vs 检测网格"的批量口径（SoA 点云入参）。
 * in：查询点云（逐点求解）；mesh：目标网格（只读）。
 * 功能：整片点云 vs 闭合网格的逐点带符号距离（内负外正），供余量/干涉/贴合
 *   判定。边界：
 *   - 只算距离与符号，**不回传最近面片/接触点**，不做配准；
 *   - 符号依赖网格闭合（水密）：非水密时距离仍准、符号无意义；
 *   - 暴力 O(n·f)，网格大时先用 MeshOp op 1 减面。
 * 输出总览：
 *   out_distances       带符号距离数组（float × in->count，**逐行对齐**：
 *                       out_distances[i] 对应 in->xyz 第 i 行）。
 *                       **符号：内负外正**（固定斜向射线穿越面数奇偶决定，
 *                       与面绕向无关）；非有限查询点 → NaN。单位 mm。
 *   out_distance_count  必填（int）：成功 = 数组长度 = in->count。
 * 内存所有权：out_distances **库 malloc（float × in->count）**，用
 *   Point3DAlg_FreeBuffer 释放；out_distance_count 调用方栈上 int。
 * 失败状态：入口先置 *out_distances = NULL、*out_distance_count = 0；任何
 *   失败都保持这两个值（**不交付半截数组**）。
 * 错误码：0 成功；-1 in/mesh/out_distances/out_distance_count 为 NULL、
 *   in 缺失或 mesh 无效（vertices/faces NULL、数量<=0）；-2 防御路径（底层
 *   返回空——入口已拦空输入，正常不触发）；-4/-99 同全局约定。
 * 注：C API only（容器无法经 ABI v1 端口流转）。
 *
 * 调用链示例（完整链路：算 → 用 → FreeBuffer）：
 *   float* sd = NULL; int sdc = 0;
 *   int rs = Point3DAlg_MeasurePointToMeshSignedDistance(&in, &mesh, &sd, &sdc);
 *   if (rs == 0) { }   // sd[i] < 0 即点在网格内部
 *   Point3DAlg_FreeBuffer(sd);
 */
POINT3DALG_EXPORT int Point3DAlg_MeasurePointToMeshSignedDistance(
    const Point3DAlg_PointCloud* in, const Point3DAlg_Mesh* mesh,
    float** out_distances, int* out_distance_count);

/* ---------------------------------------------------------------------
 * 9.13 3D→2D 桥接（heightmap 组）
 * Point3DAlg_HeightMap 容器：镜像 shapely HeightMap 结构（CloudIO.h/
 * CloudProcessor.h 权威），拍平成 POD C 容器。数据为 float 高度格，宿主
 * 可直接按 width×height 单通道浮点图（对应 Image2DAlg 的 CV_32F 口径）
 * 使用——空格 = NaN，配合 mask（1=有点）区分"高度恰好为 0"与"无点"；
 * 转 8U 灰度显示由宿主按 cells+mask 自行映射（库不预压缩）。
 * 坐标：col=(x-x0)/cell、row=(y-y0)/cell，row 0 = y 最小（imshow 显示
 * 时 Y 向下，与 Image2DAlg 图像坐标系一致）。 */
typedef struct Point3DAlg_HeightMap {
    int            width;   /* 列数（X 方向栅格数） */
    int            height;  /* 行数（Y 方向栅格数） */
    double         x0;      /* 栅格 (0,0) 的 X（= 有效点 x 最小值） */
    double         y0;      /* 栅格 (0,0) 的 Y（= 有效点 y 最小值） */
    double         cell;    /* 栅格边长（与坐标同单位） */
    float*         cells;   /* width*height 行优先 z 值；空格 = NaN */
    unsigned char* mask;    /* width*height；1=有点 / 0=空 */
    int            valid;   /* 1 = 有效图 */
} Point3DAlg_HeightMap;

/* owning 句柄保持独立定义（§4.3）。布局契约：56 B。 */
ALGO_STATIC_ASSERT(sizeof(Point3DAlg_HeightMap) == 56, "Point3DAlg_HeightMap must be 56B");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_HeightMap, width) == 0, "Point3DAlg_HeightMap.width offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_HeightMap, height) == 4, "Point3DAlg_HeightMap.height offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_HeightMap, x0) == 8, "Point3DAlg_HeightMap.x0 offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_HeightMap, y0) == 16, "Point3DAlg_HeightMap.y0 offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_HeightMap, cell) == 24, "Point3DAlg_HeightMap.cell offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_HeightMap, cells) == 32, "Point3DAlg_HeightMap.cells offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_HeightMap, mask) == 40, "Point3DAlg_HeightMap.mask offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_HeightMap, valid) == 48, "Point3DAlg_HeightMap.valid offset");

/* 释放 Point3DAlg_HeightMap（NULL 安全）：free cells + free mask 后全部
 * 清零。只用于本库分配的缓冲。
 *
 * 功能：释放库 malloc 的 cells/mask 两缓冲并复位容器（两指针 NULL、宽高 0、
 *   valid=0）；可重复调用（第二次变空操作）。
 * 输出总览：**无输出端口**（void 返回）——容器是入参兼被复位对象。
 * 内存所有权：free 的正是本库 malloc 的两缓冲；调用方自备缓冲不得用它释放。
 * 失败状态：无失败路径（NULL 直接返回），故无返回码。
 * 调用链示例：
 *   Point3DAlg_HeightMap hm = {0};
 *   Point3DAlg_CloudToHeightMap(&in, 0.5, &p3, 3, &hm);
 *   // ... 用 hm（格值/掩码/宽高） ...
 *   Point3DAlg_FreeHeightMap(&hm);
 */
POINT3DALG_EXPORT void Point3DAlg_FreeHeightMap(Point3DAlg_HeightMap* hm);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.height_map","name":"点云高度图","group":"3D 点云","category":"处理","description":"点云栅格化为高度图（3D→2D 显示桥）：XY 栅格取格内 z（mode 0=最高 1=最低 2=平均 3=点计数密度），高度归一化映射为 8U 灰度图（zmin→0、zmax→255，mask=0 空格填 0）输出 BGRA——下游可接 2D 全部图像算子（阈值/连通域/拟合等）做 AOI 检出；栅格参数与有效率并入节点消息；row 0 = y 最小，与 2D 图像坐标系一致"},
//   "method": "Point3DAlg_CloudToHeightMap",
//   "inputs": [
//     {"name":"输入","type":"cloud"}
//   ],
//   "params": [
//     {"name":"cell","label":"栅格边长","type":"number","default":0.1,"min":0.0001,"max":1000000,"description":"栅格边长（与点云坐标同单位，>0；总格数上限 2000 万，超出报错）"},
//     {"name":"mode","label":"栅格取值","type":"int","default":0,"min":0,"max":3,"description":"0=每格最高z 1=每格最低z 2=每格平均z 3=点计数密度（密度图同样归一化显示）"}
//   ],
//   "outputs": [
//     {"name":"高度图","type":"image"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* 点云 XY 栅格化为高度图（3D AOI → 2D ImageProcessor 全部算子的桥）。
 * cell：栅格边长（>0；总栅格数上限 2000 万，超出 → -2）。
 * mode：0=每格取最高 z  1=每格取最低 z  2=每格平均 z  3=点计数密度
 *       （其他值 → -3）。
 * 功能：按 XY 正方格把点云聚合为 2D 高度图（栅格 z）。边界：
 *   - 只做栅格化，**不上色、不压缩为 8 位**（灰度映射由宿主按 cells+mask 自做，
 *     见 §9.13 容器注释）；不做填充/插值（空格的 cells 恒 NaN、mask=0）；
 *   - 不改输入；非有限坐标/高度的点自动剔除，不报错；
 *   - 反向（高度图 → 点云）见 HeightMapToCloud；双表面求差见 ThicknessMap。
 *
 * 输出总览：
 *   out->width/height  栅格列数/行数（>=1）；总格数 <= 2000 万。
 *   out->x0/y0         栅格 (0,0) 的 X/Y（= 有效点 x/y 最小值），mm。
 *   out->cell          栅格边长（= 入参 cell），mm。
 *   out->cells         width×height 行优先 z 值（float）：mode 0~2 为 mm 高度，
 *                      mode 3 为**该格点个数**（无量纲）；空格 = NaN。
 *   out->mask          width×height（unsigned char）：1=有点 / 0=空——用它区分
 *                      "高度恰好为 0" 与 "无点"（cells 的 NaN 只是辅助）。
 *   out->valid         1 = 有效图（成功恒 1；0 仅出现在失败/清零后）。
 *   坐标口径：col=(x-x0)/cell、row=(y-y0)/cell，**row 0 = y 最小**。
 *
 * 内存所有权：out 为调用方栈上结构体，但其 cells/mask **由本函数 malloc** ——
 *   成功（含后续失败）都必须用 Point3DAlg_FreeHeightMap(out) 释放（先 free
 *   两缓冲再全部清零，NULL 安全）；调用方自备缓冲不得用它释放。
 *
 * 失败状态：入口先清零 out（valid=0、width/height=0、cells/mask=NULL）；任何
 *   失败都保持该全零状态（**不交付半截栅格**）；成功则 valid=1 且
 *   width/height >= 1。**调用前 out 若已有缓冲须先自行释放**（清零会丢指针）。
 * 错误码（本接口口径）：
 *   0 成功；-1 in/out 为 NULL、in->xyz 为 NULL、in->count<=0；
 *   -2 栅格化失败（无有效点/超 2000 万格上限）；
 *   -3 cell<=0、mode 不是 0~3；-4 内存分配失败；-99 PCL 异常。
 *
 * 调用链示例（完整链路：栅格化 → 用（可喂 2D 算子）→ FreeHeightMap）：
 *   Point3DAlg_HeightMap hm = {0};
 *   // cell=0.1，mode=0：每格取最高 z
 *   int r0 = Point3DAlg_CloudToHeightMap(&in, 0.1, 0, &hm);
 *   Point3DAlg_FreeHeightMap(&hm);
 *   // cell=0.2，mode=2：每格取平均 z
 *   int r2 = Point3DAlg_CloudToHeightMap(&in, 0.2, 2, &hm);
 *   Point3DAlg_FreeHeightMap(&hm);
 */
POINT3DALG_EXPORT int Point3DAlg_CloudToHeightMap(const Point3DAlg_PointCloud* in,
                                                  double cell, int mode,
                                                  Point3DAlg_HeightMap* out);

/* 高度图反向点云化：每个有效格
 * （mask=1）生成一个点，坐标取格心
 * x = x0+(col+0.5)*cell、y = y0+(row+0.5)*cell、z = cells 值
 * （mode=3 密度图的 z 即计数值；mask=1 但 cells 为 NaN 的手工构造输入
 * 会产出 z=NaN 的点——本层不自检，建议只用 CloudToHeightMap/ThicknessMap
 * 的输出）。
 * 功能：把高度图里每个有效格（mask=1）还原为一个点，用于 3D→2D→3D 往返闭环
 *   （如 2D 算子选出的区域回到点云坐标）。边界：只按格心反投影、**不做插补/
 *   去重/法线**；不改 hm；格心坐标 = x0+(col+0.5)*cell、y0+(row+0.5)*cell。
 *
 * 输出总览：
 *   out->xyz     点坐标（float × 3×count，库 malloc），mm；点序 = 行主序
 *                （row 外、col 内），z 取该格 cells 值（mode 3 密度图的 z 即
 *                计数值）。
 *   out->count   有效格个数（>=1）。
 * 内存所有权：out 为调用方栈上结构体，但 xyz **由本函数 malloc** → 用
 *   Point3DAlg_FreeCloud(out) 释放。
 * 失败状态：入口先 ResetOut(out)（xyz=NULL、count=0）；任何失败都保持该值
 *   （**不交付空云**）。**in == out 别名传入 → -1 且不 ResetOut**。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 hm/out 为 NULL、结构字段不一致（cells/mask 为 NULL。注：HeightMap
 *      结构本身不携带缓冲长度，调用方须保证 cells/mask 各含
 *      width*height 个元素——长度不足属调用方错误，无法在本层校验）；
 *   -2 hm 无效（valid=0）/宽高<=0/无有效格；
 *   -4 内存分配失败；-99 PCL 异常。
 *
 * 调用链示例（完整链路：高度图 → 点云 → 用 → FreeCloud）：
 *   Point3DAlg_PointCloud back = {0};
 *   if (Point3DAlg_HeightMapToCloud(&hm, &back) == 0) {
 *       // back.count 个格心点（3D→2D→3D 往返闭环）
 *   }
 *   Point3DAlg_FreeCloud(&back);
 * 注：C API only（容器无法经 ABI v1 端口流转）。 */
POINT3DALG_EXPORT int Point3DAlg_HeightMapToCloud(const Point3DAlg_HeightMap* hm,
                                                  Point3DAlg_PointCloud* out);

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.thickness_map","name":"厚度图","group":"3D 点云","category":"测量","description":"同一工件上/下表面两点云沿 Z 配对求差（板厚/锡膏厚度测量）：栅格范围取两云 XY 包围盒并集，顶面每格取最高 z、底面每格取最低 z，同格双有效 → 厚度 = zTop - zBottom（负厚度保留不钳制，按消息 min/max 判定数据异常）；输出厚度归一化 8U 灰度图（tmin→0、tmax→255，无效格黑，row 0 = y 最小，与 2D 图像坐标系一致，下游可接 2D 全部图像算子）；尺寸/cell/厚度 min/max/有效率并入节点消息"},
//   "method": "Point3DAlg_ThicknessMap",
//   "inputs": [
//     {"name":"顶面点云","type":"cloud"},
//     {"name":"底面点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"cell","label":"栅格边长","type":"number","default":0.1,"min":0.0001,"max":1000000,"description":"栅格边长（与点云坐标同单位，>0；总格数上限 2000 万，超出报错）"}
//   ],
//   "outputs": [
//     {"name":"厚度图","type":"image"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]}
// }
// @comui-node-end

/* 厚度图：同一工件上/下表面两点云沿 Z 配对求差（板厚/锡膏厚度测量）。
 * 栅格范围 = 两云有效点 XY 包围盒并集；上云每格取最高 z、下云每格取最低
 * z；同格双有效 → 厚度 = zTop - zBottom（cells）、mask=1；任一缺失 →
 * NaN/0。**负厚度保留不钳制**（数据异常如上下表面重叠时 cells 为负值，
 * 调用方按业务判定）。cell>0；上限同 CloudToHeightMap。
 * 功能：双表面点云沿 Z 配对求差得到厚度图（板厚/锡膏厚度）。边界：只做
 *   "同格顶最高 z − 底最低 z" 的**逐格配对**，不做上下表面配对/配准、不做
 *   z 方向补偿、不做离群剔除；栅格范围 = 两云 XY 包围盒**并集**。
 *
 * 输出总览（容器字段同 §9.13，语义差异在此）：
 *   out->cells  逐格厚度（float，mm）= zTop − zBottom；**负值保留不钳制**
 *               （上下表面重叠/数据异常时出现）；缺失格 = NaN。
 *   out->mask   1 = 该格顶底都有效（厚度可算）/ 0 = 任一缺失。
 *   out->width/height/x0/y0/cell  由两云并集包围盒与 cell 决定；valid=1。
 * 内存所有权：out 为调用方栈上结构体，cells/mask **由本函数 malloc** → 用
 *   Point3DAlg_FreeHeightMap(out) 释放。
 * 失败状态：入口先清零 out（同 CloudToHeightMap）；任何失败保持全零状态。
 *   调用前 out 若已有缓冲须先自行释放。
 * 错误码（本接口口径）：
 *   0 成功；
 *   -1 top/bottom/out 为 NULL、任一云 xyz 为 NULL 或 count<=0；
 *   -2 栅格化失败（无有效点/超上限）；
 *   -3 cell<=0；
 *   -4 内存分配失败；-99 PCL 异常。
 *
 * 调用链示例（完整链路：双云 → 厚度图 → 用（可喂 2D 算子）→ FreeHeightMap）：
 *   Point3DAlg_HeightMap tm = {0};
 *   // cell=0.1：顶面每格取最高 z、底面每格取最低 z，同格双有效 → 厚度 = zTop - zBottom
 *   int r = Point3DAlg_ThicknessMap(&top, &bottom, 0.1, &tm);
 *   // tm.cells 为逐格厚度（负值保留不钳制），tm.mask=1 表示该格有效
 *   Point3DAlg_FreeHeightMap(&tm);
 */
POINT3DALG_EXPORT int Point3DAlg_ThicknessMap(const Point3DAlg_PointCloud* top,
                                              const Point3DAlg_PointCloud* bottom,
                                              double cell, Point3DAlg_HeightMap* out);

/* =====================================================================
 * 9.13a 深度图 → 点云（1.9.0 新增；栅格反投影，不依赖 PCL）
 * ---------------------------------------------------------------------
 * 四个接口，两级用法：
 *   ① 一步到位（推荐，深度图文件 → 点云）：
 *        Point3DAlg_LoadDepthImage     读 16 位 TIFF/PNG（32 位浮点 TIFF 亦支持）
 *        Point3DAlg_DepthImageToCloud  用文件自带标定反投影为点云
 *        Point3DAlg_FreeDepthImage     释放容器
 *   ② 底层（已解码的 float 数组 → 点云）：
 *        Point3DAlg_DepthToCloud       显式给全部换算参数
 *
 * 与 §9.13 的 HeightMapToCloud 分工（勿混用）：
 *   HeightMapToCloud  输入的是**本库自己栅格化出的** HeightMap（正方格 cell +
 *                     x0/y0 + mask 判有效），用于 CloudToHeightMap 的往返闭环；
 *   本接口            输入的是**外部来的深度图**：列/行方向各有独立步距
 *                     （x_step/y_step，可不等距、可为负），无 mask 通道
 *                     （无效点已归一为 NaN，见 LoadDepthImage）。
 * 典型来源：
 *   * LMI Gocator/GoPxL 导出的 16 位有符号 TIFF（`Storage=Int16Raw`，无效 =
 *     -32768，ImageDescription 带 Unit/XResolution_mm/YResolution_mm/
 *     ZResolution_mm/XOffset_mm/YOffset_mm/ZOffset_mm/EqualIntervals 键值，
 *     同时写 GeoTIFF ModelPixelScale/ModelTiepoint）——LoadDepthImage 直接
 *     取标定，DepthImageToCloud 一步出点云；
 *   * SickReader::GetDepth() 的拼接深度图（float mm，0 = 无效）——直接走
 *     DepthToCloud（x_step = 实测 scanStep×mmPulse/相机数、y_step = y_scale、
 *     y_origin = (rows/2)×y_scale、flags 传 0 即 0 判无效）；
 *   * SaveDepth 写出的 16 位 PNG（值域 1..65535 线性映射，0 = 无效）——只有
 *     几何没有标定，LoadDepthImage 返回 has_calib=0，需调用方自己给 z 换算。
 *
 * 换算式（逐有效点）：
 *   X = x_origin + col × x_step
 *   Y = y_origin + row × y_step        （flags & ROW_DESC == 0）
 *   Y = y_origin − row × y_step        （flags & ROW_DESC != 0：图像行向下、Y 向上）
 *   Z = depth × z_scale + z_offset
 * 无效点：depth 为 NaN/Inf → 不输出；flags 未置 KEEP_ZERO 时 depth == 0 亦
 *   视为无效（SICK 口径）。输出点序 = 输入行主序（row 外、col 内），跳过
 *   无效点后连续存放。
 * ===================================================================== */

/* DepthToCloud 的 flags 位（按位或）：
 *   ROW_DESC   = 1：row 递增 → Y 递减（图像坐标系 → 右手系；不置则 Y 递增）
 *   KEEP_ZERO  = 2：depth == 0 视为**合法**深度（默认按无效处理）
 * 其余位保留，置位后返回 -3（避免将来扩位时旧库静默忽略新语义）。 */
#define POINT3DALG_DEPTH_ROW_DESC  1
#define POINT3DALG_DEPTH_KEEP_ZERO 2

/* ---------------- 深度图文件 → 深度容器（1.9.0） ---------------- */

/* 深度图容器。
 * depth：width×height 行主序 float 采样值（调用方用 FreeDepthImage 释放）。
 *   **取原始采样值，不做 z 换算**——换算参数见表后字段，由 DepthToCloud /
 *   DepthImageToCloud 统一施加（避免两处施加导致重复换算）。
 *   **无效点已归一为 NaN**（不保留 -32768/0 等哨兵值），因此本容器的
 *   depth 可直接喂 DepthToCloud（flags 恒需 KEEP_ZERO，见其注释）。
 * x_step / y_step：列/行方向步距（与坐标同单位）。y_step 自带符号——LMI/
 *   GeoTIFF 的 Y 轴向已折算进去（GeoTIFF 走标准 north-up，y_step 为负），
 *   故 DepthImageToCloud 反投影时 flags **不置** ROW_DESC。
 * x_origin / y_origin：col=0 / row=0 处的 X / Y。
 * z_scale / z_offset：采样值 → 坐标 z 的线性换算（z = raw×z_scale + z_offset）。
 * has_calib：0 = 文件不含标定（PNG、无元数据的 TIFF）——上述六个字段全 0，
 *   调用方须自行给 z 换算、并用 y_step 覆盖 0；1 = 标定可用；
 *   2 = 有标定但 Y 方向逐行间距不等（LMI EqualIntervals=False）——
 *   x/z 可用、y 不可用于线性反投影，DepthImageToCloud 返回 -3。
 * src_bits：源采样位深（16 / 32）；src_signed：1 = 有符号（LMI Int16Raw）。
 * valid：1 = 容器有效（depth 已分配）。 */
typedef struct Point3DAlg_DepthImage {
    int      width;
    int      height;
    float*   depth;      /* width*height 行主序原始采样值；无效 = NaN */
    double   x_step;
    double   y_step;
    double   x_origin;
    double   y_origin;
    double   z_scale;
    double   z_offset;
    int      has_calib;  /* 0 无 / 1 有 / 2 有但 Y 非等距 */
    int      src_bits;   /* 16 / 32 */
    int      src_signed; /* 1 = 有符号 16 位 */
    int      valid;      /* 1 = 有效 */
} Point3DAlg_DepthImage;

/* 布局契约：80 B。 */
ALGO_STATIC_ASSERT(sizeof(Point3DAlg_DepthImage) == 80, "Point3DAlg_DepthImage must be 80B");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, width) == 0, "DepthImage.width offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, height) == 4, "DepthImage.height offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, depth) == 8, "DepthImage.depth offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, x_step) == 16, "DepthImage.x_step offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, y_step) == 24, "DepthImage.y_step offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, x_origin) == 32, "DepthImage.x_origin offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, y_origin) == 40, "DepthImage.y_origin offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, z_scale) == 48, "DepthImage.z_scale offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, z_offset) == 56, "DepthImage.z_offset offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, has_calib) == 64, "DepthImage.has_calib offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, src_bits) == 68, "DepthImage.src_bits offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, src_signed) == 72, "DepthImage.src_signed offset");
ALGO_STATIC_ASSERT(offsetof(Point3DAlg_DepthImage, valid) == 76, "DepthImage.valid offset");

/* DepthImage 的 flags 位（LoadDepthImage 参数，按位或）：
 *   NO_ZERO_INVALID = 1：16 位无符号样本的 0 视为**合法**深度（默认按无效）
 *   FFFF_INVALID    = 2：16 位无符号样本的 65535 也视为无效
 * 有符号 16 位（LMI Int16Raw）恒按 -32768 判无效、32 位浮点恒按非有限值
 * 判无效，两者不受上述位影响。其余位保留，置位 → -3。 */
#define POINT3DALG_DEPTHIMG_NO_ZERO_INVALID 1
#define POINT3DALG_DEPTHIMG_FFFF_INVALID    2

/* 读取深度图文件（16 位 TIFF / 16 位 PNG；32 位浮点 TIFF 亦支持）。
 *
 * path：文件路径。**优先按 UTF-8 解释，失败再退回 ANSI(CP_ACP)**——本机
 *   实际数据路径含中文（如 `.../OUT1_16位有符号TIFF_0.005129_...tif`），
 *   且 OpenCV 4.4 的 imread 打不开非 ASCII 路径，本接口因此自行读文件字节
 *   再走 imdecode（LZW/Deflate/Predictor、16S/16U/32F 均由 OpenCV 解）。
 * flags：见 POINT3DALG_DEPTHIMG_*（16 位无符号的无效哨兵选择）。
 *
 * 功能：把 16 位 TIFF/PNG（或 32 位浮点 TIFF）解码为"栅格采样值 + 标定"容器。
 *   边界：
 *   - 只解码与读标定，**不做 z 换算、不反投影**（换算统一在 DepthToCloud /
 *     DepthImageToCloud 施加，避免重复换算）；
 *   - 不做插值/填补/降噪/去畸变——无效点归一为 NaN 占位，不删格；
 *   - 只支持单通道 16/32 位灰度；彩色/8 位/多页 TIFF 走 -2；
 *   - 路径支持中文（自行读字节 + imdecode，不依赖 imread 的 ASCII 限制）。
 *
 * 输出总览（一次调用全部回填；长度 mm，角度无，计数无量纲）：
 *   out->width/height   列数/行数（>=1）。
 *   out->depth          width×height 行主序**原始采样值**（float，库 malloc）：
 *                       16 位为量化值（未乘 z_scale）、32 位浮点为原值；
 *                       **无效点已归一为 NaN**（-32768/0/65535 等哨兵不保留）。
 *   out->x_step/y_step  列/行步距（mm）；y_step 自带符号（GeoTIFF north-up
 *                       为负，LMI ImageDescription 为正），无标定时全 0。
 *   out->x_origin/y_origin  col=0 / row=0 处的 X / Y（mm）；无标定 = 0。
 *   out->z_scale/z_offset   采样值 → z 的线性换算系数（z_scale 无量纲，
 *                       z_offset mm）；无标定 = 0。
 *   out->has_calib      0 = 无标定（六字段全 0，调用方自己给换算）；
 *                       1 = 标定可用（可直接接 DepthImageToCloud）；
 *                       2 = 有标定但 Y 逐行间距不等（x/z 可用，y 不可线性反投影）。
 *   out->src_bits       源位深 16 / 32；out->src_signed 1 = 有符号 16 位
 *                       （LMI Int16Raw）。
 *   out->valid          1 = 容器有效（depth 已分配）。
 *
 * 内存所有权：out 为调用方栈上结构体，但 out->depth **由本函数 malloc**
 *   （float × width×height）——成功（含后续失败）都必须用
 *   Point3DAlg_FreeDepthImage(out) 释放。path 只读。
 *
 * 失败状态（返回码 != 0 时逐输出被置成什么）：
 *   入口统一动作（out 非 NULL 时最先执行）：整个容器清零——width/height=0、
 *     depth=NULL、六个换算字段=0、has_calib=src_bits=src_signed=0、valid=0。
 *   任何失败都保持该全零状态（**不交付半截栅格**）；判成功看返回码 0 或
 *   valid==1。**调用前 out 若已有缓冲须先自行 FreeDepthImage**（清零会丢指针）。
 *   注：**无有效点不算错**——整图全无效时返回 0，depth 全 NaN、valid=1。
 *
 * 标定来源优先级：
 *   1. LMI ImageDescription（`LMI_Gocator_Metadata` 键值行，Unit=mm）——
 *      XResolution_mm/YResolution_mm/ZResolution_mm/XOffset_mm/YOffset_mm/
 *      ZOffset_mm 直接映射 x_step/y_step/x_origin/y_origin/z_scale/z_offset；
 *      EqualIntervals=False → has_calib=2（详见容器注释）。
 *   2. GeoTIFF ModelPixelScaleTag(33550)+ModelTiepointTag(33922)——
 *      x_step=sx、y_step=−sy（**标准 north-up 约定**）、x_origin=tx−sx·ti、
 *      y_origin=ty+sy·tj、z_scale=sz、z_offset=tz−sz·tk。
 *      注意：LMI 同时写 GeoTIFF 与其自有 ImageDescription，而两者 Y 符号
 *      约定相左（LMI 的 YOffset_mm 是 Y 随行号**递增**的起点，GeoTIFF 标准
 *      是递减）——**两者同时存在时以 ImageDescription 为准**（已验证与
 *      LMI 官方换算式一致）。
 *   3. 都没有（PNG / 无元数据 TIFF）：has_calib=0，六个换算字段全 0。
 * Unit 存在但不是 "mm" → 不采信该标定（has_calib=0），避免单位错配。
 *
 * 错误码（点云计算族）：
 *   0 成功；
 *   -1 path/out 为 NULL、path 空串；
 *   -2 文件打不开 / 不是 TIFF/PNG / 解码失败 / 采样位深不支持（非 16/32）/
 *      通道数不是 1；**无有效点不算错**（深度图可能全无效，返回 0 且
 *      depth 全 NaN），只有解码完全失败才 -2；
 *   -3 flags 含保留位、宽或高 <=0、width×height 超上限；
 *   -4 内存分配失败；
 *   -9 无 OpenCV 构建（本接口依赖 OpenCV 解码；DepthToCloud 不受影响）。
 *
 * 调用链示例（完整链路：加载 → 反投影 → 两个 Free）：
 *   Point3DAlg_DepthImage img = {0};
 *   Point3DAlg_PointCloud cloud = {0};
 *   if (Point3DAlg_LoadDepthImage("scan.tif", 0, &img) == 0) {
 *       if (img.has_calib == 1) {
 *           int rc = Point3DAlg_DepthImageToCloud(&img, &cloud);  // mm 点云
 *       }
 *   }
 *   Point3DAlg_FreeCloud(&cloud);
 *   Point3DAlg_FreeDepthImage(&img);
 */
POINT3DALG_EXPORT int Point3DAlg_LoadDepthImage(const char* path, int flags,
                                                Point3DAlg_DepthImage* out);

/* 释放 Point3DAlg_DepthImage（NULL 安全）：free depth 后全部清零。
 * 只用于本库分配的缓冲。
 *
 * 功能：释放 LoadDepthImage 产出的 depth 并复位容器全部字段（可重复调用：
 *   第二次因 depth 已是 NULL 变成空操作）。
 * 输出总览：**无输出端口**（void 返回）——容器本身是入参兼被复位对象。
 * 内存所有权：free 的正是本库 malloc 的 depth；**不要**用它释放调用方自备缓冲。
 * 失败状态：无失败路径（NULL 入参直接返回），故无返回码。
 * 调用链示例（完整链路见 §9.13a LoadDepthImage）：
 *   Point3DAlg_DepthImage img = {0};
 *   Point3DAlg_LoadDepthImage("scan.tif", 0, &img);
 *   // ... 反投影/读标定 ...
 *   Point3DAlg_FreeDepthImage(&img);   // depth 释放，六字段清零
 */
POINT3DALG_EXPORT void Point3DAlg_FreeDepthImage(Point3DAlg_DepthImage* img);

/* 深度容器 → 点云（用容器自带标定，一步出 mm 点云）。
 * img：LoadDepthImage 的输出（只读）。
 *
 * 功能：用容器自带标定把深度图反投影为 mm 点云（一步到位版）。边界：
 *   - 只反投影，**不做无效点修补/去畸变/配准**；不改 img；
 *   - 标定必须齐备（has_calib==1）——无标定（0）或 Y 非等距（2）一律 -3，
 *     **不做零步距猜测**（猜 y_step 会静默产出错误几何）；
 *   - 只出点坐标，无颜色/法线；输出点序 = 行主序跳过无效点。
 * 换算 = 与 DepthToCloud 相同公式，参数直接取 img 的六个标定字段；flags
 * 恒按 KEEP_ZERO（无效点已在加载阶段归一为 NaN，剩下的 0 都是合法深度）。
 *
 * 输出总览：
 *   out->xyz    mm 点坐标（float × 3N，x/y/z 交错）；N 只统计有效格。
 *   out->count  有效点个数 N（>=1；全 NaN → -2，不交付空云）。
 * 内存所有权：out 为调用方栈上结构体，xyz **由本库 malloc** → 用
 *   Point3DAlg_FreeCloud(out) 释放。img 只读（其 depth 仍归 img 所有，
 *   由 FreeDepthImage 释放，与本函数无关）。
 * 失败状态：入口先置 out->xyz = NULL、out->count = 0；任何失败都保持这两个
 *   值（**不交付半截点云**）。
 * 错误码（点云计算族）：
 *   0 成功；
 *   -1 img/out 为 NULL、img->depth 为 NULL、宽高 <=0；
 *   -2 无有效点（全为 NaN）；
 *   -3 img->has_calib 不为 1（0 = 文件无标定，需改用 DepthToCloud 显式给参数；
 *      2 = Y 非等距不支持）；
 *   -4 内存分配失败。
 *
 * 调用链示例（完整链路：加载 → 反投影 → 两个 Free；装载/无标定分支见
 * §9.13a LoadDepthImage 的调用链示例）：
 *   Point3DAlg_DepthImage img = {0};
 *   Point3DAlg_PointCloud cloud = {0};
 *   if (Point3DAlg_LoadDepthImage("scan.tif", 0, &img) == 0 && img.has_calib == 1) {
 *       if (Point3DAlg_DepthImageToCloud(&img, &cloud) == 0) { }   // cloud.count 个 mm 点
 *   }
 *   Point3DAlg_FreeCloud(&cloud);
 *   Point3DAlg_FreeDepthImage(&img);
 */
POINT3DALG_EXPORT int Point3DAlg_DepthImageToCloud(const Point3DAlg_DepthImage* img,
                                                   Point3DAlg_PointCloud* out);

/* 已解码的 float 深度数组 → 点云（底层接口，显式给全部换算参数）。
 *
 * depth：rows×cols 行主序 float 深度（调用方持有，只读）。
 * rows / cols：>0；rows×cols 上限 INT_MAX/3（点数装得进 int，超出 → -3）。
 * x_step / y_step：列/行方向步距（与坐标同单位，非 0 且有限；负值合法 =
 *   坐标轴反向，如扫描方向倒置）。
 * x_origin / y_origin：col=0 / row=0 处的 X / Y（有限）。
 * z_scale / z_offset：深度值 → 坐标 z 的线性换算（z_scale 有限；通常 1.0/0.0）。
 * flags：POINT3DALG_DEPTH_*（ROW_DESC / KEEP_ZERO）。
 *
 * 功能：按显式换算参数把已解码的 float 深度数组反投影为点云（底层通用版）。
 *   边界：
 *   - **纯算术**：不做解码、不读标定、不改 depth、不做插值/修补；参数全由
 *     调用方负责（标定从哪来见 §9.13a 典型来源）；
 *   - 无效判据由 flags 决定：NaN/Inf 恒无效；depth==0 仅在未置 KEEP_ZERO
 *     时无效（SICK 口径）；
 *   - 只出点坐标，无颜色/法线；输出点序 = 行主序跳过无效点。
 *
 * 输出总览：
 *   out->xyz    mm 点坐标（float × 3N，x/y/z 交错）：X = x_origin + col×x_step、
 *               Y 按 ROW_DESC 取 ±row×y_step（见 §9.13a 换算式）、
 *               Z = depth×z_scale + z_offset。
 *   out->count  有效点个数 N（>=1；全无效 → -2）。
 * 内存所有权：out 为调用方栈上结构体，xyz **由本库 malloc** → 用
 *   Point3DAlg_FreeCloud(out) 释放。depth 只读，本函数不接管、不释放。
 * 失败状态：入口先置 out->xyz = NULL、out->count = 0；任何失败都保持这两个
 *   值（**不交付半截点云**）。
 *
 * 错误码（点云计算族）：
 *   0 成功；
 *   -1 depth/out 为 NULL、rows<=0、cols<=0；
 *   -2 无有效点（全部为 0/NaN/Inf）；
 *   -3 rows×cols 超上限、x_step/y_step 为 0 或非有限、x_origin/y_origin/
 *      z_scale/z_offset 非有限、flags 含保留位；
 *   -4 内存分配失败。
 * 本接口为纯算术实现，不依赖 PCL/OpenCV——任何构建配置下都导出。
 * 注：C API only（宿主 ABI v1 的图像通道只有 8 位 BGRA，float 深度经节点
 * 流转会被量化到 0..255，毫米级精度直接丢失；节点化待 ABI v2 的 float/blob
 * 通道，与 HeightMapToCloud 的处境相同）。
 *
 * 调用链示例 A（SICK 拼接深度图，0 = 无效 → ROW_DESC 翻转 Y 轴）：
 *   const float* depth = reader.GetDepth();      // StitchRows×StitchCols，0=无效
 *   Point3DAlg_PointCloud cloud = {0};
 *   int rc = Point3DAlg_DepthToCloud(depth,
 *                                    (int)reader.StitchRows(), (int)reader.StitchCols(),
 *                                    xStep, cfg.y_scale,
 *                                    0.0, 0.5 * (double)reader.StitchRows() * cfg.y_scale,
 *                                    1.0, 0.0,
 *                                    POINT3DALG_DEPTH_ROW_DESC,   // 图像行向下 → Y 向上
 *                                    &cloud);
 *   Point3DAlg_FreeCloud(&cloud);
 *
 * 调用链示例 B（LMI 16 位 TIFF，文件自带 XYZ 分辨率 → 走两步式）：
 *   Point3DAlg_DepthImage img = {0};
 *   Point3DAlg_PointCloud cloud = {0};
 *   if (Point3DAlg_LoadDepthImage("scan.tif", 0, &img) == 0 &&
 *       Point3DAlg_DepthImageToCloud(&img, &cloud) == 0) {
 *       // cloud 为 mm 点云；Y 轴向已由 img.y_step 符号与 y_origin 表达
 *   }
 *   Point3DAlg_FreeCloud(&cloud);
 *   Point3DAlg_FreeDepthImage(&img);
 */
POINT3DALG_EXPORT int Point3DAlg_DepthToCloud(const float* depth, int rows, int cols,
                                              double x_step, double y_step,
                                              double x_origin, double y_origin,
                                              double z_scale, double z_offset,
                                              int flags,
                                              Point3DAlg_PointCloud* out);

#ifdef __cplusplus
}
#endif

#endif /* POINT3DALG_API_H */


// ==========================================================================
// ComUI 节点声明（无独立 C API，由业务层组合实现）
// 以下节点标注从 integration/comui 迁移至此，作为节点声明的唯一事实源。
// ==========================================================================

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.voxel_downsample","name":"体素下采样","group":"3D 点云","category":"处理","description":"点云体素网格下采样：哈希格网取每格质心+颜色均值（SoA 直进直出）。与 FilterCloud(voxel) 语义一致；数值口径：质心差 ≤~1.7e-5（本节点 double 累加 vs PCL float32 累加），非 dyadic leaf 且坐标恰为 leaf 整数倍时格界不同——优先 2 的幂 leaf"},
//   "method": "Point3DAlg_ComuiVoxel",
//   "inputs": [
//     {"name":"输入","type":"cloud"}
//   ],
//   "params": [
//     {"name":"leaf_size","label":"体素边长","type":"number","default":0.01,"min":0.001,"max":1.0,"description":"体素格边长（mm）；每格输出质心+颜色均值，值越大点数越少"}
//   ],
//   "outputs": [
//     {"name":"输出","type":"cloud"}
//   ],
//   "file": "point3d_voxel.node.json",
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h"], "includes": ["src"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.manual_regist","name":"手动配准(ICP)","group":"3D 点云","category":"处理","description":"两片点云按初始变换+选定策略做 ICP 精配准；初始变换可用 Point3DAlg_RegistTool.exe 键盘粗调后导出；变换矩阵并入节点消息输出"},
//   "method": "Point3DAlg_ComuiManualRegist",
//   "inputs": [
//     {"name":"源点云","type":"cloud"},
//     {"name":"目标点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"strategy","label":"配准策略(1~10)","type":"int","default":1,"min":1,"max":10,"description":"配准策略（1~10）：1=ICP点到点 2=ICP点到面 3=广义ICP 4=FPFH+RANSAC粗配准 5=NDT 6=PCA主轴 7=多尺度(金字塔)ICP 8=稳健ICP-Huber核(1.11.0) 9=稳健ICP-Tukey核(1.11.0，重离群) 10=全局特征粗配准(1.12.0，无初值；FPFH+SAC-IA)"},
//     {"name":"init_transform","label":"初始变换(16值逗号分隔)","type":"text","default":"1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1","description":"初始变换 4×4 共 16 值逗号分隔（默认单位阵；建议用 Point3DAlg_RegistTool.exe 键盘粗调后导出的 regist_T_flat.txt 内容）"},
//     {"name":"max_distance","label":"对应点距离(mm,0=自适应)","type":"number","default":0.0,"min":0.0,"description":"ICP 最大对应点距离（mm）"},
//     {"name":"max_iteration","label":"最大迭代","type":"int","default":60,"min":1,"description":"最大迭代次数"}
//   ],
//   "outputs": [
//     {"name":"配准点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_Regist.h", "src/Point3DAlg/tools/Point3DAlg_Regist.cpp", "src/Shapely3DCore/include/Shapely3DCore.h"], "includes": ["src","src/Point3DAlg/tools","src/Shapely3DCore/include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.dome_fit","name":"拱形球顶拟合(bump高度)","group":"3D 点云","category":"测量","description":"拟合基面上拱形球顶 bump 的高度：稳健基面→欧式聚类→球拟合，输出每 bump 一点（z=高度mm），统计并入节点消息"},
//   "method": "Point3DAlg_ComuiDomeFit",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"height_threshold","label":"bump判定高度(mm,相对基面)","type":"number","default":0.02,"min":0.0,"description":"bump 与基面的分离高度阈值（mm）"},
//     {"name":"cluster_tolerance","label":"聚类连通距离(mm)","type":"number","default":0.12,"min":0.001,"max":5.0,"description":"欧式聚类邻域半径（mm）"},
//     {"name":"min_points","label":"每bump最少点数","type":"int","default":8,"min":4,"description":"每簇最少点数（<4 强制 4）"},
//     {"name":"max_fit_rms","label":"球拟合残差上限(mm)","type":"number","default":0.005,"min":0.0,"description":"球面拟合 RMS 上限（超限簇判无效）"}
//   ],
//   "outputs": [
//     {"name":"bump高度点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_DomeFit.h", "src/Point3DAlg/tools/Point3DAlg_DomeFit.cpp", "src/Shapely3DCore/include/Shapely3DCore.h"], "includes": ["src","src/Point3DAlg/tools","src/Shapely3DCore/include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.region_plane","name":"ROI平面量测","group":"3D 点云","category":"测量","description":"XY 矩形区域内稳健拟合平面，量测高度与平面度(PV/σ)；台阶差=两个节点的高度相减；结果并入节点消息"},
//   "method": "Point3DAlg_ComuiRegionPlane",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"x","label":"ROI左上X(mm)","type":"number","default":0.0,"description":"ROI 左上角 X（mm）"},
//     {"name":"y","label":"ROI左上Y(mm)","type":"number","default":0.0,"description":"ROI 左上角 Y（mm）"},
//     {"name":"w","label":"ROI宽W(mm)","type":"number","default":1.0,"min":0.001,"description":"ROI 宽（mm）"},
//     {"name":"h","label":"ROI高H(mm)","type":"number","default":1.0,"min":0.001,"description":"ROI 高（mm）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_RegionPlane.h", "src/Point3DAlg/tools/Point3DAlg_RegionPlane.cpp", "src/Point3DAlg/tools/Point3DAlg_FitUtil.h"], "includes": ["src","src/Point3DAlg/tools"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.cloud_diff","name":"点云高度差对比","group":"3D 点云","category":"测量","description":"基准/被测两片点云 XY 栅格化后逐格求 z 差（中位数），输出差值点云（z=差值，正=被测高）与统计；超差阈值判定 NG 占比；align_search>0 时先做 XY 粗对齐（精度 ≈±cell/2，含 z 常差的对比需台阶/凸台特征形貌）"},
//   "method": "Point3DAlg_ComuiCloudDiff",
//   "inputs": [
//     {"name":"基准点云","type":"cloud"},
//     {"name":"被测点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"cell_size","label":"栅格边长(mm)","type":"number","default":0.1,"min":0.01,"description":"对比格网边长（mm）"},
//     {"name":"min_points","label":"格最少点数","type":"int","default":3,"min":1,"description":"每格最少点数（不足的格不参与对比）"},
//     {"name":"diff_threshold","label":"超差阈值(mm,0=不判)","type":"number","default":0.02,"min":0.0,"description":"高度差判定阈值（mm；z=差值，正=被测高）"},
//     {"name":"align_search","label":"XY粗对齐搜索半径(mm,0=不对齐)","type":"number","default":0.0,"min":0.0,"description":"XY 自动对齐搜索半径（mm；≤0 = 不对齐）"}
//   ],
//   "outputs": [
//     {"name":"差值点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_CloudDiff.h", "src/Point3DAlg/tools/Point3DAlg_CloudDiff.cpp", "src/Point3DAlg/tools/Point3DAlg_FitUtil.h"], "includes": ["src","src/Point3DAlg/tools"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.circle_fit","name":"圆孔位量测","group":"3D 点云","category":"测量","description":"高度切片[z_low,z_high]提取孔壁/圆柱壁点，聚类后逐簇 XY 圆拟合，输出每孔一点（z=半径），孔径/圆心定位"},
//   "method": "Point3DAlg_ComuiCircleFit",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"z_low","label":"切片高度下限(mm)","type":"number","default":0.0,"description":"切片高度带下限（mm；须覆盖孔壁/圆柱壁高度）"},
//     {"name":"z_high","label":"切片高度上限(mm)","type":"number","default":0.1,"description":"切片高度带上限（mm）"},
//     {"name":"cluster_tolerance","label":"聚类连通距离(mm)","type":"number","default":0.2,"min":0.01,"description":"聚类邻域半径（mm）"},
//     {"name":"min_points","label":"每簇最少点数","type":"int","default":20,"min":3,"description":"每簇最少点数（<3 强制 3）"},
//     {"name":"radius_min","label":"半径下限(mm)","type":"number","default":0.05,"min":0.0,"description":"半径过滤下限（mm）"},
//     {"name":"radius_max","label":"半径上限(mm)","type":"number","default":50.0,"description":"半径过滤上限（mm）"}
//   ],
//   "outputs": [
//     {"name":"孔位点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_CircleFit.h", "src/Point3DAlg/tools/Point3DAlg_CircleFit.cpp", "src/Point3DAlg/tools/Point3DAlg_FitUtil.h"], "includes": ["src","src/Point3DAlg/tools"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.profile","name":"轮廓截面量测","group":"3D 点云","category":"测量","description":"沿 XY 线段提取 z 剖面（带内投影+弧长分格中位数），输出剖面点云与台阶落差 max_step，统计并入消息"},
//   "method": "Point3DAlg_ComuiProfile",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"x0","label":"起点X(mm)","type":"number","default":0.0,"description":"截面线段起点 X（mm）"},
//     {"name":"y0","label":"起点Y(mm)","type":"number","default":0.0,"description":"截面线段起点 Y（mm）"},
//     {"name":"x1","label":"终点X(mm)","type":"number","default":1.0,"description":"截面线段终点 X（mm）"},
//     {"name":"y1","label":"终点Y(mm)","type":"number","default":0.0,"description":"截面线段终点 Y（mm）"},
//     {"name":"band","label":"带半宽(mm)","type":"number","default":0.2,"min":0.01,"description":"带半宽（mm；线段两侧投影带宽）"},
//     {"name":"bin_size","label":"弧长分格(mm)","type":"number","default":0.1,"min":0.01,"description":"弧长分格尺寸（mm；每格取带内中位高度）"}
//   ],
//   "outputs": [
//     {"name":"剖面点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_Profile.h", "src/Point3DAlg/tools/Point3DAlg_Profile.cpp", "src/Point3DAlg/tools/Point3DAlg_FitUtil.h"], "includes": ["src","src/Point3DAlg/tools"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.bump_report","name":"bump全参数报表","group":"3D 点云","category":"测量","description":"bump 阵列一次性全参数检测：高度（球顶拟合）+ 截面直径（距顶 0.35 处圆拟合）+ 共面性偏差 + NG 位；可选名义网格位置度（nominal_pitch_*>0 启用，平移-only 不含旋转）；输出每 bump 一点（z=高度）与统计消息"},
//   "method": "Point3DAlg_ComuiBumpReport",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"height_threshold","label":"bump判定高度(mm)","type":"number","default":0.02,"min":0.0,"description":"bump 与基面的分离高度阈值（mm）"},
//     {"name":"cluster_tolerance","label":"聚类连通距离(mm)","type":"number","default":0.25,"min":0.01,"description":"欧式聚类邻域半径（mm）"},
//     {"name":"height_min","label":"高度NG下限(mm,0=不判)","type":"number","default":0.0,"description":"高度 NG 判定下限（mm；>0 才启用高度判定）"},
//     {"name":"height_max","label":"高度NG上限(mm,0=不判)","type":"number","default":0.0,"description":"高度 NG 判定上限（mm）"},
//     {"name":"diameter_min","label":"直径NG下限(mm,0=不判)","type":"number","default":0.0,"description":"直径 NG 判定下限（mm；>0 才启用直径判定）"},
//     {"name":"diameter_max","label":"直径NG上限(mm,0=不判)","type":"number","default":0.0,"description":"直径 NG 判定上限（mm）"},
//     {"name":"nominal_pitch_x","label":"名义网格X间距(mm,0=不判位置度)","type":"number","default":0.0,"min":0.0,"description":"标称间距 X（mm；XY 均 >0 启用位置度判定）"},
//     {"name":"nominal_pitch_y","label":"名义网格Y间距(mm)","type":"number","default":0.0,"min":0.0,"description":"标称间距 Y（mm）"},
//     {"name":"nominal_origin_x","label":"名义网格原点X(mm)","type":"number","default":0.0,"min":0.0,"description":"标称阵列原点 X（mm）"},
//     {"name":"nominal_origin_y","label":"名义网格原点Y(mm)","type":"number","default":0.0,"min":0.0,"description":"标称阵列原点 Y（mm）"},
//     {"name":"pos_threshold","label":"位置度NG阈值(mm)","type":"number","default":0.05,"min":0.0,"description":"位置度 NG 阈值（mm）"}
//   ],
//   "outputs": [
//     {"name":"bump点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_BumpReport.h", "src/Point3DAlg/tools/Point3DAlg_BumpReport.cpp", "src/Point3DAlg/tools/Point3DAlg_DomeFit.h", "src/Point3DAlg/tools/Point3DAlg_DomeFit.cpp", "src/Point3DAlg/tools/Point3DAlg_CircleFit.h", "src/Point3DAlg/tools/Point3DAlg_CircleFit.cpp", "src/Point3DAlg/tools/Point3DAlg_FitUtil.h", "src/Shapely3DCore/include/Shapely3DCore.h"], "includes": ["src","src/Point3DAlg/tools","src/Shapely3DCore/include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.apply_transform","name":"应用已有变换","group":"3D 点云","category":"处理","description":"把现成 4x4 变换套到任意点云（RegistApplyTransform）：优先解析 init_transform 文本（manual_regist 消息 T= 后内容可直接粘贴），否则读 transform_file（RegistTool.exe 导出或 save_transform 节点输出）；不做配准计算，是手动配准链路的下游一步；消息回显 flat 矩阵可粘回参数"},
//   "method": "Point3DAlg_ComuiApplyTransform",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"init_transform","label":"变换矩阵(16值,优先)","type":"text","default":"","description":"4x4 行主序 16 值（逗号/空格分隔，允许直接粘贴 4x4 多行文本或 manual_regist 消息中 T= 后内容）；非空时优先生效"},
//     {"name":"transform_file","label":"变换文件(文本为空时读取)","type":"path","default":"","description":"变换文件路径：RegistTool.exe 导出的 regist_T.txt / regist_T_flat.txt 或 save_transform 节点输出（4x4 多行或单行 16 值均可）；init_transform 为空时读取"}
//   ],
//   "outputs": [
//     {"name":"变换后点云","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_Regist.h", "src/Point3DAlg/tools/Point3DAlg_Regist.cpp", "src/Shapely3DCore/include/Shapely3DCore.h"], "includes": ["src","src/Point3DAlg/tools","src/Shapely3DCore/include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.save_transform","name":"变换保存","group":"3D 点云","category":"输出","description":"把 16 值变换矩阵写入文件（RegistSaveTransform/Flat）：format 0=4x4 多行文本（RegistTool.exe 可直接打开）或 1=单行 16 值逗号分隔（可直接粘回 node.json 参数）；无输入输出端口，确认与 flat 矩阵回显走节点消息；文件→参数方向用 应用已有变换 节点"},
//   "method": "Point3DAlg_ComuiSaveTransform",
//   "inputs": [],
//   "params": [
//     {"name":"init_transform","label":"变换矩阵(16值)","type":"text","default":"1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1","description":"4x4 行主序 16 值（逗号/空格分隔，允许直接粘贴 4x4 多行文本或 manual_regist 消息中 T= 后内容）"},
//     {"name":"format","label":"文件格式(0=4x4,1=单行)","type":"int","default":1,"min":0,"max":1,"description":"0=4x4 多行文本（RegistSaveTransform）；1=单行 16 值逗号分隔（RegistSaveTransformFlat）"},
//     {"name":"path","label":"保存路径","type":"path","default":"","description":"输出文件路径（必填）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_Regist.h", "src/Point3DAlg/tools/Point3DAlg_Regist.cpp", "src/Shapely3DCore/include/Shapely3DCore.h"], "includes": ["src","src/Point3DAlg/tools","src/Shapely3DCore/include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.dome_fit_base","name":"稳健基面拟合","group":"3D 点云","category":"测量","description":"全点云迭代修剪最小二乘平面（剔除上方出点，拱形 bump/凸台不干扰，DomeFitBase）：法向/平面方程/σ/内点数并入节点消息；与 拱形球顶拟合 的分工是不需要检出 bump、纯平面云同样可用；与 ROI平面量测 的分工是全云自动去凸点而非矩形 ROI 内普通最小二乘"},
//   "method": "Point3DAlg_ComuiDomeFitBase",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"base_mad_factor","label":"修剪因子","type":"number","default":3.0,"min":0.0,"description":"每轮剔除高度 > 中位数 + factor·MAD 的上方出点"},
//     {"name":"base_iterations","label":"修剪迭代次数","type":"int","default":5,"min":1,"max":100,"description":"基面修剪迭代轮数（每轮从全点重建内点集）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_DomeFit.h", "src/Point3DAlg/tools/Point3DAlg_DomeFit.cpp", "src/Shapely3DCore/include/Shapely3DCore.h"], "includes": ["src","src/Point3DAlg/tools","src/Shapely3DCore/include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.fit_circle_2d","name":"XY圆拟合(单圆)","group":"3D 点云","category":"测量","description":"对输入点的 XY 投影做单圆拟合（Kåsa 代数解 + MAD 修剪重拟合，FitCircle2D，z 不参与）：输出单点（x=圆心x y=圆心y z=半径），详情并入消息；与 圆孔位量测(circle_fit) 的分工：circle_fit 切高度带+聚类一次检出多孔，本节点假设输入已是同一圆的点（extract_cloud 裁剪后的孔壁/轮廓/边缘点）"},
//   "method": "Point3DAlg_ComuiFitCircle2D",
//   "inputs": [
//     {"name":"点云","type":"cloud"}
//   ],
//   "params": [
//     {"name":"radius_min","label":"半径下限(mm)","type":"number","default":0.05,"min":0.0,"description":"半径合理下限（越界判拟合失败）"},
//     {"name":"radius_max","label":"半径上限(mm)","type":"number","default":50.0,"min":0.01,"description":"半径合理上限（越界判拟合失败）"},
//     {"name":"rms_max","label":"残差上限(mm)","type":"number","default":0.02,"min":0.0,"description":"拟合残差 RMS 上限（超限判非圆/失败）"},
//     {"name":"mad_factor","label":"修剪因子","type":"number","default":3.0,"min":0.0,"description":"残差双侧 MAD 修剪因子（剔除 |dist-R| 离群点后重拟合）"},
//     {"name":"iterations","label":"修剪迭代次数","type":"int","default":3,"min":1,"max":100,"description":"修剪重拟合轮数"}
//   ],
//   "outputs": [
//     {"name":"圆心点","type":"cloud"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/tools/Point3DAlg_CircleFit.h", "src/Point3DAlg/tools/Point3DAlg_CircleFit.cpp", "src/Point3DAlg/tools/Point3DAlg_FitUtil.h"], "includes": ["src","src/Point3DAlg/tools"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.gdt","name":"GD&T 几何公差","group":"3D 点云","category":"处理","description":"GD&T 几何公差度量（method 0~3）：0=圆度（3D 圆拟合后圆周局内点径向残差峰峰值，fit/threshold 口径同通用拟合 circle3D） 1=圆柱度（圆柱局内点到轴距离与半径之差峰峰值，PCL 仅 RANSAC，fit 被忽略） 2=位置度偏差表（理论孔位 vs 实测圆心就近贪心配对，theoretical 逗号分隔 x0,y0,x1,y1,...，消息给 T/配对数/最大偏差汇总） 3=平面有符号残差（plane_params 平面方程 a,b,c,d，消息给 n/min/max/mean 汇总）；结果并入节点消息（逐孔明细/逐点残差需 C 宿主直调 C API 获取）"},
//   "method": "Point3DAlg_ComuiGdt",
//   "inputs": [
//     {"name":"输入","type":"cloud"}
//   ],
//   "params": [
//     {"name":"method","label":"公差项","type":"int","default":0,"min":0,"max":3,"description":"0=圆度 1=圆柱度 2=位置度 3=平面残差"},
//     {"name":"fit","label":"拟合算法(方法0/1)","type":"int","default":0,"min":0,"max":2,"description":"0=RANSAC 1=MSAC 2=LMS；method 1 圆柱度 PCL 仅 RANSAC（被忽略），method 2/3 不使用"},
//     {"name":"distance_threshold","label":"内点阈值(方法0/1)","type":"number","default":0.05,"min":0.0001,"max":1000000,"description":"method 0/1：拟合局内点距离阈值（>0，与坐标同单位）"},
//     {"name":"match_radius","label":"配对半径(方法2)","type":"number","default":1.0,"min":0,"max":1000000,"description":"method 2：理论孔位与实测圆心的配对半径（>=0，0=仅精确重合；与坐标同单位）"},
//     {"name":"theoretical","label":"理论孔位(方法2)","type":"text","default":"","description":"method 2：理论孔位坐标逗号分隔 x0,y0,x1,y1,...（上限 128 孔；实测 = 输入点云逐点 XY）"},
//     {"name":"plane_params","label":"平面方程(方法3)","type":"text","default":"","description":"method 3：平面方程 4 值逗号分隔 a,b,c,d（法向零向量报错；残差 = n·p+d 真实距离口径，非归一法向内部除 |n|）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/Point3DAlg_CloudOps.cpp", "src/Shapely3DCore/include/CloudProcessor.h", "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp"], "includes": ["src","src/Shapely3DCore/include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.sick_quality","name":"SICK 拼接质量自检","group":"IO","category":"源","description":"SICK 多相机拼接质量自检（产线每日标定漂移/丢帧诊断）：读扫描数据后统计相邻相机衔接带物理同位置格的 z 差（配对格数/差值均值/σ/最大|差|/超差数与占比），并带出设备数、原始宽×行、拼接行×列、有无强度；无输入无输出端口，结果并入节点消息；diff_threshold 为超差判定阈值(mm)；自检需 >=2 台相机（folder 用 ; 分隔多路径）"},
//   "method": "Point3DAlg_ComuiSickQuality",
//   "inputs": [],
//   "params": [
//     {"name":"folder","label":"扫描数据文件夹","type":"path","default":"","description":"扫描数据文件夹；多相机用 ';' 分隔（如 Z:/ScanImage/3D;Z:/ScanImage/3D-2，顺序=相机序）"},
//     {"name":"frame","label":"指定帧(-1=全部)","type":"int","default":-1,"min":-1,"description":"指定帧号（>=0 只读每个相机第 frame 帧，按文件名顺序从 0 计；<0 = 全部帧）"},
//     {"name":"diff_threshold","label":"超差阈值(mm)","type":"number","default":0.02,"min":0.0001,"max":1000000,"description":"衔接带格级 z 差的超差判定阈值（mm，>0；|差|>阈值计超差格）"},
//     {"name":"recipe_path","label":"配方json(可空)","type":"path","default":"","description":"用户配方 json 路径（空 = 默认 Z:\\Calibrate\\3D\\MtxJuxin60003D.dll.user.json）"},
//     {"name":"common_path","label":"通用参数json(可空)","type":"path","default":"","description":"通用参数 json 路径（空 = 默认 Z:\\Juxin60003D_CommonParams.json）"}
//   ],
//   "outputs": [],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/include/Point3DAlg_SickApi.h", "src/Point3DAlg/include/Point3DAlg_SickReader.h", "src/Point3DAlg/facade/Point3DAlg_SickIO.cpp", "src/Point3DAlg/sick/Point3DAlg_SickReader.cpp", "src/CommonAlg/include/CommonAlg_Json.h", "third/nlohmann_json/single_include/nlohmann/json.hpp"], "includes": ["src","src/Point3DAlg/include","src/CommonAlg/include","third/nlohmann_json/single_include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.sick_intensity","name":"SICK 强度图","group":"IO","category":"源","description":"读取 SICK 强度图（仅新格式 .dat 有强度通道）：强度 uint8 直转 8U 灰度 BGRA 输出（与拼接深度图同几何，0=无效黑格），图尺寸与逐点强度点数并入节点消息；无强度通道明确报 rc=4；触发拼接深度图生成"},
//   "method": "Point3DAlg_ComuiSickIntensity",
//   "inputs": [],
//   "params": [
//     {"name":"folder","label":"扫描数据文件夹","type":"path","default":"","description":"扫描数据文件夹；多相机用 ';' 分隔（顺序=相机序）"},
//     {"name":"frame","label":"指定帧(-1=全部)","type":"int","default":-1,"min":-1,"description":"指定帧号（>=0 只读每个相机第 frame 帧，按文件名顺序从 0 计；<0 = 全部帧）"},
//     {"name":"recipe_path","label":"配方json(可空)","type":"path","default":"","description":"用户配方 json 路径（空 = 默认 Z:\\Calibrate\\3D\\MtxJuxin60003D.dll.user.json）"},
//     {"name":"common_path","label":"通用参数json(可空)","type":"path","default":"","description":"通用参数 json 路径（空 = 默认 Z:\\Juxin60003D_CommonParams.json）"}
//   ],
//   "outputs": [
//     {"name":"强度图","type":"image"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/include/Point3DAlg_SickApi.h", "src/Point3DAlg/include/Point3DAlg_SickReader.h", "src/Point3DAlg/facade/Point3DAlg_SickIO.cpp", "src/Point3DAlg/sick/Point3DAlg_SickReader.cpp", "src/CommonAlg/include/CommonAlg_Json.h", "third/nlohmann_json/single_include/nlohmann/json.hpp"], "includes": ["src","src/Point3DAlg/include","src/CommonAlg/include","third/nlohmann_json/single_include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end

// @comui-node-begin
// {
//   "node": {"id":"alg.point3d.sick_raw","name":"SICK 原始高度图","group":"IO","category":"源","description":"读取 SICK 原始高度图（相机 0，uint16 原始高度值）：有效格按 raw 最小/最大归一化为 8U 灰度 BGRA（vmin→0、vmax→255；0=无效格填黑，不参与归一化），原始尺寸 w×h、行数、编码器行数、有效率与 raw 范围并入节点消息"},
//   "method": "Point3DAlg_ComuiSickRaw",
//   "inputs": [],
//   "params": [
//     {"name":"folder","label":"扫描数据文件夹","type":"path","default":"","description":"扫描数据文件夹；多相机用 ';' 分隔（顺序=相机序）"},
//     {"name":"frame","label":"指定帧(-1=全部)","type":"int","default":-1,"min":-1,"description":"指定帧号（>=0 只读每个相机第 frame 帧，按文件名顺序从 0 计；<0 = 全部帧）"},
//     {"name":"recipe_path","label":"配方json(可空)","type":"path","default":"","description":"用户配方 json 路径（空 = 默认 Z:\\Calibrate\\3D\\MtxJuxin60003D.dll.user.json）"},
//     {"name":"common_path","label":"通用参数json(可空)","type":"path","default":"","description":"通用参数 json 路径（空 = 默认 Z:\\Juxin60003D_CommonParams.json）"}
//   ],
//   "outputs": [
//     {"name":"原始高度图","type":"image"}
//   ],
//   "source": {"files": ["src/Point3DAlg/include/Point3DAlg_api.h", "src/AlgExport.h", "src/Point3DAlg/include/Point3DAlg_SickApi.h", "src/Point3DAlg/include/Point3DAlg_SickReader.h", "src/Point3DAlg/facade/Point3DAlg_SickIO.cpp", "src/Point3DAlg/sick/Point3DAlg_SickReader.cpp", "src/CommonAlg/include/CommonAlg_Json.h", "third/nlohmann_json/single_include/nlohmann/json.hpp"], "includes": ["src","src/Point3DAlg/include","src/CommonAlg/include","third/nlohmann_json/single_include"]},
//   "note": "无独立 C API，由业务层组合实现"
// }
// @comui-node-end
