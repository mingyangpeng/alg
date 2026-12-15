# 依赖库版本说明

## 项目概述
本项目导出 C ABI 的共六个动态库（口径对齐 `docs/架构设计.md` §3.2 模块表、§3.6 部署矩阵）：
- **CommonAlg** - 通用基础模块（编码 / 配置 / 文件 / 日志）
- **Shapely2DCore** - 2D 几何与图像原子算子（GEOS + OpenCV 必选，零 PCL）
- **Shapely3DCore** - 3D 点云原子算子与组合（PCL 必选，零 GEOS）
- **Image2DAlg** - 2D 宿主契约、标定、组合流水线、70 节点入口（依赖 Shapely2DCore）
- **Point3DAlg** - 3D 宿主契约、SICK 接入、34 节点入口、tools（依赖 Shapely3DCore）
- **BusinessAlg** - 跨维业务编排、2 节点入口（唯一同时链接两个 Core 的模块）

`MathCore`（header-only）与 `MathOptim`（静态库，无进程级可变状态）为内部实现，不产出 DLL、不导出 C ABI；`src/AlgoTypes.h` 是跨边界类型的唯一权威源。`src/ShapelyAlg/` 是旧聚合库源码目录，保留但不构建，稳定一个发布周期后删除；本文不把它作为当前依赖或部署口径。

## 核心依赖库

### OpenCV
| 项目 | 版本 | 用途 | 目录 |
|------|------|------|------|
| OpenCV | 4.4.0 | 2D 图像处理、特征提取、滤波、边缘检测 | `third/opencv-4.4.0/` |

**模块依赖：**
- core, imgproc, imgcodecs, features2d, highgui

### GEOS
| 项目 | 版本 | 用途 | 目录 |
|------|------|------|------|
| GEOS | 3.15.0 | Shapely2DCore 二维几何运算（布尔运算、面积、求交等） | `third/geos-3.15.0/` |

### PCL (Point Cloud Library)
| 项目 | 版本 | 用途 | 目录 |
|------|------|------|------|
| PCL | 1.15.1 | 3D 点云处理、配准、滤波、特征、分割 | `third/PCL-1.15.1/`（入库） |

**获取方式：** PCL 1.15.1 以解压后的散文件目录 `third/PCL-1.15.1/` 入库。其中
预编译二进制（`.lib/.dll/.exe`）与大体积资产（离线手册 `.chm`、PROJ
数据库 `proj.db`、示例 `.pcd`）走 Git LFS，其余头文件/CMake 配置走普通 git。
新机器 clone 后先执行 `git lfs pull`，再运行 `scripts/setup_pcl115.cmd` 校验
目录完整性即可编译 3D 链。目录缺失时脚本回退到本机安装目录 `D:\PCL-1.15.1`
（用官方 `PCL-1.15.1-AllInOne-msvc2022-win64.exe` 静默安装，NSIS
`/S /D=D:\PCL-1.15.1`，短路径绕开 Windows 260 字符限制）。

**模块依赖：**
- 生产 DLL 实际导入的 12 个：common, io, filters, features, kdtree, octree, recognition,
  registration, sample_consensus, search, segmentation, surface（`dumpbin /dependents` 实测）
- keypoints 仅头文件模板经 search 使用（不产生 DLL 依赖）；visualization 仅
  `Point3DAlg_RegistTool.exe` 使用，生产 DLL 不依赖它

**传递依赖（随 AllInOne 包）：**
- Boost 1.87（system, filesystem, thread, date_time, iostreams, serialization）
- Eigen 3.4（目录名 `3rdParty/Eigen3`，CMake 路径为 `3rdParty/Eigen3/include`）
- FLANN 1.9+
- VTK 9.4（动态 DLL，CMake 部署规则从 `3rdParty/VTK/bin` 拷贝 Release 版；PCL 1.9.1 时代的 VTK 8.1 为静态链接）
- Qhull 2015.2+

**Boost 兼容性说明：** Shapely3DCore 通过 `src/Shapely3DCore/BoostCompat.h` 垫片支持
Boost 1.87 + 新版 MSVC STL（iostreams `fpos::seekpos` 兼容），版本以该头文件注释为准。
Boost 1.87 的 `detail/config/fpos.hpp` 在 `_MSVC_STL_VERSION >= 141` 时已不定义
`BOOST_IOSTREAMS_HAS_DINKUMWARE_FPOS`，理论上不再走 `seekpos()` 分支；垫片保留为
对旧工具集/旧 Boost 的兜底，无副作用（预置的两个守卫宏只跳过 Boost 自身实现）。

**PCL 依赖归属：** 仅 Shapely3DCore 与其上层 Point3DAlg / BusinessAlg 依赖 PCL；Shapely2DCore 与 Image2DAlg 不含 PCL。GEOS 仅 Shapely2DCore 与其上层 Image2DAlg / BusinessAlg 依赖；Shapely3DCore 不含 GEOS。

## 编译要求

| 项目 | 要求 |
|------|------|
| C++ 标准 | C++17 |
| CMake | 3.16+ |
| 编译器 | MSVC 2019+ / GCC 8+ / Clang 7+ |

## 输出产物

构建后生成（Release 平铺在仓库根 `output/`，Debug 隔离在 `output/Debug/`）：
```
CommonAlg.dll           # 通用基础模块（编码/配置/文件/日志）
Shapely2DCore.dll       # 2D 几何与图像原子算子（GEOS + OpenCV）
Shapely3DCore.dll       # 3D 点云原子算子与组合（PCL）
Image2DAlg.dll          # 2D 宿主契约、标定、组合流水线、70 节点入口
Point3DAlg.dll          # 3D 宿主契约、SICK 接入、34 节点入口、tools
BusinessAlg.dll         # 跨维业务编排、2 节点入口
（node.json 不是本仓库构建产物：节点声明唯一事实源是各 api.h 的 `@comui-node` 标注，全量 106 个：image2d 70 / point3d 34 / business 2，由 ComUI 侧生成器产出）
```
档位组合：2D 档 = CommonAlg + Shapely2DCore + Image2DAlg；3D 档 = CommonAlg + Shapely3DCore + Point3DAlg；全量档 = 两档并集 + BusinessAlg。清单由 `scripts/make_delivery_checklist.py:21-28` 核对，已纳入 `scripts/verify_build_machine/verify.cmd` 自动执行。

## 部署说明 (ComUI 插件格式)

交付目录结构 `comdll/algo/<名称>/`：
```
<名称>/
├── CommonAlg.dll
├── Shapely2DCore.dll
├── Shapely3DCore.dll
├── Image2DAlg.dll
├── Point3DAlg.dll
├── BusinessAlg.dll
├── geos.dll / geos_c.dll        # GEOS 运行时（Shapely2DCore 依赖，2D 档与全量档携带）
├── opencv_world440.dll          # OpenCV 运行时 (Windows)
├── pcl_*.dll                    # PCL 运行时（Release 20 个，无 _release 后缀；3D 档与全量档携带）
├── OpenNI2.dll                  # pcl_io 硬导入（30 个 oni* 符号），缺失整链加载失败；仓库自带 third/openni2/
├── vcomp140.dll                 # PCL 侧 /openmp 运行时（pcl_*.dll 与业务 DLL 硬导入）
├── libomp140.x86_64.dll         # Shapely3DCore 的 /openmp:llvm 运行时（硬导入）
├── concrt140.dll                # opencv_world440 硬导入（并发运行时）
├── *.node.json                  # 算子声明（全量 106 个；由 ComUI 侧按 api.h 标注生成，非本仓库产物）
└── src/                         # 算子源码随包交付 (ComUI 编译期参考)
```

> Boost 1.87 为静态链接（`.lib`，无运行时 DLL，`dumpbin /dependents` 实测各 pcl DLL 均不依赖 boost DLL）。
> FLANN / Qhull 同样静态链接进 pcl_*.dll（`flann_cpp_s.lib` / `qhullstatic_r.lib`），**不要**额外拷
> `flann*.dll`、`qhull*.dll`——那会引入 ABI 不同的第二份实现。
>
> **三个 OpenMP/并发运行时都是硬导入，必须随包**（无 delay-load 兜底）：
> - `vcomp140.dll`：PCL 的 `/openmp` 产物，`pcl_common/features/filters/io/kdtree/recognition/
>   registration/sample_consensus/segmentation/surface` 11 个 DLL 及 Point3DAlg 直接导入；
> - `libomp140.x86_64.dll`：仅 `CloudProcessorMesh.cpp` 的 `/openmp:llvm` 产生，被 Shapely3DCore 导入；
>   注意 VS 只把它放在 `VC/Redist/MSVC/<ver>/debug_nonredist/.../OpenMP.LLVM/`（不属于常规可再分发 Redist），
>   目标机不会自带，必须随包；
> - `concrt140.dll`：`opencv_world440.dll` 硬导入。
>
> `src/CMakeLists.txt` 的 `collect_third_party_runtime_dlls` 已按配置自动拷贝上述全部运行时
> （Release → `output/`，Debug → `output/Debug/`，Debug 版为 `vcomp140d.dll` /
> `libomp140d.x86_64.dll` / `concrt140d.dll`），并从 VS 安装目录按工具集版本号取最新一份。

## PCL 1.15.1 升级后的已知行为差异（静态头文件比对结论，未做数值回归）

以下不影响编译与现有用例，但调用方若对数值/顺序敏感需自行验证：

- **圆锥精化换了算法**：1.9.1 的 `SampleConsensusModelCone::optimizeModelCoefficients`
  走 `NumericalDiff` + LM，残差含 `normal_distance_weight_` 的角度项；1.15.1 改为
  `internal::optimizeModelCoefficientsCone`，只用点坐标、不用法线。法线质量差时
  1.15 的结果可能更稳，但同一点云的顶点/开角数值会与旧版不同。
- **球模型内点判定实现变了**：1.15.1 的 `countWithinDistance` 走 SSE/AVX 平方半径
  比较，1.9.1 是标量 `fabs(sqrt(d)-r) < threshold`；边界点（±1 ULP）可能被分到另一侧。
- **GICP 默认多线程**：1.15.1 的 GICP 构造函数调用 `setNumberOfThreads(0)`，内部取
  `omp_get_num_procs()`；本工程 3D 档构建带 OpenMP（vcxproj `OpenMPSupport=true`），
  故 GICP 迭代归约顺序与 1.9.1 单线程不同，最终变换可能有末位差。
- **NDT 内部实现重构**：本库只设 `setResolution`，其余走默认；收敛迭代数与 fitness
  可能与 1.9.1 不同。
- **滤波类输出点序**：`VoxelGrid` / `ApproximateVoxelGrid` / `StatisticalOutlierRemoval` /
  `RadiusOutlierRemoval` 在 1.15 内部改用 `Indices` 容器与并行，输出点序不保证与输入
  同序；依赖"按输入序保留"的下游需实测。
- **Eigen 版本**：实际生效的是 PCL 1.15.1 自带的 Eigen 3.4.0（`3rdParty/Eigen3`）。
  `third/Eigen3/` 是未被任何 CMakeLists 引用的冗余副本，入库仅为历史完整，勿误用。
- **GridProjection 对象不可复用**：1.15.1 的 `reconstructPolygons` 不重置
  `cloud_scale_factor_`，同一对象先处理大云再处理小云会沿用旧缩放因子；本库每次
  调用都新建对象，已规避。

## 版本兼容性

| 组件 | 最低版本 | 推荐版本 | 当前使用 |
|------|----------|----------|----------|
| OpenCV | 4.0.0 | 4.4.0 | 4.4.0 |
| GEOS | 3.9 | 3.15.0 | 3.15.0 |
| PCL | 1.8.0 | 1.15.1 | 1.15.1 |
| Boost | 1.65 | 1.87 | 1.87 |
| Eigen | 3.3 | 3.4 | 3.4.0 |

## 许可证

- OpenCV: BSD 3-Clause
- PCL: BSD 3-Clause
- Boost: BSL-1.0
- Eigen: MPL2

本项目代码遵循相同许可证或项目指定许可证。