# 依赖库版本说明

## 项目概述
本项目导出 C ABI 的共六个动态库（口径对齐 `docs/架构设计.md` §3.2 模块表、§3.6 部署矩阵）：
- **CommonAlg** - 通用基础模块（编码 / 配置 / 文件 / 日志）
- **Shapely2DCore** - 2D 几何与图像原子算子（GEOS + OpenCV 必选，零 PCL）
- **Shapely3DCore** - 3D 点云原子算子与组合（PCL 必选，零 GEOS）
- **Image2DAlg** - 2D 宿主契约、标定、组合流水线、70 节点入口（依赖 Shapely2DCore）
- **Point3DAlg** - 3D 宿主契约、SICK 接入、33 节点入口、tools（依赖 Shapely3DCore）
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
| PCL | 1.15.1 | 3D 点云处理、配准、滤波、特征、分割 | `third/PCL-1.15.1/`（本机生成，不入库） |

**获取方式：** PCL 1.15.1 以单个归档 `third/PCL-1.15.1.tar.gz`（449 MB，Git LFS）
纳入版本库。新机器 clone 后运行 `scripts/setup_pcl115.cmd` 解压到
`third/PCL-1.15.1` 即可编译 3D 链；该散文件目录已被 `.gitignore` 忽略。
归档缺失时脚本回退到本机安装目录 `D:\PCL-1.15.1`（用官方
`PCL-1.15.1-AllInOne-msvc2022-win64.exe` 静默安装，NSIS `/S /D=D:\PCL-1.15.1`，
短路径绕开 Windows 260 字符限制）。

**模块依赖：**
- common, io, filters, features, kdtree, keypoints, octree, registration, sample_consensus, segmentation, surface, visualization（全仓实际 include 的 12 个子模块；search 经 kdtree 传递依赖）

**传递依赖（随 AllInOne 包）：**
- Boost 1.87（system, filesystem, thread, date_time, iostreams, serialization）
- Eigen 3.4（目录名 `3rdParty/Eigen3`，CMake 路径为 `3rdParty/Eigen3/include`）
- FLANN 1.9+
- VTK 9.4（动态 DLL，CMake 部署规则从 `3rdParty/VTK/bin` 拷贝 Release 版；PCL 1.9.1 的 VTK 8.1 为静态链接）
- Qhull 2015.2+

**Boost 兼容性说明：** Shapely3DCore 通过 `src/Shapely3DCore/BoostCompat.h` 垫片支持
Boost 1.68 + 新版 MSVC STL（iostreams `fpos::seekpos` 兼容），版本以该头文件注释为准。

**PCL 依赖归属：** 仅 Shapely3DCore 与其上层 Point3DAlg / BusinessAlg 依赖 PCL；Shapely2DCore 与 Image2DAlg 不含 PCL。GEOS 仅 Shapely2DCore 与其上层 Image2DAlg / BusinessAlg 依赖；Shapely3DCore 不含 GEOS。

## 编译要求

| 项目 | 要求 |
|------|------|
| C++ 标准 | C++17 |
| CMake | 3.16+ |
| 编译器 | MSVC 2019+ / GCC 8+ / Clang 7+ |

## 输出产物

构建后生成 (在 `build/output/<Config>/`)：
```
CommonAlg.dll           # 通用基础模块（编码/配置/文件/日志）
Shapely2DCore.dll       # 2D 几何与图像原子算子（GEOS + OpenCV）
Shapely3DCore.dll       # 3D 点云原子算子与组合（PCL）
Image2DAlg.dll          # 2D 宿主契约、标定、组合流水线、70 节点入口
Point3DAlg.dll          # 3D 宿主契约、SICK 接入、33 节点入口、tools
BusinessAlg.dll         # 跨维业务编排、2 节点入口
*.node.json             # ComUI 节点声明（全量 105 个：image2d 70 / point3d 33 / business 2）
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
├── pcl_*_release.dll            # PCL 运行时（*_release 共 20 个，含依赖闭包 pcl_io_ply；3D 档与全量档携带）
├── OpenNI2.dll (+ OpenNI2.jni.dll)  # pcl_io 传递依赖，缺失整链加载失败
├── vcomp140.dll                 # MSVC OpenMP 运行时（3D 档与全量档携带；来源见下方说明）
├── *.node.json                  # 算子声明（全量 105 个，ComUI 节点注册）
└── src/                         # 算子源码随包交付 (ComUI 编译期参考)
```

> Boost 1.68 为静态链接（`.lib`，无运行时 DLL，`dumpbin /dependents` 实测各 pcl DLL 均不依赖 boost DLL）。
> vcomp140.dll 来自 VC++ Redistributable（目标机装 Redist 即有；缺失时 3D 档的 Shapely3DCore.dll / Point3DAlg.dll 加载失败）。
> 来源 = Shapely3DCore 中 `src/l2_atom/CloudProcessorMesh.cpp` 的 `/openmp:llvm`（纯 POD 数学 TU 热点加速，见 `src/Shapely3DCore/CMakeLists.txt:29,38`）；3D 档与全量档需携带该运行时。本机无编译器，`dumpbin /dependents` 实测在构建机执行，当前状态：**待执行**。

## 版本兼容性

| 组件 | 最低版本 | 推荐版本 | 当前使用 |
|------|----------|----------|----------|
| OpenCV | 4.0.0 | 4.4.0 | 4.4.0 |
| GEOS | 3.9 | 3.15.0 | 3.15.0 |
| PCL | 1.8.0 | 1.9.1 | 1.9.1 |
| Boost | 1.65 | 1.68+ | 1.68 |
| Eigen | 3.3 | 3.3+ | 3.3+ |

## 许可证

- OpenCV: BSD 3-Clause
- PCL: BSD 3-Clause
- Boost: BSL-1.0
- Eigen: MPL2

本项目代码遵循相同许可证或项目指定许可证。