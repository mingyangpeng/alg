# 项目开发规则

> 状态声明：本文规定 `src/` 目录的开发规则，不声明实现完成度。本机已安装 MSVC 14.44 与 `dumpbin`，CMake 构建、导出表与依赖表检查、AlgoMeta M1–M10 均已在本机执行并通过（6 个 DLL 编译成功、`output/` 下 9 个回归 exe 821 断言全过、AlgoMeta PASS=8 / SKIP=2 / FAIL=0）。仓库不调用 `enable_testing()`，ctest 注册 0 项。架构 §7.2 基准回填仍为“待回填”。
> 文档权威：架构以 `docs/架构设计.md` v1.2 为唯一设计源；接口级细节以 `docs/接口文档.md` 为准。本文与二者冲突时，以上述两份文档为准并同步修正本文。

## 0. 文件编码规范

仓库所有**自有文件**（`src/`、`example/`、`docs/`、`scripts/` 及仓库根的配置文件）统一为**无 BOM 的 UTF-8**，支持中文注释。`third/` 为第三方库，编码原样保留，不在本规范范围内。

- 禁止 UTF-8 BOM（`EF BB BF`）与 UTF-16 BOM（`FF FE` / `FE FF`）：BOM 会让 MSVC 在 `/utf-8` 下产生 C4819 或连锁语法错误，也会让 Python 脚本首行解析失败。
- 禁止非法 UTF-8 字节序列（中文字符被截断成 `?` 之类）：写含中文的文件时必须以 UTF-8 编码写入，写完用 `bytes.decode('utf-8')` 验证。
- CMake 已全局设置 `/utf-8`，无 BOM 的 UTF-8 源码中文注释可正常编译；Go/Python 工具链同理按 UTF-8 读取。
- **提交前守卫**：运行 `python -I scripts/check_utf8_no_bom.py`，输出 `Summary: 0 BLOCKER` 方可提交。该脚本跳过 `third/` 与 `build*/`、`output/` 等产物目录。

## 1. 目录结构规范

```text
<repo>/
├── src/
│   ├── CMakeLists.txt              # 通用配置：第三方库查找、导出宏、编译选项、部署收集
│   ├── AlgoTypes.h                 # 跨边界类型唯一权威源（C 兼容，全模块 include）
│   ├── AlgExport.h                 # 静态导出宏（各模块 <MODULE>_EXPORT 分支）
│   ├── DEPENDENCIES.md             # 依赖库版本说明
│   ├── DEVELOPMENT_RULES.md        # 本文件
│   ├── MathCore/                   # header-only 数学底座，不产出 DLL
│   │   ├── CMakeLists.txt
│   │   ├── include/MathCore/       # MathCore.h / _Types / _Linear / _Stats / _Geometry / _Numeric / _Fit
│   │   └── tests/MathCore_test.cpp
│   ├── MathOptim/                  # 静态库，稳健优化驱动，无进程级可变状态，不产出 DLL
│   │   ├── CMakeLists.txt
│   │   ├── include/MathOptim/      # MathOptim.h / _Types / _Scale / _Loss / _Random / _Iter
│   │   ├── src/MathOptim_*.cpp
│   │   └── tests/MathOptim_test.cpp
│   ├── CommonAlg/                  # DLL：编码、配置、文件、日志
│   │   ├── CMakeLists.txt
│   │   ├── include/CommonAlg_*.h
│   │   └── CommonAlg_*.cpp
│   ├── Shapely2DCore/              # DLL：2D 几何与图像原子算子（GEOS + OpenCV 必选，零 PCL）
│   │   ├── CMakeLists.txt
│   │   ├── README.md
│   │   ├── include/                # 一门面类一文件；Shapely2DCore.h 为总入口
│   │   ├── src/l1_base/ l2_atom/ l3_compose/ l4_boundary/  # 实现按 L1–L4 分目录
│   │   └── Shapely2DCore_api.cpp
│   ├── Shapely3DCore/              # DLL：3D 点云原子算子与组合（PCL 必选，零 GEOS）
│   │   ├── CMakeLists.txt
│   │   ├── BoostCompat.h           # PCL / Boost iostreams 垫片
│   │   ├── README.md
│   │   ├── include/                # 一门面类一文件；Shapely3DCore.h 为总入口
│   │   ├── src/l1_base/ l2_atom/ l3_compose/ l4_boundary/  # FitUtil.h 属 L2
│   │   └── Shapely3DCore_api.cpp
│   ├── Image2DAlg/                 # DLL：2D 宿主契约、标定、组合流水线、70 节点入口
│   │   ├── CMakeLists.txt
│   │   ├── include/Image2DAlg_api.h / Image2DAlg_Calib.h
│   │   ├── Image2DAlg_api.cpp / Image2DAlg_Ops.cpp / Image2DAlg_Calib.cpp
│   │   ├── Image2DAlg_test.cpp / Image2DAlg_CalibTest.cpp
│   │   └── README.md
│   ├── Point3DAlg/                 # DLL：3D 宿主契约、SICK 接入、34 节点入口、tools
│   │   ├── CMakeLists.txt
│   │   ├── include/                # Point3DAlg_api.h（P1）、Point3DAlg_SickApi.h（P2 对外）
│   │   ├── sick/                   # P2 接入：SICK 读取实现；C++ 类降为内部实现，不导出
│   │   ├── facade/                 # P3 门面与桥接：method 映射、错误码转换、输出封包
│   │   ├── tools/                  # P4：领域业务流程（DomeFit / DomeFitBase / RegionPlaneFit / CircleFit / CloudDiff / Profile / BumpReport / Regist*）
│   │   ├── Point3DAlg_CloudOps.cpp # P3 入口，算法实现下沉 Core
│   │   └── README.md
│   ├── BusinessAlg/                # DLL：跨维业务编排、2 节点入口
│   │   ├── CMakeLists.txt
│   │   ├── include/BusinessAlg_api.h
│   │   └── BusinessAlg_Region.cpp
│   └── ShapelyAlg/                 # 旧聚合库源码目录：不再构建 DLL；G4 通过门槛后删除
├── docs/                           # 文档（架构设计/接口文档/HOST_VERIFY/PLUGIN_DEV/THIRD_PARTY_OPS 等）
└── scripts/
    ├── algo_meta/                  # 构建期校验器 M1–M10，用法见其 README.md
    ├── verify_build_machine/       # 构建机验收入口，用法见其 README.md
    ├── check_version_sync.py       # 版本串多源一致性
    └── make_delivery_checklist.py  # 交付清单（6 DLL 等）
```

项目不含 `integration/` 目录与 ComUI 集成层运行时代码；对外接口算子以 `@comui-node` 注释标注节点（约 106 个）。

### 1.1 模块表（对齐架构 §3.2）

| 模块 | 形态 | 第三方依赖 | 模块依赖 | 职责 | 目录 |
|---|---|---|---|---|---|
| `AlgoTypes.h` | 头文件 | 无 | 无 | 跨边界类型唯一权威源 | `src/AlgoTypes.h` |
| `MathCore` | header-only | 无 | AlgoTypes | 线代、统计、几何原语、数值工具 | `src/MathCore/` |
| `MathOptim` | 静态库 | 无 | MathCore | 稳健估计驱动（LTS / MAD / MM / RANSAC），后端可切换 | `src/MathOptim/` |
| `CommonAlg` | DLL | nlohmann_json（header-only） | AlgoTypes | 编码、配置、文件、日志 | `src/CommonAlg/` |
| `Shapely2DCore` | DLL | GEOS、OpenCV | MathCore、MathOptim、AlgoTypes | 2D 几何与图像原子算子 | `src/Shapely2DCore/` |
| `Shapely3DCore` | DLL | PCL（含 Eigen / FLANN / Boost 静态）、vcomp140 | MathCore、MathOptim、AlgoTypes | 3D 点云原子算子与组合 | `src/Shapely3DCore/` |
| `Image2DAlg` | DLL | OpenCV、Eigen | Shapely2DCore、CommonAlg、AlgoTypes | 2D 宿主契约、标定、组合流水线、70 个 `@comui-node` 标注 | `src/Image2DAlg/` |
| `Point3DAlg` | DLL | PCL、OpenCV（一期保留，决策 12-3）、nlohmann_json | Shapely3DCore、CommonAlg、AlgoTypes | 3D 宿主契约、SICK 接入、34 个 `@comui-node` 标注、tools | `src/Point3DAlg/` |
| `BusinessAlg` | DLL | 无 | Image2DAlg、Point3DAlg、Shapely2DCore、Shapely3DCore、CommonAlg、AlgoTypes | 跨维业务编排、2 个 `@comui-node` 标注 | `src/BusinessAlg/` |
| `AlgoMeta` | 构建期 Python 脚本（非运行时） | Python 标准库 | 无 | 元数据校验（一期）/ 生成（二期） | `scripts/algo_meta/` |

新增通用能力（路径、编码、时间、字符串四类）放入 `CommonAlg`，不在各模块重复实现。YAML 支持为预留状态：在 `third/` 引入 yaml-cpp 后实现，当前不写桩代码。

### 1.2 `src/AlgoTypes.h` 范围（对齐架构 §4.1–§4.2）

文件约束：

- 位置 `src/AlgoTypes.h`，被全部模块 include；C 兼容，可被 C 与 C++ 编译单元包含。
- 只允许 `typedef struct`、`enum`、`#define` / `enum` 常量、`static_assert`。
- 禁止函数实现、`std::string`、`std::vector`、任何 owning 容器、任何第三方头。
- 布局以 x64（MSVC 默认对齐）为基线；文件首部 `static_assert(sizeof(void*) == 8)`；x86 不在支持范围。
- 收录准则只收两类：与现有 C ABI 绑定的类型；一期存在明确跨模块使用方的类型。两类都不满足的类型不进本文件。
- 结构体布局、枚举取值、错误码数值任一变更，`ALGO_ABI_VERSION` 递增；仅注释变更不递增。

一期分区：

| 分区 | 内容 | 收录依据 |
|---|---|---|
| ABI 常量 | `ALGO_ABI_VERSION`（初始 1） | 架构 §3.4 握手 |
| 错误码 | `ALGO_OK=0`、`ALGO_ERR_NULL=-1`、`ALGO_ERR_EMPTY=-2`、`ALGO_ERR_PARAM=-3`、`ALGO_ERR_MEM=-4`、`ALGO_ERR_EXCEPTION=-99` | 架构 N4 |
| 枚举 | `AlgoBackend { ALGO_BACKEND_AUTO=0, CPU=1, CUDA=2 }` | MathOptim 选项跨 Core↔静态库边界 |
| 几何 POD（double） | `AlgoPoint2d`、`AlgoPoint3d`、`AlgoAABB2`、`AlgoAABB3`、`AlgoOBB3` | 两个 Core 的 `Types.h` 薄封装基类 |
| 宿主 ABI 视图 | `AlgoBgraView`、`AlgoBgraOut`、`AlgoCloudView`、`AlgoCloudOut`、`AlgoParam` | 与 `AlgoC*` 绑定 |
| 能力层 ABI | `AlgoImageBuffer` | 与 `Image2DAlg_Image` 绑定 |
| 内部跨度 | `AlgoCloudSpan` | MathOptim 与 Core 非 PCL 算子的统一输入 |
| 布局契约 | 对以上每个结构 `static_assert(sizeof)` 与 `offsetof` | 架构 N3 |

一期无 ABI 绑定、无使用方的 8 个类型（`AlgoPixelFormat`、`AlgoPointLayout`、`AlgoIndexType`、`AlgoMat4`、`AlgoPlane`、`AlgoMeshView`、`AlgoHeightMapView`、`AlgoImageSpan`）已从 `AlgoTypes.h` 删除；`Mat4` / `Plane` 的数学实现归 `MathCore`。二期出现真实使用方时再加回，加回即递增 `ALGO_ABI_VERSION`。

### 1.3 部署矩阵（对齐架构 §3.6）

| 档位 | DLL | 第三方运行时 | 说明 |
|---|---|---|---|
| 2D | `CommonAlg`、`Shapely2DCore`、`Image2DAlg` | GEOS、OpenCV | 不含 PCL |
| 3D | `CommonAlg`、`Shapely3DCore`、`Point3DAlg` | PCL（20 个）、`vcomp140.dll`、OpenCV（一期保留，决策 12-3） | 不含 GEOS |
| 全量 | 以上 + `BusinessAlg` | 以上全部 | 跨维业务必需；2D 档与 3D 档均不含 `BusinessAlg` |

`Shapely2DCore` 与 `Shapely3DCore` 互不依赖；`BusinessAlg` 是唯一同时链接两个 Core 的模块。

### 1.4 算法与 UI 隔离原则

- **算法模块零 UI 痕迹**：`Shapely2DCore` / `Shapely3DCore` / `CommonAlg` / `Image2DAlg` / `Point3DAlg` / `BusinessAlg` 的源码不 include 任何 ComUI 头、不感知宿主协议。
- **没有 ComUI 集成层运行时代码**：项目不含 `integration/` 目录；ComUI 节点信息仅以 `@comui-node` 注释标注在**对外接口算子**上（约 106 个，唯一事实源，清单见 `docs/接口文档.md` §9），供宿主侧生成节点描述。编译产物仍是算法 DLL。
- **完全不需要 ComUI 时**：算法库、测试、demo 照常工作，无需任何适配层开关。

### 1.5 同构建矩阵（架构不变量，对齐架构 §3.4）

6 个 DLL 之间传递 C++ 类（`cv::Mat`、`pcl::PointCloud::Ptr`、`std::vector`、`std::string`、`boost::shared_ptr`），下列维度必须全部一致：

| 维度 | 要求 |
|---|---|
| 编译器 | 同一 MSVC 版本（当前 MSVC 2019+，C++17） |
| 运行时库 | 全部 `/MD`（Release）/ `/MDd`（Debug），禁止混用 |
| `_ITERATOR_DEBUG_LEVEL` | 随运行时库自动一致；禁止手工指定 |
| 第三方库 | OpenCV 4.4.0、PCL 1.15.1、GEOS 3.15.0、Boost 1.87（静态）、Eigen 3.4.0，全部取自 `third/` 同一份 |
| 配置 | Debug 与 Release DLL 不得混装 |

机械检查三道：

1. `ALGO_ABI_VERSION` 常量定义于 `AlgoTypes.h`（初始 1）。每个 DLL 导出 `extern "C" uint32_t <Module>_GetAbiVersion()`，`<Module>` ∈ {CommonAlg, Shapely2DCore, Shapely3DCore, Image2DAlg, Point3DAlg, BusinessAlg}，取值集合大小 == 6。能力层 DLL 在 `Init` 中调用其全部依赖 DLL 的该函数，任一不等即返回 `ALGO_ERR_PARAM` 并写日志（REL4）。`BusinessAlg` 的 `BusinessAlg_Init` 签名为 `int(void)`，宿主未调用时在 `ComputeRegionRatio` 入口以 `std::once_flag` 执行一次握手。
2. 每个 DLL 另导出 `extern "C" const char* <Module>_GetBuildInfo()`，返回静态字符串（编译器版本、运行时库、OpenCV / PCL / GEOS 版本）；ABI 契约测试比对 6 个 DLL 的串逐项一致。
3. 运行时 DLL 依赖闭包由 `collect_third_party_runtime_dlls()` 按目标依赖收集；`make_delivery_checklist.py` 断言 2D 档清单不含 `pcl_*.dll`、3D 档清单不含 `geos*.dll`（M8）。

## 2. 分层与依赖规则

### 2.1 依赖规则 R1–R11（硬约束，对齐架构 §3.3）

| # | 规则 | 检查手段 |
|---|---|---|
| R1 | **宿主边界**（宿主 ↔ Image2DAlg / Point3DAlg / BusinessAlg）：只允许 `extern "C"` 函数 + `AlgoTypes.h` 中的 POD。禁止 C++ 修饰符号导出、禁止异常、禁止 STL / 第三方类型 | `dumpbin /exports` 过滤 `?` 开头符号；架构 §3.5 边界例外表之外必须为零 |
| R2 | **模块间边界**（6 DLL 之间）：DLL 间 `target_link_libraries` 一律 `PRIVATE`；禁止 `PUBLIC` 传递第三方库 | CMake 源码检查（AlgoMeta M3） |
| R3 | `Shapely2DCore` 与 `Shapely3DCore` 互不依赖；`Shapely3DCore` 不得包含 GEOS；`Shapely2DCore` 不得包含 PCL | `dumpbin /dependents` 断言（M4） |
| R4 | `Shapely2DCore` 只被 `Image2DAlg`、`BusinessAlg` 链接；`Shapely3DCore` 只被 `Point3DAlg`、`BusinessAlg` 链接；`Image2DAlg` 不得链接任何 3D 模块，`Point3DAlg` 不得链接任何 2D 模块 | CMake 源码检查（M3） |
| R5 | 跨维组合（点云 → 高度图 → 图像、点云 → 2D 凸包 → 多边形对象）只能出现在 `BusinessAlg` 或能力层的 P3 桥接层，不得进入 Core。Core 内唯一允许的 XY 降维是 `StereoCore::convexHullXY()`：纯数学、只输出点列、不产生 `Geom` 对象 | 代码评审 + include 检查 |
| R6 | `MathCore` / `MathOptim` 不得含任何进程级可变状态（全局、静态可变量、静态缓存）；随机数发生器必须由调用方传入或按调用创建 | 代码评审 + 线程安全测试 |
| R7 | Core DLL 不导出 C++ 异常；Core 公共 C++ 类只允许两种形态：Pimpl RAII 类（`Geom` / `Stereo` / `KdTree3`）或无状态静态门面类（`CloudProcessor`） | 导出表检查 + 代码评审 |
| R8 | 依赖方向单向向下：业务 → 能力 → Core → 数学底座 → AlgoTypes；`CommonAlg` 可被任意层链接 | CMake 依赖图检查（无环） |
| R9 | 算法模块源码不 include 任何 ComUI 头（沿用本文 §1.4） | include 检查 |
| R10 | 所有 DLL 必须由同一次 CMake 配置产出（同构建矩阵，见 §1.5） | Init 握手（§1.5） |
| R11 | 能力层 P3 只做参数校验、视图包装、method 映射、错误码转换、输出封包；直接实例化 PCL / OpenCV / GEOS 算法对象的代码一律下沉 Core | 代码评审 + P3 源码 `pcl::` 实例化扫描（M10） |

**PCL 在 3D 链必选**（架构 G4）：`Shapely3DCore` 与 `Point3DAlg` 必须链接 PCL，不保留 `PCL_FOUND` 降级路径。OpenCV 在 2D 链必选；GEOS 只属于 2D 链。

### 2.2 Core 内部分级 L1–L4（对齐架构 §5.3–§5.4）

| 层 | `Shapely2DCore` 门面 | `Shapely3DCore` 门面 |
|---|---|---|
| L1 基座 | `GeomCVAdapter` | `CloudIndex`、`StereoCore` |
| L2 原子 | `Geom`、`PreparedGeom`、`ImageProcessor`、`ImageFit` | `CloudFilter`、`CloudExtract`、`CloudTransform`、`CloudFeature`、`CloudKeypoint`、`CloudFit`、`CloudSegment`、`CloudMeasure`、`CloudMesh` |
| L3 组合 | `ImageMatch`、`ImagePipeline` | `CloudRegistration`、`CloudSurface`、`CloudBridge` |
| L4 边界 | `ImageAdapter` | `CloudIO` / `MeshIO` / `HeightMapIO`、`CloudAdapter` |

规则：

- 一门面类一公共头，头文件首行注释标注层级；实现按 `src/l1_base/`、`src/l2_atom/`、`src/l3_compose/`、`src/l4_boundary/` 分目录。
- `Shapely2DCore` 总入口 `Shapely2DCore.h`、`Shapely3DCore` 总入口 `Shapely3DCore.h` 只 include 各门面头。
- 依赖只能向下：L3 可调 L2 / L1，L2 可调 L1；禁止 L1 反向调用 L2 / L3 / L4。
- 状态约束：`Shapely2DCore` 的 GEOS 上下文与 `Geom::lastError` 保持 `thread_local`；`MathCore` / `MathOptim` 无状态（R6）。
- `CloudProcessor<PointT>` 为迁移期聚合别名（`using` 声明），标注弃用；G4 完成并稳定一个发布周期后删除。

### 2.3 `Point3DAlg` 分级 P1–P4（对齐架构 §5.6）

| 层 | 目录 | 职责 | 边界规则 |
|---|---|---|---|
| P1 契约 | `include/Point3DAlg_api.h` | `Init/Cleanup/GetVersion/GetAbiVersion/GetBuildInfo`；容器 `PointCloud/Mesh/HeightMap` + 6 个 `Free*`；统一错误码 | 唯一对外稳定面，只接受与返回 POD |
| P2 接入 | `sick/` | `ReadSickCloud/LoadSickConfig/SaveCloud/SaveDepth/SaveDepthView/DrawFovBoxes` 与 C 句柄族 | `SickReader` C++ 类降为内部实现；对外只有 `Point3DAlg_SickApi.h` 的 C 句柄族 |
| P3 门面 | `facade/` | `LoadCloud/SaveCloudEx/FilterCloud/ExtractCloud/TransformCloud/FitModel/SegmentCloud/Knn/Radius/Octree*/MeasureCloud/EstimateNormals/ComputeFeature/DetectKeypoints/ReconstructSurface/MeshOp/CloudToHeightMap/ThicknessMap` | 只做 method 映射、错误码转换、数组封包；算法一行不写（R11） |
| P3 桥接 | `facade/` | `HeightMapAdapter::toImage`、`Point3DAlg_FitCircle2D` 薄封装 | 跨维桥接留能力层；内部不导出 |
| P4 tools | `tools/` | `DomeFit/DomeFitBase/RegionPlaneFit/CircleFit/CloudDiff/Profile/BumpReport/Regist*` | 领域业务流程；输出领域结果结构；稳健统计调 Core，不自写 MAD |

### 2.4 能力层 P3 硬约束

P3 允许执行的操作集合大小 == 5：

1. 参数校验（指针非空、范围与枚举取值合法）。
2. 视图包装（`AlgoImageBuffer` / `AlgoCloudSpan` 两类 POD 视图）。
3. method 映射（`@comui-node` 标注的 `method` 到 Core 门面函数）。
4. 错误码转换（`ALGO_ERR_*` 到 ComUI 返回码，见架构 §4.6）。
5. 输出封包（分配 owning 句柄、填充 POD 输出、设置输出计数）。

P3 禁止事项：不得实例化 `pcl::`、`cv::`、`GEOS` 算法对象；该类代码一律下沉 Core。架构 §6.2 记载 Q15 的 5 个 PCL 算子（`filterConditionalRemoval`、`filterMedianFilter`、`filterGridMinimum`、`segmentGroundPlane`、`segmentMinCut`）已下沉至 `Shapely3DCore`；本节规则的 M10 扫描与回归验证仍待构建机执行。`MeshOp` 的 `ConvexHull` / `ConcaveHull` 列二期下沉项。

## 3. CMake 规则

### 3.1 子项目 CMakeLists.txt 最小模板

```cmake
cmake_minimum_required(VERSION 3.16)
project(YourAlg LANGUAGES CXX)

file(GLOB_RECURSE SOURCES "*.cpp" "*.cc" "*.cxx")
file(GLOB_RECURSE HEADERS "*.h" "*.hpp" "*.hxx")

add_library(${PROJECT_NAME} SHARED ${SOURCES} ${HEADERS})

setup_export_macro(${PROJECT_NAME})          # 生成导出宏定义
setup_shared_library_props(${PROJECT_NAME})  # 符号可见性
target_link_libraries(${PROJECT_NAME} PRIVATE <依赖模块>)       # R2：DLL 间一律 PRIVATE
private_third_party_libs(${PROJECT_NAME} OPENCV)               # 或 PCL / JSON / GEOS
setup_deployment(${PROJECT_NAME})            # 复制 JSON 到 output/
```

### 3.2 可用通用函数（定义在 `src/CMakeLists.txt`）

| 函数 | 参数数量 | 说明 |
|---|---|---|
| `setup_export_macro(target)` | == 1 | 设置 `<MODULE>_BUILD_DLL` 定义，由静态 `src/AlgExport.h` 选择 dllexport / dllimport |
| `setup_shared_library_props(target)` | == 1 | `hidden` 可见性 + `WINDOWS_EXPORT_ALL_SYMBOLS OFF` |
| `private_third_party_libs(target, <选项列表>)` | ∈ [1,5] | 选项 ∈ {OPENCV, PCL, JSON, GEOS}；include 目录与链接库均为 `PRIVATE` |
| `setup_deployment(target)` | == 1 | POST_BUILD 复制 `*.json` 到目标输出目录 |
| `collect_third_party_runtime_dlls()` | == 0 | 收集 OpenCV / PCL / Boost / GEOS 运行时 DLL（仅 MSVC） |

### 3.3 禁止事项

- 禁止手动写 `target_compile_definitions(... <MODULE>_EXPORTS)`：使用 `setup_export_macro`。
- 禁止用 `PUBLIC` / `INTERFACE` 传播导出宏定义或第三方库（R2）。
- 禁止手动 `install()`：本项目仅输出到 `output/`。
- 禁止硬编码第三方库路径：统一使用 `THIRD_PARTY_DIR`。
- 禁止在 3D 链使用 `PCL_FOUND` 条件降级：PCL 必选（G4）。

## 4. C++ 接口规范（ComUI Native Plugin 兼容）

### 4.1 头文件模板

```cpp
// YourAlg_api.h
#pragma once
#include "AlgExport.h"  // 静态统一导出宏（src/AlgExport.h，含各模块分支）

#ifdef __cplusplus
extern "C" {
#endif

YOURALG_EXPORT int YourAlg_Init(void);
YOURALG_EXPORT void YourAlg_Cleanup(void);
// 算法接口签名见 docs/接口文档.md

#ifdef __cplusplus
}
#endif
```

### 4.2 导出宏使用

```cpp
// 正确：每个对外函数加宏
YOURALG_EXPORT int YourAlg_Process(const AlgoImageBuffer* in, AlgoImageBuffer* out);

// 错误：类/结构体不加宏（内部实现不导出）
class InternalImpl { ... };  // 无宏，隐藏符号
```

### 4.3 ComUI 统一 C ABI

接入 ComUI 算子库时实现统一入口：

```cpp
#include "comui_native_abi.h"

IMGIO_API int32_t your_algo_entry(const AlgoCInput* in, AlgoCOutput* out);
IMGIO_API void algo_free(void* p);

// JSON 对应
// "runtime": "native", "assembly": "YourAlg.dll", "method": "your_algo_entry"
```

`AlgoCImage` / `AlgoCImageOut` / `AlgoCCloud` / `AlgoCCloudOut` / `AlgoCParam` 为 `AlgoTypes.h` 中对应 POD 的 typedef，布局零变化。

## 5. 代码风格

| 项目 | 规则 |
|---|---|
| C++ 标准 | C++17 |
| 缩进 | 4 空格，无 Tab |
| 命名 | 函数 / 类：PascalCase；变量：snake_case；宏：UPPER_SNAKE |
| 包含顺序 | 系统头 → 第三方头 → 项目头 |
| 智能指针 | 优先 `unique_ptr` / `shared_ptr`，避免裸 `new/delete` |
| 错误处理 | C 接口返回 `int`（0 == 成功，< 0 == 错误码），不抛异常跨 DLL 边界 |
| 源文件编码 | comui 适配层新文件一律 UTF-8 BOM + `/utf-8`（MSVC 默认执行字符集 GBK 会把中文消息按 GBK 编码进 DLL，违反 ABI 的 UTF-8 契约；模块级加法见各模块 CMakeLists） |

P3 源码中的错误码字面量只允许使用 `ALGO_OK` / `ALGO_ERR_*` 枚举名，不写 `return -3` 这类裸数字（M7）。

## 6. 版本管理

- 版本号在根 `CMakeLists.txt` 设置：`project(AlgProject VERSION x.y.z)`。
- 语义化版本：主版本 . 次版本 . 补丁。
- 破坏性 API 变更 → 主版本 + 1。
- `ALGO_ABI_VERSION` 与项目版本号职责分离：前者只约束结构体布局 / 枚举取值 / 错误码数值，按 §1.2 规则递增。
- 版本串一致性由 `scripts/check_version_sync.py` 检查；`Shapely2DCore` / `Shapely3DCore` 按同样口径登记。

## 7. 构建与部署

### 7.1 日常开发

```bash
cmake -S src -B build                     # source 选 src/（仓库根无 CMakeLists.txt）
cmake --build build --config Release
# 产物在仓库根 output/（ALG_OUTPUT_DIR = ${ALG_REPO_ROOT}/output；Debug 在 output/Debug/）
```

### 7.2 发布部署（含第三方依赖）

```bash
cmake --build build --config Release      # 无 deploy_all 目标
# POST_BUILD 已把第三方运行时（pcl/opencv/geos/OpenNI2 等）自动拷进 output/
# 直接把仓库根 output/ 平铺拷贝到 comdll/algo/<名称>/（按 §1.3 部署矩阵裁剪）
```

按 §1.3 部署矩阵选择 2D / 3D / 全量档；2D 档不含 PCL 运行时，3D 档不含 GEOS 运行时。

### 7.3 单配置生成器（Ninja / Make）

```bash
cmake -G Ninja ..
ninja
ninja deploy_all
```

## 8. `@comui-node` 标注规范

`@comui-node` 标注只是**对外接口算子上的注释**，是节点信息的唯一事实源（约 106 个）。项目不含 ComUI 集成层运行时代码，也没有 `integration/` 目录与 `*.node.json` 文件；节点清单由算子注释生成，见 `docs/接口文档.md` §9。

### 8.1 标注位置

- 位置：直接写在对外接口算子的实现/声明处，用 `// @comui-node-begin` / `// @comui-node-end` 包围。
- 数量：约 106 个，其中 image2d 70、point3d 34、business 2。

### 8.2 必填信息

标注需声明以下信息（对应旧节点清单的字段语义）：

| 项 | 说明 |
|---|---|
| `id` | 全局唯一，带厂商前缀，如 `alg.image2d.gamma` |
| `assembly` | 提供该 C 入口的 DLL |
| `method` | 必须与 C 导出函数名完全一致（M1） |
| `inputs` / `outputs` | 端口类型 `image` / `cloud`，对应 `AlgoCImage` / `AlgoCCloud` |
| `params` | 参数名与类型；数量与 `docs/接口文档.md` §9 对应小节一致（M5）；分组写法 `roi_x/y(0)` 计 2 个 |

`id` 冲突由宿主侧处理；`method` 必须在 `assembly` 的导出表中存在（M1）。

### 8.3 类型映射

| C++ 类型 | 标注 type |
|---|---|
| `double` | `number` |
| `int` / `int32_t` | `int` |
| `bool` | `bool` |
| `const char*` / `std::string` | `text` / `path` |
| 枚举 | `enum`（需 `options`） |

### 8.4 维护方式

| 项 | 说明 |
|---|---|
| 来源 | 开发者在算子源码上维护 `@comui-node` 注释 |
| 节点清单 | 由注释生成，见 `docs/接口文档.md` §9；无需文件复制/部署 |
| 同步责任 | 开发者保持标注与 C++ 接口一致（method 名、参数、类型） |

## 9. 第三方依赖管理

| 库 | 版本 | 位置 | 用途 |
|---|---|---|---|
| OpenCV | 4.4.0 | `third/opencv-4.4.0/` | 2D 图像算子；3D 链一期保留 |
| PCL | 1.15.1 | `third/PCL-1.15.1/`（入库；二进制走 LFS） | 3D 点云算子（必选）； clone 后 `git lfs pull`，再运行 `scripts/setup_pcl115.cmd` 校验完整性 |
| GEOS | 3.15.0 | `third/geos-3.15.0/` | 2D 几何布尔运算 |
| Boost / Eigen / FLANN | Boost 1.87、Eigen 3.4（目录 `Eigen3`） | 随 PCL 1.15.1 的 `3rdParty/` | 数学与 PCL 依赖 |
| nlohmann_json | header-only | `third/nlohmann_json/single_include` | JSON 配置解析 |

新增依赖流程：

1. 放入 `third/<库名>-<版本>/`。
2. 在 `src/CMakeLists.txt` 添加 `find_package()` 或 INTERFACE 目标。
3. 在 `private_third_party_libs()` 添加选项，include 目录与链接库均为 `PRIVATE`。
4. 更新 `collect_third_party_runtime_dlls()` 收集运行时 DLL。
5. 更新 `src/DEPENDENCIES.md` 与本文 §9 表格。

## 10. 调试技巧

### 10.1 检查导出符号

```bash
# Windows
dumpbin /exports Image2DAlg.dll

# Linux
nm -D libImage2DAlg.so | grep IMAGE2DALG
```

### 10.2 运行时依赖检查

```bash
# Windows（需在 PATH 或同目录）
depends.exe Image2DAlg.dll

# Linux
ldd libImage2DAlg.so
```

### 10.3 依赖方向断言

```bash
dumpbin /dependents Shapely2DCore.dll   # 不得出现 pcl_*.dll
dumpbin /dependents Shapely3DCore.dll   # 不得出现 geos*.dll
```

## 11. 常见问题

| 问题 | 解决 |
|---|---|
| 符号未导出 | 检查 `<MODULE>_BUILD_DLL`（`setup_export_macro` 设置）、函数是否加 `<MODULE>_EXPORT` |
| 运行时找不到 DLL | 运行 `deploy_all`，按 §1.3 部署矩阵确保第三方 DLL 在同目录 |
| 标注未生效 | 确认 `@comui-node` 注释包围完整、id 唯一、method 与 C 导出函数一致 |
| Id 冲突不显示 | 改用唯一前缀 `alg.`，重启 ComUI |
| C++ 异常跨 DLL 崩溃 | C 接口不抛异常，内部捕获后转错误码返回 |
| 2D 档加载失败 | 检查是否混入 PCL 运行时（违反 §1.3 部署矩阵与 R3） |
| 3D 档加载失败 | 检查是否混入 GEOS 运行时（违反 §1.3 部署矩阵与 R3） |

## 12. 参考文档

| 文档 | 权威范围 | 用途 |
|---|---|---|
| `docs/架构设计.md`（v1.2） | 目标架构唯一设计源 | 分层图、模块表、R1–R11、边界例外表、同构建矩阵、部署矩阵、`AlgoTypes.h` 范围、L1–L4 分级、门槛与变更记录 |
| `docs/接口文档.md` | 接口级唯一权威 | 函数签名、参数、错误码、`@comui-node` 标注与 method 对应；P3 的参数校验以此为准 |
| `scripts/algo_meta/README.md` | 校验器用法 | M1–M10 判定、降级策略、构建机启用清单 |
| `scripts/verify_build_machine/README.md` | 构建机验收用法 | `verify.cmd` 入口、门槛映射、输出物、G0 基准回填步骤 |

本文不重复接口签名与架构论证；与上述文档冲突时，以上述文档为准并同步修正本文。

## 13. 实现状态标注

- 本文只规定规则；实现完成度以 `scripts/verify_build_machine/` 的最近一次验收报告为准。
- 本机已具备 MSVC 14.44 工具链与 `dumpbin`。最近一次全量验收结果：6 个 DLL 编译成功、`output/` 下 9 个回归 exe 共 821 断言全过、AlgoMeta PASS=8 / SKIP=2 / FAIL=0（M1/M5 因 PCL 相关项未启用而跳过）；`scripts/static_build_audit.py` 可复跑静态编译审计，结论以其输出为准。
- 验收入口为 `scripts/verify_build_machine/verify.cmd`；需要显式指定 `ALGO_VERIFY_VCVARS64` 指向 `vcvars64.bat`（沙箱环境无法调用 `vswhere.exe`）。
- 架构 §7.2 基准回填与 §12【二期】条目不在当前验收范围。
