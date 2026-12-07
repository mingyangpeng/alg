# alg 算法库

面向 ComUI 宿主的 C++ 算法库集合：几何/图像/点云原子算子 + 通用模块 + 业务层，通过统一 C ABI 对外提供接口；对外接口算子以 `@comui-node` 注释声明节点（约 105 个），供宿主侧据此生成节点描述（dotnet 反射或 native C++ DLL）。项目**不含 ComUI 集成层运行时代码**。

## 分层架构

共五层，依赖方向**单向向下**（业务 → 能力 → Core → 通用/数据 → AlgoTypes，禁止反向）：

| 层 | 模块 | 职责 | 依赖 |
|----|------|------|------|
| 业务层 | `src/BusinessAlg` | 跨维业务编排、2 节点入口（如区域占比） | Image2DAlg / Point3DAlg / 两个 Core / CommonAlg / AlgoTypes |
| 能力层 | `src/Point3DAlg`、`src/Image2DAlg` | 3D 宿主契约、SICK Ranger3 接入、tools；2D 宿主契约、标定、组合流水线。对外接口算子带 `@comui-node` 注释 | 各自的 Core / CommonAlg / AlgoTypes（PCL / OpenCV） |
| Core 层 | `src/Shapely2DCore`、`src/Shapely3DCore` | 2D 几何与图像原子算子（GEOS + OpenCV 必选，零 PCL）、3D 点云原子算子与组合（PCL 必选，零 GEOS） | MathCore、MathOptim、AlgoTypes |
| 通用层 | `src/CommonAlg` | 编码、配置、文件、日志 | nlohmann_json、AlgoTypes |
| 数据层 | `src/MathCore`、`src/MathOptim`、`src/AlgoTypes.h` | header-only 线代/统计/几何原语 + 静态库稳健优化（LTS/MAD/MM/RANSAC，无进程级可变状态）；跨边界类型唯一权威源（C 兼容 POD / View / 错误码） | AlgoTypes（MathOptim 依赖 MathCore） |

对外导出 C ABI 的 **6 个 DLL** 为 `CommonAlg` / `Shapely2DCore` / `Shapely3DCore` / `Image2DAlg` / `Point3DAlg` / `BusinessAlg`；`MathCore` 与 `MathOptim` 是内部实现，不导出 C ABI。`src/ShapelyAlg/` 为旧聚合库源码目录，保留但不构建，稳定一个发布周期后删除；部署矩阵见 docs/架构设计.md §3.6。

- 算法模块零 UI 痕迹；**没有 ComUI 集成层运行时代码**，ComUI 节点信息仅以 `@comui-node` 注释标注在对外接口算子上（唯一事实源，见 docs/接口文档.md §9），编译产物仍是算法 DLL。
- 算法模块对外统一 C 接口，不抛异常，返回 int 错误码；宿主接入规则见 docs/THIRD_PARTY_OPS.md。

## 快速开始

```bat
:: 1. 配置（Visual Studio 2022 生成器）
cmake -S src -B build -G "Visual Studio 17 2022"   :: source 选 src/（顶层 CMakeLists 在 src/）

:: 2. 构建（Release 全量）
cmake --build build --config Release


:: 4. 产物位置
::    build/output/Release/
```

本机已具备 MSVC 14.44 工具链与 `dumpbin`。最近一次全量验证：6 个 DLL 编译成功、ctest 20/20 PASS、AlgoMeta M1–M10 10/10 PASS（0 SKIP）。验收入口为 `scripts\verify_build_machine\verify.cmd`（需设置 `ALGO_VERIFY_VCVARS64` 指向 `vcvars64.bat`）。

模块级测试 20 项：MathCore_test、MathOptim_test、CommonAlg_test、Shapely2DCore_test、Shapely3DCore_test、Image2DAlg_test、Image2DAlg_CalibTest、Point3DAlg_RegistTest、Point3DAlg_DomeFitTest、Point3DAlg_RegionPlaneTest、Point3DAlg_CloudDiffTest、Point3DAlg_CircleFitTest、Point3DAlg_ProfileTest、Point3DAlg_BumpReportTest、Point3DAlg_SickSynthTest、BusinessAlg_test。
集成回归测试 4 项：abi_contract_test、g5_plane_fit_regression、g5_selfdev_fit_regression、a4_heightmap_guard_test。
（另有 Point3DAlg_RegistTool 配准工具、Shapely3DCore_bench 基准程序与 Point3DAlg_test（依赖 Z: 盘扫描数据，缺数据自动 SKIP）不注册 ctest；旧 `src/ShapelyAlg/` 源码保留但不构建。）

开发环境（VS Code）：.vscode/（launch.json 调试各测试 exe + tasks.json 构建任务）为本地可选配置，已被 .gitignore 忽略不入库；未配置时按上方命令行构建与 ctest 即可。

## 文档索引

| 文档 | 内容 |
|------|------|
| src/DEVELOPMENT_RULES.md | 目录结构、分层规则、编码/命名等开发规范 |
| src/DEPENDENCIES.md | 第三方依赖版本（OpenCV 4.4 / PCL 1.15 / GEOS / Boost 1.87 等） |
| src/Shapely2DCore/README.md | 2D Core 文档（GEOS + OpenCV 原子算子 API 详解） |
| src/Shapely3DCore/README.md | 3D Core 文档（PCL 点云原子算子 API 详解） |
| src/ShapelyAlg/README.md | 旧聚合库历史文档，源码保留但不构建，不作当前接口依据 |
| src/Image2DAlg/README.md | 通用 2D 模块文档（100 个通用算子、通道语义、错误码） |
| src/Point3DAlg/tools/README.md | 点云配准/球顶拟合工具（RegistTest/RegistTool/DomeFit）使用与 26 项 check |
| docs/HOST_VERIFY.md | 宿主真机联调清单（6 节点最小联调步骤、ABI v1 已知限制） |
| docs/THIRD_PARTY_OPS.md | 第三方宿主接入规范（dotnet 反射 / native C ABI） |
| docs/接口文档.md | 全部对外接口的功能/参数/返回/原理/使用；§9 为 `@comui-node` 标注生成的节点清单 |
| docs/架构设计.md | 目标架构唯一设计源（五层架构、依赖规则、部署矩阵） |
| docs/BOARD.md | 开发任务板（历史任务派发与完成记录） |
| docs/PM_LOG.md | 项目管理日志（历史记录） |
| docs/待开发接口.md | 待开发接口清单 |
| docs/SHAPELY_API_STATUS.md | Shapely API 状态记录 |
| docs/SHAPELY_ROADMAP.md | Shapely 路线图 |

## 交付物（build/output/Release/）

- **6 个算法 DLL**：CommonAlg.dll、Shapely2DCore.dll、Shapely3DCore.dll、Image2DAlg.dll、Point3DAlg.dll、BusinessAlg.dll（完整清单见 scripts/make_delivery_checklist.py:21-28；档位组合见 docs/架构设计.md §3.6）
- **对外接口算子上的 `@comui-node` 标注（约 105 个）**（image2d 70 + point3d 34 + business 2，随算子迭代持续增长；节点清单由算子注释生成，见 docs/接口文档.md §9；逐接口功能/参数见 docs/接口文档.md）
- **20 个注册 ctest 的测试/验证 exe**（模块级 16 + 集成回归 4）：MathCore_test、MathOptim_test、CommonAlg_test、Shapely2DCore_test、Shapely3DCore_test、Image2DAlg_test、Image2DAlg_CalibTest、Point3DAlg_RegistTest、Point3DAlg_DomeFitTest、Point3DAlg_RegionPlaneTest、Point3DAlg_CloudDiffTest、Point3DAlg_CircleFitTest、Point3DAlg_ProfileTest、Point3DAlg_BumpReportTest、Point3DAlg_SickSynthTest、BusinessAlg_test、abi_contract_test、g5_plane_fit_regression、g5_selfdev_fit_regression、a4_heightmap_guard_test。另有 Point3DAlg_test（依赖 Z: 扫描数据，不注册 ctest）、Point3DAlg_RegistTool（配准工具）、Shapely3DCore_bench（基准程序）不注册 ctest。
- **第三方运行时**：opencv_world440、OpenNI2、geos、pcl_*.dll（Release 20 个；生产 DLL 实际导入其中 12 个子模块——common/io/filters/features/kdtree/octree/recognition/registration/sample_consensus/search/segmentation/surface，visualization 仅 Point3DAlg_RegistTool 可视化工具用）、vcomp140.dll（PCL 侧 `/openmp`）+ libomp140.x86_64.dll（Shapely3DCore 的 CloudProcessorMesh.cpp 采用 `/openmp:llvm`）+ concrt140.dll（OpenCV 硬导入）等，均由 CMake 按 Release/Debug 分目录自动拷贝

交付前核对：`python -I scripts/make_delivery_checklist.py` 生成 markdown 交付清单并自动核对必备项（6 个算法 DLL / 全量 node.json / pcl 20 个，缺失即告警），退出码 0=齐全 / 1=缺失 / 2=目录不存在。清单核对已纳入 `verify.cmd` 自动执行。
一键只读验证：`scripts\verify_image2d.cmd` 与 `scripts\verify_point3d.cmd`（测试 exe / dumpbin 导出与依赖 / ctest / GetVersion 五源一致性 / 交付清单逐项核对）。scripts/ 下另存临时探针与链路脚本（`_wafer_*.py`、`_analyze_wafer.py`、`_test_comui_*.py` 等，`_` 前缀不入文档索引）。
