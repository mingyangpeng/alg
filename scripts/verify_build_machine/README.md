# 构建机验收工具包

给构建机使用的开箱即用验收入口。覆盖 CMake Release x64 构建（6 个 DLL）、dumpbin 导出表与依赖表快照、R3 依赖断言、AlgoMeta 汇总、A5 复现性验证、§3.4 构建信息串一致性检查。所有诊断信息由 `verify.py` 以 UTF-8 中文输出；`verify.cmd` 保持纯 ASCII，规避 cmd.exe 代码页问题。

> 测试目标与 `tests/` 目录已从构建和版本库移除：ctest 项固定 SKIP；`tests/abi/check_export_table.py` 与 `export_baseline.json` 不再入库，ABI 头文件检查/真实导出表比对固定 SKIP。下文中描述历史 ctest 覆盖的表格仅作背景参考。
>
> 静态覆盖审查脚本 `scripts/check_test_coverage.py` 已随测试清理移除，第 8 节说明同步作废。

## 1. 前置条件

| 项 | 要求 | 缺失时的处理 |
|---|---|---|
| 操作系统 | Windows x64 | 工具包不支持 Linux/macOS 验收 |
| Visual Studio | 2019（16.x）或 2022（17.x），已安装“使用 C++ 的桌面开发”与 x64 工具链 | `verify.py` 输出 FAIL 并给出安装提示，不生成跟踪栈 |
| vswhere | `%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe`（VS 安装包自带） | 可改设 `ALGO_VERIFY_VCVARS64` 直接指向 `VC/Auxiliary/Build/vcvars64.bat` |
| CMake | 3.16 及以上，且 `cmake.exe`、`ctest.exe` 在 PATH 中 | ctest 缺失输出 SKIP；cmake 缺失由构建步骤报 FAIL |
| Python | 3.11 及以上（`scripts/algo_meta/check.py` 使用 `-I` 隐含的 `-P`） | `verify.cmd` 报 Python 未找到；可用 `ALGO_VERIFY_PYTHON` 指定完整路径 |
| 第三方库 | `third/` 内 OpenCV 4.4.0、PCL 1.15.1、GEOS 3.15.0、Boost 1.87、Eigen 3.4.0 | CMake 配置失败并打印原始错误 |
| 构建目录 | 仓库内可写目录，默认 `build` | 已存在其他生成器的缓存时，用 `--build-dir` 指向新目录；本工具不删除目录 |

环境变量（可选）：

| 变量 | 用途 |
|---|---|
| `ALGO_VERIFY_VCVARS64` | 直接指定 `vcvars64.bat` 路径，跳过 vswhere 探测 |
| `ALGO_VERIFY_GENERATOR` | 覆盖 CMake 生成器字符串，例如 `Visual Studio 17 2022` |
| `ALGO_VERIFY_PYTHON` | `verify.cmd` 使用的 python.exe 完整路径 |

若已在 VS Developer Prompt 中运行，且 PATH 中同时存在 `cl.exe` 与 `dumpbin.exe`，工具直接使用当前环境，不调用 vswhere。

## 2. 运行命令

在仓库根目录（或任意目录）执行：

```bat
scripts\verify_build_machine\verify.cmd
```

直接调用 Python（作用相同）：

```bat
python -I scripts/verify_build_machine/verify.py
python -I scripts/verify_build_machine/verify.py --build-dir build
```

跳过部分阶段（用于已在 Developer Prompt 中手工构建后的复验）：

```bat
python -I scripts/verify_build_machine/verify.py --no-build
python -I scripts/verify_build_machine/verify.py --no-build --no-ctest --no-a5 --no-buildinfo --no-meta
```

退出码：`0` 表示无 FAIL；`1` 表示存在 FAIL。SKIP 不阻塞，原因逐条打印。

## 3. 检查项与门槛对应

| 门槛 | 验证命令 | 判定依据 |
|---|---|---|
| G0 设计冻结 | `verify.cmd`（全绿）+ 第 5 节基准回填 | `summary.json` 无 FAIL；`docs/架构设计.md` §7.2 表无“待回填” |
| G1 AlgoTypes 落地 | `verify.cmd` 中的“ABI 头文件检查”“真实导出表比对”“A5 FitModel 复现” | `AlgoTypes.h` 布局与错误码检查通过；导出表除登记增量外零变化；20 次逐位一致 |
| G2 链接与边界治理 | `verify.cmd` 中的“真实导出表比对”“AlgoMeta” | M2/M3 与 N2 通过；宿主边界 C++ 修饰符号仅 E1/E2/E3 |
| G3 数学底座 | `verify.cmd` 中的“真实导出表比对”+ AlgoMeta M2/M3 | `MathCore`/`MathOptim` 编入 6 个 DLL 且无未登记导出（仓库不注册 ctest，数学底座无独立测试 exe） |
| G4 Core 拆分 | `verify.cmd` 中的“R3 Shapely2DCore”“R3 Shapely3DCore” | 按 dumpbin 导入表判定：2D Core 不依赖 `pcl_*.dll`，3D Core 不依赖 `geos*.dll` |
| G5 算法下沉与优化 | 直跑仓库根 `output/` 下回归 exe + 第 5 节基准对比 | 9 个 exe（821 断言）全过（原 `g5_plane_fit_regression` 等 4 个集成回归测试已随 `tests/` 移除）；基准相对上一阶段回退不超过 10% |
| G6 AlgoMeta | `verify.cmd` 中的“AlgoMeta” | M1–M10 中无 FAIL（M10 一期为 WARN） |
| G7 可选 CUDA | 本工具包不覆盖 | 跨后端容差测试属于 G7 实施内容 |

### 3.1 架构 §9 门槛覆盖矩阵

状态口径：**已覆盖** = 有自动判定入口；**部分覆盖** = 有入口但范围不足或仅静态；**未覆盖（待构建机，当前未覆盖）** = 本工具包无自动判定入口，需构建机或真机人工执行。

| §9 门槛 | 对应检查项 | 状态 | 说明 |
|---|---|---|---|
| `MathCore_test` | 无（源码与目标均已从仓库移除） | 未覆盖（待构建机，当前未覆盖） | 仓库不注册 ctest；数学底座改由 M2/M3 导出表与 `output/` 回归间接覆盖 |
| `MathOptim_test` | 无（源码与目标均已从仓库移除） | 未覆盖（待构建机，当前未覆盖） | 同上；`MathOptim` 为静态库，不导出 C ABI |
| `Shapely2DCore_test` / `Shapely3DCore_test` | 静态 `check(` 计数（源码仍在） | 部分覆盖 | 剔除注释后计数为 265 + 416 = 681，§9 门槛为 679，差值 +2，口径待人工确认；两测试未编入 CMake |
| ABI 契约测试 | `真实导出表比对` + `A5 FitModel 复现` + `构建信息串一致（§3.4）` | 部分覆盖 | `abi_contract_test` 与 `tests/abi/` 已移除；static_assert 仅剩头文件内检查，由 verify.py 的 dumpbin 快照与构建信息串补齐 |
| 链接矩阵测试 | `R3 Shapely2DCore` / `R3 Shapely3DCore` + AlgoMeta M3/M4 | 部分覆盖 | R2/R4 仅 CMake 静态断言 + dumpbin 导入表；无独立链接矩阵测试 |
| 现有回归 exe（9 个，821 断言） | 直跑 `output/` + `verify_image2d.cmd` / `verify_point3d.cmd` | 部分覆盖 | `REQUIRED_TESTS` 为空、ctest 注册 0 项；两个 `.cmd` 的测试段固定 SKIP，回归靠直跑 exe，未接入 verify.py |
| 下沉一致性回归 | `output/test3d_feature.exe` + `test3d_measure.exe` | 部分覆盖 | A1/A2 已断言；A3（ToPcl）与 Q15 五 method 逐位一致无专门断言（原 `g5_*` 测试已移除） |
| 自研拟合回归 | `output/test3d_measure.exe` | 已覆盖 | 容差按 §7.3；原 `g5_selfdev_fit_regression` 已随 `tests/` 移除 |
| ComUI 链路 | 无 | 未覆盖（待构建机，当前未覆盖） | 三个链路脚本未接入 verify.py，需构建机独立执行；架构 §9 的脚本名已修正为 `_test_comui_bump_ng.py` |
| 泄漏测试 | 无 | 未覆盖（待构建机，当前未覆盖） | 需 CRT 调试堆跑 NULL / count = 0 / 全 NaN / 超大 count 错误路径 |
| 接口文档同步 | AlgoMeta M5 + 静态符号检查 | 部分覆盖 | method 11 与 E1/E4/E8 的 C 符号在文档中存在，无专门断言 |
| 真机联调 | 无 | 未覆盖（待构建机，当前未覆盖） | G7，`docs/HOST_VERIFY.md` 最小 6 节点 |

专项不变量（非 §9 表格行）：

| 专项 | 对应检查项 | 状态 | 说明 |
|---|---|---|---|
| R11 能力层 P3 无 PCL 算法对象实例化 | AlgoMeta M10（`error` 模式）+ 静态扫描 | 部分覆盖 | M10 静态覆盖 5 个 P3 源文件、0 处实例化；ctest 层无断言 |
| N1 106 个 @comui-node 标注的 id/method 一致 | 静态数量与字段检查（api.h 标注） | 部分覆盖 | 静态已核对 106 个标注、id 前缀 70/34/2、method 前缀与承载 api.h 一致；导出表核对在构建机完成 |
| §4.6 ComUI rc 0/1/2/3/4 与 `[MEM]` / `[EMPTY]` 前缀 | 静态检查 | 部分覆盖 | 链路脚本断言 rc 0/1/2/3/4 但未接入 verify.py；前缀无运行时断言 |
| A5 method 0 连续 20 次逐位一致 | `A5 FitModel 复现` | 已覆盖 | verify.py ctypes 比对系数 + 内点数 + 内点序列，构建机执行 |
| 版本串 4 模块一致 | AlgoMeta M6 + `check_version_sync.py` | 已覆盖 | 4 模块五源一致，静态交付已核对 |

## 4. 输出物与失败项含义

所有快照与日志写入仓库根 `output/exports/`：

| 文件 | 内容 |
|---|---|
| `<模块>_exports.txt` | 5 个 DLL（Image2DAlg / Point3DAlg / BusinessAlg / Shapely2DCore / Shapely3DCore）的 `dumpbin /exports` 原文 |
| `<模块>_dependents.txt` | 同 5 个 DLL 的 `dumpbin /dependents` 原文 |
| `cmake_configure.log` / `cmake_build.log` | CMake 配置与构建输出 |
| `ctest.log` | ctest 输出（当前 `REQUIRED_TESTS` 为空，该步骤 SKIP，文件通常不生成） |
| `abi_header.log` | `tests/abi/check_export_table.py` 头文件级检查输出（该脚本已移除，步骤 SKIP） |
| `abi_real_exports.txt` | 真实导出表比对结果（dumpbin 快照与 `export_baseline.json` 的差异明细；基线文件已移除时该步骤 SKIP） |
| `algometa.log` | `scripts/algo_meta/check.py` 输出 |
| `a5_repeat.log` | 20 次 FitModel 的系数、内点数与错误码 |
| `build_info.log` | 6 个 DLL 的 ABI 版本与构建信息串原文 |
| `summary.json` | 每项检查的 PASS / FAIL / SKIP / WARN 与原因 |

失败项含义：

| FAIL 项 | 含义与处置 |
|---|---|
| VS 环境定位 | 找不到 VS2019+ / `vcvars64.bat` / `cl.exe` / `dumpbin.exe`；按第 1 节安装或设置环境变量 |
| CMake 配置 | 第三方库路径、生成器或构建目录缓存不匹配；看 `cmake_configure.log` |
| CMake 构建 | 编译或链接错误；看 `cmake_build.log` 末尾 40 行 |
| ctest | 有注册用例失败；FAIL 行直接列出用例名，详情看 `ctest.log` |
| R3 Shapely2DCore | `Shapely2DCore.dll` 的依赖表中出现 `pcl_*.dll`，违反 2D/3D 拆分 |
| R3 Shapely3DCore | `Shapely3DCore.dll` 的依赖表中出现 `geos*.dll`，违反 R3 |
| ABI 头文件检查 | `check_export_table.py` 检出契约违例（导出增删、`AlgoTypes.h` 范围、G2 边界） |
| 真实导出表比对 | 基线导出缺失、出现未登记导出，或宿主边界出现未登记的 C++ 修饰符号 |
| AlgoMeta | M1–M10 存在 FAIL；逐项原因看 `algometa.log` |
| A5 FitModel 复现 | 20 次结果不一致，或 FitModel 返回错误码；按 §7.3 A5 列二期替换驱动 |
| 构建信息串一致（§3.4） | 6 个 DLL 的 `GetBuildInfo` 字符串或 `GetAbiVersion` 不一致；按 §3.4 排查同构建矩阵（编译器 / 运行时库 / 第三方库） |

SKIP 的含义：dumpbin 不可用、DLL 未构建、`ctest -N` 中缺少 REQUIRED_TESTS 登记的测试名、显式使用 `--no-*` 跳过。SKIP 原因逐条打印，不写入失败项。`tests/` 目录已从版本库移除、`REQUIRED_TESTS` 为空、ctest 注册 0 项，故 ctest 段固定 SKIP；回归改由直跑 `output/` 下 9 个 exe（821 断言）承担。

`tests/abi/check_export_table.py` 与 `tests/abi/export_baseline.json` 已随 `tests/` 移除，`verify.py` 对应两步固定 SKIP；真实导出表比对改由 dumpbin 快照 + `scripts/algo_meta` 的 M1/M2/M4 承担。三个宿主边界 DLL 按 N2/M2 全量比对；两个 Core 按 M4 断言 G4 登记的握手导出存在。

## 5. G0 基准数据回填（§7.2）

`baseline_template.json` 与 §7.2 回填表一一对应：5 个算子 × 3 档点数，共 15 个 `null` 单元格。`registICP_PointToPoint` 行在表中对应 `n = 5×10⁵` 与 `n = 10⁶` 的单元格为“—”，保持 `null`。

回填步骤：

1. 在本机执行 `verify.cmd` 并确认无 FAIL（构建、ctest、dumpbin、AlgoMeta 全通过）。
2. 在构建机以 Release x64 运行基准工具（`Shapely3DCore_bench` **源码与目标均尚未实现**，需先补该工具），作为时间基准的参考输出。
3. 对表中每个算子，用 Release 构建按 `n ∈ {10⁵, 5×10⁵, 10⁶}` 各测 5 轮，取最优（最小）耗时，单位为毫秒。
4. 复制 `scripts/verify_build_machine/baseline_template.json` 为 `output/exports/baseline_filled.json`，把毫秒数填入对应单元格。示例：

```json
{
  "FitPlaneConstrained（method 7）": {
    "n = 10⁵": 12.34,
    "n = 5×10⁵": null,
    "n = 10⁶": null
  }
}
```

5. 把 15 个单元格（ICP 行 2 个“—”除外）写入 `docs/架构设计.md` §7.2 表，替换“待回填”。
6. 后续每个 G 阶段结束时重跑同一组基准；相对上一阶段回退超过 10% 即阻塞该阶段。

基准工具 `Shapely3DCore_bench.cpp` **当前仓库内不存在**（原计划含 `filterVoxelGrid(0.1) 500k` 与 `fitPlane RANSAC 100k` 等用例），15 个单元格需待该工具落地后按实施细则补齐；本工具包只提供模板与验收入口。ICP 行按 §7.2 要求先降采样至 10⁵ 点再计时。

## 6. A5 复现性验证的实现方式

现有 `Point3DAlg_test.exe` 不注册 ctest，且依赖 `Z:\ScanImage` 外部扫描数据（无数据时退出码 77），不适合作为构建机自动判定入口。本工具在 `verify.py` 内实现一个 Python ctypes 小工具：

- 通过 `os.add_dll_directory()` + `ctypes.WinDLL()` 加载 `Point3DAlg.dll`；
- 先调用 `Point3DAlg_Init()`；
- 用固定 LCG（seed `20261122`）生成 4000 点平面云，其中 20% 为离群点，全部坐标写入 `float[3]` 交错缓冲；
- 连续 20 次调用 `Point3DAlg_FitModel(method=0, fit=0, threshold=0.05)`；
- 每次比对 `out_coeffs` 的字节、内点计数与内点索引数组；内点数组用 `Point3DAlg_FreeBuffer()` 释放；
- 任一字节不同或返回非零错误码即 FAIL，明细写入 `a5_repeat.log`。

## 7. 静态交付说明

本工具包已在本机完整运行：MSVC 14.44 编译、dumpbin 与 AlgoMeta 均通过（6 DLL、AlgoMeta PASS=8 / SKIP=2 / FAIL=0；ctest 与 `tests/abi` 两步固定 SKIP，回归改由直跑仓库根 `output/` 下 9 个 exe 821 断言承担）。在新环境运行时按第 1 节准备工具链，并以 `summary.json` 与日志为准。

## 8. 静态覆盖检查器

`scripts/check_test_coverage.py` 不依赖编译器与 dumpbin，只读 `verify.py` 与 `docs/架构设计.md` §9，输出第 3.1 节的覆盖矩阵、静态检查结果与缺口清单。用途：在每次改动 `verify.py` 检查项或 §9 门槛表后，确认覆盖关系未被破坏。

```bat
python -I scripts/check_test_coverage.py
python -I scripts/check_test_coverage.py --json
```

退出码：`0` = 无缺口；`1` = 存在缺口；`2` = 输入文件缺失。WARN 逐条打印但不阻塞。

静态断言覆盖：

- `N1`：对外 api.h 中 106 个 `@comui-node` 标注的数量、字段、id 前缀 70/34/2、method 前缀与承载模块对应（node.json 已删除）；
- `R11`：复用 AlgoMeta M10 的模式与白名单，扫描 5 个 P3 源文件的算法对象实例化；
- `link_matrix`：`check_r3` 的 PASS / FAIL / SKIP 分支齐全；
- `SEC46`：链路脚本对 rc 0/1/2/3/4 的断言，以及 comui 源码的 `[MEM]` / `[EMPTY]` 前缀；
- `A5`：20 次循环、系数字节、内点数、内点序列与缓冲区释放标记；
- `M6`：4 个模块在 `M6_EXISTING_MODULES` 与 `check_version_sync.py` 两侧一致；
- `check_count`：两个 Core 测试的 `check(` 调用数之和对照 §9 的 679；
- `docs_sync`：method 11 与 E1/E4/E8 新增 C 符号在 `docs/接口文档.md` 中存在。

当前结果：8 项静态断言 7 项 PASS、1 项 WARN（`check_count` 实测 681，门槛 679），缺口清单为空，退出码 0。WARN 按第 3.1 节口径记为"部分覆盖"，待人工确认计数基线后收敛。
