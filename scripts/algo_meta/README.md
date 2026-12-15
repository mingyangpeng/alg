# AlgoMeta 构建期校验器（G6 一期）

一期只做校验器，不做生成器。入口：

```bat
python -I scripts/algo_meta/check.py
python -I scripts/algo_meta/check.py --list
python -I scripts/algo_meta/check.py --only M1,M2
python -I scripts/algo_meta/check.py --warn-only
```

退出码：`0` 无 FAIL；`1` 存在 FAIL；`2` 用法错误。CI 使用不带 `--warn-only` 的命令，非零即失败。

Python 3.11+ 的 `-I` 隐含 `-P`，入口脚本显式把自身目录加入 `sys.path`。无需第三方包。

## 文件清单

| 文件 | 职责 |
|---|---|
| `check.py` | CLI 入口、结果汇总、退出码 |
| `config.py` | 路径、模块清单、§3.5 例外表、R4 矩阵、白名单与降级口径 |
| `utils.py` | 结果对象、文本/行号、dumpbin 探测、CMake 与 git 辅助 |
| `checks.py` | M1–M10 十条独立校验函数 |
| `README.md` | 本文 |

## 各项数据源与判定

| 项 | 数据源 | 判定 |
|---|---|---|
| M1 | `dumpbin /exports <assembly>` + node.json（已删除） | node.json 删除后恒 SKIP；节点声明以 api.h 的 `@comui-node` 标注为准（N1） |
| M2 | 三个宿主边界 DLL 的导出表 + 内置例外表 | C++ 修饰符号（`?` / `_Z`）必须被 E1/E2/E3 之一覆盖 |
| M3 | `src/**/CMakeLists.txt`、`CMakeLists.txt` | DLL 间链接为 `PRIVATE`；第三方库无 `PUBLIC` 传递；R4 链接矩阵成立 |
| M4 | `dumpbin /dependents <Core DLL>` | `Shapely2DCore.dll` 无 `pcl_*.dll`；`Shapely3DCore.dll` 无 `geos*.dll` |
| M5 | node.json（已删除）+ `docs/接口文档.md` §9.2–§9.4 | node.json 删除后恒 SKIP；标注数量与前缀由 N1 核对 |
| M6 | `scripts/check_version_sync.py`（只读调用）+ G4 后模块目录 | 现有 Image2DAlg/Point3DAlg 各 5 源一致；Shapely2DCore/Shapely3DCore 按落地情况检查 |
| M7 | `src/**` 的 C/C++ 源码（ComUI 适配层已随 `integration/` 删除） | `return -N`、`rc = -N`、`rc == -N` 等错误码字面量只允许白名单文件 |
| M8 | `scripts/make_delivery_checklist.py` 的 `ALG_DLLS` + §3.6 部署矩阵 | DLL 集合一致；交付目录存在时追加实物核对 |
| M9 | `git diff HEAD -- src/AlgoTypes.h` + `git show` | 非注释行变更时 `ALGO_ABI_VERSION` 必须递增 |
| M10 | P3 源文件（`facade/`、`*_api.cpp`） | `pcl::`/`cv::`/`GEOS` 算法对象实例化；类型转换与 `CloudAdapter` 调用在白名单内 |

`check_version_sync.py` 与 `make_delivery_checklist.py` 只被调用或解析，本目录不修改它们。

### 两处口径说明

- M2 例外表采用 `config.py` 内置常量，不运行时解析 `docs/架构设计.md` §3.5。依据：该表只能缩短、不得新增；文档删减条目时必须同步删减 `M2_EXCEPTIONS`。例外来源行号固定为 `docs/架构设计.md:175`。
- 接口文档没有名为 `param_count` 的数字字段。M5 用 §9 表格“参数（默认值）”列中逐项列出的参数名推导数量；分组写法 `roi_x/y(0)` 计 2 个。文档写“固定参数集”“按 method 分支组装”“见注”时不做数量判定，以“注”输出而不是误报 FAIL。

## 一期降级策略（风险 K7）

- dumpbin 不可用：M1/M2/M4 输出 SKIP，并说明需在构建机 VS Developer Prompt 下运行。探测顺序为 `PATH`、`vswhere`、VS 安装目录下的 `dumpbin.exe`。
- DLL 未构建：M1/M2/M4 输出 SKIP。DLL 查找目录依次为环境变量 `ALGO_META_DLL_DIR`、仓库根 `output/`、`output/Debug`、`build/output`、`bin`（CMake 的 `ALG_OUTPUT_DIR = ${ALG_REPO_ROOT}/output`）。
- `Shapely2DCore` / `Shapely3DCore` 模块目录或其版本源缺失：M6 输出 SKIP。两模块现已落地（`src/CMakeLists.txt:248-249`），该分支仅作防御。
- `src/AlgoTypes.h` 未纳入 HEAD：M9 输出 SKIP，把当前文件视为基线。文件被跟踪后按 `git diff HEAD` 判定。
- M10 一期为 WARN，不阻塞 CI；G5 完成后 `config.M10_SEVERITY` 已设为 `error`（见 `config.py:98`），当前即阻塞 CI。
- M7 在 G1 迁移完成前会检出大量错误码字面量，输出 FAIL 并列出前 50 条（含文件与行号）。迁移观察期可用 `--warn-only` 全局降级，该开关把全部 FAIL 转为 WARN，退出码为 0。
- 迁移期兼容常量 `LEGACY_SHAPELY_ALIAS`（`config.py:35`）仍把 `ShapelyAlg` 视为 2D/3D 合体别名，R4 跨维判定不作用于该别名；`src/ShapelyAlg/` 源码保留但不构建，待后续统一清理该常量。`PUBLIC` 链接与第三方库 `PUBLIC` 传递照常报 FAIL。
- 所有 SKIP 都带原因，不把工具缺失计为失败；所有 FAIL/WARN 都带仓库相对路径与行号。

## 构建机启用清单

需要 dumpbin 才能验证的项目：M1、M2、M4。准备方式：

1. 用 VS Developer Prompt 启动终端，使 `dumpbin.exe` 进入 `PATH`；或安装 VS 的 VC 工具组件以便 `vswhere` 定位。
2. 用同一 CMake 配置产出 DLL（产物自动落在仓库根 `output/`）；若产物在其他目录，设置 `ALGO_META_DLL_DIR` 指向该目录。
3. G4 完成后目录内需包含 `Shapely2DCore.dll` 与 `Shapely3DCore.dll`，否则 M4 仍为 SKIP。

`make_delivery_checklist.py` 的 `ALG_DLLS`（`scripts/make_delivery_checklist.py:21-28`）现已列出 6 个 DLL：`CommonAlg.dll` / `Shapely2DCore.dll` / `Shapely3DCore.dll` / `Image2DAlg.dll` / `Point3DAlg.dll` / `BusinessAlg.dll`，与 §3.6 部署矩阵一致，M8 不再因 DLL 集合不一致报 FAIL。本校验器只做报告，不修改该文件；M8 的实物核对已纳入 `verify.cmd` 自动执行。
