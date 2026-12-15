# -*- coding: utf-8 -*-
"""AlgoMeta 配置常量。

本文件是 scripts/algo_meta/ 内部配置，不修改其他任务线拥有的
scripts/check_version_sync.py 与 scripts/make_delivery_checklist.py。
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
# node.json 已删除；NODE_DIR 仅保留常量兼容旧导入，utils.node_jsons() 恒返回空。
NODE_DIR = ROOT / "integration" / "comui"
SRC_DIR = ROOT / "src"
DOCS_DIR = ROOT / "docs"
ARCH_DOC = DOCS_DIR / "架构设计.md"
API_DOC = DOCS_DIR / "接口文档.md"
VERSION_CHECKER = ROOT / "scripts" / "check_version_sync.py"
DELIVERY_CHECKER = ROOT / "scripts" / "make_delivery_checklist.py"
# src/CMakeLists.txt: ALG_OUTPUT_DIR = ${ALG_REPO_ROOT}/output
#   => Release 平铺在 <仓库>/output，Debug 在 <仓库>/output/Debug。
RELEASE_DIR = ROOT / "output"

# 宿主边界 DLL（R1）：Image2DAlg / Point3DAlg / BusinessAlg。
HOST_BOUNDARY_DLLS = ("Image2DAlg.dll", "Point3DAlg.dll", "BusinessAlg.dll")

# 目标架构的 6 个 DLL 模块名（无 .dll 后缀）。
DLL_MODULES = (
    "CommonAlg",
    "Shapely2DCore",
    "Shapely3DCore",
    "Image2DAlg",
    "Point3DAlg",
    "BusinessAlg",
)

# 迁移期聚合别名常量（G4 已不再构建 ShapelyAlg 目标；常量保留只为兼容
# checks.py 的导入，待 AlgoMeta 阶段统一清理）。M2 例外表不受影响。
LEGACY_SHAPELY_ALIAS = "ShapelyAlg"
LEGACY_SHAPELY_ALLOWED_LINKERS = ("Image2DAlg", "Point3DAlg", "BusinessAlg")

# M4 的 Core DLL 名：R3 的 two-core 依赖断言以此为准。
# checks.py::m4 当前内联同名常量，二者必须逐字一致；变更名称时同步两处。
M4_CORE_DLLS = ("Shapely2DCore.dll", "Shapely3DCore.dll")

# §3.6 部署矩阵：三档 DLL 集合的并集。
DEPLOYMENT_DLLS = frozenset(name + ".dll" for name in DLL_MODULES)

# R4 链接矩阵：Core 的允许链接方，以及禁止的跨维链接。
R4_ALLOWED_LINKERS = {
    "Shapely2DCore": frozenset({"Image2DAlg", "BusinessAlg"}),
    "Shapely3DCore": frozenset({"Point3DAlg", "BusinessAlg"}),
}
R4_FORBIDDEN_EDGES = (
    ("Image2DAlg", "Point3DAlg"),
    ("Image2DAlg", "Shapely3DCore"),
    ("Point3DAlg", "Image2DAlg"),
    ("Point3DAlg", "Shapely2DCore"),
)

# M2 边界例外表。来源：docs/架构设计.md §3.5（行 181-183）。
# 采用内置常量而非运行时解析文档：例外表只能删除条目，不能新增；
# 文档调整例外时必须同步更新本常量，check.py --list 会打印该口径。
M2_EXCEPTIONS = (
    ("E1", "Point3DAlg_Regist* C++ 修饰导出", r"Point3DAlg_Regist"),
    ("E2", "Point3DAlg_SickReader C++ 类导出", r"Point3DAlg_SickReader"),
    # E3 的源码文件是 Image2DAlg_Calib.h，但其 C++ 符号位于 image2d 命名空间，
    # dumpbin 导出名形如 ?CalibLoad@image2d@@... / ??0CameraIntrinsics@image2d@@...，
    # 不含 "Image2DAlg_Calib" 字面串。按架构 §3.5 E3 登记的 13 个标定函数与
    # 3 个 POD 结构体（构造/析构/赋值）逐一覆盖；M2 用子串匹配，故逐项列出。
    ("E3", "Image2DAlg_Calib C++ 标定导出", "Calib"),
    ("E3", "Image2DAlg_Calib C++ 标定导出", "Mei"),
    ("E3", "Image2DAlg_Calib POD 结构体", "CameraIntrinsics"),
    ("E3", "Image2DAlg_Calib POD 结构体", "StereoExtrinsics"),
    ("E3", "Image2DAlg_Calib POD 结构体", "StereoRectify"),
)
M2_EXCEPTION_DOC_LINE = 175

# M5：node.json id 前缀 -> 接口文档小节与行内 id 口径（node.json 已删除，M5 跳过）。
M5_SECTIONS = {
    "image2d": ("### 9.2", 4426),
    "point3d": ("### 9.3", 4551),
    "business": ("### 9.4", 4624),
}
M5_UNCOUNTABLE_HINTS = ("固定参数集", "按 method 分支组装", "见注")

# M6：G4 后两个 Core 已落盘，纳入 existing_modules（按各自 *_api.cpp、
# include/*_api.h、README.md、接口文档版本段四源检查；测试目录不入库）。
M6_EXISTING_MODULES = ("Image2DAlg", "Point3DAlg", "Shapely2DCore", "Shapely3DCore")
M6_FUTURE_MODULES = ()

# M7：错误码字面量白名单（仓库相对路径前缀）。迁移期逐项清零。
# G4 目录迁移：SickIO.cpp 内容未改，仅路径由根目录移入 facade/；
# git HEAD 只认识旧路径，故按迁移期白名单豁免，避免把既有字面量误报为新违规。
ERROR_LITERAL_WHITELIST = (
    "src/Point3DAlg/facade/Point3DAlg_SickIO.cpp",
    "src/Point3DAlg/sick/Point3DAlg_SickReader.cpp",
    "src/Shapely2DCore/src/l2_atom/ImageProcessor.cpp",
    "src/Shapely3DCore/src/l1_base/StereoCore.cpp",
    "src/Shapely3DCore/src/l2_atom/CloudProcessor.cpp",
    "src/Shapely3DCore/src/l4_boundary/CloudIO.cpp",
    # 能力层历史字面量（325 处）——G5 P3 下沉本轮只改 5 个 case + method 11，
    # 均使用 ALGO_ERR_* 枚举名；其余历史代码按阶段迁移，白名单逐项清零。
    "src/Point3DAlg/Point3DAlg_CloudOps.cpp",
    # ComUI 适配层已随 integration/ 目录删除，相关白名单条目同步移除。
)
M7_SEVERITY = "error"

# M10：P3 源码范围与白名单。G5 起启用为 error（风险 K7 已收敛）。
# 切换前已确认 P3 源码扫描为 0 实例化（check.py --only M10: PASS）。
M10_SEVERITY = "error"
P3_SOURCE_PATTERNS = (
    "src/Point3DAlg/Point3DAlg_CloudOps.cpp",
    "src/Point3DAlg/facade/**",
    "src/Image2DAlg/facade/**",
    "src/Image2DAlg/Image2DAlg_api.cpp",
    "src/Point3DAlg/Point3DAlg_api.cpp",
    "src/BusinessAlg/BusinessAlg_api.cpp",
)
M10_WHITELIST_LINE_PATTERNS = (
    r"static_cast\s*<",
    r"reinterpret_cast\s*<",
    r"dynamic_cast\s*<",
    r"CloudAdapter",
    r"ToPcl",
    r"FromPcl",
    r"HeightMapAdapter",
    # MeshOp convexHull/concaveHull（Point3DAlg_CloudOps.cpp:2784/2795）仍是
    # PCL 直调；不在 Q15 五算子范围，列为二期下沉项。行内注释锁定这两处，
    # 新增任何 PCL 算法对象实例化都会触发 M10。
    r"M10 白名单：Q15 二期下沉项",
)

# 各校验项的一行说明，供 --list 使用。
CHECK_DESCRIPTIONS = (
    ("M1", "node.json 的 method 在 assembly 的导出表中存在（node.json 已删除，SKIP）"),
    ("M2", "宿主边界 DLL 的 C++ 修饰符号仅在 §3.5 例外表内"),
    ("M3", "DLL 间链接全部 PRIVATE，且 R4 链接矩阵成立"),
    ("M4", "Shapely2DCore 不依赖 pcl_*.dll；Shapely3DCore 不依赖 geos*.dll"),
    ("M5", "node.json id 在接口文档有小节，params 数量与文档一致（node.json 已删除，SKIP）"),
    ("M6", "版本串多源一致（现有 2 模块 + G4 后 2 模块）"),
    ("M7", "源码错误码只允许 ALGO_OK/ALGO_ERR_* 枚举名"),
    ("M8", "交付清单 DLL 列表与 §3.6 部署矩阵一致"),
    ("M9", "AlgoTypes.h 非注释变更必须递增 ALGO_ABI_VERSION"),
    ("M10", "P3 源文件不得实例化 pcl::/cv::/GEOS 算法对象（一期 warn）"),
)
