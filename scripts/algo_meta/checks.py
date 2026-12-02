# -*- coding: utf-8 -*-
"""AlgoMeta M1-M10 校验项。每条为独立函数，接收 Result 对象并返回它。

工具或产物缺失时一律 SKIP 并记录原因，不抛异常、不误报失败。
"""

import importlib.util
import os
import re
import subprocess
import sys
from pathlib import Path

from config import (
    API_DOC, DELIVERY_CHECKER, DEPLOYMENT_DLLS, ERROR_LITERAL_WHITELIST,
    HOST_BOUNDARY_DLLS, LEGACY_SHAPELY_ALIAS, LEGACY_SHAPELY_ALLOWED_LINKERS,
    M2_EXCEPTIONS, M2_EXCEPTION_DOC_LINE, M5_SECTIONS, M5_UNCOUNTABLE_HINTS,
    M6_EXISTING_MODULES, M6_FUTURE_MODULES, M10_SEVERITY, M10_WHITELIST_LINE_PATTERNS,
    P3_SOURCE_PATTERNS, RELEASE_DIR, ROOT, R4_ALLOWED_LINKERS, R4_FORBIDDEN_EDGES,
    SRC_DIR, VERSION_CHECKER,
)
from utils import (
    Result, cmake_project_name, find_dumpbin, find_line, git, iter_cmake_calls,
    load_node, mask_code, node_jsons, parse_dependents, parse_exports, read_lines,
    read_text, rel, run_dumpbin, split_cmake_args,
)

_EXPORT_CACHE = {}
_DEPS_CACHE = {}
_DUMPBIN_CHECKED = [False]
_DUMPBIN_PATH = [None]


def _dumpbin():
    if not _DUMPBIN_CHECKED[0]:
        _DUMPBIN_CHECKED[0] = True
        _DUMPBIN_PATH[0] = find_dumpbin()
    return _DUMPBIN_PATH[0]


def _dumpbin_reason():
    return "dumpbin 不可用（PATH 与 vswhere 均未找到）；需在构建机 VS Developer Prompt 下运行"


def _dll_path(name):
    """在交付目录与 ALGO_META_DLL_DIR 指向的目录中查找 DLL。"""
    directories = []
    env_dir = os.environ.get("ALGO_META_DLL_DIR")
    if env_dir:
        directories.append(Path(env_dir))
    directories.extend([
        RELEASE_DIR,
        ROOT / "build" / "output",
        ROOT / "build" / "output" / "Debug",
        ROOT / "bin",
    ])
    for directory in directories:
        candidate = directory / name
        if candidate.is_file():
            return candidate
        if directory.is_dir():
            for entry in directory.iterdir():
                if entry.is_file() and entry.name.lower() == name.lower():
                    return entry
    return None


def _dump_table(name, flag, cache):
    if name in cache:
        return cache[name]
    dumpbin = _dumpbin()
    if dumpbin is None:
        cache[name] = (None, _dumpbin_reason())
        return cache[name]
    path = _dll_path(name)
    if path is None:
        cache[name] = (None, "未找到 %s（已查 build/output/Release 与 ALGO_META_DLL_DIR）；需先构建 DLL" % name)
        return cache[name]
    output = run_dumpbin(dumpbin, flag, path)
    if output is None:
        cache[name] = (None, "dumpbin %s %s 执行失败" % (flag, name))
        return cache[name]
    cache[name] = (output, None)
    return cache[name]


def _exports(name):
    output, error = _dump_table(name, "/exports", _EXPORT_CACHE)
    if output is None:
        return None, error
    return parse_exports(output), None


def _dependents(name):
    output, error = _dump_table(name, "/dependents", _DEPS_CACHE)
    if output is None:
        return None, error
    return parse_dependents(output), None


# ---------------------------------------------------------------------------
# M1
# ---------------------------------------------------------------------------
def m1(result):
    nodes = node_jsons()
    if not nodes:
        return result.skip("node.json 已删除，节点声明以 api.h 的 @comui-node 标注为准（见 N1）")

    records = []
    assemblies = set()
    for path in nodes:
        lines = read_lines(path)
        try:
            data = load_node(path)
        except (ValueError, OSError) as exc:
            result.fail("%s:1: node.json 解析失败: %s" % (rel(path), exc),
                        "node.json 解析失败")
            continue
        method = data.get("method", "")
        assembly = data.get("assembly", "")
        line = find_line(lines, re.compile(r'"method"\s*:')) or 1
        records.append((path, line, method, assembly))
        if assembly:
            assemblies.add(assembly)

    missing_exports = []
    export_maps = {}
    for assembly in sorted(assemblies):
        names, error = _exports(assembly)
        if error:
            missing_exports.append("%s: %s" % (assembly, error))
            continue
        export_maps[assembly] = names

    if missing_exports and not export_maps:
        return result.skip("导出表不可用: " + "; ".join(missing_exports))
    if missing_exports:
        for item in missing_exports:
            result.note("导出表跳过: " + item)

    checked = 0
    for path, line, method, assembly in records:
        if assembly not in export_maps:
            continue
        checked += 1
        if not method:
            result.fail("%s:%d: node.json 缺少 method 字段" % (rel(path), line))
        elif method not in export_maps[assembly]:
            result.fail("%s:%d: method '%s' 不在 %s 的导出表中" %
                        (rel(path), line, method, assembly))
    if not checked:
        return result.skip("没有 assembly 可核对的导出表")
    result.summary = "核对 %d 个 node.json 的 method（导出表来源: dumpbin /exports）" % checked
    return result


# ---------------------------------------------------------------------------
# M2
# ---------------------------------------------------------------------------
def m2(result):
    result.note("例外表采用内置常量 config.M2_EXCEPTIONS，来源 docs/架构设计.md §3.5（行 %d）" %
                M2_EXCEPTION_DOC_LINE)
    result.note("登记的例外: " + ", ".join("%s=%s" % (code, pattern)
                                        for code, _, pattern in M2_EXCEPTIONS))
    available = 0
    for dll in HOST_BOUNDARY_DLLS:
        names, error = _exports(dll)
        if error:
            result.note("%s 跳过: %s" % (dll, error))
            continue
        available += 1
        for symbol in sorted(names):
            if not (symbol.startswith("?") or symbol.startswith("_Z")):
                continue
            covered = [code for code, _, pattern in M2_EXCEPTIONS if pattern in symbol]
            if not covered:
                result.fail("%s: 导出符号 '%s' 是 C++ 修饰名且不在 §3.5 例外表（docs/架构设计.md:%d）" %
                            (dll, symbol, M2_EXCEPTION_DOC_LINE))
    if not available:
        return result.skip("三个宿主边界 DLL 的导出表均不可用；需构建机启用 dumpbin 并产出 DLL")
    result.summary = "核对 %d 个宿主边界 DLL 的 C++ 修饰导出" % available
    return result


# ---------------------------------------------------------------------------
# M3
# ---------------------------------------------------------------------------
_THIRD_PARTY_TOKENS = (
    "OpenCV_LIBS", "PCL_LIBRARIES", "GEOS::GEOS", "nlohmann_json_headers",
    "COMMON_OPTIONS",
)
_THIRD_PARTY_OPTIONS = {"OPENCV": "OpenCV_LIBS", "PCL": "PCL_LIBRARIES",
                        "GEOS": "GEOS::GEOS", "JSON": "nlohmann_json_headers"}


def _cmake_files():
    files = sorted(SRC_DIR.rglob("CMakeLists.txt")) + [ROOT / "CMakeLists.txt"]
    return [path for path in files if path.is_file()]


def m3(result):
    files = _cmake_files()
    if not files:
        return result.skip("未找到 CMakeLists.txt")

    module_names = {
        "CommonAlg", "Shapely2DCore", "Shapely3DCore",
        "Image2DAlg", "Point3DAlg", "BusinessAlg", LEGACY_SHAPELY_ALIAS,
    }

    edges = []
    for path in files:
        text = read_text(path)
        project = cmake_project_name(text)
        for line_no, args in iter_cmake_calls(text, "target_link_libraries"):
            tokens = split_cmake_args(args)
            if not tokens:
                continue
            target = tokens[0].replace("${PROJECT_NAME}", project)
            if target not in module_names:
                continue
            scope = "NONE"
            for token in tokens[1:]:
                if token in ("PUBLIC", "PRIVATE", "INTERFACE"):
                    scope = token
                    break
            libs = [token for token in tokens[1:]
                    if token not in ("PUBLIC", "PRIVATE", "INTERFACE")]
            for lib in libs:
                if lib in module_names:
                    edges.append((target, lib, scope, path, line_no))
                elif lib in _THIRD_PARTY_TOKENS and scope != "PRIVATE":
                    result.fail("%s:%d: %s 以 %s 链接第三方库 %s（R2 要求 PRIVATE）" %
                                (rel(path), line_no, target, scope, lib))
        for line_no, args in iter_cmake_calls(text, "link_third_party"):
            tokens = split_cmake_args(args)
            if not tokens:
                continue
            target = tokens[0].replace("${PROJECT_NAME}", project)
            if target not in module_names:
                continue
            for option in tokens[1:]:
                if option in _THIRD_PARTY_OPTIONS:
                    result.fail("%s:%d: %s 经 link_third_party 以 PUBLIC 链接 %s（函数定义在 src/CMakeLists.txt:98-126，R2 要求 PRIVATE）" %
                                (rel(path), line_no, target, _THIRD_PARTY_OPTIONS[option]))

    for target, lib, scope, path, line_no in edges:
        if scope != "PRIVATE":
            result.fail("%s:%d: DLL 间链接 %s -> %s 使用 %s，要求 PRIVATE（R2）" %
                        (rel(path), line_no, target, lib, scope))
        if lib == LEGACY_SHAPELY_ALIAS:
            if target in LEGACY_SHAPELY_ALLOWED_LINKERS:
                result.note("G4 前别名: %s -> %s 暂按 2D/3D 合体口径通过 R4" % (target, lib))
            else:
                result.fail("%s:%d: %s 链接 %s，不在 G4 前别名允许清单（docs/架构设计.md:146）" %
                            (rel(path), line_no, target, lib))
            continue
        allowed = R4_ALLOWED_LINKERS.get(lib)
        if allowed is not None and target not in allowed:
            result.fail("%s:%d: R4 不允许 %s 链接 %s（docs/架构设计.md:146）" %
                        (rel(path), line_no, target, lib))
        if (target, lib) in R4_FORBIDDEN_EDGES:
            result.fail("%s:%d: R4 禁止跨维链接 %s -> %s（docs/架构设计.md:146）" %
                        (rel(path), line_no, target, lib))

    result.summary = "解析 %d 个 CMakeLists.txt，核对 DLL 间链接与 R4 矩阵" % len(files)
    return result


# ---------------------------------------------------------------------------
# M4
# ---------------------------------------------------------------------------
def m4(result):
    rules = (
        ("Shapely2DCore.dll", lambda dep: dep.startswith("pcl_") and dep.endswith(".dll"), "pcl_*.dll"),
        ("Shapely3DCore.dll", lambda dep: dep.startswith("geos") and dep.endswith(".dll"), "geos*.dll"),
    )
    available = 0
    for dll, forbidden, label in rules:
        deps, error = _dependents(dll)
        if error:
            result.note("%s 跳过: %s" % (dll, error))
            continue
        available += 1
        for dep in sorted(deps):
            if forbidden(dep):
                result.fail("%s: 依赖 %s，R3 禁止（docs/架构设计.md:145）" % (dll, dep))
        result.note("%s: %s 未出现" % (dll, label))
    if not available:
        return result.skip("两个 Core DLL 的依赖表均不可用；需构建机启用 dumpbin 并完成 G4 拆分")
    result.summary = "核对 %d 个 Core DLL 的 dumpbin /dependents" % available
    return result


# ---------------------------------------------------------------------------
# M5
# ---------------------------------------------------------------------------
def _split_outside(text, delimiters):
    parts = []
    current = []
    depth = 0
    for char in text:
        if char in "([（【":
            depth += 1
        elif char in ")]）】" and depth > 0:
            depth -= 1
        if depth == 0 and char in delimiters:
            parts.append("".join(current))
            current = []
        else:
            current.append(char)
    if current:
        parts.append("".join(current))
    return parts


def _count_doc_params(cell):
    """从接口文档的 '参数（默认值）' 单元格推导参数个数。

    文档未写数字字段 param_count；以逐项列出的参数名为准。
    无法逐项计数时返回 None，避免误报。
    """
    if any(hint in cell for hint in M5_UNCOUNTABLE_HINTS):
        return None
    count = 0
    for segment in _split_outside(cell, "、，+"):
        head = re.split(r"[：:]", segment, maxsplit=1)[0]
        head = head.strip().lstrip("+").strip()
        if not head:
            continue
        for piece in _split_outside(head, "/"):
            if re.match(r"^[A-Za-z_][A-Za-z0-9_]*", piece.strip()):
                count += 1
    if count == 0 and "无" not in cell:
        return None
    return count


def _doc_node_rows():
    lines = read_lines(API_DOC)
    rows = {}
    section = ""
    for index, line in enumerate(lines, 1):
        if line.startswith("### 9.2"):
            section = "image2d"
            continue
        if line.startswith("### 9.3"):
            section = "point3d"
            continue
        if line.startswith("### 9.4"):
            section = "business"
            continue
        if section and (line.startswith("## ") or line.startswith("### 9.5")):
            section = ""
            continue
        if not section or not line.startswith("| `"):
            continue
        match = re.match(r"^\|\s*`([^`]+)`\s*\|(.*)$", line)
        if not match:
            continue
        cells = match.group(2).split("|")
        if len(cells) < 3:
            continue
        rows[match.group(1)] = (index, section, cells[0], cells[2])
    return rows


def m5(result):
    nodes = node_jsons()
    if not nodes:
        return result.skip("node.json 已删除，节点声明以 api.h 的 @comui-node 标注为准（见 N1）")
    if not API_DOC.is_file():
        return result.skip("未找到 docs/接口文档.md")

    rows = _doc_node_rows()
    checked = 0
    uncountable = 0
    for path in nodes:
        lines = read_lines(path)
        try:
            data = load_node(path)
        except (ValueError, OSError) as exc:
            result.fail("%s:1: node.json 解析失败: %s" % (rel(path), exc))
            continue
        node_id = data.get("node", {}).get("id", "")
        method = data.get("method", "")
        params = data.get("params", [])
        id_line = find_line(lines, re.compile(r'"id"\s*:'))

        section = ""
        doc_id = node_id
        for prefix in M5_SECTIONS:
            if node_id.startswith("alg." + prefix + "."):
                section = prefix
                doc_id = node_id.split(".", 2)[2]
                break
            if node_id.startswith(prefix + "."):
                section = prefix
                break
        heading, heading_line = M5_SECTIONS.get(section, ("", 0))

        row = rows.get(doc_id)
        if row is None:
            result.fail("%s:%d: 接口文档缺少节点小节 '%s'（预期位于 %s，docs/接口文档.md:%d）" %
                        (rel(path), id_line or 1, node_id, heading or "§9", heading_line))
            continue
        doc_line, doc_section, doc_name_cell, params_cell = row
        checked += 1

        method_hint = re.split(r"[（(]", doc_name_cell.split("/")[-1].strip())[0]
        method_hint = method_hint.strip().strip("`")
        if method_hint and method_hint not in method and method not in method_hint:
            result.fail("%s:%d: method '%s' 与接口文档 docs/接口文档.md:%d 的 '%s' 不一致" %
                        (rel(path), find_line(lines, re.compile(r'"method"\s*:')) or 1,
                         method, doc_line, method_hint))

        expected = _count_doc_params(params_cell)
        if expected is None:
            uncountable += 1
            result.note("%s: 文档 docs/接口文档.md:%d 未逐项列出参数，数量核对跳过" %
                        (rel(path), doc_line))
            continue
        if expected != len(params):
            params_line = find_line(lines, re.compile(r'"params"\s*:')) or id_line or 1
            result.fail("%s:%d: params 数量 %d 与接口文档 docs/接口文档.md:%d 的 %d 不一致" %
                        (rel(path), params_line, len(params), doc_line, expected))

    if not checked:
        return result.skip("接口文档 §9 未解析到节点小节")
    result.note("文档未逐项列出参数的节点 %d 个，数量核对跳过" % uncountable)
    result.summary = "核对 %d 个 node.json 的接口文档小节与 params 数量" % checked
    return result


# ---------------------------------------------------------------------------
# M6
# ---------------------------------------------------------------------------
def _run_version_checker(module):
    if not VERSION_CHECKER.is_file():
        return None, "未找到 scripts/check_version_sync.py"
    try:
        proc = subprocess.run(
            [sys.executable, "-I", str(VERSION_CHECKER), module],
            capture_output=True, text=True, errors="replace", timeout=60,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        return None, "调用 check_version_sync.py 失败: %s" % exc
    return proc, None


def _future_module_versions(module):
    """对 G4 后创建的模块执行与 check_version_sync.py 同口径的 4 源检查。

    测试目录不入库，测试断言不再作为版本一致性数据源。
    """
    module_dir = SRC_DIR / module
    patterns = (
        ("impl(GetVersion return)", list(module_dir.glob("*_api.cpp")),
         r'return "(\d+\.\d+\.\d+)"'),
        ("api.h 版本历史", list((module_dir / "include").glob("*_api.h")),
         r'(\d+\.\d+\.\d+)\s+\+'),
        ("README 当前版本", [module_dir / "README.md"],
         r'当前版本\s*\*{0,2}(\d+\.\d+\.\d+)'),
        ("docs 版本段", [API_DOC],
         r'%s[^\n]{0,80}?(\d+\.\d+\.\d+)' % module),
    )
    found = {}
    for label, paths, pattern in patterns:
        if not paths or not paths[0].is_file():
            return None, "缺少 %s 的数据源" % label
        text = read_text(paths[0])
        hits = re.findall(pattern, text, re.M)
        if not hits:
            return None, "%s（%s）未匹配到版本字面量" % (label, rel(paths[0]))
        found[label] = max(hits, key=lambda v: tuple(int(x) for x in v.split(".")))
    values = set(found.values())
    if len(values) > 1:
        return None, "版本不一致: " + ", ".join("%s=%s" % item for item in found.items())
    return values.pop(), None


def m6(result):
    for module in M6_EXISTING_MODULES:
        proc, error = _run_version_checker(module)
        if error:
            result.fail("scripts/check_version_sync.py:1: %s %s" % (module, error))
            continue
        output = (proc.stdout or "") + (proc.stderr or "")
        conclusion = [line for line in output.splitlines() if "结论" in line]
        if proc.returncode == 0:
            result.note("%s: %s" % (module, conclusion[-1] if conclusion else "五源一致"))
        else:
            misses = [line for line in output.splitlines() if line.startswith("[MISS]")]
            detail = " | ".join(misses) if misses else output.strip().replace("\n", " | ")
            result.fail("scripts/check_version_sync.py:1: %s 版本源不一致: %s" % (module, detail))

    skipped = []
    for module in M6_FUTURE_MODULES:
        if not (SRC_DIR / module).is_dir():
            skipped.append(module)
            continue
        version, error = _future_module_versions(module)
        if error:
            result.note("%s 扩展检查跳过: %s（禁止修改 check_version_sync.py，待 G4 落地后登记 5 源）" %
                        (module, error))
        else:
            result.note("%s 扩展检查: 五源一致 = %s" % (module, version))
    if skipped:
        result.note("%s 尚未创建，按 G4 后生效处理，当前跳过" % ", ".join(skipped))
    result.summary = "现有 2 模块调用 check_version_sync.py，G4 后 2 模块按落地情况检查"
    return result


# ---------------------------------------------------------------------------
# M7
# ---------------------------------------------------------------------------
_ERROR_LITERAL_PATTERN = re.compile(
    r"return\s+-\d+\s*;|\b(?:rc|ret|result|code)\s*=\s*-\d+|\b(?:rc|ret|result|code)\s*[!=]=\s*-\d+"
)


def _source_files():
    files = []
    for directory in (SRC_DIR, ROOT / "integration" / "comui"):
        if not directory.is_dir():
            continue
        for path in directory.rglob("*"):
            if path.is_file() and path.suffix.lower() in (".cpp", ".cc", ".cxx", ".h", ".hpp"):
                files.append(path)
    return files


def _changed_sources():
    """返回「未跟踪 + 相对 HEAD 有改动」的 C/C++ 源文件集合；git 不可用时返回 None。

    架构文档 §5.9 M7 约定"迁移期白名单文件除外"，风险 K7 要求先 warn 后 error。
    基线（HEAD 已提交且未改动）字面量迁移按阶段推进；新增或修改的文件必须直接用
    枚举名。用 git diff / ls-files --others 而非 ls-tree，确保提交后再次修改仍能
    被检查——否则提交完成后所有文件都进 HEAD，校验会永久失效。
    """
    suffixes = (".cpp", ".cc", ".cxx", ".h", ".hpp")
    diff = git(["diff", "--name-only", "HEAD"])
    untracked = git(["ls-files", "--others", "--exclude-standard"])
    if diff is None or untracked is None:
        return None
    names = set()
    for line in (diff + untracked).splitlines():
        name = line.strip()
        if name.lower().endswith(suffixes):
            names.add(name)
    return names


def m7(result):
    if ERROR_LITERAL_WHITELIST:
        result.note("白名单前缀: " + ", ".join(ERROR_LITERAL_WHITELIST))
    files = _source_files()
    if not files:
        return result.skip("未找到待扫描的 C/C++ 源文件")

    enum_defined = any("ALGO_OK" in read_text(path) for path in files)
    if not enum_defined:
        result.note("源码中未找到 ALGO_OK/ALGO_ERR_* 枚举定义（G1 尚未落地）")

    # 静态语法守卫：C/C++ 文件首行若为裸文本（非 //、/*、#），编译器会直接报错。
    # 历史上 Shapely3DCore 的 CloudProcessor.cpp / CloudIO.cpp 首行层级标记漏了 //，
    # 被 GLOB 纳入 DLL 构建后必然编译失败，此检查在提交前拦截同类问题。
    bad_first_lines = 0
    for path in files:
        first = read_text(path).splitlines()[0].strip() if path.stat().st_size else ""
        first = first.lstrip("\ufeff")   # UTF-8 BOM 不是源码内容
        if first and not first.startswith(("//", "/*", "#")):
            bad_first_lines += 1
            result.fail("%s:1: 源文件首行不是注释或预处理指令，编译器会报语法错误: %s" %
                        (rel(path), first[:60]))
    if bad_first_lines == 0:
        result.note("首行语法守卫通过：全部 C/C++ 源文件首行为注释或预处理指令")

    changed = _changed_sources()
    if changed is None:
        result.note("git 不可用，M7 检查全部源文件")
    else:
        result.note("git HEAD 未改动的基线豁免字面量迁移；新增或修改的文件强制使用枚举名")

    total = 0
    checked = 0
    for path in sorted(files):
        name = rel(path)
        if any(name.startswith(prefix) for prefix in ERROR_LITERAL_WHITELIST):
            continue
        if changed is not None and name not in changed:
            continue
        checked += 1
        original = read_text(path)
        masked = mask_code(original)
        for match in _ERROR_LITERAL_PATTERN.finditer(masked):
            total += 1
            if total > 50:
                continue
            line_no = masked.count("\n", 0, match.start()) + 1
            snippet = original[match.start():match.end()].strip()
            result.fail("%s:%d: 错误码字面量 '%s'（仅允许 ALGO_OK/ALGO_ERR_*）" %
                        (name, line_no, snippet))
    if total > 50:
        result.note("错误码字面量共 %d 处，仅列出前 50 条" % total)
    result.summary = "扫描 %d 个文件（基线 %d 个豁免），发现 %d 处错误码字面量" % (
        checked, len(files) - checked, total)
    return result


# ---------------------------------------------------------------------------
# M8
# ---------------------------------------------------------------------------
def m8(result):
    if not DELIVERY_CHECKER.is_file():
        return result.skip("未找到 scripts/make_delivery_checklist.py")

    try:
        spec = importlib.util.spec_from_file_location("alg_delivery_checklist", DELIVERY_CHECKER)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    except (ImportError, OSError, ValueError) as exc:
        return result.skip("解析 make_delivery_checklist.py 失败: %s" % exc)

    declared = getattr(module, "ALG_DLLS", None)
    if not isinstance(declared, (list, tuple)):
        return result.skip("make_delivery_checklist.py 未导出 ALG_DLLS 列表")

    actual = {str(item) for item in declared}
    missing = sorted(DEPLOYMENT_DLLS - actual)
    extra = sorted(actual - DEPLOYMENT_DLLS)
    for name in missing:
        result.fail("scripts/make_delivery_checklist.py:19: 交付清单缺 %s（§3.6 部署矩阵要求，docs/架构设计.md:190）" % name)
    for name in extra:
        result.fail("scripts/make_delivery_checklist.py:19: 交付清单含 %s，§3.6 部署矩阵无此项（docs/架构设计.md:190）" % name)

    if RELEASE_DIR.is_dir():
        try:
            proc = subprocess.run(
                [sys.executable, "-I", str(DELIVERY_CHECKER), str(RELEASE_DIR)],
                capture_output=True, text=True, errors="replace", timeout=60,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            result.note("交付目录核对跳过: %s" % exc)
        else:
            if proc.returncode == 0:
                result.note("交付目录 %s 必备项齐全" % rel(RELEASE_DIR))
            else:
                lines = [line for line in proc.stdout.splitlines() if "缺失" in line or "告警" in line]
                result.fail("scripts/make_delivery_checklist.py:1: 交付目录核对失败: %s" %
                            " | ".join(lines[:10]))
    else:
        result.note("交付目录 %s 不存在，跳过实物核对" % rel(RELEASE_DIR))

    result.summary = "交付清单 DLL 列表与 §3.6 部署矩阵比对"
    return result


# ---------------------------------------------------------------------------
# M9
# ---------------------------------------------------------------------------
def _parse_abi_version(text):
    match = re.search(r"#define\s+ALGO_ABI_VERSION\s+(\d+)", text)
    if not match:
        match = re.search(r"ALGO_ABI_VERSION\s*=\s*(\d+)", text)
    return match.group(1) if match else None


def _comment_only(line):
    stripped = line.strip()
    return (not stripped or stripped.startswith("//") or stripped.startswith("/*")
            or stripped.startswith("*") or stripped == "*/")


def m9(result):
    path = SRC_DIR / "AlgoTypes.h"
    if not path.is_file():
        return result.skip("src/AlgoTypes.h 不存在（由 G1 创建），当前跳过")
    name = rel(path)
    tracked = git(["ls-files", "--error-unmatch", name])
    if tracked is None:
        return result.skip("src/AlgoTypes.h 为新增文件，无 HEAD 基线，当前版本视为基线")

    diff = git(["diff", "--no-ext-diff", "--unified=0", "HEAD", "--", name])
    if diff is None:
        return result.skip("git diff HEAD 不可用")

    new_line = 0
    changed = []
    for line in diff.splitlines():
        hunk = re.match(r"^@@ -\d+(?:,\d+)? \+(\d+)(?:,\d+)? @@", line)
        if hunk:
            new_line = int(hunk.group(1))
            continue
        if line.startswith("+++") or line.startswith("---") or line.startswith("\\"):
            continue
        if line.startswith("+"):
            if not _comment_only(line[1:]):
                changed.append((new_line, line[1:].strip()))
            new_line += 1
        elif line.startswith("-"):
            if not _comment_only(line[1:]):
                changed.append((max(new_line - 1, 0), line[1:].strip()))
        elif line.startswith(" "):
            new_line += 1
    if not changed:
        result.note("工作区相对 HEAD 无非注释行变更")
        result.summary = "src/AlgoTypes.h 无 ABI 变更"
        return result

    head_text = git(["show", "HEAD:" + name])
    if head_text is None:
        return result.skip("git show HEAD:src/AlgoTypes.h 不可用")
    current_text = read_text(path)
    head_version = _parse_abi_version(head_text)
    current_version = _parse_abi_version(current_text)
    if head_version is None or current_version is None:
        result.fail("%s:1: 无法解析 ALGO_ABI_VERSION 数值" % name)
        return result
    if head_version == current_version:
        version_line = find_line(current_text.splitlines(), re.compile(r"ALGO_ABI_VERSION"))
        line_no = changed[0][0] or version_line or 1
        result.fail("%s:%d: 非注释行变更但 ALGO_ABI_VERSION 仍为 %s（docs/架构设计.md:173）" %
                    (name, line_no, current_version))
    else:
        result.note("ALGO_ABI_VERSION %s -> %s" % (head_version, current_version))
    result.summary = "src/AlgoTypes.h 检出 %d 行非注释变更" % len(changed)
    return result


# ---------------------------------------------------------------------------
# M10
# ---------------------------------------------------------------------------
# R11 禁止的是 PCL/CV/GEOS「算法对象」在 P3 层实例化，不是数据容器。
# 数据结构（PointCloud / PointXYZ / Normal / FPFHSignature33 / Vertices 等）在
# CloudAdapter 边界上必须出现，由 M10_WHITELIST_LINE_PATTERNS 的 ToPcl/FromPcl 放行。
# 这里只匹配 PCL 算法类后缀（Filter/Extraction/Feature/Keypoint/Segmentation/
# Surface/Recognition/Registration/Conversion/Search/Common 中的运算对象），
# 避免把 pcl::PointCloud 变量声明误判为算法直调。
_PCL_ALGORITHM_CLASSES = (
    r"(?:ConditionalRemoval|MedianFilter|GridMinimum|ApproxVoxelGrid|VoxelGrid|"
    r"PassThrough|RadiusOutlierRemoval|StatisticalOutlierRemoval|ExtractIndices|"
    r"CropHull|ConditionalEuclidean|ProgressiveMorphologicalFilter|MinCutSegmentation|"
    r"RegionGrowing|RegionGrowingRGB|EuclideanClusterExtraction|LabeledEuclideanClusterExtraction|"
    r"DBSCAN|ConvexHull|ConcaveHull|NormalEstimation|NormalEstimationOMP|"
    r"FeatureEstimation|FPFHEstimation|PFHEstimation|SHOTEstimation|SIFTEstimation|"
    r"NarfKeypoint|IssKeypoint3D|HarrisKeypoint3D|"
    r"SACSegmentation|SACSegmentationFromNormals|"
    r"GreedyProjectionTriangulation|MarchingCubes|Poisson|"
    r"SACRegistration|IterativeClosestPoint|SampleConsensusInitialAlignment|"
    r"CorrespondenceEstimation|TransformationEstimationSVD)"
)
_PCL_ALGO_OBJ = (
    r"\bpcl::" + _PCL_ALGORITHM_CLASSES +
    r"\s*<[^;=()]*>\s+[A-Za-z_][A-Za-z0-9_]*\s*(?:\(|;|=)"
)
_INSTANTIATION_PATTERN = re.compile(
    _PCL_ALGO_OBJ +
    r"|\bnew\s+pcl::" + _PCL_ALGORITHM_CLASSES +
    r"|\bcv::[A-Za-z_][A-Za-z0-9_]*(?:Filter|Detector|Matcher|Estimator|Segmenter|DescriptorExtractor)\b" +
    r"|\bGEOS[A-Za-z_]*\s+[A-Za-z_][A-Za-z0-9_]*\s*(?:\(|;|=)"
)


def _p3_files():
    files = set()
    for pattern in P3_SOURCE_PATTERNS:
        for path in ROOT.glob(pattern):
            if path.is_file() and path.suffix.lower() in (".cpp", ".cc", ".cxx", ".h", ".hpp"):
                files.add(path)
    return sorted(files)


def m10(result):
    files = _p3_files()
    if not files:
        return result.skip("未找到 P3 源文件（G4 建立 facade/ 后生效）")
    if M10_SEVERITY == "warn":
        result.note("一期为 warn 模式（风险 K7）；G5 后将 config.M10_SEVERITY 改为 error")

    total = 0
    for path in files:
        original = read_text(path)
        masked = mask_code(original)
        lines = original.splitlines()
        for match in _INSTANTIATION_PATTERN.finditer(masked):
            line_no = masked.count("\n", 0, match.start()) + 1
            line = lines[line_no - 1] if line_no <= len(lines) else match.group(0)
            if any(re.search(pattern, line) for pattern in M10_WHITELIST_LINE_PATTERNS):
                continue
            total += 1
            result.warn("%s:%d: P3 层实例化 '%s'，需下沉 Core（R11 / docs/架构设计.md:153）" %
                        (rel(path), line_no, line.strip()))
    result.summary = "扫描 %d 个 P3 源文件，发现 %d 处算法对象实例化" % (len(files), total)
    if total == 0:
        result.status = "PASS"
    return result
