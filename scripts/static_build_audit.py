#!/usr/bin/env python3
"""Static audit for files that will be compiled on the build machine.

This script never compiles anything and never runs a full CMake configure.
It only reads files, runs "cmake -P" syntax-only parses with command stubs,
and reports findings by severity.

Usage:
    python scripts/static_build_audit.py [PROJECT_ROOT] [--base REF]
    python scripts/static_build_audit.py --help

PROJECT_ROOT defaults to the parent directory of this script.
--base REF selects the git revision used for the "new or modified" file set
and for BOM comparison. It defaults to HEAD~1.

Exit code: 0 = no BLOCKER findings, 1 = at least one BLOCKER finding.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
from functools import lru_cache
import tempfile
from collections import defaultdict
from pathlib import Path

BLOCKER = "BLOCKER"
WARNING = "WARNING"
INFO = "INFO"
SEVERITY_ORDER = {BLOCKER: 0, WARNING: 1, INFO: 2}

SOURCE_SUFFIXES = (".cpp", ".cc", ".cxx", ".c", ".h", ".hpp", ".hxx", ".hh")
HEADER_SUFFIXES = (".h", ".hpp", ".hxx", ".hh", ".inl")
COMPILE_SOURCE_SUFFIXES = (".cpp", ".cc", ".cxx", ".c")
SKIP_DIR_NAMES = {".git", "build", "build_gdt", "build_pm", "__pycache__", ".workbuddy",
                  ".mimosa", ".zcode", "third"}  # third/ 由 third_party_header_exists 单独核对

STD_HEADERS = {
    "algorithm", "any", "array", "assert.h", "atomic", "cassert", "cctype", "cerrno",
    "cfenv", "cfloat", "charconv", "chrono", "cinttypes", "climits", "clocale", "cmath",
    "codecvt", "compare", "complex", "concepts", "condition_variable", "csetjmp", "csignal",
    "cstdarg", "cstddef", "cstdint", "cstdio", "cstdlib", "cstring", "ctime", "cuchar",
    "cwchar", "cwctype", "deque", "exception", "execution", "filesystem", "float.h",
    "format", "forward_list", "fstream", "functional", "future", "initializer_list",
    "iomanip", "ios", "iosfwd", "iostream", "istream", "iterator", "limits", "limits.h",
    "list", "locale", "map", "math.h", "memory", "memory_resource", "mutex", "new",
    "numbers", "numeric", "optional", "ostream", "queue", "random", "ratio", "regex",
    "ranges", "scoped_allocator", "set", "shared_mutex", "span", "sstream", "stack",
    "stdexcept", "streambuf", "string", "string.h", "string_view", "system_error",
    "thread", "tuple", "type_traits", "typeindex", "typeinfo", "unordered_map",
    "unordered_set", "utility", "valarray", "variant", "vector", "version.h", "xlocale.h",
    # C 标准头（MSVC/UCRT 与 libstdc++ 均提供；AlgoTypes.h 用 stddef.h/stdint.h
    # 保证 C 编译器可用，不能当成仓库内缺失头误报）。
    "stddef.h", "stdint.h", "stdio.h", "stdlib.h", "assert.h", "errno.h",
}

THIRD_PARTY_PREFIXES = (
    "pcl", "opencv2", "opencv", "Eigen", "eigen3", "boost", "flann", "vtk",
    "nlohmann", "geos", "json", "OpenNI2", "pcl_msgs", "sensor_msgs",
)

# Commands that are not scriptable, or that create build state. They are replaced
# by no-op functions so that cmake -P can still parse the surrounding syntax.
CMAKE_STUB_COMMANDS = (
    "project", "add_executable", "add_library", "add_subdirectory", "find_package",
    "find_path", "find_library", "find_file", "find_program", "enable_testing",
    "add_test", "target_link_libraries", "target_include_directories",
    "target_compile_definitions", "target_compile_options", "target_compile_features",
    "target_sources", "target_link_directories", "target_precompile_headers", "set_target_properties",
    "set_source_files_properties", "add_custom_command", "add_custom_target",
    "add_dependencies", "install", "configure_file", "link_libraries",
    "include_directories", "link_directories", "add_compile_options",
    "add_definitions", "add_compile_definitions", "add_link_options", "export",
    "export_targets", "ctest", "check_include_file", "check_include_file_cxx",
    "check_cxx_compiler_flag", "check_cxx_source_compiles", "try_compile",
    "generate_export_header",
    "setup_export_macro", "setup_shared_library_props", "private_third_party_libs",
    "setup_deployment", "collect_third_party_runtime_dlls", "deploy_comui_nodes",
)

FIRST_LINE_ALLOWED_PREFIXES = ("//", "/*", "#")
EXPORT_FUNC_RE = re.compile(
    r"\b[A-Z][A-Z0-9_]*_EXPORT\s+(?:const\s+)?[A-Za-z_][A-Za-z0-9_:]*[\s\*&]*"
    r"([A-Za-z_][A-Za-z0-9_]*)\s*\([^;]*?\)\s*(?:const\s*)?;",
    re.MULTILINE,
)
EXPLICIT_INST_RE = re.compile(
    r"^[ \t]*template[ \t]+(?!<)[^;(){}]*?\b([A-Za-z_][A-Za-z0-9_]*)\s*<[^;(){}]*?>\s*::\s*"
    r"([A-Za-z_][A-Za-z0-9_]*)\s*\(",
    re.MULTILINE,
)
INCLUDE_RE = re.compile(r'^[ \t]*#[ \t]*include[ \t]*([<"])([^>"]+)[>"]', re.MULTILINE)
CMAKE_TARGET_RE = re.compile(
    r"\b(add_executable|add_library|target_sources)\s*\(([^)]*)\)",
    re.IGNORECASE | re.DOTALL,
)
CMAKE_PROJECT_RE = re.compile(r"\bproject\s*\(\s*([A-Za-z0-9_]+)", re.IGNORECASE)
CMAKE_KEYWORDS = {
    "STATIC", "SHARED", "MODULE", "OBJECT", "INTERFACE", "IMPORTED", "GLOBAL",
    "EXCLUDE_FROM_ALL", "WIN32", "MACOSX_BUNDLE", "ALIAS", "UNKNOWN", "PUBLIC",
    "PRIVATE", "INTERFACE", "FROM", "BEFORE", "AFTER", "TARGET_OBJECTS",
}
GBK_MARKER_RE = re.compile(
    rb"(?:[\x81-\xfe][\x40-\xfe]){2,}"
)


class Finding:
    def __init__(self, severity: str, check: str, location: str, message: str):
        self.severity = severity
        self.check = check
        self.location = location
        self.message = message

    def as_line(self) -> str:
        return "[{0}] {1} | {2} | {3}".format(
            self.severity, self.check, self.location, self.message
        )


def git_output(root: Path, args: list[str]) -> str | None:
    try:
        proc = subprocess.run(
            ["git"] + args, cwd=str(root), stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, text=True, encoding="utf-8", errors="replace",
            timeout=30,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if proc.returncode != 0:
        return None
    return proc.stdout


def decode_utf8(raw: bytes) -> tuple[str, bool, bool]:
    """Return (text, has_replacement_char, strict_utf8_ok)."""
    text = raw.decode("utf-8", errors="replace")
    try:
        raw.decode("utf-8")
        strict_ok = True
    except UnicodeDecodeError:
        strict_ok = False
    return text, "\ufffd" in text, strict_ok


def changed_source_files(root: Path, base: str) -> list[Path]:
    names: set[str] = set()
    diff = git_output(root, ["diff", "--name-only", base, "HEAD"])
    untracked = git_output(root, ["ls-files", "--others", "--exclude-standard"])
    for blob in (diff, untracked):
        if not blob:
            continue
        for line in blob.splitlines():
            name = line.strip()
            if name.lower().endswith(SOURCE_SUFFIXES):
                names.add(name)
    files = []
    for name in sorted(names):
        path = root / name
        if path.is_file():
            files.append(path)
    return files


def baseline_bytes(root: Path, base: str, path: Path) -> bytes | None:
    rel = path.relative_to(root).as_posix()
    try:
        proc = subprocess.run(
            ["git", "show", base + ":" + rel], cwd=str(root),
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=30,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if proc.returncode != 0:
        return None
    return proc.stdout


def build_header_index(root: Path) -> dict[str, list[str]]:
    index: dict[str, list[str]] = defaultdict(list)
    for dirpath, dirnames, filenames in os.walk(str(root)):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIR_NAMES]
        for filename in filenames:
            if not filename.lower().endswith(HEADER_SUFFIXES):
                continue
            full = Path(dirpath) / filename
            index[filename].append(full.relative_to(root).as_posix())
    for key in index:
        index[key].sort()
    return index


@lru_cache(maxsize=1)
def _third_paths(root_str: str) -> frozenset[str]:
    """third/ 的 posix 相对路径索引，只建一次（third/ 体积很大，不可逐 include 遍历）。"""
    root = Path(root_str)
    third = root / "third"
    if not third.is_dir():
        return frozenset()
    paths = set()
    for dirpath, dirnames, filenames in os.walk(str(third)):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIR_NAMES]
        for filename in filenames:
            paths.add((Path(dirpath) / filename).relative_to(root).as_posix())
    return frozenset(paths)


@lru_cache(maxsize=None)
def _find_third_path(root_str: str, rel: str) -> str | None:
    paths = _third_paths(root_str)
    exact = "third/" + rel
    if exact in paths:
        return exact
    tail = "/" + rel
    for posix in paths:
        if posix.endswith(tail):
            return posix
    return None


def third_party_header_exists(root: Path, rel: str) -> str | None:
    return _find_third_path(str(root.resolve()), rel.replace("\\", "/"))


def classify_include(name: str) -> str:
    if "/" in name or "\\" in name:
        first = re.split(r"[/\\]", name)[0]
    else:
        first = name
    if first in STD_HEADERS or name in STD_HEADERS:
        return "standard"
    if first in THIRD_PARTY_PREFIXES:
        return "third_party"
    return "repo"


def check_first_line(path: Path, text: str, findings: list[Finding], rel: str) -> None:
    lines = text.splitlines()
    first = lines[0].strip().lstrip("\ufeff") if lines else ""
    if first and not first.startswith(FIRST_LINE_ALLOWED_PREFIXES):
        findings.append(Finding(
            BLOCKER, "first_line", rel + ":1",
            "first line is neither a comment nor a preprocessor directive: " + first[:80],
        ))


def check_bom(path: Path, old: bytes | None, findings: list[Finding], rel: str) -> None:
    raw = path.read_bytes()
    now_bom = raw.startswith(b"\xef\xbb\xbf")
    old_bom = bool(old and old.startswith(b"\xef\xbb\xbf"))
    if old_bom and not now_bom:
        findings.append(Finding(
            WARNING, "bom_consistency", rel,
            "baseline file had a UTF-8 BOM but the current file does not",
        ))
    elif not old_bom and now_bom:
        findings.append(Finding(
            INFO, "bom_consistency", rel,
            "UTF-8 BOM added relative to baseline",
        ))


def check_mojibake(path: Path, text: str, strict_ok: bool, findings: list[Finding], rel: str) -> None:
    raw = path.read_bytes()
    if raw.startswith(b"\xff\xfe") or raw.startswith(b"\xfe\xff"):
        findings.append(Finding(
            BLOCKER, "encoding", rel,
            "UTF-16 BOM detected; C++ compiler will fail to parse this file",
        ))
        return
    if "\ufffd" in text:
        line = text.count("\n", 0, text.index("\ufffd")) + 1
        findings.append(Finding(
            WARNING, "encoding", rel + ":" + str(line),
            "U+FFFD replacement character detected",
        ))
    if not strict_ok:
        detail = "bytes are not valid UTF-8"
        try:
            decoded = raw.decode("gbk")
            if GBK_MARKER_RE.search(raw) and any("\u4e00" <= ch <= "\u9fff" for ch in decoded):
                detail = "GBK byte sequence detected"
        except UnicodeDecodeError:
            pass
        findings.append(Finding(WARNING, "encoding", rel, detail))


def check_includes(
    path: Path, text: str, root: Path, header_index: dict[str, list[str]],
    findings: list[Finding], rel: str,
) -> list[tuple[str, str, str]]:
    """Return a list of (raw_include, category, resolution) for reporting."""
    results = []
    for match in INCLUDE_RE.finditer(text):
        bracket, name = match.group(1), match.group(2)
        line_no = text.count("\n", 0, match.start()) + 1
        where = rel + ":" + str(line_no)
        category = classify_include(name)
        if category == "standard":
            results.append((name, "standard header", "compiler provides"))
            continue

        if bracket == '"':
            local = (path.parent / name).resolve()
            if local.is_file():
                results.append((name, "repo header", "same directory"))
                continue

        if category == "third_party":
            found = third_party_header_exists(root, name)
            if found:
                results.append((name, "third-party header", "found in " + found))
                findings.append(Finding(
                    INFO, "include_resolution", where,
                    "third-party header resolved to " + found + "; build machine confirmation needed",
                ))
            else:
                results.append((name, "third-party header", "NOT found in third/"))
                findings.append(Finding(
                    WARNING, "include_resolution", where,
                    "third-party header " + name + " not found under third/; build machine confirmation needed",
                ))
            continue

        basename = name.replace("\\", "/").split("/")[-1]
        candidates = header_index.get(basename, [])
        exact = [item for item in candidates if item.endswith("/" + name) or item == name]
        if exact:
            results.append((name, "repo header", "resolved to " + exact[0]))
        elif candidates:
            results.append((name, "repo header", "resolved by basename to " + candidates[0]))
            findings.append(Finding(
                INFO, "include_resolution", where,
                "header included as " + name + " resolved by basename to " + candidates[0],
            ))
        else:
            results.append((name, "repo header", "MISSING"))
            findings.append(Finding(
                BLOCKER, "include_resolution", where,
                "included header " + name + " does not exist in this repository",
            ))
    return results


def find_class_header(root: Path, class_name: str, header_index: dict[str, list[str]]) -> str | None:
    pattern = re.compile(
        r"\b(?:class|struct)\s+(?:[A-Z][A-Z0-9_]*\s+)?" + re.escape(class_name) + r"\b"
    )
    for names in header_index.values():
        for rel in names:
            path = root / rel
            try:
                text = path.read_text(encoding="utf-8-sig", errors="replace")
            except OSError:
                continue
            if pattern.search(text):
                return rel
    return None


def check_explicit_instantiations(
    root: Path, path: Path, text: str, header_index: dict[str, list[str]],
    findings: list[Finding], rel: str,
) -> None:
    for match in EXPLICIT_INST_RE.finditer(text):
        class_name, method = match.group(1), match.group(2)
        line_no = text.count("\n", 0, match.start()) + 1
        header = find_class_header(root, class_name, header_index)
        where = rel + ":" + str(line_no)
        if header is None:
            findings.append(Finding(
                BLOCKER, "explicit_instantiation", where,
                "class " + class_name + " has no header declaration in this repository",
            ))
            continue
        header_text = (root / header).read_text(encoding="utf-8-sig", errors="replace")
        if not re.search(r"\b" + re.escape(method) + r"\s*\(", header_text):
            findings.append(Finding(
                BLOCKER, "explicit_instantiation", where,
                "method " + class_name + "::" + method + " is not declared in " + header,
            ))
        else:
            findings.append(Finding(
                INFO, "explicit_instantiation", where,
                "declaration confirmed in " + header,
            ))


def load_export_baseline(root: Path) -> dict[str, set[str]]:
    path = root / "tests" / "abi" / "export_baseline.json"
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return {}
    result: dict[str, set[str]] = {}
    for module, names in data.items():
        if isinstance(names, list):
            result[module] = set(str(name) for name in names)
    # G2 新增的 extern "C" 函数登记在 __g2_delta__.added_extern_c（尚未并入
    # 各模块基线数组），审计时同样视为已登记，避免对 E4/E8 已落地的符号误报。
    delta = data.get("__g2_delta__", {})
    if isinstance(delta, dict):
        added = delta.get("added_extern_c", {})
        if isinstance(added, dict):
            for module, names in added.items():
                if isinstance(names, list):
                    result.setdefault(module, set()).update(str(n) for n in names)
    return result


def find_export_definitions(root: Path, name: str) -> list[str]:
    pattern = re.compile(r"\b" + re.escape(name) + r"\s*\([^;{}]*\)\s*\{", re.DOTALL)
    hits = []
    for dirpath, dirnames, filenames in os.walk(str(root / "src")):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIR_NAMES]
        for filename in filenames:
            if not filename.lower().endswith(COMPILE_SOURCE_SUFFIXES):
                continue
            full = Path(dirpath) / filename
            try:
                text = full.read_text(encoding="utf-8-sig", errors="replace")
            except OSError:
                continue
            if pattern.search(text):
                hits.append(full.relative_to(root).as_posix())
    return hits


def check_new_c_exports(
    root: Path, files: list[Path], findings: list[Finding],
) -> None:
    baseline = load_export_baseline(root)
    baseline_all = set().union(*baseline.values()) if baseline else set()
    checked = 0
    for path in files:
        if not path.suffix.lower() in HEADER_SUFFIXES:
            continue
        text = path.read_text(encoding="utf-8-sig", errors="replace")
        rel = path.relative_to(root).as_posix()
        for match in EXPORT_FUNC_RE.finditer(text):
            name = match.group(1)
            checked += 1
            line_no = text.count("\n", 0, match.start()) + 1
            where = rel + ":" + str(line_no)
            definitions = find_export_definitions(root, name)
            if not definitions:
                findings.append(Finding(
                    BLOCKER, "c_export", where,
                    "exported C function " + name + " has no definition under src/",
                ))
            if name not in baseline_all:
                findings.append(Finding(
                    WARNING, "c_export", where,
                    "exported C function " + name + " is not in tests/abi/export_baseline.json",
                ))
    if checked == 0:
        findings.append(Finding(
            INFO, "c_export", "scripts/static_build_audit.py",
            "no new exported C function declaration found in changed headers",
        ))


def project_cmake_files(root: Path) -> list[Path]:
    files = []
    for base in (root, root / "src", root / "integration", root / "tests"):
        if not base.is_dir():
            continue
        for path in sorted(base.rglob("CMakeLists.txt")):
            rel = path.relative_to(root).as_posix()
            if rel.startswith("third/") or "build" in rel.split("/"):
                continue
            if path not in files:
                files.append(path)
    return files


def check_cmake_sources(root: Path, cmake_files: list[Path], findings: list[Finding]) -> None:
    literal_count = 0
    variable_count = 0
    for cmake in cmake_files:
        text = cmake.read_text(encoding="utf-8-sig", errors="replace")
        rel = cmake.relative_to(root).as_posix()
        for match in CMAKE_TARGET_RE.finditer(text):
            command = match.group(1).lower()
            args = match.group(2)
            tokens = re.findall(r"[^\s]+", args)
            for token in tokens[1:]:
                clean = token.strip().strip('"')
                if not clean.lower().endswith(COMPILE_SOURCE_SUFFIXES):
                    continue
                if "${" in clean or "$<" in clean:
                    variable_count += 1
                    continue
                if clean.upper() in CMAKE_KEYWORDS:
                    continue
                literal_count += 1
                target = (cmake.parent / clean).resolve()
                if not target.is_file():
                    line_no = text.count("\n", 0, match.start()) + 1
                    findings.append(Finding(
                        BLOCKER, "cmake_source_path", rel + ":" + str(line_no),
                        command + " references missing source file: " + clean,
                    ))
    findings.append(Finding(
        INFO, "cmake_source_path", "CMakeLists.txt",
        "checked {0} literal source path(s); {1} variable-based source argument(s) left to cmake -P".format(
            literal_count, variable_count
        ),
    ))


def cmake_stub_prefix(root: Path, target: Path, binary_dir: Path, msvc: bool) -> str:
    lines = ["# Generated by scripts/static_build_audit.py; syntax-only parse."]
    for command in CMAKE_STUB_COMMANDS:
        lines.append("function({0})\nendfunction()".format(command))
    rel = target.relative_to(root).as_posix()
    project_match = CMAKE_PROJECT_RE.search(
        target.read_text(encoding="utf-8-sig", errors="replace")
    )
    project_name = project_match.group(1) if project_match else target.parent.name
    lines.extend([
        'set(CMAKE_SOURCE_DIR "{0}")'.format(root.as_posix()),
        'set(CMAKE_BINARY_DIR "{0}")'.format(binary_dir.as_posix()),
        'set(CMAKE_CURRENT_SOURCE_DIR "{0}")'.format(target.parent.as_posix()),
        'set(CMAKE_CURRENT_LIST_DIR "{0}")'.format(target.parent.as_posix()),
        'set(CMAKE_CURRENT_LIST_FILE "{0}")'.format(target.as_posix()),
        'set(PROJECT_NAME "{0}")'.format(project_name),
        'set(PROJECT_SOURCE_DIR "{0}")'.format(root.as_posix()),
        'set(PCL_FOUND TRUE)',
        'set(OpenCV_FOUND TRUE)',
        'set(MSVC {0})'.format("TRUE" if msvc else "FALSE"),
        'set(CMAKE_COMMAND "cmake")',
        'include("{0}")'.format(target.as_posix()),
    ])
    return "\n".join(lines) + "\n"


def check_cmake_syntax(root: Path, cmake_files: list[Path], findings: list[Finding]) -> None:
    checked = 0
    with tempfile.TemporaryDirectory(prefix="alg_cmake_syntax_") as temp:
        temp_root = Path(temp)
        binary_dir = temp_root / "bin"
        binary_dir.mkdir()
        for cmake in cmake_files:
            rel = cmake.relative_to(root).as_posix()
            for msvc in (False, True):
                mode = "MSVC" if msvc else "non-MSVC"
                wrapper = temp_root / ("wrapper_" + str(checked) + ".cmake")
                wrapper.write_text(
                    cmake_stub_prefix(root, cmake, binary_dir, msvc), encoding="utf-8"
                )
                try:
                    proc = subprocess.run(
                        ["cmake", "-P", wrapper.as_posix()], cwd=str(root),
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        text=True, encoding="utf-8", errors="replace", timeout=60,
                    )
                    output = proc.stdout.strip()
                    failed = proc.returncode != 0 or "CMake Error" in output
                except (OSError, subprocess.SubprocessError) as exc:
                    output = str(exc)
                    failed = True
                checked += 1
                if failed:
                    findings.append(Finding(
                        WARNING, "cmake_syntax", rel + " [" + mode + "]",
                        "cmake -P parse failed: " + output[:600].replace("\n", " | "),
                    ))
    findings.append(Finding(
        INFO, "cmake_syntax", "CMakeLists.txt",
        "cmake -P syntax parse completed for {0} file/mode combinations".format(checked),
    ))


def print_include_details(include_details: dict[str, list[tuple[str, str, str]]]) -> None:
    print("\n=== include resolution details ===")
    for rel in sorted(include_details):
        entries = include_details[rel]
        print("\n" + rel + " (" + str(len(entries)) + " includes)")
        for name, category, resolution in entries:
            print("  " + category + " | " + name + " | " + resolution)


def report(findings: list[Finding]) -> None:
    findings.sort(key=lambda item: (SEVERITY_ORDER[item.severity], item.check, item.location))
    print("=== static_build_audit findings ===")
    for severity in (BLOCKER, WARNING, INFO):
        group = [item for item in findings if item.severity == severity]
        print("\n--- {0}: {1} ---".format(severity, len(group)))
        for item in group:
            print(item.as_line())
    counts = {level: sum(1 for item in findings if item.severity == level)
              for level in (BLOCKER, WARNING, INFO)}
    print("\nSummary: {0} BLOCKER, {1} WARNING, {2} INFO".format(
        counts[BLOCKER], counts[WARNING], counts[INFO]
    ))


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Static build audit for C/C++ sources and CMake files."
    )
    parser.add_argument(
        "project_root", nargs="?", default=None,
        help="project root (default: parent directory of this script)",
    )
    parser.add_argument(
        "--base", default="HEAD~1",
        help="git revision used as the baseline for changed and BOM checks (default: HEAD~1)",
    )
    args = parser.parse_args()
    root = Path(args.project_root).resolve() if args.project_root else Path(__file__).resolve().parent.parent

    findings: list[Finding] = []
    files = changed_source_files(root, args.base)
    findings.append(Finding(
        INFO, "scope", "scripts/static_build_audit.py",
        "changed C/C++ files vs {0}: {1}".format(args.base, len(files)),
    ))

    header_index = build_header_index(root)
    include_details: dict[str, list[tuple[str, str, str]]] = {}

    for path in files:
        rel = path.relative_to(root).as_posix()
        raw = path.read_bytes()
        text, has_replacement, strict_ok = decode_utf8(raw)
        old = baseline_bytes(root, args.base, path)
        check_first_line(path, text, findings, rel)
        check_bom(path, old, findings, rel)
        check_mojibake(path, text, strict_ok, findings, rel)
        include_details[rel] = check_includes(path, text, root, header_index, findings, rel)
        if path.suffix.lower() in COMPILE_SOURCE_SUFFIXES:
            check_explicit_instantiations(root, path, text, header_index, findings, rel)

    check_new_c_exports(root, files, findings)
    cmake_files = project_cmake_files(root)
    check_cmake_sources(root, cmake_files, findings)
    check_cmake_syntax(root, cmake_files, findings)

    report(findings)
    print_include_details(include_details)
    # BLOCKER 与 WARNING 都阻塞 CI：乱码与 BOM 不一致会破坏源码编码契约，
    # 若退出码仍为 0，CI 依赖退出码判定时会漏过这两类问题（注入测试 A-2/A-3 证实）。
    return 1 if any(item.severity in (BLOCKER, WARNING) for item in findings) else 0


if __name__ == "__main__":
    sys.exit(main())
