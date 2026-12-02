#!/usr/bin/env python3
"""Static check for the G4 "PCL is required" contract (docs/架构设计.md:45).

Usage:
    python scripts/check_cmake_pcl_required.py [PROJECT_ROOT]

PROJECT_ROOT defaults to the parent directory of this script.
Exit code: 0 when every check passes, 1 when any check fails.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

IF_RE = re.compile(r"^\s*if\s*\(", re.IGNORECASE)
ELSEIF_RE = re.compile(r"^\s*elseif\s*\(", re.IGNORECASE)
ENDIF_RE = re.compile(r"^\s*endif\s*\(", re.IGNORECASE)
NOT_PCL_RE = re.compile(r"^\s*if\s*\(\s*NOT\s+PCL_FOUND\b", re.IGNORECASE)
PCL_FOUND_RE = re.compile(r"\bPCL_FOUND\b", re.IGNORECASE)
FIND_PCL_REQUIRED_RE = re.compile(r"find_package\s*\(\s*PCL\s+REQUIRED\b", re.IGNORECASE)
FATAL_ERROR_RE = re.compile(r"\bmessage\s*\(\s*FATAL_ERROR\b", re.IGNORECASE)


def strip_comment(line: str) -> str:
    """Remove a CMake line comment; bracket arguments are not used in the scanned trees."""
    pos = line.find("#")
    return line if pos < 0 else line[:pos]


def parse_pcl_ifs(path: Path):
    """Return (violations, fatal_guards) for one CMakeLists.txt.

    violations: list of (line_no, reason)
    fatal_guards: list of line_no of if(NOT PCL_FOUND) blocks containing FATAL_ERROR
    """
    violations = []
    fatal_guards = []
    stack = []

    for lineno, raw in enumerate(path.read_text(encoding="utf-8-sig").splitlines(), 1):
        line = strip_comment(raw)

        if IF_RE.match(line) or ELSEIF_RE.match(line):
            is_not_guard = bool(NOT_PCL_RE.match(line))
            is_pcl = bool(PCL_FOUND_RE.search(line))
            frame = {"line": lineno, "not_guard": is_not_guard, "fatal": False}
            if ELSEIF_RE.match(line):
                if stack:
                    stack[-1] = frame
            else:
                stack.append(frame)
            if is_pcl and not is_not_guard:
                violations.append((lineno, "if/elseif with PCL_FOUND downgrade branch"))
            continue

        if FATAL_ERROR_RE.search(line):
            for frame in stack:
                if frame["not_guard"]:
                    frame["fatal"] = True

        if ENDIF_RE.match(line) and stack:
            frame = stack.pop()
            if frame["not_guard"]:
                if frame["fatal"]:
                    fatal_guards.append(frame["line"])
                else:
                    violations.append(
                        (frame["line"], "if(NOT PCL_FOUND) without FATAL_ERROR")
                    )

    for frame in stack:
        if frame["not_guard"] and not frame["fatal"]:
            violations.append((frame["line"], "unterminated if(NOT PCL_FOUND) without FATAL_ERROR"))

    return violations, fatal_guards


def cmake_files(root: Path):
    """Yield every built CMakeLists.txt under src/.

    integration/comui/ was removed; node declarations now live as @comui-node
    annotations in the public api.h headers. src/ShapelyAlg/ is excluded:
    src/CMakeLists.txt keeps the source tree but no longer calls
    add_subdirectory for it.
    """
    legacy = (root / "src" / "ShapelyAlg").resolve()
    for base in (root / "src",):
        if base.is_dir():
            for path in sorted(base.rglob("CMakeLists.txt")):
                if legacy in path.resolve().parents:
                    continue
                yield path


def main() -> int:
    root = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent
    results = []

    top_cmake = root / "src" / "CMakeLists.txt"
    top_ok = top_cmake.is_file() and bool(
        FIND_PCL_REQUIRED_RE.search(top_cmake.read_text(encoding="utf-8-sig"))
    )
    results.append(
        (top_ok, "top-level find_package(PCL REQUIRED ...)",
         str(top_cmake.relative_to(root)) if top_cmake.is_file() else "missing")
    )

    guard_cmake = root / "src" / "Shapely3DCore" / "CMakeLists.txt"
    guard_ok = False
    guard_detail = "missing"
    if guard_cmake.is_file():
        _, guards = parse_pcl_ifs(guard_cmake)
        guard_ok = bool(guards)
        guard_detail = "{}:{}".format(
            guard_cmake.relative_to(root).as_posix(), guards[0]
        ) if guards else guard_cmake.relative_to(root).as_posix()
    results.append((guard_ok, "Shapely3DCore FATAL_ERROR guard", guard_detail))

    violation_count = 0
    scanned = 0
    for path in cmake_files(root):
        if not path.is_file():
            continue
        scanned += 1
        violations, _ = parse_pcl_ifs(path)
        rel = path.relative_to(root).as_posix()
        if violations:
            for lineno, reason in violations:
                violation_count += 1
                results.append((False, "PCL_FOUND downgrade branch", "{}:{} {}".format(rel, lineno, reason)))
        else:
            results.append((True, "no PCL_FOUND downgrade branch", rel))

    results.append(
        (True, "CMakeLists.txt files scanned", "{} (src/)".format(scanned))
    )

    for ok, label, detail in results:
        status = "PASS" if ok else "FAIL"
        print("[{}] {}: {}".format(status, label, detail))

    failed = sum(1 for ok, _, _ in results if not ok)
    print("\nSummary: {} PASS, {} FAIL, {} downgrade branches".format(
        len(results) - failed, failed, violation_count
    ))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
