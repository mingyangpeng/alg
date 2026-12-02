#!/usr/bin/env python3
"""全库 UTF-8 编码守卫：检查自有文件无 BOM 且为合法 UTF-8。

用法:
    python scripts/check_utf8_no_bom.py [--root <仓库根>]

--root 缺省为脚本所在目录的上一级（即仓库根）。
退出码: 0 = 无问题, 1 = 存在 BLOCKER。
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

# 受检的扩展名（.gitattributes / .gitignore 按文件名后缀同样可匹配）。
SUFFIXES = (
    ".cpp", ".h", ".hpp", ".c", ".cc", ".txt", ".md", ".py",
    ".cmake", ".cmd", ".bat", ".json", ".gitattributes", ".gitignore",
)
# 无扩展名的配置文件按文件名匹配（endswith 对上述后缀同样生效）。
CONFIG_NAMES = (".editorconfig",)

# 跳过的目录：第三方、版本库、构建产物、输出、工具缓存。
SKIP_DIR_NAMES = {".git", "third", "output", ".workbuddy", "__pycache__"}
# build* 形式的目录一律跳过（build、build_gdt、build_pm 等）。
SKIP_DIR_PREFIXES = ("build",)

UTF8_BOM = b"\xef\xbb\xbf"
UTF16_LE_BOM = b"\xff\xfe"
UTF16_BE_BOM = b"\xfe\xff"


def is_skipped_dir(name: str) -> bool:
    """判断目录是否应跳过。"""
    return name in SKIP_DIR_NAMES or name.startswith(SKIP_DIR_PREFIXES)


def collect_files(root: Path) -> list[Path]:
    """收集仓库内所有受检的自有文件。"""
    files: list[Path] = []
    for dirpath, dirnames, filenames in os.walk(str(root)):
        # 原地裁剪，避免 os.walk 深入被跳过的目录。
        dirnames[:] = [d for d in dirnames if not is_skipped_dir(d)]
        for filename in filenames:
            low = filename.lower()
            if low.endswith(SUFFIXES) or low in CONFIG_NAMES:
                files.append(Path(dirpath) / filename)
    return sorted(files)


def check_file(path: Path, root: Path) -> tuple[bool, bool]:
    """检查单个文件，返回 (有 BOM, 非合法 UTF-8)。"""
    raw = path.read_bytes()
    has_bom = (
        raw.startswith(UTF8_BOM)
        or raw.startswith(UTF16_LE_BOM)
        or raw.startswith(UTF16_BE_BOM)
    )
    try:
        raw.decode("utf-8")
        bad_utf8 = False
    except UnicodeDecodeError:
        bad_utf8 = True
    return has_bom, bad_utf8


def main() -> int:
    # 保证中文输出在任何控制台代码页下都写为 UTF-8（python -I 会忽略环境变量）。
    sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(
        description="检查仓库自有文件无 BOM 且为合法 UTF-8。"
    )
    parser.add_argument(
        "--root", default=None,
        help="仓库根目录（缺省为脚本所在目录的上一级）",
    )
    args = parser.parse_args()
    root = Path(args.root).resolve() if args.root else Path(__file__).resolve().parent.parent

    scanned = 0
    bom_count = 0
    bad_count = 0
    blockers: list[str] = []

    for path in collect_files(root):
        scanned += 1
        rel = path.relative_to(root).as_posix()
        has_bom, bad_utf8 = check_file(path, root)
        if has_bom:
            bom_count += 1
            blockers.append("[BLOCKER] " + rel + " 含 BOM")
        if bad_utf8:
            bad_count += 1
            blockers.append("[BLOCKER] " + rel + " 非合法 UTF-8")

    print("=== UTF-8 无 BOM 检查 ===")
    print("--- 扫描统计 ---")
    print("扫描文件数: {0}".format(scanned))
    print("含 BOM 数: {0}".format(bom_count))
    print("非法 UTF-8 数: {0}".format(bad_count))
    print("\n--- BLOCKER: {0} ---".format(len(blockers)))
    for line in blockers:
        print(line)
    print("\nSummary: {0} BLOCKER".format(len(blockers)))

    return 1 if blockers else 0


if __name__ == "__main__":
    sys.exit(main())
