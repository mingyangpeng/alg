# -*- coding: utf-8 -*-
"""AlgoMeta 公共工具：结果对象、文本解析、dumpbin 探测、CMake 与 git 辅助。"""

import json
import os
import re
import shutil
import subprocess
from pathlib import Path

from config import NODE_DIR, ROOT


class Result:
    """单条校验的结果。status 取 PASS / SKIP / FAIL / WARN。"""

    def __init__(self, check_id, summary):
        self.id = check_id
        self.status = "PASS"
        self.summary = summary
        self.issues = []
        self.notes = []

    def skip(self, reason):
        self.status = "SKIP"
        self.summary = reason
        return self

    def warn(self, issue, summary=None):
        if self.status != "FAIL":
            self.status = "WARN"
        if summary:
            self.summary = summary
        self.issues.append(issue)
        return self

    def fail(self, issue, summary=None):
        self.status = "FAIL"
        if summary:
            self.summary = summary
        self.issues.append(issue)
        return self

    def note(self, text):
        self.notes.append(text)
        return self


def rel(path):
    """返回仓库相对路径，统一使用正斜杠。"""
    p = Path(path)
    try:
        return p.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        return p.as_posix()


def read_text(path):
    return Path(path).read_text(encoding="utf-8", errors="replace")


def read_lines(path):
    return read_text(path).splitlines()


def find_line(lines, needle, start=0):
    """返回 1-based 行号；needle 为 str 时做子串匹配，否则为已编译正则。"""
    for index in range(start, len(lines)):
        if hasattr(needle, "search"):
            if needle.search(lines[index]):
                return index + 1
        elif needle in lines[index]:
            return index + 1
    return 0


def mask_code(text):
    """将 C/C++ 注释与字符串字面量替换为空格，保留换行与字符位置。"""
    chars = list(text)
    i = 0
    n = len(chars)
    while i < n:
        c = chars[i]
        if c == "/" and i + 1 < n and chars[i + 1] == "/":
            while i < n and chars[i] != "\n":
                chars[i] = " "
                i += 1
        elif c == "/" and i + 1 < n and chars[i + 1] == "*":
            chars[i] = chars[i + 1] = " "
            i += 2
            while i < n:
                if chars[i] == "*" and i + 1 < n and chars[i + 1] == "/":
                    chars[i] = chars[i + 1] = " "
                    i += 2
                    break
                if chars[i] != "\n":
                    chars[i] = " "
                i += 1
        elif c in ('"', "'"):
            quote = c
            chars[i] = " "
            i += 1
            while i < n:
                if chars[i] == "\\":
                    chars[i] = " "
                    if i + 1 < n and chars[i + 1] != "\n":
                        chars[i + 1] = " "
                    i += 2
                    continue
                if chars[i] == quote:
                    chars[i] = " "
                    i += 1
                    break
                if chars[i] != "\n":
                    chars[i] = " "
                i += 1
        else:
            i += 1
    return "".join(chars)


def node_jsons():
    # node.json 已删除：节点声明唯一事实源是各模块对外 api.h 的 @comui-node
    # 标注；节点数量/前缀核对脚本已随测试清理移除。
    # 返回空列表让 M1/M5 显式 SKIP，避免对已删除文件做陈旧检查。
    return []


def load_node(path):
    with Path(path).open(encoding="utf-8") as handle:
        return json.load(handle)


def find_dumpbin():
    """按 PATH、vswhere、常见 VS 安装路径的顺序查找 dumpbin.exe。"""
    found = shutil.which("dumpbin")
    if found:
        return Path(found)

    candidates = []
    program_files = os.environ.get("ProgramFiles(x86)") or os.environ.get("ProgramFiles")
    if program_files:
        candidates.append(Path(program_files) / "Microsoft Visual Studio" / "Installer" / "vswhere.exe")
    for vswhere in candidates:
        if not vswhere.is_file():
            continue
        try:
            proc = subprocess.run(
                [str(vswhere), "-latest", "-products", "*",
                 "-requires", "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
                 "-property", "installationPath"],
                capture_output=True, text=True, timeout=15,
            )
        except (OSError, subprocess.SubprocessError):
            continue
        install = proc.stdout.strip().splitlines()
        if proc.returncode == 0 and install:
            tools = Path(install[0]) / "VC" / "Tools" / "MSVC"
            for exe in tools.glob("*/bin/Hostx64/x64/dumpbin.exe"):
                return exe
    return None


def run_dumpbin(dumpbin, flag, dll_path):
    """返回 dumpbin 输出；执行失败返回 None，不抛异常。"""
    try:
        proc = subprocess.run(
            [str(dumpbin), flag, str(dll_path)],
            capture_output=True, text=True, errors="replace", timeout=60,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if proc.returncode != 0:
        return None
    return proc.stdout


def parse_exports(output):
    """解析 dumpbin /exports 文本，返回导出符号名集合。"""
    names = set()
    for line in (output or "").splitlines():
        stripped = line.strip()
        if not stripped or not stripped[0].isdigit():
            continue
        parts = stripped.split()
        if len(parts) < 3:
            continue
        name = parts[-1]
        if name in ("[NEXT]",) or name.startswith("ordinal"):
            continue
        names.add(name)
    return names


def parse_dependents(output):
    """解析 dumpbin /dependents 文本，返回小写 DLL 文件名集合。"""
    result = set()
    for line in (output or "").splitlines():
        token = line.strip().split()[0] if line.strip() else ""
        if token.lower().endswith(".dll"):
            result.add(token.lower())
    return result


def strip_cmake_comment(line):
    in_quote = False
    for index, char in enumerate(line):
        if char == '"':
            in_quote = not in_quote
        elif char == "#" and not in_quote:
            return line[:index]
    return line


def iter_cmake_calls(text, command):
    """解析 CMake 命令调用，返回 (1-based 行号, 参数文本)。"""
    calls = []
    position = 0
    while True:
        start = text.find(command, position)
        if start < 0:
            break
        line_start = text.rfind("\n", 0, start) + 1
        if "#" in text[line_start:start]:
            position = start + len(command)
            continue
        open_at = text.find("(", start)
        if open_at < 0:
            break
        depth = 0
        end = open_at
        in_quote = False
        while end < len(text):
            char = text[end]
            if char == '"':
                in_quote = not in_quote
            elif not in_quote and char == "(":
                depth += 1
            elif not in_quote and char == ")":
                depth -= 1
                if depth == 0:
                    break
            end += 1
        if end >= len(text):
            break
        args = "".join(
            strip_cmake_comment(line) + "\n"
            for line in text[open_at + 1:end].splitlines()
        )
        line_no = text.count("\n", 0, start) + 1
        calls.append((line_no, args))
        position = end + 1
    return calls


def split_cmake_args(args):
    """将 CMake 参数文本切成 token；忽略 ${...} 的变量展开内容保留原样。"""
    tokens = []
    current = ""
    in_quote = False
    for char in args:
        if char == '"':
            in_quote = not in_quote
            continue
        if char.isspace() and not in_quote:
            if current:
                tokens.append(current)
                current = ""
            continue
        current += char
    if current:
        tokens.append(current)
    return tokens


def cmake_project_name(text):
    for match in re.finditer(r"\bproject\s*\(\s*([A-Za-z0-9_]+)", text):
        return match.group(1)
    return ""


def git(args):
    """执行 git 只读命令；失败返回 None。"""
    try:
        proc = subprocess.run(
            ["git"] + list(args), cwd=str(ROOT),
            capture_output=True, text=True, errors="replace", timeout=30,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if proc.returncode != 0:
        return None
    return proc.stdout
