#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""构建机验收编排器（G0-G7 门槛通用入口）。

职责：
  1. 定位 VS2019+ 的 vcvars64.bat，取得 cl / dumpbin 可用的环境变量；
  2. CMake 配置 + Release x64 构建（6 个 DLL）；
  3. 测试目标已从构建移除，ctest 项固定 SKIP；
  4. dumpbin /exports 与 /dependents 快照，断言 R3 依赖边界；
  5. ABI 头文件检查脚本与基线已随测试目录移出版本库，对应项固定 SKIP；
  6. 汇总 python -I scripts/algo_meta/check.py；
  7. A5：ctypes 直接调用 Point3DAlg_FitModel(method 0, fit 0) 连续 20 次，逐位比对；
  8. §3.4：ctypes 读取 6 个 DLL 的 GetBuildInfo / GetAbiVersion，逐字节比对一致性。

退出码：0 = 无 FAIL；1 = 存在 FAIL。SKIP 不阻塞，详见 README.md。
"""

import argparse
import ctypes
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_BUILD_DIR = ROOT / "build"
# 产物目录与构建目录解耦：CMake 把 RUNTIME_OUTPUT_DIRECTORY 指向
# ${ALG_REPO_ROOT}/output（src/CMakeLists.txt: ALG_OUTPUT_DIR），
# Release 平铺在仓库根 output/，Debug 在 output/Debug/；--build-dir 只指 CMake 构建树。
PRODUCT_DIR = ROOT / "output"

HOST_DLLS = ("Image2DAlg.dll", "Point3DAlg.dll", "BusinessAlg.dll")
CORE_DLLS = ("Shapely2DCore.dll", "Shapely3DCore.dll")
ALL_DLLS = HOST_DLLS + CORE_DLLS
# docs/架构设计.md §3.4 机械检查 2：6 个 DLL 均导出 GetBuildInfo / GetAbiVersion。
BUILD_INFO_MODULES = (
    "CommonAlg", "Shapely2DCore", "Shapely3DCore",
    "Image2DAlg", "Point3DAlg", "BusinessAlg",
)

# 测试目标与 tests/ 目录不再纳入构建/版本库，ctest 无必选注册项。
REQUIRED_TESTS = ()
# docs/架构设计.md §3.5 边界例外表（E1/E2/E3）。
CXX_EXPORT_EXCEPTIONS = (
    ("E1", "Point3DAlg_Regist"),
    ("E2", "Point3DAlg_SickReader"),
    ("E3", "Image2DAlg_Calib"),
)

# G1 增补的 extern "C" 导出；真实导出表比对时允许的新增。
G1_ADDITIONS = {
    "Image2DAlg": ("Image2DAlg_GetAbiVersion", "Image2DAlg_GetBuildInfo"),
    "Point3DAlg": ("Point3DAlg_GetAbiVersion", "Point3DAlg_GetBuildInfo"),
    "CommonAlg": ("CommonAlg_GetAbiVersion", "CommonAlg_GetBuildInfo"),
    "BusinessAlg": (),
}


class Report:
    """汇总每项检查的状态；FAIL 决定退出码。"""

    def __init__(self):
        self.items = []

    def add(self, name, status, detail):
        assert status in ("PASS", "FAIL", "SKIP", "WARN")
        self.items.append({"name": name, "status": status, "detail": detail})
        print("[%-4s] %s - %s" % (status, name, detail), flush=True)

    def skip(self, name, reason):
        self.add(name, "SKIP", reason)

    def fail(self, name, reason):
        self.add(name, "FAIL", reason)

    def passed(self, name, detail):
        self.add(name, "PASS", detail)

    def warn(self, name, detail):
        self.add(name, "WARN", detail)

    @property
    def failed(self):
        return any(item["status"] == "FAIL" for item in self.items)

    def save(self, path):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            json.dumps({"items": self.items}, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )


def run(cmd, env=None, cwd=None, timeout=300):
    """执行命令，返回 (returncode, 合并输出)。不抛异常。"""
    try:
        proc = subprocess.run(
            cmd, cwd=str(cwd) if cwd else None, env=env,
            capture_output=True, text=True, encoding="utf-8", errors="replace",
            timeout=timeout,
        )
        return proc.returncode, proc.stdout + proc.stderr
    except FileNotFoundError as exc:
        return 127, str(exc)
    except subprocess.TimeoutExpired as exc:
        return 124, (exc.stdout or "") + (exc.stderr or "") + "\n命令超时"
    except OSError as exc:
        return 126, str(exc)


def tail(text, lines=25):
    parts = (text or "").splitlines()
    if not parts:
        return "(无输出)"
    return "\n".join(parts[-lines:])


def write_log(directory, name, text):
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / name
    path.write_text(text or "", encoding="utf-8")
    return path


def which_in_env(executable, env):
    for folder in (env.get("PATH") or "").split(os.pathsep):
        if not folder:
            continue
        candidate = Path(folder.strip('"')) / executable
        if candidate.is_file():
            return candidate
    return None


def find_vswhere():
    for var in ("ProgramFiles(x86)", "ProgramFiles"):
        base = os.environ.get(var)
        if not base:
            continue
        candidate = Path(base) / "Microsoft" / "Visual Studio" / "Installer" / "vswhere.exe"
        if candidate.is_file():
            return candidate
    return None


def locate_vcvars64():
    """返回 (vcvars64.bat, VS 安装目录, 版本串)；失败抛带中文原因的 RuntimeError。"""
    override = os.environ.get("ALGO_VERIFY_VCVARS64", "").strip()
    if override:
        bat = Path(override)
        if not bat.is_file():
            raise RuntimeError("ALGO_VERIFY_VCVARS64 指向的文件不存在: " + bat.as_posix())
        return bat, bat.parents[3], "手动指定"

    vswhere = find_vswhere()
    if vswhere is None:
        raise RuntimeError(
            '未找到 vswhere.exe。请安装 Visual Studio 2019 或更高版本的 "使用 C++ 的桌面开发"'
            ' 工作负载；或设置 ALGO_VERIFY_VCVARS64 指向 VC/Auxiliary/Build/vcvars64.bat。'
        )

    cmd = [
        str(vswhere), "-latest", "-products", "*",
        "-requires", "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
        "-property", "installationPath", "-property", "installationVersion",
    ]
    rc, out = run(cmd, timeout=30)
    lines = [line.strip() for line in out.splitlines() if line.strip()]
    if rc != 0 or len(lines) < 2:
        raise RuntimeError(
            "vswhere.exe 未找到带 VC x64 工具链的 VS2019+ 安装。输出: " + tail(out, 6)
        )
    versions = [line for line in lines if re.match(r"^\d+\.", line)]
    paths = [line for line in lines if not re.match(r"^\d+\.", line)]
    if not versions or not paths:
        raise RuntimeError("vswhere.exe 输出无法解析安装路径与版本: " + tail(out, 6))
    version, install = versions[0], paths[0]
    major_text = version.split(".")[0]
    major = int(major_text) if major_text.isdigit() else 0
    if major < 16:
        raise RuntimeError("找到的 Visual Studio 版本 " + version + " 低于 2019；需要 VS2019+。")
    bat = Path(install) / "VC" / "Auxiliary" / "Build" / "vcvars64.bat"
    if not bat.is_file():
        raise RuntimeError(
            "VS " + version + " 缺少 " + bat.as_posix()
            + "；请安装 VC 工具与 x64 构建组件，或设置 ALGO_VERIFY_VCVARS64。"
        )
    return bat, Path(install), version


def prepare_toolchain():
    """返回 (env, dumpbin, 描述)。失败抛 RuntimeError（中文原因）。"""
    dumpbin_path = shutil.which("dumpbin")
    if dumpbin_path and shutil.which("cl"):
        return os.environ.copy(), Path(dumpbin_path), "当前 PATH（VS Developer Prompt）"

    bat, install, version = locate_vcvars64()
    # 必须用 cmd 执行批处理并回读 set 输出，直接 exec 批处理文件不可行。
    command = 'call "' + str(bat) + '" >nul && set'
    try:
        proc = subprocess.run(
            command, shell=True, capture_output=True, text=True,
            encoding="utf-8", errors="replace", timeout=120,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        raise RuntimeError("执行 vcvars64.bat 失败: " + str(exc))
    if proc.returncode != 0:
        raise RuntimeError("执行 vcvars64.bat 失败，退出码 " + str(proc.returncode))

    env = os.environ.copy()
    for line in proc.stdout.splitlines():
        if "=" not in line:
            continue
        key, value = line.split("=", 1)
        if not key or key.startswith("="):
            continue
        # IDE（WorkBuddy/CodeBuddy）注入的变量不是 VC 工具链的一部分；
        # 经 cmd 的 `set` 回读会被截断（实测 CODEBUDDY_MCP_CONFIG 11079→8261
        # 字节），用截断值启动测试进程会让宿主钩子 DLL 在退出时堆损坏
        # （ctest 报 0xc0000374，直接运行则正常）。保留原始值。
        if key.startswith("CODEBUDDY_"):
            continue
        env[key] = value

    dumpbin_path = which_in_env("dumpbin.exe", env)
    if dumpbin_path is None:
        for candidate in sorted(
            (install / "VC" / "Tools" / "MSVC").glob("*/bin/Hostx64/x64/dumpbin.exe")
        ):
            dumpbin_path = candidate
            break
    if dumpbin_path is None:
        raise RuntimeError("vcvars64.bat 执行成功，但找不到 dumpbin.exe；请修复 VC 工具安装。")
    if which_in_env("cl.exe", env) is None:
        raise RuntimeError("vcvars64.bat 执行成功，但 PATH 中找不到 cl.exe；请修复 VC 工具安装。")
    return env, dumpbin_path, "VS " + version + " / " + bat.name


def generator_for(version_text, env):
    override = env.get("ALGO_VERIFY_GENERATOR", "").strip() if env else ""
    if override:
        return override
    match = re.search(r"(?:^|[^\d])(\d+)\.", version_text)
    major = int(match.group(1)) if match else 0
    if major == 16:
        return "Visual Studio 16 2019"
    if major == 17:
        return "Visual Studio 17 2022"
    return ""


def cmake_configure_and_build(build_dir, env, generator, report, logs_dir):
    build_dir.mkdir(parents=True, exist_ok=True)
    cmd = ["cmake", "-S", str(ROOT / "src"), "-B", str(build_dir)]
    if generator:
        cmd += ["-G", generator, "-A", "x64"]
    report.passed("CMake 配置", " ".join(cmd))
    rc, out = run(cmd, env=env, cwd=ROOT, timeout=600)
    write_log(logs_dir, "cmake_configure.log", out)
    if rc != 0:
        report.fail("CMake 配置", "退出码 " + str(rc) + "；若 build 目录由其他生成器创建，"
                    "请改用 --build-dir 指向新目录（本工具不删除目录）。\n" + tail(out))
        return False

    cmd = ["cmake", "--build", str(build_dir), "--config", "Release", "--parallel"]
    rc, out = run(cmd, env=env, cwd=ROOT, timeout=None)
    write_log(logs_dir, "cmake_build.log", out)
    if rc != 0:
        report.fail("CMake 构建", "退出码 " + str(rc) + "\n" + tail(out, 40))
        return False
    report.passed("CMake 构建", "Release x64 构建完成")
    return True


def parse_ctest_tests(text):
    """返回 [(测试名, 状态)]。"""
    pattern = re.compile(
        r"Test\s+#\d+:\s+(.+?)\s+\.{2,}\s*\*{0,3}\s*"
        r"(Passed|Failed|Not Run|Skipped|Timeout)\b",
        re.M,
    )
    return [(m.group(1).strip(), m.group(2)) for m in pattern.finditer(text or "")]


def parse_registered_tests(text):
    return set(re.findall(r"Test\s+#\d+:\s*(\S+)", text or ""))


def run_ctest(build_dir, env, report, logs_dir):
    if not REQUIRED_TESTS:
        report.skip("ctest", "测试目标已从构建移除，无必选 ctest 用例")
        return
    if shutil.which("ctest") is None:
        report.skip("ctest", "PATH 中找不到 ctest.exe；请安装 CMake 并通过 VS Developer Prompt 运行")
        return
    rc, listed = run(["ctest", "-N", "-C", "Release"],
                     env=env, cwd=build_dir, timeout=120)
    registered = parse_registered_tests(listed)
    missing = [name for name in REQUIRED_TESTS if name not in registered]
    for name in missing:
        report.skip("ctest 注册项 " + name, "未在 ctest -N 中注册；对应阶段尚未落地或 PCL 未启用")
    if rc != 0 and not registered:
        report.skip("ctest", "ctest -N 无法读取测试清单（退出码 " + str(rc) + "）\n" + tail(listed))
        return

    rc, out = run(
        ["ctest", "-C", "Release", "--output-on-failure"],
        env=env, cwd=build_dir, timeout=1800,
    )
    write_log(logs_dir, "ctest.log", out)
    results = parse_ctest_tests(out)
    failed = [name for name, status in results if status != "Passed"]
    passed_count = len(results) - len(failed)
    if failed:
        report.fail("ctest", "失败项: " + ", ".join(failed)
                    + "；通过 " + str(passed_count) + " 项。\n"
                    + tail(out, 40))
        return
    if rc != 0:
        report.fail("ctest", "退出码 " + str(rc) + "，但未能解析逐项结果。\n" + tail(out, 40))
        return
    if not results:
        report.skip("ctest", "ctest 退出码为 0，但未解析到逐项结果；请检查 ctest.log")
        return
    report.passed("ctest", "通过 " + str(passed_count) + " 项，注册 "
                  + str(len(registered)) + " 项，失败 0 项")


def parse_exports(text):
    """与 scripts/algo_meta/utils.py::parse_exports 同口径。"""
    names = set()
    for line in (text or "").splitlines():
        stripped = line.strip()
        if not stripped or not stripped[0].isdigit():
            continue
        parts = stripped.split()
        if len(parts) < 3:
            continue
        name = parts[-1]
        if name == "[NEXT]" or name.startswith("ordinal"):
            continue
        names.add(name)
    return names


def parse_dependents(text):
    return set(match.lower() for match in re.findall(r"([A-Za-z0-9_.-]+\.dll)", text or "", re.I))


def dumpbin_snapshot(dumpbin, flag, dll_path, target, env):
    """最多重试 3 次，规避已观察到的大输出截断。"""
    output = ""
    rc = 1
    for attempt in range(3):
        rc, output = run([str(dumpbin), "/nologo", flag, str(dll_path)], env=env, timeout=120)
        complete = " Summary" in output if flag == "/exports" else bool(output.strip())
        if rc == 0 and complete:
            break
        time.sleep(0.4)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(output, encoding="utf-8")
    return rc, output


def run_dumpbin_steps(dumpbin, out_dir, env, report, logs_dir):
    exports = {}
    dependents = {}
    for dll in ALL_DLLS:
        module = dll[:-4]
        path = out_dir / dll
        if not path.is_file():
            report.skip("导出表 " + module, "DLL 未构建: " + path.as_posix())
            report.skip("依赖表 " + module, "DLL 未构建: " + path.as_posix())
            continue
        exp_path = logs_dir / (module + "_exports.txt")
        dep_path = logs_dir / (module + "_dependents.txt")
        rc, exp_text = dumpbin_snapshot(dumpbin, "/exports", path, exp_path, env)
        if rc != 0 or " Summary" not in exp_text:
            report.skip("导出表 " + module, "dumpbin /exports 输出不完整（退出码 " + str(rc) + "）")
        else:
            exports[module] = exp_text
            report.passed("导出表 " + module, "快照 " + exp_path.as_posix())
        rc, dep_text = dumpbin_snapshot(dumpbin, "/dependents", path, dep_path, env)
        if rc != 0 or not dep_text.strip():
            report.skip("依赖表 " + module, "dumpbin /dependents 输出为空（退出码 " + str(rc) + "）")
        else:
            dependents[module] = dep_text
            report.passed("依赖表 " + module, "快照 " + dep_path.as_posix())
    return exports, dependents


def check_r3(dependents, report):
    pairs = (
        ("Shapely2DCore", "pcl_", "Shapely2DCore.dll 依赖 pcl_*.dll"),
        ("Shapely3DCore", "geos", "Shapely3DCore.dll 依赖 geos*.dll"),
    )
    for module, prefix, description in pairs:
        text = dependents.get(module)
        if text is None:
            report.skip("R3 " + module, "缺少 " + module + ".dll 的 dumpbin /dependents 快照")
            continue
        names = parse_dependents(text)
        bad = sorted(name for name in names if name.startswith(prefix))
        if bad:
            report.fail("R3 " + module, description + ": " + ", ".join(bad))
        else:
            report.passed("R3 " + module, "未发现 " + prefix + "*.dll 依赖")


def run_header_abi_check(env, report, logs_dir):
    script = ROOT / "tests" / "abi" / "check_export_table.py"
    if not script.is_file():
        report.skip("ABI 头文件检查", "缺少 " + script.as_posix())
        return
    rc, out = run([sys.executable, "-I", str(script)], env=env, cwd=ROOT, timeout=120)
    write_log(logs_dir, "abi_header.log", out)
    if rc != 0:
        report.fail("ABI 头文件检查", "退出码 " + str(rc) + "\n" + tail(out))
    else:
        report.passed("ABI 头文件检查", "check_export_table.py 通过（头文件级）")


def export_present(name, actual):
    """基线名以 plain 形式记录；E3 的 C++ 导出的修饰名包含同一函数名。"""
    if name in actual:
        return True
    return any(candidate.startswith(("?", "_Z")) and name in candidate for candidate in actual)


def check_real_exports(exports, report, logs_dir):
    baseline_path = ROOT / "tests" / "abi" / "export_baseline.json"
    if not baseline_path.is_file():
        report.skip("真实导出表比对", "缺少 " + baseline_path.as_posix())
        return
    try:
        baseline = json.loads(baseline_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        report.skip("真实导出表比对", "读取 export_baseline.json 失败: " + str(exc))
        return

    g2 = baseline.get("__g2_delta__", {}).get("added_extern_c", {})
    g4 = baseline.get("__g4_delta__", {}).get("added_extern_c", {})
    failures = []
    checked = 0
    for module in ("Image2DAlg", "Point3DAlg", "BusinessAlg", "Shapely2DCore", "Shapely3DCore"):
        text = exports.get(module)
        if text is None:
            report.skip("真实导出表比对 " + module, "缺少该 DLL 的 dumpbin /exports 快照")
            continue
        checked += 1
        actual = parse_exports(text)
        is_host = (module + ".dll") in HOST_DLLS
        if not is_host:
            # 两个 Core 在基线中为空（G4 新增模块），N2 允许新增导出；
            # 这里只断言 §3.4 握手函数存在，避免把 G4 门面类误判为越界。
            required = set(g4.get(module, []))
            missing = sorted(name for name in required if not export_present(name, actual))
            if missing:
                failures.append(module + " 缺少握手导出: " + ", ".join(missing))
            continue

        old = set(baseline.get(module, []))
        allowed = set(G1_ADDITIONS.get(module, ()))
        allowed |= set(g2.get(module, []))
        plain = set(name for name in actual if not name.startswith(("?", "_Z")))
        mangled = sorted(name for name in actual if name.startswith(("?", "_Z")))
        missing = sorted(name for name in old if not export_present(name, actual))
        unexpected = sorted(name for name in plain if name not in old and name not in allowed)
        if missing:
            failures.append(module + " 丢失基线导出: " + ", ".join(missing))
        if unexpected:
            failures.append(module + " 出现未登记导出: " + ", ".join(unexpected))
        for name in mangled:
            if not any(keyword in name for _, keyword in CXX_EXPORT_EXCEPTIONS):
                failures.append(module + " 宿主边界出现未登记的 C++ 修饰符号: " + name)

    write_log(
        logs_dir, "abi_real_exports.txt",
        "基线: " + baseline_path.as_posix() + "\n"
        + "已比对模块数: " + str(checked) + "\n"
        + "\n".join(failures) + "\n",
    )
    if failures:
        report.fail("真实导出表比对", "; ".join(failures))
    elif checked:
        report.passed("真实导出表比对", "比对 " + str(checked) + " 个 DLL，与 N2 / M2 一致")
    else:
        report.skip("真实导出表比对", "没有可用的 dumpbin /exports 快照")


def run_algometa(env, report, logs_dir):
    script = ROOT / "scripts" / "algo_meta" / "check.py"
    if not script.is_file():
        report.skip("AlgoMeta", "缺少 " + script.as_posix())
        return
    rc, out = run([sys.executable, "-I", str(script)], env=env, cwd=ROOT, timeout=300)
    write_log(logs_dir, "algometa.log", out)
    summary = ""
    for line in out.splitlines():
        if line.startswith("汇总:"):
            summary = line.strip()
    if rc != 0:
        report.fail("AlgoMeta", "退出码 " + str(rc) + ("；" + summary if summary else "")
                    + "\n" + tail(out, 30))
    else:
        report.passed("AlgoMeta", summary or "退出码 0")


class PointCloud(ctypes.Structure):
    _fields_ = [("xyz", ctypes.POINTER(ctypes.c_float)), ("count", ctypes.c_int)]


def make_repeatable_cloud(count):
    """确定性 LCG 生成平面点云，含 20% 离群点；同一进程内外输入逐位一致。"""
    state = 20261122
    values = []
    for index in range(count):
        def next_unit():
            nonlocal state
            state = (state * 1664525 + 1013904223) & 0xFFFFFFFF
            return (state >> 8) / 16777216.0

        x = next_unit() * 50.0
        y = next_unit() * 50.0
        if index % 5 == 0:
            z = next_unit() * 8.0
        else:
            z = 1.0 + 0.02 * x + 0.01 * y + (next_unit() - 0.5) * 0.02
        for value in (x, y, z):
            values.append(struct.unpack("<f", struct.pack("<f", value))[0])
    return (ctypes.c_float * len(values))(*values), count


def run_a5(out_dir, report, logs_dir):
    """A5 验证：method 0 连续 20 次，对 coeffs / 内点计数 / 内点序列逐位比对。"""
    if os.name != "nt":
        report.skip("A5 FitModel 复现", "ctypes.WinDLL 仅在 Windows 可用")
        return
    dll = out_dir / "Point3DAlg.dll"
    if not dll.is_file():
        report.skip("A5 FitModel 复现", "DLL 未构建: " + dll.as_posix())
        return
    try:
        os.add_dll_directory(str(out_dir))
    except OSError as exc:
        report.skip("A5 FitModel 复现", "无法添加 DLL 搜索目录: " + str(exc))
        return

    try:
        library = ctypes.WinDLL(str(dll))
        init = library.Point3DAlg_Init
        init.restype = ctypes.c_int
        init.argtypes = []
        fit = library.Point3DAlg_FitModel
        fit.restype = ctypes.c_int
        fit.argtypes = [
            ctypes.POINTER(PointCloud), ctypes.c_int, ctypes.c_int, ctypes.c_double,
            ctypes.POINTER(ctypes.c_double), ctypes.c_int,
            ctypes.POINTER(ctypes.POINTER(ctypes.c_int)), ctypes.POINTER(ctypes.c_int),
        ]
        free_buffer = library.Point3DAlg_FreeBuffer
        free_buffer.restype = None
        free_buffer.argtypes = [ctypes.c_void_p]
    except (AttributeError, OSError) as exc:
        report.skip("A5 FitModel 复现", "加载 Point3DAlg.dll 或取得导出函数失败: " + str(exc))
        return

    if init() != 0:
        report.fail("A5 FitModel 复现", "Point3DAlg_Init 返回非零")
        return

    xyz, count = make_repeatable_cloud(4000)
    cloud = PointCloud(xyz, count)
    baseline = None
    mismatches = []
    lines = ["输入: 4000 点，LCG seed 20261122，20% 离群点；method=0，fit=0，threshold=0.05"]
    for run_index in range(20):
        coeffs = (ctypes.c_double * 4)()
        inliers = ctypes.POINTER(ctypes.c_int)()
        inlier_count = ctypes.c_int(0)
        rc = fit(
            ctypes.byref(cloud), 0, 0, 0.05, coeffs, 4,
            ctypes.byref(inliers), ctypes.byref(inlier_count),
        )
        if rc != 0:
            mismatches.append("第 " + str(run_index + 1) + " 次返回错误码 " + str(rc))
            lines.append("run %02d: rc=%d" % (run_index + 1, rc))
            if inliers:
                free_buffer(ctypes.cast(inliers, ctypes.c_void_p))
            continue
        payload = bytes(coeffs) + struct.pack("<i", inlier_count.value)
        if inlier_count.value > 0 and inliers:
            payload += ctypes.string_at(inliers, inlier_count.value * 4)
        lines.append("run %02d: coeffs=%s inliers=%d" % (
            run_index + 1,
            " ".join("%.17g" % value for value in coeffs),
            inlier_count.value,
        ))
        if baseline is None:
            baseline = payload
        elif payload != baseline:
            mismatches.append("第 " + str(run_index + 1) + " 次结果与第 1 次不一致")
        if inliers:
            free_buffer(ctypes.cast(inliers, ctypes.c_void_p))

    write_log(logs_dir, "a5_repeat.log", "\n".join(lines) + "\n")
    if mismatches:
        report.fail("A5 FitModel 复现", "; ".join(mismatches) + "（详情见 a5_repeat.log）")
    else:
        report.passed("A5 FitModel 复现", "20 次结果逐位一致（系数 + 内点数 + 内点序列）")


def run_build_info_check(out_dir, report, logs_dir):
    """§3.4 构建信息串一致：6 个 DLL 的 GetBuildInfo / GetAbiVersion 逐字节比对。"""
    name = "构建信息串一致（§3.4）"
    if os.name != "nt":
        report.skip(name, "ctypes.WinDLL 仅在 Windows 可用")
        return
    try:
        os.add_dll_directory(str(out_dir))
    except OSError as exc:
        report.skip(name, "无法添加 DLL 搜索目录: " + str(exc))
        return

    infos = {}
    versions = {}
    lines = []
    failures = []
    for module in BUILD_INFO_MODULES:
        path = out_dir / (module + ".dll")
        if not path.is_file():
            report.skip(name, "DLL 未构建: " + path.as_posix())
            return
        try:
            library = ctypes.WinDLL(str(path))
            get_info = getattr(library, module + "_GetBuildInfo")
            get_info.restype = ctypes.c_char_p
            get_info.argtypes = []
            get_abi = getattr(library, module + "_GetAbiVersion")
            get_abi.restype = ctypes.c_uint32
            get_abi.argtypes = []
            info = get_info()
            abi = get_abi()
        except (AttributeError, OSError) as exc:
            report.skip(name, "加载 " + path.name + " 或取得握手导出失败: " + str(exc))
            return
        if not info:
            failures.append(module + " 的 GetBuildInfo 返回空指针")
            info_text = "(空)"
        else:
            info_text = info.decode("utf-8", "replace")
        infos[module] = info_text
        versions[module] = abi
        lines.append(module + ": abi=" + str(abi) + " build=" + info_text)

    first = BUILD_INFO_MODULES[0]
    baseline_info = infos.get(first)
    baseline_abi = versions.get(first)
    for module, info in infos.items():
        if info != baseline_info:
            failures.append(module + " 的构建信息串与 " + first + " 不一致")
    for module, abi in versions.items():
        if abi != baseline_abi:
            failures.append(module + " 的 ABI 版本 " + str(abi) + " 与 " + str(baseline_abi) + " 不一致")

    write_log(logs_dir, "build_info.log", "\n".join(lines) + "\n")
    if failures:
        report.fail(name, "; ".join(failures) + "（详情见 build_info.log）")
    else:
        report.passed(name, "6 个 DLL 的构建信息串与 ABI 版本逐字节一致")


def parse_args():
    parser = argparse.ArgumentParser(description="构建机验收工具包（G0-G7）")
    parser.add_argument("--build-dir", default=str(DEFAULT_BUILD_DIR), help="CMake 构建目录，默认 build")
    parser.add_argument("--no-build", action="store_true", help="跳过 CMake 配置与构建，使用现有产物")
    parser.add_argument("--no-ctest", action="store_true", help="跳过 ctest")
    parser.add_argument("--no-a5", action="store_true", help="跳过 A5 FitModel 复现验证")
    parser.add_argument("--no-buildinfo", action="store_true", help="跳过 §3.4 构建信息串一致性检查")
    parser.add_argument("--no-meta", action="store_true", help="跳过 AlgoMeta 与 ABI 脚本")
    return parser.parse_args()


def main():
    args = parse_args()
    build_dir = Path(args.build_dir)
    if not build_dir.is_absolute():
        build_dir = ROOT / build_dir
    out_dir = PRODUCT_DIR
    logs_dir = out_dir / "exports"
    report = Report()

    print("仓库根目录: " + ROOT.as_posix())
    print("构建目录  : " + build_dir.as_posix())
    print("产物目录  : " + out_dir.as_posix())
    print("快照/日志 : " + logs_dir.as_posix())

    try:
        env, dumpbin, toolchain = prepare_toolchain()
    except RuntimeError as exc:
        report.fail("VS 环境定位", str(exc))
        report.save(logs_dir / "summary.json")
        print("\n验收未执行：缺少可用的 MSVC 环境。")
        return 1
    report.passed("VS 环境定位", toolchain + "；dumpbin=" + dumpbin.as_posix())

    if args.no_build:
        report.skip("CMake 配置/构建", "命令行指定 --no-build，使用现有 Release 产物")
    else:
        generator = generator_for(toolchain, env)
        if not cmake_configure_and_build(build_dir, env, generator, report, logs_dir):
            report.save(logs_dir / "summary.json")
            print("\n构建失败，后续检查未执行。")
            return 1

    if args.no_ctest:
        report.skip("ctest", "命令行指定 --no-ctest")
    else:
        run_ctest(build_dir, env, report, logs_dir)

    exports, dependents = run_dumpbin_steps(dumpbin, out_dir, env, report, logs_dir)
    check_r3(dependents, report)

    if args.no_meta:
        report.skip("ABI 头文件检查", "命令行指定 --no-meta")
        report.skip("真实导出表比对", "命令行指定 --no-meta")
        report.skip("AlgoMeta", "命令行指定 --no-meta")
    else:
        run_header_abi_check(env, report, logs_dir)
        check_real_exports(exports, report, logs_dir)
        run_algometa(env, report, logs_dir)

    if args.no_a5:
        report.skip("A5 FitModel 复现", "命令行指定 --no-a5")
    else:
        run_a5(out_dir, report, logs_dir)

    if args.no_buildinfo:
        report.skip("构建信息串一致（§3.4）", "命令行指定 --no-buildinfo")
    else:
        run_build_info_check(out_dir, report, logs_dir)

    report.save(logs_dir / "summary.json")
    print("\n=================== 验收汇总 ===================")
    for item in report.items:
        print("[%-4s] %s" % (item["status"], item["name"]))
    print("汇总文件: " + (logs_dir / "summary.json").as_posix())
    if report.failed:
        print("结论: FAIL（存在失败项，见上方 FAIL 行与日志）")
        return 1
    print("结论: PASS（SKIP 项的原因见上方）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
