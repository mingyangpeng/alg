# -*- coding: utf-8 -*-
"""AlgoMeta 构建期校验器入口。

用法：
    python -I scripts/algo_meta/check.py [--list] [--only M1,M2] [--warn-only]

退出码：0 = 无 FAIL；1 = 存在 FAIL；2 = 用法错误。
"""

import sys
from pathlib import Path

# Python 3.11+ 的 -I 同时隐含 -P，脚本目录不在 sys.path；显式补回本目录。
sys.path.insert(0, str(Path(__file__).resolve().parent))

from config import CHECK_DESCRIPTIONS, M10_SEVERITY
from utils import Result

import checks

CHECKS = (
    ("M1", checks.m1, "node.json 的 method 在 assembly 导出表中存在（node.json 已删除，SKIP）"),
    ("M2", checks.m2, "宿主边界 DLL 的 C++ 修饰符号仅在 §3.5 例外表内"),
    ("M3", checks.m3, "DLL 间链接全部 PRIVATE，且 R4 链接矩阵成立"),
    ("M4", checks.m4, "Core DLL 不依赖禁用的第三方 DLL"),
    ("M5", checks.m5, "node.json id 与 params 数量对齐接口文档（node.json 已删除，SKIP）"),
    ("M6", checks.m6, "版本串多源一致"),
    ("M7", checks.m7, "错误码仅使用枚举名"),
    ("M8", checks.m8, "交付清单 DLL 与部署矩阵一致"),
    ("M9", checks.m9, "AlgoTypes.h 非注释变更递增 ALGO_ABI_VERSION"),
    ("M10", checks.m10, "P3 源文件不实例化第三方算法对象"),
)


def usage():
    print(__doc__.strip())
    return 2


def parse_args(argv):
    only = None
    warn_only = False
    list_items = False
    for arg in argv:
        if arg == "--list":
            list_items = True
        elif arg == "--warn-only":
            warn_only = True
        elif arg.startswith("--only="):
            only = arg[len("--only="):]
        elif arg == "--only":
            if only is not None:
                return None
            only = ""
        elif arg.startswith("M") and only is not None:
            only = (only or "") + "," + arg
        else:
            return None
    if only is not None:
        items = [item.strip().upper() for item in only.split(",") if item.strip()]
        valid = {check_id for check_id, _, _ in CHECKS}
        if not items or any(item not in valid for item in items):
            return None
        only = set(items)
    return list_items, only, warn_only


def show_list():
    print("AlgoMeta 校验项（M1-M10）：")
    for check_id, description in CHECK_DESCRIPTIONS:
        print("  %-4s %s" % (check_id, description))
    print("")
    print("数据源口径：M2 例外表采用 config.py 内置常量（docs/架构设计.md §3.5）；")
    print("            M5 的 param_count 由接口文档 §9 逐项列出的参数名推导。")


def main(argv):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")

    parsed = parse_args(argv)
    if parsed is None:
        return usage()
    list_items, only, warn_only = parsed
    if list_items:
        show_list()
        return 0

    results = []
    for check_id, function, summary in CHECKS:
        if only is not None and check_id not in only:
            continue
        result = Result(check_id, summary)
        try:
            function(result)
        except Exception as exc:
            result.fail("%s: 校验函数异常（%s: %s）" % (check_id, type(exc).__name__, exc))
        if check_id == "M10" and M10_SEVERITY == "error" and result.status == "WARN":
            result.status = "FAIL"
        if warn_only and result.status == "FAIL":
            result.status = "WARN"
            result.notes.append("--warn-only 已将 FAIL 降级为 WARN")
        results.append(result)

    counts = {status: 0 for status in ("PASS", "SKIP", "FAIL", "WARN")}
    for result in results:
        counts[result.status] += 1
        print("[%s] %s %s" % (result.status, result.id, result.summary))
        for note in result.notes:
            print("      注: " + note)
        for issue in result.issues:
            marker = "!" if result.status == "FAIL" else "~"
            print("      %s %s" % (marker, issue))

    print("")
    print("汇总: PASS=%d SKIP=%d WARN=%d FAIL=%d" %
          (counts["PASS"], counts["SKIP"], counts["WARN"], counts["FAIL"]))
    if warn_only:
        print("--warn-only 已启用：失败不阻塞 CI")
    return 1 if counts["FAIL"] else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
