#!/usr/bin/env python3
"""生成仓库静态统计，避免在文档中写死易过期数字。"""

from __future__ import annotations

import argparse
import json
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC = ROOT / "src"


def collect() -> dict:
    packages = sorted(SRC.glob("*/package.xml"))
    interface_packages = sorted(p for p in SRC.glob("robot_interfaces_*") if p.is_dir())
    msg_count = sum(1 for p in interface_packages for _ in (p / "msg").glob("*") if _.is_file())
    srv_count = sum(1 for p in interface_packages for _ in (p / "srv").glob("*") if _.is_file())
    action_count = sum(
        1 for p in interface_packages for _ in (p / "action").glob("*") if _.is_file()
    )
    executable_count = 0
    for cmake in SRC.glob("*/CMakeLists.txt"):
        executable_count += len(re.findall(r"\badd_executable\s*\(", cmake.read_text(encoding="utf-8")))
    launch_files = list(SRC.rglob("*.launch.py"))
    launch_count = sum(1 for p in launch_files if "test" not in p.parts)
    test_files = [
        p
        for p in SRC.rglob("*")
        if p.is_file()
        and "test" in p.parts
        and (p.name.endswith("_test.cpp") or p.name.endswith("_test.py") or p.name.endswith(".launch.py"))
    ]
    cpp_tests = [p for p in test_files if p.suffix == ".cpp"]
    py_tests = [p for p in test_files if p.suffix == ".py"]
    gtest_macros = sum(
        len(re.findall(r"(?m)^\s*(?:TEST|TEST_F|TEST_P|TYPED_TEST)\s*\(", p.read_text(encoding="utf-8")))
        for p in cpp_tests
    )
    pytest_methods = sum(
        len(re.findall(r"(?m)^\s*def test_", p.read_text(encoding="utf-8")))
        for p in py_tests
    )
    cpp_lines = sum(
        len(p.read_text(encoding="utf-8", errors="ignore").splitlines())
        for p in SRC.rglob("*")
        if p.is_file() and p.suffix in {".cpp", ".hpp"}
    )
    return {
        "ros_packages": len(packages),
        "interface_packages": len(interface_packages),
        "msg": msg_count,
        "srv": srv_count,
        "action": action_count,
        "interfaces_total": msg_count + srv_count + action_count,
        "cpp_executables": executable_count,
        "launch_files": launch_count,
        "test_files": len(test_files),
        "test_macros": gtest_macros + pytest_methods,
        "cpp_hpp_lines": cpp_lines,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--json", action="store_true", help="输出 JSON")
    args = parser.parse_args()
    stats = collect()
    if args.json:
        print(json.dumps(stats, indent=2, ensure_ascii=False))
    else:
        for key, value in stats.items():
            print(f"{key}: {value}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
