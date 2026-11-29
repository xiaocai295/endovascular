#!/usr/bin/env python
"""生成 v3 候选生产补丁（只生成/检查，不应用）。

包含：
  - 生产 sofabeamadapter.py 的半径更新 + 运行时安全停止；
  - collision_radius.py（诊断/离线分布，C++ 仍是唯一实际半径写入者）；
  - cerebrovascular.py 的 contactDistance 0.02；
  - DiagMultiAdaptiveBeamMapping.cpp（硬化后的半径写入/校验/失败禁用）；
  - build_plugin.sh。
"""
from __future__ import annotations

import difflib
import os
import py_compile

_HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(_HERE, "..", "..", ".."))
PROD = os.path.join(
    ROOT, "repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py")
PATCHED = os.path.join(_HERE, "_patched_production_style.py")
HELPER = os.path.join(_HERE, "collision_radius.py")
CEREB = os.path.join(ROOT, "repositories/stEVE_bench/eve_bench/cerebrovascular.py")
CPP = os.path.join(_HERE, "..", "cpp", "DiagMultiAdaptiveBeamMapping.cpp")
BUILD = os.path.join(_HERE, "..", "cpp", "build_plugin.sh")
OUT = os.path.abspath(os.path.join(_HERE, "..", "integration.patch"))

py_compile.compile(PATCHED, doraise=True)
py_compile.compile(HELPER, doraise=True)


def diff_files(old, new, a_label, b_label):
    with open(old, encoding="utf-8") as f:
        a = f.readlines()
    with open(new, encoding="utf-8") as f:
        b = f.readlines()
    return list(difflib.unified_diff(a, b, fromfile=a_label, tofile=b_label, n=3))


def diff_new(new, b_label):
    with open(new, encoding="utf-8") as f:
        b = f.readlines()
    return list(difflib.unified_diff([], b, fromfile="/dev/null", tofile=b_label, n=3))


parts = []
parts += diff_files(
    PROD, PATCHED,
    "a/repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py",
    "b/repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py")
parts += diff_new(
    HELPER,
    "b/repositories/stEVE/eve/intervention/simulation/collision_radius.py")

with open(CEREB, encoding="utf-8") as f:
    c_lines = f.readlines()
c_new = []
for line in c_lines:
    if "lmd_contact=0.15" in line:
        indent = line[:len(line) - len(line.lstrip())]
        c_new.append(
            f"{indent}lmd_contact=0.02,  # v3: physical sphere radius + numerical margin\n")
    else:
        c_new.append(line)
parts += list(difflib.unified_diff(
    c_lines, c_new,
    fromfile="a/repositories/stEVE_bench/eve_bench/cerebrovascular.py",
    tofile="b/repositories/stEVE_bench/eve_bench/cerebrovascular.py", n=3))

parts += diff_new(
    CPP,
    "b/repositories/stEVE/eve/intervention/simulation/diagnostics/DiagMultiAdaptiveBeamMapping.cpp")
parts += diff_new(
    BUILD,
    "b/repositories/stEVE/eve/intervention/simulation/diagnostics/build_plugin.sh")

with open(OUT, "w", encoding="utf-8") as f:
    f.writelines(parts)
print("wrote", OUT, "lines", len(parts))
