#!/usr/bin/env python
"""生成最终报告用的简洁图：51 有向弧长与 0–5 mm 梁形态。"""
from __future__ import annotations

import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "figures")
TL = os.path.join(HERE, "mechanics_timeline.csv")


def load():
    rows = list(csv.DictReader(open(TL, encoding="utf-8")))
    out = {}
    for r in rows:
        out.setdefault(r["case_id"], []).append(r)
    for v in out.values():
        v.sort(key=lambda r: int(r["t"]))
    return out


def series(data, cid, key):
    rs = data[cid]
    return [int(r["t"]) for r in rs], [float(r[key]) for r in rs]


def main():
    os.makedirs(FIG, exist_ok=True)
    data = load()
    # E1: A 三条进入深度
    plt.figure(figsize=(7.2, 4.2))
    for cid, lab in [("e1_a_1mm", "stop at 1.57 mm"),
                     ("e1_a_3mm", "stop at 3.10 mm"),
                     ("e1_a_41mm", "stop at 4.10 mm")]:
        t, y = series(data, cid, "arc51")
        plt.plot(t, y, label=lab)
        split = max(int(r["t"]) for r in data[cid] if r["phase"] == "replay")
        plt.axvline(split, color="0.6", lw=0.8, ls=":")
    plt.axhline(10.4, color="k", lw=0.8, ls="--", label="116 entrance ~10.4 mm")
    plt.xlabel("step")
    plt.ylabel("branch_51 directed arc (mm)")
    plt.title("E1: zero-input hold after stopping at different entry depths (A)")
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(os.path.join(FIG, "e1_entry_depth_arc.png"), dpi=160)
    plt.close()

    # E1: 0-5 mm turn
    plt.figure(figsize=(7.2, 4.2))
    for cid, lab in [("e1_a_1mm", "1.57 mm"), ("e1_a_3mm", "3.10 mm"),
                     ("e1_a_41mm", "4.10 mm")]:
        t, y = series(data, cid, "shape_0_5_turn")
        plt.plot(t, y, label=lab)
    plt.xlabel("step")
    plt.ylabel("0-5 mm cumulative turn (deg)")
    plt.title("E1: distal beam unbending during zero-input hold (A)")
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(os.path.join(FIG, "e1_shape_turn.png"), dpi=160)
    plt.close()

    # E2/validation: coast vs pulse vs extended
    plt.figure(figsize=(7.2, 4.2))
    for cid, lab in [("e2_coast_a_3mm", "coast A (60 hold)"),
                     ("e2_pulse_a_01", "0.1 mm pulse A"),
                     ("val_coast_a_3mm", "coast A extended"),
                     ("e2_coast_b_3mm", "coast B (60 hold)"),
                     ("val_coast_b_3mm", "coast B extended")]:
        if cid not in data:
            continue
        t, y = series(data, cid, "arc51")
        plt.plot(t, y, label=lab)
    plt.axhline(10.4, color="k", lw=0.8, ls="--", label="116 entrance ~10.4 mm")
    plt.xlabel("step")
    plt.ylabel("branch_51 directed arc (mm)")
    plt.title("E2/continuous validation: coast and 0.1 mm pulse")
    plt.legend(fontsize=7)
    plt.tight_layout()
    plt.savefig(os.path.join(FIG, "e2_validation_arc.png"), dpi=160)
    plt.close()
    print("wrote figures")


if __name__ == "__main__":
    main()
