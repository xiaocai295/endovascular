"""机制实验控制器：在冻结前缀之上执行脚本化局部协议（只发基端动作，不写 DOF）。

设计纪律（对应任务 §2.2）：
- 前缀完全由 `V3Controller` 原样生成（与 D2_goal 逐位一致），**没有**动作表重放；
  只在 `_j2_start()` 触发的那一刻接管，因此实验起点是真实物理状态（J2 受阻点）。
- 接管后只下发 (导丝进给, 导丝滚转, 导管进给) 三类基端速度；不读写 DOF、不改物理、
  不改安全层、不改参考路径、不改到达判据。
- 每个段（segment）都有显式步数预算；任一步 `safety_ok=False` 立即停止并记录。
- 每段与每试验（trial）都落 `mech_trace.jsonl`，含窗口指标 eta_s / eta_T / c_theta。

段类型（configs/*.json 里按顺序给出）：
  retract_joint  v, until_ds(相对本段起点的 s_w 回退量), max_steps
  cath_retract   v, target_expo, max_steps
  cath_advance   v, target_expo, max_steps      （受安全/净空门控）
  hold           n
  roll           psi (rad, 正=roll_sign 方向), omega
  push           v, n, cath (0=固定导管, 1=导管同步)
  mark           label
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

from controller_v3 import V3Controller


def _unit(v):
    a = np.asarray(v, float)
    n = float(np.linalg.norm(a))
    return None if n < 1e-12 else a / n


class MechController(V3Controller):
    def __init__(self, *args, plan: Optional[Dict] = None, **kw):
        super().__init__(*args, **kw)
        self.plan_cfg = plan or {}
        self.segments: List[Dict] = list(self.plan_cfg.get("segments") or [])
        self.plan_state: Optional[Dict] = None
        self.plan_done = False
        self.mech_events: List[Dict] = []
        self._resp_hist: List[Dict] = []
        self._gap_hist: List[float] = []
        od = os.environ.get("PRAC_OUTDIR")
        self._mech_fh = None
        if od:
            try:
                self._mech_fh = open(os.path.join(od, "mech_trace.jsonl"), "a",
                                     encoding="utf-8")
            except Exception:
                self._mech_fh = None

    # ------------------------------------------------------------------
    def _mech_dump(self, ev: Dict) -> None:
        if self._mech_fh is None:
            return
        try:
            self._mech_fh.write(json.dumps(ev, ensure_ascii=False, default=float) + "\n")
            self._mech_fh.flush()
        except Exception:
            pass

    def _mev(self, ev: Dict) -> None:
        self.mech_events.append(ev)
        self._mech_dump(ev)

    # ------------------------------------------------------------------
    def _snap(self, st: Dict, name: str, label: str) -> Dict:
        js = self._j2_state(st, name)
        es = self._cur_entry or {}
        comps = {}
        if es.get("junction") == name:
            for n, v in (es.get("competitors") or {}).items():
                comps[n] = {"d": v.get("d_mm"), "depth": v.get("depth_mm")}
        gap = st.get("clearance", {}).get("min_surface_gap")
        return {"label": label, "step": int(self._step_idx), "s_w": float(js["s_w"]),
                "x_w": float(js["xtip_w"]), "x_c": float(js["xtip_c"]),
                "expo": float(js["expo"]), "s_c": float(st["s_c"]),
                "l_T": js.get("depth"), "d_T": js.get("d_target"),
                "d_C": js.get("d_sib"), "inside": bool(js.get("inside")),
                "radius": js.get("radius"), "axis": js.get("axis"),
                "tip": np.asarray(st["tip_w"], float).tolist(),
                "comps": comps, "min_gap": gap,
                "safety_ok": bool(st.get("safety_ok")),
                "spatial_mm": st.get("spatial")}

    def _trial_metrics(self, a: Dict, b: Dict) -> Dict:
        dxw = float(b["x_w"] - a["x_w"])
        dxc = float(b["x_c"] - a["x_c"])
        ds = float(b["s_w"] - a["s_w"])
        dlT = (None if (a["l_T"] is None or b["l_T"] is None)
               else float(b["l_T"] - a["l_T"]))
        out = {"dx_w": dxw, "dx_c": dxc, "d_expo": float(b["expo"] - a["expo"]),
               "ds_w": ds, "dl_T": dlT,
               "d_d_T": (None if (a["d_T"] is None or b["d_T"] is None)
                         else float(b["d_T"] - a["d_T"])),
               "d_d_C": (None if (a["d_C"] is None or b["d_C"] is None)
                         else float(b["d_C"] - a["d_C"])),
               "eta_s": (ds / dxw) if dxw >= 0.10 else None,
               "eta_T": ((dlT / dxw) if (dxw >= 0.10 and dlT is not None) else None),
               "expo0": a["expo"], "expo1": b["expo"],
               "l_T0": a["l_T"], "l_T1": b["l_T"],
               "d_T1": b["d_T"], "d_C1": b["d_C"],
               "spatial0": a.get("spatial_mm"), "spatial1": b.get("spatial_mm"),
               "min_gap": min([g for g in self._gap_hist if g is not None],
                              default=None)}
        u, adv = self._j2_motion()
        axis = _unit(b.get("axis"))
        out["tip_motion_mm"] = adv
        out["c_theta"] = (None if (u is None or axis is None)
                          else float(np.dot(u, axis)))
        out["verdict"] = self._classify(out)
        return out

    @staticmethod
    def _classify(m: Dict) -> str:
        dl, ds, dx = m["dl_T"], m["ds_w"], m["dx_w"]
        if dl is not None and dl >= 0.50:
            return "target_advance"
        if dl is not None and dl >= 0.20:
            return "partial_advance"
        if dx >= 0.22 and (ds <= 0.10 and (dl is None or dl <= 0.15)):
            return "blocked"
        if dl is not None and dl <= -0.20:
            return "retreat"
        return "no_response"

    # ------------------------------------------------------------------
    def _plan_step(self, st: Dict) -> Dict:
        name = self.j2["name"]
        if self.plan_state is None:
            self.plan_state = {"seg": 0, "left": None, "seg_start": None,
                              "trial_start": None, "trial_idx": -1,
                              "trial_rows": [], "label": "plan"}
            s0 = self._snap(st, name, "plan_start")
            self.plan_state["trial_start"] = s0
            self._mev({"event": "plan_begin", "junction": name,
                       "snapshot": s0, "n_segments": len(self.segments),
                       "plan": self.plan_cfg.get("name")})
        ps = self.plan_state
        if ps["seg"] >= len(self.segments):
            self.stop_reason = "plan_done"
            self._mev({"event": "plan_end", "reason": "all_segments_done",
                       "steps": int(self.j2["steps"])})
            return {"action": None,
                    "log": {"mode": "stopped_plan_done",
                            "stop_reason": self.stop_reason}}
        seg = self.segments[ps["seg"]]
        kind = str(seg.get("kind"))
        if ps["left"] is None:
            ps["seg_start"] = self._snap(st, name, f"seg{ps['seg']}:{kind}:start")
            if kind == "roll" and not seg.get("n"):
                omega = abs(float(seg.get("omega", 2.5)))
                ps["left"] = int(math.ceil(abs(float(seg.get("psi", 1.31)))
                                           / max(omega * self.step_dt, 1e-9)))
            else:
                ps["left"] = int(seg.get("max_steps") or seg.get("n") or 1)
            if kind == "mark":
                ps["trial_idx"] += 1
                self._mev({"event": "trial_mark", "trial": ps["trial_idx"],
                           "label": seg.get("label"), "snapshot": ps["seg_start"]})
                if ps["trial_idx"] > 0:
                    m = self._trial_metrics(ps["trial_start"], ps["seg_start"])
                    self._mev({"event": "trial_result", "trial": ps["trial_idx"] - 1,
                               "label": ps["label"], "metrics": m,
                               "start": ps["trial_start"], "end": ps["seg_start"]})
                ps["trial_start"] = ps["seg_start"]
                ps["label"] = seg.get("label") or f"trial{ps['trial_idx']}"
                ps["seg"] += 1
                ps["left"] = None
                return self._j2_action(st, 0.0, 0.0, 0.0, f"mark:{ps['label']}")
            self._mev({"event": "seg_begin", "seg": ps["seg"], "kind": kind,
                       "seg_cfg": seg, "snapshot": ps["seg_start"]})

        # ---- 段是否完成（任何段都必须有硬步数上限，禁止无界动作）----
        def done() -> bool:
            a = ps["seg_start"]
            if ps["left"] is not None and int(ps["left"]) <= 0:
                return True
            if kind == "retract_joint":
                return (a["s_w"] - float(st["s_w"])) >= float(seg.get("until_ds", 1.0))
            if kind == "cath_retract":
                return float(st["xtip_w"]) - float(st["xtip_c"]) >= float(
                    seg.get("target_expo", 6.0)) - float(seg.get("tol", 0.10))
            if kind == "cath_advance":
                return float(st["xtip_w"]) - float(st["xtip_c"]) <= float(
                    seg.get("target_expo", 2.5)) + float(seg.get("tol", 0.10))
            return False

        if kind != "hold" and kind != "mark" and done():
            b = self._snap(st, name, f"seg{ps['seg']}:{kind}:end")
            m = self._trial_metrics(ps["seg_start"], b)
            self._mev({"event": "seg_end", "seg": ps["seg"], "kind": kind,
                       "metrics": m, "end": b, "steps": int(seg.get("max_steps") or 0)
                       - int(ps["left"] or 0)})
            ps["seg"] += 1
            ps["left"] = None
            return self._j2_action(st, 0.0, 0.0, 0.0, f"seg{ps['seg'] - 1}_end")

        ps["left"] = int(ps["left"]) - 1
        gap = st.get("clearance", {}).get("min_surface_gap")
        self._gap_hist.append(gap)
        if len(self._gap_hist) > 400:
            self._gap_hist = self._gap_hist[-400:]
        if not bool(st.get("safety_ok")):
            self.stop_reason = "safety_fail_in_plan"

        if kind == "retract_joint":
            v = -abs(float(seg.get("v", 2.0)))
            return self._j2_action(st, v, 0.0, v, "retract_joint")
        if kind == "cath_retract":
            v = -abs(float(seg.get("v", 4.0)))
            ok = bool(st.get("safety_ok"))
            return self._j2_action(st, 0.0, 0.0, v if ok else 0.0, "cath_retract")
        if kind == "cath_advance":
            v = abs(float(seg.get("v", 1.2)))
            clr = self._clearance_ahead(st)
            ok = (bool(st.get("safety_ok"))
                  and clr >= self.cfg.cath_radius_mm
                  + self.cfg.cath_clearance_margin_mm)
            return self._j2_action(st, 0.0, 0.0, v if ok else 0.0, "cath_advance")
        if kind == "hold":
            return self._j2_action(st, 0.0, 0.0, 0.0, "hold")
        if kind == "roll":
            psi = float(seg.get("psi", 1.31)) * float(self.roll_sign)
            omega = abs(float(seg.get("omega", 2.5)))
            w = math.copysign(omega, psi)
            self.j2["roll_cmd"] += abs(w) * self.step_dt
            return self._j2_action(st, 0.0, w, 0.0, "roll")
        if kind == "push":
            v = float(seg.get("v", 0.9))
            vc = v if int(seg.get("cath", 0)) else 0.0
            return self._j2_action(st, v, 0.0, vc, "push")
        return self._j2_action(st, 0.0, 0.0, 0.0, f"unknown:{kind}")

    # ------------------------------------------------------------------
    def _j2_step(self, st: Dict) -> Dict:
        j = self.j2
        if (j is not None and self.segments
                and str(j["name"]) == str(self.plan_cfg.get("junction", "J2"))):
            return self._plan_step(st)
        return super()._j2_step(st)

    def dump_mech(self, outdir: Path) -> None:
        try:
            (Path(outdir) / "mech_events.json").write_text(
                json.dumps(self.mech_events, ensure_ascii=False, indent=1,
                           default=float), encoding="utf-8")
        except Exception:
            pass
