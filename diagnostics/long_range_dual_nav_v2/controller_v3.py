"""长程双器械导航控制器 v3（在 v2 有效框架上增加分叉前局部协议）。

v3 相对 v2 的增量（全部针对上一轮 J3 失败证据）：
1) 分叉前蠕动档：距分叉 1.2 mm 内 v<=0.8，2 mm 内 v<=1.2（原为 1.6）；
2) 分叉前主动导管支撑：距分叉 6 mm 内或前视曲率 >0.55 时，材料伸出目标由 8 mm 降到 4 mm，
   缩短导丝自由伸出长度，降低屈曲储能与尖端甩摆；
3) 分叉口“归属不清不硬推”：在 [jarc-0.6, jarc+1.2] 内若目标支不明确领先且横向 >0.45 mm，
   先做有限滚转（≤2 步）再推，否则降速到 0.6；
4) 误入兄弟分支后回退更深（≤24 步），且必须退到分叉点之前才允许再次推进。

只输出两台器械的 (基端进给速度 mm/s, 基端滚转角速度 rad/s)，不读写任何物理状态。

控制分层（v2，根据 attempt1 在 J2 发夹弯误入 branch_96 的实测证据修正）：
1) 路径跟踪：参考路径弧长连续投影；分叉前 4 mm 起把期望方向由“当前路径弦方向”
   平滑过渡到“目标分支出口方向”，让 J 头提前转向目标分支；
2) 滚转对准：把 J 头弯曲方向绕近端轴转到期望方向的垂直分量上（钩头指向转弯内侧）；
3) 速度调制：按**原始曲率**在 [s-0.3, s+2.0] 上的高分位取值（attempt1 的 ±1 mm 平滑
   把发夹弯峰值从 0.92 压到 0.5，导致 v=3.0 冲过 J2），分叉前 3 mm 降速到 1.2 mm/s；
4) 分叉进入失败（误入兄弟分支）→ 分叉重试状态机：
   回退到分叉前 → 按尝试序号做有限滚转扫描 → 慢速再推 → 用真实归属验收；
5) 推进受阻 → 四级恢复（微回撤/导管支撑/深回撤/方向扫描），每级用真实弧长增量验收；
6) 导管协同：按材料伸出量跟随，受管腔余量/最小裸露段/空间尖端距离门控。

任务专用参数（branch_131 路径），不具备跨解剖泛化声明。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np


@dataclass
class LRConfig:
    # ---------------- 速度调制 ----------------
    v_open: float = 8.0            # 宽血管段快速档（与已验证回放前缀同量级）
    v_open_max_s: float = 52.0
    v_open_kappa: float = 0.45
    v_fast: float = 5.0            # kappa <= 0.22
    v_k22: float = 4.0             # 0.22 < kappa <= 0.35
    v_k35: float = 3.0             # 0.35 < kappa <= 0.50
    v_k50: float = 2.6             # 0.50 < kappa <= 0.65
    v_tight: float = 2.2           # kappa > 0.65
    kappa_back_mm: float = 0.3
    kappa_ahead_mm: float = 2.0
    kappa_pct: float = 90.0
    v_junction: float = 1.6        # 分叉前 junction_slow_before_mm 内
    v_junction_after: float = 2.0  # 分叉后 junction_slow_after_mm 内
    junction_slow_before_mm: float = 2.0
    junction_slow_after_mm: float = 1.2
    lateral_slow_mm: float = 0.85
    lateral_slow_gain: float = 0.9
    v_min: float = 1.0
    v_goal: float = 1.2
    goal_slow_mm: float = 3.0
    # v3：分叉前蠕动与导管支撑
    v_creep_junction: float = 0.8
    junction_creep_mm: float = 1.2
    cath_near_exposure_mm: float = 4.0
    cath_near_zone_mm: float = 6.0
    cath_near_kappa: float = 0.55
    carina_roll_max_steps: int = 2
    carina_unclear_margin_mm: float = 0.15
    carina_lateral_mm: float = 0.45
    carina_v: float = 0.6
    # ---------------- 分叉前对准 ----------------
    prealign_mm: float = 4.0       # 距分叉多少 mm 开始把期望方向转向出口
    prealign_arc_mm: float = 1.2   # 出口方向取样弧长（分叉点之后）
    # ---------------- 滚转对准 ----------------
    roll_deadband_rad: float = 0.30
    roll_gain: float = 0.6
    roll_step_max_rad: float = 0.20
    roll_omega_max: float = 1.5
    roll_err_trigger_rad: float = 1.00
    roll_err_trigger_near_j_rad: float = 0.55
    pure_roll_err_rad: float = 1.10
    pure_roll_omega: float = 2.0
    pure_roll_max_steps: int = 2
    roll_budget_rad: float = 14.0
    look_mm: float = 1.6
    # ---------------- 分叉进入重试 ----------------
    jr_margin_mm: float = 0.35
    jr_check_after_mm: float = 5.0
    jr_backout_max_steps: int = 24
    jr_backout_target_mm: float = 0.8
    jr_push_steps: int = 4
    jr_push_v: float = 1.4
    jr_roll_steps: Tuple[int, int, int, int] = (3, 3, 6, 6)
    jr_max_attempts: int = 4
    # ---------------- 推进受阻 ----------------
    stall_window: int = 3
    stall_min_arc_mm: float = 0.055
    # ---------------- 导管协同 ----------------
    exposure_target_mm: float = 8.0
    exposure_deadband_mm: float = 1.0
    min_exposed_mm: float = 2.0
    cath_follow_gain: float = 1.6
    v_cath_max: float = 10.0
    cath_radius_mm: float = 0.25
    cath_clearance_margin_mm: float = 0.10
    cath_lookahead_mm: float = 3.0
    min_spatial_mm: float = 0.75


def _unit(v) -> Optional[np.ndarray]:
    a = np.asarray(v, float)
    n = float(np.linalg.norm(a))
    if n < 1e-12:
        return None
    return a / n


class LongRangeController:
    def __init__(self, ref, junctions: List[Tuple[str, float]], goal_mm,
                 roll_sign: float = 1.0, cfg: Optional[LRConfig] = None,
                 step_dt: float = 44 * 0.003,
                 junction_checks: Optional[List[Dict]] = None):
        self.ref = ref
        self.junctions = [(str(n), float(a)) for n, a in junctions]
        self.goal_mm = np.asarray(goal_mm, float)
        self.roll_sign = float(roll_sign)
        self.cfg = cfg or LRConfig()
        self.step_dt = float(step_dt)
        self.junction_checks = list(junction_checks or [])
        self.cmd_roll = 0.0
        self.cmd_trans = 0.0
        self.roll_by_stage: Dict[str, float] = {}
        self._push_anchor_s: Optional[float] = None
        self._push_steps = 0
        self._last_v = 0.0
        self.stall_events: List[Dict] = []
        self.recovery_events: List[Dict] = []
        self.script: List[Dict] = []
        self.level = 0
        self.level_anchor: Optional[float] = None
        self.level_start_s: Optional[float] = None
        self.recovering = False
        self.stop_reason: Optional[str] = None
        self.fail_positions: List[float] = []
        self.events: List[Dict] = []
        # 分叉重试
        self.jr: Optional[Dict] = None
        self.jr_events: List[Dict] = []
        # 滚转看门狗
        self.roll_burst: Optional[Dict] = None
        self.roll_cooldown = 0
        self.roll_fail = 0
        self.roll_disabled = False
        self.roll_budget_rad = self.cfg.roll_budget_rad
        self.dev_streak = 0
        self.carina_roll_budget: Dict[str, int] = {}

    # ------------------------------------------------------------------
    def at(self, arc_mm: float) -> Dict:
        s = self.ref.s
        i = int(np.clip(np.searchsorted(s, arc_mm), 0, len(s) - 1))
        return {"point": self.ref.points[i], "tangent": self.ref.tangents[i],
                "curvature": float(self.ref.curvature[i])}

    def chord_dir(self, s0: float, length: float) -> np.ndarray:
        p0 = np.asarray(self.at(s0)["point"], float)
        p1 = np.asarray(self.at(min(s0 + length, self.ref.length))["point"], float)
        d = _unit(p1 - p0)
        return d if d is not None else np.asarray(self.at(s0)["tangent"], float)

    def next_junction(self, s: float) -> Optional[Tuple[str, float]]:
        for n, a in self.junctions:
            if a > s - 0.2:
                return n, a
        return None

    def kappa_ahead(self, s: float) -> float:
        """原始曲率在 [s-back, s+ahead] 上的高分位（不用平滑，避免压掉发夹弯峰值）。"""
        cfg = self.cfg
        sarr = self.ref.s
        i0 = int(np.searchsorted(sarr, float(s) - cfg.kappa_back_mm, side="left"))
        i1 = int(np.searchsorted(sarr, float(s) + cfg.kappa_ahead_mm, side="right"))
        i0 = max(0, min(i0, len(sarr) - 1))
        i1 = max(i0 + 1, min(i1, len(sarr)))
        return float(np.percentile(np.abs(self.ref.curvature[i0:i1]), cfg.kappa_pct))

    def desired_dir(self, s: float) -> Tuple[np.ndarray, float]:
        """期望方向：普通区为前视弦方向；分叉前按距离过渡到目标分支出口方向。"""
        cfg = self.cfg
        look = cfg.look_mm
        if self.kappa_ahead(s) > 0.55:
            look = max(1.0, look * 0.75)
        base = self.chord_dir(s, look)
        nj = self.next_junction(s)
        if nj is None:
            return base, 0.0
        name, a = nj
        if a - s > cfg.prealign_mm or s > a + 0.5:
            return base, 0.0
        out = self.chord_dir(a, cfg.prealign_arc_mm)
        w = float(np.clip((cfg.prealign_mm - max(a - s, 0.0)) / cfg.prealign_mm, 0.0, 1.0))
        w = w * w * (3.0 - 2.0 * w)
        d = _unit((1.0 - w) * np.asarray(base, float) + w * np.asarray(out, float))
        return (d if d is not None else base), w

    def base_speed(self, s: float, lateral: float) -> Dict:
        cfg = self.cfg
        kap = self.kappa_ahead(s)
        if s <= cfg.v_open_max_s and kap <= cfg.v_open_kappa:
            v = cfg.v_open
        elif kap <= 0.22:
            v = cfg.v_fast
        elif kap <= 0.35:
            v = cfg.v_k22
        elif kap <= 0.50:
            v = cfg.v_k35
        elif kap <= 0.65:
            v = cfg.v_k50
        else:
            v = cfg.v_tight
        tags = [f"kap{kap:.2f}"]
        for name, a in self.junctions:
            if a - cfg.junction_slow_before_mm <= s < a:
                v = min(v, cfg.v_junction)
                tags.append(f"pre_{name}")
            elif a <= s <= a + cfg.junction_slow_after_mm:
                v = min(v, cfg.v_junction_after)
                tags.append(f"post_{name}")
            if a - cfg.junction_creep_mm <= s < a:
                v = min(v, cfg.v_creep_junction)
                tags.append(f"creep_{name}")
        gd = float(np.linalg.norm(np.asarray(self.at(s)["point"], float) - self.goal_mm))
        if gd <= cfg.goal_slow_mm:
            v = min(v, cfg.v_goal)
            tags.append("near_goal")
        if lateral > cfg.lateral_slow_mm:
            v *= cfg.lateral_slow_gain
            tags.append("lateral")
        return {"v": float(max(v, cfg.v_min)), "kappa": kap,
                "dist_goal_mm": gd, "tags": tags}

    # ------------------------------------------------------------------
    @staticmethod
    def tip_geometry(sample_prox, tip_pos, wire_len: float,
                     back_a: float = 8.0, back_b: float = 5.0):
        try:
            p2 = np.asarray(sample_prox(max(0.0, wire_len - back_a)), float)
            p1 = np.asarray(sample_prox(max(0.0, wire_len - back_b)), float)
        except Exception:
            return None, None
        axis = _unit(p1 - p2)
        if axis is None:
            return None, None
        off = np.asarray(tip_pos, float) - p1
        off_perp = off - float(np.dot(off, axis)) * axis
        if float(np.linalg.norm(off_perp)) < 0.10:
            return axis, None
        return axis, _unit(off_perp)

    def roll_error(self, axis, bend, desired) -> Optional[float]:
        if axis is None or bend is None:
            return None
        des = np.asarray(desired, float)
        des_perp = des - float(np.dot(des, axis)) * axis
        if float(np.linalg.norm(des_perp)) < 0.10:
            return None
        des_u = des_perp / float(np.linalg.norm(des_perp))
        cross = np.cross(bend, des_u)
        return float(np.arctan2(float(np.dot(cross, axis)),
                                float(np.clip(np.dot(bend, des_u), -1, 1))))

    # ------------------------------------------------------------------
    def _cath_gate(self, xtip_w, xtip_c, s_c, safety_ok, vessel_clearance_at,
                   spatial, target_exposure, v_max, v_wire_cmd) -> Tuple[float, Dict]:
        cfg = self.cfg
        e = float(xtip_w - xtip_c)
        info = {"exposure_material_mm": e, "allowed": False, "reason": "",
                "target_exposure_mm": float(target_exposure)}
        if e <= target_exposure + cfg.exposure_deadband_mm:
            info["reason"] = "exposure_at_target"
            return 0.0, info
        if spatial is not None and spatial < cfg.min_spatial_mm:
            info["reason"] = "spatial_below_min"
            return 0.0, info
        if not safety_ok:
            info["reason"] = "safety_not_ok"
            return 0.0, info
        need = float(cfg.cath_radius_mm) + cfg.cath_clearance_margin_mm
        look = float(vessel_clearance_at(s_c, cfg.cath_lookahead_mm))
        info["clearance_ahead_mm"] = look
        info["clearance_required_mm"] = need
        if look < need:
            info["reason"] = "clearance_below_required"
            return 0.0, info
        room = float(xtip_w - cfg.min_exposed_mm - xtip_c)
        if room <= 1e-9:
            info["reason"] = "min_exposed_limit"
            return 0.0, info
        v_cmd = float(v_wire_cmd) + float(cfg.cath_follow_gain) * (e - float(target_exposure))
        v = min(max(0.0, v_cmd), float(v_max), room / max(self.step_dt, 1e-9))
        info.update({"allowed": v > 0.0,
                     "reason": "follow" if v > 0.0 else "no_forward_cmd",
                     "v_proportional": v_cmd})
        return float(v), info

    def cath_target(self, s_w: float) -> float:
        """分叉前/紧弯段把材料伸出目标降到 4 mm（缩短自由伸出、近端支撑更硬）。"""
        cfg = self.cfg
        nj = self.next_junction(s_w)
        if nj is not None and 0.0 <= (nj[1] - s_w) <= cfg.cath_near_zone_mm:
            return cfg.cath_near_exposure_mm
        if self.kappa_ahead(s_w) > cfg.cath_near_kappa:
            return cfg.cath_near_exposure_mm
        return cfg.exposure_target_mm

    def _carina_state(self, s_w: float, lateral: float, att: Dict) -> Optional[Dict]:
        """分叉口状态：目标支是否明确领先、是否还允许滚转对准。"""
        cfg = self.cfg
        for jc in self.junction_checks:
            a = float(jc["arc"])
            if not (a - 0.6 <= s_w <= a + 1.2):
                continue
            dt, ds = att.get(jc["target"]), att.get(jc["sibling"])
            if dt is None or ds is None:
                return {"name": jc["name"], "unclear": True, "roll_left": 0}
            unclear = (float(dt) > float(ds) - cfg.carina_unclear_margin_mm
                       and lateral > cfg.carina_lateral_mm)
            key = jc["name"]
            if key not in self.carina_roll_budget:
                self.carina_roll_budget[key] = int(cfg.carina_roll_max_steps)
            return {"name": key, "unclear": bool(unclear),
                    "d_target": float(dt), "d_sibling": float(ds),
                    "roll_left": int(self.carina_roll_budget[key])}
        return None

    # ------------------------------------------------------------------
    def _roll_allowed(self) -> bool:
        return (not self.roll_disabled and self.roll_cooldown <= 0
                and self.cmd_roll < self.roll_budget_rad)

    def _roll_watchdog(self, err: Optional[float], rolling: bool) -> None:
        if self.roll_cooldown > 0:
            self.roll_cooldown -= 1
        if not rolling:
            if err is not None and abs(err) < self.cfg.roll_deadband_rad:
                self.roll_fail = 0
            self.roll_burst = None
            return
        if err is None:
            self.roll_burst = None
            return
        if self.roll_burst is None:
            self.roll_burst = {"err0": abs(float(err)), "n": 0}
        self.roll_burst["n"] += 1
        if self.roll_burst["n"] >= 3:
            improved = abs(float(err)) <= self.roll_burst["err0"] - 0.10
            if improved:
                self.roll_fail = 0
            else:
                self.roll_fail += 1
                self.roll_cooldown = 15
                if self.roll_fail >= 3:
                    self.roll_disabled = True
                self.events.append({"event": "roll_no_response",
                                    "fail": int(self.roll_fail),
                                    "disabled": bool(self.roll_disabled)})
            self.roll_burst = None

    def _account(self, stage: str, w: float, v: float, v_c: float) -> None:
        self.cmd_roll += abs(float(w)) * self.step_dt
        self.roll_by_stage[stage] = (self.roll_by_stage.get(stage, 0.0)
                                     + abs(float(w)) * self.step_dt)
        self.cmd_trans += abs(float(v)) * self.step_dt

    # ------------------------------------------------------------------
    def _build_level(self, level: int) -> List[Dict]:
        cfg = self.cfg
        if level == 1:
            # v2 证据：55.6 mm 紧弯处 err 达 -2.3 rad（钩头朝反），2 步滚转不足以纠正；
            # 改为 4 步回撤（1.32 mm，泄掉屈曲）+ 6 步长滚转（最多 1.58 rad 指令）+ 4 步推。
            return [
                {"kind": "act", "n": 4, "v_w": -2.5, "w_w": 0.0, "v_c": 0.0,
                 "name": "micro_retract"},
                {"kind": "act", "n": 1, "v_w": 0.0, "w_w": 0.0, "v_c": 0.0, "name": "hold"},
                {"kind": "act", "n": 6, "v_w": 0.0, "w_w": None, "v_c": 0.0,
                 "name": "realign"},
                {"kind": "act", "n": 4, "v_w": 2.5, "w_w": 0.0, "v_c": None,
                 "name": "retry_push"},
                {"kind": "eval", "name": "eval1"},
            ]
        if level == 2:
            return [
                {"kind": "act", "n": 3, "v_w": 0.0, "w_w": 0.0, "v_c": 4.0,
                 "name": "cath_support"},
                {"kind": "act", "n": 1, "v_w": 0.0, "w_w": 0.0, "v_c": 0.0, "name": "hold"},
                {"kind": "act", "n": 3, "v_w": 2.5, "w_w": 0.0, "v_c": None,
                 "name": "retry_push"},
                {"kind": "eval", "name": "eval2"},
            ]
        if level == 3:
            return [
                {"kind": "act", "n": 6, "v_w": -3.0, "w_w": 0.0, "v_c": 0.0,
                 "name": "deep_retract"},
                {"kind": "act", "n": 1, "v_w": 0.0, "w_w": 0.0, "v_c": 0.0, "name": "hold"},
                {"kind": "act", "n": 6, "v_w": 0.0, "w_w": None, "v_c": 0.0,
                 "name": "realign"},
                {"kind": "act", "n": 5, "v_w": 2.2, "w_w": 0.0, "v_c": None,
                 "name": "retry_push_deep"},
                {"kind": "eval", "name": "eval3"},
            ]
        seq: List[Dict] = [{"kind": "act", "n": 2, "v_w": -2.0, "w_w": 0.0,
                            "v_c": 0.0, "name": "reset_retract"}]
        for k, sgn in enumerate((+1.0, -1.0, +1.0, -1.0)):
            seq.append({"kind": "act", "n": 2, "v_w": 0.0,
                        "w_w": sgn * cfg.pure_roll_omega, "v_c": 0.0,
                        "name": f"sweep{k}_roll"})
            seq.append({"kind": "act", "n": 2, "v_w": 2.2, "w_w": 0.0,
                        "v_c": None, "name": f"sweep{k}_push"})
            seq.append({"kind": "eval", "name": f"sweep{k}_eval"})
        return seq

    # ------------------------------------------------------------------
    def _wrong_branch(self, s_w: float, att: Dict, lateral: float) -> Optional[Dict]:
        for jc in self.junction_checks:
            a = float(jc["arc"])
            if not (a - 0.3 <= s_w <= a + float(self.cfg.jr_check_after_mm)):
                continue
            dt = att.get(jc["target"])
            ds = att.get(jc["sibling"])
            if dt is None or ds is None:
                continue
            if float(ds) + self.cfg.jr_margin_mm < float(dt) and lateral > 0.50:
                return jc
        return None

    def _start_jr(self, jc: Dict, s_w: float, lateral: float, att: Dict) -> None:
        self.jr = {"name": jc["name"], "arc": float(jc["arc"]),
                   "target": jc["target"], "sibling": jc["sibling"],
                   "attempt": 0, "phase": "backout", "left": 0,
                   "anchor": None, "s_start": float(s_w),
                   "d_target": att.get(jc["target"]), "d_sibling": att.get(jc["sibling"])}
        self.jr_events.append({"event": "start", "junction": jc["name"],
                               "s_w": float(s_w), "lateral_mm": float(lateral),
                               "d_target": att.get(jc["target"]),
                               "d_sibling": att.get(jc["sibling"])})
        self._push_anchor_s = None
        self._push_steps = 0

    def _jr_step(self, st: Dict, err: Optional[float], desired: np.ndarray,
                 log: Dict) -> Dict:
        cfg = self.cfg
        jr = self.jr
        s_w = float(st["s_w"])
        att = st.get("attribution") or {}
        dt = att.get(jr["target"])
        ds = att.get(jr["sibling"])
        if jr["phase"] == "backout":
            if ((s_w <= jr["arc"] - cfg.jr_backout_target_mm)
                    or (dt is not None and ds is not None
                        and float(dt) + 0.20 < float(ds))
                    or jr["left"] <= 0):
                jr["phase"] = "roll"
                jr["left"] = int(cfg.jr_roll_steps[min(jr["attempt"],
                                                       len(cfg.jr_roll_steps) - 1)])
                jr["roll_sign"] = 0.0 if jr["attempt"] == 0 else (
                    1.0 if jr["attempt"] % 2 == 1 else -1.0)
                v, w, v_c = 0.0, 0.0, 0.0
                self._account("jr_transition", 0.0, 0.0, 0.0)
                log.update({"mode": "jr_backout_done", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                            "jr": {k: jr[k] for k in ("name", "attempt", "phase")}})
                return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
            jr["left"] -= 1
            v, w, v_c = -2.5, 0.0, 0.0
            self._account("jr_backout", 0.0, v, 0.0)
            log.update({"mode": f"jr_backout[{jr['name']}]", "v_cmd_wire": v,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                        "jr": {k: jr[k] for k in ("name", "attempt", "phase")}})
            return {"action": np.array([[v, 0.0], [0.0, 0.0]], float), "log": log}
        if jr["phase"] == "roll":
            jr["left"] -= 1
            if jr["roll_sign"] == 0.0:
                w = 0.0
                if jr["left"] <= 0:
                    jr["phase"] = "push"
                    jr["left"] = int(cfg.jr_push_steps)
                    jr["anchor"] = float(s_w)
            else:
                if err is None:
                    w = jr["roll_sign"] * cfg.pure_roll_omega * self.roll_sign
                else:
                    w = jr["roll_sign"] * cfg.pure_roll_omega * self.roll_sign
                if jr["left"] <= 0:
                    jr["phase"] = "push"
                    jr["left"] = int(cfg.jr_push_steps)
                    jr["anchor"] = float(s_w)
            self._account("jr_roll", float(w), 0.0, 0.0)
            log.update({"mode": f"jr_roll[{jr['name']}#{jr['attempt']}]",
                        "v_cmd_wire": 0.0, "omega_cmd_wire": float(w),
                        "v_cmd_cath": 0.0,
                        "jr": {k: jr[k] for k in ("name", "attempt", "phase")}})
            return {"action": np.array([[0.0, float(w)], [0.0, 0.0]], float), "log": log}
        if jr["phase"] == "push":
            jr["left"] -= 1
            v = float(cfg.jr_push_v)
            # 推进时按“出口方向”做有限滚转跟踪
            w = 0.0
            if err is not None and abs(err) > cfg.roll_deadband_rad:
                step_rad = float(np.clip(err * cfg.roll_gain,
                                         -cfg.roll_step_max_rad, cfg.roll_step_max_rad))
                w = float(np.clip(step_rad / self.step_dt,
                                  -cfg.roll_omega_max, cfg.roll_omega_max)) * self.roll_sign
            v_c, gate = self._cath_gate(st["xtip_w"], st["xtip_c"], st["s_c"],
                                        bool(st.get("safety_ok")),
                                        st["vessel_clearance_at"], st.get("spatial"),
                                        self.cath_target(s_w), cfg.v_cath_max, v)
            self._account("jr_push", w, v, v_c)
            if jr["left"] <= 0:
                jr["phase"] = "eval"
            log.update({"mode": f"jr_push[{jr['name']}#{jr['attempt']}]",
                        "v_cmd_wire": v, "omega_cmd_wire": float(w),
                        "v_cmd_cath": float(v_c), "cath_gate": gate,
                        "jr": {k: jr[k] for k in ("name", "attempt", "phase")}})
            return {"action": np.array([[v, float(w)], [float(v_c), 0.0]], float),
                    "log": log}
        # eval
        gain = float(s_w - (jr["anchor"] if jr["anchor"] is not None else s_w))
        target_ok = (dt is not None and ds is not None and float(dt) <= float(ds))
        self.jr_events.append({"event": "eval", "junction": jr["name"],
                               "attempt": int(jr["attempt"]),
                               "s_w": float(s_w), "gain_mm": gain,
                               "d_target": dt, "d_sibling": ds, "ok": bool(target_ok)})
        if target_ok:
            self.events.append({"event": "junction_entered", "junction": jr["name"],
                                "attempts": int(jr["attempt"]) + 1, "s_w": float(s_w)})
            self.jr = None
            self._push_anchor_s = None
            self._push_steps = 0
            log.update({"mode": "jr_ok_settle", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
            return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
        jr["attempt"] += 1
        if jr["attempt"] >= cfg.jr_max_attempts:
            self.stop_reason = f"junction_entry_failed:{jr['name']}"
            log.update({"mode": "stopped", "v_cmd_wire": 0.0, "omega_cmd_wire": 0.0,
                        "v_cmd_cath": 0.0})
            return {"action": None, "log": log, "stop": self.stop_reason}
        jr["phase"] = "backout"
        jr["left"] = int(cfg.jr_backout_max_steps)
        log.update({"mode": f"jr_retry[{jr['name']}#{jr['attempt']}]",
                    "v_cmd_wire": 0.0, "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                    "jr": {k: jr[k] for k in ("name", "attempt", "phase")}})
        return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}

    # ------------------------------------------------------------------
    def step(self, st: Dict) -> Dict:
        cfg = self.cfg
        s_w = float(st["s_w"])
        lateral = float(st["lateral_w"])
        safety_ok = bool(st.get("safety_ok", False))
        axis = st.get("axis")
        bend = st.get("bend")
        desired, prealign_w = self.desired_dir(s_w)
        err = self.roll_error(axis, bend, desired)
        log = {"s_w": s_w, "lateral_mm": lateral, "desired_tangent": desired.tolist(),
               "roll_error_rad": err, "prealign_w": prealign_w,
               "recovering": bool(self.recovering), "level": int(self.level)}

        if self.stop_reason is not None:
            log["mode"] = "stopped"
            return {"action": None, "log": log, "stop": self.stop_reason}

        # 1) 分叉重试状态机
        if self.jr is not None:
            return self._jr_step(st, err, desired, log)

        # 2) 推进受阻恢复脚本
        if self.script:
            item = self.script[0]
            if item["kind"] == "eval":
                return self._eval_level(st, item, log)
            self.script[0] = dict(item, n=item["n"] - 1)
            if self.script[0]["n"] <= 0:
                self.script.pop(0)
            if item.get("anchor"):
                self.level_start_s = float(s_w)
            v_w = float(item["v_w"])
            w_w = item["w_w"]
            if w_w is None:
                step_rad = 0.0 if err is None else float(np.clip(
                    err * 0.8, -0.30, 0.30))
                w_w = float(np.clip(step_rad / self.step_dt,
                                    -cfg.roll_omega_max, cfg.roll_omega_max)) * self.roll_sign
            v_c = item["v_c"]
            v_c_info = None
            if v_c is None:
                v_c, v_c_info = self._cath_gate(
                    st["xtip_w"], st["xtip_c"], st["s_c"], safety_ok,
                    st["vessel_clearance_at"], st.get("spatial"),
                    self.cath_target(s_w), cfg.v_cath_max, v_w)
            self._account(item["name"], float(w_w or 0.0), float(v_w), float(v_c))
            log.update({"mode": f"recover_L{self.level}:{item['name']}",
                        "v_cmd_wire": v_w, "omega_cmd_wire": float(w_w or 0.0),
                        "v_cmd_cath": float(v_c), "cath_gate": v_c_info})
            if v_w <= 0:
                self._push_anchor_s = None
                self._push_steps = 0
            return {"action": np.array([[v_w, float(w_w or 0.0)],
                                        [float(v_c), 0.0]], float), "log": log}

        # 3) 误入兄弟分支 → 分叉重试
        wrong = self._wrong_branch(s_w, st.get("attribution") or {}, lateral)
        if wrong is not None:
            self._start_jr(wrong, s_w, lateral, st.get("attribution") or {})
            self.jr["left"] = int(cfg.jr_backout_max_steps)
            return self._jr_step(st, err, desired, log)

        # 4) 正常推进
        sel = self.base_speed(s_w, lateral)
        v = float(sel["v"])
        near_j = False
        nj = self.next_junction(s_w)
        if nj is not None:
            near_j = (0.0 <= (nj[1] - s_w) <= cfg.prealign_mm)
        trig = cfg.roll_err_trigger_near_j_rad if near_j else cfg.roll_err_trigger_rad
        roll_ok = self._roll_allowed()
        if (roll_ok and near_j and err is not None
                and abs(err) > cfg.pure_roll_err_rad
                and st.get("pure_roll_budget", 0) < cfg.pure_roll_max_steps):
            w = cfg.pure_roll_omega * (1.0 if err > 0 else -1.0) * self.roll_sign
            self._account("pre_align", w, 0.0, 0.0)
            log.update({"mode": "pre_align_roll", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": w, "v_cmd_cath": 0.0, "speed_sel": sel})
            self._push_anchor_s = None
            self._push_steps = 0
            return {"action": np.array([[0.0, w], [0.0, 0.0]], float), "log": log}

        w = 0.0
        if (roll_ok and err is not None
                and abs(err) > max(trig, cfg.roll_deadband_rad)):
            step_rad = float(np.clip(err * cfg.roll_gain,
                                     -cfg.roll_step_max_rad, cfg.roll_step_max_rad))
            w = float(np.clip(step_rad / self.step_dt,
                              -cfg.roll_omega_max, cfg.roll_omega_max)) * self.roll_sign
            if abs(err) > 1.6:
                v = min(v, 2.0)
        self._roll_watchdog(err, w != 0.0)

        # 4b) 分叉口“归属不清不硬推”：先有限滚转，再降速通过
        carina = self._carina_state(s_w, lateral, st.get("attribution") or {})
        if carina is not None and carina["unclear"]:
            if (carina["roll_left"] > 0 and err is not None
                    and abs(err) > cfg.roll_deadband_rad):
                carina["roll_left"] -= 1
                w = cfg.pure_roll_omega * (1.0 if err > 0 else -1.0) * self.roll_sign
                self._account("carina_align", w, 0.0, 0.0)
                log.update({"mode": f"carina_align[{carina['name']}]", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": float(w), "v_cmd_cath": 0.0,
                            "carina": carina, "speed_sel": sel})
                self._push_anchor_s = None
                self._push_steps = 0
                return {"action": np.array([[0.0, float(w)], [0.0, 0.0]], float), "log": log}
            v = min(v, cfg.carina_v)

        v_c, gate = self._cath_gate(st["xtip_w"], st["xtip_c"], st["s_c"], safety_ok,
                                    st["vessel_clearance_at"], st.get("spatial"),
                                    self.cath_target(s_w), cfg.v_cath_max, v)
        action = np.array([[v, w], [float(v_c), 0.0]], float)
        self._account("push", w, v, float(v_c))
        log.update({"mode": "push", "v_cmd_wire": float(v), "omega_cmd_wire": float(w),
                    "v_cmd_cath": float(v_c), "cath_gate": gate, "speed_sel": sel})

        if self._push_anchor_s is None:
            self._push_anchor_s = s_w
            self._push_steps = 0
        else:
            self._push_steps += 1
            if self._push_steps >= cfg.stall_window:
                gain = s_w - self._push_anchor_s
                if gain < cfg.stall_min_arc_mm:
                    self._on_stall(st, s_w, gain, log)
                self._push_anchor_s = s_w
                self._push_steps = 0
        self._last_v = v
        return {"action": action, "log": log}

    # ------------------------------------------------------------------
    def _on_stall(self, st: Dict, s_w: float, gain: float, log: Dict) -> None:
        self.stall_events.append({
            "s_w": float(s_w), "gain_mm": float(gain),
            "lateral_mm": float(st["lateral_w"]),
            "tip": np.asarray(st["tip_w"], float).tolist(),
            "min_gap": (st.get("clearance") or {}).get("min_surface_gap")})
        if not (self.fail_positions and abs(s_w - self.fail_positions[-1]) < 0.30):
            self.fail_positions.append(float(s_w))
        self.level = min(self.level + 1, 4)
        self.recovering = True
        self.level_start_s = float(s_w)
        self.script = self._build_level(self.level)
        self.events.append({"event": "stall_detected", "s_w": s_w,
                            "level": int(self.level), "gain_mm": gain})
        log["mode"] = f"stall_detected_L{self.level}"
        self._push_anchor_s = None
        self._push_steps = 0

    def _eval_level(self, st: Dict, item: Dict, log: Dict) -> Dict:
        s_w = float(st["s_w"])
        gain = s_w - float(self.level_start_s or s_w)
        self.script.pop(0)
        self.recovery_events.append({
            "level": int(self.level), "name": item["name"],
            "s_start_mm": float(self.level_start_s or float("nan")),
            "s_end_mm": float(s_w), "gain_mm": float(gain),
            "lateral_mm": float(st["lateral_w"]),
            "ok": bool(gain >= 0.08)})
        self.events.append({"event": "recovery_eval", "level": int(self.level),
                            "name": item["name"], "gain_mm": float(gain)})
        if gain >= 0.08:
            self.level = 0
            self.recovering = False
            self.level_start_s = None
            self.script = []
            self._push_anchor_s = None
            self._push_steps = 0
            log.update({"mode": "recover_ok_settle", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                        "recovery_gain_mm": float(gain)})
            return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
        if (self.level >= 4 and item["name"] == "sweep3_eval" and gain < 0.08):
            self.stop_reason = "local_infeasible_after_all_levels"
        if not self.script:
            self.recovering = False
        log.update({"mode": f"recover_L{self.level}_continue",
                    "v_cmd_wire": 0.0, "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
        return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
