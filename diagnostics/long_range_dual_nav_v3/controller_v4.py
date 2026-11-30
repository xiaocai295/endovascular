"""长程双器械导航控制器 v4（v3 前缀行为不变 + 末段受阻协议）。

v4 相对 v3 的唯一增量（严格门控，s_w < endgame_from_s 时代码路径完全不变）：
1) 末段导管策略：仅在材料伸出 > endgame_exposure_min_mm 且导丝最近两步均有实质推进时，
   以“跟随导丝材料进给速率”的方式前进，绝不追小伸出量、绝不在导丝停滞时前推；
2) 末段受阻协议（替代 L1–L4 在末段的固定层级）：
   E0 双器械协同回撤 → 保持 → 滚转对准 → 导丝单独推进；
   E1 导丝单独回撤（更深）+ 单侧滚转扫描 + 推进；
   E2 导管回退（改变实际出口位置）+ 短回撤 + 推进；
   E3 小角度滚转抖动（wiggle）棘轮推进；
   E4+ 更深协同释放 + 长滚转扫描；
   每块用“本块内真实弧长增量”验收，成功即退出协议恢复常规推进。
3) 连续多个循环无机械响应时主动停止，保留证据，不空耗预算。

说明：v3 的 v_open / 分叉 / 滚转 / 恢复层参数与判定全部保留；末段协议不读取、不写回
任何物理状态，只输出两台器械的 (基端进给速度 mm/s, 基端滚转角速度 rad/s)。

原 v3 说明保留如下。

v3（在 v2 有效框架上增加分叉前局部协议）。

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
    # ---------------- v4：末段（进入 branch_131 深处）协议 ----------------
    endgame_from_s: float = 80.0          # 只有 s_w >= 该弧长才启用末段逻辑
    endgame_exposure_min_mm: float = 10.0  # 伸出量低于此值不再前推导管（不追小伸出）
    endgame_cath_max_v: float = 3.0        # 末段导管跟随速度上限 mm/s
    endgame_min_step_gain_mm: float = 0.02  # 导丝单步推进低于此值即冻结导管
    ego_push_v: float = 2.6
    ego_push_v_hi: float = 2.8
    ego_success_mm: float = 0.10           # 单块真实弧长增量验收阈值
    ego_max_cycles: int = 16
    ego_no_response_stop: int = 4          # 连续无响应循环数上限（停止并保留证据）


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
        # ---- v4 末段状态 ----
        self.prev_s_w: Optional[float] = None
        self.prev_xtip_w: Optional[float] = None
        self.last_gain = 0.0
        self.last_feed = 0.0
        self.gain_hist: List[float] = []
        self.endgame = False
        self.ego: Optional[Dict] = None
        self.ego_events: List[Dict] = []
        self.ego_cycles = 0
        self.ego_no_response = 0
        self.cath_hold_count = 0
        self.cath_follow_count = 0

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
    # v4：末段导管跟随 + 受阻协议
    # ------------------------------------------------------------------
    def _endgame_cath(self, st: Dict, v_w_cmd: float) -> Tuple[float, Dict]:
        """末段导管策略：只“跟随”，不“追赶”。

        起因（runC 实测）：runC 在 s≈82.9 处为把材料伸出量追到 4 mm，导管以 8.4–10 mm/s
        前推；同期导丝基端前推 4.42 mm 而远端净推进 −0.055 mm，导管前推 8.33 mm 反而把
        导丝尖端顶回去。因此末段改为：伸出量不足 10 mm 一律不前推；导丝最近两步没有
        实质推进时冻结导管；只有导丝在推进时按导丝材料进给速率跟随（保持伸出量）。
        """
        cfg = self.cfg
        e = float(st["xtip_w"] - st["xtip_c"])
        info = {"exposure_material_mm": e, "allowed": False, "reason": "",
                "mode": "endgame_follow"}
        if e <= cfg.endgame_exposure_min_mm:
            info["reason"] = "exposure_below_endgame_min"
            self.cath_hold_count += 1
            return 0.0, info
        if st.get("spatial") is not None and float(st["spatial"]) < cfg.min_spatial_mm:
            info["reason"] = "spatial_below_min"
            self.cath_hold_count += 1
            return 0.0, info
        if not bool(st.get("safety_ok")):
            info["reason"] = "safety_not_ok"
            self.cath_hold_count += 1
            return 0.0, info
        recent = self.gain_hist[-2:]
        if (not recent) or min(recent) < cfg.endgame_min_step_gain_mm:
            info["reason"] = "wire_not_advancing"
            self.cath_hold_count += 1
            return 0.0, info
        need = float(cfg.cath_radius_mm) + cfg.cath_clearance_margin_mm
        look = float(st["vessel_clearance_at"](st["s_c"], cfg.cath_lookahead_mm))
        info["clearance_ahead_mm"] = look
        info["clearance_required_mm"] = need
        if look < need:
            info["reason"] = "clearance_below_required"
            self.cath_hold_count += 1
            return 0.0, info
        room = float(st["xtip_w"] - cfg.min_exposed_mm - st["xtip_c"])
        if room <= 1e-9:
            info["reason"] = "min_exposed_limit"
            self.cath_hold_count += 1
            return 0.0, info
        rate = max(0.0, float(self.last_feed) / max(self.step_dt, 1e-9))
        v = min(rate, float(v_w_cmd) + 0.2, cfg.endgame_cath_max_v,
                room / max(self.step_dt, 1e-9))
        info.update({"allowed": v > 0.0,
                     "reason": "follow_feed" if v > 0.0 else "no_forward_cmd",
                     "feed_rate_mm_s": rate})
        if v > 0.0:
            self.cath_follow_count += 1
        else:
            self.cath_hold_count += 1
        return float(v), info

    def _ego_plan(self, cyc: int) -> List[Dict]:
        """末段受阻协议：每个块用块内真实弧长增量验收。"""
        cfg = self.cfg
        pv, pvh = cfg.ego_push_v, cfg.ego_push_v_hi
        if cyc == 0:
            return [
                {"name": "ego_coord_retract", "n": 3, "v_w": -2.5, "w_w": 0.0, "v_c": -2.5},
                {"name": "ego_hold", "n": 1, "v_w": 0.0, "w_w": 0.0, "v_c": 0.0},
                {"name": "ego_roll_align", "n": 3, "v_w": 0.0, "w_w": None, "v_c": 0.0},
                {"name": "ego_push_alone", "n": 5, "v_w": pv, "w_w": 0.0, "v_c": 0.0,
                 "eval": True},
            ]
        if cyc == 1:
            return [
                {"name": "ego_wire_retract", "n": 5, "v_w": -2.5, "w_w": 0.0, "v_c": 0.0},
                {"name": "ego_hold", "n": 1, "v_w": 0.0, "w_w": 0.0, "v_c": 0.0},
                {"name": "ego_roll_align", "n": 2, "v_w": 0.0, "w_w": None, "v_c": 0.0},
                {"name": "ego_push_alone", "n": 3, "v_w": pv, "w_w": 0.0, "v_c": 0.0,
                 "eval": True},
                {"name": "ego_sweep_pos", "n": 2, "v_w": 0.0, "w_w": cfg.pure_roll_omega,
                 "v_c": 0.0},
                {"name": "ego_push_alone", "n": 3, "v_w": pv, "w_w": 0.0, "v_c": 0.0,
                 "eval": True},
                {"name": "ego_sweep_neg", "n": 2, "v_w": 0.0, "w_w": -cfg.pure_roll_omega,
                 "v_c": 0.0},
                {"name": "ego_push_alone", "n": 3, "v_w": pv, "w_w": 0.0, "v_c": 0.0,
                 "eval": True},
            ]
        if cyc == 2:
            return [
                {"name": "ego_cath_retract", "n": 4, "v_w": 0.0, "w_w": 0.0, "v_c": -2.0},
                {"name": "ego_hold", "n": 1, "v_w": 0.0, "w_w": 0.0, "v_c": 0.0},
                {"name": "ego_wire_retract", "n": 2, "v_w": -2.0, "w_w": 0.0, "v_c": 0.0},
                {"name": "ego_hold", "n": 1, "v_w": 0.0, "w_w": 0.0, "v_c": 0.0},
                {"name": "ego_roll_align", "n": 2, "v_w": 0.0, "w_w": None, "v_c": 0.0},
                {"name": "ego_push_alone", "n": 5, "v_w": pvh, "w_w": 0.0, "v_c": 0.0,
                 "eval": True},
            ]
        if cyc == 3:
            return [
                {"name": "ego_wire_retract", "n": 2, "v_w": -2.0, "w_w": 0.0, "v_c": 0.0},
                {"name": "ego_hold", "n": 1, "v_w": 0.0, "w_w": 0.0, "v_c": 0.0},
                {"name": "ego_wiggle", "n": 8, "v_w": 2.4, "w_w": "wiggle", "v_c": 0.0},
                {"name": "ego_push_alone", "n": 3, "v_w": pv, "w_w": 0.0, "v_c": 0.0,
                 "eval": True},
            ]
        return [
            {"name": "ego_coord_retract_deep", "n": 5, "v_w": -3.0, "w_w": 0.0, "v_c": -2.0},
            {"name": "ego_hold", "n": 1, "v_w": 0.0, "w_w": 0.0, "v_c": 0.0},
            {"name": "ego_roll_align", "n": 3, "v_w": 0.0, "w_w": None, "v_c": 0.0},
            {"name": "ego_push_alone", "n": 6, "v_w": pvh, "w_w": 0.0, "v_c": 0.0,
             "eval": True},
            {"name": "ego_sweep_pos", "n": 3, "v_w": 0.0, "w_w": cfg.pure_roll_omega,
             "v_c": 0.0},
            {"name": "ego_push_alone", "n": 4, "v_w": pv, "w_w": 0.0, "v_c": 0.0,
             "eval": True},
            {"name": "ego_sweep_neg", "n": 3, "v_w": 0.0, "w_w": -cfg.pure_roll_omega,
             "v_c": 0.0},
            {"name": "ego_push_alone", "n": 4, "v_w": pv, "w_w": 0.0, "v_c": 0.0,
             "eval": True},
        ]

    def _ego_start(self, s_w: float, gain_last: float, lateral: float) -> None:
        cfg = self.cfg
        self.ego_cycles += 1
        cyc = self.ego_cycles - 1
        plan = self._ego_plan(cyc)
        self.ego = {"cycle": cyc, "plan": plan, "anchor_s": float(s_w),
                    "block_start_s": float(s_w), "max_s": float(s_w),
                    "wiggle_i": 0, "start_s": float(s_w)}
        self.ego_events.append({"event": "start", "cycle": int(cyc),
                                "s_w": float(s_w), "gain_mm": float(gain_last),
                                "lateral_mm": float(lateral),
                                "plan": [p["name"] for p in plan]})
        self.events.append({"event": "endgame_start", "cycle": int(cyc),
                            "s_w": float(s_w)})
        self.level = 0
        self.script = []
        self.recovering = False
        self._push_anchor_s = None
        self._push_steps = 0

    def _ego_exit(self, s_w: float, ok: bool, gain: float, tag: str) -> None:
        self.ego_events.append({"event": "exit" if ok else "block_eval",
                                "cycle": int(self.ego["cycle"]) if self.ego else -1,
                                "s_w": float(s_w), "gain_mm": float(gain),
                                "ok": bool(ok), "block": tag,
                                "anchor_mm": None if self.ego is None
                                else float(self.ego["anchor_s"])})
        if not ok:
            return
        self.ego_no_response = 0
        self.ego_cycles = 0   # 新位置的独立受阻事件重新从第 0 级协议评价
        self.ego = None
        self.level = 0
        self.recovering = False
        self.script = []
        self._push_anchor_s = None
        self._push_steps = 0
        self.events.append({"event": "endgame_recovered", "s_w": float(s_w),
                            "gain_mm": float(gain)})

    def _ego_step(self, st: Dict, err: Optional[float], log: Dict) -> Dict:
        cfg = self.cfg
        ego = self.ego
        s_w = float(st["s_w"])
        ego["max_s"] = max(float(ego["max_s"]), s_w)
        # ---- 块完成处理（动作前执行，只读取真实状态） ----
        while self.ego is not None and ego["plan"] and ego["plan"][0]["n"] <= 0:
            item = ego["plan"].pop(0)
            if item.get("eval"):
                gain = float(ego["max_s"]) - float(ego["block_start_s"])
                ok = gain >= cfg.ego_success_mm
                self._ego_exit(s_w, ok, gain, item["name"])
                if ok:
                    log.update({"mode": "ego_recovered_settle", "v_cmd_wire": 0.0,
                                "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                                "recovery_gain_mm": gain, "ego_cycle": ego["cycle"]})
                    return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float),
                            "log": log}
                # 失败：进入下一块
                ego = self.ego
                if ego is None:
                    break
                ego["block_start_s"] = float(ego["max_s"])
        if self.ego is None:
            # 已在上面退出（含成功 settle / 失败但无后继块）
            log.update({"mode": "ego_done_settle", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
            return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
        if not ego["plan"]:
            # 整个循环无成功块 → 计一次无响应循环，准备下一循环
            gain_cycle = float(ego["max_s"]) - float(ego["anchor_s"])
            cyc = int(ego["cycle"])
            self.ego_events.append({"event": "cycle_end", "cycle": cyc,
                                    "s_w": float(s_w), "gain_mm": float(gain_cycle),
                                    "no_response_streak": int(self.ego_no_response)})
            if gain_cycle < 0.05:
                self.ego_no_response += 1
            else:
                self.ego_no_response = 0
            self.ego = None
            if (self.ego_cycles >= cfg.ego_max_cycles
                    or self.ego_no_response >= cfg.ego_no_response_stop):
                self.stop_reason = ("endgame_no_mechanical_response"
                                    if self.ego_no_response >= cfg.ego_no_response_stop
                                    else "endgame_max_cycles")
                self.events.append({"event": "endgame_stop",
                                    "reason": self.stop_reason,
                                    "cycles": int(self.ego_cycles),
                                    "s_w": float(s_w)})
                log.update({"mode": "stopped", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
                return {"action": None, "log": log, "stop": self.stop_reason}
            self._ego_start(s_w, gain_cycle, float(st["lateral_w"]))
            log.update({"mode": f"ego_next_cycle{self.ego_cycles - 1}", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
            return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}

        # ---- 执行当前块的一个步 ----
        item = ego["plan"][0]
        item["n"] = int(item["n"]) - 1
        v_w = float(item["v_w"])
        w_w = item["w_w"]
        if w_w == "wiggle":
            ego["wiggle_i"] = int(ego["wiggle_i"]) + 1
            sgn = 1.0 if ((ego["wiggle_i"] - 1) // 2) % 2 == 0 else -1.0
            w_w = sgn * cfg.roll_gain * 2.0
        elif w_w is None:
            step_rad = 0.0 if err is None else float(np.clip(err * 0.8, -0.30, 0.30))
            w_w = float(np.clip(step_rad / self.step_dt,
                                -cfg.roll_omega_max, cfg.roll_omega_max)) * self.roll_sign
        w_w = float(w_w or 0.0)
        v_c = float(item["v_c"])
        self._account(item["name"], w_w, v_w, v_c)
        if v_w <= 0:
            self._push_anchor_s = None
            self._push_steps = 0
        log.update({"mode": f"ego[{ego['cycle']}]:{item['name']}",
                    "v_cmd_wire": v_w, "omega_cmd_wire": w_w, "v_cmd_cath": v_c,
                    "ego_cycle": int(ego["cycle"]),
                    "ego_anchor_mm": float(ego["anchor_s"]),
                    "ego_max_s_mm": float(ego["max_s"])})
        return {"action": np.array([[v_w, w_w], [v_c, 0.0]], float), "log": log}

    # ------------------------------------------------------------------
    def step(self, st: Dict) -> Dict:
        cfg = self.cfg
        s_w = float(st["s_w"])
        lateral = float(st["lateral_w"])
        safety_ok = bool(st.get("safety_ok", False))
        axis = st.get("axis")
        bend = st.get("bend")
        # ---- v4：单步推进/进给增量跟踪（只读本步状态） ----
        xtip_w = float(st["xtip_w"])
        if self.prev_s_w is not None:
            self.last_gain = s_w - float(self.prev_s_w)
        if self.prev_xtip_w is not None:
            self.last_feed = xtip_w - float(self.prev_xtip_w)
        self.prev_s_w = s_w
        self.prev_xtip_w = xtip_w
        self.gain_hist.append(float(self.last_gain))
        if len(self.gain_hist) > 4:
            self.gain_hist = self.gain_hist[-4:]
        self.endgame = bool(s_w >= cfg.endgame_from_s)
        desired, prealign_w = self.desired_dir(s_w)
        err = self.roll_error(axis, bend, desired)
        log = {"s_w": s_w, "lateral_mm": lateral, "desired_tangent": desired.tolist(),
               "roll_error_rad": err, "prealign_w": prealign_w,
               "recovering": bool(self.recovering), "level": int(self.level),
               "endgame": bool(self.endgame),
               "wire_gain_mm": float(self.last_gain),
               "wire_feed_mm": float(self.last_feed)}

        if self.stop_reason is not None:
            log["mode"] = "stopped"
            return {"action": None, "log": log, "stop": self.stop_reason}

        # 0) v4 末段受阻协议（优先于分叉重试/恢复层）
        if self.ego is not None:
            return self._ego_step(st, err, log)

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
        if self.endgame:
            v_c, gate = self._endgame_cath(st, v)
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
        # v4：末段受阻走专用协议，不沿用 L1–L4 的固定层级
        if self.endgame:
            log["mode"] = "stall_detected_endgame"
            self.stall_events.append({"event": "endgame_dispatch", "s_w": float(s_w),
                                      "gain_mm": float(gain), "level_legacy": int(self.level)})
            self._ego_start(s_w, gain, float(st["lateral_w"]))
            return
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
