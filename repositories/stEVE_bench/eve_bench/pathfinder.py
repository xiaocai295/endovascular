"""L1 层：外部规划路径导入接口。

把 vascular_navigation（CA-DFR/LTTO）规划出的参考路径导进 stEVE 物理仿真：
    - 路径终点作为导航 target（替代 CenterlineRandom 的随机采样）
    - 完整路径保存在 path3d（tracking 坐标系），供 path-following 观测与
      follow_error 等指标使用

坐标约定：
    - 规划器输出单位为米（(N,3) float32），脑场景单位为毫米，默认按 path_unit="m" 乘 1000
    - 已验证 vascular_navigation 的 brain 场景与本仓库 branches.json 同坐标系，
      无需额外刚体变换（采样点距中心线云 mean 0.17mm / max 0.4mm）
    - 路径文件约定 path[0]=起点、path[-1]=终点（goal）；若实际相反，置 goal_at_end=False
"""
from typing import List, Optional
import json
import os
import random
import hashlib
from pathlib import Path
import numpy as np

from eve.intervention.target.target import Target
from eve.intervention.vesseltree import VesselTree
from eve.intervention.vesseltree.util.branch import BranchWithRadii
from eve.intervention.fluoroscopy import Fluoroscopy
from eve.util.coordtransform import vessel_cs_to_tracking3d, tracking3d_to_2d

# VIST (Magnusson & Pettersson 2026) §3.2：future 定义为路径上往前 25 个插值点 ≈ 0.5cm
FUTURE_LOOKAHEAD_MM = 5.0

ENDO_ROOT = Path(__file__).resolve().parents[3]
MANIFEST_SCHEMA = "reference_path_manifest_v2"


def _resolve_manifest_path(rel: str) -> Path:
    """manifest 路径必须相对于 endovascular 根目录，且不得越界。"""
    p = Path(rel)
    if p.is_absolute():
        raise ValueError(f"参考路径 manifest 不允许绝对路径: {rel}")
    if ".." in p.parts:
        raise ValueError(f"参考路径 manifest 不允许 '..': {rel}")
    full = (ENDO_ROOT / p).resolve()
    if ENDO_ROOT not in full.parents:
        raise ValueError(f"参考路径越出 endovascular 根目录: {rel} -> {full}")
    return full


def _sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _kappa_p95(path_mm: np.ndarray) -> float:
    seg = np.linalg.norm(np.diff(path_mm, axis=0), axis=1)
    if len(seg) < 3:
        return 0.0
    u = np.diff(path_mm, axis=0) / np.maximum(seg[:, None], 1e-12)
    t = np.vstack([u, u[-1]])
    du = t[2:] - t[:-2]
    li = (seg[1:] + seg[:-1]) / 2
    k = np.linalg.norm(du, axis=1) / (2 * np.maximum(li, 1e-12))
    return float(np.percentile(k, 95))


class ReferencePathFinder(Target):
    def __init__(
        self,
        vessel_tree: VesselTree,
        fluoroscopy: Fluoroscopy,
        threshold: float,
        path_file: str,
        path_unit: str = "m",
        goal_at_end: bool = True,
        lookahead_mm: float = FUTURE_LOOKAHEAD_MM,
    ) -> None:
        self.vessel_tree = vessel_tree
        self.fluoroscopy = fluoroscopy
        self.threshold = threshold
        # 存全 __init__ 参数：eve ConfigHandler 序列化按 __init__ 签名逐个 getattr
        self.path_file = path_file
        self.path_unit = path_unit
        self.goal_at_end = goal_at_end
        if lookahead_mm <= 0:
            raise ValueError(f"lookahead_mm 必须为正数，实际 {lookahead_mm}")
        self.lookahead_mm = lookahead_mm
        self.reached = False
        self.coordinates3d = np.zeros((3,), dtype=np.float32)
        self.use_wire_tip = True

        path = np.load(path_file).astype(np.float32)
        if path.ndim != 2 or path.shape[1] != 3:
            raise ValueError(f"参考路径应为 (N,3)，实际 {path.shape}: {path_file}")
        if path_unit == "m":
            path = path * 1000.0
        elif path_unit != "mm":
            raise ValueError(f"path_unit 只支持 'm'/'mm'，实际 {path_unit!r}")
        if not np.all(np.isfinite(path)):
            raise ValueError(f"参考路径含 NaN/Inf: {path_file}")
        if len(path) < 2:
            raise ValueError(f"参考路径点数不足: {path.shape}: {path_file}")
        _seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
        if float(_seg.min()) <= 1e-9:
            raise ValueError(f"参考路径含重复点/零长度段: {path_file}")
        if not goal_at_end:
            path = path[::-1]
        # vessel 坐标系（mm），延迟到 reset 再转 tracking（此时 fluoroscopy.image_center 已就绪）
        self._path_vessel_cs = path
        # 完整参考路径（tracking 坐标系），reset 后可用
        self.path3d: Optional[np.ndarray] = None
        # 路径几何（tracking 系，reset 时计算）与半径（vessel 系，首次 reset 挂接后缓存）
        self.path_s: Optional[np.ndarray] = None  # (N,) 累计弧长 mm
        self.path_tangents: Optional[np.ndarray] = None  # (N,3) 单位切向 u_i
        self.path_curvature: Optional[np.ndarray] = None  # (N,) 曲率 1/mm
        self.path_normals: Optional[np.ndarray] = None  # (N,3)
        self.path_binormals: Optional[np.ndarray] = None  # (N,3)
        self.path_radii: Optional[np.ndarray] = None  # (N,) 最近中心线点半径 mm
        self.future_index: Optional[np.ndarray] = None  # (N,) 往前 5mm 的点索引

    @property
    def coordinates2d(self) -> np.ndarray:
        return tracking3d_to_2d(self.coordinates3d)

    def reset(self, episode_nr: int = 0, seed: Optional[int] = None) -> None:
        # field_of_view=None：保留全部路径点，不做视窗裁剪
        self.path3d = vessel_cs_to_tracking3d(
            self._path_vessel_cs,
            self.fluoroscopy.image_rot_zx,
            self.fluoroscopy.image_center,
            None,
        )
        self.coordinates3d = self.path3d[-1]
        self.reached = False
        self._pathfollow_projection = None
        if self.path_radii is None:
            self.path_radii = self._attach_radii()
        self._compute_geometry()

    def get_reset_state(self):
        state = super().get_reset_state()
        state["path3d"] = self.path3d
        return state

    def closest_index(self, points: np.ndarray) -> np.ndarray:
        """tracking 系点 (…,3) 到路径最近点索引 (…,)。"""
        points = np.asarray(points, dtype=np.float32)
        diff = points[..., None, :] - self.path3d
        return np.argmin(np.linalg.norm(diff, axis=-1), axis=-1)

    def closest_index_continuous(
        self,
        points: np.ndarray,
        previous_indices: Optional[np.ndarray],
        max_arc_step_mm: float = 6.0,
    ) -> np.ndarray:
        """在上一步投影的局部弧长窗口内找最近点，避免自接近路径段间跳变。"""
        points = np.asarray(points, dtype=np.float32)
        scalar = points.ndim == 1
        flat_points = points.reshape(-1, 3)
        if previous_indices is None:
            previous = np.full(len(flat_points), -1, dtype=np.int64)
        else:
            previous = np.broadcast_to(
                np.asarray(previous_indices, dtype=np.int64), points.shape[:-1]
            ).reshape(-1)
        indices = np.empty(len(flat_points), dtype=np.int64)
        for j, (point, prev) in enumerate(zip(flat_points, previous)):
            if prev < 0:
                lo, hi = 0, len(self.path3d)
            else:
                prev_s = float(self.path_s[int(prev)])
                lo = int(np.searchsorted(self.path_s, prev_s - max_arc_step_mm, side="left"))
                hi = int(np.searchsorted(self.path_s, prev_s + max_arc_step_mm, side="right"))
                hi = max(lo + 1, hi)
            distances = np.linalg.norm(self.path3d[lo:hi] - point, axis=-1)
            indices[j] = lo + int(np.argmin(distances))
        return int(indices[0]) if scalar else indices.reshape(points.shape[:-1])

    def _attach_radii(self) -> np.ndarray:
        """每个路径点挂接最近中心线点的血管半径（vessel 系，与旋转无关）。"""
        pts, radii = [], []
        for name in self.vessel_tree.keys():
            branch = self.vessel_tree[name]
            if isinstance(branch, BranchWithRadii):
                pts.append(branch.coordinates)
                radii.append(branch.radii)
        pts = np.vstack(pts).astype(np.float32)
        radii = np.concatenate(radii).astype(np.float32)
        # 分块最近邻，避免 (N,M) 大矩阵
        out = np.empty(len(self._path_vessel_cs), dtype=np.float32)
        for lo in range(0, len(self._path_vessel_cs), 512):
            block = self._path_vessel_cs[lo : lo + 512]
            d2 = ((block[:, None, :] - pts[None, :, :]) ** 2).sum(axis=-1)
            out[lo : lo + 512] = radii[np.argmin(d2, axis=1)]
        return out

    def _compute_geometry(self) -> None:
        """切向/曲率/法向/副法向/弧长/future 索引（VIST §3.2 式 3.1-3.6）。"""
        P = self.path3d
        seg = P[1:] - P[:-1]
        seg_len = np.linalg.norm(seg, axis=-1)  # (N-1,)
        seg_len_safe = np.maximum(seg_len, 1e-9)
        u = seg / seg_len_safe[:, None]
        tangents = np.vstack([u, u[-1]])  # 末端延用最后一段切向

        self.path_s = np.concatenate([[0.0], np.cumsum(seg_len)]).astype(np.float32)
        self.path_tangents = tangents.astype(np.float32)

        # 曲率 κ_i = |u_{i+1} - u_{i-1}| / (2 l_i)，l_i 取相邻两段平均间距；端点沿用邻值
        kappa = np.zeros(len(P), dtype=np.float32)
        if len(P) > 2:
            du = tangents[2:] - tangents[:-2]
            l_i = (seg_len[1:] + seg_len[:-1]) / 2.0
            kappa[1:-1] = np.linalg.norm(du, axis=-1) / (2.0 * np.maximum(l_i, 1e-9))
            kappa[0] = kappa[1]
            kappa[-1] = kappa[-2]
        self.path_curvature = kappa

        # 法向 n_i = normalize(u_{i+1} - u_i)；直身段（|Δu|≈0）延用前一个法向
        normals = np.zeros_like(tangents)
        prev_n = np.array([1.0, 0.0, 0.0])
        if abs(np.dot(prev_n, tangents[0])) > 0.9:
            prev_n = np.array([0.0, 1.0, 0.0])
        prev_n = prev_n - np.dot(prev_n, tangents[0]) * tangents[0]
        prev_n /= np.linalg.norm(prev_n)
        for i in range(len(P) - 1):
            dn = tangents[i + 1] - tangents[i]
            norm_dn = np.linalg.norm(dn)
            if norm_dn > 1e-6:
                prev_n = dn / norm_dn
            normals[i] = prev_n
        normals[-1] = normals[-2] if len(P) > 1 else prev_n
        self.path_normals = normals.astype(np.float32)
        self.path_binormals = np.cross(tangents, normals).astype(np.float32)

        # future 索引：弧长上往前 lookahead_mm 的第一个点
        fut = np.searchsorted(
            self.path_s, self.path_s + self.lookahead_mm, side="left"
        )
        self.future_index = np.clip(fut, 0, len(P) - 1).astype(np.int64)


class ReferencePathSet(ReferencePathFinder):
    """多条参考路径的集合，每次 reset 采样一条作为本 episode 的导航路径。

    用法与 ReferencePathFinder 一致（是其子类，L2 观测/奖励栈直接生效），
    区别仅在 reset 时从集合中换一条路径：
        - seed 不为 None（eval）：用 Random(seed) 采样，同一 seed 恒定对应同一条路径
        - seed 为 None（train）：用内部持续演进的 rng 采样，行为同 CenterlineRandom

    train/val 切分：按分支名排序后用 Random(split_seed) 洗牌，前 n_val 条归 val，
    其余归 train；train/val 进程只要 split_seed 一致即拿到互斥集合。
    """

    def __init__(
        self,
        vessel_tree: VesselTree,
        fluoroscopy: Fluoroscopy,
        threshold: float,
        manifest_file: str,
        split: str = "train",
        n_val: Optional[int] = None,
        split_seed: int = 42,
        path_unit: Optional[str] = None,
        goal_at_end: bool = True,
        lookahead_mm: float = FUTURE_LOOKAHEAD_MM,
    ) -> None:
        self.vessel_tree = vessel_tree
        self.fluoroscopy = fluoroscopy
        self.threshold = threshold
        # 存全 __init__ 参数：eve ConfigHandler 序列化按 __init__ 签名逐个 getattr
        self.manifest_file = manifest_file
        self.split = split
        self.n_val = n_val
        self.split_seed = split_seed
        self.path_unit = path_unit
        self.goal_at_end = goal_at_end
        if lookahead_mm <= 0:
            raise ValueError(f"lookahead_mm 必须为正数，实际 {lookahead_mm}")
        self.lookahead_mm = lookahead_mm
        self.reached = False
        self.coordinates3d = np.zeros((3,), dtype=np.float32)
        self.use_wire_tip = True
        self.path_s: Optional[np.ndarray] = None
        self.path_tangents: Optional[np.ndarray] = None
        self.path_curvature: Optional[np.ndarray] = None
        self.path_normals: Optional[np.ndarray] = None
        self.path_binormals: Optional[np.ndarray] = None
        self.path_radii: Optional[np.ndarray] = None
        self.future_index: Optional[np.ndarray] = None

        with open(manifest_file, encoding="utf-8") as f:
            manifest = json.load(f)
        if not isinstance(manifest, dict) or manifest.get("schema_version") != MANIFEST_SCHEMA:
            raise ValueError(
                f"参考路径 manifest 必须是 {MANIFEST_SCHEMA}（旧 list 格式不再支持，"
                f"避免单位/来源不明）: {manifest_file}"
            )
        manifest_units = manifest.get("units")
        if manifest_units not in ("m", "mm"):
            raise ValueError(f"manifest units 必须是 'm'/'mm'，实际 {manifest_units!r}: {manifest_file}")
        if path_unit is None:
            self.path_unit = manifest_units
        elif path_unit != manifest_units:
            raise ValueError(
                f"path_unit={path_unit!r} 与 manifest units={manifest_units!r} 不一致: {manifest_file}"
            )
        else:
            self.path_unit = path_unit
        if "path_kind" not in manifest or "ca_dfr_optimized" not in manifest:
            raise ValueError(f"manifest 缺少 path_kind / ca_dfr_optimized: {manifest_file}")
        self.path_kind = str(manifest["path_kind"])
        self.ca_dfr_optimized = bool(manifest["ca_dfr_optimized"])
        self.manifest_sha256 = _sha256_file(Path(manifest_file))
        kappa_limit = manifest.get("curvature_constraint", {}).get("kappa_p95_1_per_mm_max")

        entries = [e for e in manifest.get("paths", []) if e.get("status") == "ok"]
        if not entries:
            raise ValueError(f"manifest 里没有 status==ok 的路径: {manifest_file}")
        for e in entries:
            for field in ("branch", "out", "goal_mm", "n_points", "sha256"):
                if field not in e:
                    raise ValueError(f"manifest 条目缺少 {field!r}: {e.get('branch')}: {manifest_file}")
            if bool(e.get("ca_dfr_optimized", self.ca_dfr_optimized)) != self.ca_dfr_optimized:
                raise ValueError(f"manifest 内 path_kind 混用: {e['branch']} ({manifest_file})")
        entries.sort(key=lambda e: e["branch"])  # 稳定顺序，跨进程可复现
        order = list(range(len(entries)))
        random.Random(split_seed).shuffle(order)
        n_val = n_val if n_val is not None else max(1, round(len(entries) * 0.2))
        val_idx = set(order[:n_val])
        if split == "train":
            chosen = [e for i, e in enumerate(entries) if i not in val_idx]
        elif split == "val":
            chosen = [e for i, e in enumerate(entries) if i in val_idx]
        elif split == "all":
            # 显式 train/val manifest 模式：manifest 已经分好，不再二次切分。
            chosen = entries
        else:
            raise ValueError(f"split 只支持 'train'/'val'/'all'，实际 {split!r}")
        if not chosen:
            raise ValueError(f"split={split} 后集合为空（共 {len(entries)} 条，n_val={n_val}）")

        self.entries: List[dict] = chosen
        self._exit_arcs = [
            e.get("exit_arc_mm", float("inf")) for e in chosen
        ]
        # 干预在 reset 前设置（见 cerebrovascular._randomize_insertion）：
        # 只允许"出口弧长 >= 该值"的路径，保证随机插入点必然位于所选参考路径上
        # （路径前段 = 主支中心线，插入点在其上 ⇒ 起终点对必然可达）。
        self.min_progress_arc_mm = 0.0
        self._paths_vessel_cs: List[np.ndarray] = []
        for e in chosen:
            p = _resolve_manifest_path(e["out"])
            if not p.exists():
                raise ValueError(f"参考路径不存在（拒绝任何回退）: {p}")
            actual_sha = _sha256_file(p)
            if actual_sha != e["sha256"]:
                raise ValueError(f"参考路径 SHA256 不匹配: {p} ({actual_sha} != {e['sha256']})")
            arr = np.load(p)
            if arr.ndim != 2 or arr.shape[1] != 3 or arr.shape[0] != int(e["n_points"]):
                raise ValueError(
                    f"参考路径形状与 manifest 不符: {p} shape={arr.shape} n_points={e['n_points']}"
                )
            path = arr.astype(np.float64)
            if manifest_units == "m":
                path = path * 1000.0
            if not np.all(np.isfinite(path)):
                raise ValueError(f"参考路径含 NaN/Inf: {p}")
            if goal_at_end:
                expected = path[-1]
            else:
                expected = path[0]
            goal = np.asarray(e["goal_mm"], dtype=np.float64)
            if np.linalg.norm(expected - goal) > 2.0:
                raise ValueError(
                    f"参考路径终点与 manifest goal_mm 不一致（单位或文件错误）: "
                    f"{e['branch']} 差 {np.linalg.norm(expected - goal):.2f} mm"
                )
            seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
            if len(seg) and seg.min() < 1e-9:
                raise ValueError(f"参考路径含重复点: {p}")
            if kappa_limit is not None:
                k95 = _kappa_p95(path)
                if k95 > float(kappa_limit) * 1.001:
                    raise ValueError(
                        f"参考路径 kappa_p95={k95:.3f} 超过 manifest 约束 {kappa_limit}: {p}"
                    )
            if not goal_at_end:
                path = path[::-1]
            self._paths_vessel_cs.append(path.astype(np.float32))

        self._radii_cache = {}  # 每条路径的半径挂接只算一次
        self._rng = random.Random()
        self._active: Optional[int] = None
        self._path_vessel_cs: Optional[np.ndarray] = None

    @property
    def active_branch(self) -> Optional[str]:
        """当前 episode 使用的路径所属分支名（调试用）。"""
        if self._active is None:
            return None
        return self.entries[self._active]["branch"]

    @property
    def n_paths(self) -> int:
        return len(self._paths_vessel_cs)

    def reset(self, episode_nr: int = 0, seed: Optional[int] = None) -> None:
        rng = random.Random(seed) if seed is not None else self._rng
        allowed = [
            i for i, exit_arc in enumerate(self._exit_arcs)
            if exit_arc >= self.min_progress_arc_mm
        ]
        if not allowed:
            # 正常不会发生（插入弧长上限已按最小出口弧长裁剪）；数据异常时退回全量
            allowed = list(range(len(self._paths_vessel_cs)))
        self._active = allowed[rng.randrange(len(allowed))]
        self._path_vessel_cs = self._paths_vessel_cs[self._active]
        self.path_radii = self._radii_cache.get(self._active)  # 命中缓存则跳过挂接
        super().reset(episode_nr, seed)
        self._radii_cache[self._active] = self.path_radii


def path_deviation(positions3d: np.ndarray, path3d: np.ndarray) -> np.ndarray:
    """轨迹点到参考路径的最近距离（mm），逐点返回。

    positions3d: (T,3) tracking 坐标系的 tip 轨迹；path3d: (N,3) 参考路径。
    """
    positions3d = np.atleast_2d(positions3d)
    diff = positions3d[:, None, :] - path3d[None, :, :]
    return np.linalg.norm(diff, axis=-1).min(axis=1)
