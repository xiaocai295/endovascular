"""简单的路径跟随脚本控制器：只控基端平移，不做旋转搜索。

wire: 沿参考路径推进；偏离 > 6 mm 时降速。
catheter: 跟随到 wire 插入量后方 lag mm。
"""
import numpy as np


class PathFollow:
    def __init__(self, path_mm, v_w=15.0, v_w_slow=8.0, lag_mm=40.0,
                 dev_limit_mm=12.0):
        self.path = np.asarray(path_mm, float)
        seg = np.diff(self.path, axis=0)
        self.seg_len = np.linalg.norm(seg, axis=1)
        self.s = np.concatenate([[0.0], np.cumsum(self.seg_len)])
        self.v_w = v_w
        self.v_w_slow = v_w_slow
        self.lag = lag_mm
        self.dev_limit = dev_limit_mm

    def project(self, p):
        a = self.path[:-1]
        ab = self.path[1:] - a
        den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
        t = np.clip(np.einsum("ij,ij->i", p[None, :] - a, ab) / den, 0.0, 1.0)
        q = a + t[:, None] * ab
        d = np.linalg.norm(p[None, :] - q, axis=1)
        k = int(np.argmin(d))
        arc = float(self.s[k] + t[k] * (self.s[k + 1] - self.s[k]))
        tan = ab[k] / max(self.seg_len[k], 1e-12)
        return float(d[k]), arc, tan

    def act(self, tip, ins):
        dist, arc, tan = self.project(np.asarray(tip, float))
        vw = self.v_w if dist < self.dev_limit else self.v_w_slow
        want_c = float(ins[0]) - self.lag
        vc = float(np.clip((want_c - float(ins[1])) / 0.132, 0.0, 40.0))
        act = np.array([[vw, 0.0], [vc, 0.0]], dtype=float)
        tag = {"arc": round(arc, 3), "dist": round(dist, 3),
               "vw": round(vw, 2), "vc": round(vc, 2)}
        return act, tag
