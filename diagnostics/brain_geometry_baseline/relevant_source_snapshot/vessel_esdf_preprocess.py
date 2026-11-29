#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import sys
import time
import signal
import argparse
from scipy import ndimage as ndi
import traceback
import faulthandler
from dataclasses import dataclass
from pathlib import Path
from typing import Tuple, Optional
import numpy as np
import trimesh
# faulthandler：运行中可用 `kill -USR1 <PID>` 打印全线程栈
try:
    faulthandler.register(signal.SIGUSR1)
except Exception:
    pass

# 轻量计时打印
_T0 = [None]
def _tick(msg: str):
    now = time.perf_counter()
    if _T0[0] is None:
        print(f"[T0] {msg}")
    else:
        print(f"[T+{now - _T0[0]:.1f}s] {msg}")
    _T0[0] = now

# ESDF（唯一真值）：inside > 0, wall = 0, outside < 0

# ========== 配置 ==========
PROJECT_ROOT = Path(__file__).resolve().parents[3]
INPUT_STL  = str(PROJECT_ROOT / "data/raw/brain/brain_vascular.stl")
OUTPUT_DIR = str(PROJECT_ROOT / "data/processed/brain")
SAVE_OUTSIDE = False   # ★新增：默认不保存 outside.npy（太大且多数情况下没必要）
SAVE_LABELS  = False   # ★新增：默认不保存 labels.npy

VOXEL_SIZE   = 1.2e-4      # 0.1 mm（=100 µm）
PAD_MARGIN_VOX = 40.0      # 默认外扩 40 个体素（你可以再根据经验改）
WRITE_MHA    = False
WALL_CLEARANCE_VOX   = 1
# 调试：是否输出封口cap调试文件
MAX_DIM = 1200
ZERO_BAND_RATIO = 0.20   # 恢复原值

# === 窄带 ESDF 配置 ===
ESDF_BAND_MM = 2.0       # 只在 inside 内、距壁 <= 2mm 计算正距离（建议 1~3mm）
ESDF_OUTSIDE_TRUNC_M = 5.0e-4  # outside/未知区统一截断到 -0.5mm（与你现在一致）

# === ESDF 的“墙外推/墙变瘦”补偿（单位=体素）===
# 窄带版本里仍可用：等价于把“wall 位置”向内/外挪动一点（一般保持 0）
ESDF_WALL_OFFSET_VOX = 0.0

OUTSIDE_CONNECTIVITY = 6     # 外部洪泛采用 6-连通（更保守，避免吃掉贴壁的内腔）
# === 调试中间网格导出（默认关，按需开） ===
WRITE_DEBUG_MESHES = False


def _env_flag(name: str, default: bool = False) -> bool:
    raw = os.environ.get(name)
    if raw is None:
        return bool(default)
    value = raw.strip().lower()
    if value in {"1", "true", "yes", "on"}:
        return True
    if value in {"0", "false", "no", "off"}:
        return False
    raise ValueError(f"{name} must be one of 1/0, true/false, yes/no, or on/off")

# === 新增：不走命令行的“开口/闭口自适配”与盖片策略 ===
# 1) 自动盖片开关：True=若检测到开口则盖片；False=永不盖片
AUTO_CAPS = True
# 保持你原策略：仅盖最大的若干端口
CAP_TOPK = 2
# 3) 盖片厚度与最小端口半径的默认策略（可按需改）
CAP_THICK_M = 0.08e-3       # ≈0.08 mm 厚
CAP_INFLATE = 1.08          # 半径微膨胀
# 4) 网格补洞阈值（毫米；设为 None 或 <0 表示尽量补所有孔）
HOLE_DIAM_MM = 0.3

@dataclass
class GridSpec:
    origin: np.ndarray   # (3,) meters
    voxel:  float
    shape:  Tuple[int,int,int]  # (Z,Y,X)
    @property
    def spacing_zyx(self): return (self.voxel, self.voxel, self.voxel)

# ========== 小工具 ==========
def _ensure_dir(p: str):
    os.makedirs(p, exist_ok=True)

# 生成球形结构元，用于闭运算/膨胀等形态学处理
def _se_ball(r: int) -> np.ndarray:
    if r <= 0: return np.array([[[1]]], dtype=bool)
    zz,yy,xx = np.ogrid[-r:r+1, -r:r+1, -r:r+1]
    return (zz*zz + yy*yy + xx*xx) <= (r*r)

def _neighbor_offsets(connectivity: int):
    """生成 6/18/26 邻域偏移 list[(dz,dy,dx)]。"""
    conn = int(connectivity)
    offs = []
    for dz in (-1,0,1):
        for dy in (-1,0,1):
            for dx in (-1,0,1):
                if dz == dy == dx == 0:
                    continue
                m = abs(dz) + abs(dy) + abs(dx)
                if (conn == 6  and m == 1) or (conn == 18 and m in (1,2)) or (conn == 26):
                    offs.append((dz,dy,dx))
    return offs

# ========== 读 STL（稳健版）预处理  体素化 ==========
# 稳健读取 STL（多后备路径）+ 轻量清洗 + 给 AABB
def _load_mesh_and_bounds_strict(stl_path: str):
    if not os.path.isfile(stl_path):
        raise FileNotFoundError(f"指定的 STL 不存在: {stl_path}")
    def _as_trimesh(m):
        if hasattr(m, "geometry"):  
            parts = [g for g in m.geometry.values() if isinstance(g, trimesh.Trimesh)]
            return trimesh.util.concatenate(parts) if parts else None
        return m if isinstance(m, trimesh.Trimesh) else None
    mesh = None; err = None
    try: mesh = _as_trimesh(trimesh.load(stl_path, force='mesh'))
    except Exception as e: err = e
    if mesh is None or mesh.vertices.size==0 or mesh.faces.size==0:
        try: mesh = _as_trimesh(trimesh.load_mesh(stl_path, file_type='stl', process=False))
        except Exception as e2:
            if err is None: err = e2
    if mesh is None or mesh.vertices.size==0 or mesh.faces.size==0:
        try:
            from stl import mesh as npstl
            m = npstl.Mesh.from_file(stl_path, speedups=True)
            tri_verts = m.vectors.reshape(-1,3)
            vt = tri_verts.view([('x', tri_verts.dtype), ('y', tri_verts.dtype), ('z', tri_verts.dtype)])
            uniq, idx, inv = np.unique(vt, return_index=True, return_inverse=True)
            vertices = tri_verts[idx]; faces = inv.reshape(-1,3)
            mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
        except Exception as e3:
            raise RuntimeError(f"STL 解析失败，可能损坏/非三角网格。\ntri_err={err}\nnpstl_err={e3}")
    # 轻量清洗（仅用你环境里可用的 API）
    try:
        if hasattr(mesh, "unique_faces"): mesh.update_faces(mesh.unique_faces())
        elif hasattr(mesh, "remove_duplicate_faces"): mesh.remove_duplicate_faces()
        if hasattr(mesh, "nondegenerate_faces"):
            mask = mesh.nondegenerate_faces(); 
            if mask is not None: mesh.update_faces(mask)
        elif hasattr(mesh, "remove_degenerate_faces"):
            mesh.remove_degenerate_faces()
        if hasattr(mesh, "remove_unreferenced_vertices"): mesh.remove_unreferenced_vertices()
        if hasattr(mesh, "remove_nonmanifold_edges"):
            mesh.remove_nonmanifold_edges()
        if hasattr(mesh, "fix_normals"): mesh.fix_normals()
    except Exception as e:
        raise RuntimeError(f"STL mesh cleaning failed: {stl_path}") from e
    if mesh.vertices.size==0 or mesh.faces.size==0:
        raise RuntimeError("STL 清洗后为空：请导出为三角网格 STL（二进制更稳）。")
    if not np.all(np.isfinite(mesh.vertices)):
        raise ValueError(f"STL contains non-finite vertex coordinates: {stl_path}")
    aabb_min = mesh.vertices.min(axis=0).astype(np.float64)
    aabb_max = mesh.vertices.max(axis=0).astype(np.float64)
    return mesh, aabb_min, aabb_max

# 按 AABB+voxel+pad 生成 GridSpec；尺寸过大时自适应放大 voxel
def make_grid_from_mesh_with_limits(
    mesh,
    voxel: float,
    pad_margin_vox: float = PAD_MARGIN_VOX,
    max_dim: int = MAX_DIM,
    assume_mm_if_ext_gt_m: float = 2.0
):
    """
    仅使用体素数进行外扩：pad_margin_vox（单位=个体素）
    - 若触发最大维约束导致体素变大，会用“新的体素尺寸”重新计算外扩，
      从而保证外扩始终是 pad_margin_vox 个体素。
    返回: (GridSpec, v_used)
    """
    # 读取边界，并做单位自检
    bmin, bmax = mesh.bounds
    ext_raw = bmax - bmin
    if assume_mm_if_ext_gt_m is not None and float(ext_raw.max()) >= assume_mm_if_ext_gt_m:
        if not _env_flag("GVE_ALLOW_AUTO_MM_SCALE", False):
            raise ValueError(
                f"AABB long side is {float(ext_raw.max()):.3f} in declared metre coordinates; "
                "this looks like millimetre input. Convert the source explicitly, or set "
                "GVE_ALLOW_AUTO_MM_SCALE=1 to authorize the recorded mm-to-m conversion."
            )
        print(f"[UNIT] AABB 长边={float(ext_raw.max()):.3f}，按显式授权整体缩放 1e-3（mm→m）.")
        mesh.apply_scale(1e-3)
        bmin, bmax = mesh.bounds
        ext_raw = bmax - bmin

    # 第一次按输入体素估算网格尺寸（仅用于判断是否需要放大体素）
    v_used = float(voxel)

    # 为了保证至少有 3 个体素的稳定 pad（极小体素时的兜底）
    pad_vox = max(float(pad_margin_vox), 3.0)

    # 先用当前 v_used 计算 pad 与体素数，判断是否超限
    pad_m = pad_vox * v_used
    pmin = bmin - pad_m
    pmax = bmax + pad_m
    ext = pmax - pmin
    nx = int(np.ceil(ext[0] / v_used)) + 1
    ny = int(np.ceil(ext[1] / v_used)) + 1
    nz = int(np.ceil(ext[2] / v_used)) + 1
    m0 = max(nx, ny, nz)

    # 如果超出最大维，放大体素
    if m0 > int(max_dim):
        if not _env_flag("GVE_ALLOW_AUTO_VOXEL_RESIZE", False):
            raise ValueError(
                f"requested voxel size would create maximum grid dimension {m0}, above {max_dim}; "
                "choose the voxel size explicitly or set GVE_ALLOW_AUTO_VOXEL_RESIZE=1 "
                "to authorize automatic resolution reduction"
            )
        scale = m0 / float(max_dim)
        v_used *= scale
        print(f"[GRID] 按显式授权将 voxel 从 {voxel:g} m 放大为 {v_used:g} m。")

        pad_m = pad_vox * v_used
        pmin = bmin - pad_m
        pmax = bmax + pad_m
        ext = pmax - pmin
        nx = int(np.ceil(ext[0] / v_used)) + 1
        ny = int(np.ceil(ext[1] / v_used)) + 1
        nz = int(np.ceil(ext[2] / v_used)) + 1

    print(
        f"[GRID] ext=({ext[0]:.6f},{ext[1]:.6f},{ext[2]:.6f}) m | "
        f"voxel={v_used:g} m | pad={pad_vox:g} vox ({pad_m:.6f} m) | "
        f"shape=(Z={nz},Y={ny},X={nx})"
    )
    grid = GridSpec(origin=pmin.astype(np.float64), voxel=v_used, shape=(nz, ny, nx))
    return grid, v_used


# 解封体素盒边界，防止把外部不小心封死
def unseal_borders(occ: np.ndarray, margin: int = 1) -> np.ndarray:
    Z,Y,X = occ.shape
    if margin>0:
        occ[:margin,:,:]=False; occ[-margin:,:,:]=False
        occ[:,:margin,:]=False; occ[:,-margin:,:]=False
        occ[:,:,:margin]=False; occ[:,:,-margin:]=False
    return occ

# 把三角网格栅格化成壁薄壳（支持 Open3D 或采样回退）
def triangle_mesh_to_occupancy_shell(mesh, grid: GridSpec, closing_radius: int = 1) -> np.ndarray:
    occ = np.zeros(grid.shape, dtype=bool)
    try:
        import open3d as o3d
        o3d_mesh = o3d.geometry.TriangleMesh(
            o3d.utility.Vector3dVector(mesh.vertices.astype(np.float64)),
            o3d.utility.Vector3iVector(mesh.faces.astype(np.int32))
        )
        o3d_mesh.compute_vertex_normals()
        vg = o3d.geometry.VoxelGrid.create_from_triangle_mesh(o3d_mesh, voxel_size=float(grid.voxel))
        has_center = hasattr(vg, "get_voxel_center_coordinate")
        # 兼容旧版属性名
        vg_origin = np.array(getattr(vg, "origin", [0.0, 0.0, 0.0]), dtype=float)
        vg_vsize  = float(getattr(vg, "voxel_size", float(grid.voxel)))

        for v in vg.get_voxels():
            if has_center:
                center = vg.get_voxel_center_coordinate(v.grid_index)
            else:
                idx = np.array(v.grid_index, dtype=float)
                center = vg_origin + (idx + 0.5) * vg_vsize

            gx = int(np.floor((center[0]-grid.origin[0]) / grid.voxel))
            gy = int(np.floor((center[1]-grid.origin[1]) / grid.voxel))
            gz = int(np.floor((center[2]-grid.origin[2]) / grid.voxel))
            if not (0 <= gz < grid.shape[0] and 0 <= gy < grid.shape[1] and 0 <= gx < grid.shape[2]):
                raise ValueError(
                    "Open3D voxel center lies outside the configured grid; "
                    "check mesh units, bounds, and padding"
                )
            occ[gz,gy,gx] = True

    except Exception as e:
        if not _env_flag("GVE_ALLOW_MESH_SAMPLING_FALLBACK", False):
            raise RuntimeError(
                "Open3D mesh voxelization failed. Install/fix Open3D, or set "
                "GVE_ALLOW_MESH_SAMPLING_FALLBACK=1 to explicitly authorize the "
                "approximate surface-sampling backend."
            ) from e
        print("[mesh->occ] 按显式授权改用面采样：", e)
        area = mesh.area if hasattr(mesh, 'area') else 0.0
        npts = max(200000, int(area / (grid.voxel*grid.voxel) * 2))
        try:
            pts = mesh.sample(npts)
        except Exception:
            from trimesh.sample import sample_surface
            pts, _ = sample_surface(mesh, npts)
        rel = (pts - grid.origin[None,:]) / grid.voxel
        idx = np.floor(rel[:, [2,1,0]]).astype(int)
        shape = np.asarray(grid.shape, dtype=int)
        if np.any(idx < 0) or np.any(idx >= shape[None, :]):
            raise ValueError(
                "sampled mesh point lies outside the configured grid; "
                "check mesh units, bounds, and padding"
            )
        occ[idx[:,0], idx[:,1], idx[:,2]] = True
    if closing_radius > 0:
        occ = ndi.binary_closing(occ, structure=_se_ball(int(closing_radius)))
    occ = unseal_borders(occ, margin=1)
    return occ

# === 诊断 A1：用 VTK 严格统计开口边（针对 mesh_open，未填洞的原始网格）===
def _vtk_boundary_report(mesh_tm, tag="open_raw", outdir=None):
    try:
        import vtk
        from vtk.util.numpy_support import vtk_to_numpy
        import numpy as np, os

        # trimesh -> vtkPolyData
        V = mesh_tm.vertices.astype(np.float64)
        F = mesh_tm.faces.astype(np.int64)
        pts = vtk.vtkPoints(); pts.SetNumberOfPoints(len(V))
        for i,(x,y,z) in enumerate(V): pts.SetPoint(i, float(x), float(y), float(z))
        cells = vtk.vtkCellArray()
        for a,b,c in F:
            tri = vtk.vtkTriangle()
            tri.GetPointIds().SetId(0,int(a)); tri.GetPointIds().SetId(1,int(b)); tri.GetPointIds().SetId(2,int(c))
            cells.InsertNextCell(tri)
        poly = vtk.vtkPolyData(); poly.SetPoints(pts); poly.SetPolys(cells)

        # 轻清洗 + 统一拓扑（避免重复点导致环断裂）
        clean = vtk.vtkCleanPolyData(); clean.SetInputData(poly); clean.SetTolerance(1e-6); clean.Update()
        tri   = vtk.vtkTriangleFilter(); tri.SetInputConnection(clean.GetOutputPort()); tri.Update()
        poly_ok = tri.GetOutput()

        # 提取边界边（开口）
        feat = vtk.vtkFeatureEdges()
        feat.BoundaryEdgesOn(); feat.FeatureEdgesOff(); feat.NonManifoldEdgesOn(); feat.ManifoldEdgesOff()
        feat.SetInputData(poly_ok); feat.Update()
        boundary = feat.GetOutput()
        n_edges = boundary.GetNumberOfCells()

        # 把边界折线“串起来”以得到环近似
        stripper = vtk.vtkStripper()
        stripper.SetInputData(boundary)
        stripper.Update()
        lines = stripper.GetOutput()

        n_lines = lines.GetNumberOfCells()
        lens = []
        for i in range(n_lines):
            idl = vtk.vtkIdList()
            lines.GetCellPoints(i, idl)
            lens.append(idl.GetNumberOfIds())
        lens = np.array(lens, dtype=int) if lens else np.zeros((0,), int)

        # 导出调试 VTP
        if outdir:
            w = vtk.vtkXMLPolyDataWriter()
            w.SetFileName(os.path.join(outdir, f"debug_boundary_edges_{tag}.vtp"))
            w.SetInputData(boundary); w.Write()
            w2 = vtk.vtkXMLPolyDataWriter()
            w2.SetFileName(os.path.join(outdir, f"debug_boundary_lines_{tag}.vtp"))
            w2.SetInputData(lines); w2.Write()

        print(f"[VTK-BDR][{tag}] boundary_edges={int(n_edges)}  lines={int(n_lines)}  line_len_stats={ (int(lens.min()) if lens.size else 0, int(lens.max()) if lens.size else 0) }")
        return int(n_edges), int(n_lines), lens
    except Exception as e:
        print(f"[VTK-BDR][{tag}][WARN]: {e}")
        return -1, -1, np.zeros((0,), int)

 # === 网格补洞与体素端口盖片 ===       
# 网格层补洞；VTK 失败时仅在显式授权后使用 Python 兼容实现。
def mesh_fill_holes_auto(
    mesh_trimesh,
    *,
    max_hole_diam_mm: Optional[float] = 0.8,   # 仅补小孔（单位=mm）
    prefer_vtk: bool = True,):
    """
    在三角网格层自动检测并填补“直径不超过 max_hole_diam_mm 的孔”（单位=毫米），
    返回 (mesh_filled, info)。不生成 cap；端口盖片由几何环盖函数负责。
    注意：内部一律换算到“米”（与网格几何单位一致）再传给 VTK。
    """
    import trimesh as tm

    def _vtk_fill(mesh_in: "tm.Trimesh", max_diam_mm: Optional[float]):
        import vtk
        from vtk.util.numpy_support import vtk_to_numpy
        import numpy as np
        import trimesh as tm

        # ---- trimesh -> vtkPolyData ----
        pts = mesh_in.vertices.astype(np.float64)
        faces = mesh_in.faces.astype(np.int64)
        vpts = vtk.vtkPoints(); vpts.SetNumberOfPoints(len(pts))
        for i,(x,y,z) in enumerate(pts): vpts.SetPoint(i, float(x), float(y), float(z))
        cells = vtk.vtkCellArray()
        for a,b,c in faces:
            tri = vtk.vtkTriangle()
            tri.GetPointIds().SetId(0,int(a)); tri.GetPointIds().SetId(1,int(b)); tri.GetPointIds().SetId(2,int(c))
            cells.InsertNextCell(tri)
        poly = vtk.vtkPolyData(); poly.SetPoints(vpts); poly.SetPolys(cells)

        # 轻清洗 + 三角化 + 法线
        clean = vtk.vtkCleanPolyData(); clean.SetInputData(poly); clean.SetTolerance(1e-6)
        tri   = vtk.vtkTriangleFilter(); tri.SetInputConnection(clean.GetOutputPort())
        nrm   = vtk.vtkPolyDataNormals(); nrm.ConsistencyOn(); nrm.AutoOrientNormalsOn()
        nrm.SetInputConnection(tri.GetOutputPort()); nrm.Update()
        poly_ok = nrm.GetOutput()

        # 统计（before）仅用于日志
        feat = vtk.vtkFeatureEdges()
        feat.BoundaryEdgesOn(); feat.FeatureEdgesOff(); feat.NonManifoldEdgesOn(); feat.ManifoldEdgesOff()
        feat.SetInputData(poly_ok); feat.Update()
        boundary_before = feat.GetOutput().GetNumberOfCells()

        # ★★ 关键修复：毫米 → 米，且 VTK 参数是“半径” ★★
        if max_diam_mm is None:
            max_radius_m = 1e9
        else:
            max_radius_m = float(max_diam_mm) * 0.5 * 1e-3  # (mm → m)

        # 第一次 Fill
        fill = vtk.vtkFillHolesFilter()
        fill.SetInputData(poly_ok)
        if hasattr(fill, "SetMaximumHoleSize"): fill.SetMaximumHoleSize(max_radius_m)
        else: fill.SetHoleSize(max_radius_m)
        fill.Update()
        poly_filled = fill.GetOutput()

        # 第二次（同阈值，补残留）
        fill2 = vtk.vtkFillHolesFilter()
        fill2.SetInputData(poly_filled)
        if hasattr(fill2, "SetMaximumHoleSize"): fill2.SetMaximumHoleSize(max_radius_m)
        else: fill2.SetHoleSize(max_radius_m)
        fill2.Update()
        poly_filled = fill2.GetOutput()

        # 收尾清洗 + 法线
        post_clean = vtk.vtkCleanPolyData(); post_clean.SetInputData(poly_filled); post_clean.SetTolerance(1e-6)
        post_tri   = vtk.vtkTriangleFilter(); post_tri.SetInputConnection(post_clean.GetOutputPort())
        post_nrm   = vtk.vtkPolyDataNormals(); post_nrm.ConsistencyOn(); post_nrm.AutoOrientNormalsOn()
        post_nrm.SetInputConnection(post_tri.GetOutputPort()); post_nrm.Update()
        poly_filled = post_nrm.GetOutput()

        # 统计（after）仅做信息，不再回退
        feat2 = vtk.vtkFeatureEdges()
        feat2.BoundaryEdgesOn(); feat2.FeatureEdgesOff(); feat2.NonManifoldEdgesOn(); feat2.ManifoldEdgesOff()
        feat2.SetInputData(poly_filled); feat2.Update()
        boundary_after = feat2.GetOutput().GetNumberOfCells()

        # ★★ 关键修复：始终采用填洞后的 poly_filled（不以计数作为回退条件）★★
        use_poly = poly_filled

        # vtk → trimesh
        pts2 = vtk_to_numpy(use_poly.GetPoints().GetData()).astype(np.float64)
        polys = use_poly.GetPolys(); polys.InitTraversal(); idl = vtk.vtkIdList()
        faces2 = []
        while polys.GetNextCell(idl):
            if idl.GetNumberOfIds() == 3:
                faces2.append([idl.GetId(0), idl.GetId(1), idl.GetId(2)])
        mesh_out = tm.Trimesh(pts2, np.asarray(faces2, np.int32), process=False)

        info = {
            "boundary_edges_before": int(boundary_before),
            "boundary_edges_after":  int(boundary_after),
            "method": "vtk.FillHolesFilter",
            "max_hole_diam_mm": max_diam_mm,   # 记录为 mm，便于阅读
        }
        return mesh_out, info

    def _py_fill(mesh_in: "tm.Trimesh", max_hole_diam_mm: Optional[float]):
        """
        纯 Python 兼容实现：边界检测 + PCA 平面三角扇封口。阈值单位=毫米（与 VTK 路径一致）。
        """
        import trimesh as tm
        from collections import defaultdict
        import numpy as np

        m = mesh_in.copy()
        try:
            if hasattr(m, "unique_faces"): m.update_faces(m.unique_faces())
            if hasattr(m, "nondegenerate_faces"):
                nf = m.nondegenerate_faces()
                if nf is not None: m.update_faces(nf)
            if hasattr(m, "remove_unreferenced_vertices"): m.remove_unreferenced_vertices()
            if hasattr(m, "fix_normals"): m.fix_normals()
        except Exception:
            pass

        # ---- 边界边 ----
        b_edges = None
        try:
            edges_u = m.edges_unique
            faces_u = m.edges_unique_faces
            if faces_u is not None and faces_u.ndim == 2 and faces_u.shape[0] == edges_u.shape[0]:
                bmask = np.any(faces_u == -1, axis=1)
                b_edges = edges_u[bmask]
        except Exception:
            b_edges = None
        if b_edges is None:
            e = np.vstack([m.faces[:, [0,1]], m.faces[:, [1,2]], m.faces[:, [2,0]]])
            e = np.sort(e, axis=1)
            u, counts = np.unique(e, axis=0, return_counts=True)
            b_edges = u[counts == 1]
        if b_edges is None or b_edges.size == 0:
            return m, {"boundary_edges_before": 0, "boundary_edges_after": 0,
                       "method": "python.PCA+fan", "max_hole_diam_mm": max_hole_diam_mm}

        # ---- 边界边 -> 环 ----
        adj = defaultdict(list)
        for a, b in b_edges:
            a, b = int(a), int(b)
            adj[a].append(b); adj[b].append(a)

        visited_v = set()
        loops = []
        for start in list(adj.keys()):
            if start in visited_v: continue
            loop = [start]; visited_v.add(start)
            prev, cur = -1, start
            for _ in range(100000):
                nbrs = [x for x in adj[cur] if x != prev]
                if not nbrs: break
                nxt = nbrs[0]
                if nxt == loop[0] and len(loop) >= 3:
                    loops.append(loop.copy()); break
                loop.append(nxt); visited_v.add(nxt); prev, cur = cur, nxt

        if not loops:
            return m, {"boundary_edges_before": int(len(b_edges)),
                       "boundary_edges_after": int(len(b_edges)),
                       "method": "python.PCA+fan", "max_hole_diam_mm": max_hole_diam_mm}

        # ---- 逐环封口（单位统一：阈值是 mm；环上坐标是 m）----
        caps = []
        V = m.vertices
        for loop in loops:
            ring = V[np.asarray(loop, dtype=int)]  # (N,3) in meters
            # ★★ 关键修复：把几何直径从 m → mm 再比较 ★★
            diam_mm = float(np.linalg.norm(ring.max(0) - ring.min(0))) * 1000.0
            if (max_hole_diam_mm is not None) and (not np.isfinite(diam_mm) or diam_mm > float(max_hole_diam_mm) + 1e-6):
                continue

            C = ring.mean(0)
            U, S, Vt = np.linalg.svd(ring - C, full_matrices=False)
            e0, e1 = Vt[0], Vt[1]
            ang = np.arctan2(((ring - C) @ e1), ((ring - C) @ e0))
            order = np.argsort(ang)
            r2 = ring[order]

            tris = []
            for i in range(1, len(r2) - 1):
                tris.append(np.vstack([C, r2[i], r2[i + 1]]))
            if tris:
                caps.append(np.asarray(tris))

        if caps:
            cap_tris = np.concatenate(caps, axis=0)  # (T,3,3)
            new = tm.Trimesh(vertices=cap_tris.reshape(-1, 3),
                             faces=np.arange(cap_tris.size // 3).reshape(-1, 3),
                             process=False)
            m = tm.util.concatenate([m, new])
            try:
                if hasattr(m, "unique_faces"): m.update_faces(m.unique_faces())
                if hasattr(m, "remove_unreferenced_vertices"): m.remove_unreferenced_vertices()
                if hasattr(m, "fix_normals"): m.fix_normals()
            except Exception:
                pass

        # 重新估计边界数量（info）
        try:
            edges_u = m.edges_unique
            faces_u = m.edges_unique_faces
            b_after = int(np.any(faces_u == -1, axis=1).sum()) if faces_u is not None and faces_u.ndim == 2 else 0
        except Exception:
            b_after = 0

        info = {
            "boundary_edges_before": int(len(b_edges)),
            "boundary_edges_after":  b_after,
            "method": "python.PCA+fan",
            "max_hole_diam_mm": max_hole_diam_mm,
        }
        return m, info

    # —— 主流程：默认只接受 VTK；替代算法必须显式授权 ——
    info = {}
    mesh_filled = None
    if prefer_vtk:
        try:
            mesh_filled, info = _vtk_fill(mesh_trimesh, max_hole_diam_mm)
        except Exception as e:
            if not _env_flag("GVE_ALLOW_PYTHON_HOLE_FILL_FALLBACK", False):
                raise RuntimeError(
                    "VTK hole filling failed; set "
                    "GVE_ALLOW_PYTHON_HOLE_FILL_FALLBACK=1 to explicitly authorize "
                    "the geometrically different Python PCA/fan implementation"
                ) from e
            print("[FillHoles][EXPLICIT COMPAT] VTK path failed; using Python PCA/fan:", e)
    if mesh_filled is None:
        mesh_filled, info = _py_fill(mesh_trimesh, max_hole_diam_mm)

    return mesh_filled, info


def _mesh_boundary_loops(vertices: np.ndarray, faces: np.ndarray):
    """
    返回若干环，每个环是顶点索引的有序列表。
    只基于三角形拓扑，适合血管端口这类近似圆的开口。
    """
    # 统计无向边 -> 出现次数
    edges = np.vstack([faces[:,[0,1]], faces[:,[1,2]], faces[:,[2,0]]])
    edges = np.sort(edges, axis=1)
    # unique & counts
    e_unique, inv, counts = np.unique(edges, axis=0, return_inverse=True, return_counts=True)
    boundary_edges = e_unique[counts == 1]
    if len(boundary_edges) == 0:
        return []

    # 建图（无向）：边界边的两个端点
    from collections import defaultdict
    nbr = defaultdict(list)
    for a, b in boundary_edges:
        nbr[a].append(b); nbr[b].append(a)

    # 逐条链成环（大部分端口是一个闭合环）
    visited = set()
    loops = []
    for a, b in boundary_edges:
        if (a,b) in visited or (b,a) in visited:
            continue
        # 从 a 出发沿着度为2的链条走回起点
        path = [a, b]
        visited.add((a,b)); visited.add((b,a))
        cur, prev = b, a
        # 循环拓展，直到回到起点或无路可走
        for _ in range(100000):
            nxts = [x for x in nbr[cur] if x != prev]
            if not nxts: break
            nxt = nxts[0]
            if nxt == path[0]:
                path.append(nxt)   # 闭合
                break
            path.append(nxt)
            visited.add((cur,nxt)); visited.add((nxt,cur))
            prev, cur = cur, nxt
        # 只收闭合环（首尾相同）
        if len(path) >= 4 and path[0] == path[-1]:
            loops.append(path[:-1])  # 去掉重复终点
    return loops

def _detect_port_loops_vtk(mesh_tm, topk=2, min_line_pts=16):
    """
    用 VTK 提取边界折线，对每条折线做 PCA，估计半径（取95分位），
    返回按半径从大到小排序的前 topk 个“端口环”。
    """
    import vtk, numpy as np
    from numpy.linalg import svd, norm

    # trimesh -> vtk
    V = mesh_tm.vertices.astype(np.float64); F = mesh_tm.faces.astype(np.int64)
    pts = vtk.vtkPoints(); pts.SetNumberOfPoints(len(V))
    for i,(x,y,z) in enumerate(V): pts.SetPoint(i, float(x), float(y), float(z))
    cells = vtk.vtkCellArray()
    for a,b,c in F:
        tri = vtk.vtkTriangle()
        tri.GetPointIds().SetId(0,int(a)); tri.GetPointIds().SetId(1,int(b)); tri.GetPointIds().SetId(2,int(c))
        cells.InsertNextCell(tri)
    poly = vtk.vtkPolyData(); poly.SetPoints(pts); poly.SetPolys(cells)

    clean = vtk.vtkCleanPolyData(); clean.SetInputData(poly); clean.SetTolerance(1e-6); clean.Update()
    tri   = vtk.vtkTriangleFilter(); tri.SetInputConnection(clean.GetOutputPort()); tri.Update()
    poly_ok = tri.GetOutput()

    feat = vtk.vtkFeatureEdges()
    feat.BoundaryEdgesOn(); feat.FeatureEdgesOff(); feat.NonManifoldEdgesOn(); feat.ManifoldEdgesOff()
    feat.SetInputData(poly_ok); feat.Update()
    boundary = feat.GetOutput()

    stripper = vtk.vtkStripper()
    stripper.SetInputData(boundary); stripper.Update()
    lines = stripper.GetOutput()

    port_infos = []
    for i in range(lines.GetNumberOfCells()):
        idl = vtk.vtkIdList()
        lines.GetCellPoints(i, idl)
        if idl.GetNumberOfIds() < int(min_line_pts):   # 太短的链条当噪声
            continue
        P = np.array([lines.GetPoints().GetPoint(idl.GetId(j)) for j in range(idl.GetNumberOfIds())],
                     dtype=np.float64)
        C = P.mean(0)
        U,S,VT = svd(P - C, full_matrices=False)
        u,v = VT[0], VT[1]
        n = np.cross(u,v); n = n / (norm(n)+1e-12)
        uv = np.c_[ (P-C)@u, (P-C)@v ]
        r  = float(np.percentile(np.linalg.norm(uv,axis=1), 95))   # 半径估计（m）
        port_infos.append({'center':C, 'u':u, 'v':v, 'n':n, 'radius_mm':r*1000.0, 'pts':P})

    port_infos.sort(key=lambda d: d['radius_mm'], reverse=True)
    return port_infos[:topk]

# 仅体素侧生成虚拟封口（薄圆盘）掩膜，配合洪泛，避免外部穿透到管腔
def build_cap_mask_from_open_ends_voxel(mesh, grid, occ: np.ndarray,
                                        thick_vox: int = 2,
                                        inflate_ratio: float = 1.05,
                                        min_radius_mm: float = 0.6,   # 新增：最小端口半径
                                        min_points: int = 16,         # 新增：最小环点数
                                        topk: int = None):             # 新增：只盖最大的 K 个端口；None=保持旧行为
    V = np.asarray(mesh.vertices, dtype=float)
    F = np.asarray(mesh.faces, dtype=int)
    cap = np.zeros_like(occ, dtype=bool)

    # 目标环集合：topk 未指定则沿用旧逻辑；指定则使用 VTK 边界折线 + 半径排序
    target_loops = []
    if topk is None:
        loops = _mesh_boundary_loops(V, F)
        if not loops:
            print("[CAP] no boundary loops found.")
            return cap
        for ids in loops:
            if len(ids) >= int(min_points):
                target_loops.append(V[np.asarray(ids, int), :])   # 直接收集点坐标
    else:
        port_infos = _detect_port_loops_vtk(mesh, topk=int(topk), min_line_pts=int(max(8, min_points)))
        if len(port_infos) == 0:
            print("[CAP] no port loops found by VTK.")
            return cap
        for info in port_infos:
            target_loops.append(np.asarray(info['pts'], dtype=float))

    voxel = float(grid.voxel)
    O = np.asarray(grid.origin, float)
    Z, Y, X = occ.shape

    for P in target_loops:
        if P.shape[0] < int(min_points):
            continue

        # PCA 平面
        C = P.mean(0); Q = P - C
        U, S, VT = np.linalg.svd(Q, full_matrices=False)
        if VT.shape[0] < 2: continue
        u_vec = VT[0]; v_vec = VT[1]
        un, vn = np.linalg.norm(u_vec), np.linalg.norm(v_vec)
        if un < 1e-12 or vn < 1e-12: continue
        u_vec /= un; v_vec /= vn
        n_vec = np.cross(u_vec, v_vec); n_norm = np.linalg.norm(n_vec)
        if n_norm < 1e-12: continue
        n_vec /= n_norm

        # 半径估计（平面内最大半径）
        uv = np.c_[Q.dot(u_vec), Q.dot(v_vec)]
        r = float(np.max(np.linalg.norm(uv, axis=1)))     # 单位：米
        r_mm = r * 1000.0
        if not np.isfinite(r) or r <= 0 or r_mm < float(min_radius_mm):
            continue
        r *= float(inflate_ratio)

        thick_m = voxel * max(1, int(thick_vox))

        # 局部包围盒
        diag = r + thick_m
        a = u_vec * diag + v_vec * diag
        b = u_vec * diag - v_vec * diag
        ext_xy = max(np.linalg.norm(a), np.linalg.norm(b))
        bb_min = C - np.abs(u_vec)*ext_xy - np.abs(v_vec)*ext_xy - np.abs(n_vec)*thick_m
        bb_max = C + np.abs(u_vec)*ext_xy + np.abs(v_vec)*ext_xy + np.abs(n_vec)*thick_m
        idx_min = np.floor((bb_min - O) / voxel - 2).astype(int)
        idx_max = np.ceil ((bb_max - O) / voxel + 2).astype(int)
        ix0,ix1 = int(min(idx_min[0], idx_max[0])), int(max(idx_min[0], idx_max[0]))
        iy0,iy1 = int(min(idx_min[1], idx_max[1])), int(max(idx_min[1], idx_max[1]))
        iz0,iz1 = int(min(idx_min[2], idx_max[2])), int(max(idx_min[2], idx_max[2]))
        x0,x1 = max(0, ix0), min(X-1, ix1)
        y0,y1 = max(0, iy0), min(Y-1, iy1)
        z0,z1 = max(0, iz0), min(Z-1, iz1)
        if x0 > x1 or y0 > y1 or z0 > z1: continue

        zz, yy, xx = np.mgrid[z0:z1+1, y0:y1+1, x0:x1+1]
        XYZ = np.stack([xx, yy, zz], axis=-1).astype(float)
        XYZ = O + (XYZ + 0.5) * voxel

        d_plane = np.abs(np.sum((XYZ - C) * n_vec, axis=-1))
        Ucoord  = np.sum((XYZ - C) * u_vec, axis=-1)
        Vcoord  = np.sum((XYZ - C) * v_vec, axis=-1)
        d_disk  = np.sqrt(Ucoord**2 + Vcoord**2)
        mask_local = (d_plane <= float(thick_m)) & (d_disk <= float(r))
        cap[z0:z1+1, y0:y1+1, x0:x1+1] |= mask_local

    if thick_vox > 0:
        cap = ndi.binary_closing(cap, structure=_se_ball(int(max(1, int(thick_vox // 2)))))
    return cap

# ==== 内腔提取 ====
# 在（壁 occ + 可选 cap_mask）约束下进行外部洪泛，得到可靠 outside
def flood_fill_outside(occ: np.ndarray,
                       block_mask: np.ndarray = None,
                       use_clearance: bool = True) -> np.ndarray:
    """
    确定性“形态学重建”：在 free 掩膜上，从边界种子出发，按结构元迭代膨胀直到收敛。
    返回 outside（bool）。
    """
    # --- 1) 组装 wall 并保证边界不被封死（双保险） ---
    wall = np.asarray(occ, dtype=bool)
    if block_mask is not None:
        wall = wall | np.asarray(block_mask, dtype=bool)
    # 只对 wall/shell 解封，避免“挖边界洞”改变真实拓扑
    wall = unseal_borders(wall, margin=1)   # 解封壳体边界（把贴边的壳清掉一圈）
    free = ~wall

    # --- 诊断：腐蚀前的边界free计数 ---
    border = np.zeros_like(free, bool)
    border[0,:,:]=border[-1,:,:]=True; border[:,0,:]=border[:,-1,:]=True; border[:,:,0]=border[:,:,-1]=True
    pre_border_free = int((free & border).sum())

    if use_clearance and WALL_CLEARANCE_VOX > 0:
        free_eroded = ndi.binary_erosion(
            free, structure=_se_ball(int(WALL_CLEARANCE_VOX)), iterations=1, border_value=0
        )
        # 清隙是分割协议的一部分；失败时不得静默改用另一套协议。
        post_border_free = int((free_eroded & border).sum())
        if post_border_free == 0:
            raise RuntimeError(
                "clearance erosion removed all border-free flood seeds "
                f"(pre={pre_border_free}, clearance_vox={WALL_CLEARANCE_VOX})"
            )
        free = free_eroded
        print(f"[FLOOD][clr] border_free pre={pre_border_free} post={post_border_free}")
    else:
        print(f"[FLOOD] border_free(no-clearance)={pre_border_free}")

    # 统一设置种子
    seed = border & free
    if not seed.any():
        raise RuntimeError("outside flood fill has no valid boundary seed")

    # --- 4) 结构元（6/18/26） ---
    conn = int(OUTSIDE_CONNECTIVITY)
    if conn == 6:
        struct = ndi.generate_binary_structure(3, 1)
    elif conn == 18:
        struct = np.zeros((3, 3, 3), dtype=bool)
        for dz, dy, dx in _neighbor_offsets(18):
            struct[dz+1, dy+1, dx+1] = True
        struct[1, 1, 1] = True
    elif conn == 26:
        struct = np.ones((3, 3, 3), dtype=bool)
    else:
        raise ValueError(f"OUTSIDE_CONNECTIVITY must be one of 6, 18, or 26; got {conn}")

    # --- 5) 直接使用形态学“受限传播”替代手写 while 循环（更快更稳） ---
    if not struct.any() or not struct[1,1,1]:
        raise RuntimeError(f"invalid connectivity structure for OUTSIDE_CONNECTIVITY={conn}")
    # binary_propagation: 从 seed 出发，仅在 free 内传播，使用给定结构元
    outside = ndi.binary_propagation(seed, structure=struct, mask=free)
    print(f"[FLOOD][done] seed={int(seed.sum())} free={int(free.sum())} out={int(outside.sum())}")
    return outside
def segment_inside_topo(
    occ: np.ndarray,
    cap_mask: np.ndarray = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    只根据 wall（+可选 cap）做拓扑内外分割：

    1) shell = wall ∪ cap
    2) shell 做一次轻微 closing 封 1-voxel 裂缝
    3) outside = flood_fill_outside(shell)
    4) inside  = (~shell) & (~outside)
    5) inside 仅保留最大连通域
    """
    occ = np.asarray(occ, bool)
    cap = np.asarray(cap_mask, bool) if cap_mask is not None else None

    # --- 1) 组装壳：wall + cap ---
    shell = occ.copy()
    if cap is not None:
        shell |= cap

    # --- 2) 轻微加厚，封 1-voxel 裂缝 ---
    shell = ndi.binary_closing(shell, structure=_se_ball(1))

    # --- 3) 在 ~shell 上做外部洪泛 ---
    outside = flood_fill_outside(shell, block_mask=None, use_clearance=False)
    inside  = (~shell) & (~outside)

    # --- 4) 空内腔意味着当前几何/封口协议失败，直接停止。 ---
    if not inside.any():
        raise RuntimeError(
            "topological lumen segmentation produced an empty inside region; "
            "check mesh closure, cap mask, padding, and voxel size"
        )

    # --- 5) 只保留 inside 的最大连通域 ---
    if inside.any():
        cc, ncc = ndi.label(inside)
        if ncc > 1:
            sizes = np.bincount(cc.ravel()); sizes[0] = 0
            k = sizes.argmax()
            inside = (cc == k)

        # 确保 outside 与最终 inside 拓扑一致
        outside = (~shell) & (~inside)

    return inside.astype(bool), outside.astype(bool)

def _inset_centerline_points(poly, inside: np.ndarray,
                             origin_mm, voxel_mm: float,
                             inset_vox: int = 1,
                             max_search_vox: int = 6):
    """
    把中心线点做“内缩硬约束”：
    - 若点所在体素不是 inside，或点邻域(±inset_vox)内出现 outside，
      则在局部窗口里找一个“距离边界更安全”的 inside 体素，把点移动到该体素中心。
    这样可以把边界附近/看起来出界的点整体推回腔内，代价是轻微偏离“数学中轴”，但对规划更安全。
    """
    import numpy as np
    import vtk

    if poly is None or poly.GetPoints() is None:
        return poly
    pts_vtk = poly.GetPoints()
    n = pts_vtk.GetNumberOfPoints()
    if n == 0:
        return poly

    Z, Y, X = inside.shape
    ox, oy, oz = origin_mm
    v = float(voxel_mm)

    def worldmm_to_zyx(x, y, z):
        xi = (x - ox) / v - 0.5
        yi = (y - oy) / v - 0.5
        zi = (z - oz) / v - 0.5
        return np.array([zi, yi, xi], dtype=np.float64)

    def zyx_to_worldmm(zyx_int):
        iz, iy, ix = int(zyx_int[0]), int(zyx_int[1]), int(zyx_int[2])
        x = ox + (ix + 0.5) * v
        y = oy + (iy + 0.5) * v
        z = oz + (iz + 0.5) * v
        return x, y, z

    def clamp_int(iz, iy, ix):
        iz = int(np.clip(iz, 0, Z - 1))
        iy = int(np.clip(iy, 0, Y - 1))
        ix = int(np.clip(ix, 0, X - 1))
        return iz, iy, ix

    def need_inset(iz, iy, ix, r):
        # 若自身 outside -> 必须 inset
        if not inside[iz, iy, ix]:
            return True
        # 若邻域里存在 outside -> 认为贴边/可能几何出界，做内缩
        z1, z2 = max(0, iz - r), min(Z - 1, iz + r)
        y1, y2 = max(0, iy - r), min(Y - 1, iy + r)
        x1, x2 = max(0, ix - r), min(X - 1, ix + r)
        box = inside[z1:z2+1, y1:y2+1, x1:x2+1]
        return (not box.all())

    def score_inside_vox(iz, iy, ix, r_safe=1):
        """
        给一个 inside 体素打分：越“远离边界”分越高。
        用 r_safe 邻域是否全 inside 作为粗略“安全”指标。
        """
        z1, z2 = max(0, iz - r_safe), min(Z - 1, iz + r_safe)
        y1, y2 = max(0, iy - r_safe), min(Y - 1, iy + r_safe)
        x1, x2 = max(0, ix - r_safe), min(X - 1, ix + r_safe)
        box = inside[z1:z2+1, y1:y2+1, x1:x2+1]
        # 全 inside -> 2 分，否则 1 分（仍 inside 但贴边）
        return 2 if box.all() else 1

    moved = 0
    for i in range(n):
        x, y, z = pts_vtk.GetPoint(i)
        p = worldmm_to_zyx(x, y, z)
        iz, iy, ix = clamp_int(int(round(p[0])), int(round(p[1])), int(round(p[2])))

        if not need_inset(iz, iy, ix, int(inset_vox)):
            continue

        # 在局部窗口找“更安全”的 inside 体素
        best = None
        best_score = -1
        best_dist2 = 1e18

        rmax = int(max_search_vox)
        for r in range(1, rmax + 1):
            z1, z2 = max(0, iz - r), min(Z - 1, iz + r)
            y1, y2 = max(0, iy - r), min(Y - 1, iy + r)
            x1, x2 = max(0, ix - r), min(X - 1, ix + r)
            box_in = inside[z1:z2+1, y1:y2+1, x1:x2+1]
            if not box_in.any():
                continue

            cand = np.argwhere(box_in)
            cand[:, 0] += z1; cand[:, 1] += y1; cand[:, 2] += x1

            for zz, yy, xx in cand:
                s = score_inside_vox(int(zz), int(yy), int(xx), r_safe=int(inset_vox))
                # 更高安全分优先；同分选离原点更近的（避免大跳）
                d2 = float((zz - iz)**2 + (yy - iy)**2 + (xx - ix)**2)
                if (s > best_score) or (s == best_score and d2 < best_dist2):
                    best_score = s
                    best_dist2 = d2
                    best = (int(zz), int(yy), int(xx))

            # 找到“安全分=2”的就可以提前停（邻域全 inside）
            if best_score >= 2:
                break

        if best is None:
            continue

        x2, y2, z2 = zyx_to_worldmm(best)
        pts_vtk.SetPoint(i, float(x2), float(y2), float(z2))
        moved += 1

    if moved > 0:
        pts_vtk.Modified()
        poly.Modified()
    print(f"[INSET] moved {moved}/{n} pts (inset_vox={inset_vox}, search<={max_search_vox} vox)")
    return poly

from collections import deque

def compute_inside_distance_band_vox_6n(occ: np.ndarray, inside: np.ndarray, band_vox: int) -> np.ndarray:
    """
    仅在 inside 内计算到 wall(occ) 的距离（单位=voxel步数），最大传播 band_vox。
    返回 int16：
      - dist>=0：距离（0 表示紧贴 wall 的 inside 体素）
      - dist==-1：不在窄带内（或不在 inside）
    说明：6 邻域 BFS，距离是“体素步数”近似；对避壁约束足够稳、内存极省。
    """
    occ = np.asarray(occ, bool)
    inside = np.asarray(inside, bool)
    band_vox = int(max(0, band_vox))

    dist = np.full(occ.shape, -1, dtype=np.int16)
    if band_vox <= 0:
        return dist
    if (not inside.any()) or occ.all():
        return dist

    # 贴壁 inside 作为源点：inside & (dilate(wall)) & ~wall
    wall_dil = ndi.binary_dilation(occ, structure=ndi.generate_binary_structure(3, 1))
    seeds = inside & wall_dil & (~occ)

    zz, yy, xx = np.where(seeds)
    if zz.size == 0:
        # 极端：inside 没有任何贴壁体素（可能 wall 壳有裂缝/inside 极薄）
        return dist

    q = deque()
    for z, y, x in zip(zz.tolist(), yy.tolist(), xx.tolist()):
        dist[z, y, x] = 0
        q.append((z, y, x))

    Z, Y, X = occ.shape
    neigh = ((1,0,0), (-1,0,0), (0,1,0), (0,-1,0), (0,0,1), (0,0,-1))

    while q:
        z, y, x = q.popleft()
        d = int(dist[z, y, x])
        if d >= band_vox:
            continue
        nd = d + 1
        for dz, dy, dx in neigh:
            z2 = z + dz; y2 = y + dy; x2 = x + dx
            if z2 < 0 or z2 >= Z or y2 < 0 or y2 >= Y or x2 < 0 or x2 >= X:
                continue
            if dist[z2, y2, x2] != -1:
                continue
            if not inside[z2, y2, x2]:
                continue
            if occ[z2, y2, x2]:
                continue
            dist[z2, y2, x2] = nd
            q.append((z2, y2, x2))

    return dist
def compute_esdf_band_inside_only(
    occ: np.ndarray,
    inside: np.ndarray,
    voxel: float,
    *,
    band_mm: float,
    outside_trunc_m: float,
    wall_offset_vox: float = 0.0,
) -> Tuple[np.ndarray, dict]:
    """
    窄带 Signed ESDF（只保证 inside 窄带内为正距离；wall=0；其它区域为截断负值）：
      - occ(wall) : 0
      - inside & dist<=band : +dist_to_wall
      - outside/unknown     : -outside_trunc_m（常量负值，不再做全域 EDT）

    wall_offset_vox：
      等价于把距离整体减去 offset*voxel，并截断到 >=0（用于“墙外推/墙变瘦”微调）。
    """
    occ = np.asarray(occ, bool)
    inside = np.asarray(inside, bool)
    voxel = float(voxel)

    band_m = float(band_mm) * 1e-3
    band_vox = int(np.ceil(band_m / voxel))
    band_vox = max(1, band_vox)

    dist_vox = compute_inside_distance_band_vox_6n(occ, inside, band_vox=band_vox)

    esdf = np.full(occ.shape, -float(outside_trunc_m), dtype=np.float32)
    esdf[occ] = 0.0

    m_in = (dist_vox >= 0)  # inside 窄带
    d_m = dist_vox.astype(np.float32) * voxel

    off_m = float(max(0.0, wall_offset_vox)) * voxel
    if off_m > 0.0:
        d_m = d_m - off_m
        np.maximum(d_m, 0.0, out=d_m)

    esdf[m_in] = d_m[m_in]

    # 关键修复：inside 但不在窄带(dist==-1) 不能保持负值，否则会污染下游“可行性/最小ESDF”等口径。
    unknown_inside = inside & (~occ) & (dist_vox < 0)
    if unknown_inside.any():
        band_m = float(band_mm) * 1e-3
        esdf[unknown_inside] = band_m

    stats = {
        "band_mm": float(band_mm),
        "band_vox": int(band_vox),
        "n_band": int(m_in.sum()),
        "n_inside": int(inside.sum()),
        "n_wall": int(occ.sum()),
        "outside_trunc_m": float(outside_trunc_m),
        "wall_offset_vox": float(wall_offset_vox),
    }
    return esdf, stats

# 对 ESDF 做“占据清零、零带硬归零、符号小错修正”，让内腔半径统计更稳
def validate_and_fix_esdf(
    esdf: np.ndarray,
    occ: np.ndarray,
    inside: np.ndarray,
    voxel_m: float,
    zero_band_vox: Optional[float] = None  # 以“体素”为单位的零带半宽；None 表示使用全局 ZERO_BAND_RATIO
):
    """
    - 语义：inside 区域 esdf >= 0（理论 >0），outside <= 0，occ == 0
    - 在 |esdf| < zero_band 内（zero_band = zero_band_vox * voxel_m）强制归零，抑制符号抖动
    - 若 zero_band_vox is None，则使用全局 ZERO_BAND_RATIO
    """
    esdf = esdf.astype(np.float32).copy()
    occ = occ.astype(bool)
    inside = inside.astype(bool)

    # 1) 占据处置零
    esdf[occ] = 0.0

    # 2) inside 负值在“窄带 ESDF”里表示：inside 但未计算（unknown）。
    # 不要强制置 0，否则会把深处误判为“贴壁”。
    bad_in = inside & (esdf < 0)
    # （不修改 esdf，仅统计）

    # 3) outside 正值 → 归零（视为窄带浮动/数值噪声）
    bad_out = (~inside) & (~occ) & (esdf > 0)
    if bad_out.any():
        esdf[bad_out] = 0.0

    # 4) 窄带清理：|esdf| < zero_band 强制 0
    if zero_band_vox is None:
        zb_vox = float(ZERO_BAND_RATIO)
    else:
        zb_vox = float(zero_band_vox)
    # 夹取一个保守范围，避免误填导致过宽/过窄
    zb_vox = float(np.clip(zb_vox, 0.0, 2.0))
    zero_band = zb_vox * float(voxel_m)
    if zero_band > 0:
        band = np.abs(esdf) < zero_band
        esdf[band] = 0.0
        band_count = int(band.sum())
    else:
        band_count = 0

    stats = {
        "bad_inside": int(bad_in.sum()),
        "bad_outside": int(bad_out.sum()),
        "band_zeroed": band_count,
        "zero_band_m": float(zero_band),
        "zero_band_vox_used": float(zb_vox),
    }
    return esdf, stats
# ========== 文件保存 ==========
def _voxel_mask_to_trimesh(mask: np.ndarray, grid: GridSpec) -> "trimesh.Trimesh":
    """
    将体素布尔掩膜（[Z,Y,X]）转为 trimesh（世界坐标，单位=米）。
    """
    try:
        from skimage.measure import marching_cubes
        import trimesh as tm
    except Exception as e:
        print(f"[DEBUG][vox2mesh][WARN] 需要 scikit-image 与 trimesh: {e}")
        return None
    if not mask.any():
        return None

    # 等距体素 spacing，各向同性即可。输出 verts 顺序与输入数组轴 (Z,Y,X) 对应，
    # 下面已通过 vx,vy,vz = verts[:,2],verts[:,1],verts[:,0] 做了 (x,y,z) 映射。

    verts, faces, _norms, _ = marching_cubes(
        mask.astype(np.uint8), 
        level=0.5,
        spacing=(grid.voxel, grid.voxel, grid.voxel)
    )

    # 变回世界坐标 (x,y,z)（米）
    vx, vy, vz = verts[:, 2], verts[:, 1], verts[:, 0]
    world = np.stack([
        grid.origin[0] + vx,
        grid.origin[1] + vy,
        grid.origin[2] + vz
    ], axis=1)
    
    return tm.Trimesh(vertices=world, faces=faces.astype(np.int64), process=False)

def _export_trimesh_stl_mm(mesh: "trimesh.Trimesh", path: str):
    """
    将 trimesh 网格以 mm 缩放导出为 STL（单位无关，几何缩放1000倍）。
    """
    import trimesh as tm
    if not isinstance(mesh, tm.Trimesh) or mesh.vertices.size == 0 or mesh.faces.size == 0:
        print(f"[DEBUG][STL] 空网格，跳过写出：{path}")
        return
    m = mesh.copy()
    m.apply_scale(1000.0)  # m -> mm
    try:
        m.export(path, file_type='stl')  # 二进制 STL
        print(f"[DEBUG][STL] saved: {os.path.abspath(path)}")
    except Exception as e:
        print(f"[DEBUG][STL][WARN] export failed: {e} -> {path}")

def export_wall_mesh_ply_safe(occ: np.ndarray, grid: GridSpec, path: str):
    try:
        from skimage.measure import marching_cubes
    except Exception as e:
        print(f"[WARN] skimage 不可用，跳过 PLY 导出：{e}")
        return
    vmin, vmax = int(occ.min()), int(occ.max())
    if vmin == vmax:
        print(f"[WARN] wall_shell 为常量 {vmin}，跳过 PLY 导出：{path}")
        return
    verts, faces, norms, _ = marching_cubes(occ.astype(np.uint8), level=0.5, spacing=grid.spacing_zyx)
    vx,vy,vz = verts[:,2], verts[:,1], verts[:,0]
    world = np.stack([grid.origin[0]+vx, grid.origin[1]+vy, grid.origin[2]+vz], axis=1)
    with open(path, 'w', newline='\n') as f:
        f.write('ply\nformat ascii 1.0\n')
        f.write(f'element vertex {world.shape[0]}\nproperty float x\nproperty float y\nproperty float z\n')
        f.write(f'element face {faces.shape[0]}\nproperty list uchar int vertex_indices\nend_header\n')
        for p in world: f.write(f'{p[0]:.6f} {p[1]:.6f} {p[2]:.6f}\n')
        for tri in faces: f.write(f'3 {int(tri[0])} {int(tri[1])} {int(tri[2])}\n')

def _save_mask_as_mha(mask_uint8: np.ndarray, grid, path: str):
    """把体素 mask 以 .mha 保存（spacing 用 m，origin 用 m）。"""
    import SimpleITK as sitk
    img = sitk.GetImageFromArray(mask_uint8.astype(np.uint8))  # z,y,x
    img.SetSpacing((float(grid.voxel), float(grid.voxel), float(grid.voxel)))  # (x,y,z) in meters
    img.SetOrigin((float(grid.origin[0]), float(grid.origin[1]), float(grid.origin[2])))
    # 注：部分软件把单位当作 mm 解读；若要严格 mm，可 *1000 改 spacing/origin
    sitk.WriteImage(img, path, True)

def _export_inside_points_ply(mask_bool: np.ndarray, grid, path: str, stride: int = 2):
    """把内腔体素的中心导出为点云 PLY（可下采样 stride 减小体量）。"""
    import numpy as np
    Z,Y,X = mask_bool.shape
    stride = max(1, int(stride))
    zz,yy,xx = np.mgrid[0:Z:stride, 0:Y:stride, 0:X:stride]
    m = mask_bool[::stride, ::stride, ::stride]
    if not m.any():
        raise RuntimeError("inside is empty, no points to dump.")
    pts = np.stack([xx[m], yy[m], zz[m]], axis=-1).astype(np.float64)
    pts = np.asarray(grid.origin, float)[None,:] + (pts[:, [2,1,0]] + 0.5) * float(grid.voxel)
    # 写ASCII PLY（简单通用）
    with open(path, "w") as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {pts.shape[0]}\n")
        f.write("property float x\nproperty float y\nproperty float z\n")
        f.write("end_header\n")
        for x,y,z in pts:
            f.write(f"{x*1000.0} {y*1000.0} {z*1000.0}\n")  # 用 mm 更直观（可改回 m）

def _mha_write(path: str, volume: np.ndarray,
               spacing_zyx: Tuple[float,float,float],
               origin_xyz: Tuple[float,float,float],
               TO_MM=True, SCALE_VALUE_MM=False):
    data = np.asarray(volume)
    z,y,x = data.shape
    sz,sy,sx = spacing_zyx
    ox,oy,oz = origin_xyz
    if TO_MM:
        sx,sy,sz = sx*1000.0, sy*1000.0, sz*1000.0
        ox,oy,oz = ox*1000.0, oy*1000.0, oz*1000.0
    if SCALE_VALUE_MM and np.issubdtype(data.dtype, np.floating):
        data = (data * 1000.0).astype(data.dtype)
    et = "MET_FLOAT" if data.dtype.kind=='f' else ("MET_UCHAR" if data.dtype==np.uint8 else "MET_INT")
    header = (
        "ObjectType = Image\nNDims = 3\nBinaryData = True\nBinaryDataByteOrderMSB = False\n"
        "CompressedData = False\nTransformMatrix = 1 0 0  0 1 0  0 0 1\n"
        f"Offset = {ox} {oy} {oz}\nElementSpacing = {sx} {sy} {sz}\n"
        f"DimSize = {x} {y} {z}\nElementType = {et}\nElementDataFile = LOCAL\n"
    )
    with open(path, 'wb') as f:
        f.write(header.encode('ascii')); f.write(data.tobytes(order='C'))

def save_all_outputs(outdir: str, grid: GridSpec, occ: np.ndarray, inside: np.ndarray, outside: np.ndarray,
                     esdf: np.ndarray, esdf_stats: Optional[dict]=None):
    _ensure_dir(outdir)

    # 用体素化薄壳作为“壁”
    wall = occ.astype(bool)

    # 0/1/2 = 外/壁/内
    labels = np.zeros_like(occ, dtype=np.uint8)
    labels[wall]   = 1
    labels[inside] = 2
    # 可读性：显式标出外部（本来就是 0，这行不影响数值）
    labels[outside] = 0

    # NPY 持久化
    try:
        np.save(os.path.join(outdir, 'occupancy.npy'), wall.astype(np.bool_))
        np.save(os.path.join(outdir, 'inside.npy'),     inside.astype(np.bool_))
        if SAVE_OUTSIDE:
            np.save(os.path.join(outdir, 'outside.npy'), outside.astype(np.bool_))
        if SAVE_LABELS:
            np.save(os.path.join(outdir, 'labels.npy'), labels)
        np.save(os.path.join(outdir, 'esdf.npy'),       esdf.astype(np.float32))# inside>0 (m)
    except Exception as e:
        raise RuntimeError("failed to save required occupancy/inside/outside/labels/ESDF arrays") from e

    # 可选：MHA
    if WRITE_MHA:
        _mha_write(os.path.join(outdir,'occupancy.mha'), wall.astype(np.uint8),
                   grid.spacing_zyx, grid.origin, TO_MM=True)
        _mha_write(os.path.join(outdir,'inside.mha'),    inside.astype(np.uint8),
                   grid.spacing_zyx, grid.origin, TO_MM=True)
        _mha_write(os.path.join(outdir,'outside.mha'),   outside.astype(np.uint8),
                   grid.spacing_zyx, grid.origin, TO_MM=True)   # ★新增：outside.mha
        _mha_write(os.path.join(outdir,'labels.mha'),    labels,
                   grid.spacing_zyx, grid.origin, TO_MM=True)
        _mha_write(os.path.join(outdir,'esdf.mha'),      esdf.astype(np.float32),
                   grid.spacing_zyx, grid.origin, TO_MM=True, SCALE_VALUE_MM=True)

    # 壁面 PLY 属于展示文件，默认不生成；需要复核时由显式调试开关控制。
    if WRITE_DEBUG_MESHES:
        export_wall_mesh_ply_safe(occ, grid, os.path.join(outdir, 'vessel_wall.ply'))

    # meta.yaml
    try:
        import yaml
        meta = {
            'origin_xyz': np.asarray(grid.origin).tolist(),   # 世界坐标原点 (m)
            'voxel': float(grid.voxel),                       # 体素边长 (m)
            'spacing_zyx': tuple(map(float, grid.spacing_zyx)),
            'shape_zyx': list(map(int, grid.shape)),
            'axis_order': 'ZYX for arrays',                   # 明确数组轴顺序
            'esdf_semantics': 'BAND-ESDF: wall=0; inside within band is >0; outside/unknown is constant negative truncation',
            'esdf_band_mm': float(ESDF_BAND_MM),
            'esdf_outside_trunc_m': float(ESDF_OUTSIDE_TRUNC_M),
            'esdf_wall_offset_vox': float(ESDF_WALL_OFFSET_VOX),
            'pad_vox': float(PAD_MARGIN_VOX),
            'pad_m': float(PAD_MARGIN_VOX) * float(grid.voxel),
            'occupancy_semantic': 'wall',
            'arrays': {
                'occupancy.npy': 'uint8[Z,Y,X] 1=壁薄壳',
                'inside.npy':    'uint8[Z,Y,X] 1=内腔',
                'outside.npy':   'uint8[Z,Y,X] 1=外部',
                'labels.npy':    'uint8[Z,Y,X] 0/1/2=外/壁/内',
                'esdf.npy': 'float32[Z,Y,X] band-esdf (m): inside-band>0, wall=0, outside/unknown=-trunc'
            }
        }

        # 记录 ESDF 修复统计（若有）
        if esdf_stats is not None:
            meta['esdf_fix_stats'] = {k: int(v) if isinstance(v, (int, np.integer)) else v for k, v in esdf_stats.items()}


        with open(os.path.join(outdir,'meta.yaml'), 'w') as f:
            yaml.safe_dump(meta, f, sort_keys=False, allow_unicode=True)
    except Exception as e:
        raise RuntimeError("failed to save required scene metadata") from e

def main():
    # ==== 全局同步（直接用顶部常量） ====
    global WRITE_MHA, WRITE_DEBUG_MESHES, OUTSIDE_CONNECTIVITY
    stl_path   = INPUT_STL
    out_dir    = OUTPUT_DIR
    voxel_m    = VOXEL_SIZE
    pad_vox    = PAD_MARGIN_VOX
    max_dim    = MAX_DIM
    OUTSIDE_CONNECTIVITY = int(OUTSIDE_CONNECTIVITY)  # 保守：确保是 int
    hole_diam  = None if (HOLE_DIAM_MM is None or HOLE_DIAM_MM < 0) else float(HOLE_DIAM_MM)

    _ensure_dir(out_dir)
    _tick("start")

    # ==== 1) 读 STL（含单位自检 & 轻清洗） ====
    mesh_raw, _, _ = _load_mesh_and_bounds_strict(stl_path)
    _tick(f"STL loaded: V={mesh_raw.vertices.shape[0]} F={mesh_raw.faces.shape[0]}")

    # === 产物：原始网格（mm）===
    try:
        _export_trimesh_stl_mm(mesh_raw, os.path.join(out_dir, "01_raw_mesh_mm.stl"))
    except Exception as e:
        print("[DUMP][raw STL][WARN]:", e)

    # 可选诊断：VTK 边界统计
    _vtk_boundary_report(mesh_raw, tag="open_raw", outdir=out_dir)

    # ==== 2) 体素网格（自适应体素，限尺） ====
    grid, voxel_used_m = make_grid_from_mesh_with_limits(
        mesh_raw, voxel_m, pad_vox,
        max_dim=max_dim
    )

    _tick("grid ready")

    # ==== 3) 网格补洞（仅补小孔） ====
    mesh_filled, info = mesh_fill_holes_auto(
        mesh_raw,
        max_hole_diam_mm=hole_diam,
        prefer_vtk=True,
    )
    print("[FillHoles] info:", info)
    _tick("holes handled")

    # === 产物：补洞后网格（mm）===
    try:
        _export_trimesh_stl_mm(mesh_filled, os.path.join(out_dir, "02_filled_mesh_mm.stl"))
    except Exception as e:
        print("[DUMP][filled STL][WARN]:", e)

    # 额外诊断：补洞后是否已“全封口”
    b_edges, n_lines, _lens = _vtk_boundary_report(mesh_filled, tag="after_fill", outdir=out_dir)
    already_capped = (b_edges == 0 or n_lines == 0)
    # ==== 4) 体素化薄壳（保持原版） ====
    # 多分支、近距离并行血管：为避免不同血管在体素层面被 binary_closing 粘连，
    # 这里关闭体素壳的闭运算，只依赖 02_filled_mesh_mm.stl 的几何填洞。
    occ = triangle_mesh_to_occupancy_shell(mesh_filled, grid, closing_radius=0).astype(bool)
    # 若仍有漏，可试 closing_radius=2
    _tick("voxelized shell")

    # === 产物：壁薄壳（体素等值面）===
    try:
        wall_mesh = _voxel_mask_to_trimesh(occ, grid)
        if wall_mesh is not None:
            _export_trimesh_stl_mm(wall_mesh, os.path.join(out_dir, "03_wall_shell_mm.stl"))
        export_wall_mesh_ply_safe(occ, grid, os.path.join(out_dir, "03_wall_shell.ply"))
    except Exception as e:
        print("[DUMP][wall shell][WARN]:", e)

    # ==== 5) 端口盖片（自动：闭口跳过；开口在 AUTO_CAPS=True 时盖片） ====
    cap_mask = np.zeros_like(occ, bool)
    try:
        if already_capped:
            print("[CAP] mesh already sealed after hole filling; skip caps.")
        else:
            if AUTO_CAPS:
                voxel_mm = float(grid.voxel) * 1000.0
                cap_min_mm = max(1.0, 8.0 * voxel_mm)  # 自适配最小端口半径阈值
                k = (None if (CAP_TOPK is None or CAP_TOPK <= 0) else int(CAP_TOPK))
                cap_mask = build_cap_mask_from_open_ends_voxel(
                    mesh_filled,
                    grid, occ,
                    thick_vox=max(1, int(round(CAP_THICK_M / grid.voxel))),
                    inflate_ratio=float(CAP_INFLATE),
                    min_radius_mm=cap_min_mm,
                    min_points=16,
                    topk=k
                )
                print(f"[CAP][loops] voxels={int(cap_mask.sum())} (AUTO_CAPS=True, topk={k})")
            else:
                print("[CAP] AUTO_CAPS=False; skip caps on open mesh.")
    except Exception as e:
        print("[CAP][loops][WARN]:", e)
    _tick("cap ready")

    # === 5.5) 机制断言：边界可达性 & 贴边检测 ===
    hybrid_wall = (occ | cap_mask)  # ← 仅构造一次，后面复用
    faces = [
        hybrid_wall[0, :, :], hybrid_wall[-1, :, :],
        hybrid_wall[:, 0, :], hybrid_wall[:, -1, :],
        hybrid_wall[:, :, 0], hybrid_wall[:, :, -1],
    ]
    wall_on_border = sum(int(f.sum()) for f in faces)
    free_on_border = sum(int((~f).sum()) for f in faces)
    print(f"[CHK][border] wall_on_border={wall_on_border} free_on_border={free_on_border}")

    # 统计 cap 是否贴边（诊断“过盖/贴边”）
    faces_cap = [
        cap_mask[0, :, :], cap_mask[-1, :, :],
        cap_mask[:, 0, :], cap_mask[:, -1, :],
        cap_mask[:, :, 0], cap_mask[:, :, -1],
    ]
    cap_on_border = sum(int(f.sum()) for f in faces_cap)
    print(f"[CHK][cap@border] voxels={cap_on_border}")

    # 与洪泛逻辑保持一致：对 wall 做 1-voxel 解封后再看边界 free
    hybrid_wall_unsealed = unseal_borders(hybrid_wall.copy(), margin=1)
    faces_us = [
        hybrid_wall_unsealed[0, :, :], hybrid_wall_unsealed[-1, :, :],
        hybrid_wall_unsealed[:, 0, :], hybrid_wall_unsealed[:, -1, :],
        hybrid_wall_unsealed[:, :, 0], hybrid_wall_unsealed[:, :, -1],
    ]
    free_on_border_us = sum(int((~f).sum()) for f in faces_us)
    print(f"[CHK][border:unsealed] free_on_border_us={free_on_border_us}")

    # 额外：A/B 自检（无清隙 vs 有清隙），仅打印
    try:
        out_nc = flood_fill_outside(occ, block_mask=cap_mask, use_clearance=False)
        out_cl = flood_fill_outside(occ, block_mask=cap_mask, use_clearance=True)
        print(f"[CHK][flood:AB] out_nc={int(out_nc.sum())} out_cl={int(out_cl.sum())} | conn={OUTSIDE_CONNECTIVITY} clearance_vox={WALL_CLEARANCE_VOX}")
    except Exception as e:
        print("[CHK][flood:AB][WARN]", e)

    # 只有“解封后也没有 free 种子”才 fail-fast
    if free_on_border_us == 0:
        raise RuntimeError("Borders sealed even after unseal — check PAD / inflate_ratio / cap placement.")

    # === 5.6) 端口几何规模快照（半径分布） ===
    try:
        ports = _detect_port_loops_vtk(mesh_filled, topk=4, min_line_pts=16)
        if ports:
            radii = [float(p['radius_mm']) for p in ports]
            voxel_mm = float(grid.voxel) * 1000.0
            cap_min_mm = max(1.0, 8.0 * voxel_mm)
            print(f"[CHK][ports] top radii (mm): {np.round(radii,3)}  | min_radius_mm={cap_min_mm:.3f} inflate={CAP_INFLATE}")
            if not (0.5 <= max(radii) <= 5.0):
                print("[CHK][ports][WARN] suspicious port scale — re-check STL units or voxel size.")
    except Exception as e:
        print("[CHK][ports][WARN] port radius quick-check failed:", e)

    try:
        hybrid_mesh_dbg = _voxel_mask_to_trimesh(hybrid_wall, grid)
        if hybrid_mesh_dbg is not None:
            _export_trimesh_stl_mm(hybrid_mesh_dbg, os.path.join(out_dir, "05b_hybrid_wall_mm.stl"))
    except Exception as e:
        print("[DUMP][hybrid wall][WARN]:", e)

    # 产物：盖片与混合壳（便于排查）
    try:
        if cap_mask.any():
            cap_mesh = _voxel_mask_to_trimesh(cap_mask, grid)
            if cap_mesh is not None:
                _export_trimesh_stl_mm(cap_mesh, os.path.join(out_dir, "04_cap_only_mm.stl"))
                export_wall_mesh_ply_safe(cap_mask.astype(np.uint8), grid, os.path.join(out_dir, "04_cap_only.ply"))
            # 统一使用上面已构造的 hybrid_wall
            hybrid_mesh = _voxel_mask_to_trimesh(hybrid_wall, grid)
            if hybrid_mesh is not None:
                _export_trimesh_stl_mm(hybrid_mesh, os.path.join(out_dir, "05_open_plus_caps_shell_mm.stl"))
                export_wall_mesh_ply_safe(hybrid_wall.astype(np.uint8), grid, os.path.join(out_dir, "05_open_plus_caps_shell.ply"))
        else:
            print("[DUMP] cap_mask is empty; skip cap dumps.")
    except Exception as e:
        print("[DUMP][caps/hybrid][WARN]:", e)

    # ==== 6) 拓扑内腔分割（恢复“原版”语义） ====
    # 说明：
    #   - rmin_vox=4：要求内腔里任意一点到壁的 EDT >= 4 个体素，太细的缝直接去掉
    #   - min_voxels=2000：小于 2000 体素的小连通域当成噪声过滤掉
    inside, outside = segment_inside_topo(
        occ=occ, cap_mask=cap_mask
    )
    # 如果 inside 体素数非常少，说明这次分割失败了，用稍微加厚的壳重算一遍
    if int(inside.sum()) < 1000:
        print(f"[SEG][FAIL] inside too small ({int(inside.sum())} voxels) — stop to debug (no wall dilation fallback).")
        raise RuntimeError("Segmentation failed (inside too small). Check caps/border seeds/voxel size instead of dilating wall.")
    # --- 强一致性 sanity（失败就立刻停，避免错误传导到ESDF/下游规划） ---
    if (inside & outside).any():
        raise RuntimeError("SEG sanity failed: inside overlaps outside.")
    if (inside & occ).any():
        raise RuntimeError("SEG sanity failed: inside overlaps wall(occ).")
    if (outside & occ).any():
        raise RuntimeError("SEG sanity failed: outside overlaps wall(occ).")

    cover = float((inside | outside | occ).mean())
    if cover < 0.95:
        print(f"[CHK][cover][WARN] coverage={cover:.3f} (<0.95). There may be large unknown voids/leaks.")

    print(f"[SEG] wall={int(occ.sum())} inside={int(inside.sum())} outside={int(outside.sum())} | "
          f"ratios: wall={occ.mean():.2%} inside={inside.mean():.2%} outside={outside.mean():.2%}")
    _tick("inside/outside segmented")

    # === 6.5) 机制层 Sanity：体素比例基准 ===
    ratio_wall   = float(occ.mean())
    ratio_inside = float(inside.mean())
    ratio_out    = float(outside.mean())
    print(f"[CHK][ratios] wall={ratio_wall:.3%} inside={ratio_inside:.3%} outside={ratio_out:.3%}")

    # 常模：outside 应为主量；若显著偏小，多为边界无种子/过盖/贴边等本质问题
    if ratio_out < 0.30:
        print("[CHK][ratios][WARN] outside unusually small — check border seeds / caps too thick / PAD too small.")

    if ratio_out < 0.20:
        raise RuntimeError(
            f"outside ratio is implausibly small ({ratio_out:.2%}); refusing to "
            "change connectivity or dilate the wall automatically"
        )

    # 若 outside 为空，直接机制性 fail-fast，避免错误传导
    if not outside.any():
        print(f"[FAILCTX] connectivity={OUTSIDE_CONNECTIVITY} WALL_CLEARANCE_VOX={WALL_CLEARANCE_VOX} PAD={PAD_MARGIN_VOX} voxel={grid.voxel}")
        raise RuntimeError("Outside region empty after flood-fill — investigate border seeds / cap touching the domain boundary.")

    # 表面 STL 与 MHA 只用于排查，默认不生成，避免把诊断文件混入场景输入。
    if WRITE_DEBUG_MESHES:
        try:
            in_mesh = _voxel_mask_to_trimesh(inside, grid)
            if in_mesh is not None:
                _export_trimesh_stl_mm(in_mesh, os.path.join(out_dir, "inside_surface_mm.stl"))
        except Exception as e:
            print("[调试输出][inside STL]：", e)
        try:
            _save_mask_as_mha(inside.astype(np.uint8), grid, os.path.join(out_dir, "08_inside_solid.mha"))
        except Exception as e:
            print("[调试输出][inside MHA]：", e)

    # === 6.x) 内腔联通性体检（仅日志，不再导出冗余表面 STL） ===
    try:
        cc, ncc = ndi.label(inside.astype(bool))
        sizes = np.bincount(cc.ravel()); sizes[0] = 0
        if ncc > 0:
            order = np.argsort(-sizes)
            print(f"[INSIDE][CC] components={int(ncc)}  sizes_top5={sizes[order[:5]].tolist()}")
        else:
            print("[INSIDE][CC] no connected components found.")
    except Exception as e:
        print("[INSIDE][CC][WARN]:", e)

    # 如果 inside 仍然为空，导出可视化排查
    if not inside.any():
        print("[SEG][WARN] inside is empty — dumping quick debug meshes to check caps/leak.")
        if WRITE_DEBUG_MESHES:
            try:
                wm = _voxel_mask_to_trimesh(occ, grid)
                if wm is not None:
                    _export_trimesh_stl_mm(wm, os.path.join(out_dir, "debug_wall_shell_mm.stl"))
                if cap_mask.any():
                    cm = _voxel_mask_to_trimesh(cap_mask, grid)
                    if cm is not None:
                        _export_trimesh_stl_mm(cm, os.path.join(out_dir, "debug_cap_mask_mm.stl"))
            except Exception as e:
                print("[SEG][WARN] dump debug stl failed:", e)

    # ==== 7) ESDF（m）+ 窄带清理/符号校正 ====
    esdf_m, esdf_band_stats = compute_esdf_band_inside_only(
        occ=occ,
        inside=inside,
        voxel=grid.voxel,
        band_mm=float(ESDF_BAND_MM),
        outside_trunc_m=float(ESDF_OUTSIDE_TRUNC_M),
        wall_offset_vox=float(ESDF_WALL_OFFSET_VOX),
    )

    esdf_m, esdf_fix_stats = validate_and_fix_esdf(
        esdf_m, occ, inside, voxel_m=grid.voxel,
        zero_band_vox=ZERO_BAND_RATIO
    )

    # 合并统计，写入 meta.yaml
    esdf_stats = {}
    esdf_stats.update(esdf_band_stats)
    esdf_stats.update({"fix_" + k: v for k, v in esdf_fix_stats.items()})

    print("[ESDF] band stats:", esdf_band_stats)
    print("[ESDF] fix  stats:", esdf_fix_stats)
    _tick("esdf (band) computed & fixed")

    # ==== 10) 保存体数据/元数据/壁面网格 ====
    save_all_outputs(out_dir, grid, occ, inside, outside, esdf_m, esdf_stats=esdf_stats)
    _tick("volumes/meta saved")

    _tick("all done")
    print("\n✅ All done.")


if __name__ == "__main__":
    try:
        _tick("init")
        main()
    except KeyboardInterrupt:
        print("\n[Ctrl-C] aborted.")
    except Exception as e:
        print("[FATAL]", e)
        traceback.print_exc()
        sys.exit(1)
