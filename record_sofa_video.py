"""用 SOFA 真实 3D 血管网格渲染 + 慢速开环推进录制 mp4（替代中心线投影）。

用法（需 Xvfb :99 已起）：
    source activate.sh
    DISPLAY=:99 CUDA_VISIBLE_DEVICES=1 python record_sofa_video.py --branch 23
"""
import os
import argparse
import json
import random
import time
from collections import deque

import numpy as np
import cv2
import pyvista as pv
from vtkmodules.vtkFiltersCore import vtkImplicitPolyDataDistance

from eve_rl.util import get_env_from_checkpoint
from eve.visualisation import SofaPygame
from eve.util.coordtransform import tracking3d_to_vessel_cs

PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CHECKPOINT = os.path.join(
    PROJECT_ROOT,
    "results/mt_cerebral/2026-10-28_112312_mt_cerebral_path_v1/checkpoints/checkpoint714288.everl",
)


def find_seed_for_branch(target, branch_name, max_seed=10000):
    n = len(target.entries)
    for s in range(max_seed):
        if target.entries[random.Random(s).randrange(n)]["branch"] == branch_name:
            return s
    raise RuntimeError(f"branch {branch_name} not found")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=DEFAULT_CHECKPOINT)
    ap.add_argument("--collision-mesh", help="仅用于对照实验的独立碰撞网格")
    ap.add_argument("--branch", type=int, required=True)
    ap.add_argument("--out", default="branch_run_sofa.mp4")
    ap.add_argument("--fps", type=int, default=10)
    ap.add_argument("--max-steps", type=int, default=200)
    ap.add_argument("--render-from", type=int, default=0)
    ap.add_argument(
        "--diagnostics-dir",
        help="只读诊断 NDJSON 输出目录；不设置时保持原有观测开销和停止条件",
    )
    ap.add_argument("--wire-trans", type=float, default=8.0)
    ap.add_argument("--wire-rot", type=float, default=0.6)
    ap.add_argument("--cath-trans", type=float, default=6.0)
    ap.add_argument("--cath-rot", type=float, default=0.4)
    ap.add_argument("--cath-min-radius", type=float, default=0.45,
                    help="导管 tip 处血管半径低于此值时导管停止推进（导管 body 半径 0.45mm）")
    ap.add_argument("--dt-sim", type=float, default=None,
                    help="覆盖 SOFA 内部时间步（默认 0.006）；在 env.reset 前生效")
    ap.add_argument("--lmd-contact", type=float, default=None,
                    help="覆盖 LocalMinDistance.contactDistance（mm）")
    ap.add_argument("--lmd-alarm", type=float, default=None,
                    help="覆盖 LocalMinDistance.alarmDistance（mm）")
    ap.add_argument("--lcp-build", action="store_true", default=None,
                    help="LCPConstraintSolver.build_lcp=True（显式构建 W 矩阵，高接触时极慢）")
    ap.add_argument("--lcp-no-build", dest="lcp_build", action="store_false",
                    help="LCPConstraintSolver.build_lcp=False（上游默认，高接触时快得多）")
    ap.add_argument("--centerline-target-branch", type=int, default=None,
                    help="改用 CenterlineRandom 目标（真实中心线点，限定该分支）；绕过 checkpoint 的 manifest 假路径")
    ap.add_argument("--target-seed", type=int, default=0,
                    help="CenterlineRandom 目标点选择的随机种子")
    ap.add_argument("--reference-path-branch", type=int, default=None,
                    help="从中心线重建该分支的真实参考路径（替换 manifest 假 npy），target 用 ReferencePathFinder")
    args = ap.parse_args()

    env = get_env_from_checkpoint(args.checkpoint, "eval")
    env.intervention.make_non_mp()
    # 显式固定为 BeamAdapter 官方碰撞示例的 mu=0.1，避免 checkpoint 历史配置影响对照。
    env.intervention.simulation.friction = 0.1
    # 穿壁对照参数覆盖（在 env.reset/build 前生效）
    if args.dt_sim is not None:
        env.intervention.simulation.dt_simulation = args.dt_sim
    if args.lmd_contact is not None:
        env.intervention.simulation.lmd_contact = args.lmd_contact
    if args.lmd_alarm is not None:
        env.intervention.simulation.lmd_alarm = args.lmd_alarm
    if args.lcp_build is not None:
        env.intervention.simulation.lcp_build = args.lcp_build

    # 染色：导丝橙色、导管蓝色
    devices = env.intervention.devices
    if len(devices) >= 1:
        devices[0].color = (1.0, 0.5, 0.0)
    if len(devices) >= 2:
        devices[1].color = (0.3, 0.55, 1.0)

    env.visualisation = SofaPygame(
        env.intervention, env.interim_target, pathfinder=env.pathfinder
    )

    # 选 branch 对应的 seed
    target = env.intervention.target
    if args.reference_path_branch is not None:
        from eve_bench.pathfinder import ReferencePathFinder
        vessel = env.intervention.vessel_tree
        stitched = f"/tmp/refpaths/brain_branch_{args.reference_path_branch}.npy"
        if os.path.exists(stitched):
            path = np.load(stitched).astype(np.float32)
        else:
            br = vessel[f"brain_branch_{args.reference_path_branch}"]
            path = np.asarray(br.coordinates, dtype=np.float32)
        tmp = f"/tmp/refpath_branch{args.reference_path_branch}.npy"
        np.save(tmp, path)
        env.intervention.target = ReferencePathFinder(
            vessel_tree=vessel,
            fluoroscopy=env.intervention.fluoroscopy,
            threshold=5,
            path_file=tmp,
            path_unit="mm",
            lookahead_mm=5,
        )
        target = env.intervention.target
        seed = args.target_seed
    elif args.centerline_target_branch is not None:
        from eve.intervention.target.centerlinerandom import CenterlineRandom
        env.intervention.target = CenterlineRandom(
            vessel_tree=env.intervention.vessel_tree,
            fluoroscopy=env.intervention.fluoroscopy,
            threshold=5,
            branches=[f"brain_branch_{args.centerline_target_branch}"],
        )
        target = env.intervention.target
        seed = args.target_seed
    else:
        seed = find_seed_for_branch(target, f"brain_branch_{args.branch}")

    # 穿壁检测用：血管中心线（vessel CS）
    vessel = env.intervention.vessel_tree
    original_mesh_path = vessel.mesh
    if args.collision_mesh:
        vessel.mesh_path = os.path.abspath(args.collision_mesh)
        vessel.mesh = vessel.mesh_path
    cent_all = np.concatenate(
        [np.asarray(b.coordinates, dtype=float) for b in vessel.branches], axis=0
    )
    fluoro = env.intervention.fluoroscopy
    rot = fluoro.image_rot_zx
    ctr = fluoro.image_center
    collision_mesh = pv.read(vessel.mesh)
    original_mesh = pv.read(original_mesh_path)
    wall_distance = vtkImplicitPolyDataDistance()
    wall_distance.SetInput(collision_mesh)
    original_wall_distance = vtkImplicitPolyDataDistance()
    original_wall_distance.SetInput(original_mesh)

    # MonoPlaneStatic.reset 不会向 SOFA 传 seed；单独固定所有对照的器械初始旋转。
    env.intervention.simulation._rng = np.random.default_rng(0)
    env.reset(seed=seed)
    target = env.intervention.target
    insertion = vessel.insertion
    sim_insertion = np.asarray(env.intervention.simulation._insertion_point, dtype=float)
    if not np.allclose(sim_insertion, insertion.position):
        raise RuntimeError(
            f"SOFA 插入点与血管树不一致: {sim_insertion} vs {insertion.position}"
        )
    print(
        f"fixed insertion: position={np.asarray(insertion.position).tolist()}, "
        f"direction={np.asarray(insertion.direction).tolist()}, "
        f"rotations={np.asarray(env.intervention.simulation.rotations).tolist()}, "
        f"seed={seed}, target=brain_branch_{args.branch}, friction=0.1",
        flush=True,
    )
    goal_track = np.asarray(target.coordinates3d, dtype=float)

    frames = []

    def wire_tip_track():
        tr = np.asarray(fluoro.device_trackings3d[0], dtype=float)
        return tr[0] if tr.ndim == 2 and len(tr) else None

    def cath_tip_track():
        tr = np.asarray(fluoro.device_trackings3d[1], dtype=float)
        return tr[0] if tr.ndim == 2 and len(tr) else None

    # reset 后 target 已有 path3d / path_radii（tracking 系，逐点血管半径 mm）
    _path3d = np.asarray(target.path3d, dtype=float)
    _radii = np.asarray(target.path_radii, dtype=float)

    def vessel_radius_at(pt_track):
        pt = np.asarray(pt_track, dtype=float).reshape(1, 3)
        i = int(np.argmin(np.linalg.norm(_path3d - pt, axis=1)))
        return float(_radii[i])

    def tip_to_vessel(pt_track):
        return np.asarray(
            tracking3d_to_vessel_cs(pt_track.reshape(1, 3), rot, ctr)[0], dtype=float
        )

    def tip_to_centerline(pt_track):
        p = tip_to_vessel(pt_track)
        return float(np.linalg.norm(cent_all - p, axis=1).min())

    def tip_to_wall(pt_track):
        return float(wall_distance.EvaluateFunction(tip_to_vessel(pt_track)))

    def tip_to_original_wall(pt_track):
        return float(original_wall_distance.EvaluateFunction(tip_to_vessel(pt_track)))

    def grab(step, d_tgt, extra=""):
        if step < args.render_from:
            return
        f = env.render()
        if f is None:
            return
        img = np.asarray(f).copy()
        txt = f"branch {args.branch}  step {step}  tip->tgt {d_tgt:.1f}mm{extra}"
        cv2.putText(img, txt, (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        frames.append(img)

    tw = wire_tip_track()
    grab(0, float(np.linalg.norm(tw - goal_track)))

    step = 0
    terminal = truncation = penetrated = False
    max_dc = 0.0
    min_wall_signed = float("inf")
    min_wall_original = float("inf")
    max_contacts = 0
    max_line_contacts = 0
    dg = float(np.linalg.norm(tw - goal_track))
    internal_step = 0
    last_internal_tip = None
    last_internal_tip_prev = None
    last_xtip = None
    last_internal_tips = {}
    diagnostics_dir = (
        os.path.abspath(args.diagnostics_dir) if args.diagnostics_dir else None
    )
    if diagnostics_dir:
        os.makedirs(diagnostics_dir, exist_ok=True)
    diagnostics_log = (
        os.path.join(diagnostics_dir, "trae-debug-log-sofa-tip-penetration.ndjson")
        if diagnostics_dir
        else None
    )
    diagnostic_window = deque(maxlen=32)
    diagnostic_state = {"configured": False, "monitoring": False, "dumped": False}

    def append_diagnostic(record):
        with open(diagnostics_log, "a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, separators=(",", ":")) + "\n")

    def sofa_value(obj, name):
        try:
            return np.asarray(getattr(obj, name).value).tolist()
        except (AttributeError, TypeError, ValueError):
            return "unavailable"

    def configure_diagnostics(sim):
        if diagnostic_state["configured"]:
            return
        actual_devices = []
        shape_fields = (
            "length", "straightLength", "radius", "radiusExtremity",
            "innerRadius", "innerRadiusExtremity",
            "youngModulus", "youngModulusExtremity", "massDensity",
            "massDensityExtremity", "numEdgesCollis", "densityOfBeams", "keyPoints",
        )
        for device in devices[:2]:
            rest_shape = getattr(
                getattr(sim.root, "topolines_" + device.name),
                "rest_shape_" + device.name,
            )
            actual_devices.append({
                "name": device.name,
                "python": {
                    "length": device.sofa_device.length,
                    "straight_length": device.sofa_device.straight_length,
                    "radius": device.sofa_device.radius,
                    "radius_extremity": device.sofa_device.radius_extremity,
                    "inner_radius": device.sofa_device.inner_radius,
                    "inner_radius_extremity": device.sofa_device.inner_radius_extremity,
                    "young_modulus": device.sofa_device.young_modulus,
                    "young_modulus_extremity": device.sofa_device.young_modulus_extremity,
                    "mass_density": device.sofa_device.mass_density,
                    "mass_density_extremity": device.sofa_device.mass_density_extremity,
                },
                "sofa": {field: sofa_value(rest_shape, field) for field in shape_fields},
            })
        collision_map = sim.root.InstrumentCombined.CollisionModel.collisMap
        try:
            mapping_fields = [str(field) for field in collision_map.getDataFields()]
        except (AttributeError, TypeError):
            mapping_fields = "unavailable"
        append_diagnostic({
            "runId": os.path.basename(diagnostics_dir),
            "hypothesisId": ["H1", "H2", "H3", "H4", "H5"],
            "eventType": "config",
            "outerStep": step + 1,
            "internalStep": internal_step,
            "branch": args.branch,
            "seed": seed,
            "insertion": np.asarray(insertion.position).tolist(),
            "insertionDirection": np.asarray(insertion.direction).tolist(),
            "initialRotations": np.asarray(sim.rotations).tolist(),
            "dt": float(sim.root.dt.value),
            "collisionMesh": os.path.abspath(vessel.mesh),
            "originalMesh": os.path.abspath(original_mesh_path),
            "radiusMarginMm": 0.0,
            "rollingWindowSubsteps": diagnostic_window.maxlen,
            "collisionDeviceIdentity": (
                "unavailable: MultiAdaptiveBeamMapping._idm_instrumentList is private; "
                "collision rows therefore do not claim active/device identity"
            ),
            "collisionMapDataFields": mapping_fields,
            "contactPointLayout": "model1, position1, model2, position2 (ContactListener.h L66-L76)",
            "devices": actual_devices,
        })
        diagnostic_state["configured"] = True

    def sofa_point(value):
        return np.asarray([value.x, value.y, value.z], dtype=float).tolist()

    def contact_snapshot(listener):
        points = listener.getContactPoints() or []
        try:
            elements = [list(map(int, element)) for element in listener.getContactElements()]
        except (AttributeError, TypeError, ValueError):
            elements = "unavailable"
        try:
            distances = np.asarray(listener.getDistances(), dtype=float).tolist()
        except (AttributeError, TypeError, ValueError):
            distances = "unavailable"
        rows = []
        for index, contact in enumerate(points):
            rows.append({
                "contactIndex": index,
                "model1": int(contact[0]),
                "position1": sofa_point(contact[1]),
                "model2": int(contact[2]),
                "position2": sofa_point(contact[3]),
                "elements": elements[index] if isinstance(elements, list) and index < len(elements) else "unavailable",
                "distance": distances[index] if isinstance(distances, list) and index < len(distances) else "unavailable",
                "normal": "unavailable_from_getContactPoints",
            })
        return rows

    def nearest_cell(mesh, point):
        try:
            cell_id = int(mesh.find_closest_cell(np.asarray(point, dtype=float)))
            cell = mesh.get_cell(cell_id)
            point_ids = np.asarray(cell.point_ids, dtype=int)
            return {
                "cellId": cell_id,
                "pointIds": point_ids.tolist(),
                "vertices": np.asarray(mesh.points)[point_ids].tolist(),
                "closestPointAndBarycentric": "unavailable",
            }
        except (AttributeError, IndexError, TypeError, ValueError) as exc:
            return {"unavailable": str(exc)}

    def geometry_rows(points, indices=None, arcs=None, device=None, inserted=None):
        rows = []
        for local_index, point in enumerate(np.asarray(points, dtype=float)):
            index = local_index if indices is None else int(indices[local_index])
            arc = None if arcs is None else float(arcs[local_index])
            radius = None
            local_device_arc = None
            if device is not None:
                local_device_arc = device.sofa_device.length - inserted + arc
                radius = (
                    device.sofa_device.radius_extremity
                    if local_device_arc >= device.sofa_device.straight_length
                    else device.sofa_device.radius
                )
            coarse = float(wall_distance.EvaluateFunction(point))
            original = float(original_wall_distance.EvaluateFunction(point))
            rows.append({
                "index": index,
                "arcLengthMm": arc,
                "localDeviceArcMm": local_device_arc,
                "xyz": np.asarray(point).tolist(),
                "coarseDistanceMm": coarse,
                "originalDistanceMm": original,
                "outerRadiusMm": radius,
                "coarseEnvelopeMm": None if radius is None else coarse - radius,
                "originalEnvelopeMm": None if radius is None else original - radius,
            })
        return rows

    def dump_diagnostics(event_type, outer_step):
        if not diagnostics_dir or diagnostic_state["dumped"]:
            return
        with open(diagnostics_log, "a", encoding="utf-8") as stream:
            for record in diagnostic_window:
                stream.write(json.dumps(record, separators=(",", ":")) + "\n")
            stream.write(json.dumps({
                "runId": os.path.basename(diagnostics_dir),
                "hypothesisId": ["H1", "H2", "H3", "H4", "H5"],
                "eventType": event_type,
                "outerStep": outer_step,
                "internalStep": internal_step,
                "windowSubsteps": len(diagnostic_window),
            }, separators=(",", ":")) + "\n")
        diagnostic_state["dumped"] = True

    def observe_detailed(sim, positions, cumulative_lengths, inserted_lengths):
        started = time.perf_counter()
        configure_diagnostics(sim)
        free_positions = np.asarray(
            sim.root.InstrumentCombined.DOFs.free_position.value
        )[:, :3]
        device_records = []
        geometry_events = []
        for device_index, device in enumerate(devices[:2]):
            inserted = float(inserted_lengths[device_index])
            tip_index = int(np.argmin(np.abs(cumulative_lengths - inserted)))
            active_indices = np.flatnonzero(
                cumulative_lengths <= inserted + 1e-9
            ).tolist()
            if tip_index not in active_indices:
                active_indices.append(tip_index)
                active_indices.sort()
            rows = geometry_rows(
                positions[active_indices], active_indices,
                cumulative_lengths[active_indices], device, inserted,
            )
            for row in rows:
                free_tip_position = free_positions[row["index"]]
                row["freeXyz"] = free_tip_position.tolist()
                row["freeToFinalDisplacementMm"] = float(
                    np.linalg.norm(positions[row["index"]] - free_tip_position)
                )
            tip = positions[tip_index]
            free_tip = free_positions[tip_index]
            tip_row = rows[active_indices.index(tip_index)]
            previous_tip = last_internal_tips.get(device.name)
            last_internal_tips[device.name] = tip.copy()
            events = []
            if min(tip_row["coarseDistanceMm"], tip_row["originalDistanceMm"]) <= 0.0:
                events.append("tip_center_exit")
            if any(min(row["coarseDistanceMm"], row["originalDistanceMm"]) <= 0.0 for row in rows):
                events.append("active_mechanical_center_exit")
            if any(min(row["coarseEnvelopeMm"], row["originalEnvelopeMm"]) <= 0.0 for row in rows):
                events.append("active_mechanical_radius_envelope_exit")
            geometry_events.extend({"device": device.name, "eventType": event} for event in events)
            device_records.append({
                "device": device.name,
                "deviceIndex": device_index,
                "insertedLengthMm": inserted,
                "tipDofIndex": tip_index,
                "tipXyz": tip.tolist(),
                "freeTipXyz": free_tip.tolist(),
                "freeCoarseDistanceMm": float(wall_distance.EvaluateFunction(free_tip)),
                "freeOriginalDistanceMm": float(original_wall_distance.EvaluateFunction(free_tip)),
                "freeToFinalDisplacementMm": float(np.linalg.norm(tip - free_tip)),
                "adjacentDofIndex": max(0, tip_index - 1),
                "adjacentDofXyz": positions[max(0, tip_index - 1)].tolist(),
                "singleStepDisplacementMm": None if previous_tip is None else float(np.linalg.norm(tip - previous_tip)),
                "coarseDistanceMm": tip_row["coarseDistanceMm"],
                "originalDistanceMm": tip_row["originalDistanceMm"],
                "outerRadiusMm": tip_row["outerRadiusMm"],
                "coarseEnvelopeMm": tip_row["coarseEnvelopeMm"],
                "originalEnvelopeMm": tip_row["originalEnvelopeMm"],
                "nearestCoarseCell": nearest_cell(collision_mesh, tip),
                "nearestOriginalCell": nearest_cell(original_mesh, tip),
                "activeMechanicalRows": rows,
                "geometryEvents": events,
            })

        collision_positions = np.asarray(
            sim.root.InstrumentCombined.CollisionModel.CollisionDOFs.position.value
        )[:, :3]
        collision_edges = np.asarray(
            sim.root.InstrumentCombined.CollisionModel.collisEdgeSet.edges.value,
            dtype=int,
        )
        collision_rows = geometry_rows(collision_positions)
        collision_free_positions = np.asarray(
            sim.root.InstrumentCombined.CollisionModel.CollisionDOFs.free_position.value
        )[:, :3]
        for row in collision_rows:
            free_position = collision_free_positions[row["index"]]
            row["freeXyz"] = free_position.tolist()
            row["freeToFinalDisplacementMm"] = float(
                np.linalg.norm(collision_positions[row["index"]] - free_position)
            )
        if len(collision_edges):
            midpoints = collision_positions[collision_edges].mean(axis=1)
            edge_rows = geometry_rows(midpoints)
            for edge_index, row in enumerate(edge_rows):
                row["edgeIndex"] = edge_index
                row["endpointIndices"] = collision_edges[edge_index].tolist()
        else:
            edge_rows = []
        graph_text = str(sim.root.LCP.graph.value).replace("\n", " ")
        record = {
            "runId": os.path.basename(diagnostics_dir),
            "hypothesisId": ["H1", "H2", "H3", "H4", "H5"],
            "eventType": "substep",
            "outerStep": step + 1,
            "internalStep": internal_step,
            "devices": device_records,
            "geometryEvents": geometry_events,
            "xtip": np.asarray(inserted_lengths).tolist(),
            "rotationInstrument": sofa_value(sim.root.InstrumentCombined.m_ircontroller, "rotationInstrument"),
            "indexFirstNode": sofa_value(sim.root.InstrumentCombined.m_ircontroller, "indexFirstNode"),
            "collision": {
                "pointCount": len(collision_rows),
                "edgeCount": len(edge_rows),
                "activeAndDeviceIdentity": "unavailable",
                "points": collision_rows,
                "edgeMidpointsDiscreteNotCCD": edge_rows,
            },
            "pointContacts": contact_snapshot(sim._contact_listener),
            "lineContacts": contact_snapshot(sim._line_contact_listener),
            "lcp": {
                "graphLength": len(graph_text),
                "graphHead": graph_text[:100],
                "graphTail": graph_text[-240:],
                "semantics": "solver iteration error, not penetration depth",
            },
        }
        near_wall = any(
            min(record_device["coarseDistanceMm"], record_device["originalDistanceMm"]) <= 0.5
            or min(
                min(row["coarseEnvelopeMm"], row["originalEnvelopeMm"])
                for row in record_device["activeMechanicalRows"]
            ) <= 0.0
            for record_device in device_records
        )
        if near_wall or geometry_events:
            diagnostic_state["monitoring"] = True
        if diagnostic_state["monitoring"]:
            record["observerElapsedMs"] = (time.perf_counter() - started) * 1000.0
            diagnostic_window.append(record)

    def observe_internal(sim):
        nonlocal internal_step, last_internal_tip, last_internal_tip_prev, last_xtip
        internal_step += 1
        positions = np.asarray(sim.root.InstrumentCombined.DOFs.position.value)[:, :3]
        # 与 TrackingOnly.device_trackings3d 一致：从插入端向器械尖端累计长度。
        lengths = np.linalg.norm(positions[:-1] - positions[1:], axis=1)
        cumulative_lengths = np.concatenate(([0.0], np.cumsum(lengths)))
        inserted_lengths = np.asarray(
            sim.root.InstrumentCombined.m_ircontroller.xtip.value
        )
        guide_idx = int(np.argmin(np.abs(cumulative_lengths - inserted_lengths[0])))
        tip = positions[guide_idx]
        last_internal_tip = tip.copy()
        dw_internal = float(wall_distance.EvaluateFunction(tip))
        dwo_internal = float(original_wall_distance.EvaluateFunction(tip))
        xtip_now = float(inserted_lengths[0])
        if diagnostics_dir:
            observe_detailed(sim, positions, cumulative_lengths, inserted_lengths)
        elif step >= 63 and dw_internal <= 0.6:
            # 第三层骤变定位字段：自由位置壁距、tip 单步位移、控制器目标弧长变化
            free_positions = np.asarray(
                sim.root.InstrumentCombined.DOFs.free_position.value
            )[:, :3]
            free_tip = free_positions[guide_idx]
            dw_free = float(wall_distance.EvaluateFunction(free_tip))
            tip_step_disp = (
                float(np.linalg.norm(tip - last_internal_tip_prev))
                if last_internal_tip_prev is not None
                else 0.0
            )
            xtip_step = (
                xtip_now - last_xtip if last_xtip is not None else 0.0
            )
            contact_points = sim._contact_listener.getContactPoints() or []
            contacts_internal = len(contact_points)
            line_contact_points = sim._line_contact_listener.getContactPoints() or []
            line_contacts_internal = len(line_contact_points)
            tip_contact_gap = min(
                (
                    min(
                        float(np.linalg.norm(tip - np.array([contact[1].x, contact[1].y, contact[1].z]))),
                        float(np.linalg.norm(tip - np.array([contact[3].x, contact[3].y, contact[3].z]))),
                    )
                    for contact in contact_points
                ),
                default=float("inf"),
            )
            collision_positions = np.asarray(
                sim.root.InstrumentCombined.CollisionModel.CollisionDOFs.position.value
            )[:, :3]
            collision_edges = np.asarray(
                sim.root.InstrumentCombined.CollisionModel.collisEdgeSet.edges.value,
                dtype=int,
            )
            starts = collision_positions[collision_edges[:, 0]]
            vectors = collision_positions[collision_edges[:, 1]] - starts
            fractions = np.clip(
                np.sum((tip - starts) * vectors, axis=1)
                / np.maximum(np.sum(vectors * vectors, axis=1), 1e-12),
                0.0,
                1.0,
            )
            tip_segment_gap = float(
                np.linalg.norm(tip - (starts + fractions[:, None] * vectors), axis=1).min()
            )
            physical_wall = float(wall_distance.EvaluateFunction(positions[-1]))
            graph_text = str(sim.root.LCP.graph.value).replace("\n", " ")
            graph_summary = (
                f"head={graph_text[:100]}, len={len(graph_text)}, "
                f"tail={graph_text[-240:]}"
            )
            print(
                f"  internal {internal_step}: outer={step + 1}, "
                f"wall_signed={dw_internal:.6f}mm, "
                f"wall_original={dwo_internal:.6f}mm, "
                f"free_wall={dw_free:.6f}mm, "
                f"tip_step_disp={tip_step_disp:.5f}mm, "
                f"xtip_step={xtip_step:.5f}mm, "
                f"contacts={contacts_internal}, "
                f"line_contacts={line_contacts_internal}, "
                f"tip_contact_gap={tip_contact_gap:.3f}mm, "
                f"tip_segment_gap={tip_segment_gap:.3f}mm, "
                f"physical_wall={physical_wall:.6f}mm, lcp_graph={graph_summary}",
                flush=True,
            )
        last_internal_tip_prev = tip.copy()
        last_xtip = xtip_now
        last_internal_tips[devices[0].name] = tip.copy()
        if dw_internal <= 0.0 or dwo_internal <= 0.0:
            print(
                f"  -> 首次内部越界: internal={internal_step}, outer={step + 1}, "
                f"wall_signed={dw_internal:.6f}mm, wall_original={dwo_internal:.6f}mm, "
                f"tip_vessel={tip.tolist()}",
                flush=True,
            )
            dump_diagnostics("first_guide_tip_exit", step + 1)
            return False
        return True

    env.intervention.simulation._step_observer = observe_internal
    while not (terminal or truncation) and step < args.max_steps:
        # 导管只推进到它能到达的血管：tip 处血管半径 < cath_min_radius 时停，导丝继续
        cath_trans = args.cath_trans
        cath_tip = cath_tip_track()
        extra = ""
        if cath_tip is not None:
            r_c = vessel_radius_at(cath_tip)
            extra = f"  r_cath {r_c:.2f}"
            if r_c < args.cath_min_radius:
                cath_trans = 0.0
                extra += "  STOP"
        action = np.array(
            [args.wire_trans, args.wire_rot, cath_trans, args.cath_rot], dtype=np.float32
        )
        t_step0 = time.perf_counter()
        obs, reward, terminal, truncation, info = env.step(action)
        dt_outer_s = time.perf_counter() - t_step0
        step += 1
        tw = wire_tip_track()
        dg = float(np.linalg.norm(tw - goal_track))
        dc = tip_to_centerline(tw)
        tip_vessel = tip_to_vessel(tw)
        if last_internal_tip is None or not np.allclose(
            last_internal_tip, tip_vessel, atol=1e-6
        ):
            raise RuntimeError(
                f"内部/外层导丝 tip 不一致: {last_internal_tip} vs {tip_vessel}"
            )
        if diagnostics_dir and len(devices) >= 2:
            cath_tip = cath_tip_track()
            cath_vessel = tip_to_vessel(cath_tip)
            internal_cath_tip = last_internal_tips.get(devices[1].name)
            if internal_cath_tip is None or not np.allclose(
                internal_cath_tip, cath_vessel, atol=1e-6
            ):
                raise RuntimeError(
                    f"内部/外层导管 tip 不一致: {internal_cath_tip} vs {cath_vessel}"
                )
        collision_positions = np.asarray(
            env.intervention.simulation.root.InstrumentCombined.CollisionModel.CollisionDOFs.position.value
        )[:, :3]
        tip_collision_gap = float(
            np.linalg.norm(collision_positions - tip_vessel, axis=1).min()
        )
        dw = tip_to_wall(tw)
        dwo = tip_to_original_wall(tw)
        max_dc = max(max_dc, dc)
        min_wall_signed = min(min_wall_signed, dw)
        min_wall_original = min(min_wall_original, dwo)
        contacts = len(env.intervention.simulation._contact_listener.getContactPoints() or [])
        line_contacts = len(
            env.intervention.simulation._line_contact_listener.getContactPoints() or []
        )
        max_contacts = max(max_contacts, contacts)
        max_line_contacts = max(max_line_contacts, line_contacts)
        extra += (
            f"  wall {dw:.2f}  original {dwo:.2f}  contacts {contacts}"
            f"  line_contacts {line_contacts}"
        )
        print(
            f"step {step}: dc={dc:.3f}mm, wall_signed={dw:.3f}mm, "
            f"wall_original={dwo:.3f}mm, contacts={contacts}, "
            f"line_contacts={line_contacts}, "
            f"tip_collision_gap={tip_collision_gap:.3f}mm, "
            f"dt_outer={dt_outer_s:.2f}s",
            flush=True,
        )
        grab(step, dg, extra)
        if dw <= 0.0 or dwo <= 0.0:
            penetrated = True
            print(
                f"  -> 穿壁面 @ step {step} (粗网格壁面距离 {dw:.3f}mm, "
                f"原始网格壁面距离 {dwo:.3f}mm, 离中心线 {dc:.3f}mm, "
                f"tip->tgt {dg:.1f}mm, tip_vessel={tip_vessel.tolist()}, "
                f"tip_collision_gap={tip_collision_gap:.3f}mm)",
                flush=True,
            )
            break

    dump_diagnostics("run_end", step)
    print(
        f"result: steps={step}, penetrated={penetrated}, reached={target.reached}, "
        f"max_tip_to_centerline={max_dc:.3f}mm, min_wall_signed={min_wall_signed:.3f}mm, "
        f"min_wall_original={min_wall_original:.3f}mm, "
        f"final_tip_to_target={dg:.3f}mm, max_contacts={max_contacts}, "
        f"max_line_contacts={max_line_contacts}, truncated={truncation}",
        flush=True,
    )
    env.close()

    if not frames:
        raise RuntimeError("No frames captured")
    h, w = frames[0].shape[:2]
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (w, h))
    for f in frames:
        writer.write(cv2.cvtColor(f, cv2.COLOR_RGB2BGR))
    writer.release()
    print(f"done: {len(frames)} frames, {w}x{h} @ {args.fps}fps -> {args.out}")


if __name__ == "__main__":
    main()