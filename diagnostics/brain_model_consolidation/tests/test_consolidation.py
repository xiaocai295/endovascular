"""brain_model_consolidation 离线单元测试。

运行:
    cd endovascular && source activate.sh && python -m unittest discover -s diagnostics/brain_model_consolidation/tests -v
"""
from __future__ import annotations

import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
sys.path.insert(0, str(ENDO / "repositories/stEVE_bench"))

from eve_bench import brain_assets  # noqa: E402
from eve_bench import device_profile  # noqa: E402
from eve_bench.pathfinder import ReferencePathSet  # noqa: E402


class TestBrainAssets(unittest.TestCase):
    def test_manifest_verify_all(self):
        verified = brain_assets.verify_all(force_sha=False)
        self.assertGreaterEqual(len(verified), 14)
        m = brain_assets.load_manifest(verify=False)
        for key, a in m["assets"].items():
            p = (ENDO / a["path"]).resolve()
            self.assertIn(brain_assets.ENDO_ROOT, p.parents, key)
            self.assertTrue(p.exists(), key)
            self.assertFalse(Path(a["path"]).is_absolute(), key)

    def test_scene_paths_are_inside_endovascular(self):
        sp = brain_assets.scene_paths(verify=True)
        for k in ("collision_mesh", "visual_mesh", "branches"):
            self.assertIn(ENDO, Path(sp[k]).resolve().parents, k)
        self.assertNotEqual(Path(sp["collision_mesh"]).name,
                            Path(sp["visual_mesh"]).name)
        self.assertIn("visual", Path(sp["visual_mesh"]).name)

    def test_grid_matches_meta(self):
        m = brain_assets.load_manifest(verify=True)
        self.assertEqual(tuple(m["scene"]["grid"]["shape_zyx"]), (922, 1211, 1079))

    def test_negative_sha_mismatch(self):
        m = brain_assets.load_manifest(verify=False)
        bad = json.loads(json.dumps(m))
        bad["assets"]["sofa_branches_json"]["sha256"] = "0" * 64
        with self.assertRaises(brain_assets.BrainAssetError):
            brain_assets.verify_asset("sofa_branches_json", manifest=bad, force_sha=True)

    def test_negative_path_escape(self):
        with self.assertRaises(brain_assets.BrainAssetError):
            brain_assets._resolve(Path("../vascular_navigation/data/raw/brain/brain_vascular.stl"))
        with self.assertRaises(brain_assets.BrainAssetError):
            brain_assets._resolve(Path("/etc/passwd"))


class TestReferenceManifests(unittest.TestCase):
    def test_stitched_profile(self):
        t = ReferencePathSet(None, None, 5,
                             "data/ica_paths/brain_stitched/manifest.json", split="train")
        self.assertEqual(t.path_kind, "centerline_stitched_unsmoothed")
        self.assertFalse(t.ca_dfr_optimized)
        self.assertEqual(t.path_unit, "mm")
        self.assertEqual(t.n_paths, 35)

    def test_ca_dfr_profile(self):
        t = ReferencePathSet(None, None, 5,
                             "data/ica_paths/brain_ca_dfr/manifest.json", split="all")
        self.assertEqual(t.path_kind, "ltto_ca_dfr_smoothed")
        self.assertTrue(t.ca_dfr_optimized)
        self.assertEqual(t.path_unit, "m")
        self.assertEqual(t.n_paths, 26)

    def test_wire_only_manifest(self):
        t = ReferencePathSet(None, None, 5,
                             "data/ica_paths/brain_wire_only_train/manifest.json", split="all")
        self.assertEqual(t.n_paths, 16)

    def test_negative_legacy_list_manifest(self):
        tmp = Path(tempfile.mkdtemp())
        p = tmp / "legacy.json"
        p.write_text(json.dumps([{"branch": "brain_branch_1", "out": "x.npy",
                                  "status": "ok"}]))
        with self.assertRaises(ValueError):
            ReferencePathSet(None, None, 5, str(p), split="all")
        shutil.rmtree(tmp)

    def test_negative_unit_mismatch(self):
        with self.assertRaises(ValueError):
            ReferencePathSet(None, None, 5,
                             "data/ica_paths/brain_ca_dfr/manifest.json",
                             split="all", path_unit="mm")

    def test_negative_sha_tamper(self):
        src = ENDO / "data/ica_paths/brain_stitched/manifest.json"
        m = json.loads(src.read_text())
        m["paths"][0]["sha256"] = "f" * 64
        tmp = Path(tempfile.mkdtemp())
        p = tmp / "tampered.json"
        p.write_text(json.dumps(m))
        with self.assertRaises(ValueError):
            ReferencePathSet(None, None, 5, str(p), split="all")
        shutil.rmtree(tmp)


class TestDeviceProfiles(unittest.TestCase):
    def test_production_pairing(self):
        phy = device_profile.load_physics_profile("production_point_line_v1")
        self.assertEqual(phy["collision_model"], "point_line")
        self.assertAlmostEqual(phy["contact_distance_mm"], 0.15)
        self.assertEqual(phy["status"], "production")

    def test_candidate_pairing(self):
        phy = device_profile.load_physics_profile("candidate_sphere_line_v1")
        self.assertEqual(phy["collision_model"], "sphere_line")
        self.assertAlmostEqual(phy["contact_distance_mm"], 0.02)
        self.assertEqual(phy["status"], "candidate_not_in_production")

    def test_devices(self):
        d = device_profile.resolve_devices("mirage_marathon_v1")
        gw, ct = d["micro_guidewire"], d["micro_catheter"]
        self.assertAlmostEqual(gw["tip_outer_diameter"], 0.203)
        self.assertAlmostEqual(gw["straight_outer_diameter"], 0.305)
        self.assertAlmostEqual(gw["young_modulus_tip"], 423600.0)
        self.assertAlmostEqual(gw["tip_radius"], 2.0)
        self.assertAlmostEqual(gw["tip_length"], 2.51327412287185, places=6)
        self.assertAlmostEqual(ct["tip_outer_diameter"], 0.50)
        self.assertAlmostEqual(ct["straight_outer_diameter"], 0.90)
        self.assertAlmostEqual(ct["young_modulus_tip"], 79400.0)

    def test_negative_unknown_profile(self):
        with self.assertRaises(device_profile.DeviceProfileError):
            device_profile.load_physics_profile("nope")
        with self.assertRaises(device_profile.DeviceProfileError):
            device_profile.load_device_profile("nope")


class TestNoLegacyRuntime(unittest.TestCase):
    def test_no_cross_project_literal(self):
        files = [
            ENDO / "repositories/stEVE_bench/eve_bench/cerebrovascular.py",
            ENDO / "repositories/stEVE_bench/eve_bench/pathfinder.py",
            ENDO / "repositories/stEVE_bench/eve_bench/brain_assets.py",
            ENDO / "convert_brain_scene.py",
        ]
        for f in files:
            text = f.read_text(encoding="utf-8")
            self.assertNotIn("/data1/wangtao/lerobot_training/vascular_navigation", text, f)
            self.assertNotIn("vascular_navigation/data", text, f)

    def test_env_construction_uses_local_manifest(self):
        from eve_bench import MechanicalThrombectomy
        env = MechanicalThrombectomy(
            reference_path_manifest="data/ica_paths/brain_stitched/manifest.json",
            path_split="train",
            physics_profile="production_point_line_v1",
        )
        self.assertIn("endovascular", env.brain_asset_manifest)
        self.assertEqual(env.contact_distance_mm, 0.15)
        self.assertEqual(env.collision_model, "point_line")


def _load_patched_adapter():
    import eve.intervention.simulation as sim_pkg
    import eve.intervention.simulation.sofabeamadapter as base
    cand = ENDO / "diagnostics/brain_model_consolidation/candidate"
    # 仅测试进程内：让补丁的相对 import 能找到 candidate/collision_radius.py
    if str(cand) not in sim_pkg.__path__:
        sim_pkg.__path__.insert(0, str(cand))
    src = (cand / "sofabeamadapter_v31.py").read_text(encoding="utf-8")
    ns = dict(base.__dict__)
    ns["__name__"] = "patched_sofabeamadapter"
    exec(compile(src, "sofabeamadapter_v31.py", "exec"), ns)
    return ns["SofaBeamAdapter"]


class _FakeSofa:
    def __init__(self):
        self.animate_calls = 0
        self.sim = SimpleNamespace(animate=self._animate, reset=lambda root: None,
                                   init=lambda root: None, unload=lambda root: None)
        self.Simulation = self.sim

    def _animate(self, root, dt):
        self.animate_calls += 1


class TestSafetyLatch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.Cls = _load_patched_adapter()

    def _bare(self, stopped=False):
        o = object.__new__(self.Cls)
        o._safety_stopped = stopped
        o._safety_info = None
        o._safety_failure = None
        o._safety_trace = []
        o._substep_index = 0
        o._prev_substep_snapshot = None
        o._record_substeps = False
        o._mapping_snapshots = []
        o._last_radii = None
        o._last_distribution = None
        o._safety_fn = None
        o._safety_tol = 0.02
        o.dt_simulation = 0.003
        o._sofa = _FakeSofa()
        o._sofa_runtime = SimpleNamespace()
        o.root = SimpleNamespace()
        return o

    def test_safety_fn_required(self):
        src = (ENDO / "diagnostics/brain_model_consolidation/candidate"
               / "sofabeamadapter_v31.py").read_text(encoding="utf-8")
        self.assertIn("safety_fn is required in production", src)
        self.assertIn("allow_no_safety", src)

    def test_step_does_not_animate_after_stop(self):
        o = self._bare(stopped=True)
        o.step(np.zeros((1, 2)), 0.003)
        self.assertEqual(o._sofa.animate_calls, 0)

    def test_first_failure_snapshot_not_overwritten(self):
        o = self._bare()
        o._instruments_combined = SimpleNamespace(
            CollisionModel=SimpleNamespace(
                CollisionDOFs=SimpleNamespace(position=SimpleNamespace(value=np.zeros((2, 3)))),
                instrument_spheres=SimpleNamespace(listRadius=SimpleNamespace(value=np.array([0.1, 0.1]))),
            ),
            m_ircontroller=SimpleNamespace(xtip=SimpleNamespace(value=np.array([1.0]))),
        )
        o._read_actual_mapping = lambda: {
            "updateOk": np.array([False]), "updateError": np.array(["boom"]),
        }
        o._after_substep()
        first = o._safety_failure["info"]["substep"]
        o._after_substep()
        self.assertTrue(o._safety_stopped)
        self.assertEqual(o._safety_failure["info"]["substep"], first)

    def test_reset_clears_only_after_valid_state(self):
        o = self._bare(stopped=True)
        o._dof_positions = np.zeros((3, 3))
        o._instruments_combined = SimpleNamespace(
            m_ircontroller=SimpleNamespace(xtip=SimpleNamespace(value=np.array([0.1])))
        )
        o._update_properties = lambda: None
        o._compute_python_distribution = lambda: None
        o._apply_initial_device_state = lambda: None
        o._insertion_point = np.array([0.0, 0.0, 0.0])
        o._insertion_direction = np.array([1.0, 0.0, 0.0])
        o._mesh_path = "m"
        o._guide_mesh_path = None
        o._vessel_visual_path = None
        o._coords_high = np.array([1.0, 1.0, 1.0])
        o._coords_low = np.array([-1.0, -1.0, -1.0])
        o.simulation_error = False
        o.reset(np.array([0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), "m",
                devices=[], coords_high=o._coords_high, coords_low=o._coords_low)
        self.assertFalse(o._safety_stopped)

    def test_reset_keeps_latch_on_invalid_state(self):
        o = self._bare(stopped=True)
        o._dof_positions = np.array([[np.nan, 0.0, 0.0]])
        o._instruments_combined = SimpleNamespace(
            m_ircontroller=SimpleNamespace(xtip=SimpleNamespace(value=np.array([0.1])))
        )
        o._update_properties = lambda: None
        o._compute_python_distribution = lambda: None
        o._apply_initial_device_state = lambda: None
        o._insertion_point = np.array([0.0, 0.0, 0.0])
        o._insertion_direction = np.array([1.0, 0.0, 0.0])
        o._mesh_path = "m"
        o._guide_mesh_path = None
        o._vessel_visual_path = None
        o._coords_high = np.array([1.0, 1.0, 1.0])
        o._coords_low = np.array([-1.0, -1.0, -1.0])
        o.simulation_error = False
        with self.assertRaises(RuntimeError):
            o.reset(np.array([0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), "m",
                    devices=[], coords_high=o._coords_high, coords_low=o._coords_low)
        self.assertTrue(o._safety_stopped)


if __name__ == "__main__":
    unittest.main(verbosity=2)
