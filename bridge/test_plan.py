"""Run with python -B -m unittest bridge.test_plan.

Set SPRAYBOT_ROOT to include the slower end-to-end RobotSim test.
"""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

if __package__:
    from . import plan
else:
    import plan


def payload():
    return {
        "pointsSha256": plan.CHAIR_SHA,
        "trajectory": {
            "stroke_count": 1, "point_count": 2,
            "strokes": [{"positions_mm": [[0, 0, 1], [0, 0, 2]], "aim": [[0, 0, 1], [0, 0, 1]]}],
        },
    }


def invoke(root, request):
    return subprocess.run(
        [sys.executable, "-B", str(Path(__file__).with_name("plan.py")), str(root)],
        input=json.dumps(request).encode(), capture_output=True, timeout=plan.plan_budget()+30, check=False,
    )


class TestBridge(unittest.TestCase):
    def test_budget_follows_gateway_and_reserves_finish_time(self):
        for value, seconds in [("60", 54), ("300", 280), ("900", 880), ("3600", 3580),
                               ("", 880), ("59", 880), ("3601", 880), ("1.5", 880)]:
            with patch.dict(os.environ, SPRAYBOT_PLAN_TIMEOUT_SEC=value):
                self.assertEqual(plan.plan_budget(), seconds)

    def test_bad_cloud_fails_without_robot_installation(self):
        result = invoke(".", dict(payload(), pointsSha256="0" * 64))
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(result.stdout, b"")
        self.assertIn("原始点云", result.stderr.decode())

    def test_rechecks_installed_cloud_and_normalizes_input(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            points = root / "docs/spray-api-v1/examples/points.npy"
            points.parent.mkdir(parents=True)
            points.write_bytes(b"test")
            with self.assertRaisesRegex(ValueError, "点云摘要"):
                plan.request(payload(), root)
            with patch.object(plan, "CHAIR_SHA", hashlib.sha256(b"test").hexdigest()):
                p = dict(payload(), scene="untrusted/path")
                prepared = plan.request(p, root)
                self.assertNotIn("scene", prepared)
                self.assertTrue(prepared["generation"]["completed"])
                for invalid in (None, [1, 2], [1, True, 2], [0, "1", 2], [0, 0, float("inf")]):
                    with self.assertRaisesRegex(ValueError, "泊位"):
                        plan.request(dict(p, parkFlange=invalid), root)
                self.assertEqual(plan.request(dict(p, parkFlange=[600, 0, 1450]), root), prepared)
                p["trajectory"]["strokes"][0]["aim"][0] = [0, 0, 0]
                with self.assertRaisesRegex(ValueError, "单位向量"):
                    plan.request(p, root)
                p = payload()
                p["trajectory"]["point_count"] = 100
                with self.assertRaisesRegex(ValueError, "总点数"):
                    plan.request(p, root)

    def test_maps_duplicates_and_densification_to_local_destination(self):
        model = payload()["trajectory"]
        model["strokes"].append({"positions_mm": [[0, 0, 0], [0, 0, 0], [18, 0, 0]]})
        data = {"segments": [
            {"id": "1.0", "src": 1, "pts": [2, 3, 4], "angle": 90, "euler": [[0, 0, 0]] * 3},
            {"id": "0", "src": 0, "pts": [0, 1], "angle": 270, "euler": [[0, 0, 0], [0, 12, 0]]},
        ]}
        mapped = list(plan.destination_indices(model, data))
        self.assertEqual([p for _, p, _ in mapped], [0, 1, 2, 2, 0, 1, 1, 1])
        self.assertEqual(mapped[2][2].tolist(), [9., 0., 0.])
        self.assertEqual(mapped[-1][0], "0")

    def test_missing_fcl_keeps_failed_joint_samples_and_reports_incomplete(self):
        validate = Mock(return_value={
            "checks": {
                "collisions": {"status": "not_checked"}, "joint_limits": {"status": "fail"},
                "ik": {"reachable_points": 1, "total_points": 2, "max_orientation_residual_deg": .5},
            },
            "point_count": 2,
            "issues": [{"kind": "joint_limit", "point_index": 0}, {"kind": "ik_not_converged", "point_index": 1}],
        })
        screening = []
        scene = {"workpiece_mesh": "mesh", "turntable_mesh": "table", "joint_path_rad": [[0] * 6] * 2}
        with patch.dict(sys.modules, {"fcl": None, "validator": SimpleNamespace(validate=validate)}):
            issues, tested = plan.validate(Path("."), scene, screening)
        self.assertFalse(tested)
        self.assertTrue(any("未检查" in line for line in screening))
        self.assertEqual(issues, [["关节超限"], ["法兰位姿残差超限"]])
        self.assertEqual(validate.call_args.args[1], {"joint_path_rad": scene["joint_path_rad"]})

    @unittest.skipUnless(os.getenv("SPRAYBOT_ROOT"), "Set SPRAYBOT_ROOT for RobotSim integration")
    def test_chair_via_real_cli(self):
        root = Path(os.environ["SPRAYBOT_ROOT"])
        path = root / "docs/spray-api-v1/examples/trajectory.json"
        trajectory = json.loads(path.read_bytes())
        data = {key: trajectory[key] for key in ("strokes", "stroke_count", "point_count")}
        cache = root / "robotsim/.cache/gr6100_1700_collision_v1.npz"
        before = cache.stat().st_mtime_ns if cache.exists() else None
        outcome = invoke(root, dict(payload(), trajectory=data))
        self.assertEqual(outcome.returncode, 0, outcome.stderr.decode(errors="replace"))
        stages = [line for line in outcome.stderr.decode(errors="replace").splitlines()
                  if line.startswith("SPRAY_STAGE:")]
        self.assertEqual([line.split(":")[1] for line in stages],
                         ["prepare", "validate", "transitions", "parking", "routes", "finish"])
        self.assertEqual(cache.stat().st_mtime_ns if cache.exists() else None, before)
        result = json.loads(outcome.stdout)
        self.assertEqual(result["sourceCount"], data["point_count"])
        self.assertLessEqual(result["maxError"], .4)
        self.assertEqual(result["mountYawDeg"], -90.)
        self.assertEqual(result["tcpOffset"], [-25.5823, -.9602, 206.1415])
        self.assertEqual({s["angle"] for s in result["segments"]}, {0, 90, 180, 270})
        seen, issues = set(), []
        for seg in result["segments"]:
            sid = seg["source"]
            self.assertTrue(seg["samples"])
            self.assertEqual(seg["origin"][:2], [1400, 0])
            for s in seg["samples"]:
                seen.add((sid, s["point"]))
                self.assertTrue(0 <= s["point"] < len(data["strokes"][sid]["positions_mm"]))
                self.assertEqual(len(s["joints"]), 6)
                self.assertEqual(len(s["quaternion"]), 4)
                issues.extend(s["issues"])
        self.assertEqual(len(seen), result["retained"])
        if result["collisionChecked"]:
            self.assertTrue(any("网格相交" in item for item in issues))
        else:
            self.assertTrue(any("未检查" in item for item in result["screening"]))
        park = result["park"]
        self.assertEqual(park["source"], "search")
        self.assertGreaterEqual(park["workpieceMm"], 30)
        self.assertGreaterEqual(park["selfMm"], 25)
        self.assertEqual(len(result["transitions"]), len(result["segments"]) - 1)
        for seg in result["segments"]:
            for side in ("entry", "exit"):
                if side not in seg:
                    continue
                path = seg[side]
                self.assertGreaterEqual(len(path), 2)
                for x, y in zip(path[0 if side == "entry" else -1], park["joints"], strict=True):
                    self.assertAlmostEqual(x, y)
                endpoint = seg["samples"][0 if side == "entry" else -1]["joints"]
                for x, y in zip(path[-1 if side == "entry" else 0], endpoint, strict=True):
                    self.assertAlmostEqual(x, y)
        for item in result["transitions"]:
            i = item["boundary"]
            changed = result["segments"][i-1]["angle"] != result["segments"][i]["angle"]
            self.assertEqual(item["mode"] == "angle", changed)
            self.assertEqual(len(item["waypoints"]), int(item["mode"] == "retreat"))
            if changed and result["collisionChecked"]:
                self.assertIn("exit", result["segments"][i-1])
                self.assertIn("entry", result["segments"][i])


if __name__ == "__main__":
    unittest.main()
