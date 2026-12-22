"""Checks for exact pose reuse and the two conservative collision shortcuts."""
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np
from scipy.spatial import cKDTree

from bridge import native, plan


class TestNative(unittest.TestCase):
    def test_reuse_is_exact_and_does_not_share_mutable_state(self):
        class Kin:
            GR1700 = ()
            calls = 0

            @classmethod
            def from_preset(cls, _):
                return cls()

            def fk_full(self, q):
                self.calls += 1
                return q[:3], np.eye(3), np.zeros((6, 3)), np.tile([0, 1, 0], (6, 1))

        kin = native.planning_kinematics(Kin)
        q = np.arange(6, dtype=float)
        kin.fk_full(q)[0][:] = -1
        np.testing.assert_array_equal(kin.jacobian(q)[:3, 0], [2., 0., 0.])
        self.assertEqual(kin.calls, 1)
        q[0] += 1e-13
        self.assertEqual(kin.fk_full(q)[0][0], q[0])
        self.assertEqual(kin.calls, 2)

    def test_cutoff_preserves_both_sides_of_gate(self):
        engine = Mock(tp_names=["tool"])
        engine._points.side_effect = [(None, np.array([35.])), (None, np.array([180.]))]
        tree = cKDTree([[0., 0., 0.]])
        index, extra = native.margin_index(engine, (tree, 8.), 30.)
        distances = np.array([0., 72.999, 73., 217.999, 218., 5000.])
        points = np.column_stack([distances, np.zeros((len(distances), 2))])
        bounded, _ = index.query(points, workers=-1)
        self.assertTrue(np.isfinite(bounded).all() and np.all(bounded <= distances))
        for radius in (35., 180.):
            np.testing.assert_array_equal(bounded - radius - extra < 30., distances - radius - extra < 30.)

    def test_exclude_only_mounting_pairs_and_collect_all_other_hits(self):
        class Checker:
            def __init__(self, *_):
                self.names = ["base", "ax1", "tool"]
                self.exclusions = {frozenset(["base", "ax1"])}
                self.manager = SimpleNamespace(_objs={n: {"obj": n} for n in self.names})

        validator = SimpleNamespace(MeshChecker=Checker)
        fcl = Mock()
        fcl.collide.return_value = 1
        with native.filtered_pairs(validator, fcl):
            checker = validator.MeshChecker(None, None)
            hit, names = checker.manager.in_collision_internal(return_names=True)
            self.assertTrue(hit)
            self.assertEqual(names, {("base", "tool"), ("ax1", "tool")})
            self.assertEqual(fcl.collide.call_count, 2)
        self.assertIs(validator.MeshChecker, Checker)

    @unittest.skipUnless(os.getenv("SPRAYBOT_ROOT"), "Requires delivered RobotSim and python-fcl")
    def test_mesh_checker_matches_original_at_every_sample(self):
        root = Path(os.environ["SPRAYBOT_ROOT"])
        data = root / "results/dayan/Chair_00072/robot"
        scene = json.loads((data / "planned-scene.json").read_bytes())
        scene.update(plan.station(root))
        sys.path.insert(0, str(root / "robotsim/validation"))
        self.addCleanup(sys.path.pop, 0)
        import fcl
        import validator

        def hits():
            report = validator.validate(data / "planned-poses.json", scene, joint_sample_deg=1.)
            return (report["checks"]["collisions"]["samples"],
                    sorted((x["point_index"], x["interpolation_fraction"], x["pair"])
                           for x in report["issues"] if x["kind"] == "collision_or_margin"))

        original = hits()
        self.assertTrue(original[1])
        with native.filtered_pairs(validator, fcl):
            self.assertEqual(hits(), original)
