"""Tests use a synthetic IK and clearance oracle, without RobotSim assets."""
import json
import unittest

import numpy as np

if __package__:
    from .parking import choose_park
else:
    from parking import choose_park


class Cell:
    """Each synthetic IK solution encodes its call number in J1 (degrees)."""
    LIMITS = np.radians([[-180., 180.]] * 6)

    def __init__(self):
        self.calls, self.sweeps, self.self_batches = [], [], []
        self.unreachable = set()
        self.overrides = {}
        self.own = lambda i: 25.
        self.clear = lambda i, angle: 30.
        self.tree = object()
        self.origin = np.array([1400., 0., 303.499504])

    def kin(self):
        return self

    def _continuous_euler(self, aim, groups):
        np.testing.assert_array_equal(aim, [[1., 0., 0.]])
        np.testing.assert_array_equal(groups, [0])
        return [[0., 90., 0.]]

    def Rzyx(self, z, y, x):
        np.testing.assert_array_equal([z, y, x], [0., 90., 0.])
        return np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])

    def ik(self, position, rotation, *, seed, extra_seeds, max_iter):
        np.testing.assert_array_equal(rotation[:, 2], [1., 0., 0.])
        self.calls.append((position.tolist(), np.degrees(seed), extra_seeds, max_iter))
        i = len(self.calls)
        q = np.radians([self.overrides.get(i, i), 0, 0, 0, 0, 0])
        return q, i not in self.unreachable

    def rz(self, angle):
        self.angle = angle
        c, s = np.cos(np.radians(angle)), np.sin(np.radians(angle))
        return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])

    def self_clearance(self, qs, *, margin):
        np.testing.assert_equal(margin, 25.)
        ids = np.rint(np.degrees(qs[:, 0])).astype(int)
        self.self_batches.append(ids.tolist())
        return np.array([self.own(i) for i in ids])

    def clearance(self, qs, rotation, origin, tree, *, margin):
        np.testing.assert_equal(margin, 30.)
        np.testing.assert_array_equal(origin, self.origin)
        if tree is not self.tree:
            raise AssertionError("expected the supplied workpiece tree")
        ids = np.rint(np.degrees(qs[:, 0])).astype(int)
        self.sweeps.append((self.angle, ids.tolist()))
        return np.array([self.clear(i, self.angle) for i in ids])

    def park(self, configured=None):
        return choose_park(self, self, self.tree, self.origin, configured)


class TestParking(unittest.TestCase):
    def test_station_or_default_short_circuits_grid_only_after_entire_sweep(self):
        for configured, source in [(None, "default"), ([650., 0., 1290.], "configured")]:
            with self.subTest(source=source):
                cell = Cell()
                park = cell.park(configured)
                self.assertEqual(len(cell.calls), 1)
                self.assertEqual(park["source"], source)
                self.assertEqual(park["flange"], configured or [894.9744487330372, 136.5, 745.5725497534951])
                self.assertEqual(park["joints"], [1., 0., 0., 0., 0., 0.])
                self.assertEqual([park["workpieceMm"], park["selfMm"]], [30., 25.])
                self.assertEqual([a for a, _ in cell.sweeps], list(range(0, 360, 5)))
                np.testing.assert_allclose(cell.calls[0][1], [0., -5., -20., 0., 0., 0.])
                self.assertEqual(cell.calls[0][2:], (True, 300))
                self.assertEqual(json.loads(json.dumps(park, allow_nan=False)), park)

    def test_sweep_batches_the_grid_and_ranks_by_worst_angle_then_self_clearance(self):
        cell = Cell()
        cell.unreachable = {1}
        # Point 2 looks preferable until the last angle. Points 3 and 4 tie.
        cell.clear = lambda i, a: 32. if i == 2 and a == 355 else {2: 70., 3: 50., 4: 50.}.get(i, 31.)
        cell.own = lambda i: 28. if i == 4 else 26.
        park = cell.park([10., 20., 30.])
        self.assertEqual(park["source"], "search")
        self.assertEqual(park["flange"], [450., -400., 1250.])
        self.assertEqual([park["workpieceMm"], park["selfMm"]], [50., 28.])
        self.assertEqual(len(cell.calls), 81)
        self.assertEqual(cell.calls[-1][0], [900., 400., 1450.])
        np.testing.assert_array_equal(cell.calls[1][1], np.zeros(6))
        self.assertEqual(cell.calls[1][2:], (True, 250))
        self.assertEqual(len(cell.sweeps), 72)
        self.assertEqual(cell.self_batches, [list(range(2, 82))])
        self.assertTrue(all(len(ids) == 80 for _, ids in cell.sweeps))

    def test_late_obstruction_and_invalid_candidates_cannot_be_selected(self):
        cell = Cell()
        cell.overrides = {2: np.nan, 3: 181.}
        cell.own = lambda i: {4: np.inf, 5: 24.99}.get(i, 26.)
        cell.clear = lambda i, a: 29.9 if i == 1 and a == 355 else {6: np.nan, 7: np.inf, 8: 29.}.get(i, 80.)
        result = cell.park()
        self.assertEqual(result["source"], "search")
        self.assertAlmostEqual(result["joints"][0], 9.)
        self.assertEqual(cell.self_batches[-1][0], 4)
        self.assertEqual(cell.sweeps[72][1][0], 6)
        self.assertEqual(cell.sweeps[73][1][0], 9)

    def test_no_valid_park_does_not_return_a_fallback_joint_vector(self):
        cell = Cell()
        cell.own = lambda i: 24.9
        self.assertIsNone(cell.park())
        self.assertFalse(cell.sweeps)
        cell = Cell()
        cell.clear = lambda i, a: 0. if a == 355 else 50.
        self.assertIsNone(cell.park([600, 0, 1450]))

    def test_rejects_invalid_station_coordinates_before_ik(self):
        cell = Cell()
        for p in ([0, 1], [np.nan, 0, 0], [0, np.inf, 0], [0, 0, True], [0, 0, "3"]):
            with self.assertRaises(ValueError):
                cell.park(p)
        cell.origin[0] = -np.inf
        with self.assertRaises(ValueError):
            cell.park()
        self.assertFalse(cell.calls)


if __name__ == "__main__":
    unittest.main()
