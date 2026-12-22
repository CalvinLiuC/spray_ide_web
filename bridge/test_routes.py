"""Small transfer fixtures, independent of local RobotSim assets."""
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np
import trimesh

from bridge.parking import StationBounds
from bridge.routes import Routes, search_route


class TestRoutes(unittest.TestCase):
    def setUp(self):
        self.start, self.goal = np.zeros(6), np.ones(6)
        self.limits = np.tile([-2., 2.], (6, 1))
        self.core = Mock(COLLISION_MARGIN=30.)
        self.core.kin.return_value.LIMITS = self.limits
        self.engine = Mock()
        self.engine.clearance.return_value = np.array([35.])
        self.engine.self_clearance.return_value = np.array([33.])
        station = Mock()
        station.fits.return_value = np.array([True])
        self.routes = Routes(self.core, self.engine, None, np.zeros(3), station, False)

    def test_square_table_corners_and_floor_use_base_coordinates(self):
        with tempfile.TemporaryDirectory() as d:
            table = Path(d) / "table.obj"
            trimesh.creation.box(extents=[1050, 1050, 40]).export(table)
            matrix = np.eye(4)
            matrix[:3, 3] = [1400, 0, -195]
            station = StationBounds(dict(turntable_mesh=str(table), base_from_turntable=matrix,
                                         turntable_installation={"robot_riser_mm": 1050}))
        # Corner, beyond the box, floor contact, and an invalid sample.
        positions = np.array([[1900, 500, -200], [1950, 500, -200], [100, 0, -1049], [np.nan, 0, 0]])

        def points(qs, level, links, with_tool):
            self.assertTrue(with_tool)
            return qs[:, None, :], np.array([30. if level == "A" else 5.])

        np.testing.assert_array_equal(station.fits(SimpleNamespace(_points=points), positions),
                                      [False, True, False, False])

    def test_invalid_endpoint_never_enters_search(self):
        self.engine.clearance.return_value = np.array([29.])
        self.routes.edge = Mock()
        route, reason = self.routes.to_park(self.start, self.goal, 90, 1)
        self.assertIsNone(route)
        self.assertIn("端点", reason)
        self.routes.edge.assert_not_called()
        self.assertEqual(self.routes.check(np.full((1, 6), 3.), None), "关节限位")

    def test_fcl_can_refine_a_conservative_self_gap_only_at_same_threshold(self):
        self.engine.self_clearance.return_value = np.array([18.])
        check = lambda: self.routes.check(self.start[None], None)
        self.assertEqual(check(), "工装自间隙")
        self.routes.use_fcl = True
        for gap in [np.nan, 24.99, 25.]:
            self.engine.self_exact.return_value = {"clear": gap}
            self.assertEqual(check(), None if gap == 25. else "工装自间隙")

    def test_axial_retreat_requires_both_edges(self):
        kin = self.core.kin()
        kin.fk.return_value = np.array([0., 0., 600.]), np.eye(3)
        kin.ik.side_effect = [(self.goal * .2, True), (self.goal * .4, True)]
        self.routes.edge = Mock(side_effect=[False, True, False, True, True])
        route, reason = self.routes.to_park(self.start, self.goal, 90, 1)
        self.assertIsNone(reason)
        np.testing.assert_allclose(route, [self.start, self.goal * .4, self.goal])
        self.assertEqual([call.args[0][2] for call in kin.ik.call_args_list], [350., 250.])

    def test_rrt_returns_only_checked_edges_or_no_route(self):
        edges = []

        def accept(a, b):
            if np.max(np.abs(a-b)) > .4:
                return False
            edges.append((tuple(a), tuple(b)))
            return True

        path = search_route(self.start, self.goal, self.limits, accept, 1)
        self.assertGreater(len(path), 2)
        np.testing.assert_array_equal(path[0], self.start)
        np.testing.assert_array_equal(path[-1], self.goal)
        for a, b in zip(path, path[1:]):
            self.assertIn((tuple(a), tuple(b)), edges)
        self.assertIsNone(search_route(self.start, self.goal, self.limits, lambda a, b: False, 1))

    def test_rejected_leg_does_not_discard_the_other_direction(self):
        self.routes.to_park = Mock(side_effect=[([self.start, self.goal], None), (None, "端点工件间隙")])
        segments, screening = [{"angle": 90}], []
        qs = [np.stack([self.start, self.start])]
        park = {"joints": np.degrees(self.goal)}
        self.routes.attach(segments, qs, [], park, screening)
        np.testing.assert_allclose(segments[0]["entry"], np.degrees([self.goal, self.start]))
        self.assertNotIn("exit", segments[0])
        self.assertIn("第1段回泊", screening[-1])
        self.routes.attach([{"angle": 90}], qs, [], park, screening, deadline=0)
        self.assertIn("规划超时", screening[-1])
