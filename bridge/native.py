"""Process-local speedups for the delivered GR6100 planner and mesh validator."""
from contextlib import contextmanager

import numpy as np


def planning_kinematics(base):
    class Kinematics(base):
        # IK, singularity and Jacobian calculations ask for the same FK in
        # succession. Compare all six doubles without quantizing the pose.
        previous = None

        def fk_full(self, q):
            key = np.asarray(q, dtype=float).tobytes()
            if self.previous != key:
                self.state = super().fk_full(q)
                self.previous = key
            return tuple(value.copy() for value in self.state)

        def jacobian(self, q):
            pos, _, pivots, axes = self.fk_full(q)
            return np.vstack((np.cross(axes, pos - pivots).T, axes.T))

    return Kinematics.from_preset(base.GR1700)


class MarginIndex:
    """Distances only for binary clearance tests. Never use to rank parks."""
    def __init__(self, tree, limit):
        self.tree = tree
        self.limit = limit

    def query(self, points, *, workers):
        # Avoid starting a pool per single pose. A missed neighbour lies
        # beyond limit, so report that conservative lower bound, not infinity.
        d, indices = self.tree.query(points, distance_upper_bound=self.limit,
                                     workers=1 if len(points) < 5000 else workers)
        return np.minimum(d, self.limit), indices


def margin_index(engine, tree, margin):
    # RobotSim computes distance - enclosing radius - voxel compensation.
    # Both stages and every link/tool must remain above margin at the cutoff.
    index, compensation = tree
    largest = max(np.max(engine._points(np.zeros((1, 6)), level, range(1, 7),
                                        with_tool=bool(engine.tp_names))[1])
                  for level in ("A", "B"))
    return MarginIndex(index, float(largest + compensation + margin + 100.)), compensation


def prepare_engine(core, arm, cache):
    class PlanningArm(arm):
        def make_tree(self, cloud):
            return margin_index(self, super().make_tree(cloud), core.COLLISION_MARGIN)

    return PlanningArm(core.kin(), cache=cache)


@contextmanager
def filtered_pairs(validator, fcl):
    """Avoid enumerating contacts between parts the validator excludes.

    Keep its sampling, transforms, environment queries and positive-margin
    checks. The bridge runs a single request per isolated Python process.
    """
    original = validator.MeshChecker

    class Checker(original):
        def __init__(self, scene, resolve):
            super().__init__(scene, resolve)
            # Pinned trimesh exposes the FCL objects updated by set_transform.
            # If a different version changes this layout, keep its native query.
            objects = getattr(self.manager, "_objs", {})
            if not all("obj" in objects.get(name, {}) for name in self.names):
                return
            pairs = [((a, b), objects[a]["obj"], objects[b]["obj"])
                     for i, a in enumerate(self.names) for b in self.names[i+1:]
                     if frozenset((a, b)) not in self.exclusions]
            request = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)

            def intersections(*, return_names):
                # Stop at the first triangle contact *per pair*, never per pose.
                hits = {names for names, a, b in pairs if fcl.collide(a, b, request, fcl.CollisionResult())}
                return (bool(hits), hits) if return_names else bool(hits)

            self.manager.in_collision_internal = intersections

    validator.MeshChecker = Checker
    try:
        yield
    finally:
        validator.MeshChecker = original
