"""Stationary robot, sampled turntable sweep. Entry and exit need separate checks."""
from itertools import product

import numpy as np


# validate_annotated.DEFAULT_SAFE_FLANGE, expressed in the robot base (mm).
# Importing validate_annotated would also load unrelated workstation settings.
DEFAULT_SAFE_FLANGE = (894.9744487330372, 136.5, 745.5725497534951)
SELF_MM = 25.0
WORKPIECE_MM = 30.0


def _vector(value, label):
    v = np.asarray(value)
    if (v.shape != (3,) or v.dtype.kind not in "iuf" or
            any(isinstance(x, (bool, np.bool_)) for x in value) or not np.isfinite(v).all()):
        raise ValueError(f"{label}需要三个有限的毫米坐标")
    return v.astype(float)


class StationBounds:
    """The delivered chair station uses a fixed square table, not the
    generic 460 mm cylinder. Enclose its mesh down to the floor."""
    def __init__(self, scene):
        import trimesh

        mesh = trimesh.load(scene["turntable_mesh"], force="mesh")
        bounds = mesh.apply_transform(np.asarray(scene["base_from_turntable"])).bounds
        if bounds is None or not np.isfinite(bounds).all():
            raise ValueError("转台网格无效")
        self.lower, self.upper = bounds.copy()
        self.floor = -float(scene["turntable_installation"]["robot_riser_mm"])
        self.lower[2] = min(self.floor, self.lower[2])

    def fits(self, engine, qs):
        ok = np.zeros(len(qs), dtype=bool)
        # Same moving links as ArmClearance.static_clearance, including Tool3.
        for level in ("A", "B"):
            pending = np.flatnonzero(~ok)
            if not pending.size:
                break
            points, radii = engine._points(qs[pending], level, range(2, 7), with_tool=True)
            delta = np.maximum(np.maximum(self.lower - points, points - self.upper), 0.)
            gap = np.linalg.norm(delta, axis=-1) - radii
            floor = points[:, :, 2] - self.floor - radii
            ok[pending] = np.all(np.isfinite(gap) & (gap > 0) & (floor > 0), axis=1)
        return ok


def choose_park(core, engine, tree, origin, configured=None, *, station=None):
    """Try the station flange first. Otherwise rank the original 80 grid poses
    by their worst workpiece clearance and then by tool-to-arm clearance.
    The workpiece tree already includes the installation yaw.
    """
    origin = _vector(origin, "工件原点")
    primary = _vector(DEFAULT_SAFE_FLANGE if configured is None else configured, "泊位法兰")
    kin = core.kin()
    limits = np.asarray(kin.LIMITS, dtype=float)
    if (limits.shape != (6, 2) or not np.isfinite(limits).all()
            or np.any(limits[:, 0] >= limits[:, 1])):
        raise ValueError("六轴关节限位无效")
    # Same horizontal +X aim and camera-up roll as validate_annotated.safe_R().
    euler = core._continuous_euler(np.array([[1., 0., 0.]]), np.zeros(1, dtype=int))[0]
    rotation = core.Rzyx(*euler)
    if not np.isfinite(rotation).all():
        raise ValueError("泊位姿态无效")

    def evaluate(positions, source):
        search = source == "search"
        seed = np.zeros(6) if search else np.radians([0., -5., -20., 0., 0., 0.])
        flanges, solutions = [], []
        for position in positions:
            p = np.asarray(position, dtype=float)
            q, ok = kin.ik(p, rotation, seed=seed, extra_seeds=True, max_iter=250 if search else 300)
            if not ok:
                continue
            q = np.asarray(q, dtype=float)
            if (q.shape != (6,) or not np.isfinite(q).all() or
                    np.any(q < limits[:, 0]) or np.any(q > limits[:, 1])):
                continue
            flanges.append(p)
            solutions.append(q)
        if not solutions:
            return None

        qs = np.stack(solutions)
        own = np.asarray(engine.self_clearance(qs, margin=SELF_MM), dtype=float)
        if own.shape != (len(qs),):
            raise ValueError("工装自间隙样本数不匹配")
        valid = np.isfinite(own) & (own >= SELF_MM)
        if station is not None:
            valid &= station.fits(engine, qs)
        active = np.flatnonzero(valid)
        worst = np.full(len(qs), np.inf)
        # One batched query per angle. Rows failing any single angle cannot win.
        for angle in range(0, 360, 5):
            if not active.size:
                return None
            values = engine.clearance(qs[active], core.rz(angle), origin, tree, margin=WORKPIECE_MM)
            clearance = np.asarray(values, dtype=float)
            if clearance.shape != active.shape:
                raise ValueError("工件间隙样本数不匹配")
            worst[active] = np.minimum(worst[active], clearance)
            active = active[np.isfinite(clearance) & (clearance >= WORKPIECE_MM)]
        if not active.size:
            return None
        i = max(active, key=lambda j: (worst[j], own[j]))
        return dict(source=source, flange=flanges[i].tolist(), joints=np.degrees(qs[i]).tolist(),
                    workpieceMm=float(worst[i]), selfMm=float(own[i]))

    preferred = evaluate([primary], "configured" if configured is not None else "default")
    if preferred is not None:
        return preferred
    # robotsim/isaac_bridge/find_collision_free_park.py, in its stable grid order.
    grid = product((450., 600., 750., 900.), (-400., -200., 0., 200., 400.), (850., 1050., 1250., 1450.))
    return evaluate(grid, "search")
