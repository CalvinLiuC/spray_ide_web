"""Offline, gun-off joint transfers for the GR6100/Tool3 replay.

The Isaac exporter closes over a different scene and a scalar gun length.
Start at the actual Tool3 endpoint joints and reuse RobotSim's sample gates.
"""
from __future__ import annotations

from time import monotonic

import numpy as np

if __package__:
    from .parking import SELF_MM
else:
    from parking import SELF_MM


def search_route(start, goal, limits, clear, seed, attempts=96):
    """Bounded, deterministic joint RRT. Check both sides of every shortcut."""
    rng = np.random.default_rng(seed)
    nodes = [start]
    parents = [-1]
    width = limits[:, 1] - limits[:, 0]
    for i in range(attempts):
        if i % 5:
            target = start + rng.random() * (goal - start) + rng.normal(0, np.radians(28), 6)
            target = np.clip(target, limits[:, 0], limits[:, 1])
        else:
            target = goal
        parent = int(np.argmin(np.linalg.norm((nodes - target) / width, axis=1)))
        delta = target - nodes[parent]
        step = float(np.max(np.abs(delta)))
        if step < 1e-8:
            continue
        candidate = nodes[parent] + delta * min(1., np.radians(12) / step)
        if not clear(nodes[parent], candidate):
            continue
        if clear(candidate, goal):
            path = [goal, candidate]
            while parent >= 0:
                path.append(nodes[parent])
                parent = parents[parent]
            return path[::-1]
        nodes.append(candidate)
        parents.append(parent)
    return None


class Routes:
    def __init__(self, core, engine, tree, origin, station, use_fcl):
        self.core, self.kin = core, core.kin()
        self.engine, self.tree, self.origin = engine, tree, origin
        self.station, self.use_fcl = station, use_fcl
        self.limits = np.asarray(self.kin.LIMITS)
        self.margin = float(core.COLLISION_MARGIN)

    def check(self, qs, rotation, *, check_work=True):
        if not (np.isfinite(qs).all() and np.all(qs >= self.limits[:, 0] - 1e-9)
                and np.all(qs <= self.limits[:, 1] + 1e-9)):
            return "关节限位"
        if check_work:
            clear = self.engine.clearance(qs, rotation, self.origin, self.tree, margin=self.margin)
            if not np.all(np.isfinite(clear) & (clear >= self.margin)):
                return "工件间隙"
        if not self.station.fits(self.engine, qs).all():
            return "台面或地面间隙"
        # Keep the same 25 mm threshold when refining conservative sphere bounds.
        own = self.engine.self_clearance(qs, margin=-np.inf if self.use_fcl else SELF_MM)
        if not np.isfinite(own).all():
            return "工装自间隙无效"
        for i in np.flatnonzero(own < SELF_MM):
            if not self.use_fcl:
                return "工装自间隙"
            exact = self.engine.self_exact(qs[i], margin=SELF_MM)["clear"]
            if not np.isfinite(exact) or exact < SELF_MM:
                return "工装自间隙"
        return None

    def edge(self, a, b, rotation, *, check_work=True):
        from capsule_collision import path_samples

        samples = path_samples(a, b, motion_mm=10.)
        # Reject obvious intersections before doing the full dense pass.
        if len(samples) > 32 and self.check(samples[::len(samples)//12], rotation, check_work=check_work):
            return False
        return all(self.check(samples[i:i+256], rotation, check_work=check_work) is None
                   for i in range(0, len(samples), 256))

    def to_park(self, start, park, angle, seed, deadline=None):
        rotation = self.core.rz(angle)
        problem = self.check(start[None], rotation)
        if problem:
            return None, "端点" + problem

        def clear(a, b):
            if deadline is not None and monotonic() >= deadline:
                raise TimeoutError
            return self.edge(a, b, rotation)

        if clear(start, park):
            return [start, park], None
        position, rot = self.kin.fk(start)
        for mm in (250., 350., 450., 600.):
            back, ok = self.kin.ik(position - mm * rot[:, 2], rot, seed=start, extra_seeds=False, max_iter=220)
            if ok and clear(start, back) and clear(back, park):
                return [start, back, park], None
        route = search_route(start, park, self.limits, clear, seed)
        return route, None if route else "未找到通过采样的路径"

    def attach(self, segments, qs, transitions, park, screening, deadline=None):
        """Only expose complete legs. A rejected entry must not erase a valid exit."""
        goal = np.radians(park["joints"])
        count, failures = 0, []
        for i, (segment, joints) in enumerate(zip(segments, qs, strict=True)):
            for key, index, boundary in (("entry", 0, i-1), ("exit", -1, i)):
                if 0 <= boundary < len(transitions) and transitions[boundary]["mode"] in ("direct", "retreat"):
                    continue
                try:
                    if deadline is not None and monotonic() >= deadline:
                        raise TimeoutError
                    path, reason = self.to_park(joints[index], goal, segment["angle"],
                                                2*i + int(key == "exit"), deadline)
                except TimeoutError:
                    path, reason = None, "规划超时"
                if path is None:
                    side = "进枪" if key == "entry" else "回泊"
                    failures.append(f"第{i+1}段{side}（{reason}）")
                    continue
                segment[key] = np.degrees(path[::-1] if key == "entry" else path).tolist()
                count += 1
        screening.append(f"进出泊位路径 {count}/{count+len(failures)} 通过离散间隙检查")
        if failures:
            screening.append("缺少路径，跳过 " + "、".join(failures))
