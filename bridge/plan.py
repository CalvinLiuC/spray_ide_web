"""Local Chair_00072 adapter. One JSON request per process, no controller I/O."""
from __future__ import annotations

import contextlib
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import tempfile
from time import monotonic

sys.dont_write_bytecode = True
os.environ["OPENBLAS_NUM_THREADS"] = "1"
CHAIR_SHA = "25f27c537996fd7bacabe0f73b2ccb77b9d55cf25c3f5d8df0054d7aeab8b3ba"
MAX_BYTES = 16 * 1024 * 1024


def stage(name):
    print("SPRAY_STAGE:" + name, file=sys.stderr, flush=True)


def plan_budget():
    raw = os.environ.get("SPRAYBOT_PLAN_TIMEOUT_SEC", "")
    seconds = int(raw) if raw.isascii() and raw.isdecimal() and len(raw) <= 8 else 900
    if not 60 <= seconds <= 3600:
        seconds = 900
    # Finish partial route reports before the gateway terminates the worker.
    return seconds - min(20, seconds // 10)


def read(path):
    return json.loads(path.read_bytes())


def write(path, value):
    path.write_text(json.dumps(value, allow_nan=False), encoding="utf-8")


def request(raw, root):
    if not isinstance(raw, dict) or raw.get("pointsSha256") != CHAIR_SHA:
        raise ValueError("该工位仅支持 Chair_00072 原始点云")
    cloud = root / "docs/spray-api-v1/examples/points.npy"
    if hashlib.sha256(cloud.read_bytes()).hexdigest() != CHAIR_SHA:
        raise ValueError("交付物中的 Chair_00072 点云摘要不匹配")
    if "parkFlange" in raw:
        value = raw["parkFlange"]
        if not (isinstance(value, list) and len(value) == 3 and
                all(type(v) in (int, float) and math.isfinite(v) for v in value)):
            raise ValueError("泊位法兰需要三个有限的毫米坐标")
    data = raw.get("trajectory")
    if not isinstance(data, dict):
        raise ValueError("缺少轨迹")
    strokes = data.get("strokes")
    if (not isinstance(strokes, list) or not 1 <= len(strokes) <= 500 or
            type(data.get("stroke_count")) is not int or data["stroke_count"] != len(strokes)):
        raise ValueError("轨迹段数不匹配或超出 1 到 500 段")
    clean, count = [], 0
    for i, stroke in enumerate(strokes):
        if not isinstance(stroke, dict):
            raise ValueError("喷涂段格式无效")
        points, aim = stroke.get("positions_mm"), stroke.get("aim")
        if not isinstance(points, list) or not isinstance(aim, list) or len(points) < 2 or len(points) != len(aim):
            raise ValueError(f"第 {i+1} 段喷嘴点和喷向数量无效")
        count += len(points)
        if count > 10_000:
            raise ValueError("单次编排最多接受 10000 个源点")
        for p, v in zip(points, aim):
            if not all(isinstance(a, list) and len(a) == 3 and
                       all(type(x) in (int, float) and math.isfinite(x) for x in a) for a in (p, v)):
                raise ValueError(f"第 {i+1} 段坐标或喷向无效")
            if abs(math.hypot(*v) - 1) > 1e-4:
                raise ValueError(f"第 {i+1} 段喷向不是单位向量")
        clean.append(dict(positions_mm=points, aim=aim))
    if count != data.get("point_count"):
        raise ValueError("源轨迹总点数不匹配")
    complete = dict(completed=True, forced_close=False, decode_error=None)
    if "generation" in data and data["generation"] != complete:
        raise ValueError("轨迹生成未正常完成")
    return dict(generation=complete, strokes=clean, point_count=count, stroke_count=len(clean))


def station(root):
    src = read(root / "results/dayan/Chair_00072/robot/scene.json")
    if src["robot"] != "GR6100-1700-1" or src["units"] != "mm":
        raise ValueError("仅支持毫米制 GR6100-1700-1 工位")
    return dict(robot=src["robot"], units=src["units"], turntable_installation=src["turntable_installation"],
                workpiece_mesh=str(root / "test-workpieces/Chair/Chair_00072/workpiece.obj"),
                turntable_mesh=str(root / "examples/Chair_00072/turntable.obj"))


def destination_indices(model, plan):
    """Mirror spraylm_replay.prepare's 9 mm / 5 degree subdivisions.

    Index by the destination waypoint, even when consecutive points coincide.
    A nearest-neighbour lookup would lose repeated points and split strokes.
    """
    import numpy as np
    from scipy.spatial.transform import Rotation

    xyz = np.concatenate([s["positions_mm"] for s in model["strokes"]]).astype(float)
    offsets = np.cumsum([0] + [len(s["positions_mm"]) for s in model["strokes"]])
    for seg in plan["segments"]:
        src, ids = seg["src"], seg["pts"]
        world = Rotation.from_euler("z", seg["angle"], degrees=True) * Rotation.from_euler(
            "ZYX", seg["euler"], degrees=True)
        for j, index in enumerate(ids):
            if not offsets[src] <= index < offsets[src + 1]:
                raise ValueError("编排段与原始笔画不匹配")
            k = max(j - 1, 0)
            a, b = xyz[ids[k]], xyz[index]
            angle = (world[k].inv() * world[j]).magnitude()
            count = max(1, int(np.ceil(np.linalg.norm(b - a) / 9)), int(np.ceil(angle / np.deg2rad(5))))
            for t in np.linspace(0, 1, count + 1)[1:]:
                yield str(seg["id"]), int(index - offsets[src]), a + (b - a) * t


def validate(directory, scene, screening):
    import validator

    # Use the exact supplied Tool3 joint path even when optional FCL is missing.
    path = directory / "planned-poses.json"
    try:
        import fcl
        if __package__:
            from .native import filtered_pairs
        else:
            from native import filtered_pairs
        try:
            with filtered_pairs(validator, fcl):
                report = validator.validate(path, scene, joint_sample_deg=1.)
        except (AttributeError, KeyError, TypeError):
            # A different installation may expose a different FCL API.
            report = validator.validate(path, scene, joint_sample_deg=1.)
    except Exception as exc:
        screening.append(f"FCL 网格碰撞未检查（{type(exc).__name__}），仅复核运动学")
        without_mesh = {k: v for k, v in scene.items() if k not in ("workpiece_mesh", "turntable_mesh")}
        report = validator.validate(path, without_mesh)
    checks = report["checks"]
    collisions = checks["collisions"]
    tested = collisions["status"] in ("pass", "fail")
    if tested:
        hits = [item for item in report["issues"] if item["kind"] == "collision_or_margin"]
        hit_samples = {(item["point_index"], item["interpolation_fraction"]) for item in hits}
        screening.append(f"FCL 段内每轴步长 ≤1°，{collisions['samples']} 个姿态中 {len(hit_samples)} 个相交，"
                         f"共 {len(hits)} 条部件相交记录")
    ik = checks["ik"]
    limit_status = {"pass": "通过", "fail": "超限"}.get(checks["joint_limits"]["status"], "未检全")
    screening.append(f"Tool3 位姿复核 {ik['reachable_points']}/{ik['total_points']}，"
                     f"最大姿态误差 {ik['max_orientation_residual_deg']:.3f}°，"
                     f"关节限位{limit_status}")
    issues = [[] for _ in range(report["point_count"])]
    names = {"position_jump": "位置跳变", "orientation_jump": "姿态跳变", "joint_limit": "关节超限",
             "ik_not_converged": "法兰位姿残差超限", "isolated_position_outlier": "异常孤立点"}
    for item in report["issues"]:
        line = issues[item["point_index"]]
        if item["kind"] == "collision_or_margin":
            message = "网格相交 " + " / ".join(item["pair"])
            if item["interpolation_fraction"] < 1:
                message += "（前一采样区间）"
        else:
            message = names.get(item["kind"], item["kind"])
        if message not in line:
            line.append(message)
    return issues, tested


def flange_parts(core):
    """Reuse the exact meshes passed to FCL. The delivery includes the HOME
    OBJ assembly but not the source camera STL needed by build_assembly()."""
    import numpy as np
    import trimesh
    from tool_assembly import PART_COLORS

    manifest = read(core.MESH_DIR / "tool_parts.json")
    if manifest["frame"] != "robot_zero_pose" or manifest["ride"] != "ax6":
        raise ValueError("工装模型坐标系不一致")
    parts = {entry["name"]: entry["file"] for entry in manifest["parts"]}
    if set(parts) != set(PART_COLORS):
        raise ValueError("工装部件清单不完整")
    position, rotation = core.kin().fk(np.zeros(6))
    to_flange = np.eye(4)
    to_flange[:3, :3], to_flange[:3, 3] = rotation.T, -rotation.T @ position
    assembly = []
    for name, filename in parts.items():
        if filename != f"tool_{name}.obj":
            raise ValueError("工装部件文件名不一致")
        mesh = trimesh.load(str(core.MESH_DIR / filename), force="mesh")
        assembly.append((name, mesh.apply_transform(to_flange)))
    return assembly


def transfers(core, segments, cache, screening, scene, configured=None, use_fcl=False, deadline=None):
    from capsule_collision import ArmClearance
    import numpy as np
    from transition_planner import plan_transitions
    if __package__:
        from .native import margin_index
        from .parking import StationBounds, choose_park
        from .routes import Routes
    else:
        from native import margin_index
        from parking import StationBounds, choose_park
        from routes import Routes

    kin = core.kin()
    engine = ArmClearance(kin, tool_parts=flange_parts(core), cache=cache)
    full_tree = engine.make_tree(core.load_scan())  # already rotated by mount_yaw_deg
    tree = margin_index(engine, full_tree, core.COLLISION_MARGIN)
    origin = np.asarray(segments[0]["origin"])
    station_bounds = StationBounds(scene)
    routes = Routes(core, engine, tree, origin, station_bounds, use_fcl)
    qs = [np.radians([s["joints"] for s in seg["samples"]]) for seg in segments]
    angles = [seg["angle"] for seg in segments]
    ends = []
    for path in qs:
        position, rot = kin.fk(path[-1])
        ends.append((position, rot, rot[:, 2]))
    waypoints, report = plan_transitions(qs, angles, ends, kin, engine, tree, core.rz,
                                        origin, margin=core.COLLISION_MARGIN)
    for item in report:
        i = item["boundary"]
        item["waypoints"] = waypoints.get(i, [])
        if item["mode"] in ("direct", "retreat"):
            path = [qs[i-1][-1], *np.radians(item["waypoints"]), qs[i][0]]
            # RobotSim has already screened these exact edges against the workpiece.
            if not all(routes.edge(a, b, core.rz(angles[i]), check_work=False) for a, b in zip(path, path[1:])):
                item.update(mode="park", waypoints=[])
        if item["mode"] == "park":
            item["min_clear"] = None  # the rejected direct edge is not the park path
    direct = sum(item["mode"] == "direct" for item in report)
    retreat = sum(item["mode"] == "retreat" for item in report)
    returns = sum(item["mode"] == "park" for item in report)
    screening.append(f"同角度直连 {direct}、退枪 {retreat}、需经泊位 {returns}，"
                     f"换角 {len(report)-direct-retreat-returns} 处")
    stage("parking")
    park = choose_park(core, engine, full_tree, origin, configured, station=station_bounds)
    if park is None:
        screening.append("未找到通过采样检查的泊位，跳过回泊和换角路径")
        return report, None
    source = {"configured": "指定泊位", "default": "交大预设", "search": "首选泊位未通过，已自动搜索"}[park["source"]]
    screening.append(f"{source}。每 5° 采样一圈，最小工件间隙下界 {park['workpieceMm']:.1f} mm，"
                     f"工装自间隙下界 {park['selfMm']:.1f} mm")
    stage("routes")
    routes.attach(segments, qs, report, park, screening, deadline)
    return report, park


def run(root, raw):
    deadline = monotonic() + plan_budget()
    stage("prepare")
    model = request(raw, root)
    station_input = station(root)
    sys.path.insert(0, str(root / "robotsim/validation"))
    import numpy as np
    import spraylm_replay as replay
    from capsule_collision import ArmClearance
    if __package__:
        from .native import planning_kinematics, prepare_engine
    else:
        from native import planning_kinematics, prepare_engine

    core = replay.core
    with tempfile.TemporaryDirectory(prefix="spray-plan-") as temp:
        out = Path(temp)
        cache = out / "link-capsules.npz"
        # The native default writes its fitted capsules under robotsim/.cache.
        # Keep even that cache within this request's disposable directory.
        core._CACHE["kin"] = planning_kinematics(core.GR6100Kin)
        core._CACHE["coll_engine"] = prepare_engine(core, ArmClearance, cache)
        write(out / "source.json", model)
        write(out / "scene.json", station_input)
        replay.prepare(out / "source.json", out / "scene.json", out)

        scene = read(out / "planned-scene.json")
        plan = read(out / "turntable_plan.json")
        poses = read(out / "planned-poses.json")["points"]
        meta = read(out / "spraylm-plan.json")
        screening = [*meta["screening"]["errors"], *meta["screening"]["warnings"]]
        if meta["source_points"] > meta["represented_points"]:
            screening.append(f"抽稀或拆段后未直接保留 {meta['source_points']-meta['represented_points']} 个源点")
        if meta["fully_dropped"] or meta["dropped"]:
            screening.append(f"未编入的源段 {meta['fully_dropped']}，不可达点 {sum(map(len, meta['dropped'].values()))} 个")
        stage("validate")
        issues, tested = validate(out, scene, screening)
        segments = []
        origins = scene["base_from_workpiece_by_stroke"]
        kin = core.kin()
        for info in plan["segments"]:
            key = str(info["id"])
            origin = [row[3] for row in origins[key][:3]]
            segments.append(dict(id=key, source=int(info["src"]), angle=info["angle"], origin=origin, samples=[]))
        by_id = {seg["id"]: seg["samples"] for seg in segments}
        for (key, point, expected), pose, q, flags in zip(destination_indices(model, plan), poses,
                                                         scene["joint_path_rad"], issues, strict=True):
            if key != pose["stroke_id"] or not np.allclose(expected, pose["position_mm"], rtol=0, atol=1e-6):
                raise ValueError("稠密轨迹与原始源点对应失败")
            singularity = kin.singularity(np.asarray(q))
            if singularity["wrist_margin_deg"] < core.WRIST_ERR_DEG:
                flags.append("腕部接近奇异")
            if singularity["elbow_margin"] < core.ELBOW_MIN_MM:
                flags.append("肘部接近奇异")
            by_id[key].append(dict(position=pose["position_mm"], quaternion=pose["quaternion_xyzw"],
                                    joints=np.degrees(q).tolist(), point=point, issues=flags))
        stage("transitions")
        try:
            transitions, park = transfers(core, segments, cache, screening, scene, raw.get("parkFlange"), tested, deadline)
        except Exception as exc:
            transitions, park = [], None
            for segment in segments:
                segment.pop("entry", None)
                segment.pop("exit", None)
            screening.append(f"段间过渡未检查（{type(exc).__name__}）")
        screening.append("转场仅做离散间隙筛查，未验证段间整机网格、连续扫掠及动力学，禁止下发")
        stage("finish")
        return dict(segments=segments, retained=meta["represented_points"], sourceCount=meta["source_points"],
                    screening=screening, maxError=meta["max_tcp_residual_mm"], collisionChecked=tested,
                    **({"park": park} if park else {}),
                    transitions=transitions, mountYawDeg=scene["turntable_installation"]["mount_yaw_deg"],
                    tcpOffset=replay.T_FLANGE_TOOL3[:3, 3].tolist())


def main():
    sys.stderr.reconfigure(encoding="utf-8")
    try:
        if len(sys.argv) != 2:
            raise ValueError("需要一个交付物根目录")
        body = sys.stdin.buffer.read(MAX_BYTES + 1)
        if len(body) > MAX_BYTES:
            raise ValueError("编排输入超过 16 MiB")
        with contextlib.redirect_stdout(sys.stderr):
            result = run(Path(sys.argv[1]).resolve(), json.loads(body))
        sys.stdout.buffer.write(json.dumps(result, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode())
        return 0
    except (json.JSONDecodeError, UnicodeError):
        message = "编排输入或工位文件不是有效的 JSON"
    except FileNotFoundError:
        message = "缺少 Chair_00072 点云、网格或 GR6100 工位资产"
    except ImportError as exc:
        message = f"缺少编排依赖 {exc.name}，请检查交付物及 Python 依赖"
    except Exception as exc:
        message = f"原生编排失败（{type(exc).__name__}）" + str(exc).replace("\n", " ")[:180]
    print(message, file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
