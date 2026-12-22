import { Matrix4, Quaternion, Vector3 } from 'three'
import type { Vec3, Trajectory, MotionSettings, Motion, Pose } from './types.ts'

const zAxis = new Vector3(0, 0, 1)

function vector(value: Vec3, name: string): Vector3 {
  if (!Array.isArray(value) || value.length !== 3 || !value.every(Number.isFinite)) {
    throw new Error(name + '需要三个有限数值')
  }
  return new Vector3(...value)
}

// Establish roll once, then transport the frame by the shortest rotation between
// successive spray directions. Switching the reference up vector mid-stroke
// would introduce artificial wrist flips near the vertical.
function frame(aim: Vector3, previous: Quaternion | undefined, rollDeg: number): Quaternion {
  if (previous) {
    const from = zAxis.clone().applyQuaternion(previous)
    const rotation = new Quaternion().setFromUnitVectors(from, aim).multiply(previous).normalize()
    if (previous.dot(rotation) < 0) {
      rotation.set(-rotation.x, -rotation.y, -rotation.z, -rotation.w)
    }
    return rotation
  }
  const up = Math.abs(aim.z) < .95 ? zAxis : new Vector3(0, 1, 0)
  const x = new Vector3().crossVectors(up, aim).normalize()
  const y = new Vector3().crossVectors(aim, x)
  return new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(x, y, aim))
    .multiply(new Quaternion().setFromAxisAngle(zAxis, (rollDeg % 360) * Math.PI / 180)).normalize()
}

// Coaxial TCP convention: p_tcp = p_flange + R_tcp * offset, in workpiece mm.
function geometry(position: Vector3, q: Quaternion, offset: Vector3) {
  const flange = position.clone().sub(offset.clone().applyQuaternion(q)).toArray()
  if (!flange.every(Number.isFinite)) throw new Error('法兰坐标超出数值范围')
  return {
    position: position.toArray(), quaternion: q.toArray(),
    aim: zAxis.clone().applyQuaternion(q).toArray(), flange,
  }
}

function interpolate(a: Pose, b: Pose, time: number): Pose {
  const t = (time - a.time) / (b.time - a.time)
  const p = new Vector3(...a.position)
  const q = new Quaternion(...a.quaternion)
  const offset = p.clone().sub(new Vector3(...a.flange)).applyQuaternion(q.clone().invert())
  if (a.cell && b.cell) {
    const { boundary, waypoints = [] } = a.cell
    // Without a park pose, hold both axes and cut at the next measured pose.
    if (boundary === 'park' || boundary === 'angle' || boundary === 'unchecked') return { ...a, time }
    if (boundary === 'rotate') {
      return { ...a, time, externalAxisDeg: a.externalAxisDeg + t * (b.externalAxisDeg - a.externalAxisDeg) }
    }
    const path = [a.cell.joints, ...waypoints, b.cell.joints]
    const u = t * (path.length - 1), index = Math.min(Math.floor(u), path.length - 2)
    const joints = path[index].map((v, axis) => v + (path[index + 1][axis] - v) * (u - index))
    if (boundary) return { ...a, time, cell: { ...a.cell, joints } }
    a = { ...a, cell: { ...a.cell, joints } }
  }
  p.lerp(new Vector3(...b.position), t)
  q.slerp(new Quaternion(...b.quaternion), t)
  return { ...a, ...geometry(p, q, offset), time }
}

/** Build a local preview with a fixed external axis. No joint solution or collision claim. */
export function planMotion(trajectory: Trajectory, settings: MotionSettings): Motion {
  const { speed, travelSpeed, clearance, rollDeg, leadMs, lagMs, externalAxisDeg } = settings
  const offset = vector(settings.tcpOffset, 'TCP 偏移')
  if (![speed, travelSpeed].every(v => Number.isFinite(v) && v > 0)) {
    throw new Error('喷涂和转移速度必须为正数')
  }
  if (![clearance, leadMs, lagMs].every(v => Number.isFinite(v) && v >= 0)) {
    throw new Error('进退枪距离和开关枪时间必须为非负数')
  }
  if (![rollDeg, externalAxisDeg].every(Number.isFinite)) throw new Error('滚转角和外轴角必须为有限数值')
  const { strokes } = trajectory
  if (!strokes.length || strokes.length !== trajectory.stroke_count ||
      strokes.reduce((n, s) => n + s.positions_mm.length, 0) !== trajectory.point_count) {
    throw new Error('轨迹段数或点数不匹配')
  }

  const poses: Pose[] = []
  let sprayLength = 0, travelLength = 0, duration = 0
  let rotation: Quaternion | undefined

  function append(p: Vector3, q: Quaternion, stroke: number, point: number, kind: Pose['kind'], dwellMs = 0) {
    const a = poses.at(-1)
    if (a) {
      // The current operation belongs to the interval starting at the previous pose.
      a.kind = kind
      a.sprayOn = kind === 'spray' || kind === 'dwell'
      const distance = p.distanceTo(new Vector3(...a.position))
      const seconds = kind === 'dwell' ? dwellMs / 1000 : Math.max(.01, distance / (a.sprayOn ? speed : travelSpeed))
      duration += seconds
      if (!Number.isFinite(duration) || duration <= a.time) throw new Error('轨迹时间超出有效范围')
      if (a.sprayOn) sprayLength += distance
      else travelLength += distance
    }
    const b: Pose = {
      ...geometry(p, q, offset), time: duration, stroke, point, externalAxisDeg,
      sprayOn: false, kind: 'dwell',
    }
    // EPS rejects adjacent 180° rotations. Share the same midpoint with playback.
    if (a && Math.abs(q.dot(new Quaternion(...a.quaternion))) < .00005) {
      poses.push(interpolate(a, b, a.time + (duration - a.time) / 2))
    }
    poses.push(b)
  }

  for (const [i, stroke] of strokes.entries()) {
    const { positions_mm: positions, aim } = stroke
    if (positions.length < 2 || positions.length !== aim.length) {
      throw new Error(`第 ${i + 1} 段至少需要两个点，位置与喷向须一一对应`)
    }
    for (const [j, xyz] of positions.entries()) {
      const p = vector(xyz, '喷嘴位置')
      const dir = vector(aim[j], '喷向')
      if (dir.length() < 1e-9 || !Number.isFinite(dir.length())) throw new Error('喷向必须为有效非零向量')
      dir.normalize()
      rotation = frame(dir, rotation, rollDeg)
      const away = () => p.clone().addScaledVector(dir, -clearance)
      if (j === 0) {
        if (clearance) append(away(), rotation, i, j, 'transfer')
        append(p, rotation, i, j, clearance ? 'approach' : 'transfer')
        if (leadMs) append(p, rotation, i, j, 'dwell', leadMs)
      } else {
        append(p, rotation, i, j, 'spray')
      }
      if (j === positions.length - 1) {
        if (lagMs) append(p, rotation, i, j, 'dwell', lagMs)
        if (clearance) append(away(), rotation, i, j, 'retract')
      }
    }
  }
  return { poses, duration, sprayLength, travelLength }
}

/** Intervals are half-open. At an event time, use the new valve state. */
export function sampleMotion(motion: Motion, seconds: number): Pose {
  const { poses, duration } = motion
  if (!poses.length || !Number.isFinite(seconds)) throw new Error('缺少运动记录或采样时间无效')
  if (seconds <= 0) return poses[0]
  if (seconds >= duration) return poses[poses.length - 1]
  let lo = 0, hi = poses.length - 1
  while (hi - lo > 1) {
    const mid = (hi + lo) >>> 1
    if (poses[mid].time <= seconds) lo = mid
    else hi = mid
  }
  return seconds === poses[lo].time ? poses[lo] : interpolate(poses[lo], poses[hi], seconds)
}

/** EPS planning coordinates use the aligned mesh bounding-box centre as origin.
 * Omit centerMm only when the input already uses that origin. */
export function exportEps(motion: Motion, centerMm: Vec3 = [0, 0, 0]) {
  if (motion.poses.some(p => p.cell)) throw new Error('变位机编排含未核验的转场，不能导出为连续 EPS 轨迹')
  const center = vector(centerMm, '网格中心')
  const { poses } = motion
  if (poses.length < 2 || poses.length > 100_000) throw new Error('EPS 只接受 2 至 100000 个位姿')
  if (poses.at(-1)!.sprayOn) throw new Error('EPS 轨迹结束时必须关枪')
  const points = poses.map((pose, i) => {
    if (!Number.isFinite(pose.time) || (i ? pose.time <= poses[i - 1].time : pose.time !== 0)) {
      throw new Error('EPS 时间须从 0 开始严格递增')
    }
    const q = new Quaternion(...pose.quaternion)
    if (!(Math.abs(q.length() - 1) < 1e-6)) throw new Error('EPS 需要单位四元数')
    // Matrix4 stores columns contiguously. The JSON matrix is an array of rows.
    const e = new Matrix4().makeRotationFromQuaternion(q.normalize()).elements
    return {
      position: vector(pose.position, '喷嘴位置').sub(center).toArray(),
      rotation_matrix: [[e[0], e[4], e[8]], [e[1], e[5], e[9]], [e[2], e[6], e[10]]],
      time_s: pose.time,
    }
  })
  const segments = poses.slice(0, -1).map((p, i) => ({ start: i, end: i + 1, spray_on: p.sprayOn }))
  return {
    schema: 'eps-external-trajectory/1', units: 'mm', frame: 'planning',
    orientation_convention: 'tool_axes_columns_z_forward', target_semantic: '__all_surface__',
    points, segments, final_spray_on: false,
    source: {
      generator: 'spray-ide-web', planning_center_mm: center.toArray(),
      roll: 'parallel_transport', transit: 'gun_off_linear_preview', robot_ready: false,
    },
  }
}
