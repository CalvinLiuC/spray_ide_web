import { Vector3, Quaternion } from 'three'
import { parseCloud, parseTrajectory } from './inference.ts'
import { compute } from './compute.ts'
import type { RobotReport } from './robot.ts'
import type { Motion, Pose, Trajectory, Vec3 } from './types.ts'

export interface CellConfig {
  robot: string
  distance: number
  height: number
  riser: number
  mountYaw: number
  tcp: Vec3
  origin: Vec3
  pointsSha256: string
  workpieceSha256: string
}

interface Sample {
  position: Vec3
  quaternion: Pose['quaternion']
  joints: number[]
  point: number
  issues: string[]
}
interface Segment {
  id: string
  source: number
  angle: number
  origin: Vec3
  samples: Sample[]
}
interface Transition {
  boundary: number
  mode: 'direct' | 'retreat' | 'park' | 'angle'
  min_clear: number | null
  waypoints: number[][]
}
export interface NativePlan {
  segments: Segment[]
  transitions?: Transition[]
  retained: number
  sourceCount: number
  screening: string[]
  collisionChecked: boolean
  maxError: number
  mountYawDeg: number
  tcpOffset: Vec3
}

async function request(route: string, signal: AbortSignal, input?: object) {
  const result = await fetch('/cell/' + route, {
    signal, mode: 'same-origin', cache: 'no-store', credentials: 'omit', redirect: 'error',
    ...(input ? { method: 'POST', headers: { 'Content-Type':'application/json' }, body: JSON.stringify(input) } : {}),
  })
  if (!result.ok) {
    const detail = await result.json().catch(() => null)
    throw new Error(detail?.error || '无法访问交大工位，请检查本机配置')
  }
  return result
}

function numbers(value: unknown, n: number): value is number[] {
  return Array.isArray(value) && value.length === n && value.every(Number.isFinite)
}

export async function loadCell(signal: AbortSignal) {
  const config: CellConfig = await (await request('config', signal)).json()
  if (config.robot !== 'GR6100-1700-1' || !numbers(config.tcp, 3) || !numbers(config.origin, 3) ||
      ![config.distance, config.height, config.riser, config.mountYaw].every(Number.isFinite)) {
    throw new Error('交大工位配置不完整')
  }
  const [cloud, obj, trajectory] = await Promise.all([
    request('asset/points.npy', signal).then(r => r.arrayBuffer()).then(parseCloud),
    request('asset/workpiece.obj', signal).then(r => r.arrayBuffer()),
    request('asset/trajectory.json', signal).then(r => r.json()).then(parseTrajectory),
  ])
  const sha = Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256', obj)), b => b.toString(16).padStart(2, '0')).join('')
  if (cloud.sha !== config.pointsSha256 || sha !== config.workpieceSha256) throw new Error('椅子点云或网格与工位版本不一致')
  const mesh = await compute({ type: 'mesh', text: new TextDecoder().decode(obj) }, signal)
  return { config, mesh, cloud, trajectory }
}

export async function requestPlan(config: CellConfig, trajectory: Trajectory, signal: AbortSignal): Promise<NativePlan> {
  const response = await request('plan', signal, { trajectory, pointsSha256: config.pointsSha256 })
  return response.json()
}

const close = (a: Vec3, b: Vec3) => numbers(a, 3) && a.every((v, i) => Math.abs(v - b[i]) < .001)
const direction = new Vector3(0, 0, 1)
const dist = (a: Vec3, b: Vec3) => Math.hypot(a[0]-b[0], a[1]-b[1], a[2]-b[2])

// Keep poses in the workpiece frame, including during deposition. The arm meshes
// are in base coordinates and follow the native joint angles independently.
export function timeCell(config: CellConfig, original: Trajectory, plan: NativePlan, speed: number) {
  if (plan.mountYawDeg !== config.mountYaw || !close(plan.tcpOffset, config.tcp) ||
      !plan.segments?.length || plan.sourceCount !== original.point_count ||
      !Number.isInteger(plan.retained) || plan.retained < 1 || plan.retained > plan.sourceCount ||
      !Number.isFinite(plan.maxError) || typeof plan.collisionChecked !== 'boolean' ||
      !Array.isArray(plan.screening) || !plan.screening.every(x => typeof x === 'string')) {
    throw new Error('RobotSim 回执与当前工位、喷枪或源轨迹不匹配')
  }
  if (!Number.isFinite(speed) || speed <= 0) throw new Error('请输入有效喷涂速度')
  const poses: Pose[] = []
  const report: RobotReport = { samples: [], skipped: 0 }
  const cuts = new Map(plan.transitions?.map(t => [t.boundary, t]))
  const groups: { angle: number; count: number; start: number }[] = []
  const ids = new Set<string>()
  let time = 0, sprayLength = 0, unplanned = 0
  for (const [i, segment] of plan.segments.entries()) {
    const { id, source, angle, samples, origin } = segment
    const path = original.strokes[source]
    if (!path || !Number.isInteger(source) || !close(origin, config.origin) || ![0,90,180,270].includes(angle) ||
        !samples?.length || typeof id !== 'string' || ids.has(id)) throw new Error('编排段、变位机角度或装夹关系无效')
    ids.add(id)
    const prev = poses.at(-1)
    if (prev) {
      const transit = cuts.get(i)
      const index = prev.externalAxisDeg !== angle
      const candidate = transit?.mode === 'direct' || transit?.mode === 'retreat'
      const ok = !index && candidate && transit.waypoints?.length === (transit.mode === 'retreat' ? 1 : 0) &&
        transit.waypoints.every(q => numbers(q, 6))
      prev.kind = 'transfer'
      prev.cell!.boundary = index ? 'angle' : ok ? transit.mode : transit?.mode === 'park' ? 'park' : 'unchecked'
      if (ok) prev.cell!.waypoints = transit.waypoints
      else unplanned++
      // Explicit display intervals only. Neither the positioner cycle time nor
      // controller interpolation is in the supplied segmented plan.
      time += index ? 2 : ok ? 1.2 : .5
    }
    if (groups.at(-1)?.angle !== angle) groups.push({ angle, count: 0, start: time })
    groups.at(-1)!.count++
    for (const [k, sample] of samples.entries()) {
      const { position, quaternion, joints, point, issues } = sample
      if (!numbers(position, 3) || !numbers(quaternion, 4) || Math.abs(Math.hypot(...quaternion) - 1) > 1e-4 ||
          !numbers(joints, 6) || !Number.isInteger(point) || !path.positions_mm[point] ||
          !Array.isArray(issues) || !issues.every(s => typeof s === 'string')) throw new Error('RobotSim 返回无效的运动样本')
      if (k) {
        const mm = dist(position, samples[k - 1].position)
        time += Math.max(.001, mm / speed)
        sprayLength += mm
      }
      const q = new Quaternion(...quaternion)
      const aim = direction.clone().applyQuaternion(q).toArray()
      const flange = new Vector3(...position).sub(new Vector3(...config.tcp).applyQuaternion(q)).toArray()
      const sprayOn = k < samples.length - 1
      poses.push({ position, aim, quaternion, time, sprayOn, kind: sprayOn ? 'spray' : 'dwell',
        stroke: source, point, flange, externalAxisDeg: angle, cell: { segment: id, joints } })
      report.samples.push({ time, joints, issues, links: [] })
    }
  }
  if (poses.length < 2 || !Number.isFinite(time) || !sprayLength) throw new Error('缺少可供回放的喷涂运动')
  const motion: Motion = { poses, duration: time, sprayLength, travelLength: 0 }
  return { motion, report, groups, unplanned }
}
