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
  entry?: number[][]
  exit?: number[][]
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
  park?: {
    source: 'configured' | 'default' | 'search'
    flange: Vec3
    joints: number[]
    workpieceMm: number
    selfMm: number
  }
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

const stages = new Map([
  ['prepare', '准备工位与喷涂轨迹'],
  ['validate', '检查关节与碰撞'],
  ['transitions', '规划段间过渡'],
  ['parking', '检查泊位与转台间隙'],
  ['routes', '规划进出泊位路径'],
  ['finish', '整理规划结果'],
  ['idle', '等待规划结果'],
])

// Progress is advisory. A slow or older gateway must not delay the plan POST.
function monitorPlan(signal: AbortSignal, show: (message: string) => void) {
  const started = performance.now()
  let label = '正在编排轨迹', ticks = 0, stopped = false
  let pending: AbortController | undefined
  let deadline: ReturnType<typeof setTimeout> | undefined
  function publish() {
    if (!stopped) show('RobotSim · ' + label + ' · 已用 ' + Math.floor((performance.now() - started) / 1000) + ' 秒')
  }
  async function poll() {
    if (stopped || pending) return
    const probe = new AbortController()
    pending = probe
    deadline = setTimeout(() => probe.abort(), 2500)
    try {
      const response = await request('progress', probe.signal)
      const stage = stages.get((await response.json())?.stage)
      if (!probe.signal.aborted && !stopped && stage && stage !== label) {
        label = stage
        publish()
      }
    } catch {
      // Keep displaying elapsed time if this optional endpoint is unavailable.
    } finally {
      clearTimeout(deadline)
      pending = undefined
    }
  }
  const timer = setInterval(() => {
    publish()
    if (++ticks % 3 === 0) void poll()
  }, 1000)
  function stop() {
    stopped = true
    clearInterval(timer)
    clearTimeout(deadline)
    pending?.abort()
    signal.removeEventListener('abort', stop)
  }
  signal.addEventListener('abort', stop, { once: true })
  return stop
}

export async function requestPlan(config: CellConfig, trajectory: Trajectory, signal: AbortSignal,
  parkFlange?: Vec3, onProgress?: (message: string) => void): Promise<NativePlan> {
  if (parkFlange !== undefined && !numbers(parkFlange, 3)) throw new Error('请输入有效的泊位法兰坐标')
  signal.throwIfAborted()
  const stop = onProgress && monitorPlan(signal, onProgress)
  try {
    const response = await request('plan', signal, { trajectory, pointsSha256: config.pointsSha256, parkFlange })
    const result = await response.json()
    signal.throwIfAborted()
    return result
  } finally {
    stop?.()
  }
}

const close = (a: Vec3, b: Vec3) => numbers(a, 3) && a.every((v, i) => Math.abs(v - b[i]) < .001)
const direction = new Vector3(0, 0, 1)
const dist = (a: Vec3, b: Vec3) => Math.hypot(a[0]-b[0], a[1]-b[1], a[2]-b[2])

// From the delivered robotsim/spray_planner/gr6100_kin.py GR6100Kin.LIMITS.
const limits = [[-160,160],[-135,135],[-65,245],[-360,360],[-360,360],[-360,360]]
const validJoints = (q: number[]) => numbers(q, 6) &&
  q.every((x, i) => x >= limits[i][0] - 1e-6 && x <= limits[i][1] + 1e-6)
const sameJoints = (q: number[], target: number[]) => validJoints(target) &&
  q.every((x, i) => Math.abs(x - target[i]) < .001)
const displayDegPerSecond = 45

function checkRoute(route: number[][] | undefined, start: number[], end: number[]) {
  if (route == null) return
  if (!Array.isArray(route) || route.length < 2 || !route.every(validJoints) ||
      !sameJoints(route[0], start) || !sameJoints(route.at(-1)!, end)) {
    throw new Error('泊位过渡的关节限值或首尾位姿不匹配')
  }
}

// The native path supplies joints only for transfers. Keep the adjacent spray
// TCP as a reference, never derive or interpolate a Cartesian path from it.
function offPose(reference: Pose, joints: number[]): Pose {
  return { ...reference, kind: 'dwell', sprayOn: false, cell: { segment: reference.cell!.segment, joints } }
}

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
  const { park } = plan
  if (park != null && (!['configured', 'default', 'search'].includes(park.source) ||
      !numbers(park.flange, 3) || !validJoints(park.joints) ||
      !Number.isFinite(park.workpieceMm) || park.workpieceMm < 30 ||
      !Number.isFinite(park.selfMm) || park.selfMm < 25)) {
    throw new Error('泊位法兰、关节或间隙无效')
  }
  const poses: Pose[] = []
  const report: RobotReport = { samples: [], skipped: 0 }
  const cuts = new Map(plan.transitions?.map(t => [t.boundary, t]))
  const groups: { angle: number; count: number; start: number }[] = []
  const ids = new Set<string>()
  let time = 0, sprayLength = 0, unplanned = 0

  function append(next: Pose, seconds: number) {
    time += seconds
    if (poses.length >= 200_000 || !Number.isFinite(time) || time <= (poses.at(-1)?.time ?? -1)) {
      throw new Error('运动记录过长或时间无效')
    }
    next.time = time
    poses.push(next)
  }

  function transfer(next: Pose, boundary: NonNullable<Pose['cell']>['boundary'], seconds: number, waypoints?: number[][]) {
    const prev = poses.at(-1)!
    prev.kind = 'transfer'
    prev.sprayOn = false
    prev.cell!.boundary = boundary
    if (waypoints) prev.cell!.waypoints = waypoints
    append(next, seconds)
  }

  function travel(route: number[][] | undefined, end: Pose, phase: 'toPark' | 'fromPark') {
    if (!route) return transfer(end, 'unchecked', .5)
    const reference = phase === 'toPark' ? poses.at(-1)! : end
    for (let i = 1; i < route.length; i++) {
      const step = Math.max(...route[i].map((v, axis) => Math.abs(v - route[i - 1][axis])))
      const target = i === route.length - 1 ? end : offPose(reference, route[i])
      transfer(target, phase, Math.max(.001, step / displayDegPerSecond))
    }
  }

  function enter(i: number, first: Pose) {
    const current = plan.segments[i]
    const prev = poses.at(-1)
    if (!prev) {
      if (!park) return append(first, 0)
      append(offPose(first, park.joints), 0)
      if (!current.entry) unplanned++
      return travel(current.entry, first, 'fromPark')
    }
    const transit = cuts.get(i)
    const turn = Math.abs(current.angle - prev.externalAxisDeg)
    if (park && (turn || transit?.mode === 'park' || transit?.mode === 'angle')) {
      const exit = plan.segments[i - 1].exit
      if (!exit || !current.entry) unplanned++
      travel(exit, offPose(turn ? prev : first, park.joints), 'toPark')
      if (turn) transfer(offPose(first, park.joints), 'rotate', turn / displayDegPerSecond)
      return travel(current.entry, first, 'fromPark')
    }
    if (!turn && (transit?.mode === 'direct' || transit?.mode === 'retreat') &&
        transit.waypoints?.length === (transit.mode === 'retreat' ? 1 : 0) && transit.waypoints.every(validJoints)) {
      return transfer(first, transit.mode, 1.2, transit.waypoints)
    }
    unplanned++
    transfer(first, turn ? 'angle' : transit?.mode === 'park' ? 'park' : 'unchecked', .5)
  }

  for (const [i, segment] of plan.segments.entries()) {
    const { id, source, angle, samples, origin } = segment
    const path = original.strokes[source]
    if (!path || !Number.isInteger(source) || !close(origin, config.origin) || ![0,90,180,270].includes(angle) ||
        !samples?.length || typeof id !== 'string' || ids.has(id)) throw new Error('编排段、变位机角度或装夹关系无效')
    ids.add(id)
    if (park) {
      checkRoute(segment.entry, park.joints, samples[0].joints)
      checkRoute(segment.exit, samples.at(-1)!.joints, park.joints)
    }
    for (const [k, sample] of samples.entries()) {
      const { position, quaternion, joints, point, issues } = sample
      if (!numbers(position, 3) || !numbers(quaternion, 4) || Math.abs(Math.hypot(...quaternion) - 1) > 1e-4 ||
          !numbers(joints, 6) || !Number.isInteger(point) || !path.positions_mm[point] ||
          !Array.isArray(issues) || !issues.every(s => typeof s === 'string')) throw new Error('RobotSim 返回无效的运动样本')
      const q = new Quaternion(...quaternion)
      const aim = direction.clone().applyQuaternion(q).toArray()
      const flange = new Vector3(...position).sub(new Vector3(...config.tcp).applyQuaternion(q)).toArray()
      const sprayOn = k < samples.length - 1
      const pose: Pose = { position, aim, quaternion, time, sprayOn, kind: sprayOn ? 'spray' : 'dwell',
        stroke: source, point, flange, externalAxisDeg: angle, cell: { segment: id, joints } }
      if (k) {
        const mm = dist(position, samples[k - 1].position)
        append(pose, Math.max(.001, mm / speed))
        sprayLength += mm
      } else {
        enter(i, pose)
        if (groups.at(-1)?.angle !== angle) groups.push({ angle, count: 0, start: time })
        groups.at(-1)!.count++
      }
      report.samples.push({ time, joints, issues, links: [] })
    }
  }
  if (park) {
    const exit = plan.segments.at(-1)!.exit
    if (!exit) unplanned++
    travel(exit, offPose(poses.at(-1)!, park.joints), 'toPark')
  }
  if (poses.length < 2 || !Number.isFinite(time) || !sprayLength) throw new Error('缺少可供回放的喷涂运动')
  const motion: Motion = { poses, duration: time, sprayLength, travelLength: 0 }
  return { motion, report, groups, unplanned }
}
