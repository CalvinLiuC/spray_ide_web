import { Quaternion, Vector3 } from 'three'
import { sampleMotion } from './motion.ts'
import type { Motion, Pose, Vec3 } from './types.ts'

/** Six revolute joints. Each local rotation precedes the corresponding link
 * translation. Positions are workpiece mm, input and report angles are degrees. */
export interface RobotSpec {
  name: string
  base: Vec3
  axes: Vec3[]
  links: Vec3[]
  limits: [number, number][]
  seed: number[]
  radius: number
}
export interface RobotReport {
  samples: { time: number; joints: number[]; links: Vec3[]; issues: string[] }[]
  skipped: number
}

export const demoRobot: RobotSpec = {
  name: '六轴示教臂',
  base: [-800, 0, -300],
  axes: [[0, 0, 1], [0, 1, 0], [0, 1, 0], [0, 0, 1], [0, 1, 0], [0, 0, 1]],
  links: [[0, 0, 420], [740, 0, 0], [660, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 90]],
  limits: [[-175, 175], [-150, 110], [-165, 165], [-360, 360], [-180, 180], [-360, 360]],
  seed: [0, -50, 65, 0, 165, 0],
  radius: 55,
}

const rad = Math.PI / 180
const maxSamples = 2048
const iterations = 40

function numbers(value: unknown, count: number, field: string): number[] {
  if (!Array.isArray(value) || value.length !== count || !Array.from(value).every(Number.isFinite)) {
    throw new Error(`${field} 需要 ${count} 个有限数值`)
  }
  return value.slice()
}

function vector(value: unknown, field: string): Vec3 {
  return numbers(value, 3, field) as Vec3
}

export function parseRobot(raw: unknown): RobotSpec {
  if (!raw || typeof raw !== 'object') throw new Error('缺少机械臂配置')
  const { name, base, axes, links, limits, seed, radius } = raw as Record<string, unknown>
  if (typeof name !== 'string' || !name.trim()) throw new Error('缺少机械臂名称')
  if (typeof radius !== 'number' || !Number.isFinite(radius) || radius < 0) throw new Error('连杆半径须为非负数')
  if (!Array.isArray(axes) || !Array.isArray(links) || !Array.isArray(limits) ||
      axes.length !== 6 || links.length !== 6 || limits.length !== 6) throw new Error('需要六组轴向、连杆及限位')
  const arm = Array.from(links, v => vector(v, '连杆'))
  const reach = arm.reduce((total, p) => total + Math.hypot(...p), 0)
  if (!(reach > 0 && Number.isFinite(reach))) throw new Error('机械臂长度无效')
  const initial = numbers(seed, 6, '起始角度')
  return {
    name: name.trim(), radius, base: vector(base, '基座'), links: arm, seed: initial,
    axes: Array.from(axes, value => {
      const axis = new Vector3(...vector(value, '轴向'))
      if (!(axis.length() > 0 && Number.isFinite(axis.length()))) throw new Error('旋转轴向不能为零或溢出')
      return axis.normalize().toArray()
    }),
    limits: Array.from(limits, (value, i): [number, number] => {
      const [min, max] = numbers(value, 2, '限位')
      if (min >= max || initial[i] < min || initial[i] > max) throw new Error(`第 ${i + 1} 轴限位或起始角无效`)
      return [min, max]
    }),
  }
}

function forward(robot: RobotSpec, q: number[]) {
  const rotation = new Quaternion()
  const points = [new Vector3(...robot.base)]
  const axes: Vector3[] = []
  for (let i = 0; i < 6; i++) {
    const axis = new Vector3(...robot.axes[i])
    axes.push(axis.clone().applyQuaternion(rotation))
    rotation.multiply(new Quaternion().setFromAxisAngle(axis, q[i]))
    points.push(new Vector3(...robot.links[i]).applyQuaternion(rotation).add(points[i]))
  }
  return { axes, points, rotation }
}

// A joint increment dq produces velocity (axis × lever, axis) * dq.
// Divide translations by the mean link length so mm do not dominate radians.
function jacobian(state: ReturnType<typeof forward>, scale: number) {
  return state.axes.map((axis, i) => {
    const lever = state.points[6].clone().sub(state.points[i])
    const v = new Vector3().crossVectors(axis, lever).divideScalar(scale)
    return [v.x, v.y, v.z, axis.x, axis.y, axis.z]
  })
}

function dot(a: number[], b: number[]): number {
  let result = 0
  for (let i = 0; i < 6; i++) result += a[i] * b[i]
  return result
}

// Solve the positive definite normal equations (JᵀJ + λ²I) dq = Jᵀe.
function step(columns: number[][], error: number[]) {
  const damping = .015 + Math.min(.2, .05 * Math.sqrt(dot(error, error)))
  const rows = columns.map((a, i) =>
    [...columns.map((b, j) => dot(a, b) + (i === j ? damping ** 2 : 0)), dot(a, error)])
  for (let i = 0; i < 6; i++) {
    for (let j = i + 1; j < 6; j++) {
      const factor = rows[j][i] / rows[i][i]
      for (let k = i + 1; k <= 6; k++) rows[j][k] -= factor * rows[i][k]
    }
  }
  const delta = Array<number>(6)
  for (let i = 5; i >= 0; i--) {
    let value = rows[i][6]
    for (let j = i + 1; j < 6; j++) value -= rows[i][j] * delta[j]
    delta[i] = value / rows[i][i]
  }
  return delta
}

// Diagnostic rank test. Flag a joint whose independent velocity component
// after orthogonalization is below 2% of its original length.
function singular(columns: number[][]): boolean {
  const basis: number[][] = []
  for (const column of columns) {
    const v = column.slice()
    for (const u of basis) {
      const projection = dot(v, u)
      for (let i = 0; i < 6; i++) v[i] -= projection * u[i]
    }
    const length = Math.sqrt(dot(v, v))
    if (length < .02 * Math.sqrt(dot(column, column))) return true
    basis.push(v.map(x => x / length))
  }
  return false
}

function solve(robot: RobotSpec, reach: number, pose: Pose, seed: number[]) {
  const target = new Vector3(...pose.flange)
  const goal = new Quaternion(...pose.quaternion)
  const scale = reach / 6
  let q = seed
  let state = forward(robot, q)
  if (target.distanceTo(state.points[0]) > reach + .25) {
    return { q, state, error: '目标法兰超出最大臂展' }
  }
  for (let n = 0; n <= iterations; n++) {
    const d = target.clone().sub(state.points[6])
    const r = goal.clone().multiply(state.rotation.clone().invert()).normalize()
    const axis = new Vector3(r.x, r.y, r.z)
    const angle = 2 * Math.atan2(axis.length(), Math.abs(r.w))
    if (d.length() <= .25 && angle <= .1 * rad) return { q, state, error: '' }
    if (n === iterations) break
    axis.normalize().multiplyScalar(r.w < 0 ? -angle : angle)
    const error = [...d.divideScalar(scale).toArray(), ...axis.toArray()]
    const delta = step(jacobian(state, scale), error)
    const peak = Math.max(...delta.map(Math.abs))
    if (peak < 1e-9 || !Number.isFinite(peak)) break
    const gain = Math.min(1, 20 * rad / peak)
    q = q.map((value, i) => value + delta[i] * gain)
    state = forward(robot, q)
  }
  return { q, state, error: '逆解未收敛' }
}

// Slab intersection between a link centreline and an AABB expanded by the
// nominal link radius. A hit calls for inspection against the actual meshes.
function intersects(a: Vec3, b: Vec3, min: Vec3, max: Vec3, radius: number) {
  let low = 0, high = 1
  for (let i = 0; i < 3; i++) {
    const start = min[i] - radius - a[i], end = max[i] + radius - a[i]
    const d = b[i] - a[i]
    if (Math.abs(d) < 1e-10) {
      if (start > 0 || end < 0) return false
    } else {
      low = Math.max(low, Math.min(start / d, end / d))
      high = Math.min(high, Math.max(start / d, end / d))
      if (low > high) return false
    }
  }
  return true
}

// Always retain both endpoints. If capped, distribute samples across the
// entire route, including gun-off motion, and report how many were omitted.
function sampleTimes({ poses }: Motion) {
  if (poses.length < 2) throw new Error('机器人检查至少需要两个位姿')
  const cumulative = [0]
  for (let i = 1; i < poses.length; i++) {
    const a = poses[i - 1], b = poses[i]
    const distance = new Vector3(...a.position).distanceTo(new Vector3(...b.position))
    const angle = new Quaternion(...a.quaternion).angleTo(new Quaternion(...b.quaternion))
    const count = Math.max(1, Math.ceil(distance / 45), Math.ceil(angle / (25 * rad)))
    cumulative.push(cumulative[i - 1] + count)
  }
  const size = cumulative.at(-1)! + 1
  if (!Number.isSafeInteger(size)) throw new Error('运动采样范围无效')
  const kept = Math.min(size, maxSamples)
  let i = 1
  const times = Array.from({ length: kept }, (_, k) => {
    const index = Math.round(k / (kept - 1) * (size - 1))
    while (index > cumulative[i]) i++
    if (index === cumulative[i]) return poses[i].time
    const t = (index - cumulative[i - 1]) / (cumulative[i] - cumulative[i - 1])
    return poses[i - 1].time + t * (poses[i].time - poses[i - 1].time)
  })
  return { times, skipped: size - kept }
}

/** Virtual workpiece-frame screening only. A failed sample retains its last
 * estimate for diagnosis, never a claim that this posture reaches the target. */
export function checkRobot(motion: Motion, spec: RobotSpec, min: Vec3, max: Vec3): RobotReport {
  const robot = parseRobot(spec)
  vector(min, '工件包围盒下界')
  vector(max, '工件包围盒上界')
  if (min.some((v, i) => v > max[i])) throw new Error('工件包围盒上下界颠倒')
  const reach = robot.links.reduce((sum, link) => sum + Math.hypot(...link), 0)
  const { times, skipped } = sampleTimes(motion)
  let seed = robot.seed.map(x => x * rad)
  const samples = times.map(time => {
    const { q, state, error } = solve(robot, reach, sampleMotion(motion, time), seed)
    const issues: string[] = []
    const links = state.points.map(p => p.toArray())
    if (error) issues.push(error)
    const joints = q.map((value, i) => {
      const [lower, upper] = robot.limits[i]
      const deg = value / rad
      // Choose the in-range revolution closest to the preceding solved posture.
      const first = Math.ceil((lower - deg - 1e-8) / 360)
      const last = Math.floor((upper - deg + 1e-8) / 360)
      if (first > last) {
        issues.push(`第 ${i + 1} 轴超限`)
        return deg
      }
      const turns = Math.round((seed[i] / rad - deg) / 360)
      const angle = deg + Math.min(last, Math.max(first, turns)) * 360
      if (Math.abs(angle - seed[i] / rad) > 90) issues.push(`第 ${i + 1} 轴角度跳变`)
      return angle
    })
    if (!error) {
      seed = joints.map(x => x * rad)
      if (singular(jacobian(state, reach / 6))) issues.push('奇异位形风险')
      if (links.some((b, i) => i > 0 && intersects(links[i - 1], b, min, max, robot.radius))) {
        issues.push('连杆与工件包围盒可能相交')
      }
    }
    return { time, links, joints, issues }
  })
  return { samples, skipped }
}
