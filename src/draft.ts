import { parseTrajectory } from './inference.ts'
import { parseRobot } from './robot.ts'
import type { CellConfig, NativePlan } from './cell.ts'
import type { RobotSpec } from './robot.ts'
import type { Cloud, DepositionSettings, Motion, MotionSettings, Trajectory, Vec3 } from './types.ts'

export interface SprayDraft {
  station?: { mode: 'chair-1700'; config: CellConfig; parkFlange?: Vec3; plan?: NativePlan }
  schema: 'spray-draft/1'
  cloudSha: string
  frameId: string
  workpieceId: string
  source: string
  trajectory: Trajectory
  settings: MotionSettings
  deposition: DepositionSettings
  robot?: RobotSpec
  motion?: Motion
  meshSha?: string
  review?: { note: string; revision: string; robotReady: false }
  receipt?: { jobId: string; requestId: string; modelVersion: string; trajectorySha256: string }
  diagnostics?: unknown
}

function record(value: unknown): value is Record<string, unknown> {
  return value !== null && typeof value === 'object' && !Array.isArray(value)
}

function finite(value: unknown, field: string, min = -Infinity, max = Infinity): number {
  if (typeof value !== 'number' || !Number.isFinite(value) || value < min || value > max) {
    throw new Error('草稿中的' + field + '无效')
  }
  return value
}

function settings(raw: unknown): MotionSettings {
  if (!record(raw)) throw new Error('草稿缺少运动参数')
  const offset = raw.tcpOffset
  if (!Array.isArray(offset) || offset.length !== 3) throw new Error('草稿 TCP 偏移需要三个坐标')
  return {
    speed: finite(raw.speed, '喷涂速度', Number.MIN_VALUE),
    travelSpeed: finite(raw.travelSpeed, '转移速度', Number.MIN_VALUE),
    clearance: finite(raw.clearance, '进退枪距离', 0),
    rollDeg: finite(raw.rollDeg, '滚转角'),
    leadMs: finite(raw.leadMs, '提前开枪时间', 0),
    lagMs: finite(raw.lagMs, '延时关枪时间', 0),
    tcpOffset: [finite(offset[0], 'TCP X'), finite(offset[1], 'TCP Y'), finite(offset[2], 'TCP Z')],
    externalAxisDeg: finite(raw.externalAxisDeg, '外轴角度'),
  }
}

function deposition(raw: unknown): DepositionSettings {
  if (!record(raw)) throw new Error('草稿缺少沉积参数')
  return {
    width: finite(raw.width, '喷幅', Number.MIN_VALUE),
    range: finite(raw.range, '有效射程', Number.MIN_VALUE),
    stepMs: finite(raw.stepMs, '采样步长', Number.MIN_VALUE),
    threshold: finite(raw.threshold, '覆盖阈值', 0, 1),
  }
}

/** Restore editable inputs only. Derived motion, checks, review and service
 * provenance in an imported file cannot establish a trusted local result. */
export function readDraft(raw: unknown, cloud: Cloud, frameId: string, config?: CellConfig): SprayDraft {
  if (!record(raw) || raw.schema !== 'spray-draft/1') throw new Error('请选择 spray-draft/1 草稿')
  if (raw.cloudSha !== cloud.sha || !/^[a-f0-9]{64}$/.test(cloud.sha)) {
    throw new Error('点云摘要不匹配，请先导入保存草稿时使用的 NPY 文件')
  }
  if (raw.frameId !== frameId || !frameId.trim() || Array.from(frameId).length > 256) {
    throw new Error('工件坐标系与草稿不匹配')
  }
  if (typeof raw.workpieceId !== 'string' || !raw.workpieceId.trim() || Array.from(raw.workpieceId).length > 256) {
    throw new Error('草稿工件标识无效')
  }
  let station: SprayDraft['station']
  if (config || raw.station !== undefined) {
    if (!config || !record(raw.station) || raw.station.mode !== 'chair-1700' ||
        config.pointsSha256 !== cloud.sha || raw.meshSha !== config.workpieceSha256) {
      throw new Error('草稿工位或网格不匹配，请先切换到对应工位')
    }
    // Retain the active installation. A previous search result is never a user preference.
    station = { mode: 'chair-1700', config }
    const park = raw.station.parkFlange
    if (park !== undefined) {
      if (!Array.isArray(park) || park.length !== 3) throw new Error('草稿泊位需要三个法兰坐标')
      station.parkFlange = [finite(park[0], '泊位 X'), finite(park[1], '泊位 Y'), finite(park[2], '泊位 Z')]
    }
  }
  const path = raw.trajectory
  if (!record(path)) throw new Error('草稿缺少原始轨迹')
  // A saved local trajectory contains normalized strokes, without an HTTP
  // generation envelope. Never replace an explicitly failed generation.
  const trajectory = parseTrajectory({
    generation: Object.hasOwn(path, 'generation') ? path.generation :
      { completed: true, forced_close: false, decode_error: null },
    stroke_count: path.stroke_count, point_count: path.point_count, strokes: path.strokes,
  })
  return {
    schema: 'spray-draft/1', cloudSha: cloud.sha, frameId, workpieceId: raw.workpieceId,
    source: '本地草稿', trajectory: structuredClone(trajectory),
    settings: settings(raw.settings), deposition: deposition(raw.deposition),
    ...(station ? { station } : { robot: parseRobot(raw.robot) }),
  }
}

/** Canonical JSON for the revision, preserving trajectory and axis order.
 * Reject non-JSON values that JSON.stringify might omit or turn into null. */
function canonical(value: unknown, active: Set<object>): string {
  if (value === null || typeof value === 'string' || typeof value === 'boolean' || Number.isFinite(value)) {
    return JSON.stringify(value)
  }
  if (typeof value !== 'object' || (!Array.isArray(value) &&
      ![Object.prototype, null].includes(Object.getPrototypeOf(value)))) {
    throw new Error('版本摘要只接受有效 JSON 数据')
  }
  if (active.has(value)) throw new Error('版本摘要不能包含循环引用')
  active.add(value)
  let result: string
  if (Array.isArray(value)) {
    result = '[' + Array.from(value, child => canonical(child, active)).join(',') + ']'
  } else {
    const fields = value as Record<string, unknown>
    result = '{' + Object.keys(fields).sort().map(key =>
      JSON.stringify(key) + ':' + canonical(fields[key], active)).join(',') + '}'
  }
  active.delete(value)
  return result
}

export async function revision(data: unknown): Promise<string> {
  if (!globalThis.crypto?.subtle) throw new Error('计算版本摘要需要 localhost 或 HTTPS 环境')
  const bytes = new TextEncoder().encode(canonical(data, new Set()))
  const digest = await crypto.subtle.digest('SHA-256', bytes)
  return Array.from(new Uint8Array(digest), x => x.toString(16).padStart(2, '0')).join('')
}

/** Axis-aligned bounds in the existing frame. The centre is not a centroid. */
export function bounds(xyz: Float32Array): { min: Vec3; max: Vec3; center: Vec3 } {
  if (!xyz.length || xyz.length % 3) throw new Error('计算包围盒需要完整的 XYZ 坐标')
  const min: Vec3 = [Infinity, Infinity, Infinity]
  const max: Vec3 = [-Infinity, -Infinity, -Infinity]
  for (let i = 0; i < xyz.length; i++) {
    const axis = i % 3, value = xyz[i]
    if (!Number.isFinite(value)) throw new Error('包围盒坐标需要有限数值')
    min[axis] = Math.min(min[axis], value)
    max[axis] = Math.max(max[axis], value)
  }
  const center: Vec3 = [(min[0] + max[0]) / 2, (min[1] + max[1]) / 2, (min[2] + max[2]) / 2]
  return { min, max, center }
}
