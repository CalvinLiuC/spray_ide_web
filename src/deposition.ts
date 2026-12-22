import type { Vec3, Motion, MeshData, DepositionSettings, Deposit } from './types.ts'
import { sampleMotion } from './motion.ts'

const MAX_ELEMENTS = 600_000
const MAX_SAMPLES = 60_000
const MAX_FRAMES = 900
const MAX_BYTES = 64 * 1024 * 1024

/** Workpiece-local millimetres. Only geometry is read, never external materials. */
export function parseObj(text: string): MeshData {
  if (text.length > MAX_BYTES) throw new Error('OBJ 过大，请先简化网格')
  const vertices: number[] = []
  const indices: number[] = []
  let line = 0
  for (const match of text.matchAll(/[^\n\r]*(?:\r\n|\r|\n|$)/g)) {
    line++
    if (match[0].length > 65_536) throw new Error(`OBJ 第 ${line} 行过长`)
    const row = match[0].split('#', 1)[0].trim()
    if (!row) continue
    const [cmd, ...args] = row.split(/\s+/)
    if (cmd === 'v') {
      if (vertices.length >= MAX_ELEMENTS * 3) throw new Error('OBJ 超过 60 万个顶点')
      const point = args.slice(0, 3).map(Number)
      if (point.length !== 3 || point.some(x => !Number.isFinite(Math.fround(x)))) {
        throw new Error(`OBJ 第 ${line} 行顶点坐标无效`)
      }
      vertices.push(...point)
    }
    if (cmd === 'f') {
      if (args.length < 3) throw new Error(`OBJ 第 ${line} 行面片缺少顶点`)
      const face = args.map(token => {
        const vertex = token.split('/', 1)[0]
        const n = Number(vertex)
        const index = n > 0 ? n - 1 : vertices.length / 3 + n
        if (!/^[+-]?\d+$/.test(vertex) || index < 0 || index >= vertices.length / 3) {
          throw new Error(`OBJ 第 ${line} 行顶点索引无效`)
        }
        return index
      })
      // Avoid silently filling concavities or twisting non-planar polygons.
      if (face.length > 3) checkPolygon(vertices, face, line)
      for (let j = 2; j < face.length; j++) {
        if (indices.length >= MAX_ELEMENTS * 3) throw new Error('OBJ 超过 60 万个三角面')
        indices.push(face[0], face[j - 1], face[j])
      }
    }
  }
  const mesh = { vertices: Float32Array.from(vertices), indices: Uint32Array.from(indices) }
  triangleAreas(mesh)
  return mesh
}

function checkPoints(xyz: Float32Array) {
  if (!xyz.length || xyz.length % 3 || xyz.byteLength > MAX_BYTES || !xyz.every(Number.isFinite)) {
    throw new Error('表面坐标应为有限的 XYZ 三元组，最大 64 MiB')
  }
}

function triangleAreas({ vertices: v, indices: f }: MeshData) {
  checkPoints(v)
  if (!f.length || f.length % 3 || f.length > 3 * MAX_ELEMENTS || v.length > 3 * MAX_ELEMENTS) {
    throw new Error('需要有效三角网格，顶点数和三角面数分别限 60 万')
  }
  const cumulative = new Float64Array(f.length / 3)
  let total = 0
  for (let i = 0; i < f.length; i += 3) {
    const [nx, ny, nz] = faceNormal(v, f[i] * 3, f[i + 1] * 3, f[i + 2] * 3)
    const area = 0.5 * Math.hypot(nx, ny, nz)
    if (!Number.isFinite(area) || area === 0) throw new Error(`第 ${i / 3 + 1} 个三角面退化或索引越界`)
    cumulative[i / 3] = total += area
  }
  return cumulative
}

function faceNormal(v: Float32Array | number[], a: number, b: number, c: number): Vec3 {
  const x = v[b] - v[a], y = v[b + 1] - v[a + 1], z = v[b + 2] - v[a + 2]
  const s = v[c] - v[a], t = v[c + 1] - v[a + 1], u = v[c + 2] - v[a + 2]
  return [y * u - z * t, z * s - x * u, x * t - y * s]
}

function checkPolygon(v: number[], face: number[], line: number) {
  const a = face[0] * 3
  const [nx, ny, nz] = faceNormal(v, a, face[1] * 3, face[2] * 3)
  const length = Math.hypot(nx, ny, nz)
  for (let i = 0; i < face.length; i++) {
    const b = face[i] * 3
    const c = face[(i + 1) % face.length] * 3
    const d = face[(i + 2) % face.length] * 3
    const [x, y, z] = faceNormal(v, b, c, d)
    const distance = nx * (v[b] - v[a]) + ny * (v[b + 1] - v[a + 1]) + nz * (v[b + 2] - v[a + 2])
    if (nx * x + ny * y + nz * z <= 0 || Math.abs(distance) > length * 0.001) {
      throw new Error(`OBJ 第 ${line} 行需要平面凸多边形，请先三角化`)
    }
  }
}

function sampleSurface(surface: MeshData | Float32Array) {
  if (surface instanceof Float32Array) {
    checkPoints(surface)
    const stride = surface.length / 3 / Math.min(MAX_SAMPLES, surface.length / 3)
    const xyz = stride === 1 ? surface.slice() : new Float32Array(3 * MAX_SAMPLES)
    if (stride > 1) {
      for (let j = 0; j < MAX_SAMPLES; ++j) {
        const i = 3 * Math.floor((j + 0.5) * stride)
        xyz.set(surface.subarray(i, i + 3), j * 3)
      }
    }
    return { xyz, normals: null, spacing: 0 }
  }
  const { vertices: v, indices: f } = surface
  const areas = triangleAreas(surface)
  const total = areas[areas.length - 1]
  // Equal-area strata give small and large triangles their share of the samples.
  // The R2 sequence avoids random colour/coverage changes between runs.
  const n = Math.min(MAX_SAMPLES, Math.max(4096, Math.ceil(total / 4)))
  const xyz = new Float32Array(n * 3)
  const normals = new Float32Array(n * 3)
  let face = 0
  for (let j = 0; j < n; ++j) {
    const area = (j + 0.5) * total / n
    while (areas[face] < area) face++
    const a = f[face * 3] * 3, b = f[face * 3 + 1] * 3, c = f[face * 3 + 2] * 3
    const normal = faceNormal(v, a, b, c)
    const length = Math.hypot(...normal)
    let u = (0.5 + j * 0.7548776662466927) % 1, w = (0.5 + j * 0.5698402909980532) % 1
    if (u + w > 1) { u = 1 - u; w = 1 - w }
    for (let k = 0; k < 3; k++) {
      xyz[j * 3 + k] = (1 - u - w) * v[a + k] + u * v[b + k] + w * v[c + k]
      normals[j * 3 + k] = normal[k] / length
    }
  }
  return { xyz, normals, spacing: Math.sqrt(total / n) }
}

/** Midpoint integration in seconds. Never interpolate across an off interval. */
function integrate(motion: Motion, stepMs: number, emit: (p: Vec3, a: Vec3, dt: number) => void) {
  const poses = motion.poses
  if (poses.length < 2 || poses.length > 200_000) throw new Error('运动记录需要 2 至 200000 个姿态')
  if (poses[0].time !== 0 || poses.at(-1)!.time !== motion.duration || !Number.isFinite(Math.fround(motion.duration))) {
    throw new Error('运动记录的起止时间和总时长不符')
  }
  let duration = 0, requested = 0
  const intervals: { start: number; seconds: number; wanted: number }[] = []
  for (let i = 0; i < poses.length; i++) {
    const pose = poses[i]
    if (!Number.isFinite(pose.time) || pose.time < 0 || pose.position.length !== 3 ||
        !pose.position.every(Number.isFinite) || pose.aim.length !== 3 ||
        !(Math.abs(Math.hypot(...pose.aim) - 1) < 0.001) ||
        !(Math.abs(Math.hypot(...pose.quaternion) - 1) < 0.001)) {
      throw new Error('运动记录需提供有效时间、位置和单位喷向')
    }
    if (!i) continue
    const prev = poses[i - 1]
    const dt = pose.time - prev.time
    if (dt <= 0) throw new Error('运动时间须严格递增')
    if (prev.sprayOn && dt > 0) {
      duration += dt
      // A preceding transfer may make exactly one step read as 1.000000000000001.
      const wanted = Math.max(1, Math.ceil(dt * 1000 / stepMs - 1e-9))
      requested += wanted
      intervals.push({ start: prev.time, seconds: dt, wanted })
    }
  }
  if (!duration) return 0
  // Match playback's quaternion interpolation, including reorientation dwells.
  function sample(time: number, seconds: number) {
    const { position, aim } = sampleMotion(motion, time)
    emit(position, aim, seconds)
  }
  if (intervals.length > MAX_FRAMES) {
    // More active intervals than frames. Stratify over cumulative gun-on time.
    const dt = duration / MAX_FRAMES
    let index = 0, elapsed = 0
    for (let i = 0; i < MAX_FRAMES; i++) {
      const t = (i + 0.5) * dt
      while (elapsed + intervals[index].seconds <= t) elapsed += intervals[index++].seconds
      sample(intervals[index].start + (t - elapsed), dt)
    }
    return MAX_FRAMES
  }
  // Reserve one sample per spray interval, even for a pulse below the step.
  const remaining = MAX_FRAMES - intervals.length
  let frames = 0, elapsed = 0, allocated = 0
  for (const { start, seconds, wanted } of intervals) {
    elapsed += seconds
    const budget = Math.round(remaining * elapsed / duration)
    const n = requested <= MAX_FRAMES ? wanted : 1 + budget - allocated
    allocated = budget
    frames += n
    const dt = seconds / n
    for (let j = 0; j < n; ++j) sample(start + dt * (j + 0.5), dt)
  }
  return frames
}

// Synthetic rotary bell, continuous approximation of EPS radial falloff.
// No device calibration, atomization, integer raster counts or thickness units.
function profile(r2: number) {
  if (r2 <= 0.08) return 1
  if (r2 <= 1) {
    const t = (r2 - 0.08) / 0.92
    return 1 - 0.8 * t * t * (3 - 2 * t)
  }
  const edge = (r2 - 1) / 0.55
  return 0.2 * (1 - edge) ** 2 * (1 - 0.82 * edge * edge)
}

/** C4/C8 relative preview. XYZ samples have no orientation or visibility data.
 * Mesh visibility uses orthographic sample splats. Thin features and close
 * layers can be missed, especially at grazing angles or with very large meshes.
 */
export function simulate(motion: Motion, surface: MeshData | Float32Array, settings: DepositionSettings): Deposit {
  const { width, range, stepMs, threshold } = settings
  if (![width, range, stepMs, threshold].every(Number.isFinite) ||
      width <= 0 || range <= 0 || stepMs <= 0 || threshold < 0 || threshold > 1) {
    throw new Error('喷幅、射程和采样步长须为正数，覆盖阈值须在 0 到 1 之间')
  }
  const { xyz, normals, spacing } = sampleSurface(surface)
  const count = xyz.length / 3
  const values = new Float32Array(count)
  const side = normals ? Math.max(4, Math.min(160, Math.floor(width / (spacing * 3)))) : 1
  const depth = new Float64Array(side * side)
  const cells = new Int32Array(count)
  const z = new Float64Array(count)
  const dose = new Float64Array(count)
  const candidates = new Int32Array(count)
  const minCos = Math.cos(85 * Math.PI / 180)
  const frames = integrate(motion, stepMs, ([px, py, pz], [ax, ay, az], dt) => {
    // Build an orthonormal basis on the plane perpendicular to the spray axis.
    const vertical = Math.abs(az) > 0.95
    const length = vertical ? Math.hypot(ay, az) : Math.hypot(ax, ay)
    const ux = vertical ? 0 : -ay / length, uy = (vertical ? -az : ax) / length, uz = vertical ? ay / length : 0
    const vx = ay * uz - az * uy, vy = az * ux - ax * uz, vz = ax * uy - ay * ux
    depth.fill(Infinity)
    let hits = 0
    for (let j = 0; j < count; ++j) {
      const i = j * 3
      const x = xyz[i] - px, y = xyz[i + 1] - py, h = xyz[i + 2] - pz
      const axial = x * ax + y * ay + h * az
      if (axial <= 0) continue
      const d2 = x * x + y * y + h * h
      if (d2 > range * range) continue
      const lateral = Math.max(0, d2 - axial * axial)
      if (lateral >= 0.25 * width * width) continue
      const distance = Math.sqrt(d2)
      let incidence = 1
      if (normals) {
        const u = (x * ux + y * uy + h * uz) / width + 0.5
        const v = (x * vx + y * vy + h * vz) / width + 0.5
        const col = Math.floor(u * side), row = Math.floor(v * side)
        const cell = col + side * row
        const nx = normals[i], ny = normals[i + 1], nz = normals[i + 2]
        const facing = nx * ax + ny * ay + nz * az
        // Compare depths on a common pixel-centre ray. Using the raw distance
        // would partially shadow a sloping plane against itself.
        let projected = axial
        if (Math.abs(facing) > 0.1) {
          const offsetU = ((col + 0.5) / side - u) * width
          const offsetV = ((row + 0.5) / side - v) * width
          projected -= (offsetU * (nx * ux + ny * uy + nz * uz) +
            offsetV * (nx * vx + ny * vy + nz * vz)) / facing
        }
        // Even an unpainted/back-facing surface blocks paint behind it.
        depth[cell] = Math.min(depth[cell], projected)
        cells[j] = cell
        z[j] = projected
        const cos = -(nx * x + ny * y + nz * h) / distance
        if (cos < minCos) continue
        incidence -= 0.65 * Math.acos(Math.min(1, cos)) / (Math.PI / 2)
      }
      const ratio = distance / range
      const radius = width * 0.4 * Math.max(0.45, ratio)
      const r2 = lateral / (radius * radius)
      if (r2 >= 1.55) continue
      const mass = dt * 4 * profile(r2) * incidence / Math.max(0.25, ratio * ratio)
      if (normals) {
        candidates[hits++] = j
        dose[j] = mass
      } else values[j] += mass
    }
    for (let i = 0; i < hits; ++i) {
      const j = candidates[i]
      if (z[j] <= depth[cells[j]] + spacing) values[j] += dose[j]
    }
  })
  let peak = 0, total = 0
  for (const value of values) {
    if (!Number.isFinite(value)) throw new Error('相对沉积超出数值范围，请检查输入单位与时长')
    total += value
    peak = Math.max(peak, value)
  }
  const mean = total / count
  let covered = 0, variance = 0
  for (const value of values) {
    if (value > 0 && value >= threshold * peak) covered++
    variance += (value - mean) ** 2
  }
  const cv = mean > 0 ? Math.sqrt(variance / count) / mean : 0
  return { xyz, values, coverage: covered / count, mean, cv, peak, frames, basis: normals ? 'mesh' : 'cloud' }
}
