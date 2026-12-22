import childProcess from 'node:child_process'
import { createHash } from 'node:crypto'
import { existsSync } from 'node:fs'
import { lstat, mkdtemp, readFile, realpath, rm, stat } from 'node:fs/promises'
import { tmpdir } from 'node:os'
import { dirname, join, resolve } from 'node:path'
import type { IncomingMessage, ServerResponse } from 'node:http'
import type { Connect } from 'vite'
import { parseTrajectory } from '../src/inference.ts'
import type { Vec3 } from '../src/types.ts'

const MiB = 1024 * 1024
const robot = 'GR6100-1700-1'
const workpiece = 'Chair_00072'
const scenes = `results/dayan/${workpiece}/robot`
const samples = 'docs/spray-api-v1/examples'
const geometry = `test-workpieces/Chair/${workpiece}/workpiece.obj`
const table = `examples/${workpiece}/turntable.obj`
const models = [
  'base', 'ax1', 'ax2', 'ax3', 'ax4', 'ax5', 'ax6', 'tool', 'tool_camera', 'tool_gun',
  'tool_bracket_adapter', 'tool_bracket_upper_riser', 'tool_bracket_upper_arm',
  'tool_bracket_gun_plate', 'tool_bracket_camera_arm', 'tool_bracket_camera_plate',
]
const assets = new Map([
  ['/cell/asset/workpiece.obj', geometry],
  ['/cell/asset/turntable.obj', table],
  ['/cell/asset/points.npy', samples + '/points.npy'],
  ['/cell/asset/trajectory.json', samples + '/trajectory.json'],
])
for (const model of models) assets.set('/cell/asset/' + model + '.obj', `robotsim/assets/${robot}/${model}.obj`)

class Failure extends Error {
  status: number
  constructor(status: number, message: string) { super(message); this.status = status }
}

// Only callers holding one of the constants above can select a file. Reject
// redirected directories and symlinks, even when they point back into the root.
async function asset(root: string, name: string, limit = 64 * MiB) {
  try {
    const base = await realpath(root)
    const path = join(base, name)
    if (await realpath(path) !== path) throw new Error()
    const info = await stat(path)
    if (!info.isFile() || !info.size || info.size > limit) throw new Error()
    return await readFile(path)
  } catch {
    throw new Failure(404, '找不到交付物资产，请检查 SPRAYBOT_ROOT 和椅子样例文件')
  }
}

type Obj = Record<string, unknown>
function object(x: unknown): x is Obj { return !!x && typeof x === 'object' && !Array.isArray(x) }

function translation(matrix: unknown): Vec3 {
  if (!Array.isArray(matrix) || matrix.length !== 4 ||
      !matrix.every(row => Array.isArray(row) && row.length === 4 && row.every(Number.isFinite)) ||
      matrix[3].some((x: number, i: number) => x !== (i === 3 ? 1 : 0))) {
    throw new Failure(422, '样例场景变换矩阵无效')
  }
  return [matrix[0][3], matrix[1][3], matrix[2][3]]
}

async function config(root: string) {
  async function json(name: string): Promise<Obj> {
    const bytes = await asset(root, name, 4 * MiB)
    try {
      const data: unknown = JSON.parse(bytes.toString('utf8'))
      if (object(data)) return data
    } catch { /* Never forward a parser excerpt from a local file. */ }
    throw new Failure(422, '交付物场景配置损坏')
  }
  const [scene, plan, metadata] = await Promise.all([
    json(scenes + '/scene.json'), json(scenes + '/planned-scene.json'), json(samples + '/metadata.json'),
  ])
  function installation(data: Obj) {
    const t = data.turntable_installation
    const matches = (p: unknown, suffix: string) => typeof p === 'string' && ('/' + p.replaceAll('\\', '/')).endsWith('/' + suffix)
    if (data.robot !== robot || data.units !== 'mm' || !matches(data.workpiece_mesh, geometry) ||
        !matches(data.turntable_mesh, table) || !object(t)) throw new Failure(422, '机器人或工件与椅子样例不匹配')
    return [t.distance_mm, t.height_mm, t.robot_riser_mm, t.mount_yaw_deg].map(x => {
      if (typeof x !== 'number' || !Number.isFinite(x)) throw new Failure(422, '转台安装参数无效')
      return x
    })
  }
  const setup = installation(scene)
  if (installation(plan).some((n, i) => n !== setup[i])) throw new Failure(422, '转台安装参数不一致')
  const [distance, height, riser, mountYaw] = setup
  const tcp = translation(plan.flange_from_tcp)
  const transforms = plan.base_from_workpiece_by_stroke
  const origins = object(transforms) ? Object.values(transforms).map(translation) : []
  const origin = origins[0]
  if (!origin || origins.some(p => p.some((v, i) => Math.abs(v - origin[i]) > 1e-5))) {
    throw new Failure(422, '工件放置位置缺失或不一致')
  }
  const digest = async (name: string) => createHash('sha256').update(await asset(root, name)).digest('hex')
  const pointsSha256 = await digest(samples + '/points.npy')
  if (metadata.workpieceId !== workpiece || metadata.unit !== 'mm' || metadata.pointsSha256 !== pointsSha256) {
    throw new Failure(422, '椅子点云与样例元数据不匹配')
  }
  const workpieceSha256 = await digest(geometry)
  return { robot, distance, height, riser, mountYaw, tcp, origin, pointsSha256, workpieceSha256 }
}

async function readPlan(req: IncomingMessage) {
  const size = Number(req.headers['content-length'])
  if (!Number.isSafeInteger(size) || size <= 0 || size > 16 * MiB) throw new Failure(413, '轨迹请求限 16 MiB')
  if (req.headers['content-encoding'] || !/^application\/json(?:;\s*charset=utf-8)?$/i.test(req.headers['content-type'] ?? '')) {
    throw new Failure(415, '轨迹请求需要 UTF-8 JSON')
  }
  const chunks: Buffer[] = []
  let bytes = 0
  for await (const chunk of req) {
    bytes += chunk.length
    if (bytes > size) throw new Failure(413, '轨迹请求长度不符')
    chunks.push(chunk)
  }
  const invalid = new Failure(400, '请提供有效点云摘要及分段轨迹，最多 500 段、10000 点')
  if (bytes !== size) throw invalid
  let input: unknown
  try { input = JSON.parse(new TextDecoder('utf-8', { fatal: true }).decode(Buffer.concat(chunks))) }
  catch { throw invalid }
  function exact(x: unknown, keys: string[]): x is Obj {
    return object(x) && Object.keys(x).length === keys.length && keys.every(k => Object.hasOwn(x, k))
  }
  const required = ['trajectory', 'pointsSha256']
  if (!(exact(input, required) || exact(input, [...required, 'parkFlange'])) || typeof input.pointsSha256 !== 'string' ||
      !/^[a-f0-9]{64}$/.test(input.pointsSha256)) throw invalid
  const parkFlange = input.parkFlange
  if (parkFlange !== undefined && (!Array.isArray(parkFlange) || parkFlange.length !== 3 || !parkFlange.every(Number.isFinite))) {
    throw new Failure(400, '首选泊位需要三个有限的法兰坐标，单位 mm')
  }
  const t = input.trajectory
  if (!exact(t, ['stroke_count', 'point_count', 'strokes']) || !Array.isArray(t.strokes) ||
      t.strokes.length > 500 || typeof t.point_count !== 'number' || t.point_count > 10_000 ||
      !t.strokes.every(s => exact(s, ['positions_mm', 'aim']))) throw invalid
  try {
    const trajectory = parseTrajectory({ ...t, generation: { completed: true, forced_close: false, decode_error: null } })
    return { trajectory, pointsSha256: input.pointsSha256, parkFlange }
  } catch { throw invalid }
}

const stages = ['prepare', 'validate', 'transitions', 'parking', 'routes', 'finish'] as const
type Progress = { stage: 'idle' | typeof stages[number] }

function timeoutSeconds() {
  const raw = process.env.SPRAYBOT_PLAN_TIMEOUT_SEC ?? ''
  const value = Number(raw)
  return /^\d+$/.test(raw) && value >= 60 && value <= 3600 ? value : 900
}

// Killing a Python process bypasses TemporaryDirectory.__exit__. Give it an
// isolated parent and reclaim only that exact directory after the child closes.
async function planner(python: string, root: string, stdin: string, res: ServerResponse, progress: Progress) {
  const parent = await realpath(tmpdir())
  const dir = await mkdtemp(join(parent, 'spray-cell-plan-'))
  const created = await lstat(dir, { bigint: true })
  try {
    if (res.destroyed) throw new Failure(499, '已停止规划')
    return await launch(python, root, stdin, res, dir, progress)
  } finally {
    try {
      const current = await lstat(dir, { bigint: true })
      if (dirname(dir) === parent && current.isDirectory() && !current.isSymbolicLink() &&
          current.ino === created.ino && current.dev === created.dev && await realpath(dir) === dir) {
        await rm(dir, { recursive: true, force: true, maxRetries: 4, retryDelay: 100 })
      }
    } catch (error) {
      if ((error as NodeJS.ErrnoException).code !== 'ENOENT') console.warn('本次规划的临时目录未能清理')
    }
  }
}

function launch(python: string, root: string, stdin: string, res: ServerResponse, dir: string, progress: Progress): Promise<Buffer> {
  return new Promise((resolvePlan, reject) => {
    const seconds = timeoutSeconds()
    const limit = seconds % 60 === 0 ? (seconds / 60) + ' 分钟' : seconds + ' 秒'
    const child = childProcess.spawn(python, ['-B', 'bridge/plan.py', root], {
      windowsHide: true, shell: false,
      env: {
        ...process.env, SPRAYBOT_PLAN_TIMEOUT_SEC: String(seconds),
        PYTHONUTF8: '1', PYTHONIOENCODING: 'utf-8', TMP: dir, TEMP: dir, TMPDIR: dir,
      },
    })
    const output: Buffer[] = []
    let failure: Failure | undefined, bytes = 0, partial = '', lastError = ''
    const stop = (error: Failure) => {
      failure ??= error
      if (!child.killed) child.kill('SIGKILL')
    }
    const disconnect = () => stop(new Failure(499, '已停止规划'))
    const timer = setTimeout(() => stop(new Failure(504, '本机规划超过 ' + limit + '，已停止')), seconds * 1000)
    res.once('close', disconnect)
    child.on('error', () => { failure ??= new Failure(503, '无法启动规划进程，请检查 SPRAYBOT_PYTHON') })
    child.stdin.on('error', () => { /* An early process exit can close stdin first. */ })
    // Pipe chunks may split a stage line or contain several lines. Keep stderr private.
    function readLine(line: string) {
      const stage = stages.find(name => line === 'SPRAY_STAGE:' + name)
      if (stage) progress.stage = stage
      else if (line.trim() && !line.includes('SPRAY_STAGE')) lastError = line.trim()
    }
    child.stderr.setEncoding('utf8').on('data', (chunk: string) => {
      const lines = (partial + chunk).split(/[\r\n]/)
      partial = lines.pop()!.slice(0, 4096)
      lines.forEach(readLine)
    })
    child.stdout.on('data', (chunk: Buffer) => {
      if (failure) return
      bytes += chunk.length
      if (bytes > 64 * MiB) return stop(new Failure(502, '本机规划结果过大'))
      output.push(chunk)
    })
    child.on('close', code => {
      clearTimeout(timer)
      res.removeListener('close', disconnect)
      if (failure) return reject(failure)
      if (code !== 0) {
        readLine(partial)
        const safe = lastError && !/[\\/\x00-\x1f]/.test(lastError) ? lastError.slice(0, 200) : '本机规划失败，请检查依赖、资产和轨迹'
        return reject(new Failure(422, safe))
      }
      const raw = Buffer.concat(output)
      try {
        if (object(JSON.parse(raw.toString('utf8')))) return resolvePlan(raw)
      } catch { /* Suppress process output and local paths. */ }
      reject(new Failure(502, '本机规划未返回有效 JSON'))
    })
    child.stdin.end(stdin)
  })
}

export function cellGateway(options: { root?: string; python?: string } = {}): Connect.NextHandleFunction {
  const roots = ['../../Spraybot-IDE-20261127', '../Spraybot-IDE-20261127']
  const root = resolve(options.root ?? process.env.SPRAYBOT_ROOT ?? roots.find(p => existsSync(join(p, scenes))) ?? roots[0])
  const venv = ['.venv/Scripts/python.exe', '.venv/bin/python'].find(p => existsSync(p))
  const python = options.python ?? process.env.SPRAYBOT_PYTHON ?? (venv ? resolve(venv) : 'python')
  const progress: Progress = { stage: 'idle' }
  return async (req, res, next) => {
    const route = req.url ?? ''
    if (!route.startsWith('/cell/')) return next()
    res.setHeader('cache-control', 'no-store')
    res.setHeader('content-type', 'application/json; charset=utf-8')
    res.setHeader('x-content-type-options', 'nosniff')
    try {
      const { host, origin } = req.headers
      if (!['127.0.0.1', '::1', '::ffff:127.0.0.1'].includes(req.socket.remoteAddress ?? '') ||
          !host || !/^(127\.0\.0\.1|localhost)(:\d+)?$/.test(host) ||
          (origin && origin !== 'http://' + host) ||
          (req.headers['sec-fetch-site'] && req.headers['sec-fetch-site'] !== 'same-origin')) {
        throw new Failure(403, '仅允许本机同源请求')
      }
      const file = assets.get(route)
      if (req.method === 'GET' && file) {
        const bytes = await asset(root, file)
        if (!file.endsWith('.json')) res.setHeader('content-type', 'application/octet-stream')
        res.end(bytes)
      } else if (req.method === 'GET' && route === '/cell/config') {
        res.end(JSON.stringify(await config(root)))
      } else if (req.method === 'GET' && route === '/cell/progress') {
        res.end(JSON.stringify({ stage: progress.stage }))
      } else if (req.method === 'POST' && route === '/cell/plan') {
        if (progress.stage !== 'idle') throw new Failure(409, '本机规划正在运行')
        progress.stage = 'prepare'
        try {
          const input = await readPlan(req)
          if (input.pointsSha256 !== (await config(root)).pointsSha256) {
            throw new Failure(409, '规划仅支持已绑定的椅子样例点云')
          }
          if (!res.destroyed) res.end(await planner(python, root, JSON.stringify(input), res, progress))
        } finally { progress.stage = 'idle' }
      } else throw new Failure(404, '未知工位接口')
    } catch (e) {
      if (res.destroyed) return
      res.statusCode = e instanceof Failure ? e.status : 500
      res.end(JSON.stringify({ error: e instanceof Failure ? e.message : '工位数据读取或规划失败' }))
    }
  }
}
