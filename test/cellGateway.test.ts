import assert from 'node:assert/strict'
import childProcess from 'node:child_process'
import { createHash } from 'node:crypto'
import { once } from 'node:events'
import { mkdtemp, mkdir, rm, symlink, writeFile } from 'node:fs/promises'
import { createServer } from 'node:http'
import { tmpdir } from 'node:os'
import { dirname, join, resolve } from 'node:path'
import { test, type TestContext } from 'node:test'
import { cellGateway } from '../bridge/gateway.ts'

const digest = (text: string) => createHash('sha256').update(text).digest('hex')
const body = {
  trajectory: {
    stroke_count: 1, point_count: 2,
    strokes: [{ positions_mm: [[1, 2, 3], [1, 20, 3]], aim: [[0, 0, 1], [0, 0, 1]] }],
  },
  pointsSha256: digest('points'),
}
const scene = {
  robot: 'GR6100-1700-1', units: 'mm',
  workpiece_mesh: '/fixture/test-workpieces/Chair/Chair_00072/workpiece.obj',
  turntable_mesh: '/fixture/examples/Chair_00072/turntable.obj',
  turntable_installation: { distance_mm: 1400, height_mm: 876, robot_riser_mm: 1050, mount_yaw_deg: -90 },
}
const matrix = (x: number, y: number, z: number) => [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]
const robotDir = 'results/dayan/Chair_00072/robot'
const samples = 'docs/spray-api-v1/examples'

// Keep tests independent of the real delivery, Python installation and robot.
async function fixture(t: TestContext, empty = false) {
  const root = await mkdtemp(join(resolve(tmpdir()), 'spray-cell-'))
  const gateway = cellGateway({ root, python: 'fixture-python' })
  const server = createServer((req, res) => gateway(req, res, () => res.writeHead(204).end()))
  t.after(async () => {
    server.close()
    server.closeAllConnections()
    assert.equal(dirname(root), resolve(tmpdir()))
    await rm(root, { recursive: true, force: true })
  })
  async function write(file: string, data: string | object) {
    await mkdir(dirname(join(root, file)), { recursive: true })
    await writeFile(join(root, file), typeof data === 'string' ? data : JSON.stringify(data))
  }
  if (!empty) {
    await write(robotDir + '/scene.json', scene)
    await write(robotDir + '/planned-scene.json', {
      ...scene, flange_from_tcp: matrix(-25, -1, 206),
      base_from_workpiece_by_stroke: { '0w0': matrix(1400, 0, 303.5), '1': matrix(1400, 0, 303.5) },
    })
    await write(samples + '/points.npy', 'points')
    await write(samples + '/metadata.json', { workpieceId: 'Chair_00072', unit: 'mm', pointsSha256: body.pointsSha256 })
    await write(samples + '/trajectory.json', body.trajectory)
    await write('test-workpieces/Chair/Chair_00072/workpiece.obj', 'workpiece')
    await write('examples/Chair_00072/turntable.obj', 'table')
    await write('robotsim/assets/GR6100-1700-1/tool_camera.obj', 'camera')
  }
  server.listen(0, '127.0.0.1')
  await once(server, 'listening')
  const address = server.address()
  assert.ok(address && typeof address !== 'string')
  const url = 'http://127.0.0.1:' + address.port
  const get = (path: string, init?: RequestInit) => fetch(url + path, init)
  const plan = (value: unknown, signal?: AbortSignal) => get('/cell/plan', {
    method: 'POST', headers: { origin: url, 'content-type': 'application/json' }, body: JSON.stringify(value), signal,
  })
  const progress = async () => (await get('/cell/progress')).json()
  return { root, get, write, plan, progress }
}

test('cell config returns the bound model and local translation without filesystem paths', async t => {
  const { get, write } = await fixture(t)
  const config = await get('/cell/config')
  assert.equal(config.status, 200)
  assert.deepEqual(await config.json(), {
    robot: scene.robot, distance: 1400, height: 876, riser: 1050, mountYaw: -90,
    tcp: [-25, -1, 206], origin: [1400, 0, 303.5],
    pointsSha256: digest('points'), workpieceSha256: digest('workpiece'),
  })
  for (const [file, expected] of [['points.npy', 'points'], ['turntable.obj', 'table'],
    ['workpiece.obj', 'workpiece'], ['tool_camera.obj', 'camera']]) {
    const response = await get('/cell/asset/' + file)
    assert.equal(response.headers.get('cache-control'), 'no-store')
    assert.equal(await response.text(), expected)
  }
  assert.deepEqual(await (await get('/cell/asset/trajectory.json')).json(), body.trajectory)
  await write(samples + '/points.npy', 'different')
  assert.equal((await get('/cell/config')).status, 422)
  await write(samples + '/points.npy', 'points')
  await write(robotDir + '/scene.json', { ...scene, robot: 'other' })
  assert.equal((await get('/cell/config')).status, 422)
})

test('cell routes require local origin, fixed assets and an actual delivery', async t => {
  const { get, root, write } = await fixture(t, true)
  assert.equal((await get('/elsewhere')).status, 204)
  const config = await get('/cell/config')
  assert.equal(config.status, 404)
  assert.ok(!(await config.text()).includes(root))
  assert.equal((await get('/cell/config', { headers: { origin: 'http://localhost:1' } })).status, 403)
  assert.equal((await get('/cell/config', { headers: { 'sec-fetch-site': 'cross-site' } })).status, 403)
  assert.equal((await get('/cell/progress', { headers: { origin: 'http://localhost:1' } })).status, 403)
  assert.equal((await get('/cell/progress', { method: 'POST' })).status, 404)
  assert.equal((await get('/cell/progress?debug=1')).status, 404)
  await write('robotsim/assets/GR6100-1700-1/tool_private.obj', 'private')
  await write('robotsim/assets/GR6100-1700-1/workrange.obj', 'private')
  for (const path of ['workrange.obj', 'tool_private.obj', 'tool.obj?file=config.json', '..%2fscene.json', 'metadata.json']) {
    assert.equal((await get('/cell/asset/' + path)).status, 404)
  }
  assert.equal((await get('/cell/plan')).status, 404)
  await write('unrelated/points.npy', 'private')
  await mkdir(join(root, samples, '..'), { recursive: true })
  await symlink(join(root, 'unrelated'), join(root, samples), 'junction')
  assert.equal((await get('/cell/asset/points.npy')).status, 404)
})

test('reject invalid digests, request keys, counts and vectors before starting a planner', async t => {
  const { get, plan } = await fixture(t)
  const spawn = t.mock.method(childProcess, 'spawn', () => { throw new Error('planner should not start') })
  const trajectory = body.trajectory
  const stroke = trajectory.strokes[0]
  for (const invalid of [
    { ...body, root: 'other' }, { ...body, pointsSha256: 'bad' },
    ...[null, [], [0, 1], [1, 2, 3, 4], [true, 0, 1], ['100', 20, 30], [0, NaN, 1], { x: 1, y: 2, z: 3 }]
      .map(parkFlange => ({ ...body, parkFlange })),
    { ...body, parkFlange: [600, 0, 1450], extra: 'unknown' },
    { ...body, trajectory: { ...trajectory, generation: {} } },
    { ...body, trajectory: { ...trajectory, point_count: 10001 } },
    { ...body, trajectory: { stroke_count: 501, point_count: 1002, strokes: Array(501).fill(stroke) } },
    { ...body, trajectory: { ...trajectory, strokes: [{ ...stroke, file: 'ignored' }] } },
    { ...body, trajectory: { ...trajectory, strokes: [{ ...stroke, aim: [[0, 0, 2], [1, 0, 0]] }] } },
  ]) assert.equal((await plan(invalid)).status, 400)
  assert.equal((await plan({ ...body, pointsSha256: digest('wrong') })).status, 409)
  assert.equal((await get('/cell/plan', { method: 'POST', body: '{}' })).status, 415)
  assert.equal((await get('/cell/plan', { method: 'POST' })).status, 413)
  assert.equal(spawn.mock.callCount(), 0)
})

test('planner has fixed arguments, JSON stdin and a sanitized last error line', async t => {
  const { plan, root, progress } = await fixture(t)
  const run = childProcess.spawn
  const scripts = [
    "process.stdin.pipe(process.stdout)",
    "process.stdin.pipe(process.stdout)",
    "console.error('轨迹不可达'); console.error('SPRAY_STAGE:finish'); process.exitCode = 1",
    "console.error('/private/delivery/config.json'); process.exitCode = 1",
    "process.stderr.write('SPRAY_STAGE:internal'); process.exitCode = 1",
    "console.log('not JSON')",
  ]
  const mock = t.mock.method(childProcess, 'spawn', () => run(process.execPath, ['-e', scripts.shift()!], { windowsHide: true }))
  const result = await plan(body)
  assert.equal(result.status, 200)
  assert.deepEqual(await result.json(), body)
  assert.deepEqual(await progress(), { stage: 'idle' })
  const configured = { ...body, parkFlange: [604.5, -80, 0] }
  assert.deepEqual(await (await plan(configured)).json(), configured)
  assert.deepEqual(mock.mock.calls[0].arguments.slice(0, 2), ['fixture-python', ['-B', 'bridge/plan.py', root]])
  assert.deepEqual(await (await plan(body)).json(), { error: '轨迹不可达' })
  const hidden = await plan(body)
  assert.equal(hidden.status, 422)
  assert.ok(!(await hidden.text()).includes('private'))
  const malformed = await plan(body)
  assert.equal(malformed.status, 422)
  assert.doesNotMatch(await malformed.text(), /SPRAY_STAGE|internal/)
  assert.equal((await plan(body)).status, 502)
  assert.deepEqual(await progress(), { stage: 'idle' })
})

test('only allowlisted planner stages are public, and disconnect releases the task', { timeout: 6000 }, async t => {
  const { plan, progress } = await fixture(t)
  const run = childProcess.spawn
  let ready!: () => void
  const spawned = new Promise<void>(resolve => { ready = resolve })
  let child!: childProcess.ChildProcess
  t.mock.method(childProcess, 'spawn', () => {
    child = run(process.execPath, ['-e', 'setTimeout(() => {}, 15000)'], { windowsHide: true })
    ready()
    return child
  })
  t.after(() => { if (child && !child.killed) child.kill() })
  const controller = new AbortController()
  const pending = plan(body, controller.signal)
  await spawned
  const closed = once(child, 'close')
  assert.deepEqual(await progress(), { stage: 'prepare' })
  child.stderr!.emit('data', 'SPRAY_STA')
  child.stderr!.emit('data', 'GE:validate\r\nSPRAY_STAGE:transitions\nSPRAY_STAGE:parking\n')
  assert.deepEqual(await progress(), { stage: 'parking' })
  child.stderr!.emit('data', 'SPRAY_STAGE:idle\nSPRAY_STAGE:/private/plan\nlog SPRAY_STAGE:finish\n')
  assert.equal((await plan(body)).status, 409)
  assert.deepEqual(await progress(), { stage: 'parking' })
  child.stderr!.emit('data', 'SPRAY_STAGE:rou')
  child.stderr!.emit('data', 'tes\n')
  assert.deepEqual(await progress(), { stage: 'routes' })
  controller.abort()
  await assert.rejects(pending, { name: 'AbortError' })
  await closed
  assert.ok(child.killed)
  // The gateway releases its lock after the planning scratch directory is reclaimed.
  for (let i = 0; i < 50 && (await progress()).stage !== 'idle'; i++) {
    await new Promise(resolve => setTimeout(resolve, 10))
  }
  assert.deepEqual(await progress(), { stage: 'idle' })
})

test('planner timeout uses validated seconds for both the child and HTTP 504', { timeout: 10000 }, async t => {
  const { plan, progress } = await fixture(t)
  const key = 'SPRAYBOT_PLAN_TIMEOUT_SEC'
  const original = process.env[key]
  t.after(() => {
    if (original === undefined) delete process.env[key]
    else process.env[key] = original
  })
  const run = childProcess.spawn
  const seen: string[] = []
  t.mock.method(childProcess, 'spawn', (_cmd: string, _args: string[], options: childProcess.SpawnOptions) => {
    seen.push(options.env![key]!)
    return run(process.execPath, ['-e', "setTimeout(() => console.log('{}'), 500)"], { windowsHide: true })
  })
  // Accelerate only the expected hard timeout, leaving request and cleanup timers alone.
  const schedule = globalThis.setTimeout
  let expected = 0
  t.mock.method(globalThis, 'setTimeout', (fn: () => void, delay: number, ...args: unknown[]) =>
    schedule(fn, delay === expected ? 5 : delay, ...args))
  for (const [input, seconds] of [[undefined, 900], ['59', 900], ['3601', 900], ['90.5', 900],
    ['60', 60], ['125', 125], ['3600', 3600]] as const) {
    if (input === undefined) delete process.env[key]
    else process.env[key] = input
    expected = seconds * 1000
    const response = await plan(body)
    assert.equal(response.status, 504)
    assert.equal(seen.at(-1), String(seconds))
    const limit = seconds % 60 ? seconds + ' 秒' : (seconds / 60) + ' 分钟'
    assert.deepEqual(await response.json(), { error: '本机规划超过 ' + limit + '，已停止' })
    assert.deepEqual(await progress(), { stage: 'idle' })
  }
})
