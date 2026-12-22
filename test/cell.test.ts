import assert from 'node:assert/strict'
import test from 'node:test'
import type { TestContext } from 'node:test'
import { setImmediate as flush } from 'node:timers/promises'
import { requestPlan, timeCell } from '../src/cell.ts'
import type { CellConfig, NativePlan } from '../src/cell.ts'
import { exportEps, sampleMotion } from '../src/motion.ts'
import { simulate } from '../src/deposition.ts'
import type { Trajectory, Vec3 } from '../src/types.ts'

const config: CellConfig = {
  robot: 'GR6100-1700-1', distance: 1400, height: 876.152, riser: 1050, mountYaw: -90,
  origin: [1400, 0, 303.5], tcp: [-25.5823, -.9602, 206.1415], pointsSha256: '0'.repeat(64),
  workpieceSha256: '1'.repeat(64),
}
const source: Trajectory = {
  stroke_count: 3, point_count: 6,
  strokes: [0,10,20].map(x => ({ positions_mm: [[x,0,120],[x+5,0,120]], aim: [[0,0,-1],[0,0,-1]] })),
}

function plan(): NativePlan {
  return {
    segments: [2, 0, 1].map((s, i) => ({
      id: String(i), source: s, angle: i === 2 ? 90 : 0, origin: config.origin,
      samples: source.strokes[s].positions_mm.map((p, point) => ({
        position: p, quaternion: [1,0,0,0], joints: [i*40+point*5,0,0,0,0,0], point, issues: [],
      })),
    })),
    transitions: [
      { boundary: 1, mode: 'retreat', min_clear: 42, waypoints: [[20,-4,0,0,0,0]] },
      { boundary: 2, mode: 'angle', min_clear: null, waypoints: [] },
    ],
    retained: 6, sourceCount: 6, screening: [], collisionChecked: false, maxError: .01,
    mountYawDeg: -90, tcpOffset: config.tcp,
  }
}

test('编排采用工件局部 TCP，按执行顺序保留映射，并独立跟随转台角度', () => {
  const { motion, groups, unplanned } = timeCell(config, source, plan(), 100)
  assert.equal(unplanned, 1)
  assert.equal(motion.sprayLength, 15)
  assert.deepEqual(groups.map(g => [g.angle,g.count]), [[0,2],[90,1]])
  const [p0,p1,p2,p3,p4] = motion.poses
  assert.deepEqual(p0.position,[20,0,120])
  assert.deepEqual(p0.aim,[0,0,-1])
  assert.equal(p0.stroke,2)
  assert.equal(p1.time,.05)
  assert.equal(p0.cell?.joints[0],0)
  const via = sampleMotion(motion,(p1.time+p2.time)/2)
  assert.equal(via.sprayOn,false)
  assert.equal(via.cell?.boundary,'retreat')
  assert.deepEqual(via.cell?.joints,[20,-4,0,0,0,0])
  const gap = sampleMotion(motion,(p3.time+p4.time)/2)
  assert.equal(gap.sprayOn,false)
  assert.equal(gap.externalAxisDeg, p3.externalAxisDeg)
  assert.equal(p4.externalAxisDeg, 90)
  assert.deepEqual(gap.position,p3.position)
  assert.equal(motion.poses.at(-1)?.sprayOn,false)
  assert.throws(() => exportEps(motion), /变位机/)
})

test('无过渡结果时禁止虚构直连，保持关枪，转场不计入沉积', () => {
  const unplanned = plan()
  delete unplanned.transitions
  const plain = timeCell(config, source, unplanned, 100)
  assert.equal(plain.unplanned,2)
  assert.equal(plain.motion.poses[1].cell?.boundary,'unchecked')
  const params = {width: 120, range: 200, threshold: .1, stepMs: 110}
  const cloud = new Float32Array([0,0,0,20,0,0])
  const calc = (p: NativePlan) => simulate(timeCell(config,source,p,100).motion,cloud,params)
  assert.deepEqual(calc(unplanned).values, calc(plan()).values)
})

test('阻止错误工位、失配工具及损坏的原生执行段进入回放', () => {
  const run = (p: NativePlan) => timeCell(config,source,p,100)
  assert.throws(() => run({...plan(),mountYawDeg:0}))
  assert.throws(() => run({...plan(),tcpOffset:[0,0,150]}))
  assert.throws(() => run({...plan(),sourceCount:10}))
  const bad = plan()
  bad.segments[1].origin = [1400,0,-100] as Vec3
  assert.throws(() => run(bad))
  const broken = plan()
  broken.segments[2].samples[0].joints[3] = NaN
  assert.throws(() => run(broken))
})

function withPark() {
  const native = plan()
  const joints = [0, -5, -20, 0, 0, 0]
  native.park = { source: 'default', flange: [900, 140, 745], joints, workpieceMm: 56, selfMm: 89 }
  for (const s of native.segments) {
    s.entry = [[...joints], [0, -5, -10, 0, 0, 0], [...s.samples[0].joints]]
    s.exit = [[...s.samples.at(-1)!.joints], [...joints]]
  }
  return native
}

test('泊位请求只在手动填写时发送有限三维法兰坐标', async t => {
  const requests: Record<string, unknown>[] = []
  t.mock.method(globalThis, 'fetch', async (_url: string, init: RequestInit) => {
    requests.push(JSON.parse(String(init.body)))
    return Response.json(plan())
  })
  const signal = new AbortController().signal
  await requestPlan(config, source, signal)
  await requestPlan(config, source, signal, [650, 0, 820])
  await assert.rejects(requestPlan(config, source, signal, [650, NaN, 820]), /泊位/)
  assert.deepEqual(requests, [
    { trajectory: source, pointsSha256: config.pointsSha256 },
    { trajectory: source, pointsSha256: config.pointsSha256, parkFlange: [650, 0, 820] },
  ])
})

function progressFixture(t: TestContext, probe: (signal: AbortSignal) => Promise<Response>) {
  t.mock.timers.enable({ apis: ['setInterval', 'setTimeout'] })
  let now = 0, posts = 0
  t.mock.method(performance, 'now', () => now)
  const messages: string[] = [], urls: string[] = []
  const controller = new AbortController()
  let respond!: (r: Response) => void
  const reply = new Promise<Response>(resolve => { respond = resolve })
  t.mock.method(globalThis, 'fetch', async (url: string, init: RequestInit) => {
    urls.push(url)
    if (url === '/cell/plan') {
      posts++
      return reply
    }
    return probe(init.signal!)
  })
  const pending = requestPlan(config, source, controller.signal, undefined, x => messages.push(x))
  async function tick(ms: number) {
    now += ms
    t.mock.timers.tick(ms)
    await flush()
  }
  return { messages, urls, controller, pending, respond, tick, posts: () => posts }
}

test('编排进度每 3 秒读取，未知、失联或空闲阶段不干扰主请求', async t => {
  const steps = ['prepare', 'validate', 'transitions', 'parking', 'routes', 'finish', 'idle', 'unsupported']
  const fixture = progressFixture(t, async () => {
    if (!steps.length) throw new Error('进度接口不可用')
    return Response.json({ stage: steps.shift() })
  })
  await fixture.tick(2000)
  assert.deepEqual(fixture.urls, ['/cell/plan'])
  assert.match(fixture.messages.at(-1)!, /已用 2 秒/)
  await fixture.tick(1000)
  assert.match(fixture.messages.at(-1)!, /准备工位.*3 秒/)
  for (const text of ['检查关节', '段间过渡', '转台间隙', '进出泊位', '整理规划结果', '等待规划结果']) {
    await fixture.tick(3000)
    assert.ok(fixture.messages.at(-1)?.includes(text))
  }
  await fixture.tick(3000)
  await fixture.tick(3000)
  assert.match(fixture.messages.at(-1)!, /已用 27 秒/)
  assert.ok(!fixture.messages.join('').includes('unsupported'))
  assert.equal(fixture.urls.filter(url => url === '/cell/progress').length, 9)
  assert.equal(fixture.posts(), 1)
  fixture.respond(Response.json(plan()))
  assert.deepEqual(await fixture.pending, plan())
  const count = fixture.messages.length
  await fixture.tick(6000)
  assert.equal(fixture.messages.length, count)
})

for (const outcome of ['完成', '失败', '取消']) {
  test('编排' + outcome + '时清理进度轮询并忽略迟到响应', async t => {
    let signal!: AbortSignal, release!: (result: Response) => void
    const delayed = new Promise<Response>(resolve => { release = resolve })
    const fixture = progressFixture(t, async s => { signal = s; return delayed })
    await fixture.tick(3000)
    assert.equal(signal.aborted, false)
    if (outcome === '取消') fixture.controller.abort()
    if (outcome === '失败') fixture.respond(Response.json({ error: '编排异常' }, { status: 422 }))
    else fixture.respond(Response.json(plan()))
    if (outcome === '完成') await fixture.pending
    if (outcome === '失败') await assert.rejects(fixture.pending, /编排异常/)
    if (outcome === '取消') await assert.rejects(fixture.pending, { name: 'AbortError' })
    assert.equal(signal.aborted, true)
    const count = fixture.messages.length
    release(Response.json({ stage: 'parking' }))
    await fixture.tick(6000)
    assert.equal(fixture.messages.length, count)
    assert.deepEqual(fixture.urls, ['/cell/plan', '/cell/progress'])
  })
}

test('迟缓的进度接口不会并发或阻止编排完成', async t => {
  let slow!: AbortSignal
  const fixture = progressFixture(t, signal => {
    slow = signal
    return new Promise(() => {})
  })
  await fixture.tick(3000)
  await fixture.tick(6000)
  assert.equal(slow.aborted, true)
  assert.deepEqual(fixture.urls, ['/cell/plan', '/cell/progress'])
  fixture.respond(Response.json(plan()))
  await fixture.pending
})

test('首尾经过泊位，换角仅转台移动，分组与风险记录落在喷涂段', () => {
  const native = withPark()
  const parked = native.park!.joints
  native.segments[2].samples[0].issues.push('测试风险')
  const { motion, unplanned, report, groups } = timeCell(config, source, native, 100)
  const { poses } = motion
  assert.equal(unplanned, 0)
  assert.equal(poses[0].time, 0)
  assert.deepEqual(poses[0].cell!.joints, parked)
  assert.equal(poses[0].cell!.boundary, 'fromPark')
  assert.equal(poses.at(-2)!.cell!.boundary, 'toPark')
  assert.deepEqual(poses.at(-1)!.cell!.joints, parked)
  assert.equal(poses.at(-1)!.time, motion.duration)
  assert.equal(poses.at(-1)!.sprayOn, false)
  assert.ok(poses.every((p, i) => !i || p.time > poses[i - 1].time))
  assert.ok(poses.every(p => !p.cell!.boundary || !p.sprayOn))
  assert.deepEqual(sampleMotion(motion, poses[1].time / 2).cell!.joints, [0, -5, -15, 0, 0, 0])
  const index = poses.findIndex(p => p.cell!.boundary === 'rotate')
  assert.equal(poses[index - 1].cell!.boundary, 'toPark')
  assert.equal(poses[index + 1].cell!.boundary, 'fromPark')
  assert.equal(poses[index + 1].externalAxisDeg, 90)
  for (const fraction of [0, .25, .5, .75, 1]) {
    const q = sampleMotion(motion, poses[index].time + fraction * 2)
    assert.deepEqual(q.cell!.joints, parked)
    assert.equal(q.sprayOn, false)
    assert.ok(Math.abs(q.externalAxisDeg - fraction * 90) < 1e-9)
  }
  assert.equal(report.samples.length, source.point_count)
  assert.deepEqual(report.samples[4].issues, ['测试风险'])
  assert.deepEqual(groups.map(g => g.start), [report.samples[0].time, report.samples[4].time])
  for (const group of groups) {
    const first = sampleMotion(motion, group.start)
    assert.equal(first.sprayOn, true)
    assert.equal(first.externalAxisDeg, group.angle)
    assert.equal(sampleMotion(motion, group.start - .0001).sprayOn, false)
  }
})

test('同角度泊位衔接不引入转台动作或额外沉积采样', () => {
  const native = withPark()
  native.transitions![0] = { boundary: 1, mode: 'park', min_clear: 0, waypoints: [] }
  const { motion, unplanned } = timeCell(config, source, native, 100)
  assert.equal(unplanned, 0)
  assert.equal(motion.poses.filter(p => p.cell!.boundary === 'rotate').length, 1)
  assert.equal(motion.poses.filter(p => p.cell!.boundary === 'toPark').length, 3)
  assert.equal(motion.sprayLength, 15)
  const cloud = new Float32Array([0, 0, 0, 20, 0, 0])
  const params = { width: 120, range: 200, threshold: .1, stepMs: 50 }
  const reference = simulate(timeCell(config, source, plan(), 100).motion, cloud, params)
  const actual = simulate(motion, cloud, params)
  assert.equal(actual.frames, 3)
  assert.equal(reference.frames, 3)
  assert.deepEqual(actual.values, reference.values)
})

test('进退路径缺失仅跳过对应关枪区间，仍在泊位完成换角', () => {
  for (const missing of ['exit', 'entry', 'both']) {
    const native = withPark()
    if (missing !== 'entry') delete native.segments[1].exit
    if (missing !== 'exit') delete native.segments[2].entry
    const { motion, unplanned } = timeCell(config, source, native, 100)
    assert.equal(unplanned, 1)
    const gaps = motion.poses.filter(p => p.cell!.boundary === 'unchecked')
    assert.equal(gaps.length, missing === 'both' ? 2 : 1)
    for (const gap of gaps) {
      const inside = sampleMotion(motion, gap.time + .25)
      assert.equal(inside.sprayOn, false)
      assert.equal(inside.externalAxisDeg, gap.externalAxisDeg)
      assert.deepEqual(inside.cell!.joints, gap.cell!.joints)
    }
    const rotate = motion.poses.find(p => p.cell!.boundary === 'rotate')!
    assert.deepEqual(sampleMotion(motion, rotate.time + 1).cell!.joints, native.park!.joints)
  }
  const partial = withPark()
  delete partial.segments[0].entry
  delete partial.segments[2].exit
  assert.equal(timeCell(config, source, partial, 100).unplanned, 2)
})

test('拒绝非法泊位、超限关节和未衔接的首尾路径', () => {
  const edits: ((x: NativePlan) => void)[] = [
    x => { x.park!.workpieceMm = Infinity },
    x => { x.park!.workpieceMm = 29.99 },
    x => { x.park!.selfMm = 24.99 },
    x => { x.park!.joints[1] = 136 },
    x => { x.park!.flange[0] = NaN },
    x => { x.segments[0].entry![0][0] = -2 },
    x => { x.segments[2].entry![1][2] = -66 },
    x => { x.segments[2].entry![1][4] = Infinity },
    x => { x.segments[2].entry!.at(-1)![0] = 4 },
    x => { x.segments[1].exit![0][0] = 33 },
    x => { x.segments[2].exit = [] },
  ]
  for (const edit of edits) {
    const native = withPark()
    edit(native)
    assert.throws(() => timeCell(config, source, native, 100), /泊位/)
  }
})
