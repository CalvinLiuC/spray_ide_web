import assert from 'node:assert/strict'
import { createHash } from 'node:crypto'
import test from 'node:test'
import { bounds, readDraft, revision } from '../src/draft.ts'
import type { SprayDraft } from '../src/draft.ts'
import { encodeNpy } from '../src/demo.ts'
import { parseCloud } from '../src/inference.ts'
import { planMotion } from '../src/motion.ts'
import { demoRobot } from '../src/robot.ts'

const cloud = await parseCloud(encodeNpy(Float32Array.from({ length: 48 }, (_, i) => i - 20)))
const frame = '工件系-1'
const draft: SprayDraft = {
  schema: 'spray-draft/1', cloudSha: cloud.sha, frameId: frame, workpieceId: '面板-010', source: '推理服务',
  trajectory: {
    stroke_count: 1, point_count: 2,
    strokes: [{ positions_mm: [[2, 3, 100], [2, 5, 100]], aim: [[0, 0, -1], [0, 0, -1]] }],
  },
  settings: {
    speed: 200, travelSpeed: 300, clearance: 40, rollDeg: -10, leadMs: 5,
    lagMs: 7, tcpOffset: [10, 0, 150], externalAxisDeg: -90,
  },
  deposition: { width: 300, range: 250, stepMs: 50, threshold: .05 },
  robot: demoRobot,
}

test('绑定 NPY 和工件系，仅还原可编辑输入，不沿用任何外部结果', () => {
  const raw = JSON.parse(JSON.stringify({
    ...draft,
    motion: { duration: -1, poses: [] }, receipt: { jobId: 'forged' },
    meshSha: 'fake', mesh: {}, review: { robotReady: true }, diagnostics: { passed: true },
    settings: { ...draft.settings, trusted: true },
    trajectory: { ...draft.trajectory, report: { passed: true } },
  }))
  const loaded = readDraft(raw, cloud, frame)
  assert.deepEqual(loaded, { ...draft, source: '本地草稿' })
  raw.trajectory.strokes[0].aim[0][0] = 10
  raw.robot.links[0][2] = 0
  raw.settings.tcpOffset[2] = 0
  assert.deepEqual(loaded.trajectory, draft.trajectory)
  assert.deepEqual(loaded.settings, draft.settings)
  assert.deepEqual(loaded.robot, draft.robot)
  assert.ok(planMotion(loaded.trajectory, loaded.settings).duration > 0)
})

test('工位草稿恢复首选法兰位置，使用当前配置并丢弃历史泊位和规划结果', () => {
  const config: NonNullable<SprayDraft['station']>['config'] = {
    robot: 'GR6100-1700-1', distance: 1400, height: 876, riser: 1050, mountYaw: -90,
    origin: [1400, 0, 303.5], tcp: [-25, -1, 206], pointsSha256: cloud.sha, workpieceSha256: 'a'.repeat(64),
  }
  const station = {
    mode: 'chair-1700', config: { robot: 'forged' }, parkFlange: [600.3, 0, -70],
    plan: { park: { source: 'search', flange: [450, 200, 1250] } },
  }
  const raw = { ...draft, station, meshSha: config.workpieceSha256 }
  const restored = readDraft(raw, cloud, frame, config)
  station.parkFlange[0] = 999
  assert.deepEqual(restored.station, { mode: 'chair-1700', config, parkFlange: [600.3, 0, -70] })
  assert.equal(restored.robot, undefined)
  const previous = { ...raw, station: { mode: station.mode, plan: station.plan } }
  assert.equal(readDraft(previous, cloud, frame, config).station?.parkFlange, undefined)
  for (const parkFlange of [null, [], [1, 2], [0, 1, 2, 3], ['600', 0, 0], [0, Infinity, 0], [0, NaN, 1]]) {
    assert.throws(() => readDraft({ ...raw, station: { ...station, parkFlange } }, cloud, frame, config), /泊位/)
  }
  assert.throws(() => readDraft(raw, cloud, frame), /工位/)
  assert.throws(() => readDraft(draft, cloud, frame, config), /工位/)
  assert.throws(() => readDraft({ ...raw, meshSha: 'other' }, cloud, frame, config), /网格/)
})

test('拒绝错配的点云、工件坐标系、未知格式、缺失工件和无效轨迹', () => {
  assert.throws(() => readDraft(null, cloud, frame), /spray-draft/)
  assert.throws(() => readDraft({ ...draft, schema: 'spray-draft/2' }, cloud, frame), /spray-draft/)
  assert.throws(() => readDraft({ ...draft, cloudSha: '0'.repeat(64) }, cloud, frame), /点云/)
  assert.throws(() => readDraft(draft, cloud, '工件系-2'), /坐标系/)
  assert.throws(() => readDraft({ ...draft, workpieceId: ' ' }, cloud, frame), /工件标识/)
  const invalid = structuredClone(draft)
  invalid.trajectory.strokes[0].aim[0][2] = 0
  assert.throws(() => readDraft(invalid, cloud, frame), /喷向/)
  const trajectory = { ...draft.trajectory, generation: { completed: false } }
  assert.throws(() => readDraft({ ...draft, trajectory }, cloud, frame), /未正常完成/)
})

test('参数不接受隐式转换、非有限数、缺项或越界值，机械臂重新校验', () => {
  for (const patch of [
    { speed: '100' }, { travelSpeed: 0 }, { leadMs: -1 }, { clearance: NaN },
    { rollDeg: null }, { externalAxisDeg: undefined }, { tcpOffset: [0, 1] },
    { tcpOffset: [0, 1, Infinity] },
  ]) {
    assert.throws(() => readDraft({ ...draft, settings: { ...draft.settings, ...patch } }, cloud, frame))
  }
  for (const patch of [{ width: 0 }, { range: 0 }, { stepMs: -1 }, { threshold: 1.01 }, { threshold: -1 }]) {
    assert.throws(() => readDraft({ ...draft, deposition: { ...draft.deposition, ...patch } }, cloud, frame))
  }
  const robot = { ...demoRobot, seed: [0, 0, 0] }
  assert.throws(() => readDraft({ ...draft, robot }, cloud, frame), /起始角度/)
})

test('版本摘要按键名递归排序，保留数组顺序及有效值，输出完整 SHA-256', async () => {
  const input = { z: 1, a: { text: '工件', data: [2, 1] } }
  const sorted = { a: { data: [2, 1], text: '工件' }, z: 1 }
  const digest = createHash('sha256').update(JSON.stringify(sorted)).digest('hex')
  assert.equal(await revision(input), digest)
  assert.equal(await revision(sorted), digest)
  sorted.a.data.reverse()
  assert.notEqual(await revision(sorted), digest)
  const motion = planMotion(draft.trajectory, draft.settings)
  const id = await revision({ motion, settings: draft.settings })
  assert.equal(await revision({ settings: draft.settings, motion }), id)
  motion.poses[0].sprayOn = !motion.poses[0].sprayOn
  assert.notEqual(await revision({ settings: draft.settings, motion }), id)
  await assert.rejects(revision({ x: NaN }), /JSON/)
  await assert.rejects(revision([undefined]), /JSON/)
  const cyclic: unknown[] = []
  cyclic.push(cyclic)
  await assert.rejects(revision(cyclic), /循环/)
})

test('包围盒中心由各轴极值决定，拒绝空数据、残缺或非有限坐标', () => {
  const xyz = new Float32Array([-5, 5, 10, -4, 10, 10, 15, -4, 10])
  assert.deepEqual(bounds(xyz), { min: [-5, -4, 10], max: [15, 10, 10], center: [5, 3, 10] })
  assert.throws(() => bounds(new Float32Array()), /XYZ/)
  assert.throws(() => bounds(new Float32Array(4)), /XYZ/)
  assert.throws(() => bounds(new Float32Array([1, 2, NaN])), /有限/)
})
