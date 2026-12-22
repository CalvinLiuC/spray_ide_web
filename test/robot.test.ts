import assert from 'node:assert/strict'
import test from 'node:test'
import { Matrix4, Quaternion, Vector3 } from 'three'
import { planMotion, sampleMotion } from '../src/motion.ts'
import { checkRobot, demoRobot, parseRobot } from '../src/robot.ts'
import type { Vec3 } from '../src/types.ts'

const settings = {
  speed: 200, travelSpeed: 300, clearance: 0, rollDeg: 0, leadMs: 0, lagMs: 0,
  tcpOffset: [0, 0, 150] as Vec3, externalAxisDeg: 0,
}
const min: Vec3 = [-360, -240, 0], max: Vec3 = [360, 240, 72]

function line(a: Vec3, b: Vec3, dir: Vec3 = [0, 0, -1]) {
  return planMotion({
    strokes: [{ positions_mm: [a, b], aim: [dir, dir] }], stroke_count: 1, point_count: 2,
  }, settings)
}

test('六轴配置校验轴向、尺寸、关节限位和初值，导入后与输入对象独立', () => {
  const spec = structuredClone(demoRobot)
  spec.axes[0][2] = 3
  const parsed = parseRobot(spec)
  assert.deepEqual(parsed.axes[0], [0, 0, 1])
  spec.axes[0][2] = 0
  assert.throws(() => parseRobot(spec), /轴向/)
  assert.deepEqual(parsed.axes[0], [0, 0, 1])
  assert.throws(() => parseRobot({ ...demoRobot, radius: -1 }), /半径/)
  assert.throws(() => parseRobot({ ...demoRobot, links: [] }), /六组/)
  assert.throws(() => parseRobot({ ...demoRobot, seed: [0, 0, 900, 0, 0, 0] }), /限位/)
  assert.throws(() => parseRobot({ ...demoRobot, base: [0, NaN, 0] }), /基座/)
})

test('用独立矩阵链核对工件系内所有法兰位姿，包含进退枪、开枪停留及段间关枪转移', () => {
  const dir: Vec3 = [0, 0, -1]
  const motion = planMotion({
    stroke_count: 2, point_count: 4,
    strokes: [
      { positions_mm: [[-315, -180, 145], [315, -180, 145]], aim: [dir, dir] },
      { positions_mm: [[315, 180, 145], [-315, 180, 145]], aim: [dir, dir] },
    ],
  }, { ...settings, rollDeg: 18, clearance: 60, leadMs: 20, lagMs: 30 })
  const { samples, skipped } = checkRobot(motion, demoRobot, min, max)
  assert.equal(skipped, 0)
  assert.ok(motion.poses.every(p => samples.some(s => s.time === p.time)))
  assert.ok(samples.some(s => sampleMotion(motion, s.time).kind === 'transfer'))
  for (const sample of samples) {
    const target = sampleMotion(motion, sample.time)
    assert.deepEqual(sample.issues, [])
    assert.deepEqual(sample.links[0], demoRobot.base)
    const world = new Matrix4().makeTranslation(...demoRobot.base)
    sample.joints.forEach((degrees, i) => {
      const axis = new Vector3(...demoRobot.axes[i])
      world.multiply(new Matrix4().makeRotationAxis(axis, degrees * Math.PI / 180))
      world.multiply(new Matrix4().makeTranslation(...demoRobot.links[i]))
      const point = new Vector3().setFromMatrixPosition(world)
      assert.ok(point.distanceTo(new Vector3(...sample.links[i + 1])) < 1e-6)
    })
    const flange = new Vector3().setFromMatrixPosition(world)
    const rotation = new Quaternion().setFromRotationMatrix(world)
    assert.ok(flange.distanceTo(new Vector3(...target.flange)) <= .25)
    assert.ok(rotation.angleTo(new Quaternion(...target.quaternion)) <= .1 * Math.PI / 180)
  }
})

test('按 45 mm 间隔采样，越限保留候选角度并明确给出问题', () => {
  const arm = structuredClone(demoRobot)
  arm.limits[0] = [-2, 2]
  const { samples } = checkRobot(line([0, 200, 145], [90, 200, 145]), arm, min, max)
  assert.equal(samples.length, 3)
  assert.ok(samples.every(s => s.joints[0] > 2 && s.issues.includes('第 1 轴超限')))
})

test('示教臂伸直且腕部轴线重合时，残差为零仍报告奇异风险', () => {
  const arm = { ...demoRobot, seed: Array(6).fill(0) }
  const p: Vec3 = [600, 0, 360]
  const { samples } = checkRobot(line(p, p, [0, 0, 1]), arm, min, max)
  assert.ok(samples.every(s => s.issues.includes('奇异位形风险')))
})

test('连杆半径参与工件包围盒粗筛，非法包围盒拒绝检查', () => {
  const motion = line([0, 0, 145], [20, 0, 145])
  const a: Vec3 = [-748, -1, -25], b: Vec3 = [-730, 1, 0]
  const hit = checkRobot(motion, demoRobot, a, b)
  assert.ok(hit.samples.every(s => s.issues.some(issue => issue.includes('包围盒'))))
  const free = checkRobot(motion, { ...demoRobot, radius: 0 }, a, b)
  assert.ok(free.samples.every(s => s.issues.length === 0))
  assert.throws(() => checkRobot(motion, demoRobot, b, a), /上下界/)
})

test('退化轴系求解失败须记录逆解未收敛', () => {
  const arm = { ...demoRobot, axes: Array(6).fill([0, 0, 1]) }
  const result = checkRobot(line([0, 0, 145], [1, 0, 145]), arm, min, max)
  assert.ok(result.samples.every(s => s.issues.includes('逆解未收敛')))
})

test('超过计算上限时保留首尾、报告漏检数，超出臂展不会误报成功', () => {
  const motion = line([5000, 0, 145], [455000, 0, 145])
  const { samples, skipped } = checkRobot(motion, demoRobot, min, max)
  assert.equal(samples.length, 2048)
  assert.equal(samples.length + skipped, 10001)
  assert.equal(samples[0].time, 0)
  assert.equal(samples.at(-1)!.time, motion.duration)
  assert.ok(samples.every(s => s.issues.some(issue => issue.includes('臂展'))))
})
