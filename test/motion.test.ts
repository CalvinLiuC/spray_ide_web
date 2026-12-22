import assert from 'node:assert/strict'
import test from 'node:test'
import { Quaternion, Vector3 } from 'three'
import { exportEps, planMotion, sampleMotion } from '../src/motion.ts'
import type { MotionSettings, Trajectory, Vec3 } from '../src/types.ts'

const settings: MotionSettings = {
  speed: 100, travelSpeed: 50, clearance: 5, rollDeg: 0, leadMs: 20, lagMs: 30,
  tcpOffset: [1, 2, 3], externalAxisDeg: -72.5,
}
const bare = { ...settings, clearance: 0, leadMs: 0, lagMs: 0 }
const path: Trajectory = {
  stroke_count: 2, point_count: 4,
  strokes: [
    { positions_mm: [[0, 0, 10], [100, 0, 10]], aim: [[0, 0, 1], [0, 0, 1]] },
    { positions_mm: [[100, 20, 10], [200, 20, 10]], aim: [[0, 0, 1], [0, 0, 1]] },
  ],
}

function close(actual: number, expected: number) {
  assert.ok(Math.abs(actual - expected) < 1e-8, `${actual} ≠ ${expected}`)
}

test('进退枪沿喷向反向偏移，端点停留开枪，跨段始终关枪', () => {
  const motion = planMotion(path, settings)
  const { poses } = motion
  assert.deepEqual(poses.map(p => p.kind), [
    'approach', 'dwell', 'spray', 'dwell', 'retract', 'transfer',
    'approach', 'dwell', 'spray', 'dwell', 'retract', 'dwell',
  ])
  assert.deepEqual(poses.map(p => Number(p.sprayOn)), [0, 1, 1, 1, 0, 0, 0, 1, 1, 1, 0, 0])
  assert.deepEqual(poses[0].position, [0, 0, 5])
  assert.deepEqual(poses[5].position, [100, 0, 5])
  assert.deepEqual(poses[6].position, [100, 20, 5])
  assert.deepEqual(poses.map(p => [p.stroke, p.point]), [
    [0, 0], [0, 0], [0, 0], [0, 1], [0, 1], [0, 1],
    [1, 0], [1, 0], [1, 0], [1, 1], [1, 1], [1, 1],
  ])
  assert.ok(poses.every(p => p.externalAxisDeg === settings.externalAxisDeg))
  close(poses[2].time - poses[1].time, .02)
  close(poses[4].time - poses[3].time, .03)
  close(motion.sprayLength, 200)
  close(motion.travelLength, 40)
  close(motion.duration, 2.9)
  assert.equal(sampleMotion(motion, poses[1].time).sprayOn, true)
  assert.equal(sampleMotion(motion, poses[4].time).sprayOn, false)
  assert.equal(sampleMotion(motion, 1.45).kind, 'transfer')
  close(sampleMotion(motion, 1.45).position[1], 10)
  assert.equal(sampleMotion(motion, -1).time, 0)
  assert.equal(sampleMotion(motion, 10).sprayOn, false)
})

test('无进退枪和延迟时保留分段边界，滚转作用于工具偏移', () => {
  const motion = planMotion(path, { ...bare, rollDeg: 90 })
  assert.deepEqual(motion.poses.map(p => p.sprayOn), [true, false, true, false])
  close(motion.duration, 2.4)
  const pose = sampleMotion(motion, .5)
  close(pose.position[0], 50)
  close(pose.flange[0], 52)
  close(pose.flange[1], -1)
  close(pose.flange[2], 7)
  close(pose.aim[2], 1)
})

test('跨越参考轴阈值时姿态连续，反向喷向插入中间姿态，法兰偏移随姿态旋转', () => {
  const dir = (z: number): Vec3 => [Math.sqrt(1 - z * z), 0, z]
  const tilted = structuredClone(path)
  tilted.strokes[0].aim = [dir(.949), dir(.951)]
  tilted.strokes[1].aim = [[0, 0, 1], [0, 0, -1]]
  const motion = planMotion(tilted, bare)
  const qs = motion.poses.map(p => new Quaternion(...p.quaternion))
  assert.ok(qs[0].angleTo(qs[1]) < .01)
  assert.equal(qs.length, 5)
  for (let i = 1; i < qs.length; i++) {
    assert.ok(qs[i - 1].dot(qs[i]) > 0)
    assert.ok(motion.poses[i].time > motion.poses[i - 1].time)
  }
  const pose = sampleMotion(motion, 1.65)
  close(pose.aim[2], Math.SQRT1_2)
  const actual = new Vector3(...pose.flange)
    .add(new Vector3(...settings.tcpOffset).applyQuaternion(new Quaternion(...pose.quaternion)))
  close(actual.distanceTo(new Vector3(...pose.position)), 0)
  assert.equal(motion.poses.at(-1)!.sprayOn, false)
})

test('EPS 用网格中心平移一次，旋转矩阵按列表示工具轴，每个区间明确开关枪状态', () => {
  const tilted = structuredClone(path)
  tilted.strokes[0].aim = [[1, 0, 0], [0, -1, 0]]
  const motion = planMotion(tilted, settings)
  const eps = exportEps(motion, [10, 5, 3])
  assert.equal(eps.schema, 'eps-external-trajectory/1')
  assert.equal(eps.frame, 'planning')
  assert.deepEqual(eps.points[1].position, [-10, -5, 7])
  assert.equal(eps.final_spray_on, false)
  assert.equal(eps.source.robot_ready, false)
  assert.equal(eps.segments.length, eps.points.length - 1)
  for (const [i, p] of eps.points.entries()) {
    const [x, y, z] = [0, 1, 2].map(col => new Vector3(...p.rotation_matrix.map(row => row[col])))
    close(x.clone().cross(y).dot(z), 1)
    close(z.distanceTo(new Vector3(...motion.poses[i].aim)), 0)
    if (i === 0) assert.equal(p.time_s, 0)
    else {
      assert.ok(p.time_s > eps.points[i - 1].time_s)
      assert.deepEqual(eps.segments[i - 1], { start: i - 1, end: i, spray_on: motion.poses[i - 1].sprayOn })
    }
  }
})

test('重复坐标仍有严格递增时间，异常参数和错误轨迹不能进入编排', () => {
  const changed = structuredClone(path)
  changed.strokes[0].positions_mm[1] = changed.strokes[0].positions_mm[0]
  assert.ok(planMotion(changed, bare).poses[1].time > 0)
  changed.strokes[0].aim[1] = [0, 0, 0]
  assert.throws(() => planMotion(changed, bare), /喷向/)
  assert.throws(() => planMotion({ ...path, point_count: 8 }, bare), /点数/)
  assert.throws(() => planMotion(path, { ...bare, speed: 0 }), /速度/)
  assert.throws(() => planMotion(path, { ...bare, travelSpeed: NaN }), /速度/)
  assert.throws(() => planMotion(path, { ...bare, leadMs: -10 }), /时间/)
  assert.throws(() => planMotion(path, { ...bare, tcpOffset: [0, 0, Infinity] }), /TCP/)
  assert.throws(() => sampleMotion(planMotion(path, bare), NaN), /时间/)
})
