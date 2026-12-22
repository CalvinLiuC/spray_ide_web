import assert from 'node:assert/strict'
import test from 'node:test'
import { timeCell } from '../src/cell.ts'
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
  assert.ok(Math.abs(gap.externalAxisDeg - 45) < 1e-9)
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
