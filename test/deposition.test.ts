import { test } from 'node:test'
import assert from 'node:assert/strict'
import { parseObj, simulate } from '../src/deposition.ts'
import type { Motion, Pose, Vec3 } from '../src/types.ts'

const settings = { width: 400, range: 300, stepMs: 50, threshold: 0.1 }

function pose(time: number, sprayOn: boolean, position: Vec3 = [0, 0, 0]): Pose {
  return { time, sprayOn, position, aim: [0, 0, 1], quaternion: [0, 0, 0, 1], kind: 'dwell',
    stroke: 0, point: 0, flange: position, externalAxisDeg: 0 }
}

function motion(...poses: Pose[]): Motion {
  return { poses, duration: poses.at(-1)!.time, sprayLength: 0, travelLength: 0 }
}
const fixed = motion(pose(0, true), pose(1, false))

test('gun-off intervals never deposit, including the interval immediately after closing', () => {
  const target = new Float32Array([0, 0, 200])
  const off = simulate(motion(pose(0, false), pose(1, false)), target, { ...settings, threshold: 0 })
  assert.deepEqual([off.mean, off.cv, off.peak, off.coverage, off.frames], [0, 0, 0, 0, 0])
  const on = simulate(fixed, target, settings)
  const pulses = motion(pose(0, true), pose(0.5, false), pose(2.5, true), pose(4, false))
  const twice = simulate(pulses, target, settings)
  assert.ok(Math.abs(twice.mean / on.mean - 2) < 0.0001)
  assert.equal(twice.coverage, 1)
})

test('cloud preview respects the nozzle direction, range, lateral falloff and threshold', () => {
  const target = new Float32Array([0, 0, 150, 0, 0, 250, 100, 0, 250, 0, 0, -1, 0, 0, 301, 300, 0, 80])
  const result = simulate(fixed, target, { ...settings, threshold: 1 })
  assert.equal(result.basis, 'cloud')
  const [near, far, edge, behind, distant, outside] = result.values
  assert.ok(near > far && far > edge && edge > 0)
  assert.deepEqual([behind, distant, outside], [0, 0, 0])
  assert.equal(result.coverage, 1 / 6)
  assert.equal(result.peak, near)
  assert.ok(result.cv > 1)
  assert.notEqual(result.xyz.buffer, target.buffer)
})

test('moving gun samples intermediate positions only during active strokes', () => {
  const poses = motion(pose(0, true, [-100, 0, 0]), pose(1, false, [100, 0, 0]), pose(2, false, [300, 0, 0]))
  const result = simulate(poses, new Float32Array([0, 0, 200, 200, 0, 200]), { ...settings, width: 50 })
  assert.ok(result.values[0] > 0)
  assert.equal(result.values[1], 0)
})

test('short pulses retain their full duration across long closed transfers', () => {
  const path = motion(pose(0, true), pose(0.001, false), pose(2, true, [200, 0, 0]), pose(3, false, [200, 0, 0]))
  const result = simulate(path, new Float32Array([0, 0, 200, 200, 0, 200]), { ...settings, width: 20 })
  assert.ok(Math.abs(result.values[1] / result.values[0] - 1000) < 0.01)
})

test('spray rotates with the tool during playback', () => {
  const side = pose(1, false)
  side.aim = [1, 0, 0]
  side.quaternion = [0, Math.SQRT1_2, 0, Math.SQRT1_2]
  const path = motion(pose(0, true), side)
  const result = simulate(path, new Float32Array([100, 0, 100, 0, 0, 150]), { ...settings, width: 50, stepMs: 1000 })
  assert.ok(result.values[0] > 0)
  assert.equal(result.values[1], 0)
})

function square(z: number, half: number) {
  return [
    `v -${half} -${half} ${z}`, `v -${half} ${half} ${z}`, `v ${half} ${half} ${z}`, `v ${half} -${half} ${z}`,
    'f -4//1 -3//1 -2//1 -1//1 # front',
  ].join('\n')
}

test('OBJ indexing, triangulation, equal-area sampling and unpainted rear faces', () => {
  const mesh = parseObj([square(200, 20), square(-10, 10)].join('\n'))
  assert.deepEqual([...mesh.indices], [0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7])
  const result = simulate(fixed, mesh, settings)
  assert.equal(result.basis, 'mesh')
  assert.ok(Math.abs(result.coverage - 0.8) < 0.001)
  const reversed = parseObj(square(200, 20).replace('-4//1 -3//1 -2//1 -1//1', '4 3 2 1'))
  assert.equal(simulate(fixed, reversed, settings).peak, 0)
})

test('mesh depth buffer blocks the rear layer, even if the occluder faces away', () => {
  const layers = [square(150, 40), square(200, 30)].join('\n')
  for (const front of [true, false]) {
    const mesh = parseObj(front ? layers : layers.replace('-4//1 -3//1 -2//1 -1//1', '4 3 2 1'))
    const { xyz, values, peak } = simulate(fixed, mesh, settings)
    assert.equal(peak > 0, front)
    assert.ok(values.every((v, i) => xyz[i * 3 + 2] === 150 || v === 0))
  }
})

test('a tilted flat patch is not shadowed against itself', () => {
  const mesh = parseObj('v -20 -20 150\nv -20 20 150\nv 20 20 230\nv 20 -20 230\nf 1 2 3 4')
  const result = simulate(fixed, mesh, { ...settings, threshold: 0 })
  assert.equal(result.coverage, 1)
})

test('rejects malformed or degenerate geometry, invalid sampling and broken motion records', () => {
  for (const obj of ['', 'v NaN 2 3', 'v 1 2 3\nf 1 2 3', 'v 0 0 0\nf 1 1 1', 'v 0 0 1\nf 1 1 0']) {
    assert.throws(() => parseObj(obj))
  }
  assert.throws(() => parseObj('v 0 0 0\nv 4 0 0\nv 1 1 0\nv 0 4 0\nf 1 2 3 4'), /三角化/)
  for (const xyz of [[], [1, 2], [1, 2, Infinity]]) {
    assert.throws(() => simulate(fixed, new Float32Array(xyz), settings))
  }
  const cloud = new Float32Array([0, 0, 100])
  assert.throws(() => simulate(motion(pose(2, true), pose(1, false)), cloud, settings))
  for (const bad of [{ width: NaN }, { range: 0 }, { stepMs: -1 }, { threshold: 2 }]) {
    assert.throws(() => simulate(fixed, cloud, { ...settings, ...bad }))
  }
})

test('bounds cloud sample and time frame counts while retaining total spray time', () => {
  const long = simulate(motion(pose(0, true), pose(1000, false)), new Float32Array([0, 0, 150]), settings)
  assert.equal(long.frames, 900)
  assert.ok(Math.abs(long.mean - 16000) < 1)
  const dense = motion(...Array.from({ length: 2001 }, (_, i) => pose(i, i % 2 === 0)))
  const denseResult = simulate(dense, new Float32Array([0, 0, 150]), settings)
  assert.equal(denseResult.frames, 900)
  assert.equal(denseResult.mean, long.mean)
  const many = simulate(fixed, new Float32Array(80_000 * 3), { ...settings, stepMs: 1000 })
  assert.equal(many.values.length, 60_000)
})
