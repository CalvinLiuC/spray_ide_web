import assert from 'node:assert/strict'
import { test } from 'node:test'
import * as T from 'three'
import { createCellScene, linkTransforms } from '../src/cellScene.ts'
import type { CellConfig } from '../src/cell.ts'

const settings: CellConfig = {
  robot: 'GR6100-1700-1', distance: 1400, height: 880, riser: 1050, mountYaw: -90,
  tcp: [-25.5823, -0.9602, 206.1415], origin: [1400, 0, 310],
  pointsSha256: '0'.repeat(64), workpieceSha256: '1'.repeat(64),
}
const joints = [21, -31, 27.5, 63, -48, 129]
const triangle = 'v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n'

function near(point: T.Vector3, target: number[]) {
  assert.ok(point.distanceTo(new T.Vector3(...target)) < 1e-6, point.toArray() + ' != ' + target)
}

test('GR1700 home-anchored mesh FK matches validator.link_transforms and GR6100Kin.fk in mm', () => {
  const identity = new T.Matrix4()
  for (const matrix of linkTransforms([0, 0, 0, 0, 0, 0])) assert.ok(matrix.equals(identity))
  const matrices = linkTransforms(joints)
  // Reference generated with the Python GR1700 preset, synthetic joint vector above in radians.
  const translations = [
    [0, 0, 0], [0, 0, 0],
    [-301.287743168, -115.653528799, 89.49896938],
    [260.972754903, 100.178054731, -97.508513095],
    [1849.800761415, 710.071984288, -345.371361589],
    [2293.774278474, 153.554844387, 19.706133511],
    [140.232460179, 149.186965138, 215.387427457],
  ]
  assert.equal(matrices.length, translations.length)
  matrices.forEach((matrix, i) => near(new T.Vector3().setFromMatrixPosition(matrix), translations[i]))
  const wrist = matrices[6]
  near(new T.Vector3(1075.8, 136.5, 1190.1).applyMatrix4(wrist), [1310.239976254, 730.199710263, 1156.568867095])
  near(new T.Vector3(1281.9415, 110.9177, 1189.1398).applyMatrix4(wrist), [1326.233337275, 912.504792221, 1254.847875917])
  near(new T.Vector3(1, 0, 0).transformDirection(wrist), [.05073345, .815490606, .576542443])
  assert.throws(() => linkTransforms([0, 0, 0, 0, 0, NaN]), /关节/)
  assert.throws(() => linkTransforms([0, 0]), /关节/)
})

test('workpiece yaw and table height are independent of robot mesh transforms, cancellation releases only owned objects', async t => {
  const urls: string[] = []
  t.mock.method(globalThis, 'fetch', async (url: string) => {
    urls.push(url)
    return new Response(triangle)
  })
  const controller = new AbortController()
  const scene = new T.Scene(), piece = new T.Group()
  scene.add(piece)
  piece.position.set(10, 11, 12)
  const rig = await createCellScene(scene, piece, settings, controller.signal)
  assert.equal(new Set(urls).size, 16)
  assert.ok(urls.every(url => /^\/cell\/asset\/\w+\.obj$/.test(url)))
  const get = (name: string) => scene.getObjectByName(name)!
  near(get('turntable').position, [1400, 0, -170])
  near(get('riser').position, [0, 0, -525])
  rig.pose(joints, 180, [1400, 0, 333])
  near(new T.Vector3(2, 3, 0).applyMatrix4(piece.matrix), [1397, 2, 333])
  assert.equal(get('dial').rotation.z, Math.PI)
  assert.equal(get('turntable').rotation.z, 0)
  const wrist = linkTransforms(joints)[6]
  for (const name of ['ax6', 'tool_camera', 'tool_gun', 'tool_bracket_adapter']) {
    assert.ok(get(name).matrix.equals(wrist))
    assert.equal(get(name).visible, true)
  }
  rig.pose([], 90, settings.origin, false)
  assert.equal(get('ax1').visible, false)
  assert.equal(get('tool_gun').visible, false)
  assert.equal(get('base').visible, true)
  rig.grid(false)
  assert.equal(get('floor-grid').visible, false)
  const gun = get('tool_gun') as T.Mesh<T.BufferGeometry, T.MeshStandardMaterial>
  let disposed = 0
  gun.geometry.addEventListener('dispose', () => disposed++)
  gun.material.addEventListener('dispose', () => disposed++)
  controller.abort()
  rig.dispose()
  rig.pose(joints, 90, settings.origin)
  assert.equal(disposed, 2)
  assert.deepEqual(scene.children, [piece])
  near(piece.position, [10, 11, 12])
  assert.ok(piece.quaternion.equals(new T.Quaternion()))
})

test('no partially loaded cell survives an aborted or failed asset request', async t => {
  const scene = new T.Scene(), piece = new T.Group()
  const controller = new AbortController()
  const requests = t.mock.method(globalThis, 'fetch', async () => new Response(triangle))
  const pending = createCellScene(scene, piece, settings, controller.signal)
  controller.abort()
  await assert.rejects(pending, { name: 'AbortError' })
  requests.mock.mockImplementation(async () => new Response('', { status: 404 }))
  await assert.rejects(createCellScene(scene, piece, settings, new AbortController().signal), /HTTP 404/)
  assert.equal(scene.children.length, 0)
  near(piece.position, [0, 0, 0])
})
