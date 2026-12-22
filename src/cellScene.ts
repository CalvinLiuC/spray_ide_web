import * as T from 'three'
import { compute } from './compute.ts'
import { parseObj } from './deposition.ts'
import type { CellConfig } from './cell.ts'
import type { MeshData, Vec3 } from './types.ts'

// GR6100-1700-1. Every OBJ is already in the robot base frame at mechanical zero (mm).
const pivots: Vec3[] = [
  [0, 0, 0], [0, 0, 626.6], [0, 0, 1326.6],
  [974, 136.5, 1326.6], [974, 136.5, 1190.1], [1075.8, 136.5, 1190.1],
]
const axes = [
  new T.Vector3(0, 0, 1), new T.Vector3(0, -1, 0), new T.Vector3(0, -1, 0),
  new T.Vector3(0, -1, 0), new T.Vector3(0, 0, -1), new T.Vector3(1, 0, 0),
]

/** Base and six transforms from zero-pose mesh coordinates to robot base, joint inputs in degrees. */
export function linkTransforms(joints: number[]): T.Matrix4[] {
  if (joints.length !== 6 || !axes.every((_, i) => Number.isFinite(joints[i]))) {
    throw new Error('需要六个有限的关节角度')
  }
  const transforms = [new T.Matrix4()]
  const rotation = new T.Matrix4()
  const shift = new T.Matrix4()
  for (let i = 0; i < 6; i++) {
    // Right-multiply at the home pivot. Equivalent to rotating each subsequent axis
    // around the transformed pivot in validator.link_transforms.
    const [x, y, z] = pivots[i]
    rotation.makeRotationAxis(axes[i], T.MathUtils.degToRad(joints[i]))
    transforms.push(transforms[i].clone()
      .multiply(shift.makeTranslation(x, y, z))
      .multiply(rotation)
      .multiply(shift.makeTranslation(-x, -y, -z)))
  }
  return transforms
}

const parts: [string, number, number][] = [
  ['base', 0, 0x42636a], ['ax1', 1, 0x16866c], ['ax2', 2, 0x23a384], ['ax3', 3, 0x16866c],
  ['ax4', 4, 0x3c4c5d], ['ax5', 5, 0x546273], ['ax6', 6, 0x333e4b],
  ['tool_gun', 6, 0xb96b3b], ['tool_camera', 6, 0x343a40],
  ['tool_bracket_adapter', 6, 0xaeb6bf], ['tool_bracket_upper_riser', 6, 0xc7cdd3],
  ['tool_bracket_upper_arm', 6, 0xc7cdd3], ['tool_bracket_gun_plate', 6, 0xaeb6bf],
  ['tool_bracket_camera_arm', 6, 0xc7cdd3], ['tool_bracket_camera_plate', 6, 0xaeb6bf],
]

async function loadPart(name: string, signal: AbortSignal): Promise<MeshData> {
  const response = await fetch('/cell/asset/' + name + '.obj', {
    signal, mode: 'same-origin', credentials: 'omit', redirect: 'error', cache: 'no-store',
  })
  if (!response.ok) throw new Error('无法读取工位部件 ' + name + '（HTTP ' + response.status + '）')
  const text = await response.text()
  signal.throwIfAborted()
  // Offload the dense camera CAD and large castings, without creating a worker for every bracket.
  if (text.length > 500000 && typeof Worker !== 'undefined') return compute({ type: 'mesh', text }, signal)
  return parseObj(text)
}

function solid(parent: T.Group, name: string, geometry: T.BufferGeometry, color: number) {
  const mesh = new T.Mesh(geometry, new T.MeshStandardMaterial({
    color, metalness: .22, roughness: .54, side: T.DoubleSide, flatShading: true,
  }))
  mesh.name = name
  parent.add(mesh)
  return mesh
}

function obj(parent: T.Group, name: string, data: MeshData, color: number) {
  const geometry = new T.BufferGeometry()
  geometry.setAttribute('position', new T.BufferAttribute(data.vertices, 3))
  geometry.setIndex(new T.BufferAttribute(data.indices, 1))
  geometry.computeVertexNormals()
  return solid(parent, name, geometry, color)
}

function platform(parent: T.Group, { distance, height, riser }: CellConfig, tableData: MeshData) {
  const floor = -riser
  const top = floor + height
  const halfWidth = Math.ceil((distance / 2 + 920) / 200) * 200
  solid(parent, 'floor', new T.BoxGeometry(2 * halfWidth, 2000, 30), 0xd5e0ec)
    .position.set(distance / 2, 0, floor - 15)
  const marks: number[] = []
  for (let x = -halfWidth; x <= halfWidth; x += 200) marks.push(x, -1000, 0, x, 1000, 0)
  for (let y = -1000; y <= 1000; y += 200) marks.push(-halfWidth, y, 0, halfWidth, y, 0)
  const grid = new T.LineSegments(
    new T.BufferGeometry().setAttribute('position', new T.Float32BufferAttribute(marks, 3)),
    new T.LineBasicMaterial({ color: 0xadc0d0, transparent: true, opacity: .7 }),
  )
  grid.name = 'floor-grid'
  grid.position.set(distance / 2, 0, floor + .5)
  parent.add(grid)
  if (riser > 0) {
    solid(parent, 'riser', new T.BoxGeometry(600, 600, riser), 0x647a8d).position.z = floor / 2
  }

  // Delivered turntable OBJ spans z = -280..0. Only the support below it is added.
  const support = height - 280
  if (support > 0) {
    solid(parent, 'table-support', new T.BoxGeometry(690, 690, support), 0x657688)
      .position.set(distance, 0, floor + support / 2)
  }
  obj(parent, 'turntable', tableData, 0x788c9f).position.set(distance, 0, top)
  // The collision mesh stays fixed. Indicate rotary angle separately from the workpiece mounting yaw.
  const dial = new T.Group()
  dial.name = 'dial'
  dial.position.set(distance, 0, top + .6)
  parent.add(dial)
  solid(dial, 'ring', new T.RingGeometry(463, 467, 96), 0xc4d0dc)
  solid(dial, 'index', new T.BoxGeometry(86, 20, 2), 0xffaa33).position.set(464, 0, 1)
  return { grid, dial }
}

/** Owns the cell geometry only. The caller retains ownership and parenting of the workpiece group. */
export async function createCellScene(
  scene: T.Scene, workpiece: T.Group, settings: CellConfig, signal: AbortSignal,
) {
  signal.throwIfAborted()
  const { distance, height, riser, mountYaw } = settings
  if (settings.robot !== 'GR6100-1700-1') throw new Error('工位模型需要 GR6100-1700-1')
  // The delivered gun mesh has this fixed flange-local Tool3 offset. A second
  // translation here would apply it twice and detach the camera from the wrist.
  if (![-25.5823, -.9602, 206.1415].every((v, i) => Math.abs(v - settings.tcp[i]) < .001)) {
    throw new Error('工位 TCP 与已安装的 Tool3 模型不一致')
  }
  if (![distance, height, riser, mountYaw].every(Number.isFinite) || distance <= 0 || height <= 0 || riser < 0) {
    throw new Error('工位安装参数无效')
  }
  const loading = new AbortController()
  const task = AbortSignal.any([signal, loading.signal, AbortSignal.timeout(45000)])
  const root = new T.Group()
  root.name = 'GR6100-1700-1'
  const originalPosition = workpiece.position.clone()
  const originalRotation = workpiece.quaternion.clone()
  let placed = false, disposed = false
  function dispose() {
    if (disposed) return
    disposed = true
    signal.removeEventListener('abort', dispose)
    loading.abort()
    root.removeFromParent()
    root.traverse(child => {
      if (child instanceof T.Mesh || child instanceof T.Line) {
        child.geometry.dispose()
        child.material.dispose()
      }
    })
    root.clear()
    if (placed) {
      workpiece.position.copy(originalPosition)
      workpiece.quaternion.copy(originalRotation)
      workpiece.updateMatrix()
    }
  }
  try {
    // Parse all parts before allocating scene resources. A failed fetch cancels the siblings.
    const objects = await Promise.all([...parts.map(([name]) => name), 'turntable'].map(name => loadPart(name, task)))
    task.throwIfAborted()
    const { grid, dial } = platform(root, settings, objects[parts.length])
    const links = parts.map(([name, axis, color], i) => {
      const mesh = obj(root, name, objects[i], color)
      mesh.matrixAutoUpdate = false
      return { mesh, axis }
    })
    function pose(joints: number[], angle: number, origin: Vec3, showArm = true) {
      if (disposed) return
      if (![angle, origin[0], origin[1], origin[2]].every(Number.isFinite)) throw new Error('工件位姿无效')
      const transforms = showArm ? linkTransforms(joints) : undefined
      for (const { mesh, axis } of links) {
        mesh.visible = axis === 0 || showArm
        if (transforms) {
          mesh.matrix.copy(transforms[axis])
          mesh.matrixWorldNeedsUpdate = true
        }
      }
      dial.rotation.z = T.MathUtils.degToRad(angle)
      workpiece.position.fromArray(origin)
      workpiece.rotation.set(0, 0, T.MathUtils.degToRad(angle + mountYaw))
      workpiece.updateMatrix()
      placed = true
    }
    pose([], 0, settings.origin, false)
    scene.add(root)
    signal.addEventListener('abort', dispose, { once: true })
    return { pose, grid: (visible: boolean) => { grid.visible = visible }, dispose }
  } catch (error) {
    dispose()
    throw error
  }
}
