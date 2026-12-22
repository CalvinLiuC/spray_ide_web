import * as T from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { LineSegments2 } from 'three/examples/jsm/lines/LineSegments2.js'
import { LineSegmentsGeometry } from 'three/examples/jsm/lines/LineSegmentsGeometry.js'
import { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js'
import type { Cloud, Deposit, MeshData, Motion, Pose, Trajectory, Vec3 } from './types.ts'
import type { RobotReport } from './robot.ts'
import { createCellScene } from './cellScene.ts'
import type { CellConfig } from './cell.ts'

export interface ViewData {
  cloud: Cloud
  mesh?: MeshData
  trajectory?: Trajectory
  motion?: Motion
  deposit?: Deposit
  robot?: RobotReport
  focus: number
  layers: { surface: boolean; paths: boolean; arrows: boolean; travel: boolean; grid: boolean; arm: boolean }
}

function clear(group: T.Object3D) {
  group.traverse(o => {
    const obj = o as T.Mesh
    obj.geometry?.dispose()
    if (Array.isArray(obj.material)) obj.material.forEach(x => x.dispose())
    else obj.material?.dispose()
  })
  group.clear()
}

function lines(points: number[], color: number, linewidth: number, dashed = false) {
  const mat = new LineMaterial({ color, linewidth, dashed, dashSize: 11, gapSize: 7 })
  const line = new LineSegments2(new LineSegmentsGeometry().setPositions(points), mat)
  if (dashed) line.computeLineDistances()
  return line
}

const ramp = [0x244ab7, 0x10aaff, 0x12d6ba, 0xf2e64d, 0xff942d, 0xd0342e].map(v => new T.Color(v))
function pointSurface(input: Float32Array, deposit?: Deposit) {
  const geo = new T.BufferGeometry()
  const stride = Math.ceil(input.length / (150000 * 3))
  let xyz = input
  if (stride > 1) {
    xyz = new Float32Array(Math.ceil(input.length / (stride * 3)) * 3)
    for (let i = 0; i < input.length; i += 3 * stride) xyz.set(input.subarray(i, i + 3), i / stride)
  }
  geo.setAttribute('position', new T.BufferAttribute(xyz, 3))
  if (deposit) {
    const colors = new Float32Array(xyz.length)
    const color = new T.Color()
    for (let i = 0; i < deposit.values.length; i++) {
      const t = (deposit.peak ? deposit.values[i] / deposit.peak : 0) * (ramp.length - 1)
      const k = Math.min(Math.floor(t), ramp.length - 2)
      color.copy(ramp[k]).lerp(ramp[k + 1], t - k).toArray(colors, i * 3)
    }
    geo.setAttribute('color', new T.BufferAttribute(colors, 3))
  }
  const points = new T.Points(geo, new T.PointsMaterial({
    sizeAttenuation: false, size: deposit ? 3.7 : 1.8,
    color: deposit ? 0xffffff : 0x486981, vertexColors: !!deposit,
  }))
  return points
}

function nozzle() {
  const group = new T.Group()
  const body = (r1: number, r2: number, height: number, offset: number, color: number) => {
    const shell = new T.Mesh(new T.CylinderGeometry(r1, r2, height, 24),
      new T.MeshStandardMaterial({ color, roughness: .58, metalness: .22 }))
    shell.rotation.x = Math.PI / 2
    shell.position.z = -offset
    group.add(shell)
  }
  body(7, 15, 20, 10, 0x1d3041)
  body(16, 16, 11, 25, 0xff9237)
  body(14, 19, 36, 48, 0xf3f6fa)
  body(20, 20, 22, 77, 0x3d5269)
  body(15, 15, 12, 94, 0x95acc2)
  const cone = new T.Mesh(new T.ConeGeometry(54, 125, 28, 1, true),
    new T.MeshBasicMaterial({ color: 0x17c89e, transparent: true, opacity: .24, side: T.DoubleSide, depthWrite: false }))
  cone.rotation.x = -Math.PI / 2
  cone.position.z = 62.5
  group.add(cone)
  return { group, cone }
}

export function createScene(element: HTMLElement, showSample: (sample?: RobotReport['samples'][number]) => void) {
  const renderer = new T.WebGLRenderer({ antialias: true, alpha: true })
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
  renderer.domElement.setAttribute('aria-label', '三维喷涂场景')
  element.prepend(renderer.domElement)
  const scene = new T.Scene()
  const camera = new T.OrthographicCamera()
  camera.up.set(0, 0, 1)
  const controls = new OrbitControls(camera, renderer.domElement)
  controls.screenSpacePanning = true
  controls.minZoom = .04
  controls.maxZoom = 100
  const light = new T.DirectionalLight(0xffffff, 2.1)
  light.position.set(-1, -2, 3)
  const rim = new T.DirectionalLight(0xc7dcff, 1.35)
  rim.position.set(3, 1, 1)
  const body = new T.Group(), paths = new T.Group(), arm = new T.Group()
  const gun = nozzle()
  scene.add(new T.HemisphereLight(0xf7faff, 0x9aaaba, 1.45), light, rim, body, paths, gun.group, arm)
  let station: {
    config: CellConfig
    assets: T.Scene
    work: T.Group
    model: Awaited<ReturnType<typeof createCellScene>>
  } | undefined
  function removeStation() {
    if (!station) return
    station.model.dispose()
    station.work.removeFromParent()
    station.assets.removeFromParent()
    scene.add(body, paths)
    gun.group.add(gun.cone)
    gun.cone.position.set(0, 0, 62.5)
    gun.cone.quaternion.setFromAxisAngle(new T.Vector3(1, 0, 0), -Math.PI / 2)
    station = undefined
    data = undefined
  }
  async function prepareStation(config: CellConfig, signal: AbortSignal) {
    const assets = new T.Scene(), work = new T.Group()
    const model = await createCellScene(assets, work, config, signal)
    return () => {
      signal.throwIfAborted()
      removeStation()
      station = { config, assets, work, model }
      data = undefined
      work.add(body, paths, gun.cone)
      scene.add(assets, work)
    }
  }
  let data: ViewData | undefined, pose: Pose | undefined
  let size = 1000, width = 1, height = 1
  let bounds = new T.Box3()
  let lastSample: RobotReport['samples'][number] | undefined
  let frame = 0
  function render() {
    if (!frame) frame = requestAnimationFrame(() => {
      frame = 0
      renderer.render(scene, camera)
    })
  }
  function resize() {
    width = Math.max(element.clientWidth, 1)
    height = Math.max(element.clientHeight, 1)
    const scale = size / Math.min(width, height * 1.15)
    camera.left = -width * scale / 2
    camera.right = -camera.left
    camera.top = height * scale / 2
    camera.bottom = -camera.top
    camera.updateProjectionMatrix()
    renderer.setSize(width, height, false)
    render()
  }
  function fit(top = false) {
    if (bounds.isEmpty()) return
    const center = bounds.getCenter(new T.Vector3())
    const span = bounds.getSize(new T.Vector3())
    size = Math.max(span.x, span.y, span.z, 1) * (top ? 1.38 : 1.55)
    const full = data?.deposit ? undefined : station
    if (full) {
      center.set(full.config.distance / 2, 0, 160)
      size = 3780
    }
    camera.zoom = 1
    camera.near = .01
    camera.far = size * 90
    const perspective = full ? new T.Vector3(.35, -1, .42) : new T.Vector3(.78, -1.45, 1.14)
    camera.position.copy(center).addScaledVector(top ? new T.Vector3(0, -.00001, 1) : perspective, size * 3)
    controls.target.copy(center)
    controls.update()
    resize()
  }
  const observer = new ResizeObserver(resize)
  observer.observe(element)
  controls.addEventListener('change', render)
  function move(current?: Pose) {
    pose = current
    if (station) {
      const { config, assets, model, work } = station
      const state = pose?.cell
      gun.group.visible = false
      assets.visible = !data?.deposit
      model.grid(!!data?.layers.grid)
      if (assets.visible) {
        model.pose(state?.joints ?? [0,0,0,0,0,0], pose?.externalAxisDeg ?? 0, config.origin, !!data?.layers.arm)
      } else {
        work.position.set(0,0,0)
        work.quaternion.identity()
      }
      gun.cone.visible = !!pose?.sprayOn && assets.visible
      if (pose && gun.cone.visible) {
        gun.cone.position.fromArray(pose.position).addScaledVector(new T.Vector3(...pose.aim), 62.5)
        gun.cone.quaternion.fromArray(pose.quaternion).multiply(new T.Quaternion().setFromAxisAngle(new T.Vector3(1,0,0), -Math.PI/2))
      }
      const records = data?.robot?.samples
      let currentSample = records && pose && assets.visible ? nearest(records, pose.time) : undefined
      // The spray audit has no samples between strokes. Show the replay joints
      // there, while keeping the exact endpoint available for risk navigation.
      if (currentSample && pose && state && !pose.sprayOn && currentSample.time !== pose.time) {
        const missing = ['park', 'angle', 'unchecked'].includes(state.boundary ?? '')
        currentSample = { time: pose.time, joints: state.joints, links: [], issues: missing ? ['缺少过渡路径'] : [] }
      }
      if (currentSample !== lastSample) {
        lastSample = currentSample
        showSample(currentSample)
      }
      render()
      return
    }
    gun.group.visible = !!pose && !data?.deposit
    if (pose) {
      gun.group.position.fromArray(pose.position)
      gun.group.quaternion.fromArray(pose.quaternion)
      gun.cone.visible = pose.sprayOn
    }
    const samples = data?.layers.arm && data.robot?.samples
    if (samples && samples.length && pose) {
      const sample = nearest(samples, pose.time)
      if (sample !== lastSample) {
        clear(arm)
        lastSample = sample
        showSample(sample)
        const coords: number[] = []
        sample.links.forEach((p, k) => {
          if (k) coords.push(...sample.links[k - 1], ...p)
          const joint = new T.Mesh(new T.SphereGeometry(31, 14, 10), new T.MeshStandardMaterial({ color: 0x33485e }))
          joint.position.fromArray(p)
          arm.add(joint)
        })
        if (coords.length) arm.add(lines(coords, sample.issues.length ? 0xcb6534 : 0x56728b, 12))
      }
    } else showSample()
    render()
  }
  function update(next: ViewData, reset = false) {
    const { cloud, mesh, trajectory, layers, deposit, motion, focus } = next
    const redraw = data?.cloud !== cloud || data.mesh !== mesh || data.deposit !== deposit ||
      data.layers.grid !== layers.grid || data.layers.surface !== layers.surface
    data = next
    const box = new T.Box3(new T.Vector3(...cloud.min), new T.Vector3(...cloud.max))
    const center = box.getCenter(new T.Vector3())
    const span = box.getSize(new T.Vector3()).length()
    if (redraw) {
      clear(body)
      if (layers.grid && !station) {
        const step = 10 ** Math.floor(Math.log10(span / 4))
        const grid = new T.GridHelper(step * 40, 40, 0xbacadb, 0xd6e0eb)
        grid.rotation.x = Math.PI / 2
        grid.position.set(center.x, center.y, cloud.min[2] - span * .05)
        grid.material.transparent = true
        grid.material.opacity = .7
        grid.material.depthWrite = false
        body.add(grid)
      }
      if (deposit) body.add(pointSurface(deposit.xyz, deposit))
      else if (mesh && layers.surface) {
        const g = new T.BufferGeometry()
        g.setAttribute('position', new T.BufferAttribute(mesh.vertices, 3))
        g.setIndex(new T.BufferAttribute(mesh.indices, 1))
        g.computeVertexNormals()
        body.add(new T.Mesh(g, new T.MeshStandardMaterial({
          color: 0x9eb4c8, side: T.DoubleSide, roughness: .52, metalness: .32,
        })))
      } else body.add(pointSurface(cloud.xyz))
    }
    clear(paths)
    clear(arm)
    lastSample = undefined
    showSample()
    const include = (p: Vec3) => box.expandByPoint(new T.Vector3(...p))
    if (next.robot && layers.arm) for (const s of next.robot.samples) s.links.forEach(include)
    const travel: number[] = [], route: number[] = [], directions: number[] = []
    if (station && motion) {
      motion.poses.forEach((p, k) => {
        if (!p.sprayOn || (focus !== -1 && p.stroke !== focus)) return
        if (layers.paths) route.push(...p.position, ...motion.poses[k + 1].position)
        if (layers.arrows && k % 10 === 0) directions.push(...p.position,
          ...new T.Vector3(...p.position).addScaledVector(new T.Vector3(...p.aim), 42).toArray())
      })
    } else if (trajectory) {
      trajectory.strokes.forEach(({ positions_mm: points, aim }, i) => {
        points.forEach((p, k) => {
          include(p)
          if (focus !== -1 && focus !== i) return
          if (layers.paths && k) route.push(...points[k - 1], ...p)
          if (layers.arrows && (k % Math.ceil(points.length / 7) === 0)) {
            directions.push(...p, ...new T.Vector3(...p).addScaledVector(new T.Vector3(...aim[k]), Math.min(span * .065, 55)).toArray())
          }
        })
      })
    }
    if (motion) motion.poses.forEach((p, i) => {
      include(p.position)
      if (!station && layers.travel && !p.sprayOn && i + 1 < motion.poses.length && (focus < 0 || p.stroke === focus)) {
        travel.push(...p.position, ...motion.poses[i + 1].position)
      }
    })
    if (route.length) paths.add(lines(route, focus < 0 ? 0x006dcd : 0x0052d9, focus < 0 ? 2.3 : 3.5))
    if (directions.length) paths.add(lines(directions, 0x099b8a, 1.75))
    if (travel.length) paths.add(lines(travel, 0xe78424, 2, true))
    paths.visible = !deposit
    bounds = box
    if (reset) fit()
    move(pose)
  }
  return {
    update, fit, move, prepareStation, removeStation,
    dispose() {
      observer.disconnect()
      controls.dispose()
      cancelAnimationFrame(frame)
      removeStation()
      clear(scene)
      renderer.dispose()
      renderer.domElement.remove()
    },
  }
}

function nearest(samples: RobotReport['samples'], time: number) {
  let i = 0, j = samples.length - 1
  while (i < j) {
    const mid = (i + j + 1) >>> 1
    if (samples[mid].time <= time) i = mid
    else j = mid - 1
  }
  if (i + 1 < samples.length && samples[i + 1].time - time < time - samples[i].time) i++
  return samples[i]
}
