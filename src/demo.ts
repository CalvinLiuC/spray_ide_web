import type { MeshData, Trajectory, Vec3 } from './types.ts'

// A procedural stamped panel and an independent, local raster example.
// The sample contains no customer geometry or results from a remote job.
function panelHeight(x: number, y: number) {
  const shoulder = (u: number) => 1 / (1 + Math.exp(u))
  const crown = 48 * shoulder((Math.abs(x) - 290) / 10) * shoulder((Math.abs(y) - 176) / 9)
  const rib = Math.exp(-((Math.abs(y % 86) - 43) ** 2) / 208)
  return crown + 23 * rib * shoulder((Math.abs(x) - 235) / 11) * shoulder((Math.abs(y) - 151) / 6)
}

export function encodeNpy(points: Float32Array) {
  const header = "{'descr': '<f4', 'fortran_order': False, 'shape': (" + points.length / 3 + ", 3), }"
  const data = new Uint8Array(128 + points.byteLength)
  data.set([147, 78, 85, 77, 80, 89, 1, 0, 118, 0])
  data.set(new TextEncoder().encode(header.padEnd(117) + '\n'), 10)
  data.set(new Uint8Array(points.buffer, points.byteOffset, points.byteLength), 128)
  return data.buffer
}

export function panelDemo() {
  const xyz: number[] = [], faces: number[] = []
  const grid = new Map<number, number>()
  const cols = 241
  for (let j = 0; j <= 160; j++) {
    for (let i = 0; i < cols; i++) {
      const x = i * 3 - 360, y = j * 3 - 240
      const key = j * cols + i
      if (Math.hypot(Math.max(0, Math.abs(x) - 326), Math.max(0, Math.abs(y) - 206)) > 34) continue
      if (Math.hypot(Math.abs(x) - 330, Math.abs(y) - 208) < 13) continue
      grid.set(key, xyz.length / 3)
      xyz.push(x, y, panelHeight(x, y))
      if (i && j) {
        const a = grid.get(key - cols - 1), b = grid.get(key - cols), c = grid.get(key - 1), d = grid.get(key)!
        if (a !== undefined && b !== undefined && c !== undefined) faces.push(a, b, d, a, d, c)
      }
    }
  }
  const mesh: MeshData = { vertices: new Float32Array(xyz), indices: new Uint32Array(faces) }
  const strokes = Array.from({ length: 8 }, (_, row) => {
    const positions_mm: Vec3[] = [], aim: Vec3[] = []
    for (let k = 0; k <= 24; k++) {
      const x = (k - 12) * 27 * (row % 2 ? -1 : 1), y = (row - 3.5) * 59
      positions_mm.push([x, y, 129 + panelHeight(x, y) * .65])
      aim.push([0, 0, -1])
    }
    return { positions_mm, aim }
  })
  const trajectory: Trajectory = { strokes, stroke_count: strokes.length, point_count: strokes.length * 25 }
  return { bytes: encodeNpy(mesh.vertices), mesh, trajectory }
}
