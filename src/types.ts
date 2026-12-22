export type Vec3 = [number, number, number]
export interface Cloud {
  bytes: ArrayBuffer
  xyz: Float32Array
  sha: string
  min: Vec3
  max: Vec3
}
export interface Trajectory {
  strokes: { positions_mm: Vec3[]; aim: Vec3[] }[]
  stroke_count: number
  point_count: number
}
export interface InferencePort {
  health(): Promise<void>
  run(input: {
    cloud: Cloud
    workpieceId: string
    frameId: string
    npuMode: 'single' | 'dual'
    signal: AbortSignal
    onProgress: (label: string, jobId?: string, requestId?: string) => void
  }): Promise<{
    trajectory: Trajectory
    jobId: string
    requestId: string
    modelVersion: string
    trajectorySha256: string
  }>
}
export interface MotionSettings {
  speed: number
  travelSpeed: number
  clearance: number
  rollDeg: number
  leadMs: number
  lagMs: number
  tcpOffset: Vec3
  externalAxisDeg: number
}
export interface Pose {
  position: Vec3
  aim: Vec3
  quaternion: [number, number, number, number]
  time: number
  sprayOn: boolean
  kind: 'spray' | 'approach' | 'retract' | 'transfer' | 'dwell'
  stroke: number
  point: number
  flange: Vec3
  externalAxisDeg: number
  cell?: {
    segment: string
    joints: number[]
    boundary?: 'direct' | 'retreat' | 'park' | 'angle' | 'unchecked' | 'toPark' | 'rotate' | 'fromPark'
    waypoints?: number[][]
  }
}
export interface Motion {
  poses: Pose[]
  duration: number
  sprayLength: number
  travelLength: number
}
export interface MeshData { vertices: Float32Array; indices: Uint32Array }
export interface DepositionSettings { width: number; range: number; stepMs: number; threshold: number }
export interface Deposit {
  xyz: Float32Array
  values: Float32Array
  coverage: number
  mean: number
  cv: number
  peak: number
  frames: number
  basis: 'mesh' | 'cloud'
}
