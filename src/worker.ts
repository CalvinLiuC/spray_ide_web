import { simulate, parseObj } from './deposition.ts'
import { checkRobot } from './robot.ts'
import type { RobotSpec, RobotReport } from './robot.ts'
import type { DepositionSettings, Deposit, MeshData, Motion, Vec3 } from './types.ts'

export type Task =
  | { type: 'mesh'; text: string }
  | { type: 'deposit'; motion: Motion; surface: MeshData | Float32Array; settings: DepositionSettings }
  | { type: 'check'; motion: Motion; robot: RobotSpec; min: Vec3; max: Vec3 }
export type Result<T extends Task> = T extends {type: 'mesh'} ? MeshData :
  T extends {type: 'deposit'} ? Deposit : RobotReport

self.onmessage = ({ data: task }: MessageEvent<Task>) => {
  try {
    if (task.type === 'mesh') {
      const value = parseObj(task.text)
      self.postMessage({ value }, { transfer: [value.vertices.buffer, value.indices.buffer] })
    } else if (task.type === 'deposit') {
      const value = simulate(task.motion, task.surface, task.settings)
      self.postMessage({ value }, { transfer: [value.xyz.buffer, value.values.buffer] })
    } else {
      const value = checkRobot(task.motion, task.robot, task.min, task.max)
      self.postMessage({ value })
    }
  } catch (e) {
    self.postMessage({ error: e instanceof Error ? e.message : String(e) })
  }
}
