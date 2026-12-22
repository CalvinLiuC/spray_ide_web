import type { Cloud, InferencePort, Trajectory, Vec3 } from './types.ts'

const MiB = 1024 * 1024
const jobs = '/v1/spray/jobs'
const uuid = /^[\da-f]{8}-(?:[\da-f]{4}-){3}[\da-f]{12}$/i
const statuses = new Set(['queued', 'running', 'succeeded', 'failed', 'cancelled'])

async function sha256(bytes: ArrayBuffer): Promise<string> {
  if (!globalThis.crypto?.subtle) throw new Error('计算文件摘要需要 localhost 或 HTTPS 环境')
  const hash = await crypto.subtle.digest('SHA-256', bytes)
  return Array.from(new Uint8Array(hash), x => x.toString(16).padStart(2, '0')).join('')
}

// Parse only the v1 XYZ subset. Do not run a Python expression from a user file.
export async function parseCloud(bytes: ArrayBuffer): Promise<Cloud> {
  if (bytes.byteLength > 64 * MiB) throw new Error('点云文件不能超过 64 MiB')
  const data = new Uint8Array(bytes)
  if (data.length < 10 || ![0x93, 78, 85, 77, 80, 89, 1, 0].every((v, i) => data[i] === v)) {
    throw new Error('请选择 NumPy v1 的 .npy 点云文件')
  }
  const start = 10 + new DataView(bytes).getUint16(8, true)
  if (start > data.length || start % 4 || data[start - 1] !== 10) throw new Error('NPY 文件头损坏')
  const header = new TextDecoder('latin1').decode(data.subarray(10, start)).trim()
  const fields = /^\{(.*)\}$/.exec(header)?.[1].trim().replace(/,$/, '').split(/,\s*(?=['"])/)
  const shape = /^(?:'shape'|"shape")\s*:\s*\(\s*([1-9]\d*)\s*,\s*3\s*,?\s*\)$/
  const count = Number(fields?.map(x => shape.exec(x.trim())?.[1]).find(Boolean))
  if (!count || fields?.length !== 3 ||
      !fields.some(x => /^(?:'descr'|"descr")\s*:\s*(?:'<f4'|"<f4")$/.test(x.trim())) ||
      !fields.some(x => /^(?:'fortran_order'|"fortran_order")\s*:\s*False$/.test(x.trim()))) {
    throw new Error('需要小端 float32、C 顺序、形状 [N, 3] 的工件局部毫米点云')
  }
  if (count < 16 || start + count * 12 !== data.length) throw new Error('点云不足 16 点或文件长度与点数不符')

  const xyz = new Float32Array(bytes, start)
  const min: Vec3 = [Infinity, Infinity, Infinity]
  const max: Vec3 = [-Infinity, -Infinity, -Infinity]
  for (let i = 0; i < xyz.length; i++) {
    const x = xyz[i], axis = i % 3
    if (!Number.isFinite(x)) throw new Error('点云包含无效坐标')
    min[axis] = Math.min(min[axis], x)
    max[axis] = Math.max(max[axis], x)
  }
  if (min.every((v, i) => v === max[i])) throw new Error('点云的全部点重合')
  return { bytes, xyz, sha: await sha256(bytes), min, max }
}

type Fields = Record<string, unknown>
function record(value: unknown): value is Fields {
  return !!value && typeof value === 'object' && !Array.isArray(value)
}
function vector(v: unknown): v is Vec3 {
  return Array.isArray(v) && v.length === 3 && Number.isFinite(v[0]) && Number.isFinite(v[1]) && Number.isFinite(v[2])
}

// Only return trajectories eligible for stage C. Preserve stroke boundaries and repeated points.
export function parseTrajectory(raw: unknown): Trajectory {
  if (!record(raw) || !record(raw.generation) || raw.generation.completed !== true ||
      raw.generation.forced_close !== false || raw.generation.decode_error !== null) {
    throw new Error('轨迹生成未正常完成，无法进行运动编排')
  }
  if (!Array.isArray(raw.strokes) || !raw.strokes.length || raw.stroke_count !== raw.strokes.length) {
    throw new Error('轨迹为空或条数不匹配')
  }
  const strokes: Trajectory['strokes'] = []
  let count = 0
  for (const stroke of raw.strokes) {
    const positions = stroke?.positions_mm, aim = stroke?.aim
    const label = '第 ' + (strokes.length + 1) + ' 条轨迹'
    if (!Array.isArray(positions) || positions.length < 2 || !Array.isArray(aim) || positions.length !== aim.length) {
      throw new Error(label + '不足两点或位置与喷向数量不匹配')
    }
    for (let i = 0; i < positions.length; i++) {
      if (!vector(positions[i]) || !vector(aim[i]) || Math.abs(Math.hypot(...aim[i]) - 1) > 1e-4) {
        throw new Error(label + '第 ' + (i + 1) + ' 点的位置或单位喷向无效')
      }
    }
    strokes.push({ positions_mm: positions, aim })
    count += positions.length
  }
  if (raw.point_count !== count) throw new Error('轨迹点数不匹配')
  return { strokes, stroke_count: strokes.length, point_count: count }
}

function checkAudit(audit: unknown, mode: 'dual' | 'single') {
  if (record(audit) && audit.npu_mode === mode && Array.isArray(audit.layers_per_npu)) {
    const { layers_per_npu: layers, npu_layers: npu, cpu_layers: cpu } = audit
    if (mode === 'dual' && npu === 64 && cpu === 0 && layers.length === 2 && layers[0] === 32 && layers[1] === 32) return
    if (mode === 'single' && typeof npu === 'number' && Number.isInteger(npu) && npu > 0 && npu <= 64 &&
        cpu === 64 - npu && layers.length === 1 && layers[0] === npu) return
  }
  throw new Error('NPU 分层记录与所选推理模式不一致')
}

function message(error: unknown): string {
  return record(error) && typeof error.message === 'string' ? error.message : '推理服务发生错误'
}

class HttpError extends Error {
  status: number
  code?: unknown
  constructor(status: number, error: unknown) {
    super('HTTP ' + status + ' · ' + message(error))
    this.status = status
    this.code = record(error) ? error.code : undefined
  }
}

async function readResponse(response: Response, digest?: string): Promise<Fields> {
  const reader = response.body?.getReader()
  const limit = digest && response.ok ? 16 * MiB : 128 * 1024
  const parts: Uint8Array<ArrayBuffer>[] = []
  let length = 0
  if (reader) {
    while (true) {
      const { value, done } = await reader.read()
      if (done) break
      length += value.length
      if (length > limit) {
        await reader.cancel()
        throw new Error('推理服务返回的数据过大')
      }
      parts.push(value)
    }
  }
  // Hash decompressed HTTP bytes before parsing, including whitespace.
  const bytes = await new Blob(parts).arrayBuffer()
  if (digest && response.ok && digest !== await sha256(bytes)) throw new Error('轨迹摘要不匹配，已丢弃结果')
  let data: unknown
  try {
    data = JSON.parse(new TextDecoder('utf-8', { fatal: true }).decode(bytes))
  } catch {
    if (response.ok) throw new Error('推理服务未返回有效的 UTF-8 JSON')
  }
  if (!response.ok) throw new HttpError(response.status, record(data) ? data.error : undefined)
  if (!record(data)) throw new Error('推理服务响应格式无效')
  return data
}

function wait(ms: number, signal?: AbortSignal) {
  return new Promise<void>((resolve, reject) => {
    signal?.throwIfAborted()
    const timer = setTimeout(() => {
      signal?.removeEventListener('abort', stop)
      resolve()
    }, ms)
    function stop() {
      clearTimeout(timer)
      reject(signal?.reason)
    }
    signal?.addEventListener('abort', stop, { once: true })
  })
}

export function createInference(request: typeof fetch = fetch, base = '/api'): InferencePort {
  const root = base.replace(/\/+$/, '')
  async function call(path: string, options: { signal?: AbortSignal; body?: FormData; digest?: string; method?: string } = {}) {
    const { signal, body, digest, method = 'GET' } = options
    for (let attempt = 0; ; attempt++) {
      signal?.throwIfAborted()
      const deadline = AbortSignal.timeout(body ? 60000 : 15000)
      try {
        const response = await request(root + path, {
          // Keep an in-flight POST alive for the receipt, but do not resubmit after cancellation.
          method, body, signal: signal && !body ? AbortSignal.any([signal, deadline]) : deadline,
          cache: 'no-store', redirect: 'error', credentials: 'omit', mode: 'same-origin'
        })
        return await readResponse(response, digest)
      } catch (error) {
        if (!body) signal?.throwIfAborted()
        const network = deadline.aborted || error instanceof TypeError
        const transient = error instanceof HttpError && [408, 429, 502, 503, 504].includes(error.status)
        if (!attempt && (network || transient)) {
          try {
            await wait(2000, signal)
          } catch {
            // Preserve the known upload error when cancelled during retry backoff.
            throw body ? error : signal?.reason
          }
          continue
        }
        if (!network) throw error
        throw new Error(deadline.aborted ? '推理请求超时' : '无法连接推理服务，请检查本机代理和隧道')
      }
    }
  }

  async function health(signal?: AbortSignal) {
    const result = await call('/healthz', { signal })
    if (result.status !== 'ok' || result.service !== 'spraylm' || result.version !== 'v1') {
      throw new Error('SprayLM 服务未就绪或版本不匹配')
    }
  }

  return {
    health,
    async run({ cloud, workpieceId, frameId, npuMode, signal, onProgress }) {
      if ([workpieceId, frameId].some(id => !id.trim() || Array.from(id).length > 256)) {
        throw new Error('工件与坐标系标识不能为空或超过 256 个字符')
      }
      if (npuMode !== 'dual' && npuMode !== 'single') throw new Error('推理模式无效')
      onProgress('检查推理服务')
      await health(signal)
      signal.throwIfAborted()
      const requestId = crypto.randomUUID()
      const metadata = {
        requestId, workpieceId, frameId, geometryRevision: cloud.sha, unit: 'mm',
        pointsSha256: cloud.sha, npuMode, npuDevice: -1
      }
      const body = new FormData()
      body.append('points', new Blob([cloud.bytes], { type: 'application/octet-stream' }), 'points.npy')
      body.append('metadata', new Blob([JSON.stringify(metadata)], { type: 'application/json' }), 'metadata.json')
      onProgress('提交工件点云', undefined, requestId)
      signal.throwIfAborted()
      let jobId: string
      try {
        const receipt = await call(jobs, { method: 'POST', body, signal })
        if (receipt.requestId !== requestId || typeof receipt.jobId !== 'string' || !uuid.test(receipt.jobId) ||
            typeof receipt.status !== 'string' || !statuses.has(receipt.status)) {
          throw new Error('任务回执与请求不匹配')
        }
        jobId = receipt.jobId
      } catch (error) {
        if (error instanceof HttpError && error.status < 500 && error.status !== 408) {
          if (signal.aborted && error.status === 429) throw new DOMException('已停止，任务未受理', 'AbortError')
          throw error
        }
        throw new Error(message(error) + '。无法确认服务端是否受理，请核对请求编号 ' + requestId)
      }
      const path = jobs + '/' + jobId
      let modelVersion = ''
      async function query(active?: AbortSignal) {
        const state = await call(path, { signal: active })
        if (state.jobId !== jobId || Object.entries(metadata).some(([key, value]) => state[key] !== value) ||
            state.inputPointCount !== cloud.xyz.length / 3 || typeof state.status !== 'string' || !statuses.has(state.status) ||
            typeof state.modelVersion !== 'string' || !state.modelVersion.trim() || (modelVersion && modelVersion !== state.modelVersion)) {
          throw new Error('服务端任务、模型、工件、坐标系或推理参数不匹配')
        }
        modelVersion = state.modelVersion
        return state
      }

      async function cancel() {
        onProgress('等待服务端确认取消', jobId)
        try {
          const reply = await call(path, { method: 'DELETE' })
          if (reply.jobId !== jobId || reply.status !== 'cancelled') throw new Error('取消回执不匹配')
          return reply
        } catch (error) {
          if (error instanceof HttpError && error.status === 409 && error.code === 'JOB_ALREADY_FINISHED') {
            return query()
          }
          throw new Error('未确认取消，任务 ' + jobId + ' 可能仍在运行。' + message(error))
        }
      }

      onProgress('等待任务状态', jobId, requestId)
      let state: Fields
      try {
        for (;;) {
          state = await query(signal)
          if (state.status !== 'queued' && state.status !== 'running') break
          onProgress(state.status === 'queued' ? '服务端排队中' : '生成喷涂轨迹', jobId)
          await wait(2000, signal)
        }
      } catch (error) {
        if (!signal.aborted) throw error
        state = await cancel()
      }

      if (state.status === 'cancelled') throw new DOMException('服务端已取消任务', 'AbortError')
      if (state.status === 'failed') throw new Error('推理失败。' + message(state.error))
      if (state.status !== 'succeeded') throw new Error('未确认任务终态')
      const digest = state.trajectorySha256
      if (typeof digest !== 'string' || !/^[a-f0-9]{64}$/.test(digest)) throw new Error('缺少有效的轨迹摘要')
      checkAudit(state.adapterAudit, npuMode)
      onProgress(signal.aborted ? '取消前推理已完成，正在校验轨迹' : '下载并校验轨迹', jobId)
      const raw = await call(path + '/trajectory', { digest })
      return { trajectory: parseTrajectory(raw), jobId, requestId, modelVersion, trajectorySha256: digest }
    }
  }
}
