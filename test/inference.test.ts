import { createHash } from 'node:crypto'
import assert from 'node:assert/strict'
import { test } from 'node:test'
import { createInference, parseCloud, parseTrajectory } from '../src/inference.ts'

function npy(count = 16, dtype = '<f4') {
  const bytes = new ArrayBuffer(128 + count * 12)
  const header = "{'descr': '" + dtype + "', 'fortran_order': False, 'shape': (" + count + ", 3), }"
  const data = new Uint8Array(bytes)
  data.set([0x93, 78, 85, 77, 80, 89, 1, 0, 118, 0])
  data.set(new TextEncoder().encode(header.padEnd(117) + '\n'), 10)
  const xyz = new Float32Array(bytes, 128)
  for (let i = 0; i < count; i++) xyz.set([i, -i, 2], 3 * i)
  return bytes
}

function sha(bytes: ArrayBuffer) {
  return createHash('sha256').update(new Uint8Array(bytes)).digest('hex')
}

const stroke = { positions_mm: [[0, 0, 1], [0, 0, 1]], aim: [[0, 0, -1], [0, 0, -1]] }
const generation = { completed: true, forced_close: false, decode_error: null }
const raw = { generation, strokes: [stroke, stroke], stroke_count: 2, point_count: 4 }
const trajectoryText = JSON.stringify(raw, null, 2) + '\n'
const trajectorySha256 = sha(new TextEncoder().encode(trajectoryText).buffer)
const jobId = '7183ee92-b1ee-4f9e-a34f-998bffc7a001'
const jobs = '/api/v1/spray/jobs'

test('NPY v1 hashes header + data, returns full XYZ with bounds and rejects malformed inputs', async () => {
  const bytes = npy()
  const cloud = await parseCloud(bytes)
  assert.equal(cloud.sha, sha(bytes))
  assert.equal(cloud.xyz.length, 48)
  assert.deepEqual(cloud.min, [0, -15, 2])
  assert.deepEqual(cloud.max, [15, -0, 2])
  await assert.rejects(parseCloud(new ArrayBuffer(64 * 1024 * 1024 + 1)), /64 MiB/)
  await assert.rejects(parseCloud(npy(15)), /16/)
  await assert.rejects(parseCloud(npy(16, '>f4')), /float32/)
  await assert.rejects(parseCloud(bytes.slice(0, -1)), /长度/)
  new Float32Array(bytes, 128)[3] = NaN
  await assert.rejects(parseCloud(bytes), /坐标/)
  new Float32Array(bytes, 128).fill(0)
  await assert.rejects(parseCloud(bytes), /重合/)
  new Uint8Array(bytes)[6] = 2
  await assert.rejects(parseCloud(bytes), /v1/)
})

test('trajectory validation preserves repeated points and boundaries, rejects incomplete or unsafe drafts', () => {
  assert.deepEqual(parseTrajectory(raw).strokes, [stroke, stroke])
  assert.throws(() => parseTrajectory({ ...raw, point_count: 3 }), /点数/)
  assert.throws(() => parseTrajectory({ ...raw, stroke_count: 3 }), /条数/)
  assert.throws(() => parseTrajectory({ ...raw, generation: { ...generation, forced_close: true } }), /完成/)
  assert.throws(() => parseTrajectory({ ...raw, strokes: [stroke, { ...stroke, aim: [[0, 1, 0], [1, 1, 0]] }] }), /喷向/)
  assert.throws(() => parseTrajectory({ ...raw, strokes: [{ positions_mm: [[0, 0, 0]], aim: [[1, 0, 0]] }, stroke] }), /两点/)
})

// A v1 server double bound to the submitted metadata and exact download bytes.
async function session(options: {
  state?: Record<string, unknown>
  cancel?: () => Response
  afterPost?: () => void | Response
  mode?: 'single' | 'dual'
} = {}) {
  const cloud = await parseCloud(npy())
  const controller = new AbortController()
  const log: string[] = []
  const npuMode = options.mode ?? 'dual'
  let metadata: Record<string, unknown> = {}
  const request: typeof fetch = async (url, init) => {
    const action = init?.method + ' ' + url
    log.push(action)
    assert.equal(init?.signal?.aborted, false)
    switch (action) {
      case 'GET /api/healthz':
        return Response.json({ status: 'ok', service: 'spraylm', version: 'v1' })
      case 'POST ' + jobs: {
        const body = init?.body
        assert.ok(body instanceof FormData)
        assert.deepEqual(Array.from(body.keys()), ['points', 'metadata'])
        const file = body.get('points'), info = body.get('metadata')
        assert.ok(file instanceof File && info instanceof File)
        assert.equal(file.name, 'points.npy')
        assert.equal(info.type, 'application/json')
        assert.equal(sha(await file.arrayBuffer()), cloud.sha)
        metadata = JSON.parse(await info.text())
        assert.ok(typeof metadata.requestId === 'string' && metadata.requestId)
        assert.deepEqual(metadata, {
          requestId: metadata.requestId, frameId: '工件系', workpieceId: 'test',
          pointsSha256: cloud.sha, geometryRevision: cloud.sha, unit: 'mm', npuDevice: -1, npuMode
        })
        return options.afterPost?.() ?? Response.json({ requestId: metadata.requestId, jobId, status: 'queued' }, { status: 202 })
      }
      case 'GET ' + jobs + '/' + jobId:
        return Response.json({
          ...metadata, jobId, status: 'succeeded', modelVersion: 'test-model', inputPointCount: 16,
          trajectorySha256, adapterAudit: { npu_mode: 'dual', npu_layers: 64, cpu_layers: 0, layers_per_npu: [32, 32] },
          ...options.state
        })
      case 'GET ' + jobs + '/' + jobId + '/trajectory':
        return new Response(trajectoryText)
      case 'DELETE ' + jobs + '/' + jobId:
        return options.cancel?.() ?? Response.json({ jobId, status: 'cancelled' })
      default:
        throw new Error('Unexpected request: ' + action)
    }
  }
  const run = (onProgress: (label: string, id?: string) => void = () => {}) =>
    createInference(request).run({
      cloud, frameId: '工件系', workpieceId: 'test', npuMode, signal: controller.signal, onProgress
    })
  return { controller, log, run }
}

test('uploads immutable input, validates both NPU modes and hashes original JSON including whitespace', async () => {
  const batch = await session()
  const result = await batch.run()
  assert.equal(result.trajectorySha256, trajectorySha256)
  assert.equal(result.modelVersion, 'test-model')
  assert.equal(result.jobId, jobId)
  assert.deepEqual(result.trajectory, parseTrajectory(raw))
  assert.equal(batch.log.length, 4)
  const single = await session({ mode: 'single', state: {
    adapterAudit: { npu_mode: 'single', npu_layers: 20, cpu_layers: 44, layers_per_npu: [20] }
  } })
  assert.equal((await single.run()).jobId, jobId)
})

test('rejects stale metadata, wrong placement, corrupt digest and failed jobs', async () => {
  for (const state of [{ frameId: 'old' }, { inputPointCount: 17 }, { pointsSha256: 'old' }, { requestId: 'other' }]) {
    const batch = await session({ state })
    await assert.rejects(batch.run(), /不匹配/)
    assert.equal(batch.log.length, 3)
  }
  await assert.rejects((await session({ state: { adapterAudit: null } })).run(), /NPU/)
  await assert.rejects((await session({ state: { trajectorySha256: '0'.repeat(64) } })).run(), /摘要/)
  const failed = await session({ state: { status: 'failed', error: { message: '任务失败' } } })
  await assert.rejects(failed.run(), /任务失败/)
})

test('abort before upload or during polling never fetches a trajectory', async () => {
  const early = await session()
  early.controller.abort()
  await assert.rejects(early.run(), { name: 'AbortError' })
  assert.deepEqual(early.log, [])
  const batch = await session({ state: { status: 'running' } })
  await assert.rejects(batch.run(label => {
    if (label === '生成喷涂轨迹') batch.controller.abort()
  }), { name: 'AbortError' })
  assert.equal(batch.log.at(-1), 'DELETE ' + jobs + '/' + jobId)
})

test('cancelling during POST waits for receipt and distinguishes an unconfirmed cancellation', async () => {
  const batch = await session({
    afterPost: () => batch.controller.abort(),
    cancel: () => Response.json({ status: 'cancelled', jobId: 'other' })
  })
  await assert.rejects(batch.run(), /未确认取消/)
  assert.equal(batch.log.at(-1), 'DELETE ' + jobs + '/' + jobId)
})

test('after cancellation a full queue never triggers another POST, while a lost receipt stays unconfirmed', async () => {
  const full = await session({
    afterPost: () => {
      full.controller.abort()
      return Response.json({ error: { code: 'QUEUE_FULL' } }, { status: 429 })
    }
  })
  await assert.rejects(full.run(), { name: 'AbortError' })
  assert.equal(full.log.length, 2)
  const lost = await session({
    afterPost: () => {
      lost.controller.abort()
      throw new TypeError('lost connection')
    }
  })
  await assert.rejects(lost.run(), /无法确认服务端是否受理/)
  assert.equal(lost.log.length, 2)
})

test('a completion racing cancellation is re-queried and validated after HTTP 409', async () => {
  const batch = await session({
    cancel: () => Response.json({ error: { code: 'JOB_ALREADY_FINISHED' } }, { status: 409 })
  })
  const result = await batch.run((_label, id) => { if (id) batch.controller.abort() })
  assert.equal(result.jobId, jobId)
  assert.deepEqual(batch.log.slice(-3), [
    'DELETE ' + jobs + '/' + jobId, 'GET ' + jobs + '/' + jobId, 'GET ' + jobs + '/' + jobId + '/trajectory'
  ])
})
