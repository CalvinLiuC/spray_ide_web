import assert from 'node:assert/strict'
import { createServer, request, type IncomingHttpHeaders, type Server } from 'node:http'
import { test, type TestContext } from 'node:test'
import { gateway } from '../vite.config.ts'

const jobs = '/api/v1/spray/jobs'
const job = jobs + '/7183ee92-b1ee-4f9e-a34f-998bffc7a001'

async function listen(server: Server, t: TestContext) {
  await new Promise<void>((resolve, reject) => {
    server.once('error', reject)
    server.listen(0, '127.0.0.1', resolve)
  })
  t.after(() => {
    server.close()
    server.closeAllConnections()
  })
  const address = server.address()
  assert.ok(address && typeof address === 'object')
  return address.port
}

// Both servers use test-only loopback ports. Never consult SPRAY_PORT or a live tunnel.
async function fixture(t: TestContext) {
  const calls: { method?: string; url?: string; headers: IncomingHttpHeaders; body: Buffer }[] = []
  const upstream = createServer((req, res) => {
    const parts: Buffer[] = []
    req.on('data', chunk => parts.push(chunk))
    req.on('end', () => {
      calls.push({ method: req.method, url: req.url, headers: req.headers, body: Buffer.concat(parts) })
      const status = req.method === 'POST' ? 202 : req.method === 'DELETE' ? 409 : 200
      res.writeHead(status, { 'Set-Cookie': 'test=upstream' })
      res.end('{"test":true}\n')
    })
  })
  const upstreamPort = await listen(upstream, t)
  const relay = gateway(upstreamPort)
  const port = await listen(createServer((req, res) => relay(req, res, () => res.writeHead(204).end())), t)
  const host = '127.0.0.1:' + port
  const origin = 'http://' + host
  const send = (method: string, path: string, headers: Record<string, string> = {}) =>
    new Promise<number | undefined>((resolve, reject) => {
      const req = request({ hostname: '127.0.0.1', port, method, path, headers, agent: false }, res => {
        res.on('end', () => resolve(res.statusCode))
        res.resume()
      })
      req.on('error', reject)
      req.end()
    })
  return { origin, send, calls, upstreamPort, upstream }
}

test('gateway only forwards the five v1 operations, preserves multipart bytes and strips credentials', async t => {
  const { origin, calls, upstreamPort } = await fixture(t)
  const headers = { origin, 'sec-fetch-site': 'same-origin', cookie: 'test=browser', authorization: 'test' }
  const form = new FormData()
  form.append('points', new Blob([new Uint8Array([0, 255, 128, 10])]), 'points.npy')
  form.append('metadata', new Blob(['{"frameId":"工件"}'], { type: 'application/json' }), 'metadata.json')
  for (const [method, path, status] of [
    ['GET', '/api/healthz', 200], ['POST', jobs, 202], ['GET', job, 200],
    ['GET', job + '/trajectory', 200], ['DELETE', job, 409]
  ] as const) {
    const response = await fetch(origin + path, { headers, method, body: method === 'POST' ? form : undefined })
    assert.equal(response.status, status)
    assert.equal(response.headers.get('cache-control'), 'no-store')
    assert.equal(response.headers.get('set-cookie'), null)
    assert.equal(await response.text(), '{"test":true}\n')
    const call = calls.at(-1)!
    assert.equal(call.method, method)
    assert.equal(call.url, path.slice(4))
    assert.equal(call.headers.host, '127.0.0.1:' + upstreamPort)
    for (const name of ['origin', 'sec-fetch-site', 'authorization', 'cookie']) assert.equal(call.headers[name], undefined)
  }
  assert.equal(calls.length, 5)
  const { headers: sent, body } = calls[1]
  assert.equal(sent['content-length'], String(body.byteLength))
  const fields = await new Response(new Uint8Array(body), { headers: { 'content-type': sent['content-type']! } }).formData()
  assert.deepEqual(await (fields.get('points') as File).bytes(), new Uint8Array([0, 255, 128, 10]))
  assert.equal(await (fields.get('metadata') as File).text(), '{"frameId":"工件"}')
})

test('gateway rejects other origins, routes, methods and invalid uploads before forwarding', async t => {
  const { send, calls } = await fixture(t)
  assert.equal(await send('GET', '/'), 204)
  assert.equal(await send('GET', job, { host: 'other.invalid' }), 403)
  assert.equal(await send('GET', job, { origin: 'http://localhost:1' }), 403)
  assert.equal(await send('GET', job, { 'sec-fetch-site': 'cross-site' }), 403)
  assert.equal(await send('GET', '/api/healthz?next=1'), 404)
  assert.equal(await send('GET', jobs + '/invalid'), 404)
  assert.equal(await send('DELETE', job + '/trajectory'), 404)
  assert.equal(await send('PUT', job), 404)
  assert.equal(await send('POST', jobs, { 'content-type': 'application/json' }), 400)
  assert.equal(await send('POST', jobs, {
    'content-type': 'multipart/form-data; boundary=too-large', 'content-length': String(65 * 1024 * 1024 + 1)
  }), 400)
  assert.equal(calls.length, 0)
})

test('gateway reports an unavailable local upstream', async t => {
  const { send, upstream } = await fixture(t)
  await new Promise<void>(resolve => upstream.close(() => resolve()))
  assert.equal(await send('GET', '/api/healthz'), 502)
})
