import { defineConfig, type Plugin } from 'vite'
import { request } from 'node:http'
import type { Connect } from 'vite'
import { cellGateway } from './bridge/gateway.ts'

// Only forward the five SprayLM v1 operations to a local service or SSH tunnel.
// The browser never supplies the upstream URL or any upstream credentials.
export function gateway(port: number): Connect.NextHandleFunction {
  if (!Number.isInteger(port) || port < 1 || port > 65535) throw new Error('SPRAY_PORT 须为有效的本机端口号')
  return (req, res, next) => {
    const path = req.url ?? ''
    if (!path.startsWith('/api/')) return next()
    const fail = (status: number, message: string) => {
      if (res.headersSent) { res.destroy(); return }
      res.writeHead(status, { 'content-type': 'application/json' })
      res.end(JSON.stringify({ error: { message } }))
    }
    const { host, origin } = req.headers
    if (!host || !/^(127\.0\.0\.1|localhost)(:\d+)?$/.test(host) ||
        (origin && origin !== 'http://' + host) ||
        (req.headers['sec-fetch-site'] && req.headers['sec-fetch-site'] !== 'same-origin')) {
      return fail(403, '仅允许本机同源请求')
    }
    const route = path.slice(4)
    const method = req.method
    const jobs = '/v1/spray/jobs'
    const item = /^\/v1\/spray\/jobs\/[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}(\/trajectory)?$/i.exec(route)
    if (!(method === 'GET' && (route === '/healthz' || item) ||
          method === 'DELETE' && item && !item[1] || method === 'POST' && route === jobs)) {
      return fail(404, '未知接口')
    }
    const headers: Record<string, string> = {}
    if (method === 'POST') {
      const size = Number(req.headers['content-length'])
      const type = req.headers['content-type']
      if (!Number.isSafeInteger(size) || size <= 0 || size > 65 * 1024 * 1024 ||
          !type?.startsWith('multipart/form-data;')) return fail(400, '无效的点云上传请求')
      headers['content-type'] = type
      headers['content-length'] = String(size)
    }
    const upstream = request({ hostname: '127.0.0.1', port, path: route, method, headers }, response => {
      res.writeHead(response.statusCode ?? 502, { 'content-type': 'application/json', 'cache-control': 'no-store' })
      response.on('error', () => res.destroy())
      response.pipe(res)
    })
    upstream.setTimeout(65000, () => upstream.destroy())
    upstream.on('error', () => fail(502, '无法连接本机 SprayLM 服务，请检查端口和隧道'))
    res.on('close', () => upstream.destroy())
    if (method === 'POST') req.pipe(upstream)
    else upstream.end()
  }
}

const api = gateway(Number(process.env.SPRAY_PORT ?? 18765))
const cell = cellGateway()
const plugin: Plugin = {
  name: 'spraylm-local',
  configureServer(server) { server.middlewares.use(cell).use(api) },
  configurePreviewServer(server) { server.middlewares.use(cell).use(api) },
}
export default defineConfig({
  base: './',
  server: { host: '127.0.0.1', cors: false, fs: { strict: true } },
  preview: { host: '127.0.0.1', cors: false },
  plugins: [plugin],
  build: { target: 'es2022', chunkSizeWarningLimit: 850 },
})
