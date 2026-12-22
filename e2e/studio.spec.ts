import { test, expect, type Page } from '@playwright/test'
import { readFile } from 'node:fs/promises'
import { createHash } from 'node:crypto'
import { encodeNpy } from '../src/demo.ts'

const response = {
  strokes: [{ positions_mm: [[0, 0, 120], [50, 0, 120]], aim: [[0, 0, -1], [0, 0, -1]] }],
  stroke_count: 1, point_count: 2, generation: { completed: true, forced_close: false, decode_error: null },
}
const sample = { name: 'aligned.npy', mimeType: 'application/octet-stream',
  buffer: Buffer.from(encodeNpy(Float32Array.from({length: 60}, (_, i) => i % 3 === 2 ? 0 : i))) }

async function openFile(page: Page, selector: string, value: typeof sample) {
  const picker = page.waitForEvent('filechooser')
  await page.locator(selector).click()
  await (await picker).setFiles(value)
}
async function download(page: Page, selector: string) {
  const output = page.waitForEvent('download')
  await page.locator(selector).click()
  return JSON.parse(await readFile(await (await output).path(), 'utf8'))
}
test.beforeEach(async ({ page }) => {
  await page.route('**/api/**', route => route.abort())
  await page.goto('/?station=demo')
  await expect(page.locator('.tracks button')).toHaveCount(8)
})

test('编排、沉积、虚拟检查、EPS 与复核草稿往返，改变参数即失效', async ({page}) => {
  await page.locator('.tracks button').nth(3).click()
  await expect(page.locator('#trackInfo')).toContainText('起点')
  await page.locator('#play').click()
  await expect(page.locator('#play')).toHaveAttribute('title', '暂停')
  await page.locator('#rewind').click()
  await page.locator('[name=speed]').fill('160')
  await expect(page.locator('#play')).toBeDisabled()
  await page.locator('#plan').click()
  await page.locator('#toDeposit').click()
  await page.locator('#estimate').click()
  await expect(page.locator('#depositStats')).toContainText('原始轨迹预估')
  await expect(page.locator('#confirm')).toBeDisabled()
  await page.locator('#simulate').click()
  await expect(page.locator('#depositStats')).toContainText('编排后复算')
  await expect(page.locator('#scale')).toBeVisible()
  await page.locator('#toCheck').click()
  await page.locator('#check').click()
  await expect(page.locator('#checks')).toContainText('已查位姿')
  await expect(page.locator('#angles span')).toHaveCount(6)
  await expect(page.locator('#angles')).toContainText('最近采样')
  await page.locator('#time').press('End')
  await expect(page.locator('#point')).toContainText('已结束')
  await expect(page.locator('#angles')).not.toContainText('最近采样 0.00 s')
  await page.locator('#confirm').click()
  await page.locator('textarea').fill('另需现场工位复核')
  await page.locator('[value=yes]').click()
  await expect(page.locator('#review')).toContainText('另需现场工位复核')
  const draft = await download(page, '#save')
  expect(draft.review.robotReady).toBe(false)
  expect(draft.review.revision).toMatch(/^[a-f0-9]{64}$/)
  expect(draft.diagnostics.deposition.coverage).toBeGreaterThan(0)
  expect(draft.settings.speed).toEqual(160)
  const eps = await download(page, '#eps')
  expect(eps.points.length).toEqual(draft.motion.poses.length)
  expect(eps.final_spray_on).toBe(false)
  expect(eps.segments.some((s: {spray_on:boolean}) => !s.spray_on)).toBe(true)
  await page.locator('nav button').nth(1).click()
  await page.locator('[name=width]').fill('112')
  await expect(page.locator('#depositStats')).toBeEmpty()
  await expect(page.locator('#review')).not.toContainText('另需现场工位复核')
  await expect(page.locator('#checks')).not.toBeEmpty()
  delete draft.meshSha
  await openFile(page, '#open', {name:'plan.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(draft))})
  await expect(page.locator('#play')).toBeDisabled()
  await expect(page.locator('#checks')).toBeEmpty()
  await expect(page.locator('#unmesh')).toBeDisabled()
  await expect(page.locator('#eps')).toBeDisabled()
  await expect(page.locator('[name=width]')).toHaveValue('240')
})

test('真实 NPY 格式与推理回执，浏览器测试不会上传到外部服务', async ({page}) => {
  const jobId = '55555555-abcd-abcd-abcd-111111111111'
  const digest = (data: string | Buffer) => createHash('sha256').update(data).digest('hex')
  const body = JSON.stringify(response)
  let metadata: Record<string, unknown> = {}
  await page.route('**/api/**', async route => {
    const req = route.request(), path = new URL(req.url()).pathname
    if (path.endsWith('healthz')) return route.fulfill({ json: { status:'ok', service:'spraylm', version:'v1' } })
    if (req.method() === 'POST') {
      const form = await new Response(new Uint8Array(req.postDataBuffer()!), {headers:{'content-type': req.headers()['content-type']}}).formData()
      const file = form.get('points') as File
      expect(Buffer.from(await file.arrayBuffer())).toEqual(sample.buffer)
      metadata = JSON.parse(await (form.get('metadata') as File).text())
      expect(metadata.pointsSha256).toBe(digest(sample.buffer))
      return route.fulfill({status:202,json:{requestId:metadata.requestId,jobId,status:'queued'}})
    }
    if (path.endsWith('trajectory')) return route.fulfill({body,contentType:'application/json'})
    return route.fulfill({json:{...metadata,jobId,status:'succeeded',inputPointCount:20,
      modelVersion:'test',trajectorySha256:digest(body),
      adapterAudit:{npu_mode:'dual',npu_layers:64,cpu_layers:0,layers_per_npu:[32,32]}}})
  })
  await openFile(page,'#pick',sample)
  await page.locator('[value=yes]').click()
  await expect(page.locator('#cloudSize')).toContainText('20 点')
  await page.locator('#frame').fill('part1')
  await page.locator('#infer').click()
  await page.locator('[value=yes]').click()
  await expect(page.locator('.tracks button')).toHaveCount(1)
  await expect(page.locator('#job p')).toContainText(jobId)
  await page.locator('#toDeposit').click()
  await expect(page.locator('#simulate')).toBeDisabled()
  await page.locator('#estimate').click()
  await expect(page.locator('#depositStats')).toContainText('点样本命中率')
  await openFile(page, '#mesh', {name:'part.obj',mimeType:'text/plain',buffer:Buffer.from('v 0 0 0\nv 100 0 0\nv 0 100 0\nf 1 2 3\n')})
  await page.locator('[value=yes]').click()
  await expect(page.locator('#surfaceInfo')).toContainText('part.obj')
  await expect(page.locator('#depositStats')).toBeEmpty()
  await page.locator('#frame').fill('part2')
  await expect(page.locator('.tracks button')).toHaveCount(0)
  await expect(page.locator('#unmesh')).toBeDisabled()
})

test('坏输入保留已有版本，小屏可切换两个面板', async ({page}) => {
  await openFile(page, '#pick', { ...sample, buffer: Buffer.from('broken') })
  await page.locator('[value=yes]').click()
  await expect(page.locator('#toast')).toHaveAttribute('data-error','true')
  await expect(page.locator('.tracks button')).toHaveCount(8)
  await page.setViewportSize({width:360,height:760})
  await page.locator('#leftToggle').click()
  await expect(page.locator('#infer')).toBeVisible()
  await page.locator('#rightToggle').click()
  await expect(page.locator('#check')).not.toBeVisible()
  await expect(page.locator('#plan')).toBeVisible()
  await page.locator('#rightToggle').click()
  expect(await page.evaluate(() => document.documentElement.scrollWidth)).toBe(360)
})
