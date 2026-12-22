import html from './view.html?raw'
import css from './styles.css?inline'
import { panelDemo } from './demo.ts'
import { createInference, parseCloud, parseTrajectory } from './inference.ts'
import { planMotion, exportEps } from './motion.ts'
import { demoRobot, parseRobot } from './robot.ts'
import { bounds, readDraft, revision } from './draft.ts'
import { createScene } from './scene.ts'
import { compute } from './compute.ts'
import { createPlayer, download, elements, fields, stats, trackButton } from './ui.ts'
import type { SprayDraft } from './draft.ts'
import type { RobotReport } from './robot.ts'
import type { Cloud, Deposit, InferencePort, MeshData, Motion, Trajectory, Vec3 } from './types.ts'

interface StudioOptions {
  inference?: InferencePort
  onDraft?: (draft: SprayDraft) => void
  demo?: boolean
}

const MB = 1024 * 1024
const fmt = (n: number) => n.toLocaleString('zh-CN', { maximumFractionDigits: 1 })
const pct = (n: number) => (n * 100).toFixed(1) + '%'
const errorText = (e: unknown) => e instanceof Error ? e.message : String(e)
const completed = { completed: true, forced_close: false, decode_error: null }

export function mountSpray(root: HTMLElement, options: StudioOptions = {}) {
  const api = options.inference ?? createInference()
  const shadow = root.shadowRoot ?? root.attachShadow({ mode: 'open' })
  shadow.innerHTML = '<style>' + css + '</style>' + html
  const $ = elements(shadow)
  const button = (id: string) => $<HTMLButtonElement>('#' + id)
  const frame = $<HTMLInputElement>('#frame')
  const file = $<HTMLInputElement>('#file')
  const scene = createScene($('.viewport'), sample => {
    const info = $('#angles')
    info.hidden = !sample
    if (!sample) return
    const status = document.createElement('strong')
    status.textContent = '最近采样 ' + sample.time.toFixed(2) + ' s · ' +
      (sample.issues.length ? sample.issues.join('、') : '候选关节角')
    status.classList.toggle('warning', sample.issues.length > 0)
    info.replaceChildren(status)
    sample.joints.forEach((angle, index) => {
      const el = document.createElement('span')
      el.textContent = 'J' + (index + 1) + '  ' + angle.toFixed(1) + '°'
      info.append(el)
    })
  })
  const player = createPlayer($, scene.move)
  const layers = { surface: true, paths: true, arrows: true, travel: true, grid: true, arm: true }
  const controls = fields($, depositOnly => {
    if (depositOnly) invalidateDeposit()
    else invalidateMotion()
    refresh()
  })
  let cloud: Cloud | undefined, workpieceId = '', source = '', meshName = '', meshSha = ''
  let mesh: MeshData | undefined, trajectory: Trajectory | undefined, motion: Motion | undefined
  let receipt: SprayDraft['receipt'], review: SprayDraft['review']
  let robot = demoRobot, report: RobotReport | undefined
  let deposit: Deposit | undefined, estimate = false, heat = false, focus = -1
  let busy: AbortController | undefined, disposed = false, toastTimer = 0
  const toast = $('#toast')
  const dialog = $<HTMLDialogElement>('dialog')

  function note(message: string, error = false, lasting = false) {
    clearTimeout(toastTimer)
    $('#toast span').textContent = message
    toast.hidden = !message
    toast.dataset.error = String(error)
    if (!lasting) toastTimer = window.setTimeout(() => { toast.hidden = true }, error ? 9500 : 3800)
  }
  function ask(title: string, text: string, comment = false): Promise<string | null> {
    $('dialog h2').textContent = title
    $('dialog p').textContent = text
    const area = $<HTMLTextAreaElement>('textarea')
    area.hidden = !comment
    area.value = ''
    dialog.returnValue = 'no'
    dialog.showModal()
    return new Promise(resolve => {
      dialog.onclose = () => resolve(dialog.returnValue === 'yes' ? area.value.trim() : null)
    })
  }
  function enable() {
    shadow.querySelectorAll<HTMLInputElement>('[data-lock]').forEach(node => { node.disabled = !!busy })
    for (const name of ['open', 'loadPath', 'infer', 'mesh']) button(name).disabled = !!busy || !cloud
    for (const name of ['plan', 'estimate', 'save']) button(name).disabled = !!busy || !trajectory
    for (const name of ['simulate', 'check']) button(name).disabled = !!busy || !motion
    button('unmesh').disabled = !!busy || !mesh
    button('eps').disabled = !!busy || !motion || !mesh
    button('confirm').disabled = !!busy || !motion || !report || !deposit || estimate
    button('heat').disabled = !deposit
    button('heat').classList.toggle('selected', heat)
    button('paths').classList.toggle('selected', !heat)
    button('grid').classList.toggle('selected', layers.grid)
  }
  async function run(label: string, work: (signal: AbortSignal) => Promise<void>, cancel = true) {
    if (disposed || busy) throw new Error('当前任务尚未结束或工作台已关闭')
    busy = new AbortController()
    const signal = busy.signal
    player.pause()
    note(label, false, true)
    $('#stop').hidden = !cancel
    enable()
    try {
      await work(signal)
      if ($('#toast span').textContent === label) note('')
    } finally {
      busy = undefined
      if (!disposed) {
        $('#stop').hidden = true
        enable()
      }
    }
  }
  function fail(e: unknown) {
    if (!disposed) {
      if (e instanceof DOMException && e.name === 'AbortError') note('已取消')
      else note(errorText(e), true)
    }
  }
  function action(id: string, fn: () => void | Promise<void>) {
    button(id).onclick = () => { Promise.resolve().then(fn).catch(fail) }
  }
  action('stop', () => {
    busy?.abort()
    $('#stop').hidden = true
    note('正在取消…', false, true)
  })
  function pick(id: string, accept: string, callback: (input: File) => void | Promise<void>, limit = 64) {
    action(id, () => {
      file.accept = accept
      file.value = ''
      file.onchange = () => {
        const current = file.files?.[0]
        if (!current || disposed || busy) return
        if (current.size > limit * MB) { note('文件最大 ' + limit + ' MiB', true); return }
        Promise.resolve().then(() => callback(current)).catch(fail)
      }
      file.click()
    })
  }
  function tab(n: number) {
    shadow.querySelectorAll('nav button').forEach((el, i) => el.classList.toggle('active', i === n))
    shadow.querySelectorAll<HTMLElement>('.pane').forEach((el, i) => { el.hidden = i !== n })
  }
  shadow.querySelectorAll<HTMLButtonElement>('nav button').forEach((el, i) => { el.onclick = () => tab(i) })
  action('toDeposit', () => tab(1))
  action('toCheck', () => tab(2))
  const closeDocks = () => shadow.querySelectorAll('aside').forEach(n => n.classList.remove('opened'))
  for (const side of ['left', 'right']) action(side + 'Toggle', () => {
    const el = $('.' + side)
    const open = !el.classList.contains('opened')
    closeDocks()
    el.classList.toggle('opened', open)
  })
  $('canvas').onpointerdown = () => { closeDocks(); $('#layerMenu').hidden = true }
  function draw(reset = false) {
    if (cloud) scene.update({ cloud, mesh, motion, trajectory, focus, layers: { ...layers },
      deposit: heat ? deposit : undefined, robot: heat ? undefined : report }, reset)
    $('.legend').hidden = heat || !trajectory
    $('#scale').hidden = !heat
    $('#stage').textContent = heat ? (estimate ? '轨迹预估' : '编排后沉积') :
      (motion ? '运动预览' : trajectory ? '分段轨迹' : '工件局部系')
    enable()
  }
  action('home', () => scene.fit())
  action('top', () => scene.fit(true))
  action('grid', () => { layers.grid = !layers.grid; draw() })
  action('layers', () => { $('#layerMenu').hidden = !$('#layerMenu').hidden })
  for (const el of shadow.querySelectorAll<HTMLInputElement>('#layerMenu input')) el.onchange = () => {
    layers[el.name as keyof typeof layers] = el.checked
    draw(el.name === 'arm')
  }
  action('heat', () => { heat = true; player.pause(); draw(true) })
  action('paths', () => { heat = false; draw(true) })
  function playbackView() {
    if (focus >= 0) {
      focus = -1
      $('#trackInfo').textContent = ''
      $('.tracks .selected')?.classList.remove('selected')
      draw()
    }
    if (heat) { heat = false; draw(true) }
  }
  $('#play').addEventListener('click', playbackView)
  $('#time').addEventListener('input', playbackView)
  function select(i: number) {
    focus = i
    heat = false
    const strand = trajectory?.strokes[i]
    $('.tracks').querySelectorAll('button').forEach((el, j) => el.classList.toggle('selected', j === i))
    const v = (p: Vec3) => p.map(n => n.toFixed(1)).join(', ')
    $('#trackInfo').textContent = strand ? '起点  ' + v(strand.positions_mm[0]) + '\n终点  ' + v(strand.positions_mm.at(-1)!) : ''
    if (motion) player.seek(motion.poses.find(p => p.stroke === i)?.time ?? 0)
    closeDocks()
    draw()
  }
  action('all', () => select(-1))
  function invalidateDeposit() {
    deposit = undefined
    estimate = heat = false
    review = undefined
  }
  function invalidateMotion() {
    motion = report = undefined
    player.set()
    invalidateDeposit()
  }
  function setPath(value?: Trajectory, label = '', info?: SprayDraft['receipt']) {
    if (value && (value.point_count > 100000 || value.stroke_count > 5000)) throw new Error('预览上限为 10 万个轨迹点、5000 条轨迹')
    invalidateMotion()
    focus = -1
    trajectory = value
    receipt = info
    source = label
    $('#source').textContent = label || '当前模型采用固定椅子模板'
    $('#source').title = info ? info.modelVersion + ' · ' + info.jobId : ''
    $('#trackInfo').textContent = ''
    $('#count').textContent = String(trajectory?.stroke_count ?? 0)
    const list = $('.tracks')
    list.replaceChildren()
    trajectory?.strokes.forEach((s, i) => {
      const node = trackButton(i, s.aim.length)
      node.onclick = () => select(i)
      list.append(node)
    })
  }
  function refresh(reset = false) {
    $('#revision').textContent = (frame.value.trim() || '未指定工件系') + (cloud ? '  ·  ' + cloud.sha.slice(0, 8) : '')
    $('#foot').textContent = trajectory ? trajectory.stroke_count + ' 条轨迹  ·  ' + trajectory.point_count + ' 个喷嘴点' : '等待轨迹'
    $('#surfaceInfo').textContent = mesh ? meshName + ' · 按面积采样，毫米工件系' : '使用点样本，未检查法线和遮挡'
    $('#robotName').textContent = robot.name + ' · 工件系内的虚拟布局'
    stats($('#motionStats'), motion ? [
      ['运动位姿', fmt(motion.poses.length) + ' 个'],
      ['喷涂距离', fmt(motion.sprayLength) + ' mm'],
      ['关枪距离', fmt(motion.travelLength) + ' mm'],
      ['预计时长', motion.duration.toFixed(2) + ' s'],
    ] : [])
    stats($('#depositStats'), deposit ? [
      [estimate ? '原始轨迹预估' : '编排后复算', deposit.frames + ' 帧'],
      [deposit.basis === 'mesh' ? '面积覆盖率' : '点样本命中率', pct(deposit.coverage)],
      ['相对均值', deposit.mean.toPrecision(4)],
      ['变异系数', deposit.mean ? pct(deposit.cv) : '无沉积'],
    ] : [])
    const problems = report?.samples.filter(s => s.issues.length) ?? []
    stats($('#checks'), report ? [
      ['已查位姿', String(report.samples.length)], ['有风险采样', String(problems.length)], ['跳过采样', String(report.skipped)],
    ] : [])
    $('#issues').replaceChildren()
    for (const issue of problems) {
      const el = document.createElement('button')
      el.textContent = issue.time.toFixed(2) + ' s · ' + issue.issues.join('、')
      el.onclick = () => {
        layers.arm = true
        $<HTMLInputElement>('#layerMenu [name=arm]').checked = true
        select(-1)
        scene.fit()
        player.seek(issue.time)
      }
      $('#issues').append(el)
    }
    $('#review').textContent = [
      motion ? '运动记录已生成' : '待编排运动',
      report ? '离散逆解与包围盒粗筛' + (problems.length || report.skipped ? '存在待查项' : '未发现异常') : '待检查运动',
      deposit && !estimate ? '已按当前时序计算相对沉积' : '待按当前时序复算沉积',
      '实机碰撞与膜厚验收未完成',
      review ? review.revision.slice(0, 10) + ' · ' + review.note : '',
    ].filter(Boolean).join('\n')
    draw(reset)
  }
  function replaceCloud(value: Cloud, name: string, frameId: string) {
    if (!frameId.trim() || frameId.length > 256) throw new Error('请指定有效工件系')
    cloud = value
    $('#job').hidden = true
    frame.value = frameId.trim()
    workpieceId = 'scan-' + value.sha.slice(0, 24)
    $('#fileName').textContent = name
    $('#cloudSize').textContent = fmt(value.xyz.length / 3) + ' 点  ·  NPY'
    $('#dims').textContent = value.max.map((n, i) => fmt(n - value.min[i])).join(' × ') + ' mm'
    $('#dims').title = value.sha
    mesh = undefined
    meshName = meshSha = ''
    setPath()
    tab(0)
    closeDocks()
  }
  async function loadCloud(bytes: ArrayBuffer, name: string, frameId: string) {
    await run('校验 NPY 文件…', async signal => {
      const value = await parseCloud(bytes.slice(0))
      signal.throwIfAborted()
      replaceCloud(value, name, frameId)
      refresh(true)
    }, false)
  }
  pick('pick', '.npy', async f => {
    const bytes = await f.arrayBuffer()
    const answer = await ask('接收工件点云', f.name + '\n请确认已换算到工件局部坐标系，单位为毫米。载入成功后替换当前轨迹与检查结果。')
    if (answer !== null) await loadCloud(bytes, f.name, 'local')
  })
  frame.oninput = () => {
    setPath()
    mesh = undefined
    meshSha = meshName = ''
    refresh(true)
  }

  async function demo() {
    await run('加载冲压板示例…', async signal => {
      const sample = panelDemo()
      const value = await parseCloud(sample.bytes)
      signal.throwIfAborted()
      replaceCloud(value, '冲压面板.npy', 'panel_local')
      controls.set()
      robot = demoRobot
      mesh = sample.mesh
      meshName = '示例冲压面板'
      meshSha = await revision(['panel-v1', value.sha])
      signal.throwIfAborted()
      setPath(sample.trajectory, '离线示例 · 本地生成的往复轨迹')
      motion = planMotion(sample.trajectory, controls.motion())
      player.set(motion)
      refresh(true)
    }, false)
  }
  action('demo', async () => {
    if (!cloud || await ask('载入示例', '将替换当前工件、轨迹和参数。需要保留时请先保存草稿。') !== null) await demo()
  })
  action('health', async () => {
    button('health').disabled = true
    try {
      await api.health()
      button('health').dataset.state = 'ok'
      $('#health span').textContent = '服务在线'
    } catch (e) {
      button('health').dataset.state = 'bad'
      $('#health span').textContent = '服务离线'
      if (!busy) fail(e)
    } finally { button('health').disabled = false }
  })
  action('infer', async () => {
    if (!cloud || !frame.value.trim()) throw new Error('请先载入工件并指定坐标系')
    const input = cloud, frameId = frame.value.trim()
    const npuMode = $<HTMLSelectElement>('#npu').value === 'single' ? 'single' : 'dual'
    const answer = await ask('生成喷涂轨迹', '向已配置的 SprayLM 服务提交 ' + fmt(input.xyz.length / 3) +
      ' 个点，工件系 ' + frameId + '，单位 mm。\n当前模型采用固定椅子模板，标称枪距 120 mm、道间距 90 mm。新结果校验成功后替换当前草稿。')
    if (answer === null || input !== cloud || frameId !== frame.value.trim()) return
    await run('正在生成轨迹…', async signal => {
      closeDocks()
      let request = '', job = ''
      const { trajectory: value, ...info } = await api.run({
        cloud: input, workpieceId, frameId, npuMode, signal,
        onProgress: (label, id, req) => {
          if (disposed) return
          request = req ?? request
          job = id ?? job
          if (request || job) {
            $('#job').hidden = false
            $('#job p').textContent = '请求 ' + request + (job ? ' · 任务 ' + job : '')
          }
          note(label + (id ? ' · ' + id.slice(0, 8) : ''), false, true)
        },
      })
      if (disposed) return
      setPath(parseTrajectory({ ...value, generation: completed }), '大衍推理 · ' + (npuMode === 'dual' ? '双卡' : '单卡') + ' · ' + info.jobId.slice(0, 8), info)
      refresh(true)
      note('轨迹已校验，可继续编排运动')
    })
  })
  pick('loadPath', '.json', f => run('读取轨迹…', async signal => {
    if (!cloud || !frame.value.trim()) throw new Error('请先指定工件和坐标系')
    const frameId = frame.value.trim()
    const value = parseTrajectory(JSON.parse(await f.text()))
    signal.throwIfAborted()
    if (await ask('导入本地轨迹', '请确认该轨迹对应当前点云和工件系 ' + frameId + '。本地 JSON 无服务端校验记录，导入后将替换当前轨迹。') === null) return
    signal.throwIfAborted()
    setPath(value, '本地轨迹 · 未验证来源')
    closeDocks()
    refresh(true)
  }, false), 16)
  action('plan', () => {
    const result = planMotion(trajectory!, controls.motion())
    invalidateMotion()
    motion = result
    player.set(motion)
    select(-1)
    refresh(true)
    note('已编排 ' + motion.poses.length + ' 个位姿，过渡段关枪')
  })
  pick('mesh', '.obj', async f => {
    await run('校验表面网格…', async signal => {
      const bytes = await f.arrayBuffer()
      const candidate = await compute({ type: 'mesh', text: new TextDecoder().decode(bytes) }, signal)
      const box = bounds(candidate.vertices)
      if (box.min.some((x, i) => x > cloud!.max[i] || box.max[i] < cloud!.min[i])) throw new Error('网格和点云包围盒不相交，请核对坐标系')
      const hash = await crypto.subtle.digest('SHA-256', bytes)
      const choice = await ask('确认网格对齐', '请确认 OBJ 对应当前工件、坐标系和毫米单位。\n' + candidate.indices.length / 3 + ' 个三角面，面片绕序决定喷涂侧。')
      signal.throwIfAborted()
      if (choice === null) return
      mesh = candidate
      meshName = f.name
      meshSha = Array.from(new Uint8Array(hash), x => x.toString(16).padStart(2, '0')).join('')
      invalidateDeposit()
      refresh(true)
    }, false)
  })
  action('unmesh', () => {
    mesh = undefined
    meshSha = meshName = ''
    invalidateDeposit()
    refresh(true)
  })
  function simulate(preview: boolean) {
    return run('计算相对沉积…', async signal => {
      const sequence = preview ? planMotion(trajectory!, { ...controls.motion(), clearance: 0, leadMs: 0, lagMs: 0 }) : motion!
      const value = await compute({
        type: 'deposit', motion: sequence, surface: mesh ?? cloud!.xyz, settings: controls.deposition(),
      }, signal)
      review = undefined
      deposit = value
      heat = true
      estimate = preview
      closeDocks()
      refresh(true)
    })
  }
  action('simulate', () => simulate(false))
  action('estimate', () => simulate(true))
  pick('robot', '.json', f => run('读取机械臂配置…', async signal => {
    const candidate = parseRobot(JSON.parse(await f.text()))
    signal.throwIfAborted()
    robot = candidate
    report = review = undefined
    refresh(true)
  }, false), 1)
  action('resetRobot', () => {
    robot = demoRobot
    report = review = undefined
    refresh(true)
  })
  action('check', () => run('检查关节、限位和连杆包围盒…', async signal => {
    report = await compute({ type: 'check', motion: motion!, robot, min: cloud!.min, max: cloud!.max }, signal)
    review = undefined
    heat = false
    select(-1)
    refresh(true)
    note(report.samples.length + ' 个位姿完成离散检查')
  }))
  function draft(): SprayDraft {
    const diagnostics = {
      robot: report ?? null,
      deposition: deposit && !estimate ? {
        basis: deposit.basis, frames: deposit.frames, coverage: deposit.coverage,
        cv: deposit.cv, mean: deposit.mean, peak: deposit.peak,
      } : null,
    }
    return {
      schema: 'spray-draft/1', cloudSha: cloud!.sha, frameId: frame.value.trim(), workpieceId,
      source, trajectory: trajectory!, settings: controls.motion(), deposition: controls.deposition(),
      robot, motion, meshSha: meshSha || undefined, receipt, diagnostics, review,
    }
  }
  action('confirm', async () => {
    const text = await ask('记录离线复核意见', $('#review').textContent + '\n复核只记录当前版本的诊断意见，不能生成可下发路径。', true)
    if (text === null) return
    if (!text) throw new Error('请填写复核意见')
    await run('核对版本…', async signal => {
      const snapshot = draft()
      delete snapshot.review
      const id = await revision(JSON.parse(JSON.stringify(snapshot)))
      signal.throwIfAborted()
      review = { note: text, revision: id, robotReady: false }
      refresh()
      note('意见已记录，请保存草稿')
    }, false)
  })
  action('save', () => {
    const value = draft()
    if (options.onDraft) {
      options.onDraft(structuredClone(value))
      note('已将当前草稿交给宿主')
    } else {
      download(value, 'spray-' + value.cloudSha.slice(0, 10) + '-' + Date.now())
      note('草稿已导出，重开时请先加载原点云')
    }
  })
  pick('open', '.json', f => run('读取草稿…', async signal => {
    const raw = JSON.parse(await f.text())
    const restored = readDraft(raw, cloud!, frame.value.trim())
    signal.throwIfAborted()
    setPath(restored.trajectory, restored.source)
    if (!raw.meshSha || raw.meshSha !== meshSha) {
      mesh = undefined
      meshName = meshSha = ''
    }
    controls.set(restored.settings, restored.deposition)
    workpieceId = restored.workpieceId
    robot = restored.robot
    refresh(true)
    tab(0)
    note(raw.meshSha && !mesh ? '原网格未匹配，请重新加载 OBJ 并编排' : '已恢复草稿，请重新编排和检查')
  }, false), 128)
  action('eps', () => {
    if (mesh && motion) download(exportEps(motion, bounds(mesh.vertices).center), 'eps-preview-' + Date.now())
  })
  setPath()
  refresh()
  if (options.demo) void demo().catch(fail)
  return {
    loadCloud,
    dispose() {
      disposed = true
      busy?.abort()
      dialog.close()
      player.pause()
      scene.dispose()
      clearTimeout(toastTimer)
      shadow.replaceChildren()
    },
  }
}
