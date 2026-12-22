import {
  Box, ChartNoAxesCombined, createElement, Download, FileBox, FileUp, FolderOpen, Grid2x2,
  Layers3, PanelLeft, PanelRight, Pause, Play, RotateCcw, Route, Save, Scan, Shield, SkipBack,
  SlidersHorizontal, Sparkles, Upload, X,
} from 'lucide'
import { sampleMotion } from './motion.ts'
import type { Motion, MotionSettings, DepositionSettings, Pose } from './types.ts'

const icons = { Box, ChartNoAxesCombined, Download, FileBox, FileUp, FolderOpen, Grid2x2,
  Layers3, PanelLeft, PanelRight, Pause, Play, RotateCcw, Route, Save, Scan, Shield,
  SkipBack, SlidersHorizontal, Sparkles, Upload, X }
export function elements(root: ShadowRoot) {
  root.querySelectorAll<HTMLElement>('[data-i]').forEach(el => {
    const icon = icons[el.dataset.i as keyof typeof icons]
    el.replaceWith(createElement(icon))
  })
  root.querySelectorAll('button').forEach(el => {
    const label = el.title || el.textContent?.trim()
    if (label) el.setAttribute('aria-label', label)
  })
  return <T extends HTMLElement = HTMLElement>(selector: string) => root.querySelector<T>(selector)!
}

type Field = [string, string, number, string, number?, number?]
const groups: Record<string, Field[]> = {
  motionFields: [
    ['speed','喷涂速度',200,'mm/s',.01],
    ['travelSpeed','转移速度',300,'mm/s',.01],
    ['clearance','进退枪距离',60,'mm',0],
    ['rollDeg','初始滚转角',0,'°'],
  ],
  timingFields: [['leadMs','提前开枪',0,'ms',0],['lagMs','延迟关枪',0,'ms',0]],
  toolFields: [
    ['tx','TCP X',0,'mm'],['ty','TCP Y',0,'mm'],['tz','TCP Z',150,'mm'],['externalAxisDeg','外轴角度',0,'°'],
  ],
  depositFields: [
    ['width','喷幅直径',240,'mm',.01],['range','有效射程',300,'mm',.01],
    ['stepMs','采样步长',50,'ms',.01],['threshold','覆盖阈值',10,'%',0,100],
  ],
}

type Query = ReturnType<typeof elements>
export function fields($: Query, invalidate: (depositOnly: boolean) => void) {
  const inputs = new Map<string, HTMLInputElement>()
  for (const [group, fields] of Object.entries(groups)) {
    for (const [key, label, initial, unit, min, max] of fields) {
      const node = document.createElement('label')
      const wrap = document.createElement('span')
      const input = document.createElement('input')
      const suffix = document.createElement('em')
      input.type = 'number'
      input.step = 'any'
      input.name = key
      input.setAttribute('aria-label', label)
      input.dataset.lock = ''
      input.required = true
      if (min !== undefined) input.min = String(min)
      if (max !== undefined) input.max = String(max)
      input.defaultValue = String(initial)
      input.oninput = () => invalidate(group === 'depositFields')
      inputs.set(key, input)
      suffix.textContent = unit
      wrap.append(input, suffix)
      node.append(label, wrap)
      $('#' + group).append(node)
    }
  }
  function get(key: string) {
    const node = inputs.get(key)!
    const n = node.valueAsNumber
    if (!Number.isFinite(n) || (node.min && n < +node.min) || (node.max && n > +node.max)) {
      throw new Error('请检查' + node.getAttribute('aria-label') + '的取值')
    }
    return n
  }
  return {
    motion(): MotionSettings {
      return {
        speed: get('speed'), travelSpeed: get('travelSpeed'), clearance: get('clearance'),
        rollDeg: get('rollDeg'), leadMs: get('leadMs'), lagMs: get('lagMs'),
        tcpOffset: [get('tx'), get('ty'), get('tz')], externalAxisDeg: get('externalAxisDeg'),
      }
    },
    deposition(): DepositionSettings {
      return { width: get('width'), range: get('range'), threshold: get('threshold') / 100, stepMs: get('stepMs') }
    },
    set(m?: MotionSettings, d?: DepositionSettings) {
      const values: Record<string, number> = {}
      if (m && d) {
        const { tcpOffset: [tx, ty, tz], ...other } = m
        Object.assign(values, other, {tx, ty, tz}, d, { threshold: d.threshold * 100 })
      }
      for (const [key, node] of inputs) node.value = String(values[key] ?? node.defaultValue)
    },
  }
}

const steps = { transfer: '关枪转移', approach: '进枪', retract: '退枪', spray: '喷涂', dwell: '停留' }
const cuts = {
  direct: '关节直连', retreat: '退枪过渡', toPark: '退枪回泊位', rotate: '泊位换角', fromPark: '从泊位进枪',
  angle: '缺少泊位路径', park: '缺少泊位路径', unchecked: '缺少路径 · 跳过',
}
export function createPlayer($: Query, move: (p?: Pose) => void) {
  const slider = $<HTMLInputElement>('#time'), play = $<HTMLButtonElement>('#play')
  const rate = $<HTMLSelectElement>('#rate')
  let motion: Motion | undefined, elapsed = 0, frame = 0, previous = 0
  function show(t: number) {
    elapsed = Math.min(t, motion?.duration ?? 0)
    slider.value = String(elapsed)
    const p = motion && sampleMotion(motion, elapsed)
    const caption = p?.cell?.boundary ? cuts[p.cell.boundary] : p && steps[p.kind]
    $('#point').textContent = p ? '轨迹 ' + String(p.stroke + 1).padStart(2,'0') + ' · ' +
      (elapsed === motion?.duration ? '已结束' : caption) + (p.sprayOn ? ' · 开枪' : ' · 关枪') : ''
    if (p?.cell) {
      $('#indexAngle').textContent = '转台 ' + Number(p.externalAxisDeg.toFixed(1)) + '° · ' +
        (elapsed === motion?.duration ? '已结束' : p.cell.boundary ? caption : '执行段 ' + p.cell.segment)
      $('#angleGroups').querySelectorAll<HTMLButtonElement>('button').forEach(el =>
        el.classList.toggle('active', Number(el.dataset.angle) === p.externalAxisDeg))
    }
    $('#clock').textContent = elapsed.toFixed(2) + ' / ' + (motion?.duration ?? 0).toFixed(2) + ' s'
    move(p)
  }
  function button(playing: boolean) {
    play.title = playing ? '暂停' : '播放'
    play.setAttribute('aria-label', play.title)
    play.replaceChildren(createElement(playing ? Pause : Play))
  }
  function pause() {
    cancelAnimationFrame(frame)
    frame = 0
    button(false)
  }
  function tick(now: number) {
    show(elapsed + (now - previous) / 1000 * Number(rate.value))
    previous = now
    if (!motion || elapsed >= motion.duration) pause()
    else frame = requestAnimationFrame(tick)
  }
  play.onclick = () => {
    if (frame || !motion) return pause()
    if (elapsed >= motion.duration) show(0)
    button(true)
    previous = performance.now()
    frame = requestAnimationFrame(tick)
  }
  slider.oninput = () => { pause(); show(+slider.value) }
  $('#rewind').onclick = () => { pause(); show(0) }
  return {
    pause,
    seek(t: number) { pause(); show(t) },
    set(next?: Motion) {
      pause()
      motion = next
      play.disabled = slider.disabled = rate.disabled = !motion
      slider.max = String(motion?.duration || 1)
      const ribbon = $('#ribbon')
      ribbon.replaceChildren()
      if (motion) {
        let start = 0
        for (const [i, p] of motion.poses.entries()) {
          if (i && (p.sprayOn !== motion.poses[start].sprayOn || i === motion.poses.length - 1)) {
            const block = document.createElement('i')
            block.classList.toggle('off', !motion.poses[start].sprayOn)
            block.style.width = (100 * (p.time - motion.poses[start].time) / motion.duration) + '%'
            ribbon.append(block)
            start = i
          }
        }
      }
      show(0)
    },
  }
}

export function trackButton(index: number, count: number) {
  const button = document.createElement('button')
  const caption = document.createElement('span')
  caption.textContent = count + ' 点'
  button.append(createElement(Route), '轨迹 ' + String(index + 1).padStart(2, '0'), caption)
  return button
}

export function stats(container: HTMLElement, rows: [string,string][]) {
  container.replaceChildren()
  for (const [label, value] of rows) {
    const row = document.createElement('div')
    const strong = document.createElement('strong')
    strong.textContent = value
    row.append(label, strong)
    container.append(row)
  }
}

export function download(data: unknown, name: string) {
  const link = document.createElement('a')
  const url = URL.createObjectURL(new Blob([JSON.stringify(data)], {type: 'application/json'}))
  link.download = name + '.json'
  link.href = url
  link.click()
  setTimeout(() => URL.revokeObjectURL(url), 10000)
}
