import { mountSpray } from './studio.ts'

const app = document.querySelector<HTMLElement>('#app')!
try {
  const preferCell = new URLSearchParams(location.search).get('station') !== 'demo'
  const studio = mountSpray(app, { demo: true, preferCell })
  if (import.meta.hot) import.meta.hot.dispose(studio.dispose)
} catch (e) {
  app.textContent = '工作台无法启动。请使用支持 WebGL 2 的浏览器并开启图形加速。' + String(e)
}
