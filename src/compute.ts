import type { Result, Task } from './worker.ts'

export function compute<T extends Task>(task: T, signal: AbortSignal) {
  return new Promise<Result<T>>((resolve, reject) => {
    signal.throwIfAborted()
    const worker = new Worker(new URL('./worker.ts', import.meta.url), { type: 'module' })
    const close = () => {
      worker.terminate()
      signal.removeEventListener('abort', abort)
    }
    const abort = () => { close(); reject(signal.reason) }
    signal.addEventListener('abort', abort)
    worker.onerror = event => { close(); reject(new Error(event.message || '计算线程启动失败')) }
    worker.onmessage = ({ data }) => { close(); data.error ? reject(new Error(data.error)) : resolve(data.value) }
    try { worker.postMessage(task) }
    catch (e) { close(); reject(e) }
  })
}
