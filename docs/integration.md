# 将喷涂 B–C 接入 caramcraftsmanship

目标是在宿主的「相机 → 工艺 → 写入工作站」流程中，把喷涂挂到「工艺」页，与码垛、焊接并列。B 接收已对齐的点云，生成分段轨迹。C 编排运动，预估沉积，检查机器人运动并输出复核草稿。扫描、标定、工件定位由上游完成。

## 挂载和换件

宿主的 `resources/weld.ts` 目前只切换码垛与焊接，`resources/program.ts` 根据焊接面板是否可见决定写入类型。迁移时改用显式的三种工艺状态，选择喷涂时禁用原有写入入口，避免误用上一份码垛路径。

在 `resources/main.ts` 的样本切换逻辑中接入下列模块。示例中的导入路径以本仓库根目录为基准，`inference` 和 `onDraft` 由宿主传入。

```ts
import { mountSpray } from './src/studio.ts'
import type { InferencePort } from './src/types.ts'
import type { SprayDraft } from './src/draft.ts'

function attachSpray(
  root: HTMLElement,
  inference: InferencePort,
  onDraft: (draft: SprayDraft) => void
) {
  const studio = mountSpray(root, { inference, onDraft, demo: false })
  return {
    async select(bytes: ArrayBuffer, name: string, frameId: string) {
      await studio.loadCloud(bytes, name, frameId)
    },
    dispose() { studio.dispose() }
  }
}
```

- 给组件一个空的、具有实际宽高的容器。独立网页启用的 `preferCell` 只在有本机 `/cell/` 网关时使用。嵌入工艺页默认关闭该选项。若要在宿主复用椅子工位，还需在宿主侧代理白名单工位资源和编排调用，并适配 `src/cell.ts` 与 `src/cellScene.ts` 的资源读取。组件使用自己的 Shadow DOM，页签切换可保留实例。关闭面板或移除容器时调用 `dispose()`，同时清理宿主监听和待处理请求。
- 宿主的 `Sample.points` 是相机系预览点，经过抽样。请从完整点云提取单件工件，完成坐标变换与单位换算，再传入含文件头的 NPY v1 字节，要求小端 float32、C 顺序、形状 `[N, 3]`、至少 16 个有限点、文件不超过 64 MiB。工件局部单位为毫米，`frameId` 需标识本次局部基准。
- 换件、换坐标系或切换样本时撤销旧草稿，丢弃迟到回执。B 保留独立喷涂段。坐标转换时位置使用旋转和平移，喷向仅旋转。修改 C 的工艺参数后，按新运动版本重新检查。

## 接入宿主通信

浏览器默认由同源网关代理推理。迁移后注入实现 `InferencePort` 的 Webview 适配器，在扩展宿主发起服务请求。复用 `resources/camera.ts` 已取得的 Webview API，避免重复调用 `acquireVsCodeApi()`。

| 端口 | 迁移约定 |
| --- | --- |
| `health()` | 校验服务健康与协议版本，失败时向界面返回可读错误 |
| `run(input)` | 传递原始文件字节、工件、坐标系与推理模式。在宿主复用 `src/inference.ts` 的校验逻辑，回传进度和任务编号，成功时返回轨迹及来源信息 |
| `signal`、`onProgress` | 两者保留在调用侧，通过独立的取消和进度消息关联请求。取消未确认时保留任务编号和错误，完成早于取消时复核实际终态 |

建议在宿主 `src/extension.ts` 新增喷涂消息分支，以独立的消息类型和字符串请求编号关联回执。相机和程序已有数字编号。大文件可由宿主按样本标识保留原始字节，按完整摘要校对，避免重复传输或转成 JSON 数字数组。

## 构建与验证

宿主现有构建逐文件输出 ESM。迁移时单独打包喷涂入口，保留 Vite 对 `?raw`、`?inline` 和 Web Worker 的处理。将入口和依赖资源纳入 Webview 允许的本地资源目录，使用宿主资源 URI。按现有 CSP 为 Shadow DOM 样式提供允许的样式来源或 nonce。Worker 可打包成单文件，按 Webview 支持的方式加载，使用 Blob 时需允许对应的 `worker-src`。保持推理网络访问在扩展宿主侧。

联调时检查换件、取消、回执乱序、退出重开，以及 Worker 能否实际计算沉积和运动检查。**C 的输出仅供复核。** 通用模式采用固定外轴和简化工具。交大椅子模式使用原生分度编排和 Tool3 关节解，仍有未规划转场与未检查范围。不要将 `SprayDraft` 传给宿主原有程序写入接口或用于生成、下发机器人程序。
