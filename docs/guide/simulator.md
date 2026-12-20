# 浏览器模拟器（fea.js 模拟器）

`apps/web` 是 fea.js 自带的前端模拟器 v0.1：不需要服务器，在浏览器里写一段 fea.js 脚本，就能**建模 → 求解 → 看变形动画**。

```bash
# 仓库根目录（D:/OpenSeesRust）
pnpm install
pnpm --filter fea.js build:release     # 生成 release wasm（~979 KB；模拟器性能/体积预算按 release 计）
pnpm dev:web                           # 打开 Vite 输出的本地地址（默认 http://localhost:5173）
```

也可以先 `pnpm build:web` 再 `pnpm --filter feajs-web preview` 预览生产构建。

## 界面

- **顶栏**：示例库下拉（4 个内置示例）、`运行` 按钮（快捷键 `Ctrl/⌘ + Enter`）、状态胶囊（就绪 / 求解中… / 完成 / 失败）。
- **左侧 Monaco 编辑器**：显示当前示例脚本，可直接修改；JS 语法高亮、暗色主题、自动换行。
- **右侧 3D 视口**：节点、单元、支座、荷载箭头、参考网格；鼠标拖动旋转、滚轮缩放、平移；`重置视角` 回到自动适配的初始视角。
- **视口底部控件**：`播放 / 暂停` 变形动画、帧计数（`帧 n / N`）、`变形缩放` 滑杆（×0–×3）、`重置视角`。
- **结果面板**：`title`、分析步、迭代次数、变形帧数、最大位移、`summary.extra` 键值表（节点位移、轴力、反力等）与日志；运行失败时显示错误框（`name` / `code` / `message` / 调用栈）。

切换示例会把对应脚本载入编辑器并清空旧结果/错误/视图，**不会自动运行**——点「运行」执行。

## 内置示例

| 示例 | 模型 | 步数 / 帧数 | 关键结果（release wasm 实测） |
|---|---|---|---|
| Example 1.1 · 2D 三杆桁架 | 4 节点 / 3 杆 `Truss`（`Elastic` E=3000）；节点 4 受 (100, −50) | 1 步 / 2 帧 | 节点 4 位移 `[0.5300927771322838, -0.17789363846931777]`（ux 与既有 golden 同值；uy 在 golden 容差 1e-10 内） |
| Example 3.1 · 2D 钢框架 pushover | 两层两跨（9 节点 / 10 单元）；`Steel01` 纤维截面（16×8，10 纤维）+ `DispBeamColumn2D`（Lobatto 5）；先重力 −120/节点，再 `DisplacementControl` 屋顶 ux 每步 +0.1 | 20 步 / 22 帧 | 顶点 ux = `2.000000`、uy = `-0.012176`；末步基底剪力 ≈ `1016.36`；迭代 `[2,1,1,…,3,3,2,2]` |
| Example 3.3 · 3D 两层空间框架 | 3×3×3 网格（27 节点 / 42 单元：18 柱 + 24 梁）；`ElasticBeamColumn3D` + `Linear3D`；顶层 9 节点 Fx=8、Fz=−12，`LinearSeries` 4 步 | 4 步 / 5 帧 | 顶点节点 27 位移 `[0.284899, 0.000000, -0.032171]`，`|u| = 0.286710` |
| Example 6.1 · 2D 实体简支梁 | 8×2 `FourNodeQuad`（27 节点 / 16 单元，40×10，E=1000，ν=0.25，`PlaneStrain`，厚度 1）；底中节点 5 与顶中节点 23 各 fy=−1 | 1 步 / 2 帧 | 节点 5 `[1.045290e-2, -3.235626e-2]`；节点 23 `[1.045290e-2, -3.235861e-2]`（与既有 golden 一致） |

> 3.1 与 3.3 是为展示非线性多步与 3D 变形**自建的演示模型**（不是 OpenSees 对拍 golden）；1.1 与 6.1 与仓库既有 golden 对齐（数值以实际运行输出为准）。

## 脚本协议

编辑器里写的是**函数体**（不是模块）：Worker 把它包成 `AsyncFunction("fea", code)` 执行。参数 `fea` 是 `fea.js` 命名空间，可 `await`，**必须 `return` 场景对象**：

```js
const { Model, Elastic, Truss } = fea;
const m = new Model({ ndm: 2, ndf: 2 });
// ... 建模、求解 ...
const nodes = [/* Node 句柄，按 tag 顺序 */];
const u = nodes.flatMap((n) => Array.from(n.disp()));   // 每节点 ndf 个分量
return { /* 场景对象，见下 */ };
```

场景对象字段：

| 字段 | 类型 | 说明 |
|---|---|---|
| `title` | `string` | 结果面板标题与视口 HUD 标题 |
| `ndm` / `ndf` | `2 \| 3` / `number` | 空间维数与每节点自由度数（决定 `u` 的步长与旋转分量数量） |
| `mesh.nodes` | `{ tag, x, y, z? }[]` | 节点数组；**`frames[].u` 必须按此数组顺序展平**（`z` 缺省 0） |
| `mesh.elements` | `{ type, nodes: tag[], group? }[]` | `type`: `"truss" \| "beam" \| "quad" \| "tri" \| "shell" \| "brick" \| "sspquad" \| "sspbrick"`；`group: "column"` 用靛蓝色以示区分 |
| `supports` | `{ node, fixed: number[] }[]` | `fixed` = 被固定的**局部 dof 下标**（0=ux, 1=uy, 2=uz(3D), 3=rx…） |
| `loads` | `{ node, values: number[] }[]` | 前 `ndm` 个分量（如 2D `[fx, fy]`、3D `[fx, fy, fz]`），用于绘制荷载箭头 |
| `frames` | `{ label?, u: number[] }[]` | 至少 1 帧；每帧 `u.length = nodes.length × ndf`；多帧时自动往返插值播放 |
| `summary` | `{ ok, steps?, iterations?, maxDisp?, extra? }` | `extra` 的键值会逐行显示在结果面板（建议用足够位数的字符串保留精度） |
| `logs` | `string[]?` | 折叠显示的求解日志 |

`frames[].u` 的布局：按 `mesh.nodes` 顺序，每节点依次为 `[ux, uy, (uz), (rx, ry, rz)]` 的前 `ndf` 个分量。2D 常见 `ndf=2`（ux,uy）或 `3`（ux,uy,rz）；3D 常见 `ndf=6`。

## 变形动画与颜色

- **自动缩放**：取所有帧中最大的节点平动位移 `|u|max`，令 `自动缩放系数 = 0.10 × 模型最大尺寸 / |u|max`，使最大位移大约占模型尺寸的 10%；`变形缩放` 滑杆再乘以 ×0–×3（默认 ×1.00）。
- **播放**：帧之间线性插值、往返循环（约 3.6 s 单程）；`暂停` 冻结当前帧，仍可旋转/缩放/拖滑杆（拖滑杆会立即按当前帧重绘）。
- **支座**：沿主要被约束平动方向画琥珀色小锥 + 底盘（3D 沿 −z，2D 沿 −y；仅约束 ux 时沿 −x）。
- **荷载**：粉色箭头，箭头尖落在节点上；箭头长度按该节点荷载与全局最大荷载之比缩放。
- **颜色**：桁架橙、梁柱蓝（柱靛蓝）、quad/tri/sspquad 绿、壳青、brick/sspbrick 青绿、支座琥珀、荷载粉。
- 连续体与壳单元只画**线框**（梁柱用圆柱），不做实体面、云图/应力着色或内力图。

## 调试与自动化钩子

- `window.__feajsDebug`：`{ ready, editorReady, workerReady, lastRun, framesRendered, view3d, playing, frame, frameCount, title, error, workerVersion }`；`lastRun` 为 `{ ok, title, frameCount, summaryText, elapsedMs, error? } | null`。`document.body.dataset.status` 为 `idle | running | ok | error`。
- `window.__feajsEditor`：`getValue()` / `setValue(code)` / `focus()` / `run()` / `getEditor()`。
- `data-testid`：`example-select`、`run-btn`、`status`、`editor`、`viewport`、`summary`、`error`、`play-btn`、`scale-slider`、`frame-label`。

## 测试与预算

```bash
env -u NODE_OPTIONS pnpm --filter fea.js build:release   # 先确保 release wasm
pnpm check:budget                                        # wasm raw ≤ 1,572,864 B · gzip ≤ 512,000 B
env -u NODE_OPTIONS pnpm test:e2e                        # = 构建 + Playwright（系统 Edge msedge）
```

E2E 使用系统 Edge 的 `msedge` 通道（不下载浏览器）；headless 下以 SwiftShader 软件 WebGL 渲染 3D。详见 [`apps/web/README.md`](../../apps/web/README.md)。

## 已知限制

- 示例脚本在 **Worker 内全权执行**，不是安全沙箱；只适合运行可信脚本。
- 单文件脚本（无多文件/模块导入）；脚本必须 `return` 场景对象，否则报 `badResult`。
- WebGL 不可用时视口显示提示并禁用动画，数值结果/错误面板仍工作。
- 3.1/3.3 为自建演示模型，未新增对拍 golden；1.1/6.1 与既有 golden 对齐。
- 3D 场景仅线框 + 变形动画；无应力云图、时程曲线或图表（v0.1 范围）。
- 主 JS chunk（Monaco + Three）约 3.4 MB（gzip ≈ 868 KB），体积硬预算仅约束 wasm（raw/gzip）。
