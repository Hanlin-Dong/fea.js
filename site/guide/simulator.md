# 浏览器模拟器

fea.js 自带一个纯前端模拟器：不需要服务器，在浏览器里写一段 fea.js 脚本，就能**建模 → 求解 → 看变形动画**。它位于仓库的 `apps/web`。

> 在线演示（GitHub Pages）：<https://hanlin-dong.github.io/fea.js/demo/> · 用户文档：<https://hanlin-dong.github.io/fea.js/>。

## 本地运行

```bash
pnpm install
pnpm build:js:release                  # = pnpm --filter fea.js build:release；生成 release wasm（体积预算按 release 计）
pnpm dev:web                           # 打开 Vite 输出的本地地址（默认 http://localhost:5173）
```

生产构建与预览：

```bash
pnpm build:web
pnpm --filter feajs-web preview
```

> 生产构建默认 `base` 为 `/`（根路径部署）；部署到子路径时需显式配置 `base`。仓库里的 wasm 体积预算：raw ≤ 1.5 MiB、gzip ≤ 500 KB，用 `pnpm check:budget` 复核；如果当前是开发构建（wasm 会大很多），先运行 `pnpm build:js:release`。

## 界面一览

> 模拟器界面文案为英文（下方括注中文含义）。

- **顶栏**：示例库下拉（5 个内置示例）、`Run` 按钮（快捷键 `Ctrl/⌘ + Enter`）、状态胶囊（`Ready` / `Solving…` / `Done` / `Failed`，即就绪 / 求解中 / 完成 / 失败）。
- **左侧 Monaco 编辑器**：当前示例脚本可直接编辑，JS 语法高亮、暗色主题、自动换行。
- **右侧 3D 视口**：节点、单元、支座、荷载箭头、参考网格与坐标轴；拖动旋转、滚轮缩放、右键/双指平移；`Reset view` 回到自动适配的初始视角。
- **视口底部控件**：`Play` / `Pause` 变形动画、帧计数（`Frame n / N`）、`Deformation ×n.nn` 滑杆（×0–×3）、`Reset view`。
- **结果面板**：标题、`Analysis steps`、`Iterations`、`Deformation frames`、`Max displacement`、`summary.extra` 键值表与 `Logs`；失败时显示错误框（错误名、错误码、消息、调用栈），应用不会崩溃，可修改脚本后再运行。

切换示例会把对应脚本载入编辑器并清空旧结果/错误/视图，**不会自动运行**——点 `Run` 执行。

## 内置示例

| 示例 | 模型 | 步数 / 帧数 | 关键结果 |
|---|---|---|---|
| Example 1.1 · 2D 三杆桁架 | 4 节点 / 3 杆 `Truss`（`Elastic` E=3000）；节点 4 受 (100, −50) | 1 步 / 2 帧 | 节点 4 位移 `[0.5300927771322838, -0.17789363846931777]`（与既有 golden 在容差内一致） |
| Example 3.1 · 2D 钢框架 pushover | 两层两跨（9 节点 / 10 单元）；`Steel01` 纤维截面（16×8，10 纤维）+ `DispBeamColumn2D`（Lobatto 5）；先重力 −120/节点，再 `DisplacementControl` 屋顶 ux 每步 +0.1 | 20 步 / 22 帧 | 顶点 ux = `2.000000`、uy = `-0.012176`；末步基底剪力 ≈ `1016.36` |
| Example 3.3 · 3D 两层空间框架 | 3×3×3 网格（27 节点 / 42 单元：18 柱 + 24 梁）；`ElasticBeamColumn3D` + `Linear3D`；顶层 9 节点 Fx=8、Fz=−12，`LinearSeries` 4 步 | 4 步 / 5 帧 | 顶点节点 27 位移 `[0.284899, 0.000000, -0.032171]`，`|u| = 0.286710` |
| Example 6.1 · 2D 实体简支梁 | 8×2 `FourNodeQuad`（27 节点 / 16 单元，40×10，E=1000，ν=0.25，`PlaneStrain`，厚度 1）；底中节点 5 与顶中节点 23 各 fy=−1 | 1 步 / 2 帧 | 节点 5 `[1.045290e-2, -3.235626e-2]`；节点 23 `[1.045290e-2, -3.235861e-2]`（与既有 golden 一致） |
| WASM 插件 · MyDamper 悬臂梁 | 运行时加载 `plugins/my-damper/plugin.wasm`（相对页面基址：本地为 `/plugins/...`，子路径部署如 Pages 为 `/fea.js/demo/plugins/...`；WASM 单轴材料 `MyDamper`）→ `FiberSection`（`RectPatch 4×1`）+ `DispBeamColumn2D`（`Lobatto 5`）悬臂梁（节点 1 `(0,0)` 固支、节点 2 `(100,0)`）；参考荷载 `fy=1`，`DisplacementControl` 节点 2 `uy` 每步 +0.5 × 10 步 | 10 步 / 11 帧 | 节点 2 `uy = 5.000000`、`rz = 0.07499829`；`summary.extra` 含插件名 `MyDamper` 与来源 `/plugins/my-damper/plugin.wasm`（模型同四形态基准，误差 0） |

3.1 与 3.3 是为展示非线性多步与 3D 变形自建的演示模型；1.1 与 6.1 与既有 golden 对齐，插件示例同四形态基准（数值以实际运行输出为准）。插件静态资源 `plugins/my-damper/plugin.wasm` 由 `pnpm build:plugins` 生成并随仓库提供。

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
| `title` | `string` | 结果面板与视口标题 |
| `ndm` / `ndf` | `2 \| 3` / `number` | 空间维数与每节点自由度数 |
| `mesh.nodes` | `{ tag, x, y, z? }[]` | 节点数组；**`frames[].u` 必须按此顺序展平**（`z` 缺省 0） |
| `mesh.elements` | `{ type, nodes: tag[], group? }[]` | `type`: `"truss" \| "beam" \| "quad" \| "tri" \| "shell" \| "brick" \| "sspquad" \| "sspbrick"`；`group: "column"` 用靛蓝色 |
| `supports` | `{ node, fixed: number[] }[]` | `fixed` = 被固定的**局部 dof 下标**（0=ux, 1=uy, 2=uz(3D), 3=rx…） |
| `loads` | `{ node, values: number[] }[]` | 前 `ndm` 个分量。表示**参考/组合荷载**，仅用于绘制方向箭头；`DisplacementControl` / `LinearSeries` 等分析下各帧实际荷载可能不同，箭头不代表逐帧实际值 |
| `frames` | `{ label?, u: number[] }[]` | 至少 1 帧；`u.length = nodes.length × ndf`；多帧自动往返播放 |
| `summary` | `{ ok, steps?, iterations?, maxDisp?, extra? }` | `extra` 键值逐行显示在结果面板 |
| `logs` | `string[]?` | 折叠显示的求解日志 |

`frames[].u` 的布局：按 `mesh.nodes` 顺序，每节点依次为 `[ux, uy, (uz), (rx, ry, rz)]` 的前 `ndf` 个分量。2D 常见 `ndf=2`（ux,uy）或 `3`（ux,uy,rz）；3D 常见 `ndf=6`。

校验规则：`mesh.nodes` 的 `x/y/z` 必须有限（`z` 缺省 0）；`ndm` 为 2 或 3；`ndf` 为 1..6 的正整数；每帧 `u.length === nodes.length × ndf` 且每个值有限；不合法时错误框显示 `FeaError` / `badArgs`，应用不崩溃。

## 变形动画与颜色

- **自动缩放**：取所有帧中最大节点平动位移 `|u|max`，`自动缩放系数 = 0.10 × 模型最大尺寸 / |u|max`，使最大位移约占模型尺寸 10%；滑杆再乘 ×0–×3（默认 ×1.00）。
- **播放**：帧间线性插值、往返循环（约 3.6 s 单程）；暂停后仍可旋转、缩放或拖动滑杆（立即重绘）。
- **支座**：沿主要被约束平动方向画琥珀色小锥 + 底盘。
- **荷载**：粉色箭头，箭头尖落在节点上，长度按全局最大荷载归一。箭头显示 `loads` 中的**参考/组合荷载**（方向示意），不随帧变化，不代表 `DisplacementControl` / `LinearSeries` 等分析下逐帧实际荷载。
- **颜色**：桁架橙、梁柱蓝（柱靛蓝）、quad/tri/sspquad 绿、壳青、brick/sspbrick 青绿、支座琥珀、荷载粉。
- 连续体与壳只画**线框**（梁柱为圆柱），不做实体面、应力云图或内力图。

## 调试与测试

- `window.__feajsDebug`：`{ ready, editorReady, workerReady, lastRun, framesRendered, sceneFramesRendered, view3d, playing, frame, frameCount, title, error, workerVersion }`；`ready` 在页面初始化完成后才为 true；`framesRendered` 仅在活动场景渲染时递增，`sceneFramesRendered` 仅在播放多帧动画时递增（暂停冻结、恢复后继续）。
- `window.__feajsEditor`：`getValue()` / `setValue(code)` / `focus()` / `run()` / `getEditor()`。
- 自动化测试（E2E）默认使用 Windows 系统 Edge（不下载浏览器；可用 `PLAYWRIGHT_CHANNEL` 覆盖）；干净检出的顺序：`pnpm install` → `pnpm build:js:release` → `pnpm build:plugins`（插件静态资源缺失时）→ `pnpm --filter feajs-web test:e2e`。缺少构建产物时脚本会给出明确的前置命令。E2E 共 11 项（含 WASM 插件示例运行时 fetch 断言）；默认截图写 `apps/web/test-results/`，不纳入版本库。
- 默认截图写 `apps/web/test-results/m5-simulator.png`；设置 `FEAJS_DOCS_SCREENSHOT=1` 时才更新 `docs/images/m5-simulator.png`。

## 已知限制

- 示例脚本在 Worker 内全权执行，不是安全沙箱；只运行可信脚本。运行默认 30 s 超时（可用 `window.__feajsTimeoutMs` 覆盖），超时会终止并重建 Worker，错误框报 `FeaError` / `timeout`。
- 单文件脚本（无多文件/模块导入）；`return` 不合法（含非有限 z、位移数组长度不符/非有限等）会报 `badArgs` 并显示错误框。
- WebGL 不可用时视口给出降级提示并禁用动画控件；数值结果面板、错误框与成功状态仍正常工作。
- 荷载箭头显示参考/组合荷载，不代表逐帧实际荷载。
- 仅线框 + 变形动画，无应力云图、时程曲线或图表。
- 3.1 / 3.3 为自建演示模型，不新增对拍 golden；1.1 / 6.1 与既有 golden 对齐。
