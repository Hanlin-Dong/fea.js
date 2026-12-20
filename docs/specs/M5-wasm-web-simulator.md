# M5 · WASM 绑定复核 + 前端模拟器 v0.1

> 状态：**实现完成（2026-12-21，提交 `3fec497`；独立审查修订随后）** —— 独立 codex 审查结论：**基本正确，但有 2 处 major 需修订（高置信）**（0 blocker · 2 major · 12 minor · 3 nit），已全部修订/说明，见 §12；审查报告 `docs/reviews/codex-independent-review-M5-2026-12-21.md`。
> 对应计划：[`docs/02-feajs-开发计划.md`](../02-feajs-开发计划.md) §M5 / §1.5；进度记录：[`docs/00-开发路径.md`](../00-开发路径.md) §3h。
> 用户文档：[`docs/guide/simulator.md`](../guide/simulator.md) · [`site/guide/simulator.md`](../../site/guide/simulator.md) · [`apps/web/README.md`](../../apps/web/README.md)。

## 1. 目标与非目标

**目标**

1. 复核 `packages/fea.js` 的 wasm 绑定/facade/`index.d.ts` 完整性：M1–M4 全部类在 node 与浏览器入口可导出、类型声明齐全；补 `init()` 的类型声明与 node 同构导出。
2. 交付 `apps/web` **前端模拟器 v0.1**：Monaco 编辑器写 fea.js 脚本 → module Worker 里用 wasm 求解 → Three.js 视图（节点/单元/支座/荷载箭头 + 变形动画）→ 结果面板与错误框；内置 4 个示例（Example 1.1 / 3.1 / 3.3 / 6.1）。
3. Playwright E2E（默认系统 Edge `msedge`，`PLAYWRIGHT_CHANNEL` 可覆盖，不下载浏览器）≥6 tests → 实际 **10 tests**，含 Example 3.3（3D 变形动画 Gate + 暂停冻结/恢复）、无 WebGL 降级、Worker 超时重启、场景校验；截图默认写 `apps/web/test-results/m5-simulator.png`（gitignore），仅 `FEAJS_DOCS_SCREENSHOT=1` 时更新 `docs/images/m5-simulator.png`。
4. wasm 体积预算脚本（release raw ≤ 1,572,864 B / gzip ≤ 512,000 B）并实测；`test:e2e` 自举前置检查 `ensure-fea-dist.mjs`；同步 spec / `docs/00` / README / guide / site 文档。

**非目标（本切片不做）**

- 3D 实体/壳的表面渲染、应力云图、内力图、时程曲线/图表（计划 §1.3：先线框 + 变形）。
- 新建 `wasm-bindgen-test` 套件（见 §10 偏差）；新增 OpenSees golden / 修改既有 golden 或既有 `examples/*.js`。
- 新增 Rust 求解能力、运行器多文件脚本/模块导入、真正的沙箱隔离。
- Playwright 下载 Chromium/Firefox/WebKit；CI 接入（`.github/workflows` 未改）。

## 2. WASM 绑定复核

### 2.1 发现并修复的问题

| 问题 | 影响 | 修复 |
|---|---|---|
| `dist/fea.js`（浏览器入口）同时 `import init, * as wasm from "./wasm-web/feajs_wasm.js"` 与 `export async function init(...)` | **非法 ESM**（`Identifier 'init' has already been declared`）：Vite 8 / Rolldown 构建直接 PARSE_ERROR；M1–M4 期间浏览器入口从未被真正打包验证（M0 hello 之后 facade 新增了 `export function init`） | `packages/fea.js/scripts/build.mjs`：默认导入改名 `__wasmInit`，`const __initWasm = __wasmInit;`（导出签名不变；`init()` 仍 await wasm 默认初始化并调用 `__registerFacadeClasses()` 登记 `Node`/`ElasticMembranePlateSection`） |
| node 入口没有 `init` 导出 | 同一份脚本 `await init()` 在 node 下不可用（同构脚本/示例脚本需分支） | node 入口补 `export const init = async () => {};`（异步 no-op；wasm 在 import 时已加载） |
| `index.d.ts` 缺 `init` 声明 | TS 用户/打包器看不到 `init` | `index.d.ts` 顶部补 `export declare function init(input?: any): Promise<any>;` |

修复后 `node --check packages/fea.js/dist/fea.js` 与 `node --check packages/fea.js/dist/index.js` 均通过；`pnpm --filter feajs-web build` 可正常打包浏览器入口（之前报 PARSE_ERROR）。

### 2.2 覆盖审计（脚本化，非仅手查）

- `dist/wasm-web/feajs_wasm.d.ts` 导出 **41 个类**（`Analysis` … `Truss`）→ node/web 入口 destructuring re-export 均覆盖，`index.d.ts` 均有 `export declare class`。
- facade 另有 **7 个 JS 规格类**（`RectPatch`、`StraightLayer`、`CircPatch`、`FiberSection`、`ZeroLengthSection`、`DispBeamColumn2D`、`ForceBeamColumn2D`）→ `index.d.ts` 共 **48 个类**。
- 对 41+7 个类逐个抽取 wasm-web `.d.ts` 的公开方法/getter 名并与 facade `index.d.ts` 对照：**facade 暴露 API（`packages/fea.js/dist/index.d.ts`）0 缺口**（脚本输出 `method gaps: []`）。
- **审计范围排除（显式列出）**：wasm 原始 `feajs_wasm.d.ts` 中的生命周期/内部/底层方法不要求出现在 facade，也不计入缺口 —— `free()`（41 个类各一个）、`Model.addTruss / addBeam2D / addBeam3D / addBrick / addDispBeam2D / addForceBeam2D / addFourNodeQuad / addSSPbrick / addSSPquad / addTri31 / addZeroLengthSection`、`Node.__fix` 等，共 **53 个名称差异**；facade 通过 `addElement` 分派与 JS 侧封装暴露用户所需 API。
- 运行时：`import * as fea from "fea.js"`（node）→ `typeof fea.init === "function"`，`await fea.init()` 返回 `undefined`，随后 `version()` = `0.1.0-dev`；`pnpm test`（vitest 直接 import dist）全绿。

> 说明：审计只做「名称/可导出性」层面；语义由 vitest 的 156 个测试（L1–L4 golden 等）覆盖。wasm 包本身（结构体/trait 实现）本切片未改 Rust 代码。

## 3. 模拟器架构

```
┌─────────────── main thread (src/main.js) ───────────────┐         ┌──────── module worker (src/worker.js) ────────┐
│ Monaco 编辑器 (feajs-dark)                              │         │ import * as fea from "fea.js"                │
│   └─ getValue() ──▶ postMessage({type:"run", id, code}) ──┼────────▶│ await fea.init()（仅一次）                    │
│   worker.onmessage: 忽略过期 id                          │◀────────┼─ postMessage({id, ok:true, result, elapsedMs})│
│     ├─ ok: validateScene → viewer.setScene(result)      │         │   result = await AsyncFunction("fea", code)(fea)│
│     │      → renderSummary → debug.lastRun              │         │   失败 → {id, ok:false, error:{name,code,message,stack}, elapsedMs} │
│     └─ error: showError → debug.lastRun.ok=false        │         │   结果经 toPlain() 归一（TypedArray→Array）    │
│ Three.js viewer (src/viewer.js) ← requestAnimationFrame │         └───────────────────────────────────────────────┘
└─────────────────────────────────────────────────────────┘
```

### 3.1 Worker 协议（`src/worker.js`）

- 启动：module worker 顶层 `import * as fea from "fea.js"`，立即 `fea.init()`；完成/失败分别 `postMessage({ type: "ready", version })` / `{ type: "fatal", error }`；主线程可发送 `{ type: "warmup" }` 触发重播 ready（避免监听器注册晚于 worker 启动的竞态）。
- 运行请求：`{ type?: "run", id: number, code: string }`（只要 `typeof msg.code === "string"` 即按运行处理）。主线程维护递增 `runSeq`/`activeRunId`，**忽略过期响应**。
- 执行：`const fn = new AsyncFunction("fea", code); const result = await fn(fea);` —— 脚本是函数体，可用 `await`，必须 `return`。Worker 不注入任何其它全局（仅 `fea` 参数；`self`/`postMessage` 为 worker 固有）。
- 成功响应：`{ id, ok: true, result, elapsedMs }`；`elapsedMs = performance.now()` 差值（含 `await init()` 首次等待与求解）。
- 失败响应：`{ id, ok: false, error: { name, code, message, stack }, elapsedMs }`；`code` 取 `err.code`（`FeaError` 如 `badArgs`/`nonFinite`/`convergence`），普通 `Error` 为 `null`；`name` 如 `FeaError` / `SyntaxError` / `Error`。
- `toPlain(value)`：递归把 `Float64Array` 等 TypedArray 归一成普通数组，丢弃 `undefined`/函数/symbol；深度上限 16，**防深层递归/循环（不限制宽度/超大数组）**。
- **超时与重启**：主线程 `run()` 设置运行定时器（默认 **30 s**，可用 `window.__feajsTimeoutMs` 覆盖，E2E 用 1200）；超时（或收到前先清定时器）→ `worker.terminate()` → 丢弃旧 Worker 迟到消息（`w !== worker` 守卫）→ 新建 Worker 并 `postMessage({type:"warmup"})` 重新 ready 握手 → 错误框显示 `FeaError`（`name="FeaError"`、`code="timeout"`）→ 解除 `running`、按钮恢复（新 Worker ready 后启用），随后可继续运行其他脚本。
- 主线程校验 `validateScene(result)`：必须有 `mesh.nodes`（非空、每项有限 `tag/x/y`，`z` 可缺省 0 但若给出必须有限）、`mesh.elements`（数组）、`frames`（非空、每帧 `u` 为数组/TypedArray 且 `u.length === nodes.length × ndf`、每个值有限）、`ndf ∈ 1..6` 正整数、`ndm ∈ {2,3}`；不合法 → `showError({ name: "FeaError", code: "badArgs", message })`（错误框显示、不崩溃）。viewer 侧同样按 `ndf` 安全读取分量并补/裁剪到 `nodes.length × ndf`（防御性兜底）。

### 3.2 场景对象 schema

```js
return {
  title: "Example 1.1 — 2D 三杆桁架",          // string
  ndm: 2, ndf: 2,                               // 2 | 3; 1..6
  mesh: {
    nodes: [{ tag: 1, x: 0, y: 0, z: 0 }, ...], // 与 frames[].u 顺序一致（按数组顺序，不是 tag 排序）
    elements: [{ type: "truss", nodes: [1, 4], group: "杆 1" }, ...],
  },
  supports: [{ node: 1, fixed: [0, 1] }],       // fixed = 被固定的局部 dof 下标（0-based；0=ux,1=uy,2=uz(3D),3=rx…）
  loads: [{ node: 4, values: [100, -50] }],     // 前 ndm 个分量；参考/组合荷载（仅用于方向箭头）
  frames: [{ label: "t = 0", u: [/* nodes × ndf 展平 */] }, ...], // ≥1 帧
  summary: {
    ok: true, steps: 1, iterations: [1],
    maxDisp: { value: 0.5591462232508322, node: 4 },
    extra: { "节点 4 位移 ux": "0.5300927771322838", "节点 4 位移 uy": "-0.17789363846931777" },
  },
  logs: ["run(1): ok=true ..."],                // 可选
};
```

- `type` 决定颜色与图元：`truss`（橙，细圆柱）、`beam`（蓝，圆柱；`group: "column"` 靛蓝）、`quad`/`tri`/`sspquad`（绿，线框）、`shell`（青，线框）、`brick`/`sspbrick`（青绿，线框）；未知类型按淡蓝线框处理。
- `u` 每节点分量布局与 fea.js dof 一致：`ndm=2, ndf=2 → [ux,uy]`；`ndm=2, ndf=3 → [ux,uy,rz]`；`ndm=3, ndf=6 → [ux,uy,uz,rx,ry,rz]`。viewer 只取前 `ndm` 个平动分量（按 `ndf` 边界安全读取：`ndf=1` 时仅 ux，`ndf=2` 时 ux/uy，`ndf≥3` 时取 uz）做位移与插值，转角分量仍原样保存在帧里。
- `loads` 口径：表示**参考/组合荷载**（方向示意），不随帧变化；在 `DisplacementControl` / `LinearSeries` / `loadConst` 等分析下各帧实际荷载可能不同（如 Example 3.1 侧向参考荷载随位移控制加载变化、Example 3.3 参考值随 t=1..4 放大），视图箭头不代表逐帧实际荷载。
- viewer 对缺失分量补 0（对 `ndf` 越界分量安全取 0）、对未知节点 tag 的单元跳过、`frames` 为空时退化为单帧零位移（主线程校验已拒绝空 frames）；缺 `summary` 时由主线程从最大帧位移兜底。

### 3.3 Three.js 视图（`src/viewer.js`）

- 坐标：2D 模型在 `z=0` 的 x-y 平面、相机从 +z 正投影式透视观察（up=(0,1,0)）；3D 模型 z 轴朝上（up=(0,0,1)）、等轴测方向 `(1.05, −1.35, 0.9)`；`OrbitControls`（阻尼、旋转/缩放/平移），`重置视角` 按包围盒重新适配（`PerspectiveCamera(40°)`）。相机距离按**垂直/水平 FOV 较小者**计算（`hFov = 2·atan(tan(fov/2)·aspect)`，竖屏/窄视口不横向裁切）；退化模型（包围盒最大边长 < 1e-6，如单节点/所有节点重合）用固定单位尺度 `modelSize = 1`，`near = max(dist/400, 1e-6)`、`far = max(dist·30, 1)`。
- 场景：`GridHelper`（2.4×最大尺寸，旋转到 x-y 平面，3D 放在 `z=min.z`）、`AxesHelper`、静态节点小球（灰蓝）、未变形线框（淡影）、淡色球节点；变形组：每节点亮色小球 + 2 节点构件圆柱（`CylinderGeometry` 单位几何缩放/四元数对齐）+ 多节点构件 `LineSegments`（4 节点 4 边、3 节点 3 边、8 节点 12 边）。
- 支座：按 `fixed` 中含 `fz(2)`（3D）→ 沿 −z；否则 `uy(1)` → −y；否则 `ux(0)` → −x；画琥珀色锥（尖在节点）+ 底盘（扁圆柱）。仅约束转动时默认沿 −z/−y 放置记号。
- 荷载：`values` 前 `ndm` 分量组成向量；箭头长度 `0.16×模型尺寸 × (0.28 + 0.72·|F|/|F|max)`，`ArrowHelper` 箭头尖落在节点上（原点 = 节点 − dir·len），色 `#f472b6`。`loads` 是**参考/组合荷载**，不随帧变化（图例文字「荷载（参考）」）。
- 材质：`MeshLambertMaterial`（非 PBR）+ `HemisphereLight` + 单 `DirectionalLight` —— 减少软件 WebGL（SwiftShader）逐帧开销；柱/节点/支座/圆柱共用几何/材质并打 `userData.shared = true` 标记，`disposeObject()` 跳过共享资源（清场/重跑不重建共享 GPU 资源），`viewer.dispose()` 才释放共享几何/材质 + `renderer.dispose()` + `controls.dispose()` + 取消 RAF + 移除 ResizeObserver/`webglcontextlost` 监听（幂等）；主线程在 `pagehide`/`beforeunload` 调用 `viewer.dispose()` 并终止 Worker。
- **变形动画**：对 `frames` 线性插值，往返循环（`0→N−1→0`，单向约 3.6 s）；`phase += dt·(N−1)/3.6`（`dt` 上限 0.25 s）；默认自动播放（`frameCount > 1`），`setPlaying(false)` 冻结，`setScale(k)` 在暂停时也立即重绘当前帧。
- **自动缩放**：`autoScale = 0.10 × modelSize / maxDisp`（`modelSize` = 节点包围盒最大边长；`maxDisp` = 所有帧中最大节点平动位移，按 `min(ndm, ndf)` 分量安全计算）；零位移时 `autoScale = 1`，`getState().maxDisp` 返回真实 `0`（不再用 `0.1·modelSize` 反推）；滑杆 0–300% 映射 `scaleFactor = pct/100`（默认 ×1.00）。
- 帧计数：`displayPhase` → `frameIndex = Math.round(displayPhase)`，主线程显示 `帧 {frameIndex+1} / {frameCount}`。`framesRendered` 仅在**存在活动场景**时递增（`current !== null`，空闲 RAF 不计）；`sceneFramesRendered` 仅在活动场景且 `playing && frameCount > 1` 时递增（暂停冻结、恢复继续）。两者均暴露在 `getState()`/`onTick`/`__feajsDebug`。
- `ResizeObserver` 监听视口容器，`renderer.setSize(w, h, false)` + 更新 `camera.aspect`；`pixelRatio ≤ 2`。
- WebGL 失败：`createViewer` 抛错或 `!viewer.ok` 时**不丢弃数值结果** —— `handleResult()` 仍执行 `validateScene` → `renderSummary` → `setStatus("ok")` → `debug.lastRun`（仅跳过 `viewer.setScene()` 并按 `ndm`/节点 `z` 估算 `is3d`/`frameCount`），视口 `#viewer-fallback` 显示降级提示；`webglcontextlost` 亦显示提示（`preventDefault`）。
- 渲染循环：`requestAnimationFrame` 持续运行，每帧 `renderer.render` 后在活动场景下递增 `framesRendered`（播放多帧动画时再递增 `sceneFramesRendered`）并回调 `onTick`（`framesRendered`、`sceneFramesRendered`、`playing`、`frameIndex`、`frameCount`）。

### 3.4 主线程 / UI（`src/main.js`、`src/style.css`、`index.html`）

- 顶栏：品牌「fea.js 模拟器」、示例下拉 `select[data-testid=example-select]`（4 项）、运行按钮 `[data-testid=run-btn]`（「运行」+ `Ctrl/⌘ ↵` 提示）、状态胶囊 `[data-testid=status]`（`data-state=idle|running|ok|error`，文本 就绪 / 求解中… / 完成 / 失败）；`document.body.dataset.status` 同步。
- 布局：`grid` 两列（左 Monaco、右视口 + 结果面板），窄屏（≤1040px）堆叠、页面滚动；面板内部滚动，`body` 不出现双滚动条；暗色 `#0f1115` 基底、`#161a20` 面板、`#242b35` 描边、青/蓝强调、成功绿/失败红；等宽字用于数值。`≤640px` 时 `.viewport-controls` 允许换行（`flex-wrap: wrap`、`white-space: normal`、`max-width: calc(100% - 16px)`）并压缩按钮/滑杆，320–375 px 视口不被裁切。
- 示例切换：`loadExample(id)` → `editor.setValue(code)` + 清空结果/错误/视图/`debug.lastRun` + 状态回「就绪」（**不自动运行**）。
- 运行：`run()` 禁用按钮/下拉、清空旧场景、状态 `running`、发送 `{type:"run", id, code}` 并启动**超时定时器**（默认 30 s，`window.__feajsTimeoutMs` 覆盖）；超时 → `terminate()` + 重建 Worker + `FeaError`/`timeout` + `setBusy(false)`；收到响应（成功/失败）清定时器；收到响应后启用按钮。
- 结果面板 `[data-testid=summary]`：标题、耗时（worker `elapsedMs`）、分析步、迭代次数、变形帧数、最大位移（值 + 节点）、网格规模、`summary.extra` 表格（`<code>` 原样输出，保留完整精度字符串）、可折叠日志（`logs`）。无 WebGL 时同样渲染（场景元信息显示 `· 无 WebGL（仅数值结果）`）。
- 错误区 `[data-testid=error]`（默认 `hidden`）：错误徽标 + `name` + `code` + 消息 + 调用栈折叠；`FeaError` 显示如 `FeaError` / `badArgs`（场景校验）/ `timeout`（Worker 超时）；普通 Error 显示 `Error` / 消息；无 WebGL 不再走错误路径（仅视口降级提示）。
- Monaco：`monaco-editor/editor/editor.api.js`（核心 API，比整包 `monaco-editor` 小）+ `monaco-editor/languages/definitions/javascript/register.js`（JS 词法/高亮）+ `editor.worker.js?worker` 配 `self.MonacoEnvironment.getWorker`；自定义主题 `feajs-dark`；`automaticLayout`、`wordWrap: "on"`、`minimap: off`、`fontSize 13/lineHeight 20`、抗锯齿等；`editor.addCommand(CtrlCmd|Enter, run)` + 全局 `keydown` 兜底。
- 缩放滑杆 `[data-testid=scale-slider]`（0–300，步 5，默认 100）→ `viewer.setScale(pct/100)` + `#scale-label` 显示 `变形 ×1.00`；播放按钮 `[data-testid=play-btn]`（`data-playing=true|false`，文案 ▶ 播放 / ⏸ 暂停，同时写在 canvas 的 `data-playing`）；`重置视角`。
- 调试钩子（E2E 契约）：

```js
window.__feajsDebug = {
  ready: true,              // 初始 false；boot() 完成（编辑器/视口/Worker 启动流程走完）后置 true
  editorReady: false, workerReady: false,
  lastRun: null,            // 成功: { ok:true, title, frameCount, summaryText, elapsedMs }
                            // 失败: { ok:false, title:null, frameCount:0, summaryText:"", elapsedMs, error:{name,code,message} }
  framesRendered: 0,        // viewer RAF 累计渲染帧数（仅活动场景存在时递增）
  sceneFramesRendered: 0,   // 活动场景播放多帧动画时的帧数（暂停冻结、恢复继续）
  view3d: false,            // 场景为 3D（ndm===3 或任意 z≠0）且 viewer 成功建场
  playing: false, frame: 0, frameCount: 0, title: null, error: null,
  workerVersion: "0.1.0-dev",
};
window.__feajsEditor = { getValue, setValue, focus, run, getEditor };
```

- 可访问性：`<canvas id="viewport" role="img" aria-label="有限元模型 2D/3D 变形动画视图">`；播放按钮同步 `aria-label`（播放/暂停变形动画）与 `data-playing`；状态胶囊 `role="status" aria-live="polite"`；`clearSceneView()` 通过 `syncPlayButton(false)` 统一重置按钮（含 `aria-label`）。

## 4. 示例库（`apps/web/src/examples/`）

4 个脚本以 `?raw` 导入（`src/examples/index.js`），每个文件顶部带 SPDX 注释；全部为函数体（参数 `fea`）并 `return` 场景对象；clean-room 自写。

| 示例 | 模型与求解 | 帧 | 实测关键结果 | 与既有 golden |
|---|---|---|---|---|
| `example1_1.js`（Example 1.1） | 4 节点（1–3 固定 ux,uy；4 自由）/ 3 杆 `Truss` A=10,5,5，`Elastic` E=3000；`plainPattern().nodalLoad(n4,{fx:100,fy:-50})`；`analysis("static",{solver:"bandGeneral"}).run(1)` | 2（t=0 / 线性静力解） | 节点 4 `[0.5300927771322838, -0.17789363846931777]`；杆轴力 `43.93518887597901 / -57.54632213185306 / -55.311438718875124`；`maxDisp=0.5591462232508322`（节点 4）；1 步 `[1]` | `L1_example1_1`（rtol 1e-10）：ux 同值，uy 与 golden `-0.1778936384693177` 差 ≤1e-16 量级 |
| `example3_1.js`（Example 3.1） | 两层两跨钢框架：9 节点（底层 3 节点全固定，ndf=3）/ 10 单元（6 柱 + 4 梁），`DispBeamColumn2D` + `FiberSection(RectPatch 16×8, ny=10, nz=1, Steel01 Fy=50, E=29000, b=0.01)` + `Lobatto(5)`；先 `ConstantSeries` 重力 fy=−120/节点（6 节点）1 步；再 `plainPattern()`（LinearSeries）一层 fx=100、屋顶 fx=200 + `DisplacementControl(node=屋顶中节点, dof="ux", step=0.1)` + `NewtonRaphson(tol=1e-8, maxIter=60)` ×20 步 | 22（t=0、重力、pushover 1…20） | 20 步全部收敛；迭代 `[2,1,1,1,1,1,1,1,1,1,1,1,1,1,2,2,2,3,3,2,2]`；屋顶节点 8 `ux=2.000000, uy=-0.012176`；末步基底剪力 `Vx=1016.36`、竖向反力合计 `-720.00`；`maxDisp=2.001878884641023`（节点 9）；构件屈服后刚度明显退化（前 13 步每 0.1 in 约 +51.9 kip，末几步约 +23 kip） | 自建演示模型，**无新 golden / 未对 OpenSees 对拍**；仅使用已由 L2 golden 验证的 `Steel01`/`FiberSection`/`DispBeamColumn2D`/`DisplacementControl` |
| `example3_3.js`（Example 3.3 · Gate） | 3×3×3 节点（27 节点，ndm=3 ndf=6；底层 9 节点固支 6 dof）/ 42 单元（18 柱：`ElasticBeamColumn3D` A=24,E=29000,G=11200,J=150,Iy=Iz=2500,`Linear3D(vecxz=[1,0,0])`；24 梁：A=20,G=11200,J=100,Iy=2000,Iz=3000,`vecxz=[0,0,1]`）；顶层 9 节点 `nodalLoad({fx:8, fz:-12})`；`plainPattern()` 默认 LinearSeries；`analysis("static",{solver:"bandGeneral"})` 每次 `run(1)` ×4 | 5（t=0、第 1…4 步） | 4 步，每步 `iterations=[1]`；末步顶点节点 27 `[0.284899, 0.000000, -0.032171]`，`|u|=0.2867095357627978`；`view3d=true`；自动缩放系数 ≈83.7（最大位移 ×83.7 ≈ 24 = 0.1×240） | 自建演示模型，**无新 golden / 未对 OpenSees 对拍**；使用 L2-06 已对拍的 `ElasticBeamColumn3D`/`Linear3D` |
| `example6_1.js`（Example 6.1） | 8×2 `FourNodeQuad` 网格（27 节点 / 16 单元；40×10；`ElasticIsotropic` E=1000, ν=0.25；`thickness:1`, `type:"PlaneStrain"`）；节点 1 固定 ux,uy，节点 9 约束 uy；节点 5、23 各 fy=−1（`ConstantSeries`）；`analysis("static",{solver:"bandGeneral"}).run(1)` | 2 | 节点 5 `[1.045290e-2, -3.235626e-2]`；节点 23 `[1.045290e-2, -3.235861e-2]`；反力合力 `[-4.198031e-16, 2.000000e+0]`；单元 1 GP0 应力 `[8.791108e-2, -2.908244e-1, -1.355968e-1]`；`maxDisp=0.034110587146476794`（节点 14）；1 步 `[1]`；与 `examples/example6_1_solid_beam.js` 输出逐值一致 | `L4_continuum_2d` → `values.example6_1`（rtol 1e-9）一致 |

模型规模与渲染：3.1 的单元全部为 2 节点梁 → 圆柱渲染；6.1 的 16 个 quad → 绿色线框 + 27 节点；3.3 → 42 根圆柱 + 27 节点 + 9 支座锥 + 9 荷载箭头（在 SwiftShader 下也可交互，3D 截图见 `docs/images/m5-simulator.png`）。示例返回的 `loads` 均为**参考/组合荷载**（用于方向箭头）：3.1 侧向为 `DisplacementControl` 参考值（不随 20 个 pushover 步放大显示）、竖向为重力常量；3.3 为 `LinearSeries` t=1 参考值（实际随 t=1..4 放大），不代表逐帧实际荷载。示例数值/模型未改，仅补充注释与文档口径。

## 5. 预算与构建产物

### 5.1 wasm 体积（`apps/web/scripts/check-budget.mjs`）

- 读取 `packages/fea.js/dist/wasm-web/feajs_wasm_bg.wasm`（必需）与 `wasm-node`（存在则检查）；`raw = buf.byteLength`，`gzip = zlib.gzipSync(buf, { level: 9 }).byteLength`。
- 门限：**raw ≤ 1,572,864 B（1.5 MiB）**、**gzip ≤ 512,000 B**；失败退出码 1；若 raw 超限且 `dist` 可能是 dev 构建，打印提示 `env -u NODE_OPTIONS pnpm --filter fea.js build:release`。
- 实测（release，2026-12-21）：`wasm-web` 与 `wasm-node` 均 **raw 979,093 B（956.1 KiB / 0.93 MiB）· Node zlib gzip-9 345,230 B（337.1 KiB）** → 通过（余量 raw 593,771 B、gzip 166,770 B）。命令行 `gzip -9 -c` 实测 **343,131 B**（zlib 头/压缩参数差异，二者均低于 512,000 B）。
- 脚本接线：`apps/web/package.json` `check:budget`；根 `package.json` `check:budget`、`build:web`、`test:e2e`。

### 5.2 web 构建（`env -u NODE_OPTIONS pnpm --filter feajs-web build`，Vite 8.4.4 / Rolldown）

| 产物 | 大小 | gzip |
|---|---|---|
| `dist/index.html` | 5.86 kB | 2.02 kB |
| `dist/assets/worker-*.js`（求解 Worker，含 `fea.js` web 入口 + wasm 胶水） | 66.58 kB | — |
| `dist/assets/editor.worker-*.js`（Monaco 语言服务 worker） | 340.21 kB | — |
| `dist/assets/feajs_wasm_bg-*.wasm`（release wasm，Vite 资源） | 979.09 kB | 348.86 kB（Vite 统计） |
| `dist/assets/index-*.css`（Monaco + 应用样式） | 106.55 kB | 17.86 kB |
| `dist/assets/javascript-*.js`（Monaco JS 词法懒加载 chunk） | 5.26 kB | 2.05 kB |
| `dist/assets/index-*.js`（应用 + Monaco 核心 + Three.js，单 chunk） | 3,389.78 kB | 868.69 kB |

- 配置：`worker: { format: "es" }`（保留 module worker 的 `import.meta.url`，wasm 由 Vite 发到 assets 并在 Worker 内 `fetch`/`instantiateStreaming`）；`build.target: "esnext"`；`chunkSizeWarningLimit: 8000`（Monaco 单 chunk 大于默认 500 kB；硬预算只约束 wasm）。`base` 默认 `/`（`dist/index.html` 引用 `/assets/...` 绝对路径，仅适合根路径部署；子路径部署需显式配置 `base`，见 `vite.config.js` 注释与 README）。
- 主 chunk 未拆 vendor（Monaco 按需语言 chunk 已有 `javascript-*.js`）；可接受为 v0.1 范围，记录为后续优化。

## 6. Playwright E2E

**配置**（`apps/web/playwright.config.js`）

- `testDir: "./e2e"`、`timeout: 60_000`、`expect.timeout: 15_000`、`fullyParallel: false`、`workers: 1`、`reporter: [["list"]]`。
- `use`: `channel: process.env.PLAYWRIGHT_CHANNEL || "msedge"`（默认本机系统 Edge `159.0.4402.55`，**不下载** Playwright 浏览器；其他 OS 可设 `PLAYWRIGHT_CHANNEL=chromium` 并先安装 Playwright 浏览器，或指定已安装 channel；未做跨 OS 实测）、`headless: true`、`viewport: 1440×900`、`baseURL: http://127.0.0.1:4173`、`screenshot: "only-on-failure"`、`trace: "off"`；`launchOptions.args = ["--use-gl=angle","--use-angle=swiftshader","--enable-unsafe-swiftshader","--ignore-gpu-blocklist"]`（headless 软件 WebGL；实测 `view3d === true` 且 Three.js 画面正常）。
- `webServer`: `node node_modules/vite/bin/vite.js preview --port 4173 --strictPort --host 127.0.0.1`；`url: http://127.0.0.1:4173`；`reuseExistingServer: false`；`timeout: 120_000`。
  - 与任务书模板的**偏差**：加 `--host 127.0.0.1`。原因：本机 `vite preview` 默认只监听 `localhost`（Windows 解析为 IPv6 `::1`），Playwright 轮询 `127.0.0.1` 120 s 超时；显式 `--host 127.0.0.1` 后正常。
- **自举**（`apps/web/scripts/ensure-fea-dist.mjs`）：`packages/fea.js/dist` 被 gitignore，干净检出时不存在；`test:e2e = node scripts/ensure-fea-dist.mjs && pnpm build && playwright test`。脚本检查 `dist/{index.js,fea.js,index.d.ts,wasm-web/feajs_wasm.js,wasm-web/feajs_wasm_bg.wasm,wasm-node/feajs_wasm.js,wasm-node/feajs_wasm_bg.wasm}`，缺失则打印前置命令（`pnpm install` → `pnpm build:js:release`（推荐 release，满足预算）或 `pnpm build:js`（dev，仅功能）→ 重试 `pnpm --filter feajs-web test:e2e`）并退出 1；dev 构建只警告不阻断（预算由 `check:budget` 单独把关）。根 `package.json`: `"build:js:release": "pnpm --filter fea.js build:release"`、`"test:e2e": "pnpm --filter feajs-web test:e2e"`。本机运行前加 `env -u NODE_OPTIONS` 以避开 safe-delete shim。
- **截图策略**：默认写 `apps/web/test-results/m5-simulator.png`（已 gitignore，不会弄脏受跟踪文件）；仅 `FEAJS_DOCS_SCREENSHOT=1` 时写 `docs/images/m5-simulator.png`。更新文档截图：`FEAJS_DOCS_SCREENSHOT=1 env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e`（bash；PowerShell 用 `$env:FEAJS_DOCS_SCREENSHOT = "1"; ...`）。
- 忽略：根 `.gitignore` 追加 `apps/web/test-results/`、`apps/web/playwright-report/`、`apps/web/blob-report/`；`**/dist` 原本已忽略。

**测试清单**（`apps/web/e2e/simulator.spec.js`，**10 tests**，全部通过）

| # | test | 断言要点 |
|---|---|---|
| 1 | 页面加载 | 标题 `fea.js 模拟器`；示例下拉 ≥4 项且含 Example 1.1/3.1/3.3/6.1；等 `__feajsDebug.ready && editorReady && workerReady`；`.monaco-editor` 可见、`[data-testid=editor]` 可见、canvas 可见且 `role="img"`；初始编辑器值为 Example 1.1；375 px 视口下 `.viewport-controls` 允许换行且 `left ≥ 0`、`right ≤ vw`、`width ≤ vw − 8`；无 `pageerror` |
| 2 | Example 1.1 | 选 1.1 → 运行 → `status[data-state=ok]`、错误区隐藏；`summary` 含 `0.530092` 与 `-0.177893`；`lastRun.ok=true`、`title` 含 Example 1.1、`frameCount=2`、`view3d=false`；`framesRendered` 与 `sceneFramesRendered` 等待后增长；canvas 尺寸 >200×150 |
| 3 | Example 3.3（Gate） | 选 3.3 → 运行 → 成功；`view3d=true`、`frameCount=5`、`title` 含 Example 3.3；`summary` 含 `顶点节点`、`0.284899`、`-0.032171`；`framesRendered`/`sceneFramesRendered` 增长；`play-btn` 初始 `data-playing=true` → 点击 → `false`（canvas 同步）；暂停 100 ms 后记录，再等 500 ms 断言 `sceneFramesRendered` 与 `frame` 完全不变；恢复 → `data-playing=true` 且 `sceneFramesRendered` 继续增长；等 1.2 s 截图（默认 `apps/web/test-results/m5-simulator.png`，`FEAJS_DOCS_SCREENSHOT=1` 时 `docs/images/m5-simulator.png`；1440×900）并断言文件存在 |
| 4 | Example 3.1 | 成功；`summary` 含 `pushover`、`基底剪力`、`2.000000`；`frameCount=22`（≥5）；`view3d=false` |
| 5 | Example 6.1 | 成功；`summary` 含 `1.045290e-2`、`-3.235626e-2`、`-3.235861e-2`；`frameCount=2`、`view3d=false` |
| 6 | 错误处理与场景校验 | `new fea.Model({ndm:9,ndf:9})` → `status[data-state=error]`、`body.dataset.status=error`、`error` 含 `FeaError`/`badArgs`；场景 `z: Infinity` → `badArgs` 且消息含 `z`；`u.length=3`（1 节点 × ndf 2）→ `badArgs` 且含 `长度`；`u=[0, Infinity]` → `badArgs` 且含 `非有限`；`throw new Error("boom")` → `Error`/`boom`；切回 Example 1.1 成功、错误区隐藏、`summary` 含 `0.530092`；全程无 `pageerror` |
| 7 | 无 WebGL 降级 | `addInitScript` 覆写 `HTMLCanvasElement.prototype.getContext` 对 `webgl/webgl2/experimental-webgl` 返回 `null`；选 1.1 运行 → `status[data-state=ok]`、错误区隐藏、`body.dataset.status=ok`、`summary` 含 `Example 1.1`/`0.530092`/`-0.177893`；`#viewer-fallback` 可见且含 `WebGL`；`lastRun.ok=true`、`frameCount=2`、`view3d=false`、`play-btn` 禁用；无 `pageerror` |
| 8 | Worker 超时 | `addInitScript` 设 `window.__feajsTimeoutMs=1200`；写入 `while (true) {}` 运行 → 1.2 s 级超时（实测 `elapsed ≥ 1000 ms` 且 <20 s）→ `status[data-state=error]`、`error` 含 `FeaError`/`timeout`、`lastRun.error.code=timeout`；新 Worker ready 后 `run-btn` 恢复、`workerReady=true`；切回 Example 1.1 成功且 `summary` 含 `0.530092`；无 `pageerror` |
| 9 | 编辑器改脚本 | 取 `__feajsEditor.getValue()`，把 `fx: 100, fy: -50` 替换为 `fx: 200, fy: -100` 并 `setValue` → 运行 → `summary` 含 `1.060185` 与 `-0.355787`、`summaryText` 与改前不同（位移加倍） |
| 10 | 快捷键 + 滑杆 | 选 3.3，点编辑器内部后按 `Control+Enter` → 运行成功（`view3d=true`）；`scale-slider` 可填值：填 `50` → `#scale-label` 为 `变形 ×0.50`；填 `200` → `变形 ×2.00` |

**实跑结果**（`env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e`，不含 `FEAJS_DOCS_SCREENSHOT`）：**10 passed / 0 failed**，总耗时 **2.7–3.0 min**（含 `vite build` 约 2.1–2.6 s；单 test 12–20 s，主要为 Edge 启动 + wasm/Monaco 加载 + 软件 WebGL；无硬阈值断言）。默认运行后 `docs/images/m5-simulator.png` 哈希不变（仅写 `apps/web/test-results/m5-simulator.png`）；带 `FEAJS_DOCS_SCREENSHOT=1` 运行时重新生成文档截图（10 passed / 2.7–3.0 min，1440×900，311,952 B）。`ensure-fea-dist.mjs` 在 dist 存在时通过（exit 0）。

**稳定性说明**：headless SwiftShader 下 3D 场景帧率较低，E2E 用 `waitForFunction`（超时 25 s）等待 `framesRendered`/`sceneFramesRendered` 增长、用 `waitForFunction(frame >= 1)` 等中间帧，代替固定 sleep；截图前再等 1.2 s 以确保处于中间帧；暂停冻结用 100 ms 后的快照与 500 ms 后的快照比较（避免点击与帧边界竞争）；材质用 Lambert、减少灯光/球段数、`dt` 上限 0.25 s 以提升软件 WebGL 下帧率。首次截图（未优化前）显示动画停在 1/5 帧，优化后为 4/5 帧。

## 7. 文档

- 本 spec：`docs/specs/M5-wasm-web-simulator.md`。
- 进度：`docs/00-开发路径.md` 头部/阶段更新为 **M5 完成**、下一步 M6；§3h 记录提交 `3fec497`、独立审查结论（**基本正确，但有 2 处 major 需修订（高置信）**）与 2 major + 12 minor + 3 nit 修订；§3g 保持全勾。
- 根 `README.md`：状态头 M5 完成（E2E 10/10）+ M4 计数保留 + M5 milestone bullet + 文档表新增 M5 spec / `apps/web` / 截图。
- 用户文档：`docs/guide/simulator.md` · `site/guide/simulator.md`（VitePress 侧栏「更多 → 浏览器模拟器」+ `site/index.md` feature，示例描述修正为 3.1 pushover / 3.3 3D 线性加载，类型列表补 `sspquad`/`sspbrick`）；`docs/guide/README.md` 表格加行、覆盖范围改 M5 完成；`apps/web/README.md`（开发/构建/E2E/预算/msedge/`PLAYWRIGHT_CHANNEL`/`FEAJS_DOCS_SCREENSHOT`/超时/WebGL 降级/脚本协议/限制）。
- 审查报告：`docs/reviews/codex-independent-review-M5-2026-12-21.md`；本 spec 新增 §12 审查修订。
- `site/` 不含 `codex`、`审查`、内部 M 编号（最终 grep 验证为空）。

## 8. 设计决定

- **JS + JSDoc 原生 ESM**（无额外 TS 配置），与既有 `apps/web` 一致；示例脚本用 `?raw` 保持可读、可编辑。
- **Monaco 入口**用 `monaco-editor/editor/editor.api.js` + `languages/definitions/javascript/register.js`（核心 API + JS 高亮）而非整包 `monaco-editor`（避免引入全部语言与 LSP 客户端）；编辑器 worker 通过 Vite `?worker`。
- **Worker 结果归一**：`toPlain()` 在 Worker 内完成，保证 postMessage 只传纯数据；避免主线程收到 `Float64Array` 后 `JSON`/渲染端出现意外类型。
- **场景视图边界**：viewer 只消费场景对象（不触碰 fea.js 句柄）；所有几何重建放在 `setScene`，每帧只更新变形位置/圆柱姿态/线框顶点；`clear()` 释放资源。
- **错误显示**：把 `FeaError` 的 `name` / `code` / `message` 分开呈现在错误框头部与正文，`code` 用代码样式；普通 Error 仍显示 name/message；脚本返回非法对象/场景字段不合法归为 `FeaError` + `code="badArgs"`（便于 E2E 与用户定位）；Worker 超时为 `FeaError` + `code="timeout"`。
- **body.dataset.status** 取值 `idle | running | ok | error`（任务书要求 `ok | error | running`，idle 为初始/切换示例态）。
- **每次 `run` 清空旧场景**并在错误时保持空场景，避免「新运行失败但旧图仍在」的误导。
- **msedge + SwiftShader**：不下载浏览器、不依赖 GPU；`--host 127.0.0.1` 修正预览服务器绑定。

## 9. 修改 / 新增文件清单

**新增**

- `apps/web/src/worker.js`、`apps/web/src/viewer.js`、`apps/web/src/style.css`
- `apps/web/src/examples/{index.js,example1_1.js,example3_1.js,example3_3.js,example6_1.js}`
- `apps/web/e2e/simulator.spec.js`、`apps/web/playwright.config.js`
- `apps/web/scripts/check-budget.mjs`、`apps/web/scripts/ensure-fea-dist.mjs`、`apps/web/README.md`
- `docs/specs/M5-wasm-web-simulator.md`、`docs/guide/simulator.md`、`site/guide/simulator.md`
- `docs/images/m5-simulator.png`（Playwright 生成的截图；本次修订后仅 `FEAJS_DOCS_SCREENSHOT=1` 时重新生成）
- `docs/reviews/codex-independent-review-M5-2026-12-21.md`（独立审查报告与处置）

**修改**

- `packages/fea.js/scripts/build.mjs`（浏览器入口默认导入改名 `__wasmInit`；node 入口 `init` no-op；`index.d.ts` `init` 声明；头注释）
- `apps/web/src/main.js`（替换 M0 hello；WebGL 降级保留数值结果、Worker 超时/重启、场景校验、`clearSceneView()` 统一播放按钮、`__feajsDebug.ready` 与 `sceneFramesRendered`、页面卸载清理）、`apps/web/src/viewer.js`（共享资源标记/释放、相机退化与纵横比、`maxDisp`、帧计数、安全分量读取）、`apps/web/src/style.css`（窄屏控制条换行）、`apps/web/index.html`（中文 UI + `data-testid`、canvas `role="img"`、图例「荷载（参考）」）
- `apps/web/vite.config.js`（`worker.format: "es"`、chunk 告警阈值、`base` 说明）、`apps/web/playwright.config.js`（`PLAYWRIGHT_CHANNEL` 可覆盖、默认 `msedge`）、`apps/web/src/worker.js`（`toPlain` 注释口径）、`apps/web/src/examples/example3_1.js` / `example3_3.js`（`loads` 参考荷载注释，数值/模型未改）
- `apps/web/package.json`（依赖 `three`/`monaco-editor`/`@playwright/test`、`check:budget`/`test:e2e`（含 `ensure-fea-dist` 前置））、根 `package.json`（`build:js:release`/`build:web`/`test:e2e`/`check:budget`）
- `apps/web/e2e/simulator.spec.js`（10 tests：截图路径环境变量、暂停冻结、无 WebGL、超时、场景校验、窄屏）
- 根 `.gitignore`（`apps/web/test-results/`、`playwright-report/`、`blob-report/`）
- `docs/00-开发路径.md`、`README.md`、`docs/guide/README.md`、`docs/guide/simulator.md`、`site/.vitepress/config.mts`、`site/index.md`、`site/guide/simulator.md`

**未修改**：Rust 源码/crate 依赖、`tests/js/*.test.ts`、`tests/golden/*.json`、`examples/*.js`；`packages/fea.js/dist` 仍为既有 release 构建（wasm raw 979,093 B；dist 被 gitignore 不入库）。`packages/fea.js/scripts/build.mjs` 仅改导出命名与 `init` 声明，未改 wasm 构建配置/opt 参数。

## 10. 偏差与诚实限制

1. **未新建 `wasm-bindgen-test` 套件**（计划 §M5 任务 3）：L1–L3（及 L4）golden 由既有 `pnpm test`（vitest，node 侧 import `fea.js` 的 `wasm-node` dist）执行验证，25 files / 156 tests 全绿；同一份 wasm 核心在浏览器由 Worker 使用。没有额外的 wasm-bindgen-test 覆盖。
2. **Playwright 默认使用系统 Edge `msedge` 通道**（非下载 Chromium；可用 `PLAYWRIGHT_CHANNEL` 覆盖，如 `chromium` 需先安装 Playwright 浏览器、或 `chrome` 等已安装 channel）；本机 Edge 159.0.4402.55；前置条件为 **Windows + 系统 Edge**，其他 OS 未做实测；headless 使用 SwiftShader 软件 WebGL，未在真实 GPU 的 Chrome/Firefox/Safari 上跑 E2E（也未做跨浏览器验证）。
3. **`webServer` 命令加了 `--host 127.0.0.1`**（任务模板为 `vite preview --port 4173 --strictPort`）：本机默认绑定 IPv6 localhost 会让 Playwright 轮询 `127.0.0.1` 超时；按 README/spec 的顺序（`pnpm install` → `pnpm build:js:release` → `pnpm --filter feajs-web test:e2e`；已有 release dist 可跳过构建）可重复；`test:e2e` 先运行 `ensure-fea-dist.mjs` 检查 `packages/fea.js/dist`（缺失时打印前置命令并 exit 1）。
4. **示例 3.1 / 3.3 为自建演示模型**：没有新增 OpenSees golden，也不声称对拍；它们复用的单元/材料/算法由 L2 既有 golden 测试覆盖。示例 1.1 与 6.1 与既有 golden 一致（1.1 的 uy 与 golden 最后一位差 1 ulp 量级，在 rtol 1e-10 内；任务书给出的 `0.5300927771322838 / −0.1778936384693177` 以 golden 为准，实测 ux 同值、uy `-0.17789363846931777`）。
5. **任务书示例 1.1 描述「4 节点 / 5 单元」**：既有 `examples/example1_1.js` 与 golden 实为 **4 节点 / 3 杆**；本实现与既有 golden 一致（3 杆），未虚构额外杆件。
6. **wasm gzip 数值口径**：预算脚本用 Node `zlib.gzipSync(level:9)` = **345,230 B**；任务背景给的 343,131 B 是 `gzip -9` 命令行值（本机复测 343,131 B）；两者都 ≤512,000 B。Vite 构建输出统计 wasm gzip 348.86 kB（其压缩实现差异）。
7. **体积范围**：硬预算只约束 wasm；web 主 JS chunk 3.39 MB（gzip 869 kB，Monaco 核心 + Three.js 未拆 vendor）远超 500 kB，记录为后续优化，不设门限；CSS 106.55 kB（gzip 17.86 kB）。
8. **可视化范围**：3D 实体/壳仅线框，梁柱为圆柱；无应力云图/内力图/图表；节点位移取前 `ndm` 个平动分量（转角不参与绘制）；支座/荷载为简化符号（支座按主要约束方向绘制，不区分铰接/滑动细节；荷载只画节点力，不画单元荷载分布）。**荷载箭头显示 `loads` 参考/组合荷载**（方向示意，不随帧变化），不代表 `DisplacementControl`/`LinearSeries` 等分析下的逐帧实际荷载（Example 3.1 侧向参考荷载、Example 3.3 t=1 参考值均如此）。
9. **安全边界**：脚本在 Worker 内以 `AsyncFunction` 执行，有权访问 `fea` 与 worker 全局，**不是沙箱**；仅适合可信脚本。运行默认 30 s 超时（`window.__feajsTimeoutMs` 可覆盖），超时会终止并重建 Worker（`FeaError`/`timeout`）；需要 >30 s 的纯前端脚本需在加载前调大该值（未提供取消按钮）。
10. **Monaco/Three 版本较新**（`three@0.187.0`、`monaco-editor@0.58.0`、`@playwright/test@1.66.1`）；Monaco 0.58 的包 exports 映射走 `monaco-editor/editor/...` 子路径（非旧版 `esm/vs/...` 路径），已实测构建与运行。
11. **未做浏览器内 1000 DOF 性能基准**；M3-08 的 node 基准数字不受影响（本切片未改 Rust）。
12. **E2E 未覆盖**：真实 GPU 渲染、OrbitControls 拖拽/缩放/平移交互、非 Example 1.1 的「编辑器改脚本后重跑」（快捷键测试用 3.3 但不改脚本）、`Escape`/键盘替代交互、跨 OS/跨浏览器（Chrome/Firefox/Safari）与窄屏 320 px 以下布局；这些由实现逻辑/手动检查覆盖。E2E 在 SwiftShader 下单个 test 约 12–20 s（含 Edge 启动），无性能阈值断言。已覆盖：页面加载（含 375 px 控件不溢出）、4 示例、错误处理与场景校验（z/长度/非有限 u）、无 WebGL 降级、Worker 超时重启、动画暂停冻结/恢复。
13. **文档**：未新增 `docs/MILESTONE-M5.md`（本切片以本 spec 作为里程碑记录；如后续需要可再归档）；未改 `docs/02-feajs-开发计划.md` 的 M5 勾选（计划文档保持原样）。
14. **截图**：`docs/images/m5-simulator.png` 为 headless Edge + SwiftShader 下 1440×900 视口截图（Example 3.3，第 4/5 帧，311,952 B，视口内结果面板可滚动，截图只显示结果面板上半部分，属正常布局）；本次修订后用 `FEAJS_DOCS_SCREENSHOT=1` 重新生成。默认 E2E（不设该环境变量）写 `apps/web/test-results/m5-simulator.png`，不修改受跟踪的文档截图。
15. **场景校验错误码由 `badResult` 改为 `badArgs`**（与 FeaError 的入参错误语义统一）：非有限 `z`、`frames[].u` 长度不符或含非有限值、`ndf`/`ndm` 非法均在错误框显示 `FeaError`/`badArgs`，不再进入 viewer。
16. **`loads` 参考荷载口径**：不改变示例模型与 `loads` 数值，仅将图例改为「荷载（参考）」并在 schema/guide/spec 说明逐帧实际荷载可能随 `DisplacementControl`/序列变化。

## 11. 验证记录（2026-12-21，本机实测；修订后全量复验）

| 命令 | 结果 |
|---|---|
| `cargo fmt --all -- --check` | clean（未改 Rust） |
| `cargo clippy --workspace --all-targets -- -D warnings` | clean |
| `cargo test --workspace` | **283 passed / 0 failed** |
| `env -u NODE_OPTIONS pnpm --filter fea.js build:release` | 未重跑（dist 保持既有 release；wasm-web / wasm-node raw 979,093 B） |
| `pnpm test`（vitest） | **25 files / 156 tests passed** |
| `node examples/*.js` | **25/25 退出码 0** |
| `node apps/web/scripts/ensure-fea-dist.mjs` | exit 0（dist 存在）；缺失时打印构建命令并 exit 1（逻辑） |
| `env -u NODE_OPTIONS pnpm --filter feajs-web build` | ✓，产物见 §5.2 |
| `pnpm --filter feajs-web check:budget` | ✓ raw 979,093 B / gzip 345,230 B（两个 wasm 产物） |
| `env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e`（不含 `FEAJS_DOCS_SCREENSHOT`） | **10 passed / 0 failed（2.7–3.0 min，msedge headless + SwiftShader）**；默认截图写 `apps/web/test-results/m5-simulator.png`，`docs/images/m5-simulator.png` 哈希不变 |
| `FEAJS_DOCS_SCREENSHOT=1 env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e` | **10 passed / 0 failed（2.7–3.0 min）**；重新生成 `docs/images/m5-simulator.png`（1440×900，311,952 B） |
| `env -u NODE_OPTIONS pnpm docs:build` | ✓ |
| `grep -rn "codex\|审查\|M[0-9]-" site --include=*.md` | 无输出（空） |
| 绑定审计（脚本为一次性只读审计，未入库） | 41 wasm 类 + 7 facade 规格类；facade 暴露 API 0 缺口；wasm 原始 d.ts 的 53 个生命周期/内部/底层分发名称差异显式排除；`node --check` node/web 入口通过 |

> 注：`pnpm docs:build` / Vite / Vitest 在本机首次运行可能触发 safe-delete shim，按仓库备忘加 `env -u NODE_OPTIONS`；本次修订未 `git add/commit/push`。

## 12. 独立审查修订（2026-12-21）

审查结论：**基本正确，但有 2 处 major 需修订（高置信）**（0 blocker · 2 major · 12 minor · 3 nit；报告见 `docs/reviews/codex-independent-review-M5-2026-12-21.md`，基线 `3fec497`）。全部处置如下：

| 编号 | 问题 | 修订 |
|---|---|---|
| Major 1 | WebGL 不可用时 `handleResult()` 早退 `noWebGL`，丢弃数值结果 | `main.js` 解耦：`!viewer \|\| !viewer.ok` 时跳过 `viewer.setScene()`，仍 `renderSummary()`/`debug.lastRun`/`setStatus("ok")`，仅视口显示降级提示；场景元信息标注「无 WebGL（仅数值结果）」；E2E 新增无 WebGL 降级（`getContext` 返回 null） |
| Major 2 | 干净检出 `pnpm test:e2e` 不能自举 | 新增 `apps/web/scripts/ensure-fea-dist.mjs`（检查 dist 7 个产物，缺失打印 `pnpm install → pnpm build:js:release` 等命令并 exit 1；dev 超预算只警告）；`test:e2e` 前置该脚本；根 `package.json` 补 `build:js:release`；spec/README 写清干净环境顺序与 Windows+Edge 前置 |
| Minor 1 | Worker 无超时/取消/重启 | 默认 30 s 超时（`window.__feajsTimeoutMs` 可覆盖）→ `terminate()` → 丢弃旧消息 → 重建 Worker/ready 握手 → `FeaError`/`timeout` → UI 恢复；E2E 死循环 1.2 s + 切回 Example 1.1 |
| Minor 2 | E2E 动画断言部分恒真、暂停只查 UI | `framesRendered` 仅在存在活动场景时递增；新增 `sceneFramesRendered`（仅活动场景播放动画时递增）；E2E 断言暂停 500 ms 冻结（计数与 `frame`）及恢复增长 |
| Minor 3 | E2E 覆盖受跟踪截图 | 默认写 `apps/web/test-results/m5-simulator.png`；仅 `FEAJS_DOCS_SCREENSHOT=1` 写 `docs/images/m5-simulator.png`；本次用后者重新生成文档截图，默认运行哈希不变 |
| Minor 4 | 覆盖审计口径「公开方法缺口 0」 | 改为「facade 暴露 API（`index.d.ts`）0 缺口」；显式排除 wasm 原始 d.ts 的 `free()`×41、`Model.add*` 底层分发、`Node.__fix` 等 53 个名称差异 |
| Minor 5 | Three 共享资源被 `disposeObject()` 释放；`viewer.dispose()` 从未调用 | 共享几何/材质打 `userData.shared = true`，`disposeObject()` 跳过；`viewer.dispose()`（幂等）释放共享资源/renderer/controls/RAF/ResizeObserver/`webglcontextlost`；`pagehide`/`beforeunload` 调用并终止 Worker |
| Minor 6 | 场景校验漏 `z`、`u` 长度/有限性、`ndf<ndm` 越界 | `validateScene()` 校验 `z` 有限（缺省 0）、`u.length === nodes.length × ndf` 且每值有限、`ndf` 1..6 正整数；非法 → `FeaError`/`badArgs`；viewer 按 `ndf` 安全取分量；E2E 覆盖 3 类非法场景 |
| Minor 7 | 退化包围盒与窄纵横比相机 | `modelSize = rawSize > 1e-6 ? rawSize : 1`；`fitCamera()` 用垂直/水平 FOV 较小者计算距离，`near` 下限 1e-6 |
| Minor 8 | 调试/可访问性不一致 | `__feajsDebug.ready` 初始 false，boot 完成才 true；`maxDisplacement` 单独保存真实值（零位移 `maxDisp=0`）；`clearSceneView()` 调 `syncPlayButton(false)`；canvas `role="img"` |
| Minor 9 | 窄屏控制条裁切 | `≤640px` `.viewport-controls` `flex-wrap: wrap`、`white-space: normal`、`max-width: calc(100% - 16px)`，压缩按钮/滑杆；E2E 375 px 断言不溢出 |
| Minor 10 | 荷载箭头是参考荷载 | 图例改「荷载（参考）」；schema/guide/spec 明确 `loads` 为参考/组合荷载，逐帧实际荷载可能随 `DisplacementControl`/序列变化；示例仅补注释不改数值 |
| Minor 11 | 文档状态/站点表述过期 | spec 状态/§12、`docs/00` §3h（提交 `3fec497` + 审查结论 + 修订）、`site/index.md` 示例描述、`site/guide/simulator.md` 类型列表（补 `sspquad`/`sspbrick`）与表述、README；澄清 spec §9 未修改项 |
| Minor 12 | E2E 硬编码 `msedge` | `channel: process.env.PLAYWRIGHT_CHANNEL \|\| "msedge"`；文档写明 Windows+系统 Edge 前置、其他 OS 可用 `PLAYWRIGHT_CHANNEL` 或安装 Playwright 浏览器（未实测） |
| Nit 1 | `vite.config.js` 未说明 `base` | 注释说明默认 `/` 与子路径部署需显式配置；README/guide/spec 同步 |
| Nit 2 | `toPlain()` 措辞偏宽 | spec/README/worker 注释改为「防深层递归/循环（深度上限 16），不限制宽度/超大数组」 |
| Nit 3 | canvas 缺 `role` | `<canvas role="img" aria-label="有限元模型 2D/3D 变形动画视图">`；E2E 断言 `role="img"` |

**修订后复验**：见 §11（`pnpm test` 25 files / 156 · examples 25/25 · Rust 283 · web build ✓ · budget raw 979,093 B / Node zlib gzip-9 345,230 B ✓ · E2E 10 passed / 2.7–3.0 min（默认与 `FEAJS_DOCS_SCREENSHOT=1` 各一次）· `docs:build` ✓ · `site/` grep 空）。
