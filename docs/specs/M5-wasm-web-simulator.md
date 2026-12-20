# M5 · WASM 绑定复核 + 前端模拟器 v0.1

> 状态：**实现完成（2026-12-21）** —— 待父代理验收后提交；独立 codex 审查待父代理安排（本切片由实现工程师交付）。
> 对应计划：[`docs/02-feajs-开发计划.md`](../02-feajs-开发计划.md) §M5 / §1.5；进度记录：[`docs/00-开发路径.md`](../00-开发路径.md) §3h。
> 用户文档：[`docs/guide/simulator.md`](../guide/simulator.md) · [`site/guide/simulator.md`](../../site/guide/simulator.md) · [`apps/web/README.md`](../../apps/web/README.md)。

## 1. 目标与非目标

**目标**

1. 复核 `packages/fea.js` 的 wasm 绑定/facade/`index.d.ts` 完整性：M1–M4 全部类在 node 与浏览器入口可导出、类型声明齐全；补 `init()` 的类型声明与 node 同构导出。
2. 交付 `apps/web` **前端模拟器 v0.1**：Monaco 编辑器写 fea.js 脚本 → module Worker 里用 wasm 求解 → Three.js 视图（节点/单元/支座/荷载箭头 + 变形动画）→ 结果面板与错误框；内置 4 个示例（Example 1.1 / 3.1 / 3.3 / 6.1）。
3. Playwright E2E（系统 Edge headless，不下载浏览器）≥6 tests，含 Example 3.3（3D 变形动画 Gate）与截图 `docs/images/m5-simulator.png`。
4. wasm 体积预算脚本（release raw ≤ 1,572,864 B / gzip ≤ 512,000 B）并实测；同步 spec / `docs/00` / README / guide / site 文档。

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
- 对 41+7 个类逐个抽取 wasm-web `.d.ts` 的公开方法/getter 名并与 facade `index.d.ts` 对照：**缺口 0**（脚本输出 `method gaps: []`）。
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
- `toPlain(value)`：递归把 `Float64Array` 等 TypedArray 归一成普通数组，丢弃 `undefined`/函数/symbol；深度上限 16，防循环/过大结构。
- 主线程校验 `validateScene(result)`：必须有 `mesh.nodes`（非空、每项有限 `tag/x/y`）、`mesh.elements`（数组）、`frames`（非空、每帧含数组 `u`）、`ndf ∈ 1..6` 整数、`ndm ∈ {2,3}`；不合法 → `showError({ name: "FeaError", code: "badResult", message })`（不崩溃）。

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
  loads: [{ node: 4, values: [100, -50] }],     // 前 ndm 个分量，用于箭头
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
- `u` 每节点分量布局与 fea.js dof 一致：`ndm=2, ndf=2 → [ux,uy]`；`ndm=2, ndf=3 → [ux,uy,rz]`；`ndm=3, ndf=6 → [ux,uy,uz,rx,ry,rz]`。viewer 只取前 `ndm` 个分量（平动）做位移与插值，转角分量仍原样保存在帧里。
- viewer 对缺失分量补 0、对未知节点 tag 的单元跳过、`frames` 为空时退化为单帧零位移；缺 `summary` 时由主线程从最大帧位移兜底。

### 3.3 Three.js 视图（`src/viewer.js`）

- 坐标：2D 模型在 `z=0` 的 x-y 平面、相机从 +z 正投影式透视观察（up=(0,1,0)）；3D 模型 z 轴朝上（up=(0,0,1)）、等轴测方向 `(1.05, −1.35, 0.9)`；`OrbitControls`（阻尼、旋转/缩放/平移），`重置视角` 按包围盒重新适配（`PerspectiveCamera(40°)`，`dist = 0.5·diag / sin(fov/2) × 1.12`）。
- 场景：`GridHelper`（2.4×最大尺寸，旋转到 x-y 平面，3D 放在 `z=min.z`）、`AxesHelper`、静态节点小球（灰蓝）、未变形线框（淡影）、淡色球节点；变形组：每节点亮色小球 + 2 节点构件圆柱（`CylinderGeometry` 单位几何缩放/四元数对齐）+ 多节点构件 `LineSegments`（4 节点 4 边、3 节点 3 边、8 节点 12 边）。
- 支座：按 `fixed` 中含 `fz(2)`（3D）→ 沿 −z；否则 `uy(1)` → −y；否则 `ux(0)` → −x；画琥珀色锥（尖在节点）+ 底盘（扁圆柱）。仅约束转动时默认沿 −z/−y 放置记号。
- 荷载：`values` 前 `ndm` 分量组成向量；箭头长度 `0.16×模型尺寸 × (0.28 + 0.72·|F|/|F|max)`，`ArrowHelper` 箭头尖落在节点上（原点 = 节点 − dir·len），色 `#f472b6`。
- 材质：`MeshLambertMaterial`（非 PBR）+ `HemisphereLight` + 单 `DirectionalLight` —— 减少软件 WebGL（SwiftShader）逐帧开销；柱/节点/支座/圆柱共用几何；每次 `setScene` 重建并按 `dispose()` 释放几何/材质。
- **变形动画**：对 `frames` 线性插值，往返循环（`0→N−1→0`，单向约 3.6 s）；`phase += dt·(N−1)/3.6`（`dt` 上限 0.25 s）；默认自动播放（`frameCount > 1`），`setPlaying(false)` 冻结，`setScale(k)` 在暂停时也立即重绘当前帧。
- **自动缩放**：`autoScale = 0.10 × modelSize / maxDisp`（`modelSize` = 节点包围盒最大边长；`maxDisp` = 所有帧中最大节点平动位移），即默认最大变形 ≈ 模型尺寸 10%；滑杆 0–300% 映射 `scaleFactor = pct/100`（默认 ×1.00）。
- 帧计数：`displayPhase` → `frameIndex = Math.round(displayPhase)`，主线程显示 `帧 {frameIndex+1} / {frameCount}`。
- `ResizeObserver` 监听视口容器，`renderer.setSize(w, h, false)` + 更新 `camera.aspect`；`pixelRatio ≤ 2`。
- WebGL 失败：`createViewer` 抛错由主线程捕获 → 显示 `#viewer-fallback` 提示并禁用控制（`viewer = null`）；数值结果仍可显示。`webglcontextlost` 亦显示提示（`preventDefault`）。
- 渲染循环：`requestAnimationFrame` 持续运行，每帧 `renderer.render` 后 `framesRendered++` 并回调 `onTick`（`framesRendered`、`playing`、`frameIndex`、`frameCount`）。

### 3.4 主线程 / UI（`src/main.js`、`src/style.css`、`index.html`）

- 顶栏：品牌「fea.js 模拟器」、示例下拉 `select[data-testid=example-select]`（4 项）、运行按钮 `[data-testid=run-btn]`（「运行」+ `Ctrl/⌘ ↵` 提示）、状态胶囊 `[data-testid=status]`（`data-state=idle|running|ok|error`，文本 就绪 / 求解中… / 完成 / 失败）；`document.body.dataset.status` 同步。
- 布局：`grid` 两列（左 Monaco、右视口 + 结果面板），窄屏（≤1040px）堆叠、页面滚动；面板内部滚动，`body` 不出现双滚动条；暗色 `#0f1115` 基底、`#161a20` 面板、`#242b35` 描边、青/蓝强调、成功绿/失败红；等宽字用于数值。
- 示例切换：`loadExample(id)` → `editor.setValue(code)` + 清空结果/错误/视图/`debug.lastRun` + 状态回「就绪」（**不自动运行**）。
- 运行：`run()` 禁用按钮/下拉、清空旧场景、状态 `running`、发送 `{type:"run", id, code}`；收到响应后启用按钮。
- 结果面板 `[data-testid=summary]`：标题、耗时（worker `elapsedMs`）、分析步、迭代次数、变形帧数、最大位移（值 + 节点）、网格规模、`summary.extra` 表格（`<code>` 原样输出，保留完整精度字符串）、可折叠日志（`logs`）。
- 错误区 `[data-testid=error]`（默认 `hidden`）：错误徽标 + `name` + `code` + 消息 + 调用栈折叠；`FeaError` 显示如 `FeaError` / `badArgs`；普通 Error 显示 `Error` / 消息；`badResult`/`noWebGL` 同样走此路径。
- Monaco：`monaco-editor/editor/editor.api.js`（核心 API，比整包 `monaco-editor` 小）+ `monaco-editor/languages/definitions/javascript/register.js`（JS 词法/高亮）+ `editor.worker.js?worker` 配 `self.MonacoEnvironment.getWorker`；自定义主题 `feajs-dark`；`automaticLayout`、`wordWrap: "on"`、`minimap: off`、`fontSize 13/lineHeight 20`、抗锯齿等；`editor.addCommand(CtrlCmd|Enter, run)` + 全局 `keydown` 兜底。
- 缩放滑杆 `[data-testid=scale-slider]`（0–300，步 5，默认 100）→ `viewer.setScale(pct/100)` + `#scale-label` 显示 `变形 ×1.00`；播放按钮 `[data-testid=play-btn]`（`data-playing=true|false`，文案 ▶ 播放 / ⏸ 暂停，同时写在 canvas 的 `data-playing`）；`重置视角`。
- 调试钩子（E2E 契约）：

```js
window.__feajsDebug = {
  ready: true, editorReady: false, workerReady: false,
  lastRun: null,            // 成功: { ok:true, title, frameCount, summaryText, elapsedMs }
                            // 失败: { ok:false, title:null, frameCount:0, summaryText:"", elapsedMs, error:{name,code,message} }
  framesRendered: 0,        // viewer RAF 累计渲染帧数
  view3d: false,            // 场景为 3D（ndm===3 或任意 z≠0）且 viewer 成功建场
  playing: false, frame: 0, frameCount: 0, title: null, error: null,
  workerVersion: "0.1.0-dev",
};
window.__feajsEditor = { getValue, setValue, focus, run, getEditor };
```

## 4. 示例库（`apps/web/src/examples/`）

4 个脚本以 `?raw` 导入（`src/examples/index.js`），每个文件顶部带 SPDX 注释；全部为函数体（参数 `fea`）并 `return` 场景对象；clean-room 自写。

| 示例 | 模型与求解 | 帧 | 实测关键结果 | 与既有 golden |
|---|---|---|---|---|
| `example1_1.js`（Example 1.1） | 4 节点（1–3 固定 ux,uy；4 自由）/ 3 杆 `Truss` A=10,5,5，`Elastic` E=3000；`plainPattern().nodalLoad(n4,{fx:100,fy:-50})`；`analysis("static",{solver:"bandGeneral"}).run(1)` | 2（t=0 / 线性静力解） | 节点 4 `[0.5300927771322838, -0.17789363846931777]`；杆轴力 `43.93518887597901 / -57.54632213185306 / -55.311438718875124`；`maxDisp=0.5591462232508322`（节点 4）；1 步 `[1]` | `L1_example1_1`（rtol 1e-10）：ux 同值，uy 与 golden `-0.1778936384693177` 差 ≤1e-16 量级 |
| `example3_1.js`（Example 3.1） | 两层两跨钢框架：9 节点（底层 3 节点全固定，ndf=3）/ 10 单元（6 柱 + 4 梁），`DispBeamColumn2D` + `FiberSection(RectPatch 16×8, ny=10, nz=1, Steel01 Fy=50, E=29000, b=0.01)` + `Lobatto(5)`；先 `ConstantSeries` 重力 fy=−120/节点（6 节点）1 步；再 `plainPattern()`（LinearSeries）一层 fx=100、屋顶 fx=200 + `DisplacementControl(node=屋顶中节点, dof="ux", step=0.1)` + `NewtonRaphson(tol=1e-8, maxIter=60)` ×20 步 | 22（t=0、重力、pushover 1…20） | 20 步全部收敛；迭代 `[2,1,1,1,1,1,1,1,1,1,1,1,1,1,2,2,2,3,3,2,2]`；屋顶节点 8 `ux=2.000000, uy=-0.012176`；末步基底剪力 `Vx=1016.36`、竖向反力合计 `-720.00`；`maxDisp=2.001878884641023`（节点 9）；构件屈服后刚度明显退化（前 13 步每 0.1 in 约 +51.9 kip，末几步约 +23 kip） | 自建演示模型，**无新 golden / 未对 OpenSees 对拍**；仅使用已由 L2 golden 验证的 `Steel01`/`FiberSection`/`DispBeamColumn2D`/`DisplacementControl` |
| `example3_3.js`（Example 3.3 · Gate） | 3×3×3 节点（27 节点，ndm=3 ndf=6；底层 9 节点固支 6 dof）/ 42 单元（18 柱：`ElasticBeamColumn3D` A=24,E=29000,G=11200,J=150,Iy=Iz=2500,`Linear3D(vecxz=[1,0,0])`；24 梁：A=20,G=11200,J=100,Iy=2000,Iz=3000,`vecxz=[0,0,1]`）；顶层 9 节点 `nodalLoad({fx:8, fz:-12})`；`plainPattern()` 默认 LinearSeries；`analysis("static",{solver:"bandGeneral"})` 每次 `run(1)` ×4 | 5（t=0、第 1…4 步） | 4 步，每步 `iterations=[1]`；末步顶点节点 27 `[0.284899, 0.000000, -0.032171]`，`|u|=0.2867095357627978`；`view3d=true`；自动缩放系数 ≈83.7（最大位移 ×83.7 ≈ 24 = 0.1×240） | 自建演示模型，**无新 golden / 未对 OpenSees 对拍**；使用 L2-06 已对拍的 `ElasticBeamColumn3D`/`Linear3D` |
| `example6_1.js`（Example 6.1） | 8×2 `FourNodeQuad` 网格（27 节点 / 16 单元；40×10；`ElasticIsotropic` E=1000, ν=0.25；`thickness:1`, `type:"PlaneStrain"`）；节点 1 固定 ux,uy，节点 9 约束 uy；节点 5、23 各 fy=−1（`ConstantSeries`）；`analysis("static",{solver:"bandGeneral"}).run(1)` | 2 | 节点 5 `[1.045290e-2, -3.235626e-2]`；节点 23 `[1.045290e-2, -3.235861e-2]`；反力合力 `[-4.198031e-16, 2.000000e+0]`；单元 1 GP0 应力 `[8.791108e-2, -2.908244e-1, -1.355968e-1]`；`maxDisp=0.034110587146476794`（节点 14）；1 步 `[1]`；与 `examples/example6_1_solid_beam.js` 输出逐值一致 | `L4_continuum_2d` → `values.example6_1`（rtol 1e-9）一致 |

模型规模与渲染：3.1 的单元全部为 2 节点梁 → 圆柱渲染；6.1 的 16 个 quad → 绿色线框 + 27 节点；3.3 → 42 根圆柱 + 27 节点 + 9 支座锥 + 9 荷载箭头（在 SwiftShader 下也可交互，3D 截图见 `docs/images/m5-simulator.png`）。

## 5. 预算与构建产物

### 5.1 wasm 体积（`apps/web/scripts/check-budget.mjs`）

- 读取 `packages/fea.js/dist/wasm-web/feajs_wasm_bg.wasm`（必需）与 `wasm-node`（存在则检查）；`raw = buf.byteLength`，`gzip = zlib.gzipSync(buf, { level: 9 }).byteLength`。
- 门限：**raw ≤ 1,572,864 B（1.5 MiB）**、**gzip ≤ 512,000 B**；失败退出码 1；若 raw 超限且 `dist` 可能是 dev 构建，打印提示 `env -u NODE_OPTIONS pnpm --filter fea.js build:release`。
- 实测（release，2026-12-21）：`wasm-web` 与 `wasm-node` 均 **raw 979,093 B（956.1 KiB / 0.93 MiB）· Node zlib gzip-9 345,230 B（337.1 KiB）** → 通过（余量 raw 593,771 B、gzip 166,770 B）。命令行 `gzip -9 -c` 实测 **343,131 B**（zlib 头/压缩参数差异，二者均低于 512,000 B）。
- 脚本接线：`apps/web/package.json` `check:budget`；根 `package.json` `check:budget`、`build:web`、`test:e2e`。

### 5.2 web 构建（`env -u NODE_OPTIONS pnpm --filter feajs-web build`，Vite 8.4.4 / Rolldown）

| 产物 | 大小 | gzip |
|---|---|---|
| `dist/index.html` | 5.82 kB | 2.00 kB |
| `dist/assets/worker-*.js`（求解 Worker，含 `fea.js` web 入口 + wasm 胶水） | 66.58 kB | — |
| `dist/assets/editor.worker-*.js`（Monaco 语言服务 worker） | 340.21 kB | — |
| `dist/assets/feajs_wasm_bg-*.wasm`（release wasm，Vite 资源） | 979.09 kB | 348.86 kB（Vite 统计） |
| `dist/assets/index-*.css`（Monaco + 应用样式） | 106.36 kB | 17.82 kB |
| `dist/assets/javascript-*.js`（Monaco JS 词法懒加载 chunk） | 5.26 kB | 2.05 kB |
| `dist/assets/index-*.js`（应用 + Monaco 核心 + Three.js，单 chunk） | 3,387.00 kB | 867.46 kB |

- 配置：`worker: { format: "es" }`（保留 module worker 的 `import.meta.url`，wasm 由 Vite 发到 assets 并在 Worker 内 `fetch`/`instantiateStreaming`）；`build.target: "esnext"`；`chunkSizeWarningLimit: 8000`（Monaco 单 chunk 大于默认 500 kB；硬预算只约束 wasm）。
- 主 chunk 未拆 vendor（Monaco 按需语言 chunk 已有 `javascript-*.js`）；可接受为 v0.1 范围，记录为后续优化。

## 6. Playwright E2E

**配置**（`apps/web/playwright.config.js`）

- `testDir: "./e2e"`、`timeout: 60_000`、`expect.timeout: 15_000`、`fullyParallel: false`、`workers: 1`、`reporter: [["list"]]`。
- `use`: `channel: "msedge"`（本机系统 Edge `159.0.4402.55`，**不下载** Playwright 浏览器）、`headless: true`、`viewport: 1440×900`、`baseURL: http://127.0.0.1:4173`、`screenshot: "only-on-failure"`、`trace: "off"`；`launchOptions.args = ["--use-gl=angle","--use-angle=swiftshader","--enable-unsafe-swiftshader","--ignore-gpu-blocklist"]`（headless 软件 WebGL；实测 `view3d === true` 且 Three.js 画面正常）。
- `webServer`: `node node_modules/vite/bin/vite.js preview --port 4173 --strictPort --host 127.0.0.1`；`url: http://127.0.0.1:4173`；`reuseExistingServer: false`；`timeout: 120_000`。
  - 与任务书模板的**偏差**：加 `--host 127.0.0.1`。原因：本机 `vite preview` 默认只监听 `localhost`（Windows 解析为 IPv6 `::1`），Playwright 轮询 `127.0.0.1` 120 s 超时；显式 `--host 127.0.0.1` 后正常。
- `apps/web/package.json`: `"test:e2e": "pnpm build && playwright test"`；根 `package.json`: `"test:e2e": "pnpm --filter feajs-web test:e2e"`。本机运行前加 `env -u NODE_OPTIONS` 以避开 safe-delete shim。
- 忽略：根 `.gitignore` 追加 `apps/web/test-results/`、`apps/web/playwright-report/`、`apps/web/blob-report/`；`**/dist` 原本已忽略。

**测试清单**（`apps/web/e2e/simulator.spec.js`，8 tests，全部通过）

| # | test | 断言要点 |
|---|---|---|
| 1 | 页面加载 | 标题 `fea.js 模拟器`；示例下拉 ≥4 项且含 Example 1.1/3.1/3.3/6.1；等 `__feajsDebug.editorReady && workerReady`；`.monaco-editor` 可见、`[data-testid=editor]` 可见、canvas 可见；初始编辑器值为 Example 1.1；无 `pageerror` |
| 2 | Example 1.1 | 选 1.1 → 运行 → `status[data-state=ok]`、错误区隐藏；`summary` 含 `0.530092` 与 `-0.177893`；`lastRun.ok=true`、`title` 含 Example 1.1、`frameCount=2`、`view3d=false`；`framesRendered` 等待后增长；canvas 尺寸 >200×150 |
| 3 | Example 3.3（Gate） | 选 3.3 → 运行 → 成功；`view3d=true`、`frameCount=5`、`title` 含 Example 3.3；`summary` 含 `顶点节点`、`0.284899`、`-0.032171`；`framesRendered` 增长；`play-btn` 初始 `data-playing=true` → 点击 → `false`（canvas 同步）→ 再点 → `true`；等动画进入中间帧后截图 `docs/images/m5-simulator.png`（1440×900，实测抓到第 4/5 帧变形状态）并断言文件存在 |
| 4 | Example 3.1 | 成功；`summary` 含 `pushover`、`基底剪力`、`2.000000`；`frameCount=22`（≥5）；`view3d=false` |
| 5 | Example 6.1 | 成功；`summary` 含 `1.045290e-2`、`-3.235626e-2`、`-3.235861e-2`；`frameCount=2`、`view3d=false` |
| 6 | 错误处理 | 写入 `new fea.Model({ndm:9,ndf:9})` → 运行 → `status[data-state=error]`、`body.dataset.status=error`、`error` 可见且含 `FeaError` 与 `badArgs`、`lastRun.ok=false`、`lastRun.error.code=badArgs`；再写 `throw new Error("boom")` → 错误区含 `Error` 与 `boom`；切回 Example 1.1 运行成功、错误区隐藏、`summary` 含 `0.530092`；全程无 `pageerror` |
| 7 | 编辑器改脚本 | 取 `__feajsEditor.getValue()`，把 `fx: 100, fy: -50` 替换为 `fx: 200, fy: -100` 并 `setValue` → 运行 → `summary` 含 `1.060185` 与 `-0.355787`、`summaryText` 与改前不同（位移加倍） |
| 8 | 快捷键 + 滑杆 | 选 3.3，点编辑器内部后按 `Control+Enter` → 运行成功（`view3d=true`）；`scale-slider` 可填值：填 `50` → `#scale-label` 为 `变形 ×0.50`；填 `200` → `变形 ×2.00` |

**实跑结果**（`env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e`）：**8 passed / 0 failed**，总耗时 **2.2 min**（含 `vite build` 约 2.3 s；单 test 13–21 s，主要为 Edge 启动 + wasm/Monaco 加载 + 软件 WebGL；无硬阈值断言）。

**稳定性说明**：headless SwiftShader 下 3D 场景帧率较低，E2E 用 `waitForFunction(framesRendered > before)`（超时 25 s）代替固定 sleep；截图前等 `frame >= 1` 且再等 1.2 s 以确保处于中间帧；材质用 Lambert、减少灯光/球段数、`dt` 上限 0.25 s 以提升软件 WebGL 下帧率。首次截图（未优化前）显示动画停在 1/5 帧，优化后为 4/5 帧。

## 7. 文档

- 本 spec：`docs/specs/M5-wasm-web-simulator.md`。
- 进度：`docs/00-开发路径.md` 头部/阶段更新为 **M5 完成**、下一步 M6；新增 §3h（含改动、示例数字、E2E、预算、验证、审查待父代理）；§3g 保持全勾。
- 根 `README.md`：状态头 M5 完成 + M4 计数保留 + M5 milestone bullet + 文档表新增 M5 spec / `apps/web` / 截图。
- 用户文档：`docs/guide/simulator.md` · `site/guide/simulator.md`（VitePress 侧栏「更多 → 浏览器模拟器」+ `site/index.md` feature）；`docs/guide/README.md` 表格加行、覆盖范围改 M5 完成；`apps/web/README.md`（开发/构建/E2E/预算/msedge/脚本协议/限制）。
- `site/` 不含 `codex`、`审查`、内部 M 编号（最终 grep 验证为空）。

## 8. 设计决定

- **JS + JSDoc 原生 ESM**（无额外 TS 配置），与既有 `apps/web` 一致；示例脚本用 `?raw` 保持可读、可编辑。
- **Monaco 入口**用 `monaco-editor/editor/editor.api.js` + `languages/definitions/javascript/register.js`（核心 API + JS 高亮）而非整包 `monaco-editor`（避免引入全部语言与 LSP 客户端）；编辑器 worker 通过 Vite `?worker`。
- **Worker 结果归一**：`toPlain()` 在 Worker 内完成，保证 postMessage 只传纯数据；避免主线程收到 `Float64Array` 后 `JSON`/渲染端出现意外类型。
- **场景视图边界**：viewer 只消费场景对象（不触碰 fea.js 句柄）；所有几何重建放在 `setScene`，每帧只更新变形位置/圆柱姿态/线框顶点；`clear()` 释放资源。
- **错误显示**：把 `FeaError` 的 `name` / `code` / `message` 分开呈现在错误框头部与正文，`code` 用代码样式；普通 Error 仍显示 name/message；脚本返回非法对象归为 `FeaError` + `code="badResult"`（便于 E2E 与用户定位）。
- **body.dataset.status** 取值 `idle | running | ok | error`（任务书要求 `ok | error | running`，idle 为初始/切换示例态）。
- **每次 `run` 清空旧场景**并在错误时保持空场景，避免「新运行失败但旧图仍在」的误导。
- **msedge + SwiftShader**：不下载浏览器、不依赖 GPU；`--host 127.0.0.1` 修正预览服务器绑定。

## 9. 修改 / 新增文件清单

**新增**

- `apps/web/src/worker.js`、`apps/web/src/viewer.js`、`apps/web/src/style.css`
- `apps/web/src/examples/{index.js,example1_1.js,example3_1.js,example3_3.js,example6_1.js}`
- `apps/web/e2e/simulator.spec.js`、`apps/web/playwright.config.js`
- `apps/web/scripts/check-budget.mjs`、`apps/web/README.md`
- `docs/specs/M5-wasm-web-simulator.md`、`docs/guide/simulator.md`、`site/guide/simulator.md`
- `docs/images/m5-simulator.png`（Playwright 生成的截图）

**修改**

- `packages/fea.js/scripts/build.mjs`（浏览器入口默认导入改名 `__wasmInit`；node 入口 `init` no-op；`index.d.ts` `init` 声明；头注释）
- `apps/web/src/main.js`（替换 M0 hello）、`apps/web/index.html`（中文 UI + `data-testid`）、`apps/web/vite.config.js`（`worker.format: "es"`、chunk 告警阈值）
- `apps/web/package.json`（依赖 `three`/`monaco-editor`/`@playwright/test`、scripts `check:budget`/`test:e2e`）、根 `package.json`（`build:web`/`test:e2e`/`check:budget`）
- 根 `.gitignore`（`apps/web/test-results/`、`playwright-report/`、`blob-report/`）
- `docs/00-开发路径.md`、`README.md`、`docs/guide/README.md`、`site/.vitepress/config.mts`、`site/index.md`

**未修改**：Rust 源码/crate 依赖、`tests/js/*.test.ts`、`tests/golden/*.json`、`examples/*.js`、既有 `packages/fea.js/dist` 的 release 构建配置（`build.mjs` 重新生成 dist 后仍为 release；dist 被 gitignore 不入库）。

## 10. 偏差与诚实限制

1. **未新建 `wasm-bindgen-test` 套件**（计划 §M5 任务 3）：L1–L3（及 L4）golden 由既有 `pnpm test`（vitest，node 侧 import `fea.js` 的 `wasm-node` dist）执行验证，25 files / 156 tests 全绿；同一份 wasm 核心在浏览器由 Worker 使用。没有额外的 wasm-bindgen-test 覆盖。
2. **Playwright 使用系统 Edge `msedge` 通道**（非下载 Chromium）；本机 Edge 159.0.4402.55；headless 使用 SwiftShader 软件 WebGL，未在真实 GPU 的 Chrome/Firefox/Safari 上跑 E2E（也未做跨浏览器验证）。
3. **`webServer` 命令加了 `--host 127.0.0.1`**（任务模板为 `vite preview --port 4173 --strictPort`）：本机默认绑定 IPv6 localhost 会让 Playwright 轮询 `127.0.0.1` 超时；仍在干净环境下可重复（`test:e2e` 先 build）。
4. **示例 3.1 / 3.3 为自建演示模型**：没有新增 OpenSees golden，也不声称对拍；它们复用的单元/材料/算法由 L2 既有 golden 测试覆盖。示例 1.1 与 6.1 与既有 golden 一致（1.1 的 uy 与 golden 最后一位差 1 ulp 量级，在 rtol 1e-10 内；任务书给出的 `0.5300927771322838 / −0.1778936384693177` 以 golden 为准，实测 ux 同值、uy `-0.17789363846931777`）。
5. **任务书示例 1.1 描述「4 节点 / 5 单元」**：既有 `examples/example1_1.js` 与 golden 实为 **4 节点 / 3 杆**；本实现与既有 golden 一致（3 杆），未虚构额外杆件。
6. **wasm gzip 数值口径**：预算脚本用 Node `zlib.gzipSync(level:9)` = **345,230 B**；任务背景给的 343,131 B 是 `gzip -9` 命令行值（本机复测 343,131 B）；两者都 ≤512,000 B。Vite 构建输出统计 wasm gzip 348.86 kB（其压缩实现差异）。
7. **体积范围**：硬预算只约束 wasm；web 主 JS chunk 3.39 MB（gzip 867 kB，Monaco 核心 + Three.js 未拆 vendor）远超 500 kB，记录为后续优化，不设门限。
8. **可视化范围**：3D 实体/壳仅线框，梁柱为圆柱；无应力云图/内力图/图表；节点位移取前 `ndm` 个平动分量（转角不参与绘制）；支座/荷载为简化符号（支座按主要约束方向绘制，不区分铰接/滑动细节；荷载只画节点力，不画单元荷载分布）。
9. **安全边界**：脚本在 Worker 内以 `AsyncFunction` 执行，有权访问 `fea` 与 worker 全局，**不是沙箱**；仅适合可信脚本。
10. **Monaco/Three 版本较新**（`three@0.187.0`、`monaco-editor@0.58.0`、`@playwright/test@1.66.1`）；Monaco 0.58 的包 exports 映射走 `monaco-editor/editor/...` 子路径（非旧版 `esm/vs/...` 路径），已实测构建与运行。
11. **未做浏览器内 1000 DOF 性能基准**；M3-08 的 node 基准数字不受影响（本切片未改 Rust）。
12. **E2E 未覆盖**：WebGL 失败回退提示、窄屏响应式布局、`badResult` 校验文案、OrbitControls 拖拽/缩放交互、非 Example 1.1 的编辑后重跑；这些只由实现逻辑/手动检查覆盖。E2E 在 SwiftShader 下的单 test 时间 13–21 s（含 Edge 启动），无性能阈值断言。
13. **文档**：未新增 `docs/MILESTONE-M5.md`（本切片以本 spec 作为里程碑记录；如后续需要可再归档）；未改 `docs/02-feajs-开发计划.md` 的 M5 勾选（计划文档保持原样）。
14. **截图**：`docs/images/m5-simulator.png` 为 headless Edge + SwiftShader 下 1440×900 视口截图（Example 3.3，第 4/5 帧，视口内结果面板可滚动，截图只显示结果面板上半部分，属正常布局）。

## 11. 验证记录（2026-12-21，本机实测）

| 命令 | 结果 |
|---|---|
| `cargo fmt --all -- --check` | clean（未改 Rust） |
| `cargo clippy --workspace --all-targets -- -D warnings` | clean |
| `cargo test --workspace` | **283 passed / 0 failed** |
| `env -u NODE_OPTIONS pnpm --filter fea.js build:release` | 成功；wasm-web / wasm-node raw 979,093 B |
| `pnpm test`（vitest） | **25 files / 156 tests passed** |
| `node examples/*.js` | **25/25 退出码 0** |
| `env -u NODE_OPTIONS pnpm --filter feajs-web build` | ✓，产物见 §5.2 |
| `pnpm --filter feajs-web check:budget` | ✓ raw 979,093 B / gzip 345,230 B（两个 wasm 产物） |
| `env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e` | **8 passed / 0 failed（2.2 min，msedge headless + SwiftShader）** |
| `env -u NODE_OPTIONS pnpm docs:build` | ✓ |
| `grep -rn "codex\|审查\|M[0-9]-" site --include=*.md` | 无输出（空） |
| 绑定审计脚本 | 41 wasm 类 + 7 facade 规格类，`method gaps: []`；`node --check` node/web 入口通过 |

> 注：`pnpm docs:build` / Vite / Vitest 在本机首次运行可能触发 safe-delete shim，按仓库备忘加 `env -u NODE_OPTIONS`；Git 未 `add/commit/push`（父代理验收后提交）。
