# fea.js 模拟器（`apps/web`）v0.1

浏览器里的结构有限元模拟器：左侧 Monaco 编辑器写一段 fea.js 脚本，右侧 Worker 里用 WebAssembly 求解，并用 Three.js 显示模型与变形动画。**全程无后端**，所有脚本、求解、渲染都在本机浏览器内完成。

> 规格与实测记录：[`docs/specs/M5-wasm-web-simulator.md`](../../docs/specs/M5-wasm-web-simulator.md) · [`docs/specs/M6-03-wasm-plugins-and-gate.md`](../../docs/specs/M6-03-wasm-plugins-and-gate.md) · 用户文档：[`docs/guide/simulator.md`](../../docs/guide/simulator.md) · [`site/guide/simulator.md`](../../site/guide/simulator.md) · 插件指南：[`docs/guide/plugins.md`](../../docs/guide/plugins.md)

## 能做什么

- **示例库（5 个）**：
  - `Example 1.1` · 2D 三杆弹性桁架（`Elastic` + `Truss`，线性静力 1 步）
  - `Example 3.1` · 2D 两层两跨钢框架 pushover（`Steel01` 纤维截面 + `DispBeamColumn2D` + `DisplacementControl`，20 步非线性）
  - `Example 3.3` · 3D 两层两跨空间框架（`ElasticBeamColumn3D` + `Linear3D`，27 节点 / 42 单元，4 步 LoadControl）
  - `Example 6.1` · 2D 实体简支梁（`FourNodeQuad` 8×2 + `ElasticIsotropic`，`PlaneStrain`）
  - `WASM 插件 · MyDamper 悬臂梁`（`example_plugin.js`）· Worker 运行时 `await fea.loadWasmPlugin("/plugins/my-damper/plugin.wasm", { manifest })`，把 `MyDamper` 单轴材料放进 `FiberSection` + `DispBeamColumn2D` 悬臂梁（10 步位移控制，11 帧动画，结果同四形态 Gate）；同一常驻 Worker 连续再次点击 Run 仍 `ok`（缓存命中、不重复注册/不重复 fetch）
- **Monaco 编辑器**：JS 语法高亮、`Ctrl/⌘ + Enter` 运行、主题与界面一致的暗色配色。
- **Worker 求解**：module worker 导入 `fea.js` 的浏览器入口并 `await init()`；脚本按 `AsyncFunction("fea", code)` 执行且可 `await`（可 `fetch` 静态插件 `.wasm`）。
- **Three.js 视图**：节点、单元（梁柱圆柱 / 桁架细杆 / 连续体与壳线框）、支座锥形记号、荷载箭头、参考网格与坐标轴；`OrbitControls` 旋转缩放；`ResizeObserver` 自适应。
- **变形动画**：多帧位移线性插值循环（往返播放）；播放/暂停按钮、帧计数、变形缩放滑杆（×0–×3）、自动缩放（最大位移 ≈ 模型尺寸 10%）、重置视角。
- **结果面板与错误框**：`title`、步数、迭代次数、帧数、最大位移、`summary.extra` 键值表、日志、耗时；错误显示 `name` / `code` / `message` 与调用栈（场景校验失败为 `FeaError` / `badArgs`）。
- **降级与超时**：WebGL 初始化失败 / 不可用时只跳过 3D 场景，数值结果、结果面板与成功状态照常输出并在视口显示降级提示；Worker 运行默认 30 s 超时（`window.__feajsTimeoutMs` 可覆盖），超时后 `terminate()` 并重建 Worker，错误框显示 `FeaError` / `timeout`，UI 恢复。
- **调试钩子（E2E 用）**：`window.__feajsDebug`（`ready`（boot 完成后才为 true）、`editorReady`、`workerReady`、`lastRun`、`framesRendered`（仅活动场景渲染时递增）、`sceneFramesRendered`（仅活动场景播放动画时递增，暂停冻结）、`view3d`、`playing`、`frame`、`frameCount` 等）与 `window.__feajsEditor`（`getValue` / `setValue` / `focus` / `run` / `getEditor`）。

## 脚本协议（编辑器里的代码）

编辑器内容是**函数体**（不是模块）：参数 `fea` 是 `fea.js` 命名空间，脚本可 `const { Model, ... } = fea;`、可 `await`，**必须 `return` 一个场景对象**：

```js
return {
  title: "Example 1.1 — 2D 三杆桁架",
  ndm: 2, ndf: 2,
  mesh: {
    nodes: [{ tag: 1, x: 0, y: 0, z: 0 }, /* ... */],       // 与 frames[].u 顺序一致（nodes 顺序）
    elements: [{ type: "truss", nodes: [1, 4], group: "杆 1" } /* ... */],
  },
  supports: [{ node: 1, fixed: [0, 1] }],                    // fixed = 被固定的局部 dof 下标
  loads: [{ node: 4, values: [100, -50] }],                  // 前 ndm 个分量；参考/组合荷载（仅用于方向箭头）
  frames: [{ label: "t = 0", u: [/* nodes × ndf 展平位移 */] }], // 至少 1 帧
  summary: {
    ok: true,
    steps: 1,
    iterations: [1],
    maxDisp: { value: 0.5591, node: 4 },
    extra: { "节点 4 ux": "0.5300927771322838", "节点 4 uy": "-0.1778936384693177" },
  },
  logs: ["run(1): ok=true"],
};
```

- `type`：`truss`（橙）、`beam`（蓝；`group: "column"` 为靛蓝）、`quad` / `tri` / `sspquad`（绿）、`shell`（青）、`brick` / `sspbrick`（青绿）。
- `loads`：表示**参考/组合荷载**（用于箭头方向显示，不随帧变化）；在 `DisplacementControl` / `LinearSeries` / `loadConst` 等分析下，各帧实际荷载可能与参考值不同（例如按比例放大或保持不变），视图箭头不代表逐帧实际荷载。
- 场景校验：`mesh.nodes` 的 `x/y/z` 必须有限（`z` 缺省 0）；`ndm ∈ {2,3}`、`ndf` 为 1..6 的正整数；每帧 `u.length === nodes.length × ndf` 且每个值有限；不合法时错误框显示 `FeaError` / `badArgs`，应用不会崩溃。
- 取位移惯用写法：`const snap = () => nodes.flatMap((n) => Array.from(n.disp()));`。
- 结果只回传结构化数据（Worker 会把 `Float64Array` 归一成普通数组；`toPlain()` 深度上限 16，防深层递归/循环，不限制数组宽度/大小）。
- 脚本抛错或 `return` 不合法时，结果面板显示错误框（`FeaError` 会显示 `code`，例如 `badArgs`、`timeout`），应用不会崩溃，切回示例仍可运行。
- 求解超时：默认 30 s；超时后终止并重建 Worker（重新 ready 握手），随后可继续运行其他脚本。`window.__feajsTimeoutMs` 可在页面加载前覆盖（E2E 用，例如 1200）。

## 本地开发 / 构建

```bash
# 在仓库根目录（D:/OpenSeesRust）
pnpm install
# 必须先有 release 版 wasm（dist 里的 wasm 是 release 1,056,805 B；dev 构建会到 ~8.9 MB）
pnpm build:js:release                # = pnpm --filter fea.js build:release（需要 Rust + wasm-pack）
pnpm build:plugins                   # 构建 WASM 插件并复制到 apps/web/public/plugins（需要 wasm32 target）

pnpm dev:web                         # Vite dev server（默认 http://localhost:5173）
pnpm build:web                       # 生产构建 → apps/web/dist（含 wasm 资源 + dist/plugins/...）
pnpm --filter feajs-web preview      # 预览构建产物
```

- 插件静态资源：`public/plugins/{my-damper,truss2}/{plugin.wasm,manifest.json}`（由根 `scripts/build-plugins.mjs`
  生成并入库；Vite `public/` 构建时原样复制到 `dist/plugins/...`）。缺失时 `ensure-fea-dist.mjs` 提示
  `pnpm build:plugins`。

- 生产构建 `base` 默认为 `/`（`dist/index.html` 用 `/assets/...` 绝对路径，只适合站点根路径）；部署到子路径时需显式配置 `base`（如 `vite build --base=/sub/` 或在 `vite.config.js` 设 `base`）。
- 本机 Windows 若存在 safe-delete shim（拦截 Vite/VitePress 清理临时文件），在 `pnpm` 前加 `env -u NODE_OPTIONS`。

## wasm 体积预算

```bash
pnpm check:budget        # = pnpm --filter feajs-web check:budget
# 或 pnpm --filter feajs-web check:budget
```

读取 `packages/fea.js/dist/wasm-web/feajs_wasm_bg.wasm`（及 `wasm-node`），计算 raw 与 gzip（Node `zlib.gzipSync(..., { level: 9 })`）字节并断言：

| 指标 | 门限 | 当前 release 实测 |
|---|---|---|
| wasm raw | ≤ 1,572,864 B（1.5 MiB） | **1,056,805 B**（1.01 MiB） |
| wasm gzip -9 | ≤ 512,000 B（≈500 KB） | **372,565 B**（363.8 KiB，Node zlib） |

若当前 `dist` 是 dev 构建（raw 超限），脚本会提示先运行 `env -u NODE_OPTIONS pnpm --filter fea.js build:release`。

## E2E（Playwright）

```bash
# 仓库根目录；干净检出的完整顺序：
pnpm install
pnpm build:js:release                # 生成 packages/fea.js/dist（release）；已有 release dist 时可跳过
env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e
# = node scripts/ensure-fea-dist.mjs && pnpm build && playwright test
```

- **前置检查**：`scripts/ensure-fea-dist.mjs` 检查 `packages/fea.js/dist` 的 `index.js`、`fea.js`、`index.d.ts`、`wasm-web`/`wasm-node` 的 glue + wasm 是否存在（该目录被 gitignore）；缺失时打印上面的构建命令并以退出码 1 结束。dev 构建（wasm 超出预算）只提示不阻断（预算由 `check:budget` 单独把关）。
- **环境前置**：默认 Windows + 系统 Edge（`channel: "msedge"`，本机 `C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe`，**不下载**浏览器）；其他 OS 可用 `PLAYWRIGHT_CHANNEL=chromium`（先 `pnpm --filter feajs-web exec playwright install chromium`）或指定已安装 channel（如 `chrome`）；未做跨 OS 实测。
- **WebGL**：headless Edge 通过 `--use-gl=angle --use-angle=swiftshader --enable-unsafe-swiftshader --ignore-gpu-blocklist` 走软件 WebGL（Three.js 场景可渲染）。
- **静态服务器**：`webServer` 跑 `node node_modules/vite/bin/vite.js preview --port 4173 --strictPort --host 127.0.0.1`（`--host 127.0.0.1` 是必需的：默认只在 `localhost`（可能仅 IPv6 `::1`）监听，Playwright 轮询 `127.0.0.1` 会超时）。
- **测试文件**：`e2e/simulator.spec.js`，共 **11 个 test**：页面加载（5 个示例、含 375 px 窄屏控制条不溢出）、Example 1.1、Example 3.3（Gate + 3D 渲染 + 暂停冻结/恢复 + 截图）、Example 3.1、Example 6.1、**WASM 插件示例**（`example_plugin`：页面 ready 后清空 `page.on("response")` 记录，断言点击 Run 后 `/plugins/my-damper/plugin.wasm` 为 `resourceType=fetch` / `GET` / HTTP 200 / `ok`；求解 ok、summary 含 `MyDamper` / `plugin.wasm` / `WASM 插件`、11 帧、`framesRendered` 增长；**同一常驻 Worker 连续第二次 Run 仍 ok、数值行一致、无新增插件 fetch**；截图 `m6-plugin.png`）、错误处理（`FeaError`/`badArgs`/场景校验/普通 `Error` + 恢复）、无 WebGL 降级（数值结果仍显示、状态 ok、降级提示可见）、Worker 超时（`__feajsTimeoutMs=1200` 死循环 → `timeout` + 重建后仍可求解）、编辑器改脚本重跑、`Ctrl+Enter` + 缩放滑杆。
- **截图路径**：默认写 `apps/web/test-results/m5-simulator.png`（Example 3.3）与 `apps/web/test-results/m6-plugin.png`（WASM 插件示例），已 gitignore，不会弄脏受跟踪文件；只有显式设置 `FEAJS_DOCS_SCREENSHOT=1` 才写 `docs/images/m5-simulator.png` / `docs/images/m6-plugin.png`：

```bash
# bash（git-bash / macOS / Linux）
FEAJS_DOCS_SCREENSHOT=1 env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e
# PowerShell
$env:FEAJS_DOCS_SCREENSHOT = "1"; pnpm --filter feajs-web test:e2e; Remove-Item Env:FEAJS_DOCS_SCREENSHOT
```

- 失败截图/报告目录（已 gitignore）：`apps/web/test-results/`、`apps/web/playwright-report/`。

## 依赖

- 运行依赖：`three` `^0.187.0`、`monaco-editor` `^0.58.0`、`fea.js`（workspace）。
- 开发依赖：`vite` `^8.4.4`（已有）、`@playwright/test` `^1.66.1`。
- 这些依赖只在 `apps/web`（dev/app），不进入 `fea.js` 库包的运行时依赖。

## 目录

```
apps/web/
├─ index.html                 # 布局与中文 UI（data-testid 钩子）
├─ playwright.config.js       # E2E：默认 msedge（PLAYWRIGHT_CHANNEL 可覆盖）+ vite preview 127.0.0.1:4173
├─ vite.config.js             # worker: es、Monaco chunk 告警阈值、base 默认 /
├─ public/plugins/            # WASM 插件静态资源（my-damper / truss2：plugin.wasm + manifest.json）
├─ scripts/check-budget.mjs   # wasm raw/gzip 体积门限
├─ scripts/ensure-fea-dist.mjs # E2E 前置：检查 packages/fea.js/dist 与 public/plugins 产物
├─ e2e/simulator.spec.js      # 11 个 Playwright E2E
└─ src/
   ├─ main.js                 # 布局/交互/Monaco/结果面板/超时/WebGL 降级/调试钩子
   ├─ worker.js               # module worker：init() + AsyncFunction 执行脚本（可 fetch 插件）
   ├─ viewer.js               # Three.js 场景、支座、荷载、变形动画
   ├─ style.css               # 暗色 UI
   └─ examples/               # 5 个内置示例脚本（?raw 导入；example_plugin.js = WASM 插件）
```

## 已知限制

- 连续体 / 壳只画**线框**（梁柱为圆柱），不做实体表面、云图/应力着色、内力图；与开发计划「3D 实体可视化先线框 + 变形」一致。
- 示例 3.1（自建钢框架）与 3.3（自建 3D 空间框架）是自洽演示模型，未新增 OpenSees golden；1.1 与 6.1 与既有 golden 对齐；插件示例模型同四形态 Gate golden（10 步悬臂梁）。
- 主 JS chunk 约 3.39 MB（gzip 870 KB，Monaco + Three 未拆 vendor）；体积硬门限只针对 wasm。
- WebGL 初始化失败 / 不可用时视口显示降级提示并禁用动画控件，**数值结果面板、错误框与成功状态仍正常工作**；3D 场景不会渲染（只跳过绘制）。
- 仅支持单文件脚本（无多文件/导入）；脚本在 Worker 内全权执行，**不是安全沙箱**。运行默认 30 s 超时（超时终止并重建 Worker）；需要更长求解时可在加载前调大 `window.__feajsTimeoutMs`。
- 插件示例仅支持 ABI v1 的单轴材料 / 2 节点 2D 单元插件；WASM 插件材料句柄不自动释放；详见 [`docs/guide/plugins.md`](../../docs/guide/plugins.md)。
- 荷载箭头显示 `loads` 中的参考/组合荷载，不代表逐帧实际荷载。
