# fea.js 模拟器（`apps/web`）v0.1

浏览器里的结构有限元模拟器：左侧 Monaco 编辑器写一段 fea.js 脚本，右侧 Worker 里用 WebAssembly 求解，并用 Three.js 显示模型与变形动画。**全程无后端**，所有脚本、求解、渲染都在本机浏览器内完成。

> 规格与实测记录：[`docs/specs/M5-wasm-web-simulator.md`](../../docs/specs/M5-wasm-web-simulator.md) · 用户文档：[`docs/guide/simulator.md`](../../docs/guide/simulator.md) · [`site/guide/simulator.md`](../../site/guide/simulator.md)

## 能做什么

- **示例库（4 个）**：
  - `Example 1.1` · 2D 三杆弹性桁架（`Elastic` + `Truss`，线性静力 1 步）
  - `Example 3.1` · 2D 两层两跨钢框架 pushover（`Steel01` 纤维截面 + `DispBeamColumn2D` + `DisplacementControl`，20 步非线性）
  - `Example 3.3` · 3D 两层两跨空间框架（`ElasticBeamColumn3D` + `Linear3D`，27 节点 / 42 单元，4 步 LoadControl）
  - `Example 6.1` · 2D 实体简支梁（`FourNodeQuad` 8×2 + `ElasticIsotropic`，`PlaneStrain`）
- **Monaco 编辑器**：JS 语法高亮、`Ctrl/⌘ + Enter` 运行、主题与界面一致的暗色配色。
- **Worker 求解**：module worker 导入 `fea.js` 的浏览器入口并 `await init()`；脚本按 `AsyncFunction("fea", code)` 执行且可 `await`。
- **Three.js 视图**：节点、单元（梁柱圆柱 / 桁架细杆 / 连续体与壳线框）、支座锥形记号、荷载箭头、参考网格与坐标轴；`OrbitControls` 旋转缩放；`ResizeObserver` 自适应。
- **变形动画**：多帧位移线性插值循环（往返播放）；播放/暂停按钮、帧计数、变形缩放滑杆（×0–×3）、自动缩放（最大位移 ≈ 模型尺寸 10%）、重置视角。
- **结果面板与错误框**：`title`、步数、迭代次数、帧数、最大位移、`summary.extra` 键值表、日志、耗时；错误显示 `name` / `code` / `message` 与调用栈。
- **调试钩子（E2E 用）**：`window.__feajsDebug`（`ready`、`editorReady`、`workerReady`、`lastRun`、`framesRendered`、`view3d`、`playing`、`frame`、`frameCount` 等）与 `window.__feajsEditor`（`getValue` / `setValue` / `focus` / `run` / `getEditor`）。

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
  loads: [{ node: 4, values: [100, -50] }],                  // 前 ndm 个分量；用于绘制箭头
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

- `type`：`truss`（橙）、`beam`（蓝；`group: "column"` 为靛蓝）、`quad` / `tri`（绿）、`shell`（青）、`brick` / `ssp*`（青绿）。
- 取位移惯用写法：`const snap = () => nodes.flatMap((n) => Array.from(n.disp()));`。
- 结果只回传结构化数据（Worker 会把 `Float64Array` 归一成普通数组）。
- 脚本抛错或 `return` 不合法时，结果面板显示错误框（`FeaError` 会显示 `code`，例如 `badArgs`），应用不会崩溃，切回示例仍可运行。

## 本地开发 / 构建

```bash
# 在仓库根目录（D:/OpenSeesRust）
pnpm install
# 必须先有 release 版 wasm（dist 里的 wasm 是 release 979 KB；dev 构建会到 ~8.9 MB）
pnpm --filter fea.js build:release

pnpm dev:web                         # Vite dev server（默认 http://localhost:5173）
pnpm build:web                       # 生产构建 → apps/web/dist（含 wasm 资源）
pnpm --filter feajs-web preview      # 预览构建产物
```

> 本机 Windows 若存在 safe-delete shim（拦截 Vite/VitePress 清理临时文件），在 `pnpm` 前加 `env -u NODE_OPTIONS`。

## wasm 体积预算

```bash
pnpm check:budget        # = pnpm --filter feajs-web check:budget
# 或 pnpm --filter feajs-web check:budget
```

读取 `packages/fea.js/dist/wasm-web/feajs_wasm_bg.wasm`（及 `wasm-node`），计算 raw 与 gzip（Node `zlib.gzipSync(..., { level: 9 })`）字节并断言：

| 指标 | 门限 | 当前 release 实测 |
|---|---|---|
| wasm raw | ≤ 1,572,864 B（1.5 MiB） | **979,093 B**（956.1 KiB） |
| wasm gzip -9 | ≤ 512,000 B（≈500 KB） | **345,230 B**（337.1 KiB，Node zlib；命令行 `gzip -9` 约 343,131 B） |

若当前 `dist` 是 dev 构建（raw 超限），脚本会提示先运行 `env -u NODE_OPTIONS pnpm --filter fea.js build:release`。

## E2E（Playwright）

```bash
pnpm test:e2e            # = pnpm --filter feajs-web test:e2e = pnpm build && playwright test
# 或只跑测试（dist 已构建时）：pnpm --filter feajs-web exec playwright test
```

- **浏览器**：系统 Edge，`playwright.config.js` 使用 `channel: "msedge"` —— **不下载** Playwright 浏览器（本机 `C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe`）。
- **WebGL**：headless Edge 通过 `--use-gl=angle --use-angle=swiftshader --enable-unsafe-swiftshader --ignore-gpu-blocklist` 走软件 WebGL（Three.js 场景可渲染）。
- **静态服务器**：`webServer` 跑 `node node_modules/vite/bin/vite.js preview --port 4173 --strictPort --host 127.0.0.1`（`--host 127.0.0.1` 是必需的：默认只在 `localhost`（可能仅 IPv6 `::1`）监听，Playwright 轮询 `127.0.0.1` 会超时）。
- **测试文件**：`e2e/simulator.spec.js`，共 8 个 test：页面加载、Example 1.1、Example 3.3（Gate + 3D 渲染 + 截图 `docs/images/m5-simulator.png`）、Example 3.1、Example 6.1、错误处理（`FeaError`/`Error` + 恢复）、编辑器改脚本重跑、`Ctrl+Enter` + 缩放滑杆。
- 失败截图/报告目录（已 gitignore）：`apps/web/test-results/`、`apps/web/playwright-report/`。

## 依赖

- 运行依赖：`three` `^0.187.0`、`monaco-editor` `^0.58.0`、`fea.js`（workspace）。
- 开发依赖：`vite` `^8.4.4`（已有）、`@playwright/test` `^1.66.1`。
- 这些依赖只在 `apps/web`（dev/app），不进入 `fea.js` 库包的运行时依赖。

## 目录

```
apps/web/
├─ index.html                 # 布局与中文 UI（data-testid 钩子）
├─ playwright.config.js       # E2E：msedge + vite preview 127.0.0.1:4173
├─ vite.config.js             # worker: es、Monaco chunk 告警阈值
├─ scripts/check-budget.mjs   # wasm raw/gzip 体积门限
├─ e2e/simulator.spec.js      # 8 个 Playwright E2E
└─ src/
   ├─ main.js                 # 布局/交互/Monaco/结果面板/调试钩子
   ├─ worker.js               # module worker：init() + AsyncFunction 执行脚本
   ├─ viewer.js               # Three.js 场景、支座、荷载、变形动画
   ├─ style.css               # 暗色 UI
   └─ examples/               # 4 个内置示例脚本（?raw 导入）
```

## 已知限制

- 连续体 / 壳只画**线框**（梁柱为圆柱），不做实体表面、云图/应力着色、内力图；与开发计划「3D 实体可视化先线框 + 变形」一致。
- 示例 3.1（自建钢框架）与 3.3（自建 3D 空间框架）是自洽演示模型，未新增 OpenSees golden；1.1 与 6.1 与既有 golden 对齐。
- 主 JS chunk 约 3.39 MB（gzip 867 KB，Monaco + Three 未拆 vendor）；体积硬门限只针对 wasm。
- WebGL 初始化失败时显示友好提示并禁用视图，但结果面板/错误处理仍可用；3D 场景在无 WebGL 时不会渲染。
- 仅支持单文件脚本（无多文件/导入）；脚本在 Worker 内全权执行，**不是安全沙箱**。
