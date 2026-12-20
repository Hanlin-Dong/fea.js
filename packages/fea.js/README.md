# fea.js (npm package)

Structural analysis in the browser — a finite element library (Rust → WASM).

## 入口与导出

- **Node**：`import { Model, ... } from "fea.js"` → 条件导出 `node` 指向 `dist/index.js`（`wasm-node`）；`init()` 为异步 no-op，便于同构脚本统一 `await init()`。
- **浏览器 / 打包器**：条件导出 `default` 指向 `dist/fea.js`（`wasm-web`）；**命名导出** `init`：

  ```js
  import { init, Model, Elastic, Truss } from "fea.js";
  await init();   // 加载 wasm 并登记 facade 类（Node 入口无需等待）
  ```

- **类型**：`dist/index.d.ts` 覆盖 41 个 wasm 导出类 + 7 个 facade JS 规格类（`RectPatch`/`StraightLayer`/`CircPatch`/`FiberSection`/`ZeroLengthSection`/`DispBeamColumn2D`/`ForceBeamColumn2D`）+ `init` / `version`。
- 构建：`pnpm --filter fea.js build:release`（或根目录 `pnpm build:js` 为 dev 构建）；浏览器模拟器示例见 `apps/web`。

M0：包骨架；M1 起接入 `feajs-wasm` 的 wasm 产物与 TS facade；M5 补 `init` 同构导出并修复浏览器入口重名。
