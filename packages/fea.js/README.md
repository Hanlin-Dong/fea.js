# fea.js (npm package)

Structural analysis in the browser — a finite element library (Rust → WASM).

## 入口与导出

- **Node**：`import { Model, ... } from "fea.js"` → 条件导出 `node` 指向 `dist/index.js`（`wasm-node`）；`init()` 为异步 no-op，便于同构脚本统一 `await init()`。
- **浏览器 / 打包器**：条件导出 `default` 指向 `dist/fea.js`（`wasm-web`）；**命名导出** `init`：

  ```js
  import { init, Model, Elastic, Truss } from "fea.js";
  await init();   // 加载 wasm 并登记 facade 类（Node 入口无需等待）
  ```

- **类型**：`dist/index.d.ts` 覆盖 41 个 wasm 导出类 + 7 个 facade JS 规格类（`RectPatch`/`StraightLayer`/`CircPatch`/`FiberSection`/`ZeroLengthSection`/`DispBeamColumn2D`/`ForceBeamColumn2D`）+ `init` / `version` + 插件 API（`registerUniaxialMaterial` / `loadWasmPlugin` / `PluginElement`）。
- **插件**：`loadWasmPlugin(source, opts)` 运行时加载 WASM 插件（uniaxial 单轴材料 / element 自定义单元，ABI v1）；按 `kind + name + source` 缓存 Promise，重复调用幂等返回同一 `info`（同进程同名首次注册为准）；详见仓库 `docs/plugins.md`。
- **save / restore（M6.5）**：`m.toJSON()` → 可读 JSON 字符串；`Model.fromJSON(json)`（字符串或对象）；`m.saveBinary()` → `Uint8Array`；`Model.loadBinary(bytes)`（`Uint8Array` / `ArrayBuffer` / 任意 `ArrayBufferView`，含 `DataView` 与非零 `byteOffset` 的 `subarray`/TypedArray，尊重 `byteOffset`/`byteLength`；`number[]`/字符串/`null` → `FeaError("badArgs")`）；`m.node(tag)` / `m.element(tag)` 取回恢复后的句柄。状态完整（committed + trial：节点全字段、6 内置单轴材料、`FiberSection2D`/`ElasticMembranePlateSection`、12 内置单元、`PlainPattern` 系列/荷载/冻结、隔板、Rayleigh 缓存、TRBDF2 历史）。二进制帧 = `FEAJSNAP` + 版本 1 + 48 B 头 + 逐对象 `(type_name, tag, payload)` + FNV-1a-32 校验（LE）；未知类型/损坏数据抛 `FeaError`。**未知 JSON 字段严格拒绝**（顶层与所有已知对象层级，`badArgs` 含路径与键名）；恢复时校验全部 state 数组长度、积分点/截面数组与积分规则、`rayleighK0/Kc` 索引、TRBDF2 历史、节点/pattern 数组长度，以及后续积分点/GP 截面与材料参数和原型一致（state 可不同），失败均在 `fromJSON`/`loadBinary` 阶段抛出。**不支持**（`unimplemented`）：`recorder`/`envelopeRecorder`/`uniformExcitation` 非空、插件/JS class 自定义对象、跨版本；求解配置不保存（恢复后重新 `analysis(...)`）。详见 `docs/specs/M6-5-save-restore.md`。
- 构建：`pnpm --filter fea.js build:release`（或根目录 `pnpm build:js` 为 dev 构建）；浏览器模拟器示例见 `apps/web`。

M0：包骨架；M1 起接入 `feajs-wasm` 的 wasm 产物与 TS facade；M5 补 `init` 同构导出并修复浏览器入口重名。
