# M7-16 · recorder 文件 sink（Node 入口 `sink` 选项：CSV/text 落盘）

> 对应 `docs/02-feajs-开发计划.md` §M7 优先级 4 余项第三批（recorder「文件 sink」）；里程碑报告见
> [`docs/MILESTONE-M7.md`](../MILESTONE-M7.md) §1o；状态：**已交付**（提交 `849923c`，修订元数据见 `docs/reviews/`；最终修订 ``（独立审查：通过 0 Blocker / 0 Major / 4 Minor / 3 Nit → 修订完成；报告 `docs/reviews/codex-independent-review-M7-16-2026-12-22.md`））。前序契约见
> [`docs/specs/M7-07-recorders-snapshot.md`](M7-07-recorders-snapshot.md)（recorder 字段/快照）、
> [`docs/specs/M7-12-recorder-sampling.md`](M7-12-recorder-sampling.md)（采样定时器 `every`）与
> [`docs/specs/M7-13-vector-recorder.md`](M7-13-vector-recorder.md)（向量 recorder / `toCSV` 多列）。
> clean-room：仅按既有 recorder / `Analysis.run()` 语义在 **JS facade** 增加文件落盘选项，**不改 Rust/wasm 源码**、
> 无新依赖、无 version 升级；未参考/复制任何上游源码。

## 1. 范围与目标

- 在 **Node 入口**（`packages/fea.js/dist/index.js`，由 `scripts/build.mjs` 生成）为 `m.recorder(opts)` 增加可选
  `sink` 选项：把 recorder 的当前文本导出同步写入文件（覆盖写）：
  - 创建 recorder 时立即写出**初文件**；
  - **每次 `Analysis.run(...)` 成功返回后**，自动把该 recorder 的完整当前内容重新写入文件（覆盖写，非追加）；
  - 可选 `Recorder.flushSink()` 手动重写；
  - 同一 model 的多个 recorder / 多个 sink 各自独立文件。
- `sink` 是 **JS facade 运行时选项**：facade 先校验并剥离 `sink`，再把剩余选项原样交给 wasm（wasm 键白名单不含 `sink`，
  故不会进入 wasm、`toJSON()`、`saveBinary()`）。
- **浏览器入口**（`packages/fea.js/dist/fea.js`）：显式拦截含 `sink` 的 `recorder` / `envelopeRecorder` 选项并抛出明确错误；
  浏览器入口**不引入** `node:fs`（保持可加载）。
- **纯 JS facade**：wasm/Rust 零改动（wasm raw **1,430,347 B** / Node zlib gzip-9 **491,552 B** 与 M7-15 完全一致）。
- 不在本片范围：快照压缩（优先级 4 剩余可选）；`EnvelopeRecorder` 的文件 sink（无 CSV/text 导出，明确 `badArgs`）；
  Rust 侧 `OutSink` 文件流；异步/流式写入；追加模式；浏览器下载/File System Access。

## 2. API 与语义

### 2.1 选项形态（Node 入口）

```ts
m.recorder({
  node, dof, response?, every?,          // 既有节点标量 recorder 选项
  sink: "out/rec.csv",                    // 字符串 = { path: "out/rec.csv", format: "csv" }
});
m.recorder({ nodes, dofs, response?, every?, sink: { path: "out/vec.csv", format: "csv" } });
m.recorder({ element, field, component?, every?, sink: { path: "out/rec.txt", format: "text" } });
```

- `sink` 支持两种形态：
  - **字符串**：非空路径，等价 `{ path: sink, format: "csv" }`；
  - **对象**：仅允许键 `path`（必填、非空字符串）与 `format`（可选，`"csv"` | `"text"`，缺省 `"csv"`）；未知键 → `badArgs`。
- `sink` 是 facade 选项，按**自有属性**读取（`Object.hasOwn` 风格）：`sink: undefined` 视同未给（剥离后调用 wasm，不落盘、不报错）；
  `sink: null` / 非字符串非对象（数字、布尔、数组、函数…）→ `FeaError("badArgs")`。
- 路径由 Node `fs` 解释（相对路径相对当前工作目录；绝对路径原样）；不创建父目录（目录不存在 → 原始 Node `ENOENT` 错误）。
- 其他选项（`node/dof/response/every/nodes/dofs/element/field/component`）保持既有校验/语义，原样透传 wasm。

### 2.2 创建顺序与初文件

1. **先校验 `sink`**（类型/未知键/`format`/空 `path`）：失败抛 `FeaError("badArgs")`，**不调用 wasm、不创建 recorder**；
2. 校验通过后调用 wasm 原 `m.recorder(剥离 sink 后的 opts)` 创建 recorder（其余选项错误由 wasm 按既有规则抛出，失败不追加）；
3. 立即同步覆盖写初文件：`writeFileSync(path, rec.toCSV(), "utf8")`（此时无样本 → CSV 仅表头 `time,value\n`；
   向量 `width > 1` 为 `time,c0,...,c{width-1}\n`；`format: "text"` 同为该文本导出，见 §3）；
4. 写初文件成功后才把该 recorder 登记为该 model 的 sink（后续 `run` 刷新、`flushSink()` 生效）。

**写初文件失败**（目录不存在 / 权限 / 路径非法）：向上抛出**原始 Node 错误**（不包装为 `FeaError`、不吞）。
此时第 2 步的 recorder 已在模型上创建（`toJSON().recorders` 增 1），但 sink 未登记——后续 `run` 不会自动写该文件、也不会再抛写错误。
契约：需要原子「要么都成功要么都不创建」时请先确保目录/权限可用，或在捕获错误后用 `rec.clear()`/新建模型。

### 2.3 刷新时机（每次 `Analysis.run()` 成功后）

- facade 包装 `Model.prototype.analysis`（WeakMap 绑定 `Analysis` 实例 → `Model` 实例，不修改返回对象/原型）与
  `Analysis.prototype.run`（保留 wasm-bindgen 方法、`instanceof`、`Object.getPrototypeOf`、返回值 `{ ok, steps, iterations, norms, time }`
  与 `iterations()/testNorms()/time` 诊断行为）。
- `run(steps)` **成功返回后**：遍历该 model 登记的全部 sink，逐个执行
  `writeFileSync(path, rec.toCSV(), "utf8")`（同步、覆盖写完整当前内容；非追加；文件内容 == 当时 `rec.toCSV()` 字符串，
  含 `every` 采样过滤、向量多列格式原样）。
- **`run` 抛错（不收敛 / 奇异 / 参数错误等）时不刷新**：文件保持上一次成功写入的内容；recorder 状态也按 wasm 既有失败回滚语义。
- `run(0)` 成功也刷新（内容不变，无害）；`static` / `transient`（以及 `LoadControl` / `DisplacementControl` / `ArcLength` /
  `MinUnbalDispNorm` / 5 种时程积分器）均经同一 `Analysis.run` 路径。
- 同一 model 可同时存在多个 `analysis(...)` 实例（各自绑定同一 model）；任一 `run` 成功都会刷新该 model 所有 sink。
- 刷新写失败（如目录在运行中被删）：`run` 的 wasm 步已成功推进，随后 `writeFileSync` 抛**原始 Node 错误**（不吞、不包装）；
  sink 仍保持登记，后续 `run` 会继续尝试写（直到路径恢复或用户处理）。若一次刷新有多个 sink 且中途失败，已写出的前序文件保持已写状态。
- 无 `sink` 的 recorder / 模型：`Model.prototype.analysis` 与 `Analysis.prototype.run` 包装仅做 WeakMap 查找（空列表 no-op），行为与既有逐位一致。

### 2.4 `clear()` 与 `flushSink()`

- `rec.clear()`（wasm 既有）：清空历史并把采样相位归零；**不自动写文件**（文件保留上次成功 `run` 的内容，直到下一次成功 `run` 或手动 `flushSink()`）。
- Node 入口在 `Recorder.prototype` 上新增 `flushSink(): void`：
  - 若该 recorder 由带 `sink` 的调用创建：同步覆盖写当前 `rec.toCSV()` 到其 sink 路径；写失败抛原始 Node 错误；
  - 若该 recorder 无 sink（或由 `fromJSON`/`loadBinary` 恢复）：**no-op**，返回 `undefined`（不抛错）。
- `flushSink()` 对 `clear()` 后的 recorder 写出仅表头内容；也用于外部修改文件后手动重同步。

### 2.5 `EnvelopeRecorder` 不支持 sink

- `EnvelopeRecorder` 在 wasm 侧**没有** `toCSV()` / `toText()` 导出（仅 `max/min/absMax/...` 标量 getter）。
  因此本片**仅 `Recorder` 支持 sink**：
  - `m.envelopeRecorder({ ..., sink })`（任意合法 sink 形态）→ `FeaError("badArgs")`，消息
    `envelopeRecorder: sink is only supported for recorder (EnvelopeRecorder has no CSV/text export)`，且不追加 envelope；
  - 非法 `sink` 值在 envelopeRecorder 上同样先按 §2.1 报 `badArgs`（消息含 `sink`），不追加；
  - `envelopeRecorder` 无 `sink` 时行为完全不变。

### 2.6 与 `Analysis` / `Model` 的绑定

- 使用三个 WeakMap：`analysis → model`（在 `Model.prototype.analysis` 包装中登记）、`model → sink 条目列表`、`recorder → sink 条目`（供 `flushSink()`）；
  `Recorder → sink 条目`（供 `flushSink`）。不向 wasm 对象添加可见属性/不污染 `Object.keys`。
- 包装不改变 `Model` / `Analysis` / `Recorder` 的构造器与原型链：`instanceof`、`Object.getPrototypeOf`、`toCSV()/values()/times()/width/every/stepsSinceRecord/clear()` 均原样。
- 无其它 `run` 入口：wasm 仅导出 `Analysis.run`（`#[wasm_bindgen(js_name = run)]`），无 `Model.runStatic` 等。

## 3. 格式（`csv` / `text`）

- `format: "csv"`（缺省）：写入 `rec.toCSV()` 的完整字符串：
  - 标量 `width == 1`：`time,value\n` 表头 + 每样本 `t,v\n`（与既有 `toCSV` 逐字节一致）；
  - 向量 `width > 1`：`time,c0,...,c{width-1}\n` 表头 + 每样本一行 `width` 列（`values[s*width+c]`）；
  - `every = k`：仅采样点（第 `k, 2k, …` 个成功步）行；无样本时仅表头。
- `format: "text"`：本仓库 `Recorder` 仅导出 `toCSV()`（**无独立 `toText()`**，见 M7-13 spec §3.3）。
  `"text"` 作为文本导出格式被接受，写入内容与 `format: "csv"` **相同**（`rec.toCSV()`）；`csv` 与 `text` 均无额外分隔符/引号/编码差异（UTF-8）。
  此为本片对任务书「`format:"text"` == `rec.toText()`」的明确偏差：不新增 wasm/JS `toText()` API，避免改动 wasm 体积与既有契约。
- 无样本初文件：`csv` 与 `text` 均为仅表头（`time,value\n` 或向量表头）；**不是空文件**（与任务书「CSV 表头/空内容，text 为空」的差异一并记录：因无 `toText()`，text 亦为表头）。

## 4. 错误码摘要

| 情形 | 行为 |
|---|---|
| `sink: 123` / `null` / `true` / `{}` / `[]` / 函数 | `FeaError("badArgs")`（消息含 `sink`）；不创建 recorder |
| `sink: ""` / `{ path: "" }` / `{ path: 非字符串 }` / 缺 `path` | `FeaError("badArgs")`（消息含 `sink`）；不创建 recorder |
| `{ path, format: "json" }` / `format: null` / 非 `"csv"`/`"text"` | `FeaError("badArgs")`（消息含 `sink.format`）；不创建 recorder |
| `{ path, extra: 1 }`（未知键） | `FeaError("badArgs")`（消息含 `sink option "extra"`）；不创建 recorder |
| `sink: undefined` | 视同未给（剥离后调用 wasm，不落盘、不报错） |
| `envelopeRecorder({ ..., sink })`（合法或非法 sink） | `FeaError("badArgs")`；不追加 envelope |
| 目录不存在/权限/路径非法（创建时写初文件） | **原始 Node 错误**（如 `ENOENT`/`EACCES`，`name !== "FeaError"`）；recorder 已创建但 sink 未登记 |
| 刷新时写失败（`run` 后） | **原始 Node 错误**；`run` 的求解步已成功推进、recorder 已记录；sink 保持登记 |
| `run` 抛错（`convergence`/`singular`/…） | 不写文件（保持上次成功内容）；错误原样抛给调用方 |
| `flushSink()` 无 sink | no-op（`undefined`） |
| `flushSink()` 写失败 | 原始 Node 错误 |
| 浏览器入口含 `sink`（`sink !== undefined`） | `FeaError("badArgs")`，消息 `recorder sink is only available in the Node entry (fea.js/dist/index.js)` |

错误对象形态与既有 facade 一致：`err.name === "FeaError"`、`err.code === "badArgs"`（`new Error` + 赋值，非 wasm 构造）。

## 5. 浏览器入口拦截

- `dist/fea.js`（web 入口）facade 包装 `Model.prototype.recorder` / `Model.prototype.envelopeRecorder`：
  - 选项为对象且自有 `sink` 属性且 `sink !== undefined` → 抛
    `FeaError("badArgs")`，消息 `recorder sink is only available in the Node entry (fea.js/dist/index.js)`；
  - `sink: undefined` → 浅拷贝剥离后调用 wasm（不报错、不落盘）；
  - 无 `sink` 键 → 原样调用 wasm（既有行为不变）。
- `dist/fea.js` **不 import `node:fs`、不引用 `writeFileSync`**（`grep -n "node:fs" dist/fea.js` 空），浏览器/Worker 可正常加载；
  `node:fs` 仅出现在 `dist/index.js`。

## 6. 快照（`toJSON()` / `saveBinary()`）

- `sink` 是 JS facade 选项，wasm 从未见到；`toJSON()` 与 `saveBinary()` **不包含** `sink` 或文件路径（快照 schema 与字节不变）。
- `Model.fromJSON(json)` / `Model.loadBinary(bytes)` 恢复的模型/recorder **没有 sink**：后续 `analysis(...).run(...)` 不会写任何文件，
  恢复后的 `Recorder` 也无 JS 句柄可调 `flushSink`；往返 `toJSON()` 逐字节一致。
- 原模型仍保持其 sink 登记，继续 `run` 正常刷新。
- 既有 recorder / envelope / every / vector / 快照行为与字节完全不变。

## 7. d.ts（`packages/fea.js/dist/index.d.ts`）

```ts
export type RecorderSink = string | { path: string; format?: "csv" | "text" };
export type RecorderOptionsBase =
  | { node: Node; dof: string | number; response?: "disp" | "vel" | "accel" | "reaction"; every?: number }
  | { nodes: Node[]; dofs: Array<string | number>; response?: "disp" | "vel" | "accel" | "reaction"; every?: number }
  | { element: ElementRef; field: ElementField; component?: number; every?: number };
export type RecorderOptions = RecorderOptionsBase & { sink?: RecorderSink };
export declare class Recorder {
  values(): Float64Array;
  times(): Float64Array;
  toCSV(): string;
  clear(): void;
  flushSink(): void;
  readonly length: number;
  readonly width: number;
  readonly every: number;
  readonly stepsSinceRecord: number;
}
```

- 保持既有 `RecorderOptions` 三个联合分支字面文本不变（既有 d.ts 测试断言依赖），用 `RecorderOptionsBase & { sink?: RecorderSink }` 追加 `sink`；
- `Model.recorder` / `Model.envelopeRecorder` 注释说明 Node-only 与 envelope 不支持；`Recorder.flushSink(): void` 声明（非 optional，无 sink 时 no-op）。

## 8. 测试与实测数字

- 无 Rust 改动：`cargo test --workspace` **654 passed / 0 failed / 2 ignored** 不变；无新 golden（25 不变）。
- JS `tests/js/m7_recorder_file_sink.test.ts` **17 tests**：
  1. 初文件（标量/对象/向量/`text`、覆盖已存在文件、仅表头）；
  2. 每次静态 `run` 后刷新（覆盖写累积、逐行与 `times/values` `Object.is` 一致）；
  3. `format: "text"` == `toCSV()`；字符串 sink == `{ path, format: "csv" }`；
  4. 向量 `width=4` 多列 CSV == `toCSV()`；
  5. `every=2` 采样行落盘（首步仅表头、第 2/4 步）；
  6. 多 sink 独立（scalar/vector/text/element/every + 另一模型互不影响）；
  7. transient（Newmark 4 步）刷新；
  8. `run(0)` 成功且内容不变；
  9. `flushSink()` 重写（`clear()` 后仅表头）、无 sink no-op；
  10. `envelopeRecorder` + sink → `badArgs` 且不追加；
  11. 非法 sink 矩阵（14 类）→ `badArgs` 不创建 recorder；`sink: undefined` 视同缺省；
  12. 目录不存在创建 → 原始 `ENOENT`、recorder 已创建但 sink 未登记、后续 run 正常不写；
  13. 刷新写失败 → 原始 `ENOENT`，`run` 已推进（`rec.length=2`、`time=2`）；
  14. `run` 抛错（`NewtonRaphson tol=1e-12 maxIter=1` → `convergence`）不刷新、状态不变、后续成功 run 恢复；
  15. 快照 `toJSON()`/`saveBinary()` 不含 `sink`/路径；`fromJSON`/`loadBinary` 往返逐字节、恢复模型 run 不写原文件、原模型仍刷新；
  16. facade 包装不破坏 `instanceof`/原型/`Analysis.run` 返回值与诊断/`Recorder` 方法与 getter/同模型多 `analysis`；
  17. 浏览器入口静态断言（含拦截消息/`__webRejectSink`/无 `node:fs`/无 `writeFileSync`；node 入口含 `node:fs`/`writeFileSync`/`flushSink`）与 d.ts 声明。
- 示例 `examples/recorder_file_sink.js`：**34/34 checks**（临时目录 `os.tmpdir()`，结束清理；不写仓库）。
- vitest：**45 files / 385 tests passed**（44·368 基线 + 17）；examples：**43/43**（42 + 1）；E2E 11；docs build ✓；site 内部词 grep 空。
- wasm：raw **1,430,347 B** / Node zlib gzip-9 **491,552 B**（**0 字节变化**；余量 20,448 B ≈4.0%；`check:budget` ✓）。

## 9. 限制与说明

- 仅 Node 入口支持 `sink`；浏览器入口明确报错（不引入 `node:fs`）。
- 仅 `Recorder` 支持 `sink`；`EnvelopeRecorder` 无文本导出 → 明确 `badArgs`。
- 写入为**同步覆盖写**（`writeFileSync`）：每次成功 `run` 重写完整内容（非增量/非流式）；大样本高频 `run` 时 I/O 成本随历史长度增长（与 `toCSV()` 字符串构造同阶）。
- 不自动创建父目录；写失败按原始 Node 错误抛出；创建期写失败会留下已创建的 recorder（无 sink 登记）——文档/测试按此契约断言。
- `format: "text"` 与 `"csv"` 写入相同文本（无独立 `toText()`）；初文件为表头文本而非空文件。
- `clear()` 不写文件；`flushSink()` 无 sink 为 no-op。
- `sink` 不进入 `toJSON()`/`saveBinary()` 快照；恢复的模型无 sink。
- 无新依赖、无 Rust/wasm 源码改动、无新 golden；clean-room（未参考/复制上游源码）。

## 独立审查与修订（2026-12-22）

- 独立 codex 审查（基线 `849923c`，`PRE/POST 849923c dirty=0`）：**通过 0 Blocker / 0 Major / 4 Minor / 3 Nit**；报告 `docs/reviews/codex-independent-review-M7-16-2026-12-22.md`。
- Minor 1（`format:"text"` 无独立 `toText()`）：「text」写入内容与 `toCSV()` 相同（本库 Recorder 仅导出 `toCSV()`）；已在 spec/类型注释/文档写明，维持契约。
- Minor 2（d.ts 过宽）：新增 `RecorderBaseOptions` 与 `EnvelopeRecorderOptions = RecorderBaseOptions`（envelope 类型上排除向量与 sink），`envelopeRecorder(opts: EnvelopeRecorderOptions)`；`Recorder.flushSink?()` 改为可选（浏览器入口 undefined）。
- Minor 3（旧文案）：`guide/getting-started.md`、`guide/api-analysis.md`、`docs/00` §3w、`MILESTONE-M7.md` M7-12/M7-13 历史说明统一为「文件 sink 已于 M7-16 交付（Node 入口）；剩余仅快照压缩可选；浏览器端下载未提供」。
- Minor 4（数字）：`MILESTONE-M7.md` raw 余量 143,385 → **142,517 B**；wasm 类数 51 → **52**（`MILESTONE-M7.md`、`docs/00`）；本 spec「两个 WeakMap」→ 三个。
- Nit 1：状态回填 `849923c` + 审查结论。
- Nit 2：JS 测试补 `sink: ""`、函数、Symbol 非法输入；浏览器入口新增**动态 import（不 init）+ 实际调用拦截**断言 `FeaError/badArgs` 与消息。
- Nit 3：`flushSink` 改为 `Object.defineProperty(..., enumerable:false)`（与 wasm-bindgen 原型方法一致）。
- 修订后复验（父代理）：`cargo test --workspace` **654 passed / 0 failed / 2 ignored** · `pnpm test` **45 files / 385 tests** · examples **43/43**（`recorder_file_sink.js` 34/34）· wasm raw 1,430,347 B / Node zlib gzip-9 491,552 B（不变；余量 20,448 B ≈4.0%）· `pnpm docs:build` ✓ · E2E **11 passed** · site grep 空。
