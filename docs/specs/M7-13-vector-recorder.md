# M7-13 · 多节点/多自由度向量 recorder（`nodes × dofs` 通道、扁平 `values`、`width`）

> 对应 `docs/02-feajs-开发计划.md` §M7 优先级 4 余项第二批（recorder「多 dof / 多点记录」）；里程碑报告见
> [`docs/MILESTONE-M7.md`](../MILESTONE-M7.md) §1l；前序契约见
> [`docs/specs/M7-07-recorders-snapshot.md`](M7-07-recorders-snapshot.md)（recorder 字段/快照）、
> [`docs/specs/M7-12-recorder-sampling.md`](M7-12-recorder-sampling.md)（采样定时器 `every`）与
> [`docs/specs/M6-5-save-restore.md`](M6-5-save-restore.md)（§4.8 由本片扩展）。
> clean-room：仅按既有节点 recorder / Envelope / 快照语义增加多通道向量规格，无新依赖、无 version 升级
> （仍在 `version = 1` 内向后兼容）、未参考/复制任何上游源码。

## 1. 范围与目标

- 新增**向量 recorder 规格**：单条 `Recorder` 同时记录多个节点 × 多个自由度的节点响应
  （`disp` / `vel` / `accel` / `reaction`），通道宽度 `width = nodes.len() * dofs.len()`。
- **采样布局**：每次采样（成功步，按 M7-12 `every` 相位）按 `nodes` 外层、`dofs` 内层顺序读取 `response`
  → `width` 个值；`Recorder.values` **扁平存储**（第 `s` 个样本第 `c` 通道 = `values[s * width + c]`）；
  `Recorder.times` 每样本 1 个时刻；标量 recorder `width = 1` 且行为/数值逐位不变。
- Rust：`RecorderSpec::NodeSet { nodes: Vec<Tag>, dofs: Vec<usize>, response: NodeResponse }`
  （`every` 仍为 `Recorder` 外层字段，与 M7-12 风格一致）；`RecorderSpec::width()` / `Recorder::width()`；
  `Session::add_recorder[_with_every]` 支持；`add_envelope_recorder[_with_every]` 对 `NodeSet` → `badArgs`。
- JS：`m.recorder({ nodes: [Node...], dofs: [1-based...], response?, every? })`；
  `Recorder.width` 只读 getter；d.ts 更新；`m.envelopeRecorder({ nodes, ... })` → `badArgs`。
- M6.5 快照：`recorders[].spec` 新形态 `{ "kind": "nodeSet", "nodes": [tag...], "dofs": [0-based...], "response": "disp" }`；
  扁平 `values` 长度校验 `values.len() == times.len() * width`（标量也走同一式，`width = 1` 等价旧等长校验）；
  旧快照兼容；奇/偶中断续算（静力 + transient，`every=2`）与连续运行逐字节一致。
- 不在本片范围：文件 sink（**已于 M7-16 以 Node 入口 JS facade `sink` 选项交付**：见 [`M7-16-recorder-file-sink.md`](M7-16-recorder-file-sink.md)）、快照压缩（仍为优先级 4 剩余可选后续）；Envelope 向量化（明确 `badArgs`）；
  元素字段向量 recorder（仍为单分量 `element/field/component`）；`values` 二维嵌套结构（保持扁平）。

## 2. 语义与通道布局

### 2.1 规格与宽度

- `RecorderSpec::NodeSet { nodes, dofs, response }`：
  - `nodes: Vec<Tag>` 非空；每个 tag 须存在于当前模型（缺失 → `notFound`，与 `Node` 标量一致）；重复允许；
  - `dofs: Vec<usize>` 非空，**0-based**、每项 `< ndf`（越界 → `badArgs`，消息含 `node <tag> dof <d> out of range`）；重复允许；
  - `response: NodeResponse` 任意（`Disp` / `Vel` / `Accel` / `Reaction`）；
  - `every` 在 `Recorder` 外层（同 M7-12，`1..=MAX_RECORDER_EVERY`）。
- `width = nodes.len() * dofs.len()`；`RecorderSpec::width()` 标量规格（`Node` / `ElementAxial` / `Element`）= 1，
  `NodeSet` = `nodes.len() * dofs.len()`；`Recorder::width()` 返回该值（Rust）；JS `Recorder.width` getter。
- 通道索引：**第 `c` 通道 = 节点 `nodes[c / dofs.len()]` 的 `dofs[c % dofs.len()]`**；
  即 `nodes` 外层、`dofs` 内层，**保持输入顺序（不排序/不去重）**；重复节点/dof 产生重复通道。
- 每个成功步样本：`times.push(t)` 一次；`values` 追加 `width` 个扁平值（`s` 样本的通道 `c` 位于 `values[s*width + c]`）。
  因此 `values.len() == times.len() * width`；`length`（JS）/ `Recorder.times.len()` 仍为样本数。
- 标量 recorder：`width = 1`，`values.len() == times.len()` 保持不变（旧代码/快照语义不变）。

### 2.2 采样 / `every` / 失败步 / `clear`

- 与 M7-12 完全一致：每条 recorder 独立 `steps_since_record`；每个成功步 `+1`，达 `every` 时采样
  （向量 recorder 追加 1 个时刻 + `width` 个值）并归零；失败步（不收敛/奇异/非有限回滚）与 `run(0)` 不推进相位、不记录。
- `run(1)` 循环与一次 `run(n)` 等价（无跨调用隐藏状态）；静力（`LoadControl` / `DisplacementControl` /
  `ArcLength` / `MinUnbalDispNorm`）与时程（`Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` / `ExplicitDifference`）
  经同一 `record_step()`。
- JS `Recorder.clear()`：清空 `times` 与 `values`（扁平）并把相位归零，`width` / `every` 保留；后续成功步继续采样。
- 记录仍只发生在成功步（`commit` 与 `time` 更新之后）；`response` 在记录时读取已提交节点状态；
  节点缺失（正常情况下不会发生）写 `NaN` 通道值（与标量一致）。

### 2.3 与标量 recorder 的等价

- 同一模型同一运行中，向量 recorder 的第 `c` 通道逐样本与对应标量 recorder
  `{ node: nodes[c / dofs.len()], dof: dofs[c % dofs.len()], response, every }` **逐位一致**
  （Rust `to_bits()` / JS `Object.is`）；`times` 逐位一致。
- `every = k` 的向量序列 == `every = 1` 向量序列按样本 `[k-1, 2k-1, …]` 过滤（每组 `width` 个连续值），逐位一致。

### 2.4 Envelope 不支持向量

- `Session::add_envelope_recorder` / `add_envelope_recorder_with_every` 对 `RecorderSpec::NodeSet` →
  `FeaError::badArgs`，消息 `envelopeRecorder: multi-node vector recorder (nodeSet) is not supported`
  （含 `envelopeRecorder` 与 `nodeSet`）；失败不追加条目。
- JS `m.envelopeRecorder({ nodes, dofs, ... })`：形态校验通过的 `NodeSet` 在 Rust 创建入口同上 `badArgs`；
  形态本身畸形（空数组/非数组/越界/非句柄等）在 JS 解析阶段即 `badArgs`/`nonFinite`（与 `m.recorder` 相同）。
- 快照中 `envelopes[i].spec.kind == "nodeSet"` → 恢复期 `badArgs`（消息含 `envelopeRecorder` 与 `nodeSet`）。

## 3. API

### 3.1 Rust

```rust
pub enum RecorderSpec {
    Node { node: Tag, dof: usize, response: NodeResponse },
    NodeSet { nodes: Vec<Tag>, dofs: Vec<usize>, response: NodeResponse },  // M7-13（Vec → 枚举不再 Copy）
    ElementAxial { element: Tag },
    Element { element: Tag, field: ElementField, component: usize },
}
impl RecorderSpec {
    pub fn width(&self) -> usize;   // 标量 1；NodeSet = nodes.len() * dofs.len()
}
impl Recorder {
    pub fn width(&self) -> usize;
}
```

- `RecorderSpec` 由 `#[derive(Clone, Copy, …)]` 改为 `#[derive(Clone, …)]`（`NodeSet` 含 `Vec`）；既有字面量构造
  与 `add_recorder` / `add_envelope_recorder` 调用保持兼容（需要复用的测试/调用方改 `.clone()`；工作树内仅既有测试
  3 处构造更新）。`lib.rs` 导出不变（`RecorderSpec` 已公开）。
- 校验（`Session::validate_recorder_spec`）：`NodeSet` 先查 `nodes` 非空、`dofs` 非空（`badArgs`），再逐节点
  `domain.node(tag)?`（缺失 `notFound`），再逐 dof `< n.ndf`（越界 `badArgs`）；规格校验先于 `every` 校验（同 M7-12）。
- `record_step`：到期 recorder 若为 `NodeSet` 调 `sample_nodeset`（`nodes` 外层、`dofs` 内层，复用节点响应读取），
  追加 `t` 与扁平值；否则走既有标量路径（逐位不变）。

### 3.2 JS / wasm / d.ts

```ts
m.recorder({ nodes: [n2, n3], dofs: [1, 2], response?: "disp" | "vel" | "accel" | "reaction", every?: number }): Recorder
m.envelopeRecorder({ nodes, dofs, ... })   // → FeaError("badArgs")（不支持）
```

- 键白名单：`node/dof/response/element/field/component/every/nodes/dofs`；未知键仍 `badArgs`。
- `nodes` 与 `node/dof/element/field/component` 任一非 `null` 值同时出现 → `badArgs`（消息含 `cannot be combined`）；
  `dofs` 单独出现（无 `nodes`）→ `badArgs`；`nodes` 缺 `dofs` → `badArgs`。
- `nodes`：非空 `Array`，每项必须为 `addNode()` 返回的已注册 `Node` 实例（非数组/空/非句柄/`null`/数字/其它 wasm
  句柄 → `badArgs`，消息含 `nodes[i]`）。
- `dofs`：非空 `Array`；每项按既有 `single_dof` 约定解析：**1-based 整数** `1..=ndf` 或 dof 名称
  （`"ux"`/`"uy"`/`"uz"`/`"rx"`/`"ry"`/`"rz"`）；`NaN`/`±Infinity` → `nonFinite`；
  `0`/负数/小数/越界/未知字符串/`null`/布尔/对象/数组 → `badArgs`（消息含 `dof`）。
- `response`：缺省/`null`/`undefined` → `"disp"`；`"disp"|"vel"|"accel"|"reaction"`；其余 → `badArgs`。
- `every`：同 M7-12（缺省/`null`/`undefined` → 1；`NaN`/±Infinity → `nonFinite`；其余非法 → `badArgs`，消息含 `every`）。
- 重复 `nodes` / `dofs` 允许（保持顺序）；校验失败不追加 recorder/envelope。
- `Recorder` 类新增 `width` getter（只读，number；标量 1）；`length` 改为 `times.len()`（样本数；标量等价旧值）。
  `values()` 仍返回扁平 `Float64Array`；`times()` 返回每样本 1 个时刻的 `Float64Array`。
- d.ts（`packages/fea.js/scripts/build.mjs` 模板 + release 重建）：

```ts
export type RecorderOptions =
  | { node: Node; dof: string | number; response?: "disp" | "vel" | "accel" | "reaction"; every?: number }
  | { nodes: Node[]; dofs: Array<string | number>; response?: "disp" | "vel" | "accel" | "reaction"; every?: number }
  | { element: ElementRef; field: ElementField; component?: number; every?: number };
export declare class Recorder {
  values(): Float64Array;
  times(): Float64Array;
  toCSV(): string;
  clear(): void;
  readonly length: number;
  readonly width: number;
  readonly every: number;
  readonly stepsSinceRecord: number;
}
```

- 无新 wasm 类（仍 51）；`EnvelopeRecorder` 无新 getter。

### 3.3 `toCSV` / `toText` 格式

- `width == 1`：**逐字节保持** `time,value\n` 表头 + 每样本一行 `t,v\n`（Rust `Display` 最短往返精度）。
- `width > 1`：表头 `time,c0,c1,...,c{width-1}\n`，每样本一行 `t,v0,v1,...,v{width-1}\n`；
  第 `s` 行第 `c` 列 = `values[s*width + c]`（列 `c0..` 对应通道 `c = node_idx*dofs.len() + dof_idx`）。
- 无样本时：标量 `time,value\n`；向量 `time,c0,...,c{width-1}\n`（仅表头）。
- 本仓库导出方法名为 `toCSV()`（无独立 `toText()`）；`toCSV()` 即文本导出。

## 4. M6.5 快照（`version = 1` 内扩展）

- `recorders[i].spec` 新形态：

```json
{ "kind": "nodeSet", "nodes": [2, 3], "dofs": [0, 1], "response": "disp" }
```

  - `nodes`：非空整数数组（tag；可重复）；`dofs`：非空整数数组（**0-based**；可重复）；`response`：
    `"disp"|"vel"|"accel"|"reaction"`；字段顺序固定 `kind, nodes, dofs, response`；
  - `recorders[i]` 字段序不变：`spec, every, stepsSinceRecord, times, values`；`values` 扁平
    （`values.len() == times.len() * max(1, nodes.len() * dofs.len())`，标量 `width = 1` 与旧等长校验等价）；
    `envelopes` 不变（且 `spec.kind` 不得为 `nodeSet`）。
- **恢复校验**（`fromJSON` / `fromJsonValue` / `fromBinary` / `loadBinary`，失败 `badArgs` 含路径 `recorders[i]`）：
  - `spec` 键白名单 `kind,nodes,dofs,response`（未知键 → `badArgs`）；`nodes`/`dofs` 必填且非空；
  - `nodes` 每项须为整数 tag（小数/字符串/布尔/`null` → `badArgs`）；缺失节点 → `badArgs`（消息保留 `node <tag> not found`）；
  - `dofs` 每项须为非负整数（`-1`/小数/字符串/`null`/布尔 → `badArgs`）；`dof >= ndf` → `badArgs`（消息含 `out of range`）；
  - 重复节点/dof 允许；`response` 须为四者之一（未知 → `badArgs`）；
  - `values.len()` 必须等于 `times.len() * width`（少/多 → `badArgs`；`width > 1` 消息含 `width <w>` 与 `expected <n>`；
    标量保留旧消息 `times has … entries, values has … (must be equal)`）；
  - 旧 `kind:"node"` 混入 `nodes`/`dofs` → `badArgs`（`unknown field`）；`envelopes[i].spec.kind == "nodeSet"` → `badArgs`；
  - 二进制快照的 `Session` 记录 payload 复用同一 JSON/`StateValue` 校验与帧格式（无新记录类型）。
- **旧快照兼容**：无 `nodeSet` 类型、无 `every`/`stepsSinceRecord` 的旧快照照常加载（标量默认 1/0），重发逐字节一致。
- **续算语义**：恢复后向量 recorder 保持 `nodes/dofs/response/width/every/stepsSinceRecord` 与扁平历史；
  续跑与连续运行在**静力与 transient（Newmark、线性、`every=2`）** 奇/偶中断下 `toJSON()` 与 `saveBinary()` 逐字节一致
  （`values` 逐位一致）。

## 5. 校验错误码摘要

| 情形 | Rust | JS |
|---|---|---|
| `nodes`/`dofs` 空 | `badArgs`（`nodes must not be empty` / `dofs must not be empty`） | `badArgs` |
| 节点不存在（创建） | `notFound` | `notFound`（Rust 透传） |
| `dof >= ndf` | `badArgs`（`node <tag> dof <d> out of range (ndf = …)`） | `badArgs` |
| `nodes`/`dofs` 非数组/缺项/混用 | — | `badArgs` |
| `nodes[i]` 非 Node 句柄 | — | `badArgs`（消息含 `nodes[i]`） |
| `dofs` 元素 `NaN`/±Infinity | — | `nonFinite` |
| `dofs` 元素 `0`/负/小数/未知名/类型错 | — | `badArgs`（消息含 `dof`） |
| `response` 非法 | — | `badArgs` |
| `every` 非法 | `badArgs`（规格校验之后） | `badArgs` / `nonFinite`（同 M7-12） |
| `add_envelope_recorder(NodeSet)` | `badArgs`（含 `envelopeRecorder`/`nodeSet`） | `badArgs` |
| 快照 `kind:"nodeSet"` 畸形（空/缺项/非整数/越界/未知 response/长度不符/未知键/旧 kind 混新字段/envelope nodeSet） | `badArgs` | `badArgs` |
| 快照缺失节点 | `badArgs`（包装 `node <tag> not found`） | `badArgs` |

## 6. 限制与说明

- `values` 保持**扁平**（不做二维 `number[][]`），调用方按 `s*width + c` 索引（`NodeSet` 的 `dofs` 内层顺序）；
  文档/示例/d.ts 同步说明；标量旧代码 `values[i]` / `values.len()==length` 不受影响。
- `Recorder.length`（样本数）与 `Recorder.values().length`（`length*width`）在 `width > 1` 时不同。
- `toCSV()` 列名采用通用 `c0..c{width-1}`（不嵌入节点 tag/dof 名，避免字符/转义歧义）；通道语义见 §2.1。
- `dofs` 在 JS 中接受 1-based 整数与 dof 名称字符串（既有 `single_dof` 约定；d.ts `Array<string | number>`），
  快照中统一为 0-based 整数。
- `NodeSet` 的 `every` 仍在外层 `Recorder`（`RecorderSpec::NodeSet` 不含 `every`，与 M7-12 一致）。
- Envelope 不支持向量（无 `max/min/absMax` 逐通道语义；明确 `badArgs`）。
- `RecorderSpec` 不再 `Copy`（含 `Vec`）；依赖旧 `Copy` 的 Rust 调用方需 `.clone()`（工作树既有测试 3 处构造已更新，无行为变化）。
- 仅节点响应（disp/vel/accel/reaction）向量化；单元字段多分量 recorder 未扩展（仍 `element/field/component` 单通道）。
- 快照仍 `version = 1`；新快照（含 `nodeSet`）不能被旧版本解析器读取（旧版会报未知 spec kind），旧快照可被新版本读取。
- 无新 golden、无新依赖；clean-room（未参考/复制上游源码）。

## 7. 测试与实测数字

- Rust `crates/feajs-api/tests/m7_recorder_vector.rs` **13 tests**：宽度/非排序通道布局与标量逐位（`[2,1]×[1,0]` 4 通道 + 固定端 0）、
  重复节点/dof、时程四响应（Newmark 8 步）逐通道逐位、静力 reaction、`every=2/3/20` 过滤逐位（静力 + 时程）、
  `run(1)×7 == run(7)` JSON/二进制逐字节与 `run(0)`、失败步不推进/不记录、`equalDOF` 与 `imposedMotion` 模型、
  校验/Envelope 不支持、静力快照 `every=2/3` cut=1..5 奇偶续算与连续逐字节（含 `kind:"nodeSet"` 规格/扁平值/重复节点）、
  transient 快照 `every=2` cut=1..7 续算逐字节、旧快照（缺 `nodeSet`/定时字段）兼容、畸形 JSON（nodes/dofs 缺·空·非整·越界·未知 response·长度不符·未知键·旧 kind 混新·envelope nodeSet·标量等长消息）
  与二进制变异（空 nodes / dof 越界 / 非整数 tag / values 删一）`badArgs`。
- JS `tests/js/m7_recorder_vector.test.ts` **16 tests**：API 宽度/扁平布局/非排序/重复、四响应时程与标量逐位、静力 reaction、
  `every` 静态/时程过滤、`run(1)×N`/`run(0)`/失败步/`clear`、`TwoNodeLink` 模型、参数矩阵（缺/空/非数组/非句柄/越界/0/负/小数/
  字符串/NaN/Inf/null/重复允许/混用/未知键/every/非对象）、`envelopeRecorder` 不支持、`toCSV`（width=1 不变 + width>1 表头行）、
  快照静态奇偶续算（JSON+二进制逐字节）、transient 续算逐字节、旧快照、畸形 JSON 矩阵、二进制补丁重签变异、d.ts。
- 示例 `examples/vector_recorder.js`：**34/34 checks**（2D 三节点悬臂梁 10 步、`nodes=[n2,n3], dofs=[1,2]` width 4、
  与标量逐位、非排序、重复、四响应时程、every=2/3/20、静态/transient 快照奇偶续算逐字节、畸形 JSON、旧快照、
  参数矩阵、Envelope 不支持、toCSV）。
- wasm（预算口径：Node zlib `gzipSync` level 9）：raw **1,398,087 B** / gzip **479,598 B**（较 M7-12 +7,175 / +2,855 B；gzip 余量 **32,402 B ≈6.3%**）；`pnpm --filter feajs-web check:budget` 同值（≤ 1,572,864 / ≤ 512,000，余量 32,402 B；CLI `gzip -9 -c` 478,737 B 仅工具对比）。
- 全量复验见 `docs/MILESTONE-M7.md` §4（Rust 605 / vitest 42 files·342 / examples 40/40 / goldens 24 未改）。

- 错误优先级/句柄语义：Rust 先校验规格（节点/dof 存在性等）再解析 `every`；JS 沿用既有标量行为（`every` 的数值类型错误可能先报，缺失节点 + `every=0` 先报 `every`，越界 dof 先报 dof）；跨模型同 tag 的 `Node` 句柄按 tag 解析（既有 M4-03 约定）；缺失 tag 报 `notFound`。
