# M7-12 · recorder 采样定时器 `every`（每 k 个成功步采样）

> 对应 `docs/02-feajs-开发计划.md` §M7 优先级 4 余项第一批（recorder「采样定时器」）；里程碑报告见
> [`docs/MILESTONE-M7.md`](../MILESTONE-M7.md) §1k；前序契约见
> [`docs/specs/M7-07-recorders-snapshot.md`](M7-07-recorders-snapshot.md)（recorder 字段/快照）与
> [`docs/specs/M6-5-save-restore.md`](M6-5-save-restore.md)（§4.8 由本片扩展）。
> clean-room：仅按既有 recorder/Envelope 语义增加相位计数，无新依赖、无 version 升级（仍在 `version = 1`
> 内向后兼容）、未参考/复制任何上游源码。
> **后续关联（M7-13）**：多节点/多自由度向量 recorder（`RecorderSpec::NodeSet`、`kind:"nodeSet"`）复用本片
> `every`/`stepsSinceRecord` 相位语义（每次到期采样追加 1 个时刻 + `width` 个扁平值）；Envelope 不支持向量规格。
> 详见 [`docs/specs/M7-13-vector-recorder.md`](M7-13-vector-recorder.md)。

## 1. 范围与目标

- 新增采样间隔选项 `every: k`（正整数，默认 1）：**每 k 个成功步采样一次**——创建后第 k、2k、3k…
  个成功步记录样本（Envelope 同步纳入极值/计数）。`every = 1` 与既有逐成功步行为/数值逐位一致。
- Rust：`Recorder` / `Envelope`（`RecorderSpec` 外层结构）增 `every: usize` 与 `steps_since_record: usize`；
  `Session::{add_recorder_with_every, add_envelope_recorder_with_every}`；既有 `add_recorder` /
  `add_envelope_recorder` / `Envelope::new` 保持默认 `every = 1` 兼容（不破坏既有测试与调用方）。
- JS：`m.recorder({ node, dof, response?, every? })`、`m.recorder({ element, field, component?, every? })`、
  `m.envelopeRecorder({ ...same..., every? })`；键白名单增 `every`；`Recorder` / `EnvelopeRecorder` 增
  `every` / `stepsSinceRecord` getter；d.ts 更新。
- M6.5 快照：`recorders[i]` / `envelopes[i]` 增 `every` 与 `stepsSinceRecord`（旧快照缺字段按 1/0 兼容；
  严格校验），中途快照续跑保持采样相位与连续运行逐字节一致。
- 不在本片范围：多 dof / 多点记录、文件 sink、快照压缩（仍为优先级 4 剩余项）。
  （多节点向量记录已于 M7-13 交付：见 `M7-13-vector-recorder.md`；**文件 sink 已于 M7-16 以 Node 入口 JS facade `sink` 选项交付**：见 [`M7-16-recorder-file-sink.md`](M7-16-recorder-file-sink.md)；快照压缩仍为可选后续。）

## 2. 语义（相位 / 计数 / 成功步）

### 2.1 相位计数

- 每条 `Recorder` / `Envelope` 独立维护 `steps_since_record`（初始 0）与 `every`（正整数，默认 1）。
- `record_step()` 在**每个成功步**（状态已 `commit`、`time` 已更新或回填后）调用一次：
  所有条目 `steps_since_record += 1`；当 `steps_since_record >= every` 时，该条目记录本次样本
  （`Recorder` 追加 `(time, value)`；`Envelope::update(time, value)`）并令 `steps_since_record = 0`。
- 因此采样发生在创建后第 `every`、`2·every`、`3·every`… 个成功步（相位 `[k-1, 2k-1, …]`，0-based）；
  第 `1..k-1`、`k+1..2k-1`… 个成功步不记录。
- 不变式：`0 <= steps_since_record < every`（每次归零或保持，`every >= 1`；`+= 1` 不会溢出）。

### 2.2 成功步 / 失败步 / `run(0)` / `clear`

- `record_step` 仅在成功步后调用（`run_static_with_into` / `run_displacement_control_into` /
  `run_arc_length_into` / `run_min_unbal_into` / `run_transient_integrator_into` 全部在 `?` 成功、
  `time` 写入之后调用）：**失败步（不收敛 / 奇异 / 非有限）不记录、不推进 `steps_since_record`**；
  失败后 `toJSON()` 与失败前逐字节一致（已有回滚路径）。
- `run(0)` / `a.run(0)`：循环体不执行，不调用 `record_step` → 不记录、相位不变、`toJSON()` 逐字节不变。
- `Recorder.clear()`（JS）/ `Envelope::clear()`（Rust/JS）：清空历史/包络极值并把采样相位归零，
  `every` 保持不变；后续成功步从新的相位 0 重新计数。`Envelope::clear()` 内部以 `with_every(spec, every)`
  重建（旧实现 `*self = Self::new(spec)` 会把 `every` 重置为 1，已修正）。
- 同步/异步：所有积分器路径（静力 `LoadControl`（`Linear` 与 7 种非线性算法）、`DisplacementControl`、
  `ArcLength`、`MinUnbalDispNorm`；时程 `Newmark`/`HHT`/`TRBDF2`/`GeneralizedAlpha`/`ExplicitDifference`）
  都经同一 `record_step()`，采样时刻自动一致。`run(1)` 循环与一次 `run(n)` 等价（无跨调用隐藏状态）。

### 2.3 Recorder / Envelope 行为

- `Recorder.times/values` 只含采样点（长度 = 样本数 = `length`）；`toCSV()` 表头 + 每采样点一行。
- `Envelope.count`（JS `length`）= 采样样本数；`max/min/absMax` 与首次达到时刻只来自采样点
  （并列保留首次、NaN 计 `count` 不参与极值等既有规则不变）。
- 成功步数 `< every`（或无样本）：`times`/`values` 为空；Envelope `count = 0` 且六个 getter 为 `NaN`。
- 多 recorder / envelope 同一模型上各自独立计数（不同 `every` 互不影响）。

## 3. API

### 3.1 Rust

```rust
/// 采样间隔上限（公开常量；u32::MAX 使 wasm32 / 原生 64 位一致、快照整数编码不溢出）
pub const MAX_RECORDER_EVERY: usize = u32::MAX as usize;

pub struct Recorder {
    pub spec: RecorderSpec,
    pub every: usize,
    pub steps_since_record: usize,
    pub times: Vec<f64>,
    pub values: Vec<f64>,
}
pub struct Envelope {
    pub spec: RecorderSpec,
    pub every: usize,
    pub steps_since_record: usize,
    /* count / max / max_time / min / min_time / abs_max / abs_max_time 不变 */
}

impl Envelope {
    pub fn new(spec: RecorderSpec) -> Self;                    // every = 1（兼容）
    pub fn with_every(spec: RecorderSpec, every: usize) -> Self;
    pub fn clear(&mut self);                                    // 保留 every，相位归零
}
impl Session {
    pub fn add_recorder(&mut self, spec: RecorderSpec) -> Result<usize, FeaError>;       // every = 1
    pub fn add_recorder_with_every(&mut self, spec: RecorderSpec, every: usize) -> Result<usize, FeaError>;
    pub fn add_envelope_recorder(&mut self, spec: RecorderSpec) -> Result<usize, FeaError>; // every = 1
    pub fn add_envelope_recorder_with_every(&mut self, spec: RecorderSpec, every: usize) -> Result<usize, FeaError>;
}
```

- `RecorderSpec` 枚举本身**不变**（既有 `Node` / `ElementAxial` / `Element` 字面量构造与测试保持兼容）；
  `every` 放在 `spec` 外层结构（`Recorder` / `Envelope`）。
- 创建校验：先校验规格（节点/元素/字段/分量；缺失 → `notFound`，其余 → `badArgs`），再校验
  `1 <= every <= MAX_RECORDER_EVERY`，否则 `badArgs`（消息含 `every` 与上限）；校验失败不追加条目。
- `Recorder.every` / `Recorder.steps_since_record` / `Envelope.every` / `Envelope.steps_since_record`
  为公开字段（Rust 面查询）；`lib.rs` 公开导出 `MAX_RECORDER_EVERY`。

### 3.2 JS / wasm / d.ts

- `m.recorder(opts)` / `m.envelopeRecorder(opts)`：顶层键白名单 `node/dof/response/element/field/component/every`
  （未知键仍 `badArgs`）；两种记录器共用 `parse_recorder_spec` → `(RecorderSpec, every)`。
- `every` 契约：
  - 缺省 / `null` / `undefined` → 1（与既有可选字段 `null` 视同缺省一致）；
  - 合法：`1..=4294967295` 的整数值（`4294967295 = MAX_RECORDER_EVERY`）；
  - `NaN` / `+Infinity` / `-Infinity` → `FeaError("nonFinite")`（消息含 `every`）；
  - `0`、负数、小数、字符串、布尔、对象、数组、`> 4294967295` → `FeaError("badArgs")`（消息含 `every`）；
  - 失败不追加记录器/包络（`toJSON()` 中列表长度不变）。
- 返回对象 getter：`Recorder.every`、`Recorder.stepsSinceRecord`、`EnvelopeRecorder.every`、
  `EnvelopeRecorder.stepsSinceRecord`（`usize → number`；`length` 语义 = 已记录样本数）。
- `Recorder.clear()` / `EnvelopeRecorder.clear()`：清空历史并把相位归零，`every` 不变。
- d.ts（`packages/fea.js/scripts/build.mjs` 模板 + release 重建）：

```ts
export type RecorderOptions =
  | { node: Node; dof: string | number; response?: "disp" | "vel" | "accel" | "reaction"; every?: number }
  | { element: ElementRef; field: ElementField; component?: number; every?: number };
export declare class Recorder {
  /* values / times / toCSV / clear / length 不变 */
  readonly every: number;
  readonly stepsSinceRecord: number;
}
export declare class EnvelopeRecorder {
  /* max/min/maxTime/minTime/absMax/absMaxTime/clear/length 不变 */
  readonly every: number;
  readonly stepsSinceRecord: number;
}
```

- 无新 wasm 导出类（仍 51 个）；错误消息/文档不写入 wasm 常量（体积控制）。

## 4. 快照（M6.5，`version = 1` 内向后兼容）

### 4.1 字段与顺序

- `recorders[i]` 对象字段顺序：`spec`, `every`, `stepsSinceRecord`, `times`, `values`。
- `envelopes[i]` 对象字段顺序：`spec`, `every`, `stepsSinceRecord`, `count`, `max`, `maxTime`, `min`,
  `minTime`, `absMax`, `absMaxTime`。
- 新快照总写出 `every`（当前值，默认 1）与 `stepsSinceRecord`（当前相位，`0 <= phase < every`）；因此
  新格式往返逐字节一致（JSON `toJSON()` 与二进制 `saveBinary()`；二进制 payload 为同一份紧凑 JSON）。

```jsonc
"recorders": [
  { "spec": { "kind": "node", "node": 2, "dof": 0, "response": "disp" },
    "every": 2, "stepsSinceRecord": 1, "times": [2, 4], "values": [0.1, 0.2] }
],
"envelopes": [
  { "spec": { "kind": "node", "node": 2, "dof": 0, "response": "disp" },
    "every": 2, "stepsSinceRecord": 1, "count": 2,
    "max": 0.2, "maxTime": 4, "min": 0.1, "minTime": 2, "absMax": 0.2, "absMaxTime": 4 }
]
```

### 4.2 旧快照兼容

- 旧 JSON / 旧二进制（`recorders`/`envelopes` 对象无 `every` 与 `stepsSinceRecord`）：
  `every` 缺省 1、`stepsSinceRecord` 缺省 0；恢复成功，重新 `toJSON()` 时补写 `every: 1`、
  `stepsSinceRecord: 0`（其余字段/历史逐字节不变）。
- 仅缺 `every`（旧字段集）且 `stepsSinceRecord` 缺省 0：`every = 1, phase = 0` 合法。
- 字段组合必须自洽：`stepsSinceRecord` 显式存在时须满足 `0 <= stepsSinceRecord < every`；
  只删 `every` 保留 `phase >= 1`（如 `phase: 1`）→ `every` 取缺省 1 后越界 → `badArgs`。

### 4.3 恢复校验（`fromJSON` / `fromJsonValue` / `fromBinary` / `loadBinary` 即失败）

| 字段 | 规则 | 失败 |
|---|---|---|
| 对象键白名单 | `recorders[i]`：`spec`/`every`/`stepsSinceRecord`/`times`/`values`；`envelopes[i]`：`spec`/`every`/`stepsSinceRecord`/`count`/`max`/`maxTime`/`min`/`minTime`/`absMax`/`absMaxTime`（未知键如 `pending` → `badArgs`，消息含路径与键名） | `badArgs` |
| `every`（可选） | 缺省 1；须为 `1..=MAX_RECORDER_EVERY` 的整数；`0` / `-1` / `1.5` / `"2"` / `"NaN"` / `null` / 布尔 / 数组 / 溢出 `> 4294967295` → `badArgs`（消息含路径 + `every`） | `badArgs` |
| `stepsSinceRecord`（可选） | 缺省 0；须为整数且 `0 <= phase < every`；负数 / `>= every` / 小数 / 字符串 / `null` / 布尔 → `badArgs`（消息含路径 + `stepsSinceRecord`） | `badArgs` |
| 其余 | `spec` / `times` / `values` / `count` / 包络极值自洽等 M7-07 校验不变 | `badArgs` |

- 同一份校验同时作用于 JSON 与二进制：二进制记录负载即紧凑 JSON，`from_binary` 解码后走同一
  `StateValue` 恢复函数（`recorder_from_state` / `envelope_from_state` → `recorder_timing_from_state`）。

### 4.4 中途快照续算相位

- 快照保存 `every` 与 `steps_since_record`；恢复后续跑从保存相位继续计数，因此**奇/偶中途快照**恢复
  续跑与连续运行的采样时刻/值、包络极值/计数、`toJSON()`、`toBinary()` 均逐字节一致。
- 测试覆盖 `every = 2/3` 在 `cut = 1..5`（奇/偶、有/无样本、相位 0/1/2）全部切点，Recorder 与
  Envelope 均验证（Rust/JS/示例）。

## 5. 测试与示例

- **Rust** `crates/feajs-api/tests/m7_recorder_sampling.rs`（**17 tests**）：
  1. `default_every_is_one_and_unchanged` — 默认 `every=1`、`add_recorder`/显式 every=1 逐位一致、Envelope 手算；
  2. `static_every_k_matches_filtered_every_one` — 静力 Newton 10 步：every=2/3/5/20 采样 == every=1 过滤
     （`to_bits` 逐位）、`every > 步数` 空样本/NaN、Envelope 手算；
  3. `transient_every_k_matches_filtered_every_one` — Newmark 12 步 every=2/3/4 过滤逐位 + Envelope 手算；
  4. `other_integrators_honor_every` — `DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` 6 步 every=2；
  5. `multiple_recorders_count_independently` — every=1/2/3 + envelope 2/3 各自相位；
  6. `run_zero_does_not_advance_phase` — `run(0)` 不推进/`toJSON()` 逐字节不变；
  7. `failed_step_does_not_advance_phase_or_record` — 弹性 Newton `max_iter=1` 失败回滚，相位/历史不变；
  8. `clear_resets_history_and_phase_keeps_every` — `Envelope::clear` 保留 every、相位归零；
  9. `envelope_every_k_manual_crosscheck_nonlinear` — 2D 纤维梁 Steel01 11 步手算对照（maxTime 为采样步）；
  10. `run_one_by_one_matches_run_n` — 7 步 `run(1)×N` vs `run(7)` JSON/二进制逐字节；
  11. `snapshot_roundtrip_and_resume_preserves_phase_json_binary` — 6 步连续、cut=1..5 奇/偶中途 JSON+二进制
     往返/字段/恢复续跑逐字节一致；
  12. `old_snapshots_without_timing_fields_are_compatible` — 旧 JSON/旧二进制缺字段 → 1/0 并重发逐字节；
  13. `malformed_timing_fields_are_rejected` — recorder/envelope × every 9 类 + phase 8 类 + 未知键全部
     `badArgs`（含路径/字段名）；合法 `phase=every-1` 接受；缺字段组合语义；
  14. `binary_timing_malformation_is_rejected` — 二进制 Session 记录 `every=0`、envelope `phase>=every` → `badArgs`；
  15. `every_validation_and_boundaries` — `add_*_with_every` 0/超上限 `badArgs`、失败不追加、上限接受并往返；
  16. `recorder_every_with_imposed_motion_model` — imposedMotion 模型 every=2 → `[2,4]` / `[0.02,0.04]`；
  17. `every_upper_bound_is_u32_max` — 上限常量值。
- **JS** `tests/js/m7_recorder_sampling.test.ts`（**13 tests**）：默认回归与 getter、静力 every=2/3/5/20 过滤与
  手算包络、Newmark 时程过滤、`DisplacementControl`/`ArcLength`/`MinUnbalDispNorm`、多 recorder + `run(0)`、
  失败步 + `clear`、`run(1)` vs `run(n)` + imposedMotion、快照往返/奇偶 cut 相位续算（JSON+binary）、
  旧快照默认、畸形 JSON 全矩阵、二进制 ASCII 补丁重签校验和（every=0 / phase>=every）→ `badArgs`、
  JS 选项矩阵（合法/`badArgs`/`nonFinite`/未知键/失败不改状态）、d.ts 声明。
- **示例** `examples/recorder_sampling.js`（**24/24 checks**）：2D 悬臂梁 10 步 every=2/3/20 + 单元分量
  every=2 + Envelope 手算；6 步连续 vs cut=1..5 JSON/二进制快照续跑；选项校验/快照畸形/旧快照。
- 既有 `m7_recorders.rs`/`m6_5_save_restore.rs`、`m7_recorders.test.ts`/`m6_5_save_restore.test.ts` **未改**且全过
  （新快照字段仅追加于对象内，旧断言不依赖对象精确键集）。

## 6. 实测数字（2026-12-22）

- `cargo test --workspace`：**592 passed / 0 failed / 2 ignored**（575 基线 + 17）；
  `cargo test -p feajs-api --test m7_recorder_sampling` 17/17；既有 `m7_recorders` 16、`m6_5_save_restore` 24、
  `l3_diagnostics` 7、`l3_envelope_export` 5 全过。
- `pnpm test`：**41 files / 326 tests passed**（40·313 基线 + `m7_recorder_sampling.test.ts` 13）。
- `node examples/*.js`：**39/39**（`recorder_sampling.js` 24/24 checks）。
- 采样点 == every=1 过滤：Rust `to_bits()` 逐位（静力/时程/DC/ArcLength/MinUnbal）、JS `Object.is` 逐位；
  every=2 5 样本（t=2,4,6,8,10）、every=3 3 样本（t=3,6,9）、every=20 空样本且 phase=10。
- Envelope 手算：线性/非线性（Steel01 纤维梁 11 步 every=3）与 JS/Rust manual 极值/首达时刻逐位一致。
- 快照相位：every=2/3 在 cut=1..5 的 `stepsSinceRecord` 逐一等于 `cut % every`；恢复续跑 `toJSON()`、
  `toBinary()` 与连续运行逐字节一致。
- 畸形：Rust JSON（2 条目 × (9+8+1) 变异）+ 2 类二进制变异、JS JSON（2 × 18 + 2）与 2 类二进制补丁全部 `badArgs`；
  旧快照（JSON/二进制缺字段）默认 1/0 并重发逐字节一致。
- wasm release：raw **1,390,912 B** / Node zlib gzip-9 **476,743 B**（较 M7-11 1,388,308 / 475,823
  +2,543 / +938 B；gzip 余量 **35,257 B ≈6.9%**；`check:budget` ✓）。

## 7. 限制与偏差

- 仅支持整数步数间隔（按成功步计数）；不提供按时间/按样本数上限/自动停止等功能（`every` 为固定正整数）。
- `every` 上限 `MAX_RECORDER_EVERY = u32::MAX`（4,294,967,295）：保证 wasm32/原生 64 位一致与快照整数编码
  不溢出；更高值按 `badArgs` 拒绝。
- 采样记录只发生在成功步（与既有语义一致）；失败步不推进相位/不记录；`run(0)` 不推进。
- `clear()` 语义：清历史 + 相位归零、`every` 保留（此前 `clear` 仅清历史；`every=1` 时行为不变）。
- 新快照总写出 `every`/`stepsSinceRecord`：旧快照兼容读取，但新快照不能反馈给旧版本二进制解析器
  （`version` 仍为 1，仅向前兼容方向保证）。
- JS `every: null` 按既有 `get_prop` 风格视同缺省（1）；快照中的显式 `null` 属畸形 → `badArgs`。
- 未改 `RecorderSpec` 枚举（避免破坏既有 Rust 字面量构造）；`every` 为 `Recorder`/`Envelope` 字段。
- 无新 golden、无新依赖、无 version 升级；未参考/复制上游源码（clean-room）。"

## 审查与修订（2026-12-22）

- 独立 codex 审查（基线 `5b78850`，`PRE/POST 5b78850 dirty=0`）：**通过 0 Blocker / 0 Major / 3 Minor / 3 Nit**；报告 `docs/reviews/codex-independent-review-M7-12-2026-12-22.md`。
- Minor 1：提交状态回填 `5b78850`（`README.md`、`docs/00` §3v/头部/进度、`docs/MILESTONE-M7.md`、`docs/02`）。
- Minor 2：`README.md` M7 里程碑索引更新为 M7-12 数字（Rust 592 / 41·326 / examples 39 / wasm 1,390,912 B / gzip 476,743 B）并从 backlog 移出「采样定时器」。
- Minor 3：`docs/specs/M7-07-recorders-snapshot.md` 的 `RecorderOptions`/JSON 示例同步 `every`/`stepsSinceRecord`，范围措辞更新。
- Nit 1：JS `parse_recorder_spec` 调整为先校验规格再解析 `every`（与 Rust 校验顺序一致；`{node, dof:"bogus", every:0}` → `dof` 错误；`every:NaN` 单独触发 `nonFinite`）。
- Nit 2：兼容性限制补充——`RecorderSpec`/`add_recorder`/`add_envelope_recorder`/`Envelope::new` 保持兼容；直接以结构体字面量构造 `Recorder`/`Envelope` 的 Rust 代码会因新增公开字段（`every`/`steps_since_record`）需显式填写。
- Nit 3：其余积分器/transient 失败步/`toCSV()`/`component + every`/`run(0)` 已由独立探针覆盖；正式测试后续可补。
