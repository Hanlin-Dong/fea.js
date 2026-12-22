# M7-07 · recorder 更多类型 + save/restore 打磨（快照保留 recorder / envelope 历史）

> 对应 `docs/02-feajs-开发计划.md` §M7 优先级 4（recorder 更多类型、save/restore 打磨）；里程碑报告见
> [`docs/MILESTONE-M7.md`](../MILESTONE-M7.md) §1f；前序快照契约见
> [`docs/specs/M6-5-save-restore.md`](M6-5-save-restore.md)（§4.8 由本片新增）。
> clean-room：记录器字段直接对应 `feajs-core::Element` trait 的响应方法；快照 schema 延续 M6.5 的
> `StateValue` / `(type_name, tag, payload)` 框架，无新依赖、无 version 升级（仍在 `version = 1` 内向后兼容）。
> **后续关联（M7-12）**：recorder / envelopeRecorder 选项新增采样间隔 `every`（默认 1），快照对象增
> `every` / `stepsSinceRecord`（旧快照缺字段按 1/0 兼容）；详见
> [`docs/specs/M7-12-recorder-sampling.md`](M7-12-recorder-sampling.md)。本文 §3.2 的键白名单已包含这两个字段。
> 提交 `46c2153`（初始实现）；独立审查结论 **不通过（0 Blocker / 1 Major / 6 Minor / 3 Nit）→ 审查修订完成**（本工作树修订：旧 `ElementAxial` 错误码兼容、envelope 时刻自洽校验、能力表/注释/文档与回归测试补强；待父代理提交）。
> **后续关联（M7-13）**：recorder 规格新增 `kind:"nodeSet"`（多节点 × 多 dof 向量：`{kind, nodes:[tag...], dofs:[0-based...], response}`），
> `values` 保持扁平且长度 = `times.len() * width`（`width = nodes.len()*dofs.len()`；标量 `width = 1` 等价旧等长校验）；
> Envelope 不支持 `nodeSet`（创建/快照恢复 → `badArgs`）。详见 [`docs/specs/M7-13-vector-recorder.md`](M7-13-vector-recorder.md)。

## 1. 范围与目标

本片两部分：

1. **Recorder 更多类型**
   - 单元记录器从「只能记 `axialForce`」泛化为 7 种字段 + `component` 分量：
     `axialForce` / `basicForce` / `basicDeformation` / `sectionForce` / `sectionDeformation` / `stress` / `strain`。
   - `Envelope`（`envelopeRecorder`）同步支持全部新字段/分量；`max/min/absMax/count` 与首次时刻语义不变。
   - 保留旧 `{ node, dof, response? }` 与 `{ element, field: "axialForce" }`（Rust `RecorderSpec::ElementAxial`）行为逐位不变。
2. **save/restore 打磨**
   - M6.5 的 JSON 与二进制快照保留并恢复 `recorders`（规格 + `times`/`values` 历史）与 `envelopes`
     （规格 + `count` / 六个极值/时刻）。
   - 兼容旧快照（缺 `recorders`/`envelopes` 字段按空列表）；恢复严格校验（键白名单、等长、规格合法性、
     包络自洽、缺失引用）→ `badArgs`；非有限样本用字符串标签编码。
   - 中断（快照恢复）后续跑与连续运行逐字节一致；`uniformExcitation` / 插件 / JS 自定义对象仍 `unimplemented`。

不在本片范围：多 dof / 多点记录、文件 sink、快照压缩、`uniformExcitation` 序列化、
记录器在求解失败步上的部分记录（仍只在成功步记录）。
（采样定时器 `every` 已于 M7-12 交付：见 `M7-12-recorder-sampling.md`；下面的 `RecorderOptions`/JSON 示例已同步纳入 `every` 默认值与 `stepsSinceRecord` 字段；多节点向量 recorder 已于 M7-13 交付：见 `M7-13-vector-recorder.md`；**文件 sink 已于 M7-16 以 Node 入口 JS facade `sink` 选项交付**：见 [`M7-16-recorder-file-sink.md`](M7-16-recorder-file-sink.md)；快照压缩仍为可选后续。）

## 2. Recorder 语义

### 2.1 规格

```rust
pub enum ElementField {
    AxialForce, BasicForce, BasicDeformation,
    SectionForce, SectionDeformation, Stress, Strain,
}
pub enum RecorderSpec {
    Node { node: Tag, dof: usize, response: NodeResponse },
    ElementAxial { element: Tag },                         // 兼容保留
    Element { element: Tag, field: ElementField, component: usize },
}
```

- `ElementField::as_str()` / `parse(name)` 使用 camelCase 字段名；`RecorderSpec` 与 `ElementField`
  由 `feajs-api`（`lib.rs`）公开导出，`feajs-wasm` 复用。
- 旧 `ElementAxial` 在采样/快照语义上等价于 `Element { field: AxialForce, component: 0 }`；**创建期校验保留旧路径**
  （调用 `Session::axial_force`，不支持轴向力元素 → `unimplemented`，见 §2.3），**快照中统一规范化**
  为 `{kind:"element", element, field:"axialForce", component:0}`（见 §3.3）。
- 节点记录器保持 `NodeResponse::{Disp, Vel, Accel, Reaction}`（`disp` 默认），不新增响应。

### 2.2 字段与 `Element` trait 响应

`component` 为 **0-based** 分量索引，默认 0；`axialForce` 为标量（`component` 只允许 0）。

| `field` | `Element` 方法 | 结果形态 | 常见单元 / 长度（按当前实现） |
|---|---|---|---|
| `axialForce` | `axial_force() -> Option<f64>` | 标量（内部包装为长度 1） | `Truss`(1)、`ElasticBeamColumn2D` / `ElasticBeamColumn3D`(1)、`DispBeamColumn2D` / `ForceBeamColumn2D`(1)；`ZeroLengthSection`/连续体/壳不实现 `axial_force()`（旧 `ElementAxial` → `unimplemented`，新显式 `field:"axialForce"` → `badArgs`） |
| `basicForce` | `basic_force() -> Option<Vec<f64>>` | 向量 | 2D 梁 `[N, M_i, M_j]` 长 3；3D 梁 12 维局部杆端力（长 12）；`ZeroLengthSection` `[N, M]`（长 2） |
| `basicDeformation` | `basic_deformation() -> Option<Vec<f64>>` | 向量 | 同上（`ZeroLengthSection` `[Δux, Δrz]` 长 2） |
| `sectionForce` | `section_force() -> Option<Vec<f64>>` | 向量 | `DispBeamColumn2D` / `ForceBeamColumn2D`：各积分点 `[N, M]` 展平（示例 3 点 → 6） |
| `sectionDeformation` | `section_deformation() -> Option<Vec<f64>>` | 向量 | 同上（各积分点 `[ε0, κ]` 展平） |
| `stress` | `stress() -> Option<Vec<f64>>` | 向量 | `FourNodeQuad` 12（4 GP×3）、`Tri31` 3（1 GP×3）、`ShellMITC4` 24（4 GP×6）、`SSPquad` 3（1 GP×3）、`Brick` 48（8 GP×6）、`SSPbrick` 6（1 GP×6）等 |
| `strain` | `strain() -> Option<Vec<f64>>` | 向量 | 同 `stress` 的对应应变展平 |

判定「单元是否支持某字段」完全以**当前单元实例**对 `Element` trait 方法的返回值为准
（`Some(v)` = 支持，长度为 `v.len()`；`None` = 不支持）；不维护静态能力表。当前能力矩阵（本片测试覆盖）：

| 单元 | 支持的单元字段 |
|---|---|
| `Truss` | `axialForce` |
| `ElasticBeamColumn2D` / `ElasticBeamColumn3D` | `axialForce`、`basicForce`、`basicDeformation` |
| `DispBeamColumn2D` / `ForceBeamColumn2D` | `axialForce`、`basicForce`、`basicDeformation`、`sectionForce`、`sectionDeformation` |
| `ZeroLengthSection` | `basicForce`、`basicDeformation`（`[N, M]` / `[Δux, Δrz]`，长 2；**无 `axialForce`**） |
| `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` / `ShellMITC4` | `stress`、`strain`（长度由积分点数决定） |

> 表按 `Element` trait 实际默认 `None` 的响应逐项核对：当前仅 `Truss` / 3 种梁实现 `axial_force()`，
> `ZeroLengthSection` 仅实现 `basic_force` / `basic_deformation`，连续体/壳仅实现 `stress` / `strain`。

### 2.3 创建期校验（Rust `validate_recorder_spec` / JS `parse_recorder_spec`）

- **节点记录器**：节点存在（缺失 → `notFound { kind:"node" }`）；`dof < ndf`（越界 → `badArgs`，
  消息含节点 tag/dof/ndf）。JS 侧 `dof` 支持 dof 名或 1-based 数字，保持 M3-04 行为。
- **单元记录器（新 `RecorderSpec::Element{field,component}` 路径）**：元素存在（缺失 → `notFound { kind:"element" }`）；
  字段响应必须为 `Some`（否则 `badArgs`，消息含 `element <tag> (<type>) does not support field "<field>"`）；
  `component < vals.len()`（否则 `badArgs`，消息含 `element <tag> field "<field>" component <n> out of range (length <len>)`）。
- **旧 `ElementAxial` 兼容路径**（Rust `RecorderSpec::ElementAxial`；JS `{element, field:"axialForce"}` 且 `component`
  缺省/`null`/`undefined`/0）：元素缺失仍 `notFound`；支持轴力的元素等价 `component 0`；**不支持轴向力的元素
  保持基线错误码 `unimplemented`**（消息 `element {tag} ({type}) has no axialForce`，与 `el.axialForce()` /
  `Session::axial_force` 一致），不走新字段的通用 `badArgs`。
- 校验失败时记录器**不追加**到 `Session`（`add_recorder` / `add_envelope_recorder` 先校验再 push）。
- JS 选项契约（`recorder(opts)` / `envelopeRecorder(opts)` 共用 `parse_recorder_spec`）：
  - 顶层键白名单 `node/dof/response/element/field/component/every`（`every` 为 M7-12 采样定时器，见
    [`M7-12-recorder-sampling.md`](M7-12-recorder-sampling.md)），未知键 → `badArgs`。
  - 必须且只能给 `node` 或 `element` 之一（都不给或都给、或错类型句柄 → `badArgs`）；`null`/`undefined` 属性
    由 `get_prop` 视同缺省（未给）。
  - 节点选项给非 `null`/`undefined` 的 `field`/`component` → `badArgs`（`field:null`/`component:null` 视同未给）；
    单元选项给非 `null`/`undefined` 的 `dof`/`response` → `badArgs`。
  - 单元 `field` 必填且为上述 7 个字符串之一；未知/非字符串 → `badArgs`（消息含支持名单）。
  - `component` 缺省/`null`/`undefined` → 0；必须为非负整数值且 ≤ `usize::MAX`：非数（字符串/布尔/对象）、
    `NaN`/`±Infinity`、负数、小数 → `badArgs`（消息含 `must be a non-negative integer`）。
  - `{ element, field:"axialForce" }`（`component` 缺省/`null`/`undefined`/0）在 wasm 侧仍构造旧 `ElementAxial`，
    不支持轴向力的元素按上一条报 `unimplemented`；显式 `component > 0` 或其它字段走新 `Element` 路径 → `badArgs`。
  - 节点 `response` 为 `null`/`undefined` 视同缺省 `"disp"`。

### 2.4 记录期策略（NaN 语义）

`record_step` 在成功步（commit 与 `time` 更新之后）对每个 recorder / envelope 取值，**不返回 `Result`**，
因此记录期不使步失败：

- 节点记录器：节点缺失时写 `NaN`（正常创建后不会发生，防御路径）。
- 单元记录器：元素缺失 / 字段响应 `None` / 响应长度短于 `component`（记录过程中长度变短）→ 写 **`NaN`** 并继续。
  创建时已保证的正常路径下取值与 `Element` 查询逐位一致。
- `Recorder`：`times` / `values` 同步追加（即使样本为 `NaN`）。
- `Envelope::update(t, v)`：`count += 1`；`v.is_nan()` 时直接返回（不参与任何极值比较）；
  否则严格大于/严格小于才更新 `max/min/absMax`（并列**保留首次**时刻）；`is_nan()` 检查保证
  首次有限样本正确初始化六个字段。空包络（`count==0`）或全 NaN 包络的 getter 保持 `NaN`。

### 2.5 JS / d.ts

`packages/fea.js/scripts/build.mjs` 生成 `index.d.ts`：

```ts
export type ElementField =
  | "axialForce" | "basicForce" | "basicDeformation"
  | "sectionForce" | "sectionDeformation" | "stress" | "strain";
export type RecorderOptions =
  | { node: Node; dof: string | number; response?: "disp" | "vel" | "accel" | "reaction"; every?: number }
  | { element: ElementRef; field: ElementField; component?: number; every?: number };
```

`Model.recorder(opts: RecorderOptions): Recorder` 与 `Model.envelopeRecorder(opts: RecorderOptions): EnvelopeRecorder`
复用该联合类型；wasm 无新增 JS 导出类（仍 51 个）。JS 说明/错误消息同步（`classes.rs`）。

## 3. 快照 schema（`version = 1` 内向后兼容）

### 3.1 位置与字段顺序

- JSON 顶层在 `arcLengthPrevDu` 之后追加 `"recorders": [...]`、`"envelopes": [...]`。
- 二进制快照的 `Session` 记录 payload 是同一份紧凑 JSON；因此二进制与 JSON 一一对应，
  帧格式/记录顺序/校验和不变（仍 `FEAJSNAP` + version 1 + 48 B 头 + `(type_name, tag, payload)` + FNV-1a-32）。
- 字段顺序固定（`recorders` 先、`envelopes` 后），保证往返逐字节一致；无新 `version`。

### 3.2 形态

```jsonc
"recorders": [
  { "spec": { "kind": "node", "node": 2, "dof": 0, "response": "disp" },
    "times": [1, 2, 3, 4], "values": [1.0, 2.0, 3.0, 4.0], "every": 1, "stepsSinceRecord": 0 },
  { "spec": { "kind": "element", "element": 1, "field": "axialForce", "component": 0 },
    "times": [1, 2], "values": [1.25, "NaN"] }
],
"envelopes": [
  { "spec": { "kind": "element", "element": 1, "field": "sectionForce", "component": 1 },
    "count": 4, "max": 3.0, "maxTime": 2.0, "min": -1.0, "minTime": 1.0,
    "absMax": 3.0, "absMaxTime": 2.0 }
]
```

- `recorders[i]` 键白名单：`spec` / `times` / `values`；M7-12 起增 `every` / `stepsSinceRecord`
  （缺省 1/0，见 [`M7-12-recorder-sampling.md`](M7-12-recorder-sampling.md) §4）。
- `envelopes[i]` 键白名单：`spec` / `count` / `max` / `maxTime` / `min` / `minTime` / `absMax` / `absMaxTime`；
  M7-12 起同样增 `every` / `stepsSinceRecord`。
- `spec` 按 `kind` 严格白名单：
  - `kind:"node"` → `{kind, node, dof, response}`（`response` ∈ `disp`/`vel`/`accel`/`reaction`）；
  - `kind:"element"` → `{kind, element, field, component}`（`field` ∈ 7 字段；`component` 非负整数）。
  - 不写出旧 `ElementAxial` 专用 `kind`；旧对象按上述 `element` 形态规范化。
- 空记录器（无样本）写出 `times: []`、`values: []`；空包络写出 `count: 0` + 六个 `"NaN"`。

### 3.3 旧 `ElementAxial` 规范化

编码时 `RecorderSpec::ElementAxial { element }` → `{kind:"element", element, field:"axialForce", component:0}`；
恢复时读为该形态的 `RecorderSpec::Element { element, field: AxialForce, component: 0 }`
（`times`/`values` 保留）。因此旧 Rust 调用方/JS `{ element, field:"axialForce" }` 创建的模型：
`toJSON()` 输出与规范新形态**逐字节相同**，恢复后 `spec` 为新 `Element` 变体（Rust `assert_eq!` 已覆盖）。

### 3.4 非有限值编码（NaN / ±Infinity）

`feajs-io` 的 JSON 编解码器拒绝非有限数字字面量，故记录器样本与包络极值/时刻采用显式标签：

| 值 | JSON 表示 |
|---|---|
| 有限 `f64` | JSON 数值（最短往返格式；整数值样例如 `1.0` 按 `f64` 最短文本输出） |
| `NaN` | 字符串 `"NaN"` |
| `+∞` | 字符串 `"Infinity"` |
| `-∞` | 字符串 `"-Infinity"` |

- `times` 数组必须全部有限；编码端遇非有限 time → `FeaError::NonFinite`（防御，正常步 `time` 有限）。
- 恢复端：JSON 数值必须有限（非有限数字字面量本就无法解析；防御层 → `NonFinite`）；
  整数 JSON 值按 `f64` 接受；字符串只接受上述三种标签，其他字符串 → `badArgs`（消息含路径与
  `unknown non-finite tag`）；其他类型（布尔/数组/对象/`null`）→ `badArgs`（`must be a number`）。
- **语义区分**：
  - **recorder 样本 `values`** 可编码 `"Infinity"` / `"-Infinity"`，往返保持（`±∞` 样本可出现在记录历史中）；
  - **envelope 六字段**（`max/maxTime/min/minTime/absMax/absMaxTime`）只允许「全 `NaN`（`count == 0`）」、
    「全 `NaN`（`count > 0`，所有样本 NaN）」或「全有限」；`count > 0` 的 `±Infinity`（无论极值还是时刻）
    由 `check_envelope_fields` 拒绝 → `badArgs`（`envelope extremes/times must be all finite or all NaN`）。

### 3.5 恢复校验（`fromJSON` / `fromJsonValue` / `fromBinary` / `loadBinary` 阶段）

所有失败统一为 `FeaError::badArgs`（`times`/`values` 数值层非有限防御路径为 `NonFinite`），消息带路径
`recorders[i]` / `recorders[i].spec` / `recorders[i].values[k]` / `envelopes[i]` / `envelopes[i].spec`：

| 检查 | 规则 |
|---|---|
| 顶层类型 | `recorders` / `envelopes` 必须是数组（其他 → `badArgs`）；旧快照**缺失** → 空列表 |
| 对象键白名单 | 见 §3.2；多键/缺必需键（`req_*`）→ `badArgs` |
| `spec.kind` | 仅 `"node"` / `"element"`（未知 → `unknown spec kind`） |
| `spec` 字段 | 节点：`response` 四值之一、`node` 存在、`dof < ndf`；单元：`field` 七值之一、`element` 存在、字段受支持、`component < 当前响应长度`（复用 `Session::validate_recorder_spec`） |
| 缺失引用 | 恢复时重新映射为 `badArgs`（`recorders[i].spec: node/element <tag> not found`），不抛 `NotFound` |
| `times`/`values` | 均为数组、等长（不等 → `times has N entries, values has M (must be equal)`）；`times` 每项为数值（JSON 整数/有限浮点） |
| `values` 每项 | 数值或三种非有限标签（见 §3.4） |
| `count` | 非负整数（布尔/负/小数/字符串 → `badArgs`） |
| 包络自洽 | `count==0`：六个极值/时刻必须全为 `NaN`（`empty envelope ... must have NaN ...`）；`count>0`：全 `NaN`（所有样本 NaN）或全部有限且 `max >= min`、`absMax == max || absMax == min`、`|absMax| == max(|max|,|min|)`，且时刻自洽（`Envelope::update` 并列保留首次）：`max == min` → `maxTime == minTime`；`absMax == max` → `absMaxTime == maxTime`；`absMax == min` → `absMaxTime == minTime`；混合有限/NaN、`±Infinity` 或违反任一不等式/时刻关系 → `badArgs` |
| 顺序/重复 | 保持原顺序；不要求 `times` 单调（`clear` 后可重新开始、手工构造样本亦可），不强行去重 |

### 3.6 旧快照兼容与序列化拒绝

- **旧 JSON**：缺少 `recorders`/`envelopes` → 加载成功，两列表为空；再次 `toJSON()` 输出
  `"recorders": []`、`"envelopes": []`（位于 `arcLengthPrevDu` 后），与删除两字段前的**新格式空列表快照**逐字节一致。
- **旧二进制**：`Session` 记录 payload 中缺少两字段 → 加载成功，空列表；`to_json_string()` 与新格式一致。
- **保留拒绝**：`uniformExcitation` 非空 → `unimplemented`（`cannot serialize session with N uniformExcitation pattern(s) ...`）；
  插件（原生 dylib / WASM）与 JS class 自定义材料/单元、自定义 `impl` 对象仍由各自 `snapshot()` 默认
  返回 `unimplemented`；跨版本仍仅 `version = 1`。
- **恢复后续跑**：`fromJSON`/`fromBinary` 恢复的 `recorders`/`envelopes` 继续挂载，后续成功步追加到同一历史；
  示例与测试验证「中断 2 步快照 → 恢复 → 续 2 步」与连续 4 步的 `toJSON()` / `toBinary()` 逐字节一致。

## 4. 测试与示例

- **Rust**：`crates/feajs-api/tests/m7_recorders.rs` **16 tests**：
  1. `legacy_axial_spec_and_canonicalization` — 旧 `ElementAxial` 与 `{ element, field:"axialForce" }` 等价、规范化；
  2. `beam_fields_match_element_queries` — 弹性梁 `axialForce` / `basicForce[0..3]` / `basicDeformation[0..3]` 与查询逐位一致；
  3. `stress_and_strain_fields_match_element_queries` — quad(12)/tri31(3)/shell(24) 全分量与 `element_stress/strain` 一致；
  4. `unsupported_fields_and_component_overflow_are_rejected_at_creation` — Truss/梁/quad 不支持字段、`component` 越界（含 1/3/6/12/24）、缺失元素 `notFound`、失败后不追加；
  5. `envelope_tracks_new_fields_and_nan_policy` — `sectionForce[4]` 包络与历史独立重算一致、直接 `Envelope::update` NaN 计数/并列保留首次；
  6. `snapshot_preserves_history_and_resume_matches_continuous` — 7 recorder + 2 envelope：JSON/二进制往返逐字节、规格/历史/包络恢复、legacy 规范化、恢复续 2 步 == 连续 4 步（JSON/binary 逐字节、`times=[1,2,3,4]`）；
  7. `snapshot_nan_infinity_values_and_envelopes_roundtrip` — `[1.25, NaN, -0.5, +∞, -∞]` + 有限/全 NaN/空三包络：JSON 合法且含字符串标签、JSON/二进制往返逐字节、getter NaN/±∞ 保持、恢复后续步追加有限样本；
  8. `malformed_recorder_and_envelope_snapshots_are_rejected` — **28** 条 JSON 变异全部 `badArgs`（含路径/关键词断言）；
  9. `binary_recorder_malformation_is_rejected` — 二进制 `Session` 记录中 `values.pop()` 等长破坏 → `badArgs`（`recorders[0]`、`times`/`values`）；
  10. `old_snapshots_without_recorder_fields_are_compatible` — 旧 JSON/旧二进制删除两字段 → 空列表、重发逐字节一致；
  11. `legacy_axial_unsupported_elements_keep_unimplemented` — `FourNodeQuad` / `ZeroLengthSection` 旧 `ElementAxial`（recorder + envelopeRecorder）→ `unimplemented` 且消息逐字一致（与 `Session::axial_force` 同）；新显式 `Element{AxialForce,0}` → `badArgs`；`ZeroLengthSection` `basicForce`/`basicDeformation` 长 2；
  12. `force_beam_fields_match_element_queries` — `ForceBeamColumn2D`（Legendre 3）`basic/basicDeformation/section/sectionDeformation` 长度 3/3/6/6 与查询逐位一致、包络与历史一致、快照往返；
  13. `shrinking_response_at_record_time_writes_nan` — 自定义 `Element` 记录期 `basic_force` 由 3 维缩成 1 维 → component 2 写 `NaN`、component 0 记 4.0、包络 `count=1` 全 NaN；含该自定义元素模型 `toJSON()` 仍 `unimplemented`（M6.5 拒绝语义不变）；
  14. `restore_then_add_recorder_and_envelope_appends` — JSON/二进制恢复后新增 recorder/envelope 索引为 1，续 1 步后旧 recorder `times=[1,2,3]`、新 recorder `[3]`、旧/新 envelope `count 3/1`，扩展快照再往返；
  15. `non_monotonic_times_roundtrip_stable` — `times=[2,1,0.5,3]` 保持原顺序、JSON/二进制往返、后续步追加末尾（允许重复 `1`）；
  16. `envelope_time_consistency_and_infinity_are_rejected` — 7 类时刻/±Inf 变异（`maxTime=99`、`absMaxTime=77`、`absMax==min`、`max==min`、包络极值/时刻 `±Infinity`）全部 `badArgs`，合法并列首次包络接受且往返稳定。
  既有 `m6_5_save_restore.rs` **24 tests** 保持通过（原 recorder/envelope `unimplemented` 断言更新为新行为，`uniformExcitation`/自定义仍拒绝）。
- **JS**：`tests/js/m7_recorders.test.ts` **15 tests**：
  `beam axialForce / basicForce / basicDeformation match ElementRef queries`、`dispBeam sectionForce / sectionDeformation components match ElementRef`、
  `stress / strain fields match ElementRef on quad, tri31, shell`、`option contract: unknown field/key, unsupported field, invalid component, overflow`（12 组坏选项 + 8 类非法 `component` + 越界/不支持字段；消息含 `element 1`/字段/length）、
  `envelopeRecorder tracks new element fields and NaN getters on empty`、`toJSON/fromJSON and saveBinary/loadBinary preserve history and resume identical`、
  `NaN/Infinity recorder values and NaN envelopes restores on JS side`、`malformed recorder/envelope snapshots rejected as FeaError(badArgs)`（**26** 条变异）、
  `old JSON snapshots without recorders/envelopes load as empty and re-emit arrays`；
  新增回归：`legacy axialForce keeps unimplemented on elements without axialForce`（`FeaError.code === "unimplemented"` + 消息逐字，quad/ZeroLengthSection）、
  `component null and node option null are treated as absent`（元素 `component:null`→0；节点 `component:null`/`field:null`/`response:null` 视同未给；非 null 仍 `badArgs`）、
  `forceBeam basic/basicDeformation/section/sectionDeformation match ElementRef`、`envelope time self-consistency and Infinity rejection`（7 类变异 + 合法并列首次往返）、
  `non-monotonic times roundtrip stable and append at end`、`restored model can add new recorder/envelope and append history`（`element(tag)` 句柄）。
  既有 `tests/js/m6_5_save_restore.test.ts` **9 tests** 更新后保持通过。
- **示例**：`examples/recorders_snapshot.js`（**35/35 checks**）：
  - 场景 1：2D 弹性悬臂梁 `ElasticBeamColumn2D`（6 recorder：节点 disp/reaction、`axialForce`、`basicForce[1]`、`basicForce[2]`、`basicDeformation[2]`；2 envelope：disp、`basicForce[2]`）——
    连续 4 步 vs 第 2 步 `toJSON()`/`saveBinary()` 快照恢复续 2 步，`toJSON()`/`toBinary()` 与记录历史逐字节一致；
    字段值与 `ElementRef` 查询一致；包络与 recorder 历史一致（`disp envelope max=6.3000e-1 min=1.5750e-1`）。
  - 场景 2：2D `FourNodeQuad` PlaneStress（3 recorder：`stress[0]`、`stress[5]`、`strain[3]`；1 envelope：`stress[0]`）——同中断续跑对照；
    `stress[0]=1.143929e+0`、`stress[5]=2.724187e+0`、`strain[3]=8.618901e-4`。
- **实测数字**（2026-12-22）：
  - 字段一致性：Rust `==` 逐位、JS `===` 同值；示例 35/35 checks。
  - 错误：不支持字段 → `badArgs` 且含 `element 1` + 字段 + `does not support field`；越界 → `badArgs` 含 `component N` / `length L`；`component` 非数/非有限/负数/小数/字符串/布尔/对象 → `badArgs`；缺失元素 → `notFound`；旧 `ElementAxial` 对 `FourNodeQuad`/`ZeroLengthSection` → `unimplemented`（`element 1 (<type>) has no axialForce`）。
  - 快照：7 recorder + 2 envelope 模型 2 步快照 → 恢复 → 续 2 步，`rj.to_json_string() == rb.to_json_string() == cont.to_json_string()` 且 `to_binary()` 逐字节；`times=[1,2,3,4]`。
  - NaN/±Inf：`recorders[0].values = [1.25,"NaN",-0.5,"Infinity","-Infinity"]`；有限包络 `count=3`（`max=3.0@2.0`, `min=-3.0@1.0`, `absMax=-3.0@1.0`）、全 NaN 包络 `count=2`、空包络 `count=0`；JSON/二进制往返逐字节；JS 侧同样通过。
  - 畸形：Rust 28 JSON 变异 + 1 二进制变异、JS 26 变异全部 `badArgs`；另新增 envelope 时刻自洽/±Infinity 回归 7 条（Rust/JS）全部 `badArgs`；记录期响应变短写 NaN、恢复后新增 recorder/envelope、非单调 `times` 往返均由正式测试固化。
  - 全量验证：见 §6 与 `docs/MILESTONE-M7.md` §1f/§4（实测：`cargo test --workspace` 483 passed / 0 failed / 2 ignored；`pnpm test` 36 files / 261 tests；examples 34/34；wasm raw 1,316,507 B / gzip-9 452,994 B，余量 59,006 B ≈11.5%）。

## 5. 限制与明确不支持

- 仅支持单节点单 dof / 单元素单分量标量记录；不支持一次记录多 dof 向量、跨节点集合、文件/流式 sink。
  采样降频/定时器已由 M7-12 提供（`every`，见 [`M7-12-recorder-sampling.md`](M7-12-recorder-sampling.md)）。
- 单元字段/分量在**创建时**按当前响应校验；若之后元素响应缩短，记录期写 `NaN` 而不报错（不改变步语义）。
- 记录仍只发生在**成功步**（`commit` 与 `time` 更新之后）；失败回滚步不计入 `times`/`values`/`count`。
- `times` 不要求单调递增（兼容 `clear()` 后重新记录与手工构造快照）；不做时间重复/顺序校验。
- 快照仍不保存分析配置（算法/积分器/`dt`/步长）；`uniformExcitation`、插件、JS 自定义对象仍 `unimplemented`。
- 快照 schema 仍在 `version = 1` 内扩展（旧快照缺字段按空列表），未做跨版本迁移；未实现快照压缩/增量快照。
- 包络恢复校验比「最少校验」更严格（要求 `|absMax|=max(|max|,|min|)`、`max>=min` 与时刻自洽关系）；手工构造的畸形但不自洽包络会被拒绝；并列保留首次规则由 `Envelope::update` 保证，恢复端仅校验上述必要时刻关系（不重排/不校验样本顺序）。
- `stress`/`strain` 的展平顺序由各单元既有 `Element::stress()/strain()` 定义（2D GP `[σ11,σ22,σ12]`、3D `[σ11,σ22,σ33,σ12,σ23,σ31]`、`ShellMITC4` 4 GP×6 `[N11,N22,N12,M11,M22,M12]` / `[ε11,ε22,γ12,κ11,κ22,κ12]`）；本片不重排、不重定义。

## 6. 偏差与说明

- **`ElementAxial` 保留但快照规范化**：Rust 旧枚举变体保留以兼容既有测试/调用，`toJSON()` 不再写出其专属形态；
  恢复后为 `RecorderSpec::Element { field: AxialForce, component: 0 }`。旧测试只使用行为/查询，不依赖恢复后的 Rust 枚举变体名。
  错误码区分：旧 `ElementAxial` / JS `{element, field:"axialForce"}`（`component` 缺省/`null`/`undefined`/0）在不支持轴向力的元素上
  保持旧 `unimplemented`（消息 `element {tag} ({type}) has no axialForce`），仅新显式 `Element` 字段路径统一 `badArgs`。
- **`component` 非法值统一 `badArgs`**：非有限 `component`（`NaN`/`Infinity`）按「非负整数」契约报 `badArgs`，不报 `nonFinite`；
  `null`/`undefined` 视为缺省 0；节点选项 `component:null`/`field:null`/`response:null` 按 `get_prop` 视同未给（非 `null` 值仍拒绝）。
- **非有限样本编码为字符串标签而非 `null`**：recorder 样本的 `NaN` 与 `±Infinity` 均可往返；envelope 极值/时刻只允许全 `NaN` 或全有限，
  `count>0` 的 `±Infinity` 被 `badArgs` 拒绝；`null` 留作非法类型（`badArgs`）。
- **包络恢复校验强于任务书「至少长度/有限性/索引校验」**：按 `count` 与六极值/时刻自洽校验（`max>=min`、`absMax∈{max,min}`、
  `|absMax|=max(|max|,|min|)`，以及 `max==min→maxTime==minTime`、`absMax==max→absMaxTime==maxTime`、`absMax==min→absMaxTime==minTime`），
  避免恢复出 `max<min`/错误 `absMax`/矛盾时刻的不可信包络；合法包络（含全部样本 NaN、并列首次）均接受。
- **缺失引用在恢复时报 `badArgs` 而非 `notFound`**：快照整体视为畸形；消息保留 `node/element <tag> not found` 语义便于定位。
- **`times` 非有限在编码端防御性报 `NonFinite`**；恢复端 `times` 中出现字符串/非数值统一 `badArgs`（不解析 `"NaN"` 标签）。
- **无新 golden、无新依赖、无 version 升级**；wasm raw **1,316,507 B** / gzip-9 **452,994 B**（较初始 M7-07 1,315,954 / 452,940 +553 / +54 B，较 M7-06 1,301,234 / 447,584 +15,273 / +5,410 B；gzip 余量 **59,006 B ≈11.5%**）。
- 状态：初始提交 `46c2153`；独立审查结论 **不通过（0 Blocker / 1 Major / 6 Minor / 3 Nit）→ 审查修订完成**；本修订工作树待父代理提交。
