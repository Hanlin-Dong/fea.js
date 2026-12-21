# M6.5 · save / restore（模型 JSON + 二进制快照）

> 状态：**完成**（2026-12-21）—— 父代理验收后提交（工作树改动，未 `git add/commit`）。
> 代码归属：`feajs-core`（`StateValue` + trait 默认 `snapshot/restore_state`）· `feajs-materials`（材料/截面状态）·
> `feajs-elements`（12 单元状态）· `feajs-io`（自写 JSON 编解码 + 二进制帧）· `feajs-api::model_io`（registry 路由与 `Session` API）·
> `feajs-wasm`（`Model.toJSON/fromJSON/saveBinary/loadBinary/node/element`）· `packages/fea.js`（facade + d.ts）。

## 1. 目标与非目标

**目标**

1. `m.toJSON()` → 可读、可 diff、字段顺序确定的 JSON 字符串；`Model.fromJSON(json)`（字符串或普通对象）重建**完整模型与状态**（committed + trial），恢复后可继续 `analysis(...).run(...)`，与连续运行结果一致（目标 ≤1e-12，实测 0）。
2. `m.saveBinary()` → `Uint8Array` 二进制快照；`Model.loadBinary(bytes)` 重建。格式：魔数 + 版本 + 头 + **逐对象记录 `(type_name, tag, state_bytes)`** + 校验和（FNV-1a-32 自写，零新依赖），全部 little-endian；读取时按 `type_name` 路由到内置类型表/构造器，未知 `type_name` → `badArgs` 并列出支持名单。
3. Rust 侧原生 API：`Session::to_json_string()/from_json_str()`、`to_json_value()/from_json_value()`、`to_binary()/from_binary()`、文件便捷 `save_binary(path)/load_binary(path)`（浏览器只用 bytes API）。
4. 状态完整、**不允许静默丢失**：未覆盖 `snapshot` 的自定义/插件/JS class 对象在快照时返回 `FeaError::unimplemented("cannot serialize …")`，消息含 `type_name`；`recorders` / `envelopeRecorder` / `uniformExcitation` 非空同样明确报错。
5. 恢复后的模型提供 `m.node(tag)` / `m.element(tag)` 取回句柄（原运行时句柄不随快照保存；缺失 → `notFound`）。

**非目标**

- 不保存求解器/分析配置（`analysis("static"|"transient", …)` 的 solver/algorithm/integrator/步长/dt）：它们在 JS 脚本层，恢复后重新 `analysis(...)` 再 `run`。
- 不保存插件/JS class 材料/单元/截面的内部状态（无状态字节协议；跨进程需用户先重新注册同名材料）。
- 不保存 `recorders` / `envelopes` / `uniformExcitations`（明确报错）。
- 跨版本兼容仅 `version = 1`（JSON 与二进制都是）。
- 不提供数据库/增量日志；这是「当前状态快照」，不是「操作重放」。

## 2. JSON schema（`version = 1`）

顶层对象（字段顺序固定，无多余空白；数字最短往返十进制，拒绝 NaN/Infinity）：

```json
{
  "version": 1,
  "ndm": 2,
  "ndf": 3,
  "time": 0.5,
  "nextElemTag": 2,
  "stamp": 14,
  "nodes": [
    {
      "tag": 1, "coords": [0.0, 0.0], "mass": [0.0, 0.0, 0.0],
      "fixed": [true, true, true],
      "disp": [0.0, 0.0, 0.0], "dispCommit": [0.0, 0.0, 0.0], "reaction": [3.5, -80.0, 0.0],
      "vel": [0.0, 0.0, 0.0], "velCommit": [0.0, 0.0, 0.0],
      "accel": [0.0, 0.0, 0.0], "accelCommit": [0.0, 0.0, 0.0]
    }
  ],
  "elements": [
    {
      "type": "Truss", "tag": 1, "i": 1, "j": 2,
      "A": 1.0, "rho": 0.0, "consistent": false,
      "material": { "type": "Elastic", "E": 100.0, "state": { "trialStrain": 0.0, "commitStrain": 0.0 } },
      "state": { "axial": 0.0, "elongation": 0.0, "length": 1.0, "dir": [1.0, 0.0, 0.0], "cAxial": 0.0, "cElongation": 0.0 }
    }
  ],
  "diaphragms": [{ "axis": 2, "master": 5, "slaves": [2, 3] }],
  "patterns": [
    {
      "loadFactor": 1.0,
      "series": { "type": "Linear", "factor": 1.0 },
      "loads": [{ "node": 2, "values": [1.0, 0.0, 0.0] }],
      "frozen": null
    }
  ],
  "rayleigh": { "alphaM": 0.0, "betaK": 0.0, "betaKinit": 0.0, "betaKcomm": 0.0 },
  "rayleighK0": null,
  "rayleighKc": null,
  "trbdf2": { "valid": false, "parity": 0, "dt": 0.0, "prevU": [], "prevV": [] }
}
```

约定：

- **确定性排序**：`nodes` 按 tag 升序；`elements` 按 tag 升序；`diaphragms` 按添加顺序；`patterns` 按添加顺序；每对象字段顺序由 `feajs-api::model_io` 固定。`Model.fromJSON(m.toJSON()).toJSON() === m.toJSON()` 逐字节成立（空模型、单节点、pushover 中断、Newmark、TRBDF2、M4 线性均实测）。
- **单位与含义**：`mass/fixed/disp/reaction/vel/accel` 长度 = `ndf`；`coords` 长度 = `ndm`。`disp`/`vel`/`accel` 与 `*Commit` 分别是 trial / committed 状态；`reaction` 保留最近一次求解写入值（继续求解会被重算覆盖）。
- **`rayleighK0` / `rayleighKc`**：`null` 或稀疏三元组数组 `[[row, col, value], …]`（Rayleigh `betaKinit`/`betaKcomm` 的切线缓存，跨 `run(1)` 调用保持）。恢复后继续时程与连续路径一致。
- **`trbdf2`**：`{valid, parity(0|1), dt, prevU, prevV}`（TRBDF2 的奇偶与上两步历史；`valid=false` 表示尚未开始/被非 TRBDF2 步打断）。
- **`patterns[i]`**：`PlainPattern`；`eleLoad` 已在添加时折算成等价节点荷载并入 `loads`（因此 `loads` 含节点荷载与 `eleLoad` 的全部条目，顺序为添加顺序）；`frozen: null | number` 保存 `loadConst()` 冻结的荷载因子。`series` 支持 `Linear` `Constant` `Path`(dt/values/factor/startTime/useLast) `Trig`(tStart/tEnd/period/factor/shift/zeroShift)。
- **`elements[i]`**：`type` = 内置单元 `type_name`（见 §4）；参数键 + 子对象（`material`/`materials`/`section`/`sections`）+ `state`（trial 与 `c*` committed 字段）。
- **错误**：JSON 语法/截断/非有限数/尾随字符 → `io`；`version` 非 1、未知 `type`、缺必需字段/长度不符/类型不符/重复 tag/记录与负载 `type`/`tag` 不一致/节点引用缺失 → `badArgs`（节点缺失在元素/荷载引用处可为 `notFound`）；无法序列化对象 → `unimplemented`。

## 3. 二进制快照格式（`version = 1`）

全部 little-endian（LE）；`state_bytes` = 该对象状态对象的**紧凑 JSON UTF-8**（复用自写 JSON 序列化；记录负载不是自描述二进制布局，但帧本身是二进制）。

```text
头（48 B）:
  0  .. 8   magic           8 B  = "FEAJSNAP" (ASCII)
  8  .. 12  version         u32  = 1
  12 .. 16  flags           u32  = 0（保留；非 0 → badArgs）
  16 .. 20  ndm             u32
  20 .. 24  ndf             u32
  24 .. 32  time            f64
  32 .. 36  next_elem_tag   i32
  36 .. 44  stamp           u64
  44 .. 48  record_count    u32
记录 × record_count:
  type_len     u16
  type_name    [u8; type_len]  UTF-8（1..=65535 字节）
  tag          i32
  payload_len  u32
  payload      [u8; payload_len]  （紧凑 JSON UTF-8，对象状态）
尾部:
  checksum     u32 = FNV-1a-32(头 48 B + 全部记录字节)
```

FNV-1a-32：offset basis `0x811c9dc5`、prime `0x01000193`、逐字节 `h ^= b; h = h.wrapping_mul(prime)`（JS 侧用 `Math.imul`）。

**记录顺序**：`Node`（tag 升序）→ 各内置单元（`type_name` = `Element::type_name()`，tag 升序）→ `Diaphragm`（tag = 序号）→ `PlainPattern`（tag = 序号）→ `Session`（tag = 0，负载含 `rayleigh`/`rayleighK0`/`rayleighKc`/`trbdf2`）。

**读取校验顺序**（任何失败都是 `FeaError`，不 panic）：

| 条件 | 错误码 | 消息要点 |
|---|---|---|
| 长度 < 52 B 或任意字段/负载/记录截断 | `io` | `binary snapshot: truncated … at offset N` |
| 魔数 != `FEAJSNAP` | `badArgs` | `binary snapshot: bad magic …` |
| `version` != 1 | `badArgs` | `binary snapshot: unsupported version 9 (supported: 1)` |
| `flags` != 0 | `badArgs` | `… flags …` |
| 校验和不匹配（先于记录解析校验） | `io` | `binary snapshot: checksum mismatch …` |
| 记录计数与实际不符 / 尾随字节 | `io`/`badArgs` | 记录截断或 `record_count`/末尾多余字节 |
| 负载不是合法 JSON 或含非有限数 | `io` | `binary snapshot: record …` |
| 未知 `type_name`（不在 `Node`/12 单元/`Diaphragm`/`PlainPattern`/`Session`） | `badArgs` | `unknown type_name "Xruss" … (supported: …)` |
| 缺 `Session` 记录 / 重复 `Session` / `Session.tag != 0` | `badArgs` | 明确消息 |
| 重复节点/单元 tag、payload `type`/`tag` 与记录头不一致、`Diaphragm`/`PlainPattern` tag != 序号 | `badArgs` | 明确消息 |
| 元素引用不存在的节点 / 荷载引用不存在节点 | `notFound` | `kind: "node"`, `tag` |

编码端校验：`version` 非 1 → `badArgs`；`time` 非有限 → `nonFinite`；记录数超 `u32`、`type_name` 空或超 65535、负载超 `u32` → `badArgs`。

**实测规模（`examples/save_restore_pushover.js`，步 5，DispBeamColumn2D 5 积分点 × 14 纤维）**：JSON 101,811 字符 ↔ 二进制 47,647 B（≈ 0.468×）；两者状态逐位等价（`Model.loadBinary(bin).toJSON() === json`，`Model.fromJSON(json).saveBinary() === bin` 逐字节）。

## 4. 对象支持矩阵与状态字段清单（`version = 1`）

### 4.1 节点（`Node`）

`tag`, `coords`, `mass`, `fixed`, `disp`, `dispCommit`, `reaction`, `vel`, `velCommit`, `accel`, `accelCommit`（全部字段）。

### 4.2 单轴材料（6 种，参数 + committed/trial 完整字段）

| `type` | 参数（JSON 键） | `state` 字段 |
|---|---|---|
| `Elastic` | `E` | `trialStrain`, `commitStrain` |
| `ElasticPP` | `E`, `epsyP`, `epsyN`, `eps0` | `commit`/`trial` 各 `{strain, stress, tangent, ep}` |
| `Steel01` | `Fy`, `E`, `b` | `commit`/`trial` 各 `{strain, stress, tangent, ep, alpha}` |
| `Steel02` | `Fy`, `E`, `b`, `R0`, `cR1`, `cR2` | `commit`/`trial` 各 `{strain, stress, tangent, epsR, sigR, dir, r, eps0, sig0, epsMax, epsMin}` |
| `Concrete01` | `fpc`, `epsc0`, `fpcu`, `epsU` | `commit`/`trial` 各 `{strain, stress, tangent, minStrain, unloadSlope, endStrain}` |
| `Concrete02` | `fpc`, `epsc0`, `fpcu`, `epsU`, `lambda`, `ft`, `Ets` | `commit`/`trial` 各 `{strain, stress, tangent, epsC, sigC, epsP, eSec, e2, epsK, zoneT, tEps, tSig, dead}` |

另：`JsUniaxialMaterial`（`registerUniaxialMaterial` / WASM 插件 / 原生插件材料）→ `snapshot` 默认返回 `Unimplemented("cannot serialize … JsUniaxialMaterial …")`（消息含 `type_name`）。

### 4.3 连续体材料与截面

| 对象 | 参数 / 字段 | 状态 |
|---|---|---|
| `ElasticIsotropic`（ND 材料） | `type`, `E`, `nu`, `form`（`PlaneStress`/`PlaneStrain`/`ThreeD`） | `strain`, `stress`, `tangent`, `cStrain` |
| `FiberSection2D` | `type`, `fibers: [{yRel, area, material:{…}}]`（相对面积形心坐标；每纤维内嵌该纤维材料参数与状态） | `deformation`, `force`, `tangent`, `cDeformation`, `cForce`, `cTangent` |
| `ElasticMembranePlateSection` | 不单独顶层出现；内嵌在 `ShellMITC4.section = {type:"ElasticMembranePlateSection", E, nu, h}` | —（弹性无历史） |

`FiberSection2D` 的纤维数量/顺序/每根材料 `type` 必须与重建截面一致（来自元素参数里的 `patches`/`layers` 定义）；不一致 → `badArgs`。

### 4.4 单元（12 种内置；`type` = `Element::type_name()`）

| `type` | 几何/参数键 | `state` 字段（trial；`c*` 为 committed） |
|---|---|---|
| `Truss` | `tag`, `i`, `j`, `A`, `rho`, `consistent`, `material` | `axial`, `elongation`, `length`, `dir`, `cAxial`, `cElongation` |
| `ElasticBeamColumn2D` | `tag`, `i`, `j`, `A`, `E`, `I`, `pdelta`, `rho`, `consistent` | `length`, `dirC`, `dirS`, `basicDeformation`, `basicForce`, `forceGlobal`, `cBasicDeformation`, `cBasicForce`, `cForceGlobal` |
| `ElasticBeamColumn3D` | `tag`, `i`, `j`, `A`, `E`, `G`, `J`, `Iy`, `Iz`, `vecXZ`, `rho`, `consistent` | `basicDeformation`, `basicForce`, `forceGlobal`, `cBasicDeformation`, `cBasicForce`, `cForceGlobal`（及缓存几何） |
| `DispBeamColumn2D` | `tag`, `i`, `j`, `pdelta`, `rho`, `consistent`, `integration: {type:"Legendre"|"Lobatto", points}`, `sections: [FiberSection2D …]` | `points`, `weights`, `basicDeformation`, `basicForce`, `forceGlobal`, `tangentGlobal`, `sectionDeformations`, `sectionForces` + 同名 `c*` 副本 |
| `ForceBeamColumn2D` | `tag`, `i`, `j`, `pdelta`, `rho`, `consistent`, `integration: {type, points}`, `sections: [FiberSection2D …]` | 与 `DispBeamColumn2D` 同套 `points`, `weights`, `basicDeformation`, `basicForce`, `forceGlobal`, `tangentGlobal`, `sectionDeformations`, `sectionForces` + `kB`, `cKb`（力法基本切线/收敛缓存）及同名 `c*` 副本 |
| `ZeroLengthSection` | `tag`, `i`, `j`, `section: FiberSection2D`（或兼容截面） | `deformation`, `force`, `tangent`, `cDeformation`, `cForce`, `cTangent` |
| `FourNodeQuad` | `tag`, `nodes: [4]`, `thickness`, `form`, `materials: [ND × 4]` | `strain`, `stress`, `resisting` + `c*` |
| `Tri31` | `tag`, `nodes: [3]`, `thickness`, `form`, `material: ND` | `strain`, `stress`, `resisting` + `c*` |
| `SSPquad` | `tag`, `nodes: [4]`, `thickness`, `form`, `material: ND` | `strain`, `stress`, `resisting` + `c*` |
| `Brick` | `tag`, `nodes: [8]`, `materials: [ND × 8]` | `strain`, `stress`, `resisting` + `c*` |
| `SSPbrick` | `tag`, `nodes: [8]`, `material: ND` | `strain`, `stress`, `resisting` + `c*` |
| `ShellMITC4` | `tag`, `nodes: [4]`, `section: {type:"ElasticMembranePlateSection", E, nu, h}` | `strain`, `stress`, `resisting` + `c*` |

> `DispBeamColumn2D`/`ForceBeamColumn2D` 的 `sections` 含每积分点独立截面的完整纤维材料状态（`Concrete02`/`Steel01` 等的 committed + trial），因此恢复后继续 Newton/位移控制与连续运行一致。`ForceBeamColumn2D` 的 `compute_state` 缓存（`kB`/基本力/全局力）随快照保存。

### 4.5 模式、荷载、隔板、全局状态

- `PlainPattern`：`loadFactor`（pattern 缩放因子）、`series`（见 §2）、`loads`（`[{node, values}]`，节点荷载与 `eleLoad` 折算后的等价节点荷载全部包含）、`frozen`（`loadConst` 冻结因子或 `null`）。
- `diaphragms`：`[{axis, master, slaves}]`（`axis` 0-based：0=x、1=y、2=z 法向；恢复时经 `Domain::add_diaphragm` 重新校验同平面/去重/主从关系）。
- `time`、`nextElemTag`、`stamp`（`Domain.stamp` 单调计数，恢复后保持；避免拓扑缓存误判）。
- `rayleigh`：`{alphaM, betaK, betaKinit, betaKcomm}`；`rayleighK0`/`rayleighKc` 稀疏三元组或 `null`。
- `trbdf2`：`{valid, parity, dt, prevU, prevV}`。

### 4.6 Registry 路由

- **解码路由表**（`feajs-api::model_io`）：`UNIAXIAL_TYPE_NAMES`（6）· `ND_TYPE_NAMES`（`ElasticIsotropic`）· `SECTION_TYPE_NAMES`（`FiberSection2D`）· `ELEMENT_TYPE_NAMES`（12，见 §4.4；与 `Element::type_name()` 一致）· `SERIES_TYPE_NAMES`（`Linear`, `Constant`, `Path`, `Trig`）；记录类型另有 `Node`、`Diaphragm`、`PlainPattern`、`Session`。
- **入口**：`uniaxial_from_state` / `nd_from_state` / `section_from_state` / `element_from_state`（`pub` 导出）；通过 `StateValue` 的 `type` 字段查表，命中后构造同参数实例并调用 `restore_state` 回填状态；子对象（材料/截面/纤维材料）同样按 `type` 校验一致。
- **未知类型**：消息含未知 `type_name` 与支持名单（`unknown type_name "X" (supported: …)`）；插件/JS class 的自定义对象在**序列化**侧即失败（`unimplemented`），不会写出无法读回的记录。

### 4.7 明确拒绝（`unimplemented`，消息含 `cannot serialize` 与对象名/`type_name`）

- `recorders` 非空（`recorder(...)`）；`envelopes` 非空（`envelopeRecorder(...)`）；`uniformExcitations` 非空（`uniformExcitation(...)`）。
- 非内置单轴/ND 材料、单元、截面、时间序列（`registerUniaxialMaterial` 的 JS 类、`loadWasmPlugin` 的 WASM 插件材料/单元、原生 dylib 插件材料、任何自定义 `impl Element/Section2D/TimeSeries`）。
- 恢复跨进程/跨引擎后，用户需先重新注册同名 JS/插件材料，再加载快照？**不支持**：含插件/JS 材料的模型无法做快照（无状态字节协议）；请改用内置材料或自行保存外部状态。

## 5. API 签名

Rust（`feajs-api`）：

```rust
impl Session {
    pub fn to_json_value(&self) -> Result<StateValue, FeaError>;
    pub fn to_json_string(&self) -> Result<String, FeaError>;
    pub fn from_json_str(json: &str) -> Result<Session, FeaError>;
    pub fn from_json_value(value: &StateValue) -> Result<Session, FeaError>;
    pub fn to_binary(&self) -> Result<Vec<u8>, FeaError>;
    pub fn from_binary(bytes: &[u8]) -> Result<Session, FeaError>;
    pub fn save_binary<P: AsRef<Path>>(&self, path: P) -> Result<(), FeaError>;  // 原生文件；浏览器不可用
    pub fn load_binary<P: AsRef<Path>>(path: P) -> Result<Session, FeaError>;
}
pub const MODEL_JSON_VERSION: u32 = 1;
pub fn uniaxial_from_state(v: &StateValue) -> Result<Box<dyn UniaxialMaterial>, FeaError>;
pub fn nd_from_state(v: &StateValue) -> Result<Box<dyn NDMaterial>, FeaError>;
pub fn section_from_state(v: &StateValue) -> Result<Box<dyn Section2D>, FeaError>;
pub fn element_from_state(v: &StateValue, ndm: usize, ndf: usize) -> Result<Box<dyn Element>, FeaError>;
pub const UNIAXIAL_TYPE_NAMES: &[&str]; pub const ND_TYPE_NAMES: &[&str];
pub const SECTION_TYPE_NAMES: &[&str]; pub const ELEMENT_TYPE_NAMES: &[&str]; pub const SERIES_TYPE_NAMES: &[&str];
```

Core trait 钩子（默认实现保证不破坏既有代码）：

```rust
pub trait Element {
    fn snapshot(&self) -> Result<StateValue, FeaError> { Err(FeaError::Unimplemented(format!("cannot serialize element {} …", self.type_name()))) }
    fn restore_state(&mut self, _snapshot: &StateValue) -> Result<(), FeaError> { Err(FeaError::unimplemented(…)) }
}
pub trait Section2D { fn snapshot(&self) -> Result<StateValue, FeaError> { … } fn restore_state(…) -> Result<(), FeaError> { … } }
pub trait TimeSeries { fn snapshot(&self) -> Result<StateValue, FeaError> { … } }
pub trait UniaxialMaterial { fn snapshot(&self) -> Result<StateValue, FeaError> { … } fn restore_state(…) -> Result<(), FeaError> { … } }
pub trait NDMaterial { fn snapshot(&self) -> Result<StateValue, FeaError> { … } fn restore_state(…) -> Result<(), FeaError> { … } }
```

JS（`fea.js` facade + `index.d.ts`）：

```ts
interface Model {
  toJSON(): string;
  static fromJSON(json: string | object): Model;
  saveBinary(): Uint8Array;                 // 浏览器 / Node 通用 bytes
  static loadBinary(bytes: Uint8Array): Model;
  node(tag: number): Node;                  // 恢复后的模型取句柄；缺失 → FeaError("notFound")
  element(tag: number): ElementRef;         // 缺失 → FeaError("notFound")
}
```

`Model.fromJSON` 接受 JSON 字符串或普通对象（内部 `JSON.stringify` 后走同一路径）；`fromJSON` 缺失/非法输入 → `badArgs`/`io`。`saveBinary()` 返回 `Uint8Array`（`wasm-bindgen` 复制），`loadBinary` 接受 `Uint8Array`/`ArrayBufferView`（`&[u8]`）。

## 6. 错误码与语义

| 场景 | 错误码 | 说明 |
|---|---|---|
| 非法 JSON / 截断 / 非有限数 / 二进制截断 / 坏校验和 / 记录负载非法 | `io` | 不 panic；消息含偏移或记录位置 |
| 坏魔数 / 坏版本 / 非 0 flags / 未知 `type_name` / 缺字段 / 长度不符 / 重复 tag / `type`/`tag` 不一致 / 非法 `parity` 等 | `badArgs` | 消息含具体字段/类型/支持名单 |
| 引用不存在的节点（元素或荷载） | `notFound` | `{kind:"node", tag}`；`Model.node/element` 缺失 → `{kind:"node"|"element", tag}` |
| `time` 非有限等非有限输入 | `nonFinite` | 编码/恢复数值守卫 |
| recorder/envelope/uniformExcitation/自定义（插件/JS）对象 | `unimplemented` | 消息以 `cannot serialize` 开头并指出对象；不静默丢状态 |

**trial / commit 语义**：每个材料的 `state` 同时保存 committed 与 trial（或 `*Strain` 与 `commitStrain`）；元素保存 trial 基本量/全局量、截面力/变形与对应 `c*` committed 字段；节点保存 `disp/vel/accel`（trial）与 `*Commit`。恢复后 `revert_to_last_commit()` 回到保存时的 committed 状态、`revert_to_start()` 回到元素/材料记录的状态，继续求解从 trial/committed 正确推进；Rust 测试覆盖「trial 未提交步保存 → 恢复 → revert/继续」与连续路径一致，JS 测试覆盖已提交多步 pushover + 时程中断续算。

**与「重放」的区别**：快照保存的是**对象状态本身**（节点位移/速度/加速度、材料内部历史变量、纤维/积分点状态、切线缓存、荷载冻结因子、Rayleigh 缓存、TRBDF2 奇偶与历史），不是脚本命令流；恢复不需要重新执行建模与加载历史，不依赖原始脚本/随机性，也不保存求解器配置。代价是体积随模型对象数线性增长（JSON/二进制均为 O(对象数 + 状态数)），跨版本仅支持 `version = 1`。

## 7. 限制与已知行为

- **不支持**：`recorders` / `envelopes` / `uniformExcitation`；插件（原生 dylib / WASM）与 JS class 自定义材料/单元；自定义 `impl` 对象（未覆盖 `snapshot`）；跨版本迁移（仅 version 1）。
- **`eleLoad`**：不保留原始 `bodyForce/surfaceLoad` 规格，只保留已折算的等价节点荷载条目（与 `PlainPattern.loads` 既有语义一致，继续求解与冻结行为完全一致）。
- **`UniformExcitation`**：明确 `unimplemented`；需要地面运动时请重建模型或改用等效节点荷载。
- **求解配置**：不保存；恢复后需重新调用 `analysis(...)`（`dt`、`integrator`、`algorithm`、`solver` 等）。
- **句柄**：恢复得到的是新 `Model`；对旧 `Model` 的 `Node/ElementRef/Recorder` 句柄仍指向旧对象，不迁移。
- **`Rayleigh K0/Kc`**：缓存以稀疏三元组保存（含顺序），恢复后继续时程逐位一致；若模型含 `rigidDiaphragm`，`transient` 本身不支持（既有约束）。
- **JSON 体积**：字段完整无压缩（可读/diff 优先）；大批量传输建议 `saveBinary()`（示例约 0.47× JSON）。
- **原生文件 API**：`save_binary/load_binary` 只在原生 Rust 可用；浏览器/Node JS 使用 bytes（Node 可由用户自行 `fs.writeFileSync`）。

## 8. 验证（2026-12-21 实测）

- Rust 集成测试 `crates/feajs-api/tests/m6_5_save_restore.rs`：**17 tests**（pushover 中断续算 JSON/二进制 vs 连续 ≤1e-12；trial/commit 回滚；二进制坏魔数/版本/flags/截断/校验和/未知类型；瞬态 Newmark+Rayleigh 4 项 + TRBDF2 中断续算；M4 线性 FourNodeQuad + eleLoad(Linear)+loadConst、ShellMITC4+ElasticMembranePlateSection+rigidDiaphragm、Brick+ElasticIsotropic；12 单元 / 6 单轴 / 4 序列往返；不支持项；空模型/单节点；`save_binary/load_binary` 文件便捷方法）。
- `feajs-io` 单测：**7**（JSON 解析/序列化/拒绝非法数字与非有限数 + 二进制头布局/往返/截断/坏校验/坏负载/坏计数）。
- JS 测试 `tests/js/m6_5_save_restore.test.ts`：**6 tests**（JSON 中断续算 ≤1e-12、结构稳定与确定性、binary 逐字节往返 + 损坏错误路径 + 未知 type_name、JSON 错误路径 + recorder/envelope/uniformExcitation/自定义 JS 材料 `unimplemented`、Newmark+Rayleigh/TRBDF2 中断续算、M4 线性三单元 + 隔板 + loadConst、空模型/单节点）。
- 示例 `examples/save_restore_pushover.js`：连续 10 步 vs 中断 5 步后 JSON/二进制恢复再 5 步，**max diff JSON = 0.000e+0 / binary = 0.000e+0**（阈值 1e-12；步 6–10 迭代次数 `[3,4,4,4,4]` 逐位一致）；快照 @步 5：JSON 101,811 字符、binary 47,647 B（magic `"FEAJSNAP"`、version 1），`roundtrip exact` 三项均为 `true`。
- 全量：`cargo test --workspace` **359 passed / 0 failed / 2 ignored**（基线 334 + 25）；`pnpm test` **29 files / 182 tests passed**（基线 28/176 + 1 file/6）；examples **27/27**；E2E **11 passed / 0 failed**；wasm release raw **1,259,966 B** / Node zlib gzip-9 **437,481 B**（预算 raw ≤1,572,864 / gzip ≤512,000 ✓；较 M6 基线 raw 1,056,805 B / gzip 372,565 B 增长 +203,161 B / +64,916 B —— 主要来自 JSON 编解码、快照路由与全部内置材料/单元状态序列化代码）。`cargo fmt --all -- --check` ✓、`cargo clippy --workspace --all-targets -- -D warnings` ✓、`pnpm docs:build` ✓、`site/` 内部词 grep 空。

## 9. 偏差与说明

- **二进制负载**采用紧凑 JSON 而非独立二进制布局：帧仍是二进制（魔数/版本/头/记录/校验和/LE），便于与 JSON 路由共享同一套 `StateValue` 校验与恢复代码，并保持 `loadBinary(bin).toJSON() === json` 与 `fromJSON(json).saveBinary() === bin` 逐字节一致；体积仍显著小于 pretty JSON（约 0.47×）。若未来需进一步压缩，可在 `version = 2` 换二进制 payload 而不改帧头语义。
- **`recorders` 非空直接拒绝**：未提供「保存但不含 recorder」的静默丢弃路径（符合任务书「不静默丢弃」）；用户如需快照需在没有 recorder 的模型上保存，或后续版本再评估。
- **未提供 Node-only `saveBinary(path)`**：任务书列为可选；bytes API 已实现并覆盖 Node 与浏览器，`Session::save_binary/load_binary` 在原生 Rust 可用。
- **`Model.node/element` 为 M6.5 新增便利方法**：便于恢复后的模型取句柄；d.ts 已声明，wasm 缺失时 `notFound`。
- **独立审查**：本切片未运行独立 codex 审查（按任务书范围仅要求实现、测试与文档）；父代理验收后可按流程补审查。
