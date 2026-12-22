# M7-10 · `imposedMotion`（规定节点位移时程 / 支座位移，静力）

> 里程碑：`docs/02-feajs-开发计划.md` §M7 优先级 8 第二批 · 状态：**完成**（clean-room，无新外部依赖；提交 `0b5d2ce`（独立审查：不通过 0 Blocker / 1 Major / 4 Minor / 3 Nit → 审查修订完成，修订提交 ``；报告 `docs/reviews/codex-independent-review-M7-10-2026-12-22.md`））· 日期：2026-12-22
> 代码：`crates/feajs-analysis/src/static_analysis.rs`（`free_dof_map_prescribed` / `write_prescribed` / `run_static_step_prescribed` / `run_newton_step_prescribed`）· `crates/feajs-api/src/session.rs`（`ImposedMotion` / `imposed_motion` / `restore_imposed_motion` / `imposed_motion_count` / 约束互斥与路径拒绝 / `run_static_with_into` 规定位移注入）· `crates/feajs-api/src/model_io.rs`（快照）· `crates/feajs-wasm/src/classes.rs`（`Model.imposedMotion`）· `packages/fea.js/scripts/build.mjs`（d.ts）
> 测试：`crates/feajs-api/tests/m7_imposed_motion.rs`（20）· `tests/js/m7_imposed_motion.test.ts`（16）· 示例 `examples/imposed_motion.js`（34/34 checks）

## 1. 目标与范围

为静力 `LoadControl` 增加**规定节点位移时程**（OpenSees `imposedMotion` 的公开语义：节点某 dof 的位移由时间序列随分析时刻规定，等效支座沉降 / 规定位移；其余自由度仍按平衡求解）：

- Rust：`Session::imposed_motion(node: Tag, dof: usize /* 0-based */, series: Box<dyn TimeSeries>)` + `Session::imposed_motion_count()`；
- JS：`m.imposedMotion({ node, dof, series })`（`node` = `Node` 句柄；`dof` **1-based** 整数 `1..=ndf`；`series` = `LinearSeries` / `ConstantSeries` / `Path` / `Trig`，复用 `uniformExcitation` 的 `series_from_js` 解析）+ `index.d.ts`；
- 支持：静力 `LoadControl` + 全部 7 种算法（`Linear` / `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）；**注意 `Linear` 只做一次切线步**（仅对线性问题精确；`Linear` 与迭代算法的等价对照适用于线性/规定位移直接确定的情形，材料/几何非线性且存在自由节点未知位移时必须用迭代算法）；M6.5 快照（JSON + 二进制）、recorder / envelopeRecorder；
- **不支持**（统一 `unimplemented`，消息含 `imposedMotion`，`run(0)` 也校验、入口前置不改状态）：`DisplacementControl`、`ArcLength`、`MinUnbalDispNorm`、全部时程积分器（`Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` / `ExplicitDifference`）、`eigen`、`modalDamping`、`responseSpectrum`；
- 与主从约束（`rigidDiaphragm` / `equalDOF` / `rigidLink`）**互斥**：模型已有主从约束时创建 imposedMotion → `unimplemented`；模型已有 imposedMotion 时创建主从约束 → `unimplemented`；imposedMotion 的 dof 本身是某条约束的从 dof → `badArgs`（消息含 `already constrained`）；
- 不改无 imposedMotion 时的既有行为（527 Rust / 38 files·285 vitest / 36 examples / 23 goldens 全过、数值逐位不变）；既有 golden 不改。

## 2. 数据模型与校验（`feajs-api::Session`）

### 2.1 存储

```rust
pub struct ImposedMotion { pub node: Tag, pub dof: usize /* 0-based */, pub series: Box<dyn TimeSeries> }
pub struct Session {
    // …既有字段…
    pub imposed_motions: Vec<ImposedMotion>,   // M7-10（顺序 = 创建顺序）
}
impl Session {
    pub fn imposed_motion(&mut self, node: Tag, dof: usize, series: Box<dyn TimeSeries>) -> Result<(), FeaError>;
    pub fn imposed_motion_count(&self) -> usize;
    pub(crate) fn restore_imposed_motion(&mut self, node: Tag, dof: usize, series: Box<dyn TimeSeries>) -> Result<(), FeaError>;
}
```

`feajs_api::ImposedMotion` 重导出。

### 2.2 创建校验（失败不改状态：不写入、不改节点位移、`toJSON()` 逐位不变）

| 条件 | 错误码 | 消息要点 |
|---|---|---|
| 节点不存在（Rust `node`） | `badArgs` | `imposedMotion: node 99 does not exist` |
| `dof >= ndf`（Rust 0-based） | `badArgs` | `imposedMotion: dof 1 (0-based) out of range for ndf=1` |
| 同一 `(node, dof)` 重复 | `badArgs` | `imposedMotion: node 1 dof 0 (0-based) already has an imposedMotion` |
| 该 `(node, dof)` 已被 `rigidDiaphragm` / `equalDOF` / `rigidLink` 约束为从 dof | `badArgs` | `imposedMotion: node 3 dof 0 (0-based) is already constrained by rigidDiaphragm/equalDOF/rigidLink` |
| 模型存在任意主从约束（即使 dof 无关） | `unimplemented` | `imposedMotion with rigidDiaphragm/equalDOF/rigidLink constraints is not supported (…)` |
| `series.factor_at(self.time)` 非有限（如自定义 series 返回 NaN） | `nonFinite` | `imposedMotion: node 1 dof 0 value at t = 0 is NaN` |
| 已有 imposedMotion 时创建 `rigidDiaphragm` / `equalDOF` / `rigidLink` | `unimplemented` | `<what> with imposedMotion is not supported (imposedMotion requires a model without rigidDiaphragm/equalDOF/rigidLink constraints; remove imposedMotion first)` |

- 顺序：节点存在 → `dof < ndf` → 重复 → 已约束（`badArgs`）→ 模型有约束（`unimplemented`）→ `series` 初值有限（`nonFinite`）→ 写入。
- 固定 dof 与未固定 dof **都允许**：固定 dof 上 imposedMotion 即「支座位移/沉降」（位移由 0 改为 `series(t)`）；未固定 dof 上 imposedMotion 在分析中被视为约束 dof（等效固定为该值，不参与自由求解）。
- 同一节点不同 dof、多节点多 dof 允许（`imposed_motion_count()` 返回条数）。
- `fix` / `fixNode` 在 imposedMotion 之后仍可用（不改变规定位移写入；见 §3）。

## 3. 静力求解语义

### 3.1 时间口径与 t=0

- 荷载与规定位移同一时间口径：`LoadControl` 第 k 步步末 `t_new = t_old + stepSize`（`Session::time` 在步成功前推进、失败回退），
  **每步规定位移 = `series.factor_at(t_new)`**（与 `P(t_new)` 同一 `t_new`）；第 1 步 `t_new = stepSize`。
- **t=0 初始状态**：创建成功时把该 dof 的 `disp` 与 `disp_commit` 置为 `series.factor_at(self.time)`（新模型 `t = 0`）：
  - `PathSeries`：`startTime = 0` 时为首值 `values[0]`（非零也生效）；`LinearSeries`：`0`；`ConstantSeries`：常数 `factor`；`TrigSeries`：窗口内 `zeroShift + factor·sin(φ)`（多数参数下 0，`zeroShift ≠ 0` 时非零）；`t < startTime` → 0。
  - **不触发平衡求解、不更新单元状态、不改反力**（创建后立即 `toJSON()`：节点 `disp == dispCommit == series(0)`，反力仍 0）；第一步在 `t_new = t + stepSize` 处按 `series(t_new)` 求解。
  - 因此 `ConstantSeries` 阶跃在首步即 `δ`（创建即 δ、首步仍 δ，自由 dof 一步平衡到 δ 对应状态）；`PathSeries` 首值只在 t=0 初始状态出现（除非某步 `t_new = 0`），随后按 `t_new` 插值。

### 3.2 求解（`static_analysis.rs`）

- `free_dof_map_prescribed(domain, order, prescribed)`：`prescribed[g] = Some(v)`（`g` = 节点 tag 升序 × ndf）的 dof **不进入自由 dof 表**（无论是否 `fixed`）；`free_dof_map` = 空 prescribed 特例（既有调用逐位不变）。
- `write_prescribed`：求解前把 `prescribed[g]` 写入节点 `disp[dof]`。
- **线性路径**（`run_static_step_prescribed`）：`K` 在写入规定位移后的状态装配；`K_ff u_f = P_f − K_fc u_c`（`u_c` = 规定值；非规定固定 dof 仍 0）；写回时规定 dof 写 `v`、其余固定 dof 写 0；`f_int` 在写回后的完整位移上装配 → 含规定位移贡献；`reactions = f_int − P` 全 dof。
- **Newton / ModifiedNewton / 四新算法**（`run_newton_step_prescribed`）：迭代前写入规定位移；残差/切线只在自由 dof 上（规定 dof 不参与、迭代中不被改写）；收敛后 `assemble_internal_force`（含规定位移）→ 反力 → `commit_state`（`disp == disp_commit == series(t_new)`）。
- **失败回滚**：步内不收敛/奇异/非有限 → 节点与单元回滚到上一收敛步（`disp` 恢复为上一规定值）、`time` 退回；`prescribed` 在 `t_new` 处非有限 → 步前 `nonFinite`（不改 `time`/状态）。
- 反力：`reactions()` / 节点反力为全部 dof 的 `f_int − P`；规定 dof 反力非零（除非物理为零）且满足平衡（无外载时 `ΣR = 0`；轴向杆两端沉降 `N = EA·(u_2 − u_1)/L`、反力 `±N`）。
- 与主从约束不共存（互斥，创建期/入口期双重拒绝；`static_analysis` 规定位移函数遇 `has_constraints()` 防御性 `unimplemented`）。

### 3.3 支持矩阵

| 路径 | 无 imposedMotion | 有 imposedMotion |
|---|---|---|
| `LoadControl` + `Linear`（`run_static` / `run_static_step` / `run_with(LoadControl)`） | ✓ | ✓ |
| `LoadControl` + `NewtonRaphson` / `ModifiedNewton` | ✓ | ✓ |
| `LoadControl` + `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` | ✓ | ✓ |
| `DisplacementControl` | ✓ | `unimplemented`（`DisplacementControl with imposedMotion is not supported`；`run(0)`/`run(1)` 同） |
| `ArcLength` | ✓ | `unimplemented`（`ArcLength with imposedMotion is not supported`；`run(0)` 也校验） |
| `MinUnbalDispNorm` | ✓ | `unimplemented`（`MinUnbalDispNorm with imposedMotion is not supported`；`run(0)` 也校验） |
| transient：`Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` / `ExplicitDifference` | ✓ | `unimplemented`（`transient analysis with imposedMotion is not supported`；`run(0)` 也校验，入口最前） |
| `eigen` / `modalDamping` / `responseSpectrum` | ✓ | `unimplemented`（消息含 `imposedMotion`） |
| M6.5 `toJSON` / `fromJSON` / `saveBinary` / `loadBinary` | ✓ | ✓（§5） |
| recorder / envelopeRecorder | ✓ | ✓（`record_step` 时机不变：每成功步后按 `time` 记录） |

## 4. 快照（M6.5 JSON / 二进制）

### 4.1 JSON（`version = 1`，字段追加在 `rigidLinks` 之后、`patterns` 之前）

```json
"imposedMotions": [
  { "node": 1, "dof": 0, "series": { "type": "Linear", "factor": 0.01 } },
  { "node": 3, "dof": 0, "series": { "type": "Path", "dt": 1.0, "values": [0.01, 0.02, 0.03], "factor": 1.0, "startTime": 0.0, "useLast": false } }
]
```

- `dof` 为 **0-based**（与内部/快照一致）；`series` 复用既有 `snapshot()` / `time_series_from_state` 格式：`Linear` / `Constant` / `Path` / `Trig`（自定义 `TimeSeries` 的 `snapshot()` 默认 `unimplemented`，消息含其 `type_name`）；顺序 = 创建顺序；输出恒写该字段（空列表 `[]`）。
- 二进制：新增记录类型 `ImposedMotion`（tag = 序号），位于 `RigidLink` 之后、`PlainPattern` 之前；payload 与 JSON 条目同构。

### 4.2 恢复校验

| 畸形 | 错误码 | 消息要点 |
|---|---|---|
| `imposedMotions` 非数组 | `badArgs` | `snapshot: model snapshot: imposedMotions must be an array, got …` |
| 条目未知键 / 非对象 / 缺字段 | `badArgs` | `snapshot: imposedMotions[0]: unknown field "extra" (supported: node, dof, series)` / `missing field` |
| `node` 不存在 | `badArgs` | `imposedMotions[0]: imposedMotion: node 99 does not exist` |
| `dof` 非整数 / 负数 / `>= ndf` / 溢出 `usize`（wasm32 `2^32`） | `badArgs` | `snapshot: imposedMotions[0].dof must be …` / `out of range` / `out of usize range` |
| 重复 `(node, dof)` | `badArgs` | `imposedMotions[1]: imposedMotion: node 1 dof 0 (0-based) already has an imposedMotion` |
| `series` 非法（未知 `type` / 缺字段 / 未知键 / 参数校验失败） | `badArgs` | `imposedMotions[0].series: …`（复用 `time_series_from_state`） |
| 与约束从 dof 冲突 | `badArgs` | `imposedMotions[0]: imposedMotion: … already constrained by …` |
| 快照同时含约束与 imposedMotion（dof 无关） | `unimplemented` | `imposedMotions[0]: imposedMotion with rigidDiaphragm/equalDOF/rigidLink constraints is not supported` |
| 二进制 `ImposedMotion` 记录 tag ≠ 序号 | `badArgs` | `snapshot: imposedMotion record tag 7 must equal its index 0` |
| 二进制未知记录类型 | `badArgs` | 支持名单含 `ImposedMotion` |

- **旧快照兼容**：JSON 缺 `imposedMotions` 字段 / 二进制无 `ImposedMotion` 记录 → 空列表（输出重新写出 `[]`）；其余状态保留。
- **恢复不改写节点位移**：恢复用 `restore_imposed_motion`（同创建校验但不重放 `series(恢复时刻)`），因此 JSON/二进制往返逐字节一致（含 t=0 初值、`setTime` 之后的快照）；中途快照 → 恢复 → 续算与连续运行逐字节一致。
- 恢复顺序：`diaphragms → equalDofs → rigidLinks → imposedMotions → patterns`。

## 5. API

### 5.1 Rust（`Session`）

```rust
pub fn imposed_motion(&mut self, node: Tag, dof: usize, series: Box<dyn TimeSeries>) -> Result<(), FeaError>;
pub fn imposed_motion_count(&self) -> usize;
```

### 5.2 JS / d.ts

```ts
m.imposedMotion({ node: Node; dof: number; series: LinearSeries | ConstantSeries | Path | Trig }): void
```

- `opts` 必须是普通对象（`undefined`/`null`/原始值 → `badArgs`）；键白名单仅 `node` / `dof` / `series`（未知键 → `badArgs`）；
- `node` 必须为 `addNode()` 返回的 `Node` 句柄（裸对象 → `badArgs`「must be a Node handle returned by addNode()」）；`null`/缺失 → `badArgs`；
- `dof`：**1-based** 整数值 `1..=ndf`；非数/字符串/布尔/`null`（缺失）/小数/越界（0、负数、`ndf+1`…）→ `badArgs`（消息含 `1-based`、`1..=ndf`）；`NaN`/`±Infinity` → `nonFinite`；JS 层转 0-based 调 Rust；
- `series`：`LinearSeries` / `ConstantSeries` / `Path` / `Trig`（复用 `series_from_js`；`{}` / 字符串 / 未知 `kind` → `badArgs`）；`null`/缺失 → `badArgs`；
- 错误统一 `FeaError`（`name = "FeaError"`、`code = badArgs | nonFinite | unimplemented`）。

## 6. 测试与数字（实测）

- Rust `m7_imposed_motion.rs` **21 tests** + JS `m7_imposed_motion.test.ts` **16 tests** + 示例 **34/34 checks**；
- 轴向杆支座沉降（两杆串联 `k=500`，节点 1 固定 + `LinearSeries(factor=0.01)`，3 步）：`u1 = 0.01t`、`u2 = 0.005t`、`N = −250δ`（t=3：`−7.5`）、`R = [+7.5, 0, −7.5]`、`ΣR = 0`；`disp == dispCommit = series(t)`；两端固定单杆无自由 dof：`N = −500δ`、`R = [+10, −10]`（δ=0.02）；非固定 dof 规定（单杆节点 2 自由但规定 0.03）：`N = +15`、`R = [−15, +15]`；
- 7 种 `LoadControl` 算法（最大差 ≤ `1e-10`）；
- 悬臂梁支座转动（`Trig` period=4, factor=0.01）：刚体转动 `u2 = [−θH, 0, θ]`（t=1：`[−0.1, 0, 0.01]`）、内力/反力 0；`Path` 平动刚体运动 `u2 = [0.02, 0, 0]`；`Trig` 窗口外为 0（t=3,4 → 0）；
- 梁转动沉降（竖向梁 `EI=200000, L=10`，两端平动固定、节点 2 转动自由，`Path` θ=0.01）：`θ2 = −θ/2 = −0.005`、`R = [−60, 0, 600, 60, 0, 0]`（`M = 3EIθ/L = 600`、`V = 3EIθ/L² = 60`）、`ΣFx = ΣFy = ΣMz(0) = 0`；梁轴向沉降 δ=0.001：`R1y = +0.8`、`R2y = −0.8`；同节点 `ux + rz` 两 dof 叠加与单独施加逐分量一致；
- P-Delta（柱 `H=100, A=10, E=30000, I=100`，轴压 80，顶节点规定 `ux=0.02`）：`uy2 = −0.0266667`、`R2x = 8.2·0.02 = 0.164`、`R1x = −0.164`、`R1y = +80`、`R2y = 0`，与静力等效侧向荷载 `Fx = 0.164` 的位移对照一致（≤`1e-8`）；多步 3 步 `R2x = 8.2·0.06`；
- Steel01 单杆循环（`Fy=1, E=1000, b=0.02`，A=1，`Path` 三角循环 ±0.008 = 2×屈服应变）：16 步每一步 `N = σ_Steel01`（与独立材料 `set_trial_strain/commit_state` 对照，≤`1e-9`）、屈服（峰值 `|σ| = 1.02`）、卸载反向；全部 7 算法末态一致；两杆串联 + 固定端支座循环位移（自由节点非线性平衡）：`u2 = u3/2`、`N1 = N2`、两杆应力与独立材料历史一致（≤`1e-8`）、`KrylovNewton` / `NewtonLineSearch` 与 `NewtonRaphson` 峰值/末态一致（≤`1e-7`）；
- 多 imposedMotion：4 节点链节点 1 固定规定 `0.01t` + 节点 4（非固定 dof）规定 `0.04t` → `u = [0.01, 0.02, 0.03, 0.04]`、三杆 `N = 5`、`R = [−5, 0, 0, +5]`、`ΣR = 0`；两固定支座混合序列（`Linear` + `Constant 0.02`）逐点解析；
- `Constant` 首步即 δ（创建 `u1 = 0.02`、反力 0；首步 `u2 = 0.01`、`N = −5`、`R = [5, 0, −5]`）；`Path` 首值 `0.01` 在 t=0 生效（`disp == dispCommit = 0.01`、未求解）；`Linear t=0 = 0`；
- 错误：节点不存在 / 越界 / 重复 / 约束从 dof 冲突（`equalDOF` / `rigidLink` / 隔板）→ `badArgs`；约束模型无关 dof → `unimplemented`；反方向（先 imposedMotion 再加约束）→ `unimplemented`；自定义 series 初值 NaN → `nonFinite`；JS dof 0 / 2 / 1.5 / 字符串 / `null` / 布尔 → `badArgs`、NaN/±Inf → `nonFinite`；全部失败调用 `toJSON()` 逐位不变；
- 不支持路径：`DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` / 5 种 transient 积分器 × `run(0)`/`run(1)` → `unimplemented`（消息含 `imposedMotion`）；`eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`；状态不变；无 imposedMotion 的 `DisplacementControl` / transient 回归正常；
- 快照：JSON / 二进制往返逐字节（4 种 series 类型）；`imposedMotions` 结构 `{node, dof(0-based), series}`；2 步中途快照 → 恢复续 3 步 == 连续 5 步（`toJSON` 逐字节 + 位移/反力逐位）；旧快照（缺字段 / 缺二进制记录）空列表兼容；畸形 JSON 20+ 变异 + 二进制 3 类变异全部 `badArgs`（含与约束冲突 → `badArgs`、约束共存 → `unimplemented`）；t=0 初值 / `setTime(5)` 后快照往返不重放；自定义 series 快照 → `unimplemented`；步内非有限 → `nonFinite` 且回滚（`time`/位移/反力不变）；
- recorder / envelopeRecorder：3 步 `times = [1, 2, 3]`、`u2 = [0.005, 0.01, 0.015]`、`R1 = [2.5, 5, 7.5]`、包络 `max = 0.015 @ t=3`、`min = 0.005 @ t=1`。

## 7. 限制 / 偏差

- **仅静力 LoadControl**：`DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` / 全部时程积分器 / `eigen` / `modalDamping` / `responseSpectrum` 一律 `unimplemented`（`run(0)` 也前置拒绝）。
- **与主从约束互斥**：模型有 `rigidDiaphragm` / `equalDOF` / `rigidLink` 时不能用 imposedMotion（反之亦然）；原因：主从变换 `u_full = T·u_retained` 与「固定位移向量」的组合需要扩展 `T` 的约束值处理，本批未做（`badArgs` 仅用于 imposedMotion 与约束从 dof 的直接冲突；模型共存 → `unimplemented`）。
- **t=0 初始状态**只写入节点 `disp`/`dispCommit`、不求解（创建后立即读数：位移为 `series(0)`、反力为 0、单元状态未更新）；第一步按 `t_new = step` 求解平衡。`LinearSeries` 在 t=0 为 0，因此常规加载路径与既有行为一致。
- **`loadConst` 不影响 imposedMotion**：规定位移始终按 `t_new` 求值（`loadConst` 只冻结 Plain / UniformExcitation 荷载模式）；`setTime` 后下一步用 `setTime` 之后的 `t + step`。
- **series 类型**：JS 侧支持 `LinearSeries` / `ConstantSeries` / `Path` / `Trig`（与 `plainPattern` / `uniformExcitation` 同一集合）；Rust 侧可传任意 `TimeSeries`（自定义 series 可用但不能快照 → `unimplemented`）。
- **JS `dof` 为 1-based 数值**（不接受 dof 名称字符串，与 `single_dof` 不同：`equalDOF` 的 `dofs` 元素为数值；`uniformExcitation` 的 `direction` 支持名称但本接口任务书要求字符串 → `badArgs`）；`NaN`/`±Infinity` → `nonFinite`。
- **快照字段顺序**：`imposedMotions` 追加在 `rigidLinks` 之后、`patterns` 之前（`version = 1` 内向后兼容；旧快照缺字段 → 空列表）；恢复顺序 `diaphragms → equalDofs → rigidLinks → imposedMotions → patterns`；恢复不重放 `series(time)`（保留节点 `disp`/`dispCommit`）。
- **反力口径**：规定 dof 与固定 dof 一致为 `f_int − P`（`N` 号约定：杆受拉为正、反力 `f_int = K u`）；`ΣR = −ΣP`（无外载时 `ΣR = 0` 且 `ΣM` 平衡）。
- **规模/性能**：每步 O(ndof) 构造 `prescribed` 向量、写规定位移；未新增矩阵/求解器路径；`prescribed` 长度 = 节点数 × ndf。
- **对拍**：未做 OpenSees 黑盒对拍；语义为本库 clean-room 推导 + 解析/独立参考对照（钢材料独立单轴参考、静力等效荷载对照、手算刚度方程）。

## 8. clean-room 说明

- 行为语义参考 OpenSees `imposedMotion` 的公开描述（「节点某 dof 位移按时间序列规定，其余自由度按平衡求解」）；实现为独立自写：复用本库 `TimeSeries`（`factor_at`）、`free_dof_map` / `assemble_tangent` / `assemble_internal_force` / `write_reactions` 与 `LoadControl` 步进循环，未参考/复制上游源码；无新依赖。
- 时间序列 `Path` / `Trig` 语义沿用 M3-03 既有实现（OpenSees 3.8 黑盒实测）；`Steel01` 沿用 M2-02 既有实现。

## 11. 独立审查与修订（2026-12-22）

- 独立 codex 审查（基线 `0b5d2ce`，`PRE/POST 0b5d2ce dirty=0`）：**不通过 0 Blocker / 1 Major / 4 Minor / 3 Nit**；报告 `docs/reviews/codex-independent-review-M7-10-2026-12-22.md`。
- **Major（公开字段绕过）**：`Session.imposed_motions` 可直接注入 → 求解前重新校验节点存在 / `dof < ndf` / 重复 `(node, dof)` → `badArgs`（不再 `expect` panic / 越界 panic / 静默覆盖）；循环内也改为安全查找（无 `expect`/直接索引）；Rust 回归 `direct_session_imposed_motions_injection_is_rejected_without_panic`（node=999、dof=7、重复 (1,0)，状态不推进）。
- **Minor 1**：Steel01 循环应变倍数文档修正 `1.5× → 2×`（spec 与示例注释）。
- **Minor 2**：删除不存在的 `prescribed_positions` 记载；`lib.rs` 重导出数量改为实际的 2 个（`run_static_step_prescribed` / `run_newton_step_prescribed`），涉及 `README.md`、`docs/00`、`docs/MILESTONE-M7.md`。
- **Minor 3**：`docs/guide/api-analysis.md` 的 M7 backlog 移除已交付的 `equalDOF`/`rigidLink`/`imposedMotion`，改为剩余 `Penalty`/`Lagrange`。
- **Minor 4**：提交状态回填 `0b5d2ce` + 审查结论（`README.md`、`docs/00` §3t/头部/进度、`docs/MILESTONE-M7.md`、`docs/02`、本 spec）。
- **Nit 1**：非线性自由节点 Steel01 链补 `Broyden`/`BFGS`；P-Delta 补全部 7 种算法（`Linear` 至 `KrylovNewton`）一致回归（`ux2=0.02`、`uy2=-0.0266667`、`R2x=0.164`、`R1x=-0.164`、`R1y=80`）。
- **Nit 2**：本 spec 支持范围明确 `Linear` 只做一次切线步（非线性自由节点须用迭代算法）。
- **Nit 3**：`examples/README.md` 表格空行修正（`imposed_motion.js` 行归入同一表格）。
- 修订后复验（父代理实测）：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **548 passed / 0 failed / 2 ignored**（`m7_imposed_motion.rs` 21 tests）· `pnpm test` **39 files / 301 tests** · examples **37/37**（`imposed_motion.js` 34/34）· wasm raw **1,363,378 B** / gzip-9 **467,992 B**（预算 1,572,864 / 512,000 B；gzip 余量 44,008 B ≈8.6%）· E2E **11 passed** · `pnpm docs:build` ✓ · `site/` 无内部词。
