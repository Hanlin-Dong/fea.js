# M7-01 · 静力积分器：`ArcLength` 与 `MinUnbalDispNorm`

> 日期：2026-12-21 · 状态：**M7 首批（优先级 1）已提交 `6318257`**；独立审查结论 **0 Blocker / 3 Major / 6 Minor / 3 Nit** → **审查修订完成**（当前工作树，未 `git add/commit`，待父代理提交）：
> Major 1 峰后方向随 M6.5 快照序列化（`arcLengthPrevDu`，JSON+二进制，旧快照缺省兼容）；Major 2 ArcLength 预测纳入非零初始不平衡 `R0 = P(t0) − f_int(u0)`（Path/Trig 支持）；Major 3 `MinUnbalDispNorm + Linear` 拒绝且未显式给算法时默认 `NewtonRaphson`；同时处理 run(0) 校验、NormDispIncr 警示、Truss 回滚查询缓存（toJSON 逐位一致）、Jacobi 未收敛报错、文档回填、`r.norms` 语义、极限点/首步 clamp/Cholesky 阈值说明。
> 位置：`crates/feajs-analysis/src/static_analysis.rs`（`Integrator` 变体 + `run_arc_length_step` + `run_min_unbal_step`）·
> `crates/feajs-api/src/session.rs`（`run_with_into` 分派 + `run_arc_length_into` / `run_min_unbal_into`）·
> `crates/feajs-api/src/model_io.rs`（`arcLengthPrevDu` 快照字段）· `crates/feajs-wasm/src/classes.rs`（`ArcLength` / `MinUnbalDispNorm` 类 + `analysis("static", …)` 解析）·
> `packages/fea.js/scripts/build.mjs`（facade 导出 + `index.d.ts`）。
> 测试：`crates/feajs-api/tests/m7_integrators.rs`（16 tests）· `tests/js/m7_integrators.test.ts`（14 tests）·
> 示例：`examples/arc_length_pushover.js`。
> 设计：clean-room 自写（Crisfield 1981 柱面弧长标准形式 + 自适应荷载步公式），**不改变既有 `LoadControl` /
> `DisplacementControl` 行为**（`tests/` 既有 golden 与回归全部保持）。

---

## 1. 目标与范围

- **`ArcLength`**：位移范数柱面弧长（`‖Δu‖₂ = Δs`，Crisfield 1981 形式），用于软化 / 极限点 pushover 路径
  （荷载因子 `t` 可升后降）。
- **`MinUnbalDispNorm`**：按上一步迭代次数自适应调整荷载增量的荷载控制（`Δλ_next = sign·clamp(|Δλ|·Jd/max(k,1))`），
  用于减少固定小步长迭代开销 / 自动缩步。
- 既有 `LoadControl` / `DisplacementControl` 语义、`Algorithm`（`Linear` / `NewtonRaphson` / `ModifiedNewton`）、
  `load_fn(t) = (P(t), dP/dt)`、`RunStats`、`Session.time`、失败回滚（`revert_to_last_commit`）全部复用、不改变。

**不在本片**：`alpha` 组合荷载-位移弧长项（本实现只用纯位移范数）、自适应弧长（按迭代数调 `Δs`）、
多步线搜索、`ArcLength` 与 `rigidDiaphragm` 组合、`eigen`（见 M7-02）。

---

## 2. API

### 2.1 Rust（`feajs-analysis` / `feajs-api`）

```rust
pub enum Integrator {
    LoadControl { step: f64 },
    DisplacementControl { node: Tag, dof: usize, step: f64 },
    /// M7-01
    ArcLength { step: f64 },
    /// M7-01
    MinUnbalDispNorm { dlambda1: f64, jd: usize, min_lambda: f64, max_lambda: f64 },
}

// 独立求解函数（feajs-analysis；已 re-export）
pub fn run_arc_length_step<F>(
    domain: &mut Domain, load_fn: &F, t0: f64, step: f64,
    solver: SolverKind, algorithm: Algorithm, prev_du: Option<&[f64]>,
) -> Result<(RunStats, f64, Vec<f64>), FeaError>
where F: Fn(f64) -> Result<(Vec<f64>, Vec<f64>), FeaError>;

pub fn run_min_unbal_step(
    domain: &mut Domain, load_vector: &[f64], solver: SolverKind, algorithm: Algorithm,
) -> Result<RunStats, FeaError>;

// Session（feajs-api）
pub fn run_with(&mut self, solver, steps, integrator: Integrator, algorithm) -> Result<RunStats, FeaError>;
pub fn run_with_into(&mut self, solver, steps, integrator, algorithm, total: &mut RunStats) -> Result<(), FeaError>;
pub fn run_arc_length_into(&mut self, solver, steps, step, algorithm, total) -> Result<(), FeaError>;
pub fn run_min_unbal_into(&mut self, solver, steps, dlambda1, jd, min_lambda, max_lambda, algorithm, total) -> Result<(), FeaError>;
pub fn reset_min_unbal(&mut self);
```

- `Session` 新增公开状态：`arc_length_prev_du: Option<Vec<f64>>`（上一步收敛的位移增量，自由 dof 缩减向量；
  非 `ArcLength` 运行会清除；失败步不覆盖；M6.5 快照以 `arcLengthPrevDu` 序列化/恢复）与
  `min_unbal_state: Option<(f64, usize, f64, f64, f64)>`
  （`(dlambda1, jd, min_lambda, max_lambda, next_dlambda)`；参数不匹配时重新以 `dlambda1` 开始；不序列化）。
- `run_arc_length_step` 返回 `(RunStats, t_new, Δu_free)`；`RunStats.steps = 1`、`iterations = [iters]`、
  `norms = [最终 ‖R_free‖₂]`、`time = t_new`。
- `run_min_unbal_step` 复用既有 `run_newton_step`（`NewtonRaphson` / `ModifiedNewton`），因此**刚性隔板**
  （`rigidDiaphragm`）路径天然可用；`Algorithm::Linear` → `badArgs`（线性路径不做平衡迭代，会静默输出
  非线性不平衡状态）。`feajs-analysis` 新增 `validate_nonlinear_algorithm(algorithm, what)` 供各步函数与
  `Session` 循环前校验共用。

### 2.2 JS / d.ts / wasm

```ts
export declare class ArcLength {
  constructor(opts: { step: number });
  readonly step: number;
  readonly kind: "ArcLength";
}
export declare class MinUnbalDispNorm {
  constructor(opts: { dlambda1: number; Jd?: number; minLambda?: number; maxLambda?: number });
  readonly dlambda1: number;
  readonly Jd: number;
  readonly minLambda: number;
  readonly maxLambda: number;
  readonly kind: "MinUnbalDispNorm";
}
// Model.analysis("static", { solver?, integrator?: LoadControl | DisplacementControl | ArcLength | MinUnbalDispNorm, algorithm? })
```

```js
import { ArcLength, MinUnbalDispNorm, NewtonRaphson } from "fea.js";

const a = m.analysis("static", {
  integrator: new ArcLength({ step: 0.003 }),
  algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
});
const r = a.run(1);   // r.time = 荷载因子（可升后降）；r.norms[0] = 最终残差 ‖R‖₂

const b = m.analysis("static", {
  integrator: new MinUnbalDispNorm({ dlambda1: 0.05, Jd: 5, minLambda: 1e-8, maxLambda: 0.3 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});
b.run(15);            // 15 步（每步 Δλ 按上一步迭代数自适应）
```

- `ArcLength` 构造：`opts` 必填对象，仅允许键 `step`；`step` 有限且 `> 0`（缺失 / 未知键 / 非数 → `badArgs`；
  `NaN` / `±Inf` → `nonFinite`）。
- `MinUnbalDispNorm` 构造：`dlambda1` 必填、有限、非 0（负值允许 → 方向符号保持）；`Jd` 可选（默认 `5`，
  整数 `>= 1`）；`minLambda` 可选（默认 `1e-8`）；`maxLambda` 可选（默认 `1e6`）；
  要求 `0 < minLambda <= maxLambda`（非法 → `badArgs`，非有限 → `nonFinite`；未知键 → `badArgs`）。
- `analysis("static", …)` 接受两实例（按 `kind` 属性）并重复校验其字段；**未显式给 `algorithm` 时**
  `ArcLength` / `MinUnbalDispNorm` 默认 `NewtonRaphson { tol: 1e-10, maxIter: 30 }`（与 `new NewtonRaphson()`
  默认一致），不再落到 `Linear`；**显式 `new Linear()`** 在 `analysis(...)` 构造期即 `badArgs`（Rust `run_with`
  / `run_min_unbal_step` / `run_arc_length_step` 亦拒绝，双重防护）。新建 `MinUnbalDispNorm` 的
  `analysis(...)` 会重置该会话的自适应状态（首步重新从 `dlambda1` 开始）；`ArcLength` 新建 analysis **不**重置
  方向延续（失败回滚后换算法参数续跑仍沿原路径方向）。

---

## 3. `ArcLength` 数学与算法

### 3.1 记号

- 伪时间 / 荷载因子 `t`；`(P(t), dP/dt) = load_fn(t)`（`LinearSeries`：`P = t·P_ref`、`dP/dt = P_ref`；
  冻结 / `ConstantSeries`：`dP/dt = 0`）。
- 自由 dof 上：`R(u, t) = P_f(t) − f_int,f(u)`，切线 `K = K_t,ff(u)`（`assemble_tangent_and_resisting` 的自由子矩阵）。
- 从 committed `(u0, t0)` 出发；本步累计增量 `Δu = u − u0`（自由 dof 缩减向量）、`Δt = t − t0`。

### 3.2 约束（柱面 / 位移范数）

```
g(Δu) = ‖Δu‖₂² − Δs² = 0        （Δs = step > 0）
```

无荷载项权重参数（`alpha` 不参与）：唯一参数 `step = Δs`。软化 / 极限点稳健，且与位移控制对照直观。

### 3.3 预测（predictor）

```
R0 = P(t0) − f_int(u0)   （自由 dof；步首 assemble_tangent_and_resisting 的 f_int 不再丢弃）
K q = dP/dt              (K = K_t(u0), 自由 dof)
K r = R0
若 ‖q‖₂ = 0  → badArgs("ArcLength: dP/dt is zero on all free dofs — use a non-frozen LinearSeries pattern")
```

- **`r = 0`**（`P(t0) = f_int(u0)`，含 `P(0)=0` 的常规 `LinearSeries` 路径；与既有公式逐位一致）：
  `sign = +1`（首步）或 `sign(q·Δu_prev)`；`Δt_pred = sign·Δs/‖q‖₂`、`Δu_pred = q·Δt_pred`。
- **`r ≠ 0`**（`Path` / 非零偏移 `Trig` 等 `P(t0) ≠ 0` 的荷载）：预测 `Δu_pred = r + q·Δt` 满足 `‖Δu_pred‖₂ = Δs`
  → 解二次方程 `a Δt² + b Δt + c = 0`（`a = ‖q‖²`、`b = 2 r·q`、`c = ‖r‖² − Δs²`）；两实根中取使
  `Δu_pred` 与方向参考（上一成功步 `Δu_prev`（有效时），否则 `q`，等价首步推进加载方向）内积更大的根
  （两方向几乎相同取 `|Δt|` 更小者），并校验 `|‖Δu_pred‖ − Δs| ≤ 1e-8·Δs`。无实根 → `badArgs`（提示增大
  `step` 或先平衡模型）；`q ≈ 0` 不做退化近似，按 `badArgs` 处理。
- **符号选择**：`sign(q·Δu_prev)` 使 `Δu_pred·Δu_prev > 0`（沿上一成功步位移方向前进）。在 1-DOF 软化段
  （`K_t < 0` → `q < 0`）`q·Δu_prev < 0` → `sign = −1` → `Δt_pred < 0` 且 `Δu_pred > 0`，正确沿下降段前进。
  首步 `r = 0` 预测使用 `+1`（加载方向与 `P_ref` 一致）。
- 退化为 `dP/dt = 0`（`ConstantSeries` / `loadConst` 冻结 / `Path` 端点后冻结段 / `Trig` 窗口外 / 无荷载）
  → `badArgs`（明确不支持；非「不收敛」）。

### 3.4 校正（corrector，每迭代一次）

在当前 trial `u = u0 + Δu`、`t = t0 + Δt` 处：

```
K = K_t(u)（ModifiedNewton 整步复用步首 K_t(u0)）
R = P(t) − f_int(u)          （自由 dof）
若 iterations > 0 且 ‖R‖₂ < tol → 收敛（NormUnbalance；每步至少 1 次校正）
若 iterations ≥ max_iter → Convergence { iter, norm: ‖R‖₂, test: "NormUnbalance" }
K δu_r = R ,  K δu_q = dP/dt
v = Δu + δu_r
a = ‖δu_q‖₂²
b = 2 v·δu_q
c = ‖v‖₂² − Δs²
解 a δt² + b δt + c = 0：
  disc = b² − 4ac；disc < −1e-13·(|4ac|+b²) → Convergence { test: "ArcLength" }（无实根，步失败）
  数值稳定根：q = −½(b + sign(b)√disc)，δt₁ = q/a，δt₂ = c/q（a→0 时退化为线性 b δt + c = 0）
根选择（arc_select_root）：取使 w_k = v + δu_q·δt_k 与当前 Δu 内积更大者
  （1-DOF 下唯一对应 w = ±Δs 中与 Δu 同向的根）；两内积相对差 ≤1e-13 时取 |δt| 更小者
Δu ← v + δu_q·δt
Δt ← Δt + δt ;  t ← t0 + Δt ;  u ← u0 + Δu ;  iterations += 1
```

- **约束保持**：更新后的 `Δu` 精确满足 `‖Δu‖₂ = Δs`（二次方程根，浮点误差 ~1e-18..1e-12）。
- **收敛判据**：`‖R_free‖₂ < tol`（与 `DisplacementControl` 的 `NormUnbalance` 一致）；`tol` / `max_iter` 来自
  `NewtonRaphson` / `ModifiedNewton`。因预测对线性弹性体系已满足平衡与约束，仍强制做 1 次校正（校正量 ~0），
  故每步 `iterations ≥ 1`（线性弹性步 = `[1]`）。
- **收敛后**：用最终 `f_int(u)` 与 `P(t)` 写反力 `reaction = f_int − P`（全部 dof）→ `domain.commit_state()`
  → 返回 `(RunStats, t, Δu_free)`。
- **失败回滚**：无实根 / 不收敛 / 求解奇异 / 状态确定错误 → `domain.revert_to_last_commit()`（节点 + 材料 +
  截面 + 单元查询缓存）→ 返回 `FeaError`；`Session.time` 不变，`arc_length_prev_du` 保留上一成功步方向。

### 3.5 与算法 / 约束 / 系列的组合

| 组合 | 行为 |
|---|---|
| `NewtonRaphson` | 支持（每迭代重装 K、f_int） |
| `ModifiedNewton` | 支持（整步复用步首 `K_t(u0)`；内力仍每迭代更新） |
| `Linear` | **`badArgs`**（消息 `ArcLength requires algorithm NewtonRaphson or ModifiedNewton`） |
| `DisplacementControl` / `LoadControl` | 不变 |
| `ConstantSeries` / 冻结荷载 / 无荷载 | `badArgs`（`dP/dt = 0`） |
| `rigidDiaphragm` 非空 | **`unimplemented`**（消息 `ArcLength with rigidDiaphragm is not supported (use LoadControl or DisplacementControl)`） |
| `Path` / `Trig` 等时变 `dP/dt`（含非零初始荷载 `P(t0)≠0` / 非零偏移 `Trig`） | 支持：步首 `R0 = P(t0) − f_int(u0)` 进入预测（见 §3.3）；`Path([0,1,2,1])` 前两段正常，端点后冻结段（`dP/dt=0`）→ `badArgs`；若迭代中 `dP/dt` 突变为 0 → 无实根 / `Convergence` |
| `steps = 0`（`run(0)`） | 空操作（无状态/时间变化），但循环前仍校验 `step`（有限 `>0`）、算法（`NewtonRaphson`/`ModifiedNewton`，tol/`maxIter` 合法）、`t0` 有限与无 `rigidDiaphragm`（错误码同 `run(1)`） |
| 仅 1 个自由 dof / 多自由 dof | 均支持 |

---

## 4. `MinUnbalDispNorm` 数学与算法

### 4.1 单步（荷载控制 + Newton）

```
t_new = t0 + Δλ                    （Δλ 带符号；首步 = dlambda1）
P = P(t_new)
按 LoadControl 式迭代（复用 run_newton_step / run_static_step）：
   K(u) δu = P − f_int(u)，更新 u ← u + δu，直到 ‖δu‖₂ < tol（NewtonRaphson/ModifiedNewton），
   或 Linear 一次求解；
收敛后写反力、commit；iterations = [k]（该步迭代次数；Linear = 1）
```

### 4.2 自适应步长（收敛后）

```
Δλ_next = sign(Δλ) · clamp( |Δλ| · Jd / max(k, 1),  min_lambda, max_lambda )
```

- 首步（`k` 尚未知）固定使用 `dlambda1`（**不**受 `min_lambda` / `max_lambda` 裁剪）；之后每成功步按该步
  迭代次数 `k` 更新下一步增量。
- `k > Jd` → 缩步（×`Jd/k`）；`k < Jd` → 增步；`k == Jd` 保持；`max(k,1)` 防 0 除。
- 符号保持（`dlambda1 < 0` 时所有步为负增量）；`min_lambda` / `max_lambda` **仅约束后续步**（首步固定
  `dlambda1`，即使其绝对值超出 `[min_lambda, max_lambda]`）。
- **收敛判据风险（`NormDispIncr`）**：`NewtonRaphson` / `ModifiedNewton` 复用既有 `run_newton_step`，判据为
  `‖Δu‖₂ < tol`（位移增量范数，不是残差）。`tol` 偏松或 `ModifiedNewton` 复用旧切线时可能出现「迭代增量小
  但残差仍大」的假收敛（例：`Steel01` + `dlambda1=3` + `ModifiedNewton(tol=2.5e-3)` 报 `ok:true` 但残差
  ≈1.96）；本积分器的自适应步长按迭代次数 `k` 更新，偏小的 `k` 还会放大下一步。建议收紧 `tol`（如
  `1e-9`~`1e-12`），或对自动化/非线性强问题改用有残差判据（`‖R‖₂ < tol`）的 `ArcLength`。
- 状态跨 `run` 调用持久（`Session.min_unbal_state`）：`run(1)` 循环 ≡ `run(n)`；参数完全一致才延续，
  否则从 `dlambda1` 开始；新 `analysis("static", { integrator: new MinUnbalDispNorm(...) })` 重置状态。
- 快照：`MinUnbalDispNorm` 自适应步长状态（`min_unbal_state`）**不**序列化；恢复后新 `analysis` 从
  `dlambda1` 重新开始。`ArcLength` 方向状态 `arc_length_prev_du` 则在 M6.5 快照中序列化为
  `arcLengthPrevDu`（见 §7 第 7 项与 `docs/specs/M6-5-save-restore.md`）。
- 失败（不收敛 / 奇异）→ 由 `run_newton_step` 回滚到步前 committed 状态（含 Truss `length/dir` 查询缓存；
  `toJSON()` 逐位恢复）；`time` 不变；失败步不计入 `iterations/norms`；自适应状态停在失败步的 `Δλ`（同参数
  重试重复该步；换更小 `dlambda1` 的新 analysis 从新首步开始）。

### 4.3 与算法 / 约束的组合

| 组合 | 行为 |
|---|---|
| `NewtonRaphson` / `ModifiedNewton` | 支持（`iterations = k` 用于下一步增量；弹性步 `k = 2`）；是唯一支持的算法（JS `analysis` 未给 `algorithm` 时默认 `NewtonRaphson`） |
| `Linear` | **拒绝**：`badArgs`（消息 `MinUnbalDispNorm requires algorithm NewtonRaphson or ModifiedNewton`；wasm `analysis(...)` 构造期即拒绝，Rust `run_with` / `run_min_unbal_step` 亦拒绝）——线性一次求解不检查平衡，非线性模型会静默输出不平衡状态 |
| `rigidDiaphragm` | **支持**（复用既有隔板 Newton 路径） |
| `ConstantSeries` | 不改 `P(t)`；仍按 `Δλ` 推进 `t`（荷载不变，每步同一平衡解；无特殊报错） |
| `steps = 0` | 空操作（仍校验参数、算法与 `Linear` 拒绝；`dlambda1`/`Jd`/`minLambda`/`maxLambda`） |

---

## 5. 错误码

| 调用 / 情形 | 错误码 | 说明 |
|---|---|---|
| `new ArcLength({ step: 0 })` / 负 / 缺失 / 未知键 | `badArgs` | 构造与 `analysis` 解析 |
| `new ArcLength({ step: NaN/Infinity })` | `nonFinite` | |
| `ArcLength` + `Linear` 算法 | `badArgs` | wasm `analysis(...)` 构造期与 Rust `run_*`（`run(0)` 亦校验）均拒绝 |
| `ArcLength` + `dP/dt = 0`（Constant / 冻结 / 无荷载 / `Path` 冻结段） | `badArgs` | 消息含 `dP/dt` |
| `ArcLength` + `rigidDiaphragm` | `unimplemented` | 消息含 `rigidDiaphragm`；`run(0)` 亦校验 |
| `ArcLength` 预测无实根（`‖r+qΔt‖=Δs`） | `badArgs` | 非零初始不平衡 + 过小 `step` / 正交方向；消息含 `‖r‖` 与 `Δs` |
| `ArcLength` 无实根 / `maxIter` 不足 | `convergence` | `test = "ArcLength"` / `"NormUnbalance"`；回滚 |
| `new MinUnbalDispNorm({})` / `dlambda1 = 0` / `Jd < 1` 或非整数 / `minLambda <= 0` / `minLambda > maxLambda` | `badArgs` | |
| `dlambda1` / `Jd` / `minLambda` / `maxLambda` 非有限 | `nonFinite` | |
| `MinUnbalDispNorm` + `Linear` 算法 | `badArgs` | 构造期 + `run(0)` + `run(1)` 均拒绝；消息含 `MinUnbalDispNorm` |
| `MinUnbalDispNorm` 不收敛 / 奇异 | `convergence` / `singular` | 回滚；`t` 不变 |
| 快照 `arcLengthPrevDu` 长度 ≠ 自由 dof 数 / 非有限 | `badArgs` / `nonFinite` | `fromJSON` / `loadBinary` 恢复期校验 |

---

## 6. 测试与关键数字（2026-12-21 实测）

模型：`Concrete01(fpc=-4, epsc0=-0.002, fpcu=-0.5, epsU=-0.02)` 单轴包络（解析：抛物线上升段
`σ=fpc(2η−η²)`（`η=ε/epsc0`）、线性下降段 `(epsc0,fpc)→(epscu,fpcu)`）。注：既有 `Steel01` 构造拒绝 `b ≤ 0`
（`badArgs`，保持不改），故软化路径用 `Concrete01`。

### 6.1 1-DOF 软化桁架（L=10, A=2；参考荷载 fx=−1 → P=−t；解析峰值 t=8 @ u=−0.02）

`ArcLength(step=0.003)` × 15 步（`NewtonRaphson(1e-10, 30)`）：

| 步 | u | t（ArcLength） | t（解析） | 残差 \|−t−N\| |
|---|---|---|---|---|
| 1 | −0.003 | 2.220000000 | 2.220000000 | 0.00e+0 |
| 5 | −0.015 | 7.500000000 | 7.500000000 | 0.00e+0 |
| 6 | −0.018 | 7.920000000 | 7.920000000 | 0.00e+0 |
| 7 | −0.021 | **7.961111111**（采样峰值） | 7.961111111 | 0.00e+0 |
| 8 | −0.024 | 7.844444444（下降段） | 7.844444444 | 0.00e+0 |
| 12 | −0.036 | 7.377777778 | 7.377777778 | 0.00e+0 |
| 15 | −0.045 | 7.027777778 | 7.027777778 | 0.00e+0 |

- 约束：每步 `|Δu| = Δs = 0.003`（误差 ≤1e-18）；`t` 先升后降（步 7 后单调下降）；理论峰值 `t=8` 在
  `u=−0.02`（步 6 与 7 之间；步 7 采样 7.961111 ≥ 步 6 的 7.92，随后下降）。
- 残差 `|P − f_int|` = 0（≤1e-15）；支座反力 `R1x = t`（≤1e-9），自由 dof 反力 ≈ 0；`iterations = [1]`×15，
  `norms = [0]`。
- **ArcLength vs DisplacementControl（同 u，`step=−0.003` ×15）**：max `|Δt|` = **8.882e-16**（断言 ≤1e-9），
  位移差 ≤1e-12。
- `ModifiedNewton` 同路径：`|Δt|` ≤1e-9，位移差 ≤1e-11。

### 6.2 2-DOF Concrete01 桁架链（L=10；A1=2, A2=1；P=(−t, −0.5t)；理论极限 t=16/3≈5.333333 @ u2=−0.02）

`ArcLength(step=0.005)` × 12 步（`NewtonRaphson(1e-9, 50)`）：

```
t = [1.29209509, 2.42275633, 3.38822212, 4.18174464, 4.79064751, 5.19030164,
     5.33055180, 5.23735459, 5.14415737, 5.05096016, 4.95776294, 4.86456573]
```

- 峰值采样在步 7（`t = 5.3305518` ≤ 16/3；理论极限 5.3333），步 8 起单调下降（`−0.0932`/步），末步 4.8645657。
- 每步残差 `max(|−t−(N1−N2)|, |−0.5t−N2|)` ≤ **2.168e-10**（tol 1e-9）；约束误差 `|‖Δu‖−Δs|` ≤ **3.469e-18**（修订后实测；残差预测项带来末位变化）。
- 失败回滚：前 6 步正常 → 第 7 步 `maxIter=1` → `Convergence`；`time / u2 / u3 / N1 / N2` 保持步 6 状态；
  换 `maxIter=50` 续跑 6 步与连续 12 步路径一致（`t`、`u2`、`u3` 差 ≤1e-9；方向延续状态保留）。

### 6.3 `MinUnbalDispNorm`（2-DOF 链，`dlambda1=0.05, Jd=5, minLambda=1e-8, maxLambda=0.3`，15 步）

增量序列：

```
Δλ = [0.05, 0.083333333, 0.138888889, 0.231481481, 0.289351852, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3]
t  = [0.05, 0.133333333, 0.272222222, 0.503703704, 0.793055556, 1.093055556, …, 3.793055556]
```

- 每步 `Δλ_{k+1} = clamp(Δλ_k·5/max(k,1), 1e-8, 0.3)`（逐步 ≤1e-12 断言）；首步 = `dlambda1`；每步迭代
  `k ∈ {3,4}`（`max k = 4`）；`maxLambda=0.3` 截断后保持 0.3。
- 残差 `max |P−f_int|` ≤ **1.332e-15**（tol 1e-9）；解析位移误差 `max(|u2−u2a|, |u3−u3a|)` = **2.602e-18**。
- 与固定步长 `LoadControl(t_final/10 × 10)` 在 `t=3.793055556` 对比：`|Δu2| = 3.469e-18`、`|Δu3| = 5.204e-18`
  （断言 ≤1e-8）；`run(15)` 与逐步 `run(1)` 结果一致（≤1e-12）。
- 线性弹性裁剪 / 符号：`Jd=1, dlambda1=0.1, minLambda=0.02`（Newton `k=2`）→ 增量
  `[0.1, 0.05, 0.025, 0.02, 0.02, 0.02, 0.02, 0.02]`；`Jd=5, dlambda1=0.01, maxLambda=0.1` →
  `[0.01, 0.025, 0.0625, 0.1, 0.1, 0.1]`；`Linear` 算法（`k=1`）：`[0.05, 0.15, …]` 按 ×Jd 增长；
  `dlambda1=-0.1` → `[-0.1, -0.05, -0.025, -0.02, -0.02]` 符号保持。
- 失败回滚：1-DOF Concrete01 上 `maxIter=1` → `convergence`（`t=0`、`u=0`、`N=0`）；`dlambda1=5` 足够迭代 →
  单步解析；`dlambda1=8.5`（越过峰值 t=8）→ `convergence` 或 `singular`、回滚 `t=0/u=0/N=0`；换
  `dlambda1=0.5, Jd=1` 继续成功（第二步增量 = `0.5/k1`）。
- 刚性隔板：xz 平面壳墙（3×3 节点、`ShellMITC4` 4 单元、顶层 `rigidDiaphragm(2, master 8, [7,9])`）上
  `MinUnbalDispNorm(0.2, Jd=2)` ×3 步：`t=0.6`、`iterations=[2,2,2]`，与 `LoadControl(0.2)` ×3 位移差 ≤1e-10；
  slave 7 与 master 8 的 `ux` 一致（≤1e-12）。

### 6.4 审查修订回归（2026-12-21 实测）

- **峰后快照恢复方向**（`arc_length_snapshot_restores_post_peak_direction`，Rust + JS）：1-DOF Concrete01
  `ArcLength(0.003)` × 12 连续参考；在 cut = **6（峰前）/ 8 / 10（峰后）** 保存 `toJSON` 与 `saveBinary`，
  恢复后新建 `ArcLength` 续算至 12 步：`max |Δt| = 0.000e+0`、`max |Δu| = 0.000e+0`（断言 ≤1e-12）；
  `fromJSON(json).toJSON() === json`、`loadBinary(bin).toJSON() === json` 逐位成立；旧快照删除
  `arcLengthPrevDu` 字段按 `null` 恢复（不报错），畸形长度（2 项 on 1 free dof）→ `badArgs`。
- **非零初始荷载**（`arc_length_nonzero_initial_load_path_and_trig`，Rust + JS）：1-DOF 弹性桁架
  （`K=200`，`P=-factor(t)`）：
  - `Path([1,2]) dt=1 useLast=true`，`step=0.01`：首步 `t=1`、`u=-0.01`、残差 `|P-f_int|=0`（≤1e-12）、
    约束 `|‖Δu‖-Δs|<1e-12`、`iterations=[1]`。
  - `Path([0.001,0.002])`，`step=1e-5`：首步 `t=1`、`u=-1e-5`、残差 0、约束误差 0。
  - 非零偏移 `Trig(zeroShift=1, factor=4, shift=0.25, period=1)`，`step=0.01` × 2 步：
    `t=[0.00682704148812011, 0.10158500177658039]`，`max |P-f_int| = 4.403e-11`（tol 1e-9）、
    `max |‖Δu‖-Δs| = 0.000e+0`。
  - `Path([0,1,2,1])`：前两段（`step=0.005`）`t=[1,2]`、`u=[-0.005,-0.01]`、残差 0；`t=3` 冻结段
    （`useLast=false`）→ `badArgs`（消息含 `dP/dt`）。
- **MinUnbal 算法约束**（`min_unbal_newton_on_nonlinear_model_rejects_linear` + JS 同名回归）：Concrete01
  1-DOF 5 步（JS 未显式给 `algorithm` → 默认 `NewtonRaphson(1e-10,30)`）：`t=[0.5,1.125,1.90625,2.8828125,3.8828125]`、
  `max residual = 4.441e-16`；显式 `Linear` → `badArgs`（JS `analysis` 构造期；Rust `run(1)` 与 `run(0)` 均拒绝）。
- **`run(0)` 校验**（`run_zero_validates_parameters_and_combinations`）：ArcLength `step=0/-/NaN/Inf`、
  `Linear`、`rigidDiaphragm` 与 MinUnbal `Linear`/非法 `Jd` 在 `steps=0` 均报对应错误；合法参数仍为空操作。
- **回滚 toJSON 逐位一致**：ArcLength 与 MinUnbal 失败步回滚后 `toJSON()` 与失败前逐位相同（Truss
  `length/dir` 查询缓存纳入 commit/revert；`Concrete01` `-0.0` 不泄漏）。
- **首步不 clamp**：`dlambda1=0.5, min=0.01, max=0.1` → 增量 `[0.5, 0.1, 0.05]`；`dlambda1=0.001, min=0.02`
  → `[0.001, 0.02, 0.02]`（Rust + JS 断言）。

### 6.5 测试清单

- Rust `crates/feajs-api/tests/m7_integrators.rs` **16 tests**：`concrete_softening_truss_arc_length_crosses_peak` ·
  `arc_length_matches_displacement_control_on_softening_path` · `arc_length_two_dof_concrete_chain_crosses_limit_point` ·
  `arc_length_failure_rolls_back_and_resumes_to_same_path` · `arc_length_modified_newton_matches_newton` ·
  `arc_length_run_zero_is_noop` · `arc_length_nonzero_initial_load_path_and_trig` ·
  `arc_length_path_segments_then_frozen_rejected` · `arc_length_snapshot_restores_post_peak_direction` ·
  `run_zero_validates_parameters_and_combinations` · `min_unbal_newton_on_nonlinear_model_rejects_linear` ·
  `min_unbal_disp_norm_adaptive_two_dof_chain` · `min_unbal_disp_norm_linear_adaptation_clamps_and_sign` ·
  `min_unbal_disp_norm_failure_rollback_and_continue` · `min_unbal_disp_norm_supports_rigid_diaphragm` ·
  `integrator_parameter_errors`；另有 `feajs-analysis::static_analysis::tests::min_unbal_step_rejects_linear_algorithm`。
- JS `tests/js/m7_integrators.test.ts` **14 tests**：同上结构的端到端（含 `new ArcLength` / `new MinUnbalDispNorm`
  构造与 `analysis` 解析、默认 `NewtonRaphson`、显式 `Linear` 拒绝、`run(0)` 校验、`a.iterations()/a.testNorms()/a.time` 诊断、
  Path/Trig 非零初始荷载、峰后 JSON/二进制快照续算）。
- 示例 `examples/arc_length_pushover.js`：1-DOF Concrete01 `ArcLength` 15 步表 + 与 DC 对照 + `MinUnbalDispNorm`
  8 步（`dlambda1=0.5, Jd=5, maxLambda=0.6` → `Δλ = [0.5, 0.6×7]`、`t=4.7`）。

---

## 7. 已知限制

1. **纯位移范数约束**：约束仅为 `‖Δu‖₂ = Δs`；不含荷载项权重（`alpha`）。荷载与位移量纲混合体系需自行缩放
   `step`。
2. **极限点附近的切线奇异**：某些采样 / 多 DOF / 数值上切线恰为零时，`K⁻¹dP/dt` 或校正求解可能返回
   `singular`（数学上切线奇异的必然行为；1-DOF 抛物线顶点用有限 `Δs` 采样可平滑越过，如本片 `Δs=0.003`
   可越过 `t=8 @ u=-0.02`，`Δs=0.002` 亦可采样并越过，浮点采样并不必然命中精确零切线）。
3. **`dP/dt = 0`**：`ConstantSeries` / 冻结荷载 / 无荷载 / `Path` 端点后冻结段 / `Trig` 窗口外 → `badArgs`；不做「退化位移方向」近似。
4. **`rigidDiaphragm`**：`ArcLength` 不支持（`unimplemented`）；`MinUnbalDispNorm` 支持。
5. **`Linear` 算法**：`ArcLength` 与 `MinUnbalDispNorm` 均拒绝（`badArgs`；后者因线性路径不检查平衡，非线性
   模型会静默不平衡）；JS `analysis("static", {integrator})` 未显式给 `algorithm` 时两者默认 `NewtonRaphson`。
6. **`ModifiedNewton` + ArcLength**：整步复用步首切线；强非线性软化步可能收敛慢或 `maxIter` 不足 → 用
   `NewtonRaphson` 或增大 `max_iter`。
7. **状态快照**：`MinUnbalDispNorm` 的自适应增量不随 save/restore 保存（`analysis` 配置本就不序列化；
   恢复后新 `analysis(...)` 从 `dlambda1` 开始）。`ArcLength` 方向状态已随 M6.5 快照序列化为
   `arcLengthPrevDu`（JSON + 二进制；旧快照缺失字段 → `null`，峰后恢复旧快照首步方向未知可能回弹）。
8. 无弧长自适应（固定 `Δs`）、无线搜索 / 弧长限制开关（`maxStep` 等）；`MinUnbalDispNorm` 的 `Jd` 语义为
   「目标迭代次数」，与 OpenSees 同名积分器的内部细节（最小非平衡位移范数归一化）无关（clean-room 简化版）。
9. **首步不裁剪**：`MinUnbalDispNorm` 首步固定 `dlambda1`，`minLambda`/`maxLambda` 仅约束后续自适应步。
10. **NormDispIncr 假收敛风险**：`MinUnbalDispNorm` 复用 `NewtonRaphson` / `ModifiedNewton` 的位移增量判据
    `‖Δu‖₂ < tol`，宽松 `tol` 或 `ModifiedNewton` 复用切线时可能残差仍大却判收敛，并因迭代数偏小放大下一步；
    建议收紧 `tol`（≤1e-9）或改用残差判据的 `ArcLength`（见 §4.2）。

---

## 8. 验证记录

见 `docs/MILESTONE-M7.md` §4（fmt / clippy / cargo test / wasm release / vitest / examples / E2E / docs / site
grep 实测数字）与 `docs/00-开发路径.md` §3k。
