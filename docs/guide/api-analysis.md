# API · 分析（`analysis` · `Analysis` · solvers）

## `m.analysis(kind, opts?)` → `Analysis`

```js
const a = m.analysis("static", { solver: "bandSPD" });
```

| 选项 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `kind` | `"static"` | — | M1 仅此一种；其他值 → `unimplemented` |
| `opts.solver` | string | `"bandGeneral"` | 线性解法器，可选值见下表 |
| `opts.integrator` | `LoadControl` \| `DisplacementControl` \| `ArcLength` \| `MinUnbalDispNorm` | `new LoadControl({ stepSize: 1 })` | 荷载控制：每步 `t += stepSize`；位移控制：每步受控 dof `+= step`、`t` 由平衡解出（**M2-03**）；弧长法：`‖Δu‖₂ = Δs` 越过软化/极限点（**M7-01**）；自适应荷载步：`Δλ` 按上一步迭代次数调整（**M7-01**） |
| `opts.algorithm` | `Linear` \| `NewtonRaphson` \| `ModifiedNewton` \| `NewtonLineSearch` \| `Broyden` \| `BFGS` \| `KrylovNewton` | 普通静力 `new Linear()`；`ArcLength` / `MinUnbalDispNorm` 未指定时默认 `NewtonRaphson({ tol: 1e-10, maxIter: 30 })` | 线性一次求解，或 6 种非线性迭代算法（**M7-04** 新增 4 种，见下）；`ArcLength` / `MinUnbalDispNorm` 显式 `Linear` → `badArgs`；**`ArcLength` 仅支持 `NewtonRaphson` / `ModifiedNewton`**（四种新算法 + `ArcLength` → `badArgs`） |

> `opts.numberer` / `opts.constraints`：未实现 → `unimplemented`（不会静默忽略）。
> **未知选项键**（不在 `solver` / `integrator` / `algorithm` / `numberer` / `constraints`，以及仅 transient 的 `dt` 之内）→ `FeaError("badArgs")`（不看值是否为 `undefined`，一律拒绝）。
> 未知 solver 字符串 / 未知 `integrator` / `algorithm` 类型 → `FeaError("badArgs")`；
> 已知但未实现（如静力/时程其它项）→ `unimplemented`；`DisplacementControl`（M2-03）· `Newmark`（M3-01）· `HHT` / `TRBDF2`（M3-05）· `GeneralizedAlpha` / `ExplicitDifference`（M7-05）· `ArcLength` / `MinUnbalDispNorm`（M7-01）· `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`（M7-04，静力）已支持（见下）。

```js
const a = m.analysis("static", {
  solver: "bandGeneral",
  integrator: new LoadControl({ stepSize: 0.5 }),  // 每步 t += 0.5
  algorithm: new Linear(),
});
```

**M1 的分析语义**（= OpenSees 的 `Static` + `LoadControl` + `Linear` + plain 编号）：

- 每 `run(1)` 一步：伪时间 `t += stepSize`（默认 `1`）；施加 `P(t) = pattern_factor · series.factor_at(t) · p_load`；
  解一次线性方程（`iterations = [1]`），提交状态。
- **时间序列**决定荷载随 t 怎么变（OpenSees 实测，`tests/golden/L1_multistep.json`）：

  | 序列 | `factor(t)` | 3 步的位移（单杆，u₁ = 1.0） |
  |---|---|---|
  | `new LinearSeries()`（**默认**，`factor` 默认 1） | `factor · t` | `[1, 2, 3]` |
  | `new ConstantSeries()` | `factor`（恒定） | `[1, 1, 1]` |
  | `new LinearSeries({ factor: 2 })` | `2 t` | `[2, 4, 6]` |

  ```js
  const p = m.plainPattern(new ConstantSeries());          // 或 m.plainPattern(new LinearSeries({ factor: 1 }))
  const a = m.analysis("static");
  a.run(1);  // t=1
  a.run(1);  // t=2 …
  ```

  `LoadControl({ stepSize: 0.5 })` × 3 步 → `t = 0.5, 1.0, 1.5`，单杆位移 `u = 0.5, 1.0, 1.5`（OpenSees 探针实测）。

### solvers

| `solver` | 实现（faer 0.24） | 备注 |
|---|---|---|
| `"bandGeneral"`（默认） | 稀疏 LU（+AMD 排序） | 通用 |
| `"sparseGeneral"` | 同 sparse LU | |
| `"bandSPD"` / `"profileSPD"` | 稀疏 LLT（对称时）；否则/失败 → 回退 sparse LU | 用于对称正定 |
| `"sparseSYM"` | 同上（LLT → 回退 LU） | |
| `"fullGeneral"` | 稠密 partial-pivoting LU | 小模型 / 对照用 |
| `"diagonal"` | 对角（自写） | 仅对角占优的简单情形 |

> 6 种直接法在 Example 1.1 与 3D 桁架上结果一致到 1e-12（见 `tests/golden/*.json`）。
> 奇异系统（约束不足等）→ `FeaError("singular")`，状态（位移与 `time`）保持在上一个收敛步。

## `Analysis`

### `a.run(steps)` → `RunResult`

```js
const res = a.run(1);
// { ok: true, steps: 1, iterations: [1], norms: [‖u‖], time: 1 }
```

| 字段 | 类型 | 说明 |
|---|---|---|
| `ok` | `true` | 失败会直接抛 `FeaError`（不会返回 `ok:false`） |
| `steps` | `number` | 本次实际完成的步数 |
| `iterations` | `number[]` | 本次 `run` 每步的迭代次数（Linear 算法 = 每步 1） |
| `norms` | `number[]` | 本次 `run` 每步收敛测试的最终范数（定义见下方「诊断」；M3-04）：`ArcLength` / `DisplacementControl` 为残差 `‖R_free‖₂`；`LoadControl` / `MinUnbalDispNorm` + 既有 Newton 为 `‖Δu‖₂`、+ M7-04 新算法为 `‖αΔu‖₂`（隔板路径 `‖T αΔu_r‖₂`）；`Linear` 为 `‖u_free‖₂` |
| `time` | `number` | 当前伪时间 t（每步 `+= stepSize`） |

`a.run(n)` = 连续 `n` 步（t 每步 `+stepSize`，默认 1）。默认 `LinearSeries` 下线性体系里 `run(1)` 两次 ⇒ 位移/反力翻倍；
若 `ConstantSeries` ⇒ 每步都是同一个平衡解。`run` 参数必须是**非负整数**（`NaN/Inf` → `nonFinite`；负数/小数 → `badArgs`）。

### 诊断：`a.iterations()` · `a.testNorms()` · `a.time`（M3-04）

```js
const a = m.analysis("transient", { dt: 0.05 });
a.iterations();   // [] —— 还没跑
const res = a.run(3);   // res.iterations / res.norms = 本次 run 的切片
a.iterations();   // [1, 1, 1]   自创建以来每个成功步的迭代次数（多次 run 累积）
a.testNorms();    // [‖Δu₁‖, ‖Δu₂‖, ‖Δu₃‖]  每步收敛测试的最终范数（多次 run 累积）
a.time;           // 0.15 = 当前模型时间（与最近一步的 res.time 相同）
```

| 方法 / 属性 | 返回 | 说明 |
|---|---|---|
| `a.iterations()` | `number[]` | 每个成功步的迭代次数（`Linear` 恒 1；`NewtonRaphson` 线性弹性步 = 2；失败步不计入） |
| `a.testNorms()` | `number[]` | 每步收敛测试的最终范数：时程 / `LoadControl` 或 `MinUnbalDispNorm` + 既有 Newton = 最终 `‖Δu‖₂`（`NormDispIncr`）；+ M7-04 新算法 = 最终 `‖αΔu‖₂`（隔板路径 `‖T αΔu_r‖₂`，同一判据）；静力 `Linear` = 该步解出的 `‖u_free‖₂`；`DisplacementControl` 与 `ArcLength` = 最终残差 `‖R_free‖₂`（`NormUnbalance`） |
| `a.time` | `number` | 当前模型时间（`m.setTime()` / `loadConst({ time })` 也会反映） |

> `res.iterations` / `res.norms` 是**本次 `run`** 的切片；`a.iterations()` / `a.testNorms()` 是**自 Analysis 创建以来**的累积历史。
> 诊断值只读、不影响求解；**按成功步**累积：`a.run(n)` 中途失败时，已经成功的步仍计入历史（与 `recorder` 的记录条数一致），失败的那一步不计。

## 位移控制（`DisplacementControl`，M2-03）

```js
import { DisplacementControl, NewtonRaphson } from "fea.js";

const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "rz", step: 2e-5 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 20 }),
});
const r = a.run(1);   // 受控 dof 位移 +2e-5；r.time = 荷载因子（≈ 反弯矩）
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `node` | `Node` | 受控节点（`Node` 句柄；数字 tag → `badArgs`） |
| `dof` | `string` \| `number` | dof 名（按 `ndm/ndf` 表，2D 框架：`"ux"` / `"uy"` / `"rz"`）或 **1-based** 序号 |
| `step` | `number` | 每步位移增量，有限且 `≠ 0` |

- 语义：每步受控 dof `位移 += step` 后固定；用**增广 Newton**（未知量 = 自由 dof 增量 + 荷载因子增量 `Δt`）
  同时平衡 `R_g = P(t) − f_int,g(u)`（含受控 dof 行）；收敛判据 `‖R‖₂ < tol`（`NormUnbalance`）；
  收敛后 `t` 提交为新的伪时间，`r.time` 返回它。
- `P(t) = Σ pattern_factor · series.factor_at(t) · p_load`，`dP/dt = Σ pattern_factor · series.factor_rate(t) · p_load`；
  默认 `LinearSeries` → `P = t·p_load`，所以 **`t` 就是荷载因子**（外加参考荷载的倍数）。
- 算法：须为非线性算法（`NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）；**`new Linear()` + DC → `badArgs`**（位移控制需要迭代）。
- 不收敛（`maxIter` 用完）或奇异 → 回滚位移/材料/`time` → `convergence` / `singular`。
- 新算法（M7-04）在 DC 上使用增广系统 `(非受控自由 dof 增量, t)` 的迭代（`‖R_free‖₂ < tol`）；`Broyden` / `BFGS` 的 `H` 每步以当前切线逆重置，并采用不假设对称的通用更新（见下「M7-04 四种收敛算法」）。

> 示例：`examples/moment_curvature.js`（纤维截面 + `ZeroLengthSection` + 轴压 + 30 步 DC）。
> 完整公式见 [`docs/specs/M2-03-fiber-section-moment-curvature.md`](../specs/M2-03-fiber-section-moment-curvature.md) §4。

## 弧长法（`ArcLength`，M7-01）

```js
import { ArcLength, NewtonRaphson } from "fea.js";

const a = m.analysis("static", {
  integrator: new ArcLength({ step: 0.003 }),   // 位移范数约束 ‖Δu‖₂ = Δs
  algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
});
const r = a.run(1);   // r.time = 荷载因子（越过峰值后可下降）；r.norms[0] = 最终 ‖R_free‖₂
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `step` | `number` | 弧长半径 `Δs > 0`（有限）；每步自由 dof 位移增量 2-范数 `‖Δu‖₂ = Δs` |

- 每步从当前收敛状态出发，自由 dof 位移增量满足 `‖Δu‖₂ = Δs`（**位移范数**柱面弧长，无额外荷载权重参数）。
- 预测：步首 `R0 = P(t0) − f_int(u0)`、`q = K⁻¹ dP/dt`、`r = K⁻¹ R0`；`r = 0`（如 `P(0)=0` 的 Linear 荷载）
  用 `Δu_pred = q·sign·Δs/‖q‖`（首步 `+1`，之后延续上一步位移方向）；`r ≠ 0`（`Path` / 非零偏移 `Trig` 等
  非零初始荷载）解约束二次方程 `‖r + q·Δt‖ = Δs` 取与上一步方向一致的根。校正解 `K δu_r = R`、
  `K δu_q = dP/dt`，由约束二次方程确定 `δt`（两实根中取与当前 `Δu` 方向一致者）。
- 收敛判据 `‖R_free‖₂ < tol`（与 `DisplacementControl` 相同的 `NormUnbalance`）；`r.norms` 记录最终残差
  `‖R_free‖₂`。每步至少 1 次校正（线性弹性步 `iterations = [1]`）；收敛后写反力并提交。
- 需要非零 `dP/dt`（默认 `LinearSeries` 参考荷载；`ConstantSeries` / `loadConst` 冻结 / 无荷载 / `Path` 端点后
  冻结段 / `Trig` 窗口外 → `badArgs`）。
- 算法**仅支持 `NewtonRaphson` / `ModifiedNewton`**（**未显式给 `algorithm` 时默认 `NewtonRaphson`**；显式
  `new Linear()` → `badArgs`，在 `analysis(...)` 构造期即报错）。**M7-04 四种新算法（`NewtonLineSearch` /
  `Broyden` / `BFGS` / `KrylovNewton`）+ `ArcLength` → `badArgs`**（`analysis` 构造期 / Rust `run(0)` 均拒绝，
  消息 `ArcLength supports only NewtonRaphson/ModifiedNewton`）：既有预测-校正路径逐步解约束二次方程，
  多 DOF 下严格保持 `‖Δu‖₂ = Δs`；**不支持** `rigidDiaphragm` / `equalDOF` / `rigidLink`（`unimplemented`）。
- 极限点附近若切线恰为数值零，求解可能报 `singular`（用有限 `Δs` 采样通常可越过，如 1-DOF `Δs=0.003`）。
- `run(0)` 仍校验 `step` / 算法 / 主从约束（`rigidDiaphragm` / `equalDOF` / `rigidLink`）（错误码同 `run(1)`）；合法参数下为空操作。
- 失败（无实根 / `maxIter` 不足 / 奇异）→ 回滚到上一收敛步（位移 / 材料 / `time` / 方向状态）→
  `convergence` / `singular`；可换 `maxIter` 或更小 `step` 继续（方向延续保留）。
- 峰后 `toJSON()` / `saveBinary()` 快照会保存方向状态 `arcLengthPrevDu`；恢复后新建 `ArcLength` 继续沿原分支
  （峰后恢复不再回弹）。旧快照缺该字段时按空方向恢复（首步方向未知，可能回弹）。
- 示例：`examples/arc_length_pushover.js`（Concrete01 受压软化桁架 15 步越过峰值，与位移控制对照）。

## 自适应荷载步（`MinUnbalDispNorm`，M7-01）

```js
import { MinUnbalDispNorm, NewtonRaphson } from "fea.js";

const a = m.analysis("static", {
  integrator: new MinUnbalDispNorm({ dlambda1: 0.05, Jd: 5, minLambda: 1e-8, maxLambda: 0.3 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});
a.run(15);   // 每步 t += Δλ；下一步 Δλ 按上一步迭代次数 k 自适应
```

| 选项 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `dlambda1` | `number` | — | 首步荷载增量（有限、非 0；负值允许 → 符号保持） |
| `Jd` | `number` | `5` | 目标迭代次数（整数 `>= 1`） |
| `minLambda` | `number` | `1e-8` | 增量绝对值下限（`> 0`） |
| `maxLambda` | `number` | `1e6` | 增量绝对值上限（`>= minLambda`） |

- 每步以 `t_new = t + Δλ` 施加 `P(t_new)`，按 LoadControl 式 Newton 求平衡；收敛判据 `‖Δu‖₂ < tol`
  （`NormDispIncr`），`r.norms` 记录最终 `‖Δu‖₂`。
- 算法须为非线性算法（`NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` /
  `KrylovNewton`）；**未显式给 `algorithm` 时默认 `NewtonRaphson({ tol: 1e-10, maxIter: 30 })`**；
  显式 `new Linear()` → `badArgs`（构造期即拒绝：线性一次求解不检查平衡，非线性模型会静默输出不平衡状态）。
- 成功步后：`Δλ_next = sign(Δλ) · clamp(|Δλ| · Jd / max(k, 1), minLambda, maxLambda)`，`k` = 该步迭代次数
  （`k > Jd` 缩步、`k < Jd` 增步）。**首步固定为 `dlambda1`（不裁剪）；`minLambda` / `maxLambda` 仅约束后续步**。
  自适应状态跨 `run(1)` 调用持久；新建 `analysis(...)` 重置为 `dlambda1`。
- **注意 `NormDispIncr` 判据**：判据是位移增量 `‖Δu‖₂ < tol` 而非残差；`tol` 过松或 `ModifiedNewton` 复用旧切线时
  可能出现「增量小但残差大」的假收敛，并让基于迭代次数的自适应步长放大下一步。建议收紧 `tol`（如 `1e-9` 或更小）；
  强非线性/自动化分析可改用有残差判据的 `ArcLength`。
- 支持 `rigidDiaphragm` / `equalDOF` / `rigidLink`（复用既有隔板 Newton 路径）；快照不保存自适应 `Δλ` 状态（恢复后从 `dlambda1` 开始）。
- 不收敛 / 奇异 → 回滚（位移 / 材料 / `time` 不变）→ `convergence` / `singular`；换更小 `dlambda1` 可继续。
- 示例：`examples/arc_length_pushover.js` 第 3 节（上升段自适应步 + `Δλ` 打印）。

### `PlainPattern.eleLoad(elRef, opts)` — 单元荷载（**M4-01 / M4-02 / M4-03**）

```js
const p = m.plainPattern(new ConstantSeries());
p.nodalLoad(n3, { fx: 1 });
p.eleLoad(quad, { type: "bodyForce", values: [0, -1] });              // 2D 单位体积力 [bx, by]
p.eleLoad(quad, { type: "surfaceLoad", edge: 2, values: [0, -2] });   // 2D：1-based 边号；面力（乘厚度）
p.eleLoad(brick, { type: "bodyForce", values: [0, 0, -1] });          // 3D 单位体积力 [bx, by, bz]
p.eleLoad(brick, { type: "surfaceLoad", face: 2, values: [0, 0, -2] });// 3D：1-based 面号 1..6；单位面积力
p.eleLoad(shell, { type: "bodyForce", values: [0, 0, -1] });          // 壳：h·∫Nᵀ b dA
p.eleLoad(shell, { type: "surfaceLoad", values: [1, 0, 0] });         // 壳：整面（省略 edge/face → 1）= face: 1
```

- 等价节点荷载由单元换算：体荷载 `∫Nᵀ b dV`；边/面荷载 `∫Nᵀ t̄ dS`（2D 乘厚度；边 k = 局部节点 k→k+1，
  循环；quad/SSPquad 1..4、tri31 1..3；3D 面号见下方），换算后追加为该模式的节点荷载条目，因此与
  `nodalLoad` 完全同路：`P(t) = pattern_factor · series.factor_at(t) · (p_nodal + p_eleLoad)`，
  `loadConst` 冻结 / `setTime` / `loadAndRate` / `load_p_into` / `DisplacementControl` 全部一致。
- **`edge` 与 `face` 同义且互斥**：2D 用 `edge`（1-based 边号），3D 用 `face`（1-based 面号）；
  两者也可互换（`face` 在 2D、`edge` 在 3D 视作同义别名），但同时给或都不给 → `badArgs`。
- 3D 面号（`Brick` / `SSPbrick`，底面 1-2-3-4 从 +z 看 CCW、顶面 5-6-7-8 正上方）：
  1 = 1-2-3-4（z 底）、2 = 5-6-7-8（z 顶）、3 = 1-2-6-5、4 = 2-3-7-6、5 = 3-4-8-7、6 = 4-1-5-8。
  数值为**全局坐标单位面积力**（`[tx, ty, tz]`），由 2×2 Gauss 面内积分 `∫Nᵀ t dA` 得到等价节点力。
- 校验：索引非整数 / `< 1` / 单元越界 → `badArgs`；`values` 长度 ≠ `ndm` → `badArgs`；非有限值 →
  `nonFinite`；`bodyForce` 带 `edge`/`face` → `badArgs`；不支持的单元（`Truss` / 梁等）→ `unimplemented`；
  `elRef` 非 `ElementRef` → `badArgs`。
- 支持单元：`FourNodeQuad` / `Tri31`（2D，M4-01）· `SSPquad`（2D 单点稳定化）· `Brick` / `SSPbrick`（3D，M4-02）·
  `ShellMITC4`（壳，M4-03）：`bodyForce`（单位体积力 `[bx,by,bz]`，`h·∫Nᵀ b dA`）与整面 `surfaceLoad`
  （`[tx,ty,tz]`，`∫Nᵀ t dA`）。对 `ShellMITC4`，`surfaceLoad` 可省略 `edge` 与 `face`（默认整面 `1`）；
  显式给 `face: 1` / `edge: 1` 等价；同时给两者 → `badArgs`；给 `face/edge ≠ 1` 或 `< 1` → `badArgs`；
  `values` 长度仍必须 = 3、有限（→ `nonFinite`）。
- 注意：`SSPquad` / `SSPbrick` 的体荷载节点权与 OpenSees 3.8 同款（矩形/长方体上与 `∫N b dV` 一致；
  畸变单元上可能与 2×2 Gauss 精确积分有差异，详见 spec §3.3/§7）；`Brick` 为 2×2×2 Gauss 精确积分。

### 刚性隔板 `m.rigidDiaphragm(opts)` — 静力约束（**M4-03**）

```js
import { ElasticMembranePlateSection, ShellMITC4 } from "fea.js";
const m = new Model({ ndm: 3, ndf: 6 });
// ... 节点 1..9（xz 平面墙，y=0），单元 1..4（ShellMITC4），底边节点 1,2,3 固定 ...
m.rigidDiaphragm({ direction: 2, master: n8, nodes: [n7, n9] });  // 法向 y（xz 平面）：约束从节点 ux/uz/ry
const a = m.analysis("static", { solver: "bandGeneral" });
const res = a.run(1);                     // 主从变换 K_r = Tᵀ K T, P_r = Tᵀ P；u = T u_r
```

- `direction`：平面**法向轴** `1 | 2 | 3`（或 `"x" | "y" | "z"`）：`1` = yz 平面、`2` = xz 平面、`3` = xy 平面。
  模型必须 `ndm = 3, ndf = 6`（否则 `badArgs`）；方向非法 / NaN/Inf → `badArgs` / `nonFinite`。
- `master` 真实 `Node` 句柄；`nodes` 非空真实 `Node` 句柄数组（slave 列表；不含 master、不重复、跨隔板不重复；句柄经 `instanceof` 注册类 + 原型 getter 校验，拒 `{__wbg_ptr:1,…}` 鸭子对象）。
- 同平面校验：所有 slave 沿法向轴的坐标须与 master 相等（容差 `1e-9 · max(1, 尺度)`）；否则 `badArgs`
  （消息含 `plane` / 不共面提示）。
- 主从小转动运动学（`dir=3` 为例）：`ux_s = ux_m − (y_s−y_m) rz_m`、`uy_s = uy_m + (x_s−x_m) rz_m`、
  `rz_s = rz_m`；`dir=2`：`ux_s = ux_m + (z_s−z_m) ry_m`、`uz_s = uz_m − (x_s−x_m) ry_m`、`ry_s = ry_m`；
  `dir=1`：`uy_s = uy_m − (z_s−z_m) rx_m`、`uz_s = uz_m + (y_s−y_m) rx_m`、`rx_s = rx_m`。其余 dof 自由。
- 求解：保留自由度 = 未固定的非从 dof；固定 dof 仍消去；`K_r = Tᵀ K T`、`P_r = Tᵀ P`；解 `u_r` 后
  `u = T u_r`。支持静力 LoadControl / MinUnbalDispNorm 的 `Linear` / `NewtonRaphson` / `ModifiedNewton` 及
  M7-04 四种新算法（在投影空间 `u_r` 上迭代：`r = Tᵀ(P − f_int)`、`J = TᵀKT`，收敛范数为完整
  `‖T αΔu_r‖₂`）；Newton 每轮先解 `K_r Δu_r = Tᵀ(P − f_int)`、更新 `u`，再判 `‖Δu‖₂ < tol`
  （`NormDispIncr`，与无隔板一致：线性弹性步 `iterations = [2]`；极小荷载仍求解一次得非零位移，不会提前
  按力残差早退）；失败同样回滚到上一收敛步。
- 支持多隔板/多层（slave 可同时是另一隔板 master 时递归展开）；主节点部分 dof 可再 `fix`（该 dof 在
  从节点线性组合中视为 0）；从节点被隔板约束的 dof 若已 `fix` → 求解时 `badArgs`。
- `m.reactions()`：全部 dof 写 `f_int − P`（固定 dof = 支座反力，从 dof = 约束反力；主节点对应 dof 为
  从节点约束力之和，与从节点约束力自平衡）；总反力和 = −总外载。
  `m.systemMatrix()` 仍返回**未凝聚**完整 `K`（`n = 节点数 × 6`）。
- **不支持**：`analysis("transient", …)` 遇隔板 → 运行返回 `unimplemented`（消息含 `rigidDiaphragm`）；
  `DisplacementControl` 遇隔板 → `unimplemented`（消息含 `DisplacementControl`）；不做 `Plain` 处理器忽略约束的兼容。

### 等自由度与刚性连接 `m.equalDOF` / `m.rigidLink` — 静力约束（**M7-09**）

```js
m.equalDOF(n2, n3, [1, 2, 3]);         // 从节点 n3 的 dof 1,2,3（1-based）= 主节点 n2 的同号 dof
m.rigidLink("bar", n2, n3);            // 刚杆：从节点平动 = 主节点，转动不约束
m.rigidLink("beam", n2, n3);           // 刚梁：2D ux_s = ux_m − Δy·rz_m、uy_s = uy_m + Δx·rz_m、rz_s = rz_m；3D u_s = u_m + θ_m × Δx、θ_s = θ_m
const res = m.analysis("static", {}).run(1);   // 与隔板同一主从变换 K_r = TᵀKT、P_r = TᵀP、u = T u_r
```

- **`m.equalDOF(master, slave, dofs)`**：`dofs` 为 **1-based** 整数数组（非空、每项 `1..=ndf`、同一调用内不重复）；`master` / `slave` 真实 `Node` 句柄、`master != slave`。错误：缺失 / 非句柄 / 非数组 / 空 / 非数 / 字符串 / 非整数 / 越界 → `badArgs`（消息含 `1-based`、`1..=ndf`）；`NaN`/`±Infinity` → `nonFinite`；节点不存在 / 自约束 / 重复 dof → `badArgs`。
- **`m.rigidLink(type, master, slave)`**：`type` ∈ `"bar"` / `"beam"`（非字符串 / 未知 → `badArgs`）；`"beam"` 仅 `ndm=2, ndf=3`（2D）或 `ndm=3, ndf=6`（3D），其它（含 `ndf=2` 无转动、`(3,3)`）→ `badArgs`；`"bar"` 对任意合法 `(ndm, ndf)` 生效（平动 `ux,uy` / `ux,uy,uz` / `ux,uy`，转动不约束）。
- **同一从 dof 只允许一条约束**：`equalDOF` 之间、`equalDOF` ↔ `rigidLink`、与 `rigidDiaphragm` 的从 dof **双向**冲突 → 创建期 `badArgs`（消息含 `already constrained`）；不同从 dof / 不同从节点可分别约束；主节点可同时是另一约束的从节点（链 `A←B←C`，由 `resolve` 递归展开）；环 → 求解期 `badArgs`（消息含 `cyclic`）；主 dof 固定 → 从 dof 约束为 0；从 dof 已固定 → 求解期 `badArgs`（消息含 `fixed (conflicting constraints)`）；失败调用不改状态。
- **支持范围（与 `rigidDiaphragm` 同集合）**：静力 `LoadControl`（`Linear` / `NewtonRaphson` / `ModifiedNewton` / 四种新算法）与 `MinUnbalDispNorm`；`DisplacementControl` / `ArcLength` / 全部时程积分器（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（消息含 `rigidDiaphragm/equalDOF/rigidLink`）。
- `m.reactions()` 仍为全部 dof 的 `f_int − P`（从 dof 与主节点被约束方向为约束力，总反力平衡外载）；`m.systemMatrix()` 仍为未凝聚完整 `K`；副本 `toJSON()` 增 `equalDofs` / `rigidLinks`（旧快照缺字段按空列表兼容，畸形恢复 → `badArgs`）；示例 `examples/constraints_equal_dof_rigid_link.js`。
- **罚函数法（M7-15，可选）**：`m.equalDOF(master, slave, dofs, opts?)` / `m.rigidLink(type, master, slave, opts?)` 的第 4 参数 `opts = { method?: "transformation" \| "penalty", alpha?: number }`（省略/`undefined`/`null`/`{}` → 变换法；`method:"penalty"` 时 `alpha` 缺省 `1e8`，须有限且 `> 0`：`<=0`/字符串/布尔/对象/数组 → `badArgs`，`NaN`/`±Infinity` → `nonFinite`；未知键/数组/非对象/未知 method/仅变换法却带 `alpha`/多余实参 → `badArgs`；失败不改状态）。约束行 `g = bᵀu`（equalDOF/bar `u_s[d] − u_m[d]`；beam 2D `ux_s − ux_m + Δy·rz_m`、`uy_s − uy_m − Δx·rz_m`、`rz_s − rz_m`；beam 3D `u_s − u_m − θ_m × Δx`、`θ_s − θ_m`；链各行独立），`f_pen = α g b`、`K_pen = α b bᵀ`（注入切线/残差/反力装配；`reactions()` 含罚力）。**不可与变换法约束或 `rigidDiaphragm` 混用**（双向 `badArgs`，`cannot mix`）；纯 penalty 模型走自由 dof 路径：静力 `LoadControl` 7 算法 / `MinUnbalDispNorm` / `DisplacementControl`（`Linear` 除外）/ `ArcLength`（`NewtonRaphson`/`ModifiedNewton`）支持；`transient`（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（消息含 `penalty`）；快照仅 penalty 条目追加 `method:"penalty"` + `alpha`（变换法条目字节不变；严格校验）；示例 `examples/penalty_constraints.js`。

### 规定节点位移时程 `m.imposedMotion(opts)` — 静力 `LoadControl`（**M7-10**）

```js
// 支座沉降：固定端节点 1 的 ux（dof 1，1-based）按 0.01·t 下沉；其余自由度照常求解
m.imposedMotion({ node: n1, dof: 1, series: new LinearSeries({ factor: 0.01 }) });
const res = m.analysis("static", {}).run(3);   // t=3：u1 = 0.03；反力 = f_int − P（全 dof）
n1.disp();                                     // 规定 dof = series(t_new)
m.reactions();                                 // 规定 dof 反力非零且平衡

// 悬臂梁支座转动（Trig）/ 循环位移（Path）/ 非固定 dof（节点 2 的 uy 也允许）
m.imposedMotion({ node: base, dof: 3, series: new Trig({ tStart: 0, tEnd: 100, period: 4, factor: 0.01 }) });
m.imposedMotion({ node: n2, dof: 1, series: new Path({ dt: 1, values: [0, 0.02, 0, -0.02], useLast: true }) });
```

- **选项**：`{ node: Node, dof: number, series }`；`node` 真实 `Node` 句柄；`dof` **1-based** 整数值 `1..=ndf`（固定与未固定 dof 均可：未固定 dof 视为约束 dof、不进自由表）；`series` = `LinearSeries` / `ConstantSeries` / `Path` / `Trig`（复用 `uniformExcitation` 的序列解析）。未知键 / 缺键 / 非对象 / 裸 Node 句柄 / 非法 `series` → `badArgs`；`dof` 非数 / 字符串 / 布尔 / `null` / 小数 / 越界 → `badArgs`（消息含 `1-based`、`1..=ndf`）；`NaN`/`±Infinity` → `nonFinite`；失败调用不改状态。
- **语义**：每步末 `t_new = t_old + stepSize` 令该 dof 位移 = `series.factor_at(t_new)`（`disp == dispCommit == series(t_new)`）；其余自由 dof 按平衡求解（线性 `K_ff u_f = P_f − K_fc u_c`；Newton 迭代只在自由 dof）；`f_int` 在含规定位移的完整位移上装配，`reactions()` 仍为全 dof `f_int − P`（无外载时 `ΣR = 0`）。等效支座沉降 / 规定位移（如轴向杆两端沉降 `N = EA·(u2 − u1)/L`、梁转动沉降 `M = 3EIθ/L`、刚体平动/转动零内力）。
- **t=0 初始状态**：创建成功即 `disp = dispCommit = series(0)`（`Path` 首值、`Constant` 常数立即生效；`Linear` 为 0），**不求解、不改反力、不更新单元状态**；首步按 `t_new = stepSize` 求解。`loadConst` 不影响规定位移（始终按 `t_new` 求值）。
- **校验与互斥**：节点不存在 / `dof >= ndf` / 重复 `(node, dof)` / 该 dof 已是 `rigidDiaphragm`·`equalDOF`·`rigidLink` 的从 dof → `badArgs`（消息含 `already constrained`）；模型存在任意主从约束 → `unimplemented`；已有 imposedMotion 时再创建 `rigidDiaphragm`/`equalDOF`/`rigidLink` → `unimplemented`；`series` 初值或步内 `t_new` 非有限 → `nonFinite`（步内回滚）。
- **支持范围**：仅静力 `LoadControl`（`Linear` / `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）；`DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` / 全部时程积分器（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（消息含 `imposedMotion`，入口前置、状态不变）。
- **快照**：`toJSON()` 增 `imposedMotions: [{node, dof, series}]`（`dof` 0-based；`series` 为 `Linear`/`Constant`/`Path`/`Trig` 格式；位于 `rigidLinks` 之后、`patterns` 之前）；二进制新增 `ImposedMotion` 记录；旧快照缺字段/缺记录 → 空列表兼容；畸形 → `badArgs`（含 `imposedMotions[i]` 路径）；恢复不重放 `series(time)`（保留 `disp`/`dispCommit`，往返逐字节、中途恢复续算与连续逐字节一致）；自定义 `TimeSeries` 快照 `unimplemented`。示例 `examples/imposed_motion.js`。

## 读结果（成功 `run` 之后）

```js
n4.disp();              // Float64Array(ndf)   节点位移
m.reactions();          // Float64Array(n·ndf) 支座反力（节点 tag 升序）
e1.axialForce();        // number             杆轴力（受拉为正）
e1.force();             // Float64Array(2·ndf) 单元杆端力
e1.stress();            // 连续体：2D 各 GP [σ11,σ22,τ12]（quad 12 / tri31 3 / SSPquad 3）；
                        //         3D Brick 48（8 GP×6）/ SSPbrick 6（单 GP）；
                        //         壳 ShellMITC4 24（4 GP×6：[N11,N22,N12,M11,M22,M12]）
e1.strain();            // 连续体：2D 各 GP [ε11,ε22,γ12]；3D [ε11,ε22,ε33,γ12,γ23,γ31]；
                        // 壳：4 GP × [ε11,ε22,γ12,κ11,κ22,κ12]
m.systemMatrix();       // { n, values, rowIndices, colIndices } 全局切线刚度 COO
```

- `m.reactions()`：长度 = `节点数 × ndf`；顺序 = 节点 tag 升序 × `[ux, uy, (uz), rx, …]`。
  固定 dof 上 = 支座反力；自由 dof 上 ≈ 0（数值误差 ~1e-14）。有主从约束（`rigidDiaphragm` / `equalDOF` / `rigidLink`）时全部 dof 仍为
  `f_int − P`：从节点受约束 dof 上为约束反力，主节点对应 dof 为从节点约束力之和（自平衡）；总反力仍满足平衡。
  有 `imposedMotion`（M7-10）时同样为全 dof `f_int − P`：规定 dof 上为反力（非零且平衡），其余自由 dof ≈ 0。
- 平衡检查：`Σ reactions + Σ applied loads = 0`。

## 动力时程（`transient`，M3-01 · M3-05 · M7-05）

```js
const a = m.analysis("transient", {
  dt: 0.05,                                       // 必填：时间步（> 0）
  integrator: new Newmark({ gamma: 0.5, beta: 0.25 }),   // 可省略（默认 0.5 / 0.25 平均加速度法）
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),  // 可省略（默认 Linear）
});
const res = a.run(1);   // 1 步：t += dt；res = { ok, steps, iterations, time }
```

| 入口 | 说明 |
|---|---|
| `new Newmark({ gamma?, beta? })` | 默认 `0.5, 0.25`；getters `gamma beta kind="Newmark"`。校验：有限 → 否则 `nonFinite`；`beta > 0`、`gamma ≥ 0` → 否则 `badArgs` |
| `new HHT({ alpha? })`（M3-05） | HHT-α；`alpha ∈ [0, 1]` 默认 `0.9`（`alpha = 1` ≡ 平均加速度法 / Newmark）；getters `alpha kind="HHT"`；非有限 → `nonFinite`，越界 / 未知键 → `badArgs` |
| `new TRBDF2()`（M3-05） | TRBDF2（无选项；传任何键 → `badArgs`）；getter `kind="TRBDF2"` |
| `new GeneralizedAlpha({ rhoInf?, alphaM?, alphaF?, gamma?, beta? })`（M7-05） | 广义-α（Chung–Hulbert 1993）。默认 `rhoInf=1`（`alphaM=alphaF=0.5, gamma=0.5, beta=0.25`，线性问题 ≡ `Newmark(0.5,0.25)`，非线性不等价）；`rhoInf∈[0,1]` → `α_m=(2ρ−1)/(ρ+1)`、`α_f=ρ/(ρ+1)`、`γ=1/2−α_m+α_f`、`β=(1−α_m+α_f)²/4`；也可成对给 `alphaM∈[-1,0.5]`、`alphaF∈[0,0.5]`、`alphaM≤alphaF`（与 `rhoInf` 同时给 → `badArgs`；getter `rhoInf` 反推 `(1+alphaM)/(2−alphaM)` 且 `validate()` 交叉校验一致；仅给 `gamma/beta` → 默认 `rhoInf=1`）；显式 `gamma/beta` 须满足 `γ ≥ 1/2−α_m+α_f` 且 `β ≥ (γ+1/2)²/4`。getters `rhoInf alphaM alphaF gamma beta kind="GeneralizedAlpha"`；首步 `t=0` 自动 `a_0` 仅在有质量自由 dof 子空间求解（零质量自由 dof `a_0=0`；缩减奇异 → `badArgs`）；`null`/`undefined`/`{}` 取默认；未知键/越界/冲突 → `badArgs`，非有限 → `nonFinite` |
| `new ExplicitDifference()`（M7-05） | 中心差分显式（无选项；传任何键 → `badArgs`；`null`/`undefined`/`{}` 可）；getter `kind="ExplicitDifference"`。要求**对角/集中质量**（先合并同位置三元组，非对角项 `|M_ij| > 1e-12·max|M_kk|` → `badArgs`；自由 dof 对角质量 `≤0` → `badArgs`；旋转集中质量舍入噪声被容忍）、**仅 `alphaM` 质量比例阻尼**（任一 `betaK*≠0` → `badArgs`）；条件稳定 `ω_max·dt < 2`（不自动调 `dt`；`dt > 2/ω_max` 发散，`dt = 2/ω_max` 为中性稳定边界：`v0=0` 有界交替、`v0≠0` 有界线性漂移） |
| `n.mass({ ux?, uy?, … })` | 节点**对角质量**（未给 dof = 0；`< 0` → `badArgs`；NaN → `nonFinite`） |
| `m.rayleigh({ alphaM?, betaK?, betaKinit?, betaKcomm? })` | 4 项均 `≥ 0`、缺省 0：`C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c`（`K_t` 当前切线、`K_0` 段首切线、`K_c` 上一收敛步切线；`m.rayleigh(...)` 重置 `K_0`/`K_c` 开新段；同时清空模态阻尼——互斥、后设置者生效） |
| `m.modalDamping({ ratios: [[modeIndex, zeta], ...] })`（M7-08） | 按振型阻尼比 `C_modal = M Φ diag(2 ζ_i ω_i) Φᵀ M`（自由 dof 子空间；`Φ`/`ω` 取自**调用时刻**切线 `K` 与质量 `M` 的前 `max_mode+1` 阶 M-归一振型，与 `eigen` 同源、只读克隆域）；`ratios` 非空、`mode` 0-based 整数、重复 mode 拒绝、`0 ≤ ζ < 1`、`mode < n_free`；`K` 非 SPD / `M` 全零 / 正特征值不足 / 无自由 dof → `badArgs`；`rigidDiaphragm` → `unimplemented`；成功后**清空 Rayleigh 4 项与 `K_0`/`K_c`**（与 `m.rayleigh` 互斥，后设置者生效）。仅 `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` 支持（`ExplicitDifference` → `badArgs`，`run(0)` 也校验）；启用期间 `toJSON()`/`saveBinary()` → `unimplemented`（消息含 `modal damping`）；`C_modal` 自由 dof 稠密（`O(n_free²)` 存储/乘向量/切线并入）→ 小-中模型 |
| `m.clearModalDamping()`（M7-08） | 清除模态阻尼，回到默认无阻尼（快照/显式积分器恢复可用） |
| `n.vel()`, `n.accel()` | 速度、加速度（`Float64Array(ndf)`；最近一次提交的值） |
| `m.analysis("transient", opts)` | `dt` 缺失或 `≤ 0` → `badArgs`；`integrator` 为 `LoadControl`/`DisplacementControl` → `badArgs`；其他未知键 → `badArgs`；`integrator` 缺省 `new Newmark()`；支持 `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` / `ExplicitDifference`——**五种积分器均须为 `new` 构造的类实例（`instanceof` 校验）；裸对象 `{kind}` 一律 `badArgs`（消息含 `instance` 与 `new ...` 提示）**；有 `rigidDiaphragm` 时 `run(0)`/`run(n)` 均 `unimplemented` |
| `m.analysis("static", { integrator: new Newmark() })` | `badArgs` |

**Newmark 公式**（`M a_{n+1} + C v_{n+1} + f_int(u_{n+1}) = P(t_{n+1})`）：

```
a_{n+1} = a0 (u_{n+1} − u_n) − a2 v_n − a3 a_n
v_{n+1} = a1 (u_{n+1} − u_n) + (1 − γ/β) v_n + dt (1 − γ/(2β)) a_n
a0 = 1/(β dt²), a1 = γ/(β dt), a2 = 1/(β dt), a3 = 1/(2β) − 1
K_eff = K_t + a0 M + a1 C ，  R = P − (M a + C v + f_int(u))
```

- 每步 `t_new = time + dt`，荷载按 `P(t_new)` 取（`LinearSeries`：`factor = t` → 第 k 步荷载 ∝ k·dt）。
- 迭代初值 `u⁰ = u_n`；`Linear` 只做一次 Newton 步（线性精确）；Newton 迭代到 `‖Δu‖₂ < tol`；`ModifiedNewton` 整步复用第一次迭代的切线。
- 收敛后写回 `vel`/`accel`；`reaction = f_int + M a + C v − P`（固定 dof 上是支座反力）。
- 任何失败 → `FeaError`（`convergence` / `singular` / `nonFinite` …），节点 disp/vel/accel、材料/截面状态、单元查询缓存、`time` 全部回滚到上一收敛步；可继续 `run`。
- `ConstantSeries`：荷载恒定；`LinearSeries`：按 `t_new` 线性增长。
- 质量矩阵 `M` = 节点对角质量（`Node.mass`）+ 单元质量（`Truss` / `ElasticBeamColumn2D` / `ElasticBeamColumn3D` / `DispBeamColumn2D` / `ForceBeamColumn2D` 的 `rho` + `consistent`，`m = rho·A·L`，纤维梁 `A = Σ 纤维 A`；M3-02 / M3-07）；`C = αM·M + βK·K` 统一作用于总 `M`（含 Truss 单元质量；OpenSees 的 Truss 单元质量不吃 αM/βK，属其特有行为，未跟随）。
- **HHT-α**（M3-05）：`γ = 1.5 − alpha`、`β = (2 − alpha)²/4`；平衡 `M a + [alpha·C v + (1−alpha)·C v_n] + [alpha·f_{n+1} + (1−alpha)·f_n] = alpha·P_{n+1} + (1−alpha)·P_n`（`f_n` 步首装配；`alpha = 1` 与 Newmark 平均加速度法等价）；反力按最终状态 `f_int + M a + C v − P_{n+1}`。
- **TRBDF2**（M3-05）：不做子步，交替整步「梯形」（= Newmark(0.5, 0.25)；第 1 步、`dt` 变化或 `time = 0` 后）与「BDF2」：`u_{n+1} = (4/3)u_n − (1/3)u_{n−1} + (2/3)dt·v_{n+1}`、`v_{n+1} = (4/3)v_n − (1/3)v_{n−1} + (2/3)dt·a_{n+1}`（`k_h = 3/(2dt)`，`K_eff = K_t + k_h² M + k_h C`）。奇偶与历史跨 `a.run(...)` 调用持续（`a.run(1)` 循环 ≡ `a.run(n)`）；失败步不推进；插入非 TRBDF2 步 / 新 `Model` 后从梯形重开。
- **GeneralizedAlpha**（M7-05，Chung–Hulbert 1993）：`M a_{n+1−α_m} + C v_{n+1−α_f} + f_int(u_{n+1−α_f}) = (1−α_f)P_{n+1} + α_f P_n`，`a_{n+1−α_m}=(1−α_m)a_{n+1}+α_m a_n`、`v_{n+1−α_f}=(1−α_f)v_{n+1}+α_f v_n`、`u_{n+1−α_f}=(1−α_f)u_{n+1}+α_f u_n`；Newmark 运动学（`γ, β` 来自参数集）；`K_eff = (1−α_m)/(βdt²)·M + (1−α_f)·[(1 + βK·γ/(βdt))K_t + (βKinit·K_0 + βKcomm·K_c)·γ/(βdt) + αM·γ/(βdt)·M]`（`K_t` 在 `u_{n+1−α_f}` 处；Rayleigh 4 项）；`t_old = 0` 首步按 `t=0` 平衡自动确定 `a_0 = M⁻¹(P_0 − C v_0 − f_int(u_0))`（仅在有质量自由 dof 子空间求解；零质量自由 dof 如无质量 `rz` 取 `a_0=0`，缩减奇异 → `badArgs`）；反力按最终 `n+1` 状态 `f_int + M a + C v − P_{n+1}`；收敛/回滚/`iterations/norms` 同既有瞬态。`rhoInf=1` 线性问题 ≡ `Newmark(0.5,0.25)`（非线性不等价）；`rhoInf=0` 强高频耗散（Ω=2 谱半径 `0.7071`）；`rhoInf=0.5` Ω=1/2/10 谱半径 `0.9893127860 / 0.9371323065 / 0.6825284215`；`rhoInf=0.8` 常用折中。
- **ExplicitDifference**（M7-05，中心差分显式）：`a_n = M⁻¹(P_n − f_n) − αM v_n`；Taylor `u_{n−1} = u_n − dt v_n + ½dt² a_n`；`u_{n+1} = 2u_n − u_{n−1} + dt² a_n`；`A_{n+1} = M⁻¹(P_{n+1} − f_{n+1})`；`v_{n+1} = (v_n + ½dt(a_n + A_{n+1}))/(1 + ½αM dt)`；`a_{n+1} = A_{n+1} − αM v_{n+1}`；反力 `f_int + M a + C v − P_{n+1}`。**外载时刻**：位移推进取 `P(t_n)`（`t=0` 首步用 `P(0)`；与其它瞬态积分器用 `P_{n+1}` 不同），速度/加速度用 `P(t_{n+1})`。`iterations=[1]`、`norms=[0]`；`Linear` / `NewtonRaphson` / `ModifiedNewton` 均可传（跳过迭代）；M7-04 算法 → `unimplemented`。**条件稳定**：`ω_max·dt < 2`（不自动调 `dt`；`dt > 2/ω_max` 指数发散；`dt = 2/ω_max` 中性稳定边界（无阻尼特征根 `±i`，`v0=0` 位移 `±1` 交替有界、`v0≠0` 线性漂移有界）；超临界至非有限 → `nonFinite` 并回滚）。**质量/阻尼**：先合并同位置质量三元组再判非对角（阈值 `1e-12·max|M_kk|`；旋转集中质量舍入噪声容忍、一致质量仍 `badArgs`）、自由 dof 质量 `> 0`（否则 `badArgs`）、仅 `alphaM` 质量比例阻尼（`betaK*≠0` → `badArgs`）；`run(0)` 也校验。无跨步历史（`u_{n−1}` 每步由 Taylor 重建），M6.5 快照恢复续算一致。
- **Rayleigh 4 项**（M3-05）：`K_t` = 每次迭代的当前切线；`K_0` = 段首切线（装配一次后保持）；`K_c` = 上一收敛步切线（每成功步后刷新）；均缓存在 `Session` 上、`m.rayleigh(...)` 重置；只有对应系数非 0 时才装配。
- **模态阻尼**（M7-08）：`C_modal = M Φ diag(2 ζ_i ω_i) Φᵀ M`（`ΦᵀMΦ = I` → `ΦᵀC_modalΦ = diag(2 ζ_i ω_i)`，对称半正定、秩 ≤ 指定模态数；固定 dof 行/列为 0）。接入：`K_eff` 并入 `w·a1·C_modal`（Newmark 族：`w = 1` / HHT `w = alpha`）、`k_h·C_modal`（TRBDF2 BDF2，`k_h = 3/(2dt)`）、`(1−α_f)·a1·C_modal`（GeneralizedAlpha）；残差/反力 `C v` 与 GA 首步 `a_0 = M⁻¹(P_0 − C v_0 − f_int(u_0))` 经同一入口加 `C_modal·x`；六 solver 可用。`ExplicitDifference` 不支持（`badArgs`，消息含 `ExplicitDifference does not support modal damping`）；`Φ`/`ω` 绑定调用时刻切线（材料屈服/单元改动后不自动更新，需重新 `m.modalDamping`）；模态启用期间 `toJSON()`/`saveBinary()` → `unimplemented`（消息含 `modal damping`），`clearModalDamping()` 后恢复；与 `m.rayleigh` 互斥（后设置者生效）；`set + clear` 后 `toJSON()` 逐位一致。
- 单元质量：`Truss`、`ElasticBeamColumn2D`、`ElasticBeamColumn3D`、`DispBeamColumn2D`、`ForceBeamColumn2D` 均已支持 `rho` / `consistent`（M3-02 / M3-07）；`ZeroLengthSection` 零长度单元**无分布质量**（设计如此；惯性由节点质量与相邻单元质量提供，不接受 `rho`/`consistent`）。

## 地震动激励与时程序列（M3-03）

```js
import { Path, Trig } from "fea.js";

// 时程序列（也可传给 plainPattern(series)）
const ag = new Path({ dt: 0.05, values: [0, 1, 2, 1, 0, -1], factor: 2 });   // a_g(t) = 2·v(t)
const ag2 = new Trig({ tStart: 0, tEnd: 0.5, period: 0.4, factor: 2, shift: 0.3, zeroShift: 0.5 });

m.uniformExcitation({ direction: "ux", series: ag });   // direction: 1..ndm 或 "ux"/"uy"/"uz"
m.loadConst({ time: 0 });                                // 冻结当前荷载因子并把时间重置为 0
m.setTime(2.0);                                          // 只改时间
```

| 入口 | 说明 |
|---|---|
| `new Path({ dt, values, factor?, startTime?, useLast? })` | 分段线性（M3-03）。`t < startTime` → 0；`startTime ≤ t < t_last`（`t_last = startTime+(n−1)·dt`）线性插值；`t ≥ t_last` → `useLast ? values[n−1] : 0`（**缺省端点也是 0**）；结果 ×`factor`。校验：`dt > 0`、`values` 非空、`useLast` 布尔、未知键 → `badArgs`；非有限 → `nonFinite` |
| `new Trig({ tStart, tEnd, period, factor?, shift?, zeroShift? })` | 正弦（M3-03）。`tStart ≤ t ≤ tEnd`：`zeroShift + factor·sin(2π(t−tStart)/period + φ)`，`φ = shift − (period/2π)·arcsin(zeroShift/factor)`；窗口外 0。`period > 0`、`tEnd ≥ tStart`、`factor ≠ 0`、`|zeroShift| ≤ |factor|` 否则 `badArgs` |
| `m.uniformExcitation({ direction, series })` | 地震动激励：`P_eff(t) = −a_g(t)·(M·r_dir)`，`M` = 节点 + 单元质量，`r_dir` 为该方向所有节点平动 dof 上的 1；`a_g(t) = series.factor_at(t)`。`direction`：`1..ndm` 或 `"ux"`/`"uy"`/`"uz"`（非平动 dof 名/越界 → `badArgs`）。可多个叠加 |
| `m.loadConst(opts?)` | 冻结**调用时已存在**的 Plain / UniformExcitation 模式：`loadConst()` 不改 `time`；`loadConst({ time })` 冻结后 `time = time`。冻结的模式按冻结时刻求值且 `dP/dt = 0`；再次 `loadConst` 不改变原冻结值；之后新增的模式不冻结（与 OpenSees 一致） |
| `m.setTime(t)` | 直接设 `time = t`（如 `setTime(0)` 重置时间轴）；不改变已冻结的荷载 |

> 已知差异：OpenSees 3.8 在 `UniformExcitation` 下对**梁单元质量**给 `2·M_el·r`（Truss 单元质量为 `1×`）；fea.js 统一按 `−(M_node+M_el)·r`（物理一致），不跟随。

## 记录器 `recorder` / `envelopeRecorder` 与矩阵导出（M3-04 · M3-06）

```js
// 节点记录器：response = "disp"（默认）| "vel" | "accel" | "reaction"
const rDisp  = m.recorder({ node: n2, dof: "ux" });
const rVel   = m.recorder({ node: n2, dof: "ux", response: "vel" });
const rReac  = m.recorder({ node: n1, dof: "ux", response: "reaction" });
// 单元记录器：field = "axialForce"（标量）| "basicForce" | "basicDeformation" |
//   "sectionForce" | "sectionDeformation" | "stress" | "strain"；component = 0-based 分量（默认 0）
const rAxial = m.recorder({ element: el, field: "axialForce" });          // el.axialForce()
const rBf1   = m.recorder({ element: el, field: "basicForce", component: 1 });   // el.basicForce()[1]
const rSf0   = m.recorder({ element: el, field: "sectionForce", component: 0 }); // 纤维梁截面力分量（无截面 → badArgs）
const rStress = m.recorder({ element: quad, field: "stress", component: 4 });    // 连续体各 GP 展平分量
// 多节点/多自由度向量记录器（M7-13）：nodes 外层 × dofs 内层，width = nodes.len()*dofs.len()
const rVec  = m.recorder({ nodes: [n2, n3], dofs: ["ux", "uy"], response: "disp" }); // 1-based 整数或 dof 名
rVec.width;               // 4（标量记录器为 1）
// 第 s 个样本第 c 通道 = values[s*width + c]；c = node 索引 * dofs.len() + dof 索引
// 通道顺序 = (n2 ux, n2 uy, n3 ux, n3 uy)，与输入顺序一致（不排序；允许重复 nodes/dofs）
rVec.toCSV();             // "time,c0,c1,c2,c3\n…"（width=1 仍为 "time,value\n…"）
// m.envelopeRecorder({ nodes: [n2, n3], dofs: [1, 2] }) → FeaError("badArgs")（包络不支持向量）

// 文件 sink（M7-16，仅 Node 入口 dist/index.js）：创建时覆盖写初文件（仅表头）；
// 每次 a.run(...) 成功后同步覆盖写完整当前内容 rec.toCSV()；run 抛错不刷新；sink 不进入快照
const rSink = m.recorder({ node: n2, dof: "ux", sink: "out/ux.csv" });              // 字符串 = { path, format: "csv" }
const rSink2 = m.recorder({ node: n2, dof: "uy", sink: { path: "out/uy.txt", format: "text" } });
rSink.flushSink();        // 手动重写当前完整内容（无 sink → no-op）
// m.envelopeRecorder({ ..., sink }) → FeaError("badArgs")（Envelope 无 CSV/text 导出）
// 浏览器入口（dist/fea.js）含 sink → FeaError("badArgs")（Node entry only），且不引入 node:fs

a.run(3);                 // 每个**成功步**自动追加一条 (time, value)（commit 与 time 更新之后）
rDisp.length;             // 3
rDisp.values();           // Float64Array —— 按成功步顺序的响应值
rDisp.times();            // Float64Array —— 对应时刻（= 该步后的模型 time）
rDisp.toCSV();            // "time,value\n0.05,…\n0.1,…\n0.15,…\n"
rDisp.clear();            // 清空历史并把采样相位归零（every 不变；记录器仍挂在模型上，后续步继续记录）

// 采样定时器（M7-12）：every = 正整数间隔（默认 1 = 每个成功步记录）
const rSlow = m.recorder({ node: n2, dof: "ux", every: 2 });   // 第 2、4、6… 个成功步采样
const eSlow = m.envelopeRecorder({ node: n2, dof: "ux", every: 3 }); // 第 3、6、9… 个成功步纳入极值
rSlow.every;              // 2
rSlow.stepsSinceRecord;   // 0..every-1（当前相位）
eSlow.every; eSlow.stepsSinceRecord;

// 包络记录器（M3-06）：只保留极值与首次达到时刻（不存逐 step 历史）
const eUx = m.envelopeRecorder({ node: n2, dof: "ux", response: "disp" });
const eAx = m.envelopeRecorder({ element: el, field: "axialForce" });
eUx.max(); eUx.maxTime(); eUx.min(); eUx.minTime(); eUx.absMax(); eUx.absMaxTime();
eUx.length;   // 采样样本数（每 every 个成功步 +1）
eUx.clear();  // 清空包络并把采样相位归零（every 不变；后续步继续记录）

// 质量矩阵导出（与 systemMatrix() 同形：COO）
const mm = m.massMatrix();   // { n, values: Float64Array, rowIndices: Uint32Array, colIndices: Uint32Array }
// 二进制 COO（M3-06）：systemMatrix({ binary: true }) / massMatrix({ binary: true }) → ArrayBuffer
const kbuf = m.systemMatrix({ binary: true });
// 布局（little-endian）：u32 n | u32 nnz | f64 values[nnz] | u32 rows[nnz] | u32 cols[nnz]
// 总长 8 + 16·nnz；values 起始偏移 8（8 字节对齐），rows 偏移 8+8·nnz，cols 偏移 8+12·nnz
const nnz = new DataView(kbuf).getUint32(4, true);
const kvals = new Float64Array(kbuf, 8, nnz);
```

| 入口 | 说明 |
|---|---|
| `m.recorder({ node, dof, response?, every? })` | 节点记录器：`node` 为 `Node` 句柄；`dof` 为 dof 名（`"ux"`/`"uy"`/`"rz"`…）或 1-based 序号；`response` ∈ `"disp"`（默认）/ `"vel"` / `"accel"` / `"reaction"`；`every`（M7-12）= 采样间隔（正整数默认 1）。记录的是**已提交**（commit 后）的值：`disp()` / `vel()` / `accel()` / `reaction()[dof]`；每 `every` 个成功步采样一次（第 `every`、`2·every`… 个成功步） |
| `m.recorder({ nodes, dofs, response?, every? })` | 多节点/多自由度向量记录器（M7-13）：`nodes` 非空 `Node` 句柄数组、`dofs` 非空数组（1-based 整数 `1..=ndf` 或 dof 名，同 `single_dof` 约定）、`response` 同节点记录器（默认 `"disp"`）、`every` 同 M7-12；**通道宽度 `width = nodes.len()*dofs.len()`**，通道 `c = node_idx*dofs.len() + dof_idx`（节点外层/dof 内层，保持输入顺序、允许重复节点/dof）；`values` 扁平：第 s 样本第 c 通道 = `values[s*width + c]`，`values.len() == times.len()*width`；`times` 每样本 1 个；每通道与对应标量 recorder 逐位一致。不能与 `node`/`dof`/`element`/`field`/`component` 混用；缺 `nodes`/`dofs`、非数组、空数组、非 `Node` 句柄、非法 dof/越界/response → `badArgs`（`dof` 为 `NaN`/`±Infinity` → `nonFinite`），未知键 → `badArgs`；节点不存在 → `notFound`；`m.envelopeRecorder` 不支持此形态 → `badArgs` |
| `m.recorder({ element, field, component?, every? })` | 单元记录器（M7-07 泛化；M7-12 `every`）：`element` 为 `addElement()` 返回的 `ElementRef`；`field` ∈ `"axialForce"`（标量，等价 `el.axialForce()`，`component` 仅 0）/ `"basicForce"` / `"basicDeformation"`（梁，按 `el.basicForce()` / `el.basicDeformation()` 展平顺序）/ `"sectionForce"` / `"sectionDeformation"`（纤维梁各积分点 `[N,M]` / `[ε0,κ]` 展平）/ `"stress"` / `"strain"`（连续体/壳各积分点展平）；`component` 为 0-based 非负整数（默认 0；`null`/`undefined` 视同缺省）。该单元响应为 `None`（不支持字段）或 `component` 越界在创建时即 `badArgs`（消息含元素 tag/field/component）；旧 `{ element, field: "axialForce" }`（`component` 缺省/`null`/0）对不支持轴向力的元素保持 `unimplemented`；节点选项 `component:null`/`field:null`/`response:null` 视同未给；记录时响应缺失/变短 → 记 `NaN` |
| `m.envelopeRecorder({ node, dof, response?, every? })` | 包络记录器（M3-06；M7-12 `every`）：选项/校验同 `m.recorder(...)`；每 `every` 个成功步更新极值（不存历史）。`max()` / `min()` / `absMax()`（`|v|` 最大样本值本身，带符号）与对应 `maxTime()` / `minTime()` / `absMaxTime()`（**首次**达到时刻；并列保留首次；无有限样本 → `NaN`；NaN 样本计 `length` 不参与极值）；`length` = 采样样本数；`clear()` 清空并把采样相位归零 |
| `m.envelopeRecorder({ element, field, component?, every? })` | 单元包络记录器：字段/分量与 `every` 语义/校验同 `m.recorder`（新字段全部支持） |
| `EnvelopeRecorder` | `max()` / `min()` / `maxTime()` / `minTime()` / `absMax()` / `absMaxTime()` → `number`；`length` → `number`（采样样本数）；`every` / `stepsSinceRecord` → `number`；`clear()` → `void` |
| `Recorder` | `values()` → `Float64Array`（标量逐样本 1 值；向量扁平 `length*width` 值）；`times()` → `Float64Array`（每样本 1 个时刻）；`length` → `number`（采样样本数 = `times().length`）；`width` → `number`（通道宽度，标量 1）；`every` / `stepsSinceRecord` → `number`；`toCSV()` → `string`（`width=1`：表头 `time,value` + 每采样点一行；`width>1`：表头 `time,c0,c1,...,c{width-1}` + 每样本一行 `width` 列；最短往返精度）；`clear()` → `void`（清历史并相位归零，`every`/`width` 不变） |
| `m.recorder({ ..., sink })` | **文件 sink（M7-16，仅 Node 入口 `dist/index.js`）**：`sink: "path" \| { path, format?: "csv" \| "text" }`（缺省 `csv`；对象仅 `path`/`format`，`path` 非空字符串；`sink: undefined` 视同未给；非法 sink → `FeaError("badArgs")` 且不创建 recorder）；创建时覆盖写初文件（仅表头文本）；每次 `Analysis.run()` 成功后覆盖写完整 `rec.toCSV()`（`static`/`transient`/`run(0)`；`run` 抛错不刷新；`every`/向量多列原样）；`Recorder.flushSink()` 手动重写（无 sink no-op）；同 model 多 sink 独立；`envelopeRecorder` 不支持 sink → `badArgs`；写失败抛原始 Node 错误；`sink` 不进入 `toJSON()`/`saveBinary()` 快照；浏览器入口含 `sink` → `FeaError("badArgs")`（消息 `recorder sink is only available in the Node entry (fea.js/dist/index.js)`）且不引入 `node:fs`；本库仅 `toCSV()`（无 `toText()`），`format:"text"` 写入同一文本导出 |
| `m.massMatrix()` | 全局质量矩阵 COO（**完整 dof**，与 `systemMatrix()` 同形）：`M` = 节点对角质量 + 单元质量（M3-02）；`m.massMatrix({ binary: true })` → `ArrayBuffer`（M3-06，布局见上） |
| `m.systemMatrix()` | 全局切线刚度 `K` COO（M1，语义不变）——`K`/`M` 即「矩阵导出」；`m.systemMatrix({ binary: true })` → `ArrayBuffer`（M3-06） |

- 记录时机：每一步成功完成（状态已 commit、`time` 已更新）后对所有记录器计数一次（`steps_since_record += 1`）；到期（`steps_since_record == every`）的记录器/包络采样并归零 → 每 `every` 个成功步记录一次（默认 `every=1` 即每步记录，与既有逐位一致）。失败步（回滚）不记录、不推进相位；`run(0)` 不推进；`clear()` 清历史并相位归零、`every` 不变。
- 校验：`node` 与 `element` 必须二选一；`dof`/`response` 仅节点记录器、`field`/`component` 仅单元记录器（混用/缺项/未知键/未知 `response`/未知 `field`/非负整数外 `component`/错类型句柄/非法 `every` → `badArgs`；`every` 为 `NaN`/`±Infinity` → `nonFinite`；节点或单元不存在 → `notFound`；`dof` 越界 → `badArgs`；该单元字段响应 `None` 或 `component` 越界 → `badArgs`，消息含元素 tag/field/component；可选属性 `null`/`undefined` 视同缺省——节点给 `component:null`/`field:null`/`response:null` 视同未给，元素 `component:null` 默认 0，`every:null`/未给默认 1）。
- 快照（M7-07；M7-12 采样相位；M7-13 向量 `nodeSet`）：`toJSON()` / `saveBinary()` 保存全部记录器规格与历史 `recorders[{spec,every,stepsSinceRecord,times,values}]`、包络 `envelopes[{spec,every,stepsSinceRecord,count,max,maxTime,min,minTime,absMax,absMaxTime}]`（旧快照缺字段按空列表兼容；M7-12 前快照缺 `every`/`stepsSinceRecord` 按 1/0 兼容；向量规格 `spec = {kind:"nodeSet", nodes:[tag...], dofs:[0-based...], response}`，`values` 扁平且长度必须等于 `times.len()*width`（`width = nodes.len()*dofs.len()`；标量 `width=1`）；`envelopes` 不允许 `nodeSet`）；恢复后续步按保存相位继续采样、与连续运行逐字节一致（奇/偶中途快照）。非有限样本/极值以字符串 `"NaN"`/`"Infinity"`/`"-Infinity"` 编码（recorder 样本允许 `±Infinity`；envelope 六字段只允许全 `NaN` 或全有限，`count>0` 的 `±Infinity` → `badArgs`；`times` 有限）；畸形记录器/包络（等长/键白名单/字段/分量/包络极值与时刻自洽/`every` 非正整数或超上限、`stepsSinceRecord` 不在 `[0, every)`）→ `fromJSON/loadBinary` 即 `badArgs`。
- 记录器挂在模型（Session）上，跨多次 `a.run` / 多个 Analysis 持续累积；`clear()` 只清历史并重置相位、不清挂载（`every` 保留）。
- 记录器值来自节点/单元当前（已提交）状态，所以 `run` 之后再查询 `n.disp()` 与 `rDisp.values().at(-1)` 一致。
- 二进制导出（M3-06）：`m.systemMatrix({ binary: true })` / `m.massMatrix({ binary: true })` → `ArrayBuffer`（COO little-endian：`u32 n | u32 nnz | f64 values[nnz] | u32 rows[nnz] | u32 cols[nnz]`，总长 `8 + 16·nnz`；`values` 偏移 8；无参/`{}`/`{ binary: false }` 仍返回 COO 对象）。`m.massMatrix` 二进制沿用非有限校验 → `nonFinite`。
- 暂未提供：浏览器端文件下载/File System Access（文件 sink 已提供 Node 入口 `sink`，M7-16）、快照压缩（可选后续）；多 dof / 多点记录已提供（`{nodes, dofs}` 向量 recorder，M7-13）。

## 错误速查

| 调用 | 典型错误 |
|---|---|
| `m.analysis("transient")`（缺 `dt`） | `badArgs` |
| `m.analysis("static", { solver: "nope" })` | `badArgs` |
| `m.analysis("static", { algorithm: { kind: "KrylovNewton" } })`（裸对象；须用 `new KrylovNewton(...)`） | `unimplemented` |
| `m.analysis("transient", { dt: 0.1, algorithm: new KrylovNewton() })`（四种新算法仅静力） | `unimplemented` |
| `new NewtonLineSearch({ tol: 0 })` / `{ eta: 0 }` / `{ eta: 1 }` / `{ minAlpha: 0 }` / `{ maxIter: 0 }` | `badArgs` |
| `new NewtonLineSearch({ tol: NaN })` / `{ eta: NaN }` / `{ minAlpha: Infinity }` | `nonFinite` |
| `new Broyden({ tol: 0 })` / `new BFGS({ maxIter: 0 })` / `new KrylovNewton({ maxDim: 9 })` | `badArgs` |
| `new KrylovNewton({ maxDim: 0 })` / `{ maxDim: 1.5 }` / `{ tol: NaN }` | `badArgs` / `badArgs` / `nonFinite` |
| `m.analysis("static", { integrator: { kind: "Newmark" } })`（或 `new HHT()` / `new TRBDF2()`） | `badArgs`（时程积分器只用于 transient） |
| `new HHT({ alpha: 1.5 })` / `new HHT({ alpha: NaN })` / `new TRBDF2({ any: 1 })` | `badArgs` / `nonFinite` / `badArgs` |
| `new GeneralizedAlpha({ rhoInf: -0.1 })` / `{ rhoInf: 0.8, alphaM: 0, alphaF: 0.3 }` / `{ alphaM: 0 }` / `{ alphaM: 0, alphaF: 1/3, gamma: 0.8 }` / `{ rhoInf: 0.8, foo: 1 }` | `badArgs`（冲突/未成对/稳定条件/未知键）；`{ rhoInf: NaN }` / `{ alphaM: NaN, alphaF: 0.2 }` → `nonFinite` |
| `m.analysis("transient", { dt: 0.1, integrator: { kind: "GeneralizedAlpha", rhoInf: 0.8 } })`（裸对象） | `badArgs`（须 `new GeneralizedAlpha(...)` / `new ExplicitDifference()` / `new Newmark()` / `new HHT()` / `new TRBDF2()` 实例；消息含 `instance`） |
| `new ExplicitDifference({ any: 1 })` / `new ExplicitDifference(5)` | `badArgs` |
| `ExplicitDifference` + 一致质量（非对角）/ 自由 dof 零质量 / `betaK`·`betaKinit`·`betaKcomm ≠ 0` | `badArgs`（消息含 `diagonal/lumped mass` / `mass` / `mass-proportional damping only`）；`run(0)` 即校验；旋转集中质量梁 θ=0/π/4/0.3/1.2 通过 |
| `ExplicitDifference` 超临界 `dt`（如 `ω=10, dt=0.3`） | 发散；至非有限 → `nonFinite`（消息含 `conditionally stable (dt < 2/ω_max)`）并回滚；`dt=2/ω_max` 为中性稳定边界（有界交替/线性漂移，不指数发散） |
| `GeneralizedAlpha` 首步零质量 `rz` 梁 | 成功（零质量自由 dof `a_0=0` 缩减求解）；缩减系统仍奇异 → `badArgs`（`singular on mass-bearing free dofs`） |
| `m.modalDamping({ ratios: [] })` / 重复 mode / `ζ<0` / `ζ≥1` / `mode` 越界 / 未知键 / `ratios` 缺失 | `badArgs` |
| `m.modalDamping({ ratios: [[0, NaN]] })` / `[[Infinity, 0.05]]` | `nonFinite` |
| `m.modalDamping({ ratios: [[0, 0.05]] })`（`K` 非正定/机构、`M` 全零、无自由 dof） | `badArgs`（消息含 `not positive definite` 等） |
| `m.modalDamping(...)` 含 `rigidDiaphragm` / `equalDOF` / `rigidLink` | `unimplemented`（消息含 `rigidDiaphragm`） |
| `m.equalDOF` / `m.rigidLink` 校验（节点不存在 / 自约束 / `dofs` 空 / 越界 / 重复 / 同一从 dof 重复（含与隔板）/ `"beam"` 非 `(2,3)`/`(3,6)`） | `badArgs`（失败不改状态）；JS `dofs` 非数组/非整数/越界/字符串 → `badArgs`，`NaN`/±Inf → `nonFinite` |
| 变换法/隔板约束模型上 `DisplacementControl` / `ArcLength` / `transient`（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` | `unimplemented`（消息含 `rigidDiaphragm/equalDOF/rigidLink`）；罚函数（`method:"penalty"`）模型支持静力 `DisplacementControl` / `ArcLength`，`transient`/`eigen`/`modalDamping`/`responseSpectrum` 仍 `unimplemented`（消息含 `penalty`） |
| 约束环（`equalDOF` / `rigidLink` 互相主从成环）/ 从 dof 已固定 | `badArgs`（求解期；消息含 `cyclic` / `fixed (conflicting constraints)`） |
| modal 生效时 `analysis("transient", { integrator: new ExplicitDifference() }).run(0)` / `run(1)` | `badArgs`（消息含 `ExplicitDifference does not support modal damping`；`m.rayleigh(...)` 后恢复） |
| modal 生效时 `m.toJSON()` / `m.saveBinary()` | `unimplemented`（消息含 `modal damping`；`m.clearModalDamping()` 后恢复） |
| `m.analysis("static", { dt: 0.1 })` | `badArgs`（`dt` 只用于 transient） |
| `m.analysis("static", { bogus: 1 })` | `badArgs`（未知选项，不静默忽略） |
| `m.analysis("static", { numberer: "rcm" })` / `{ constraints: "plain" }` | `unimplemented`（rcm 暂缓） |
| `new LoadControl({ stepSize: 0 })` / `{ stepSize: NaN }` | `badArgs` / `nonFinite` |
| `m.analysis("static", { integrator: 42 })` | `badArgs` |
| `a.run(1)`（约束不足） | `singular` |
| `a.run(1)`（Newton / DC 不收敛） | `convergence`（节点位移、材料/截面状态与 `basicForce` / `basicDeformation` / `force` / `sectionForce` 等 ElementRef 查询全部回滚到上一收敛步） |
| `new DisplacementControl({ step: 0 })` / `step: NaN` | `badArgs` / `nonFinite` |
| `analysis({ integrator: DC })` 的 `dof` 越界或未知名 | `badArgs` |
| DC 的受控 dof 是固定 dof | `badArgs`（`run` 时） |
| `algorithm: new Linear()` + DC | `badArgs` |
| `new ArcLength({ step: 0 })` / `step: NaN` / 缺少 `step` / 未知键 | `badArgs` / `nonFinite` / `badArgs` / `badArgs` |
| `ArcLength` + `Linear` 算法 / 仅 `ConstantSeries`（`dP/dt=0`）/ 无荷载 / `Path` 冻结段 | `badArgs` |
| `ArcLength` + `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` | `badArgs`（`analysis` 构造期 / `run(0)` / `run(1)` 均拒绝：`ArcLength supports only NewtonRaphson/ModifiedNewton`） |
| `ArcLength` + `rigidDiaphragm` / `equalDOF` / `rigidLink` | `unimplemented`（`run(0)` 也校验） |
| `ArcLength` 不收敛 / 无实根 / 奇异 | `convergence` / `singular`（回滚） |
| `new MinUnbalDispNorm({})` / `dlambda1: 0` / `Jd: 0` 或小数 / `minLambda <= 0` / `minLambda > maxLambda` | `badArgs` |
| `dlambda1` / `minLambda` / `maxLambda` / `Jd` 为 `NaN`/`Inf` | `nonFinite` |
| `MinUnbalDispNorm` + `Linear` 算法 | `badArgs`（`analysis` 构造期 / `run(0)` / `run(1)` 均拒绝） |
| `MinUnbalDispNorm` 不收敛 / 奇异 | `convergence` / `singular`（回滚，`t` 不变） |
| `a.run(1)`（荷载含 NaN） | `nonFinite` |
| `a.run(NaN)` / `a.run(-1)` | `nonFinite` / `badArgs` |
| `m.rigidDiaphragm` 非共面从节点 / 重复从节点 / master 在 slaves 中 / 方向非法 | `badArgs`（非共面消息含 `plane`） |
| `m.rigidDiaphragm` 从节点受约束 dof 已固定 | `badArgs`（`run` 时） |
| `m.rigidDiaphragm` 后 `analysis("transient").run(0)` / `run(1)` 或 `DisplacementControl` | `unimplemented`（`run(0)` 与 `run(1)` 一致；三种瞬态积分器均如此） |
| `ShellMITC4` 模型 `ndm≠3` 或 `ndf≠6`；凹/自交/退化几何 | `badArgs` |
| `p.eleLoad(shell, { type: "surfaceLoad", face: 2, … })`（或 `edge:0`、同时给 edge+face） | `badArgs` |
| `new ElasticMembranePlateSection({ E: 0, nu: 0.3, h: 0.1 })` / NaN | `badArgs` / `nonFinite` |
| `new ShellMITC4({ nodes, section: 鸭子对象 })` | `badArgs` |

## 非线性静力（M2-02）

```js
import { NewtonRaphson, ModifiedNewton } from "fea.js";
const a = m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }) });
const res = a.run(1);
res.iterations;   // 本步实际迭代次数（数组，长度 = steps）
```

| 算法 | 构造 | 说明 |
|---|---|---|
| `Linear`（默认） | `new Linear()` | 一次求解，不做迭代；`iterations = [1]` |
| `NewtonRaphson` | `new NewtonRaphson({ tol?, maxIter? })` | 全 Newton：每迭代重算切线；默认 `tol = 1e-10`、`maxIter = 30` |
| `ModifiedNewton` | `new ModifiedNewton({ tol?, maxIter? })` | 修正 Newton：每步复用该步第 1 次迭代的切线（收敛慢，弹性步/连续塑性步仍为 2 次） |
| `NewtonLineSearch`（M7-04） | `new NewtonLineSearch({ tol?, maxIter?, eta?, minAlpha? })` | Newton 方向 + Armijo 回溯（GLL 非单调参考窗口 10、`c=1e-4`、初始 `α=1`、`α←max(eta·α, minAlpha)`）；默认 `eta=0.5`、`minAlpha=1e-4` |
| `Broyden`（M7-04） | `new Broyden({ tol?, maxIter? })` | good Broyden 逆更新；每步 `H₀=K_t⁻¹`（步内不重装切线）；固定回溯 + 失效时切线重置保护 |
| `BFGS`（M7-04） | `new BFGS({ tol?, maxIter? })` | BFGS 逆 Hessian 更新（`ρ=1/(yᵀs)`，`yᵀs≤0`/近零跳过）；每步 `H₀=K_t⁻¹`；支持非对称增广系统 |
| `KrylovNewton`（M7-04） | `new KrylovNewton({ tol?, maxIter?, maxDim? })` | Newton 方向 + Anderson(m) type-II 加速；默认 `maxDim=4`（整数 `1..=8`），每迭代比较 AA 与纯 Newton 候选残差取较小者 |

- **收敛判据 `NormDispIncr`**：自由 dof 位移增量 2-范数 `‖αΔu‖₂ < tol`（**绝对值判据**，与既有
  `NormDispIncr` 一致；隔板路径为 `‖T αΔu_r‖₂`）；`r.norms` 记录该最终范数（既有 Newton 为 `‖Δu‖₂`，
  M7-04 新算法为 `‖αΔu‖₂`）。注意这是增量判据而非残差判据：`tol` 过松、`ModifiedNewton` 复用旧切线或
  **高刚度/小位移模型**（如 `E=1e12` 时 `‖Δu‖=2e-12 < tol=1e-10` 但残差 `0.95`）可能残差仍大却判收敛——
  建议按位移尺度收紧 `tol`（≤1e-9 或更小）并用残差诊断；高刚度例可收紧到 `tol=1e-12`（实测 `it=3`、残差 0）。
  `Linear` 一次求解的 `r.norms` 为自由 dof 总位移范数 `‖u_free‖₂`；`DisplacementControl` 与 `ArcLength` 的
  `r.norms` 为最终残差 `‖R_free‖₂`。
- 一步内的迭代：`K_t = K(u)` → `R = P − f_int(u)` → 解 `K_ff Δu = R` → `u += Δu` → 判 `‖Δu‖₂ < tol`。
- **不收敛**（迭代 `maxIter` 次仍未满足）→ 回滚到上一收敛步（位移 / 材料状态 / `time`）→ 抛 `FeaError("convergence")`。
  之后可以改算法或参数重试：`m.analysis("static", { algorithm: new NewtonRaphson({ maxIter: 50 }) }).run(1)`。
- 线性步用 Newton 也成立：第 1 次给出精确解，第 2 次 `Δu ≈ 0` → `iterations = [2]`（与 OpenSees 一致）。
- 未知 kind → `badArgs`；新算法裸对象 `{ kind: "KrylovNewton" }` 等仍 → `unimplemented`（必须用 `new` 构造对应类，`instanceof` 校验）；`tol ≤ 0` / `maxIter < 1`（或非整数）→ `badArgs`，`tol = NaN` / `maxIter = Inf` → `nonFinite`；新算法参数（`eta` / `minAlpha` / `maxDim`）校验见上表与错误速查。

### M7-04 四种收敛算法（`NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）

- **默认参数**：四类均默认 `tol = 1e-10`、`maxIter = 30`（与 `NewtonRaphson` 一致）；`NewtonLineSearch` 另默认 `eta = 0.5`、`minAlpha = 1e-4`；`KrylovNewton` 默认 `maxDim = 4`。
- **构造校验**：`tol` 有限且 `>0`、`maxIter` 整数 `≥1`、`eta`/`minAlpha` 有限且 `∈ (0,1)`、`maxDim` 整数 `1..=8`；非法 → `badArgs`，`NaN`/`Infinity` → `nonFinite`。未知键与既有 `parse_algo_opts` 一致被忽略。
- **收敛判据与 `norms`**：`LoadControl` / `MinUnbalDispNorm` 用 `‖αΔu‖₂ < tol`（与 `NormDispIncr` 一致；
  隔板为完整 `‖T αΔu_r‖₂`；`r.norms` 对所有 6 种非线性算法统一记录最终 `‖αΔu‖₂` / 隔板范数）；
  `DisplacementControl` 用残差 `‖R_free‖₂ < tol`（`r.norms` 记最终残差）；**`ArcLength` 仅支持
  `NewtonRaphson` / `ModifiedNewton`**（其余四种算法 → `badArgs`，`run(0)` 亦校验）。
- **失败**：`maxIter` 用完仍未收敛 → `FeaError("convergence")`，`err.message` 含 `test=NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`；节点位移、材料/截面/单元查询状态、`time` 全部回滚到上一收敛步（`toJSON()` 逐位不变）；奇异 → `singular`，非有限 → `nonFinite`。
- **迭代数参考**（实测，`tol=1e-10`）：
  - Concrete01 1-DOF 软化 `LoadControl 0.5×8`：NLS `[4×8]`、Krylov `[4×8]`、Broyden/BFGS `[4,4,4,5,5,5,5,5]`；
  - Concrete01 2-DOF 链 `DisplacementControl −0.003×8`：Newton/NLS/Krylov `[3×8]`、Broyden `[4,4,4,4,4,4,5,5]`、BFGS `[9,9,9,9,10,10,10,11]`；
  - BoucWen `n=10` 单步 `P=970`：Newton/NLS `10`、Broyden/BFGS `13`、**Krylov `9`**（`maxIter=9` 时 Newton 失败、Krylov 成功）；
  - 刚性隔板壳墙 2 步：四种新算法均 `[2,1]`，与 Newton 同解（差 ≤`4.441e-16`）。
- **`NewtonLineSearch` 说明**：Armijo 回溯采用最近 10 个残差范数最大值的非单调参考（GLL），在软化非凸处更稳；但步长过大时可能比 Newton 消耗更多迭代甚至先失败（实测纤维推覆柱 `step=50, maxIter=15` 等）。在已扫描单模型上未观察到「Newton 失败而 NLS 成功」，但 **3×2 网格 Steel01（`load=20, step=1, maxIter=100`, 5 步）是稳定反例**：Newton `NormDispIncr iter=100 norm=8.781189e-1` 失败，NLS 成功 `its=[2,5,5,3,2]`（Broyden/BFGS/Krylov 亦成功，末态差 ≤3.55e-15）；详见 `docs/specs/M7-04-solvers.md` §5.4。
- **时程限制**：四种算法仅静力；`analysis("transient", { dt, algorithm: new KrylovNewton() })` 等 → `unimplemented`。
- **`null` 选项**：JS 构造器 `{ tol: null }` / `{ maxIter: null }` / `{ eta: null }` / `{ minAlpha: null }` / `{ maxDim: null }` 视同缺省 → 默认值（字符串等 → `badArgs`）。
- 示例：`examples/advanced_algorithms.js`（Concrete01 5 算法对照 + BoucWen `KrylovNewton 9<10` + ArcLength 仅 Newton/Modified 2-DOF 约束回归与新算法 `badArgs`；15/15 checks）。

> 示例：`newton_steel01`（`examples/steel01_bar.js`）— Steel01 杆 5 步：iterations = [2, 2, 3, 2, 2]（与 OpenSees 相同）。

## 反应谱与模态分析（`eigen` / `responseSpectrum`，M7）

- `m.eigen(numModes?)` → `{ numModes, eigenvalues, frequencies, periods, modeShapes }`：自由 dof 上 `K φ = λ M φ`（当前切线 `K` + 节点/单元质量 `M`；M-归一振型；只读）。
- `m.responseSpectrum(opts)` → 反应谱分析：`opts = { spectrum: [[T,Sa],...], direction, numModes?, combine?: "SRSS"|"CQC", damping? }`（`direction` 为 **0-based** 每节点 dof 索引，必填；`numModes` 默认 `min(n_free,6)`；`combine` 默认 `"SRSS"`；`damping` 默认 `0.05`，`0<ζ<1`，仅 CQC 用）。基于 `eigen` 模态 + `Sa(T)` 分段线性插值（范围外端点常值外推）→ `Γ_i = φ_iᵀMr`、`M_eff = Γ_i²`、`M_tot = rᵀMr`、`Sd = Sa/ω²`、`Sv = Sa/ω`、`u_i = Γ_i φ_i Sd`、`V_i = M_eff Sa_i` → SRSS / CQC（Der Kiureghian 1981；`ρ_ik = 8ζ²(1+r)r^{3/2}/((1−r²)²+4ζ²r(1+r)²)`，`r=ω_i/ω_k`）组合逐 dof 位移与基底剪力；返回 `{ numModes, direction, combine, damping, totalMass, modes[], combined{ displacements: Float64Array, baseShear, massRatioSum, combine }, modeCorrelation }`。只读（`toJSON()` 逐位一致）；`eigen` 错误透传（`K` 非 SPD / `M` 全零 / 正特征值不足 → `badArgs`；`rigidDiaphragm` → `unimplemented`）。详见 [api-model](api-model.md) 与 `docs/specs/M7-06-response-spectrum.md`、示例 `examples/response_spectrum.js`。

## 还没做的（后续）

- `rigidDiaphragm` 在动力时程、`DisplacementControl` 与 `ArcLength` 中支持（现返回 `unimplemented`）；一般 MPC / 多个主节点 / 隔板质量
- 壳的几何非线性（`ShellNLDKGQ` 类）、多层壳、壳质量/阻尼；`ElasticMembranePlateSection` 的 `rho`
- `recorder` 更多类型：文件 sink 已提供（Node 入口 `sink`，M7-16）；多 dof / 多点向量记录（`{nodes, dofs}`）、单元字段/分量（轴力/基本力/截面力/应力/应变等）、采样定时器（`every`）与快照保留历史已提供
- 矩阵导出的其它稀疏格式（CSR / dense）
- `numberer: "rcm"` 真正重编号 → **暂缓**（现在固定按 tag 升序 = plain）
- `constraints` 选项（`plain` 之外）→ 以后
- 弧长法进阶：自适应 `Δs`、荷载-位移组合约束（`alpha`）、线搜索；`ArcLength` 与 `rigidDiaphragm` 组合；`ArcLength` 与四种新收敛算法组合（现明确 `badArgs`，仅 `NewtonRaphson` / `ModifiedNewton`）
- 模态分析进阶：稀疏 Lanczos / 大模型特征值、`rigidDiaphragm` 投影（`responseSpectrum` 与 `modalDamping` 已提供，见上）
- M7 其余 backlog：更多材料（`HystereticSM` / `SteelDRC(V)` / `Pinching4` / `ReinforcingSteel`）、`Accelerator` 独立对象与更多收敛算法、剩余约束（`Penalty`/`Lagrange`）、更多单元（`ZeroLengthContact*` / `Joint2D/3D` / `MVLEM` / 3D 共旋 / `TwoNodeLink` 更多方向）
