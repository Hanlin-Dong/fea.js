# 分析（Analysis）

```js
const a = m.analysis("static", {
  solver: "bandGeneral",                   // 可选，默认 bandGeneral
  integrator: new LoadControl({ stepSize: 1 }),   // 可选，默认 LoadControl(1)
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),  // 可选，默认 Linear
});
const res = a.run(1);   // { ok: true, steps: 1, iterations: [...], norms: [...], time }
```

## `m.analysis(kind, opts?)`

| 选项 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `kind` | `"static"` \| `"transient"` | — | 静力 / 动力时程（`"transient"` 需 `dt`）；其他值 → `unimplemented` |
| `opts.dt` | `number` | — | 动力时程必填：时间步（`> 0`）；静力不接受（→ `badArgs`） |
| `opts.solver` | `SolverName` | `"bandGeneral"` | 线性解法器（见下表） |
| `opts.integrator` | `LoadControl` \| `DisplacementControl` \| `ArcLength` \| `MinUnbalDispNorm` \| `Newmark` \| `HHT` \| `TRBDF2` \| `GeneralizedAlpha` \| `ExplicitDifference` | static：`new LoadControl({ stepSize: 1 })`；transient：`new Newmark()` | 荷载控制 / 位移控制 / 弧长法 / 自适应荷载步 / 时程积分（Newmark、HHT-α、TRBDF2、广义-α、中心差分显式） |
| `opts.algorithm` | `Linear` \| `NewtonRaphson` \| `ModifiedNewton` \| `NewtonLineSearch` \| `Broyden` \| `BFGS` \| `KrylovNewton` | 普通静力 `new Linear()`；`ArcLength` / `MinUnbalDispNorm` 未指定时默认 `NewtonRaphson`（`tol=1e-10`, `maxIter=30`） | 一次线性求解或 6 种非线性迭代算法（新增 `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）；`ArcLength` / `MinUnbalDispNorm` 显式 `Linear` → `badArgs`；**`ArcLength` 仅支持 `NewtonRaphson` / `ModifiedNewton`**（其余四种新算法 + `ArcLength` → `badArgs`） |

- **未知选项键**（不在 `solver` / `integrator` / `algorithm` / `numberer` / `constraints`，以及仅 transient 的 `dt` 之内）→ `FeaError("badArgs")`。
- `numberer` / `constraints` 是已识别但尚未实现的选项 → `FeaError("unimplemented")`。
- 未知 `solver` 字符串 / 未知的 `integrator` / `algorithm` 类型 → `badArgs`；已知但未实现的名字 → `unimplemented`；`NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` 已支持（仅静力）。

### 解法器 `solver`

| 名字 | 说明 |
|---|---|
| `"bandGeneral"` | 带状一般矩阵（默认） |
| `"bandSPD"` | 带状对称正定 |
| `"profileSPD"` | 轮廓对称正定 |
| `"sparseGeneral"` | 稀疏一般（直接法） |
| `"sparseSYM"` | 稀疏对称 |
| `"fullGeneral"` | 稠密一般 |
| `"diagonal"` | 仅对角（对角占优的纯质量/弹簧系统） |

全部走纯 Rust 的 `faer` 稀疏/稠密直接解；奇异 → `FeaError("singular")`。

## `LoadControl`

```js
new LoadControl();                    // stepSize = 1
new LoadControl({ stepSize: 0.25 });  // 每步 t += 0.25
```

- 伪时间 `t` 从 0 开始；**每成功一步 `t += stepSize`**，本步荷载 = `series.factor_at(t) · p_load`。
- 默认时间序列 `LinearSeries`：`factor(t) = t` → 每步荷载按 `t` 线性增长（`t = 1, 2, 3 …` 时位移 `[u₁, 2u₁, 3u₁, …]`）。
- `ConstantSeries`：荷载恒定，每步都是同一个平衡解（常用于先加恒载再位移控制）。
- 每步都不收敛 → 抛 `FeaError("convergence")` 并回滚，`t` 不前进。

### `PlainPattern.eleLoad(el, opts)` — 单元荷载

```js
const p = m.plainPattern(new ConstantSeries());
p.nodalLoad(n3, { fx: 1 });
p.eleLoad(quad, { type: "bodyForce", values: [0, -1] });               // 2D 单位体积力 [bx, by]
p.eleLoad(quad, { type: "surfaceLoad", edge: 2, values: [0, -2] });    // 2D：1-based 边号；面力（乘厚度）
p.eleLoad(brick, { type: "bodyForce", values: [0, 0, -1] });           // 3D 单位体积力 [bx, by, bz]
p.eleLoad(brick, { type: "surfaceLoad", face: 2, values: [0, 0, -2] }); // 3D：1-based 面号 1..6；单位面积力
p.eleLoad(shell, { type: "bodyForce", values: [0, 0, -1] });           // 壳：h·∫Nᵀ b dA
p.eleLoad(shell, { type: "surfaceLoad", values: [1, 0, 0] });          // 壳：整面（省略 edge/face → 1）
```

- 等价节点荷载由单元换算（体荷载 `∫Nᵀ b dV`；边/面荷载 `∫Nᵀ t̄ dS`，2D 乘厚度；边 k = 局部节点 k→k+1，
  循环；quad / SSPquad 1..4、tri31 1..3；3D 面号 1 = z 底、2 = z 顶、3..6 = 各侧面），追加到该 Plain 模式的
  节点荷载，因此与 `nodalLoad` 同样参与 `load_factor · series.factor_at(t)`、`loadConst`、`setTime`、位移控制。
- **`edge` 与 `face` 同义且互斥**：2D 用 `edge`、3D 用 `face`（也可互换作别名）；同时给或都不给 → `badArgs`
  （例外：`ShellMITC4` 的整面 `surfaceLoad` 可省略两者，默认整面 1）。
  索引非整数 / `< 1` / 单元越界 / `values` 长度 ≠ `ndm` → `badArgs`；非有限值 → `nonFinite`；
  不支持的单元（`Truss` / 梁等）→ `unimplemented`。
- 支持单元：`FourNodeQuad` / `Tri31` / `SSPquad`（2D）· `Brick` / `SSPbrick`（3D）· `ShellMITC4`（壳）。
  壳：`bodyForce`（单位体积力 `[bx,by,bz]`，`h·∫Nᵀ b dA`）；`surfaceLoad` 为整面面力（`[tx,ty,tz]`，`∫Nᵀ t dA`），
  可省略 `edge/face`（默认 1）或给 `face: 1` / `edge: 1`；`face/edge ≠ 1` 或 `< 1` → `badArgs`。
  注：`SSPquad` / `SSPbrick` 的体荷载采用与 OpenSees 3.8 相同的节点体积权（矩形/长方体上与 `∫N b dV`
  一致；畸变单元上可能与 2×2 Gauss 精确积分略有差异）；`Brick` 为 2×2×2 Gauss 精确积分。

### 刚性隔板 `m.rigidDiaphragm(opts)` — 静力约束

```js
import { ElasticMembranePlateSection, ShellMITC4 } from "fea.js";
const m = new Model({ ndm: 3, ndf: 6 });
// ... 节点 1..9（xz 平面墙，y=0），单元 1..4（ShellMITC4），底边节点 1,2,3 固定 ...
m.rigidDiaphragm({ direction: 2, master: n8, nodes: [n7, n9] });  // 法向 y（xz 平面）：约束从节点 ux/uz/ry
const a = m.analysis("static", { solver: "bandGeneral" });
const res = a.run(1);                    // 主从变换 K_r = Tᵀ K T, P_r = Tᵀ P；u = T u_r
```

- `direction`：平面**法向轴** `1 | 2 | 3` 或 `"x" | "y" | "z"`：`1` = yz 平面、`2` = xz 平面、`3` = xy 平面。
  模型必须 `ndm = 3, ndf = 6`（否则 `badArgs`）；方向非法 / NaN/Inf → `badArgs` / `nonFinite`。
- `master` 真实 `Node` 句柄；`nodes` 非空 `Node` 句柄数组（slave 列表；不含 master、不重复、跨隔板不重复）。
- 同平面校验：slave 沿法向坐标须与 master 相等（容差 `1e-9 · max(1, 尺度)`）；否则 `badArgs`（消息含 `plane`）。
- 小转动主从运动学（`dir=2` 为例）：`ux_s = ux_m + (z_s−z_m) ry_m`、`uz_s = uz_m − (x_s−x_m) ry_m`、
  `ry_s = ry_m`；`dir=1`：`uy_s = uy_m − (z_s−z_m) rx_m`、`uz_s = uz_m + (y_s−y_m) rx_m`、`rx_s = rx_m`；
  `dir=3`：`ux_s = ux_m − (y_s−y_m) rz_m`、`uy_s = uy_m + (x_s−x_m) rz_m`、`rz_s = rz_m`。其余 dof 自由。
- 求解：保留自由度 = 未固定的非从 dof；`K_r = Tᵀ K T`、`P_r = Tᵀ P`；解 `u_r` 后 `u = T u_r`。支持静力
  LoadControl 的 `Linear` / `NewtonRaphson` / `ModifiedNewton`（Newton 每轮先解 `K_r Δu_r = Tᵀ(P−f_int)`、更新 `u`，再判 `‖Δu‖₂ < tol`，与无隔板一致；线性弹性步 2 次迭代；极小荷载仍求解）；失败回滚。
- 支持多隔板/多层；主节点部分 dof 可再 `fix`；从节点受约束 dof 若已 `fix` → 求解时 `badArgs`。
- `m.reactions()`：全部 dof 为 `f_int − P`（固定 dof = 支座反力，从 dof = 约束反力；主节点对应 dof 为
  从节点约束力之和，与从节点约束力自平衡；其余自由 dof ≈ 0）；总反力和 = −总外载。
  `m.systemMatrix()` 仍返回**未凝聚**完整 `K`。**仅静力**：`transient` 与 `DisplacementControl` 遇隔板返回
  `unimplemented`。

### 等自由度与刚性连接 `m.equalDOF` / `m.rigidLink` — 静力约束

```js
m.equalDOF(n2, n3, [1, 2, 3]);         // 从节点 n3 的 dof 1,2,3（1-based）= 主节点 n2 的同号 dof
m.rigidLink("bar", n2, n3);            // 刚杆：从节点平动 = 主节点，转动不约束
m.rigidLink("beam", n2, n3);           // 刚梁：2D ux_s = ux_m − Δy·rz_m、uy_s = uy_m + Δx·rz_m、rz_s = rz_m；3D u_s = u_m + θ_m × Δx、θ_s = θ_m
```

- `m.equalDOF(master, slave, dofs)`：`dofs` 为 **1-based** 整数数组（非空、每项 `1..=ndf`、不重复）；`master`/`slave` 真实 `Node` 句柄且 `master != slave`；缺失/非句柄/非数组/空/非整数/越界 → `badArgs`（消息含 `1-based`、`1..=ndf`）；`NaN`/±Infinity → `nonFinite`；节点不存在/自约束/重复 dof → `badArgs`。
- `m.rigidLink(type, master, slave)`：`type` ∈ `"bar"`（平动相等、转动不约束）/ `"beam"`（全部 dof 按主节点小转动刚体运动学；仅 2D `ndm=2, ndf=3` 或 3D `ndm=3, ndf=6`，其它含 `ndf=2` → `badArgs`）。
- **同一从 dof 只允许一条约束**：`equalDOF` 之间、`equalDOF` ↔ `rigidLink`、与 `rigidDiaphragm` 从 dof 双向冲突 → 创建期 `badArgs`（`already constrained`）；失败不改状态；主从链允许、环 → 求解期 `badArgs`（`cyclic`）；主 dof 固定 → 从 dof 约束为 0；从 dof 已固定 → 求解期 `badArgs`（`fixed (conflicting constraints)`）。
- 支持范围与 `rigidDiaphragm` 相同：静力 `LoadControl` 全算法与 `MinUnbalDispNorm`；`DisplacementControl` / `ArcLength` / 时程（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`。`m.reactions()` 仍为全 dof `f_int − P`；快照保留 `equalDofs` / `rigidLinks`（旧快照缺字段按空列表兼容）。
- **可选罚函数法**：第 4 参数 `opts = { method?: "transformation" \| "penalty", alpha?: number }`（缺省变换法；`method:"penalty"` 时 `alpha` 缺省 `1e8`，须有限且 `> 0`：`<=0`/非数/字符串/布尔/对象/数组 → `badArgs`，`NaN`/±Infinity → `nonFinite`；仅变换法却带 `alpha`/未知键/未知 method → `badArgs`；失败不改状态）。`g = bᵀu`（equalDOF/bar `u_s[d] − u_m[d]`；beam 2D `ux_s − ux_m + Δy·rz_m`、`uy_s − uy_m − Δx·rz_m`、`rz_s − rz_m`；beam 3D `u_s − u_m − θ_m × Δx`、`θ_s − θ_m`；链各行独立），`f = α g b`、`K = α b bᵀ`；**不可与变换法约束或 `rigidDiaphragm` 混用**（`badArgs`，`cannot mix`）；纯 penalty 模型静力支持 `LoadControl` 7 算法 / `MinUnbalDispNorm` / `DisplacementControl` / `ArcLength`，时程（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（消息含 `penalty`）；`reactions()` 含罚力；快照仅 penalty 条目追加 `method`/`alpha`（变换法条目不变、严格校验）；示例 `penalty_constraints.js`。

### 规定节点位移时程 `m.imposedMotion(opts)` — 静力 `LoadControl`

```js
// 支座沉降：固定端节点 1 的 ux（dof 1，1-based）按 0.01·t 下沉；其余自由度照常求解
m.imposedMotion({ node: n1, dof: 1, series: new LinearSeries({ factor: 0.01 }) });
m.analysis("static", {}).run(3);              // t=3：u1 = 0.03；反力 = f_int − P（全 dof）
n1.disp();                                    // 规定 dof = series(t_new)
m.reactions();                                // 规定 dof 反力非零且平衡

// 悬臂梁支座转动（Trig）/ 循环位移（Path）/ 非固定 dof（节点 2 的 uy 也允许）
m.imposedMotion({ node: base, dof: 3, series: new Trig({ tStart: 0, tEnd: 100, period: 4, factor: 0.01 }) });
m.imposedMotion({ node: n2, dof: 1, series: new Path({ dt: 1, values: [0, 0.02, 0, -0.02], useLast: true }) });
```

- **选项**：`{ node: Node, dof: number, series }`；`node` 真实 `Node` 句柄；`dof` **1-based** 整数值 `1..=ndf`（固定与未固定 dof 均可：未固定 dof 视为约束 dof、不进自由表）；`series` = `LinearSeries` / `ConstantSeries` / `Path` / `Trig`（复用 `uniformExcitation` 的序列解析）。未知键 / 缺键 / 非对象 / 裸 Node 句柄 / 非法 `series` → `badArgs`；`dof` 非数 / 字符串 / 布尔 / `null` / 小数 / 越界 → `badArgs`（消息含 `1-based`、`1..=ndf`）；`NaN`/`±Infinity` → `nonFinite`；失败调用不改状态。
- **语义**：每步末 `t_new = t_old + stepSize` 令该 dof 位移 = `series.factor_at(t_new)`（`disp == dispCommit == series(t_new)`）；其余自由 dof 按平衡求解（线性 `K_ff u_f = P_f − K_fc u_c`；Newton 迭代只在自由 dof）；`f_int` 在含规定位移的完整位移上装配，`reactions()` 仍为全 dof `f_int − P`（无外载时 `ΣR = 0`）。等效支座沉降 / 规定位移（轴向杆两端沉降 `N = EA·(u2 − u1)/L`、梁转动沉降 `M = 3EIθ/L`、刚体平动/转动零内力）。
- **t=0 初始状态**：创建成功即 `disp = dispCommit = series(0)`（`Path` 首值、`Constant` 常数立即生效；`Linear` 为 0），**不求解、不改反力、不更新单元状态**；首步按 `t_new = stepSize` 求解。`loadConst` 不影响规定位移（始终按 `t_new` 求值）。
- **校验与互斥**：节点不存在 / `dof >= ndf` / 重复 `(node, dof)` / 该 dof 已是 `rigidDiaphragm`·`equalDOF`·`rigidLink` 的从 dof → `badArgs`（`already constrained`）；模型存在任意主从约束 → `unimplemented`；已有 imposedMotion 时再创建 `rigidDiaphragm`/`equalDOF`/`rigidLink` → `unimplemented`；`series` 初值或步内 `t_new` 非有限 → `nonFinite`（步内回滚）。
- **支持范围**：仅静力 `LoadControl`（`Linear` / `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）；`DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` / 全部时程积分器（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（消息含 `imposedMotion`，入口前置、状态不变）。
- **快照**：`toJSON()` 增 `imposedMotions: [{node, dof, series}]`（`dof` 0-based；`series` 为 `Linear`/`Constant`/`Path`/`Trig` 格式；位于 `rigidLinks` 之后、`patterns` 之前）；二进制新增 `ImposedMotion` 记录；旧快照缺字段/缺记录 → 空列表兼容；畸形 → `badArgs`（含 `imposedMotions[i]` 路径）；恢复不重放 `series(time)`（保留 `disp`/`dispCommit`，往返逐字节、中途恢复续算与连续逐字节一致）；自定义 `TimeSeries` 快照 `unimplemented`。

## `DisplacementControl`

```js
const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});

m.plainPattern().nodalLoad(n2, { fx: 1 });   // 参考荷载（Linear 序列）→ 让 t 可解
const r1 = a.run(1);   // 受控 dof 位移 += step；r1.time = 参考荷载因子
```

- 每步把节点 `node` 的 dof（名字 `"ux"`… 或 1-based 数字）位移**增加 `step`**，并保持该 dof 的本步位移固定。
- 荷载因子 / 伪时间 `t` 是未知量，与其余自由 dof 的位移一起由增广方程 `K·Δu − (dP/dt)·Δt = R` 解出（残差判据 `‖R‖₂ < tol`）。
- 需要有参考荷载（Linear 序列的 pattern，例如 `m.plainPattern().nodalLoad(n2, { fx: 1 })`）才能确定 `t`；没有的话增广矩阵奇异 → `singular`。
- `run(1)` 返回的 `res.time` 就是当前的荷载因子 `t`（对线性参考荷载 = 该参考荷载的放大倍数）。
- `dof` 为固定 dof → `badArgs`；`step` 为 0 → `badArgs`；算法不能用 `Linear`（可用 `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）。
- 合适的 `step` 大小直接影响收敛：下降段建议用小步长。

## `ArcLength`（弧长法）

```js
import { ArcLength, NewtonRaphson } from "fea.js";

const a = m.analysis("static", {
  integrator: new ArcLength({ step: 0.003 }),   // 位移范数约束 ‖Δu‖₂ = Δs
  algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
});
const r = a.run(1);   // r.time = 荷载因子（越过峰值后可下降）；r.norms[0] = 最终残差 ‖R‖₂
```

- 每步从当前收敛状态出发，自由 dof 位移增量满足 `‖Δu‖₂ = Δs`（**位移范数**柱面弧长，无额外荷载权重参数）。
- 预测：步首 `R0 = P(t0) − f_int(u0)`、`q = K⁻¹ dP/dt`、`r = K⁻¹ R0`；`r = 0` 时 `Δu_pred = q·sign·Δs/‖q‖`
  （首步 `sign=+1`，之后延续上一步位移增量方向）；`r ≠ 0`（`Path` / 非零偏移 `Trig` 等非零初始荷载）解
  `‖r + q·Δt‖ = Δs` 的二次方程并取与上一步同向的根。校正：解 `K δu_r = R`、`K δu_q = dP/dt`，由约束二次
  方程求荷载因子增量 `δt`（两实根中取与当前 `Δu` 同向的根），更新 `Δu`、`Δt`、`t`。
- 收敛判据 `‖R_free‖₂ < tol`（`NormUnbalance`）；`r.norms` 记录最终残差 `‖R_free‖₂`。每步至少 1 次校正
  （线性弹性步 `iterations = [1]`）；收敛后写反力并提交。
- 需要非零 `dP/dt`（默认 `LinearSeries` 参考荷载；`ConstantSeries` / `loadConst` 冻结 / 无荷载 / `Path` 冻结段 /
  `Trig` 窗口外 → `badArgs`）。
- 算法**仅支持 `NewtonRaphson` / `ModifiedNewton`**（未指定时默认 `NewtonRaphson`；显式 `new Linear()` → `badArgs`）；
  新增的 `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` 与 `ArcLength` 组合在 `analysis(...)` 构造期
  即返回 `badArgs`（消息 `ArcLength supports only NewtonRaphson/ModifiedNewton`），不会静默输出违反
  `‖Δu‖₂ = Δs` 的状态；**不支持** `rigidDiaphragm` / `equalDOF` / `rigidLink`（`unimplemented`）。
- `run(0)` 仍校验 `step` / 算法 / 主从约束（`rigidDiaphragm` / `equalDOF` / `rigidLink`）；合法参数下为空操作。
- 失败（无实根 / 不收敛 / 奇异）→ 退回上一收敛步（位移 / 材料 / `time`）并抛 `FeaError`，可换 `maxIter`
  或更小 `step` 继续。
- 峰后 `toJSON()` / `saveBinary()` 快照保存方向状态；恢复后新建 `ArcLength` 继续沿原分支（旧快照缺方向字段时
  首步方向未知，可能回弹）。
- 适合软化 / 极限点 pushover（`r.time` 先升后降）；极限点附近某些采样 / 多自由 dof / 数值上切线恰为零时
  求解可能报 `singular`，用有限 `Δs` 采样通常可平滑越过。

## `MinUnbalDispNorm`（自适应荷载步）

```js
import { MinUnbalDispNorm, NewtonRaphson } from "fea.js";

const a = m.analysis("static", {
  integrator: new MinUnbalDispNorm({ dlambda1: 0.05, Jd: 5, minLambda: 1e-8, maxLambda: 0.3 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});
a.run(15);   // 每步 t += Δλ；下一步 Δλ 按上一步迭代次数 k 自适应
```

| 选项 | 默认 | 说明 |
|---|---|---|
| `dlambda1` | — | 首步荷载增量（非 0 有限；负值允许 → 方向保持） |
| `Jd` | `5` | 目标迭代次数（整数 `>= 1`） |
| `minLambda` | `1e-8` | 增量绝对值下限（`> 0`） |
| `maxLambda` | `1e6` | 增量绝对值上限（`>= minLambda`） |

- 每步以 `t_new = t + Δλ` 施加 `P(t_new)`，按荷载控制式 Newton 求平衡；收敛判据 `‖αΔu‖₂ < tol`
  （`NormDispIncr`），`r.norms` 记录最终范数（既有 Newton 为 `‖Δu‖₂`，四种新算法为 `‖αΔu‖₂`；隔板路径
  `‖T αΔu_r‖₂`）。
- 算法须用非线性算法（`NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` /
  `KrylovNewton`；未指定时默认 `NewtonRaphson`；显式 `new Linear()` → `badArgs`，`analysis(...)` 构造期即拒绝）。
- 成功步后：`Δλ_next = sign(Δλ) · clamp(|Δλ| · Jd / max(k, 1), minLambda, maxLambda)`，`k` = 该步迭代次数
  （迭代多则缩步、少则增步）。**首步固定为 `dlambda1`（不裁剪）；`minLambda` / `maxLambda` 仅约束后续步**。
- 注意 `NormDispIncr` 判据是位移增量而非残差：`tol` 过松或 `ModifiedNewton` 复用旧切线时可能残差仍大却判收敛，
  并让按迭代次数调整的步长放大下一步；此外它是**绝对位移尺度**判据，高刚度/小位移模型（如 `E=1e12`、默认
  `tol=1e-10` 实测 `‖Δu‖=2e-12` 但残差 `0.95`）也可能假收敛——建议按位移尺度收紧 `tol`（≤1e-9 或更小）并用残差诊断。
- 自适应状态跨 `run(1)` 调用持久；新建 `analysis(...)` 重新从 `dlambda1` 开始；快照不保存自适应状态。
- 支持 `rigidDiaphragm` / `equalDOF` / `rigidLink`；不收敛 / 奇异 → 回滚（位移 / 材料 / `time` 不变）并抛错；换更小 `dlambda1` 可继续。

## 算法 `algorithm`

| 类 | 说明 |
|---|---|
| `new Linear()` | 一次求解、不迭代（仅对线性问题精确） |
| `new NewtonRaphson({ tol?, maxIter? })` | 全 Newton：每迭代重算切线刚度；`‖Δu‖₂ < tol` 判收敛（默认 `tol = 1e-10`, `maxIter = 30`） |
| `new ModifiedNewton({ tol?, maxIter? })` | 修正 Newton：每步内复用第一次迭代的切线（默认同上） |
| `new NewtonLineSearch({ tol?, maxIter?, eta?, minAlpha? })` | Newton 方向 + Armijo 回溯（最近 10 个残差范数的非单调参考）；默认 `eta=0.5`、`minAlpha=1e-4` |
| `new Broyden({ tol?, maxIter? })` | good Broyden 逆更新；每步以当前切线逆 `H₀=K_t⁻¹` 重置，步内不重装切线 |
| `new BFGS({ tol?, maxIter? })` | BFGS 逆 Hessian 更新；每步以当前切线逆重置；支持位移控制/弧长的非对称增广系统 |
| `new KrylovNewton({ tol?, maxIter?, maxDim? })` | Newton 方向 + Anderson(m) type-II 加速；默认 `maxDim=4`（整数 `1..=8`） |

- 6 种非线性算法默认 `tol = 1e-10`、`maxIter = 30`；`NewtonLineSearch` 的 `eta` / `minAlpha` 须在 `(0,1)`；`KrylovNewton` 的 `maxDim` 须为 `1..=8` 的整数。
- `LoadControl` / `MinUnbalDispNorm` 的收敛判据为 `‖αΔu‖₂ < tol`（`NormDispIncr`；隔板路径 `‖T αΔu_r‖₂`）；
  `DisplacementControl` 为残差 `‖R_free‖₂ < tol`；`ArcLength` 仅支持 `NewtonRaphson` / `ModifiedNewton`
  （四种新算法 + `ArcLength` → `badArgs`）。`r.norms` 记录对应最终范数：`LoadControl` / `MinUnbalDispNorm`
  为 `‖αΔu‖₂`（既有 Newton 为 `‖Δu‖₂`），`DisplacementControl` / `ArcLength` 为 `‖R_free‖₂`。
- 构造选项 `null` / `undefined` 视同缺省取默认值（如 `{ eta: null }` → 0.5）；字符串等非法类型 → `badArgs`。
- 超过 `maxIter` 仍未收敛 → `FeaError("convergence")`（`err.code`；`err.message` 含算法名）；位移/材料/`time` 回滚到上一收敛步。
- 非线性材料（`Steel01` / `Steel02` / `Concrete01` / `Concrete02` / `ElasticPP` / 纤维截面梁柱）必须配合非线性迭代算法；`Linear` 只做一次求解，不能跟踪屈服。
- 四种新算法仅用于静力分析；`analysis("transient", { dt, algorithm: new KrylovNewton() })` 等 → `unimplemented`。
- 实测参考：Concrete01 1-DOF 软化 `LoadControl 0.5×8`：NLS/Krylov `[4×8]`、Broyden/BFGS `[4,4,4,5,5,5,5,5]`；BoucWen `n=10` 单步 `P=970`：Newton 10 次、**KrylovNewton 9 次**（`maxIter=9` 时 Newton 失败、KrylovNewton 成功）；`NewtonLineSearch` 在非凸软化区更稳，但步长过大时可能比 Newton 迭代更多，并非普遍替代。在已扫描单模型上未观察到「Newton 失败而 NLS 成功」，但 3×2 网格 Steel01（`load=20, step=1, maxIter=100`，5 步）是稳定反例：Newton 失败（`NormDispIncr iter=100 norm=8.781189e-1`），NLS 成功 `[2,5,5,3,2]`，Broyden/BFGS/Krylov 亦成功，末态差 ≤3.55e-15。

## `Analysis.run(steps)`

```js
const res = a.run(1);   // 跑 1 步
// { ok: true, steps: 1, iterations: [2], time: 2 }
```

- 按当前 integrator / algorithm 连续跑 `steps` 步；任何一步失败 → 抛出 `FeaError`（`convergence` / `singular` / `nonFinite` …），后续步不再执行。
- `iterations`：本次 `run` 各步的迭代次数（`Linear` 为 `[1]`）；`norms`：各步收敛测试的最终范数。
- `a.run(n)` 中途失败时，已经成功的步仍计入 `a.iterations()` / `a.testNorms()`（与 recorder 一致），失败步不计。
- `time`：结束时的伪时间 / 荷载因子。

## 失败与回滚

任何失败（不收敛、求解奇异、状态确定错误）都会：

1. 把节点位移、材料/截面状态、`time` 以及**所有单元查询结果**（`basicForce()` / `basicDeformation()` / `force()` / `sectionForce()` / `sectionDeformation()` / `axialForce()` / `stress()` / `strain()`）**回滚到上一收敛步**；
2. 抛出 `FeaError`；
3. 模型停留在「最后一个收敛步」，可以继续调 `a.run(...)`（换小步长 / 更多迭代）接着算。

## 动力时程（`"transient"`）

```js
const a = m.analysis("transient", {
  dt: 0.05,                                              // 必填：时间步（> 0）
  integrator: new Newmark({ gamma: 0.5, beta: 0.25 }),   // 可省略（默认平均加速度法）
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),  // 可省略（默认 Linear）
});
const r = a.run(1);      // 1 步：t += dt
```

| 入口 | 说明 |
|---|---|
| `new Newmark({ gamma?, beta? })` | 默认 `gamma = 0.5, beta = 0.25`（平均加速度法）；`beta > 0`、`gamma ≥ 0` |
| `new HHT({ alpha? })` | HHT-α；`alpha ∈ [0, 1]` 默认 `0.9`（`alpha = 1` ≡ Newmark 平均加速度法，越小数值阻尼越强）；`γ = 1.5 − alpha`，`β = (2 − alpha)²/4` |
| `new TRBDF2()` | TRBDF2（无选项）；交替整步「梯形 = Newmark(0.5, 0.25)」与「BDF2」 |
| `new GeneralizedAlpha({ rhoInf?, alphaM?, alphaF?, gamma?, beta? })` | 广义-α（Chung–Hulbert 1993）。默认 `rhoInf = 1`（`alphaM = alphaF = 0.5, gamma = 0.5, beta = 0.25`，线性问题等价于 `Newmark(0.5, 0.25)`，非线性不等价）；`rhoInf ∈ [0, 1]` → `α_m = (2ρ−1)/(ρ+1)`、`α_f = ρ/(ρ+1)`、`γ = 1/2 − α_m + α_f`、`β = (1 − α_m + α_f)²/4`；或成对给 `alphaM ∈ [-1, 0.5]`、`alphaF ∈ [0, 0.5]`、`alphaM ≤ alphaF`（与 `rhoInf` 同给 → `badArgs`；getter `rhoInf` 反推 `(1+alphaM)/(2−alphaM)` 且校验一致；仅给 `gamma/beta` 时 `rhoInf=1`）；显式 `gamma/beta` 须满足 `γ ≥ 1/2 − α_m + α_f` 且 `β ≥ (γ + 1/2)²/4`。`rhoInf = 0` 高频耗散最强，`0.8` 常用折中；`null`/`undefined` 取默认，未知键 → `badArgs`；首步 `t=0` 的 `a_0` 只在有质量自由 dof 子空间求解（零质量自由 dof `a_0=0`，缩减奇异 → `badArgs`） |
| `new ExplicitDifference()` | 中心差分显式（无选项，`null`/`undefined`/`{}` 可；未知键 → `badArgs`）。要求**对角/集中质量**（先合并同位置三元组，非对角 `|M_ij| > 1e-12·max|M_kk|` → `badArgs`，旋转集中质量舍入噪声容忍；自由 dof 质量 `> 0`）、**仅 `alphaM` 质量比例阻尼**（`betaK`/`betaKinit`/`betaKcomm` 非零 → `badArgs`）；条件稳定 `ω_max·dt < 2`（不自动调整 `dt`，`dt > 2/ω_max` 发散，`dt = 2/ω_max` 为中性稳定边界：`v0=0` 有界交替、`v0≠0` 有界线性漂移，超临界至非有限 → `nonFinite`） |
| `n.mass({ ux?, uy?, … })` | 节点**对角质量**（未给的 dof = 0） |
| `m.rayleigh({ alphaM?, betaK?, betaKinit?, betaKcomm? })` | `C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c`（`K_t` 当前切线、`K_0` 段首切线、`K_c` 上一收敛步切线；4 项缺省 0、均须 `≥ 0`；调用即重置 `K_0`/`K_c` 开新段，并清空模态阻尼） |
| `m.modalDamping({ ratios: [[mode, zeta], ...] })` | 按振型指定阻尼比：`C_modal = M Φ diag(2 ζ_i ω_i) Φᵀ M`（自由 dof；`Φ`/`ω` 取自调用时刻切线 `K` 与质量 `M` 的前 `max_mode+1` 阶 M-归一振型，与 `eigen` 同源、只读）。`ratios` 非空、`mode` 0-based 整数、重复 mode 拒绝、`0 ≤ ζ < 1`、`mode < 自由 dof 数`；`K` 非正定 / `M` 全零 / 无自由 dof → `badArgs`；与 `m.rayleigh` 互斥（后设置者生效，设置成功清空 Rayleigh 4 项与 `K_0`/`K_c`）；`rigidDiaphragm` → `unimplemented`；仅 `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` 支持（`ExplicitDifference` → `badArgs`，`run(0)` 也校验）；启用期间 `toJSON()` / `saveBinary()` → `unimplemented`（消息含 `modal damping`）；`C_modal` 稠密（`O(n_free²)`）→ 小-中模型 |
| `m.clearModalDamping()` | 清除模态阻尼，回到默认无阻尼（快照、显式积分器恢复可用） |
| `n.vel()` / `n.accel()` | 速度 / 加速度（最近一次提交的值） |
| `a.run(steps)` 的 `res.time` | 结束时刻（每步 `+ dt`） |

- 运动方程：`M·a + C·v + f_int(u) = P(t)`，每步 `t_new = time + dt`，荷载按 `P(t_new)` 取
  （`ConstantSeries` 恒定；`LinearSeries` → 第 k 步荷载 ∝ k·dt）。
- 每步：Newmark 递推 → 解 `K_eff = K_t + a0·M + a1·C`（`a0 = 1/(β·dt²)`，`a1 = γ/(β·dt)`）→ 收敛后写回 `vel` / `accel` 并提交。
  `Linear` 算法一步求解（线性问题精确）；`NewtonRaphson` / `ModifiedNewton` 迭代到 `‖Δu‖₂ < tol`。
- 任何失败（不收敛 / 奇异 / 状态错误）→ 抛 `FeaError` 并回滚：节点位移/速度/加速度、材料与截面状态、单元查询结果、时间全部回到上一收敛步。
- 质量矩阵 `M` = 节点对角质量（`node.mass`）+ 单元质量（`Truss` / `ElasticBeamColumn2D` / `ElasticBeamColumn3D` / `DispBeamColumn2D` / `ForceBeamColumn2D` 的 `rho` 与 `consistent`，`m = rho·A·L`，纤维梁 `A = Σ 纤维 A`）。Rayleigh 阻尼 `C = αM·M + βK·K` 作用于总 `M`。
- HHT-α：`M a_{n+1} + [alpha·C v_{n+1} + (1−alpha)·C v_n] + [alpha·f_{n+1} + (1−alpha)·f_n] = alpha·P_{n+1} + (1−alpha)·P_n`（`f_n` 步首装配；反力按最终状态 `f_int + M a + C v − P_{n+1}`）。
- TRBDF2：第 1 步（及 `dt` 变化 / `time = 0` 后）做梯形整步；下一步做 BDF2：`u_{n+1} = (4/3)u_n − (1/3)u_{n−1} + (2/3)dt·v_{n+1}`、`v_{n+1} = (4/3)v_n − (1/3)v_{n−1} + (2/3)dt·a_{n+1}`（`k_h = 3/(2dt)`，`K_eff = K_t + k_h² M + k_h C`），之后交替。奇偶/历史跨 `a.run` 调用持续；失败步不推进；中间插入其它积分器的步后从梯形重开。
- GeneralizedAlpha：`M a_{n+1−α_m} + C v_{n+1−α_f} + f_int(u_{n+1−α_f}) = (1−α_f)P_{n+1} + α_f P_n`，`a_{n+1−α_m}=(1−α_m)a_{n+1}+α_m a_n`、`v_{n+1−α_f}=(1−α_f)v_{n+1}+α_f v_n`、`u_{n+1−α_f}=(1−α_f)u_{n+1}+α_f u_n`；Newmark 运动学（`γ, β`）；`K_eff = (1−α_m)/(βdt²)·M + (1−α_f)·[(1 + βK·γ/(βdt))K_t + (βKinit·K_0 + βKcomm·K_c)·γ/(βdt) + αM·γ/(βdt)·M]`（`K_t` 在 `u_{n+1−α_f}` 处；Rayleigh 4 项权重）；首步（`t = 0`）自动按 `t = 0` 平衡确定 `a_0 = M⁻¹(P_0 − C v_0 − f_int(u_0))`（仅在有质量自由 dof 子空间求解；零质量自由 dof `a_0=0`，缩减奇异 → `badArgs`）；反力按最终状态 `f_int + M a + C v − P_{n+1}`。`rhoInf = 0` 时 Ω = 2 谱半径约 `0.7071`；`rhoInf = 0.5` 时 Ω = 1 / 2 / 10 谱半径 `0.9893127860 / 0.9371323065 / 0.6825284215`；`rhoInf = 1` 无高频耗散。
- ExplicitDifference：`a_n = M⁻¹(P_n − f_n) − αM v_n`、Taylor 起步 `u_{n−1} = u_n − dt·v_n + ½dt²·a_n`、`u_{n+1} = 2u_n − u_{n−1} + dt²·a_n`；`A_{n+1} = M⁻¹(P_{n+1} − f_{n+1})`、`v_{n+1} = (v_n + ½dt(a_n + A_{n+1}))/(1 + ½αM·dt)`、`a_{n+1} = A_{n+1} − αM v_{n+1}`。**外载时刻**：位移推进取 `P(t_n)`（首步含 `P(0)`；与其它瞬态积分器用 `P(t_{n+1})` 不同），速度/加速度用 `P(t_{n+1})`。`iterations = [1]`、`norms = [0]`；`Linear` / `NewtonRaphson` / `ModifiedNewton` 均可传但跳过迭代。质量/阻尼校验在 `run(0)` 即执行（非对角判定先合并三元组，阈值 `1e-12·max|M_kk|`）；条件稳定 `dt < 2/ω_max`，`dt > 2/ω_max` 指数发散、`dt = 2/ω_max` 为中性稳定边界（无阻尼特征根 `±i`，有界交替/线性漂移）；无跨步历史（`u_{n−1}` 每步由 Taylor 重建），快照恢复续算一致。
- 单元质量已支持：`Truss`、`ElasticBeamColumn2D`、`ElasticBeamColumn3D`、`DispBeamColumn2D`、`ForceBeamColumn2D`（`rho` + `consistent`）；`ZeroLengthSection` 零长度单元无分布质量（惯性由节点质量与相邻单元质量提供）。
- 模态阻尼：`C_modal = M Φ diag(2 ζ_i ω_i) Φᵀ M`（`ΦᵀMΦ = I` → `ΦᵀC_modalΦ = diag(2 ζ_i ω_i)`，对称半正定、秩 ≤ 指定模态数；固定 dof 行/列为 0）。切线 `K_eff` 并入 `w·a1·C_modal`（Newmark 族：`w = 1` / HHT `w = alpha`）、`k_h·C_modal`（TRBDF2 BDF2，`k_h = 3/(2dt)`）、`(1−α_f)·a1·C_modal`（GeneralizedAlpha）；残差/反力 `C v` 与 GA 首步 `a_0 = M⁻¹(P_0 − C v_0 − f_int(u_0))` 同样含 `C_modal` 项；所有 solver 种类可用。`ExplicitDifference` 不支持（`badArgs`，消息含 `ExplicitDifference does not support modal damping`）；`Φ`/`ω` 绑定**调用时刻**切线（材料屈服 / 单元改动后不自动更新，需重新调用 `m.modalDamping`）；模态生效期间快照 `toJSON()` / `saveBinary()` 拒绝（`unimplemented`，消息含 `modal damping`），`clearModalDamping()` 后恢复；与 `m.rayleigh` 互斥（后设置者生效）；`set + clear` 后 `toJSON()` 逐位一致。

## 地震动激励与时程序列

```js
import { Path, Trig } from "fea.js";

const ag = new Path({ dt: 0.05, values: [0, 1, 2, 1, 0, -1], factor: 2 });   // a_g(t) = 2·v(t)
m.uniformExcitation({ direction: "ux", series: ag });   // direction: 1..ndm 或 "ux"/"uy"/"uz"
m.loadConst({ time: 0 });        // 冻结当前荷载因子并把时间重置为 0
m.setTime(2.0);                  // 只改时间（不动已冻结荷载）
```

| 入口 | 说明 |
|---|---|
| `new Path({ dt, values, factor?, startTime?, useLast? })` | 分段线性时序：`t < startTime` → 0；区间内线性插值；`t ≥ startTime+(n−1)·dt` → `useLast ? 末值 : 0`（缺省端点也是 0）；结果 ×`factor` |
| `new Trig({ tStart, tEnd, period, factor?, shift?, zeroShift? })` | 正弦时序：窗口 `[tStart, tEnd]` 内 `zeroShift + factor·sin(2π(t−tStart)/period + φ)`，`φ = shift − (period/2π)·arcsin(zeroShift/factor)`；窗口外 0 |
| `m.uniformExcitation({ direction, series })` | 地震动激励：等效荷载 `P_eff(t) = −a_g(t)·(M·r_dir)`（`M` = 节点 + 单元质量；`a_g(t) = series.factor_at(t)`）。`direction`：`1..ndm` 或 `"ux"`/`"uy"`/`"uz"`；可多个叠加 |
| `m.loadConst(opts?)` | 冻结调用时已存在的 Plain / UniformExcitation 模式（`loadConst()` 不改 `time`；`{ time }` 同时重设 `time`）；之后新增的模式不冻结 |
| `m.setTime(t)` | 直接设 `time = t` |

## 结果读取

| 调用 | 说明 |
|---|---|
| `node.disp()` | 节点位移 `Float64Array(ndf)`（最近一次提交） |
| `m.reactions()` | 全长反力 `Float64Array(n_nodes·ndf)`；固定 dof 为支座反力，自由 dof ≈ 0；有刚性隔板时为 `f_int − P`（从节点受约束 dof 为约束反力，主节点对应 dof 为从节点约束力之和） |
| `el.axialForce()` / `el.force()` / `el.basicForce()` / `el.basicDeformation()` / `el.sectionForce()` / `el.sectionDeformation()` | 单元查询，见 [单元与截面](elements.md) |
| `m.systemMatrix()` | 当前状态的全局切线刚度（COO 三元组，未消去约束）；`m.systemMatrix({ binary: true })` → `ArrayBuffer`（COO little-endian：`u32 n | u32 nnz | f64 values[nnz] | u32 rows[nnz] | u32 cols[nnz]`，总长 `8 + 16·nnz`） |
| `m.massMatrix()` | 全局质量矩阵 `M`（COO 三元组，与 `systemMatrix()` 同形；节点质量 + 单元质量）；`m.massMatrix({ binary: true })` → `ArrayBuffer`（同布局） |
| `a.iterations()` | 自创建以来每个成功步的迭代次数（`number[]`，多次 `run` 累积） |
| `res.norms` | 本次 `run` 每步收敛测试的最终范数（时程 / 荷载控制或自适应步 + 既有 Newton = `‖Δu‖₂`；+ 新增四种算法 = `‖αΔu‖₂`（隔板路径 `‖T αΔu_r‖₂`）；静力 `Linear` = 该步 `‖u_free‖₂`；位移控制与弧长法 = 残差 `‖R_free‖₂`） |
| `a.testNorms()` | 自创建以来各成功步的收敛范数（累积；定义同 `res.norms`） |
| `a.time` | 当前模型时间 |
| `res.time` | 当前伪时间 / 荷载因子 |
| `m.envelopeRecorder(opts)` | 包络记录器：选项/校验同 `recorder`（含单元新字段/分量与 `every`）；每 `every` 个成功步更新 `max()`/`min()`/`absMax()` + `maxTime()`/`minTime()`/`absMaxTime()`（首次达到；无样本 → `NaN`；NaN 样本计 `length` 不参与极值）· `length`（采样样本数）· `every` · `stepsSinceRecord` · `clear()`（清空并相位归零） |

## 诊断与记录（recorder）

```js
const rDisp = m.recorder({ node: n2, dof: "ux" });                    // response 默认 "disp"
const rVel  = m.recorder({ node: n2, dof: "ux", response: "vel" });   // "disp" | "vel" | "accel" | "reaction"
const rAx   = m.recorder({ element: el, field: "axialForce" });       // 标量
const rBf1  = m.recorder({ element: el, field: "basicForce", component: 1 }); // 分量 0-based
const rStr  = m.recorder({ element: quad, field: "stress", component: 0 });
// 多节点/多自由度向量：nodes 外层 × dofs 内层；width = nodes.length * dofs.length
const rVec  = m.recorder({ nodes: [n2, n3], dofs: ["ux", "uy"] });
rVec.width;      // 4（标量记录器为 1）；第 s 样本第 c 通道 = values[s*width + c]
rVec.toCSV();    // "time,c0,c1,c2,c3\n..."；width=1 仍为 "time,value\n..."
// m.envelopeRecorder({ nodes: [n2], dofs: [1] }) → FeaError("badArgs")（包络不支持向量）

// 文件 sink（仅 Node 入口 dist/index.js）：创建时覆盖写初文件（仅表头）；
// 每次 a.run(...) 成功后同步覆盖写完整当前内容 rec.toCSV()；run 抛错不刷新；sink 不进入快照
const rSink = m.recorder({ node: n2, dof: "ux", sink: "out/ux.csv" });              // 字符串 = { path, format: "csv" }
const rSink2 = m.recorder({ node: n2, dof: "uy", sink: { path: "out/uy.txt", format: "text" } });
rSink.flushSink();        // 手动重写当前完整内容（无 sink → no-op）
// m.envelopeRecorder({ ..., sink }) → FeaError("badArgs")（Envelope 无 CSV/text 导出）
// 浏览器入口含 sink → FeaError("badArgs")（Node entry only），且不引入 node:fs
// 单元 field：axialForce | basicForce | basicDeformation | sectionForce | sectionDeformation | stress | strain
// 采样定时器：every = 正整数间隔（默认 1 = 每个成功步记录；第 every、2·every… 个成功步采样）
const rSlow = m.recorder({ node: n2, dof: "ux", every: 2 });
const eSlow = m.envelopeRecorder({ node: n2, dof: "ux", every: 3 });

a.run(10);
rDisp.length;        // 10（每个成功步记一条；失败步不计）
rDisp.values();      // Float64Array(10)
rDisp.times();       // Float64Array(10) —— 每步后的 time
rDisp.toCSV();       // "time,value\n…"
rDisp.clear();       // 清空历史并相位归零（every 不变；仍继续记录）
rSlow.length;        // 5（every=2 → 第 2,4,6,8,10 步）
rSlow.every;         // 2
rSlow.stepsSinceRecord; // 0..every-1

// 包络记录器：只保留极值与首次达到时刻
const eUx = m.envelopeRecorder({ node: n2, dof: "ux" });
eUx.max(); eUx.maxTime(); eUx.min(); eUx.minTime(); eUx.absMax(); eUx.absMaxTime();
eUx.length; eUx.clear();

// 二进制矩阵导出：{ binary: true } → ArrayBuffer（COO little-endian）
const kbuf = m.systemMatrix({ binary: true });
const nnz = new DataView(kbuf).getUint32(4, true);
const kvals = new Float64Array(kbuf, 8, nnz);
```

- 记录发生在每个成功步完成（状态提交、时间更新）之后；`disp`/`vel`/`accel`/`reaction` 取节点已提交状态，单元字段取该 `Element` 响应（按 `basicForce()` / `sectionForce()` / `stress()` 等展平顺序取第 `component` 个分量，0-based）。`every`（默认 1）为采样间隔：每条记录器独立计数，每 `every` 个成功步采样一次（第 `every`、`2·every`… 个成功步）；失败步与 `run(0)` 不推进相位；`every` 须为 `1..=4294967295` 的整数（`null`/`undefined` 默认 1；`NaN`/`±Infinity` → `nonFinite`，其余非法 → `badArgs`）。
- 向量记录器（`{ nodes, dofs, response?, every? }`）：`nodes` 非空 `Node` 句柄数组、`dofs` 非空 1-based 整数或 dof 名数组（保持输入顺序、允许重复）；`width = nodes.length*dofs.length`；`values` 扁平（`values.length == times.length*width`），第 s 样本第 c 通道 = `values[s*width + c]`（`c = node 索引 * dofs.length + dof 索引`）；不能与 `node`/`dof`/`element`/`field`/`component` 混用；仅 `recorder` 支持向量，`envelopeRecorder` 对 `{ nodes, dofs }` 返回 `badArgs`。
- `dof` 可写 dof 名（`"ux"`/`"uy"`/`"rz"`…）或 1-based 序号；节点标量、向量与单元记录三选一、选项严格校验（未知键/未知字段/非负整数外 `component`/非法 `every` → `badArgs`；可选字段 `null`/`undefined` 视同缺省，节点给 `component:null`/`field:null`/`response:null` 视同未给）；该单元不支持该字段或 `component` 越界在创建时 `badArgs`（消息含元素 tag/field/component）；旧 `{ element, field: "axialForce" }`（`component` 缺省/`null`/0）对不支持轴向力的元素保持 `unimplemented`；记录时响应缺失/变短记 `NaN`（包络计数但不参与极值）。
- 快照：`toJSON()` / `saveBinary()` 保留记录器规格与历史、包络状态与采样相位（`recorders[{spec, every, stepsSinceRecord, times, values}]`、`envelopes[{spec, every, stepsSinceRecord, count, max, maxTime, min, minTime, absMax, absMaxTime}]`；向量规格 `spec = {kind:"nodeSet", nodes:[tag...], dofs:[0-based...], response}`、`values` 扁平且长度 = `times.length*width`（标量 `width=1`）；旧快照缺字段按空列表/`every=1`、`stepsSinceRecord=0` 兼容；中途快照恢复按保存相位续采样，与连续运行逐字节一致）；recorder 样本值的 `NaN`/`±Infinity` 用字符串 `"NaN"`/`"Infinity"`/`"-Infinity"` 编码；envelope 极值/时刻只允许全 `NaN` 或全有限（`count>0` 的 `±Infinity` 拒绝），并校验 `max>=min`、`absMax` 与时刻自洽、`every`/`stepsSinceRecord` 合法（否则 `fromJSON`/`loadBinary` 即 `badArgs`）。

## 模态与反应谱（`eigen` / `responseSpectrum`）

```js
const eig = m.eigen(3);                 // { numModes, eigenvalues, frequencies, periods, modeShapes }
const rs = m.responseSpectrum({
  spectrum: [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]], // [T (s), Sa (m/s²)]；分段线性，范围外端点常值
  direction: 0,          // 必填：0-based 每节点 dof 索引（ux=0, uy=1, rz=2）
  numModes: 3,           // 可省：默认 min(自由 dof 数, 6)
  combine: "CQC",        // 可省：默认 "SRSS"
  damping: 0.05,         // 可省：默认 0.05（CQC 用）
});
rs.combined.displacements; // Float64Array(节点数 × ndf)，固定 dof = 0
rs.combined.baseShear;     // 组合基底剪力
rs.modes[0];               // { mode, eigenvalue, omega, frequency, period, participationFactor,
                           //   effectiveModalMass, massRatio, spectralAccel, spectralDisp, spectralVel, baseShear }
rs.modeCorrelation;        // number[][]：CQC 为 ρ 矩阵；SRSS 为单位阵
```

- 基于 `m.eigen` 的模态（当前切线 `K` + 节点/单元质量 `M`，M-归一振型）：`Γ_i = φ_iᵀ M r`、`M_eff_i = Γ_i²`、`M_tot = rᵀ M r`（自由 dof 子空间）、`Sa_i = interp(T_i)`、`Sd_i = Sa_i/ω_i²`、`Sv_i = Sa_i/ω_i`、`u_i = Γ_i φ_i Sd_i`、`V_i = M_eff_i Sa_i`；然后 SRSS 或 CQC 组合（Der Kiureghian 1981，等阻尼 `ρ_ik = 8ζ²(1+r)r^{3/2}/((1−r²)²+4ζ²r(1+r)²)`，`r=ω_i/ω_k`）。
- 不修改模型状态：`toJSON()` 调用前后逐位一致；可随时调用，之后继续 `analysis(...).run()`。
- 错误：谱非法 / 未知键 / `direction` 越界 / `numModes` 越界 / `damping` 不在 `(0,1)` / 该方向无质量（`M_tot<=0`）→ `badArgs`；非有限 → `nonFinite`；`eigen` 侧错误透传（`K` 非正定 → `badArgs`、`M` 全零 / 正特征值不足 → `badArgs`、`rigidDiaphragm` → `unimplemented`）。
- 限制：仅线弹性当前切线；单方向影响向量；等阻尼 CQC；仅组合位移与基底剪力。详见 [`api-model`](model.md) 与示例 `examples/response_spectrum.js`。

## 错误速查

| 调用 | 错误码 |
|---|---|
| `m.analysis("transient")`（缺 `dt`） | `badArgs` |
| `m.analysis("static", { dt: 0.1 })` | `badArgs`（`dt` 只用于 transient） |
| `new Newmark({ beta: 0 })` | `badArgs` |
| `new HHT({ alpha: 1.5 })` / `new HHT({ alpha: NaN })` / `new TRBDF2({ alpha: 1 })` | `badArgs` / `nonFinite` / `badArgs` |
| `new GeneralizedAlpha({ rhoInf: -0.1 })` / `{ rhoInf: 0.8, alphaM: 0, alphaF: 0.3 }` / `{ alphaM: 0 }` / `{ rhoInf: NaN }` | `badArgs` / `badArgs` / `badArgs` / `nonFinite` |
| `m.analysis("transient", { dt: 0.1, integrator: { kind: "GeneralizedAlpha", rhoInf: 0.8 } })`（裸对象） | `badArgs`（五种瞬态积分器均须 `new` 实例；消息含 `instance`） |
| `new ExplicitDifference({ any: 1 })` 等构造器未知键 / 一致质量（非对角）/ 自由 dof 零质量 / `betaK` 阻尼非零 | `badArgs`（消息含 `diagonal/lumped mass` / `mass` / `mass-proportional damping only`）；旋转集中质量梁 θ=0/π/4/0.3/1.2 通过 |
| `ExplicitDifference` 超临界 `dt`（如 `ω = 10, dt = 0.3`） | 发散；至非有限 → `nonFinite`（`conditionally stable`）并回滚；`dt = 2/ω_max` 为中性稳定边界（有界交替/线性漂移） |
| `m.rigidDiaphragm` / `m.equalDOF` / `m.rigidLink` 后 `analysis("transient").run(0)` / `run(1)` | `unimplemented`（`run(0)` 与 `run(1)` 一致；五种瞬态积分器均如此） |
| `m.equalDOF` / `m.rigidLink` 非法参数（缺失 / 非 Node 句柄 / `dofs` 非数组·空·非整数·越界 / 未知 `type` / 同一从 dof 重复 / `"beam"` 在 `ndf=2`） | `badArgs`（`dofs` 元素 `NaN`/±Infinity → `nonFinite`） |
| `m.analysis("static", { integrator: new HHT() })` | `badArgs`（时程积分器不能用于静力） |
| `m.rayleigh({ betaKinit: -1 })` | `badArgs` |
| `m.modalDamping({ ratios: [] })` / 重复 mode / `ζ<0` / `ζ≥1` / `mode` 越界 / 未知键 / `ratios` 缺失 | `badArgs` |
| `m.modalDamping({ ratios: [[0, NaN]] })` / `[[Infinity, 0.05]]` | `nonFinite` |
| `m.modalDamping({ ratios: [[0, 0.05]] })`（`K` 非正定/机构、`M` 全零、无自由 dof） | `badArgs`（消息含 `not positive definite` 等） |
| `m.modalDamping(...)` 含 `rigidDiaphragm` / `equalDOF` / `rigidLink` | `unimplemented`（消息含 `rigidDiaphragm`） |
| modal 生效时 `analysis("transient", { integrator: new ExplicitDifference() }).run(0)` / `run(1)` | `badArgs`（消息含 `ExplicitDifference does not support modal damping`；`m.rayleigh(...)` 后恢复） |
| modal 生效时 `m.toJSON()` / `m.saveBinary()` | `unimplemented`（消息含 `modal damping`；`m.clearModalDamping()` 后恢复） |
| `m.analysis("static", { solver: "nope" })` | `badArgs` |
| `m.analysis("static", { algorithm: { kind: "KrylovNewton" } })`（裸对象） | `unimplemented`（须用 `new KrylovNewton(...)`） |
| `m.analysis("transient", { dt: 0.1, algorithm: new KrylovNewton() })` | `unimplemented`（四种新算法仅静力） |
| `new NewtonLineSearch({ tol: 0 })` / `{ eta: 1 }` / `{ minAlpha: 0 }` / `{ maxIter: 0 }` | `badArgs` |
| `new Broyden({ tol: NaN })` / `new BFGS({ maxIter: 0 })` / `new KrylovNewton({ maxDim: 9 })` | `nonFinite` / `badArgs` / `badArgs` |
| `m.analysis("static", { bogus: 1 })` | `badArgs`（未知选项） |
| `m.analysis("static", { numberer: "rcm" })` / `{ constraints: "plain" }` | `unimplemented` |
| `new LoadControl({ stepSize: 0 })` / `{ stepSize: NaN }` | `badArgs` / `nonFinite` |
| `new ArcLength({ step: 0 })` / `{ step: NaN }` / 缺少 `step` | `badArgs` / `nonFinite` / `badArgs` |
| `ArcLength` + `Linear` 算法 / 仅 `ConstantSeries` / 无荷载 / `Path` 冻结段 | `badArgs` |
| `ArcLength` + `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` | `badArgs`（`analysis` 构造期 / `run(0)` / `run(1)` 均拒绝：`ArcLength supports only NewtonRaphson/ModifiedNewton`） |
| `ArcLength` + `rigidDiaphragm` / `equalDOF` / `rigidLink` | `unimplemented`（`run(0)` 也校验） |
| `new MinUnbalDispNorm({})` / `dlambda1: 0` / `Jd: 0` 或小数 / `minLambda <= 0` / `minLambda > maxLambda` | `badArgs` |
| `MinUnbalDispNorm` 参数为 `NaN`/`Inf` | `nonFinite` |
| `MinUnbalDispNorm` + `Linear` 算法 | `badArgs`（`analysis` 构造期 / `run(0)` / `run(1)` 均拒绝） |
| `a.run(1)`（约束不足） | `singular` |
| `a.run(1)`（Newton / DC 不收敛） | `convergence`（并回滚到上一收敛步） |
| `m.rigidDiaphragm` 非共面 / 重复从节点 / master 混入 slaves / 方向非法 | `badArgs`（非共面消息含 `plane`） |
| `m.rigidDiaphragm` 从节点受约束 dof 已固定 | `badArgs`（`run` 时） |
| `m.rigidDiaphragm` 后 `transient` 或 `DisplacementControl` | `unimplemented` |
| `ShellMITC4` 模型 `ndm≠3` 或 `ndf≠6`；凹/自交/退化几何 | `badArgs` |
| `p.eleLoad(shell, { type: "surfaceLoad", face: 2, … })`（或 `edge:0` / 同时给两者） | `badArgs` |
| `new ElasticMembranePlateSection({ E: 0, … })` / NaN 参数 | `badArgs` / `nonFinite` |
| `new ShellMITC4({ nodes, section: 手写对象 })` | `badArgs` |
