# M7-05 · 时程积分器补全：`GeneralizedAlpha`（Chung–Hulbert 1993）与 `ExplicitDifference`（中心差分显式）

> 状态：已实现 + 独立审查修订完成（基线 `3e1ee52`；审查结论 **无 Blocker / 3 Major / 7 Minor / 2 Nit** → 全部修订；修订工作树，提交 `<待提交>`）· 2026-12-21 · clean-room（按公开文献公式独立实现，无新依赖；未复制 OpenSees 源码）
>
> 关联：[`docs/00-开发路径.md`](../00-开发路径.md) §3o · [`docs/MILESTONE-M7.md`](../MILESTONE-M7.md) · [`docs/specs/M7-01-integrators.md`](M7-01-integrators.md) · [`docs/specs/M7-04-solvers.md`](M7-04-solvers.md) · [`docs/specs/M6-5-save-restore.md`](M6-5-save-restore.md)

## 0. 目标与范围

`docs/02` §M7 优先级 5：补齐时程积分器 `GeneralizedAlpha` 与 `ExplicitDifference`。既有 `Newmark` / `HHT` / `TRBDF2` 行为、既有 golden 数值与测试不变；`analysis("transient")` 默认积分器仍为 `Newmark`；M7-04 四种静力收敛算法在时程路径仍为 `unimplemented`。

- **`GeneralizedAlpha`**（Chung–Hulbert 1993）：单参数 `rhoInf` 或双参数 `alphaM/alphaF`（可选显式 `gamma/beta`）；隐式、二阶精度、可调高频数值耗散；与 `Newmark(0.5,0.25)` 在 `rhoInf=1` 时等价（见 §2.4）。
- **`ExplicitDifference`**：中心差分显式；要求对角/集中质量；仅质量比例阻尼 `alphaM`；外载取 `P(t_n)`；条件稳定 `ω_max·dt < 2`（不自动调 `dt`）；每步一次装配、无 Newton 迭代。

### 0.1 clean-room 文献

- H. M. Hilber, T. J. R. Hughes, R. L. Taylor (1977) HHT-α（对照关系，见 §2.4）。
- J. Chung, G. M. Hulbert (1993) *A Time Integration Algorithm for Structural Dynamics With Improved Numerical Dissipation: The Generalized-α Method*, J. Appl. Mech. 60(2): 371–375：`α_m = (2ρ∞−1)/(ρ∞+1)`、`α_f = ρ∞/(ρ∞+1)`、`γ = 1/2 − α_m + α_f`、`β = (1−α_m+α_f)²/4`，`ρ∞ ∈ [0,1]` 为高频极限谱半径。
- N. M. Newmark (1959) 平均加速度/线性加速度族（`γ, β` 运动学）。
- K.-J. Bathe, *Finite Element Procedures*（中心差分显式：`u_{n+1} = 2u_n − u_{n−1} + dt² M⁻¹(P_n − f_int(u_n) − C v_n)`，Taylor 起步 `u_{n−1} = u_n − dt v_n + ½dt² a_n`）。

实现为独立 clean-room；未做 OpenSees 黑盒对拍（可选、未强制），因此不声称与 OpenSees `GeneralizedAlpha` / `ExplicitDifference` 逐迭代或逐位一致。测试全部使用解析解、离散解析解或既有 Newmark/ModifiedNewton 交叉验证。

## 1. API

### 1.1 Rust（`feajs-analysis::transient`）

```rust
pub struct GeneralizedAlphaOptions {
    pub rho_inf: Option<f64>,
    pub alpha_m: Option<f64>,
    pub alpha_f: Option<f64>,
    pub gamma: Option<f64>,
    pub beta: Option<f64>,
}
pub struct GeneralizedAlpha { pub rho_inf: f64, pub alpha_m: f64, pub alpha_f: f64, pub gamma: f64, pub beta: f64 }
impl GeneralizedAlpha {
    pub fn new(opts: GeneralizedAlphaOptions) -> Result<Self, FeaError>; // 校验 + 导出
    pub fn validate(&self) -> Result<(), FeaError>;                     // 运行前复核（struct literal 也可用）
}
impl Default for GeneralizedAlpha // rhoInf=1 → alphaM=alphaF=0.5, gamma=0.5, beta=0.25
pub struct ExplicitDifference;
pub enum TransientIntegrator {
    Newmark(Newmark), Hht(Hht), Trbdf2(Trbdf2),
    GeneralizedAlpha(GeneralizedAlpha), ExplicitDifference(ExplicitDifference),
}
```

`Session::run_transient_integrator[_into]` 分派新变体（`crates/feajs-api/src/session.rs`）。`run(0)`：`dt` 校验（非有限 → `nonFinite`、`≤0` → `badArgs`）→ `GeneralizedAlpha::validate()`（非法参数 → `badArgs`/`nonFinite`）→ **`rigidDiaphragm` 检查提前到 `run(0)` 之前（与 `run(n)` 一致；三种瞬态积分器 Newmark/GA/Explicit 均 `unimplemented`，消息含 `rigidDiaphragm`）** → `ExplicitDifference` 额外在 `run(0)` 即校验质量/阻尼（见 §3.4）；不迭代、不推进时间。`run(0)` 保持既有瞬态语义：不校验 `algorithm.tol`（`run(1)` 进入 `validate_common` 才校验）。

### 1.2 JS / wasm / d.ts

```ts
new GeneralizedAlpha(opts?: { rhoInf?: number; alphaM?: number; alphaF?: number; gamma?: number; beta?: number } | null)
// getters: rhoInf, alphaM, alphaF, gamma, beta, kind = "GeneralizedAlpha"
new ExplicitDifference(opts?: Record<string, never> | null)
// getter: kind = "ExplicitDifference"
m.analysis("transient", { dt, integrator: new GeneralizedAlpha({ rhoInf: 0.8 }), algorithm: new NewtonRaphson() })
m.analysis("transient", { dt, integrator: new ExplicitDifference(), algorithm: new Linear() })
```

- 构造选项 `null` / `undefined` / `{}`（及键值 `null`/`undefined`）视同缺省；`GeneralizedAlpha` 未知键 → `badArgs`；`ExplicitDifference` 任何键 → `badArgs`；非对象（数字/数组）→ `badArgs`；字符串数值（`"0.1"`）→ `badArgs`。
- `analysis("transient")` 分派 `"GeneralizedAlpha"` / `"ExplicitDifference"` 以及既有 `"Newmark"` / `"HHT"` / `"TRBDF2"`：**五种积分器均严格要求为注册 wasm 类实例（`new ...`，`instanceof` 校验）；裸 `{ kind, ... }` 对象一律拒绝 → `badArgs`（消息含 `must be a <Class> instance ... plain { kind: ... } objects are not accepted`，并给出 `new <Class>(...)` 提示）；未知 `kind` → `badArgs`，不静默忽略多余键**；错误消息更新为 `analysis: transient requires a Newmark / HHT / TRBDF2 / GeneralizedAlpha / ExplicitDifference integrator (not LoadControl / DisplacementControl)`。
- 构造器白名单保持：`GeneralizedAlpha` 5 键（`rhoInf/alphaM/alphaF/gamma/beta`）、`ExplicitDifference` 空键；构造器未知键/非对象/非数 → `badArgs`。`ExplicitDifference` 也登记到 facade 类构造器表（`__feajsRegisterClass`）。
- 双入口（node/web）导出 + `dist/index.d.ts` 声明；`build.mjs` 静态声明 `GeneralizedAlpha` / `ExplicitDifference` 与 `Analysis.analysis("transient")` 的 `integrator` 联合类型。
- 错误码：`badArgs` / `nonFinite` / `convergence` / `unimplemented`（既有 `FeaError` 语义，不新增错误码）。

## 2. `GeneralizedAlpha`（Chung–Hulbert）

### 2.1 参数映射与默认

单参数模式（`rhoInf` 给定，或全缺省）：

| `rhoInf` | `alphaM` | `alphaF` | `gamma` | `beta` | 说明 |
|---|---|---|---|---|---|
| `1.0`（默认） | `0.5` | `0.5` | `0.5` | `0.25` | 无高频耗散；线性/初始平衡一致时 ≡ `Newmark(0.5, 0.25)` |
| `0.8` | `1/3` | `4/9` | `11/18` | `25/81` | 轻中度高频耗散 |
| `0.5` | `0.0` | `1/3` | `5/6` | `4/9` | 等价于显式 `alphaM=0, alphaF=1/3` |
| `0.0` | `-1.0` | `0.0` | `1.5` | `1.0` | 最强高频耗散（渐近消去） |

公式（`ρ∞ ∈ [0,1]`）：

```
α_m = (2ρ∞ − 1)/(ρ∞ + 1)
α_f = ρ∞/(ρ∞ + 1)
γ   = 1/2 − α_m + α_f
β   = (1 − α_m + α_f)² / 4
```

双参数模式（`alphaM` 与 `alphaF` 显式给出，须成对）：

- `alphaM ∈ [-1, 0.5]`、`alphaF ∈ [0, 0.5]`、`alphaM ≤ alphaF`；
- `gamma` / `beta` 缺省仍由上式导出；显式给出时须满足：
  - `gamma ≥ 1/2 − alphaM + alphaF`（即 ≥ 导出 `γ`）；
  - `beta ≥ (gamma + 1/2)² / 4`。
- 双参数模式下 getter `rhoInf` 取由 `alphaM` 反推的等效值 `(1 + alphaM)/(2 − alphaM)`（仅供读取；`alphaF` 独立给定时不保证落在单参数曲线上）；`validate()` 同时交叉校验 `rhoInf == (1 + alphaM)/(2 − alphaM)`（`1e-12` 相对容差；手工构造结构体不一致 → `badArgs`，消息含 `rhoInf`）。
- 只给 `gamma`/`beta`（未给 `rhoInf` 或 `alphaM`/`alphaF`）时按默认 `rhoInf = 1`（`alphaM = alphaF = 0.5`）处理，再对显式 `gamma/beta` 做稳定条件校验。
- 同时给 `rhoInf` 与 `alphaM`/`alphaF`（任一个）→ `badArgs`（消息含 `conflict`）；只给 `alphaM` 或只给 `alphaF` → `badArgs`（须成对）；非有限值 → `nonFinite`；越界 → `badArgs`。

**为何用 `gamma ≥ γ_导出` 而非仅 `gamma ≥ 1/2`**：谱半径数值扫描（scratch 脚本，未入库）显示，若允许 `γ ∈ [1/2, γ_导出)` 仅配 `β ≥ (γ+1/2)²/4`，某些 `(α_m, α_f, γ, β)` 组合的谱半径可超过 1（例：`α_m = −0.7347, α_f = 0.4367, γ = 0.5293, β = 1.6714`：独立 3×3 放大矩阵复算 `Ω=1 → ρ = 1.0654761618`，`Ω ∈ [0.5, 10]` 扫描最大 `1.0767063765 @ Ω≈0.85`，无条件不稳定）。`γ ≥ γ_导出` 且 `β ≥ (γ+1/2)²/4` 是 `ρ ≤ 1` 的充分条件（400 组随机采样最坏 `1.0000000000000007`）；该条件偏保守（例如 `α_m = −1, α_f = 0, γ = 2, β = 1` 实测 `ρ = 1` 但被拒绝），换取简单、可证明的稳定性边界。校验含 `1e-12` 相对容差（允许恰取下界的浮点舍入）。

### 2.2 方程与权重

```
M a_{n+1−α_m} + C v_{n+1−α_f} + f_int(u_{n+1−α_f}) = (1−α_f) P_{n+1} + α_f P_n
a_{n+1−α_m} = (1−α_m) a_{n+1} + α_m a_n
v_{n+1−α_f} = (1−α_f) v_{n+1} + α_f v_n
u_{n+1−α_f} = (1−α_f) u_{n+1} + α_f u_n
```

- 外载取加权形式 `P_{n+1−α_f} = (1−α_f)P_{n+1} + α_f P_n`，与既有 HHT `load_old` 机制一致（`Session::run_transient_integrator_into` 在步首取 `P(t_old)`，`P(t_old+dt)` 已在步首取好）；`load_old` 长度/有限性校验错误 `badArgs`/`nonFinite`。
- Newmark 运动学（`γ, β` 来自参数集）：
  - `a_{n+1} = a0 (u_{n+1} − u_n) − a2 v_n − a3 a_n`，`a0 = 1/(β dt²)`、`a2 = 1/(β dt)`、`a3 = 1/(2β) − 1`；
  - `v_{n+1} = a1 (u_{n+1} − u_n) + c_v v_n + c_a a_n`，`a1 = γ/(β dt)`、`c_v = 1 − γ/β`、`c_a = dt(1 − γ/(2β))`。
- 切线刚度（Rayleigh 4 项 `C = αM·M + βK·K_t + βKinit·K_0 + βKcomm·K_c`）：
  - `K_eff = (1−α_m)·a0·M + (1−α_f)·[ (1 + a1·βK)·K_t + a1·βKinit·K_0 + a1·βKcomm·K_c + a1·αM·M ]`
  - 即 `M` 系数 `(1−α_m)/(βdt²) + (1−α_f)·αM·γ/(βdt)`；`K_t` 系数 `(1−α_f)(1 + βK·γ/(βdt))`；`K_0` / `K_c` 系数 `(1−α_f)·βKinit(comm)·γ/(βdt)`。`K_t` 在 `u_{n+1−α_f}` 处装配（节点 trial 位移写入加权位移）；阻尼矩阵作用在加权速度 `v_{n+1−α_f}`；`K_0/K_c` 缓存机制与既有 HHT/Newmark 相同（`Session` 上 `rayleigh_k0/kc`，步后 `K_c` 失效）。
- 残差（自由 dof）：`R = (1−α_f)P_{n+1} + α_f P_n − [M a_w + C v_w + f_int(u_w)]`；`NewtonRaphson` / `ModifiedNewton` / `Linear` 沿用既有瞬态收敛框架（`‖Δu‖₂ < tol`、`max_iter`、`iterations/norms`；失败 `convergence` 并回滚 domain/time；`ModifiedNewton` 首迭代切线冻结）。`iterations/norms` 记录与既有瞬态一致（`Linear` 1 次；非线性每步 Newton 迭代数）。
- 反力：按最终 `n+1` 物理状态 `R = f_int(u_{n+1}) + M a_{n+1} + C v_{n+1} − P_{n+1}`（`C` 含 Rayleigh 4 项；`βK≠0` 时按最终切线 `K_t(u_{n+1})` 装配）。
- 首步（`t_old == 0`）：按 `t=0` 平衡自动确定初始加速度 `a_0 = M⁻¹(P_0 − C v_0 − f_int(u_0))`（`M` 用一致/集中质量矩阵，`v_0` 取已提交速度），用于 Newmark 运动学与 `α_m` 加权；因此 `GeneralizedAlpha` 不依赖用户预先给出正确的 `a_0`（存 `a_0=0` 也能得到 O(dt²) 精度）。**零质量自由 dof（审查修订）**：仅对质量矩阵对应行/列存在非零项的自由 dof（有质量子空间）求解该方程；零质量自由 dof（如单元无质量且节点未给转动惯量的梁节点 `rz`）取 `a_0 = 0`（不进入缩减求解）；要求 `M` 在非零质量自由子空间可逆，若缩减系统仍奇异 → 清晰 `badArgs`（消息指明 `initial acceleration ... singular on mass-bearing free dofs`）。该近似语义与 `Newmark` 允许零质量自由 dof（沿用用户存储 `a_0`）对齐；零质量 dof 的后续加速度由 Newmark 运动学按位移增量给出、不参与首步惯性平衡（准静态参与）。续算（`t_old > 0`，含 M6.5 快照恢复后）直接使用已存 `a_n`。
- `dt` 变化/重启：每步独立使用当前 `dt`；无跨步状态；快照无需新增字段（节点 `disp/vel/accel` committed+trial 已足够）。

### 2.3 与 `Newmark` / `HHT` 的关系

- `rhoInf = 1`（`α_m = α_f = 0.5, γ = 0.5, β = 0.25`）：加权方程 = `½(R_{n+1} + R_n) = 0`；初始平衡 `R_0 = 0` 时归纳得 `R_{n+1} = 0`，**线性问题或初始平衡一致时**与 `Newmark(0.5, 0.25)` 等价（实测线性 SDOF `max|Δu,Δv| = 2.842171e-14`、`max|Δa,ΔR| = 4.646949e-12`；3-DOF 链 100 步 `1.534328e-12`；梁 + 4 项 Rayleigh `1.776357e-15`）。**非线性不等价**：实现是在加权位移 `u_{n+1−α_f}` 处装配 `f_int(u_w)`，一般 `f_int((1−α_f)u_{n+1}+α_f u_n) ≠ (1−α_f)f_int(u_{n+1})+α_f f_int(u_n)`，故仅线性/一致平衡时形式退化；实测 Steel01（`Fy=1, E=100, b=0.05, P=1.5, dt=0.02, 40 步`）`rhoInf=1` vs `Newmark` 最大差 `1.707100244e-4 (u) / 2.224094525e-4 (v)`。非线性路径仅验证 Newton/`ModifiedNewton` 一致性与回滚。
- `HHT(α)`（`α ∈ [0.5, 1]`）的平衡方程等于 `GeneralizedAlpha(alphaM = 0, alphaF = 1 − α)`（同 `γ = 1.5 − α`、`β = (2 − α)²/4`）；`α = 1` 退化为 `Newmark(0.5,0.25)`。`alphaM = 0` 在允许范围 `[-1, 0.5]` 内，因此 `HHT(α)` 可视为本实现的特例；但 `HHT(α)` 的 `α < 0.5`（`alphaF > 0.5`）不在本实现参数范围内（`HHT` 类仍独立保留原行为）。
- 首步初始加速度：`GeneralizedAlpha` 在 `t_old == 0` 自动按 `t=0` 平衡取 `a_0 = M⁻¹(P_0 − C v_0 − f_int(u_0))`（与用户存储的 `a_0` 无关；存储 `a_0=0` 也得到 O(dt²) 精度：`dt=0.02` 时 `u(1.26) = 0.999967030` vs 解析 `cos(12.6) = 0.999434586`，63 步最大误差 `3.646962e-2`）；`Newmark` 沿用用户存储的 `a_0`（既有行为未改），两者在 `a_0` 一致时等价（见上一条）。

### 2.4 谱半径与数值耗散（导出参数族）

`ρ_max` 由放大矩阵特征值计算（scratch `ga_spec.py`）；Ω = `ω·dt`：

| `rhoInf` | Ω=0.5 | Ω=1 | Ω=2 | Ω=5 | Ω=10 |
|---|---|---|---|---|---|
| `0.0` | 0.9842429788 | 0.9065633333 | 0.7071067812 | 0.3989892810 | 0.2425356250 |
| `0.5` | 0.9990113987 | 0.9893127860 | 0.9371323065 | 0.7864275521 | 0.6825284215 |
| `0.8` | 0.9999601108 | 0.9994746140 | 0.9952858630 | 0.9679093850 | 0.9297917672 |
| `1.0` | 1 | 1 | 1 | 1 | 1 |

- `rhoInf=0`、`Ω=2`（`ω=10, dt=0.2`）实测每步包络衰减 `0.70622447` vs 理论 `ρ = 0.70710678`（差 0.12%，来自有限步窗口/初值）；6 个窗口振幅 `[1.000000, 0.001034, 0.000001, 0, 0, 0]`。`rhoInf=0.5` 同条件（`Ω=2`）实测衰减 `0.93888652` vs 谱半径表 `0.9371323065`（`120` 步 6 窗口 `amps=[1.000000, 0.249225, 0.062513, 0.018343, 0.005505, 0.001605]`）。`rhoInf=1` 同条件 `max|u| = 1.000000`（无耗散）。
- 二阶精度：自由振动最大误差 `rhoInf=1`：`dt=0.02 → 3.646962e-2`、`dt=0.01 → 9.190152e-3`、`dt=0.005 → 2.299317e-3`（减半比 `3.967 / 3.997`）；`rhoInf=0.8`：`3.849682e-2 → 9.700323e-3 → 2.427043e-3`（比 `3.969 / 3.997`）；`rhoInf=0`：`1.876945e-1 → 4.972120e-2 → 1.259879e-2`（比 `3.775 / 3.947`；高频耗散 + 相位误差，仍 O(dt²) 但常数更大）。

## 3. `ExplicitDifference`（中心差分显式）

### 3.1 方程

设 `M` 为对角/集中质量（自由 dof 对角项 `m_g > 0`），阻尼 `C = αM·M`（仅质量比例）。每步（`t_n → t_{n+1}`，`load_old = P(t_n)`、`load_new = P(t_{n+1})`）：

```
f_n = f_int(u_n)
a_n = M⁻¹(P_n − f_n) − αM·v_n                      （= M⁻¹(P_n − f_n − C v_n)）
u_{n−1} = u_n − dt·v_n + ½ dt²·a_n                 （Taylor 起步，每步重建）
u_{n+1} = 2u_n − u_{n−1} + dt²·a_n                  （中心差分）
f_{n+1} = f_int(u_{n+1})
A_{n+1} = M⁻¹(P_{n+1} − f_{n+1})
v_{n+1} = (v_n + ½ dt (a_n + A_{n+1})) / (1 + ½ αM dt)
a_{n+1} = A_{n+1} − αM·v_{n+1}
```

- 无阻尼（`αM=0`）时 `v_{n+1} = v_n + ½dt(a_n+a_{n+1})`，由递推代数等价于 `(u_{n+2} − u_n)/(2dt)`（即标准中心差分 `v_n = (u_{n+1}−u_{n−1})/(2dt)`、`a_n = (u_{n+1}−2u_n+u_{n−1})/dt²`）；有 `αM` 时上式是 `v' = a` 的梯形积分 + 平衡 `a_{n+1} = A_{n+1} − αM v_{n+1}` 的联立解（`v` 分母即由此而来），与中心差分位移递推一致且保持 `t_{n+1}` 平衡。该形式对 `αM` 稳定、无需迭代。
- 反力：`R = f_int(u_{n+1}) + M a_{n+1} + C v_{n+1} − P_{n+1}`（固定 dof = `f_int − P`）。
- `iterations = [1]`、`norms = [0]`（无收敛判据；`Linear` / `NewtonRaphson` / `ModifiedNewton` 均可传入，参数仍按既有 `validate_common` 校验但迭代被跳过，结果逐位相同；M7-04 算法仍 `unimplemented`）。
- 无跨步历史：`u_{n−1}` 每步由 `u_n − dt v_n + ½dt² a_n` 重建（与携带 `u_{n−1}` 历史代数等价）；M6.5 快照无需新增字段，恢复后续算即时一致。

### 3.2 外载时刻与首步

- 位移推进 `u_{n+1}` 使用 `P_n = P(t_n)`（`load_old`）；`t=0` 首步使用 `P(0)`（`u_1 = u_0 + dt v_0 + ½dt² a_0`，`a_0 = M⁻¹(P_0 − f_int(u_0)) − αM v_0`）。线性斜坡 `P(t)=t`（`P_0=0`）实测首步 `u_1 = 0`（逐位）；`t=1.0` 解析 `u = 0.010544021`、实测 `0.010545065`（误差 `1.044343e-6`，O(dt²)）。
- 速度/加速度更新使用 `P_{n+1}`（`load_new`，`t_{n+1}` 平衡）。与 `Newmark`/`HHT`/`GeneralizedAlpha` 的 `P_{n+1}` 位移推进不同，文档/示例/测试均锁定 `P(t_n)` 语义。

### 3.3 稳定性（条件稳定）

无阻尼线性 SDOF（`ω² = k/m`）的放大多项式为

```
(1 + ½ αM dt) λ² − (2 − ω²dt²) λ + (1 − ½ αM dt) = 0
```

Jury 判据给出 `ω·dt < 2`（`αM ≥ 0` 时根积 `<1`，条件仍为 `4 − ω²dt² > 0`，质量比例阻尼不收紧该界）。`dt > 2/ω_max` 时指数发散；**`dt = 2/ω_max` 为中性稳定边界**（无阻尼特征根 `±i`（审查报告口径），`v_0 = 0` 时位移在 `±1` 交替有界，`v_0 ≠ 0` 时有界线性漂移；实测 `αM=0.5`/无阻尼均如此），不能把 `dt = 2/ω_max` 写成指数发散。**不自动检查/调整 `dt`**：超临界结果爆炸，直至出现非有限值时返回 `FeaError("nonFinite")`（消息含 `conditionally stable (dt < 2/ω_max)`；失败步回滚）。测试：`ω=10`（`2/ω=0.2`）`dt=0.05` 稳定；`dt=0.199`（`αM=0.5`）衰减有界、`dt=0.2` 中性有界交替、`dt=0.201` 50 步 `max|u| = 1.516892e3` 发散；`dt=0.3`（`ωdt=3`）8 步 `|u| = 2.435424e6`，400 步触发 `nonFinite`。

### 3.4 质量与阻尼校验（`run(0)` 与 `run(1)` 均执行）

`TransientContext::explicit_diagonal_inv_mass`（装配 `M` 后）：

| 条件 | 结果 |
|---|---|
| 任一 `betaK` / `betaKinit` / `betaKcomm ≠ 0` | `badArgs`：`ExplicitDifference supports mass-proportional damping only (alphaM; set betaK = betaKinit = betaKcomm = 0), got ...` |
| 合并同位置三元组后，存在非对角项 `|M_ij| > 1e-12 · max_k |M_kk|`（`i ≠ j`；一致质量/耦合质量） | `badArgs`：`ExplicitDifference requires diagonal/lumped mass (no off-diagonal mass terms); found off-diagonal M[i,j] = v` |
| 质量项非有限 | `nonFinite` |
| 自由 dof 对角质量 `≤ 0`（含零质量） | `badArgs`：`ExplicitDifference: diagonal mass at free dof g must be > 0 (got d); assign a lumped/point mass` |
| 负 `alphaM` / 非有限阻尼 | 沿用 `Rayleigh::new` 校验：`badArgs` / `nonFinite` |

- **相对容差（审查修订）**：先按 `(i,j)` 合并同位置三元组（累加节点质量 + 单元质量重叠项），再以 `|M_ij| > 1e-12 · max_k |M_kk|` 判定非对角；旋转后的集中质量矩阵因浮点舍入出现 ~`1e-19` 非对角噪声（如 `ElasticBeamColumn2D consistent:false rho:0.1` + 节点质量 `{ux:.5,uy:.5,rz:.01}` 倾角 `0.3`/`1.2` 时 `M[0,1] = ∓2.168404344971009e-19`）被视作零；真正的耦合一/一致质量非对角项远大于阈值（如一致质量 θ=0/0.3/1.2 仍 `badArgs`）。
- 节点集中质量 + 单元集中质量的对角累加正常（SDOF `m_node=1` + Truss `ρAL/2=0.05` → `m_tot=1.05`；实测 `u1 = 0.995238095238` 与解析一致；旋转集中质量梁 θ=0/π/4/0.3/1.2 的 `run(0)`/`run(1)` 均通过）。
- `run(0)` 即执行上述校验（`dt` 校验在前）；`run(1)` 每步再次校验（开销 O(nnz)）。`rigidDiaphragm` 时程仍 `unimplemented`，且该检查在 `run(0)` 与 `run(1)` 之前统一执行（三种瞬态积分器一致）。

### 3.5 实测数字（Explicit）

- 自由振动 `m=1, k=100`：离散解析解 `u_n = cos(nθ)`、`cos θ = 1 − ω²dt²/2`、`v_n = −(sinθ/dt) sin(nθ)`、`a_n = −ω² cos(nθ)`；`dt=0.05` 200 步最大偏差 `|Δu| = 1.310e-14`、`|Δv| = 1.275e-13`、`|Δa| = 1.311e-12`。
- 解析 `cos(ωt)` 误差：`dt=0.02 → 9.225232e-3`、`dt=0.01 → 2.276602e-3`（比 4.052）、`dt=0.005 → 5.673035e-4`（比 4.013）→ 二阶。
- 阶跃荷载 `P=1`：`dt=0.005 → max|u−(1−cosωt)/k| = 8.246465e-6`；`dt=0.0025 → 2.061752e-6`（比 4.000）。
- 质量比例阻尼 `αM=0.5` 自由振动：`max|u − u_analytic| = 7.480057e-5`，`|u(0.5)| = 0.227910`（解析 `e^{−ζωt}` 衰减一致）。
- 3-DOF 链（`dt=0.002`，50 步）与 `Newmark(0.5,0.25)` 小 `dt` 对照：`max|Δu| = 3.528180e-7`（O(dt²) 离散差）。
- 快照续算：Rust `max diff = 0.000000e0`；JS JSON + 二进制 `≤ 1e-12`（断言；3 步后中断续 3 步，对比 `u/v/a/R/iterations`）。

## 4. 快照 / 回滚 / 边界语义

- **回滚**：GA 与 Explicit 失败（不收敛 / 求解奇异 / 非有限 / 质量阻尼校验失败）均不推进 `time`，domain 回滚到步前（`revert_on_err` / 外层 `snap`）；`run(1)` 连续失败后 `toJSON()` 逐位不变（GA 非线性 `max_iter=1` 实测逐位回滚；`time` 不变）。
- **快照（M6.5）**：无新字段、无 schema 变更；节点 `disp/dispCommit/vel/velCommit/accel/accelCommit` + `rayleighK0/kc` 已覆盖所需状态。GA 中断续算（`t_old>0` 用已存 `a_n`）与连续 6 步 `max diff = 0`（Rust）/`≤1e-12`（JS，含 Rayleigh 4 项）；Explicit 无历史重建，Rust `0` / JS `≤1e-12`。JSON `fromJSON(toJSON())` 与 `loadBinary(saveBinary())` 往返逐位一致。
- **失败回滚 + 续算**：GA 第 1 步用 `max_iter=1` 失败后回滚、再以 Newton 续算 5 步 vs 连续 5 步 `max diff = 0`。
- **非线性**：Steel01 屈服后 GA（`rhoInf=0.8`，`dt=0.02`，40 步 `P=1.5`）每步 Newton 迭代 `2` 次（第 7 步 3 次，`max=3`），`max|u| = 0.167298`；`ModifiedNewton` vs `Newton` `|Δu| = 8.175322e-12`（线性 SDOF 上两者逐位相同 `0`）。`run(1)` 与 `run(n)` 等价（既有会话循环语义）。
- **不支持/限制**：时程 + `rigidDiaphragm` → `unimplemented`（既有；`run(0)` 与 `run(1)` 一致，三种积分器统一）；M7-04 算法 + transient → `unimplemented`；`ExplicitDifference` 非对角质量/零质量/`betaK*` 阻尼 → `badArgs`；GA 仅 `gamma ≥ γ_导出`、`beta ≥ (γ+1/2)²/4` 的保守稳定区；`ExplicitDifference` 不自动检测稳定性；GA 显式 `gamma/beta` 不支持 `gamma<1/2−α_m+α_f`（即使个别组合稳定）；无 OpenSees 对拍；`GeneralizedAlpha` 参数/`ExplicitDifference` 质量模式不入快照（恢复后重新 `analysis(...)`）。
- **wasm 体积**：release raw **1,286,853 B** / Node zlib gzip-9 **443,051 B**（修前 `3e1ee52`：1,454,362 / 504,833 B；审查修订把 `[profile.release] opt-level` 从 `3` 改为 `"z"`（保持 `lto = true, codegen-units = 1, panic = "abort", strip = true`），并移除裸对象解析 `parse_generalized_alpha_js`、类实例严格校验；上限 512,000 B，gzip 余量 **68,949 B ≈13.5%**；raw 余量 286,011 B）。`check-budget.mjs` 增软阈值：gzip `≥508,000 B` 打印警告（不改变硬门限 512,000 B）。每次 PR 复测预算；后续新增 wasm 导出/类优先裁剪冗余错误串/裸对象路径并复测。

## 5. 测试与示例

- **Rust**：`crates/feajs-api/tests/m7_transient.rs` **26 tests**（原 16 + 审查修订 10）：
  - 既有 16：GA 10（参数/校验、自由振动解析 + Newmark 等价 + 自动 `a_0`、`rhoInf=0` 耗散/谱半径、阶跃荷载/启动加速度、Rayleigh 4 项、3-DOF 链 + 梁、回滚/续算/ModifiedNewton、M6.5 快照、`run(0)`/错误、Steel01 非线性迭代/回滚）+ Explicit 6（质量/阻尼校验 + 快照、自由振动离散解析/收敛/超临界、外载时刻/受迫解析、`alphaM`/3-DOF、超临界/溢出、算法忽略 + 快照循环）。
  - 审查修订新增 10：`generalized_alpha_nondefault_alpha_m_alpha_f_and_dt_change_reference`（非默认 `alphaM=-0.5/alphaF=0.25` + dt 变化，独立标量递推差 `2.671641e-12`）、`generalized_alpha_path_and_trig_weighted_load_knots`（`Path` 折点/端点与 `Trig` 边界/外部加权外载，差 `2.664535e-15`/`8.881784e-16`）、`run_one_loop_matches_run_n_for_ga_explicit_and_nonlinear`（GA Rayleigh 4 项 / Explicit `alphaM` / 非线性 Steel01，差 `0`）、`time_zero_reopen_recomputes_ga_initial_acceleration`（`set_time(0)` 重新求 `a_0`，差 `0`；Explicit 重开）、`generalized_alpha_zero_mass_rotational_dof_first_step`（零质量 `rz` 梁首步成功；rhoInf=1 vs Newmark 差 `0`）、`explicit_rotated_lumped_mass_rounding_tolerated_consistent_rejected`（θ=0/π/4/0.3/1.2 集中质量通过；一致质量 θ=0/0.3/1.2 仍 `badArgs`）、`rigid_diaphragm_run_zero_consistent_across_integrators`（三种积分器 `run(0)`/`run(1)` 均 `unimplemented`）、`generalized_alpha_rho_half_dissipation_and_second_order`（rhoInf=0.5 衰减 `0.93888652` vs 理论 `0.9371323065`；rhoInf=0.8/0 二阶比 `3.969/3.997`、`3.775/3.947`）、`explicit_alpha_m_characteristic_polynomial_and_large_dt`（特征多项式残差 `2.220446e-16`；dt=0.199 衰减、dt=0.2 有界 ±1、dt=0.201 50 步 `1.516892e3`）、`explicit_nonlinear_steel_commit_rollback_and_resume`（非线性 Explicit 提交/回滚/续算差 `0`、JSON+二进制往返逐位一致）。另在参数测试补 `rho_inf` 交叉校验与仅给 `gamma/beta` 默认 `rhoInf=1`。
- **JS**：`tests/js/m7_transient.test.ts` **14 tests**（原 9 + 审查修订 5）：新增 `analysis("transient")` 五种积分器实例契约/裸对象与未知键拒绝（含 `Newmark/HHT/TRBDF2/GA/Explicit`）、旋转集中质量容差（θ=0/π/4/0.3/1.2 通过、一致质量仍拒）、GA 零质量转梁首步、`rigidDiaphragm` `run(0)` 三种积分器一致 `unimplemented`、GA `Path/Trig` 加权外载/`rhoInf=0.5` 衰减/`run(1)` vs `run(n)`/dt 变化/`time=0` 重开；既有 9（GA 5 + Explicit 4）保留。
- **示例**：`examples/transient_integrators.js`（`16/16 checks`）：1）SDOF 自由振动 5 方案误差/能量漂移/`rhoInf=0` 衰减；2）阶跃荷载受迫解析；3）2-DOF 链 + Rayleigh 4 项 GA(ρ∞=1) vs Newmark（`max|Δu| < 1e-10`）；4）显式稳定 `dt=0.05` 有界 / 超临界 `dt=0.3` 爆炸 / 一致质量、`betaK`、零质量拒绝消息。`examples/README.md` 登记（31→32）。
- **全量实测（2026-12-21，审查修订后最终实跑）**：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **458 passed / 0 failed / 2 ignored**（432 + 26）；`pnpm test` **34 files / 239 tests passed**（33·225 + 14）；`node examples/*.js` **32/32**；goldens **23** 未改；`pnpm --filter feajs-web build` ✓ + E2E **11 passed**；`pnpm docs:build` ✓；`check:budget` ✓；wasm raw 1,286,853 B / gzip 443,051 B 见 §4；`site/` 无内部词。

## 6. 偏差与未完成项（如实）

- 未做 OpenSees 黑盒对拍（可选）；不声称与 OpenSees 逐迭代一致。
- `GeneralizedAlpha` 显式 `gamma/beta` 采用充分稳定条件（偏保守）；`HHT(α<0.5)` 不由 `GeneralizedAlpha` 覆盖（`HHT` 原类仍在）。首步 `a_0` 对零质量自由 dof 取 0（仅在有质量子空间求解；非零质量子空间需可逆，否则 `badArgs`）。
- `ExplicitDifference` 仅支持质量比例阻尼（`betaK*` 明确拒绝，不静默忽略）；不自动调整 `dt`；无 OpenSees `ExplicitDifference` 的 `gamma`/`beta` 等额外选项；非对角质量判定采用合并后 `1e-12·max|M_kk|` 相对容差（容忍旋转集中质量舍入噪声）。
- 未新增快照字段（利用既有节点状态重建 `u_{n−1}` / 使用已存 `a_n`）。
- **M7-05 独立审查修订（基线 `3e1ee52`，修订工作树 `<待提交>`）**：审查结论 **无 Blocker / 3 Major / 7 Minor / 2 Nit → 全部修订**——Major 1 裸对象/未知键契约（五积分器 `instanceof` 严格实例 + JS 回归）；Major 2 GA 零质量自由 dof `a_0`（有质量子空间求解、零质量 dof `a_0=0`、缩减奇异清晰 `badArgs` + 零质量转梁回归）；Major 3 Explicit 非对角质量容差（合并三元组 + `1e-12·max_diag` + 旋转梁/一致质量回归）；m1 rhoInf=0.5 谱半径表、m2 稳定性反例 `1.0654761618 / 1.0767063765@Ω≈0.85`、m3 非线性等价限定（Steel01 差 `1.707100244e-4/2.224094525e-4`）、m4 稳定性边界（`dt>2/ω_max` 发散、`dt=2/ω_max` 中性边界）、m5 隔板 `run(0)` 统一 `unimplemented`、m6 测试补强（Rust 16→26、JS 9→14，覆盖非默认 `alphaM/alphaF`、`Path/Trig` 折点、`run(1)` vs `run(n)`、dt 变化、`time=0` 重开、旋转集中质量、零质量转梁、隔板 run(0)、rhoInf=0.5 耗散/二阶、Explicit alphaM 特征多项式/大 dt、非线性 Explicit 提交/回滚）、m7 wasm 体积（`[profile.release] opt-level="z"`：raw 1,286,853 B / gzip 443,051 B，余量 68,949 B ≈13.5%；预算软阈值 ≥508,000 B 警告）；Nit rhoInf 交叉校验 + 仅给 gamma/beta 默认 rhoInf=1 + 文档状态回填。`docs/reviews/` 未改。
