# Spec M3-01 · Newmark 动力时程核心（质量 · Rayleigh 阻尼 · transient 分析）

> 状态：**已实现（2026-12-19）** —— M3 第一片；clean-room（公开教材公式 + OpenSeesPy 3.8.0 黑盒对拍）
> 公式出处：Newmark (1959), *A Method of Computation for Structural Dynamics*, J. Eng. Mech. Div. ASCE 85(EM3):67–94；
> Bathe, *Finite Element Procedures* (1996) §9.2（Newmark 族、有效刚度、逐步积分）；Clough & Penzien (1993) *Dynamics of Structures* Ch. 11–12（运动方程离散、Rayleigh 阻尼）。
> 验证：`tests/golden/L3_newmark.json`（oracle openseespy 3.8.0，dev-only：`point_mass` · `point_mass_linear` · `sdof_undamped` · `sdof_rayleigh`）。

---

## 1. 新增 API（JS 类 / Rust Session）

| 入口 | 说明 |
|---|---|
| `n.mass({ ux?, uy?, uz?, rx?, ry?, rz? })` | 节点**对角质量**（每 dof 一项；未给的 dof = 0；`< 0` → `badArgs`，NaN/Inf → `nonFinite`，未知键 → `badArgs`）。Rust：`Session::set_node_mass(tag, &[f64; ndf])` |
| `n.vel()` · `n.accel()` | 节点速度 / 加速度（`Float64Array(ndf)`，最近一次提交的值）。Rust：`Session::node_vel/ node_accel` |
| `m.rayleigh({ alphaM?, betaK?, betaKinit?, betaKcomm? })` | Rayleigh 阻尼 `C = alphaM·M + betaK·K`（`K` = 当前切线）。`alphaM, betaK ≥ 0` 有限（否则 `badArgs`/`nonFinite`）；未知键 → `badArgs`；`betaKinit`/`betaKcomm` 传非 0 → `unimplemented`。Rust：`Session::set_rayleigh(alpha_m, beta_k)` |
| `new Newmark({ gamma?, beta? })` | Newmark 参数对象（默认 `0.5, 0.25` 平均加速度法）；getters `gamma beta kind="Newmark"`。校验：有限（`nonFinite`）、`beta > 0`、`gamma ≥ 0`（`badArgs`）；`opts` 非对象（`undefined` 以外，含 `null`）或含未知键 → `badArgs` |
| `m.analysis("transient", { dt, integrator?, algorithm?, solver? })` | 时程分析；`dt` 必填、有限、`> 0`（缺失/≤0 → `badArgs`，NaN → `nonFinite`）；`integrator` 默认 `new Newmark()`（传 `LoadControl`/`DisplacementControl` → `badArgs`，`HHT`/`TRBDF2` → `unimplemented`）；`algorithm`：`Linear`（默认）/`NewtonRaphson`/`ModifiedNewton`；选项键白名单含 `dt`（仅 transient；static 传 `dt` → `badArgs`；其余未知键 → `badArgs`，不看值是否为 `undefined`），`numberer`/`constraints` 仍 `unimplemented` |
| `a.run(steps)` | 连续跑 `steps` 步 Newmark；返回 `{ ok: true, steps, iterations, time }`，`time` = 结束时刻 `t`。失败 → `FeaError`（`convergence`/`singular`/`nonFinite`…）且**回滚**（节点 disp/vel/accel + 材料/截面 + 单元查询缓存 + `time` 不变） |
| `m.analysis("static", { integrator: new Newmark() })` | `badArgs`（静力不接受 Newmark）|

Rust 面：`feajs_analysis::{Newmark, Rayleigh, run_transient_step}`；`feajs_api::Session::{run_transient, set_node_mass, node_vel, node_accel, set_rayleigh}`；`feajs_core::Node` 增字段 `mass/ vel/ accel/ vel_commit/ accel_commit`（`commit_state` 同步提交 disp/vel/accel；`revert_to_last_commit` 一并回滚；`revert_to_start` 清零但保留 `mass`）。

## 2. 半离散运动方程与 Newmark 递推

`M a_{n+1} + C v_{n+1} + f_int(u_{n+1}) = P(t_{n+1})`，`M` = 节点对角质量（每 dof 一个数），`C = αM·M + βK·K`（`K` = 当前切线刚度），`f_int` = `assemble_internal_force`（与静力同一套单元状态确定）。

```
a_{n+1} = a0 (u_{n+1} − u_n) − a2 v_n − a3 a_n
v_{n+1} = a1 (u_{n+1} − u_n) + (1 − γ/β) v_n + dt (1 − γ/(2β)) a_n
a0 = 1/(β dt²),  a1 = γ/(β dt),  a2 = 1/(β dt),  a3 = 1/(2β) − 1
```

**切线 / 有效刚度**（未知量直接取 `u_{n+1}`）：

```
K_eff = K_t + a0 M + a1 C = (1 + a1·βK) K_t + (a0 + a1·αM) M
R     = P − ( M a + C v + f_int(u) )            （自由 dof；a, v 按上式由当前 u 得出）
```

- 迭代初值 `u⁰ = u_n`（committed 位移）；`Linear`：只做一次 Newton 步（线性问题精确）；`NewtonRaphson`：迭代到 `‖Δu‖₂ < tol`；`ModifiedNewton`：整步复用第一次迭代的 `K_t`（`C` 的 K 部分随之固定）。
- 收敛后：由最终 `u` 写回节点 `vel/accel`；`R = f_int + M a + C v − P` 写入 `node.reaction`（固定 dof 上即支座反力，自由 dof ≈ 0）；`domain.commit_state()`。
- 任何失败（不收敛 / 求解奇异 / 状态确定错误）→ `domain.revert_to_last_commit()` 后返回错误；`Session::run_transient` 不改 `time`。

## 3. 时间与荷载语义

- 本步 `t_new = time + dt`；**荷载按 `P(t_new)` 取值**（`P(t) = Σ_patterns load_factor · series.factor_at(t) · p_load`）。
- `ConstantSeries`：荷载恒定。`LinearSeries`：`factor(t) = t` → 第 k 步荷载 = `p·k·dt`（oracle 实测一致：`point_mass_linear`）。
- 初始条件：`u₀ = v₀ = a₀ = 0`（不求解 t=0 的平衡；与 OpenSees 的默认行为一致：恒载突加时第 1 步 `a₁ = F/m`，之后 `v, u` 按平均加速度法梯形累积）。

## 4. Oracle 对照要点（OpenSeesPy 3.8.0）

| 项 | 实测 |
|---|---|
| 单自由度质点（`ndm=1 ndf=1`，`mass=2`，恒载 10，`dt=0.1`） | `u`: 0.0125, 0.0625, 0.1625, 0.3125, 0.5125 …；`v`: 0.25, 0.75, 1.25 …；`a` ≡ 5 |
| Linear 序列（同上） | `a₁ = 0.5`（= 10·dt/2）→ 荷载按 `t_new` 取 |
| SDOF 桁架 (`k=100, m=1, F=1, dt=0.05`) 无阻尼 | `u₁ = 0.0005882352941`（= 1/1700） |
| Rayleigh `rayleigh(0.2, 0, 0, 0)` | `u₁ = 0.0005854800937`（= 1/1708 = 1/(100 + 1600 + 40·0.2) → `C = αM·M`） |
| Rayleigh 的 β 项（`betaK`/`betaKinit`/`betaKcomm`） | **OpenSees 3.8 的 Truss 单元上实测无效果**（effective `C` 只含 αM）→ golden `sdof_rayleigh` 用 αM=0.2 对拍；feajs 的 `betaK` 项用闭式单步解校验：`u₁ = 1/1788`（`αM=0.2, βK=0.02`） |

## 5. Golden `L3_newmark.json`（rtol 1e-9 / atol 1e-12）

| value group | 内容 | 步数 |
|---|---|---|
| `point_mass` | 质点 m=2，Constant F=10，dt=0.1 | 10（每步 `{t,u,v,a}`） |
| `point_mass_linear` | 同上，Linear 序列 | 10 |
| `sdof_undamped` | 2D Truss k=100，m=1，F=1，dt=0.05，无阻尼 | 200 |
| `sdof_rayleigh` | 同上 + `rayleigh(0.2)` → C=0.2·M | 200 |

每步记录节点 2 dof 1 的 `t, u, v, a`。

## 6. 实现落点

- `crates/feajs-core/src/node.rs`：`mass / vel / accel / vel_commit / accel_commit` 字段 + `commit_state / revert_to_last_commit / revert_to_start`
- `crates/feajs-analysis/src/transient.rs`：`Newmark`（`new` 校验、`average_acceleration`、Default）、`Rayleigh`、`run_transient_step`（+ `step_inner`；3 个单测：校验 / 质点梯形精确 / 坏 dt 与坏荷载向量）
- `crates/feajs-analysis/src/static_analysis.rs`：`assemble_internal_force` / `free_dof_map` 改 `pub(crate)`；`lib.rs` 导出 `transient`
- `crates/feajs-api/src/session.rs`：`rayleigh` 字段 · `set_node_mass` · `node_vel` · `node_accel` · `set_rayleigh` · `run_transient`；`lib.rs` 重导出 `Newmark, Rayleigh`
- `crates/feajs-wasm/src/classes.rs`：`Node.mass/vel/accel` · `Newmark` 类 · `Model.rayleigh` · `Model.analysis` 支持 `"transient"`（`AnalysisKind::{Static, Transient}`）· `lib.rs` 导出 `Newmark`
- `packages/fea.js/scripts/build.mjs`：导出 `Newmark`；d.ts：`Node.mass/vel/accel` · `Model.rayleigh` · `analysis("transient", …)` 重载 · `Newmark` 类
- oracle：`oracle/cases/L3_newmark.py` → `tests/golden/L3_newmark.json`

## 7. 测试与验收

| 层 | 内容 |
|---|---|
| `feajs-analysis::transient::tests` | 3：`newmark_and_rayleigh_validation` · `point_mass_constant_force_is_trapezoidal_exact` · `bad_dt_and_bad_load_vector_are_rejected` |
| `crates/feajs-api/tests/l3_newmark.rs` | 5：`point_mass_constant_force_matches_golden` · `point_mass_linear_series_matches_golden` · `sdof_undamped_and_rayleigh_match_golden` · `sdof_beta_k_damping_matches_closed_form_first_step` · `transient_failure_rolls_back_disp_vel_accel_and_time` |
| `tests/js/l3_newmark.test.ts` | 6：golden（质点恒载 / 线性序列 / SDOF 有阻尼 + Newton 一致）· βK 闭式单步 · 失败回滚 · 校验与错误契约 |
| Example | `examples/sdof_newmark.js` |

**已知边界（诚实）**：`betaKinit` / `betaKcomm` 阻尼项未实现（传非 0 → `unimplemented`）；单元质量（一致/集中）在 M3-02；`HHT`/`TRBDF2` 未实现（→ `unimplemented`）。
