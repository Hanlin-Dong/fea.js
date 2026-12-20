# M3-05 · 积分器补全（HHT-α / TRBDF2）+ Rayleigh 阻尼 4 项

> 状态：**实现完成（2026-12-20）** —— M3 遗留清理第 1 片；clean-room（公式出自教材 + OpenSeesPy 3.8.0 黑盒对拍）。
> 依赖：M3-01（Newmark / Rayleigh 框架）· M3-02（质量矩阵）· M3-04（诊断历史 / 分段上下文）。

## 1. 目标 / 非目标

**目标**

- 新增时程积分器 `HHT`（HHT-α，OpenSees `alpha` 约定）与 `TRBDF2`（交替整步「梯形 / BDF2」）。
- 新增 `m.analysis("transient", { integrator })` 对 `new HHT(...)` / `new TRBDF2()` 的支持（wasm 类 + facade 导出 + d.ts）。
- 补全 Rayleigh 阻尼 4 项：`C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c`。
- golden 对拍 `tests/golden/L3_integrators.json`（OpenSeesPy 3.8.0，13 case）；Rust（`l3_integrators.rs`）+ JS（`l3_integrators.test.ts`）测试。
- 文档双轨（`docs/guide/api-analysis.md`、`api-model.md`、`concepts.md`、`examples.md` + `site/guide/{analysis,model,concepts,examples}.md`）。

**非目标**

- 不做子步（sub-step）TRBDF2；不实现 `Old` 近似（见 §5）。
- 不改变 Newmark 的既有公式/语义（`HHT(alpha=1)` 与 `Newmark(0.5, 0.25)` 同路径）。
- 不为 3D 梁 / 纤维梁 / ZeroLengthSection 补单元质量（另列于 M3 backlog）。

## 2. API

```js
const a = m.analysis("transient", { dt: 0.05, integrator: new HHT({ alpha: 0.9 }) });
const b = m.analysis("transient", { dt: 0.05, integrator: new TRBDF2() });
m.rayleigh({ alphaM: 0.05, betaK: 0.02, betaKinit: 0.01, betaKcomm: 0.03 });
```

| 类 | 构造 | getter | 校验 |
|---|---|---|---|
| `HHT` | `new HHT(opts?: { alpha?: number })`，`alpha` 缺省 `0.9` | `alpha`（`f64`）· `kind === "HHT"` | 非对象/null → `badArgs`；未知键 → `badArgs`；`alpha` 非有限 → `nonFinite`；`alpha ∉ [0, 1]` → `badArgs` |
| `TRBDF2` | `new TRBDF2()`（无选项） | `kind === "TRBDF2"` | 任意键或非对象 → `badArgs` |

- `analysis("transient", { integrator })`：`integrator` 可为 `Newmark` / `HHT` / `TRBDF2`；静态积分器（`LoadControl` / `DisplacementControl`）→ `badArgs`。`analysis("static", { integrator: HHT | TRBDF2 })` → `badArgs`（提示 `got HHT` / `got TRBDF2`）。
- `m.rayleigh({ alphaM?, betaK?, betaKinit?, betaKcomm? })`：4 项均缺省 0、须有限（→ `nonFinite`）且 `≥ 0`（→ `badArgs`）；未知键 → `badArgs`。
  - `set_rayleigh(alpha_m, beta_k)`（2 参兼容）等价 `set_rayleigh_full(alpha_m, beta_k, 0, 0)`。
  - **`set_rayleigh[_full]` / `m.rayleigh(...)` 会重置 `K_0` / `K_c` 缓存（开启新段）**：下一时程步前按**当前已提交状态**重新装配 `K_0`（以及 `K_c`）。
- `TransientIntegrator`（Rust）：`Newmark(Newmark)` / `Hht(Hht)` / `Trbdf2(Trbdf2)`；`Session::run_transient_integrator[_into]`。
- `Session` 字段：`trbdf2: Trbdf2State`、`rayleigh_k0: Option<Vec<(usize,usize,f64)>>`、`rayleigh_kc: Option<...>`；`set_rayleigh_full(am, bk, bki, bkc)`。

## 3. 公式与语义

运动方程（与 M3-01 相同）：`M a + C v + f_int(u) = P`。质量矩阵 `M` 含节点对角质量 + 单元质量（M3-02）。

### 3.1 HHT-α

输入 `alpha ∈ [0, 1]`（OpenSees `HHT alpha` 约定）：

```text
γ = 1.5 − alpha,        β = (2 − alpha)² / 4
M a_{n+1} + [ alpha·C v_{n+1} + (1−alpha)·C v_n ]
          + [ alpha·f_int(u_{n+1}) + (1−alpha)·f_int(u_n) ]
        = alpha·P(t_{n+1}) + (1−alpha)·P(t_n)
```

- 等价标准 HHT（`α_std = alpha − 1`）：`M a_{n+1} + (1+α_std) C v_{n+1} − α_std C v_n + (1+α_std) f_{n+1} − α_std f_n = (1+α_std) P_{n+1} − α_std P_n`。
- `alpha = 1` → 平均加速度法（`γ=0.5, β=0.25`，`P_n`/`f_n` 权重为 0）→ 与 `Newmark()` 完全同路径（单测逐位比较）；`alpha = 0` 最大数值阻尼。
- 运动学递推与 Newmark 同（用上面的 `γ, β`）：`a = a0(u−u_n) − a2 v_n − a3 a_n`，`v = a1(u−u_n) + (1−γ/β) v_n + dt(1−γ/(2β)) a_n`。
- `f_int(u_n)` 在**步首**（迭代前，已提交状态）装配一次（`assemble_internal_force`）。
- 线性化（对 `u_{n+1}`）：`K_eff = alpha(1 + a1·βK)·K_t + alpha·a1·αM·M + alpha·a1·(βKinit·K_0 + βKcomm·K_c)`（由通用 `w` 公式给出）。
- 残差（自由 dof）：`R = alpha·P_{n+1} + (1−alpha)·P_n − [ M a + alpha·C v + (1−alpha)·C v_n + alpha·f_int(u) + (1−alpha)·f_n ]`。`C v` 项使用加权速度 `w_v = alpha·v + (1−alpha)·v_n`。
- 收敛后写 `vel`/`accel`；**反力**按最终状态物理残差 `R_node = f_int(u) + M a + C v − P(t_{n+1})`（`v` = 最终 `v_{n+1}`，非加权）。
- 荷载 `P(t_n)` 用 `time` 的当前值求值（`load_and_rate(t_old)`）。**`alpha = 1` 快速路径**：`Session` 层直接转调 `run_newmark`（`gamma = h.gamma()`、`beta = h.beta()`）——不装配 `f_n`、不求 `P(t_n)`，与 `new Newmark()` 逐位一致（Rust 测试锁定）；`run_hht` 本身仍接受 `alpha = 1`（权重 `w = 1`、忽略 `load_old/f_old`）。

### 3.2 TRBDF2（OpenSees 约定：不做子步，交替整步）

- 第 1 步（以及 `dt` 变化后 / `time == 0` 重开 / 非 TRBDF2 步打断后）做**梯形步** = Newmark(0.5, 0.25) 整步。
- 下一步做 **BDF2 三步格式**，对 `u` 和 `v` 各自施加：

```text
u_{n+1} = (4/3) u_n − (1/3) u_{n−1} + (2/3) dt · v_{n+1}
v_{n+1} = (4/3) v_n − (1/3) v_{n−1} + (2/3) dt · a_{n+1}
```

令 `k_h = 3/(2 dt)`，`u_p = (4u_n − u_{n−1})/3`，`v_p = (4v_n − v_{n−1})/3`：

```text
v = k_h (u − u_p),   a = k_h (v − v_p)
R = P_{n+1} − (M a + C v + f_int(u))
K_eff = (1 + k_h·βK)·K_t + k_h·(βKinit·K_0 + βKcomm·K_c) + (k_h² + k_h·αM)·M
```

- 历史 `(u_{n−1}, v_{n−1})` 存在 `Session::trbdf2: Trbdf2State { prev_u, prev_v, parity, dt, valid }`（全 dof；`parity = 0` 下一步梯形 / `1` 下一步 BDF2）。
- 跨 `a.run(1)` / `a.run(n)` 调用持续（与一次 `a.run(n)` 等价）：链在 `time == 0`、`dt` 变化或非 TRBDF2 步开始时重置为「下一步梯形」；`a.run(0)` 为 no-op（不清链、不改任何状态）。
- **失败步不推进**：步失败（不收敛/奇异/状态错误）→ 域回滚到上一收敛步、`time` 不变、`trbdf2` 奇偶与 `prev_u/prev_v` 不变（可重试同一步）；已成功的历史步不回退。
- 收敛后写 `vel`/`accel`；反力 `R_node = f_int + M a + C v − P(t_{n+1})`。

### 3.3 Rayleigh 阻尼 4 项

```text
C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c
```

- `K_t`：**当前（每次 Newton 迭代，trial `u` 下）切线刚度** —— 用当次装配的 `k_trip`。
- `K_0`：**本段段首切线** —— `set_rayleigh[_full]` 之后首个时程步前，按当时**已提交状态**装配一次；此后保持不变（跨 `run` 调用缓存）。
- `K_c`：**上一收敛步切线** —— 段首按当前已提交状态装配；每成功步提交后缓存失效，于**下一步开始前**（未推进 `time`/状态时）按最新已提交状态懒刷新（跨 `run` 调用缓存）。因此 `assemble_tangent` 在刷新时失败不会留下「已报错但 `time`/状态已推进」的半状态。
- 缓存取用/回写：缺的缓存在未推进任何步的已提交状态上补齐（`K_0` 与 `K_c` 同时缺省时共享一次装配）；随后取到局部变量供单步使用，`run` 结束（含失败）原样回写。`run(0)` 直接返回（不装配）。
- 装配成本：仅当对应系数 `≠ 0` 时装配（`betaKinit == 0` 不装 `K_0`；`betaKcomm == 0` 不装 `K_c`、每步不多一次切线装配）；4 项全 0 时与旧版完全同路径。
- 每步残差/切线中 `C` 的贡献：`wv = v`（Newmark）或 `alpha·v + (1−alpha)·v_n`（HHT）→ 4 项 `matvec` 加权求和；`K_eff` 中 `K_t` 系数乘 `(1 + a1·βK)`（HHT：`alpha·(1+a1·βK)`），`K_0`/`K_c` 系数 `a1·βKinit`/`a1·βKcomm`（HHT 再乘 `alpha`，TRBDF2 梯形同 Newmark，BDF2 用 `k_h`）。
- 反力：`C v_final`（最终 `v`，`K_t` 用最终状态切线；`K_0`/`K_c` 用缓存）；`αM ≠ 0` 时该项始终计入（即便 `βK* = 0`；Rust 测试断言仅 `alphaM` 时自由 dof 残差 ≈ 0）。
- 语义说明：`K_0`/`K_c` 缓存挂在 `Session` 上，`a.run(1)` 循环与一次 `a.run(n)` 等价；修改模型（改材料/固定 dof/质量/增删单元）后应重新 `set_rayleigh[_full]`（或新建 `Model`）以刷新缓存。
- 与 OpenSees 对齐：OpenSees 3.8 实测 `betaKinit`（初始刚度）与 `betaKcomm`（已提交刚度）在 Steel01 屈服后明显分离，`betaK` 跟随当前切线；fea.js 对拍通过（§4）。

## 4. 对拍（`tests/golden/L3_integrators.json`，OpenSeesPy 3.8.0）

`oracle/cases/L3_integrators.py`；`TOLERANCE = {rtol: 1e-8, atol: 1e-10}`。

| case | 模型 | 积分器 / 荷载 / 阻尼 | 步 |
|---|---|---|---|
| `hht_a05_const` | 弹性 SDOF（Truss k=100, m=1） | HHT α=0.5 · Constant | 12 |
| `hht_a09_linear` | 同上 | HHT α=0.9 · Linear（验证 `P_n` 权重） | 12 |
| `hht_a00_const` | 同上 | HHT α=0.0 · Constant | 12 |
| `hht_a10_linear` | 同上 | HHT α=1.0 · Linear（≡ Newmark） | 12 |
| `trbdf2_linear` | 同上 | TRBDF2 · Linear | 12 |
| `trbdf2_const` | 同上 | TRBDF2 · Constant | 12 |
| `ray4_beam` | 悬臂 `elasticBeamColumn`（A=0.1, E=100, I=0.01；节点 2 质量 0.5/0.5/0.01；Fy=0.2） | Newmark · rayleigh(0.05, 0.02, 0.01, 0.03) | 12 |
| `ray4_hht` | 同上 | HHT α=0.8 · 同一 rayleigh | 12 |
| `steel_bK` | 悬臂 `dispBeamColumn` + Fiber + Steel01(Fy=1, E=100, b=0.01)，rect 4×1，Lobatto 5；节点 2 质量 ux=0.002；Fx=0.1（屈服） | Newmark + Newton(1e-12, 50) · rayleigh(0, 0.05, 0, 0) | 20 |
| `steel_bKi` | 同上 | rayleigh(0, 0, 0.05, 0) | 20 |
| `steel_bKc` | 同上 | rayleigh(0, 0, 0, 0.05) | 20 |
| `steel_aM_bKi` | 同上 | rayleigh(0.05, 0, 0.05, 0) | 20 |
| `steel_aM_bKc` | 同上 | rayleigh(0.05, 0, 0, 0.05) | 20 |

关键结论 / 探针记录：

- `integrator("HHT", alpha)`：OpenSees 3.8 用 `γ = 1.5 − alpha`、`β = (2 − alpha)²/4`，`alpha ∈ [0, 1]`，`alpha = 1` 退化为平均加速度法。
- `integrator("TRBDF2")`：OpenSees 3.8 不做子步，`analyze(1)` 交替整步梯形 / BDF2（`u` 与 `v` 的 BDF2 三步格式），与 fea.js 实现逐值一致（`trbdf2_linear` / `trbdf2_const`）。
- Truss 单元的 Rayleigh β 项在 OpenSees 3.8 **无效**（M3-01 已记）→ 4 项阻尼用梁单元对拍。
- `betaKinit` 与 `betaKcomm` 在 Steel01 屈服后分离：`steel_bKi` 末尾 `u = 0.05130`，`steel_bKc` `u = 0.40684`，`steel_bK` `u = 0.40801`（`u_ux` 步 20）。fea.js 初始实现把 `K_0` 每次 `run` 调用重装配（`a.run(1)` 循环下退化为 `K_c`）→ 由 `steel_bKi` 暴露并修正为 `Session` 持久缓存（§3.3）。
- OpenSees 3.8 的 `TRBDF2` 在带阻尼/非线性下用节点 `Old` 近似（只对弹性无阻尼与 fea.js 严格一致）；fea.js 对 TRBDF2 的 `C` 统一走 §3.3 的 4 项矩阵（不模拟 `Old`），TRBDF2+阻尼/非线性不在 golden 覆盖范围（诚实边界）。

## 5. 实现位置

| 位置 | 内容 |
|---|---|
| `crates/feajs-analysis/src/transient.rs` | `Hht`（`new/gamma/beta`，默认 0.9）· `Trbdf2` · `TransientIntegrator`（默认 Newmark）· `Trbdf2State` · `Rayleigh`（4 字段）· `DampingK<'a> { k0, kc }` · `damping_matvec` · `newmark_family_inner`（Newmark/HHT/TR 共用，`w` 权重）· `bdf2_inner` · `TransientContext::{run_newmark, run_hht, run_tr_trap, run_tr_bdf2, snapshot_committed}` |
| `crates/feajs-api/src/session.rs` | `trbdf2` / `rayleigh_k0` / `rayleigh_kc` 字段 · `set_rayleigh_full` · `run_transient_integrator[_into]`（`run_transient[_into]` 委托为 Newmark；TRBDF2 奇偶/历史；HHT `p_old`；K0/Kc 缓存 take/restore；非 TRBDF2 步作废 TRBDF2 链） |
| `crates/feajs-wasm/src/classes.rs` | `HHT` / `TRBDF2` wasm 类 · `Model.rayleigh` 接受 4 项 · `Model.analysis` transient 接受 `HHT`/`TRBDF2` · `AnalysisKind::Transient { dt, integrator }` |
| `crates/feajs-wasm/src/lib.rs` · `packages/fea.js/scripts/build.mjs` | 导出 `HHT` / `TRBDF2`；d.ts 类声明；transient `integrator?: Newmark | HHT | TRBDF2` |
| `oracle/cases/L3_integrators.py` · `tests/golden/L3_integrators.json` | oracle case + golden（13 case） |
| `crates/feajs-api/tests/l3_integrators.rs` | 8 测试：HHT golden · TRBDF2 golden · 线性梁 Rayleigh 4 项（Newmark/HHT）· Steel01 非线性 4 项 · 失败步不推进 TRBDF2 状态 · 非 TRBDF2 步打断链 · 仅 alphaM 反力平衡 · HHT α=1 ≡ Newmark（含阻尼/反力） |
| `tests/js/l3_integrators.test.ts` | 9 测试（golden 5 组 + 构造校验 + analysis 校验 + rayleigh 校验 + TRBDF2 链重置（与等价 Newmark 轨迹逐值对照）+ alphaM 反力平衡） |
| `examples/hht_trbdf2_rayleigh.js` | 演示 HHT / TRBDF2 / Rayleigh 4 项 |

## 6. 错误处理 / 边界

- `HHT`: `alpha` 非有限 → `nonFinite`；`< 0` 或 `> 1` → `badArgs`；`new HHT(null)` / 非对象 / 未知键 → `badArgs`。
- `TRBDF2`: 传任何选项键、`null` 或非对象（仅接受 `undefined` 与空对象）→ `badArgs`；`HHT`: `null` / 非对象 → `badArgs`。
- `m.rayleigh`: 4 项负值 → `badArgs`；NaN/Inf → `nonFinite`；未知键 → `badArgs`。
- 旧错误（M3-01 测试）保持：`new Newmark({ beta: 0 })` → `badArgs`；static + 时程积分器 → `badArgs`；transient + 静态积分器 → `badArgs`。
- 失败的 TRBDF2 步：`FeaError("convergence" | "singular" | ...)`，`time` / 节点状态 / 奇偶与历史均不变；重试时同一步仍是同一种子方法。
- **不静默忽略**：`HHT`/`TRBDF2` 的未知选项一律 `badArgs`。

## 7. 测试与验证

- Rust：`cargo test -p feajs-api --test l3_integrators` 8/8；`feajs-analysis --lib` 8/8（含 `HHT(alpha=1) ≡ Newmark` 逐位、BDF2 闭式、Rayleigh 额外项等价、非法参数）。
- JS：`pnpm test` 全套（新增 `tests/js/l3_integrators.test.ts` 9 测试）。
- 示例：`node examples/hht_trbdf2_rayleigh.js`。
- 全量验证记录见 `docs/00-开发路径.md` §3e 的 M3 遗留清理条目与 `docs/MILESTONE-M3.md`。

## 8. 已知缺口 / 后续

- TRBDF2 的 OpenSees `Old` 近似不跟随（TRBDF2 + 阻尼/非线性的 oracle 差异只在文档声明，无 golden）。
- `K_0`/`K_c` 缓存不感知模型修改（改材料/固定 dof/质量/增删单元后须重新 `m.rayleigh(...)`）。
- 其它 M3 遗留：`EnvelopeRecorder`、二进制矩阵导出、性能 2–3×、3D 梁 / 纤维梁 / ZeroLengthSection 单元质量（其中 `EnvelopeRecorder` / 二进制导出由 M3-06 完成；3D 梁与纤维梁单元质量由 M3-07 补齐；`ZeroLengthSection` 零长度单元设计为无分布质量，惯性由节点质量与相邻单元质量提供）。
