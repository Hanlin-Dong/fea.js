# M7-08 · `modalDamping` 模态阻尼（按振型指定阻尼比）

> 里程碑：`docs/02-feajs-开发计划.md` §M7 优先级 9 后半 · 状态：**完成**（clean-room，无新外部依赖；提交 `aa5ac31`；独立审查结论 不通过 0 Blocker / 1 Major / 2 Minor / 0 Nit → 审查修订完成）· 日期：2026-12-22
> 代码：`crates/feajs-analysis/src/modal_damping.rs`（新）· `transient.rs`（4 隐式积分器接入）· `crates/feajs-api/src/session.rs` / `model_io.rs` / `lib.rs` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js/scripts/build.mjs`（d.ts）
> 测试：`crates/feajs-api/tests/m7_modal_damping.rs`（15）· `feajs-analysis` 单测 +2 · `tests/js/m7_modal_damping.test.ts`（10）· 示例 `examples/modal_damping.js`（46/46 checks）

## 1. 目标与范围

按**振型**（模态）指定阻尼比，把经典模态阻尼矩阵

```text
C_modal = M Φ diag(2 ζ_i ω_i) Φᵀ M
```

接入时程分析（Newmark / HHT-α / TRBDF2 / GeneralizedAlpha），与既有 Rayleigh 阻尼（4 项）**互斥**：

- Rust：`Session::set_modal_damping(&[(usize, f64)])` / `clear_modal_damping()` / `modal_damping()`；`feajs-analysis::{ModalDamping, solve_modal_damping}`；
- WASM/JS：`m.modalDamping({ ratios: [[modeIndex, zeta], ...] })` / `m.clearModalDamping()`；d.ts 声明（`packages/fea.js/dist/index.d.ts`）；
- 明确限制：`ExplicitDifference` 不支持（`badArgs`，`run(0)` 也校验）；启用期间快照 `toJSON()` / `saveBinary()` 拒绝（`unimplemented`，消息含 `modal damping`）；`rigidDiaphragm` → `unimplemented`。

不改：无模态阻尼（默认）时 5 种积分器行为逐位不变；既有 483 Rust / 36 files·261 vitest / 34 examples / 23 goldens 未改。

## 2. 公式与模态基

### 2.1 定义

| 符号 | 含义 |
|---|---|
| `M` | 自由 dof 质量矩阵（节点对角质量 + 单元质量；与 `eigen` 同源 `assemble_mass_matrix` + `assemble_dense`） |
| `K` | **调用时刻**的当前切线刚度（自由 dof 子矩阵；与 `eigen` 同源 `assemble_tangent`） |
| `Φ = [φ_1 … φ_r]` | 被指定阻尼模态的自由 dof 振型（M-归一 `φ_iᵀ M φ_i = 1`，最大幅值分量取正；取自 `solve_eigen(K, M, max_mode+1)`） |
| `ω_i` | 对应圆频率 `ω_i = √λ_i`（rad/s） |
| `ζ_i` | 用户给定阻尼比（`0 <= ζ_i < 1`，`mode` 0-based） |

```text
C_modal = Σ_i (2 ζ_i ω_i) · (M φ_i)(M φ_i)ᵀ          （自由 dof 子空间 n_free × n_free，对称半正定，秩 ≤ r）
```

- 模态解耦：`Φᵀ C_modal Φ = diag(2 ζ_i ω_i)`（`Φᵀ M Φ = I`）→ 第 i 阶模态阻尼比恰为 `ζ_i`，不耦合其它模态（经典模态阻尼，Chopra《Dynamics of Structures》§10 / Clough & Penzien《Dynamics of Structures》§12）。
- 全 dof 语义：**自由 dof 算子**——`C_modal` 在固定 dof 行/列为 0（按任务书「作用在自由 dof；全 dof 的 C 在固定 dof 上为 0」）。实现上存**全 dof 索引三元组**（只含自由 dof 条目），时程侧当作稀疏三元组使用。
- `ζ_i = 0` 允许（该模态无阻尼 → 该模态贡献为空）；`ζ_i ≥ 1` 拒绝（过阻尼模态公式仍可写但物理少见/离散语义不同，统一 `0 <= ζ < 1`）。
- 只读：`Φ`/`ω` 在 `Domain::clone()` 上装配（`solve_eigen` 自身亦克隆域），不 commit、不改 `time`/位移/反力/`toJSON()`。

### 2.2 数据（`feajs-analysis::ModalDamping`，`Clone + Debug`）

| 字段 | 类型 | 含义 |
|---|---|---|
| `num_free` | `usize` | 自由 dof 数（`C_modal` 维数） |
| `mode_indices` | `Vec<usize>` | 被指定阻尼的模态序号（0-based，按用户 `ratios` 顺序） |
| `omegas` | `Vec<f64>` | `ω_i`（rad/s） |
| `zetas` | `Vec<f64>` | `ζ_i` |
| `mode_shapes` | `Vec<Vec<f64>>` | 对应自由 dof 振型（每个长度 `num_free`，M-归一） |
| `c_trip` | `Vec<(usize, usize, f64)>` | `C_modal` 三元组（**全 dof 索引**；对称；只含精确非零项） |

`ModalDamping::matvec(ndof, x) -> Vec<f64>`：`y = C_modal·x`（`O(nnz) = O(n_free²)`）。

`solve_modal_damping(&Domain, &[(usize, f64)]) -> Result<ModalDamping, FeaError>`：
1. `ratios` 非空；逐项 `ζ` 有限（`nonFinite`）且 `0 <= ζ < 1`（`badArgs`）；重复 mode → `badArgs`；
2. `rigidDiaphragm` → `unimplemented`；
3. `free_dof_map` → `n_free`（0 → `badArgs`「no free dofs」）；`mode < n_free`（否则 `badArgs`「out of range」）；
4. `solve_eigen(&mut clone, max_mode+1)`（错误透传：`K` 非正定 / `M` 全零 / 正特征值不足 / Jacobi 未收敛 → 对应 `badArgs`/`convergence`）；`assemble_mass_matrix` + `assemble_dense` 得 `M`；
5. 每模态 `w_i = M φ_i`、`c_i = 2 ζ_i ω_i`，`C[a][b] += c_i w_i[a] w_i[b]`（上三角算一次镜像 → 逐位对称）；非有限 → `nonFinite`；
6. 自由 dof → 全 dof 索引三元组（`v != 0.0` 才写入）。

复杂度：构建 `O(r·n_free²)`（稠密 `M·φ` 与上三角累加）+ `eigen` `O(n_free³)`；存储 `O(n_free²)`（`c_trip` 满矩阵）+ `O(r·n_free)`；每次 `C v` / 切线并入 `O(n_free²)`。与 `eigen` 同一规模建议（小-中模型，`n_free ≤ 300` 量级）。

## 3. API

### 3.1 Rust（`Session`）

```rust
impl Session {
    /// C = M Φ diag(2 ζ_i ω_i) Φᵀ M；校验同 §2.2；成功后清空 Rayleigh（4 项 + K0/Kc 缓存）。
    pub fn set_modal_damping(&mut self, ratios: &[(usize, f64)]) -> Result<(), FeaError>;
    pub fn clear_modal_damping(&mut self);            // → None（回到默认无阻尼 / 可再用 Rayleigh）
    pub fn modal_damping(&self) -> Option<&ModalDamping>;
    // 既有 set_rayleigh_full(...) 现在同时清空 modal_damping（互斥，后设置者生效）
}
```

- `set_modal_damping` 校验失败**不改变**当前状态（Rayleigh / 原模态阻尼保持）。
- 与 Rayleigh 互斥：`set_modal_damping` 成功后 `rayleigh = Rayleigh::default()`、`rayleigh_k0 = None`、`rayleigh_kc = None`；`set_rayleigh` / `set_rayleigh_full` 成功后 `modal_damping = None`。
- 重导出：`feajs-analysis::{solve_modal_damping, ModalDamping}`、`feajs_api::{solve_modal_damping, ModalDamping}`。

### 3.2 JS / d.ts（`m.modalDamping` / `m.clearModalDamping`）

```ts
interface ModalDampingOptions { ratios: [number, number][] }   // [modeIndex, zeta]
m.modalDamping({ ratios: [[0, 0.05], [1, 0.02]] }): void
m.clearModalDamping(): void
```

- 选项：必须是普通对象（`null`/`undefined`/数组/原始值 → `badArgs`）；键白名单仅 `ratios`（未知键 → `badArgs`）；`ratios` 缺失/`null`/`undefined`/非数组/空数组 → `badArgs`；
- 每项必须是长度 2 的数组 `[modeIndex, zeta]`（非数组/长度 ≠ 2 → `badArgs`）；
- `modeIndex`：数、有限（非数 → `badArgs`；NaN/±Inf → `nonFinite`）、非负整数（小数/负数 → `badArgs`）、`< n_free`（Rust 校验 → `badArgs`）；
- `zeta`：数（非数 → `badArgs`）、有限（NaN/±Inf → `nonFinite`）、`∈ [0, 1)` 与重复 mode 由 Rust 校验（`badArgs`）；
- 错误统一 `FeaError`（`name = "FeaError"`、`code = badArgs | nonFinite | unimplemented | …`）。

### 3.3 错误码表

| 条件 | 错误码 | 消息要点 |
|---|---|---|
| `ratios` 空 / `ratios` 缺失（JS） | `badArgs` | `ratios must be non-empty` / `missing option "ratios"` |
| 重复 mode | `badArgs` | `duplicate mode index N` |
| `ζ < 0` 或 `ζ >= 1` | `badArgs` | `zeta for mode N must be in [0, 1)` |
| `ζ` / mode 非有限（JS NaN/±Inf） | `nonFinite` | `zeta for mode N = …` / `ratios[i][0] … = …` |
| `mode >= n_free` | `badArgs` | `mode index N out of range (free dofs = …)` |
| 无自由 dof | `badArgs` | `no free dofs (all dofs are fixed)` |
| `K` 非正定 / 奇异（软化、机构） | `badArgs` | `not positive definite`（`eigen` 透传） |
| `M` 全零 / 正特征值不足 | `badArgs` | `mass matrix is zero` / `positive generalized eigenvalues`（`eigen` 透传） |
| `rigidDiaphragm` | `unimplemented` | `modalDamping with rigidDiaphragm is not supported` |
| `ExplicitDifference` + modal（`run(0)`/`run(1)`） | `badArgs` | `ExplicitDifference does not support modal damping` |
| 快照 `toJSON`/`saveBinary`（`modal_damping = Some`） | `unimplemented` | `cannot serialize session with modal damping: …` |
| JS 未知键 / 非对象 / 非法 pair | `badArgs` | `unknown option` / `must be an object` / `[modeIndex, zeta] pair` |

## 4. 时程求解接入

`TransientContext` 各单步方法的 `modal: Option<&ModalDamping>` 参数（`Session::run_transient_integrator_into` 每次调用克隆一次 `modal_damping`，常量算子无跨步缓存；`None` 时与既有路径逐位相同）。

### 4.1 阻尼力 / 残差 / 反力（所有隐式积分器同一入口）

`damping_matvec_into` = Rayleigh `αM M x + βK K_t x + βKinit K_0 x + βKcomm K_c x` **+** `C_modal·x`（`matvec_into(ndof, c_trip, x, tmp)`）。因此：

- **残差**：与 Rayleigh 同一位置/同一权重（Newmark 族 `v_{n+1}`；HHT `α v_{n+1} + (1−α) v_n`；GA `v_{n+1−α_f} = (1−α_f)v_{n+1} + α_f v_n`；TRBDF2 BDF2 `v = k_h(u − u_p)`）；
- **反力**：`R = f_int + M a + C v − P_{n+1}`（`need_damp` 在 `modal.is_some()` 时为真 → 末态 `v_{n+1}` 经同一入口算 `C v` 含 `C_modal v`）；
- **首步 `a_0`**（GA，`t_old == 0`）：`a_0 = M⁻¹(P_0 − C v_0 − f_int(u_0))` 中 `C v_0` 含 `C_modal v_0`（`v_0 ≠ 0` 时生效）；Newmark/HHT/TRBDF2 沿用已存 `a_n`（用户经初态/快照给定；无自动 `a_0` 求解，与既有语义一致）；
- **`run(1)` 循环 vs `run(n)`**：逐位一致（`diff = 0`）；`dt` 变化 / `t=0` 重开不引入新状态。

### 4.2 切线 `K_eff`（每积分器）

| 积分器 | `K_eff` 中 `C_modal` 系数 | 说明 |
|---|---|---|
| Newmark（含 TRBDF2 梯形步） | `w·a1`（`w = 1` → `a1 = γ/(β dt)`） | `K_eff = w(1+a1βK)K_t + (a0 + w a1 αM)M + w a1 C_modal` |
| HHT-α | `alpha·a1`（`w = alpha ∈ [0,1]`；`alpha = 1` 走 Newmark 路径同 `a1`） | 与 Rayleigh 同权 |
| TRBDF2 BDF2 | `k_h = 3/(2 dt)` | `K_eff = K_t + k_h² M + k_h C_modal` |
| GeneralizedAlpha | `(1−α_f)·a1` | `K_eff = (1−α_m)a0 M + (1−α_f)[(1+a1βK)K_t + a1 αM M + a1 C_modal]` |

`push_scaled(trip, c_trip, coeff, free_of)` 把全 dof 三元组缩减到自由 dof 并附加于既有 `trip`；`solve_into` 不变 → **所有 solver 种类可用**：`bandGeneral` / `bandSPD` / `fullGeneral` / `profileSPD` / `sparseGeneral` / `sparseSYM`（实测六种一致 ≤ `4.663e-15`）。

### 4.3 回滚 / 收敛诊断

模态阻尼为常量算子（无新状态）：失败时 `revert_to_last_commit` 与既有相同（`time`、位移/速度/加速度、反力、`modal_damping` 保留）；`iterations` / `norms` 语义不变。

### 4.4 `ExplicitDifference`

```
ExplicitDifference does not support modal damping (use Newmark / HHT / TRBDF2 / GeneralizedAlpha, or clearModalDamping)
```
- `Session::run_transient_integrator_into` 在参数校验后、`steps == 0` 早退前检查（`run(0)` 也 `badArgs`）；`transient::run_explicit_difference` / `explicit_difference_inner` 双重校验（直接调用 Rust API 亦拒绝）；
- 失败不改状态（`time` / 位移 / `modal_damping` 保留）；`set_rayleigh(...)` 清空 modal 后显式恢复可用。

### 4.5 快照

`model_io::check_serializable`：`modal_damping.is_some()` → `unimplemented`（消息含 `modal damping`），`to_json_value` / `to_json_string` / `to_binary` / `save_binary` 均经此。`clear_modal_damping()` 后恢复正常（`toJSON()` 与设置前逐位一致 → 模型只读）。不新增快照字段（version 1 schema 不变）。

## 5. 限制与已知差异

| 项 | 行为 / 说明 |
|---|---|
| 模态基时效 | `Φ`/`ω` 绑定**调用时刻**切线 `K` 与质量 `M`；材料屈服 / 单元改动后**不自动更新**（需重新 `set_modal_damping`；非线性测试：Steel01 弹性 `ω = 10` → 屈服后重新调用 `ω = √10 = 3.162277660`） |
| 与 Rayleigh 互斥 | 后设置者生效（`set_modal_damping` 清 Rayleigh + `K_0`/`K_c`；`set_rayleigh[_full]` 清 modal） |
| 稠密成本 | `C_modal` 自由 dof 稠密（`n_free²` 存储/乘向量/并入 `K_eff`）→ 仅建议小-中模型（`n_free ≤ 300` 与 `eigen` 同量级） |
| 隔板 | `rigidDiaphragm` → `unimplemented`（无 `TᵀKT`/`TᵀMT` 投影模态基） |
| 显式积分器 | `ExplicitDifference` → `badArgs`（仅 Rayleigh `alphaM`；不支持 `C_modal`） |
| 快照 | modal 生效时拒绝（`unimplemented`）；`clearModalDamping()` 后可快照（模态基不序列化） |
| `K`/`M` 条件 | 继承 `eigen`：`K` 必须 SPD（机构/软化 → `badArgs`）；`M` 全零或正特征值不足 → `badArgs`；Jacobi 未收敛 → `convergence` |
| 固定 dof 反力口径 | 模态 `C` 按自由 dof 子空间定义（固定 dof 行/列为 0）；Rayleigh `βK·K v` 在全 dof 行非零 → 固定 dof 的 `reactions()` 两者**不同**（自由 dof 反力/平衡/响应一致）；对拍测试只比自由 dof 反力 |
| 模态数与 `M` | 仅指定阻尼的模态列入 `mode_indices/omegas/zetas/mode_shapes`（`C_modal` 秩 ≤ r；未指定模态无阻尼） |
| 阻尼比范围 | `0 <= ζ < 1`；`ζ = 0` 允许（该模态贡献为空 → `c_trip` 可为空但 `modal_damping` 仍 `Some`，`ExplicitDifference` 仍拒绝、快照仍拒绝） |

## 6. 测试与实测数字

### 6.1 Rust（`crates/feajs-api/tests/m7_modal_damping.rs`，15 tests；`--nocapture` 实测）

基准：2-DOF 串联链（节点 1 固定；节点 2/3 ux 自由、`m = 1`；两根 `Truss k = 100` → `K = [[200,−100],[−100,100]]`，`M = I`；自由 dof 全 dof 索引 2、4）。解析：`λ_1,2 = 150 ∓ 50√5 = 38.19660112501051 / 261.8033988749895`，`ω_1 = 6.180339887499`，`ω_2 = 16.180339887499`，`φ_1 = [0.525731, 0.850651]`，`φ_2 = [0.850651, −0.525731]`。

| 测试 | 实测 |
|---|---|
| 解析自由振动（`ζ = [0.05, 0.02]`，`dt = 0.002`，1000 步，Newmark + **一致初始加速度** `a0 = −ω²u0`） | 模态 1 隔离：`max|u − u_exact| = 6.862320e-5`、`max|q_2| = 1.649e-14`；模态 2 隔离：`1.219334e-3`、`max|q_1| = 6.534e-14`；末步 `|q_1(T)| = 0.519947 ≤ e^{−ζ1ω1T} = 0.539003` |
| `O(dt²)` 收敛（`t_end = 1.0`，dt = 0.004 / 0.002 / 0.001） | `1.611247e-4 / 4.028279e-5 / 1.007095e-5`，比值 `4.000 / 4.000` |
| 与 Rayleigh 2 参数等价（`αM = 0.613049516849971`，`βK = 1.304951685e-4`；`ζ_i = αM/(2ω_i)+βKω_i/2` 复算误差 < 1e-12；`u0 = [0.3, −0.2]`、`v0 = [0.1, 0.05]`，60 步 `dt = 0.01`，Linear） | max`|Δ(u, v, a, R_free)|`：Newmark `8.881784e-16`、HHT(0.9) `1.442402e-12`、HHT(1.0) `8.881784e-16`、TRBDF2 `1.044498e-12`、GA(ρ∞=0.8) `2.160050e-12`、GA(ρ∞=1.0) `8.881784e-16`（均 ≤ 1e-9；与无阻尼差 > 1e-3） |
| 四隐式积分器衰减（`ζ = [0.06, 0.03]`，`dt = 0.002`，1000 步，Newton） | Newmark `6.151534e-5`、HHT(0.9) `7.727971e-5`、TRBDF2 `1.230521e-4`、GA(ρ∞=0.8) `6.496207e-5`；`iterations` 最大 2；`norms` 最大 `6.0e-17`–`7.4e-17`；`|q_2| < 1e-9` |
| `run(1)` 循环 vs `run(n)`（四积分器，8 步） | 全部 `diff = 0.000e0`（逐位）；`dt` 变化 / `t=0` 重开有限且 `time` 正确 |
| GA 首步 `a_0`（`v0 = [0.3, −0.2]`、`P0 = [0.2, −0.1]`、`dt = 0.01`、ρ∞=0.8） | `a0 = [0.005645531, 0.029134662]`（`C v0 = [1.943545e-1, −1.291347e-1]`）；与独立 2×2 参考 `|Δu| = 4.337e-19 / |Δv| = 1.110e-16 / |Δa| = 1.421e-14`；a0 去掉 `C v0` 项则 `a_1` 差 `9.742e-2`；modal vs 等价 Rayleigh 首步 `1.421e-14` |
| 反力含 `C v`（2-DOF 自由振动 40 步、`ζ = [0.06, 0.02]`） | `max|R_free − (K u + M a + C v)| = 1.077e-14`（≤1e-8）；`max|C v| = 1.796368`；末步固定端 `R[0] = −46.3994`、`R[2] = −2.477e-11`、`R[4] = 1.254e-12` |
| 六种 solver（四积分器 × 6 = 24 组） | 与 `bandGeneral` 最大差 `0 – 4.663e-15` |
| 悬臂梁（4×`ElasticBeamColumn2D` 一致质量，12 自由 dof；`ω = [1.111898e-1, 6.976037e-1, 1.966143e0]`） | GA(ρ∞=0.8) 解析 `max|u − φ1·decay| = 1.180e-5`；modal vs 等价 Rayleigh：Newmark `3.819e-14`、HHT `3.303e-14`、TRBDF2 `1.969e-14`、GA `2.989e-14` |
| 非线性（Steel01 `E=100, Fy=1, b=0.1`，1-DOF） | 调用时刻弹性 `ω = 10.000000000`；屈服后（`t = 1.5`、`u = 0.06`）旧 basis 不变、重新调用 `ω = 3.162277660 (= √10)`；`max_iter = 1` 首步 `convergence`（`iter = 1, norm = 4.962779e-5`）回滚 `time = 0` / 位移 / 反力不变；续 3 步成功；小荷载 1-DOF modal vs Rayleigh(`αM = 2ζω = 1.0`) `max|Δu| = 0.000e0` |
| Path 加权外载（HHT(0.8) / GA(ρ∞=0.5)，40 步） | modal vs Rayleigh `0.000e0` / `1.421e-14` |
| 校验 / 错误 | 空 / 重复 / `ζ<0` / `ζ=1` / `ζ=1.5` → `badArgs`；NaN/±Inf → `nonFinite`；`mode=2` → `badArgs out of range`；全固定 → `badArgs no free dofs`；机构 → `badArgs not positive definite`；`M = 0` → `badArgs mass matrix is zero`；Concrete01 越过峰值 → `badArgs not positive definite`；隔板 → `unimplemented rigidDiaphragm` |
| `ExplicitDifference` + modal | `run(0)` 与 `run(2)` 均 `badArgs`（消息含 `ExplicitDifference does not support modal damping`）；`time = 0`、位移不变、modal 保留；`set_rayleigh(0.1, 0.0)` 后显式可用（`time = 0.01`） |
| 快照 / 只读 | `to_json_value` / `to_json_string` / `to_binary` / `save_binary` → `unimplemented`（消息含 `modal damping`，不生成文件）；`set + clear` 后 `to_json_string()` 与之前逐位一致；`eigen(2)` 前后特征值/振型逐位不变；`to_binary` 往返 `toJSON` 逐位一致；失败调用不污染（`toJSON` 逐位） |

`feajs-analysis` 单测 +2：`modal_damping_operator_properties_2dof_chain`（自由 dof 2×2 对称、固定 dof 行列 0、`ΦᵀCΦ = diag(2ζω)` ≤1e-9、`matvec` 与稠密一致）、`modal_damping_validation_errors`（空/重复/`ζ` 范围/NaN/Inf/越界/`ζ=0` 空算子）。

### 6.2 JS（`tests/js/m7_modal_damping.test.ts`，10 tests）

解析隔离与 `O(dt²)`（误差比 3.9–4.1）、与等价 Rayleigh 四积分器 + HHT(1.0)/GA(1.0)（≤1e-9）、四积分器衰减与 `iterations/norms`、`run(1)` 循环 vs `run(n)`（`diff === 0`）+ `dt` 变化 + `t=0` 重开、GA 首步 `a0`（2×2 独立参考 ≤1e-12；`a1` 差 >1e-2）+ 反力 `C v`（残差 ≤1e-8）、互斥（后设置者生效逐位一致）+ `clearModalDamping` + `ζ=0/0.99`、错误 25+ 类（`badArgs`/`nonFinite`/`unimplemented`）+ 软化/机构/无质量/无自由 dof/隔板、`ExplicitDifference` `run(0)`/`run(1)` 拒绝 + Rayleigh 恢复、快照拒绝 + 清除恢复逐位一致 + `eigen` 不变、Steel01 回滚/续算 + 1-DOF 等价（`< 1e-9`）+ d.ts 入口声明。

### 6.3 示例 `examples/modal_damping.js`（46/46 checks）

2-DOF 解析（模态隔离 `1.65e-14` / `6.53e-14`、衰减包络、`O(dt²)` 比值 `4.000/4.000`）；Rayleigh 等价（`8.88e-16` / `1.44e-12` / `1.04e-12` / `2.16e-12` / `8.88e-16`）；四积分器衰减 + `iterations/norms`；`run(1)` vs `run(n)` 差 0；GA 首步 `a0` 与反力；互斥 / `clear` / 快照拒绝与恢复 / Explicit 拒绝 / 12 类错误码；悬臂梁一致质量（四积分器 ≤ `4.05e-14`）；Steel01 屈服后重新 `modalDamping` vs `αM = 2ζ√10 = 0.316227766` 差 `0.000e0`。

### 6.4 全量复验（2026-12-22 实测）

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；
- `cargo test --workspace` **500 passed / 0 failed / 2 ignored**（483 基线 + `m7_modal_damping.rs` 15 + `feajs-analysis` 单测 2）；
- `pnpm --filter fea.js build:release` ✓：wasm raw **1,327,053 B** / Node zlib gzip-9 **456,650 B**（较 M7-07 1,316,507 / 452,994 +10,275 / +3,566 B；gzip 余量 **55,350 B ≈ 10.8%**）；
- `pnpm test` **37 files / 271 tests passed**（36·261 + `m7_modal_damping.test.ts` 10）；
- `node examples/*.js` **35/35**（`modal_damping.js` 46/46 checks）；goldens **23** 未改；
- `pnpm --filter feajs-web check:budget` ✓；`pnpm --filter feajs-web build` ✓ + `test:e2e` **11 passed**；`pnpm docs:build` ✓；`grep -rn "codex\|审查\|M[0-9]-" site --include=*.md` 空。

## 7. Clean-room 文献

- A. K. Chopra, *Dynamics of Structures: Theory and Applications to Earthquake Engineering*（经典模态阻尼：`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`，`ΦᵀMΦ = I` 时 `ΦᵀCΦ = diag(2ζ_iω_i)`；Newmark 平均加速度、HHT-α、TRBDF2 / 广义-α 加权残差）。
- R. W. Clough & J. Penzien, *Dynamics of Structures*（模态坐标解耦与经典阻尼矩阵构造）。
- J. Chung & G. M. Hulbert (1993), *A Time Integration Algorithm for Structural Dynamics with Improved Numerical Dissipation: The Generalized-α Method*, J. Appl. Mech. 60(2):371–375（既有 GA 实现）。
- 未复制/翻译 OpenSees 源码（`ModalDamping` 为独立实现，未与 OpenSees 黑盒对拍；数值以解析解 / 等价 Rayleigh / 独立 2×2 参考交叉验证）。

## 8. 独立审查与修订（2026-12-22）

- 独立 codex 审查（基线 `aa5ac31`，`PRE/POST aa5ac31 dirty=0`）：**不通过 0 Blocker / 1 Major / 2 Minor / 0 Nit**；报告 `docs/reviews/codex-independent-review-M7-08-2026-12-22.md`。
- **Major**：`solve_modal_damping` 在 `max_mode + 1` 前未先判越界，Rust 公开 API `set_modal_damping(&[(usize::MAX, ζ)])` 整数溢出 panic → 改为先判 `max_mode >= nfree` 返回 `badArgs`（失败不改动既有 modal/rayleigh）；补 `usize::MAX` / `mode == nfree` / 失败保持状态回归。
- **Minor**：公开字段 `rayleigh` 可直接改写绕过 setter 互斥 → `run_transient_integrator_into` 入口（`run(0)` 也校验，状态推进前）在 `modal_damping.is_some()` 且 Rayleigh 四项任一非零时返回 `badArgs`（消息含 `mutually exclusive`）；补直接字段绕过（αM/βK/βKInit/βKComm 四项、`run(0)`、状态不推进、清零后恢复、setter 仍清 modal）回归。
- **Minor**：提交状态回填 `aa5ac31` + 审查结论（`docs/00` §3r/头部/阶段/§4、`README.md`、`docs/MILESTONE-M7.md`、本 spec、`docs/02` 脚注）。
- 修订后复验（父代理实测）：`cargo test --workspace` **500 passed / 0 failed / 2 ignored**（`m7_modal_damping.rs` 15 tests）· `pnpm test` **37 files / 271 tests** · examples **35/35**（`modal_damping.js` 46/46）· wasm raw **1,327,053 B** / gzip-9 **456,650 B**（宿主 release 重建；gzip 余量 55,350 B ≈10.8%）· E2E **11 passed** · `pnpm docs:build` ✓ · `site/` 无内部词。
