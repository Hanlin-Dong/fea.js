# M7-02 · `eigen` 特征值 / 模态分析

> 日期：2026-12-21 · 状态：**M7 首批（优先级 2）已提交 `6318257`**；独立审查结论 **0 Blocker / 3 Major / 6 Minor / 3 Nit** → **审查修订完成**（当前工作树，未 `git add/commit`，待父代理提交）：本片相关修订为 `eigen` **真正只读**（在 `Domain` 克隆上装配切线/质量 → 冷启动/预热 `toJSON()` 逐位一致，含 Truss `length/dir` 与 Concrete01 `-0.0`）、Jacobi 100 轮后未收敛显式报 `convergence`（`test="Jacobi"`）、Cholesky 相对主元阈值 `1e-12·max_diag` 作为已知限制写明并加对比度回归、NumPy 对照数字说明。
> 位置：`crates/feajs-analysis/src/eigen.rs`（自写 Cholesky + 循环 Jacobi）·
> `crates/feajs-api/src/session.rs`（`Session::eigen`）· `crates/feajs-wasm/src/classes.rs`（`Model.eigen`）·
> `packages/fea.js/scripts/build.mjs`（`index.d.ts` `EigenResult`）。
> 测试：`crates/feajs-api/tests/m7_eigen.rs`（6 tests）· `tests/js/m7_eigen.test.ts`（6 tests）·
> 示例：`examples/modal_analysis.js`。
> 算法：clean-room 自写（标准 Cholesky 分解 + 对称矩阵循环 Jacobi 特征分解；无新外部依赖；未复制/翻译
> OpenSees 源码）。

---

## 1. 目标与范围

- 自由 dof 上求解广义特征问题 `K φ = λ M φ`：
  - `K` = 当前状态切线刚度（`assemble_tangent` 的自由 dof 子矩阵；与 `m.systemMatrix()` 同一装配，会对单元
    按当前节点位移同步 trial 状态，但不 commit、不改 `time` / 位移）；
  - `M` = 全局质量矩阵（`assemble_mass_matrix` 的自由 dof 子矩阵 = 节点对角质量 `Node.mass` + 单元质量
    `mass_matrix`；一致/集中由单元 `rho` / `consistent` 决定）。
- 输出 `num_modes` 个最低阶特征对：特征值 `λ`（升序）、圆频率 `ω=√λ`、频率 `f=ω/(2π)`、周期 `T=1/f`、
  振型（全 dof 向量，节点 tag 升序 × ndf；固定 dof 处为 0；M-归一 `φᵀMφ = 1`）。
- **真正只读**：`solve_eigen` 在 `Domain::clone()` 上装配 `K` / `M`（`update` 只改克隆中的单元查询缓存与
  材料 trial 状态），原 `Domain` 完全不变 → `eigen` 前后 `toJSON()` 逐位相同（冷启动与先调用
  `systemMatrix()` 预热两种情形均测）。
- **不在本片**：`rigidDiaphragm` 投影（`TᵀKT`/`TᵀMT`，当前明确 `unimplemented`）、`responseSpectrum` /
  `modalDamping`（M7 剩余 backlog）、稀疏 / Lanczos / 移位反迭代（当前稠密 O(n³)，`n ≤ 300` 可接受）、
  复模态 / 非对称 `K`、`K` 非正定（软化 / 机构）情形的负/零特征值。

---

## 2. API

### 2.1 Rust（`feajs-api`）

```rust
#[derive(Clone, Debug)]
pub struct EigenResult {
    pub eigenvalues: Vec<f64>,      // λ（升序）
    pub frequencies: Vec<f64>,      // ω = √λ (rad/s)
    pub periods: Vec<f64>,          // T = 2π/ω = 1/f (s)
    pub eigenvectors: Vec<Vec<f64>>,// 每个长度 = ndof = 节点数 × ndf；固定 dof 处 0；M-归一
    pub num_free: usize,            // 自由 dof 数
}

// feajs-analysis
pub fn solve_eigen(domain: &mut Domain, num_modes: usize) -> Result<EigenResult, FeaError>;
// feajs-api
impl Session { pub fn eigen(&mut self, num_modes: usize) -> Result<EigenResult, FeaError>; }
```

### 2.2 JS / d.ts / wasm

```ts
export interface EigenResult {
  numModes: number;
  eigenvalues: number[];       // λ 升序
  frequencies: number[];       // ω = √λ rad/s
  periods: number[];           // T = 2π/ω s
  modeShapes: Float64Array[];  // 每个长度 = 节点数 × ndf（节点 tag 升序 × ndf；固定 dof = 0）
}
export declare class Model {
  /** 特征值 / 模态分析：自由 dof 上 K φ = λ M φ（当前切线刚度 K + 节点/单元质量 M；不修改模型状态）。 */
  eigen(numModes?: number | { numModes?: number }): EigenResult;
}
```

```js
import { Model, ElasticBeamColumn2D } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
// ... 节点 / ElasticBeamColumn2D({ rho, consistent: true }) 等 ...
const res = m.eigen(3);
res.eigenvalues;   // [λ1, λ2, λ3]（升序）
res.frequencies;   // [ω1, ω2, ω3] rad/s
res.periods;       // [T1, T2, T3] s
res.modeShapes[0]; // Float64Array(ndof)：节点 tag 升序 × [ux, uy, rz, …]，固定 dof = 0，M-归一
```

- `m.eigen()` / `m.eigen(undefined)` / `m.eigen(null)` / `m.eigen({})` → `numModes = 1`；
  `m.eigen(n)` 或 `m.eigen({ numModes: n })`：`n` 必须为正整数（有限、整数、`>= 1`）；`NaN` / `±Inf` → `nonFinite`；
  0 / 负数 / 小数 / 非数类型 / 未知对象键 → `badArgs`。
- `Model.eigen` 不改变模型状态（不 commit、不改 `time` / 位移 / 反力）；可随时调用，之后可继续 `analysis(...).run()`。

---

## 3. 算法（自写，无新外部依赖）

### 3.1 自由 dof 子空间与校验

1. `num_modes == 0` → `badArgs`；`rigidDiaphragm` 非空 → `unimplemented`（消息含 `rigidDiaphragm`）。
2. `free_of / nfree`（`free_dof_map`）：固定 dof 不进入自由 dof。
   - `nfree == 0` → `badArgs`（`eigen: no free dofs (all dofs are fixed)`）；
   - `num_modes > nfree` → `badArgs`（`numModes {n} exceeds number of free dofs {nfree}`）。
3. 在 `Domain::clone()` 上装配 `K`（`assemble_tangent`，全 dof 三元组）与 `M`（`assemble_mass_matrix`，全 dof
   三元组）→ 取自由 dof 子矩阵（稠密 `n×n`，重复项相加，对称化 `A ← (A+Aᵀ)/2`）；非有限项 → `nonFinite`；
   `M` 全零 → `badArgs`（`mass matrix is zero — assign node masses (node.mass) or element rho`）。
   **原 `Domain` 不被 `update` 触及**（克隆成本 = 复制节点/材料/单元状态，`n ≤ 300` 可忽略）。

### 3.2 Cholesky `K = L Lᵀ`（`K` 正定假定）

```
μ_max = max_i K_ii,  piv_tol = 1e-12 · μ_max
for i = 0..n-1:
  for j = 0..=i:
     s = K_ij − Σ_{p<j} L_ip L_jp
     if i == j:  若 s 非有限或 s <= piv_tol
                 → badArgs("eigen: K not positive definite (Cholesky pivot … at row i); the model may have a mechanism or unconstrained rigid-body modes")
                 L_ii = √s
     else:       L_ij = s / L_jj
```

- 相对主元阈值 `1e-12·μ_max`：奇异（机构 / 未约束刚体模态 / 软化负切线）在分解阶段即报 `badArgs`
  （消息含 `not positive definite`），不 panic。
- **已知限制（高对比度刚度）**：该相对阈值会拒绝虽然 SPD 但刚度对比度 ≥1e12 的合法模型（实测 2×2
  `diag(1, ε)`：`ε=1e-11` 通过、`ε=1e-12` 与 `ε=1e-13` 被报 `K not positive definite`），可能被误判为
  机构；如需更高对比度可在未来版本将阈值可配置/降低（当前保持 1e-12 以稳健排除数值机构）。

### 3.3 合同变换 `C = L⁻¹ M L⁻ᵀ`

```
B = L⁻¹ M            （逐列前代：L B_col = M_col）
C = B L⁻ᵀ            （逐行：x L = B_row，x_j = (B_ij − Σ_{k<j} x_k L_jk)/L_jj）
C ← (C + Cᵀ)/2       （消除浮点不对称）
```

`C` 对称（`M` 对称时数学上对称）。`K` SPD、`M` 半正定 ⇒ `C` 半正定，特征值 `μ ≥ 0`。

### 3.4 循环 Jacobi 对称特征分解（`C = V diag(μ) Vᵀ`）

```
A ← C ;  V ← I
最多 100 轮扫描（函数形参 max_sweeps，生产调用 100）：
  若 off = √(Σ_{p<q} A_pq²) == 0 或 off ≤ 1e-15·√(Σ A_ii²) → 停止
  for p < q:
    若 A_pq == 0 或 |A_pq| ≤ 1e-18·(|A_pp|+|A_qq|) → 跳过
    τ = (A_qq − A_pp)/(2 A_pq)
    t = sign(τ)/(|τ| + √(1+τ²)) ;  c = 1/√(1+t²) ;  s = t·c
    A ← Jᵀ A J,  V ← V J    （J = [[c, s],[−s, c]] 作用在 p,q 列）
循环结束后复算 off / diag：
  若非有限 → nonFinite；若 off != 0 且 off > 1e-15·max(diag, 1e-300)
    → FeaError::Convergence { iter: max_sweeps, norm: off, test: "Jacobi" }（不静默返回）
μ_i = A_ii ;  y_i = V 的第 i 列
```

- 每对旋转使 `A_pq = 0`；二次收敛；`n = 24`（8 单元悬臂梁）几轮扫描即达 `off ≤ 1e-15·‖diag‖`。
- **未收敛显式报错**：100 轮后仍未达阈值 → `FeaError::Convergence`（`test="Jacobi"`，`norm` = 复算的
  off-diag Frobenius 范数），不返回未完全对角化结果；内部单测以 `max_sweeps=1` 在 3×3 稠密对称矩阵上触发。
- 复杂度：每轮扫描 `O(n³)`，最多 100 轮——`n ≤ 300` 可接受（稠密；大模型 / 稀疏需求列入未来 backlog）。

### 3.5 特征值 / 振型 / 归一化

```
μ 降序排序（= λ 升序）；μ_max = 最大 μ
若 μ_max 非有限或 <= 0 → badArgs（no positive generalized eigenvalues）
μ_floor = 1e-13 · μ_max
正特征值个数 n_pos = |{μ_i > μ_floor}|；若 n_pos < num_modes
  → badArgs("eigen: only {n_pos} positive generalized eigenvalues available (M may be singular / have massless dofs); requested numModes=…")

对前 num_modes 个（降序 μ）：
  λ = 1/μ  （λ > 0；升序）
  φ = L⁻ᵀ y（回代 Lᵀ φ = y），自由 dof 向量
  M-归一：φ ← φ / √(φᵀMφ)        （得到 φᵀ M φ = 1）
  符号约定：取 |φ_i| 最大分量，若其为负则整体取反（确定性输出，便于比较）
  全 dof 向量：固定 dof 处 0；自由 dof 按 `free_of` 写回
  ω = √λ ;  f = ω/(2π) ;  T = 1/f
```

- **排序**：`λ` 升序（最小 λ = 最大 μ 在前）。
- **`M` 半正定（如梁集中质量：转动 dof 无质量）**：`C` 有零特征值（`μ ≈ 0`）；`μ_floor = 1e-13·μ_max`
  过滤零模态，正特征值数量 = `rank(M)` 与自由子空间耦合的有效模态数；请求的 `num_modes` 超过可用正特征值数
  → `badArgs`（明确报错，不返回 NaN/∞）。最低若干阶有限特征对仍精确（`Kφ=λMφ` 变换不要求 `M` 可逆）。
- **`K` 非正定 / 奇异**：Cholesky 主元 `<= 1e-12·μ_max` → `badArgs`（消息 `not positive definite`）；
  Concrete01 越过峰值后切线负 / 未约束机构 / 无固定刚体模态模型均走此路径（不 panic）。

### 3.6 状态语义

- `solve_eigen` 在 `Domain::clone()` 上调用 `assemble_tangent`（`update` 只作用于克隆）与 `assemble_mass_matrix`；
  原模型 **不 commit、不改 `time` / 节点 disp / 反力、不改单元查询缓存（Truss `length/dir`）与材料 trial
  状态**；测试验证 eigen 前后 `disp`、`axialForce()`、`time` 一致，且 **冷启动与预热（先 `systemMatrix()`）
  两种情形 `toJSON()` 逐位相同**，之后可继续 `analysis(...).run()` 正常求解。
- 失败（如 Cholesky / Jacobi 失败）不改变模型状态（同样在克隆上装配）。
- 相关回滚修复：`Truss::commit_state/revert_to_last_commit` 现同时保存/恢复 `length/dir` 查询缓存 →
  MinUnbal / ArcLength 失败步回滚后 `toJSON()` 逐位一致（原冷启动失败回滚会残留 `length=10/dir=[1,0,0]`）。

---

## 4. 错误码

| 情形 | 错误码 | 消息要点 |
|---|---|---|
| `eigen(0)` / 负数 / 小数 / 字符串 / 数组 / 未知键对象 / `{numModes:0}` | `badArgs` | 入参校验 |
| `eigen(NaN/Infinity)` / `{numModes: NaN}` | `nonFinite` | |
| `numModes > nfree` | `badArgs` | `exceeds number of free dofs` |
| 无自由 dof（全固定） | `badArgs` | `no free dofs` |
| `K` 非正定 / 奇异（机构 / 未约束刚体模态 / 软化负切线） | `badArgs` | `K not positive definite`（含主元与行号；提示 mechanism / rigid-body） |
| Jacobi 100 轮扫描后仍未收敛（`off > 1e-15·‖diag‖`） | `convergence` | `iter: 100, norm: off, test: "Jacobi"`（内部单测 `max_sweeps=1` 触发；不静默） |
| `M` 全零（无节点质量且无 `rho`） | `badArgs` | `mass matrix is zero` |
| `M` 奇异导致正特征值不足（集中质量梁请求模式数 > 有效模态数） | `badArgs` | `only N positive generalized eigenvalues available` |
| `rigidDiaphragm` 非空 | `unimplemented` | `eigen with rigidDiaphragm is not supported` |

---

## 5. 测试与关键数字（2026-12-21 实测）

### 5.1 1-DOF 弹簧-质量（k=EA/L=100, m=2）

- λ = **50**（解析 50；相对误差 ≤1e-12 断言通过）；ω = 7.071067811865476 rad/s；`T = 2π/ω = 0.8885765876316732`。
- 振型（长度 4，固定 dof = 0）：`[0, 0, 0.7071067811865475, 0]`（M-归一 `φ_ux = 1/√m`，最大分量取正）。
- 单元质量：`Truss(A=1, E=100, rho=2)` 集中质量 → 每端 `m/2 = 1` → λ = **100**（≤1e-10）。

### 5.2 3-DOF 串联弹簧-质量链（k=100, m=1, L=1）

解析 `λ_j = (4k/m)·sin²((2j−1)π/14)`：

| 模态 | 计算 λ | 解析 λ | 相对误差 |
|---|---|---|---|
| 1 | 19.80622641951616 | 19.806226419516175 | 7.6e-16 |
| 2 | 155.4958132087371 | 155.49581320873708 | 1.3e-16 |
| 3 | 324.69796037174666 | 324.6979603717467 | 1.2e-16 |

max relative error = **7.175e-16**；升序、`ω=√λ`、`T=2π/ω` 一致；`ΦᵀMΦ = I` 非对角 ≤1e-9；
`Kφ−λMφ` 相对残差 ≤1e-9（Rust + JS 断言通过）。

### 5.3 2D 悬臂梁（8 单元 `ElasticBeamColumn2D`，一致质量 `rho=1`；L=10, E=1000, A=1, I=0.01）

Euler–Bernoulli 理论 `ω_n = (β_nL)²/L²·√(EI/(ρA))`（`β1L=1.875104068711961`, `β2L=4.694091132974175`,
`β3L=7.854757438237613`）：

| 模态 | 4 单元 ω_FEM | 4 单元相对误差 | 8 单元 ω_FEM | 8 单元相对误差 |
|---|---|---|---|---|
| 1 | 0.111190 | 6.54e-5 | **0.111186397** | **2.08e-6**（λ 相对 4.17e-6） |
| 2 | 0.697604 | 2.33e-3 | 0.696847519 | 8.00e-5（λ 相对 1.60e-4） |
| 3 | 1.966143 | 1.55e-2 | 1.952223929 | 6.08e-4（λ 相对 1.22e-3） |

- 网格加密（4→8 单元）前三阶误差单调下降（测试断言）。
- 8 单元 3 阶振型：`max |ΦᵀMΦ − I| = 4.313e-15`；示例内自由 dof 相对残差 `‖Kφ−λMφ‖ ≤ 9.43e-13`
  （Rust 测试断言 ≤1e-9）。
- **NumPy 独立对照**（scratch 脚本，未入库：导出 `K`/`M`，`numpy.linalg.cholesky` + `eigvalsh( L⁻¹ML⁻ᵀ )`）：
  λ = `[0.012362414870247, 0.485596464716785, 3.81117827003635]`；与 `m.eigen(3)` 最大相对差 **5.70e-13**
  （文档记录）；独立审查复算为 **5.136e-13**（同量级；不同 NumPy/LAPACK 版本非逐位复现）；NumPy 侧残差
  3.80e-14、`|ΦᵀMΦ−I|` 4.25e-15（审查侧 `max_rel_lam=5.136e-13`、`max_mode_diff=4.552e-15`、残差 6.697e-13、
  正交性 1.568e-15）。
- 集中质量 2 单元梁（转动 dof 无质量，`rank(M)=4 < nfree=6`）：`eigen(2)` 成功（正 λ 升序、残差/正交性
  ≤1e-9）；`eigen(5)` → `badArgs`（消息含 `positive generalized eigenvalues`）。

### 5.4 非线性切线（1-DOF Steel01 硬化杆：E=100, Fy=1, b=0.1, A=1, L=1, m=1）

- 弹性初始：λ = **100**，ω = 10。
- `LoadControl(1.5)` + Newton 推至屈服后（u = 0.06，t = 1.5）：切线 `K_t = A·bE/L = 10` → λ = **10**，
  ω = 3.162278（ω 下降 √10 倍）。
- eigen 前后：`disp`、`axialForce()`、`time` 不变（≤1e-15）；之后 `LoadControl(0.5)` 继续到 `u = 0.11`
  （`t = 2.0`）正常收敛（状态未污染）。

### 5.5 错误路径（Rust + JS）

`numModes=0` / 越界 / 全固定 / 机构（K 奇异）/ 无质量 / 软化后 K 非正定 / 集中质量正特征值不足 / 隔板 /
JS 类型与对象选项非法 → 各自 `badArgs` / `nonFinite` / `unimplemented`，不 panic（详见 §4）。

### 5.6 测试清单

- Rust `crates/feajs-api/tests/m7_eigen.rs` **6 tests**：`sdof_spring_mass_eigen_matches_analytic` ·
  `three_dof_chain_eigen_matches_analytic` · `cantilever_beam_frequencies_approach_euler_bernoulli` ·
  `nonlinear_tangent_eigen_frequency_drops_without_state_change` · `eigen_is_read_only_to_json_bitwise_cold_and_warm` ·
  `eigen_error_paths`；`feajs-analysis/src/eigen.rs` 单测 **3**（Cholesky + Jacobi 小矩阵、Jacobi 未收敛
  `max_sweeps=1` 触发 `convergence`、Cholesky 相对主元阈值对比度）。
- JS `tests/js/m7_eigen.test.ts` **6 tests**：解析 1-DOF / 3-DOF 链、悬臂梁（理论 + 残差/正交性 + 集中质量）、
  非线性切线 + 状态不变、eigen 只读 `toJSON()` 冷启动/预热逐位一致、错误与选项校验。
- 示例 `examples/modal_analysis.js`（8 单元悬臂梁前 3 阶 λ/ω/f/T/振型摘要/理论对照/残差/正交性 + Steel01
  屈服前后 λ 变化）。

---

## 6. 已知限制

1. **`K` 必须正定（SPD）**：软化 / 负切线 / 机构 / 未约束刚体模态 → `badArgs`；不返回零/负特征值模态，
   也不做移位（shift-invert）求负特征值。
2. **`M` 半正定**：支持（如集中质量梁转动 dof 零质量），但可用正特征值数受 `rank(M)` 限制，超请求报
   `badArgs`；不返回 ∞ 特征值对应的广义坐标。
3. **稠密 O(n³)**：内存 `n²`；`n ≤ 300` 可接受（悬臂 8 单元 n=24 即时）；大模型未做稀疏 Lanczos / 子空间迭代
   （列入 M7 后续 backlog）。
4. **无 `rigidDiaphragm`**：未做 `TᵀKT`/`TᵀMT` 投影 → `unimplemented`。
5. **振型符号**：最大幅值分量取正（确定性约定）；与其它软件对比时注意符号可能相反。
6. **质量模型**：`M` = `assemble_mass_matrix`（节点对角质量 + 单元质量；一致/集中由单元 `rho`/`consistent`
   决定）；无附加模态质量 / 静力凝聚 / Guyan 缩减。
7. **真正只读（克隆装配）**：`solve_eigen` 在 `Domain::clone()` 上调用 `assemble_tangent` / `assemble_mass_matrix`
   → 原模型 trial 状态、查询缓存与 `toJSON()` 逐位不变（冷启动与预热均验证）；成本为每次调用克隆一次 Domain
   （节点 + 材料/单元状态；`n ≤ 300` 可忽略）。
8. **Cholesky 相对主元阈值 `1e-12·max_diag`**：高刚度对比度（≥1e12）的合法 SPD 模型会被拒绝为
   `badArgs (K not positive definite)`（2×2 `diag(1,1e-11)` 通过、`1e-12/1e-13` 拒绝；单测固化）；
   当前不可配置，未来可评估按模型尺度或可配置阈值。
9. **Jacobi 固定上限 100 轮**：未收敛不再静默——返回 `FeaError::Convergence { iter: 100, norm: off, test: "Jacobi" }`；
   常规 `n ≤ 300` 对称矩阵远少于 100 轮。
10. **无 `responseSpectrum` / `modalDamping`**：M7 剩余 backlog（优先级 9），本片未做。

---

## 7. 验证记录

见 `docs/MILESTONE-M7.md` §4（fmt / clippy / cargo test / wasm release / vitest / examples / E2E / docs / site
grep 实测数字）与 `docs/00-开发路径.md` §3l。
