# Spec M3-02 · 单元质量矩阵（`Truss` / `ElasticBeamColumn2D` 的 `rho` · 集中 / 一致质量）

> 状态：**已实现（2026-12-19）** —— M3 第二片；clean-room（公开教材一致质量公式 + OpenSeesPy 3.8.0 黑盒探针）
> 公式出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*, 4th ed. (2002) §11.4（一致质量）；Bathe, *Finite Element Procedures* (1996) §9.4；Clough & Penzien, *Dynamics of Structures* (1993) Ch. 18（梁的集中/一致质量）；Przemieniecki, *Theory of Matrix Structural Analysis* (1968) §10（梁一致质量 `m/420·[…]`）。
> 验证：`tests/golden/L3_element_mass.json`（oracle openseespy 3.8.0，dev-only；5 个 case）。

---

## 1. 新增 API

| 入口 | 说明 |
|---|---|
| `new Truss({ i, j, A, material, rho?, consistent? })` | `rho`：质量密度（缺省 `0` = 无质量）；`consistent`：`false`（缺省）= **集中**，`true` = **一致**（M3-02）。getters `rho`、`consistent` |
| `new ElasticBeamColumn2D({ i, j, A, E, I, transform?, rho?, consistent? })` | 同上（缺省 `rho = 0`、`consistent = false` 集中）。getters `rho`、`consistent` |
| 校验 | `rho` NaN/Inf → `nonFinite`；`rho < 0` → `badArgs`；`consistent` 非布尔（字符串/数字）→ `badArgs`；`opts` 非对象（`null`/primitive）或含未知键 → `badArgs`（白名单：Truss `i,j,A,material,rho,consistent`；梁 `i,j,A,E,I,transform,rho,consistent`）|

Rust 面：`Element` trait 新增默认方法 `has_mass() -> bool`（默认 `false`）与 `mass_matrix(ctx, out)`（默认不动 `out`；`out` 约定先 `zero()`）；
`Truss::with_mass(rho, consistent) -> Result<Self, FeaError>` / `rho()` / `consistent()`；`ElasticBeamColumn2D::with_mass(rho, consistent)` / `rho()` / `consistent()`；
`feajs_analysis::static_analysis::assemble_mass_matrix(domain) -> Vec<(usize,usize,f64)>`（节点对角质量 + 各单元质量矩阵的全局 COO，完整 dof）；
`Session::add_truss_with_mass(i, j, a, material, rho, consistent)`、`Session::add_beam2d_with_mass(i, j, a, e, iz, pdelta, rho, consistent)`（`add_truss` / `add_beam2d_with` 等价于 `rho = 0`）。

## 2. 质量矩阵公式

记 `m = rho · A · L`（单元总质量）。

### 2.1 `Truss`（2D/3D，各向同性平动块；OpenSees 3.8 实测一致）

- **集中**（`consistent = false`）：每个节点的**每个平动 dof**（`d = 0..ndm`）`M_ii = m/2`，其余 0。
  （注意：横向 dof 也有 `m/2`，不是只加在杆轴方向。）
- **一致**（`consistent = true`）：`M = (m/6)·[[2I, I],[I, 2I]]`（平移 dof 的子空间）→ 同节点同 dof 对角 `m/3`，
  i↔j 同 dof 耦合 `m/6`；每个平动方向相同（各向同性）。

### 2.2 `ElasticBeamColumn2D`（局部 dof 序 `[u1, v1, θ1, u2, v2, θ2]`）

- **集中**（`consistent = false`）：平动 dof（`u1,v1,u2,v2`）`m/2`；转动 dof（`θ1,θ2`）`0`。
- **一致**（`consistent = true`，Euler–Bernoulli，**无转动惯量项**）：
  - 轴向 `[u1,u2]`：`(m/6)·[[2,1],[1,2]]`；
  - 弯曲 `[v1,θ1,v2,θ2]`：`(m/420)·[[156, 22L, 54, −13L],[22L, 4L², 13L, −3L²],[54, 13L, 156, −22L],[−13L, −3L², −22L, 4L²]]`。
- 全局：`M_g = Tᵀ M_l T`（`T` 与刚度同一套 `transform_matrix(c, s)`）。

### 2.3 时程装配（M3-01 的对角 `mass[]` 推广为一般 `M`）

`M = diag(Node.mass) + Σ_e M_e`（`assemble_mass_matrix`，COO 三元组；重复项由求解器累加）。
`transient.rs` 每次迭代：`kv = K·v`、`mv = M·v`、`ma = M·a`（`matvec`）；

```
R      = P − (M a + αM·M v + βK·K v + f_int(u))     （自由 dof）
K_eff  = (1 + a1·βK)·K_t + (a0 + a1·αM)·M           （自由 dof 缩减）
reaction = f_int + M a + C v − P                     （固定 dof 即支座反力）
```

## 3. Oracle 探针（OpenSees 3.8.0.0，`scratch/probe_m3_mass*.py`）

| 探针 | 结论 |
|---|---|
| `Truss -rho rho`（无 `-cMass`） | 集中：每节点每平动 dof（含横向）`m/2`（悬臂式探针：横载 `uy = F/(a0·m/2)`） |
| `Truss -rho rho -cMass 0` | 集中（`-cMass` 带 0/1 参数） |
| `Truss -rho rho -cMass 1` | 一致：各向同性 `m/6·[[2I,I],[I,2I]]`（水平杆横/轴向 `m/3`；斜杆 (3,4) 验证 `M₂₂ = (m/3)I`） |
| `elasticBeamColumn ... -mass rho`（无 `-cMass`） | 集中：平动 `m/2`、转动 0（首步 `uy = 0.0526315789`、`rz = 0.0789473684`） |
| `elasticBeamColumn ... -mass rho -cMass`（**无参 flag**；带 `0`/`1` 也算一致） | 一致：`m/420·[…]`，无转动惯量项（首步 `uy = 0.0980619034`、`rz = 0.1748625976`） |
| `elasticBeamColumn` 单元名 | openseespy 3.8 只认小写 `elasticBeamColumn`（`ElasticBeamColumn` → unknown） |

## 4. Golden `L3_element_mass.json`（rtol 1e-9 / atol 1e-12）

全部：Constant 序列、节点 2 单点荷载 `F = 1`、`dt = 0.05`、10 步、Newmark(0.5, 0.25)、无 Rayleigh、`Linear` 算法、`BandGeneral`。
记录：每步节点 2 全部 dof 的 `[disp, vel, accel]`（Truss 6 元；梁 9 元）；`t` 另列。

| case | 模型 | 首步闭式 |
|---|---|---|
| `truss_lumped` | 2D 桁架 (0,0)-(1,0)，A=1, E=100, rho=0.02（m=0.02）；1 固支、2 固 uy、Fx=1；集中 | `u₁ = 1/(100 + 1600·0.01) = 1/116` |
| `truss_consistent` | 同上；一致 | `u₁ = 1/(100 + 1600·0.02/3)` |
| `beam2d_lumped` | 悬臂梁 (0,0)-(1,0)，A=1, E=100, I=0.01, rho=0.02；1 固支、2 自由、Fy=1；集中 | `uy₁ = 1/19`、`rz₁ = 3/38` |
| `beam2d_consistent` | 同上；一致 | `(K_ff + a0·M_ff)·d = [1,0]`，`M_ff = m/420·[[156,−22],[−22,4]]` |
| `beam2d_consistent_inclined` | 同上但 (0,0)-(3,4)（L=5）；一致（检验 `Tᵀ m T`） | — |

## 5. 测试与验收

| 层 | 内容 |
|---|---|
| `crates/feajs-api/tests/l3_element_mass.rs` | 5：`truss_lumped_matches_golden_and_closed_form` · `truss_consistent_matches_golden_and_closed_form` · `beam2d_lumped_and_consistent_match_golden`（含 inclined）· `beam2d_first_step_closed_forms` · `element_mass_validation` |
| `tests/js/l3_element_mass.test.ts` | 4：truss lumped（`u1 = 1/116`）· truss consistent · beam2d lumped/consistent/inclined · 选项契约（rho/consistent/未知键/getters） |
| Example | `examples/beam2d_mass_newmark.js`（集中 / 一致 首 10 步表） |

## 6. 实现落点

- `crates/feajs-core/src/traits.rs`：`Element::{has_mass, mass_matrix}`（默认无质量）
- `crates/feajs-elements/src/truss.rs`：`rho/consistent` 字段 + `with_mass` + `mass_matrix`
- `crates/feajs-elements/src/beam2d.rs`：`rho/consistent` 字段 + `with_mass` + `mass_matrix`（局部一致/集中 → `Tᵀ M T`）
- `crates/feajs-analysis/src/static_analysis.rs`：`assemble_mass_matrix`
- `crates/feajs-analysis/src/transient.rs`：质量改为 COO 三元组 `m_trip` + `matvec`；`K_eff`、残差、反力公式见 §2.3
- `crates/feajs-api/src/session.rs`：`add_truss_with_mass` · `add_beam2d_with_mass`（`add_beam2d_with` 委托 `rho=0`）
- `crates/feajs-wasm/src/classes.rs`：`Truss` / `ElasticBeamColumn2D` 增 `rho`/`consistent` 选项与 getters；`check_opts_keys` / `opt_bool` / `opt_rho`；**两构造器改为白名单校验**（未知键 → `badArgs`）
- `packages/fea.js/scripts/build.mjs`：d.ts（Truss / ElasticBeamColumn2D 选项 + `rho` / `consistent` getters）
- oracle：`oracle/cases/L3_element_mass.py` → `tests/golden/L3_element_mass.json`

## 7. 已知边界（诚实）

- 3D 梁（`ElasticBeamColumn3D`）、纤维梁（`DispBeamColumn2D` / `ForceBeamColumn2D`）、`ZeroLengthSection` 的单元质量**未实现**（`rho` 选项不存在 → 未知键 `badArgs`；后续切片再加）。
- 一致质量不加转动惯量项（与 OpenSees `elasticBeamColumn -cMass` 一致）。
- `Truss` 质量各向同性（与 OpenSees 3.8 实测一致，非「仅沿杆轴」）。
- `element_mass` 只进 `M`，不改刚度/内力/Rayleigh 的 `βK` 定义（`K` 仍是切线刚度）。
