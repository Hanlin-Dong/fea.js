# M3-07 · 单元质量补全（`ElasticBeamColumn3D` / `DispBeamColumn2D` / `ForceBeamColumn2D` 的 `rho` · 集中 / 一致质量）

> 状态：**实现完成（2026-12-20）** —— M3 遗留清理第 3 片（M3-02 只覆盖了 `Truss` 与 `ElasticBeamColumn2D`）。
> 依赖：M3-02（`Element::{has_mass, mass_matrix}` · `assemble_mass_matrix` · `rho` = 质量密度语义）。
> 公式出处：Euler–Bernoulli 梁一致质量矩阵（无转动惯量项）见 Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*, 4th ed. (2002) §11.4；Przemieniecki, *Theory of Matrix Structural Analysis* (1968) §10；3D 梁的 xy / xz 两平面组合按 `θy = −dw/dx` 约定（与 M2-06 刚度符号一致）。
> 验证：`tests/golden/L3_element_mass_completion.json`（oracle openseespy 3.8.0，dev-only；7 case）。

---

## 1. 目标 / 非目标

**目标**

- `ElasticBeamColumn3D({ rho?, consistent? })`（M3-07）：`m = rho·A·L`；集中 = 每节点平动 `(u,v,w)` 各 `m/2`、转动 `(θx,θy,θz)` 0；一致 = 轴向 + xy / xz 两平面 Euler–Bernoulli 一致质量（无扭转/转动惯量项），`Tᵀ M_l T` 到全局。
- `DispBeamColumn2D({ rho?, consistent? })` / `ForceBeamColumn2D({ rho?, consistent? })`（M3-07）：`Section2D::area()`（默认 `None`；`FiberSection2D` = `Σ 纤维 A`）；`m = rho·area·L`；局部 6×6 集中 / 一致质量与 `ElasticBeamColumn2D`（M3-02）完全相同，按既有 `Linear2D` 变换 `Tᵀ M T` 到全局。
- 旧 API / 旧行为不变：旧构造选项、旧 `Session` 方法、旧 wasm 选项都等价 `rho = 0`（无质量）。
- 文档、测试、example、golden 齐备。

**非目标**

- `ZeroLengthSection` 不加 `rho`/`consistent`：零长度单元**无分布质量**（设计如此；惯性由节点质量 `Node.mass` 与相邻单元质量提供）。
- 不加转动惯量项（与 OpenSees `-cMass` 一致）；不做 3D 纤维梁 / 3D `PDelta`；不改刚度/内力/Rayleigh 定义（`element_mass` 只进 `M`）。
- 不跟随 OpenSees 的 `forceBeamColumn -cMass` 被忽略行为（见 §6）。

## 2. API

```js
new ElasticBeamColumn3D({ i, j, A, E, G, J, Iy, Iz, transform?, rho?, consistent? });
new DispBeamColumn2D({ i, j, section, integration?, transform?, rho?, consistent? });
new ForceBeamColumn2D({ i, j, section, integration?, transform?, rho?, consistent? });
```

| 入口 | 说明 |
|---|---|
| `ElasticBeamColumn3D({ ..., rho?, consistent? })` | `rho`：**质量密度**（质量/体积，有限、`≥ 0`，缺省 `0` = 无质量）；`m = rho·A·L`。`consistent`：`false`（缺省）= 集中，`true` = 一致。getters `rho`、`consistent`（wasm 类） |
| `DispBeamColumn2D({ ..., rho?, consistent? })` / `ForceBeamColumn2D({ ..., rho?, consistent? })` | 同上；面积取截面原型 `area()`（`FiberSection` → `Σ 纤维 A`）；`m = rho·area·L` |
| 校验 | `rho` NaN/Inf → `nonFinite`；`rho < 0` → `badArgs`；`consistent` 非布尔 → `badArgs`；`opts` 非对象或未知键 → `badArgs`（`ElasticBeamColumn3D` 白名单加 `rho, consistent`；`DispBeamColumn2D` / `ForceBeamColumn2D` facade 规格类白名单加 `rho, consistent`，`addElement` 时把 `{ rho, consistent }` 交给 wasm `addDispBeam2D` / `addForceBeam2D` 的可选 `mass` 参数校验）。`rho: null` / `undefined` 视同缺省（与 M3-02 一致） |
| 纤维梁面积校验 | `rho > 0` 且截面 `area()` 为 `None` 或 `≤ 0` → `badArgs`（`"DispBeamColumn2D {tag}: rho requires a section with known area"` 等）；`rho = 0` 总是允许（无论面积是否已知） |

Rust 面：

- `Element` trait：`has_mass()` / `mass_matrix(ctx, out)`（M3-02 默认实现不变）。
- `Section2D` trait 新增默认方法 `fn area(&self) -> Option<f64> { None }`；`FiberSection2D` 实现返回 `Some(Σ fibers.area)`。
- `ElasticBeamColumn3D::{with_mass(rho, consistent) -> Result<Self, FeaError>, rho(), consistent()}`；`DispBeamColumn2D::{with_mass, rho, consistent, area}`；`ForceBeamColumn2D::{with_mass, rho, consistent, area}`。
- `Session::{add_beam3d_with_mass(i, j, a, e, g, jt, iy, iz, vecxz, rho, consistent), add_disp_beam2d_with_mass(i, j, section, rule, pdelta, rho, consistent), add_force_beam2d_with_mass(i, j, section, rule, pdelta, rho, consistent)}`；旧方法 `add_beam3d` / `add_disp_beam2d_with` / `add_force_beam2d` 委托为 `rho = 0, consistent = false`。
- wasm：`ElasticBeamColumn3D` 增 `rho`/`consistent` 字段 + getters；`Model.addBeam3D` 调 `add_beam3d_with_mass`；`Model.addDispBeam2D` / `addForceBeam2D` 末尾增可选参数 `mass?: { rho?, consistent? }`（省略/`null` → 无质量），由 `parse_mass_options` 校验后调 `add_*_with_mass`。

## 3. 质量矩阵公式

### 3.1 `ElasticBeamColumn3D`（局部 dof 序 `[u1,v1,w1,θx1,θy1,θz1, u2,v2,w2,θx2,θy2,θz2]`）

记 `m = rho·A·L`。

- **集中**（`consistent = false`）：每节点平动 dof（`u,v,w` = 0,1,2,6,7,8）各 `m/2`，转动 dof（`θx,θy,θz`）0，其余 0。
- **一致**（`consistent = true`，Euler–Bernoulli，**无转动惯量项**）：
  - 轴向 `[u1, u2]`（dof 0, 6）：`(m/6)·[[2, 1], [1, 2]]`；
  - xy 平面弯曲 `[v1, θz1, v2, θz2]`（dof 1, 5, 7, 11）：`(m/420)·[[156, 22L, 54, −13L], [22L, 4L², 13L, −3L²], [54, 13L, 156, −22L], [−13L, −3L², −22L, 4L²]]`；
  - xz 平面弯曲 `[w1, θy1, w2, θy2]`（dof 2, 4, 8, 10）：同系数但 `w↔θy` 耦合项**反号**（因 `θy = −dw/dx`，与 M2-06 刚度符号约定一致）：
    `(m/420)·[[156, −22L, 54, 13L], [−22L, 4L², −13L, −3L²], [54, −13L, 156, 22L], [13L, −3L², 22L, 4L²]]`；
  - 扭转 `[θx1, θx2]`（dof 3, 9）：全 0（无转动惯量项）。
- 全局：`M_g = Tᵀ M_l T`，`T = diag(R, R, R, R)` 与刚度变换同一套 `transform(r)`。
- **不变量（测试锁定）**：对称；直梁沿 x（`vecxz=[0,0,1]` → 局部 = 全局）逐项等于解析矩阵；刚体平移 `d = e_dir × (节点1,节点2)` → 每节点平动合力 `m/2`（同方向）、总平动质量 `m`；一致质量的转动行由 Hermite 形状函数给出 `θz1 = +mL/12`（y 平移）与 `θy1 = −mL/12`（z 平移）——这是「转动行行和不为 0」的正确物理值（2D EB 一致质量同样如此）。

### 3.2 `DispBeamColumn2D` / `ForceBeamColumn2D`（局部 dof 序 `[u1, v1, θ1, u2, v2, θ2]`）

- `area = section.area()`（`FiberSection2D` = `Σ 纤维 A`；未知 → `None`，此时只允许 `rho = 0`）。`new()` 时从截面原型取一次（各积分点截面由同一原型克隆，面积相同 → 取第一个即可）。
- `m = rho·area·L`；局部 6×6 与 `ElasticBeamColumn2D` **完全相同**：
  - 集中：平动（`u1,v1,u2,v2`）`m/2`，转动（`θ1,θ2`）0；
  - 一致：轴向 `(m/6)·[[2,1],[1,2]]` + 弯曲 `(m/420)·[…]`（同上 2D 公式，无转动惯量项）。
- 全局：`M_g = Tᵀ M_l T`（元素既有 `geometry(ctx)` + `transform_matrix(c,s)`，dof 序与 `ElasticBeamColumn2D` 相同）。
- 实现：`crates/feajs-elements/src/mass2d.rs` 公共工具 `local_mass_2d` / `global_mass_2d` 被 `ElasticBeamColumn2D`、`DispBeamColumn2D`、`ForceBeamColumn2D` 共用。

### 3.3 `ZeroLengthSection`

零长度（几何长度 0）→ **无分布质量**，不接受 `rho`/`consistent` 选项（白名单拒绝 → `badArgs`）。惯性由节点质量（`Node.mass`）及与之相连的相邻单元质量提供；`moment_curvature.js` 类模型如需惯性须显式加节点质量。

## 4. Oracle 探针与 Golden

OpenSees 3.8.0.0 探针（dev-only；`-cMass` 生效性证据已入库为 `oracle/probes/probe_force_beam_cmass.py`，其余一次性探针在 `scratch/probe_m3_07_*.py`）：

| 探针 | 结论 |
|---|---|
| `elasticBeamColumn` 3D `-mass rho_os`（无 `-cMass`） | 集中：每节点平动 `m/2`、转动 0（直梁悬臂首步 `uy = 0.13157894736842116` @ dt=1 与 2×2 闭式逐位一致） |
| `elasticBeamColumn` 3D `-mass rho_os -cMass`（无参 flag） | 一致：与 §3.1 公式逐位一致（`uy = 0.13534593175101794`、`rz = 0.040689645302784225` @ dt=1）；xz 平面反号由 Fz case 锁定 |
| `dispBeamColumn ... -mass rho_os` / `-cMass` | 集中 `uy = 0.02066115702479339`、一致 `uy = 0.020751814620745632`（L=5, ΣA=2, E=1000, ρ_os=0.04）：与 fea.js 一致质量公式一致 |
| `forceBeamColumn ... -mass rho_os` | 集中：同 dispBeamColumn 集中 |
| `forceBeamColumn ... -mass rho_os -cMass` | **OpenSees 3.8 忽略 `-cMass`**（结果与集中相同；仓内可复核：`oracle/.venv/Scripts/python.exe oracle/probes/probe_force_beam_cmass.py` → `dispBeamColumn` `-cMass` 首步 `ux` 0.001785714285714 → 0.001973684210526（`max|diff| = 1.697e-03`），`forceBeamColumn` 两者 `ux = 0.001785714285714`、`max|diff| = 0.000e+00`）→ fea.js 不跟随：`ForceBeamColumn2D` 按统一约定支持一致质量（测试用 EB2D 逐项一致 + 闭式锁定） |
| **`-mass` 语义** | 单位长度质量 `rho_os`（`m_os = rho_os·L`，与截面积无关）→ fea.js `rho`（密度）换算 `rho_os = rho·A`（纤维截面 `A = Σ 纤维 A`）。Golden 统一用 `A=2, rho_os=0.04` ↔ fea.js `rho = 0.02` 锁定换算 |

Golden `tests/golden/L3_element_mass_completion.json`（rtol 1e-9 / atol 1e-12；全部 Constant 序列、单点荷载 `F=1`、`dt=0.05`、10 步、Newmark(0.5, 0.25)、无 Rayleigh、`Linear`、`BandGeneral`；每步记录节点 2 全部 dof 的 `[disp, vel, accel]`）：

| case | 模型 | 首步闭式 / 说明 |
|---|---|---|
| `beam3d_lumped` | 3D 悬臂 (0,0,0)-(5,0,0)，A=2,E=100,G=50,J=1,Iy=2,Iz=3, vecxz=[0,0,1], rho=0.02, Fy=1；集中 | `(v2,θz2)` 块 `M = diag(m/2, 0)`，`K_eff = K_ff + a0·M` |
| `beam3d_consistent` | 同上；一致 | `M_ff = m/420·[[156, −22L], [−22L, 4L²]]` |
| `beam3d_consistent_fz` | 同上；Fz=1；一致 | 锁定 xz 平面 `M_ff = m/420·[[156, +22L], [+22L, 4L²]]`、`K` 耦合项 `+6EIy/L²` |
| `beam3d_consistent_inclined` | (0,0,0)-(3,4,5)、vecxz=[1,2,3]；一致 | 检验 `Tᵀ M_l T` |
| `disp_beam2d_lumped` | 纤维悬臂 (0,0)-(5,0)，2 纤维 y=±1,A=1,E=1000（ΣA=2），Legendre 3，rho=0.02，Fy=1；集中 | `m = rho·ΣA·L = 0.2` |
| `disp_beam2d_consistent` | 同上；一致 | — |
| `force_beam2d_lumped` | 同上但 ForceBeamColumn2D + Lobatto 3；集中 | OpenSees 3.8 无一致（-cMass 被忽略） |

## 5. 测试与实现落点

| 层 | 内容 |
|---|---|
| `crates/feajs-api/tests/l3_element_mass_completion.rs` | 13：`beam3d_mass_matches_golden`（4 case）· `fiber_beam_mass_matches_golden`（3 case）· `beam3d_first_step_closed_forms` · `eb3d_straight_mass_exact_local_formulas` · `eb3d_consistent_rigid_translation_invariants` · `eb3d_inclined_mass_is_t_transpose_local_t_and_translation_invariant` · `eb3d_with_mass_validation_and_clone_preserves` · `fiber_beam_mass_matrix_equals_eb2d_lumped_and_consistent` · `fiber_beam_unknown_area_section_allows_rho_zero_and_rejects_rho_positive` · `fiber_beam_clone_preserves_mass_params` · `session_mass_matrix_fiber_matches_eb2d_lumped_and_consistent` · `elastic_fiber_disp_force_and_eb2d_dynamic_responses_agree` · `session_mass_validation_for_new_elements` |
| 单元 crate 单测 | `fiber_section.rs::area_is_sum_of_fiber_areas`（1）· `beam3d.rs::mass_lumped_consistent_formula_clone_and_validation`（1）· `disp_beam2d.rs::mass_matrix_matches_eb2d_unknown_area_rejected_and_clone_preserves`（1）· `force_beam2d.rs` 同名（1） |
| `tests/js/l3_element_mass_completion.test.ts` | 6：EB3D 4 golden case · 纤维梁 3 golden case · 纤维梁 `massMatrix()` ≡ EB2D · EB3D 选项契约 · Disp/Force 选项契约（`addElement` 校验）· `rho: 0` 等价无质量 |
| Example | `examples/element_mass_3d_fiber.js`（3D 悬臂 / 纤维梁首步表） |

**实现落点**

- `crates/feajs-core/src/traits.rs`：`Section2D::area()`（默认 `None`）；`Element` 文档更新。
- `crates/feajs-materials/src/fiber_section.rs`：`FiberSection2D::area() = Some(Σ fibers.area)`。
- `crates/feajs-elements/src/mass2d.rs`：`local_mass_2d` / `global_mass_2d` 公共工具（`ElasticBeamColumn2D` 改为复用）。
- `crates/feajs-elements/src/beam3d.rs`：`rho/consistent` 字段 + `with_mass` / getters + `has_mass` / `mass_matrix`（局部 12×12 一致/集中 → `Tᵀ M T`）+ `Clone`。
- `crates/feajs-elements/src/disp_beam2d.rs` / `force_beam2d.rs`：`rho/consistent/area` 字段 + `with_mass` / getters + `has_mass` / `mass_matrix` + `Clone`。
- `crates/feajs-api/src/session.rs`：`add_beam3d_with_mass` · `add_disp_beam2d_with_mass` · `add_force_beam2d_with_mass`（旧方法委托 `rho = 0`）。
- `crates/feajs-wasm/src/classes.rs`：`ElasticBeamColumn3D` 增 `rho`/`consistent`（白名单 + `opt_rho`/`opt_bool` + getters）；`addBeam3D` 调 `add_beam3d_with_mass`；`addDispBeam2D`/`addForceBeam2D` 增可选 `mass` 参数 + `parse_mass_options`。
- `packages/fea.js/scripts/build.mjs`：Disp/Force 规格类白名单加 `rho, consistent`；`addElement` 传递 `{ rho, consistent }`；d.ts 三处选项 + EB3D getters。
- oracle：`oracle/cases/L3_element_mass_completion.py` → `tests/golden/L3_element_mass_completion.json`（7 group）。

## 6. 与 OpenSees 的关系 / 不跟随

- `rho` 语义：fea.js = **质量密度**（`m = rho·A·L`；纤维梁 `A = Σ 纤维 A`）；OpenSees `-mass` = **单位长度质量** `rho_os`（`m_os = rho_os·L`）→ 换算 `rho_os = rho·A`（golden 用 `A=2, rho_os=0.04` ↔ `rho=0.02` 锁定）。
- EB3D 集中/一致、Disp 集中/一致、Force 集中：与 OpenSees 3.8 逐位一致（golden 7 case）。
- **不跟随**：OpenSees 3.8 的 `forceBeamColumn -cMass` 被忽略（仍给集中质量；证据：`oracle/probes/probe_force_beam_cmass.py`）；fea.js `ForceBeamColumn2D` 的 `consistent: true` 按统一约定给 Euler–Bernoulli 一致质量（与 `DispBeamColumn2D` / `ElasticBeamColumn2D` 同矩阵，测试逐项比对）。
- `ZeroLengthSection` 两边都无分布质量（OpenSees 该单元本无 `-mass`）。

## 7. 已知边界（诚实）

- 一致质量不含转动惯量项（与 M3-02 / OpenSees `-cMass` 一致）；3D 梁无扭转惯量。
- 纤维梁质量用截面总面积 `Σ 纤维 A`（常数、`new()` 时取一次）；截面随长度演化不影响质量矩阵（质量只与几何/密度有关）。
- 若 `rho·area·L` 溢出为 `inf`：`Session::mass_matrix()` 装配后统一校验 → `nonFinite`（沿用 M3-04 行为）。
- `DispBeamColumn2D` / `ForceBeamColumn2D` 的 JS 规格类本身只做键白名单，数值校验在 `addElement`（wasm）时发生；`ElasticBeamColumn3D` 在构造器即校验。
- 其它 M3 遗留见 `docs/00` §3f / `docs/MILESTONE-M3.md` §10。
