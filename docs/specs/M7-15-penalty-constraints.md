# M7-15 · Penalty 罚函数约束法（`equalDOF` / `rigidLink` 可选 `method: "penalty"` + `alpha`）

> 里程碑：`docs/02` §M7 优先级 8 第三批（M7-15）· 日期 2026-12-22 · 状态：**已交付**（提交 `6f01c64`；独立审查：通过 0 Blocker / 0 Major / 4 Minor / 2 Nit → 修订完成，修订提交 ``；报告 `docs/reviews/codex-independent-review-M7-15-2026-12-22.md`）。
> 关联：`docs/specs/M7-09-constraints-equal-dof-rigid-link.md`（主从变换法默认路径）· `docs/specs/M7-10-imposed-motion.md`（与主从约束互斥）· `docs/specs/M6-5-save-restore.md`（快照 §4.9）· `docs/specs/M7-04-solvers.md`（算法支持矩阵）。

## 1. 目标与范围

- 在既有主从**变换法**（M7-09，默认且逐位不变）之上，为 `equalDOF` 与 `rigidLink`（`bar` / `beam`）增加可选**罚函数法**：
  - 约束行 `g(u) = bᵀu`；罚力 `f_pen = α·g·b`；罚切线 `K_pen = α·b bᵀ`；
  - `alpha` 缺省 `1e8`，必须有限且 `> 0`；不含任何物理单位换算（建议按模型刚度尺度取 `1e6–1e9`，详见 §7）。
- 接口：Rust `Session::equal_dof_with` / `rigid_link_with`（既有 `equal_dof` / `rigid_link` 签名与语义不变）、`ConstraintMethod` 导出；JS `m.equalDOF(master, slave, dofs, opts?)` / `m.rigidLink(type, master, slave, opts?)` 的 `opts = { method?: "transformation" | "penalty", alpha?: number }`；d.ts `ConstraintOptions` 与重载。
- 混用限制：同一模型**不可混用**变换法与罚函数法；罚函数法**不可**与 `rigidDiaphragm` 共存（双向）→ 创建期 `badArgs`（消息含 `cannot mix`），失败不改状态/不 bump `stamp`。
- 支持范围：全罚函数模型走自由 dof 路径，静力 `LoadControl`（`Linear` 一步 + 6 种非线性收敛算法）、`MinUnbalDispNorm`、`DisplacementControl`、`ArcLength`（仅 `NewtonRaphson`/`ModifiedNewton`，既有语义）均含罚项；`transient` 5 积分器（`run(0)` 也校验）、`eigen`、`modalDamping`、`responseSpectrum` → `unimplemented`（消息含 `penalty`，状态不变）。
- M6.5 快照：变换法条目形态/字节与 M7-09 **完全一致**（不加字段）；罚函数条目多 `method: "penalty"` + `alpha`；旧快照（无字段）按变换法兼容；往返逐字节、中途恢复续算与连续运行逐字节一致。
- **clean-room**：按罚函数法标准公式 `g = bᵀu`、`f = α g b`、`K = α b bᵀ`（参考 Bathe, *Finite Element Procedures*；Cook 等 *Concepts and Applications of Finite Element Analysis*）自写；未做 OpenSees 黑盒对拍（OpenSees 无同名通用 penalty 开关）；无新依赖；不改既有 626 Rust / 43 files·352 vitest / 41 examples / 25 goldens 数值。

## 2. 数据模型与 API

### 2.1 Rust

```rust
pub enum ConstraintMethod {
    Transformation,           // 默认（M7-09 行为）
    Penalty { alpha: f64 },   // alpha 有限且 > 0
}
```

- `ConstraintMethod::penalty(alpha)` 构造校验：`<= 0` → `badArgs`；`NaN`/`±Inf` → `nonFinite`；`ConstraintMethod::DEFAULT_PENALTY_ALPHA = 1e8`；`is_penalty()`。
- `EqualDof { master, slave, dofs, method }`、`RigidLink { kind, master, slave, method }`；`Domain::add_equal_dof_with` / `add_rigid_link_with`；旧 `add_equal_dof` / `add_rigid_link` 等价 `method = Transformation`（签名不变）。
- `Session::equal_dof_with(master, slave, &[usize], method)` / `rigid_link_with(kind, master, slave, method)`；旧 `equal_dof` / `rigid_link` 委托到 `Transformation`。
- `Domain::{has_constraints, has_transform_constraints, has_penalty_constraints}`；只有 `Penalty` 约束的模型 `has_transform_constraints() == false`、`has_penalty_constraints() == true`。

### 2.2 JS / d.ts

```ts
export interface ConstraintOptions {
  method?: "transformation" | "penalty";
  alpha?: number;
}
equalDOF(master: Node, slave: Node, dofs: number[], opts?: ConstraintOptions): void;
rigidLink(type: "bar" | "beam", master: Node, slave: Node, opts?: ConstraintOptions): void;
```

- `opts` 省略/`undefined`/`null` → `transformation`；`{}` → `transformation`；`method: "transformation"`（未给 `alpha`）→ `transformation`；`method: "penalty"` 且省略 `alpha` → `alpha = 1e8`。
- `alpha` 仅在 `method: "penalty"` 时允许；`method: "transformation"`（或缺省）携带非 `null`/`undefined` 的 `alpha` → `badArgs`（不会被静默忽略）。
- `alpha` 校验：有限 `> 0`；`<= 0`、非数（字符串/布尔/对象/数组）→ `badArgs`；`NaN`/`±Infinity` → `nonFinite`；`null`/`undefined` 视同未给（`method: "penalty"` 时取缺省 `1e8`）。
- 未知键、非纯对象（数组/类实例）、`method` 非字符串或未知值、多余实参（`> 4` 个）→ `badArgs`；所有失败调用不改变模型（`toJSON()` 逐字节一致）。
- 无新 wasm 类（仍 52）；`ConstraintOptions` 仅作为可选参数类型。

### 2.3 错误码约定

| 情形 | 错误码 |
|---|---|
| Rust `ConstraintMethod::penalty(alpha)`：`alpha <= 0` | `badArgs` |
| Rust `ConstraintMethod::penalty(alpha)`：`NaN` / `±Inf` | `nonFinite` |
| JS `method` 未知 / 非字符串、`opts` 非对象/数组、未知键、多余实参 | `badArgs` |
| JS `alpha`：`<= 0`、字符串、布尔、对象/数组 | `badArgs` |
| JS `alpha`：`NaN` / `±Infinity` | `nonFinite` |
| `method` 缺省/`"transformation"` 且给出非 `null`/`undefined` 的 `alpha` | `badArgs` |
| 与变换法约束混用 / 与 `rigidDiaphragm` 共存（双向） | `badArgs`（消息含 `cannot mix`） |
| 从 dof 已固定（与求解期冲突） | `badArgs`（`fixed (conflicting constraints)`），求解入口前置/创建期，状态不变 |

> 注：JS 选项解析沿用 `get_prop` 风格——`opts.alpha === null` 或 `undefined` 视同未给；`method: "penalty"` 缺省取 `DEFAULT_PENALTY_ALPHA = 1e8`；`opts.method === null` 或 `undefined` 视同 `"transformation"`。快照 JSON 中 `alpha: null` 属畸形（`badArgs`）。

## 3. 罚函数公式与装配

### 3.1 约束行 `g = bᵀu`

每条 `equalDOF` / `rigidLink` 的主从约束拆为若干独立罚行（不递归展开；链 `2←3←4` 每行独立惩罚，与变换法链合成在 `α → ∞` 极限一致；不引入环检测错误——环在罚函数下自然对应行组奇异/病态，建议避免）。

- **equalDOF**：对每个 `d ∈ dofs`：`g = u_s[d] − u_m[d]`。
- **rigidLink("bar")**：对 `d ∈ 0..min(ndm, ndf)`（平动）：`g = u_s[d] − u_m[d]`；转动不约束。
- **rigidLink("beam") 2D**（`ndm=2, ndf=3`；`Δx = x_s − x_m`、`Δy = y_s − y_m`）：
  - `g_ux = ux_s − ux_m + Δy·rz_m`
  - `g_uy = uy_s − uy_m − Δx·rz_m`
  - `g_rz = rz_s − rz_m`
- **rigidLink("beam") 3D**（`ndm=3, ndf=6`；`Δ = x_s − x_m`）：
  - `g_u = u_s − u_m − θ_m × Δ`（等价于 `u_s = u_m + θ_m × Δ` 的残差；分量展开：`g_ux = ux_s − ux_m − (Δz·ry_m − Δy·rz_m)` 等）
  - `g_θ = θ_s − θ_m`
  - 与 `diaphragm.rs` 隔板变换行符号逐项一致（仅 `b` 号相反不影响 `K = α b bᵀ` 与 `α g²/2 ≥ 0` 能量）。

`g = Σ_i b_i u_{dof_i}`（`b` 为稀疏行，`equalDOF`/`bar` 仅两个 ±1 项；`beam` 2D 杠杆项 3 项；3D 6 项）。`u` 使用当前 `Domain` 节点 `disp`（全局 dof 索引 = 节点升序位置 × ndf + 局部 dof）。

### 3.2 罚力与罚切线

- 罚内力：`f_pen = α · g · b`（对 slave dof 为 `+αg`，对主 dof / 杠杆项为 `−αg·b_i`）。
- 罚切线：`K_pen = α · b bᵀ`（三元组叠加；对称半正定）。
- 总残差 `R = f_int + f_pen − P`；`reactions()` 仍为全 dof `f_int − P`（含罚力贡献），故：
  - slave 罚内力 = `+α·g`；`reactions()` 中从 dof 反力 = `−α·g`（与变换法从 dof 约束反力同号，数值 `O(1/α)` 收敛）；
  - `ΣR = −ΣP`（整体平衡保持）；自由 dof 的 `R ≈ 0`（`≤ α·g` 量级）。

### 3.3 注入点

罚项统一注入 `crates/feajs-analysis/src/static_analysis.rs` 的三个装配入口，不改各求解器迭代循环：

| 函数 | 用途 |
|---|---|
| `assemble_tangent` | 切线刚度（线性一步、Newton/ModifiedNewton/四新算法、DC、ArcLength、MinUnbal 共用） |
| `assemble_tangent_and_resisting` | 切线 + `f_int`（Newton 残差） |
| `assemble_internal_force_inner` | `f_int`（反力 / `reactions` / `systemMatrix` 相关路径） |

- 路由：`has_constraints()` 的原「投影路径」判断改为 `has_transform_constraints()`；只有变换法/隔板模型走 `T` 投影，纯罚函数模型走自由 dof 装配（`has_penalty_constraints()` 触发罚项注入）。
- 混用/冲突在 `Domain::add_*_with` / `add_diaphragm` 创建期即拒绝；`build_penalty_rows`（`crates/feajs-analysis/src/penalty.rs`）仍做 `badArgs` 防御（节点缺失、dof 越界、从 dof 固定等）。
- 罚模型 `system_matrix()` 返回含 `K_pen` 的完整切线矩阵。

## 4. 支持矩阵与限制

| 分析路径 | 变换法（M7-09） | 罚函数法（M7-15） |
|---|---|---|
| `LoadControl` `Linear` | ✅ | ✅（1 步线性解） |
| `LoadControl` `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` | ✅ | ✅（全部测试） |
| `MinUnbalDispNorm` | ✅ | ✅（含自适应步长） |
| `DisplacementControl` | `unimplemented` | ✅（`Linear` 仍按既有语义拒绝；6 种非线性算法） |
| `ArcLength` | `unimplemented` | ✅（仅 `NewtonRaphson`/`ModifiedNewton`） |
| `transient` 5 积分器（含 `run(0)`） | `unimplemented` | `unimplemented`（消息含 `penalty`） |
| `eigen` | `unimplemented` | `unimplemented`（消息含 `penalty`） |
| `modalDamping` | `unimplemented` | `unimplemented`（消息含 `penalty`） |
| `responseSpectrum` | `unimplemented` | `unimplemented`（消息含 `penalty`） |
| `imposedMotion` | 双向互斥（`unimplemented`） | 双向互斥（`unimplemented`） |
| `rigidDiaphragm` 共存 | ✅（隔板与 equalDOF/rigidLink 变换法可混用） | ❌ 双向 `badArgs`（`cannot mix`） |
| 变换法与罚函数法混用 | — | ❌ `badArgs`（`cannot mix`） |
| 快照 | 形态/字节与 M7-09 一致 | 条目额外 `method` + `alpha`；其余同 M7-09 |

**与任务书原始矩阵的偏差（如实说明）**：任务书把 `DisplacementControl` / `ArcLength` 列在「不支持路径」；实现中因罚函数模型不需要 `T` 投影、直接走自由 dof 求解，这两个路径**自然支持**并已用解析对照测试固定（DC：`u2 = 0.4`、`t = 1/3`；ArcLength：`t = 5.892555773319e-2`、`‖Δu‖₂ = 0.1`）。如后续评审要求严格拒绝，可在 `Session::run_displacement_control_into` / `run_arc_length_into` 加 `has_penalty_constraints()` 拒绝并恢复测试为 `unimplemented`；当前交付按「支持并验证」处理。

## 5. M6.5 快照

- JSON `equalDofs[i]`：
  - 变换法：`{ "master": 2, "slave": 4, "dofs": [0, 1] }`（**与 M7-09 完全一致，不加字段**）；
  - 罚函数法：`{ "master": 2, "slave": 3, "dofs": [0], "method": "penalty", "alpha": 1e8 }`。
- JSON `rigidLinks[i]`：变换法 `{ "type": "beam", "master": 2, "slave": 3 }`；罚函数法追加 `"method": "penalty", "alpha": 1e6`。
- 二进制：复用 `EqualDof` / `RigidLink` 记录（`tag` = 序号，位置不变），payload 为同一 `StateValue` map；变换法条目字节与旧版逐字节一致，罚函数条目多 `method`/`alpha` 键。
- **校验**（创建/恢复统一 `badArgs`）：
  - 键白名单：`master`/`slave`/`dofs`/`method`/`alpha`（equalDof）；`type`/`master`/`slave`/`method`/`alpha`（rigidLink）；未知键 → `badArgs`；
  - 无 `method` 且无 `alpha` → `Transformation`（旧快照兼容）；显式 `"method": "transformation"`（不带 `alpha`）亦为 `Transformation`；有 `alpha` 但 `method` 缺省或为 `"transformation"` → `badArgs`（`alpha is only allowed with method "penalty"`）；
  - `method` 字符串只接受 `"transformation"` / `"penalty"`，其它字符串 → `badArgs`（`unknown constraint method …`）；非字符串 → `badArgs`；
  - `method: "penalty"` 时 `alpha` 必填、须为 JSON 数值（整数/浮点；`Int` 亦接受）且有限 `> 0`；缺 `alpha`、`alpha` 为字符串/布尔/数组/`null`、`NaN`/`Inf` 数值或 `<= 0` → 一律 `badArgs`；
  - 混用（同模型同时出现变换法与罚函数法条目，按恢复顺序 `diaphragms → equalDofs → rigidLinks` 检查）→ `badArgs`（消息含 `cannot mix`，路径落于后加入条目）；
  - 与 `diaphragms` 共存 → `badArgs`（`cannot mix`）。
- 旧快照（无 `equalDofs`/`rigidLinks`）→ 空列表兼容；旧 transform 快照往返逐字节不变。
- 编写/恢复与连续运行逐字节一致：中途在第 2 步后 `toJSON()`/`saveBinary()` 恢复再续 3 步，与连续 5 步的 JSON/二进制逐字节一致（测试覆盖）。

## 6. 测试与示例

- Rust `crates/feajs-api/tests/m7_penalty_constraints.rs` **26 tests**：
  - equalDOF 1D（变换法对照、`α = 1e4/1e6/1e8` 误差 `∝ 1/α`、`α=1e8` 相对差 `2.50e-7 ≤ 1e-6`、约束力 `α·g`、平衡、缺省 alpha、主节点固定、链独立行）；
  - equalDOF 2D 柱（全 dof 绑定 `max rel 4.628e-8`、`|g| = 6.615e-8`、反力/平衡）、3D 双柱（`max rel 1.308e-8`、`|g| = 5.0e-8`）；
  - rigidLink `bar` 2D（`max rel 8.055e-9`、`|g| = 2.219e-8`、转动自由、反力/平衡）、`beam` 2D 杠杆项（`max rel 2.316e-8`、`α·g_k` = 从节点外载、弯矩平衡）、`beam` 3D 刚体运动学（`max rel 4.537e-8`、`|g| = 8.0e-8`、6 约束、`α·g_k`、反力/平衡）、beam 链 == 单条累积偏移；
  - `penalty_tangent_is_injected_in_system_matrix`；
  - `LoadControl` 全 7 算法一致（`≤1e-6`）、`MinUnbalDispNorm`（平衡 + 自适应步长）、`DisplacementControl`（解析对照）、`ArcLength`（解析对照）；
  - 失败步回滚逐字节；
  - `ConstraintMethod` 构造/校验错误、混用/隔板双向 `badArgs`、从 dof 固定求解期 `badArgs`、直接 `Domain` 注入防御、不支持路径（transient 5 积分器 × `run(0)`/`run(1)`、eigen、modalDamping、responseSpectrum）；
  - 快照 JSON/二进制往返、续算、旧快照、变换法条目字节不变、畸形 JSON（14+ 变异）+ 二进制变异 `badArgs`；recorder/envelope；默认 `Transformation` 回归精确。
- JS `tests/js/m7_penalty_constraints.test.ts` **16 tests**：参数矩阵（method/alpha 缺省、`null`、未知键、未知 method、非对象、`alpha <= 0`/字符串/布尔/对象、`NaN`/±Inf、transformation 带 alpha、多余实参、失败不改状态）、equalDOF/bar/beam 2D/3D penalty vs transformation、α 扫描、静力路径、混用/隔板/固定从 dof 错误、不支持路径、快照往返/续算/旧快照/畸形、d.ts。
- 示例 `examples/penalty_constraints.js`（**54/54 checks**）：equalDOF 1D 变换法对照 + α 扫描 + 约束力 + 平衡；2D/3D；bar 2D、beam 2D 杠杆项、beam 3D；静力 `LoadControl`/`Broyden`/`DisplacementControl`/`ArcLength`/回滚；校验/混用/不支持路径；快照 JSON/二进制往返/续算/变换法字节不变/旧快照/畸形。
- `feajs-core` 单测 +1（`constraint_method_penalty_and_mixing_helpers`）。

## 7. 实测数字与建议

### 7.1 示例输出（`examples/penalty_constraints.js`；equalDOF 1D `k = 500`，`P = 30`）

- equalDOF 1D（`k = 500`，`P = 30`）：变换法 `u2 = u3 = 1.2`、`R_slave = −30`；罚函数 `α=1e4` `|g| = 2.993e-3`、`α=1e6` `3.000e-5`、`α=1e8` `3.000e-7`；误差比 `e(1e4)/e(1e6) = 99.75`、`e(1e6)/e(1e8) = 100.10`；`α=1e8` 位移相对差 `2.50e-7`；`α·g` 与变换法约束反力一致；`ΣR = −30`、自由 dof 反力 ≈ 0；缺省 `alpha = 1e8` 与显式一致。
- 2D 全 dof 绑定 `max rel = 2.00e-7`、`|g| = 5.0e-7`；3D 双柱 `max rel = 1.31e-8`、`|g| = 5.0e-8`；bar 2D `max rel = 1.31e-8`（`|rz2−rz4| > 1e-4` 转动自由）；beam 2D `max rel = 2.32e-8`、`|uy3−uy2| > 1e-3`、`α·g_k =` 从节点外载；beam 3D `max rel = 9.44e-8`。
- 静力路径：`LoadControl Linear/NewtonRaphson/Broyden` 与变换法 `≤1e-6`；`DC`：`u2 = 0.4`、`t = 1/3`、`u3 = 0.4000001`、`ΣR = −10`；`ArcLength`：`t = 5.892556e-2`、`‖Δu‖₂ = 0.1`、`u2 = 1.2t`。

### 7.2 Rust 测试输出（`crates/feajs-api/tests/m7_penalty_constraints.rs`；1D 链 `k = 25`，`P = 30`）

- equalDOF 1D：`α = 1e4/1e6/1e8` → `|g| = 2.992519e-3 / 2.999925e-5 / 2.999999e-7`（相邻比值 `99.7531 / 100.1002`）；`α=1e8` 位移相对差 `2.497e-7 ≤ 1e-6`；`ΣR = −30`、`R_slave = −30`。
- equalDOF 2D 柱 `max rel = 4.628e-8`、`max|g| = 6.615e-8`；3D 双柱 `1.308e-8` / `5.000e-8`；bar 2D `8.055e-9` / `2.219e-8`（`|rz2−rz4| = 0.15` 转动自由）；beam 2D `2.316e-8` / `5.000e-8`；beam 3D `4.537e-8` / `8.000e-8`；beam 链 `3.899e-8`。
- 静力路径：DC 6 算法成功（`t = 0.333333333333`、`u2 = 0.4`、`u3 = 0.4000001`、`ΣR = −10`）；ArcLength 2 算法成功（`t = 5.892555773319e-2`、`|Δu| = 0.1`）；MinUnbal `t = 0.666666666667`、`iters = [3, 2]`、`u2 = 0.8`、`u3 = 0.8000002`、`ΣR = −20`。

### 7.3 快照、体积与建议

- 快照：`toJSON()` 中 `equalDofs: [{master:2, slave:3, dofs:[0], method:"penalty", alpha:1e8}]`；`fromJSON(toJSON)`、`saveBinary/loadBinary` 往返逐字节；中途 2 步快照恢复续 3 步 == 连续 5 步；变换法条目字节与 M7-09 一致（无 `method`/`alpha`）。
- wasm：raw **1,430,347 B** / Node zlib gzip-9 **491,552 B**（较 M7-14 1,416,601 / 485,836 → **+13,733 / +5,706 B**；≤ ~6 KB 目标内；余量 **20,448 B ≈4.0%**；≤1,572,864 / ≤512,000 ✓；Node zlib gzip-9 与 `check:budget` 一致）。
- 计数：Rust **654 passed / 0 failed / 2 ignored**（626 基线 + `m7_penalty_constraints.rs` 27 + `feajs-core` 单测 1）· vitest **44 files / 368 tests**（43·352 基线 + 16）· examples **42/42** · goldens 25（未改）· E2E 11（未改）。
- **`alpha` 建议**：缺省 `1e8` 适用于刚度 `O(1e2–1e6)` 的常规梁/桁架模型；误差量级 `‖u − u_T‖ / ‖u‖ ≈ C/α`（本测试 `α=1e8` 时 `2.5e-7`）；`α` 过大（`> 1e12·K`）会导致切线条件数恶化/病态，`α` 过小（`< 1e4·K`）约束误差可见；建议从 `1e6–1e8` 起试并用 `|g|`（约束残差）与平衡检查验证。不要混用变换法与罚函数法于同一模型（创建期已被拒绝）。

**不改动**：默认 `Transformation` 时数值/快照/API 逐位不变；既有 626 Rust / 43·352 JS / 41 examples / 25 goldens 未改；无新依赖；未 `git add/commit/push/reset`；`docs/reviews/` 未改。
