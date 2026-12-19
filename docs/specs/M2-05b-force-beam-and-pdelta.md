# Spec M2-05b · `ForceBeamColumn2D`（力法纤维梁）· `PDelta2D` 几何变换

> 状态：**已实现（2026-12-19）** —— M2-05 第 2 片；clean-room（公开文献公式 + OpenSeesPy 黑盒实测）
> 文献：Spacone, Filippou & Taucer (1996), *Earthquake Eng. Struct. Dyn.* 25:711–725（力法纤维梁状态确定）；
> Neuenhofer & Filippou (1998), *J. Struct. Eng.* 124(6)（几何变换）；OpenSees 文档 *Geometric Transformation*
> （PDelta 说明：基本变形与 Linear 相同，另加剪力对 `±NΔ/L` 与几何刚度 `N/L·[[1,−1],[−1,1]]`）。
> 验收数据：`tests/golden/L2_force_beam.json` · `tests/golden/L2_pdelta.json`（oracle：openseespy 3.8.0，dev-only）

---

## 1. `ForceBeamColumn2D`（柔度法 / 力法）

**构造**：`new ForceBeamColumn2D({ i, j, section, integration?, transform? })`
- `integration` 省略 → **`Lobatto{3}`**（力法惯例；`DispBeamColumn2D` 的缺省是 `Legendre{3}`）
- `transform`：`Linear2D`（默认）或 `PDelta2D`

**基本未知量**：基本力 `Q = [N, M_i, M_j]`；基本变形 `q = [δ, θ_i', θ_j']`（由节点位移经 `Linear2D` 变换，`A`、`T`、`G` 同位移法）。

**截面力插值（平衡，严格满足）**
```
s(ξ) = b(ξ)·Q,   b(ξ) = [[1, 0, 0], [0, −(1−ξ), ξ]]        s = [N_s, M_s]
N_s(ξ) = N,  M_s(ξ) = −(1−ξ)·M_i + ξ·M_j
```
与位移法 `DispBeamColumn2D` 的 `Q = Σ w [N, M(6ξ−4), M(6ξ−2)]` 不同：力法先假定 `Q`，截面力由平衡直接给出。

**截面本构反解**（逐积分点，Newton）：给定 `s* = b(ξ_k)Q`，解 `e = [ε0, κ]` 使 `s(e) = s*`：
```
r = s* − s(e);   e ← e + D⁻¹ r        （D = ∂s/∂e 截面切线；容差 ‖r‖∞ ≤ 1e-10·(1+|s*|)）
```
初值 = 上次求解的 `e_k`。`D` 奇异 → `singular("sectionTangent")`；发散/超 50 次 → `convergence("sectionInverse")`。

**单元状态确定内迭代**（`update()` 内，Newton + Armijo 回溯线搜索）：
```
g(Q)  = q(Q) − q = L·Σ_k w_k b(ξ_k)ᵀ e_k(Q) − q
F(Q)  = dg/dQ = L·Σ_k w_k b(ξ_k)ᵀ f_k b(ξ_k),   f_k = D_k⁻¹
Q ← Q − α·F⁻¹ g      α = 1/2, 1/4, …（首次使 ‖g‖ 满足 ‖g_new‖ ≤ (1−1e−4·α)‖g‖ 或 ≤ tol_g）
收敛：‖g‖₂ ≤ tol_g = 1e−13·(1 + ‖q‖₂)；最多 60 次；否则 convergence("stateDetermination")
初值（预测）：Q₀ = Q_c + K_b,c·(q − q_c)   （上一收敛态的基本力/变形/切线刚度，commit 时保存）
```
> 线搜索是必需的：全钢截面进入强化段后切线刚度大、截面响应在纤维屈服点为分段线性折点，纯 Newton 会跨折点
> 二周期振荡（实测在 ux≈2.4 处卡住 `‖g‖=1.2e−3`）；加预测 + 回溯后每步 1–2 次内迭代收敛。

**收敛后**：`K_b = F⁻¹ = ∂Q/∂q`；`f_global = GᵀQ`；`K_global = GᵀK_bG`（`G = A·T` 同位移法）。
- `basicForce()` = `[N, M_i, M_j]`；`basicDeformation()` = `[δ, θ_i', θ_j']`
- `sectionForce()` = 逐积分点 `[N_s, M_s]`（长度 `2×n_ip`）；`sectionDeformation()` = `[ε0, κ]`
- `commit_state`：截面提交 + 保存 `Q_c, q_c, K_b,c`；`revert_to_last_commit`：截面回滚 + 清缓存（`Q_c` 保留）；`revert_to_start`：全清

**错误**：`i == j` / 积分点数越界 → `badArgs`；`ndm≠2 ∨ ndf≠3` → `badArgs`；零长度 → `badArgs`；缺节点 → `notFound`；
截面切线奇异 → `singular("sectionTangent")`；柔度奇异 → `singular("flexibility")`；内迭代不收敛 → `convergence("stateDetermination")`。

### Golden `L2_force_beam.json`（rtol 1e-6 / atol 1e-9）

柱 (0,0)-(0,100)，底固支；截面 Steel01(60, 29000, 0.01) RectPatch 10×1 [−10,10]²（全钢，避免 OpenSees 力法在混凝土软化段的自身不收敛）；
轴压 −80，侧向 DC ux step 0.05 × 80 步 = 4.0；Newton + NormUnbalance 1e-9 (30 it)。
（OpenSees 力法 + Concrete01+Steel01 的同款混凝土柱在 u≈3.7 处自身不收敛 —— 仅记录，不进 golden。）

| rule | axial uy | step 1 Mi | step 80 ux/rz/Mi | 最大相对差（本实现 vs oracle） |
|---|---|---|---|---|
| Lobatto 5 | −6.896551724137930e−4 | 5742.0 | 4.0 / −0.0470708… / 137673.942516 | ~1e−13 量级（全 80 步 13 字段） |
| Legendre 5 | 同上 | 5742.0 | 4.0 / −0.0475846… / 135613.734439 | ~1e−13 量级 |

（本实现铁路：每步 global Newton 1–2 次迭代（见 examples 输出）；`N ≡ −80`、`Mj ≈ 0` 与 oracle 一致。）

---

## 2. `PDelta2D` 几何变换（M2-05b）

`new PDelta2D()`（`kind = "PDelta2D"`）；可传给 `ElasticBeamColumn2D` / `DispBeamColumn2D` / `ForceBeamColumn2D` 的
`transform`；缺省或 `new Linear2D()` = `Linear2D`。两种变换的**基本系统完全相同**（小位移、平衡在未变形构形上）。

在 `Linear2D` 的基础上追加（`N` = 当前基本轴力（受拉为正）、`L` 杆长、`Δ = h·d = v_j' − v_i'` 局部横向相对位移、
`h = [s, −c, 0, −s, c, 0]`（全局 dof 序 `[u_i, v_i, θ_i, u_j, v_j, θ_j]`））：
```
f_global += (N/L)·Δ·h
K_global += (N/L)·h·hᵀ
```
（与 OpenSees 文档对 PDelta 的说明一致：抗力加剪力对 `±NΔ/L`，切线加 `N/L·[[1,−1],[−1,1]]`（作用在横向自由度上）；
受压 `N<0` → 几何软化，受拉 → 硬化。`h·hᵀ` 在局部即 `[[1,0,−1,0],[…]]` 的 v_i、v_j 块。）

**验证**（`tests/golden/L2_pdelta.json`，rtol 1e-6 / atol 1e-9）：竖柱 (0,0)-(0,100)，底固支；
`elastic`：A=10, E=30000, I=100；`disp`/`force`：Elastic(30000) RectPatch 10×1 [−10,10]² + Lobatto 5；
轴压 −80（Constant，`LoadControl 1.0` → t=1），再 Fx=1（Linear）+ `LoadControl 0.25` × 8（t = 1.25 … 3.0）。
- 解析核对（elastic 柱）：`3EI/L³ = 9`，`N/L = −0.8` → 侧向位移放大 `9/8.2 = 1.097561`（t=3.0：ux 0.333333 → 0.365854；
  oracle `elastic_pdelta` 末步 ux = 0.3658537、rz = −0.0054878、R1z = 329.2682927）✓；`uy` 不变（−2.666667e−2）✓
- 5 个元素/变换组合（elastic/disp/force × linear/pdelta）全 8 步全字段对上 oracle（位移/反力/t）
- `ForceBeamColumn2D` 的 `N` 取收敛后的基本轴力 `Q[0]`；`DispBeamColumn2D` 取 `qf[0]`

**注意（与 OpenSees 一致的近似）**：切线只含 `N/L·h hᵀ`，不含 `∂N/∂d`（几何刚度用当前 `N` 视为常量）→ Newton 为拟 Newton，
golden 的收敛解一致。

---

## 3. JS API 摘要

```js
import { Model, ForceBeamColumn2D, Lobatto, PDelta2D, Linear2D } from "fea.js";

m.addElement(new ForceBeamColumn2D({ i: n1, j: n2, section: sec }));                         // 默认 Lobatto{3}
m.addElement(new ForceBeamColumn2D({ i: n1, j: n2, section: sec, integration: new Lobatto({ points: 5 }) }));
m.addElement(new ForceBeamColumn2D({ i: n1, j: n2, section: sec, transform: new PDelta2D() }));
m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A, E, I, transform: new PDelta2D() })); // M2-05b 起支持
m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: sec, transform: new PDelta2D() }));
```
| 对象 | 说明 |
|---|---|
| `ForceBeamColumn2D` | facade 数据类（`kind="ForceBeamColumn2D"`，`opts`）；`addElement` 校验 `i, j` 为 Node |
| `PDelta2D` | wasm 类（`kind="PDelta2D"`）；`Linear2D` 保持 `kind="Linear2D"` |
| `ElementRef` | `basicForce()`, `basicDeformation()`（3 元）；`sectionForce()`, `sectionDeformation()`（`2×n_ip`） |

`transform` 解析（wasm `parse_pdelta`）：`null/undefined` → 线性；`kind` = `"Linear2D"` → 线性；`"PDelta2D"` → P-Δ；其他 → `badArgs`。
`addDispBeam2D(i, j, section, integration, transform)` 新增第 5 参（facade 透传 `o.transform ?? null`）。

---

## 4. 实现落点

- `crates/feajs-elements/src/force_beam2d.rs`（`ForceBeamColumn2D`：`eval_g` / `solve_section` / 预测 + 线搜索；7 单测）
- `crates/feajs-elements/src/beam2d.rs` · `disp_beam2d.rs`：`pdelta: bool` + `with_pdelta(bool)` + 几何项（`update`/`tangent_stiff`）
- `crates/feajs-elements/src/lib.rs`：导出 `ForceBeamColumn2D`
- `crates/feajs-api/src/session.rs`：`add_beam2d_with(...,pdelta)` · `add_disp_beam2d_with(...,pdelta)` · `add_force_beam2d(i,j,section,rule,pdelta)`（旧 `add_beam2d`/`add_disp_beam2d` 保持 `pdelta=false`）
- `crates/feajs-wasm/src/classes.rs`：`PDelta2D` 类、`parse_pdelta`、`ElasticBeamColumn2D.pdelta`、`addDispBeam2D(…, transform)`、`addForceBeam2D(i,j,section,integration,transform)`
- `packages/fea.js/scripts/build.mjs`：`ForceBeamColumn2D` facade 类、`PDelta2D` 导出、`addElement` 分派、d.ts
- oracle：`oracle/cases/L2_force_beam.py` · `oracle/cases/L2_pdelta.py` → `tests/golden/{L2_force_beam,L2_pdelta}.json`

## 5. 测试与验收

| 层 | 内容 |
|---|---|
| Rust `feajs-elements::force_beam2d` | 7：弹性刚度=EB 闭式 · 悬臂状态闭式+截面插值 · Steel01 截面轴拉+revert · 错误 · PDelta 几何项 · clone 独立 |
| Rust `feajs-api/tests/l2_force_beam.rs` | 3：Lobatto 5 golden（80 步）· Legendre 5 golden · 截面查询/相容/错误 |
| Rust `feajs-api/tests/l2_pdelta.rs` | 7：6 组合 golden（axial + 8 步）+ PDelta 比例解析断言 |
| JS `tests/js/l2_force_beam.test.ts` | 4：Lobatto/Legendre golden · 截面插值+相容+默认 Lobatto3 · PDelta2D 接受+校验 |
| JS `tests/js/l2_pdelta.test.ts` | 7：6 组合 golden + 解析放大比 9/8.2 |
| JS 旧测试更新 | `l2_beam2d.test.ts` / `l2_pushover.test.ts`：`PDelta2D` 不再 `unimplemented`（改为接受） |
| Examples | `examples/force_beam_pushover.js` · `examples/pdelta_column.js` |
| 文档 | 本 spec · `guide/api-elements.md` · `guide/examples.md` · `examples/README.md` · `docs/00` · `README.md` · ADR-0004 |

**Gate**：`cargo fmt --all --check` · `cargo clippy --workspace --all-targets -- -D warnings` · `cargo test --workspace`（**122 passed**）·
`pnpm build:js` · `pnpm test`（**11 files · 62 tests**）· `node examples/*.js`（10 个）全过。
