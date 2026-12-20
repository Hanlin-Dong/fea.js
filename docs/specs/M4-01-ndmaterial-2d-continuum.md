# M4-01 · `NDMaterial` + `ElasticIsotropic` + 2D 连续体（`FourNodeQuad` / `Tri31`）+ `eleLoad`（2D）+ `stress()/strain()` + Example 6.1

> 状态：**实现完成（2026-12-20）** —— M4 连续体第 1 片（`docs/00-开发路径.md` §3g）。
> 依赖：M1–M3（`Element` trait、静力装配、`PlainPattern` / 时间序列 / `loadConst` / `setTime`、wasm/facade）。
> 公式出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*, 4th ed.
> (2002) §5/§6/§11；Bathe, *Finite Element Procedures* (1996) §4.3/§5；Timoshenko & Goodier,
> *Theory of Elasticity*, 3rd ed. (1970) §3。
> 验证：`tests/golden/L4_continuum_2d.json`（oracle openseespy 3.8.0，dev-only；9 case）。

---

## 1. 目标 / 非目标

**目标**

- `feajs-core::NDMaterial` trait：`type_name` · `dim()`（3 / 6）· `set_trial_strain(&[f64])` · `strain()` ·
  `stress()` · `tangent()`（`dim×dim` 行主序）· `commit_state` · `revert_to_last_commit` · `revert_to_start` ·
  `clone_for_form(StressForm)` · `clone_box`；`StressForm = PlaneStress | PlaneStrain | ThreeD`。
- `feajs-materials::ElasticIsotropic`（JS `new ElasticIsotropic({ E, nu })`）：3D 母本；`clone_for_form`
  生成平面应力 / 平面应变（3×3）/ 三维（6×6）切线矩阵。
- 2D 连续体单元 `FourNodeQuad`（4 节点等参，2×2 Gauss）与 `Tri31`（3 节点常应变三角形）：
  平面应力 / 平面应变、厚度、`stress()/strain()`、`eleLoad`（体荷载 / 边荷载）等价节点荷载。
- `PlainPattern.eleLoad(elRef, opts)`（wasm `PlainPattern.eleLoad`）：`bodyForce` / `surfaceLoad`；
  等价节点荷载参与全部既有荷载语义（`load_factor · series.factor_at(t)`、`loadConst` 冻结、`setTime`、
  `loadAndRate` / `load_p_into` / `DisplacementControl`）。
- `ElementRef.stress()/strain()`；`Model.addFourNodeQuad` / `addTri31` → facade `addElement(spec)` 分派。
- Example 6.1（2D 实体简支梁，8×2 四边形，PlaneStrain）与 oracle 对拍；常应变 patch test ≤ 1e-12。
- 文档（`docs/guide` + `site/guide`）、示例、spec、golden、Rust/JS 测试齐备。

**非目标**

- 不做 3D 实体（`Brick`/`SSPbrick`）、`SSPquad`、壳（M4-02/M4-03）。
- 不实现 OpenSees `quad`/`tri31` 构造参数 `pressure` / `rho` / `b1,b2`：面力/体荷载统一走 `eleLoad`；
  单元质量（`rho`）留待后续切片（`Element::has_mass` 默认 `false`）。
- 不做 Nonlinear NDMaterial（仅线弹性 `ElasticIsotropic`） / 初始应力 / 大变形。
- `Tri31` 只做 3 节点（OpenSees `tri31` 也只接受 3 节点；6 节点 `Tri6` 等不在本片）。
- 不做 `el.load(opts)` 语法糖（仅提供 `pattern.eleLoad(elRef, opts)`；糖留待后续，M4-01 审查 nit）。
- 不做连续体单元质量（`rho`）与几何/材料非线性；不做 `rigidDiaphragm`（M4-03）。

## 2. API

```js
import { Model, ElasticIsotropic, FourNodeQuad, Tri31, ConstantSeries } from "fea.js";

const mat = new ElasticIsotropic({ E: 1000, nu: 0.25 });   // 3D 母本；可复用规格对象

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
const n3 = m.addNode(3, 1, 1), n4 = m.addNode(4, 0, 1);

const q = m.addElement(new FourNodeQuad({
  nodes: [n1, n2, n3, n4],    // 4 个 Node 句柄（逆时针 CCW）
  material: mat,
  thickness: 1,               // 可选，缺省 1，> 0
  type: "PlaneStress",        // 可选，缺省 "PlaneStress"；或 "PlaneStrain"
}));
const t = m.addElement(new Tri31({
  nodes: [n1, n2, n3],        // 3 个 Node 句柄（CCW）
  material: mat,
  thickness: 2,
  type: "PlaneStrain",
}));

const p = m.plainPattern(new ConstantSeries());
p.nodalLoad(n3, { fx: 1 });
p.eleLoad(q, { type: "bodyForce", values: [0, -1] });              // 单位体积力
p.eleLoad(q, { type: "surfaceLoad", edge: 2, values: [0, -2] });   // 1-based 边号；全局面力（乘厚度）

const a = m.analysis("static");
a.run(1);
q.stress();   // Float64Array(12)：4 GP × [σ11, σ22, τ12]（GP 序 (−,−),(+,−),(+,+),(−,+)）
q.strain();   // Float64Array(12)：4 GP × [ε11, ε22, γ12]（工程剪应变）
t.stress();   // Float64Array(3)：[σ11, σ22, τ12]
t.strain();   // Float64Array(3)：[ε11, ε22, γ12]
```

| 入口 | 说明 |
|---|---|
| `new ElasticIsotropic({ E, nu })` | `E > 0`、`-1 < nu < 0.5`；NaN/Inf → `nonFinite`；越界 → `badArgs`；未知键 → `badArgs`；getters `E`、`nu`、`kind = "ElasticIsotropic"` |
| `new FourNodeQuad({ nodes, material, thickness?, type? })` | `nodes`：长度 4 的 `Node` 句柄数组（逐项校验；拒裸对象/错类型）；`material`：`ElasticIsotropic`（按 `kind` 判别）；`thickness` 缺省 1、有限 `> 0`（NaN/Inf → `nonFinite`，`≤ 0` → `badArgs`）；`type` 缺省 `"PlaneStress"`，仅 `"PlaneStress"`/`"PlaneStrain"`；未知键 → `badArgs`；getters `thickness`、`kind` |
| `new Tri31({ nodes, material, thickness?, type? })` | 同上；`nodes` 长度 3；getters `thickness`、`kind` |
| `addElement(spec)` | 分派到 wasm `addFourNodeQuad` / `addTri31`；模型须 `ndm = 2, ndf ≥ 2`（否则 `badArgs`）；节点不存在 → `notFound`；节点 tag 重复 / 顺时针 / 退化（`detJ ≤ 0` 或 `2A ≤ 0`）→ `badArgs` |
| `p.eleLoad(elRef, { type: "bodyForce", values: [bx, by] })` | `values` 长度 = ndm（2D = 2）、有限（NaN/Inf → `nonFinite`）；`elRef` 须为 `ElementRef` 句柄；不支持的单元 → `unimplemented` |
| `p.eleLoad(elRef, { type: "surfaceLoad", edge, values: [tx, ty] })` | `edge` 为 1-based 整数（quad 1..4、tri31 1..3；越界 → `badArgs`）；`values` 为全局坐标面力（单位面积力，2D 乘厚度）；`face` 在 2D → `badArgs`；未知键 / 缺 `type`/`values`/`edge` / `bodyForce` 带 `edge` → `badArgs` |
| `el.stress()` / `el.strain()` | 连续体各 GP 展平（quad 12、tri31 3）；非连续体（Truss/梁/…）→ `unimplemented`；`notFound` 同其它查询 |
| `el.force()` | 连续体：全局节点力 `K_e d`（quad 8 元、tri31 6 元，长度 `n_nodes·ndf`） |

Rust 面：

- `feajs-core::traits`：`StressForm`、`NDMaterial`；`Element` 新增默认 `None`：
  `stress() -> Option<Vec<f64>>`、`strain() -> Option<Vec<f64>>`；默认 `unimplemented`：
  `body_force_load(&self, ctx: &ElemCtx, values: &[f64]) -> Result<Vec<f64>, FeaError>`、
  `surface_load(&self, ctx: &ElemCtx, edge: usize, values: &[f64]) -> Result<Vec<f64>, FeaError>`。
- `feajs-materials::ElasticIsotropic::{new(e, nu), with_form(e, nu, form), e(), nu(), form()}`。
- `feajs-elements::{FourNodeQuad, Tri31}`（构造 `new(tag, nodes, thickness, form, material, ndm, ndf)`，
  `check_quad_geometry` / `check_tri_geometry` 供 Session 提前校验）。
- `feajs-api::Session`：
  `add_four_node_quad(nodes: [Tag;4], thickness, form, material: Box<dyn NDMaterial>)`、
  `add_tri31(nodes: [Tag;3], thickness, form, material)`、
  `ele_load(pattern: usize, element: Tag, load: EleLoad)`（`EleLoad::BodyForce { values }` /
  `EleLoad::SurfaceLoad { edge, values }`）、`element_stress(tag)`、`element_strain(tag)`；
  `feajs-api` 重导出 `NDMaterial`、`StressForm`、`FourNodeQuad`、`Tri31`、`EleLoad`。
- wasm：类 `ElasticIsotropic`、`FourNodeQuad`、`Tri31`（构造选项白名单）；`Model.addFourNodeQuad` /
  `Model.addTri31`；`PlainPattern.eleLoad(el, opts)`；`ElementRef.stress()` / `strain()`。
- facade `packages/fea.js/scripts/build.mjs`：导出新类、`addElement` switch 分派、d.ts 声明。

## 3. 公式

### 3.1 材料（`ElasticIsotropic`）

应变/应力顺序：平面 `[ε11, ε22, γ12]` / `[σ11, σ22, τ12]`；三维 `[ε11, ε22, ε33, γ12, γ23, γ31]` /
`[σ11, σ22, σ33, τ12, τ23, τ31]`，**工程剪应变** `γ = 2ε`、`τ = G·γ`，`G = E/(2(1+ν))`。

- 平面应力 `PlaneStress`（`dim = 3`，`c = E/(1−ν²)`）：
  `D = c·[[1, ν, 0], [ν, 1, 0], [0, 0, (1−ν)/2]]`；
- 平面应变 `PlaneStrain`（`dim = 3`，`c = E/((1+ν)(1−2ν))`）：
  `D = [[c(1−ν), cν, 0], [cν, c(1−ν), 0], [0, 0, G]]`（`ε33 = 0`，`σ33 = ν(σ11+σ22)`）；
- 三维 `ThreeD`（`dim = 6`，`λ = Eν/((1+ν)(1−2ν))`、`μ = G`）：
  `D = [[λ+2μ, λ, λ, 0,0,0], [λ, λ+2μ, λ, 0,0,0], [λ, λ, λ+2μ, 0,0,0], 0₃, diag(μ,μ,μ)]`。

`ElasticIsotropic::new` 为 3D 母本（`form = ThreeD`、`dim = 6`）；单元构造时调用
`material.clone_for_form(PlaneStress|PlaneStrain)` 生成 3 分量材料，再按 GP 数 `clone_box` 克隆
（quad 4 份、tri31 1 份，每 GP 独立状态）。

### 3.2 `FourNodeQuad`（2D 等参，2×2 Gauss）

自然坐标 `ξ,η ∈ [−1,1]`，节点 CCW 1–4：
`N₁ = ¼(1−ξ)(1−η)`、`N₂ = ¼(1+ξ)(1−η)`、`N₃ = ¼(1+ξ)(1+η)`、`N₄ = ¼(1−ξ)(1+η)`。
`J = [[∂x/∂ξ, ∂y/∂ξ],[∂x/∂η, ∂y/∂η]]`（=`[[Σ dN/dξ x_i, Σ dN/dξ y_i],[Σ dN/dη x_i, Σ dN/dη y_i]]`）；
`detJ = J₀₀J₁₁ − J₀₁J₁₀ > 0`（全部 GP；否则 `badArgs`）；`[dN/dx; dN/dy] = J⁻¹ [dN/dξ; dN/dη]`。

`B`（3 × ndof；节点 a 的两平动列 `a·ndf`, `a·ndf+1`）：
```
B[0, a·ndf]     = dN_a/dx        B[1, a·ndf+1]   = dN_a/dy
B[2, a·ndf]     = dN_a/dy        B[2, a·ndf+1]   = dN_a/dx
```
GP 顺序（与 OpenSees `quad` 一致）：`(−1/√3, −1/√3)`、`(+1/√3, −1/√3)`、`(+1/√3, +1/√3)`、
`(−1/√3, +1/√3)`；权重 `w = 1`。`u_e` 只取每节点前 2 个平动 dof（`ndf > 2` 时其余 dof 刚度为 0）。

```
ε_gp = B_gp u_e
K    = t Σ_gp detJ_gp B_gpᵀ D_gp B_gp       （D_gp = material[gp].tangent()）
f_int = t Σ_gp detJ_gp B_gpᵀ σ_gp
```

`stress()`/`strain()` 返回 12 元：`[σ11, σ22, τ12]` / `[ε11, ε22, γ12]` 按 GP 顺序展平。

### 3.3 `Tri31`（3 节点常应变三角形）

`2A = (x₂−x₁)(y₃−y₁) − (x₃−x₁)(y₂−y₁) > 0`（CCW；否则 `badArgs`），`A = 2A/2`：
```
b = [(y₂−y₃), (y₃−y₁), (y₁−y₂)] / (2A)      ∂N_i/∂x
c = [(x₃−x₂), (x₁−x₃), (x₂−x₁)] / (2A)      ∂N_i/∂y
```
`B`（3 × ndof）：节点 a 列 `a·ndf`：`[b_a, 0, c_a]ᵀ`；列 `a·ndf+1`：`[0, c_a, b_a]ᵀ`。
单点常数应变/应力：`ε = B u_e`、`K = t·A·BᵀDB`、`f_int = t·A·Bᵀσ`；`stress()`/`strain()` 3 元。

### 3.4 `eleLoad` 等价节点荷载

`PlainPattern.eleLoad` 在调用时由单元换算成 `num_dof` 向量并追加为该 Plain 模式下的 `NodalLoad` 条目
（每个单元节点一条，`values` 长度 ndf，前 ndm 个平动分量），因此与 `nodal_load` 同路：
`P(t) = Σ_patterns load_factor · series.factor_at(t) · (p_nodal + p_eleLoad)`；
`loadConst` 冻结 / `setTime` / `loadAndRate` / `load_p_into` / `DisplacementControl` 全部自动一致。

- **体荷载** `bodyForce values = b`（单位体积力，全局坐标）：
  - `FourNodeQuad`：`f_a = t Σ_gp detJ_gp N_a(ξ_gp,η_gp) · b`（2×2 Gauss；矩形精确为每节点 `t·A/4·b`）；
  - `Tri31`：`f_a = t·(A/3)·b`（`∫ N_a dA = A/3`）。
- **边荷载** `surfaceLoad edge = k, values = t̄`（全局面力；2D 乘厚度）：
  - 边号 1-based：局部节点 `k → k+1`（循环；quad：1=1-2、2=2-3、3=3-4、4=4-1；tri31：1=1-2、2=2-3、3=3-1）；
  - 直边 `L` 上线性形函数：`f_a = f_b = t·(L/2)·t̄`（仅边两端节点，其余 0）。
- 支持叠加（同模式多次 `eleLoad` / 与 `nodalLoad` 混合）；不支持的单元 → `unimplemented`；
  `edge` 越界 / 值长度 ≠ ndm → `badArgs`；非有限值 → `nonFinite`；
  `bodyForce` 带 `edge`/`face`、`surfaceLoad` 带 `face`（2D）→ `badArgs`。

### 3.5 状态与回滚

- 单元 `update()` 计算各 GP 应变 → `material.set_trial_strain` → 缓存 `stress` / `strain` / `f_int`；
  `tangent_stiff` 用当前 `material.tangent()`；`resisting_force` 写缓存（与 Truss/梁一致）。
- `commit_state`：提交各 GP 材料 + 保存 `c_stress` / `c_strain` / `c_resisting` 快照；
  `revert_to_last_commit` 恢复材料与查询快照；`revert_to_start` 清零（`ElasticIsotropic` 自身同样
  维护 trial / committed / start 三态）；`Analysis.run` 失败时 `Domain::revert_to_last_commit` 统一回滚。
- `Clone`：材料逐份 `clone_box`（状态独立）；规格对象（`ElasticIsotropic` / 节点数组）可复用。

## 4. Oracle 探针与 Golden

OpenSees 3.8.0.0 探针（dev-only；可复现探针已入库 `oracle/probes/probe_quad_tri_semantics.py`——
`oracle/.venv/Scripts/python.exe oracle/probes/probe_quad_tri_semantics.py`；一次性探针在 `scratch/probe_m4_01*.py` / `ref_quad_*.py`）：

| 探针 | 结论 |
|---|---|
| `quad` 常应变 / 2×2 Gauss | GP 顺序 `(−,−),(+,−),(+,+),(−,+)`；`eleResponse('stress')` 12 元 `[σ11,σ22,τ12]`、`strain` 12 元 `[ε11,ε22,γ12]`（工程剪应变，符号与 `B` 一致） |
| `quad` 节点顺序 | CCW（1-2-3-4）正常；顺时针（`detJ<0`）OpenSees 给出巨大/发散位移 → fea.js 构造/添加时 `badArgs` |
| `quad` 构造参数 `b1,b2` | 体荷载有效；等价节点荷载 = `∫ Nᵀ b t dV`（含厚度；方形 `t=1,b=(1,0)` 每节点 `0.25`；`t=2,b=(1,0.5)` 每节点 `(0.5,0.25)`；`probe_quad_tri_semantics.py`：`t=2,b=(1,0)` 与每节点 `(0.5,0)` 节点荷载 `max|du|=1.084e−19`） |
| `quad` 构造参数 `pressure` | 施加在**全部四条边**、向外、**不乘厚度**（方形 `t=1,p=1` 等价节点力 `p·L/2` = 0.5/节点/分量；`t=2` 结果相同：`u(t=2)=0.5·u(t=1)`、与对角节点荷载 `±0.5` `max|du|=0`）→ 与 fea.js 的逐边 `surfaceLoad`（乘厚度、指定边）语义不同；golden 不用 `pressure` |
| `quad` `eleLoad -bodyForce` 命令行 | 对 `quad` 实测无效（返回 0 位移）→ oracle 仅用构造参数或等价节点荷载 |
| `tri31` | 只接受 3 节点；`stress` 3 元 `[σ11,σ22,τ12]`；`strain` 在 OpenSees 3.8 返回空（fea.js 仍实现并由解析/补丁测试锁定）；`forces` 6 元；`b1,b2` body force 与 `pressure` 同 quad 语义（`probe_quad_tri_semantics.py`：体荷载 vs 每节点 `t·A/3·b` 节点荷载 `max|du|=1.735e−18`，`stress len=3, strain len=0`） |
| 单元荷载与 `forces` | OpenSees 把单元荷载计入单元抗力（`eleResponse('forces') = K u − P_elem`）；fea.js 将 `eleLoad` 换算为 Plain 节点荷载（`el.force() = K u`）→ 体/面荷载 case 只对拍位移/反力/应力/应变，纯节点/等价节点荷载 case 才对拍 `forces` |

Golden `tests/golden/L4_continuum_2d.json`（rtol 1e-9 / atol 1e-12；每 case 自带 `nodes` / `elements` /
`fix` / `nodal_loads` / `ele_loads` / `E` / `nu` / `type` / `thickness` 元数据，测试可直接重建）：

| case | 模型 | 对拍字段 |
|---|---|---|
| `example6_1` | **Example 6.1** 2D 实体简支梁：40×10，8×2 四边形（27 节点 / 16 单元），`PlaneStrain`，`E=1000, nu=0.25, t=1`；节点 1 固定、节点 9（右下）竖向约束；节点 5（底中）与 23（顶中）各 `fy=−1`（ConstantSeries，单静力步） | `u`（27×2）· `reactions`（27×2）· `stress`（16×12）· `strain`（16×12） |
| `quad_body_plane_stress` | 2×2 四边形 `[0,2]×[0,1]`，`PlaneStress`，`E=1500, nu=0.25, t=1.5`，每单元 `bodyForce (1,−0.5)` | `u`（9×2）· `reactions` · `stress` · `strain`（4 单元 ×12） |
| `quad_body_distorted` | 单畸变四边形 `[(0,0),(2,0),(1.5,1),(0.2,0.8)]`，`PlaneStress`，`E=1000, nu=0.3, t=1`，`bodyForce (1,0.5)` | `u`（4×2）· `reactions` · `stress` · `strain` |
| `quad_edge_load` | 同上畸变四边形，`t=1.2`，`edge 2`（节点 2→3）`surfaceLoad [1,−0.5]` | `u` · `reactions` · `stress` · `strain`（不含 `forces`，见 §6 #2） |
| `quad_edge_load_wrap` | 单位正方形，`t=2`，`edge 4`（节点 4→1，环绕）`surfaceLoad [0.3,−0.8]` | 同上（不含 `forces`） |
| `quad_nodal_distorted` | 畸变四边形，`t=1.5`，节点荷载（纯节点荷载 → `forces = K_e d`） | `u` · `reactions` · `stress` · `strain` · `forces`（8） |
| `tri31_body_plane_stress` | 2×2 网格切 8 个三角形，`PlaneStress`，`E=1000, nu=0.3, t=2`，每单元 `bodyForce (0.5,−1.0)` | `u`（9×2）· `reactions` · `stress`（8×3） |
| `tri31_nodal_plane_strain` | `[0,2]×[0,1]` 切 2 个三角形，`PlaneStrain`，`E=2000, nu=0.2, t=0.5`，节点荷载 | `u`（4×2）· `reactions` · `stress` · `forces`（2×6） |
| `tri31_edge_load` | 单三角形 `[(0,0),(2,0),(0,1)]`，`PlaneStress`，`E=1000, nu=0.3, t=1.5`，`edge 2` `[−0.3,0.4]` + `edge 3` `[0.5,−0.25]` | `u` · `reactions` · `stress` · `forces` |

本实现 vs golden：全部 9 case 在 `rtol 1e-9 / atol 1e-12` 内通过（实际差 ~1e-13 量级；Example 6.1
同理）；`tri31` 的 `strain()` 另由单元解析式与 patch test 锁定。

## 5. 测试与实现落点

| 层 | 内容 |
|---|---|
| `crates/feajs-materials/src/elastic_isotropic.rs` | 4 单测：参数校验（NaN/Inf/边界）/ 平面应力与平面应变矩阵 / 三维 λ、μ、剪切 / 状态 commit-revert-start + clone/clone_for_form |
| `crates/feajs-elements/src/four_node_quad.rs` | 4 单测：矩形刚度对称/刚体零能/Ku=f/常应变应力应变/体&边等价荷载与错误；2 单元 + 偏斜中心节点 patch test（线性场 → 应力应变精确、中心节点力 ≤1e-12 平衡）；凹四边形角点 `detJ` 拒绝回归；构造/几何/克隆/回滚 |
| `crates/feajs-elements/src/tri31.rs` | 3 单测：常应变 B/K/力、体/边荷载、平面应变；8 三角形 + 偏斜中心节点 patch test；校验/克隆/回滚 |
| `crates/feajs-api/tests/l4_continuum_2d.rs` | 8 集成测试：`example6_1_matches_golden`（+反力总和）· `quad_cases_match_golden`（5）· `tri31_cases_match_golden`（3）· `quad_uniform_tension_patch_test_1e12` · `tri31_uniform_tension_patch_test_1e12`（`surfaceLoad` 均匀拉伸 → 位移 ≤1e-12、应力应变精确）· `ele_load_equivalents_and_pattern_scaling_freeze` · `ele_load_validation_errors` · `construction_and_query_validation` |
| `crates/feajs-api/src/session.rs` 单测 | +1 `load_p_into_matches_load_vectors_bitwise_with_ele_loads`（含 bodyForce/surfaceLoad + 节点荷载 + 嵌套模式 + 冻结逐位一致；与显式 nodal_load 等价模型对照） |
| `tests/js/l4_continuum_2d.test.ts` | 8 tests：Example 6.1 golden + 反力总和 · quad 5 case golden · tri31 3 case golden（+strain 反算校验）· quad/tri patch test ≤1e-12 · `ElasticIsotropic` 契约 · quad/tri 契约+几何+添加错误 · `eleLoad` 契约 + `stress/strain` 错误 · `eleLoad` 的 series/loadConst/setTime 语义 |
| Example | `examples/example6_1_solid_beam.js`（Example 6.1）· `examples/continuum_eleload.js`（quad bodyForce + tri31 surfaceLoad + stress/strain） |

**实现落点**

- `crates/feajs-core/src/traits.rs`：`StressForm` · `NDMaterial` · `Element::{stress, strain, body_force_load, surface_load}`；
  `crates/feajs-core/src/lib.rs` 导出。
- `crates/feajs-materials/src/elastic_isotropic.rs`（新）+ `lib.rs` 导出。
- `crates/feajs-elements/src/four_node_quad.rs`、`tri31.rs`（新）+ `lib.rs` 导出 `FourNodeQuad` / `Tri31` /
  `check_quad_geometry` / `check_tri_geometry`。
- `crates/feajs-api/src/session.rs`：`EleLoad` · `add_four_node_quad` · `add_tri31` · `ele_load` ·
  `element_stress` / `element_strain`；`lib.rs` 导出。
- `crates/feajs-wasm/src/classes.rs`：wasm 类 `ElasticIsotropic` / `FourNodeQuad` / `Tri31` · `Model.addFourNodeQuad` /
  `addTri31` · `PlainPattern.eleLoad` · `ElementRef.stress/strain`；`lib.rs` 导出。
- `packages/fea.js/scripts/build.mjs`：wasm 导出 + `addElement` 分派 + d.ts。
- oracle：`oracle/cases/L4_continuum_2d.py` → `tests/golden/L4_continuum_2d.json`（9 group）。

## 6. 与 OpenSees 的关系 / 不跟随

- `ElasticIsotropic` 本构、`quad` 的 2×2 Gauss 形状/B/GP 顺序、`tri31` 常应变、应力/应变分量顺序与
  工程剪应变约定与 OpenSees 3.8 一致（golden 9 case 对拍）。
- **不跟随** #1：OpenSees `quad`/`tri31` 构造参数 `pressure` 为「四条边同时施加、不乘厚度」的均布压力
  （§4 探针）；fea.js 用 `eleLoad surfaceLoad { edge, values }` 表达逐边面力，按物理约定乘厚度。
- **不跟随** #2：OpenSees 把单元荷载计入单元 `getResistingForce()`（`eleResponse('forces') = K u − P_elem`）；
  fea.js 把 `eleLoad` 换算为 Plain 模式下的等价节点荷载（`el.force() = K u`，反力 `f_int − P` 与
  OpenSees 反力一致）。因此体/面荷载 golden 不比较 `forces`，仅比较位移/反力/应力/应变（由 `el.force()`
  语义文档说明；纯节点荷载 case 比较 `forces`）。
- **不跟随** #3：OpenSees `quad`/`tri31` 顺时针节点顺序不报错但给出非物理解（`detJ<0`）；fea.js 在
  `addElement` / `update` 阶段直接 `badArgs`（顺时针 / 退化）。
- **不跟随** #4：OpenSees `tri31` 的 `eleResponse('strain')` 返回空列表（3.8 实测）；fea.js `strain()`
  按 `B u` 返回 `[ε11, ε22, γ12]`（3 元），由解析式/补丁测试锁定。
- `quad`/`tri31` 的 `rho`（质量）与 `pressure`/`b1,b2` 构造参数不在本片（`eleLoad` 覆盖荷载；质量留后续）。

## 7. 已知边界（诚实）

- 2D 连续体单元为**小变形线弹性**：无几何非线性、无材料非线性；`ElasticIsotropic` 切线恒定。
- `FourNodeQuad` 要求 `detJ > 0` 于全部 4 个 **Gauss 点和 4 个角点**（双线性 `detJ` 极值在角点；强凸/适度畸变四边形；凹四边形、翻转或退化 → `badArgs`；`concave_quad_is_rejected_at_corner_jacobian` 回归）。
- `Tri31` 为常应变（CST），弯曲/梯度应力需较密网格；无 6 节点三角形。
- `eleLoad` 等价节点荷载在调用时计算（依赖当前节点坐标 / 单元厚度，坐标创建后不变；单元不可删除）；
  等价节点荷载条目与节点荷载同路，因此 `PlainPattern.loads` 会同时含两者（`loads.len()` 会随 `eleLoad`
  增加，`load_vector` 语义不变）。
- 边荷载按直边线性形函数闭式 `t·(L/2)·t̄`（2D 边均直；高阶边单元后续需 Gauss 积分）。
- `Session::ele_load` 对 `surfaceLoad` 的 `edge` 越界检查在单元内进行（quad 1..4 / tri31 1..3）；
  wasm 层仅校验 `edge` 为正整数。
- 与 OpenSees 的 `quad` `pressure` / 单元 `forces` 差异见 §6；`bodyForce` 的 golden 依赖矩形/畸变
  quad 的 2×2 Gauss 积分与 OpenSees 一致（已验证）。
- **`surfaceLoad` golden 的独立性（诚实）**：OpenSees 的 `quad`/`tri31` 只有 `pressure`（四边/三边同时、不乘厚度）
  与 `b1,b2` 体荷载，没有逐边面力；`oracle/cases/L4_continuum_2d.py` 对 `edge_load` 两个 case 是把**同一解析
  等效节点力式**（`t·(L/2)·t̄`）转成两端节点荷载后交给 OpenSees 求解——因此它对 `surfaceLoad` 只是
  「等效节点荷载公式 + 求解」的回归验证，不是独立 oracle 验证。独立验证来自：单元级常应变补丁（解析解 ≤1e-12）、
  总力/总矩守恒断言、`edge 4` 环绕与畸变边 case（见 `four_node_quad.rs` 单测与 `l4_continuum_2d.test.ts`）。
