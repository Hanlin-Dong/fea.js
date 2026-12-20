# M4-02 · 3D 实体（`Brick` / `SSPbrick`）+ `SSPquad` + 3D `eleLoad` + `stress()/strain()` + Example 8.1

> 状态：**实现完成（2026-12-20）** —— M4 连续体第 2 片（`docs/00-开发路径.md` §3g）。
> 依赖：M4-01（`NDMaterial` / `ElasticIsotropic` / `EleLoad` / `stress()/strain()` 机制）。
> 公式出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*,
> 4th ed. (2002) §6/§11；Bathe, *Finite Element Procedures* (1996) §5.3；McGann, Arduino &
> Mackenzie-Helnwein, *Acta Geotechnica* 7(4):297–311 (2012)（SSPquad）与
> *Computers and Geotechnics* 66:126–141 (2015)（SSPbrick）；实现以论文公式为依据，
> 并以 OpenSees 3.8 为**黑盒对拍**（逐列单元刚度提取 / 位移与反力响应，
> `oracle/probes/probe_continuum_3d.py`）校准系数与离散约定，不复制其源码。
> 验证：`tests/golden/L4_continuum_3d.json`（oracle openseespy 3.8.0，dev-only；9 case）。

---

## 1. 目标 / 非目标

**目标**

- 3D 实体单元（`NDMaterial` 3D 形式 `dim = 6`，`StressForm::ThreeD`）：
  - `Brick`（JS `new Brick({ nodes, material })`；OpenSees `stdBrick`）：8 节点三线性六面体，
    2×2×2 Gauss 全积分；GP 顺序（ξ 外 / η 中 / ζ 内，各 −1/√3 → +1/√3）；`stress()/strain()`
    返回 8 GP × 6 元件展平（48 元）。
  - `SSPbrick`（JS `new SSPbrick({ nodes, material })`）：8 节点单点积分 + 增强假定应变稳定化；
    `stress()/strain()` 返回单积分点 6 元；刚度/抗力/体荷载与 OpenSees 3.8 `SSPbrick` 对齐。
- 2D 单点稳定化单元 `SSPquad`（JS `new SSPquad({ nodes, material, thickness?, type? })`）：
  4 节点单点积分 + 沙漏稳定化（OpenSees 3.8 `SSPquad`）；平面应力 / 平面应变；`stress()/strain()`
  返回单积分点 3 元。
- 3D `eleLoad`（`PlainPattern.eleLoad(elRef, opts)`）：
  - `{ type: "bodyForce", values: [bx, by, bz] }`（单位体积力）；
  - `{ type: "surfaceLoad", face: k, values: [tx, ty, tz] }`（3D 面号 1..6，1-based；
    单位面积力；`edge` 与 `face` 同义且互斥，二选一；2D 行为不变）。
  等价节点荷载参与全部既有荷载语义（`load_factor · series.factor_at(t)`、`loadConst` 冻结、
  `setTime`、`loadAndRate` / `load_p_into` / `DisplacementControl`）。
- Example 8.1（OpenSees `EXAMPLES/ExamplePython/Example8.1.py`：3D 砖悬臂，2×2×6 网格，
  63 节点 / 24 单元，`Brick`）与 oracle 对拍（u / reactions / forces）；`Brick`、`SSPbrick`、
  `SSPquad` 常应变 patch test ≤ 1e-12。
- 文档（`docs/guide` + `site/guide`）、示例、spec、golden、Rust/JS 测试齐备。

**非目标**

- 不做壳（`ShellMITC4` / `ElasticMembranePlateSection` / `rigidDiaphragm`，M4-03）。
- 不做 3D 单元质量（`rho`；`Element::has_mass` 默认 `false`）、几何/材料非线性、大变形。
- 不实现 OpenSees `Brick`/`SSPbrick` 的 `rho` / `damping` 构造参数；不做 `bbarBrick`。
- 不做 `stdBrick` 的 `eleResponse('stress'|'strain')` 兼容（OpenSees 3.8 本身返回空）。
- 不做 `el.load(opts)` 语法糖（仅 `pattern.eleLoad(elRef, opts)`）。
- 不做 3D 面荷载的 OpenSees `pressure`/`eleLoad` 命令行兼容（OpenSees 3.8 无 3D 面荷载命令；
  fea.js 的 `surfaceLoad` 为自洽的 `∫Nᵀ t dA` 等价节点荷载）。

## 2. API

```js
import { Model, ElasticIsotropic, Brick, SSPbrick, SSPquad, ConstantSeries } from "fea.js";

const mat = new ElasticIsotropic({ E: 100, nu: 0.25 });   // 3D 母本，可复用

// 3D 实体（ndm=3, ndf≥3）
const m3 = new Model({ ndm: 3, ndf: 3 });
const b = m3.addElement(new Brick({ nodes: [n1, n2, n3, n4, n5, n6, n7, n8], material: mat }));
const sb = m3.addElement(new SSPbrick({ nodes: [n1, n2, n3, n4, n5, n6, n7, n8], material: mat }));
b.stress();   // Float64Array(48)：8 GP × [σ11,σ22,σ33,τ12,τ23,τ31]
b.strain();   // Float64Array(48)：8 GP × [ε11,ε22,ε33,γ12,γ23,γ31]
sb.stress();  // Float64Array(6)：单 GP
sb.strain();  // Float64Array(6)

// 2D 单点稳定化（ndm=2, ndf≥2；thickness/type 同 FourNodeQuad）
const q = m2.addElement(new SSPquad({
  nodes: [n1, n2, n3, n4], material: mat, thickness: 1, type: "PlaneStress",
}));
q.stress();   // Float64Array(3)：[σ11, σ22, τ12]
q.strain();   // Float64Array(3)：[ε11, ε22, γ12]

// 3D eleLoad
const p = m3.plainPattern(new ConstantSeries());
p.eleLoad(b, { type: "bodyForce", values: [0, 0, -1] });               // 单位体积力
p.eleLoad(b, { type: "surfaceLoad", face: 2, values: [0, 0, -2] });    // 1-based 面号 1..6
p.eleLoad(q, { type: "surfaceLoad", edge: 2, values: [0, -2] });       // 2D 行为不变（edge 1..4）
```

| 入口 | 说明 |
|---|---|
| `new Brick({ nodes, material })` | `nodes`：长度 8 的 `Node` 句柄数组（逐项校验，拒裸对象/错类型）；`material`：真实 `ElasticIsotropic` 实例（`__wbg_ptr` + `kind` 校验，拒鸭子对象）；未知键 → `badArgs`；getters `kind = "Brick"` |
| `new SSPbrick({ nodes, material })` | 同上；`kind = "SSPbrick"` |
| `new SSPquad({ nodes, material, thickness?, type? })` | `nodes` 长度 4；`thickness` 缺省 1、有限 `> 0`（NaN/Inf → `nonFinite`，`≤ 0` → `badArgs`）；`type` 缺省 `"PlaneStress"`，仅 `"PlaneStress"`/`"PlaneStrain"`；未知键 → `badArgs`；getters `thickness`、`kind = "SSPquad"` |
| `addElement(spec)` | 分派到 wasm `addBrick` / `addSSPbrick` / `addSSPquad`；`Brick`/`SSPbrick` 须 `ndm = 3, ndf ∈ 3..=6`；`SSPquad` 须 `ndm = 2, ndf ∈ 2..=6`；节点不存在 → `notFound`；节点 tag 重复 / 顺时针 / 退化 / 非凸（`detJ ≤ 0` 于校验点）→ `badArgs` |
| `p.eleLoad(elRef, { type: "bodyForce", values })` | `values` 长度 = `ndm`（3D=3 / 2D=2）、有限（NaN/Inf → `nonFinite`）；`bodyForce` 带 `edge`/`face` → `badArgs`；不支持 → `unimplemented` |
| `p.eleLoad(elRef, { type: "surfaceLoad", edge? | face?, values })` | `edge` 与 `face` 同义（1-based 边/面索引）、**互斥且必填其一**（同时给 / 都不给 → `badArgs`；非有限 / 非整数 / `< 1` → `badArgs`）；范围由单元校验：`FourNodeQuad`/`SSPquad` 1..4、`Tri31` 1..3、`Brick`/`SSPbrick` 1..6（越界 → `badArgs`）；`values` 长度 = `ndm`、有限（→ `nonFinite`）；未知键 → `badArgs` |
| `el.stress()` / `el.strain()` | 连续体各 GP 展平：`Brick` 48、`SSPbrick` 6、`SSPquad` 3、`FourNodeQuad` 12、`Tri31` 3；非连续体 → `unimplemented` |
| `el.force()` | 全局节点力 `K_e d`（`Brick`/`SSPbrick` 24 元，`SSPquad` 8 元） |

Rust 面：

- `feajs-elements`：`Brick::{new(tag, nodes, material, ndm, ndf)}`、`SspBrick`、`SspQuad::{new(tag, nodes, thickness, form, material, ndm, ndf)}`，
  几何校验 `check_brick_geometry` / `check_ssp_brick_geometry`（27 点规则格 + 8 Gauss）。
- `feajs-api::Session`：`add_brick(nodes: [Tag;8], material)`、`add_ssp_brick(nodes: [Tag;8], material)`、
  `add_ssp_quad(nodes: [Tag;4], thickness, form, material)`；`EleLoad::SurfaceLoad { edge, values }`
  的 `edge` 为通用 1-based 边/面索引（3D 为面号 1..=6）；`feajs-api` 重导出 `Brick`、`SspBrick`、`SspQuad`。
- wasm：类 `Brick`、`SSPbrick`、`SSPquad`；`Model.addBrick` / `addSSPbrick` / `addSSPquad`；
  `PlainPattern.eleLoad` 同时接受 `edge`/`face`（互斥）并对 `values` 做有限值校验。
- facade `packages/fea.js/scripts/build.mjs`：导出新类、`addElement` 分派、d.ts（含 `edge?/face?` 联合类型）。

## 3. 公式

应变/应力顺序（3D）：`[ε11, ε22, ε33, γ12, γ23, γ31]` /
`[σ11, σ22, σ33, τ12, τ23, τ31]`，工程剪应变 `γ = 2ε`（`ElasticIsotropic` 3D 形式见 M4-01 spec §3.1）。

### 3.1 节点顺序与面号

- `Brick` / `SSPbrick`：底面 1-2-3-4 从 +z 俯视逆时针，顶面 5-6-7-8 位于底面节点正上方：
  `1(-1,-1,-1), 2(+1,-1,-1), 3(+1,+1,-1), 4(-1,+1,-1)`、
  `5(-1,-1,+1), 6(+1,-1,+1), 7(+1,+1,+1), 8(-1,+1,+1)`（自然坐标 `ξ,η,ζ ∈ [-1,1]`）。
- 3D 面号（1-based，`surfaceLoad face`）：
  1 = `1-2-3-4`（ζ=−1）、2 = `5-6-7-8`（ζ=+1）、3 = `1-2-6-5`（η=−1）、
  4 = `2-3-7-6`（ξ=+1）、5 = `3-4-8-7`（η=+1）、6 = `4-1-5-8`（ξ=−1）。
- 2D `SSPquad`：4 节点 CCW 1-2-3-4；边号 1..4 = 局部节点 k→k+1（循环），与 `FourNodeQuad` 相同。

### 3.2 `Brick`（2×2×2 Gauss 全积分）

三线性形函数 `N_i = 1/8 (1+ξ_i ξ)(1+η_i η)(1+ζ_i ζ)`；`detJ` 校验见 §3.5。
GP 顺序：`for i in {−1,+1} for j in {−1,+1} for k in {−1,+1}`（ξ 外、η 中、ζ 内），
坐标取 `±1/√3`，权重 1（顺序由本文档定义；OpenSees `stdBrick` 不返回 stress/strain，**无法**由上游对拍验证，故由非均匀场单测 `gauss_point_order_locked_by_nonuniform_field` 锁定）。
`B`（6 × `n_dof`，每节点 3 平动列；`ndf > 3` 的额外 dof 列为 0）：
```
B[0, a·ndf+0] = ∂N_a/∂x     B[1, a·ndf+1] = ∂N_a/∂y     B[2, a·ndf+2] = ∂N_a/∂z
B[3, a·ndf+0] = ∂N_a/∂y     B[3, a·ndf+1] = ∂N_a/∂x
B[4, a·ndf+1] = ∂N_a/∂z     B[4, a·ndf+2] = ∂N_a/∂y
B[5, a·ndf+0] = ∂N_a/∂z     B[5, a·ndf+2] = ∂N_a/∂x
```
`K = Σ_gp detJ_gp Bᵀ D_gp B`、`f_int = Σ_gp detJ_gp Bᵀ σ_gp`（`D_gp` = 材料切线 6×6）；
`stress()/strain()` = 8 GP 依次展平（各 6 元）。体荷载等价节点力
`f_a = Σ_gp detJ_gp N_a(ξ_gp) b`（2×2×2 Gauss，精确积分三线性形函数 × 常向量；
与 OpenSees `stdBrick` 构造参数 `b1,b2,b3` 残差一致）；面荷载见 §3.4。

### 3.3 `SSPquad`（单点 + 沙漏稳定化，OpenSees 3.8 `SSPquad`）

中心 `(0,0)` 形函数导数（自然坐标）`dNloc = ¼[(-1,-1),(1,-1),(1,1),(-1,1)]`；
`Jmat = X·dNloc`（2×2，行 x,y；列 ξ,η），`Jinv = Jmat⁻¹`（行 ξ,η；列 x,y），
`∂N_i/∂x_b = (dNloc·Jinv)_{i,b}`。
`h_x = x₁−x₂+x₃−x₄`、`h_y = y₁−y₂+y₃−y₄`；`s = [1,−1,1,−1]`；
沙漏向量 `γ_i = ¼(s_i − h_x ∂N_i/∂x − h_y ∂N_i/∂y)`。
映射 `Mmem`（3×8）：`ε = Mmem u`，分量 `[ε11, ε22, γ12]`：
`Mmem[0,2i]=∂N_i/∂x`、`Mmem[1,2i+1]=∂N_i/∂y`、`Mmem[2,2i]=∂N_i/∂y`、`Mmem[2,2i+1]=∂N_i/∂x`；
`Mben`（2×8）：`Mben[0,2i]=γ_i`、`Mben[1,2i+1]=γ_i`。
中心 Jacobian 行列式展开 `detJ(ξ,η) = J₀ + J₁ ξ + J₂ η`：
`J₀ = [(x₂−x₄)(y₃−y₁)+(x₃−x₁)(y₄−y₂)]/8`、
`J₁ = [(x₂−x₁)(y₃−y₄)+(x₃−x₄)(y₁−y₂)]/24`、
`J₂ = [(x₁−x₄)(y₃−y₂)+(x₃−x₂)(y₄−y₁)]/24`。
单位化基向量 `g₁ = Jmat 第 1 列/‖·‖`、`g₂ = Jmat 第 2 列/‖·‖`；二阶矩张量
`I = (4/3)·t·J₀·(g₁⊗g₁ + g₂⊗g₂)`（2×2）。
`Hss = ¼(I₀₀ Ji₁₀² + I₀₁ Ji₀₀ Ji₁₀ + I₁₁ Ji₀₀²)`、
`Htt = ¼(I₀₀ Ji₁₁² + I₀₁ Ji₀₁ Ji₁₁ + I₁₁ Ji₀₁²)`、
`Hst = ¼(I₀₀ Ji₁₁ Ji₁₀ + I₀₁(Ji₁₀ Ji₀₁ + Ji₁₁ Ji₀₀) + I₁₁ Ji₀₁ Ji₀₀)`（`Ji = Jinv`）。
`FCF`（2×2，用初始切线 `D` 的分量 `C00,C01,C10,C11`）：
```
FCF00 = (C00 − C01 − C10 + C11)·Hss      FCF01 = (C01 − C00 − C11 + C10)·Hst
FCF10 = (C10 − C00 − C11 + C01)·Hst      FCF11 = (C11 − C01 − C10 + C00)·Htt
```
`K_stab = Mbenᵀ FCF Mben`；`K = K_stab + 4·J₀·t·Mmemᵀ D Mmem`；
`ε = Mmem u`（单 GP）；`f_int = K_stab d + 4·J₀·t·Mmemᵀ σ`。
体荷载等价节点力（与 OpenSees 3.8 `SSPquad` 的节点体积权一致）：
`f_i = t·(J₀ + J₁ ξ_i + J₂ η_i)·b`（矩形/平行四边形上 `= t·A/4·b`；畸变四边形上为
OpenSees 同款节点权，不是 `∫N_i t dA` 的 2×2 Gauss 精确值——见 §6/§7）。
面荷载（边 1..4）：`f_a = f_b = t·(L/2)·t̄`（直边线性形函数闭式）。

### 3.4 `SSPbrick`（单点 + 增强假定应变稳定化；按 McGann et al. 2015 的 SSP 格式实现）

按论文的稳定化单点格式实现（常数/离散细节以 OpenSees 3.8 黑盒刚度提取对拍标定）：

- 中心形函数导数（自然坐标）`dNloc[:,0]=ξ_i/8`、`dNloc[:,1]=η_i/8`、`dNloc[:,2]=ζ_i/8`；
  `Jmat = X·dNloc`（3×3，行 x,y,z；列 ξ,η,ζ），`Jinv = Jmat⁻¹`（行 ξ,η,ζ；列 x,y,z）。
- 沙漏向量（节点 `hst=ξ_iη_i/8`、`hut=η_iζ_i/8`、`hus=ξ_iζ_i/8`、`hstu=ξ_iη_iζ_i/8`）：
  `G = I₈ − dNmod·X`（8×8），`g_st = G hst`、`g_ut = G hut`、`g_us = G hus`、`g_stu = G hstu`。
- 修正中心导数 `dNmod`（`bx,by,bz`）：由坐标多项式系数
  `e₁=∂x/∂ξ|₀, e₂=∂x/∂η|₀, e₃=∂x/∂ζ|₀, e₄=x^{hut}, e₅=x^{hus}, e₆=x^{hst}, e₇=x^{hstu}`
  （`x^{w}=Σ_i x_i w_i`）按稳定化格式确定（含 `1/mVol`）；
- Jacobian 行列式展开 `J[0..20]`：`J₀ = e₁·(e₂×e₃)` 及其余叉积/点积组合
  （`mVol = 8(J₀ + (J₇+J₈+J₉)/3)`）。与 OpenSees 3.8 黑盒对拍一致：线性项 `J[1..=3]` 置 0
  （线性项对对称域积分为零；保留该处理以逐位对拍）；
- `Bnot`（6×24）：`ε = Bnot u`（中心 + 修正导数）；
- 稳定化 `K_stab = Mbenᵀ · interior · Mben`（`Mben` 12×24：4 组 `g_st,g_ut,g_us,g_stu` × 3 位移分量），
  `interior = FCF − FeCFhgᵀ · FeCFe⁻¹ · FeCFhg`：
  - `FCF`（12×12）：由 `Hst,Hut,Hus,Hstu`、`Itt,Iss,Iuu,Ist,Iut,Ius` 与材料常数
    `C1=D₀₀`、`C2=D₀₁`、`C3=D₃₃`、`C4=C2+C3` 分 4×4 块（每块 3×3）组装；
  - `FeCFe`（9×9）：`Css,Ctt,Cuu,Cst,Csu,Ctu` 6 个 3×3 块乘 `J0789,J0879,J0978,J619,J417,J518`
    及转置块；`FeCFhg`（9×12）同理（含 `Cstᵀ,Csuᵀ,Ctuᵀ` 转置块）；
  - `K = K_stab + mVol·Bnotᵀ D Bnot`；`ε = Bnot u`（单 GP）；`f_int = K_stab d + mVol·Bnotᵀ σ`。
- 体荷载等价节点力：`f_i = polyJac_i · b`，其中
  `polyJac_i = J₀·[1 + (J₁ξ_i+J₂η_i+J₃ζ_i+J₇+J₈+J₉)/3
  + (J₄hut_i+J₅hus_i+J₆hst_i+J₁₀ζ_i+J₁₁η_i+J₁₂ξ_i+J₁₃ζ_i+J₁₄η_i+J₁₅ξ_i)/9
  + (J₁₆hstu_i+J₁₇hut_i+J₁₈hus_i+J₁₉hst_i)/27]`
  （与 OpenSees 3.8 黑盒体荷载对拍一致；单位立方体每节点 1/8；畸变体上各项和不一定等于
  `mVol`——OpenSees 3.8 行为如此，按对拍保留并在 §7 说明）。
- 面荷载：`∫_face Nᵀ t dA` 用面内 2×2 Gauss（`dA = |x_,r × x_,s| dr ds`；平面/平行四边形面精确，
  一般畸变面 2×2 Gauss 近似）。

### 3.5 几何校验（防「盲区」，M4-01 审查教训）

- `SSPquad`：与 `FourNodeQuad` 相同——4 个 Gauss 点 + 4 个角点 `detJ > 0`（双线性 `detJ` 极值在角点；
  凹/翻转/退化 → `badArgs`）。
- `Brick` / `SSPbrick`：**27 点规则格**（`ξ,η,ζ ∈ {−1,0,1}`：8 角点 + 12 边中点 + 6 面心 + 中心）
  与 8 个 Gauss 点全部 `detJ > 0`（有限）；任一 ≤0 / 非有限 → `badArgs`（`Session::add_brick` /
  `add_ssp_brick` 调 `check_brick_geometry` / `check_ssp_brick_geometry`）。`SSPbrick` 在每次
  `update` / `tangent_stiff` 重算时另查中心 `Jmat` 可逆、`mVol > 0`、`FeCFe`（9×9）可逆
  （数值奇异 → `badArgs`；中心 `detJ > 0` 已保证前两者）。
- 构造/添加时（`Session::add_*`）与 `update`/`tangent_stiff` 每次重算都校验几何（不依赖节点坐标缓存）。

### 3.6 状态与回滚

与 M4-01 相同：`Brick` 8 个 GP × 独立材料；`SSPbrick`/`SSPquad` 单 GP × 1 份材料；
`update()` 写应变/应力/抗力缓存；`commit_state` 提交材料 + 查询快照；`revert_to_last_commit`
恢复；`revert_to_start` 清零；`Analysis.run` 失败由 `Domain` 统一回滚；`Clone` 逐份 `clone_box`。
`SSPbrick` 稳定化与 OpenSees 一样基于**初始切线**；本仓库 `ElasticIsotropic` 线弹性 `tangent()`
恒等于初始切线（实现以当前 `tangent()` 计算，spec 在此说明）。

## 4. Oracle 探针与 Golden

OpenSees 3.8.0.0 探针（dev-only；可复现探针已入库 `oracle/probes/probe_continuum_3d.py`——
`oracle/.venv/Scripts/python.exe oracle/probes/probe_continuum_3d.py`；一次性探针在 `scratch/probe_*`）：

| 探针 | 结论 |
|---|---|
| 刚度提取法 | 单单元逐 dof 固定（除 1 个外全部 `fix`）+ 单位荷载 `load` → `u_j = 1/K_jj`，读取固定 dof 反力 `R_i = K_ij u_j`（`ops.reactions()` 后读 `nodeReaction`）→ 得到完整单元 K 的每一列。对任意单元通用 |
| 刚度对拍 | 本实现 vs OpenSees 提取 K（均 E=1000, nu=0.3；fea.js `systemMatrix()` 与提取 K 逐元比较）：`stdBrick` 单位立方体 / 畸变六面体；`SSPbrick` 单位立方体 / 畸变六面体；`SSPquad` 2×1 矩形 PlaneStress t=2 / 畸变四边形——最大相对差 **3.8e-16**（`stdBrick_cube 3.6e-16` · `stdBrick_hexa 3.8e-16` · `SSPbrick_cube 1.4e-16` · `SSPbrick_hexa 3.7e-16` · `SSPquad_sq 1.7e-16` · `SSPquad_dist 1.6e-16`；绝对差 ≤ 2.3e-13，来自 OpenSees 反力提取 `1/uj` 噪声；Python 参考端口相对差 ≤ 6e-16）。关键参考值：`stdBrick` cube `K₀₀=235.042735042735`、trace `5641.025641025641`；`SSPbrick` cube `K₀₀=199.36660561660563`、trace `4784.798534798535`；`SSPquad` 2×1 `K₀₀=691.39194139194` |
| `stdBrick` 响应 | `eleResponse('stress')` / `'strain'` 返回空（OpenSees 3.8 未实现）→ golden 不含 stress/strain；`forces` 24 元。`b1,b2,b3` 体荷载有效（单位立方体每节点 `b/8`） |
| `SSPbrick` 响应 | 单点积分：`stress` 6 元、`strain` 6 元、`forces` 24 元；`b1,b2,b3` 体荷载为 `polyJac·b`（畸变六面体权重见 §3.4，`probe_continuum_3d.py` 与单元单测锁定） |
| `SSPquad` 响应 | 单点积分：`stress` 3 元、`strain` 3 元、`forces` 8 元；构造参数 `(tag, i,j,k,l, matTag, type, thickness, b1, b2)`；体荷载节点权 `t(J₀+J₁ξ_i+J₂η_i)`（2×1 矩形每节点 `t·A/4·b`；`probe_continuum_3d.py` 畸变四边形权重 `[0.76666667,0.83333333,0.73333333,0.66666667]` @ t=2） |
| 节点顺序 | `stdBrick` / `SSPbrick`：底面 1-2-3-4 从 +z CCW、顶面 5-6-7-8 正上方；与 `block3D` 生成的 Example 8.1 节点/单元一致（63 节点 / 24 单元，单元 e1 = `[1,2,5,4,10,11,14,13]`，e24 = `[50,51,54,53,59,60,63,62]`） |
| Example 8.1 | `block3D(2,2,6)` + z=0 面全固定 + 节点 63 荷载 `(0.1,0.1,0)` + `Linear` 时间序列 5 步：`u(63) = (0.98038782519377, 0.98038782519381, −0.29194667209326)`；`FullGeneral`/`Plain` 与 `ProfileSPD`/`RCM` 差异 ~1e-13（golden 用 FullGeneral/Plain，rtol 1e-9） |
| 单元荷载与 `forces` | 与 M4-01 相同：OpenSees 将单元荷载计入抗力（`forces = K u − P_elem`），fea.js 将 `eleLoad` 换算为 Plain 节点荷载（`force() = K u`）→ 体荷载 case 只对拍 u/reactions/stress/strain；纯节点荷载或「闭式面力等价节点荷载」case 才对拍 `forces` |

Golden `tests/golden/L4_continuum_3d.json`（rtol 1e-9 / atol 1e-12；每 case 自带 nodes/elements/fix/
nodal_loads/ele_loads/E/nu/element_type（SSPquad 另带 type/thickness）/series/steps 元数据）：

| case | 模型 | 对拍字段 |
|---|---|---|
| `example8_1` | **Example 8.1** 3D 砖悬臂：`2×2×6` Brick（63 节点 / 24 单元），`[-1,1]×[-1,1]×[0,10]`，E=100, nu=0.25；z=0 面节点 1..9 全固定；节点 63 `(0.1,0.1,0)`，LinearSeries 5 步 | `u`（63×3）· `reactions`（63×3）· `forces`（24×24） |
| `brick_body_distorted` | 单畸变 Brick（8 节点），E=2000, nu=0.3，底面 4 节点全固定，bodyForce `(1,−0.5,0.25)` | `u`（8×3）· `reactions`（8×3） |
| `brick_face_load` | 畸变 Brick（顶面平行四边形面积 2），E=1500, nu=0.25，底面固定，face 2 surfaceLoad `(0.3,−0.4,0.5)` | `u` · `reactions` · `forces`（24） |
| `sspbrick_cube_body` | `2×1×1` 长方体 SSPbrick，E=1000, nu=0.3，底面固定，bodyForce `(1,2,−3)` | `u` · `reactions` · `stress`（6）· `strain`（6） |
| `sspbrick_distorted_face` | 畸变 SSPbrick（同 `brick_face_load` 几何），E=1800, nu=0.28，底面固定，face 2 surfaceLoad `(−0.4,0.3,0.6)` | `u` · `reactions` · `stress` · `strain` · `forces` |
| `sspbrick_nodal_cube` | 单位立方体 SSPbrick，E=1000, nu=0.3，底面固定，顶部 3 节点荷载 | `u` · `reactions` · `stress` · `strain` · `forces` |
| `sspquad_square_body` | `2×1` 矩形 SSPquad，PlaneStress，E=1200, nu=0.25, t=1.5，bodyForce `(1,−2)`，fix `1[0,1],2[1],4[0]` | `u`（4×2）· `reactions` · `stress`（3）· `strain`（3） |
| `sspquad_distorted_face` | 畸变 SSPquad `[(0,0),(2,0),(1.5,1),(0.2,0.8)]`，PlaneStrain，E=2000, nu=0.2, t=1.2，edge 2 surfaceLoad `(0.8,−0.6)` | `u` · `reactions` · `stress` · `strain` · `forces`（8） |
| `sspquad_nodal_square` | 单位正方形 SSPquad，PlaneStress，E=1000, nu=0.3, t=1，节点荷载 | `u` · `reactions` · `stress` · `strain` · `forces` |

本实现 vs golden：全部 9 case 在 `rtol 1e-9 / atol 1e-12` 内通过。`Brick` 的 `stress()/strain()`
不在 golden 中（OpenSees 3.8 `stdBrick` 不返回），由 Brick 单元单测（常应变精确解 + 8 GP 顺序）
与 API/JS patch test（均匀拉伸解析场 ≤1e-12）锁定。

## 5. 测试与实现落点

| 层 | 内容 |
|---|---|
| `crates/feajs-elements/src/hex8.rs` | 三线性形函数 / 2×2×2 Gauss / `detJ` 27 点+Gauss 校验 / 6 面 2×2 Gauss 面荷载 |
| `crates/feajs-elements/src/brick.rs` | 5 单测：立方体对称/6 刚体模态/常应变/Ku=f/体&面荷载/错误；8 单元畸变中心节点 patch test（线性场 → 应力应变精确、中心节点力 ≤1e-10）；**`dense_geometry_check_rejects_interior_negative_hex`**（27 点+Gauss 全正但内部 detJ<0 的反例 → `check_brick_geometry`/`check_ssp_brick_geometry` 拒绝）；**`gauss_point_order_locked_by_nonuniform_field`**（非均匀场锁定 8 GP 展平顺序）；构造/几何/克隆/回滚 |
| `crates/feajs-elements/src/ssp_quad.rs` | 2 单测：2×1 矩形 K 对 OpenSees 参考矩阵（8×8）· 线性场/体边荷载/错误；校验/几何/克隆/回滚 |
| `crates/feajs-elements/src/ssp_brick.rs` | 3 单测：单位立方体 K 的 `K00`/trace 对 OpenSees、刚体模态/线性 patch；畸变 patch/体载荷权重/面荷载；校验/几何/克隆/回滚 |
| `crates/feajs-api/tests/l4_continuum_3d.rs` | 9 集成测试：`example8_1_matches_golden`（+反力总和）· `brick_cases_match_golden` · `sspbrick_cases_match_golden` · `sspquad_cases_match_golden` · `brick_uniform_tension_patch_test_1e12` · `sspbrick_uniform_tension_patch_test_1e12` · `sspquad_uniform_tension_patch_test_1e12` · `ele_load_equivalents_and_validation_3d`（含与显式节点荷载逐点对拍、反力总和、错误码）· `construction_and_query_validation_3d` |
| `tests/js/l4_continuum_3d.test.ts` | 8 tests：Example 8.1 golden+反力总和 · Brick 2 case golden · SSPbrick 3 case golden · SSPquad 3 case golden · 三单元 patch test ≤1e-12 · 构造/几何/addElement 契约 · `eleLoad` 契约（`edge`/`face` 同义互斥、范围/长度/有限值/错误码、2D alias）· 3D `eleLoad` series/`loadConst`/`setTime` 语义 |
| Example | `examples/example8_1_brick_cantilever.js`（Example 8.1）· `examples/continuum_3d_eleload.js`（SSPbrick bodyForce + SSPquad edge + Brick face + stress/strain） |

**实现落点**

- `crates/feajs-elements/src/{hex8.rs,brick.rs,ssp_quad.rs,ssp_brick.rs}`（新）+ `lib.rs` 导出
  `Brick` / `SspBrick` / `SspQuad` / `check_brick_geometry` / `check_ssp_brick_geometry`。
- `crates/feajs-api/src/session.rs`：`add_ssp_quad` · `add_brick` · `add_ssp_brick`；`EleLoad` 文档更新；
  `lib.rs` 导出 `Brick` / `SspBrick` / `SspQuad`。
- `crates/feajs-wasm/src/classes.rs`：wasm 类 `Brick` / `SSPbrick` / `SSPquad` · `Model.addBrick` /
  `addSSPbrick` / `addSSPquad` · `PlainPattern.eleLoad` `edge`/`face` 互斥解析 + `values` 有限值校验；
  `lib.rs` 导出。
- `packages/fea.js/scripts/build.mjs`：wasm 导出 + `addElement` 分派 + d.ts。
- oracle：`oracle/cases/L4_continuum_3d.py` → `tests/golden/L4_continuum_3d.json`；探针
  `oracle/probes/probe_continuum_3d.py`。

## 6. 与 OpenSees 的关系 / 不跟随

- `Brick`（`stdBrick`）、`SSPbrick`、`SSPquad` 的刚度/抗力/应变/应力/体荷载公式与 OpenSees 3.8
  一致：fea.js `systemMatrix()` vs OpenSees 刚度提取逐元最大相对差 3.8e-16（§4）；golden 9 case 对拍通过。
- **不跟随** #1（`stdBrick` 的 stress/strain 查询）：OpenSees 3.8 `eleResponse('stress'|'strain')`
  返回空；fea.js `Brick.stress()/strain()` 按 8 GP × 6 分量实现（`B u` / `D ε`），由单元公式/
  patch test 锁定。
- **不跟随** #2（单元荷载计入抗力 vs Plain 节点荷载）：同 M4-01——fea.js `eleLoad` 换算为节点荷载
  （`el.force() = K u`）；OpenSees `forces = K u − P_elem`。因此体荷载 golden 不比较 `forces`，
  纯节点/闭式面力等价节点荷载 case 比较 `forces`。
- **不跟随** #3（几何非法输入）：OpenSees 对顺时针/退化/畸变几何不报错（或给非物理解）；
  fea.js 在 `addElement` 直接 `badArgs`（`check_geometry` = 27 点规则格 + 8 Gauss 点 + **9³ 加密网格**采样；`update` 热路径仍为 27 点 + Gauss）。采样法不保证任意内部点非负（见 §7）。
- **不跟随** #4（`SSPquad` 畸变体荷载的精确积分）：OpenSees `SSPquad` 体荷载节点权为
  `t(J₀+J₁ξ_i+J₂η_i)`（矩形上 = 精确 `∫N_i t dA`，畸变四边形上与 2×2 Gauss 精确积分不同）；
  fea.js 按论文 SSP 形式实现、并以 OpenSees 3.8 黑盒体荷载对拍对齐该节点权（§3.3/§7 已标注）。`Brick` 体荷载为 2×2×2 Gauss 精确积分
  （与 OpenSees `stdBrick` 一致）；`SSPbrick` 体荷载为与 OpenSees 3.8 黑盒对拍对齐的 `polyJac` 节点权
  （畸变体上权重和可能略偏离 `mVol`——OpenSees 3.8 行为如此，按对拍对齐并标注）。
- **不跟随** #5（3D 面荷载）：OpenSees 3.8 没有 3D 面荷载命令；fea.js 定义面号 1..6 的
  `surfaceLoad`（`∫Nᵀ t dA`，面内 2×2 Gauss）。golden 面荷载 case 选取平行四边形面，oracle 用闭式
  `A/4·t̄` 作为等价节点荷载直接施加（独立于 fea.js 的面内 2×2 Gauss 实现），即 golden 验证的是
  「闭式等效节点力 + OpenSees 求解」；`surfaceLoad` 本身的独立验证来自总力/总矩守恒、Rust/JS 单测
  与 patch test（解析解 ≤1e-12）。
- `SSPbrick` 中 `J[1..=3]` 置零、`mVol` 及 `polyJac` 的特定展开：fea.js 按与 OpenSees 3.8
  黑盒对拍的约定实现（已验证 K 与 OpenSees 一致）；如未来 OpenSees 修正这些公式，需要重新对拍。
- **`surfaceLoad` 3D golden 的独立性（诚实）**：同 M4-01 对 2D `edge_load` 的说明——3D 面荷载
  golden 的 equivalent nodal loads 用闭式公式 `A/4·t̄`（平行四边形面）在 OpenSees 侧施加；
  它对 fea.js 的 `surfaceLoad`（2×2 Gauss 面内积分）而言是「同一物理等价荷载的独立公式」，
  但两个 case 的几何都取平行四边形面（面积精确已知），因此不依赖 fea.js 的积分实现；
  更一般畸变面（非平行四边形）的面荷载由单元单测与 patch test 覆盖（不进入 golden）。

## 7. 已知边界（诚实）

- 3D 实体单元为**小变形线弹性**（`ElasticIsotropic`）：无几何非线性、无材料非线性；`Brick`
  8 GP 全积分（弯曲需较密网格，无剪切/体积锁死缓解），`SSPbrick`/`SSPquad` 单点 + 稳定化
  （适合弯曲主导问题；沙漏稳定化基于初始切线，仅对线弹性材料精确）。
- `Brick`/`SSPbrick` 节点顺序必须为底面 CCW + 顶面对应；热路径几何校验为 27 点规则格 + 8 Gauss 点
  `detJ>0`；`addElement` 预检（`check_brick_geometry`/`check_ssp_brick_geometry` → `hex8::check_geometry`）
  另做 **9×9×9 加密网格**采样（729 点）——27 点 + Gauss 存在已复现盲区（反例见
  `brick::tests::dense_geometry_check_rejects_interior_negative_hex`），9³ 可捕获该反例，但采样法仍
  **不保证对任意扭曲六面体的所有内部点非负**（极端非凸/自交几何可能仍有盲区；正常工程单元足够）。
- `SSPquad` 体荷载在畸变四边形上使用 OpenSees 节点体积权（`t(J₀+J₁ξ_i+J₂η_i)`），不是
  `∫N_i t dA` 的 2×2 Gauss 精确值（矩形/平行四边形上一致）；`SSPbrick` 体荷载使用 OpenSees
  `polyJac` 节点权（单位立方体/长方体一致；一般畸变六面体上 `Σ polyJac_i` 可能略偏离 `mVol`：
  例如一个扭曲六面体上 `Σ polyJac = 2.1836792`、`mVol = 2.193`——OpenSees 3.8 的 `J[1..3]` 置零与
  `polyJac` 展开如此，fea.js 按黑盒对拍约定等价实现以逐位对拍）。用户若需要严格 `∫N b dV`，可在 Plain 模式用
  `nodalLoad` 直接施加等价节点力，或使用 `Brick`（2×2×2 Gauss 精确积分）。
- 3D 面荷载为自洽的 2×2 Gauss 面内积分（平面/平行四边形面精确；一般双线性非平面面为近似，
  与 OpenSees 的「pressure」无对应；不提供面法向压力语法糖）。
- `SSPquad`/`SSPbrick` 无质量（`rho` 不在本片；`has_mass=false`），无阻尼；
  `Brick`/`SSPbrick` 未提供 `bbarBrick` / `damping`。
- `Brick` 的 `stress()/strain()` 在 golden 中无 OpenSees 对拍（OpenSees 3.8 `stdBrick` 未实现），
  由解析公式/单测/patch test 锁定；`SSPbrick`/`SSPquad` 的单点应力/应变在 golden 中对拍。
- `eleLoad` 等价节点荷载在调用时计算（依赖当前节点坐标 / 厚度；节点坐标创建后不变）；
  `PlainPattern.loads` 会同时含节点荷载与 eleLoad 条目（与 M4-01 相同）。
- `Session::ele_load` 的 `surfaceLoad` 越界检查在单元内进行（quad/SSPquad 1..4、tri31 1..3、
  Brick/SSPbrick 1..6）；wasm 层校验索引为正整数并接受 `edge`/`face` 任一（互斥）。
