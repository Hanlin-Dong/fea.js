# 单元与截面（Elements & Sections）

所有单元都以**规格对象**传给 `m.addElement(new Xxx({...}))`，返回 `ElementRef`（单元 tag 自动分配）。
`i` / `j` 必须是 `m.addNode(...)` 返回的 `Node` 句柄（不是 tag 数字），且 `i !== j`；两节点重合（长度 0）→ `badArgs`。
模型的 `ndm` / `ndf` 必须满足单元要求，否则 `addElement` → `badArgs`。

| 单元 | 模型维度 | 说明 |
|---|---|---|
| `Truss` | `ndm` 2/3 · `ndf ≥ ndm` | 2 力杆 |
| `ElasticBeamColumn2D` | `ndm=2, ndf=3` | 2D 线弹性 Euler–Bernoulli 梁柱 |
| `ElasticBeamColumn3D` | `ndm=3, ndf=6` | 3D 线弹性梁柱（`Linear3D` 变换） |
| `ZeroLengthSection` | `ndm=2, ndf=3` | 零长度截面单元（纤维截面本构） |
| `TwoNodeLink` | `ndm=2, ndf=2\|3` · `ndm=3, ndf=6` | 两节点连接单元（零长度连接，按局部方向配单轴材料，槽位可 `null`） |
| `CorotationalBeam2D` | `ndm=2, ndf=3` | 2D 共旋弹性梁（有限转动几何非线性，`A/E/I` + 可选质量） |
| `DispBeamColumn2D` | `ndm=2, ndf=3` | 位移法纤维梁柱（沿杆长数值积分） |
| `ForceBeamColumn2D` | `ndm=2, ndf=3` | 力法纤维梁柱（基于柔度的状态确定） |
| `FourNodeQuad` | `ndm=2, ndf ≥ 2` | 2D 4 节点等参连续体（平面应力 / 平面应变） |
| `Tri31` | `ndm=2, ndf ≥ 2` | 2D 3 节点常应变三角形连续体（平面应力 / 平面应变） |
| `SSPquad` | `ndm=2, ndf ≥ 2` | 2D 4 节点单点积分 + 沙漏稳定化连续体（平面应力 / 平面应变） |
| `Brick` | `ndm=3, ndf ∈ 3..=6` | 3D 8 节点六面体连续体（2×2×2 Gauss 全积分） |
| `SSPbrick` | `ndm=3, ndf ∈ 3..=6` | 3D 8 节点单点积分 + 稳定化六面体连续体 |
| `ShellMITC4` | `ndm=3, ndf=6` | 4 节点 MITC4 平壳（膜 + Mindlin–Reissner 板弯 + 假定横向剪切 + 钻转稳定化） |

---

## `Truss`

```js
new Truss({ i: n1, j: n2, A: 10, material: new Elastic({ E: 3000 }) });
```

| 选项 | 说明 |
|---|---|
| `i`, `j` | `Node` 句柄 |
| `A` | 截面面积（`> 0`） |
| `material` | 任一单轴材料（`Elastic` / `Steel01` / `Steel02` / `ElasticPP` / `Concrete01` / `Concrete02`） |
| `rho` | 可选：质量密度（质量/体积，`≥ 0`，缺省 0）；总质量 `m = rho·A·L` |
| `consistent` | 可选：`true` = 一致质量；缺省 `false` = 集中（每节点每平动 dof `m/2`，各向同性） |

只使用前 `ndm` 个平动 dof。轴向应变 = 节点相对位移在杆轴方向的投影 / 原长；`axialForce()` = `σ·A`（受拉为正）。

## 2D 连续体：`FourNodeQuad` / `Tri31`

```js
import { ElasticIsotropic, FourNodeQuad, Tri31 } from "fea.js";

const mat = new ElasticIsotropic({ E: 1000, nu: 0.25 });

const q = m.addElement(new FourNodeQuad({
  nodes: [n1, n2, n3, n4],      // 逆时针（CCW）4 个 Node 句柄
  material: mat,
  thickness: 1,                 // 可选，缺省 1（> 0）
  type: "PlaneStress",          // 可选，缺省 "PlaneStress"；或 "PlaneStrain"
}));

const t = m.addElement(new Tri31({
  nodes: [n1, n2, n3],          // 逆时针 3 个 Node 句柄
  material: mat, thickness: 2, type: "PlaneStrain",
}));
```

| 选项 | 说明 |
|---|---|
| `nodes` | 4（quad）/ 3（tri31）个 `Node` 句柄，按逆时针 CCW 编号 |
| `material` | `ElasticIsotropic`（连续体材料） |
| `thickness` | 可选，缺省 `1`（有限且 `> 0`） |
| `type` | 可选，`"PlaneStress"`（缺省）或 `"PlaneStrain"` |

- 要求模型 `ndm=2, ndf ≥ 2`；节点缺失 → `notFound`；顺时针 / 退化 / 重复节点 → `badArgs`。
- `FourNodeQuad`：双线性形函数 + 2×2 Gauss；`Tri31`：常应变三角形（单点积分）。
- 查询：`el.stress()` / `el.strain()` 返回各积分点 `[σ11, σ22, τ12]` / `[ε11, ε22, γ12]` 展平（quad 12 元，GP 顺序 `(−,−),(+,−),(+,+,),(−,+)`；tri31 3 元）；`el.force()` 返回全局节点力 `K_e d`。
- 体荷载 / 边荷载用 `p.eleLoad(el, {...})`（见[分析](analysis.md)）：
  `{ type: "bodyForce", values: [bx, by] }`（单位体积力）；`{ type: "surfaceLoad", edge, values: [tx, ty] }`
  （1-based 边号：quad 1..4 / tri31 1..3，局部节点 k→k+1 循环；全局面力，2D 乘厚度）。

## `SSPquad` — 2D 单点稳定化连续体

```js
import { ElasticIsotropic, SSPquad } from "fea.js";

const q = m.addElement(new SSPquad({
  nodes: [n1, n2, n3, n4],      // 逆时针 4 个 Node 句柄
  material: new ElasticIsotropic({ E: 1000, nu: 0.3 }),
  thickness: 1,                 // 可选，缺省 1（> 0）
  type: "PlaneStress",          // 可选，缺省 "PlaneStress"；或 "PlaneStrain"
}));
```

- 选项/校验与 `FourNodeQuad` 相同（`thickness` / `type` / 节点 CCW / 凹-翻转-退化校验）。
- 单点积分（中心）+ 沙漏稳定化（稳定化格式与 OpenSees `SSPquad` 一致）；
- `el.stress()` / `el.strain()` 各返回 3 元（单积分点 `[σ11, σ22, τ12]` / `[ε11, ε22, γ12]`）；
- `p.eleLoad` 支持 `bodyForce` 与 `surfaceLoad`（`edge` 1..4，或同义的 `face` 别名）。

## 3D 实体：`Brick` / `SSPbrick`

```js
import { ElasticIsotropic, Brick, SSPbrick } from "fea.js";

const mat = new ElasticIsotropic({ E: 100, nu: 0.25 });
const b = m.addElement(new Brick({
  nodes: [n1, n2, n3, n4, n5, n6, n7, n8],
  material: mat,
}));
const sb = m.addElement(new SSPbrick({ nodes: [n1, n2, n3, n4, n5, n6, n7, n8], material: mat }));
```

| 选项 | 说明 |
|---|---|
| `nodes` | 8 个 `Node` 句柄：底面 1-2-3-4 从 +z 俯视为逆时针、顶面 5-6-7-8 位于正上方 |
| `material` | `ElasticIsotropic`（3D 形式，6 分量 `[ε11,ε22,ε33,γ12,γ23,γ31]`） |

- 要求模型 `ndm=3, ndf ∈ 3..=6`；节点缺失 → `notFound`；顺时针 / 退化 / 重复节点 / 严重畸变（几何预检）→ `badArgs`。
- `Brick`：三线性等参 + 2×2×2 Gauss（8 个积分点，GP 顺序 ξ 外 / η 中 / ζ 内）；
  `stress()` / `strain()` 返回 48 元（8 GP × 6 分量）。
- `SSPbrick`：单点积分 + 增强假定应变稳定化；`stress()` / `strain()` 返回 6 元（单 GP）。
- `p.eleLoad`：`bodyForce`（`values: [bx, by, bz]`）；`surfaceLoad`（`face` 1..6 或同义的 `edge`；
  `values: [tx, ty, tz]` 全局坐标单位面积力，按面内 2×2 Gauss 积分）。面号：1 = z 底（1-2-3-4）、
  2 = z 顶（5-6-7-8）、3 = 1-2-6-5、4 = 2-3-7-6、5 = 3-4-8-7、6 = 4-1-5-8。
- 示例见[示例集合](examples.md)（Example 8.1 悬臂砖梁）。

## 壳：`ShellMITC4`

```js
import { ElasticMembranePlateSection, ShellMITC4 } from "fea.js";

const sec = new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
const sh = m.addElement(new ShellMITC4({
  nodes: [n1, n2, n3, n4],   // 4 个 Node 句柄，从局部 +z 看逆时针 1-2-3-4
  section: sec,              // 真实 ElasticMembranePlateSection 实例
}));
```

| 选项 | 说明 |
|---|---|
| `nodes` | 长度 4 的 `Node` 句柄数组（逐项校验：`instanceof` + 原型 getter，拒 `{__wbg_ptr:1,…}` 手写对象；重复节点 / 不存在 → `badArgs` / `notFound`） |
| `section` | `ElasticMembranePlateSection`（真实实例：`instanceof` + 原型 getter；手写对象/Proxy 伪造属性/其它类 → `badArgs`） |

- 要求模型 `ndm=3, ndf=6`（每节点 `[ux, uy, uz, rx, ry, rz]`）；节点顺序从局部 `+z` 看逆时针（顺时针凸四边形
  等价翻面接受）；局部坐标系 `ez = normalize(d13 × d24)`、`ex = normalize((p2−p1) − proj_ez)`、`ey = ez × ex`；
  翘曲四边形按平均平面投影。自交 / 凹 / 退化 / 非有限坐标 → `badArgs`；未知键 → `badArgs`。
- 公式要点：膜（平面应力）+ 板弯曲（Mindlin–Reissner）+ **MITC4 假定横向剪应变**（边中点 tying 点协变剪应变
  线性插值）+ 钻转稳定化；2×2 Gauss。剪切修正系数 `5/6`。
- 畸变四边形口径：矩形/平行四边形与标准 MITC4 一致；一般畸变四边形采用 **OpenSees 3.8 兼容的 `M` 变体**
  （与标准 Gauss 点 `J⁻¹` 不同：distorted `K22` 差 +7.255%），golden 以 OpenSees 3.8 为准。
- 查询：`sh.stress()` / `sh.strain()` 各 24 元 = 4 GP × 局部广义量：
  `stress = [N11, N22, N12, M11, M22, M12]`（膜合力 + 弯矩合力，每单位长度）；
  `strain = [ε11, ε22, γ12, κ11, κ22, κ12]`；`sh.force()` 24 元（全局节点力 `K d`）。
- 单元荷载：`bodyForce`（`[bx,by,bz]`，`h·∫Nᵀ b dA`）；`surfaceLoad`（整面，`[tx,ty,tz]`，`∫Nᵀ t dA`）——
  可省略 `edge`/`face`（默认整面 1）或写 `face: 1` / `edge: 1`；其他面号/同时给两者 → `badArgs`（见[分析](analysis.md)）。
- 边界：线弹性平壳小变形；不做壳质量、阻尼、几何非线性。示例见[示例集合](examples.md)（Example 7.1 曲面壳屋顶、壳剪力墙）。

## 几何变换对象（2D 梁柱）

```js
new Linear2D();   // 线性几何（默认）
new PDelta2D();   // 线性几何 + P-Δ 几何刚度（轴力对横向刚度/抗力的贡献）
```

`PDelta2D` 的效应 `∝ N·Δ/L`（用当前基本轴力 `N`）：几何刚度不含 `∂N/∂d` 项（与 OpenSees 的 `PDelta` 变换一致）。

## `ElasticBeamColumn2D`

```js
new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 100, I: 1, transform: new Linear2D() });
```

| 选项 | 说明 |
|---|---|
| `A`, `E`, `I` | 面积、弹性模量、截面惯性矩（均 `> 0`） |
| `transform` | `Linear2D`（省略时默认）或 `PDelta2D` |
| `rho` | 可选：质量密度（缺省 0）；总质量 `m = rho·A·L` |
| `consistent` | 可选：`true` = Euler–Bernoulli 一致质量（`m/420·[…]`）；缺省 `false` = 集中（平动 `m/2`、转动 0） |

局部刚度：轴向 `EA/L`、弯曲 `EI` 的标准 6×6 Euler–Bernoulli 刚度（`[ux, uy, rz]` × 2 端）；全局 `K = Tᵀ k T`。
带 `rho` 时单元质量矩阵同样 `Tᵀ m T` 到全局，进入时程分析的 `M`（`K_eff = K + a0·M + a1·C`）。

## `ElasticBeamColumn3D`

```js
new ElasticBeamColumn3D({
  i: n1, j: n2, A: 1, E: 29000, G: 11000, J: 1, Iy: 1, Iz: 1,
  transform: new Linear3D({ vecxz: [0, 0, 1] }),   // transform 可省略（默认 vecxz = [0, 0, 1]）
});
```

| 选项 | 说明 |
|---|---|
| `A`, `E`, `G`, `J`, `Iy`, `Iz` | 面积、弹性模量、剪切模量、扭转常数、绕局部 y / z 轴惯性矩（均 `> 0`） |
| `transform` | `new Linear3D({ vecxz? })`：`vecxz` 定义截面局部 x–z 平面的参考向量（默认 `[0, 0, 1]`）；必须非零、且不与杆轴平行，否则 `badArgs` |
| `rho` | 可选：质量密度（质量/体积，`≥ 0`，缺省 0）；总质量 `m = rho·A·L` |
| `consistent` | 可选：`true` = Euler–Bernoulli 一致质量（轴向 + xy / xz 两弯曲平面，无扭转/转动惯量项）；缺省 `false` = 集中（每节点平动 `m/2`、转动 0） |

12×12 局部刚度：轴向 `EA/L`、扭转 `GJ/L`、绕 z 轴弯曲（`EIz`）与绕 y 轴弯曲（`EIy`）；dof 顺序 `[ux, uy, uz, rx, ry, rz]` × 2 端。
带 `rho` 时局部集中/一致质量矩阵按 `T = diag(R, R, R, R)` 变换到全局（`Tᵀ M_l T`），进入时程分析的 `M`。
一致质量中 xz 平面弯曲（`uz ↔ ry`）的耦合项符号与 xy 平面（`uy ↔ rz`）相反（因 `ry = −duz/dx`）。

---

## 纤维截面：`FiberSection`

```js
const sec = new FiberSection({
  patches: [
    new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 10, nz: 1, material: conc }),
    new CircPatch({ nCirc: 8, nRad: 2, yCenter: 0, zCenter: 0, intRad: 0, extRad: 5, material: conc }),
  ],
  layers: [
    new StraightLayer({ n: 3, area: 0.6, y: 9, z: [-9, 0, 9], material: steel }),
    new StraightLayer({ n: 3, area: 0.6, y: -9, z: [-9, 0, 9], material: steel }),
  ],
});
```

截面对象是**规格**：放进 `ZeroLengthSection` / `DispBeamColumn2D` / `ForceBeamColumn2D` 时，内部会按需要复制多份独立状态。

### `RectPatch` — 矩形 patch

| 选项 | 说明 |
|---|---|
| `yI`, `zI`, `yJ`, `zJ` | 矩形范围（要求 `yJ > yI`、`zJ > zI`，有限数） |
| `ny`, `nz` | 两个方向的分格数（整数 `≥ 1`）；纤维位于各格中心，面积 = 格面积 |
| `material` | 任一单轴材料 |

### `CircPatch` — 圆形 / 圆环 patch

| 选项 | 说明 |
|---|---|
| `nCirc`, `nRad` | 周向、径向分格数（整数 `≥ 1`） |
| `yCenter`, `zCenter` | 圆心 |
| `intRad`, `extRad` | 内半径（可为 0）、外半径（`extRad > intRad ≥ 0`） |
| `material` | 任一单轴材料 |

### `StraightLayer` — 等面积纤维层

| 选项 | 说明 |
|---|---|
| `n` | 纤维根数 |
| `area` | 每根纤维面积（`> 0`） |
| `y`, `z` | 坐标：可以是**数（常数）**、**长度 `n` 的数组（逐一对应）**、或**长度 2 的数组（在两端间等分插值）** |
| `material` | 任一单轴材料 |

> 纤维截面以**面积形心**为参考轴；截面变形 `[ε0, κ]` → 纤维应变 `εᵢ = ε0 − κ·ŷᵢ`；`N = ΣσᵢAᵢ`，`M = −ΣσᵢAᵢŷᵢ`。

## `ZeroLengthSection`

```js
const sec = new FiberSection({ patches: [...], layers: [...] });
const el = m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: sec }));
```

两个节点通常重合（几何长度 0）。基本变形 = 节点位移差在 `(ux, rz)` 上：`[Δux, Δrz]` → 截面变形 `[ε0, κ]`；截面力 `[N, M]` 即 `basicForce()`。
`require ndm = 2, ndf = 3`；`i` 全固、`j` 只留 `rz`/`ux` 的常见布置就是「截面受轴力 + 弯矩」试验（如 moment–curvature）。

> 零长度单元**没有分布质量**（不接受 `rho` / `consistent` 选项）：惯性由节点质量 `node.mass(...)` 与相邻单元的质量提供。

## `DispBeamColumn2D` — 位移法纤维梁柱

```js
const el = m.addElement(new DispBeamColumn2D({
  i: n1, j: n2, section: sec,
  integration: new Lobatto({ points: 5 }),   // 可省略：默认 Legendre 3 点
  transform: new Linear2D(),                 // 可省略；或 new PDelta2D()
}));
```

沿杆长 `n` 个积分点，每点一份独立纤维截面。默认积分 `Legendre({ points: 3 })`。

| 选项 | 说明 |
|---|---|
| `integration` | `Legendre` / `Lobatto`（省略 = `Legendre({ points: 3 })`） |
| `transform` | `Linear2D`（省略时默认）或 `PDelta2D` |
| `rho` | 可选：质量密度（缺省 0）；总质量 `m = rho·area·L`，`area = Σ 纤维 A` |
| `consistent` | 可选：`true` = Euler–Bernoulli 一致质量；缺省 `false` = 集中（平动 `m/2`、转动 0） |

带 `rho` 时局部 6×6 质量矩阵与 `ElasticBeamColumn2D` 相同，全局 `Tᵀ M T`。`rho > 0` 需要截面面积已知（纤维截面自动取 `Σ 纤维 A`）。

## `ForceBeamColumn2D` — 力法纤维梁柱

```js
const el = m.addElement(new ForceBeamColumn2D({
  i: n1, j: n2, section: sec,
  integration: new Lobatto({ points: 5 }),   // 可省略：默认 Lobatto 3 点
  transform: new Linear2D(),                 // 可省略；或 new PDelta2D()
  rho: 0.02,                                 // 可选：质量密度；m = rho·area·L
  consistent: false,                         // 可选：false = 集中（缺省），true = 一致
}));
```

基于柔度（力插值）的纤维梁：单元内部对基本力 `[N, M_i, M_j]` 做状态确定迭代，天然满足杆内平衡。默认积分 `Lobatto({ points: 3 })`（力法惯例）。
质量选项与 `DispBeamColumn2D` 相同（局部 6×6 集中 / 一致矩阵同 `ElasticBeamColumn2D`，`m = rho·area·L`）。

## 积分规则：`Legendre` / `Lobatto`

```js
new Legendre({ points: 5 });   // Gauss–Legendre：points 1–5，默认 3
new Lobatto({ points: 5 });    // Gauss–Lobatto：points 2–5，默认 3
```

积分在归一化坐标 `ξ ∈ [0, 1]` 上进行、权重满足 `Σ w = 1`；`points` 越界或非整数 → `badArgs`。

---

## `TwoNodeLink` — 两节点连接单元

```js
import { TwoNodeLink, Elastic, Steel01 } from "fea.js";

const link = m.addElement(new TwoNodeLink({
  i: n1, j: n2,                       // 允许坐标重合（零长度连接）；i !== j
  materials: [new Elastic({ E: 1000 }), new Elastic({ E: 500 }), new Steel01({ Fy: 2, E: 100, b: 0.05 })],
  orientation: [0.6, 0.8],            // 可选：局部 x；缺省 j−i，重合 → [1,0] / [1,0,0]
  // vecxz: [0, 0, 1],                // 仅 3D：缺省 [0,0,1]，与 x 平行 → badArgs；2D 不接受
}));
```

| 选项 | 说明 |
|---|---|
| `i`, `j` | 两端 `Node` 句柄（`i !== j`，可坐标重合） |
| `materials` | 槽位数组（长度 `1..=ndf`，至少一个非 `null`；`null`/`undefined` = 该方向不耦合）：2D 槽 0/1/2 = 局部 x 平动 / y 平动 / 转动（`ndf=3`）；3D 槽 0..2 = x/y/z 平动、3..5 = rx/ry/rz 转动 |
| `orientation` | 可选，局部 x 向量（2D 2 分量 / 3D 3 分量，非零有限）；缺省 `j − i` 方向，节点重合回退 `[1,0]` / `[1,0,0]` |
| `vecxz` | 可选，仅 3D（2D 传入 → `badArgs`）：z 参考向量，缺省 `[0,0,1]`；局部 `z = normalize(vecxz − (vecxz·x)x)`、`y = z × x`；与解析出的 x 平行（含 3D 缺省方向沿 z + 缺省 `vecxz`）→ `badArgs` |

- 模型维度：2D `ndm=2, ndf=2|3`；3D `ndm=3, ndf=6`；其它 → `badArgs`。
- 2D 局部 y 恒为局部 x 逆时针 90°（与 `orientation` 的 y 分量无关）。
- 零长度连接语义：平动 `d_k = t_k·(u_j − u_i)`；3D 转动 `d_k = t_k·(θ_j − θ_i)`；2D 转动 `d_2 = rz_j − rz_i`；`q_k = σ_k(d_k)`；`K = Σ k_k b_k b_kᵀ`；i 端 `−q_k t_k`、j 端 `+q_k t_k`。节点坐标不重合时同样按零长度弹簧计算（不引入刚体臂/长度修正）。
- 查询：`force()` = `[f_i, f_j]`；`basicForce()` 长度 = 槽位数（空槽恒 0）；`basicDeformation()` 长度 = 槽位数（所有槽位保留几何投影，含空槽）；`axialForce()` 仅槽 0 有材料时可用；`stress()` / `strain()` / `sectionForce()` / `sectionDeformation()` 不支持（`unimplemented`）。
- 单元零质量、无几何非线性；支持静力各积分器、时程、`eigen`、recorder 与 `toJSON()/fromJSON()` / `saveBinary()/loadBinary()` 快照。
- 错误：`i === j`、空/全 `null`/超槽位、`orientation` 零/长度错、2D `vecxz`、`vecxz` 零/平行（含 3D 缺省方向沿 z + 缺省 `vecxz`）、未知键、非法材料 → `badArgs`；`orientation`/`vecxz` 含 `NaN`/±Infinity → `nonFinite`；失败不改状态。

## `CorotationalBeam2D` — 2D 共旋弹性梁（有限转动几何非线性）

```js
import { Model, CorotationalBeam2D } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 100, 0);
n1.fix("all");
const el = m.addElement(new CorotationalBeam2D({
  i: n1, j: n2, A: 10, E: 30000, I: 100,
  rho: 0.01, consistent: true,      // 可选：质量（缺省 rho=0、consistent=false 集中）
}));
// 便捷方法：m.addCorotBeam2d(n1, n2, 10, 30000, 100, 0.01, true)
```

| 选项 | 说明 |
|---|---|
| `i`, `j` | 两端 `Node` 句柄（`i !== j`，节点坐标不能重合；非 `Node` 句柄 → `badArgs`） |
| `A`, `E`, `I` | 面积 / 弹性模量 / 惯性矩，有限且 `> 0`（`NaN`/±Infinity → `nonFinite`） |
| `rho` | 可选，质量密度（缺省 `0` 无质量；`null`/`undefined` 视同缺省），有限且 `≥ 0`；`m = rho·A·L0` |
| `consistent` | 可选，`true` = 一致质量、`false`（缺省）= 集中质量（`null`/`undefined` 视同缺省）；基于初始构型 |

- 模型维度：`ndm=2, ndf=3`；其它 → `badArgs`。
- 共旋公式：初始弦 `L0, φ0`；当前弦 `Δ = Δ0 + (u2 − u1)`、`Ln = |Δ|`、`φ = atan2(Δ0x·Δy − Δ0y·Δx, Δ0x·Δx + Δ0y·Δy)`（相对弦转角主值，归一化到 `(−π, π]`）；基本变形 `v = [Ln − L0, θ1 − φ, θ2 − φ]`；基本刚度 `k_b` 用**初始** `L0`（`EA/L0`、`[4EI/L0, 2EI/L0; 2EI/L0, 4EI/L0]`）；`q = k_b v = [N, M1, M2]`（受拉为正）；`f = Bᵀ q`；精确一致切线 `K = Bᵀ k_b B + G`（几何项由 `q0`、`q1+q2` 与 `A2 = ∂²Ln/∂Δ²`、`B2 = ∂²φ/∂Δ²` 组成），与 `∂f/∂u` 中心差分一致。
- 查询：`force()` 6 元；`basicForce()` = `[N, M1, M2]`；`basicDeformation()` = `[Ln − L0, θ1 − φ, θ2 − φ]`；`axialForce()` = `N`；`stress()` / `strain()` / `sectionForce()` / `sectionDeformation()` 不支持（`unimplemented`）。
- 分析：静力 `LoadControl` 7 算法（`Linear` 一步切线解）、`DisplacementControl` 6 非线性算法、`ArcLength`（`NewtonRaphson`/`ModifiedNewton`）、`MinUnbalDispNorm`；时程 `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` / `ExplicitDifference`（显式需集中质量）；`eigen`、`modalDamping`、`responseSpectrum`；recorder `basicForce` / `basicDeformation` / `axialForce` + `component` + `envelopeRecorder`。大变形需 Newton 类算法。
- 错误：未知键、`A/E/I ≤ 0`、`rho < 0`、`consistent` 非布尔、`i === j`、节点重合、维度不符 → `badArgs`；`NaN`/±Infinity → `nonFinite`；失败不改状态。节点句柄按 `tag` 解析（目标模型存在同 tag 节点即接受；缺该 tag → 创建 `notFound`）；可选 `rho`/`consistent` 传 `null` 视同缺省（非数字字符串、负 `rho`、非布尔等仍 `badArgs`）。
- 快照：`toJSON()` / `saveBinary()` 保存 `{type:"CorotationalBeam2D", i, j, A, E, I, rho, consistent, state:{basicDeformation, basicForce, forceGlobal, cBasicDeformation, cBasicForce, cForceGlobal}}`；大变形中途恢复续算逐字节一致；旧快照兼容；畸形 → `badArgs`。
- 限制：仅 2D、线弹性、小应变；无塑性/纤维截面/分布荷载；弦角 `φ` 取相对弦转角主值（归一化到 `(−π, π]`；初始弦靠近 ±π 的刚体小转动不产生 2π 伪变形）；相对弦转角跨度达到 π 的跨半周卷曲不支持。

## `ElementRef` — 单元查询

```js
const el = m.addElement(new Truss({ i: n1, j: n2, A: 10, material: steel }));
el.tag;               // 自动分配的单元 tag
```

| 方法 | 返回 | 说明 |
|---|---|---|
| `tag` | `number` | 单元 tag |
| `axialForce()` | `number` | 轴力（受拉为正）。`Truss`：`N`；2D 梁：`basicForce()[0]`；`ElasticBeamColumn3D`：`−basicForce()[0]`（`basicForce` 为局部 12 元杆端力，`[0] = −N`） |
| `force()` | `Float64Array` | 单元全局节点力向量（长度 `2·ndf`）；`Truss` 为 `[−N·c; +N·c]` |
| `basicForce()` | `Float64Array` | 基本（自然）系统力：2D 梁 `[N, M_i, M_j]`；`ZeroLengthSection` `[N, M]`；`ElasticBeamColumn3D` 为局部 12 元杆端力。`Truss` 无此查询 → `unimplemented` |
| `basicDeformation()` | `Float64Array` | 基本变形：2D 梁 `[δ, θ_i′, θ_j′]`（`δ` = 轴向伸长）；`ZeroLengthSection` `[Δux, Δrz]` |
| `sectionForce()` | `Float64Array` | 纤维梁：各积分点 `[N_k, M_k]` 依次展平 `[N₀, M₀, N₁, M₁, …]`；其他单元 → `unimplemented` |
| `sectionDeformation()` | `Float64Array` | 纤维梁：各积分点 `[ε0_k, κ_k]` 展平；其他单元 → `unimplemented` |
| `stress()` | `Float64Array` | 连续体各 GP 应力展平：2D `[σ11,σ22,τ12]`（quad 12 元、tri31 3 元、SSPquad 3 元）；3D `[σ11,σ22,σ33,τ12,τ23,τ31]`（Brick 48 元、SSPbrick 6 元）；其他单元 → `unimplemented` |
| `strain()` | `Float64Array` | 连续体各 GP 应变展平：2D `[ε11,ε22,γ12]`；3D `[ε11,ε22,ε33,γ12,γ23,γ31]`（长度同上）；其他单元 → `unimplemented` |

- 所有查询读的是**最近一次成功提交**的状态；`a.run(...)` 失败回滚后查询值也回到上一收敛步。
- 查询不支持该单元类型时抛 `FeaError`，`code = "unimplemented"`（不返回 `null` / `undefined`）。
