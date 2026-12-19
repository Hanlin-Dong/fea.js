# API · 单元（`Truss` · `ElasticBeamColumn2D` · `DispBeamColumn2D` · `ZeroLengthSection` · `ElementRef`）

## `Truss` — 2D/3D 线弹性桁架单元

```js
new Truss({ i, j, A, material })
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `i` | `Node` | 起点节点（`addNode` 的返回值），必须属于同一个 `Model` |
| `j` | `Node` | 终点节点 |
| `A` | `number` | 截面面积，有限且 `> 0` |
| `material` | `Elastic` \| `Steel01` \| `Concrete01` | 单轴材料（`new Elastic({E})` / `new Steel01({Fy,E,b})` / `new Concrete01({...})`；按 `material.kind` 判别） |

**错误**：`A ≤ 0` → `badArgs`；`A` 为 `NaN`/`Inf` → `nonFinite`；`i`/`j` 不是 `Node` 句柄 → `badArgs`；
`material` 不是 `Elastic`/`Steel01`/`Concrete01`（或没有 `kind`）→ `badArgs`。非线性材料（`Steel01`）需配合 `NewtonRaphson`/`ModifiedNewton` 算法（`Linear` 算法只做一次求解，不能跟踪屈服）。
`addElement` 时若节点不存在 → `notFound`；若两节点重合（长度 0）→ 运行时 `badArgs`。

`Truss` 是**规格对象**（只存 `i.tag`、`j.tag`、`A`、`E`）；真正的单元在 `m.addElement(truss)` 时进入模型并拿到 tag。

## `ElasticBeamColumn2D` — 2D 弹性梁柱单元（**M2**）

```js
import { Model, ElasticBeamColumn2D, Linear2D } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });          // 2D 框架：每节点 [ux, uy, rz]
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 120, 0);
n1.fix("ux", "uy", "rz");

const el = m.addElement(new ElasticBeamColumn2D({
  i: n1, j: n2, A: 10, E: 30000, I: 100,
  transform: new Linear2D(),                       // 可省略 → 默认 Linear2D
}));
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `i` / `j` | `Node` | 端节点（不能重合） |
| `A` | `number` | 截面面积，`> 0` |
| `E` | `number` | 弹性模量，`> 0` |
| `I` | `number` | 截面惯性矩（`Iz`），`> 0` |
| `transform` | `Linear2D` | 几何变换；省略 = `Linear2D`。`PDelta2D` → `unimplemented`（M2 后段） |

**要求模型 `ndm = 2, ndf = 3`**（dof 顺序 `[ux, uy, rz]`）；否则 `addElement` → `badArgs`。
`A/E/I ≤ 0`、零长度 → `badArgs`；`NaN/Inf` → `nonFinite`；`transform` 未知 kind → `badArgs`；节点不存在 → `notFound`。

- Euler–Bernoulli 梁（无剪切变形、无几何非线性、无质量）；局部 6×6 刚度 + 坐标变换见
  [`docs/specs/M2-01-elastic-beam-2d.md`](../specs/M2-01-elastic-beam-2d.md)。
- 闭合解：悬臂端力 `P` → `uy = −PL³/3EI`、`θz = −PL²/2EI`；端弯矩 `M` → `θz = ML/EI`。

## `Linear2D` — 2D 线性几何变换

```js
new Linear2D()     // kind = "Linear2D"；无选项
```

局部坐标：x 轴沿 i→j，`c = dx/L`、`s = dy/L`；`T` 把全局 `[ux, uy, θz] × 2` 旋到局部。
`K_global = Tᵀ k_local T`。`PDelta2D`（几何刚度）→ M2 后段。

## 纤维截面规格（**M2-03**）

三种**纯 JS 数据类**（`build.mjs` facade；只存数据，字段在 `addElement` 时由 wasm 读取并校验）：

```js
import { Concrete01, Steel01, FiberSection, RectPatch, StraightLayer } from "fea.js";

const conc  = new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });

const sec = new FiberSection({
  patches: [new RectPatch({ yI: -12, zI: -12, yJ: 12, zJ: 12, ny: 10, nz: 1, material: conc })],
  layers: [
    new StraightLayer({ n: 3, area: 0.6, y: 9,  z: [-9, 0, 9], material: steel }),  // 顶层 3 根
    new StraightLayer({ n: 3, area: 0.6, y: -9, z: [-9, 0, 9], material: steel }),  // 底层 3 根
  ],
});
```

### `RectPatch({ yI, zI, yJ, zJ, ny, nz, material })`

矩形纤维 patch：`yJ > yI`、`zJ > zI`、`ny, nz` 为 `≥ 1` 的整数；展开 `ny×nz` 根纤维位于各格中心，
每根 `A = (yJ − yI)(zJ − zI)/(ny·nz)`。

### `CircPatch({ nCirc, nRad, yCenter, zCenter, intRad, extRad, material })`（**M2-04**）

圆/环形截面 patch（整圆）：`nCirc` 个角扇区 × `nRad` 个径向环带；每根纤维取**环形扇区精确面积与精确形心**
（`A = ½(r₁²−r₀²)Δθ`，`k = (2/3)(r₁³−r₀³)/(r₁²−r₀²)`，`y = yCenter + k(sin b − sin a)/Δθ`），共 `nCirc·nRad` 根纤维，
`ΣA = π(extRad² − intRad²)`。`nCirc, nRad ≥ 1` 整数；`0 ≤ intRad < extRad`；NaN → `nonFinite`；部分圆弧未支持。

```js
new CircPatch({ nCirc: 16, nRad: 8, yCenter: 0, zCenter: 0, intRad: 0, extRad: 12, material: conc });
```

### `StraightLayer({ n, area, y, z, material })`

直线排列纤维层：`n ≥ 1` 整数、`area > 0`；`y` 与 `z` 各自可以是
数（常数）· 长度 `n` 的数组（逐根坐标）· 长度 2 的数组（`n` 等分线性插值，OpenSees `layer straight` 端点式）。
两者须一致（任一长度 `n` 或 `2`；其余 → `badArgs`）。

### `FiberSection({ patches?, layers? })`

2D 纤维截面（**面积形心参考轴**）：`ŷᵢ = yᵢ − ΣAⱼyⱼ/ΣAⱼ`，`εᵢ = ε₀ − κ·ŷᵢ`；
`N = ΣσᵢAᵢ`，`M = −ΣσᵢAᵢŷᵢ`；切线 `[[ΣEtA, −ΣEtAŷ], [−ΣEtAŷ, ΣEtAŷ²]]`。
至少一根纤维（空 → `badArgs`）；未知 patch/layer `kind` → `badArgs`。
公式与验证见 [`docs/specs/M2-03-fiber-section-moment-curvature.md`](../specs/M2-03-fiber-section-moment-curvature.md) §2。

## `Legendre` / `Lobatto` — 梁积分规则（**M2-04**）

```js
new Legendre({ points: 3 })   // Gauss–Legendre；points ∈ 1..=5（省略 opts 默认 3）
new Lobatto({ points: 5 })    // Gauss–Lobatto（含两端点）；points ∈ 2..=5（省略 opts 默认 3）
```

| 规则 | 点数 | 代数精度 | 特点 |
|---|---|---|---|
| `Legendre` | 1..=5 | `2n − 1` | 无端节点；`DispBeamColumn2D` 默认（`Legendre 3`） |
| `Lobatto` | 2..=5 | `2n − 3` | 含 `ξ = 0, 1`（端弯矩最大处） |

`points` 非整数/越界 → `badArgs`；NaN → `nonFinite`。getters：`points`、`kind`。

## `DispBeamColumn2D` — 位移法纤维梁柱单元（**M2-04**）

```js
import { DispBeamColumn2D, Lobatto } from "fea.js";

const el = m.addElement(new DispBeamColumn2D({
  i: n1, j: n2, section: sec,                       // sec: FiberSection（见上）
  integration: new Lobatto({ points: 5 }),          // 可省略 → Legendre({ points: 3 })
  // transform: new Linear2D()                      // 仅 Linear2D；PDelta2D → unimplemented
}));
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `i` / `j` | `Node` | 端节点（不能重合；非 `Node` → `badArgs`） |
| `section` | `FiberSection` | 纤维截面原型：**按积分点数克隆**，每个积分点独立状态 |
| `integration` | `Legendre` \| `Lobatto` | 沿杆长积分规则；省略 = `Legendre({ points: 3 })` |
| `transform` | `Linear2D` | 可省略；其他 kind → `badArgs`（`PDelta2D` → `unimplemented`） |

**要求模型 `ndm = 2, ndf = 3`**；节点不存在 → `notFound`；零长度 / `i === j` → `badArgs`。

- 位移法 Euler–Bernoulli 纤维梁：基本变形 `q = [δ, θ_i', θ_j']`（同 `ElasticBeamColumn2D` 的基本系统）；
  积分点 `ξ` 处截面变形 `ε0 = δ/L`、`κ = [(6ξ−4)θ_i' + (6ξ−2)θ_j']/L`；
  `Q = [N, M_i, M_j] = L Σ w B(ξ)ᵀ s(ξ)`，`K_b = L Σ w B(ξ)ᵀ D(ξ) B(ξ)`，`K_g = Gᵀ K_b G`（`G = A·T`）。
  公式与验证见 [`docs/specs/M2-04-disp-beam-column-2d.md`](../specs/M2-04-disp-beam-column-2d.md)。
- `el.basicForce()` → `[N, M_i, M_j]`；`el.basicDeformation()` → `[δ, θ_i', θ_j']`；
  `el.sectionForce()` → `Float64Array(2·nIP)` = `[N0, M0, N1, M1, …]`；
  `el.sectionDeformation()` → `Float64Array(2·nIP)` = `[ε0_0, κ0, …]`；`el.axialForce()` = `N`。
- 退出/回滚：`Analysis.run` 失败时节点位移、各积分点截面/纤维状态、`time` 全部回到上一收敛步。
- 示例：`examples/pushover_column.js`（纤维柱侧向 pushover）。

## `ZeroLengthSection` — 零长度截面单元（**M2-03**）

```js
import { ZeroLengthSection } from "fea.js";

const el = m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: sec }));
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `i` / `j` | `Node` | 两个**重合**节点（`i ≠ j`，长度 0） |
| `section` | `FiberSection` | 纤维截面（见上） |

**要求模型 `ndm = 2, ndf = 3`**；激活 dof `(ux, rz)`：
`d = [Δux, Δrz] = [u_j − u_i]` → 截面 `[ε₀, κ]`；截面力 `[N, M]` → 节点力 `[−N, 0, −M, +N, 0, +M]`；
切线 `K = Bᵀ k_s B`（6×6）。`i == j` / 截面空 / 参数非法 → `badArgs`；NaN → `nonFinite`；节点不存在 → `notFound`。

- `el.basicForce()` = `[N, M]`；`el.basicDeformation()` = `[Δux, Δrz]`；
  `el.axialForce()` → `unimplemented`（用 `basicForce()[0]`）；`el.force()` = 6 维全局节点力。
- 通常与 `ConstantSeries` 轴压步 + `DisplacementControl`（见 api-analysis.md）一起做弯矩–曲率分析：
  `examples/moment_curvature.js`。

## `ElementRef` — 单元句柄

```js
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
e1.tag;               // 1（自动分配，按添加顺序 1,2,3…）
e1.axialForce();      // 43.93518887597903
const b = m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 10, E: 30000, I: 100 }));
b.force();            // Float64Array(6) 全局杆端力 = K_e d
b.basicForce();       // Float64Array(3) = [N, M_i, M_j]
b.basicDeformation(); // Float64Array(3) = [δ, θ_i', θ_j']
```

| 成员 | 单元 | 说明 |
|---|---|---|
| `el.tag` | 全部 | 单元 tag（number） |
| `el.axialForce()` | `Truss` / `ElasticBeamColumn2D` | 轴力，**受拉为正**；`ZeroLengthSection` → `unimplemented` |
| `el.force()` | 全部 | 全局节点力向量 `K_e·d`（`Float64Array`，长度 `2·ndf`） |
| `el.basicForce()` | 梁 / `ZeroLengthSection` | 梁 `[N, M_i, M_j]`；`ZeroLengthSection` `[N, M]`；`Truss` → `unimplemented` |
| `el.sectionForce()` | `DispBeamColumn2D`（M2-04） | 各积分点 `[N, M]` 展平 `[N0, M0, N1, M1, …]`；其他单元 → `unimplemented` |
| `el.sectionDeformation()` | `DispBeamColumn2D`（M2-04） | 各积分点 `[ε0, κ]` 展平；其他单元 → `unimplemented` |
| `el.basicDeformation()` | 梁 / `ZeroLengthSection` | 梁 `[δ, θ_i', θ_j']`；`ZeroLengthSection` `[Δux, Δrz]`；`Truss` → `unimplemented` |

> 为什么不是返回 `Truss` 本身？wasm 侧 `addElement(spec)` 会把规格 move 进模型，
> 无法再把同一对象返回给 JS；所以返回一个带 tag 的查询句柄。`Truss`/`ElasticBeamColumn2D` 规格对象本身可复用（同一个材料/面积用于别的单元）。

### `force()` / `basicForce()` 的读法（梁）

- `force()`：`[fxi, fyi, mzi, fxj, fyj, mzj]`（全局坐标），= `K_g d`；与 OpenSees `eleResponse(…, "force")` 一致。
- `basicForce()`：`N = (EA/L)·δ`（拉正），`M_i = (2EI/L)(2θ_i' + θ_j')`，`M_j = (2EI/L)(θ_i' + 2θ_j')`；
  其中 `δ = u_j' − u_i'`，`θ' = θ − ψ`，`ψ = (v_j' − v_i')/L`（弦转角）。
- 悬臂端力 `Fy = −10`（例）：`force() = [0, 10, 1200, 0, −10, 0]`，`basicForce() = [0, 1200, 0]`，
  `basicDeformation() = [0, 0.016, −0.008]`。

## 公式 · Truss（线弹性、小变形）

设 `c = (x_j − x_i)/L₀`（单位方向向量，`L₀ = ‖x_j − x_i‖`），`C = c cᵀ`：

```
        EA ⎡  C   −C ⎤
K_e = ──── ⎢         ⎥          (全局坐标，[u_i; u_j])
        L₀ ⎣ −C    C ⎦

N = (EA/L₀) · cᵀ(u_j − u_i)     受拉为正
```

- 单元只用前 `ndm` 个平动 dof（`ndf ≥ ndm`）；转动 dof 上刚度为 0。
- 无几何非线性（corotTruss 在 M2+）、无质量（动力在 M3）。

出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*, 4th ed. §3.2；
Bathe, *Finite Element Procedures* (1996) §3.3.2。推导与测试向量见
[`docs/specs/M1-01-truss-elastic-static.md`](../specs/M1-01-truss-elastic-static.md)。

## 符号约定核对

对 Example 1.1：1 号杆受拉 `+43.94`，2、3 号杆受压 `−57.55`、`−55.31`。

**`el.force()` 的读法（Truss）**：长度 `2·ndf`，前 `ndf` 个是 i 端、后 `ndf` 个是 j 端；
平动分量 = `[−N c_x, −N c_y, (−N c_z)]` / `[+N c_x, +N c_y, (+N c_z)]`。
i 端节点力 = 汇交于该节点的所有单元 i/j 端力之和；若该节点无外载，它就等于该节点反力
（Example 1.1 的 1 号节点 = golden `reactions["1"]`）。
