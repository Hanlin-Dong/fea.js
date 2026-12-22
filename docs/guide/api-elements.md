# API · 单元（`Truss` · `ElasticBeamColumn2D` · `ElasticBeamColumn3D` · `DispBeamColumn2D` · `ForceBeamColumn2D` · `ZeroLengthSection` · `TwoNodeLink` · `CorotationalBeam2D` · `FourNodeQuad` · `Tri31` · `SSPquad` · `Brick` · `SSPbrick` · `ShellMITC4` · `ElementRef`）

## `Truss` — 2D/3D 线弹性桁架单元

```js
new Truss({ i, j, A, material, rho?, consistent? })
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `i` | `Node` | 起点节点（`addNode` 的返回值），必须属于同一个 `Model` |
| `j` | `Node` | 终点节点 |
| `A` | `number` | 截面面积，有限且 `> 0` |
| `material` | `Elastic` \| `Steel01` \| … | 单轴材料（`new Elastic({E})` / `new Steel01({Fy,E,b})` / …；按 `material.kind` 判别） |
| `rho` | `number` | 可选（**M3-02**）：**质量密度**（质量/体积），有限、`≥ 0`，缺省 `0`（无质量）；总质量 `m = rho·A·L`（与 A 成正比）。OpenSees 的 `-rho` 是单位长度质量，换算 `rho_OpenSees = rho·A` |
| `consistent` | `boolean` | 可选（**M3-02**），缺省 `false` = 集中质量（每节点每平动 dof `m/2`，各向同性）；`true` = 一致质量（`m/6·[[2I, I],[I, 2I]]`） |

**错误**：`A ≤ 0` → `badArgs`；`A` 为 `NaN`/`Inf` → `nonFinite`；`i`/`j` 不是 `Node` 句柄 → `badArgs`；
`material` 不是合法材料（或没有 `kind`）→ `badArgs`；`rho < 0` / `consistent` 非布尔 / 未知选项键 → `badArgs`；`rho` NaN/Inf → `nonFinite`。非线性材料（`Steel01`）需配合 `NewtonRaphson`/`ModifiedNewton` 算法（`Linear` 算法只做一次求解，不能跟踪屈服）。
`addElement` 时若节点不存在 → `notFound`；若两节点重合（长度 0）→ 运行时 `badArgs`。

`Truss` 是**规格对象**（只存 `i.tag`、`j.tag`、`A`、`E`、`rho`、`consistent`）；真正的单元在 `m.addElement(truss)` 时进入模型并拿到 tag。
质量（M3-02）：`rho > 0` 时在时程分析里贡献单元质量矩阵 `M_e`（集中/一致，见 `docs/specs/M3-02-element-mass.md`）。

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
| `transform` | `Linear2D` \| `PDelta2D` | 几何变换；省略 = `Linear2D`。`PDelta2D` → P-Δ 几何刚度（M2-05b，见下） |
| `rho` | `number` | 可选（**M3-02**）：**质量密度**，缺省 `0`；总质量 `m = rho·A·L`（与 A 成正比；OpenSees `-mass` 是单位长度质量 → `rho_OpenSees = rho·A`） |
| `consistent` | `boolean` | 可选（**M3-02**），缺省 `false` = 集中（平动 `m/2`、转动 0）；`true` = Euler–Bernoulli 一致质量 `m/420·[…]`（无转动惯量项） |

**要求模型 `ndm = 2, ndf = 3`**（dof 顺序 `[ux, uy, rz]`）；否则 `addElement` → `badArgs`。
`A/E/I ≤ 0`、零长度 → `badArgs`；`NaN/Inf` → `nonFinite`；`transform` 未知 kind → `badArgs`；节点不存在 → `notFound`。

- Euler–Bernoulli 梁（无剪切变形、无几何非线性）；`rho > 0` 时含单元质量（M3-02；集中/一致，`Tᵀ M T`）；局部 6×6 刚度 + 坐标变换见
  [`docs/specs/M2-01-elastic-beam-2d.md`](../specs/M2-01-elastic-beam-2d.md)。
- 闭合解：悬臂端力 `P` → `uy = −PL³/3EI`、`θz = −PL²/2EI`；端弯矩 `M` → `θz = ML/EI`。

## `Linear2D` — 2D 线性几何变换

```js
new Linear2D()     // kind = "Linear2D"；无选项
```

局部坐标：x 轴沿 i→j，`c = dx/L`、`s = dy/L`；`T` 把全局 `[ux, uy, θz] × 2` 旋到局部。
`K_global = Tᵀ k_local T`。

## `PDelta2D` — 2D P-Δ 几何变换（**M2-05b**）

```js
import { PDelta2D } from "fea.js";
new PDelta2D()     // kind = "PDelta2D"；无选项
```

传给 `ElasticBeamColumn2D` / `DispBeamColumn2D` / `ForceBeamColumn2D` 的 `transform`：`new PDelta2D()`（省略或 `new Linear2D()` = 线性）。
基本系统与 `Linear2D` **完全相同**（小位移、未变形构形平衡）；在此基础上追加（`N` = 基本轴力，拉为正；`L` 杆长；
`Δ = h·d = v_j' − v_i'` 局部横向相对位移；`h = [s, −c, 0, −s, c, 0]`，全局 dof 序 `[u_i, v_i, θ_i, u_j, v_j, θ_j]`）：

```
f_global += (N/L)·Δ·h
K_global += (N/L)·h·hᵀ
```

受压 `N < 0` 几何软化（侧向刚度减小），受拉硬化。竖柱（`c=0, s=1`）解析核对：侧向刚度 `3EI/L³ + N/L`
（例：`3EI/L³ = 9`、`N/L = −0.8` → 位移放大 `9/8.2 = 1.097561`；见 `examples/pdelta_column.js`）。
`N` 取当前基本轴力（`ElasticBeamColumn2D`：`EA/L·δ`；`DispBeamColumn2D`：`q[0]`；`ForceBeamColumn2D`：收敛的 `Q[0]`）。
与 OpenSees 一致：切线不含 `∂N/∂d` 项。验证：`tests/golden/L2_pdelta.json`（3 种单元 × 2 变换 全字段对拍），
详见 [`docs/specs/M2-05b-force-beam-and-pdelta.md`](../specs/M2-05b-force-beam-and-pdelta.md) §2。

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
  // transform: new Linear2D()                      // 可省略；或 new PDelta2D()（M2-05b）
}));
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `i` / `j` | `Node` | 端节点（不能重合；非 `Node` → `badArgs`） |
| `section` | `FiberSection` | 纤维截面原型：**按积分点数克隆**，每个积分点独立状态 |
| `integration` | `Legendre` \| `Lobatto` | 沿杆长积分规则；省略 = `Legendre({ points: 3 })` |
| `transform` | `Linear2D` \| `PDelta2D` | 可省略（= `Linear2D`）；其他 kind → `badArgs` |
| `rho` | `number` | 可选（**M3-07**）：**质量密度**，缺省 `0`（无质量）；总质量 `m = rho·area·L`，`area = Σ 纤维 A` |
| `consistent` | `boolean` | 可选（**M3-07**），缺省 `false` = 集中（平动 `m/2`、转动 0）；`true` = Euler–Bernoulli 一致质量 `m/420·[…]` |

**要求模型 `ndm = 2, ndf = 3`**；节点不存在 → `notFound`；零长度 / `i === j` → `badArgs`。`rho < 0` / `consistent` 非布尔 / 未知选项键（构造器）→ `badArgs`；`rho` NaN/Inf → `nonFinite`。
`rho > 0` 且截面未知面积（`Section2D::area() == None`）→ `badArgs`（`FiberSection` 面积已知 = `Σ 纤维 A`）；`rho = 0` 始终允许。
质量矩阵局部 6×6 与 `ElasticBeamColumn2D` 相同（`m = rho·area·L`），全局 `Tᵀ M T`；golden：`tests/golden/L3_element_mass_completion.json`（`disp_beam2d_lumped` / `disp_beam2d_consistent`）。

- 位移法 Euler–Bernoulli 纤维梁：基本变形 `q = [δ, θ_i', θ_j']`（同 `ElasticBeamColumn2D` 的基本系统）；
  积分点 `ξ` 处截面变形 `ε0 = δ/L`、`κ = [(6ξ−4)θ_i' + (6ξ−2)θ_j']/L`；
  `Q = [N, M_i, M_j] = L Σ w B(ξ)ᵀ s(ξ)`，`K_b = L Σ w B(ξ)ᵀ D(ξ) B(ξ)`，`K_g = Gᵀ K_b G`（`G = A·T`）。
  公式与验证见 [`docs/specs/M2-04-disp-beam-column-2d.md`](../specs/M2-04-disp-beam-column-2d.md)。
- `el.basicForce()` → `[N, M_i, M_j]`；`el.basicDeformation()` → `[δ, θ_i', θ_j']`；
  `el.sectionForce()` → `Float64Array(2·nIP)` = `[N0, M0, N1, M1, …]`；
  `el.sectionDeformation()` → `Float64Array(2·nIP)` = `[ε0_0, κ0, …]`；`el.axialForce()` = `N`。
- 退出/回滚：`Analysis.run` 失败时节点位移、各积分点截面/纤维状态、`time` 全部回到上一收敛步。
- 示例：`examples/pushover_column.js`（纤维柱侧向 pushover）。

## `ForceBeamColumn2D` — 力法（柔度法）纤维梁柱单元（**M2-05b**）

```js
import { ForceBeamColumn2D, Lobatto, PDelta2D } from "fea.js";

const el = m.addElement(new ForceBeamColumn2D({
  i: n1, j: n2, section: sec,                       // sec: FiberSection（按积分点数克隆）
  integration: new Lobatto({ points: 5 }),          // 可省略 → Lobatto({ points: 3 })
  // transform: new PDelta2D()                      // 可省略（Linear2D）
}));
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `i` / `j` | `Node` | 端节点（不能重合；非 `Node` → `badArgs`） |
| `section` | `FiberSection` | 纤维截面原型：按积分点数克隆，每点独立状态 |
| `integration` | `Legendre` \| `Lobatto` | 省略 = **`Lobatto({ points: 3 })`**（与 `DispBeamColumn2D` 的 `Legendre 3` 缺省不同） |
| `transform` | `Linear2D` \| `PDelta2D` | 可省略（= `Linear2D`） |
| `rho` | `number` | 可选（**M3-07**）：**质量密度**，缺省 `0`（无质量）；`m = rho·area·L`，`area = Σ 纤维 A` |
| `consistent` | `boolean` | 可选（**M3-07**），缺省 `false` = 集中；`true` = Euler–Bernoulli 一致质量（与 `DispBeamColumn2D` / `ElasticBeamColumn2D` 同矩阵；OpenSees 3.8 的 `forceBeamColumn -cMass` 被忽略 → fea.js 不跟随，按统一约定支持） |

**要求 `ndm = 2, ndf = 3`**；`i === j` / 零长度 / 点数越界 → `badArgs`；缺节点 → `notFound`；`rho < 0` / `consistent` 非布尔 / 未知选项键 → `badArgs`；`rho` NaN/Inf → `nonFinite`；`rho > 0` 且截面未知面积 → `badArgs`。
golden：`tests/golden/L3_element_mass_completion.json`（`force_beam2d_lumped`）。

- **力法**：基本未知量 = 基本力 `Q = [N, M_i, M_j]`；截面力由**平衡插值**严格给出
  `N_s(ξ) = N`、`M_s(ξ) = −(1−ξ)·M_i + ξ·M_j`（`s(ξ) = b(ξ)·Q`，`b = [[1,0,0],[0,−(1−ξ),ξ]]`）；
  每个积分点的截面变形 `e = [ε0, κ]` 由截面本构**反解** `s(e) = b(ξ)Q`（逐点 Newton）。
- **单元状态确定**（`update` 内）：解相容方程 `g(Q) = L·Σ w bᵀ e_k(Q) − q = 0`（`q = [δ, θ_i', θ_j']`），
  Newton 方向 `ΔQ = F⁻¹ g`、`F = L·Σ w bᵀ f_k b`（`f_k = D_k⁻¹`），配**初值预测** `Q₀ = Q_c + K_b,c (q − q_c)`
  与 **Armijo 回溯线搜索**；收敛 `‖g‖₂ ≤ 1e−13·(1+‖q‖₂)`（≤ 60 次）。
  收敛后 `K_b = F⁻¹`、`f = GᵀQ`、`K = Gᵀ K_b G`（`G = A·T` 同位移法）。
- 查询：`el.basicForce()` = `[N, M_i, M_j]`；`el.basicDeformation()` = `[δ, θ_i', θ_j']`；
  `el.sectionForce()` = `[N0, M0, …, N_{n−1}, M_{n−1}]`；`el.sectionDeformation()` = `[ε0_0, κ_0, …]`；`el.axialForce()` = `N`。
- 错误：截面切线奇异 → `singular`（stage `sectionTangent`）；柔度奇异 → `singular`（`flexibility`）；
  内迭代不收敛 → `convergence`（test `stateDetermination` / `sectionInverse`）；失败时 `Analysis.run` 回滚到上一收敛步。
- 与 `DispBeamColumn2D` 的差别：力法严格满足单元内平衡（截面力由 `Q` 插值），柔度积分对弹性/软化更精确；
  代价是 `update` 内有内迭代。OpenSees 力法在混凝土软化段（`Concrete01` pushover）自身难收敛（约 u≈3.7 处失败），
  golden 改用全钢 `Steel01` 截面：`tests/golden/L2_force_beam.json`（Lobatto 5 / Legendre 5 两规则，80 步）。
- 示例：`examples/force_beam_pushover.js`；公式/验证见
  [`docs/specs/M2-05b-force-beam-and-pdelta.md`](../specs/M2-05b-force-beam-and-pdelta.md) §1。

## `Linear3D` — 3D 线性几何变换（**M2-06**）

```js
import { Linear3D } from "fea.js";
new Linear3D()                      // vecxz 缺省 [0, 0, 1]
new Linear3D({ vecxz: [1, 2, 3] })  // 3 分量；非零有限、不与杆轴平行
```

`x = (p_j − p_i)/L`；`z = normalize(vecxz − (vecxz·x)x)`；`y = z × x`；`R = [x; y; z]`（行 = 局部轴在全局分量）；
`T = diag(R, R, R, R)`（12×12）。`d_local = T d_global`、`f_global = Tᵀ f_local`、`K_global = Tᵀ k T`。与 OpenSees
`geomTransf('Linear', tag, vecxz…)` 语义一致。getters：`kind = "Linear3D"`、`vecxz`（Float64Array，3 元）。
`vecxz` 零向量 / 长度非 3 → `badArgs`；NaN/Inf → `nonFinite`。

## `ElasticBeamColumn3D` — 3D 弹性梁柱单元（**M2-06**）

```js
import { ElasticBeamColumn3D, Linear3D } from "fea.js";

const m = new Model({ ndm: 3, ndf: 6 });      // 3D：每节点 [ux, uy, uz, rx, ry, rz]
const n1 = m.addNode(1, 0, 0, 0);
const n2 = m.addNode(2, 0, 0, 100);
const col = m.addElement(new ElasticBeamColumn3D({
  i: n1, j: n2, A: 10, E: 30000, G: 12000, J: 50, Iy: 60, Iz: 100,
  transform: new Linear3D({ vecxz: [1, 0, 0] }),    // 可省略 → Linear3D 缺省 vecxz=[0,0,1]
}));
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `i` / `j` | `Node` | 端节点（不能重合；非 `Node` → `badArgs`） |
| `A, E, G, J, Iy, Iz` | `number` | 面积 · 弹性模量 · 剪切模量 · 扭转常数 · 绕局部 y / z 惯性矩（`> 0`） |
| `transform` | `Linear3D` | 可省略；其他 kind → `badArgs` |
| `rho` | `number` | 可选（**M3-07**）：**质量密度**，缺省 `0`（无质量）；总质量 `m = rho·A·L`（OpenSees `-mass` 是单位长度质量 → `rho_OpenSees = rho·A`） |
| `consistent` | `boolean` | 可选（**M3-07**），缺省 `false` = 集中（每节点平动 `m/2`、转动 0）；`true` = Euler–Bernoulli 一致质量（轴向 + xy / xz 两平面 `m/420·[…]`，无扭转/转动惯量项；xz 平面 `w↔θy` 耦合反号） |

**要求模型 `ndm = 3, ndf = 6`**（否则 `addElement` → `badArgs`）；零长度 / `i === j` / 参数 `≤ 0` / `vecxz` 平行杆轴 → `badArgs`；
NaN/Inf → `nonFinite`；节点不存在 → `notFound`；`rho < 0` / `consistent` 非布尔 / 未知选项键 → `badArgs`；`rho` NaN/Inf → `nonFinite`。

- 局部 dof 序 `[u1,v1,w1,θx1,θy1,θz1,u2,v2,w2,θx2,θy2,θz2]`；`EA/L`（轴向）· `GJ/L`（扭转）· 绕 z 弯曲 `EIz` 的
  4×4 块（v,θz）· 绕 y 弯曲 `EIy` 的 4×4 块（w,θy，交叉项符号与前者相反）；标准 3D Euler–Bernoulli 刚度。
- 质量（**M3-07**）：`rho > 0` 时贡献单元质量矩阵 `M_e`；局部集中/一致矩阵按同一套 `T = diag(R,R,R,R)` 做 `Tᵀ M_l T` 到全局；详见
  [`docs/specs/M3-07-element-mass-completion.md`](../specs/M3-07-element-mass-completion.md)。getters：`rho`、`consistent`。
- 查询：`el.basicForce()` = 局部杆端力 12 元（= OpenSees `localForce`，`[0] = −N`）；`el.basicDeformation()` = 局部变形 12 元；
  `el.force()` = 全局杆端力 12 元；`el.axialForce()` = −`basicForce()[0]`（拉正）。
- golden：`tests/golden/L2_beam3d.json`（`cantilever` / `inclined`(vecxz=[1,2,3]) / `frame3d` 三杆刚架，rtol 1e-9）；质量：`tests/golden/L3_element_mass_completion.json`（`beam3d_lumped` / `beam3d_consistent` / `beam3d_consistent_fz` / `beam3d_consistent_inclined`）。
- 示例：`examples/beam3d_frame.js`；公式/验证见 [`docs/specs/M2-06-elastic-beam-3d.md`](../specs/M2-06-elastic-beam-3d.md)。
- **未做（backlog）**：3D `PDelta` 变换、纤维 3D 梁（`DispBeamColumn3D` 等）。
- `ElementRef`：`basicForce/basicDeformation/force/axialForce` 对 3D 单元返回 12 元（同 2D 梁的接口）。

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
- **无分布质量**（零长度单元，设计如此）：不接受 `rho` / `consistent` 选项（白名单 → `badArgs`）；惯性由节点质量
  （`Node.mass`）与相邻单元质量提供。
- 通常与 `ConstantSeries` 轴压步 + `DisplacementControl`（见 api-analysis.md）一起做弯矩–曲率分析：
  `examples/moment_curvature.js`。

## `FourNodeQuad` / `Tri31` — 2D 连续体单元（**M4-01**）

```js
import { ElasticIsotropic, FourNodeQuad, Tri31 } from "fea.js";

const mat = new ElasticIsotropic({ E: 1000, nu: 0.25 });
const q = m.addElement(new FourNodeQuad({
  nodes: [n1, n2, n3, n4],     // 逆时针（CCW）4 个 Node 句柄
  material: mat,
  thickness: 1,                // 可选，缺省 1（> 0）
  type: "PlaneStress",         // 可选，缺省 "PlaneStress"；或 "PlaneStrain"
}));
const t = m.addElement(new Tri31({
  nodes: [n1, n2, n3],         // 逆时针 3 个 Node 句柄
  material: mat, thickness: 2, type: "PlaneStrain",
}));
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `nodes` | `Node[]` | 4（quad）/ 3（tri31）个 `Node` 句柄，按逆时针 CCW 编号；逐项校验（拒裸对象） |
| `material` | `ElasticIsotropic` | 连续体材料（按 `material.kind` 判别；单元构造时按 GP 克隆独立状态） |
| `thickness` | `number` | 可选，缺省 `1`；有限且 `> 0` |
| `type` | `"PlaneStress"` \| `"PlaneStrain"` | 可选，缺省 `"PlaneStress"` |

**要求模型 `ndm = 2, ndf ≥ 2`**；节点不存在 → `notFound`；节点 tag 重复 / 顺时针 / 退化
（quad `detJ ≤ 0`、tri `2A ≤ 0`）→ `badArgs`；未知键 / 非法 `type` / `thickness ≤ 0` → `badArgs`；
NaN/Inf → `nonFinite`。

- `FourNodeQuad`：4 节点等参（双线性形函数）+ 2×2 Gauss；`K = t Σ detJ BᵀDB`、`f_int = t Σ detJ Bᵀσ`；
  GP 顺序 `(−,−),(+,−),(+,+),(−,+)`。
- `Tri31`：3 节点常应变三角形（单点积分）；`K = t·A·BᵀDB`、`f_int = t·A·Bᵀσ`。
- 应力/应变（工程剪应变）：`el.stress()` = 各 GP `[σ11, σ22, τ12]` 展平（quad 12 元 / tri 3 元）；
  `el.strain()` = 各 GP `[ε11, ε22, γ12]` 展平（quad 12 元 / tri 3 元）；`el.force()` = 全局节点力 `K_e d`
  （quad 8 元 / tri 6 元）。
- 体荷载 / 边荷载用 `p.eleLoad(elRef, {...})`（`bodyForce` 单位体积力 / `surfaceLoad` 逐边全局面力，
  2D 乘厚度；见 [api-analysis.md](api-analysis.md)）。`eleLoad` 换算为等价节点荷载追加到该 Plain 模式，
  与 `nodalLoad` 同样参与 `load_factor · series.factor_at(t)`、`loadConst`、`setTime`、`DisplacementControl`。
- 公式与验证见 [`docs/specs/M4-01-ndmaterial-2d-continuum.md`](../specs/M4-01-ndmaterial-2d-continuum.md)；
  golden `tests/golden/L4_continuum_2d.json`（Example 6.1 + 体/边荷载 + Tri31 共 9 case）；
  示例 `examples/example6_1_solid_beam.js` / `examples/continuum_eleload.js`。

## `SSPquad` — 2D 单点稳定化连续体单元（**M4-02**）

```js
import { ElasticIsotropic, SSPquad } from "fea.js";
const q = m.addElement(new SSPquad({
  nodes: [n1, n2, n3, n4],     // 逆时针 4 个 Node 句柄
  material: new ElasticIsotropic({ E: 1000, nu: 0.3 }),
  thickness: 1,                // 可选，缺省 1（> 0）
  type: "PlaneStress",         // 可选，缺省 "PlaneStress"；或 "PlaneStrain"
}));
```

- 选项/校验与 `FourNodeQuad` 相同（`nodes` 4 个、`material`、`thickness`、`type`、几何校验、错误码）；
  要求 `ndm=2, ndf ∈ 2..=6`。
- 单点积分（中心）+ 沙漏稳定化（OpenSees `SSPquad` 同款格式；稳定化向量
  `γ_i = ¼(s_i − h_x ∂N_i/∂x − h_y ∂N_i/∂y)`，`K = K_stab + 4 J₀ t Mmemᵀ D Mmem`）。
- 查询：`el.stress()` / `el.strain()` 各 3 元（单 GP）；`el.force()` 8 元；`p.eleLoad` 支持
  `bodyForce`（`[bx,by]`）与 `surfaceLoad`（`edge 1..4` 或 `face` 别名）。
- 公式与验证见 [`docs/specs/M4-02-3d-solid-ssp.md`](../specs/M4-02-3d-solid-ssp.md)；
  示例 `examples/continuum_3d_eleload.js`。

## `Brick` / `SSPbrick` — 3D 实体单元（**M4-02**）

```js
import { ElasticIsotropic, Brick, SSPbrick } from "fea.js";
const mat = new ElasticIsotropic({ E: 100, nu: 0.25 });
const b = m.addElement(new Brick({
  nodes: [n1, n2, n3, n4, n5, n6, n7, n8],   // 底面 1-2-3-4（+z 看逆时针），顶面 5-6-7-8 正上方
  material: mat,
}));
const sb = m.addElement(new SSPbrick({ nodes: [n1, n2, n3, n4, n5, n6, n7, n8], material: mat }));
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `nodes` | `Node[]` | 8 个 `Node` 句柄（标准 hex8 顺序：底面 CCW、顶面对应正上方）；逐项校验 |
| `material` | `ElasticIsotropic` | 连续体材料（按 `ThreeD` 形式克隆：`Brick` 8 GP / `SSPbrick` 单 GP） |

**要求模型 `ndm = 3, ndf ∈ 3..=6`**；节点不存在 → `notFound`；节点 tag 重复 / 顺时针 / 退化 /
非凸（`addElement` 预检：27 点规则格 + 8 Gauss 点 + 9³ 加密网格采样 `detJ ≤ 0`；不保证任意内部点）→ `badArgs`；未知键 / 材料非 `ElasticIsotropic` → `badArgs`。

- `Brick`：8 节点三线性等参 + 2×2×2 Gauss（与 OpenSees `stdBrick` 一致）；`stress()`/`strain()`
  各 48 元（8 GP × `[σ11,σ22,σ33,τ12,τ23,τ31]` / `[ε11,ε22,ε33,γ12,γ23,γ31]`，工程剪应变）。
- `SSPbrick`：单点积分 + 增强假定应变稳定化（与 OpenSees `SSPbrick` 一致）；`stress()`/`strain()`
  各 6 元；`force()` 24 元。
- `p.eleLoad` 支持 `bodyForce`（`[bx,by,bz]`）与 `surfaceLoad`（`face 1..6` 或 `edge` 别名）：
  面号 1 = z 底、2 = z 顶、3/4/5/6 = 各侧面（详见 [api-analysis.md](api-analysis.md)）；
  面荷载为全局坐标单位面积力，按面内 2×2 Gauss 积分。
- 公式与验证见 [`docs/specs/M4-02-3d-solid-ssp.md`](../specs/M4-02-3d-solid-ssp.md)；
  golden `tests/golden/L4_continuum_3d.json`（Example 8.1 + Brick/SSPbrick/SSPquad 共 9 case）；
  示例 `examples/example8_1_brick_cantilever.js` / `examples/continuum_3d_eleload.js`。

## `ShellMITC4` — 4 节点 MITC4 平壳单元（**M4-03**）

```js
import { ElasticMembranePlateSection, ShellMITC4 } from "fea.js";
const sec = new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
const sh = m3.addElement(new ShellMITC4({
  nodes: [n1, n2, n3, n4],   // 4 个 Node 句柄，按逆时针（从局部 +z 看）1-2-3-4
  section: sec,              // 真实 ElasticMembranePlateSection 实例
}));
// 等价：m3.addShellMITC4(new ShellMITC4({ nodes, section: sec }))
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `nodes` | `Node[]` | 长度 4 的 `Node` 句柄数组（逐项校验：`instanceof` 注册类 `Node` + 原型 getter 取 tag，拒裸 tag / `{__wbg_ptr:1,…}` 鸭子对象；重复节点 → `badArgs`） |
| `section` | `ElasticMembranePlateSection` | 壳截面（校验真实 wasm 实例：`instanceof` 注册类 + 原型 getter 取 `E/nu/h`，拒手写鸭子对象 / Proxy 伪造属性 / 其他 wasm 类） |

**要求模型 `ndm = 3, ndf = 6`**（每节点 `[ux,uy,uz,rx,ry,rz]`；否则 `badArgs`）；节点不存在 → `notFound`；
节点 tag 重复 / 非有限坐标 / 投影 Jacobian 非正（自交、凹、退化）→ `badArgs`（顺时针凸四边形等价翻面接受）；未知键 → `badArgs`；
`kind = "ShellMITC4"`；`m.addElement({kind:"ShellMITC4"})` 非真实实例 → `FeaError("badArgs")`。

- 平壳 = 膜（平面应力）+ Mindlin–Reissner 板弯曲 + **MITC4 假定横向剪应变**（Bathe & Dvorkin 1985；
  4 条边中点 tying 点协变剪应变插值）+ 钻转稳定化；2×2 Gauss（GP 顺序 `(−,−),(+,−),(+,+),(−,+)`）。
- **畸变四边形口径**：矩形/平行四边形与标准 MITC4（Gauss 点 `M = J⁻¹`）一致；一般畸变四边形采用
  **OpenSees 3.8 兼容的 `M` 变体**（中心 Jacobian 行方向 + Gauss 点切向模长缩放；与标准 `J⁻¹` 不同：
  例 distorted `K22` 28.26999 vs 26.35766，+7.255%）；golden 以 OpenSees 3.8 为准，不提供标准 `J⁻¹` 模式。
- 局部坐标系由 4 节点坐标构造：`ez = normalize(d13 × d24)`，`ex = normalize((p2−p1) − proj_ez)`，
  `ey = ez × ex`；翘曲四边形按平均平面投影（忽略节点局部 z 偏移，与 OpenSees 3.8 提取刚度一致）。
- 查询：`sh.stress()` / `sh.strain()` 各 24 元 = 4 GP × 局部广义量：
  `stress = [N11, N22, N12, M11, M22, M12]`（膜内力合力 + 弯矩合力，每单位长度）；
  `strain = [ε11, ε22, γ12, κ11, κ22, κ12]`（膜应变 + 板曲率）；`sh.force()` 24 元（全局节点力 `K d`）。
  未求解前为 24 个 0；应力不含横向剪力 Q（OpenSees 3.8 壳 `stress/strain` 为空，fea.js 为自洽定义，见 spec §3.4）。
- `p.eleLoad`：`bodyForce`（`[bx,by,bz]`，`h·∫Nᵀ b dA`）与整面 `surfaceLoad`（`[tx,ty,tz]`，`∫Nᵀ t dA`）；
  对 `ShellMITC4` 可省略 `edge/face`（默认整面 1）或显式 `face:1` / `edge:1`，两者同时给 → `badArgs`，
  其他面号 → `badArgs`（详见 [api-analysis.md](api-analysis.md)）。
- 公式与验证见 [`docs/specs/M4-03-shell-mitc4-rigid-diaphragm.md`](../specs/M4-03-shell-mitc4-rigid-diaphragm.md)；
  golden `tests/golden/L4_shell.json`（8 case：Example 7.1、板弯曲、膜 patch、竖直壳、面/体荷载、隔板剪力墙、
  畸变、翘曲）；示例 `examples/example7_1_shell.js`、`examples/shell_wall_diaphragm.js`。
- 边界：仅线弹性平壳小变形；不做壳质量/阻尼/几何非线性；几何校验采样（4 角点 + 4 Gauss 点），不声称任意内部点。
- 句柄校验：`nodes`/`section` 依 `fea.js` 入口登记的类做 `instanceof` + 原型 getter 取值；**不要直接
  import 底层 `dist/wasm-*/feajs_wasm.js`**（未登记时句柄全被拒）。JS 层非安全边界。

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
| `el.axialForce()` | `Truss` / `ElasticBeamColumn2D` / `DispBeamColumn2D` / `ForceBeamColumn2D` | 轴力，**受拉为正**；`ZeroLengthSection` → `unimplemented` |
| `el.force()` | 全部 | 全局节点力向量 `K_e·d`（`Float64Array`，长度 `2·ndf`） |
| `el.basicForce()` | 梁 / `ZeroLengthSection` | 梁 `[N, M_i, M_j]`；`ZeroLengthSection` `[N, M]`；`Truss` → `unimplemented` |
| `el.sectionForce()` | `DispBeamColumn2D`（M2-04）· `ForceBeamColumn2D`（M2-05b） | 各积分点 `[N, M]` 展平 `[N0, M0, N1, M1, …]`；其他单元 → `unimplemented` |
| `el.sectionDeformation()` | `DispBeamColumn2D`（M2-04）· `ForceBeamColumn2D`（M2-05b） | 各积分点 `[ε0, κ]` 展平；其他单元 → `unimplemented` |
| `el.stress()` | `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` / `ShellMITC4` | 连续体各 GP 应力展平：2D `[σ11,σ22,τ12]`（quad 12 元、tri31 3 元、SSPquad 3 元）；3D `[σ11,σ22,σ33,τ12,τ23,τ31]`（Brick 48 元 = 8 GP、SSPbrick 6 元 = 单 GP）；壳 24 元 = 4 GP × `[N11,N22,N12,M11,M22,M12]`；其他单元 → `unimplemented` |
| `el.strain()` | `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` / `ShellMITC4` | 连续体各 GP 应变展平：2D `[ε11,ε22,γ12]`；3D `[ε11,ε22,ε33,γ12,γ23,γ31]`（长度同上）；壳 24 元 = 4 GP × `[ε11,ε22,γ12,κ11,κ22,κ12]`；其他单元 → `unimplemented` |
| `el.basicDeformation()` | 梁 / `ZeroLengthSection` | 梁 `[δ, θ_i', θ_j']`；`ZeroLengthSection` `[Δux, Δrz]`；`Truss` → `unimplemented` |

> 为什么不是返回 `Truss` 本身？wasm 侧 `addElement(spec)` 会把规格 move 进模型，
> 无法再把同一对象返回给 JS；所以返回一个带 tag 的查询句柄。`Truss`/`ElasticBeamColumn2D` 规格对象本身可复用（同一个材料/面积用于别的单元）。

### `force()` / `basicForce()` 的读法（梁）

- `force()`：`[fxi, fyi, mzi, fxj, fyj, mzj]`（全局坐标），= `K_g d`；与 OpenSees `eleResponse(…, "force")` 一致。
- `basicForce()`：`N = (EA/L)·δ`（拉正），`M_i = (2EI/L)(2θ_i' + θ_j')`，`M_j = (2EI/L)(θ_i' + 2θ_j')`；
  其中 `δ = u_j' − u_i'`，`θ' = θ − ψ`，`ψ = (v_j' − v_i')/L`（弦转角）。
- 悬臂端力 `Fy = −10`（例）：`force() = [0, 10, 1200, 0, −10, 0]`，`basicForce() = [0, 1200, 0]`，
  `basicDeformation() = [0, 0.016, −0.008]`。

## `TwoNodeLink` — 两节点连接单元（2D / 3D，按局部方向配单轴材料，**M7-11**）

```js
import { Model, TwoNodeLink, Elastic, Steel01 } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 0, 0);              // 允许与 n1 重合（零长度连接）
n1.fix("all");
const link = m.addElement(new TwoNodeLink({
  i: n1, j: n2,
  materials: [new Elastic({ E: 1000 }), new Elastic({ E: 500 }), new Steel01({ Fy: 2, E: 100, b: 0.05 })],
  orientation: [0.6, 0.8],                    // 可选：局部 x；缺省 j−i，重合 → [1,0]
}));
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `i`, `j` | `Node` | 两端节点（`i !== j`，可坐标重合；节点非重合时仍按零长度弹簧取相对位移/转角，不引入刚体臂/长度修正，等价于 OpenSees `-shearDist 1.0`）；创建时不存在 → `notFound`，快照恢复引用不存在节点 → `badArgs`；`i === j` → `badArgs` |
| `materials` | `Array<UniaxialMaterial \| null>` | 槽位数组（长度 `1..=ndf`，至少一个非 `null`）；`null`/`undefined` 表示该方向不耦合（无刚度/无内力）；2D `ndm=2, ndf=2` 仅槽 0/1，`ndf=3` 槽 0/1/2；3D 槽 0..5 |
| `orientation` | `number[] \| Float64Array` | 可选，局部 x 向量（2D 2 分量 / 3D 3 分量；非零有限）；缺省 `(p_j − p_i)/|p_j − p_i|`，节点重合回退 `[1, 0]` / `[1, 0, 0]` |
| `vecxz` | `number[] \| Float64Array` | 仅 3D（2D 传入 → `badArgs`）：z 参考向量，缺省 `[0, 0, 1]`；局部轴 `z = normalize(vecxz − (vecxz·x)x)`、`y = z × x`（等价 OpenSees `-orient` 第二向量（y 参考）取 `y_ops = normalize(vecxz × x)`）；与解析出的 x（含缺省 `j − i`）平行 → `badArgs`；`1e308` 级大有限数按缩放范数归一化 |

**模型维度**：2D `ndm=2, ndf=2|3`；3D `ndm=3, ndf=6`；其它 `(ndm, ndf)` → `badArgs`。

**槽位 / 局部轴 / 语义**：
- 2D 槽 0 = 局部 x 平动、槽 1 = 局部 y 平动（y 恒为 x 逆时针 90°）、槽 2 = 转动（`ndf=3`，`d_2 = rz_j − rz_i`）；
- 3D 槽 0..2 = 局部 x/y/z 平动、槽 3..5 = 局部 rx/ry/rz 转动（`d_k = t_k·(θ_j − θ_i)`）；局部轴 `y = normalize(vecxz × x)`、`z = x × y`（与 `ElasticBeamColumn3D` 的 `vecxz` 约定一致）；
- 零长度连接：平动 `d_k = t_k·(u_j − u_i)`；`q_k = σ_k(d_k)`（单轴材料 `stress`）；`K = Σ k_k b_k b_kᵀ`；i 端节点力 `−Σ q_k t_k`、j 端 `+Σ q_k t_k`；
- 材料 trial / commit / revert 级联；单元自身零质量（时程/eigen 需节点质量或其它单元质量）；
- 查询：`force()` = `[f_i, f_j]`（长度 `2·ndf`）；`basicForce()` = 各槽位 `q_k`（长度 = 槽位数，空槽恒 0）；`basicDeformation()` = 各槽位 `d_k`（长度 = 槽位数，所有槽位保留几何投影，含空槽）；`axialForce()` 仅槽 0 有材料时返回 `q_0`（否则 `unimplemented`）；`stress()` / `strain()` / `sectionForce()` / `sectionDeformation()` → `unimplemented`；
- recorder：`basicForce` / `basicDeformation` 支持全部槽位分量；`axialForce` 需槽 0 有材料（槽 0 为 `null` 时：旧形态 `{field:"axialForce"}` 或显式 `component: 0` 仍走旧路径 → `unimplemented`；`component ≥ 1` → `badArgs`）；
- 分析路径：静力 `LoadControl` 7 算法 / `DisplacementControl` 6 非线性算法 / `ArcLength` / `MinUnbalDispNorm`、时程 5 积分器、`eigen`、recorder/envelope 均可用（随通用路径）；与约束组合未专门限制；
- 快照：`toJSON()` / `saveBinary()` 保存配置 + 材料状态 + 单元缓存（`materials` 槽位数组、`orientation` / `vecxz` 原样 `null` 或数组、`state: { deformation, force, tangent, cDeformation, cForce, cTangent }`）；恢复严格校验（含以节点坐标解析局部轴校验 `vecxz` 平行、空槽 `force/tangent/cForce/cTangent` 必须为 0、元素/约束缺失节点 → `badArgs`）；旧快照兼容；Steel01 中途恢复续算逐字节一致。

**错误**：`i === j`、空/全 `null`/超 `ndf` 槽位、`orientation` 零/长度错、2D `vecxz`、`vecxz` 零/平行（含 3D 缺省方向沿 z + 缺省 `vecxz`）、未知选项键、非法材料、`i`/`j` 非 `Node` 句柄 → `badArgs`；`orientation`/`vecxz` 含 `NaN`/±Infinity → `nonFinite`；失败不改模型状态。

```js
// 3D 六槽 + vecxz（x=(0,0,1)、vecxz=(−1,0,0) → y=(0,1,0)、z=(−1,0,0)）
const m3 = new Model({ ndm: 3, ndf: 6 });
const a = m3.addNode(1, 0, 0, 0), b = m3.addNode(2, 0, 0, 0);
a.fix("all");
const e3 = m3.addElement(new TwoNodeLink({
  i: a, j: b,
  materials: [100, 200, 300, 400, 500, 600].map((E) => new Elastic({ E })),
  orientation: [0, 0, 1], vecxz: [-1, 0, 0],
}));
```

## `CorotationalBeam2D` — 2D 共旋弹性梁（有限转动几何非线性，**M7-14**）

```js
import { Model, CorotationalBeam2D } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 100, 0);
n1.fix("all");
const el = m.addElement(new CorotationalBeam2D({
  i: n1, j: n2, A: 10, E: 30000, I: 100,
  rho: 0.01, consistent: true,     // 可选：质量（缺省 rho=0 无质量、consistent=false 集中）
}));
// 或便捷方法：m.addCorotBeam2d(n1, n2, 10, 30000, 100, 0.01, true)
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `i`, `j` | `Node` | 两端节点（`i !== j`，节点坐标不能重合）；非 `Node` 句柄 → `badArgs`；创建时节点不存在 → `notFound` |
| `A`, `E`, `I` | `number` | 截面面积 / 弹性模量 / 惯性矩；有限且 `> 0`（`≤ 0` → `badArgs`，`NaN`/±Inf → `nonFinite`） |
| `rho` | `number` | 可选，质量密度（缺省 `0` = 无质量；`null`/`undefined` 视同缺省），有限且 `≥ 0`；总质量 `m = rho·A·L0` |
| `consistent` | `boolean` | 可选，缺省 `false` = 集中质量（`null`/`undefined` 视同缺省）；`true` = 一致质量（基于初始构型，与 `ElasticBeamColumn2D` 同构） |

**模型维度**：`ndm = 2, ndf = 3`（每节点 `[ux, uy, rz]`）；其它 `(ndm, ndf)` → `badArgs`。

**共旋公式（2D 有限转动）**：

- 初始弦 `Δ0 = (X2−X1, Y2−Y1)`，`L0 = |Δ0| > 0`，`φ0 = atan2(Δ0y, Δ0x)`；
- 当前弦 `Δ = Δ0 + (u2 − u1)`，`Ln = |Δ|`，`φ = atan2(Δ0x·Δy − Δ0y·Δx, Δ0x·Δx + Δ0y·Δy)`（相对弦转角主值，归一化到 `(−π, π]`；初始弦靠近 ±π 的小转动不产生 2π 伪变形）；
- 基本变形 `v = [Ln − L0, θ1 − φ, θ2 − φ]`（轴向伸长 + 两端相对弦的转角；刚体平移/转动下恒为 0）；
- 基本刚度 `k_b = [EA/L0; 4EI/L0, 2EI/L0; 2EI/L0, 4EI/L0]`（长度取**初始** `L0`，与 OpenSees `Corotational` 一致）；
- 基本力 `q = k_b v = [N, M1, M2]`（`N` 受拉为正）；`B` 行 `[-c, -s, 0, c, s, 0]`、`[-s/Ln, c/Ln, 1, s/Ln, -c/Ln, 0]`、`[-s/Ln, c/Ln, 0, s/Ln, -c/Ln, 1]`（`c = Δx/Ln`、`s = Δy/Ln`）；
- 全 dof 力 `f = Bᵀ q = [f1x, f1y, M1, f2x, f2y, M2]`；切线 `K = Bᵀ k_b B + G`（`G` 由 `q0·A2 − (q1+q2)·B2` 按节点块 `(+H, −H; −H, +H)` 装配，`A2 = ∂²Ln/∂Δ²`、`B2 = ∂²φ/∂Δ²`；与 `∂f/∂u` 中心差分一致）。

**查询**：`force()` 6 元；`basicForce()` = `[N, M1, M2]`；`basicDeformation()` = `[Ln − L0, θ1 − φ, θ2 − φ]`；`axialForce()` = `N`；`stress()` / `strain()` / `sectionForce()` / `sectionDeformation()` → `unimplemented`。

**分析**：静力 `LoadControl` 7 算法（`Linear` 为一步切线线性解）、`DisplacementControl` 6 非线性算法、`ArcLength`（`NewtonRaphson`/`ModifiedNewton`）、`MinUnbalDispNorm`；时程 `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` / `ExplicitDifference`（显式需集中质量）；`eigen`、`modalDamping`、`responseSpectrum`；recorder `basicForce` / `basicDeformation` / `axialForce` + `component` + `envelopeRecorder`。大变形需用 Newton 类算法。

**错误**：未知选项键、非 `Node` 句柄、`A/E/I ≤ 0`、`rho < 0`、`consistent` 非布尔、`i === j`、两节点坐标重合、维度不符 → `badArgs`；`NaN`/±Infinity → `nonFinite`；失败不改模型状态。节点句柄按 `tag` 解析（既有 M4-03 约定：跨模型同 tag 句柄会被接受；目标模型缺该 tag → 创建 `notFound`）。可选 `rho` / `consistent` 传 `null` 视同缺省（与 `undefined` 相同）；非数字字符串 / 布尔 `rho`、负 `rho` 等仍 `badArgs`。

**快照**：`toJSON()` / `saveBinary()` 保存 `{type:"CorotationalBeam2D", i, j, A, E, I, rho, consistent, state:{basicDeformation, basicForce, forceGlobal, cBasicDeformation, cBasicForce, cForceGlobal}}`（无额外历史状态；大变形中途恢复续算逐字节一致；旧快照兼容；畸形 → `badArgs`）。

**限制**：仅 2D、线弹性、小应变；无塑性/纤维截面/分布荷载；弦角 `φ` 取相对弦转角主值（叉积/点积 `atan2`，归一化到 `(−π, π]`；初始弦靠近 ±π 的刚体小转动不产生 2π 伪变形；相对弦转角跨度达到 π 的跨半周卷曲不支持）；无 3D 共旋。示例 `examples/corotational_beam.js`；完整规格见 [`docs/specs/M7-14-corot-beam2d.md`](../specs/M7-14-corot-beam2d.md)。

## 公式 · Truss（线弹性、小变形）

设 `c = (x_j − x_i)/L₀`（单位方向向量，`L₀ = ‖x_j − x_i‖`），`C = c cᵀ`：

```
        EA ⎡  C   −C ⎤
K_e = ──── ⎢         ⎥          (全局坐标，[u_i; u_j])
        L₀ ⎣ −C    C ⎦

N = (EA/L₀) · cᵀ(u_j − u_i)     受拉为正
```

- 单元只用前 `ndm` 个平动 dof（`ndf ≥ ndm`）；转动 dof 上刚度为 0。
- 无几何非线性（corotTruss 在 M2+）；质量：`rho` / `consistent`（M3-02，集中/一致，`m = rho·A·L`）。

出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*, 4th ed. §3.2；
Bathe, *Finite Element Procedures* (1996) §3.3.2。推导与测试向量见
[`docs/specs/M1-01-truss-elastic-static.md`](../specs/M1-01-truss-elastic-static.md)。

## 符号约定核对

对 Example 1.1：1 号杆受拉 `+43.94`，2、3 号杆受压 `−57.55`、`−55.31`。

**`el.force()` 的读法（Truss）**：长度 `2·ndf`，前 `ndf` 个是 i 端、后 `ndf` 个是 j 端；
平动分量 = `[−N c_x, −N c_y, (−N c_z)]` / `[+N c_x, +N c_y, (+N c_z)]`。
i 端节点力 = 汇交于该节点的所有单元 i/j 端力之和；若该节点无外载，它就等于该节点反力
（Example 1.1 的 1 号节点 = golden `reactions["1"]`）。
