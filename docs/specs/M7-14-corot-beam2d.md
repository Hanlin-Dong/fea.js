# M7-14 · `CorotationalBeam2D` 共旋弹性梁单元（2D 有限转动几何非线性）

> 里程碑：`docs/02` §M7 优先级 11 第二批（M7-14）· 日期 2026-12-22 · 状态：**已交付** · 提交 `5a84f40`（独立审查：不通过 0 Blocker / 1 Major / 4 Minor / 3 Nit → 修订完成（修订提交 ``）；报告 `docs/reviews/codex-independent-review-M7-14-2026-12-22.md`）。
> 关联：`docs/specs/M2-01-elastic-beam-2d.md`（线性弹性梁）· `docs/specs/M2-05b-force-beam-and-pdelta.md`（P-Δ 变换）· `docs/specs/M6-5-save-restore.md`（第 14 种内置单元）· `docs/specs/M7-11-two-node-link.md`（最近一批单元范式）。

## 1. 目标与范围

- 新增 2D 两节点共旋弹性梁单元 **`CorotationalBeam2D`**（`ndm = 2, ndf = 3`；每节点 `[ux, uy, rz]`），支持**有限转动几何非线性**（大位移、大转动、小应变），线性弹性材料（`A, E, I`），可选质量参数 `rho` / `consistent`。
- 基本系统：轴向 `N` + 两端弯矩 `M1, M2`；基本力 `q = k_b v = [N, M1, M2]`；全 dof 力 `f = Bᵀ q`；精确一致切线 `K = Bᵀ k_b B + G`（几何刚度，含 `q0` 与 `q1 + q2` 项，解析推导；FD 验证 `K ≈ ∂f/∂u` 相对 ≤ 1e-6）。
- 接口：Rust `Session::add_corot_beam2d` / `add_corot_beam2d_with_mass`；JS `new CorotationalBeam2D({...})` + `m.addElement` 分派 + 便捷 `m.addCorotBeam2d(i, j, A, E, I, rho?, consistent?)`；wasm `Model.addCorotBeam2D`；`dist/index.d.ts` 声明。
- 分析/查询：静力 `LoadControl` 7 算法、`DisplacementControl`、`ArcLength`、`MinUnbalDispNorm`、`Linear` 一步语义；时程 5 积分器；`eigen` / `modalDamping` / `responseSpectrum`；recorder `basicForce` / `basicDeformation` / `axialForce` + `component` + Envelope；`m.element(tag)` 查询。
- M6.5 快照新增第 **14** 种内置单元（JSON + 二进制；配置 + 3 组状态向量，无额外历史；旧快照兼容；畸形 `badArgs`；大变形中途恢复续算逐字节一致）。
- **clean-room**：共旋运动学与切线按经典文献独立推导（Crisfield, *Non-linear Finite Element Analysis of Solids and Structures*, Vol. 1, 1991, Ch. 7；Pacoste & Eriksson, *Comput. Methods Appl. Mech. Engrg.* 144 (1997) 163–181；Battini & Pacoste, *Comput. Methods Appl. Mech. Engrg.* 191 (2002) 2861–2882；Felippa & Haugen, *Comput. Methods Appl. Mech. Engrg.* 194 (2005) 3087–3122；Izzuddin, *Int. J. Numer. Methods Engrg.* 52 (2001) 147–174）。不阅读/不复制 OpenSees 源码；OpenSeesPy 3.8.0 仅作**黑盒**数值对拍。
- 无新依赖；不改既有 605 Rust 测试 / 42 files·342 vitest / 40 examples / 24 既有 golden 数值与无 `CorotationalBeam2D` 时行为。

## 2. 共旋运动学与单元公式

### 2.1 初始几何（参考构型）

节点 `i`、`j` 初始坐标 `(X1, Y1)`、`(X2, Y2)`；初始弦向量 `Δ0 = (X2 − X1, Y2 − Y1)`：

```
L0 = |Δ0| > 0                 （零长度 → 创建/恢复 badArgs）
φ0 = atan2(Δ0y, Δ0x)
```

### 2.2 当前几何与共旋基本变形

当前节点位移 `u = [u1x, u1y, θ1, u2x, u2y, θ2]`；当前弦向量 `Δ = Δ0 + (u2 − u1)`（平动部分）：

```
Ln = |Δ|                      （当前弦长）
φ  = atan2(Δ0x·Δy − Δ0y·Δx, Δ0x·Δx + Δ0y·Δy)    （相对弦转角，主值归一化到 (−π, π]）
v  = [ Ln − L0,  θ1 − φ,  θ2 − φ ]    （基本变形：轴向伸长 + 两端相对弦的转角）
```

- `v` 对刚体平移与刚体转动（整体平移 `(tx, ty)` + 同角 `θ` 转动：`θ1 = θ2 = θ`、弦同步转 `θ` → `Ln = L0`、`φ = θ`）恒为零 → 刚体运动零内力（实测见 §5）。
- `L0` 为初始长度；弦角 `φ` 取相对弦转角主值（叉积/点积 `atan2`，归一化到 `(−π, π]`）：初始弦靠近 ±π 的刚体小转动不产生 2π 伪变形（179°/181°/−179° + θ=0.5 rad 回归 `v ≈ 0`）；相对弦转角跨度达到 π 的跨半周卷曲仍不支持（主值法固有限制，与 OpenSees 主值行为一致；端弯矩 90° 协议在 `|θ̃| = π/2 < π` 内）。

### 2.3 基本刚度与基本力

```
k_b = [ EA/L0     0        0     ]
      [   0     4EI/L0   2EI/L0  ]
      [   0     2EI/L0   4EI/L0  ]
q = k_b v = [ N, M1, M2 ]     （N 受拉为正；M1/M2 逆时针为正）
```

**`k_b` 的长度取初始弦长 `L0`**（不是当前 `Ln`）：由 OpenSees 3.8.0 轴向探针确定——`L=100, A=10, E=30000, I=100`，端节点施加 `u2x = 10`（10% 伸长）→ OpenSees `basicForce[0] = 30000.0 = EA·δ/L0`；若用 `Ln = 110` 则为 `27272.727`。本实现取 `L0` 与 OpenSees 逐值一致（见 §4 探针 #1）。这是共旋「小应变」公式的标准做法（`v` 的轴向分量仍是 `Ln − L0`，材料刚度用参考长度）。

### 2.4 变形-位移矩阵 `B` 与全 dof 力

令当前弦向 `c = Δx / Ln`、`s = Δy / Ln`：

```
        [ −c      −s      0     c       s      0  ]   ← ∂(Ln − L0)/∂u
B   =   [ −s/Ln    c/Ln    1     s/Ln   −c/Ln   0  ]   ← ∂(θ1 − φ)/∂u
        [ −s/Ln    c/Ln    0     s/Ln   −c/Ln   1  ]   ← ∂(θ2 − φ)/∂u

f = Bᵀ q = [ f1x, f1y, M1, f2x, f2y, M2 ]
```

- 与 `ElasticBeamColumn2D` 的 `force()` 同序同符号（`fea.js` `ElementRef.force()` 6 元；OpenSees `eleForce` 同序同符号）。
- `basicForce()` → `[N, M1, M2]`；`basicDeformation()` → `[Ln − L0, θ1 − φ, θ2 − φ]`；`axialForce()` → `N`。
- `stress()/strain()/sectionForce()/sectionDeformation()` → 未实现（JS `FeaError("unimplemented")`，recorder → `badArgs`）。

### 2.5 精确一致切线（解析几何刚度）

`K = Bᵀ k_b B + G`，其中几何项来自 `Σ_k q_k ∂²v_k/∂u²`。记 `Δ = (Δx, Δy)`，`c = Δx/Ln`，`s = Δy/Ln`：

```
A2 = [  s²/Ln     −s·c/Ln ]          ∂²Ln/∂Δ²
     [ −s·c/Ln     c²/Ln  ]

B2 = [  2cs/Ln²    (s²−c²)/Ln² ]     ∂²φ/∂Δ²   （= −∂²v1/∂Δ² = −∂²v2/∂Δ²）
     [ (s²−c²)/Ln²  −2cs/Ln²   ]

H = q0·A2 − (q1 + q2)·B2             2×2（对 Δ 的 Hessian 组合）
```

把 `H` 按节点块装配（`Δ = (x2 + u2) − (x1 + u1)`，对 `u1`、`u2` 的二阶导同号、交叉项反号）：

```
G[1,1] = H    G[1,2] = −H
G[2,1] = −H   G[2,2] = H       （其余转动相关块为 0）
```

- 切线 `K` 对称（6×6 全矩阵）；不采用「几何刚度近似」或数值切线。Rust 测试以中心差分 `(f(u+h e) − f(u−h e))/(2h)`（`h = 1e-6`）在 2 个非平凡状态（小变形/大变形）逐元验证，**max rel err = 1.051e-9**（≤ 1e-6）。

### 2.6 质量矩阵（参考构型）

- `rho > 0` 时按 `m = rho·A·L0` 计算；`consistent = false`（默认）集中质量：4 个平动 dof 各 `m/2`；`consistent = true` 一致质量：轴向 `m/3, m/6`、弯曲 `m/420·[[156, 22L0, 54, −13L0], [22L0, 4L0², 13L0, −3L0²], [54, 13L0, 156, −22L0], [−13L0, −3L0², −22L0, 4L0²]]`（`L = L0`），再经**初始方向** `c0 = Δ0x/L0, s0 = Δ0y/L0` 的 `T₀ᵀ M_l T₀` 旋转到全局。与 `ElasticBeamColumn2D` 的 `mass2d` 完全同构（初始构型 / 参考构型质量，不随当前弦向旋转）。
- 依据：未变形时与 `ElasticBeamColumn2D` 一致质量特征值逐位一致；变形后与 OpenSees `eigen(1)` 相对差 **7.22e-15**（若用当前弦向旋转质量则差 ~4e-4），见 §4 探针 #5。
- `rho = 0`（缺省）→ 零质量；`ExplicitDifference` 要求集中质量（对角），一致质量配显式积分 → 既有错误路径 `badArgs`（与线性梁一致）。

### 2.7 数据模型与创建校验

Rust `CorotationalBeam2D`（`crates/feajs-elements/src/corot_beam2d.rs`）：

| 字段 | 类型 | 约束 |
|---|---|---|
| `tag` | `Tag` | 由 `Session` 分配 |
| `i`, `j` | `Tag` | 节点存在；`i != j` |
| `a`, `e`, `iz` | `f64` | 有限且 `> 0` |
| `rho` | `f64` | 有限且 `>= 0`（`0` 无质量） |
| `consistent` | `bool` | 默认 `false` |

- 几何校验：`(ndm, ndf) == (2, 3)`；`L0 = |Pj − Pi| > 0`（节点重合 → `badArgs`，消息含 `zero length`）；`i == j` → `badArgs`（消息含 `i and j`）。
- 非有限数（`NaN` / `±Infinity`）→ `FeaError("nonFinite")`；其余非法（缺失/未知键、类型错、`A/E/I ≤ 0`、`rho < 0`、`consistent` 非布尔、非 `Node` 句柄、节点 tag 不存在、`ndm/ndf` 不符、节点重合、`i == j`）→ `FeaError("badArgs")`。
- 可选字段 `rho` / `consistent` 传 `null` 视同缺省（与既有 `get_prop` 风格一致：`undefined` / `null` → 缺省 `rho = 0`、`consistent = false`）；非数字字符串 / 布尔 `rho`、负 `rho`、非布尔 `consistent` 等仍 `badArgs`（JS 测试覆盖）。
- 节点句柄按 tag 解析（既有 M4-03 约定）：`i`/`j` 只需为已注册 `Node` 实例且带整数 `tag`，按 `tag` 在本模型查找节点；跨模型同 tag 句柄会被接受（目标模型缺该 tag → 创建 `notFound`、快照恢复 `badArgs`；失败不改状态）。
- 所有校验在插入前完成；**失败不改模型状态**（`toJSON()` 逐字节不变；测试覆盖）。
- 单元类型名：`"CorotationalBeam2D"`；`ELEMENT_TYPE_NAMES` 13 → **14**；`RESERVED_KINDS` 13 → **14**（JS 插件保留名列表）；`M6-5` 内置单元计数 13 → **14**。

## 3. API 与支持矩阵

### 3.1 API

```rust
// Rust（feajs-api）
let el = m.add_corot_beam2d(1, 2, 10.0, 30000.0, 100.0)?;                 // A, E, I；rho=0, consistent=false
let el = m.add_corot_beam2d_with_mass(1, 2, 10.0, 30000.0, 100.0, 0.01, true)?;
```

```js
// JS（fea.js facade）
import { Model, CorotationalBeam2D } from "fea.js";
const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 100, 0);
n1.fix("all");
const el = m.addElement(new CorotationalBeam2D({ i: n1, j: n2, A: 10, E: 30000, I: 100, rho: 0.01, consistent: true }));
// 或便捷方法（等价于 addElement(new CorotationalBeam2D(...))；wasm 原始方法 m.addCorotBeam2D(...)）：
const el2 = m.addCorotBeam2d(n1, n2, 10, 30000, 100, 0.01, true);
```

- wasm 原始方法：`m.addCorotBeam2D(i, j, A, E, I, rho, consistent)`（`classes.rs` `Model.add_corot_beam2d_el`，`js_name = addCorotBeam2D`）；wasm 规格类 `CorotationalBeam2D`（构造校验键白名单 `["i","j","A","E","I","rho","consistent"]`，getter `kind()` → `"CorotationalBeam2D"`、`rho()`、`consistent()`）。
- facade：`build.mjs` 内 `class CorotationalBeam2D`（参数校验与 wasm 构造一致；`addElement` 按 `kind === "CorotationalBeam2D"` 分派）；node/web 两入口导出；`dist/index.d.ts` 声明 `class CorotationalBeam2D { constructor(opts: { i: Node; j: Node; A: number; E: number; I: number; rho?: number; consistent?: boolean }); readonly kind: string; readonly rho: number; readonly consistent: boolean }`、`ElementKind` 联合、`addElement` 联合、`Model.addCorotBeam2d(i: Node, j: Node, A: number, E: number, I: number, rho?: number, consistent?: boolean): ElementRef`。
- 查询：`ElementRef.{force, basicForce, basicDeformation, axialForce, stress, strain, sectionForce, sectionDeformation}`；`m.element(tag)` 恢复后句柄可查询。

### 3.2 支持矩阵（Rust + JS 实测）

| 路径 | 状态 | 实测/说明 |
|---|---|---|
| 静力 `LoadControl` · `Linear` | ✅ | 一步 = 当前切线线性解；小变形极限与 `ElasticBeamColumn2D` 一致（`max rel 1.946e-14`）；一次切线步等于线性梁解 `uy = −PL³/(3EI)` |
| 静力 `LoadControl` · `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` | ✅ | 7 算法（含 Linear）全部实测；6 非线性算法与 NewtonRaphson 解一致（tol 1e-10）；大变形 8 步每步 5 次迭代，末步残差 `2.992e-11` |
| `DisplacementControl` · 6 非线性算法 | ✅ | 控制 `uy` 分步到 `−1.5`；`Linear` 不在 DC 组合内（既有行为） |
| `ArcLength`（`NewtonRaphson` / `ModifiedNewton`） | ✅ | 3 步平衡 `f_int(node2) = −50·λ`；其余算法 → 既有 `badArgs` |
| `MinUnbalDispNorm` | ✅ | 3 步（`dlambda1=0.05, Jd=1`），`time = 0.066667`，平衡成立 |
| 时程 `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` | ✅ | 轴向 SDOF（一致质量 `ω=30`）`dt=0.001`：max err `1.298e-3` / `1.629e-3` / `2.596e-3` / `1.298e-3`；小振幅弯曲与线性梁 `max diff 1.274e-8`；大变形 Newmark（`u0 = −20`）`max |nonlinear − linear| = 9.9651`，tip `uy = 4.8320`，有界 |
| 时程 `ExplicitDifference` | ✅（集中质量） | 集中质量轴向 SDOF（`ω=√600`）max err `2.631e-4`；一致质量 → 既有 `badArgs`（对角质量要求） |
| `eigen` | ✅ | 一致质量悬臂 `λ₁ = 3.744057646126`（OpenSees 同值，diff `8.882e-16`）；集中质量 `λ = [1.8, 600.0]`；只读（`toJSON()` 不变） |
| `modalDamping` | ✅ | `ζ = 0.2` 时域包络 `5.312e-4` vs 无阻尼 `1.347e-3`；4 隐式积分器接入；`ExplicitDifference` → `badArgs` |
| `responseSpectrum` | ✅ | `direction = 1`、2 模态 SRSS：`totalMass = 3.714286`、`baseShear = 3.653382`、`tipUy = 3.260043e-1` |
| recorder `basicForce` / `basicDeformation` / `axialForce` + `component` + Envelope | ✅ | 每步逐位等于 `el.basicForce()/basicDeformation()/axialForce()`；`envelope.absMax() == axialForce`（`2.772109`）；`stress/strain/sectionForce` → `badArgs`；`component` 越界 → `badArgs` |
| M6.5 快照 JSON / binary | ✅ | 往返逐字节；大变形第 4 步快照恢复续算 4 步 == 连续 8 步（JSON/binary 逐字节）；旧快照（无该类型）兼容；畸形 → `badArgs` |
| `imposedMotion` + `CorotationalBeam2D` | ✅（模型级组合） | 规定 `u2y = 0.5`：`u2 = [−0.00124251, 0.5, 0.00750003]`，`basicForce = [0.02250037, −450.00184, 5.68e-14]`（与 OpenSees 无关，仅验证既有规定位移路径对非线单元可用） |
| 约束（`equalDOF` / `rigidLink` / `rigidDiaphragm`） | 未新增专属测试 | 走模型级主从变换（`K_r = Tᵀ K T`），与元素无关；本批未列入验收 |
| `stress()` / `strain()` / `sectionForce()` / `sectionDeformation()` | ❌ `None` / `unimplemented` | 共旋弹性梁无截面/应变响应；recorder 创建即 `badArgs` |
| 3D / 塑性 / 分布荷载 / 纤维截面 / 几何精确曲梁 | ❌ | 不在本批范围（`docs/02` 优先级 11 余项：Corotational 3D、其它单元变换） |

## 4. OpenSeesPy 黑盒对拍（3.8.0）

探针：`oracle/probes/probe_corot_beam2d.py`（`oracle/.venv/Scripts/python.exe`）；用例：`oracle/cases/M7_corot_beam2d.py` → `tests/golden/M7_corot_beam2d.json`（第 **25** 个 golden）。OpenSees 模型：`model('basic','-ndm',2,'-ndf',3)` + `elasticBeamColumn(i, j, A, E, I, transf)` + `geomTransf('Corotational', transf)`；收敛容差收紧到 `1e-13`（默认 `NormDispIncr 1e-8` 会留 ~2e-8 残差）。仅在 **OpenSeesPy 3.8.0** 下验证；协议显式 `BandGeneral` + `Newton` + `NormDispIncr 1e-13`，其他版本/平台存在数值漂移风险。

探针结论（实测）：

1. **`k_b` 用 `L0`**：轴向 10% 伸长 → OpenSees `N = 30000.0 = EA·δ/L0`（若 `Ln` 则 `27272.7`）→ 本实现取 `L0`，OK。
2. **小变形极限**：`P = 1e-3` → corot `uy = −1.111111111020e-3`，OpenSees 线性梁 `−1.111111111111e-3`，解析 `−1.111111111111e-3`，OK。
3. **7 协议逐值对拍**：独立 Python 共旋实现（相对弦角已归一化）vs OpenSees 3.8.0 `max|diff| = 8.527e-11`；Rust 实现对拍 golden **`max|diff| = 8.527e-11`**（65 步；rtol `1e-9` / atol `1e-11`）。
4. **大转动**：端力大变形 `u_tip/L = 0.3971`；端弯矩 `θ = 1.570796327`（π/2）；加载→卸载残余 `5.129e-15`。
5. **质量基于初始构型**：未变形 `λ = 3.744057646126`；变形后 OpenSees `eigen(1)` `λ = 3.753648587`，本实现初始构型质量 `3.753648587`（相对差 `7.22e-15`）；当前弦向旋转质量会差 ~4e-4。
6. **golden 复现**：`tests/golden/M7_corot_beam2d.json` 7 协议 + `mass_eigen`，`max|diff| = 0.000e+00`。

golden 结构（`values.protocols[]`：`name`、`coords`、`fix`、`elements[{i,j,A,E,I}]`、`loadNode`、`load`、`increments[]`、`steps[{nodeDisp[], elements[{eleForce, basicDeformation, basicForce}]}]`；`values.mass_eigen[]`：`{L, rho, consistent, lambda}`；`tolerance = {rtol: 1e-9, atol: 1e-11}`）：

| # | 协议 | 荷载 / 步 | 备注 |
|---|---|---|---|
| 0 | `cantilever_tip_force_low` | 悬臂 `(0,0)-(100,0)`，`A=10,E=30000,I=100`；`Fy = −50`，4 × 0.25 | 末步 `u2 = [−0.1528874132561619, −5.5442687701137805, −0.0832059271556199]`；`bf = [2.772108769732995, 4992.355629337195, 0]`；`bf[0]/bd[0] = 3000.0 = EA/L0` |
| 1 | `cantilever_tip_force_large` | `Fy = −400`，8 × 0.125 | `u_tip/L = 0.3971`；`θ = −0.612228`；`N = 158.765`（几何拉伸） |
| 2 | `cantilever_end_moment_90` | 端弯矩 `M = (π/2)·EI/L`，20 × 0.05 | `θ = π/2`，`u2 = [−29.28932188, 70.71067812]` |
| 3 | `inclined_cantilever_combined` | 斜梁 `(0,0)-(60,80)`，`Fx=80, Fy=−120, Mz=2000`，8 × 0.125 | 组合荷载 |
| 4 | `cantilever_load_unload` | `Fy = −200` 8 × 0.25 加载 + 8 × −0.25 卸载，16 步 | 可逆（残余 `2.822e-15`） |
| 5 | `two_element_chain` | 两单元链 `(0,0)-(50,0)-(100,0)`，端 `Fy = −200`，8 × 0.125 | 多单元横向+轴向耦合 |
| 6 | `small_deflection_limit` | `Fy = −0.01`，1 步 | 与线性梁一致 |
| — | `mass_eigen` | 悬臂一致质量（`rho = 0.01`），`λ₁ = 3.744057646126` | `eigen(1)` |

### 与既有 `PDelta2D` / 线性梁的量化差异（竖柱：`L=100, A=10, E=30000, I=100`，轴压 `P = −300 ≈ 0.41 Pcr`，10 步）

| 侧向 `H` | `ElasticBeamColumn2D`（Linear）`ux` | `PDelta2D` `ux` | `CorotationalBeam2D` `ux` | `PDelta` 相对共旋 |
|---|---|---|---|---|
| 5 | 0.555556 | 0.833333 | 0.831209 | +0.25% |
| 20 | 2.222222 | 3.333333 | 3.322273 | +0.33% |
| 40 | 4.444444 | 6.666667 | 6.628240 | +0.58% |

- 小转动范围 P-Δ 与共旋一致（差 0.25%）；侧向位移增大（`ux/L ≈ 6.6%`）时 P-Δ 偏刚 ~0.58%，且 P-Δ 不捕捉几何轴压缩短（`P=−300, H=40` 时共旋 `uy = −0.3190`，P-Δ/线性 `uy = −0.1`）。Rust 测试 `finite_rotation_vs_pdelta_and_linear_column` 固化上述数值；示例 `examples/corotational_beam.js` 同步演示。

## 5. 测试与实测数字（2026-12-22）

- Rust 单元内测试（`corot_beam2d.rs`）：**4**；Rust 集成 `crates/feajs-api/tests/m7_corot_beam2d.rs`：**17**；JS `tests/js/m7_corot_beam2d.test.ts`：**10**；示例 `examples/corotational_beam.js`：**31/31 checks**；golden **25**（新增 `M7_corot_beam2d.json`，既有 24 未改）。
- 关键数字（Rust `--nocapture` 实测）：
  - golden 7 协议 / 65 步 `max|diff| = 8.527e-11`；
  - 刚体运动 0/30/90/150° + 平移：`max |force| = 1.998e-11`；`basicDeformation` < 1e-12；初始弦 179°/181°/−179° + θ=0.5 rad 刚体转动 `max|v| = 9.992e-12`（≤1e-10）；179° 倾斜梁 Newton 4 步迭代 `[4,4,4,4]`、残差 `9.220e-16`、旋转等价 `1.422e-14`；
  - 小变形 4 工况 vs `ElasticBeamColumn2D`：`max rel diff = 1.946e-14`；
  - 切线 FD：`max rel err = 1.051e-9`；切线对称 `|K − Kᵀ| < 1e-8`；
  - Newton 大变形 8 步：iterations `[5,5,5,5,5,5,5,5]`，final norm `2.992e-11`；
  - 加载→卸载：loaded `uy = −39.712374`，残余 `2.822e-15`；
  - 质量：`consistent=false` eigen `[1.8000000000000007, 600.0]`；`consistent=true` `[3.744057646126132, 363.4559423538749]`；OpenSees 一致 `λ₁ = 3.744057646126`（diff `8.882e-16`）；变形后相对差 `7.22e-15`；
  - 时程 5 积分器轴向 SDOF max err：Newmark `1.298e-3`、HHT `1.629e-3`、TRBDF2 `2.596e-3`、GeneralizedAlpha `1.298e-3`、ExplicitDifference `2.631e-4`；
  - 小振幅 Newmark 弯曲：Corot vs linear `max diff = 1.274e-8`；大变形 Newmark（`u0 = −20`）：`max |nonlinear − linear| = 9.9651`，tip `uy = 4.8320`；
  - modalDamping：包络 `5.312e-4` vs 无阻尼 `1.347e-3`；responseSpectrum：`modes=2 totalMass=3.714286 baseShear=3.653382 tipUy=3.260043e-1`；
  - recorder：4 步逐位一致，`axialForce = 2.772109`，envelope `absMax = 2.772109`；
  - 快照：大变形第 4 步恢复续算 4 步与连续 8 步 JSON/binary 逐字节一致；旧快照 + 畸形 JSON/binary 全部拒绝（`badArgs`）；
  - `imposedMotion` 组合：`u2 = [−0.0012425075955440539, 0.5, 0.007500030687835331]`，`basicForce = [0.022500369865952052, −450.00184127011977, 5.684341886080802e-14]`；
  - 竖柱 P-Δ/Linear 对比见 §4 表。
- 全量门禁（最终实测见 `docs/MILESTONE-M7.md` §1m 与 `docs/00` §3x）：`cargo fmt --all -- --check`、`cargo clippy --workspace --all-targets -- -D warnings`、`cargo test --workspace`、`pnpm test`、`node examples/*.js`（41/41）、`pnpm --filter feajs-web build` + `test:e2e`、`pnpm docs:build`、site 内部词 grep 空、`pnpm --filter feajs-web check:budget`。

## 6. M6.5 快照（第 14 种内置单元）

详见 `docs/specs/M6-5-save-restore.md` §4.12。要点：

- **JSON 元素条目**：`{ "type": "CorotationalBeam2D", "tag", "i", "j", "A", "E", "I", "rho", "consistent", "state": { "basicDeformation": [f64;3], "basicForce": [f64;3], "forceGlobal": [f64;6], "cBasicDeformation": [f64;3], "cBasicForce": [f64;3], "cForceGlobal": [f64;6] } }`（键白名单严格；`rho` 必须显式存在且 `>= 0`、`consistent` 布尔；状态为 committed + trial 两套）。
- **二进制记录**：类型名 `CorotationalBeam2D`（payload 与 JSON 条目同构，`tag` = 单元 tag；按单元 tag 升序与其它内置单元混排）。
- **恢复校验**（`fromJSON` / `fromJsonValue` / `fromBinary` / `loadBinary` 阶段失败，统一 `badArgs` 并含路径 `elements[k]`）：`(ndm, ndf) == (2, 3)`；`A/E/I` 有限且 `> 0`；`rho` 有限且 `>= 0`；`consistent` 为布尔；`i != j`；节点存在（缺失节点 → `badArgs`，恢复路径统一包装）；`L0 > 0`（节点重合 → `badArgs`）；元素键与 `state` 键白名单（未知键 → `badArgs`）；状态数组长度精确（3/3/6/3/3/6）且全有限（`"NaN"` 等字符串 → `badArgs`）；之后写入 `CorotationalBeam2D::restore_state`。
- **旧快照兼容**：旧 JSON / 二进制快照无 `CorotationalBeam2D` 记录时不受影响（`ELEMENT_TYPE_NAMES` 13 → **14**，旧类型名全部保留）；既有模型 `toJSON()` / `saveBinary()` 逐位不变。
- **续算**：无额外历史状态（共旋几何完全由节点坐标 + 位移决定，状态仅为缓存），大变形多步中途恢复后续算与连续运行逐字节一致（JSON/binary 均实测）。

## 7. 偏差、限制与未做项

- **`k_b` 取 `L0`**：由 OpenSees 探针确定（§2.3）；与「`k_b` 用 `Ln`」的变体数值不同（轴向差 10% 级），本实现与 OpenSees 3.8.0 `Corotational` 一致。
- **质量取参考（初始）构型**：不随当前弦向旋转；与 OpenSees 变形后 `eigen` 相对差 `7.22e-15`；未做几何质量（旋转惯性/离心刚化）。
- **弦角 `φ` 主值**：相对弦转角按叉积/点积 `atan2` 归一化到 `(−π, π]`，初始弦靠近 ±π 的刚体小转动不再产生 2π 伪变形；不做多圈展开，相对弦转角跨度达到 π 的跨半周卷曲（如水平梁 180.1°/270°、斜梁 181° 跨半周、单单元 270° 端弯矩）不保证收敛，不支持多圈大转动（主值法固有限制，与 OpenSees 主值行为一致）；端弯矩 90° 协议在 `|θ̃| = π/2 < π` 内已覆盖。
- **可选字段 `null`**：JS 可选字段 `rho` / `consistent` 传 `null` 视同缺省（与既有 `get_prop` 风格一致：`undefined` / `null` → `rho = 0`、`consistent = false`）；非数字字符串/布尔 `rho`、负 `rho`、非布尔 `consistent` 仍 `badArgs`（JS 回归覆盖）。
- **节点句柄按 tag 解析**：`i`/`j` 只需已注册 `Node` 实例且带整数 `tag`，按 `tag` 在本模型查找节点；跨模型同 tag 句柄会被接受（既有 M4-03 约定；目标模型缺该 tag → 创建 `notFound` / 快照恢复 `badArgs`）。
- **零长度/退化**：创建期 `L0 = 0` → `badArgs`；计算期当前弦退化（`Ln → 0`）→ 内部 `badArgs`（极端折叠状态，正常加载不可达）。
- **仅 2D 弹性**：无 3D 共旋、无塑性/纤维截面/分布荷载/一致几何刚度以外的材料非线性（`docs/02` 优先级 11 余项）。
- **`DisplacementControl` 与 `Linear`**：不在支持组合内（既有语义：DC 仅非线性算法；本批未改）。
- **JS `ExplicitDifference`** 仅集中质量；一致质量 → 既有 `badArgs`。
- **无新依赖**；`site/` 不出现 `codex|审查|M[0-9]-`；`docs/reviews/` 未改；未 `git add/commit/push/reset`。
- **wasm 体积**：release raw **1,416,601 B** / Node zlib gzip-9 **485,836 B**（较 M7-13 基线 1,398,087 / 479,598 → **+18,514 / +6,238 B**，目标 gzip 增量 ≤ ~8 KB 内；gzip 余量 **26,164 B ≈5.1%**；门限 raw ≤1,572,864 / gzip ≤512,000 ✓）。
- **`site/` 文档** 用用户向描述（不含里程碑编号）；`docs/` 内部文档保留 M7-14 编号与实测数字。
