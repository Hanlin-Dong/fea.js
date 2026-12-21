# API · 材料（`Elastic` · `ElasticIsotropic` · `ElasticMembranePlateSection` · `Steel01` · `Steel02` · `ElasticPP` · `Concrete01` · `Concrete02` · `Concrete04` · `BoucWen`）

材料是**可复用的规格对象**：`new Elastic({ E })` / `new ElasticIsotropic({ E, nu })` / `new Steel01({ Fy, E, b })` / `new Steel02({...})` / `new ElasticPP({...})` / `new Concrete01({ fpc, epsc0, fpcu, epsU })` / `new Concrete02({...})` / `new Concrete04({...})` / `new BoucWen({...})` 不消耗、不绑 tag，
可以同时传给任意多个单元（每个单元在 `addElement` 时拿一份自己的克隆，提交/回滚状态互不影响）。

## `Elastic` — 线弹性单轴材料

```js
const steel = new Elastic({ E: 3000 });
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `E` | `number` | 弹性模量，必须有限且 `> 0` |

| 成员 | 说明 |
|---|---|
| `steel.E` | 读回 `E`（getter） |
| `steel.kind` | `"Elastic"` |

**错误**：`E = NaN / Infinity` → `FeaError("nonFinite")`；`E ≤ 0` → `FeaError("badArgs")`。

**本构**：`σ = E · ε`（Hooke）。`tangent = initial_tangent = E`，与历史无关。

## `ElasticIsotropic` — 线弹性各向同性连续体材料（**M4-01**）

```js
const mat = new ElasticIsotropic({ E: 1000, nu: 0.25 });
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `E` | `number` | 弹性模量，有限且 `> 0` |
| `nu` | `number` | 泊松比，有限且 `-1 < nu < 0.5` |

getters：`E` · `nu` · `kind = "ElasticIsotropic"`。这是**连续体（多轴）材料**（`NDMaterial`），供
`FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` 使用（见 [api-elements.md](api-elements.md)）；
按单元选项 `type` 自动生成平面应力 / 平面应变形式（3 分量 `[ε11, ε22, γ12]`，工程剪应变），
3D 单元（`Brick` / `SSPbrick`）使用三维形式（6 分量 `[ε11, ε22, ε33, γ12, γ23, γ31]`）。

- 平面应力：`σ = E/(1−ν²)·[[1,ν,0],[ν,1,0],[0,0,(1−ν)/2]]·ε`
- 平面应变：`σ = E/((1+ν)(1−2ν))·[[1−ν,ν,0],[ν,1−ν,0],[0,0,(1−2ν)/2]]·ε`
- 三维：`σ = λ tr(ε) I + 2μ ε`（`σ = [σ11, σ22, σ33, τ12, τ23, τ31]`）

**错误**：`E = NaN/Inf` 或 `nu = NaN/Inf` → `FeaError("nonFinite")`；`E ≤ 0` 或 `nu ∉ (−1, 0.5)` → `FeaError("badArgs")`；
未知选项键 / 缺参数 → `badArgs`。每个单元/积分点持有一份独立材料状态（在 `addElement` 时克隆）。

## `ElasticMembranePlateSection` — 线弹性膜-板壳截面（**M4-03**）

```js
const sec = new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `E` | `number` | 弹性模量，有限且 `> 0` |
| `nu` | `number` | 泊松比，有限且 `-1 < nu < 0.5` |
| `h` | `number` | 壳厚，有限且 `> 0` |

getters：`E` · `nu` · `h` · `kind = "ElasticMembranePlateSection"`。这是**壳截面对象**，供
`ShellMITC4` 使用（`new ShellMITC4({ nodes, section: sec })`；同一 `sec` 可复用于多个壳单元）。
它定义膜（平面应力）、板弯曲（Mindlin–Reissner）、横向剪切与钻转稳定化本构：

- 膜：`C_m = E h/(1−ν²)·[[1,ν,0],[ν,1,0],[0,0,(1−ν)/2]]`（`N = C_m ε_m`）
- 弯：`D_b = E h³/(12(1−ν²))·[[1,ν,0],[ν,1,0],[0,0,(1−ν)/2]]`（`M = D_b κ`）
- 横向剪切：`Q = (5/6)·G·h·γ`，`G = E/(2(1+ν))`
- 钻转稳定化系数：`G·h`

**错误**：`E`/`nu`/`h` 任一 NaN/Inf → `FeaError("nonFinite")`；`E ≤ 0`、`nu ∉ (−1, 0.5)`、`h ≤ 0` →
`FeaError("badArgs")`；缺键 / 未知键 / 非数值 → `badArgs`。不实现 OpenSees 的 `rho` 参数（静力壳无质量）。

## `Steel01` — 单轴双线性随动硬化钢（**M2-02**）

```js
const steel = new Steel01({ Fy: 10, E: 1000, b: 0.05 });
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `Fy` | `number` | 屈服应力，有限且 `> 0` |
| `E` | `number` | 初始弹性模量，有限且 `> 0` |
| `b` | `number` | 硬化比（屈服后切线 / E），`0 ≤ b < 1`；`b = 0` = 理想弹塑性 |

| 成员 | 说明 |
|---|---|
| `steel.Fy` `steel.E` `steel.b` | 读回参数 |
| `steel.kind` | `"Steel01"` |

**本构**（1D 率无关塑性，线性随动硬化；返回映射）：

```
H  = b·E/(1 − b)                     随动硬化模量
E_t = b·E                            屈服后切线

σ_tr = E·(ε − ε_p)       η = σ_tr − α
|η| ≤ Fy :  弹性   σ = σ_tr，切线 = E
|η| > Fy :  Δλ = (|η| − Fy)/(E + H)，s = sign(η)
            ε_p ← ε_p + Δλ·s   α ← α + H·Δλ·s   σ = σ_tr − E·Δλ·s   切线 = b·E
```

- 状态：塑性应变 `ε_p`、背应力 `α`（committed / trial 两份）；`commit` / `revert` 遵循 trial → commit 状态机。
- **零应变增量**（`ε == ε_commit`）：保持 committed 状态与切线（延续上一步的塑性/加载状态 —— 与 OpenSees 实测一致）。
- `|η| == Fy` 恰好屈服/恰在屈服面：走弹性分支（切线 `E`）。
- 滞回：卸载用 `E`；反向屈服后同样按 `b·E` 走（随动硬化 → 包辛格效应）。
  例（`Fy=10, E=1000, b=0.05`）：ε=0.03 → σ=11；卸载到 ε=0.01 → σ=−9；再压到 ε=0.005 → σ=−9.25。
- 完整验证向量（OpenSeesPy `Steel01` 15 点实测）见
  [`docs/specs/M2-02-steel01-newton.md`](../specs/M2-02-steel01-newton.md) §1.1。

**错误**：`Fy ≤ 0` / `E ≤ 0` / `b ∉ [0,1)` → `badArgs`；NaN/Inf → `nonFinite`。

## `ElasticPP` — 单轴弹性-理想塑性（**M2-05**）

```js
const m = new ElasticPP({ E: 1000, epsyP: 0.01, epsyN: -0.02 });   // eps0 可选（默认 0）
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `E` | `number` | 弹性模量，`> 0` |
| `epsyP` | `number` | 受拉屈服应变，`> 0`（`σ_y⁺ = E·epsyP`） |
| `epsyN` | `number` | 受压屈服应变，`≠ 0`（**传入 `> 0` 会取相反数**，与 OpenSees 一致）；`σ_y⁻ = E·epsyN` |
| `eps0` | `number` | 初始应变（默认 0）；有效应变 `ε_eff = ε − eps0` |

getters：`E` · `epsyP` · `epsyN`（取反后）· `eps0` · `kind = "ElasticPP"`。

**本构**（无硬化，`σ_y⁺ = E·epsyP`、`σ_y⁻ = E·epsyN`，状态 = 塑性应变 `ε_p`）：

```
σ_tr = E·(ε_eff − ε_p)
σ_tr ≥ σ_y⁺ → σ = σ_y⁺，ε_p ← ε_eff − σ_y⁺/E，Et = 0
σ_tr ≤ σ_y⁻ → σ = σ_y⁻，ε_p ← ε_eff − σ_y⁻/E，Et = 0
否则        → σ = σ_tr，Et = E
```

**错误**：`E ≤ 0` / `epsyP ≤ 0` / `epsyN = 0` → `badArgs`；NaN/Inf → `nonFinite`。
OpenSeesPy 19 点实测路径见 [`docs/specs/M2-05a-materials-elasticpp-steel02.md`](../specs/M2-05a-materials-elasticpp-steel02.md) §1；
单杆循环 golden `tests/golden/L2_materials.json`。

## `Steel02` — Giuffré–Menegotto–Pinto 钢（**M2-05**）

```js
const s = new Steel02({ Fy: 60, E: 29000, b: 0.01 });               // R0=15, cR1=0.925, cR2=0.15
const s2 = new Steel02({ Fy: 60, E: 29000, b: 0.01, R0: 18, cR1: 0.9, cR2: 0.1 });
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `Fy` | `number` | 屈服应力，`> 0` |
| `E` | `number` | 初始弹性模量，`> 0`（`ε_y = Fy/E`） |
| `b` | `number` | 屈服后切线比，`0 ≤ b < 1` |
| `R0` | `number` | 过渡曲率（默认 15，`> 0`） |
| `cR1` | `number` | 曲率软化参数（默认 0.925，`≥ 0`） |
| `cR2` | `number` | 曲率软化参数（默认 0.15，`> 0`：`cR2+ξ` 是分母） |

getters：`Fy` · `E` · `b` · `R0` · `cR1` · `cR2` · `kind = "Steel02"`。

**本构**（每条分支以反向点 `(ε_r, σ_r)`、方向 `d = ±1` 定义）：

```
ε_0 = d·ε_y + (E·ε_r − σ_r)/(E(1−b))       σ_0 = σ_r + E(ε_0 − ε_r)
ε*  = (ε − ε_r)/(ε_0 − ε_r)
σ   = σ_r + (σ_0 − σ_r)·[ b·ε* + (1−b)·ε*/(1+|ε*|^R)^{1/R} ]
Et  = [ b + (1−b)/(1+|ε*|^R)^{1+1/R} ]·(σ_0 − σ_r)/(ε_0 − ε_r)
```

- 分支起点（首次加载 / 反向）：`ξ = |ε_m − ε_0|/ε_y`（`ε_m` = `ε_max`（正向）或 `ε_min`（反向）；
  `ε_max/ε_min` 初值 `±ε_y`），`R = R0·(1 − cR1·ξ/(cR2+ξ))`；`R` 在分支内不变。
- 零应变增量 → 保持 committed 应力/切线；方向改变 → 以 committed 点为新反向点（新分支）。
- 各向同性硬化参数 `a1..a4`、`sigInit` **未暴露**（= OpenSees 默认 `a1 = 0`，关闭）。
- OpenSeesPy 30 点循环实测（σ / Et 1e-8 内一致）见 spec M2-05a §2；单杆循环 golden 同 `L2_materials.json`。

**错误**：`Fy ≤ 0` / `E ≤ 0` / `b ∉ [0,1)` / `R0 ≤ 0` / `cR1 < 0` / `cR2 ≤ 0` → `badArgs`；NaN/Inf → `nonFinite`。

## `Concrete02` — Kent–Scott–Park 混凝土 + 线性受拉软化 + 循环退化（**M2-05c**）

```js
import { Concrete02 } from "fea.js";
const c = new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02, lambda: 0.1, ft: 0.4, Ets: 200 });
new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });   // lambda=0.1, ft=0.4, Ets=200（缺省）
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `fpc` | `< 0` | 受压峰值强度 |
| `epsc0` | `< 0` | 峰值应变 |
| `fpcu` | `≤ 0` | 残余强度 |
| `epsU` | `< epsc0` | 残余强度对应的应变 |
| `lambda` | `(0, 1]`，缺省 0.1 | `epsU` 处卸载斜率与初始斜率之比 |
| `ft` | `> 0`，缺省 `0.1·|fpc|` | 抗拉强度 |
| `Ets` | `> 0`，缺省 `0.1·|fpc|/|epsc0|` | 受拉软化刚度（斜率绝对值） |

getters：`fpc epsc0 fpcu epsU lambda ft Ets kind="Concrete02"`。

**本构要点**（完整分段规则/闭式见 [`docs/specs/M2-05c-concrete02.md`](../specs/M2-05c-concrete02.md)）：
- 受压包络 = Kent–Scott–Park（抛物线上升 → 线性下降 → 残余平台，形态同 `Concrete01`）；`E0 = 2fpc/epsc0`。
- 循环卸载/再加载：受压极值点 `(ε_c,σ_c)` 决定残余应变 `ε_p`、再加载割线 `E_sec`（过 `(ε_p,0)` 与 `(ε_c,σ_c)`）、
  卸载第二段 `E2 = E_sec/2`：卸载先以 `E0` 从 `(ε_c,σ_c)` 到折点 `ε_k`，再以 `E2` 指向 `(ε_p,0)`；折返回压先 `E0`
  再沿 `E_sec(ε−ε_p)` 回到 `(ε_c,σ_c)`；`ε_c` 再刷新时参数按 `x=ε_c/epsc0` 分段闭式重算。
- 受拉：线性上升 `E0` 到 `ft`（`ε_cr=ft/E0`）→ 线性软化 `−Ets` 至 0（`ε_tu=ε_cr+ft/Ets`）；整体随 `ε_p` 平移；
  受拉卸载过 `(ε_p,0)`（斜率 `E_tu = σ_t/ε'_t`，跨受压循环保留）；`ε−ε_p ≥ ε_tu` 后受拉耗尽（此后恒 0）。
- 错误：`NaN/Inf` → `nonFinite`；参数越界 → `badArgs`。可用作 `Truss` 与纤维截面 patch/layer 的 `material`。
- 未做：`Hysteretic` → backlog。验证：`tests/golden/L2_concrete02.json`（41 点材料路径 + 76 步 truss cycle）。
- `Concrete04` / `BoucWen`（M7-03）同样支持 `toJSON()/saveBinary()` 快照（committed+trial 全状态；见 api-model.md）。

## `Concrete04` — Popovics 混凝土 + Karsan–Jirsa 卸载/再加载 + 指数受拉软化（**M7-03**）

```js
import { Concrete04 } from "fea.js";
const c = new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000, ft: 0.4, etu: 0.001, beta: 0.5 });
new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000 });  // ft=0, etu=0, beta=0.1（缺省）
new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000, ft: 0.4, etu: 0.001 }); // beta=0.1
```

| 选项 | 默认 | 约束 | 说明 |
|---|---|---|---|
| `fpc` | — | `< 0` | 28 天抗压强度（压为负） |
| `epsc0` | — | `< 0` | 峰值应变 |
| `epscu` | — | `< epsc0` | 压碎应变（应变 `< epscu` 后受压恒 0） |
| `Ec0` | — | `> 0` 且 `> fpc/epsc0` | 初始弹性模量（Popovics 形状参数 `r = Ec0/(Ec0-fpc/epsc0)`） |
| `ft` | `0` | `≥ 0` | 抗拉强度；`0` 关闭受拉 |
| `etu` | `0` | `≥ 0` | 极限拉应变；仅给 `ft` 未给 `etu` 时受拉关闭（与 OpenSees 3.8 5 参数行为一致） |
| `beta` | `0.1` | `(0, 1]` | `etu` 处残余拉应力与 `ft` 之比（指数软化） |

getters：`fpc` · `epsc0` · `epscu` · `Ec0` · `ft` · `etu` · `beta` · `kind = "Concrete04"`。

**本构要点**（完整公式/分支规则见 [`docs/specs/M7-03-materials-boucwen-concrete04.md`](../specs/M7-03-materials-boucwen-concrete04.md)）：
- 受压包络 Popovics：`σ = fpc·r·x/(r−1+x^r)`（`x = ε/epsc0`），切线为其解析导数；`σ(epsc0)=fpc`、`initialTangent=Ec0`。
- 卸载/再加载 Karsan–Jirsa：残余应变 `ε_p = ρ·epsc0`（`η = ε_min/epsc0`；`η<2: ρ=0.145η²+0.13η`，
  否则 `ρ=0.707(η−2)+0.834`），卸载线斜率 `E_un = min(σ_min/(ε_min−ε_p), Ec0)`；若被 `Ec0` 截断
  （峰前早期卸载），有效 `ε_p = ε_min − σ_min/Ec0`；`ε_p<ε<0` 间隙 σ=0；再加载沿同一卸载线返回旧峰值，再沿包络更新。
- 受拉：`ε≤ε_cr=ft/Ec0` 线性 `Ec0·ε`；`ε_cr<ε≤etu` 指数 `ft·beta^((ε−ε_cr)/(etu−ε_cr))`；
  `ε>etu` 受拉失效（此后受拉恒 0，受压仍可）。受拉卸载/再加载为过原点割线（斜率 `σ_tmax/ε_tmax`）。
- 压碎（`ε<epscu`）与受拉失效互相独立、均不可逆；`ε==0` 切线按到达方向与历史（见 spec §3.2）；
  零增量按 `|Δε| < f64::EPSILON`（= OpenSees `DBL_EPSILON`）保持 committed 状态（trial 应变/切线不变）。
- 错误：NaN/Inf → `nonFinite`；正 `fpc/epsc0/epscu`、`epscu≥epsc0`、`Ec0≤0` 或 `≤fpc/epsc0`、`ft<0`、
  `etu<0`、`beta∉(0,1]` → `badArgs`（OpenSees 3.8 会静默取负正值压缩参数并不做范围校验，差异见 spec §5）。
- 可用于 `Truss` 与纤维截面 patch/layer；golden `tests/golden/M7_materials_concrete04.json`（9 组 138 点，应力/切线 ≤1e-8）。

## `BoucWen` — Bouc–Wen–Baber–Noori 光滑滞回 + 退化/捏缩（**M7-03**）

```js
import { BoucWen } from "fea.js";
const bw = new BoucWen({
  alpha: 0.02, ko: 1000, n: 1, gamma: 0.5, beta: 0.5,
  Ao: 1, deltaA: 0.05, deltaNu: 0.02, deltaEta: 0.02,
});
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `alpha` | `[0, 1)` | 屈服后/初始刚度比（`E_t → alpha·ko` 大应变渐近） |
| `ko` | `> 0` | 初始弹性刚度（`initialTangent = α·ko + (1−α)·ko·Ao`） |
| `n` | `> 0` | 光滑过渡指数（越大过渡越尖锐） |
| `gamma` | 有限（不限符号） | 滞回环形状参数（`β+γ<0 & β−γ>0` 硬化；`β+γ=0` 准线性） |
| `beta` | 有限（不限符号） | 滞回环形状参数 |
| `Ao` | `> 0` | `A(0)`（切线/强度控制） |
| `deltaA` | `≥ 0` | `A` 随滞回耗能退化率 |
| `deltaNu` | `≥ 0` | 强度退化率 `ν` |
| `deltaEta` | `≥ 0` | 刚度退化率 `η` |

9 个参数全部必填（无默认值；OpenSees 3.8 同）。getters：`alpha` · `ko` · `n` · `gamma` · `beta` · `Ao` ·
`deltaA` · `deltaNu` · `deltaEta` · `kind = "BoucWen"`。

**本构要点**（完整离散/切线公式见 spec M7-03 §2）：
- `F = α·ko·ε + (1−α)·ko·z`；`dz/dε = [A − ν·(β|dε||z|^{n−1}z + γ·dε·|z|^n)]/η`；
  `A=Ao−δA·e`、`ν=1+δNu·e`、`η=1+δEta·e`，滞回耗能 `e = e_commit + (1−α)·ko·Δε·z`。
- 每步隐式后向 Euler + Newton（每步固定从 `z=0.01` 起算，`|Δz|≤1e-8`、最多 20 次；与 OpenSees 3.8 默认一致），切线为隐函数解析微分。
- 初始切线 `initialTangent = α·ko + (1−α)·ko·Ao`（构造初值与 `revertToStart` 同此式）；`setTrialStrain(0)` 处 `z=0` 切线为 `ko`。
- 反向/卸载 `sign(Δε·z)` 改变滞回项符号形成光滑环；零增量保持应力、切线按公式重算（`z=0` 为 `ko`）。
- 迭代后检查残差 `|f|≤1e-8`、有限性与 `|f_z|`：未收敛/奇异 → `FeaError("convergence")`（`iter`/`norm`），
  非有限 → `FeaError("nonFinite")`；两者均回滚 trial 到 committed 状态，之后可继续调用或 `revert()`。
  （OpenSees 3.8 对未收敛仅告警并返回最后迭代值——差异见 spec §5。）
- 错误：缺失参数 → `badArgs`；NaN/Inf → `nonFinite`；`ko≤0`、`n≤0`、`Ao≤0`、`alpha∉[0,1)`、`delta*<0`
  → `badArgs`（OpenSees 3.8 仅校验参数个数、不做范围校验；其可选 `tol/maxNumIter` 未暴露，固定默认）。
- 可用于 `Truss` 与纤维截面 patch/layer；golden `tests/golden/M7_materials_boucwen.json`（8 组 114 点，应力/切线 ≤1e-8）。

## `Concrete01` — 单轴 Kent–Scott–Park 混凝土（**M2-03**）

```js
const conc = new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `fpc` | `number` | 峰值压应力，有限且 `< 0`（压为负） |
| `epsc0` | `number` | 峰值应变，有限且 `< 0` |
| `fpcu` | `number` | 残余压应力，有限且 `≤ 0` |
| `epsU` | `number` | 压碎应变，有限且 `< epsc0` |

| 成员 | 说明 |
|---|---|
| `conc.fpc` `conc.epsc0` `conc.fpcu` `conc.epsU` | 读回参数（getter） |
| `conc.kind` | `"Concrete01"` |

**本构**（Scott–Park 修正 Kent–Park 包络 + Karsan–Jirsa 卸载；**无受拉**；初始切线 `Ec0 = 2·fpc/epsc0`，`η = ε/epsc0`）：

```
ε > epsc0            上升抛物线   σ = fpc (2η − η²)                         Et = Ec0 (1 − η)
epscu < ε ≤ epsc0    线性下降段   σ = fpc + tan·(ε − epsc0)                 Et = tan
                                  tan = (fpc − fpcu)/(epsc0 − epscu)
ε ≤ epscu            残余平台     σ = fpcu                                   Et = 0
ε > 0                受拉         σ = 0, Et = 0
```

- **卸载 / 再加载**：过 `(ε_end, 0)` 的直线，斜率 `E_u`；到新的最小受压应变时按 Karsan–Jirsa 更新：

```
temp = min(ε_min, epscu)   η = temp/epsc0
ratio = 0.145η² + 0.13η (η<2)  或  0.707(η−2) + 0.834 (η≥2)
ε_end = ratio·epsc0
temp1 = ε_min − ε_end,  temp2 = σ_min/Ec0
temp1 ≤ temp2  →  E_u = σ_min/temp1    （(ε_min,σ_min) → (ε_end,0)）
否则            →  ε_end = ε_min − temp2, E_u = Ec0 （按初始切线卸载）
```

- 再加载（受压）沿再加载直线 `σ = E_u(ε − ε_end)`；若旧卸载线的延拓应力更高，取高者（OpenSees 实测行为）。
- 参数：`fpc ≥ 0` / `epsc0 ≥ 0` / `fpcu > 0` / `epsU ≥ epsc0` → `badArgs`；NaN/Inf → `nonFinite`。

**验证**（OpenSeesPy `Concrete01 −4 −0.002 −0.5 −0.02`，29 点路径逐点 commit）：见
[`docs/specs/M2-03-fiber-section-moment-curvature.md`](../specs/M2-03-fiber-section-moment-curvature.md) §1
（`−0.002 → σ=−4, Et=−194.444`；`−0.01 → σ=−2.444444`；`−0.02 起 σ=−0.5`；从 `−0.03` 卸到 `−0.018 → σ=−0.147474, Et=29.3772`）。

## 用法

```js
const steel = new Elastic({ E: 3000 });
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 5,  material: steel })); // 同一个 steel 可以复用

// 非线性材料 + Newton 迭代（见 api-analysis.md）
const s1 = new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 10, E: 1000, b: 0.05 }) });

// Concrete01 也能直接接 Truss（单轴受压杆）；更常见是放进 FiberSection（见 api-elements.md）
const c = new Truss({ i: n1, j: n2, A: 4, material: new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 }) });
```

> 两个单元各自持有一份材料克隆；`e1` 的应变/塑性状态不会污染 `e2`。

## 自定义单轴材料（JS 类注册）

不需要改 Rust / 编译 wasm：用 `registerUniaxialMaterial(name, proto)` 注册一个**原型对象**，之后在
模型里用材料规格 `{ kind: "<注册名>", ...参数 }` 即可（`Truss` 与 `FiberSection` 的
`RectPatch` / `CircPatch` / `StraightLayer` 都接受）。

```js
import {
  registerUniaxialMaterial, Model, Truss, NewtonRaphson, DisplacementControl,
} from "fea.js";

// 弹性-理想塑性 MyDamper：状态全部存于实例自有属性（方法以 this = 实例 调用）
const MyDamperProto = {
  trial: 0, commitStrain: 0, epsP: 0, commitEpsP: 0, sig: 0, tan: 0, commitTan: 0,
  setTrialStrain(strain, rate) {
    this.trial = strain;
    let sig = this.E * (strain - this.epsP);
    let tan = this.E;
    if (sig > this.Fy) { sig = this.Fy; this.epsP = strain - this.Fy / this.E; tan = 0; }
    else if (sig < -this.Fy) { sig = -this.Fy; this.epsP = strain + this.Fy / this.E; tan = 0; }
    this.sig = sig; this.tan = tan;
  },
  stress() { return this.sig; },
  tangent() { return this.tan; },
  commit() { this.commitStrain = this.trial; this.commitEpsP = this.epsP; this.commitTan = this.tan; },
  revert() { this.trial = this.commitStrain; this.epsP = this.commitEpsP; this.tan = this.commitTan; },
  clone() { const c = Object.create(MyDamperProto); Object.assign(c, this); return c; },
};

registerUniaxialMaterial("MyDamper", MyDamperProto);

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
n1.fix("all"); n2.fix("uy");
const el = m.addElement(
  new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper", E: 1000, Fy: 10 } }),
);
m.plainPattern().nodalLoad(n2, { fx: 1 });
const an = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});
an.run(2);
console.log(el.axialForce());   // 屈服后 ≈ 10
```

**必需方法**（都必须是函数，缺失 → `FeaError("badArgs")` 并列出方法名）：

| 方法 | 说明 |
|---|---|
| `setTrialStrain(strain, rate)` | 设 trial 应变 `strain` 与速率 `rate`，刷新应力/切线；抛异常 → `FeaError("other")` |
| `stress()` | 当前 trial 应力 |
| `tangent()` | 当前切线刚度 |
| `commit()` | 提交当前 trial 状态 |
| `revert()` | 回滚到上次提交状态（对应「revert to last commit」） |

**可选方法**：`getStrain()`（缺省由宿主记录最近 trial 应变）、`initialTangent()`（缺省用
`tangent()`）、`revertToStart()`（缺省仅清零宿主记录应变）、`clone()`（缺省按浅拷贝克隆实例：
`Object.create(proto)` + 复制实例自有可枚举属性）。

**约定与限制**

- 实例由 `Object.create(proto)` 创建，材料规格中除 `kind` 外的自有可枚举属性**浅拷贝**到实例
  （数值/字符串/数组/对象按值或引用拷贝；数组共享引用，需要独立副本请在 `clone()` 内深拷贝）。
- 方法以 `this = 实例` 调用；**状态必须写在 `this` 的自有属性上**（不要放在共享的 `proto` 上），
  否则多纤维/多单元会串状态。
- 每个 `Truss` / 纤维单元在 `addElement` 时各自实例化或 `clone()` 一份材料，互不影响。
- 注册名必须非空且不得与内置材料或已注册名称重名；`proto` 必须是非 `null`、非数组对象。
- 错误映射：`setTrialStrain` / `commit` / `revert` / `revertToStart` 抛异常 → `FeaError("other")`
  （消息含材料名与异常信息）；`stress()` / `tangent()` 抛异常或返回非数值 → `NaN`（下游以
  `nonFinite` / 不收敛报错）；`clone()` 抛异常或返回非法对象时退化为浅拷贝。
- 性能：每次材料调用都跨越 wasm↔JS 边界，教学/原型适用；性能敏感模型请用内置材料。
  JS 层不是安全边界；仅支持单轴材料（连续体材料用 `ElasticIsotropic`）。
- 完整示例见 [`examples/js_material_damper.js`](../../examples/js_material_damper.js)
  （`Truss` 循环 + 纤维悬臂梁 pushover）。

## 自定义材料与插件

除内置材料外，还可以：

- **JS class 单轴材料**：`registerUniaxialMaterial("MyDamper", proto)`，直接以 `{ kind: "MyDamper" }`
  进入 `Truss` / `FiberSection`；
- **WASM 插件**：`await loadWasmPlugin(source, { manifest })` 运行时加载 `.wasm` 单轴材料（`MyDamper`）
  或自定义单元（`Truss2`，`m.addElement({ kind: "Truss2", nodes: [i, j], ka, kt })`）；
- **原生 dylib（Rust）**：`feajs-plugin-host::LoadedPlugin::load(path).install(&mut registry)`。

详见 [插件与自定义材料（plugins.md）](plugins.md) 与 [`docs/plugins.md`](../plugins.md)。

## 还没做的（M2 之后）

- `Hysteretic`（三线性骨架 + 捏缩/损伤）→ backlog
- 材料应变探针（`setTrialStrain` / `stress()` / `tangent()` 直接调）→ 未暴露
- `Parallel` / `Series` 组合、更多 `NDMaterial`（三维 `Brick` 等）→ 后续里程碑
