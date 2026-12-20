# 材料（Materials）

材料对象是**可复用的规格**：同一个实例可以传给多个单元 / 截面的多个 patch/layer（内部各自独立演化状态）。

```js
import { Elastic, ElasticIsotropic, ElasticMembranePlateSection, Steel01, Steel02, ElasticPP, Concrete01, Concrete02 } from "fea.js";
```

所有材料的共同约定：

- 全部参数必须是有限数：`NaN` / `Infinity` → `FeaError("nonFinite")`；越界 → `FeaError("badArgs")`。
- 每个类都有 `kind` getter（如 `"Steel01"`）与各参数字段的只读 getter。
- 单轴材料（`Elastic` / `Steel01` / `Steel02` / `ElasticPP` / `Concrete01` / `Concrete02`）可作为 `Truss` 的 `material`，也可作为 `FiberSection` 的 `RectPatch` / `CircPatch` / `StraightLayer` 的 `material`。
- 连续体材料（`ElasticIsotropic`）作为 `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` 的 `material`（见[单元](elements.md)）。
- 壳截面（`ElasticMembranePlateSection`）作为 `ShellMITC4` 的 `section`（见[单元](elements.md)）。

---

## `Elastic` — 线弹性

```js
new Elastic({ E: 29000 });
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `E` | `> 0` | 弹性模量 |

`σ = E·ε`，切线恒为 `E`。

## `ElasticIsotropic` — 线弹性各向同性连续体材料

```js
new ElasticIsotropic({ E: 1000, nu: 0.25 });
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `E` | `> 0` | 弹性模量 |
| `nu` | `−1 < nu < 0.5` | 泊松比 |

getters：`E` · `nu` · `kind = "ElasticIsotropic"`。用于 2D 连续体单元（`FourNodeQuad` / `Tri31` / `SSPquad`）
与 3D 实体单元（`Brick` / `SSPbrick`）：2D 按单元选项 `type`（`"PlaneStress"` / `"PlaneStrain"`）使用对应
应力形式（3 分量 `[ε11, ε22, γ12]`，工程剪应变）；3D 使用 6 分量形式
（`[ε11, ε22, ε33, γ12, γ23, γ31]` / `[σ11, σ22, σ33, τ12, τ23, τ31]`）。每个单元/积分点持有一份独立材料状态。

## `ElasticMembranePlateSection` — 线弹性膜-板壳截面

```js
new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `E` | `> 0` | 弹性模量 |
| `nu` | `−1 < nu < 0.5` | 泊松比 |
| `h` | `> 0` | 壳厚 |

getters：`E` · `nu` · `h` · `kind = "ElasticMembranePlateSection"`。用于 `ShellMITC4` 平壳单元，定义：

- 膜（平面应力）：`N = E h/(1−ν²)·[[1,ν,0],[ν,1,0],[0,0,(1−ν)/2]]·ε_m`
- 板弯曲（Mindlin–Reissner）：`M = E h³/(12(1−ν²))·[[1,ν,0],[ν,1,0],[0,0,(1−ν)/2]]·κ`
- 横向剪切：`Q = (5/6)·G·h·γ`，`G = E/(2(1+ν))`
- 钻转稳定化系数：`G·h`

NaN/Inf → `FeaError("nonFinite")`；`E ≤ 0`、`nu ∉ (−1, 0.5)`、`h ≤ 0`、缺键/未知键 → `FeaError("badArgs")`。
同一截面对象可复用于多个壳单元。不包含质量密度（静力壳无质量）。

## `Steel01` — 双线性随动硬化钢

```js
new Steel01({ Fy: 60, E: 29000, b: 0.01 });
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `Fy` | `> 0` | 屈服强度 |
| `E` | `> 0` | 初始弹性模量 |
| `b` | `[0, 1)` | 屈服后切线刚度比：屈服后切线 = `b·E`（塑性模量 `H = bE/(1−b)`） |

两条直线（弹性段 `E` + 随动硬化段 `bE`）的经典双线性模型；反向加载时弹性卸载、再沿新的屈服点前进。

## `Steel02` — Giuffré–Menegotto–Pinto 钢（光滑过渡）

```js
new Steel02({ Fy: 60, E: 29000, b: 0.01 });                          // R0=15, cR1=0.925, cR2=0.15
new Steel02({ Fy: 60, E: 29000, b: 0.01, R0: 18, cR1: 0.9, cR2: 0.1 });
```

| 选项 | 默认 | 约束 | 说明 |
|---|---|---|---|
| `Fy` | — | `> 0` | 屈服强度 |
| `E` | — | `> 0` | 初始弹性模量 |
| `b` | — | `[0, 1)` | 硬化比 |
| `R0` | `15` | `> 0` | 过渡曲率参数（初始值） |
| `cR1` | `0.925` | `≥ 0` | `R` 退化参数 |
| `cR2` | `0.15` | `> 0`（`cR2 + ξ` 是分母） | `R` 退化参数 |

- `R(ξ) = R0 · (1 − cR1·ξ/(cR2 + ξ))`，`ξ` 为按当前最大/最小应变历史归一化的加载幅度；`R` 在每条分支起点算一次、分支内保持不变。
- 各向同性硬化参数（`a1..a4`）与初始应力 `sigInit` 当前未暴露（等同关闭）。

getters：`Fy` · `E` · `b` · `R0` · `cR1` · `cR2` · `kind = "Steel02"`。

## `ElasticPP` — 弹性-理想塑性

```js
new ElasticPP({ E: 29000, epsyP: 0.002, epsyN: -0.002 });
new ElasticPP({ E: 29000, epsyP: 0.002, epsyN: 0.002, eps0: 0.0005 });  // epsyN>0 → 自动取 −0.002
```

| 选项 | 默认 | 说明 |
|---|---|---|
| `E` | — | 弹性模量（`> 0`） |
| `epsyP` | — | 受拉屈服应变（`≠ 0`；`σ_y⁺ = E·epsyP`） |
| `epsyN` | — | 受压屈服应变（`≠ 0`；`σ_y⁻ = E·epsyN`；**传入 `> 0` 会取相反数**） |
| `eps0` | `0` | 初始应变偏置：有效应变 `ε_eff = ε − eps0` |

屈服前 `σ = E·ε_eff`，屈服后完美塑性（切线 = 0）。适合理想弹塑性钢/钢筋的简化模型。

## `Concrete01` — Kent–Scott–Park 混凝土（无受拉）

```js
new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `fpc` | `< 0` | 受压峰值强度 |
| `epsc0` | `< 0` | 峰值应变 |
| `fpcu` | `≤ 0` | 残余强度 |
| `epsU` | `< epsc0` | 残余强度对应的应变 |

受压包络：抛物线上升段（`0 ≥ ε ≥ epsc0`）→ 线性下降段（到 `(epsU, fpcu)`）→ 残余平台；
循环卸载/再加载使用 Karsan–Jirsa 规则（卸载指向内部点、再加载指向历史极值）。**受拉分支应力恒为 0**。

## `Concrete02` — Kent–Scott–Park + 线性受拉软化 + 循环退化

```js
new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02, lambda: 0.1, ft: 0.4, Ets: 200 });
new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });   // lambda=0.1, ft=0.4, Ets=200（缺省）
```

| 选项 | 默认 | 约束 | 说明 |
|---|---|---|---|
| `fpc` | — | `< 0` | 受压峰值强度 |
| `epsc0` | — | `< 0` | 峰值应变 |
| `fpcu` | — | `≤ 0` | 残余强度 |
| `epsU` | — | `< epsc0` | 残余强度对应的应变 |
| `lambda` | `0.1` | `(0, 1]` | `epsU` 处卸载斜率与初始斜率之比 |
| `ft` | `0.1·|fpc|` | `> 0` | 抗拉强度 |
| `Ets` | `0.1·|fpc|/|epsc0|` | `> 0` | 受拉软化刚度（斜率绝对值） |

本构要点：

- 受压包络 = Kent–Scott–Park（抛物线上升 → 线性下降 → 残余平台）；初始切线 `E0 = 2·fpc/epsc0`。
- 循环卸载 / 再加载：受压极值点决定残余应变 `ε_p`、再加载割线 `E_sec` 与卸载第二段 `E2 = E_sec/2`；
  卸载先 `E0` 再 `E2` 指向 `(ε_p, 0)`，折返回压先 `E0` 再沿 `E_sec(ε − ε_p)` 回到极值点。
- 受拉：线性上升 `E0` 到 `ft`（`ε_cr = ft/E0`）→ 线性软化 `−Ets` 到 0（`ε_tu = ε_cr + ft/Ets`）；受拉包络随 `ε_p` 平移；
  受拉卸载斜率 `E_tu` 跨受压循环保留；`ε − ε_p ≥ ε_tu` 之后受拉耗尽（应力恒 0）。
- 想模拟「混凝土 + 钢筋」的受拉贡献，也可把钢筋纤维单独建成 `Steel01` / `Steel02` 层。

getters：`fpc` · `epsc0` · `fpcu` · `epsU` · `lambda` · `ft` · `Ets` · `kind = "Concrete02"`。
