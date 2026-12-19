# API · 材料（`Elastic` · `Steel01` · `Concrete01`）

材料是**可复用的规格对象**：`new Elastic({ E })` / `new Steel01({ Fy, E, b })` / `new Concrete01({ fpc, epsc0, fpcu, epsU })` 不消耗、不绑 tag，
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

## 还没做的（M2 之后）

- `Concrete02`（带受拉软化）、`Steel02`（Giuffré-Menegotto-Pinto）、`ElasticPP`、`Hysteretic` → 以后
- 材料应变探针（`setTrialStrain` / `stress()` / `tangent()` 直接调）→ 未暴露
- `Parallel` / `Series` 组合、截面/连续体材料 → M2+ / M4
