# API · 材料（`Elastic` · `Steel01`）

材料是**可复用的规格对象**：`new Elastic({ E })` / `new Steel01({ Fy, E, b })` 不消耗、不绑 tag，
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

## 用法

```js
const steel = new Elastic({ E: 3000 });
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 5,  material: steel })); // 同一个 steel 可以复用

// 非线性材料 + Newton 迭代（见 api-analysis.md）
const s1 = new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 10, E: 1000, b: 0.05 }) });
```

> 两个单元各自持有一份材料克隆；`e1` 的应变/塑性状态不会污染 `e2`。

## 还没做的（M2 后续）

- `Concrete01` / `Concrete02`、`Steel02`（Giuffré-Menegotto-Pinto）、`ElasticPP`、`Hysteretic` → M2 后续
- 材料应变探针（`setTrialStrain` / `stress()` / `tangent()` 直接调）→ 未暴露
- `Parallel` / `Series` 组合、截面/连续体材料 → M2+ / M4
