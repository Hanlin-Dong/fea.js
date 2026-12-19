# API · 材料（`Elastic`）

材料是**可复用的规格对象**：`new Elastic({ E })` 不消耗、不绑 tag，可以同时传给任意多个单元
（每个单元在 `addElement` 时拿一份自己的克隆，提交/回滚状态互不影响）。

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

**错误**：`E = NaN` / `Infinity` → `FeaError("nonFinite")`；`E ≤ 0` → `FeaError("badArgs")`。

**本构**：

```
σ = E · ε            (Hooke)
```

线性：`stress = E * strain`，`tangent = initial_tangent = E`，与历史无关（commit / revert 不改变结果，
但仍遵循 trial → commit 状态机，为将来非线性材料铺路）。

## 用法

```js
const steel = new Elastic({ E: 3000 });
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 5,  material: steel })); // 同一个 steel 可以复用
```

> 两个单元各自持有一份 `steel` 的克隆；`e1` 的应变状态不会污染 `e2`。

## 还没做的（M2+）

- 材料应变探针：`steel.setTrialStrain(eps); steel.stress(); steel.tangent();`（M2）
- 非线性材料：`Steel01`、`Concrete01`、`ElasticPP`、`Hysteretic`、`Parallel` / `Series`（M2）
- 其他材料类型（nD、截面）：`M4+` / `M2`
- 从材料读 `response(path)`：`M2+`
