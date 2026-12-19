# API · 分析（`analysis` · `Analysis` · solvers）

## `m.analysis(kind, opts?)` → `Analysis`

```js
const a = m.analysis("static", { solver: "bandSPD" });
```

| 选项 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `kind` | `"static"` | — | M1 仅此一种；其他值 → `unimplemented` |
| `opts.solver` | string | `"bandGeneral"` | 线性解法器，可选值见下表 |
| `opts.integrator` | `LoadControl` | `new LoadControl({ stepSize: 1 })` | 静力荷载控制：每步 `t += stepSize`（`stepSize` 必须非 0 且有限） |
| `opts.algorithm` | `Linear` | `new Linear()` | 线性（一次求解）算法 |

> `opts.numberer` / `opts.constraints`：M1 未实现 → `unimplemented`（不会静默忽略）。
> 未知 solver 字符串 / 未知 `integrator` / `algorithm` 类型 → `FeaError("badArgs")`；
> 已知但未实现（`Newmark` / `DisplacementControl` / `NewtonRaphson` …）→ `unimplemented`（M2/M3）。

```js
const a = m.analysis("static", {
  solver: "bandGeneral",
  integrator: new LoadControl({ stepSize: 0.5 }),  // 每步 t += 0.5
  algorithm: new Linear(),
});
```

**M1 的分析语义**（= OpenSees 的 `Static` + `LoadControl` + `Linear` + plain 编号）：

- 每 `run(1)` 一步：伪时间 `t += stepSize`（默认 `1`）；施加 `P(t) = pattern_factor · series.factor_at(t) · p_load`；
  解一次线性方程（`iterations = [1]`），提交状态。
- **时间序列**决定荷载随 t 怎么变（OpenSees 实测，`tests/golden/L1_multistep.json`）：

  | 序列 | `factor(t)` | 3 步的位移（单杆，u₁ = 1.0） |
  |---|---|---|
  | `new LinearSeries()`（**默认**，`factor` 默认 1） | `factor · t` | `[1, 2, 3]` |
  | `new ConstantSeries()` | `factor`（恒定） | `[1, 1, 1]` |
  | `new LinearSeries({ factor: 2 })` | `2 t` | `[2, 4, 6]` |

  ```js
  const p = m.plainPattern(new ConstantSeries());          // 或 m.plainPattern(new LinearSeries({ factor: 1 }))
  const a = m.analysis("static");
  a.run(1);  // t=1
  a.run(1);  // t=2 …
  ```

  `LoadControl({ stepSize: 0.5 })` × 3 步 → `t = 0.5, 1.0, 1.5`，单杆位移 `u = 0.5, 1.0, 1.5`（OpenSees 探针实测）。

### solvers

| `solver` | 实现（faer 0.24） | 备注 |
|---|---|---|
| `"bandGeneral"`（默认） | 稀疏 LU（+AMD 排序） | 通用 |
| `"sparseGeneral"` | 同 sparse LU | |
| `"bandSPD"` / `"profileSPD"` | 稀疏 LLT（对称时）；否则/失败 → 回退 sparse LU | 用于对称正定 |
| `"sparseSYM"` | 同上（LLT → 回退 LU） | |
| `"fullGeneral"` | 稠密 partial-pivoting LU | 小模型 / 对照用 |
| `"diagonal"` | 对角（自写） | 仅对角占优的简单情形 |

> 6 种直接法在 Example 1.1 与 3D 桁架上结果一致到 1e-12（见 `tests/golden/*.json`）。
> 奇异系统（约束不足等）→ `FeaError("singular")`，状态（位移与 `time`）保持在上一个收敛步。

## `Analysis`

### `a.run(steps)` → `RunResult`

```js
const res = a.run(1);
// { ok: true, steps: 1, iterations: [1], time: 1 }
```

| 字段 | 类型 | 说明 |
|---|---|---|
| `ok` | `true` | 失败会直接抛 `FeaError`（不会返回 `ok:false`） |
| `steps` | `number` | 本次实际完成的步数 |
| `iterations` | `number[]` | 每步迭代次数（Linear 算法 = 每步 1） |
| `time` | `number` | 当前伪时间 t（每步 `+= stepSize`） |

`a.run(n)` = 连续 `n` 步（t 每步 `+stepSize`，默认 1）。默认 `LinearSeries` 下线性体系里 `run(1)` 两次 ⇒ 位移/反力翻倍；
若 `ConstantSeries` ⇒ 每步都是同一个平衡解。`run` 参数必须是**非负整数**（`NaN/Inf` → `nonFinite`；负数/小数 → `badArgs`）。

## 读结果（成功 `run` 之后）

```js
n4.disp();              // Float64Array(ndf)   节点位移
m.reactions();          // Float64Array(n·ndf) 支座反力（节点 tag 升序）
e1.axialForce();        // number             杆轴力（受拉为正）
e1.force();             // Float64Array(2·ndf) 单元杆端力
m.systemMatrix();       // { n, values, rowIndices, colIndices } 全局切线刚度 COO
```

- `m.reactions()`：长度 = `节点数 × ndf`；顺序 = 节点 tag 升序 × `[ux, uy, (uz), rx, …]`。
  固定 dof 上 = 支座反力；自由 dof 上 ≈ 0（数值误差 ~1e-14）。
- 平衡检查：`Σ reactions + Σ applied loads = 0`。

## 错误速查

| 调用 | 典型错误 |
|---|---|
| `m.analysis("transient")` | `unimplemented` |
| `m.analysis("static", { solver: "nope" })` | `badArgs` |
| `m.analysis("static", { algorithm: { kind: "NewtonRaphson" } })` | `unimplemented`（M1 只支持 `new Linear()`） |
| `m.analysis("static", { integrator: { kind: "Newmark" } })` | `unimplemented` |
| `m.analysis("static", { numberer: "rcm" })` / `{ constraints: "plain" }` | `unimplemented`（rcm 暂缓） |
| `new LoadControl({ stepSize: 0 })` / `{ stepSize: NaN }` | `badArgs` / `nonFinite` |
| `m.analysis("static", { integrator: 42 })` | `badArgs` |
| `a.run(1)`（约束不足） | `singular` |
| `a.run(1)`（荷载含 NaN） | `nonFinite` |
| `a.run(NaN)` / `a.run(-1)` | `nonFinite` / `badArgs` |

## 还没做的（M2+）

- `NewtonRaphson` / `ModifiedNewton` / 收敛判据（`normDispIncr`…）→ M2
- `DisplacementControl` → M2
- `transient` + `Newmark` / `HHT` → M3
- `numberer: "rcm"` 真正重编号 → **暂缓**（现在固定按 tag 升序 = plain）
- `constraints` 选项（`plain` 之外）→ 以后
- recorder → M3+
