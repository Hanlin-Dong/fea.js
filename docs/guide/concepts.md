# 核心概念（Concepts）

## 1. 维度与自由度：`ndm` / `ndf`

```js
new Model({ ndm, ndf })
```

| 选项 | 含义 | 取值 |
|---|---|---|
| `ndm` | 空间维数（坐标个数） | 1–3 |
| `ndf` | 每个节点的自由度数 | 1–6 |

- **dof 顺序**：先平动、后转动，按 `ndm`/`ndf` 决定：`ndm=2, ndf=2` → `[ux, uy]`；`ndm=2, ndf=3` → `[ux, uy, rz]`；`ndm=3, ndf=3` → `[ux, uy, uz]`；`ndm=3, ndf=6` → `[ux, uy, uz, rx, ry, rz]`。
- 2D 结构常用 `ndm: 2, ndf: 2`（只要 `ux, uy`）或 `ndm: 2, ndf: 3`（`ux, uy, rz`，梁柱模型）；3D 常用 `ndm: 3, ndf: 3` 或 `ndf: 6`。
- `Truss` 只用前 `ndm` 个平动 dof（所以要求 `ndf >= ndm`）。
- **壳单元 `ShellMITC4`** 要求 `ndm = 3, ndf = 6`（每节点 `[ux, uy, uz, rx, ry, rz]`）；壳截面用 `ElasticMembranePlateSection({ E, nu, h })`。
- **刚性隔板 `m.rigidDiaphragm({ direction, master, nodes })`** 同样要求 `ndm = 3, ndf = 6`；约束同平面主从节点的面内平动与绕法向转动（见 [api-analysis](api-analysis.md)）。
- **等自由度 `m.equalDOF(master, slave, dofs)` 与刚性连接 `m.rigidLink("bar" | "beam", master, slave)`**（**M7-09**）对任意合法 `ndm/ndf` 生效（`"beam"` 仅 `ndm = 2, ndf = 3` 或 `ndm = 3, ndf = 6`）；与隔板共用同一主从变换 `u_full = T·u_retained`，支持范围同为静力 `LoadControl` 全算法与 `MinUnbalDispNorm`（见 [api-analysis](api-analysis.md) 与 [api-model](api-model.md)）。

**dof 名字**：`"ux" "uy" "uz" "rx" "ry" "rz"`（哪些名字可用取决于模型的 `ndm`/`ndf`，例如 2D 框架 `ndf=3` 用 `"rz"`）；也接受 **1-based 数字**（`1 == "ux"`）；`"all"` = 全部 `ndf` 个 dof。`nodalLoad` 的 `fx/fy/fz/mx/my/mz` 同理（`mz` 在 `ndm=2, ndf=3` 里映射到 `rz`）。

**全局自由度排序**：节点 tag 升序 × 每节点 `ndf` —— 这个顺序决定 `m.reactions()` 的展开顺序。

## 2. tag

- `addNode(tag, ...coords)`：`tag` 由**用户给定**（整数，重复 → `badArgs`）。
- `addElement(...)`：单元 tag **自动分配**（1, 2, 3 …，按添加顺序）；返回值 `ElementRef.tag` 可读。
- `Truss` 的 `i` / `j` 传的是 `Node` 句柄（`m.addNode(...)` 的返回值），不是 tag 数字。

## 3. 单位

库**不内置单位检查**：用户自己保持单位一致（例如 kip-inch-sec 或 kN-m-s 都行，只要 `E`、`A`、`L`、`F` 自洽）。

## 4. 数值约定

- 所有向量返回 **`Float64Array`**（新拷贝，长度 = `ndf` 或 `len(nodes)·ndf`）。
- 所有中间计算是 **f64**（`f64` SIMD / 标量），不降精度。
- 输入任何 `NaN` / `±Infinity` → 抛 `FeaError`，`code = "nonFinite"`（不会崩溃、不会把 `Infinity` 留在结果里）。

## 5. 状态：trial / committed

每个节点位移、每个材料的应变都有两份：**trial**（本步试探）与 **last-commit**（上一收敛步）。

- 一步成功 → `commit_state()`：trial 写入 commit。
- 一步失败（如 `singular`）→ 状态保持在上一个收敛步（回滚），并抛错。
- 读取类方法（`disp()`、`reactions()`、`axialForce()`）读的是当前（= 最近一次成功 commit 的）状态。

## 6. 荷载与伪时间 t（静态）

- `m.plainPattern(series?)` 建一个 Plain 荷载模式；`p.nodalLoad(node, { fx?, fy?, fz?, mx?, my?, mz? })` 加节点荷载（未给的分量 = 0）；连续体单元可用 `p.eleLoad(elRef, { type: "bodyForce" | "surfaceLoad", values, edge?, face? })` 加体荷载 / 边荷载（2D 用 `edge`）/ 面荷载（3D 用 `face`，与 `edge` 同义互斥；等价节点荷载；见 [api-analysis.md](api-analysis.md)）。
- 静力 `LoadControl`：**每调用一次 `a.run(1)`，伪时间 `t += 1`**；本步荷载
  `P(t) = pattern_factor · series.factor_at(t) · p_load`（**没有**额外的 λ 乘子）。
- `series` 是时间序列，默认 `new LinearSeries()`（`factor(t) = t`）：
  - `LinearSeries` → 荷载随 t 线性增长 → 位移 `[u₁, 2u₁, 3u₁, …]`
  - `ConstantSeries` → 荷载恒定 → 每步都是同一个平衡解
  - `new LinearSeries({ factor: f })` / `new ConstantSeries({ factor: f })` → 乘上系数 f
- 目前每个 `Analysis` 只有一个荷载模式；多模式叠加、`Path` / `Trig` 等时间序列在 M3 补。

## 7. 错误模型：`FeaError`

所有错误都是 **JS 异常**：`err instanceof Error`，并且

```js
err.name    // "FeaError"
err.code    // 稳定字符串错误码
err.message // 可读信息
```

| `code` | 含义 | 例子 |
|---|---|---|
| `badArgs` | 参数错误（未知选项、重复 tag、越界、`A ≤ 0`） | `new Elastic({ E: 0 })`、`fix("bogus")` |
| `notFound` | 找不到对象（节点/单元） | `Truss` 引用了不存在的节点 |
| `nonFinite` | 输入或中间量 `NaN`/`Inf` | `m.addNode(3, NaN, 0)` |
| `singular` | 线性方程组奇异（如约束不足） | 无约束模型的 `run(1)` |
| `unimplemented` | 功能/选项存在但尚未实现 | `m.analysis("static", { numberer: "rcm" })`、`m.analysis("static", { algorithm: { kind: "KrylovNewton" } })` |
| `convergence` | 迭代不收敛（M2+） | — |
| `disposed` | 句柄所属 Model 已失活（M5+） | — |
| `abiMismatch` · `io` · `other` | 插件 ABI / IO / 其他 | — |

**不返回错误码**：失败就是抛异常。**不静默忽略**：未实现的选项直接 `unimplemented`。

```js
try {
  m.analysis("static", { solver: "nope" });
} catch (e) {
  console.log(e.name, e.code); // FeaError badArgs
}
```

## 8. 版本

```js
import { version } from "fea.js"; // "0.0.2-dev"
```
