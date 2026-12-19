# API · 单元（`Truss` / `ElementRef`）

## `Truss` — 2D/3D 线弹性桁架单元

```js
new Truss({ i, j, A, material })
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `i` | `Node` | 起点节点（`addNode` 的返回值），必须属于同一个 `Model` |
| `j` | `Node` | 终点节点 |
| `A` | `number` | 截面面积，有限且 `> 0` |
| `material` | `Elastic` | 单轴材料（`Elastic` 实例） |

**错误**：`A ≤ 0` → `badArgs`；`A` 为 `NaN`/`Inf` → `nonFinite`；`i`/`j` 不是 `Node` 句柄 → `badArgs`；
`material` 不是 `Elastic` → `badArgs`。
`addElement` 时若节点不存在 → `notFound`；若两节点重合（长度 0）→ 运行时 `badArgs`。

`Truss` 是**规格对象**（只存 `i.tag`、`j.tag`、`A`、`E`）；真正的单元在 `m.addElement(truss)` 时进入模型并拿到 tag。

## `ElementRef` — 单元句柄

```js
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
e1.tag;            // 1（自动分配，按添加顺序 1,2,3…）
e1.axialForce();   // 43.93518887597903
```

| 成员 | 说明 |
|---|---|
| `el.tag` | 单元 tag（number） |
| `el.axialForce()` | 杆轴力，**受拉为正**（`N = (EA/L₀)·cᵀ(u_j − u_i)`） |
| `el.force()` | 全局节点力向量 `K_e·d`（`Float64Array`，长度 `2·ndf`；`[−N c; +N c]`，仅前 `ndm` 个平动分量非零） |

> 为什么不是返回 `Truss` 本身？wasm 侧 `addElement(truss)` 会把规格 move 进模型，
> 无法再把同一对象返回给 JS；所以返回一个带 tag 的查询句柄。`Truss` 规格对象本身把同一个材料/面积复用到别的单元时仍可继续使用。

## 公式（线弹性、小变形）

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

**`el.force()` 的读法**：长度 `2·ndf`，前 `ndf` 个是 i 端、后 `ndf` 个是 j 端；
平动分量 = `[−N c_x, −N c_y, (−N c_z)]` / `[+N c_x, +N c_y, (+N c_z)]`。
i 端节点力 = 汇交于该节点的所有单元 i/j 端力之和；若该节点无外载，它就等于该节点反力
（Example 1.1 的 1 号节点 = golden `reactions["1"]`）。
