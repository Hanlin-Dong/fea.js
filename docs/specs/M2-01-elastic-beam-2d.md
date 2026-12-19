# Spec M2-01 · 弹性梁柱 2D（ElasticBeamColumn2D + Linear2D）

> 状态：**已实现（2026-12-19）** —— M2 第一片；clean-room（只依据公开教材公式 + 本 spec，不参照 OpenSees 源码）
> 配套：`docs/02-feajs-开发计划.md` §M2 · `docs/04-feajs-JS-API设计.md` §2
> 验收数据：`tests/golden/L2_beam2d.json`（oracle：openseespy 3.8.0，dev-only）

---

## 0. 范围

**做**（这一片只做这些）：

- `new Linear2D()` — 2D 线性几何变换（小变形、无 P-Δ）；`kind = "Linear2D"`
- `new ElasticBeamColumn2D({ i, j, A, E, I, transform? })` — 2D Euler–Bernoulli 弹性梁柱单元（`transform` 省略 = `Linear2D`）
- `m.addElement(spec)` 同时接受 `Truss` 与 `ElasticBeamColumn2D`（按 `spec.kind` 分派）
- 要求模型 `ndm = 2, ndf = 3`（dof 顺序 `[ux, uy, rz]`）
- 查询：`el.force()` → `Float64Array(6)`（全局杆端力 = `K_e d`，对齐 OpenSees `force`）·
  `el.basicForce()` → `[N, M_i, M_j]` · `el.basicDeformation()` → `[δ, θ_i', θ_j']` · `el.axialForce()` → `N`（受拉为正）
- 错误：`A/E/I ≤ 0`、零长度、`ndm≠2` 或 `ndf≠3` → `badArgs`；`NaN/Inf` → `nonFinite`；
  未知 `transform.kind` → `badArgs`；`PDelta2D` → `unimplemented`（M2 后段）

**不做**：`PDelta2D` 几何刚度、`ElasticBeamColumn3D`、分布荷载（`eleLoad`）、质量矩阵（M3）、
`ElasticSection`/纤维截面梁（M2 后续片）、`localForce()`（以后）。

---

## 1. 公式与符号

**出处**：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*, 4th ed. (2002), Ch. 3（梁/框架单元）·
Przemieniecki, *Theory of Matrix Structural Analysis* (1968), Ch. 6（2D 刚架单元与坐标变换）·
McGuire, Gallagher & Ziemian, *Matrix Structural Analysis*, 2nd ed. (2000), Ch. 3 & 6。

### 1.1 几何与坐标变换

节点 i → j：`dx = x_j − x_i`，`dy = y_j − y_i`，`L = √(dx²+dy²)`，`c = dx/L`，`s = dy/L`。

自由度（每节点 3 个）：全局 `[u_x, u_y, θ_z]`；局部 `[u_x', u_y', θ_z]`（局部 x 沿 i→j）。

局部 = `T ·` 全局：

```
      ⎡ c  s  0  0  0  0 ⎤
      ⎢−s  c  0  0  0  0 ⎥
      ⎢ 0  0  1  0  0  0 ⎥
T  =  ⎢ 0  0  0  c  s  0 ⎥          u_global = [u_xi, u_yi, θ_i, u_xj, u_yj, θ_j]ᵀ
      ⎢ 0  0  0 −s  c  0 ⎥          u_local  = T u_global
      ⎣ 0  0  0  0  0  1 ⎦
```

### 1.2 局部刚度（Euler–Bernoulli，无剪切变形）

`k_l`（6×6，局部 dof 顺序 `[u_i', v_i', θ_i, u_j', v_j', θ_j]`）：

```
      ⎡  EA/L      0          0        −EA/L      0          0     ⎤
      ⎢   0     12EI/L³    6EI/L²        0    −12EI/L³    6EI/L²   ⎥
      ⎢   0      6EI/L²     4EI/L        0     −6EI/L²    2EI/L    ⎥
      ⎢ −EA/L     0          0         EA/L      0          0     ⎥
      ⎢   0    −12EI/L³   −6EI/L²        0     12EI/L³   −6EI/L²    ⎥
      ⎣   0      6EI/L²     2EI/L        0     −6EI/L²    4EI/L    ⎦
```

### 1.3 全局刚度 / 抗力

- `K_g = Tᵀ k_l T`（6×6，对称）
- `f_g = K_g d`（`d` = 当前节点位移）：`resisting_force` 返回 `f_g`；`el.force()` 就是它（与 OpenSees `force` 一致，见 §4）

### 1.4 基本系统（basic system）

`u_l = T d = [u_i', v_i', θ_i, u_j', v_j', θ_j]`：

- 轴向伸长 `δ = u_j' − u_i'`
- 弦转角 `ψ = (v_j' − v_i') / L`
- 基本变形 `q = [δ, θ_i', θ_j']`，其中 `θ_i' = θ_i − ψ`，`θ_j' = θ_j − ψ`
- 基本力 `Q = k_b q`，`k_b = [[EA/L, 0, 0], [0, 4EI/L, 2EI/L], [0, 2EI/L, 4EI/L]]`：

  ```
  N   = (EA/L) · δ
  M_i = (2EI/L) (2θ_i' + θ_j')
  M_j = (2EI/L) (θ_i' + 2θ_j')
  ```

- `el.basicForce()` = `[N, M_i, M_j]`；`el.basicDeformation()` = `[δ, θ_i', θ_j']`；`el.axialForce()` = `N`（受拉为正）
- 一致性：由 `Q = k_b q` 与 `k_l` 导出的杆端力差一个 `T` 变换（见 `beam2d.rs` 单测）

---

## 2. JS API

```js
import { Model, ElasticBeamColumn2D, Linear2D } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 120, 0);
n1.fix("ux", "uy", "rz");
const el = m.addElement(new ElasticBeamColumn2D({
  i: n1, j: n2, A: 10, E: 30000, I: 100, transform: new Linear2D(),
}));
m.plainPattern().nodalLoad(n2, { fy: -10 });
m.analysis("static").run(1);
n2.disp();          // [0, −1.92, −0.024]  (PL³/3EI, PL²/2EI)
el.force();         // [0, 10, 1200, 0, −10, 0]
el.basicForce();    // [0, 1200, 0]
```

| 类 | 构造 | getter |
|---|---|---|
| `Linear2D` | `new Linear2D()` | `kind` → `"Linear2D"` |
| `ElasticBeamColumn2D` | `new ElasticBeamColumn2D({ i: Node, j: Node, A, E, I, transform?: Linear2D })` | `kind` → `"ElasticBeamColumn2D"` |

> `transform` 省略时默认 `Linear2D`；传 `{ kind: "PDelta2D" }` → `unimplemented`（M2 后段）。

---

## 3. 闭合解对照（golden `L2_beam2d.json`）

**A · 水平悬臂** `(0,0)–(120,0)`，`A=10, E=30000, I=100`，节点 2 受 `Fy = −10`：

| 量 | 公式 | 值 |
|---|---|---|
| `u_y(2)` | `−PL³/3EI` | −1.92 |
| `θ_z(2)` | `−PL²/2EI` | −0.024 |
| 反力节点 1 | `[0, +10, +1200]` | 1200 = P·L |
| `basicForce` | `[0, 1200, 0]` | 固端弯矩 |
| `basicDeformation` | `[0, 0.016, −0.008]` | `θ_i' = −ψ`，`θ_j' = θ_j − ψ` |

**B · 斜悬臂** `(0,0)–(3,4)`（`c=0.6, s=0.8, L=5`），`A=2, E=1000, I=0.5`，节点 2 受 `Fx=5, Fy=−10, Mz=20`：

| 量 | 值（golden） |
|---|---|
| `nodeDisp(2)` | `[0.259166666666667, −0.21000000000000024, −0.050000000000000135]` |
| `reactions(1)` | `[−5, 10, 30]` |
| `eleForce` | `[−5, 10, 30, 5, −10, 20]` |
| `basicForce` | `[−5, 30, 20]` |
| `basicDeformation` | `[−0.0125, 0.06666666666666676, 0.01666666666666663]` |

B 用于区分全局/局部变换（非轴对齐）：若 `T` 写错，位移/杆端力立刻对不上。

---

## 4. 与 OpenSees 语义对照（本机 openseespy 3.8.0 实测）

| 查询 | OpenSees `eleResponse(1, …)` | 本实现 | 说明 |
|---|---|---|---|
| `force` | `[fxi, fyi, mi, fxj, fyj, mj]`（全局） | `el.force()` | = `K_g d`，其中 d = 节点位移 |
| `basicForce` | `[N, M_i, M_j]` | `el.basicForce()` | 同上；`N = EA/L·δ`（拉正） |
| `basicDeformation` | `[δ, θ_i', θ_j']` | `el.basicDeformation()` | 弦转角修正后的端转角 |
| `localForce` | `T·force` | —（M2 后再加） | |
| `axialForce` | 空 `[]` | `el.axialForce()` = `N` | 本实现为扩展查询 |

- 反力：`R = Σ_e f_e − P`（节点平衡），对 A：`R(1) = [0, 10, 1200]`；
- `reactions()` 中自由 dof 上 ≈ 0（~1e-13）。

---

## 5. 实现要点（feajs-* 落点）

- `feajs-core::traits::Element` 增可选查询：`basic_force() -> Option<Vec<f64>>`、`basic_deformation() -> Option<Vec<f64>>`（默认 `None`，Truss 不实现）。
- `feajs-elements::beam2d::ElasticBeamColumn2D`：`new(tag, i, j, a, e, iz)` 校验 `a,e,iz > 0` 且有限；
  `update` 读节点位移（ndf=3）→ `u_l = T d` → 缓存 `q`、`Q`、`f_g`；`tangent_stiff` 写 `K_g`；`resisting_force` 写缓存 `f_g`；
  `axial_force() = Some(N)`；`basic_force()/basic_deformation() = Some(...)`。
- `feajs-api::Session`：`add_beam2d(i, j, a, e, iz)`（要求 `ndm=2 && ndf=3`，否则 `badArgs`；节点不存在 → `notFound`；零长度 → `badArgs`）；
  `basic_force(tag)` / `basic_deformation(tag)`（无 → `unimplemented`）。
- `feajs-wasm`：
  - 新类 `Linear2D`（`kind`）、`ElasticBeamColumn2D`（`kind`；构造时校验并解析 `transform`）；
  - `Model` 的 `addElement` 改为 **JS facade 分派**（`packages/fea.js` 的 shim 读 `spec.kind` → 调 wasm 的 `addTruss(spec)` / `addBeam2D(spec)`，未知 kind 抛 `FeaError("badArgs")`）；
  - `ElementRef` 增 `basicForce()` / `basicDeformation()`；
  - **dof 名称表按 `ndm/ndf` 生成**：`ndm=2, ndf=3` → `["ux","uy","rz"]`；`ndm=3, ndf=6` → `["ux","uy","uz","rx","ry","rz"]`；`single_dof()` 与 `nodalLoad` 的 `fx/fy/fz/mx/my/mz` 都用同一张表（修掉 `rz` 映射到 dof 5 的旧假设）。
- `packages/fea.js`：`dist/index.d.ts` 增 `Linear2D` / `ElasticBeamColumn2D` / `ElementRef.basicForce/basicDeformation`，`Model.addElement(spec: Truss | ElasticBeamColumn2D)`。

---

## 6. 测试与验收

| 层 | 内容 |
|---|---|
| Rust 单测 `feajs-elements::beam2d` | 水平梁 `K_g` 解析值；刚体模态（平动 + 刚体转动 → `K_g d ≈ 0`）；对称性；`k_l` vs 基本系统一致性；`basicForce/basicDeformation` 闭合解；非法参数 → `badArgs/nonFinite` |
| Rust 集成 `crates/feajs-api/tests/l2_beam2d.rs` | 两个 golden 模型（水平 / 斜）逐项 `rtol 1e-10`；`R = K u − P`；`systemMatrix` 8? → 6 dof 对称 |
| JS `tests/js/l2_beam2d.test.ts`（vitest） | 同 golden；`isFixed("rz")`；`force()`/`basicForce()`/`basicDeformation()`/`axialForce()`；错误码（`fix("rz")` 在 ndf=2 模型 → `badArgs`；`ElasticBeamColumn2D` 用于 ndm=3 模型 → `badArgs`；`PDelta2D` → `unimplemented`） |
| 示例 `examples/cantilever_beam2d.js` | 水平悬臂打印位移/反力/力，输出对照 `examples/README.md` |
| 文档 | `docs/guide/api-elements.md` 增 `ElasticBeamColumn2D` + 变换类；`api-analysis.md` 读结果段；`concepts.md` 的 dof 顺序说明 |

**Gate**：以上全绿 + `cargo clippy -D warnings` + `pnpm test` + example 可跑。
