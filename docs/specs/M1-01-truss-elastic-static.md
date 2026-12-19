# Spec M1-01 · 线性静力桁架（Truss + Elastic + Static）

> 状态：**已实现并验收（2026-12-18 首片 · 2026-12-19 M1 收尾）** —— `cargo test --workspace` **37 passed**（含本 spec 的 golden 对拍 × 6 solver）+ `pnpm test`（vitest）**26 passed** + 4 个 example 可跑（clean-room：只依据公开文献 + 本 spec，不参照 OpenSees 源码）
> 配套：`docs/02-feajs-开发计划.md` §2.2（L1）· `docs/04-feajs-JS-API设计.md` §3.1
> 验收数据：`tests/golden/L1_example1_1.json`（oracle：openseespy 3.8.0，dev-only）

---

## 0. 范围

**做**（这一片只做这些，其他全部 `FeaError("unimplemented")`）：

- `new Model({ ndm: 2 | 3, ndf: 2 | 3 })`
- `m.addNode(tag, ...coords)` → `Node`；`node.fix(...dofNames)`（`"ux" "uy"`、`"all"`）
- `new Elastic({ E })`
- `new Truss({ i, j, A, material })`
- `m.plainPattern()` → `pattern.nodalLoad(node, { fx?, fy?, fz? })`
- `m.analysis("static", { solver?, integrator?, algorithm? })`
  - 默认：`solver: "bandGeneral"` · `integrator: new LoadControl({ stepSize: 1 })` · `algorithm: new Linear()`；编号固定 plain（tag 升序）= OpenSees `numberer Plain`；`numberer`/`constraints` 选项传了 → `unimplemented`（**rcm 推迟**，2026-12-19 决定）
- `a.run(1)`；结果：`node.disp()`（`Float64Array`）、`m.reactions()`、`el.axialForce()`（或 `el.basicForce()`）、`el.force()`

**不做**：非线性材料、Newton 迭代、动力、截面、连续体、几何大变形、recorder、JSON、dispose 语义完善（M1 后补齐）。

---

## 1. 符号

| 符号 | 含义 |
|---|---|
| `ndm` | 空间维数（2 或 3） |
| `ndf` | 每节点自由度数（2 或 3；truss 只用前 `ndm` 个平移 dof） |
| `n_e` | 节点 i 坐标向量 `x_i ∈ R^ndm` |
| `L₀` | 单元长度：`‖x_j − x_i‖₂`（构造时校验 `> 0`，否则 `badArgs`） |
| `c ∈ R^ndm` | 单位方向向量：`c = (x_j − x_i) / L₀` |
| `A`, `E` | 截面面积、弹性模量（构造时校验 `> 0`） |
| `d = [u_i; u_j] ∈ R^(2·ndm)` | 单元节点位移向量（全局坐标） |
| `δ` | 单元轴向伸长：`δ = cᵀ(u_j − u_i)` |
| `N` | 杆轴力（**受拉为正**） |
| `K`, `P`, `u`, `R` | 全局刚度、荷载、位移、反力向量 |

---

## 2. 公式（含出处）

### 2.1 材料：线弹性单轴

```
σ = E · ε          (1)   Hooke 定律
```

出处：任意材料力学教材（如 Gere & Timoshenko, *Mechanics of Materials*）；有限元表述：Bathe, *Finite Element Procedures* (1996), §3.2/§4.3。

单元应变（小变形、均匀杆）：`ε = δ / L₀`。

### 2.2 单元：2D/3D 线弹性桁架（Bar / Truss）

方向余弦 `c = (c_x, c_y)`（2D）或 `c = (c_x, c_y, c_z)`（3D）。令 `C = c cᵀ ∈ R^(ndm×ndm)`。

**单元刚度矩阵**（全局坐标，按 `[u_i; u_j]` 分块）：

```
        EA ⎡  C   −C ⎤
K_e = ──── ⎢         ⎥              (2)
        L₀ ⎣ −C    C ⎦
```

2D 展开（`c_x = (x_j−x_i)/L₀`，`c_y = (y_j−y_i)/L₀`）：

```
        EA/L₀ ⎡  c_x²     c_x c_y  −c_x²   −c_x c_y ⎤
               ⎢  c_x c_y  c_y²     −c_x c_y −c_y²   ⎥
               ⎢ −c_x²    −c_x c_y   c_x²    c_x c_y ⎥
               ⎣ −c_x c_y −c_y²     c_x c_y  c_y²   ⎦
```

出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*, 4th ed. (Wiley, 2002), §3.2（basic bar element；空间杆同式取 3 个方向余弦）；Bathe (1996) §3.3.2；Chandrupatla & Belegundu, *Introduction to Finite Elements in Engineering*, 4th ed., §3.4。

**轴力**（受拉为正）：

```
N = (E A / L₀) · δ = (E A / L₀) · cᵀ (u_j − u_i)        (3)
```

**单元节点力向量**（`K_e d`，即维持该变形所需的外力）：

```
K_e d = [ −N c ; +N c ]                                   (4)
```

**单元几何刚度 / 材料非线性、一致质量**：这一片不做（质量矩阵 M1 后置为 0；`mass` 选项 M3 起）。

### 2.3 装配与边界条件（直接刚度法）

```
K = Σ_e A_eᵀ K_e A_e ,   P = Σ loads          (5)    （A_e：自由度 gather 映射）
```

- 自由度编号：节点 tag 升序 → 每节点 dof 按 `ndf` 展开；`u` 的全局长度 = `n_nodes · ndf`。
- `fix` 的 dof 不参与求解（划去行/列；对应 `u_k = 0`）。
- 求解缩减系统：`K_ff u_f = P_f`        (6)
- 反力（在 `fix` 的 dof 上）：`R = K u − P`   (7)   （自由 dof 上理论上为 0）

> `R` 的符号：`R` 是**支座对结构的反力**（= 结构对支座的力取反）——和 `Test 1.1` golden 一致（ΣR = −ΣP）。

### 2.4 静力 + LoadControl + Linear 的语义（v0.2 · 2026-12-19 oracle 实测校准）

- 每步：`t += stepSize`（`LoadControl({ stepSize })`，默认 1）；`Linear` 算法 = 求解一次线性方程（`iterations = 1`）。
- 荷载施加：`P(t) = pattern_factor · series.factor_at(t) · p_load`，**没有额外的 λ 乘子**（OpenSees 实测：`LoadControl 0.5` × 3 → t = 0.5, 1.0, 1.5，单杆 u = 0.5, 1.0, 1.5）。
- 时间序列类：**`LinearSeries({ factor? })`**（`factor_at(t) = factor·t`，`factor` 默认 1；`plainPattern()` 默认）· **`ConstantSeries({ factor? })`**（`factor_at(t) = factor`）。多步：`LinearSeries` → u = [1, 2, 3]；`ConstantSeries` → u = [1, 1, 1]（`tests/golden/L1_multistep.json`）。
- 一步之后 `commit_state()`（线性静力下 = 记录 disp）。
- 失败（奇异）：`FeaError("singular")`；**回滚**到上一步（位移与 `time` 都退回）。
- `a.run(n)` 返回 `{ ok: true, steps: n, iterations: number[], time: number }`（`time` = 当前 t）。
- `LoadControl` 校验：`stepSize == 0` → `badArgs`；NaN/∞ → `nonFinite`。

### 2.5 Solver 映射（v0.1）

| solver 字符串 | 实现（faer 0.24） |
|---|---|
| `"bandGeneral"` / `"sparseGeneral"` | faer sparse LU（AMD 排序）—— 默认 |
| `"bandSPD"` / `"profileSPD"` | faer sparse LLT（对称才走）；失败/非对称 → 回退 sparse LU（**实现说明**：faer 0.24 高层 solver 无 sparse LDLT） |
| `"sparseSYM"` | 同 LLT 路径（→ sparse LU 回退） |
| `"fullGeneral"` | faer dense LU |
| `"diagonal"` | 自写（逐 dof 除） |
| 其他 | `FeaError("badArgs")` |

---

## 3. JS API 调用（本 spec 的验收脚本形态）

```js
import { Model, Elastic, Truss } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 144, 0);
const n3 = m.addNode(3, 168, 0);
const n4 = m.addNode(4, 72, 96);
n1.fix("ux", "uy");
n2.fix("ux", "uy");
n3.fix("ux", "uy");

const steel = new Elastic({ E: 3000 });
m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
m.addElement(new Truss({ i: n2, j: n4, A: 5,  material: steel }));
m.addElement(new Truss({ i: n3, j: n4, A: 5,  material: steel }));

const p = m.plainPattern();
p.nodalLoad(n4, { fx: 100, fy: -50 });

const a = m.analysis("static", { solver: "bandSPD" });
a.run(1);

n4.disp();      // Float64Array [0.5300927771322838, -0.1778936384693177]
m.reactions();  // 见 golden
```

---

## 4. 测试向量

### 4.1 Golden（`tests/golden/L1_example1_1.json`，openseespy 3.8.0）

| 量 | 值 |
|---|---|
| `nodeDisp["4"]` | `[0.5300927771322838, -0.1778936384693177]` |
| `reactions["1"]` | `[-26.361113325587418, -35.148151100783224]` |
| `reactions["2"]` | `[-34.527793279111826, 46.03705770548244]` |
| `reactions["3"]` | `[-39.11109339530076, 39.11109339530076]` |
| `eleAxialForce["1"]` | `43.93518887597903`（拉） |
| `eleAxialForce["2"]` | `-57.546322131853046`（压） |
| `eleAxialForce["3"]` | `-55.31143871887512`（压） |

容差：`rtol = 1e-10, atol = 1e-12`。

### 4.2 独立解析核对（不依赖 OpenSees，numpy 复算；K_red 见下）

`K_red = [[190.24271728019903, 4.757282719800955], [4.757282719800955, 295.2427172801991]]`，
`u = K_red⁻¹ [100, −50] = [0.5300927771322838, −0.1778936384693177]` ✅

- `K_red(1,1) = 250·0.36 + 125·0.36 + 110.4853·0.5 = 190.2427`（`EA/L₀`：250 / 125 / 110.4853）
- `K_red(1,2) = 250·0.48 − 125·0.48 − 110.4853·0.5 = 4.7573`
- `K_red(2,2) = 250·0.64 + 125·0.64 + 110.4853·0.5 = 295.2427`
- 平衡：ΣR = (−100, +50) = −(100, −50) ✅；`L₀ = [120, 120, 135.7645019878171]`。

### 4.3 其它必过用例（M1 内）

- `cargo test -p feajs-elements`：单杆拉伸（`u_j = PL/(EA)`、`N=P`、`K_e` 对称 + 有限差分切线校验）。
- NaN 守卫：`A: NaN` / `new Elastic({ E: NaN })` / `nodalLoad(n, { fx: NaN })` → `FeaError("nonFinite")`。
- 奇异：无约束 → `FeaError("singular")`。
- `notFound`：`new Truss({ i: n1, j: <不存在> })`。
- 同一模型 4 种 solver 结果一致（`rtol 1e-12`）。
- 3D 桁架：一条沿 z 的杆 → `K_e` 非零项只在 `uz`（`ndm=3, ndf=3`）。

---

## 5. 单元测试的判定（Rust 侧 `feajs-elements`）

- `K_e`：对 `ndm=2/3` 各测：对称性、`K_e · (刚体平移) = 0`、`K_e · (沿 c 的单位伸长) → N = EA/L₀`。
- `N` 的符号：`u_j = +ε L₀ c`、`u_i = 0` → `N = +EA ε`（受拉为正）。
- `K_e` 的特征值：1 个非零（`2EA/L₀`）… 对单杆 `K_e` 秩 1（非零特征值 = `2EA/L₀`）；数值校验用 `faer` 或解析式。

---

## 6. 未决 / 后置

- `node.fix` 接受 `"all"` 的 dof 展开规则（`ndf` 个 dof 全 fix）。
- `el.axialForce()` 的返回：`number`（单值）；`el.force()` 返回全局节点力 `Float64Array`（长度 `2·ndf`；仅前 ndm 分量非零）。
- 多个 LoadPattern 的叠加（本片只支持 1 个 plain pattern；多 pattern 在 M1 末补齐）。
- `m.reactions()` 的返回形状：`Float64Array`（长度 `n_nodes·ndf`，按 node tag 升序）——M1 冻结。

---

## 7. 实现备注（2026-12-18；与草案的差异）

1. **solver 回退**：`bandSPD`/`profileSPD`/`sparseSYM` 在 faer 0.24 上 = sparse LLT（仅当矩阵对称）→ 否则/失败回退 sparse LU（faer 0.24 高层没有 sparse LDLT；`Llt`/`Lu` 是 `faer::sparse::solvers` 仅有的直接法）。
2. **`addElement(...)` 返回 `ElementRef`**（`tag` + `axialForce()`），不是传进去的 `Truss` 对象（wasm-bindgen 不能返回已 move 的结构）。
3. **变参**：`n.fix("ux", "uy")` 与 `m.addNode(1, 0, 0)` 由 `packages/fea.js` 的 JS facade 包成数组后调用 wasm（wasm 侧：`__fix(array)`、`addNode(tag, array)`）。
4. **`analysis(kind, opts)`（2026-12-19 更新）**：支持 `solver` + `integrator: new LoadControl({stepSize?})` + `algorithm: new Linear()`；`numberer`/`constraints` 仍 → `FeaError("unimplemented")`（rcm 推迟）。未知 `integrator`/`algorithm` kind → `badArgs`，已知但未实现（`Newmark` / `NewtonRaphson` …）→ `unimplemented`。
5. **LoadControl 多步**：每步 `t += stepSize`，荷载 = `pattern_factor·series.factor_at(t)·p`（**无 λ 乘子**）；TimeSeries 类改名 **`LinearSeries` / `ConstantSeries`**（`Linear` 让给算法类）。
6. **奇异检测**：faer LU 在奇异矩阵下可能不报错而是解出 inf/NaN → `solve()` 统一检查非有限解 → `FeaError("singular")`。
