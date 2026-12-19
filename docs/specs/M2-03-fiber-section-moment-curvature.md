# Spec M2-03 · 纤维截面 + 零长度截面 + 位移控制（Moment–Curvature）

> 状态：**已实现（2026-12-19）** —— M2 第三片；clean-room（公开文献公式 + OpenSeesPy 黑盒实测行为，不参照 OpenSees 源码）
> 配套：`docs/02-feajs-开发计划.md` §M2 · `docs/04-feajs-JS-API设计.md` §2.4–2.7
> 验收数据：`tests/golden/L2_moment_curvature.json`（oracle：openseespy 3.8.0，dev-only）

---

## 0. 范围

**做**：

- 材料 **`Concrete01({ fpc, epsc0, fpcu, epsU })`** — 单轴 Kent–Scott–Park 混凝土（无受拉；线性卸载/再加载，
  残余塑性应变按 Karsan–Jirsa 经验式）
- **2D 截面**：`FiberSection({ patches: [RectPatch...], layers: [StraightLayer...] })`；
  `RectPatch({ yI, zI, yJ, zJ, ny, nz, material })` · `StraightLayer({ n, area, y, z, material })`
- 单元 **`ZeroLengthSection({ i, j, section })`**（要求 `ndm=2, ndf=3`）；查询 `basicForce()` = `[N, M]`、`basicDeformation()` = `[ε0, κ]`
- 积分器 **`DisplacementControl({ node, dof, step })`**（`dof`：名或 1-based 数字）→ `m.analysis("static", { integrator })`
- 每步受控 dof `位移 += step`；荷载因子/伪时间 `t`（= Linear 序列的倍率）由平衡解出；`a.run(1).time = t`
- `NewtonRaphson` / `ModifiedNewton` 可用；`Linear` 算法 + DC → `badArgs`
- 收敛判据（DC）：不平衡力范数 `‖R‖₂ < tol`（对应 OpenSees `NormUnbalance`）；`tol/maxIter` 来自 `algorithm`
- 不收敛 / 奇异 → 回滚（位移 / 材料状态 / `time` 不变）+ `convergence`

**不做**：`CircPatch`（→ `unimplemented`）、`ZeroLength`（弹簧）·`TwoNodeLink`·`ForceBeamColumn2D`/`DispBeamColumn2D`（下一片 M2-04）、
`Concrete02`/`Steel02`、3D 截面；`ElasticSection2D`（以后按需）。

---

## 1. `Concrete01`（Kent–Scott–Park + Karsan–Jirsa 卸载）

**出处**：Kent & Park (1971)；Scott, Park & Priestley (1982)（修正 Kent–Park 包络）；
Karsan & Jirsa (1969), *Behavior of Concrete under Compressive Loadings*, ASCE J. Struct. Div. 95(ST12)（残余塑性应变经验式）。

参数（全部有限；否则 `nonFinite`）：`fpc < 0`（峰值压应力）、`epsc0 < 0`（峰值应变）、`fpcu ≤ 0`（残余压应力）、
`epscu < epsc0`（压碎应变）；违者 `badArgs`。初始切线 `Ec0 = 2·fpc/epsc0`。

**包络**（单调受压；`η = ε/epsc0`）：

```
ε > epsc0 :  σ = fpc (2η − η²)                 E_t = Ec0 (1 − η)
epscu < ε ≤ epsc0 : σ = fpc + tan·(ε − epsc0)  tan = (fpc − fpcu)/(epsc0 − epscu)
ε ≤ epscu :  σ = fpcu                          E_t = 0
```

**卸载 / 再加载**（过 `(ε_end, 0)` 的直线，斜率 `E_u`）：

- 状态（committed / trial）：`ε_min`（历史最小受压应变）、`ε_end`、`E_u`
- 到达新的 `ε_min`（`ε ≤ ε_min`，走包络）后计算：

```
temp = min(ε_min, epscu)   [更负者 → 截到 epscu]
η    = temp / epsc0
ratio = 0.145 η² + 0.13 η            (η < 2)
      = 0.707 (η − 2) + 0.834        (η ≥ 2)
ε_end = ratio · epsc0
temp1 = ε_min − ε_end        temp2 = σ_min / Ec0
if temp1 ≤ temp2 :   E_u = σ_min / temp1        （直线 (ε_min,σ_min) → (ε_end,0)）
else :               ε_end = ε_min − temp2 ; E_u = Ec0   （按初始切线卸载到 0）
```

- 卸载（向受拉）沿 `σ = σ_min + E_u · (ε − ε_min)`，超过 0 → `σ = 0`、`E_t = 0`（**无受拉**）
- 再加载（受压）沿同一直线：`σ = E_u (ε − ε_end)`；`ε_end < ε ≤ ε_min` 直线，`ε > ε_end` → 0；
  若该直线的应力高于“旧状态下沿卸载线延拓”的 `σ_c + E_u·Δε`，取大者（与 OpenSees 实测路径一致）
- `ε > 0`：`σ = 0, E_t = 0`（快速返回，不动历史）

**验证**（OpenSeesPy `Concrete01 −4 −0.002 −0.5 −0.02` 逐点 commit；29 点应变路径）：
`crates/feajs-materials/src/concrete01.rs::tests::matches_opensees_concrete01_strain_path`
（应力 2e-5、切线 2e-3 内）。代表点：

| ε | σ | E_t | 说明 |
|---|---|---|---|
| −0.0005 | −1.75 | 3000 | 抛物线上升 |
| −0.002 | −4.0 | −194.444 | 峰值（切线已为下降段斜率） |
| −0.01 | −2.444444 | −194.444 | 下降段 |
| −0.02 / −0.03 | −0.5 | 0 | 残余平台 |
| −0.018（从 −0.03 卸载） | −0.147474 | 29.3772 | `ε_end = −0.01298`，过 (ε_end,0) 直线 |
| −0.015（卸载到 0 再加载） | −0.059342 | 29.3772 | 沿同一再加载直线 |

---

## 2. `FiberSection2D`（纤维截面 2D）

约定义（以 `y` 为截面高度坐标，`z` 仅存占位）：

- **参考轴 = 纤维面积形心**：`y_c = Σ A_i y_i / Σ A_i`，`ŷ_i = y_i − y_c`
  （M2-03 黑盒实测：OpenSees `FiberSection2d` 的轴力-弯曲刚度无耦合，且 EI 关于面积形心；如
  `y=+1 (A=1, E=1000)` + `y=−2 (A=2, E=300)`：实测 N=10 → `ε=0.00851852, κ=0.00259259`，
  与 `k=[[1600,−1400],[−1400,4600]]` 完全一致）
- 纤维应变 `ε_i = ε0 − κ·ŷ_i`（`κ > 0` → `ŷ > 0` 一侧受压）
- `N = Σ σ_i A_i`，`M = −Σ σ_i A_i ŷ_i`
- 切线 `[[ΣEt A, −ΣEt A ŷ], [−ΣEt A ŷ, ΣEt A ŷ²]]`
- 校验：至少 1 根纤维；坐标/面积有限；`A > 0`；违者 `badArgs` / `nonFinite`

**几何展开**：

- `RectPatch(yI,zI,yJ,zJ,ny,nz,mat)`：`yJ > yI`、`zJ > zI`、`ny,nz ≥ 1` 整数；`ny×nz` 根纤维位于各格中心，
  `A = (yJ−yI)(zJ−zI)/(ny·nz)`（面积沿 z 分格均摊；2D 弯曲只依赖 `ŷ`）
- `StraightLayer(n, area, y, z, mat)`：`n ≥ 1` 整数、`area > 0`；`y`/`z` 各自可为
  数（常数）· 长度 `n` 列表（逐一）· 长度 2（n 等分线性插值，即 OpenSees `layer straight` 的端点式；`n=2` 即两端点）

---

## 3. `ZeroLengthSection`（零长度截面单元，2D）

两节点重合；只激活 `(ux, rz)`：

```
d = [Δux, Δrz] = [u_j − u_i]            → 截面变形 [ε0, κ] = d
[f_int] = [−N, 0, −M, +N, 0, +M]         （N, M = 截面力）
K = Bᵀ k_s B                              （6×6；B 取 (ux,rz) 差；k_s = 截面 2×2 切线）
```

- `basicForce()` → `[N, M]`；`basicDeformation()` → `[Δux, Δrz]`（与 OpenSees `eleResponse(1,"basicForce"/"basicDeformation")` 一致）
- 校验：`ndm=2, ndf=3`；`i ≠ j`；节点存在；违者 `badArgs` / `notFound`

---

## 4. `DisplacementControl`（位移控制）

**对象**：`new DisplacementControl({ node, dof, step })` → `m.analysis("static", { integrator })`。
`dof`：名（按 `dof_names(ndm,ndf)` 解析，如 `"rz"`）或 1-based 数字；`step ≠ 0` 有限。

**语义**（一步）：

1. `t` 从上一收敛值出发（`self.time`）；受控 dof 位移 `u_c ← u_c + step`（此后本轮迭代固定，`Δu_c = 0`）
2. Newton 迭代：`K = assemble_tangent(u)` → `f_int(u)` → `(P(t), dP/dt)` →
   残差（**全部自由 dof**，含受控 dof 的平衡行）`R_g = P_g(t) − f_int,g(u)` →
   `‖R‖₂ < tol` 收敛；否则解增广系统：

```
未知量: [Δu（自由 dof，受控 dof 列换成 Δt）, Δt]     （n_free 个未知量）
方程  :  K_gb Δu_b − (dP_g/dt) Δt = R_g             （g 遍所有自由 dof；受控 dof 的 Δu 不出现）
```

   `u += Δu`（受控 dof 除外）、`t += Δt`；迭代计数 +1
3. 超过 `maxIter` 未收敛 / 求解奇异 → `revert_to_last_commit`（位移 + 材料）+ `FeaError("convergence" / "singular")`；`self.time` 不变
4. 收敛：重算 `f_int`、`P(t)`，反力 `R = f_int − P`，`commit_state`；`self.time = t`；`iterations = [迭代次数]`

`dP/dt` 来自 `TimeSeries::factor_rate(t)`（`Linear` → `factor`；`Constant` → `0`）。
`Linear` 系列（默认 plain pattern）→ `P(t) = t·p_load` ⇒ **`t` = 荷载因子 = 外加参考荷载的倍数**（MomentCurvature 里 `t ≈ M`）。
`Linear` 算法 + DC → `badArgs`（必须 NewtonRaphson / ModifiedNewton）。

**校验**：`step` 0 → `badArgs`；NaN → `nonFinite`；`dof` 越界 / 固定 dof → `badArgs`；节点不存在 → `notFound`；
构造器：`node` 须为 `Node` 句柄，`dof` 名或 1-based 整数，`step` 有限非 0。

---

## 5. Oracle golden（`L2_moment_curvature.json`）

截面：24×24（`y,z ∈ [−12,12]`）混凝土 `RectPatch(10×1)` + 上/下 `StraightLayer` 各 3 根 `A=0.6` @ `y=±9, z=−9/0/9`。
材料：`Concrete01(−4, −0.002, −0.5, −0.02)` · `Steel01(60, 29000, 0.01)`。
模型：节点 1,2 @ (0,0)；节点 1 全固定；节点 2 固定 `uy`；`ZeroLengthSection`。
第 0 步：`Fx = −100`（Constant 序列）· `Newton` · `NormUnbalance 1e-9` → `analyze(1)`。
第 1..30 步：`Mz = 1`（Linear）· `DisplacementControl node 2 dof 3 dK=2e-5` → 每步 `analyze(1)`。

| 量 | golden |
|---|---|
| 轴压步 `ux` | `−4.1942062229030325e-05` |
| 轴压步 `N` | `−100.0` |
| 步 1（κ=2e-5） | `M = 1035.372085147019`，`ux = 2.8224743809405408e-05` |
| 步 5（κ=1e-4） | `M = 2426.848276852485` |
| 步 10（κ=2e-4） | `M = 3070.847…` |
| 步 30（κ=6e-4） | `M = 3286.643665746356`，`ux = 5.189091637100275e-03` |

- `TOLERANCE = {rtol: 1e-6, atol: 1e-9}`（本 golden：位移控制 + 材料非线性迭代路径依赖）
- 本实现与 golden 实测最大相对差 **5.2e-13**（M）· `κ` 一致 · `ux` 差 1.4e-16；`t ≈ M`（DC 荷载因子）
- 每步 Newton 迭代 3–5 次（OpenSees 用 `NormUnbalance 1e-9 20`；本实现同判据但逐迭代细节不同 → 不比较迭代次数）

---

## 6. JS API 摘要

```js
import { Model, Concrete01, Steel01, FiberSection, RectPatch, StraightLayer, ZeroLengthSection,
         ConstantSeries, NewtonRaphson, DisplacementControl } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 0, 0);
n1.fix("all"); n2.fix("uy");
const sec = new FiberSection({
  patches: [new RectPatch({ yI: -12, zI: -12, yJ: 12, zJ: 12, ny: 10, nz: 1, material: new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 }) })],
  layers: [new StraightLayer({ n: 3, area: 0.6, y: 9, z: [-9, 0, 9], material: new Steel01({ Fy: 60, E: 29000, b: 0.01 }) })],
});
const el = m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: sec }));
m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: -100 });
m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 20 }) }).run(1);
m.plainPattern().nodalLoad(n2, { mz: 1 });
const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "rz", step: 2e-5 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 20 }),
});
const r = a.run(1);          // r.time = 荷载因子 ≈ M
el.basicForce();             // [N, M]
el.basicDeformation();       // [ε0, κ]
```

| 类 | 实现位置 | 说明 |
|---|---|---|
| `Concrete01` · `DisplacementControl` | wasm 类（Rust 构造校验） | getters：`fpc epsc0 fpcu epsU kind` / `node dof step kind` |
| `RectPatch` · `StraightLayer` · `FiberSection` · `ZeroLengthSection` | **JS facade 数据类**（`build.mjs` shim） | 纯数据容器；`addElement` 时由 wasm `addZeroLengthSection(i, j, section)` 读字段并校验 |
| `Elastic` / `Steel01` / `Concrete01` | wasm 类 | 带 `kind` getter，截面 patch/layer 按 `kind` 取参数 |

`Truss.material` 同样接受 `Concrete01`（按 `kind`）；`KrylovNewton` 等仍 `unimplemented`。

**错误速查**：

| 调用 | 错误 |
|---|---|
| `new Concrete01({ fpc: 4, ... })` / `epsc0 ≥ 0` / `fpcu > 0` / `epsU ≥ epsc0` | `badArgs` |
| `new DisplacementControl({ step: 0 })` / `step: NaN` | `badArgs` / `nonFinite` |
| `new DisplacementControl({ node: 42, ... })`（非 Node 句柄） | `badArgs` |
| `analysis({ integrator: DC(dof 越界/未知名) })` | `badArgs` |
| `a.run(1)`（受控 dof 是固定 dof） | `badArgs` |
| `a.run(1)`（默认 Linear 算法 + DC） | `badArgs` |
| `addElement(ZLS)` 于 `ndf≠3` 模型 / `i===j` / 空截面 / `RectPatch` 反向或 `ny<1` / `StraightLayer n<1` | `badArgs` |
| patch `{kind:"CircPatch"}` | `unimplemented` |
| patch/layer 未知 kind / 材料未知 kind | `badArgs` |
| patch 坐标 NaN | `nonFinite` |
| DC 不收敛（`maxIter` 用完） | `convergence`（已回滚） |

---

## 7. 实现落点

- `feajs-core`：`TimeSeries::factor_rate(t)`（默认 0；Linear 覆盖为 `factor`）· `Section2D` trait
  （`set_trial_deformation([ε0,κ])` / `deformation` / `force` / `tangent` / `commit` / `revert` / `clone_box`）
- `feajs-materials`：`concrete01.rs`（`Concrete01`）· `fiber_section.rs`（`FiberSection2D` +
  `rect_patch_fibers` + `straight_layer_fibers`）
- `feajs-elements`：`zero_length_section.rs`（`ZeroLengthSection`）
- `feajs-analysis`：`Integrator` 枚举 · `run_disp_ctrl_step`（增广 Newton，`NormUnbalance` 残差判据）·
  Newton 求解遇奇异也回滚
- `feajs-api::Session`：`add_zero_length_section` · `run_with(solver, steps, integrator, algorithm)` ·
  `run_displacement_control` · `load_and_rate(t)`（`(P, dP/dt)`）
- `feajs-wasm`：类 `Concrete01` · `DisplacementControl`；`MatSpec`（Elastic/Steel01/Concrete01）；
  `Model.addZeroLengthSection(i, j, section)`（解析 `FiberSection`/`RectPatch`/`StraightLayer`）；`Analysis.integrator`
- `packages/fea.js`：facade 数据类 `RectPatch`/`StraightLayer`/`FiberSection`/`ZeroLengthSection`；
  `addElement` 分派 `ZeroLengthSection`；d.ts

---

## 8. 测试与验收

| 层 | 内容 |
|---|---|
| Rust 单测 `feajs-materials` | Concrete01 6（OpenSees 29 点路径 · 包络 · 无受拉/反转 · commit/revert · 参数校验 · clone）× `fiber_section` 6（对称/形心耦合 · 矩形展开 · 层形式 · 错误/提交 · clone） |
| Rust 单测 `feajs-elements` | `ZeroLengthSection` 4（刚度/力/查询 · 无 -0 · 错误模型 · 缺节点） |
| Rust 集成 `crates/feajs-api/tests/l2_moment_curvature.rs` | 3：轴压步 + 30 步 vs golden（κ/M/ux，`t≈M`）· DC 错误码 + 不收敛回滚 + 重试 · `run_with(…, 3, DC)` 累积 |
| JS `tests/js/l2_moment_curvature.test.ts` | 4：golden 30 步 · 截面查询/反力 · DC/截面错误 · 截面规格错误（CircPatch/未知/NaN/空/i==j/错模型） |
| 示例 `examples/moment_curvature.js` | 轴压 + 30 步表（步 1/5/10/15/20/25/30：κ/M/ux/迭代数），输出进 `examples/README.md` |
| 文档 | 本 spec · `guide/{api-materials,api-elements,api-analysis,examples,README}` · `examples/README.md` · `docs/00` · README |

**Gate**：以上全绿 + clippy `-D warnings` + `pnpm test` + example 可跑；MomentCurvature 对 oracle 误差 ≤1e-6（实测 5e-13）。
