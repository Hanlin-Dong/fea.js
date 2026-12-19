# Spec M2-02 · Steel01 + Newton-Raphson / ModifiedNewton（非线性静力）

> 状态：**已实现（2026-12-19）** —— M2 第二片；clean-room（只依据公开教材公式 + OpenSeesPy 实测行为，不参照 OpenSees 源码）
> 配套：`docs/02-feajs-开发计划.md` §M2 · `docs/04-feajs-JS-API设计.md` §2
> 验收数据：`tests/golden/L2_steel01.json`（oracle：openseespy 3.8.0，dev-only）

---

## 0. 范围

**做**：

- 材料 **`Steel01`**：单轴双线性随动硬化钢（bilinear kinematic hardening），参数 `{ Fy, E, b }`
- 算法对象 **`NewtonRaphson({ tol?, maxIter? })`** / **`ModifiedNewton({ tol?, maxIter? })`**（默认 `tol = 1e-10`、`maxIter = 30`）
- `m.analysis("static", { solver?, integrator?, algorithm? })` 接受这两个算法对象
- `new Truss({ i, j, A, material })` 的 `material` 可为 `Elastic` **或** `Steel01`
- `Session::run_static_with(solver, steps, step_size, Algorithm)`（Rust 侧）；`a.run(n)` 返回的 `iterations` = 每步实际迭代次数
- 收敛判据 `NormDispIncr`（我们自己的实现）：`‖Δu‖₂ < tol`（自由 dof 位移增量的 2-范数，绝对值）
- 不收敛：回滚到上一收敛步（位移 / 材料状态 / `time`）→ `FeaError("convergence")`

**不做**：`Concrete01`/`Steel02`、`FiberSection`、`ZeroLength`、`DisplacementControl`（M2 后续）；`EnergyIncr` 等其它判据；`KrylovNewton` 等其它算法 → `unimplemented`。

---

## 1. Steel01 本构（双线性随动硬化）

**出处**：Simo & Hughes, *Computational Inelasticity* (1998), §3.2（1D 率无关塑性，返回映射）；
Lubliner, *Plasticity Theory* (2008), Ch. 3（随动硬化 / Prager 模型）。

参数：`Fy`（屈服应力，>0）、`E`（初始弹性模量，>0）、`b`（硬化比，`0 ≤ b < 1`）。

```
H  = b·E / (1 − b)          （随动硬化模量）
E_t = E·H/(E+H) = b·E       （屈服后切线）
```

状态：塑性应变 `ε_p`、背应力 `α`（均有 committed / trial 两份）+ 当前应力、切线。

**返回映射**（trial strain `ε` 来自 committed 状态）：

```
σ_tr = E (ε − ε_p)              η = σ_tr − α
若 |η| ≤ Fy:   弹性：σ = σ_tr, ε_p、α 不变, 切线 = E
否则:          s = sign(η),  Δλ = (|η| − Fy)/(E + H)
               ε_p ← ε_p + Δλ·s
               α   ← α + H·Δλ·s
               σ   = σ_tr − E·Δλ·s        (= α + Fy·s)
               切线 = b·E
```

- `commit_state`：trial → committed；`revert_to_last_commit`：trial ← committed；`revert_to_start`：全部归零（切线 = E）。
- **零增量规则**：`ε == ε_commit`（逐位相等）→ 保持 committed 状态与切线不变（延续上一步的加载/塑性状态）。
  这是与 OpenSees `Steel01` 实测对齐的关键：塑性收敛后的下一步第 1 次迭代用屈服后切线 `b·E`（否则 Newton 迭代次数对不上，见 §4）。
- **边界（刀锋）**：`|η| == Fy` 恰好落在屈服面时走弹性分支（切线 `E`）；
  OpenSees 的浮点路径可能落在另一侧（切线 `b·E`）。只影响切线、不影响应力；测试向量对该点只比应力。

### 1.1 本构验证（OpenSeesPy `uniaxialMaterial Steel01 1 10 1000 0.05`，逐点 commit）

| strain | stress | tangent | strain | stress | tangent |
|---|---|---|---|---|---|
| 0.0 | 0.0 | 1000 | 0.0 | −9.5 | 50 |
| 0.005 | 5.0 | 1000 | −0.005 | −9.75 | 50 |
| 0.01 | 10.0 | 1000 | −0.02 | −10.5 | 50 |
| 0.012 | 10.1 | 50 | −0.05 | −12.0 | 50 |
| 0.02 | 10.5 | 50 | −0.04 | −2.0 | 1000 |
| 0.03 | 11.0 | 50 | −0.03 | 8.0 | 50* |
| 0.02 | 1.0 | 1000 | 0.01 | −9.0 | 1000 |
| 0.005 | −9.25 | 50 | | | |

`*` −0.03 处 |η| = Fy（刀锋）→ 本实现切线 E，OpenSees 实测 50；应力一致。
实现：`crates/feajs-materials/src/steel01.rs` 单测 `matches_opensees_steel01_strain_path`（15 点全部 1e-9 内）。

---

## 2. 非线性静力步（Newton-Raphson）

对象：`Algorithm: Linear | NewtonRaphson{tol, max_iter} | ModifiedNewton{tol, max_iter}`（`feajs-analysis`）。

一步（目标荷载 `P = P(t)`，`t += stepSize` 之后）：

```
iter = 0
循环:
  1. K_t = assemble_tangent(domain)            （ModifiedNewton：只在 iter=0 算，之后复用）
  2. f_int = Σ_e f_e(u)                        （按当前 trial 位移刷新材料状态）
  3. R_f = (P − f_int)_自由dof
  4. 解 K_ff Δu = R_f                          （solver）
  5. u ← u + Δu （固定 dof 不动）; iter += 1
  6. ‖Δu‖₂ < tol → 收敛，跳出
  超过 maxIter → 回滚（节点/材料 → 上一 commit；time 退回）→ FeaError("convergence")
收敛后: 重算 f_int，R = f_int − P 写入 reaction，commit_state，统计 iterations = [iter]
```

与 OpenSees `NewtonRaphson` + `NormDispIncr` 的结构一致（第 1 次迭代后先判 `‖Δu‖`：线性步第 1 次给出精确解、第 2 次 Δu≈0 → `iterations = 2`）。

`Linear` 算法 = 原有一次性求解（`iterations = [1]`），不迭代、不做收敛判据。

### 2.1 ModifiedNewton

每步只用**该步第 1 次迭代**的切线（步开始时的状态：上一收敛步的切线/材料状态）。对 Steel01：
弹性步 = 同 Newton（2 次）；从屈服面塑性态出发的步 = 同 Newton（切线恒定 `b·E` → 2 次）；
**从屈服面内/首次屈服进入塑性的步** 线性收敛，收缩率 ≈ `1 − b`（b=0.05 → 0.95），到 `tol 1e-10` 需约 390 次
（测试用 `maxIter = 2000`，解误差 ~2e-9，断言 `1e-8`）。

---

## 3. Oracle golden（`L2_steel01.json`）

单杆：节点 1 (0,0) 固定 `ux,uy`；节点 2 (10,0) 固定 `uy`；`Truss A=1`；`Steel01 Fy=10, E=1000, b=0.05`；
荷载 `Fx = 5`（Linear 序列）→ 第 k 步 `P = 5k`；`LoadControl 1.0` · `Newton` · `NormDispIncr 1e-10 30` → `analyze(1)` × 5。

| 步 | t | P | ux | axial | iterations |
|---|---|---|---|---|---|
| 1 | 1 | 5 | 0.05 | 5 | 2 |
| 2 | 2 | 10 | 0.1 | 10 | 2 |
| 3 | 3 | 15 | 1.1 | 15 | 3 |
| 4 | 4 | 20 | 2.1 | 20 | 2 |
| 5 | 5 | 25 | 3.1 | 25 | 2 |

解析：屈服 `P = Fy·A = 10`，`u_y = Fy·L/E = 0.1`；屈服后 `E_t A/L = 50/10 = 5` → `u = 0.1 + (P − 10)/5`。
第 3 步 3 次迭代的原因：步 2 结束状态恰在屈服面但切线仍是 `E`（从弹性到达）→ 第 1 次迭代用 `E` 冲过头，第 2 次用 `b·E` 修正，第 3 次确认 Δu≈0。

---

## 4. JS API

```js
import { Model, Truss, Steel01, NewtonRaphson, ModifiedNewton } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 10, 0);
n1.fix("ux", "uy");
n2.fix("uy");
const steel = new Steel01({ Fy: 10, E: 1000, b: 0.05 });
const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: steel }));
m.plainPattern().nodalLoad(n2, { fx: 5 });

const a = m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }) });
for (let k = 0; k < 5; k++) {
  const res = a.run(1);
  console.log(res.iterations, n2.disp()[0], el.axialForce());
}
```

| 类 | 构造 | 默认 | getter |
|---|---|---|---|
| `Steel01` | `new Steel01({ Fy, E, b })` | —（三个都必填） | `Fy` `E` `b` `kind = "Steel01"` |
| `NewtonRaphson` | `new NewtonRaphson({ tol?, maxIter? })` | `tol = 1e-10`, `maxIter = 30` | `tol` `maxIter` `kind` |
| `ModifiedNewton` | `new ModifiedNewton({ tol?, maxIter? })` | 同上 | `tol` `maxIter` `kind` |
| `Elastic` | （已有） | — | 新增 `kind = "Elastic"` |

`Truss.material`：`Elastic | Steel01`（按 `material.kind` 判别；缺失/未知 kind → `badArgs`）。
`analysis` 的 `algorithm`：`new Linear()`（默认）· `new NewtonRaphson(...)` · `new ModifiedNewton(...)`；
`KrylovNewton` / `NewtonLineSearch` / `BFGS` / `Broyden` → `unimplemented`；未知 kind → `badArgs`。

**错误**：`Steel01` 的 `Fy ≤ 0` / `E ≤ 0` / `b ∉ [0,1)` → `badArgs`；NaN/Inf → `nonFinite`；
`tol ≤ 0` → `badArgs`，`tol = NaN/Inf` → `nonFinite`；`maxIter` 非整数或 `< 1` → `badArgs`，`Inf` → `nonFinite`；
求解不收敛 → `convergence`（状态已回滚）。

---

## 5. 实现落点

- `feajs-materials::steel01::Steel01`（`UniaxialMaterial`；committed/trial 双状态；`h()`、`post_yield_tangent()` getter）。
- `feajs-analysis::static_analysis`：`Algorithm` 枚举 · `run_newton_step(domain, load_vector, solver, algorithm)` ·
  抽出 `assemble_internal_force` / `write_reactions` / `free_dof_map` 供线性与 Newton 共用。
- `feajs-api::Session::run_static_with(solver, steps, step_size, algorithm)`；`run_static` / `run_static_step` = `Linear`。
- `feajs-wasm`：`Steel01` · `NewtonRaphson` · `ModifiedNewton` 类；`Truss` 的 `material` 支持两种 kind；`Analysis` 存 `Algorithm`。
- `packages/fea.js`：导出 + `index.d.ts`（`Steel01` / `NewtonRaphson` / `ModifiedNewton` / `Truss.material: Elastic | Steel01`）。

---

## 6. 测试与验收

| 层 | 内容 |
|---|---|
| Rust 单测 `feajs-materials::steel01` | 6 个：OpenSees 15 点应变路径（应力/切线 1e-9）· 初始切线/恰屈服 · b=0 理想塑性 · commit/revert · 非法参数 · clone_box 独立 |
| Rust 集成 `crates/feajs-api/tests/l2_steel01.rs` | 5 个：Newton 逐步 vs golden（ux / axial / `iterations` 精确相等）· ModifiedNewton 同解（1e-8）· Newton 解弹性桁架 == golden 且 `iterations=[2]` · 不收敛回滚 + `convergence` · 参数校验（`badArgs`/`nonFinite`） |
| JS `tests/js/l2_steel01.test.ts`（vitest） | 5 个：golden 迭代次数/位移/轴力 · 默认选项 · ModifiedNewton · 不收敛 + 回滚重试 · 错误码（Steel01/Truss material/algorithm） |
| 示例 `examples/steel01_bar.js` | 5 步表（P / ux / axial / iterations），输出进 `examples/README.md` |
| 文档 | `docs/guide/api-materials.md`（Steel01）· `api-analysis.md`（算法对象/收敛/不收敛）· `api-elements.md`（Truss material）· `concepts.md` |

**Gate**：以上全绿 + clippy `-D warnings` + `pnpm test` + example 可跑；Newton 迭代次数与 oracle 完全一致（±0）。
