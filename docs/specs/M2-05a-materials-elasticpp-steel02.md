# Spec M2-05a · 非线性材料 `ElasticPP` · `Steel02`

> 状态：**已实现（2026-12-19）** —— M2-05 第 1 片；clean-room（公开文献公式 + OpenSeesPy 黑盒实测）
> 配套：`docs/02-feajs-开发计划.md` §M2 · `docs/04-feajs-JS-API设计.md`
> 验收数据：`tests/golden/L2_materials.json`（oracle：openseespy 3.8.0，dev-only）

---

## 0. 范围

- **`ElasticPP({ E, epsyP, epsyN, eps0? })`** — 单轴弹性-理想塑性（可带初始应变）
- **`Steel02({ Fy, E, b, R0?, cR1?, cR2? })`** — Giuffré–Menegotto–Pinto 钢（曲线过渡 + 反向曲率软化；各向同性硬化
  参数 `a1..a4` 未暴露 —— 保持 OpenSees 默认 `a1=0`（关闭））
- 两者都可用作 `Truss` / 截面 patch/layer 的 `material`（wasm `MatSpec` 按 `kind` 取参数）
- 单杆位移控制循环 golden（`L2_materials.json`）

**不做（本片）**：`Concrete02`、`Hysteretic`（M2-05c）；`Steel02` 各向同性硬化（`a1..a4`）、`sigInit`。

---

## 1. `ElasticPP`

参数：`E > 0`、`epsyP > 0`、`epsyN ≠ 0`（若 `> 0` 取相反数 —— OpenSees 同）、`eps0` 默认 0，全部有限。
`σ_y⁺ = E·epsyP`、`σ_y⁻ = E·epsyN`；有效应变 `ε_eff = ε − eps0`；状态：塑性应变 `ε_p`。

```
σ_tr = E·(ε_eff − ε_p)
σ_tr ≥ σ_y⁺ :  σ = σ_y⁺, ε_p ← ε_eff − σ_y⁺/E, Et = 0
σ_tr ≤ σ_y⁻ :  σ = σ_y⁻, ε_p ← ε_eff − σ_y⁻/E, Et = 0
否则        :  σ = σ_tr, Et = E
```

**OpenSeesPy 3.8.0 实测路径**（`ElasticPP 1 1000 0.01 −0.02 0.0`，19 点；`tests::elastic_pp::matches_opensees_elasticpp_path`）：
`0.004→4(1000)`、`0.010→10(0)`、`0.016→10(0)`、`0.008→2(1000)`、`0→−6(1000)`、`−0.016→−20(0)`、`−0.030→−20(0)`、`−0.020→−10(1000)`、`−0.010→0(1000)`、`0→10(0,刀锋)`、`0.004→2(1000)`、`−0.004→−6(1000)`；
`eps0=0.002` 时 `ε=0→σ=−2`；`epsyN=+0.01` → 行为同 `−0.01`。

**刀锋**：`ε = 0`（塑性后卸载到恰 `σ_tr = σ_y⁺`）处 OpenSees 舍入落外侧给 `Et = 0`；本实现 `≥/≤` 返回 `0`，
两者应力一致（单测在该点只比应力）。

---

## 2. `Steel02`（Giuffré–Menegotto–Pinto）

出处：Menegotto & Pinto (1973), *Method of analysis for cyclically loaded R.C. frames*；
Filippou, Popov & Bertero (1983), EERC 83-19；Giuffrè & Pinto (1970)（`R(ξ)` 参数化，OpenSees 手册参数 `R0,cR1,cR2`）。

参数（有限；`Fy>0`、`E>0`、`0≤b<1`、`R0>0`、`cR1≥0`、`cR2>0`——`cR2+ξ` 为分母、ξ 首次进入弹塑性分支可为 0）：`Fy`、`E`、`b`（屈服后切线比）、
`R0`（默认 15）、`cR1`（默认 0.925）、`cR2`（默认 0.15）；`ε_y = Fy/E`。

**分支状态**（每条分支由反向点 `(ε_r, σ_r)` 与方向 `d = ±1` 定义）：

```
ε_0 = d·ε_y + (E·ε_r − σ_r)/(E(1−b))              （弹性线 ∩ 塑性渐近线）
σ_0 = σ_r + E(ε_0 − ε_r)
ε*  = (ε − ε_r)/(ε_0 − ε_r)
σ   = σ_r + (σ_0 − σ_r)·[ b·ε* + (1−b)·ε*/(1+|ε*|^R)^{1/R} ]
dσ/dε = [ b + (1−b)/(1+|ε*|^R)^{1+1/R} ]·(σ_0 − σ_r)/(ε_0 − ε_r)
```

**曲率 `R`**（分支起点）：历史拉/压最大应变 `ε_max`、`ε_min`（**初始化为 `±ε_y`**）：

```
ε_m = ε_max（d=+1）或 ε_min（d=−1）
ξ   = |ε_m − ε_0| / ε_y
R   = R0·(1 − cR1·ξ/(cR2 + ξ))
```

**状态机**：零增量（`ε == ε_committed`）→ 保持 committed 应力/切线（OpenSees 实测重复 `setStrain` 结果不变）。
方向 `d_trial = sign(ε − ε_committed)` 与已提交方向不同 → 以 committed 点 `(ε_c, σ_c)` 为新反向点、按上式算
`ε_0, σ_0, ξ, R` 开始新分支。`ε_max/ε_min` 随 trial 更新。`commit`/`revert` 全体状态（含 `ε_r, σ_r, d, R, ε_0, σ_0, ε_max, ε_min`）。

**OpenSeesPy 3.8.0 实测路径**（`Steel02 1 60 29000 0.01`，30 点循环；`tests::steel02::matches_opensees_steel02_path`，
应力/切线 1e-8 内一致）：首分支 `R=15`；反向至 0.008 后 `ξ=2.8667, R=1.8149`；到 −0.008 后 `ξ=5.8221, R=1.4735`；
到 0.010 后 `ξ=6.8276, R=1.4233`（`ξ` 与 `R` 由上式精确复现；`(ε_0,σ_0)` 交点见单测）。代表点：

| ε | σ | Et | 备注 |
|---|---|---|---|
| 0.0015 | 43.477025 | 28755.9 | 过渡段（R=15） |
| 0.002 | 56.225516 | 17664.2 | 屈服膝部 |
| 0.008 | 61.719999 | 290.000 | 渐近 bE |
| 0.006 | 10.745254 | 20173.3 | 反向（R=1.8149） |
| −0.008 | −56.445888 | 851.33 | 反向分支末 |
| −0.004 | 16.046497 | 9130.9 | 再反向（R=1.4735） |
| 0.010 | 54.720151 | 859.80 | 第二正向分支末 |
| −0.012 | −56.723528 | 661.79 | 第四分支末（R=1.4233） |

**错误**：`Fy ≤ 0` / `E ≤ 0` / `b ∉ [0,1)` / `R0 ≤ 0` / `cR1 < 0` / `cR2 ≤ 0` → `badArgs`；NaN/Inf → `nonFinite`。

---

## 3. Oracle golden（`L2_materials.json`）

模型（两个 case 共用）：`ndm=2, ndf=2`；节点 1 (0,0) 固定、节点 3 (1,1) 固定、节点 2 (1,0) 自由；
杆 1–2：`A=1, L=1`（**应变 = 位移 u**）测试材料；杆 2–3：弹性竖撑（`Elastic 1000`，给 uy dof 刚度，
DisplacementControl 需要）；`Linear` 序列 + 节点 2 `fx=1`；`Newton` + `NormUnbalance 1e-9`；`DisplacementControl node 2 dof 1`。

| case | 材料 | 位移段（du × 步数） | 步数 |
|---|---|---|---|
| `elastic_pp` | `ElasticPP(1000, 0.01, −0.02, 0)` | `+0.004×4` → `−0.004×12` → `+0.004×12` | 28 |
| `steel02` | `Steel02(60, 29000, 0.01)`（默认 R0/cR1/cR2） | `+0.001×8` → `−0.001×16` → `+0.001×18` → `−0.001×22` | 64 |

每步记 `{u, N, t, it}`；`t = N`（单位荷载的荷载因子 = 杆轴力）。末步：`elastic_pp` `u=0.016, N=10`；
`steel02` `u=−0.012, N=−56.7235278682`。

- `tolerance = {rtol: 1e-6, atol: 1e-9}`；本实现 Rust/JS 全绿（应力/位移/时间一致；oracle `it=1` 逐点，不比较）
- 对 OpenSees 实测的 `Steel02` 单点路径 30 点 × (σ, Et) 相对差 < 1e-8（见上）

---

## 4. JS API

```js
import { ElasticPP, Steel02, Truss } from "fea.js";

new ElasticPP({ E: 1000, epsyP: 0.01, epsyN: -0.02 });          // eps0 可选（默认 0）
new ElasticPP({ E: 1000, epsyP: 0.01, epsyN: 0.02 });           // epsyN > 0 → 取相反数 → epsyN = −0.02
new Steel02({ Fy: 60, E: 29000, b: 0.01 });                      // R0=15, cR1=0.925, cR2=0.15
new Steel02({ Fy: 60, E: 29000, b: 0.01, R0: 18, cR1: 0.9, cR2: 0.1 });

new Truss({ i: n1, j: n2, A: 1, material: new Steel02({ Fy: 60, E: 29000, b: 0.01 }) });
```

| 类 | getters | 说明 |
|---|---|---|
| `ElasticPP` | `E`, `epsyP`, `epsyN`（取相反数后）, `eps0`, `kind="ElasticPP"` | wasm 类；构造器调 `feajs-materials::ElasticPP::new` 校验 |
| `Steel02` | `Fy`, `E`, `b`, `R0`, `cR1`, `cR2`, `kind="Steel02"` | wasm 类；校验后保存 |

## 5. 实现落点

- `feajs-materials/src/elastic_pp.rs`（`ElasticPP`）· `steel02.rs`（`Steel02`）；`lib.rs` 导出
- `feajs-wasm/src/classes.rs`：wasm 类 `ElasticPP` / `Steel02`；`MatSpec` 增 `ElasticPP` / `Steel02`（Truss、patch/layer 共用）；
  `lib.rs` 导出
- `packages/fea.js/scripts/build.mjs`：`export const { …, Steel02, ElasticPP, … }`；d.ts 增类与 material 联合类型

## 6. 测试与验收

| 层 | 内容 |
|---|---|
| Rust `feajs-materials::elastic_pp` | 5：OpenSees 19 点路径 · `eps0` 初始应变 · `epsyN>0` 取反 · commit/revert + 错误 · clone（含边界说明） |
| Rust `feajs-materials::steel02` | 5：OpenSees 30 点循环路径（σ/Et 1e-8）· 单调渐近 + 初始切线 · 零增量 + 反向探针 · commit/revert + 错误 · clone |
| Rust `crates/feajs-api/tests/l2_materials.rs` | 2：ElasticPP 28 步 golden · Steel02 64 步 golden |
| JS `tests/js/l2_materials.test.ts` | 4：ElasticPP golden 28 步 · Steel02 golden 64 步 · 构造/getter/校验（含 `epsyN` 取反）· Truss 中 ElasticPP 弹性→理想塑性→卸载 |
| Oracle | `oracle/cases/L2_materials.py` → `tests/golden/L2_materials.json` |
| 文档 | 本 spec · `guide/api-materials.md` · `examples/README?` · `docs/00` · README |

**Gate**：全绿 + clippy `-D warnings` + fmt；golden 容差 1e-6/1e-9 内。
