# MILESTONE M7（首批）— 静力积分器 `ArcLength` / `MinUnbalDispNorm` + `eigen` 特征值 / 模态分析

> 日期：2026-12-21 · 状态：**M7 首批（`docs/02` 优先级 1–2）完成**（工作树，未 `git add/commit`，待父代理验收提交）。
> 规格：[`docs/specs/M7-01-integrators.md`](specs/M7-01-integrators.md) · [`docs/specs/M7-02-eigen-modal.md`](specs/M7-02-eigen-modal.md) ·
> 计划：[`docs/02-feajs-开发计划.md`](02-feajs-开发计划.md) §M7 · 进度：[`docs/00-开发路径.md`](00-开发路径.md) §3k / §3l ·
> 用户文档：[`docs/guide/api-analysis.md`](guide/api-analysis.md) / [`docs/guide/api-model.md`](guide/api-model.md) / [`site/guide/analysis.md`](../site/guide/analysis.md) / [`site/guide/model.md`](../site/guide/model.md) ·
> 示例：[`examples/arc_length_pushover.js`](../examples/arc_length_pushover.js) · [`examples/modal_analysis.js`](../examples/modal_analysis.js)。

## 1. 交付

| 层 | 交付 |
|---|---|
| `feajs-analysis` | `Integrator::{ArcLength { step }, MinUnbalDispNorm { dlambda1, jd, min_lambda, max_lambda }}`；`run_arc_length_step`（位移范数柱面弧长 `‖Δu‖₂ = Δs`：预测 `K⁻¹dP/dt` + 校正 `K⁻¹R`/`K⁻¹dP/dt` + 约束二次方程求根 + 方向一致根选择 + 收敛写反力 commit + 失败回滚）；`run_min_unbal_step`（自适应荷载步，复用既有 Newton / 线性路径）；`assemble_internal_force` / `write_disp` / `write_reactions` 辅助；新增 `eigen.rs`（自写 Cholesky `K=L Lᵀ` + 合同变换 `C=L⁻¹ML⁻ᵀ` + 循环 Jacobi + M-归一 + 全 dof 振型写回；`solve_eigen`）与 1 单测 |
| `feajs-api` | `Session::{run_with, run_with_into}` 分派新积分器；`run_arc_length_into`、`run_min_unbal_into`、`reset_min_unbal`、`Session::eigen(num_modes)`；新增状态 `arc_length_prev_du` / `min_unbal_state`（切换积分器清除对侧状态）；重导出 `EigenResult` |
| `feajs-wasm` | `ArcLength` / `MinUnbalDispNorm` 类（构造校验 + 只读字段 + `kind`）；`analysis("static", …)` 解析与静态积分器拒绝信息更新（含两新类）；`Model.eigen(numModes?)` → `{ numModes, eigenvalues, frequencies, periods, modeShapes: Float64Array[] }` |
| `packages/fea.js` | facade 导出 `ArcLength` / `MinUnbalDispNorm`（node/web 双入口）；`index.d.ts` 增 `ArcLength`、`MinUnbalDispNorm`、`EigenResult`、`Model.eigen(numModes?: number \| { numModes?: number })`、`analysis("static")` 积分器联合类型；release 双目标 wasm |
| 测试（Rust） | `crates/feajs-api/tests/m7_integrators.rs` **11 tests** · `crates/feajs-api/tests/m7_eigen.rs` **5 tests**（+ `feajs-analysis` eigen 单测 1） |
| 测试（JS） | `tests/js/m7_integrators.test.ts` **11 tests** · `tests/js/m7_eigen.test.ts` **5 tests** |
| 示例 | `examples/arc_length_pushover.js`（Concrete01 软化桁架 `ArcLength` 15 步越过峰值 + 与 `DisplacementControl` 同 u 对照 + `MinUnbalDispNorm` 上升段 8 步）· `examples/modal_analysis.js`（8 单元悬臂梁前 3 阶 + Euler–Bernoulli 对照 + 残差/正交性 + Steel01 屈服前后切线频率） |
| 文档 | `docs/specs/M7-01-integrators.md` · `docs/specs/M7-02-eigen-modal.md` · 本报告 · `docs/00-开发路径.md` 头部/§3k/§3l/§4/§5 · `docs/02` §M7 状态脚注 · `README.md` · `docs/guide/{README,api-analysis,api-model,examples}.md` · `site/guide/{analysis,model,examples}.md` · `docs/04-feajs-JS-API设计.md` · `packages/fea.js/README.md` · `examples/README.md` |

**不改动**：既有 `LoadControl` / `DisplacementControl` 行为、既有材料/单元/截面公式、`tests/golden/*`（21 个）、既有测试与 `docs/reviews/`。

## 2. API 摘要

```ts
// 静力积分器（M7-01）
new ArcLength({ step })                                   // 位移范数柱面弧长 ‖Δu‖₂ = Δs（step > 0 有限）
new MinUnbalDispNorm({ dlambda1, Jd?, minLambda?, maxLambda? })   // 默认 Jd=5, minLambda=1e-8, maxLambda=1e6

m.analysis("static", {
  integrator: new ArcLength({ step: 0.003 }),
  algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
}).run(1);            // r.time = 荷载因子（可升后降）；r.norms[0] = 最终 ‖R_free‖₂

// 特征值 / 模态（M7-02）
const r = m.eigen(3); // 或 m.eigen() / m.eigen({ numModes: 3 })
// r = { numModes, eigenvalues[], frequencies[], periods[], modeShapes: Float64Array[] }
```

- Rust：`Session::run_with(..., Integrator::ArcLength { step }, ...)` / `Integrator::MinUnbalDispNorm { .. }`、`Session::eigen(num_modes) -> Result<EigenResult, FeaError>`；`feajs-analysis` 导出 `run_arc_length_step` / `run_min_unbal_step` / `solve_eigen` / `EigenResult`。
- `ArcLength` 语义：预测 `K q = dP/dt`、`Δu_pred = q·sign·Δs/‖q‖`（首步 `+1`，之后 `sign(q·Δu_prev)`）；校正解 `K δu_r = R`、`K δu_q = dP/dt`，约束二次方程 `a δt² + b δt + c = 0`（`a=‖δu_q‖², b=2(Δu+δu_r)·δu_q, c=‖Δu+δu_r‖²−Δs²`），根选择取与当前 `Δu` 同向的根；收敛 `‖R_free‖₂ < tol`（每步至少 1 次校正）；收敛后写反力 + commit。
- `MinUnbalDispNorm` 语义：每步 `t += Δλ` 按 LoadControl 式 Newton（或 `Linear` 一次求解）；成功步后 `Δλ_next = sign(Δλ)·clamp(|Δλ|·Jd/max(k,1), minLambda, maxLambda)`（`k` = 该步迭代次数）；状态跨 `run(1)` 持久、新 `analysis` 重置。
- `eigen` 语义：自由 dof 上 `K φ = λ M φ`（`K` = 当前切线刚度、`M` = 节点质量 + 单元质量）；`K` Cholesky → `C = L⁻¹ M L⁻ᵀ` → 循环 Jacobi → 最大 `μ = 1/λ` → `φ = L⁻ᵀ y`；M-归一 `φᵀMφ = 1`、最大幅值分量取正；固定 dof 为 0；全 dof 振型长度 = 节点数 × ndf；**不修改模型状态**（不 commit、不改 `time`/位移/反力）。

## 3. 限制与明确不支持

| 项 | 行为 |
|---|---|
| `ArcLength` + `Linear` 算法 | `badArgs`（弧长需迭代/求根） |
| `ArcLength` + `dP/dt = 0`（`ConstantSeries` / `loadConst` 冻结 / 无荷载） | `badArgs` |
| `ArcLength` + `rigidDiaphragm` | `unimplemented`（`MinUnbalDispNorm` 支持） |
| `ArcLength` 无实根 / `maxIter` 不足 / 奇异 | `convergence` / `convergence` / `singular`，回滚（位移/材料/`time`/方向保留） |
| `ArcLength` 是否有 `alpha` 荷载权重 / 自适应 `Δs` / 线搜索 | 未做（纯位移范数约束 + 固定 `Δs`） |
| 精确极限点处 `K_t` 恰好奇异 | `singular`（用不恰好落在极值点的 `step` 采样即可越过） |
| `MinUnbalDispNorm` 参数非法（零/非有限/`Jd<1` 或小数/`minLambda<=0`/`minLambda>maxLambda`） | `badArgs` / `nonFinite` |
| `MinUnbalDispNorm` 不收敛 / 奇异 | `convergence` / `singular`，回滚（`t` 不变） |
| `eigen` + `rigidDiaphragm` | `unimplemented`（无 `TᵀKT`/`TᵀMT` 投影） |
| `eigen` 且 `K` 非正定 / 奇异（软化、机构、未约束刚体模态） | `badArgs`（消息含 `K not positive definite`）；不返回负/零特征值 |
| `eigen` 且 `M` 全零 / 正特征值不足（集中质量梁超请求） | `badArgs` |
| `eigen` 且无自由 dof / `numModes = 0` / `numModes > nfree` / 非整数 | `badArgs`；非有限 → `nonFinite` |
| `eigen` 规模 / 算法 | 稠密 `O(n³)`（`n ≤ 300` 可接受）；无稀疏 Lanczos / 子空间迭代 / shift-invert |
| `responseSpectrum` / `modalDamping` | 未做（M7 剩余 backlog） |
| 自适应状态 / 方向状态的 save/restore | 不随快照保存（`analysis` 配置本就不序列化；恢复后重新 `analysis`） |

## 4. 实测数字（2026-12-21）

| 项 | 结果 |
|---|---|
| `cargo fmt --all -- --check` | ✓ |
| `cargo clippy --workspace --all-targets -- -D warnings` | ✓ |
| `cargo test --workspace` | **383 passed / 0 failed / 2 ignored**（366 + 17：`m7_integrators` 11 + `m7_eigen` 5 + `feajs-analysis` eigen 单测 1；2 ignored = 既有 doctest + CLI 冒烟） |
| `cargo test -p feajs-api --test m7_integrators --test m7_eigen` | **16 passed / 0 failed**（11 + 5） |
| `pnpm --filter fea.js build:release` | ✓（wasm raw **1,337,846 B**；Node zlib gzip-9 **465,181 B**；较 M6.5 基线 1,289,395 / 446,118 +48,451 / +19,063 B） |
| `pnpm --filter feajs-web check:budget` | ✓（wasm-web / wasm-node raw 1,337,846 B ≤1,572,864 · gzip-9 465,181 B ≤512,000） |
| `pnpm test`（vitest） | **31 files / 201 tests passed**（+2 files / +16 tests：`m7_integrators` 11 + `m7_eigen` 5；0 failed） |
| `node examples/*.js` | **29/29**（+2：`arc_length_pushover.js` / `modal_analysis.js`） |
| `pnpm --filter feajs-web build` | ✓（wasm 1,337.84 kB / gzip 470.16 kB；主 JS 3,393.27 kB / gzip 869.67 kB；worker 87.78 kB；CSS 106.55 kB） |
| `pnpm --filter feajs-web test:e2e` | **11 passed / 0 failed**（3.3 min，默认 msedge + SwiftShader；未改 demo，无回归） |
| `pnpm docs:build` | ✓（vitepress v1.6.4，18.10 s） |
| `site/` 内部词检查 | `grep -rn "codex\|审查\|M[0-9]-" site --include=*.md` 空（exit 1） |
| goldens | 21（未改既有 golden） |

**关键数字**

- **1-DOF Concrete01 软化桁架**（`L=10, A=2, fpc=-4, epsc0=-0.002, fpcu=-0.5, epsU=-0.02`；解析峰值 `t=8 @ u=-0.02`）：`ArcLength(step=0.003)` × 15 步，采样峰值步 7 `t=7.961111111 @ u=-0.021`（解析同值），随后单调下降至步 15 `t=7.027777778 @ u=-0.045`；每步 `iterations=[1]`、残差 `0`（≤1e-15）、约束 `|‖Δu‖−Δs| ≤ 1e-18`。
- **ArcLength vs DisplacementControl**（同 15 个 `u` 点）：`max |Δt| = 8.882e-16`（断言 ≤1e-9）；`ModifiedNewton` 同路径 `|Δt| ≤ 1e-9`。
- **2-DOF Concrete01 链**（`A1=2, A2=1`；理论极限 `t=16/3≈5.3333`）：`ArcLength(0.005)` × 12 步，峰值采样步 7 `t=5.3305518`，步 8 起下降至 4.8645657；残差 ≤ `2.168e-10`（tol 1e-9）、约束误差 ≤ `1.735e-18`。
- **MinUnbalDispNorm**（2-DOF 链，`dlambda1=0.05, Jd=5, minLambda=1e-8, maxLambda=0.3` × 15）：`Δλ = [0.05, 0.0833333, 0.1388889, 0.2314815, 0.2893519, 0.3×10]`，`t_final = 3.7930556`，`max k = 4`，残差 ≤ `1.332e-15`，位移误差 ≤ `2.602e-18`；与固定步长 `LoadControl` 同 `t` 差 `3.469e-18 / 5.204e-18`；`Linear` 算法 `k=1` → 按 ×`Jd` 增长并裁剪；负 `dlambda1` 符号保持；刚性隔板壳墙 `MinUnbalDispNorm(0.2, Jd=2)` × 3 → `t=0.6`、`iterations=[2,2,2]`，与 `LoadControl(0.2)` 差 ≤1e-10。
- **eigen 1-DOF 弹簧-质量**（`k=100, m=2`）：`λ=50`、`ω=7.0710678118654755`、`T=0.8885765876316732`、`φ=[0, 0, 0.7071067811865475, 0]`。
- **eigen 3-DOF 链**解析 `λ_j = 400 sin²((2j−1)π/14)`：`[19.80622641951616, 155.4958132087371, 324.69796037174666]` vs `[19.806226419516175, 155.49581320873708, 324.6979603717467]`，max 相对误差 `7.175e-16`。
- **eigen 2D 悬臂梁**（8×`ElasticBeamColumn2D`，`L=10, E=1000, A=1, I=0.01, rho=1, consistent`）：`ω_FEM = [0.111186397, 0.696847519, 1.952223929]` vs Euler–Bernoulli `[0.111186165, 0.696791804, 1.951037228]`，相对误差 `2.08e-6 / 8.00e-5 / 6.08e-4`；4→8 单元单调收敛；**NumPy 独立对照**（27×27 `K`/`M`：`cholesky` + `eigvalsh(L⁻¹ML⁻ᵀ)`）max 相对差 `5.704e-13`；`max |ΦᵀMΦ − I| = 4.313e-15`（NumPy 侧 `4.25e-15`）；`max ‖Kφ−λMφ‖/‖Kφ‖ = 9.430e-13`（Rust 测试断言 ≤1e-9）。
- **非线性切线**：1-DOF `Steel01(E=100, Fy=1, b=0.1)` 弹性 `λ=100, ω=10`；`LoadControl(1.5)` 屈服后（`u=0.06`）切线 `bE=10` → `λ=10, ω=3.162278`；eigen 前后 `disp`/`axialForce()`/`time` 不变（≤1e-15），随后继续加载到 `t=2.0` 正常收敛。
- **失败回滚**：`ArcLength` 第 7 步 `maxIter=1` → `convergence`，`time/u/N` 保持步 6 状态，续跑 6 步与连续 12 步路径差 ≤1e-9；`MinUnbalDispNorm` `maxIter=1` 或 `dlambda1=8.5`（越峰）→ 回滚 `t=0/u=0/N=0`，换小 `dlambda1` 续跑成功。

## 5. 与计划 Gate 对照（`docs/02` §M7 优先级 1–2）

| 计划项 | 交付 | 结果 |
|---|---|---|
| 优先级 1：`ArcLength` / `MinUnbalDispNorm` 积分器 | Rust `Integrator` 变体 + 独立求解函数 + `Session` 分派 + wasm/facade 类 + d.ts | ✅ 软化路径越过极限点（t 先升后降）；自适应步长符合公式；失败回滚；参数错误明确 |
| 优先级 2：`eigen` 特征值 + 模态（自写） | `feajs-analysis/src/eigen.rs`（Cholesky + 循环 Jacobi，无新依赖）+ `Session::eigen` + `Model.eigen` + d.ts | ✅ 1-DOF/3-DOF 解析 ≤`7.2e-16`；悬臂梁 vs Euler–Bernoulli / NumPy ≤`5.7e-13`；残差 ≤`9.4e-13`；正交性 `4.3e-15`；切线频率变化；错误路径 |
| 测试（Rust `m7_integrators.rs` / `m7_eigen.rs`，JS `m7_integrators.test.ts` / `m7_eigen.test.ts`） | 11 + 5 Rust；11 + 5 JS | ✅ 全过 |
| 示例 `examples/arc_length_pushover.js` / `examples/modal_analysis.js` | 两示例可跑并打印对照数字 | ✅ |
| 文档（specs / MILESTONE / 00 / README / guide / site / 04 / 包 README / 示例 README） | 本报告与链接文档 | ✅ |
| 不回归既有行为 | `LoadControl` / `DisplacementControl` / goldens 21 / 既有测试 | ✅（见 §4 实测） |

## 6. 剩余 backlog（未做，按 `docs/02` §M7 优先级 3–12 滚动）

本批只交付优先级 1–2；以下**未实现**（保留在 `docs/02` §M7 表中，不删除）：

- 优先级 3：更多材料 —— `HystereticSM`、`SteelDRC(V)`、`Pinching4`、`BoucWen`、`Concrete04`、`ReinforcingSteel`。
- 优先级 4：recorder 更多类型、`save/restore` 打磨（录制器/包络/激励的序列化、快照压缩等）。
- 优先级 5：`HHT` / `TRBDF2` / `GeneralizedAlpha` / `ExplicitDifference` 全量。
- 优先级 6：`SSPquadUP`、`brickUP` / `bbarBrickUP` / `SSPbrickUP`、u-p 耦合材料（多孔介质）。
- 优先级 7：`KrylovNewton` / `BFGS` / `Broyden` / `NewtonLineSearch` + `Accelerator`。
- 优先级 8：`equalDOF`、`rigidLink`、`imposedMotion`、`Penalty` / `Lagrange` 约束完善。
- 优先级 9：`responseSpectrum`、`modalDamping`（依赖本批 `eigen` 输出）。
- 优先级 10：`ZeroLengthContact*`、`Joint2D/3D`、`MVLEM`、`ShellNLDKGQ`、`ShellMITC9`、`Tri31UP` 等。
- 优先级 11：`Corotational` 变换、`TwoNodeLink` 更多方向。
- 优先级 12：**GPU/WebGPU 后端（M8）**（G0 spike → G1 `gpuCg` → G2 显式动力学 batch）。
- 本批内明确延后的细化项：`ArcLength` 的 `alpha` 荷载-位移组合约束 / 自适应 `Δs` / 线搜索 / 与 `rigidDiaphragm` 组合；`eigen` 的 `rigidDiaphragm` 投影（`TᵀKT`/`TᵀMT`）、稀疏 Lanczos / 子空间迭代、`K` 非正定（负/零特征值）与 shift-invert、复模态 / 非对称 `K`。

## 7. 偏差与说明

- **软化材料选 `Concrete01`**：既有 `Steel01` 构造校验拒绝 `b ≤ 0`（`tests/js/l2_steel01.test.ts:104`，保持不改），故 1-DOF / 2-DOF 软化路径用 `Concrete01` 受压软化段（解析抛物线上升 + 线性下降）；屈服后切线频率对照用 `Steel01(b=0.1 > 0)` 硬化段（非软化）。
- **`ArcLength` 纯位移范数约束**（无 `alpha`）：任务书指定 `‖Δu‖²=Δs²`；唯一参数 `step = Δs`。与位移控制对照（同 `u`）直观，1-DOF 下等价于位移驱动的荷载因子回代。
- **`ArcLength` 每步至少 1 次校正**：线性弹性预测已满足平衡与约束，仍做 1 次校正使 `iterations ≥ 1`（`[1]`），保证 `norms` 记录最终残差 `‖R‖₂`。
- **`ArcLength` + `rigidDiaphragm` → `unimplemented`**：隔板投影 + 弧长约束二次方程需额外约束处理；`MinUnbalDispNorm` 复用既有隔板 Newton 路径故支持（有测试）。
- **`MinUnbalDispNorm` 的 `Jd` 语义**：clean-room 简化 —— 「目标迭代次数」，`Δλ_next = sign·clamp(|Δλ|·Jd/max(k,1))`；与 OpenSees 同名积分器内部的最小非平衡位移范数归一化细节无关。
- **`eigen` 用 `K` 当前切线**：非线性状态下取 `assemble_tangent` 的当前切线（屈服后切线 `bE` → 频率下降）；`assemble_tangent` 会按当前节点位移同步单元 trial（与 `m.systemMatrix()` 一致），在收敛状态等价幂等，不 commit、不改 `time`/位移。
- **`eigen` 数值算法自写**：`K` Cholesky（相对主元阈值 `1e-12·μ_max`）+ `C=L⁻¹ML⁻ᵀ` + 循环 Jacobi（最多 100 轮扫描，`off ≤ 1e-15·‖diag‖` 停）；无新外部依赖；未复制/翻译 OpenSees 源码；NumPy 仅作独立数值对照（不进入运行时/测试依赖）。
- **`eigen` 振型符号**：最大幅值分量取正（确定性输出）。
- **未 `git add/commit/push/reset`**：全部改动在工作树，待父代理提交；`docs/reviews/` 未改动。
