# M7-04 · 静力收敛算法 `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`（优先级 7）

> 状态：**完成**（2026-12-21，M7 优先级 7 第一批；`Accelerator` 单独对象仍未做）。
> 代码：`crates/feajs-analysis/src/algorithms.rs`（新，通用迭代核心）、`crates/feajs-analysis/src/static_analysis.rs`
> （`Algorithm` 4 变体、LoadControl / MinUnbalDispNorm / DisplacementControl / ArcLength / rigidDiaphragm 分派、
> `validate_nonlinear_algorithm` 校验）、`crates/feajs-analysis/src/lib.rs`、`crates/feajs-api/src/session.rs`
> （循环前校验 + `run(0)`）、`crates/feajs-wasm/src/classes.rs`（4 个 wasm 类 + `analysis` 实例解析）、
> `packages/fea.js/scripts/build.mjs`（node/web 双入口导出 + `index.d.ts`）。
> 测试：`crates/feajs-api/tests/m7_algorithms.rs`（12 tests）、`tests/js/m7_algorithms.test.ts`（7 tests）；
> 示例：`examples/advanced_algorithms.js`。
> clean-room：算法取自公开文献（Dennis & Schnabel 1983《Numerical Methods for Unconstrained Optimization and
> Nonlinear Equations》的 Broyden 逆更新；Nocedal & Wright 2006 / Kelley 1995 的 BFGS 逆 Hessian 更新与 Armijo
> 回溯线搜索；Grippo、Lampariello & Lucidi 1986 的非单调线搜索参考；Anderson 1965 / Walker & Ni 2011 的
> Anderson 加速），按 fea.js 的残差/收敛约定独立实现；**不声称与 OpenSees 逐迭代一致**（OpenSees 的同名算法
> 在历史深度、线搜索细节、加速子空间构造上可能不同），本批也未做 OpenSees 黑盒对拍 golden。
> 不变量：不改既有 `Linear` / `NewtonRaphson` / `ModifiedNewton` 行为与既有 golden 数值；不改 M6.5 快照 schema
> （算法属分析配置，不入快照；`eigen` / 积分器状态不受影响）；不删既有测试；无新依赖。

## 1. 目标与不变量

1. 在静力分析中新增四种收敛算法（`Algorithm` 枚举 4 变体 + Rust 求解循环 + JS 类/d.ts），可与
   `LoadControl` / `DisplacementControl` / `MinUnbalDispNorm` / `ArcLength` 组合；`rigidDiaphragm` 静力路径
   （`LoadControl` / `MinUnbalDispNorm`）同样接入。
2. 统一残差/方向/更新/收敛约定：每步 `R = P(t) − f_int(u)`（自由 dof 或隔板投影 `Tᵀ(P − f_int)`），
   求方向 `Δu`，更新 `u ← u + α Δu`；`LoadControl` / `MinUnbalDispNorm` 收敛判据
   `‖αΔu‖₂ < tol`（与既有 `NormDispIncr` 语义一致），`DisplacementControl` / `ArcLength` 沿用各自积分器
   的残差判据 `‖R_free‖₂ < tol`（因受控位移/弧长约束已给定）；成功步 commit + 写反力 + 记录
   `iterations` / `norms`；失败（`max_iter` 内未收敛、奇异、非有限、线搜索失败）回滚到步前 committed 状态，
   返回 `FeaError::Convergence { iter, norm, test: "<算法名>" }`（`test` = `NewtonLineSearch` / `Broyden` /
   `BFGS` / `KrylovNewton`）或相应错误。
3. 参数校验：`tol` 有限且 `> 0`；`max_iter` 整数 `≥ 1`；`NewtonLineSearch` 的 `eta ∈ (0, 1)`、
   `min_alpha ∈ (0, 1)`；`KrylovNewton` 的 `max_dim` 整数 `1..=8`。非法值 → `badArgs`；`NaN`/`Inf` →
   `nonFinite`；`run(0)` 仍校验参数/组合（与既有 `ArcLength` / `MinUnbalDispNorm` 一致）。
4. 既有 `Linear` / `NewtonRaphson` / `ModifiedNewton` 路径逐位不变；Rust 既有 416 测试与 JS 既有 215 测试
   全过；既有 23 golden 未改；release wasm 在预算内（raw ≤1,572,864 B、Node zlib gzip-9 ≤512,000 B）。
5. 明确范围：四种算法只用于**静力**分析；`analysis("transient", …)` 对四种新算法返回 `unimplemented`
   （时程的 `validate_common` 仍只接受 `Linear` / `NewtonRaphson` / `ModifiedNewton`）。

## 2. API

### 2.1 Rust（`feajs-analysis` / `feajs-api`）

```rust
pub enum Algorithm {
    Linear,
    NewtonRaphson { tol: f64, max_iter: usize },
    ModifiedNewton { tol: f64, max_iter: usize },
    NewtonLineSearch { tol: f64, max_iter: usize, eta: f64, min_alpha: f64 },
    Broyden { tol: f64, max_iter: usize },
    BFGS { tol: f64, max_iter: usize }, // Rust 变体名保持大写（#[allow(non_camel_case_types)]）
    KrylovNewton { tol: f64, max_iter: usize, max_dim: usize },
}
```

- 各积分器入口 `run_newton_step` / `run_disp_ctrl_step` / `run_arc_length_step` / `run_min_unbal_step`
  均接受上述 7 种算法（`Linear` 在需要迭代的积分器中被拒，见 §4）。
- `Session::run_with` / `run_with_into` 在循环前调用 `validate_nonlinear_algorithm`（`ArcLength` /
  `DisplacementControl` / `MinUnbalDispNorm` 及 `LoadControl` 的 M7-04 新算法；其内部调用 `validate_fields`），
  因此 `run(0)` 也会报参数/组合错误。

### 2.2 JS / TypeScript（`fea.js`）

```js
import { NewtonLineSearch, Broyden, BFGS, KrylovNewton, LoadControl } from "fea.js";

new NewtonLineSearch({ tol: 1e-10, maxIter: 30, eta: 0.5, minAlpha: 1e-4 });
new Broyden({ tol: 1e-10, maxIter: 30 });
new BFGS({ tol: 1e-10, maxIter: 30 });
new KrylovNewton({ tol: 1e-10, maxIter: 30, maxDim: 4 });

m.analysis("static", {
  integrator: new LoadControl({ stepSize: 0.5 }),
  algorithm: new KrylovNewton({ maxDim: 4 }),
}).run(1);
```

| 类 | 构造选项（camelCase） | 默认值 | 只读属性 |
|---|---|---|---|
| `NewtonLineSearch` | `tol?`, `maxIter?`, `eta?`, `minAlpha?` | `tol=1e-10`, `maxIter=30`, `eta=0.5`, `minAlpha=1e-4` | `tol`, `maxIter`, `eta`, `minAlpha`, `kind` |
| `Broyden` | `tol?`, `maxIter?` | `tol=1e-10`, `maxIter=30` | `tol`, `maxIter`, `kind` |
| `BFGS` | `tol?`, `maxIter?` | `tol=1e-10`, `maxIter=30` | `tol`, `maxIter`, `kind` |
| `KrylovNewton` | `tol?`, `maxIter?`, `maxDim?` | `tol=1e-10`, `maxIter=30`, `maxDim=4` | `tol`, `maxIter`, `maxDim`, `kind` |

- 默认 `tol=1e-10`、`maxIter=30` 与 `NewtonRaphson` / `ModifiedNewton` 一致；`maxDim` 默认 `4`，合法范围
  `1..=8`（整数）。
- **未知键**：与既有 `parse_algo_opts` 一致，构造函数只读取已知键，未知键被**忽略**（不报错）；值类型错误
  （如 `tol: "x"`、`maxIter: "5"`、`eta: null`）→ `badArgs`；`NaN` / `Infinity` → `nonFinite`；范围/整数
  违规 → `badArgs`（消息含类名与键名）。
- `m.analysis("static", { algorithm })` 接受 7 种算法实例：`Linear`、`NewtonRaphson`、`ModifiedNewton`、
  `NewtonLineSearch`、`Broyden`、`BFGS`、`KrylovNewton`；新算法必须由对应 wasm 类构造（`instanceof` 校验，
  与 `ArcLength` / `MinUnbalDispNorm` 相同），裸对象 `{ kind: "KrylovNewton" }` 仍保持旧行为 →
  `unimplemented`；未知 `kind` → `badArgs`。
- `ArcLength` / `MinUnbalDispNorm` 未显式给 `algorithm` 时仍默认 `NewtonRaphson({ tol: 1e-10, maxIter: 30 })`；
  显式 `Linear` → `badArgs`；新算法均可与二者组合（`ArcLength` 仍不支持 `rigidDiaphragm`）。
- `d.ts`：新增 4 个类声明，`analysis("static", …)` 的 `algorithm` 联合类型扩展为 7 种；node / web 两个
  facade 入口均导出 4 个类并登记 `__feajsRegisterClass`。
- **时程入口**：`analysis("transient", { algorithm: <新算法> })` 在 wasm 解析阶段返回
  `unimplemented`（消息说明四种算法为 static-only；`d.ts` 的 transient 重载仍只列 `Linear` /
  `NewtonRaphson` / `ModifiedNewton`）。

## 3. 算法与公式（clean-room）

### 3.1 公共约定

- 变量 `x ∈ R^n`：`LoadControl` / `MinUnbalDispNorm` 为自由 dof 位移（或隔板投影坐标 `u_r`）；
  `DisplacementControl` 为 `(非受控自由 dof 位移增量, 荷载因子 t)`；`ArcLength` 为 `(Δu_free, t)`。
- 残差右端 `r(x) = P(t) − f_int(u)`（隔板路径 `Tᵀ(P − f_int)`）；雅可比 `J(x)` 对 `LoadControl` /
  `MinUnbalDispNorm` 为缩减切线 `K_ff`（隔板 `TᵀKT`），对 `DisplacementControl` 为增广
  `[[K_ff, −dP/dt], 受控行]`，对 `ArcLength` 为增广 `[[K_ff, −dP/dt], Δuᵀ, 0]`。线性化方程 `J δ = r`。
- 所有算法在每次迭代做一次残差/切线装配（线搜索试算只装 `f_int`，不计入 `iterations`）；成功步写最终反力
  `R = f_int − P` 并 `commit_state()`；失败由外层统一 `revert_to_last_commit()` 回滚到步前 committed 状态
  （位移、材料 trial/committed、`time`、隔板/弧长方向状态一并恢复）。
- 收敛测试由积分器指定：
  - `LoadControl` / `MinUnbalDispNorm`：`Conv::Step`，`‖αΔu‖₂ < tol`（隔板为完整 `‖T αΔu_r‖₂`）；
    `norms = [最终 ‖αΔu‖₂]`。
  - `DisplacementControl`：`Conv::Resid`，`‖R_free‖₂ < tol`（`min_iter=0`，受控 dof 位移步首已施加）；
    `norms = [最终 ‖R_free‖₂]`。
  - `ArcLength`：`Conv::Resid`，`‖P − f_int‖₂ < tol`（仅物理残差块，`min_iter=1`，每步至少 1 次校正）；
    `norms = [最终残差]`。
- `max_iter` 为迭代上限；达到上限仍未满足判据 → `FeaError::Convergence { iter: max_iter, norm: 最后范数,
  test: 算法名 }`（`ArcLength` 在 `max_iter` 次校正后仍不收敛同理）；`solve` 奇异 → `singular`；
  非有限残差/方向 → `nonFinite`。

### 3.2 `NewtonLineSearch`

每迭代：

1. 装配 `K_t`、`f_int`，解 `K_t d = r`（Newton 方向）。
2. 记当前残差范数 `‖r‖₂` 入历史（最近 10 个，GLL 非单调参考），取 `r_ref = max(最近 10 个 ‖r‖₂)`。
3. Armijo 回溯（`c = 1e-4`）：从 `α = 1` 开始试 `x + α d`，装配 `f_int` 得残差 `r_try`；
   若 `‖r_try‖₂ ≤ (1 − c α) · r_ref` 则接受；否则 `α ← max(η α, min_alpha)`（`η = eta`），直到
   `α ≤ min_alpha`。试算中的非 `BadArgs` 错误（如材料局部迭代失败）视为该 `α` 不可行继续回退；
   `BadArgs` 直接返回。
4. 若所有候选均不满足 Armijo：取已试有限候选中 `‖r_try‖₂` 最小者（避免在软化非凸区/过小 α 处停滞）；
   全部试算失败则返回最后错误（或 `nonFinite`）。
5. 令 `α_acc` 为接受步长，更新 `x ← x + α_acc d`，`iterations += 1`；按积分器收敛测试判断（步长
   `‖α_acc d‖₂` 或残差）；未收敛继续。

默认 `eta = 0.5`、`min_alpha = 1e-4`；`eta` 越大回退越慢（`η→1` 可能在 `min_alpha` 前试更多次），
`min_alpha` 限制最小试探步长。线搜索历史只影响线搜索参考，不改变收敛判据。

### 3.3 `Broyden`（good Broyden 逆更新）

- 每步开始装配 `J(x₀)` 并用稠密高斯-约当求逆 `H₀ = J(x₀)⁻¹`（步内不重装切线；每步重置）。
- 迭代：`d = H r`；固定回溯保护（`η=0.5`、`α_min=1e-4`，Armijo `c=1e-4`、单调参考 `‖r‖₂`）：
  若方向正常（下降）则 `α=1` 立即接受，不改变纯拟 Newton 步；若过冲/发散则回退；若接受步残差未下降
  或被迫取 `α_min`，则以当前切线重置 `H ← J(x)⁻¹` 并改用 Newton 方向重试一次。
- 割线对：`s = α d`（实际步长），`y = r_old − r_new`（即 `F_new − F_old`，`F = f_int − P`）；逆更新：

```text
H ← H + ((s − H y) sᵀ H) / (sᵀ H y)
```

- 若 `sᵀ H y` 非有限或 `|sᵀ H y| ≤ 1e-14 · max(‖s‖ ‖H y‖, 1e-300)` → 跳过更新（保留旧 `H`）；更新结果
  出现非有限值 → 回滚旧 `H`。更新不假设 `H` 对称（兼容 `DisplacementControl` / `ArcLength` 非对称增广
  雅可比）。

### 3.4 `BFGS`（逆 Hessian 更新）

- 每步开始 `H₀ = J(x₀)⁻¹`（同上，稠密求逆）；迭代方向 `d = H r`；同样带固定回溯保护与失效时
  Newton 方向重置（§3.3）。
- 割线对 `s = α d`、`y = r_old − r_new`；`ρ = 1/(yᵀ s)`，当 `yᵀ s` 非有限或
  `yᵀ s ≤ 1e-14 · max(‖s‖ ‖y‖, 1e-300)` → 跳过更新（保持 `H`）。展开形式（不假设 `H` 对称）：

```text
H ← H + (ρ + ρ² yᵀ H y) s sᵀ − ρ (s (yᵀ H) + (H y) sᵀ)
```

  等价于 `(I − ρ s yᵀ) H (I − ρ y sᵀ) + ρ s sᵀ`；对非对称 `H` 也逐项成立，避免 `DisplacementControl`
  增广系统发散（实现中显式同时计算 `H y` 与 `yᵀ H`）。结果非有限 → 回滚旧 `H`。

### 3.5 `KrylovNewton`（Newton + Anderson(m) type-II 加速）

- 每迭代用当前切线求 Newton 方向 `d_k = J_k⁻¹ r_k`，记不动点映射 `g(u) = u + d(u)`；
  `v_k = g(x_k) = x_k + d_k`。
- 历史保存最近 `max_dim` 个评估对 `(v_j, d_j)`；对最近 `m ≤ max_dim` 个差分
  `Δv_i = v_{i+1} − v_i`、`Δd_i = d_{i+1} − d_i`，解小最小二乘

```text
min_γ ‖ d_k − Σ_{i=1..m} γ_i Δd_i ‖₂     （正规方程 (ΔdᵀΔd + ridge I) γ = Δdᵀ d_k）
u_AA = v_k − Σ γ_i Δv_i
```

  正规方程加 Tikhonov 岭 `ridge = 1e-12 · tr(ΔdᵀΔd)/m`（`m ≤ 8`，小系统直接高斯消元）；`γ` 范数过大
  （`> 1e12`）、差分/候选非有限或病态 → 放弃 AA 候选。`max_dim = 1` 即 AA(1)（割线式加速）。
- 残差比较：分别评估纯 Newton 候选 `v_k` 与 AA 候选 `u_AA` 的 `‖r‖₂`，取较小者（平局取纯 Newton；
  AA 候选评估失败则取纯 Newton，纯 Newton 评估失败但 AA 成功则取 AA）。
- 实际步长 `step = x_chosen − x_k`，按积分器收敛判据判断；历史只保留最近 `max_dim` 对
  （`O(max_dim · n)` 内存）。`max_dim ∈ 1..=8`（默认 4）。

### 3.6 积分器组合

| 积分器 | 变量空间 | 残差/雅可比 | 收敛判据 / `norms` | `rigidDiaphragm` |
|---|---|---|---|---|
| `LoadControl` | 自由 dof 位移（或隔板 `u_r`） | `r = P − f_int`（隔板 `Tᵀ`）；`J = K_ff`（`TᵀKT`） | `‖αΔu‖₂ < tol`（完整 `‖T αΔu_r‖₂`） | 支持（投影空间 `AlgoSpace::Diaphragm`） |
| `MinUnbalDispNorm` | 同上（每步 `t += Δλ` 后按 LoadControl 式求解） | 同上 | 同上（`iterations` 供自适应 `Δλ_next`） | 支持 |
| `DisplacementControl` | `(非受控自由 dof 增量, t)`；受控 dof 步首 `+= incr` 且固定 | 增广 `J`；`r = P(t) − f_int` 全部自由 dof | `‖R_free‖₂ < tol`（`min_iter=0`） | 不支持（既有 `unimplemented`，保持） |
| `ArcLength` | `(Δu_free, t)`；预测同 M7-01（`R0=P(t0)−f_int(u0)`、`q=K⁻¹dP/dt`、`r=K⁻¹R0`、约束二次方程根） | 增广 `J = [[K_ff, −dP/dt], Δuᵀ, 0]`；`r = [P−f_int; −½(‖Δu‖²−Δs²)]` | 物理残差 `‖P−f_int‖₂ < tol`（`min_iter=1`） | 不支持（既有 `unimplemented`，保持） |

- `MinUnbalDispNorm` 的 `Δλ` 自适应公式不变（`sign·clamp(|Δλ|·Jd/max(k,1), min, max)`，首步不裁剪）；
  新算法下 `k` 即该步新算法迭代次数。
- `ArcLength` 的新算法路径仍为**位移范数约束** `‖Δu‖₂ = Δs`（预测/根选择同 M7-01），但每迭代用新算法
  的增广方向更新 `(Δu, t)`；收敛后写反力、commit、返回 `(RunStats, t_final, du_final)`（方向状态
  `arcLengthPrevDu` 仍由 `Session` 保存）。

### 3.7 复杂度与适用规模

- `NewtonLineSearch`：每迭代 1 次切线装配 + 1 次线性解 + 若干次残差装配（线搜索，通常 1 次）。
- `Broyden` / `BFGS`：每步 1 次稠密 `n×n` 求逆（高斯-约当 `O(n³)`，一次性）+ 每迭代 `O(n²)` 矩阵向量乘与
  更新 + 残差/回溯评估；`H` 为稠密 `n×n`（`O(n²)` 内存）。适合小–中模型（`n` 约数百以内）；大模型请用
  `NewtonRaphson` / `KrylovNewton` / `ModifiedNewton`。
- `KrylovNewton`：每迭代 1 次切线装配 + 1 次线性解 + 至多 2 次残差装配 + `O(m² n)` 小正规方程；历史
  `O(m n)`，`m = max_dim ≤ 8`；适合大 dof 且 Newton 迭代偏多的强非线性问题。

## 4. 校验、错误码与回滚

- `validate_fields`（新算法字段）与 `validate_nonlinear_algorithm`（拒绝 `Linear` + 字段校验）：
  - `tol`：非有限 → `nonFinite`（消息 `convergence tol = …`）；`≤ 0` → `badArgs`（`convergence tol must be > 0, got …`）。
  - `max_iter == 0` → `badArgs`（`max_iter must be >= 1`）。
  - `NewtonLineSearch.eta` / `min_alpha`：非有限 → `nonFinite`；`∉ (0,1)` → `badArgs`（`eta must be in (0, 1), got …` / `min_alpha must be in (0, 1), got …`）。
  - `KrylovNewton.max_dim`：`< 1` 或 `> 8` → `badArgs`（`max_dim must be in 1..=8, got …`）。
- JS 构造器做同样的校验（消息含类名，如 `KrylovNewton: maxDim must be an integer in 1..=8, got 9`；
  `nonFinite` 为 `KrylovNewton: maxDim = NaN` 等）。
- 需要迭代的积分器拒绝 `Linear`：`DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` + `Linear` →
  `badArgs`（消息列出 6 种非线性算法；JS `analysis` 构造期即报，Rust `run(0)`/`run(1)` 同样报）。
- `run(0)`：合法参数下为空操作；非法参数/组合/算法仍报错（`Session::run_with` 循环前校验）。
- 失败回滚：`max_iter` 内未收敛、`solve` 奇异、非有限 → 外层 `run_*_step` 统一
  `revert_to_last_commit()`；`max_iter=1` 测试用 `toJSON()` 逐位对比确认回滚后模型与失败前完全相同，
  随后换更大 `maxIter` 重试成功。
- 线搜索失败：`NewtonLineSearch` 所有试算均失败时返回最后错误（或 `nonFinite`）；由于外层回滚，不留下
  半更新 trial。`Broyden` / `BFGS` 失效时先用当前切线重置 `H` 并重试一次；仍失败则按迭代上限/错误处理。
- 不支持的组合：`ArcLength` / `DisplacementControl` + `rigidDiaphragm` 仍 `unimplemented`（与新算法无关，
  保持既有行为）；`analysis("transient")` + 新算法 → `unimplemented`。

## 5. 测试场景与实测数字

### 5.1 迭代数对比（Rust `m7_algorithms.rs --nocapture` / JS 同断言）

| 模型 / 积分器 | NewtonRaphson | NewtonLineSearch | Broyden | BFGS | KrylovNewton |
|---|---|---|---|---|---|
| Concrete01 1-DOF 软化，LoadControl 0.5×8 | `[4,4,4,4,4,4,4,4]` | `[4,4,4,4,4,4,4,4]` | `[4,4,4,5,5,5,5,5]` | `[4,4,4,5,5,5,5,5]` | `[4,4,4,4,4,4,4,4]` |
| Concrete01 2-DOF 链，LoadControl 0.25×8 | `[4,4,4,4,4,4,4,4]` | `[4,4,4,4,4,4,4,4]` | `[5,5,5,5,5,5,5,5]` | `[5,5,5,5,5,5,5,5]` | `[4,4,4,4,4,4,4,4]` |
| Steel01 杆，LoadControl 1.0×5 | `[2,2,3,2,2]` | `[2,2,3,2,2]` | `[2,2,3,2,2]` | `[2,2,3,2,2]` | `[2,2,3,2,2]` |
| BoucWen n=10，单步 P=970 | `[10]` | `[10]` | `[13]` | `[13]` | **`[9]`** |
| Concrete01 2-DOF 链，DisplacementControl（node3 ux −0.003×8） | `[3×8]` | `[3×8]` | `[4,4,4,4,4,4,5,5]` | `[9,9,9,9,10,10,10,11]` | `[3×8]` |
| Concrete01 1-DOF，ArcLength Δs=0.003×15 | `[1×15]` | `[1×15]` | `[1×15]` | `[1×15]` | `[1×15]` |
| 刚性隔板壳墙，LoadControl 2 步 | `[2,1]` | `[2,1]` | `[2,1]` | `[2,1]` | `[2,1]` |
| MinUnbalDispNorm Concrete01（dλ1=0.5，1 步） | `[4]` | `[4]` | `[4]` | `[4]` | `[4]` |
| Steel01 杆，DisplacementControl 0.2×4 | `[1,1,1,1]` | `[1,1,1,1]` | `[1,1,1,1]` | `[1,1,1,1]` | `[1,1,1,1]` |

### 5.2 与 NewtonRaphson 的结果差（最终位移/反力/轴力，最大绝对差）

- Concrete01 1-DOF LC：NLS/Krylov `0.000e0`；Broyden/BFGS `4.996e-16`（`u_end=-5.857864376269e-3`，`N_end=-4.0`）。
- Concrete01 2-DOF 链 LC：NLS/Krylov `0.000e0`；Broyden `2.819e-14`；BFGS `7.685e-15`。
- Steel01 LC/DC：均 ≤`1e-15`（断言 ≤1e-8；`u_end=3.1`、`N_end=25`、DC `t=2.7`）。
- BoucWen n=10：`u=3.694170330767e0`、`N=970.0`；NLS `0`、Broyden/BFGS `1.07e-14`、Krylov `2.66e-15`。
- Concrete01 链 DC：`t=5.120000000035e0`（Newton/NLS/Krylov）、`5.120000000000e0`（Broyden/BFGS，`max|Δt|=3.546e-11`）；
  `u2=-1.600000000003e-2`、`u3=-2.400000000000e-2`，`max|Δu2| ≤ 2.771e-14`，反力差 ≤1e-8。
- ArcLength 15 步：`t_end=7.027777777778`、`u_end=-4.5e-2`；`max|Δt|=8.882e-16`、`max|Δu|=6.939e-18`、
  `max|‖Δu‖−Δs|=2.602e-18`。
- 刚性隔板壳墙：`ux8=2.752178319081e-2`；NLS/Broyden/BFGS `max|Δu|=4.441e-16`、Krylov `0`。
- MinUnbal：`t=0.5`、`u=-6.350832689629e-4`（NLS/Krylov），Broyden/BFGS `-6.350832689627e-4`（差 ≤`2e-15`）。

### 5.3 `KrylovNewton` 加速（真实优势）

- BoucWen n=10 单步 P=970（大应变）：Newton 10 次、KrylovNewton **9** 次（`maxDim=4`），
  `max|Δu|=2.66e-15`；`maxIter=9` 时 **NewtonRaphson 失败**（`convergence`，`test=NormDispIncr`，回滚
  `time=0`、`u=0`），**KrylovNewton 成功**（9 次，位移与参考差 ≤1e-8）。JS 测试与示例均验证。

### 5.4 `NewtonLineSearch` 实测与如实说明

- 在 Concrete01 1-DOF / 2-DOF 链 / Steel01 / BoucWen n=10 / 纤维推覆柱 / 并行复合杆 / 隔板壳墙 等
  模型上，NLS 通常与 Newton 迭代数相同或更多；**未找到「Newton 在 `maxIter` 内失败而 NLS 成功」的
  稳定场景**（已扫描 Concrete01 近峰值 t=7.9–7.9999、Steel01 多组、BoucWen n=10/2、多步 LC、纤维推覆
  步长 5–200、并行复合杆多组荷载；扫描脚本在 scratch，未入仓库）。
- 已实测的 NLS 行为：
  - Concrete01 近峰值 `t=7.9999`：Newton 12 次、NLS 12 次，`u=-1.992928932188e-2` 差 `0`；
    柔性复合杆 `load=12`：均 5 次、`u=-3.45` 差 `0`（非单调 GLL 回溯保护生效，未发散）。
  - 深度软分支（DC 预压 8 步后 LoadControl 步长 0.5、`maxIter=30`）：两者均失败，但 NLS 最终残差
    `1.285856e-6`，Newton `1.421219e-2`（NLS 更接近收敛；`norms` 记录失败时范数）。
  - **NLS 也可能在过大步长上先失败**：纤维推覆柱 `step=50, maxIter=15`（NLS 残差 `3.264584e-3`）、
    `step=60, maxIter=30`（`1.345000e-1`）；并行复合杆 `sa=1, load=20, maxIter=50`（`3.628250e-2`）、
    `sa=0.2, load=12, maxIter=15`（`1.346462e-2`）——这些场景 Newton 在相同 `maxIter` 内成功。原因：
    GLL 非单调参考允许残差短期上升，步长过大时线搜索可能沿非下降路径消耗迭代预算；实际使用建议
    配合较小荷载步或适当增大 `maxIter`。
  - 以上说明：NLS 不是 Newton 的普遍替代；本实现遵循文献 Armijo/GLL 回溯，不保证迭代数 ≤ Newton。

### 5.5 `max_iter=1` 回滚与续跑

- 对四种新算法（Concrete01 1-DOF LC，step 0.5，`maxIter=1`）：`run(1)` 均报
  `FeaError::Convergence { iter: 1, norm: 6.250e-4, test: "<算法名>" }`；失败后 `toJSON()` 与失败前逐位
  相同（`time=0`、`u=0`、材料 committed/trial 恢复）；换 `maxIter=30` 重试 1 步成功（`iterations=[4]`，
  `time=0.5`，`u` 与连续参考差 ≤1e-8）。JS 也测试 `maxIter=1` 的 `convergence` 与 `time=0`/`disp=0`。

### 5.6 参数校验 / `run(0)` / 错误码

- Rust `m7_algorithms.rs::parameter_validation_and_run_zero` 覆盖：
  - `NewtonLineSearch` `tol=0/-1/NaN/Inf`、`max_iter=0`、`eta=0/1/-0.1/NaN/Inf`、`min_alpha=0/1/-0.1/NaN/Inf`；
  - `Broyden` / `BFGS` `tol=0/-1/NaN/Inf`、`max_iter=0`；`KrylovNewton` `max_dim=0/9`、`tol=0/NaN`、`max_iter=0`；
  - `run(0)` 对上述非法值仍报对应 `badArgs`/`nonFinite`；合法 `run(0)` 为空操作（`steps=0`，状态不变）；
  - 直接调用 `feajs_analysis::run_newton_step` 同样拒绝（校验共用）。
- JS `m7_algorithms.test.ts` 覆盖构造器默认值/自定义/未知键忽略、各非法值（含 `maxDim=9/0/1.5/NaN`）、
  裸对象 `{kind:"..."}` → `unimplemented`、未知 kind → `badArgs`、`ArcLength`/`MinUnbalDispNorm` + `Linear` →
  `badArgs`、`transient` + 新算法 → `unimplemented`、`run(0)` no-op、transient 默认 `Linear` 仍正常。
- 既有 `run(0)` 测试（`m7_integrators.rs` / `m7_integrators.test.ts`）未改并全部通过。

### 5.7 刚性隔板与 `MinUnbalDispNorm`

- 刚性隔板壳墙（`ShellMITC4` + `rigidDiaphragm direction=2`，2 个 Constant 步）：四种新算法
  `iterations=[2,1]`，`ux8=2.752178319081e-2`，与 Newton 差 ≤`4.441e-16`（Krylov `0`）。
- `MinUnbalDispNorm` + 四种新算法：首步 `dlambda1=0.5` → `iterations=[4]`、`t=0.5`，与 Newton 同解
  （差 ≤`2e-15`）；说明 `run_min_unbal_step` 经 `run_newton_step` 自动分派新算法。

### 5.8 既有测试与全量复验（2026-12-21 实测）

- `cargo fmt --all -- --check` ✓
- `cargo clippy --workspace --all-targets -- -D warnings` ✓
- `cargo test --workspace`：**428 passed / 0 failed / 2 ignored**（416 基线 + 12 `m7_algorithms.rs`）
- `pnpm --filter fea.js build:release` ✓：wasm raw **1,439,121 B** / Node zlib gzip-9 **499,136 B**
  （较 416 基线 1,380,581 / 479,837：+58,540 / +19,299 B；≤1,572,864 / ≤512,000 ✓）
- `pnpm test`：**33 files / 222 tests passed**（32·215 基线 + `m7_algorithms.test.ts` 7）
- `node examples/*.js`：**31/31**（新增 `advanced_algorithms.js`；旧 30 个未改）
- `pnpm --filter feajs-web check:budget` ✓（raw 1,439,121 ≤1,572,864；gzip 499,136 ≤512,000）
- `pnpm --filter feajs-web build` ✓（wasm 1,439.12 kB / gzip 504.44 kB；主 JS 3,393.27 kB / gzip 869.67 kB；
  worker 95.04 kB；CSS 106.55 kB / gzip 17.86 kB）
- `pnpm --filter feajs-web test:e2e` **11 passed / 0 failed**（3.0 min，默认 msedge + SwiftShader；未改 demo）
- `pnpm docs:build` ✓（vitepress v1.6.4，12.04 s）；`grep -rn "codex\|审查\|M[0-9]-" site --include=*.md` 空（exit 1）
- goldens：**23** 未改；`docs/reviews/` 未改；未 `git add/commit/push/reset`。

## 6. 偏差与限制（如实列出）

1. **仅静力**：四种新算法不接入时程；`analysis("transient", { algorithm: 新算法 })` → `unimplemented`；
   `d.ts` transient 重载仍只列 3 种既有算法（static 重载 7 种）。
2. **未做 OpenSees 逐迭代/数值对拍**：clean-room 按文献实现；不声称与 OpenSees 同名算法迭代数或
   中间路径一致（算法参数细节/历史深度/线搜索准则可能不同）。
3. **`NewtonLineSearch` 非单调 GLL 参考窗口固定 10**、Armijo 常数 `1e-4`、回溯因子 `eta`（默认 0.5）、
   最小步长 `min_alpha`（默认 1e-4）；无「接受任意下降」模式、无基于能量的线搜索；极端过冲场景可能
   比 Newton 消耗更多迭代（§5.4 已列实测反例）。
4. **`Broyden` / `BFGS`**：每步开始稠密求逆 `H₀ = J(x₀)⁻¹`（`O(n³)`，`O(n²)` 内存）→ 面向中小模型；
   带固定回溯与失效时 Newton 重置（可能使极端场景迭代数高于纯 Newton）；更新使用不假设对称的通用
   公式以支持增广系统。`BFGS` 的 `yᵀs ≤ 0` 或近零跳过更新；`Broyden` 的 `sᵀHy` 近零跳过更新。
5. **`KrylovNewton`**：采用 Anderson(m) type-II 加速（非 OpenSees 的 Krylov 子空间最小残差形式），
   `max_dim` 上限 8（默认 4）；Tikhonov 岭 `1e-12·tr/m`；AA 与纯 Newton 候选按残差范数择优；未提供
   `Accelerator` 独立对象（`docs/02` 优先级 7 的 `+ Accelerator` 仍留 backlog）。
6. **JS 类未知键忽略**：与既有 `parse_algo_opts` 一致（不报错）；d.ts 只列已知键；这是既有风格，不是
   本批新约定。
7. **快照**：算法参数属分析配置，不入 M6.5 JSON/二进制快照（恢复后重新 `analysis(...)`）；`eigen` /
   积分器状态不受本批影响。
8. **`NewtonRaphson` / `ModifiedNewton` / `Linear` 不变**：分派仅在 `matches!` 之外走新路径；既有测试
   与 golden 全过（见 §5.8）。

## 7. 验证命令（可复现）

```bash
export PATH="$HOME/.cargo/bin:$PATH"
cd /d/OpenSeesRust

cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo test -p feajs-api --test m7_algorithms -- --nocapture --test-threads=1
env -u NODE_OPTIONS pnpm --filter fea.js build:release
env -u NODE_OPTIONS pnpm test
node examples/advanced_algorithms.js
for f in examples/*.js; do node "$f" || exit 1; done
env -u NODE_OPTIONS pnpm --filter feajs-web check:budget
env -u NODE_OPTIONS pnpm --filter feajs-web build
env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e
env -u NODE_OPTIONS pnpm docs:build
grep -rn "codex\|审查\|M[0-9]-" site --include=*.md   # 应为空
```

## 8. 参考文献（clean-room）

- J. E. Dennis, Jr. & R. B. Schnabel, *Numerical Methods for Unconstrained Optimization and Nonlinear
  Equations*, Prentice-Hall, 1983（Broyden 逆更新、拟 Newton 收敛性）。
- J. Nocedal & S. J. Wright, *Numerical Optimization*, 2nd ed., Springer, 2006（BFGS 逆 Hessian 更新、
  Armijo/Wolfe 线搜索、非单调线搜索背景）。
- C. T. Kelley, *Iterative Methods for Linear and Nonlinear Equations*, SIAM, 1995（非线性迭代与回溯）。
- L. Grippo, F. Lampariello & S. Lucidi, "A Nonmonotone Line Search Technique for Newton's Method",
  *SIAM J. Numer. Anal.* 23(4), 1986（GLL 非单调线搜索参考）。
- D. G. Anderson, "Iterative Procedures for Nonlinear Integral Equations", *J. ACM* 12(4), 1965；
  H. F. Walker & P. Ni, "Anderson Acceleration for Fixed-Point Iterations", *SIAM J. Numer. Anal.*
  49(4), 2011（AA(m) type-II 与混合策略）。
- M. A. Crisfield, "A Fast Incremental/Iterative Solution Procedure That Handles Snap-Through",
  *Computers & Structures* 13, 1981（`ArcLength` 背景，M7-01 既有）。
