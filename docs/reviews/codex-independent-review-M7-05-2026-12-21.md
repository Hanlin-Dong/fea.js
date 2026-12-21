# M7-05（GeneralizedAlpha / ExplicitDifference）独立 codex 审查报告（2026-12-21）

- 审查对象：M7-05（`docs/02` §M7 优先级 5）：`GeneralizedAlpha`（Chung–Hulbert）与 `ExplicitDifference`（中心差分显式）时程积分器，基线 `3e1ee52`（`706ddf1` → `3e1ee52`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=3e1ee52 dirty=0` · `POST HEAD=3e1ee52 dirty=0` · `CODEX_EXIT=0`
- prompt / 输出 / 终段存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_05_{prompt.md,out.txt,meta.txt}`、`M7_05_review_final.md`
- 审查范围：`crates/feajs-analysis/src/{transient.rs,lib.rs}` · `crates/feajs-api/src/{session.rs,lib.rs}` · `crates/feajs-api/tests/m7_transient.rs` · `crates/feajs-wasm/src/{classes.rs,lib.rs}` · `packages/fea.js` facade/d.ts/dist · `tests/js/m7_transient.test.ts` · `examples/transient_integrators.js` · 文档（`docs/specs/M7-05-transient-integrators.md`、`docs/MILESTONE-M7.md`、`docs/00` §3o、README、guide/site 等）。

## 审查结论（codex 原文）

**无 Blocker；核心数值实现、既有回归、快照/回滚、`run(1)` 一致性与 wasm 预算检查均通过，但存在 3 项 Major，建议修订后再验收。** `PRE HEAD=3e1ee52 dirty=0`；`POST HEAD=3e1ee52 dirty=0`。

### Major（3）

1. **JS `analysis("transient")` 对裸对象和未知键的处理不符合文档契约**：`classes.rs:642-665` 中 `GeneralizedAlpha` 非注册实例会走 `parse_generalized_alpha_js`，`ExplicitDifference` 完全忽略对象内容；`classes.rs:3153-3161` 只读 5 个已知键，未调用 `check_opts_keys`（`:1995-2014`）。实测 `{kind:"GeneralizedAlpha", rhoInf:0.8}`、`{kind:"GeneralizedAlpha", foo:123}`、`{kind:"ExplicitDifference", alphaM:0.1}` 均被接受并静默忽略多余键，而 `new GeneralizedAlpha({foo:1})` / `new ExplicitDifference({foo:1})` 正确报 `badArgs`；与 spec `:62`、guide 不符。
2. **`GeneralizedAlpha` 首步自动求 `a_0` 时零质量自由 dof 直接奇异**：`transient.rs:1717-1767` 在 `t_old==0` 时对全部自由 dof 解 `M a_0 = P_0 − C v_0 − f_int(u_0)`。实测 2 节点梁（节点 1 全固，节点 2 仅 `ux/uy` 质量、`rz=0`，单元无质量）：`Newmark` 首步成功，`GeneralizedAlpha({rhoInf:0.8})` 首步 `singular system at stage: solve`；先设 `time=0.01` 后首步成功。spec `:117` 未说明需所有自由 dof 质量矩阵可逆/正定。建议对无质量自由 dof 受控处理（仅对质量 dof 求 `a_0`、静态凝聚或明确提示），至少补测试。
3. **`ExplicitDifference` 用精确 `v != 0.0` 判定非对角质量，旋转集中质量梁被舍入误拒**：`transient.rs:720-725` 逐三元组精确比较，`static_analysis.rs:224-264` 直接逐单元 push 未先合并同位置项。实测 `ElasticBeamColumn2D consistent:false rho:0.1` 节点质量 `{ux:.5, uy:.5, rz:.01}`：倾角 0、π/4 通过，倾角 0.3 报 `badArgs`（`M[0,1] = -2.168404344971009e-19`）、1.2 报 `+2.168404344971009e-19`。该矩阵数学上是对角/集中质量。建议先合并同位置三元组再按相对/绝对容差（如 `1e-12 * max(diag)`）判定。

### Minor（7）

- **m1 `rhoInf=0.5` 谱半径表错误**：spec `:133`、MILESTONE `:104` 写 `Ω=1 → 0.9102589898`、`Ω=10 → 0.5239142051`；独立 3×3 放大矩阵复算为 `Ω=1 → 0.9893127860`、`Ω=10 → 0.6825284215`，完整序列 `0.5/1/2/5/10 → 0.9990113987 / 0.9893127860 / 0.9371323065 / 0.7864275521 / 0.6825284215`；请统一修正两处。
- **m2 稳定性反例 `rho_max` 数字不一致**：spec `:97`、MILESTONE `:103,:288` 写 `α_m=-0.7347, α_f=0.4367, γ=0.5293, β=1.6714` 实测 `ρ_max=1.152`；独立复算 `Ω=1 → 1.0654761618`，扫描最大约 `1.0767063765`（`Ω≈0.85`）。仍是不稳定反例，但数值不可复现；替换为可复现数值并注明扫描范围/Ω。
- **m3 非线性 `rhoInf=1` 等价表述不严谨**：spec `:122` 称非线性情形加权残差在 `R_n=0` 时形式上也退化；实现是在加权位移 `u_{n+1−α_f}` 处装配 `f_int(u_w)`，非线性时 `f_int((1−α_f)u_{n+1}+α_f u_n) ≠ 加权 f_int`；实测 Steel01 与 Newmark 最大差 `1.707100244e-4 (u) / 2.224094525e-4 (v)`。应明确「仅线性问题或初始平衡一致时等价；非线性不等价」。
- **m4 `ExplicitDifference` 稳定性边界表述不准确**：spec `:174` 写 `dt ≥ 2/ω_max` 指数发散；无阻尼 `ω·dt=2` 时特征根 ±i（`v_0=0` 有界交替、`v_0≠0` 有界线性漂移）；指数发散发生在 `ω·dt > 2`。应改为 `dt > 2/ω_max` 发散、`dt = 2/ω_max` 中性稳定边界。
- **m5 `rigidDiaphragm` 下 `run(0)` 行为在积分器间不一致**：`session.rs:1476-1481` 对 Explicit `run(0)` 调用 `TransientContext::new`，遇隔板 `unimplemented`（`transient.rs:480-486`）；Newmark/GA `run(0)` 在隔板检查前直接返回 `ok, steps=0`。实测有隔板时 Newmark/GA 成功、Explicit 失败；建议统一策略并补测试。
- **m6 测试覆盖缺口**：`m7_transient.rs` / `m7_transient.test.ts` 缺：非默认 `alphaM/alphaF` 独立动力学参考（scratch 差 `3.979e-13`）、GA 在 `Path`/`Trig` 折点/边界加权外载、`run(1)` 循环 vs `run(n)`、`dt` 变化、`time=0` 重开、合法裸对象/未知键、旋转集中质量舍入、GA 零质量转动梁首步、隔板 `run(0)` 一致性、`rhoInf=0.5` 时域耗散/谱半径、`rhoInf=0.8/0` 干净二阶收敛、Explicit `alphaM≠0` 特征多项式/大 dt、非线性 Explicit 提交/回滚。
- **m7 wasm gzip 预算风险已记录但缺可执行削减计划**：`check:budget` 通过，raw `1,454,362 B`、gzip `504,833 B`、上限 `512,000 B`，余量仅 `7,167 B`（约 1.4%）；已记录风险但仅写「后续优先裁剪并复测」。建议 CI 软阈值（如 gzip `≤500,000 B`）、明确优先削减的 wasm 导出/类清单与每次 PR 预算检查。

### Nit（2）

- **状态文档残留旧句**：`docs/MILESTONE-M7.md:259` 仍写「本批只交付优先级 1–2」；`docs/00:4,:12` 短状态头未列「优先级 5」；`README.md:140`、`docs/02:748`、`MILESTONE-M7:288`、`docs/00:573` 仍标「未独立审查（待父代理验收）」。
- **`GeneralizedAlpha::validate()` 未交叉校验 `rho_inf`**：`transient.rs:257-313` 只查范围，不校验 `rho_inf` 与 `(1+alpha_m)/(2−alpha_m)` 一致；手工构造 Rust 结构体可不一致（`rho_inf` 不参与动力学仅影响 getter）。建议交叉校验或说明，并澄清仅给 `gamma/beta` 时 `rhoInf=1` 默认。

## 独立验证（codex 实测）

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **448 passed / 0 failed / 2 ignored**（432 既有 + `m7_transient.rs` 16）；`m7_transient --nocapture` **16 passed**：GA `rhoInf=1` vs `Newmark` 差 `2.842171e-14`；`rhoInf=0, Ω=2` 每步包络衰减 `0.70622447` vs 理论 `0.70710678`；Explicit 离散解析 `|Δu|=1.310e-14`；超临界 `dt=0.3` 8 步 `|u|=2.435424e6`、400 步触发 `nonFinite`；GA/Explicit 快照续算差 `0`。
- `pnpm test` **34 files / 234 tests**；examples **32/32**；`transient_integrators.js` **16/16 checks**；`check:budget` ✓ raw **1,454,362 B** / gzip **504,833 B**（余 7,167 B）。
- 独立 scratch：GA 参数映射 `rhoInf=1 → (0.5,0.5,0.5,0.25)`、`rhoInf=0 → (-1,0,1.5,1)`、`rhoInf=0.5 → (0,1/3,5/6,4/9)`、`rhoInf=0.8 → (1/3,4/9,11/18,25/81)`；完整 3×3 谱半径 `rhoInf=0`：`0.9842429788/0.9065633333/0.7071067812/0.3989892810/0.2425356250`（Ω=0.5/1/2/5/10）；`rhoInf=0.5`：`0.9990113987/0.9893127860/0.9371323065/0.7864275521/0.6825284215`；`rhoInf=0.8`：`0.9999601108/0.9994746140/0.9952858630/0.9679093850/0.9297917672`；`rhoInf=1` 恒 1；显式 `alphaM=-0.5, alphaF=0.25` 与独立递推 20 步最大差 `3.979039320256561e-13`；GA `rhoInf=1` 与线性 Newmark 差 `max|Δu|=4.822531e-16`、`max|Δv|=5.995204e-15`；Steel01 非线性差 `1.707100244e-4 / 2.224094525e-4`。
- 只读检查：`site` 内部词 grep 0；`git diff 706ddf1..3e1ee52 --stat` 21 files，+4163/−52；无新依赖；golden 23 未改；`docs/reviews/` 未改；既有 Newmark/HHT/TRBDF2 路径静态 diff 未见改动且测试通过。
- 未验证（只读）：未重跑构建/E2E/docs:build/wasm target/oracle/gen；未做 OpenSees 黑盒对拍；未构造旧版本快照兼容性回归。

## 处理与修订记录（2026-12-21）

**处理：3 Major + 7 Minor + 2 Nit 全部修订。**

1. **Major 1（JS 裸对象/未知键）**：`analysis("transient")` 的 `integrator` 严格要求为注册类实例（`new GeneralizedAlpha(...)` / `new ExplicitDifference()`）；裸对象 `{kind:"GeneralizedAlpha",...}` 与未知键（`foo` 等）均 `badArgs`（不静默忽略）；构造器未知键/W 白名单校验保持；补 JS 测试（裸对象拒绝、未知键拒绝、合法实例通过）并同步 spec/guide。
2. **Major 2（GA 零质量自由 dof 首步）**：首步 `a_0` 求解改为仅在有质量自由 dof 子空间进行（零质量 dof `a_0=0`，缩减系统仍奇异 → 清晰错误），或等价受控处理；文档写清语义与条件；补 2 节点梁（节点 2 `ux/uy` 质量 0.5、`rz=0`，无单元质量）`GeneralizedAlpha({rhoInf:0.8})` 首步成功回归（与 Newmark/解析对比合理）。
3. **Major 3（Explicit 非对角质量容差）**：先合并同位置三元组（累加），再以相对容差（如 `|v| > 1e-12 * max_diag`）判定非对角；旋转集中质量梁倾角 0/π/4/0.3/1.2 通过回归，一致质量仍被拒；文档写清容差。
4. **Minor m1–m4**：修正 `rhoInf=0.5` 谱半径表（两处统一为独立复算值）；稳定性反例改为可复现 `Ω=1 → 1.0654761618`、扫描最大 `1.0767063765 @ Ω≈0.85`（注明范围）；非线性 `rhoInf=1` 等价表述限定为线性/一致平衡并写 Steel01 差 `1.7071e-4/2.2241e-4`；Explicit 稳定性边界改为 `dt > 2/ω_max` 发散、`dt = 2/ω_max` 中性稳定边界。
5. **Minor m5（隔板 `run(0)` 一致）**：统一三种瞬态积分器在 `rigidDiaphragm` 下的 `run(0)` 行为（统一检查隔板：有隔板 → `unimplemented`，或以既有测试为准统一），补测试与文档。
6. **Minor m6（测试补强）**：新增非默认 `alpha_m/alpha_f` 独立参考、GA `Path/Trig` 折点加权外载、`run(1)` 循环 vs `run(n)`、`dt` 变化、`time=0` 重开、裸对象/未知键、旋转集中质量、GA 零质量转动梁、隔板 `run(0)`、`rhoInf=0.5` 耗散/谱半径、`rhoInf=0.8/0` 二阶收敛、Explicit `alphaM≠0`/大 dt、非线性 Explicit commit/rollback 测试。
7. **Minor m7（gzip 预算）**：尝试削减 wasm 体积（移除裸对象解析冗余、精简字符串等）；若可行目标 gzip ≤500,000 B；否则 `check-budget.mjs` 增加软阈值告警（不改变硬门限 512,000）并写明削减清单；文档记录实测余量。
8. **Nit**：`GeneralizedAlpha::validate()` 交叉校验 `rho_inf == (1+alpha_m)/(2−alpha_m)`（不一致 `badArgs`；文档澄清仅给 `gamma/beta` 时默认 `rhoInf=1`）；文档状态回填 `3e1ee52` + 审查结论 + 修订记录 + 新计数/体积，修正过期句与「未独立审查」占位。

### 修订后复验（父代理实测，2026-12-21）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **458 passed / 0 failed / 2 ignored** · `pnpm test` **34 files / 239 tests** · examples **32/32** · `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 为缓解 wasm 预算风险，`[profile.release] opt-level` 由 `3` 改为 `"z"`（保留 `lto=true`/`codegen-units=1`/`strip`），宿主 release wasm raw **1,286,853 B** / gzip-9 **443,051 B**（修前 1,454,362 / 504,833 B；预算 1,572,864 / 512,000 B；`check-budget.mjs` 增 gzip ≥508,000 软阈值告警，硬门限不变）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**（2.5 min）。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-05-2026-12-21.md`；审查修订提交 `488092e`（`M7-05 审查修订`，紧随 `3e1ee52`）。
