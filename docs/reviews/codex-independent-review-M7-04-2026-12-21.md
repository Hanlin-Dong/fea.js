# M7-04（NewtonLineSearch / Broyden / BFGS / KrylovNewton）独立 codex 审查报告（2026-12-21）

- 审查对象：M7-04（`docs/02` §M7 优先级 7 收敛算法部分）：`NewtonLineSearch`、`Broyden`、`BFGS`、`KrylovNewton`，基线 `0a081de`（`d369efc` → `0a081de`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=0a081de dirty=0` · `POST HEAD=0a081de dirty=0` · `CODEX_EXIT=0`
- prompt / 输出 / 终段存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_04_{prompt.md,out.txt,meta.txt}`、`M7_04_review_final.md`
- 审查范围：`crates/feajs-analysis/src/{algorithms.rs,static_analysis.rs,transient.rs,lib.rs}` · `crates/feajs-api/src/session.rs` · `crates/feajs-api/tests/m7_algorithms.rs` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js` facade/d.ts/dist · `tests/js/m7_algorithms.test.ts` · `examples/advanced_algorithms.js` · 文档（`docs/specs/M7-04-solvers.md`、`docs/MILESTONE-M7.md`、`docs/00` §3n、README、guide/site）。

## 审查结论（codex 原文）

**不通过：1 Blocker / 1 Major / 5 Minor / 2 Nit。** 核心公式、参数校验、回滚与旧路径兼容性总体通过，但 `ArcLength` 与四种新算法在 ≥2 自由度时只检查物理残差、不校验二次弧长约束，会在 `ok:true` 时系统性违反 `‖Δu‖=Δs`，且现有 1-DOF 测试无法发现。`PRE HEAD=0a081de dirty=0`；`POST HEAD=0a081de dirty=0`。

### Blocker（1）

- **B1 — `ArcLength` + 四种新算法可静默违反弧长约束**：`static_analysis.rs:1997` 构造约束残差，但 `:2020` 的 `conv_norm` 截取 `r[..nfree]` 只检查物理残差 `P−f_int`；`algorithms.rs:551/:645/:761` 的 `Conv::Resid` 只按调用方范数判停；`:2047` 直接提交，未校验/投影回二次约束。1-DOF 时切线方向 `Δuᵀδu=0 ⇒ δu=0`，现有测试看不到。
  - 复现：2-DOF `Steel01` 桁架链（节点 0/10/20，A1=2、A2=1，Fy=10、E=1000、b=0.05，P=(-1,-0.5)），`ArcLength step=0.5`：Krylov `ok it=4 resid=5.05e-14 ‖Δu‖=1.660088`（Δs=0.5，误差 1.16）；NLS 误差 `8.24e-3`；Broyden `3.23e-3`；BFGS 第 4 步 `7.39e-3`。`step=0.1` 时 Newton 最大约束误差 `9.71e-17`，四新算法均 `1.24e-3`；2-DOF `Concrete01` 链 `step=0.01`：Newton `6.94e-18`，四新算法 `6.65e-7`。
  - 建议：在 `run_arc_length_step_algorithm` 每次候选步后显式恢复二次约束（选根/投影），要求物理残差与归一化约束误差同时收敛；线搜索使用量纲一致组合判据；否则不得 commit。

### Major（1）

- **M1 — `ArcLength` 回归门禁与文档契约未覆盖多 DOF 约束**：`m7_algorithms.rs:653` 只测 1-DOF `Concrete01`、`:701` 断言 `max_con < 1e-9`；JS `m7_algorithms.test.ts:360/:386` 同样只测 1-DOF；428 Rust / 222 JS 全绿仍放过 B1。文档 `M7-04-solvers.md:202`、`docs/guide/api-analysis.md:473`、`site/guide/analysis.md:181` 写「仍为位移范数约束 ‖Δu‖₂=Δs」与多 DOF 实测不符；`static_analysis.rs:1822` 注释也声称「约束残差随牛顿步同步收敛」。建议补 2-DOF `Steel01`/`Concrete01` 链 `ArcLength` 多步回归（Δs=0.1/0.5、四算法、逐步断言、回滚），撤回不成立文档保证。

### Minor（5）

- **m1 绝对步长判据假收敛未在 M7-04 spec 明示/测试**：`algorithms.rs:591/:706/:826` 仅在 `‖αΔu‖₂ < tol` 时成功；`Steel01`（A=1、Fy=1、E=1e12、b=0.05、P=2、tol=1e-10）实测 Newton 与四新算法 `ok it=1 norm=2.00e-12 u=2.00e-12` 但外部残差 `‖f_int−P‖=0.95`。属既有 `NormDispIncr` 绝对尺度风险，但 spec `:26` 未给尺度/假收敛说明、无测试。建议 spec 明确按模型位移尺度设 tol 并加高刚度/残差断言回归，或提供可选残差判据。
- **m2 `eta:null` 等静默取默认值与 spec 不一致**：spec `:87` 写 `eta: null` → `badArgs`，但 `crates/feajs-wasm/src/convert.rs:20` 将 `null` 与 `undefined` 都映射 `None`，`classes.rs:4747` 走默认；实测 `{eta:null}/{minAlpha:null}/{tol:null}/{maxIter:null}/{maxDim:null}` 全正常默认，`{eta:"x"}` 才 `badArgs`。建议二选一并写测试/文档。
- **m3 「未找到 Newton 失败而 NLS 成功」与实测反例冲突**：spec `:273`、guide `:492`、MILESTONE `:242` 作为行为说明；多 DOF `Steel01` 网格反例：3×2 网格 `load=20、step=1、maxIter=100/500` Newton 均失败（`NormDispIncr`, norm `8.781189e-1`），NLS `[2,5,5,3,2]`、Broyden/BFGS/Krylov 均成功，末态互差 `≤3.55e-15`；4×3 网格 Newton 亦失败。建议限定结论范围、补反例测试与数字，避免局部扫描写成普遍结论。
- **m4 文档仍把 `0a081de` 写成「工作树未提交/占位」**：README `:3,:132`、MILESTONE-M7 `:5`、docs/00 `:4,:571`、spec `:328` 等；建议回填哈希并清理占位。
- **m5 `r.norms` 文档表未覆盖 M7-04 新算法 `‖αΔu‖` 语义**：`docs/guide/api-analysis.md:98` `testNorms()` 表只写 LoadControl/MinUnbal+Newton 为 `‖Δu‖`；`site/guide/analysis.md:175` 仍写 MinUnbal 的 `r.norms` 为最终 `‖Δu‖`；新算法实际记录最终 `‖αΔu‖`（隔板路径 `‖T αΔu_r‖`）。建议统一口径并列新算法。

### Nit（2）

- **n1 WASM gzip 余量风险未记录**：spec `:319,:323` 只写 `499,136 ≤ 512,000 ✓`，实际余量仅 **12,864 B / 12.56 KiB（2.5%）**；后续增 wasm 类/算法易越界，建议记录余量与监控/裁剪计划。
- **n2 内部注释仍称 ArcLength 只支持旧算法**：`session.rs:1710` 写「算法须 NewtonRaphson / ModifiedNewton」，实现已接受六种非线性算法（此次修订后应改为仅两种）。

## 独立验证（codex 实测）

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **428 passed / 0 failed / 2 ignored**；`cargo test -p feajs-api --test m7_algorithms -- --nocapture --test-threads=1` **12 passed**。
- `pnpm test` **33 files / 222 tests passed**；examples **31/31**；`node examples/advanced_algorithms.js` **13/13 checks**；`check:budget` ✓ raw **1,439,121 B** / gzip-9 **499,136 B**（余 raw 133,743 B、gzip 12,864 B）。
- M7-04 关键输出：Concrete01 1-DOF LC：NLS/Krylov `[4×8]`，Broyden/BFGS `[4,4,4,5,5,5,5,5]`；Concrete01 2-DOF LC：NLS/Krylov `[4×8]`、Broyden/BFGS `[5×8]`，最大差 `2.819e-14 / 7.685e-15`；Steel01 LC `[2,2,3,2,2]`；BoucWen n=10 P=970：Newton/NLS `10`、Broyden/BFGS `13`、Krylov `9`，`u=3.694170330767`；1-DOF ArcLength 五种均 `[1×15]`（`max|con|=2.602e-18`）；隔板墙五种均 `[2,1]`，最大差 `4.441e-16`；`max_iter=1` 回滚 `toJSON()` 逐位一致并续跑成功。
- 独立 scratch：30-DOF Steel01 链 5 步四新算法均成功、末态差 ≤3.41e-13；32 DOF 5×4 网格 BFGS 迭代 `[2,10,38,67,39]`、残差 3.03e-8，Broyden `[2,6,16,19,11]`；BoucWen `maxDim=1..4` 均 9 次、`maxDim=5..8` 均 8 次；多组失败回滚（LC/DC/Arc/MinUnbal/隔板）`toJSON`/time/位移/反力逐位不变。
- 只读检查：`site` 内部词 grep 0；`m7_algorithms_v2` 残留 0；golden 23 且 diff 0；`model_io.rs`、`docs/reviews/` 不在 diff；`transient.rs` 仅新增四新算法 → `unimplemented`，旧路径未改；`Linear`/`NewtonRaphson`/`ModifiedNewton` 既有分支与 golden 回归通过。
- 未验证（只读）：未重跑构建/E2E/docs:build/wasm target/oracle/gen；未做 OpenSees 逐迭代对拍（clean-room）；未插桩统计 `yᵀs≤0` 重置次数；未运行 `--ignored`；未做随机本构扫描穷尽 NaN/Inf。

## 处理与修订记录（2026-12-21）

**处理：1 Blocker + 1 Major + 5 Minor + 2 Nit 全部修订。**

1. **B1 + M1（ArcLength 约束）**：`ArcLength` 收紧为**仅支持 `NewtonRaphson` / `ModifiedNewton`**；对 `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` 在运行前（含 `run(0)`）返回明确 `badArgs`（消息「ArcLength supports only NewtonRaphson/ModifiedNewton」），不再静默提交违反 `‖Δu‖=Δs` 的步；移除/改写「ArcLength + 新算法」相关测试为拒绝测试；新增 2-DOF `Steel01`（A1=2,A2=1,Fy=10,E=1000,b=0.05,P=(-1,-0.5)，Δs=0.1/0.5）与 2-DOF `Concrete01` 链的 ArcLength + NewtonRaphson/ModifiedNewton 多步回归，逐步断言 `|‖Δu‖−Δs| ≤ 1e-12`、`Δt`、残差与回滚；文档（spec/guide/site/MILESTONE/spec `:202`、guide `:473`、site `:181`、`static_analysis.rs:1822` 注释）撤回不成立的保证并改为限制说明；`session.rs:1710` 注释同步（n2）。
2. **m1**：`docs/specs/M7-04-solvers.md:26` 明确 `‖αΔu‖₂<tol` 为绝对位移尺度判据（与既有 `NormDispIncr` 一致），高刚度/小位移模型需按尺度设 tol（`Steel01 E=1e12` 实测 `ok it=1` 但外部残差 0.95 的示例写入文档）；新增高刚度回归测试，断言现状并文档化；guide 同步说明。
3. **m2**：统一为「`null`/`undefined` 视同缺省 → 默认值」（与 `convert.rs` 及既有算法类一致），修订 spec `:87` 并补 JS 测试：`{eta:null}/{minAlpha:null}/{tol:null}/{maxIter:null}/{maxDim:null}` 取默认；字符串/非法数仍 `badArgs`。
4. **m3**：限定「未找到反例」的模型范围，并把多 DOF 反例（3×2 网格 `Steel01`、load=20、step=1、maxIter=100：Newton 失败 `norm=8.781189e-1`；NewtonLineSearch `[2,5,5,3,2]` 与 Broyden/BFGS/Krylov 成功、末态互差 ≤3.55e-15）写入 spec/guide/MILESTONE + 新增测试。
5. **m4**：文档状态回填 `0a081de` + 审查结论（不通过 1 Blocker/1 Major/5 Minor/2 Nit → 修订）+ 修订记录/新计数/体积/测试数，清理「工作树待父代理提交」占位。
6. **m5**：统一 `docs/guide/api-analysis.md:98` `testNorms()` 表与 `site/guide/analysis.md:175`：四种新算法记录最终 `‖αΔu‖₂`（隔板路径 `‖T αΔu_r‖₂`），`packages/fea.js/README.md` 同步。
7. **n1**：spec/README/`docs/00` 记录 gzip 余量风险（499,136/512,000，仅余 12,864 B ≈ 2.5%；后续新增 wasm 类需监控/裁剪）。

### 修订后复验（父代理实测，2026-12-21）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **432 passed / 0 failed / 2 ignored** · `pnpm test` **33 files / 225 tests** · examples **31/31** · `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,430,348 B** / gzip-9 **496,092 B**（预算 1,572,864 / 512,000 B；gzip 余量 15,908 B ≈ 3.1%，已记录风险）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**（2.6 min）。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-04-2026-12-21.md`；审查修订提交 `faad638`（`M7-04 审查修订`，紧随 `0a081de`）。
