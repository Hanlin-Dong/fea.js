# M7-15（Penalty 罚函数约束法）独立 codex 审查报告（2026-12-22）

- 审查对象：M7-15（`docs/02` §M7 优先级 8 第三批），基线 `6f01c64`（`81f290a` → `6f01c64`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=6f01c64 dirty=0` · `POST HEAD=6f01c64 dirty=0` · `CODEX_EXIT=0`
- 存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_15_{prompt.md,out.txt,meta.txt}`、`M7_15_review_final.md`
- 范围：`crates/feajs-analysis/src/penalty.rs` · `crates/feajs-core/src/{domain.rs,lib.rs}` · `crates/feajs-analysis/src/{static_analysis.rs,transient.rs,eigen.rs,modal_damping.rs}` · `crates/feajs-api/src/{session.rs,model_io.rs,lib.rs}` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js` facade/d.ts/dist（release，raw 1,429,479 B / Node zlib gzip-9 491,136 B）· `crates/feajs-api/tests/m7_penalty_constraints.rs` · `tests/js/m7_penalty_constraints.test.ts` · `examples/penalty_constraints.js` · `docs/specs/{M7-15-penalty-constraints.md,M7-09-…,M6-5-save-restore.md}` 等。

## 审查结论（codex 原文）

通过：未发现 Blocker 或 Major；核心罚函数公式、装配注入、静力求解路径、回滚、快照、预算均通过独立验证。发现 4 个 Minor、2 个 Nit，主要是 JS `opts` 对象校验、低层 Rust prescribed 入口一致性及文档数字/符号问题。`PRE HEAD=6f01c64 dirty=0`；`POST HEAD=6f01c64 dirty=0`。

### Minor（4）

1. **JS `opts` 仅拒绝 `null`/非对象/数组，未限制普通对象且读原型链**（`classes.rs:2655-2672,2718-2767`）：`Date`/`RegExp`/空类实例被当作 transformation；`Object.create({method:"penalty",alpha:1e6})` 被接受为 penalty；带自有 `method/alpha` 的类实例也被接受。建议校验 `Object.getPrototypeOf(opts) === Object.prototype || null` 并只读自有属性，补 `Date`/类实例/`RegExp`/原型链回归。
2. **低层 `run_static_step_prescribed` 与 `run_newton_step_inner` 拒绝条件不一致**（`static_analysis.rs:528-535` vs `:730-734`）：`run_static_step_inner` 仅以 `has_transform_constraints()` 判断是否拒绝非空 `prescribed`；纯 penalty 模型直接调低层 `run_static_step_prescribed` 不会被拒（Newton 路径用 `has_constraints()`）。Session/JS 层已互斥，普通路径不可达，故定 Minor；建议统一 `has_constraints()` 并补低层测试。
3. **文档数字混用**：`spec:147-148,160-162`、`MILESTONE-M7.md:372-374,544,631`、`docs/00:719`、`guide/examples.md:394` 中 `k=500` 与模型 `L=4,E=100,A=1`（`k=25`）不符；文档里的 2D `2.00e-7 / |g|=5.0e-7`、bar `1.31e-8`、beam 3D `9.44e-8` 实为示例输出，Rust 测试实测分别为 `4.628e-8 / 6.615e-8`、`8.055e-9`、`4.537e-8`；建议修正 `k=25` 并分列来源。
4. **罚内力/反力符号表述混淆**（spec `:89`）：「约束力 = α·g（slave 侧符号与变换法约束反力一致）」；实际 slave 罚内力 `+αg`，`reactions()` 从 dof 反力 `−αg`（测试按 `αg = −R_slave` 对照）。建议改为「slave 罚内力 = +αg；从 dof 反力 = −αg，与变换法同号」。

### Nit（2）

- `ConstraintMethod` 未实现 `Default`（默认由包装方法保证）——建议补 `impl Default` 返回 `Transformation`。
- `penalty.rs:10` 注释「每行 ≤ 5 项」实际最多 4 项。

### 独立验证数字

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **653 passed / 0 failed / 2 ignored**（626 基线 + `m7_penalty_constraints.rs` 26 + `feajs-core` 单测 1）；`cargo test -p feajs-api --test m7_penalty_constraints -- --nocapture` **26 passed**；`pnpm test` **44 files / 368 tests**（新增 16）；`node examples/*.js` **42/42**（`penalty_constraints.js` 54/54 checks）；`check:budget` ✓ raw **1,429,479 B** / Node zlib gzip-9 **491,136 B**（gzip 余量 20,864 B ≈4.1%）；site 内部词 0；无依赖/golden 变更。
- 关键输出（Rust）：1D `α=1e4/1e6/1e8` → `|g| = 2.992519e-3 / 2.999925e-5 / 2.999999e-7`，`α=1e8` rel `2.497e-7`，比值 `99.7531 / 100.1002`；2D `max_rel=4.628e-8` / `max|g|=6.615e-8`；3D `1.308e-8` / `5.000e-8`；bar 2D `8.055e-9` / `2.219e-8`、`|rz2−rz4|=0.15`；beam 2D `2.316e-8` / `5.000e-8`；beam 3D `4.537e-8` / `8.000e-8`；beam 链 `3.899e-8`；DC `t=0.333333333333`、`u2=0.4`、`u3=0.4000001`、`ΣR=-10`；ArcLength `t=5.892555773319e-2`、`|du|=0.1`；MinUnbal `t=0.666666666667`、`iters=[3,2]`、`u2=0.8`、`u3=0.8000002`、`ΣR=-20`。
- 独立矩阵/内力：1D 三节点链（`k=25, P=30, α=1e8`）手工 `K_elem + αbbᵀ` 与 `assemble_tangent` 最大差 **0**，位移与独立稠密解最大差 **0**，`g=2.999999249e-7`（理论 `30/(25+α)` 一致），`ΣR=-30`；beam 2D（`dy=0.5`）/beam 3D `K`、`reactions` 逐项最大差 **0**；penalty-only 路由 `systemMatrix().n=3`、`K22=100000025`（含 α 罚项，未走 transform）。
- α 扫描：`α=1e-6` 仍收敛（约束近似无效）；`α=1e12/1e14` 正常（`|g|≈3e-11/3e-13`）；`α=1e16` 精度退化（相对 ~3.85%）；`α=1e20` 返回 `singular`；与文档提醒一致。
- 静力路径：LoadControl 7 算法均收敛（penalty vs transform rel ≈`2.497e-7`、`ΣR=-30`）；DC 6 算法成功；ArcLength 2 算法成功；MinUnbal 成功；失败步回滚逐位；beam 2D/3D 两柱 Newton 2 步 rel `9.851e-9 / 2.770e-8`；recorder 4 步 `0.300000075 / 0.600000150 / 0.900000225 / 1.200000300`、envelope `1.2000002999999249@1`。
- 混用/冲突/不支持：transformation↔penalty 双向、penalty+diaphragm 双向、重复从 dof、自约束、dof 越界、从 dof 固定均 `badArgs` 且状态不变；imposedMotion 双向互斥；transient 5 积分器 `run(0)`/`run(1)`、eigen、modalDamping、responseSpectrum → `unimplemented`（消息含 penalty）。
- 快照：penalty JSON 含 `method:"penalty"`/`alpha`；JSON/binary 往返逐字节；中途恢复续算一致；transform 条目无 `method/alpha`、旧无字段 JSON 兼容；26/26 JSON 变异 `badArgs`；19 个原始二进制变异中 7 `badArgs`/12 `io`（截断/校验和），重算 FNV 后 4 个语义变异 `badArgs`。
- 未验证（只读约束）：未重建 dist/网站、未跑 E2E/docs:build/plugins/wasm32；未检出基线现场生成旧快照对比（改为旧无字段 JSON 兼容路径 + transform 条目形态 + 既有 roundtrip 测试）；dist 忽略不入 diff。

## 处理与修订记录（2026-12-22）

**处理：4 Minor + 2 Nit 全部修订（审查已通过，无 Major/Blocker）。**

1. **Minor 1（JS opts 普通对象/自有属性）**：`parse_constraint_opts` 先校验普通对象（`Object.getPrototypeOf(o) === Object.prototype || null`，否则 `badArgs` 消息含 `plain object`），并只读自有属性（`Object.prototype.hasOwnProperty.call(o,k) ? o[k] : undefined`；`undefined` 视同未给）；新增 JS 回归：`new Date()`、`/penalty/`、类实例（自有 `method/alpha`）、`Object.create({method:"penalty",alpha:1e6})` → `badArgs`；`Object.create(null)` 自有字段仍接受。
2. **Minor 2（低层 prescribed 拒绝一致）**：`run_static_step_inner` 改为 `if domain.has_constraints() && !prescribed.is_empty() → unimplemented`（与 Newton 路径一致，含纯 penalty 模型），再进入 transform 分支；新增 Rust 回归 `low_level_prescribed_rejected_for_penalty_only_model`（`run_static_step_prescribed` → `unimplemented`，状态不推进）。
3. **Minor 3（文档数字）**：spec §6 Rust 测试 bullets 改为实测值（2D `4.628e-8`/`6.615e-8`、3D `1.308e-8`/`5.0e-8`、bar `8.055e-9`/`2.219e-8`、beam 2D `2.316e-8`/`5.0e-8`、beam 3D `4.537e-8`/`8.0e-8`、chain `3.899e-8`）；§7 拆分为 7.1 示例输出（`k=500`）/ 7.2 Rust 测试输出（`k=25`，含 1D `2.992519e-3 / 2.999925e-5 / 2.999999e-7`、比值 `99.7531 / 100.1002`、`2.497e-7`）/ 7.3 快照体积与建议；`MILESTONE-M7.md`、`docs/00` §3y 同步分列示例与 Rust 数字（表格行 `cargo test ... m7_penalty_constraints` 改为 Rust 数字）。
4. **Minor 4（符号表述）**：spec `:89` 改为「slave 罚内力 = `+α·g`；`reactions()` 从 dof 反力 = `−α·g`（与变换法同号）」。
5. **Nit 1**：`impl Default for ConstraintMethod` 返回 `Transformation`。
6. **Nit 2**：`penalty.rs` 注释「每行 ≤ 4 项」。
7. **状态/体积/计数**：全仓回填 `6f01c64` + 审查结论；数字更新为 **654 Rust**（`m7_penalty_constraints.rs` 27）/ **44 files·368 vitest** / examples 42 / wasm raw **1,430,347 B** / Node zlib gzip-9 **491,552 B**（余量 20,448 B ≈4.0%）。

### 修订后复验（父代理实测，2026-12-22）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **654 passed / 0 failed / 2 ignored** · `pnpm test` **44 files / 368 tests** · examples **42/42**（`penalty_constraints.js` 54/54）· `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,430,347 B** / Node zlib gzip-9 **491,552 B**（预算 1,572,864 / 512,000 B；gzip 余量 20,448 B ≈4.0%）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-15-2026-12-22.md`；审查修订提交 ``（`M7-15 审查修订`，紧随 `6f01c64`）。
