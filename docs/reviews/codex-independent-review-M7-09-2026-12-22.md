# M7-09（`equalDOF` + `rigidLink(bar/beam)` 约束）独立 codex 审查报告（2026-12-22）

- 审查对象：M7-09（`docs/02` §M7 优先级 8 第一批），基线 `31bc3be`（`70a689a` → `31bc3be`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=31bc3be dirty=0` · `POST HEAD=31bc3be dirty=0` · `CODEX_EXIT=0`
- 存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_09_{prompt.md,out.txt,meta.txt}`、`M7_09_review_final.md`
- 范围：`crates/feajs-core/src/{domain.rs,lib.rs}` · `crates/feajs-analysis/src/{diaphragm.rs,static_analysis.rs,eigen.rs,modal_damping.rs,transient.rs}` · `crates/feajs-api/src/{session.rs,model_io.rs,lib.rs}` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js` facade/d.ts/dist（release）· `crates/feajs-api/tests/m7_constraints.rs` · `tests/js/m7_constraints.test.ts` · `examples/constraints_equal_dof_rigid_link.js` · 文档（`docs/specs/M7-09-constraints-equal-dof-rigid-link.md`、`docs/specs/M6-5-save-restore.md`、`docs/MILESTONE-M7.md`、`docs/00` §3s、`docs/02`、`README.md`、guide/site）。

## 审查结论（codex 原文）

**不通过（需修订；0 Blocker / 1 Major / 3 Minor / 1 Nit）**。`equalDOF` 与 `rigidLink("bar"|"beam")` 的核心数学、静力主从变换、链/固定/冲突语义、P-Delta、反力、recorder/envelope 及快照主路径正确；但 wasm32 快照恢复存在 `usize` 截断，能够绕过严格 `badArgs` 校验，需修复后复审。`PRE HEAD=31bc3be dirty=0`；`POST HEAD=31bc3be dirty=0`（全程只读）。

### Major（1）

- **wasm32 快照恢复时超大 `dof` 整数截断，畸形快照被静默接受**（`crates/feajs-core/src/state.rs:181-188`、`crates/feajs-api/src/model_io.rs:570-580,1810-1814`）：`to_usize` 先 `to_i64` 再 `i as usize`；wasm32 `usize` 32 位，`2^32` 截断为 `0`（合法 0-based dof）通过校验。独立 wasm 实测：`fromJSON` 的 `equalDofs[0].dofs=[4294967296]` 被接受并恢复为 `[0]`；`[8589934592]` 同；`loadBinary` 同值记录也被接受为 `[0]`；`[4294967297]` 截断为 `1` 仅因 `ndf=1` 越界才拒绝。浏览器交付物为 wasm32，原生 x86_64 测试不暴露。建议 `usize::try_from(i)`，溢出 `badArgs`，补 JSON/二进制 `2^32`/`2^32+1`/`2^33` 回归（最好 wasm/JS 路径）。

### Minor（3）

1. **直接修改公开 `Domain` 可绕过 Session 校验，导致 panic 或静默忽略**（`domain.rs:89-92`、`session.rs:379-380`、`diaphragm.rs:168-185`）：清空节点坐标后直接注入 `RigidLinkKind::Beam` → `run_static` 在 `s.coords[...]` panic；注入空 `EqualDof.dofs` → 静默不约束并正常求解。建议 `build_transform` 防御性 `badArgs`，或明确限定公开字段契约。
2. **提交占位与 README 状态数字陈旧、内部不一致**（`README.md:3,165`、`docs/00:4,12,669`、spec `:3`、`docs/MILESTONE-M7.md:10,463`、`docs/02:748`）：仍保留「提交占位「父代理验收后提交」」；`README.md:3` 尾部仍写旧计数 `Rust 500 / vitest 37·271 / examples 35、wasm raw 1,327,053 B / gzip 456,650 B` 与旧 backlog。建议回填 `31bc3be`、统一计数/backlog。
3. **`DisplacementControl.run(0)` 实际语义与文档不一致**（`session.rs:2281-2313`、`static_analysis.rs:1161-1165`、spec `:18,157,241,246`、guide/site）：约束模型上 `run(0)` 不进入 `run_disp_ctrl_step`，返回成功零步空操作；只有 `run(1)` 返回 `unimplemented`（`rigidDiaphragm` 同）。建议入口前置 `has_constraints()` 拒绝使 `run(0)`/`run(1)` 一致，或文档/测试明确空操作。

### Nit（1）

- **`NaN`/`±Infinity` 的 JS 错误码与任务书字面口径不同**（`classes.rs:570-573`、spec `:223,240`、guide）：返回 `nonFinite`（与既有 `fix`/`nodalLoad` 的 `single_dof` 约定一致），任务书字面写 `badArgs`；建议按既有约定记录并同步验收口径。

### 独立验证数字

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **525 passed / 0 failed / 2 ignored**（66 suite；500 → 525）；`cargo test -p feajs-api --test m7_constraints -- --nocapture` **24 passed** + `feajs-core` 新增 1 项；`pnpm test` **38 files / 285 tests**（`m7_constraints.test.ts` 14）；`node examples/*.js` **36/36**（新示例 35/35 checks）；`check:budget` ✓ raw **1,349,139 B**（余量 223,725 B ≈14.2%）/ gzip-9 **463,658 B**（余量 48,342 B ≈9.44%，已低于 10%）；`site` 内部词 0 命中；golden/images/reviews 未改；无依赖变更。
- 独立 scratch 实验：`api_static.mjs` **172/172**（JS 参数边界、Node 句柄、1-based dof、事务性失败、7 solver、`LoadControl` 7 算法×4 步、`MinUnbalDispNorm` 6 算法×4 步、固定主/从、环、P-Delta、反力、`DisplacementControl`/`ArcLength`、五种 transient `run(0)/run(1)`、`eigen`/`modalDamping`/`responseSpectrum` 拒绝）；`matrix_checks.mjs` **48/48**（独立构造 `T`、`K_r=TᵀKT`、`P_r=TᵀP` 与自写稠密求解对照 `disp()`/`reactions()`：equalDOF、bar 2D/3D、beam 2D/3D、链、混合链、菱形、固定主、从约束力、bar 转动自由）；`snapshot_checks.mjs` **58/58**（`equalDofs`/`rigidLinks`、顺序、二进制往返逐字节、2 步中途快照续 3 步 == 连续 5 步、旧快照兼容、恢复后冲突检测、recorder/envelope；**41/41 JSON 畸形变异** `badArgs`）；`extra_checks.mjs` **18/18**（`ndm/ndf` 组合、beam 非法组合、bar 降阶/扩展、跨模型 Node 句柄按 tag、bar 从节点转动自由奇异与固定后正常、混合链与环）。
- 独立 Rust 探针：二进制记录顺序 `EqualDof=7 < RigidLink=8 < PlainPattern=10 < Session=11`；复现 `2^32`/`2^33` wasm32 截断 Major；单条约束 `toJSON()` 增 73 B。
- 结论要点：equalDOF 数学、rigidLink bar/beam 2D/3D 符号（与右手系 `θ×r` 及隔板 dir=3 一致）、链递归、固定主从、重复约束冲突（含与隔板双向）、P-Delta、反力（支反+约束力=外载）、recorder/envelope、快照主路径均正确；与隔板支持矩阵一致（LoadControl 全算法 + MinUnbalDispNorm 支持；ArcLength/transient/eigen/modalDamping/responseSpectrum 拒绝）。
- 未验证（只读约束）：未重建 dist/网站、未跑 docs:build/Web build/E2E/plugins/oracle；未做 OpenSees 黑盒对拍；中途快照续算仅 `LoadControl`（约束模型不支持其它静力积分器）；未系统化 fuzz；未单独验证 `imposedMotion` 运行时（仅核对代码/文档「仍不支持」）。

## 处理与修订记录（2026-12-22）

**处理：1 Major + 3 Minor + 1 Nit 全部处理（Nit 保留既有约定并记录）。**

1. **Major（wasm32 截断）**：`StateValue::to_usize` 改为 `usize::try_from(i)`，溢出 `badArgs`（`snapshot: … out of usize range`）；`tests/js/m7_constraints.test.ts` 增 `4294967296 / 8589934592 / 4294967297` 三例 `fromJSON` → `badArgs`（wasm32 实测拒绝），并在 release 重建后复跑。
2. **Minor 1（公开 `Domain` 注入）**：`build_transform` 防御性校验：`equalDOF` 空 dofs / 自约束、`rigidLink` 自约束、`beam` 维度（ndm/ndf）与坐标长度、`bar` 坐标长度 → `badArgs`（不再 panic / 静默忽略）；新增 Rust 回归 `direct_domain_injection_is_rejected_as_bad_args_not_panic`（空 dofs、自约束、清空坐标 Beam、ndf=2 Beam 直注）。
3. **Minor 2（文档状态）**：全仓回填 `31bc3be` + 审查结论；`README.md` 头行旧计数/backlog 统一为 `Rust 527 / vitest 38·285 / examples 36 / wasm raw 1,350,109 B / gzip 464,128 B`、剩余清单含「优先级 8 剩 imposedMotion / Penalty-Lagrange」；spec 增 §10 审查与修订。
4. **Minor 3（`DisplacementControl.run(0)`）**：`Session::run_displacement_control_into` 入口对 `domain.has_constraints()` 前置拒绝（消息同 `static_analysis.rs`）→ `run(0)`/`run(1)` 一致 `unimplemented`；新增 Rust 回归 `displacement_control_run0_with_constraints_is_unimplemented`（含无约束 DisplacementControl 对照）；spec 表项补「`run(0)` 也前置拒绝」。
5. **Nit**：维持 `NaN`/`±Infinity` → `nonFinite`（既有 `fix`/`nodalLoad` 的 `single_dof` 约定），spec/guide 已写明。

### 修订后复验（父代理实测，2026-12-22）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **527 passed / 0 failed / 2 ignored**（`m7_constraints.rs` 26 tests）· `pnpm test` **38 files / 285 tests** · examples **36/36**（`constraints_equal_dof_rigid_link.js` 35/35）· `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,350,109 B** / gzip-9 **464,128 B**（预算 1,572,864 / 512,000 B；gzip 余量 47,872 B ≈9.4%）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-09-2026-12-22.md`；审查修订提交 `f71688c`（`M7-09 审查修订`，紧随 `31bc3be`）。
