# M7-08（`modalDamping` 模态阻尼）独立 codex 审查报告（2026-12-22）

- 审查对象：M7-08（`docs/02` §M7 优先级 9 后半：`modalDamping`），基线 `aa5ac31`（`cd04b01` → `aa5ac31`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=aa5ac31 dirty=0` · `POST HEAD=aa5ac31 dirty=0` · `CODEX_EXIT=0`
- prompt / 输出 / 终段存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_08_{prompt.md,out.txt,meta.txt}`、`M7_08_review_final.md`
- 审查范围：`crates/feajs-analysis/src/{modal_damping.rs,transient.rs,lib.rs}` · `crates/feajs-api/src/{session.rs,model_io.rs,lib.rs}` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js` facade/d.ts/dist（release）· `crates/feajs-api/tests/m7_modal_damping.rs` · `tests/js/m7_modal_damping.test.ts` · `examples/modal_damping.js` · 文档（`docs/specs/M7-08-modal-damping.md`、`docs/MILESTONE-M7.md`、`docs/00` §3r、`docs/02`、`README.md`、`docs/specs/M6-5-save-restore.md`、guide/site）。

## 审查结论（codex 原文）

**不通过（需修订；0 Blocker / 1 Major / 2 Minor / 0 Nit）**。模态阻尼公式、自由 dof 提取、四类隐式积分器接入、首步、残差、反力、Rayleigh 等价性及主要 API 校验均正确，但公开 Rust API 在极端合法整数输入下会 panic，另有公开字段绕过互斥和文档提交状态未回填问题。

`PRE HEAD=aa5ac31 dirty=0`；`POST HEAD=aa5ac31 dirty=0`。仓库未被修改。

### Major（1）

- **公开 Rust API 对 `mode = usize::MAX` 发生整数溢出 panic，而非返回 `badArgs`**（`crates/feajs-analysis/src/modal_damping.rs:121`）：`let n_modes = max_mode + 1` 先执行后检查 `n_modes > nfree`。独立调用 `Session::set_modal_damping(&[(usize::MAX, 0.05)])` 实测 `panicked at modal_damping.rs:121:19: attempt to add with overflow`；违反「越界 mode 返回校验错误而非 panic」。建议先检查 `max_mode >= nfree` 或用 `checked_add`，并补 `usize::MAX` 回归。

### Minor（2）

1. **`rayleigh` 与 `modal_damping` 的公开字段可绕过互斥**（`crates/feajs-api/src/session.rs:391,404`、`transient.rs:1038`）：先 `set_modal_damping`，再直接 `m.rayleigh = Rayleigh::new(0.1,0,0,0)`，两者同时保持非零，Newmark 切线/残差/反力会同时含两种阻尼；setter 路径互斥正确，问题只在裸字段写入。建议在 `run_transient_integrator_into` 入口（状态改动前）拒绝二者同时非零，或收窄字段；并限定文档「Session 保证互斥」为 setter 路径。
2. **M7-08 提交状态仍写「父代理验收后提交」**：`README.md:3,158`、`docs/00:12,619,652`、`docs/specs/M7-08-modal-damping.md:3`、`docs/MILESTONE-M7.md:9,418`、`docs/02:748` 等，与 `aa5ac31` 不一致；应回填实际提交与真实审查状态。

### 独立验证数字

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **498 passed / 0 failed / 2 ignored**；`cargo test -p feajs-api --test m7_modal_damping -- --nocapture` **13/13** + `feajs-analysis` 单测 2/2；`pnpm test` **37 files / 271 tests**（`m7_modal_damping.test.ts` 10/10）；`node examples/*.js` **35/35**（`modal_damping.js` 46/46 checks）；`check:budget` ✓ raw **1,326,782 B** / gzip-9 **456,560 B**（余量 55,440 B ≈10.8%）；`site/` 内部词 0 命中；golden/images 未改。
- 新测试覆盖四积分器模态解析解、模态隔离、一致质量、`run(1)`/`run(n)`、dt 变化、GA 首步 `v0≠0`、反力、互斥、错误路径、`ExplicitDifference` 的 `run(0)` 校验、快照拒绝、Steel01 回滚/续算与调用时刻切线更新，未发现过弱断言。
- 独立 2-DOF 实验：`ω=[6.18033988749895, 16.1803398874989]`；模态 1 自由振动（`ζ1=0.05`、`dt=0.002`）最大 `|u,v,a−exact|`：Newmark `1.514e-3`、HHT(0.9) `3.811e-2`、TRBDF2 `3.029e-3`、GA(0.8) `4.214e-2`；dt 减半误差 `1.611e-4 / 4.028e-5 / 1.007e-5`，收敛比 `4.000 / 4.000`。
- 模态隔离：只阻尼模态 1 激励模态 2 最大泄漏 `1.850e-13`；反向 `8.860e-14`；3-DOF 只阻尼模态 2 未指定模态泄漏 `<2.2e-13`。
- 与等价 Rayleigh 对比（含 `u,v,a` 与自由 dof 反力，120 步）：Newmark `1.791e-12`、HHT `1.146e-13`、TRBDF2 `1.238e-12`、GA `8.882e-16`。
- 一致质量梁（四积分器）最大差 `7.140e-13 / 3.864e-13 / 2.411e-13 / 1.646e-13`；独立 Newmark 参考 `2.081e-12`、反力 `2.266e-12`；GA 首步 `a0=[0.005645531465, 0.02913466179]` `maxDiff=0`；`ratios` 顺序反转 `maxDiff=0`。
- 未验证（只读约束）：未重建 JS/WASM、未跑 docs build/Web build/E2E；未做 OpenSees 黑盒对拍（clean-room）；未做大 `n_free` 稠密 `C_modal` 压力实验；`usize::MAX` 的 release 行为未另行构建（debug 实测 panic，release 回绕仍不安全）。

## 处理与修订记录（2026-12-22）

**处理：1 Major + 2 Minor 全部修订。**

1. **Major（`usize::MAX` 溢出）**：`solve_modal_damping` 改为先判 `max_mode >= nfree` 再 `+1`，越界（含 `usize::MAX`）统一 `badArgs`，失败不改动既有 `modal_damping`/`rayleigh`；新增回归 `modal_damping_usize_max_mode_is_bad_args_without_overflow`（`usize::MAX`、`mode == nfree`、失败保持既有 modal）。
2. **Minor 1（公开字段绕过互斥）**：`Session::run_transient_integrator_into` 入口（`run(0)` 也校验，任何状态推进前）在 `modal_damping.is_some()` 且 `rayleigh` 四项（`alpha_m/beta_k/beta_k_init/beta_k_comm`）任一非零时返回 `badArgs`（消息含 `mutually exclusive`）；setter 路径仍清对方；新增回归 `modal_damping_rejects_direct_rayleigh_field_bypass`（四项逐一非零、`run(0)`/`run(1)`、状态不推进、清零后恢复、`set_rayleigh` 清 modal）。
3. **Minor 2（文档状态回填）**：`README.md`、`docs/00`（头部/阶段/§3r/§4）、`docs/MILESTONE-M7.md`、`docs/specs/M7-08-modal-damping.md`（新增 §8 审查与修订）、`docs/02` 脚注回填 `aa5ac31` 与审查结论（不通过 0 Blocker / 1 Major / 2 Minor / 0 Nit → 修订）；顺手回填 M7-07 修订提交 `101e4b9`。

### 修订后复验（父代理实测，2026-12-22）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **500 passed / 0 failed / 2 ignored**（`m7_modal_damping.rs` 15 tests）· `pnpm test` **37 files / 271 tests** · examples **35/35**（`modal_damping.js` 46/46）· `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,327,053 B**（较 `aa5ac31` +271 B）/ gzip-9 **456,650 B**（+90 B；预算 1,572,864 / 512,000 B；余量 55,350 B ≈10.8%）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-08-2026-12-22.md`；审查修订提交 `deaa30b`（`M7-08 审查修订`，紧随 `aa5ac31`）。
