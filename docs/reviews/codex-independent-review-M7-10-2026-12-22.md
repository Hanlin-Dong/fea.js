# M7-10（`imposedMotion` 规定节点位移时程，静力）独立 codex 审查报告（2026-12-22）

- 审查对象：M7-10（`docs/02` §M7 优先级 8 第二批），基线 `0b5d2ce`（`72a8323` → `0b5d2ce`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=0b5d2ce dirty=0` · `POST HEAD=0b5d2ce dirty=0` · `CODEX_EXIT=0`
- 存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_10_{prompt.md,out.txt,meta.txt}`、`M7_10_review_final.md`
- 范围：`crates/feajs-analysis/src/{static_analysis.rs,lib.rs}` · `crates/feajs-api/src/{session.rs,model_io.rs,lib.rs}` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js` facade/d.ts/dist（release）· `crates/feajs-api/tests/m7_imposed_motion.rs` · `tests/js/m7_imposed_motion.test.ts` · `examples/imposed_motion.js` · 文档（`docs/specs/M7-10-imposed-motion.md`、`docs/specs/M6-5-save-restore.md`、`docs/MILESTONE-M7.md`、`docs/00` §3t、`docs/02`、`README.md`、guide/site）。

## 审查结论（codex 原文）

**不通过（需修订；0 Blocker / 1 Major / 4 Minor / 3 Nit）**。核心静力数学、时间口径、反力、非线性循环与快照主路径均正确，全部验证通过；唯一必须修复的代码问题是公开 `Session.imposed_motions` 可绕过创建校验，导致 panic 或静默覆盖。`PRE HEAD=0b5d2ce dirty=0`；`POST HEAD=0b5d2ce dirty=0`（全程只读）。

### Major（1）

- **公开 `imposed_motions` 字段可绕过校验并 panic/静默覆盖**（`session.rs:107,394,1476,1487,1488`）：`ImposedMotion` 与 `Session.imposed_motions` 全部公开，求解循环直接 `expect("imposedMotion node exists")` 和 `pres[im.pos * ndf + im.dof]`，未重新校验。独立 Rust 探针：注入 `node=999` → `:1487` panic；注入 `dof=7`（`ndf=1`）→ `:1488` 越界 panic；注入重复 `(1,0)` 无 `badArgs`，后者静默覆盖前者（最终 `u1=0.05` 而非 `0.01`）。

### Minor（4）

1. **Steel01 屈服应变倍数错误**（spec `:152`、`examples/imposed_motion.js:9`）：写「`±0.008 = 1.5×屈服应变`」；按 `Fy/E=1/1000=0.001`、`εmax=0.008/4=0.002` 应为 **2×**（峰值应力 `1.02` 本身正确）。
2. **文档记录不存在的函数并错误声称重导出 4 个函数**（`README.md:173`、`docs/00:640`、`docs/MILESTONE-M7.md:225`）：仓库不存在 `prescribed_positions`；实际新增 `free_dof_map_prescribed`、`write_prescribed`、`run_static_step_prescribed`、`run_newton_step_prescribed`，`feajs-analysis/src/lib.rs:21` 仅新重导出后两者（2 个公开函数）。
3. **用户文档仍把已交付约束列在「还没做」**（`docs/guide/api-analysis.md:586`）：仍写「更多约束类型（`equalDOF` / `rigidLink` / `imposedMotion`）」，三项已于 M7-09/M7-10 交付。
4. **提交状态仍为占位文案**（`README.md:3,172`、`docs/00:4,12,647,672,685`、`docs/02:748`、`docs/MILESTONE-M7.md:11,245,505`、spec `:3`）：基线已是 `0b5d2ce` 仍写「提交占位「父代理验收后提交」」。

### Nit（3）

- **已提交的非线性测试未覆盖全部算法**（`m7_imposed_motion.rs:576,727,467`、`tests/js/m7_imposed_motion.test.ts:375,429`）：单杆「全部 7 算法」中 `nfree=0` 不检验迭代；两杆自由节点 Steel01 链仅 `ModifiedNewton`/`KrylovNewton`/`NewtonLineSearch`，缺 `Broyden`/`BFGS`；P-Delta 仅 `NewtonRaphson`。独立探针证明 6 种非线性算法在自由节点 Steel01 链一致、7 种算法在 P-Delta 均得 `R2x=0.164`。
- **`Linear` 非线性限制建议在 M7-10 spec 明确**（spec `:13,148`）：独立探针显示非线性 Steel01 自由节点链 `Linear` 只做一次切线步（末态 `N=0`，六个迭代算法 `N=0.98`）；建议补一句「7 算法对照适用于线性/单自由度直接规定情形，非线性自由节点须用迭代算法」。
- **示例索引表被空行截断**（`examples/README.md:43`）：第 42 行表格后空行，第 44 行 `imposed_motion.js` 不在同一表格。

### 独立验证数字

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **547 passed / 0 failed / 2 ignored**（`m7_imposed_motion.rs` **20 passed**）；`pnpm test` **39 files / 301 tests**（`m7_imposed_motion.test.ts` 16）；`node examples/*.js` **37/37**（`imposed_motion.js` 34/34 checks）；`check:budget` ✓ raw **1,362,527 B**（余量 210,337 B ≈13.4%）/ gzip-9 **467,609 B**（余量 44,391 B ≈8.7%）；`site` 内部词 0 命中；golden 23/images/reviews/依赖文件无 diff。
- 独立 scratch：`exp_math.mjs` **38/38**、`exp_extra.mjs` **7/7**。关键数值：轴向杆沉降 `u1=0.01,u2=0.11 → N=50,R=[-50,0],ΣR=-50=-ΣP`；P-Delta 7 算法全部 `R2x=0.164, uy=-0.0266667`；Steel01 16 步循环 `max|ΔN|=0.000e+0`、峰值 `σ=1.0200`；非线性回滚后 `time`/规定位移/`dispCommit` 恢复；`run(1)×N == run(N)`；中途 JSON/二进制快照续算与连续运行一致；**28 项 JSON 快照变异** + 额外边界变异（`2^32`、负溢出、bool/null、越界）均拒绝；JS 参数矩阵 25+ 项及约束冲突、不支持路径 `run(0)`/`run(1)` 均正确。
- 未验证（只读约束）：未重建 wasm/dist、未跑 E2E/docs:build/plugins/oracle；未做 OpenSees 黑盒对拍（clean-room）；未系统化 fuzz/浏览器端复测；`Concrete01` 循环未额外独立复算（可选）。

## 处理与修订记录（2026-12-22）

**处理：1 Major + 4 Minor + 3 Nit 全部修订。**

1. **Major（公开字段绕过）**：`run_static_with_into` 求解前重新校验 `imposed_motions`：节点存在 / `dof < ndf` / 重复 `(node, dof)` → `badArgs`；循环内 `expect` 与直接索引替换为安全查找（同样 `badArgs`）；新增 Rust 回归 `direct_session_imposed_motions_injection_is_rejected_without_panic`（node=999、dof=7、重复 (1,0)，`time`/位移不推进）。
2. **Minor 1**：Steel01 循环应变倍数 `1.5× → 2×`（spec + 示例注释）。
3. **Minor 2**：删除不存在的 `prescribed_positions` 记载；重导出数量改为实际的 2 个（`run_static_step_prescribed` / `run_newton_step_prescribed`）；涉及 `README.md`、`docs/00`、`docs/MILESTONE-M7.md`。
4. **Minor 3**：`docs/guide/api-analysis.md` backlog 移除已交付三项，改为剩余 `Penalty`/`Lagrange`。
5. **Minor 4**：回填 `0b5d2ce` + 审查结论（全仓状态行/spec）；修订后 wasm 体积更新（见下）。
6. **Nit 1**：Steel01 自由节点链补 `Broyden`/`BFGS`；P-Delta 补全部 7 算法一致回归（`ux2=0.02`、`uy2=-0.0266667`、`R2x=0.164`、`R1x=-0.164`、`R1y=80`）。
7. **Nit 2**：spec 支持范围明确 `Linear` 只做一次切线步（非线性自由节点须用迭代算法）。
8. **Nit 3**：`examples/README.md` 表格空行修正。

### 修订后复验（父代理实测，2026-12-22）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **548 passed / 0 failed / 2 ignored**（`m7_imposed_motion.rs` 21 tests）· `pnpm test` **39 files / 301 tests** · examples **37/37**（`imposed_motion.js` 34/34）· `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,363,378 B** / gzip-9 **467,992 B**（预算 1,572,864 / 512,000 B；gzip 余量 44,008 B ≈8.6%）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-10-2026-12-22.md`；审查修订提交 ``（`M7-10 审查修订`，紧随 `0b5d2ce`）。
