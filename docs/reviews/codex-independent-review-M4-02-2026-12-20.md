# M4-02 独立 codex 审查报告（2026-12-20）

- 审查对象：提交 `b72b1eb`（M4-02：3D 实体 `Brick` / `SSPbrick` + `SSPquad` + 3D `eleLoad` + `stress()/strain()` + Example 8.1 对拍）
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），**只读约定**（不得改动仓库）
- 元信息：`PRE b72b1eb dirty=0` · `POST b72b1eb dirty=0` · `CODEX_EXIT=0` · tokens used 636,989
- prompt / 输出存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M4_02_prompt.md` / `codex_review_M4_02_out.txt`（`codex_review_M4_02_meta.txt` 记 PRE/POST）
- 审查范围：`docs/specs/M4-02-3d-solid-ssp.md`、`crates/feajs-elements/src/{hex8.rs,brick.rs,ssp_brick.rs,ssp_quad.rs,lib.rs}`、`crates/feajs-api/src/{session.rs,lib.rs}`、`crates/feajs-wasm/src/{classes.rs,lib.rs}`、`packages/fea.js/scripts/build.mjs`、`crates/feajs-api/tests/l4_continuum_3d.rs`、`tests/js/l4_continuum_3d.test.ts`、`oracle/cases/L4_continuum_3d.py`、`oracle/probes/probe_continuum_3d.py`、`tests/golden/L4_continuum_3d.json`、`examples/{example8_1_brick_cantilever,continuum_3d_eleload}.js`、`docs/guide/*`、`site/*`、`README.md`、`docs/00` §3g

## 审查结论（codex 原文）

**1. 结论**
**基本正确，有小问题（高置信）**。数值实现、与 Oracle 对拍结果及 JS/Rust 契约总体可靠；主要缺口是 Hex8 几何预检存在已复现的盲区。

**2. 问题清单**
- `blocker`：无。
- `major`：Hex8 的 27 点规则格加 8 个 Gauss 点校验不能保证整个六面体 `detJ>0`（`crates/feajs-elements/src/hex8.rs:139`、`:153`）。实测有一组有效反例：在全部 35 个校验点中，最小 `detJ=+0.003320`，但在 `(-1,-0.6,1)` 处 `detJ=-0.003911`，41³ 网格中最低为 `-0.004204`；该几何经 wasm/facade 构造 `Brick`、`SSPbrick` 均被接受。`docs/guide/api-elements.md:380`、`site/guide/elements.md:109` 的“非凸→badArgs”表述过强；spec `:309` 已说明可能有盲区。建议增加自适应/加密校验，或将 guide、模块注释改为“不保证任意内部点”，并加入该反例回归测试。
- `minor`：spec `docs/specs/M4-02-3d-solid-ssp.md:120` 声称 Brick 的 GP 顺序与 OpenSees 3.8 黑盒对拍一致，但同文 `:280` 及 oracle 均说明 `stdBrick` 的 stress/strain 为空；`crates/feajs-elements/src/brick.rs:620` 的 patch test 使用常应变场，无法锁定 8 GP 展平顺序。建议修正措辞，并增加非均匀场/逐 GP 顺序测试。
- `minor`：`crates/feajs-elements/src/ssp_quad.rs:651` 注释称参考矩阵舍入到 `1e-8`，实际约 6 位小数、断言容差为 `2e-5`（`:737`）。建议统一注释与精度。
- `nit`：`docs/specs/M4-02-3d-solid-ssp.md:288`、`:290`、`:316` 多处使用“照搬 OpenSees 公式/节点权”，易产生 clean-room 歧义；建议改为“按论文形式实现，并以 OpenSees 3.8 黑盒结果标定/对齐”。

**3. 独立验证**
- `HEAD=b72b1eb`，审查前后 `git status --porcelain` 均为空。
- `cargo test --workspace`：262 passed；`l4_continuum_3d` 9/9；`feajs-elements --lib` 59 passed（brick 3、ssp_quad 2、ssp_brick 3）。`cargo fmt --all -- --check`、`cargo clippy --workspace --all-targets -- -D warnings` 通过。
- `pnpm test`：23 files / 134 tests 通过；示例 23/23 运行成功；golden 19 个。
- 独立用 JS 重算 9 个 golden case，最大绝对误差 `8.991e-14`（`example8_1`），全部满足 `rtol=1e-9, atol=1e-12`，Example 8.1 的 `≤1e-8` gate 达成。
- `probe_continuum_3d.py` 输出 PASS；独立逐列提取 OpenSees K 并与 `systemMatrix()` 比较，6 组几何最大相对差 `3.752e-16`（SSPquad 畸变 `1.619e-16`、SSPbrick 畸变 `3.718e-16`），与 spec 的 `≤3.8e-16` 一致。
- 核对形函数/B 矩阵、2×2×2 Gauss 顺序、面号与面荷载、`ndf>3` 零列、本构/状态回滚/克隆及 wasm 白名单、`edge/face` 互斥与错误码、d.ts 和 2D 兼容路径。

**4. 未验证**
- 由于 OpenSees `stdBrick` 不返回 stress/strain，无法用上游结果验证 Brick 的 8 个 GP 展平顺序；仅确认其与文档定义的 ξ 外/η 中/ζ 内一致。
- 为保持只读，未重新运行会覆盖 golden 的 `oracle/cases/L4_continuum_3d.py`，也未执行文档站构建；已运行探针并 grep 检查 `site/` 无内部审查字样。

**5. 最小修订清单**
- 处理 Hex8 校验盲区：至少修正绝对表述、加入反例测试；最好加强几何判定。
- 修正 Brick GP 顺序声明并补非均匀场测试。
- 统一 SSPquad 参考矩阵注释精度。
- 将“照搬”改为“对拍标定/等价实现”措辞。

## 处理与修订记录（2026-12-20）

5 项发现全部处理：

1. **Hex8 几何预检盲区（major）**：`hex8::check_geometry`（`addElement` 预检路径）在 27 点规则格 + 8 Gauss 之后增加 **9×9×9 加密网格采样**（729 点，`detJ > 0` 有限）；`gauss_geometry` 热路径保持 27 点+Gauss（文档已注明分工）。新增回归测试 `brick::tests::dense_geometry_check_rejects_interior_negative_hex`：一组 27 点最小 `detJ=+0.01244`、GP 最小 `+0.27141` 但 9³ 网格最小 `−0.00475` 的六面体——`hex8::gauss_geometry` 仍通过（说明旧盲区），而 `check_brick_geometry` / `check_ssp_brick_geometry` 拒绝（`badArgs`，消息含 `sample point`）；正常畸变六面体仍通过。文档如实改写：`docs/guide/api-elements.md`、`site/guide/elements.md`、`hex8.rs` / `ssp_brick.rs` 注释、spec §3.5/§6 #3/§7 —— 采样法不保证任意内部点非负（极端非凸/自交可能漏检）。
2. **Brick GP 顺序声明 + 非均匀场测试（minor）**：spec §3.2 改为「顺序由本文档定义；OpenSees `stdBrick` 不返回 stress/strain，无法由上游对拍验证，故由非均匀场单测锁定」。新增 `brick::tests::gauss_point_order_locked_by_nonuniform_field`：单位立方体施加 `u_x = xy + xz`（`ε11 = y+z`、`γ12 = γ31 = x`，8 个 GP 各不相同）→ 逐 GP 校验 `strain()` / `stress()` 48 元展平顺序（ξ 外 / η 中 / ζ 内）到 1e-10/1e-8。
3. **SSPquad 参考矩阵注释精度（minor）**：`ssp_quad.rs` 注释改为「表值按打印精度约 6 位小数，断言容差 2e-5 覆盖舍入；全精度对拍见 `probe_continuum_3d.py`：相对差 ≤ 3.8e-16」。
4. **clean-room 措辞（nit）**：spec §6 #4 / §7 `照搬` → 「按论文 SSP 形式实现、并以 OpenSees 3.8 黑盒体荷载对拍对齐 / 按黑盒对拍约定等价实现」；同时代码注释中 `逐项移植/源码/cpp/GetStab/setDomain` 等表述已在提交前清理（当前均为「论文格式 + OpenSees 3.8 黑盒对拍标定」）。

修订后复验：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **264 passed / 0 failed**（262 + 2 新测，`brick` 5 单测）· `pnpm build:js` + `pnpm test` **23 files / 134 tests**（dist 已按修订后 wasm 重建）· examples 23/23 · `pnpm docs:build` ✓。计数已同步 `README.md`（264）、`docs/00` §3g、`docs/specs/M4-02-*.md`。
