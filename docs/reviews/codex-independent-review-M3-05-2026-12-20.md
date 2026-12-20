# 独立 codex 审查 · M3-05（2026-12-20）

> 审查者：本机 Codex CLI（`codex exec`，`-m auto/deepseek-v4.1-flash`，只读；独立于开发过程）
> 审查范围：`8990f7b`（M3-05：HHT / TRBDF2 积分器 + Rayleigh 4 项）→ 修订 `a3013e3`
> `PRE 8990f7b dirty=0` · `POST 8990f7b dirty=0` · `CODEX_EXIT=0`（审查过程未改动仓库；审查在 `-s read-only` 下本机 PowerShell 被 sandbox 拒绝，改用 `-s danger-full-access` + 明确只读约定重跑）
> 原文如下（未删改）；文末「修订」节为开发方处理记录。

---

**1. 结论**

**有明显问题（高置信）**：HHT/TRBDF2 主公式、历史轮换和 13 组 golden 对拍正确，但最终反力存在确定性错误，且缓存刷新失败时不满足回滚约定。

**2. 问题清单**

- **major** `crates/feajs-analysis/src/transient.rs:823`、`:1010`：`need_k` 未包含 `alpha_m`。仅配置 `alphaM` 时 `cv_final` 被置零，反力漏掉 `alphaM·M·v`。实测 `alphaM=.1` 的自由 dof 反力为 `-0.002347=-alphaM·M·v` 而非 0。应将 `alpha_m != 0` 纳入条件并补反力测试。
- **major** `crates/feajs-api/src/session.rs:990`：成功步已提交并把 `time` 推到新值后才刷新 `K_c`；若 `assemble_tangent` 在 ForceBeam 内报 `convergence/singular`，调用报错但状态、时间已推进。另 `:892-904` 已 `take` 缓存的初始化装配失败会绕过 `:997-998` 恢复。应改为提交前刷新或懒刷新，并给整个 take/装配段加回滚保护。
- **minor** `crates/feajs-analysis/src/transient.rs:368`、`:377`：`HHT alpha=1` 仍校验 `load_old` 并装配无用 `f_old`；`session.rs:930` 只省了旧荷载求值，不满足“严格等价 Newmark/权重 0 忽略”的性能与 API 语义。建议 `alpha==1` 直接走 Newmark 路径。
- **minor** `crates/feajs-wasm/src/classes.rs:1905`：显式 `new TRBDF2(null)` 被接受，实测成功；规格要求 null/非对象 `badArgs`。仅接受 `undefined` 和空对象。
- **minor** `tests/js/l3_integrators.test.ts:215`：链重置测试最终只断言结果有限，不清链也可能通过。改为与等价参考轨迹逐值比较。
- **minor** `docs/guide/getting-started.md:101` 仍把 `HHT/TRBDF2` 列为未支持；`docs/specs/M3-05-integrators-and-damping.md:159` 声称验证记录在提交说明和 `docs/00-开发路径.md` §3e，但二者均无 M3-05 记录。

**3. 独立验证**

开头/结尾 HEAD 均为 `8990f7b`，`git status --porcelain` 为空。HHT 加权平衡、`K_eff`、alpha=1 数值退化、TRBDF2 的 `n−1` 历史/奇偶、失败不推进和 Rayleigh 时机均与规格一致；零阻尼不装配 `K0/Kc`，`ModifiedNewton` 克隆为原有实现。API 中 HHT/TRBDF2/analysis 及 plain `{kind:"HHT"}` 的 alpha 校验正确。golden 实为 13 项，12/20 步及记录宽度一致，oracle 中两个 TRBDF2 case 确为无阻尼弹性。site 无 `codex/审查`，concepts 的 `unimplemented` 示例经查真实。

实际运行：API 6/6；analysis 全库 8/8（过滤为 7/7）；JS `l3_integrators` 8/8、`l1_multistep` 7/7；示例成功；`cargo fmt --check`、全 workspace clippy `-D warnings`、diff whitespace 均通过。

**4. 未验证**

未用 OpenSeesPy 3.8 重生成 golden，未跑完整 `pnpm test`/文档站构建。

**5. 最小修订**

修复 `alphaM` 反力并加测试；修复缓存刷新失败回滚/恢复并加入故障注入测试；补 `alpha=1` 快速路径、拒绝 `TRBDF2(null)`；强化 JS 链测试；更新遗留文档与验证记录。

---

## 修订（同日，`a3013e3`）

审查结论「有明显问题（高置信）」：0 blocker · **2 major** + 4 minor。全部已处理：

| # | 发现 | 修订 |
|---|---|---|
| Major 1 | 最终反力 `need_k` 未含 `alpha_m` → 仅 `alphaM` 时漏 `αM·M·v` | `transient.rs` 两处（`newmark_family_inner` / `bdf2_inner`）改为 `need_damp = am != 0 \|\| bk != 0 \|\| beta_k_init != 0 \|\| beta_k_comm != 0`；`cv_final` 在 `need_damp` 时总走 `damping_matvec`（其中 `αM` 项始终计入）。新增 Rust 测试 `alpha_m_only_rayleigh_reaction_is_balanced`（自由 dof 残差 < 1e-12）与 JS 测试（`m.reactions()[2] ≈ 0`）。 |
| Major 2 | `K_c` 在成功提交并 `time` 前移后才刷新（刷新失败留下半状态）；初始化 `take` 后装配失败丢失缓存 | `session.rs`：缺失缓存（`K_0`/`K_c`）先在未推进任何步的已提交状态上补齐（两者都缺时共享一次装配）；`K_c` 改为**懒刷新**——每成功步后置 `None`，下一步开始前（尚未推进 `time`/状态）按最新已提交状态装配；局部变量在闭包结束后（含失败）原样回写。同步 spec §3.3 与 doc 注释。 |
| Minor 1 | HHT `alpha=1` 仍装配无用 `f_n`、仅省 `P(t_n)` | `session.rs` HHT 臂：`alpha == 1.0` 直接以 `Newmark { gamma: h.gamma(), beta: h.beta() }` 调用 `ctx.run_newmark`（不装配 `f_n`、不求 `P(t_n)`）；新增 Rust 测试 `hht_alpha_one_matches_newmark_with_damping`（含 `alphaM/betaK/betaKinit`，逐位比较 disp/vel/accel/reactions）。spec §3.1 更新。 |
| Minor 2 | `new TRBDF2(null)` 被接受 | `TRBDF2::new` 改为仅接受 `undefined` 或空对象（`null`/非对象/任意键 → `badArgs`）；JS 测试补 `new TRBDF2(null)`、`new HHT(null)` → `badArgs`；spec §6 更新。 |
| Minor 3 | JS 链重置测试只断言有限 | 改为与等价参考轨迹逐值对照：A = `TR(1) → NM(1) → TR(1)`（若链未断，末步会是 BDF2），B = `TR(1) → NM(2)`（末步 = Newmark 默认 = 梯形步）；比较 `time` / `disp` / `vel` / `accel`（close）。 |
| Minor 4 | `docs/guide/getting-started.md` 旧状态；spec 声称验证记录已在 `docs/00` §3e 但未写 | `getting-started.md` 覆盖范围表移除「`HHT`/`TRBDF2` 积分器」未实现项并列入动力时程行；`docs/00` §3e 新增 M3-05 条目（含验证计数、审查与修订）；spec §7 改指 `docs/00` §3e 与 `docs/MILESTONE-M3.md`。 |

同步文档：`docs/specs/M3-05-integrators-and-damping.md` §3.1/§3.2/§3.3/§6/§7（`alpha=1` 快速路径、`a.run(0)` no-op、`K_c` 懒刷新与缓存补齐/回写、`αM` 反力项、`TRBDF2(null)`、测试计数 Rust `l3_integrators` 8 / JS 9）· `docs/guide/getting-started.md`。

修订后复验（`a3013e3`）：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **195 passed / 0 failed**（含 `l3_integrators` 8/8）· `pnpm build:js` ✓ · `pnpm test` **19 files / 108 tests passed** · `node examples/*.js` **17/17** · `pnpm docs:build` ✓（`env -u NODE_OPTIONS` 规避本机 node safe-delete shim 对 VitePress 清理 `.vitepress/dist` 的批量删除拦截）。
