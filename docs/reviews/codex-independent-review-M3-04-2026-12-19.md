# 独立 codex 审查 · M3-04（2026-12-19）

> 审查者：本机 Codex CLI（`codex exec`，`-m auto/deepseek-v4.1-flash`，只读；独立于开发过程）
> 审查范围：基线 `8aa8df3` → HEAD `f5c091a`（M3-04 诊断 · recorder · massMatrix 导出 · 性能）
> `PRE f5c091a dirty=0` · `POST f5c091a dirty=0` · `CODEX_EXIT=0`（审查过程未改动仓库）
> 原文如下（未删改）；文末「修订」节为开发方处理记录。

---

**结论**

**基本正确，有小问题**（置信度：高）。Blocker 0 · Major 0 · Minor 4 · Nit 2。审查开始/结束均为 `HEAD=f5c091a`、`git status --porcelain` 0 项，工作区未被修改。

**问题清单**

- **minor** `crates/feajs-wasm/src/classes.rs:1894`：JS `a.run()` 返回对象只有 `ok/steps/iterations/time`，没有 `norms`；但 `docs/specs/M3-04-diagnostics-recorder-export.md:48` 明确写“`res.iterations` / `res.norms` 是本次 run 的切片”。建议补 `res.norms` 及类型/测试，或删除规范中的承诺。
- **minor** `crates/feajs-wasm/src/classes.rs:1881`：批量 `run(n)` 中途失败时，`?` 在追加历史前返回，导致此前已提交步不计入 `a.iterations()` / `a.testNorms()`。实测第 1 步提交、第 2 步失败后，`a.time=1` 且 recorder 有一条，但诊断历史为空；与 §1“每个成功步”相矛盾（§2.2“run 成功后追加”本身也有歧义）。建议明确按成功步累计并加回归测试。
- **minor** `crates/feajs-api/src/session.rs:602`：静态 `run` 先增加 `self.time`，随后 `assemble_load_vector()?` 可提前失败而不回退时间。以零长度带质量 Truss + `UniformExcitation` 复现：抛 `badArgs` 后 `a.time` 仍变成 1。建议将时间增量纳入异常回滚。
- **minor** `crates/feajs-api/src/session.rs:705`：`massMatrix()` 未校验装配结果有限性。允许的有限参数如 `A=rho=1e308` 会使 `rho*A*L` 溢出，`m.massMatrix()` 返回 `Infinity`，而规范 §1.1 承诺非有限质量返回 `nonFinite`。建议装配后统一检查有限性。
- **nit** `crates/feajs-analysis/src/transient.rs:109`：公开的 `TransientContext` 不记录/检查拓扑、约束、质量变化；`ndof()`（`:134`）未被使用。`Session::run_transient` 路径满足前提，但外部复用时新增节点会被静默遗漏。建议收紧可见性或检验结构签名/移除死方法。
- **nit** `crates/feajs-wasm/Cargo.toml:20`：注释仍称“由 `opt-level=z` 保证”，实际根 `Cargo.toml:35` 已为 `3`。此外 `wasm-opt=false` 是包级配置，会影响所有 release/CI/发布构建，而非仅本机；当前体积达标，但应确认这是长期接受的取舍。

**独立验证**

- `cargo fmt --all --check`、`cargo clippy --workspace --all-targets -- -D warnings`：通过。
- `cargo test --workspace`：**180 passed**。
- `pnpm build:js && pnpm test`：**18 files / 97 tests passed**。
- `node examples/*.js`：**16/16**；`pnpm docs:build`：通过。
- 临时仓库外程序独立对拍 `bandGeneral` / `sparseGeneral` / `fullGeneral`：720 组随机非对称带宽矩阵、5 类奇异矩阵全部通过；残差最大差 `1.78e-15`。
- release 增量重编后 wasm raw 实测 **724,735 B**；串行三次基准：truss **1845/1571/1580 ms**，frame **1309/1292/1259 ms**，全部 `<2000 ms`；`t=1.0000000000000007`、`u_last=-0.49950`。代码确实逐步求解，无作弊证据。
- `response: null` 黑盒验证按默认 `disp` 正常记录；上述批量失败历史与 `time` 问题均已黑盒复现。

**数字核对**

Rust **180**、vitest **18 files / 97 tests**、examples **16**、goldens **15**、wasm raw **724,735 B** 均与 README、§3e、spec 一致；§3e 仍为“M3 收尾中”，M3 里程碑未勾选。除 `res.norms` 一处外，文档与实现对应。

**合规**

未发现 OpenSees 源码复制迹象，新增代码为独立标准算法实现；SPDX 头齐全；新增 JS API 命名均为英文。`site/` 检索 `codex|审查` 为 0；`docs/` 内保留审查记录属约定。非法键、错类型句柄、混用选项、未知枚举基本均显式报错，未发现静默忽略；边界缺口即上述有限值与失败批次语义。

**最小修订清单**

1. 对齐 `res.norms` 的规范与实现。
2. 明确并修复批量失败时的诊断历史语义。
3. 修复静态荷载装配失败的 `time` 回滚。
4. 在 `massMatrix()` 输出前校验有限值。
5. 修正 `TransientContext` 外部复用约定及过时配置注释。

---

## 修订（同日，`eef1e87`）

审查结论「基本正确，有小问题（高置信）」：Blocker 0 · Major 0 · Minor 4 · Nit 2。全部已处理：

| # | 发现 | 修订 |
|---|---|---|
| Minor 1 | `a.run()` 返回对象只有 `ok/steps/iterations/time`，没有 `norms`（spec 却写 `res.norms`） | `Analysis::run` 返回对象补 `norms: number[]`（本次 run 逐 step 切片）；`build.mjs` d.ts 同步；Rust/JS 测试断言 `r3.norms`；guide (`docs/guide/api-analysis.md`、`site/guide/analysis.md`) 的 `RunResult` 表/示例补 `norms` |
| Minor 2 | 批量 `run(n)` 中途失败时，之前已成功步不计入 `a.iterations()` / `a.testNorms()`（与 recorder 不一致） | `Session` 新增 `run_static_with_into` / `run_displacement_control_into` / `run_transient_into` / `run_with_into`（每成功步累积进 `&mut RunStats`，出错时 `total` 保留已成功步、`total.time = self.time`）；原 `run_*` 变为 `Ok(total)` 包装（签名/语义不变）；wasm `Analysis::run` 在 `?` 之前先累计历史 → 中途失败时已成功步入历史、失败步不计。测试：Rust `partial_run_keeps_history_and_matches_recorder`（Steel01 `maxIter=2`：第 3 步 `convergence` → `steps=2`、`iterations=[2,2]`、recorder 2 条、`time=2`）、JS 同名用例 |
| Minor 3 | 静态 `run` 先 `self.time += step_size` 再 `assemble_load_vector()?` → 荷载装配失败时 `time` 已前移（零长度带质量 Truss + `UniformExcitation` 复现） | `run_static_with_into`：先 `load_and_rate(t_new)`（失败则 `time` 不动）再 `self.time = t_new`；求解失败仍 `self.time -= step_size`。测试：Rust `static_load_failure_leaves_time_unchanged`、JS `load-assembly failure leaves time unchanged…`（连续两次失败后 `time` 仍 0） |
| Minor 4 | `massMatrix()` 未校验装配结果有限性（`A=rho=1e308` → `Infinity` 返回；spec 承诺 `nonFinite`） | `Session::mass_matrix()` 装配后检查三元组全部有限 → 否则 `nonFinite("massMatrix: non-finite entry (mass overflow?)")`。测试：Rust `mass_matrix_rejects_non_finite_overflow`、JS 同用例 |
| Nit 1 | `TransientContext` 公开但无结构校验；`ndof()` 死方法 | 删除 `ndof()`；新增 `n_elements` + `run_step` 开头 O(1) 校验（`nodes.len()` / `elements.len()` 变化 → `badArgs("TransientContext: model topology changed …")`）；文档明确「改固定 dof / 质量 / 单元参数不会被发现，须重新 `new()`」。测试：`feajs-analysis` `context_rejects_topology_change` |
| Nit 2 | `feajs-wasm/Cargo.toml` 注释仍写 `opt-level=z`；`wasm-opt=false` 是包级配置（对 CI/发布也生效） | 注释改为「wasm-opt 依赖 binaryen（本机不可达）→ 全局跳过；体积/速度由 opt-level=3 + lto + strip 保证」；spec §3.2/ADR-0002 记录为长期取舍（raw ≈ 708 KB ≤ 1.5 MB；日后要 wasm-opt 可在 CI 装 binaryen 后移除该字段） |

同步文档：`docs/specs/M3-04-diagnostics-recorder-export.md`（§1 `a.run` 结果含 `norms`、§1.1 `massMatrix` 溢出→`nonFinite`、§2.2 按成功步累积/批量失败语义、§3.2 TransientContext 防护与 wasm-opt 全局性、§4 测试 7+7+1 / JS 6 / **Rust 184 · vitest 18 files / 99 tests**、§6 局限）、`docs/guide/api-analysis.md`、`site/guide/analysis.md`（不含 codex 字样）、README / `docs/00` §3e 计数。

修订后复验（`eef1e87`）：`cargo fmt --all --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **184 passed / 0 failed** · `pnpm build:js` ✓ · `pnpm test` **18 files / 99 tests** · `node examples/*.js` **16/16** · `CODEBUDDY_SAFE_DELETE_BULK_THRESHOLD=100000 pnpm docs:build` ✓。
