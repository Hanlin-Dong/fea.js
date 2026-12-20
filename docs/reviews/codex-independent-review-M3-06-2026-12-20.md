# 独立 codex 审查 · M3-06（2026-12-20）

> 审查者：本机 Codex CLI（`codex exec`，`-m auto/deepseek-v4.1-flash`，只读约定；独立于开发过程）
> 审查范围：`3168917`（M3-06：`EnvelopeRecorder` + 二进制矩阵导出）→ 修订 `230ddf7`
> `PRE 3168917 dirty=0` · `POST 3168917 dirty=0` · `CODEX_EXIT=0`（审查过程未改动仓库）
> 原文如下（未删改）；文末「修订」节为开发方处理记录。

---

**结论**

基本正确，有小问题（置信度高）。`Envelope` 语义正确（`session.rs:198`）；静态/位移控制/时程均仅在成功后记录（`session.rs:729`、`session.rs:1131`、`session.rs:1234`）；二进制布局、溢出与 `nonFinite` 校验正确；wasm 行为及导出基本一致；测试真实有效；文档仅 README 有残留；提交范围合规。

**问题清单**

- `major`：d.ts 重载与运行时不一致。`packages/fea.js/scripts/build.mjs:201`、`:207` 使 `systemMatrix({})`、`{binary:false}` 及 `massMatrix({binary:false})` 推导为 `MatrixCOO | ArrayBuffer`，因此 `tests/js/l3_envelope_export.test.ts:159`、`:181` 的 `.values/.n` 在类型检查下报错。增加 `{binary?: false}: MatrixCOO` 重载即可。
- `minor`：`{binary:null}` 经 `crates/feajs-wasm/src/convert.rs:20` 被当作缺键，最终返回 COO；与“`binary` 非布尔 → `badArgs`”不符。顶层 `null` 也被接受（`crates/feajs-wasm/src/classes.rs:2095`），建议明确并测试。
- `minor`：`docs/guide/README.md:20` 仍称 `recorder` 将在后续里程碑加入；`:18` 的当前覆盖清单也未列 `envelopeRecorder`/二进制导出，应清理。
- `nit`：`crates/feajs-api/tests/l3_envelope_export.rs:191` 的模运算恒为真；真实偏移检查已在 `:39`，应删除这些无意义断言。

**独立验证**

`cargo test -p feajs-api --test l3_envelope_export` 5/5，`l3_diagnostics` 7/7；现有 dist 上 JS 测试 4/4；示例输出 `K: n=4, nnz=4, 72B`、`M: 24B`。运行态探针确认各参数分支。起止 `HEAD=316891755c4a8608c2175a78b8516fc0d11e7531`，`git status --porcelain` 均为空。

**未验证**

未跑全 workspace、全 JS 套件、浏览器 wasm、docs 构建；仓库无 TypeScript，未实跑 `tsc`。

**最小修订**

修正 d.ts 的 false/缺省重载；处理并测试 `null` 边界；更新 README；删除恒真断言。

---

## 修订（同日，`230ddf7`）

审查结论「基本正确，有小问题（高置信）」：0 blocker · 1 major + 2 minor + 1 nit（按审查分级）。全部已处理：

| # | 发现 | 修订 |
|---|---|---|
| Major（d.ts 重载） | `systemMatrix({})` / `{binary:false}` / `massMatrix({binary:false})` 推导为 `MatrixCOO \| ArrayBuffer`，JS 测试 `.values/.n` 类型报错 | `build.mjs` d.ts 补 `opts: { binary?: false }: MatrixCOO` 重载（`systemMatrix` / `massMatrix` 各一），`{ binary: true }` 重载在前；`{ binary?: boolean }` 泛化重载保留给动态布尔变量。 |
| Minor（null 边界） | `{binary: null}` 被 `get_prop` 视作缺键（返回 COO），与「非布尔 → badArgs」不符；顶层 `null` 也被接受 | `parse_binary_flag` 改用 `Reflect::has` + `Reflect::get`：`{ binary: undefined }` 视为缺省；`{ binary: null }` 等非布尔 → `badArgs`；顶层 `undefined`/`null` 明确视为「无选项」（COO）。spec §2 校验条目更新；JS 测试新增 `{binary:null}` → `badArgs`、`{binary:undefined}` / 顶层 `null` → COO 断言。 |
| Minor（README 旧状态） | `docs/guide/README.md` 覆盖清单未列 `envelopeRecorder`/二进制导出，且仍称 `recorder` 后续加入 | 覆盖清单补 `envelopeRecorder` 与二进制矩阵导出；删除「recorder 后续加入」旧句（改为连续体 / JSON / 插件）；去掉过期 `M2+`/`M3+` 标注说明。 |
| Nit（恒真断言） | `l3_envelope_export.rs` 末尾三条 `… % 4 == 0` 恒真 | 删除（真实偏移检查在 `check_coo_bytes` 内）。 |

修订后复验（`230ddf7`）：`cargo fmt --all --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **200 passed / 0 failed** · `pnpm build:js` ✓ · `pnpm test` **20 files / 112 tests passed** · `pnpm docs:build` ✓。
