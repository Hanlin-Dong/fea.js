# M7-12（recorder 采样定时器 `every`）独立 codex 审查报告（2026-12-22）

- 审查对象：M7-12（`docs/02` §M7 优先级 4 余项第一批），基线 `5b78850`（`c133250` → `5b78850`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=5b78850 dirty=0` · `POST HEAD=5b78850 dirty=0` · `CODEX_EXIT=0`
- 存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_12_{prompt.md,out.txt,meta.txt}`、`M7_12_review_final.md`
- 范围：`crates/feajs-api/src/{session.rs,model_io.rs,lib.rs}` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js` facade/d.ts/dist（release，raw 1,390,851 B / gzip-9 476,761 B）· `crates/feajs-api/tests/m7_recorder_sampling.rs` · `tests/js/m7_recorder_sampling.test.ts` · `examples/recorder_sampling.js` · `docs/specs/{M7-12-recorder-sampling.md,M7-07-recorders-snapshot.md,M6-5-save-restore.md}` · `docs/MILESTONE-M7.md`、`docs/00` §3v、`docs/02`、`README.md`、guide/site。

## 审查结论（codex 原文）

- **审查通过：未发现 blocker 或 major；核心行为、快照相位、校验和预算均正确，剩余问题仅为文档同步及少量兼容性、测试覆盖 nit。**
- `PRE HEAD=5b78850 dirty=0`、`POST HEAD=5b78850 dirty=0`。

### Minor（3）

1. 提交占位未回填：`README.md:3`、`docs/00:4,12,718`、`docs/MILESTONE-M7.md:12,546` 仍写「提交占位「父代理验收后提交」」，当前 HEAD 已是 `5b78850`。
2. `README.md:69` 里程碑索引仍是 M7-11 数字（Rust 575 / 40·313 / examples 38、wasm 1,388,308 / 475,823 B），并把「采样定时器」列为剩余 backlog，与 `README.md:3` 及实跑 `592 / 41·326 / 39 / 1,390,851 / 476,761 B` 冲突。
3. `docs/specs/M7-07-recorders-snapshot.md:29` 仍把采样定时器列为不在范围；`:130` `RecorderOptions` 示例无 `every`；`:149` JSON 示例无 `every`/`stepsSinceRecord`，与文件顶部 `:8`、`:163` 的 M7-12 关联说明不一致。

### Nit（3）

- JS 多错误并存时校验顺序与 Rust 不一致：`classes.rs:1625` 先解析 `every` 再解析节点/元素规格，而 spec `:95` 约定 Rust 先校验规格；实测 `{node, dof:"bogus", every:0}` 返回 `every` 的 `badArgs`，`every: NaN` 返回 `nonFinite`（失败均不改状态）。
- 公开结构体字面量兼容性：`session.rs:338` `Recorder` 与 `:352` `Envelope` 新增公开字段；`RecorderSpec`/`add_recorder`/`add_envelope_recorder`/`Envelope::new` 保持兼容，但外部直接用结构体字面量构造 `Recorder`/`Envelope` 会编译失败；建议在兼容性限制中明确。
- 正式测试对次要路径锁定可加强：`m7_recorder_sampling.rs:273` 只直接覆盖 `DisplacementControl`/`ArcLength`/`MinUnbalDispNorm`，未在正式 Rust 测试中直接列 HHT/TRBDF2/GA/Explicit；`:412` 失败步只测静力；JS `:150`/`:592` 未直接锁定 `every>1` 的 `toCSV()`、`component + every` 或 transient `run(0)`（独立 scratch 探针已全部验证通过）。

### 独立验证数字

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **592 passed / 0 failed / 2 ignored**（575 基线 + `m7_recorder_sampling.rs` 17）；`cargo test -p feajs-api --test m7_recorder_sampling -- --nocapture` **17 passed**；`pnpm test` **41 files / 326 tests**；`node examples/*.js` **39/39**（`recorder_sampling.js` 24/24 checks）；`check:budget` ✓ raw **1,390,851 B** / gzip-9 **476,761 B**（raw 余量 182,013 B；gzip 余量 35,239 B ≈6.883%）；`site/` 内部词 0 命中；25 个文件变更；golden 24 / `docs/reviews` / `docs/images` 未改；无依赖变更。
- Rust scratch 探针 **11/11**：静态 4 积分器、transient 5 积分器、静力及 transient 失败步、JSON/二进制奇偶 cut 续算、旧快照、畸形 JSON **56** 例、畸形二进制 **36** 例、Envelope 并列/NaN、空包络/相位和 API 边界。
- JS scratch 探针 **10/10**：`every=1` 默认逐位一致、9 条积分路径过滤参考、`toCSV()`、`component/field + every`、共享 spec、`run(0)`、多 recorder 独立、静态/transient 奇偶快照续算、旧快照及 **54** 例畸形 JSON；参数矩阵含 `0/-0/-1/1.5/2^32/2^53/1e100/string/bool/object/array/BigInt` 与 `NaN/±Infinity`。
- 快照与兼容性：旧 JSON/二进制缺字段默认 `1/0`，重新输出补写新字段；新格式往返逐字节一致。`RecorderSpec` 未改，既有构造 helper 默认 `every=1`；`every`/`stepsSinceRecord` 的 wasm32 溢出路径经 `to_usize` + `u32::MAX` 上界保护。
- 未验证（只读约束）：未重建 dist/网站、未跑 docs:build/Web build/E2E；未复跑浏览器 E2E；未验证「新快照交给旧版解析器」的向后读取方向（spec 只保证旧快照由新版本读取的向前兼容）。

## 处理与修订记录（2026-12-22）

**处理：3 Minor + 3 Nit 全部处理（审查已通过，无 Major/Blocker）。**

1. **Minor 1**：回填 `5b78850` + 审查结论（`README.md`、`docs/00` §3v/头部/进度、`docs/MILESTONE-M7.md`、`docs/02`、spec §审查与修订）；`docs/MILESTONE-M7.md` 标题/日期更新为含优先级 11 第一批 + 优先级 4 余项第一批、2026-12-22。
2. **Minor 2**：`README.md` 里程碑索引更新为 M7-12 数字与交付清单（recorder 采样定时器 every），剩余 backlog 移除「采样定时器」。
3. **Minor 3**：`docs/specs/M7-07-recorders-snapshot.md` 的 `RecorderOptions`/JSON 示例补 `every`/`stepsSinceRecord`，范围措辞同步。
4. **Nit 1**：JS `parse_recorder_spec` 先校验规格后解析 `every`（`classes.rs`），与 Rust 校验顺序一致。
5. **Nit 2**：spec 兼容性限制写明 `Recorder`/`Envelope` 新增公开字段（结构体字面量需显式填写）而 `RecorderSpec`/`add_*`/`Envelope::new` 保持兼容。
6. **Nit 3**：其余积分器/transient 失败步/`toCSV()`/`component + every`/`run(0)` 由独立探针覆盖；正式测试后续可补（spec 已注明）。

### 修订后复验（父代理实测，2026-12-22）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **592 passed / 0 failed / 2 ignored** · `pnpm test` **41 files / 326 tests** · examples **39/39**（`recorder_sampling.js` 24/24）· `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,390,912 B** / gzip-9 **476,743 B**（预算 1,572,864 / 512,000 B；gzip 余量 35,257 B ≈6.9%）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**（3.0 min）。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-12-2026-12-22.md`；审查修订提交 ``（`M7-12 审查修订`，紧随 `5b78850`）。
