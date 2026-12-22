# M7-13（多节点/多 dof 向量 recorder）独立 codex 审查报告（2026-12-22）

- 审查对象：M7-13（`docs/02` §M7 优先级 4 余项第二批），基线 `dd57218`（`7bc0cc1` → `dd57218`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=dd57218 dirty=0` · `POST HEAD=dd57218 dirty=0` · `CODEX_EXIT=0`
- 存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_13_{prompt.md,out.txt,meta.txt}`、`M7_13_review_final.md`
- 范围：`crates/feajs-api/src/{session.rs,model_io.rs}` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js` facade/d.ts/dist（release，raw 1,398,087 B / Node zlib gzip-9 479,598 B）· `crates/feajs-api/tests/m7_recorder_vector.rs` · `tests/js/m7_recorder_vector.test.ts` · `examples/vector_recorder.js` · `docs/specs/M7-13-vector-recorder.md` 等。

## 审查结论（codex 原文）

**通过，0 Blocker / 0 Major / 2 Minor / 0 Nit。** 功能、通道布局、校验、快照兼容与续算均通过独立验证，剩余问题仅在文档收口。`PRE HEAD=dd57218 dirty=0`；`POST HEAD=dd57218 dirty=0`。

### Minor（2）

1. **gzip 口径混用并残留旧值**：实测 `pnpm --filter feajs-web check:budget`（Node zlib `gzipSync` level 9）为 **479,598 B**、余量 **32,402 B（≈6.33%）**；CLI `gzip -9 -c` 为 478,737 B、余量 33,263 B（≈6.50%）。`docs/specs/M7-13-vector-recorder.md:223` 区分正确，但 `README.md:3,70`、`docs/MILESTONE-M7.md:322,493,559`、`docs/00:4,690,721,734`、`docs/02:748` 把 CLI 数值写成主值且部分误标为「Node zlib」；`docs/MILESTONE-M7.md:497` 残留 M7-12 的 476,743 B 旧值。建议统一为 Node zlib 预算口径并删除残留。
2. **交付提交号仍为占位**：`README.md:3`、`docs/00:4,12,690,721,734`、`docs/02:748`、`docs/MILESTONE-M7.md:322,580` 仍写「提交占位「父代理验收后提交」」，HEAD 已是 `dd57218`；建议回填。

### 独立验证

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **605 passed / 0 failed / 2 ignored**（`m7_recorder_vector` 13 项全过）。
- Rust 新测试：`width_and_channel_layout_non_sorted_match_scalars`、`duplicate_nodes_and_dofs_repeat_channels`、`four_responses_transient_match_scalar_per_channel`、`vector_recorder_on_imposed_motion_and_equal_dof_models`、`every_combinations_vector_static_and_transient`、`run_one_by_one_matches_run_n_and_run_zero_is_noop`、`failed_step_does_not_record_or_advance_vector_phase`、`validation_and_envelope_unsupported`、`snapshot_roundtrip_and_resume_static_every_two_bitwise`、`snapshot_roundtrip_and_resume_transient_every_two_bitwise`、`old_snapshot_without_node_set_or_timing_fields_is_compatible`、`malformed_node_set_json_rejected`、`malformed_node_set_binary_rejected`。
- 既有 `m7_recorders`、`m7_recorder_sampling`、`l3_envelope_export` 改动仅为 `RecorderSpec` 不再 `Copy` 的 `.clone()`/借用适配，未改弱断言。
- `pnpm test` **42 files / 342 tests**（新增 JS 16 项）；`node examples/*.js` **40/40**（`vector_recorder.js` 34/34 checks）。
- 独立 scratch **1,262 checks / 0 failures**：布局与标量对照 339；参数/错误矩阵 220；快照往返、畸形 JSON/二进制（重算 FNV-1a-32）178；约束/`imposedMotion`/`TwoNodeLink` 共存 70；五积分器 455（Newmark/HHT/TRBDF2/GA/Explicit 四响应逐通道逐位匹配标量 recorder，`every=2` 过滤、`width`、`length`、相位、`toCSV`）。
- 附带既有语义观察（非缺陷）：跨模型同 tag 的 `Node` 句柄按 tag 接受；缺失 tag 报 `notFound`；Rust 规格校验先于 `every`，JS 对「缺失节点 + `every=0`」先报 `every`（与既有标量一致），越界 dof 先于 `every`。
- `site` 内部词 0 命中；golden 24 / `docs/images` / `docs/reviews` 未改；无依赖 diff；`git diff --check` 无输出。
- 未验证（只读约束）：未跑构建/E2E/docs:build；未从旧提交实际构建快照（通过静态比对/剥离新增字段重建旧快照验证兼容）；未重建 wasm（读取现有 dist）；clean-room 过程无法由仓库证明（无新依赖）。

## 处理与修订记录（2026-12-22）

**处理：2 Minor 全部修订（审查已通过）。**

1. **Minor 1（gzip 口径）**：全仓统一为 Node zlib 预算口径 **479,598 B / 余量 32,402 B ≈6.3%**；`docs/MILESTONE-M7.md` 修正 +7,175 / +2,855 B 与「Node zlib 预算口径 479,598 B」；CLI `gzip -9 -c` 478,737 B 仅保留为工具对比并注明；删除 M7-12 旧值残留；spec §验证行改写为预算口径为主。
2. **Minor 2（提交占位）**：回填 `dd57218` + 审查结论（`README.md`、`docs/00` §3w/头部/进度、`docs/MILESTONE-M7.md`、`docs/02`）。
3. **可选**：spec 补错误优先级/句柄语义说明。

### 修订后复验（父代理实测，2026-12-22）

- 文档修订（无代码改动）：`pnpm docs:build` ✓；`site/` 无 `codex`/`审查`/`M[0-9]-`；代码/测试状态与 `dd57218` 相同（605 Rust / 42·342 / 40 examples / E2E 11 / wasm raw 1,398,087 B / Node zlib gzip-9 479,598 B 余量 32,402 B ≈6.3%）。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-13-2026-12-22.md`；审查修订提交 ``（`M7-13 审查修订`，紧随 `dd57218`）。
