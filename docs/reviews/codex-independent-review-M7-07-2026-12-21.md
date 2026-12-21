# M7-07（recorder 更多类型 + save/restore 保留 recorder/envelope）独立 codex 审查报告（2026-12-21）

- 审查对象：M7-07（`docs/02` §M7 优先级 4），基线 `46c2153`（`a624787` → `46c2153`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=46c2153 dirty=0` · `POST HEAD=46c2153 dirty=0` · `CODEX_EXIT=0`
- prompt / 输出 / 终段存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_07_{prompt.md,out.txt,meta.txt}`、`M7_07_review_final.md`
- 审查范围：`crates/feajs-api/src/{session.rs,model_io.rs,lib.rs}` · `crates/feajs-api/tests/{m7_recorders.rs,m6_5_save_restore.rs}` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js` facade/d.ts/dist · `tests/js/{m7_recorders.test.ts,m6_5_save_restore.test.ts}` · `examples/recorders_snapshot.js` · 文档（`docs/specs/{M7-07-recorders-snapshot.md,M6-5-save-restore.md}`、`docs/MILESTONE-M7.md`、`docs/00` §3q、README、guide/site）。

## 审查结论（codex 原文）

**不通过（需修订）：M7-07 主功能、快照往返/续跑、全量测试与体积预算均通过，但旧 `ElementAxial` 在不支持轴向力元素上的错误码发生兼容回归（1 项 Major），另有校验与文档同步问题。** `PRE HEAD=46c2153 dirty=0`；`POST HEAD=46c2153 dirty=0`。

### Major（1）

- **旧 `ElementAxial` 在不支持轴向力的元素上错误码回归**（`session.rs:1346`）：旧 `RecorderSpec::ElementAxial` 现统一送入 `validate_element_field`，不支持轴向力的元素由基线 `a624787` 的 `unimplemented` 变为 `badArgs`。基线 `validate_recorder_spec` 调 `self.axial_force(*element)?`；`Session::axial_force`（`session.rs:2226`）仍返回 `Unimplemented("element {tag} ({type}) has no axialForce")`。复现：`FourNodeQuad` / `ZeroLengthSection` 的 `m.recorder({ element, field: "axialForce" })` 返回 `badArgs`，而 `el.axialForce()` 仍 `unimplemented`；与 spec `:18,:91`、MILESTONE `:376`「旧行为/错误码不变」冲突。建议保留旧 `unimplemented` 与消息。

### Minor（6）

1. **`check_envelope_fields` 不校验包络时刻自洽**（`model_io.rs:1204`）：显式丢弃 `max_time/min_time/abs_max_time` 未校验；复现把合法快照 `maxTime=99, absMaxTime=77` 仍接受并原样重发；若 `absMax==max/min` 时刻可矛盾。建议校验 `absMaxTime` 与 `maxTime/minTime` 关系（含并列首次规则），或 spec 明确「不做交叉校验」。
2. **能力表把 `ZeroLengthSection` 列为支持 `axialForce`**（spec `:57,:73`）：实际 `zero_length_section.rs:202` 只实现 `basic_force`/`basic_deformation`，`axial_force()` 默认 None；`docs/guide/api-elements.md:450` 已正确写不支持。请修正表项。
3. **过时注释/支持矩阵**：`classes.rs:95`、dist `feajs_wasm.d.ts:726` 注释仍称 `m.toJSON()` 遇 recorder/自定义对象返回 `unimplemented`（实际仅自定义/插件与 `uniformExcitation` 仍拒绝）；`docs/02:507` 仍列 recorders/envelopes 不支持；`docs/guide/README.md:20` 覆盖范围漏 M7-07。请同步注释、d.ts、支持矩阵。
4. **±Infinity 语义文档与实现不一致**：spec `:162,:177` 笼统写 envelope 极值/时刻支持 `"Infinity"`/`"-Infinity"`，但 `model_io.rs:1198` 要求 `count>0` 的包络六字段全有限或全 NaN，`count>0` 且极值 `±Infinity` 会被 `badArgs`。建议明确（recorder 样本可 ±Infinity；envelope 仅全 NaN 或全有限，±Infinity 拒绝）或实现支持并改校验/测试。
5. **spec 未写 `ShellMITC4` 的 stress/strain 分量顺序**（spec `:252`）：仅写了 2D/3D 连续体；`docs/guide/api-elements.md:455` 已有 `[N11,N22,N12,M11,M22,M12]`/`[ε11,ε22,γ12,κ11,κ22,κ12]`；请补入 spec。
6. **文档状态仍写「提交占位/父代理验收后提交」**：`docs/00:4`、`README.md:3`、`docs/MILESTONE-M7.md:8`、spec `:8,:264`、`docs/02:748`、`docs/00:634`；`docs/specs/M6-5-save-restore.md:3,:330` 仍称 M6.5 修订「当前工作树、待父代理提交」；建议回填实际提交/审查状态或标为历史记录。

### Nit（3）

- **`docs/00:603`** 写偏差见 spec §7，但该 spec 只有 §1–§6；应改为 §6。
- **`component: null` 与节点选项 `null` 语义**：`convert.rs:20`/`classes.rs:1309` 将 `null` 视同缺省；节点 `{ node, dof, component: null }` 被接受，元素 `component: null` 默认 0。请文档明确 `null` 语义或按键存在性严格拒绝，并测试。
- **缺少正式回归**：`ForceBeamColumn2D` recorder、记录期响应变短→NaN、恢复后新增 recorder/envelope 索引追加、非单调 `times` 往返、旧 `ElementAxial` 对不支持元素错误码（独立 probe 已覆盖前四项）建议固化进 Rust/JS 测试。

## 独立验证（codex 实测）

- `git diff --check a624787..46c2153` 退出 0；`git status` 干净；`cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **477 passed / 0 failed / 2 ignored**（467 + `m7_recorders.rs` 10）；`cargo test -p feajs-api --test m7_recorders -- --nocapture` **10 passed**。
- 10 项新测试：`beam_fields_match_element_queries`、`legacy_axial_spec_and_canonicalization`、`envelope_tracks_new_fields_and_nan_policy`、`binary_recorder_malformation_is_rejected`、`snapshot_nan_infinity_values_and_envelopes_roundtrip`、`old_snapshots_without_recorder_fields_are_compatible`、`stress_and_strain_fields_match_element_queries`、`unsupported_fields_and_component_overflow_are_rejected_at_creation`、`snapshot_preserves_history_and_resume_matches_continuous`、`malformed_recorder_and_envelope_snapshots_are_rejected`。
- `m6_5_save_restore.rs` **24 passed**（旧 recorder/envelope `unimplemented` 断言已改往返支持；`uniformExcitation`/自定义对象拒绝断言保留）；`pnpm test` **36 files / 255 tests**；examples **34/34**（`recorders_snapshot.js` 35/35 checks；frame json 4380 chars / binary 2955 bytes / recorders 6 / envelopes 2；quad json 7277 / binary 5420 / recorders 3 / envelopes 1；resumed JSON/binary 与 continuous 逐字节一致）。
- `check:budget` ✓ raw **1,315,954 B** / gzip-9 **452,940 B**（余量 raw 256,910 B、gzip 59,060 B ≈11.5%）；site 内部词 grep 0；新文件已入库；无依赖/golden 变更。
- 独立 scratch：`ForceBeamColumn2D` basic/basicDeformation/section/sectionDeformation 长度 `3/3/6/6` 与 `ElementRef` 0 mismatch；恢复后新增 recorder/envelope 索引正确（`oldTimes=[1,2,3]`、`newTimes=[3]`、`envCount=1`）；非单调 `times=[2,1,0.5,3]` 往返稳定；空/全 NaN/负 `absMax` 包络稳定；26/26 畸形 JSON 变异 `badArgs`；重复顶层键 `io`。
- 未验证（只读约束）：未重跑构建/E2E/docs:build/plugins/wasm target/oracle；未动态验证记录期响应变短→NaN 路径（静态阅读 + 快照 NaN 往返）；未动态验证瞬态 recorder 时序、插件/自定义元素 M6.5 拒绝（依赖既有测试）。

## 处理与修订记录（2026-12-21）

**处理：1 Major + 6 Minor + 3 Nit 全部修订。**

1. **Major（旧 `ElementAxial` 错误码）**：旧 `{element, field:"axialForce"}` 路径恢复基线行为——不支持轴向力元素（`FourNodeQuad`/`ZeroLengthSection` 等）返回 `unimplemented("element {tag} ({type}) has no axialForce")`（与 `el.axialForce()` 一致）；新显式字段路径按文档 `badArgs`；补 Rust/JS 回归（`FeaError.code === "unimplemented"`）。
2. **Minor 1（Envelope 时刻自洽）**：`fromJSON`/`loadBinary` 校验 `count==0` → 六字段全 NaN；`count>0` → 六字段有限且 `absMax==max ⇒ absMaxTime==maxTime`、`absMax==min ⇒ absMaxTime==minTime`、`max==min ⇒ maxTime==minTime`；矛盾 → `badArgs`；补畸形时刻回归与 spec 说明（并列首次规则）。
3. **Minor 2**：能力表删除 `ZeroLengthSection` 的 `axialForce` 声明（并核对其它表项）。
4. **Minor 3**：`classes.rs` 注释、`build.mjs` 生成 d.ts 模板（重建 dist 后 `feajs_wasm.d.ts` 同步）、`docs/02` 支持矩阵、`docs/guide/README.md` 覆盖范围更新。
5. **Minor 4**：spec 明确 recorder 样本值可编码 ±Infinity；envelope 仅全 NaN（`count=0`）或全有限（`count>0`），`count>0` 的 ±Infinity 拒绝并测试。
6. **Minor 5**：spec 增补 `ShellMITC4` 4 GP×6 分量顺序。
7. **Minor 6**：文档状态回填 `46c2153` + 审查结论（不通过 0 Blocker/1 Major/6 Minor/3 Nit → 修订）+ 修订记录/新计数/体积；M6.5 spec 历史状态标注/回填。
8. **Nit**：`docs/00` §7→§6；`component: null`/节点 `null` 明确视同缺省并测试；补 `ForceBeamColumn2D` recorder、响应变短→NaN、恢复后新增 recorder/envelope 索引追加、非单调 `times`、旧 `ElementAxial` 错误码正式回归。

### 修订后复验（父代理实测，2026-12-21）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **483 passed / 0 failed / 2 ignored** · `pnpm test` **36 files / 261 tests** · examples **34/34** · `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,316,507 B** / gzip-9 **452,994 B**（预算 1,572,864 / 512,000 B；gzip 余量 59,006 B ≈11.5%）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**（2.9 min）。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-07-2026-12-21.md`；审查修订提交 `101e4b9`（`M7-07 审查修订`，紧随 `46c2153`）。
