# M3-08 独立 codex 审查报告（2026-12-20）

- 审查对象：提交 `d6eb877`（M3 遗留清理最后一片：M3-08 wasm 时程性能优化）
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），**只读约定**（不得改动仓库）
- 元信息：`PRE d6eb877 dirty=0` · `POST d6eb877 dirty=0` · `CODEX_EXIT=0` · tokens used 674,992
- prompt / 输出存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M3_08_prompt.md` / `codex_review_M3_08_out.txt`（`codex_review_M3_08_meta.txt` 记 PRE/POST）
- 审查范围：`docs/specs/M3-08-performance.md`、`crates/feajs-core/src/{hash.rs,domain.rs,traits.rs,lib.rs}`、`crates/feajs-analysis/src/{transient.rs,static_analysis.rs}`、`crates/feajs-api/src/session.rs`、`crates/feajs-numerics/src/{banded.rs,solvers.rs,lib.rs}`、`crates/feajs-elements/src/{truss.rs,beam2d.rs,beam3d.rs,disp_beam2d.rs,force_beam2d.rs,zero_length_section.rs}`、`docs/00` §3f、`docs/MILESTONE-M3.md` §5/§7/§10、`docs/specs/M3-04` §6、bench 日志 `scratch/perf_m3_08_{baseline,after}.log`

## 审查结论（codex 原文）

**结论**

基本正确，有小问题（高置信）。未发现 blocker/major；核心数值路径、缓冲复用和 Session 生命周期处理正确，问题集中在 API 说明、失效检测边界和测试独立性。

**问题清单**

- **minor** `crates/feajs-core/src/hash.rs:103`：`FxHashMap` 是固定 hasher 的类型别名，不具备 `HashMap::new()` / `with_capacity()`；仓库内调用均正常，但若承诺构造 API 兼容，应补充构造函数或明确说明。
- **minor** `docs/specs/M3-08-performance.md:3`：声称“不改 API”，实际公开了 `Domain.nodes`/`ElemCtx.nodes` 类型变化（`domain.rs:12`、`traits.rs:13`），`TransientContext::run_*` 改为 `&mut self`（`transient.rs:250`）并新增 `solve_banded_general_into`（`solvers.rs:173`）。应如实列出公开 Rust API 变化。
- **minor** `crates/feajs-analysis/src/transient.rs:545`：`validate_common` 只核对节点/单元数量，同数量替换或“删一个再加一个”不会检测；`Session` 每次 `run` 重建上下文（`session.rs:1129`），当前无陈旧映射风险，但直接复用 `TransientContext` 时限制应说明，或改用 `Domain.stamp`（`domain.rs:21`）。
- **minor** `crates/feajs-numerics/src/solvers.rs:360`：该测试对比的 `solve` 最终也调用 `solve_banded_lu_into`，不是独立旧算法参考；好在 `banded.rs:316` 已直接复刻旧算法并逐位比较。`docs/specs/M3-08-performance.md:40` 所称 EB2D 稀疏乘法逐位锁定也偏强：现有测试只比较同一新实现及容差 golden，建议直接复刻旧 6×6 全乘并用 `to_bits()` 校验。
- **nit** `docs/specs/M3-08-performance.md:55`：写作 “frame 714”，日志最大值为 713。

**独立验证**

已实际运行 `cargo test --workspace`（223/0）、analysis lib（10）、numerics lib（14）、elements lib（43）、`cargo fmt --check`、`cargo clippy --workspace --all-targets -- -D warnings`，均通过。静态核对确认预计算映射按 `BTreeMap` 顺序构建，装配累加/清零/错误传播顺序与旧路径逐位一致，`Scratch` 每步及失败重入无脏状态，banded 的 `band/piv/x` 完整覆盖且校验逻辑一致。

额外用 20,000 组随机有限参数对比 EB2D 旧全乘与新稀疏 `TᵀkT`，差异条目为 0。基准日志与声明一致：基线 truss 2245/1972、frame 1569/1902；优化后 truss 中位 710、frame 中位 649，truss 4/5≤738、frame 全≤713。临时 `wasm-pack --release` 构建 WASM 为 765,685 B；仓库 ignored 的开发构建为 8,183,557 B。`benches/`、`site/` 未改，所有改动 `.rs` 有 SPDX 头，无 tracked 临时文件。

起止 `HEAD` 均为 `d6eb8778dc41ab764e9f6bc012f7e8623a44e364`，起止 `git status --porcelain` 均为空。

**未验证**

未重跑 vitest（21 files/118）、examples（19/19）、goldens（17）及性能基准；未做 WASM 运行时性能复测。以上仅核对现有测试/日志与构建产物。

**最小修订清单**

明确公开 Rust API 变化；spec 中 `714` 改 `713`；补充 EB2D 旧公式直接逐位测试并修正测试独立性表述；按兼容性承诺补充 `FxHashMap` 构造函数或文档说明，并说明/强化 `TransientContext` 失效检测。

## 处理与修订记录（2026-12-20）

实现/性能无需改动（审查确认核心数值路径、缓冲复用、Session 生命周期正确；20,000 组随机参数 EB2D 旧全乘 vs 新稀疏 `TᵀkT` 差异 0）。5 项发现全部处理：

1. **`FxHashMap` 说明**（minor）：`crates/feajs-core/src/hash.rs` 别名文档注明其为 `HashMap<K, V, FxBuildHasher>` 类型别名，不支持 `::new()` / `::with_capacity()`，构造用 `default()` / `with_capacity_and_hasher(n, FxBuildHasher::default())` / `.collect()`；spec 顶部同步说明。
2. **公开 Rust API 变化**（minor）：`docs/specs/M3-08-performance.md` 顶部由「不改 API」改为如实清单：JS/wasm 公共 API/错误码/golden 不变；公开 Rust 源码级变化 = `Domain.nodes` / `ElemCtx.nodes` → `NodeMap = FxHashMap<Tag, Node>`、`TransientContext::run_*` `&self` → `&mut self`、新增 `feajs_core::{FxHasher, FxBuildHasher, FxHashMap, NodeMap}` 与 `feajs_numerics::solve_banded_general_into`。
3. **`TransientContext` 失效检测**（minor）：`TransientContext` 新增 `stamp: u64` 与 `elem_tags: Vec<Tag>`；`validate_common` 校验 `domain.stamp`、`domain.node_order()` 与 `domain.elements.keys()` tag 序列（O(n log n)/次 `run` 调用，不在步内循环）→ 增删节点/单元、**同数量替换/换序** 均 `badArgs`；仍不检测固定 dof/质量/材料/参数变化（文档已写明需重建 ctx）。新增测试 `transient::tests::context_rejects_same_count_topology_swap`（单元 tag 1→2 同数量替换、节点 tag 2→3 同数量替换均拒绝）。
4. **测试独立性与 EB2D 逐位声明**（minor）：`solvers::tests::banded_scratch_matches_solve_bitwise` 更名 `banded_scratch_matches_solve_and_reuse` 并注明其锁定一致性/复用/错误语义（共享 `solve_banded_lu_into`），独立逐位参考由 `banded::tests::optimized_indexing_matches_reference_bitwise`（直接复刻旧 `pos` 算法）提供；新增 `beam2d::tests::sparse_t_kt_matches_full_multiply_bitwise`，测试内直接复刻旧 `kt = k·T` / `Tᵀ·kt` 6×6 全乘 + pdelta 项（4 组：水平 / 倾斜 / pdelta 拉 / pdelta 压），与 `tangent_stiff` 用 `to_bits()` 逐项比较（仅容许 ±0.0 符号差）；spec §3/§6 同步。
5. **nit**：spec §4 与 MILESTONE §5「frame 714」→ `713`。

修订后复验：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **225 passed / 0 failed**（223 + 2 新测）· vitest **21 files / 118 tests** · examples **19/19** · goldens 17 未改 · `pnpm docs:build` ✓；bench 数值不变（本次仅测试/文档/校验加强，数值路径未改）。计数已同步 `docs/specs/M3-08-performance.md`、`docs/00-开发路径.md` §3f、`docs/MILESTONE-M3.md` §10。
