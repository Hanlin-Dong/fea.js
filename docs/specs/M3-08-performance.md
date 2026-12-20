# Spec M3-08 · wasm 动力时程性能优化（1000 dof × 1000 步 Newmark）

> 状态：**已实现（2026-12-20）** —— M3 遗留清理最后一项；**JS / wasm 公共 API、错误码、golden 数值不变**（输出逐位等价）。公开 **Rust 源码级变化**（诚实清单）：`Domain.nodes` / `ElemCtx.nodes` 类型 `HashMap<Tag, Node>` → `NodeMap = FxHashMap<Tag, Node>`（`feajs-core`；`Domain.nodes` 为 pub 字段）· `TransientContext::run_step/run_newmark/run_hht/run_tr_trap/run_tr_bdf2` 等 `&self` → `&mut self`（复用内部缓冲）· 新增公开项 `feajs_core::{FxHasher, FxBuildHasher, FxHashMap, NodeMap}`、`feajs_numerics::solve_banded_general_into`；`FxHashMap` 是类型别名（不支持 `::new()` / `::with_capacity()`，用 `default()` / `with_capacity_and_hasher(n, FxBuildHasher::default())` / `.collect()`）。
> 验证：Rust `225` passed（+8 新测：`feajs-core` FxHash 1 · `feajs-numerics` 带状 LU 逐位参考 1 + 复用缓冲 1 · `feajs-elements` EB2D 稀疏 `TᵀkT` 旧全乘逐位 1 · `feajs-analysis` fast 装配逐位 1 + 元素增加拓扑校验 1 + 同数量拓扑替换校验 1 · `feajs-api` `load_p_into` 逐位 1）· vitest `21 files / 118` · examples `19/19` · `cargo fmt --check` / `clippy -D warnings` ✓ · `pnpm docs:build` ✓；基准 `benches/perf_m3.mjs`（wasm release）。

---

## 1. 问题与基线

M3-04 后 `benches/perf_m3.mjs`（wasm release，Node 22 / V8 单线程，`bandGeneral` + `Linear` + `UniformExcitation Constant`）实测：
**truss 1000 dof × 1000 步 1556–1627 ms**（审查复测 1571–1845 ms）、**frame 1002 dof 1208–1409 ms**（审查 1259–1309 ms）：
门限 < 2 s 已过，但目标 < 1 s 未达。M3-04 spec §6 的下一步方向：节点位置数组 / 单元 dof 索引缓存 / 更快哈希 / 免每迭代分配 / 求解器复用。

M3-08 当日同机复测基线（工作树 `e5d48e8`，日志 `scratch/perf_m3_08_baseline.log`，机器负载波动明显）：truss **2245 / 1972 ms**、frame **1569 / 1902 ms**。

热点分解（原生 release 剖析 + 临时基准，仅用于定位）：
1. 每步 `Session::load_and_rate` 重建 `node_order` / `pos` / 均匀激励预乘 `w = M·r`（每步重复装配质量矩阵）；单独跑 1000 次约 130–230 ms（truss）/ 47–72 ms（frame）。
2. `ElemCtx.nodes` / `Domain.nodes` / `pos` 均用 std `HashMap`（SipHash），每单元每步多次 `get(&tag)`；Truss 算术极少，哈希查表占主导。
3. 装配每单元调用 `node_tags()`（`Vec` 分配）并逐 dof 查 `pos`（Truss 6 次/单元/步，EB2D 42 次/单元/步）；`assemble_internal_force` 每单元 `Vector::zeros(nd)` 分配。
4. 每迭代新建 `k_trip` / `f_int` / `trip` / `rhs` / 速度加速度等向量；带状 LU 每次分配 `band`（frame 1002×16 f64 ≈ 128 KB/步）、`piv`、`x`。
5. EB2D `update` 查节点 4 次、`tangent_stiff` 再查 2 次，并用 6×6 全乘 `Tᵀ k T`（432 次乘法/单元/步，T 只有 2 个非零/列）。

## 2. 优化点（全部语义中性）

1. **FxHash（整数键内部热表）** —— `crates/feajs-core/src/hash.rs:1`（`FxHasher` / `FxBuildHasher` / `FxHashMap`）· `crates/feajs-core/src/domain.rs:12`（`pub type NodeMap = FxHashMap<Tag, Node>`、`Domain.nodes: NodeMap`）· `crates/feajs-core/src/traits.rs:13`（`ElemCtx.nodes: &mut NodeMap`）· `feajs-analysis` / `feajs-api` 的 `pos` 改用 `FxHashMap`（`static_analysis.rs`、`transient.rs`、`session.rs`）。只用于 tag / dof 内部整数键，不用于外部不可信输入。
2. **`TransientContext` 预缓存单元全局 dof 映射** —— `crates/feajs-analysis/src/transient.rs:250`（`TransientContext` 新字段 `elem_offsets` / `elem_gmap`）、`:288`（`new` 时按 `domain.elements` 顺序一次算出每元素 dof 索引，并校验 `tags.len()*ndf == num_dof`）；`crates/feajs-analysis/src/static_analysis.rs:113`（`assemble_tangent_and_resisting_map`）、`:168`（`assemble_internal_force_map`）：热路径不调用 `node_tags()`、不查 `pos`、不逐元素虚调用 `num_dof()`；单元顺序与累加顺序不变。
3. **跨步复用工作缓冲** —— `crates/feajs-analysis/src/transient.rs:264`（`Scratch`：`u_n/v_n/a_n/u/acc/vel/wv/upred/vpred/f_int/k_trip/trip/rhs/cv/ma/tmp/du/solver_band/solver_piv`）；`TransientContext` 的 `run_step/run_newmark/run_hht/run_tr_trap/run_tr_bdf2` 取 `&mut self`（：250 文档），`newmark_family_inner`（:740）/`bdf2_inner`（:1054）经复用缓冲装配，无每步/每迭代大 Vec 分配；`k_trip` / `trip` 容量在 `new()` 按 `Σ nd²` 预留。
4. **带状 LU 复用缓冲 + 按行切片索引** —— `crates/feajs-numerics/src/banded.rs:42`（`solve_banded_lu_into`：`band/piv/x` 由调用方复用；行 `i` 的带状块用切片访问，替代每元素 `pos()` 乘法；消元/前代/回代算术顺序不变）；`crates/feajs-numerics/src/solvers.rs:138`（`check_input_and_bandwidth`：校验 + 带宽检测合并单遍）、`:173`（`solve_banded_general_into`，`lib.rs` 导出）；`crates/feajs-analysis/src/transient.rs:715`（`solve_into`：`BandGeneral` 走复用缓冲，其余解法器 / 超带宽回退 `solve`）。
5. **Truss / EB2D 热路径** —— `crates/feajs-elements/src/truss.rs:199`（`update` 一次查两节点完成几何 + 位移，取代 `geometry` + `node_disp` 各两次 `get`）；`crates/feajs-elements/src/beam2d.rs:246`（`update` 一次查两节点并缓存 `length/dir_c/dir_s`）、`:311`（`tangent_stiff` 复用缓存几何，并按 T 的稀疏结构计算 `Tᵀ k T`，求和顺序与原全乘逐位一致）。
6. **荷载段内缓存** —— `crates/feajs-api/src/session.rs:141`（`load_p_into`：只装配 `P(t)`，不分配 `dP/dt`）；`:1129`–`:1141`（`run_transient_integrator_into` 段首算一次 `load_order/load_pos/uniform`，循环内 `:1149` / `:1191` 按 `t` 复用缓冲求值，不再每步重建 order/pos/M）。
7. **循环合并** —— `crates/feajs-analysis/src/transient.rs`：迭代内 `u += Δu` 与 trial 位移写回合并为一次节点遍历（`:957` / `:1222`）；收尾 vel/accel 写回与 reaction 写回合并（`:1032` / `:1292`）；`gather_committed_into` 写入复用缓冲。

> 未做（按任务约定）：`Domain.nodes` 改「按位置存节点（`Vec<Node>` + tag→idx 表）」——会破公开字段/测试，风险高，留后续。`TransientContext` 拓扑校验（修订后）：核对 `domain.stamp`、`domain.node_order()` 与 `domain.elements.keys()` 的 tag 序列（O(n log n)/次 `run` 调用，不在步内循环；增删节点/单元或**同数量替换/换序** → `badArgs`）；仍不检测固定 dof / 质量 / 材料 / 单元参数变化（需重建 ctx）。

## 3. 数值等价

- 所有优化保持单元顺序（`BTreeMap` tag 升序）、dof 顺序、累加顺序与浮点运算顺序；fast 装配与旧装配用 `to_bits()` 逐位比较锁定（`transient::tests::fast_assembly_matches_reference_bitwise`，覆盖 2D Truss 链与倾斜 EB2D 链；`assemble_tangent_and_resisting_map`/`assemble_internal_force_map` vs 旧函数）。
- 带状 LU 按行切片改写与旧 `pos` 实现用参考函数逐位比较（`banded::tests::optimized_indexing_matches_reference_bitwise`：三对角、零对角换行、混合随机带宽 6 组；参考函数直接复刻旧 `pos` 算法，是独立逐位参考）；`solvers::tests::banded_scratch_matches_solve_and_reuse` 锁定 `solve_banded_general_into` 与 `solve` 结果一致、缓冲复用与错误语义（两者共享 `solve_banded_lu_into`，不是独立算法参考）。
- `load_p_into` 与 `load_vectors` 的 `P(t)` 部分逐位一致（`session::tests::load_p_into_matches_load_vectors_bitwise`，含 Plain Linear + UniformExcitation Constant）。
- EB2D 稀疏 `Tᵀ k T` 与旧全乘逐位一致：`beam2d::tests::sparse_t_kt_matches_full_multiply_bitwise` 在测试内直接复刻旧 6×6 全乘公式（`kt = k·T`、`Tᵀ·kt` + pdelta 项；4 组：水平 / 倾斜 / pdelta 拉 / pdelta 压）并用 `to_bits()` 与 `tangent_stiff` 逐项比较（仅容许 `±0.0` 符号差）；golden `L2_*` / `L3_*` 全过。
- 全部既有 golden / 集成测试未改数值、未删测试。

## 4. 结果（wasm release，Node 22.22.2 / V8，本机 Windows 10，单线程）

命令：`env -u NODE_OPTIONS pnpm --filter fea.js build:release` → `node benches/perf_m3.mjs`。

| 基准 | M3-04 基线（spec） | M3-08 当日基线（2 次） | M3-08 优化后（5 次） | 提升（中位） |
|---|---|---|---|---|
| `truss` 1000 dof × 1000 步 | 1556–1627 ms | 1972–2245 ms | **697, 710, 701, 738, 946 ms**（中位 **710 ms**，4/5 ≤ 738；1 次抖动 946） | ≈ 2.2×（对 M3-04 中位 1591）/ 3.0×（对当日基线均值 2108） |
| `frame` 1002 dof × 1000 步 | 1208–1409 ms | 1569–1902 ms | **713, 696, 641, 636, 649 ms**（中位 **649 ms**，全部 ≤ 713） | ≈ 2.0×（对 M3-04 中位 1308）/ 2.7×（对当日基线均值 1735） |

- 目标：truss ≤ 1000 ms ✅（中位 710；力争 ≤ 850：4/5 次达成，单次抖动 946 仍 <1000）；frame ≤ 900 ✅（全部 ≤713）；力争 ≤ 750 ✅（全部 ≤713，中位 649）。
- 数值自检不变：两模型 `t=1.0000000000000007`、`u_last=-4.9950e-1`。
- wasm raw 体积：725 KB（M3-04）→ **765,685 B（≈748 KB）**（release opt-level=3+lto+strip+无 wasm-opt；≤1.5 MB 预算 ✅）。
- 机器噪声说明：同日基线（1972–2245 / 1569–1902）明显慢于 M3-04 spec 的 1556–1627 / 1208–1409；优化后 5 次尾部抖动（truss 946、frame 713）同属该波动。日志：`scratch/perf_m3_08_baseline.log`、`scratch/perf_m3_08_after.log`。
- 原生 release 参考（临时基准，不属交付）：truss 约 0.36–0.44 ms/步、frame 约 0.40–0.48 ms/步；其中带状 LU 复用后约 80 ms / 144 ms per 1000 solves（初版 116 / 347 ms）。

## 5. 未达 / 下一步

- 主要目标与力争目标均已达成；但本机单次抖动仍可能触及 ~0.95 s（truss），未达「稳定 <0.8 s」。
- 剩余瓶颈：每步仍需 2–3 遍逐单元 `update`（含 2 次 `Domain.nodes` 哈希查表，每次遍历节点写回再从哈希表取回）；`bandGeneral` 仍占原生 ~20–35%（每次迭代分配/校验已复用，但每次步组装 `trip` 与 scatter 仍线性扫描）；通用 `Element` trait 动态派发；非线性迭代路径（Newton/HHT/TRBDF2）未单独基准。下一步候选：`Domain` 按位置节点存储 + 元素 dof 视图（需 API 决策）、单元专用装配内核、带状 LU 的符号/带宽缓存（如求解器在段内不变）、对 `trip` 直接构造带状矩阵避免二次 scatter。

## 6. 测试

- 新增 8 测：`feajs-core` `FxHash` 1；`feajs-numerics` `banded::optimized_indexing_matches_reference_bitwise` 1、`solvers::banded_scratch_matches_solve_and_reuse` 1；`feajs-elements` `beam2d::sparse_t_kt_matches_full_multiply_bitwise` 1；`feajs-analysis` `fast_assembly_matches_reference_bitwise` 1、`context_rejects_element_added` 1、`context_rejects_same_count_topology_swap` 1；`feajs-api` `load_p_into_matches_load_vectors_bitwise` 1。
- 既有测试适配：元素测试模块 `HashMap<Tag,Node>` → `NodeMap`（hasher 类型变化；未删除/弱化测试）；`TransientContext` 调用方 `let mut ctx`（方法改 `&mut self`）；`goldens` 未改。
- 最终计数：Rust **225** passed / 0 failed · vitest **21 files / 118** · examples **19/19** · goldens **17** · `pnpm docs:build` ✓ · `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓。
