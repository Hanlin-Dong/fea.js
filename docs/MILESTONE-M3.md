# MILESTONE M3 — 动力时程（Newmark · 质量/阻尼 · 地震动激励 · 诊断/记录/导出 · 性能）

> 状态：**M3 完成（2026-12-19）** —— 4 片 + 收尾；每片独立 codex 审查并修订；clean-room（公式出自教材 + OpenSeesPy 3.8.0 黑盒探针）。
> 提交链：`968240d`(M3-01) → `2ac7586`(修订) → `9aa85b6`(报告) → `401ed01`(M3-02) → `d8f1380`(修订) → `ff58eb8`(报告) → `6eadca4`(M3-03) → `b169f02`/`26f8681`(修订) → `8aa8df3`(报告) → `f5c091a`(M3-04) → `eef1e87`(修订) → 本提交（M3 收尾：报告 + 里程碑 + 文档勾完）。

## 1. 切片总览

| 切片 | 提交 | 内容 | 规格 | 审查报告 |
|---|---|---|---|---|
| M3-01 | `968240d`（修订 `2ac7586`） | Newmark 动力时程核心：`Node.mass` · `n.vel()/n.accel()` · `Model.rayleigh({alphaM,betaK})` · `Newmark{gamma,beta}` · `m.analysis("transient", {dt, integrator, algorithm, solver})`；golden `L3_newmark.json`（4 case）；`examples/sdof_newmark.js` | `docs/specs/M3-01-newmark-transient-core.md` | `docs/reviews/codex-independent-review-M3-01-2026-12-19.md` |
| M3-02 | `401ed01`（修订 `d8f1380`） | 单元质量：`Truss({rho, consistent})` · `ElasticBeamColumn2D({rho, consistent})`（缺省无质量 / 集中）；`m = rho·A·L`、`rho`=质量密度（OpenSees `-rho` 是线密度 → `rho_os = rho·A`，golden `*_a2` 锁定）；golden `L3_element_mass.json`（7 case，含 `truss_consistent_a2` / `beam2d_lumped_a2`）；`examples/beam2d_mass_newmark.js` | `docs/specs/M3-02-element-mass.md` | `docs/reviews/codex-independent-review-M3-02-2026-12-19.md` |
| M3-03 | `6eadca4`（修订 `b169f02`/`26f8681`） | 地震动激励 `m.uniformExcitation({direction, series})`（`P_eff=−a_g·M·r`，可叠加）· `Path`/`Trig` 时程序列 · `m.loadConst(opts?)`（按模式冻结已存在模式）· `m.setTime(t)`；golden `L3_excitation.json`（6 case）；`examples/uniform_excitation.js` | `docs/specs/M3-03-excitation-and-time.md` | `docs/reviews/codex-independent-review-M3-03-2026-12-19.md` |
| M3-04 | `f5c091a`（修订 `eef1e87`） | 诊断 `a.iterations()`/`a.testNorms()`/`a.time` · `m.recorder(...)`（node disp/vel/accel/reaction + element axialForce；`values()/times()/length/toCSV()/clear()`）· `m.massMatrix()`（COO）· 性能：`bandGeneral` 带状 LU 快速路径 · `TransientContext` · 单遍装配 · `Domain.nodes` HashMap · `opt-level=3`；`benches/perf_m3.mjs`；`examples/diagnostics_recorder.js` | `docs/specs/M3-04-diagnostics-recorder-export.md` | `docs/reviews/codex-independent-review-M3-04-2026-12-19.md` |

## 2. 当前能力（M3 结束时的动力 API 面）

```js
// 质量 / 阻尼
n.mass({ ux: 1, uy: 2 });                       // 节点对角质量
new Truss({ i, j, A: 1, material, rho: 0.02, consistent: true });        // 单元质量（M3-02）
new ElasticBeamColumn2D({ i, j, A, E, I, rho: 0.04, consistent: false });
m.rayleigh({ alphaM: 0.2, betaK: 0.001 });      // C = αM·M + βK·K（betaKinit/betaKcomm 非 0 → unimplemented）

// 时程分析
const a = m.analysis("transient", { dt: 0.05, integrator: new Newmark({ gamma: 0.5, beta: 0.25 }), algorithm: new Linear() });
const res = a.run(10);                          // { ok, steps, iterations, norms, time }
n.vel(); n.accel(); n.disp(); m.reactions();

// 激励 / 时序 / 时间
m.uniformExcitation({ direction: "ux", series: new Path({ dt: 0.01, values: […] }) });   // 或 Trig / LinearSeries / ConstantSeries
m.loadConst({ time: 0 }); m.setTime(1.5);

// 诊断 / 记录 / 导出（M3-04）
a.iterations(); a.testNorms(); a.time;
const r = m.recorder({ node: n2, dof: "ux", response: "disp" });   // "disp"|"vel"|"accel"|"reaction"
const r2 = m.recorder({ element: el, field: "axialForce" });
r.values(); r.times(); r.length; r.toCSV(); r.clear();
m.massMatrix();                                 // { n, values, rowIndices, colIndices }（与 systemMatrix() 同形）
```

## 3. 对拍数字汇总（oracle：OpenSeesPy 3.8.0，dev-only）

| golden | case | 关键值 / 偏差 |
|---|---|---|
| `L3_newmark.json` | `point_mass` · `point_mass_linear` · `sdof_undamped` · `sdof_rayleigh`（αM=0.2） | u₁：`0.0125` · `0.00125` · `1/1700` · `0.00058548…`；rtol 1e-9 / atol 1e-12 |
| `L3_element_mass.json` | 7 case：`truss_lumped` · `truss_consistent` · `truss_consistent_a2` · `beam2d_lumped` · `beam2d_lumped_a2` · `beam2d_consistent` · `beam2d_consistent_inclined` | 见 spec（`uy₁=1/19`,`rz₁=3/38` 等）；M3-02 审查独立复算（修订前 5 case）误差 ≤ 1.02e-11；`_a2` 两 case 由 `d8f1380` 按 `rho_os = rho·A` 换算闭式加锁 |
| `L3_excitation.json` | `sdof_path` · `sdof_trig` · `beam_nodal_dir2` · `truss_elem_dir1` · `static_loadconst` · `static_settime` | 见 spec（`sdof_path` u₁=−1/850 等） |
| 闭式 / 一致 | Newmark Rayleigh βK 单步 `u₁=1/1788`；`Truss` 单元质量 uniformExcitation；`βK` 不跟随项 | 测试锁定 fea.js 语义 |

（详细逐 case 数值见各 spec 与 `tests/golden/L3_*.json`。）

## 4. OpenSees 语义对齐（oracle 实测）与不跟随项

- `Truss -rho` / `elasticBeamColumn -mass` 是**单位长度质量**（与 A 无关）；fea.js `rho` = 质量密度 `m = rho·A·L` → 换算 `rho_os = rho·A`。
- Truss 单元质量对 `βK` 无阻尼效应（OpenSees 3.8 实测）→ fea.js 统一施加，golden 只用 αM，βK 用闭式单测。
- `UniformExcitation` 下 OpenSees 对**梁单元质量**给 `−2·M_el·r`（Truss 是 1×）→ fea.js 统一 `−(M_node+M_el)·r`（golden 梁 case 只用节点质量）。
- `Path`：`t ≥ startTime+(n−1)·dt` → `useLast ? 末值 : 0`（缺省端点本身为 0）；`t < startTime` → 0。
- `Trig`：`zeroShift` 是**叠加常数**（`zeroShift + factor·sin(…)`；文档页漏写）；`φ = shift − (period/2π)·arcsin(zeroShift/factor)`；窗口外 0。
- `loadConst`：只冻结调用时**已存在**的 Plain / UniformExcitation 模式（按模式存冻结时刻）；之后新增的模式不冻结；`loadConst()` 不改 `time`，`loadConst({time})` 冻结后重设 `time`。
- `a.testNorms()` 是 fea.js 自己的定义（时程/Newton=`‖Δu‖₂`、静力 Linear=`‖u‖₂`、DC=残差 `‖R‖₂`），不保证与 OpenSees `testNorm()` 逐值一致。

## 5. 性能（M3-04 基线 → M3-08 优化后，`benches/perf_m3.mjs`）

| 基准 | 模型 | M3-04 基线（wasm release，Node 22/V8 单线程） | M3-08 优化后（2026-12-20 本机复测） | 门限 / 目标 |
|---|---|---|---|---|
| `truss` | 1001 节点 / 1000 Truss / 1000 dof；节点质量 1；UniformExcitation Constant；dt=0.001 × 1000 步 Newmark Linear | 开发方 3 次：**1556–1627 ms**（1.56–1.63 ms/步）；审查独立复测：**1571–1845 ms**；M3-08 当日同机基线：**1972–2245 ms** | 5 次：**697 / 710 / 701 / 738 / 946 ms**（中位 **710 ms**，4/5 ≤ 738，1 次抖动 946）；≈ 2.2×（对 M3-04 中位）/ 3.0×（对当日基线均值） | < 2000 ms ✅；< 1000 ms 目标 ✅（中位）；≤ 850 ms 力争 ✅（4/5 次） |
| `frame` | 334 节点 / 333 EB2D / 1002 dof；同激励 | 开发方：**1208–1409 ms**（1.21–1.41 ms/步）；审查复测：**1259–1309 ms**；M3-08 当日同机基线：**1569–1902 ms** | 5 次：**713 / 696 / 641 / 636 / 649 ms**（中位 **649 ms**，全部 ≤ 713）；≈ 2.0×（对 M3-04 中位）/ 2.7×（对当日基线均值） | < 2000 ms ✅；< 1000 ms 目标 ✅；≤ 750 ms 力争 ✅（全部） |

- wasm raw（release，opt-level=3+lto+strip，无 wasm-opt）：725 KB（M3-04）→ **765,685 B（≈748 KB）** ≤ 1.5 MB ✅（审查独立复测同值）。
- 手段（M3-04）：`bandGeneral` 自写带状 LU（部分主元；超限回退 faer sparse LU；native 1000 dof 三对角 1.48 ms → 0.14 ms/solve）· `TransientContext` 分段缓存（order/pos/free_of/M）· `assemble_tangent_and_resisting` 单遍装配 + 缓冲复用 · βK=0 免最终切线 · 本地 `u` 迭代 · `Domain.nodes` → HashMap · Truss 缓存几何 · `[profile.release] opt-level=3` · `wasm-pack --release` 禁 wasm-opt（binaryen 下载不了）→ ADR-0002 修订。
- 手段（M3-08）：`FxHasher`（`NodeMap` / `ElemCtx.nodes` / `pos`）· `TransientContext` 预缓存单元全局 dof 映射（`elem_offsets`/`elem_gmap`，免 `node_tags()` 分配与 `pos` 查表）· 跨步复用 `Scratch` 缓冲（`f_int/k_trip/trip/rhs/du/…`，`run_*` 改 `&mut self`）· `bandGeneral` 复用缓冲 `solve_banded_general_into`（`band/piv/x` 复用、按行切片、单遍校验+带宽）· 时程段内缓存 `order/pos/uniform terms`（每步 `load_p_into` 只求 `P(t)`）· Truss/EB2D `update` 一次查两节点 + 缓存几何、EB2D 稀疏 `Tᵀ k T` · 节点遍历合并 · 输出逐位等价（新增 6 个逐位/拓扑单测）。
- 诚实差距：M3-08 后 wasm 目标与力争目标均达成（中位 710 / 649 ms）；但本机单次抖动仍可达 ~0.95 s（truss）。进一步方向（未做）：`Domain` 节点按位置存储 + 元素 dof 视图（会破公开字段，M3-08 明确跳过）、单元专用装配内核、带状 LU 符号/带宽缓存；详见 `docs/specs/M3-08-performance.md` §5。

## 6. 测试与验证（M3 收尾实测，2026-12-19）

- Rust **184** passed（M2 收尾 147 → +37：M3-01 5 · M3-02 6 · M3-03 6 · M3-04 `l3_diagnostics` 7 · `banded` 7 · `TransientContext` 校验 1 · 其它 core/analysis 单测）；`cargo fmt --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓。
- vitest **18 files / 99 tests**（M2 收尾 14/74 → +25）；`pnpm build:js` ✓ · `pnpm test` ✓。
- examples **16/16**（+`sdof_newmark.js` `beam2d_mass_newmark.js` `uniform_excitation.js` `diagnostics_recorder.js`）；`node examples/*.js` 全过。
- goldens 15（L1/L2 12 + L3 3）；`pnpm docs:build` ✓（VitePress `site/`）。
- 性能基准：见 §5（`node benches/perf_m3.mjs` 需先 `pnpm --filter fea.js build:release`）。
- 审查独立验证（M3-04）：`bandGeneral` vs `sparseGeneral`/`fullGeneral` 720 组随机非对称带宽矩阵 + 5 类奇异矩阵全部通过（残差最大差 1.78e-15）；`response: null` 按默认 `disp`；独立黑盒复现了批量失败历史与 `time` 前移两处（均已修）。

## 7. 已知缺口 / 推迟（诚实清单）

- 积分器：`HHT`、`TRBDF2`（`HHT` 传入 → `unimplemented`）；`betaKinit` / `betaKcomm` → `unimplemented`。
- 单元质量：M3 收尾时仅 `Truss`/`ElasticBeamColumn2D` 支持 `rho`/`consistent`；M3-07 补齐 `ElasticBeamColumn3D` / `DispBeamColumn2D` / `ForceBeamColumn2D`（`ZeroLengthSection` 零长度单元无分布质量，设计如此）。
- `recorder`：仅节点标量响应 + 单元 `axialForce`；无 `EnvelopeRecorder`、无多 dof / 自定义采样、无文件/二进制 sink。
- 诊断历史语义：按**成功步**累积；`run(n)` 中途失败时已成功步保留、失败步不计（与 recorder 一致；`res` 不返回）。
- 矩阵导出：COO 对象（K/M）；无二进制 ArrayBuffer / 文件写。
- `numberer: "rcm"` 暂缓（固定 tag 升序 = plain）；`constraints` 仅 plain（传 → `unimplemented`）。
- 性能：wasm 目标 < 1 s 已由 M3-08 达成（truss 中位 710 ms / frame 中位 649 ms，5 次；单次抖动可达 ~0.95 s；见 §5 与 `docs/specs/M3-08-performance.md`）；原生目标 < 1 s 亦达成（native release 约 0.36–0.48 ms/步）。进一步优化方向（Domain 节点位置数组 + 元素 dof 视图等）留后续。
- `TransientContext`：仅拓扑增删会 `badArgs`；改固定 dof / 质量 / 单元参数不会自动发现 → 须重新 `new()`（`Session::run_transient` 每次 `a.run` 自动重建，不受影响）。

## 8. 独立审查（本机 Codex CLI，2026-12-19）与修订

各片报告见 `docs/reviews/`：
- M3-01（`codex-independent-review-M3-01-2026-12-19.md`）：基本正确；修订（`2ac7586`）Newmark/rayleigh/mass 入参校验、static 拒绝 dt、文档同步。
- M3-02（`-M3-02-…`）：基本正确；1 major（`rho` 语义 → 质量密度定案 + `*_a2` golden）+ 3 minor + 3 nit（`d8f1380`）。
- M3-03（`-M3-03-…`）：基本正确；3 minor + 3 nit（`b169f02`：loadConst 按模式冻结、`direction<ndf`、拒数组、DC/激励边界文档；`26f8681` clippy）。
- M3-04（`-M3-04-…`）：**基本正确，有小问题（高置信）**；0 blocker / 0 major / 4 minor + 2 nit → 全部修于 `eef1e87`：
  1. `a.run()` 结果补 `norms`（+ d.ts、指南、测试）；
  2. 批量 `run(n)` 中途失败保留已成功步诊断（新增 `Session::run_*_into`；wasm 先累计历史）；
  3. 静态 `run` 先算荷载再前进 `time`（荷载装配失败不推进 `time`）；
  4. `massMatrix()` 装配后校验有限（溢出 → `nonFinite`）；
  5. `TransientContext` 删 `ndof()` + 拓扑数量校验（`n_elements`）；`feajs-wasm/Cargo.toml` 注释修正、`wasm-opt=false` 全局取舍写入 spec/ADR。
- **M3 收尾审查**（`codex-independent-review-M3-close-2026-12-20.md`，基线 `eef1e87` → `4b63658`）：**基本一致，有小问题（高置信）** · 0 blocker / 0 major / 2 minor + 3 nit → 已修：M3-02 golden 更正为 7 case（本节 §1/§3 与 `docs/00` §3e）、用户指南旧状态清理（`docs/guide/{concepts,getting-started,README}`、`site/guide/concepts`）、`site/guide/model.md` 去内部编号 / `site/guide/analysis.md` `testNorms` 去重并补静力 Linear 范数、ADR wasm-opt 措辞、`docs/00` 收尾审查引用。

## 9. 下一步（M4 入口建议）

- `docs/02` §M4：连续体单元（`FourNodeQuad` / `Tri31`…）沿用 M1–M3 的切片模式：spec 先行（公式出处 + oracle 对拍）→ trait 实现 → wasm 类 + facade + d.ts → golden + JS/Rust 测试 → 文档双轨（`docs/guide` + `site/guide`）→ 独立 codex 审查 → commit（不 push）。
- 顺带可清的技术债：M3 遗留（`HHT` / `TRBDF2`、`EnvelopeRecorder`、性能 2–3×、二进制矩阵导出）→ 见 §10。

## 10. M3 遗留清理（2026-12-20）

| 切片 | 提交 | 内容 | 规格 | 审查报告 |
|---|---|---|---|---|
| M3-05 | `8990f7b`（修订 `a3013e3`） | HHT-α / TRBDF2 积分器 · Rayleigh 4 项（`betaKinit` / `betaKcomm`）· golden `L3_integrators.json`（13 case）· `examples/hht_trbdf2_rayleigh.js` | `docs/specs/M3-05-integrators-and-damping.md` | `docs/reviews/codex-independent-review-M3-05-2026-12-20.md` |
| M3-06 | `3168917`（修订 `230ddf7`） | `EnvelopeRecorder`（`max/min/absMax` + 首次时刻）· `systemMatrix`/`massMatrix` 二进制 COO 导出（`ArrayBuffer`）· `examples/envelope_export.js` | `docs/specs/M3-06-diagnostics-completion.md` | `docs/reviews/codex-independent-review-M3-06-2026-12-20.md` |
| M3-07 | `724d8e8` | 单元质量补全：`ElasticBeamColumn3D` / `DispBeamColumn2D` / `ForceBeamColumn2D` 的 `rho` / `consistent`（集中 / 一致；`m = rho·A·L`，纤维梁 `A = Σ 纤维 A`）· `Section2D::area()` · golden `L3_element_mass_completion.json`（7 case）· `examples/element_mass_3d_fiber.js` | `docs/specs/M3-07-element-mass-completion.md` | 已审查（1 minor → 修订；`docs/reviews/codex-independent-review-M3-07-2026-12-20.md`） |
| M3-08 | `d6eb877`（修订见审查报告） | wasm 时程性能优化（1000 dof × 1000 步 Newmark）：FxHash（`NodeMap`/`ElemCtx.nodes`/`pos`）· 单元 dof 映射缓存（`elem_offsets`/`elem_gmap`）· 跨步缓冲复用（`Scratch`）· 带状 LU 复用缓冲/按行切片/单遍校验 · 段内荷载缓存（`load_p_into`）· Truss/EB2D 热路径（一次查两节点 + 稀疏 `Tᵀ k T`）· 输出逐位等价 + 8 新测；基准 truss 1556–1627 → 中位 710 ms、frame 1208–1409 → 中位 649 ms | `docs/specs/M3-08-performance.md` | 已审查（4 minor + 1 nit → 修订；`docs/reviews/codex-independent-review-M3-08-2026-12-20.md`） |

- **M3-05 审查与修订**：独立 codex 审查结论「有明显问题（高置信）」：0 blocker · 2 major（仅 `alphaM` 时最终反力漏 `αM·M·v`；`K_c` 在提交并推进 `time` 后才刷新 / 缓存 `take` 失败丢失）+ 4 minor（HHT `alpha=1` 仍装配 `f_n`；`new TRBDF2(null)` 被接受；JS 链重置测试弱；`getting-started` 旧状态与 spec 验证记录）→ 全部修于 `a3013e3`，修订后复验：Rust **195** · vitest **19 files / 108** · examples **17/17** · `pnpm docs:build` ✓。
- 对拍结论：`HHT(alpha=1)` ≡ `Newmark()`（逐位）；TRBDF2 梯形/BDF2 交替与 OpenSees 3.8 逐值一致（线性无阻尼）；Rayleigh 4 项在弹性梁（Newmark/HHT）与屈服 Steel01 悬臂上与 OpenSees 一致（`betaKinit` 与 `betaKcomm` 在屈服后分离：`steel_bKi` 末步 `u_ux = 0.05130` vs `steel_bKc = 0.40684`）。
- 语义要点：`K_0`/`K_c` 缓存跨 `a.run(1)` 调用（`a.run(1)` 循环 ≡ `a.run(n)`），`m.rayleigh(...)` 重置；`K_c` 懒刷新（失败不推进状态）；`a.run(0)` no-op；TRBDF2 失败步不推进奇偶/历史，非 TRBDF2 步打断链。
- **M3-06 审查与修订**：独立 codex 审查结论「基本正确，有小问题（高置信）」：1 major（d.ts 重载把 `{}`/`{binary:false}` 推成 `MatrixCOO | ArrayBuffer`）+ 2 minor（`{binary:null}` 被 `get_prop` 当缺键、顶层 `null` 未定义；`docs/guide/README.md` 旧状态）+ 1 nit（恒真断言）→ 全部修于 `230ddf7`。修订后复验：Rust **200** · vitest **20 files / 112** · examples **18/18** · `pnpm docs:build` ✓。
- 语义要点（M3-06）：包络每个成功步更新（失败步不计）；`NaN` 样本计入 `length` 不参与极值；并列保留首次；空包络 → `NaN`。二进制 COO：`u32 n | u32 nnz | f64 values[nnz] | u32 rows[nnz] | u32 cols[nnz]`（little-endian，总长 `8+16·nnz`，`values` 偏移 8）；`opts` 省略/`null`/`undefined` → COO 对象，`{binary:true}` → `ArrayBuffer`，`{binary:null}`/未知键/非布尔 → `badArgs`。
- **M3-07（单元质量补全）**：`ElasticBeamColumn3D`（`m = rho·A·L`；一致 = 轴向 + xy / xz 两平面 `m/420·[…]`，xz 平面 `w↔θy` 耦合反号、扭转 0）· `DispBeamColumn2D` / `ForceBeamColumn2D`（`Section2D::area()`；`FiberSection2D` = `Σ 纤维 A`；`m = rho·area·L`；局部 6×6 同 EB2D）均支持 `rho` / `consistent` 与 `Tᵀ M T`；`ZeroLengthSection` 零长度 → 无分布质量（设计如此，惯性由节点质量 / 相邻单元质量提供）。探针对拍：EB3D 集中/一致、Disp 集中/一致、Force 集中与 OpenSees 3.8 逐位一致（golden 7 case）；**不跟随**：OpenSees 3.8 `forceBeamColumn -cMass` 被忽略（仍集中）→ fea.js 按统一约定支持一致质量。`rho > 0` 且截面未知面积 → `badArgs`；`rho = 0` 始终允许。验证：Rust **217** · vitest **21 files / 118** · examples **19/19** · goldens **17** · `pnpm docs:build` ✓。
- **M3-08（wasm 时程性能优化，提交 `d6eb877`）**：FxHash（`feajs-core::hash`；`Domain.nodes`/`ElemCtx.nodes` 改 `NodeMap` alias，元素测试同步 `HashMap` → `NodeMap`）· `TransientContext` 预计算单元 `elem_offsets`/`elem_gmap` + `Scratch` 缓冲复用（`run_*` 改 `&mut self`）· `feajs-numerics::{solve_banded_general_into, solve_banded_lu_into}`（复用 `band/piv/x`；按行切片；`check_input_and_bandwidth` 单遍）· `Session::run_transient_integrator_into` 段首缓存 `order/pos/uniform terms` + `load_p_into` · Truss/EB2D `update` 一次查两节点并缓存几何 + EB2D 稀疏 `Tᵀ k T` · 迭代/收尾节点遍历合并；8 个新测锁定 fast 装配/带状 LU/EB2D 稀疏 `TᵀkT` 逐位一致、`load_p_into` 逐位一致与拓扑校验（含同数量替换）；验证：Rust **225** · vitest **21 files / 118** · examples **19/19** · goldens **17** · `pnpm docs:build` ✓ · `cargo fmt` / `clippy -D warnings` ✓。
- **M3-08 审查与修订**：独立 codex 审查结论「基本正确，有小问题（高置信）」：0 blocker · 0 major · 4 minor（`FxHashMap` 别名不支持 `new()/with_capacity` 需说明；spec 称「不改 API」应如实列公开 Rust 源码级变化；`TransientContext` 仅数量校验对同数量替换不灵；`solvers` 复用测试不是独立旧算法参考且 EB2D 逐位声明偏强）+ 1 nit（`frame 714` → `713`）→ 全部已修：`hash.rs` 文档注明别名构造约定；spec 顶部列公开 Rust 变化（`NodeMap`、`&mut self`、`solve_banded_general_into` 等）；拓扑校验加 `stamp` + `node_order()` + `elements.keys()` 序列并新增 `context_rejects_same_count_topology_swap`；新增 `beam2d::tests::sparse_t_kt_matches_full_multiply_bitwise`（直接复刻旧 6×6 全乘 + pdelta，`to_bits()` 比较）并澄清 `banded` 逐位参考 vs `solvers` 一致性/复用测试；报告 `docs/reviews/codex-independent-review-M3-08-2026-12-20.md`。
- **M3-07 审查与修订**：独立 codex 审查结论「基本正确，有小问题（高置信）」：0 blocker · 0 major · 1 minor（`forceBeamColumn -cMass` 被 OpenSees 忽略的声明引用 `scratch/` 探针、仓内无证据）→ 已修：入库 `oracle/probes/probe_force_beam_cmass.py`（OpenSees 3.8 实测：`dispBeamColumn -cMass` 生效 `max|diff|=1.697e-3`；`forceBeamColumn -cMass` 被忽略 `max|diff|=0.000e+00`），spec §4/§6 与 oracle case 说明指向该探针；实现代码无需改动；报告 `docs/reviews/codex-independent-review-M3-07-2026-12-20.md`。
