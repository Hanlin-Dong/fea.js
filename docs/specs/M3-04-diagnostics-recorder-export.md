# Spec M3-04 · 诊断（`iterations` / `testNorms`）· `recorder` · 质量矩阵导出 · 性能

> 状态：**已实现（2026-12-19）** —— M3 第四片；clean-room（自写，无 OpenSees 源码参照）
> 验证：Rust `crates/feajs-api/tests/l3_diagnostics.rs`（7）· `crates/feajs-numerics` 内嵌单测（`banded` 7）· `feajs-analysis` 单测（`TransientContext` 拓扑校验 +1）· JS `tests/js/l3_diagnostics.test.ts`（6）；
> 性能基准 `benches/perf_m3.mjs`（wasm release）。

---

## 1. 新增 API

| 入口 | 说明 |
|---|---|
| `a.iterations()` → `number[]` | 自 Analysis 创建以来**每个成功步**的迭代次数（多次 `run` 累积；失败步不计、不入历史）。`Linear` 恒 1；`NewtonRaphson` 线性弹性步 = 2；`DisplacementControl` 同 Newton 语义 |
| `a.testNorms()` → `number[]` | 每步收敛测试的最终范数（与 `iterations()` 一一对应）：时程 / Newton 静力 = 最终 `‖Δu‖₂`（`NormDispIncr`）；静力 `Linear` = 该步解出的 `‖u‖₂`；`DisplacementControl` = 最终残差 `‖R‖₂`（`NormUnbalance`） |
| `a.run(steps)` → `{ ok, steps, iterations, norms, time }` | `iterations` / `norms` 是**本次 run** 的逐 step 切片（成功 run）；`ok` 恒 `true`（失败抛 `FeaError`） |
| `a.time`（getter） | 当前模型时间（`Model.setTime` / `loadConst({ time })` 同步反映） |
| `m.recorder({ node, dof, response? })` → `Recorder` | **节点记录器**：`node` = `Node` 句柄；`dof` = dof 名（`"ux"`/`"uy"`/`"uz"`/`"rx"`/`"ry"`/`"rz"`）或 1-based 序号；`response` ∈ `"disp"`（默认）/ `"vel"` / `"accel"` / `"reaction"`。记录值为该 dof 的**已提交** `disp` / `vel` / `accel` / `reaction` |
| `m.recorder({ element, field: "axialForce" })` → `Recorder` | **单元记录器**：`element` = `addElement()` 返回的 `ElementRef`；当前仅 `"axialForce"`（= `el.axialForce()`） |
| `Recorder::{values(), times()}` | `Float64Array`：按成功步顺序的响应值 / 对应时刻（= 该步完成后的 `time`） |
| `Recorder::length`（getter） | 已记录步数 |
| `Recorder::toCSV()` | `string`：表头 `time,value` + 每步一行 `t,v`（Rust `Display` → 最短往返精度，无科学计数法强制） |
| `Recorder::clear()` | 清空历史（记录器仍挂在模型上，后续成功步继续记录） |
| `m.massMatrix()` | 全局质量矩阵 COO：`{ n, values, rowIndices, colIndices }`（与 `systemMatrix()` 同形；`n = n_nodes·ndf`；`M` = 节点对角质量 + 单元质量（M3-02），元素顺序同 `assemble_mass_matrix`） |

`systemMatrix()`（M1）语义不变：`K` 与 `M` 两个 COO 对象即本片「矩阵导出」；浏览器无文件系统，落盘由调用方用 `values/rowIndices/colIndices` 或 `toCSV()` 自行处理（二进制导出留后续，见 §6）。

### 1.1 校验与错误码（facade / wasm）

- `m.recorder(opts)`：`opts` 必须是对象且非数组；白名单键 `node, dof, response, element, field`（未知键 → `badArgs`）。
  - `node` 与 `element` 必须**二选一**（都给/都不给 → `badArgs`）；`field` 只能配 `element`，`dof`/`response` 只能配 `node`（混用 → `badArgs`）。
  - 节点记录器缺 `dof` → `badArgs`；`dof` 非法/越界 → `badArgs`（同 `Node.disp()` 的 dof 解析）；`response` 非枚举值 → `badArgs`；`node` 不是 `Node` 句柄（含传 `ElementRef`）→ `badArgs`。
  - 单元记录器缺 `field` → `badArgs`；`field` 非 `"axialForce"` → `badArgs`（错误信息列出支持值）；`element` 不是 `ElementRef` 句柄（含传 `Node`）→ `badArgs`。
  - 节点/单元不存在 → `notFound`；单元不支持轴力（`axial_force()` → `unimplemented`）→ 同错误码。
  - 可选属性显式 `null` 视同缺省（`response: null` → `"disp"`）—— 沿用 M3-03 约定。
- `Recorder` 上的 `values()/times()/length/toCSV()/clear()` 对已删除索引防御性返回空（实现上记录器只增不删，正常不触发）。
- `Model.massMatrix()` 错误同 `systemMatrix()`；装配结果含非有限值（如 `A·rho·L` 溢出 → `inf`）→ `nonFinite`（`Session::mass_matrix()` 装配后统一校验三元组有限性）。
- `run(steps)` 非有限 / 非整数 / 负数 → `nonFinite` / `badArgs`。（`steps = 0` 合法：不跑步、不推进 `time`、返回空统计。）

## 2. 语义

### 2.1 记录时机

- **每个成功步**结束时（状态 `commit_state()` 完成、`time` 已更新为该步时刻）依次调用所有记录器追加 `(time, value)`；与 `run` 是静态 / 位移控制 / 时程无关。
- 失败步（收敛失败、奇异等 → 回滚）**不记录、不占位**。
- 记录值读取的是已提交状态：节点 `disp` / `vel` / `accel` / `reaction`（`reaction = f_int + M a + C v − P`，M3-01 语义）；单元轴力 = `Element::axial_force()`（与 `ElementRef.axialForce()` 同源）。
- 记录器挂在 `Session` 上：跨多次 `a.run(...)`、跨同一 `Model` 的多个 `Analysis` 持续累积；`clear()` 只清数据不清挂载。

### 2.2 诊断历史

- `a.iterations()` / `a.testNorms()` 按**成功步**累积：每个成功提交的步各追加一项（`Session::{run_static_with_into, run_displacement_control_into, run_transient_into}` 在每步成功后写入 `total`；`run_*` 是它们的 `Ok(total)` 包装）；`res.iterations` / `res.norms` 是**本次 run 已完成步**的切片。
- 批量 `run(n)` 中途失败（`convergence` / `singular` 等）：**已经成功的步仍计入历史**（与 recorder 的记录条数一致），失败步不计；错误照常抛出、不返回 `res`。
- `steps = 0`：返回 `{ok:true, steps:0, iterations:[], norms:[], time:<不变>}`，历史不追加。
- `RunStats`（Rust 面）新增 `pub norms: Vec<f64>`；`steps / iterations / norms / time` 四个字段由 `run_static_with` / `run_displacement_control` / `run_transient` 累积。
- 同步修复（审查 M3-04 minor）：静态 `run` 先算荷载再前进 `self.time`（`load_and_rate(t_new)` 失败如零长度带质量 Truss 的 `UniformExcitation` 质量装配 → `time` 不前移）；求解失败仍恢复旧 `time`。
- `testNorms` 的范数定义按积分器 / 算法：
  - `transient`：每步最后（= 收敛的）一次迭代的 `‖Δu‖₂`；`Linear` 算法即唯一一次 Newton 步的 `‖Δu‖₂`；
  - `static` Newton / ModifiedNewton：最终 `‖Δu‖₂`（`< tol`）；
  - `static` `Linear`：该步解出的全自由 dof 位移向量的 `‖u‖₂`（单步一次直接解，无迭代判据）；
  - `DisplacementControl`：最终残差范数 `‖R‖₂`（`NormUnbalance`，`< tol` 收敛）。

## 3. 性能（M3-04）

### 3.1 基准与门限（docs/02 §5.4）

| 基准（`benches/perf_m3.mjs`，`node benches/perf_m3.mjs`） | 模型 | 结果（wasm release，Node 22 / V8，单线程） | 门限 |
|---|---|---|---|
| `truss` | ndm=1 ndf=1 杆链：1001 节点 / 1000 根 Truss / 1000 自由 dof；节点质量 1；`UniformExcitation ux ← Constant(1)`；dt=0.001 × 1000 步 Newmark `Linear` | **1556–1627 ms**（1.56–1.63 ms/步）；3 次运行 | **< 2000 ms ✅**（目标 < 1000 ms，未达） |
| `frame` | ndm=2 ndf=3 悬臂柱：334 节点 / 333 根 `ElasticBeamColumn2D` / 1002 dof；节点质量 (1,1,0)；同激励 | **1208–1409 ms**（1.21–1.41 ms/步）；2 次运行 | **< 2000 ms ✅** |

- 基准脚本超预算（≥ 2000 ms）退出码 1；输出 `t`、`u_last` 做数值自检（`truss`: `u_last = −4.995e-1`；`frame` 同；`t = 1.0000000000000007`）。
- ⚠ 测的是 **release wasm**（`node scripts/build.mjs --release` / `pnpm --filter fea.js build:release`）；默认 `pnpm build:js` 是 `--dev`（未优化，慢 ~20×），不可用于性能结论。
- 测量环境：本机 Node.js v22.22.2（V8，与 Chrome 同引擎；未在 Chrome 标签页单独复测）。
- wasm 体积（release，opt-level=3 + lto + strip，无 wasm-opt）：**724,735 B raw（≈ 708 KB）**（预算 raw ≤ 1.5 MB ✅；gz 未单独测——raw 已远低于预算，gz 预算余量按经验充足）。

### 3.2 为达标做的实现层优化（全部语义中性）

1. **`bandGeneral` 快速路径：自写带状 LU（部分主元）**（`crates/feajs-numerics/src/banded.rs`）
   - 由三元组求带宽 `kl = max(i−j)`、`ku = max(j−i)`；行主序带状存储，宽 `2kl+ku+1`（LAPACK `dgbtrf` 布局：先 `swap(k, p)` 再消元，L 乘子留在列 k；前代按步 `k` 先交换 `b[k]↔b[piv[k]]` 再减乘子，回代用上带宽 `kl+ku`）。
   - 存储上限 `n·(2kl+ku+1) ≤ 4·10⁶`（≈32 MB）；超限（稠密）回退 faer sparse LU。主元为 0/非有限 → `Singular{stage:"solve"}`（与其它解法器同语义）。
   - 动机：faer `sp_lu()` 每次调用重建 symbolic（1000 dof 三对角：1.48 ms/次 native，占每步一半）；带状 LU 同问题 ~0.14 ms/次，`O(n·kl·(kl+ku))`。
   - 顺带的数值差异：带状 LU 与 faer sparse LU 只在末位舍入不同；全部 golden（rtol 1e-9）与 L2 对拍 `1e-12` 断言通过。
2. **`TransientContext`**（`feajs_analysis::TransientContext`，`feajs-analysis/src/transient.rs`）
   - 把**每步不变**的量在分段开头算一次：`order`（节点 tag 升序）、`pos`（tag → 序号）、`free_of` / `nfree`、`m_trip`（质量矩阵三元组）、`n_elements`。
   - `TransientContext::new(domain)` + `ctx.run_step(domain, load_vector, solver, dt, newmark, damping, algorithm)`；`Session::run_transient_into` 每段建一次上下文；`run_transient_step(...)` 保留为「每步新建上下文」的兼容包装（语义不变）。
   - 前提：同一分段内模型拓扑 / 固定 dof / 质量不变（`run_transient` 的连续 `steps` 满足）。**防护**：`run_step` 开头做 O(1) 校验（节点数 / 单元数变化 → `badArgs("TransientContext: model topology changed …")`）；改固定 dof / 质量 / 单元参数不会被自动发现——调用方须重新 `new()`（文档已写明）。
3. **单遍装配 `assemble_tangent_and_resisting`**（`feajs-analysis/src/static_analysis.rs`，`pub(crate)`）
   - 每单元 `update` → `tangent_stiff` → `resisting_force` 一次循环完成，`K` 三元组与 `f_int` 同时装配；缓冲 `Matrix`/`Vector` 复用（`Matrix::reset_zeros` / `Vector::reset_zeros`，新增于 `feajs-core`）。
   - `NewtonRaphson` 与瞬态非 modified 迭代走单遍装配（每迭代一次 `update`）；`ModifiedNewton` 复用旧切线时仍走 `assemble_internal_force`。
4. **时程步内零化不必要的工作**
   - `βK = 0` 时 `C v = αM·M v`：迭代内不计 `K·v`，收尾也不再为反力装配一次切线刚度（`βK ≠ 0` 保持原样：先装配切线刷新最终状态，再 `assemble_resisting_force` 取内力）。
   - `assemble_resisting_force(domain, pos)`：不重复调用 `update` 的内力装配（调用方须保证紧接 `assemble_tangent*`）。
   - trial 位移向量 `u` 在迭代中本地维护（`u += Δu` 并写回节点），不再每迭代/收尾从节点回读。
5. **数据结构 / 单元热路径**
   - `Domain.nodes`：`BTreeMap` → **`HashMap<Tag, Node>`**（`ElemCtx.nodes: &mut HashMap<Tag, Node>`）；`node_order()` 仍返回 tag 升序（排序键），所有依赖顺序的调用方不变（`Session::reactions()` 改走 `node_order()`）。
   - `Truss::tangent_stiff` / `resisting_force`：复用 `update` 缓存的 `(L₀, c)`（未 `update` 过则现算 `geometry`）。
   - 内部 `pos: HashMap<Tag, usize>`（原 `BTreeMap`）。
6. **发布配置**
   - `[profile.release] opt-level = "z"` → **`3`**（lto / codegen-units=1 / panic=abort / strip 不变）—— 体积 705 KB(z) → 725 KB(3)，可忽略。
   - `crates/feajs-wasm/Cargo.toml` 增加 `[package.metadata.wasm-pack.profile.release] wasm-opt = false`：本机无法从 GitHub 下载 binaryen，release 构建跳过 wasm-opt（出错前 wasm-pack 会中止整个构建）。⚠ 该配置对**所有** release 构建（含 CI / 发布）生效，是长期取舍：当前 raw 725 KB ≤ 1.5 MB 余量充足；日后要上 wasm-opt 可在 CI 安装 binaryen 后移除该字段。

> 过程记录（未入库探针）：`feajs setMass`/`transient` 原生 release 剖析曾显示 1000 桁架链：首版（dev wasm 之外的真 release 前）7.3 ms/步 → banded LU + 上下文 + 合并装配 + HashMap 等之后 ~2.3 ms/步 native；wasm release 实测 1.56–1.63 ms/步。

## 4. 测试

- Rust `crates/feajs-api/tests/l3_diagnostics.rs`（7）：
  - `runstats_iterations_and_norms`（静态 Linear / Newton、时程 Linear、DC 的 `iterations` 与 `norms`，含 `norms[0] = 1/1700` 闭式）；
  - `recorder_records_node_responses_and_element_axial`（时程 disp/vel/axial 记录值 = 查询值、`times` 对应、续跑 +1；静力 `[0.005, 0.01]`）；
  - `mass_matrix_coo_matches_node_and_element_mass`（2D 梁 `rho=0.02` 集中 + 节点 uy 0.1 → 对角 `[0.01,0.01,0,0.01,0.11,0]`、总和 0.14）；
  - `recorder_validation`（不存在 → `notFound`；dof 越界 → `badArgs`）；
  - `partial_run_keeps_history_and_matches_recorder`（Steel01 `maxIter=2`：`run_static_with_into(3)` 第 3 步 `convergence` → `steps=2`、`iterations=[2,2]`、`norms.len()=2`、`time=2`，recorder 2 条；公开 `run_static_with` 仍返回 `Err`）；
  - `static_load_failure_leaves_time_unchanged`（零长度带质量 Truss + `UniformExcitation` → `run` 报 `badArgs` 后 `time` 仍 0，再试仍 0）；
  - `mass_matrix_rejects_non_finite_overflow`（`A=rho=1e308` → `massMatrix()` → `nonFinite`）。
- Rust `feajs-analysis` `transient::tests::context_rejects_topology_change`：拓扑未变可跑；新增节点后 `run_step` → `badArgs`。
- Rust `crates/feajs-numerics/src/banded.rs` 内嵌 7 测：带宽检测、三对角残差、零对角主元换行、非对称 kl=2/ku=1 fill-in、零主元 → `singular`、超限回退 `None`、随机带状矩阵（含 `(0,0),(1,0),(0,2),(2,1),(3,2),(1,1)` 六组带宽）。
- JS `tests/js/l3_diagnostics.test.ts`（6）：诊断历史累积 + `a.time` + `res.norms`；recorder（disp/vel/reaction/axial + CSV + clear + 续跑 + 静力记录 + 1-based `dof`）；`massMatrix()` COO；选项契约（13 个非法用例）；批量失败保留已成功步（`convergence` 后 `iterations=[2,2]`、`time=2`、recorder 2 条）；荷载装配失败 `time` 不变 + `massMatrix()` 溢出 `nonFinite`。
- 既有测试适配：`assemble_tangent` 等签名不变（内部 `HashMap` 化后元素测试模块 `BTreeMap` → `HashMap`）；`Session::run_transient` 改走 `TransientContext`，`l3_newmark` / `l3_element_mass` / `l3_excitation` golden 全过。
- 计数：Rust **184** · vitest **18 files / 99 tests** · examples **16**（新增 `examples/diagnostics_recorder.js`）· goldens 15（本片无新 golden）。

## 5. 与 OpenSees 的关系

- 本片全部为 fea.js 自己的 API 设计（`a.iterations()` / `a.testNorms()` 用「每步累积历史」语义；`recorder` 是对象式而非命令式；`massMatrix()` 与既有 `systemMatrix()` 同形）。
- 未参照 OpenSees `Recorder` / `NodeRecorder` / `printA` 的实现；`testNorms` 的范数定义按本项目算法（`NormDispIncr` / `NormUnbalance`）记录，不保证与 OpenSees `testNorm()` 逐值一致。
- 不跟随项：OpenSees 的 `writeSystemMatrix` 文件输出（浏览器无 FS）；`EnvelopeRecorder` 等更多 recorder 类型（见 §6）。

## 6. 未做 / 留后续

- `EnvelopeRecorder`、单元记录器更多字段（`basicForce` / `basicDeformation` / `force` / `sectionForce` / `sectionDeformation`）、多 dof 记录、每步自定义时间采样、文本/二进制 sink 抽象；
- `systemMatrix` / `massMatrix` 二进制（ArrayBuffer）导出与 `writeSystemMatrix` 文件写（Node 端）；
- 时程分段上下文（`TransientContext`）的局限：改固定 dof / 质量 / 单元参数后旧上下文不会自动报错（仅拓扑增删会 `badArgs`）→ 须重新 `new()`；
- 性能：M3-08 已实施部分优化（见 M3-08 spec：FxHash、单元 dof 映射缓存、跨步缓冲复用、带状 LU 复用缓冲/按行切片、段内荷载缓存、Truss/EB2D 热路径）——truss 中位 710 ms / frame 中位 649 ms（wasm release）；原「目标 native < 1 s / wasm < 1 s 未达」已更新为实现；后续方向（`Domain` 节点位置数组 + 元素 dof 视图、带状 LU 符号缓存等）见 `docs/specs/M3-08-performance.md` §5；
- `HHT` / `TRBDF2`、`betaKinit` / `betaKcomm`、`numberer: "rcm"`、`constraints` 选项（仍按原计划暂缓）。
