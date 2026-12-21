# MILESTONE M7（首批 + 优先级 3 第一批 + 优先级 7 第一批 + 优先级 5 + 优先级 9 前半 + 优先级 4 + 优先级 9 后半 + 优先级 8 第一批）— 静力积分器 `ArcLength` / `MinUnbalDispNorm` + `eigen` 特征值 / 模态分析 + `BoucWen` / `Concrete04` + 四种静力收敛算法 + 时程积分器 `GeneralizedAlpha` / `ExplicitDifference` + 反应谱分析 `responseSpectrum` + recorder 更多字段 / save-restore 打磨 + 模态阻尼 `modalDamping` + `equalDOF` / `rigidLink`（bar / beam）约束

> 日期：2026-12-21 · 状态：**M7 首批（`docs/02` 优先级 1–2）已提交 `6318257`**；独立审查结论 **0 Blocker / 3 Major / 6 Minor / 3 Nit** → **审查修订完成**；**M7-03（优先级 3 第一批）`BoucWen` / `Concrete04` 单轴材料**原实现已入库 **`66157e2`**，独立审查结论 **不通过：0 Blocker / 3 Major / 2 Minor / 2 Nit** → **审查修订完成**（修订提交 `fb32cea`，docs 回填 `d369efc`；`docs/reviews/` 未改动）：
> Major 1 峰后方向随 M6.5 快照序列化（`arcLengthPrevDu`，JSON+二进制，旧快照缺省兼容）；Major 2 ArcLength 预测纳入非零初始不平衡 `R0 = P(t0) − f_int(u0)`（Path/Trig 支持）；Major 3 `MinUnbalDispNorm + Linear` 拒绝且未指定算法时默认 `NewtonRaphson`；Minor 4–9：`run(0)` 校验统一、NormDispIncr 假收敛警示、`eigen` 真正只读（`toJSON()` 逐位一致）+ Truss 回滚查询缓存、Jacobi 未收敛报 `convergence`、文档状态回填、`r.norms` 语义；Nit 10：极限点措辞、首步不 clamp 说明+测试、Cholesky 相对阈值已知限制+对比度测试。
> **M7-04（优先级 7 第一批）`NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` 四种静力收敛算法**：原始实现入库 `0a081de`；独立审查结论 **不通过：1 Blocker / 1 Major / 5 Minor / 2 Nit** → **审查修订完成**（`ArcLength` 仅支持 `NewtonRaphson`/`ModifiedNewton`、四新算法 + `ArcLength` 一律 `badArgs`；补 2-DOF ArcLength 约束/回滚回归、高刚度绝对步长假收敛回归、3×2 网格多 DOF NLS 反例；`null`/`undefined` 缺省规则；统一 `r.norms` 口径；记录 wasm gzip 余量）；见 [`docs/specs/M7-04-solvers.md`](specs/M7-04-solvers.md) 与 [`docs/00-开发路径.md`](00-开发路径.md) §3n。
> **M7-05（优先级 5）`GeneralizedAlpha`（Chung–Hulbert 1993）与 `ExplicitDifference`（中心差分显式）**：clean-room、无新依赖；原始实现入库 `3e1ee52`；独立审查结论 **无 Blocker / 3 Major / 7 Minor / 2 Nit → 审查修订完成**（裸对象/未知键严格实例契约、GA 零质量自由 dof 首步 `a_0=0` 缩减求解、Explicit 合并三元组 + `1e-12·max_diag` 非对角容差、谱半径/稳定性/非线性等价/边界文档修正、隔板 `run(0)` 统一 `unimplemented`、测试补强 Rust 16→26 / JS 9→14、`[profile.release] opt-level="z"` 体积削减）；wasm raw **1,286,853 B** / gzip-9 **443,051 B**（余量 68,949 B ≈13.5%）；修订工作树提交 `<待提交>`；见 [`docs/specs/M7-05-transient-integrators.md`](specs/M7-05-transient-integrators.md) 与 [`docs/00-开发路径.md`](00-开发路径.md) §3o。
> **M7-06（优先级 9 前半）`responseSpectrum` 反应谱分析**：clean-room、无新依赖（基于 `eigen` 模态 + 设计反应谱 `Sa(T)` 分段线性插值 → 参与系数 / 有效模态质量 / 谱位移 / 模态基底剪力 → SRSS / CQC）；提交 `86834be`；独立审查结论 **通过（0 Blocker / 0 Major / 2 Minor / 0 Nit）→ 2 Minor 已修订**（`numModes=0` JS/Rust 消息分别注明、单点谱说明）；wasm raw **1,301,234 B** / gzip-9 **447,584 B**（余量 64,416 B ≈12.6%）；Rust **467 passed / 0 failed / 2 ignored**（458 + `m7_response_spectrum.rs` 9）· vitest **35 files / 246 tests**（34·239 + 7）· examples **33/33**；见 [`docs/specs/M7-06-response-spectrum.md`](specs/M7-06-response-spectrum.md) 与 [`docs/00-开发路径.md`](00-开发路径.md) §3p。
> **M7-07（优先级 4）recorder 更多字段 + save/restore 打磨**：单元记录器泛化（`field` ∈ `axialForce`/`basicForce`/`basicDeformation`/`sectionForce`/`sectionDeformation`/`stress`/`strain` + `component`，`Envelope` 同步；旧 `ElementAxial`/`{element, field:"axialForce"}` 保持 `unimplemented` 兼容错误码）；快照 JSON + 二进制保留并恢复 `recorders`/`envelopes`（规格规范化为 `element{field,component}`、历史 `times/values` 等长、非有限样本/极值字符串标签 `"NaN"`/`"Infinity"`/`"-Infinity"`、包络 `count`/极值/时刻自洽校验（含并列首次关系；envelope `count>0` 拒绝 `±Infinity`）；旧快照缺字段按空列表兼容；`uniformExcitation`/自定义仍 `unimplemented`）；初始提交 `46c2153`；独立审查结论 **不通过（0 Blocker / 1 Major / 6 Minor / 3 Nit）→ 审查修订完成**（本工作树：旧 `ElementAxial` 错误码兼容 + envelope 时刻自洽 + 能力表/注释/文档/回归测试补强，修订提交 `101e4b9`）；wasm raw **1,316,507 B** / gzip-9 **452,994 B**（余量 59,006 B ≈11.5%）；Rust **483 passed / 0 failed / 2 ignored**（467 + `m7_recorders.rs` 16）· vitest **36 files / 261 tests**（35·246 + `m7_recorders.test.ts` 15）· examples **34/34**（`recorders_snapshot.js` 35/35 checks）；见 [`docs/specs/M7-07-recorders-snapshot.md`](specs/M7-07-recorders-snapshot.md) 与 [`docs/00-开发路径.md`](00-开发路径.md) §3q。
> **M7-08（优先级 9 后半）`modalDamping` 模态阻尼**：clean-room、无新依赖；`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`（`Φ`/`ω` 取自**调用时刻**切线 `K` 与质量 `M` 的前 `max_mode+1` 阶 M-归一自由 dof 振型；与 `eigen` 同源、只读克隆域）；`Session::set_modal_damping/clear_modal_damping/modal_damping` + `m.modalDamping({ ratios: [[mode, zeta], ...] })` / `m.clearModalDamping()` + d.ts；Newmark / HHT / TRBDF2 / GeneralizedAlpha 的切线 `K_eff`（`w·a1`、`k_h`、`(1−α_f)·a1`）、残差/反力 `C v`、GA 首步 `a_0` 接入；与 Rayleigh **互斥**（后设置者生效）；`ExplicitDifference` → `badArgs`（`run(0)` 也校验）；模态启用期间快照 `toJSON()`/`saveBinary()` → `unimplemented`（消息含 `modal damping`），`clearModalDamping()` 后恢复；Rust `m7_modal_damping.rs` **15** + `feajs-analysis` 单测 +2 + JS `m7_modal_damping.test.ts` **10** + 示例 `modal_damping.js`（46/46 checks）；wasm raw **1,327,053 B** / gzip-9 **456,650 B**（余量 55,350 B ≈10.8%）；Rust **500 passed / 0 failed / 2 ignored** · vitest **37 files / 271 tests** · examples **35/35**；提交 `aa5ac31`（独立审查：不通过 0 Blocker / 1 Major / 2 Minor / 0 Nit → 审查修订完成；报告 `docs/reviews/codex-independent-review-M7-08-2026-12-22.md`）；见 [`docs/specs/M7-08-modal-damping.md`](specs/M7-08-modal-damping.md) 与 [`docs/00-开发路径.md`](00-开发路径.md) §3r。
> **M7-09（优先级 8 第一批）`equalDOF` 与 `rigidLink`（`bar` / `beam`）约束**：clean-room、无新依赖；复用隔板主从变换 `u_full = T·u_retained`（`build_transform` 追加 equalDOF / rigidLink 行；`static_analysis` 5 处 `diaphragms.is_empty()` → `domain.has_constraints()` → 与隔板同静力路径集合：`LoadControl` 全部算法 + `MinUnbalDispNorm`；`DisplacementControl` / `ArcLength` / 5 种时程积分器 / `eigen` / `modalDamping` / `responseSpectrum` 仍 `unimplemented`）；`Domain::{EqualDof, RigidLink, RigidLinkKind, has_constraints, add_equal_dof, add_rigid_link}` + 同一从 dof 冲突检测（含与隔板双向）；`Session::{equal_dof, rigid_link, equal_dof_count, rigid_link_count}` + `m.equalDOF(master, slave, dofs)`（**1-based** dofs）/ `m.rigidLink("bar"|"beam", master, slave)` + d.ts；M6.5 JSON `equalDofs` / `rigidLinks` + 二进制 `EqualDof` / `RigidLink` 记录（旧快照空列表兼容；畸形 `badArgs`；`imposedMotion` 仍不支持）；Rust `m7_constraints.rs` **24** + `feajs-core` 单测 +1 + JS `m7_constraints.test.ts` **14** + 示例 `constraints_equal_dof_rigid_link.js`（35/35 checks）；wasm raw **1,350,109 B** / gzip-9 **464,128 B**（余量 47,872 B ≈9.4%）；Rust **527 passed / 0 failed / 2 ignored** · vitest **38 files / 285 tests** · examples **36/36**；提交 `31bc3be`（独立审查：不通过 0 Blocker / 1 Major / 3 Minor / 1 Nit → 审查修订完成；报告 `docs/reviews/codex-independent-review-M7-09-2026-12-22.md`）；见 [`docs/specs/M7-09-constraints-equal-dof-rigid-link.md`](specs/M7-09-constraints-equal-dof-rigid-link.md) 与 [`docs/00-开发路径.md`](00-开发路径.md) §3s。
> 规格：[`docs/specs/M7-01-integrators.md`](specs/M7-01-integrators.md) · [`docs/specs/M7-02-eigen-modal.md`](specs/M7-02-eigen-modal.md) · [`docs/specs/M7-03-materials-boucwen-concrete04.md`](specs/M7-03-materials-boucwen-concrete04.md) · [`docs/specs/M7-04-solvers.md`](specs/M7-04-solvers.md) · [`docs/specs/M7-05-transient-integrators.md`](specs/M7-05-transient-integrators.md) · [`docs/specs/M7-06-response-spectrum.md`](specs/M7-06-response-spectrum.md) · [`docs/specs/M7-07-recorders-snapshot.md`](specs/M7-07-recorders-snapshot.md) · [`docs/specs/M7-08-modal-damping.md`](specs/M7-08-modal-damping.md) · [`docs/specs/M7-09-constraints-equal-dof-rigid-link.md`](specs/M7-09-constraints-equal-dof-rigid-link.md) ·
> 计划：[`docs/02-feajs-开发计划.md`](02-feajs-开发计划.md) §M7 · 进度：[`docs/00-开发路径.md`](00-开发路径.md) §3k / §3l / §3m / §3n / §3o / §3p / §3q / §3r / §3s ·
> 用户文档：[`docs/guide/api-analysis.md`](guide/api-analysis.md) / [`docs/guide/api-model.md`](guide/api-model.md) / [`site/guide/analysis.md`](../site/guide/analysis.md) / [`site/guide/model.md`](../site/guide/model.md) ·
> 示例：[`examples/arc_length_pushover.js`](../examples/arc_length_pushover.js) · [`examples/modal_analysis.js`](../examples/modal_analysis.js) · [`examples/materials_boucwen_concrete04.js`](../examples/materials_boucwen_concrete04.js) · [`examples/advanced_algorithms.js`](../examples/advanced_algorithms.js) · [`examples/transient_integrators.js`](../examples/transient_integrators.js) · [`examples/response_spectrum.js`](../examples/response_spectrum.js) · [`examples/recorders_snapshot.js`](../examples/recorders_snapshot.js) · [`examples/modal_damping.js`](../examples/modal_damping.js) · [`examples/constraints_equal_dof_rigid_link.js`](../examples/constraints_equal_dof_rigid_link.js)。

## 1. 交付

| 层 | 交付 |
|---|---|
| `feajs-analysis` | `Integrator::{ArcLength { step }, MinUnbalDispNorm { dlambda1, jd, min_lambda, max_lambda }}`；`run_arc_length_step`（位移范数柱面弧长 `‖Δu‖₂ = Δs`：预测 `R0=P(t0)−f_int(u0)`、`q=K⁻¹dP/dt`、`r=K⁻¹R0` → 预测 `r+qΔt` 满足约束 + 校正 `K⁻¹R`/`K⁻¹dP/dt` + 约束二次方程求根 + 方向一致根选择 + 收敛写反力 commit + 失败回滚）；`run_min_unbal_step`（自适应荷载步，复用既有 Newton，拒绝 `Linear`）；`validate_nonlinear_algorithm` 共用校验；`assemble_internal_force` / `write_disp` / `write_reactions` 辅助；新增 `eigen.rs`（自写 Cholesky `K=L Lᵀ` + 合同变换 `C=L⁻¹ML⁻ᵀ` + 循环 Jacobi（未收敛报 `convergence`）+ M-归一 + 全 dof 振型写回；`solve_eigen` 在 `Domain::clone()` 上装配 → 真正只读）与 3 单测 + static_analysis 1 单测 |
| `feajs-api` | `Session::{run_with, run_with_into}` 分派新积分器；`run_arc_length_into`、`run_min_unbal_into`、`reset_min_unbal`、`Session::eigen(num_modes)`；新增状态 `arc_length_prev_du` / `min_unbal_state`（切换积分器清除对侧状态；`arcLengthPrevDu` 随 M6.5 JSON/二进制快照序列化）；重导出 `EigenResult` / `validate_nonlinear_algorithm` |
| `feajs-wasm` | `ArcLength` / `MinUnbalDispNorm` 类（构造校验 + 只读字段 + `kind`）；`analysis("static", …)` 解析：两新类**未显式给 algorithm 时默认 `NewtonRaphson(1e-10, 30)`**，显式 `Linear` 构造期 `badArgs`；`Model.eigen(numModes?)` → `{ numModes, eigenvalues, frequencies, periods, modeShapes: Float64Array[] }` |
| `packages/fea.js` | facade 导出 `ArcLength` / `MinUnbalDispNorm`（node/web 双入口）；`index.d.ts` 增 `ArcLength`、`MinUnbalDispNorm`、`EigenResult`、`Model.eigen(numModes?: number \| { numModes?: number })`、`analysis("static")` 积分器联合类型；release 双目标 wasm |
| 测试（Rust） | `crates/feajs-api/tests/m7_integrators.rs` **16 tests** · `crates/feajs-api/tests/m7_eigen.rs` **6 tests**（+ `feajs-analysis` eigen 单测 3 · static_analysis 单测 1） |
| 测试（JS） | `tests/js/m7_integrators.test.ts` **14 tests** · `tests/js/m7_eigen.test.ts` **6 tests** |
| 示例 | `examples/arc_length_pushover.js`（Concrete01 软化桁架 `ArcLength` 15 步越过峰值 + 与 `DisplacementControl` 同 u 对照 + `MinUnbalDispNorm` 上升段 8 步）· `examples/modal_analysis.js`（8 单元悬臂梁前 3 阶 + Euler–Bernoulli 对照 + 残差/正交性 + Steel01 屈服前后切线频率） |
| 文档 | `docs/specs/M7-01-integrators.md` · `docs/specs/M7-02-eigen-modal.md` · 本报告 · `docs/00-开发路径.md` 头部/§3k/§3l/§4/§5 · `docs/02` §M7 状态脚注 · `README.md` · `docs/guide/{README,api-analysis,api-model,examples}.md` · `site/guide/{analysis,model,examples}.md` · `docs/04-feajs-JS-API设计.md` · `packages/fea.js/README.md` · `examples/README.md` |


## 1b. M7-03（优先级 3 第一批）交付：`BoucWen` 与 `Concrete04` 单轴材料

| 层 | 交付 |
|---|---|
| `feajs-materials` | `boucwen.rs`（Bouc–Wen–Baber–Noori：`F=αkoε+(1−α)koz`；`dz/dε=[A−ν(β|dε||z|^{n−1}z+γ dε |z|^n)]/η`；`A=Ao−δA e,ν=1+δNu e,η=1+δEta e`；隐式后向 Euler + Newton（每步固定初值 `z=0.01`）`tol=1e-8/maxIter=20`；解析隐函数切线；`signum(0)=-1`、零增量重算切线、`z=0` 切线 `ko`；`initial_tangent=α·ko+(1−α)·ko·Ao`；未收敛/奇异/非有限回滚 trial 并报 `convergence`/`nonFinite`；参数校验 9 必填）· `concrete04.rs`（Popovics 受压 `r=Ec0/(Ec0−fpc/epsc0)` + Karsan–Jirsa 残余应变/卸载线 `E_un=min(σ_min/(ε_min−ε_p),Ec0)`（截断时有效 `ε_p=ε_min−σ_min/Ec0`）+ 指数受拉 `ft·beta^((ε−εcr)/(etu−εcr))` + 割线卸载/再加载 + 压碎/受拉失效 + `ε==0` 方向/历史切线规则 + `|Δε|<f64::EPSILON` 零增量；参数校验 4 必填 + `ft/etu/beta` 可选默认 `0/0/0.1`）· 两材料完整 `UniaxialMaterial` + `snapshot/restore_state` · `lib.rs` 导出 · `registry.rs` 工厂 |
| `feajs-api` | `model_io.rs`：`UNIAXIAL_TYPE_NAMES` 6→8（`Concrete04`、`BoucWen`），`uniaxial_from_state` 参数读取 + 状态恢复；M6.5 支持矩阵文档同步 |
| `feajs-wasm` / facade | `classes.rs` 新增 `BoucWen` / `Concrete04` 类（构造校验 + getters + `kind`）；`MatSpec::from_js` 支持 2 种 `kind` 与可选键（`Concrete04` 5 参数 quirk 由 registry 复现）；`lib.rs` 导出；`build.mjs` node/web 导出 + `index.d.ts`（45 个 wasm 导出类 + `UniaxialMaterialSpec`） |
| golden / 探针 | `oracle/cases/M7_materials_{boucwen,concrete04}.py` → `tests/golden/M7_materials_{boucwen,concrete04}.json`（BoucWen 8 协议 114 点；Concrete04 9 协议 138 点；容差 1e-8；旧 21 个 golden 未改；总 23；原协议数值逐位未变）· `oracle/probes/probe_{boucwen,concrete04}.py`（golden 复现 max diff 0；rate 无关、初始切线 `Ao≠1`、`setStrain(0)` 后 ko、n=10 多根、极端告警、峰前 `Ec0` 截断、`DBL_EPSILON` 零增量、参数个数、正值取负、5 参数 quirk） |
| 测试 | Rust `feajs-materials` +17 单测（67 total；BoucWen 9 + Concrete04 8，含 M1 峰前卸载/`DBL_EPSILON`、M3 `Ao≠1`、M2 多根/大步长反向/失败回滚/非有限）· `crates/feajs-api/tests/m7_materials.rs` 7 tests（新增修订回归）· `m6_5_save_restore.rs` 24 tests（全内置材料列表 8 种）· JS `tests/js/m7_materials.test.ts` 10 tests（两 golden 桁架逐点应力、构造/校验、`Ao≠1` 初始切线/零应变步、Concrete04 峰前卸载切线、FiberSection `{kind}`、两材料 JSON+二进制快照续算） |
| 示例 | `examples/materials_boucwen_concrete04.js`（BoucWen 40 步闭环滞回 + Concrete04 18 步循环 + 纤维截面压弯 6 步；`examples/README.md` 30 个） |
| 文档 | `docs/specs/M7-03-materials-boucwen-concrete04.md` · `docs/00` §3m/头部/§4/§5 · `README.md` · `docs/02` M7 状态脚注 · `docs/specs/M6-5-save-restore.md` §4.2/§4.6 · `docs/guide/api-materials.md` / `site/guide/materials.md` · `docs/04` · `packages/fea.js/README.md` · `docs/guide/api-model.md` / `site/guide/model.md` · `examples/README.md` 等 |

**M7-03 关键数字**：

- 参数/公式：见 spec M7-03 §2/§3；OpenSees 3.8 参数签名 `BoucWen tag alpha ko n gamma beta Ao deltaA deltaNu deltaEta`（9 必填）、
  `Concrete04 tag fpc epsc0 epscu Ec0 <ft etu <beta>>`（4 必填，5 参数仅 ft 时受拉忽略，默认 `beta=0.1`）。
- golden 对拍（Rust `m7_materials.rs --nocapture`，容差 1e-8；断言更严 ≤1e-10/≤1e-9）：
  BoucWen 114 点 `max|Δσ|=1.421e-14`、`max|ΔE_t|=3.411e-13`；Concrete04 138 点 `max|Δσ|=4.441e-16`、
  `max|ΔE_t|=4.547e-13`（Python 独立参考：BW `≤1.5e-14/2.3e-13`、C04 `≤2.2e-16/4.6e-13`；无放宽）。
- 独立 OpenSees 扫描（scratch）：Concrete04 24 组/1152 点 0 失败/0 超差 `1.776e-15 / 1.819e-12`（审查同集修复前
  5 组失败 max `0.6447/1144` → 修复后 0 组 `2.665e-15 / 1.819e-12`）；BoucWen 26 组/740 点收敛 25 组 738 点
  0 超差 `1.137e-13 / 1.364e-12`，极端 `n=0.5, ε=1000` 返回 `convergence` 回滚（OpenSees 告警返回
  `938693.108`）；`Ao≠1` 初始切线差 0；90 组强非线性 `n>1` 72 组/312 点匹配、18 组 `convergence` 回滚。
- 快照续算（Rust + JS，`toJSON`/`fromJSON` 与 `saveBinary`/`loadBinary`）：BoucWen 与 Concrete04 均
  `max diff = 0.000e0`（≤1e-12 断言）；`m6_5_save_restore` 6→8 材料往返通过。
- 示例：BoucWen `peak σ=46.945879`、`min σ=-47.125582`、闭环耗能 `0.095365`；Concrete04 受压峰值 `-4.000000`、
  受拉峰值 `0.400000`、耗能 `0.009177`；纤维截面 6 步末 `ux=0.300000`、`base Rx=32.0174`、`N=-1188.5572`、`M=-3207.7215`
  （修订后实跑：BoucWen 固定初值 `z=0.01` 使纤维截面末位略变，已回填）。
- 与 OpenSees 行为差异（详见 spec M7-03 §5）：OpenSees 对数值不做范围校验（BoucWen 接受任意有限值、Concrete04
  正值压缩参数静默取负、`beta≤0` 产生 NaN），fea.js 以 `badArgs` 拒绝；BoucWen 可选 `tol/maxNumIter` 未暴露（固定
  默认 1e-8/20）；**BoucWen 未收敛/奇异/非有限：OpenSees 告警并返回最后迭代值，fea.js 报错并回滚 trial**；
  收敛协议上的响应（应力/切线/零增量/`ε==0`/5 参数 quirk/`Ec0` 截断/Newton 初值/`Ao` 初始切线/`DBL_EPSILON`）与
  OpenSees 对齐到浮点舍入，不宣称完全一致。

**不改动**：既有 `LoadControl` / `DisplacementControl` 行为、既有材料/单元/截面公式、既有 golden（原 21 个；M7-03 仅新增 2 个）、既有测试与 `docs/reviews/`。

## 1c. M7-04（优先级 7 第一批）交付：`NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` 四种静力收敛算法

| 层 | 交付 |
|---|---|
| `feajs-analysis` | 新增 `algorithms.rs`（`Eval{r,jac}` / `EvalFn` / `Conv::{Step,Resid}` / `AlgoSpec` / `run_algorithm` / `line_search`（Armijo `c=1e-4` + GLL 最近 10 步参考）/ `broyden_update`（good Broyden 逆更新）/ `bfgs_update`（不假设对称的展开式）/ `aa_candidate`（Anderson(m) type-II，岭 `1e-12·tr/m`）/ `invert_dense`（稠密高斯-约当）/ `validate_fields`）；`Algorithm` 新增 `NewtonLineSearch{tol,max_iter,eta,min_alpha}`、`Broyden{tol,max_iter}`、`BFGS{tol,max_iter}`、`KrylovNewton{tol,max_iter,max_dim}`；`run_newton_step` 分派 `run_load_algorithm`（含 `AlgoSpace::Diaphragm` 投影路径，`‖T αΔu_r‖₂`；`MinUnbalDispNorm` 经 `run_newton_step` 自动支持）；`run_disp_ctrl_step_algorithm`（增广 `(非受控自由 dof 增量, t)`，残差判据）；`validate_nonlinear_algorithm` 接受 6 种非线性算法；新增 `validate_arc_length_algorithm`（**仅允许 `NewtonRaphson` / `ModifiedNewton`**；四新算法 + `ArcLength` → `badArgs`，`run(0)` 同）；**删除** `run_arc_length_step_algorithm` 新算法增广路径；`transient.rs` 对 4 新变体 `unimplemented` |
| `feajs-wasm` / facade | 新增 4 个 wasm 类（构造器校验 `tol>0` 有限、`maxIter>=1`、`eta/minAlpha∈(0,1)`、`maxDim∈1..=8` 整数；默认 `tol=1e-10, maxIter=30, eta=0.5, minAlpha=1e-4, maxDim=4`；camelCase getters + `kind`；未知键按既有 `parse_algo_opts` 忽略；`null`/`undefined` 选项视同缺省取默认）；`__feajsRegisterClass` 登记 + `analysis("static", { algorithm })` 按 `instanceof` 解析 7 种（裸 `{kind}` 仍 `unimplemented`；**`ArcLength` + 四新算法在 `analysis` 构造期 → `badArgs`**）；`analysis("transient")` 新算法 `unimplemented`；`build.mjs` node/web 双入口导出 + `index.d.ts` 4 类声明 + static `algorithm` 联合 7 种（49 个 wasm 导出类） |
| 测试（Rust） | `crates/feajs-api/tests/m7_algorithms.rs` **16 tests**：Concrete01 1-DOF/2-DOF 链 LC、Steel01 LC/DC、BoucWen n=10 大应变 + Krylov 9<10 与 `maxIter=9` 对照、DC 链、ArcLength 拒绝四新算法（`run(1)`/`run(0)`）+ 2-DOF Steel01（Δs=0.1/0.5）/Concrete01（Δs=0.01）`NewtonRaphson`/`ModifiedNewton` 约束/残差/回滚、MinUnbalDispNorm、刚性隔板壳墙、NLS 近峰/非凸保护、`max_iter=1` 回滚逐位 + 续跑、参数校验与 `run(0)`、高刚度绝对步长假收敛、3×2 网格 NLS 反例 |
| 测试（JS） | `tests/js/m7_algorithms.test.ts` **10 tests**（构造/默认含 `null`/未知键/校验、5 种模型对照、BoucWen Krylov 优势、DC 链、ArcLength 拒绝四新算法 + 2-DOF Newton/Modified 约束/回滚、MinUnbal、高刚度假收敛、3×2 网格 NLS 反例、错误路径/transient/run(0)） |
| 示例 | `examples/advanced_algorithms.js`（Concrete01 5 算法对照 + BoucWen `KrylovNewton 9<10` 与 `maxIter=9` 回滚 + ArcLength 仅 Newton/Modified 2-DOF Steel01 约束回归 + 四新算法 `badArgs`；**15/15 checks**；`examples/README.md` 30→31） |
| 文档 | `docs/specs/M7-04-solvers.md` · 本报告 §1c/§2/§3/§4/§5/§6/§7 · `docs/00` 头部/§3n/§4/§5 · `docs/02` M7 状态脚注 · `README.md` · `docs/guide/api-analysis.md` / `site/guide/analysis.md` · `docs/04-feajs-JS-API设计.md` · `packages/fea.js/README.md` · `examples/README.md` |

**M7-04 关键数字**：

- 迭代数（`tol=1e-10`；Rust `m7_algorithms.rs --nocapture` 与 JS 同断言）：
  - Concrete01 1-DOF 软化 `LoadControl 0.5×8`：Newton/NLS/Krylov `[4×8]`、Broyden/BFGS `[4,4,4,5,5,5,5,5]`；
  - Concrete01 2-DOF 链 `LoadControl 0.25×8`：Newton/NLS/Krylov `[4×8]`、Broyden/BFGS `[5×8]`；
  - Steel01 杆 `LoadControl 1.0×5`：五种均 `[2,2,3,2,2]`；
  - BoucWen n=10 单步 `P=970`：Newton/NLS `[10]`、Broyden/BFGS `[13]`、**Krylov `[9]`**（`maxIter=9` 时 Newton `convergence`/回滚、Krylov 成功）；
  - Concrete01 链 `DisplacementControl node3 ux −0.003×8`：Newton/NLS/Krylov `[3×8]`、Broyden `[4,4,4,4,4,4,5,5]`、BFGS `[9,9,9,9,10,10,10,11]`；
  - Concrete01 1-DOF `ArcLength Δs=0.003×15`（**仅 NewtonRaphson / ModifiedNewton**）：`[1×15]`；四新算法 + `ArcLength` → `badArgs`；刚性隔板壳墙 2 步：五种均 `[2,1]`；`MinUnbalDispNorm` 1 步：五种均 `[4]`。
- 与 NewtonRaphson 最大位移/反力/轴力差：Concrete01 1-DOF `4.996e-16`；2-DOF 链 LC `2.819e-14`；BoucWen `1.07e-14`；DC 链 `max|Δt|=3.546e-11`、`max|Δu2|=2.771e-14`；ArcLength（Newton/Modified）`max|Δt|=8.882e-16`、`max|Δu|=6.939e-18`；隔板墙 `4.441e-16`；MinUnbal `≤2e-15`；均满足 ≤1e-8 断言。**审查修订新增**：2-DOF Steel01 ArcLength Δs=0.1/0.5 与 Concrete01 Δs=0.01（Newton/Modified）逐步 `|‖Δu‖−Δs|` 实测量级 1e-17~1e-16（断言 ≤1e-12）、回滚 `toJSON()`/time/disp/reactions 逐位不变；高刚度 Steel01 `E=1e12` 默认 `tol=1e-10` 五种算法均 `it=1 norm=2e-12` 但残差 `0.95`，`tol=1e-12` Newton `it=3` 残差 0。
- 回滚：`max_iter=1` 四种算法 `FeaError::Convergence { iter: 1, norm: 6.250e-4, test: "<算法名>" }`；失败后 `toJSON()` 逐位不变，续跑 1 步 `iterations=[4]`、`time=0.5` 成功。
- `NewtonLineSearch` 如实说明：在已扫描单模型上未观察到「Newton 在 `maxIter` 内失败而 NLS 成功」；深度软分支两者均失败但 NLS 残差 `1.285856e-6` vs Newton `1.421219e-2`；纤维推覆柱 `step=50, maxIter=15`（NLS `3.264584e-3`）、`step=60, maxIter=30`（`1.345000e-1`）与并行复合杆部分场景 NLS 反而先失败（详见 spec §5.4）。**多 DOF 反例修正**：3×2 网格 Steel01（load=20, step=1, 5 步, maxIter=100）Newton 失败（`NormDispIncr iter=100 norm=8.781189e-1`），NLS `[2,5,5,3,2]` 与 Broyden `[2,29,25,4,2]` / BFGS `[2,36,37,4,2]` / Krylov `[2,5,8,3,2]` 成功，末态差 `1.776e-15 / 3.553e-15 / 5.551e-16`；NLS 不是 Newton 的普遍替代。
- 全量验证（审查修订后）：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **432 passed / 0 failed / 2 ignored**（416 + `m7_algorithms.rs` 16）· `pnpm --filter fea.js build:release` ✓（wasm raw **1,430,348 B** / Node zlib gzip-9 **496,092 B**；较 416 基线 1,380,581 / 479,837 +49,767 / +16,261 B；较 0a081de −8,773 / −3,044 B；gzip 余量 15,908 B ≈3.1%；≤1,572,864 / ≤512,000 ✓）· `pnpm test` **33 files / 225 tests passed**（32·215 + 10）· `node examples/*.js` **31/31**（`advanced_algorithms.js` 15/15 checks）· goldens **23** 未改 · `pnpm --filter feajs-web build` ✓ · `pnpm --filter feajs-web test:e2e` **11 passed** · `pnpm docs:build` ✓ · `grep -rn "codex\|审查\|M[0-9]-" site --include=*.md` 空。

**不改动**：既有 `Linear` / `NewtonRaphson` / `ModifiedNewton` 行为、既有积分器/材料/单元/截面公式、既有 23 golden、既有 Rust 416 / JS 215 测试、M6.5 快照 schema、`docs/reviews/`。

## 1d. M7-05（优先级 5）交付：`GeneralizedAlpha`（Chung–Hulbert 1993）与 `ExplicitDifference`（中心差分显式）

| 层 | 交付 |
|---|---|
| `feajs-analysis` | `transient.rs`：`GeneralizedAlphaOptions` / `GeneralizedAlpha::{new, validate}`（默认 `rhoInf=1`；单参数映射、双参数 `alphaM/alphaF` 成对校验、`rhoInf` 交叉校验、显式 `gamma/beta` 充分稳定条件）、`ExplicitDifference` 单元结构、`TransientIntegrator::{GeneralizedAlpha, ExplicitDifference}`；`TransientContext::{explicit_diagonal_inv_mass, run_generalized_alpha, run_explicit_difference}`（GA：加权方程 + Newmark 运动学 + Rayleigh 4 项 `K_eff` + 首步 t=0 平衡自动 `a_0`（仅在有质量自由 dof 子空间求解，零质量自由 dof `a_0=0`；缩减奇异清晰 `badArgs`）+ 加权外载 `(1−α_f)P_{n+1}+α_f P_n` + 既有 Newton/Modified/Linear 收敛/回滚；Explicit：合并同位置质量三元组 + 相对容差 `1e-12·max_diag` 判定非对角 + 仅 `alphaM` 阻尼 + Taylor 起步/中心差分 + `P(t_n)` 位移推进 + `P(t_{n+1})` 平衡求 `v/a` + 无跨步历史 + 超临界非有限 `nonFinite`） |
| `feajs-api` | `Session::run_transient_integrator_into` 分派两新积分器；`run(0)` 先统一检查 `rigidDiaphragm`（三种积分器均 `unimplemented`）→ 校验 GA 参数与 Explicit 质量/阻尼；步首取 `P(t_old)`（`load_old`）供 GA/Explicit 使用；快照/回滚无新状态字段 |
| `feajs-wasm` / facade | `GeneralizedAlpha` / `ExplicitDifference` 两个 wasm 类（构造校验、`null`/`undefined` 缺省、未知键 `badArgs`、camelCase getters + `kind`）；`analysis("transient")` 五种积分器统一要求注册类实例（`instanceof` 校验；裸 `{kind}` 对象 → `badArgs` 含提示；未知键/未知 kind `badArgs`）；`ExplicitDifference`/`Newmark`/`HHT`/`TRBDF2` 均登记 facade 类构造器；`lib.rs` 导出；`build.mjs` node/web 导出 + `index.d.ts` 两类声明 + transient `integrator` 联合类型 5 种 |
| 测试（Rust） | `crates/feajs-api/tests/m7_transient.rs` **26 tests**（原 16 + 审查修订 10；GA 参数/独立 alphaM/alphaF + dt 变化/Path-Trig 加权外载/零质量转梁首步/ρ=0.5 耗散与二阶收敛/run(1) vs run(n)/time=0 重开/隔板 run(0)；Explicit 旋转集中质量容差 + 一致质量仍拒/alphaM 特征多项式与大 dt/非线性提交回滚/快照） |
| 测试（JS） | `tests/js/m7_transient.test.ts` **14 tests**（原 9 + 审查修订 5；五种积分器实例契约与裸对象/未知键拒绝、旋转集中质量容差、GA 零质量转梁首步、隔板 run(0) 一致、GA Path/Trig、ρ=0.5 耗散、run(1) vs run(n)、dt 变化、time=0 重开） |
| 示例 | `examples/transient_integrators.js`（SDOF 自由 5 方案误差/能量漂移/`rhoInf=0` 衰减 + 阶跃受迫解析 + 2-DOF 链 Rayleigh 4 项 GA vs Newmark + 显式稳定/超临界/一致质量/`betaK`/零质量拒绝；**16/16 checks**；`examples/README.md` 31→32） |
| 文档 | `docs/specs/M7-05-transient-integrators.md` · 本报告 §1d/§2/§3/§4/§5/§6/§7 · `docs/00` 头部/阶段/§3o/§4/§5 · `docs/02` M7 状态脚注 · `README.md` · `docs/guide/api-analysis.md` / `site/guide/analysis.md` · `docs/04-feajs-JS-API设计.md` · `packages/fea.js/README.md` · `examples/README.md` |

**M7-05 关键数字**：

- **GeneralizedAlpha 参数**：默认 `rhoInf=1 → α_m=α_f=0.5, γ=0.5, β=0.25`；`rhoInf=0.8 → (1/3, 4/9, 11/18, 25/81)`；`rhoInf=0.5 → (0, 1/3, 5/6, 4/9)`；`rhoInf=0 → (-1, 0, 1.5, 1)`；显式 `alphaM=0, alphaF=1/3` 与 `rhoInf=0.5` 等价（getter `rhoInf` 反推 `(1+α_m)/(2−α_m)`，`validate()` 交叉校验一致；仅给 `gamma/beta` 默认 `rhoInf=1`）；`gamma ≥ 1/2−α_m+α_f`、`beta ≥ (γ+1/2)²/4`（充分条件；反例：`α_m=−0.7347, α_f=0.4367, γ=0.5293, β=1.6714` 在仅 `γ≥1/2` 时独立 3×3 复算 `Ω=1 → ρ=1.0654761618`，`Ω∈[0.5,10]` 扫描最大 `1.0767063765 @ Ω≈0.85`）。
- **谱半径/耗散**：导出参数族 `rhoInf=0`：Ω=0.5→`0.9842429788`、Ω=1→`0.9065633333`、Ω=2→`0.7071067812`、Ω=5→`0.3989892810`、Ω=10→`0.2425356250`；`rhoInf=0.5`：Ω=0.5/1/2/5/10→`0.9990113987 / 0.9893127860 / 0.9371323065 / 0.7864275521 / 0.6825284215`；`rhoInf=0.8`：`0.9999601108 / 0.9994746140 / 0.9952858630 / 0.9679093850 / 0.9297917672`；`rhoInf=1` 恒 1。实测 `rhoInf=0`、Ω=2（`dt=0.2`）每步包络衰减 `0.70622447` vs 理论 `0.70710678`；`rhoInf=0.5` 同条件衰减 `0.93888652` vs 谱半径 `0.9371323065`；`rhoInf=1` `max|u|=1.000000`。
- **解析误差（SDOF `m=1,k=100`，自由振动 63 步 `dt=0.02`）**：`rhoInf=1` `3.646962e-2`、`rhoInf=0.8` `3.849682e-2`、`rhoInf=0` `1.876945e-1`；`rhoInf=1` 减半：`dt=0.01 → 9.190152e-3`、`dt=0.005 → 2.299317e-3`；`rhoInf=0.8` 减半 `9.700323e-3 → 2.427043e-3`（比 `3.969/3.997`）、`rhoInf=0` `4.972120e-2 → 1.259879e-2`（比 `3.775/3.947`）；与 `Newmark(0.5,0.25)`（一致 `a_0`）`max|Δu,Δv| = 2.842171e-14`、`max|Δa,ΔR| = 4.646949e-12`；3-DOF 链 100 步 `1.534328e-12`；梁 + Rayleigh 4 项 `1.776357e-15`；Steel01 非线性 `rhoInf=1` vs Newmark `1.707100244e-4 (u) / 2.224094525e-4 (v)`；`rhoInf=0.5` 时域值见上。
- **受迫/阻尼**：阶跃 `P=1` 最大误差 `rhoInf=1 → 6.589021e-5`、`0.8 → 6.954856e-5`、`0 → 3.568165e-4`；Rayleigh（`αM=0.2, βK=0.002`）解析误差 `rhoInf=1 → 1.444650e-4`、`0.5 → 2.171052e-4`；4 项 Rayleigh vs Newmark `|Δu,Δv| = 1.554312e-12`、`|Δa,ΔR| = 3.118295e-9`、vs 解析 `9.403899e-6`。
- **非线性/回滚/快照**：Steel01 `P=1.5` 40 步 GA `rhoInf=0.8` 迭代 `[2×6, 3, 2×33]`（max 3）、`max|u|=0.167298`、`ModifiedNewton vs Newton` `8.175322e-12`；线性 `ModifiedNewton vs Newton` `0`；`max_iter=1` 失败回滚 `toJSON()` 逐位不变；GA 回滚+续算 vs 连续 5 步 `0`；GA JSON+二进制快照中断续算 `0`（JS ≤1e-12）。
- **ExplicitDifference**：自由振动离散解析（`u_n=cos nθ, cosθ=1−ω²dt²/2`）`dt=0.05` 200 步 `|Δu|=1.310e-14 / |Δv|=1.275e-13 / |Δa|=1.311e-12`；解析 `cos ωt` 误差 `dt=0.02 → 9.225232e-3`、`0.01 → 2.276602e-3`（比 4.052）、`0.005 → 5.673035e-4`（比 4.013）；阶跃 `dt=0.005 → 8.246465e-6`、`0.0025 → 2.061752e-6`；斜坡 `P=t` 首步 `u_1=0`（逐位，`P_0=0`）、`t=1.0` `u=0.010545065` vs 解析 `0.010544021`（`1.044343e-6`）；`αM=0.5` 解析误差 `7.480057e-5`、`|u(0.5)|=0.227910`；3-DOF vs Newmark `dt=0.002` 50 步 `3.528180e-7`；集中质量 `m_tot=1.05` 首步 `u1=0.995238095238`；超临界 `dt=0.3`（`ωdt=3`）8 步 `|u|=2.435424e6`，400 步 `nonFinite`（消息含 `conditionally stable`）；一致质量/`betaK`/零质量 → `badArgs`（`run(0)` 即校验）；快照 Rust `0` / JS ≤1e-12。**审查修订新增**：旋转集中质量梁 θ=0/π/4/0.3/1.2 `run(0)/run(1)` 通过（合并三元组 + `1e-12·max_diag` 容差；一致质量 θ=0/0.3/1.2 仍拒）；`alphaM=0.5` 特征多项式残差 `2.220446e-16`，`dt=0.199` 衰减有界、`dt=0.2`（ωdt=2 边界）±1 有界交替、`dt=0.201` 50 步 `max|u|=1.516892e3`；非线性 Steel01 提交/回滚/续算差 `0`、JSON+二进制逐位；GA 零质量 `rz` 梁首步 `u=[1.000000e-4,2.000000e-5,3.000000e-5]`、`rhoInf=1` vs Newmark 差 `0`；隔板 `run(0)` 三种积分器均 `unimplemented`；GA `alphaM=-0.5,alphaF=0.25` 独立递推差 `2.671641e-12`（dt 变化 10 步），Path/Trig 加权外载差 `2.664535e-15/8.881784e-16`，`run(1)` 循环 vs `run(n)` 差 `0`，`time=0` 重开差 `0`。
- **全量验证（2026-12-21，M7-05 审查修订后工作树，最终实跑）**：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **458 passed / 0 failed / 2 ignored**（432 + `m7_transient.rs` 26）· `pnpm --filter fea.js build:release` ✓（wasm raw **1,286,853 B** / Node zlib gzip-9 **443,051 B**；较修前 1,454,362 / 504,833 −167,509 / −61,782 B；gzip 余量 **68,949 B ≈13.5%**）· `pnpm --filter feajs-web check:budget` ✓（软阈值 ≥508,000 警告，未触发）· `pnpm test` **34 files / 239 tests passed**（33·225 + `m7_transient.test.ts` 14）· `node examples/*.js` **32/32**（`transient_integrators.js` 16/16 checks）· goldens **23** 未改 · `pnpm --filter feajs-web build` ✓ + `test:e2e` **11 passed** · `pnpm docs:build` ✓ · site 内部词 grep 空。未 `git add/commit/push/reset`；`docs/reviews/` 未改。**超出计划**：release profile `opt-level="z"` 使 wasm raw/gzip 大幅下降（原 `opt-level=3` 1,459,820/506,726 → `z` 1,286,853/443,051），测试用 dev profile 不受影响。

**不改动**：既有 `Newmark` / `HHT` / `TRBDF2` 行为、既有 3 种瞬态积分器路径、既有 golden、既有 432 Rust / 33·225 JS 测试、M6.5 快照 schema、`docs/reviews/`。

## 1e. M7-06（优先级 9 前半）交付：`responseSpectrum` 反应谱分析

| 层 | 交付 |
|---|---|
| `feajs-analysis` | 新增 `response_spectrum.rs`：`SpectrumCombine::{Srss, Cqc}`、`ResponseSpectrumOptions`、`ResponseSpectrumMode`、`ResponseSpectrumCombined`、`ResponseSpectrumResult`；`validate_spectrum`（非空/有限/`T>=0` 严格递增/`Sa>=0`）、`interpolate_spectrum`（分段线性 + 端点常值外推、点值精确）、`cqc_correlation`（Der Kiureghian 1981 等阻尼：`8ζ²(1+r)r^{3/2}/((1−r²)²+4ζ²r(1+r)²)`，`r=ω_i/ω_j`）、`solve_response_spectrum`（`Domain::clone()` 上 `solve_eigen` + `assemble_mass_matrix` → `r`（每节点 `direction` dof = 1，固定 dof 不参与）→ `Γ_i = φ_iᵀMr`、`M_eff_i = Γ_i²`、`M_tot = rᵀMr`、`mass_ratio`；`Sa_i = interp(T_i)`、`Sd_i = Sa_i/ω_i²`、`Sv_i = Sa_i/ω_i`、`u_i = Γ_i φ_i Sd_i`、`V_i = M_eff_i Sa_i`；SRSS / CQC 逐 dof 位移与基底剪力、负二次型截 0、非有限 → `nonFinite`；`M_tot<=0` → `badArgs("no mass in direction")`；`mode_correlation`：CQC 为 `ρ`（上三角计算镜像 → 逐位对称、对角 1），SRSS 为单位阵；`eigen` 错误原样透传）；`eigen.rs` 仅 `assemble_dense` 可见性 `pub(crate)`（无逻辑改动）；`lib.rs` 重导出 |
| `feajs-api` | `Session::response_spectrum(&mut self, &ResponseSpectrumOptions) -> Result<ResponseSpectrumResult, FeaError>`（调用 `solve_response_spectrum(&self.domain, opts)`；只读不改状态）；`lib.rs` 重导出选项/结果/辅助函数 |
| `feajs-wasm` / facade | `Model.responseSpectrum(opts: JsValue) -> Result<JsValue, JsValue>` + `parse_response_spectrum_opts`（普通对象校验、未知键 `badArgs`、`spectrum` 仅 `number[][]` 对（非数 `badArgs`/非有限 `nonFinite`）、`direction` **必填** 0-based 整数、`numModes`/`combine`/`damping` 可选且 `null`/`undefined` 取默认）；返回 `{ numModes, direction, combine, damping, totalMass, modes[]（mode/eigenvalue/omega/frequency/period/participationFactor/effectiveModalMass/massRatio/spectralAccel/spectralDisp/spectralVel/baseShear）, combined{ displacements: Float64Array, baseShear, massRatioSum, combine }, modeCorrelation: number[][] }`；`build.mjs` `index.d.ts` 增选项/模态/组合/结果接口与 `Model.responseSpectrum`；无新 wasm 类（仍 51 个） |
| 测试（Rust） | `crates/feajs-api/tests/m7_response_spectrum.rs` **9 tests**：1-DOF 解析与默认值；插值边界/外推/点值精确；谱校验错误；`cqc_correlation` 对称/对角/极限/正定；2-DOF 链独立解析振型手算（SRSS/CQC/ρ）；3-DOF 链独立手算（3 模态 + 2 模态、ρ 对称/正定、CQC vs SRSS 关系、ζ 影响）；2D 悬臂梁 direction 0/1/越界/无质量方向/默认 numModes；错误路径与 eigen 错误透传（无质量/机构/软化/隔板/溢出）；`toJSON()` 逐位只读（冷/暖）+ eigen 不变 |
| 测试（JS） | `tests/js/m7_response_spectrum.test.ts` **7 tests**：1-DOF 解析/字段/类型；默认值（`null`/`undefined`/显式）与插值边界；3-DOF 链手算（SRSS/CQC/ρ/正定/2 模态/ζ 影响）；悬臂梁方向 0/1 与错误；选项校验（未知键/非对象/谱/方向/numModes/combine/damping）；eigen 透传错误；`toJSON()` 逐位只读（冷/暖）+ eigen 仍可用 |
| 示例 | `examples/response_spectrum.js`（3 层剪切型框架 `k=1000, m=1`、`numModes=3`、谱 `[[0,0.3],[0.1,0.8],[0.5,0.5],[2.0,0.1]]`：模态表 + SRSS/CQC 顶层位移/基底剪力/massRatioSum + 独立手算对照；1-DOF `u=Sd`、`V=m·Sa`；**11/11 checks**；`examples/README.md` 32→33） |
| 文档 | `docs/specs/M7-06-response-spectrum.md` · 本报告 §1e/§2/§3/§4/§5/§6/§7 · `docs/00` 头部/阶段/§3p/§4/§5 · `docs/02` M7 状态脚注 · `README.md` · `docs/guide/api-model.md` / `site/guide/model.md` · `docs/guide/api-analysis.md` / `site/guide/analysis.md` · `docs/04-feajs-JS-API设计.md` · `packages/fea.js/README.md` · `examples/README.md` |

**M7-06 关键数字**：

- 1-DOF（`k=100, m=2, Sa=0.3`）：`λ=50`、`ω=7.071067811865`、`T=0.888576587632`、`Γ=√2`、`M_eff=M_tot=2`、`u=Sa/ω²=0.006`（JS `|Δ|=1.73e-18`）、`V=m·Sa=0.6`（`1.11e-16`）、`massRatioSum=1`；斜谱 `[[0,0.2],[1,1]]` → `Sa=0.910861270105`、`u=0.018217225402`（手算 ≤1e-12）。
- 2-DOF 链：`λ=[38.19660112501051, 261.8033988749895]`、`Γ=[1.3763819204711736, 0.3249196962329063]`、`M_eff=[1.894427190999916, 0.10557280900008409]`、`massRatioSum=1.0`；独立手算 max diff：模态 `1.110e-16`、SRSS `5.204e-18`、CQC `5.204e-18`；`ρ12(0.05)=8.855714762375e-3`、`ρ12−ρ21=-1.735e-18`；SRSS `V=0.813885635340` < CQC `V=0.814547888418`。
- 3-DOF 链：`λ=[19.806226419516175, 155.49581320873708, 324.6979603717467]`、`Γ=[1.6559705552113635, 0.47395245819915666, -0.18201809701220634]`、`M_eff=[2.7422384797270314, 0.22463093263302333, 0.033130587639944954]`、`massRatioSum=1.0000000000000002`；独立手算 max diff：模态 `5.684e-14`、SRSS `5.551e-16`、CQC `5.551e-16`；`ρ(0.05)` 逐位对称/对角 1/Cholesky 正定（`ρ12=7.533582466544e-3`、`ρ13=3.456696873395e-3`、`ρ23=6.686201902822e-2`）；SRSS `V=0.823308320289` < CQC `0.824663017666`；顶层 `u` SRSS `0.018274886504` > CQC `0.018266705558`（模态 3 反号）；2 模态 SRSS `V=0.822931960826` / CQC `0.823930913909` / `massRatioSum=0.988956470787`。
- 2D 悬臂梁（2 单元一致质量 + 端节点质量 `ux=uy=1`）：`M_tot(dir0)=23/3=7.666666666667`、`M_tot(dir1)=55/7=7.857142857143`（手算 `massMatrix` 核对）；`max|ΔΓ|=2.735954`；SRSS `V=2.014556203176 (x)` vs `0.662617201028 (y)`；顶层 `ux=0.015244345989` vs `uy=15.572857618907`；全 6 模态 `massRatioSum=1`；集中质量 2 单元 `M_tot_y=7.5`、`rz` 方向 `badArgs no mass in direction`；4 单元一致质量默认 `numModes=6`、`massRatioSum=0.998925155437`、`M_tot_y=59/7`。
- 插值：点值精确（`T_i` 恰在谱点 `==`）；`T<Tmin`/`T>Tmax` 端点常值；段内线性 ≤1e-12。错误路径与透传全按 spec §4。只读：冷/暖 `toJSON()` 逐位一致；eigen 前后特征值逐位一致。
- 全量验证（2026-12-21 实测）：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **467 passed / 0 failed / 2 ignored**（458 + `m7_response_spectrum.rs` 9）· `pnpm --filter fea.js build:release` ✓（wasm raw **1,301,234 B** / Node zlib gzip-9 **447,584 B**；gzip 余量 **64,416 B ≈12.6%**；较 M7-05 1,286,853 / 443,051 +14,381 / +4,533 B）· `pnpm --filter feajs-web check:budget` ✓（raw ≤1,572,864 / gzip ≤512,000；软阈值未触发）· `pnpm test` **35 files / 246 tests passed**（34·239 + 7）· `node examples/*.js` **33/33**（`response_spectrum.js` 11/11 checks）· goldens **23** 未改 · `pnpm --filter feajs-web build` ✓ + `test:e2e` **11 passed**（2.6 min）· `pnpm docs:build` ✓ · site 内部词 grep 空。未 `git add/commit/push/reset`；`docs/reviews/` 未改。

## 1f. M7-07（优先级 4）交付：recorder 更多字段 + save/restore 打磨（快照保留 recorder / envelope 历史）

| 层 | 交付 |
|---|---|
| `feajs-api`（`session.rs` / `lib.rs`） | 新增 `ElementField::{AxialForce, BasicForce, BasicDeformation, SectionForce, SectionDeformation, Stress, Strain}`（`as_str()`/`parse()`）与 `RecorderSpec::Element { element, field, component }`（保留 `ElementAxial` 兼容：等价 `field=AxialForce, component=0`）；`validate_recorder_spec` 创建期校验：节点存在 + `dof < ndf`；元素存在（缺失 `notFound`）；**旧 `RecorderSpec::ElementAxial` 特判调用 `Session::axial_force`**（不支持轴力元素保持基线 `unimplemented`，消息 `element {tag} ({type}) has no axialForce`，与 `el.axialForce()` 一致）；新 `RecorderSpec::Element` 字段响应 `None` → `badArgs`（含元素 tag/field/type）；`component` 越界 → `badArgs`（含 tag/field/component/length）；`sample_value` 按字段取分量（元素缺失/`None`/长度不足 → `NaN`，不 panic；不改变 `record_step` 成功/失败语义）；Envelope 自动同步（`max/min/absMax/count` 语义不变：NaN 计 `count` 不参与极值、并列保留首次） |
| `feajs-api`（`model_io.rs`） | 快照新增顶层与二进制 `Session` 记录 `recorders[{spec,times,values}]`、`envelopes[{spec,count,max,maxTime,min,minTime,absMax,absMaxTime}]`（旧快照缺字段按空列表兼容）；`spec` 规范化为 `{kind:"node", node, dof, response}` / `{kind:"element", element, field, component}`（旧 `ElementAxial` → `axialForce/0`，恢复后为 `Element` 新形态）；非有限样本/极值编码为字符串标签 `"NaN"`/`"Infinity"`/`"-Infinity"`（`times` 必须有限，编码端校验）；恢复校验严格键白名单（对象/`spec` 按 `kind`）、等长、`times` 数值、字段/分量与当前元素响应（复用 `validate_recorder_spec`，缺失引用/不支持/越界 → `badArgs`）、包络 `count==0` 全 NaN / `count>0` 全 NaN 或全有限且 `max>=min`、`absMax∈{max,min}`、`|absMax|=max(|max|,|min|)`、时刻自洽（`max==min→maxTime==minTime`、`absMax==max→absMaxTime==maxTime`、`absMax==min→absMaxTime==minTime`）；`±Infinity` 仅 recorder 样本可编码，envelope 极值/时刻 `count>0` 拒绝；`check_serializable` 仅保留 `uniformExcitation` 拒绝（自定义/插件仍 `unimplemented`）；`SessionExtras` 白名单增 `recorders`/`envelopes` |
| `feajs-wasm` | `parse_recorder_spec`：键白名单增 `component`；`field` 七种字符串（保持旧 `axialForce` 无 `component` 走 `ElementAxial` 路径）；`component` 缺省/`null`/`undefined` → 0，非数/非有限/负数/小数/超 `usize` → `badArgs`；节点给非 `null` 的 `component`/`field`、单元给非 `null` 的 `dof`/`response` → `badArgs`（`null`/`undefined` 视同未给，`get_prop` 语义）；`recorder` / `envelopeRecorder` 共用并同步生效；`{element, field:"axialForce"}`（`component` 缺省/`null`/0）保持旧 `ElementAxial` 路径；`RecorderSpec::Element` 校验由 `Session` 完成 |
| `packages/fea.js` | `scripts/build.mjs` `index.d.ts` 无新 wasm 类（仍 51）；新增 `ElementField`、`RecorderOptions` 联合类型；`recorder(opts: RecorderOptions)` / `envelopeRecorder(opts: RecorderOptions)`；`docs`/guides 同步 |
| 测试（Rust） | `crates/feajs-api/tests/m7_recorders.rs` **16 tests**：弹性梁/纤维梁/`ForceBeamColumn2D` `axialForce`/`basic*`/`section*` 全分量与查询逐位一致；`FourNodeQuad`（12）/`Tri31`（3）/`ShellMITC4`（24）`stress`/`strain` 一致；`Envelope` 新字段与历史重算一致 + NaN 计数/首次并列；旧 `ElementAxial` 兼容、规范化与**不支持元素错误码 `unimplemented`（`FourNodeQuad`/`ZeroLengthSection`，新显式字段 → `badArgs`）**；不支持字段/`component` 越界 → `badArgs` 且不追加；缺失元素 `notFound`；快照 7 recorder + 2 envelope 往返、中断续跑逐字节一致；NaN/±Infinity 样本与空/全 NaN/有限包络往返；畸形 28 变异 + 1 二进制变异全部 `badArgs`；**envelope 时刻自洽/`±Infinity` 回归 7 类变异**；**记录期响应变短（自定义 Element 3→1 维）写 `NaN`**；**恢复后新增 recorder/envelope 索引追加**；**非单调 `times` 往返**；旧 JSON/二进制缺字段兼容 |
| 测试（JS） | `tests/js/m7_recorders.test.ts` **15 tests**：梁/纤维梁/`ForceBeamColumn2D`/quad/tri31/shell 字段与 `ElementRef` 查询逐位一致；选项契约（未知键、未知/不支持字段、缺 field、错句柄、混用、`component` 非法 8 类、越界 3 类、消息含 tag/field/length；`component:null` / 节点 `component:null`/`field:null`/`response:null` 视同缺省且非 null 拒绝）；`envelopeRecorder` 新字段与历史重算一致 + 空包络 NaN getter + `clear`；快照保留 5 recorder/2 envelope、`toJSON`/`fromJSON` 与 `saveBinary`/`loadBinary` 逐字节一致、恢复后 2 步续跑 == 连续 4 步、字节一致；**恢复后经 `element(tag)` 新增 recorder/envelope 并正确追加**；手工 NaN/±Infinity 样本与空/全 NaN 包络 JS 侧恢复与续步；**envelope 时刻自洽/`±Infinity` 7 类变异 `badArgs`**；**非单调 `times` 往返与末尾追加**；畸形快照 26 项变异 `FeaError("badArgs")`；**旧 `ElementAxial` 对 `FourNodeQuad`/`ZeroLengthSection` → `FeaError.code === "unimplemented"`**；旧 JSON 缺字段兼容 |
| 示例 | `examples/recorders_snapshot.js`（2D 悬臂梁 6 recorder + 2 envelope、2D `FourNodeQuad` 3 recorder + 1 envelope：连续 4 步 vs 第 2 步 JSON/二进制快照续 2 步逐字节一致、字段与查询逐位一致、包络与历史一致；**35/35 checks**；`examples/README.md` 33→34） |
| 文档 | `docs/specs/M7-07-recorders-snapshot.md` · `docs/specs/M6-5-save-restore.md`（支持矩阵/§4.8 schema/校验/错误表）· 本报告 §1f/§2/§3/§4/§6/§7 · `docs/00` 头部/阶段/§3q/§4/§5 · `docs/02` M7 脚注 · `README.md` · `docs/guide/api-model.md` / `site/guide/model.md` · `docs/guide/api-analysis.md` / `site/guide/analysis.md` · `docs/04-feajs-JS-API设计.md` · `packages/fea.js/README.md` · `examples/README.md` |

**M7-07 关键数字**：

- 字段一致性：`ElasticBeamColumn2D`（2 步）：`axialForce`/`basicForce[0..3]`/`basicDeformation[0..3]` 记录末值 == `Session::axial_force`/`basic_force`/`basic_deformation` 逐位（Rust `==`）；`DispBeamColumn2D`（Legendre 3）：`sectionForce[0..6]`/`sectionDeformation[0..6]`/`axialForce`/`basicForce` 一致；`FourNodeQuad`（12）`Tri31`（3）`ShellMITC4`（24）`stress`/`strain` 一致；JS 侧 `===` 同值；示例 35/35 checks。
- 创建校验：`component` ∈ `{0,1,2}` 合法（`basicForce`）、`3` → `badArgs`（`length 3`）；`axialForce` `1` → `badArgs`（length 1）；`sectionForce` `6` → `badArgs`（length 6）；`stress`/`strain` `12`/`24` 越界 → `badArgs`；Truss `basicForce`/`basicDeformation`/`sectionForce`/`sectionDeformation`/`stress`/`strain` → `badArgs`（消息含 `element 1`、字段名、`does not support field`）；弹性梁 `section*`/`stress`/`strain` → `badArgs`；quad `axialForce`/`basic*`/`section*` → `badArgs`；缺失元素 → `notFound`。
- Envelope：4 步 `sectionForce[4]` 包络与由 recorder 历史独立重算 `max/min/absMax` + 首次时刻逐位一致；`count` NaN 计入、不参与极值、并列保留首次（直接 `Envelope::update` 覆盖）；示例 disp 包络 `max=6.3000e-1 @t=4`、quad `stress[0]` 包络 `max=1.1439e+0`。
- 快照：7 recorder + 2 envelope 模型 JSON 2 步快照 → 恢复 → 续 2 步，`rj.to_json_string() == rb.to_json_string() == cont.to_json_string()`、`rj.to_binary() == rb.to_binary() == cont.to_binary()` 逐字节；7 个 recorder `times == [1,2,3,4]`、`values` 与连续逐位一致；legacy `ElementAxial` 规范化为 `Element{ field:AxialForce, component:0 }`；`rb.to_binary() == bin`、`rj.to_json_string() == json`。
- NaN/±Inf 往返：手工 `[1.25, NaN, -0.5, +∞, -∞]` + 3 个包络（有限 `count=3`、全 NaN `count=2`、空 `count=0`）：JSON 含 `"NaN"`/`"Infinity"`/`"-Infinity"` 字符串标签、`serde_json` 可严格解析；JSON/二进制往返逐字节一致；恢复后 `values[1].is_nan()`、`±∞` 保持、空/全 NaN 包络 getter 仍 NaN；恢复后继续 1 步追加有限样本（`values[5]` 有限、包络 `count` 正确/有限极值）。JS 侧同样恢复并续步通过。
- 旧快照兼容：删除 JSON `recorders`/`envelopes` → 加载成功、空列表、重发空数组与原始 JSON 逐字节一致；从二进制 `Session` 记录移除两字段 → 加载成功、`to_json_string() == json`。`uniformExcitation`/自定义仍 `unimplemented`（既有测试保持）。
- 畸形快照：Rust 28 变异 + 二进制 `values` 等长变异、JS 26 变异全部在 `fromJSON`/`loadBinary` 阶段 `badArgs`（路径 `recorders[i]`/`envelopes[i]`/`spec`、字段/分量/长度/缺失引用/包络自洽/标签）；另 envelope 时刻自洽/`±Infinity` 回归各 7 条全部 `badArgs`。
- 审查修订回归（实测）：`FourNodeQuad`/`ZeroLengthSection` 旧 `ElementAxial` → `unimplemented` 且消息 `unimplemented: element 1 (<type>) has no axialForce`（`el.axialForce()` 同；新显式字段 → `badArgs`；`ZeroLengthSection` basic 长 2）；`ForceBeamColumn2D` 记录 basic/basicDeformation/section/sectionDeformation 长 3/3/6/6 与查询零差异；响应变短（mock 3→1 维）component 2 记 `NaN`、component 0 记 4.0、包络 `count=1` 全 NaN；恢复后新增 recorder/envelope 索引 1，旧 `times=[1,2,3]`、新 `[3]`、包络 `count=3/1`；非单调 `times=[2,1,0.5,3]` JSON/二进制往返稳定并追加 `1`；`component:null`→0、节点 `component:null`/`field:null`/`response:null` 视同未给。
- 全量验证（2026-12-22 实测；审查修订后）：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **483 passed / 0 failed / 2 ignored**（467 + `m7_recorders.rs` 16）· `pnpm --filter fea.js build:release` ✓（wasm raw **1,316,507 B** / Node zlib gzip-9 **452,994 B**；较初始 M7-07 1,315,954 / 452,940 +553 / +54 B，较 M7-06 +15,273 / +5,410 B；gzip 余量 **59,006 B ≈11.5%**）· `pnpm --filter feajs-web check:budget` ✓（raw ≤1,572,864 / gzip ≤512,000）· `pnpm test` **36 files / 261 tests passed**（35·246 + 15）· `node examples/*.js` **34/34**（`recorders_snapshot.js` 35/35 checks）· goldens **23** 未改 · `pnpm --filter feajs-web build` ✓ + `test:e2e` **11 passed** · `pnpm docs:build` ✓ · site 内部词 grep 空。未 `git add/commit/push/reset`；`docs/reviews/` 未改。初始提交 `46c2153`；独立审查结论 **不通过（0 Blocker / 1 Major / 6 Minor / 3 Nit）→ 审查修订完成**。

## 1g. M7-08（优先级 9 后半）交付：`modalDamping` 模态阻尼（按振型指定阻尼比）

| 层 | 交付 |
|---|---|
| `feajs-analysis` | 新增 `modal_damping.rs`：`ModalDamping{num_free, mode_indices, omegas, zetas, mode_shapes, c_trip}`（`matvec(ndof, x)`）；`solve_modal_damping(&Domain, &[(usize, f64)])`（校验：`ratios` 非空 / `ζ` 有限且 `0 <= ζ < 1` / 重复 mode / `mode < n_free` / 无自由 dof / 隔板 `unimplemented`；`solve_eigen(&mut clone, max_mode+1)` 与 `assemble_mass_matrix` + `assemble_dense`（与 `eigen` 完全同源、只读）；`w_i = M φ_i`、`C = Σ (2 ζ_i ω_i) w_i w_iᵀ` 上三角镜像 → 逐位对称；自由 dof → 全 dof 索引三元组 `c_trip`，只存非零）；`lib.rs` 重导出；`transient.rs`：`TransientContext::{run_newmark, run_hht, run_tr_trap, run_tr_bdf2, run_generalized_alpha, run_explicit_difference}` 增 `modal: Option<&ModalDamping>`，`newmark_family_inner` / `bdf2_inner` / `generalized_alpha_inner` / `damping_matvec_into` 接入（`K_eff`：Newmark 族 `w·a1·C_modal`、TRBDF2 BDF2 `k_h·C_modal`、GA `(1−α_f)·a1·C_modal`；残差/反力/首步 `a_0` 经 `damping_matvec_into` 加 `C_modal·x`；`need_damp` 含 `modal.is_some()`；`ExplicitDifference` 双重拒绝）；`lib.rs` 导出 `ModalDamping` / `solve_modal_damping` |
| `feajs-api` | `Session.modal_damping: Option<ModalDamping>`；`set_modal_damping(&[(usize, f64)])`（成功后清空 Rayleigh 4 项与 `K_0`/`K_c` 缓存；失败不改状态）、`clear_modal_damping()`、`modal_damping()` 只读视图；`set_rayleigh_full` 清空 `modal_damping`（互斥、后设置者生效）；`run_transient_integrator_into`：`modal` 一次克隆传入各积分器（`run(1)` 循环 ≡ `run(n)`、无跨步缓存）；`ExplicitDifference` + modal → `badArgs`（参数校验之后、`steps == 0` 之前 → `run(0)` 也校验）；`model_io::check_serializable`：`modal_damping.is_some()` → `unimplemented`（消息 `cannot serialize session with modal damping: …`；`to_json_value`/`to_json_string`/`to_binary`/`save_binary` 均经此）；`lib.rs` 重导出 `ModalDamping` / `solve_modal_damping` |
| `feajs-wasm` / `fea.js` | `Model.modalDamping(opts)` + `parse_modal_damping_ratios`（普通对象校验、键白名单仅 `ratios`、未知键/缺失/非数组/空/非 pair/长度≠2/非数 → `badArgs`；mode 负/小数 → `badArgs`、NaN/±Inf → `nonFinite`；`ζ ∈ [0,1)` 与重复 mode 由 Rust 校验）；`Model.clearModalDamping()`（无参）；`build.mjs` `index.d.ts` 增 `modalDamping(opts: { ratios: [number, number][] }): void;` 与 `clearModalDamping(): void;`；无新 wasm 类（仍 51）；release 重建 |
| 测试（Rust） | `crates/feajs-api/tests/m7_modal_damping.rs` **15 tests**（2-DOF 解析隔离/衰减包络/O(dt²)；Rayleigh 等价 6 组；四积分器衰减 + iterations/norms；`run(1)` vs `run(n)` + dt 变化 + t=0 重开；GA 首步 `a_0`（独立 2×2 参考）+ 反力 `C v`；互斥/clear/查询；校验/错误路径；`ExplicitDifference` 拒绝；快照拒绝 + 只读；六 solver；非线性回滚/续算/切线时刻；悬臂梁一致质量；Path 加权外载）+ `feajs-analysis` 单测 **+2** |
| 测试（JS） | `tests/js/m7_modal_damping.test.ts` **10 tests**（解析/隔离/收敛；Rayleigh 等价 6 组；四积分器；run(1) vs run(n)/dt/重开；GA 首步 a0 + 反力；互斥/clear/ζ 规则；25+ 错误类 + 机构/无质量/软化/无自由 dof/隔板；Explicit 拒绝 + Rayleigh 恢复；快照拒绝/清除恢复/只读；Steel01 回滚/1-DOF 等价/d.ts） |
| 示例 | `examples/modal_damping.js`（2-DOF 解析 + Rayleigh 等价 + 四积分器 + 首步/反力 + 互斥/快照/Explicit/错误码 + 悬臂梁 + Steel01 屈服后重新 modalDamping；**46/46 checks**；`examples/README.md` 34→35） |
| 文档 | `docs/specs/M7-08-modal-damping.md` · 本报告 §1g/§2/§3/§4/§5/§6/§7 · `docs/specs/M6-5-save-restore.md`（拒绝项）· `docs/00` 头部/阶段/§3r/§4/§5 · `docs/02` M7 脚注 · `README.md` · `docs/guide/api-analysis.md` / `site/guide/analysis.md` · `docs/04-feajs-JS-API设计.md` · `packages/fea.js/README.md` · `examples/README.md` |

**M7-08 关键数字**：

- 公式：`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`（自由 dof 子空间；`ΦᵀMΦ = I` → `ΦᵀCΦ = diag(2ζ_iω_i)`，`C` 对称半正定、秩 ≤ r；固定 dof 行/列为 0）。
- 2-DOF 链（`k = 100, m = 1`）：`λ = 150 ∓ 50√5 = 38.19660112501051 / 261.8033988749895`、`ω1 = 6.180339887499`、`ω2 = 16.180339887499`；`ζ = [0.05, 0.02]`、`dt = 0.002`、1000 步、Newmark + 一致 `a0 = −ω²u0`：模态 1 隔离 `max|u−u_exact| = 6.862320e-5`、`max|q2| = 1.649e-14`；模态 2 隔离 `1.219334e-3`、`max|q1| = 6.534e-14`；`|q1(T)| = 0.519947 ≤ e^{−ζ1ω1T} = 0.539003`；`O(dt²)`：`dt = 0.004/0.002/0.001` → `1.611247e-4 / 4.028279e-5 / 1.007095e-5`（比值 `4.000 / 4.000`）。
- 与 Rayleigh 2 参数等价（`αM = 0.613049516849971`、`βK = 1.304951685e-4`；`u0 = [0.3, −0.2]`、`v0 = [0.1, 0.05]`，60 步 `dt = 0.01`）：max`|Δ(u, v, a, R_free)|` Newmark `8.881784e-16`、HHT(0.9) `1.442402e-12`、HHT(1.0) `8.881784e-16`、TRBDF2 `1.044498e-12`、GA(ρ∞=0.8) `2.160050e-12`、GA(ρ∞=1.0) `8.881784e-16`（均 ≤ 1e-9）。
- 四积分器衰减（`ζ = [0.06, 0.03]`，`dt = 0.002`，1000 步，Newton）：Newmark `6.151534e-5`、HHT(0.9) `7.727971e-5`、TRBDF2 `1.230521e-4`、GA(ρ∞=0.8) `6.496207e-5`；`iterations` 最大 2、`norms` 最大 `6.0e-17`–`7.4e-17`。
- `run(1)` 循环 vs `run(n)`（四积分器，8 步）：全部 `0.000e0`；`dt` 变化 / `t=0` 重开有限。
- GA 首步 `a_0`（`v0 = [0.3, −0.2]`、`P0 = [0.2, −0.1]`、`dt = 0.01`、ρ∞=0.8）：`a0 = [0.005645531, 0.029134662]`（`C v0 = [1.943545e-1, −1.291347e-1]`）；与独立 2×2 参考 `4.337e-19 / 1.110e-16 / 1.421e-14`；a0 去掉 `C v0` → `a_1` 差 `9.742e-2`；modal vs Rayleigh 首步 `1.421e-14`。
- 反力：`max|R_free − (K u + M a + C v)| = 1.077e-14`、`max|C v| = 1.796368`、固定端 `R[0] = −46.3994`、自由 dof `R[2]/R[4] = −2.477e-11 / 1.254e-12`。
- 六 solver（四积分器 × 6）：与 `bandGeneral` 最大差 `0 – 4.663e-15`；悬臂梁一致质量：GA 解析 `1.180e-5`，modal vs Rayleigh `1.969e-14 – 3.819e-14`；Path 加权外载 HHT `0.000e0` / GA(ρ∞=0.5) `1.421e-14`。
- 非线性：Steel01 弹性 `ω = 10` → 屈服后重新调用 `ω = √10 = 3.162277660`；`max_iter = 1` → `convergence`（`iter = 1, norm = 4.962779e-5`）回滚 `time = 0`/位移/反力不变；1-DOF modal vs Rayleigh(`αM = 2ζω`) `0.000e0`。
- 拒绝：`ExplicitDifference` `run(0)`/`run(1)` → `badArgs`（消息含 `ExplicitDifference does not support modal damping`）；快照 `toJSON`/`saveBinary` → `unimplemented`（消息含 `modal damping`），`clearModalDamping()` 后 `toJSON()` 逐位恢复、`saveBinary` 往返一致；`eigen` 前后逐位不变。
- 全量验证（2026-12-22 实测，最终）：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **500 passed / 0 failed / 2 ignored**（483 + 13 + 2）· `pnpm --filter fea.js build:release` ✓（wasm raw **1,327,053 B** / Node zlib gzip-9 **456,650 B**；较 M7-07 +10,275 / +3,566 B；gzip 余量 **55,350 B ≈ 10.8%**）· `pnpm --filter feajs-web check:budget` ✓ · `pnpm test` **37 files / 271 tests passed**（36·261 + 10）· `node examples/*.js` **35/35**（`modal_damping.js` 46/46 checks）· goldens **23** 未改 · `pnpm --filter feajs-web build` ✓ + `test:e2e` **11 passed** · `pnpm docs:build` ✓ · site 内部词 grep 空。未 `git add/commit/push/reset`；`docs/reviews/` 未改。

**不改动**：无模态阻尼（默认）时 `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` / `ExplicitDifference` 行为逐位不变（`modal = None` 路径与既有相同）；既有 483 Rust / 36·261 JS / 34 examples / 23 goldens 未改；M6.5 快照 schema 未改（仅新增拒绝条件）；`docs/reviews/`。

## 1h. M7-09（优先级 8 第一批）交付：`equalDOF` 与 `rigidLink`（`bar` / `beam`）约束

| 层 | 交付 |
|---|---|
| `feajs-core` | `domain.rs`：`EqualDof{master, slave, dofs}`（0-based dof）、`RigidLinkKind::{Bar, Beam}`、`RigidLink{kind, master, slave}`；`Domain.{equal_dofs, rigid_links}`（`new`/`clone` 同步）；`has_constraints()`（diaphragms ∨ equal_dofs ∨ rigid_links）；`constrained_slave_dofs(tag)`；`diaphragm_slave_dofs(axis)`（axis 0→{1,2,3}、1→{0,2,4}、2→{0,1,5}）；`rigid_link_slave_dofs(kind, ndm, ndf)`（bar = 平动 `0..min(ndm,ndf)`、beam = 全部 `0..ndf`）；`add_equal_dof` / `add_rigid_link`（全部 `badArgs`：节点存在、`master != slave`、dofs 非空/`< ndf`/调用内不重复、**同一从 dof 未被既有约束占用**、beam 的 `(ndm,ndf) ∈ {(2,3),(3,6)}`；失败不改状态、不改 stamp）；`add_diaphragm` 增 dof 级冲突检查（隔板 ↔ equalDOF / rigidLink 双向）；单测 +1 |
| `feajs-analysis` | `diaphragm.rs::build_transform`：`ndf != 6` 检查改为仅隔板存在时执行；追加 `equalDOF` 行（`u_s[d] = u_m[d]`）与 `rigidLink` 行（bar 平动 1.0 直传；beam 2D `ux_s = ux_m − Δy·rz_m`、`uy_s = uy_m + Δx·rz_m`、`rz_s = rz_m`；3D `u_s = u_m + θ_m × Δx`、`θ_s = θ_m` 展开为 6 行）→ 同一 `raw` 表经 `resolve` 递归展开（链合成、环 `badArgs` `cyclic`、固定从 dof `badArgs`、固定主 dof 项消失）；`constraint_pos` 纵深防御；`resolve` 环消息改为 `constraints (rigidDiaphragm/equalDOF/rigidLink): cyclic …`（保留 `cyclic`）；`static_analysis.rs` 5 处路由 `has_constraints()`（线性 `run_static_step_with_constraints`、Newton `run_newton_step_with_constraints`、M7-04 `AlgoSpace::Retained`、DC / ArcLength → `unimplemented` 消息含 `rigidDiaphragm/equalDOF/rigidLink`）；`transient.rs::TransientContext::new`、`eigen.rs`、`modal_damping.rs` 同样改 `has_constraints()` + 消息列出三类约束 |
| `feajs-api` | `Session::{equal_dof(master, slave, &[usize]), rigid_link(RigidLinkKind, master, slave), equal_dof_count(), rigid_link_count()}`；`run_transient_integrator_into` / `run_arc_length_into` 约束检查改 `has_constraints()`（`run(0)` 也校验）；`model_io.rs`：JSON 顶层 `equalDofs` / `rigidLinks`（追加在 `diaphragms` 之后）、二进制记录 `EqualDof` / `RigidLink`（tag = 序号，位于 `Diaphragm` 之后、`PlainPattern` 之前）；`equal_dof_from_state` / `rigid_link_from_state`（键白名单、缺字段、类型错、未知 `type` → `badArgs`）+ 逐条走 `add_equal_dof` / `add_rigid_link`；旧快照缺字段/缺记录 → 空列表；未知二进制记录消息列出 `EqualDof` / `RigidLink`；`lib.rs` 重导出 `RigidLinkKind` |
| `feajs-wasm` / `fea.js` | `Model.equalDOF(master, slave, dofs)`（`Option<JsValue>` 参数 → 缺失 `badArgs`；`node_tag_from` 句柄校验；`dofs` 须 `Array`、非空、每项有限整数 `1..=ndf` → 转 0-based 调 Rust；`NaN`/±Inf → `nonFinite`）；`Model.rigidLink(type, master, slave)`（`type` 须字符串 `"bar"`/`"beam"`，未知 → `badArgs`）；`build.mjs` `index.d.ts` 增 `equalDOF(master: Node, slave: Node, dofs: number[]): void;` / `rigidLink(type: "bar" \| "beam", master: Node, slave: Node): void;`；无新 wasm 类（仍 51）；release 重建 |
| 测试（Rust） | `crates/feajs-api/tests/m7_constraints.rs` **24 tests**：equalDOF 1D 串联/主固定/链+菱形/环；2D 全 dof vs 部分 dof 解析；3D 双柱轴向；多步 LoadControl × 7 算法 + MinUnbal；P-Delta；bar 2D 转动自由 / 从节点加载 / 3D bar；beam 2D 偏心杠杆项 / 链 / 3D 刚体运动学 + 静力等效；全套校验错误与冲突（含隔板双向、固定从 dof）；不支持路径（5 积分器 × run(0)/run(1)、eigen、modalDamping、responseSpectrum、DC、ArcLength）；隔板回归 + 混用；快照往返 / 续算 / 旧快照 / 畸形（JSON 28 变异 + 二进制 5 变异） |
| 测试（JS） | `tests/js/m7_constraints.test.ts` **14 tests**（1D equalDOF 解析 + 约束力 + ΣR；主固定；链与环；2D 全/部分 dof；多步算法；bar 2D 转动自由；bar 从节点加载 + 反力平衡；beam 2D 杠杆项；beam 3D 刚体运动学 + 等效荷载；校验错误（1-based / NaN nonFinite / 冲突 / ndf=2 beam）；不支持路径；快照往返/二进制/续算；旧快照 + 畸形；d.ts） |
| 示例 | `examples/constraints_equal_dof_rigid_link.js`（equalDOF 1D/2D/3D + bar + beam 2D/3D + P-Delta + 错误/不支持 + 快照；**35/35 checks**；`examples/README.md` 35→36） |
| 文档 | `docs/specs/M7-09-constraints-equal-dof-rigid-link.md` · `docs/specs/M6-5-save-restore.md`（支持矩阵 / `equalDofs` `rigidLinks` / `EqualDof` `RigidLink` 记录 / §4.9；`imposedMotion` 仍不支持）· 本报告 §1h/§2/§3/§4/§5/§6/§7 · `docs/00` 头部/阶段/§3s/§4/§5 · `docs/02` M7 脚注 · `README.md` · `docs/guide/api-model.md` / `site/guide/model.md` · `docs/04-feajs-JS-API设计.md` · `packages/fea.js/README.md` · `docs/guide/README.md` · `docs/guide/examples.md` / `site/guide/examples.md` · `examples/README.md` |

**M7-09 关键数字**：

- 语义：`equalDOF`：`u_s[d] = u_m[d]`（同号 dof）；`rigidLink("bar")`：从节点平动 `0..min(ndm,ndf)` = 主节点、转动不约束；`rigidLink("beam")`：2D `ux_s = ux_m − Δy·rz_m`、`uy_s = uy_m + Δx·rz_m`、`rz_s = rz_m`；3D `u_s = u_m + θ_m × Δx`（`ux_s = ux_m + Δz·ry_m − Δy·rz_m` 等）、`θ_s = θ_m`；与隔板 dir=1/2/3 公式逐项一致（单轴特例）。
- equalDOF 1D（k = 500，P = 30）：`u2 = u3 = 0.06`（无约束 `0.12`）；`N1 = 30`、`N2 = 0`；`R = [−30, +30, −30]`、`ΣR = −30`；主固定：`u2 = 0`（逐位 0）、`u3 = 0.06`、`R = [0, −30, 0]`；链 `2←3←4` 与菱形逐位一致（`u = 0.06`）；环 → `badArgs`（`cyclic`），状态不变。
- equalDOF 2D（H=10，EA=8000，EI=200000，P=12）：全 dof `[0,1,2]` → `ux2 = ux3 = 4PH³/(39EI) = 0.006153846153846154`、`rz2 = rz3 = −0.00023076923076923076`（顶端单元等转角剪切型变形，端弯矩非零）；部分 dof `[0]` → `ux = 7PH³/(48EI) = 0.00875`、`rz2 = −0.00075`、`rz3 = +0.000375`；无约束 `ux3 = 0.16`、`rz3 = −0.012`、`ux2 = 0.05`、`rz2 = −0.009`。
- equalDOF 3D 双柱（H=4，EA=2000，V=10）：`uz2 = uz4 = −0.01`（逐位相等）；`N1 = N2 = −5`；`R1z = R3z = +5`、`R2z = −5`、`R4z = +5`、`ΣRz = +10`；其余分量 0。
- rigidLink bar 2D（P = 27）：`ux2 = ux3 = 0.005`、`rz2 = −0.00075`、`rz3 = +0.0015`（`|Δrz| = 2.25e-3` → 转动不约束）；从节点 `(15, −6)`：`ux = 0.025`、`uy = −0.0075`、`rz2 = −0.00375`、`rz3 = 0`；`R3 = (−15, +6, 0)`、`R2 = (+15, −6, 0)`、`R1 = (−15, +6, 0)`；`ΣFx = −15`、`ΣFy = +6`、对原点 `ΣMz = +180`；bar 3D：从节点平动 = 主节点（≤1e-11 与自由模型一致）、`rx/ry ≠ 0`、`rz = 0`（无扭转）、从节点转动固定为 0；`ΣF = −P`、对原点 `ΣM = −(32, −4, −14.5)`。
- rigidLink beam 2D（`Δ=(2,1)`，F=(10,0)）：`ux2 = 0.0191666667`、`rz2 = −0.003`、`ux3 = 0.0221666667`、`uy3 = −0.006`（杠杆项）、`rz3 = −0.003`；`R3x = −10`；对原点 `ΣMz = +110`；链 `2→3→4` == 单条 `2→4`（累积偏移，≤1e-11）。
- rigidLink beam 3D（`Δ=(1.2,−0.8,0.6)`，`F=(3,−4,5)`、`M=(1.5,−2.5,0.75)`）：`u3 = u2 + θ2 × Δ`（≤1e-10）、`θ3 = θ2`（≤1e-12）；主节点位移 == 无约束模型施加 `(F, M + Δ×F)`（≤1e-11）；`ΣF = −F`、对原点 `ΣM` 平衡。
- P-Delta（`A=10, E=30000, I=100`，轴向 −80，侧向 1.0 × 8 步 → `Fx = 3.0`）：`ux = 3.0/(3EI/H³ + N/H) = 3/8.2 = 0.365853659`（无 P-Δ `3/9`）、`uy = −0.0266667`；约束模型与无约束孪生逐分量 ≤1e-12。
- 多步 LoadControl 0.25×4 × {Linear, Newton, ModifiedNewton, NewtonLineSearch, Broyden, BFGS, KrylovNewton} + MinUnbalDispNorm：`u = 0.015k`（`k=1..4`）、`u2 == u3` 逐位、每步 `N2 = 0`。
- 快照：JSON 往返逐字节；二进制往返逐字节、`toJSON` 与 JSON 路线一致；2 步中途快照（JSON/二进制）→ 恢复续 3 步 == 连续 5 步（逐位 + `toJSON` 逐字节）；旧快照（删去两字段）空约束兼容 → 可继续加约束；畸形 28 项 JSON 变异 + 5 类二进制变异（未知记录类型、tag 错位、未知 type、缺字段、删记录=旧二进制）全 `badArgs`。
- 全量验证（2026-12-22 实测）：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **527 passed / 0 failed / 2 ignored**（500 基线 + `m7_constraints.rs` 24 + `feajs-core` 单测 1）· `pnpm --filter fea.js build:release` ✓（wasm raw **1,350,109 B** / Node zlib gzip-9 **464,128 B**；较 M7-08 +22,086 / +7,008 B；gzip 余量 **47,872 B ≈ 9.4%**）· `pnpm --filter feajs-web check:budget` ✓ · `pnpm test` **38 files / 285 tests passed**（37·271 + `m7_constraints.test.ts` 14）· `node examples/*.js` **36/36**（`constraints_equal_dof_rigid_link.js` 35/35 checks）· goldens **23** 未改 · `pnpm --filter feajs-web build` ✓ + `test:e2e` **11 passed** · `pnpm docs:build` ✓ · site 内部词 grep 空。未 `git add/commit/push/reset`；`docs/reviews/` 未改。

**不改动**：`rigidDiaphragm` 行为与无约束模型行为逐位不变；既有 500 Rust / 37·271 JS / 35 examples / 23 goldens 未改；既有隔板错误消息保留 `rigidDiaphragm` 子串（新消息扩展为 `rigidDiaphragm/equalDOF/rigidLink`，既有断言不改）。

## 2. API 摘要

```ts
// 静力积分器（M7-01）
new ArcLength({ step })                                   // 位移范数柱面弧长 ‖Δu‖₂ = Δs（step > 0 有限）
new MinUnbalDispNorm({ dlambda1, Jd?, minLambda?, maxLambda? })   // 默认 Jd=5, minLambda=1e-8, maxLambda=1e6

m.analysis("static", {
  integrator: new ArcLength({ step: 0.003 }),
  algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
}).run(1);            // r.time = 荷载因子（可升后降）；r.norms[0] = 最终 ‖R_free‖₂

// 静力收敛算法（M7-04）
new NewtonLineSearch({ tol: 1e-10, maxIter: 30, eta: 0.5, minAlpha: 1e-4 })
new Broyden({ tol: 1e-10, maxIter: 30 })
new BFGS({ tol: 1e-10, maxIter: 30 })
new KrylovNewton({ tol: 1e-10, maxIter: 30, maxDim: 4 })

// 特征值 / 模态（M7-02）
const r = m.eigen(3); // 或 m.eigen() / m.eigen({ numModes: 3 })
// r = { numModes, eigenvalues[], frequencies[], periods[], modeShapes: Float64Array[] }

// 反应谱分析（M7-06）
const rs = m.responseSpectrum({
  spectrum: [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]], // [T (s), Sa (m/s²)]，非空、T 严格递增、Sa>=0
  direction: 0,               // 必填：0-based 每节点 dof 索引（ux=0, uy=1, rz=2）
  numModes: 3,                // 可省：默认 min(n_free, 6)
  combine: "CQC",             // 可省：默认 "SRSS"
  damping: 0.05,              // 可省：默认 0.05（CQC 用；SRSS 下校验后忽略）
});
// rs = { numModes, direction, combine, damping, totalMass,
//        modes: [{ mode, eigenvalue, omega, frequency, period, participationFactor,
//                  effectiveModalMass, massRatio, spectralAccel, spectralDisp, spectralVel, baseShear }],
//        combined: { displacements: Float64Array, baseShear, massRatioSum, combine },
//        modeCorrelation: number[][] }

// 时程积分器（M7-05；既有 Newmark / HHT / TRBDF2 不变）
new GeneralizedAlpha({ rhoInf: 0.8 })                       // 或 { alphaM, alphaF, gamma?, beta? }；默认 rhoInf=1
new ExplicitDifference()                                    // 无参数；对角/集中质量 + 仅 alphaM 阻尼
m.analysis("transient", { dt: 0.01, integrator: new GeneralizedAlpha({ rhoInf: 0.8 }), algorithm: new NewtonRaphson() }).run(1);
m.analysis("transient", { dt: 0.01, integrator: new ExplicitDifference(), algorithm: new Linear() }).run(1);

// 模态阻尼（M7-08；与 rayleigh 互斥，后设置者生效）
m.modalDamping({ ratios: [[0, 0.05], [1, 0.02]] });   // C = M Φ diag(2 ζ_i ω_i) Φᵀ M（Φ/ω 取自调用时刻 K、M；不自动更新）
m.clearModalDamping();                                // 回到默认无阻尼；快照恢复可用

// 主从约束（M7-09；静力 LoadControl 全算法 / MinUnbalDispNorm；与 rigidDiaphragm 同支持范围）
m.equalDOF(n2, n3, [1, 2]);                           // 从节点 n3 的 dof 1,2（1-based）= 主节点 n2 的同号 dof
m.rigidLink("bar", n2, n3);                           // 从节点平动 = 主节点（2D: ux,uy；3D: ux,uy,uz），转动不约束
m.rigidLink("beam", n2, n3);                          // 2D: ux_s = ux_m − Δy·rz_m、uy_s = uy_m + Δx·rz_m、rz_s = rz_m；3D: u_s = u_m + θ_m × Δx、θ_s = θ_m
// 不支持（与 rigidDiaphragm 一致 → FeaError("unimplemented")）：transient（5 积分器，含 run(0)）/ eigen / modalDamping / responseSpectrum / DisplacementControl / ArcLength
// 快照：toJSON() 的 equalDofs / rigidLinks（旧快照缺字段按空列表兼容）

// 记录器（M3-04 / M3-06；M7-07 单元字段泛化）
m.recorder({ node: n2, dof: "ux", response: "disp" });                    // disp（默认）/ vel / accel / reaction
m.recorder({ element: el, field: "axialForce" });                         // 标量（等价旧 ElementAxial）
m.recorder({ element: el, field: "basicForce", component: 1 });           // 0-based 分量
m.recorder({ element: el, field: "sectionForce", component: 5 });         // 纤维梁 section*（6 分量）
m.envelopeRecorder({ element: quad, field: "stress", component: 4 });     // 连续体/壳 stress/strain
// field ∈ axialForce | basicForce | basicDeformation | sectionForce | sectionDeformation | stress | strain
// 快照（M7-07）：toJSON()/saveBinary() 保留 recorders[{spec,times,values}] 与 envelopes[...] 历史
const snap = JSON.parse(m.toJSON());  // snap.recorders / snap.envelopes（旧快照缺字段按空列表）
```

- Rust：`Session::run_with(..., Integrator::ArcLength { step }, ...)` / `Integrator::MinUnbalDispNorm { .. }`、`Session::eigen(num_modes) -> Result<EigenResult, FeaError>`；`feajs-analysis` 导出 `run_arc_length_step` / `run_min_unbal_step` / `solve_eigen` / `EigenResult`。
- `ArcLength` 语义：**仅支持 `NewtonRaphson` / `ModifiedNewton`**（四种新算法 + `ArcLength` → `badArgs`，`run(0)` 同；JS `analysis` 构造期即拒绝）；步首 `R0 = P(t0) − f_int(u0)`、`q = K⁻¹ dP/dt`、`r = K⁻¹ R0`；`r = 0` 时 `Δu_pred = q·sign·Δs/‖q‖`（首步 `+1`，之后 `sign(q·Δu_prev)`），`r ≠ 0`（Path/Trig 非零初始荷载）解 `‖r + q·Δt‖ = Δs` 取方向一致的根；校正解 `K δu_r = R`、`K δu_q = dP/dt`，约束二次方程 `a δt² + b δt + c = 0`（`a=‖δu_q‖², b=2(Δu+δu_r)·δu_q, c=‖Δu+δu_r‖²−Δs²`），根选择取与当前 `Δu` 同向的根；收敛 `‖R_free‖₂ < tol`（每步至少 1 次校正）；收敛后写反力 + commit；方向状态随快照保存。
- `MinUnbalDispNorm` 语义：每步 `t += Δλ` 按 LoadControl 式 Newton（`Linear` 拒绝）；成功步后 `Δλ_next = sign(Δλ)·clamp(|Δλ|·Jd/max(k,1), minLambda, maxLambda)`（`k` = 该步迭代次数；首步固定 `dlambda1` 不裁剪，min/max 仅约束后续）；状态跨 `run(1)` 持久、新 `analysis` 重置；JS 未给 `algorithm` 时默认 `NewtonRaphson`。
- M7-04 算法语义：`LoadControl` / `MinUnbalDispNorm` 用 `‖αΔu‖₂ < tol`（隔板 `‖T αΔu_r‖₂`）；`DisplacementControl` 用 `‖R_free‖₂ < tol`；`ArcLength` 仅支持 `NewtonRaphson` / `ModifiedNewton`（四新算法 → `badArgs`）；`Broyden` / `BFGS` 每步 `H₀=J(x₀)⁻¹`、`s=αd`、`y=r_old−r_new`、`sᵀHy` / `yᵀs` 近零跳过，`BFGS` 用不假设对称的展开式并带失效时切线重置；`KrylovNewton` 为 Newton + Anderson(m) type-II（`maxDim∈1..=8` 默认 4，岭 `1e-12·tr/m`，AA 与纯 Newton 按残差择优）；`NewtonLineSearch` 为 Armijo `c=1e-4` + 最近 10 步 GLL 参考、`α←max(ηα,minAlpha)`、全部不满足取最小残差候选；失败 `FeaError::Convergence{test:"<算法名>"}` 并回滚。四种算法仅静力；`analysis("transient")` → `unimplemented`。`r.norms` / `testNorms()`：`LoadControl` / `MinUnbalDispNorm` 记录最终 `‖αΔu‖₂`（既有 Newton 为 `‖Δu‖₂`；隔板 `‖T αΔu_r‖₂`），`DisplacementControl` / `ArcLength` 为 `‖R_free‖₂`，`Linear` 为 `‖u_free‖₂`。**绝对步长容差**：`‖αΔu‖₂ < tol` 为绝对位移尺度判据，高刚度假收敛已实测并加回归（`E=1e12` 默认 tol 残差 0.95，收紧 tol=1e-12 残差 0）。
- `eigen` 语义：自由 dof 上 `K φ = λ M φ`（`K` = 当前切线刚度、`M` = 节点质量 + 单元质量）；`K` Cholesky → `C = L⁻¹ M L⁻ᵀ` → 循环 Jacobi（未收敛报 `convergence`, `test="Jacobi"`）→ 最大 `μ = 1/λ` → `φ = L⁻ᵀ y`；M-归一 `φᵀMφ = 1`、最大幅值分量取正；固定 dof 为 0；全 dof 振型长度 = 节点数 × ndf；**真正只读**（`Domain::clone()` 上装配 → `toJSON()` 逐位不变，不 commit、不改 `time`/位移/反力/查询缓存）。
- `responseSpectrum` 语义（M7-06）：`eigen(num_modes)` + `assemble_mass_matrix`（克隆上，只读）→ `r`（每节点 `direction` dof = 1，固定 dof 不入自由子空间）→ `Γ_i = φ_iᵀMr`、`M_eff_i = Γ_i²`、`M_tot = rᵀMr`、`mass_ratio = M_eff_i/M_tot`；`Sa_i = interp(T_i)`（分段线性；`T<=T_min → Sa(T_min)`、`T>=T_max → Sa(T_max)` 端点常值外推；`T==T_k` 精确）；`Sd_i = Sa_i/ω_i²`、`Sv_i = Sa_i/ω_i`、`u_i = Γ_i φ_i Sd_i`（全 dof，固定 dof 0）、`V_i = M_eff_i Sa_i = Γ_i² Sa_i`；SRSS：`u[j] = sqrt(Σ u_i[j]²)`、`V = sqrt(Σ V_i²)`；CQC：`ρ_ik = 8ζ²(1+r)r^{3/2}/((1−r²)² + 4ζ²r(1+r)²)`（`r=ω_i/ω_k`；`ρ_ii=1`、`ρ_ik=ρ_ki`、正定；`u[j] = sqrt(Σ_iΣ_k ρ_ik u_i[j]u_k[j])`、`V` 同理；负二次型截 0）；`modeCorrelation`：CQC 为 `ρ`、SRSS 为单位阵；默认 `numModes = min(n_free, 6)`、`combine="SRSS"`、`damping=0.05`；`damping ∈ (0,1)` 始终校验（SRSS 结果与 ζ 无关）；`direction` 必填 0-based；`M_tot<=0` → `badArgs("no mass in direction")`；`eigen` 错误（`K` 非 SPD / `M` 全零 / 正特征值不足 / `rigidDiaphragm` → `unimplemented`）原样透传；**真正只读**（`Domain::clone()`）。
- `GeneralizedAlpha` 语义（M7-05）：`M a_{n+1−α_m} + C v_{n+1−α_f} + f_int(u_{n+1−α_f}) = (1−α_f)P_{n+1} + α_f P_n`、Newmark 运动学（`γ, β`）；`K_eff = (1−α_m)·a0·M + (1−α_f)·[(1 + a1·βK)K_t + a1·βKinit·K_0 + a1·βKcomm·K_c + a1·αM·M]`（`a0=1/(βdt²), a1=γ/(βdt)`；`K_t` 在 `u_{n+1−α_f}` 处）；`t_old=0` 首步按 `t=0` 平衡自动确定 `a_0`；反力按最终 `n+1` 状态 `f_int + M a + C v − P_{n+1}`；收敛/回滚/`iterations/norms` 与既有瞬态一致；无新快照字段。`rhoInf=1`（默认）线性问题且 `a_0` 一致时 ≡ `Newmark(0.5,0.25)`；`HHT(α)`（`α∈[0.5,1]`）等价于 `GeneralizedAlpha({alphaM: 0, alphaF: 1−α})`。
- `ExplicitDifference` 语义（M7-05）：中心差分显式 `a_n = M⁻¹(P_n − f_n) − αM v_n`、Taylor `u_{n−1} = u_n − dt v_n + ½dt² a_n`、`u_{n+1} = 2u_n − u_{n−1} + dt² a_n`；`A_{n+1} = M⁻¹(P_{n+1} − f_{n+1})`、`v_{n+1} = (v_n + ½dt(a_n + A_{n+1}))/(1 + ½αM dt)`、`a_{n+1} = A_{n+1} − αM v_{n+1}`；外载位移推进取 `P(t_n)`（首步含 `P(0)`）、速度/加速度取 `P(t_{n+1})`；反力 `f_int + M a + C v − P_{n+1}`；`iterations=[1]`、`norms=[0]`；`Linear`/`NewtonRaphson`/`ModifiedNewton` 均接受但跳过迭代（M7-04 算法仍 `unimplemented`）；要求对角/集中质量（非对角非零 → `badArgs`）、自由 dof 质量 > 0（否则 `badArgs`）、仅 `alphaM` 阻尼（任一 `betaK* ≠ 0` → `badArgs`），`run(0)` 也校验；条件稳定 `ω_max·dt < 2`（不自动调 `dt`；超临界发散至非有限 → `nonFinite` 回滚）；`u_{n−1}` 由 Taylor 每步重建、无新快照字段。
- `equalDOF` / `rigidLink` 语义（M7-09）：`equalDOF` `u_s[d] = u_m[d]`（同号 dof，0-based 内部 / JS 1-based；`dofs` 非空、不重复、`< ndf`）；`rigidLink("bar")` 从节点平动 `0..min(ndm, ndf)` = 主节点、转动自由；`rigidLink("beam")` 2D（`ndm=2, ndf=3`）`ux_s = ux_m − Δy·rz_m`、`uy_s = uy_m + Δx·rz_m`、`rz_s = rz_m`；3D（`ndm=3, ndf=6`）`u_s = u_m + θ_m × Δx`、`θ_s = θ_m`（其余 `(ndm,ndf)` 组合 → `badArgs`，含 `ndf=2`）；主从链由 `resolve` 递归展开、环 → `badArgs`（`cyclic`）、主 dof 固定 → 从 dof 约束为 0、从 dof 已固定 → 求解期 `badArgs`；**同一 `(从节点, dof)` 只允许一条约束**（equalDOF 之间 / equalDOF↔rigidLink / 与隔板从 dof 双向冲突 → 创建期 `badArgs`）；静力支持 = 隔板同集合（`LoadControl` Linear / Newton / ModifiedNewton / 四新算法、`MinUnbalDispNorm`）；`reactions()` 仍为全 dof `f_int − P`（从 dof / 主节点被约束方向为约束力，ΣR = −ΣP）。
- `modalDamping` 语义（M7-08）：`C_modal = M Φ diag(2 ζ_i ω_i) Φᵀ M`（自由 dof 子空间；`Φ`/`ω` 取自调用时刻 `K`/`M` 的 M-归一振型 `eigen` 同源只读，`ratios = [[mode, zeta], ...]` 0-based、`0 <= ζ < 1`、重复 mode 拒绝、`mode < n_free`；`K` 非 SPD / `M` 全零 / 特征值不足 → `badArgs`；隔板 → `unimplemented`）；与 Rayleigh 互斥（`set_modal_damping` 清 Rayleigh 4 项与 `K_0`/`K_c`；`set_rayleigh[_full]` 清 modal）；四隐式积分器：`K_eff` 并入 `w·a1·C_modal`（Newmark 族）/ `k_h·C_modal`（TRBDF2 BDF2）/ `(1−α_f)·a1·C_modal`（GA），残差/反力 `C v` 与 GA 首步 `a_0` 经同一 `damping_matvec_into` 入口；`ExplicitDifference` → `badArgs`（`run(0)` 也校验）；快照 `toJSON`/`saveBinary` → `unimplemented`（消息含 `modal damping`），`clearModalDamping()` 后恢复；六 solver 可用；`C_modal` 稠密（`O(n_free²)` 存储/乘向量/装配）→ 小-中模型。
- 记录器语义（M7-07）：`RecorderSpec::Element { element, field, component }`，`ElementField` 七种：`AxialForce`（`axial_force()` 标量，component 仅 0）、`BasicForce`/`BasicDeformation`/`SectionForce`/`SectionDeformation`/`Stress`/`Strain`（对应 `Option<Vec<f64>>` 的 0-based `component`）；创建期校验字段 `Some` 且 `component < len`（不支持/越界 → `badArgs` 含 tag/field/component；缺失元素/节点 → `notFound`）；记录期元素缺失/`None`/长度不足写 `NaN`（不 panic、不改变步语义）；旧 `ElementAxial` 等价 `AxialForce/0` 保持不变；`Envelope::update` 对 NaN 计 `count` 不参与极值、并列保留首次；快照保留 `recorders`/`envelopes` 规格与历史，`spec` 规范化 `{kind:"node"|"element",...}`，非有限样本/极值用字符串标签 `"NaN"`/`"Infinity"`/`"-Infinity"`（`times` 有限）；恢复复用创建校验（缺失引用/不支持/越界/等长/键白名单/包络 `count` 与极值自洽 → `badArgs`）；旧快照缺字段按空列表兼容；`uniformExcitation`/自定义/插件仍 `unimplemented`。

## 3. 限制与明确不支持

| 项 | 行为 |
|---|---|
| `ArcLength` + `Linear` 算法 | `badArgs`（弧长需迭代/求根） |
| `ArcLength` + `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` | `badArgs`（`ArcLength supports only NewtonRaphson/ModifiedNewton`；`run(1)`/`run(0)`/JS `analysis` 构造期均拒绝） |
| `ArcLength` + `dP/dt = 0`（`ConstantSeries` / `loadConst` 冻结 / 无荷载） | `badArgs` |
| `ArcLength` + `rigidDiaphragm` | `unimplemented`（`MinUnbalDispNorm` 支持） |
| `ArcLength` 预测无实根（非零初始不平衡 + 过小 `step`） | `badArgs`（消息含 `‖r‖`/`Δs`；先平衡模型或增大 `step`） |
| `ArcLength` 无实根 / `maxIter` 不足 / 奇异 | `convergence` / `convergence` / `singular`，回滚（位移/材料/`time`/方向保留，`toJSON()` 逐位恢复） |
| `ArcLength` 是否有 `alpha` 荷载权重 / 自适应 `Δs` / 线搜索 | 未做（纯位移范数约束 + 固定 `Δs`） |
| 极限点附近 `K_t` 恰为数值零（某些采样/多 DOF） | `singular`（有限 `Δs` 采样通常可越过，如 1-DOF `Δs=0.003`） |
| `MinUnbalDispNorm` 参数非法（零/非有限/`Jd<1` 或小数/`minLambda<=0`/`minLambda>maxLambda`） | `badArgs` / `nonFinite` |
| `MinUnbalDispNorm` + `Linear` 算法 | `badArgs`（wasm `analysis` 构造期 + Rust `run(0)`/`run(1)` 均拒绝；默认算法为 `NewtonRaphson`） |
| `MinUnbalDispNorm` 不收敛 / 奇异 | `convergence` / `singular`，回滚（`t` 不变；`toJSON()` 逐位恢复） |
| `run(0)` | 空操作，但仍校验参数/算法/隔板组合 |
| `eigen` + `rigidDiaphragm` | `unimplemented`（无 `TᵀKT`/`TᵀMT` 投影） |
| `eigen` 且 `K` 非正定 / 奇异（软化、机构、未约束刚体模态） | `badArgs`（消息含 `K not positive definite`）；不返回负/零特征值 |
| `eigen` 且 `M` 全零 / 正特征值不足（集中质量梁超请求） | `badArgs` |
| `eigen` 且无自由 dof / `numModes = 0` / `numModes > nfree` / 非整数 | `badArgs`；非有限 → `nonFinite` |
| `eigen` 规模 / 算法 | 稠密 `O(n³)`（`n ≤ 300` 可接受）；无稀疏 Lanczos / 子空间迭代 / shift-invert |
| `eigen` Jacobi 未收敛 / Cholesky 高对比度阈值 | 100 轮未收敛 → `convergence` (`test="Jacobi"`)；相对主元阈值 `1e-12·max_diag` 拒绝对比度 ≥1e12 的 SPD 模型（已知限制，单测对比度） |
| M7-04 四种收敛算法 + `analysis("transient")` | `unimplemented`（仅静力；`d.ts` transient `algorithm` 仍只列 `Linear` / `NewtonRaphson` / `ModifiedNewton`；`integrator` 联合 5 种时程积分器） |
| M7-04 裸对象 `{ kind: "NewtonLineSearch" \| "Broyden" \| "BFGS" \| "KrylovNewton" }` | `unimplemented`（须 `new` 对应类，`instanceof` 校验；未知 kind → `badArgs`） |
| M7-04 参数非法（`tol<=0` / `maxIter<1` / `eta,minAlpha∉(0,1)` / `maxDim∉1..=8` 或小数） | `badArgs`；`NaN`/`Inf` → `nonFinite`（构造器 / Rust `validate_fields` / `run(0)` 均校验）；`null`/`undefined` 选项视同缺省取默认 |
| M7-04 `Broyden` / `BFGS` 规模 | 每步稠密 `H₀=J(x₀)⁻¹`（`O(n³)`，`O(n²)` 内存）→ 面向中小模型；大模型用 Newton/Krylov/ModifiedNewton |
| M7-04 `Accelerator` 独立对象 | 未做（优先级 7 剩余 backlog） |
| `GeneralizedAlpha` 参数非法（`rhoInf∉[0,1]`；`alphaM/alphaF` 未成对、越界或 `alphaM>alphaF`；与 `rhoInf` 冲突；`gamma<1/2−α_m+α_f` 或 `beta<(γ+1/2)²/4`；未知键） | `badArgs`；`NaN`/`Inf` → `nonFinite`（构造器 / Rust `new`/`validate` / `run(0)` 均校验）；`null`/`undefined`/`{}` 视同缺省取默认 |
| `GeneralizedAlpha` 显式 `gamma/beta` | 仅接受 `gamma ≥ 1/2−α_m+α_f` 且 `beta ≥ (gamma+1/2)²/4` 的保守稳定区（更宽但个别不稳定的组合被拒；非必要最优） |
| `GeneralizedAlpha` + 非线性/快照 | 支持（Newton/ModifiedNewton/Linear；失败回滚；快照无新字段）；未做 OpenSees 对拍 |
| `ExplicitDifference` 质量/阻尼 | 非对角质量（一致/耦合）→ `badArgs`；自由 dof 质量 `≤0` → `badArgs`；非有限 → `nonFinite`；任一 `betaK`/`betaKinit`/`betaKcomm ≠ 0` → `badArgs`（仅 `alphaM` 质量比例阻尼；不静默忽略）；`run(0)` 即校验 |
| `ExplicitDifference` 稳定性 | 条件稳定 `ω_max·dt < 2`（质量比例阻尼不收紧该界）；不自动检查/调整 `dt`；超临界发散至非有限 → `nonFinite` 并回滚 |
| `ExplicitDifference` 外载/算法 | 位移推进取 `P(t_n)`（首步 `P(0)`）；`iterations=[1]`、`norms=[0]`；`Linear`/`NewtonRaphson`/`ModifiedNewton` 均接受但跳过迭代；M7-04 算法 → `unimplemented` |
| 时程 + `rigidDiaphragm` | `unimplemented`（既有，所有瞬态积分器）；`run(0)` 与 `run(1)` 一致检查 |
| `responseSpectrum` 谱/选项非法 | 空谱 / `T<0` / `Sa<0` / 非严格递增（含重复 T）/ `direction` 越界 / `numModes` 0 或超自由 dof / `damping` 不在 `(0,1)` / 未知键 / `combine` 非 `"SRSS"|"CQC"` / 缺 `direction` → `badArgs`；非有限 T/Sa/direction/damping/numModes → `nonFinite`；JS `spectrum` 仅支持 `number[][]` 对 |
| `responseSpectrum` 方向/质量 | `r` 仅每节点 `direction` 一个 dof（单方向）；该方向无质量（`M_tot<=0`，如集中质量梁 `rz`）→ `badArgs("no mass in direction")`；`M_tot` 为自由子空间 `rᵀMr`（固定端质量不计入） |
| `responseSpectrum` 继承 `eigen` 限制 | `K` 必须 SPD（软化/机构 → `badArgs`）；`M` 半正定/正特征值不足 → `badArgs`（集中质量模型默认 `numModes=min(n_free,6)` 可能触发，需显式较小 `numModes`）；`rigidDiaphragm` → `unimplemented`；稠密 `O(n³)` |
| `responseSpectrum` 组合/谱 | 仅 SRSS / CQC（等阻尼单一 ζ，CQC 不逐模态阻尼）；仅组合位移逐分量 + 基底剪力（不组合内力/层间位移）；谱范围外端点常值外推（不报错）；无多点激励/双向/扭转组合；`modalDamping` 未做（M7 剩余 backlog） |
| `modalDamping` 参数非法（空 / 重复 mode / `ζ<0` / `ζ>=1` / `mode>=n_free` / 未知键 / 非对象 / 非法 pair） | `badArgs`；`ζ`/mode 非有限（NaN/±Inf，JS）→ `nonFinite`；`K` 非正定 / `M` 全零 / 正特征值不足 / 无自由 dof → `badArgs`（`eigen` 同源）；`rigidDiaphragm` → `unimplemented` |
| `modalDamping` + `ExplicitDifference` | `badArgs`（消息 `ExplicitDifference does not support modal damping`；`run(0)`/`run(1)`/Rust 直调均拒绝；`set_rayleigh` 后显式恢复可用） |
| `modalDamping` + 快照 | `toJSON()` / `toBinary()` / `saveBinary()` → `unimplemented`（消息含 `modal damping`）；`clearModalDamping()` 后快照恢复（模态基不序列化）；不新增快照字段（version 1 不变） |
| `modalDamping` 限制 | `Φ`/`ω` 绑定调用时刻切线 `K`/质量 `M`（屈服/模型改动不自动更新，需重新 `set_modal_damping`）；`C_modal` 自由 dof 稠密（`O(n_free²)` 存储/乘向量/切线并入 → 小-中模型）；`rigidDiaphragm` 不支持；固定 dof 行/列为 0（Rayleigh `βK·K v` 在全 dof 行非零 → 固定 dof `reactions()` 口径不同，自由 dof 响应/平衡一致）；`ζ=0` 允许（该模态无阻尼贡献） |
| `equalDOF` / `rigidLink` 校验（M7-09） | 节点不存在 / 自约束 / `dofs` 空 / dof 越界 / 重复 / 同一从 dof 重复约束（含与隔板）/ `beam` 非 `(2,3)`/`(3,6)`（含 `ndf=2`）→ `badArgs`（失败不改状态、不 bump `stamp`）；JS `dofs` 非数组 / 非整数 / 越界 / 字符串 → `badArgs`，`NaN`/±Inf → `nonFinite`；`rigidLink` type 非字符串 / 未知 → `badArgs` |
| `equalDOF` / `rigidLink` 支持范围（M7-09） | 静力 `LoadControl`（Linear / Newton / ModifiedNewton / 四新算法）与 `MinUnbalDispNorm` 支持；`DisplacementControl` / `ArcLength` / 5 种时程积分器（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（与 `rigidDiaphragm` 同集合） |
| `equalDOF` / `rigidLink` 边界（M7-09） | 环 → 求解期 `badArgs`（`cyclic`）；从 dof 已固定 → 求解期 `badArgs`（`fixed (conflicting constraints)`）；主 dof 固定 → 从 dof 约束为 0；`beam` 为小转动刚体运动学（大转动不适用）；`bar` 无杠杆项；快照 `equalDofs`/`rigidLinks`（JSON）/ `EqualDof`/`RigidLink`（二进制）旧快照空列表兼容；`imposedMotion` 仍不支持 |
| 自适应状态 / 方向状态的 save/restore | `ArcLength` 方向状态 `arcLengthPrevDu` **随快照保存**（JSON+二进制，旧快照缺省 `null`）；`MinUnbalDispNorm` 自适应状态不保存（恢复后从 `dlambda1`） |
| 记录器字段不支持 / `component` 越界 / 非法 `component`（M7-07） | 创建期 `badArgs`（消息含元素 tag/field/component/length；Node 记录器不应给 `field`/`component`，单元记录器不应给 `dof`/`response`）；`component` 非数/非有限/负数/小数 → `badArgs`；旧 `{ element, field: "axialForce" }` 保持 |
| 记录时响应缺失 / 变短（M7-07） | 写 `NaN` 并继续（不 panic、不使步失败）；`Envelope` NaN 计 `count` 不参与极值；`Recorder` `values`/`times` 仍追加 |
| 记录器/包络快照（M7-07） | JSON + 二进制均保存并恢复 `recorders`/`envelopes`（旧快照缺字段按空列表兼容）；`times` 非有限 → `badArgs`（字符串）/`nonFinite`（数值）；样本值 `NaN`/`±∞` 用字符串标签编码；`values`/`times` 等长、键白名单、规格引用/字段/分量、包络 `count` 与极值自洽在恢复即校验（`badArgs`）；`uniformExcitation` / 插件/JS 自定义仍 `unimplemented` |

## 4. 实测数字（2026-12-22，M7-09 后全量复验）

| 项 | 结果 |
|---|---|
| `cargo fmt --all -- --check` | ✓ |
| `cargo clippy --workspace --all-targets -- -D warnings` | ✓ |
| `cargo test --workspace` | **527 passed / 0 failed / 2 ignored**（500 基线 + `m7_constraints.rs` 24 + `feajs-core` 单测 1；2 ignored = 既有 doctest + CLI 冒烟） |
| `cargo test -p feajs-api --test m7_constraints` | **24 passed / 0 failed**（equalDOF 1D 串联/主固定/链+菱形/环；2D 全 dof vs 部分 dof；3D 双柱；多步 × 7 算法 + MinUnbal；P-Delta；bar 2D 转动自由 / 从节点加载 / 3D；beam 2D 杠杆项 / 链 / 3D 刚体运动学 + 静力等效；校验错误与冲突（含隔板双向、固定从 dof）；不支持路径（5 积分器 × run(0)/run(1)、eigen、modalDamping、responseSpectrum、DC、ArcLength）；隔板回归 + 混用；快照往返 / 续算 / 旧快照 / 畸形 28 JSON + 5 二进制变异） |
| `cargo test -p feajs-core --lib` | **18 passed / 0 failed**（既有 17 + `constraint_storage_helpers_and_dof_sets` 1） |
| `cargo test -p feajs-api --test m7_modal_damping` | **13 passed / 0 failed**（解析隔离/衰减/O(dt²)；Rayleigh 等价 6 组；四积分器；run(1) vs run(n)/dt/重开；GA 首步 a0 + 反力；互斥/clear；校验/错误；Explicit 拒绝；快照拒绝/只读；六 solver；非线性回滚/切线时刻；悬臂梁；Path 加权外载） |
| `cargo test -p feajs-analysis --lib` | **17 passed / 0 failed**（既有 15 + `modal_damping` 2） |
| `cargo test -p feajs-api --test m7_recorders` | **16 passed / 0 failed**（字段一致性/不支持字段/越界/Envelope/快照往返/NaN/续跑/旧快照/畸形 + 旧 `ElementAxial` 错误码/`ForceBeamColumn2D`/响应变短/恢复后新增/非单调 `times`/envelope 时刻自洽与 ±Inf） |
| `cargo test -p feajs-api --test m6_5_save_restore` | **24 passed / 0 failed**（recorder/envelope 原 `unimplemented` 断言更新为新行为；uniformExcitation/自定义仍拒绝） |
| `cargo test -p feajs-api --test m7_response_spectrum` | **9 passed / 0 failed**（未改） |
| `cargo test -p feajs-api --test m7_transient` | **26 passed / 0 failed**（未改） |
| `cargo test -p feajs-api --test m7_integrators --test m7_eigen` | **22 passed / 0 failed**（16 + 6；未改） |
| `cargo test -p feajs-api --test m7_algorithms` | **16 passed / 0 failed**（未改） |
| `cargo test -p feajs-api --test m7_materials` | **7 passed / 0 failed**（未改） |
| `pnpm --filter fea.js build:release` | ✓（wasm raw **1,350,109 B**；Node zlib gzip-9 **464,128 B**；较 M7-08 1,327,053 / 456,650 +22,086 / +7,008 B；gzip 余量 **47,872 B ≈9.4%**；≤1,572,864 / ≤512,000 ✓） |
| `pnpm --filter feajs-web check:budget` | ✓（wasm-web / wasm-node raw 1,350,109 B ≤1,572,864 · gzip-9 464,128 B ≤512,000；余量 raw 223,725 B / gzip 47,872 B；软阈值 ≥508,000 B 未触发） |
| `pnpm test`（vitest） | **38 files / 285 tests passed**（37·271 基线 + `m7_constraints.test.ts` 14；0 failed） |
| `node examples/*.js` | **36/36**（新增 `constraints_equal_dof_rigid_link.js` 35/35 checks；旧 35 个未改） |
| `pnpm --filter feajs-web build` | ✓（Vite 报告：wasm `1,349.13 kB` / gzip `467.85 kB`，主 JS `3,393.27 kB` / gzip `869.67 kB`，worker `98.58 kB`，editor worker `340.21 kB`，CSS `106.55 kB` / gzip `17.86 kB`；Node zlib gzip-9 实测 464,128 B；未改 demo） |
| `pnpm --filter feajs-web test:e2e` | **11 passed / 0 failed**（3.0 min，默认 msedge + SwiftShader；未改 demo，无回归） |
| `pnpm docs:build` | ✓（vitepress v1.6.4） |
| `site/` 内部词检查 | `grep -rn "codex\|审查\|M[0-9]-" site --include=*.md` 空（exit 1） |
| goldens | **23**（未改；M7-09 不新增 golden，测试用解析 / 刚体运动学 / 静力等效对照） |

> M7-06 的手算对照 / 插值边界 / 错误路径 / 只读实测数字见 §1e「M7-06 关键数字」与 `docs/specs/M7-06-response-spectrum.md` §5；M7-07 的字段/分量、快照、NaN/±Inf 与畸形校验数字见 §1f 与 `docs/specs/M7-07-recorders-snapshot.md` §5；M7-08 的解析隔离 / 衰减 / Rayleigh 等价 / 首步 `a_0` / 反力 / 错误与拒绝实测数字见 §1g 与 `docs/specs/M7-08-modal-damping.md` §6；M7-09 的 equalDOF / rigidLink 解析对照、校验/冲突、不支持路径与快照实测数字见 §1h 与 `docs/specs/M7-09-constraints-equal-dof-rigid-link.md` §7。

**审查修订回归关键数字（Rust + JS 实测）**

- **ArcLength 峰后快照方向**：1-DOF Concrete01 `ArcLength(0.003)` × 12 连续参考；在 cut=6/8/10 保存
  `toJSON`/`saveBinary` 恢复续算：`max |Δt| = 0.000e+0`、`max |Δu| = 0.000e+0`（断言 ≤1e-12）；
  JSON/二进制往返 `toJSON()` 逐位一致；旧快照删除 `arcLengthPrevDu` 按 `null` 兼容，畸形长度 → `badArgs`。
- **ArcLength 非零初始荷载**：`Path([1,2]) dt=1 useLast=true`、`step=0.01` → `t=1`、`u=-0.01`、残差 `0`；
  `Path([0.001,0.002])`、`step=1e-5` → `t=1`、`u=-1e-5`、残差 `0`；非零偏移 `Trig(zeroShift=1,factor=4,shift=0.25)`
  2 步 `t=[0.00682704148812011, 0.10158500177658039]`、`max |P-f_int| = 4.403e-11`、约束误差 `0`；
  `Path([0,1,2,1])` 前两段 `t=[1,2]` 正常、冻结段（`t=3, useLast=false`）→ `badArgs`（`dP/dt`）。
- **MinUnbal 算法约束**：非线性 Concrete01 5 步默认 Newton（JS 未给 `algorithm`）：
  `t=[0.5, 1.125, 1.90625, 2.8828125, 3.8828125]`、`max residual = 4.441e-16`；显式 `Linear` → `badArgs`
  （JS `analysis` 构造期；Rust `run(1)` 与 `run(0)`、`run_min_unbal_step` 均拒绝）。
- **run(0) 校验**：ArcLength `step=0/-/NaN/Inf`、`Linear`、`rigidDiaphragm` 与 MinUnbal `Linear`/非法参数在
  `steps=0` 均报对应错误；合法参数仍为空操作。
- **回滚 toJSON 逐位**：ArcLength 第 7 步 `maxIter=1` 与 MinUnbal 首步 `maxIter=1` 失败回滚后
  `toJSON()` 与失败前逐位相同（Truss `length/dir` 查询缓存纳入 commit/revert；`Concrete01` `-0.0` 不泄漏）。
- **eigen 真正只读**：Concrete01 桁架冷启动 `eigen(1)` 前后 `toJSON()` 逐位一致（Truss `length 0`、
  `dir [0,0,0]`、Concrete01 `-0.0` 不变）；先 `systemMatrix()` 预热后 `eigen` 仍逐位一致。
- **Jacobi 未收敛**：`jacobi(&3×3稠密对称, max_sweeps=1)` → `FeaError::Convergence`（`test="Jacobi"`）；
  `max_sweeps=100/200` 结果一致（≤1e-12）。**Cholesky 阈值**：`diag(1,1e-11)` 通过，`1e-12/1e-13` → `badArgs`
  （`not positive definite`）。
- **MinUnbal 首步不裁剪**：`dlambda1=0.5, min=0.01, max=0.1` → `[0.5, 0.1, 0.05]`；
  `dlambda1=0.001, min=0.02` → `[0.001, 0.02, 0.02]`。

**关键数字**

- **1-DOF Concrete01 软化桁架**（`L=10, A=2, fpc=-4, epsc0=-0.002, fpcu=-0.5, epsU=-0.02`；解析峰值 `t=8 @ u=-0.02`）：`ArcLength(step=0.003)` × 15 步，采样峰值步 7 `t=7.961111111 @ u=-0.021`（解析同值），随后单调下降至步 15 `t=7.027777778 @ u=-0.045`；每步 `iterations=[1]`、残差 `0`（≤1e-15）、约束 `|‖Δu‖−Δs| ≤ 1e-18`。
- **ArcLength vs DisplacementControl**（同 15 个 `u` 点）：`max |Δt| = 8.882e-16`（断言 ≤1e-9）；`ModifiedNewton` 同路径 `|Δt| ≤ 1e-9`。
- **2-DOF Concrete01 链**（`A1=2, A2=1`；理论极限 `t=16/3≈5.3333`）：`ArcLength(0.005)` × 12 步，峰值采样步 7 `t=5.3305518`，步 8 起下降至 4.8645657；残差 ≤ `2.168e-10`（tol 1e-9）、约束误差 ≤ `3.469e-18`（修订后；残差预测项带来末位变化）。
- **MinUnbalDispNorm**（2-DOF 链，`dlambda1=0.05, Jd=5, minLambda=1e-8, maxLambda=0.3` × 15）：`Δλ = [0.05, 0.0833333, 0.1388889, 0.2314815, 0.2893519, 0.3×10]`，`t_final = 3.7930556`，`max k = 4`，残差 ≤ `1.332e-15`，位移误差 ≤ `2.602e-18`；与固定步长 `LoadControl` 同 `t` 差 `3.469e-18 / 5.204e-18`；负 `dlambda1` 符号保持；`ModifiedNewton`（k=2）自适应公式与 min/max 裁剪；刚性隔板壳墙 `MinUnbalDispNorm(0.2, Jd=2)` × 3 → `t=0.6`、`iterations=[2,2,2]`，与 `LoadControl(0.2)` 差 ≤1e-10。
- **eigen 1-DOF 弹簧-质量**（`k=100, m=2`）：`λ=50`、`ω=7.0710678118654755`、`T=0.8885765876316732`、`φ=[0, 0, 0.7071067811865475, 0]`。
- **eigen 3-DOF 链**解析 `λ_j = 400 sin²((2j−1)π/14)`：`[19.80622641951616, 155.4958132087371, 324.69796037174666]` vs `[19.806226419516175, 155.49581320873708, 324.6979603717467]`，max 相对误差 `7.175e-16`。
- **eigen 2D 悬臂梁**（8×`ElasticBeamColumn2D`，`L=10, E=1000, A=1, I=0.01, rho=1, consistent`）：`ω_FEM = [0.111186397, 0.696847519, 1.952223929]` vs Euler–Bernoulli `[0.111186165, 0.696791804, 1.951037228]`，相对误差 `2.08e-6 / 8.00e-5 / 6.08e-4`；4→8 单元单调收敛；**NumPy 独立对照**（27×27 `K`/`M`：`cholesky` + `eigvalsh(L⁻¹ML⁻ᵀ)`）max 相对差 `5.704e-13`（审查复算 `5.136e-13`，同量级、非逐位可复现）；`max |ΦᵀMΦ − I| = 4.313e-15`（NumPy 侧 `4.25e-15`）；`max ‖Kφ−λMφ‖/‖Kφ‖ = 9.430e-13`（Rust 测试断言 ≤1e-9）。
- **非线性切线**：1-DOF `Steel01(E=100, Fy=1, b=0.1)` 弹性 `λ=100, ω=10`；`LoadControl(1.5)` 屈服后（`u=0.06`）切线 `bE=10` → `λ=10, ω=3.162278`；eigen 前后 `disp`/`axialForce()`/`time` 不变（≤1e-15），随后继续加载到 `t=2.0` 正常收敛。
- **失败回滚**：`ArcLength` 第 7 步 `maxIter=1` → `convergence`，`time/u/N` 保持步 6 状态，续跑 6 步与连续 12 步路径差 ≤1e-9；`MinUnbalDispNorm` `maxIter=1` 或 `dlambda1=8.5`（越峰）→ 回滚 `t=0/u=0/N=0`，换小 `dlambda1` 续跑成功。

## 5. 与计划 Gate 对照（`docs/02` §M7 优先级 1–2）

| 计划项 | 交付 | 结果 |
|---|---|---|
| 优先级 1：`ArcLength` / `MinUnbalDispNorm` 积分器 | Rust `Integrator` 变体 + 独立求解函数 + `Session` 分派 + wasm/facade 类 + d.ts | ✅ 软化路径越过极限点（t 先升后降）；自适应步长符合公式；失败回滚；参数错误明确 |
| 优先级 2：`eigen` 特征值 + 模态（自写） | `feajs-analysis/src/eigen.rs`（Cholesky + 循环 Jacobi，无新依赖）+ `Session::eigen` + `Model.eigen` + d.ts | ✅ 1-DOF/3-DOF 解析 ≤`7.2e-16`；悬臂梁 vs Euler–Bernoulli / NumPy ≤`5.7e-13`；残差 ≤`9.4e-13`；正交性 `4.3e-15`；切线频率变化；错误路径 |
| 测试（Rust `m7_integrators.rs` / `m7_eigen.rs`，JS `m7_integrators.test.ts` / `m7_eigen.test.ts`） | 16 + 6 Rust（+ 分析层单测 4）；14 + 6 JS | ✅ 全过（M7 首批时 392 Rust / 31 files·205 vitest；M7-03 修订后 **416 / 32·215**） |
| 示例 `examples/arc_length_pushover.js` / `examples/modal_analysis.js` | 两示例可跑并打印对照数字 | ✅ |
| 文档（specs / MILESTONE / 00 / README / guide / site / 04 / 包 README / 示例 README） | 本报告与链接文档 | ✅ |
| 优先级 7 第一批：`NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`（clean-room，无新依赖） | `algorithms.rs` + 4 `Algorithm` 变体 + 积分器分派 + wasm 4 类 + d.ts + 示例 | ✅ 与 Newton 最大差 ≤`2.82e-14`；Krylov BoucWen 9<10；`max_iter=1` 回滚逐位；`ArcLength` 仅支持 `NewtonRaphson`/`ModifiedNewton`（四新算法 + `ArcLength` → `badArgs`；2-DOF Steel01/Concrete01 约束回归 ≤`1e-12`）；高刚度假收敛回归；3×2 网格 NLS 反例（Newton 败/NLS 与三新算法成，末态差 ≤`3.55e-15`）；`null`/`undefined` 缺省；NLS 如实说明 |
| 优先级 5：`GeneralizedAlpha`（Chung–Hulbert 1993）+ `ExplicitDifference`（中心差分显式） | `transient.rs` 新类型/积分器 + `Session` 分派 + wasm 2 类 + d.ts + Rust 26 / JS 14 tests + `examples/transient_integrators.js` | ✅ GA：默认 `rhoInf=1` ≡ Newmark(0.5,0.25)（`2.84e-14`）、`rhoInf=0` 每步衰减 `0.70622447` vs 理论 `0.70710678`、`rhoInf=0.5` 时域 `0.93888652` vs 谱半径 `0.9371323065`、Rayleigh 4 项 vs Newmark `1.55e-12`、快照续算 `0`；Explicit：离散解析 `1.31e-14`、二阶收敛比 4.0、超临界 `dt=0.3` 8 步 `2.44e6`、一致质量/`betaK`/零质量 `badArgs`、旋转集中质量 θ=0/π/4/0.3/1.2 通过、快照 `0`；GA 零质量 `rz` 梁首步成功（`rhoInf=1` vs Newmark `0`）；隔板 `run(0)` 三积分器一致 `unimplemented`；wasm raw 1,286,853 B / gzip 443,051 B（余量 68,949 B ≈13.5%） |
| 优先级 9 前半：`responseSpectrum` 反应谱分析（clean-room，无新依赖） | `response_spectrum.rs`（插值 / Γ / M_eff / Sd / V / SRSS / CQC / ρ）+ `Session::response_spectrum` + `Model.responseSpectrum` + d.ts 5 接口 + Rust 9 / JS 7 tests + `examples/response_spectrum.js` | ✅ 1-DOF `u=Sa/ω²`（≤1e-12，JS `1.73e-18`）/`V=m·Sa`；2-DOF / 3-DOF 链独立手算 max diff 模态 `1.11e-16 / 5.68e-14`、SRSS `5.20e-18 / 5.55e-16`、CQC 同量级；`ρ` 逐位对称、对角 1、Cholesky 正定、独立公式反向比差 ≤`1.75e-18 / 1e-14`；悬臂梁 dir 0/1 `M_tot 23/3 vs 55/7`、方向不同结果不同、`rz` 无质量 `badArgs`；插值边界/外推/点值精确；eigen 错误透传（K 非 SPD / M=0 / 正特征值不足 / 隔板 `unimplemented`）；`toJSON()` 冷/暖逐位不变；wasm raw 1,301,234 B / gzip 447,584 B（余量 64,416 B ≈12.6%） |
| 优先级 4：recorder 更多类型、`save/restore` 打磨（M7-07） | `ElementField` 七字段 + `RecorderSpec::Element{field,component}`（保留 `ElementAxial`）+ `Envelope` 同步 + `parse_recorder_spec` component/新字段 + d.ts `ElementField`/`RecorderOptions`；`model_io` 快照 `recorders`/`envelopes`（规范化 spec、NaNs 字符串标签、严格校验、旧快照兼容、续跑一致）+ Rust 16 / JS 15 tests（含审查修订回归）+ `examples/recorders_snapshot.js`（35/35） | ✅ 字段与 `ElementRef` 查询逐位一致；不支持字段/分量越界/非法 component → `badArgs`；旧 `ElementAxial` 错误码 `unimplemented` 保持；envelope 时刻自洽/±Infinity 校验；快照 JSON/二进制历史恢复续跑与连续逐字节一致；含 NaN/±∞ 样本往返；畸形 28/26 变异 + 时刻/±Inf 回归 7/7 全部 `badArgs`；旧快照兼容；wasm raw 1,316,507 B / gzip 452,994 B（余量 59,006 B ≈11.5%） |
| 优先级 9 后半：`modalDamping` 模态阻尼（clean-room，无新依赖） | `modal_damping.rs` + `Session::{set_modal_damping, clear_modal_damping, modal_damping}` + `Model.modalDamping` / `Model.clearModalDamping` + d.ts + 四隐式积分器接入（切线/残差/反力/首步 `a0`）+ 互斥/`ExplicitDifference` 拒绝/快照拒绝 + Rust 13 / JS 10 tests + `examples/modal_damping.js` | ✅ 2-DOF 解析隔离 `max|q_其他| ≤ 6.5e-14`、`O(dt²)` 比值 `4.000/4.000`；与 Rayleigh 等价 `8.88e-16 – 2.16e-12`（6 组 ≤1e-9）；四积分器解析 `6.15e-5 – 1.23e-4`、`iterations ≤2`；GA 首步 `a0` vs 独立参考 `1.42e-14`（去掉 `C v0` → `a1` 差 `9.74e-2`）；反力残差 `1.08e-14`；`run(1)` vs `run(n)` 差 `0`；六 solver ≤ `4.66e-15`；悬臂梁 ≤ `3.82e-14`；`ExplicitDifference` `badArgs`；快照 `unimplemented` + 清除恢复逐位一致；wasm raw 1,327,053 B / gzip 456,650 B（余量 55,350 B ≈10.8%） |
| 优先级 8 第一批：`equalDOF`、`rigidLink`（`bar` / `beam`）（clean-room，无新依赖） | `Domain::{EqualDof, RigidLink, RigidLinkKind, has_constraints, add_equal_dof, add_rigid_link}` + `build_transform` 追加行 + `static_analysis` 5 处 `has_constraints()` + `transient`/`eigen`/`modalDamping` 不支持 + `Session::{equal_dof, rigid_link}` + `Model.equalDOF` / `Model.rigidLink` + d.ts + M6.5 快照 + Rust 24 / JS 14 tests + `examples/constraints_equal_dof_rigid_link.js`（35/35） | ✅ equalDOF 1D/2D/3D 解析（`0.06` / `0.0061538` vs `0.00875` / `−0.01`）；主固定 `u = 0`；链/菱形逐位；环 `badArgs`；bar 平动相等 + 转动独立（`rz2 = −0.00075` vs `rz3 = +0.0015`）+ 从节点加载传递 + 反力平衡；beam 2D 杠杆项（`uy3 = −0.006`）+ 3D 刚体运动学（≤1e-10）+ 静力等效荷载（≤1e-11）+ 链；P-Delta `ux = 3/8.2`；不支持路径全 `unimplemented`；快照往返/续算逐位 + 旧快照兼容 + 畸形 28+5 变异 `badArgs`；wasm raw 1,350,109 B / gzip 464,128 B（余量 47,872 B ≈9.4%） |
| 不回归既有行为 | `LoadControl` / `DisplacementControl` / 旧 21 golden 未改（现 23）/ 既有测试 | ✅（见 §4 实测） |

## 6. 剩余 backlog（未做，按 `docs/02` §M7 优先级 3–12 滚动）

本批已交付优先级 1–2、优先级 3 第一批、优先级 7 第一批、优先级 5、优先级 9 前半（`responseSpectrum`）、优先级 4（recorder 更多字段 + save/restore 打磨）、优先级 9 后半（`modalDamping`）与优先级 8 第一批（`equalDOF` / `rigidLink`）；以下**剩余 backlog 未实现**（保留在 `docs/02` §M7 表中，不删除）：

- 优先级 3：更多材料 —— 已交付第一批 `BoucWen`、`Concrete04`（M7-03）；**剩余**：`HystereticSM`、`SteelDRC(V)`、`Pinching4`、`ReinforcingSteel`。
- 优先级 4：已交付 recorder 单元字段/分量（含 Envelope）与快照保留 recorder/envelope 历史（M7-07）；**剩余**：多 dof/多点记录、采样定时器、文件 sink、快照压缩等（可选后续）。
- 优先级 5：已交付 `HHT` / `TRBDF2`（M3-05）与 `GeneralizedAlpha` / `ExplicitDifference`（M7-05）；**剩余**：无（时程积分器清单已补齐）。
- 优先级 6：`SSPquadUP`、`brickUP` / `bbarBrickUP` / `SSPbrickUP`、u-p 耦合材料（多孔介质）。
- 优先级 7：已交付第一批 `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`（M7-04）；**剩余**：`Accelerator` 独立对象。
- 优先级 8：已交付第一批 `equalDOF`、`rigidLink`（`bar` / `beam`）（M7-09）；**剩余**：`imposedMotion`、`Penalty` / `Lagrange` 约束完善。
- 优先级 9：已交付前半 `responseSpectrum`（M7-06）与后半 `modalDamping`（M7-08，clean-room，`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`）；**剩余**：无。
- 优先级 10：`ZeroLengthContact*`、`Joint2D/3D`、`MVLEM`、`ShellNLDKGQ`、`ShellMITC9`、`Tri31UP` 等。
- 优先级 11：`Corotational` 变换、`TwoNodeLink` 更多方向。
- 优先级 12：**GPU/WebGPU 后端（M8）**（G0 spike → G1 `gpuCg` → G2 显式动力学 batch）。
- 本批内明确延后的细化项：`ArcLength` 的 `alpha` 荷载-位移组合约束 / 自适应 `Δs` / 线搜索 / 与 `rigidDiaphragm` 组合；`eigen` 的 `rigidDiaphragm` 投影（`TᵀKT`/`TᵀMT`）、稀疏 Lanczos / 子空间迭代、`K` 非正定（负/零特征值）与 shift-invert、复模态 / 非对称 `K`。

## 7. 偏差与说明

- **软化材料选 `Concrete01`**：既有 `Steel01` 构造校验拒绝 `b ≤ 0`（`tests/js/l2_steel01.test.ts:104`，保持不改），故 1-DOF / 2-DOF 软化路径用 `Concrete01` 受压软化段（解析抛物线上升 + 线性下降）；屈服后切线频率对照用 `Steel01(b=0.1 > 0)` 硬化段（非软化）。
- **`ArcLength` 纯位移范数约束**（无 `alpha`）：任务书指定 `‖Δu‖²=Δs²`；唯一参数 `step = Δs`。与位移控制对照（同 `u`）直观，1-DOF 下等价于位移驱动的荷载因子回代。
- **`ArcLength` 每步至少 1 次校正**：线性弹性预测已满足平衡与约束，仍做 1 次校正使 `iterations ≥ 1`（`[1]`），保证 `norms` 记录最终残差 `‖R‖₂`。
- **`ArcLength` + `rigidDiaphragm` → `unimplemented`**：隔板投影 + 弧长约束二次方程需额外约束处理；`MinUnbalDispNorm` 复用既有隔板 Newton 路径故支持（有测试）。
- **`MinUnbalDispNorm` 的 `Jd` 语义**：clean-room 简化 —— 「目标迭代次数」，`Δλ_next = sign·clamp(|Δλ|·Jd/max(k,1))`；与 OpenSees 同名积分器内部的最小非平衡位移范数归一化细节无关。
- **`eigen` 用 `K` 当前切线**：非线性状态下取 `assemble_tangent` 的当前切线（屈服后切线 `bE` → 频率下降）；装配在 `Domain::clone()` 上进行 → **真正只读**（原模型 trial/查询缓存与 `toJSON()` 逐位不变；冷启动与预热均测），不 commit、不改 `time`/位移。
- **`eigen` 数值算法自写**：`K` Cholesky（相对主元阈值 `1e-12·μ_max`，高对比度 ≥1e12 的合法 SPD 模型会被拒为 `badArgs`，已作为已知限制与单测固化）+ `C=L⁻¹ML⁻ᵀ` + 循环 Jacobi（最多 100 轮扫描，`off ≤ 1e-15·‖diag‖` 停；未收敛返回 `FeaError::Convergence { iter: 100, norm: off, test: "Jacobi" }`，不静默）；无新外部依赖；未复制/翻译 OpenSees 源码；NumPy 仅作独立数值对照（不进入运行时/测试依赖）。
- **`eigen` 振型符号**：最大幅值分量取正（确定性输出）。
- **`MinUnbalDispNorm` 首步不裁剪**：`minLambda` / `maxLambda` 只约束后续步（首步固定 `dlambda1`）；`NormDispIncr` 假收敛风险已写入 spec/guide（建议收紧 `tol` 或用残差判据 `ArcLength`）。
- **快照范围**：`ArcLength` 方向状态 `arcLengthPrevDu` 已随 M6.5 JSON/二进制快照保存（旧快照缺省 `null`，峰后恢复旧快照可能回弹已文档警示）；`MinUnbalDispNorm` 自适应状态仍不保存。
- **M7-03（`BoucWen` / `Concrete04`）偏差**：fea.js 额外做物理域校验（OpenSees 3.8 对数值不做范围校验、Concrete04 正值压缩参数静默取负、`beta≤0` 产生 NaN），差异逐项列于 `docs/specs/M7-03-materials-boucwen-concrete04.md` §5；BoucWen 可选 `tol/maxNumIter` 固定默认不暴露；**OpenSees 3.8 对 BoucWen 未收敛仅告警并返回最后迭代值（继续 commit），fea.js 返回 `convergence`/`nonFinite` 并回滚 trial 到 committed 等价状态**（`n>1` 90 组扫描 18 组触发；极端 `n=0.5, ε=1000` 典型）；`Concrete04` 5 参数（仅 ft 无 etu）按 OpenSees 行为关闭受拉（registry/JS 类复现）。已对齐项：`Concrete04` 卸载刚度 `E_un=min(σ_min/(ε_min−ε_p), Ec0)` 与有效 `ε_p`（峰前卸载）、BoucWen Newton 固定初值 `z=0.01`（`n=10` 多根同根）、`Ao≠1` 初始切线 `α·ko+(1−α)·ko·Ao`、`Concrete04` `|Δε|<f64::EPSILON` 零增量边界。收敛协议上应力/切线匹配到浮点舍入（golden ≤`1.5e-14`/`4.6e-13`；独立扫描 ≤`1.14e-13`/`1.82e-12`）；不宣称与 OpenSees 完全一致。`BoucWen` 参数 `gamma/beta` 不限制符号（允许硬化/软化组合）；Concrete04 压碎/受拉失效互相独立不可逆。
- **M7-04 偏差与限制**：四种算法仅静力（transient → `unimplemented`）；未做 OpenSees 黑盒/逐迭代对拍（clean-room 按文献；不声称与 OpenSees 同名算法一致）；**`ArcLength` 仅支持 `NewtonRaphson` / `ModifiedNewton`**（四新算法 + `ArcLength` → `badArgs`，未实现通用新算法 + 弧长约束投影）；绝对步长判据 `‖αΔu‖₂ < tol` 存在高刚度/小位移假收敛风险（已文档 + 回归，建议按尺度收紧 `tol` 或用残差判据路径）；`NewtonLineSearch` 使用固定窗口 10 的 GLL 非单调 Armijo 回溯，部分过大步长场景迭代多于 Newton 甚至先失败（实测见 spec §5.4），已扫描单模型未观察到「Newton 失败而 NLS 成功」但 3×2 网格 Steel01 为稳定反例（Newton 失败、NLS/Broyden/BFGS/Krylov 成功、末态差 ≤3.55e-15）；`Broyden` / `BFGS` 每步稠密求逆 `O(n³)` 面向中小模型；`KrylovNewton` 为 Anderson(m) type-II（非 OpenSees Krylov 最小残差形式），`max_dim ≤ 8`；未知构造键忽略、`null`/`undefined` 视同缺省（既有风格）；`Accelerator` 独立对象未做；算法参数不入 M6.5 快照；wasm gzip 余量 15,908 B ≈3.1%，后续新增 wasm 类需每次跑预算并优先裁剪。
- **M7-04 审查修订**：原实现入库 `0a081de`；独立审查结论 **不通过：1 Blocker / 1 Major / 5 Minor / 2 Nit** → 修订完成（ArcLength 约束、2-DOF 回归、m1/m2/m3/m4/m5/n1/n2 全部处理；`docs/reviews/` 未改动，审查报告由父代理归档）。
- **M7-05 偏差与限制**：clean-room 按文献实现，未做 OpenSees 黑盒对拍，不声称与 OpenSees `GeneralizedAlpha` / `ExplicitDifference` 逐迭代一致；`GeneralizedAlpha` 显式 `gamma/beta` 采用充分条件 `γ ≥ 1/2−α_m+α_f`、`β ≥ (γ+1/2)²/4`（偏保守；反例 `α_m=−0.7347, α_f=0.4367, γ=0.5293, β=1.6714` 在仅 `γ≥1/2` 时独立复算 `Ω=1 → ρ=1.0654761618`，扫描最大 `1.0767063765 @ Ω≈0.85`），`HHT(α<0.5)` 不由 `GeneralizedAlpha` 覆盖（`HHT` 原类保留）；`GeneralizedAlpha` 首步 `t=0` 自动按平衡确定 `a_0`（仅在有质量自由 dof 子空间求解；零质量自由 dof `a_0=0`，缩减奇异清晰 `badArgs`；与既有 `Newmark` 沿用存储 `a_0` 的行为不同，已在 spec 说明；线性一致 `a_0` 时与 `Newmark(0.5,0.25)` 等价；非线性 `rhoInf=1` 不等价，Steel01 最大差 `1.707100244e-4 (u) / 2.224094525e-4 (v)`）；`ExplicitDifference` 仅支持质量比例阻尼 `alphaM`（`betaK*` 明确拒绝，不静默忽略）、不自动调整 `dt`、不支持 OpenSees 额外选项；非对角质量判定采用合并三元组后 `1e-12·max|M_kk|` 相对容差；无新快照字段（`u_{n−1}` Taylor 重建、GA 用已存 `a_n`）；wasm raw 1,286,853 B / gzip 443,051 B（余量 68,949 B ≈13.5%；`[profile.release] opt-level="z"`）；**M7-05 审查修订已完成**（基线 `3e1ee52`，修订工作树 `<待提交>`）。
- **M7-06 偏差与限制**：clean-room 按 Chopra / Der Kiureghian (1981) 教材公式自写，未做 OpenSees `responseSpectrumAnalysis` 黑盒对拍；**任务书 CQC 公式 `(1+r²)²` 为笔误，实现采用正确 `(1−r²)²`**（否则 `r=1` 时 `ρ_ii=4ζ²/(1+4ζ²)≠1`，与 `ρ_ii=1`/正定/CQC→SRSS 要求矛盾；详见 spec §3.6/§7）；`direction` 采用必填（0-based 每节点 dof 索引；与 `fix`/`nodalLoad` 的 1-based/dof 名不同，已在 d.ts/guide/错误消息标明）；`damping` 在 SRSS 下校验后忽略（`ζ<=0`/`>=1`/非有限仍拒绝；SRSS 结果与 ζ 无关）；JS `spectrum` 仅支持 `number[][]` 点列（未支持扁平数组/`{T,Sa}`/TypedArray）；默认 `numModes=min(n_free,6)` 在集中质量（转动 dof 无质量）模型上可能超过可用正特征值数 → `eigen` 透传 `badArgs`（需显式较小 `numModes`）；`M_tot` 为自由子空间 `rᵀMr`（固定端质量份额不计入）；额外返回 `modeCorrelation`（CQC 为 `ρ`、SRSS 为单位阵）；仅单方向/单点影响向量 `r`、等阻尼 CQC、组合仅位移逐分量 + 基底剪力；`modalDamping` 未做；无新 golden（解析/独立手算验证）；`eigen.rs` 仅 `assemble_dense` 可见性 `pub(crate)` 复用（无行为改动）；提交 `86834be`（独立审查通过 0 Blocker / 0 Major / 2 Minor → 已修订）。
- **M7-08 偏差与限制**：clean-room 按 Chopra / Clough & Penzien 经典模态阻尼公式自写，未做 OpenSees 黑盒对拍；`C_modal` 按任务书要求为**自由 dof 子空间算子**（固定 dof 行/列为 0），因此与 Rayleigh `βK·K v`（全 dof 行非零）在固定 dof 上的 `reactions()` 口径不同（自由 dof 响应、平衡残差与自由 dof 反力一致；对拍测试只比自由 dof 反力）——已写入 spec §5；`Φ`/`ω` 绑定 `set_modal_damping` 调用时刻的切线 `K` 与质量 `M`，材料屈服/模型改动后**不自动更新**（需重新调用；测试 Steel01 `ω 10 → √10`）；`C_modal` 稠密（`O(n_free²)` 存储/乘向量/切线并入 → 小-中模型，与 `eigen` 同一规模建议）；`ExplicitDifference` 不支持模态阻尼（`badArgs`，`run(0)` 也校验）；模态启用期间快照 `toJSON()`/`saveBinary()` 拒绝（`unimplemented`，消息含 `modal damping`），`clearModalDamping()` 后恢复、不新增快照字段；`ζ ∈ [0,1)`（拒绝 `>=1`）；`mode` 重复拒绝；`rigidDiaphragm` → `unimplemented`；与 Rayleigh 互斥（后设置者生效）；`ζ = 0` 允许（空算子但 `modal_damping = Some`）。提交 `aa5ac31`（独立审查：不通过 0 Blocker / 1 Major / 2 Minor / 0 Nit → 审查修订完成；报告 `docs/reviews/codex-independent-review-M7-08-2026-12-22.md`）。
- **M7-09 偏差与限制**：clean-room 自写（按小转动刚体运动学 + 既有隔板主从变换公式；未做 OpenSees 黑盒对拍）；**仅静力**（与隔板同集合：`LoadControl` 全部算法 + `MinUnbalDispNorm`；`DisplacementControl` / `ArcLength` / 时程 / `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`）；`beam` 仅 `(ndm,ndf) = (2,3)` / `(3,6)`，`bar` 对任意合法 `(ndm,ndf)` 生效（平动 `0..min(ndm,ndf)`）；**冲突语义**：同一 `(从节点, dof)` 只允许一条约束（创建期 `badArgs`），从 dof 已固定 → 求解期 `badArgs`，主 dof 固定 → 从 dof 约束为 0（显式冲突而非「约束优先/固定优先」）；节点不存在的错误码新约束用 `badArgs`（与 `rigidDiaphragm` 既有 `NotFound` 不同，既有行为未改）；JS `dofs` 元素 `NaN`/±Inf → `nonFinite`（与 `single_dof` 约定一致，其余非法 → `badArgs`）；快照字段追加在 `diaphragms` 之后（version 1 内向后兼容，旧快照缺字段 → 空列表，恢复顺序 `diaphragms → equalDofs → rigidLinks`）；`imposedMotion` 仍未实现、不支持快照；隔板 `ndf=6` 检查改为仅隔板存在时执行（新约束支持任意合法 ndf）；环在求解期而非创建期检测（与隔板一致）；`build_transform` 的约束行共享同一 `raw` 表（隔板 + equalDOF + rigidLink 混用合法，dof 级冲突创建期拒绝）；`system_matrix()` 仍返回未消去约束的完整 `K`。提交 `31bc3be`（独立审查：不通过 0 Blocker / 1 Major / 3 Minor / 1 Nit → 审查修订完成；报告 `docs/reviews/codex-independent-review-M7-09-2026-12-22.md`）。
- **M7-07 偏差与说明**：`RecorderSpec::ElementAxial` 保留兼容（旧 Rust 调用/JS `{element, field:"axialForce"}`：不支持轴向力元素保持基线 `unimplemented` + 消息 `element <tag> (<type>) has no axialForce`，与 `el.axialForce()` 一致；新显式 `Element{field,component}` 路径统一 `badArgs`），新增 `RecorderSpec::Element{element,field,component}`；快照统一规范化为 `{kind:"element", element, field, component}`，恢复后为 `Element` 新形态（旧 `ElementAxial` 不再产生，但 `toJSON()` 字节等价）；`component` 只接受非负整数值（非数/非有限/负数/小数 → `badArgs`，不是 `nonFinite`；`null`/`undefined` 缺省 0；节点选项 `component:null`/`field:null`/`response:null` 按 `get_prop` 视同未给）；创建期按当前元素响应校验字段/分量，记录期若元素响应 `None`/变短写 `NaN` 并继续（不改变 `record_step` 成功/失败，`Envelope` NaN 计 `count` 不参与极值）；快照非有限样本/包络极值用字符串标签 `"NaN"`/`"Infinity"`/`"-Infinity"` 编码（recorder 样本允许 `±Infinity`；envelope 六字段只允许全 `NaN` 或全有限，`count>0` 的 `±Infinity` → `badArgs`；`times` 必须有限）；包络恢复校验强于最少要求（`count==0` 六个极值/时刻必须全 NaN；`count>0` 全 NaN 或全有限且 `max>=min`、`absMax∈{max,min}`、`|absMax|=max(|max|,|min|)`，且时刻自洽 `max==min→maxTime==minTime`、`absMax==max→absMaxTime==maxTime`、`absMax==min→absMaxTime==minTime`；并列首次由 `Envelope::update` 保证）；记录器/包络规格引用缺失节点/元素在恢复时报 `badArgs`（路径 `recorders[i].spec`）而非 `notFound`；旧快照缺 `recorders`/`envelopes` 按空列表兼容，新快照总输出空数组；`uniformExcitation`/自定义/插件仍 `unimplemented`；未提供多 dof/多点记录/采样定时器/文件 sink/快照压缩；初始提交 `46c2153`，独立审查结论 **不通过（0 Blocker / 1 Major / 6 Minor / 3 Nit）→ 审查修订完成**（本修订提交 `101e4b9`）。
