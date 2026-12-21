# M7 首批（优先级 1–2）独立 codex 审查报告（2026-12-21）

- 审查对象：M7 首批 `ArcLength` / `MinUnbalDispNorm` 静力积分器 + `eigen` 特征值/模态，基线 `6318257`（`a696016` M6.5 审查回填 → `6318257`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定（不改仓库；不跑构建/E2E/文档站）。
- 元信息：`PRE HEAD=6318257 dirty=0` · `POST HEAD=6318257 dirty=0` · `CODEX_EXIT=0`
- prompt / 输出 / 终段存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_{prompt.md,out.txt,meta.txt}`、`M7_review_final.md`
- 审查范围：`crates/feajs-analysis/src/{static_analysis.rs,eigen.rs,lib.rs}` · `crates/feajs-api/src/{session.rs,lib.rs}` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js` facade/d.ts · `crates/feajs-api/tests/{m7_integrators.rs,m7_eigen.rs}` · `tests/js/{m7_integrators.test.ts,m7_eigen.test.ts}` · `examples/{arc_length_pushover.js,modal_analysis.js}` · `apps/web/e2e/simulator.spec.js`（Example 1.1 首帧竞态修复）· `docs/specs/M7-01-integrators.md`、`M7-02-eigen-modal.md`、`docs/MILESTONE-M7.md`、`docs/00` §3k/§3l、README、guide/site。

## 审查结论（codex 原文）

**核心数学实现与数值结果正确，回归、测试、预算全部通过，0 blocker、3 Major、6 Minor、3 Nit；建议先补 3 项 Major 的修订与回归测试，再宣告 M7 首批闭环。** 审查全程只读，`PRE HEAD=6318257 dirty=0`，收尾 `POST HEAD=6318257 dirty=0`。

### Major（3）

1. **ArcLength save/restore 峰后方向丢失，恢复后跳回错误分支** — `crates/feajs-api/src/session.rs:297` 的 `arc_length_prev_du` 不进入快照、`:1716` 恢复后 `prev_du=None`、首步固定 `sign=+1`。复现：1-DOF `Concrete01`、`Δs=0.003`，连续跑到 step 8 后 `u=-0.024,t=7.844444`，后续应为 `(-0.027,7.727778) → (-0.030,7.611111) → (-0.033,7.494444)`；`toJSON/fromJSON` 后新建 ArcLength 得 `(-0.021,6.435600) → (-0.018,5.026756) → (-0.015,3.617912)`，沿上升支回弹。`docs/specs/M7-01-integrators.md:346` 仅写「方向状态同样不序列化」，未警示会跳到错误分支；cut=6（峰前）一致，cut=8/10 错误。建议：序列化方向状态，或恢复后明确拒绝 ArcLength 续算；至少补警示与峰后 cut 回归测试。
2. **ArcLength 对 Path/Trig 非零初始荷载失败，与文档「支持 Path/Trig」矛盾** — `crates/feajs-analysis/src/static_analysis.rs:1175` 丢弃步首压实力 `f_int(u0)`，仅保留 `p0` 做长度/有限性检查；`:1185` 起预测仅用 `q=K⁻¹dP/dt`，隐含 `P(t0)=f_int(u0)`，而函数注释 `:1037` 写有 `R0=P(t0)−f_int(u0)`。复现：`Path([1,2])`、`step=0.01` → `convergence test=ArcLength iter=0 norm=1.0`；`Path([0.001,0.002])`、`step=1e-5` → `norm=1e-3`；`Trig` 非零偏移同样失败；`Path([0,1,2,1])` 首两段正常、冻结段 `dP/dt=0` 报 `badArgs` 属设计内。`docs/specs/M7-01-integrators.md:190` 未说明 `P(0)` 必须为零。建议：首步纳入 `K⁻¹R0` 处理初始不平衡，或明确拒绝 `P(t0)≠f_int(u0)` 并改文档/补测试。
3. **MinUnbalDispNorm 配合默认/允许的 Linear 在非线性模型上静默输出不平衡状态** — `crates/feajs-wasm/src/classes.rs:535` 默认 `algorithm=Linear`、`static_analysis.rs:1326` 将 MinUnbal+Linear 直接转 `run_static_step`（每步只做一次切线求解），`session.rs:1828` 仍按 `k=1` 放大步长。复现：`Concrete01` 5 步 `t=[0.5,1,1.5,2,2.5]`，残差 `|P−f_int|=[7.81e-3,1.04e-3,2.31e-2,6.84e-2,1.3992e-1]`，每步仍 `ok:true`、`iterations=[1]`、`norms` 实为位移范数。`docs/specs/M7-01-integrators.md:229` 仅写「允许」，未警示非线性不保证平衡。建议：非线性模型拒绝线性路径或强制残差检查/显式 opt-in；补非线性测试并更新文档与默认算法建议。

### Minor（6）

4. **ArcLength `run(0)` 跳过参数/组合校验**（`session.rs:1697` 直接 `0..steps` 循环；`run_with_into` `:1653` 无前置校验）：Rust 直调 `ArcLength` + `step<=0`/`Linear`/`rigidDiaphragm` + `run(0)` 返回 OK，而 MinUnbal 在 `:1756` 循环前统一校验；JS 构造函数已校验 `step`，但算法/隔板仍被绕过；文档 `:191` 写「空操作」。建议循环前统一校验或文档明确并补测试。
5. **MinUnbal/NormDispIncr 在宽松容差 + ModifiedNewton 下可假收敛**（`static_analysis.rs:617` 用 `‖Δu‖<tol` 而非残差；`:1327` 复用）：`Steel01`、`dlambda1=3`、`Jd=1`、`ModifiedNewton(tol=2.5e-3)` 返回 `ok:true,t=3,u=0.00498,N=1.0398`，残差 `1.9602`。属既有 `NormDispIncr` 语义（ArcLength 用 `‖R‖<tol` 正确），但 MinUnbal 自适应步长会基于偏小 `k` 放大。建议文档说明判据风险，或加残差护栏/可选 `NormUnbalance` 检查。
6. **`eigen` 冷启动或失败回滚后 `toJSON()` 非逐位保持**（`eigen.rs:254` 调 `assemble_tangent` 触发单元 `update`；`truss.rs:297` 的 commit/revert 不恢复 `length/dir` 查询缓存）：冷启动直接 `m.eigen()` 后 `toJSON()` 中 Truss `length 0→10`、`dir [0,0,0]→[1,0,0]`、`Concrete01 endStrain 0.0→-0.0`；先 `systemMatrix()` 一次则逐位一致。位移/应力/time 等物理状态不变；MinUnbal 首步失败回滚亦 `jsonBitSame=false`。文档 `M7-02:267` 称「等价幂等」。建议回滚恢复查询缓存，或文档改「物理状态不变，几何缓存可能同步更新」并补状态位比较测试。
7. **Jacobi 固定 100 轮无收敛检查**（`eigen.rs:127` 循环后 `:189` 直接返回对角元）：若 100 轮未达 `off≤1e-15·diag` 也不报错，病态输入存在静默未完全对角化风险且无测试。建议循环后复算 `off` 未收敛返回明确 `FeaError`（或文档/测试固化）。
8. **文档状态仍停留在「工作树未提交/待父代理验收」**：M7-01:3、M7-02:3、MILESTONE-M7:3、`docs/00:4,:452`、`README.md:122` 与 HEAD `6318257` 矛盾；建议统一回填。
9. **`packages/fea.js/README.md:18` 对 `r.norms` 的说明仅适用 ArcLength**：实际 ArcLength 为 `‖R‖`、MinUnbal+Newton/ModifiedNewton 为 `NormDispIncr` 的 `‖Δu‖`、MinUnbal+Linear 为 `‖u‖`；建议按积分器分别说明。

### Nit（3）

10. **M7-01 对「精确极限点奇异」表述过强**（spec:338）：1-DOF `Concrete01` `Δs=0.002` 可采样越过 `u=-0.02,t=8`（浮点采样并非精确零切线）；改为「某些采样/多 DOF 或切线恰为数值零时可能奇异」。
11. **MinUnbalDispNorm 首步不受 `minLambda/maxLambda` 约束**（`session.rs:1811` 首步直接 `dlambda1`、`:1828` 仅后续 clamp）：实测 `dlambda1=0.5,maxLambda=0.1` → `[0.5,0.1,0.05,0.025]`；`dlambda1=0.001,minLambda=0.02` 首步低于下限；spec:215 写了首步 `dlambda1` 但 :217「min/max 约束绝对值」易歧义。明确「仅约束后续步」或首步也 clamp 并测试。
12. **Cholesky 相对阈值会拒绝高对比度但合法的 SPD 刚度**（`eigen.rs:57` `1e-12*max_diag`）：实测对比度 `ε=1e-11` 可用（`λ≈5e-12`），`ε=1e-12/1e-13` 被报 `badArgs (K not positive definite)`；已写入限制，建议作为显式已知限制/可配置阈值说明。

## 独立验证（codex 实测）

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **383 passed / 0 failed / 2 ignored**；`m7_integrators` **11**、`m7_eigen` **5**、`eigen::tests` **1**。
- `pnpm test` **31 files / 201 tests passed**（+2 files/+16）；examples **29/29**；`check:budget` ✓：raw **1,337,846 B** / gzip-9 **465,181 B**（门限 1,572,864 / 512,000）。
- `site/` grep 0 命中；`git diff a696016..6318257 --stat` 31 files，未改 `Cargo.toml`/lockfile/goldens/`model_io.rs`；E2E 改动仅新增 `waitForFunction(framesRendered>0)` 未削弱断言。
- ArcLength 独立数值：1-DOF `Concrete01` 15 步 `max |‖Δu‖−Δs|=2.602e-18`、最大残差 0、`iterations=[1]×15`、末步 `t=7.027777777777778`，与同 u 的 DisplacementControl `max|Δt|=8.882e-16`；2-DOF 链 20 步 `tMax=5.330552,tLast=4.118988`、约束误差 `6.07e-18`；`step=0.02` ~14 步后 `singular`、`step=0.05` 首步 `singular`、`step=0.1` 首步 `convergence`；`maxIter=1` 失败回滚后 `time/u/轴力/toJSON` 逐位不变、随后可继续；1-DOF ModifiedNewton 通过；2-DOF `step=0.005` 50 iter 报 `NormUnbalance norm≈1.457e-9`（tol 1e-9）。
- MinUnbal 独立数值：`Jd=1,min=0.02,dlambda1=0.1` → `[0.1,0.05,0.025,0.02,0.02,0.02]`；`Jd=5,max=0.1,dlambda1=0.01` → `[0.01,0.025,0.0625,0.1,0.1,0.1]`；负 `dlambda1=-0.1` → `[-0.1,-0.05,-0.025,-0.02,-0.02]`；`run(8)` 与逐次 `run(1)` 均 `t=1.975` 差 0；参数 `0/NaN/Inf/Jd=0/min>max/未知键` 均 `FeaError` 且 name/code 正确；`dlambda1=7` 首步成功后失败回滚，`time/u/N/iters` 不变，重试同参数重复失败、换小步长可继续；`rigidDiaphragm` Rust 测试通过。
- Eigen 独立数值：8 单元 2D 悬臂梁（24 自由 dof）前三阶 `λ=[0.0123624148702472, 0.485596464716785, 3.81117827003635]`；NumPy 重算 `max_rel_lam=5.136e-13`（文档 5.704e-13 同量级）、`max_mode_diff=4.552e-15`、残差 `6.697e-13`、正交性 `1.568e-15`；Euler–Bernoulli 相对误差 `2.08e-6 / 8.00e-5 / 6.08e-4`；3-DOF 链相对解析误差约 `7.17e-16 / 1.83e-16 / 1.75e-16`；质量矩阵：纯节点质量 `λ=50`、`rho` 集中 `λ=100`、节点+`rho` 集中 `λ=33.333333333333`（正确累加不双计）、一致质量 `λ=37.5`；集中质量 2 单元梁 `eigen(2)/(4)` 成功、`eigen(5)` 报 `badArgs`、`eigen(4)` 残差 `8.53e-14`。
- 回归边界：MinUnbal+ConstantSeries 正常；Path/Trig 在 MinUnbal 路径正常；未发现与 Newmark/旧 integrator 解析冲突；M6.5 快照 schema 未改（`model_io.rs` 不在 diff）。
- 未验证（只读）：未重跑 `build:js`/release wasm、`apps/web build`/E2E、`docs:build`、`build:plugins`；E2E 只做静态 diff 检查。未系统覆盖任意 3-DOF 纤维梁 ArcLength 越峰、Path/Trig 端点跳变全组合、MinUnbal 与 save/restore 后自适应状态、完整 3D ndf=6 耦合质量矩阵、n>300 eigen 性能/未收敛、近奇异 M 噪声；Rust `run_with(...,0,...)` 参数绕过为静态推导。

## 处理与修订记录（2026-12-21）

**处理：3 Major + 6 Minor + 3 Nit 全部修订。**

1. **Major 1（ArcLength save/restore 方向）**：`arc_length_prev_du` 纳入 M6.5 快照（JSON + 二进制；字段可缺省兼容旧快照；恢复时校验长度==ndof/有限）；恢复后 ArcLength 续算与连续路径一致（cut=6/8/10，峰后不跳回上升支）；旧快照缺字段的峰后恢复在 spec 警示；Rust+JS 回归（JSON/二进制）。
2. **Major 2（ArcLength 非零初始荷载）**：步首 `R0=P(t0)−f_int(u0)`、`r=K⁻¹R0`、`q=K⁻¹dP/dt`，预测 `Δu=r+qΔt` 满足 `‖Δu‖=Δs`（二次方程 `a=‖q‖²,b=2r·q,c=‖r‖²−Δs²`），迭代校正保持约束；`q≈0` 分支明确处理/报错并文档化；补 `Path([1,2])`、`Path([0.001,0.002])`、非零偏移 `Trig`、`Path([0,1,2,1])` 冻结段测试；既有 `P(0)=0` 路径数值不变；spec 更新。
3. **Major 3（MinUnbal + Linear）**：`MinUnbalDispNorm` 拒绝 `Algorithm::Linear`（`badArgs`，Rust/wasm 两侧）；JS/wasm `analysis("static", { integrator: new MinUnbalDispNorm(...) })` 未显式给 `algorithm` 时默认 `NewtonRaphson`（ArcLength 同理），显式 `Linear` 报错；既有 Linear 自适应测试改用 Newton/ModifiedNewton 验证公式；补非线性模型默认算法残差回归 + 显式 Linear 拒绝测试；文档/d.ts/README 更新。
4. **Minor 4（run(0) 校验）**：ArcLength/MinUnbal 循环前统一校验参数/算法（非 Linear）/隔板限制，`run(0)` 也生效；Rust+JS 测试。
5. **Minor 5（NormDispIncr 假收敛）**：spec/guide 明确 `Newton/ModifiedNewton` 判据 `‖Δu‖<tol` 的既有语义与宽松 tol + ModifiedNewton 风险，MinUnbal 自适应受影响提示（建议收紧 tol 或用残差判据的 ArcLength）。
6. **Minor 6（eigen 只读）**：`eigen` 改为在克隆域上装配切线/调用 update（原 Domain 不变），冷启动/预热/失败路径 `toJSON()` 逐位一致（含 Truss 查询缓存与符号零）；补状态位比较测试；MinUnbal 失败回滚查询缓存差异文档如实说明（物理状态不变）；更新 M7-02:267。
7. **Minor 7（Jacobi 收敛检查）**：100 轮后复算 off-diag 与阈值，未收敛返回明确 `FeaError`；内部测试用 `max_sweeps=1` 触发。
8. **Minor 8（文档状态）**：M7-01/M7-02/MILESTONE-M7/`docs/00`/README/guide 回填 `6318257` + 审查结论（0 blocker/3 major/6 minor/3 nit → 修订）+ 修订记录/计数/体积。
9. **Minor 9（`r.norms` 语义）**：`packages/fea.js/README.md` 与 guide 按积分器/算法分别说明（ArcLength `‖R‖₂`；Newton/Modified 的 `‖Δu‖₂`；Linear 的位移范数——以实际代码为准）。
10. **Nit 10/11/12**：M7-01 极限点措辞弱化；MinUnbal 首步不 clamp 明确「min/max 仅约束后续步」；Cholesky 阈值作为显式已知限制写入（含对比度说明）。

### 修订后复验（父代理实测，2026-12-21）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **392 passed / 0 failed / 2 ignored** · `pnpm test` **31 files / 205 tests** · examples **29/29** · `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,355,139 B** / gzip-9 **471,620 B**（预算 1,572,864 / 512,000 B）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**（3.2 min）。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-2026-12-21.md`；审查修订提交 `99affb2`（`M7 首批审查修订`，紧随 `6318257`）。
