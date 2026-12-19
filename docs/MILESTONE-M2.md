# MILESTONE M2 — 材料 / 截面非线性纵向切片（梁柱 · 纤维截面 · 推覆与滞回）

> 状态：**完成（2026-12-19）**（含 3 项明确移入 backlog 的缺口，见 §6） · 版本 `0.1.0-dev`
> 实现依据：`docs/specs/M2-01…M2-06*.md` · oracle golden：`tests/golden/L2_*.json`（openseespy 3.8.0，dev-only；**不分发**）
> 切片提交：`d8847a8`（M2-01）· `fcae672`（M2-02）· `159488c`（M2-03）· `eb45e32`（M2-04）· `dcf1d57`（M2-05a）· `61e1b24`（M2-05b）· `195e2f6`（M2-06）· `40c5321`（M2-05c）

---

## 1. 切片总览

| 片 | 内容（提交） | spec | golden | 关键对拍结果 |
|---|---|---|---|---|
| **M2-01** `d8847a8` | `ElasticBeamColumn2D` + `Linear2D`（`ndm=2, ndf=3`） | `specs/M2-01-elastic-beam-2d.md` | `L2_beam2d.json` | 悬臂 `PL³/3EI`、端弯矩 `ML/EI` 闭式；含斜杆；`basicForce/basicDeformation` 查询 |
| **M2-02** `fcae672` | `Steel01`（双线性随动硬化 `H=bE/(1−b)`）+ `NewtonRaphson` / `ModifiedNewton`（`‖Δu‖₂<tol`，不收敛回滚） | `specs/M2-02-steel01-newton.md` | `L2_steel01.json` | 单杆 5 步拉伸（弹性→屈服→硬化）；迭代次数 `[2,2,3,2,2]` 对 OpenSees |
| **M2-03** `159488c` | `Concrete01`（Kent–Scott–Park + Karsan–Jirsa 卸载）· `FiberSection2D`（`RectPatch` / `StraightLayer`）· `ZeroLengthSection` · `DisplacementControl`（增广 Newton 反解 `t`） | `specs/M2-03-fiber-section-moment-curvature.md` | `L2_moment_curvature.json` | 24×24 截面 + 上下 3 根 A=0.6 @ y=±9；轴压 −100 → 30 步 DC 到 κ=6e−4：**最大相对差 5.2e−13** |
| **M2-04** `eb45e32` | `DispBeamColumn2D`（位移法纤维梁）· `IntegrationRule::{Legendre, Lobatto}`（1..5 / 2..5）· `CircPatch`（环形扇区精确面积/形心）· `PDelta2D` 占位 `unimplemented` | `specs/M2-04-disp-beam-column-2d.md` | `L2_pushover.json` | 纤维柱 pushover 80 步（ux→4.0）双规则：**Lobatto 5.7e−10 / Legendre 7.6e−10** |
| **M2-05a** `dcf1d57` | `ElasticPP`（弹性-理想塑性，`epsyN>0` 取反、`eps0`）· `Steel02`（Giuffré–Menegotto–Pinto：`R=R0(1−cR1ξ/(cR2+ξ))`、`ξ=|ε_m−ε_0|/ε_y`） | `specs/M2-05a-materials-elasticpp-steel02.md` | `L2_materials.json` | OpenSees 单位材料路径：ElasticPP 19 点、Steel02 30 点（σ/Et **1e−8**）；单杆循环 DC golden：ElasticPP 28 步 / Steel02 64 步 |
| **M2-05b** `61e1b24` | `ForceBeamColumn2D`（柔度法力法纤维梁：`b(ξ)` 平衡插值 + 截面反解 Newton + 单元状态确定内迭代（预测 + Armijo 线搜索））· `PDelta2D`（`f += (N/L)Δh`、`K += (N/L) h hᵀ`）接到 3 种 2D 梁 | `specs/M2-05b-force-beam-and-pdelta.md` | `L2_force_beam.json` · `L2_pdelta.json` | force beam 全钢柱 pushover 80 步双规则（~1e−13）；PDelta：elastic/disp/force × linear/pdelta 6 组合 + 解析比 `9/8.2=1.097561` |
| **M2-06** `195e2f6` | `ElasticBeamColumn3D` + `Linear3D { vecxz }`（3D Euler–Bernoulli，`ndm=3, ndf=6`） | `specs/M2-06-elastic-beam-3d.md` | `L2_beam3d.json` | cantilever · inclined（vecxz=[1,2,3]）· 3 杆刚架 frame3d：全字段 ~1e−12，全局平衡（ΣF=0、ΣM=0）通过 |
| **M2-05c** `40c5321` | `Concrete02`（Kent–Scott–Park 受压包络 + 线性受拉软化 + 卸载/再加载退化；`λ/ft/Ets` 缺省） | `specs/M2-05c-concrete02.md` | `L2_concrete02.json` | 材料路径 41 点 `[ε,σ,E_t]` + 单杆桁架 DC 循环 76 步 `{u,N,t}`：全对上（应力 1e−6 / 切线 1e−4 相对；唯一例外为 σ=0 过渡点 OpenSees 切线怪值不作断言） |

## 2. 当前能力（M2 结束时的对外 API 面）

- **材料（`feajs-materials`）**：`Elastic` · `Steel01` · `Steel02` · `ElasticPP` · `Concrete01` · `Concrete02`（+ `FiberSection2D`：`RectPatch` / `CircPatch` / `StraightLayer` 纤维，参考轴 = 面积形心 `εᵢ=ε₀−κŷᵢ`、`N=ΣσA`、`M=−ΣσAŷ`）
- **单元（`feajs-elements`）**：`Truss`（2D/3D）· `ElasticBeamColumn2D`（`Linear2D`/`PDelta2D`）· `DispBeamColumn2D`（纤维，Legendre/Lobatto，`Linear2D`/`PDelta2D`）· `ForceBeamColumn2D`（纤维力法，Lobatto 默认 3 点，`Linear2D`/`PDelta2D`）· `ElasticBeamColumn3D`（`Linear3D{vecxz}`）· `ZeroLengthSection`（`ndm=2,ndf=3`）
- **分析（`feajs-analysis`）**：`Algorithm::{Linear, NewtonRaphson{tol,max_iter}, ModifiedNewton{…}}` · `Integrator::{LoadControl{step}, DisplacementControl{node,dof,step}}` · 静力步：`run_static_step` / `run_newton_step` / `run_disp_ctrl_step`（不收敛 / 奇异 → 位移、材料状态、`time` 全回滚 + `FeaError.convergence/singular`）
- **JS 类 API（`fea.js`）**：`Model` · `Node` · `Elastic/Steel01/Steel02/ElasticPP/Concrete01/Concrete02` · `Truss` · `Linear2D/PDelta2D/Linear3D` · `ElasticBeamColumn2D/ElasticBeamColumn3D` · `FiberSection/{RectPatch,CircPatch,StraightLayer}` · `Legendre/Lobatto` · `DispBeamColumn2D/ForceBeamColumn2D/ZeroLengthSection`（`addElement(spec)` 按 `kind` 分派）· `LinearSeries/ConstantSeries` · `LoadControl/DisplacementControl` · `Linear/NewtonRaphson/ModifiedNewton` · `Analysis` · `ElementRef`（`force/basicForce/basicDeformation/sectionForce/sectionDeformation/axialForce`）
- **错误码**：`badArgs` · `notFound` · `nonFinite` · `singular` · `convergence` · `unimplemented` · `disposed` · `abiMismatch` · `io` · `other`（见 `docs/guide/api-analysis.md` 错误速查）

## 3. 对拍数字汇总（oracle：OpenSeesPy 3.8.0）

| golden | 容差 (rtol/atol) | 规模 | 关键值 | 本实现 vs oracle |
|---|---|---|---|---|
| `L2_beam2d.json` | 1e−10 / 1e−12 | 悬臂（x 向 / 斜杆） | `uy=−1.92, rz=−0.024`（EI=2000, P=−10, L=120） | ≤1e−12 |
| `L2_steel01.json` | 1e−10 / 1e−12 | 单杆 5 步（含迭代次数） | `iterations [2,2,3,2,2]` | 精确 |
| `L2_moment_curvature.json` | 1e−6 / 1e−9 | 轴压 + 30 步 DC | step1 `M=1035.37`；step30 `κ=6e−4, M=3286.6437, ux=5.1891e−3` | **5.2e−13** |
| `L2_pushover.json` | 1e−6 / 1e−9 | 纤维柱 80 步 × 双规则 | step80 Lobatto `Mi=6058.568493214616`；Legendre `6058.1145292683395` | Lobatto 5.7e−10 / Legendre 7.6e−10 |
| `L2_materials.json` | 1e−6 / 1e−9 | ElasticPP 28 步 + Steel02 64 步 | Steel02 末步 `N=−56.7235278682` | 全字段一致（单位材料路径 1e−8） |
| `L2_force_beam.json` | 1e−6 / 1e−9 | 力法全钢柱 80 步 × 双规则 | step80 Lobatto `Mi=137673.942516`；Legendre `135613.734439` | ~1e−13 |
| `L2_pdelta.json` | 1e−6 / 1e−9 | 3 单元 × {Linear,PDelta}，各 8 步 | `elastic_pdelta` 末步 `ux=0.3658537, R1z=329.2682927` | 一致；解析放大比 9/8.2 |
| `L2_beam3d.json` | 1e−9 / 1e−9 | cantilever / inclined / frame3d | `frame3d disp3=[1.3907407, 19.9105556, −3.534, …]`，`R1=[−4,−5,2,497,−634,−920]` | ~1e−12 |
| `L2_concrete02.json` | 1e−6 / 1e−9 | 材料 41 点 + 桁架 DC 76 步 | 受拉 `ε=0.0008→σ=0.176 (E_t=220)`；`ε=−0.005→−3.4166667`；卸载过零 `ε=−0.002→+0.23193853`；step 30 `N=−3.416667` | 全对上（σ 1e−6 / E_t 1e−4 相对）|

## 4. OpenSees 语义对齐（M2 新增，oracle 实测 / 文档）

- **Steel01**：`H = bE/(1−b)`（`σ_tr = E(ε−ε_p)`、`η=σ_tr−α`，`|η|≤fy` 弹性、否则 `dλ=(|η|−fy)/(E+H)`）；零应变增量保持 committed 切线。
- **Concrete01**：Kent–Scott–Park 抛物线上升段 + 线性下降至 `(epsU, fpcu)` + 平台；Karsan–Jirsa 卸载/再加载（含 `ε<epsc0` 段）；无受拉。
- **Concrete02**：受压包络同 Kent–Scott–Park；循环卸载/再加载由极值点 `(ε_c,σ_c)` 经分段闭式 `a(x), b(x)`（`x=ε_c/epsc0`；`x≤1` 抛物线段、`1≤x≤r_e`、`x≥r_e` 平台 crushing 各一段）→ `r=1−(1−λ)/(a+bλ)`、`E_sec=E0·r`、`E2=E_sec/2`、`ε_p=ε_c−σ_c/E_sec`、折点 `ε_k`；卸载 `E0→E2` 两段到 `(ε_p,0)`；折返回压 `E0→E_sec(ε−ε_p)`；受拉=随 `ε_p` 平移的线性上升/软化包络 `min(包络, E_tu·ε′)`，`ε′≥ε_tu` 拉死，`E_tu` 跨受压循环保留。
- **ElasticPP**：`epsyN > 0` 取相反数；`ε_eff = ε − eps0`；`≥/≤` 边界为塑性侧。
- **Steel02**：`R` 在每条分支起点用 `ε_max/ε_min`（初值 `±ε_y`）计算并保持；方向翻转 → 以 committed 点为新反向点；零增量保持。
- **DispBeamColumn2D**：`κ(ξ)=((6ξ−4)θ_i'+(6ξ−2)θ_j')/L`、`Q=LΣwBᵀs`、`K_b=LΣwBᵀDB`；每积分点克隆截面；默认 `Legendre{3}`。
- **ForceBeamColumn2D**：默认 `Lobatto{3}`；`s(ξ)=b(ξ)Q`、`b=[[1,0,0],[0,−(1−ξ),ξ]]`；相容方程 `g(Q)=LΣw bᵀe_k(Q)−q=0`；**必须**带初值预测 `Q₀=Q_c+K_b,c(q−q_c)` 与 Armijo 回溯线搜索（纯 Newton 在全钢截面强化段折点处二周期振荡，实测卡在 `‖g‖≈1.2e−3`）；截面反解容差 `1e−10·(1+|s*|)`、单元内迭代 `‖g‖₂ ≤ 1e−13·(1+‖q‖₂)`、≤60 次。
- **PDelta2D**：基本系统同 Linear；`f += (N/L)Δh`、`K += (N/L) h hᵀ`，`h=[s,−c,0,−s,c,0]`，`Δ=h·d=v_j'−v_i'`；`N` = 当前基本轴力（拉正；force beam 取收敛 `Q[0]`）；切线不含 `∂N/∂d`（同 OpenSees）。
- **Linear3D / ElasticBeamColumn3D**：`x=(pj−pi)/L`、`z=normalize(vecxz−(vecxz·x)x)`、`y=z×x`；`T=diag(R,R,R,R)`；局部 12 元杆端力 = OpenSees `localForce`（`[0]=−N`）。
- **DisplacementControl**：`t` 为未知量，增广方程 `KΔu − (dP/dt)Δt = R`，`‖R‖₂<tol`；`Algorithm::Linear` 与 DC 组合 → `badArgs`。
- **失败回滚（含查询缓存）**：`Analysis.run` 任何失败（不收敛 / 求解奇异 / 状态确定错误）→ 节点位移、各积分点截面/纤维状态、`time` 以及**单元查询缓存**（`basicForce` / `basicDeformation` / `force` / `sectionForce` / `sectionDeformation` / `axialForce`）全部回到上一收敛步——各单元 `commit_state` 存查询快照、`revert_to_last_commit` 恢复（不是清零、也不是失败 trial 值）。

## 5. 测试与验证（M2 收尾实测，2026-12-19）

| 项 | 结果 |
|---|---|
| `cargo test --workspace` | **147 passed, 0 failed**（lib 单测 95 + api 集成 14 文件 52；api 集成见下） |
| `cargo clippy --workspace --all-targets -- -D warnings` | clean |
| `cargo fmt --all --check` | clean |
| `pnpm test`（vitest 5.1.2） | **14 files / 74 tests passed** |
| `pnpm build:js` | wasm node + web 双 target 构建通过 |
| `node examples/*.js` | **12 个示例** 全部可跑（输出见 `examples/README.md`） |
| oracle 用例 | `oracle/cases/L2_*.py` 9 个（beam2d · steel01 · moment_curvature · pushover · materials · force_beam · pdelta · beam3d · concrete02） |

API 集成测试文件（14）：`l1_example1_1` 3 · `l1_multistep` 4 · `l1_queries` 5 · `l1_truss_3d` 1 · `l2_beam2d` 5 · `l2_steel01` 5 · `l2_moment_curvature` 3 · `l2_pushover` 3 · `l2_materials` 2 · `l2_force_beam` 3 · `l2_pdelta` 7 · `l2_beam3d` 4 · `l2_concrete02` 2 · `l2_rollback` 5（审查修订回归）。
JS 测试（14 文件）：`l1_*` 4 文件 + `l2_{beam2d,steel01,moment_curvature,pushover,materials,force_beam,pdelta,beam3d,concrete02,rollback}` 10 文件。

## 6. 已知缺口 / 推迟（诚实清单）

- **`Hysteretic`（三线性骨架 + 捏缩/损伤）**：**未实现 → backlog**（按 `docs/00` M2-05c 括号约定）。
- **`constraints: "penalty"`**：`fix` 走 dof 消元（等价 transformation 处理器）；penalty 需约束处理器抽象层 → 放 M3（与 `equalDOF` 等 MPC 一起）。
- **`ZeroLength`（弹簧）/ `TwoNodeLink`**：M3 单元扩展。
- **3D 扩展**：3D `PDelta` 变换、3D 纤维梁（`DispBeamColumn3D` / `ForceBeamColumn3D`）→ M3/M4。
- `numberer: "rcm"` 仍为 `unimplemented`（用户决定暂缓）。
- `Steel02` 各向同性硬化参数（`a1..a4`）与 `sigInit` 未暴露；`Concrete01/Steel01` 的 `eps0` 等未扩展。
- 文档站（Docusaurus/docs 页面）未搭；现在是 `docs/guide/*.md` 仓库内文档。
- 前端交互界面（`apps/web` 仍 M0 hello 页）→ M5。

## 7. 下一步（M3 入口建议）

1. 动力分析骨架（Newmark/HHT + 质量矩阵 + Rayleigh 阻尼）——M3 主线（见 `docs/00-开发路径.md` §3e）。
2. 趁 M3 重构装配层时一并做：约束处理器抽象（transformation / penalty）+ `equalDOF`、`ZeroLength` 弹簧类。
3. backlog 材料：`Hysteretic`（三线性骨架 + 捏缩/损伤，需要 spec + golden）。

---

## 8. 独立审查（本机 Codex CLI，2026-12-19）与修订

**方式**：`codex exec -s danger-full-access -m auto/deepseek-v4.1-flash` 在 `D:/OpenSeesRust` 做只读独立审计（只允许读 + 跑验证命令；`git status` 审前审后均 clean、HEAD 不变）：亲自重跑全量 gates、9 个 `oracle/cases/L2_*.py` 独立进程对拍（**9/9 diff=0**，openseespy 3.8.0.0）、9 类非 golden 黑盒抽查（材料/斜梁/斜 3D 梁/斜柱 PDelta/自定义 patch+Steel01+Lobatto4 的 Disp/Force 梁/偏心 CircPatch 零长度截面：位移误差 ≤2.8e−17、N/T 误差 ≤1.9e−8）、clean-room 检查（60 个新源文件 SPDX 齐全；无 OpenSees 源码/版权头拷贝）。

**结论**：`有实质缺陷（置信度：高）` —— 数值/golden 全对，但 `Analysis.run` 失败后的回滚未覆盖公开的 `ElementRef` 查询 API（违反本报告 §4 与 `docs/00` 的“状态完整回滚”承诺）。

| 级别 | 发现 | 处置 |
|---|---|---|
| Major | 失败步回滚后 `ElementRef` 查询返回零值或失败 trial 状态：Disp/Force 梁 `revert` 清零缓存、弹性梁 no-op/清缓存、`ZeroLengthSection`/`FiberSection` 只回滚纤维材料未回滚自身 `deformation/force/tangent`（复现：Disp 梁第 2 步失败后 `basicForce` 由 `[0,5940,0]` 变 0；`ZeroLengthSection` 返回失败 trial 值） | **已修**：各单元/截面 `commit_state` 存查询快照（`c_*`），`revert_to_last_commit` 恢复（Disp/Force 2D、Elastic 2D/3D、`ZeroLengthSection`、`Truss`、`FiberSection2D`）；`static_analysis` 三个入口（`run_static_step`/`run_newton_step`/`run_disp_ctrl_step`）加外层包装：任何错误（不收敛/奇异/状态确定错误）统一回滚。回归：`crates/feajs-api/tests/l2_rollback.rs` 5 + `tests/js/l2_rollback.test.ts` 6 + 既有单元测试更新 |
| Minor | 非法节点句柄：`ZeroLengthSection` 抛非 `FeaError` 的 wasm 类型错误；`Truss` 接受 `{tag:1}` 裸对象 | **已修**：facade `ZeroLengthSection` 校验 `instanceof Node`；wasm `node_tag_from` 要求 wasm `Node` 实例（`__wbg_ptr`），Truss/ElasticBeamColumn2D/3D/DisplacementControl 统一 `badArgs` |
| Minor | `Steel02` 允许 `cR2 = 0` 但 `R=R0(1−cR1·ξ/(cR2+ξ))` 在 ξ=0 时 0/0 → 首步 `nonFinite` | **已修**：校验收紧为 `cR2 > 0`（`badArgs`）+ spec/guide 同步（OpenSeesPy 3.8.0 同参数也失败，现契约明确） |
| Minor | 未知 `analysis` 选项被静默忽略，与 README“绝不静默忽略”不符 | **已修**：`Model.analysis` 白名单（`solver/integrator/algorithm/numberer/constraints`），其他键 → `badArgs`（值为 `undefined` 的忽略）；`numberer/constraints` 仍 `unimplemented` |
| Minor | 文档过时：M2 报告两处 API 测试文件数 15（实 13→加回归后 14）、`README.md` 进度行“M2 进行中 / Rust 95 / vitest 47 / examples 8”、`docs/00` 阶段“M1 进行中” | **已修**：更新为 14 / 147 / 74 / 12 及 M2 完成状态 |
| Nit | wasm 错误文案残留 “M1 supports only… / M1 uses plain numbering…” | **已修**：改为 “only \"static\" is supported” / “not implemented yet (plain numbering + plain constraints only)” |
| Nit | `docs/adr/0004-wasm-binding.md` 尾部多余空行（`git diff --check`） | **已修** |
| Nit | `rg -i opensees` 命中源码/测试注释（25+23+2 文件） | **保留**：均为 “oracle（openseespy 黑盒）对拍/语义对照” 说明，非源码拷贝、非对外 API/命名；clean-room 五条未被违反（见 `docs/03` §5） |

**修订后验证**：`cargo fmt --all --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **147 passed, 0 failed** · `pnpm build:js` ✓ · `pnpm test` **14 files / 74 tests passed** · `node examples/*.js` **12/12** · `git status` clean。修订提交 `81b0f68`。

**归属**：本审查记录属于项目/智能体文档（`docs/`：`docs/reviews/` + 本报告 §8 + `docs/00`）。面向用户的文档网站在 `site/`（VitePress，独立内容），其中不写 codex 审查。
