# M7-06（responseSpectrum 反应谱分析）独立 codex 审查报告（2026-12-21）

- 审查对象：M7-06（`docs/02` §M7 优先级 9 前半）：`responseSpectrum` 反应谱分析，基线 `86834be`（`9528c32` → `86834be`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=86834be dirty=0` · `POST HEAD=86834be dirty=0` · `CODEX_EXIT=0`
- prompt / 输出 / 终段存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_06_{prompt.md,out.txt,meta.txt}`、`M7_06_review_final.md`
- 审查范围：`crates/feajs-analysis/src/{response_spectrum.rs,eigen.rs,lib.rs}` · `crates/feajs-api/src/{session.rs,lib.rs}` · `crates/feajs-api/tests/m7_response_spectrum.rs` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js` facade/d.ts/dist · `tests/js/m7_response_spectrum.test.ts` · `examples/response_spectrum.js` · 文档（`docs/specs/M7-06-response-spectrum.md`、`docs/MILESTONE-M7.md`、`docs/00` §3p、README、guide/site 等）。

## 审查结论（codex 原文）

**通过，可合入：未发现 Blocker / Major；发现 2 个不影响数值与接口行为的 Minor 文档/消息一致性问题。**

- 核心数学、影响向量与自由 dof 映射、`M`/`K` 同源、谱插值、SRSS/CQC、只读语义、错误透传、JS/wasm API、示例与预算均正确。
- 题面 CQC 分母 `(1+r²)²` 是笔误；实现采用 `(1−r²)²`、`r=ω_i/ω_j`，满足 `ρ_ii=1`、对称、正定及 `ζ→0 → SRSS`，且已在 spec §3.6/§7 如实记录。
- `PRE HEAD=86834be dirty=0` → `POST HEAD=86834be dirty=0`；`git diff 9528c32..86834be` 共 23 个文件、5 个新增文件，goldens 与 `docs/images` 无改动。

### 问题清单

**Blocker**：无。**Major**：无。

**Minor（2）**

1. **文档验收占位尚未回填**：`86834be` 已入库，但 `docs/specs/M7-06-response-spectrum.md:3`、`docs/MILESTONE-M7.md:7,:333`、`README.md:3,:147`、`docs/00-开发路径.md:4,:12,:588,:618`、`docs/02:748` 仍写「提交占位 `父代理验收后提交`」。建议回填实际提交 `86834be`、审查结论与后续修订 hash，并移除占位语。
2. **`numModes=0` 的 JS/Rust 消息与 spec 不一致**：JS 解析层 `classes.rs:5076` 返回 `numModes must be a positive integer, got 0`；Rust 分析层 `response_spectrum.rs:281` 返回 `numModes must be >= 1`；spec 错误表 `:262` 仅列后者，JS 测试只断言错误码。错误码 `badArgs` 正确、行为不受影响；建议统一消息或 spec 分别注明并补 JS 消息断言。

**Nit**：无（可选补一句「单点谱任意 T 取该点 Sa」说明，实现与测试已正确）。

## 独立验证（codex 实测）

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **467 passed / 0 failed / 2 ignored**；`cargo test -p feajs-api --test m7_response_spectrum -- --nocapture` **9 passed**。
  - 1-DOF：`λ=50`、`T=0.888576587632`、`Γ=1.414213562373`、`M_eff=M_tot=2`、`V=0.6`、`u=0.006`；斜谱 `Sa=0.910861270105`、`u=0.018217225402`。
  - 2-DOF 链：`Γ=[1.3763819204711736, 0.3249196962329063]`、`massRatioSum=1`；手算最大差：模态 `1.110e-16`、SRSS/CQC `5.204e-18`；`V_SRSS=0.813885635340`、`V_CQC=0.814547888418`。
  - 3-DOF 链：`Γ=[1.6559705552113635, 0.47395245819915666, -0.18201809701220634]`、`massRatioSum=1.0000000000000002`；手算最大差 模态 `5.684e-14`、SRSS/CQC `5.551e-16`；`V_SRSS=0.823308320289`、`V_CQC=0.824663017666`；顶层 `u_SRSS=0.018274886504`、`u_CQC=0.018266705558`；2 模态 `massRatioSum=0.988956470787`。
  - CQC `ρ`：逐位对称、`ρ_ii=1`、`|ρ|≤1`、正定；`ζ→0` 退化 SRSS 差在容差内。
  - 悬臂梁：`M_tot(dir0)=23/3=7.666666666667`、`M_tot(dir1)=55/7=7.857142857143`；`V(dir0)=2.014556203176`、`V(dir1)=0.662617201028`；集中质量梁 `rz` 返回 `badArgs: no mass in direction`；默认 `numModes=6` 正特征值不足错误正确透传。
- 独立 NumPy/Node 复算：解析 K/M 与 API `systemMatrix()/massMatrix()` 最大差 `0.0`；1–5 DOF 链与悬臂梁独立 `eigh`/插值/CQC 吻合（SDOF ≈1.42e-14、链 2e-14–3e-13、悬臂高特征值 ≈9.14e-12；归一化模态量 1e-18–1e-15；5-DOF 相关矩阵最小特征值 0.786853638593392 > 0）。
- 边界独立脚本：**96 passed / 0 failed**（精确谱点、端点外推、单点谱、`Sa=0`、重复/递减 T、非有限、`null`/`undefined`、未知键、`direction`/`numModes`/`damping`/`combine`、3D ndf=6、只读冷/热 `toJSON()` 逐位一致、`eigen` 不变）。
- `pnpm test` **35 files / 246 tests**；examples **33/33**（`response_spectrum.js` 11/11，独立手算最大差 模态 1.11e-16、SRSS 0、CQC 4.44e-16）；`check:budget` ✓ raw **1,301,234 B** / gzip **447,584 B**（余 raw 271,630 B、gzip 64,416 B ≈12.6%）。
- `rg` site 内部词 0 命中；goldens 23 未改；`eigen.rs` 仅 `assemble_dense` 可见性改 `pub(crate)` 无行为改动；`docs/reviews/` 未触碰。
- 未验证（只读约束）：未重跑 release 构建/web build/E2E/docs:build/plugins/wasm target；未做 OpenSees 对拍（文档未声称）；未穷举 3D 壳/实体/非线性切线/多方向多点激励模型。

## 处理与修订记录（2026-12-21）

**处理：2 Minor 已修订（无代码行为改动）。**

1. **Minor 1（文档状态回填）**：`README.md:3,:147`、`docs/00-开发路径.md:4,:12,:618`、`docs/MILESTONE-M7.md:7,:333`、`docs/specs/M7-06-response-spectrum.md:3`、`docs/02:748` 统一回填提交 `86834be`、审查结论「通过 0 Blocker / 0 Major / 2 Minor → 已修订」，移除 M7-06 相关「父代理验收后提交」占位（历史里程碑条目保留其当时语境）。
2. **Minor 2（`numModes=0` 消息）**：`docs/specs/M7-06-response-spectrum.md:262` 分别注明 Rust 层 `numModes must be >= 1` 与 JS 解析层 `responseSpectrum: numModes must be a positive integer, got 0`（错误码均为 `badArgs`）。
3. **Nit（可选说明）**：spec `:209` 增补「单点谱（仅一点 `(T0,Sa0)`）时任意 `T` 均取该点 `Sa0`（常数外推，已由测试锁定）」。

### 修订后复验（父代理实测，2026-12-21）

- `pnpm docs:build` ✓；`site/` 无 `codex`/`审查`/`M[0-9]-`；代码/测试未改（行为与 `86834be` 相同：Rust 467 passed / vitest 35 files·246 / examples 33/33 / wasm raw 1,301,234 B、gzip 447,584 B / E2E 11）。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-06-2026-12-21.md`；审查修订提交 `efcd363`（`M7-06 审查修订`，紧随 `86834be`）。
