# M7-03（BoucWen / Concrete04）独立 codex 审查报告（2026-12-21）

- 审查对象：M7-03（`docs/02` §M7 优先级 3 第一批）`BoucWen` 与 `Concrete04` 单轴材料，基线 `66157e2`（`4082a05` → `66157e2`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定（不改仓库；不跑构建/E2E/文档站）。
- 元信息：`PRE HEAD=66157e2 dirty=0` · `POST HEAD=66157e2 dirty=0` · `CODEX_EXIT=0`
- prompt / 输出 / 终段存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_03_{prompt.md,out.txt,meta.txt}`、`M7_03_review_final.md`
- 审查范围：`crates/feajs-materials/src/{boucwen.rs,concrete04.rs,registry.rs,lib.rs}` · `crates/feajs-api/src/model_io.rs` · `crates/feajs-api/tests/{m7_materials.rs,m6_5_save_restore.rs}` · `crates/feajs-wasm/src/{classes.rs,lib.rs}` · `packages/fea.js` facade/d.ts/dist · `oracle/probes/{probe_boucwen.py,probe_concrete04.py}`、`oracle/cases/M7_materials_{boucwen,concrete04}.py`、`tests/golden/M7_materials_{boucwen,concrete04}.json` · `tests/js/m7_materials.test.ts` · `examples/materials_boucwen_concrete04.js` · 文档（`docs/specs/M7-03-materials-boucwen-concrete04.md`、`M6-5-save-restore.md`、`MILESTONE-M7.md`、`docs/00` §3m、README、guide/site 等）。

## 审查结论（codex 原文）

**不通过：0 Blocker / 3 Major / 2 Minor / 2 Nit。** golden、回归、快照和构建预算均通过，但 `Concrete04` 峰前卸载及 `BoucWen` 求根/初始切线存在真实算法偏差，当前「除参数域外与 OpenSees 一致」的结论不成立。`PRE HEAD=66157e2 dirty=0`；`POST HEAD=66157e2 dirty=0`；仓库与 `docs/reviews/` 均未改动。

### Major（3）

- **M1 — `Concrete04` 卸载刚度未按 `Ec0` 截断**（`concrete04.rs:269,282`）。OpenSees 生成卸载线取 `min(σ_min/(ε_min−ε_p), Ec0)`；若被 `Ec0` 截断，还会重算有效 `ε_p = ε_min − σ_min/Ec0`。复现：参数 `(-4,-0.002,-0.02,4000,0.4,0.001,0.5)`、路径 `0→-0.001→-0.0005`，OpenSees `σ=-1.2, Et=4000`，当前 `σ=-1.193730407524, Et=4012.539184953`。24 组随机路径共 1152 点中当前实现 5 组失败，最大应力差 `0.6447`、切线差 `1144.0`；仅补上 `Ec0` 截断的独立参考模型与 OpenSees 全 1152 点差均为 0。建议更新受压包络/历史时即计算并封顶 `E_un`、同步有效 `eps_p`，补峰前早期卸载测试。
- **M2 — `BoucWen` Newton 起点与未收敛处理未对齐 OpenSees，合法输入可静默返回错误分支**（`boucwen.rs:210,212,222`）。OpenSees 3.8 每步 trial Newton 固定从 `z=0.01` 起算；当前从 committed `z` 起算 → 多根/强非线性选择不同根或不收敛。无告警复现：参数 `(alpha=0, ko=1000, n=10, gamma=1, beta=0.5, Ao=2, δ*=0)`、路径 `0→0.5→-0.5→0.25`，`ε=-0.5` 时 OpenSees `σ=-850.853987, Et=377.670912`，当前 `σ=1641.756072, Et=159.928561`；整条路径最大差 `Δσ=2.493e3`、`ΔEt=1.699e3`。极端 `n=0.5, ε=1000`：OpenSees 告警并返回 `σ=938693.108`；当前 `Ok` 静默给约 `1e-4`；90 组扫描 56 组 `>1e-8` 差。建议按 OpenSees 固定初值复现或明确记录；检测 `|Δz|`、`f_z≈0`、非有限结果，返回 `convergence/nonFinite` 并回滚 trial。
- **M3 — `BoucWen::initial_tangent()` 在 `Ao≠1` 时公式错误**（`boucwen.rs:137,266`）。OpenSees `getInitialTangent = α·ko + (1−α)·ko·Ao`：实测 `alpha=0, ko=1000, Ao=0.01`，`setStrain` 前返回 `10`；当前 `initial_tangent()` 与初始 `tangent()` 均为 `1000`。`setStrain(0)` 后 OpenSees 因 `z=0` 返回 `ko`（探针「fresh tangent=ko」来源，`probe_boucwen.py:129` 仅测 `Ao=1`）。建议修正构造初值、`initial_tangent()`、`revert_to_start()`，补 `Ao≠1` 测试，同步 spec `:87,:251` 与 guide。

### Minor（2）

- **m1 — 审查状态和「唯一差异」表述过时/不准确**：spec `:289-290`、MILESTONE-M7 `:3`、`docs/00:4`、`README.md:124` 仍写工作树待提交（实际 `66157e2`），「唯一行为差异」与发现冲突；需回填提交/审查结论，并如实列出 `Ec0` 卸载截断、Newton 初值/失败策略、初始切线、`DBL_EPSILON` 等边界差异。
- **m2 — 自检覆盖未能暴露上述三类问题**：Concrete04 golden 只在峰后卸载、未覆盖 `E_un>Ec0`；BoucWen 单测只断言 `Ao=1` 初始切线；`n>1` 大步长反向/多根无测试；建议补峰前卸载、`Ao≠1`、`n>1` 大增量反转、失败迭代与非有限中间值回归。

### Nit（2）

- **n1 — 单测计数矛盾**：spec `:272` 写 BoucWen 7，同文件 `:300` 写 BoucWen 6；源码实际 6 个 `#[test]`。
- **n2 — Concrete04 零增量判据使用精确相等**（`concrete04.rs:234`）：OpenSees 对 `|Δε|<DBL_EPSILON` 直接保持状态；当前仅 `strain == committed`；影响极小但应说明或改同阈值。

## 独立验证（codex 实测）

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **410 passed / 0 failed / 2 ignored**；`cargo test -p feajs-api --test m7_materials -- --nocapture` **6 passed**；golden BoucWen `max|Δσ|=1.421e-14 / max|ΔEt|=3.411e-13`（94 点），Concrete04 `4.441e-16 / 4.547e-13`（117 点），JSON/二进制快照续算 `0.000e0`。
- `pnpm test` **32 files / 213 tests passed**；examples **30/30**；`check:budget` ✓ raw **1,378,729 B** / gzip-9 **479,178 B**（预算 1,572,864 / 512,000）。
- 两个 probe 实跑 OK，golden 复现 max diff 0；`rate=0/1/1000` 逐位一致；Rust 独立 OpenSees 对拍 13 组/673 点 `max|Δσ|=5.684e-14`、`max|ΔEt|=9.095e-13`（但未包含上述三类场景）。
- 快照/路由：`m7_materials.rs=6`、`m6_5_save_restore.rs=24`，8 种内置单轴材料覆盖；新增材料未知字段、非有限字段、类型错误均 `badArgs/nonFinite`。
- 仓库：golden JSON **23**（仅新增 2、旧 21 未改）、examples 30、`site` 内部词 grep 0；新文件均已入库；`docs/reviews/` 未改；未见 OpenSees 源码复制。
- 未验证（只读）：未重跑 release 构建、`apps/web` build/E2E、`docs:build`；未穷举长历史/畸形状态；未作源码来源确定性鉴定。

## 处理与修订记录（2026-12-21）

**处理：3 Major + 2 Minor + 2 Nit 全部修订。**

1. **M1（Concrete04 `Ec0` 截断）**：卸载线刚度取 `E_un = min(σ_min/(ε_min−ε_p), Ec0)`；若被 `Ec0` 截断则同步重算有效 `ε_p = ε_min − σ_min/Ec0`；独立 OpenSees 扫描（24 组/1152 点）复验 ≤1e-13 级；新增峰前早期卸载 golden case 与 Rust/JS 回归（不改既有 case 数值）。
2. **M2（BoucWen Newton）**：每步 trial Newton 固定从 `z=0.01` 起算（对齐 OpenSees，`n=10` 多根路径与 OpenSees 数值一致）；迭代后检查残差/有限性/`f_z≈0`，未收敛或非有限 → 回滚 trial 到 committed 等价状态并返回明确 `FeaError`（含材料/应变/迭代上下文；后续调用可继续）；极端 `n=0.5, ε=1000` 返回错误而非静默小值；文档如实记录「OpenSees 告警返回最后迭代值 vs fea.js 报错回滚」差异；新增多根/大步长反向/失败回滚回归与 golden/单测。
3. **M3（BoucWen `Ao` 初始切线）**：`initial_tangent()`、构造初状态、`revert_to_start()` 使用 `α·ko + (1−α)·ko·Ao`；`set_strain(0)` 处 `z=0` 切线=ko 语义保留；探针新增 `Ao≠1` 检查（`alpha=0, ko=1000, Ao=0.01` → initial 10）；Rust/JS 测试覆盖 `Ao=2/0.01` 的 initial/初始 tangent/`setStrain(0)`/`revert_to_start`/commit；同步 spec/guide。
4. **m1**：文档状态回填 `66157e2` + 审查结论（不通过 0 Blocker/3 Major/2 Minor/2 Nit → 修订）+ 修订记录，并如实列出与 OpenSees 的差异（含 `Ec0` 截断已修、Newton 初值已对齐、极端不收敛差异、`DBL_EPSILON` 边界）。
5. **m2**：新增峰前卸载、`Ao≠1`、`n>1` 大增量反转/多根、失败迭代/非有限中间值回归测试与 golden case。
6. **n1/n2**：统一 spec 单测计数；Concrete04 零增量判据改为 `|Δε| < f64::EPSILON`（对齐 OpenSees `DBL_EPSILON`）并文档说明。

### 修订后复验（父代理实测，2026-12-21）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **416 passed / 0 failed / 2 ignored** · `pnpm test` **32 files / 215 tests** · examples **30/30** · `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,380,581 B** / gzip-9 **479,837 B**（预算 1,572,864 / 512,000 B）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**（2.5 min）。
- 探针实跑：`probe_boucwen.py`（`Ao=2` initial tangent=1700、`setStrain(0)=1000`；`n=10` 多根 `σ=-850.853987, Et=377.670912`；极端 `n=0.5, ε=1000` OpenSees 告警返回最后值 vs fea.js `convergence` 错误+回滚）与 `probe_concrete04.py`（峰前卸载 `Ec0` 截断：`-0.001 → σ=-3.2, Et=1920`；`-0.0005 → σ=-1.2, Et=4000`；零增量保持状态）均 OK。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-03-2026-12-21.md`；审查修订提交 `fb32cea`（`M7-03 审查修订`，紧随 `66157e2`）。
