# M7-14（`CorotationalBeam2D` 共旋弹性梁）独立 codex 审查报告（2026-12-22）

- 审查对象：M7-14（`docs/02` §M7 优先级 11 第二批），基线 `5a84f40`（`a003abd` → `5a84f40`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=5a84f40 dirty=0` · `POST HEAD=5a84f40 dirty=0` · `CODEX_EXIT=0`
- 存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_14_{prompt.md,out.txt,meta.txt}`、`M7_14_review_final.md`
- 范围：`crates/feajs-elements/src/corot_beam2d.rs` · `crates/feajs-api/src/{session.rs,model_io.rs,lib.rs}` · `crates/feajs-wasm/src/{classes.rs,js_element.rs,lib.rs}` · `packages/fea.js` facade/d.ts/dist（release，raw 1,416,597 B / Node zlib gzip-9 485,821 B）· `crates/feajs-api/tests/m7_corot_beam2d.rs` · `tests/js/m7_corot_beam2d.test.ts` · `examples/corotational_beam.js` · `oracle/{probes/probe_corot_beam2d.py,cases/M7_corot_beam2d.py}` · `tests/golden/M7_corot_beam2d.json` · `docs/specs/{M7-14-corot-beam2d.md,M6-5-save-restore.md}` 等。

## 审查结论（codex 原文）

不通过（0 Blocker / 1 Major / 4 Minor / 3 Nit）：核心共旋公式、一致切线、OpenSees 对拍、快照与 JS 集成整体正确，但弦角 `atan2` 差未归一化，初始弦靠近 ±π 时刚体小转动会产生 2π 伪变形及约 `1.13e6` 伪内力，须修复并补测。`PRE HEAD=5a84f40 dirty=0`；`POST HEAD=5a84f40 dirty=0`。

### Major（1）

- **相对弦角 `atan2` 差未归一化**（`corot_beam2d.rs:237`）：`let phi = dy.atan2(dx) - dy0.atan2(dx0);` 直接相减主值。复现：初始弦角 179° + 精刚体运动 `θ1=θ2=0.5 rad`（并按刚体转动更新节点位移）理论 `v=0`，实测 `max|basicDeformation|=6.283185`、`max|force|≈1.131e6`；同一工况 OpenSeesPy 3.8.0 `basicDeformation≈0`。水平梁 180.1°/270°、斜梁 181° 等相对弦角跨半周工况 fea.js 与 OpenSees 均 2π 跳变（主值法固有限制），但「初始角 179° + 0.5 rad」属小转动，OpenSees 已归一化而 fea.js 失败，属实现分支缺陷；现有测试与 `probe_corot_beam2d.py:55` 未覆盖。

### Minor（4）

1. **文档 B 矩阵符号错误**（spec `:57,:58`、`MILESTONE-M7.md:14`、`guide/api-elements.md:549`）：θ̃ 两行写成 `[s/Ln, -c/Ln, 1, -s/Ln, c/Ln, 0]` 等；正确应为 `[-s/Ln, c/Ln, 1, s/Ln, -c/Ln, 0]` 与 `[-s/Ln, c/Ln, 0, s/Ln, -c/Ln, 1]`（实现 `:283` 符号正确，独立解析切线与 FD 一致）。
2. **Rust 测试数不一致**：`README.md:3,71`、`docs/00:4,751`、`docs/02:748` 仍写 621，实际 **624**（605 + `m7_corot_beam2d.rs` 16 + `corot_beam2d.rs` 单元 3）；`docs/00:738` 已写 624。
3. **`rho:null` / `consistent:null` 契约**：`get_prop` 将 `null` 视同缺省 → 被静默接受为默认值；若允许应在 API 文档与测试中明确，否则显式拒绝。
4. **跨模型节点句柄**：`node_tag_from` 只校验已注册 `Node` 且 tag 为整数，不校验归属；同 tag 被接受来自既有 helper（非 M7-14 引入）；若合同要求严格拒绝应在模型归属层补充校验。

### Nit（3）

- spec `:130` 示例注释引用不存在的 `addBeam2d`/`addBeam2dWith`；实际是 `m.addCorotBeam2d(...)` 与 wasm `addCorotBeam2D(...)`。
- spec `:3`、`MILESTONE-M7.md:614` 仍写「提交占位「父代理验收后提交」」；`docs/00:738,751` 未回填 `5a84f40`。
- `docs/04:106` 宣称 `ElementRef.typeName()`，但 d.ts（`:563`）与实现均无 type/kind/typeName getter（既有文档-实现差异）。

### 独立验证数字

- 门禁全过：`cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **624 passed / 0 failed / 2 ignored**；`pnpm test` **43 files / 351 tests**；`node examples/*.js` **41/41**（`corotational_beam.js` 31/31 checks）。
- 新 Rust 测试：`m7_corot_beam2d.rs` 16 项（golden、mass/eigen、小变形、刚体、切线 FD、7 静力算法 + DC/ArcLength/MinUnbal、Newton/加卸载、5 时程、modalDamping/responseSpectrum、recorder、查询、校验、JSON/binary 快照、P-Δ）；`corot_beam2d.rs` 单元 3 项；`cargo test -p feajs-api --test m7_corot_beam2d -- --nocapture` **16 passed**。
- 集成测试关键输出：OpenSees golden 7 协议/65 步 `max|diff|=8.527e-11`；刚体 `max|force|=1.998e-11`；小变形 vs 线性梁 `max rel diff=1.946e-14`；Newton 8 步迭代 `[5×8]`、末残差 `2.993e-11`；加载→卸载残余 `5.375e-15`；P-Δ/Linear/Corotational 在 H=5/20/40 为 `0.555556/0.833333/0.831209`、`2.222222/3.333333/3.322273`、`4.444444/6.666667/6.628240`（共旋相对线性 +0.25%/+0.33%/+0.58%）；`eigen` 集中质量 `[1.8, 600.0]`、一致质量 `[3.744057646126132, 363.4559423538749]`。
- 时程：五积分器 max error Newmark `1.298e-3`、HHT `1.629e-3`、TRBDF2 `2.596e-3`、GA `1.298e-3`、Explicit `2.631e-4`；小振幅 Newmark vs 线性 `1.274e-8`。
- 独立公式/切线：60 组随机大变形实现 vs 独立公式 max diff `4.657e-10`；解析切线相对误差 `3.872e-15`、对称性 `4.302e-16`；中心差分最坏 `2.559e-6`（极端条件数；仓库固定两状态 FD `1.768e-9`）；加载路径差 `7.105e-15`；Newton 不收敛回滚 JSON 一致。
- 轴向/链：`Ln/L0=2` → `bd=[100,0,0]`、`bf=[300000,0,0]`；`Ln/L0=0.5` → `bd=[-50,0,0]`、`bf=[-150000,0,0]`；2/3/4 单元链、端力与 90°/180° 端弯矩 12 协议 vs OpenSees：位移最大差 `2.842e-14`、内力/基本力 `3.729e-10`。
- 质量/快照：小变形 `consistent=false`（nnz 4）/`true`（nnz 20）质量与 `ElasticBeamColumn2D` 逐位一致（`maxAbsDiff=0`）；49/49 JSON 畸形变异 `badArgs`；大变形中途快照续算 JSON/binary 逐字节一致；旧快照兼容。
- OpenSees 探针：`ALL OK`；OpenSeesPy 3.8.0；10% 伸长 `N=30000.0`；独立公式 vs OpenSees `4.263e-11`；大变形 `u_tip/L=0.3971`；90° 端弯矩 `θ=1.570796327`；卸载残余 `5.129e-15`；golden 复现 `0.000e+00`；协议显式 `BandGeneral` + `Newton` + `NormDispIncr 1e-13`，其他版本存在漂移风险。
- 体积：`check:budget` ✓ raw 1,416,597 B / Node zlib gzip-9 485,821 B（余量 26,179 B ≈5.1%，已在 spec/`docs/00` 记录）；site 内部词 0；golden 25（既有 24 未改）；无依赖新增。
- 未验证（只读约束）：未重建 dist、未跑 E2E/docs:build/plugins/wasm32；OpenSees 仅 3.8.0；未做 270° 多圈卷曲支持矩阵；clean-room 仅依赖/引用核查。

## 处理与修订记录（2026-12-22）

**处理：1 Major + 4 Minor + 3 Nit 全部修订。**

1. **Major（弦角归一化）**：`phi` 改为相对弦角主值归一化（`atan2(sin d, cos d)` 等价 wrap 到 (−π, π]）；注释/文档写明「相对弦转角 ≥π 的跨半周卷曲不在支持范围（与 OpenSees 主值法一致）」；补初始弦 179°/181°/−179° 等靠近 ±π 的刚体回归（内力/基本变形 ≈0）与该工况加载回归；同步 `probe_corot_beam2d.py` 独立公式与 spec 公式；OpenSees golden 既有协议数值不变。
2. **Minor 1**：修正 spec `:57,:58`、`MILESTONE-M7.md:14`、`guide/api-elements.md:549` 的 B 矩阵 θ̃ 行符号。
3. **Minor 2**：全仓 Rust 测试数统一为实际值（重跑 `cargo test --workspace` 后回填；`docs/00:738` 同步）。
4. **Minor 3**：明确 `rho:null`/`consistent:null` 视同缺省（沿用 `get_prop` 风格），spec/guide 写明并补 JS 测试（`null` 与缺省一致；非法类型/负值仍 `badArgs`）。
5. **Minor 4**：spec 校验/限制处明确「Node 句柄按 tag 解析（跨模型同 tag 接受，既有 M4-03 约定）」。
6. **Nit 1**：spec 示例 API 名改为真实 `addCorotBeam2d` / `addCorotBeam2D`。
7. **Nit 2**：回填 `5a84f40` + 审查结论（全仓占位清零）。
8. **Nit 3**：`docs/04-feajs-JS-API设计.md:106` 去掉不存在的 `ElementRef.typeName()` 描述，改为实际响应查询 API。

### 修订后复验（父代理实测，2026-12-22）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **626 passed / 0 failed / 2 ignored**（624 + 2 项弦角归一化回归）· `pnpm test` **43 files / 352 tests** · examples **41/41** · `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,416,601 B** / Node zlib gzip-9 **485,836 B**（预算 1,572,864 / 512,000 B；gzip 余量 26,164 B ≈5.1%）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-14-2026-12-22.md`；审查修订提交 ``（`M7-14 审查修订`，紧随 `5a84f40`）。
