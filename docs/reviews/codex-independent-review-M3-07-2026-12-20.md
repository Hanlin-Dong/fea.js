# M3-07 独立 codex 审查报告（2026-12-20）

- 审查对象：提交 `724d8e8`（M3-07：单元质量补全 —— `ElasticBeamColumn3D` / `DispBeamColumn2D` / `ForceBeamColumn2D` 的 `rho` + `consistent`）
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），**只读约定**（不得改动仓库）
- 元信息：`PRE 724d8e8 dirty=0` · `POST 724d8e8 dirty=0` · `CODEX_EXIT=0` · tokens used 619,648
- prompt / 输出存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M3_07_prompt.md` / `codex_review_M3_07_out.txt`（`codex_review_M3_07_meta.txt` 记 PRE/POST）
- 审查范围：`docs/specs/M3-07-element-mass-completion.md`、`crates/feajs-core/src/traits.rs`、`crates/feajs-materials/src/fiber_section.rs`、`crates/feajs-elements/src/{mass2d,beam2d,beam3d,disp_beam2d,force_beam2d}.rs`、`crates/feajs-api/src/session.rs`、`crates/feajs-wasm/src/classes.rs`、`packages/fea.js/scripts/build.mjs`、`crates/feajs-api/tests/l3_element_mass_completion.rs`、`tests/js/l3_element_mass_completion.test.ts`、`oracle/cases/L3_element_mass_completion.py`、`tests/golden/L3_element_mass_completion.json`、`examples/element_mass_3d_fiber.js`、`docs/guide/*`、`site/guide/*`、`docs/00` §3f、`docs/MILESTONE-M3.md` §10

## 审查结论（codex 原文）

**1. 结论**

基本正确，有小问题（高置信）。实现、测试与文档总体一致，无 blocker/major；唯一 minor 是 OpenSees `forceBeamColumn -cMass` 被忽略的声明缺少仓内可复现证据。

**2. 问题清单**

- **minor**：`docs/specs/M3-07-element-mass-completion.md:79`、`docs/specs/M3-07-element-mass-completion.md:87` 及 `oracle/cases/L3_element_mass_completion.py:5` 引用开发期 `scratch` 探针，但仓库无该探针文件；`oracle/cases/L3_element_mass_completion.py:148` 只生成 `force_beam2d_lumped`，没有 `-cMass` 反例 golden，本机也未安装 `openseespy`。建议补最小探针输出/反例 golden，或将断言明确标为「未留仓内证据」。该声明只是「不跟随」说明，不影响默认集中质量及实现正确性。

**3. 逐项结论与独立验证**

- **EB3D 正确**：dof `[u,v,w,θx,θy,θz]×2` 索引及轴向、xy/xz 一致块正确；由右手坐标系和 `θy=−dw/dx` 可独立推出 xz 单转角耦合反号；`R` 行向量与刚度共用，`Tᵀ M_l T` 一致（`crates/feajs-elements/src/beam3d.rs:149`、`:481`、`:516`）。克隆和 `has_mass=rho>0` 同步。`Fz` golden、局部解析断言及倾斜梁测试能捕获符号/变换错误（`crates/feajs-api/tests/l3_element_mass_completion.rs:192`、`:375`、`:499`）。
- **纤维梁正确**：`Section2D::area` 默认 `None` 不破坏其他实现（`crates/feajs-core/src/traits.rs:109`）；`FiberSection2D` 返回 `Some(ΣA)`（`crates/feajs-materials/src/fiber_section.rs:159`），构造器逐纤维检查有限且正面积；`rho>0` 再检查面积有限且大于 0，`rho=0` 允许（`crates/feajs-elements/src/disp_beam2d.rs:181`、`crates/feajs-elements/src/force_beam2d.rs:280`）。两元素复用 `mass2d`，局部/全局矩阵与 EB2D 一致，`Clone` 字段完整，几何均来自各自 `geometry(ctx)`。
- **EB2D 回归正确**：旧实现与 `crates/feajs-elements/src/mass2d.rs:23` 的索引、系数、变换、清零及 `rho<=0` 早返等价；`crates/feajs-elements/src/beam2d.rs:410` 改为复用无行为变化。旧测试 6/6 通过。
- **Session/wasm/facade 正确**：新 Session 方法经 `with_mass` 校验；旧方法委托 `rho=0`（`crates/feajs-api/src/session.rs:386`、`:471`、`:522`）。`parse_mass_options` 正确处理 null/undefined/`{}`、未知键、非数、非布尔及 NaN/Inf（`crates/feajs-wasm/src/classes.rs:1415`）。生成包装确认 `mass` 为可选参数并兼容旧 5 参；`build.mjs:85`、`:134`、`:151`、`:304` 的白名单、透传及 d.ts 三处选项齐全。
- **Golden/测试真实**：7 case 定义、`rho_os=rho·A`、10 步及记录宽度 18/9 均自洽，首步均非平凡；Rust 13 项确从 golden 对拍，并有闭式/不变量/克隆/校验，无恒真断言（`crates/feajs-api/tests/l3_element_mass_completion.rs:42`、`:187`、`:220`）。Force 一致质量按统一约定实现，并与 EB2D/Disp 的矩阵及 10 步响应逐项对照。JS 6 项覆盖 golden、校验错误、集中/一致差异和 `rho:0` 等价。
- **文档合规**：规格的公式、错误码及计数 13/4/6、golden 7 与代码一致；旧「未实现」状态已清理并写明 `ZeroLengthSection` 无分布质量；站点无 `codex`/`审查`；三处示例清单、`docs/00` 与 `docs/MILESTONE-M3.md:118` 均登记；M3-02/M3-05 为指向性更新。
- **实际运行**：`l3_element_mass_completion` 13/13、`l3_element_mass` 6/6、`feajs-elements --lib` 43/43；`cargo test --workspace` **217 passed**；`fmt --check`、`clippy -D warnings` 通过；vitest **21 files / 118 tests** 通过；19 个示例全过；`docs:build` 成功；golden 文件 17 个。首尾 HEAD 均为 `724d8e8`，`git status --porcelain` 为空；提交仅含本片相关文件，无 dist/临时文件，源码新增文件 SPDX 头齐全。

**4. 未验证**

未重跑 OpenSees 探针（环境无 `openseespy`、无 `scratch/`），亦未重建 JS dist；JS 全量测试使用现有 dist，并静态检查了生成包装。旧 5 参 wasm 调用未单独跑黑盒用例，但生成代码明确将其作为可选参数。

**5. 最小修订**

仅建议处理上述 minor：在 oracle 增加 `forceBeamColumn -cMass` 对照输出/golden，或弱化文档中的「探针实测」表述；实现无需修改。

## 处理与修订记录（2026-12-20）

- 实现代码正确，**无需修订代码**；仅处理 minor：把「OpenSees `forceBeamColumn -cMass` 被忽略」的证据入库为可复现探针 `oracle/probes/probe_force_beam_cmass.py`（dev-only，SPDX 头；模型与 M3-07 golden 的 `_fiber2d` 相同，`-mass 0.04`，`dispBeamColumn` vs `forceBeamColumn` 各跑 lumped / `-cMass` 并断言）。
- 本机 oracle venv 实跑输出（OpenSees 3.8.0.0，2026-12-20）：
  - `dispBeamColumn    lumped[0] ux=0.001785714285714  -cMass[0] ux=0.001973684210526  max|diff|=1.697e-03  -cMass_ignored=False`
  - `forceBeamColumn   lumped[0] ux=0.001785714285714  -cMass[0] ux=0.001785714285714  max|diff|=0.000e+00  -cMass_ignored=True`
  - `OK: OpenSees 3.8 ignores forceBeamColumn -cMass (dispBeamColumn honors it)`
- 同步更新：`docs/specs/M3-07-element-mass-completion.md` §4 探针表（`-cMass` 行补命令与实测数字、§6 不跟随条目与 §4 说明引用入库探针）、`oracle/cases/L3_element_mass_completion.py` 顶部 Probe 结论说明（指向 `oracle/probes/probe_force_beam_cmass.py` 可复核）；探针文件 docstring 写入预期输出。
- 说明：`force_beam2d_lumped` 仍为 golden 中唯一 Force 用例（fea.js 一致质量与 OpenSees 忽略行为**故意不同**，不能作为对拍 golden）；反例证据由上述探针锁定。
- 复验（修订后）：见 `docs/00-开发路径.md` §3f M3-07 条目与 `docs/MILESTONE-M3.md` §10。
