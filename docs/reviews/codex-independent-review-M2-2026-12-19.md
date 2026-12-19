# Codex 独立审查报告 — M2（2026-12-19）

> 审查者：本机 `codex exec`（codex-cli 0.177.4；`-m auto/deepseek-v4.1-flash`，magpie 网关）；只读审查（`-s danger-full-access` + 提示词禁止改仓库；审前/审后 `git status` 均 clean、HEAD=`629bac3` 不变）。
> 对象：`D:/OpenSeesRust` HEAD `629bac3`（M1 基线 `9160d8e` 之后 M2 全部 11 个提交）。
> 处置与修订见 `docs/MILESTONE-M2.md` §8（修订提交 `81b0f68`）。以下为 codex 最终回答原文（未改动）。

---

## 1. 总结论

**有实质缺陷（置信度：高）**：构建、142 个 Rust 测试、68 个 JS 测试、12 个示例及全部 L2 golden 均通过，非 golden 黑盒抽查也高度一致；但 `Analysis.run` 失败后的状态回滚未覆盖公开单元查询 API，已稳定复现，违反文档承诺。

## 2. 发现清单

**Blocker**

- 未发现。

**Major**

- **失败分析回滚后，`ElementRef` 查询返回零值或陈旧 trial 状态。**
  - 位置：`crates/feajs-elements/src/disp_beam2d.rs:390`、`crates/feajs-elements/src/disp_beam2d.rs:171`、`crates/feajs-elements/src/force_beam2d.rs:607`、`crates/feajs-elements/src/force_beam2d.rs:307`、`crates/feajs-elements/src/beam2d.rs:324`、`crates/feajs-elements/src/beam3d.rs:399`、`crates/feajs-elements/src/zero_length_section.rs:166`、`crates/feajs-materials/src/fiber_section.rs:155`。
  - 问题：`revert_to_last_commit` 对 Disp/Force 梁直接零化查询缓存，对弹性梁为 no-op 或清空缓存，对 `ZeroLengthSection`/`FiberSection` 只恢复纤维材料而未恢复自身 `deformation/force/tangent`；文档 `docs/MILESTONE-M2.md:56`、`docs/00-开发路径.md:225` 承诺失败后状态完整回滚。
  - 证据：`DispBeamColumn2D` 第 1 步成功后 `basicForce≈[0,5940,0]`，第 2 步 Newton 失败后节点位移正确保持上一步，但 `basicForce/basicDeformation/force/sectionForce` 全部变为 0；`ForceBeamColumn2D` 同样复现。`ZeroLengthSection` 第 2 步失败后节点位移保持 `rz=0.0002`，查询却返回失败 trial 的 `basicForce=[225.214,59.1948]`、`basicDeformation=[0.010895,0.0007]`（已提交值为 `[-100,3069.27]`、`[0.00143549,0.0002]`）。
  - 建议：按已提交节点位移与已恢复截面状态重建响应和切线，或保存并恢复最近提交步的查询快照；为 Disp/Force 梁、弹性梁和 `ZeroLengthSection` 增加“失败后查询值等于上一提交步”的回归测试。

**Minor**

- **`ZeroLengthSection` 非法节点句柄不返回约定的 `FeaError("badArgs")`，且 Truss 节点校验不一致。**
  - 位置：`packages/fea.js/scripts/build.mjs:84`、`packages/fea.js/scripts/build.mjs:91`、`crates/feajs-wasm/src/classes.rs:852`。
  - 问题：Disp/Force 分支先检查 `instanceof Node`，而 `ZeroLengthSection` 直接透传；`Truss` 构造器则仅读取任意对象整数 `.tag`。证据：`new ZeroLengthSection({ i:{tag:1}, j, section })` 抛出非 `FeaError` 的底层类型错误（无 `code="badArgs"`）；`new Truss({ i:{tag:1}, ... })` 可被接受。
  - 建议：在 `build.mjs:84` 复用 Node 实例校验；Truss 构造器或 facade 统一要求 `Node` 句柄，并补错误契约测试。

- **`Steel02` 接受 `cR2 = 0`，但公式在初始 `ξ=0` 时产生 `0/0`，首个分析步即 `nonFinite`。**
  - 位置：`crates/feajs-materials/src/steel02.rs:93`、`crates/feajs-materials/src/steel02.rs:203`、`docs/specs/M2-05a-materials-elasticpp-steel02.md:47`。
  - 问题：规范和构造校验允许 `cR2 ≥ 0`，公式 `xi/(cR2+xi)` 在 `cR2=0, xi=0` 时除零。证据：JS 端 `Steel02({Fy:60,E:29000,b:0.01,cR2:0})` 第一步返回 `FeaError("nonFinite", "solve: triplet 0 value = NaN")`；OpenSeesPy 3.8.0 同样 `analyze` 失败（`-3`），所以这是与 oracle 一致的边界缺陷，但仍与“允许 `cR2≥0`”的公开契约冲突。
  - 建议：将校验和文档收紧为 `cR2 > 0`，或在 `cR2+xi == 0` 时显式定义 `R`（如保持 `R0`），并增加边界测试。

- **未知 `analysis` 选项被静默忽略，与 README 承诺不一致。**
  - 位置：`crates/feajs-wasm/src/classes.rs:259`、`crates/feajs-wasm/src/classes.rs:361`、`README.md:60`。
  - 问题：`classes.rs` 只拒绝 `numberer`/`constraints`，其余未知键不检查。证据：`m.analysis("static", { bogus: 1 })` 成功返回 `Analysis`；README 声称“未实现的选项/类型抛 `FeaError("badArgs")`，绝不静默忽略”。
  - 建议：按白名单拒绝未知键并抛 `badArgs`，或明确文档只约束已识别的未实现选项。

- **文档中的测试计数与阶段状态过时。**
  - 位置：`docs/MILESTONE-M2.md:62`、`docs/MILESTONE-M2.md:70`、`README.md:71`、`docs/00-开发路径.md:12`。
  - 问题：M2 报告两处写 API 集成测试文件为 15，实际 `crates/feajs-api/tests` 为 13 个且枚举列表也是 13 个；`README.md:71` 仍写“M2 进行中、Rust 95 / vitest 47 / examples 8”，实际为 M2 完成、142 / 13 文件 68 tests / 12 examples，并与 `README.md:3` 矛盾；路线图仍写“阶段：M1 进行中”。
  - 建议：统一更新为 13 个 API 文件、142/68/12 计数及 M2 完成状态。

**Nit**

- **wasm 错误文案残留 M1 措辞。** `crates/feajs-wasm/src/classes.rs:265`、`crates/feajs-wasm/src/classes.rs:365` 仍写 “M1 supports only…”、“M1 uses plain numbering…”，建议改为当前 M2 或通用表述。
- **clean-room 字面位置约束略超范围。** `rg -i opensees` 命中 92 个文件，除 README/docs/oracle 外还出现在 `crates`（25）、`tests`（23）、`examples`（2）的注释/golden 元数据；未发现 OpenSees 上游源码拷贝或代码文件中的 Regents/OpenSees 版权头。若要求 `opensees` 仅出现在 README/docs/oracle，需清理源码/测试注释或修订规则。
- **格式小问题。** `git diff --check 9160d8e..HEAD` 报告 `docs/adr/0004-wasm-binding.md:99` 文件尾多余空行。

## 3. 实际执行的命令与关键输出摘要

- `git status --short`：空；HEAD 为 `629bac3`；11 个 M2 提交均存在并与文档哈希表一致。
- `cargo fmt --all --check`、`cargo clippy --workspace --all-targets -- -D warnings`：均通过；`cargo test --workspace`：**34 个测试套件，142 passed / 0 failed / 0 ignored**。
- `pnpm build:js`：通过，Node/Web wasm 均产出；`pnpm test`：vitest 5.1.2，**13 files / 68 tests passed**；`node examples/*.js`：**12/12 exit=0**。
- oracle 校验：在独立进程中运行全部 9 个 `oracle/cases/L2_*.py` 并与 `tests/golden/L2_*.json` 比较，**9/9 diffs=0**；实际 `openseespy` 版本为 **3.8.0.0**，与 metadata 的 3.8.0 一致；golden 容差为 `1e-6/1e-9`（线性基准 `1e-10/1e-12`），未发现空断言或硬编码期望。
- 非 golden 数值抽查（JS facade vs OpenSeesPy 黑盒）：`Steel01`、`Steel02`、`ElasticPP`、`Concrete01`、`Concrete02` 自定义参数最大位移误差 ≤`2.8e-17`、最大 `N/T` 误差 ≤`1.9e-8`；斜 2D 梁、含轴弯扭的斜 3D 梁、斜柱 PDelta、带自定义 `RectPatch`+`Steel01`+Lobatto4 的 Disp/Force 梁、偏心 `CircPatch` 的轴向/弯曲零长度截面均匹配，多数误差在 `1e-12` 至 `2e-5` 内。
- clean-room 与测试可信度：M2 前后 diff 涉及的 60 个 `.rs/.ts/.js/.mjs/.py` 文件首行均有 SPDX，缺失 0；未运行 `oracle/gen.py`，未修改任何仓库文件。

## 4. 未能验证 / 存疑的部分

- 全部测试绿，但现有 Rust/JS 测试只断言失败后的节点位移、材料与 `time` 回滚，未覆盖失败后 `ElementRef` 查询，因此漏掉了上述 Major 缺陷。
- `wasm-web` 仅验证了构建成功，未在真实浏览器运行时中执行；测试均走 Node wasm 目标。
- 数值正确性属于针对性抽查（材料、结构、积分与截面路径），不是所有参数空间和全量公式的形式化证明；ForceBeam 极端非线性收敛边界、三维非线性/PDelta 路径仍未被覆盖（对应功能也尚未实现）。
tokens used
1,096,406
## 1. 总结论

**有实质缺陷（置信度：高）**：构建、142 个 Rust 测试、68 个 JS 测试、12 个示例及全部 L2 golden 均通过，非 golden 黑盒抽查也高度一致；但 `Analysis.run` 失败后的状态回滚未覆盖公开单元查询 API，已稳定复现，违反文档承诺。

## 2. 发现清单

**Blocker**

- 未发现。

**Major**

- **失败分析回滚后，`ElementRef` 查询返回零值或陈旧 trial 状态。**
  - 位置：`crates/feajs-elements/src/disp_beam2d.rs:390`、`crates/feajs-elements/src/disp_beam2d.rs:171`、`crates/feajs-elements/src/force_beam2d.rs:607`、`crates/feajs-elements/src/force_beam2d.rs:307`、`crates/feajs-elements/src/beam2d.rs:324`、`crates/feajs-elements/src/beam3d.rs:399`、`crates/feajs-elements/src/zero_length_section.rs:166`、`crates/feajs-materials/src/fiber_section.rs:155`。
  - 问题：`revert_to_last_commit` 对 Disp/Force 梁直接零化查询缓存，对弹性梁为 no-op 或清空缓存，对 `ZeroLengthSection`/`FiberSection` 只恢复纤维材料而未恢复自身 `deformation/force/tangent`；文档 `docs/MILESTONE-M2.md:56`、`docs/00-开发路径.md:225` 承诺失败后状态完整回滚。
  - 证据：`DispBeamColumn2D` 第 1 步成功后 `basicForce≈[0,5940,0]`，第 2 步 Newton 失败后节点位移正确保持上一步，但 `basicForce/basicDeformation/force/sectionForce` 全部变为 0；`ForceBeamColumn2D` 同样复现。`ZeroLengthSection` 第 2 步失败后节点位移保持 `rz=0.0002`，查询却返回失败 trial 的 `basicForce=[225.214,59.1948]`、`basicDeformation=[0.010895,0.0007]`（已提交值为 `[-100,3069.27]`、`[0.00143549,0.0002]`）。
  - 建议：按已提交节点位移与已恢复截面状态重建响应和切线，或保存并恢复最近提交步的查询快照；为 Disp/Force 梁、弹性梁和 `ZeroLengthSection` 增加“失败后查询值等于上一提交步”的回归测试。

**Minor**

- **`ZeroLengthSection` 非法节点句柄不返回约定的 `FeaError("badArgs")`，且 Truss 节点校验不一致。**
  - 位置：`packages/fea.js/scripts/build.mjs:84`、`packages/fea.js/scripts/build.mjs:91`、`crates/feajs-wasm/src/classes.rs:852`。
  - 问题：Disp/Force 分支先检查 `instanceof Node`，而 `ZeroLengthSection` 直接透传；`Truss` 构造器则仅读取任意对象整数 `.tag`。证据：`new ZeroLengthSection({ i:{tag:1}, j, section })` 抛出非 `FeaError` 的底层类型错误（无 `code="badArgs"`）；`new Truss({ i:{tag:1}, ... })` 可被接受。
  - 建议：在 `build.mjs:84` 复用 Node 实例校验；Truss 构造器或 facade 统一要求 `Node` 句柄，并补错误契约测试。

- **`Steel02` 接受 `cR2 = 0`，但公式在初始 `ξ=0` 时产生 `0/0`，首个分析步即 `nonFinite`。**
  - 位置：`crates/feajs-materials/src/steel02.rs:93`、`crates/feajs-materials/src/steel02.rs:203`、`docs/specs/M2-05a-materials-elasticpp-steel02.md:47`。
  - 问题：规范和构造校验允许 `cR2 ≥ 0`，公式 `xi/(cR2+xi)` 在 `cR2=0, xi=0` 时除零。证据：JS 端 `Steel02({Fy:60,E:29000,b:0.01,cR2:0})` 第一步返回 `FeaError("nonFinite", "solve: triplet 0 value = NaN")`；OpenSeesPy 3.8.0 同样 `analyze` 失败（`-3`），所以这是与 oracle 一致的边界缺陷，但仍与“允许 `cR2≥0`”的公开契约冲突。
  - 建议：将校验和文档收紧为 `cR2 > 0`，或在 `cR2+xi == 0` 时显式定义 `R`（如保持 `R0`），并增加边界测试。

- **未知 `analysis` 选项被静默忽略，与 README 承诺不一致。**
  - 位置：`crates/feajs-wasm/src/classes.rs:259`、`crates/feajs-wasm/src/classes.rs:361`、`README.md:60`。
  - 问题：`classes.rs` 只拒绝 `numberer`/`constraints`，其余未知键不检查。证据：`m.analysis("static", { bogus: 1 })` 成功返回 `Analysis`；README 声称“未实现的选项/类型抛 `FeaError("badArgs")`，绝不静默忽略”。
  - 建议：按白名单拒绝未知键并抛 `badArgs`，或明确文档只约束已识别的未实现选项。

- **文档中的测试计数与阶段状态过时。**
  - 位置：`docs/MILESTONE-M2.md:62`、`docs/MILESTONE-M2.md:70`、`README.md:71`、`docs/00-开发路径.md:12`。
  - 问题：M2 报告两处写 API 集成测试文件为 15，实际 `crates/feajs-api/tests` 为 13 个且枚举列表也是 13 个；`README.md:71` 仍写“M2 进行中、Rust 95 / vitest 47 / examples 8”，实际为 M2 完成、142 / 13 文件 68 tests / 12 examples，并与 `README.md:3` 矛盾；路线图仍写“阶段：M1 进行中”。
  - 建议：统一更新为 13 个 API 文件、142/68/12 计数及 M2 完成状态。

**Nit**

- **wasm 错误文案残留 M1 措辞。** `crates/feajs-wasm/src/classes.rs:265`、`crates/feajs-wasm/src/classes.rs:365` 仍写 “M1 supports only…”、“M1 uses plain numbering…”，建议改为当前 M2 或通用表述。
- **clean-room 字面位置约束略超范围。** `rg -i opensees` 命中 92 个文件，除 README/docs/oracle 外还出现在 `crates`（25）、`tests`（23）、`examples`（2）的注释/golden 元数据；未发现 OpenSees 上游源码拷贝或代码文件中的 Regents/OpenSees 版权头。若要求 `opensees` 仅出现在 README/docs/oracle，需清理源码/测试注释或修订规则。
- **格式小问题。** `git diff --check 9160d8e..HEAD` 报告 `docs/adr/0004-wasm-binding.md:99` 文件尾多余空行。

## 3. 实际执行的命令与关键输出摘要

- `git status --short`：空；HEAD 为 `629bac3`；11 个 M2 提交均存在并与文档哈希表一致。
- `cargo fmt --all --check`、`cargo clippy --workspace --all-targets -- -D warnings`：均通过；`cargo test --workspace`：**34 个测试套件，142 passed / 0 failed / 0 ignored**。
- `pnpm build:js`：通过，Node/Web wasm 均产出；`pnpm test`：vitest 5.1.2，**13 files / 68 tests passed**；`node examples/*.js`：**12/12 exit=0**。
- oracle 校验：在独立进程中运行全部 9 个 `oracle/cases/L2_*.py` 并与 `tests/golden/L2_*.json` 比较，**9/9 diffs=0**；实际 `openseespy` 版本为 **3.8.0.0**，与 metadata 的 3.8.0 一致；golden 容差为 `1e-6/1e-9`（线性基准 `1e-10/1e-12`），未发现空断言或硬编码期望。
- 非 golden 数值抽查（JS facade vs OpenSeesPy 黑盒）：`Steel01`、`Steel02`、`ElasticPP`、`Concrete01`、`Concrete02` 自定义参数最大位移误差 ≤`2.8e-17`、最大 `N/T` 误差 ≤`1.9e-8`；斜 2D 梁、含轴弯扭的斜 3D 梁、斜柱 PDelta、带自定义 `RectPatch`+`Steel01`+Lobatto4 的 Disp/Force 梁、偏心 `CircPatch` 的轴向/弯曲零长度截面均匹配，多数误差在 `1e-12` 至 `2e-5` 内。
- clean-room 与测试可信度：M2 前后 diff 涉及的 60 个 `.rs/.ts/.js/.mjs/.py` 文件首行均有 SPDX，缺失 0；未运行 `oracle/gen.py`，未修改任何仓库文件。

## 4. 未能验证 / 存疑的部分

- 全部测试绿，但现有 Rust/JS 测试只断言失败后的节点位移、材料与 `time` 回滚，未覆盖失败后 `ElementRef` 查询，因此漏掉了上述 Major 缺陷。
- `wasm-web` 仅验证了构建成功，未在真实浏览器运行时中执行；测试均走 Node wasm 目标。
- 数值正确性属于针对性抽查（材料、结构、积分与截面路径），不是所有参数空间和全量公式的形式化证明；ForceBeam 极端非线性收敛边界、三维非线性/PDelta 路径仍未被覆盖（对应功能也尚未实现）。
CODEX_EXIT=0
