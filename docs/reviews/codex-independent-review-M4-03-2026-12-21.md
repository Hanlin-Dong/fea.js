# M4-03 独立 codex 审查报告（2026-12-21）

- 审查对象：提交 `23cba2c`（M4-03：`ShellMITC4` + `ElasticMembranePlateSection` + `rigidDiaphragm` + Example 7.1（3D 壳）+ 壳剪力墙）
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），**只读约定**（不得改动仓库）
- 元信息：`PRE 23cba2c dirty=0` · `POST 23cba2c dirty=0` · `CODEX_EXIT=0` · tokens used 1,676,629
- prompt / 输出存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M4_03_{prompt.md,out.txt,meta.txt}`
- 审查范围：`docs/specs/M4-03-shell-mitc4-rigid-diaphragm.md`、`docs/00` §3g、`docs/04`；`crates/feajs-elements/src/{shell_section.rs,shell_mitc4.rs,lib.rs}`、`crates/feajs-core/src/{domain.rs,lib.rs}`、`crates/feajs-analysis/src/{diaphragm.rs,static_analysis.rs,transient.rs,lib.rs}`、`crates/feajs-api/src/{session.rs,lib.rs}`、`crates/feajs-wasm/src/{classes.rs,lib.rs}`、`packages/fea.js/scripts/build.mjs`；测试 `crates/feajs-api/tests/l4_shell.rs`、`tests/js/l4_shell{,_wall}.test.ts`；oracle/golden `oracle/cases/L4_shell.py`、`oracle/probes/probe_shell_mitc4.py`、`tests/golden/L4_shell.json`（8 case）；示例与 `docs/guide/*`、`site/*`

## 审查结论（codex 原文）

**基本正确，但有 3 处 major 级问题需修订（高置信）**。壳单元与刚性隔板的核心数值结果与 OpenSees 3.8 golden/探针对齐，279 个 Rust 测试与 25 files / 154 个前端测试全绿；主要风险集中在：**隔板 Newton 收敛判据与提前返回、畸变四边形 MITC4 剪应变变换偏离标准、wasm 句柄校验可被伪造对象绕过**。

### Blocker
- 无。

### Major
- **M1 隔板 Newton 在求解前按力残差提前收敛，导致小荷载直接返回零位移且与文档语义不一致**
  `crates/feajs-analysis/src/static_analysis.rs:686-700`（尤其 `:690-697`）：每轮迭代开始先算投影残差 `‖Tᵀ(P−f_int(u))‖₂`，若 `< tol` 立即 `iterations += 0` 成功返回，不执行 `K Δu = R`。与无隔板 Newton 的 `‖Δu‖₂` 分支及 guide「线性弹性步 2 次迭代」矛盾。
  **最小复现**：2×2 壳墙（底边固定、顶层隔板 `direction=2`、从节点 `fx=1e-12`、`tol=1e-10`）`NewtonRaphson` 实测 `ok=true, iterations=[0], norms=[1e-12], ux_slave=0, R_slave_fx=-1e-12`；无隔板同模型 `iterations=[1], ux_slave=2.3748e-14`；带隔板 `Linear` `ux_slave=1.957e-14`。正常荷载 `fx=1` 带隔板 Newton `iterations=[1]` 而非 `[2]`；`tests/js/l4_shell_wall.test.ts:153-169` 只断言 `ok` 与位移，未断言 `iterations`/`norms`。
- **M2 畸变四边形上的 MITC4 剪应变变换不是标准 Bathe–Dvorkin `J⁻¹`，而是按 OpenSees 黑盒刚度标定的兼容性变体**
  `crates/feajs-elements/src/shell_mitc4.rs:317-338` 未直接用 Gauss 点 `J⁻¹`，而将中心 Jacobian 行方向按 Gauss 点切向模长缩放构造有效 `M`。spec §3.3 已披露，但顶层文档/API 仍易读成「标准 Bathe & Dvorkin MITC4」。
  **独立复现**：distorted `[[0,0,0],[2,0,0],[1.5,1,0],[0.2,0.8,0]]`、E=1000,ν=0.3,h=0.1：`max|M·J−I| = 0.228327`（标准 `J⁻¹` `~1e-16`）；代码 `K22 = 28.269991942203756` vs 标准 `J⁻¹` `26.357661873240506`（**+7.255%**）；与 OpenSees 探针对拍 `1.676e-14` → 不是 golden 回归，而是「标准 MITC4 一致性」vs「OpenSees 兼容性」的设计取舍。
- **M3 wasm 边界对 `Node` / `ElasticMembranePlateSection` 的校验只做属性反射，可被伪造 `__wbg_ptr` 对象绕过**
  `crates/feajs-wasm/src/classes.rs:1591-1613`（`node_tag_from`）只检查 `__wbg_ptr != 0` 与 `mass` 为函数；`:1827-1856`（`shell_section_from_js`）只检查 `__wbg_ptr`、`kind` 与 `E/nu/h` 数值。spec 承诺「真实实例、拒绝鸭子对象」。
  **最小复现**：`{ __wbg_ptr: 1, kind: "ElasticMembranePlateSection", E: 1000, nu: 0.3, h: 0.1 }` 可通过 `new ShellMITC4` 并 `m.addElement`；`[{ __wbg_ptr: 1, mass(){return 0;}, tag: 1 }, …]` 可作为 4 节点；`{ __wbg_ptr: 1, mass(){return 0;}, tag: 2 }` 可作 `rigidDiaphragm` master；Proxy 包装真实实例伪造 `kind/E/nu/h` 亦可通过属性读取路径。

### Minor
- **m1 顺时针凸壳的源码注释与实际行为不一致**：`crates/feajs-api/src/session.rs:807-808` 写「顺时针/凹/退化 → badArgs」，但 `ez = d13 × d24` 自动翻面，顺时针凸四边形实际被接受（spec :297 已说明）。
- **m2 spec/路线图存在过期占位和不存在的 API/测试声明**：`docs/00:317` 仍写 `<待提交>`；spec `:105-106` 列出的 `ShellMitc4::original_stiffness_layers`、`Domain::clear?` 不存在；`:274` 声称 `shell_mitc4::tests` 覆盖「局部坐标旋转等价」但无此测试；`:109,224` 的 `TransientContext` 拒绝路径只经 `Session::run_transient` 触发，缺直接 `TransientContext::new` 单测；`:278` 的「多层隔板」实际是两层互不重叠隔板（`l4_shell.rs:713-725`），链式「从节点同时为下一层主节点」无自动测试。
- **m3 facade 类型声明缺少 `Model.addShellMITC4`**：`packages/fea.js/dist/index.d.ts:6` 只有 `addElement(...| ShellMITC4)`，无 `addShellMITC4`（运行时存在且 guide 推荐等价入口）。

### Nit
- **n1 热路径重复计算几何与 MITC4 B 矩阵**：`ShellMitc4::update` 与 `tangent_stiff` 各调一次 `shell_geometry`（`assemble_tangent_and_resisting` 每单元依次调用 → 重复几何/tying 行/剪切 B）；`project_triplets` 每轮展开；未做基准，暂未观察到回归。
- **n2 facade `addElement` 传入伪造壳规格时抛裸 `Error`**：`m.addElement({kind:"ShellMITC4", nodes, section})` 抛 `Error("expected instance of ShellMITC4")`，非 `FeaError.code="badArgs"`。

## 独立验证（codex 实测）

- PRE/POST 均 `HEAD=23cba2c dirty=0`；`cargo fmt --all -- --check` 0；`cargo clippy --workspace --all-targets -- -D warnings` 0 告警；`cargo test --workspace` **279 passed, 0 failed**。
- `env -u NODE_OPTIONS pnpm test` **25 files / 154 tests passed**；25 个 examples 全部运行成功（Ex 7.1 `run(5): ok=true steps=5`、节点 14 `uy=-1.615351e-2`、节点 5 `ux=-1.162605e-4`、`rz=-1.596382e-4`；剪力墙反力和 `[-1, 0.3, ~0, -0.6, -0.29139073, -0.03368676]`）。
- `oracle/.venv/Scripts/python.exe oracle/probes/probe_shell_mitc4.py` → `probe_shell_mitc4: OK`；`forces=24, stress=0, strain=0`；`Transformation vs Lagrange max|du|=2.00e-13, max|dR|=4.10e-14`；7 几何对称 ≤2.1e-14；`K55=4.2735042735043=G h A/9`；`fea.js systemMatrix()` vs OpenSees 提取 `< 1.7e-14`。
- Golden 独立核对：`L4_shell.json` 8 case 名称与 spec 一致；内存调用 `oracle/cases/L4_shell.py` 对拍 8 case `u/reactions/forces` 最大差 `0.0`；`shell_wall_diaphragm.diaphragms=[{direction:2,master:8,nodes:[7,9]}]`。
- 计数核对：examples 25、goldens 20、tests/js 25；`docs/00` 的 `279 / 25 files·154 / 25 / 20` 属实；`site/` 无 `codex|审查|M4-`；clean-room grep 仅命中 spec 的「不复制、不逐行翻译其源码」免责声明。
- 未验证（只读约束）：未运行 `pnpm build:js`、`oracle/gen.py`、`pnpm docs:build`；未跑性能基准；未跑浏览器端 wasm。

## 处理与修订记录（2026-12-21）

全部 8 项（3 major + 3 minor + 2 nit）已处理；n1 仅记录为后续优化（不改功能）：

1. **M1 隔板 Newton 收敛语义**：`crates/feajs-analysis/src/static_analysis.rs` `run_newton_step_with_diaphragm` 重写为与无隔板同构——每轮先 `K_r Δu_r = Tᵀ(P − f_int)`、`u ← u + T Δu_r`，再判 `‖Δu‖₂ < tol`（`NormDispIncr`）；`max_iter` 循环、失败返回 `Convergence{test:"NormDispIncr"}`；收敛后重装 `f_int` 写反力并提交。新增 Rust 测 `diaphragm_newton_norm_disp_semantics_and_tiny_load`（线性步 `iterations=[2]`、`norms<1e-10`；`fx=1e-12` → `iterations=[1]`、位移非零且与 `Linear` 一致；正常荷载 Newton = Linear）与 JS 测（`tests/js/l4_shell_wall.test.ts` 新 `it`：`iterations=[2]` / `[1]`、极小荷载非零并与 Linear 相对差 <1e-9、`a.iterations()/a.testNorms()` 语义）。spec §3.6/§4/§7、`docs/00`、guide/site 同步。
2. **M2 畸变四边形 MITC4 口径**：spec 头新增「命名口径」、§1 非目标（不提供标准 `J⁻¹` 模式）、§3.3 量化提示（distorted `K22` 28.269991942203756 vs 标准 `J⁻¹` 26.357661873240506，+7.255%，`max|M·J−I|=0.2283`）、§4 表格行、§6 首条；`docs/guide/api-elements.md`、`site/guide/elements.md` 同步「OpenSees 3.8 兼容变体，矩形/平行四边形一致」。新增单测 `shell_mitc4::tests::distorted_quad_uses_opensees_compatible_variant_not_gauss_j_inv` 锁定 K22 与 +7.255% 差（防误改回标准 `J⁻¹` 破坏 golden）。
3. **M3 wasm 句柄校验加固**：`crates/feajs-wasm/src/classes.rs` 新增 `__feajsRegisterClass(name, ctor)`（wasm 导出）与 `CLASS_CTORS`；句柄校验改为 `is_instance_of_registered`（沿原型链 `instanceof` 等价）+ `class_getter_value`（调用注册类原型 getter，规避实例自有属性/普通 Proxy `get` 伪造）；`node_tag_from`、`shell_section_from_js` 改用之。`packages/fea.js/scripts/build.mjs`：node 入口加载即调用 `__registerFacadeClasses()`（登记 `Node` 与 `ElasticMembranePlateSection`），web 入口包装 `init()` 在 await 后登记；`addElement` 对非 `ShellMITC4` 实例先 `instanceof` 抛 `FeaError("badArgs")`（n2）。新增 JS 测（`tests/js/l4_shell_wall.test.ts`）：伪 `__wbg_ptr` 截面/节点被拒 `badArgs`、伪 master/slave 被拒、`addElement({kind:"ShellMITC4"})` → `badArgs`、Proxy 伪造 `E`/`tag` 仍读真值（刚度与真实实例一致）。spec §2/§6 写明限制（JS 层非安全边界；直接 import 底层 `feajs_wasm.js` 不登记则句柄全被拒；未做 `Rc::ptr_eq` 模型归属校验）。
4. **m1**：`session.rs` `add_shell_mitc4` 注释改为「顺时针凸四边形等价翻面接受；仅凹/自交/退化 → `badArgs`」。
5. **m2**：`docs/00` M4-03 条 `提交 23cba2c`（去掉 `<待提交>`）；spec 删除 `original_stiffness_layers`/`clear?` 等不存在 API，删除「局部坐标旋转等价」声明，改用具体测试名；新增 Rust 测 `diaphragm_chain_slave_as_master_matches_single_diaphragm`（`8←7←9` 链 = 单隔板 `8←{7,9}`，全位移 <1e-10、反力 <1e-9；环 `8←7` + `7←8` → `badArgs` 含 `cyclic`）与 `transient_context_new_rejects_diaphragm_directly`（直接 `TransientContext::new(&mut domain)` → `Unimplemented`）；spec 测试清单同步（l4_shell.rs 9→12，shell_mitc4 5→6，wall JS 5→7）。
6. **m3**：`build.mjs` d.ts 增加 `addShellMITC4(el: ShellMITC4): ElementRef;` 并重建 dist。
7. **n1**：未改（`ShellMitc4::update`/`tangent_stiff` 重复几何计算、`project_triplets` 展开）；在 spec §6 明示为后续优化，留待性能切片。
8. **n2**：已随 M3 修复（`addElement` 伪规格 → `FeaError("badArgs")`）。

### 修订后复验

`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **283 passed / 0 failed**（279 + 4 新测）· `pnpm build:js` + `pnpm test` **25 files / 156 tests passed**（dist 已按修订后 wasm 重建）· examples 25/25 · `pnpm docs:build` ✓。计数已同步 `README.md`（283 / 156）、`docs/00` §3g、`docs/specs/M4-03-*.md` §7。
