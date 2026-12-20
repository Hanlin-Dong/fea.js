# M4-01 独立 codex 审查报告（2026-12-20）

- 审查对象：提交 `835debb`（M4-01：`NDMaterial` + `ElasticIsotropic` + 2D 连续体 `FourNodeQuad` / `Tri31` + `eleLoad` + `stress()/strain()` + Example 6.1 对拍）
  - 注：父代理先提交 `ee6c899` 后把 8 个 `site/` 文档 amend 进同一提交，hash 变为 `835debb`；审查 prompt 里写的基线 `ee6c899` 已不存在（对象代码相同，仅多 `site/` 文档）。审查员实际审查 HEAD `835debb`（PRE/POST 均 `835debb dirty=0`），已在结论中说明。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），**只读约定**（不得改动仓库）
- 元信息：`PRE 835debb dirty=0` · `POST 835debb dirty=0` · `CODEX_EXIT=0` · tokens used 274,198
- prompt / 输出存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M4_01_prompt.md` / `codex_review_M4_01_out.txt`（`codex_review_M4_01_meta.txt` 记 PRE/POST）
- 审查范围：`docs/specs/M4-01-ndmaterial-2d-continuum.md`、`docs/00` §3g、`crates/feajs-core/src/{traits.rs,lib.rs}`、`crates/feajs-materials/src/{elastic_isotropic.rs,lib.rs}`、`crates/feajs-elements/src/{four_node_quad.rs,tri31.rs,lib.rs}`、`crates/feajs-api/src/{session.rs,lib.rs}`、`crates/feajs-wasm/src/{classes.rs,lib.rs}`、`packages/fea.js/scripts/build.mjs`、`crates/feajs-api/tests/l4_continuum_2d.rs`、`tests/js/l4_continuum_2d.test.ts`、`oracle/cases/L4_continuum_2d.py`、`oracle/probes/probe_quad_tri_semantics.py`、`tests/golden/L4_continuum_2d.json`、`examples/example6_1_solid_beam.js`、`examples/continuum_eleload.js`、`docs/guide/*`、`site/*`、`README.md`

## 审查结论（codex 原文）

**1. 结论**

首/末记录均为 `HEAD=835debb23228…`、`git status --porcelain` 为空。但指定提交应为 `ee6c899`。二者代码相同，当前 HEAD 仅多 8 个 `site/guide/*.md`；本报告实际审查对象为 `835debb`，若要审对象必须是 `ee6c899`，需要重跑。总体结论：**基本正确，有小问题（高置信）**，核心公式、数值结果和 EleLoad 路径均正确。

**2. 问题清单**

- `major`：`crates/feajs-elements/src/four_node_quad.rs:64` 仅检查 4 个 Gauss 点，存在盲区，会错误接受凹四边形。例如 `[(0,0),(2,0),(1.5,0.1),(0,1)]` 的 GP `detJ` 均为正，但节点 3 处为 `−0.075`；已实测 `addElement` 成功，违反 `docs/specs/M4-01-ndmaterial-2d-continuum.md:260`“凹四边形 → badArgs”。建议同时检查 4 个角点（双线性 `detJ` 极值在角点），并补测试。
- `minor`：`crates/feajs-wasm/src/classes.rs:1591` 仅按 `kind`、`E`、`nu` 读取材料；手工对象 `{kind:"ElasticIsotropic",E:1000,nu:.3}` 可直接通过 FourNodeQuad/Tri31 构造，未像 Node/ElementRef 句柄那样校验实例。建议校验真实句柄，或明确文档为 duck typing。
- `minor`：spec `docs/specs/M4-01-ndmaterial-2d-continuum.md:205` 称 `quad_edge_load(_wrap)` 对拍 `forces`，但 `oracle/cases/L4_continuum_2d.py:148` 未设 `include_forces`，golden 也没有 `forces`，需要改文档。
- `nit`：未实现 `el.load(opts)` 语法糖，但 `docs/specs/M4-01-ndmaterial-2d-continuum.md:30` 的非目标未声明；建议列入非目标或待办。
- `nit`：`surfaceLoad` 的 OpenSees golden 侧由同一解析式 `oracle/cases/L4_continuum_2d.py:273` 转成节点荷载，因此只是同一公式的回归验证，不是独立 Oracle；好在 patch test 提供了独立验证。

**3. 独立验证**

- NDMaterial/ElasticIsotropic：平面应力/应变、3D 6×6 矩阵、工程剪应变、输入校验、commit/revert/start、`clone_for_form` 三种形式均正确（`crates/feajs-materials/src/elastic_isotropic.rs:28,96,144,176`）。
- Quad/Tri：形函数、Jacobian、B、2×2 Gauss、`K/f_int`、体/边等效荷载、GP 顺序、12/3 元查询、缓存回滚及深拷贝均核对正确（`four_node_quad.rs:31,58,225,282,346`；`tri31.rs:31,183,234,290`）。
- EleLoad：调用时固定等价节点荷载并加入 `PlainPattern.loads`；模式的缩放、冻结、`setTime`、速率、Clone、失败不写入、非有限值/越界/不支持错误码及 `load_p_into` 逐位测试均成立（`crates/feajs-api/src/session.rs:820`）。
- wasm/facade/d.ts：属性、错误码、`addElement` 分派及公开声明基本一致（`classes.rs:1676,1728,2156,2708`；`build.mjs:107,199,438`）。
- 实体运行：`cargo test --workspace` **244 passed**；`cargo fmt --check`、`clippy -D warnings` 通过；Vitest **22 files/126 tests** 通过；两个示例运行正常。9 个 golden 由 OpenSees 重算差异为 **0**，fea.js 最大绝对误差 **1.64e−14**（最差误差仅占阈值的 **1.6%**）。探针复现 `1.084e−19 / 1.735e−18 / 4.134e−17`。
- 计数与问题：README 的 244、21 examples、18 goldens、126 tests 均吻合；`site/` 无 `codex`、审查或内部 M 编号。

**4. 未验证**

只读约束下未重新执行 `wasm-pack`/JS 构建；126 项 JS 测试使用仓库现有的 ignored `dist/`（时间晚于 `build.mjs`），未做浏览器端验证。指定提交 `ee6c899` 的 site 文档不在原提交树中。

**5. 最小修订**

1. 给 Quad 增加四角点 `detJ>0` 校验及凹四边形测试。
2. 决定材料只接受真实句柄后补校验，或修订文档说明单向校验。
3. 修正 spec 中不存在的 `forces` 对拍照，并补充 `el.load` 非目标。
4. 确认验收对象应为 `ee6c899` 还是当前含 site 文档的 `835debb`。

末次记录：`HEAD=835debb23228…`，工作树空。

## 处理与修订记录（2026-12-20）

审查对象确认：`835debb`（`ee6c899` 是 amend 前的同一提交，代码完全相同的树 + `site/` 文档；无需重跑——报告已明确「二者代码相同」）。5 项发现全部处理：

1. **Quad 凹四边形盲区**（major）：`four_node_quad.rs::quad_geometry` 在 4 个 Gauss 点之后补查 **4 个角点**（`(ξ,η) = (±1,±1)`）的 `detJ > 0`（双线性映射的 `detJ` 为双线性函数，极值在角点）；错误消息 `FourNodeQuad {tag}: non-positive Jacobian at corner k (concave/degenerate node order)`；更新 `check_quad_geometry` 文档。新增单测 `concave_quad_is_rejected_at_corner_jacobian`：`[(0,0),(2,0),(1.5,0.1),(0,1)]` 被 `check_quad_geometry` 与 `update()` 拒绝（`badArgs`，消息含 `corner`），正常凸四边形仍通过。
2. **材料句柄校验**（minor）：`crates/feajs-wasm/src/classes.rs` 的 `NDMaterialSpec::from_js` 增加真实 wasm 实例校验（`Reflect::get(v, "__wbg_ptr")` 非 0）——手写鸭子对象 `{ kind: "ElasticIsotropic", E, nu }` → `badArgs`（错误信息提示 `new ElasticIsotropic({ E, nu })`）；JS 测试补两条断言（FourNodeQuad / Tri31 各一）。
3. **spec 对拍字段**（minor）：§4 表格 `quad_edge_load` 改为 `u · reactions · stress · strain`（不含 `forces`，见 §6 #2），`quad_edge_load_wrap` 同上，`quad_nodal_distorted` 明确列出 `forces（8）`（对应 `include_forces: True`）。
4. **`el.load(opts)` 非目标**（nit）：§1 非目标补「不做 `el.load(opts)` 语法糖（仅提供 `pattern.eleLoad(elRef, opts)`；糖留待后续）」。
5. **`surfaceLoad` golden 独立性**（nit）：§7 新增「`surfaceLoad` golden 的独立性（诚实）」条目——说明 `oracle/cases/L4_continuum_2d.py` 两个 edge case 用同一解析等效节点力式转成节点荷载，只算公式回归、不是独立 oracle；独立验证来自单元级常应变补丁 ≤1e-12、总力/总矩守恒断言、`edge 4` 环绕与畸变边 case。

修订后复验：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **245 passed / 0 failed**（244 + 1 新测）· `pnpm build:js` + `pnpm test` **22 files / 126 tests**（断言增加，用例数不变；dist 已按修订后 wasm 重建）· examples 21/21 未受影响的改动不涉及示例 · golden 18 未改。计数已同步 `README.md`（245）、`docs/00` §3g、`docs/specs/M4-01-*.md`。
