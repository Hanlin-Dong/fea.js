# 独立 codex 审查 · M3-03（2026-12-19）

> 审查者：本机 Codex CLI（`codex exec`，`-m auto/deepseek-v4.1-flash`，只读；独立于开发过程）
> 审查范围：基线 `ff58eb8` → HEAD `6eadca4`（M3-03 地震动激励 / Path·Trig / loadConst / setTime）
> 原文如下（未删改）；文末「修订」节为开发方处理记录。

---

## 总结论

**基本正确，有小问题（高置信）**。未发现 blocker 或 major；核心公式、`UniformExcitation` 数值路径、冻结/时间语义与契约主体均正确。存在 3 个 minor 和若干 nit，主要是与 OpenSees 的边界组合差异及一处文档未同步。

## 发现清单

**Blocker**
- 未发现。

**Major**
- 未发现。

**Minor**
- `crates/feajs-api/src/session.rs:413`：`frozen_load_time` 是全局状态，`loadConst` 之后新增的 Plain/UniformExcitation pattern 也会被一起冻结。实测 OpenSees 只冻结调用时已存在的 pattern：`t=0.5` 时冻结，再新建 Linear pattern，下一步 fea.js 位移为 `0.005 → 0.01 → 0.01`，OpenSees 为 `0.005 → 0.01 → 0.015`。建议按 pattern 跟踪冻结状态，或在 spec/docs 明确声明“后续新增模式也冻结”的扩展语义。
- `crates/feajs-api/src/session.rs:700`、`crates/feajs-analysis/src/static_analysis.rs:591`：位移控制与冻结/激励的组合存在未记录的 OpenSees 差异。冻结后 `dP/dt=0` 使增广系统最后一列为零，fea.js 返回 `singular`；OpenSees 3.8 的 `DisplacementControl` 在 `loadConst` 后仍继续推进载荷/反力（2-DOF 悬臂梁实测 `uy .01→.02`、`r1y -.03→-.06`，返回 `rc=0`）。另外 OpenSees 对仅含 `UniformExcitation` 的位移控制直接报 `zero reference load`，fea.js 则按 `dP/dt` 求解并与解析解一致。建议在 spec §7 记录这些边界，或为 DC 定义明确的冻结/激励语义。
- `docs/guide/api-model.md:22`：`plainPattern(series?)` 仍只写 `LinearSeries` / `ConstantSeries`，漏掉本切片新增的 `Path` / `Trig`，与 spec §1、`docs/guide/api-analysis.md`、`site/guide/model.md` 及实现不一致。请同步该行。

**Nit**
- `crates/feajs-wasm/src/convert.rs:20`、`crates/feajs-wasm/src/classes.rs:2429`、`crates/feajs-wasm/src/classes.rs:2481`、`crates/feajs-wasm/src/classes.rs:562`：可选属性的 `null` 被当作缺省；例如 `new Path({dt:.5, values:[1], useLast:null})`、`new Trig({..., factor:null})`、`loadConst({time:null})` 均成功。spec 明写“`useLast` 非布尔 → `badArgs`”；若严格按契约应拒绝 `null`。`loadConst([])` 也会因 `check_opts_keys` 使用 `is_object()` 而通过。考虑到仓库既有约定把 `null/undefined` 视为缺省，影响较低。
- `crates/feajs-api/src/session.rs:400`、`crates/feajs-api/src/session.rs:449`、`crates/feajs-wasm/src/classes.rs:531`：方向校验只检查 `direction < ndm`，未检查 `< ndf`。例如 `Model({ ndm: 3, ndf: 2 })` 接受 `direction: 3`，但 `g % ndf == 3` 永远不会命中，激励静默为零。现有桁架/梁元素本身会拒绝 `ndf < ndm`，因此影响有限；仍建议要求 `dir < ndf`。
- `crates/feajs-api/tests/l3_excitation.rs:91`、`tests/js/l3_excitation.test.ts:67`：仓库回归没有固化多激励叠加、Rayleigh + 激励、`NewtonRaphson`/`ModifiedNewton`、`DisplacementControl` + 激励/`loadConst` 等组合；本轮外部探针已覆盖，建议后续补测。

## 实际运行的命令与关键输出

- `git rev-parse HEAD` → `6eadca4b0df2d3e304743a4cb91c40d8b8ac85b1`；`git status` 全程干净，未修改仓库文件。
- `cargo fmt --all --check` → 通过。
- `cargo clippy --workspace --all-targets -- -D warnings` → 通过。
- `cargo test --workspace` → **168 passed**，无失败。
- `pnpm build:js` → 通过（wasm-node / wasm-web 均构建成功）。
- `pnpm test` → **17 test files / 92 tests passed**。
- `node examples/*.js`（逐文件运行）→ **15/15 通过**。
- `git diff --check ff58eb8..HEAD` → 无输出；`docs/reviews/` 既有记录未改动。
- `README.md`、`site/` 中未发现 `codex` / `审查` 字样。

## 独立正确性校验摘要

- **Path/Trig 公式**：用 openseespy 3.8.0 通过 `plainPattern` 静态反推 factor，覆盖非 golden 的 `startTime`、分段节点、`t_last`、`useLast`、`n=1`、负 `factor`、Trig 窗口端点、`zeroShift`、负 factor、`|zeroShift|=|factor|` 等 **59 个点，与 fea.js 差值 0**。
- **UniformExcitation 动态**：对拍斜 2D 桁架（集中/一致 Truss 质量 + 节点质量混合）、3D 桁架 `dir=3`、斜梁多激励 + Plain + Rayleigh + `Linear`/`Newton`/`ModifiedNewton` 共 **6 个 case、630 个响应值，最大绝对误差 `2.13e-14`**。
- **梁单元质量**：fea.js 与独立组装的 `K/M` 参考解最大误差 `1.1e-16`；OpenSees 有效惯性荷载确认为 `-M_node·r - 2·M_el·r`，独立证实 spec 记载的梁质量 2× 怪癖，fea.js 使用物理一致的 `-(M_node+M_el)·r`。
- **Golden 再计算**：只读导入 `oracle/cases/L3_excitation.py` 重算 6 个 case、350 个记录点，与 `tests/golden/L3_excitation.json` **完全一致（最差差 0）**；未运行 `oracle/gen.py`。
- **loadConst/setTime**：静态 UniformExcitation + LoadControl、Plain 的 `loadConst({time:0})` / `loadConst()` / 重复 `loadConst` / `setTime`、静态与暂态位移/反力连续性均与 OpenSees 一致；`trans_uniform_path_lc` 的位移、速度、加速度及反力最大误差为 0。
- **契约**：Path/Trig 主要非法输入、未知键、顶层 null/primitive、getters；uniformExcitation 的方向 0 / 越界 / 小数 / NaN/Inf / 非数 / `"rz"` / 旋转 dof、非法 series、未知键、重复调用；loadConst/setTime 非有限与非数字输入，均符合预期（上述 null 可选属性与 `ndm>ndf` 例外除外）。

## 未能验证/存疑

- `pnpm docs:build` 在本机环境被外部 safe-delete 守卫阻断（`SAFE_DELETE_BULK_CONFIRM_REQUIRED`，目标 `site/.vitepress/dist/404.html`），未能完成站点构建验证；这是环境限制，不是本次代码错误。
- 未独立测试非线性材料响应在 `UniformExcitation` + `NewtonRaphson`/`ModifiedNewton` 下的收敛路径；本轮验证的是线弹性多激励 + 三种算法。
- 浏览器端 `fea.js` 入口未实际启动；验证的是 `wasm-web` 构建成功及 Node 入口数值结果。

---

## 修订（同日，`b169f02` + `26f8681`）

审查结论「基本正确，有小问题（高置信）」：Blocker 0 · Major 0 · Minor 3 · Nit 3。全部已处理（`crates/feajs-api/src/session.rs`、`crates/feajs-wasm/src/classes.rs`、`tests/`、`docs/`、`site/`）：

| # | 发现 | 修订 |
|---|---|---|
| Minor 1 | `frozen_load_time` 是全局状态 → `loadConst` 之后新增的模式也被冻结（OpenSees 只冻结调用时已存在的） | 冻结状态改为**按模式存**：`PlainPattern.frozen: Option<f64>` · `UniformExcitation.frozen: Option<f64>`；`load_const` 只给未冻结的现有模式置 `Some(self.time)`，之后新增模式 `None`（不冻结）；`load_vectors` 按各自 `frozen` 求值/`rate=0`；删除 `frozen_load_time`；Rust/JS 各 +1 回归（`0.025` 闭式） |
| Minor 2 | DC × `loadConst`/激励 的 OpenSees 差异未记录 | 写入 spec §7：DC + `loadConst` → `dP/dt=0` → fea.js `singular`（OpenSees 仍推进，未跟随）；DC + 仅 `UniformExcitation`：fea.js 按 `dP/dt` 求解（`Linear` 序列 `t=−1` 闭式，Rust 回归 `loadconst_new_patterns_and_uniform_combos` 覆盖）；静力 `LoadControl` + 激励：fea.js 按等效静力算，OpenSees 静力不接受（未对拍） |
| Minor 3 | `docs/guide/api-model.md` `plainPattern(series?)` 行漏 `Path`/`Trig` | 已同步（`docs/guide/api-model.md`，与 spec/docs/site 一致） |
| Nit 1 | 可选属性 `null` 视同缺省；`loadConst([])` 被当对象 | `check_opts_keys` 加 `js_sys::Array::is_array` → 数组 `badArgs`；`null` 视同缺省写入 spec §1/§7 |
| Nit 2 | `direction` 只校验 `< ndm`，未校验 `< ndf` | `Session::add_uniform_excitation` 与 wasm 数值分支均要求 `dir < ndm && dir < ndf`（否则 `badArgs`）；spec §1 同步 |
| Nit 3 | 缺组合回归（多激励叠加 / Rayleigh / Newton / DC / loadConst 后新增模式） | 新增 Rust `loadconst_new_patterns_and_uniform_combos`（6 个测试）+ JS「loadConst freezes only existing patterns; multiple excitations + Rayleigh + NewtonRaphson agree」（8 个测试） |

修订后复验：`cargo fmt --all --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓（`UniformTerm` 类型别名修 `type_complexity`，`26f8681`）· `cargo test --workspace` **169 passed / 0 failed** · `pnpm build:js` ✓ · `pnpm test` **17 files / 93 tests** · examples **15/15** · `pnpm docs:build` ✓。
