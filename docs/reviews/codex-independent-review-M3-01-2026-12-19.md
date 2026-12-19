# 独立 codex 审查 · M3-01（2026-12-19）

> 审查者：本机 Codex CLI（`codex exec`，`-m auto/deepseek-v4.1-flash`，只读；独立于开发过程）
> 审查范围：基线 `53e673f` → HEAD `fa113f6`（`968240d` M3-01 + `fa113f6` README）
> 原文如下（未删改）；文末「修订」节为开发方处理记录。

---

# fea.js M3-01 独立审查报告

**审查范围**：基线 `53e673f` → HEAD `fa113f6`（M3-01 `968240d` + README `fa113f6`）；工作区干净，全程只读，未修改仓库。

## 1. 总结论

**结论：基本正确，有小问题（置信度 ~92%）**

核心 Newmark 实现、处理公式与 golden 的一致性、提交与回滚语义均经独立复核可靠；发现的问题集中在 wasm API 的输入校验一致性和文档残留，无功能或数值缺陷。

## 2. 发现清单

### Blocker
- 未发现。

### Major
- 未发现。

### Minor

1. **`Newmark` 构造函数不做对象或未知键校验** — `crates/feajs-wasm/src/classes.rs:1455-1462`
   - 问题：`new Newmark({bogus:1})`、`new Newmark(3)`、`new Newmark(null)` 均成功，未知键被静默忽略，与 spec §1“未知键 → `badArgs`”不一致。
   - 证据：在 JS dist 实际探测确认上述全部成功；`gamma-0.1`、`beta<=0` 正确返回 `badArgs`，NaN/Infinity 返回 `nonFinite`。
   - 建议：仿 `analysis` 校验对象类型并用 `Object.keys` 做白名单，未知键返回 `badArgs`，并补测试。

2. **`rayleigh` 与 `mass` 接受 primitive 参数、未知 `undefined` 键被忽略** — `crates/feajs-wasm/src/classes.rs:458-500`、`611-646`
   - 问题：`m.rayleigh(3)`、`m.rayleigh('x')`、`m.rayleigh(true)`、`n.mass(3)`、`n.mass(true)` 均成功（`Object.keys` 对 primitive 为空）；`m.rayleigh({bogus:undefined})`、`m.analysis("transient", {...bogus:undefined})` 静默成功；而 `{bogus:1}` 正确返回 `badArgs`。
   - 证据：在 JS dist 逐项探测确认；静态传入 Newmark 或 `{kind:"Newmark"}` 返回 `badArgs`，负的 `alphaM/betaK` 返回 `badArgs`，`betaKinit/betaKcomm≠0` 返回 `unimplemented`。
   - 建议：先做判定 `typeof opts === "object" && opts !== null`，统一未知键（含 `undefined` 值）策略，并同步 spec 或加测试。

3. **静态分析接受并忽略 `dt` 选项** — `crates/feajs-wasm/src/classes.rs:288-305,399-445`；`packages/fea.js/scripts/build.mjs:171`
   - 问题：`m.analysis("static", { dt: 0.1 })` 成功，`dt` 落入共享白名单被忽略；d.ts 静态重载还暴露 `dt?: number`（`build.mjs:171`），与“未知或无关键 → `badArgs`”不一致。
   - 建议：静态分支拒绝 `dt`，或明确其为共享保留项并写入 spec，`build.mjs:171` 同步调整。

4. **开发/用户文档残留过时的“未实现/后续”描述**
   - `site/guide/analysis.md:16`（称 kind 仅 `static`）、`:23`（将 `Newmark` 列为已知未实现）、`:140`（称 `m.analysis("transient")` 返回 `unimplemented`）。
   - `docs/guide/api-analysis.md:19`、`:167`（transient 缺 dt 实际为 `badArgs`）、`:170`、`:210`（仍称 transient/Newmark 属 M3 后续）。
   - `docs/guide/api-model.md:28`（仍把 `rayleigh` 列为“还没做”）；`docs/guide/README.md:19`（动力仍写“后续”）。
   - 建议：统一更新为 M3-01 已实现状态与真实错误码；`site/` 与 `docs/guide/` 同步。

### Nit

1. **测试注释与用例不符** — `crates/feajs-api/tests/l3_newmark.rs:6` 注释写 `sdof_rayleigh` 使用 `αM=0.2 βK=0.02`，实际 `build_sdof(Some((0.2, 0.0)))`，βK=.02 只存在于后续闭式断言；修正注释。
2. **标点残留** — `docs/guide/README.md:18` 末尾存在 `）。；M3-01` 拼接痕迹。

## 3. 实际运行命令与关键结果

- `git rev-parse --short HEAD` → `fa113f6`；`git status --porcelain` → 空（审查前后均干净）。
- `cargo fmt --all --check` → exit 0。
- `cargo clippy --workspace --all-targets -- -D warnings` → exit 0。
- `cargo test --workspace` → **155 passed / 0 failed / 0 ignored**（36 个 test suite；含 `transient` 3 单测、`l3_newmark.rs` 5、`l3_newmark.test.ts` 6）。
- `pnpm build:js` → 成功（仅 wasm-pack 元数据提示）。
- `pnpm test` → **15 files / 80 tests passed**。
- `node examples/*.js`（逐个枚举 13 个）→ **13/13 成功**，含 `sdof_newmark.js`。
- 独立复算（自写临时脚本，未运行 `oracle/gen.py`）：
  - 公式核对：`a0..a3`、`c_v`、`c_a`、残差、`K_eff=(1+a1·βK)K+(a0+a1·αM)M` 与 spec 一致；`Linear` 一次求解，Newton/ModifiedNewton 迭代到 `‖Δu‖₂<tol`；收敛后写 `vel/accel` 并提交，失败调用 `revert_to_last_commit()`，`Session::run_transient` 成功后才推进 `time`。
  - Golden 复算最大绝对差：`point_mass` u 6.7e-16 / v 8.9e-15 / a 5.5e-14；`point_mass_linear` ≤2.0e-14；`sdof_undamped` ≤1.7e-14；`sdof_rayleigh` ≤5.4e-15。
  - 首步闭式：`1/1700`、`1/1708`、`Keff=1788 → 1/1788` 均与 golden/实现一致。
  - OpenSeesPy 3.8.0.0 黑盒重放 4 个 golden → 与 golden 差 `0.000e+00`；非 golden 参数（γ=0.6/β=0.3025/dt=0.04/m=1.5；αM=.15；βK=.02；等）对比独立算法/fea.js 误差 ≤1.9e-15。
  - Truss β 项：`betaK/betaKinit/betaKcomm=0.02` 与无阻尼结果相同（`u1=1/1700`），spec §4 说法可信；容差 `rtol 1e-9/atol 1e-12` 裕量合理。
- 回滚验证（实际 JS/Rust 探测）：Truss+Steel01、ZeroLengthSection+FiberSection、DispBeamColumn2D+FiberSection 强制失败后，节点 disp/vel/accel、`time`、reactions、内力/变形查询、systemMatrix 均保持上一 commit，继续运行结果与洁净模型逐位相等；`Linear` 奇异失败与 `ModifiedNewton` `maxIter` 失败同样保持状态；多步 `run(5)` 中途失败停在最后收敛步（`time=0.03`）。
- 合规：`README.md:73` 数字（Rust 155 / vitest 15 files·80 / examples 13）与实际一致，无 `codex`/`审查` 字样；`site/`（排除 `node_modules`）检索 `codex|审查` = 0；`docs/` 保留审查记录约定未被破坏。

## 4. 未能验证/存疑部分

- 按约束未运行 `oracle/gen.py`，改用自写独立复算脚本 + `oracle/.venv` 下 OpenSeesPy 黑盒；因此 golden 文件本身未被重新生成，只验证了其内容可由 3.8.0.0 复现。
- 未在真实浏览器运行 `site/` 构建产物（仅静态核对文本）。
- 未对所有单元类型逐一做 transient 失败回滚探测；已实测 Truss、ZeroLengthSection、DispBeamColumn2D，并代码审阅其余单元缓存恢复路径，其余由全量测试间接覆盖。
- `docs/reviews/` 尚无本轮 M3-01 独立审查记录（本次审查输出即报告，属流程待补，非代码缺陷）。

---

## 修订（同日，`2ac7586`）

审查结论「基本正确，有小问题（~92% 置信度）」：Blocker 0 · Major 0 · Minor 4 · Nit 2。全部已修（`crates/feajs-wasm/src/classes.rs`、`packages/fea.js/scripts/build.mjs`、`tests/js/l3_newmark.test.ts`、`docs/`、`site/`、`crates/feajs-api/tests/l3_newmark.rs`）：

| # | 发现 | 修订 |
|---|---|---|
| Minor 1 | `new Newmark({bogus:1})` / `(3)` / `(null)` 成功 | 构造函数：`undefined` → 默认；`null`/非对象/未知键 → `badArgs`（`Object.keys` 白名单 `gamma`/`beta`）；JS 测试 +4 断言 |
| Minor 2 | `rayleigh(3)`、`mass(true)` 接受 primitive；`{bogus: undefined}` 被忽略 | `rayleigh`/`mass` 要求 plain object（非对象 → `badArgs`）；**未知键一律 `badArgs`（不看值是否 `undefined`）**，`analysis`/`rayleigh` 同改；JS 测试 +6 断言；spec §1 同步 |
| Minor 3 | `analysis("static", { dt: 0.1 })` 被接受并忽略；d.ts 静态重载暴露 `dt` | 白名单按 `is_transient` 分：`dt` 仅 transient；static 传 `dt` → `badArgs`（专门文案）；d.ts 静态重载去掉 `dt?: number` |
| Minor 4 | `site/guide/analysis.md`、`docs/guide/api-analysis.md`、`api-model.md`、`docs/guide/README.md` 残留「未实现/后续」 | 全部同步为 M3-01 现状与真实错误码（`transient` 缺 `dt` → `badArgs`、static + `Newmark` → `badArgs`、`HHT`/`TRBDF2` → `unimplemented` 等）|
| Nit 1 | `l3_newmark.rs:6` 注释写 `βK=0.02` 的 `sdof_rayleigh` | 注释改为 `αM=0.2 → C=0.2·M`，βK 闭式单测 `u₁=1/1788` 另注 |
| Nit 2 | `docs/guide/README.md:18` `）。；M3-01` | 改为 `）；M3-01`；同时把「动力」从后续清单移除 |

修订后复验：`cargo fmt --all --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **155 passed / 0 failed**（JS `pnpm test` **15 files / 80 tests**）· examples **13/13** · `pnpm docs:build` ✓；dist 探针：`new Newmark({bogus:1})`/`(3)`/`(null)` → `badArgs`、`new Newmark()` → OK、`rayleigh(3)`/`mass(true)`/`{bogus:undefined}`/`static{dt}` → `badArgs`、`{alphaM:0.1}` → OK。
