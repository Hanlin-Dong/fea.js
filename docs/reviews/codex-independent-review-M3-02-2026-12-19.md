# 独立 codex 审查 · M3-02（2026-12-19）

> 审查者：本机 Codex CLI（`codex exec`，`-m auto/deepseek-v4.1-flash`，只读；独立于开发过程）
> 审查范围：基线 `9aa85b6` → HEAD `401ed01`（M3-02 单元质量）
> 原文如下（未删改）；文末「修订」节为开发方处理记录。

---

# M3-02 独立审查报告

## 1. 总结论

**基本正确，有小问题**（置信度：**高**）。审查基线：`9aa85b6`；`HEAD = 401ed01`，工作区干净。审查过程仅做只读操作，未修改仓库文件，未运行 `oracle/gen.py`。

核心质量矩阵公式、装配、Newmark 瞬态重构、反力计算和既有 M3-01 行为均正确，测试与构建管道全部通过，文档统计数字一致。主要问题在于：**规格和文档都声称实现与 OpenSees 3.8 实测一致，但当 `A != 1` 时，OpenSees 的 `Truss -rho` 和 `elasticBeamColumn -mass` 实际采用单位长度质量 `rho·L` 的语义，不是质量密度 `rho·A·L` 的语义**。当前实现符合自身 spec，但 golden 用例全部取 `A=1`，掩盖了这一差异；若验收标准包含与 OpenSees 语义逐项对齐，该问题可能升级为实质性缺陷。

## 2. 发现清单

### Blocker
- 未发现。

### Major
- `docs/specs/M3-02-element-mass.md:24`、`:26`、`:100`、`crates/feajs-elements/src/truss.rs:317`、`crates/feajs-elements/src/beam2d.rs:423`：**OpenSees 3.8 语义声明与实际不符**。
  - 证据：用 openseespy 3.8 独立黑盒检查，分别取 `L=5, rho=0.031`、`A=0.5/1/1.7/3/10`，Truss 的每个节点集中质量始终为 `rho·L/2 = 0.0775`，一致质量对角项为 `rho·L/3`，均与 `A` 无关；Beam `L=5, rho=0.04` 的一致质量 `M_rz,rz = rho·L³·4/420`，同样与 `A` 无关。fea.js 与 spec 使用 `m = rho·A·L`，因此 `A!=1` 时二者相差 `A` 倍。
  - `oracle/cases/L3_element_mass.py:60`、`:126` 中所有 golden 用例都取 `A=1.0`，无法发现该差异。
  - 建议：明确选择语义。若坚持“质量密度 `rho`”，删除或更正 spec/docs/oracle 中“与 OpenSees 3.8 实测一致”的表述，并补充 `A!=1` 的说明或测试；若要求兼容 OpenSees，则改为 `m = rho·L`（或重命名参数），并同步 oracle/golden。

### Minor
- `packages/fea.js/scripts/build.mjs:60-71`、`:84-126`、`crates/feajs-wasm/src/classes.rs:1297`、`docs/specs/M3-02-element-mass.md:98`：**其他单元没有按文档拒绝 `rho`，导致 spec 中“已知边界”的声明不成立**。
  - 证据：实测 `new ElasticBeamColumn3D({..., rho: 0.5})`、`ZeroLengthSection`、`DispBeamColumn2D`、`ForceBeamColumn2D` 经构造器或 `addElement` 均成功，`rho` 被静默忽略，未返回 `badArgs`。
  - 建议：为所有单元构造器统一增加未知键白名单校验，或至少对未实现质量的单元显式拒绝 `rho`，并同步 spec。
- `crates/feajs-analysis/src/transient.rs:258-289`、`docs/specs/M3-02-element-mass.md:101`：**Truss 单元质量在 Rayleigh 阻尼下与 OpenSees 3.8 行为不同**。
  - 证据：fea.js 对总 `M` 统一施加 `C = αM·M + βK·K`；OpenSees 3.8 中 Truss 单元自身质量不受 `alphaM` 或 `betaK` 阻尼作用，节点质量受 `alphaM` 作用。Beam 单元质量与节点质量混合时，与 OpenSees 对拍吻合至约 `1e-13`。
  - 建议：若目标是 OpenSees 3.8 兼容，应记录或实现该边界；若保持统一 Rayleigh 数学语义，应在 spec/docs 中明确说明差异。
- `docs/guide/examples.md:7-18`、`examples/README.md:29-38`：**文档中的运行命令清单未同步到 14 个示例**。`docs/guide/examples.md` 的运行命令部分缺少 `sdof_newmark.js`、`beam2d_mass_newmark.js`；`examples/README.md` 的运行段也缺少部分示例。两处表格本身已列出全部 14 个。
  - 建议：同步命令清单。

### Nit
- `README.md:3`：顶部仍保留“状态：M2 完成”的旧状态，与 `README.md:73` 的 M3 进行中不一致（非本提交引入）。
- `crates/feajs-wasm/src/convert.rs:20-27`：`get_prop` 将显式 `rho: null` / `consistent: null` 当作缺省值，而非 `badArgs`；若要求严格类型校验，建议拒绝显式 `null`。
- `crates/feajs-analysis/src/transient.rs:365-371`：`matvec` 注释称三元组可为“半对称”，但实现只累加显式传入的 `(i,j,v)`，不会自动补全对称项。当前装配器都输出完整对称三元组，无实际数值错误；建议修正注释或补全逻辑。

## 3. 实际运行命令与关键输出

- `git status --porcelain`：为空；`git log -1 --oneline`：`401ed01 M3-02: 单元质量矩阵（Truss / ElasticBeamColumn2D 的 rho + 集中/一致）+ golden L3_element_mass`。
- `cargo fmt --all --check`：通过，exit 0。
- `cargo clippy --workspace --all-targets -- -D warnings`：通过，exit 0。
- `cargo test --workspace`：**160 passed / 0 failed**。
- `pnpm build:js`：通过，生成 wasm-node / wasm-web 与 d.ts 同步产物。
- `pnpm test`：vitest 5.1.2，**16 test files / 84 tests passed**。
- `examples/*.js`：**14/14 全部运行通过**。
- 文档核对：`README.md` 的 Rust 160、vitest 16 files·84 tests、examples 14 与实际一致；`docs/00-开发路径.md` §3e、`docs/specs/M3-02-element-mass.md` 计数一致；`README.md`、`site/`、`docs/guide/`、`examples/` 无 `codex/审查` 字样；`docs/reviews/` 保留既有审查记录。
- 独立参考实现复算 `tests/golden/L3_element_mass.json` 5 个 case：最大绝对误差分别为 `truss_lumped 2.132e-14`、`truss_consistent 2.132e-14`、`beam2d_lumped 1.020e-11`、`beam2d_consistent 6.764e-12`、`beam2d_consistent_inclined 3.276e-12`。
- 首步解析解核对：Truss 集中 `1/116`、一致 `1/(100+1600·0.02/3)`；梁集中 `uy=1/19`、`rz=3/38`；梁一致 2×2 解与 golden 误差约 `1e-16`，全部吻合。
- 独立 Newmark 参考实现复算 `L3_newmark.json` 4 个 case：最大绝对误差 ≤ `1.02e-14`，未发现 M3-01 回归。
- openseespy 3.8 非 golden 对拍：在 `A=1` 的 2D/3D 桁架、斜梁、节点质量与单元质量混合、Rayleigh（Beam）、PDelta、连续多步、`NewtonRaphson` / `ModifiedNewton`、`Steel01` 场景下，误差约 `1e-13` 量级；固定/自由自由度反力也与 OpenSees `nodeReaction` 吻合。
- 接口约定检查：`rho<0`、非数值、`NaN`/`Inf`、非布尔 `consistent`、未知键、`opts` 为 `null` 或原始值（primitive）时，均按约定报错；getter 值和 `rho=0` 等价行为正确。

## 4. 未能验证 / 存疑

- 未运行 `oracle/gen.py`，也未重新生成 golden；golden 仅通过独立 Python 参考实现与 openseespy 黑盒对拍验证。
- Major 项依赖 openseespy 3.8 黑盒行为观察；未查阅 OpenSees 源码（按约束禁止）。建议由维护者最终确认项目意图是“质量密度 `rho`”还是“OpenSees 单位长度质量 `rho`”。
- 未进行浏览器端 WASM 交互或性能基准测试；仅验证 Node 构建与现有测试/示例。
- `Truss` 单元质量的 Rayleigh 阻尼边界，以及 `rho: null` 是否应视为非法输入，属于语义选择，需由规格维护者确认。

---

## 修订（同日，`d8f1380`）

审查结论「基本正确，有小问题（置信度：高）」：Blocker 0 · Major 1 · Minor 3 · Nit 3。处理：

| # | 发现 | 处理 |
|---|---|---|
| Major | fea.js `m = rho·A·L`（密度）与 OpenSees `-rho`/`-mass`（**单位长度质量** `rho_os`，与 A 无关）语义差 | 复核探针（`A=2` 时 OpenSees `Meff22` 仍 `rho_os·L/2`、梁 A=2 响应不变）确认。**定案：fea.js 的 `rho` = 质量密度（`m = rho·A·L`）**；spec/docs 全改（明示 OpenSees 单位长度语义与换算 `rho_os = rho·A`，删掉「与 OpenSees 实测一致」的误导表述）；golden 增 `truss_consistent_a2`（A=2，OpenSees `rho_os=0.04` ↔ fea.js `rho=0.02`，`u₁=1/(200+1600·0.04/3)`）与 `beam2d_lumped_a2`（`uy=1/35, rz=3/70`）→ golden 7 groups；Rust 测试 +1（6）· JS +1（5） |
| Minor 1 | 其它单元构造器静默忽略 `rho` | `ElasticBeamColumn3D`（wasm）加 `check_opts_keys` 白名单；facade `ZeroLengthSection` / `DispBeamColumn2D` / `ForceBeamColumn2D` 构造器加 `__checkSpecKeys`（`rho`/未知键 → `badArgs`）；探针确认 4 类均拒绝 |
| Minor 2 | Truss 单元质量在 OpenSees 下不吃 `αM/βK`（fea.js 统一 `C=αM·M+βK·K`） | 保留统一 Rayleigh 语义；spec §7 + `docs/guide/api-analysis.md` + `site/guide/analysis.md` 记录为**已知差异**（OpenSees 特有行为，未跟随；梁单元质量与 OpenSees 一致） |
| Minor 3 | 文档运行命令清单未同步 14 个示例 | `docs/guide/examples.md` 补 `sdof_newmark.js`、`beam2d_mass_newmark.js`；`examples/README.md` 运行段补齐全部 14 个 |
| Nit 1 | `README.md:3` 状态行仍是 M2 完成 | 改为「状态：M3 进行中」 |
| Nit 2 | `rho: null`/`consistent: null` 视同缺省 | 保留行为并写入 spec §1（`get_prop` 把 `null`/`undefined` 当未给；`opts` 本身为 null → `badArgs`） |
| Nit 3 | `matvec` 注释称“半对称” | 注释改为「重复项累加；须传完整条目，不自动补对称项」 |

修订后复验：`cargo fmt --all --check` ✓ · clippy `-D warnings` ✓ · `cargo test --workspace` **161 passed / 0 failed** · `pnpm build:js` ✓ · `pnpm test` **16 files / 85 tests** · examples **14/14** · `pnpm docs:build` ✓；dist 探针：`ElasticBeamColumn3D`/`DispBeamColumn2D`/`ForceBeamColumn2D`/`ZeroLengthSection` 带 `rho` → `badArgs`，正常构造 OK。
