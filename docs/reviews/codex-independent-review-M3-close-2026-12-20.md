# 独立 codex 审查 · M3 收尾（2026-12-20）

> 审查者：本机 Codex CLI（`codex exec`，`-m auto/deepseek-v4.1-flash`，只读；独立于开发过程）
> 审查范围：M3 收尾——基线 `eef1e87` → HEAD `4b63658`（`docs/MILESTONE-M3.md` + M3-04 审查报告收录 + `docs/00` §3e 勾完 + README 状态）+ 整个 M3 收官一致性（提交链 / 计数 / 报告 / 两套文档 / 合规）
> `PRE 4b63658 dirty=0` · `POST 4b63658 dirty=0` · `CODEX_EXIT=0`（审查过程未改动仓库）
> 原文如下（未删改）；文末「修订」节为开发方处理记录。

---

**结论**
**基本一致，有小问题（高置信）**：0 blocker / 0 major / 2 minor / 3 nit。计数、测试与修订实现一致，偏差集中在收尾文档。

**问题清单**
- **minor** `docs/MILESTONE-M3.md:11`、`:46`（同 `docs/00-开发路径.md:226`）把 `L3_element_mass.json` 写成 5 case 并漏列 `_a2`；实际 JSON 与 `docs/specs/M3-02-element-mass.md:5` 均为 **7 case**。`≤1.02e-11` 仅来自修订前 5 case（M3-02 报告:53）。应改 7 case 并补/限定 `_a2` 误差。
- **minor** 用户指南残留 M3 前状态：`docs/guide/concepts.md:73`、`site/guide/concepts.md:73` 仍把 `analysis("transient")` 当 `unimplemented`；`site/guide/concepts.md:55` 称仅一个荷载模式；`docs/guide/getting-started.md:102-103`、`docs/guide/README.md:18-19` 仍把 Newmark/recorder 列为后续。
- **nit** `site/guide/model.md:30` 含内部编号 `M3-04`（违反 `docs/00-开发路径.md:279`）；`site/guide/analysis.md:158-159` 重复 `a.testNorms()` 且漏静力 Linear 的 `‖u‖₂`（spec:58）。
- **nit** `docs/00-开发路径.md:248` 称 M3 收尾有独立审查“报告入 docs/reviews/，见下”，实际仅 5 份报告（M2、M3-01..04），无收尾报告；建议改引 M3-04。
- **nit** M3-04 报告:62 与 `docs/00:247` 称 `wasm-opt=false` 全局取舍已入 spec+ADR；spec:99 有，`docs/adr/0002-numerics-faer.md:64-65` 仅述本机下载不到 binaryen，建议补齐或收紧措辞。

**独立验证**
实跑 `cargo test --workspace` → **184 passed**；`pnpm build:js` 成功，`pnpm test` → **18 files / 99 tests**；examples **16**（逐个运行 16/16）；goldens **15**（L1/L2 12 + L3 3）。`L3_element_mass.json` 确为 7 case；抽查 `0.0125`、`0.00125`、`1/1700`、`1/1708`、`1/116`、`1/19`、`3/38`、`−1/850`、`−0.02/232`、`1/1788` 均一致。

README/§3e/MILESTONE/spec 的 184、18·99、16、15、724,735 B（725 KB）一致；README 未单列后两项不算矛盾，且无旧状态残留。提交链与 `git log` 主链一致（含 `2ac7586`、`b169f02`/`26f8681`；docs-only `fa113f6` 未列）；4 spec、4 M3 报告及全部路径引用存在，`docs/reviews/` 共 **5 份**。

M3-04 报告含原文结论“基本正确，有小问题（高置信）”、0/0/4/2、`PRE/POST f5c091a dirty=0`；`run_*_into`、`res.norms`、荷载失败不改 `time`、`massMatrix` 有限性校验、`TransientContext` 拓扑数量校验、删 `ndof()` 及相关测试均已核实。§5 性能双组数字与“<1 s 未达”、§6 测试细分、§7 缺口、§8 摘要均对上；`site/` 检索 `codex|审查` 为 0；新增源码/脚本/测试 SPDX 齐全，3 个新 golden JSON 沿用既有无头惯例。

**未验证**
`target/release` 无产物，未重编 release 或重跑 `benches/perf_m3.mjs`，724,735 B 与性能仅文档互核；未重跑 `pnpm docs:build`、fmt/clippy、OpenSees oracle。

**最小修订**
1. 修正 M3-02 golden 为 7 case，并补算或限定 `_a2` 误差。
2. 清理四处用户指南旧状态。
3. 去掉 `site` 的 `M3-04` 编号，修 `§3e:248` 指向，补齐或收紧 ADR 的 wasm-opt 表述。

审计后：`HEAD=4b63658`，`dirty=0`。

---

## 修订（同日，本提交）

审查结论「基本一致，有小问题（高置信）」：Blocker 0 · Major 0 · Minor 2 · Nit 3。全部已处理：

| # | 发现 | 修订 |
|---|---|---|
| Minor 1 | `docs/MILESTONE-M3.md` §1/§3 把 `L3_element_mass.json` 写成 5 case（漏 `_a2`）；`docs/00` §3e M3-02 条只列 5 个 case 名；「审查独立复算 ≤ 1.02e-11」只覆盖修订前 5 case | `MILESTONE-M3` §1/§3 改为 **7 case**（`truss_lumped` · `truss_consistent` · `truss_consistent_a2` · `beam2d_lumped` · `beam2d_lumped_a2` · `beam2d_consistent` · `beam2d_consistent_inclined`）；误差声明限定为「修订前 5 case」，`_a2` 两 case 注明由 `d8f1380` 按 `rho_os = rho·A` 换算闭式加锁；`docs/00` §3e M3-02 golden 列表补 `truss_consistent_a2` · `beam2d_lumped_a2` |
| Minor 2 | 用户指南残留 M3 前状态：`docs/guide/concepts.md` 把 `analysis("transient")` 当 `unimplemented` 示例；`site/guide/concepts.md` 称「每个 `Analysis` 只有一个荷载模式」且 `unimplemented` 示例同上；`docs/guide/getting-started.md`「能做/不能」表仍停在 M1；`docs/guide/README.md`「当前覆盖范围」停在 M2 | `concepts` 两处 `unimplemented` 示例换成现存的 `numberer:"rcm"` / `rayleigh({ betaKinit: 1 })`；`site/guide/concepts.md` 荷载模式/时间序列段落更新（多 Plain + `uniformExcitation`；`LinearSeries`/`ConstantSeries`/`Path`/`Trig`）；`getting-started` 表重写为 M3 能力面；`guide/README` 覆盖范围更新到 M1–M3 + MILESTONE-M3 链接 |
| Nit 1 | `site/guide/model.md:30` 含内部编号 `M3-04`；`site/guide/analysis.md` 两行 `testNorms` 重复且漏「静力 Linear = `‖u‖₂`」 | 删 `M3-04`；合并为 `res.norms` 行（含静力 Linear = 该步 `‖u‖₂`、DC = 残差 `‖R‖₂`）+ `a.testNorms()` 累积行 |
| Nit 2 | `docs/00` §3e M3 收尾写「独立审查（报告入 `docs/reviews/`，见下）」但多数无收尾报告 | 本报告入库（`docs/reviews/codex-independent-review-M3-close-2026-12-20.md`），§3e M3 收尾条改为引用本报告 + 审查结论与修订 |
| Nit 3 | M3-04 报告/`docs/00` 称 `wasm-opt=false` 全局取舍已入 spec+ADR，但 ADR 仅述「本机下载不到 binaryen」 | ADR-0002 补明：该字段是包级配置、对**所有** release 构建（含 CI/发布）生效，属长期取舍（raw ≈ 708 KB ≤ 1.5 MB；日后 CI 装 binaryen 后移除即可） |

同步文档：`docs/MILESTONE-M3.md`（§1/§3/§8）、`docs/00-开发路径.md`（§3e M3-02 golden 列表 + M3 收尾条）、`docs/guide/{concepts,getting-started,README}.md`、`site/guide/{concepts,model,analysis}.md`、`docs/adr/0002-numerics-faer.md`。

修订后复验：`CODEBUDDY_SAFE_DELETE_BULK_THRESHOLD=100000 pnpm docs:build` ✓；`grep -rn "codex\|审查" site --include=*.md` = 0；`grep -n "M[0-9]" site/guide/*.md site/index.md` 无内部编号；其余代码/测试未动（Rust 184 · vitest 18 files/99 · examples 16 · goldens 15 不变）。
