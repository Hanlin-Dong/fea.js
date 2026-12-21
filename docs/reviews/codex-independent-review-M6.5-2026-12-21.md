# M6.5 独立 codex 审查报告（2026-12-21）

- 审查对象：M6.5 save / restore，基线 `25c9c0e`（`ee14c78` M6 → `25c9c0e` M6.5）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定（不改仓库；不跑构建/E2E/文档站）。
- 元信息：`PRE HEAD=25c9c0e dirty=0` · `POST HEAD=25c9c0e dirty=0` · `CODEX_EXIT=0`
- prompt / 输出 / 终段存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M6_5_{prompt.md,out.txt,meta.txt}`、`M6_5_review_final.md`
- 审查范围：`crates/feajs-core/src/{state.rs,traits.rs,timeseries.rs}` · `crates/feajs-io/src/{json.rs,snapshot.rs}` · 6 单轴材料 + `ElasticIsotropic` + `FiberSection2D` + 12 单元 `state_util`/快照恢复 · `crates/feajs-api/src/{model_io.rs,session.rs}` · `crates/feajs-wasm/src/classes.rs` · `packages/fea.js` facade/d.ts · `tests/js/m6_5_save_restore.test.ts` · `examples/save_restore_pushover.js` · spec/MILESTONE-M6.5/`docs/00` §3j/README/guide/site。

## 审查结论（codex 原文）

**结论：正常快照路径实现完整、数值一致，但畸形快照可通过 `fromJSON/loadBinary` 进入内部状态，并在续算时让 wasm 触发 `RuntimeError: unreachable`（而非 `FeaError`），因此在修复该输入校验缺陷前不建议验收。**

问题统计：**1 Blocker / 1 Major / 4 Minor / 1 Nit**。

### Blocker

- **[B1] 恢复状态时未校验变长数组长度和 Rayleigh 稀疏索引上界，续算会触发 wasm trap。** 位置：`crates/feajs-elements/src/four_node_quad.rs:609`、`tri31.rs:503`、`ssp_quad.rs:633`、`brick.rs:465`、`ssp_brick.rs:1173`、`shell_mitc4.rs:870`、`disp_beam2d.rs:661`、`force_beam2d.rs:863`、`crates/feajs-api/src/model_io.rs:184`、`crates/feajs-analysis/src/transient.rs:678`。直接接收 `req_f64_vec`/`read_vec2` 结果或 `(row,col)` 索引而未按 `ndof`、积分点数、单元数校验；`update`/`resisting_force` 随后直接下标访问。
  - 复现：把合法快照中的 `state.strain/cStrain/cResisting/resisting`、`points/sectionDeformations` 改为 `[]`，`Model.fromJSON` 均成功接受；随后 `analysis("static").run(1)` 在 `FourNodeQuad`、`Tri31`、`SSPquad`、`Brick`、`SSPbrick`、`ShellMITC4`、`DispBeamColumn2D`、`ForceBeamColumn2D` 多组场景抛 wasm `RuntimeError: unreachable`；`rayleighK0/rayleighKc = [[999,999,1]]` 后 Newmark 续算同样 trap。Rust 原生路径存在同类无界索引风险（静态核对）。
  - 建议：恢复入口统一校验所有状态数组精确长度、`points.len()==weights.len()==sections.len()`、`sectionDeformations/Forces` 行数与分量、Rayleigh `row/col < ndof`；失败返回 `FeaError::bad_args`；补空数组/短数组/rayleigh 越界/续算回归测试。

### Major

- **[M1] `FiberSection2D` 只从第一个积分点构造原型，后续积分点的几何/材料参数被静默忽略。** `crates/feajs-api/src/model_io.rs:619`、`:635` 只用 `secs[0]` 构造 `DispBeamColumn2D`/`ForceBeamColumn2D` 截面原型；后续点 `FiberSection2D::restore_state`（`crates/feajs-materials/src/fiber_section.rs:265`）只恢复纤维材料状态和截面 trial/commit 状态，不恢复/核验 `yRel`、`area` 与后续截面的材料参数。
  - 复现：3 积分点 DispBeam 快照中修改 `sections[1].fibers[0].yRel/area/material.E`，`fromJSON` 接受；再次 `toJSON()` 仍输出原型截面原值；修改被静默丢弃。违背「恢复后不静默改变模型」语义。
  - 建议：逐积分点独立重建截面，或严格核验后续截面几何/材料参数与原型一致（不一致 `badArgs`）；增加篡改回归测试。

### Minor

- **[m1] `Steel02` 的 `dir` 状态无校验转换为 `i8`**（`steel02.rs:380,391`）：越界整数（如 `257`）截断为合法方向不报错；转换前校验 `matches!(dir, -1|0|1)`。
- **[m2] `loadBinary` 文档类型声明宽于实际行为**：spec `:248`、`docs/guide/api-model.md:38`、`site/guide/model.md:38` 声称支持 `Uint8Array`/`ArrayBufferView`；实测 `Uint8Array`、Node `Buffer`、带非零 `byteOffset` 的 `subarray`、`number[]` 可用，但 `DataView` 与裸 `ArrayBuffer` 报 `FeaError io`，其他 TypedArray 不按字节视图解释；d.ts 只声明 `Uint8Array`。建议 facade 归一化 `ArrayBuffer`/`ArrayBufferView`（尊重 `byteOffset/byteLength`）或收紧文档；d.ts 同步。
- **[m3] 未知 JSON 字段被静默接受并丢弃**：`crates/feajs-io/src/json.rs:268` 接受任意对象键，`model_io.rs:999` 之后只读已知字段；顶层 `extra` 与节点 `extraNested` 可通过但不再出现在 `toJSON()`。建议明确约定「忽略未知字段」或以 `badArgs` 拒绝。
- **[m4] M6.5 状态文档仍写成未提交工作树**：spec `:3,:289`、MILESTONE-M6.5 `:3,:74,:75`、`docs/00` `:12,:390,:399,:418` 仍写「父代理验收后提交/未 commit/未独立审查」；建议同步 `25c9c0e` + 审查结论/修订记录，并准确说明 wasm 体积增长来自自写 JSON/快照及状态序列化代码（`serde_json` 在 `feajs-api`/`feajs-materials` 仅 dev-dependency，不进 wasm 运行时）。

### Nit

- **[n1] 现有测试广而偏浅**：Rust 12 单元为「1 步线性求解→快照→续 1 步」、6 材料为 truss 往返；JS 测试未比较 `norms`，M4 JS 分支只比较节点位移。trial/回滚、pushover、Newmark+Rayleigh、TRBDF2 对比扎实；建议每单元至少一次非线性/多步续算，并补 B1/M1 畸形输入回归。

## 独立验证（codex 实测）

- `git diff ee14c78..25c9c0e --stat`：56 files changed，+6900/−45；新增文件均已入库；goldens 仍 21。
- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **359 passed / 0 failed / 2 ignored**；`cargo test -p feajs-api --test m6_5_save_restore` **17 passed**（pushover JSON/binary、Newmark+Rayleigh、TRBDF2、全部内置单元与材料续算最大差均 `0e0`）。
- `pnpm test` **29 files / 182 tests passed**；examples **27/27**；`examples/save_restore_pushover.js`：步 5 快照 JSON **101,811** 字符、binary **47,647 B**，JSON/binary 续算相对连续路径均 `0.000e+0`，`toJSON/fromJSON` 与 `saveBinary/loadBinary` 往返逐字节一致。
- `check:budget` ✓：raw **1,259,966 B** / gzip-9 **437,481 B**（预算 1,572,864 / 512,000 B）。
- 浮点实验：10 个边界值（含 `-0.0`、次正规、最大有限数）+ 2,000 随机有限 f64，JSON 往返 **0 bit mismatch**；`NaN`/`Infinity` 文本被拒为 `io`；`JSON.stringify` 变 `null` 后被拒为 `badArgs`；重复键、257 层嵌套均被拒为 `FeaError`。
- 二进制损坏实验：243 B 空模型快照 **243/243** 截断长度、**1,944/1,944** 单 bit 翻转均被拒为 `FeaError`；超大 `payload_len/type_len/record_count`、重复节点 tag、未知 `type_name`、追加尾随字节均被拒，无 panic 或大内存预分配。帧 `FEAJSNAP`/v1/48 B 头/逐记录 `(type_name, tag, payload)`/FNV-1a-32/LE；`state_bytes` 为紧凑 JSON（spec §9 已披露）；解码端以剩余字节数约束 `record_count`；FNV-1a-32 仅防误损，非防篡改认证。
- 不支持对象：非空 recorder/envelope/uniformExcitation 及自定义/插件材料在写出前返回 `unimplemented`，不部分写出；`node/element` 缺失 `notFound`；正常路径未发现遗漏的 committed/trial 字段；`trial+revert` 与回滚一致。
- `site/` grep 空；`feajs-io` 运行时仅依赖 `feajs-core`，无新增外部运行时依赖，未见 OpenSees 源码 vendoring。
- 未验证（只读约束）：未重跑 `build:release`/wasm32、`apps/web build`/E2E、`docs:build`；未在浏览器/Worker 跨上下文恢复；Rust 原生畸形状态 panic 未另建实验（wasm trap 已直接复现）；clean-room 仅核查 diff 与依赖清单。

## 处理与修订记录（2026-12-21）

**处理：B1、M1、m1–m4、n1 全部修订。**

1. **B1（状态数组/索引校验）**：在快照恢复阶段（`fromJSON`/`loadBinary` 重建 Session 时）对全部状态做精确长度/边界校验，失败统一 `FeaError::badArgs`（含字段/期望/实际上下文）：
   - 8 类受影响单元（`FourNodeQuad`/`Tri31`/`SSPquad`/`Brick`/`SSPbrick`/`ShellMITC4`/`DispBeamColumn2D`/`ForceBeamColumn2D`）的 `state.strain/cStrain/cResisting/resisting` 等向量长度 == `num_dof`；积分点 `points.len()==weights.len()==sections.len()`；`sectionDeformations/sectionForces` 行数与每行分量精确校验；内部缓存向量同样校验；
   - `rayleighK0`/`rayleighKc` 稀疏三元组 `(row, col)` 必须 `< ndof`（并校验有限/合法），越界 `badArgs`；
   - `Trbdf2State` 历史向量长度 == ndof；
   - 节点 `coords`=ndm、`fixed/mass/disp/disp_commit/reaction/vel/accel`=ndf；`time` 有限；模式 `loads` 节点存在、dof 在 `0..ndf`；`Path`/`Trig` 等序列数组长度；隔板引用有效。
   - 回归测试（Rust+JS）：对上述 8 单元把 `state.*` 改 `[]`/短一位 → `Model.fromJSON` 即返回 `FeaError`（`code=badArgs`，非 `RuntimeError/unreachable`）；`rayleighK0/Kc=[[999,999,1]]` → `fromJSON` 报 `badArgs`；节点数组短一位、pattern dof 越界 → `badArgs`。
2. **M1（多积分点截面）**：`DispBeamColumn2D`/`ForceBeamColumn2D` 恢复改为逐积分点按各自快照重建 `FiberSection2D`（几何/材料参数各自独立，状态分别恢复），不再只用 `secs[0]` 原型；或对后续点做严格参数核验（以实际实现为准，见 spec）。回归：3 积分点 DispBeam 快照改 `sections[1].fibers[0]` 的 `yRel`/`area`/`material.E` → `fromJSON` 报 `badArgs`（若独立重建则恢复后值保留）；未改快照恢复后 `toJSON()` 与快照一致、续算一致。
3. **m1**：`Steel02` `dir` 在 `as i8` 前校验 `matches!(dir, -1|0|1)`，`257` 被 `badArgs` 拒绝。
4. **m2**：facade `loadBinary` 归一化 `Uint8Array`/Node `Buffer`/`ArrayBuffer`/任意 `ArrayBufferView`（含 `DataView`、非零 `byteOffset` 的 `subarray`、其他 TypedArray：按 `new Uint8Array(v.buffer, v.byteOffset, v.byteLength)`），d.ts 改为 `Uint8Array | ArrayBuffer | ArrayBufferView`，spec/guide/site/README 同步；JS 测试覆盖各视图类型且结果与 `Uint8Array` 一致，`number[]`/字符串拒绝。
5. **m3**：未知 JSON 字段改为**严格拒绝**（顶层及各对象层级未知键 → `badArgs` 带键名与路径）；测试顶层 `extra`、节点 `extraNested`、单元未知键均拒绝；合法快照不受影响；文档写明。
6. **m4**：文档状态回填 `25c9c0e` + 审查结论「1 Blocker/1 Major/4 Minor/1 Nit → 修订」+ 修订记录；准确说明 wasm 体积增长来自自写 JSON/快照解析与状态序列化代码（`serde_json` 在 `feajs-api`/`feajs-materials` 仅 dev-dependency，不进 wasm 运行时）；更新计数/体积（见修订提交终报）。
7. **n1**：代表性单元（DispBeamColumn2D 纤维、FourNodeQuad/SSPquad、Brick/SSPbrick、ShellMITC4 等）增加 ≥2 步加载的中断-恢复-续算对比（打印实际 max diff）；JS M4 分支补 `norms` 等量对比；补 B1/M1 畸形输入回归。

### 修订后复验（父代理实测，2026-12-21）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **366 passed / 0 failed / 2 ignored** · `pnpm test` **29 files / 185 tests** · examples **27/27** · `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,289,395 B** / gzip-9 **446,118 B**（预算 1,572,864 / 512,000 B）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**（3.1 min）。
- 审查修订提交：`9898532`（`M6.5 审查修订`）。
