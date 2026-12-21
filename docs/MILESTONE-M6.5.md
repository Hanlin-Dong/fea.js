# MILESTONE M6.5 — save / restore（模型 JSON + 二进制快照）

> 日期：2026-12-21 · 状态：**M6.5 完成**（已入库 `25c9c0e`；独立审查报告 `docs/reviews/codex-independent-review-M6.5-2026-12-21.md` 结论 1 Blocker / 1 Major / 4 Minor / 1 Nit；审查修订在当前工作树，未 `git add/commit`，待父代理提交）。
> 规格：[`docs/specs/M6-5-save-restore.md`](specs/M6-5-save-restore.md) · 计划：[`docs/02-feajs-开发计划.md`](02-feajs-开发计划.md) §3.9 / §M6.5 ·
> 进度：[`docs/00-开发路径.md`](00-开发路径.md) §3j · 用户文档：[`docs/guide/api-model.md`](guide/api-model.md) / [`site/guide/model.md`](../site/guide/model.md) ·
> 示例：[`examples/save_restore_pushover.js`](../examples/save_restore_pushover.js)。

## 1. 交付

| 层 | 交付 |
|---|---|
| `feajs-core` | `StateValue` 扩展读取辅助（`req_i64` 等）；`Element` / `Section2D` / `UniaxialMaterial` / `NDMaterial` / `TimeSeries` 增默认 `snapshot()` / `restore_state()` —— 默认返回 `FeaError::unimplemented("cannot serialize …")`（自定义/插件对象明确报错，不静默丢状态）；`Linear` / `Constant` / `Path` / `Trig` 时间序列 `snapshot()` |
| `feajs-materials` | 6 内置单轴材料（`Elastic` / `ElasticPP` / `Steel01` / `Steel02` / `Concrete01` / `Concrete02`）参数 + committed/trial 全部字段 `snapshot/restore_state`；`ElasticIsotropic`（ND，含 `form` 与 committed）与 `FiberSection2D`（纤维相对形心 + 每纤维材料完整状态 + 截面 trial/commit 变形·力·切线）；`ElasticMembranePlateSection` 随 `ShellMITC4` 内嵌保存（`E, nu, h`） |
| `feajs-elements` | 12 内置单元全部 `snapshot/restore_state`：`Truss`、`ElasticBeamColumn2D/3D`、`DispBeamColumn2D`、`ForceBeamColumn2D`、`ZeroLengthSection`、`FourNodeQuad`、`Tri31`、`SSPquad`、`Brick`、`SSPbrick`、`ShellMITC4`（含积分点/纤维状态、`eleLoad` 折算后的节点荷载属于模式、力法 `kB`/收敛缓存、壳截面参数）；新增 `state_util.rs` |
| `feajs-io` | 自写 JSON（`json.rs`：解析/序列化、深度限制、拒绝前导零与非有限数、紧凑/pretty 输出）+ 二进制快照帧（`snapshot.rs`：魔数 `FEAJSNAP`、版本 1、48 B 头、记录 `(type_name u16+bytes, tag i32, payload_len u32, payload)`、FNV-1a-32 校验、全 LE、错误不 panic）；7 单测 |
| `feajs-api` | `model_io.rs`：`MODEL_JSON_VERSION=1`、`UNIAXIAL_TYPE_NAMES` / `ND_TYPE_NAMES` / `SECTION_TYPE_NAMES` / `ELEMENT_TYPE_NAMES` / `SERIES_TYPE_NAMES`、`uniaxial_from_state` / `nd_from_state` / `section_from_state` / `element_from_state`、`Session::{to_json_value,to_json_string,from_json_str,from_json_value,to_binary,from_binary,save_binary,load_binary}`；`recorders/envelopes/uniformExcitations` 非空 → `Unimplemented("cannot serialize …")`；`recorders`/`envelopes`/`uniformExcitation`/自定义对象拒绝 |
| `feajs-wasm` | `Model.toJSON()`、`Model.fromJSON(string|object)`、`Model.saveBinary() → Uint8Array`、`Model.loadBinary(bytes)`；新增 `Model.node(tag)` / `Model.element(tag)`（恢复后取句柄；缺失 `notFound`） |
| `packages/fea.js` | facade d.ts 补 `node(tag): Node`、`element(tag): ElementRef`（`toJSON/fromJSON/saveBinary/loadBinary` 已在 d.ts）；构建产物 release 双目标 |
| 测试 | `crates/feajs-api/tests/m6_5_save_restore.rs`（**24 tests**：原 17 + 审查修订 B1/M1/m1/m3/n1 回归 7）；`crates/feajs-io` 单测（JSON/快照 7）；`tests/js/m6_5_save_restore.test.ts`（**9 tests**：原 6 + B1/M1/m1/m2/m3 回归 3 + M4 `norms` 对比） |
| 示例 | `examples/save_restore_pushover.js`（连续 10 步 vs 中断 5 步 → JSON / 二进制恢复再 5 步；`max diff = 0.000e+0`） |

## 2. 能力与支持矩阵

- **JSON**：`{ version, ndm, ndf, time, nextElemTag, stamp, nodes[], elements[], diaphragms[], patterns[], rayleigh, rayleighK0, rayleighKc, trbdf2 }`；节点/单元按 tag 升序，字段顺序固定；`fromJSON(toJSON())` 逐字节可复现（`Model.fromJSON(m.toJSON()).toJSON() === m.toJSON()`）。
- **二进制**：`FEAJSNAP` + version 1 + flags 0 + ndm/ndf/time/next_elem_tag/stamp/record_count（48 B）+ 记录序列（`Node` → 单元 → `Diaphragm` → `PlainPattern` → `Session`）+ FNV-1a-32；已知错误路径（截断/坏魔数/坏版本/非 0 flags/坏校验/未知 `type_name`/重复或错配 tag）均为 `FeaError`，不 panic。
- **状态完整**：节点全字段（coords/mass/fixed/disp/dispCommit/reaction/vel/velCommit/accel/accelCommit）；材料 committed + trial；截面/单元 trial + `c*` committed；`time`、`nextElemTag`、`stamp`、隔板、`PlainPattern`（系列 + 荷载条目 + `frozen`）、Rayleigh 4 系数 + `K0/Kc` 稀疏缓存、TRBDF2（valid/parity/dt/prevU/prevV）。
- **不支持（明确 `unimplemented` 或 `badArgs`）**：`recorders` / `envelopes` / `uniformExcitation`；插件（dylib / WASM）与 JS class 自定义材料/单元；自定义 `impl` 对象；跨版本（仅 version 1）；求解配置不保存（恢复后重新 `analysis(...)`）。

## 3. 与计划 Gate 对照（`docs/02` §M6.5）

| 计划要点 | 交付 | 结果 |
|---|---|---|
| `model.toJSON()` / `Model.fromJSON()` 完整模型与状态 | JSON schema v1；`Session::to_json_string/from_json_str`；wasm/facade `toJSON/fromJSON` | ✅ 中断续算 max diff 0（≤1e-12）；往返字符串逐字节一致 |
| 二进制快照 `(type_name, tag, state_bytes)` + registry 反序列化 | 帧 + `type_name` 路由表 + 构造器/`restore_state`；`saveBinary/loadBinary` + 原生 `save_binary/load_binary` | ✅ 与 JSON 状态等价（`binary.toJSON() === json`；`fromJSON(json).saveBinary() === bin` 逐字节）；错误路径全部明确报错 |
| 状态完整（committed + trial） | 节点/材料/截面/单元/模式/隔板/Rayleigh/TRBDF2 全量；trial 与 commit 同存 | ✅ Rust `trial/commit` 回滚测试；JS 6 场景续算一致 |
| 不支持对象明确拒绝 | recorder/envelope/uniformExcitation/自定义材料/插件 → `unimplemented`（消息 `cannot serialize …` + 对象名/`type_name`） | ✅ Rust + JS 断言错误码与消息 |
| 测试 a–e | pushover 中断（JSON/binary）、二进制格式校验、瞬态（Newmark+Rayleigh / TRBDF2）、M4 线性（Quad+eleLoad+loadConst / Shell+Diaphragm / Brick）、不支持项 + 空模型/单节点 | ✅ 24 Rust + 9 JS（含 B1/M1 回归与 2+2 步续算） |

## 4. 实测数字（2026-12-21）

| 项 | 结果 |
|---|---|
| `cargo fmt --all -- --check` | ✓ |
| `cargo clippy --workspace --all-targets -- -D warnings` | ✓ |
| `cargo test --workspace` | **366 passed / 0 failed / 2 ignored**（25c9c0e 359 + 审查修订 7；2 ignored = 既有 doctest + CLI 冒烟） |
| `pnpm --filter fea.js build:release` | ✓（wasm raw **1,289,395 B**；Node zlib gzip-9 **446,118 B**；较 25c9c0e +29,429 / +8,637 B，来自恢复校验与错误上下文） |
| `pnpm --filter feajs-web check:budget` | ✓（raw ≤1,572,864；gzip ≤512,000；较 M6 基线 raw +232,590 B / gzip +73,553 B——自写 JSON/快照解析与状态序列化代码；`serde_json` 仅 dev-dependency，不进 wasm 运行时） |
| `pnpm test` | **29 files / 185 tests passed**（182 + 3 审查回归） |
| `node examples/*.js` | **27/27**（新增 `save_restore_pushover.js`） |
| `pnpm --filter feajs-web build` | ✓（wasm 1,289.39 kB / gzip 450.62 kB；主 JS 3,393.27 kB / gzip 869.67 kB） |
| `pnpm --filter feajs-web test:e2e` | **11 passed / 0 failed**（3.1 min，默认 msedge + SwiftShader；未改 demo，无回归） |
| `pnpm docs:build` | ✓ |
| `site/` 内部词检查 | `grep -rn "codex\|审查\|M[0-9]-" site --include=*.md` 空 |
| goldens | 21（未改既有 golden / `tests/golden/M6_four_forms.json`） |

**关键对比数字**

- pushover 中断续算（`examples/save_restore_pushover.js`，步 6–10）：JSON max diff = **0.000e+0**；binary max diff = **0.000e+0**（阈值 1e-12）；逐步迭代次数 `[3,4,4,4,4]` 与连续路径逐位一致。Rust 集成测试同场景（≤1e-12 断言）通过，位移/反力/基本力/截面力/迭代 norms 全一致。
- 快照 @步 5：JSON **101,811 字符** ↔ 二进制 **47,647 B**（≈ 0.468×）；`roundtrip exact`：`JSON.toJSON()==json`、`binary.saveBinary()==bin`、`binary.toJSON()==json` 均 `true`。
- 瞬态：Newmark + Rayleigh 4 项（含 `rayleighK0`/`rayleighKc` 缓存）与 TRBDF2（parity/历史）各中断 3 步 → 恢复续 3 步，位移/速度/加速度/反力/迭代数均 ≤1e-12（实际 0）；JSON 中 `trbdf2.{valid,parity,dt,prevU,prevV}` 恢复后一致。
- trial/commit：Rust 测试在未提交 trial 状态下快照 → 恢复 → `revert_to_last_commit` / 继续求解，与连续路径一致；材料 committed/trial 字段全量保留。

## 5. 剩余项（M7）

- `ArcLength` / `MinUnbalDispNorm` 积分器、`eigen` 模态、更多材料（`HystereticSM`/`SteelDRC`/`Pinching4`/`BoucWen`/`Concrete04` 等）、recorder 更多类型、`save/restore` 打磨（`save/restore` 打磨原列 M7 优先级 4）。
- save/restore 后续可选：事件/命令重放（与当前状态快照不同）、二进制 payload 压缩（version 2）、recorder 序列化策略、插件状态字节协议（ABI 扩展）。

## 6. 偏差与说明

- 二进制记录负载采用紧凑 JSON（共享 `StateValue` 路由/校验），帧本身为二进制；体积约 0.47× pretty JSON；详见 spec §9。
- `eleLoad` 只保留折算后的等价节点荷载条目（不保留 `bodyForce`/`surfaceLoad` 原始规格），与 `PlainPattern.loads` 既有语义一致。
- `Model.node(tag)` / `Model.element(tag)` 为 M6.5 新增便利方法（恢复后取句柄），d.ts 已声明。
- 未提供 Node-only `saveBinary(path)`（可选；bytes API 已覆盖 Node/浏览器；原生 Rust 有 `save_binary/load_binary`）。
- 独立审查报告归档 `docs/reviews/codex-independent-review-M6.5-2026-12-21.md`（结论：正常路径数值一致，但畸形快照校验缺失 → **1 Blocker / 1 Major / 4 Minor / 1 Nit**；修复 B1 与 M1 后可通过）。本次修订已完成：**B1** 快照恢复阶段全部变长/定长 state 数组、积分点数组、`sectionDeformations/Forces` 行数、Rayleigh 稀疏索引上界/重复/负值、TRBDF2 历史长度、节点与 pattern 数组长度校验（`fromJSON`/`loadBinary` 即返回 `badArgs`，不再续算 trap）；**M1** `DispBeamColumn2D`/`ForceBeamColumn2D` 后续积分点 `sections[1..]` 几何/材料参数必须与 `sections[0]` 一致（否则 `badArgs`），state 独立恢复；**m1** `Steel02.dir ∈ {-1,0,1}`；**m2** `loadBinary` facade 归一化 `Uint8Array`/`ArrayBuffer`/`ArrayBufferView` 并更新 d.ts；**m3** 未知 JSON 字段路径化严格拒绝；**m4** 文档回填（含 wasm 体积来源与 `serde_json` 仅 dev-dependency 说明）；**n1** 12 单元 2+2 步续算与 JS M4 `norms`/反力/应力对比。未 `git add/commit/push/reset`（修订在工作树，待父代理提交）。
