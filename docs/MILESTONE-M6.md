# MILESTONE M6 — 插件体系（Registry · C ABI 动态库 · SDK · WASM 运行时 · 自定义单元 · JS class · 四形态 Gate）

> 日期：2026-12-21 · 状态：**M6 完成（含独立审查修订）**（M6-01 `2e9c061` / M6-02 `0014e0a` /
> M6-03 `38340d0`；M6-01+02+03 整体独立审查结论「0 Blocker / 4 Major / 5 Minor / 3 Nit，修订 4 Major
> 后可通过」→ 4 Major + 5 Minor + 3 Nit 已全部修订并全量复验；审查修订在工作树，随后提交）。
> 规格：[`docs/specs/M6-01-registry-js-materials.md`](specs/M6-01-registry-js-materials.md) ·
> [`docs/specs/M6-02-plugin-abi-dylib-sdk.md`](specs/M6-02-plugin-abi-dylib-sdk.md) ·
> [`docs/specs/M6-03-wasm-plugins-and-gate.md`](specs/M6-03-wasm-plugins-and-gate.md) ·
> 指南：[`docs/plugins.md`](plugins.md) · 用户文档：[`docs/guide/plugins.md`](guide/plugins.md) /
> [`site/guide/plugins.md`](../site/guide/plugins.md) · 计划：[`docs/02-feajs-开发计划.md`](02-feajs-开发计划.md) §3.12 / §M6。
> 后续切片：**M6.5 save / restore 已完成** —— 见 [`docs/MILESTONE-M6.5.md`](MILESTONE-M6.5.md) 与
> [`docs/specs/M6-5-save-restore.md`](specs/M6-5-save-restore.md)。

## 1. 交付总览（提交链）

| 切片 | 内容 | 提交 |
|---|---|---|
| **M6-01** | 实例级 `Registry`（内置材料经 registry 注册）+ `Session.{registry, make_uniaxial, make_nd}` + JS class 单轴材料注册 `fea.registerUniaxialMaterial(name, proto)`（`JsUniaxialMaterial` + thread_local 句柄表）+ 示例 `js_material_damper` | `2e9c061` |
| **M6-02** | `feajs-plugin-abi`（C ABI v1 + C 头 + WASM 常量）· `feajs-plugin-sdk` + `#[feajs_plugin]` 宏（native + wasm32 导出）· `plugins/my-damper`（`MyDamper`）/`plugins/bad-abi`（999）· `feajs-plugin-host`（`libloading` 加载器）· `feajs plugin new` 模板 · Rust Gate（builtin vs dylib ≤1e-14，差 0）+ `tests/golden/M6_four_forms.json` | `0014e0a` |
| **M6-03**（M6 收尾） | WASM 插件运行时 `fea.loadWasmPlugin`（uniaxial + element；SDK `feajs_out_ptr`）· 自定义单元 `plugins/truss2`（`Truss2`）+ 宿主 `JsElement` / `registerPluginElement` / `Session::add_boxed_element` + facade `addElement` 插件分派 · JS Gate 两形态（wasm / JS class vs golden 差 0）· 浏览器 demo 第 5 示例运行时 fetch 插件 + E2E 第 11 项 · `docs/plugins.md` 定稿与文档收尾 | `38340d0` |

## 2. 能力清单

### 2.1 材料 / 单元注册与插件形态

- **A. Rust 内置**：`feajs-materials::builtin_registry()` 登记全部内置单轴材料
  （`Elastic` / `ElasticPP` / `Steel01` / `Steel02` / `Concrete01` / `Concrete02`）与 ND
  `ElasticIsotropic`；`Session::new` 默认装入实例级 `Registry`；`Session::registry()/registry_mut()`、
  `make_uniaxial` / `make_nd`；`MatSpec::Builtin | Custom`。
- **B. 原生动态库（C ABI v1）**：`LoadedPlugin::load(path)` → `install(&mut Registry)`；
  校验描述表/ vtable / 名称 / 重名；不透明材料句柄 `create/destroy/clone` + 12 方法 vtable；
  `PluginUniaxialMaterial`（`Arc<PluginInner>` 保活；`Drop` 调 `destroy`；方法非 0 → `FeaError("other")`）；
  `bad-abi` → `FeaError::AbiMismatch { got: 999, want: 1 }`；`feajs plugin new` 模板（独立 `[workspace]`）。
  **审查修订**：三种表以 `FeajsAbiHeader`（`abi_version: u32, size: usize`，16 B）为公共前缀，宿主
  entry/vtable 与 SDK 宏 `init` 均先 `check_header::<T>` 只读前缀校验，通过后才 `read_unaligned` 复制
  完整结构（短表 `plugins/bad-short-abi` → `AbiMismatch{0,1}`，不越界读）；`init` 失败（返回非 0 或
  回调登记失败）先调用 `shutdown`（若提供）再返回错误；加载时强制校验全部必需函数指针（含 `clone`）
  非空，`clone()` 返回 null 仍 panic（`plugins/bad-clone` 测试锁定 `clone` / `ABI violation` 消息）；
  名称/类型名进程级 intern（同名只泄漏一次；上限 = 不同名称数）。
- **C. WASM 插件**：`fea.loadWasmPlugin(source, opts)`（Node / 浏览器 / Worker 通用）：
  - `source`：URL 字符串 / `URL`（`fetch` + `compileStreaming`，流式失败回退 `arrayBuffer` + `compile`）/
    `Response` / `ArrayBuffer` / `ArrayBufferView`（Node Buffer）/ `WebAssembly.Module`；
  - 校验 `feajs_abi_version() === 1`（否则 `FeaError("abiMismatch")`，`got/want` 消息）；
    只接受 0 imports 自包含模块；坏字节 / 缺导出 / 名称不一致 / manifest 版本不符 → `abiMismatch`；
  - **uniaxial**：读 `feajs_material_name_ptr/len`；proto 方法映射 op 1..8 + `feajs_clone`；
    取值类 op 经 `feajs_out_ptr()` 取静态 `f64` 地址，调用后**重新取 `memory.buffer`** 的 `DataView`
    小端读取；内部句柄存实例 **`Symbol("feajs.plugin.handle")`** 属性（惰性 `feajs_create`；恶意规格
    `{ kind: "MyDamper", __h: 4 }` 无效；`copy_own_props` 另跳过保留键 `__h`/`__proto__`）；自动
    `registerUniaxialMaterial(name, proto)`（`__feajsHasUniaxialMaterial(name)` 已注册则跳过，首次注册为准）；
    返回 `{ name, kind: "uniaxial", materials: [name], abiVersion: 1 }`；
  - **element**：校验 `feajs_elem_nnodes/ndm/ndf = 2/2/2`；创建 bridge 工厂
    （`stiffness(coords) -> 16 f64`、`force(coords, disp) -> 4 f64`、可选 `update/commit/revert/
    revertToStart/clone`）并 `registerPluginElement(name, factory)`（`__feajsHasPluginElement(name)`
    已注册则跳过）；factory 返回非对象或缺 `stiffness`/`force` → `badArgs`；返回
    `{ name, kind: "element", elements: [name], abiVersion: 1 }`；
  - **幂等/缓存**：按 `kind + name + source` 缓存 Promise（URL = `url:<字符串>`；bytes = 长度 + FNV-1a
    内容哈希；Response/Module 不缓存）；重复调用返回同一 `info`（不重复实例化/注册）；并发共享
    in-flight Promise；失败移除缓存允许重试；`manifest.abi_version` 校验先于缓存命中；
  - 宿主 `JsElement: Element`（`type_name/tag/node_tags/num_dof/update/tangent_stiff/resisting_force/
    commit_state/revert_to_last_commit/revert_to_start/has_mass=false/clone_box`；`Send` 安全 id 句柄 +
    thread_local bridge 表，无 `unsafe`）；`clone_box` **优先 bridge.clone()**（校验返回对象带
    `stiffness`/`force`，登记新 id），无/异常/非法则回退重调注册 factory，均失败 panic；
    `Model.__addPluginElement(spec)` 解析 `{ kind, nodes: [Node, Node], ka, kt }`（ndm=2 ndf=2、两不同
    节点、`ka/kt` 有限，否则 `badArgs`）；`Session::next_elem_tag()` +
    `Session::add_boxed_element(Box<dyn Element>)`；facade `Model.addElement` 对已注册插件 kind 分派
    `__addPluginElement`；d.ts `PluginElement`。
- **D. JS class**：`registerUniaxialMaterial(name, proto)`（必需 5 方法 + 可选 `getStrain/initialTangent/
  revertToStart/clone`；`Object.create(proto)` + 规格自有属性浅拷贝（跳过 `kind` 及保留键 `__h`/`__proto__`）；
  状态在实例自有属性；异常 → `FeaError("other")`；clone 缺省浅拷贝兜底；重名/覆盖内置/缺方法 → `badArgs`）。

### 2.2 示例插件与产物

| 插件 | 类型 | 实现 | 产物 / 大小 |
|---|---|---|---|
| `plugins/my-damper` | uniaxial（BoucWen-like `MyDamper`，常量 `K0=100, ALPHA=0.05, A=1.0, BETA=0.5`） | `#[feajs_plugin]` + wasm32 8 导出 | native `my_damper.dll`；wasm `my_damper.wasm` **41,992 B**（0 imports）+ `manifest.json` |
| `plugins/truss2` | element（2 节点 2D 线性弹簧 `Truss2`：轴向 `ka` + 横向 `kt`；`A = ka e eᵀ + kt t tᵀ`，`K=[[A,−A],[−A,A]]`，`f = ka(e·u_rel)e + kt(t·u_rel)t`） | 手写 `extern "C"` 导出（`feajs_elem_nnodes/ndm/ndf/name_ptr/name_len/stiffness/force` + `feajs_abi_version`） | wasm `truss2.wasm` **1,623 B**（0 imports）+ `manifest.json` |
| `plugins/bad-abi` | 测试（ABI 不匹配） | native `feajs_plugin_entry` 返回 `abi_version = 999`；wasm32 `feajs_abi_version() -> 999` | native `bad_abi.dll`；wasm `bad_abi.wasm` **146 B** |
| `plugins/bad-short-abi`（审查修订新增） | 测试（短 ABI 表前缀校验） | native `feajs_plugin_entry` 返回 16 B 短表 `FeajsAbiHeader { abi_version: 1, size: 8 }`（强转 `*const FeajsPluginV1`） | native `bad_short_abi.dll` |
| `plugins/bad-clone`（审查修订新增） | 测试（坏 `clone`） | native 注册 `BadClone`：vtable 全非空但 `clone` 返回 null → 加载成功、`clone_box` panic | native `bad_clone.dll` |

Web 静态产物（`pnpm build:plugins` 生成并入库）：`apps/web/public/plugins/my-damper/{plugin.wasm,
manifest.json}`（41,992 B / 137 B）、`apps/web/public/plugins/truss2/{plugin.wasm,manifest.json}`
（1,623 B / 184 B）；Node 测试资产 `tests/assets/plugins/bad-abi.wasm`（146 B）。

### 2.3 SDK（`feajs-plugin-sdk` / `#[feajs_plugin]`）

- `PluginUniaxial: Clone + Send + 'static`（`new_default / set_trial_strain / strain / stress / tangent /
  initial_tangent / commit_state / revert_to_last_commit / revert_to_start`）。
- `#[feajs_plugin(name = "...", plugin = "...")]`：native 生成 `feajs_plugin_entry` + 静态
  `FeajsPluginV1` / `FeajsUniaxialVtable` + 包装函数；wasm32 生成 `feajs_abi_version` /
  `feajs_material_name_ptr` / `feajs_material_name_len` / `feajs_create` / `feajs_call` / `feajs_clone` /
  `feajs_destroy` / **`feajs_out_ptr`（M6-03 追加）**。
- `feajs-plugin-abi` 增加 `FEAJS_WASM_EXPORT_OUT_PTR = "feajs_out_ptr"`，C 头 `feajs_plugin.h`
  同步（导出注释行 + 宏；M6-02 spec §2.4 更新）。**审查修订**：新增 `FeajsAbiHeader` +
  `AbiHeaderError` + `check_header::<T>`（C 头同步 `FeajsAbiHeader` 与前置校验契约）；宏 `init`
  先 `check_header::<FeajsHostApi>` 再 `read_unaligned` 完整 host 表。

### 2.4 浏览器 demo（`apps/web`）

- 示例库 **5 个**：Example 1.1 / 3.1 / 3.3 / 6.1 + 第 5 个「WASM 插件 · MyDamper 悬臂梁」
  （`src/examples/example_plugin.js`）：Worker 内 `await fea.loadWasmPlugin("/plugins/my-damper/plugin.wasm",
  { manifest })`，建 Gate 同款悬臂梁，10 步 `DisplacementControl`，返回 2 节点 / 1 beam / 11 帧 /
  `summary.extra`（`插件: MyDamper（uniaxial，ABI v1）`、`插件来源: /plugins/my-damper/plugin.wasm` 等）/
  `logs`（`loaded wasm plugin MyDamper (abi 1) ...`）。
- E2E：**11 tests**（原 10 项保持通过；第 1 项更新为 5 个示例；新增第 11 项：页面 ready 后清空记录，
  `page.on("response")` 断言点击 Run 后 `/plugins/my-damper/plugin.wasm` 请求为 `resourceType=fetch` /
  `method=GET` / `status=200` / `response.ok()`、`status ok`、summary 含 `MyDamper` / `plugin.wasm`、
  `framesRendered` 增长、**同一常驻 Worker 连续第二次 Run 仍 ok / 数值一致 / 无新增插件 fetch**；
  默认截图 `apps/web/test-results/m6-plugin.png`，不入库）。
- `apps/web/scripts/ensure-fea-dist.mjs` 增加插件静态产物检查（缺失提示 `pnpm build:plugins`）。

## 3. 四形态 Gate（同一 `MyDamper` → 同一悬臂梁）

模型（`tests/golden/M6_four_forms.json`，M6-02 生成，只读）：`ndm=2, ndf=3`；节点 1 `(0,0)` 固定
`[0,1,2]`、节点 2 `(100,0)`；`FiberSection2D` + `RectPatch y∈[-1,1], z∈[-0.5,0.5], ny=4, nz=1`；
`DispBeamColumn2D` + `Lobatto 5`；`Plain` 参考荷载节点 2 `[0,1,0]`；`DisplacementControl` 节点 2 `uy`
每步 `+0.5` × 10 步；`NewtonRaphson { tol: 1e-9, max_iter: 30 }`；容差 `rtol=atol=1e-14`。

| 形态 | 对照 | 最大绝对差 | 来源 |
|---|---|---|---|
| (a) Rust 内置 `MyDamperRef` | golden | **`0e0`** | M6-02 `crates/feajs-plugin-host/tests/four_forms.rs` |
| (b) 原生 dylib `plugins/my-damper` | builtin / golden | **`0e0`** / `0e0` | M6-02 同上 |
| (c) WASM 插件 `my-damper.wasm`（kind `MyDamper`） | golden | **`0e0`** | M6-03 `tests/js/m6_four_forms.test.ts` |
| (d) JS class `MyDamperJs`（同公式 proto） | golden | **`0e0`** | M6-03 同上 |
| wasm vs JS class（直接比较） | — | **`0e0`** | M6-03 同上 |

- 每一步 `iterations = [2, 2, 2, 2, 2, 2, 2, 2, 2, 2]`；`u_final = [0, 0, 0, -9.196640101745747e-19, 5.0,
  0.07499828576360193]`；`t_final = 9.373071549714626e-4`（四形态一致）。
- 结论：**同公式四形态位级一致**（差 0，≤1e-14）；`MyDamperJs` 仅用于同进程避免与 wasm 注册名
  `MyDamper` 重名。
- 容差口径：golden 记 `rtol = atol = 1e-14`；Rust 断言 `atol + rtol·max(|a|,|b|)`，JS 断言更严格的
  绝对差 `max|a−b| ≤ 1e-14`（不放大相对容差）；实测差全为 `0e0`。

## 4. 测试与验证数字（最终实测，2026-12-21）

| 项 | 结果 |
|---|---|
| Rust 测试 `cargo test --workspace` | **334 passed / 0 failed / 2 ignored**（M6-02 324 + `plugins/truss2` 4 + 审查修订 6；ignored = 既有 doctest + CLI 模板真实构建冒烟） |
| CLI 模板冒烟 `cargo test -p feajs-cli --test cli -- --ignored` | **1 passed**（18.0 s；生成到 `plugins/_cli_smoke_tmp_<pid>` → `cargo build --manifest-path ...` → 自动清理，无残留） |
| `cargo fmt --all -- --check` | ✓ |
| `cargo clippy --workspace --all-targets -- -D warnings` | ✓（含 `plugins/{truss2,bad-abi,bad-short-abi,bad-clone}`） |
| JS 测试 `pnpm test` | **28 files / 176 tests passed**（审查修订 +4：`__h` 注入、bytes/URL 幂等、truss2 重复加载） |
| examples `node examples/*.js` | **26/26** |
| goldens | **21**（含 `M6_four_forms.json`，未改） |
| 宿主体积 `pnpm --filter feajs-web check:budget` | wasm-web / wasm-node raw **1,056,805 B**（1.01 MiB）· Node zlib gzip-9 **372,565 B**（≤1,572,864 / ≤512,000 ✓；较审查前 1,056,182 / 371,973 增 623 / 592 B，`__feajsHasUniaxialMaterial` 导出） |
| 插件 wasm 大小 | `my-damper` **41,992 B** · `truss2` **1,623 B** · `bad-abi` **146 B**（0 imports；重建后不变） |
| 审查修订回归实验 | `__h=0/4/8/1053072` 与无 `__h` 完全一致（K `[100,-100,0]`、轴力 `0.9952736318407962`）；`example_plugin.js` 同进程连续两次均 `ok=true`（10 步 / 每步 2 迭代 / `uy=5.000000` / `rz=0.07499829` / `t=9.373072e-4`） |
| Web 构建 `pnpm --filter feajs-web build` | ✓（静态插件复制到 `dist/plugins/...`） |
| E2E `pnpm --filter feajs-web test:e2e` | **11 passed / 0 failed**（3.2 min；默认 msedge + SwiftShader） |
| 文档站 `pnpm docs:build` | ✓ |
| `site/` 内部词检查 | `grep -rn "codex\|审查\|M[0-9]-" site --include=*.md` 空 |

## 5. 已知缺口与后续

- **M6 明确限制**：WASM uniaxial 单材料 per `.wasm`；element 运行时仅 2 节点 2D `ndm=ndf=2`（`Truss2`
  示例约定）；WASM uniaxial 句柄不自动 `feajs_destroy`（实例生命周期内保留，见 M6-03 spec §2.3/§8）；
  插件材料无参数（默认常量）；原生线程安全契约（同句柄不并发）；WASM 只接受 0 imports 模块；
  `JsElement` 无质量 / 无 `axialForce/basicForce/sectionForce/stress/strain` / 不支持 `eleLoad`；
  `clone_box` 失败 panic。
- **未做 / 留后续**：元素/截面注册表、ND 材料插件、带参数插件 ABI、插件显式释放/热重载、多材料打包；
  `docs/images/m6-plugin.png` 未生成（默认截图写 `apps/web/test-results/m6-plugin.png`，gitignore）。
- **独立审查与修订**：M6-01+02+03 整体独立审查（`docs/reviews/` 报告由父代理归档）结论
  **0 Blocker / 4 Major / 5 Minor / 3 Nit，修订 4 Major 后可通过**。已全部修订并全量复验：
  - **Major 1** ABI 前置解引用 UB → `FeajsAbiHeader` + `check_header::<T>`（宿主 entry/vtable + SDK 宏
    `init` 先读 16 B 前缀）；新 `plugins/bad-short-abi`（`abi_version=1,size=8`）→ `AbiMismatch{0,1}`，
    `bad-abi` 仍 `got=999`；C 头/spec/docs 同步。
  - **Major 2** CLI 模板可构建性 → 模板 `Cargo.toml` 加独立 `[workspace]`，统一为
    `cargo build --manifest-path plugins/<name>/Cargo.toml`；CLI/README/spec/docs 同步；`#[ignore]`
    真实构建冒烟（`--ignored` 实跑 1 passed，无残留临时目录）。
  - **Major 3** WASM 句柄 `__h` 注入 → 内部句柄改 `Symbol("feajs.plugin.handle")`；`copy_own_props`
    跳过 `__h`/`__proto__`；回归：`__h=0/4/8/1053072` 与无 `__h` 逐位一致。
  - **Major 4** 示例 5 二次运行 → `loadWasmPlugin` 按 `kind+name+source` 缓存 Promise + wasm 导出
    `__feajsHasUniaxialMaterial`（element 复用 `__feajsHasPluginElement`）幂等跳过注册；Node 测试
    bytes/URL 重复加载（同一 info、数值一致、URL 只 fetch 一次）；E2E 同一 Worker 连续 Run 两次均 ok
    且无第二次插件 fetch。
  - **Minor 1–5** `init` 失败路径调 `shutdown`；加载期强制校验含 `clone` 的必需函数指针 +
    `plugins/bad-clone` panic 测试；`JsElement::clone_box` 优先 bridge.clone() 后回退 factory（factory
    缺方法/非对象 → `badArgs`）；名称进程级 intern；README/docs/00/M6-01/02/03/plugins 状态回填。
  - **Nit 1–3** 容差口径注明（JS 绝对差更严格）；E2E 请求/响应断言（ready 后清空、fetch/GET/200/ok、
    点击后）；防御性测试（短 ABI、`__h`、二次运行、坏 clone）。
  - **偏差**：`docs/images/m6-plugin.png` 未重新生成（默认 E2E 截图仍写 `apps/web/test-results/`）；
    `JsElement::clone_box` 无公开 JS 触发入口（M6 无模型克隆 API），协议实现与文档同步、`Truss2` 无状态
    由现有 E2E/单测覆盖，未新增 wasm-bindgen 测试；`plugins/bad-short-abi` / `bad-clone` 仅 native。
- **提交**：M6-01 `2e9c061` → M6-02 `0014e0a` → M6-03 `38340d0`；本次审查修订在工作树
  （未 `git add/commit/push/reset`），留待父代理验收后提交。
- **下一步**：**M6.5 save / restore**（二进制快照 = `(type_name, tag, state_bytes)` + registry 反序列化；
  `model.saveBinary / Model.loadBinary`，插件材料序列化契约待定）→ **M7 扩展 backlog**
  （`ArcLength` / eigen / 更多材料/单元/算法）。
