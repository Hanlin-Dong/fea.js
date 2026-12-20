# MILESTONE M6 — 插件体系（Registry · C ABI 动态库 · SDK · WASM 运行时 · 自定义单元 · JS class · 四形态 Gate）

> 日期：2026-12-21 · 状态：**M6 完成**（M6-01 / M6-02 / M6-03 全部实现；M6-03 改动在
> 工作树，待父代理验收后提交；独立审查待父代理安排）。
> 规格：[`docs/specs/M6-01-registry-js-materials.md`](specs/M6-01-registry-js-materials.md) ·
> [`docs/specs/M6-02-plugin-abi-dylib-sdk.md`](specs/M6-02-plugin-abi-dylib-sdk.md) ·
> [`docs/specs/M6-03-wasm-plugins-and-gate.md`](specs/M6-03-wasm-plugins-and-gate.md) ·
> 指南：[`docs/plugins.md`](plugins.md) · 用户文档：[`docs/guide/plugins.md`](guide/plugins.md) /
> [`site/guide/plugins.md`](../site/guide/plugins.md) · 计划：[`docs/02-feajs-开发计划.md`](02-feajs-开发计划.md) §3.12 / §M6。

## 1. 交付总览（提交链）

| 切片 | 内容 | 提交 |
|---|---|---|
| **M6-01** | 实例级 `Registry`（内置材料经 registry 注册）+ `Session.{registry, make_uniaxial, make_nd}` + JS class 单轴材料注册 `fea.registerUniaxialMaterial(name, proto)`（`JsUniaxialMaterial` + thread_local 句柄表）+ 示例 `js_material_damper` | `2e9c061` |
| **M6-02** | `feajs-plugin-abi`（C ABI v1 + C 头 + WASM 常量）· `feajs-plugin-sdk` + `#[feajs_plugin]` 宏（native + wasm32 导出）· `plugins/my-damper`（`MyDamper`）/`plugins/bad-abi`（999）· `feajs-plugin-host`（`libloading` 加载器）· `feajs plugin new` 模板 · Rust Gate（builtin vs dylib ≤1e-14，差 0）+ `tests/golden/M6_four_forms.json` | `0014e0a` |
| **M6-03**（本切片，M6 收尾） | WASM 插件运行时 `fea.loadWasmPlugin`（uniaxial + element；SDK `feajs_out_ptr`）· 自定义单元 `plugins/truss2`（`Truss2`）+ 宿主 `JsElement` / `registerPluginElement` / `Session::add_boxed_element` + facade `addElement` 插件分派 · JS Gate 两形态（wasm / JS class vs golden 差 0）· 浏览器 demo 第 5 示例运行时 fetch 插件 + E2E 第 11 项 · `docs/plugins.md` 定稿与文档收尾 | 本切片改动（待父代理验收后提交） |

## 2. 能力清单

### 2.1 材料 / 单元注册与插件形态

- **A. Rust 内置**：`feajs-materials::builtin_registry()` 登记全部内置单轴材料
  （`Elastic` / `ElasticPP` / `Steel01` / `Steel02` / `Concrete01` / `Concrete02`）与 ND
  `ElasticIsotropic`；`Session::new` 默认装入实例级 `Registry`；`Session::registry()/registry_mut()`、
  `make_uniaxial` / `make_nd`；`MatSpec::Builtin | Custom`。
- **B. 原生动态库（C ABI v1）**：`LoadedPlugin::load(path)` → `install(&mut Registry)`；
  校验描述表/ vtable / 名称 / 重名；不透明材料句柄 `create/destroy/clone` + 12 方法 vtable；
  `PluginUniaxialMaterial`（`Arc<PluginInner>` 保活；`Drop` 调 `destroy`；方法非 0 → `FeaError("other")`）；
  `bad-abi` → `FeaError::AbiMismatch { got: 999, want: 1 }`；`feajs plugin new` 模板。
- **C. WASM 插件**：`fea.loadWasmPlugin(source, opts)`（Node / 浏览器 / Worker 通用）：
  - `source`：URL 字符串 / `URL`（`fetch` + `compileStreaming`，流式失败回退 `arrayBuffer` + `compile`）/
    `Response` / `ArrayBuffer` / `ArrayBufferView`（Node Buffer）/ `WebAssembly.Module`；
  - 校验 `feajs_abi_version() === 1`（否则 `FeaError("abiMismatch")`，`got/want` 消息）；
    只接受 0 imports 自包含模块；坏字节 / 缺导出 / 名称不一致 / manifest 版本不符 → `abiMismatch`；
  - **uniaxial**：读 `feajs_material_name_ptr/len`；proto 方法映射 op 1..8 + `feajs_clone`；
    取值类 op 经 `feajs_out_ptr()` 取静态 `f64` 地址，调用后**重新取 `memory.buffer`** 的 `DataView`
    小端读取；`__h` 惰性 `feajs_create`；自动 `registerUniaxialMaterial(name, proto)`；
    返回 `{ name, kind: "uniaxial", materials: [name], abiVersion: 1 }`；
  - **element**：校验 `feajs_elem_nnodes/ndm/ndf = 2/2/2`；创建 bridge 工厂
    （`stiffness(coords) -> 16 f64`、`force(coords, disp) -> 4 f64`、可选 `update/commit/revert/
    revertToStart/clone`）并 `registerPluginElement(name, factory)`；返回
    `{ name, kind: "element", elements: [name], abiVersion: 1 }`；
  - 宿主 `JsElement: Element`（`type_name/tag/node_tags/num_dof/update/tangent_stiff/resisting_force/
    commit_state/revert_to_last_commit/revert_to_start/has_mass=false/clone_box`；`Send` 安全 id 句柄 +
    thread_local bridge 表，无 `unsafe`）；`Model.__addPluginElement(spec)` 解析
    `{ kind, nodes: [Node, Node], ka, kt }`（ndm=2 ndf=2、两不同节点、`ka/kt` 有限，否则 `badArgs`）；
    `Session::next_elem_tag()` + `Session::add_boxed_element(Box<dyn Element>)`；
    facade `Model.addElement` 对已注册插件 kind 分派 `__addPluginElement`；d.ts `PluginElement`。
- **D. JS class**：`registerUniaxialMaterial(name, proto)`（必需 5 方法 + 可选 `getStrain/initialTangent/
  revertToStart/clone`；`Object.create(proto)` + 规格自有属性浅拷贝；状态在实例自有属性；异常 →
  `FeaError("other")`；clone 缺省浅拷贝兜底；重名/覆盖内置/缺方法 → `badArgs`）。

### 2.2 示例插件与产物

| 插件 | 类型 | 实现 | 产物 / 大小 |
|---|---|---|---|
| `plugins/my-damper` | uniaxial（BoucWen-like `MyDamper`，常量 `K0=100, ALPHA=0.05, A=1.0, BETA=0.5`） | `#[feajs_plugin]` + wasm32 8 导出 | native `my_damper.dll`；wasm `my_damper.wasm` **41,992 B**（0 imports）+ `manifest.json` |
| `plugins/truss2` | element（2 节点 2D 线性弹簧 `Truss2`：轴向 `ka` + 横向 `kt`；`A = ka e eᵀ + kt t tᵀ`，`K=[[A,−A],[−A,A]]`，`f = ka(e·u_rel)e + kt(t·u_rel)t`） | 手写 `extern "C"` 导出（`feajs_elem_nnodes/ndm/ndf/name_ptr/name_len/stiffness/force` + `feajs_abi_version`） | wasm `truss2.wasm` **1,623 B**（0 imports）+ `manifest.json` |
| `plugins/bad-abi` | 测试（ABI 不匹配） | native `feajs_plugin_entry` 返回 `abi_version = 999`；wasm32 `feajs_abi_version() -> 999` | native `bad_abi.dll`；wasm `bad_abi.wasm` **146 B** |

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
  同步（导出注释行 + 宏；M6-02 spec §2.4 更新）。

### 2.4 浏览器 demo（`apps/web`）

- 示例库 **5 个**：Example 1.1 / 3.1 / 3.3 / 6.1 + 第 5 个「WASM 插件 · MyDamper 悬臂梁」
  （`src/examples/example_plugin.js`）：Worker 内 `await fea.loadWasmPlugin("/plugins/my-damper/plugin.wasm",
  { manifest })`，建 Gate 同款悬臂梁，10 步 `DisplacementControl`，返回 2 节点 / 1 beam / 11 帧 /
  `summary.extra`（`插件: MyDamper（uniaxial，ABI v1）`、`插件来源: /plugins/my-damper/plugin.wasm` 等）/
  `logs`（`loaded wasm plugin MyDamper (abi 1) ...`）。
- E2E：**11 tests**（原 10 项保持通过；第 1 项更新为 5 个示例；新增第 11 项断言 `page.on("request")`
  捕获 `/plugins/my-damper/plugin.wasm`、`status ok`、summary 含 `MyDamper` / `plugin.wasm`、`framesRendered`
  增长；默认截图 `apps/web/test-results/m6-plugin.png`，不入库）。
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

## 4. 测试与验证数字（最终实测，2026-12-21）

| 项 | 结果 |
|---|---|
| Rust 测试 `cargo test --workspace` | **328 passed / 0 failed**（M6-02 324 + `plugins/truss2` 4；1 ignored 为既有 doctest） |
| `cargo fmt --all -- --check` | ✓ |
| `cargo clippy --workspace --all-targets -- -D warnings` | ✓（含 `plugins/truss2`、`bad-abi` wasm32 cfg） |
| JS 测试 `pnpm test` | **28 files / 172 tests passed**（M6-02 26/162 + `m6_wasm_plugin.test.ts` 7 + `m6_four_forms.test.ts` 3） |
| examples `node examples/*.js` | **26/26** |
| goldens | **21**（含 `M6_four_forms.json`，未改） |
| 宿主体积 `pnpm --filter feajs-web check:budget` | wasm-web / wasm-node raw **1,056,182 B**（1.01 MiB）· Node zlib gzip-9 **371,973 B**（≤1,572,864 / ≤512,000 ✓；较 M6-02 的 1,032,464 / 364,232 增 23,718 / 7,741 B） |
| 插件 wasm 大小 | `my-damper` **41,992 B** · `truss2` **1,623 B** · `bad-abi` **146 B**（0 imports） |
| Web 构建 `pnpm --filter feajs-web build` | ✓（静态插件复制到 `dist/plugins/...`） |
| E2E `pnpm --filter feajs-web test:e2e` | **11 passed / 0 failed**（3.1 min；默认 msedge + SwiftShader） |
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
- **独立审查**：M6-03 未运行 codex 独立审查（待父代理安排；审查后回填本文件与 `docs/00` §3i）。
- **提交**：M6-03 工作树改动（未 `git add/commit/push/reset`）待父代理验收后提交。
- **下一步**：**M6.5 save / restore**（二进制快照 = `(type_name, tag, state_bytes)` + registry 反序列化；
  `model.saveBinary / Model.loadBinary`，插件材料序列化契约待定）→ **M7 扩展 backlog**
  （`ArcLength` / eigen / 更多材料/单元/算法）。
