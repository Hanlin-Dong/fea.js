# M6-03 · WASM 插件运行时（`loadWasmPlugin`）+ 自定义单元 `plugins/truss2` + 四形态 Gate（wasm / JS class）+ 浏览器运行时 fetch 插件

> 状态：已实现 + 独立审查修订（M6 收尾切片；提交 `38340d0`；独立审查结论
> 「0 Blocker / 4 Major / 5 Minor / 3 Nit，修订 4 Major 后可通过」→ 修订已全部落地，
> 审查修订随后的提交）。
> 范围：`feajs-plugin-sdk-macros` / `feajs-plugin-abi`（`feajs_out_ptr`）· `plugins/truss2`（自定义单元 wasm 插件）·
> `plugins/bad-abi`（wasm32 导出）· `feajs-api`（`Session::next_elem_tag` / `add_boxed_element`）·
> `feajs-wasm`（`js_element.rs`：`registerPluginElement` / `JsElement` / `Model.__addPluginElement`）·
> `packages/fea.js` facade（`loadWasmPlugin` + `addElement` 插件分派 + d.ts）· `scripts/build-plugins.mjs` 与产物 ·
> `tests/js/m6_wasm_plugin.test.ts` · `tests/js/m6_four_forms.test.ts` ·
> `apps/web` 第 5 个示例（运行时 fetch 插件）与第 11 个 E2E · `docs/plugins.md` 定稿与文档收尾。

## 1. 目标与非目标

**目标**

1. WASM 插件运行时 `fea.loadWasmPlugin(source, opts)`（Node / 浏览器 / Worker 通用）：
   - 加载 `.wasm`（URL `fetch` + `WebAssembly.compileStreaming`，失败回退 `arrayBuffer` + `compile`；
     `ArrayBuffer` / `ArrayBufferView` / `Response` / `WebAssembly.Module`）；**0 imports** 自包含模块；
   - 校验 `feajs_abi_version() === 1`，否则 `FeaError`（`name = "FeaError"`、`code = "abiMismatch"`，
     消息 `plugin ABI mismatch: got <got>, want 1`）；
   - **uniaxial**：读 `feajs_material_name_ptr/len`（UTF-8）与 manifest/`opts.name` 一致性校验，
     构造共享原型对象（内部句柄存 `Symbol("feajs.plugin.handle")` 实例属性、惰性 `feajs_create`；
     取值类 op 经 `feajs_out_ptr()` 取可写静态 `f64` 地址、`feajs_call(..., out)` 后**每次重新取
     `memory.buffer`** 用 `DataView.getFloat64(out, true)` 读取），注册进
     `registerUniaxialMaterial(name, proto)`（同名已注册则跳过注册、幂等返回 info）；返回
     `{ name, kind: "uniaxial", materials: [name], abiVersion: 1 }`；
   - **element**：校验 `feajs_elem_nnodes/ndm/ndf = 2/2/2` 与 `feajs_elem_stiffness/force` 导出，
     创建 bridge 工厂并 `registerPluginElement(name, factory)`；返回 `{ name, kind: "element",
     elements: [name], abiVersion: 1 }`；之后 `m.addElement({ kind, nodes: [i, j], ka, kt })` 可用。
2. SDK wasm 导出追加 `feajs_out_ptr() -> *mut f64`（静态 `f64` 输出单元；Rust 2021 用 `&raw mut`），
   同步 `feajs-plugin-abi` 常量 `FEAJS_WASM_EXPORT_OUT_PTR` 与 C 头/文档。
3. `plugins/truss2`：ws member cdylib，2 节点 2D（`ndm=2, ndf=2`）线性弹簧单元 `Truss2`
   （轴向 `ka` + 横向 `kt`）；wasm 导出 `feajs_abi_version / feajs_elem_nnodes / feajs_elem_ndm /
   feajs_elem_ndf / feajs_elem_name_ptr / feajs_elem_name_len / feajs_elem_stiffness /
   feajs_elem_force`；manifest.json。
4. 宿主 `feajs-wasm`：`registerPluginElement(kind, factory)` / `__feajsHasPluginElement(kind)` /
   `Model.__addPluginElement(spec)`；`JsElement` 实现 `Element`（thread_local bridge 表 + `u32` id，
   `Send` 安全无 `unsafe`）；`feajs-api` 最小 API：`Session::next_elem_tag()` +
   `Session::add_boxed_element(Box<dyn Element>)`；facade `Model.addElement` 分派对已注册插件 kind。
5. 四形态 Gate 的 JS 两形态（复用 M6-02 的 `tests/golden/M6_four_forms.json`，只读）：
   wasm 形态（kind `MyDamper`）与 JS class 形态（`registerUniaxialMaterial("MyDamperJs", ...)`，同公式）
   对照 golden；实测最大绝对差均为 `0e0`（≤1e-14；与 M6-02 builtin/dylib 的 `0e0` 合并为四形态位级一致）。
6. 浏览器 demo 运行时 fetch 插件：`apps/web/public/plugins/{my-damper,truss2}/{plugin.wasm,manifest.json}`
   （由 `scripts/build-plugins.mjs` 构建并复制）；`apps/web/src/examples/example_plugin.js` 第 5 个示例；
   E2E 第 11 项断言页面 ready 后清空记录、点击 Run 后发生 `/plugins/my-damper/plugin.wasm` 的
   `resourceType=fetch` / HTTP 200 / `response.ok()` 请求、运行 ok、`framesRendered` 增长；并在**同一
   常驻 Worker 连续第二次 Run** 仍 ok（缓存命中、无新增插件 fetch）。
7. 文档：`docs/plugins.md` 定稿、本 spec、`docs/MILESTONE-M6.md`、`docs/00` §3i 全勾 + 头部状态、
   `README.md`、用户文档 `docs/guide/plugins.md` + `site/guide/plugins.md` + 侧栏 + 链接、`apps/web/README.md`。

**非目标（本切片不做）**

- 多材料 / 多单元插件的单 `.wasm` 打包（ABI v1 一个 wasm 导出 1 个单轴材料名、1 个单元名；
  manifest 列出多项 → `badArgs`，见 §2.4）。
- 单元插件通用协议标准化（`truss2` 的 `feajs_elem_*` 为示例约定；宿主 `JsElement` 的 bridge 协议是通用
  的 `stiffness/force/update/commit/revert/revertToStart/clone`，但只有 wasm 加载器 `Truss2` 工厂与
  `addElement` 参数 `ka/kt` 适配）。
- 带参数插件材料（C ABI v1 `create()` 无参数；`my-damper` 用插件内常量）、ND / 截面 / 积分器 / 算法插件、
  元素/截面注册表（M6 第二批）、热重载/卸载、跨线程 wasm。
- 插件句柄自动销毁（`feajs_destroy` 不随 JS GC 调用；见 §2.5 诚实说明）。
- `site/` 截图生成（`docs/images/m6-plugin.png` 未生成；默认截图写 `apps/web/test-results/m6-plugin.png`，不入库）。

## 2. WASM 插件运行时（facade `loadWasmPlugin`）

代码位置：`packages/fea.js/scripts/build.mjs` 的共享 `fixShim` 模板（Node 入口 `dist/index.js` 与浏览器入口
`dist/fea.js` 同构；`wasm` 命名空间在 Node 为 `./wasm-node/feajs_wasm.js`、浏览器为
`./wasm-web/feajs_wasm.js`）。`dist/index.d.ts` 同步声明 `loadWasmPlugin`、`WasmPluginManifest`、
`WasmPluginInfo`、`PluginElement`，并把 `PluginElement` 加入 `Model.addElement` 联合类型。

### 2.1 `feajs_out_ptr`（SDK wasm 导出追加）

- `feajs-plugin-sdk-macros` wasm32 段生成 `static mut __FEAJS_WASM_OUT_<Ident>: f64 = 0.0` 与
  `#[no_mangle] pub extern "C" fn feajs_out_ptr() -> *mut f64 { &raw mut __FEAJS_WASM_OUT_<Ident> }`
  （Rust 2021：`&raw mut` 不创建 `&mut static mut` 引用）。
- `feajs-plugin-abi` 增加 `FEAJS_WASM_EXPORT_OUT_PTR = "feajs_out_ptr"`（单测断言 + C 头
  `FEAJS_WASM_EXPORT_OUT_PTR` 宏与导出注释行）。ABI 版本仍为 `1`（追加导出；旧 wasm 缺该导出时
  JS 加载器报 `abiMismatch`「missing required wasm export "feajs_out_ptr"」）。
- 读取约定：JS 每次调用前 `const outPtr = outPtrFn() >>> 0`；`exp.feajs_call(h, op, a0, a1, outPtr)`；
  调用后 `const dv = new DataView(exp.memory.buffer)`（**重新取 `memory.buffer`**，防 `feajs_call` 触发
  `memory.grow` 使旧 `DataView` 失效）；`dv.getFloat64(outPtr, true)`（wasm little-endian）。

### 2.2 `loadWasmPlugin(source, opts)`

```ts
loadWasmPlugin(
  source: string | URL | Response | WebAssembly.Module | ArrayBuffer | ArrayBufferView,
  opts?: { manifest?: WasmPluginManifest; manifestUrl?: string; name?: string; kind?: "uniaxial" | "element" },
): Promise<WasmPluginInfo>
```

**source 解析**

| source | 行为 |
|---|---|
| `string` / `URL` | `fetch` → 优先 `WebAssembly.compileStreaming(resp.clone())`（MIME 不对/环境不支持则忽略该错误）→ 回退 `resp.arrayBuffer()` + `WebAssembly.compile`；HTTP 非 ok → `FeaError("io")` |
| `Response` | `arrayBuffer()` + `compile`（读取失败 `io`） |
| `ArrayBuffer` / `ArrayBufferView`（含 Node `Buffer`） | `new Uint8Array(...)` + `compile` |
| `WebAssembly.Module` | 直接使用 |
| 其它 | `FeaError("badArgs")` |

编译失败（坏字节 / 非法模块）→ `FeaError("abiMismatch")`，消息含 `invalid wasm plugin ...` 与底层
`WebAssembly.compile` 错误；`WebAssembly.Module.imports(mod).length > 0` → `FeaError("abiMismatch")`
（`wasm plugin declares N import(s); only self-contained plugins (0 imports) are supported`）；实例化失败
（LinkError 等）→ `abiMismatch`。

**`opts` 校验**：`opts` 可缺省 / `null`；允许键仅 `manifest / manifestUrl / name / kind`（未知键 →
`badArgs`）；`manifest` 必须是非数组对象；`manifestUrl` 字符串（`manifest` 缺省时 fetch 并 `resp.json()`，
解析失败 `badArgs`，fetch 失败 `io`）；`name` 非空字符串；`kind ∈ {"uniaxial","element"}`。
`manifest.kind` 若给出必须同集合，且与 `opts.kind` 冲突 → `badArgs`；最终 kind 缺省 `uniaxial`。
`manifest.abi_version` 若给出：必须为数字且 === 1，否则 `abiMismatch`（非数字 `badArgs`）。

**ABI 校验**：`__pluginCheckAbi(exp)` 先要求导出函数 `feajs_abi_version`（缺失 → `abiMismatch`），
调用结果必须严格 `=== 1`，否则 `FeaError("abiMismatch")`，消息 `plugin ABI mismatch: got <got>, want 1`。

### 2.3 uniaxial 路径（`__pluginLoadUniaxial`）

必需导出：`feajs_create` · `feajs_call` · `feajs_clone` · `feajs_destroy` · `feajs_material_name_ptr` ·
`feajs_material_name_len` · `feajs_out_ptr`（缺失 → `abiMismatch`，消息含缺失导出名）。

1. **材料名**：`ptr = feajs_material_name_ptr() >>> 0`、`len = feajs_material_name_len() >>> 0`，
   `new Uint8Array(exp.memory.buffer, ptr, len)` → `new TextDecoder("utf-8", { fatal: true }).decode(...)`；
   非法 UTF-8 / 越界 / 空名 → `abiMismatch`。
2. **manifest/opts 名称**：
   - `manifest.materials` 缺省/空 → 无请求名；长度 > 1 → `badArgs`（ABI v1 单材料）；
     长度 1 时校验对象、`kind` 缺省/`"uniaxial"`、`name` 非空字符串；
   - `opts.name` 与 manifest 材料名冲突 → `badArgs`；否则 `opts.name` 覆盖；
   - 请求名（若给出）与插件导出名 **必须一致**，否则 `FeaError("abiMismatch")`：消息
     `plugin ABI mismatch: exported material name "X" does not match requested name "Y"`；
   - 最终 `name = 请求名 ?? 导出名`。
3. **proto**（普通对象，方法以 `this = 实例` 调用；内部句柄存 `Symbol("feajs.plugin.handle")`，惰性创建）：

   | 方法 | 行为 |
   |---|---|
   | `setTrialStrain(strain, rate)` | `op=1`，`arg0=strain`、`arg1=rate ?? 0`；状态码非 0 → 抛 `FeaError("other")` |
   | `stress()` | `op=2` → `feajs_call(..., outPtr)` → `DataView(memory.buffer).getFloat64(outPtr, true)` |
   | `tangent()` | `op=3`（同上） |
   | `getStrain()` | `op=6`（同上） |
   | `initialTangent()` | `op=7`（同上） |
   | `commit()` | `op=4`（out 传 `0`；状态码非 0 → 抛错） |
   | `revert()` | `op=5` |
   | `revertToStart()` | `op=8` |
   | `clone()` | `ensureH(this)` → `feajs_clone(h)`；null → 抛 `FeaError("other")`；返回 `Object.create(proto)` 且 `o[H] = newHandle`（Symbol 键） |

   `const H = Symbol("feajs.plugin.handle")`；`ensureH(self)`：`self[H]` 为 undefined/null/0 时
   `feajs_create()`（null → 抛错 `other`）并写入实例自有 **Symbol** 属性（不在共享 proto 上）。
   `Object.keys` / 规格自有字符串属性复制看不到 Symbol，因此恶意规格 `{ kind: "MyDamper", __h: 4 }`
   无法覆盖内部句柄；`feajs-wasm::js_material::copy_own_props` 另显式跳过保留键 `__h` / `__proto__`
   （防注入/原型污染）。`op` 常量与 `FEAJS_WASM_OP_*` 一致（1..8；`OP_CLONE=9` 保留，克隆走独立导出）。
4. **幂等**：`wasm.__feajsHasUniaxialMaterial(name)`（内置 / JS class / 插件原型任一已注册）为 true 时
   跳过 `registerUniaxialMaterial`，直接返回 info（同进程同名首次注册为准；不重复注册/不抛错）。
   否则 `wasm.registerUniaxialMaterial(name, proto)`：注册进 Rust `PROTOS`（名称空/与内置冲突 → 原样
   抛 `FeaError("badArgs")`；JS 异常直接传播）。
5. 返回 `{ name, kind: "uniaxial", materials: [name], abiVersion: 1 }`。
6. **缓存**（`loadWasmPlugin` 层，见 §2.2 与 §2.6）：按 `kind + name + source` 缓存 Promise，重复调用
   返回同一 info；缓存命中前仍先做 `manifest.abi_version` 校验。

**句柄生命周期（诚实的限制）**：`feajs_create` / `feajs_clone` 产生的插件句柄**不会**自动调用
`feajs_destroy`（未使用 `FinalizationRegistry`；`JsUniaxialMaterial` 的 `Drop` 只移除 JS 对象表项，
JS 对象被 GC 后 wasm 线性内存中的句柄仍保留）。页面上所有插件材料实例/克隆的句柄在页面生命周期内累积；
材料调用频繁的场景应控制实例数量（纤维数 × 单元数），或等待后续 ABI 提供显式释放。测试与 Gate 中无
`feajs_destroy` 调用（`my-damper` 单实例/4 纤维规模可忽略）。`wasm` 卸载/页面刷新回收整个线性内存。
此行为在 `docs/plugins.md` §限制 中同样写明。

### 2.4 element 路径（`__pluginLoadElement`）

必需导出：`feajs_elem_nnodes` · `feajs_elem_ndm` · `feajs_elem_ndf` · `feajs_elem_stiffness` ·
`feajs_elem_force`（缺失 → `abiMismatch`）；可选 `feajs_elem_name_ptr` / `feajs_elem_name_len`。

1. 读取 `nnodes / ndm / ndf`：必须 `2 / 2 / 2`，否则 `abiMismatch`
   （`element wasm plugin must export 2 nodes / ndm=2 / ndf=2 (got a / b / c)`）。
2. 名称：可选导出名（UTF-8 校验同 §2.3）；`manifest.elements` 缺省/空、或长度 > 1 → `badArgs`（ABI v1 单单元）；
   长度 1 时校验对象、`kind` 缺省/`"element"`、`nnodes/ndm/ndf`（若给出必须 2，否则 `abiMismatch`）、
   `name` 非空字符串；`opts.name` 与 manifest 名冲突 → `badArgs`；请求名与导出名（若都有）必须一致，否则
   `abiMismatch`；最终名 `= 请求名 ?? 导出名`；两者皆无 → `badArgs`。
3. **bridge 工厂** `(spec) => bridge`（`spec` 为 `m.addElement(spec)` 的原始对象，由 Rust 传入）：

   - 工厂校验（不通过抛 `FeaError("badArgs")`）：
     - `spec.ka` / `spec.kt` 必须 `typeof === "number"` 且 `Number.isFinite`；
     - `spec.nodes` 为长度 2 的数组；每个节点对象有 `.coords()` 函数且前两坐标有限；
     - 坐标 `L = Math.sqrt(dx² + dy²)`；`!(L > 1e-12)` → `badArgs`（`zero-length element`）。
   - `bridge` 方法：
     - `stiffness(coords)`：校验 coords 4 个有限数且 `L > 1e-12` → `ptr = feajs_elem_stiffness(x1,y1,x2,y2,ka,kt) >>> 0`
       （0 → `abiMismatch`）→ `new Float64Array(exp.memory.buffer, ptr, 16).slice()`；
     - `force(coords, disp)`：校验 coords 与 disp（4 个有限数）→ `ptr = feajs_elem_force(...,u1..u4) >>> 0`
       → `new Float64Array(exp.memory.buffer, ptr, 4).slice()`；
     - `update(coords, disp)`（可选）：仅校验输入；
     - `commit() / revert() / revertToStart() / clone()`（可选；`commit/revert/revertToStart` 空操作，
       `clone()` 返回绑定同一 spec 的新 bridge）。宿主 Rust `JsElement::clone_box` 协议：优先调用
       bridge 可选 `clone()`（返回对象须为非 null/非数组对象且带 `stiffness`/`force`），登记为新 bridge
       id（保留 spec）；bridge 无 `clone` / 抛异常 / 返回非法值时回退「重新调用注册 factory(spec)」；
       两者均失败视为 ABI 契约违约 panic。`Truss2` 无状态，两种路径等价。
   - 每次读取都从 `exp.memory.buffer` 现取 `Float64Array` 视图并 `.slice()` 拷贝（静态输出缓冲可能被下一次
     调用覆盖，且 `memory.grow` 会使旧视图失效）。
4. **幂等**：`wasm.__feajsHasPluginElement(name)` 为 true 时跳过 `registerPluginElement`，直接返回 info。
   否则 `wasm.registerPluginElement(name, factory)`（Rust 侧校验 name 非空、非内置单元 kind、不重名、
   factory 为函数）。
5. 返回 `{ name, kind: "element", elements: [name], abiVersion: 1 }`。

**错误码**：fetch / JSON / 响应读取 → `io`；坏字节 / ABI 版本 / 缺导出 / imports≠0 / 名称或维度不一致 /
manifest 声明的 nnodes/ndm/ndf≠2 → `abiMismatch`；选项/格式/多材料/名称冲突 → `badArgs`；
插件方法返回非 0 状态码（uniaxial）→ `other`（`wasm.registerUniaxialMaterial` 等原样 FeaError）；
插件加载后 `registerUniaxialMaterial` / `registerPluginElement` 的 Rust 校验错误身份（name/code/message）原样传播。
JS factory 返回非对象 / 缺必需 `stiffness` / `force` → `badArgs`（`JsElement::create` 前置校验）。

### 2.5 错误码表（JS 运行时）

| 情形 | JS 异常 |
|---|---|
| `feajs_abi_version()` ≠ 1（如 `bad-abi.wasm` → 999） | `FeaError`，`code="abiMismatch"`，`plugin ABI mismatch: got 999, want 1` |
| 缺 `feajs_abi_version` / 必需导出 | `abiMismatch`（消息含缺失导出名） |
| wasm 有 imports | `abiMismatch` |
| 坏字节 / 非 wasm / 编译失败 | `abiMismatch`（message 含 `invalid wasm plugin`） |
| material/element 名称与 manifest/opts 不一致 | `abiMismatch` |
| manifest `abi_version` ≠ 1 | `abiMismatch` |
| `fetch` 失败 / HTTP 非 2xx / 读取响应失败 / manifest JSON 失败（fetch） | `io`；JSON 解析失败为 `badArgs` |
| 未知 opts 键 / 非法 source 类型 / 多材料或多单元 manifest / opts 与 manifest 名称/kind 冲突 | `badArgs` |
| 已注册名再次 `loadWasmPlugin`（同 source/name） | **不再报错**（幂等）：缓存命中返回同一 info；已注册（`__feajsHasUniaxialMaterial` / `__feajsHasPluginElement`）跳过注册返回 info（首次注册为准） |
| `addElement` 插件规格校验（§4.4）或 JS factory 校验（零长度/非有限 / 返回非对象或缺 `stiffness`/`force`） | `badArgs`（消息含 `plugin element "Truss2"` 与具体原因） |
| `feajs_call` 返回非 0 / `feajs_create`/`feajs_clone` 返回 null | `other` |

### 2.6 幂等与缓存（`loadWasmPlugin`）

- **缓存键** = `kind + "|" + name（或空） + "|" + source 标识`：
  - URL 字符串 / `URL`：`url:<String(source)>`；
  - `ArrayBuffer` / `ArrayBufferView`：`bytes:<字节长度>:<FNV-1a 32 位内容哈希>`；
  - `Response` / `WebAssembly.Module`：无法稳定标识内容，不缓存（注册阶段仍由 has 检查幂等跳过）。
- 缓存 **Promise**（并发调用共享同一 in-flight Promise）；失败时移除该键允许重试；成功后若 `info.name`
  与预取名不同（无 manifest 名场景）同时写 `kind|info.name|source` 键；若最终键与尝试键相同不重复回读
  （避免 Promise 自等待）。重复调用返回**同一 `info` 对象**（不重复实例化/编译/注册）。
- **校验顺序**：`manifest.abi_version` 在缓存命中**之前**校验（相同 source/name 但 manifest 声明版本
  错误仍抛 `abiMismatch`）。
- **同名策略**：同进程同名（内置 / JS class / 插件）首次注册为准；`__feajsHasUniaxialMaterial(name)` /
  `__feajsHasPluginElement(name)` 为 true 时直接返回 info（不重复注册、不抛错）。同一 wasm 但请求
  不同 name（与导出名不一致）仍抛 `abiMismatch`。
- 测试：`tests/js/m6_wasm_plugin.test.ts` 覆盖 bytes 重复调用（同一 info + 数值一致）、URL 重复调用
  （只 fetch 一次 + 同一 info + 数值一致）、不同 name 冲突、truss2 重复加载；E2E 第 11 项在同一常驻
  Worker 连续 Run 两次均 ok 且无第二次插件 fetch（见 §6.3）。

## 3. `plugins/truss2`（自定义单元 WASM 插件）

### 3.1 数学定义（2 节点 2D，`ndm=2, ndf=2`）

dof 顺序 `[u1x, u1y, u2x, u2y]`；节点坐标 `(x1,y1)`、`(x2,y2)`：

```text
dx = x2 - x1; dy = y2 - y1; L = sqrt(dx*dx + dy*dy)
e = (dx/L, dy/L);  t = (-ey, ex)
A = ka * e eᵀ + kt * t tᵀ                       // ka 轴向刚度、kt 横向刚度
K = [[A, -A], [-A, A]]                          // 4×4 行主序
u_rel = (u2x - u1x, u2y - u1y)
f = ka * (e·u_rel) * e + kt * (t·u_rel) * t
抗力向量 = [-f, +f]（节点 1 = -f，节点 2 = +f）= K · u
```

- 运算顺序：`a00 = ka*ex*ex + kt*tx*tx`；`a01 = ka*ex*ey + kt*tx*ty`；`a10 = ka*ey*ex + kt*ty*tx`；
  `a11 = ka*ey*ey + kt*ty*ty`；`axial = ex*rx + ey*ry`；`shear = tx*rx + ty*ry`；
  `fx = ka*axial*ex + kt*shear*tx`；`fy = ka*axial*ey + kt*shear*ty`。
- 输出零分量归一化 `-0.0 → +0.0`（与内置 `Truss` 一致）。
- `kt = 0` 退化为 2D 两力杆线性弹簧：轴向刚度 `ka = E·A/L`（等价内置 `Truss`，见测试）。
- `kt > 0` 时横向刚度使 `A` 满秩（无需额外约束即可承受任意平面节点力）。

### 3.2 WASM 导出（`plugins/truss2/src/lib.rs`）

| 导出 | 签名（C） | 说明 |
|---|---|---|
| `feajs_abi_version` | `uint32_t (void)` | `1` |
| `feajs_elem_nnodes` | `uint32_t (void)` | `2` |
| `feajs_elem_ndm` | `uint32_t (void)` | `2` |
| `feajs_elem_ndf` | `uint32_t (void)` | `2` |
| `feajs_elem_name_ptr` | `const uint8_t *(void)` | `"Truss2"` 静态字节指针（可选导出） |
| `feajs_elem_name_len` | `size_t (void)` | `6`（`Truss2` 字节长度；可选导出） |
| `feajs_elem_stiffness` | `const double *(double x1, double y1, double x2, double y2, double ka, double kt)` | 静态 `[f64;16]` 行主序 4×4 |
| `feajs_elem_force` | `const double *(double x1, double y1, double x2, double y2, double ka, double kt, double u1, double u2, double u3, double u4)` | 静态 `[f64;4]` = `[f1x,f1y,f2x,f2y]` |

- 静态输出缓冲 `static mut K_OUT: [f64;16]` / `F_OUT: [f64;4]`（wasm 单线程；native 仅演示/单测顺序使用；
  下一次调用覆盖前一次 → JS 侧立即 `.slice()` 拷贝）。
- 非法输入（非有限参数 / `L = 0`）原生函数输出全 `NaN` 并返回指针；正常路径由 JS 工厂/bridge 在调用前
  校验（`Number.isFinite`、`L > 1e-12`）并抛 `FeaError("badArgs")`。
- `plugins/truss2/manifest.json`：`{ "name": "truss2", "version": "0.1.0", "abi_version": 1,
  "kind": "element", "elements": [{ "name": "Truss2", "kind": "element", "nnodes": 2, "ndm": 2, "ndf": 2 }] }`。
- 单测（native，4 个）：轴向刚度/力对角；倾斜杆对称 + `force == K·u` + 平衡 + `kt=0` 纯轴向；非法输入
  NaN + 常量/名称；导出缓冲往返（零长度 NaN）。
- wasm 产物：`target/wasm32-unknown-unknown/release/truss2.wasm` → 复制为
  `apps/web/public/plugins/truss2/plugin.wasm`（1,623 B；0 imports）。

### 3.3 `plugins/bad-abi`（wasm32 导出追加）

`#[cfg(target_arch = "wasm32")] #[no_mangle] pub extern "C" fn feajs_abi_version() -> u32 { 999 }`；
wasm 产物 `target/wasm32-unknown-unknown/release/bad_abi.wasm`（146 B，导出 `memory`、`feajs_abi_version`、
`feajs_plugin_entry`）→ `tests/assets/plugins/bad-abi.wasm`。`loadWasmPlugin` 加载 → `abiMismatch`
（got 999, want 1）。

## 4. 宿主 `JsElement` 适配与 `addElement` 分派

### 4.1 `feajs-api` 最小扩展（`crates/feajs-api/src/session.rs`）

```rust
impl Session {
    /// 下一个自动分配的单元 tag（不修改计数器）。
    pub fn next_elem_tag(&self) -> Tag;
    /// 添加 boxed 外部单元：el.tag() 必须 == next_elem_tag()；成功后 tag 计数器 +1；
    /// 经 Domain::add_element（重复 tag / 节点不存在 → 错误）；失败不推进计数器。
    pub fn add_boxed_element(&mut self, el: Box<dyn Element>) -> Result<Tag, FeaError>;
}
```

### 4.2 `feajs-wasm::js_element`（新模块）

- 线程局部表：`FACTORIES: HashMap<String, JsValue>`（kind → factory）、`BRIDGES: HashMap<u32, Bridge>`、
  `NEXT_ID: Cell<u32>`、`KIND_STRS: HashMap<String, &'static str>`（每 kind 泄漏一次供
  `Element::type_name() -> &'static str`）。
- `registerPluginElement(kind, factory)`（wasm 导出）：`kind` 非空、`factory` 为函数、kind 不与内置单元
  （`Truss` / `ElasticBeamColumn2D` / `ElasticBeamColumn3D` / `FourNodeQuad` / `Tri31` / `SSPquad` /
  `Brick` / `SSPbrick` / `ShellMITC4` / `ZeroLengthSection` / `DispBeamColumn2D` / `ForceBeamColumn2D`）
  重名且未注册过；否则 `badArgs`（`FeaError`）。
- `__feajsHasPluginElement(kind) -> bool`（wasm 导出）。
- `JsElement { kind: &'static str, tag: Tag, i: Tag, j: Tag, id: u32 }`（全部字段天然 `Send`，无 `unsafe`；
  `#![forbid(unsafe_code)]` 保持）。
- `JsElement::create(kind, tag, i, j, spec)`：查工厂 → `factory.call1(undefined, spec)`（不持
  `RefCell` 借用；JS 异常 `code=="badArgs"/"nonFinite"` 映射 `FeaError::BadArgs/NonFinite`，其余 `Other`）
  → 校验返回对象为非 null/非数组对象且含 `stiffness`/`force` 函数（不满足 → `FeaError("badArgs")`）
  → 新 `id` 登记 `BRIDGES { bridge, spec }`。
- `Element` 实现：

  | trait 方法 | 行为 |
  |---|---|
  | `type_name()` | `self.kind`（`"Truss2"` 等） |
  | `tag() / node_tags() / num_dof()` | `tag` / `[i, j]` / `4` |
  | `update(ctx)` | 取两节点 `coords[0..2]` 与 `disp[0..2]`（`ndm=ndf=2`）→ 可选 bridge `update(coords, disp)`（缺失 → Ok） |
  | `tangent_stiff(ctx, out)` | 要求 `out` 4×4（否则 `badArgs`）；bridge `stiffness(Float64Array(4))` → 必须返回长度 16 的 `Float64Array`/number 数组（否则 `Other`），非有限 → `NonFinite`，写 `out[r][c]` 行主序 |
  | `resisting_force(ctx, out)` | 要求 `out.len()==4`；bridge `force(coords, disp)` → 长度 4，非有限 → `NonFinite`，写 `out[0..4]` |
  | `commit_state / revert_to_last_commit / revert_to_start` | 可选 bridge `commit / revert / revertToStart`（缺失 → Ok；JS 异常映射） |
  | `axial_force / basic_force / section_* / stress / strain` | trait 默认 `None` → `ElementRef` 对应查询报 `unimplemented` |
  | `has_mass()` | `false`（`massMatrix()` 无该单元贡献；trait 默认 `mass_matrix`） |
  | `clone_box()` | **优先**调用 bridge 可选 `clone()`：返回须为非 null/非数组对象且带 `stiffness`/`force`，登记为**新 bridge id**（保留同一 spec，状态由 bridge 复制）；无 `clone` / 抛异常 / 返回非法值 → **回退**用 `BRIDGES[id].spec` 重新调用注册 factory；仍失败或句柄失效 panic（ABI 契约违例，文档写明）。`Truss2` 无状态两路径等价 |
  | `Drop` | 从 `BRIDGES` 移除 `id`（JS bridge/spec 由 JS GC 回收） |
  | `body_force_load / surface_load` | trait 默认 → `Unimplemented`（facade `eleLoad` 不接受该单元） |

### 4.3 `Model.__addPluginElement(spec)`（`crates/feajs-wasm/src/classes.rs`）

- `spec` 必须是非 `null`/非数组对象；`kind` 为已注册插件单元（否则 `badArgs`）；模型必须 `ndm=2, ndf=2`
  （否则 `badArgs` 消息含 `requires ndm=2, ndf=2`）；
- `nodes` 必须是长度 2 的数组，两项经 `node_tag_from` 校验为 `Node` 句柄（instanceof 注册类 + 原型 getter
  `tag`）；**两节点 tag 必须不同**（同 tag → `badArgs`）；节点须存在于当前模型（`domain.node(tag)`，
  否则 `notFound`）；
- `ka`、`kt` 必须存在、为数值且有限（缺省/字符串/NaN/Infinity → `badArgs`；由 `plugin_finite_opt` 校验）；
- 在**不持借用**时调用 `JsElement::create(&kind, next_tag, i, j, spec)`（JS 工厂再校验 `ka/kt`、节点
  `coords()`、`L > 1e-12` 等，也可抛 `badArgs` 经映射传播）；
- `Session::add_boxed_element(Box::new(el))` → 返回 `ElementRef { model, tag }`。

### 4.4 facade `Model.addElement` 分派（`packages/fea.js/scripts/build.mjs`）

在 `Model_.prototype.addElement = function (el) { const kind = el && el.kind; ... }` 开头：

```js
if (typeof kind === "string" && wasm.__feajsHasPluginElement(kind)) return this.__addPluginElement(el);
```

之后保持原有内置 kind 分派（`Truss` / `ElasticBeamColumn2D` / … / `ZeroLengthSection` / `DispBeamColumn2D` /
`ForceBeamColumn2D`）；未注册未知 kind 仍落到末尾 `unsupported element spec` → `badArgs`。

### 4.5 d.ts

```ts
export interface PluginElement { kind: string; nodes: Node[]; [key: string]: any; }
export declare class Model {
  addElement(el: Truss | ... | ShellMITC4 | PluginElement): ElementRef;
}
export declare function loadWasmPlugin(source: ..., opts?: { manifest?: WasmPluginManifest; manifestUrl?: string;
  name?: string; kind?: "uniaxial" | "element" }): Promise<WasmPluginInfo>;
export type WasmPluginInfo =
  | { name: string; kind: "uniaxial"; materials: string[]; abiVersion: number; elements?: undefined }
  | { name: string; kind: "element"; elements: string[]; abiVersion: number; materials?: undefined };
```

## 5. 四形态 Gate（同一材料同一悬臂梁）

模型与 golden `tests/golden/M6_four_forms.json` 完全一致（M6-02 生成，**只读**）：`ndm=2, ndf=3`；节点 1
`(0,0)` 固定 `[0,1,2]`、节点 2 `(100,0)`；`FiberSection2D` + `RectPatch y∈[-1,1], z∈[-0.5,0.5], ny=4, nz=1`
（4 纤维）；`DispBeamColumn2D` + `Lobatto 5`；`Plain` 参考荷载节点 2 `[0,1,0]`；`DisplacementControl`
节点 2 `uy` 每步 `+0.5` × 10 步；`NewtonRaphson { tol: 1e-9, max_iter: 30 }`；材料 `MyDamper`
（`K0=100, ALPHA=0.05, A=1.0, BETA=0.5`，公式逐字同序，见 `plugins/my-damper` README）。

| 形态 | 实现/加载 | 对照基准 | 最大绝对差 | 实测 |
|---|---|---|---|---|
| (a) Rust 内置 | `crates/feajs-plugin-host/tests/four_forms.rs::MyDamperRef` | golden | **0e0** | M6-02 |
| (b) 原生 dylib | `plugins/my-damper` → `LoadedPlugin::load(...).install(&mut Registry)` | golden / builtin | **0e0**（builtin vs dylib 0；builtin vs golden 0） | M6-02 |
| (c) WASM 插件 | `loadWasmPlugin(my-damper wasm, manifest)` → `{ kind: "MyDamper" }` | golden | **0e0** | `tests/js/m6_four_forms.test.ts`（M6-03） |
| (d) JS class | `registerUniaxialMaterial("MyDamperJs", proto)` → `{ kind: "MyDamperJs" }` | golden | **0e0** | 同上 |

- wasm vs JS class 直接最大绝对差：**`0e0`**；每步 `iterations = [2,2,2,2,2,2,2,2,2,2]` 全等；
  `u_final = [0, 0, 0, -9.196640101745747e-19, 5, 0.07499828576360193]`；
  `t_final = 9.373071549714626e-4`（均与 golden 一致）。
- 名称说明：wasm 形态材料名 `MyDamper` 来自插件导出/manifest；JS class 形态注册名用 `MyDamperJs`
  （仅避免同进程已注册重名——`registerUniaxialMaterial` 重名报 `badArgs`）；两 proto/插件公式逐字同序。
- 比较口径（`m6_four_forms.test.ts` 与 Rust `compare_outcomes` 一致）：`u_final`、`reactions_final`、
  `t_final`、`basic_force_final`、`section_force_final`、`section_deformation_final` 与 10 步每步
  `t / norm / u / reactions / iterations`；golden 记 `rtol=atol=1e-14`。断言口径：Rust 用
  `atol + rtol·max(|a|,|b|)`，JS 用更严格的**绝对差** `max|a−b| ≤ 1e-14`（不放大相对容差）；实测差全为 0。
- 结论：同一 `MyDamper` 公式四形态（builtin / dylib / wasm / JS class）位级一致（差 0，≤1e-14）。

## 6. 浏览器 demo 运行时 fetch 插件

### 6.1 构建与产物

- `scripts/build-plugins.mjs`（根 `pnpm build:plugins`）：`cargo build --release --target wasm32-unknown-unknown
  -p my-damper -p truss2 -p bad-abi` → 复制：
  - `apps/web/public/plugins/my-damper/plugin.wasm`（41,992 B）+ `manifest.json`（137 B，来自
    `plugins/my-damper/manifest.json`）；
  - `apps/web/public/plugins/truss2/plugin.wasm`（1,623 B）+ `manifest.json`（184 B，来自
    `plugins/truss2/manifest.json`）；
  - `tests/assets/plugins/bad-abi.wasm`（146 B）。
  - 脚本自动把 `~/.cargo/bin` 加入 PATH（`cargo.exe` 存在时直接调用绝对路径）；`CARGO_TARGET_DIR` 支持。
  - 产物提交入库（小文件；Vite `public/` 构建时原样复制到 `dist/plugins/...`）。
- `apps/web/scripts/ensure-fea-dist.mjs` 在 `test:e2e` 前额外检查上述 web 插件静态产物存在（缺失提示
  `pnpm build:plugins` 并退出 1）。

### 6.2 示例（第 5 个）`apps/web/src/examples/example_plugin.js`

Worker 内脚本（`AsyncFunction("fea", code)`，可 `await`）：

```js
const info = await fea.loadWasmPlugin("/plugins/my-damper/plugin.wasm", {
  manifest: { name: "my-damper", version: "0.1.0", abi_version: 1, kind: "uniaxial",
              materials: [{ name: "MyDamper", kind: "uniaxial" }] },
});
```

随后建 Gate 同款悬臂梁（`ndm=2, ndf=3`，`RectPatch 4×1`，材料 `{ kind: info.name }`，
`DispBeamColumn2D + Lobatto 5`，`DisplacementControl uy +0.5 × 10`，`NewtonRaphson(1e-9,30)`），
返回 `mesh`（2 节点 / 1 beam）/ `supports` / `loads` / `frames`（11 帧：t=0 + 10 步）/
`summary.extra`（含 `插件: MyDamper（uniaxial，ABI v1）`、`插件来源: /plugins/my-damper/plugin.wasm`、
顶点位移/转角/杆端弯矩/荷载因子）/ `logs`（`loaded wasm plugin MyDamper (abi 1) ...` 等）。
`apps/web/src/examples/index.js` 列于第 5 项（id `example_plugin`，label `WASM 插件 · MyDamper 悬臂梁`）。
Worker 内 `fetch("/plugins/...")` 相对 worker origin（Vite preview 同源根）解析；Node 下不跑该示例。

### 6.3 E2E（第 11 项）`apps/web/e2e/simulator.spec.js`

- 原第 1 项更新为示例 5 个（下拉 `option` 数 `toBe(5)`，含 `WASM 插件`）；原 10 项断言保持通过。
- 新增第 11 项「WASM 插件示例…」：`page.on("response")` 记录 `{url, resourceType, method, status, ok}`，
  `page.goto` → `waitReady` → 选 `example_plugin` → **清空记录**（只保留点击 Run 之后的请求）→ 运行 →
  `status=data-state=ok`、错误框隐藏、summary 含 `MyDamper` / `plugin.wasm` / `WASM 插件`；`lastRun.ok`、
  `title` 含 `WASM 插件`、`frameCount = 11`、`summaryText` 含 `MyDamper` 与 `plugin`、`view3d=false`；
  捕获 `/plugins/my-damper/plugin.wasm` 请求须 `resourceType = "fetch"`、`method = "GET"`、`status = 200`、
  `response.ok() = true`；`framesRendered` 从 >0 增长；随后**连续第二次点击 Run**（同一常驻 Worker，
  不重建）→ 仍 `ok`、`frameCount = 11`、summary 数值行一致（`5.000000` / `0.07499829`）、`workerReady`
  仍 true、**无新增插件 wasm fetch**（缓存命中）。截图默认写 `apps/web/test-results/m6-plugin.png`
  （gitignore，不入库），仅 `FEAJS_DOCS_SCREENSHOT=1` 写 `docs/images/m6-plugin.png`（本次未生成 docs 图）。
- 实测：`pnpm --filter feajs-web test:e2e` **11 passed / 0 failed**（3.2 min；默认 msedge + SwiftShader）。

## 7. 测试清单与验证数字

### 7.1 Rust 测试（M6-03 原 +4；独立审查修订再 +6 → 328 → **334** pass）

| 位置 | 数量 | 内容 |
|---|---|---|
| `plugins/truss2/src/lib.rs` 单测 | 4 | 轴向刚度/力对角；倾斜杆对称 + `force == K·u` + 平衡 + `kt=0` 轴向；非法输入 NaN + 常量/名称；导出静态缓冲往返（零长度 NaN） |
| `plugins/bad-short-abi/src/lib.rs` 单测 | 1 | 前缀 `abi_version = 1, size = 8`（16 B 短表）且 `size < sizeof(FeajsPluginV1)` |
| `feajs-plugin-abi` 单测 | +1 | `FeajsAbiHeader` 布局 16 B / 与三种表前缀偏移一致；`check_header` 版本错 / 短表 `SizeTooSmall` / 空指针 |
| `feajs-plugin-host` 库内单测 | +2 | `intern_str` 去重（跨线程同指针）；短 vtable 前缀拒绝 `AbiMismatch{0,1}` |
| `feajs-plugin-host/tests/loader.rs` | +2 | `bad-short-abi` → `AbiMismatch{0,1}`（不越界读）；`bad-clone` 加载成功、`clone_box` panic 含 `clone`/`ABI violation` |
| `feajs-cli/tests/cli.rs`（ignored） | +1 | 模板 `[workspace]` 真实 `cargo build --manifest-path` 冒烟（默认忽略；手动 `--ignored` 通过） |
| 合计 | **+6（+1 ignored）** | 原 328 → **334 passed / 0 failed / 2 ignored**（1 既有 doctest + 1 CLI 冒烟） |

> `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓（含 `plugins/{truss2,bad-abi,bad-short-abi,bad-clone}`）。

### 7.2 JS 测试（M6-03 原 +2 文件 / +10 tests；修订再 +4 → 28 files · **176** tests）

| 文件 | 数量 | 内容 |
|---|---|---|
| `tests/js/m6_wasm_plugin.test.ts` | 11 | my-damper 元数据；单步 Truss + DisplacementControl（`axialForce = 0.9952736318407962`、初始/提交后切线、`force`）；ABI/坏字节/缺导出/名称不一致/manifest abi 2/非法选项 → FeaError 码；**重复加载幂等返回同一 info（原 badArgs 改为成功）**；**`__h` 注入 0/4/8/1053072 与无 `__h` 逐位一致**；truss2 元数据；kt=0 等价内置 Truss + kt>0 倾斜杆解析解 + `systemMatrix` 4×4 + `ElementRef.force = K·u`；两单元链 + NewtonRaphson 两步；addElement 规格校验 → `badArgs`；**bytes 两次加载同一 info + 数值一致 + 不同 name → abiMismatch；URL 两次加载只 fetch 一次 + 同一 info + 数值一致；truss2 重复加载同一 info** |
| `tests/js/m6_four_forms.test.ts` | 3 | golden 自检；wasm 形态 vs golden `0e0`；JS class 形态 vs golden `0e0` 且 wasm vs JS `0e0`（注释注明容差口径） |
| 合计 | 14 | 28 files / **176 tests** passed（`pnpm test`，≈8 s） |

### 7.3 验证命令与实测（2026-12-21，修订后全量复验）

```bash
export PATH="$HOME/.cargo/bin:$PATH"; cd /d/OpenSeesRust
cargo build -p my-damper -p bad-abi -p bad-short-abi -p bad-clone -p truss2  # native cdylib
cargo build -p my-damper -p truss2 -p bad-abi --target wasm32-unknown-unknown --release
cargo test --workspace                                               # 334 passed / 0 failed / 2 ignored
cargo test -p feajs-cli --test cli -- --ignored                      # CLI 模板真实构建 1 passed
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
env -u NODE_OPTIONS pnpm build:plugins                               # 产物复制
env -u NODE_OPTIONS pnpm --filter fea.js build:release               # host wasm release
env -u NODE_OPTIONS pnpm --filter feajs-web check:budget            # raw 1,056,805 B / gzip-9 372,565 B
env -u NODE_OPTIONS pnpm test                                        # 28 files / 176 tests
node examples/*.js                                                   # 26/26
env -u NODE_OPTIONS pnpm --filter feajs-web build                    # 插件静态资源入 dist/plugins
env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e                # 11 passed (约 3.3 m)
env -u NODE_OPTIONS pnpm docs:build                                  # VitePress 出站
grep -rn "codex\|审查\|M[0-9]-" site --include=*.md                  # 空
```

- 宿主体积：wasm-web / wasm-node raw **1,056,805 B**（1.01 MiB）/ Node zlib gzip-9 **372,565 B**
  （较审查前 1,056,182 / 371,973 增 623 / 592 B：`__feajsHasUniaxialMaterial` 导出与相关绑定）。
  门限 ≤1,572,864 / ≤512,000 通过。
- 插件产物：`my-damper` 41,992 B · `truss2` 1,623 B · `bad-abi` 146 B（重建后字节数不变）；Host 构建新增
  workspace members `plugins/bad-short-abi` 与 `plugins/bad-clone`（`Cargo.lock` 更新）。
- 独立回归实验（scratch，Node，修复后）：`__h = 0/4/8/1053072` 均与无 `__h` 完全相同
  （K = `[100,-100,0]`、轴力 `0.9952736318407962`、force = `[-0.9952736318407962,0,0.9952736318407962,0]`）；
  `example_plugin.js` 同进程连续两次执行均 `ok=true`、10 步、每步 2 迭代、`uy=5.000000`、
  `rz=0.07499829`、`t=9.373072e-4`（第二次无异常）。

## 8. 已知限制与偏差（诚实记录）

1. **句柄不自动释放**（§2.3）：uniaxial 插件材料句柄在实例/克隆存活期不 `feajs_destroy`；页面生命周期内
   线性内存会随实例数量增长；无显式释放 API（留后续 ABI）。
2. **单材料/单单元 per wasm**：ABI v1 一个 `.wasm` 导出一个材料名或一个单元；manifest 列表多项 →
   `badArgs`（多材料打包留后续 ABI）。
3. **element 插件仅 2 节点 2D ndf=2**：`loadWasmPlugin` 校验 `feajs_elem_nnodes/ndm/ndf = 2/2/2`；
   `Missing/3D/更高 ndf` → `abiMismatch`；`JsElement` bridge 协议本身与维度无关，但 `addElement` 规格参数
   与 wasm 导出约定以 `Truss2` 示例为准（`ka`/`kt`）。
4. **`Truss2` 的 wasm 导出为示例约定**，不是通用单元插件 ABI 规范化版本（后续可把 element 导出表纳入
   `feajs-plugin-abi`）。
5. **元素 API 限制**：`JsElement` 无 `axialForce/basicForce/sectionForce/stress/strain`（trait 默认
   `None` → `ElementRef` 查询报 `unimplemented`）；无质量（`has_mass = false`；`massMatrix` 无贡献）；
   `bodyForce/surfaceLoad` 未实现（`unimplemented`）；`clone_box` 优先 bridge.clone()、失败回退重调
   factory，均失败 panic（不返回 `Result`，ABI 契约违约）。
6. **wasm 无 imports、单线程**：仅支持 0 imports 自包含模块；同一 wasm 实例不跨线程；`static mut` 输出缓冲
   在 native 并发调用不安全（仅 wasm 单线程 / 单测顺序调用）。
7. **JS 桥接校验阈值**：`L <= 1e-12` 拒绝；原生 `Truss2` 函数对非法输入填 `NaN`（不 panic）。
8. **零长度 `kt=0` 模型**：`Truss2` 与其他 2D 两力杆一样需要横向约束或 `kt>0`，否则 2D 模型奇异
   （测试用水平杆 + 固定 `uy`/`kt>0` 覆盖）。
9. **ABI 版本仍 1**：`feajs_out_ptr` 是追加导出；旧 wasm（M6-02 仅 dev 冒烟、无发布物）缺该导出会被
   `loadWasmPlugin` 以 `abiMismatch` 拒绝。
10. **JS class 形态命名**：`MyDamperJs` 仅同进程避重名；公式与 `MyDamper` 相同。
11. **docs 截图**：未生成 `docs/images/m6-plugin.png`（仅 `apps/web/test-results/m6-plugin.png`，gitignore）。
12. **独立审查与修订**：M6-01+02+03 独立审查结论「0 Blocker / 4 Major / 5 Minor / 3 Nit，修订 4 Major
    后可通过」；全部 Major（ABI 前缀校验防短表越界、CLI 模板独立 `[workspace]`、WASM 句柄 Symbol 化、
    `loadWasmPlugin` 幂等缓存/示例 5 二次运行）+ 5 Minor（`init` 失败调 `shutdown`、坏 `clone` 前置校验与
    `plugins/bad-clone` 测试、`JsElement::clone_box` 优先 bridge.clone()（失败回退 factory）、名称
    intern、文档回填）+ 3 Nit（容差口径注明、E2E 请求/响应断言加强、防御性回归）已修订并复验。
13. **未 commit**：审查修订在工作树，留待父代理验收后提交（无 `git add/commit/push/reset`）。
