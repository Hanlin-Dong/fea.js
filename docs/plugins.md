# fea.js 插件指南

> 状态：**M6 完成 + 独立审查修订**（2026-12-21）。插件体系四种形态（Rust 内置 / 原生动态库 / WASM 插件 / JS class）
> 全部可用；同一 `MyDamper` 材料四形态进入同一悬臂梁结果逐位一致（差 `0e0`，Gate ≤1e-14）。
> 独立审查结论「修订 4 Major 后可通过」，修订已落地（ABI 前缀校验 / CLI 模板独立 workspace /
> WASM 句柄 Symbol 化 / `loadWasmPlugin` 幂等缓存与示例二次运行）。
> 深入设计：[`docs/specs/M6-01`](specs/M6-01-registry-js-materials.md) ·
> [`docs/specs/M6-02`](specs/M6-02-plugin-abi-dylib-sdk.md) ·
> [`docs/specs/M6-03`](specs/M6-03-wasm-plugins-and-gate.md) · 里程碑 [`docs/MILESTONE-M6.md`](MILESTONE-M6.md)。

插件是「外部提供的材料或单元」：内置材料/单元与插件走同一条路。材料经实例级 `Registry`
（`Registry::create_uniaxial` → `Box<dyn UniaxialMaterial>`）进入 `Truss`、`FiberSection`
（`RectPatch` / `StraightLayer` / `CircPatch`）→ `DispBeamColumn2D` / `ForceBeamColumn2D` 等任何接受
单轴材料的位置；WASM 元素插件经宿主 `JsElement` 适配实现同一个 `Element` trait，可加入 `Model`，
参与 `systemMatrix()`、`ElementRef.force()` 与静力求解。

## 1. 四种形态总览与支持矩阵

| 形态 | 编译方式 | 加载 / 注册方式 | 单轴材料 | 自定义单元 |
|---|---|---|---|---|
| **A. Rust 内置** | 编译进 `feajs-materials`（`builtin_registry()`） | `Session::new` 默认注册表 | ✅（Elastic / Steel01 / Steel02 / Concrete01 / Concrete02 / ElasticPP） | ✅ 内置单元（Rust 实现） |
| **B. 原生动态库（dylib）** | `crate-type = ["cdylib"]`，C ABI v1 | `feajs_plugin_host::LoadedPlugin::load(path)` → `install(&mut Registry)` | ✅ `my-damper`（示例）/ `bad-abi`、`bad-short-abi`、`bad-clone`（测试） | —（C ABI v1 仅单轴材料） |
| **C. WASM 插件** | `wasm32-unknown-unknown`（`cdylib` → `.wasm`） | JS `await fea.loadWasmPlugin(source, { manifest })`（Node / 浏览器 / Worker） | ✅ `plugins/my-damper`（`MyDamper`） | ✅ `plugins/truss2`（`Truss2`，2 节点 2D 弹簧单元） |
| **D. JS class** | 无需编译：`fea.registerUniaxialMaterial(name, proto)` | 直接注册进 wasm 侧材料原型表 | ✅（`examples/js_material_damper.js`） | — |

**四形态 Gate**（同一 `MyDamper` 公式 → 同一 `FiberSection2D` + `DispBeamColumn2D` 悬臂梁）
实测最大绝对差：builtin / dylib / wasm / JS class 对 golden 全部 **`0e0`**，两两差 **`0e0`**（≤1e-14）。
详见 §8。

## 2. C ABI v1（`feajs-plugin-abi`）

C 头：`crates/feajs-plugin-abi/include/feajs_plugin.h`；Rust 定义：
`crates/feajs-plugin-abi/src/lib.rs`（逐字段一致；64 位布局由单测锁定）。原生动态库插件用
C ABI v1（函数指针表）；WASM 插件用同一 crate 的 WASM 导出常量（§2.2）。

### 2.1 常量与原生结构体（摘要）

| 名称 | 值 / 布局 |
|---|---|
| `FEAJS_PLUGIN_ABI_VERSION` | `1` |
| `FEAJS_OK` / `FEAJS_ERR` | `0` / `1`（非 0 一律失败） |
| 原生入口符号 | `feajs_plugin_entry`：`const FeajsPluginV1 *feajs_plugin_entry(void)` |
| `FeajsStr` | `{ ptr: *const u8, len: usize }`（16 B；UTF-8，不要求 nul 终止） |
| `FeajsAbiHeader` | 16 B（64 位）：`{ abi_version: u32, size: usize }`——三种表（`FeajsUniaxialVtable` / `FeajsHostApi` / `FeajsPluginV1`）的公共前缀。宿主 / SDK 宏**先**用 `feajs_plugin_abi::check_header::<T>` 只读前缀并校验 `abi_version == 1` 且 `size >= size_of::<T>()`，通过后才复制完整结构（短表只读前缀即拒绝：`AbiMismatch { got: 0, want: 1 }`，不越界读取） |
| `FeajsUniaxialVtable` | 112 B：`abi_version` + `size` + 12 个必需函数指针（`type_name / create / destroy / clone / set_trial_strain / strain / stress / tangent / initial_tangent / commit_state / revert_to_last_commit / revert_to_start`） |
| `FeajsHostApi` | 40 B：`abi_version / size / host_ctx / register_uniaxial / log` |
| `FeajsPluginV1` | 48 B：`abi_version / size / name / init / shutdown` |

完整字段/偏移/错误映射见 [`docs/specs/M6-02-plugin-abi-dylib-sdk.md`](specs/M6-02-plugin-abi-dylib-sdk.md)
§2、§5。要点：插件提供静态只读描述表；材料是插件拥有的不透明句柄（`create` / `clone` / `destroy`）；
`init` 失败（返回非 0 或登记回调报错）时宿主会先调用 `shutdown`（若提供）再卸载；
插件不得让 panic 跨过 `extern "C"`（release `panic = "abort"`）；同一句柄不得跨线程并发调用，
不同句柄可并发。宿主加载时强制校验全部必需函数指针（含 `clone`）非空；`clone()` 运行期返回 null
仍按 ABI 违约 panic（`clone_box` 无 `Result`），`plugins/bad-clone` 专项测试锁定。

### 2.2 WASM 导出与 op（单轴材料）

`#[feajs_plugin]` 宏在 `target_arch = "wasm32"` 下生成以下 `#[no_mangle] pub extern "C"` 导出
（零 imports 自包含模块）：

| 导出 | 签名（C） | 说明 |
|---|---|---|
| `feajs_abi_version` | `uint32_t feajs_abi_version(void)` | 必须返回 `1` |
| `feajs_material_name_ptr` | `const uint8_t *feajs_material_name_ptr(void)` | 材料名 UTF-8 静态字节指针 |
| `feajs_material_name_len` | `size_t feajs_material_name_len(void)` | 材料名字节长度 |
| `feajs_create` | `void *feajs_create(void)` | 新句柄（零状态；失败 NULL） |
| `feajs_clone` | `void *feajs_clone(const void *h)` | 克隆句柄（失败 NULL） |
| `feajs_destroy` | `void feajs_destroy(void *h)` | 释放句柄（NULL 安全） |
| `feajs_out_ptr` | `double *feajs_out_ptr(void)` | 静态可写 `f64` 输出单元地址（**M6-03 追加**；`feajs_call` 的 `out`） |
| `feajs_call` | `int32_t feajs_call(void *h, uint32_t op, double arg0, double arg1, double *out)` | 统一调用入口 |

`feajs_call` 的 `op`：

| op | 值 | 语义 |
|---|---|---|
| `FEAJS_WASM_OP_SET_TRIAL_STRAIN` | 1 | `arg0 = strain`、`arg1 = rate`；`out` 忽略；返回状态码 |
| `FEAJS_WASM_OP_STRESS` | 2 | `*out = stress()` |
| `FEAJS_WASM_OP_TANGENT` | 3 | `*out = tangent()` |
| `FEAJS_WASM_OP_COMMIT` | 4 | `commit_state()` |
| `FEAJS_WASM_OP_REVERT` | 5 | `revert_to_last_commit()` |
| `FEAJS_WASM_OP_STRAIN` | 6 | `*out = strain()` |
| `FEAJS_WASM_OP_INITIAL_TANGENT` | 7 | `*out = initial_tangent()` |
| `FEAJS_WASM_OP_REVERT_TO_START` | 8 | `revert_to_start()` |
| `FEAJS_WASM_OP_CLONE` | 9 | 保留：`feajs_call` 收到返回 `FEAJS_ERR`；克隆用 `feajs_clone` |

- 取值类 op 的 `out` 必须非 null（null → `FEAJS_ERR`）。`feajs_out_ptr` 返回静态 `f64` 地址；
  JS 宿主调用后**重新取 `exp.memory.buffer`** 构造 `new DataView(...).getFloat64(outPtr, true)`
  （wasm little-endian；防 `feajs_call` 内 `memory.grow` 使旧视图失效）。
- 材料名用「指针 + 长度两函数」：宿主直接读线性内存 `ptr..ptr+len` 并按 UTF-8 解码
  （非法 UTF-8 / 越界 / 空名 → `abiMismatch`）。

### 2.3 WASM 导出（自定义单元，示例约定）

`plugins/truss2`（`Truss2`：2 节点 2D 弹簧单元，`ndm=2, ndf=2`）使用以下导出（`docs/specs/M6-03` §3）：

| 导出 | 签名（C） | 说明 |
|---|---|---|
| `feajs_abi_version` | `uint32_t (void)` | `1` |
| `feajs_elem_nnodes` | `uint32_t (void)` | `2`（本运行时仅接受 2） |
| `feajs_elem_ndm` | `uint32_t (void)` | `2` |
| `feajs_elem_ndf` | `uint32_t (void)` | `2` |
| `feajs_elem_name_ptr` | `const uint8_t *(void)` | 单元名静态 UTF-8 指针（可选；`Truss2`） |
| `feajs_elem_name_len` | `size_t (void)` | 单元名字节长度（可选；`6`） |
| `feajs_elem_stiffness` | `const double *(double x1, double y1, double x2, double y2, double ka, double kt)` | 写静态 `[f64;16]`（4×4 行主序 `[[A,−A],[−A,A]]`），返回指针 |
| `feajs_elem_force` | `const double *(double x1, double y1, double x2, double y2, double ka, double kt, double u1, double u2, double u3, double u4)` | 写静态 `[f64;4]`（`[f1x, f1y, f2x, f2y]`），返回指针 |

- `A = ka·e·eᵀ + kt·t·tᵀ`（`e` 轴向单位向量、`t = (−e_y, e_x)` 横向）；`f = ka(e·u_rel)e + kt(t·u_rel)t`；
  抗力向量 `[−f, +f] = K·u`；`L = sqrt(dx²+dy²)`；零分量归一化 `−0 → +0`。
- 原生函数保持简单：非法输入（非有限参数、`L = 0`）输出填 `NaN`；正常路径由 JS 桥接层在调用前校验
  （有限数、`L > 1e-12`）并抛 `FeaError("badArgs")`。
- 输出缓冲为静态数组（wasm 单线程）：下一次调用覆盖；JS 每次立即从 `exp.memory.buffer` 现取视图并
  `.slice()` 拷贝。

## 3. 用 SDK 写单轴材料插件（`feajs-plugin-sdk` + `#[feajs_plugin]`）

插件 crate 的 `Cargo.toml`（workspace member 时用 `workspace = true`）：

```toml
[package]
name = "my-plugin"
version = "0.1.0"
edition = "2021"

[lib]
crate-type = ["cdylib"]

[dependencies]
feajs-plugin-abi = { path = "../../crates/feajs-plugin-abi" }
feajs-plugin-sdk = { path = "../../crates/feajs-plugin-sdk" }
```

`src/lib.rs`：

```rust
use feajs_plugin_sdk::{feajs_plugin, PluginUniaxial};

#[feajs_plugin(name = "MyDamper", plugin = "my-damper")]
#[derive(Clone)]
pub struct MyDamper { /* 状态字段 */ }

impl PluginUniaxial for MyDamper {
    fn new_default() -> Self { /* 零状态 */ }
    fn set_trial_strain(&mut self, strain: f64, _rate: f64) -> Result<(), String> { /* ... */ Ok(()) }
    fn strain(&self) -> f64 { /* ... */ }
    fn stress(&self) -> f64 { /* ... */ }
    fn tangent(&self) -> f64 { /* ... */ }
    fn initial_tangent(&self) -> f64 { /* ... */ }
    fn commit_state(&mut self) -> Result<(), String> { /* ... */ Ok(()) }
    fn revert_to_last_commit(&mut self) -> Result<(), String> { /* ... */ Ok(()) }
    fn revert_to_start(&mut self) -> Result<(), String> { /* ... */ Ok(()) }
}
```

要点：

- `PluginUniaxial: Clone + Send + 'static`；`Clone` 必须复制完整状态（宿主 `clone_box` / 插件 `clone`
  依赖）；`new_default()` 返回零状态；`Err(String)` 映射为非 0 状态码（宿主报 `FeaError("other")`）。
- `#[feajs_plugin(name = "材料名", plugin = "插件名")]`：`name` 缺省 = 结构体名；`plugin` 缺省 = `name`；
  作用于非泛型 struct；一个 crate 只能有一个。
- 宏生成：
  - **native**：`feajs_plugin_entry` + 静态 `FeajsPluginV1` / `FeajsUniaxialVtable` + 包装函数
    （`create` = `Box::into_raw(new_default)`、`destroy` = `Box::from_raw`、`clone` = `Clone::clone`；
    `init` 先用 `check_header::<FeajsHostApi>` 只读前缀校验宿主表，再 `host.register_uniaxial` 登记材料）。
  - **wasm32**：§2.2 的 8 个导出（含 `feajs_out_ptr`；`feajs_call` 按 op 分发，取值类 op 写 `*out`）。
- 宏 crate 无单测（`test = false, doctest = false`，Windows-gnu 链接限制）；正确性由示例插件/模板与宿主测试覆盖。

`feajs plugin new` 模板（`crates/feajs-cli`）：

```bash
feajs plugin new <dir> [--name <name>] [--material <StructName>]
# --name 缺省 = 目录名（[a-z][a-z0-9_-]*）；--material 缺省 = name 的 PascalCase
# 生成 Cargo.toml / src/lib.rs（线性弹性骨架）/ manifest.json / README.md；非空目录拒绝覆盖
# Cargo.toml 自带独立 [workspace]（不依赖根 workspace 的显式 members）；依赖 path ../../crates/feajs-plugin-{abi,sdk}
cargo build --manifest-path plugins/<name>/Cargo.toml    # 生成到仓库 plugins/<name>/ 后直接可构建
```

- 模板真实构建冒烟：`cargo test -p feajs-cli --test cli -- --ignored`（生成到
  `plugins/_cli_smoke_tmp_<pid>` → `cargo build --manifest-path ...` → 始终删除临时目录）。

## 4. 插件构建与产物

```bash
export PATH="$HOME/.cargo/bin:$PATH"; cd /d/OpenSeesRust

# 原生动态库（feajs-plugin-host 集成测试前置；测试内不嵌套 cargo）
cargo build -p my-damper -p bad-abi -p bad-short-abi -p bad-clone
# 产物：target/debug/my_damper.dll（Windows）/ libmy_damper.so（Linux）/ libmy_damper.dylib（macOS）
#       bad-short-abi = 16 B 短表（abi_version=1, size=8）→ 前缀校验 AbiMismatch{0,1}
#       bad-clone = vtable.clone 返回 null（加载成功；clone_box panic "clone"）

# WASM 插件（release）
cargo build -p my-damper -p truss2 -p bad-abi --target wasm32-unknown-unknown --release
# 产物：target/wasm32-unknown-unknown/release/{my_damper,truss2,bad_abi}.wasm
#       （41,992 B / 1,623 B / 146 B；0 imports）

# 一次构建并复制产物到 web 静态目录 + 测试资产（pnpm build:plugins）
env -u NODE_OPTIONS pnpm build:plugins
#   apps/web/public/plugins/my-damper/plugin.wasm   + manifest.json
#   apps/web/public/plugins/truss2/plugin.wasm      + manifest.json
#   tests/assets/plugins/bad-abi.wasm               （Node 测试用）
```

`plugins/my-damper/manifest.json`：

```json
{
  "name": "my-damper",
  "version": "0.1.0",
  "abi_version": 1,
  "materials": [{ "name": "MyDamper", "kind": "uniaxial" }]
}
```

`plugins/truss2/manifest.json`：

```json
{
  "name": "truss2",
  "version": "0.1.0",
  "abi_version": 1,
  "kind": "element",
  "elements": [
    { "name": "Truss2", "kind": "element", "nnodes": 2, "ndm": 2, "ndf": 2 }
  ]
}
```

## 5. 原生动态库插件（Rust 宿主）

```rust
use std::path::Path;
use feajs_core::{Params, Registry};
use feajs_materials::builtin_registry;
use feajs_plugin_host::LoadedPlugin;

let plugin = LoadedPlugin::load(Path::new("target/debug/my_damper.dll"))?;
assert_eq!(plugin.plugin_name(), "my-damper");
assert_eq!(plugin.material_names(), vec!["MyDamper".to_string()]);

let mut registry: Registry = builtin_registry();
plugin.install(&mut registry)?;
let mut mat = registry.create_uniaxial("MyDamper", &Params::new())?;
mat.set_trial_strain(0.01, 0.0)?;
// stress = 0.9952736318407962, tangent = 99.05707779510409
```

- `LoadedPlugin::{load, plugin_name, material_names, logs, create_uniaxial, install}`；`install` 把材料
  注册为工厂闭包（`drop(plugin)` 后注册表仍可用——`Arc<PluginInner>` 保活动态库，最后一个引用释放时先调
  `shutdown` 再卸载）。
- 错误：库打不开 → `FeaError::Io`（`code "io"`）；ABI 版本不符（`plugins/bad-abi` → `abi_version = 999`）
  → `FeaError::AbiMismatch { got: 999, want: 1 }`（`code "abiMismatch"`，消息
  `plugin ABI mismatch: got 999, want 1`）；短表（`plugins/bad-short-abi`：`abi_version = 1, size = 8`
  的 16 B 前缀）→ 前缀校验直接拒绝 `AbiMismatch { got: 0, want: 1 }`（不越界读取完整表）；
  `init` 失败（返回非 0 或登记回调报错）→ 先调用插件 `shutdown`（若提供）再返回错误；
  vtable 缺函数（含 `clone`；加载时强制校验）/ 名非法 / 非空参数 / 未知材料 → `Other` / `BadArgs`
  （详见 M6-02 spec §5.3）；`clone()` 返回 null → `clone_box` panic（ABI 违约，`plugins/bad-clone` 测试）。
- 插件材料**无参数**：C ABI v1 `create()` 不带参数，`my-damper` 用默认常量
  （`K0 = 100.0`、`ALPHA = 0.05`、`A = 1.0`、`BETA = 0.5`）；`Registry` 工厂收到非空 `Params` → `badArgs`。
- 名称驻留：`UniaxialMaterial::type_name` 需要 `&'static str`，宿主用进程级 intern 表按字符串去重
  （同名/同类型名只 `Box::leak` 一次；泄漏上限 = 进程内出现过的**不同**材料名/类型名数量，与重复
  load/unload 次数无关）。
- Windows 前置：`cargo test --workspace` 前必须先
  `cargo build -p my-damper -p bad-abi -p bad-short-abi -p bad-clone`（宿主集成测试定位
  `target/{debug,release}/{my_damper,bad_abi,bad_short_abi,bad_clone}.*`，缺失 panic 提示；测试内不嵌套 cargo）。
  `libloading` 固定 `=0.8.5`（0.8.6+ 的 raw-dylib 路径在本机 Windows-gnu 缺 binutils 会失败）。

## 6. WASM 插件运行时（`fea.loadWasmPlugin`）

`loadWasmPlugin(source, opts)` 在 Node（`import ... from "fea.js"`）、浏览器与 Worker（`fea.js` 浏览器入口，
`await init()` 之后）均可用。返回 `Promise<{ name, kind, materials | elements, abiVersion }>`。

```ts
loadWasmPlugin(
  source: string | URL | Response | WebAssembly.Module | ArrayBuffer | ArrayBufferView,
  opts?: {
    manifest?: {
      name?: string; version?: string; abi_version?: number; kind?: "uniaxial" | "element";
      materials?: Array<{ name?: string; kind?: "uniaxial" }>;
      elements?: Array<{ name?: string; kind?: "element"; nnodes?: number; ndm?: number; ndf?: number }>;
    };
    manifestUrl?: string;        // 未传 manifest 时 fetch 该 URL 并 JSON.parse
    name?: string;               // 材料名 / 单元名（与 manifest 冲突或与插件导出名不一致 → 报错）
    kind?: "uniaxial" | "element";
  },
): Promise<WasmPluginInfo>
```

**source 形式**

- URL 字符串 / `URL`：`fetch` 后优先 `WebAssembly.compileStreaming(resp.clone())`，MIME 不对或环境不支持时
  回退 `resp.arrayBuffer()` + `WebAssembly.compile`；HTTP 非 2xx → `FeaError("io")`。
- `Response`：`arrayBuffer()` + `compile`。
- `ArrayBuffer` / `ArrayBufferView`（Node 的 `fs.readFileSync` Buffer 即 `Uint8Array`）：`compile`。
- `WebAssembly.Module`：直接实例化。
- 只支持 **0 imports** 的自包含模块（有 imports → `abiMismatch`）；坏字节 / 非 wasm → `abiMismatch`。

**ABI 校验**：实例化后先调 `feajs_abi_version()`，必须 `=== 1`，否则抛
`FeaError`（`name = "FeaError"`、`code = "abiMismatch"`，消息 `plugin ABI mismatch: got <got>, want 1`）。
`manifest.abi_version` 若给出也必须为 `1`。

### 6.1 单轴材料（uniaxial，kind 缺省）

```js
import { readFileSync } from "node:fs";
import { loadWasmPlugin, Model, Truss, DisplacementControl, NewtonRaphson } from "fea.js";

const info = await loadWasmPlugin(readFileSync("apps/web/public/plugins/my-damper/plugin.wasm"), {
  manifest: { name: "my-damper", abi_version: 1, kind: "uniaxial",
              materials: [{ name: "MyDamper", kind: "uniaxial" }] },
});
// info = { name: "MyDamper", kind: "uniaxial", materials: ["MyDamper"], abiVersion: 1 }

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
n1.fix("all"); n2.fix("uy");
const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper" } }));
m.plainPattern().nodalLoad(n2, { fx: 1 });
const an = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
  algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 30 }),
});
an.run(1);
el.axialForce(); // 0.9952736318407962（stress(0.01)·A）
```

- 运行时读取插件导出的材料名（`feajs_material_name_ptr/len`）并构造共享原型：内部句柄保存在实例的
  **`Symbol("feajs.plugin.handle")` 属性**（`Object.keys` / 规格字符串属性复制无法触及；恶意规格
  `{ kind: "MyDamper", __h: 4 }` 无效，且 `copy_own_props` 额外跳过保留键 `__h` / `__proto__`）；
  首次调用时惰性 `feajs_create()`；`setTrialStrain / stress / tangent / getStrain / initialTangent /
  commit / revert / revertToStart / clone` 分别映射到 `feajs_call` 的 op 1..8 与 `feajs_clone`
  （取值类 op 用 `feajs_out_ptr()` 取输出地址，调用后重新取 `memory.buffer` 的 `DataView` 小端读取）。
- 随后自动调用 `registerUniaxialMaterial(name, proto)`；模型里用 `{ kind: name }` 即进入 `Truss` /
  `FiberSection` 等。`clone()` 走 `feajs_clone`（纤维截面每根纤维独立状态）。
- 名称解析：`opts.name` / `manifest.materials[0].name` 给出请求名时必须与插件导出名一致（不一致 →
  `abiMismatch`）；`opts.name` 与 manifest 名冲突 → `badArgs`；manifest 列出多个材料 → `badArgs`（ABI v1
  单材料）；未给名称时用插件导出名。
- **幂等 / 缓存**：`loadWasmPlugin` 按 `kind + name + source` 缓存 Promise：
  - URL 字符串 / `URL`：source 标识 = `url:<字符串>`；
  - `ArrayBuffer` / `ArrayBufferView`：`bytes:<字节数>:<FNV-1a 32 位内容哈希>`；
  - `Response` / `WebAssembly.Module`：不缓存（但仍由 `__feajsHasUniaxialMaterial` 幂等跳过注册）；
  - 同进程重复调用同一 source/name → 返回同一 `info` 对象（不重复实例化/注册）；并发调用共享同一
    in-flight Promise；失败时移除缓存项允许重试；manifest 版本校验在缓存命中之前。
  - **重名策略**：同进程同名（内置 / JS class / 插件）首次注册为准；`__feajsHasUniaxialMaterial(name)`
    为 true 时直接返回 info（不重复注册、不抛错）。同一 wasm 但请求不同 name（与导出名不一致）仍抛
    `abiMismatch`。示例 5 在同一常驻 Worker 连续运行两次均 `ok`（缓存命中、无第二次 wasm fetch）。
- **句柄释放**：材料句柄不做自动 `feajs_destroy`（未用 `FinalizationRegistry`）；实例/克隆存活期间句柄
  保留在线性内存中，页面卸载回收。长时间多实例场景请控制纤维/单元数量。

`plugins/my-damper`（`MyDamper`，BoucWen-like，默认常量）：状态 `eps_commit / z_commit / trial_strain /
z_trial`；`de = strain − eps_commit`、`denom = 1 + BETA·|de|`、`z = (z_commit + A·de)/denom`；
`stress = ALPHA·K0·trial_strain + (1−ALPHA)·K0·z_trial`；`tangent` 按当前状态重算 `dz`；`initial_tangent = K0`。
单步实测：`stress(0.01) = 0.9952736318407962`、`tangent(0.01) = 99.05707779510409`、`initialTangent = 100`。

### 6.2 自定义单元（element，`manifest.kind === "element"` 或 `opts.kind === "element"`）

```js
import { readFileSync } from "node:fs";
import { loadWasmPlugin, Model } from "fea.js";

const info = await loadWasmPlugin(readFileSync("apps/web/public/plugins/truss2/plugin.wasm"), {
  manifest: JSON.parse(readFileSync("apps/web/public/plugins/truss2/manifest.json", "utf8")),
});
// info = { name: "Truss2", kind: "element", elements: ["Truss2"], abiVersion: 1 }

const m = new Model({ ndm: 2, ndf: 2 });         // 插件单元要求 ndm=2, ndf=2
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 3, 4);
n1.fix("all");
const el = m.addElement({ kind: "Truss2", nodes: [n1, n2], ka: 100, kt: 40 });
m.plainPattern().nodalLoad(n2, { fx: 2, fy: 1 });
m.analysis("static", { solver: "bandGeneral" }).run(1);
el.force();        // Float64Array(4)：全局节点力 [f1x, f1y, f2x, f2y] = K·u
m.systemMatrix();  // 含该 4×4 刚度块（dof 编号 = 节点 tag 升序 × ndf）
```

- 加载器校验 `feajs_elem_nnodes / ndm / ndf === 2 / 2 / 2`（否则 `abiMismatch`），创建 bridge 工厂并
  `registerPluginElement(name, factory)`；`name` 来自 `opts.name` / `manifest.elements[0].name` /
  `feajs_elem_name_ptr/len`（多来源必须一致）。同名已注册（`__feajsHasPluginElement(name)`）直接返回
  info（首次注册为准，不重复注册/不抛错）；缓存策略同 §6.1。
- `m.addElement(spec)`：facade 检测到 `spec.kind` 是已注册插件单元 → `Model.__addPluginElement(spec)`：
  - 模型必须 `ndm = 2, ndf = 2`；`nodes` 为 2 个**不同**的 `Node` 句柄且属于当前模型；
  - `ka`、`kt` 必须为有限数；否则 `badArgs`；
  - 调 JS 工厂（校验坐标有限、`L > 1e-12`、`ka/kt`）得 bridge；工厂返回非对象 / 缺必需方法
    `stiffness` / `force` → `badArgs`（创建时即报错）；
  - `JsElement` 实现 `Element`：`type_name = "Truss2"`、`node_tags = [i, j]`、`num_dof = 4`、
    `update → bridge.update(coords, disp)`（可选）、`tangent_stiff → bridge.stiffness(coords)`（16 值）、
    `resisting_force → bridge.force(coords, disp)`（4 值）、`commit_state/revert_to_last_commit/
    revert_to_start → bridge.commit/revert/revertToStart`（可选）、`has_mass = false`；
    `clone_box` 协议：**优先**调用 bridge 可选 `clone()`（返回对象须为非 null/非数组对象且带
    `stiffness` / `force`）并登记为新 bridge id（保留 spec，复制状态）；bridge 无 `clone` / 抛异常 /
    返回非法值时**回退**重新调用注册 factory(spec)；仍失败视为 ABI 契约违约 panic。
    `Truss2` 无状态，两种路径等价。无 `axialForce/basicForce/section*/stress/strain`（`unimplemented`）、
    不支持 `eleLoad`。
- `manifest.elements[0]` 若给出 `nnodes/ndm/ndf` 必须为 `2`（否则 `abiMismatch`）；列出多个单元 → `badArgs`。
- 错误：插件方法返回长度不符 / 缺方法 → `FeaError("other")`；返回非有限 → `nonFinite`；JS 工厂以
  `code = "badArgs"` 抛错 → `badArgs`（消息保留）；factory 返回非对象或缺 `stiffness`/`force` → `badArgs`。

### 6.3 错误码一览（JS 运行时）

| 情形 | `FeaError.code` |
|---|---|
| `feajs_abi_version()` ≠ 1（`bad-abi.wasm` → 999） | `abiMismatch`（`plugin ABI mismatch: got 999, want 1`） |
| 缺必需 wasm 导出 / imports > 0 / 坏 wasm 字节 / manifest 版本或名称不一致 / 元素维度非 2/2/2 | `abiMismatch` |
| 未知选项 / 非法 source / 多材料或多单元 manifest / opts 与 manifest 名冲突 | `badArgs` |
| `fetch` 失败 / HTTP 非 2xx / 读取响应失败 | `io` |
| 材料方法返回非 0 状态码 / `feajs_create` 或 `feajs_clone` 返回 null | `other` |
| `addElement` 插件规格校验失败（缺 nodes / 节点数≠2 / 非 Node 句柄 / 重名节点 / 维度不符 / 缺 ka、
  kt / 非有限 / 零长度） / factory 返回非对象或缺 `stiffness`/`force` | `badArgs` |

> 重复加载同名插件不再报错：缓存命中/已注册（`__feajsHasUniaxialMaterial` / `__feajsHasPluginElement`）
> 直接返回同一/等价 info（首次注册为准）。

### 6.4 浏览器 demo（运行时 fetch 插件）

- `apps/web/public/plugins/{my-damper,truss2}/{plugin.wasm,manifest.json}` 为提交入库的静态资源；
  Vite 构建原样复制到 `dist/plugins/...`（`pnpm --filter feajs-web build`）。
- `apps/web/src/examples/example_plugin.js`（第 5 个示例「WASM 插件 · MyDamper 悬臂梁」）在 Worker 内
  `await fea.loadWasmPlugin("/plugins/my-damper/plugin.wasm", { manifest: {...} })`，建 Gate 同款
  `FiberSection + DispBeamColumn2D` 悬臂梁，10 步 `DisplacementControl`，返回 `mesh / supports / loads /
  frames（11 帧）/ summary（extra 含插件名/来源）/ logs`。
- Playwright E2E（`apps/web/e2e/simulator.spec.js`，共 **11 tests**）第 11 项验证：页面 ready 后清空记录，
  仅统计点击 Run 之后的请求——捕获 `/plugins/my-damper/plugin.wasm` 的 `resourceType = fetch` /
  HTTP 200 / `response.ok()`；运行 ok、summary 含 `MyDamper` / `plugin.wasm`、`framesRendered` 增长；
  **同一常驻 Worker 连续第二次点击 Run 仍 ok**（结果数值一致、缓存命中、不再新增插件 wasm fetch）；
  默认截图 `apps/web/test-results/m6-plugin.png`（不入库）。
- `pnpm --filter feajs-web test:e2e` 前 `scripts/ensure-fea-dist.mjs` 会检查上述静态插件产物存在
  （缺失提示 `pnpm build:plugins`）。

## 7. JS class 单轴材料（补充形态）

```js
import { registerUniaxialMaterial } from "fea.js";

registerUniaxialMaterial("MyDamper", {
  eps_commit: 0, z_commit: 0, trial_strain: 0, z_trial: 0,   // 初始状态（实例自有属性）
  setTrialStrain(strain) { /* this.* 更新 */ },
  getStrain() { return this.trial_strain; },
  stress() { /* 返回应力 */ },
  tangent() { /* 返回切线 */ },
  initialTangent() { return 100; },
  commit() { /* ... */ },
  revert() { /* ... */ },
  revertToStart() { /* ... */ },
  clone() { const c = Object.create(this.__proto__); Object.assign(c, this); return c; },
});
// 模型中：material: { kind: "MyDamper" }
```

- 必需方法：`setTrialStrain(strain, rate)` · `stress()` · `tangent()` · `commit()` · `revert()`；
  可选：`getStrain()` · `initialTangent()` · `revertToStart()` · `clone()`。
- 实例由 `Object.create(proto)` 创建并浅拷贝规格对象中除 `kind` 外的自有可枚举属性（保留键 `__h` /
  `__proto__` 始终跳过，防注入/原型污染）；状态必须写在 `this` 自有属性上；注册名非空且不得与内置或
  已注册名重名（`badArgs`）；缺失方法 → `badArgs` 并列出方法名。
- JS 方法抛异常 → `FeaError("other")`（消息含材料名与异常信息）；`stress()/tangent()` 抛异常 → `NaN`
  （下游 `nonFinite` / 不收敛）；`clone()` 缺省或失败 → 浅拷贝兜底。
- 示例：`examples/js_material_damper.js`、`tests/js/m6_js_material.test.ts`。

## 8. 四形态 Gate 数字表

同一 `MyDamper`（`K0=100, ALPHA=0.05, A=1.0, BETA=0.5`）进入 `FiberSection2D`（`RectPatch y∈[-1,1],
z∈[-0.5,0.5], 4×1`）+ `DispBeamColumn2D`（`Lobatto 5`）悬臂梁（节点 1 `(0,0)` 固支、节点 2 `(100,0)`），
`Plain` 参考荷载节点 2 `[0,1,0]`，`DisplacementControl` 节点 2 `uy` 每步 `+0.5` × 10 步，
`NewtonRaphson(1e-9, 30)`；基准 `tests/golden/M6_four_forms.json`（容差 `rtol=atol=1e-14`）。

| 形态 | 对照 | 最大绝对差 | 测试 |
|---|---|---|---|
| (a) Rust 内置 `MyDamperRef` | vs golden | **`0e0`** | `crates/feajs-plugin-host/tests/four_forms.rs` |
| (b) 原生 dylib `plugins/my-damper` | vs builtin / golden | **`0e0`** / `0e0` | 同上 |
| (c) WASM 插件 `my-damper.wasm` | vs golden | **`0e0`** | `tests/js/m6_four_forms.test.ts` |
| (d) JS class `MyDamperJs` | vs golden | **`0e0`** | 同上 |
| wasm vs JS class（直接） | — | **`0e0`** | 同上 |

- 每步 2 次 Newton 迭代（`iterations = [2 × 10]`）；`u_final = [0, 0, 0, −9.196640101745747e-19, 5.0,
  0.07499828576360193]`；`t_final = 9.373071549714626e-4`。
- 容差口径：golden 记 `rtol = atol = 1e-14`；Rust 断言用 `atol + rtol·max(|a|,|b|)`，JS 断言用更严格的
  绝对差 `max|a−b| ≤ 1e-14`（不放大相对容差）；实测差全为 `0e0`。
- JS class 形态注册名用 `MyDamperJs`（同进程避免与 wasm 注册的 `MyDamper` 重名），公式逐字同序。

## 9. 性能、沙箱与限制

- **跨界成本**：JS class / WASM 插件（uniaxial）每次材料调用经 JS 胶水跨 wasm 边界（一次
  `feajs_call` + 一次 `DataView` 读取）≈ 微秒量级；纤维数 × 单元数 × 迭代步会放大。性能敏感模型优先
  内置材料或原生 dylib；WASM 插件适合浏览器里「运行时加载自定义材料/单元」。
- **f64 拷贝**：`stiffness` 返回 16 个 `f64`、`force` 返回 4 个 `f64`，每次装配/迭代都从 wasm 静态缓冲
  拷贝到 JS `Float64Array` 再进入 Rust；无零拷贝共享内存。
- **JS 层不是安全边界 / 不是沙箱**：插件 wasm 以完整 wasm 权限运行（无 imports、不能访问宿主内存以外
  资源，但可耗 CPU/内存）；JS class 直接执行任意 JS。脚本/插件需来自可信来源；浏览器 demo 的 Worker 超时
  会终止并重建 Worker（默认 30 s，`window.__feajsTimeoutMs` 可覆盖）。
- **无参数插件材料**：ABI v1 `create()` 不带参数，材料用插件内默认常量；带参数插件留后续 ABI。
- **句柄不自动释放**（WASM uniaxial）：见 §6.1；原生 dylib 的 `PluginUniaxialMaterial::drop` 调
  `destroy`。
- **原生线程安全契约**：同一句柄不得跨线程并发调用；不同句柄可并发；插件不得让 panic 跨过 `extern "C"`。
- **WASM 限制**：仅 0 imports 自包含模块；单线程（`static mut` 输出缓冲）；ABI 版本必须为 1；
  一个 `.wasm` 导出一个单轴材料（或一个 2 节点 2D 单元）。
- **自定义单元（示例）**：运行时只支持 2 节点、`ndm=2, ndf=2` 的插件单元；无质量、无 `axialForce /
  basicForce / sectionForce / stress / strain`、不支持 `eleLoad`；`clone_box` 优先 bridge.clone()、
  失败回退重调 factory，均失败视为 ABI 契约违约 panic。
- **清洁室与许可证**：仅 MIT OR Apache-2.0；无 OpenSees 代码/头文件；C 头为独立编写。
- **插件 / JS class 自定义对象不可快照（save / restore）**：`m.toJSON()` / `m.saveBinary()` 遇到插件（原生 dylib / WASM）或 JS class（`registerUniaxialMaterial`）自定义材料/单元时明确抛 `FeaError("unimplemented")`，消息 `cannot serialize …` 且含 `type_name`（不静默丢状态）；插件 ABI v1 无状态字节协议，跨进程也无法靠 registry 重建。含 `recorder` / `envelopeRecorder` / `uniformExcitation` 的模型同样拒绝快照。内置 6 单轴材料 + `ElasticIsotropic` + `FiberSection2D`/`ElasticMembranePlateSection` + 12 内置单元 + `PlainPattern` 系列完整支持（详见 `docs/specs/M6-5-save-restore.md`）。

## 10. 构建与验证命令（Windows / git-bash）

```bash
export PATH="$HOME/.cargo/bin:$PATH"; cd /d/OpenSeesRust

cargo build -p my-damper -p bad-abi -p bad-short-abi -p bad-clone -p truss2
cargo build -p my-damper -p truss2 -p bad-abi --target wasm32-unknown-unknown --release
cargo test --workspace                                   # 366 passed / 0 failed / 2 ignored（M6.5 审查修订后）
cargo test -p feajs-cli --test cli -- --ignored          # CLI 模板真实 cargo build 冒烟（1 passed）
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
env -u NODE_OPTIONS pnpm build:plugins                   # 复制插件产物到 apps/web/public 与 tests/assets
env -u NODE_OPTIONS pnpm --filter fea.js build:release
env -u NODE_OPTIONS pnpm --filter feajs-web check:budget # raw 1,289,395 B / gzip-9 446,118 B（M6.5 修订后）
env -u NODE_OPTIONS pnpm test                            # 29 files / 185 tests
node examples/*.js                                       # 27/27
env -u NODE_OPTIONS pnpm --filter feajs-web build
env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e     # 11 passed
env -u NODE_OPTIONS pnpm docs:build
```

## 11. 后续（M6.5 已完成 / M7）

- **M6.5 save / restore（已完成）**：`Model.toJSON()/fromJSON()` + `Model.saveBinary()/loadBinary()`（`FEAJSNAP` 二进制帧 + `(type_name, tag, payload)` + FNV-1a-32 + LE）；插件/JS class 自定义对象不能快照（明确 `unimplemented`），详见 `docs/specs/M6-5-save-restore.md` 与 `docs/MILESTONE-M6.5.md`。
- **M6 第二批**：元素/截面注册表、ND 材料插件、带参数插件 ABI、插件显式释放/热重载、更多示例单元。
- **M7**：更多材料/单元/算法（见 `docs/02-feajs-开发计划.md` §M7）。
