# fea.js 插件指南（初版 · M6-02）

> 状态：M6-02 原生动态库形态已可用（C ABI v1 + `feajs-plugin-sdk` + `feajs-plugin-host` +
> `feajs plugin new`）；WASM 插件运行时与 JS class 以外的插件种类见文末「路线与限制」。
> 深入设计/字段布局/错误映射见 `docs/specs/M6-02-plugin-abi-dylib-sdk.md`。

插件是「外部提供的材料」：内置材料与插件材料在 `Session`/`Registry` 里走同一条创建路径
（`Registry::create_uniaxial` → `Box<dyn UniaxialMaterial>`），因此可进入 `Truss`、`FiberSection`
（`RectPatch`/`StraightLayer`/`CircPatch`）→ `DispBeamColumn2D`/`ForceBeamColumn2D` 等任何接受
单轴材料的位置。

## 1. 四种形态总览

| 形态 | 编译方式 | 加载方式 | 状态 |
|---|---|---|---|
| **A. Rust 内置** | 编译进二进制（`feajs-materials::builtin_registry()`） | `Session::new` 默认注册表 | 已实现（M6-01） |
| **B. 原生动态库（dylib）** | `crate-type = ["cdylib"]`，C ABI v1 | `feajs_plugin_host::LoadedPlugin::load(path)` → `install(&mut registry)` | **已实现（M6-02）** |
| **C. WASM 插件** | `feajs-plugin-sdk` 模板，`wasm32-unknown-unknown` | 浏览器 `WebAssembly.instantiateStreaming` + `manifest.json` | ABI 常量/导出已生成；运行时 **M6-03** |
| **D. JS class** | 无需编译：`fea.registerUniaxialMaterial(name, proto)` | 直接注册到 wasm 侧注册表 | 已实现（M6-01） |

四种形态的 Gate：同一 `MyDamper` 材料进入同一 `FiberSection` + `DispBeamColumn2D` 悬臂梁，
结果逐位一致（≤1e-14）。M6-02 已锁定「Rust 内置 vs dylib」最大差 **0**，并入库
`tests/golden/M6_four_forms.json` 供 M6-03 的 wasm / JS class 形态复用。

## 2. C ABI v1（`feajs-plugin-abi`）

C 头文件：`crates/feajs-plugin-abi/include/feajs_plugin.h`；Rust 定义：
`crates/feajs-plugin-abi/src/lib.rs`（两者逐字段一致，64 位布局由单测锁定）。

### 2.1 常量与入口

| 名称 | 值 |
|---|---|
| `FEAJS_PLUGIN_ABI_VERSION` | `1` |
| `FEAJS_OK` / `FEAJS_ERR` | `0` / `1` |
| 入口符号 | `feajs_plugin_entry`：`const FeajsPluginV1 *feajs_plugin_entry(void)` |
| 入口 Rust 签名 | `#[no_mangle] pub unsafe extern "C" fn feajs_plugin_entry() -> *const FeajsPluginV1` |

`FeajsStr { const uint8_t *ptr; size_t len; }`：UTF-8 字节 + 长度（不要求 nul 终止；插件返回的
字符串须在插件卸载前有效，通常为静态字面量）。

### 2.2 结构体字段（64 位大小）

**`FeajsUniaxialVtable`（112 B）**——插件提供的静态只读函数表，**全部字段必须非空**：

| 字段 | 签名 | 说明 |
|---|---|---|
| `abi_version` | `uint32_t` | 必须 = 1 |
| `size` | `size_t` | 必须 ≥ `sizeof(FeajsUniaxialVtable)` |
| `type_name` | `FeajsStr (*)(void)` | 材料类型名（如 `MyDamper`） |
| `create` | `void *(*)(void)` | 创建零状态句柄（失败 null） |
| `destroy` | `void (*)(void *)` | 销毁句柄（null 安全） |
| `clone` | `void *(*)(const void *)` | 克隆句柄（独立新句柄；失败 null） |
| `set_trial_strain` | `int32_t (*)(void *, double strain, double rate)` | 设 trial 应变；返回状态码 |
| `strain` | `double (*)(const void *)` | 当前 trial 应变 |
| `stress` | `double (*)(const void *)` | 当前 trial 应力 |
| `tangent` | `double (*)(const void *)` | 当前切线模量 `∂σ/∂ε` |
| `initial_tangent` | `double (*)(const void *)` | 初始切线模量 |
| `commit_state` | `int32_t (*)(void *)` | trial → lastCommit |
| `revert_to_last_commit` | `int32_t (*)(void *)` | trial 回滚到 lastCommit |
| `revert_to_start` | `int32_t (*)(void *)` | 回滚到初始（零）状态 |

**`FeajsHostApi`（40 B）**——宿主在 `init` 调用期间传入（插件不得保存其指针）：

| 字段 | 签名 | 说明 |
|---|---|---|
| `abi_version` / `size` | `uint32_t` / `size_t` | = 1 / `sizeof(FeajsHostApi)` |
| `host_ctx` | `void *` | 宿主不透明上下文，原样回传给回调 |
| `register_uniaxial` | `int32_t (*)(void *host_ctx, FeajsStr name, const FeajsUniaxialVtable *vtable, void *user)` | 登记材料（`user` 保留，传 null） |
| `log` | `void (*)(void *host_ctx, uint32_t level, FeajsStr msg)` | 日志（0=debug/1=info/2=warn/3=error） |

**`FeajsPluginV1`（48 B）**——入口返回其静态只读实例指针：

| 字段 | 签名 | 说明 |
|---|---|---|
| `abi_version` / `size` | `uint32_t` / `size_t` | = 1 / `sizeof(FeajsPluginV1)` |
| `name` | `FeajsStr` | 插件名（如 `my-damper`） |
| `init` | `int32_t (*)(const FeajsHostApi *host)` | 必填；登记全部材料，返回 `FEAJS_OK` |
| `shutdown` | `void (*)(void)` | 可选；卸载前调用（此时已无材料/工厂存活） |

### 2.3 宿主加载与错误语义

`feajs_plugin_host::LoadedPlugin::load(path)`：

1. 打开动态库（失败 → `FeaError::Io`，消息 `plugin load failed: ...`）；
2. 取 `feajs_plugin_entry` → 校验 `abi_version == 1`、`size`、`init` 非空、插件名合法；
3. 调用 `init(&host)`，在 `register_uniaxial` 回调中校验 vtable（`abi_version`/`size`/全部函数
   指针非空/名称非空不重名/`type_name()` 合法）并登记；
4. 之后 `LoadedPlugin::{plugin_name, material_names, create_uniaxial, install}` 可用。

| 情形 | 错误 |
|---|---|
| 动态库打不开 | `Io`（`code() == "io"`） |
| `abi_version` 不符（如 `bad-abi` 的 999） | `AbiMismatch { got: 999, want: 1 }`（`code() == "abiMismatch"`，消息 `plugin ABI mismatch: got 999, want 1`） |
| 缺入口符号 / 入口 null / `size` 不足 / `init` 缺失 | `AbiMismatch { got: 0, want: 1 }` |
| vtable 缺失必需函数指针 | `Other`（消息含缺失字段名） |
| 未知材料 / 重名 / 非空参数 | `BadArgs` |
| 插件方法返回非 0 状态码 / `create()` null | `Other`（消息含插件名、材料名、方法/状态码） |
| 非有限 strain/rate | `NonFinite`（调用插件前拦截） |
| `clone` 返回 null | `panic!`（ABI 违约；`clone_box` 无 `Result`） |

### 2.4 生命周期与安全契约

- **库驻留**：`LoadedPlugin`、已安装的 `Registry` 工厂、每个插件材料实例共享
  `Arc<PluginInner>`（含 `libloading::Library`）；`drop(plugin)` 后已安装注册表仍可使用。
  最后一个引用释放时先调用插件 `shutdown`，再卸载动态库。
- **句柄所有权**：材料句柄由插件 `create`/`clone` 产生，宿主 `Drop` 调 `destroy`；句柄对宿主
  不透明。
- **线程模型**：同一句柄不得跨线程并发调用；不同句柄可并发（宿主把材料包装为 `Send`；SDK 宏
  生成的包装按句柄调用、无共享可变状态）。插件不得让 panic 跨过 `extern "C"`（release
  `panic = "abort"`）。
- **无参数**：C ABI v1 的 `create()` 不带参数，插件材料使用插件内默认常量；`install` 的工厂
  收到非空 `Params` 返回 `BadArgs`（`create_uniaxial(name)` 只按名字创建）。

## 3. 用 SDK 写插件（`feajs-plugin-sdk`）

插件 crate 的 `Cargo.toml`：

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
pub struct MyDamper {
    eps_commit: f64,
    z_commit: f64,
    trial_strain: f64,
    z_trial: f64,
}

impl PluginUniaxial for MyDamper {
    fn new_default() -> Self {
        Self { eps_commit: 0.0, z_commit: 0.0, trial_strain: 0.0, z_trial: 0.0 }
    }
    fn set_trial_strain(&mut self, strain: f64, _rate: f64) -> Result<(), String> { /* ... */ Ok(()) }
    fn strain(&self) -> f64 { self.trial_strain }
    fn stress(&self) -> f64 { /* ... */ 0.0 }
    fn tangent(&self) -> f64 { /* ... */ 100.0 }
    fn initial_tangent(&self) -> f64 { 100.0 }
    fn commit_state(&mut self) -> Result<(), String> { /* ... */ Ok(()) }
    fn revert_to_last_commit(&mut self) -> Result<(), String> { /* ... */ Ok(()) }
    fn revert_to_start(&mut self) -> Result<(), String> { /* ... */ Ok(()) }
}
```

要点：

- `PluginUniaxial: Clone + Send + 'static`：`#[derive(Clone)]` 必须保留（宿主 `cloneBox` 与插件
  `clone` 都依赖完整状态复制）；`new_default()` 返回零状态；`Err(String)` 映射为非 0 状态码。
- `#[feajs_plugin(name = "...", plugin = "...")]`：`name` = 材料注册名（缺省结构体名）；
  `plugin` = 插件名（缺省 `name`）；作用于非泛型 struct；一个 crate 只能有一个。
- 宏生成内容：
  - **native**：`#[no_mangle] pub unsafe extern "C" fn feajs_plugin_entry()` + 静态
    `FeajsPluginV1`/`FeajsUniaxialVtable` + 包装函数（`create` = `Box::into_raw(new_default)`、
    `destroy` = `Box::from_raw`、`clone` = `Clone::clone`；`init` 调 `register_uniaxial`）。
  - **wasm32**：`feajs_abi_version` / `feajs_material_name_ptr` / `feajs_material_name_len` /
    `feajs_create` / `feajs_call` / `feajs_clone` / `feajs_destroy`（`feajs_call(handle, op,
    arg0, arg1, out)` 的 op 常量见 ABI 头文件：1=set_trial_strain、2=stress、3=tangent、
    4=commit、5=revert、6=strain、7=initial_tangent、8=revert_to_start、9=clone 保留；
    克隆请用 `feajs_clone`）。

构建：

```bash
cargo build -p my-damper                              # 原生 cdylib
cargo build -p my-damper --target wasm32-unknown-unknown --release   # .wasm 插件
```

## 4. `feajs plugin new` 模板

```bash
feajs plugin new <dir> [--name <name>] [--material <StructName>]
```

- `--name` 缺省从目录名推导（须匹配 `[a-z][a-z0-9_-]*`）；`--material` 缺省 name 的 PascalCase
  （`my-x` → `MyX`）。
- 生成 `Cargo.toml`（cdylib + `path = "../../crates/feajs-plugin-{abi,sdk}"`）、`src/lib.rs`
  （`#[feajs_plugin]` + 线性弹性材料骨架）、`manifest.json`、`README.md`。
- 目标目录已存在且非空 → 报错退出、不覆盖；非法名称/选项/缺目录 → 非 0 退出并打印中文错误。
- 模板默认在仓库 `plugins/<name>/` 下可直接构建（`cargo build -p <name>`）；生成到仓库外时按
  README 修改 `Cargo.toml` 的依赖 path。

示例输出：

```text
已生成插件「my-widget」（材料 MyWidget）到 plugins/my-widget:
  - Cargo.toml
  - src/lib.rs
  - manifest.json
  - README.md
下一步（在 fea.js 仓库根）: cargo build -p my-widget
```

## 5. `my-damper` 示例

`plugins/my-damper` 实现 BoucWen-like 单轴材料 `MyDamper`：

- 常量：`K0 = 100.0`、`ALPHA = 0.05`、`A = 1.0`、`BETA = 0.5`；
- 状态：`eps_commit`、`z_commit`、`trial_strain`、`z_trial`（初值 0）；
- `set_trial_strain(strain, _rate)`：
  `de = strain - eps_commit`；`ad = |de|`；`denom = 1 + BETA*ad`；
  `z = (z_commit + A*de)/denom`；`sgn = if de >= 0 {1} else {-1}`；
  `dz = (A*denom - (z_commit + A*de)*BETA*sgn)/(denom*denom)`；
- `stress = ALPHA*K0*trial_strain + (1-ALPHA)*K0*z_trial`；
  `tangent = ALPHA*K0 + (1-ALPHA)*K0*dz`（按当前状态重算 dz）；`initial_tangent = K0 = 100.0`；
- `commit_state`：`eps_commit = trial_strain; z_commit = z_trial`；
  `revert_to_last_commit`：`trial_strain = eps_commit; z_trial = z_commit`；
  `revert_to_start`：四字段清零。
- `manifest.json`：`{ "name": "my-damper", "version": "0.1.0", "abi_version": 1, "materials":
  [{ "name": "MyDamper", "kind": "uniaxial" }] }`。

宿主安装（Rust）：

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
assert_eq!(mat.type_name(), "MyDamper");
let (stress, tangent) = (mat.stress(), mat.tangent());
// stress = 0.9952736318407962, tangent = 99.05707779510409
```

`plugins/bad-abi` 返回 `abi_version = 999`，用于验证
`FeaError::AbiMismatch { got: 999, want: 1 }`。

## 6. 四形态 Gate 与 golden

`tests/golden/M6_four_forms.json` 锁定模型（2D 悬臂梁：节点 1 `(0,0)` 固支、节点 2 `(100,0)`；
`DispBeamColumn2D` + `FiberSection2D` `RectPatch y∈[-1,1], z∈[-0.5,0.5], 4×1` + `MyDamper`；
`Lobatto 5`；`Plain` 参考荷载 `[0,1,0]`；`DisplacementControl` 节点 2 `uy` 每步 +0.5 × 10 步；
`NewtonRaphson(1e-9, 30)`）与结果（`u_final`、`reactions_final`、`basic_force_final`、
`section_force_final`、`section_deformation_final`、`steps[]`；容差 1e-14）。

M6-02 实测：Rust 内置 vs dylib 最大绝对差 **0**（10 步每步 2 次 Newton 迭代；
`u_final = [0, 0, 0, -9.196640101745747e-19, 5.0, 0.07499828576360193]`）。
M6-03 将用同一材料公式与模型对 wasm 插件与 JS class 形态与 golden 对照。

## 7. 限制与路线

- **M6-02 限制**：只支持单轴材料；插件材料无参数（默认常量）；native 线程模型假定同一句柄不并发；
  Windows 上 `cargo test --workspace` 前需 `cargo build -p my-damper -p bad-abi`；`libloading`
  固定 `0.8.5`（Windows-gnu 工具链无 binutils，0.8.6+ 的 raw-dylib 触发 `dlltool` 失败）。
- **M6-03 待做**：WASM 插件运行时（`WebAssembly.instantiateStreaming` + `manifest.json` +
  `WasmUniaxialMaterial` 适配器 + 浏览器/Node 加载示例）、示例自定义单元插件 `plugins/truss2`、
  JS class 形态加入四形态 Gate（复用 `M6_four_forms.json`）、`site/` 用户文档同步。
- **后续**：ND 材料 / 截面 / 元素插件；带参数插件材料；热重载；`Registry` 元素/截面注册表
  （M6 第二批）。
