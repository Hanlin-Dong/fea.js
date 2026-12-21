# M6-02 · 插件 C ABI v1 + 原生动态库宿主加载器 + `feajs-plugin-sdk` + 测试插件 `my-damper`

> 状态：已实现 + 独立审查修订（M6-02 提交 `0014e0a`；M6-01+02+03 整体独立审查结论
> 「0 Blocker / 4 Major / 5 Minor / 3 Nit，修订 4 Major 后可通过」→ 本切片相关修订已落地：
> ABI 公共前缀 `FeajsAbiHeader` + `check_header` 前置校验（短表不越界读、`plugins/bad-short-abi`）、
> `init` 失败先调 `shutdown`、坏 `clone` 前置校验 + `plugins/bad-clone` 测试、名称进程内 intern、
> CLI 模板独立 `[workspace]` + `cargo build --manifest-path` 真实构建冒烟；审查修订随后的提交）。
> 范围：`crates/feajs-plugin-abi`（C ABI v1 + C 头 + WASM ABI 常量）·
> `crates/feajs-plugin-sdk` + `crates/feajs-plugin-sdk-macros`（`#[feajs_plugin]`）·
> `plugins/my-damper`（`MyDamper`）· `plugins/bad-abi` · `crates/feajs-plugin-host`（`libloading` 加载器）·
> `crates/feajs-cli` `feajs plugin new` · Rust 侧四形态 Gate 的「内置 vs dylib」与
> `tests/golden/M6_four_forms.json`（M6-03 的 wasm / JS class 形态复用）。

## 1. 目标与非目标

**目标**

1. `feajs-plugin-abi`：真实 C ABI v1（不依赖 `feajs-core`，插件侧独立可用）：
   `FeajsStr` · `FeajsAbiHeader`（公共前缀 `{ abi_version: u32, size: usize }` + `check_header::<T>`）·
   `FeajsUniaxialVtable` · `FeajsHostApi` · `FeajsPluginV1` · 状态码 ·
   入口符号名 · WASM 插件 ABI 预留常量与导出名约定 · C 头
   `crates/feajs-plugin-abi/include/feajs_plugin.h`（与 Rust 定义逐字段一致）。
2. `feajs-plugin-sdk`：插件作者用的 `PluginUniaxial` trait（不依赖 `feajs-core`）+ 过程宏
   `#[feajs_plugin(name = "...", plugin = "...")]`：native 生成 `feajs_plugin_entry` +
   静态 vtable；`cfg(target_arch = "wasm32")` 生成 7 个 WASM 导出（供 M6-03 运行时）。
3. 示例插件 `plugins/my-damper`（cdylib，BoucWen-like `MyDamper`）与测试插件
   `plugins/bad-abi`（`abi_version = 999`）、`plugins/bad-short-abi`（`abi_version = 1, size = 8`
   的 16 B 短表）、`plugins/bad-clone`（`clone` 返回 null）；`manifest.json` + README。
4. `feajs-plugin-host`（native）：`LoadedPlugin::load(path)` 用 `libloading` 打开动态库、
   校验 ABI、调用 `init` 收集材料 vtable；`plugin_name/material_names/create_uniaxial/install`；
   `PluginUniaxialMaterial` 实现 `UniaxialMaterial`（`Arc<PluginInner>` 保活动态库）。
5. `feajs plugin new <dir> [--name <name>] [--material <StructName>]` 生成可独立构建的
   插件模板（`Cargo.toml` 自带 `[workspace]` / `src/lib.rs` / `manifest.json` / `README.md`；
   生成到仓库 `plugins/<name>/` 后用 `cargo build --manifest-path plugins/<name>/Cargo.toml`）。
6. Rust Gate：同一 `MyDamper` 以「Rust 内置」与「dylib 插件」两形态进入同一
   `FiberSection2D` + `DispBeamColumn2D` 悬臂梁，`DisplacementControl` 10 步，结果差 ≤ 1e-14
   （实测 **0** / 位级一致）；生成 `tests/golden/M6_four_forms.json`。
7. `docs/plugins.md` 初版（M6-03 续完）。

**非目标（本切片不做，留 M6-03 / 后续）**

- WASM 插件**运行时**（浏览器/Node 加载 `.wasm`、`WasmUniaxialMaterial` 适配器、`manifest.json`
  自动发现、`WebAssembly.instantiateStreaming` 路径）——本切片只定义 ABI 常量并生成 wasm 导出，
  已在 wasm32 目标编译 + Node 冒烟验证导出可用（§4.4）。
- 示例自定义单元插件 `plugins/truss2`；元素/截面注册表扩展点（`Registry` 第二批）；
  ND 材料插件；带参数插件材料；插件热重载/卸载 API。
- 浏览器侧 UI / 文档站点（`site/` 未改动）。

## 2. C ABI v1（`feajs-plugin-abi`）

crate 无任何依赖（`std` 以外）；`#![allow(clippy::missing_safety_doc)]`。C 头文件：
`crates/feajs-plugin-abi/include/feajs_plugin.h`。

### 2.1 常量

| 常量 | 值 | 说明 |
|---|---|---|
| `FEAJS_PLUGIN_ABI_VERSION` | `1u32` | 当前 ABI 版本（所有 `abi_version` 字段必须等于它） |
| `FEAJS_OK` / `FEAJS_ERR` | `0i32` / `1i32` | 状态码（非 0 一律失败） |
| `FEAJS_PLUGIN_ENTRY_SYMBOL` | `b"feajs_plugin_entry\0"` | 入口符号（nul 终止，`libloading::Library::get` 用） |
| `FEAJS_PLUGIN_ENTRY_NAME` | `"feajs_plugin_entry"` | 入口符号名（不含 nul） |

### 2.2 结构体（`#[repr(C)]`，64 位布局由 abi 单测逐字段锁定）

```rust
#[repr(C)] pub struct FeajsAbiHeader {            // 16 B（公共前缀）
    pub abi_version: u32,                         // offset 0
    pub size: usize,                              // offset 8
}
#[repr(C)] pub enum AbiHeaderError { Null, VersionMismatch { got: u32 }, SizeTooSmall { got: usize, want: usize } }
/// `unsafe fn check_header<T>(ptr: *const T) -> Result<FeajsAbiHeader, AbiHeaderError>`
/// 只读取 `size_of::<FeajsAbiHeader>()` 字节（`ptr::read_unaligned`），校验 `abi_version == 1`
/// 且 `size >= size_of::<T>()`；通过后调用方才可按完整 T 复制（建议 `read_unaligned`）。
```

- **前置校验契约（防短表越界 UB）**：`FeajsUniaxialVtable` / `FeajsHostApi` / `FeajsPluginV1` 的
  前两字段布局与 `FeajsAbiHeader` 相同。宿主加载器（entry / vtable）与 SDK 宏 `init`（host）都必须
  **先** `check_header` 只读前缀，通过后才读取完整结构；短表（如 `size = 8` 的 16 B 前缀对象）在拒绝前
  只被读 16 B：宿主返回 `AbiMismatch { got: 0, want: 1 }`，插件 `init` 返回 `FEAJS_ERR`。

```rust
#[repr(C)] pub struct FeajsStr { pub ptr: *const u8, pub len: usize }                 // 16 B
```

- UTF-8 字节 + 长度；**不要求 nul 终止**；`len == 0` 时 `ptr` 可为 null。
- `FeajsStr::from_str(&str) -> FeajsStr`（`const fn`，借用不复制；调用方保证生命周期覆盖使用期，
  插件返回的字符串须在插件卸载前有效——通常为 `'static` 字面量）；`FeajsStr::empty()`。

```rust
#[repr(C)] pub struct FeajsUniaxialVtable {      // 112 B
    pub abi_version: u32,                        // offset 0
    pub size: usize,                             // offset 8（>= size_of::<FeajsUniaxialVtable>()）
    pub type_name: Option<unsafe extern "C" fn() -> FeajsStr>,                 // 16
    pub create: Option<unsafe extern "C" fn() -> *mut c_void>,                 // 24
    pub destroy: Option<unsafe extern "C" fn(*mut c_void)>,                    // 32
    pub clone: Option<unsafe extern "C" fn(*const c_void) -> *mut c_void>,     // 40
    pub set_trial_strain: Option<unsafe extern "C" fn(*mut c_void, f64, f64) -> i32>, // 48
    pub strain: Option<unsafe extern "C" fn(*const c_void) -> f64>,            // 56
    pub stress: Option<unsafe extern "C" fn(*const c_void) -> f64>,            // 64
    pub tangent: Option<unsafe extern "C" fn(*const c_void) -> f64>,           // 72
    pub initial_tangent: Option<unsafe extern "C" fn(*const c_void) -> f64>,   // 80
    pub commit_state: Option<unsafe extern "C" fn(*mut c_void) -> i32>,        // 88
    pub revert_to_last_commit: Option<unsafe extern "C" fn(*mut c_void) -> i32>, // 96
    pub revert_to_start: Option<unsafe extern "C" fn(*mut c_void) -> i32>,     // 104
}
```

- `Option<fn>` 与裸函数指针同尺寸（可空指针优化，abi 单测断言），用于 FFI 表示；
  **vtable 必须全部提供**（宿主加载时逐字段校验非空，见 §5.3）。
- 句柄约定：`*mut c_void` 为插件拥有的不透明材料句柄；`create`/`clone` 产生新句柄，
  `destroy` 释放（null 安全）；宿主绝不解释句柄内容。
- 空句柄安全：`destroy` no-op；`strain`/`stress`/`tangent`/`initial_tangent` 返回 `0.0`；
  其余返回 `FEAJS_ERR`。宿主不会主动传 null。

```rust
#[repr(C)] pub struct FeajsHostApi {             // 40 B
    pub abi_version: u32,                        // 0
    pub size: usize,                             // 8
    pub host_ctx: *mut c_void,                   // 16
    pub register_uniaxial: Option<unsafe extern "C" fn(
        host_ctx: *mut c_void, name: FeajsStr,
        vtable: *const FeajsUniaxialVtable, user: *mut c_void) -> i32>,        // 24
    pub log: Option<unsafe extern "C" fn(host_ctx: *mut c_void, level: u32, msg: FeajsStr)>, // 32
}
```

- 仅在 `init` 调用期间有效；插件不得保存指向该表的指针。`user` 保留（M6-02 传 null）。
- `log`：`level` 0=debug / 1=info / 2=warn / 3=error；宿主收集（最多 256 条）。

```rust
#[repr(C)] pub struct FeajsPluginV1 {            // 48 B
    pub abi_version: u32,                        // 0
    pub size: usize,                             // 8
    pub name: FeajsStr,                          // 16
    pub init: Option<unsafe extern "C" fn(host: *const FeajsHostApi) -> i32>, // 32
    pub shutdown: Option<unsafe extern "C" fn()>, // 40
}
```

- 入口：`FEAJS_EXPORT const FeajsPluginV1 *feajs_plugin_entry(void)`（Rust：`#[no_mangle] pub
  unsafe extern "C" fn feajs_plugin_entry() -> *const FeajsPluginV1`）。
- 返回指向插件内**静态只读**描述表的指针；`abi_version == 1`、`size >= 48`、`init` 非空、
  `name` 合法 UTF-8 非空为有效插件。
- `shutdown` 可选：宿主在卸载动态库前、所有材料实例/工厂均已释放后调用一次。

### 2.3 安全契约与生命周期

- **只读静态描述表**：`FeajsStr` / `FeajsUniaxialVtable` / `FeajsHostApi` / `FeajsPluginV1` 在本
  crate 内 `unsafe impl Send + Sync`（安全前提：构建后不再修改；指针指向 `'static` 只读数据）。
  因此插件可直接写 `static VTABLE: FeajsUniaxialVtable = ...`。
- **对象所有权**：对象由插件创建、插件销毁；宿主只持有 `destroy`/`clone`/各方法回调。
- **字符串**：插件返回的 `FeajsStr` 指向静态数据；宿主在插件卸载前复制（`&'static str` 材料名
  在加载时 `Box::leak` 缓存）。
- **线程模型（native 单线程假设）**：同一句柄不得跨线程并发调用；不同句柄可并发。插件作者
  须保证 vtable 函数无共享可变状态（SDK 宏生成的包装只解引用各自句柄；`PluginUniaxial: Send`）。
- **panic**：插件不得让 panic 跨过 `extern "C"` 边界；release 构建 `panic = "abort"`（根
  `Cargo.toml` `[profile.release]`）。
- **生命周期**：宿主侧 `Arc<PluginInner>` 同时被 `LoadedPlugin`、安装到 `Registry` 的工厂闭包与
  每个 `PluginUniaxialMaterial` 持有；最后一个引用释放时 `PluginInner::drop` 先调 `shutdown`，
  随后 `Library` drop 卸载动态库（`libloading::Library` 在 drop 时关闭库）。

### 2.4 WASM 插件 ABI（预留常量；宏已在 wasm32 生成，运行时 M6-03）

| `feajs_call` op | 值 | 语义 |
|---|---|---|
| `FEAJS_WASM_OP_SET_TRIAL_STRAIN` | 1 | `arg0 = strain`、`arg1 = rate`；`out` 忽略；返回状态码 |
| `FEAJS_WASM_OP_STRESS` | 2 | `*out = stress()`（`out` 为 null → `FEAJS_ERR`） |
| `FEAJS_WASM_OP_TANGENT` | 3 | `*out = tangent()` |
| `FEAJS_WASM_OP_COMMIT` | 4 | `commit_state()` |
| `FEAJS_WASM_OP_REVERT` | 5 | `revert_to_last_commit()` |
| `FEAJS_WASM_OP_STRAIN` | 6 | `*out = strain()` |
| `FEAJS_WASM_OP_INITIAL_TANGENT` | 7 | `*out = initial_tangent()` |
| `FEAJS_WASM_OP_REVERT_TO_START` | 8 | `revert_to_start()` |
| `FEAJS_WASM_OP_CLONE` | 9 | 保留：`feajs_call` 收到返回 `FEAJS_ERR`；克隆用独立导出 `feajs_clone` |

WASM 导出函数名约定（`FEAJS_WASM_EXPORT_*` 常量与 C 头文件末尾）：

| 导出 | 签名（C） | 语义 |
|---|---|---|
| `feajs_abi_version` | `uint32_t feajs_abi_version(void)` | 返回 `1` |
| `feajs_material_name_ptr` | `const uint8_t *feajs_material_name_ptr(void)` | 材料名 UTF-8 静态字节指针 |
| `feajs_material_name_len` | `size_t feajs_material_name_len(void)` | 材料名字节长度 |
| `feajs_create` | `void *feajs_create(void)` | 新句柄（零状态） |
| `feajs_call` | `int32_t feajs_call(void *h, uint32_t op, double arg0, double arg1, double *out)` | 统一调用入口 |
| `feajs_clone` | `void *feajs_clone(const void *h)` | 克隆句柄（失败 null） |
| `feajs_destroy` | `void feajs_destroy(void *h)` | 释放句柄（null 安全） |
| `feajs_out_ptr` | `double *feajs_out_ptr(void)` | 静态可写 `f64` 输出单元地址（**M6-03 追加**；给 `feajs_call` 的取值类 op 当 `out`，JS 调用后重新取 `memory.buffer` 用 `DataView` 小端读取） |

材料名采用「指针 + 长度两函数」方案（不写线性内存固定 buffer；避免长度上限，宿主直接读
wasm 线性内存 `ptr..ptr+len` 解码 UTF-8）。

> **M6-03 追加说明**：`feajs_out_ptr` 是 ABI v1 的追加导出（`FEAJS_WASM_EXPORT_OUT_PTR`；ABI 版本仍为 1，
> 向后兼容新增）。`#[feajs_plugin]` wasm32 展开已生成该导出（静态 `f64`，`&raw mut` 取址）；JS 运行时
> `loadWasmPlugin` 要求它存在（缺失 → `abiMismatch`）。WASM 插件运行时、`plugins/truss2` 元素导出与
> `loadWasmPlugin` 的完整设计/错误映射见 `docs/specs/M6-03-wasm-plugins-and-gate.md` 与 `docs/plugins.md`。

## 3. `feajs-plugin-sdk` 与 `#[feajs_plugin]`

### 3.1 `PluginUniaxial` trait（不依赖 `feajs-core`）

```rust
pub trait PluginUniaxial: Clone + Send + 'static {
    fn new_default() -> Self;                                          // 零状态
    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), String>;
    fn strain(&self) -> f64;
    fn stress(&self) -> f64;
    fn tangent(&self) -> f64;
    fn initial_tangent(&self) -> f64;
    fn commit_state(&mut self) -> Result<(), String>;
    fn revert_to_last_commit(&mut self) -> Result<(), String>;
    fn revert_to_start(&mut self) -> Result<(), String>;
}
```

- `Clone`（对应宿主 `clone_box` / 插件 `clone`）：复制全部状态（trial + 已提交 + start）。
- `Send`：句柄可跨线程移动（同一句柄不并发）；`'static`：不借用外部数据。
- 错误用 `String`：宏包装层把 `Err(_)` 映射为非 0 状态码；宿主再映射为 `FeaError::Other`。
- `new_default()` 返回零状态（trial == lastCommit == start）。

### 3.2 过程宏 `#[feajs_plugin(name = "MyDamper", plugin = "my-damper")]`

属性作用于**非泛型** struct（`#[derive(Clone)]` 由用户加）：

- `name`：材料名（缺省 = 结构体名）；`plugin`：插件名（缺省 = `name`）；空值/未知键/非字符串 →
  `compile_error!`。
- 一个 crate 只能有一个 `#[feajs_plugin]`（导出符号固定）。
- 生成代码不依赖 `feajs-core`；只引用 `::feajs_plugin_sdk::PluginUniaxial` 与
  `::feajs_plugin_abi::*`（插件 crate 依赖两个 crate；`feajs-plugin-sdk` 重导出宏）。

**native 展开（`cfg(not(target_arch = "wasm32"))`）**：

- 常量 `__FEAJS_MATERIAL_NAME_<Ident>` / `__FEAJS_PLUGIN_NAME_<Ident>`（`#[doc(hidden)]`）。
- 私有包装函数 `__feajs_<ident小写>_{type_name, create, destroy, clone, set_trial_strain,
  strain, stress, tangent, initial_tangent, commit_state, revert_to_last_commit, revert_to_start,
  init, shutdown}`：
  - `create` → `Box::into_raw(Box::new(<T>::new_default()))`；`destroy` → `Box::from_raw` drop；
    `clone` → `Clone::clone` 新 `Box`；
  - 方法 → trait 调用；`Result::Err` → `FEAJS_ERR`；`type_name` → `FeajsStr::from_str(材料名)`；
  - `init`：校验 `host` 非空、`host.abi_version == 1`、`host.size >= size_of::<FeajsHostApi>()`、
    `register_uniaxial` 非空 → 调 `register_uniaxial(host_ctx, FeajsStr(材料名), &VTABLE, null)`；
    返回 `FEAJS_OK`/`FEAJS_ERR`。
- 静态 `FeajsUniaxialVtable`（`abi_version = 1`、`size = size_of`、全部字段 `Some(...)`）与静态
  `FeajsPluginV1 { abi_version: 1, size: size_of, name, init: Some, shutdown: Some(空) }`。
- `#[no_mangle] pub unsafe extern "C" fn feajs_plugin_entry() -> *const FeajsPluginV1`。
- 包装函数带 `#[allow(clippy::missing_safety_doc)]`，unsafe 操作有 `// SAFETY:` 注释；函数名
  小写后缀避免 `non_snake_case`；在 workspace `clippy -D warnings` 下干净。

**wasm32 展开（`cfg(target_arch = "wasm32")`）**：

- 7 个 `#[no_mangle] pub ... extern "C" fn` 导出（§2.4）：`feajs_abi_version`（safe）、
  `feajs_material_name_ptr`/`feajs_material_name_len`/`feajs_create`（safe）、`feajs_call`/
  `feajs_clone`/`feajs_destroy`（unsafe，指针参数）；`feajs_call` 按 op 分发到 trait；
  取值类 op 的 `out` 为 null → `FEAJS_ERR`；`OP_CLONE` 与未知 op → `FEAJS_ERR`。
- native 入口与 vtable 在 wasm32 下不编译（wasm 产物只导出上述 7 个函数 + `memory`，无 imports）。
- 宏 crate 本身无单测（`[lib] test = false`：Windows-gnu 下 proc-macro 测试目标链接触发
  raw-dylib/dlltool 失败）；宏正确性由 `plugins/my-damper`、`bad-abi` 与 `feajs plugin new`
  模板的构建及宿主集成测试覆盖。

## 4. 测试插件 `plugins/my-damper` 与 `plugins/bad-abi`

### 4.1 `MyDamper` 公式（四种形态严格同序，位级一致）

常量（插件内 `pub const`，无参数）：`K0 = 100.0`、`ALPHA = 0.05`、`A = 1.0`、`BETA = 0.5`。

状态（初值全 0）：`eps_commit`、`z_commit`、`trial_strain`、`z_trial`。

```text
set_trial_strain(strain, _rate):        // 非有限 strain → Err
    de    = strain - eps_commit
    ad    = de.abs()
    denom = 1.0 + BETA * ad
    z     = (z_commit + A * de) / denom
    sgn   = if de >= 0.0 { 1.0 } else { -1.0 }
    dz    = (A * denom - (z_commit + A * de) * BETA * sgn) / (denom * denom)   // 仅供 tangent() 使用（set_trial_strain 不保存 dz）
    trial_strain = strain; z_trial = z

strain()          = trial_strain
stress()          = ALPHA * K0 * trial_strain + (1.0 - ALPHA) * K0 * z_trial
tangent()         = 按当前状态重算 de/ad/denom/sgn/dz（同一表达式）后
                    ALPHA * K0 + (1.0 - ALPHA) * K0 * dz
initial_tangent() = K0（固定 100.0）
commit_state()            : eps_commit = trial_strain; z_commit = z_trial
revert_to_last_commit()   : trial_strain = eps_commit;  z_trial = z_commit
revert_to_start()         : eps_commit = z_commit = trial_strain = z_trial = 0
```

- 只用 `+ - * /`、`abs`、原语比较；运算顺序即上式（M6-03 的 wasm / JS 类必须逐字同序）。
- **`tangent()` 语义**：不缓存 `dz`；每次按当前 `(eps_commit, z_commit, trial_strain)` 重算。
  因此 `de = 0`（如 `revert_to_last_commit` 后）时 `dz = A − z_commit·BETA·sgn(0)`，
  若 `z_commit ≠ 0` 则切线不等于 `K0`；`initial_tangent()` 始终返回常量 `K0 = 100.0`。
  （实测：`strain=0.01` 首步 `stress = 0.9952736318407962`、`tangent = 99.05707779510409`；
  初始切线公式在零状态给出 `100.0`。）
- `#[derive(Clone)]` 复制四字段；`new_default()` 零状态；`#[feajs_plugin(name = "MyDamper",
  plugin = "my-damper")]` 注册名为 `MyDamper`。
- `manifest.json`：`{ "name": "my-damper", "version": "0.1.0", "abi_version": 1, "materials":
  [{ "name": "MyDamper", "kind": "uniaxial" }] }`。

### 4.2 `plugins/bad-abi`

最小 cdylib：静态 `FeajsPluginV1 { abi_version: 999, size: size_of, name: "bad-abi", init: None,
shutdown: None }`，入口 `feajs_plugin_entry` 返回其指针。宿主加载必报
`FeaError::AbiMismatch { got: 999, want: 1 }`（`code() == "abiMismatch"`，消息
`plugin ABI mismatch: got 999, want 1`）。含 1 个单测 `entry_reports_bad_version`。

### 4.3 构建

```bash
# 仓库根
cargo build -p my-damper -p bad-abi          # 前置：feajs-plugin-host 测试定位动态库
# 产物：target/debug/my_damper.dll + bad_abi.dll（Windows）
#       target/debug/libmy_damper.so / libbad_abi.so（Linux）
#       target/debug/libmy_damper.dylib / libbad_abi.dylib（macOS）
cargo build -p my-damper --target wasm32-unknown-unknown --release
# 产物：target/wasm32-unknown-unknown/release/my_damper.wasm
```

`plugins/my-damper` 与 `plugins/bad-abi` 是 workspace member（`[lib] crate-type = ["cdylib"]`），
clippy `--workspace --all-targets -- -D warnings` 亦覆盖且干净（无需额外 allow）。

### 4.4 WASM 导出实测（dev 构建，M6-03 运行时前的冒烟）

`target/wasm32-unknown-unknown/debug/my_damper.wasm` 实测（`WebAssembly.Module.exports/imports`）：
导出 `memory` + 7 个函数（`feajs_abi_version`、`feajs_call`、`feajs_clone`、`feajs_create`、
`feajs_destroy`、`feajs_material_name_len`、`feajs_material_name_ptr`），**imports = 0**。
Node 直接实例化冒烟（无 JS 胶水）：`feajs_abi_version() == 1`，材料名 `MyDamper`，
`feajs_call(h, SET_TRIAL_STRAIN, 0.01, 0, 0) == 0` → `STRESS = 0.9952736318407962`、
`TANGENT = 99.05707779510409`、`STRAIN = 0.01`、`INITIAL_TANGENT = 100`；commit / revert_to_start /
clone / destroy 均返回预期。运行时加载路径（host 适配器 + manifest + JS 胶水）属 M6-03。

## 5. `feajs-plugin-host`（原生加载器）

依赖：`feajs-core`、`feajs-plugin-abi`、`libloading = "=0.8.5"`（**为什么固定 0.8.5**：0.8.6+ 在
Windows 走 `windows-targets`/`windows-link` raw-dylib 导入库，本机 `x86_64-pc-windows-gnu`
没有 `as.exe`/binutils → `dlltool: CreateProcess` 失败；0.8.5 用 `windows-sys 0.52` 预编译导入库，
链接正常）。仅 native；`feajs-wasm` / `feajs-api` 不依赖它。

### 5.1 API

```rust
pub struct LoadedPlugin { /* Arc<PluginInner> */ }

impl LoadedPlugin {
    pub fn load(path: &Path) -> Result<Self, FeaError>;
    pub fn plugin_name(&self) -> &str;
    pub fn material_names(&self) -> Vec<String>;          // 字典序
    pub fn logs(&self) -> &[String];                      // init 期间 host_api.log（≤256 条）
    pub fn create_uniaxial(&self, name: &str) -> Result<Box<dyn UniaxialMaterial>, FeaError>;
    pub fn install(&self, registry: &mut Registry) -> Result<(), FeaError>;
}
```

- `LoadedPlugin: Send + Sync`；`PluginUniaxialMaterial` 实现 `UniaxialMaterial`（`Type` name 来自
  vtable `type_name()` 缓存；`Drop` 调 vtable `destroy`；`clone_box` 调 vtable `clone`）。
- `unsafe impl Send for PluginUniaxialMaterial` 安全理由：句柄由包装独占（`Drop` 销毁、
  `clone_box` 返回新句柄，未实现 `Sync`，不并发）；`Arc<PluginInner>` 保证库不卸载；插件 SDK
  契约要求 `Clone + Send + 'static`、按句柄调用无共享可变状态、不同句柄可并发。
- `unsafe impl Send/Sync for MaterialDef` 与 `PluginInner`：vtable 函数指针指向驻留动态库内
  静态代码；`materials` 只读；`Library` 为 `Send + Sync`；动态库在 `Arc<PluginInner>` 存活期间
  不卸载。
- `install(registry)`：把每种材料注册为 `UniaxialFactory` 闭包（捕获 `Arc<PluginInner>` +
  MaterialDef）；因此 `drop(plugin)` 后注册表/材料仍可用（测试
  `registry_keeps_library_alive_after_plugin_handle_is_dropped` 覆盖）。
- 无参插件材料：`create_uniaxial(name)` 仅名字；`install` 工厂收到**非空** `Params` →
  `FeaError::BadArgs`（消息含 `no parameters`）；`Params::new()` 正常创建。

### 5.2 `load` 流程

1. `libloading::Library::new(path)`；失败 → `FeaError::Io("plugin load failed: <path>: <e>")`。
2. `lib.get::<unsafe extern "C" fn() -> *const FeajsPluginV1>(FEAJS_PLUGIN_ENTRY_SYMBOL)`；
   缺符号/返回 null → `AbiMismatch { got: 0, want: 1 }`。
3. **先** `check_header::<FeajsPluginV1>(entry_ptr)` 只读公共前缀：版本错 →
   `AbiMismatch { got, want: 1 }`；短表（`size < 48`）→ `AbiMismatch { got: 0, want: 1 }`；
   通过后才 `ptr::read_unaligned` 复制完整 `FeajsPluginV1`；`init` 缺失 / `name` 非法 UTF-8 或空 →
   `AbiMismatch { got: 0, want: 1 }`（`got = 0` 表示无法建立 v1 调用约定）。
4. 构造 `FeajsHostApi { abi_version: 1, size: size_of, host_ctx: &mut HostCtx, register_uniaxial:
   Some(cb), log: Some(cb) }`，调用 `init(&host)`。
5. 回调收集每个 `(name, vtable, user)`（`user` 保留忽略）：
   - `name` 非法 UTF-8 / 空 → `BadArgs`；重名 → `BadArgs`；
   - vtable null → `AbiMismatch { got: 0, want: 1 }`；**先** `check_header::<FeajsUniaxialVtable>`：
     版本错 → `AbiMismatch { got, want: 1 }`，短表（`size < 112`）→ `AbiMismatch { got: 0, want: 1 }`；
     通过后才 `read_unaligned` 复制完整 vtable；
   - 缺必需函数指针（12 个字段全部必需，**含 `clone`**）→ `Other("plugin <p>: material <m>: vtable field
     \"<field>\" is null")`（加载期强制校验，缺失即加载失败而非 clone 时 panic）；
   - 调用 `type_name()`：非法 UTF-8 / 空 → `Other`；
   - 成功登记：名称与类型名经进程级 **intern**（`OnceLock<Mutex<HashSet<&'static str>>>`）去重后
     再 `Box::leak` 成 `&'static str`——同一字符串只泄漏一次，重复 load/unload 不增长；泄漏上限 =
     进程内出现过的不同名称数量。
6. 回调返回 `FEAJS_ERR` 时记录首个错误；`init` 返回后：若记录了错误 → 返回该错误；否则
   `rc != FEAJS_OK` → `Other("plugin <name> init failed with status <rc>")`。**失败路径统一先调用
   插件 `shutdown`（若提供）再返回错误**（`init` 可能已部分初始化；`shutdown` 契约 = 失败清理 /
   卸载前清理）。
7. 构造 `PluginInner { _lib: lib, name, materials, logs, shutdown }` 包入 `Arc`（正常路径在
   `PluginInner::drop` 调 `shutdown` 后卸载）。

### 5.3 错误映射（完整）

| 情形 | 错误（`FeaError`） |
|---|---|
| 动态库打不开（路径不存在/非动态库） | `Io("plugin load failed: <path>: <e>")` |
| 缺入口符号 / 入口返回 null / `size` 不足（含 16 B 短表 `bad-short-abi`）/ `init` 缺失 / 插件名非法 | `AbiMismatch { got: 0, want: 1 }` |
| 描述表 `abi_version != 1`（`bad-abi` → 999） | `AbiMismatch { got: <实际>, want: 1 }`（在前缀校验阶段读取，不复制完整表） |
| vtable null / `size` 不足 | `AbiMismatch { got: 0, want: 1 }`（短表只读前缀即拒绝） |
| vtable `abi_version != 1` | `AbiMismatch { got: <实际>, want: 1 }` |
| vtable 缺必需函数指针（含 `clone`） | `Other("plugin <p>: material <m>: vtable field \"<field>\" is null")`（加载时报错） |
| 材料名非法 UTF-8 / 空 / 重名 | `BadArgs` |
| `type_name()` 返回非法 UTF-8 / 空 | `Other` |
| `init` 返回非 0（回调未记录具体错误） | `Other("plugin <name> init failed with status <rc>")`；**返回前调用 `shutdown`（若提供）** |
| `init` 期间回调登记失败 | 保留回调记录的错误（`BadArgs`/`AbiMismatch`/`Other`）；**返回前调用 `shutdown`（若提供）** |
| 未知材料名（`create_uniaxial`） | `BadArgs`（消息含 `unknown material` 与已注册名单） |
| 插件材料收到非空 `Params` | `BadArgs`（消息含 `no parameters`） |
| `create()` 返回 null | `Other` |
| 材料方法返回非 0 状态码 | `Other("plugin <plugin>: material <name>: <method> failed (status <rc>)")` |
| `set_trial_strain` 的 strain/rate 非有限 | `NonFinite`（调用插件前拦截，状态不变） |
| `clone()` 返回 null | `panic!`（`clone_box` 无 `Result`；加载时已校验 clone 非空，视为 ABI 违约；`plugins/bad-clone` 测试锁定消息含 `clone` 与 `ABI violation`） |

### 5.4 测试（`crates/feajs-plugin-host/tests/loader.rs`，12 个 + 库内 4 个）

定位动态库：`CARGO_TARGET_DIR` 优先，否则 `<repo>/target`；按 `debug` → `release` 查
`my_damper.dll|libmy_damper.so|libmy_damper.dylib`（`bad_abi` / `bad_short_abi` / `bad_clone` 同理）；
缺失时 panic 并提示先
`cargo build -p my-damper -p bad-abi -p bad-short-abi -p bad-clone`（**测试内绝不嵌套 cargo build**）。

覆盖：load 成功/名称/材料清单/未知材料；不存在路径 → `Io`；单步公式与手算数值（±0.01、-0.02、
提交后再反向）、`revert_to_last_commit`/`revert_to_start`；clone 复制完整状态且独立演化；
`install` + `registry.create_uniaxial` 等价、非空参数 `BadArgs`、重复安装 `BadArgs`；drop 插件
后注册表仍可用（库保活）；材料 `Send` 跨线程；`bad-abi` → `AbiMismatch { got: 999, want: 1 }`；
`bad-short-abi` → `AbiMismatch { got: 0, want: 1 }`（短表前缀拒绝）；`bad-clone` 加载成功、
`create` 成功后 `clone_box` panic（`catch_unwind` 断言消息含 `clone` / `ABI violation`）；
非有限应变/速率 → `NonFinite`。库内单测 4 个（vtable 必需字段检测、`format_names`、`intern_str`
去重跨线程同指针、短 vtable 前缀拒绝）。

## 6. `feajs plugin new`（`feajs-cli`）

```
feajs --version | -V                      # 打印 `feajs <CARGO_PKG_VERSION>`
feajs --help | -h                         # 用法
feajs plugin new <dir> [--name <name>] [--material <StructName>]
feajs plugin --help
```

- `--name` 缺省 = 目录名；须匹配 `[a-z][a-z0-9_-]*`（否则错误并提示 `--name`）。
- `--material` 缺省 = name 的 PascalCase（`my-x` → `MyX`、`my_damper` → `MyDamper`）；须为合法
  ASCII Rust 标识符且非关键字。
- 目标目录已存在且非空（或为文件）→ 错误退出（exit code 1，stderr 以 `错误: ` 开头并附用法），
  **不覆盖**任何文件；已存在空目录允许。
- 生成 4 个文件：
  - `Cargo.toml`：`crate-type = ["cdylib"]`，依赖
    `feajs-plugin-abi = { path = "../../crates/feajs-plugin-abi" }`、
    `feajs-plugin-sdk = { path = "../../crates/feajs-plugin-sdk" }`，**自带 `[workspace]`**
    （独立 workspace，避免被根 workspace 显式 `members` 列表拒绝）；生成到仓库 `plugins/<name>/`
    后用 `cargo build --manifest-path plugins/<name>/Cargo.toml`（仓库外请按 README 改 path）；
  - `src/lib.rs`：`#[feajs_plugin(name = "<Material>", plugin = "<name>")] #[derive(Clone)]
    pub struct <Material>` + 线性弹性骨架（`stress = 100.0 * strain`，实现全部 `PluginUniaxial`）；
  - `manifest.json`：`name` / `version: "0.1.0"` / `abi_version: 1` / `materials: [{name, kind:
    "uniaxial"}]`；
  - `README.md`：构建（`cargo build --manifest-path ...` native/wasm）、文件说明、宿主加载示例、
    无参/线程限制说明。
- CLI 输出提示下一步 `cargo build --manifest-path <dir>/Cargo.toml`。
- 错误参数（缺目录、未知选项、多余位置参数、非法 name/material、未知命令/子命令）→ 非 0 退出
  + 中文错误消息；`--help` 退出 0。

测试：CLI 集成测试 `crates/feajs-cli/tests/cli.rs` 8 个常规（用 `env!("CARGO_BIN_EXE_feajs")`，
生成目录在 `<repo>/target/tmp/` 下，不跑 cargo 编译；含 `[workspace]` / README 命令断言）+
1 个 `#[ignore]` 真实构建冒烟 `plugin_new_template_builds_in_repo_plugins_dir`（生成到
`plugins/_cli_smoke_tmp_<pid>` → `cargo build --manifest-path ...` → RAII 守卫始终删除临时目录）；
CLI 单测 2 个（名称校验/推导）。

实测：`cargo test -p feajs-cli --test cli -- --ignored` **1 passed**（18.0 s，生成 `cdylib` 成功，
`plugins/` 无残留临时目录）；手动 `feajs plugin new plugins/example-cli-check` 后
`cargo build --manifest-path plugins/example-cli-check/Cargo.toml` 无需任何临时 `[workspace]` 修改。

## 7. Rust 侧四形态 Gate（builtin vs dylib）与 golden

### 7.1 模型（写进 golden，M6-03 JS 复用）

- `ndm = 2, ndf = 3`；节点 1 `(0, 0)` 固定 `[0,1,2]`；节点 2 `(100, 0)`。
- `FiberSection2D`：`RectPatch` `y∈[-1,1]`、`z∈[-0.5,0.5]`、`ny=4, nz=1`（4 纤维，面积 0.5，
  `y = -0.75,-0.25,0.25,0.75`），材料 `MyDamper`（默认常量）。
- `DispBeamColumn2D`（tag 1，节点 1→2，线性几何变换 `Linear2D`），积分 `Lobatto 5 点`。
- 荷载：`Plain` 模式，节点 2 参考荷载 `[0.0, 1.0, 0.0]`。
- 分析：`solver = BandGeneral`；`DisplacementControl { node: 2, dof: 1 (uy), step: 0.5 }` × 10 步
  （分 10 次单步调用以记录每步状态）；`NewtonRaphson { tol: 1e-9, max_iter: 30 }`。
- 两种形态（`MyDamperRef` 内置实现 vs `LoadedPlugin::install` 到空 `Registry`）走**同一**
  `run_model(registry)` 代码路径。

### 7.2 结果（实测）

- builtin vs dylib 最大绝对差 **`0e0`**（`u_final` 逐位相等；10 步每步 2 次 Newton 迭代，
  `iterations = [2, 2, 2, 2, 2, 2, 2, 2, 2, 2]`；`t_final = 9.373071549714626e-4`）。
- `u_final = [0.0, 0.0, 0.0, -9.196640101745747e-19, 5.0, 0.07499828576360193]`
  （dof 顺序：节点 1 `[ux,uy,rz]`、节点 2 `[ux,uy,rz]`）。
- golden 比对：builtin vs `tests/golden/M6_four_forms.json` 最大绝对差 **`0e0`**
  （`serde_json` 开启 `float_roundtrip` 解析；tolerance `rtol=1e-14, atol=1e-14`）。

### 7.3 golden `tests/golden/M6_four_forms.json`

顶层字段：

- `case: "M6_four_forms"`、`schema: "feajs-golden-v1"`、`oracle`、`description`；
- `tolerance: { rtol: 1e-14, atol: 1e-14 }`；
- `params: { K0: 100.0, ALPHA: 0.05, A: 1.0, BETA: 0.5 }`；
- `material: { name, kind, initial_tangent, formula, state }`（公式文本，便于 M6-03 对照）；
- `model: { ndm, ndf, nodes[{tag,coords}], fix[{node,dofs}], section{kind, fibers{kind, yI, zI,
  yJ, zJ, ny, nz, material}}, element{tag, kind, nodes, integration{kind, points}, transform},
  load{pattern, nodal[{node, values}]}, analysis{solver, integrator{kind, node, dof, step, steps},
  algorithm{kind, tol, max_iter}} }`；
- `dof_order`：节点 1/2 的 dof 顺序说明；
- `u_final`（6 值）、`reactions_final`（6 值）、`t_final`、
  `basic_force_final`（`[N, Mi, Mj]`）、`section_force_final`（5 积分点 × `[N, M]` = 10 值）、
  `section_deformation_final`（5 × `[ε0, κ]` = 10 值）；
- `steps`: 10 项 `{ step, t, iterations, norm, u[6], reactions[6] }`（`t` = 位移控制荷载因子；
  `norm` = 该步最终残差范数）。

生成方式：测试 `gate_builtin_vs_dylib_and_golden` 在环境变量 `FEAJS_DUMP_M6_GOLDEN=1` 时用
builtin 结果重写 golden（`tests/golden/M6_four_forms.json`），正常运行只读 golden 比对。
M6-03 的 wasm 插件 / JS class 形态使用同一材料公式与模型，与 `u_final` / `steps` 等对照
（容差 1e-14）。

## 8. 构建与测试命令（Windows / git-bash）

```bash
export PATH="$HOME/.cargo/bin:$PATH"
cd /d/OpenSeesRust

# 原生插件前置（feajs-plugin-host 集成测试定位动态库；测试内不嵌套 cargo）
cargo build -p my-damper -p bad-abi -p bad-short-abi -p bad-clone

cargo test --workspace                                   # 334 passed / 0 failed / 2 ignored（M6 全量）
cargo test -p feajs-cli --test cli -- --ignored          # CLI 模板真实构建冒烟（1 passed）
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings     # 含 plugins/{my-damper,bad-abi,bad-short-abi,bad-clone}

# 重新生成 golden（可选）
FEAJS_DUMP_M6_GOLDEN=1 cargo test -p feajs-plugin-host --test four_forms -- --nocapture

# WASM 插件构建（M6-03 运行时；本机已装 wasm32-unknown-unknown）
cargo build -p my-damper --target wasm32-unknown-unknown --release

# CLI 模板实测（模板自带 [workspace]；生成到仓库 plugins/<name>/ 后直接构建）
cargo run -p feajs-cli -- plugin new plugins/example-cli-check
cargo build --manifest-path plugins/example-cli-check/Cargo.toml

# 回归（全量）
env -u NODE_OPTIONS pnpm test          # 28 files / 176 tests
node examples/*.js                     # 26/26
env -u NODE_OPTIONS pnpm docs:build
```

> Windows-gnu 踩坑备忘：`libloading` 固定 `=0.8.5`（更高版本 raw-dylib → `dlltool:
> CreateProcess` 失败）；`feajs-plugin-sdk-macros` 设 `[lib] test = false`（proc-macro crate 的
> 测试目标同样触发 raw-dylib 链接失败；该 crate 无单测）。

## 9. 新增测试清单（M6-02 原 28 个；审查修订再 +5（+1 ignored））

| crate / 文件 | 数量 | 内容 |
|---|---|---|
| `feajs-plugin-abi` 单测 | 5 | 版本/状态码常量；WASM op/导出常量；`FeajsStr::from_str`；64 位 `repr(C)` 布局逐字段 + `FeajsAbiHeader` 前缀偏移；`check_header` 版本错/短表/空指针 |
| `feajs-plugin-host` 单测 | 4 | vtable 必需字段检测；`format_names`；`intern_str` 去重（跨线程）；短 vtable 前缀拒绝 |
| `feajs-plugin-host/tests/loader.rs` | 12 | 加载/名称/未知材料/缺文件/公式单步/负向与提交/克隆/install/库保活/Send/`bad-abi`/非有限 + `bad-short-abi` 短表拒绝 + `bad-clone` panic |
| `feajs-plugin-host/tests/four_forms.rs` | 1 | builtin vs dylib ≤1e-14（实测 0）+ golden 比对（容差口径注释） |
| `feajs-cli` 单测 | 2 | 插件名校验；材料名推导/校验 |
| `feajs-cli/tests/cli.rs` | 8（+1 ignored） | `--version/-V`；help；显式 flags 生成内容（含 `[workspace]` / `cargo build --manifest-path`）；目录名推导；空目录允许；非空目录拒绝；错误参数；路径为文件；**ignored**：真实模板 cargo build 冒烟 |
| `plugins/bad-abi` 单测 | 1 | 入口返回 `abi_version = 999` |
| `plugins/bad-short-abi` 单测 | 1 | 16 B 短表 `abi_version=1,size=8` 且 `size < sizeof(FeajsPluginV1)` |
| `plugins/bad-clone` 单测 | 0 | 无单测（行为由 host loader 集成测试锁定） |
| 合计 | M6-02 原 28；修订新增 6（+1 ignored） | 296 → 324 → M6-03 328 → **334**（全 workspace） |

## 10. 已知限制与偏差

- **插件材料无参数**：C ABI v1 `FeajsUniaxialVtable::create()` 无参数（`user` 保留未用）；材料
  使用插件默认常量；`Registry` 工厂对非空 `Params` 返回 `BadArgs`。带参数插件材料留后续 ABI。
- **native 线程安全假设**：同一句柄不得并发；不同句柄可并发；宿主用 `unsafe impl Send` 包装，
  依赖插件作者遵守契约（SDK 宏生成的包装无共享可变状态）。
- **Windows 前置构建**：`cargo test --workspace` 前需
  `cargo build -p my-damper -p bad-abi -p bad-short-abi -p bad-clone`；缺失时测试以明确提示 panic。
- **名称驻留**：进程级 intern 表按字符串去重（同名只 `Box::leak` 一次）；泄漏上限 = 进程内出现过的
  不同材料名/类型名数量，与 load/unload 次数无关。
- **libloading 版本**：固定 `=0.8.5`（原因见 §5 / §8）；不采用 0.8.9 的 raw-dylib 路径。
- **proc-macro crate 无单测目标**：`test = false, doctest = false`（无测试代码；Windows-gnu
  链接限制）。
- **wasm 导出**：仅生成并编译/冒烟验证（Node 直接实例化 7 个导出正常）；WASM 插件运行时
  （`WebAssembly.instantiateStreaming`、`manifest.json` 解析、`WasmUniaxialMaterial` 适配器）
  未实现，属 M6-03。
- **无 `plugins/truss2`**（自定义单元插件）与元素/截面注册表；`docs/plugins.md` 为初版。
- **C 头文件**：手写维护，与 Rust 定义一致性由 abi crate 的 64 位布局单测 + 字段顺序评审保证
  （未引入 cbingen/自动生成）；C 头含 `_Static_assert` 未加，布局断言在 Rust 单测。
- **未改 `site/`**（`site/` 无 `codex|审查|M[0-9]-` 约束保持）；M6 整体独立审查结论「0 Blocker /
  4 Major / 5 Minor / 3 Nit，修订 4 Major 后可通过」，M6-02 相关修订见头部状态；审查修订在工作树
  （留待父代理验收后提交，无 `git add/commit/push/reset`）。
