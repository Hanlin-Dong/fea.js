# my-damper — fea.js 示例插件（BoucWen-like `MyDamper`）

fea.js 原生动态库插件示例（C ABI v1，`crate-type = ["cdylib"]`），实现单轴材料 `MyDamper`。

## 公式与常量

常量：`K0 = 100.0`、`ALPHA = 0.05`、`A = 1.0`、`BETA = 0.5`（无序参；M6-02 C ABI v1 插件材料使用默认常量）。

状态（初值全 0）：`eps_commit`、`z_commit`、`trial_strain`、`z_trial`。

```
set_trial_strain(strain, _rate):
    de    = strain - eps_commit
    ad    = |de|
    denom = 1 + BETA * ad
    z     = (z_commit + A * de) / denom
    sgn   = if de >= 0 { 1 } else { -1 }
    dz    = (A * denom - (z_commit + A * de) * BETA * sgn) / (denom * denom)
    trial_strain = strain; z_trial = z

strain()          = trial_strain
stress()          = ALPHA * K0 * trial_strain + (1 - ALPHA) * K0 * z_trial
tangent()         = ALPHA * K0 + (1 - ALPHA) * K0 * dz   （按当前状态重算 dz）
initial_tangent() = K0 = 100.0
commit_state()            : eps_commit = trial_strain; z_commit = z_trial
revert_to_last_commit()   : trial_strain = eps_commit;  z_trial = z_commit
revert_to_start()         : 四字段全部复位为 0
```

运算只用 `+ - * /`、`abs` 与原语比较，四形态（Rust 内置 / dylib / wasm / JS class）按同一顺序求值。

## 构建

在仓库根（`D:/OpenSeesRust`）执行：

```bash
# 原生动态库（cdylib）
cargo build -p my-damper
# 产物：target/debug/my_damper.dll（Windows）
#       target/debug/libmy_damper.so（Linux）
#       target/debug/libmy_damper.dylib（macOS）
cargo build -p my-damper --release

# WASM 插件（导出 feajs_abi_version / feajs_material_name_ptr /
# feajs_material_name_len / feajs_create / feajs_call / feajs_clone / feajs_destroy / feajs_out_ptr）
cargo build -p my-damper --target wasm32-unknown-unknown --release
# 产物：target/wasm32-unknown-unknown/release/my_damper.wasm
```

> 注意：`cargo test --workspace` 的插件宿主测试需要先 `cargo build -p my-damper -p bad-abi`
> 生成动态库（测试内不嵌套调用 cargo）。

## 宿主安装用法（Rust）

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
let sigma = mat.stress();
let et = mat.tangent();
```

`manifest.json`（供 WASM 插件运行时 `fea.loadWasmPlugin` 使用）：

```json
{
  "name": "my-damper",
  "version": "0.1.0",
  "abi_version": 1,
  "materials": [{ "name": "MyDamper", "kind": "uniaxial" }]
}
```

产品化产物：`pnpm build:plugins`（仓库根）把 release `.wasm` 与 manifest 复制到
`apps/web/public/plugins/my-damper/{plugin.wasm,manifest.json}` 供浏览器模拟器第 5 个示例运行时
`fetch("/plugins/my-damper/plugin.wasm")` 加载；Node 测试同样读取该路径。

## 限制

- C ABI v1 的 vtable `create()` 不接收参数：材料只能用默认常量（K0 / ALPHA / A / BETA）；
  带参数的自定义由 M6 后续 ABI 版本或插件内固定参数扩展。
- 线程安全：同一句柄不得跨线程并发调用；不同句柄可并发（见 `docs/plugins.md`）。
