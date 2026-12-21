# bad-clone — fea.js 坏 `clone` 测试插件

注册单轴材料 `BadClone`：vtable 的 `abi_version`/`size` 与全部必需函数指针（含 `clone`）均合法，
但 `clone(handle)` 故意返回 `NULL`（违反 ABI 契约）。

- 加载阶段：`LoadedPlugin::load` 成功（全部必需函数指针非空校验通过；加载时即强制校验含 `clone`，
  缺失 `clone` 的 vtable 会直接加载报错）。
- 运行阶段：`clone_box()` 无 `Result`，返回 null 按 ABI 违约 `panic!`（消息含 `clone` 与
  `ABI violation`）；`crates/feajs-plugin-host/tests/loader.rs` 的
  `bad_clone_plugin_loads_but_clone_box_panics_on_null_clone` 用 `catch_unwind` 锁定该行为。

构建（仓库根）：

- 原生：`cargo build -p bad-clone` → `target/debug/bad_clone.dll`（Windows）等。
- 无 WASM 导出（仅原生加载器测试用）。
