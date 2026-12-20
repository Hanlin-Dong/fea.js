# bad-abi — fea.js ABI 不匹配测试插件

`feajs_plugin_entry()` 返回 `abi_version = 999` 的 `FeajsPluginV1`（当前 ABI 为 1）。
宿主 `LoadedPlugin::load` 必须报 `FeaError::AbiMismatch { got: 999, want: 1 }`。

构建（仓库根）：

- 原生：`cargo build -p bad-abi` → `target/debug/bad_abi.dll`（Windows）等。
- WASM：`cargo build -p bad-abi --target wasm32-unknown-unknown --release` →
  `target/wasm32-unknown-unknown/release/bad_abi.wasm`（导出 `feajs_abi_version() -> 999`；
  `pnpm build:plugins` 复制到 `tests/assets/plugins/bad-abi.wasm` 供 `loadWasmPlugin` 测试报
  `FeaError("abiMismatch")`：`plugin ABI mismatch: got 999, want 1`）。
