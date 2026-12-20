# bad-abi — fea.js ABI 不匹配测试插件

`feajs_plugin_entry()` 返回 `abi_version = 999` 的 `FeajsPluginV1`（当前 ABI 为 1）。
宿主 `LoadedPlugin::load` 必须报 `FeaError::AbiMismatch { got: 999, want: 1 }`。

构建（仓库根）：`cargo build -p bad-abi`。
