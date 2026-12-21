# bad-short-abi — fea.js 短 ABI 表测试插件

`feajs_plugin_entry()` 返回一个**只有公共前缀**的短表 `FeajsAbiHeader { abi_version: 1, size: 8 }`
（16 B 静态对象），没有完整 `FeajsPluginV1` 的其余字段。

宿主 `LoadedPlugin::load` 必须先只读取前缀并校验 `size >= sizeof(FeajsPluginV1)`，在复制完整
描述表**之前**拒绝：返回 `FeaError::AbiMismatch { got: 0, want: 1 }`（`code = "abiMismatch"`），
不得越界读取（ABI UB）。

构建（仓库根）：

- 原生：`cargo build -p bad-short-abi` → `target/debug/bad_short_abi.dll`（Windows）等。
  `crates/feajs-plugin-host/tests/loader.rs` 的 `bad_short_abi_plugin_is_rejected_before_full_table_read`
  使用该动态库（测试内不嵌套 cargo）。
