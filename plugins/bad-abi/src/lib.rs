// SPDX-License-Identifier: MIT OR Apache-2.0
//! `bad-abi` 测试插件：`feajs_plugin_entry` 返回 `abi_version = 999` 的描述表。
//!
//! 宿主加载时必须报 `FeaError::AbiMismatch { got: 999, want: 1 }`（`code() == "abiMismatch"`）。
//! 不含任何材料；仅为 ABI 版本校验测试而存在。

use feajs_plugin_abi::{FeajsPluginV1, FeajsStr};

/// 故意错误的 ABI 版本号（宿主当前只接受 1）。
pub const BAD_ABI_VERSION: u32 = 999;

#[allow(non_upper_case_globals)]
static BAD_PLUGIN: FeajsPluginV1 = FeajsPluginV1 {
    abi_version: BAD_ABI_VERSION,
    size: core::mem::size_of::<FeajsPluginV1>(),
    name: FeajsStr::from_str("bad-abi"),
    init: None,
    shutdown: None,
};

/// 动态库入口：返回 abi_version = 999 的静态描述表。
#[no_mangle]
pub extern "C" fn feajs_plugin_entry() -> *const FeajsPluginV1 {
    &BAD_PLUGIN
}

/// WASM 导出（M6-03）：故意错误的 ABI 版本 999 —— 供 `loadWasmPlugin` 校验抛
/// `FeaError("abiMismatch", got 999, want 1)` 测试。
#[cfg(target_arch = "wasm32")]
#[no_mangle]
pub extern "C" fn feajs_abi_version() -> u32 {
    BAD_ABI_VERSION
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn entry_reports_bad_version() {
        let p = feajs_plugin_entry();
        assert!(!p.is_null());
        // SAFETY: 指针指向本模块静态数据，测试作用域内有效。
        let entry = unsafe { &*p };
        assert_eq!(entry.abi_version, 999);
        assert_eq!(entry.abi_version, BAD_ABI_VERSION);
        assert_eq!(entry.size, core::mem::size_of::<FeajsPluginV1>());
        assert!(entry.init.is_none());
    }
}
