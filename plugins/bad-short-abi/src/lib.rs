// SPDX-License-Identifier: MIT OR Apache-2.0
//! `bad-short-abi` 测试插件：`feajs_plugin_entry` 返回一个只有公共前缀的**短表**
//! （`FeajsAbiHeader { abi_version: 1, size: 8 }`），没有完整 `FeajsPluginV1` 的其余字段。
//!
//! 用途：验证宿主在复制完整描述表**之前**先用 `feajs_plugin_abi::check_header` 只读取前缀并
//! 校验 `size >= size_of::<FeajsPluginV1>()`，短表必须返回
//! `FeaError::AbiMismatch { got: 0, want: 1 }` 而不是越界读取（ABI UB）。
//! 静态对象恰好 16 B（前缀大小），若宿主按完整 48 B 结构复制会越界。
//! 不含任何材料；仅用于 ABI 尺寸校验测试。

use feajs_plugin_abi::{FeajsAbiHeader, FeajsPluginV1};

/// 故意过小的声明尺寸（`FeajsPluginV1` 在 64 位为 48 B）。
pub const SHORT_SIZE: usize = 8;

/// 只有公共前缀（16 B）的“短表”：abi_version = 1（版本正确），size = 8（不足）。
#[allow(non_upper_case_globals)]
static SHORT_PLUGIN: FeajsAbiHeader = FeajsAbiHeader {
    abi_version: feajs_plugin_abi::FEAJS_PLUGIN_ABI_VERSION,
    size: SHORT_SIZE,
};

/// 动态库入口：返回被强转为 `*const FeajsPluginV1` 的 16 B 短表指针。
///
/// # Safety
/// 仅由动态库加载器调用；返回指针只保证公共前缀可读（刻意不满足完整 v1 描述表尺寸）。
#[no_mangle]
pub extern "C" fn feajs_plugin_entry() -> *const FeajsPluginV1 {
    (&raw const SHORT_PLUGIN).cast::<FeajsPluginV1>()
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::size_of;

    #[test]
    fn entry_reports_short_size_with_valid_version() {
        let p = feajs_plugin_entry();
        assert!(!p.is_null());
        // SAFETY: 只读取公共前缀（16 B），静态对象恰好 16 B。
        let header = unsafe { core::ptr::read(p.cast::<FeajsAbiHeader>()) };
        assert_eq!(header.abi_version, 1);
        assert_eq!(header.size, SHORT_SIZE);
        assert_eq!(size_of::<FeajsAbiHeader>(), 16);
        assert!(SHORT_SIZE < size_of::<FeajsPluginV1>());
    }
}
