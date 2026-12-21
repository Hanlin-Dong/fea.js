// SPDX-License-Identifier: MIT OR Apache-2.0
//! `bad-clone` 测试插件：注册单轴材料 `BadClone`，其 vtable 其余字段合法，但 `clone`
//! 故意返回 null（违反 ABI 契约）。
//!
//! 用途：验证宿主加载时已校验全部必需函数指针非空（包含 `clone`），因此坏 `clone`
//! 只能表现为运行期 `clone_box` 返回 null → `panic!`（`UniaxialMaterial::clone_box`
//! 无 `Result`，文档明示 ABI 违约）。测试用 `#[should_panic(expected = "clone")]` 锁定。
//! 仅用于测试，不含真实材料语义。

#![allow(clippy::missing_safety_doc)]

use core::ffi::c_void;

use feajs_plugin_abi::{
    FeajsHostApi, FeajsPluginV1, FeajsStr, FeajsUniaxialVtable, FEAJS_ERR, FEAJS_OK,
    FEAJS_PLUGIN_ABI_VERSION,
};

unsafe extern "C" fn bad_clone_type_name() -> FeajsStr {
    FeajsStr::from_str("BadClone")
}

unsafe extern "C" fn bad_clone_create() -> *mut c_void {
    Box::into_raw(Box::new(0u8)).cast::<c_void>()
}

unsafe extern "C" fn bad_clone_destroy(handle: *mut c_void) {
    if !handle.is_null() {
        // SAFETY: handle 由本插件 create 返回且只销毁一次。
        unsafe {
            drop(Box::from_raw(handle.cast::<u8>()));
        }
    }
}

/// 违约：`clone` 永远返回 null（宿主 `clone_box` 应 panic 并提示 clone）。
unsafe extern "C" fn bad_clone_clone(_handle: *const c_void) -> *mut c_void {
    core::ptr::null_mut()
}

unsafe extern "C" fn bad_clone_set_trial_strain(
    _handle: *mut c_void,
    _strain: f64,
    _rate: f64,
) -> i32 {
    FEAJS_OK
}

unsafe extern "C" fn bad_clone_get_f64(_handle: *const c_void) -> f64 {
    0.0
}

unsafe extern "C" fn bad_clone_ok(_handle: *mut c_void) -> i32 {
    FEAJS_OK
}

#[allow(non_upper_case_globals)]
static BAD_CLONE_VTABLE: FeajsUniaxialVtable = FeajsUniaxialVtable {
    abi_version: FEAJS_PLUGIN_ABI_VERSION,
    size: core::mem::size_of::<FeajsUniaxialVtable>(),
    type_name: Some(bad_clone_type_name),
    create: Some(bad_clone_create),
    destroy: Some(bad_clone_destroy),
    clone: Some(bad_clone_clone),
    set_trial_strain: Some(bad_clone_set_trial_strain),
    strain: Some(bad_clone_get_f64),
    stress: Some(bad_clone_get_f64),
    tangent: Some(bad_clone_get_f64),
    initial_tangent: Some(bad_clone_get_f64),
    commit_state: Some(bad_clone_ok),
    revert_to_last_commit: Some(bad_clone_ok),
    revert_to_start: Some(bad_clone_ok),
};

#[allow(clippy::missing_safety_doc)]
unsafe extern "C" fn bad_clone_init(host: *const FeajsHostApi) -> i32 {
    // 先校验公共前缀（与 SDK 宏一致），通过后再复制完整 host 表。
    if feajs_plugin_abi::check_header::<FeajsHostApi>(host).is_err() {
        return FEAJS_ERR;
    }
    // SAFETY: 前缀校验通过且宿主保证 init 期间有效，read_unaligned 只读复制。
    let host = unsafe { core::ptr::read_unaligned(host) };
    let Some(register) = host.register_uniaxial else {
        return FEAJS_ERR;
    };
    // SAFETY: 回调由宿主提供且参数符合 C ABI。
    unsafe {
        register(
            host.host_ctx,
            FeajsStr::from_str("BadClone"),
            &raw const BAD_CLONE_VTABLE,
            core::ptr::null_mut(),
        )
    }
}

#[allow(non_upper_case_globals)]
static BAD_CLONE_PLUGIN: FeajsPluginV1 = FeajsPluginV1 {
    abi_version: FEAJS_PLUGIN_ABI_VERSION,
    size: core::mem::size_of::<FeajsPluginV1>(),
    name: FeajsStr::from_str("bad-clone"),
    init: Some(bad_clone_init),
    shutdown: Some(bad_clone_shutdown),
};

unsafe extern "C" fn bad_clone_shutdown() {}

/// 动态库入口：返回静态描述表（加载成功；cloning 时违约）。
#[no_mangle]
pub extern "C" fn feajs_plugin_entry() -> *const FeajsPluginV1 {
    &raw const BAD_CLONE_PLUGIN
}
