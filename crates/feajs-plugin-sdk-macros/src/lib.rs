// SPDX-License-Identifier: MIT OR Apache-2.0
//! `#[feajs_plugin]` 过程宏：为实现了 `feajs_plugin_sdk::PluginUniaxial` 的结构体生成
//! fea.js 插件 C ABI v1 导出（native）与 WASM 插件导出（`target_arch = "wasm32"`）。
//!
//! 用法：
//! ```ignore
//! #[feajs_plugin(name = "MyDamper", plugin = "my-damper")]
//! #[derive(Clone)]
//! pub struct MyDamper { /* ... */ }
//! ```
//!
//! - `name`：材料名（注册到宿主 `Registry` 的名称；缺省 = 结构体名）。
//! - `plugin`：插件名（`FeajsPluginV1::name`；缺省 = `name`）。
//!
//! 生成的符号（native，`cfg(not(target_arch = "wasm32"))`）：
//! - `pub unsafe extern "C" fn feajs_plugin_entry() -> *const FeajsPluginV1`（`#[no_mangle]`）
//! - 静态 `FeajsPluginV1` / `FeajsUniaxialVtable` 与一组私有包装函数。
//!
//! 生成的符号（wasm32，`cfg(target_arch = "wasm32")`，`#[no_mangle] pub`）：
//! `feajs_abi_version` / `feajs_material_name_ptr` / `feajs_material_name_len` /
//! `feajs_create` / `feajs_call` / `feajs_clone` / `feajs_destroy` /
//! `feajs_out_ptr`（静态可写 `f64` 输出单元地址；契约见
//! `crates/feajs-plugin-abi/include/feajs_plugin.h`）。
//!
//! 一个 crate 只能包含一个 `#[feajs_plugin]` 结构体（`feajs_plugin_entry` 等导出符号固定）。

use proc_macro::TokenStream;
use proc_macro2::TokenStream as TokenStream2;
use quote::{format_ident, quote};
use syn::parse::Parser;
use syn::punctuated::Punctuated;
use syn::{parse_macro_input, Expr, ExprLit, ItemStruct, Lit, LitStr, Meta, Token};

/// 为单轴材料结构体生成 fea.js 插件 ABI 导出（native 与 wasm32）。详见 crate 文档。
#[proc_macro_attribute]
pub fn feajs_plugin(attr: TokenStream, item: TokenStream) -> TokenStream {
    let metas = match Punctuated::<Meta, Token![,]>::parse_terminated.parse(attr) {
        Ok(m) => m,
        Err(e) => return e.to_compile_error().into(),
    };
    let item_struct = parse_macro_input!(item as ItemStruct);
    match expand(metas, item_struct) {
        Ok(ts) => ts.into(),
        Err(e) => e.to_compile_error().into(),
    }
}

fn expand(metas: Punctuated<Meta, Token![,]>, item: ItemStruct) -> syn::Result<TokenStream2> {
    if !item.generics.params.is_empty() {
        return Err(syn::Error::new_spanned(
            &item.generics,
            "feajs_plugin: 不支持泛型结构体（插件材料类型必须是非泛型具体类型）",
        ));
    }

    let mut name: Option<LitStr> = None;
    let mut plugin: Option<LitStr> = None;
    for meta in &metas {
        let Meta::NameValue(nv) = meta else {
            return Err(syn::Error::new_spanned(
                meta,
                "feajs_plugin: 属性必须为 key = \"value\" 形式（支持 name / plugin）",
            ));
        };
        let Expr::Lit(ExprLit {
            lit: Lit::Str(s), ..
        }) = &nv.value
        else {
            return Err(syn::Error::new_spanned(
                &nv.value,
                "feajs_plugin: 属性值必须是字符串字面量",
            ));
        };
        if nv.path.is_ident("name") {
            name = Some(s.clone());
        } else if nv.path.is_ident("plugin") {
            plugin = Some(s.clone());
        } else {
            return Err(syn::Error::new_spanned(
                &nv.path,
                "feajs_plugin: 未知属性键（支持 name / plugin）",
            ));
        }
    }

    let ident = item.ident.clone();
    let ident_str = ident.to_string();
    let name_lit = name.unwrap_or_else(|| LitStr::new(&ident_str, ident.span()));
    let plugin_lit = plugin.unwrap_or_else(|| name_lit.clone());
    if name_lit.value().trim().is_empty() {
        return Err(syn::Error::new_spanned(
            &name_lit,
            "feajs_plugin: name 不能为空",
        ));
    }
    if plugin_lit.value().trim().is_empty() {
        return Err(syn::Error::new_spanned(
            &plugin_lit,
            "feajs_plugin: plugin 不能为空",
        ));
    }

    let material_const = format_ident!("__FEAJS_MATERIAL_NAME_{}", ident);
    let plugin_const = format_ident!("__FEAJS_PLUGIN_NAME_{}", ident);
    let vtable_static = format_ident!("__FEAJS_VTABLE_{}", ident);
    let plugin_static = format_ident!("__FEAJS_PLUGIN_V1_{}", ident);
    // 内部包装函数用 snake_case 后缀（结构体名可能为 PascalCase，直接拼接会触发
    // `non_snake_case` 警告；这些函数不导出，不进入 ABI）。
    let helper = ident_str.to_lowercase();

    let f_type_name = format_ident!("__feajs_{}_type_name", helper);
    let f_create = format_ident!("__feajs_{}_create", helper);
    let f_destroy = format_ident!("__feajs_{}_destroy", helper);
    let f_clone = format_ident!("__feajs_{}_clone", helper);
    let f_set_trial_strain = format_ident!("__feajs_{}_set_trial_strain", helper);
    let f_strain = format_ident!("__feajs_{}_strain", helper);
    let f_stress = format_ident!("__feajs_{}_stress", helper);
    let f_tangent = format_ident!("__feajs_{}_tangent", helper);
    let f_initial_tangent = format_ident!("__feajs_{}_initial_tangent", helper);
    let f_commit_state = format_ident!("__feajs_{}_commit_state", helper);
    let f_revert_to_last_commit = format_ident!("__feajs_{}_revert_to_last_commit", helper);
    let f_revert_to_start = format_ident!("__feajs_{}_revert_to_start", helper);
    let f_init = format_ident!("__feajs_{}_init", helper);
    let f_shutdown = format_ident!("__feajs_{}_shutdown", helper);
    let f_write_out = format_ident!("__feajs_{}_write_out", helper);
    let out_static = format_ident!("__FEAJS_WASM_OUT_{}", ident);

    let expanded = quote! {
        #item

        // ------------------------------------------------------------------
        // 公共常量（native 与 wasm32 共用）
        // ------------------------------------------------------------------
        #[doc(hidden)]
        #[allow(non_upper_case_globals)]
        const #material_const: &str = #name_lit;

        // ------------------------------------------------------------------
        // 原生动态库 ABI v1（cdylib 导出）
        // ------------------------------------------------------------------
        #[cfg(not(target_arch = "wasm32"))]
        #[doc(hidden)]
        #[allow(non_upper_case_globals)]
        const #plugin_const: &str = #plugin_lit;

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_type_name() -> ::feajs_plugin_abi::FeajsStr {
            ::feajs_plugin_abi::FeajsStr::from_str(#material_const)
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_create() -> *mut ::core::ffi::c_void {
            let mat = <#ident as ::feajs_plugin_sdk::PluginUniaxial>::new_default();
            ::std::boxed::Box::into_raw(::std::boxed::Box::new(mat)).cast::<::core::ffi::c_void>()
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_destroy(handle: *mut ::core::ffi::c_void) {
            if !handle.is_null() {
                // SAFETY: handle 由本插件的 create/clone 返回，且未被重复销毁。
                unsafe {
                    drop(::std::boxed::Box::from_raw(handle.cast::<#ident>()));
                }
            }
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_clone(
            handle: *const ::core::ffi::c_void,
        ) -> *mut ::core::ffi::c_void {
            if handle.is_null() {
                return ::core::ptr::null_mut();
            }
            // SAFETY: handle 是有效的本材料句柄（调用方保证在调用期间存活）。
            let src = unsafe { &*handle.cast::<#ident>() };
            let cloned = <#ident as ::core::clone::Clone>::clone(src);
            ::std::boxed::Box::into_raw(::std::boxed::Box::new(cloned)).cast::<::core::ffi::c_void>()
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_set_trial_strain(
            handle: *mut ::core::ffi::c_void,
            strain: f64,
            rate: f64,
        ) -> i32 {
            if handle.is_null() {
                return ::feajs_plugin_abi::FEAJS_ERR;
            }
            // SAFETY: handle 是有效的本材料句柄；宿主保证不并发调用同一句柄。
            let m = unsafe { &mut *handle.cast::<#ident>() };
            match <#ident as ::feajs_plugin_sdk::PluginUniaxial>::set_trial_strain(
                m, strain, rate,
            ) {
                ::core::result::Result::Ok(()) => ::feajs_plugin_abi::FEAJS_OK,
                ::core::result::Result::Err(_) => ::feajs_plugin_abi::FEAJS_ERR,
            }
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_strain(handle: *const ::core::ffi::c_void) -> f64 {
            if handle.is_null() {
                return 0.0;
            }
            // SAFETY: handle 是有效的本材料句柄（只读调用）。
            let m = unsafe { &*handle.cast::<#ident>() };
            <#ident as ::feajs_plugin_sdk::PluginUniaxial>::strain(m)
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_stress(handle: *const ::core::ffi::c_void) -> f64 {
            if handle.is_null() {
                return 0.0;
            }
            // SAFETY: handle 是有效的本材料句柄（只读调用）。
            let m = unsafe { &*handle.cast::<#ident>() };
            <#ident as ::feajs_plugin_sdk::PluginUniaxial>::stress(m)
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_tangent(handle: *const ::core::ffi::c_void) -> f64 {
            if handle.is_null() {
                return 0.0;
            }
            // SAFETY: handle 是有效的本材料句柄（只读调用）。
            let m = unsafe { &*handle.cast::<#ident>() };
            <#ident as ::feajs_plugin_sdk::PluginUniaxial>::tangent(m)
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_initial_tangent(handle: *const ::core::ffi::c_void) -> f64 {
            if handle.is_null() {
                return 0.0;
            }
            // SAFETY: handle 是有效的本材料句柄（只读调用）。
            let m = unsafe { &*handle.cast::<#ident>() };
            <#ident as ::feajs_plugin_sdk::PluginUniaxial>::initial_tangent(m)
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_commit_state(handle: *mut ::core::ffi::c_void) -> i32 {
            if handle.is_null() {
                return ::feajs_plugin_abi::FEAJS_ERR;
            }
            // SAFETY: handle 是有效的本材料句柄；宿主保证不并发调用同一句柄。
            let m = unsafe { &mut *handle.cast::<#ident>() };
            match <#ident as ::feajs_plugin_sdk::PluginUniaxial>::commit_state(m) {
                ::core::result::Result::Ok(()) => ::feajs_plugin_abi::FEAJS_OK,
                ::core::result::Result::Err(_) => ::feajs_plugin_abi::FEAJS_ERR,
            }
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_revert_to_last_commit(handle: *mut ::core::ffi::c_void) -> i32 {
            if handle.is_null() {
                return ::feajs_plugin_abi::FEAJS_ERR;
            }
            // SAFETY: handle 是有效的本材料句柄；宿主保证不并发调用同一句柄。
            let m = unsafe { &mut *handle.cast::<#ident>() };
            match <#ident as ::feajs_plugin_sdk::PluginUniaxial>::revert_to_last_commit(m) {
                ::core::result::Result::Ok(()) => ::feajs_plugin_abi::FEAJS_OK,
                ::core::result::Result::Err(_) => ::feajs_plugin_abi::FEAJS_ERR,
            }
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_revert_to_start(handle: *mut ::core::ffi::c_void) -> i32 {
            if handle.is_null() {
                return ::feajs_plugin_abi::FEAJS_ERR;
            }
            // SAFETY: handle 是有效的本材料句柄；宿主保证不并发调用同一句柄。
            let m = unsafe { &mut *handle.cast::<#ident>() };
            match <#ident as ::feajs_plugin_sdk::PluginUniaxial>::revert_to_start(m) {
                ::core::result::Result::Ok(()) => ::feajs_plugin_abi::FEAJS_OK,
                ::core::result::Result::Err(_) => ::feajs_plugin_abi::FEAJS_ERR,
            }
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(non_upper_case_globals)]
        static #vtable_static: ::feajs_plugin_abi::FeajsUniaxialVtable =
            ::feajs_plugin_abi::FeajsUniaxialVtable {
                abi_version: ::feajs_plugin_abi::FEAJS_PLUGIN_ABI_VERSION,
                size: ::core::mem::size_of::<::feajs_plugin_abi::FeajsUniaxialVtable>(),
                type_name: ::core::option::Option::Some(#f_type_name),
                create: ::core::option::Option::Some(#f_create),
                destroy: ::core::option::Option::Some(#f_destroy),
                clone: ::core::option::Option::Some(#f_clone),
                set_trial_strain: ::core::option::Option::Some(#f_set_trial_strain),
                strain: ::core::option::Option::Some(#f_strain),
                stress: ::core::option::Option::Some(#f_stress),
                tangent: ::core::option::Option::Some(#f_tangent),
                initial_tangent: ::core::option::Option::Some(#f_initial_tangent),
                commit_state: ::core::option::Option::Some(#f_commit_state),
                revert_to_last_commit: ::core::option::Option::Some(#f_revert_to_last_commit),
                revert_to_start: ::core::option::Option::Some(#f_revert_to_start),
            };

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_init(
            host: *const ::feajs_plugin_abi::FeajsHostApi,
        ) -> i32 {
            if host.is_null() {
                return ::feajs_plugin_abi::FEAJS_ERR;
            }
            // 先只读取公共前缀校验 abi_version/size，通过后才复制完整 host 表
            // （避免旧版/短表在拒绝前被按完整结构越界读取）。
            if ::feajs_plugin_abi::check_header::<::feajs_plugin_abi::FeajsHostApi>(host).is_err()
            {
                return ::feajs_plugin_abi::FEAJS_ERR;
            }
            // SAFETY: host 非空、前缀校验通过且由宿主在本次调用期间保证有效。
            let host = unsafe { ::core::ptr::read_unaligned(host) };
            let ::core::option::Option::Some(register) = host.register_uniaxial else {
                return ::feajs_plugin_abi::FEAJS_ERR;
            };
            // SAFETY: 宿主保证 register_uniaxial 在 init 期间有效、host_ctx 合法。
            let rc = unsafe {
                register(
                    host.host_ctx,
                    ::feajs_plugin_abi::FeajsStr::from_str(#material_const),
                    &raw const #vtable_static,
                    ::core::ptr::null_mut(),
                )
            };
            if rc == ::feajs_plugin_abi::FEAJS_OK {
                ::feajs_plugin_abi::FEAJS_OK
            } else {
                ::feajs_plugin_abi::FEAJS_ERR
            }
        }

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(clippy::missing_safety_doc)]
        unsafe extern "C" fn #f_shutdown() {}

        #[cfg(not(target_arch = "wasm32"))]
        #[allow(non_upper_case_globals)]
        static #plugin_static: ::feajs_plugin_abi::FeajsPluginV1 =
            ::feajs_plugin_abi::FeajsPluginV1 {
                abi_version: ::feajs_plugin_abi::FEAJS_PLUGIN_ABI_VERSION,
                size: ::core::mem::size_of::<::feajs_plugin_abi::FeajsPluginV1>(),
                name: ::feajs_plugin_abi::FeajsStr::from_str(#plugin_const),
                init: ::core::option::Option::Some(#f_init),
                shutdown: ::core::option::Option::Some(#f_shutdown),
            };

        /// 原生动态库插件入口：返回插件内静态只读描述表。
        ///
        /// # Safety
        /// 仅由动态库加载器（`feajs-plugin-host`）调用；返回指针在动态库卸载前有效。
        #[cfg(not(target_arch = "wasm32"))]
        #[no_mangle]
        #[allow(clippy::missing_safety_doc)]
        pub unsafe extern "C" fn feajs_plugin_entry(
        ) -> *const ::feajs_plugin_abi::FeajsPluginV1 {
            &raw const #plugin_static
        }

        // ------------------------------------------------------------------
        // WASM 插件导出（M6-03 运行时；`feajs_call` + op 常量见 ABI 头文件）
        // ------------------------------------------------------------------
        /// WASM 导出：ABI 版本号（== `FEAJS_PLUGIN_ABI_VERSION`）。
        #[cfg(target_arch = "wasm32")]
        #[no_mangle]
        pub extern "C" fn feajs_abi_version() -> u32 {
            ::feajs_plugin_abi::FEAJS_PLUGIN_ABI_VERSION
        }

        /// WASM 导出：材料名 UTF-8 字节指针（静态数据）。
        #[cfg(target_arch = "wasm32")]
        #[no_mangle]
        pub extern "C" fn feajs_material_name_ptr() -> *const u8 {
            #material_const.as_ptr()
        }

        /// WASM 导出：材料名字节长度。
        #[cfg(target_arch = "wasm32")]
        #[no_mangle]
        pub extern "C" fn feajs_material_name_len() -> usize {
            #material_const.len()
        }

        /// WASM 导出：创建零状态材料句柄。
        #[cfg(target_arch = "wasm32")]
        #[no_mangle]
        pub extern "C" fn feajs_create() -> *mut ::core::ffi::c_void {
            let mat = <#ident as ::feajs_plugin_sdk::PluginUniaxial>::new_default();
            ::std::boxed::Box::into_raw(::std::boxed::Box::new(mat)).cast::<::core::ffi::c_void>()
        }

        /// WASM 导出：克隆句柄（失败返回 null）。
        ///
        /// # Safety
        /// `handle` 必须是 `feajs_create`/`feajs_clone` 返回的有效句柄（或 null）。
        #[cfg(target_arch = "wasm32")]
        #[no_mangle]
        #[allow(clippy::missing_safety_doc)]
        pub unsafe extern "C" fn feajs_clone(
            handle: *mut ::core::ffi::c_void,
        ) -> *mut ::core::ffi::c_void {
            if handle.is_null() {
                return ::core::ptr::null_mut();
            }
            // SAFETY: handle 由本模块 create/clone 返回且在调用期间存活。
            let src = unsafe { &*handle.cast::<#ident>() };
            let cloned = <#ident as ::core::clone::Clone>::clone(src);
            ::std::boxed::Box::into_raw(::std::boxed::Box::new(cloned)).cast::<::core::ffi::c_void>()
        }

        #[cfg(target_arch = "wasm32")]
        #[allow(non_upper_case_globals)]
        static mut #out_static: f64 = 0.0;

        /// WASM 导出：静态可写 `f64` 输出单元地址（供 `feajs_call(..., out)` 的取值类 op 写入）。
        ///
        /// JS 宿主每次调用后必须重新取 `exp.memory.buffer` 构造 `DataView` 再读
        /// `getFloat64(outPtr, true)`（wasm little-endian；防 `memory.grow` 使旧视图失效）。
        #[cfg(target_arch = "wasm32")]
        #[no_mangle]
        pub extern "C" fn feajs_out_ptr() -> *mut f64 {
            &raw mut #out_static
        }

        /// WASM 导出：销毁句柄（null 安全）。
        ///
        /// # Safety
        /// `handle` 必须是 `feajs_create`/`feajs_clone` 返回的句柄（或 null），且不得重复销毁。
        #[cfg(target_arch = "wasm32")]
        #[no_mangle]
        #[allow(clippy::missing_safety_doc)]
        pub unsafe extern "C" fn feajs_destroy(handle: *mut ::core::ffi::c_void) {
            if !handle.is_null() {
                // SAFETY: handle 由本模块 create/clone 返回且未被重复销毁。
                unsafe {
                    drop(::std::boxed::Box::from_raw(handle.cast::<#ident>()));
                }
            }
        }

        #[cfg(target_arch = "wasm32")]
        #[allow(clippy::missing_safety_doc)]
        unsafe fn #f_write_out(out: *mut f64, value: f64) -> i32 {
            if out.is_null() {
                return ::feajs_plugin_abi::FEAJS_ERR;
            }
            // SAFETY: out 非空；调用方保证可写 8 字节 f64。
            unsafe {
                *out = value;
            }
            ::feajs_plugin_abi::FEAJS_OK
        }

        /// WASM 导出：统一调用入口（`op` 见 `FEAJS_WASM_OP_*`；`out` 对取值类 op 必填）。
        ///
        /// # Safety
        /// `handle` 必须是本模块 create/clone 返回的有效句柄（非 null）；
        /// `out` 非 null 时必须指向可写 `f64` 的线性内存。
        #[cfg(target_arch = "wasm32")]
        #[no_mangle]
        #[allow(clippy::missing_safety_doc)]
        pub unsafe extern "C" fn feajs_call(
            handle: *mut ::core::ffi::c_void,
            op: u32,
            arg0: f64,
            arg1: f64,
            out: *mut f64,
        ) -> i32 {
            if handle.is_null() {
                return ::feajs_plugin_abi::FEAJS_ERR;
            }
            // SAFETY: handle 由本模块 create/clone 返回；同一句柄不并发调用。
            let m = unsafe { &mut *handle.cast::<#ident>() };
            match op {
                ::feajs_plugin_abi::FEAJS_WASM_OP_SET_TRIAL_STRAIN => {
                    match <#ident as ::feajs_plugin_sdk::PluginUniaxial>::set_trial_strain(
                        m, arg0, arg1,
                    ) {
                        ::core::result::Result::Ok(()) => ::feajs_plugin_abi::FEAJS_OK,
                        ::core::result::Result::Err(_) => ::feajs_plugin_abi::FEAJS_ERR,
                    }
                }
                ::feajs_plugin_abi::FEAJS_WASM_OP_STRESS => {
                    let v = <#ident as ::feajs_plugin_sdk::PluginUniaxial>::stress(m);
                    // SAFETY: out 由调用方保证（非空时可写 f64）。
                    unsafe { #f_write_out(out, v) }
                }
                ::feajs_plugin_abi::FEAJS_WASM_OP_TANGENT => {
                    let v = <#ident as ::feajs_plugin_sdk::PluginUniaxial>::tangent(m);
                    // SAFETY: out 由调用方保证（非空时可写 f64）。
                    unsafe { #f_write_out(out, v) }
                }
                ::feajs_plugin_abi::FEAJS_WASM_OP_COMMIT => {
                    match <#ident as ::feajs_plugin_sdk::PluginUniaxial>::commit_state(m) {
                        ::core::result::Result::Ok(()) => ::feajs_plugin_abi::FEAJS_OK,
                        ::core::result::Result::Err(_) => ::feajs_plugin_abi::FEAJS_ERR,
                    }
                }
                ::feajs_plugin_abi::FEAJS_WASM_OP_REVERT => {
                    match <#ident as ::feajs_plugin_sdk::PluginUniaxial>::revert_to_last_commit(m)
                    {
                        ::core::result::Result::Ok(()) => ::feajs_plugin_abi::FEAJS_OK,
                        ::core::result::Result::Err(_) => ::feajs_plugin_abi::FEAJS_ERR,
                    }
                }
                ::feajs_plugin_abi::FEAJS_WASM_OP_STRAIN => {
                    let v = <#ident as ::feajs_plugin_sdk::PluginUniaxial>::strain(m);
                    // SAFETY: out 由调用方保证（非空时可写 f64）。
                    unsafe { #f_write_out(out, v) }
                }
                ::feajs_plugin_abi::FEAJS_WASM_OP_INITIAL_TANGENT => {
                    let v = <#ident as ::feajs_plugin_sdk::PluginUniaxial>::initial_tangent(m);
                    // SAFETY: out 由调用方保证（非空时可写 f64）。
                    unsafe { #f_write_out(out, v) }
                }
                ::feajs_plugin_abi::FEAJS_WASM_OP_REVERT_TO_START => {
                    match <#ident as ::feajs_plugin_sdk::PluginUniaxial>::revert_to_start(m) {
                        ::core::result::Result::Ok(()) => ::feajs_plugin_abi::FEAJS_OK,
                        ::core::result::Result::Err(_) => ::feajs_plugin_abi::FEAJS_ERR,
                    }
                }
                // OP_CLONE（9）保留给独立导出 `feajs_clone`；其余未知 op 一律失败。
                _ => ::feajs_plugin_abi::FEAJS_ERR,
            }
        }
    };

    Ok(expanded)
}
