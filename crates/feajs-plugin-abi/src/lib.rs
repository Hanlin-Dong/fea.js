// SPDX-License-Identifier: MIT OR Apache-2.0
//! fea.js 插件 C ABI v1（原生动态库 `cdylib`；同时预留 WASM 插件 ABI 常量）。
//!
//! 本 crate 只定义**跨语言二进制契约**，不依赖 `feajs-core`（插件作者可独立编译）。
//! 设计见 `docs/specs/M6-02-plugin-abi-dylib-sdk.md`；C 头文件见
//! `crates/feajs-plugin-abi/include/feajs_plugin.h`（与本文逐字段一致）。
//!
//! # 契约要点
//!
//! - 插件（`crate-type = ["cdylib"]`）导出符号 [`FEAJS_PLUGIN_ENTRY_NAME`]：
//!   `const FeajsPluginV1 *feajs_plugin_entry(void)`，返回指向插件内**静态只读**描述表的指针。
//! - 三种表（`FeajsPluginV1` / `FeajsUniaxialVtable` / `FeajsHostApi`）以 [`FeajsAbiHeader`]
//!   （`abi_version: u32`, `size: usize`）为公共前缀。宿主与 SDK 宏必须先调用 [`check_header`]
//!   只读取该前缀，校验 `abi_version == FEAJS_PLUGIN_ABI_VERSION` 且 `size >= size_of::<完整类型>()`，
//!   通过后才复制/借用完整结构（短表/旧版表只读前缀即拒绝，避免越界读取的 ABI UB）。
//! - 校验通过后宿主调用 `init(&host_api)`；插件在 `init` 内通过 `host_api.register_uniaxial` 登记材料
//!   （vtable 静态、内容不可变，必需函数指针全部非空）。`init` 失败（返回非 0 或登记回调报错）时
//!   宿主会先调用 `shutdown`（若提供）再卸载/返回错误。
//! - 材料对象是**不透明句柄**（`*mut c_void`）：由插件 `create` 创建、插件 `destroy` 销毁、
//!   `clone` 复制（新句柄独立）。宿主绝不解释句柄内容。
//! - 字符串用 [`FeajsStr`]（UTF-8 字节 + 长度；不要求 nul 终止）。插件返回的字符串指针须在
//!   插件被卸载前一直有效（通常指向静态数据）。
//! - 返回状态码：`0`（[`FEAJS_OK`]）成功，非 `0`（[`FEAJS_ERR`] 或自定义）失败。
//! - **线程安全契约**：一个句柄不得在两个线程上并发调用；不同句柄可并发（M6-02 宿主按此假设
//!   包装为 `Send`）。插件不得让 panic 跨过 `extern "C"` 边界（release 用 `panic = "abort"`）。
//! - `FeajsPluginV1` / `FeajsUniaxialVtable` 作为 `static` 需要 `Sync`：本 crate 为只读描述表
//!   提供 `unsafe impl Sync`（安全前提：描述表构建后不再修改，指针指向 `'static` 数据）。

#![allow(clippy::missing_safety_doc)]

use std::ffi::c_void;

/// 当前插件 ABI 版本。`FeajsPluginV1` / `FeajsUniaxialVtable` / `FeajsHostApi` 的 `abi_version`
/// 必须等于该值。
pub const FEAJS_PLUGIN_ABI_VERSION: u32 = 1;

/// 成功状态码。
pub const FEAJS_OK: i32 = 0;
/// 通用失败状态码（插件也可返回其它非 0 值，宿主一律视为失败）。
pub const FEAJS_ERR: i32 = 1;

/// 原生动态库入口符号（nul 终止，供 `libloading::Library::get` 使用）。
pub const FEAJS_PLUGIN_ENTRY_SYMBOL: &[u8] = b"feajs_plugin_entry\0";
/// 原生动态库入口符号名（不含 nul）。
pub const FEAJS_PLUGIN_ENTRY_NAME: &str = "feajs_plugin_entry";

// ---------------------------------------------------------------------------
// WASM 插件 ABI 预留常量（M6-03 运行时使用；`#[feajs_plugin]` 宏在 wasm32 下生成对应导出）
// ---------------------------------------------------------------------------

/// WASM 导出：`fn feajs_abi_version() -> u32`（必须等于 [`FEAJS_PLUGIN_ABI_VERSION`]）。
pub const FEAJS_WASM_EXPORT_ABI_VERSION: &str = "feajs_abi_version";
/// WASM 导出：`fn feajs_material_name_ptr() -> *const u8`（材料名 UTF-8 静态字节指针）。
pub const FEAJS_WASM_EXPORT_MATERIAL_NAME_PTR: &str = "feajs_material_name_ptr";
/// WASM 导出：`fn feajs_material_name_len() -> usize`（材料名字节长度）。
pub const FEAJS_WASM_EXPORT_MATERIAL_NAME_LEN: &str = "feajs_material_name_len";
/// WASM 导出：`fn feajs_create() -> *mut c_void`（新句柄；零状态）。
pub const FEAJS_WASM_EXPORT_CREATE: &str = "feajs_create";
/// WASM 导出：`fn feajs_call(handle, op, arg0, arg1, out) -> i32`（见 `FEAJS_WASM_OP_*`）。
pub const FEAJS_WASM_EXPORT_CALL: &str = "feajs_call";
/// WASM 导出：`fn feajs_clone(handle) -> *mut c_void`（新句柄；失败返回 null）。
pub const FEAJS_WASM_EXPORT_CLONE: &str = "feajs_clone";
/// WASM 导出：`fn feajs_destroy(handle)`（释放句柄；null 安全）。
pub const FEAJS_WASM_EXPORT_DESTROY: &str = "feajs_destroy";
/// WASM 导出：`fn feajs_out_ptr() -> *mut f64`（静态可写 `f64` 输出单元地址；M6-03）。
///
/// JS 宿主无法直接取得插件内存中的可写 `f64` 地址，故由插件导出该静态单元指针，
/// 调用 `feajs_call(h, op, arg0, arg1, out_ptr)` 后以 **重新取得的** `memory.buffer`
/// 构造 `DataView` 读取（wasm little-endian）。每次调用后必须重新取 `memory.buffer`，
/// 防 `memory.grow` 使旧视图失效。
pub const FEAJS_WASM_EXPORT_OUT_PTR: &str = "feajs_out_ptr";

/// WASM `feajs_call` op：`set_trial_strain(arg0 = strain, arg1 = rate)`；`out` 忽略。
pub const FEAJS_WASM_OP_SET_TRIAL_STRAIN: u32 = 1;
/// WASM `feajs_call` op：把 `stress()` 写入 `*out`（`out` 必填，否则 `FEAJS_ERR`）。
pub const FEAJS_WASM_OP_STRESS: u32 = 2;
/// WASM `feajs_call` op：把 `tangent()` 写入 `*out`。
pub const FEAJS_WASM_OP_TANGENT: u32 = 3;
/// WASM `feajs_call` op：`commit_state()`；`out` 忽略。
pub const FEAJS_WASM_OP_COMMIT: u32 = 4;
/// WASM `feajs_call` op：`revert_to_last_commit()`；`out` 忽略。
pub const FEAJS_WASM_OP_REVERT: u32 = 5;
/// WASM `feajs_call` op：把 `strain()` 写入 `*out`。
pub const FEAJS_WASM_OP_STRAIN: u32 = 6;
/// WASM `feajs_call` op：把 `initial_tangent()` 写入 `*out`。
pub const FEAJS_WASM_OP_INITIAL_TANGENT: u32 = 7;
/// WASM `feajs_call` op：`revert_to_start()`；`out` 忽略。
pub const FEAJS_WASM_OP_REVERT_TO_START: u32 = 8;
/// WASM `feajs_call` op：clone（保留编号；`feajs_call` 收到该 op 返回 `FEAJS_ERR`，
/// 请调用独立导出 `feajs_clone`）。
pub const FEAJS_WASM_OP_CLONE: u32 = 9;

/// 任意 ABI 表（`FeajsUniaxialVtable` / `FeajsHostApi` / `FeajsPluginV1`）的公共前缀头。
///
/// 三种表的前两个字段布局相同（`abi_version: u32` + 对齐填充 + `size: usize`，64 位共 16 B）。
/// 宿主与 SDK 宏在读取/借用完整表之前，必须先用 [`check_header`] 只读取该前缀并校验
/// `abi_version` 与 `size >= size_of::<完整类型>()`；通过后才复制完整结构。这样旧版/截断的
/// 短表会在拒绝前只被读取前缀，不会被按完整结构越界读取（ABI UB）。
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct FeajsAbiHeader {
    /// 必须 == [`FEAJS_PLUGIN_ABI_VERSION`]。
    pub abi_version: u32,
    /// 表声明的字节数；必须 >= 完整结构尺寸 `size_of::<T>()`。
    pub size: usize,
}

/// ABI 表前缀校验失败原因（宿主映射为 `AbiMismatch`，插件 `init` 映射为 [`FEAJS_ERR`]）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AbiHeaderError {
    /// 表指针为 null。
    Null,
    /// `abi_version` 不是当前 ABI 版本（`got` 为表声明版本）。
    VersionMismatch {
        /// 表声明的 `abi_version`。
        got: u32,
    },
    /// `size` 小于完整表尺寸（短表/旧版表）。
    SizeTooSmall {
        /// 表声明的 `size`。
        got: usize,
        /// 当前完整表尺寸 `size_of::<T>()`。
        want: usize,
    },
}

/// 先读取并校验 ABI 表公共前缀（只读 `size_of::<FeajsAbiHeader>()` 字节，不读取完整表）。
///
/// 返回 `Ok(header)` 后，调用方可安全地按完整 `T` 复制/借用（建议用 `ptr::read_unaligned`；
/// 指针有效性与 `T` 的对齐仍由调用方按 ABI 契约保证）。短表 → `SizeTooSmall`，
/// 版本不符 → `VersionMismatch`，空指针 → `Null`。
///
/// # Safety
/// `ptr` 为 null，或指向至少 `size_of::<FeajsAbiHeader>()` 字节可读内存（ABI 表前缀）。
pub unsafe fn check_header<T>(ptr: *const T) -> Result<FeajsAbiHeader, AbiHeaderError> {
    if ptr.is_null() {
        return Err(AbiHeaderError::Null);
    }
    // SAFETY: 由调用方保证指针指向至少前缀大小的可读内存；read_unaligned 不要求对齐。
    let header = unsafe { core::ptr::read_unaligned(ptr.cast::<FeajsAbiHeader>()) };
    if header.abi_version != FEAJS_PLUGIN_ABI_VERSION {
        return Err(AbiHeaderError::VersionMismatch {
            got: header.abi_version,
        });
    }
    let want = core::mem::size_of::<T>();
    if header.size < want {
        return Err(AbiHeaderError::SizeTooSmall {
            got: header.size,
            want,
        });
    }
    Ok(header)
}

/// 跨 ABI 字符串视图：UTF-8 字节指针 + 长度（不要求 nul 终止；`len == 0` 时 `ptr` 可为 null）。
#[repr(C)]
#[derive(Clone, Copy)]
pub struct FeajsStr {
    /// UTF-8 字节首地址（长度 `len`）。
    pub ptr: *const u8,
    /// 字节长度。
    pub len: usize,
}

impl FeajsStr {
    /// 由 Rust 字符串借用构造：指针/长度指向 `s` 的底层字节，**不复制**。
    /// 调用方须保证 `s` 的生命周期覆盖该 `FeajsStr` 的使用期（通常为 `'static` 字面量）。
    pub const fn from_str(s: &str) -> Self {
        Self {
            ptr: s.as_ptr(),
            len: s.len(),
        }
    }

    /// 空字符串（`ptr = null`, `len = 0`）。
    pub const fn empty() -> Self {
        Self {
            ptr: core::ptr::null(),
            len: 0,
        }
    }
}

// SAFETY: `FeajsStr` 只是 (指针, 长度) 只读描述；ABI 契约要求指针指向 `'static` 只读数据，
// 因此跨线程共享该描述不产生数据竞争（解引用仍由调用方以 `unsafe` 承担有效性责任）。
unsafe impl Send for FeajsStr {}
// SAFETY: 同上。
unsafe impl Sync for FeajsStr {}

/// 单轴材料 vtable（C ABI v1）。插件提供**静态只读**实例；所有字段必须非空
/// （`Option` 仅为 FFI 表示；宿主加载时校验全部函数指针非空）。
///
/// 状态码约定：返回 `i32` 的函数返回 `FEAJS_OK`（0）成功、非 0 失败。
/// 句柄参数为空指针时各函数应安全返回（`destroy`/`strain` 等无返回值函数空指针为 no-op /
/// 返回 0.0；宿主不会主动传 null）。
#[repr(C)]
#[derive(Clone, Copy)]
pub struct FeajsUniaxialVtable {
    /// 必须 == [`FEAJS_PLUGIN_ABI_VERSION`]。
    pub abi_version: u32,
    /// 必须 >= `size_of::<FeajsUniaxialVtable>()`。
    pub size: usize,
    /// 材料类型名（如 `"MyDamper"`；返回的字符串须在插件卸载前有效）。
    pub type_name: Option<unsafe extern "C" fn() -> FeajsStr>,
    /// 创建零状态材料实例（返回不透明句柄；失败返回 null）。
    pub create: Option<unsafe extern "C" fn() -> *mut c_void>,
    /// 销毁 `create`/`clone` 返回的句柄（null 安全）。
    pub destroy: Option<unsafe extern "C" fn(*mut c_void)>,
    /// 克隆句柄（返回独立新句柄；失败返回 null）。
    pub clone: Option<unsafe extern "C" fn(*const c_void) -> *mut c_void>,
    /// 设 trial 应变 `(strain, rate)`；返回状态码。
    pub set_trial_strain: Option<unsafe extern "C" fn(*mut c_void, f64, f64) -> i32>,
    /// 当前 trial 应变。
    pub strain: Option<unsafe extern "C" fn(*const c_void) -> f64>,
    /// 当前 trial 应力。
    pub stress: Option<unsafe extern "C" fn(*const c_void) -> f64>,
    /// 当前切线模量 `∂σ/∂ε`。
    pub tangent: Option<unsafe extern "C" fn(*const c_void) -> f64>,
    /// 初始切线模量。
    pub initial_tangent: Option<unsafe extern "C" fn(*const c_void) -> f64>,
    /// 提交 trial 状态到 lastCommit；返回状态码。
    pub commit_state: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
    /// 回滚到 lastCommit；返回状态码。
    pub revert_to_last_commit: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
    /// 回滚到初始状态；返回状态码。
    pub revert_to_start: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
}

// SAFETY: vtable 是构建后不再修改的只读函数指针表；函数指针本身 `Send + Sync`。
unsafe impl Send for FeajsUniaxialVtable {}
// SAFETY: 同上。
unsafe impl Sync for FeajsUniaxialVtable {}

/// 宿主提供给插件的 API 表（C ABI v1）。宿主在调用 `init` 期间构造并传入；
/// 插件只能在 `init` 内使用（不得保存指向该表的指针到 init 之后）。
#[repr(C)]
#[derive(Clone, Copy)]
pub struct FeajsHostApi {
    /// 必须 == [`FEAJS_PLUGIN_ABI_VERSION`]。
    pub abi_version: u32,
    /// 必须 >= `size_of::<FeajsHostApi>()`。
    pub size: usize,
    /// 宿主上下文（宿主不透明指针；原样回传给下面两个回调）。
    pub host_ctx: *mut c_void,
    /// 注册单轴材料：`(host_ctx, name, vtable, user) -> 状态码`。
    /// `vtable` 必须是插件内静态只读表；`user` 保留（M6-02 传 null）。
    pub register_uniaxial: Option<
        unsafe extern "C" fn(
            host_ctx: *mut c_void,
            name: FeajsStr,
            vtable: *const FeajsUniaxialVtable,
            user: *mut c_void,
        ) -> i32,
    >,
    /// 日志输出：`(host_ctx, level, msg)`（`level`：0=debug、1=info、2=warn、3=error）。
    pub log: Option<unsafe extern "C" fn(host_ctx: *mut c_void, level: u32, msg: FeajsStr)>,
}

// SAFETY: `FeajsHostApi` 只在 init 调用期间以只读方式使用；指针字段指向调用期内有效的数据。
// `Send/Sync` 仅为让插件可在静态/共享上下文中持有该类型（M6-02 不要求跨线程保存）。
unsafe impl Send for FeajsHostApi {}
// SAFETY: 同上。
unsafe impl Sync for FeajsHostApi {}

/// 插件描述表（C ABI v1）——入口函数 `feajs_plugin_entry` 返回指向静态实例的指针。
#[repr(C)]
#[derive(Clone, Copy)]
pub struct FeajsPluginV1 {
    /// 必须 == [`FEAJS_PLUGIN_ABI_VERSION`]。
    pub abi_version: u32,
    /// 必须 >= `size_of::<FeajsPluginV1>()`。
    pub size: usize,
    /// 插件名（如 `"my-damper"`；返回的字符串须在插件卸载前有效）。
    pub name: FeajsStr,
    /// 初始化回调：宿主传入 API 表，插件在其中登记全部材料；返回 `FEAJS_OK` 成功。
    pub init: Option<unsafe extern "C" fn(host: *const FeajsHostApi) -> i32>,
    /// 关闭回调（可选）：宿主在卸载动态库前调用（此时所有材料实例与工厂均已释放）。
    pub shutdown: Option<unsafe extern "C" fn()>,
}

// SAFETY: 插件描述表是构建后不再修改的静态只读数据（指针指向 `'static` 数据）。
unsafe impl Send for FeajsPluginV1 {}
// SAFETY: 同上。
unsafe impl Sync for FeajsPluginV1 {}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::{offset_of, size_of};

    #[test]
    fn version_and_status_constants_are_stable() {
        assert_eq!(FEAJS_PLUGIN_ABI_VERSION, 1);
        assert_eq!(FEAJS_OK, 0);
        assert_eq!(FEAJS_ERR, 1);
        assert_eq!(FEAJS_PLUGIN_ENTRY_SYMBOL, b"feajs_plugin_entry\0");
        assert_eq!(FEAJS_PLUGIN_ENTRY_NAME, "feajs_plugin_entry");
    }

    #[test]
    fn wasm_op_and_export_constants_are_stable() {
        assert_eq!(FEAJS_WASM_OP_SET_TRIAL_STRAIN, 1);
        assert_eq!(FEAJS_WASM_OP_STRESS, 2);
        assert_eq!(FEAJS_WASM_OP_TANGENT, 3);
        assert_eq!(FEAJS_WASM_OP_COMMIT, 4);
        assert_eq!(FEAJS_WASM_OP_REVERT, 5);
        assert_eq!(FEAJS_WASM_OP_STRAIN, 6);
        assert_eq!(FEAJS_WASM_OP_INITIAL_TANGENT, 7);
        assert_eq!(FEAJS_WASM_OP_REVERT_TO_START, 8);
        assert_eq!(FEAJS_WASM_OP_CLONE, 9);
        assert_eq!(FEAJS_WASM_EXPORT_ABI_VERSION, "feajs_abi_version");
        assert_eq!(
            FEAJS_WASM_EXPORT_MATERIAL_NAME_PTR,
            "feajs_material_name_ptr"
        );
        assert_eq!(
            FEAJS_WASM_EXPORT_MATERIAL_NAME_LEN,
            "feajs_material_name_len"
        );
        assert_eq!(FEAJS_WASM_EXPORT_CREATE, "feajs_create");
        assert_eq!(FEAJS_WASM_EXPORT_CALL, "feajs_call");
        assert_eq!(FEAJS_WASM_EXPORT_CLONE, "feajs_clone");
        assert_eq!(FEAJS_WASM_EXPORT_DESTROY, "feajs_destroy");
        assert_eq!(FEAJS_WASM_EXPORT_OUT_PTR, "feajs_out_ptr");
    }

    #[test]
    fn feajs_str_from_str_borrows_bytes() {
        let s = "MyDamper";
        let fs = FeajsStr::from_str(s);
        assert_eq!(fs.ptr, s.as_ptr());
        assert_eq!(fs.len, s.len());
        // SAFETY: `s` 在本作用域内存活，ptr/len 由 `from_str` 保证有效。
        let bytes = unsafe { core::slice::from_raw_parts(fs.ptr, fs.len) };
        assert_eq!(bytes, s.as_bytes());

        let empty = FeajsStr::empty();
        assert!(empty.ptr.is_null());
        assert_eq!(empty.len, 0);
        let fs2 = FeajsStr::from_str("");
        assert_eq!(fs2.len, 0);
    }

    #[cfg(target_pointer_width = "64")]
    #[test]
    fn repr_c_layout_matches_c_header_on_64bit() {
        // FeajsStr = ptr(8) + len(8) = 16
        assert_eq!(size_of::<FeajsStr>(), 16);
        assert_eq!(offset_of!(FeajsStr, ptr), 0);
        assert_eq!(offset_of!(FeajsStr, len), 8);

        // FeajsUniaxialVtable = abi_version(4) + pad(4) + size(8) + 12 × fn(8) = 112
        assert_eq!(size_of::<FeajsUniaxialVtable>(), 112);
        assert_eq!(offset_of!(FeajsUniaxialVtable, abi_version), 0);
        assert_eq!(offset_of!(FeajsUniaxialVtable, size), 8);
        assert_eq!(offset_of!(FeajsUniaxialVtable, type_name), 16);
        assert_eq!(offset_of!(FeajsUniaxialVtable, create), 24);
        assert_eq!(offset_of!(FeajsUniaxialVtable, destroy), 32);
        assert_eq!(offset_of!(FeajsUniaxialVtable, clone), 40);
        assert_eq!(offset_of!(FeajsUniaxialVtable, set_trial_strain), 48);
        assert_eq!(offset_of!(FeajsUniaxialVtable, strain), 56);
        assert_eq!(offset_of!(FeajsUniaxialVtable, stress), 64);
        assert_eq!(offset_of!(FeajsUniaxialVtable, tangent), 72);
        assert_eq!(offset_of!(FeajsUniaxialVtable, initial_tangent), 80);
        assert_eq!(offset_of!(FeajsUniaxialVtable, commit_state), 88);
        assert_eq!(offset_of!(FeajsUniaxialVtable, revert_to_last_commit), 96);
        assert_eq!(offset_of!(FeajsUniaxialVtable, revert_to_start), 104);

        // FeajsHostApi = abi_version(4) + pad(4) + size(8) + host_ctx(8) + 2 × fn(8) = 40
        assert_eq!(size_of::<FeajsHostApi>(), 40);
        assert_eq!(offset_of!(FeajsHostApi, abi_version), 0);
        assert_eq!(offset_of!(FeajsHostApi, size), 8);
        assert_eq!(offset_of!(FeajsHostApi, host_ctx), 16);
        assert_eq!(offset_of!(FeajsHostApi, register_uniaxial), 24);
        assert_eq!(offset_of!(FeajsHostApi, log), 32);

        // FeajsPluginV1 = abi_version(4) + pad(4) + size(8) + name(16) + 2 × fn(8) = 48
        assert_eq!(size_of::<FeajsPluginV1>(), 48);
        assert_eq!(offset_of!(FeajsPluginV1, abi_version), 0);
        assert_eq!(offset_of!(FeajsPluginV1, size), 8);
        assert_eq!(offset_of!(FeajsPluginV1, name), 16);
        assert_eq!(offset_of!(FeajsPluginV1, init), 32);
        assert_eq!(offset_of!(FeajsPluginV1, shutdown), 40);

        // Option<fn> 与裸函数指针同尺寸（可空指针优化）。
        assert_eq!(
            size_of::<Option<unsafe extern "C" fn()>>(),
            size_of::<*const c_void>()
        );

        // 公共前缀头：abi_version(4) + pad(4) + size(8) = 16，与三种表前两字段布局一致。
        assert_eq!(size_of::<FeajsAbiHeader>(), 16);
        assert_eq!(offset_of!(FeajsAbiHeader, abi_version), 0);
        assert_eq!(offset_of!(FeajsAbiHeader, size), 8);
        for (off_v, off_s) in [
            (
                offset_of!(FeajsUniaxialVtable, abi_version),
                offset_of!(FeajsUniaxialVtable, size),
            ),
            (
                offset_of!(FeajsHostApi, abi_version),
                offset_of!(FeajsHostApi, size),
            ),
            (
                offset_of!(FeajsPluginV1, abi_version),
                offset_of!(FeajsPluginV1, size),
            ),
        ] {
            assert_eq!(off_v, offset_of!(FeajsAbiHeader, abi_version));
            assert_eq!(off_s, offset_of!(FeajsAbiHeader, size));
        }
    }

    #[test]
    fn check_header_reads_only_prefix_and_rejects_short_or_bad_version() {
        let ok = FeajsAbiHeader {
            abi_version: FEAJS_PLUGIN_ABI_VERSION,
            size: size_of::<FeajsPluginV1>(),
        };
        // SAFETY: `ok` 是至少前缀大小的有效对象；声明尺寸足够，完整表未被读取。
        let h = unsafe { check_header::<FeajsPluginV1>((&raw const ok).cast::<FeajsPluginV1>()) }
            .expect("valid header");
        assert_eq!(h.abi_version, 1);
        assert_eq!(h.size, size_of::<FeajsPluginV1>());

        // 短表：只有 16 B 前缀，声明 size = 8 → 必须在读取完整表前拒绝。
        let short = FeajsAbiHeader {
            abi_version: FEAJS_PLUGIN_ABI_VERSION,
            size: 8,
        };
        // SAFETY: `short` 是 16 B 的有效对象；check_header 只读前缀，不越界。
        let err = unsafe {
            check_header::<FeajsUniaxialVtable>((&raw const short).cast::<FeajsUniaxialVtable>())
        }
        .unwrap_err();
        assert_eq!(
            err,
            AbiHeaderError::SizeTooSmall {
                got: 8,
                want: size_of::<FeajsUniaxialVtable>(),
            }
        );

        let bad_ver = FeajsAbiHeader {
            abi_version: 999,
            size: size_of::<FeajsPluginV1>(),
        };
        // SAFETY: 同上（前缀可读）。
        let err =
            unsafe { check_header::<FeajsPluginV1>((&raw const bad_ver).cast::<FeajsPluginV1>()) }
                .unwrap_err();
        assert_eq!(err, AbiHeaderError::VersionMismatch { got: 999 });

        // SAFETY: 空指针由 check_header 先行判断，不解引用。
        let err = unsafe { check_header::<FeajsPluginV1>(core::ptr::null::<FeajsPluginV1>()) }
            .unwrap_err();
        assert_eq!(err, AbiHeaderError::Null);
    }
}
