// SPDX-License-Identifier: MIT OR Apache-2.0
//! 原生动态库插件宿主加载器（M6-02，native only）。
//!
//! 用 [`libloading`] 加载 `cdylib` 插件（C ABI v1，见 `feajs-plugin-abi`）：
//!
//! 1. [`LoadedPlugin::load`] 打开动态库，查入口符号 `feajs_plugin_entry`；
//! 2. 校验 [`FeajsPluginV1`] 的 `abi_version == 1` 与 `size >= size_of`，读取插件名；
//! 3. 构造 [`FeajsHostApi`] 并调用 `init`，在 `init` 期间通过 `register_uniaxial` 回调收集
//!    材料 `(name, vtable)`（逐项校验 vtable：`abi_version`、`size`、全部必需函数指针非空、
//!    名称非空且不重名、`type_name()` 返回合法 UTF-8）；
//! 4. 之后可 [`LoadedPlugin::create_uniaxial`] 直接创建材料，或 [`LoadedPlugin::install`] 把
//!    插件材料登记进 `feajs_core::Registry`（工厂闭包捕获 `Arc<PluginInner>`，保证注册表/
//!    材料实例存活期间动态库不被卸载）。
//!
//! # 生命周期
//!
//! [`LoadedPlugin`]、所有由它创建的材料（[`PluginUniaxialMaterial`]）与安装到 `Registry` 的
//! 工厂闭包共享同一个 `Arc<PluginInner>`：
//! - 动态库在最后一个引用释放时卸载；卸载前在 `PluginInner::drop` 中调用插件的 `shutdown`
//!   （若提供），此时已无材料句柄/工厂存活；
//! - 每个材料句柄在 `Drop` 中调用插件 vtable 的 `destroy`（库仍驻留）；
//! - 因此 `drop(plugin)` 后，已安装的 `Registry` 仍可安全创建/使用材料。
//!
//! # 错误映射（`FeaError`）
//!
//! | 情形 | 错误 |
//! |---|---|
//! | 动态库打不开（路径不存在/非动态库） | `Io("plugin load failed: <path>: <e>")` |
//! | 缺入口符号 / 入口或描述表为空 / `size` 不足 / `init` 缺失 / 插件名非法 | `AbiMismatch { got: 0, want: 1 }`（`got = 0` 表示无法建立 v1 调用约定） |
//! | `abi_version != 1`（描述表或 vtable） | `AbiMismatch { got: <实际版本>, want: 1 }` |
//! | vtable 为空 / `size` 不足 | `AbiMismatch { got: 0, want: 1 }` |
//! | vtable 缺必需函数指针 | `Other("plugin <name>: material <name>: vtable field \"<field>\" is null")` |
//! | 材料名非法（空/非 UTF-8）或重名 | `BadArgs` |
//! | `type_name()` 返回非法 UTF-8 或空名 | `Other` |
//! | `init` 返回非 0（且回调未记录具体错误） | `Other("plugin <name> init failed with status <rc>")`（失败路径先调用插件 `shutdown`（若提供）） |
//! | `init` 期间回调登记失败（`ctx.error`） | 保留回调记录的错误（`BadArgs`/`AbiMismatch`/`Other`）；失败路径先调用插件 `shutdown`（若提供） |
//! | 未知材料名 | `BadArgs`（消息含 `unknown material` 与已注册名单） |
//! | 插件材料收到非空 `Params`（M6-02 无参插件材料） | `BadArgs` |
//! | `create()`/`clone()` 返回空句柄 | `Other`（clone 的 `clone_box` 无 `Result`，按 ABI 违约 panic） |
//! | 材料方法返回非 0 状态码 | `Other("plugin <plugin> material <name>: <method> failed (status <rc>)")` |
//! | `set_trial_strain` 的 strain/rate 非有限 | `NonFinite`（调用插件前拦截） |
//!
//! # 限制（M6-02）
//!
//! - 只支持单轴材料（`uniaxialMaterial`）；ND 材料/截面/元素注册留待 M6 第二批。
//! - vtable `create()` 无参数：插件材料仅使用插件默认常量；`Registry` 工厂收到非空 `Params`
//!   时返回 `BadArgs`。
//! - 线程安全：同一句柄不得并发调用；不同句柄可并发（宿主把材料包装为 `Send`，见
//!   `unsafe impl Send for PluginUniaxialMaterial` 的安全理由）。插件须自行保证跨线程安全。

use std::collections::{BTreeMap, HashSet};
use std::ffi::c_void;
use std::path::Path;
use std::sync::{Arc, Mutex, OnceLock};

use feajs_core::{FeaError, Params, Registry, UniaxialFactory, UniaxialMaterial};
use feajs_plugin_abi::{
    check_header, AbiHeaderError, FeajsHostApi, FeajsPluginV1, FeajsStr, FeajsUniaxialVtable,
    FEAJS_OK, FEAJS_PLUGIN_ABI_VERSION, FEAJS_PLUGIN_ENTRY_SYMBOL,
};
use libloading::Library;

type EntryFn = unsafe extern "C" fn() -> *const FeajsPluginV1;

/// vtable 必需的非空函数指针清单（字段名用于错误诊断；M6-02 vtable 全部字段必需）。
fn missing_vtable_function(vt: &FeajsUniaxialVtable) -> Option<&'static str> {
    if vt.type_name.is_none() {
        Some("type_name")
    } else if vt.create.is_none() {
        Some("create")
    } else if vt.destroy.is_none() {
        Some("destroy")
    } else if vt.clone.is_none() {
        Some("clone")
    } else if vt.set_trial_strain.is_none() {
        Some("set_trial_strain")
    } else if vt.strain.is_none() {
        Some("strain")
    } else if vt.stress.is_none() {
        Some("stress")
    } else if vt.tangent.is_none() {
        Some("tangent")
    } else if vt.initial_tangent.is_none() {
        Some("initial_tangent")
    } else if vt.commit_state.is_none() {
        Some("commit_state")
    } else if vt.revert_to_last_commit.is_none() {
        Some("revert_to_last_commit")
    } else if vt.revert_to_start.is_none() {
        Some("revert_to_start")
    } else {
        None
    }
}

/// 进程级名称驻留表：同一字符串只 `Box::leak` 一次（重复加载/卸载插件不累积字符串泄漏）。
///
/// `UniaxialMaterial::type_name` / `UniaxialMaterial` 描述要求 `&'static str`，故名称必须
/// 驻留到进程结束；驻留表按**唯一字符串**去重（上限 = 进程内出现过的不同材料名/类型名数量，
/// 与 load/unload 次数无关）。
fn intern_str(s: &str) -> &'static str {
    static INTERN: OnceLock<Mutex<HashSet<&'static str>>> = OnceLock::new();
    let mut guard = INTERN
        .get_or_init(|| Mutex::new(HashSet::new()))
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    if let Some(&existing) = guard.get(s) {
        return existing;
    }
    let leaked: &'static str = Box::leak(s.to_owned().into_boxed_str());
    guard.insert(leaked);
    leaked
}

/// 已登记材料的只读描述：vtable 副本（函数指针表）+ 驻留缓存的名称（`&'static str`）。
#[derive(Clone, Copy)]
struct MaterialDef {
    vtable: FeajsUniaxialVtable,
    /// 注册名（`Registry` 键；进程内驻留，同名只泄漏一次）。
    name: &'static str,
    /// `vtable.type_name()` 返回的类型名（进程内驻留）。
    type_name: &'static str,
}

// SAFETY: `MaterialDef` 含原始函数指针，但全部指向已加载插件内静态代码/只读 vtable；
// 其生命周期由持有者 `Arc<PluginInner>` 保证（库在 `PluginInner` 释放前不卸载）。
// 线程安全契约：不同句柄可并发；vtable 函数本身无共享可变状态（SDK 宏生成的是按句柄调用）。
unsafe impl Send for MaterialDef {}
// SAFETY: 同上。
unsafe impl Sync for MaterialDef {}

/// 插件共享内部状态：动态库句柄 + 已登记材料 + 生命周期钩子。
struct PluginInner {
    /// 动态库句柄：仅用于保活（本结构释放时卸载）。字段名带下划线：不直接读取，但必须在
    /// `Arc<PluginInner>` 存活期间保持加载状态（`Drop::drop` 中先调用插件关闭回调，随后字段
    /// 释放 → 动态库卸载；`materials` 只是函数指针/字符串描述，无 drop 副作用）。
    _lib: Library,
    name: String,
    materials: BTreeMap<String, MaterialDef>,
    logs: Vec<String>,
    shutdown: Option<unsafe extern "C" fn()>,
}

impl Drop for PluginInner {
    fn drop(&mut self) {
        if let Some(shutdown) = self.shutdown {
            // SAFETY: `shutdown` 来自已加载插件的 `FeajsPluginV1`；此刻所有材料实例与工厂
            // 均已释放（`Arc` 强引用归零），库仍在内存中（`lib` 字段尚未 drop）。
            unsafe { shutdown() };
        }
    }
}

// SAFETY: `PluginInner` 持有 `Library`（libloading 保证 `Send + Sync`）、只读材料描述与
// `shutdown` 函数指针。动态库在本对象存活期间保持驻留；`Arc<PluginInner>` 跨线程共享时
// 只读取 `materials`（不可变）并按句柄创建互相独立的材料实例。
unsafe impl Send for PluginInner {}
// SAFETY: 同上。
unsafe impl Sync for PluginInner {}

/// `init` 期间宿主上下文（通过 `FeajsHostApi::host_ctx` 以裸指针回传给回调）。
struct HostCtx {
    plugin_name: String,
    materials: BTreeMap<String, MaterialDef>,
    error: Option<FeaError>,
    logs: Vec<String>,
}

/// 把跨 ABI 字符串复制成 Rust `String`；空串 → `Some("")`；`ptr = null` 且 `len > 0` 或
/// 非 UTF-8 → `None`。
///
/// # Safety
/// `s.ptr` 为 null 或指向至少 `s.len` 字节可读内存（ABI 契约：插件返回静态有效数据）。
unsafe fn copy_feajs_str(s: FeajsStr) -> Option<String> {
    if s.len == 0 {
        return Some(String::new());
    }
    if s.ptr.is_null() {
        return None;
    }
    // SAFETY: 由调用方保证 (ptr, len) 合法可读。
    let bytes = unsafe { core::slice::from_raw_parts(s.ptr, s.len) };
    core::str::from_utf8(bytes).ok().map(str::to_owned)
}

/// `host_api.log` 回调：收集日志（最多 256 条；非法 UTF-8 用替换字符宽松解码）。
///
/// # Safety
/// `host_ctx` 必须为 `HostCtx` 裸指针（宿主在 `init` 期间传入）；`msg` 须为合法 ABI 字符串。
unsafe extern "C" fn host_log(host_ctx: *mut c_void, level: u32, msg: FeajsStr) {
    if host_ctx.is_null() {
        return;
    }
    // SAFETY: 宿主保证 host_ctx 指向 init 期间的 HostCtx。
    let ctx = unsafe { &mut *host_ctx.cast::<HostCtx>() };
    let text = if msg.len == 0 {
        String::new()
    } else if msg.ptr.is_null() {
        "<null>".to_string()
    } else {
        // SAFETY: 非空指针 + 长度由插件按 ABI 提供。
        let bytes = unsafe { core::slice::from_raw_parts(msg.ptr, msg.len) };
        String::from_utf8_lossy(bytes).into_owned()
    };
    if ctx.logs.len() < 256 {
        ctx.logs.push(format!("[level {level}] {text}"));
    }
}

/// 校验并登记一个单轴材料 vtable（`register_uniaxial` 回调核心）。
///
/// # Safety
/// `vtable` 为 null 或指向插件静态只读 vtable（ABI 契约）。
unsafe fn register_uniaxial_impl(
    ctx: &mut HostCtx,
    name: FeajsStr,
    vtable: *const FeajsUniaxialVtable,
) -> Result<(), FeaError> {
    // SAFETY: 由调用方保证 name 符合 ABI。
    let name = unsafe { copy_feajs_str(name) }.ok_or_else(|| {
        FeaError::bad_args(format!(
            "plugin {}: register_uniaxial: material name is not valid UTF-8",
            ctx.plugin_name
        ))
    })?;
    if name.trim().is_empty() {
        return Err(FeaError::bad_args(format!(
            "plugin {}: register_uniaxial: material name must not be empty",
            ctx.plugin_name
        )));
    }
    if vtable.is_null() {
        return Err(FeaError::AbiMismatch {
            got: 0,
            want: FEAJS_PLUGIN_ABI_VERSION,
        });
    }
    // 先只读取公共前缀（abi_version/size）校验，通过后才复制完整 vtable（防短表越界）。
    match unsafe { check_header::<FeajsUniaxialVtable>(vtable) } {
        Ok(_) => {}
        Err(AbiHeaderError::VersionMismatch { got }) => {
            return Err(FeaError::AbiMismatch {
                got,
                want: FEAJS_PLUGIN_ABI_VERSION,
            });
        }
        Err(AbiHeaderError::SizeTooSmall { .. } | AbiHeaderError::Null) => {
            return Err(FeaError::AbiMismatch {
                got: 0,
                want: FEAJS_PLUGIN_ABI_VERSION,
            });
        }
    }
    // SAFETY: 前缀校验通过（version==1 且 size >= size_of），按 C ABI 只读复制完整 vtable。
    let vt = unsafe { core::ptr::read_unaligned(vtable) };
    if let Some(field) = missing_vtable_function(&vt) {
        return Err(FeaError::Other(format!(
            "plugin {}: material {name:?}: vtable field {field:?} is null",
            ctx.plugin_name
        )));
    }
    // 注：缺少必需函数指针时返回 `Other`（带缺失字段名便于诊断）；`AbiMismatch{0,1}` 保留给
    // 版本/尺寸/入口等结构性不兼容（见模块文档表格）。

    if ctx.materials.contains_key(&name) {
        return Err(FeaError::bad_args(format!(
            "plugin {}: material {name:?} registered twice",
            ctx.plugin_name
        )));
    }

    // 在登记时读取并校验 type_name()（其返回值须在插件卸载前有效）。
    let type_name_fn = vt.type_name.expect("checked non-null above");
    // SAFETY: 插件 vtable 函数指针有效；无参数、无句柄。
    let raw_type_name = unsafe { type_name_fn() };
    // SAFETY: type_name() 返回的字符串按 ABI 在插件卸载前有效。
    let type_name = unsafe { copy_feajs_str(raw_type_name) }.ok_or_else(|| {
        FeaError::Other(format!(
            "plugin {}: material {name:?}: type_name() returned invalid UTF-8",
            ctx.plugin_name
        ))
    })?;
    if type_name.trim().is_empty() {
        return Err(FeaError::Other(format!(
            "plugin {}: material {name:?}: type_name() returned empty string",
            ctx.plugin_name
        )));
    }

    // 进程内驻留：`UniaxialMaterial::type_name` 要求 `&'static str`；同名只泄漏一次
    //（重复加载/卸载不增长；见 `intern_str` 说明）。
    let leaked_name: &'static str = intern_str(&name);
    let leaked_type_name: &'static str = intern_str(&type_name);
    ctx.materials.insert(
        name,
        MaterialDef {
            vtable: vt,
            name: leaked_name,
            type_name: leaked_type_name,
        },
    );
    Ok(())
}

/// 宿主 `register_uniaxial` 回调：校验 vtable 并登记；失败时记录首个错误并返回 `FEAJS_ERR`。
///
/// # Safety
/// `host_ctx` 必须为 `HostCtx` 裸指针；`name`/`vtable` 须符合 ABI。
unsafe extern "C" fn host_register_uniaxial(
    host_ctx: *mut c_void,
    name: FeajsStr,
    vtable: *const FeajsUniaxialVtable,
    _user: *mut c_void,
) -> i32 {
    if host_ctx.is_null() {
        return feajs_plugin_abi::FEAJS_ERR;
    }
    // SAFETY: 宿主保证 host_ctx 指向 init 期间的 HostCtx，且回调同步调用（不并发）。
    let ctx = unsafe { &mut *host_ctx.cast::<HostCtx>() };
    // SAFETY: 由插件按 ABI 提供的 name/vtable。
    match unsafe { register_uniaxial_impl(ctx, name, vtable) } {
        Ok(()) => FEAJS_OK,
        Err(e) => {
            if ctx.error.is_none() {
                ctx.error = Some(e);
            }
            feajs_plugin_abi::FEAJS_ERR
        }
    }
}

/// 已加载的原生插件（C ABI v1）。
///
/// 持有动态库与材料描述；克隆/共享通过内部 `Arc`（本类型不 `Clone`，但可包 `Arc` 或在
/// 多线程间共享——`LoadedPlugin: Send + Sync` 自动成立）。
pub struct LoadedPlugin {
    inner: Arc<PluginInner>,
}

impl LoadedPlugin {
    /// 从动态库路径加载插件（`cdylib`：`.dll` / `.so` / `.dylib`）。
    ///
    /// 流程与错误语义见模块文档：打开库 → 取 `feajs_plugin_entry` → 校验版本/尺寸 →
    /// 调用 `init` 收集材料（逐项校验 vtable）。失败时不保留库（已加载的库随局部变量释放）。
    pub fn load(path: &Path) -> Result<Self, FeaError> {
        // SAFETY: 加载动态库；本切片不调用库内非 ABI 符号。安全前提：插件遵循 C ABI v1。
        let lib = unsafe { Library::new(path) }
            .map_err(|e| FeaError::Io(format!("plugin load failed: {path:?}: {e}")))?;

        // 1) 入口符号
        // SAFETY: 符号类型由 C ABI v1 约定固定；`EntryFn` 为 `unsafe extern "C" fn()`。
        let entry_fn = unsafe { lib.get::<EntryFn>(FEAJS_PLUGIN_ENTRY_SYMBOL) }.map_err(|_| {
            FeaError::AbiMismatch {
                got: 0,
                want: FEAJS_PLUGIN_ABI_VERSION,
            }
        })?;
        // SAFETY: 调用插件入口；ABI 约定返回指向静态只读 FeajsPluginV1 的指针（可为 null 表示失败）。
        let entry_ptr = unsafe { entry_fn() };
        if entry_ptr.is_null() {
            return Err(FeaError::AbiMismatch {
                got: 0,
                want: FEAJS_PLUGIN_ABI_VERSION,
            });
        }
        // 1) 先只读取公共前缀（abi_version/size）校验，通过后才复制完整描述表（防短表越界）。
        match unsafe { check_header::<FeajsPluginV1>(entry_ptr) } {
            Ok(_) => {}
            Err(AbiHeaderError::VersionMismatch { got }) => {
                return Err(FeaError::AbiMismatch {
                    got,
                    want: FEAJS_PLUGIN_ABI_VERSION,
                });
            }
            Err(AbiHeaderError::SizeTooSmall { .. } | AbiHeaderError::Null) => {
                return Err(FeaError::AbiMismatch {
                    got: 0,
                    want: FEAJS_PLUGIN_ABI_VERSION,
                });
            }
        }
        // SAFETY: 指针非空、前缀校验通过（version==1 且 size >= size_of），按 C ABI 只读复制。
        let entry: FeajsPluginV1 = unsafe { core::ptr::read_unaligned(entry_ptr) };

        // 2) 必需字段校验
        let Some(init) = entry.init else {
            return Err(FeaError::AbiMismatch {
                got: 0,
                want: FEAJS_PLUGIN_ABI_VERSION,
            });
        };
        // SAFETY: entry.name 由插件返回；按 ABI 在插件卸载前有效。
        let plugin_name = unsafe { copy_feajs_str(entry.name) }.ok_or(FeaError::AbiMismatch {
            got: 0,
            want: FEAJS_PLUGIN_ABI_VERSION,
        })?;
        if plugin_name.trim().is_empty() {
            return Err(FeaError::AbiMismatch {
                got: 0,
                want: FEAJS_PLUGIN_ABI_VERSION,
            });
        }
        let shutdown = entry.shutdown;

        // 3) init + 回调收集材料
        let mut ctx = HostCtx {
            plugin_name: plugin_name.clone(),
            materials: BTreeMap::new(),
            error: None,
            logs: Vec::new(),
        };
        let host = FeajsHostApi {
            abi_version: FEAJS_PLUGIN_ABI_VERSION,
            size: core::mem::size_of::<FeajsHostApi>(),
            host_ctx: (&mut ctx as *mut HostCtx).cast::<c_void>(),
            register_uniaxial: Some(host_register_uniaxial),
            log: Some(host_log),
        };
        // SAFETY: host 在本次调用期间有效；插件只在 init 内使用它。
        let rc = unsafe { init(&host as *const FeajsHostApi) };
        // init 已进入：任何失败路径都先调用 shutdown（若提供）再返回错误，避免插件在 init 中
        // 部分初始化后漏清理（`FeajsPluginV1::shutdown` 契约：卸载/失败清理）。
        let with_shutdown = |err: FeaError| -> FeaError {
            if let Some(shutdown) = shutdown {
                // SAFETY: 插件静态 `shutdown` 函数指针；此时无材料句柄/工厂存活，库仍驻留。
                unsafe { shutdown() };
            }
            err
        };
        if let Some(e) = ctx.error.take() {
            return Err(with_shutdown(e));
        }
        if rc != FEAJS_OK {
            return Err(with_shutdown(FeaError::Other(format!(
                "plugin {plugin_name:?} init failed with status {rc}"
            ))));
        }

        let HostCtx {
            materials, logs, ..
        } = ctx;
        Ok(Self {
            inner: Arc::new(PluginInner {
                _lib: lib,
                name: plugin_name,
                materials,
                logs,
                shutdown,
            }),
        })
    }

    /// 插件名（`FeajsPluginV1::name`）。
    pub fn plugin_name(&self) -> &str {
        &self.inner.name
    }

    /// 已登记的单轴材料名（字典序）。
    pub fn material_names(&self) -> Vec<String> {
        self.inner.materials.keys().cloned().collect()
    }

    /// 插件在 `init` 期间通过 `host_api.log` 输出的日志（最多 256 条）。
    pub fn logs(&self) -> &[String] {
        &self.inner.logs
    }

    /// 按名称创建零状态单轴材料（M6-02 无参数，使用插件默认常量）。
    ///
    /// 未知名称 → `BadArgs`（消息含 `unknown material` 与已注册名单；与 `Registry` 一致）。
    /// 插件 `create()` 返回空句柄 → `Other`。
    pub fn create_uniaxial(&self, name: &str) -> Result<Box<dyn UniaxialMaterial>, FeaError> {
        let Some(def) = self.inner.materials.get(name) else {
            return Err(FeaError::bad_args(format!(
                "plugin {}: unknown material {name:?} (registered: {})",
                self.inner.name,
                format_names(&self.material_names())
            )));
        };
        PluginUniaxialMaterial::from_def(Arc::clone(&self.inner), *def)
    }

    /// 把插件全部单轴材料登记进 `Registry`（工厂闭包捕获 `Arc<PluginInner>`，保证生命周期）。
    ///
    /// - 插件材料为无参数材料（M6-02）：工厂收到非空 `Params` → `BadArgs`；
    /// - 与 `Registry` 已有名称冲突/空名 → `BadArgs`（`Registry::register_uniaxial` 语义）；
    /// - 任何一项登记失败即返回错误（此前已登记的材料保留在 `Registry` 中）。
    pub fn install(&self, registry: &mut Registry) -> Result<(), FeaError> {
        for (name, def) in &self.inner.materials {
            let inner = Arc::clone(&self.inner);
            let def = *def;
            let factory: UniaxialFactory = Arc::new(
                move |params: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                    if !params.is_empty() {
                        let keys: Vec<&str> = params.keys().map(String::as_str).collect();
                        return Err(FeaError::bad_args(format!(
                            "plugin {}: material {:?}: C ABI v1 plugin materials take no parameters (got {{{}}})",
                            inner.name,
                            def.name,
                            keys.join(", ")
                        )));
                    }
                    PluginUniaxialMaterial::from_def(Arc::clone(&inner), def)
                },
            );
            registry.register_uniaxial(name, factory)?;
        }
        Ok(())
    }
}

fn format_names(names: &[String]) -> String {
    if names.is_empty() {
        "(none)".to_string()
    } else {
        names.join(", ")
    }
}

/// 插件单轴材料句柄的宿主包装（实现 `feajs_core::UniaxialMaterial`）。
///
/// 持有 `Arc<PluginInner>`（库生命周期）+ 插件句柄；`Drop` 调 vtable `destroy`。
struct PluginUniaxialMaterial {
    inner: Arc<PluginInner>,
    handle: *mut c_void,
    /// 注册名（用于错误消息）
    name: &'static str,
    /// 材料类型名（`vtable.type_name()` 缓存）
    type_name: &'static str,
    vtable: FeajsUniaxialVtable,
}

// SAFETY: `UniaxialMaterial: Send` 要求。安全理由：
// - `handle` 由插件 `create`/`clone` 返回，本包装独占其所有权（`Drop` 调 `destroy`，`clone_box`
//   创建新句柄），未实现 `Sync`，不会并发访问同一句柄；
// - vtable 指向已加载插件内静态只读函数表，`inner: Arc<PluginInner>` 保证材料存活期间库不卸载；
// - 插件 SDK 契约要求材料类型 `Clone + Send + 'static` 且不同句柄可并发、按句柄调用无共享可变
//   状态（宏生成的包装只解引用各自句柄）。
unsafe impl Send for PluginUniaxialMaterial {}

impl PluginUniaxialMaterial {
    fn from_def(
        inner: Arc<PluginInner>,
        def: MaterialDef,
    ) -> Result<Box<dyn UniaxialMaterial>, FeaError> {
        let Some(create) = def.vtable.create else {
            return Err(FeaError::Other(format!(
                "plugin {}: material {:?}: vtable field \"create\" is null",
                inner.name, def.name
            )));
        };
        // SAFETY: vtable 函数指针已校验非空且属于已加载插件；`create()` 无参数、返回新句柄或 null。
        let handle = unsafe { create() };
        if handle.is_null() {
            return Err(FeaError::Other(format!(
                "plugin {}: material {:?}: create() returned null handle",
                inner.name, def.name
            )));
        }
        Ok(Box::new(PluginUniaxialMaterial {
            inner,
            handle,
            name: def.name,
            type_name: def.type_name,
            vtable: def.vtable,
        }))
    }

    fn status(&self, method: &str, rc: i32) -> Result<(), FeaError> {
        if rc == FEAJS_OK {
            Ok(())
        } else {
            Err(FeaError::Other(format!(
                "plugin {}: material {}: {method} failed (status {rc})",
                self.inner.name, self.name
            )))
        }
    }

    fn missing(&self, field: &str) -> FeaError {
        FeaError::Other(format!(
            "plugin {}: material {}: vtable field {field:?} is null",
            self.inner.name, self.name
        ))
    }
}

impl UniaxialMaterial for PluginUniaxialMaterial {
    fn type_name(&self) -> &'static str {
        self.type_name
    }

    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() || !rate.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "plugin {} material {}: set_trial_strain(strain={strain}, rate={rate})",
                self.inner.name, self.name
            )));
        }
        let Some(f) = self.vtable.set_trial_strain else {
            return Err(self.missing("set_trial_strain"));
        };
        // SAFETY: handle 有效且独占；vtable 函数指针来自已加载插件。
        let rc = unsafe { f(self.handle, strain, rate) };
        self.status("set_trial_strain", rc)
    }

    fn strain(&self) -> f64 {
        match self.vtable.strain {
            // SAFETY: handle 有效（只读调用）。
            Some(f) => unsafe { f(self.handle) },
            None => f64::NAN,
        }
    }

    fn stress(&self) -> f64 {
        match self.vtable.stress {
            // SAFETY: handle 有效（只读调用）。
            Some(f) => unsafe { f(self.handle) },
            None => f64::NAN,
        }
    }

    fn tangent(&self) -> f64 {
        match self.vtable.tangent {
            // SAFETY: handle 有效（只读调用）。
            Some(f) => unsafe { f(self.handle) },
            None => f64::NAN,
        }
    }

    fn initial_tangent(&self) -> f64 {
        match self.vtable.initial_tangent {
            // SAFETY: handle 有效（只读调用）。
            Some(f) => unsafe { f(self.handle) },
            None => f64::NAN,
        }
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        let Some(f) = self.vtable.commit_state else {
            return Err(self.missing("commit_state"));
        };
        // SAFETY: handle 有效且独占。
        let rc = unsafe { f(self.handle) };
        self.status("commit_state", rc)
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        let Some(f) = self.vtable.revert_to_last_commit else {
            return Err(self.missing("revert_to_last_commit"));
        };
        // SAFETY: handle 有效且独占。
        let rc = unsafe { f(self.handle) };
        self.status("revert_to_last_commit", rc)
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        let Some(f) = self.vtable.revert_to_start else {
            return Err(self.missing("revert_to_start"));
        };
        // SAFETY: handle 有效且独占。
        let rc = unsafe { f(self.handle) };
        self.status("revert_to_start", rc)
    }

    /// 克隆插件句柄（`vtable.clone`）。
    ///
    /// `UniaxialMaterial::clone_box` 无 `Result`：加载时已校验 `clone` 非空、SDK 宏生成的
    /// `clone` 永远成功；若插件违约返回空指针（或缺失 `clone`），此处 `panic!`（ABI 违约）。
    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        let Some(f) = self.vtable.clone else {
            panic!(
                "plugin {}: material {}: vtable field \"clone\" is null (ABI violation)",
                self.inner.name, self.name
            );
        };
        // SAFETY: handle 有效（只读克隆）；返回新句柄或 null。
        let handle = unsafe { f(self.handle) };
        if handle.is_null() {
            panic!(
                "plugin {}: material {}: clone() returned null handle (ABI violation)",
                self.inner.name, self.name
            );
        }
        Box::new(PluginUniaxialMaterial {
            inner: Arc::clone(&self.inner),
            handle,
            name: self.name,
            type_name: self.type_name,
            vtable: self.vtable,
        })
    }
}

impl Drop for PluginUniaxialMaterial {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            if let Some(destroy) = self.vtable.destroy {
                // SAFETY: handle 由本包装独占（create/clone 返回），只销毁一次；
                // `inner` 字段在 Drop::drop 之后才释放 → 库仍在内存中。
                unsafe { destroy(self.handle) };
            }
            self.handle = core::ptr::null_mut();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::ffi::c_void;

    unsafe extern "C" fn dummy_type_name() -> FeajsStr {
        FeajsStr::empty()
    }
    unsafe extern "C" fn dummy_create() -> *mut c_void {
        core::ptr::null_mut()
    }
    unsafe extern "C" fn dummy_destroy(_: *mut c_void) {}
    unsafe extern "C" fn dummy_clone(_: *const c_void) -> *mut c_void {
        core::ptr::null_mut()
    }
    unsafe extern "C" fn dummy_set(_: *mut c_void, _: f64, _: f64) -> i32 {
        FEAJS_OK
    }
    unsafe extern "C" fn dummy_get(_: *const c_void) -> f64 {
        0.0
    }
    unsafe extern "C" fn dummy_status(_: *mut c_void) -> i32 {
        FEAJS_OK
    }

    #[test]
    fn missing_vtable_function_detects_each_required_field() {
        let full = FeajsUniaxialVtable {
            abi_version: FEAJS_PLUGIN_ABI_VERSION,
            size: core::mem::size_of::<FeajsUniaxialVtable>(),
            type_name: Some(dummy_type_name),
            create: Some(dummy_create),
            destroy: Some(dummy_destroy),
            clone: Some(dummy_clone),
            set_trial_strain: Some(dummy_set),
            strain: Some(dummy_get),
            stress: Some(dummy_get),
            tangent: Some(dummy_get),
            initial_tangent: Some(dummy_get),
            commit_state: Some(dummy_status),
            revert_to_last_commit: Some(dummy_status),
            revert_to_start: Some(dummy_status),
        };
        assert_eq!(missing_vtable_function(&full), None);
        let mut vt = full;
        vt.stress = None;
        assert_eq!(missing_vtable_function(&vt), Some("stress"));
        let mut vt = full;
        vt.clone = None;
        assert_eq!(missing_vtable_function(&vt), Some("clone"));
        let mut vt = full;
        vt.revert_to_start = None;
        assert_eq!(missing_vtable_function(&vt), Some("revert_to_start"));
    }

    #[test]
    fn format_names_handles_empty_and_multiple() {
        assert_eq!(format_names(&[]), "(none)");
        assert_eq!(format_names(&["A".into(), "B".into()]), "A, B");
    }

    #[test]
    fn intern_str_dedupes_same_text_across_calls_and_threads() {
        let a = intern_str("FeajsInternTest::Material");
        let b = intern_str("FeajsInternTest::Material");
        assert!(core::ptr::eq(a, b), "same text must return same pointer");
        let c = std::thread::spawn(|| intern_str("FeajsInternTest::Material"))
            .join()
            .unwrap();
        assert!(
            core::ptr::eq(a, c),
            "intern must be thread-safe and deduped"
        );
        let other = intern_str("FeajsInternTest::Other");
        assert_ne!(a, other);
    }

    #[test]
    fn short_vtable_is_rejected_before_full_read() {
        // 只有公共前缀 16 B 的“短表”：声明 size = 8（小于完整 vtable 尺寸）→ 必须在复制
        // 完整 vtable 前返回 AbiMismatch{0,1}。
        #[repr(C)]
        struct ShortVtable {
            abi_version: u32,
            size: usize,
        }
        static SHORT: ShortVtable = ShortVtable {
            abi_version: FEAJS_PLUGIN_ABI_VERSION,
            size: 8,
        };
        let mut ctx = HostCtx {
            plugin_name: "short-test".to_string(),
            materials: BTreeMap::new(),
            error: None,
            logs: Vec::new(),
        };
        // SAFETY: SHORT 至少 16 B 可读；register_uniaxial_impl 先读前缀并拒绝，不读越界。
        let err = unsafe {
            register_uniaxial_impl(
                &mut ctx,
                FeajsStr::from_str("Short"),
                (&raw const SHORT).cast::<FeajsUniaxialVtable>(),
            )
        }
        .unwrap_err();
        assert!(
            matches!(err, FeaError::AbiMismatch { got: 0, want: 1 }),
            "unexpected: {err:?}"
        );
        assert!(ctx.materials.is_empty());
    }
}
