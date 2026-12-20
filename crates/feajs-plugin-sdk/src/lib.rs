// SPDX-License-Identifier: MIT OR Apache-2.0
//! fea.js 插件 SDK（M6-02）：插件作者用的 Rust 侧单轴材料 trait 与 `#[feajs_plugin]` 宏。
//!
//! 本 crate 不依赖 `feajs-core`（插件只需 `feajs-plugin-sdk` + `feajs-plugin-abi` 两个轻量 crate）。
//!
//! # 用法
//!
//! ```ignore
//! use feajs_plugin_sdk::{feajs_plugin, PluginUniaxial};
//!
//! #[feajs_plugin(name = "MyDamper", plugin = "my-damper")]
//! #[derive(Clone)]
//! pub struct MyDamper { /* 状态字段 */ }
//!
//! impl PluginUniaxial for MyDamper {
//!     fn new_default() -> Self { /* 零状态 */ }
//!     fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), String> { unimplemented!() }
//!     fn strain(&self) -> f64 { unimplemented!() }
//!     fn stress(&self) -> f64 { unimplemented!() }
//!     fn tangent(&self) -> f64 { unimplemented!() }
//!     fn initial_tangent(&self) -> f64 { unimplemented!() }
//!     fn commit_state(&mut self) -> Result<(), String> { Ok(()) }
//!     fn revert_to_last_commit(&mut self) -> Result<(), String> { Ok(()) }
//!     fn revert_to_start(&mut self) -> Result<(), String> { Ok(()) }
//! }
//! ```
//!
//! 宏生成的导出（native：`feajs_plugin_entry` + 静态 vtable；wasm32：`feajs_abi_version` /
//! `feajs_material_name_ptr` / `feajs_material_name_len` / `feajs_create` / `feajs_call` /
//! `feajs_clone` / `feajs_destroy`）见 `crates/feajs-plugin-abi/include/feajs_plugin.h` 与
//! `docs/specs/M6-02-plugin-abi-dylib-sdk.md`。

#![forbid(unsafe_code)]

pub use feajs_plugin_sdk_macros::feajs_plugin;

/// 插件单轴材料 trait（与 `feajs_core::UniaxialMaterial` 语义一致，但不依赖 core）。
///
/// 约束 `Clone + Send + 'static`：
/// - `Clone`：`clone_box` 对应 `Clone::clone`（复制全部状态；trial + 已提交状态）；
/// - `Send`：句柄可在不同线程间移动（同一句柄不得并发访问，见 ABI 线程安全契约）；
/// - `'static`：材料不借用外部数据。
///
/// 错误用 `String` 描述：宏封装层把 `Err(_)` 映射为非 0 状态码，宿主再映射为 `FeaError::Other`。
/// `new_default()` 返回零状态（相当于初始时刻，trial == lastCommit == start）。
pub trait PluginUniaxial: Clone + Send + 'static {
    /// 创建零状态实例（初始应变/应力为 0，已提交状态与起始状态一致）。
    fn new_default() -> Self;

    /// 设 trial 应变 `strain` 与应变率 `rate`（M6-02 材料可忽略 `rate`）。
    /// 非有限输入应返回 `Err`（宿主在调用前也会检查有限性）。
    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), String>;

    /// 当前 trial 应变。
    fn strain(&self) -> f64;

    /// 当前 trial 应力。
    fn stress(&self) -> f64;

    /// 当前切线模量 `∂σ/∂ε`。
    fn tangent(&self) -> f64;

    /// 初始切线模量（零状态下的切线；可为常量）。
    fn initial_tangent(&self) -> f64;

    /// 提交 trial 状态到 lastCommit。
    fn commit_state(&mut self) -> Result<(), String>;

    /// 回滚 trial 状态到 lastCommit。
    fn revert_to_last_commit(&mut self) -> Result<(), String>;

    /// 回滚到初始（零）状态（trial、lastCommit、start 全部复位）。
    fn revert_to_start(&mut self) -> Result<(), String>;
}
