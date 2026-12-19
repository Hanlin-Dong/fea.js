// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-api — 引擎门面 `Session`（typed 方法）；`feajs-wasm` 与未来的 CLI 共用。

#![forbid(unsafe_code)]

pub mod session;

pub use session::{NodalLoad, PlainPattern, Session, SystemMatrix};

// 静力算法（M2-02）
pub use feajs_analysis::Algorithm;

// 时间序列（M1 静力用）
pub use feajs_core::{Constant, Linear, TimeSeries};
