// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-analysis — 分析编排（M1：线性静力 Static + LoadControl + Linear）。

#![forbid(unsafe_code)]

pub mod static_analysis;

pub use static_analysis::{
    assemble_tangent, run_newton_step, run_static_step, Algorithm, RunStats,
};
