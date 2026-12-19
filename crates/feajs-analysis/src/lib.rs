// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-analysis — 分析编排（M1 线性静力 · M2 Newton/Steel01 · M2-03 位移控制）。

#![forbid(unsafe_code)]

pub mod static_analysis;

pub use static_analysis::{
    assemble_tangent, run_disp_ctrl_step, run_newton_step, run_static_step, Algorithm, Integrator,
    RunStats,
};
