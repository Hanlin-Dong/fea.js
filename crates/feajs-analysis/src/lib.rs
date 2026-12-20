// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-analysis — 分析编排（M1 线性静力 · M2 Newton/位移控制 · M3-01 Newmark 时程）。

#![forbid(unsafe_code)]

mod diaphragm;
pub mod static_analysis;
pub mod transient;

pub use static_analysis::{
    assemble_mass_matrix, assemble_tangent, run_disp_ctrl_step, run_newton_step, run_static_step,
    Algorithm, Integrator, RunStats,
};
pub use transient::{
    run_transient_step, DampingK, Hht, Newmark, Rayleigh, TransientContext, TransientIntegrator,
    Trbdf2, Trbdf2State,
};
