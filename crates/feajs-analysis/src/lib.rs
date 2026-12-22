// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-analysis — 分析编排（M1 线性静力 · M2 Newton/位移控制 · M3-01 Newmark 时程 · M7 弧长/自适应步/特征值/反应谱）。

#![forbid(unsafe_code)]

mod algorithms;
mod diaphragm;
pub mod eigen;
pub mod modal_damping;
mod penalty;
pub mod response_spectrum;
pub mod static_analysis;
pub mod transient;

pub use eigen::{solve_eigen, EigenResult};
pub use modal_damping::{solve_modal_damping, ModalDamping};
pub use response_spectrum::{
    cqc_correlation, interpolate_spectrum, solve_response_spectrum, validate_spectrum,
    ResponseSpectrumCombined, ResponseSpectrumMode, ResponseSpectrumOptions,
    ResponseSpectrumResult, SpectrumCombine,
};
pub use static_analysis::{
    assemble_mass_matrix, assemble_tangent, run_arc_length_step, run_disp_ctrl_step,
    run_min_unbal_step, run_newton_step, run_newton_step_prescribed, run_static_step,
    run_static_step_prescribed, validate_arc_length_algorithm, validate_nonlinear_algorithm,
    Algorithm, Integrator, RunStats,
};
pub use transient::{
    run_transient_step, DampingK, ExplicitDifference, GeneralizedAlpha, GeneralizedAlphaOptions,
    Hht, Newmark, Rayleigh, TransientContext, TransientIntegrator, Trbdf2, Trbdf2State,
};
