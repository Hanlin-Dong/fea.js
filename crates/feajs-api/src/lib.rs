// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-api — 引擎门面 `Session`（typed 方法）；`feajs-wasm` 与未来的 CLI 共用。

#![forbid(unsafe_code)]

pub mod model_io;
pub mod session;

pub use model_io::{
    element_from_state, nd_from_state, section_from_state, uniaxial_from_state, ELEMENT_TYPE_NAMES,
    MODEL_JSON_VERSION, ND_TYPE_NAMES, SECTION_TYPE_NAMES, SERIES_TYPE_NAMES, UNIAXIAL_TYPE_NAMES,
};
pub use session::{
    coo_to_bytes, EleLoad, ElementField, Envelope, ImposedMotion, NodalLoad, NodeResponse,
    PlainPattern, Recorder, RecorderSpec, Session, SystemMatrix, UniformExcitation,
    MAX_RECORDER_EVERY,
};

// 静力算法 / 积分器（M2-02 / M2-03）；动力时程（M3-01）；反应谱（M7-06）
pub use feajs_analysis::{
    cqc_correlation, interpolate_spectrum, solve_modal_damping, solve_response_spectrum,
    validate_spectrum, Algorithm, DampingK, EigenResult, ExplicitDifference, GeneralizedAlpha,
    GeneralizedAlphaOptions, Hht, Integrator, ModalDamping, Newmark, Rayleigh,
    ResponseSpectrumCombined, ResponseSpectrumMode, ResponseSpectrumOptions,
    ResponseSpectrumResult, RunStats, SpectrumCombine, TransientIntegrator, Trbdf2, Trbdf2State,
};

// 时间序列（M1 静力用）与约束类型（M7-09 / M7-15）
pub use feajs_core::{
    Constant, ConstraintMethod, Linear, Path, RigidLinkKind, StateValue, TimeSeries, Trig,
};

// 梁积分规则（M2-04）与 2D/3D 连续体单元（M4）与壳（M4-03）
pub use feajs_core::{NDMaterial, Params, Registry, StressForm};
pub use feajs_elements::{
    Brick, CorotationalBeam2D, ElasticMembranePlateSection, FourNodeQuad, IntegrationRule,
    Linear3D, ShellMitc4, SspBrick, SspQuad, Tri31, TwoNodeLink,
};
