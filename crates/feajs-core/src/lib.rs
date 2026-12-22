// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-core — fea.js 的核心类型：tag、错误、向量/矩阵、Node/Domain、trait、日志。
//!
//! M1：`Node` · `Domain` · `UniaxialMaterial` / `Element` trait · `ElemCtx`。

#![forbid(unsafe_code)]

pub mod domain;
pub mod error;
mod hash;
pub mod log;
pub mod matrix;
pub mod node;
pub mod registry;
pub mod state;
pub mod timeseries;
pub mod traits;
pub mod value;

pub use domain::{
    diaphragm_slave_dofs, rigid_link_slave_dofs, ConstraintMethod, Diaphragm, Domain, EqualDof,
    NodeMap, RigidLink, RigidLinkKind,
};
pub use error::FeaError;
pub use hash::{FxBuildHasher, FxHashMap, FxHasher};
pub use log::{LogSink, MemoryLog, NullLog};
pub use matrix::{Matrix, Vector};
pub use node::Node;
pub use registry::{params_from_pairs, NDFactory, Params, Registry, UniaxialFactory};
pub use state::StateValue;
pub use timeseries::{Constant, Linear, Path, TimeSeries, Trig};
pub use traits::{ElemCtx, Element, NDMaterial, Section2D, StressForm, UniaxialMaterial};
pub use value::Response;

/// 对象 tag（i32；与结构工程常见的整数编号一致）。
pub type Tag = i32;

/// 自由度编号（0-based）。
pub type Dof = usize;
