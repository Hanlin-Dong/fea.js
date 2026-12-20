// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-numerics — 数值层：faer 适配（solve）+ SOE 族 + LinearSolver。
//!
//! 依赖规则：纯 Rust、f64、可编 `wasm32-unknown-unknown`；不开 rayon。

#![forbid(unsafe_code)]

mod banded;
pub mod solvers;

pub use solvers::{solve, solve_banded_general_into, SolverKind};

/// 内嵌的 faer（内部使用；对外不承诺这个 re-export）。
pub use faer as raw;
