// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-elements — 内置单元（M1：`Truss`；M2：`ElasticBeamColumn2D` · `ZeroLengthSection`）。

#![forbid(unsafe_code)]

pub mod beam2d;
pub mod truss;
pub mod zero_length_section;

pub use beam2d::ElasticBeamColumn2D;
pub use truss::Truss;
pub use zero_length_section::ZeroLengthSection;
