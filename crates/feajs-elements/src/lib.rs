// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-elements — 内置单元（M1：`Truss`；M2：`ElasticBeamColumn2D` · `ZeroLengthSection` ·
//! `DispBeamColumn2D` + 梁积分规则 `IntegrationRule`）。

#![forbid(unsafe_code)]

pub mod beam2d;
pub mod beam3d;
pub mod disp_beam2d;
pub mod force_beam2d;
pub mod integration;
mod mass2d;
pub mod truss;
pub mod zero_length_section;

pub use beam2d::ElasticBeamColumn2D;
pub use beam3d::{ElasticBeamColumn3D, Linear3D};
pub use disp_beam2d::DispBeamColumn2D;
pub use force_beam2d::ForceBeamColumn2D;
pub use integration::IntegrationRule;
pub use truss::Truss;
pub use zero_length_section::ZeroLengthSection;
