// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-elements — 内置单元（M1：`Truss`；M2：`ElasticBeamColumn2D` · `ZeroLengthSection` ·
//! `DispBeamColumn2D` + 梁积分规则 `IntegrationRule`；M4：2D/3D 连续体 `FourNodeQuad` · `Tri31` ·
//! `SSPquad` · `Brick` · `SSPbrick`）。

#![forbid(unsafe_code)]

pub mod beam2d;
pub mod beam3d;
pub mod brick;
pub mod corot_beam2d;
pub mod disp_beam2d;
pub mod force_beam2d;
pub mod four_node_quad;
mod hex8;
pub mod integration;
mod mass2d;
pub mod ssp_brick;
pub mod ssp_quad;
mod state_util;
pub mod tri31;
pub mod truss;
pub mod two_node_link;
pub mod zero_length_section;

pub mod shell_mitc4;
pub mod shell_section;

pub use beam2d::ElasticBeamColumn2D;
pub use beam3d::{ElasticBeamColumn3D, Linear3D};
pub use brick::{check_brick_geometry, check_ssp_brick_geometry, Brick};
pub use corot_beam2d::CorotationalBeam2D;
pub use disp_beam2d::DispBeamColumn2D;
pub use force_beam2d::ForceBeamColumn2D;
pub use four_node_quad::{check_quad_geometry, FourNodeQuad};
pub use integration::IntegrationRule;
pub use shell_mitc4::{check_shell_geometry, ShellMitc4};
pub use shell_section::ElasticMembranePlateSection;
pub use ssp_brick::SspBrick;
pub use ssp_quad::SspQuad;
pub use tri31::{check_tri_geometry, Tri31};
pub use truss::Truss;
pub use two_node_link::TwoNodeLink;
pub use zero_length_section::ZeroLengthSection;
