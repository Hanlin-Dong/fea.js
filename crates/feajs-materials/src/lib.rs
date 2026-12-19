// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-materials — 内置材料与截面（M1：`Elastic`；M2：`Steel01` · `Concrete01` · `FiberSection2D`）。

#![forbid(unsafe_code)]

pub mod concrete01;
pub mod fiber_section;
pub mod steel01;
pub mod uniaxial;

pub use concrete01::Concrete01;
pub use fiber_section::{
    circ_patch_fibers, rect_patch_fibers, straight_layer_fibers, FiberInput, FiberSection2D,
};
pub use steel01::Steel01;
pub use uniaxial::Elastic;
