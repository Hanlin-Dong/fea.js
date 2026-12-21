// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-materials — 内置材料与截面（M1：`Elastic`；M2：`Steel01` · `Concrete01` · `Concrete02` ·
//! `FiberSection2D` · `ElasticPP` · `Steel02`；M7-03：`BoucWen` · `Concrete04`）。

#![forbid(unsafe_code)]

pub mod boucwen;
pub mod concrete01;
pub mod concrete02;
pub mod concrete04;
pub mod elastic_isotropic;
pub mod elastic_pp;
pub mod fiber_section;
pub mod registry;
pub mod steel01;
pub mod steel02;
pub mod uniaxial;

pub use boucwen::BoucWen;
pub use concrete01::Concrete01;
pub use concrete02::Concrete02;
pub use concrete04::Concrete04;
pub use elastic_isotropic::ElasticIsotropic;
pub use elastic_pp::ElasticPP;
pub use fiber_section::{
    circ_patch_fibers, rect_patch_fibers, straight_layer_fibers, FiberInput, FiberSection2D,
};
pub use registry::builtin_registry;
pub use steel01::Steel01;
pub use steel02::Steel02;
pub use uniaxial::Elastic;
