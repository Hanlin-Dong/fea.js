// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-materials — 内置材料（M1：`Elastic`；M2：`Steel01`）。

#![forbid(unsafe_code)]

pub mod steel01;
pub mod uniaxial;

pub use steel01::Steel01;
pub use uniaxial::Elastic;
