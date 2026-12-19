// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-materials — 内置材料（M1：只有单轴 `Elastic`）。

#![forbid(unsafe_code)]

pub mod uniaxial;

pub use uniaxial::Elastic;
