// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-wasm — JS 类 API 的 wasm-bindgen 导出。
//!
//! M1：`Model` · `Node` · `Elastic` · `Truss` · `PlainPattern` · `Analysis` · `ElementRef` ·
//! `LinearSeries` / `ConstantSeries` · `LoadControl` / `Linear`（算法）。

#![forbid(unsafe_code)]

pub mod classes;
mod convert;
pub mod js_element;
pub mod js_material;

pub use classes::{
    Analysis, BoucWen, Brick, Concrete01, Concrete02, Concrete04, ConstantSeries,
    CorotationalBeam2D, DisplacementControl, Elastic, ElasticBeamColumn2D, ElasticBeamColumn3D,
    ElasticIsotropic, ElasticMembranePlateSection, ElasticPP, ElementRef, EnvelopeRecorder,
    ExplicitDifference, FourNodeQuad, GeneralizedAlpha, Legendre, Linear, Linear2D, Linear3D,
    LinearSeries, LoadControl, Lobatto, Model, ModifiedNewton, Newmark, NewtonRaphson, Node,
    PDelta2D, Path, PlainPattern, Recorder, SSPbrick, SSPquad, ShellMITC4, Steel01, Steel02, Tri31,
    Trig, Truss, HHT, TRBDF2,
};
pub use js_element::{has_plugin_element_js, register_plugin_element};
pub use js_material::{has_uniaxial_material_js, register_uniaxial_material};
use wasm_bindgen::prelude::*;

/// fea.js 的版本号（来自 Cargo.toml）。
#[wasm_bindgen]
pub fn version() -> String {
    env!("CARGO_PKG_VERSION").to_string()
}

#[cfg(test)]
mod tests {
    #[test]
    fn version_is_not_empty() {
        assert!(!super::version().is_empty());
    }
}
