// SPDX-License-Identifier: MIT OR Apache-2.0
//! 核心 trait：`UniaxialMaterial`、`Element` + 元素求解上下文 `ElemCtx`。
//!
//! 约定见 `docs/02-feajs-开发计划.md` §3.4：
//! - 填缓冲（`out: &mut Matrix/Vector`）而不是返回引用；
//! - `clone_box` 对应 OpenSees 的 `getCopy`；
//! - 单元只存 `Tag`，不持有节点/材料引用；上下文由 `Domain` 拆字段借出。

use std::collections::HashMap;

use crate::{FeaError, Matrix, Node, Tag, Vector};

/// 元素求解上下文（可变：材料 trial 状态会变；节点位移可读可写）。
pub struct ElemCtx<'a> {
    pub nodes: &'a mut HashMap<Tag, Node>,
    pub ndm: usize,
    pub ndf: usize,
}

/// 单轴材料（Elastic / Steel01 / Concrete01 / …）。
pub trait UniaxialMaterial: Send {
    fn type_name(&self) -> &'static str;
    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError>;
    fn strain(&self) -> f64;
    fn stress(&self) -> f64;
    fn tangent(&self) -> f64;
    fn initial_tangent(&self) -> f64;
    fn commit_state(&mut self) -> Result<(), FeaError>;
    fn revert_to_last_commit(&mut self) -> Result<(), FeaError>;
    fn revert_to_start(&mut self) -> Result<(), FeaError>;
    fn clone_box(&self) -> Box<dyn UniaxialMaterial>;
}

/// 单元（Truss / ElasticBeamColumn / …）。
pub trait Element: Send {
    fn type_name(&self) -> &'static str;
    fn tag(&self) -> Tag;
    fn node_tags(&self) -> Vec<Tag>;
    /// 单元自由度数（= node_tags().len() · ndf）。
    fn num_dof(&self) -> usize;
    /// 由节点 trial 位移更新单元内部状态（含材料的 trial 应变）。
    fn update(&mut self, ctx: &mut ElemCtx) -> Result<(), FeaError>;
    /// 切线刚度矩阵（全局坐标，`num_dof × num_dof`，行主序，写进 `out`）。
    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError>;
    /// 抗力向量（长度 `num_dof`）：`K_e·d` 的等价节点力（见 spec 式 (4)）。
    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError>;
    fn commit_state(&mut self) -> Result<(), FeaError>;
    fn revert_to_last_commit(&mut self) -> Result<(), FeaError>;
    fn revert_to_start(&mut self) -> Result<(), FeaError>;
    /// 杆轴力（受拉为正）—— 一维/梁单元有；其他类型返回 None。
    fn axial_force(&self) -> Option<f64> {
        None
    }
    /// 基本系统力（M2-01：2D 梁 = `[N, M_i, M_j]`）；无基本系统的单元返回 None。
    fn basic_force(&self) -> Option<Vec<f64>> {
        None
    }
    /// 基本系统变形（M2-01：2D 梁 = `[δ, θ_i', θ_j']`）；无基本系统的单元返回 None。
    fn basic_deformation(&self) -> Option<Vec<f64>> {
        None
    }
    /// 截面力（M2-04 纤维梁：各积分点 `[N, M]` 展平为 `[N0, M0, N1, M1, …]`）；无截面的单元返回 None。
    fn section_force(&self) -> Option<Vec<f64>> {
        None
    }
    /// 截面变形（M2-04 纤维梁：各积分点 `[ε0, κ]` 展平）；无截面的单元返回 None。
    fn section_deformation(&self) -> Option<Vec<f64>> {
        None
    }
    /// 是否带单元质量（M3-02 / M3-07：`rho > 0` 的 `Truss` / `ElasticBeamColumn2D` /
    /// `ElasticBeamColumn3D` / `DispBeamColumn2D` / `ForceBeamColumn2D`）。默认 `false`。
    fn has_mass(&self) -> bool {
        false
    }
    /// 单元质量矩阵（全局坐标，`num_dof × num_dof`，行主序，先清零 `out` 再写）：
    /// - `Truss`（M3-02）：`rho`（集中 = 每节点每平动 dof `m/2`；一致 = 各向同性 `m/6·[[2I, I],[I, 2I]]`）；
    /// - `ElasticBeamColumn2D`（M3-02）：`rho`（集中 = 平动 `m/2`、转动 0；一致 = Euler–Bernoulli 一致质量
    ///   `m/420·[…]`，`Tᵀ m T` 到全局）；
    /// - `ElasticBeamColumn3D`（M3-07）：`rho`（集中 = 每节点平动 `m/2`、转动 0；一致 = 轴向 + xy / xz 两平面
    ///   Euler–Bernoulli 一致质量，无扭转/转动惯量项，`Tᵀ m T` 到全局）；
    /// - `DispBeamColumn2D` / `ForceBeamColumn2D`（M3-07）：截面面积 `Σ 纤维 A`（`Section2D::area()`），
    ///   `m = rho·area·L`，局部 6×6 与 `ElasticBeamColumn2D` 相同。
    ///
    /// 默认无质量（不动 `out`）。
    fn mass_matrix(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        let _ = (ctx, out);
        Ok(())
    }
    fn clone_box(&self) -> Box<dyn Element>;
}

/// 2D 截面（M2-03）：变形 `[ε0, κ]` → 力 `[N, M]`；坐标为截面 **面积形心** 参考的 `y_rel = y − y_c`。
///
/// 约定（与 OpenSees FiberSection2d 实测一致，见 `docs/specs/M2-03-fiber-section-moment-curvature.md`）：
/// - 纤维应变 `ε_f = ε0 − κ·y_rel`（`κ > 0` 让 `y_rel > 0` 一侧受压）
/// - `N = Σ σ_f A_f`，`M = −Σ σ_f A_f y_rel`
pub trait Section2D: Send {
    fn type_name(&self) -> &'static str;
    /// 设 trial 变形 `[ε0, κ]`（刷新纤维材料 trial 应变，缓存力/切线）。
    fn set_trial_deformation(&mut self, deformation: [f64; 2]) -> Result<(), FeaError>;
    /// 当前 trial 变形 `[ε0, κ]`。
    fn deformation(&self) -> [f64; 2];
    /// 截面力 `[N, M]`（最近一次 `set_trial_deformation` 之后有效）。
    fn force(&self) -> [f64; 2];
    /// 2×2 切线 `[[dN/dε0, dN/dκ], [dM/dε0, dM/dκ]]`。
    fn tangent(&self) -> [[f64; 2]; 2];
    /// 截面面积（M3-07：纤维截面 = `Σ 纤维面积`；用于单元质量 `m = rho·area·L`）。
    /// 未知面积的截面实现返回 `None`（默认）——此时 `rho > 0` 会被拒绝（`badArgs`）。
    fn area(&self) -> Option<f64> {
        None
    }
    fn commit_state(&mut self) -> Result<(), FeaError>;
    fn revert_to_last_commit(&mut self) -> Result<(), FeaError>;
    fn revert_to_start(&mut self) -> Result<(), FeaError>;
    fn clone_box(&self) -> Box<dyn Section2D>;
}
