// SPDX-License-Identifier: MIT OR Apache-2.0
//! 核心 trait：`UniaxialMaterial`、`Element` + 元素求解上下文 `ElemCtx`。
//!
//! 约定见 `docs/02-feajs-开发计划.md` §3.4：
//! - 填缓冲（`out: &mut Matrix/Vector`）而不是返回引用；
//! - `clone_box` 对应 OpenSees 的 `getCopy`；
//! - 单元只存 `Tag`，不持有节点/材料引用；上下文由 `Domain` 拆字段借出。

use crate::{FeaError, Matrix, NodeMap, StateValue, Tag, Vector};

/// 元素求解上下文（可变：材料 trial 状态会变；节点位移可读可写）。
pub struct ElemCtx<'a> {
    pub nodes: &'a mut NodeMap,
    pub ndm: usize,
    pub ndf: usize,
}

/// 连续体材料的应力形式（M4-01）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StressForm {
    /// 平面应力（3 分量 `[ε11, ε22, γ12]` / `[σ11, σ22, τ12]`）。
    PlaneStress,
    /// 平面应变（3 分量，`ε33 = 0`）。
    PlaneStrain,
    /// 三维（6 分量 `[ε11, ε22, ε33, γ12, γ23, γ31]` / `[σ11, σ22, σ33, τ12, τ23, τ31]`）。
    ThreeD,
}

/// 连续体（多轴）材料（M4-01 `ElasticIsotropic`；M4-02 3D 实体复用）。
///
/// 约定：
/// - `dim()` = 3（平面形式 `[ε11, ε22, γ12]`，**工程剪应变** `γ12`）或 6（三维
///   `[ε11, ε22, ε33, γ12, γ23, γ31]`）；
/// - `stress()` 顺序与应变对应：`[σ11, σ22, τ12]` / `[σ11, σ22, σ33, τ12, τ23, τ31]`；
/// - `tangent()` = `dim × dim` 行主序切线矩阵 `D = ∂σ/∂ε`（工程剪应变约定下 `τ12 = G·γ12`）；
/// - 单元在构造时自行用 `clone_for_form(StressForm)` 生成所需形式并按积分点 `clone_box` 克隆
///   （每积分点独立状态）；原型本身不绑定 tag、不消耗。
pub trait NDMaterial: Send {
    fn type_name(&self) -> &'static str;
    /// 应变/应力分量数：平面 3 · 三维 6。
    fn dim(&self) -> usize;
    /// 设 trial 应变（长度须 = `dim()`；非有限 → `nonFinite`；刷新缓存应力/切线）。
    fn set_trial_strain(&mut self, strain: &[f64]) -> Result<(), FeaError>;
    /// 当前 trial 应变（长度 = `dim()`）。
    fn strain(&self) -> &[f64];
    /// 当前 trial 应力（最近一次 `set_trial_strain` 之后有效）。
    fn stress(&self) -> &[f64];
    /// 切线矩阵（`dim × dim` 行主序）。
    fn tangent(&self) -> &[f64];
    fn commit_state(&mut self) -> Result<(), FeaError>;
    fn revert_to_last_commit(&mut self) -> Result<(), FeaError>;
    fn revert_to_start(&mut self) -> Result<(), FeaError>;
    /// 生成指定应力形式的新材料（初始状态为空；用于单元构造）。
    fn clone_for_form(&self, form: StressForm) -> Result<Box<dyn NDMaterial>, FeaError>;
    fn clone_box(&self) -> Box<dyn NDMaterial>;
    /// 快照完整状态（M6.5：参数 + committed/trial 状态，返回含 `"type"` 的对象）。
    ///
    /// 默认不支持（`unimplemented`，消息含 `type_name`）：插件 / JS class / 自定义连续体材料
    /// 未实现状态序列化协议，快照时明确报错而不静默丢弃状态。
    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Err(FeaError::Unimplemented(format!(
            "cannot serialize NDMaterial {} (custom/plugin/JS materials are not supported by save/restore)",
            self.type_name()
        )))
    }
    /// 由 [`Self::snapshot`] 结果回填状态（对象须已按参数构造）。
    fn restore_state(&mut self, _snapshot: &StateValue) -> Result<(), FeaError> {
        Err(FeaError::Unimplemented(format!(
            "cannot restore state of NDMaterial {}",
            self.type_name()
        )))
    }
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
    /// 快照完整状态（M6.5：参数 + committed/trial 状态，返回含 `"type"` 的对象）。
    ///
    /// 默认不支持（`unimplemented`，消息含 `type_name`）：插件 / JS class / 自定义单轴材料
    /// 未实现状态序列化协议，快照时明确报错而不静默丢弃状态。
    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Err(FeaError::Unimplemented(format!(
            "cannot serialize uniaxial material {} (custom/plugin/JS materials are not supported by save/restore)",
            self.type_name()
        )))
    }
    /// 由 [`Self::snapshot`] 结果回填状态（对象须已按参数构造）。
    fn restore_state(&mut self, _snapshot: &StateValue) -> Result<(), FeaError> {
        Err(FeaError::Unimplemented(format!(
            "cannot restore state of uniaxial material {}",
            self.type_name()
        )))
    }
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
    /// 连续体单元各积分点应力（M4-01：2D 每点 `[σ11, σ22, τ12]` 按 GP 顺序展平；
    /// 3D 每点 6 元）；非连续体单元返回 None。
    fn stress(&self) -> Option<Vec<f64>> {
        None
    }
    /// 连续体单元各积分点应变（M4-01：2D 每点 `[ε11, ε22, γ12]` 按 GP 顺序展平；
    /// 3D 每点 6 元）；非连续体单元返回 None。
    fn strain(&self) -> Option<Vec<f64>> {
        None
    }
    /// `eleLoad` 体荷载的等价节点荷载（长度 `num_dof`；全局坐标；`values` 长度 = ndm，
    /// 单位体积力；仅平动 dof 非零）。不支持体荷载的单元返回 `unimplemented`。
    fn body_force_load(&self, ctx: &ElemCtx, values: &[f64]) -> Result<Vec<f64>, FeaError> {
        let _ = (ctx, values);
        Err(FeaError::Unimplemented(format!(
            "{} has no eleLoad bodyForce support",
            self.type_name()
        )))
    }
    /// `eleLoad` 面/边荷载的等价节点荷载（长度 `num_dof`；全局坐标；`edge` 为 1-based
    /// 边/面编号；`values` 长度 = ndm，单位面积力——2D 已乘厚度）。不支持的单元返回 `unimplemented`。
    fn surface_load(
        &self,
        ctx: &ElemCtx,
        edge: usize,
        values: &[f64],
    ) -> Result<Vec<f64>, FeaError> {
        let _ = (ctx, edge, values);
        Err(FeaError::Unimplemented(format!(
            "{} has no eleLoad surfaceLoad support",
            self.type_name()
        )))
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
    /// 快照完整状态（M6.5：`type`/`tag`/几何与材料参数/内部缓存 + committed/trial 状态）。
    ///
    /// 默认不支持（`unimplemented`，消息含 `type_name`）：插件 / JS 自定义单元未实现状态
    /// 序列化协议，快照时明确报错而不静默丢失状态。
    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Err(FeaError::Unimplemented(format!(
            "cannot serialize element {} (custom/plugin/JS elements are not supported by save/restore)",
            self.type_name()
        )))
    }
    /// 由 [`Self::snapshot`] 结果回填状态（对象须已按参数构造，含子材料/截面）。
    fn restore_state(&mut self, _snapshot: &StateValue) -> Result<(), FeaError> {
        Err(FeaError::Unimplemented(format!(
            "cannot restore state of element {}",
            self.type_name()
        )))
    }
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
    /// 快照完整状态（M6.5：截面参数/纤维 + 截面自身缓存/状态；材料各自 `snapshot`）。
    ///
    /// 默认不支持（`unimplemented`，消息含 `type_name`）。
    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Err(FeaError::Unimplemented(format!(
            "cannot serialize section {} (custom/plugin sections are not supported by save/restore)",
            self.type_name()
        )))
    }
    /// 由 [`Self::snapshot`] 结果回填状态（对象须已按参数构造，含子材料）。
    fn restore_state(&mut self, _snapshot: &StateValue) -> Result<(), FeaError> {
        Err(FeaError::Unimplemented(format!(
            "cannot restore state of section {}",
            self.type_name()
        )))
    }
}
