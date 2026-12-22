// SPDX-License-Identifier: MIT OR Apache-2.0
//! M3-01…M3-05 · 动力时程核心：Newmark / HHT / TRBDF2 + 质量矩阵 + Rayleigh 阻尼（4 项）。
//!
//! 半离散运动方程：`M a_{n+1} + C v_{n+1} + f_int(u_{n+1}) = P(t_{n+1})`，其中
//! `M` = 节点对角质量（`Node::mass`）+ 单元质量矩阵（M3-02：`assemble_mass_matrix`），
//! `f_int` 由 `assemble_internal_force` 给出（与静力同一套单元状态确定）。
//!
//! Rayleigh 阻尼（M3-05 补全 4 项）：
//! ```text
//! C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c
//! ```
//! `K_t` = 当前切线刚度；`K_0` = 段首（initial）切线刚度；`K_c` = 上一收敛步（committed）切线刚度
//! （`K_0`/`K_c` 仅在对应系数非 0 时由调用方提供 `DampingK`）。
//!
//! ## Newmark（`γ, β`）
//! ```text
//! a_{n+1} = a0 (u_{n+1} − u_n) − a2 v_n − a3 a_n
//! v_{n+1} = a1 (u_{n+1} − u_n) + (1 − γ/β) v_n + dt(1 − γ/(2β)) a_n
//! a0 = 1/(β dt²), a1 = γ/(β dt), a2 = 1/(β dt), a3 = 1/(2β) − 1
//! K_eff = K_t + a0 M + a1 C
//! ```
//! 平均加速度法 `γ = 0.5, β = 0.25`（`Newmark::default()`）。
//!
//! ## HHT-α（M3-05；OpenSees `HHT alpha` 约定：输入 `alpha ∈ [0, 1]`）
//! 令标准 HHT-α 的 `α_std = alpha − 1`（`alpha = 1` 退化为 Newmark 0.5/0.25；`alpha = 0` 最大数值阻尼）：
//! ```text
//! γ = 1.5 − alpha,  β = (2 − alpha)²/4
//! M a_{n+1} + [alpha·C v_{n+1} + (1−alpha)·C v_n] + [alpha·f_{n+1} + (1−alpha)·f_n]
//!     = alpha·P_{n+1} + (1−alpha)·P_n
//! ```
//! （等价标准 HHT：`M a_{n+1} + (1+α_std) C v_{n+1} − α_std C v_n + (1+α_std) f_{n+1} − α_std f_n
//!  = (1+α_std) P_{n+1} − α_std P_n`；`f_n` 在步首由当前已提交状态装配。）
//! 运动学与 Newmark 同（γ, β 如上）；线性化 `K_eff = alpha(1 + a1 βK) K_t + a0 M + alpha·a1 C`。
//! 反力按最终状态的物理残差 `R = f_int + M a + C v − P_{n+1}` 定义。
//!
//! ## TRBDF2（M3-05；OpenSees 约定：不做子步，交替整步「梯形」与「BDF2」）
//! - 第 1 步（及 dt 变化 / `time = 0` 重开）做**梯形步** = Newmark(0.5, 0.25) 整步；
//! - 下一步做 **BDF2 三步格式**（对 `u` 与 `v` 各自施加）：
//! ```text
//! u_{n+1} = (4/3) u_n − (1/3) u_{n−1} + (2/3) dt · v_{n+1}
//! v_{n+1} = (4/3) v_n − (1/3) v_{n−1} + (2/3) dt · a_{n+1}
//! ```
//! 记 `k_h = 3/(2 dt)`，`u_p = (4u_n − u_{n−1})/3`，`v_p = (4v_n − v_{n−1})/3`，则
//! `v = k_h (u − u_p)`、`a = k_h (v − v_p)`、`K_eff = K_t + k_h² M + k_h C`；平衡
//! `M a + C v + f_int(u) = P_{n+1}`。之后交替。失败步不推进奇偶 / 历史。
//!
//! ## 模态阻尼（M7-08）：`C_modal = M Φ diag(2 ζ_i ω_i) Φᵀ M`
//! 除 Rayleigh 外，四种隐式积分器（`Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha`）还接受
//! 可选的 [`ModalDamping`]（`modal: Option<&ModalDamping>`；自由 dof 稠密算子的全 dof 三元组
//! `c_trip`）。语义与 Rayleigh 同位置：
//! - 阻尼力：`damping_matvec_into` = Rayleigh `C v` + `C_modal·v`（加权速度 `v` / `w·v_{n+1}+(1−w)·v_n`
//!   / GA `v_{n+1−α_f}` / 反力 `v_{n+1}` / GA 首步 `v_0` 均同一入口 → 权重自动与质量/刚度一致）；
//! - 切线：`K_eff` 并入 `c·C_modal`（Newmark 族 `w·a1`、TRBDF2 BDF2 `k_h`、GA `(1−α_f)·a1`）；
//! - 残差 / 反力 / 首步 `a_0` / `run(1)` vs `run(n)` / 回滚语义与 Rayleigh 相同；
//! - `C_modal` 为常量算子（不随迭代/状态变化，无新跨步状态）；
//! - `ExplicitDifference` **不支持**模态阻尼 → `badArgs`（消息含 `ExplicitDifference does not
//!   support modal damping`；`run(0)` 也校验）。
//!
//! 未知量取 `u_{n+1}`（节点 trial 位移初值 `u_n`）：
//! - `Algorithm::Linear`：一步 Newton（线性问题精确）；`NewtonRaphson`：到 `‖Δu‖₂ < tol`；
//!   `ModifiedNewton`：整步复用第一次迭代切线（含 C 的 K 部分）。
//! - 不收敛 / 奇异 / 状态确定错误 → 回滚（节点位移、速度、加速度、材料/截面状态、单元查询缓存）并返回错误。
//!
//! 收敛后：写节点 `vel` / `accel`，反力，`commit_state`。

use feajs_core::{Domain, FeaError, FxHashMap, Tag};
use feajs_numerics::SolverKind;

use crate::modal_damping::ModalDamping;
use crate::static_analysis::{
    assemble_internal_force_map, assemble_mass_matrix, assemble_tangent,
    assemble_tangent_and_resisting_map, free_dof_map, Algorithm, RunStats,
};

/// Newmark 积分参数（`γ, β`）；平均加速度法 `γ = 0.5, β = 0.25`。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Newmark {
    pub gamma: f64,
    pub beta: f64,
}

impl Newmark {
    /// 校验：`gamma, beta` 有限（→ `nonFinite`）；`beta > 0`、`gamma ≥ 0`（→ `badArgs`）。
    pub fn new(gamma: f64, beta: f64) -> Result<Self, FeaError> {
        for (name, v) in [("gamma", gamma), ("beta", beta)] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("Newmark: {name} = {v}")));
            }
        }
        if beta <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Newmark: beta must be > 0 (a0 = 1/(β·dt²)), got {beta}"
            )));
        }
        if gamma < 0.0 {
            return Err(FeaError::bad_args(format!(
                "Newmark: gamma must be >= 0, got {gamma}"
            )));
        }
        Ok(Self { gamma, beta })
    }

    /// 平均加速度法（`γ = 0.5, β = 0.25`）。
    pub fn average_acceleration() -> Self {
        Self {
            gamma: 0.5,
            beta: 0.25,
        }
    }
}

impl Default for Newmark {
    fn default() -> Self {
        Self::average_acceleration()
    }
}

/// HHT-α（M3-05）：输入 `alpha ∈ [0, 1]`（OpenSees `HHT alpha` 约定）；`alpha = 1` = Newmark(0.5, 0.25)，
/// `alpha` 越小数值阻尼越强。`γ = 1.5 − alpha`，`β = (2 − alpha)²/4`。默认 `alpha = 0.9`。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hht {
    pub alpha: f64,
}

impl Hht {
    /// 校验：有限（→ `nonFinite`）；`0 ≤ alpha ≤ 1`（→ `badArgs`）。
    pub fn new(alpha: f64) -> Result<Self, FeaError> {
        if !alpha.is_finite() {
            return Err(FeaError::NonFinite(format!("HHT: alpha = {alpha}")));
        }
        if !(0.0..=1.0).contains(&alpha) {
            return Err(FeaError::bad_args(format!(
                "HHT: alpha must be in [0, 1], got {alpha}"
            )));
        }
        Ok(Self { alpha })
    }

    /// `γ = 1.5 − alpha`。
    pub fn gamma(&self) -> f64 {
        1.5 - self.alpha
    }

    /// `β = (2 − alpha)²/4`。
    pub fn beta(&self) -> f64 {
        let x = 2.0 - self.alpha;
        0.25 * x * x
    }
}

impl Default for Hht {
    fn default() -> Self {
        Self { alpha: 0.9 }
    }
}

/// TRBDF2（M3-05；无参数；OpenSees 约定交替整步梯形 / BDF2，见模块文档）。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Trbdf2;

/// Generalized-α（M7-05；Chung–Hulbert 1993）构造参数（全部可选；`None` = 缺省）。
///
/// - 单参数模式：`rho_inf ∈ [0,1]`（缺省 `1.0`）→ `α_m = (2ρ∞−1)/(ρ∞+1)`、
///   `α_f = ρ∞/(ρ∞+1)`；`γ = 1/2 − α_m + α_f`、`β = (1 − α_m + α_f)²/4`；
/// - 双参数模式：显式给出 `alpha_m` 与 `alpha_f`（须成对；`α_m ∈ [-1, 0.5]`、`α_f ∈ [0, 0.5]`、
///   `α_m ≤ α_f`）；`gamma`/`beta` 缺省同上式，显式给出时须满足 `γ ≥ 1/2 − α_m + α_f` 与
///   `β ≥ (γ + 1/2)²/4`（Newmark 型无条件稳定条件；`γ` 取导出值时即 `β ≥ (1−α_m+α_f)²/4`）；
/// - `rho_inf` 与 `alpha_m`/`alpha_f` 同时给出 → `badArgs`（二选一）；
/// - 非有限 → `NonFinite`；范围/冲突/非法 → `badArgs`。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GeneralizedAlphaOptions {
    pub rho_inf: Option<f64>,
    pub alpha_m: Option<f64>,
    pub alpha_f: Option<f64>,
    pub gamma: Option<f64>,
    pub beta: Option<f64>,
}

/// Generalized-α（M7-05；Chung–Hulbert 1993，clean-room）参数集（已校验，字段只读语义）。
///
/// 默认 `rho_inf = 1.0` → `alpha_m = alpha_f = 0.5`、`gamma = 0.5`、`beta = 0.25`（无高频耗散的
/// 广义-α；线性问题且初始平衡加速度一致时与 `Newmark(0.5, 0.25)` 解法等价）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeneralizedAlpha {
    pub rho_inf: f64,
    pub alpha_m: f64,
    pub alpha_f: f64,
    pub gamma: f64,
    pub beta: f64,
}

impl GeneralizedAlpha {
    /// 由可选项构造并校验（见 [`GeneralizedAlphaOptions`]）。
    pub fn new(opts: GeneralizedAlphaOptions) -> Result<Self, FeaError> {
        for (name, v) in [
            ("rhoInf", opts.rho_inf),
            ("alphaM", opts.alpha_m),
            ("alphaF", opts.alpha_f),
            ("gamma", opts.gamma),
            ("beta", opts.beta),
        ] {
            if let Some(x) = v {
                if !x.is_finite() {
                    return Err(FeaError::NonFinite(format!(
                        "GeneralizedAlpha: {name} = {x}"
                    )));
                }
            }
        }
        let has_explicit_alpha = opts.alpha_m.is_some() || opts.alpha_f.is_some();
        if has_explicit_alpha && opts.rho_inf.is_some() {
            return Err(FeaError::bad_args(
                "GeneralizedAlpha: rhoInf conflicts with alphaM/alphaF (specify rhoInf OR alphaM + alphaF)",
            ));
        }
        let (alpha_m, alpha_f, rho_inf) = if has_explicit_alpha {
            let (am, af) = match (opts.alpha_m, opts.alpha_f) {
                (Some(am), Some(af)) => (am, af),
                _ => {
                    return Err(FeaError::bad_args(
                        "GeneralizedAlpha: alphaM and alphaF must be given together",
                    ))
                }
            };
            if !(-1.0..=0.5).contains(&am) {
                return Err(FeaError::bad_args(format!(
                    "GeneralizedAlpha: alphaM must be in [-1, 0.5], got {am}"
                )));
            }
            if !(0.0..=0.5).contains(&af) {
                return Err(FeaError::bad_args(format!(
                    "GeneralizedAlpha: alphaF must be in [0, 0.5], got {af}"
                )));
            }
            if am > af {
                return Err(FeaError::bad_args(format!(
                    "GeneralizedAlpha: alphaM <= alphaF required, got alphaM = {am}, alphaF = {af}"
                )));
            }
            // 由 α_m 反推的等效 ρ∞（α_f 独立给定时不保证严格落在单参数曲线）
            (am, af, (1.0 + am) / (2.0 - am))
        } else {
            let rho = opts.rho_inf.unwrap_or(1.0);
            if !(0.0..=1.0).contains(&rho) {
                return Err(FeaError::bad_args(format!(
                    "GeneralizedAlpha: rhoInf must be in [0, 1], got {rho}"
                )));
            }
            let am = (2.0 * rho - 1.0) / (rho + 1.0);
            let af = rho / (rho + 1.0);
            (am, af, rho)
        };
        let gamma_default = 0.5 - alpha_m + alpha_f;
        let s = 1.0 - alpha_m + alpha_f;
        let beta_default = 0.25 * s * s;
        let gamma = opts.gamma.unwrap_or(gamma_default);
        let beta = opts.beta.unwrap_or(beta_default);
        let ga = Self {
            rho_inf,
            alpha_m,
            alpha_f,
            gamma,
            beta,
        };
        ga.validate()?;
        Ok(ga)
    }

    /// 校验参数集（`badArgs` / `nonFinite`）；同时用于 [`GeneralizedAlpha::new`] 与运行前复核。
    pub fn validate(&self) -> Result<(), FeaError> {
        for (name, v) in [
            ("rhoInf", self.rho_inf),
            ("alphaM", self.alpha_m),
            ("alphaF", self.alpha_f),
            ("gamma", self.gamma),
            ("beta", self.beta),
        ] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "GeneralizedAlpha: {name} = {v}"
                )));
            }
        }
        if !(0.0..=1.0).contains(&self.rho_inf) {
            return Err(FeaError::bad_args(format!(
                "GeneralizedAlpha: rhoInf must be in [0, 1], got {}",
                self.rho_inf
            )));
        }
        if !(-1.0..=0.5).contains(&self.alpha_m) {
            return Err(FeaError::bad_args(format!(
                "GeneralizedAlpha: alphaM must be in [-1, 0.5], got {}",
                self.alpha_m
            )));
        }
        if !(0.0..=0.5).contains(&self.alpha_f) {
            return Err(FeaError::bad_args(format!(
                "GeneralizedAlpha: alphaF must be in [0, 0.5], got {}",
                self.alpha_f
            )));
        }
        if self.alpha_m > self.alpha_f {
            return Err(FeaError::bad_args(format!(
                "GeneralizedAlpha: alphaM <= alphaF required, got alphaM = {}, alphaF = {}",
                self.alpha_m, self.alpha_f
            )));
        }
        let gamma_min = 0.5 - self.alpha_m + self.alpha_f;
        let gamma_tol = 1e-12 * gamma_min.abs().max(1.0);
        if self.gamma + gamma_tol < gamma_min {
            return Err(FeaError::bad_args(format!(
                "GeneralizedAlpha: gamma must be >= 1/2 - alphaM + alphaF = {gamma_min}, got {}",
                self.gamma
            )));
        }
        let beta_min = 0.25 * (self.gamma + 0.5) * (self.gamma + 0.5);
        let beta_tol = 1e-12 * beta_min.max(1.0);
        if self.beta + beta_tol < beta_min {
            return Err(FeaError::bad_args(format!(
                "GeneralizedAlpha: beta must be >= (gamma + 1/2)^2 / 4 = {beta_min}, got {}",
                self.beta
            )));
        }
        // M7-05 审查修订：`rho_inf` 为派生量（getter），须与 `alpha_m` 一致，避免手工构造结构体出现
        // 不一致（`rho_inf` 不参与动力学，但影响 getter / 文档映射）。
        let rho_expected = (1.0 + self.alpha_m) / (2.0 - self.alpha_m);
        let rho_tol = 1e-12 * rho_expected.abs().max(1.0);
        if (self.rho_inf - rho_expected).abs() > rho_tol {
            return Err(FeaError::bad_args(format!(
                "GeneralizedAlpha: rhoInf = {} must equal (1 + alphaM)/(2 - alphaM) = {} (rhoInf is derived from alphaM; specify rhoInf OR alphaM/alphaF, not inconsistent values)",
                self.rho_inf, rho_expected
            )));
        }
        Ok(())
    }
}

impl Default for GeneralizedAlpha {
    fn default() -> Self {
        Self {
            rho_inf: 1.0,
            alpha_m: 0.5,
            alpha_f: 0.5,
            gamma: 0.5,
            beta: 0.25,
        }
    }
}

/// ExplicitDifference（M7-05；中心差分显式积分，无参数；对角线/集中质量 + 仅 `alphaM` 质量比例阻尼）。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ExplicitDifference;

/// 时程积分器（`m.analysis("transient", { integrator })`）：`Newmark` / `HHT` / `TRBDF2` /
/// `GeneralizedAlpha` / `ExplicitDifference`。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TransientIntegrator {
    Newmark(Newmark),
    Hht(Hht),
    Trbdf2(Trbdf2),
    GeneralizedAlpha(GeneralizedAlpha),
    ExplicitDifference(ExplicitDifference),
}

impl Default for TransientIntegrator {
    fn default() -> Self {
        Self::Newmark(Newmark::default())
    }
}

/// TRBDF2 跨步状态（交替梯形 / BDF2 需要上一收敛步的 `u, v` 与奇偶）。
///
/// `parity = 0`：下一步做梯形步（TR）；`parity = 1`：下一步做 BDF2。
/// `prev_u` / `prev_v` = 上一步**之前**（即 `n−1`）的全 dof 位移 / 速度。
#[derive(Clone, Debug, Default)]
pub struct Trbdf2State {
    pub prev_u: Vec<f64>,
    pub prev_v: Vec<f64>,
    pub parity: u8,
    pub dt: f64,
    pub valid: bool,
}

impl Trbdf2State {
    /// 重置为「下一步梯形」的新链（`dt` = 当前步长）。
    pub fn reset(&mut self, dt: f64) {
        *self = Self {
            prev_u: Vec::new(),
            prev_v: Vec::new(),
            parity: 0,
            dt,
            valid: true,
        };
    }
}

/// Rayleigh 阻尼（M3-05 补全 4 项）：`C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c`。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rayleigh {
    pub alpha_m: f64,
    pub beta_k: f64,
    pub beta_k_init: f64,
    pub beta_k_comm: f64,
}

impl Rayleigh {
    /// 校验 4 项：有限（→ `nonFinite`）、`≥ 0`（→ `badArgs`）。
    pub fn new(
        alpha_m: f64,
        beta_k: f64,
        beta_k_init: f64,
        beta_k_comm: f64,
    ) -> Result<Self, FeaError> {
        for (name, v) in [
            ("alphaM", alpha_m),
            ("betaK", beta_k),
            ("betaKinit", beta_k_init),
            ("betaKcomm", beta_k_comm),
        ] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("rayleigh: {name} = {v}")));
            }
            if v < 0.0 {
                return Err(FeaError::bad_args(format!(
                    "rayleigh: {name} must be >= 0, got {v}"
                )));
            }
        }
        Ok(Self {
            alpha_m,
            beta_k,
            beta_k_init,
            beta_k_comm,
        })
    }
}

/// 额外的 Rayleigh 刚度项（`betaKinit` / `betaKcomm` 用）：`k0` = `K_0`（段首切线），
/// `kc` = `K_c`（上一收敛步切线）；`None` = 对应系数须为 0。
#[derive(Clone, Copy, Debug, Default)]
pub struct DampingK<'a> {
    pub k0: Option<&'a [(usize, usize, f64)]>,
    pub kc: Option<&'a [(usize, usize, f64)]>,
}

/// 时程分段上下文（M3-04 性能；M3-08 增单元 dof 映射缓存与迭代缓冲复用）：把**每步不变**的结构量
/// 算一次并缓存 —— `order`（节点 tag 升序）、`free_of` / `nfree`（自由 dof 表）、`m_trip`（质量矩阵
/// 三元组）、`elem_offsets` / `elem_gmap`（每元素全局 dof 索引，免每步 `node_tags()` 分配与 `pos` 查表），
/// 以及跨步复用的工作缓冲（`Scratch`：`f_int`、`k_trip`、`trip`、`rhs`、速度/加速度等）。
///
/// 适用于同一分段内连续多步（模型拓扑 / 约束 / 质量 / 固定 dof 不变；`Session::run_transient` /
/// `run_transient_integrator` 即如此复用）。`run_transient_step` 是「每步新建上下文」的便捷包装。
///
/// ⚠ 本对象不会自动感知建模变更：`run_*` 校验 `domain.stamp`、节点顺序（`node_order()`）与
/// 单元 tag 序列（`elements.keys()`）是否与 `new()` 时一致——增删/同数量替换节点或单元 →
/// `badArgs`；**改固定 dof、改质量、改单元参数/材料**不会被发现——这类变更之后必须重新
/// `TransientContext::new(domain)`（或直接用 `run_transient_step`）。校验为 O(n log n)/次调用
/// （`node_order()` 需排序），不在步内循环中。
///
/// 各 `run_*` 方法取 `&mut self`（M3-08：复用内部缓冲；输出与旧语义逐位一致）。
pub struct TransientContext {
    order: Vec<Tag>,
    free_of: Vec<Option<usize>>,
    nfree: usize,
    m_trip: Vec<(usize, usize, f64)>,
    n_elements: usize,
    /// `new()` 时的 `domain.stamp`（`add_node` / `add_element` 递增）。
    stamp: u64,
    /// 每单元 tag（按 `domain.elements` 的 `BTreeMap` 顺序）；用于检测同数量替换/换序。
    elem_tags: Vec<Tag>,
    /// 每元素全局 dof 索引（按 `domain.elements` 的 `BTreeMap` 顺序；`elem_offsets.len() = n_elements + 1`）。
    elem_offsets: Vec<usize>,
    elem_gmap: Vec<usize>,
    scratch: Scratch,
}

/// 跨步复用的工作缓冲（M3-08，`TransientContext` 私有）。
#[derive(Default)]
struct Scratch {
    u_n: Vec<f64>,
    v_n: Vec<f64>,
    a_n: Vec<f64>,
    u: Vec<f64>,
    acc: Vec<f64>,
    vel: Vec<f64>,
    wv: Vec<f64>,
    upred: Vec<f64>,
    vpred: Vec<f64>,
    f_int: Vec<f64>,
    k_trip: Vec<(usize, usize, f64)>,
    trip: Vec<(usize, usize, f64)>,
    rhs: Vec<f64>,
    cv: Vec<f64>,
    ma: Vec<f64>,
    tmp: Vec<f64>,
    du: Vec<f64>,
    solver_band: Vec<f64>,
    solver_piv: Vec<usize>,
}

impl TransientContext {
    /// 由当前 `domain` 建立分段上下文（装配一次质量矩阵 `M`、自由 dof 映射、单元 dof 映射）。
    pub fn new(domain: &mut Domain) -> Result<Self, FeaError> {
        if domain.has_constraints() {
            return Err(FeaError::Unimplemented(
                "transient analysis with rigidDiaphragm/equalDOF/rigidLink/penalty constraints is not supported (static analysis only)"
                    .to_string(),
            ));
        }
        let order = domain.node_order();
        let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
        let (free_of, nfree) = free_dof_map(domain, &order)?;
        let m_trip = assemble_mass_matrix(domain)?;
        let n_elements = domain.elements.len();
        let stamp = domain.stamp;
        let elem_tags: Vec<Tag> = domain.elements.keys().copied().collect();
        let ndf = domain.ndf;
        let mut elem_offsets = Vec::with_capacity(n_elements + 1);
        let mut elem_gmap: Vec<usize> = Vec::new();
        let mut k_trip_cap = 0usize;
        elem_offsets.push(0);
        for el in domain.elements.values() {
            let nd = el.num_dof();
            let tags = el.node_tags();
            if tags.len() * ndf != nd {
                return Err(FeaError::bad_args(format!(
                    "TransientContext: element {} node_tags {} × ndf {ndf} != num_dof {nd}",
                    el.tag(),
                    tags.len()
                )));
            }
            for &tag in &tags {
                let p = *pos
                    .get(&tag)
                    .ok_or(FeaError::NotFound { kind: "node", tag })?;
                let base = p * ndf;
                for d in 0..ndf {
                    elem_gmap.push(base + d);
                }
            }
            k_trip_cap = k_trip_cap.saturating_add(nd * nd);
            elem_offsets.push(elem_gmap.len());
        }
        let mut scratch = Scratch::default();
        scratch.k_trip.reserve(k_trip_cap);
        scratch
            .trip
            .reserve(k_trip_cap.saturating_add(m_trip.len()));
        Ok(Self {
            order,
            free_of,
            nfree,
            m_trip,
            n_elements,
            stamp,
            elem_tags,
            elem_offsets,
            elem_gmap,
            scratch,
        })
    }

    /// 当前（已提交）全 dof 位移 / 速度快照（TRBDF2 历史用）。
    pub fn snapshot_committed(&self, domain: &Domain) -> Result<(Vec<f64>, Vec<f64>), FeaError> {
        let ndf = domain.ndf;
        let ndof = self.order.len() * ndf;
        let mut u = vec![0.0f64; ndof];
        let mut v = vec![0.0f64; ndof];
        for (i, tag) in self.order.iter().enumerate() {
            let n = domain.node(*tag)?;
            for d in 0..ndf {
                let g = i * ndf + d;
                u[g] = n.disp_commit[d];
                v[g] = n.vel_commit[d];
            }
        }
        Ok((u, v))
    }

    /// 一步动力时程（Newmark）。`load_vector` = `P(t_{n+1})`（全 dof）；语义同 `run_transient_step`。
    /// 任何失败都会回滚到上一收敛步后返回错误。
    #[allow(clippy::too_many_arguments)]
    pub fn run_step(
        &mut self,
        domain: &mut Domain,
        load_vector: &[f64],
        solver: SolverKind,
        dt: f64,
        newmark: Newmark,
        damping: Rayleigh,
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        self.run_newmark(
            domain,
            load_vector,
            solver,
            dt,
            newmark,
            damping,
            None,
            DampingK::default(),
            algorithm,
        )
    }

    /// 一步 Newmark 时程（可带 `K_0`/`K_c` 阻尼项，M3-05；可带模态阻尼 `modal`，M7-08）。
    #[allow(clippy::too_many_arguments)]
    pub fn run_newmark(
        &mut self,
        domain: &mut Domain,
        load_vector: &[f64],
        solver: SolverKind,
        dt: f64,
        newmark: Newmark,
        damping: Rayleigh,
        modal: Option<&ModalDamping>,
        dk: DampingK,
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        let r = newmark_family_inner(
            self,
            domain,
            load_vector,
            None,
            None,
            solver,
            dt,
            newmark.gamma,
            newmark.beta,
            1.0,
            damping,
            modal,
            dk,
            algorithm,
        );
        revert_on_err(domain, r)
    }

    /// 一步 HHT-α 时程（M3-05；模态阻尼 `modal`，M7-08）：`load_new = P(t_{n+1})`、`load_old = P(t_n)`；
    /// `f_n` 在步首装配。
    #[allow(clippy::too_many_arguments)]
    pub fn run_hht(
        &mut self,
        domain: &mut Domain,
        load_new: &[f64],
        load_old: &[f64],
        solver: SolverKind,
        dt: f64,
        hht: Hht,
        damping: Rayleigh,
        modal: Option<&ModalDamping>,
        dk: DampingK,
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        let r = (|| -> Result<RunStats, FeaError> {
            // 先校验（不改动截面/材料状态），再装配 f_n = f_int(u_n)
            let _ = validate_common(self, domain, load_new, dt, algorithm)?;
            let _ = Hht::new(hht.alpha)?;
            let ndof = self.order.len() * domain.ndf;
            if load_old.len() != ndof {
                return Err(FeaError::bad_args(format!(
                    "transient: old load vector length {} != ndof {ndof}",
                    load_old.len()
                )));
            }
            if load_old.iter().any(|v| !v.is_finite()) {
                return Err(FeaError::NonFinite("old load vector".to_string()));
            }
            let mut f_old = vec![0.0f64; ndof];
            assemble_internal_force_map(
                domain,
                &self.elem_offsets,
                &self.elem_gmap,
                true,
                &mut f_old,
            )?;
            newmark_family_inner(
                self,
                domain,
                load_new,
                Some(load_old),
                Some(&f_old),
                solver,
                dt,
                hht.gamma(),
                hht.beta(),
                hht.alpha,
                damping,
                modal,
                dk,
                algorithm,
            )
        })();
        revert_on_err(domain, r)
    }

    /// 一步 Generalized-α 时程（M7-05；Chung–Hulbert 1993）：`load_new = P(t_{n+1})`、
    /// `load_old = P(t_n)`；`t_old` = 当前时刻（仅 `t_old == 0` 首步按 t=0 平衡确定初始加速度）。
    /// 任何失败都会回滚到上一收敛步后返回错误。
    #[allow(clippy::too_many_arguments)]
    pub fn run_generalized_alpha(
        &mut self,
        domain: &mut Domain,
        load_new: &[f64],
        load_old: &[f64],
        solver: SolverKind,
        dt: f64,
        t_old: f64,
        ga: GeneralizedAlpha,
        damping: Rayleigh,
        modal: Option<&ModalDamping>,
        dk: DampingK,
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        let r = generalized_alpha_inner(
            self, domain, load_new, load_old, solver, dt, t_old, ga, damping, modal, dk, algorithm,
        );
        revert_on_err(domain, r)
    }

    /// 校验 ExplicitDifference 前提并返回全 dof 对角质量逆（固定 dof 为 0）：
    /// - 阻尼仅支持质量比例项 `alphaM`（任一 `betaK* != 0` → `badArgs`；非有限/负 → `nonFinite`/`badArgs`）；
    /// - 质量矩阵须为对角/集中质量：存在非对角非零项 → `badArgs`；
    /// - 每个自由 dof 的对角质量须有限且 `> 0`（否则 `badArgs`/`nonFinite`）。
    pub fn explicit_diagonal_inv_mass(
        &self,
        ndf: usize,
        damping: Rayleigh,
    ) -> Result<Vec<f64>, FeaError> {
        let _ = Rayleigh::new(
            damping.alpha_m,
            damping.beta_k,
            damping.beta_k_init,
            damping.beta_k_comm,
        )?;
        if damping.beta_k != 0.0 || damping.beta_k_init != 0.0 || damping.beta_k_comm != 0.0 {
            return Err(FeaError::bad_args(format!(
                "ExplicitDifference supports mass-proportional damping only (alphaM; set betaK = betaKinit = betaKcomm = 0), got betaK = {}, betaKinit = {}, betaKcomm = {}",
                damping.beta_k, damping.beta_k_init, damping.beta_k_comm
            )));
        }
        let ndof = self.order.len() * ndf;
        // M7-05 审查修订：先合并同位置三元组（节点质量 + 单元集中/一致质量可能重叠），再判定非对角。
        // 旋转后的集中质量矩阵因浮点舍入出现 ~1e-19 的非对角噪声；以 `1e-12 · max|M_kk|` 相对容差
        // 视为零（真正的耦合一/一致质量非对角项远大于该阈值，仍拒绝）。
        let mut entries: FxHashMap<(usize, usize), f64> = FxHashMap::default();
        for &(i, j, v) in &self.m_trip {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "ExplicitDifference: mass matrix entry ({i},{j}) = {v}"
                )));
            }
            if i < ndof && j < ndof {
                *entries.entry((i, j)).or_insert(0.0) += v;
            }
        }
        let mut diag = vec![0.0f64; ndof];
        for (&(i, j), &v) in entries.iter() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "ExplicitDifference: assembled mass matrix entry ({i},{j}) = {v}"
                )));
            }
            if i == j {
                diag[i] = v;
            }
        }
        let max_diag = diag.iter().fold(0.0f64, |acc, &v| acc.max(v.abs()));
        let off_tol = 1e-12 * max_diag;
        for (&(i, j), &v) in entries.iter() {
            if i != j && v.abs() > off_tol {
                return Err(FeaError::bad_args(format!(
                    "ExplicitDifference requires diagonal/lumped mass (no off-diagonal mass terms); found off-diagonal M[{i},{j}] = {v}"
                )));
            }
        }
        let mut inv = vec![0.0f64; ndof];
        for g in 0..ndof {
            if self.free_of[g].is_some() {
                let d = diag[g];
                if !d.is_finite() {
                    return Err(FeaError::NonFinite(format!(
                        "ExplicitDifference: diagonal mass at free dof {g} = {d}"
                    )));
                }
                if d <= 0.0 {
                    return Err(FeaError::bad_args(format!(
                        "ExplicitDifference: diagonal mass at free dof {g} must be > 0 (got {d}); assign a lumped/point mass"
                    )));
                }
                inv[g] = 1.0 / d;
            }
        }
        Ok(inv)
    }

    /// 一步 ExplicitDifference（中心差分显式；M7-05）：`load_new = P(t_{n+1})`、`load_old = P(t_n)`。
    ///
    /// 每步：`a_n = M⁻¹(P_n − f_int(u_n) − C v_n)`；Taylor `u_{n−1} = u_n − dt v_n + 0.5 dt² a_n`；
    /// `u_{n+1} = 2u_n − u_{n−1} + dt² a_n`；再以 `t_{n+1}` 平衡得 `v_{n+1}`、`a_{n+1}` 并写反力/提交。
    /// 条件稳定（无阻尼 `dt < 2/ω_max`），不自动调整 `dt`；`iterations = [1]`、`norms = [0]`。
    /// `modal = Some(..)` → `badArgs`（`ExplicitDifference` 不支持模态阻尼；M7-08）。
    #[allow(clippy::too_many_arguments)]
    pub fn run_explicit_difference(
        &mut self,
        domain: &mut Domain,
        load_new: &[f64],
        load_old: &[f64],
        dt: f64,
        damping: Rayleigh,
        modal: Option<&ModalDamping>,
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        let r = explicit_difference_inner(
            self, domain, load_new, load_old, dt, damping, modal, algorithm,
        );
        revert_on_err(domain, r)
    }

    /// TRBDF2 的**梯形步**（= Newmark(0.5, 0.25) 整步；M3-05；模态阻尼 `modal`，M7-08）。
    #[allow(clippy::too_many_arguments)]
    pub fn run_tr_trap(
        &mut self,
        domain: &mut Domain,
        load_vector: &[f64],
        solver: SolverKind,
        dt: f64,
        damping: Rayleigh,
        modal: Option<&ModalDamping>,
        dk: DampingK,
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        let nm = Newmark::default();
        let r = newmark_family_inner(
            self,
            domain,
            load_vector,
            None,
            None,
            solver,
            dt,
            nm.gamma,
            nm.beta,
            1.0,
            damping,
            modal,
            dk,
            algorithm,
        );
        revert_on_err(domain, r)
    }

    /// TRBDF2 的 **BDF2 步**（M3-05；模态阻尼 `modal`，M7-08）：`prev_u` / `prev_v` = `n−1` 状态（全 dof）。
    #[allow(clippy::too_many_arguments)]
    pub fn run_tr_bdf2(
        &mut self,
        domain: &mut Domain,
        load_vector: &[f64],
        solver: SolverKind,
        dt: f64,
        damping: Rayleigh,
        modal: Option<&ModalDamping>,
        dk: DampingK,
        prev_u: &[f64],
        prev_v: &[f64],
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        let r = bdf2_inner(
            self,
            domain,
            load_vector,
            solver,
            dt,
            damping,
            modal,
            dk,
            prev_u,
            prev_v,
            algorithm,
        );
        revert_on_err(domain, r)
    }
}

fn revert_on_err(domain: &mut Domain, r: Result<RunStats, FeaError>) -> Result<RunStats, FeaError> {
    match r {
        Ok(stats) => Ok(stats),
        Err(e) => {
            domain.revert_to_last_commit()?;
            Err(e)
        }
    }
}

/// 公共校验：上下文拓扑数量、dt、算法、荷载向量（不装配）。返回 `(linear, tol, max_iter, modified)`。
fn validate_common(
    ctx: &TransientContext,
    domain: &Domain,
    load_vector: &[f64],
    dt: f64,
    algorithm: Algorithm,
) -> Result<(bool, f64, usize, bool), FeaError> {
    if domain.stamp != ctx.stamp
        || domain.nodes.len() != ctx.order.len()
        || domain.elements.len() != ctx.n_elements
        || domain.node_order() != ctx.order
        || !domain.elements.keys().eq(ctx.elem_tags.iter())
    {
        return Err(FeaError::bad_args(
            "TransientContext: model topology changed since new() — rebuild the context",
        ));
    }
    if !dt.is_finite() {
        return Err(FeaError::NonFinite(format!("transient: dt = {dt}")));
    }
    if dt <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "transient: dt must be > 0, got {dt}"
        )));
    }
    let (linear, tol, max_iter, modified) = match algorithm {
        Algorithm::Linear => (true, 0.0, 1usize, false),
        Algorithm::NewtonRaphson { tol, max_iter } => {
            if !tol.is_finite() {
                return Err(FeaError::NonFinite(format!("convergence tol = {tol}")));
            }
            if tol <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "convergence tol must be > 0, got {tol}"
                )));
            }
            if max_iter == 0 {
                return Err(FeaError::bad_args("max_iter must be >= 1"));
            }
            (false, tol, max_iter, false)
        }
        Algorithm::ModifiedNewton { tol, max_iter } => {
            if !tol.is_finite() {
                return Err(FeaError::NonFinite(format!("convergence tol = {tol}")));
            }
            if tol <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "convergence tol must be > 0, got {tol}"
                )));
            }
            if max_iter == 0 {
                return Err(FeaError::bad_args("max_iter must be >= 1"));
            }
            (false, tol, max_iter, true)
        }
        Algorithm::NewtonLineSearch { .. }
        | Algorithm::Broyden { .. }
        | Algorithm::BFGS { .. }
        | Algorithm::KrylovNewton { .. } => {
            return Err(FeaError::Unimplemented(
                "transient analysis supports algorithm Linear / NewtonRaphson / ModifiedNewton only (M7-04 algorithms are static-only)"
                    .to_string(),
            ))
        }
    };
    let ndof = ctx.order.len() * domain.ndf;
    if load_vector.len() != ndof {
        return Err(FeaError::bad_args(format!(
            "transient: load vector length {} != ndof {ndof}",
            load_vector.len()
        )));
    }
    if load_vector.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite("load vector".to_string()));
    }
    Ok((linear, tol, max_iter, modified))
}

/// 收集已提交状态到复用缓冲（全 dof，节点 tag 升序 × ndf）。
fn gather_committed_into(
    order: &[Tag],
    domain: &Domain,
    ndf: usize,
    ndof: usize,
    u_n: &mut Vec<f64>,
    v_n: &mut Vec<f64>,
    a_n: &mut Vec<f64>,
) -> Result<(), FeaError> {
    reset_zero(u_n, ndof);
    reset_zero(v_n, ndof);
    reset_zero(a_n, ndof);
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node(*tag)?;
        for d in 0..ndf {
            let g = i * ndf + d;
            u_n[g] = n.disp_commit[d];
            v_n[g] = n.vel_commit[d];
            a_n[g] = n.accel_commit[d];
        }
    }
    Ok(())
}

/// 复用缓冲重置为长度 `n` 的全零向量（容量保留）。
#[inline]
fn reset_zero(v: &mut Vec<f64>, n: usize) {
    v.clear();
    v.resize(n, 0.0);
}

/// 仅当长度不符时重置为全零（随后由装配函数覆盖写，长度正确时免重复清零）。
#[inline]
fn ensure_len(v: &mut Vec<f64>, n: usize) {
    if v.len() != n {
        v.clear();
        v.resize(n, 0.0);
    }
}

/// `trip × factor` 累加进 `out`（自由 dof 缩减）。
fn push_scaled(
    out: &mut Vec<(usize, usize, f64)>,
    src: &[(usize, usize, f64)],
    factor: f64,
    free_of: &[Option<usize>],
) {
    for (i, j, v) in src {
        if let (Some(a), Some(b)) = (free_of[*i], free_of[*j]) {
            out.push((a, b, factor * v));
        }
    }
}

/// 稀疏三元组乘向量写入复用缓冲：`y[i] = Σ_{(i,j,v)} v·x[j]`（重复项累加；不会自动补对称项）。
fn matvec_into(n: usize, trip: &[(usize, usize, f64)], x: &[f64], y: &mut Vec<f64>) {
    reset_zero(y, n);
    for &(i, j, v) in trip {
        y[i] += v * x[j];
    }
}

/// `C·x`（全 dof）= Rayleigh `αM·M x + βK·K_t x + βKinit·K_0 x + βKcomm·K_c x` + 模态阻尼
/// `C_modal·x`（M7-08；`C_modal = M Φ diag(2ζω) Φᵀ M`，`modal.c_trip` 全 dof 三元组），写入复用
/// 缓冲 `y`（`tmp` 为中间缓冲）。与 Rayleigh 与模态阻尼互斥（`Session` 保证，但这里二者独立
/// 累加：`modal` 为 `None` 时逐位保持既有 Rayleigh 结果）。
#[allow(clippy::too_many_arguments)]
fn damping_matvec_into(
    ndof: usize,
    damping: Rayleigh,
    modal: Option<&ModalDamping>,
    m_trip: &[(usize, usize, f64)],
    k_trip: &[(usize, usize, f64)],
    dk: DampingK,
    x: &[f64],
    y: &mut Vec<f64>,
    tmp: &mut Vec<f64>,
) -> Result<(), FeaError> {
    reset_zero(y, ndof);
    if damping.alpha_m != 0.0 {
        matvec_into(ndof, m_trip, x, tmp);
        for g in 0..ndof {
            y[g] += damping.alpha_m * tmp[g];
        }
    }
    if damping.beta_k != 0.0 {
        matvec_into(ndof, k_trip, x, tmp);
        for g in 0..ndof {
            y[g] += damping.beta_k * tmp[g];
        }
    }
    if damping.beta_k_init != 0.0 {
        let k0 = dk.k0.ok_or_else(|| {
            FeaError::Other("internal: betaKinit requires DampingK::k0".to_string())
        })?;
        matvec_into(ndof, k0, x, tmp);
        for g in 0..ndof {
            y[g] += damping.beta_k_init * tmp[g];
        }
    }
    if damping.beta_k_comm != 0.0 {
        let kc = dk.kc.ok_or_else(|| {
            FeaError::Other("internal: betaKcomm requires DampingK::kc".to_string())
        })?;
        matvec_into(ndof, kc, x, tmp);
        for g in 0..ndof {
            y[g] += damping.beta_k_comm * tmp[g];
        }
    }
    if let Some(md) = modal {
        if !md.c_trip.is_empty() {
            matvec_into(ndof, md.c_trip.as_slice(), x, tmp);
            for g in 0..ndof {
                y[g] += tmp[g];
            }
        }
    }
    Ok(())
}

/// 解 `K Δu = rhs` 写入复用缓冲 `du`（M3-08：`BandGeneral` 走带复用缓冲的带状 LU；
/// 其余解法器 / 带宽超限回退走 [`feajs_numerics::solve`]）。错误语义与 `solve` 相同。
#[allow(clippy::too_many_arguments)]
fn solve_into(
    solver: SolverKind,
    n: usize,
    trip: &[(usize, usize, f64)],
    rhs: &[f64],
    du: &mut Vec<f64>,
    band: &mut Vec<f64>,
    piv: &mut Vec<usize>,
) -> Result<(), FeaError> {
    if solver == SolverKind::BandGeneral {
        if !feajs_numerics::solve_banded_general_into(n, trip, rhs, band, piv, du)? {
            *du = feajs_numerics::solve(solver, n, trip, rhs)?;
        }
        Ok(())
    } else {
        *du = feajs_numerics::solve(solver, n, trip, rhs)?;
        Ok(())
    }
}

/// Newmark 族单步（Newmark / HHT / TRBDF2 的梯形步共用）。
///
/// `w` = n+1 项权重（Newmark/TR：`1`；HHT：`alpha`）；`w != 1` 时必须给出 `load_old`（`P_n`）
/// 与 `f_old`（`f_int(u_n)`）。`w = 1` 时二者忽略。`modal` = 模态阻尼（M7-08；与 Rayleigh 互斥，
/// 但残差/切线/反力按同位置累加：`C v` = Rayleigh + `C_modal v`，`K_eff` 并入 `w·a1·C_modal`）。
#[allow(clippy::too_many_arguments)]
fn newmark_family_inner(
    ctx: &mut TransientContext,
    domain: &mut Domain,
    load_new: &[f64],
    load_old: Option<&[f64]>,
    f_old: Option<&[f64]>,
    solver: SolverKind,
    dt: f64,
    gamma: f64,
    beta: f64,
    w: f64,
    damping: Rayleigh,
    modal: Option<&ModalDamping>,
    dk: DampingK,
    algorithm: Algorithm,
) -> Result<RunStats, FeaError> {
    let (linear, tol, max_iter, modified) = validate_common(ctx, domain, load_new, dt, algorithm)?;
    let _ = Newmark::new(gamma, beta)?;
    let _ = Rayleigh::new(
        damping.alpha_m,
        damping.beta_k,
        damping.beta_k_init,
        damping.beta_k_comm,
    )?;

    let ndf = domain.ndf;
    let nfree = ctx.nfree;
    let ndof = ctx.order.len() * ndf;
    let w0 = 1.0 - w;
    if w != 1.0 {
        let lo = load_old.ok_or_else(|| {
            FeaError::Other("internal: weighted step requires old load vector".to_string())
        })?;
        let fo = f_old.ok_or_else(|| {
            FeaError::Other("internal: weighted step requires old internal force".to_string())
        })?;
        if lo.len() != ndof || lo.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite("old load vector".to_string()));
        }
        if fo.len() != ndof {
            return Err(FeaError::bad_args(format!(
                "transient: old internal force length {} != ndof {ndof}",
                fo.len()
            )));
        }
    }
    let (am, bk) = (damping.alpha_m, damping.beta_k);

    let a0 = 1.0 / (beta * dt * dt);
    let a1 = gamma / (beta * dt);
    let a2 = 1.0 / (beta * dt);
    let a3 = 1.0 / (2.0 * beta) - 1.0;
    let c_v = 1.0 - gamma / beta;
    let c_a = dt * (1.0 - gamma / (2.0 * beta));

    let TransientContext {
        order,
        free_of,
        m_trip,
        elem_offsets,
        elem_gmap,
        scratch,
        ..
    } = ctx;
    let Scratch {
        u_n,
        v_n,
        a_n,
        u,
        acc,
        vel,
        wv,
        f_int,
        k_trip,
        trip,
        rhs,
        cv,
        ma,
        tmp,
        du,
        solver_band,
        solver_piv,
        ..
    } = scratch;
    gather_committed_into(order, domain, ndf, ndof, u_n, v_n, a_n)?;

    // ---- 迭代（未知量 = u_{n+1}；局部 trial 位移 `u` 初值 = u_n，每迭代 `u += Δu` 并写回节点） ----
    let mut iterations = 0usize;
    let mut last_norm: f64;
    let mut converged = false;
    let mut k_first: Option<Vec<(usize, usize, f64)>> = None;
    reset_zero(u, ndof);
    u.copy_from_slice(u_n);
    reset_zero(acc, ndof);
    reset_zero(vel, ndof);

    loop {
        // 由 u 得到 a, v
        for g in 0..ndof {
            let du = u[g] - u_n[g];
            acc[g] = a0 * du - a2 * v_n[g] - a3 * a_n[g];
            vel[g] = a1 * du + c_v * v_n[g] + c_a * a_n[g];
        }
        // 非 modified（或 modified 首次迭代）：单遍装配 K + f_int（`update`→`tangent_stiff`→
        // `resisting_force` 每单元一次，M3-04）；ModifiedNewton 复用旧切线时仅装配内力（M3-08 走
        // 预计算 dof 映射 + 复用缓冲）
        ensure_len(f_int, ndof);
        if modified {
            match &k_first {
                Some(k) => {
                    k_trip.clear();
                    k_trip.extend_from_slice(k);
                    assemble_internal_force_map(
                        domain,
                        elem_offsets.as_slice(),
                        elem_gmap.as_slice(),
                        true,
                        f_int.as_mut_slice(),
                    )?;
                }
                None => {
                    assemble_tangent_and_resisting_map(
                        domain,
                        elem_offsets.as_slice(),
                        elem_gmap.as_slice(),
                        f_int.as_mut_slice(),
                        k_trip,
                    )?;
                    k_first = Some(k_trip.clone());
                }
            }
        } else {
            assemble_tangent_and_resisting_map(
                domain,
                elem_offsets.as_slice(),
                elem_gmap.as_slice(),
                f_int.as_mut_slice(),
                k_trip,
            )?;
        }

        // 阻尼速度：Newmark/TR `w = 1` → vel；HHT → alpha·vel + (1−alpha)·v_n
        if w == 1.0 {
            damping_matvec_into(
                ndof,
                damping,
                modal,
                m_trip.as_slice(),
                k_trip.as_slice(),
                dk,
                vel.as_slice(),
                cv,
                tmp,
            )?;
        } else {
            reset_zero(wv, ndof);
            for g in 0..ndof {
                wv[g] = w * vel[g] + w0 * v_n[g];
            }
            damping_matvec_into(
                ndof,
                damping,
                modal,
                m_trip.as_slice(),
                k_trip.as_slice(),
                dk,
                wv.as_slice(),
                cv,
                tmp,
            )?;
        }
        matvec_into(ndof, m_trip.as_slice(), acc.as_slice(), ma);

        // 残差（自由 dof）
        reset_zero(rhs, nfree);
        for g in 0..ndof {
            if let Some(f) = free_of[g] {
                let (p_g, fint_g) = if w == 1.0 {
                    (load_new[g], f_int[g])
                } else {
                    (
                        w * load_new[g] + w0 * load_old.unwrap()[g],
                        w * f_int[g] + w0 * f_old.unwrap()[g],
                    )
                };
                rhs[f] = p_g - (ma[g] + cv[g] + fint_g);
            }
        }

        // K_eff = w·(1 + a1·βK)·K_t + w·a1·βKinit·K_0 + w·a1·βKcomm·K_c + (a0 + w·a1·αM)·M + w·a1·C_modal
        let ck = w * (1.0 + a1 * bk);
        let ck0 = w * a1 * damping.beta_k_init;
        let ckc = w * a1 * damping.beta_k_comm;
        let cm = a0 + w * a1 * am;
        trip.clear();
        trip.reserve(k_trip.len() + m_trip.len() + modal.map_or(0, |md| md.c_trip.len()));
        push_scaled(trip, k_trip.as_slice(), ck, free_of.as_slice());
        if ck0 != 0.0 {
            if let Some(k0) = dk.k0 {
                push_scaled(trip, k0, ck0, free_of.as_slice());
            }
        }
        if ckc != 0.0 {
            if let Some(kc) = dk.kc {
                push_scaled(trip, kc, ckc, free_of.as_slice());
            }
        }
        push_scaled(trip, m_trip.as_slice(), cm, free_of.as_slice());
        if let Some(md) = modal {
            // 模态阻尼切线项：w·a1·C_modal（C_modal 为全 dof 索引三元组，自由 dof 条目）
            push_scaled(trip, md.c_trip.as_slice(), w * a1, free_of.as_slice());
        }

        solve_into(
            solver,
            nfree,
            trip.as_slice(),
            rhs.as_slice(),
            du,
            solver_band,
            solver_piv,
        )?;

        // u += Δu（自由 dof），并把 trial 位移写回节点（元素 `update` 读 `node.disp`）
        let mut norm2 = 0.0f64;
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node_mut(*tag)?;
            for (d, disp) in n.disp.iter_mut().enumerate() {
                let g = i * ndf + d;
                if let Some(f) = free_of[g] {
                    u[g] += du[f];
                    norm2 += du[f] * du[f];
                    *disp = u[g];
                }
            }
        }
        iterations += 1;
        last_norm = norm2.sqrt();

        if linear || last_norm < tol {
            converged = true;
            break;
        }
        if iterations >= max_iter {
            break;
        }
    }

    if !converged {
        return Err(FeaError::Convergence {
            iter: iterations,
            norm: last_norm,
            test: "NormDispIncr",
        });
    }

    // ---- 收尾：由最终 u 写 vel / accel 到节点；反力；提交 ----
    for g in 0..ndof {
        let du = u[g] - u_n[g];
        acc[g] = a0 * du - a2 * v_n[g] - a3 * a_n[g];
        vel[g] = a1 * du + c_v * v_n[g] + c_a * a_n[g];
    }
    // 反力（最终状态的物理残差）：R = f_int + M a + C v − P_{n+1}。
    // 任何 K 项（βK / βKinit / βKcomm）非 0 时先装配切线（内部 update 刷新最终 u 下单元状态）。
    // 反力里的 `C v` 项：`αM ≠ 0` 或任一 `βK* ≠ 0` 或模态阻尼（M7-08）都需计入（旧 Newmark 语义：
    // αM 项一直参与）
    let need_damp = am != 0.0
        || bk != 0.0
        || damping.beta_k_init != 0.0
        || damping.beta_k_comm != 0.0
        || modal.is_some();
    let k_final = if bk != 0.0 {
        Some(assemble_tangent(domain)?)
    } else {
        None
    };
    ensure_len(f_int, ndof);
    assemble_internal_force_map(
        domain,
        elem_offsets.as_slice(),
        elem_gmap.as_slice(),
        k_final.is_none(),
        f_int.as_mut_slice(),
    )?;
    if need_damp {
        let kt: &[(usize, usize, f64)] = match &k_final {
            Some(k) => k.as_slice(),
            None => &[],
        };
        damping_matvec_into(
            ndof,
            damping,
            modal,
            m_trip.as_slice(),
            kt,
            dk,
            vel.as_slice(),
            cv,
            tmp,
        )?;
    } else {
        reset_zero(cv, ndof);
    }
    matvec_into(ndof, m_trip.as_slice(), acc.as_slice(), ma);
    // 一次遍历写回最终 vel / accel 与 reaction（M3-08：合并两遍节点查找）
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for d in 0..ndf {
            let g = i * ndf + d;
            n.vel[d] = vel[g];
            n.accel[d] = acc[g];
            n.reaction[d] = f_int[g] + ma[g] + cv[g] - load_new[g];
        }
    }
    domain.commit_state()?;

    Ok(RunStats {
        steps: 1,
        iterations: vec![iterations],
        norms: vec![last_norm],
        time: 0.0,
    })
}

/// TRBDF2 的 BDF2 三步格式单步（见模块文档）：`prev_u` / `prev_v` = `n−1` 状态（全 dof）。
/// `modal` = 模态阻尼（M7-08）：`C v`（残差/反力/首步 `a_0`）与 `K_eff` 的 `k_h·C_modal` 同 Rayleigh 位置。
#[allow(clippy::too_many_arguments)]
fn bdf2_inner(
    ctx: &mut TransientContext,
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
    dt: f64,
    damping: Rayleigh,
    modal: Option<&ModalDamping>,
    dk: DampingK,
    prev_u: &[f64],
    prev_v: &[f64],
    algorithm: Algorithm,
) -> Result<RunStats, FeaError> {
    let (linear, tol, max_iter, modified) =
        validate_common(ctx, domain, load_vector, dt, algorithm)?;
    let _ = Rayleigh::new(
        damping.alpha_m,
        damping.beta_k,
        damping.beta_k_init,
        damping.beta_k_comm,
    )?;
    let ndf = domain.ndf;
    let nfree = ctx.nfree;
    let ndof = ctx.order.len() * ndf;
    if prev_u.len() != ndof || prev_v.len() != ndof {
        return Err(FeaError::bad_args(format!(
            "TRBDF2: previous state length {} / {} != ndof {ndof}",
            prev_u.len(),
            prev_v.len()
        )));
    }
    if prev_u.iter().any(|v| !v.is_finite()) || prev_v.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite("TRBDF2: previous state".to_string()));
    }
    let (am, bk) = (damping.alpha_m, damping.beta_k);
    let k_h = 1.5 / dt; // v = k_h (u − u_p); a = k_h (v − v_p)

    let TransientContext {
        order,
        free_of,
        m_trip,
        elem_offsets,
        elem_gmap,
        scratch,
        ..
    } = ctx;
    let Scratch {
        u_n,
        v_n,
        a_n,
        u,
        acc,
        vel,
        upred,
        vpred,
        f_int,
        k_trip,
        trip,
        rhs,
        cv,
        ma,
        tmp,
        du,
        solver_band,
        solver_piv,
        ..
    } = scratch;
    gather_committed_into(order, domain, ndf, ndof, u_n, v_n, a_n)?;
    reset_zero(upred, ndof);
    reset_zero(vpred, ndof);
    for g in 0..ndof {
        upred[g] = (4.0 * u_n[g] - prev_u[g]) / 3.0;
        vpred[g] = (4.0 * v_n[g] - prev_v[g]) / 3.0;
    }

    let mut iterations = 0usize;
    let mut last_norm: f64;
    let mut converged = false;
    let mut k_first: Option<Vec<(usize, usize, f64)>> = None;
    reset_zero(u, ndof);
    u.copy_from_slice(u_n);
    reset_zero(vel, ndof);
    reset_zero(acc, ndof);

    loop {
        for g in 0..ndof {
            vel[g] = k_h * (u[g] - upred[g]);
            acc[g] = k_h * (vel[g] - vpred[g]);
        }
        ensure_len(f_int, ndof);
        if modified {
            match &k_first {
                Some(k) => {
                    k_trip.clear();
                    k_trip.extend_from_slice(k);
                    assemble_internal_force_map(
                        domain,
                        elem_offsets.as_slice(),
                        elem_gmap.as_slice(),
                        true,
                        f_int.as_mut_slice(),
                    )?;
                }
                None => {
                    assemble_tangent_and_resisting_map(
                        domain,
                        elem_offsets.as_slice(),
                        elem_gmap.as_slice(),
                        f_int.as_mut_slice(),
                        k_trip,
                    )?;
                    k_first = Some(k_trip.clone());
                }
            }
        } else {
            assemble_tangent_and_resisting_map(
                domain,
                elem_offsets.as_slice(),
                elem_gmap.as_slice(),
                f_int.as_mut_slice(),
                k_trip,
            )?;
        }
        damping_matvec_into(
            ndof,
            damping,
            modal,
            m_trip.as_slice(),
            k_trip.as_slice(),
            dk,
            vel.as_slice(),
            cv,
            tmp,
        )?;
        matvec_into(ndof, m_trip.as_slice(), acc.as_slice(), ma);
        reset_zero(rhs, nfree);
        for g in 0..ndof {
            if let Some(f) = free_of[g] {
                rhs[f] = load_vector[g] - (ma[g] + cv[g] + f_int[g]);
            }
        }
        // K_eff = (1 + k_h·βK)·K_t + k_h·βKinit·K_0 + k_h·βKcomm·K_c + (k_h² + k_h·αM)·M + k_h·C_modal
        let ck = 1.0 + k_h * bk;
        let ck0 = k_h * damping.beta_k_init;
        let ckc = k_h * damping.beta_k_comm;
        let cm = k_h * k_h + k_h * am;
        trip.clear();
        trip.reserve(k_trip.len() + m_trip.len() + modal.map_or(0, |md| md.c_trip.len()));
        push_scaled(trip, k_trip.as_slice(), ck, free_of.as_slice());
        if ck0 != 0.0 {
            if let Some(k0) = dk.k0 {
                push_scaled(trip, k0, ck0, free_of.as_slice());
            }
        }
        if ckc != 0.0 {
            if let Some(kc) = dk.kc {
                push_scaled(trip, kc, ckc, free_of.as_slice());
            }
        }
        push_scaled(trip, m_trip.as_slice(), cm, free_of.as_slice());
        if let Some(md) = modal {
            // 模态阻尼切线项：k_h·C_modal（v = k_h(u − u_p)）
            push_scaled(trip, md.c_trip.as_slice(), k_h, free_of.as_slice());
        }

        solve_into(
            solver,
            nfree,
            trip.as_slice(),
            rhs.as_slice(),
            du,
            solver_band,
            solver_piv,
        )?;
        let mut norm2 = 0.0f64;
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node_mut(*tag)?;
            for (d, disp) in n.disp.iter_mut().enumerate() {
                let g = i * ndf + d;
                if let Some(f) = free_of[g] {
                    u[g] += du[f];
                    norm2 += du[f] * du[f];
                    *disp = u[g];
                }
            }
        }
        iterations += 1;
        last_norm = norm2.sqrt();
        if linear || last_norm < tol {
            converged = true;
            break;
        }
        if iterations >= max_iter {
            break;
        }
    }

    if !converged {
        return Err(FeaError::Convergence {
            iter: iterations,
            norm: last_norm,
            test: "NormDispIncr",
        });
    }

    for g in 0..ndof {
        vel[g] = k_h * (u[g] - upred[g]);
        acc[g] = k_h * (vel[g] - vpred[g]);
    }
    // 反力里的 `C v` 项：`αM ≠ 0` 或任一 `βK* ≠ 0` 或模态阻尼（M7-08）都需计入（旧 Newmark 语义：
    // αM 项一直参与）
    let need_damp = am != 0.0
        || bk != 0.0
        || damping.beta_k_init != 0.0
        || damping.beta_k_comm != 0.0
        || modal.is_some();
    let k_final = if bk != 0.0 {
        Some(assemble_tangent(domain)?)
    } else {
        None
    };
    ensure_len(f_int, ndof);
    assemble_internal_force_map(
        domain,
        elem_offsets.as_slice(),
        elem_gmap.as_slice(),
        k_final.is_none(),
        f_int.as_mut_slice(),
    )?;
    if need_damp {
        let kt: &[(usize, usize, f64)] = match &k_final {
            Some(k) => k.as_slice(),
            None => &[],
        };
        damping_matvec_into(
            ndof,
            damping,
            modal,
            m_trip.as_slice(),
            kt,
            dk,
            vel.as_slice(),
            cv,
            tmp,
        )?;
    } else {
        reset_zero(cv, ndof);
    }
    matvec_into(ndof, m_trip.as_slice(), acc.as_slice(), ma);
    // 一次遍历写回最终 vel / accel 与 reaction（M3-08：合并两遍节点查找）
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for d in 0..ndf {
            let g = i * ndf + d;
            n.vel[d] = vel[g];
            n.accel[d] = acc[g];
            n.reaction[d] = f_int[g] + ma[g] + cv[g] - load_vector[g];
        }
    }
    domain.commit_state()?;

    Ok(RunStats {
        steps: 1,
        iterations: vec![iterations],
        norms: vec![last_norm],
        time: 0.0,
    })
}

/// Generalized-α 单步（M7-05；Chung–Hulbert 1993）：`load_new = P(t_{n+1})`、`load_old = P(t_n)`。
///
/// 方程：`M a_{n+1−αm} + C v_{n+1−αf} + f_int(u_{n+1−αf}) = (1−α_f)P_{n+1} + α_f P_n`，
/// `a_{n+1−αm} = (1−α_m)a_{n+1} + α_m a_n`、`v_{n+1−αf} = (1−α_f)v_{n+1} + α_f v_n`、
/// `u_{n+1−αf} = (1−α_f)u_{n+1} + α_f u_n`；Newmark 运动学（`γ, β` 来自参数集）。
/// `K_eff = (1−α_m)/(βdt²)·M + (1−α_f)·γ/(βdt)·C + (1−α_f)·K_t`（`C` 含 Rayleigh 4 项与模态阻尼
/// `C_modal`（M7-08），当前 `K_t` 取 `u_{n+1−αf}` 处切线）。`t_old == 0` 首步按 t=0 平衡确定初始加速度
/// `a_0 = M⁻¹(P_0 − C v_0 − f_int(u_0))`（含 `C_modal v_0`）。收敛后以最终状态物理残差写反力
/// `R = f_int(u_{n+1}) + M a_{n+1} + C v_{n+1} − P_{n+1}` 并提交。
#[allow(clippy::too_many_arguments)]
fn generalized_alpha_inner(
    ctx: &mut TransientContext,
    domain: &mut Domain,
    load_new: &[f64],
    load_old: &[f64],
    solver: SolverKind,
    dt: f64,
    t_old: f64,
    ga: GeneralizedAlpha,
    damping: Rayleigh,
    modal: Option<&ModalDamping>,
    dk: DampingK,
    algorithm: Algorithm,
) -> Result<RunStats, FeaError> {
    let (linear, tol, max_iter, modified) = validate_common(ctx, domain, load_new, dt, algorithm)?;
    ga.validate()?;
    let _ = Rayleigh::new(
        damping.alpha_m,
        damping.beta_k,
        damping.beta_k_init,
        damping.beta_k_comm,
    )?;
    let ndf = domain.ndf;
    let nfree = ctx.nfree;
    let ndof = ctx.order.len() * ndf;
    if load_old.len() != ndof {
        return Err(FeaError::bad_args(format!(
            "generalizedAlpha: old load vector length {} != ndof {ndof}",
            load_old.len()
        )));
    }
    if load_old.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite(
            "generalizedAlpha: old load vector".to_string(),
        ));
    }
    let (am, af) = (ga.alpha_m, ga.alpha_f);
    let wm = 1.0 - am;
    let wf = 1.0 - af;
    let (alm, bkk) = (damping.alpha_m, damping.beta_k);

    let a0 = 1.0 / (ga.beta * dt * dt);
    let a1 = ga.gamma / (ga.beta * dt);
    let a2 = 1.0 / (ga.beta * dt);
    let a3 = 1.0 / (2.0 * ga.beta) - 1.0;
    let c_v = 1.0 - ga.gamma / ga.beta;
    let c_a = dt * (1.0 - ga.gamma / (2.0 * ga.beta));

    let TransientContext {
        order,
        free_of,
        m_trip,
        elem_offsets,
        elem_gmap,
        scratch,
        ..
    } = ctx;
    let Scratch {
        u_n,
        v_n,
        a_n,
        u,
        acc,
        vel,
        wv,
        vpred,
        f_int,
        k_trip,
        trip,
        rhs,
        cv,
        ma,
        tmp,
        du,
        solver_band,
        solver_piv,
        ..
    } = scratch;
    gather_committed_into(order, domain, ndf, ndof, u_n, v_n, a_n)?;

    // 首步（t_old == 0）：由 t=0 平衡确定初始加速度 a_0 = M⁻¹(P_0 − C v_0 − f_int(u_0))，
    // 用于运动学与 α_m 加权（避免初始不平衡残差以 (−1)^n 持续振荡；续算 t_old > 0 直接用已存 a_n）。
    // M7-05 审查修订：仅在有质量自由 dof 子空间求解；零质量自由 dof（例如单元无质量且节点未给
    // 转动惯量的梁节点 rz）取 a_0 = 0（与 Newmark 允许零质量自由 dof 的行为对齐；M 在非零质量
    // 子空间可逆即可）。若缩减系统仍奇异 → 清晰 badArgs。
    if t_old == 0.0 && nfree > 0 {
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node_mut(*tag)?;
            for d in 0..ndf {
                n.disp[d] = u_n[i * ndf + d];
            }
        }
        ensure_len(f_int, ndof);
        assemble_tangent_and_resisting_map(
            domain,
            elem_offsets.as_slice(),
            elem_gmap.as_slice(),
            f_int.as_mut_slice(),
            k_trip,
        )?;
        damping_matvec_into(
            ndof,
            damping,
            modal,
            m_trip.as_slice(),
            k_trip.as_slice(),
            dk,
            v_n.as_slice(),
            cv,
            tmp,
        )?;
        let mut has_mass = vec![false; ndof];
        for &(i, j, v) in m_trip.iter() {
            if v != 0.0 {
                if i < ndof {
                    has_mass[i] = true;
                }
                if j < ndof {
                    has_mass[j] = true;
                }
            }
        }
        let mut active: Vec<usize> = Vec::with_capacity(nfree);
        let mut active_index: Vec<usize> = vec![usize::MAX; ndof];
        for g in 0..ndof {
            if free_of[g].is_some() && has_mass[g] {
                active_index[g] = active.len();
                active.push(g);
            }
        }
        let n_act = active.len();
        reset_zero(rhs, n_act);
        for (k, &g) in active.iter().enumerate() {
            rhs[k] = load_old[g] - f_int[g] - cv[g];
        }
        reset_zero(a_n, ndof);
        if n_act > 0 {
            trip.clear();
            trip.reserve(m_trip.len());
            for &(i, j, v) in m_trip.iter() {
                if v == 0.0 || i >= ndof || j >= ndof {
                    continue;
                }
                let (mi, mj) = (active_index[i], active_index[j]);
                if mi != usize::MAX && mj != usize::MAX {
                    trip.push((mi, mj, v));
                }
            }
            solve_into(
                solver,
                n_act,
                trip.as_slice(),
                rhs.as_slice(),
                du,
                solver_band,
                solver_piv,
            )
            .map_err(|e| match e {
                FeaError::Singular { .. } => FeaError::bad_args(
                    "GeneralizedAlpha: initial acceleration a0 = M^-1(P0 - C v0 - f_int(u0)) solve is singular on mass-bearing free dofs (check mass matrix rank / supply consistent or lumped mass)".to_string(),
                ),
                other => other,
            })?;
        }
        for (k, &g) in active.iter().enumerate() {
            a_n[g] = du[k];
        }
    }

    // ---- 迭代（未知量 = u_{n+1}；初值 u_n；每迭代在 u_{n+1−αf} 装配切线/内力）----
    let mut iterations = 0usize;
    let mut last_norm: f64;
    let mut converged = false;
    let mut k_first: Option<Vec<(usize, usize, f64)>> = None;
    reset_zero(u, ndof);
    u.copy_from_slice(u_n);
    reset_zero(acc, ndof);
    reset_zero(vel, ndof);
    reset_zero(wv, ndof);
    reset_zero(vpred, ndof);
    ensure_len(f_int, ndof);

    loop {
        // 由 u 得到 a_{n+1}, v_{n+1}
        for g in 0..ndof {
            let du = u[g] - u_n[g];
            acc[g] = a0 * du - a2 * v_n[g] - a3 * a_n[g];
            vel[g] = a1 * du + c_v * v_n[g] + c_a * a_n[g];
        }
        // 加权加速度（vpred 复用为 wa）与加权速度
        for g in 0..ndof {
            vpred[g] = wm * acc[g] + am * a_n[g];
            wv[g] = wf * vel[g] + af * v_n[g];
        }
        // 加权位移 u_{n+1−αf} 写入节点（元素 update 读 node.disp）
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node_mut(*tag)?;
            for (d, disp) in n.disp.iter_mut().enumerate().take(ndf) {
                let g = i * ndf + d;
                if free_of[g].is_some() {
                    *disp = wf * u[g] + af * u_n[g];
                }
            }
        }
        if modified {
            match &k_first {
                Some(k) => {
                    k_trip.clear();
                    k_trip.extend_from_slice(k);
                    assemble_internal_force_map(
                        domain,
                        elem_offsets.as_slice(),
                        elem_gmap.as_slice(),
                        true,
                        f_int.as_mut_slice(),
                    )?;
                }
                None => {
                    assemble_tangent_and_resisting_map(
                        domain,
                        elem_offsets.as_slice(),
                        elem_gmap.as_slice(),
                        f_int.as_mut_slice(),
                        k_trip,
                    )?;
                    k_first = Some(k_trip.clone());
                }
            }
        } else {
            assemble_tangent_and_resisting_map(
                domain,
                elem_offsets.as_slice(),
                elem_gmap.as_slice(),
                f_int.as_mut_slice(),
                k_trip,
            )?;
        }
        damping_matvec_into(
            ndof,
            damping,
            modal,
            m_trip.as_slice(),
            k_trip.as_slice(),
            dk,
            wv.as_slice(),
            cv,
            tmp,
        )?;
        matvec_into(ndof, m_trip.as_slice(), vpred.as_slice(), ma);

        // 残差（自由 dof）：(1−α_f)P_{n+1} + α_f P_n − (M a_w + C v_w + f_int(u_w))
        reset_zero(rhs, nfree);
        for g in 0..ndof {
            if let Some(f) = free_of[g] {
                let p_w = wf * load_new[g] + af * load_old[g];
                rhs[f] = p_w - (ma[g] + cv[g] + f_int[g]);
            }
        }

        // K_eff = (1−α_m)·a0·M + (1−α_f)·[ (1 + a1·βK)K_t + a1·βKinit·K_0 + a1·βKcomm·K_c + a1·αM·M + a1·C_modal ]
        let ck = wf * (1.0 + a1 * bkk);
        let ck0 = wf * a1 * damping.beta_k_init;
        let ckc = wf * a1 * damping.beta_k_comm;
        let cm = wm * a0 + wf * a1 * alm;
        trip.clear();
        trip.reserve(k_trip.len() + m_trip.len() + modal.map_or(0, |md| md.c_trip.len()));
        push_scaled(trip, k_trip.as_slice(), ck, free_of.as_slice());
        if ck0 != 0.0 {
            if let Some(k0) = dk.k0 {
                push_scaled(trip, k0, ck0, free_of.as_slice());
            }
        }
        if ckc != 0.0 {
            if let Some(kc) = dk.kc {
                push_scaled(trip, kc, ckc, free_of.as_slice());
            }
        }
        push_scaled(trip, m_trip.as_slice(), cm, free_of.as_slice());
        if let Some(md) = modal {
            // 模态阻尼切线项：(1−α_f)·a1·C_modal（v_{n+1−α_f} 的加权速度）
            push_scaled(trip, md.c_trip.as_slice(), wf * a1, free_of.as_slice());
        }

        solve_into(
            solver,
            nfree,
            trip.as_slice(),
            rhs.as_slice(),
            du,
            solver_band,
            solver_piv,
        )?;

        let mut norm2 = 0.0f64;
        for g in 0..ndof {
            if let Some(f) = free_of[g] {
                u[g] += du[f];
                norm2 += du[f] * du[f];
            }
        }
        iterations += 1;
        last_norm = norm2.sqrt();
        if linear || last_norm < tol {
            converged = true;
            break;
        }
        if iterations >= max_iter {
            break;
        }
    }

    if !converged {
        return Err(FeaError::Convergence {
            iter: iterations,
            norm: last_norm,
            test: "NormDispIncr",
        });
    }

    // ---- 收尾：最终 u_{n+1} 的运动学、反力（n+1 物理残差）与提交 ----
    for g in 0..ndof {
        let du = u[g] - u_n[g];
        acc[g] = a0 * du - a2 * v_n[g] - a3 * a_n[g];
        vel[g] = a1 * du + c_v * v_n[g] + c_a * a_n[g];
    }
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for d in 0..ndf {
            n.disp[d] = u[i * ndf + d];
        }
    }
    let need_damp = alm != 0.0
        || bkk != 0.0
        || damping.beta_k_init != 0.0
        || damping.beta_k_comm != 0.0
        || modal.is_some();
    let k_final = if bkk != 0.0 {
        Some(assemble_tangent(domain)?)
    } else {
        None
    };
    ensure_len(f_int, ndof);
    assemble_internal_force_map(
        domain,
        elem_offsets.as_slice(),
        elem_gmap.as_slice(),
        k_final.is_none(),
        f_int.as_mut_slice(),
    )?;
    if need_damp {
        let kt: &[(usize, usize, f64)] = match &k_final {
            Some(k) => k.as_slice(),
            None => &[],
        };
        damping_matvec_into(
            ndof,
            damping,
            modal,
            m_trip.as_slice(),
            kt,
            dk,
            vel.as_slice(),
            cv,
            tmp,
        )?;
    } else {
        reset_zero(cv, ndof);
    }
    matvec_into(ndof, m_trip.as_slice(), acc.as_slice(), ma);
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for d in 0..ndf {
            let g = i * ndf + d;
            n.vel[d] = vel[g];
            n.accel[d] = acc[g];
            n.reaction[d] = f_int[g] + ma[g] + cv[g] - load_new[g];
        }
    }
    domain.commit_state()?;

    Ok(RunStats {
        steps: 1,
        iterations: vec![iterations],
        norms: vec![last_norm],
        time: 0.0,
    })
}

/// ExplicitDifference 单步（M7-05；中心差分显式）：`load_new = P(t_{n+1})`、`load_old = P(t_n)`。
///
/// `a_n = M⁻¹(P_n − f_int(u_n) − C v_n)`（`C = αM·M`）；Taylor 起步
/// `u_{n−1} = u_n − dt v_n + 0.5 dt² a_n`；中心差分
/// `u_{n+1} = 2u_n − u_{n−1} + dt² a_n`；`t_{n+1}` 平衡（`C = αM M` 对角 → 标量除法）：
/// `A_{n+1} = M⁻¹(P_{n+1} − f_int(u_{n+1}))`、`v_{n+1} = (v_n + 0.5dt(a_n + A_{n+1}))/(1 + 0.5αM·dt)`、
/// `a_{n+1} = A_{n+1} − αM v_{n+1}`。反力 `R = f_int + M a + C v − P_{n+1}`；`iterations=[1]`、`norms=[0]`。
/// 无跨步历史：`u_{n−1}` 每次由 Taylor 重建（与携带历史代数等价），快照续算即时一致。
/// `modal = Some(..)` → `badArgs`（M7-08：显式中心差分仅支持 Rayleigh `alphaM` 质量比例阻尼，
/// 不支持模态阻尼 `C_modal`）。
#[allow(clippy::too_many_arguments)]
fn explicit_difference_inner(
    ctx: &mut TransientContext,
    domain: &mut Domain,
    load_new: &[f64],
    load_old: &[f64],
    dt: f64,
    damping: Rayleigh,
    modal: Option<&ModalDamping>,
    algorithm: Algorithm,
) -> Result<RunStats, FeaError> {
    if modal.is_some() {
        return Err(FeaError::bad_args(
            "ExplicitDifference does not support modal damping (use Newmark / HHT / TRBDF2 / GeneralizedAlpha, or clearModalDamping)",
        ));
    }
    let _ = validate_common(ctx, domain, load_new, dt, algorithm)?;
    let ndf = domain.ndf;
    let ndof = ctx.order.len() * ndf;
    if load_old.len() != ndof {
        return Err(FeaError::bad_args(format!(
            "explicitDifference: old load vector length {} != ndof {ndof}",
            load_old.len()
        )));
    }
    if load_old.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite(
            "explicitDifference: old load vector".to_string(),
        ));
    }
    let inv_m = ctx.explicit_diagonal_inv_mass(ndf, damping)?;
    let alpha_m = damping.alpha_m;
    let dt2 = dt * dt;
    let half_dt2 = 0.5 * dt2;
    let denom = 1.0 + 0.5 * alpha_m * dt;

    let TransientContext {
        order,
        free_of,
        m_trip,
        elem_offsets,
        elem_gmap,
        scratch,
        ..
    } = ctx;
    let Scratch {
        u_n,
        v_n,
        a_n,
        u,
        acc,
        vel,
        upred,
        f_int,
        cv,
        ma,
        tmp,
        ..
    } = scratch;
    gather_committed_into(order, domain, ndf, ndof, u_n, v_n, a_n)?;

    // 写 u_n 到 trial 位移并装配 f_int(u_n)（固定 dof 位移不变）
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for (d, disp) in n.disp.iter_mut().enumerate().take(ndf) {
            let g = i * ndf + d;
            if free_of[g].is_some() {
                *disp = u_n[g];
            }
        }
    }
    ensure_len(f_int, ndof);
    assemble_internal_force_map(
        domain,
        elem_offsets.as_slice(),
        elem_gmap.as_slice(),
        true,
        f_int.as_mut_slice(),
    )?;

    // a_n = M⁻¹(P_n − f_int(u_n)) − αM v_n（自由 dof）；固定 dof 保留已存 a_n
    reset_zero(acc, ndof);
    for g in 0..ndof {
        if free_of[g].is_some() {
            acc[g] = inv_m[g] * (load_old[g] - f_int[g]) - alpha_m * v_n[g];
        } else {
            acc[g] = a_n[g];
        }
    }
    // Taylor 起步 u_{n−1} = u_n − dt v_n + 0.5 dt² a_n；中心差分 u_{n+1} = 2u_n − u_{n−1} + dt² a_n
    reset_zero(upred, ndof);
    reset_zero(u, ndof);
    for g in 0..ndof {
        if free_of[g].is_some() {
            upred[g] = u_n[g] - dt * v_n[g] + half_dt2 * acc[g];
            u[g] = 2.0 * u_n[g] - upred[g] + dt2 * acc[g];
            if !u[g].is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "ExplicitDifference: displacement at free dof {g} became non-finite (dt = {dt}); explicit scheme is conditionally stable (dt < 2/ω_max)"
                )));
            }
        } else {
            upred[g] = u_n[g];
            u[g] = u_n[g];
        }
    }
    // 写 u_{n+1} 并装配 f_int(u_{n+1})
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for d in 0..ndf {
            n.disp[d] = u[i * ndf + d];
        }
    }
    ensure_len(f_int, ndof);
    assemble_internal_force_map(
        domain,
        elem_offsets.as_slice(),
        elem_gmap.as_slice(),
        true,
        f_int.as_mut_slice(),
    )?;

    // t_{n+1} 平衡：A_{n+1} = M⁻¹(P_{n+1} − f_int(u_{n+1}))；
    // v_{n+1} = (v_n + 0.5 dt (a_n + A_{n+1}))/(1 + 0.5 αM dt)；a_{n+1} = A_{n+1} − αM v_{n+1}
    reset_zero(vel, ndof);
    for g in 0..ndof {
        if free_of[g].is_some() {
            let a_new = inv_m[g] * (load_new[g] - f_int[g]);
            let v_new = (v_n[g] + 0.5 * dt * (acc[g] + a_new)) / denom;
            let acc_new = a_new - alpha_m * v_new;
            if !v_new.is_finite() || !acc_new.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "ExplicitDifference: velocity/acceleration at free dof {g} became non-finite (dt = {dt}); explicit scheme is conditionally stable (dt < 2/ω_max)"
                )));
            }
            vel[g] = v_new;
            acc[g] = acc_new;
        } else {
            vel[g] = v_n[g];
            acc[g] = a_n[g];
        }
    }

    // 反力：R = f_int(u_{n+1}) + M a_{n+1} + C v_{n+1} − P_{n+1}（自由 dof ≈ 0；固定 dof = f_int − P）
    matvec_into(ndof, m_trip.as_slice(), acc.as_slice(), ma);
    reset_zero(cv, ndof);
    if alpha_m != 0.0 {
        matvec_into(ndof, m_trip.as_slice(), vel.as_slice(), tmp);
        for g in 0..ndof {
            cv[g] = alpha_m * tmp[g];
        }
    }
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for d in 0..ndf {
            let g = i * ndf + d;
            n.vel[d] = vel[g];
            n.accel[d] = acc[g];
            n.reaction[d] = f_int[g] + ma[g] + cv[g] - load_new[g];
        }
    }
    domain.commit_state()?;

    Ok(RunStats {
        steps: 1,
        iterations: vec![1],
        norms: vec![0.0],
        time: 0.0,
    })
}

/// 一步动力时程（Newmark）。`load_vector` = `P(t_{n+1})`（全 dof，按节点 tag 升序 × ndf）。
///
/// 任何失败都会回滚到上一收敛步（节点位移/速度/加速度 + 单元/材料/截面状态 + 查询缓存）后返回错误。
/// 等价的连续多步调用应改用 [`TransientContext`]（每步免重建 `order`/`pos`/`free_of`/`M`）。
#[allow(clippy::too_many_arguments)]
pub fn run_transient_step(
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
    dt: f64,
    newmark: Newmark,
    damping: Rayleigh,
    algorithm: Algorithm,
) -> Result<RunStats, FeaError> {
    let mut ctx = TransientContext::new(domain)?;
    ctx.run_step(domain, load_vector, solver, dt, newmark, damping, algorithm)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn context_rejects_topology_change() {
        let mut d = Domain::new(1, 1).unwrap();
        d.add_node(1, vec![0.0]).unwrap();
        d.add_node(2, vec![1.0]).unwrap();
        d.add_node(3, vec![2.0]).unwrap();
        d.node_mut(1).unwrap().fix_dof(0);
        d.node_mut(3).unwrap().fix_dof(0);
        d.node_mut(2).unwrap().mass[0] = 1.0;
        let truss = feajs_elements::Truss::new(
            1,
            1,
            2,
            1.0,
            d.ndm,
            d.ndf,
            Box::new(feajs_materials::Elastic::new(100.0).unwrap()),
        )
        .unwrap();
        d.add_element(Box::new(truss)).unwrap();
        let mut ctx = TransientContext::new(&mut d).unwrap();
        // 未变拓扑 → OK（0 步负载 / 静默通过）
        ctx.run_step(
            &mut d,
            &[0.0, 0.0, 0.0],
            SolverKind::BandGeneral,
            0.1,
            Newmark::default(),
            Rayleigh::default(),
            Algorithm::Linear,
        )
        .unwrap();
        // 新增节点 → 下一步报 badArgs（须重建上下文）
        d.add_node(4, vec![3.0]).unwrap();
        let e = ctx
            .run_step(
                &mut d,
                &[0.0, 0.0, 0.0, 0.0],
                SolverKind::BandGeneral,
                0.1,
                Newmark::default(),
                Rayleigh::default(),
                Algorithm::Linear,
            )
            .unwrap_err();
        assert_eq!(e.code(), "badArgs");
    }

    #[test]
    fn newmark_and_rayleigh_validation() {
        assert!(Newmark::new(0.5, 0.25).is_ok());
        assert_eq!(Newmark::new(0.5, 0.0).unwrap_err().code(), "badArgs");
        assert_eq!(Newmark::new(0.5, -0.25).unwrap_err().code(), "badArgs");
        assert_eq!(
            Newmark::new(f64::NAN, 0.25).unwrap_err().code(),
            "nonFinite"
        );
        assert_eq!(
            Newmark::new(0.5, f64::INFINITY).unwrap_err().code(),
            "nonFinite"
        );
        assert!(Rayleigh::new(0.1, 0.0, 0.0, 0.0).is_ok());
        assert!(Rayleigh::new(0.1, 0.0, 0.2, 0.3).is_ok());
        assert_eq!(
            Rayleigh::new(-0.1, 0.0, 0.0, 0.0).unwrap_err().code(),
            "badArgs"
        );
        assert_eq!(
            Rayleigh::new(0.0, f64::NAN, 0.0, 0.0).unwrap_err().code(),
            "nonFinite"
        );
        assert_eq!(
            Rayleigh::new(0.0, 0.0, -1.0, 0.0).unwrap_err().code(),
            "badArgs"
        );
        assert_eq!(
            Rayleigh::new(0.0, 0.0, 0.0, f64::INFINITY)
                .unwrap_err()
                .code(),
            "nonFinite"
        );
        assert_eq!(
            Newmark::default(),
            Newmark {
                gamma: 0.5,
                beta: 0.25
            }
        );
        // HHT 参数校验与默认
        assert_eq!(Hht::default().alpha, 0.9);
        assert!(Hht::new(0.0).is_ok() && Hht::new(1.0).is_ok());
        assert_eq!(Hht::new(-0.1).unwrap_err().code(), "badArgs");
        assert_eq!(Hht::new(1.1).unwrap_err().code(), "badArgs");
        assert_eq!(Hht::new(f64::NAN).unwrap_err().code(), "nonFinite");
        let h = Hht::new(0.5).unwrap();
        assert!((h.gamma() - 1.0).abs() < 1e-15 && (h.beta() - 0.5625).abs() < 1e-15);
        let h1 = Hht::new(1.0).unwrap();
        assert!((h1.gamma() - 0.5).abs() < 1e-15 && (h1.beta() - 0.25).abs() < 1e-15);
    }

    #[test]
    fn point_mass_constant_force_is_trapezoidal_exact() {
        // 无单元：单自由质点 m=2、恒载 F=10 → a = F/m = 5（每一步）。
        // Newmark(0.5, 0.25) 从 (u0,v0,a0)=0 起步：v_k = a·(k−½)·dt，u_k 为梯形累积。
        let mut d = Domain::new(1, 1).unwrap();
        d.add_node(1, vec![0.0]).unwrap();
        d.add_node(2, vec![0.0]).unwrap();
        d.node_mut(1).unwrap().fix_dof(0);
        d.node_mut(2).unwrap().mass[0] = 2.0;
        let p = [0.0, 10.0];
        let dt = 0.1f64;
        let a = 5.0f64;
        let nm = Newmark::default();
        let mut v_prev = 0.0f64;
        let mut u_exp = 0.0f64;
        for step in 1..=5usize {
            let s = run_transient_step(
                &mut d,
                &p,
                SolverKind::BandGeneral,
                dt,
                nm,
                Rayleigh::default(),
                Algorithm::Linear,
            )
            .unwrap();
            assert_eq!(s.iterations, vec![1]);
            let v_exp = a * (step as f64 - 0.5) * dt;
            u_exp += 0.5 * dt * (v_prev + v_exp);
            v_prev = v_exp;
            let n2 = d.node(2).unwrap();
            assert!(
                (n2.accel[0] - 5.0).abs() < 1e-10,
                "step {step}: a = {}",
                n2.accel[0]
            );
            assert!(
                (n2.vel[0] - v_exp).abs() < 1e-12,
                "step {step}: v = {} vs {v_exp}",
                n2.vel[0]
            );
            assert!(
                (n2.disp[0] - u_exp).abs() < 1e-12,
                "step {step}: u = {} vs {u_exp}",
                n2.disp[0]
            );
            // 无单元 → 自由 dof 平衡残差 = M a − P = 2·5 − 10 = 0
            assert!(n2.reaction[0].abs() < 1e-12);
        }
    }

    #[test]
    fn hht_alpha_one_equals_newmark_average() {
        // alpha = 1 → 与 Newmark(0.5,0.25) 完全同一路径（逐位比较 3 步）
        let mk = || {
            let mut d = Domain::new(1, 1).unwrap();
            d.add_node(1, vec![0.0]).unwrap();
            d.add_node(2, vec![1.0]).unwrap();
            d.node_mut(1).unwrap().fix_dof(0);
            d.node_mut(2).unwrap().mass[0] = 2.0;
            d.add_element(Box::new(
                feajs_elements::Truss::new(
                    1,
                    1,
                    2,
                    1.0,
                    d.ndm,
                    d.ndf,
                    Box::new(feajs_materials::Elastic::new(100.0).unwrap()),
                )
                .unwrap(),
            ))
            .unwrap();
            d
        };
        let mut d1 = mk();
        let mut d2 = mk();
        let p = [0.0, 10.0];
        let mut ctx1 = TransientContext::new(&mut d1).unwrap();
        let mut ctx2 = TransientContext::new(&mut d2).unwrap();
        let h1 = Hht::new(1.0).unwrap();
        let dk = DampingK::default();
        for _ in 0..3 {
            ctx1.run_step(
                &mut d1,
                &p,
                SolverKind::BandGeneral,
                0.05,
                Newmark::default(),
                Rayleigh::default(),
                Algorithm::Linear,
            )
            .unwrap();
            ctx2.run_hht(
                &mut d2,
                &p,
                &p,
                SolverKind::BandGeneral,
                0.05,
                h1,
                Rayleigh::default(),
                None,
                dk,
                Algorithm::Linear,
            )
            .unwrap();
            assert_eq!(d1.node(2).unwrap().disp, d2.node(2).unwrap().disp);
            assert_eq!(d1.node(2).unwrap().vel, d2.node(2).unwrap().vel);
            assert_eq!(d1.node(2).unwrap().accel, d2.node(2).unwrap().accel);
        }
    }

    #[test]
    fn trbdf2_bdf2_step_matches_closed_form() {
        // 自由质点 m=1（无刚度）、F=1 恒定：step1 梯形、step2 BDF2 闭式解
        let mut d = Domain::new(1, 1).unwrap();
        d.add_node(1, vec![0.0]).unwrap();
        d.add_node(2, vec![0.0]).unwrap();
        d.node_mut(1).unwrap().fix_dof(0);
        d.node_mut(2).unwrap().mass[0] = 1.0;
        let p = [0.0, 1.0];
        let dt = 0.1f64;
        let mut ctx = TransientContext::new(&mut d).unwrap();
        let dk = DampingK::default();
        // 第 1 步 = 梯形（TR）：a=1, v=0.05, u=0.0025（=½ a dt²）
        ctx.run_tr_trap(
            &mut d,
            &p,
            SolverKind::BandGeneral,
            dt,
            Rayleigh::default(),
            None,
            dk,
            Algorithm::Linear,
        )
        .unwrap();
        let n = d.node(2).unwrap();
        assert!((n.accel[0] - 1.0).abs() < 1e-14);
        assert!((n.vel[0] - 0.05).abs() < 1e-14);
        assert!((n.disp[0] - 0.0025).abs() < 1e-14);
        // 第 2 步 = BDF2：prev 为 n−1（第 0 步：全 0）；m=1, F=1 → a=1 恒成立（无刚度）
        let prev_u = [0.0, 0.0];
        let prev_v = [0.0, 0.0];
        ctx.run_tr_bdf2(
            &mut d,
            &p,
            SolverKind::BandGeneral,
            dt,
            Rayleigh::default(),
            None,
            dk,
            &prev_u,
            &prev_v,
            Algorithm::Linear,
        )
        .unwrap();
        let n = d.node(2).unwrap();
        let v2 = 4.0 / 3.0 * 0.05 + 2.0 / 3.0 * dt * 1.0;
        let u2 = 4.0 / 3.0 * 0.0025 + 2.0 / 3.0 * dt * v2;
        assert!((n.accel[0] - 1.0).abs() < 1e-13, "a = {}", n.accel[0]);
        assert!((n.vel[0] - v2).abs() < 1e-13, "v = {} vs {v2}", n.vel[0]);
        assert!((n.disp[0] - u2).abs() < 1e-13, "u = {} vs {u2}", n.disp[0]);
    }

    #[test]
    fn rayleigh_extra_k_terms_affect_response() {
        // 单自由度 m=1,k=100,dt=0.05，恒载 F=1：βK=0.02 与 βKinit+βKcomm = 0.01+0.01
        //（K 恒定 → K0=Kc=K_t）应给出相同响应。
        let mk = |am: f64, bk: f64, bki: f64, bkc: f64| {
            let mut d = Domain::new(1, 1).unwrap();
            d.add_node(1, vec![0.0]).unwrap();
            d.add_node(2, vec![1.0]).unwrap();
            d.node_mut(1).unwrap().fix_dof(0);
            d.node_mut(2).unwrap().mass[0] = 1.0;
            d.add_element(Box::new(
                feajs_elements::Truss::new(
                    1,
                    1,
                    2,
                    1.0,
                    d.ndm,
                    d.ndf,
                    Box::new(feajs_materials::Elastic::new(100.0).unwrap()),
                )
                .unwrap(),
            ))
            .unwrap();
            (d, Rayleigh::new(am, bk, bki, bkc).unwrap())
        };
        let p = [0.0, 1.0];
        let (mut d1, r1) = mk(0.0, 0.02, 0.0, 0.0);
        let (mut d2, r2) = mk(0.0, 0.0, 0.01, 0.01);
        let mut ctx1 = TransientContext::new(&mut d1).unwrap();
        let mut ctx2 = TransientContext::new(&mut d2).unwrap();
        for _ in 0..3 {
            let k = assemble_tangent(&mut d2).unwrap();
            let dk = DampingK {
                k0: Some(&k),
                kc: Some(&k),
            };
            ctx1.run_newmark(
                &mut d1,
                &p,
                SolverKind::BandGeneral,
                0.05,
                Newmark::default(),
                r1,
                None,
                DampingK::default(),
                Algorithm::Linear,
            )
            .unwrap();
            ctx2.run_newmark(
                &mut d2,
                &p,
                SolverKind::BandGeneral,
                0.05,
                Newmark::default(),
                r2,
                None,
                dk,
                Algorithm::Linear,
            )
            .unwrap();
            let (a, b) = (d1.node(2).unwrap().disp[0], d2.node(2).unwrap().disp[0]);
            assert!((a - b).abs() < 1e-13, "u: {a} vs {b}");
            let (a, b) = (d1.node(2).unwrap().vel[0], d2.node(2).unwrap().vel[0]);
            assert!((a - b).abs() < 1e-13, "v: {a} vs {b}");
        }
    }

    #[test]
    fn bad_dt_and_bad_load_vector_are_rejected() {
        let mut d = Domain::new(1, 1).unwrap();
        d.add_node(1, vec![0.7]).unwrap();
        d.node_mut(1).unwrap().fix_dof(0);
        let p = [0.0];
        let nm = Newmark::default();
        let e = run_transient_step(
            &mut d,
            &p,
            SolverKind::BandGeneral,
            0.0,
            nm,
            Rayleigh::default(),
            Algorithm::Linear,
        )
        .unwrap_err();
        assert_eq!(e.code(), "badArgs");
        let e = run_transient_step(
            &mut d,
            &p,
            SolverKind::BandGeneral,
            f64::NAN,
            nm,
            Rayleigh::default(),
            Algorithm::Linear,
        )
        .unwrap_err();
        assert_eq!(e.code(), "nonFinite");
        let e = run_transient_step(
            &mut d,
            &[1.0, 2.0],
            SolverKind::BandGeneral,
            0.1,
            nm,
            Rayleigh::default(),
            Algorithm::Linear,
        )
        .unwrap_err();
        assert_eq!(e.code(), "badArgs");
    }

    fn check_fast_assembly_matches_reference(d: &mut Domain) {
        let ctx = TransientContext::new(d).unwrap();
        let pos: FxHashMap<Tag, usize> =
            ctx.order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
        let (k_ref, f_ref) =
            crate::static_analysis::assemble_tangent_and_resisting(d, &pos).unwrap();
        let ndof = ctx.order.len() * d.ndf;
        let mut f_fast = vec![0.0f64; ndof];
        let mut k_fast: Vec<(usize, usize, f64)> = Vec::new();
        assemble_tangent_and_resisting_map(
            d,
            &ctx.elem_offsets,
            &ctx.elem_gmap,
            &mut f_fast,
            &mut k_fast,
        )
        .unwrap();
        assert_eq!(k_ref.len(), k_fast.len());
        for (a, b) in k_ref.iter().zip(k_fast.iter()) {
            assert_eq!((a.0, a.1), (b.0, b.1), "triplet index mismatch");
            assert_eq!(a.2.to_bits(), b.2.to_bits(), "triplet value mismatch");
        }
        assert_eq!(f_ref.len(), f_fast.len());
        for g in 0..f_ref.len() {
            assert_eq!(
                f_ref[g].to_bits(),
                f_fast[g].to_bits(),
                "f_int[{g}] mismatch"
            );
        }
        // 内力装配（update=true）也逐位一致
        let f_ref = crate::static_analysis::assemble_internal_force(d, &pos).unwrap();
        let mut f_fast = vec![0.0f64; ndof];
        assemble_internal_force_map(d, &ctx.elem_offsets, &ctx.elem_gmap, true, &mut f_fast)
            .unwrap();
        for g in 0..f_ref.len() {
            assert_eq!(
                f_ref[g].to_bits(),
                f_fast[g].to_bits(),
                "internal force[{g}] mismatch"
            );
        }
    }

    #[test]
    fn fast_assembly_matches_reference_bitwise() {
        // 2D 桁架链（含倾斜杆 + 非零 trial 位移）
        let mut d = Domain::new(2, 2).unwrap();
        for tag in 1..=4i32 {
            let coords = vec![(tag - 1) as f64, if tag % 2 == 0 { 0.5 } else { 0.0 }];
            d.add_node(tag, coords).unwrap();
        }
        d.node_mut(1).unwrap().fix_dof(0);
        d.node_mut(1).unwrap().fix_dof(1);
        for tag in 2..=4i32 {
            d.node_mut(tag).unwrap().mass = vec![1.0, 0.5];
            d.node_mut(tag).unwrap().disp = vec![0.01 * tag as f64, -0.005];
        }
        for tag in 1..=3i32 {
            let el = feajs_elements::Truss::new(
                tag,
                tag,
                tag + 1,
                1.0,
                2,
                2,
                Box::new(feajs_materials::Elastic::new(1000.0).unwrap()),
            )
            .unwrap();
            d.add_element(Box::new(el)).unwrap();
        }
        check_fast_assembly_matches_reference(&mut d);

        // 2D 梁链（6 dof 单元 + 倾斜几何）
        let mut d = Domain::new(2, 3).unwrap();
        for tag in 1..=3i32 {
            let coords = vec![(tag - 1) as f64, if tag == 2 { 0.3 } else { 0.0 }];
            d.add_node(tag, coords).unwrap();
        }
        for d_i in 0..3 {
            d.node_mut(1).unwrap().fix_dof(d_i);
        }
        for tag in 2..=3i32 {
            d.node_mut(tag).unwrap().mass = vec![1.0, 1.0, 0.0];
            d.node_mut(tag).unwrap().disp = vec![0.002 * tag as f64, -0.001, 1e-4];
        }
        for tag in 1..=2i32 {
            let el = feajs_elements::ElasticBeamColumn2D::new(tag, tag, tag + 1, 1.0, 1000.0, 0.5)
                .unwrap();
            d.add_element(Box::new(el)).unwrap();
        }
        check_fast_assembly_matches_reference(&mut d);
    }

    #[test]
    fn context_rejects_element_added() {
        let mut d = Domain::new(1, 1).unwrap();
        d.add_node(1, vec![0.0]).unwrap();
        d.add_node(2, vec![1.0]).unwrap();
        d.node_mut(1).unwrap().fix_dof(0);
        d.node_mut(2).unwrap().mass = vec![1.0];
        for tag in 1..=2i32 {
            let el = feajs_elements::Truss::new(
                tag,
                1,
                2,
                1.0,
                1,
                1,
                Box::new(feajs_materials::Elastic::new(100.0).unwrap()),
            )
            .unwrap();
            if tag == 1 {
                d.add_element(Box::new(el)).unwrap();
            } else {
                let mut ctx = TransientContext::new(&mut d).unwrap();
                d.add_element(Box::new(el)).unwrap();
                let e = ctx
                    .run_step(
                        &mut d,
                        &[0.0, 0.0],
                        SolverKind::BandGeneral,
                        0.1,
                        Newmark::default(),
                        Rayleigh::default(),
                        Algorithm::Linear,
                    )
                    .unwrap_err();
                assert_eq!(e.code(), "badArgs");
            }
        }
    }

    #[test]
    fn context_rejects_same_count_topology_swap() {
        let mut d = Domain::new(1, 1).unwrap();
        d.add_node(1, vec![0.0]).unwrap();
        d.add_node(2, vec![1.0]).unwrap();
        d.node_mut(1).unwrap().fix_dof(0);
        let el = feajs_elements::Truss::new(
            1,
            1,
            2,
            1.0,
            1,
            1,
            Box::new(feajs_materials::Elastic::new(100.0).unwrap()),
        )
        .unwrap();
        d.add_element(Box::new(el)).unwrap();
        let mut ctx = TransientContext::new(&mut d).unwrap();
        // 同数量替换单元 tag（1 → 2）：数量不变，但 tag 序列变化 → 拒绝
        let el = d.elements.remove(&1).unwrap();
        d.elements.insert(2, el);
        let e = ctx
            .run_step(
                &mut d,
                &[0.0, 0.0],
                SolverKind::BandGeneral,
                0.1,
                Newmark::default(),
                Rayleigh::default(),
                Algorithm::Linear,
            )
            .unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("topology changed"));
        // 还原单元后再同数量替换节点 tag（2 → 3）：node_order 变化 → 拒绝
        let el = d.elements.remove(&2).unwrap();
        d.elements.insert(1, el);
        let n2 = d.nodes.remove(&2).unwrap();
        d.nodes.insert(3, n2);
        let e = ctx
            .run_step(
                &mut d,
                &[0.0, 0.0],
                SolverKind::BandGeneral,
                0.1,
                Newmark::default(),
                Rayleigh::default(),
                Algorithm::Linear,
            )
            .unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("topology changed"));
    }
}
