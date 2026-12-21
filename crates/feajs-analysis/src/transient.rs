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
//! 未知量取 `u_{n+1}`（节点 trial 位移初值 `u_n`）：
//! - `Algorithm::Linear`：一步 Newton（线性问题精确）；`NewtonRaphson`：到 `‖Δu‖₂ < tol`；
//!   `ModifiedNewton`：整步复用第一次迭代切线（含 C 的 K 部分）。
//! - 不收敛 / 奇异 / 状态确定错误 → 回滚（节点位移、速度、加速度、材料/截面状态、单元查询缓存）并返回错误。
//!
//! 收敛后：写节点 `vel` / `accel`，反力，`commit_state`。

use feajs_core::{Domain, FeaError, FxHashMap, Tag};
use feajs_numerics::SolverKind;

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

/// 时程积分器（`m.analysis("transient", { integrator })`）：`Newmark` / `HHT` / `TRBDF2`。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TransientIntegrator {
    Newmark(Newmark),
    Hht(Hht),
    Trbdf2(Trbdf2),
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
        if !domain.diaphragms.is_empty() {
            return Err(FeaError::Unimplemented(
                "transient analysis with rigidDiaphragm is not supported (static LoadControl only)"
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
            DampingK::default(),
            algorithm,
        )
    }

    /// 一步 Newmark 时程（可带 `K_0`/`K_c` 阻尼项，M3-05）。
    #[allow(clippy::too_many_arguments)]
    pub fn run_newmark(
        &mut self,
        domain: &mut Domain,
        load_vector: &[f64],
        solver: SolverKind,
        dt: f64,
        newmark: Newmark,
        damping: Rayleigh,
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
            dk,
            algorithm,
        );
        revert_on_err(domain, r)
    }

    /// 一步 HHT-α 时程（M3-05）：`load_new = P(t_{n+1})`、`load_old = P(t_n)`；`f_n` 在步首装配。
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
                dk,
                algorithm,
            )
        })();
        revert_on_err(domain, r)
    }

    /// TRBDF2 的**梯形步**（= Newmark(0.5, 0.25) 整步；M3-05）。
    #[allow(clippy::too_many_arguments)]
    pub fn run_tr_trap(
        &mut self,
        domain: &mut Domain,
        load_vector: &[f64],
        solver: SolverKind,
        dt: f64,
        damping: Rayleigh,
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
            dk,
            algorithm,
        );
        revert_on_err(domain, r)
    }

    /// TRBDF2 的 **BDF2 步**（M3-05）：`prev_u` / `prev_v` = `n−1` 状态（全 dof）。
    #[allow(clippy::too_many_arguments)]
    pub fn run_tr_bdf2(
        &mut self,
        domain: &mut Domain,
        load_vector: &[f64],
        solver: SolverKind,
        dt: f64,
        damping: Rayleigh,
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

/// `C·x`（全 dof）= `αM·M x + βK·K_t x + βKinit·K_0 x + βKcomm·K_c x`，写入复用缓冲 `y`
/// （`tmp` 为中间缓冲）。
#[allow(clippy::too_many_arguments)]
fn damping_matvec_into(
    ndof: usize,
    damping: Rayleigh,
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
/// 与 `f_old`（`f_int(u_n)`）。`w = 1` 时二者忽略。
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

        // K_eff = w·(1 + a1·βK)·K_t + w·a1·βKinit·K_0 + w·a1·βKcomm·K_c + (a0 + w·a1·αM)·M
        let ck = w * (1.0 + a1 * bk);
        let ck0 = w * a1 * damping.beta_k_init;
        let ckc = w * a1 * damping.beta_k_comm;
        let cm = a0 + w * a1 * am;
        trip.clear();
        trip.reserve(k_trip.len() + m_trip.len());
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
    // 反力里的 `C v` 项：`αM ≠ 0` 或任一 `βK* ≠ 0` 都需计入（旧 Newmark 语义：αM 项一直参与）
    let need_damp =
        am != 0.0 || bk != 0.0 || damping.beta_k_init != 0.0 || damping.beta_k_comm != 0.0;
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
#[allow(clippy::too_many_arguments)]
fn bdf2_inner(
    ctx: &mut TransientContext,
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
    dt: f64,
    damping: Rayleigh,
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
        // K_eff = (1 + k_h·βK)·K_t + k_h·βKinit·K_0 + k_h·βKcomm·K_c + (k_h² + k_h·αM)·M
        let ck = 1.0 + k_h * bk;
        let ck0 = k_h * damping.beta_k_init;
        let ckc = k_h * damping.beta_k_comm;
        let cm = k_h * k_h + k_h * am;
        trip.clear();
        trip.reserve(k_trip.len() + m_trip.len());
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
    // 反力里的 `C v` 项：`αM ≠ 0` 或任一 `βK* ≠ 0` 都需计入（旧 Newmark 语义：αM 项一直参与）
    let need_damp =
        am != 0.0 || bk != 0.0 || damping.beta_k_init != 0.0 || damping.beta_k_comm != 0.0;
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
