// SPDX-License-Identifier: MIT OR Apache-2.0
//! 反应谱分析（M7-06，clean-room）：基于 `eigen` 模态结果 + 设计反应谱 `Sa(T)` 分段线性插值。
//!
//! 公式（Chopra《Dynamics of Structures》反应谱分析章；Der Kiureghian 1981 CQC）：
//! - 影响向量 `r`：每节点 `direction` dof 为 1（固定 dof 不参与自由子空间）；
//! - 模态参与系数 `Γ_i = φ_iᵀ M r`（`φ_iᵀ M φ_i = 1`）；有效模态质量 `M_eff_i = Γ_i²`；
//!   总质量 `M_tot = rᵀ M r`；质量比 `M_eff_i / M_tot`；
//! - `Sa_i = interp(T_i)`（分段线性；范围外取端点常值）；`Sd_i = Sa_i / ω_i²`；`Sv_i = Sa_i / ω_i`；
//! - 模态位移 `u_i = Γ_i φ_i Sd_i`；模态基底剪力 `V_i = M_eff_i Sa_i = Γ_i² Sa_i`；
//! - SRSS：`u[j] = sqrt(Σ_i u_i[j]²)`、`V = sqrt(Σ_i V_i²)`；
//! - CQC（Der Kiureghian 1981，等阻尼）：`ρ_ij = 8 ζ² (1 + r) r^{3/2} / ((1 − r²)² + 4 ζ² r (1 + r)²)`，
//!   `r = ω_i/ω_j`（`ρ_ij = ρ_ji`、`ρ_ii = 1`）；`u[j] = sqrt(Σ_i Σ_k ρ_ik u_i[j] u_k[j])`。
//!
//! 只读：`solve_response_spectrum` 在 `Domain::clone()` 上调用 `solve_eigen` 与
//! `assemble_mass_matrix` → 原模型 `toJSON()` 逐位不变（不 commit、不改 time/位移）。

#![allow(clippy::needless_range_loop)]

use feajs_core::{Domain, FeaError, Tag};

use crate::eigen::{assemble_dense, solve_eigen};
use crate::static_analysis::{assemble_mass_matrix, free_dof_map};

/// 模态组合方式（M7-06）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpectrumCombine {
    /// 平方和开方：`u = sqrt(Σ u_i²)`、`V = sqrt(Σ V_i²)`（默认）。
    Srss,
    /// 完全二次组合（Der Kiureghian 1981）：含模态相关系数 `ρ_ik`。
    Cqc,
}

impl SpectrumCombine {
    /// JS / 文档用名称：`"SRSS"` / `"CQC"`。
    pub fn as_str(self) -> &'static str {
        match self {
            SpectrumCombine::Srss => "SRSS",
            SpectrumCombine::Cqc => "CQC",
        }
    }
}

/// 反应谱分析选项（M7-06）；`num_modes` / `combine` / `damping` 为 `None` 时取默认。
#[derive(Clone, Debug)]
pub struct ResponseSpectrumOptions {
    /// 设计反应谱点列 `(T [s], Sa [m/s²])`：非空、有限、`T >= 0` 严格递增、`Sa >= 0`。
    pub spectrum: Vec<(f64, f64)>,
    /// 0-based 每节点 dof 索引（`< ndf`）；影响向量 `r` 在该 dof 为 1，其余 0。
    pub direction: usize,
    /// 模态数；`None` → `min(自由 dof 数, 6)`；须 `1..=自由 dof 数`。
    pub num_modes: Option<usize>,
    /// 组合方式；`None` → `SRSS`。
    pub combine: Option<SpectrumCombine>,
    /// 阻尼比 ζ；`None` → `0.05`；`0 < ζ < 1`；仅 CQC 使用（SRSS 下校验后忽略）。
    pub damping: Option<f64>,
}

/// 单个模态的反应谱结果（M7-06）。
#[derive(Clone, Debug)]
pub struct ResponseSpectrumMode {
    /// 模态号（1-based）。
    pub mode: usize,
    /// 特征值 `λ_i = ω_i²`。
    pub eigenvalue: f64,
    /// 圆频率 `ω_i = √λ_i`（rad/s）。
    pub omega: f64,
    /// 频率 `f_i = ω_i/(2π)`（Hz）。
    pub frequency: f64,
    /// 周期 `T_i = 1/f_i`（s）。
    pub period: f64,
    /// 模态参与系数 `Γ_i = φ_iᵀ M r`（M-归一振型；符号随振型约定）。
    pub participation_factor: f64,
    /// 有效模态质量 `M_eff_i = Γ_i²`。
    pub effective_modal_mass: f64,
    /// 质量比 `M_eff_i / M_tot`。
    pub mass_ratio: f64,
    /// 谱加速度 `Sa(T_i)`（m/s²）。
    pub spectral_accel: f64,
    /// 谱位移 `Sd_i = Sa_i / ω_i²`（m）。
    pub spectral_disp: f64,
    /// 谱速度 `Sv_i = Sa_i / ω_i`（m/s）。
    pub spectral_vel: f64,
    /// 模态基底剪力 `V_i = M_eff_i · Sa_i = Γ_i² Sa_i`。
    pub base_shear: f64,
}

/// 组合结果（M7-06）。
#[derive(Clone, Debug)]
pub struct ResponseSpectrumCombined {
    /// 全 dof 组合位移（长度 = 节点数 × ndf；节点 tag 升序 × ndf；固定 dof = 0）。
    pub displacements: Vec<f64>,
    /// 组合基底剪力。
    pub base_shear: f64,
    /// 已计入模态的有效模态质量之和 / `M_tot`（全模态时 ≈ 1）。
    pub mass_ratio_sum: f64,
    /// 使用的组合方式。
    pub combine: SpectrumCombine,
}

/// 反应谱分析结果（M7-06）。
#[derive(Clone, Debug)]
pub struct ResponseSpectrumResult {
    /// 参与组合的模态数。
    pub num_modes: usize,
    /// 地震作用方向（0-based 每节点 dof 索引）。
    pub direction: usize,
    /// 组合方式。
    pub combine: SpectrumCombine,
    /// 阻尼比 ζ（默认 0.05）。
    pub damping: f64,
    /// 总质量 `M_tot = rᵀ M r`（自由 dof 子空间）。
    pub total_mass: f64,
    /// 各模态结果（按 λ 升序，与 eigen 一致）。
    pub modes: Vec<ResponseSpectrumMode>,
    /// 组合结果。
    pub combined: ResponseSpectrumCombined,
    /// 模态相关系数矩阵 `ρ`（CQC 为 Der Kiureghian 公式；SRSS 为单位阵）。
    pub mode_correlation: Vec<Vec<f64>>,
}

/// 校验设计反应谱点列：非空；每点有限；`T >= 0` 严格递增；`Sa >= 0`。
///
/// 非有限 → `nonFinite`；空 / 负 T / 负 Sa / 非递增（含重复 T）→ `badArgs`。
pub fn validate_spectrum(spectrum: &[(f64, f64)]) -> Result<(), FeaError> {
    if spectrum.is_empty() {
        return Err(FeaError::bad_args(
            "spectrum must contain at least one [T, Sa] point",
        ));
    }
    for (i, &(t, sa)) in spectrum.iter().enumerate() {
        if !t.is_finite() || !sa.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "spectrum point {i}: non-finite value (T = {t}, Sa = {sa})"
            )));
        }
        if t < 0.0 {
            return Err(FeaError::bad_args(format!(
                "spectrum point {i}: period T = {t} must be >= 0"
            )));
        }
        if sa < 0.0 {
            return Err(FeaError::bad_args(format!(
                "spectrum point {i}: Sa = {sa} must be >= 0"
            )));
        }
        if i > 0 && t <= spectrum[i - 1].0 {
            return Err(FeaError::bad_args(format!(
                "spectrum periods must be strictly increasing (point {i}: T = {t} <= previous T = {})",
                spectrum[i - 1].0
            )));
        }
    }
    Ok(())
}

/// 分段线性插值 `Sa(T)`（要求 `spectrum` 已通过 [`validate_spectrum`] 且非空）。
///
/// - `T == T_k` 时精确返回该点 `Sa_k`；`T` 在 `(T_k, T_{k+1})` 内线性插值；
/// - 范围外**端点常值外推**：`T <= T_min → Sa(T_min)`、`T >= T_max → Sa(T_max)`；
/// - `period` 非有限或 `spectrum` 为空 → `NaN`（调用方先校验）。
pub fn interpolate_spectrum(spectrum: &[(f64, f64)], period: f64) -> f64 {
    if spectrum.is_empty() || !period.is_finite() {
        return f64::NAN;
    }
    let (t_first, s_first) = spectrum[0];
    if period <= t_first {
        return s_first;
    }
    let (t_last, s_last) = spectrum[spectrum.len() - 1];
    if period >= t_last {
        return s_last;
    }
    for w in spectrum.windows(2) {
        let (t0, s0) = w[0];
        let (t1, s1) = w[1];
        if period == t1 {
            return s1;
        }
        if period > t0 && period < t1 {
            let ratio = (period - t0) / (t1 - t0);
            return s0 + ratio * (s1 - s0);
        }
    }
    s_last
}

/// CQC 模态相关系数（Der Kiureghian 1981，等阻尼 ζ）：
/// `ρ_ij = 8 ζ² (1 + r) r^{3/2} / ((1 − r²)² + 4 ζ² r (1 + r)²)`，`r = ω_i/ω_j`（ω_i, ω_j > 0）。
///
/// 性质：`ρ_ij = ρ_ji`（`r → 1/r` 代入同值）、`ρ_ii = 1`（`r = 1 → 16ζ² / 16ζ²`）、
/// `|ρ_ij| <= 1` 且 ζ > 0 时相关矩阵正定；`|r| → ∞` 或 `ζ → 0`（`r ≠ 1`）时 `ρ → 0`（退化为 SRSS）。
pub fn cqc_correlation(omega_i: f64, omega_j: f64, damping: f64) -> f64 {
    if omega_i == omega_j {
        return 1.0;
    }
    let r = omega_i / omega_j;
    let z2 = damping * damping;
    let one_minus_r2 = 1.0 - r * r;
    let one_plus_r = 1.0 + r;
    let num = 8.0 * z2 * one_plus_r * r * r.sqrt();
    let den = one_minus_r2 * one_minus_r2 + 4.0 * z2 * r * one_plus_r * one_plus_r;
    if !den.is_finite() || den <= 0.0 {
        return 0.0;
    }
    num / den
}

/// 二次组合幅值 `sqrt(q)`：`q = Σ_i Σ_k ρ_ik v_i v_k`（SRSS 取 `ρ = I`）；`q` 数值略负时截 0。
fn combine_magnitude(vals: &[f64], corr: &[Vec<f64>], combine: SpectrumCombine) -> f64 {
    let n = vals.len();
    let mut q = 0.0f64;
    match combine {
        SpectrumCombine::Srss => {
            for &v in vals {
                q += v * v;
            }
        }
        SpectrumCombine::Cqc => {
            for i in 0..n {
                q += vals[i] * vals[i]; // ρ_ii = 1
                for k in (i + 1)..n {
                    q += 2.0 * corr[i][k] * vals[i] * vals[k];
                }
            }
        }
    }
    if !q.is_finite() {
        return q;
    }
    if q <= 0.0 {
        0.0
    } else {
        q.sqrt()
    }
}

/// 反应谱分析（M7-06）：`eigen` 模态 + 影响向量 `r` + 设计反应谱 `Sa(T)` 插值 → 模态量 → SRSS/CQC。
///
/// - **只读**：在 `Domain::clone()` 上调用 `solve_eigen` 与 `assemble_mass_matrix` → 原模型
///   `toJSON()` 逐位不变（不 commit、不改 `time` / 位移 / 材料 trial 状态）。
/// - 校验顺序：spectrum / direction / damping / combine（Rust 枚举无非法值）→ 自由 dof 与
///   `num_modes` → `eigen`（`rigidDiaphragm` → `unimplemented`；`K` 非 SPD、`M` 全零、可用正
///   特征值不足 → `badArgs` 透传）→ `M_tot = rᵀMr <= 0` → `badArgs("no mass in direction")`。
/// - 谱范围外取端点常值外推；`M_tot` 为总质量（自由 dof 子空间，`r` 在该方向为 1）。
pub fn solve_response_spectrum(
    domain: &Domain,
    opts: &ResponseSpectrumOptions,
) -> Result<ResponseSpectrumResult, FeaError> {
    // ---- 选项校验 ----
    validate_spectrum(&opts.spectrum)?;
    let ndf = domain.ndf;
    if opts.direction >= ndf {
        return Err(FeaError::bad_args(format!(
            "responseSpectrum: direction {} out of range (must be < ndf = {ndf})",
            opts.direction
        )));
    }
    let combine = opts.combine.unwrap_or(SpectrumCombine::Srss);
    let damping = opts.damping.unwrap_or(0.05);
    if !damping.is_finite() {
        return Err(FeaError::NonFinite(format!(
            "responseSpectrum: damping = {damping}"
        )));
    }
    if damping <= 0.0 || damping >= 1.0 {
        return Err(FeaError::bad_args(format!(
            "responseSpectrum: damping must satisfy 0 < damping < 1, got {damping}"
        )));
    }
    let order: Vec<Tag> = domain.node_order();
    let ndof = order.len() * ndf;
    let (free_of, nfree) = free_dof_map(domain, &order)?;
    if nfree == 0 {
        return Err(FeaError::bad_args(
            "responseSpectrum: no free dofs (all dofs are fixed)",
        ));
    }
    let num_modes = opts.num_modes.unwrap_or(nfree.min(6));
    if num_modes == 0 {
        return Err(FeaError::bad_args(
            "responseSpectrum: numModes must be >= 1",
        ));
    }
    if num_modes > nfree {
        return Err(FeaError::bad_args(format!(
            "responseSpectrum: numModes {num_modes} exceeds number of free dofs {nfree}"
        )));
    }

    // ---- 模态（eigen 内部克隆；外层再克隆一份用于质量装配 → 原 Domain 完全不被触及） ----
    let mut work = domain.clone();
    let eig = solve_eigen(&mut work, num_modes)?;
    let m_trip = assemble_mass_matrix(&mut work)?;
    let m = assemble_dense(&m_trip, &free_of, nfree, "responseSpectrum M")?;

    // ---- 影响向量 r（自由 dof 子空间）：每节点 direction dof = 1 ----
    let mut r_free = vec![0.0f64; nfree];
    for (i, _tag) in order.iter().enumerate() {
        let g = i * ndf + opts.direction;
        if let Some(k) = free_of[g] {
            r_free[k] = 1.0;
        }
    }
    // mr = M r；M_tot = rᵀ M r
    let mut mr = vec![0.0f64; nfree];
    for i in 0..nfree {
        let mut s = 0.0;
        for j in 0..nfree {
            s += m[i][j] * r_free[j];
        }
        mr[i] = s;
    }
    let mut m_tot = 0.0f64;
    for i in 0..nfree {
        m_tot += r_free[i] * mr[i];
    }
    if !m_tot.is_finite() {
        return Err(FeaError::NonFinite(format!(
            "responseSpectrum: non-finite total mass rᵀMr = {m_tot}"
        )));
    }
    if m_tot <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "responseSpectrum: no mass in direction {} (rᵀ M r = {m_tot:.3e}); assign nodal/element mass to that dof",
            opts.direction
        )));
    }

    // ---- 模态量 ----
    let mut modes: Vec<ResponseSpectrumMode> = Vec::with_capacity(num_modes);
    let mut u_modes: Vec<Vec<f64>> = Vec::with_capacity(num_modes);
    let mut v_modes: Vec<f64> = Vec::with_capacity(num_modes);
    let mut omegas: Vec<f64> = Vec::with_capacity(num_modes);
    for (mi, phi_full) in eig.eigenvectors.iter().enumerate() {
        let lambda = eig.eigenvalues[mi];
        let omega = eig.frequencies[mi];
        let frequency = omega / (2.0 * std::f64::consts::PI);
        let period = eig.periods[mi];
        // Γ_i = φ_iᵀ M r = φ_free · (M r)
        let mut gamma = 0.0f64;
        for g in 0..ndof {
            if let Some(k) = free_of[g] {
                gamma += phi_full[g] * mr[k];
            }
        }
        let effective = gamma * gamma;
        let mass_ratio = effective / m_tot;
        let sa = interpolate_spectrum(&opts.spectrum, period);
        let sd = sa / lambda;
        let sv = sa / omega;
        let base_shear = effective * sa;
        let mut u = vec![0.0f64; ndof];
        for g in 0..ndof {
            if free_of[g].is_some() {
                u[g] = gamma * phi_full[g] * sd;
            }
        }
        if !(lambda.is_finite()
            && omega.is_finite()
            && frequency.is_finite()
            && period.is_finite()
            && gamma.is_finite()
            && effective.is_finite()
            && mass_ratio.is_finite()
            && sa.is_finite()
            && sd.is_finite()
            && sv.is_finite()
            && base_shear.is_finite())
            || u.iter().any(|v| !v.is_finite())
        {
            return Err(FeaError::NonFinite(format!(
                "responseSpectrum: non-finite modal quantity in mode {}",
                mi + 1
            )));
        }
        modes.push(ResponseSpectrumMode {
            mode: mi + 1,
            eigenvalue: lambda,
            omega,
            frequency,
            period,
            participation_factor: gamma,
            effective_modal_mass: effective,
            mass_ratio,
            spectral_accel: sa,
            spectral_disp: sd,
            spectral_vel: sv,
            base_shear,
        });
        u_modes.push(u);
        v_modes.push(base_shear);
        omegas.push(omega);
    }

    // ---- 模态相关系数矩阵（对称；对角 = 1；SRSS 取单位阵） ----
    let mut corr = vec![vec![0.0f64; num_modes]; num_modes];
    for i in 0..num_modes {
        corr[i][i] = 1.0;
        for k in (i + 1)..num_modes {
            let rho = match combine {
                SpectrumCombine::Srss => 0.0,
                SpectrumCombine::Cqc => cqc_correlation(omegas[i], omegas[k], damping),
            };
            corr[i][k] = rho;
            corr[k][i] = rho;
        }
    }

    // ---- 组合：逐 dof 位移 + 基底剪力 ----
    let mut displacements = vec![0.0f64; ndof];
    for g in 0..ndof {
        let vals: Vec<f64> = u_modes.iter().map(|u| u[g]).collect();
        let mag = combine_magnitude(&vals, &corr, combine);
        if !mag.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "responseSpectrum: non-finite combined displacement at dof {g}"
            )));
        }
        displacements[g] = mag;
    }
    let base_shear = combine_magnitude(&v_modes, &corr, combine);
    if !base_shear.is_finite() {
        return Err(FeaError::NonFinite(
            "responseSpectrum: non-finite combined base shear".to_string(),
        ));
    }
    let mass_ratio_sum: f64 = modes.iter().map(|m| m.mass_ratio).sum();
    if !mass_ratio_sum.is_finite() {
        return Err(FeaError::NonFinite(
            "responseSpectrum: non-finite mass ratio sum".to_string(),
        ));
    }

    Ok(ResponseSpectrumResult {
        num_modes,
        direction: opts.direction,
        combine,
        damping,
        total_mass: m_tot,
        modes,
        combined: ResponseSpectrumCombined {
            displacements,
            base_shear,
            mass_ratio_sum,
            combine,
        },
        mode_correlation: corr,
    })
}
