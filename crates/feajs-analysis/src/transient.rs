// SPDX-License-Identifier: MIT OR Apache-2.0
//! M3-01/M3-02 · 动力时程核心：Newmark（平均加速度族）+ 质量矩阵 + Rayleigh 阻尼。
//!
//! 半离散运动方程：`M a_{n+1} + C v_{n+1} + f_int(u_{n+1}) = P(t_{n+1})`，其中
//! `M` = 节点对角质量（`Node::mass`）+ 单元质量矩阵（M3-02：`assemble_mass_matrix`；`Truss` /
//! `ElasticBeamColumn2D` 的 `rho`，集中或一致），`C = αM·M + βK·K`（Rayleigh，`K` = 当前切线刚度），
//! `f_int` 由 `assemble_internal_force` 给出（与静力同一套单元状态确定）。
//!
//! Newmark（`γ, β`）：
//! ```text
//! a_{n+1} = a0 (u_{n+1} − u_n) − a2 v_n − a3 a_n
//! v_{n+1} = a1 (u_{n+1} − u_n) + (1 − γ/β) v_n + dt(1 − γ/(2β)) a_n
//! a0 = 1/(β dt²), a1 = γ/(β dt), a2 = 1/(β dt), a3 = 1/(2β) − 1
//! ```
//! 线性化切线（对 `u_{n+1}`）：`K_eff = K_t + a0 M + a1 C = (1 + a1 βK) K_t + (a0 + a1 αM) M`。
//! 残差（自由 dof）：`R = P − (M a + C v + f_int(u))`（`a, v` 按上面两式由当前 `u` 得出）。
//!
//! 未知量直接取 `u_{n+1}`（节点 trial 位移从 `u_n` 出发）：
//! - `Algorithm::Linear`：从 `u_n` 出发做一次 Newton 步（线性问题一步即精确）；
//! - `NewtonRaphson`：迭代到 `‖Δu‖₂ < tol`；`ModifiedNewton`：整步复用第一次迭代的切线（含 C 的 K 部分）；
//! - 不收敛 / 奇异 / 状态确定错误 → 回滚（节点位移、速度、加速度、材料/截面状态、单元查询缓存）并返回错误。
//!
//! 收敛后：写节点 `vel` / `accel`，反力 `R = f_int + M a + C v − P`（对固定 dof 即支座反力），再 `commit_state`。
//! 平均加速度法为 `γ = 0.5, β = 0.25`（`Newmark::default()`）。

use std::collections::BTreeMap;

use feajs_core::{Domain, FeaError, Tag};
use feajs_numerics::SolverKind;

use crate::static_analysis::{
    assemble_internal_force, assemble_mass_matrix, assemble_tangent, free_dof_map, Algorithm,
    RunStats,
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

/// Rayleigh 阻尼：`C = alpha_m·M + beta_k·K`（`K` = 当前切线刚度）。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rayleigh {
    pub alpha_m: f64,
    pub beta_k: f64,
}

impl Rayleigh {
    /// 校验：有限（→ `nonFinite`）、`≥ 0`（→ `badArgs`）。
    pub fn new(alpha_m: f64, beta_k: f64) -> Result<Self, FeaError> {
        for (name, v) in [("alphaM", alpha_m), ("betaK", beta_k)] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("rayleigh: {name} = {v}")));
            }
            if v < 0.0 {
                return Err(FeaError::bad_args(format!(
                    "rayleigh: {name} must be >= 0, got {v}"
                )));
            }
        }
        Ok(Self { alpha_m, beta_k })
    }
}

/// 一步动力时程（Newmark）。`load_vector` = `P(t_{n+1})`（全 dof，按节点 tag 升序 × ndf）。
///
/// 任何失败都会回滚到上一收敛步（节点位移/速度/加速度 + 单元/材料/截面状态 + 查询缓存）后返回错误。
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
    match step_inner(domain, load_vector, solver, dt, newmark, damping, algorithm) {
        Ok(stats) => Ok(stats),
        Err(e) => {
            domain.revert_to_last_commit()?;
            Err(e)
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn step_inner(
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
    dt: f64,
    newmark: Newmark,
    damping: Rayleigh,
    algorithm: Algorithm,
) -> Result<RunStats, FeaError> {
    // ---- 校验 ----
    if !dt.is_finite() {
        return Err(FeaError::NonFinite(format!("transient: dt = {dt}")));
    }
    if dt <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "transient: dt must be > 0, got {dt}"
        )));
    }
    let _ = Newmark::new(newmark.gamma, newmark.beta)?;
    let _ = Rayleigh::new(damping.alpha_m, damping.beta_k)?;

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
    };

    let ndf = domain.ndf;
    let order: Vec<Tag> = domain.node_order();
    let ndof = order.len() * ndf;
    if load_vector.len() != ndof {
        return Err(FeaError::bad_args(format!(
            "transient: load vector length {} != ndof {ndof}",
            load_vector.len()
        )));
    }
    if load_vector.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite("load vector".to_string()));
    }
    let pos: BTreeMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
    let (free_of, nfree) = free_dof_map(domain, &order)?;
    let m_trip = assemble_mass_matrix(domain)?;

    let (gamma, beta) = (newmark.gamma, newmark.beta);
    let (am, bk) = (damping.alpha_m, damping.beta_k);
    let a0 = 1.0 / (beta * dt * dt);
    let a1 = gamma / (beta * dt);
    let a2 = 1.0 / (beta * dt);
    let a3 = 1.0 / (2.0 * beta) - 1.0;
    let c_v = 1.0 - gamma / beta;
    let c_a = dt * (1.0 - gamma / (2.0 * beta));

    // 上一步（committed）状态：位移 / 速度 / 加速度（全 dof）；质量矩阵 M 见 `m_trip`
    let mut u_n = vec![0.0f64; ndof];
    let mut v_n = vec![0.0f64; ndof];
    let mut a_n = vec![0.0f64; ndof];
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node(*tag)?;
        for d in 0..ndf {
            let g = i * ndf + d;
            u_n[g] = n.disp_commit[d];
            v_n[g] = n.vel_commit[d];
            a_n[g] = n.accel_commit[d];
        }
    }

    // ---- 迭代（未知量 = u_{n+1}，节点 trial 位移；初值 = u_n） ----
    let mut iterations = 0usize;
    let mut last_norm: f64;
    let mut converged = false;
    let mut k_first: Option<Vec<(usize, usize, f64)>> = None;

    loop {
        // 当前 trial 位移向量
        let mut u = vec![0.0f64; ndof];
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node(*tag)?;
            for d in 0..ndf {
                u[i * ndf + d] = n.disp[d];
            }
        }
        // 由 u 得到 a, v
        let mut acc = vec![0.0f64; ndof];
        let mut vel = vec![0.0f64; ndof];
        for g in 0..ndof {
            let du = u[g] - u_n[g];
            acc[g] = a0 * du - a2 * v_n[g] - a3 * a_n[g];
            vel[g] = a1 * du + c_v * v_n[g] + c_a * a_n[g];
        }
        // 切线刚度（triplets，完整 dof）与内力
        let k_trip: Vec<(usize, usize, f64)> = if modified {
            match &k_first {
                Some(k) => k.clone(),
                None => {
                    let k = assemble_tangent(domain)?;
                    k_first = Some(k.clone());
                    k
                }
            }
        } else {
            assemble_tangent(domain)?
        };
        let f_int = assemble_internal_force(domain, &pos)?;

        // 矩阵-向量乘（全 dof）：K·v、M·v、M·a
        let kv = matvec(ndof, &k_trip, &vel);
        let mv = matvec(ndof, &m_trip, &vel);
        let ma = matvec(ndof, &m_trip, &acc);

        // 残差（自由 dof）：R = P − (M a + C v + f_int)，C v = αM·(M v) + βK·(K v)
        let mut rhs = vec![0.0f64; nfree];
        for g in 0..ndof {
            if let Some(f) = free_of[g] {
                let cv = am * mv[g] + bk * kv[g];
                rhs[f] = load_vector[g] - (ma[g] + cv + f_int[g]);
            }
        }

        // K_eff = (1 + a1·βK)·K_t + (a0 + a1·αM)·M（自由 dof 缩减）
        let ck = 1.0 + a1 * bk;
        let cm = a0 + a1 * am;
        let mut trip: Vec<(usize, usize, f64)> = Vec::with_capacity(k_trip.len() + m_trip.len());
        for (i, j, v) in &k_trip {
            if let (Some(a), Some(b)) = (free_of[*i], free_of[*j]) {
                trip.push((a, b, ck * v));
            }
        }
        for (i, j, v) in &m_trip {
            if let (Some(a), Some(b)) = (free_of[*i], free_of[*j]) {
                trip.push((a, b, cm * v));
            }
        }

        let du = feajs_numerics::solve(solver, nfree, &trip, &rhs)?;

        // u += Δu（自由 dof）
        let mut norm2 = 0.0f64;
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node_mut(*tag)?;
            for (d, disp) in n.disp.iter_mut().enumerate() {
                let g = i * ndf + d;
                if let Some(f) = free_of[g] {
                    *disp += du[f];
                    norm2 += du[f] * du[f];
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

    // ---- 收尾：由最终 u 写回 vel / accel；反力；提交 ----
    let mut u = vec![0.0f64; ndof];
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node(*tag)?;
        for d in 0..ndf {
            u[i * ndf + d] = n.disp[d];
        }
    }
    let mut acc = vec![0.0f64; ndof];
    let mut vel = vec![0.0f64; ndof];
    for g in 0..ndof {
        let du = u[g] - u_n[g];
        acc[g] = a0 * du - a2 * v_n[g] - a3 * a_n[g];
        vel[g] = a1 * du + c_v * v_n[g] + c_a * a_n[g];
    }
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for (d, (vv, aa)) in n.vel.iter_mut().zip(n.accel.iter_mut()).enumerate() {
            let g = i * ndf + d;
            *vv = vel[g];
            *aa = acc[g];
        }
    }
    // 反力 R = f_int + M a + C v − P（固定 dof 上即支座反力；自由 dof ≈ 0）
    let k_trip = assemble_tangent(domain)?;
    let f_int = assemble_internal_force(domain, &pos)?;
    let kv = matvec(ndof, &k_trip, &vel);
    let mv = matvec(ndof, &m_trip, &vel);
    let ma = matvec(ndof, &m_trip, &acc);
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for (d, r) in n.reaction.iter_mut().enumerate() {
            let g = i * ndf + d;
            let cv = am * mv[g] + bk * kv[g];
            *r = f_int[g] + ma[g] + cv - load_vector[g];
        }
    }
    domain.commit_state()?;

    Ok(RunStats {
        steps: 1,
        iterations: vec![iterations],
        time: 0.0,
    })
}

/// 稀疏三元组乘向量：`y[i] = Σ_{(i,j,v)} v·x[j]`（重复项累加；调用方须传入完整条目——不会自动补对称项）。
fn matvec(n: usize, trip: &[(usize, usize, f64)], x: &[f64]) -> Vec<f64> {
    let mut y = vec![0.0f64; n];
    for &(i, j, v) in trip {
        y[i] += v * x[j];
    }
    y
}

#[cfg(test)]
mod tests {
    use super::*;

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
        assert!(Rayleigh::new(0.1, 0.0).is_ok());
        assert_eq!(Rayleigh::new(-0.1, 0.0).unwrap_err().code(), "badArgs");
        assert_eq!(
            Rayleigh::new(0.0, f64::NAN).unwrap_err().code(),
            "nonFinite"
        );
        assert_eq!(
            Newmark::default(),
            Newmark {
                gamma: 0.5,
                beta: 0.25
            }
        );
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
}
