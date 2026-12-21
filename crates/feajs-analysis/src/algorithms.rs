// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-04 静力收敛算法核心（clean-room，自写）：`NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`。
//!
//! 本模块只负责抽象迭代：变量 `x ∈ R^n`、牛顿方程右端 `r(x)`（满足 `J(x) δx = r`）与（可选）雅可比 `J(x)`。
//! 具体积分器（`LoadControl` / `MinUnbalDispNorm` / `DisplacementControl` 及刚性隔板投影）
//! 在 `static_analysis.rs` 中提供 `eval` 闭包：把 `x` 写入模型状态并按需装配 `r` 与 `J`。
//! `ArcLength` 仅支持既有 `NewtonRaphson` / `ModifiedNewton` 路径（不接入本模块的新算法）。
//!
//! 约定（与既有 `NewtonRaphson` / `ModifiedNewton` 整数/数值一致）：
//! - 令 `F(x) = f_int − P`（`J = ∂F/∂x`），则 `r = −F = P − f_int`（或增广系统的等价右端）。
//! - Newton 方向 `d = J⁻¹ r`；Broyden / BFGS 维护 `H ≈ J⁻¹`，方向 `d = H r`。
//! - 割线对：`s = α d`（实际步长），`y = r_old − r_new = F_new − F_old`。
//! - `Broyden`（good Broyden，逆更新）：`H ← H + ((s − H y) sᵀ H) / (sᵀ H y)`；`sᵀ H y` 近 0 → 跳过更新。
//! - `BFGS`（逆 Hessian 更新）：`ρ = 1/(yᵀ s)`，`H ← (I − ρ s yᵀ) H (I − ρ y sᵀ) + ρ s sᵀ`；
//!   `yᵀ s ≤ 0` 或近 0 → 跳过更新（保持正定性/上一 H）。两者每步开始时 `H₀ = J(x₀)⁻¹`（稠密高斯-约当求逆）。
//! - `NewtonLineSearch`：每迭代 `J d = r`，沿 `d` 做 Armijo 型回溯（`‖r(u+αd)‖₂ ≤ (1 − 1e-4·α)·r_ref`，
//!   `r_ref` = 最近 10 步接受残差范数的最大值（GLL 非单调放宽，单步历史时即 `‖r(u)‖₂`），
//!   初始 `α = 1`，失败则 `α ← max(η·α, min_alpha)`；全部不满足时取已试候选中残差最小者；
//!   试算失败（材料/装配错误）视为该 `α` 不可行并继续回退）。每次线搜索试算装配一次 `f_int`，不计入 `iterations`。
//! - `KrylovNewton`：每迭代当前切线 Newton 方向 `d_k = J_k⁻¹ r_k`，对 Newton 不动点映射 `g(u) = u + d(u)`
//!   做 Anderson(m = max_dim) type-II 加速：维护最近 `m` 个评估对 `(v_j = g(u_j), d_j = g(u_j) − u_j)`，
//!   差分为 `Δv_i, Δd_i`；解小最小二乘 `min_γ ‖d_k − Σ γ_i Δd_i‖₂`（正规方程 + Tikhonov
//!   `1e-12·tr(A)/m`），候选 `u_AA = v_k − Σ γ_i Δv_i`。对 `v_k` 与 `u_AA` 各装配一次残差，
//!   取残差 2-范数较小者（平局取纯 Newton）；`max_dim = 1` 退化为 AA(1)（割线式加速）。
//!
//! 收敛测试由调用方以 [`Conv`] 指定：`LoadControl` / `MinUnbalDispNorm` 用步长范数 `‖αΔu‖₂ < tol`；
//! `DisplacementControl` 沿用积分器既有残差测试 `‖R_free‖₂ < tol`（因受控位移已给定）。
//! 不收敛 → `FeaError::Convergence { iter, norm, test }`（`test` 为算法名）；回滚由调用方外层完成。

use feajs_core::{Domain, FeaError};
use feajs_numerics::SolverKind;

/// 一次系统评估：`r` 为牛顿方程右端（长度 n），`jac` 为雅可比三元组（`tangent == false` 时为空）。
pub(crate) struct Eval {
    pub r: Vec<f64>,
    pub jac: Vec<(usize, usize, f64)>,
}

/// 收敛测试类别。
pub(crate) enum Conv<'a> {
    /// 每次更新后以步长范数判收敛（`‖αΔx‖₂ < tol`；LoadControl / MinUnbal）。
    Step {
        /// 从实际步长向量（变量空间）映射到物理范数。
        step_norm: &'a dyn Fn(&[f64]) -> f64,
    },
    /// 以残差范数判收敛（`conv_norm(r) < tol`；DisplacementControl）。
    Resid {
        /// 残差范数（`‖R_free‖₂`）。
        norm: &'a dyn Fn(&[f64]) -> f64,
        /// 至少完成多少次迭代后才允许判收敛（DC = 0）。
        min_iter: usize,
    },
}

/// 算法参数（已由校验层验证）。
#[derive(Clone, Copy, Debug)]
pub(crate) enum AlgoSpec {
    NewtonLineSearch { eta: f64, min_alpha: f64 },
    Broyden,
    Bfgs,
    KrylovNewton { max_dim: usize },
}

/// 迭代结果。
pub(crate) struct Outcome {
    pub x: Vec<f64>,
    pub iterations: usize,
    pub last_norm: f64,
}

/// 抽象系统评估闭包：`(domain, x, tangent) -> Eval`。
pub(crate) type EvalFn<'a> = dyn FnMut(&mut Domain, &[f64], bool) -> Result<Eval, FeaError> + 'a;

pub(crate) fn l2_norm(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

fn matvec(h: &[f64], n: usize, x: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0f64; n];
    for i in 0..n {
        let row = &h[i * n..(i + 1) * n];
        out[i] = dot(row, x);
    }
    out
}

/// 稠密矩阵求逆（`n×n`，部分主元 Gauss–Jordan；`triplets` 为 COO，重复位置累加）。
///
/// 复杂度 `O(n³)`（每步一次）；奇异 / 主元相对过小 → `FeaError::Singular { stage: "solve" }`。
pub(crate) fn invert_dense(
    n: usize,
    triplets: &[(usize, usize, f64)],
) -> Result<Vec<f64>, FeaError> {
    if n == 0 {
        return Ok(Vec::new());
    }
    let mut a = vec![0.0f64; n * n];
    for (k, &(i, j, v)) in triplets.iter().enumerate() {
        if i >= n || j >= n {
            return Err(FeaError::bad_args(format!(
                "invert_dense: triplet {k} index ({i},{j}) out of bounds for n={n}"
            )));
        }
        if !v.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "invert_dense: triplet {k} value = {v}"
            )));
        }
        a[i * n + j] += v;
    }
    let scale = a.iter().fold(0.0f64, |m, v| m.max(v.abs())).max(1e-300);
    let mut inv = vec![0.0f64; n * n];
    for i in 0..n {
        inv[i * n + i] = 1.0;
    }
    for k in 0..n {
        let mut piv = k;
        let mut best = a[k * n + k].abs();
        for r in (k + 1)..n {
            let v = a[r * n + k].abs();
            if v > best {
                best = v;
                piv = r;
            }
        }
        if !best.is_finite() || best <= 1e-14 * scale {
            return Err(FeaError::Singular { stage: "solve" });
        }
        if piv != k {
            for c in 0..n {
                a.swap(k * n + c, piv * n + c);
                inv.swap(k * n + c, piv * n + c);
            }
        }
        let piv_val = a[k * n + k];
        let inv_piv = 1.0 / piv_val;
        for c in 0..n {
            a[k * n + c] *= inv_piv;
            inv[k * n + c] *= inv_piv;
        }
        for r in 0..n {
            if r == k {
                continue;
            }
            let f = a[r * n + k];
            if f == 0.0 {
                continue;
            }
            for c in 0..n {
                a[r * n + c] -= f * a[k * n + c];
                inv[r * n + c] -= f * inv[k * n + c];
            }
        }
    }
    if inv.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite(
            "dense inverse produced non-finite entries".to_string(),
        ));
    }
    Ok(inv)
}

/// 小稠密线性方程 `A x = b`（部分主元高斯消去；用于 Anderson 正规方程）。
fn solve_dense_small(n: usize, a: &mut [f64], b: &mut [f64]) -> Option<Vec<f64>> {
    for k in 0..n {
        let mut piv = k;
        let mut best = a[k * n + k].abs();
        for r in (k + 1)..n {
            let v = a[r * n + k].abs();
            if v > best {
                best = v;
                piv = r;
            }
        }
        if !best.is_finite() || best <= 1e-300 {
            return None;
        }
        if piv != k {
            for c in 0..n {
                a.swap(k * n + c, piv * n + c);
            }
            b.swap(k, piv);
        }
        let p = a[k * n + k];
        for r in (k + 1)..n {
            let f = a[r * n + k] / p;
            if f == 0.0 {
                continue;
            }
            for c in k..n {
                a[r * n + c] -= f * a[k * n + c];
            }
            b[r] -= f * b[k];
        }
    }
    let mut x = vec![0.0f64; n];
    for i in (0..n).rev() {
        let mut s = b[i];
        for j in (i + 1)..n {
            s -= a[i * n + j] * x[j];
        }
        let p = a[i * n + i];
        if p == 0.0 || !p.is_finite() {
            return None;
        }
        x[i] = s / p;
    }
    if x.iter().any(|v| !v.is_finite()) {
        None
    } else {
        Some(x)
    }
}

/// 一次线搜索的结果。
struct Trial {
    x: Vec<f64>,
    r: Vec<f64>,
    alpha: f64,
}

/// Armijo 型回溯线搜索（`c = 1e-4`）：`‖r(x + α d)‖₂ ≤ (1 − c α) · r_norm`。
///
/// `r_norm` 为参考范数：`NewtonLineSearch` 传最近 10 步接受残差范数的最大值（GLL 非单调放宽，
/// 避免残差范数局部极小/软化非凸处线搜索停滞；历史只有当前步时退化为 `‖r(x)‖₂`）；
/// Broyden / BFGS 传当前 `‖r(x)‖₂`（单调回溯）。
/// 初始 `α = 1`，失败 `α ← max(eta·α, min_alpha)`；若全部不满足则取已试有限候选中残差最小者
/// （平局保留先出现者，即较大 α）。试算返回错误（非 `BadArgs`）视为该 α 不可行并继续回退；
/// 所有候选都失败时返回最后一个错误。接受候选后域状态保证处于该候选 `x`。
fn line_search(
    domain: &mut Domain,
    x: &[f64],
    d: &[f64],
    r_norm: f64,
    eta: f64,
    min_alpha: f64,
    eval: &mut EvalFn,
) -> Result<Trial, FeaError> {
    let mut alpha = 1.0f64;
    let mut best: Option<(f64, Vec<f64>, Vec<f64>, f64)> = None;
    let mut last_err: Option<FeaError> = None;
    loop {
        let x_try: Vec<f64> = x
            .iter()
            .zip(d.iter())
            .map(|(xi, di)| xi + alpha * di)
            .collect();
        match eval(domain, &x_try, false) {
            Ok(ev) => {
                let nr = l2_norm(&ev.r);
                let acceptable = nr.is_finite() && nr <= (1.0 - 1e-4 * alpha) * r_norm;
                if nr.is_finite() {
                    let better = match &best {
                        Some((_, _, _, bn)) => nr < *bn,
                        None => true,
                    };
                    if better {
                        best = Some((alpha, x_try.clone(), ev.r.clone(), nr));
                    }
                }
                if acceptable {
                    return Ok(Trial {
                        x: x_try,
                        r: ev.r,
                        alpha,
                    });
                }
            }
            Err(e) => {
                if matches!(e, FeaError::BadArgs(_)) {
                    return Err(e);
                }
                last_err = Some(e);
            }
        }
        if alpha <= min_alpha {
            break;
        }
        let next = (alpha * eta).max(min_alpha);
        if next >= alpha {
            break;
        }
        alpha = next;
    }
    if let Some((b_alpha, b_x, _, _)) = best {
        // 最后一个试算可能不在 b_x 处：重新评估使域状态落在接受候选上。
        let ev = eval(domain, &b_x, false)?;
        return Ok(Trial {
            x: b_x,
            r: ev.r,
            alpha: b_alpha,
        });
    }
    Err(last_err
        .unwrap_or_else(|| FeaError::NonFinite("line search: no finite trial point".to_string())))
}

/// Broyden 逆更新（good Broyden）：`H ← H + ((s − H y) sᵀ H)/(sᵀ H y)`。
///
/// `sᵀ H y` 近 0（相对 `‖s‖‖H y‖ ≤ 1e-14`）或结果非有限 → 跳过更新（保留原 H）。
fn broyden_update(h: &mut [f64], n: usize, s: &[f64], y: &[f64]) {
    let hy = matvec(h, n, y);
    let shy = dot(s, &hy);
    let scale = l2_norm(s) * l2_norm(&hy);
    if !shy.is_finite() || shy.abs() <= 1e-14 * scale.max(1e-300) {
        return;
    }
    let w: Vec<f64> = s
        .iter()
        .zip(hy.iter())
        .map(|(si, hyi)| (si - hyi) / shy)
        .collect();
    if w.iter().any(|v| !v.is_finite()) {
        return;
    }
    // sᵀ H（行向量）
    let mut sh = vec![0.0f64; n];
    for j in 0..n {
        let mut acc = 0.0;
        for i in 0..n {
            acc += s[i] * h[i * n + j];
        }
        sh[j] = acc;
    }
    if sh.iter().any(|v| !v.is_finite()) {
        return;
    }
    let old = h.to_vec();
    for i in 0..n {
        for j in 0..n {
            h[i * n + j] += w[i] * sh[j];
        }
    }
    if h.iter().any(|v| !v.is_finite()) {
        h.copy_from_slice(&old);
    }
}

/// BFGS 逆 Hessian 更新：`ρ = 1/(yᵀ s)`（`yᵀ s > 0` 且相对非近零时）。
/// 展开形式 `H + (ρ + ρ² yᵀHy) s sᵀ − ρ (s (yᵀH) + (Hy) sᵀ)`（不假设 H 对称；DC 增广雅可比非对称）。
fn bfgs_update(h: &mut [f64], n: usize, s: &[f64], y: &[f64]) {
    let sy = dot(s, y);
    let sn = l2_norm(s);
    let yn = l2_norm(y);
    if !sy.is_finite() || sy <= 1e-14 * (sn * yn).max(1e-300) {
        return;
    }
    let rho = 1.0 / sy;
    let hy = matvec(h, n, y);
    if hy.iter().any(|v| !v.is_finite()) {
        return;
    }
    // yᵀ H（行向量；不假设 H 对称——DisplacementControl 增广雅可比非对称）
    let mut yh = vec![0.0f64; n];
    for j in 0..n {
        let mut acc = 0.0;
        for i in 0..n {
            acc += y[i] * h[i * n + j];
        }
        yh[j] = acc;
    }
    if yh.iter().any(|v| !v.is_finite()) {
        return;
    }
    let yhy = dot(y, &hy);
    let yh_s = dot(&yh, s);
    let coef = rho + rho * rho * yhy;
    if !coef.is_finite() || !yh_s.is_finite() {
        return;
    }
    let old = h.to_vec();
    for i in 0..n {
        for j in 0..n {
            // (I − ρ s yᵀ) H (I − ρ y sᵀ) + ρ s sᵀ
            // = H + (ρ + ρ² yᵀHy) s sᵀ − ρ (s (yᵀH) + (Hy) sᵀ)
            h[i * n + j] += coef * s[i] * s[j] - rho * (s[i] * yh[j] + hy[i] * s[j]);
        }
    }
    if h.iter().any(|v| !v.is_finite()) {
        h.copy_from_slice(&old);
    }
}

/// Anderson(m) type-II 候选：根据历史评估对与当前 `(v, d)` 计算 `u_AA = v − Σ γ_i Δv_i`。
///
/// 历史 `hist` 保存最近最多 `max_dim` 个评估对 `(v_j = u_j + d_j, d_j)`。返回 `None` 表示
/// 无可用差分 / 正规方程病态 / 系数或候选非有限 → 调用方回退纯 Newton 候选 `v`。
fn aa_candidate(
    hist: &[(Vec<f64>, Vec<f64>)],
    v: &[f64],
    d: &[f64],
    max_dim: usize,
) -> Option<Vec<f64>> {
    let n = d.len();
    // evals = hist.len() + 1 → differences = hist.len()，至多取 max_dim 个。
    let mut count = hist.len();
    if count > max_dim {
        count = max_dim;
    }
    if count == 0 || max_dim == 0 {
        return None;
    }
    let evals_len = hist.len() + 1;
    let start = evals_len - count;
    let get_eval = |idx: usize| -> (&[f64], &[f64]) {
        if idx < hist.len() {
            (hist[idx].0.as_slice(), hist[idx].1.as_slice())
        } else {
            (v, d)
        }
    };
    let mut vcols: Vec<Vec<f64>> = Vec::with_capacity(count);
    let mut dcols: Vec<Vec<f64>> = Vec::with_capacity(count);
    for i in start..evals_len {
        let (vp, dp) = get_eval(i - 1);
        let (vc, dc) = get_eval(i);
        let mut dv = vec![0.0f64; n];
        let mut dd = vec![0.0f64; n];
        for k in 0..n {
            dv[k] = vc[k] - vp[k];
            dd[k] = dc[k] - dp[k];
        }
        if dd.iter().any(|z| !z.is_finite()) || dv.iter().any(|z| !z.is_finite()) {
            return None;
        }
        vcols.push(dv);
        dcols.push(dd);
    }
    let m = count;
    let mut a = vec![0.0f64; m * m];
    let mut b = vec![0.0f64; m];
    for i in 0..m {
        for j in 0..m {
            a[i * m + j] = dot(&dcols[i], &dcols[j]);
        }
        b[i] = dot(&dcols[i], d);
    }
    let trace: f64 = (0..m).map(|i| a[i * m + i]).sum();
    if !trace.is_finite() || trace <= 0.0 {
        return None;
    }
    let ridge = 1e-12 * trace / m as f64;
    for i in 0..m {
        a[i * m + i] += ridge;
    }
    let gamma = solve_dense_small(m, &mut a, &mut b)?;
    let g2: f64 = gamma.iter().map(|g| g * g).sum();
    if !g2.is_finite() || g2 > 1e12 {
        return None;
    }
    let mut cand = v.to_vec();
    for i in 0..m {
        let g = gamma[i];
        if g == 0.0 {
            continue;
        }
        for k in 0..n {
            cand[k] -= g * vcols[i][k];
        }
    }
    if cand.iter().any(|z| !z.is_finite()) {
        return None;
    }
    Some(cand)
}

/// 四种算法的统一入口（`tol` / `max_iter` / 参数已校验）。
#[allow(clippy::too_many_arguments)]
pub(crate) fn run_algorithm(
    domain: &mut Domain,
    n: usize,
    x0: Vec<f64>,
    solver: SolverKind,
    tol: f64,
    max_iter: usize,
    spec: AlgoSpec,
    test_name: &'static str,
    conv: Conv,
    eval: &mut EvalFn,
) -> Result<Outcome, FeaError> {
    match spec {
        AlgoSpec::NewtonLineSearch { eta, min_alpha } => run_nls(
            domain, n, x0, solver, tol, max_iter, eta, min_alpha, test_name, conv, eval,
        ),
        AlgoSpec::Broyden => run_quasi_newton(
            domain,
            n,
            x0,
            tol,
            max_iter,
            QuasiKind::Broyden,
            test_name,
            conv,
            eval,
        ),
        AlgoSpec::Bfgs => run_quasi_newton(
            domain,
            n,
            x0,
            tol,
            max_iter,
            QuasiKind::Bfgs,
            test_name,
            conv,
            eval,
        ),
        AlgoSpec::KrylovNewton { max_dim } => run_krylov(
            domain, n, x0, solver, tol, max_iter, max_dim, test_name, conv, eval,
        ),
    }
}

fn check_dim(n: usize, r: &[f64], what: &str) -> Result<(), FeaError> {
    if r.len() != n {
        return Err(FeaError::Other(format!(
            "{what}: residual length {} != n {n}",
            r.len()
        )));
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_nls(
    domain: &mut Domain,
    n: usize,
    x0: Vec<f64>,
    solver: SolverKind,
    tol: f64,
    max_iter: usize,
    eta: f64,
    min_alpha: f64,
    test_name: &'static str,
    conv: Conv,
    eval: &mut EvalFn,
) -> Result<Outcome, FeaError> {
    let mut x = x0;
    let mut iterations = 0usize;
    let mut last_norm = f64::INFINITY;
    // GLL 非单调线搜索参考历史（最近 10 步接受/当前残差范数）
    let mut r_hist: Vec<f64> = Vec::with_capacity(10);
    loop {
        let ev = eval(domain, &x, true)?;
        check_dim(n, &ev.r, test_name)?;
        if let Conv::Resid { norm, min_iter } = &conv {
            let cur = norm(&ev.r);
            last_norm = cur;
            if iterations >= *min_iter && cur < tol {
                return Ok(Outcome {
                    x,
                    iterations,
                    last_norm,
                });
            }
        }
        if iterations >= max_iter {
            return Err(FeaError::Convergence {
                iter: iterations,
                norm: last_norm,
                test: test_name,
            });
        }
        let d = feajs_numerics::solve(solver, n, &ev.jac, &ev.r)?;
        if d.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite(format!(
                "{test_name}: Newton direction is not finite"
            )));
        }
        let r_norm = l2_norm(&ev.r);
        if r_norm.is_finite() {
            if r_hist.len() >= 10 {
                r_hist.remove(0);
            }
            r_hist.push(r_norm);
        }
        let r_ref = r_hist.iter().fold(r_norm, |m, &v| m.max(v));
        let trial = line_search(domain, &x, &d, r_ref, eta, min_alpha, eval)?;
        iterations += 1;
        match &conv {
            Conv::Step { step_norm } => {
                let step: Vec<f64> = d.iter().map(|v| trial.alpha * v).collect();
                last_norm = step_norm(&step);
                if !last_norm.is_finite() {
                    return Err(FeaError::NonFinite(format!(
                        "{test_name}: step norm is not finite"
                    )));
                }
                if last_norm < tol {
                    return Ok(Outcome {
                        x: trial.x,
                        iterations,
                        last_norm,
                    });
                }
            }
            Conv::Resid { norm, min_iter } => {
                let cur = norm(&trial.r);
                last_norm = cur;
                if iterations >= *min_iter && cur < tol {
                    return Ok(Outcome {
                        x: trial.x,
                        iterations,
                        last_norm,
                    });
                }
            }
        }
        x = trial.x;
    }
}

#[derive(Clone, Copy)]
enum QuasiKind {
    Broyden,
    Bfgs,
}

#[allow(clippy::too_many_arguments)]
fn run_quasi_newton(
    domain: &mut Domain,
    n: usize,
    x0: Vec<f64>,
    tol: f64,
    max_iter: usize,
    kind: QuasiKind,
    test_name: &'static str,
    conv: Conv,
    eval: &mut EvalFn,
) -> Result<Outcome, FeaError> {
    let mut x = x0;
    let mut iterations = 0usize;
    let mut last_norm = f64::INFINITY;
    // 步首：装配切线 + 残差 → H₀ = J(x₀)⁻¹（每步重置；步内不再重装切线）。
    let initial = eval(domain, &x, true)?;
    check_dim(n, &initial.r, test_name)?;
    let mut h = invert_dense(n, &initial.jac)?;
    let mut r = initial.r;
    loop {
        if let Conv::Resid { norm, min_iter } = &conv {
            let cur = norm(&r);
            last_norm = cur;
            if iterations >= *min_iter && cur < tol {
                return Ok(Outcome {
                    x,
                    iterations,
                    last_norm,
                });
            }
        }
        if iterations >= max_iter {
            return Err(FeaError::Convergence {
                iter: iterations,
                norm: last_norm,
                test: test_name,
            });
        }
        let mut d = matvec(&h, n, &r);
        if d.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite(format!(
                "{test_name}: search direction is not finite"
            )));
        }
        let mut r_norm = l2_norm(&r);
        // 固定回溯保护（η = 0.5、α_min = 1e-4）：方向为下降时 α = 1 立即接受（不改变纯拟 Newton 迭代）；
        // 发散/过冲时回退，s = α d 与 y 仍满足割线方程。
        let mut trial = line_search(domain, &x, &d, r_norm, 0.5, 1e-4, eval)?;
        let mut trial_norm = l2_norm(&trial.r);
        // 拟 Newton 失效保护：接受步没有降低残差或被迫取 α_min（方向/逆矩阵失真、非凸折点等）
        // → 以当前切线重置 H ← J(x)⁻¹ 并用 Newton 方向重试一次（保持收敛性；不改变正常迭代）。
        if !trial_norm.is_finite() || trial_norm >= r_norm || trial.alpha <= 1e-4 * (1.0 + 1e-12) {
            let ev = eval(domain, &x, true)?;
            check_dim(n, &ev.r, test_name)?;
            r = ev.r;
            h = invert_dense(n, &ev.jac)?;
            r_norm = l2_norm(&r);
            d = matvec(&h, n, &r);
            if d.iter().any(|v| !v.is_finite()) {
                return Err(FeaError::NonFinite(format!(
                    "{test_name}: search direction is not finite"
                )));
            }
            trial = line_search(domain, &x, &d, r_norm, 0.5, 1e-4, eval)?;
            trial_norm = l2_norm(&trial.r);
            if !trial_norm.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "{test_name}: residual is not finite"
                )));
            }
        }
        let alpha = trial.alpha;
        let x_new = trial.x;
        let r_new = trial.r;
        iterations += 1;
        match &conv {
            Conv::Step { step_norm } => {
                let step: Vec<f64> = d.iter().map(|v| alpha * v).collect();
                last_norm = step_norm(&step);
                if !last_norm.is_finite() {
                    return Err(FeaError::NonFinite(format!(
                        "{test_name}: step norm is not finite"
                    )));
                }
                if last_norm < tol {
                    return Ok(Outcome {
                        x: x_new,
                        iterations,
                        last_norm,
                    });
                }
            }
            Conv::Resid { norm, min_iter } => {
                let cur = norm(&r_new);
                last_norm = cur;
                if iterations >= *min_iter && cur < tol {
                    return Ok(Outcome {
                        x: x_new,
                        iterations,
                        last_norm,
                    });
                }
            }
        }
        let s: Vec<f64> = d.iter().map(|v| alpha * v).collect();
        let y: Vec<f64> = r.iter().zip(r_new.iter()).map(|(a, b)| a - b).collect();
        match kind {
            QuasiKind::Broyden => broyden_update(&mut h, n, &s, &y),
            QuasiKind::Bfgs => bfgs_update(&mut h, n, &s, &y),
        }
        x = x_new;
        r = r_new;
    }
}

#[allow(clippy::too_many_arguments)]
fn run_krylov(
    domain: &mut Domain,
    n: usize,
    x0: Vec<f64>,
    solver: SolverKind,
    tol: f64,
    max_iter: usize,
    max_dim: usize,
    test_name: &'static str,
    conv: Conv,
    eval: &mut EvalFn,
) -> Result<Outcome, FeaError> {
    let mut x = x0;
    let mut iterations = 0usize;
    let mut last_norm = f64::INFINITY;
    // 历史保存最近 max_dim 个评估对 (v_j = u_j + d_j, d_j)。
    let mut hist: Vec<(Vec<f64>, Vec<f64>)> = Vec::with_capacity(max_dim);
    loop {
        let ev = eval(domain, &x, true)?;
        check_dim(n, &ev.r, test_name)?;
        if let Conv::Resid { norm, min_iter } = &conv {
            let cur = norm(&ev.r);
            last_norm = cur;
            if iterations >= *min_iter && cur < tol {
                return Ok(Outcome {
                    x,
                    iterations,
                    last_norm,
                });
            }
        }
        if iterations >= max_iter {
            return Err(FeaError::Convergence {
                iter: iterations,
                norm: last_norm,
                test: test_name,
            });
        }
        let d = feajs_numerics::solve(solver, n, &ev.jac, &ev.r)?;
        if d.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite(format!(
                "{test_name}: Newton direction is not finite"
            )));
        }
        let v: Vec<f64> = x.iter().zip(d.iter()).map(|(a, b)| a + b).collect();
        let aa = aa_candidate(&hist, &v, &d, max_dim);
        // 评估纯 Newton 候选 v（残差范数较小者胜出；平局取纯 Newton）。
        let pure = eval(domain, &v, false);
        let (chosen_x, chosen_r) = match pure {
            Ok(ev_v) => {
                let n_pure = l2_norm(&ev_v.r);
                let mut chosen_x = v.clone();
                let mut chosen_r = ev_v.r;
                if let Some(aa_x) = aa {
                    if aa_x.iter().zip(v.iter()).any(|(a, b)| a != b) {
                        if let Ok(ev_aa) = eval(domain, &aa_x, false) {
                            let n_aa = l2_norm(&ev_aa.r);
                            if n_aa.is_finite() && n_aa < n_pure {
                                chosen_x = aa_x;
                                chosen_r = ev_aa.r;
                            }
                        }
                    }
                }
                (chosen_x, chosen_r)
            }
            Err(e) => {
                if let Some(aa_x) = aa {
                    match eval(domain, &aa_x, false) {
                        Ok(ev_aa) => (aa_x, ev_aa.r),
                        Err(_) => return Err(e),
                    }
                } else {
                    return Err(e);
                }
            }
        };
        let step: Vec<f64> = chosen_x.iter().zip(x.iter()).map(|(a, b)| a - b).collect();
        iterations += 1;
        let mut done: Option<f64> = None;
        match &conv {
            Conv::Step { step_norm } => {
                last_norm = step_norm(&step);
                if !last_norm.is_finite() {
                    return Err(FeaError::NonFinite(format!(
                        "{test_name}: step norm is not finite"
                    )));
                }
                if last_norm < tol {
                    done = Some(last_norm);
                }
            }
            Conv::Resid { norm, min_iter } => {
                let cur = norm(&chosen_r);
                last_norm = cur;
                if iterations >= *min_iter && cur < tol {
                    done = Some(cur);
                }
            }
        }
        // 记录本次评估对 (v, d)，只保留最近 max_dim 个（下一次形成最多 max_dim 个差分）。
        if hist.len() >= max_dim {
            hist.remove(0);
        }
        hist.push((v, d));
        if let Some(nn) = done {
            // 确保域状态落在最终接受的 x 上（最后一次 eval 可能是另一个候选）。
            let _ = eval(domain, &chosen_x, false)?;
            return Ok(Outcome {
                x: chosen_x,
                iterations,
                last_norm: nn,
            });
        }
        x = chosen_x;
    }
}

/// 校验算法参数（`tol` / `max_iter` / `eta` / `min_alpha` / `max_dim`）；供各入口共用。
pub(crate) fn validate_fields(algorithm: crate::Algorithm) -> Result<(), FeaError> {
    use crate::Algorithm;
    match algorithm {
        Algorithm::Linear => Ok(()),
        Algorithm::NewtonRaphson { tol, max_iter }
        | Algorithm::ModifiedNewton { tol, max_iter }
        | Algorithm::Broyden { tol, max_iter }
        | Algorithm::BFGS { tol, max_iter } => {
            check_tol(tol)?;
            if max_iter == 0 {
                return Err(FeaError::bad_args("max_iter must be >= 1"));
            }
            Ok(())
        }
        Algorithm::NewtonLineSearch {
            tol,
            max_iter,
            eta,
            min_alpha,
        } => {
            check_tol(tol)?;
            if max_iter == 0 {
                return Err(FeaError::bad_args("max_iter must be >= 1"));
            }
            if !eta.is_finite() {
                return Err(FeaError::NonFinite(format!("eta = {eta}")));
            }
            if eta <= 0.0 || eta >= 1.0 {
                return Err(FeaError::bad_args(format!(
                    "eta must be in (0, 1), got {eta}"
                )));
            }
            if !min_alpha.is_finite() {
                return Err(FeaError::NonFinite(format!("min_alpha = {min_alpha}")));
            }
            if min_alpha <= 0.0 || min_alpha >= 1.0 {
                return Err(FeaError::bad_args(format!(
                    "min_alpha must be in (0, 1), got {min_alpha}"
                )));
            }
            Ok(())
        }
        Algorithm::KrylovNewton {
            tol,
            max_iter,
            max_dim,
        } => {
            check_tol(tol)?;
            if max_iter == 0 {
                return Err(FeaError::bad_args("max_iter must be >= 1"));
            }
            if max_dim < 1 {
                return Err(FeaError::bad_args(format!(
                    "max_dim must be in 1..=8, got {max_dim}"
                )));
            }
            if max_dim > 8 {
                return Err(FeaError::bad_args(format!(
                    "max_dim must be in 1..=8, got {max_dim}"
                )));
            }
            Ok(())
        }
    }
}

fn check_tol(tol: f64) -> Result<(), FeaError> {
    if !tol.is_finite() {
        return Err(FeaError::NonFinite(format!("convergence tol = {tol}")));
    }
    if tol <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "convergence tol must be > 0, got {tol}"
        )));
    }
    Ok(())
}
