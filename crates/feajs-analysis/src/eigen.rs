// SPDX-License-Identifier: MIT OR Apache-2.0
//! 自写广义特征值 / 模态求解（M7-02）：自由 dof 上 `K φ = λ M φ`（`K` = 当前切线刚度，
//! `M` = 节点对角质量 + 单元质量）。
//!
//! 算法（稠密、纯自写、无新外部依赖；`K` 正定假定）：
//! 1. `K` 经 Cholesky 分解 `K = L Lᵀ`（主元 ≤ 相对阈值 `1e-12·max_diag` → `badArgs`：「K not positive definite」）；
//! 2. 构造 `C = L⁻¹ M L⁻ᵀ`（对称，两次三角求解；对 `M` 对称化）；
//! 3. 循环 Jacobi 对称特征分解 `C = V diag(μ) Vᵀ`（逐对 Givens 旋转，最多 100 轮扫描；
//!    100 轮后仍未达 `off ≤ 1e-15·‖diag‖` → `FeaError::Convergence { test: "Jacobi" }`，不静默）；
//! 4. 取最大 μ → `λ = 1/μ`（升序 λ 对应降序 μ）；`φ = L⁻ᵀ y`；
//! 5. 振型 M-归一 `φᵀ M φ = 1`（最大分量取正号）；固定 dof 补 0 写回全 dof 向量。
//!
//! 复杂度 O(n³)（稠密，`n` = 自由 dof 数；`n ≤ 300` 可接受）；`K` 非 SPD / 奇异（机构 / 未约束刚体模态）
//! / `M` 全零 / 隔板 → 明确 `FeaError`。**真正只读**：切线/质量装配在 `Domain` 克隆上进行
//! （`update` 只改克隆里的单元 trial 状态）→ 原 `Domain` 与 `toJSON()` 逐位不变（含冷启动时
//! Truss `length/dir` 查询缓存与材料 trial 状态），不 commit、不改 `time` / 位移。

#![allow(clippy::needless_range_loop)]

use feajs_core::{Domain, FeaError, Tag};

use crate::static_analysis::{assemble_mass_matrix, assemble_tangent, free_dof_map};

/// 特征值 / 模态结果（M7-02）。
#[derive(Clone, Debug)]
pub struct EigenResult {
    /// 特征值 λ（`K φ = λ M φ`，升序）。
    pub eigenvalues: Vec<f64>,
    /// 圆频率 `ω = √λ`（rad/s，升序）。
    pub frequencies: Vec<f64>,
    /// 周期 `T = 2π/ω = 1/f`（s）。
    pub periods: Vec<f64>,
    /// 振型（每个长度 = `ndof = 节点数 × ndf`，节点 tag 升序 × ndf；固定 dof 处为 0）；
    /// M-归一 `φᵀ M φ = 1`；最大幅值分量取正号。
    pub eigenvectors: Vec<Vec<f64>>,
    /// 自由 dof 数（= `K` / `M` 自由子空间维数）。
    pub num_free: usize,
}

/// 对称矩阵的 Cholesky 分解 `A = L Lᵀ`（下三角 `L`，行主序 `n×n`）。
///
/// 主元 `<= 1e-12 · max_diag` 或非有限 → `badArgs`（消息含 `not positive definite`）。
fn cholesky(a: &[Vec<f64>], what: &str) -> Result<Vec<Vec<f64>>, FeaError> {
    let n = a.len();
    let mut max_diag = 0.0f64;
    for i in 0..n {
        if !a[i][i].is_finite() {
            return Err(FeaError::NonFinite(format!(
                "{what}: non-finite diagonal entry at row {i}"
            )));
        }
        max_diag = max_diag.max(a[i][i].abs());
    }
    if max_diag <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "{what}: K not positive definite (zero diagonal)"
        )));
    }
    let piv_tol = 1e-12 * max_diag;
    let mut l = vec![vec![0.0f64; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let mut sum = a[i][j];
            for p in 0..j {
                sum -= l[i][p] * l[j][p];
            }
            if i == j {
                if !sum.is_finite() || sum <= piv_tol {
                    return Err(FeaError::bad_args(format!(
                        "{what}: K not positive definite (Cholesky pivot {sum:.3e} <= threshold {piv_tol:.3e} at row {i}); the model may have a mechanism or unconstrained rigid-body modes"
                    )));
                }
                l[i][i] = sum.sqrt();
            } else {
                l[i][j] = sum / l[j][j];
            }
        }
    }
    Ok(l)
}

/// `C = L⁻¹ M L⁻ᵀ`（`M` 对称；`L` 下三角，`C` 对称化后返回）。
fn congruence(l: &[Vec<f64>], m: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let n = l.len();
    // B = L⁻¹ M：逐列前代
    let mut b = vec![vec![0.0f64; n]; n];
    for col in 0..n {
        for i in 0..n {
            let mut s = m[i][col];
            for p in 0..i {
                s -= l[i][p] * b[p][col];
            }
            b[i][col] = s / l[i][i];
        }
    }
    // C = B L⁻ᵀ：逐行求解 x L = B_row（x = C_row）
    let mut c = vec![vec![0.0f64; n]; n];
    for i in 0..n {
        for j in 0..n {
            let mut s = b[i][j];
            for k in 0..j {
                s -= c[i][k] * l[j][k];
            }
            c[i][j] = s / l[j][j];
        }
    }
    // 对称化
    for i in 0..n {
        for j in (i + 1)..n {
            let v = 0.5 * (c[i][j] + c[j][i]);
            c[i][j] = v;
            c[j][i] = v;
        }
    }
    c
}

/// 循环 Jacobi 对称特征分解：返回 `Ok((μ 向量, V 矩阵))`，`A V = V diag(μ)`（`V` 列 = 特征向量）。
///
/// 每轮扫描对所有 `p < q` 做 Givens 旋转消去 `a[p][q]`；非对角 Frobenius 范数
/// `<= 1e-15 · ‖diag‖` 时停止（最多 `max_sweeps` 轮，生产调用 100）。结束后复算 off-diag
/// 并检查：未收敛返回 `FeaError::Convergence { iter: max_sweeps, norm: off, test: "Jacobi" }`，
/// 不静默返回未完全对角化的结果。
fn jacobi(a_in: &[Vec<f64>], max_sweeps: usize) -> Result<(Vec<f64>, Vec<Vec<f64>>), FeaError> {
    let n = a_in.len();
    let mut a = a_in.to_vec();
    let mut v = vec![vec![0.0f64; n]; n];
    for i in 0..n {
        v[i][i] = 1.0;
    }
    let off_and_diag = |a: &[Vec<f64>]| -> (f64, f64) {
        let mut off2 = 0.0f64;
        let mut diag2 = 0.0f64;
        for p in 0..a.len() {
            diag2 += a[p][p] * a[p][p];
            for q in (p + 1)..a.len() {
                off2 += a[p][q] * a[p][q];
            }
        }
        (off2.sqrt(), diag2.sqrt())
    };
    for _sweep in 0..max_sweeps {
        let (off, diag) = off_and_diag(&a);
        if off == 0.0 || off <= 1e-15 * diag.max(1e-300) {
            break;
        }
        for p in 0..n {
            for q in (p + 1)..n {
                let apq = a[p][q];
                if apq == 0.0 {
                    continue;
                }
                let app = a[p][p];
                let aqq = a[q][q];
                // 跳过相对已可忽略的小非对角元（避免无意义旋转）
                if apq.abs() <= 1e-18 * (app.abs() + aqq.abs()).max(1e-300) {
                    continue;
                }
                let tau = (aqq - app) / (2.0 * apq);
                let t = if tau >= 0.0 {
                    1.0 / (tau + (1.0 + tau * tau).sqrt())
                } else {
                    -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;
                // A ← Jᵀ A J
                for k in 0..n {
                    if k != p && k != q {
                        let akp = a[k][p];
                        let akq = a[k][q];
                        let np = c * akp - s * akq;
                        let nq = s * akp + c * akq;
                        a[k][p] = np;
                        a[p][k] = np;
                        a[k][q] = nq;
                        a[q][k] = nq;
                    }
                }
                a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
                a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
                a[p][q] = 0.0;
                a[q][p] = 0.0;
                // V ← V J
                for k in 0..n {
                    let vkp = v[k][p];
                    let vkq = v[k][q];
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }
    // 循环结束后复算非对角范数：未收敛（例如病态输入 / max_sweeps 不足）→ 明确报错
    let (off, diag) = off_and_diag(&a);
    if !off.is_finite() || !diag.is_finite() {
        return Err(FeaError::NonFinite(format!(
            "eigen Jacobi: non-finite residual (off = {off}, diag = {diag})"
        )));
    }
    if off != 0.0 && off > 1e-15 * diag.max(1e-300) {
        return Err(FeaError::Convergence {
            iter: max_sweeps,
            norm: off,
            test: "Jacobi",
        });
    }
    let mus: Vec<f64> = (0..n).map(|i| a[i][i]).collect();
    Ok((mus, v))
}

/// 稠密 n×n 对称矩阵三元组装配（自由 dof 子空间；重复项相加，对称化）。
pub(crate) fn assemble_dense(
    trip: &[(usize, usize, f64)],
    free_of: &[Option<usize>],
    nfree: usize,
    what: &str,
) -> Result<Vec<Vec<f64>>, FeaError> {
    let mut a = vec![vec![0.0f64; nfree]; nfree];
    for &(i, j, val) in trip {
        if !val.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "{what}: non-finite matrix entry"
            )));
        }
        if let (Some(r), Some(c)) = (free_of[i], free_of[j]) {
            a[r][c] += val;
        }
    }
    for i in 0..nfree {
        for j in (i + 1)..nfree {
            let v = 0.5 * (a[i][j] + a[j][i]);
            a[i][j] = v;
            a[j][i] = v;
        }
    }
    Ok(a)
}

/// 求解自由 dof 上的广义特征问题 `K φ = λ M φ`（M7-02；自写 Cholesky + 循环 Jacobi）。
///
/// - `K` = 当前切线刚度（`assemble_tangent`，自由 dof 子矩阵）；`M` = 节点对角质量 + 单元质量
///   （`assemble_mass_matrix`）；固定 dof 不进入自由 dof；`rigidDiaphragm` 非空 → `unimplemented`。
/// - `num_modes`：`1..=n_free`；0 / 越界 / 无自由 dof → `badArgs`。
/// - `K` 非正定 / 奇异（机构 / 无约束刚体模态）→ `badArgs`（消息含 `not positive definite`）。
/// - `M` 全零 → `badArgs`；`M` 奇异（无质量 dof）导致可用正特征值不足 `num_modes` → `badArgs`。
/// - 不改 committed 状态 / `time`；不 commit（返回振型为全 dof 向量，固定 dof 处为 0）。
pub fn solve_eigen(domain: &mut Domain, num_modes: usize) -> Result<EigenResult, FeaError> {
    if num_modes == 0 {
        return Err(FeaError::bad_args("eigen: numModes must be >= 1"));
    }
    if domain.has_constraints() {
        return Err(FeaError::Unimplemented(
            "eigen with rigidDiaphragm/equalDOF/rigidLink/penalty constraints is not supported"
                .to_string(),
        ));
    }
    let ndf = domain.ndf;
    let order: Vec<Tag> = domain.node_order();
    let ndof = order.len() * ndf;
    let (free_of, nfree) = free_dof_map(domain, &order)?;
    if nfree == 0 {
        return Err(FeaError::bad_args(
            "eigen: no free dofs (all dofs are fixed)",
        ));
    }
    if num_modes > nfree {
        return Err(FeaError::bad_args(format!(
            "eigen: numModes {num_modes} exceeds number of free dofs {nfree}"
        )));
    }

    // ---- 切线刚度 K（当前状态；在 Domain 克隆上装配，原 Domain 逐位不变） ----
    // `assemble_tangent` 会调用单元 `update`（同步 trial 状态/查询缓存）；克隆隔离保证
    // `eigen` 真正只读：冷启动时 Truss `length/dir` 与材料 trial 状态均不变，`toJSON()` 逐位一致。
    let mut work = domain.clone();
    let k_trip = assemble_tangent(&mut work)?;
    let k = assemble_dense(&k_trip, &free_of, nfree, "eigen K")?;
    // ---- 质量矩阵 M（节点对角质量 + 单元质量；同样在克隆上装配） ----
    let m_trip = assemble_mass_matrix(&mut work)?;
    let m = assemble_dense(&m_trip, &free_of, nfree, "eigen M")?;
    let mut m_max = 0.0f64;
    for i in 0..nfree {
        for j in 0..nfree {
            m_max = m_max.max(m[i][j].abs());
        }
    }
    if m_max <= 0.0 {
        return Err(FeaError::bad_args(
            "eigen: mass matrix is zero — assign node masses (node.mass) or element rho",
        ));
    }

    // ---- Cholesky K = L Lᵀ → C = L⁻¹ M L⁻ᵀ → Jacobi ----
    let l = cholesky(&k, "eigen")?;
    let c = congruence(&l, &m);
    if c.iter().any(|row| row.iter().any(|v| !v.is_finite())) {
        return Err(FeaError::NonFinite(
            "eigen: non-finite congruence matrix C = L⁻¹ M L⁻ᵀ".to_string(),
        ));
    }
    let (mus, v) = jacobi(&c, 100)?;
    // μ 降序（= λ 升序）
    let mut idx: Vec<usize> = (0..nfree).collect();
    idx.sort_by(|&a, &b| {
        mus[b]
            .partial_cmp(&mus[a])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let mu_max = mus[idx[0]];
    if !mu_max.is_finite() || mu_max <= 0.0 {
        return Err(FeaError::bad_args(
            "eigen: no positive generalized eigenvalues (M is zero or K is not positive definite)",
        ));
    }
    let mu_floor = 1e-13 * mu_max;
    let n_pos = mus.iter().filter(|&&mu| mu > mu_floor).count();
    if n_pos < num_modes {
        return Err(FeaError::bad_args(format!(
            "eigen: only {n_pos} positive generalized eigenvalues available (M may be singular / have massless dofs); requested numModes={num_modes}"
        )));
    }

    let mut eigenvalues = Vec::with_capacity(num_modes);
    let mut frequencies = Vec::with_capacity(num_modes);
    let mut periods = Vec::with_capacity(num_modes);
    let mut eigenvectors = Vec::with_capacity(num_modes);
    for &mi in idx.iter().take(num_modes) {
        let mu = mus[mi];
        if mu <= mu_floor {
            return Err(FeaError::bad_args(format!(
                "eigen: only {n_pos} positive generalized eigenvalues available (M may be singular / have massless dofs); requested numModes={num_modes}"
            )));
        }
        let lambda = 1.0 / mu;
        if !lambda.is_finite() || lambda <= 0.0 {
            return Err(FeaError::bad_args(
                "eigen: non-positive or non-finite eigenvalue (K not positive definite?)",
            ));
        }
        // φ = L⁻ᵀ y（y = V 的第 mi 列）：Lᵀ φ = y 回代
        let y: Vec<f64> = (0..nfree).map(|i| v[i][mi]).collect();
        let mut phi = vec![0.0f64; nfree];
        for i in (0..nfree).rev() {
            let mut s = y[i];
            for kk in (i + 1)..nfree {
                s -= l[kk][i] * phi[kk];
            }
            phi[i] = s / l[i][i];
        }
        // M-归一：φᵀ M φ = 1
        let mut mphi = vec![0.0f64; nfree];
        for i in 0..nfree {
            let mut s = 0.0;
            for j in 0..nfree {
                s += m[i][j] * phi[j];
            }
            mphi[i] = s;
        }
        let mnorm2: f64 = (0..nfree).map(|i| phi[i] * mphi[i]).sum();
        if !mnorm2.is_finite() || mnorm2 <= 0.0 {
            return Err(FeaError::bad_args(
                "eigen: mode shape has zero/non-finite M-norm (M may be singular)",
            ));
        }
        let scale = 1.0 / mnorm2.sqrt();
        for p in &mut phi {
            *p *= scale;
        }
        // 符号约定：最大幅值分量为正
        let mut imax = 0usize;
        for i in 1..nfree {
            if phi[i].abs() > phi[imax].abs() {
                imax = i;
            }
        }
        if phi[imax] < 0.0 {
            for p in &mut phi {
                *p = -*p;
            }
        }
        // 全 dof 振型（固定 dof = 0）
        let mut full = vec![0.0f64; ndof];
        for g in 0..ndof {
            if let Some(r) = free_of[g] {
                full[g] = phi[r];
            }
        }
        let omega = lambda.sqrt();
        let f = omega / (2.0 * std::f64::consts::PI);
        eigenvalues.push(lambda);
        frequencies.push(omega);
        periods.push(1.0 / f);
        eigenvectors.push(full);
    }

    Ok(EigenResult {
        eigenvalues,
        frequencies,
        periods,
        eigenvectors,
        num_free: nfree,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cholesky_and_jacobi_on_small_matrix() {
        // K = [[2,1],[1,2]] SPD；L = [[√2, 0],[1/√2, √(3/2)]]
        let k = vec![vec![2.0, 1.0], vec![1.0, 2.0]];
        let l = cholesky(&k, "test").unwrap();
        assert!((l[0][0] - 2f64.sqrt()).abs() < 1e-14);
        assert!((l[1][0] - 1.0 / 2f64.sqrt()).abs() < 1e-14);
        assert!((l[1][1] - 1.5f64.sqrt()).abs() < 1e-14);
        // 非正定
        let bad = vec![vec![1.0, 2.0], vec![2.0, 1.0]];
        assert!(matches!(cholesky(&bad, "test"), Err(FeaError::BadArgs(_))));

        // Jacobi 对称矩阵 [[2,1],[1,2]] → 特征值 3, 1
        let (mus, v) = jacobi(&k, 100).unwrap();
        let mut sorted = mus.clone();
        sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!((sorted[0] - 1.0).abs() < 1e-13);
        assert!((sorted[1] - 3.0).abs() < 1e-13);
        // 残差 A v = μ v
        for col in 0..2 {
            let mu = mus[col];
            for row in 0..2 {
                let lhs: f64 = (0..2).map(|kk| k[row][kk] * v[kk][col]).sum();
                assert!((lhs - mu * v[row][col]).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn jacobi_reports_non_convergence_when_sweeps_exhausted() {
        // 3×3 稠密对称矩阵：1 轮扫描不足以消去全部非对角元 → Convergence(test = "Jacobi")
        let a = vec![
            vec![4.0, 1.0, 0.5],
            vec![1.0, 3.0, 0.2],
            vec![0.5, 0.2, 2.0],
        ];
        let err = jacobi(&a, 1).expect_err("1 sweep must not converge on dense 3x3");
        assert_eq!(err.code(), "convergence", "unexpected error: {err}");
        assert!(err.to_string().contains("Jacobi"), "{err}");
        // 足够扫描轮数 → 收敛并与 max_sweeps 无关
        let (mus, _v) = jacobi(&a, 100).unwrap();
        let (mus_more, _v2) = jacobi(&a, 200).unwrap();
        for i in 0..3 {
            assert!((mus[i] - mus_more[i]).abs() < 1e-12);
        }
    }

    #[test]
    fn cholesky_relative_pivot_threshold_is_documented_limit() {
        // 相对阈值 piv_tol = 1e-12 · max_diag：对比度 1e-11 通过，1e-12 / 1e-13 被拒绝为
        // badArgs("not positive definite")（doc: M7-02 §6 已知限制，不误判为模型机构）。
        let ok = vec![vec![1.0, 0.0], vec![0.0, 1e-11]];
        assert!(cholesky(&ok, "test").is_ok());
        for eps in [1e-12, 1e-13] {
            let rejected = vec![vec![1.0, 0.0], vec![0.0, eps]];
            let err = cholesky(&rejected, "test").expect_err("pivot below relative threshold");
            assert_eq!(err.code(), "badArgs");
            assert!(err.to_string().contains("not positive definite"), "{err}");
        }
    }
}
