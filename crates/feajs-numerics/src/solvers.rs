// SPDX-License-Identifier: MIT OR Apache-2.0
//! 线性方程组解法器（faer 0.24 适配）。
//!
//! 映射（ADR-0002）：
//!
//! | solver 字符串 | 实现 |
//! |---|---|
//! | `bandGeneral` | 带状 LU（部分主元，`banded.rs`；M3-04）；带宽过大（`n·(2kl+ku+1) > 4e6`）回退 faer sparse LU |
//! | `sparseGeneral` | faer sparse LU（+AMD 排序） |
//! | `bandSPD` / `profileSPD` | faer sparse LLT（对称）；失败或不称 → 回退 sparse LU |
//! | `sparseSYM` | 同 LLT 路径（faer 0.24 高层 solver 无 sparse LDLT → 回退 `sparse LU`） |
//! | `fullGeneral` | faer dense partial-pivoting LU |
//! | `diagonal` | 自写 |

use faer::linalg::solvers::Solve;
use faer::sparse::{SparseColMat, Triplet};
use faer::{Mat, Side};
use feajs_core::FeaError;

/// 线性解法器种类（对应 solver 字符串）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolverKind {
    BandGeneral,
    BandSpd,
    FullGeneral,
    ProfileSpd,
    SparseGeneral,
    SparseSym,
    Diagonal,
}

impl SolverKind {
    /// 解析 solver 字符串；未知 → `badArgs`。
    pub fn parse(s: &str) -> Result<Self, FeaError> {
        Ok(match s {
            "bandGeneral" => Self::BandGeneral,
            "bandSPD" => Self::BandSpd,
            "fullGeneral" => Self::FullGeneral,
            "profileSPD" => Self::ProfileSpd,
            "sparseGeneral" => Self::SparseGeneral,
            "sparseSYM" => Self::SparseSym,
            "diagonal" => Self::Diagonal,
            other => {
                return Err(FeaError::bad_args(format!(
                    "unknown solver: {other:?} (expected bandGeneral|bandSPD|fullGeneral|profileSPD|sparseGeneral|sparseSYM|diagonal)"
                )))
            }
        })
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            Self::BandGeneral => "bandGeneral",
            Self::BandSpd => "bandSPD",
            Self::FullGeneral => "fullGeneral",
            Self::ProfileSpd => "profileSPD",
            Self::SparseGeneral => "sparseGeneral",
            Self::SparseSym => "sparseSYM",
            Self::Diagonal => "diagonal",
        }
    }
}

fn check_input(n: usize, triplets: &[(usize, usize, f64)], rhs: &[f64]) -> Result<(), FeaError> {
    if rhs.len() != n {
        return Err(FeaError::bad_args(format!(
            "solve: rhs length {} != n {n}",
            rhs.len()
        )));
    }
    for (k, &(i, j, v)) in triplets.iter().enumerate() {
        if i >= n || j >= n {
            return Err(FeaError::bad_args(format!(
                "solve: triplet {k} index ({i},{j}) out of bounds for n={n}"
            )));
        }
        if !v.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "solve: triplet {k} value = {v}"
            )));
        }
    }
    if rhs.iter().any(|x| !x.is_finite()) {
        return Err(FeaError::NonFinite("solve: rhs".to_string()));
    }
    Ok(())
}

fn to_sparse(
    n: usize,
    triplets: &[(usize, usize, f64)],
) -> Result<SparseColMat<usize, f64>, FeaError> {
    let trips: Vec<Triplet<usize, usize, f64>> = triplets
        .iter()
        .map(|&(i, j, v)| Triplet::new(i, j, v))
        .collect();
    SparseColMat::<usize, f64>::try_new_from_triplets(n, n, &trips)
        .map_err(|e| FeaError::Other(format!("sparse matrix creation failed: {e:?}")))
}

fn solve_sparse_lu(
    a: &SparseColMat<usize, f64>,
    n: usize,
    rhs: &[f64],
) -> Result<Vec<f64>, FeaError> {
    let lu = a
        .sp_lu()
        .map_err(|_| FeaError::Singular { stage: "solve" })?;
    let mut x = Mat::<f64>::from_fn(n, 1, |i, _| rhs[i]);
    lu.solve_in_place(x.as_mut());
    Ok((0..n).map(|i| x[(i, 0)]).collect())
}

/// 检查坐标三元组表示的矩阵是否（数值）对称，±`2e-12` 相对容差。
fn is_symmetric(n: usize, triplets: &[(usize, usize, f64)]) -> bool {
    use std::collections::HashMap;
    let mut acc: HashMap<(usize, usize), f64> = HashMap::with_capacity(triplets.len());
    for &(i, j, v) in triplets {
        *acc.entry((i, j)).or_insert(0.0) += v;
    }
    for (&(i, j), &v) in &acc {
        if i == j {
            continue;
        }
        if i >= n || j >= n {
            return false;
        }
        let w = acc.get(&(j, i)).copied().unwrap_or(0.0);
        let scale = v.abs().max(w.abs()).max(1.0);
        if (v - w).abs() > 2e-12 * scale {
            return false;
        }
    }
    true
}

/// 输入校验 + 带宽检测（单遍，M3-08）：语义与 `check_input` + `bandwidth` 完全相同。
fn check_input_and_bandwidth(
    n: usize,
    triplets: &[(usize, usize, f64)],
    rhs: &[f64],
) -> Result<(usize, usize), FeaError> {
    if rhs.len() != n {
        return Err(FeaError::bad_args(format!(
            "solve: rhs length {} != n {n}",
            rhs.len()
        )));
    }
    let mut kl = 0usize;
    let mut ku = 0usize;
    for (k, &(i, j, v)) in triplets.iter().enumerate() {
        if i >= n || j >= n {
            return Err(FeaError::bad_args(format!(
                "solve: triplet {k} index ({i},{j}) out of bounds for n={n}"
            )));
        }
        if !v.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "solve: triplet {k} value = {v}"
            )));
        }
        kl = kl.max(i.saturating_sub(j));
        ku = ku.max(j.saturating_sub(i));
    }
    if rhs.iter().any(|x| !x.is_finite()) {
        return Err(FeaError::NonFinite("solve: rhs".to_string()));
    }
    Ok((kl, ku))
}

/// `BandGeneral` 快速路径的复用缓冲版本（M3-08）：输入校验与 [`solve`] 同语义；成功返回
/// `Ok(true)` 并把解写入 `x`（全有限）；带宽超限需要回退 sparse LU 时返回 `Ok(false)`。
pub fn solve_banded_general_into(
    n: usize,
    triplets: &[(usize, usize, f64)],
    rhs: &[f64],
    band: &mut Vec<f64>,
    piv: &mut Vec<usize>,
    x: &mut Vec<f64>,
) -> Result<bool, FeaError> {
    let (kl, ku) = check_input_and_bandwidth(n, triplets, rhs)?;
    crate::banded::solve_banded_lu_into(n, kl, ku, triplets, rhs, band, piv, x)
}

/// 解 `A x = b`。
///
/// `triplets` = 非零元 `(row, col, val)`（行/列 0-based；重复项相加）。
pub fn solve(
    kind: SolverKind,
    n: usize,
    triplets: &[(usize, usize, f64)],
    rhs: &[f64],
) -> Result<Vec<f64>, FeaError> {
    check_input(n, triplets, rhs)?;
    if n == 0 {
        return Ok(Vec::new());
    }
    let x = match kind {
        SolverKind::Diagonal => {
            let mut diag = vec![0.0f64; n];
            for &(i, j, v) in triplets {
                if i == j {
                    diag[i] += v;
                }
            }
            let mut x = vec![0.0f64; n];
            for i in 0..n {
                if diag[i].abs() < 1e-300 {
                    return Err(FeaError::Singular { stage: "solve" });
                }
                x[i] = rhs[i] / diag[i];
            }
            x
        }
        SolverKind::FullGeneral => {
            let mut dense = vec![0.0f64; n * n];
            for &(i, j, v) in triplets {
                dense[i * n + j] += v;
            }
            let a = Mat::<f64>::from_fn(n, n, |i, j| dense[i * n + j]);
            let lu = a.partial_piv_lu();
            let mut x = Mat::<f64>::from_fn(n, 1, |i, _| rhs[i]);
            lu.solve_in_place(x.as_mut());
            (0..n).map(|i| x[(i, 0)]).collect()
        }
        SolverKind::BandGeneral => {
            let (kl, ku) = crate::banded::bandwidth(n, triplets);
            match crate::banded::solve_banded_lu(n, kl, ku, triplets, rhs)? {
                Some(x) => x,
                // 带宽过大（稠密）→ 回退 faer sparse LU
                None => {
                    let a = to_sparse(n, triplets)?;
                    solve_sparse_lu(&a, n, rhs)?
                }
            }
        }
        SolverKind::SparseGeneral => {
            let a = to_sparse(n, triplets)?;
            solve_sparse_lu(&a, n, rhs)?
        }
        SolverKind::BandSpd | SolverKind::ProfileSpd | SolverKind::SparseSym => {
            let a = to_sparse(n, triplets)?;
            let mut out = None;
            if is_symmetric(n, triplets) {
                if let Ok(llt) = a.sp_cholesky(Side::Lower) {
                    let mut x = Mat::<f64>::from_fn(n, 1, |i, _| rhs[i]);
                    llt.solve_in_place(x.as_mut());
                    out = Some((0..n).map(|i| x[(i, 0)]).collect::<Vec<f64>>());
                }
            }
            // SPD 路径不适用（非对称 / 非正定 / 奇异）→ 回退 sparse LU
            match out {
                Some(x) => x,
                None => solve_sparse_lu(&a, n, rhs)?,
            }
        }
    };
    // 奇异矩阵在 LU/LLT 下可能不报错，而是解出 inf/NaN → 统一判为 singular
    if x.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::Singular { stage: "solve" });
    }
    Ok(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn a2() -> Vec<(usize, usize, f64)> {
        // [[4, -1], [-1, 3]]  (SPD)
        vec![(0, 0, 4.0), (1, 1, 3.0), (0, 1, -1.0), (1, 0, -1.0)]
    }

    #[test]
    fn all_kinds_agree_on_2x2() {
        let b = [1.0, 2.0];
        // x = [5/11, 9/11]
        let expect = [5.0 / 11.0, 9.0 / 11.0];
        for kind in [
            SolverKind::BandGeneral,
            SolverKind::SparseGeneral,
            SolverKind::BandSpd,
            SolverKind::ProfileSpd,
            SolverKind::SparseSym,
            SolverKind::FullGeneral,
        ] {
            let x = solve(kind, 2, &a2(), &b).unwrap();
            for k in 0..2 {
                assert!(
                    (x[k] - expect[k]).abs() < 1e-13,
                    "{kind:?}: x[{k}] = {}",
                    x[k]
                );
            }
        }
    }

    #[test]
    fn diagonal_solver() {
        let t = vec![(0, 0, 2.0), (1, 1, 4.0), (0, 1, 99.0)];
        let x = solve(SolverKind::Diagonal, 2, &t, &[6.0, 8.0]).unwrap();
        assert_eq!(x, vec![3.0, 2.0]);
        // zero diagonal → singular
        let t2 = vec![(0, 0, 0.0), (1, 1, 1.0)];
        assert!(matches!(
            solve(SolverKind::Diagonal, 2, &t2, &[1.0, 1.0]),
            Err(FeaError::Singular { .. })
        ));
    }

    #[test]
    fn singular_system_is_reported() {
        // [[1,1],[1,1]] 奇异
        let t = vec![(0, 0, 1.0), (1, 1, 1.0), (0, 1, 1.0), (1, 0, 1.0)];
        for kind in [
            SolverKind::BandGeneral,
            SolverKind::BandSpd,
            SolverKind::SparseSym,
            SolverKind::SparseGeneral,
        ] {
            let r = solve(kind, 2, &t, &[1.0, 2.0]);
            assert!(
                matches!(r, Err(FeaError::Singular { .. })) || r.is_err(),
                "{kind:?} should fail on singular matrix, got {r:?}"
            );
        }
    }

    #[test]
    fn input_validation() {
        assert!(matches!(
            SolverKind::parse("bogus"),
            Err(FeaError::BadArgs(_))
        ));
        assert_eq!(
            SolverKind::parse("bandGeneral").unwrap().as_str(),
            "bandGeneral"
        );
        assert!(matches!(
            solve(SolverKind::FullGeneral, 2, &a2(), &[1.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            solve(SolverKind::BandGeneral, 2, &[(5, 0, 1.0)], &[1.0, 1.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            solve(SolverKind::BandGeneral, 2, &[(0, 0, f64::NAN)], &[1.0, 1.0]),
            Err(FeaError::NonFinite(_))
        ));
    }

    #[test]
    fn empty_system() {
        for kind in [SolverKind::BandGeneral, SolverKind::FullGeneral] {
            assert_eq!(solve(kind, 0, &[], &[]).unwrap(), Vec::<f64>::new());
        }
    }

    // 逐位独立参考（直接复刻旧 `pos` 版算法）见 `banded::tests::optimized_indexing_matches_reference_bitwise`；
    // 本测试锁定 `solve_banded_general_into` 与 `solve` 结果一致、缓冲复用与错误语义（两者共享 `solve_banded_lu_into`）。
    #[test]
    fn banded_scratch_matches_solve_and_reuse() {
        let n = 3usize;
        let t = vec![
            (0, 0, 4.0),
            (0, 1, -1.0),
            (1, 0, -1.0),
            (1, 1, 3.0),
            (1, 2, -2.0),
            (2, 1, -2.0),
            (2, 2, 5.0),
        ];
        let rhs = [1.0, 2.0, 3.0];
        let x_ref = solve(SolverKind::BandGeneral, n, &t, &rhs).unwrap();
        let mut band = Vec::new();
        let mut piv = Vec::new();
        let mut x = Vec::new();
        assert!(solve_banded_general_into(n, &t, &rhs, &mut band, &mut piv, &mut x).unwrap());
        assert_eq!(x.len(), x_ref.len());
        for i in 0..n {
            assert_eq!(x_ref[i].to_bits(), x[i].to_bits(), "x[{i}]");
        }
        // 复用缓冲再解一次仍逐位一致
        for v in x.iter_mut() {
            *v = f64::NAN;
        }
        assert!(solve_banded_general_into(n, &t, &rhs, &mut band, &mut piv, &mut x).unwrap());
        for i in 0..n {
            assert_eq!(x_ref[i].to_bits(), x[i].to_bits(), "reused x[{i}]");
        }
        // 错误语义与 solve 一致
        let e = solve_banded_general_into(n, &t, &[1.0], &mut band, &mut piv, &mut x).unwrap_err();
        assert_eq!(e.code(), "badArgs");
        let e =
            solve_banded_general_into(n, &[(0, 0, f64::NAN)], &rhs, &mut band, &mut piv, &mut x)
                .unwrap_err();
        assert_eq!(e.code(), "nonFinite");
        // n = 0 空系统
        x.clear();
        assert!(solve_banded_general_into(0, &[], &[], &mut band, &mut piv, &mut x).unwrap());
        assert!(x.is_empty());
    }
}
