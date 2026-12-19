// SPDX-License-Identifier: MIT OR Apache-2.0
//! 带状 LU（部分主元）— `BandGeneral` 的快速路径（M3-04 性能）。
//!
//! 对 `A x = b`，由三元组得带宽 `kl = max(i − j)`（下带宽）、`ku = max(j − i)`（上带宽）；
//! 若 `n · (2·kl + ku + 1) ≤ BAND_STORAGE_LIMIT`，用行主序带状存储做带部分主元的高斯消元
//! （与 LAPACK `dgbtrf` 同款布局：行 `i` 存列 `i−kl ..= i+kl+ku`，宽 `2kl+ku+1`；
//! 行交换引入的 fill-in 计入多出的 `kl` 条超对角线），否则返回 `None` 让调用方回退 faer sparse LU。
//!
//! 复杂度：分解 `O(n·kl·(kl+ku))`，前代/回代 `O(n·(kl+ku))`；三对角（`kl=ku=1`）即 `O(n)`。

use feajs_core::FeaError;

/// 带状存储上限（f64 个数）：`n·(2kl+ku+1) > 4e6` → 回退 sparse LU（约 32 MB）。
pub(crate) const BAND_STORAGE_LIMIT: usize = 4_000_000;

/// 由三元组求带宽 `(kl, ku)`（重复/零元不影响上界）。
pub(crate) fn bandwidth(n: usize, triplets: &[(usize, usize, f64)]) -> (usize, usize) {
    let mut kl = 0usize;
    let mut ku = 0usize;
    for &(i, j, _) in triplets {
        if i >= n || j >= n {
            continue; // check_input 已拦截越界；这里仅防御
        }
        kl = kl.max(i.saturating_sub(j));
        ku = ku.max(j.saturating_sub(i));
    }
    (kl, ku)
}

#[inline]
fn pos(width: usize, kl: usize, i: usize, j: usize) -> usize {
    i * width + (j + kl - i)
}

/// 解 `A x = b`（`A` 带宽 `(kl, ku)`，`triplets` 重复项相加）。
///
/// - `Ok(Some(x))`：已解（保证 `x` 全有限；主元为 0 → `Singular`）；
/// - `Ok(None)`：`n·(2kl+ku+1) > BAND_STORAGE_LIMIT` → 调用方回退。
pub(crate) fn solve_banded_lu(
    n: usize,
    kl: usize,
    ku: usize,
    triplets: &[(usize, usize, f64)],
    rhs: &[f64],
) -> Result<Option<Vec<f64>>, FeaError> {
    let width = 2 * kl + ku + 1;
    match n.checked_mul(width) {
        Some(size) if size <= BAND_STORAGE_LIMIT => {}
        _ => return Ok(None),
    }
    let mut band = vec![0.0f64; n * width];
    for &(i, j, v) in triplets {
        band[pos(width, kl, i, j)] += v;
    }
    // `piv[k]` = 第 k 步选中的主元行（LAPACK `dgbtrf` 语义：行交换只作用于列 ≥ k，
    // 早先的 L 乘子留在原位 → 前代时须按 k 顺序**交替**执行「交换 b」与「消去」）。
    let mut piv: Vec<usize> = (0..n).collect();
    for k in 0..n {
        // ---- 部分主元：行 k..=min(k+kl, n−1) 中列 k 绝对值最大者 ----
        let imax = (k + kl).min(n - 1);
        let mut p = k;
        let mut best = band[pos(width, kl, k, k)].abs();
        for i in (k + 1)..=imax {
            let v = band[pos(width, kl, i, k)].abs();
            if v > best {
                best = v;
                p = i;
            }
        }
        if best == 0.0 || !best.is_finite() {
            return Err(FeaError::Singular { stage: "solve" });
        }
        let jmax = (k + kl + ku).min(n - 1);
        piv[k] = p;
        if p != k {
            for j in k..=jmax {
                let a = pos(width, kl, k, j);
                let b = pos(width, kl, p, j);
                band.swap(a, b);
            }
        }
        // ---- 消元（乘子写入 L 位置）----
        let pivot = band[pos(width, kl, k, k)];
        for i in (k + 1)..=imax {
            let ik = pos(width, kl, i, k);
            let f = band[ik] / pivot;
            band[ik] = f;
            if f != 0.0 {
                for j in (k + 1)..=jmax {
                    let akj = band[pos(width, kl, k, j)];
                    band[pos(width, kl, i, j)] -= f * akj;
                }
            }
        }
    }
    // ---- 前代（LAPACK `dgbtrs` 式）：按步 k 先交换 b[k] ↔ b[piv[k]]，再减去列 k 的乘子 ----
    let mut x = rhs.to_vec();
    for k in 0..n {
        let p = piv[k];
        if p != k {
            x.swap(k, p);
        }
        let xk = x[k];
        let imax = (k + kl).min(n - 1);
        for i in (k + 1)..=imax {
            let f = band[pos(width, kl, i, k)];
            x[i] -= f * xk;
        }
    }
    // ---- 回代 U x = y（上带宽 kl+ku；对角在偏移 kl）----
    for i in (0..n).rev() {
        let jmax = (i + kl + ku).min(n - 1);
        let mut s = x[i];
        for j in (i + 1)..=jmax {
            s -= band[pos(width, kl, i, j)] * x[j];
        }
        x[i] = s / band[pos(width, kl, i, i)];
    }
    if x.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::Singular { stage: "solve" });
    }
    Ok(Some(x))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tridiag(n: usize, diag: f64, off: f64) -> Vec<(usize, usize, f64)> {
        let mut t = Vec::new();
        for i in 0..n {
            t.push((i, i, diag));
            if i + 1 < n {
                t.push((i, i + 1, off));
                t.push((i + 1, i, off));
            }
        }
        t
    }

    #[test]
    fn bandwidth_detection() {
        let t = tridiag(5, 4.0, -1.0);
        assert_eq!(bandwidth(5, &t), (1, 1));
        let t2 = vec![(0, 3, 1.0), (4, 1, 2.0), (2, 2, 3.0)];
        assert_eq!(bandwidth(5, &t2), (3, 3));
    }

    #[test]
    fn tridiagonal_matches_residual() {
        let n = 40;
        let t = tridiag(n, 4.0, -1.0);
        let rhs: Vec<f64> = (0..n).map(|i| (i as f64) * 0.25 - 3.0).collect();
        let x = solve_banded_lu(n, 1, 1, &t, &rhs).unwrap().unwrap();
        // 残差 ‖A x − b‖∞
        let mut r = vec![0.0f64; n];
        for &(i, j, v) in &t {
            r[i] += v * x[j];
        }
        let err = r
            .iter()
            .zip(&rhs)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0f64, f64::max);
        assert!(err < 1e-12, "residual = {err}");
    }

    #[test]
    fn pivoting_handles_zero_diagonal() {
        // [[0, 1], [1, 0]] x = [2, 3] → x = [3, 2]
        let t = vec![(0, 1, 1.0), (1, 0, 1.0)];
        let (kl, ku) = bandwidth(2, &t);
        assert_eq!((kl, ku), (1, 1));
        let x = solve_banded_lu(2, kl, ku, &t, &[2.0, 3.0])
            .unwrap()
            .unwrap();
        assert!((x[0] - 3.0).abs() < 1e-15 && (x[1] - 2.0).abs() < 1e-15);
    }

    #[test]
    fn nonsymmetric_band_with_fill_in() {
        // kl=2, ku=1：下带宽大于上带宽 → 行交换后 fill-in 需落入多出的 kl 条超对角线
        let n = 8;
        let mut t: Vec<(usize, usize, f64)> = (0..n).map(|i| (i, i, 6.0 + i as f64)).collect();
        for i in 0..n {
            if i + 1 < n {
                t.push((i, i + 1, 1.0));
            }
            if i + 2 < n {
                t.push((i + 2, i, -0.5));
            }
            if i + 1 < n {
                t.push((i + 1, i, 2.0)); // 制造下带宽 2 的非对称性
            }
        }
        let rhs: Vec<f64> = (0..n).map(|i| 1.0 + (i as f64).sin()).collect();
        let x = solve_banded_lu(n, 2, 1, &t, &rhs).unwrap().unwrap();
        let mut r = vec![0.0f64; n];
        for &(i, j, v) in &t {
            r[i] += v * x[j];
        }
        let err = r
            .iter()
            .zip(&rhs)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0f64, f64::max);
        assert!(err < 1e-11, "residual = {err}");
    }

    #[test]
    fn random_banded_residuals_mixed_bandwidths() {
        // 伪随机（LCG）带状矩阵：kl ∈ {0,1,2,3}, ku ∈ {0,1,2}，行和占优 → 非奇异
        let mut seed = 12345u64;
        let mut rnd = move || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((seed >> 33) as f64) / ((1u64 << 31) as f64) - 0.5
        };
        for &(kl, ku) in &[(0usize, 0usize), (1, 0), (0, 2), (2, 1), (3, 2), (1, 1)] {
            let n = 25;
            let mut t = Vec::new();
            for i in 0..n {
                t.push((i, i, 4.0 + rnd()));
                for d in 1..=kl {
                    if i >= d {
                        t.push((i, i - d, rnd()));
                    }
                }
                for d in 1..=ku {
                    if i + d < n {
                        t.push((i, i + d, rnd()));
                    }
                }
            }
            let rhs: Vec<f64> = (0..n).map(|_| rnd() * 10.0).collect();
            let x = solve_banded_lu(n, kl, ku, &t, &rhs)
                .unwrap()
                .unwrap_or_else(|| panic!("kl={kl} ku={ku}: should not fall back"));
            let mut r = vec![0.0f64; n];
            for &(i, j, v) in &t {
                r[i] += v * x[j];
            }
            let err = r
                .iter()
                .zip(&rhs)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0f64, f64::max);
            assert!(err < 1e-11, "kl={kl} ku={ku}: residual {err}");
        }
    }

    #[test]
    fn zero_pivot_is_singular() {
        // 第二列全零
        let t = vec![(0, 0, 2.0)];
        let e = solve_banded_lu(2, 0, 0, &t, &[1.0, 1.0]).unwrap_err();
        assert_eq!(e.code(), "singular");
    }

    #[test]
    fn oversized_band_falls_back() {
        // n=5000, kl=ku=600 → width=1801 → 9e6 > 4e6 → None（回退 sparse LU）
        let n = 5000;
        let t = vec![(0, 0, 1.0), (n - 1, 0, 1.0)]; // kl = n−1 → width 巨大
        let (kl, ku) = bandwidth(n, &t);
        assert!(kl >= 1000);
        let out = solve_banded_lu(n, kl, ku, &t, &vec![0.0; n]).unwrap();
        assert!(out.is_none());
    }
}
