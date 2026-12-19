// SPDX-License-Identifier: MIT OR Apache-2.0
//! 基准（M0 spike 转正）：faer 0.24 sparse direct solvers on a 3-dof/node grid pattern
//! (same sparsity shape as a 2D plane/frame model).
//!
//! Run: cargo run --release -p feajs-numerics --example bench_sparse

use faer::linalg::solvers::Solve;
use faer::sparse::{SparseColMat, Triplet};
use faer::{Mat, Side};
use std::time::Instant;

fn grid_triplets(m: usize) -> (usize, Vec<Triplet<usize, usize, f64>>) {
    // m x m nodes, 3 dof/node → n = 3 m². Block pattern: diag 4·I3, neighbour blocks −I3.
    let n = 3 * m * m;
    let mut t: Vec<Triplet<usize, usize, f64>> = Vec::with_capacity(m * m * 9 * 3);
    for iy in 0..m {
        for ix in 0..m {
            let node = iy * m + ix;
            // Dirichlet boundary (+1 on the boundary diagonal) → SPD.
            let diag = if ix == 0 || iy == 0 || ix + 1 == m || iy + 1 == m {
                5.0
            } else {
                4.0
            };
            for c in 0..3 {
                t.push(Triplet::new(3 * node + c, 3 * node + c, diag));
            }
            let mut off = |nx: usize, ny: usize| {
                let nb = ny * m + nx;
                for c in 0..3 {
                    // symmetric pair
                    t.push(Triplet::new(3 * node + c, 3 * nb + c, -1.0));
                    t.push(Triplet::new(3 * nb + c, 3 * node + c, -1.0));
                }
            };
            if ix + 1 < m {
                off(ix + 1, iy);
            }
            if iy + 1 < m {
                off(ix, iy + 1);
            }
        }
    }
    (n, t)
}

fn main() {
    for m in [18usize, 58, 183] {
        let (n, triplets) = grid_triplets(m);
        let n_trip = triplets.len();

        let t0 = Instant::now();
        let mat = SparseColMat::<usize, f64>::try_new_from_triplets(n, n, &triplets).unwrap();
        let t_build = t0.elapsed();

        let rhs: Vec<f64> = (0..n).map(|i| ((i % 7) as f64) - 3.0).collect();
        let mut x = Mat::<f64>::from_fn(n, 1, |i, _| rhs[i]);

        let t1 = Instant::now();
        let llt = mat.sp_cholesky(Side::Lower).unwrap();
        let t_fac = t1.elapsed();

        let t2 = Instant::now();
        llt.solve_in_place(x.as_mut());
        let t_solve = t2.elapsed();

        // residual ‖A x − b‖∞ (triplet loop, no faer)
        let xv: Vec<f64> = (0..n).map(|i| x[(i, 0)]).collect();
        let mut r = vec![0.0f64; n];
        for t in &triplets {
            r[t.row] += t.val * xv[t.col];
        }
        for i in 0..n {
            r[i] -= rhs[i];
        }
        let res = r.iter().fold(0.0f64, |a, b| a.max(b.abs()));

        // sparse LU (= bandGeneral path)
        let t3 = Instant::now();
        let lu = mat.sp_lu().unwrap();
        let t_lufac = t3.elapsed();
        let mut y = Mat::<f64>::from_fn(n, 1, |i, _| rhs[i]);
        let t4 = Instant::now();
        lu.solve_in_place(y.as_mut());
        let t_lusolve = t4.elapsed();

        println!(
            "n={n:>7} (m={m})  nnz={n_trip} | build {t_build:>8.1?} | LLT {t_fac:>9.2?} + solve {t_solve:>7.2?} (res {res:.1e}) | LU {t_lufac:>9.2?} + solve {t_lusolve:>7.2?}"
        );
    }
}
