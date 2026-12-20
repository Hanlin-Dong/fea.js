// SPDX-License-Identifier: MIT OR Apache-2.0
//! 2D 梁单元质量矩阵公共工具（M3-07）：局部集中 / Euler–Bernoulli 一致质量 + `Tᵀ M_l T` 到全局。
//!
//! 供 `ElasticBeamColumn2D`（M3-02）、`DispBeamColumn2D` / `ForceBeamColumn2D`（M3-07）共用。
//! 局部 dof 序 `[u1, v1, θ1, u2, v2, θ2]`；`T` 同 `Linear2D` 变换（`u_local = T u_global`）；
//! 公式出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*,
//! 4th ed. (2002) §11.4；Przemieniecki, *Theory of Matrix Structural Analysis* (1968) §10。

const NDOF2: usize = 6;

/// 局部 6×6 质量矩阵；`l` = 杆长，`m` = 单元总质量 `rho · A · L`，`consistent` = 一致（`false` = 集中）。
///
/// - 集中：平动 dof（`u1, v1, u2, v2`）各 `m/2`，转动 dof（`θ1, θ2`）0；
/// - 一致：轴向 `[u1, u2]` = `m/6·[[2, 1], [1, 2]]`；弯曲 `[v1, θ1, v2, θ2]` =
///   `m/420·[[156, 22L, 54, −13L], [22L, 4L², 13L, −3L²], [54, 13L, 156, −22L], [−13L, −3L², −22L, 4L²]]`
///   （Euler–Bernoulli，无转动惯量项）。
#[allow(clippy::needless_range_loop)]
pub(crate) fn local_mass_2d(l: f64, m: f64, consistent: bool) -> [[f64; NDOF2]; NDOF2] {
    let mut ml = [[0.0f64; NDOF2]; NDOF2];
    if consistent {
        // 轴向一致质量
        ml[0][0] = m / 3.0;
        ml[3][3] = m / 3.0;
        ml[0][3] = m / 6.0;
        ml[3][0] = m / 6.0;
        // 弯曲一致质量（局部 dof [v1, θ1, v2, θ2] = [1, 2, 4, 5]）
        let coef = [
            [156.0, 22.0 * l, 54.0, -13.0 * l],
            [22.0 * l, 4.0 * l * l, 13.0 * l, -3.0 * l * l],
            [54.0, 13.0 * l, 156.0, -22.0 * l],
            [-13.0 * l, -3.0 * l * l, -22.0 * l, 4.0 * l * l],
        ];
        let idx = [1usize, 2, 4, 5];
        for a in 0..4 {
            for b in 0..4 {
                ml[idx[a]][idx[b]] = m / 420.0 * coef[a][b];
            }
        }
    } else {
        // 集中质量：每节点平动 dof m/2、转动 0
        for d in [0usize, 1, 3, 4] {
            ml[d][d] = m / 2.0;
        }
    }
    ml
}

/// `Linear2D` 的 6×6 变换 `T`（`u_local = T u_global`；`c = dx/L`, `s = dy/L`）。
fn transform_matrix(c: f64, s: f64) -> [[f64; NDOF2]; NDOF2] {
    let mut t = [[0.0; NDOF2]; NDOF2];
    t[0][0] = c;
    t[0][1] = s;
    t[1][0] = -s;
    t[1][1] = c;
    t[2][2] = 1.0;
    t[3][3] = c;
    t[3][4] = s;
    t[4][3] = -s;
    t[4][4] = c;
    t[5][5] = 1.0;
    t
}

/// 全局质量矩阵 `M_g = Tᵀ M_l T`（`c = dx/L`, `s = dy/L`）。
#[allow(clippy::needless_range_loop)]
pub(crate) fn global_mass_2d(c: f64, s: f64, ml: &[[f64; NDOF2]; NDOF2]) -> [[f64; NDOF2]; NDOF2] {
    let t = transform_matrix(c, s);
    let mut tmp = [[0.0f64; NDOF2]; NDOF2];
    for r in 0..NDOF2 {
        for k in 0..NDOF2 {
            let mut sum = 0.0;
            for p in 0..NDOF2 {
                sum += ml[r][p] * t[p][k];
            }
            tmp[r][k] = sum;
        }
    }
    let mut out = [[0.0f64; NDOF2]; NDOF2];
    for r in 0..NDOF2 {
        for k in 0..NDOF2 {
            let mut sum = 0.0;
            for p in 0..NDOF2 {
                sum += t[p][r] * tmp[p][k];
            }
            out[r][k] = sum;
        }
    }
    out
}
