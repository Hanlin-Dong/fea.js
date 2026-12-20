// SPDX-License-Identifier: MIT OR Apache-2.0
//! 8 节点三线性六面体（hex8）共用几何/荷载工具（`Brick` / `SSPbrick` 共用）。
//!
//! 节点局部顺序（与 OpenSees `stdBrick` / `SSPbrick` 一致）：
//! 底面 1-2-3-4 从 +z 俯视为逆时针，顶面 5-6-7-8 位于底面节点正上方：
//! ```text
//! 8-------7        5(-1,-1,+1)  6(+1,-1,+1)  7(+1,+1,+1)  8(-1,+1,+1)
//! |\      |\       1(-1,-1,-1)  2(+1,-1,-1)  3(+1,+1,-1)  4(-1,+1,-1)
//! | 5-----+-6
//! | |     | |      自然坐标 (ξ,η,ζ) ∈ [-1,1]^3；
//! 4-+-----3-+       N_i = 1/8 (1+ξ_i ξ)(1+η_i η)(1+ζ_i ζ)
//!   \|      \|
//!    1-------2
//! ```
//! 2×2×2 Gauss 积分顺序（与 OpenSees `Brick` 的 i/j/k 循环一致）：
//! ξ 最外层、η 中层、ζ 最内层，各坐标先 `−1/√3` 后 `+1/√3`。
//!
//! 3D 面号（1-based，`surfaceLoad face`）：面 1 = 1-2-3-4（ζ=−1）、面 2 = 5-6-7-8（ζ=+1）、
//! 面 3 = 1-2-6-5（η=−1）、面 4 = 2-3-7-6（ξ=+1）、面 5 = 3-4-8-7（η=+1）、
//! 面 6 = 4-1-5-8（ξ=−1）；每面四节点按环序给出。面荷载采用 2×2 Gauss 积分
//! `∫ Nᵀ t dA`（`|x_,r × x_,s|` 为面 Jacobian）。

use feajs_core::{FeaError, Tag};

pub(crate) const N_NODES: usize = 8;

/// 节点自然坐标符号（与 OpenSees hex8 节点顺序一致）。
const NODE_XI: [f64; N_NODES] = [-1.0, 1.0, 1.0, -1.0, -1.0, 1.0, 1.0, -1.0];
const NODE_ETA: [f64; N_NODES] = [-1.0, -1.0, 1.0, 1.0, -1.0, -1.0, 1.0, 1.0];
const NODE_ZETA: [f64; N_NODES] = [-1.0, -1.0, -1.0, -1.0, 1.0, 1.0, 1.0, 1.0];

/// 6 个面的局部节点索引（0-based；环序：面 1..6 见模块文档）。
pub(crate) const FACE_NODES: [[usize; 4]; 6] = [
    [0, 1, 2, 3],
    [4, 5, 6, 7],
    [0, 1, 5, 4],
    [1, 2, 6, 5],
    [2, 3, 7, 6],
    [3, 0, 4, 7],
];

/// 三线性形函数及其自然坐标导数：`(N, dN/dξ, dN/dη, dN/dζ)`。
pub(crate) fn shape(
    xi: f64,
    eta: f64,
    zeta: f64,
) -> (
    [f64; N_NODES],
    [f64; N_NODES],
    [f64; N_NODES],
    [f64; N_NODES],
) {
    let mut n = [0.0f64; N_NODES];
    let mut dxi = [0.0f64; N_NODES];
    let mut deta = [0.0f64; N_NODES];
    let mut dzeta = [0.0f64; N_NODES];
    for a in 0..N_NODES {
        let fx = 1.0 + NODE_XI[a] * xi;
        let fy = 1.0 + NODE_ETA[a] * eta;
        let fz = 1.0 + NODE_ZETA[a] * zeta;
        n[a] = 0.125 * fx * fy * fz;
        dxi[a] = 0.125 * NODE_XI[a] * fy * fz;
        deta[a] = 0.125 * NODE_ETA[a] * fx * fz;
        dzeta[a] = 0.125 * NODE_ZETA[a] * fx * fy;
    }
    (n, dxi, deta, dzeta)
}

/// 2×2×2 Gauss 点（顺序：ξ 外层、η 中层、ζ 内层，− 先 + 后）。权重均为 1。
pub(crate) fn gauss_points() -> [(f64, f64, f64); 8] {
    let g = 1.0 / 3.0_f64.sqrt();
    [
        (-g, -g, -g),
        (-g, -g, g),
        (-g, g, -g),
        (-g, g, g),
        (g, -g, -g),
        (g, -g, g),
        (g, g, -g),
        (g, g, g),
    ]
}

/// 2×2 Gauss 点（面/2D 用，权重 1）。
fn gauss_2x2() -> [(f64, f64); 4] {
    let g = 1.0 / 3.0_f64.sqrt();
    [(-g, -g), (g, -g), (g, g), (-g, g)]
}

/// Jacobian 行列式：`J[a][b] = ∂x_b/∂ξ_a`（行 = ξ,η,ζ；列 = x,y,z）。
fn det_jacobian(
    coords: &[[f64; 3]; N_NODES],
    dxi: &[f64; N_NODES],
    deta: &[f64; N_NODES],
    dzeta: &[f64; N_NODES],
) -> f64 {
    let mut j00 = 0.0;
    let mut j01 = 0.0;
    let mut j02 = 0.0;
    let mut j10 = 0.0;
    let mut j11 = 0.0;
    let mut j12 = 0.0;
    let mut j20 = 0.0;
    let mut j21 = 0.0;
    let mut j22 = 0.0;
    for a in 0..N_NODES {
        let x = coords[a][0];
        let y = coords[a][1];
        let z = coords[a][2];
        j00 += dxi[a] * x;
        j01 += dxi[a] * y;
        j02 += dxi[a] * z;
        j10 += deta[a] * x;
        j11 += deta[a] * y;
        j12 += deta[a] * z;
        j20 += dzeta[a] * x;
        j21 += dzeta[a] * y;
        j22 += dzeta[a] * z;
    }
    j00 * (j11 * j22 - j12 * j21) - j01 * (j10 * j22 - j12 * j20) + j02 * (j10 * j21 - j11 * j20)
}

/// 2×2×2 Gauss 点的几何数据（8×8 刚度/抗力/体荷载用）。
pub(crate) struct HexGaussGeom {
    pub det_j: [f64; 8],
    pub dndx: [[f64; N_NODES]; 8],
    pub dndy: [[f64; N_NODES]; 8],
    pub dndz: [[f64; N_NODES]; 8],
}

/// 计算 8 个 Gauss 点的 `detJ` 与全局导数，并校验几何有效性：
/// 在 27 点规则格（角点/边中点/面心/中心）与 8 个 Gauss 点处 `detJ > 0`（有限）。
/// 任一非正/非有限 → `badArgs`（翻转、退化或节点顺序错误）。
/// （热路径校验；`addElement` 预检另由 [`check_geometry`] 做 9³ 加密网格采样。）
pub(crate) fn gauss_geometry(
    tag: Tag,
    what: &str,
    coords: &[[f64; 3]; N_NODES],
) -> Result<HexGaussGeom, FeaError> {
    // 1) 27 点规则格（角点、边中点、面心、中心）——覆盖双线性/三线性映射的边界极值风险。
    for xi in [-1.0, 0.0, 1.0] {
        for eta in [-1.0, 0.0, 1.0] {
            for zeta in [-1.0, 0.0, 1.0] {
                let (_n, dxi, deta, dzeta) = shape(xi, eta, zeta);
                let det = det_jacobian(coords, &dxi, &deta, &dzeta);
                if !det.is_finite() || det <= 0.0 {
                    return Err(FeaError::bad_args(format!(
                        "{what} {tag}: non-positive Jacobian at sample point (ξ,η,ζ)=({xi},{eta},{zeta}) (clockwise/inverted/degenerate node order)"
                    )));
                }
            }
        }
    }
    // 2) 8 个 Gauss 点（积分点本身也必须 detJ > 0）。
    let mut geom = HexGaussGeom {
        det_j: [0.0; 8],
        dndx: [[0.0; N_NODES]; 8],
        dndy: [[0.0; N_NODES]; 8],
        dndz: [[0.0; N_NODES]; 8],
    };
    for (gp, (xi, eta, zeta)) in gauss_points().into_iter().enumerate() {
        let (_n, dxi, deta, dzeta) = shape(xi, eta, zeta);
        let mut j00 = 0.0;
        let mut j01 = 0.0;
        let mut j02 = 0.0;
        let mut j10 = 0.0;
        let mut j11 = 0.0;
        let mut j12 = 0.0;
        let mut j20 = 0.0;
        let mut j21 = 0.0;
        let mut j22 = 0.0;
        for a in 0..N_NODES {
            let x = coords[a][0];
            let y = coords[a][1];
            let z = coords[a][2];
            j00 += dxi[a] * x;
            j01 += dxi[a] * y;
            j02 += dxi[a] * z;
            j10 += deta[a] * x;
            j11 += deta[a] * y;
            j12 += deta[a] * z;
            j20 += dzeta[a] * x;
            j21 += dzeta[a] * y;
            j22 += dzeta[a] * z;
        }
        let det = j00 * (j11 * j22 - j12 * j21) - j01 * (j10 * j22 - j12 * j20)
            + j02 * (j10 * j21 - j11 * j20);
        if !det.is_finite() || det <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "{what} {tag}: non-positive Jacobian at Gauss point {gp} (clockwise/inverted/degenerate node order)"
            )));
        }
        geom.det_j[gp] = det;
        let inv00 = (j11 * j22 - j12 * j21) / det;
        let inv01 = (j02 * j21 - j01 * j22) / det;
        let inv02 = (j01 * j12 - j02 * j11) / det;
        let inv10 = (j12 * j20 - j10 * j22) / det;
        let inv11 = (j00 * j22 - j02 * j20) / det;
        let inv12 = (j02 * j10 - j00 * j12) / det;
        let inv20 = (j10 * j21 - j11 * j20) / det;
        let inv21 = (j01 * j20 - j00 * j21) / det;
        let inv22 = (j00 * j11 - j01 * j10) / det;
        for a in 0..N_NODES {
            let gx = dxi[a];
            let gy = deta[a];
            let gz = dzeta[a];
            geom.dndx[gp][a] = inv00 * gx + inv01 * gy + inv02 * gz;
            geom.dndy[gp][a] = inv10 * gx + inv11 * gy + inv12 * gz;
            geom.dndz[gp][a] = inv20 * gx + inv21 * gy + inv22 * gz;
        }
    }
    Ok(geom)
}

/// 校验 hex8 几何（27 点规则格 + 8 Gauss 点 + **9×9×9 加密网格** `detJ > 0`）。
/// `Session::add_brick` / `Session::add_ssp_brick` 预检用。
///
/// 27 点 + Gauss 存在盲区：三线性 hex 的 `detJ` 可在规则格点之间变负（M4-02 审查反例；
/// `brick::tests::dense_geometry_check_rejects_interior_negative_hex`），因此加入时再做一次
/// 9³ 加密采样。采样法仍**不保证**任意内部点非负（极端自交/非凸几何可能漏检）——文档如实说明。
pub(crate) fn check_geometry(
    tag: Tag,
    what: &str,
    coords: &[[f64; 3]; N_NODES],
) -> Result<(), FeaError> {
    gauss_geometry(tag, what, coords).map(|_| ())?;
    const N: usize = 8; // 9×9×9 = 729 点
    for i in 0..=N {
        let xi = -1.0 + 2.0 * (i as f64) / (N as f64);
        for j in 0..=N {
            let eta = -1.0 + 2.0 * (j as f64) / (N as f64);
            for k in 0..=N {
                let zeta = -1.0 + 2.0 * (k as f64) / (N as f64);
                let (_n, dxi, deta, dzeta) = shape(xi, eta, zeta);
                let det = det_jacobian(coords, &dxi, &deta, &dzeta);
                if !det.is_finite() || det <= 0.0 {
                    return Err(FeaError::bad_args(format!(
                        "{what} {tag}: non-positive Jacobian at sample point (ξ,η,ζ)=({xi:.3},{eta:.3},{zeta:.3}) (concave/degenerate node order)"
                    )));
                }
            }
        }
    }
    Ok(())
}

/// 六面体某一面上的均布面力（全局坐标，`values` 长度 = 3，单位面积力）→ 等价节点荷载
///（长度 `N_NODES · ndf`，每节点前 3 个平动分量）。
///
/// 面号 1..=6（见模块文档）；面内 2×2 Gauss 积分：`f_i = ∫_face N_i t dA`，
/// `dA = |x_,r × x_,s| dr ds`（直边/平面/畸变四边形面均按实际几何积分）。
pub(crate) fn face_load(
    tag: Tag,
    what: &str,
    coords: &[[f64; 3]; N_NODES],
    face: usize,
    values: &[f64],
    ndf: usize,
) -> Result<Vec<f64>, FeaError> {
    if !(1..=6).contains(&face) {
        return Err(FeaError::bad_args(format!(
            "{what} {tag}: surfaceLoad face {face} out of range (1..=6)"
        )));
    }
    if values.len() != 3 {
        return Err(FeaError::bad_args(format!(
            "{what} {tag}: surfaceLoad expects 3 values, got {}",
            values.len()
        )));
    }
    for (i, &v) in values.iter().enumerate() {
        if !v.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "{what} {tag}: surfaceLoad value[{i}] = {v}"
            )));
        }
    }
    let f = FACE_NODES[face - 1];
    let mut out = vec![0.0f64; N_NODES * ndf];
    for (r, s) in gauss_2x2() {
        let n = [
            0.25 * (1.0 - r) * (1.0 - s),
            0.25 * (1.0 + r) * (1.0 - s),
            0.25 * (1.0 + r) * (1.0 + s),
            0.25 * (1.0 - r) * (1.0 + s),
        ];
        let dn_dr = [
            -0.25 * (1.0 - s),
            0.25 * (1.0 - s),
            0.25 * (1.0 + s),
            -0.25 * (1.0 + s),
        ];
        let dn_ds = [
            -0.25 * (1.0 - r),
            -0.25 * (1.0 + r),
            0.25 * (1.0 + r),
            0.25 * (1.0 - r),
        ];
        let mut xr = [0.0f64; 3];
        let mut xs = [0.0f64; 3];
        for k in 0..4 {
            let c = coords[f[k]];
            for d in 0..3 {
                xr[d] += dn_dr[k] * c[d];
                xs[d] += dn_ds[k] * c[d];
            }
        }
        let cross = [
            xr[1] * xs[2] - xr[2] * xs[1],
            xr[2] * xs[0] - xr[0] * xs[2],
            xr[0] * xs[1] - xr[1] * xs[0],
        ];
        let jac = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        if !jac.is_finite() || jac <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "{what} {tag}: surfaceLoad face {face} has degenerate area"
            )));
        }
        for k in 0..4 {
            let node = f[k];
            let factor = n[k] * jac;
            for d in 0..3 {
                out[node * ndf + d] += factor * values[d];
            }
        }
    }
    Ok(out)
}
