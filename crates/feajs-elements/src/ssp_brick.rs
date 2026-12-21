// SPDX-License-Identifier: MIT OR Apache-2.0
//! `SSPbrick` — 8 节点单点积分稳定化六面体单元（3D；M4-02）。
//!
//! 单点积分（中心）+ 增强假定应变沙漏稳定化，按稳定化单点（SSP）格式实现
//!（McGann, Arduino & Mackenzie-Helnwein, *Computers and Geotechnics* 66:126–141, 2015）：
//! - 中心修正应变映射 `Bnot`（6×24）：`ε = Bnot u`（由中心导数 + 沙漏修正 `dNmod` 组成）；
//! - 沙漏变换 `G = I₈ − dNmod·X`（8×8，`X` = 3×8 节点坐标），沙漏向量
//!   `g_{st}, g_{ut}, g_{us}, g_{stu} = G·h`（`h` = 双线性/三线性项在节点的符号向量 /8）；
//! - 稳定化 `K_stab = Mbenᵀ · interior · Mben`（`Mben` 12×24，4 组各 3 个平动分量），
//!   `interior = FCF − FeCFhgᵀ · FeCFe⁻¹ · FeCFhg`（`FCF` 12×12、`FeCFe` 9×9、`FeCFhg` 9×12），
//!   均由初始切线 `C` 的 `C₁ = C₀₀`、`C₂ = C₀₁`、`C₃ = C₃₃`、`C₄ = C₂+C₃` 与 Jacobian 多项式
//!   系数（`J[0..20]`）组装；
//! - `K = K_stab + mVol·Bnotᵀ C Bnot`，`f_int = K_stab d + mVol·Bnotᵀ σ`，
//!   `mVol = 8·(J₀ + (J₇+J₈+J₉)/3)`。
//!
//! 注：按与 OpenSees 3.8 黑盒刚度/荷载对拍的约定（`oracle/probes/probe_continuum_3d.py`），
//! Jacobian 行列式展开的线性项 `J[1..=3]` 在实现中置零（它们对对称域积分为零）。
//! 稳定化使用材料初始切线；对本仓库的 `ElasticIsotropic`（线弹性）`tangent()` 恒等于初始切线。
//!
//! 等价节点荷载（`eleLoad`）：
//! - 体荷载：`f_i = polyJac_i · b`，`polyJac_i` 为节点体积权（与 OpenSees 3.8 黑盒体荷载对拍一致；
//!   由 `J[0..20]` 在节点自然坐标处求值；单位立方体每节点 1/8）；
//! - 面荷载：`hex8::face_load`（2×2 Gauss，`∫ Nᵀ t dA`；面号 1..=6 见 `hex8` 模块文档）。
//!
//! 几何校验：`gauss_geometry` 查 27 点规则格（角点/边中点/面心/中心）+ 8 个 Gauss 点 `detJ > 0`；
//! `add` 预检 `check_geometry` 另做 9³ 加密网格采样（防 27 点/Gauss 之间的负 `detJ` 盲区）。
//! 翻转/退化/强畸变 → `badArgs`；采样法不保证任意内部点（文档如实说明）。验证见 `docs/specs/M4-02-3d-solid-ssp.md`。

#![allow(clippy::needless_range_loop)] // 矩阵/张量系数循环用下标更贴近公式（M4-02）

use feajs_core::{
    ElemCtx, Element, FeaError, Matrix, NDMaterial, StateValue, StressForm, Tag, Vector,
};

use crate::hex8::{self, N_NODES};
use crate::state_util::{check_type, read_fixed, read_vec_exact, state_tags};

const N_DOF: usize = 24;
const N_COMP: usize = 6;

/// 节点自然坐标 / 沙漏向量（= 节点符号 / 8；节点顺序与 OpenSees 3.8 对拍一致）。
const XI: [f64; N_NODES] = [-0.125, 0.125, 0.125, -0.125, -0.125, 0.125, 0.125, -0.125];
const ET: [f64; N_NODES] = [-0.125, -0.125, 0.125, 0.125, -0.125, -0.125, 0.125, 0.125];
const ZE: [f64; N_NODES] = [-0.125, -0.125, -0.125, -0.125, 0.125, 0.125, 0.125, 0.125];
const HST: [f64; N_NODES] = [0.125, -0.125, 0.125, -0.125, 0.125, -0.125, 0.125, -0.125];
const HUT: [f64; N_NODES] = [0.125, 0.125, -0.125, -0.125, -0.125, -0.125, 0.125, 0.125];
const HUS: [f64; N_NODES] = [0.125, -0.125, -0.125, 0.125, -0.125, 0.125, 0.125, -0.125];
const HSTU: [f64; N_NODES] = [-0.125, 0.125, -0.125, 0.125, 0.125, -0.125, 0.125, -0.125];

fn node_coords(
    ctx: &ElemCtx,
    tag: Tag,
    nodes: &[Tag; N_NODES],
) -> Result<[[f64; 3]; N_NODES], FeaError> {
    let mut coords = [[0.0f64; 3]; N_NODES];
    for (a, &nt) in nodes.iter().enumerate() {
        let node = ctx.nodes.get(&nt).ok_or(FeaError::NotFound {
            kind: "node",
            tag: nt,
        })?;
        if node.coords.len() < 3 {
            return Err(FeaError::bad_args(format!(
                "SSPbrick {tag}: node {nt} has fewer than 3 coordinates"
            )));
        }
        coords[a] = [node.coords[0], node.coords[1], node.coords[2]];
    }
    Ok(coords)
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// 节点坐标与给定向量的加权和（`comp` = 0:x, 1:y, 2:z）。
fn dot8(coords: &[[f64; 3]; N_NODES], comp: usize, w: &[f64; N_NODES]) -> f64 {
    let mut s = 0.0;
    for i in 0..N_NODES {
        s += coords[i][comp] * w[i];
    }
    s
}

/// 3×3 逆矩阵与行列式（按行主序；`m` 行 = 空间 x,y,z，列 = ξ,η,ζ）。
fn inv3(m: &[[f64; 3]; 3]) -> Option<([[f64; 3]; 3], f64)> {
    let c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    let c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    let c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    let det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    if !det.is_finite() || det == 0.0 {
        return None;
    }
    let inv_det = 1.0 / det;
    let mut inv = [[0.0f64; 3]; 3];
    inv[0][0] = c00 * inv_det;
    inv[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det;
    inv[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det;
    inv[1][0] = c01 * inv_det;
    inv[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det;
    inv[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det;
    inv[2][0] = c02 * inv_det;
    inv[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det;
    inv[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det;
    Some((inv, det))
}

/// 9×9 逆（Gauss–Jordan + 部分主元）；奇异 → `None`。
fn inv9(a: &[f64; 81]) -> Option<[f64; 81]> {
    let mut aug = [[0.0f64; 18]; 9];
    for i in 0..9 {
        for j in 0..9 {
            aug[i][j] = a[i * 9 + j];
        }
        aug[i][9 + i] = 1.0;
    }
    for col in 0..9 {
        let mut piv = col;
        let mut best = aug[col][col].abs();
        for r in (col + 1)..9 {
            let v = aug[r][col].abs();
            if v > best {
                best = v;
                piv = r;
            }
        }
        if !best.is_finite() || best < 1e-300 {
            return None;
        }
        if piv != col {
            aug.swap(piv, col);
        }
        let pv = aug[col][col];
        for j in 0..18 {
            aug[col][j] /= pv;
        }
        for r in 0..9 {
            if r != col {
                let f = aug[r][col];
                if f != 0.0 {
                    for j in 0..18 {
                        aug[r][j] -= f * aug[col][j];
                    }
                }
            }
        }
    }
    let mut inv = [0.0f64; 81];
    for i in 0..9 {
        for j in 0..9 {
            inv[i * 9 + j] = aug[i][9 + j];
        }
    }
    Some(inv)
}

/// 几何与稳定化所需的全部运动学量（不含材料）。
struct SspBrickKin {
    /// 中心修正应变映射（6×24，行主序）。
    bnot: [f64; N_COMP * N_DOF],
    /// 单元体积 `mVol = 8(J0 + (J7+J8+J9)/3)`。
    mvol: f64,
    /// 体荷载节点体积权 `polyJac_i`（单位立方体每节点 1/8）。
    jac_w: [f64; N_NODES],
    /// `Jmat⁻¹`（行 ξ,η,ζ；列 x,y,z）。
    jinv: [[f64; 3]; 3],
    j0789: f64,
    j0879: f64,
    j0978: f64,
    j417: f64,
    j518: f64,
    j619: f64,
    j21114: f64,
    j21411: f64,
    j11215: f64,
    j11512: f64,
    j31013: f64,
    j31310: f64,
    j789: f64,
    j897: f64,
    j798: f64,
    j174: f64,
    j185: f64,
    j196: f64,
    j16: f64,
    gst: [f64; N_NODES],
    gut: [f64; N_NODES],
    gus: [f64; N_NODES],
    gstu: [f64; N_NODES],
}

/// 组装 `bnot`、`jinv`、`mvol`、`jac_w` 与沙漏向量（稳定化格式前半段）。
fn kinematics(tag: Tag, coords: &[[f64; 3]; N_NODES]) -> Result<SspBrickKin, FeaError> {
    hex8::check_geometry(tag, "SSPbrick", coords)?;
    // Jmat = X(3×8) · dNloc(8×3)：行 = 空间 x,y,z；列 = ξ,η,ζ。
    let mut jmat = [[0.0f64; 3]; 3];
    for c in 0..3 {
        for a in 0..3 {
            let w = match a {
                0 => &XI,
                1 => &ET,
                _ => &ZE,
            };
            jmat[c][a] = dot8(coords, c, w);
        }
    }
    let (jinv, det) = inv3(&jmat).ok_or_else(|| {
        FeaError::bad_args(format!("SSPbrick {tag}: singular Jacobian at center"))
    })?;
    if !det.is_finite() || det <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "SSPbrick {tag}: non-positive center Jacobian"
        )));
    }
    // 多项式系数 a[k] = x^w_k，b[k] = y^w_k，c[k] = z^w_k（w = ξ,η,ζ,ηζ,ξζ,ξη,ξηζ）。
    let wvecs: [&[f64; N_NODES]; 7] = [&XI, &ET, &ZE, &HUT, &HUS, &HST, &HSTU];
    let mut a = [0.0f64; 7];
    let mut b = [0.0f64; 7];
    let mut c = [0.0f64; 7];
    for k in 0..7 {
        a[k] = dot8(coords, 0, wvecs[k]);
        b[k] = dot8(coords, 1, wvecs[k]);
        c[k] = dot8(coords, 2, wvecs[k]);
    }
    let mut e = [[0.0f64; 3]; 7];
    for k in 0..7 {
        e[k] = [a[k], b[k], c[k]];
    }
    let mut j = [0.0f64; 20];
    j[0] = dot3(e[0], cross3(e[1], e[2]));
    // 线性项 J[1..=3] 对对称域积分为零，按对拍约定置零。
    j[1] = 0.0;
    j[2] = 0.0;
    j[3] = 0.0;
    j[4] = dot3(e[6], cross3(e[1], e[2]))
        + dot3(e[3], cross3(e[4], e[1]))
        + dot3(e[3], cross3(e[2], e[5]));
    j[5] = dot3(e[0], cross3(e[6], e[2]))
        + dot3(e[3], cross3(e[4], e[0]))
        + dot3(e[2], cross3(e[4], e[5]));
    j[6] = dot3(e[0], cross3(e[1], e[6]))
        + dot3(e[3], cross3(e[0], e[5]))
        + dot3(e[1], cross3(e[4], e[5]));
    j[7] = -dot3(e[0], cross3(e[4], e[5]));
    j[8] = -dot3(e[3], cross3(e[1], e[5]));
    j[9] = -dot3(e[3], cross3(e[4], e[2]));
    j[10] = dot3(e[1], cross3(e[3], e[6]));
    j[11] = -dot3(e[2], cross3(e[3], e[6]));
    j[12] = dot3(e[2], cross3(e[4], e[6]));
    j[13] = -dot3(e[0], cross3(e[4], e[6]));
    j[14] = dot3(e[0], cross3(e[5], e[6]));
    j[15] = -dot3(e[1], cross3(e[5], e[6]));
    j[16] = 2.0 * dot3(e[3], cross3(e[4], e[5]));
    j[17] = dot3(e[6], cross3(e[4], e[5]));
    j[18] = dot3(e[3], cross3(e[6], e[5]));
    j[19] = dot3(e[3], cross3(e[4], e[6]));
    if !j[0].is_finite() || j[0] <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "SSPbrick {tag}: non-positive center determinant"
        )));
    }
    let j0789 = 8.0 * (j[0] / 3.0 + j[7] / 5.0 + j[8] / 9.0 + j[9] / 9.0);
    let j0879 = 8.0 * (j[0] / 3.0 + j[8] / 5.0 + j[7] / 9.0 + j[9] / 9.0);
    let j0978 = 8.0 * (j[0] / 3.0 + j[9] / 5.0 + j[7] / 9.0 + j[8] / 9.0);
    let j417 = 8.0 * (j[4] / 9.0 + j[17] / 27.0);
    let j518 = 8.0 * (j[5] / 9.0 + j[18] / 27.0);
    let j619 = 8.0 * (j[6] / 9.0 + j[19] / 27.0);
    let j11215 = 8.0 * (j[1] / 9.0 + j[12] / 15.0 + j[15] / 27.0);
    let j11512 = 8.0 * (j[1] / 9.0 + j[15] / 15.0 + j[12] / 27.0);
    let j21114 = 8.0 * (j[2] / 9.0 + j[11] / 15.0 + j[14] / 27.0);
    let j21411 = 8.0 * (j[2] / 9.0 + j[14] / 15.0 + j[11] / 27.0);
    let j31013 = 8.0 * (j[3] / 9.0 + j[10] / 15.0 + j[13] / 27.0);
    let j31310 = 8.0 * (j[3] / 9.0 + j[13] / 15.0 + j[10] / 27.0);
    let j789 = 8.0 * (j[0] / 9.0 + j[7] / 15.0 + j[8] / 15.0 + j[9] / 27.0);
    let j897 = 8.0 * (j[0] / 9.0 + j[8] / 15.0 + j[9] / 15.0 + j[7] / 27.0);
    let j798 = 8.0 * (j[0] / 9.0 + j[7] / 15.0 + j[9] / 15.0 + j[8] / 27.0);
    let j174 = 8.0 * (j[4] / 27.0 + 64.0 * j[17] / 45.0);
    let j185 = 8.0 * (j[5] / 27.0 + 64.0 * j[18] / 45.0);
    let j196 = 8.0 * (j[6] / 27.0 + 64.0 * j[19] / 45.0);
    let j16 = 8.0 * j[16] / 27.0;
    let mvol = 8.0 * (j[0] + (j[7] + j[8] + j[9]) / 3.0);
    if !mvol.is_finite() || mvol <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "SSPbrick {tag}: non-positive element volume"
        )));
    }
    // 修正导数 dNmod（bx, by, bz）。
    let mut d_nmod = [[0.0f64; 3]; N_NODES];
    for i in 0..N_NODES {
        let xi_i = XI[i];
        let et_i = ET[i];
        let ze_i = ZE[i];
        let hun_i = HST[i];
        let hut_i = HUT[i];
        let hus_i = HUS[i];
        let bx = (8.0
            * ((b[1] * c[2] - c[1] * b[2]) * xi_i
                + (b[2] * c[0] - c[2] * b[0]) * et_i
                + (b[0] * c[1] - c[0] * b[1]) * ze_i)
            + (8.0 / 3.0)
                * ((b[5] * c[4] - c[5] * b[4]) * xi_i
                    + (b[3] * c[5] - c[3] * b[5]) * et_i
                    + (b[4] * c[3] - c[4] * b[3]) * ze_i
                    + (b[4] * c[0] - c[4] * b[0] + b[1] * c[3] - c[1] * b[3]) * hun_i
                    + (b[5] * c[1] - c[5] * b[1] + b[2] * c[4] - c[2] * b[4]) * hut_i
                    + (b[0] * c[5] - c[0] * b[5] + b[3] * c[2] - c[3] * b[2]) * hus_i))
            / mvol;
        let by = (8.0
            * ((c[1] * a[2] - a[1] * c[2]) * xi_i
                + (c[2] * a[0] - a[2] * c[0]) * et_i
                + (c[0] * a[1] - a[0] * c[1]) * ze_i)
            + (8.0 / 3.0)
                * ((c[5] * a[4] - a[5] * c[4]) * xi_i
                    + (c[3] * a[5] - a[3] * c[5]) * et_i
                    + (c[4] * a[3] - a[4] * c[3]) * ze_i
                    + (c[4] * a[0] - a[4] * c[0] + c[1] * a[3] - a[1] * c[3]) * hun_i
                    + (c[5] * a[1] - a[5] * c[1] + c[2] * a[4] - a[2] * c[4]) * hut_i
                    + (c[0] * a[5] - a[0] * c[5] + c[3] * a[2] - a[3] * c[2]) * hus_i))
            / mvol;
        let bz = (8.0
            * ((a[1] * b[2] - b[1] * a[2]) * xi_i
                + (a[2] * b[0] - b[2] * a[0]) * et_i
                + (a[0] * b[1] - b[0] * a[1]) * ze_i)
            + (8.0 / 3.0)
                * ((a[5] * b[4] - b[5] * a[4]) * xi_i
                    + (a[3] * b[5] - b[3] * a[5]) * et_i
                    + (a[4] * b[3] - b[4] * a[3]) * ze_i
                    + (a[4] * b[0] - b[4] * a[0] + a[1] * b[3] - b[1] * a[3]) * hun_i
                    + (a[5] * b[1] - b[5] * a[1] + a[2] * b[4] - b[2] * a[4]) * hut_i
                    + (a[0] * b[5] - b[0] * a[5] + a[3] * b[2] - b[3] * a[2]) * hus_i))
            / mvol;
        d_nmod[i] = [bx, by, bz];
    }
    // G = I8 - dNmod * X
    let mut g = [[0.0f64; N_NODES]; N_NODES];
    for i in 0..N_NODES {
        for jj in 0..N_NODES {
            let mut s = if i == jj { 1.0 } else { 0.0 };
            for k in 0..3 {
                s -= d_nmod[i][k] * coords[jj][k];
            }
            g[i][jj] = s;
        }
    }
    let mut gst = [0.0f64; N_NODES];
    let mut gut = [0.0f64; N_NODES];
    let mut gus = [0.0f64; N_NODES];
    let mut gstu = [0.0f64; N_NODES];
    for i in 0..N_NODES {
        let mut s0 = 0.0;
        let mut s1 = 0.0;
        let mut s2 = 0.0;
        let mut s3 = 0.0;
        for jj in 0..N_NODES {
            s0 += g[i][jj] * HST[jj];
            s1 += g[i][jj] * HUT[jj];
            s2 += g[i][jj] * HUS[jj];
            s3 += g[i][jj] * HSTU[jj];
        }
        gst[i] = s0;
        gut[i] = s1;
        gus[i] = s2;
        gstu[i] = s3;
    }
    let mut bnot = [0.0f64; N_COMP * N_DOF];
    for i in 0..N_NODES {
        let c0 = 3 * i;
        bnot[c0] = d_nmod[i][0];
        bnot[N_DOF + c0 + 1] = d_nmod[i][1];
        bnot[2 * N_DOF + c0 + 2] = d_nmod[i][2];
        bnot[3 * N_DOF + c0] = d_nmod[i][1];
        bnot[3 * N_DOF + c0 + 1] = d_nmod[i][0];
        bnot[4 * N_DOF + c0 + 1] = d_nmod[i][2];
        bnot[4 * N_DOF + c0 + 2] = d_nmod[i][1];
        bnot[5 * N_DOF + c0] = d_nmod[i][2];
        bnot[5 * N_DOF + c0 + 2] = d_nmod[i][0];
    }
    // 节点体积权 polyJac（与 OpenSees 3.8 黑盒体荷载对拍一致）。
    let mut jac_w = [0.0f64; N_NODES];
    for i in 0..N_NODES {
        jac_w[i] = j[0]
            * (1.0
                + (j[1] * XI[i] + j[2] * ET[i] + j[3] * ZE[i] + j[7] + j[8] + j[9]) / 3.0
                + (j[4] * HUT[i]
                    + j[5] * HUS[i]
                    + j[6] * HST[i]
                    + j[10] * ZE[i]
                    + j[11] * ET[i]
                    + j[12] * XI[i]
                    + j[13] * ZE[i]
                    + j[14] * ET[i]
                    + j[15] * XI[i])
                    / 9.0
                + (j[16] * HSTU[i] + j[17] * HUT[i] + j[18] * HUS[i] + j[19] * HST[i]) / 27.0);
    }
    Ok(SspBrickKin {
        bnot,
        mvol,
        jac_w,
        jinv,
        j0789,
        j0879,
        j0978,
        j417,
        j518,
        j619,
        j21114,
        j21411,
        j11215,
        j11512,
        j31013,
        j31310,
        j789,
        j897,
        j798,
        j174,
        j185,
        j196,
        j16,
        gst,
        gut,
        gus,
        gstu,
    })
}

fn sym_h_from_rows(
    ji: &[[f64; 3]; 3],
    r1: usize,
    r2: usize,
    a: f64,
    b: f64,
    c: f64,
) -> [[f64; 3]; 3] {
    let mut h = [[0.0f64; 3]; 3];
    for x in 0..3 {
        for y in 0..3 {
            h[x][y] = a * ji[r1][x] * ji[r1][y]
                + b * ji[r2][x] * ji[r2][y]
                + c * (ji[r1][x] * ji[r2][y] + ji[r2][x] * ji[r1][y]);
        }
    }
    h
}

fn hstu_from_rows(
    ji: &[[f64; 3]; 3],
    a0: f64,
    a1: f64,
    a2: f64,
    c01: f64,
    c02: f64,
    c12: f64,
) -> [[f64; 3]; 3] {
    let mut h = [[0.0f64; 3]; 3];
    for x in 0..3 {
        for y in 0..3 {
            h[x][y] = a0 * ji[0][x] * ji[0][y]
                + a1 * ji[1][x] * ji[1][y]
                + a2 * ji[2][x] * ji[2][y]
                + c01 * (ji[0][x] * ji[1][y] + ji[1][x] * ji[0][y])
                + c02 * (ji[0][x] * ji[2][y] + ji[2][x] * ji[0][y])
                + c12 * (ji[1][x] * ji[2][y] + ji[2][x] * ji[1][y]);
        }
    }
    h
}

fn c_block(
    ji: &[[f64; 3]; 3],
    r: usize,
    s: usize,
    c1: f64,
    c2: f64,
    c3: f64,
    c4: f64,
) -> [[f64; 3]; 3] {
    let mut m = [[0.0f64; 3]; 3];
    if r == s {
        m[0][0] = c1 * ji[r][0] * ji[r][0] + c3 * (ji[r][1] * ji[r][1] + ji[r][2] * ji[r][2]);
        m[0][1] = c4 * ji[r][0] * ji[r][1];
        m[0][2] = c4 * ji[r][0] * ji[r][2];
        m[1][1] = c1 * ji[r][1] * ji[r][1] + c3 * (ji[r][0] * ji[r][0] + ji[r][2] * ji[r][2]);
        m[1][2] = c4 * ji[r][1] * ji[r][2];
        m[2][2] = c1 * ji[r][2] * ji[r][2] + c3 * (ji[r][0] * ji[r][0] + ji[r][1] * ji[r][1]);
        m[1][0] = m[0][1];
        m[2][0] = m[0][2];
        m[2][1] = m[1][2];
    } else {
        m[0][0] = c1 * ji[r][0] * ji[s][0] + c3 * (ji[r][1] * ji[s][1] + ji[r][2] * ji[s][2]);
        m[0][1] = c2 * ji[r][0] * ji[s][1] + c3 * ji[r][1] * ji[s][0];
        m[0][2] = c2 * ji[r][0] * ji[s][2] + c3 * ji[r][2] * ji[s][0];
        m[1][0] = c2 * ji[r][1] * ji[s][0] + c3 * ji[r][0] * ji[s][1];
        m[1][1] = c1 * ji[r][1] * ji[s][1] + c3 * (ji[r][0] * ji[s][0] + ji[r][2] * ji[s][2]);
        m[1][2] = c2 * ji[r][1] * ji[s][2] + c3 * ji[r][2] * ji[s][1];
        m[2][0] = c2 * ji[r][2] * ji[s][0] + c3 * ji[r][0] * ji[s][2];
        m[2][1] = c2 * ji[r][2] * ji[s][1] + c3 * ji[r][1] * ji[s][2];
        m[2][2] = c1 * ji[r][2] * ji[s][2] + c3 * (ji[r][0] * ji[s][0] + ji[r][1] * ji[s][1]);
    }
    m
}

fn transpose3(m: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut t = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            t[i][j] = m[j][i];
        }
    }
    t
}

fn scale3(m: &[[f64; 3]; 3], s: f64) -> [[f64; 3]; 3] {
    let mut o = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            o[i][j] = m[i][j] * s;
        }
    }
    o
}

fn add3(a: &[[f64; 3]; 3], sa: f64, b: &[[f64; 3]; 3], sb: f64) -> [[f64; 3]; 3] {
    let mut o = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            o[i][j] = a[i][j] * sa + b[i][j] * sb;
        }
    }
    o
}

fn put3(dst: &mut [f64], cols: usize, r0: usize, c0: usize, blk: &[[f64; 3]; 3]) {
    for i in 0..3 {
        for j in 0..3 {
            dst[(r0 + i) * cols + c0 + j] = blk[i][j];
        }
    }
}

fn blk_a(i: &[[f64; 3]; 3], c1: f64, c2: f64, c3: f64) -> [[f64; 3]; 3] {
    let mut b = [[0.0f64; 3]; 3];
    b[0][0] = c1 * i[0][0] + c3 * (i[1][1] + i[2][2]);
    b[0][1] = c2 * i[0][1] + c3 * i[1][0];
    b[0][2] = c2 * i[0][2] + c3 * i[2][0];
    b[1][0] = c2 * i[1][0] + c3 * i[0][1];
    b[1][1] = c1 * i[1][1] + c3 * (i[0][0] + i[2][2]);
    b[1][2] = c2 * i[1][2] + c3 * i[2][1];
    b[2][0] = c2 * i[2][0] + c3 * i[0][2];
    b[2][1] = c2 * i[2][1] + c3 * i[1][2];
    b[2][2] = c1 * i[2][2] + c3 * (i[1][1] + i[0][0]);
    b
}

fn blk_iso(h: &[[f64; 3]; 3], c1: f64, c3: f64, c4: f64) -> [[f64; 3]; 3] {
    let mut b = [[0.0f64; 3]; 3];
    b[0][0] = c1 * h[0][0] + c3 * (h[1][1] + h[2][2]);
    b[0][1] = c4 * h[0][1];
    b[0][2] = c4 * h[0][2];
    b[1][0] = b[0][1];
    b[1][1] = c1 * h[1][1] + c3 * (h[0][0] + h[2][2]);
    b[1][2] = c4 * h[1][2];
    b[2][0] = b[0][2];
    b[2][1] = b[1][2];
    b[2][2] = c1 * h[2][2] + c3 * (h[1][1] + h[0][0]);
    b
}

fn blk14(i: &[[f64; 3]; 3], c3: f64) -> [[f64; 3]; 3] {
    let mut b = [[0.0f64; 3]; 3];
    b[0][0] = c3 * (i[1][1] + i[2][2]);
    b[0][1] = c3 * i[0][1];
    b[0][2] = c3 * i[0][2];
    b[1][0] = c3 * i[1][0];
    b[1][1] = c3 * (i[0][0] + i[2][2]);
    b[1][2] = c3 * i[1][2];
    b[2][0] = c3 * i[2][0];
    b[2][1] = c3 * i[2][1];
    b[2][2] = c3 * (i[1][1] + i[0][0]);
    b
}

/// 稳定化刚度 `K_stab`（24×24，稳定化格式后半段）。
fn stabilization(tag: Tag, kin: &SspBrickKin, d: &[f64]) -> Result<[f64; N_DOF * N_DOF], FeaError> {
    if d.len() != N_COMP * N_COMP {
        return Err(FeaError::bad_args(format!(
            "SSPbrick {tag}: material tangent must be 6x6"
        )));
    }
    let ji = &kin.jinv;
    let hst = sym_h_from_rows(ji, 0, 1, kin.j0879, kin.j0789, kin.j619);
    let hut = sym_h_from_rows(ji, 1, 2, kin.j0978, kin.j0879, kin.j417);
    let hus = sym_h_from_rows(ji, 0, 2, kin.j0978, kin.j0789, kin.j518);
    let hstu = hstu_from_rows(
        ji, kin.j897, kin.j798, kin.j789, kin.j196, kin.j185, kin.j174,
    );
    // I 矩阵（3×3；索引 [a][b] 对应空间分量）。
    let mut itt = [[0.0f64; 3]; 3];
    let mut iss = [[0.0f64; 3]; 3];
    let mut iuu = [[0.0f64; 3]; 3];
    let mut ist = [[0.0f64; 3]; 3];
    let mut iut = [[0.0f64; 3]; 3];
    let mut ius = [[0.0f64; 3]; 3];
    for x in 0..3 {
        for y in 0..3 {
            itt[x][y] = kin.j0879 * ji[0][x] * ji[2][y]
                + kin.j417 * ji[0][x] * ji[1][y]
                + kin.j518 * ji[1][x] * ji[1][y]
                + kin.j619 * ji[1][x] * ji[2][y];
            iss[x][y] = kin.j0789 * ji[1][x] * ji[2][y]
                + kin.j417 * ji[0][x] * ji[0][y]
                + kin.j518 * ji[1][x] * ji[0][y]
                + kin.j619 * ji[0][x] * ji[2][y];
            iuu[x][y] = kin.j0978 * ji[1][x] * ji[0][y]
                + kin.j417 * ji[2][x] * ji[0][y]
                + kin.j518 * ji[1][x] * ji[2][y]
                + kin.j619 * ji[2][x] * ji[2][y];
            ist[x][y] = kin.j31013 * ji[0][x] * ji[0][y]
                + kin.j31310 * ji[1][x] * ji[1][y]
                + kin.j21411 * ji[2][x] * ji[1][y]
                + kin.j11512 * ji[2][x] * ji[0][y]
                + kin.j16 * (ji[0][x] * ji[1][y] + ji[1][x] * ji[0][y]);
            iut[x][y] = kin.j21114 * ji[0][x] * ji[1][y]
                + kin.j31013 * ji[0][x] * ji[2][y]
                + kin.j11215 * ji[1][x] * ji[1][y]
                + kin.j11512 * ji[2][x] * ji[2][y]
                + kin.j16 * (ji[1][x] * ji[2][y] + ji[2][x] * ji[1][y]);
            ius[x][y] = kin.j21114 * ji[0][x] * ji[0][y]
                + kin.j11215 * ji[1][x] * ji[0][y]
                + kin.j31310 * ji[1][x] * ji[2][y]
                + kin.j21411 * ji[2][x] * ji[2][y]
                + kin.j16 * (ji[0][x] * ji[2][y] + ji[2][x] * ji[0][y]);
        }
    }
    let c1 = d[0];
    let c2 = d[1];
    let c3 = d[3 * N_COMP + 3];
    let c4 = c2 + c3;
    // FCF（12×12）
    let mut fcf = [0.0f64; 12 * 12];
    put3(&mut fcf, 12, 0, 0, &blk_iso(&hst, c1, c3, c4));
    put3(&mut fcf, 12, 0, 3, &blk_a(&itt, c1, c2, c3));
    put3(&mut fcf, 12, 0, 6, &blk_a(&iss, c1, c2, c3));
    put3(&mut fcf, 12, 0, 9, &blk14(&ist, c3));
    put3(&mut fcf, 12, 3, 0, &transpose3(&blk_a(&itt, c1, c2, c3)));
    put3(&mut fcf, 12, 3, 3, &blk_iso(&hut, c1, c3, c4));
    put3(&mut fcf, 12, 3, 6, &blk_a(&iuu, c1, c2, c3));
    put3(&mut fcf, 12, 3, 9, &blk14(&iut, c3));
    put3(&mut fcf, 12, 6, 0, &transpose3(&blk_a(&iss, c1, c2, c3)));
    put3(&mut fcf, 12, 6, 3, &transpose3(&blk_a(&iuu, c1, c2, c3)));
    put3(&mut fcf, 12, 6, 6, &blk_iso(&hus, c1, c3, c4));
    put3(&mut fcf, 12, 6, 9, &blk14(&ius, c3));
    put3(&mut fcf, 12, 9, 0, &transpose3(&blk14(&ist, c3)));
    put3(&mut fcf, 12, 9, 3, &transpose3(&blk14(&iut, c3)));
    put3(&mut fcf, 12, 9, 6, &transpose3(&blk14(&ius, c3)));
    // block44（仅 C3 项）
    let mut b44 = [[0.0f64; 3]; 3];
    b44[0][0] = c3 * (hstu[1][1] + hstu[2][2]);
    b44[0][1] = c3 * hstu[0][1];
    b44[0][2] = c3 * hstu[0][2];
    b44[1][0] = b44[0][1];
    b44[1][1] = c3 * (hstu[0][0] + hstu[2][2]);
    b44[1][2] = c3 * hstu[1][2];
    b44[2][0] = b44[0][2];
    b44[2][1] = b44[1][2];
    b44[2][2] = c3 * (hstu[1][1] + hstu[0][0]);
    put3(&mut fcf, 12, 9, 9, &b44);

    let css = c_block(ji, 0, 0, c1, c2, c3, c4);
    let ctt = c_block(ji, 1, 1, c1, c2, c3, c4);
    let cuu = c_block(ji, 2, 2, c1, c2, c3, c4);
    let cst = c_block(ji, 0, 1, c1, c2, c3, c4);
    let csu = c_block(ji, 0, 2, c1, c2, c3, c4);
    let ctu = c_block(ji, 1, 2, c1, c2, c3, c4);
    let cst_t = transpose3(&cst);
    let csu_t = transpose3(&csu);
    let ctu_t = transpose3(&ctu);

    // FeCFe（9×9）
    let mut fecfe = [0.0f64; 9 * 9];
    put3(&mut fecfe, 9, 0, 0, &scale3(&css, kin.j0789));
    put3(&mut fecfe, 9, 0, 3, &scale3(&cst, kin.j619));
    put3(&mut fecfe, 9, 0, 6, &scale3(&csu, kin.j518));
    put3(&mut fecfe, 9, 3, 0, &scale3(&cst_t, kin.j619));
    put3(&mut fecfe, 9, 3, 3, &scale3(&ctt, kin.j0879));
    put3(&mut fecfe, 9, 3, 6, &scale3(&ctu, kin.j417));
    put3(&mut fecfe, 9, 6, 0, &scale3(&csu_t, kin.j518));
    put3(&mut fecfe, 9, 6, 3, &scale3(&ctu_t, kin.j417));
    put3(&mut fecfe, 9, 6, 6, &scale3(&cuu, kin.j0978));

    // FeCFhg（9×12）
    let mut fecfhg = [0.0f64; 9 * 12];
    put3(
        &mut fecfhg,
        12,
        0,
        0,
        &add3(&cst, kin.j0789, &css, kin.j619),
    );
    put3(&mut fecfhg, 12, 0, 3, &add3(&csu, kin.j619, &cst, kin.j518));
    put3(
        &mut fecfhg,
        12,
        0,
        6,
        &add3(&csu, kin.j0789, &css, kin.j518),
    );
    put3(
        &mut fecfhg,
        12,
        3,
        0,
        &add3(&cst_t, kin.j0879, &ctt, kin.j619),
    );
    put3(
        &mut fecfhg,
        12,
        3,
        3,
        &add3(&ctu, kin.j0879, &ctt, kin.j417),
    );
    put3(
        &mut fecfhg,
        12,
        3,
        6,
        &add3(&ctu, kin.j619, &cst_t, kin.j417),
    );
    put3(
        &mut fecfhg,
        12,
        6,
        0,
        &add3(&ctu_t, kin.j518, &csu_t, kin.j417),
    );
    put3(
        &mut fecfhg,
        12,
        6,
        3,
        &add3(&ctu_t, kin.j0978, &cuu, kin.j417),
    );
    put3(
        &mut fecfhg,
        12,
        6,
        6,
        &add3(&csu_t, kin.j0978, &cuu, kin.j518),
    );

    let fecfe_inv = inv9(&fecfe).ok_or_else(|| {
        FeaError::bad_args(format!(
            "SSPbrick {tag}: singular enhanced-strain stabilization matrix"
        ))
    })?;
    let mut tmp = [0.0f64; 9 * 12];
    for i in 0..9 {
        for j in 0..12 {
            let mut s = 0.0;
            for k in 0..9 {
                s += fecfe_inv[i * 9 + k] * fecfhg[k * 12 + j];
            }
            tmp[i * 12 + j] = s;
        }
    }
    let mut interior = [0.0f64; 12 * 12];
    for r in 0..12 {
        for c in 0..12 {
            let mut s = 0.0;
            for k in 0..9 {
                s += fecfhg[k * 12 + r] * tmp[k * 12 + c];
            }
            interior[r * 12 + c] = fcf[r * 12 + c] - s;
        }
    }
    let gvals = [&kin.gst, &kin.gut, &kin.gus, &kin.gstu];
    let mut kstab = [0.0f64; N_DOF * N_DOF];
    for i in 0..N_NODES {
        for j in 0..N_NODES {
            for ca in 0..3 {
                for cb in 0..3 {
                    let mut s = 0.0;
                    for ga in 0..4 {
                        let ga_i = gvals[ga][i];
                        if ga_i == 0.0 {
                            continue;
                        }
                        for gb in 0..4 {
                            let gb_j = gvals[gb][j];
                            if gb_j == 0.0 {
                                continue;
                            }
                            s += ga_i * interior[(3 * ga + ca) * 12 + 3 * gb + cb] * gb_j;
                        }
                    }
                    kstab[(3 * i + ca) * N_DOF + 3 * j + cb] += s;
                }
            }
        }
    }
    Ok(kstab)
}

/// 局部 24×24 切线刚度：`K_stab + mVol·Bnotᵀ D Bnot`。
fn local_stiffness(
    kin: &SspBrickKin,
    kstab: &[f64; N_DOF * N_DOF],
    d: &[f64],
) -> [f64; N_DOF * N_DOF] {
    let mut k = *kstab;
    let mvol = kin.mvol;
    for i in 0..N_DOF {
        for j in 0..N_DOF {
            let mut acc = 0.0;
            for p in 0..N_COMP {
                let bpi = kin.bnot[p * N_DOF + i];
                if bpi == 0.0 {
                    continue;
                }
                for q in 0..N_COMP {
                    acc += bpi * d[p * N_COMP + q] * kin.bnot[q * N_DOF + j];
                }
            }
            k[i * N_DOF + j] += mvol * acc;
        }
    }
    k
}

/// 8 节点单点稳定化六面体单元。
pub struct SspBrick {
    tag: Tag,
    nodes: [Tag; N_NODES],
    ndm: usize,
    ndf: usize,
    material: Box<dyn NDMaterial>,
    strain: [f64; N_COMP],
    stress: [f64; N_COMP],
    resisting: Vec<f64>,
    c_strain: [f64; N_COMP],
    c_stress: [f64; N_COMP],
    c_resisting: Vec<f64>,
}

impl SspBrick {
    /// 构造：`ndm = 3, ndf ∈ 3..=6`；节点 tag 互异；材料为 3D 形式（单积分点一份状态）。
    pub fn new(
        tag: Tag,
        nodes: [Tag; N_NODES],
        material: Box<dyn NDMaterial>,
        ndm: usize,
        ndf: usize,
    ) -> Result<Self, FeaError> {
        if ndm != 3 || !(3..=6).contains(&ndf) {
            return Err(FeaError::bad_args(format!(
                "SSPbrick {tag}: requires ndm=3 and ndf in 3..=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        for a in 0..N_NODES {
            for b in (a + 1)..N_NODES {
                if nodes[a] == nodes[b] {
                    return Err(FeaError::bad_args(format!(
                        "SSPbrick {tag}: nodes must be 8 distinct node tags (duplicate {})",
                        nodes[a]
                    )));
                }
            }
        }
        let mat = material.clone_for_form(StressForm::ThreeD)?;
        if mat.dim() != N_COMP || mat.tangent().len() != N_COMP * N_COMP {
            return Err(FeaError::bad_args(format!(
                "SSPbrick {tag}: material form must be 3D (6 components, 6x6 tangent)"
            )));
        }
        let ndof = N_NODES * ndf;
        Ok(Self {
            tag,
            nodes,
            ndm,
            ndf,
            material: mat,
            strain: [0.0; N_COMP],
            stress: [0.0; N_COMP],
            resisting: vec![0.0; ndof],
            c_strain: [0.0; N_COMP],
            c_stress: [0.0; N_COMP],
            c_resisting: vec![0.0; ndof],
        })
    }

    /// 节点 tag。
    pub fn nodes(&self) -> [Tag; N_NODES] {
        self.nodes
    }

    fn ndof(&self) -> usize {
        N_NODES * self.ndf
    }
}

/// 局部索引（3 dof/节点）→ 单元向量索引（ndf/节点）。
fn map_idx(local: usize, ndf: usize) -> usize {
    (local / 3) * ndf + (local % 3)
}

impl Clone for SspBrick {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            nodes: self.nodes,
            ndm: self.ndm,
            ndf: self.ndf,
            material: self.material.clone_box(),
            strain: self.strain,
            stress: self.stress,
            resisting: self.resisting.clone(),
            c_strain: self.c_strain,
            c_stress: self.c_stress,
            c_resisting: self.c_resisting.clone(),
        }
    }
}

impl Element for SspBrick {
    fn type_name(&self) -> &'static str {
        "SSPbrick"
    }

    fn tag(&self) -> Tag {
        self.tag
    }

    fn node_tags(&self) -> Vec<Tag> {
        self.nodes.to_vec()
    }

    fn num_dof(&self) -> usize {
        self.ndof()
    }

    fn update(&mut self, ctx: &mut ElemCtx) -> Result<(), FeaError> {
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let kin = kinematics(self.tag, &coords)?;
        let mut u_local = [0.0f64; N_DOF];
        for (a, &nt) in self.nodes.iter().enumerate() {
            let node = ctx.nodes.get(&nt).ok_or(FeaError::NotFound {
                kind: "node",
                tag: nt,
            })?;
            if node.disp.len() < 3 {
                return Err(FeaError::bad_args(format!(
                    "SSPbrick {}: node {nt} has fewer than 3 dofs",
                    self.tag
                )));
            }
            for c in 0..3 {
                u_local[3 * a + c] = node.disp[c];
            }
        }
        let d = self.material.tangent().to_vec();
        if d.len() != N_COMP * N_COMP {
            return Err(FeaError::bad_args(format!(
                "SSPbrick {}: material tangent must be 6x6",
                self.tag
            )));
        }
        let kstab = stabilization(self.tag, &kin, &d)?;
        // 中心应变 = Bnot · u_local
        let mut strain = [0.0f64; N_COMP];
        for p in 0..N_COMP {
            let mut s = 0.0;
            for j in 0..N_DOF {
                s += kin.bnot[p * N_DOF + j] * u_local[j];
            }
            strain[p] = s;
        }
        self.material.set_trial_strain(&strain)?;
        let sig = self.material.stress();
        if sig.len() != N_COMP {
            return Err(FeaError::bad_args(format!(
                "SSPbrick {}: material stress must have 6 components",
                self.tag
            )));
        }
        let mut stress = [0.0f64; N_COMP];
        stress.copy_from_slice(sig);
        self.strain = strain;
        self.stress = stress;
        // f_local = K_stab d + mVol · Bnotᵀ σ
        let mut f_local = [0.0f64; N_DOF];
        for i in 0..N_DOF {
            let mut s = 0.0;
            for j in 0..N_DOF {
                s += kstab[i * N_DOF + j] * u_local[j];
            }
            for p in 0..N_COMP {
                s += kin.mvol * kin.bnot[p * N_DOF + i] * stress[p];
            }
            f_local[i] = s;
        }
        let ndof = self.ndof();
        let mut resisting = vec![0.0f64; ndof];
        for i in 0..N_DOF {
            resisting[map_idx(i, self.ndf)] = f_local[i];
        }
        self.resisting = resisting;
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        let ndof = self.ndof();
        if out.rows() != ndof || out.cols() != ndof {
            return Err(FeaError::bad_args(format!(
                "SSPbrick {}: tangent_stiff expects a {ndof}x{ndof} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let kin = kinematics(self.tag, &coords)?;
        let d = self.material.tangent();
        if d.len() != N_COMP * N_COMP {
            return Err(FeaError::bad_args(format!(
                "SSPbrick {}: material tangent must be 6x6",
                self.tag
            )));
        }
        let kstab = stabilization(self.tag, &kin, d)?;
        let k_local = local_stiffness(&kin, &kstab, d);
        for i in 0..N_DOF {
            for j in 0..N_DOF {
                let v = k_local[i * N_DOF + j];
                if v != 0.0 {
                    out[map_idx(i, self.ndf)][map_idx(j, self.ndf)] += v;
                }
            }
        }
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        let _ = ctx;
        let ndof = self.ndof();
        if out.len() != ndof {
            return Err(FeaError::bad_args(format!(
                "SSPbrick {}: resisting_force expects a vector of len {ndof}, got {}",
                self.tag,
                out.len()
            )));
        }
        out.zero();
        for i in 0..ndof {
            let v = self.resisting[i];
            out[i] = if v == 0.0 { 0.0 } else { v };
        }
        Ok(())
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.material.commit_state()?;
        self.c_strain = self.strain;
        self.c_stress = self.stress;
        self.c_resisting.copy_from_slice(&self.resisting);
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.material.revert_to_last_commit()?;
        self.strain = self.c_strain;
        self.stress = self.c_stress;
        self.resisting.copy_from_slice(&self.c_resisting);
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.material.revert_to_start()?;
        self.strain = [0.0; N_COMP];
        self.stress = [0.0; N_COMP];
        self.resisting.fill(0.0);
        self.c_strain = [0.0; N_COMP];
        self.c_stress = [0.0; N_COMP];
        self.c_resisting.fill(0.0);
        Ok(())
    }

    fn stress(&self) -> Option<Vec<f64>> {
        Some(self.stress.to_vec())
    }

    fn strain(&self) -> Option<Vec<f64>> {
        Some(self.strain.to_vec())
    }

    fn body_force_load(&self, ctx: &ElemCtx, values: &[f64]) -> Result<Vec<f64>, FeaError> {
        if values.len() != self.ndm {
            return Err(FeaError::bad_args(format!(
                "SSPbrick {}: bodyForce expects {} values, got {}",
                self.tag,
                self.ndm,
                values.len()
            )));
        }
        for (i, &v) in values.iter().enumerate() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "SSPbrick {}: bodyForce value[{i}] = {v}",
                    self.tag
                )));
            }
        }
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let kin = kinematics(self.tag, &coords)?;
        let ndof = self.ndof();
        let mut out = vec![0.0f64; ndof];
        for (a, &w) in kin.jac_w.iter().enumerate() {
            for d in 0..self.ndm {
                out[a * self.ndf + d] += w * values[d];
            }
        }
        Ok(out)
    }

    fn surface_load(
        &self,
        ctx: &ElemCtx,
        edge: usize,
        values: &[f64],
    ) -> Result<Vec<f64>, FeaError> {
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        hex8::face_load(self.tag, "SSPbrick", &coords, edge, values, self.ndf)
    }

    fn clone_box(&self) -> Box<dyn Element> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("SSPbrick")),
            ("tag", StateValue::int(self.tag as i64)),
            ("nodes", state_tags(&self.nodes)),
            ("material", self.material.snapshot()?),
            (
                "state",
                StateValue::obj(vec![
                    ("strain", StateValue::f64s(&self.strain)),
                    ("stress", StateValue::f64s(&self.stress)),
                    ("resisting", StateValue::f64s(&self.resisting)),
                    ("cStrain", StateValue::f64s(&self.c_strain)),
                    ("cStress", StateValue::f64s(&self.c_stress)),
                    ("cResisting", StateValue::f64s(&self.c_resisting)),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "SSPbrick snapshot",
            &["type", "tag", "nodes", "material", "state"],
        )?;
        let mat = snapshot.req_obj("material")?;
        check_type(mat, self.material.type_name(), "SSPbrick material")?;
        self.material.restore_state(mat)?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "SSPbrick state",
            &[
                "strain",
                "stress",
                "resisting",
                "cStrain",
                "cStress",
                "cResisting",
            ],
        )?;
        let ndof = N_NODES * self.ndf;
        self.strain = read_fixed::<N_COMP>(st.req("strain")?, "SSPbrick strain")?;
        self.stress = read_fixed::<N_COMP>(st.req("stress")?, "SSPbrick stress")?;
        self.resisting = read_vec_exact(st.req("resisting")?, "SSPbrick resisting", ndof)?;
        self.c_strain = read_fixed::<N_COMP>(st.req("cStrain")?, "SSPbrick cStrain")?;
        self.c_stress = read_fixed::<N_COMP>(st.req("cStress")?, "SSPbrick cStress")?;
        self.c_resisting = read_vec_exact(st.req("cResisting")?, "SSPbrick cResisting", ndof)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::needless_range_loop)]
    use super::*;
    use feajs_core::{Node, NodeMap};
    use feajs_materials::ElasticIsotropic;

    fn mat(e: f64, nu: f64) -> Box<dyn NDMaterial> {
        Box::new(ElasticIsotropic::new(e, nu).unwrap())
    }

    fn unit_cube() -> [[f64; 3]; 8] {
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ]
    }

    fn distorted_cube() -> [[f64; 3]; 8] {
        [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.2, 1.0, 0.0],
            [0.2, 1.1, 0.0],
            [0.1, 0.2, 1.2],
            [2.1, 0.2, 1.2],
            [2.3, 1.2, 1.2],
            [0.3, 1.2, 1.2],
        ]
    }

    fn nodes_hex(coords: &[[f64; 3]; 8], ndf: usize) -> NodeMap {
        let mut m = NodeMap::default();
        for (i, c) in coords.iter().enumerate() {
            m.insert(
                (i + 1) as Tag,
                Node::new((i + 1) as Tag, vec![c[0], c[1], c[2]], ndf),
            );
        }
        m
    }

    #[test]
    fn cube_stiffness_matches_opensees_and_patch() {
        // 单位立方体，E=1000, nu=0.3：与 OpenSees 3.8 SSPbrick 刚度提取参考值对拍。
        let coords = unit_cube();
        let mut nodes = nodes_hex(&coords, 3);
        let e = 1000.0;
        let nu = 0.3;
        let mut b = SspBrick::new(1, [1, 2, 3, 4, 5, 6, 7, 8], mat(e, nu), 3, 3).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 3,
            ndf: 3,
        };
        let mut k = Matrix::zeros(24, 24);
        b.tangent_stiff(&mut ctx, &mut k).unwrap();
        let mut trace = 0.0;
        for i in 0..24 {
            trace += k[i][i];
            for j in 0..24 {
                assert!((k[i][j] - k[j][i]).abs() < 1e-8, "sym {i},{j}");
            }
        }
        // OpenSees 3.8 提取：K[0][0] = 199.36660561660563，trace = 4784.798534798535
        assert!(
            (k[0][0] - 199.36660561660563).abs() < 1e-8,
            "K00 = {}",
            k[0][0]
        );
        assert!((trace - 4784.798534798535).abs() < 1e-7, "trace = {trace}");
        // 刚体平动 + 转动零能（ω × r）
        let mut modes: Vec<Vec<f64>> = Vec::new();
        for c in 0..3 {
            let mut v = vec![0.0; 24];
            for a in 0..8 {
                v[3 * a + c] = 1.0;
            }
            modes.push(v);
        }
        for w in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] {
            let mut v = vec![0.0; 24];
            for (a, c) in coords.iter().enumerate() {
                let wxr = [
                    w[1] * c[2] - w[2] * c[1],
                    w[2] * c[0] - w[0] * c[2],
                    w[0] * c[1] - w[1] * c[0],
                ];
                for d in 0..3 {
                    v[3 * a + d] = wxr[d];
                }
            }
            modes.push(v);
        }
        for v in modes {
            let f = k.mul_vec(&Vector::from_vec(v)).unwrap();
            assert!(f.norm() < 1e-8, "rigid mode norm = {}", f.norm());
        }
        // 线性位移场：u = A x
        let a = [
            [0.001, 0.002, -0.0005],
            [-0.0004, 0.0008, 0.0003],
            [0.0002, -0.0006, 0.0009],
        ];
        for (i, c) in coords.iter().enumerate() {
            let n = ctx.nodes.get_mut(&((i + 1) as Tag)).unwrap();
            for r in 0..3 {
                n.disp[r] = a[r][0] * c[0] + a[r][1] * c[1] + a[r][2] * c[2];
            }
        }
        b.update(&mut ctx).unwrap();
        let eps = [
            a[0][0],
            a[1][1],
            a[2][2],
            a[0][1] + a[1][0],
            a[1][2] + a[2][1],
            a[0][2] + a[2][0],
        ];
        let lam = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let mu = e / (2.0 * (1.0 + nu));
        let tr = eps[0] + eps[1] + eps[2];
        let sig = [
            lam * tr + 2.0 * mu * eps[0],
            lam * tr + 2.0 * mu * eps[1],
            lam * tr + 2.0 * mu * eps[2],
            mu * eps[3],
            mu * eps[4],
            mu * eps[5],
        ];
        let st = b.stress().unwrap();
        let sr = b.strain().unwrap();
        assert_eq!(st.len(), 6);
        assert_eq!(sr.len(), 6);
        for j in 0..6 {
            assert!((sr[j] - eps[j]).abs() < 1e-11, "strain {j}");
            assert!((st[j] - sig[j]).abs() < 1e-8, "stress {j}");
        }
        // 体荷载：单位立方体每节点体积权 1/8（OpenSees 一致）
        let body = b.body_force_load(&ctx, &[1.0, 2.0, 3.0]).unwrap();
        for a_idx in 0..8 {
            for d in 0..3 {
                assert!((body[3 * a_idx + d] - [1.0, 2.0, 3.0][d] / 8.0).abs() < 1e-12);
            }
        }
        // 面荷载：面 4（ξ=+1，节点 2,3,7,6）t=[1,0,0] → 每节点 1/4
        let fl = b.surface_load(&ctx, 4, &[1.0, 0.0, 0.0]).unwrap();
        for a_idx in 0..8 {
            let on = [1usize, 2, 6, 5].contains(&a_idx);
            assert!((fl[3 * a_idx] - if on { 0.25 } else { 0.0 }).abs() < 1e-12);
        }
        assert!(matches!(
            b.surface_load(&ctx, 0, &[1.0, 0.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            b.surface_load(&ctx, 7, &[1.0, 0.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            b.surface_load(&ctx, 1, &[1.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            b.body_force_load(&ctx, &[1.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
    }

    #[test]
    fn distorted_patch_stabilization_and_body_force() {
        // 畸变六面体：线性位移场 → Bnot·u 精确复现常应变（patch test）
        let coords = distorted_cube();
        let mut nodes = nodes_hex(&coords, 3);
        let e = 1500.0;
        let nu = 0.25;
        let mut b = SspBrick::new(1, [1, 2, 3, 4, 5, 6, 7, 8], mat(e, nu), 3, 3).unwrap();
        let a = [
            [0.01, 0.002, -0.001],
            [-0.003, 0.004, 0.0005],
            [0.001, -0.002, 0.003],
        ];
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 3,
            ndf: 3,
        };
        for (i, c) in coords.iter().enumerate() {
            let n = ctx.nodes.get_mut(&((i + 1) as Tag)).unwrap();
            for r in 0..3 {
                n.disp[r] = a[r][0] * c[0] + a[r][1] * c[1] + a[r][2] * c[2];
            }
        }
        b.update(&mut ctx).unwrap();
        let eps = [
            a[0][0],
            a[1][1],
            a[2][2],
            a[0][1] + a[1][0],
            a[1][2] + a[2][1],
            a[0][2] + a[2][0],
        ];
        let sr = b.strain().unwrap();
        let st = b.stress().unwrap();
        let lam = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let mu = e / (2.0 * (1.0 + nu));
        let tr = eps[0] + eps[1] + eps[2];
        let sig = [
            lam * tr + 2.0 * mu * eps[0],
            lam * tr + 2.0 * mu * eps[1],
            lam * tr + 2.0 * mu * eps[2],
            mu * eps[3],
            mu * eps[4],
            mu * eps[5],
        ];
        for j in 0..6 {
            assert!((sr[j] - eps[j]).abs() < 1e-11, "strain {j}");
            assert!((st[j] - sig[j]).abs() < 1e-8, "stress {j}");
        }
        // 体荷载节点权：与 OpenSees 畸变立方体（平行四边形顶面）b=(1,2,3) 提取一致（polyJac）
        let body = b.body_force_load(&ctx, &[1.0, 2.0, 3.0]).unwrap();
        let expected_w = [
            0.3082788984375,
            0.3082146796875,
            0.3082211015625,
            0.3082853203125,
            0.3082211015625,
            0.3082853203125,
            0.3082788984375,
            0.3082146796875,
        ];
        for i in 0..8 {
            for d in 0..3 {
                let bv = [1.0, 2.0, 3.0][d];
                assert!(
                    (body[3 * i + d] - expected_w[i] * bv).abs() < 1e-6,
                    "body[{i}][{d}] = {} vs {}",
                    body[3 * i + d],
                    expected_w[i] * bv
                );
            }
        }
        // 畸变立方体体积（mVol）2.466；面 2（顶面平行四边形面积 2）t=[1,0,0] 每节点 0.5
        let fl = b.surface_load(&ctx, 2, &[1.0, 0.0, 0.0]).unwrap();
        for a_idx in 0..8 {
            let on = [4usize, 5, 6, 7].contains(&a_idx);
            assert!((fl[3 * a_idx] - if on { 0.5 } else { 0.0 }).abs() < 1e-12);
        }
    }

    #[test]
    fn validation_clone_commit_revert_and_geometry() {
        let coords = unit_cube();
        // 几何非法：底面节点 2 与节点 1 重合（退化）→ det=0；顺时针 → 拒绝
        {
            let mut bad = coords;
            bad[1] = [0.0, 0.0, 0.0];
            assert!(matches!(
                crate::ssp_brick::kinematics(1, &bad),
                Err(FeaError::BadArgs(_))
            ));
            let mut flipped = coords;
            flipped.swap(1, 3);
            assert!(matches!(
                crate::ssp_brick::kinematics(2, &flipped),
                Err(FeaError::BadArgs(_))
            ));
            let mut nodes = nodes_hex(&coords, 3);
            let mut b = SspBrick::new(1, [1, 2, 3, 4, 5, 6, 7, 8], mat(1000.0, 0.3), 3, 3).unwrap();
            let mut ctx = ElemCtx {
                nodes: &mut nodes,
                ndm: 3,
                ndf: 3,
            };
            ctx.nodes.get_mut(&2).unwrap().coords = vec![0.0, 0.0, 0.0];
            assert!(matches!(b.update(&mut ctx), Err(FeaError::BadArgs(_))));
            let mut k = Matrix::zeros(24, 24);
            assert!(matches!(
                b.tangent_stiff(&mut ctx, &mut k),
                Err(FeaError::BadArgs(_))
            ));
        }
        // 构造参数校验
        assert!(matches!(
            SspBrick::new(2, [1, 1, 3, 4, 5, 6, 7, 8], mat(1000.0, 0.3), 3, 3),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            SspBrick::new(2, [1, 2, 3, 4, 5, 6, 7, 8], mat(1000.0, 0.3), 2, 2),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            SspBrick::new(2, [1, 2, 3, 4, 5, 6, 7, 8], mat(1000.0, 0.3), 3, 2),
            Err(FeaError::BadArgs(_))
        ));
        // clone / commit / revert
        let mut nodes = nodes_hex(&coords, 3);
        let mut b = SspBrick::new(1, [1, 2, 3, 4, 5, 6, 7, 8], mat(1000.0, 0.3), 3, 3).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 3,
            ndf: 3,
        };
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.001;
        b.update(&mut ctx).unwrap();
        let s1 = b.stress().unwrap()[0];
        b.commit_state().unwrap();
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.002;
        b.update(&mut ctx).unwrap();
        assert!((b.stress().unwrap()[0] - 2.0 * s1).abs() < 1e-9);
        b.revert_to_last_commit().unwrap();
        assert!((b.stress().unwrap()[0] - s1).abs() < 1e-12);
        let mut c = b.clone_box();
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.003;
        b.update(&mut ctx).unwrap();
        c.update(&mut ctx).unwrap();
        assert!((b.stress().unwrap()[0] - 3.0 * s1).abs() < 1e-9);
        assert!((c.stress().unwrap()[0] - 3.0 * s1).abs() < 1e-9);
        b.revert_to_start().unwrap();
        assert_eq!(b.stress().unwrap(), vec![0.0; 6]);
        assert_eq!(b.strain().unwrap(), vec![0.0; 6]);
    }
}
