// SPDX-License-Identifier: MIT OR Apache-2.0
//! `ShellMITC4` — 4 节点平壳单元（M4-03）：膜（平面应力）+ Mindlin–Reissner 板弯曲
//! + MITC4 假定横向剪应变（Bathe & Dvorkin 1985）+ 钻转（drilling）稳定化。
//!
//! 公式出处：Bathe & Dvorkin, *International Journal for Numerical Methods in
//! Engineering* 21(2):367–383 (1985)（MITC4 协变横向剪应变 tying）；Bathe, *Finite
//! Element Procedures* (1996) §5.3/§5.4；Cook, Malkus, Plesha & Witt, *Concepts and
//! Applications of Finite Element Analysis*, 4th ed. (2002) §6/§11。实现按论文公式
//! 独立推导；离散约定（局部轴、符号、钻转项、畸变四边形上的剪应变变换）以
//! OpenSees 3.8 `ShellMITC4` 黑盒刚度提取对拍校准，见
//! `docs/specs/M4-03-shell-mitc4-rigid-diaphragm.md` 与 `oracle/probes/probe_shell_mitc4.py`。
//!
//! 局部坐标与未知量（每节点 `[ux, uy, uz, rx, ry, rz]` → 局部 `[u, v, w, θx, θy, θz]`）：
//! - 局部正交右手系由 4 节点坐标构造：`ez = normalize(d13 × d24)`（`d13 = x3−x1`、
//!   `d24 = x4−x2`），`ex = normalize((x2−x1) − ((x2−x1)·ez) ez)`，`ey = ez × ex`；
//!   节点在局部 `xy` 平面上的投影坐标用于映射（翘曲四边形投影到过节点 1 的平均平面，
//!   局部 z 偏移不进入刚度积分——与 OpenSees 3.8 黑盒刚度一致）。
//! - 节点顺序：从局部 `+z` 看为逆时针 1-2-3-4。
//! - 膜应变 `ε_m = [u_,x, v_,y, u_,y + v_,x]`，`N = C_m ε_m`；
//! - 弯曲曲率 `κ = [θy_,x, −θx_,y, θy_,y − θx_,x]`，`M = D_b κ`；
//! - 横向剪切 `γ = [w_,x + θy, w_,y − θx]`，`Q = (5/6) G h γ`；
//! - 钻转稳定化 `δ = θz + 0.5 u_,y − 0.5 v_,x`，能量 `½ G h ∫ δ² dA`。
//! - MITC4 假定剪应变：在 4 条边中点 tying 点 A(0,−1)、C(0,1)（`γ_ξz`）与
//!   D(−1,0)、B(1,0)（`γ_ηz`）计算协变剪应变
//!   `γ_ξz = w_,ξ + x_,ξ θy − y_,ξ θx`（η 同理），再按 `½(1∓η)`、`½(1∓ξ)` 线性插值；
//!   在每个 2×2 Gauss 点变换到局部笛卡尔轴。畸变（非平行四边形）四边形上变换采用与
//!   OpenSees 3.8 黑盒对拍标定的形式：用单元中心切向方向与 Gauss 点切向模长构造
//!   `M`（平行四边形上等于精确 `J⁻¹`；公式见 `shell_geometry` 中 `bshear` 组装）。
//! - `stress()/strain()`：4 个 2×2 Gauss 点（顺序 `(−,−),(+,−),(+,+),(−,+)`）各 6 元：
//!   应变 `[ε11, ε22, γ12, κ11, κ22, κ12]`，应力合力
//!   `[N11, N22, N12, M11, M22, M12]`（膜内力与弯矩合力，每单位长度；局部坐标轴）。
//! - `body_force_load`：`h·∫ Nᵀ b dA`（`b` 为全局单位体积力，仅平动 dof）；
//! - `surface_load`（整面，`edge/face = 1`）：`∫ Nᵀ t dA`（`t` 为全局单位面积力，仅平动 dof）。
//! - `force()` = `K d`（线性弹性，无单元荷载计入）。

#![allow(clippy::needless_range_loop)]

use feajs_core::{ElemCtx, Element, FeaError, Matrix, StateValue, Tag, Vector};

use crate::shell_section::ElasticMembranePlateSection;
use crate::state_util::{check_len, check_type, read_vec_exact, state_tags};

const N_NODES: usize = 4;
const N_GP: usize = 4;
const NDOF: usize = N_NODES * 6;
/// `compute_layers` 返回：`(局部抗力, 4 GP × 6 应变, 4 GP × 6 应力合力)`。
type LayerResult = ([f64; NDOF], [f64; N_GP * 6], [f64; N_GP * 6]);

/// 2×2 Gauss 点：`(−,−), (+,−), (+,+), (−,+)`（权重均 1）。
const GAUSS: [(f64, f64); N_GP] = [
    (-0.577_350_269_189_625_7, -0.577_350_269_189_625_7),
    (0.577_350_269_189_625_7, -0.577_350_269_189_625_7),
    (0.577_350_269_189_625_7, 0.577_350_269_189_625_7),
    (-0.577_350_269_189_625_7, 0.577_350_269_189_625_7),
];

/// 双线性形函数与自然坐标导数（节点顺序 1-2-3-4）。
fn shape(xi: f64, eta: f64) -> ([f64; N_NODES], [f64; N_NODES], [f64; N_NODES]) {
    let n = [
        0.25 * (1.0 - xi) * (1.0 - eta),
        0.25 * (1.0 + xi) * (1.0 - eta),
        0.25 * (1.0 + xi) * (1.0 + eta),
        0.25 * (1.0 - xi) * (1.0 + eta),
    ];
    let dxi = [
        -0.25 * (1.0 - eta),
        0.25 * (1.0 - eta),
        0.25 * (1.0 + eta),
        -0.25 * (1.0 + eta),
    ];
    let deta = [
        -0.25 * (1.0 - xi),
        -0.25 * (1.0 + xi),
        0.25 * (1.0 + xi),
        0.25 * (1.0 - xi),
    ];
    (n, dxi, deta)
}

/// 某自然坐标点的投影 Jacobian 数据。
struct LocalJac {
    n: [f64; N_NODES],
    dxi: [f64; N_NODES],
    deta: [f64; N_NODES],
    /// `J = [[x_,ξ, y_,ξ], [x_,η, y_,η]]`
    j: [[f64; 2]; 2],
    det_j: f64,
    dndx: [f64; N_NODES],
    dndy: [f64; N_NODES],
}

fn local_jac(tag: Tag, xy: &[[f64; 2]; N_NODES], xi: f64, eta: f64) -> Result<LocalJac, FeaError> {
    let (n, dxi, deta) = shape(xi, eta);
    let mut x_xi = 0.0;
    let mut y_xi = 0.0;
    let mut x_eta = 0.0;
    let mut y_eta = 0.0;
    for a in 0..N_NODES {
        x_xi += dxi[a] * xy[a][0];
        y_xi += dxi[a] * xy[a][1];
        x_eta += deta[a] * xy[a][0];
        y_eta += deta[a] * xy[a][1];
    }
    let det_j = x_xi * y_eta - y_xi * x_eta;
    if !det_j.is_finite() || det_j <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "ShellMITC4 {tag}: non-positive projected Jacobian (concave/self-intersecting/degenerate node order)"
        )));
    }
    let mut dndx = [0.0f64; N_NODES];
    let mut dndy = [0.0f64; N_NODES];
    for a in 0..N_NODES {
        dndx[a] = (y_eta * dxi[a] - y_xi * deta[a]) / det_j;
        dndy[a] = (-x_eta * dxi[a] + x_xi * deta[a]) / det_j;
    }
    Ok(LocalJac {
        n,
        dxi,
        deta,
        j: [[x_xi, y_xi], [x_eta, y_eta]],
        det_j,
        dndx,
        dndy,
    })
}

/// 协变剪应变 tying 行（局部 dof 24）：`kind_xi = true` 为 `γ_ξz`，否则 `γ_ηz`。
fn tying_row(
    tag: Tag,
    xy: &[[f64; 2]; N_NODES],
    xi0: f64,
    eta0: f64,
    kind_xi: bool,
) -> Result<[f64; NDOF], FeaError> {
    let jac = local_jac(tag, xy, xi0, eta0)?;
    let mut row = [0.0f64; NDOF];
    for a in 0..N_NODES {
        let base = a * 6;
        if kind_xi {
            row[base + 2] += jac.dxi[a];
            row[base + 4] += jac.j[0][0] * jac.n[a];
            row[base + 3] -= jac.j[0][1] * jac.n[a];
        } else {
            row[base + 2] += jac.deta[a];
            row[base + 4] += jac.j[1][0] * jac.n[a];
            row[base + 3] -= jac.j[1][1] * jac.n[a];
        }
    }
    Ok(row)
}

/// 单个 Gauss 点的数据。
struct ShellGp {
    det_j: f64,
    n: [f64; N_NODES],
    dndx: [f64; N_NODES],
    dndy: [f64; N_NODES],
    /// 局部笛卡尔剪应变 `[γ_xz, γ_yz]` 对 24 个局部 dof 的 B 矩阵。
    bshear: [[f64; NDOF]; 2],
}

/// 局部几何（基向量 + 各 Gauss 点预计算数据）。
struct ShellGeom {
    ex: [f64; 3],
    ey: [f64; 3],
    ez: [f64; 3],
    gp: [ShellGp; N_GP],
}

/// 全局向量 → 局部向量。
fn global_to_local(geom: &ShellGeom, g: [f64; 3]) -> [f64; 3] {
    [
        g[0] * geom.ex[0] + g[1] * geom.ex[1] + g[2] * geom.ex[2],
        g[0] * geom.ey[0] + g[1] * geom.ey[1] + g[2] * geom.ey[2],
        g[0] * geom.ez[0] + g[1] * geom.ez[1] + g[2] * geom.ez[2],
    ]
}

/// 局部 dof（`a*6 + c`）→ 全局 dof + 系数（每个局部 dof 映射到 3 个全局 dof）。
fn local_to_global_map(geom: &ShellGeom) -> [[(usize, f64); 3]; NDOF] {
    let mut map = [[(0usize, 0.0f64); 3]; NDOF];
    for a in 0..N_NODES {
        for c in 0..6 {
            let local_axis = if c < 3 { c } else { c - 3 };
            let target_base = if c < 3 { a * 6 } else { a * 6 + 3 };
            let basis = match local_axis {
                0 => geom.ex,
                1 => geom.ey,
                _ => geom.ez,
            };
            for g in 0..3 {
                map[a * 6 + c][g] = (target_base + g, basis[g]);
            }
        }
    }
    map
}

/// 由 4 节点全局坐标构造局部几何（投影映射 + 2×2 Gauss 预计算 + MITC4 剪应变 B）。
fn shell_geometry(tag: Tag, coords: &[[f64; 3]; N_NODES]) -> Result<ShellGeom, FeaError> {
    for c in coords {
        if c.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::bad_args(format!(
                "ShellMITC4 {tag}: non-finite node coordinate"
            )));
        }
    }
    let d13 = [
        coords[2][0] - coords[0][0],
        coords[2][1] - coords[0][1],
        coords[2][2] - coords[0][2],
    ];
    let d24 = [
        coords[3][0] - coords[1][0],
        coords[3][1] - coords[1][1],
        coords[3][2] - coords[1][2],
    ];
    let mut ez = [
        d13[1] * d24[2] - d13[2] * d24[1],
        d13[2] * d24[0] - d13[0] * d24[2],
        d13[0] * d24[1] - d13[1] * d24[0],
    ];
    let n_norm = (ez[0] * ez[0] + ez[1] * ez[1] + ez[2] * ez[2]).sqrt();
    if !n_norm.is_finite() || n_norm <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "ShellMITC4 {tag}: degenerate geometry (zero area / collinear nodes)"
        )));
    }
    ez = [ez[0] / n_norm, ez[1] / n_norm, ez[2] / n_norm];
    let e12 = [
        coords[1][0] - coords[0][0],
        coords[1][1] - coords[0][1],
        coords[1][2] - coords[0][2],
    ];
    let e12_dot = e12[0] * ez[0] + e12[1] * ez[1] + e12[2] * ez[2];
    let mut ex = [
        e12[0] - e12_dot * ez[0],
        e12[1] - e12_dot * ez[1],
        e12[2] - e12_dot * ez[2],
    ];
    let ex_norm = (ex[0] * ex[0] + ex[1] * ex[1] + ex[2] * ex[2]).sqrt();
    if !ex_norm.is_finite() || ex_norm <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "ShellMITC4 {tag}: degenerate geometry (edge 1-2 parallel to normal)"
        )));
    }
    ex = [ex[0] / ex_norm, ex[1] / ex_norm, ex[2] / ex_norm];
    let ey = [
        ez[1] * ex[2] - ez[2] * ex[1],
        ez[2] * ex[0] - ez[0] * ex[2],
        ez[0] * ex[1] - ez[1] * ex[0],
    ];

    // 投影局部坐标（相对节点 1；z 偏移忽略）。
    let mut xy = [[0.0f64; 2]; N_NODES];
    for a in 0..N_NODES {
        let rel = [
            coords[a][0] - coords[0][0],
            coords[a][1] - coords[0][1],
            coords[a][2] - coords[0][2],
        ];
        xy[a] = [
            rel[0] * ex[0] + rel[1] * ex[1] + rel[2] * ex[2],
            rel[0] * ey[0] + rel[1] * ey[1] + rel[2] * ey[2],
        ];
    }

    // 几何校验：4 角点 + 4 Gauss 点投影 detJ > 0（detJ 对双线性投影映射为 ξ,η 的仿射函数；
    // 仍采用采样校验，不声称对任意三维翘曲内部点都成立）。
    for (k, (xi, eta)) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .into_iter()
        .enumerate()
    {
        if let Err(_e) = local_jac(tag, &xy, xi, eta) {
            return Err(FeaError::bad_args(format!(
                "ShellMITC4 {tag}: non-positive projected Jacobian at corner {} (concave/self-intersecting/degenerate node order)",
                k + 1
            )));
        }
    }
    for (gp, &(xi, eta)) in GAUSS.iter().enumerate() {
        if let Err(_e) = local_jac(tag, &xy, xi, eta) {
            return Err(FeaError::bad_args(format!(
                "ShellMITC4 {tag}: non-positive projected Jacobian at Gauss point {gp} (concave/self-intersecting/degenerate node order)"
            )));
        }
    }

    // MITC4 tying 行：A(0,-1), C(0,1), D(-1,0), B(1,0)。
    let row_a = tying_row(tag, &xy, 0.0, -1.0, true)?;
    let row_c = tying_row(tag, &xy, 0.0, 1.0, true)?;
    let row_d = tying_row(tag, &xy, -1.0, 0.0, false)?;
    let row_b = tying_row(tag, &xy, 1.0, 0.0, false)?;

    let j0 = local_jac(tag, &xy, 0.0, 0.0)?.j;
    let n_xi0 = (j0[0][0] * j0[0][0] + j0[0][1] * j0[0][1]).sqrt();
    let n_eta0 = (j0[1][0] * j0[1][0] + j0[1][1] * j0[1][1]).sqrt();
    if !n_xi0.is_finite() || !n_eta0.is_finite() || n_xi0 <= 0.0 || n_eta0 <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "ShellMITC4 {tag}: degenerate center Jacobian"
        )));
    }

    let mut gp_data = Vec::with_capacity(N_GP);
    for (gp, &(xi, eta)) in GAUSS.iter().enumerate() {
        let jac = local_jac(tag, &xy, xi, eta)?;
        // 协变 tying 插值。
        let mut cov_xi = [0.0f64; NDOF];
        let mut cov_eta = [0.0f64; NDOF];
        let wx0 = 0.5 * (1.0 - eta);
        let wx1 = 0.5 * (1.0 + eta);
        let we0 = 0.5 * (1.0 - xi);
        let we1 = 0.5 * (1.0 + xi);
        for j in 0..NDOF {
            cov_xi[j] = wx0 * row_a[j] + wx1 * row_c[j];
            cov_eta[j] = we0 * row_d[j] + we1 * row_b[j];
        }
        // 畸变四边形对拍标定变换：中心切向方向 + Gauss 点切向模长。
        let a_xi = jac.j[0];
        let a_eta = jac.j[1];
        let n_xi = (a_xi[0] * a_xi[0] + a_xi[1] * a_xi[1]).sqrt();
        let n_eta = (a_eta[0] * a_eta[0] + a_eta[1] * a_eta[1]).sqrt();
        if !n_xi.is_finite() || !n_eta.is_finite() || n_xi <= 0.0 || n_eta <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ShellMITC4 {tag}: degenerate Jacobian at Gauss point {gp}"
            )));
        }
        let ax_eff = [(n_xi / n_xi0) * j0[0][0], (n_xi / n_xi0) * j0[0][1]];
        let ae_eff = [(n_eta / n_eta0) * j0[1][0], (n_eta / n_eta0) * j0[1][1]];
        let inv_det = 1.0 / jac.det_j;
        let m00 = ae_eff[1] * inv_det;
        let m01 = -ax_eff[1] * inv_det;
        let m10 = -ae_eff[0] * inv_det;
        let m11 = ax_eff[0] * inv_det;
        let mut bshear = [[0.0f64; NDOF]; 2];
        for j in 0..NDOF {
            bshear[0][j] = m00 * cov_xi[j] + m01 * cov_eta[j];
            bshear[1][j] = m10 * cov_xi[j] + m11 * cov_eta[j];
        }
        gp_data.push(ShellGp {
            det_j: jac.det_j,
            n: jac.n,
            dndx: jac.dndx,
            dndy: jac.dndy,
            bshear,
        });
    }
    let gp: [ShellGp; N_GP] = gp_data
        .try_into()
        .map_err(|_| FeaError::Other("ShellMITC4: internal Gauss point count".to_string()))?;
    Ok(ShellGeom { ex, ey, ez, gp })
}

/// 校验 `ShellMITC4` 投影几何（`Session::add_shell_mitc4` 预检）。
pub fn check_shell_geometry(tag: Tag, coords: &[[f64; 3]; N_NODES]) -> Result<(), FeaError> {
    shell_geometry(tag, coords).map(|_| ())
}

/// 4 节点 MITC4 平壳单元。
pub struct ShellMitc4 {
    tag: Tag,
    nodes: [Tag; N_NODES],
    section: ElasticMembranePlateSection,
    ndm: usize,
    ndf: usize,
    /// 4 GP × 6：`[ε11, ε22, γ12, κ11, κ22, κ12]`。
    strain: Vec<f64>,
    /// 4 GP × 6：`[N11, N22, N12, M11, M22, M12]`。
    stress: Vec<f64>,
    /// 最近一次 `update()` 的全局抗力向量（24）。
    resisting: Vec<f64>,
    c_strain: Vec<f64>,
    c_stress: Vec<f64>,
    c_resisting: Vec<f64>,
}

impl ShellMitc4 {
    /// 构造：要求 `ndm = 3, ndf = 6`；4 个节点 tag 互异；截面已校验。几何在
    /// `add_shell_mitc4` 预检并在此后每次 `update`/`tangent_stiff`/荷载换算时重算校验。
    pub fn new(
        tag: Tag,
        nodes: [Tag; N_NODES],
        section: ElasticMembranePlateSection,
        ndm: usize,
        ndf: usize,
    ) -> Result<Self, FeaError> {
        if ndm != 3 || ndf != 6 {
            return Err(FeaError::bad_args(format!(
                "ShellMITC4 {tag}: requires ndm=3, ndf=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        for a in 0..N_NODES {
            for b in (a + 1)..N_NODES {
                if nodes[a] == nodes[b] {
                    return Err(FeaError::bad_args(format!(
                        "ShellMITC4 {tag}: nodes must be 4 distinct node tags (duplicate {})",
                        nodes[a]
                    )));
                }
            }
        }
        let zero = vec![0.0f64; N_GP * 6];
        Ok(Self {
            tag,
            nodes,
            section,
            ndm,
            ndf,
            strain: zero.clone(),
            stress: zero.clone(),
            resisting: vec![0.0; NDOF],
            c_strain: zero.clone(),
            c_stress: zero,
            c_resisting: vec![0.0; NDOF],
        })
    }

    /// 节点 tag（局部顺序 1-2-3-4）。
    pub fn nodes(&self) -> [Tag; N_NODES] {
        self.nodes
    }

    /// 壳截面参数。
    pub fn section(&self) -> &ElasticMembranePlateSection {
        &self.section
    }

    fn ndof(&self) -> usize {
        N_NODES * self.ndf
    }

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
                    "ShellMITC4 {tag}: node {nt} has fewer than 3 coordinates"
                )));
            }
            coords[a] = [node.coords[0], node.coords[1], node.coords[2]];
        }
        Ok(coords)
    }

    /// 膜应变 B（3×24，局部 dof）。
    fn build_bm(&self, gp: &ShellGp) -> [[f64; NDOF]; 3] {
        let mut b = [[0.0f64; NDOF]; 3];
        for a in 0..N_NODES {
            let p = a * 6;
            let dx = gp.dndx[a];
            let dy = gp.dndy[a];
            b[0][p] = dx;
            b[1][p + 1] = dy;
            b[2][p] = dy;
            b[2][p + 1] = dx;
        }
        b
    }

    /// 弯曲曲率 B（3×24，局部 dof）：`κ = [θy_,x, −θx_,y, θy_,y − θx_,x]`。
    fn build_bb(&self, gp: &ShellGp) -> [[f64; NDOF]; 3] {
        let mut b = [[0.0f64; NDOF]; 3];
        for a in 0..N_NODES {
            let p = a * 6;
            let dx = gp.dndx[a];
            let dy = gp.dndy[a];
            b[0][p + 4] = dx;
            b[1][p + 3] = -dy;
            b[2][p + 4] = dy;
            b[2][p + 3] = -dx;
        }
        b
    }

    /// 钻转稳定化 B（24）：`δ = θz + 0.5 u_,y − 0.5 v_,x`。
    fn build_bd(&self, gp: &ShellGp) -> [f64; NDOF] {
        let mut b = [0.0f64; NDOF];
        for a in 0..N_NODES {
            let p = a * 6;
            b[p] = 0.5 * gp.dndy[a];
            b[p + 1] = -0.5 * gp.dndx[a];
            b[p + 5] = gp.n[a];
        }
        b
    }

    /// 局部节点位移 → 局部应变/应力/抗力（`update` 核心）。
    fn compute_layers(&self, geom: &ShellGeom, l: &[f64; NDOF]) -> Result<LayerResult, FeaError> {
        let cm = self.section.membrane_matrix();
        let db = self.section.bending_matrix();
        let cs = self.section.shear_stiffness();
        let gh = self.section.drilling_stiffness();
        let mut f_local = [0.0f64; NDOF];
        let mut strain = [0.0f64; N_GP * 6];
        let mut stress = [0.0f64; N_GP * 6];
        for gp in 0..N_GP {
            let g = &geom.gp[gp];
            let bm = self.build_bm(g);
            let bb = self.build_bb(g);
            let bd = self.build_bd(g);
            let bs = &g.bshear;
            let mut em = [0.0f64; 3];
            let mut kap = [0.0f64; 3];
            let mut gam = [0.0f64; 2];
            let mut delta = 0.0f64;
            for i in 0..3 {
                for j in 0..NDOF {
                    em[i] += bm[i][j] * l[j];
                    kap[i] += bb[i][j] * l[j];
                }
            }
            for i in 0..2 {
                for j in 0..NDOF {
                    gam[i] += bs[i][j] * l[j];
                }
            }
            for j in 0..NDOF {
                delta += bd[j] * l[j];
            }
            let mut nvec = [0.0f64; 3];
            let mut mvec = [0.0f64; 3];
            for i in 0..3 {
                for j in 0..3 {
                    nvec[i] += cm[i][j] * em[j];
                    mvec[i] += db[i][j] * kap[j];
                }
            }
            let mut qvec = [0.0f64; 2];
            for i in 0..2 {
                qvec[i] = cs * gam[i];
            }
            let qd = gh * delta;
            for j in 0..3 {
                strain[gp * 6 + j] = em[j];
                stress[gp * 6 + j] = nvec[j];
                strain[gp * 6 + 3 + j] = kap[j];
                stress[gp * 6 + 3 + j] = mvec[j];
            }
            let w = g.det_j;
            for j in 0..NDOF {
                let mut v = 0.0;
                for i in 0..3 {
                    v += bm[i][j] * nvec[i] + bb[i][j] * mvec[i];
                }
                for i in 0..2 {
                    v += bs[i][j] * qvec[i];
                }
                v += bd[j] * qd;
                f_local[j] += w * v;
            }
        }
        // 局部抗力 → 全局抗力（仅将非零分量送入，保持零符号规范）。
        let map = local_to_global_map(geom);
        let mut f_global = [0.0f64; NDOF];
        for a in 0..NDOF {
            let v = f_local[a];
            if v != 0.0 {
                for &(gi, c) in &map[a] {
                    f_global[gi] += c * v;
                }
            }
        }
        for v in f_global.iter_mut() {
            if *v == 0.0 {
                *v = 0.0;
            }
        }
        Ok((f_global, strain, stress))
    }
}

impl Clone for ShellMitc4 {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            nodes: self.nodes,
            section: self.section.clone(),
            ndm: self.ndm,
            ndf: self.ndf,
            strain: self.strain.clone(),
            stress: self.stress.clone(),
            resisting: self.resisting.clone(),
            c_strain: self.c_strain.clone(),
            c_stress: self.c_stress.clone(),
            c_resisting: self.c_resisting.clone(),
        }
    }
}

impl Element for ShellMitc4 {
    fn type_name(&self) -> &'static str {
        "ShellMITC4"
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
        let coords = Self::node_coords(ctx, self.tag, &self.nodes)?;
        let geom = shell_geometry(self.tag, &coords)?;
        let mut l = [0.0f64; NDOF];
        for (a, &nt) in self.nodes.iter().enumerate() {
            let node = ctx.nodes.get(&nt).ok_or(FeaError::NotFound {
                kind: "node",
                tag: nt,
            })?;
            if node.disp.len() < 6 {
                return Err(FeaError::bad_args(format!(
                    "ShellMITC4 {}: node {nt} has fewer than 6 dofs",
                    self.tag
                )));
            }
            let ut = global_to_local(&geom, [node.disp[0], node.disp[1], node.disp[2]]);
            let ur = global_to_local(&geom, [node.disp[3], node.disp[4], node.disp[5]]);
            let p = a * 6;
            l[p] = ut[0];
            l[p + 1] = ut[1];
            l[p + 2] = ut[2];
            l[p + 3] = ur[0];
            l[p + 4] = ur[1];
            l[p + 5] = ur[2];
        }
        let (f_global, strain, stress) = self.compute_layers(&geom, &l)?;
        self.resisting = f_global.to_vec();
        self.strain.copy_from_slice(&strain);
        self.stress.copy_from_slice(&stress);
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        let ndof = self.ndof();
        if out.rows() != ndof || out.cols() != ndof {
            return Err(FeaError::bad_args(format!(
                "ShellMITC4 {}: tangent_stiff expects a {ndof}x{ndof} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        let coords = Self::node_coords(ctx, self.tag, &self.nodes)?;
        let geom = shell_geometry(self.tag, &coords)?;
        let cm = self.section.membrane_matrix();
        let db = self.section.bending_matrix();
        let cs = self.section.shear_stiffness();
        let gh = self.section.drilling_stiffness();
        let mut kl = Matrix::zeros(NDOF, NDOF);
        for gp in 0..N_GP {
            let g = &geom.gp[gp];
            let bm = self.build_bm(g);
            let bb = self.build_bb(g);
            let bd = self.build_bd(g);
            let bs = &g.bshear;
            let w = g.det_j;
            for i in 0..NDOF {
                for j in 0..NDOF {
                    let mut acc = 0.0;
                    for p in 0..3 {
                        for q in 0..3 {
                            acc += bm[p][i] * cm[p][q] * bm[q][j] + bb[p][i] * db[p][q] * bb[q][j];
                        }
                    }
                    for p in 0..2 {
                        acc += bs[p][i] * cs * bs[p][j];
                    }
                    acc += bd[i] * gh * bd[j];
                    if acc != 0.0 {
                        kl[i][j] += w * acc;
                    }
                }
            }
        }
        // 局部 → 全局：K_g = T K_l Tᵀ（T 每节点 6×6 = diag(R, R)）。
        let map = local_to_global_map(&geom);
        for a in 0..NDOF {
            for b in 0..NDOF {
                let v = kl[a][b];
                if v == 0.0 {
                    continue;
                }
                for &(gi, ci) in &map[a] {
                    for &(gj, cj) in &map[b] {
                        out[gi][gj] += ci * cj * v;
                    }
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
                "ShellMITC4 {}: resisting_force expects a vector of len {ndof}, got {}",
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
        self.c_strain.copy_from_slice(&self.strain);
        self.c_stress.copy_from_slice(&self.stress);
        self.c_resisting.copy_from_slice(&self.resisting);
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.strain.copy_from_slice(&self.c_strain);
        self.stress.copy_from_slice(&self.c_stress);
        self.resisting.copy_from_slice(&self.c_resisting);
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.strain.fill(0.0);
        self.stress.fill(0.0);
        self.resisting.fill(0.0);
        self.c_strain.fill(0.0);
        self.c_stress.fill(0.0);
        self.c_resisting.fill(0.0);
        Ok(())
    }

    fn stress(&self) -> Option<Vec<f64>> {
        Some(self.stress.clone())
    }

    fn strain(&self) -> Option<Vec<f64>> {
        Some(self.strain.clone())
    }

    fn body_force_load(&self, ctx: &ElemCtx, values: &[f64]) -> Result<Vec<f64>, FeaError> {
        if values.len() != self.ndm {
            return Err(FeaError::bad_args(format!(
                "ShellMITC4 {}: bodyForce expects {} values, got {}",
                self.tag,
                self.ndm,
                values.len()
            )));
        }
        for (i, &v) in values.iter().enumerate() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "ShellMITC4 {}: bodyForce value[{i}] = {v}",
                    self.tag
                )));
            }
        }
        let coords = Self::node_coords(ctx, self.tag, &self.nodes)?;
        let geom = shell_geometry(self.tag, &coords)?;
        let mut out = vec![0.0f64; self.ndof()];
        let h = self.section.h();
        for gp in 0..N_GP {
            let g = &geom.gp[gp];
            for a in 0..N_NODES {
                let factor = h * g.det_j * g.n[a];
                for d in 0..3 {
                    out[a * 6 + d] += factor * values[d];
                }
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
        if edge != 1 {
            return Err(FeaError::bad_args(format!(
                "ShellMITC4 {}: surfaceLoad supports only edge/face 1 (whole face), got {edge}",
                self.tag
            )));
        }
        if values.len() != self.ndm {
            return Err(FeaError::bad_args(format!(
                "ShellMITC4 {}: surfaceLoad expects {} values, got {}",
                self.tag,
                self.ndm,
                values.len()
            )));
        }
        for (i, &v) in values.iter().enumerate() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "ShellMITC4 {}: surfaceLoad value[{i}] = {v}",
                    self.tag
                )));
            }
        }
        let coords = Self::node_coords(ctx, self.tag, &self.nodes)?;
        let geom = shell_geometry(self.tag, &coords)?;
        let mut out = vec![0.0f64; self.ndof()];
        for gp in 0..N_GP {
            let g = &geom.gp[gp];
            for a in 0..N_NODES {
                let factor = g.det_j * g.n[a];
                for d in 0..3 {
                    out[a * 6 + d] += factor * values[d];
                }
            }
        }
        Ok(out)
    }

    fn clone_box(&self) -> Box<dyn Element> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("ShellMITC4")),
            ("tag", StateValue::int(self.tag as i64)),
            ("nodes", state_tags(&self.nodes)),
            (
                "section",
                StateValue::obj(vec![
                    ("type", StateValue::str("ElasticMembranePlateSection")),
                    ("E", StateValue::num(self.section.e())),
                    ("nu", StateValue::num(self.section.nu())),
                    ("h", StateValue::num(self.section.h())),
                ]),
            ),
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
            "ShellMITC4 snapshot",
            &["type", "tag", "nodes", "section", "state"],
        )?;
        let sec = snapshot.req_obj("section")?;
        check_type(sec, "ElasticMembranePlateSection", "ShellMITC4 section")?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "ShellMITC4 state",
            &[
                "strain",
                "stress",
                "resisting",
                "cStrain",
                "cStress",
                "cResisting",
            ],
        )?;
        let n_gp_state = N_GP * 6;
        let ndof = N_NODES * self.ndf;
        self.strain = read_vec_exact(st.req("strain")?, "ShellMITC4 strain", n_gp_state)?;
        self.stress = read_vec_exact(st.req("stress")?, "ShellMITC4 stress", n_gp_state)?;
        self.resisting = read_vec_exact(st.req("resisting")?, "ShellMITC4 resisting", ndof)?;
        self.c_strain = read_vec_exact(st.req("cStrain")?, "ShellMITC4 cStrain", n_gp_state)?;
        self.c_stress = read_vec_exact(st.req("cStress")?, "ShellMITC4 cStress", n_gp_state)?;
        self.c_resisting = read_vec_exact(st.req("cResisting")?, "ShellMITC4 cResisting", ndof)?;
        check_len("ShellMITC4 resisting", self.resisting.len(), ndof)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use feajs_core::{Node, NodeMap};

    fn section() -> ElasticMembranePlateSection {
        ElasticMembranePlateSection::new(1000.0, 0.3, 0.1).unwrap()
    }

    fn nodes_flat(coords: &[[f64; 3]; 4]) -> NodeMap {
        let mut m = NodeMap::default();
        for (i, c) in coords.iter().enumerate() {
            m.insert(
                (i + 1) as Tag,
                Node::new((i + 1) as Tag, vec![c[0], c[1], c[2]], 6),
            );
        }
        m
    }

    fn flat_square() -> [[f64; 3]; 4] {
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
    }

    #[test]
    fn unit_square_stiffness_matches_opensees_reference_symmetry_and_rigid_modes() {
        let coords = flat_square();
        let mut nodes = nodes_flat(&coords);
        let mut el = ShellMitc4::new(1, [1, 2, 3, 4], section(), 3, 6).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 3,
            ndf: 6,
        };
        let mut k = Matrix::zeros(24, 24);
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        // 对称
        for i in 0..24 {
            for j in 0..24 {
                assert!((k[i][j] - k[j][i]).abs() < 1e-8, "sym {i},{j}");
            }
        }
        // OpenSees 3.8 ShellMITC4 逐列刚度提取参考值（E=1000, nu=0.3, h=0.1）
        let ref_entries: [(usize, usize, f64); 8] = [
            (0, 0, 52.655_677_655_677_65),
            (0, 5, -3.205_128_205_128_205),
            (2, 2, 21.367_521_367_521_366),
            (2, 3, 5.341_880_341_880_341_6),
            (2, 4, -5.341_880_341_880_34),
            (5, 5, 4.273_504_273_504_273),
            (11, 11, 4.273_504_273_504_273),
            (17, 17, 4.273_504_273_504_273),
        ];
        for (i, j, want) in ref_entries {
            assert!(
                (k[i][j] - want).abs() / want.abs().max(1.0) < 1e-10,
                "K[{i}][{j}] = {} vs {want}",
                k[i][j]
            );
        }
        // 6 个刚体模态零能（平面 z=0）
        let rigid: [[f64; 24]; 6] = [
            // tx
            [
                1., 0., 0., 0., 0., 0., 1., 0., 0., 0., 0., 0., 1., 0., 0., 0., 0., 0., 1., 0., 0.,
                0., 0., 0.,
            ],
            // ty
            [
                0., 1., 0., 0., 0., 0., 0., 1., 0., 0., 0., 0., 0., 1., 0., 0., 0., 0., 0., 1., 0.,
                0., 0., 0.,
            ],
            // tz
            [
                0., 0., 1., 0., 0., 0., 0., 0., 1., 0., 0., 0., 0., 0., 1., 0., 0., 0., 0., 0., 1.,
                0., 0., 0.,
            ],
            // rx: uz = y, rx = 1（x,y 为局部/全局坐标）
            [
                0., 0., 0., 1., 0., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 1., 0., 0., 0., 0., 1.,
                1., 0., 0.,
            ],
            // ry: uz = -x, ry = 1
            [
                0., 0., 0., 0., 1., 0., 0., 0., -1., 0., 1., 0., 0., 0., -1., 0., 1., 0., 0., 0.,
                0., 0., 1., 0.,
            ],
            // rz: ux = -y, uy = x, rz = 1
            [
                0., 0., 0., 0., 0., 1., 0., 1., 0., 0., 0., 1., -1., 1., 0., 0., 0., 1., -1., 0.,
                0., 0., 0., 1.,
            ],
        ];
        for (mode_idx, mode) in rigid.iter().enumerate() {
            let f = k.mul_vec(&Vector::from_vec(mode.to_vec())).unwrap();
            assert!(f.norm() < 1e-8, "rigid mode {mode_idx} norm = {}", f.norm());
        }
        // 位移为零时应力/应变全零（24 元：4 GP × 6）
        el.update(&mut ctx).unwrap();
        assert_eq!(el.strain().unwrap(), vec![0.0; 24]);
        assert_eq!(el.stress().unwrap(), vec![0.0; 24]);
    }

    /// 畸变四边形：按 OpenSees 3.8 黑盒刚度标定的 `M` 变体（非 Gauss 点标准 `J⁻¹`）。
    /// 锁定 spec §3.3 披露的数值差（K22 +7.255%），防止未来误改成标准 `J⁻¹` 破坏 golden 对拍。
    #[test]
    fn distorted_quad_uses_opensees_compatible_variant_not_gauss_j_inv() {
        let coords = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [1.5, 1.0, 0.0],
            [0.2, 0.8, 0.0],
        ];
        let mut nodes = nodes_flat(&coords);
        let mut el = ShellMitc4::new(1, [1, 2, 3, 4], section(), 3, 6).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 3,
            ndf: 6,
        };
        let mut k = Matrix::zeros(24, 24);
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        for i in 0..24 {
            for j in 0..24 {
                assert!((k[i][j] - k[j][i]).abs() < 1e-8, "sym {i},{j}");
            }
        }
        // OpenSees 3.8 ShellMITC4 逐列提取（E=1000, ν=0.3, h=0.1）
        let k22_opensees = 28.269_991_942_203_756;
        assert!(
            (k[2][2] - k22_opensees).abs() / k22_opensees < 1e-10,
            "K22 = {} vs OpenSees {k22_opensees}",
            k[2][2]
        );
        // 同几何、Gauss 点标准 M = J⁻¹ 的 MITC4 参考 K22（由 reviewer/独立推导给出）：
        // 差 +7.255% —— 这是「OpenSees 兼容」而非「标准 MITC4」的量化事实（见 spec §3.3/§6）
        let k22_std_jinv = 26.357_661_873_240_506;
        let rel = (k[2][2] - k22_std_jinv) / k22_std_jinv;
        assert!(
            (rel - 0.0725).abs() < 1e-3,
            "documented relative difference vs standard J^-1 MITC4 = {rel}"
        );
    }

    #[test]
    fn membrane_patch_and_decoupling() {
        // 局部/全局一致的平面壳：u = a x + b y, v = c x + d y, w = 0, θz = 0.5(c−b)（钻转应变为 0）
        let coords = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [1.5, 1.0, 0.0],
            [0.2, 0.8, 0.0],
        ];
        let (a, b, c, d) = (0.001, 0.0004, -0.0003, 0.002);
        let theta_z = 0.5 * (c - b);
        let mut nodes = nodes_flat(&coords);
        for (i, co) in coords.iter().enumerate() {
            let n = nodes.get_mut(&((i + 1) as Tag)).unwrap();
            n.disp[0] = a * co[0] + b * co[1];
            n.disp[1] = c * co[0] + d * co[1];
            n.disp[2] = 0.0;
            n.disp[3] = 0.0;
            n.disp[4] = 0.0;
            n.disp[5] = theta_z;
        }
        let mut el = ShellMitc4::new(1, [1, 2, 3, 4], section(), 3, 6).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 3,
            ndf: 6,
        };
        el.update(&mut ctx).unwrap();
        let eps = [a, d, b + c];
        let cm = section().membrane_matrix();
        let sig = [
            cm[0][0] * eps[0] + cm[0][1] * eps[1],
            cm[1][0] * eps[0] + cm[1][1] * eps[1],
            cm[2][2] * eps[2],
        ];
        let st = el.stress().unwrap();
        let sr = el.strain().unwrap();
        assert_eq!(st.len(), 24);
        assert_eq!(sr.len(), 24);
        for gp in 0..4 {
            for j in 0..3 {
                assert!((sr[gp * 6 + j] - eps[j]).abs() < 1e-12, "eps {j}");
                assert!((st[gp * 6 + j] - sig[j]).abs() < 1e-8, "sig {j}");
                // 弯曲量（κ, M）为 0
                assert!((sr[gp * 6 + 3 + j]).abs() < 1e-12);
                assert!((st[gp * 6 + 3 + j]).abs() < 1e-8);
            }
        }
        // K d = f（切线 × 位移 = 抗力；膜 + 钻转无弯曲/剪切耦合）
        let mut k = Matrix::zeros(24, 24);
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        let dvec: Vec<f64> = coords
            .iter()
            .flat_map(|co| {
                [
                    a * co[0] + b * co[1],
                    c * co[0] + d * co[1],
                    0.0,
                    0.0,
                    0.0,
                    theta_z,
                ]
            })
            .collect();
        let ku = k.mul_vec(&Vector::from_vec(dvec)).unwrap();
        let mut f = Vector::zeros(24);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        for i in 0..24 {
            assert!((ku[i] - f[i]).abs() < 1e-8, "Ku[{i}] {} vs {}", ku[i], f[i]);
        }
        // 膜力与 w/θx/θy 解耦：检查 u 行与 w/θx/θy 列（节点 1,2,3,4）为 0
        for a_idx in 0..4 {
            for b_idx in 0..4 {
                for &dc in &[2usize, 3, 4] {
                    let v = k[a_idx * 6][b_idx * 6 + dc];
                    assert!(
                        v.abs() < 1e-9,
                        "membrane-bending coupling {a_idx},{b_idx},{dc} = {v}"
                    );
                }
            }
        }
    }

    #[test]
    fn body_and_surface_loads_equivalents_and_validation() {
        let coords = flat_square();
        let mut nodes = nodes_flat(&coords);
        let el = ShellMitc4::new(1, [1, 2, 3, 4], section(), 3, 6).unwrap();
        let ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 3,
            ndf: 6,
        };
        // bodyForce b=[1,2,3], h=0.1, A=1 → 每节点 h·A/4·b = 0.025·b（仅平动）
        let bf = el.body_force_load(&ctx, &[1.0, 2.0, 3.0]).unwrap();
        assert_eq!(bf.len(), 24);
        for a in 0..4 {
            for dd in 0..3 {
                assert!((bf[a * 6 + dd] - 0.025 * (dd + 1) as f64).abs() < 1e-12);
                assert_eq!(bf[a * 6 + 3 + dd], 0.0);
            }
        }
        // surfaceLoad 整面 t=[1,-0.5,2], A=1 → 每节点 A/4·t = 0.25·t（仅平动）
        let sf = el.surface_load(&ctx, 1, &[1.0, -0.5, 2.0]).unwrap();
        for a in 0..4 {
            assert!((sf[a * 6] - 0.25).abs() < 1e-12);
            assert!((sf[a * 6 + 1] + 0.125).abs() < 1e-12);
            assert!((sf[a * 6 + 2] - 0.5).abs() < 1e-12);
            assert_eq!(sf[a * 6 + 3], 0.0);
        }
        // 错误码
        assert!(matches!(
            el.surface_load(&ctx, 0, &[1.0, 0.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            el.surface_load(&ctx, 2, &[1.0, 0.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            el.surface_load(&ctx, 1, &[1.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            el.surface_load(&ctx, 1, &[1.0, f64::NAN, 0.0]),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            el.body_force_load(&ctx, &[1.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            el.body_force_load(&ctx, &[0.0, 0.0, f64::INFINITY]),
            Err(FeaError::NonFinite(_))
        ));
    }

    #[test]
    fn geometry_validation_constructor_and_section_contract() {
        // 自交（蝶形）→ 对角叉积为零 → badArgs
        let bow = [
            [0.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        assert!(matches!(
            check_shell_geometry(1, &bow),
            Err(FeaError::BadArgs(_))
        ));
        // 退化（共线）→ badArgs
        let deg = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
        ];
        assert!(matches!(
            check_shell_geometry(2, &deg),
            Err(FeaError::BadArgs(_))
        ));
        // 凹四边形：4 个 Gauss 点 detJ 可能为正但角点为负 → 必须拒绝
        let concave = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [1.5, 0.1, 0.0],
            [0.0, 1.0, 0.0],
        ];
        assert!(matches!(
            check_shell_geometry(3, &concave),
            Err(FeaError::BadArgs(_))
        ));
        // 正常畸变/竖直/翘曲几何通过
        let distorted = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [1.5, 1.0, 0.0],
            [0.2, 0.8, 0.0],
        ];
        assert!(check_shell_geometry(4, &distorted).is_ok());
        let vertical = [
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 2.0],
            [1.0, 0.0, 2.0],
            [1.0, 0.0, 0.0],
        ];
        assert!(check_shell_geometry(5, &vertical).is_ok());
        let warped = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.15],
            [1.5, 1.0, 0.1],
            [0.2, 0.8, -0.12],
        ];
        assert!(check_shell_geometry(6, &warped).is_ok());
        // 构造参数
        assert!(matches!(
            ShellMitc4::new(1, [1, 2, 3, 4], section(), 2, 6),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ShellMitc4::new(1, [1, 2, 3, 4], section(), 3, 3),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ShellMitc4::new(1, [1, 1, 3, 4], section(), 3, 6),
            Err(FeaError::BadArgs(_))
        ));
        // 非有限节点坐标 / 节点不足
        let mut m = NodeMap::default();
        for t in 1..=4 {
            m.insert(t, Node::new(t, vec![0.0, 0.0, 0.0], 6));
        }
        let mut el = ShellMitc4::new(1, [1, 2, 3, 4], section(), 3, 6).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut m,
            ndm: 3,
            ndf: 6,
        };
        assert!(matches!(el.update(&mut ctx), Err(FeaError::BadArgs(_))));
        let mut k = Matrix::zeros(24, 24);
        assert!(matches!(
            el.tangent_stiff(&mut ctx, &mut k),
            Err(FeaError::BadArgs(_))
        ));
    }

    #[test]
    fn commit_revert_and_clone_roundtrip() {
        let coords = flat_square();
        let mut nodes = nodes_flat(&coords);
        let mut el = ShellMitc4::new(1, [1, 2, 3, 4], section(), 3, 6).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 3,
            ndf: 6,
        };
        // 节点 2 的 ux 产生膜响应（N 非零）
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.001;
        el.update(&mut ctx).unwrap();
        let s1 = el.stress().unwrap();
        let r1 = {
            let mut f = Vector::zeros(24);
            el.resisting_force(&mut ctx, &mut f).unwrap();
            f.as_slice().to_vec()
        };
        assert!(s1.iter().any(|v| v.abs() > 1e-9));
        assert!(r1.iter().any(|v| v.abs() > 1e-9));
        el.commit_state().unwrap();
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.002;
        el.update(&mut ctx).unwrap();
        let s2 = el.stress().unwrap();
        assert!((s2[0] - 2.0 * s1[0]).abs() < 1e-9);
        el.revert_to_last_commit().unwrap();
        let sr = el.stress().unwrap();
        for i in 0..24 {
            assert!((sr[i] - s1[i]).abs() < 1e-12, "revert {i}");
        }
        let mut cloned = el.clone_box();
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.003;
        el.update(&mut ctx).unwrap();
        cloned.update(&mut ctx).unwrap();
        let sc = el.stress().unwrap();
        for i in 0..24 {
            assert!((sc[i] - s1[i] * 3.0).abs() < 1e-8, "clone {i}");
        }
        el.revert_to_start().unwrap();
        assert_eq!(el.stress().unwrap(), vec![0.0; 24]);
        assert_eq!(el.strain().unwrap(), vec![0.0; 24]);
        let mut f = Vector::zeros(24);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        assert!(f.as_slice().iter().all(|v| *v == 0.0));
    }
}
