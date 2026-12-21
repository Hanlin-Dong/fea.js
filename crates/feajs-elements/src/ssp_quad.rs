// SPDX-License-Identifier: MIT OR Apache-2.0
//! `SSPquad` — 4 节点单点积分稳定化平面连续体单元（2D，平面应力 / 平面应变；M4-02）。
//!
//! 单点积分（中心 `(0,0)`）+ 沙漏稳定化，按稳定化单点（SSP）格式实现
//!（McGann, Arduino & Mackenzie-Helnwein, *Acta Geotechnica* 7(4):297–311, 2012；与 OpenSees 3.8 黑盒刚度对拍一致）：
//! - 中心应变映射 `Mmem`（3×8，`[ε11, ε22, γ12]`）：`ε = Mmem u`；
//! - 稳定化 `K_stab = Mbenᵀ FCF Mben`，其中 `Mben`（2×8）由沙漏向量
//!   `γ_i = ¼(s_i − h_x ∂N_i/∂x − h_y ∂N_i/∂y)`（`s = [1,−1,1,−1]`，
//!   `h_x = x₁−x₂+x₃−x₄`、`h_y = y₁−y₂+y₃−y₄`）构成；
//! - `FCF` 由初始切线 `D` 的 `(0,0),(0,1),(1,0),(1,1)` 分量与二阶矩张量
//!   `I = (4/3)·t·J₀·(g₁⊗g₁ + g₂⊗g₂)`（`J₀` = 中心 Jacobian 行列式，
//!   `g₁,g₂` = 中心 Jacobian 两列单位化）得到（见 `stabilization_fcf`）；
//! - `K = K_stab + 4·J₀·t·Mmemᵀ D Mmem`，`f_int = K_stab d + 4·J₀·t·Mmemᵀ σ`。
//!
//! 等价节点荷载（`eleLoad`）：
//! - 体荷载：`f_i = t·(J₀ + J₁ ξ_i + J₂ η_i)·b`（与 OpenSees 3.8 黑盒体荷载对拍一致；
//!   矩形/平行四边形上等于 `t·A/4·b`，畸变四边形上为同一节点集中权）；
//! - 边荷载（第 k 条边 = 局部节点 k→k+1，循环 1..=4；全局面力乘厚度）：`f_a = f_b = t·(L/2)·t̄`。
//!
//! 几何校验与 `FourNodeQuad` 相同：4 个 Gauss 点 + 4 个角点 `detJ > 0`（凹/翻转/退化 → `badArgs`）。
//! 验证见 `docs/specs/M4-02-3d-solid-ssp.md`。

use feajs_core::{
    ElemCtx, Element, FeaError, Matrix, NDMaterial, StateValue, StressForm, Tag, Vector,
};

use crate::state_util::{check_type, read_fixed, read_vec_exact, state_tags, stress_form_str};

const N_NODES: usize = 4;
const N_COMP: usize = 3;

/// 中心自然坐标处的局部导数 `dNloc[i] = [∂N_i/∂ξ, ∂N_i/∂η]`（节点 1..4）。
const DN_LOC: [[f64; 2]; N_NODES] = [[-0.25, -0.25], [0.25, -0.25], [0.25, 0.25], [-0.25, 0.25]];

struct SspQuadGeom {
    j0: f64,
    j1: f64,
    j2: f64,
    /// 中心 Jacobian 分量：`Jmat = [[j00, j01], [j10, j11]]`（行 x,y；列 ξ,η）。
    j00: f64,
    j01: f64,
    j10: f64,
    j11: f64,
    /// 中心 `Jmat⁻¹`（行 ξ,η；列 x,y：`Jinv[row][col]`）。
    ji00: f64,
    ji01: f64,
    ji10: f64,
    ji11: f64,
    /// 中心全局导数 `∂N_i/∂x`、`∂N_i/∂y`。
    dndx: [f64; N_NODES],
    dndy: [f64; N_NODES],
    /// 沙漏稳定化向量 `γ_i`。
    gamma: [f64; N_NODES],
}

fn node_coords(
    ctx: &ElemCtx,
    tag: Tag,
    nodes: &[Tag; N_NODES],
) -> Result<[[f64; 2]; N_NODES], FeaError> {
    let mut coords = [[0.0f64; 2]; N_NODES];
    for (a, &nt) in nodes.iter().enumerate() {
        let node = ctx.nodes.get(&nt).ok_or(FeaError::NotFound {
            kind: "node",
            tag: nt,
        })?;
        if node.coords.len() < 2 {
            return Err(FeaError::bad_args(format!(
                "SSPquad {tag}: node {nt} has fewer than 2 coordinates"
            )));
        }
        coords[a] = [node.coords[0], node.coords[1]];
    }
    Ok(coords)
}

fn ssp_geometry(tag: Tag, coords: &[[f64; 2]; N_NODES]) -> Result<SspQuadGeom, FeaError> {
    // 与 FourNodeQuad 相同的几何校验：4 Gauss + 4 角点 detJ > 0（凹/翻转/退化拒绝）。
    crate::four_node_quad::check_quad_geometry(tag, coords)?;
    // 中心 Jacobian：Jmat[a][b] = Σ_i coord_i[a] · dNloc[i][b]（a = x,y；b = ξ,η）。
    let mut j00 = 0.0;
    let mut j01 = 0.0;
    let mut j10 = 0.0;
    let mut j11 = 0.0;
    for a in 0..N_NODES {
        j00 += coords[a][0] * DN_LOC[a][0];
        j01 += coords[a][0] * DN_LOC[a][1];
        j10 += coords[a][1] * DN_LOC[a][0];
        j11 += coords[a][1] * DN_LOC[a][1];
    }
    let det = j00 * j11 - j01 * j10;
    if !det.is_finite() || det <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "SSPquad {tag}: non-positive center Jacobian (clockwise/degenerate node order)"
        )));
    }
    let ji00 = j11 / det;
    let ji01 = -j01 / det;
    let ji10 = -j10 / det;
    let ji11 = j00 / det;
    let mut dndx = [0.0f64; N_NODES];
    let mut dndy = [0.0f64; N_NODES];
    for i in 0..N_NODES {
        dndx[i] = DN_LOC[i][0] * ji00 + DN_LOC[i][1] * ji10;
        dndy[i] = DN_LOC[i][0] * ji01 + DN_LOC[i][1] * ji11;
    }
    let hx = coords[0][0] - coords[1][0] + coords[2][0] - coords[3][0];
    let hy = coords[0][1] - coords[1][1] + coords[2][1] - coords[3][1];
    let sign = [1.0, -1.0, 1.0, -1.0];
    let mut gamma = [0.0f64; N_NODES];
    for i in 0..N_NODES {
        gamma[i] = 0.25 * (sign[i] - hx * dndx[i] - hy * dndy[i]);
    }
    // 节点 Jacobian 行列式展开系数（detJ(ξ,η) = J0 + J1 ξ + J2 η）。
    let xs = [coords[0][0], coords[1][0], coords[2][0], coords[3][0]];
    let ys = [coords[0][1], coords[1][1], coords[2][1], coords[3][1]];
    let j0 = ((xs[1] - xs[3]) * (ys[2] - ys[0]) + (xs[2] - xs[0]) * (ys[3] - ys[1])) / 8.0;
    let j1 = ((xs[1] - xs[0]) * (ys[2] - ys[3]) + (xs[2] - xs[3]) * (ys[0] - ys[1])) / 24.0;
    let j2 = ((xs[0] - xs[3]) * (ys[2] - ys[1]) + (xs[2] - xs[1]) * (ys[3] - ys[0])) / 24.0;
    if !j0.is_finite() || j0 <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "SSPquad {tag}: non-positive center Jacobian determinant"
        )));
    }
    Ok(SspQuadGeom {
        j0,
        j1,
        j2,
        j00,
        j01,
        j10,
        j11,
        ji00,
        ji01,
        ji10,
        ji11,
        dndx,
        dndy,
        gamma,
    })
}

/// 稳定化 `FCF`（2×2）：由初始切线 `d`（3×3，行主序）与几何得到（稳定化格式；与 OpenSees 3.8 黑盒刚度对拍一致）。
fn stabilization_fcf(
    geom: &SspQuadGeom,
    thickness: f64,
    d: &[f64],
) -> Result<[[f64; 2]; 2], FeaError> {
    if d.len() != N_COMP * N_COMP {
        return Err(FeaError::bad_args(
            "SSPquad: material tangent must be 3x3".to_string(),
        ));
    }
    // 单位化基向量 g1, g2（Jmat 的两列）。
    let n1 = (geom.j00 * geom.j00 + geom.j10 * geom.j10).sqrt();
    let n2 = (geom.j01 * geom.j01 + geom.j11 * geom.j11).sqrt();
    if !n1.is_finite() || !n2.is_finite() || n1 <= 0.0 || n2 <= 0.0 {
        return Err(FeaError::bad_args(
            "SSPquad: degenerate center Jacobian".to_string(),
        ));
    }
    let g1 = [geom.j00 / n1, geom.j10 / n1];
    let g2 = [geom.j01 / n2, geom.j11 / n2];
    let scale = (4.0 / 3.0) * thickness * geom.j0;
    let i00 = scale * (g1[0] * g1[0] + g2[0] * g2[0]);
    let i01 = scale * (g1[0] * g1[1] + g2[0] * g2[1]);
    let i11 = scale * (g1[1] * g1[1] + g2[1] * g2[1]);
    let hss =
        (i00 * geom.ji10 * geom.ji10 + i01 * geom.ji00 * geom.ji10 + i11 * geom.ji00 * geom.ji00)
            * 0.25;
    let htt =
        (i00 * geom.ji11 * geom.ji11 + i01 * geom.ji01 * geom.ji11 + i11 * geom.ji01 * geom.ji01)
            * 0.25;
    let hst = (i00 * geom.ji11 * geom.ji10
        + i01 * (geom.ji10 * geom.ji01 + geom.ji11 * geom.ji00)
        + i11 * geom.ji01 * geom.ji00)
        * 0.25;
    let (c00, c01, c10, c11) = (d[0], d[1], d[3], d[4]);
    let mut f = [[0.0f64; 2]; 2];
    f[0][0] = (c00 - (c01 + c10) + c11) * hss;
    f[0][1] = (c01 - (c00 + c11) + c10) * hst;
    f[1][0] = (c10 - (c00 + c11) + c01) * hst;
    f[1][1] = (c11 - (c01 + c10) + c00) * htt;
    Ok(f)
}

/// 4 节点单点积分稳定化平面连续体单元。
pub struct SspQuad {
    tag: Tag,
    nodes: [Tag; N_NODES],
    thickness: f64,
    form: StressForm,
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

impl SspQuad {
    /// 构造：`thickness > 0` 有限；`form` 为 `PlaneStress` / `PlaneStrain`；`ndm = 2, ndf ∈ 2..=6`；
    /// 节点 tag 互异；单积分点一份独立材料状态。
    pub fn new(
        tag: Tag,
        nodes: [Tag; N_NODES],
        thickness: f64,
        form: StressForm,
        material: Box<dyn NDMaterial>,
        ndm: usize,
        ndf: usize,
    ) -> Result<Self, FeaError> {
        if ndm != 2 || !(2..=6).contains(&ndf) {
            return Err(FeaError::bad_args(format!(
                "SSPquad {tag}: requires ndm=2 and ndf in 2..=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        if !thickness.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "SSPquad {tag}: thickness = {thickness}"
            )));
        }
        if thickness <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "SSPquad {tag}: thickness must be > 0, got {thickness}"
            )));
        }
        for a in 0..N_NODES {
            for b in (a + 1)..N_NODES {
                if nodes[a] == nodes[b] {
                    return Err(FeaError::bad_args(format!(
                        "SSPquad {tag}: nodes must be 4 distinct node tags (duplicate {})",
                        nodes[a]
                    )));
                }
            }
        }
        if matches!(form, StressForm::ThreeD) {
            return Err(FeaError::bad_args(format!(
                "SSPquad {tag}: type must be PlaneStress or PlaneStrain"
            )));
        }
        let mat = material.clone_for_form(form)?;
        if mat.dim() != N_COMP || mat.tangent().len() != N_COMP * N_COMP {
            return Err(FeaError::bad_args(format!(
                "SSPquad {tag}: material form must be 3-component plane stress/strain"
            )));
        }
        let ndof = N_NODES * ndf;
        Ok(Self {
            tag,
            nodes,
            thickness,
            form,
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

    /// 厚度。
    pub fn thickness(&self) -> f64 {
        self.thickness
    }

    /// 应力形式（`PlaneStress` / `PlaneStrain`）。
    pub fn form(&self) -> StressForm {
        self.form
    }

    /// 节点 tag。
    pub fn nodes(&self) -> [Tag; N_NODES] {
        self.nodes
    }

    fn ndof(&self) -> usize {
        N_NODES * self.ndf
    }

    fn build_b_center(&self, geom: &SspQuadGeom) -> Vec<f64> {
        let ndof = self.ndof();
        let mut b = vec![0.0f64; N_COMP * ndof];
        for a in 0..N_NODES {
            let p = a * self.ndf;
            let dx = geom.dndx[a];
            let dy = geom.dndy[a];
            b[p] = dx;
            b[ndof + p + 1] = dy;
            b[2 * ndof + p] = dy;
            b[2 * ndof + p + 1] = dx;
        }
        b
    }
}

impl Clone for SspQuad {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            nodes: self.nodes,
            thickness: self.thickness,
            form: self.form,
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

impl Element for SspQuad {
    fn type_name(&self) -> &'static str {
        "SSPquad"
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
        let geom = ssp_geometry(self.tag, &coords)?;
        let ndof = self.ndof();
        let mut ux = [0.0f64; N_NODES];
        let mut uy = [0.0f64; N_NODES];
        for (a, &nt) in self.nodes.iter().enumerate() {
            let node = ctx.nodes.get(&nt).ok_or(FeaError::NotFound {
                kind: "node",
                tag: nt,
            })?;
            if node.disp.len() < 2 {
                return Err(FeaError::bad_args(format!(
                    "SSPquad {}: node {nt} has fewer than 2 dofs",
                    self.tag
                )));
            }
            ux[a] = node.disp[0];
            uy[a] = node.disp[1];
        }
        // 中心的初始切线（ElasticIsotropic 下恒定；稳定化按初始切线）。
        let d = self.material.tangent().to_vec();
        let fcf = stabilization_fcf(&geom, self.thickness, &d)?;
        let mut e11 = 0.0;
        let mut e22 = 0.0;
        let mut g12 = 0.0;
        for a in 0..N_NODES {
            let dx = geom.dndx[a];
            let dy = geom.dndy[a];
            e11 += dx * ux[a];
            e22 += dy * uy[a];
            g12 += dy * ux[a] + dx * uy[a];
        }
        let strain = [e11, e22, g12];
        self.material.set_trial_strain(&strain)?;
        let sig = self.material.stress();
        if sig.len() != N_COMP {
            return Err(FeaError::bad_args(format!(
                "SSPquad {}: material stress must have 3 components",
                self.tag
            )));
        }
        let (s11, s22, t12) = (sig[0], sig[1], sig[2]);
        self.strain = strain;
        self.stress = [s11, s22, t12];
        // 稳定化项：K_stab d = Mbenᵀ FCF Mben d
        let mut v0 = 0.0;
        let mut v1 = 0.0;
        for a in 0..N_NODES {
            v0 += geom.gamma[a] * ux[a];
            v1 += geom.gamma[a] * uy[a];
        }
        let g0 = fcf[0][0] * v0 + fcf[0][1] * v1;
        let g1 = fcf[1][0] * v0 + fcf[1][1] * v1;
        let w = 4.0 * geom.j0 * self.thickness;
        let mut resisting = vec![0.0f64; ndof];
        for a in 0..N_NODES {
            let dx = geom.dndx[a];
            let dy = geom.dndy[a];
            let p = a * self.ndf;
            resisting[p] = w * (dx * s11 + dy * t12) + geom.gamma[a] * g0;
            resisting[p + 1] = w * (dy * s22 + dx * t12) + geom.gamma[a] * g1;
        }
        self.resisting = resisting;
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        let ndof = self.ndof();
        if out.rows() != ndof || out.cols() != ndof {
            return Err(FeaError::bad_args(format!(
                "SSPquad {}: tangent_stiff expects a {ndof}x{ndof} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let geom = ssp_geometry(self.tag, &coords)?;
        let b = self.build_b_center(&geom);
        let d = self.material.tangent();
        if d.len() != N_COMP * N_COMP {
            return Err(FeaError::bad_args(format!(
                "SSPquad {}: material tangent must be 3x3",
                self.tag
            )));
        }
        let w = 4.0 * geom.j0 * self.thickness;
        for i in 0..ndof {
            for j in 0..ndof {
                let mut acc = 0.0;
                for p in 0..N_COMP {
                    let bpi = b[p * ndof + i];
                    if bpi == 0.0 {
                        continue;
                    }
                    for q in 0..N_COMP {
                        acc += bpi * d[p * N_COMP + q] * b[q * ndof + j];
                    }
                }
                if acc != 0.0 {
                    out[i][j] += w * acc;
                }
            }
        }
        let fcf = stabilization_fcf(&geom, self.thickness, d)?;
        for a in 0..N_NODES {
            for c in 0..N_NODES {
                let ga = geom.gamma[a];
                let gc = geom.gamma[c];
                let pa = a * self.ndf;
                let pc = c * self.ndf;
                out[pa][pc] += ga * fcf[0][0] * gc;
                out[pa][pc + 1] += ga * fcf[0][1] * gc;
                out[pa + 1][pc] += ga * fcf[1][0] * gc;
                out[pa + 1][pc + 1] += ga * fcf[1][1] * gc;
            }
        }
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        let _ = ctx;
        let ndof = self.ndof();
        if out.len() != ndof {
            return Err(FeaError::bad_args(format!(
                "SSPquad {}: resisting_force expects a vector of len {ndof}, got {}",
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
                "SSPquad {}: bodyForce expects {} values, got {}",
                self.tag,
                self.ndm,
                values.len()
            )));
        }
        for (i, &v) in values.iter().enumerate() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "SSPquad {}: bodyForce value[{i}] = {v}",
                    self.tag
                )));
            }
        }
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let geom = ssp_geometry(self.tag, &coords)?;
        let xi = [-1.0, 1.0, 1.0, -1.0];
        let eta = [-1.0, -1.0, 1.0, 1.0];
        let ndof = self.ndof();
        let mut out = vec![0.0f64; ndof];
        for a in 0..N_NODES {
            let weight = self.thickness * (geom.j0 + geom.j1 * xi[a] + geom.j2 * eta[a]);
            for d in 0..self.ndm {
                out[a * self.ndf + d] += weight * values[d];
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
        if !(1..=N_NODES).contains(&edge) {
            return Err(FeaError::bad_args(format!(
                "SSPquad {}: surfaceLoad edge {edge} out of range (1..=4)",
                self.tag
            )));
        }
        if values.len() != self.ndm {
            return Err(FeaError::bad_args(format!(
                "SSPquad {}: surfaceLoad expects {} values, got {}",
                self.tag,
                self.ndm,
                values.len()
            )));
        }
        for (i, &v) in values.iter().enumerate() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "SSPquad {}: surfaceLoad value[{i}] = {v}",
                    self.tag
                )));
            }
        }
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let a = edge - 1;
        let b = edge % N_NODES;
        let dx = coords[b][0] - coords[a][0];
        let dy = coords[b][1] - coords[a][1];
        let len = (dx * dx + dy * dy).sqrt();
        if len <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "SSPquad {}: surfaceLoad edge {edge} has zero length",
                self.tag
            )));
        }
        let factor = self.thickness * len / 2.0;
        let ndof = self.ndof();
        let mut out = vec![0.0f64; ndof];
        for d in 0..self.ndm {
            let q = factor * values[d];
            out[a * self.ndf + d] += q;
            out[b * self.ndf + d] += q;
        }
        Ok(out)
    }

    fn clone_box(&self) -> Box<dyn Element> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("SSPquad")),
            ("tag", StateValue::int(self.tag as i64)),
            ("nodes", state_tags(&self.nodes)),
            ("thickness", StateValue::num(self.thickness)),
            ("form", StateValue::str(stress_form_str(self.form))),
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
            "SSPquad snapshot",
            &[
                "type",
                "tag",
                "nodes",
                "thickness",
                "form",
                "material",
                "state",
            ],
        )?;
        let mat = snapshot.req_obj("material")?;
        check_type(mat, self.material.type_name(), "SSPquad material")?;
        self.material.restore_state(mat)?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "SSPquad state",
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
        self.strain = read_fixed::<N_COMP>(st.req("strain")?, "SSPquad strain")?;
        self.stress = read_fixed::<N_COMP>(st.req("stress")?, "SSPquad stress")?;
        self.resisting = read_vec_exact(st.req("resisting")?, "SSPquad resisting", ndof)?;
        self.c_strain = read_fixed::<N_COMP>(st.req("cStrain")?, "SSPquad cStrain")?;
        self.c_stress = read_fixed::<N_COMP>(st.req("cStress")?, "SSPquad cStress")?;
        self.c_resisting = read_vec_exact(st.req("cResisting")?, "SSPquad cResisting", ndof)?;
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

    fn nodes_quad(coords: &[[f64; 2]; 4], ndf: usize) -> NodeMap {
        let mut m = NodeMap::default();
        for (i, c) in coords.iter().enumerate() {
            m.insert(
                (i + 1) as Tag,
                Node::new((i + 1) as Tag, vec![c[0], c[1]], ndf),
            );
        }
        m
    }

    #[test]
    fn rectangle_stiffness_matches_opensees_reference_and_patch() {
        // OpenSees 3.8 SSPquad 参考：2×1 矩形，PlaneStress，E=1000, nu=0.3, t=2
        // （`oracle/probes/probe_continuum_3d.py` 的刚度提取）。
        let coords = [[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]];
        let mut nodes = nodes_quad(&coords, 2);
        let mut q = SspQuad::new(
            1,
            [1, 2, 3, 4],
            2.0,
            StressForm::PlaneStress,
            mat(1000.0, 0.3),
            2,
            2,
        )
        .unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 2,
            ndf: 2,
        };
        let mut k = Matrix::zeros(8, 8);
        q.tangent_stiff(&mut ctx, &mut k).unwrap();
        for i in 0..8 {
            for j in 0..8 {
                assert!((k[i][j] - k[j][i]).abs() < 1e-8, "sym {i},{j}");
            }
        }
        // 参考矩阵（OpenSees 3.8 逐列刚度提取；本表按打印精度约 6 位小数，断言容差 2e-5 覆盖舍入；
        // 全精度对拍见 oracle/probes/probe_continuum_3d.py：相对差 ≤ 3.8e-16）
        let ref_k: [[f64; 8]; 8] = [
            [
                691.391941,
                357.142857,
                77.838828,
                -27.472527,
                -627.289377,
                -357.142857,
                -141.941392,
                27.472527,
            ],
            [
                357.142857,
                1323.260073,
                27.472527,
                874.542125,
                -357.142857,
                -1066.849817,
                -27.472527,
                -1130.952381,
            ],
            [
                77.838828,
                27.472527,
                691.391941,
                -357.142857,
                -141.941392,
                -27.472527,
                -627.289377,
                357.142857,
            ],
            [
                -27.472527,
                874.542125,
                -357.142857,
                1323.260073,
                27.472527,
                -1130.952381,
                357.142857,
                -1066.849817,
            ],
            [
                -627.289377,
                -357.142857,
                -141.941392,
                27.472527,
                691.391941,
                357.142857,
                77.838828,
                -27.472527,
            ],
            [
                -357.142857,
                -1066.849817,
                -27.472527,
                -1130.952381,
                357.142857,
                1323.260073,
                27.472527,
                874.542125,
            ],
            [
                -141.941392,
                -27.472527,
                -627.289377,
                357.142857,
                77.838828,
                27.472527,
                691.391941,
                -357.142857,
            ],
            [
                27.472527,
                -1130.952381,
                357.142857,
                -1066.849817,
                -27.472527,
                874.542125,
                -357.142857,
                1323.260073,
            ],
        ];
        for i in 0..8 {
            for j in 0..8 {
                assert!(
                    (k[i][j] - ref_k[i][j]).abs() < 2e-5,
                    "K[{i}][{j}] = {} vs ref {}",
                    k[i][j],
                    ref_k[i][j]
                );
            }
        }
        // 线性位移场：u = (0.001 x + 0.002 y, -0.0005 x + 0.003 y)
        let (a, b, c, d) = (0.001, 0.002, -0.0005, 0.003);
        for (i, co) in coords.iter().enumerate() {
            let n = ctx.nodes.get_mut(&((i + 1) as Tag)).unwrap();
            n.disp[0] = a * co[0] + b * co[1];
            n.disp[1] = c * co[0] + d * co[1];
        }
        q.update(&mut ctx).unwrap();
        q.tangent_stiff(&mut ctx, &mut k).unwrap();
        let mut f = Vector::zeros(8);
        q.resisting_force(&mut ctx, &mut f).unwrap();
        let mut dvec = vec![0.0; 8];
        for (i, co) in coords.iter().enumerate() {
            dvec[2 * i] = a * co[0] + b * co[1];
            dvec[2 * i + 1] = c * co[0] + d * co[1];
        }
        let ku = k.mul_vec(&Vector::from_vec(dvec)).unwrap();
        for i in 0..8 {
            assert!(
                (ku[i] - f[i]).abs() < 1e-9,
                "Ku[{i}] = {} vs {}",
                ku[i],
                f[i]
            );
        }
        let e = 1000.0;
        let nu = 0.3;
        let c0 = e / (1.0 - nu * nu);
        let g = e / (2.0 * (1.0 + nu));
        let eps = [a, d, b + c];
        let sig = [
            c0 * (eps[0] + nu * eps[1]),
            c0 * (nu * eps[0] + eps[1]),
            g * eps[2],
        ];
        let st = q.stress().unwrap();
        let sr = q.strain().unwrap();
        assert_eq!(st.len(), 3);
        assert_eq!(sr.len(), 3);
        for j in 0..3 {
            assert!((sr[j] - eps[j]).abs() < 1e-12);
            assert!((st[j] - sig[j]).abs() < 1e-9);
        }
        // 体荷载：矩形 2×1，t=2，b=(1,2) → 每节点 t*A/4*b = 1*b = (1,2)
        let body = q.body_force_load(&ctx, &[1.0, 2.0]).unwrap();
        for a_idx in 0..4 {
            assert!((body[2 * a_idx] - 1.0).abs() < 1e-12);
            assert!((body[2 * a_idx + 1] - 2.0).abs() < 1e-12);
        }
        // 边荷载：edge 2（2→3，长度 1，x=2），t=2，t̄=[0.2,-0.4] → 两端各 t*L/2*t̄ = 1*t̄
        let edge = q.surface_load(&ctx, 2, &[0.2, -0.4]).unwrap();
        for a_idx in 0..4 {
            let on = a_idx == 1 || a_idx == 2;
            assert!((edge[2 * a_idx] - if on { 0.2 } else { 0.0 }).abs() < 1e-12);
            assert!((edge[2 * a_idx + 1] - if on { -0.4 } else { 0.0 }).abs() < 1e-12);
        }
        assert!(matches!(
            q.surface_load(&ctx, 0, &[1.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            q.surface_load(&ctx, 5, &[1.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            q.body_force_load(&ctx, &[1.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            q.body_force_load(&ctx, &[f64::NAN, 0.0]),
            Err(FeaError::NonFinite(_))
        ));
    }

    #[test]
    fn validation_geometry_and_roundtrip() {
        let coords = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        // 构造参数校验
        assert!(matches!(
            SspQuad::new(
                1,
                [1, 1, 3, 4],
                1.0,
                StressForm::PlaneStress,
                mat(1000.0, 0.3),
                2,
                2
            ),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            SspQuad::new(
                1,
                [1, 2, 3, 4],
                0.0,
                StressForm::PlaneStress,
                mat(1000.0, 0.3),
                2,
                2
            ),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            SspQuad::new(
                1,
                [1, 2, 3, 4],
                f64::NAN,
                StressForm::PlaneStress,
                mat(1000.0, 0.3),
                2,
                2
            ),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            SspQuad::new(
                1,
                [1, 2, 3, 4],
                1.0,
                StressForm::ThreeD,
                mat(1000.0, 0.3),
                2,
                2
            ),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            SspQuad::new(
                1,
                [1, 2, 3, 4],
                1.0,
                StressForm::PlaneStress,
                mat(1000.0, 0.3),
                3,
                3
            ),
            Err(FeaError::BadArgs(_))
        ));
        // 顺时针 → update/tangent 拒绝
        {
            let mut nodes = nodes_quad(&coords, 2);
            let mut q = SspQuad::new(
                1,
                [1, 2, 3, 4],
                1.0,
                StressForm::PlaneStress,
                mat(1000.0, 0.3),
                2,
                2,
            )
            .unwrap();
            let mut ctx = ElemCtx {
                nodes: &mut nodes,
                ndm: 2,
                ndf: 2,
            };
            ctx.nodes.get_mut(&3).unwrap().coords = vec![1.0, -1.0];
            assert!(matches!(q.update(&mut ctx), Err(FeaError::BadArgs(_))));
            let mut k = Matrix::zeros(8, 8);
            assert!(matches!(
                q.tangent_stiff(&mut ctx, &mut k),
                Err(FeaError::BadArgs(_))
            ));
        }
        // clone / commit / revert
        let mut nodes = nodes_quad(&coords, 2);
        let mut q = SspQuad::new(
            1,
            [1, 2, 3, 4],
            1.0,
            StressForm::PlaneStrain,
            mat(1000.0, 0.3),
            2,
            2,
        )
        .unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 2,
            ndf: 2,
        };
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.001;
        q.update(&mut ctx).unwrap();
        let s1 = q.stress().unwrap()[0];
        q.commit_state().unwrap();
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.002;
        q.update(&mut ctx).unwrap();
        assert!((q.stress().unwrap()[0] - 2.0 * s1).abs() < 1e-9);
        q.revert_to_last_commit().unwrap();
        assert!((q.stress().unwrap()[0] - s1).abs() < 1e-12);
        let mut c = q.clone_box();
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.003;
        q.update(&mut ctx).unwrap();
        c.update(&mut ctx).unwrap();
        assert!((q.stress().unwrap()[0] - 3.0 * s1).abs() < 1e-9);
        assert!((c.stress().unwrap()[0] - 3.0 * s1).abs() < 1e-9);
        q.revert_to_start().unwrap();
        assert_eq!(q.stress().unwrap(), vec![0.0; 3]);
        assert_eq!(q.strain().unwrap(), vec![0.0; 3]);
    }
}
