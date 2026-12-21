// SPDX-License-Identifier: MIT OR Apache-2.0
//! `FourNodeQuad` — 4 节点等参平面连续体单元（2D，平面应力 / 平面应变；M4-01）。
//!
//! 形状函数（自然坐标 `ξ,η ∈ [-1,1]`，节点 CCW 1-2-3-4）：
//! `N₁ = ¼(1−ξ)(1−η)`、`N₂ = ¼(1+ξ)(1−η)`、`N₃ = ¼(1+ξ)(1+η)`、`N₄ = ¼(1−ξ)(1+η)`；
//! 2×2 Gauss 积分（GP 顺序与 OpenSees `quad` 一致：`(−,−), (+,−), (+,+), (−,+)`）。
//! 应变 `[ε11, ε22, γ12]`（工程剪应变）；`B` 由 `dN/dx = J⁻¹ [dN/dξ; dN/dη]` 组装；
//! `K = t Σ w detJ Bᵀ D B`、`f_int = t Σ w detJ Bᵀ σ`（`w = 1`）。
//!
//! 等价节点荷载（`eleLoad`，M4-01）：
//! - 体荷载（单位体积力 `b`）：`f_i = t Σ w detJ N_i b`
//! - 边荷载（第 k 条边 = 局部节点 k→k+1，循环；全局面力 `t̄`）：`f_a = t·(L/2)·t̄`（边两端节点）
//!
//! 公式出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*,
//! 4th ed. (2002) §5/§6；Bathe, *Finite Element Procedures* (1996) §5.3。
//! 验证见 `docs/specs/M4-01-ndmaterial-2d-continuum.md`。

use feajs_core::{
    ElemCtx, Element, FeaError, Matrix, NDMaterial, StateValue, StressForm, Tag, Vector,
};

use crate::state_util::{check_len, check_type, read_vec_exact, state_tags, stress_form_str};

const N_NODES: usize = 4;
const N_GP: usize = 4;

struct QuadGeometry {
    det_j: [f64; N_GP],
    /// `dndx[gp][node]`
    dndx: [[f64; N_NODES]; N_GP],
    /// `dndy[gp][node]`
    dndy: [[f64; N_NODES]; N_GP],
}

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

fn gauss_points() -> [(f64, f64); N_GP] {
    let g = 1.0 / 3.0_f64.sqrt();
    [(-g, -g), (g, -g), (g, g), (-g, g)]
}

fn quad_geometry(tag: Tag, coords: &[[f64; 2]; N_NODES]) -> Result<QuadGeometry, FeaError> {
    let mut geom = QuadGeometry {
        det_j: [0.0; N_GP],
        dndx: [[0.0; N_NODES]; N_GP],
        dndy: [[0.0; N_NODES]; N_GP],
    };
    for (gp, (xi, eta)) in gauss_points().into_iter().enumerate() {
        let (_n, dxi, deta) = shape(xi, eta);
        let mut j00 = 0.0;
        let mut j01 = 0.0;
        let mut j10 = 0.0;
        let mut j11 = 0.0;
        for a in 0..N_NODES {
            j00 += dxi[a] * coords[a][0];
            j01 += dxi[a] * coords[a][1];
            j10 += deta[a] * coords[a][0];
            j11 += deta[a] * coords[a][1];
        }
        let det_j = j00 * j11 - j01 * j10;
        if !det_j.is_finite() || det_j <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "FourNodeQuad {tag}: non-positive Jacobian at GP {gp} (clockwise/degenerate node order)"
            )));
        }
        geom.det_j[gp] = det_j;
        for a in 0..N_NODES {
            geom.dndx[gp][a] = (j11 * dxi[a] - j01 * deta[a]) / det_j;
            geom.dndy[gp][a] = (-j10 * dxi[a] + j00 * deta[a]) / det_j;
        }
    }
    // 双线性映射的 detJ 在参数域上为双线性函数，极值在角点：再查 4 个角点
    // （否则凹四边形可能 4 个 Gauss 点 detJ>0 而角点 detJ<0 被误接受——M4-01 审查 major）。
    for (k, (xi, eta)) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .into_iter()
        .enumerate()
    {
        let (_n, dxi, deta) = shape(xi, eta);
        let mut j00 = 0.0;
        let mut j01 = 0.0;
        let mut j10 = 0.0;
        let mut j11 = 0.0;
        for a in 0..N_NODES {
            j00 += dxi[a] * coords[a][0];
            j01 += dxi[a] * coords[a][1];
            j10 += deta[a] * coords[a][0];
            j11 += deta[a] * coords[a][1];
        }
        let det_c = j00 * j11 - j01 * j10;
        if !det_c.is_finite() || det_c <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "FourNodeQuad {tag}: non-positive Jacobian at corner {} (concave/degenerate node order)",
                k + 1
            )));
        }
    }
    Ok(geom)
}

/// 校验四点几何（`detJ > 0` 于全部 4 个 Gauss 点 **与 4 个角点**；CCW、非退化、非凹）。`Session::add_four_node_quad` 用。
pub fn check_quad_geometry(tag: Tag, coords: &[[f64; 2]; N_NODES]) -> Result<(), FeaError> {
    quad_geometry(tag, coords).map(|_| ())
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
                "FourNodeQuad {tag}: node {nt} has fewer than 2 coordinates"
            )));
        }
        coords[a] = [node.coords[0], node.coords[1]];
    }
    Ok(coords)
}

/// 4 节点等参平面连续体单元。
pub struct FourNodeQuad {
    tag: Tag,
    nodes: [Tag; N_NODES],
    thickness: f64,
    form: StressForm,
    ndm: usize,
    ndf: usize,
    /// 每个 Gauss 点一份独立材料状态。
    materials: Vec<Box<dyn NDMaterial>>,
    /// 各 GP 应变展平（`N_GP · 3`：`[ε11, ε22, γ12]`）。
    strain: Vec<f64>,
    /// 各 GP 应力展平（`N_GP · 3`：`[σ11, σ22, τ12]`）。
    stress: Vec<f64>,
    /// 最近一次 `update()` 的单元抗力向量（全局节点力，`num_dof`）。
    resisting: Vec<f64>,
    // 最近一次 commit 的快照（revert_to_last_commit 恢复查询状态）
    c_strain: Vec<f64>,
    c_stress: Vec<f64>,
    c_resisting: Vec<f64>,
}

impl FourNodeQuad {
    /// 构造：`thickness > 0` 有限；`form` 为 `PlaneStress` / `PlaneStrain`；`ndm = 2, ndf ≥ 2`；
    /// 节点 tag 互异；材料按形式克隆（4 个 GP 各一份独立状态）。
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
                "FourNodeQuad {tag}: requires ndm=2 and ndf in 2..=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        if !thickness.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "FourNodeQuad {tag}: thickness = {thickness}"
            )));
        }
        if thickness <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "FourNodeQuad {tag}: thickness must be > 0, got {thickness}"
            )));
        }
        for a in 0..N_NODES {
            for b in (a + 1)..N_NODES {
                if nodes[a] == nodes[b] {
                    return Err(FeaError::bad_args(format!(
                        "FourNodeQuad {tag}: nodes must be 4 distinct node tags (duplicate {})",
                        nodes[a]
                    )));
                }
            }
        }
        if matches!(form, StressForm::ThreeD) {
            return Err(FeaError::bad_args(format!(
                "FourNodeQuad {tag}: type must be PlaneStress or PlaneStrain"
            )));
        }
        let proto = material.clone_for_form(form)?;
        if proto.dim() != 3 || proto.tangent().len() != 9 {
            return Err(FeaError::bad_args(format!(
                "FourNodeQuad {tag}: material form must be 3-component plane stress/strain"
            )));
        }
        let materials: Vec<Box<dyn NDMaterial>> = (0..N_GP).map(|_| proto.clone_box()).collect();
        let ndof = N_NODES * ndf;
        Ok(Self {
            tag,
            nodes,
            thickness,
            form,
            ndm,
            ndf,
            materials,
            strain: vec![0.0; N_GP * 3],
            stress: vec![0.0; N_GP * 3],
            resisting: vec![0.0; ndof],
            c_strain: vec![0.0; N_GP * 3],
            c_stress: vec![0.0; N_GP * 3],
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

    /// 节点 tag（顺时针/逆时针局部顺序）。
    pub fn nodes(&self) -> [Tag; N_NODES] {
        self.nodes
    }

    fn ndof(&self) -> usize {
        N_NODES * self.ndf
    }

    fn build_b(&self, geom: &QuadGeometry, gp: usize) -> Vec<f64> {
        let ndof = self.ndof();
        let mut b = vec![0.0f64; 3 * ndof];
        for a in 0..N_NODES {
            let p = a * self.ndf;
            let dx = geom.dndx[gp][a];
            let dy = geom.dndy[gp][a];
            if self.ndm >= 1 {
                b[p] = dx; // ε11
                b[2 * ndof + p] = dy; // γ12
            }
            if self.ndm >= 2 {
                b[ndof + p + 1] = dy; // ε22
                b[2 * ndof + p + 1] = dx; // γ12
            }
        }
        b
    }
}

impl Clone for FourNodeQuad {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            nodes: self.nodes,
            thickness: self.thickness,
            form: self.form,
            ndm: self.ndm,
            ndf: self.ndf,
            materials: self.materials.iter().map(|m| m.clone_box()).collect(),
            strain: self.strain.clone(),
            stress: self.stress.clone(),
            resisting: self.resisting.clone(),
            c_strain: self.c_strain.clone(),
            c_stress: self.c_stress.clone(),
            c_resisting: self.c_resisting.clone(),
        }
    }
}

impl Element for FourNodeQuad {
    fn type_name(&self) -> &'static str {
        "FourNodeQuad"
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
        let geom = quad_geometry(self.tag, &coords)?;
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
                    "FourNodeQuad {}: node {nt} has fewer than 2 dofs",
                    self.tag
                )));
            }
            ux[a] = node.disp[0];
            uy[a] = node.disp[1];
        }
        let mut resisting = vec![0.0f64; ndof];
        let t = self.thickness;
        for gp in 0..N_GP {
            let mut e11 = 0.0;
            let mut e22 = 0.0;
            let mut g12 = 0.0;
            for a in 0..N_NODES {
                let dx = geom.dndx[gp][a];
                let dy = geom.dndy[gp][a];
                e11 += dx * ux[a];
                e22 += dy * uy[a];
                g12 += dy * ux[a] + dx * uy[a];
            }
            let strain = [e11, e22, g12];
            let mat = &mut self.materials[gp];
            mat.set_trial_strain(&strain)?;
            let sig = mat.stress();
            if sig.len() != 3 {
                return Err(FeaError::bad_args(format!(
                    "FourNodeQuad {}: material stress must have 3 components",
                    self.tag
                )));
            }
            let (s11, s22, t12) = (sig[0], sig[1], sig[2]);
            self.strain[3 * gp..3 * gp + 3].copy_from_slice(&strain);
            self.stress[3 * gp] = s11;
            self.stress[3 * gp + 1] = s22;
            self.stress[3 * gp + 2] = t12;
            let w = t * geom.det_j[gp];
            for a in 0..N_NODES {
                let dx = geom.dndx[gp][a];
                let dy = geom.dndy[gp][a];
                if self.ndm >= 1 {
                    resisting[a * self.ndf] += w * (dx * s11 + dy * t12);
                }
                if self.ndm >= 2 {
                    resisting[a * self.ndf + 1] += w * (dy * s22 + dx * t12);
                }
            }
        }
        self.resisting = resisting;
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        let ndof = self.ndof();
        if out.rows() != ndof || out.cols() != ndof {
            return Err(FeaError::bad_args(format!(
                "FourNodeQuad {}: tangent_stiff expects a {ndof}x{ndof} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let geom = quad_geometry(self.tag, &coords)?;
        let t = self.thickness;
        for gp in 0..N_GP {
            let b = self.build_b(&geom, gp);
            let d = self.materials[gp].tangent();
            if d.len() != 9 {
                return Err(FeaError::bad_args(format!(
                    "FourNodeQuad {}: material tangent must be 3x3",
                    self.tag
                )));
            }
            let w = t * geom.det_j[gp];
            // out[i][j] += w * Σ_{p,q} B[p,i] D[p,q] B[q,j]
            for i in 0..ndof {
                for j in 0..ndof {
                    let mut acc = 0.0;
                    for p in 0..3 {
                        let bpi = b[p * ndof + i];
                        if bpi == 0.0 {
                            continue;
                        }
                        for q in 0..3 {
                            acc += bpi * d[p * 3 + q] * b[q * ndof + j];
                        }
                    }
                    if acc != 0.0 {
                        out[i][j] += w * acc;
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
                "FourNodeQuad {}: resisting_force expects a vector of len {ndof}, got {}",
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
        for m in self.materials.iter_mut() {
            m.commit_state()?;
        }
        self.c_strain.copy_from_slice(&self.strain);
        self.c_stress.copy_from_slice(&self.stress);
        self.c_resisting.copy_from_slice(&self.resisting);
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        for m in self.materials.iter_mut() {
            m.revert_to_last_commit()?;
        }
        self.strain.copy_from_slice(&self.c_strain);
        self.stress.copy_from_slice(&self.c_stress);
        self.resisting.copy_from_slice(&self.c_resisting);
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        for m in self.materials.iter_mut() {
            m.revert_to_start()?;
        }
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
                "FourNodeQuad {}: bodyForce expects {} values, got {}",
                self.tag,
                self.ndm,
                values.len()
            )));
        }
        for (i, &v) in values.iter().enumerate() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "FourNodeQuad {}: bodyForce value[{i}] = {v}",
                    self.tag
                )));
            }
        }
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let geom = quad_geometry(self.tag, &coords)?;
        let ndof = self.ndof();
        let mut out = vec![0.0f64; ndof];
        for (gp, (xi, eta)) in gauss_points().into_iter().enumerate() {
            let (n, _, _) = shape(xi, eta);
            let w = self.thickness * geom.det_j[gp];
            for a in 0..N_NODES {
                let factor = w * n[a];
                for d in 0..self.ndm {
                    out[a * self.ndf + d] += factor * values[d];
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
        if !(1..=N_NODES).contains(&edge) {
            return Err(FeaError::bad_args(format!(
                "FourNodeQuad {}: surfaceLoad edge {edge} out of range (1..=4)",
                self.tag
            )));
        }
        if values.len() != self.ndm {
            return Err(FeaError::bad_args(format!(
                "FourNodeQuad {}: surfaceLoad expects {} values, got {}",
                self.tag,
                self.ndm,
                values.len()
            )));
        }
        for (i, &v) in values.iter().enumerate() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "FourNodeQuad {}: surfaceLoad value[{i}] = {v}",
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
                "FourNodeQuad {}: surfaceLoad edge {edge} has zero length",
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
        let mats = self
            .materials
            .iter()
            .map(|m| m.snapshot())
            .collect::<Result<Vec<_>, _>>()?;
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("FourNodeQuad")),
            ("tag", StateValue::int(self.tag as i64)),
            ("nodes", state_tags(&self.nodes)),
            ("thickness", StateValue::num(self.thickness)),
            ("form", StateValue::str(stress_form_str(self.form))),
            ("materials", StateValue::arr(mats)),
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
            "FourNodeQuad snapshot",
            &[
                "type",
                "tag",
                "nodes",
                "thickness",
                "form",
                "materials",
                "state",
            ],
        )?;
        let mats = snapshot.req_arr("materials")?;
        if mats.len() != self.materials.len() {
            return Err(FeaError::bad_args(format!(
                "FourNodeQuad snapshot: material count {} does not match element ({})",
                mats.len(),
                self.materials.len()
            )));
        }
        for (i, (m, snap)) in self.materials.iter_mut().zip(mats.iter()).enumerate() {
            check_type(snap, m.type_name(), &format!("FourNodeQuad material {i}"))?;
            m.restore_state(snap)?;
        }
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "FourNodeQuad state",
            &[
                "strain",
                "stress",
                "resisting",
                "cStrain",
                "cStress",
                "cResisting",
            ],
        )?;
        let n_gp_state = N_GP * 3;
        let ndof = N_NODES * self.ndf;
        self.strain = read_vec_exact(st.req("strain")?, "FourNodeQuad strain", n_gp_state)?;
        self.stress = read_vec_exact(st.req("stress")?, "FourNodeQuad stress", n_gp_state)?;
        self.resisting = read_vec_exact(st.req("resisting")?, "FourNodeQuad resisting", ndof)?;
        self.c_strain = read_vec_exact(st.req("cStrain")?, "FourNodeQuad cStrain", n_gp_state)?;
        self.c_stress = read_vec_exact(st.req("cStress")?, "FourNodeQuad cStress", n_gp_state)?;
        self.c_resisting = read_vec_exact(st.req("cResisting")?, "FourNodeQuad cResisting", ndof)?;
        check_len("FourNodeQuad resisting", self.resisting.len(), ndof)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::needless_range_loop)]
    use super::*;
    use feajs_core::{Node, NodeMap};
    use feajs_materials::ElasticIsotropic;

    fn mat() -> Box<dyn NDMaterial> {
        Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap())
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
    fn rectangle_stiffness_symmetry_rigid_modes_and_stress() {
        let coords = [[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]];
        let mut nodes = nodes_quad(&coords, 2);
        let mut q =
            FourNodeQuad::new(1, [1, 2, 3, 4], 1.5, StressForm::PlaneStress, mat(), 2, 2).unwrap();
        {
            let mut ctx = ElemCtx {
                nodes: &mut nodes,
                ndm: 2,
                ndf: 2,
            };
            let mut k = Matrix::zeros(8, 8);
            q.tangent_stiff(&mut ctx, &mut k).unwrap();
            // 对称
            for i in 0..8 {
                for j in 0..8 {
                    assert!((k[i][j] - k[j][i]).abs() < 1e-10, "sym {i},{j}");
                }
            }
            // 刚体平动 / 转动零能
            for v in [
                vec![1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0],
                vec![0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0],
                // 转动 u = (-y, x)
                vec![0.0, 0.0, 0.0, 2.0, -1.0, 2.0, -1.0, 0.0],
            ] {
                let f = k.mul_vec(&Vector::from_vec(v)).unwrap();
                let norm = f.norm();
                assert!(norm < 1e-9, "rigid mode norm = {norm}");
            }
            // 常应变：u = (0.001 x + 0.002 y, -0.0005 x + 0.003 y)（矩形 → 精确）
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
            // K u = f_int
            let dvec = Vector::from_vec(vec![
                a * coords[0][0] + b * coords[0][1],
                c * coords[0][0] + d * coords[0][1],
                a * coords[1][0] + b * coords[1][1],
                c * coords[1][0] + d * coords[1][1],
                a * coords[2][0] + b * coords[2][1],
                c * coords[2][0] + d * coords[2][1],
                a * coords[3][0] + b * coords[3][1],
                c * coords[3][0] + d * coords[3][1],
            ]);
            let ku = k.mul_vec(&dvec).unwrap();
            for i in 0..8 {
                assert!(
                    (ku[i] - f[i]).abs() < 1e-9,
                    "Ku[{i}] = {} vs {}",
                    ku[i],
                    f[i]
                );
            }
            // 应力 / 应变精确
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
            assert_eq!(st.len(), 12);
            assert_eq!(sr.len(), 12);
            for gp in 0..4 {
                for j in 0..3 {
                    assert!((sr[3 * gp + j] - eps[j]).abs() < 1e-12);
                    assert!((st[3 * gp + j] - sig[j]).abs() < 1e-10);
                }
            }
            // 重力（体荷载）等价：矩形 2×1，b=[1,-0.5]，t=1.5 → 每节点 (t·A/4)·b
            let body = q.body_force_load(&ctx, &[1.0, -0.5]).unwrap();
            let share = 1.5 * 2.0 * 1.0 / 4.0;
            for a in 0..4 {
                assert!((body[2 * a] - share * 1.0).abs() < 1e-12);
                assert!((body[2 * a + 1] - share * -0.5).abs() < 1e-12);
            }
            // 边荷载：edge 2 = 节点 2→3（长度 1，平面 x=2，y∈[0,1]），t̄=[0.2,-0.4]
            let edge = q.surface_load(&ctx, 2, &[0.2, -0.4]).unwrap();
            let ef = 1.5 * 1.0 / 2.0;
            for a in 0..4 {
                let expect_x = if a == 1 || a == 2 { ef * 0.2 } else { 0.0 };
                let expect_y = if a == 1 || a == 2 { ef * -0.4 } else { 0.0 };
                assert!((edge[2 * a] - expect_x).abs() < 1e-12);
                assert!((edge[2 * a + 1] - expect_y).abs() < 1e-12);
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
    }

    #[test]
    fn patch_test_linear_field_1e12_and_center_equilibrium() {
        // 2×2 单元（9 节点）中心节点偏斜成不规则网格；施加线性位移场：
        // ux = 0.01 x + 0.002 y, uy = -0.003 x + 0.004 y（平面应变，E=2000, nu=0.25）
        let xs = [0.0, 1.0, 2.0];
        let ys = [0.0, 1.0, 2.0];
        let mut coords: Vec<(f64, f64)> = Vec::new();
        for j in 0..3 {
            for i in 0..3 {
                let (x, y) = (xs[i], ys[j]);
                // 中心节点 (1,1) 偏斜
                if i == 1 && j == 1 {
                    coords.push((0.9, 1.1));
                } else {
                    coords.push((x, y));
                }
            }
        }
        // 节点编号：1..9 按行；单元：节点 (i,j)=1+j*3+i
        let cells = [[1, 2, 5, 4], [2, 3, 6, 5], [4, 5, 8, 7], [5, 6, 9, 8]];
        let mut nodes = NodeMap::default();
        for (k, (x, y)) in coords.iter().enumerate() {
            let tag = (k + 1) as Tag;
            let mut n = Node::new(tag, vec![*x, *y], 2);
            n.disp[0] = 0.01 * x + 0.002 * y;
            n.disp[1] = -0.003 * x + 0.004 * y;
            nodes.insert(tag, n);
        }
        let e = 2000.0;
        let nu = 0.25;
        let mut quads = Vec::new();
        for (idx, cell) in cells.iter().enumerate() {
            let q = FourNodeQuad::new(
                (idx + 1) as Tag,
                *cell,
                1.0,
                StressForm::PlaneStrain,
                Box::new(ElasticIsotropic::new(e, nu).unwrap()),
                2,
                2,
            )
            .unwrap();
            quads.push(q);
        }
        let cc = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let g = e / (2.0 * (1.0 + nu));
        let eps = [0.01, 0.004, 0.002 - 0.003]; // εxx, εyy, γxy = ∂ux/∂y + ∂uy/∂x
        let sig = [
            cc * ((1.0 - nu) * eps[0] + nu * eps[1]),
            cc * (nu * eps[0] + (1.0 - nu) * eps[1]),
            g * eps[2],
        ];
        let mut center_force = [0.0f64; 2];
        {
            let mut ctx = ElemCtx {
                nodes: &mut nodes,
                ndm: 2,
                ndf: 2,
            };
            for q in quads.iter_mut() {
                q.update(&mut ctx).unwrap();
                let st = q.stress().unwrap();
                let sr = q.strain().unwrap();
                for gp in 0..4 {
                    for j in 0..3 {
                        assert!((sr[3 * gp + j] - eps[j]).abs() < 1e-12, "strain {j}");
                        assert!((st[3 * gp + j] - sig[j]).abs() < 1e-10, "stress {j}");
                    }
                }
                let mut f = Vector::zeros(8);
                q.resisting_force(&mut ctx, &mut f).unwrap();
                // 节点 5（中心）在单元局部节点中的位置
                if let Some(pos) = q.nodes().iter().position(|&t| t == 5) {
                    center_force[0] += f[2 * pos];
                    center_force[1] += f[2 * pos + 1];
                }
            }
        }
        assert!(
            center_force[0].abs() < 1e-12 && center_force[1].abs() < 1e-12,
            "center force = {center_force:?}"
        );
    }

    #[test]
    fn validation_clone_commit_revert_and_truncation() {
        let coords = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        // 几何非法（detJ < 0）→ update / tangent_stiff 报 badArgs
        {
            let mut nodes = nodes_quad(&coords, 2);
            let mut q =
                FourNodeQuad::new(1, [1, 2, 3, 4], 1.0, StressForm::PlaneStress, mat(), 2, 2)
                    .unwrap();
            let mut ctx = ElemCtx {
                nodes: &mut nodes,
                ndm: 2,
                ndf: 2,
            };
            // 把节点 2/4 换位 → 自交/顺时针几何
            // 直接改 coords：在 NodeMap 里改节点 3、4 的 y 顺序
            ctx.nodes.get_mut(&3).unwrap().coords = vec![1.0, -1.0];
            assert!(matches!(q.update(&mut ctx), Err(FeaError::BadArgs(_))));
            let mut k = Matrix::zeros(8, 8);
            assert!(matches!(
                q.tangent_stiff(&mut ctx, &mut k),
                Err(FeaError::BadArgs(_))
            ));
        }
        // 构造参数校验
        assert!(matches!(
            FourNodeQuad::new(2, [1, 1, 3, 4], 1.0, StressForm::PlaneStress, mat(), 2, 2),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            FourNodeQuad::new(2, [1, 2, 3, 4], 0.0, StressForm::PlaneStress, mat(), 2, 2),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            FourNodeQuad::new(
                2,
                [1, 2, 3, 4],
                f64::NAN,
                StressForm::PlaneStress,
                mat(),
                2,
                2
            ),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            FourNodeQuad::new(2, [1, 2, 3, 4], 1.0, StressForm::ThreeD, mat(), 2, 2),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            FourNodeQuad::new(2, [1, 2, 3, 4], 1.0, StressForm::PlaneStress, mat(), 3, 3),
            Err(FeaError::BadArgs(_))
        ));

        // clone / commit / revert
        let mut nodes = nodes_quad(&coords, 2);
        let mut q =
            FourNodeQuad::new(1, [1, 2, 3, 4], 1.0, StressForm::PlaneStress, mat(), 2, 2).unwrap();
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
        assert_eq!(q.stress().unwrap(), vec![0.0; 12]);
        assert_eq!(q.strain().unwrap(), vec![0.0; 12]);
        // 非连续体单元默认 None（用 Truss 已在别的 crate 测；这里省略）
    }

    #[test]
    fn concave_quad_is_rejected_at_corner_jacobian() {
        // 凹四边形：4 个 Gauss 点 detJ 均为正，但节点 3（角点 (1,1)）detJ < 0
        // → 必须被角点检查拒绝（M4-01 审查 major 回归）。
        let coords = [[0.0, 0.0], [2.0, 0.0], [1.5, 0.1], [0.0, 1.0]];
        let err = check_quad_geometry(1, &coords).unwrap_err();
        assert_eq!(err.code(), "badArgs");
        assert!(
            err.to_string().contains("corner"),
            "unexpected message: {err}"
        );
        // add_four_node_quad 层也拒绝（Session 用 check_quad_geometry 预检）
        let mut nodes = nodes_quad(&coords, 0);
        let mut q =
            FourNodeQuad::new(1, [1, 2, 3, 4], 1.0, StressForm::PlaneStress, mat(), 2, 2).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 2,
            ndf: 2,
        };
        assert!(matches!(q.update(&mut ctx), Err(FeaError::BadArgs(_))));
        // 正常凸四边形仍通过
        let ok = [[0.0, 0.0], [2.0, 0.0], [1.5, 1.0], [0.2, 0.8]];
        assert!(check_quad_geometry(2, &ok).is_ok());
    }
}
