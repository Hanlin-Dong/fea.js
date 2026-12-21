// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Tri31` — 3 节点常应变三角形平面单元（2D，平面应力 / 平面应变；M4-01）。
//!
//! 节点 CCW 1-2-3；`2A = (x₂−x₁)(y₃−y₁) − (x₃−x₁)(y₂−y₁) > 0`；
//! `B = 1/(2A)·[[y₂−y₃, 0, y₃−y₁, 0, y₁−y₂, 0],
//!              [0, x₃−x₂, 0, x₁−x₃, 0, x₂−x₁],
//!              [x₃−x₂, y₂−y₃, x₁−x₃, y₃−y₁, x₂−x₁, y₁−y₂]]`
//! （应变 `[ε11, ε22, γ12]`，工程剪应变）；常应变/常应力，单点积分：
//! `K = t·A·Bᵀ D B`、`f_int = t·A·Bᵀ σ`。
//!
//! 等价节点荷载（`eleLoad`）：
//! - 体荷载：`f_i = t·(A/3)·b`（每节点均分）
//! - 边荷载（第 k 条边 = 局部节点 k→k+1，循环，1..=3）：`f_a = t·(L/2)·t̄`（边两端节点）
//!
//! 公式出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*,
//! 4th ed. (2002) §5.2；Bathe, *Finite Element Procedures* (1996) §5.2。
//! 验证见 `docs/specs/M4-01-ndmaterial-2d-continuum.md`。

use feajs_core::{
    ElemCtx, Element, FeaError, Matrix, NDMaterial, StateValue, StressForm, Tag, Vector,
};

use crate::state_util::{check_type, read_fixed, read_vec_exact, state_tags, stress_form_str};

const N_NODES: usize = 3;

struct TriGeometry {
    area: f64,
    /// `b[i] = (y_k − y_j)/(2A)`（对节点 i 的 ∂N_i/∂x）。
    b: [f64; N_NODES],
    /// `c[i] = (x_j − x_k)/(2A)`（对节点 i 的 ∂N_i/∂y）。
    c: [f64; N_NODES],
}

fn tri_geometry(tag: Tag, coords: &[[f64; 2]; N_NODES]) -> Result<TriGeometry, FeaError> {
    let x1 = coords[0][0];
    let y1 = coords[0][1];
    let x2 = coords[1][0];
    let y2 = coords[1][1];
    let x3 = coords[2][0];
    let y3 = coords[2][1];
    let area2 = (x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1);
    if !area2.is_finite() || area2 <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "Tri31 {tag}: non-positive signed area (node order must be counter-clockwise and non-degenerate)"
        )));
    }
    let area = 0.5 * area2;
    let b = [(y2 - y3) / area2, (y3 - y1) / area2, (y1 - y2) / area2];
    let c = [(x3 - x2) / area2, (x1 - x3) / area2, (x2 - x1) / area2];
    Ok(TriGeometry { area, b, c })
}

/// 校验三角形几何（CCW、非退化）。`Session::add_tri31` 用。
pub fn check_tri_geometry(tag: Tag, coords: &[[f64; 2]; N_NODES]) -> Result<(), FeaError> {
    tri_geometry(tag, coords).map(|_| ())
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
                "Tri31 {tag}: node {nt} has fewer than 2 coordinates"
            )));
        }
        coords[a] = [node.coords[0], node.coords[1]];
    }
    Ok(coords)
}

/// 3 节点常应变三角形单元。
pub struct Tri31 {
    tag: Tag,
    nodes: [Tag; N_NODES],
    thickness: f64,
    form: StressForm,
    ndm: usize,
    ndf: usize,
    material: Box<dyn NDMaterial>,
    /// 当前（单一积分点）应变 `[ε11, ε22, γ12]`。
    strain: [f64; 3],
    /// 当前应力 `[σ11, σ22, τ12]`。
    stress: [f64; 3],
    /// 最近一次 `update()` 的单元抗力向量。
    resisting: Vec<f64>,
    // 最近一次 commit 的快照
    c_strain: [f64; 3],
    c_stress: [f64; 3],
    c_resisting: Vec<f64>,
}

impl Tri31 {
    /// 构造：`thickness > 0` 有限；`form` 为 `PlaneStress` / `PlaneStrain`；`ndm = 2, ndf ≥ 2`；
    /// 节点 tag 互异；材料按形式克隆一份（单积分点）。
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
                "Tri31 {tag}: requires ndm=2 and ndf in 2..=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        if !thickness.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "Tri31 {tag}: thickness = {thickness}"
            )));
        }
        if thickness <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Tri31 {tag}: thickness must be > 0, got {thickness}"
            )));
        }
        for a in 0..N_NODES {
            for b in (a + 1)..N_NODES {
                if nodes[a] == nodes[b] {
                    return Err(FeaError::bad_args(format!(
                        "Tri31 {tag}: nodes must be 3 distinct node tags (duplicate {})",
                        nodes[a]
                    )));
                }
            }
        }
        if matches!(form, StressForm::ThreeD) {
            return Err(FeaError::bad_args(format!(
                "Tri31 {tag}: type must be PlaneStress or PlaneStrain"
            )));
        }
        let mat = material.clone_for_form(form)?;
        if mat.dim() != 3 || mat.tangent().len() != 9 {
            return Err(FeaError::bad_args(format!(
                "Tri31 {tag}: material form must be 3-component plane stress/strain"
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
            strain: [0.0; 3],
            stress: [0.0; 3],
            resisting: vec![0.0; ndof],
            c_strain: [0.0; 3],
            c_stress: [0.0; 3],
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

    /// 节点 tag（逆时针局部顺序）。
    pub fn nodes(&self) -> [Tag; N_NODES] {
        self.nodes
    }

    fn ndof(&self) -> usize {
        N_NODES * self.ndf
    }

    /// `3 × ndof` 应变-位移矩阵 `B`（行主序）。
    fn build_b(&self, geom: &TriGeometry) -> Vec<f64> {
        let ndof = self.ndof();
        let mut b = vec![0.0f64; 3 * ndof];
        for a in 0..N_NODES {
            let p = a * self.ndf;
            b[p] = geom.b[a]; // ε11
            b[ndof + p + 1] = geom.c[a]; // ε22
            b[2 * ndof + p] = geom.c[a]; // γ12
            b[2 * ndof + p + 1] = geom.b[a];
        }
        b
    }
}

impl Clone for Tri31 {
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

impl Element for Tri31 {
    fn type_name(&self) -> &'static str {
        "Tri31"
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
        let geom = tri_geometry(self.tag, &coords)?;
        let mut ux = [0.0f64; N_NODES];
        let mut uy = [0.0f64; N_NODES];
        for (a, &nt) in self.nodes.iter().enumerate() {
            let node = ctx.nodes.get(&nt).ok_or(FeaError::NotFound {
                kind: "node",
                tag: nt,
            })?;
            if node.disp.len() < 2 {
                return Err(FeaError::bad_args(format!(
                    "Tri31 {}: node {nt} has fewer than 2 dofs",
                    self.tag
                )));
            }
            ux[a] = node.disp[0];
            uy[a] = node.disp[1];
        }
        let mut e11 = 0.0;
        let mut e22 = 0.0;
        let mut g12 = 0.0;
        for a in 0..N_NODES {
            e11 += geom.b[a] * ux[a];
            e22 += geom.c[a] * uy[a];
            g12 += geom.c[a] * ux[a] + geom.b[a] * uy[a];
        }
        let strain = [e11, e22, g12];
        self.material.set_trial_strain(&strain)?;
        let sig = self.material.stress();
        if sig.len() != 3 {
            return Err(FeaError::bad_args(format!(
                "Tri31 {}: material stress must have 3 components",
                self.tag
            )));
        }
        let (s11, s22, t12) = (sig[0], sig[1], sig[2]);
        self.strain = strain;
        self.stress = [s11, s22, t12];
        let ndof = self.ndof();
        let mut resisting = vec![0.0f64; ndof];
        let w = self.thickness * geom.area;
        for a in 0..N_NODES {
            let p = a * self.ndf;
            resisting[p] = w * (geom.b[a] * s11 + geom.c[a] * t12);
            resisting[p + 1] = w * (geom.c[a] * s22 + geom.b[a] * t12);
        }
        for v in resisting.iter_mut() {
            if *v == 0.0 {
                *v = 0.0;
            }
        }
        self.resisting = resisting;
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        let ndof = self.ndof();
        if out.rows() != ndof || out.cols() != ndof {
            return Err(FeaError::bad_args(format!(
                "Tri31 {}: tangent_stiff expects a {ndof}x{ndof} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let geom = tri_geometry(self.tag, &coords)?;
        let b = self.build_b(&geom);
        let d = self.material.tangent();
        if d.len() != 9 {
            return Err(FeaError::bad_args(format!(
                "Tri31 {}: material tangent must be 3x3",
                self.tag
            )));
        }
        let w = self.thickness * geom.area;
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
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        let _ = ctx;
        let ndof = self.ndof();
        if out.len() != ndof {
            return Err(FeaError::bad_args(format!(
                "Tri31 {}: resisting_force expects a vector of len {ndof}, got {}",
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
        self.strain = [0.0; 3];
        self.stress = [0.0; 3];
        self.resisting.fill(0.0);
        self.c_strain = [0.0; 3];
        self.c_stress = [0.0; 3];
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
                "Tri31 {}: bodyForce expects {} values, got {}",
                self.tag,
                self.ndm,
                values.len()
            )));
        }
        for (i, &v) in values.iter().enumerate() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "Tri31 {}: bodyForce value[{i}] = {v}",
                    self.tag
                )));
            }
        }
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let geom = tri_geometry(self.tag, &coords)?;
        let ndof = self.ndof();
        let mut out = vec![0.0f64; ndof];
        let share = self.thickness * geom.area / 3.0;
        for a in 0..N_NODES {
            for d in 0..self.ndm {
                out[a * self.ndf + d] += share * values[d];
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
                "Tri31 {}: surfaceLoad edge {edge} out of range (1..=3)",
                self.tag
            )));
        }
        if values.len() != self.ndm {
            return Err(FeaError::bad_args(format!(
                "Tri31 {}: surfaceLoad expects {} values, got {}",
                self.tag,
                self.ndm,
                values.len()
            )));
        }
        for (i, &v) in values.iter().enumerate() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "Tri31 {}: surfaceLoad value[{i}] = {v}",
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
                "Tri31 {}: surfaceLoad edge {edge} has zero length",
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
            ("type", StateValue::str("Tri31")),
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
            "Tri31 snapshot",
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
        check_type(mat, self.material.type_name(), "Tri31 material")?;
        self.material.restore_state(mat)?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "Tri31 state",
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
        self.strain = read_fixed::<3>(st.req("strain")?, "Tri31 strain")?;
        self.stress = read_fixed::<3>(st.req("stress")?, "Tri31 stress")?;
        self.resisting = read_vec_exact(st.req("resisting")?, "Tri31 resisting", ndof)?;
        self.c_strain = read_fixed::<3>(st.req("cStrain")?, "Tri31 cStrain")?;
        self.c_stress = read_fixed::<3>(st.req("cStress")?, "Tri31 cStress")?;
        self.c_resisting = read_vec_exact(st.req("cResisting")?, "Tri31 cResisting", ndof)?;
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

    fn nodes_tri(coords: &[[f64; 2]; 3]) -> NodeMap {
        let mut m = NodeMap::default();
        for (i, c) in coords.iter().enumerate() {
            m.insert(
                (i + 1) as Tag,
                Node::new((i + 1) as Tag, vec![c[0], c[1]], 2),
            );
        }
        m
    }

    #[test]
    fn constant_strain_stiffness_and_forces() {
        let coords = [[0.0, 0.0], [2.0, 0.0], [0.0, 1.0]];
        let mut nodes = nodes_tri(&coords);
        let mut t = Tri31::new(1, [1, 2, 3], 2.0, StressForm::PlaneStress, mat(), 2, 2).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 2,
            ndf: 2,
        };
        // 线性场 ux = 0.01 x + 0.002 y, uy = 0.003 x - 0.004 y → ε = [0.01, -0.004, 0.005]
        for (i, c) in coords.iter().enumerate() {
            let n = ctx.nodes.get_mut(&((i + 1) as Tag)).unwrap();
            n.disp[0] = 0.01 * c[0] + 0.002 * c[1];
            n.disp[1] = 0.003 * c[0] - 0.004 * c[1];
        }
        t.update(&mut ctx).unwrap();
        let eps = [0.01, -0.004, 0.005];
        let e = 1000.0;
        let nu = 0.3;
        let c0 = e / (1.0 - nu * nu);
        let g = e / (2.0 * (1.0 + nu));
        let sig = [
            c0 * (eps[0] + nu * eps[1]),
            c0 * (nu * eps[0] + eps[1]),
            g * eps[2],
        ];
        let sr = t.strain().unwrap();
        let st = t.stress().unwrap();
        assert_eq!(sr.len(), 3);
        assert_eq!(st.len(), 3);
        for j in 0..3 {
            assert!((sr[j] - eps[j]).abs() < 1e-12, "strain {j}");
            assert!((st[j] - sig[j]).abs() < 1e-10, "stress {j}");
        }
        let mut k = Matrix::zeros(6, 6);
        t.tangent_stiff(&mut ctx, &mut k).unwrap();
        for i in 0..6 {
            for j in 0..6 {
                assert!((k[i][j] - k[j][i]).abs() < 1e-10, "sym {i},{j}");
            }
        }
        // 刚体平动零能
        let rigid = Vector::from_vec(vec![1.0, 0.0, 1.0, 0.0, 1.0, 0.0]);
        assert!(k.mul_vec(&rigid).unwrap().norm() < 1e-9);
        // K u = f_int
        let mut u = vec![0.0; 6];
        for (i, c) in coords.iter().enumerate() {
            u[2 * i] = 0.01 * c[0] + 0.002 * c[1];
            u[2 * i + 1] = 0.003 * c[0] - 0.004 * c[1];
        }
        let ku = k.mul_vec(&Vector::from_vec(u)).unwrap();
        let mut f = Vector::zeros(6);
        t.resisting_force(&mut ctx, &mut f).unwrap();
        for i in 0..6 {
            assert!(
                (ku[i] - f[i]).abs() < 1e-9,
                "Ku[{i}] = {} vs {}",
                ku[i],
                f[i]
            );
        }
        // 体荷载：A = 1，t = 2 → 每节点 (2·1/3)·b
        let body = t.body_force_load(&ctx, &[1.0, -0.5]).unwrap();
        for a in 0..3 {
            let share = 2.0 * 1.0 / 3.0;
            assert!((body[2 * a] - share).abs() < 1e-12);
            assert!((body[2 * a + 1] - share * -0.5).abs() < 1e-12);
        }
        // 边荷载：edge 2 = 节点 2→3，L=sqrt(5)，t̄=[0.4,0.2]
        let edge = t.surface_load(&ctx, 2, &[0.4, 0.2]).unwrap();
        let ef = 2.0 * 5.0_f64.sqrt() / 2.0;
        for a in 0..3 {
            let ex = if a == 1 || a == 2 { ef * 0.4 } else { 0.0 };
            let ey = if a == 1 || a == 2 { ef * 0.2 } else { 0.0 };
            assert!((edge[2 * a] - ex).abs() < 1e-12);
            assert!((edge[2 * a + 1] - ey).abs() < 1e-12);
        }
        assert!(matches!(
            t.surface_load(&ctx, 0, &[1.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            t.surface_load(&ctx, 4, &[1.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            t.body_force_load(&ctx, &[f64::NAN, 0.0]),
            Err(FeaError::NonFinite(_))
        ));
        // 平面应变
        let mut t2 = Tri31::new(2, [1, 2, 3], 1.0, StressForm::PlaneStrain, mat(), 2, 2).unwrap();
        t2.update(&mut ctx).unwrap();
        let cc = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let st2 = t2.stress().unwrap();
        assert!((st2[0] - cc * ((1.0 - nu) * eps[0] + nu * eps[1])).abs() < 1e-9);
        assert!((st2[1] - cc * (nu * eps[0] + (1.0 - nu) * eps[1])).abs() < 1e-9);
        assert!((st2[2] - g * eps[2]).abs() < 1e-9);
    }

    #[test]
    fn patch_test_linear_field_and_center_equilibrium() {
        // 正方形 2×2 单元切 8 个三角形；中心节点偏斜；线性位移场 → 常应变
        let mut coords = Vec::new();
        for j in 0..3 {
            for i in 0..3 {
                let (x, y) = (i as f64, j as f64);
                if i == 1 && j == 1 {
                    coords.push((0.95, 1.08));
                } else {
                    coords.push((x, y));
                }
            }
        }
        let nid = |i: usize, j: usize| (1 + j * 3 + i) as Tag;
        // 每个方格两条对角线：左下→右上
        let tris: Vec<[Tag; 3]> = vec![
            [nid(0, 0), nid(1, 0), nid(1, 1)],
            [nid(0, 0), nid(1, 1), nid(0, 1)],
            [nid(1, 0), nid(2, 0), nid(2, 1)],
            [nid(1, 0), nid(2, 1), nid(1, 1)],
            [nid(0, 1), nid(1, 1), nid(1, 2)],
            [nid(0, 1), nid(1, 2), nid(0, 2)],
            [nid(1, 1), nid(2, 1), nid(2, 2)],
            [nid(1, 1), nid(2, 2), nid(1, 2)],
        ];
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
        let cc = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let g = e / (2.0 * (1.0 + nu));
        let eps = [0.01, 0.004, 0.002 - 0.003];
        let sig = [
            cc * ((1.0 - nu) * eps[0] + nu * eps[1]),
            cc * (nu * eps[0] + (1.0 - nu) * eps[1]),
            g * eps[2],
        ];
        let mut tris_el: Vec<Tri31> = tris
            .iter()
            .enumerate()
            .map(|(i, cell)| {
                Tri31::new(
                    (i + 1) as Tag,
                    *cell,
                    1.0,
                    StressForm::PlaneStrain,
                    Box::new(ElasticIsotropic::new(e, nu).unwrap()),
                    2,
                    2,
                )
                .unwrap()
            })
            .collect();
        let mut center = [0.0f64; 2];
        {
            let mut ctx = ElemCtx {
                nodes: &mut nodes,
                ndm: 2,
                ndf: 2,
            };
            for t in tris_el.iter_mut() {
                t.update(&mut ctx).unwrap();
                let st = t.stress().unwrap();
                let sr = t.strain().unwrap();
                for j in 0..3 {
                    assert!((sr[j] - eps[j]).abs() < 1e-11, "strain {j} = {}", sr[j]);
                    assert!((st[j] - sig[j]).abs() < 1e-9, "stress {j} = {}", st[j]);
                }
                let mut f = Vector::zeros(6);
                t.resisting_force(&mut ctx, &mut f).unwrap();
                if let Some(pos) = t.nodes().iter().position(|&tag| tag == nid(1, 1)) {
                    center[0] += f[2 * pos];
                    center[1] += f[2 * pos + 1];
                }
            }
        }
        assert!(
            center[0].abs() < 1e-11 && center[1].abs() < 1e-11,
            "center force = {center:?}"
        );
    }

    #[test]
    fn validation_clone_commit_revert() {
        let coords = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]];
        // 顺时针 → badArgs
        {
            let mut nodes = nodes_tri(&coords);
            ctx_swap_xy(&mut nodes);
            let mut t =
                Tri31::new(1, [1, 2, 3], 1.0, StressForm::PlaneStress, mat(), 2, 2).unwrap();
            let mut ctx = ElemCtx {
                nodes: &mut nodes,
                ndm: 2,
                ndf: 2,
            };
            assert!(matches!(t.update(&mut ctx), Err(FeaError::BadArgs(_))));
            let mut k = Matrix::zeros(6, 6);
            assert!(matches!(
                t.tangent_stiff(&mut ctx, &mut k),
                Err(FeaError::BadArgs(_))
            ));
        }
        assert!(matches!(
            Tri31::new(2, [1, 1, 3], 1.0, StressForm::PlaneStress, mat(), 2, 2),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Tri31::new(2, [1, 2, 3], -1.0, StressForm::PlaneStress, mat(), 2, 2),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Tri31::new(
                2,
                [1, 2, 3],
                f64::INFINITY,
                StressForm::PlaneStress,
                mat(),
                2,
                2
            ),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            Tri31::new(2, [1, 2, 3], 1.0, StressForm::ThreeD, mat(), 2, 2),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Tri31::new(2, [1, 2, 3], 1.0, StressForm::PlaneStress, mat(), 3, 3),
            Err(FeaError::BadArgs(_))
        ));
        let mut nodes = nodes_tri(&coords);
        let mut t = Tri31::new(1, [1, 2, 3], 1.0, StressForm::PlaneStress, mat(), 2, 2).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 2,
            ndf: 2,
        };
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.001;
        t.update(&mut ctx).unwrap();
        let s1 = t.stress().unwrap()[0];
        t.commit_state().unwrap();
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.002;
        t.update(&mut ctx).unwrap();
        t.revert_to_last_commit().unwrap();
        assert!((t.stress().unwrap()[0] - s1).abs() < 1e-12);
        let mut c = t.clone_box();
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 0.003;
        t.update(&mut ctx).unwrap();
        c.update(&mut ctx).unwrap();
        assert!((t.stress().unwrap()[0] - 3.0 * s1).abs() < 1e-9);
        assert!((c.stress().unwrap()[0] - 3.0 * s1).abs() < 1e-9);
        t.revert_to_start().unwrap();
        assert_eq!(t.stress().unwrap(), vec![0.0, 0.0, 0.0]);
        assert_eq!(t.strain().unwrap(), vec![0.0, 0.0, 0.0]);
    }

    fn ctx_swap_xy(nodes: &mut NodeMap) {
        // 交换节点 2、3 坐标 → (0,0),(0,1),(1,0) 顺时针
        let c2 = nodes.get(&2).unwrap().coords.clone();
        let c3 = nodes.get(&3).unwrap().coords.clone();
        nodes.get_mut(&2).unwrap().coords = c3;
        nodes.get_mut(&3).unwrap().coords = c2;
    }
}
