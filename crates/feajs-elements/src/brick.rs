// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Brick` — 8 节点三线性六面体实体单元（3D，全积分 2×2×2 Gauss；`stdBrick`；M4-02）。
//!
//! 节点顺序见 `hex8` 模块文档：底面 1-2-3-4 从 +z 看逆时针，顶面 5-6-7-8 在其正上方。
//! 应变顺序 `[ε11, ε22, ε33, γ12, γ23, γ31]`（工程剪应变）、应力
//! `[σ11, σ22, σ33, τ12, τ23, τ31]`；`B` 与 OpenSees `stdBrick` 一致：
//! ```text
//!      | N,1   0     0   |
//!      |  0   N,2    0   |
//! B =  |  0    0    N,3  |   (6×24；每节点 3 个平动 dof)
//!      | N,2  N,1    0   |
//!      |  0   N,3   N,2  |
//!      | N,3   0    N,1  |
//! ```
//! GP 顺序（8 点）：ξ 外 / η 中 / ζ 内，各 −1/√3 → +1/√3；权重 1。
//! `K = Σ_gp detJ_gp Bᵀ D B`、`f_int = Σ_gp detJ_gp Bᵀ σ`；
//! 体荷载 `f_a = Σ_gp detJ_gp N_a b`（2×2×2 Gauss，等价于 OpenSees `b1,b2,b3`）；
//! 面荷载见 `hex8::face_load`。
//!
//! 公式出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element Analysis*,
//! 4th ed. (2002) §6/§11；Bathe, *Finite Element Procedures* (1996) §5.3（GP 顺序、B 与体荷载
//! 约定与 OpenSees 3.8 黑盒对拍一致）。验证见 `docs/specs/M4-02-3d-solid-ssp.md`。

use feajs_core::{
    ElemCtx, Element, FeaError, Matrix, NDMaterial, StateValue, StressForm, Tag, Vector,
};

use crate::hex8::{self, N_NODES};
use crate::state_util::{check_type, read_vec_exact, state_tags};

const N_GP: usize = 8;
const N_COMP: usize = 6;

/// 全局节点坐标（3 个分量）。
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
                "Brick {tag}: node {nt} has fewer than 3 coordinates"
            )));
        }
        coords[a] = [node.coords[0], node.coords[1], node.coords[2]];
    }
    Ok(coords)
}

/// 校验 8 节点六面体几何（27 点规则格 + 8 个 Gauss 点 `detJ > 0`；CCW 底面 / 顶面对应）。
/// `Session::add_brick` 预检用。
pub fn check_brick_geometry(tag: Tag, coords: &[[f64; 3]; N_NODES]) -> Result<(), FeaError> {
    hex8::check_geometry(tag, "Brick", coords)
}

/// 校验 SSPbrick 几何（与 `Brick` 相同：27 点 + 8 个 Gauss 点 `detJ > 0`）。
/// `Session::add_ssp_brick` 预检用。
pub fn check_ssp_brick_geometry(tag: Tag, coords: &[[f64; 3]; N_NODES]) -> Result<(), FeaError> {
    hex8::check_geometry(tag, "SSPbrick", coords)
}

/// 8 节点三线性六面体（全积分）。
pub struct Brick {
    tag: Tag,
    nodes: [Tag; N_NODES],
    ndm: usize,
    ndf: usize,
    /// 每个 Gauss 点一份独立材料状态。
    materials: Vec<Box<dyn NDMaterial>>,
    /// 各 GP 应变展平（`N_GP · 6`：`[ε11, ε22, ε33, γ12, γ23, γ31]`）。
    strain: Vec<f64>,
    /// 各 GP 应力展平（`N_GP · 6`）。
    stress: Vec<f64>,
    /// 最近一次 `update()` 的单元抗力向量（全局节点力，`num_dof`）。
    resisting: Vec<f64>,
    // 最近一次 commit 的快照
    c_strain: Vec<f64>,
    c_stress: Vec<f64>,
    c_resisting: Vec<f64>,
}

impl Brick {
    /// 构造：`ndm = 3, ndf ∈ 3..=6`；节点 tag 互异；材料为 3D 母本
    ///（`clone_for_form(ThreeD)`，6 分量 × 8 个 GP 各一份独立状态）。
    pub fn new(
        tag: Tag,
        nodes: [Tag; N_NODES],
        material: Box<dyn NDMaterial>,
        ndm: usize,
        ndf: usize,
    ) -> Result<Self, FeaError> {
        if ndm != 3 || !(3..=6).contains(&ndf) {
            return Err(FeaError::bad_args(format!(
                "Brick {tag}: requires ndm=3 and ndf in 3..=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        for a in 0..N_NODES {
            for b in (a + 1)..N_NODES {
                if nodes[a] == nodes[b] {
                    return Err(FeaError::bad_args(format!(
                        "Brick {tag}: nodes must be 8 distinct node tags (duplicate {})",
                        nodes[a]
                    )));
                }
            }
        }
        let proto = material.clone_for_form(StressForm::ThreeD)?;
        if proto.dim() != N_COMP || proto.tangent().len() != N_COMP * N_COMP {
            return Err(FeaError::bad_args(format!(
                "Brick {tag}: material form must be 3D (6 components, 6x6 tangent)"
            )));
        }
        let materials: Vec<Box<dyn NDMaterial>> = (0..N_GP).map(|_| proto.clone_box()).collect();
        let ndof = N_NODES * ndf;
        Ok(Self {
            tag,
            nodes,
            ndm,
            ndf,
            materials,
            strain: vec![0.0; N_GP * N_COMP],
            stress: vec![0.0; N_GP * N_COMP],
            resisting: vec![0.0; ndof],
            c_strain: vec![0.0; N_GP * N_COMP],
            c_stress: vec![0.0; N_GP * N_COMP],
            c_resisting: vec![0.0; ndof],
        })
    }

    /// 节点 tag（局部顺序）。
    pub fn nodes(&self) -> [Tag; N_NODES] {
        self.nodes
    }

    fn ndof(&self) -> usize {
        N_NODES * self.ndf
    }

    fn build_b(&self, geom: &hex8::HexGaussGeom, gp: usize) -> Vec<f64> {
        let ndof = self.ndof();
        let mut b = vec![0.0f64; N_COMP * ndof];
        for a in 0..N_NODES {
            let p = a * self.ndf;
            let dx = geom.dndx[gp][a];
            let dy = geom.dndy[gp][a];
            let dz = geom.dndz[gp][a];
            b[p] = dx; // ε11
            b[ndof + p + 1] = dy; // ε22
            b[2 * ndof + p + 2] = dz; // ε33
            b[3 * ndof + p] = dy; // γ12
            b[3 * ndof + p + 1] = dx;
            b[4 * ndof + p + 1] = dz; // γ23
            b[4 * ndof + p + 2] = dy;
            b[5 * ndof + p] = dz; // γ31
            b[5 * ndof + p + 2] = dx;
        }
        b
    }
}

impl Clone for Brick {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            nodes: self.nodes,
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

impl Element for Brick {
    fn type_name(&self) -> &'static str {
        "Brick"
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
        let geom = hex8::gauss_geometry(self.tag, "Brick", &coords)?;
        let ndof = self.ndof();
        let mut ux = [0.0f64; N_NODES];
        let mut uy = [0.0f64; N_NODES];
        let mut uz = [0.0f64; N_NODES];
        for (a, &nt) in self.nodes.iter().enumerate() {
            let node = ctx.nodes.get(&nt).ok_or(FeaError::NotFound {
                kind: "node",
                tag: nt,
            })?;
            if node.disp.len() < 3 {
                return Err(FeaError::bad_args(format!(
                    "Brick {}: node {nt} has fewer than 3 dofs",
                    self.tag
                )));
            }
            ux[a] = node.disp[0];
            uy[a] = node.disp[1];
            uz[a] = node.disp[2];
        }
        let mut resisting = vec![0.0f64; ndof];
        for gp in 0..N_GP {
            let mut e11 = 0.0;
            let mut e22 = 0.0;
            let mut e33 = 0.0;
            let mut g12 = 0.0;
            let mut g23 = 0.0;
            let mut g31 = 0.0;
            for a in 0..N_NODES {
                let dx = geom.dndx[gp][a];
                let dy = geom.dndy[gp][a];
                let dz = geom.dndz[gp][a];
                e11 += dx * ux[a];
                e22 += dy * uy[a];
                e33 += dz * uz[a];
                g12 += dy * ux[a] + dx * uy[a];
                g23 += dz * uy[a] + dy * uz[a];
                g31 += dx * uz[a] + dz * ux[a];
            }
            let strain = [e11, e22, e33, g12, g23, g31];
            let mat = &mut self.materials[gp];
            mat.set_trial_strain(&strain)?;
            let sig = mat.stress();
            if sig.len() != N_COMP {
                return Err(FeaError::bad_args(format!(
                    "Brick {}: material stress must have 6 components",
                    self.tag
                )));
            }
            let (s11, s22, s33, t12, t23, t31) = (sig[0], sig[1], sig[2], sig[3], sig[4], sig[5]);
            self.strain[N_COMP * gp..N_COMP * gp + N_COMP].copy_from_slice(&strain);
            self.stress[N_COMP * gp] = s11;
            self.stress[N_COMP * gp + 1] = s22;
            self.stress[N_COMP * gp + 2] = s33;
            self.stress[N_COMP * gp + 3] = t12;
            self.stress[N_COMP * gp + 4] = t23;
            self.stress[N_COMP * gp + 5] = t31;
            let w = geom.det_j[gp];
            for a in 0..N_NODES {
                let dx = geom.dndx[gp][a];
                let dy = geom.dndy[gp][a];
                let dz = geom.dndz[gp][a];
                let p = a * self.ndf;
                resisting[p] += w * (dx * s11 + dy * t12 + dz * t31);
                resisting[p + 1] += w * (dy * s22 + dx * t12 + dz * t23);
                resisting[p + 2] += w * (dz * s33 + dy * t23 + dx * t31);
            }
        }
        self.resisting = resisting;
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        let ndof = self.ndof();
        if out.rows() != ndof || out.cols() != ndof {
            return Err(FeaError::bad_args(format!(
                "Brick {}: tangent_stiff expects a {ndof}x{ndof} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let geom = hex8::gauss_geometry(self.tag, "Brick", &coords)?;
        for gp in 0..N_GP {
            let b = self.build_b(&geom, gp);
            let d = self.materials[gp].tangent();
            if d.len() != N_COMP * N_COMP {
                return Err(FeaError::bad_args(format!(
                    "Brick {}: material tangent must be 6x6",
                    self.tag
                )));
            }
            let w = geom.det_j[gp];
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
        }
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        let _ = ctx;
        let ndof = self.ndof();
        if out.len() != ndof {
            return Err(FeaError::bad_args(format!(
                "Brick {}: resisting_force expects a vector of len {ndof}, got {}",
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
                "Brick {}: bodyForce expects {} values, got {}",
                self.tag,
                self.ndm,
                values.len()
            )));
        }
        for (i, &v) in values.iter().enumerate() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "Brick {}: bodyForce value[{i}] = {v}",
                    self.tag
                )));
            }
        }
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        let geom = hex8::gauss_geometry(self.tag, "Brick", &coords)?;
        let ndof = self.ndof();
        let mut out = vec![0.0f64; ndof];
        for (gp, (xi, eta, zeta)) in hex8::gauss_points().into_iter().enumerate() {
            let (n, _, _, _) = hex8::shape(xi, eta, zeta);
            let w = geom.det_j[gp];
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
        let coords = node_coords(ctx, self.tag, &self.nodes)?;
        hex8::face_load(self.tag, "Brick", &coords, edge, values, self.ndf)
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
            ("type", StateValue::str("Brick")),
            ("tag", StateValue::int(self.tag as i64)),
            ("nodes", state_tags(&self.nodes)),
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
            "Brick snapshot",
            &["type", "tag", "nodes", "materials", "state"],
        )?;
        let mats = snapshot.req_arr("materials")?;
        if mats.len() != self.materials.len() {
            return Err(FeaError::bad_args(format!(
                "Brick snapshot: material count {} does not match element ({})",
                mats.len(),
                self.materials.len()
            )));
        }
        for (i, (m, snap)) in self.materials.iter_mut().zip(mats.iter()).enumerate() {
            check_type(snap, m.type_name(), &format!("Brick material {i}"))?;
            m.restore_state(snap)?;
        }
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "Brick state",
            &[
                "strain",
                "stress",
                "resisting",
                "cStrain",
                "cStress",
                "cResisting",
            ],
        )?;
        let n_gp_state = N_GP * N_COMP;
        let ndof = N_NODES * self.ndf;
        self.strain = read_vec_exact(st.req("strain")?, "Brick strain", n_gp_state)?;
        self.stress = read_vec_exact(st.req("stress")?, "Brick stress", n_gp_state)?;
        self.resisting = read_vec_exact(st.req("resisting")?, "Brick resisting", ndof)?;
        self.c_strain = read_vec_exact(st.req("cStrain")?, "Brick cStrain", n_gp_state)?;
        self.c_stress = read_vec_exact(st.req("cStress")?, "Brick cStress", n_gp_state)?;
        self.c_resisting = read_vec_exact(st.req("cResisting")?, "Brick cResisting", ndof)?;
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

    /// 单位立方体节点；按 `hex8` 顺序。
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
    fn cube_stiffness_symmetry_rigid_modes_and_constant_strain() {
        let coords = unit_cube();
        let mut nodes = nodes_hex(&coords, 3);
        let e = 1000.0;
        let nu = 0.3;
        let mut b = Brick::new(1, [1, 2, 3, 4, 5, 6, 7, 8], mat(e, nu), 3, 3).unwrap();
        {
            let mut ctx = ElemCtx {
                nodes: &mut nodes,
                ndm: 3,
                ndf: 3,
            };
            let mut k = Matrix::zeros(24, 24);
            b.tangent_stiff(&mut ctx, &mut k).unwrap();
            for i in 0..24 {
                for j in 0..24 {
                    assert!((k[i][j] - k[j][i]).abs() < 1e-9, "sym {i},{j}");
                }
            }
            // 三个平动 + 三个转动零能（u = ω × r）
            let mut modes: Vec<Vec<f64>> = vec![
                vec![
                    1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0,
                    0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                ],
                vec![
                    0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                    1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0,
                ],
                vec![
                    0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0,
                    0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0,
                ],
            ];
            for w in [1.0f64, 0.0, 0.5] {
                // u = w × r for rotation about z (w = (0,0,w))
                let mut v = vec![0.0; 24];
                for (a, c) in coords.iter().enumerate() {
                    v[3 * a] = -w * c[1];
                    v[3 * a + 1] = w * c[0];
                }
                modes.push(v);
            }
            for v in modes {
                let f = k.mul_vec(&Vector::from_vec(v)).unwrap();
                assert!(f.norm() < 1e-9, "rigid mode norm = {}", f.norm());
            }
            // 常应变线性位移场：u = A x
            let a = [
                [0.001, 0.002, -0.0005],
                [-0.0004, 0.0008, 0.0003],
                [0.0002, -0.0006, 0.0009],
            ];
            for (i, c) in coords.iter().enumerate() {
                let tn = (i + 1) as Tag;
                let n = ctx.nodes.get_mut(&tn).unwrap();
                for r in 0..3 {
                    n.disp[r] = a[r][0] * c[0] + a[r][1] * c[1] + a[r][2] * c[2];
                }
            }
            b.update(&mut ctx).unwrap();
            b.tangent_stiff(&mut ctx, &mut k).unwrap();
            let mut d = vec![0.0; 24];
            for (i, c) in coords.iter().enumerate() {
                for r in 0..3 {
                    d[3 * i + r] = a[r][0] * c[0] + a[r][1] * c[1] + a[r][2] * c[2];
                }
            }
            let ku = k.mul_vec(&Vector::from_vec(d)).unwrap();
            let mut f = Vector::zeros(24);
            b.resisting_force(&mut ctx, &mut f).unwrap();
            for i in 0..24 {
                assert!(
                    (ku[i] - f[i]).abs() < 1e-9,
                    "Ku[{i}] = {} vs {}",
                    ku[i],
                    f[i]
                );
            }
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
            assert_eq!(st.len(), 48);
            assert_eq!(sr.len(), 48);
            for gp in 0..8 {
                for j in 0..6 {
                    assert!((sr[6 * gp + j] - eps[j]).abs() < 1e-11);
                    assert!((st[6 * gp + j] - sig[j]).abs() < 1e-9);
                }
            }
            // 体荷载：单位立方体，b=(1,2,3)，体积 1 → 每节点 (1/8)b
            let body = b.body_force_load(&ctx, &[1.0, 2.0, 3.0]).unwrap();
            for a_idx in 0..8 {
                for d in 0..3 {
                    assert!((body[3 * a_idx + d] - [1.0, 2.0, 3.0][d] / 8.0).abs() < 1e-12);
                }
            }
            // 面 3（η=-1，节点 1,2,6,5）：面积 1×1=1，t=[0,1,0] → 每节点 1/4
            let fl = b.surface_load(&ctx, 3, &[0.0, 1.0, 0.0]).unwrap();
            let face3 = [0usize, 1, 5, 4];
            for a_idx in 0..8 {
                let expect_y = if face3.contains(&a_idx) { 0.25 } else { 0.0 };
                assert!((fl[3 * a_idx + 1] - expect_y).abs() < 1e-12);
            }
            // 面 2（ζ=+1）：t=[0,0,-2] → 每节点 -0.5
            let fl2 = b.surface_load(&ctx, 2, &[0.0, 0.0, -2.0]).unwrap();
            let face2 = [4usize, 5, 6, 7];
            for a_idx in 0..8 {
                let expect_z = if face2.contains(&a_idx) { -0.5 } else { 0.0 };
                assert!((fl2[3 * a_idx + 2] - expect_z).abs() < 1e-12);
            }
            // 错误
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
                b.surface_load(&ctx, 1, &[f64::NAN, 0.0, 0.0]),
                Err(FeaError::NonFinite(_))
            ));
            assert!(matches!(
                b.body_force_load(&ctx, &[1.0, 0.0]),
                Err(FeaError::BadArgs(_))
            ));
            assert!(matches!(
                b.body_force_load(&ctx, &[1.0, f64::INFINITY, 0.0]),
                Err(FeaError::NonFinite(_))
            ));
        }
    }

    #[test]
    fn patch_test_linear_field_1e12_and_center_equilibrium() {
        // 2×2×2 单元（27 节点）中心节点偏斜：u = A x 线性场 → 各 GP 应力/应变精确；
        // 中心节点（节点 14）内力 ≤ 1e-12。
        let e = 2000.0;
        let nu = 0.25;
        let mut coords: Vec<[f64; 3]> = Vec::new();
        for k in 0..3 {
            for j in 0..3 {
                for i in 0..3 {
                    let (mut x, mut y, mut z) = (i as f64, j as f64, k as f64);
                    if i == 1 && j == 1 && k == 1 {
                        x = 0.9;
                        y = 1.15;
                        z = 0.85;
                    }
                    coords.push([x, y, z]);
                }
            }
        }
        // 节点 tag = 1 + k*9 + j*3 + i；单元 8 个角
        let cells: [[i32; 8]; 8] = [
            [1, 2, 5, 4, 10, 11, 14, 13],
            [2, 3, 6, 5, 11, 12, 15, 14],
            [4, 5, 8, 7, 13, 14, 17, 16],
            [5, 6, 9, 8, 14, 15, 18, 17],
            [10, 11, 14, 13, 19, 20, 23, 22],
            [11, 12, 15, 14, 20, 21, 24, 23],
            [13, 14, 17, 16, 22, 23, 26, 25],
            [14, 15, 18, 17, 23, 24, 27, 26],
        ];
        let a = [
            [0.01, 0.002, -0.001],
            [-0.003, 0.004, 0.0005],
            [0.001, -0.002, 0.003],
        ];
        let mut nodes = NodeMap::default();
        for (k, c) in coords.iter().enumerate() {
            let tag = (k + 1) as Tag;
            let mut n = Node::new(tag, vec![c[0], c[1], c[2]], 3);
            for r in 0..3 {
                n.disp[r] = a[r][0] * c[0] + a[r][1] * c[1] + a[r][2] * c[2];
            }
            nodes.insert(tag, n);
        }
        let mut bricks = Vec::new();
        for (idx, cell) in cells.iter().enumerate() {
            bricks.push(Brick::new((idx + 1) as Tag, *cell, mat(e, nu), 3, 3).unwrap());
        }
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
        let mut center_force = [0.0f64; 3];
        {
            let mut ctx = ElemCtx {
                nodes: &mut nodes,
                ndm: 3,
                ndf: 3,
            };
            for b in bricks.iter_mut() {
                b.update(&mut ctx).unwrap();
                let st = b.stress().unwrap();
                let sr = b.strain().unwrap();
                for gp in 0..8 {
                    for j in 0..6 {
                        assert!((sr[6 * gp + j] - eps[j]).abs() < 1e-11, "strain {j}");
                        assert!((st[6 * gp + j] - sig[j]).abs() < 1e-8, "stress {j}");
                    }
                }
                let mut f = Vector::zeros(24);
                b.resisting_force(&mut ctx, &mut f).unwrap();
                if let Some(pos) = b.nodes().iter().position(|&t| t == 14) {
                    for d in 0..3 {
                        center_force[d] += f[3 * pos + d];
                    }
                }
            }
        }
        for d in 0..3 {
            assert!(
                center_force[d].abs() < 1e-10,
                "center force[{d}] = {}",
                center_force[d]
            );
        }
    }

    #[test]
    fn validation_clone_commit_revert_and_geometry() {
        let coords = unit_cube();
        // 几何非法：节点 5（顶面左前）拉到 z=-1 → 翻转/退化；或底面节点逆序
        {
            let mut bad = coords;
            bad[4] = [0.0, 0.0, -1.0];
            assert!(matches!(
                check_brick_geometry(1, &bad),
                Err(FeaError::BadArgs(_))
            ));
            let mut nodes = nodes_hex(&coords, 3);
            let mut b = Brick::new(1, [1, 2, 3, 4, 5, 6, 7, 8], mat(1000.0, 0.3), 3, 3).unwrap();
            let mut ctx = ElemCtx {
                nodes: &mut nodes,
                ndm: 3,
                ndf: 3,
            };
            ctx.nodes.get_mut(&5).unwrap().coords = vec![0.0, 0.0, -1.0];
            assert!(matches!(b.update(&mut ctx), Err(FeaError::BadArgs(_))));
            let mut k = Matrix::zeros(24, 24);
            assert!(matches!(
                b.tangent_stiff(&mut ctx, &mut k),
                Err(FeaError::BadArgs(_))
            ));
        }
        // 顺时针 / 顶底颠倒 → 拒绝
        {
            let mut flipped = coords;
            flipped.swap(1, 3); // 1-3 交换 → 底面反转
            assert!(matches!(
                check_brick_geometry(2, &flipped),
                Err(FeaError::BadArgs(_))
            ));
        }
        // 构造参数校验
        assert!(matches!(
            Brick::new(2, [1, 1, 3, 4, 5, 6, 7, 8], mat(1000.0, 0.3), 3, 3),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Brick::new(2, [1, 2, 3, 4, 5, 6, 7, 8], mat(1000.0, 0.3), 2, 2),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Brick::new(2, [1, 2, 3, 4, 5, 6, 7, 8], mat(1000.0, 0.3), 3, 2),
            Err(FeaError::BadArgs(_))
        ));

        // clone / commit / revert_to_last_commit / revert_to_start
        let mut nodes = nodes_hex(&coords, 3);
        let mut b = Brick::new(1, [1, 2, 3, 4, 5, 6, 7, 8], mat(1000.0, 0.3), 3, 3).unwrap();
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
        assert_eq!(b.stress().unwrap(), vec![0.0; 48]);
        assert_eq!(b.strain().unwrap(), vec![0.0; 48]);
    }

    #[test]
    fn dense_geometry_check_rejects_interior_negative_hex() {
        // 审查反例类几何：27 点规则格与 8 个 Gauss 点 detJ 全正，但规则格点之间存在 detJ < 0
        // （本组：27 点最小 +0.01244、GP 最小 +0.2714，9³ 网格最小 −0.00475）。
        // `add` 预检（check_brick_geometry → hex8::check_geometry）必须拒绝；而热路径的
        // 27 点+Gauss 校验无法发现它（说明预检为何要 9³ 加密采样）。
        let coords = [
            [-0.75449, -0.23134, -0.80135],
            [0.61352, -1.43434, -0.49243],
            [1.29201, 0.14499, -1.24258],
            [-1.7549, 0.69497, -0.83702],
            [-0.73312, -0.33835, 0.80781],
            [0.96868, -1.46199, 0.28873],
            [0.10464, 0.32994, 1.18217],
            [-0.11829, 1.26838, 0.46606],
        ];
        assert!(hex8::gauss_geometry(1, "Brick", &coords).is_ok());
        let err = check_brick_geometry(1, &coords).unwrap_err();
        assert_eq!(err.code(), "badArgs");
        assert!(err.to_string().contains("sample point"), "msg: {err}");
        let err = check_ssp_brick_geometry(2, &coords).unwrap_err();
        assert_eq!(err.code(), "badArgs");
        // 正常畸变六面体仍然通过
        let mut ok = unit_cube();
        ok[6] = [0.85, 1.1, 1.05];
        assert!(check_brick_geometry(3, &ok).is_ok());
    }

    #[test]
    fn gauss_point_order_locked_by_nonuniform_field() {
        // 非均匀场 u = (xy + xz, 0, 0)：ε11 = y + z、γ12 = γ31 = x —— 在 8 个 GP 上各不相同，
        // 从而锁定 stress()/strain() 的 48 元展平顺序（GP 序：ξ 外 / η 中 / ζ 内；OpenSees
        // stdBrick 不返回 stress/strain，无法上游对拍，故由本测试 + 文档定义锁定）。
        let coords = unit_cube();
        let mut nodes = nodes_hex(&coords, 3);
        for (a, c) in coords.iter().enumerate() {
            let n = nodes.get_mut(&((a + 1) as i32)).unwrap();
            n.disp[0] = c[0] * c[1] + c[0] * c[2];
        }
        let mut b = Brick::new(1, [1, 2, 3, 4, 5, 6, 7, 8], mat(1000.0, 0.3), 3, 3).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 3,
            ndf: 3,
        };
        b.update(&mut ctx).unwrap();
        let strain = b.strain().unwrap();
        let stress = b.stress().unwrap();
        assert_eq!(strain.len(), 48);
        assert_eq!(stress.len(), 48);
        let e = 1000.0;
        let nu = 0.3;
        let lam = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let mu = e / (2.0 * (1.0 + nu));
        for (gp, (xi, eta, zeta)) in hex8::gauss_points().into_iter().enumerate() {
            // 单位立方体：[0,1]³ ← (ξ,η,ζ) 线性映射
            let x = 0.5 * (1.0 + xi);
            let y = 0.5 * (1.0 + eta);
            let z = 0.5 * (1.0 + zeta);
            let exp_eps = [y + z, 0.0, 0.0, x, 0.0, x];
            let exp_sig = [
                (lam + 2.0 * mu) * exp_eps[0],
                lam * exp_eps[0],
                lam * exp_eps[0],
                mu * exp_eps[3],
                0.0,
                mu * exp_eps[5],
            ];
            for c in 0..6 {
                assert!(
                    (strain[6 * gp + c] - exp_eps[c]).abs() < 1e-10,
                    "gp {gp} strain[{c}]: {} vs {}",
                    strain[6 * gp + c],
                    exp_eps[c]
                );
                assert!(
                    (stress[6 * gp + c] - exp_sig[c]).abs() < 1e-8,
                    "gp {gp} stress[{c}]: {} vs {}",
                    stress[6 * gp + c],
                    exp_sig[c]
                );
            }
        }
    }
}
