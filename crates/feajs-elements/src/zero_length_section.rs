// SPDX-License-Identifier: MIT OR Apache-2.0
//! `ZeroLengthSection` — 零长度截面单元（2D：要求 `ndm = 2, ndf = 3`）。
//!
//! 两个节点重合（几何长度 0）；基本变形 = 节点位移差在 `(ux, rz)` 上：
//! `[Δux, Δrz] = [u_j − u_i]` → 截面变形 `[ε0, κ]`；截面力 `[N, M]` →
//! 节点力 `[−N, 0, −M, +N, 0, +M]`；切线 `K = Bᵀ k_s B`（`B` 取 (ux, rz) 差）。
//!
//! 与 OpenSees `element zeroLengthSection` 2D 黑盒实测一致（`basicForce` = `[N, M]`，
//! `basicDeformation` = `[Δux, Δrz]`，`force` = 6 维全局节点力）。见 `docs/specs/M2-03-*.md` §3。

use feajs_core::{ElemCtx, Element, FeaError, Matrix, Section2D, StateValue, Tag, Vector};

use crate::state_util::{check_type, read_fixed, read_matrix};

const NDOF: usize = 6;
/// 激活的全局 dof：i 端 ux/rz、j 端 ux/rz。
const IDX_I: [usize; 2] = [0, 2];
const IDX_J: [usize; 2] = [3, 5];

pub struct ZeroLengthSection {
    tag: Tag,
    i: Tag,
    j: Tag,
    section: Box<dyn Section2D>,
    deformation: [f64; 2],
    force: [f64; 2],
    tangent: [[f64; 2]; 2],
    // 最近一次 commit 的快照（revert_to_last_commit 恢复查询缓存）
    c_deformation: [f64; 2],
    c_force: [f64; 2],
    c_tangent: [[f64; 2]; 2],
}

impl ZeroLengthSection {
    /// 截面对象由调用方给出（`Box<dyn Section2D>`）；`i == j` → `badArgs`。
    pub fn new(tag: Tag, i: Tag, j: Tag, section: Box<dyn Section2D>) -> Result<Self, FeaError> {
        if i == j {
            return Err(FeaError::bad_args(format!(
                "ZeroLengthSection {tag}: i and j must be different nodes"
            )));
        }
        Ok(Self {
            tag,
            i,
            j,
            section,
            deformation: [0.0; 2],
            force: [0.0; 2],
            tangent: [[0.0; 2]; 2],
            c_deformation: [0.0; 2],
            c_force: [0.0; 2],
            c_tangent: [[0.0; 2]; 2],
        })
    }

    pub fn deformation(&self) -> [f64; 2] {
        self.deformation
    }

    pub fn force(&self) -> [f64; 2] {
        self.force
    }

    fn require_2d3(&self, ctx: &ElemCtx) -> Result<(), FeaError> {
        if ctx.ndm != 2 || ctx.ndf != 3 {
            return Err(FeaError::bad_args(format!(
                "ZeroLengthSection {}: requires ndm=2, ndf=3 (got ndm={}, ndf={})",
                self.tag, ctx.ndm, ctx.ndf
            )));
        }
        Ok(())
    }

    fn node_disp(&self, ctx: &ElemCtx, tag: Tag) -> Result<[f64; 3], FeaError> {
        let n = ctx
            .nodes
            .get(&tag)
            .ok_or(FeaError::NotFound { kind: "node", tag })?;
        Ok([n.disp[0], n.disp[1], n.disp[2]])
    }
}

impl Clone for ZeroLengthSection {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            i: self.i,
            j: self.j,
            section: self.section.clone_box(),
            deformation: self.deformation,
            force: self.force,
            tangent: self.tangent,
            c_deformation: self.c_deformation,
            c_force: self.c_force,
            c_tangent: self.c_tangent,
        }
    }
}

impl Element for ZeroLengthSection {
    fn type_name(&self) -> &'static str {
        "ZeroLengthSection"
    }

    fn tag(&self) -> Tag {
        self.tag
    }

    fn node_tags(&self) -> Vec<Tag> {
        vec![self.i, self.j]
    }

    fn num_dof(&self) -> usize {
        NDOF
    }

    fn update(&mut self, ctx: &mut ElemCtx) -> Result<(), FeaError> {
        self.require_2d3(ctx)?;
        let ui = self.node_disp(ctx, self.i)?;
        let uj = self.node_disp(ctx, self.j)?;
        let d = [uj[0] - ui[0], uj[2] - ui[2]];
        self.section.set_trial_deformation(d)?;
        self.deformation = d;
        self.force = self.section.force();
        self.tangent = self.section.tangent();
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        self.require_2d3(ctx)?;
        if out.rows() != NDOF || out.cols() != NDOF {
            return Err(FeaError::bad_args(format!(
                "ZeroLengthSection {}: tangent_stiff expects a {NDOF}x{NDOF} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        let k = self.tangent;
        for a in 0..2 {
            for b in 0..2 {
                let v = k[a][b];
                let (gi, gj) = (IDX_I[a], IDX_J[a]);
                let (hi, hj) = (IDX_I[b], IDX_J[b]);
                out[gi][hi] += v;
                out[gi][hj] -= v;
                out[gj][hi] -= v;
                out[gj][hj] += v;
            }
        }
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        self.require_2d3(ctx)?;
        if out.len() != NDOF {
            return Err(FeaError::bad_args(format!(
                "ZeroLengthSection {}: resisting_force expects a vector of len {NDOF}, got {}",
                self.tag,
                out.len()
            )));
        }
        let norm = |v: f64| if v == 0.0 { 0.0 } else { v };
        let [n, m] = self.force;
        out.zero();
        out[0] = norm(-n);
        out[2] = norm(-m);
        out[3] = norm(n);
        out[5] = norm(m);
        Ok(())
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.section.commit_state()?;
        self.c_deformation = self.deformation;
        self.c_force = self.force;
        self.c_tangent = self.tangent;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.section.revert_to_last_commit()?;
        // 恢复最近 commit 的变形/力/切线（不是保留失败 trial 值）
        self.deformation = self.c_deformation;
        self.force = self.c_force;
        self.tangent = self.c_tangent;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.section.revert_to_start()?;
        self.deformation = [0.0; 2];
        self.force = [0.0; 2];
        self.tangent = [[0.0; 2]; 2];
        self.c_deformation = [0.0; 2];
        self.c_force = [0.0; 2];
        self.c_tangent = [[0.0; 2]; 2];
        Ok(())
    }

    fn basic_force(&self) -> Option<Vec<f64>> {
        Some(self.force.to_vec())
    }

    fn basic_deformation(&self) -> Option<Vec<f64>> {
        Some(self.deformation.to_vec())
    }

    fn clone_box(&self) -> Box<dyn Element> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("ZeroLengthSection")),
            ("tag", StateValue::int(self.tag as i64)),
            ("i", StateValue::int(self.i as i64)),
            ("j", StateValue::int(self.j as i64)),
            ("section", self.section.snapshot()?),
            (
                "state",
                StateValue::obj(vec![
                    ("deformation", StateValue::f64s(&self.deformation)),
                    ("force", StateValue::f64s(&self.force)),
                    ("tangent", StateValue::f64_matrix(&self.tangent)),
                    ("cDeformation", StateValue::f64s(&self.c_deformation)),
                    ("cForce", StateValue::f64s(&self.c_force)),
                    ("cTangent", StateValue::f64_matrix(&self.c_tangent)),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "ZeroLengthSection snapshot",
            &["type", "tag", "i", "j", "section", "state"],
        )?;
        let sec = snapshot.req_obj("section")?;
        check_type(sec, self.section.type_name(), "ZeroLengthSection section")?;
        self.section.restore_state(sec)?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "ZeroLengthSection state",
            &[
                "deformation",
                "force",
                "tangent",
                "cDeformation",
                "cForce",
                "cTangent",
            ],
        )?;
        self.deformation =
            read_fixed::<2>(st.req("deformation")?, "ZeroLengthSection deformation")?;
        self.force = read_fixed::<2>(st.req("force")?, "ZeroLengthSection force")?;
        self.tangent = read_matrix::<2, 2>(st.req("tangent")?, "ZeroLengthSection tangent")?;
        self.c_deformation =
            read_fixed::<2>(st.req("cDeformation")?, "ZeroLengthSection cDeformation")?;
        self.c_force = read_fixed::<2>(st.req("cForce")?, "ZeroLengthSection cForce")?;
        self.c_tangent = read_matrix::<2, 2>(st.req("cTangent")?, "ZeroLengthSection cTangent")?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::needless_range_loop)]
    use super::*;
    use feajs_core::Node;
    use feajs_core::NodeMap;
    use feajs_materials::{Elastic, FiberSection2D};

    fn elastic_section() -> FiberSection2D {
        FiberSection2D::new(vec![
            (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
            (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
        ])
        .unwrap()
    }

    fn nodes() -> NodeMap {
        let mut m = NodeMap::default();
        m.insert(1, Node::new(1, vec![0.0, 0.0], 3));
        m.insert(2, Node::new(2, vec![0.0, 0.0], 3));
        m
    }

    #[test]
    fn stiffness_force_and_basic_queries() {
        let mut ns = nodes();
        ns.get_mut(&2).unwrap().disp = vec![0.005, 0.0, 0.01];
        let mut el = ZeroLengthSection::new(1, 1, 2, Box::new(elastic_section())).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut ns,
            ndm: 2,
            ndf: 3,
        };
        el.update(&mut ctx).unwrap();
        // 截面：EA=2000, EI=2000 → N=10, M=20
        assert!((el.force()[0] - 10.0).abs() < 1e-9);
        assert!((el.force()[1] - 20.0).abs() < 1e-9);
        assert_eq!(Element::basic_force(&el), Some(vec![10.0, 20.0]));
        assert_eq!(Element::basic_deformation(&el), Some(vec![0.005, 0.01]));

        let mut k = Matrix::zeros(6, 6);
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        // 激活 dof: 0,2,3,5；k00=2000, k11=2000
        assert!((k[0][0] - 2000.0).abs() < 1e-9);
        assert!((k[0][3] + 2000.0).abs() < 1e-9);
        assert!((k[2][2] - 2000.0).abs() < 1e-9);
        assert!((k[2][5] + 2000.0).abs() < 1e-9);
        assert!((k[3][3] - 2000.0).abs() < 1e-9);
        assert!((k[5][5] - 2000.0).abs() < 1e-9);
        for r in 0..6 {
            for c in [1usize, 4] {
                assert_eq!(k[r][c], 0.0);
                assert_eq!(k[c][r], 0.0);
            }
        }
        let mut f = Vector::zeros(6);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        assert_eq!(
            f.as_slice(),
            &[-10.0, 0.0, -20.0, 10.0, 0.0, 20.0],
            "f = {:?}",
            f.as_slice()
        );
    }

    #[test]
    fn zero_disp_has_no_negative_zero() {
        let mut ns = nodes();
        let mut el = ZeroLengthSection::new(1, 1, 2, Box::new(elastic_section())).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut ns,
            ndm: 2,
            ndf: 3,
        };
        el.update(&mut ctx).unwrap();
        let mut f = Vector::zeros(6);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        for v in f.as_slice() {
            assert_eq!(v.to_bits(), 0.0f64.to_bits());
        }
    }

    #[test]
    fn rejects_wrong_model_and_same_nodes() {
        assert!(matches!(
            ZeroLengthSection::new(1, 1, 1, Box::new(elastic_section())),
            Err(FeaError::BadArgs(_))
        ));
        let mut ns = nodes();
        let mut el = ZeroLengthSection::new(1, 1, 2, Box::new(elastic_section())).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut ns,
            ndm: 2,
            ndf: 2,
        };
        assert!(matches!(el.update(&mut ctx), Err(FeaError::BadArgs(_))));
        let mut k = Matrix::zeros(6, 6);
        assert!(matches!(
            el.tangent_stiff(&mut ctx, &mut k),
            Err(FeaError::BadArgs(_))
        ));
        let mut ns2 = nodes();
        let mut ctx2 = ElemCtx {
            nodes: &mut ns2,
            ndm: 3,
            ndf: 3,
        };
        assert!(matches!(el.update(&mut ctx2), Err(FeaError::BadArgs(_))));
    }

    #[test]
    fn missing_node_is_not_found() {
        let mut ns = NodeMap::default();
        ns.insert(1, Node::new(1, vec![0.0, 0.0], 3));
        let mut el = ZeroLengthSection::new(1, 1, 2, Box::new(elastic_section())).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut ns,
            ndm: 2,
            ndf: 3,
        };
        assert!(matches!(
            el.update(&mut ctx),
            Err(FeaError::NotFound {
                kind: "node",
                tag: 2
            })
        ));
    }
}
