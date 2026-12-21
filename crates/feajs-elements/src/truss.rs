// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Truss` — 2D/3D 线弹性桁架单元（小变形）。
//!
//! 公式出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite
//! Element Analysis*, 4th ed. (2002), §3.2；Bathe, *Finite Element Procedures*
//! (1996), §3.3.2。完整推导与约定见 `docs/specs/M1-01-truss-elastic-static.md`。
//!
//! - `K_e = (EA/L₀) · [C −C; −C C]`，`C = c cᵀ`，`c` = 单位方向向量（i→j）
//! - 轴力 `N = (EA/L₀)·cᵀ(u_j − u_i)`，**受拉为正**
//! - 抗力向量 `K_e d = [−N c; +N c]`

use feajs_core::{ElemCtx, Element, FeaError, Matrix, StateValue, Tag, UniaxialMaterial, Vector};

use crate::state_util::{check_type, read_fixed};

pub struct Truss {
    tag: Tag,
    i: Tag,
    j: Tag,
    a: f64,
    ndm: usize,
    ndf: usize,
    material: Box<dyn UniaxialMaterial>,
    // 质量参数（M3-02）：rho = 质量密度（0 = 无质量），consistent = 一致质量（false = 集中，默认）
    rho: f64,
    consistent: bool,
    // 最近一次 update() 的结果（查询 / 抗力用）
    axial: f64,
    elongation: f64,
    length: f64,
    dir: [f64; 3],
    // 最近一次 commit 的快照（revert_to_last_commit 恢复查询缓存）
    c_axial: f64,
    c_elongation: f64,
    c_length: f64,
    c_dir: [f64; 3],
}

impl Truss {
    /// 构造（校验：`A` 有限且 > 0；`ndm ≤ ndf`；材料由调用方给出）。
    pub fn new(
        tag: Tag,
        i: Tag,
        j: Tag,
        a: f64,
        ndm: usize,
        ndf: usize,
        material: Box<dyn UniaxialMaterial>,
    ) -> Result<Self, FeaError> {
        if !a.is_finite() {
            return Err(FeaError::NonFinite(format!("Truss {tag}: A = {a}")));
        }
        if a <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Truss {tag}: A must be > 0, got {a}"
            )));
        }
        if !(1..=3).contains(&ndm) || !(1..=6).contains(&ndf) {
            return Err(FeaError::bad_args(format!(
                "Truss {tag}: bad ndm={ndm} / ndf={ndf}"
            )));
        }
        if ndf < ndm {
            return Err(FeaError::bad_args(format!(
                "Truss {tag}: ndf ({ndf}) must be >= ndm ({ndm})"
            )));
        }
        Ok(Self {
            tag,
            i,
            j,
            a,
            ndm,
            ndf,
            material,
            rho: 0.0,
            consistent: false,
            axial: 0.0,
            elongation: 0.0,
            length: 0.0,
            dir: [0.0; 3],
            c_axial: 0.0,
            c_elongation: 0.0,
            c_length: 0.0,
            c_dir: [0.0; 3],
        })
    }

    pub fn material(&self) -> &dyn UniaxialMaterial {
        self.material.as_ref()
    }

    /// 设质量参数（M3-02）：`rho` = **质量密度**（每单位体积，有限、`≥ 0`；`0` = 无质量；`m = rho·A·L`），
    /// `consistent` = 一致质量（`false` = 集中，默认）。质量分布形状（集中：每节点每平动 dof `m/2`、各向同性；
    /// 一致：`m/6·[[2I,I],[I,2I]]`）与 OpenSees 3.8 实测一致；但注意 **OpenSees 的 `-rho` 是单位长度质量**
    /// （`m_os = rho_os·L`，与 A 无关）→ 等价换算 `rho_os = rho·A`。
    pub fn with_mass(mut self, rho: f64, consistent: bool) -> Result<Self, FeaError> {
        if !rho.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "Truss {}: rho = {rho}",
                self.tag
            )));
        }
        if rho < 0.0 {
            return Err(FeaError::bad_args(format!(
                "Truss {}: rho must be >= 0, got {rho}",
                self.tag
            )));
        }
        self.rho = rho;
        self.consistent = consistent;
        Ok(self)
    }

    /// 质量密度（M3-02；0 = 无质量）。
    pub fn rho(&self) -> f64 {
        self.rho
    }

    /// 是否一致质量（false = 集中）。
    pub fn consistent(&self) -> bool {
        self.consistent
    }

    /// 当前长度 L₀（update 之后有效）。
    pub fn length(&self) -> f64 {
        self.length
    }

    /// 当前伸长 δ（update 之后有效）。
    pub fn elongation(&self) -> f64 {
        self.elongation
    }

    /// 几何：`(L₀, c)`，`c` 为 i→j 单位方向（长度 ndm 有效）。
    fn geometry(&self, ctx: &ElemCtx) -> Result<(f64, [f64; 3]), FeaError> {
        let ni = ctx.nodes.get(&self.i).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.i,
        })?;
        let nj = ctx.nodes.get(&self.j).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.j,
        })?;
        let mut d = [0.0f64; 3];
        let mut l2 = 0.0;
        for k in 0..self.ndm {
            d[k] = nj.coords[k] - ni.coords[k];
            l2 += d[k] * d[k];
        }
        let l = l2.sqrt();
        if l <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Truss {}: zero length (nodes {} and {} at the same point)",
                self.tag, self.i, self.j
            )));
        }
        let mut c = [0.0f64; 3];
        for k in 0..self.ndm {
            c[k] = d[k] / l;
        }
        Ok((l, c))
    }
}

impl Clone for Truss {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            i: self.i,
            j: self.j,
            a: self.a,
            ndm: self.ndm,
            ndf: self.ndf,
            material: self.material.clone_box(),
            rho: self.rho,
            consistent: self.consistent,
            axial: self.axial,
            elongation: self.elongation,
            length: self.length,
            dir: self.dir,
            c_axial: self.c_axial,
            c_elongation: self.c_elongation,
            c_length: self.c_length,
            c_dir: self.c_dir,
        }
    }
}

impl Element for Truss {
    fn type_name(&self) -> &'static str {
        "Truss"
    }

    fn tag(&self) -> Tag {
        self.tag
    }

    fn node_tags(&self) -> Vec<Tag> {
        vec![self.i, self.j]
    }

    fn num_dof(&self) -> usize {
        2 * self.ndf
    }

    fn update(&mut self, ctx: &mut ElemCtx) -> Result<(), FeaError> {
        // M3-08：一次查表取两节点（几何 + 位移），取代 geometry + node_disp 各两次 get
        let ni = ctx.nodes.get(&self.i).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.i,
        })?;
        let nj = ctx.nodes.get(&self.j).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.j,
        })?;
        let mut d = [0.0f64; 3];
        let mut l2 = 0.0;
        for k in 0..self.ndm {
            d[k] = nj.coords[k] - ni.coords[k];
            l2 += d[k] * d[k];
        }
        let l = l2.sqrt();
        if l <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Truss {}: zero length (nodes {} and {} at the same point)",
                self.tag, self.i, self.j
            )));
        }
        let mut c = [0.0f64; 3];
        for k in 0..self.ndm {
            c[k] = d[k] / l;
        }
        let mut delta = 0.0;
        for k in 0..self.ndm {
            delta += c[k] * (nj.disp[k] - ni.disp[k]);
        }
        self.length = l;
        self.dir = c;
        self.elongation = delta;
        self.material.set_trial_strain(delta / l, 0.0)?;
        self.axial = self.material.stress() * self.a;
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        // update 之后直接复用缓存的 (L₀, c)（M3-04：省 2 次节点查找）；未 update 过则现算
        let (l, c) = if self.length > 0.0 {
            (self.length, self.dir)
        } else {
            self.geometry(ctx)?
        };
        let ndof = self.num_dof();
        if out.rows() != ndof || out.cols() != ndof {
            return Err(FeaError::bad_args(format!(
                "Truss {}: tangent_stiff expects a {ndof}x{ndof} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        let k_axial = self.material.tangent() * self.a / l;
        for p in 0..self.ndm {
            for q in 0..self.ndm {
                let k = k_axial * c[p] * c[q];
                out[p][q] += k;
                out[p][self.ndf + q] -= k;
                out[self.ndf + p][q] -= k;
                out[self.ndf + p][self.ndf + q] += k;
            }
        }
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        // 同上：复用 update 缓存的 c（未 update 过则现算）
        let c = if self.length > 0.0 {
            self.dir
        } else {
            self.geometry(ctx)?.1
        };
        let ndof = self.num_dof();
        if out.len() != ndof {
            return Err(FeaError::bad_args(format!(
                "Truss {}: resisting_force expects a vector of len {ndof}, got {}",
                self.tag,
                out.len()
            )));
        }
        out.zero();
        let n = self.axial;
        for k in 0..self.ndm {
            // 归一化 -0.0 → 0.0（避免 JS 端显示 "-0"）
            let fi = -n * c[k];
            let fj = n * c[k];
            out[k] = if fi == 0.0 { 0.0 } else { fi };
            out[self.ndf + k] = if fj == 0.0 { 0.0 } else { fj };
        }
        Ok(())
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.material.commit_state()?;
        self.c_axial = self.axial;
        self.c_elongation = self.elongation;
        self.c_length = self.length;
        self.c_dir = self.dir;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.material.revert_to_last_commit()?;
        self.axial = self.c_axial;
        self.elongation = self.c_elongation;
        // 查询缓存（length/dir）同样回滚：冷启动失败回滚后 toJSON() 逐位不变
        self.length = self.c_length;
        self.dir = self.c_dir;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.material.revert_to_start()?;
        self.axial = 0.0;
        self.elongation = 0.0;
        self.c_axial = 0.0;
        self.c_elongation = 0.0;
        self.length = 0.0;
        self.dir = [0.0; 3];
        self.c_length = 0.0;
        self.c_dir = [0.0; 3];
        Ok(())
    }

    fn axial_force(&self) -> Option<f64> {
        Some(self.axial)
    }

    fn has_mass(&self) -> bool {
        self.rho > 0.0
    }

    fn mass_matrix(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        let ndof = self.num_dof();
        if out.rows() != ndof || out.cols() != ndof {
            return Err(FeaError::bad_args(format!(
                "Truss {}: mass_matrix expects a {ndof}x{ndof} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        if self.rho <= 0.0 {
            return Ok(());
        }
        let (l, _c) = self.geometry(ctx)?;
        let m = self.rho * self.a * l;
        if self.consistent {
            // 一致质量（OpenSees 3.8 `-cMass 1` 实测：各向同性 m/6·[[2I, I],[I, 2I]]）
            for d in 0..self.ndm {
                let gj = self.ndf + d;
                out[d][d] += m / 3.0;
                out[gj][gj] += m / 3.0;
                out[d][gj] += m / 6.0;
                out[gj][d] += m / 6.0;
            }
        } else {
            // 集中质量（OpenSees 3.8 `-rho` 实测）：每节点每个平动 dof m/2
            for d in 0..self.ndm {
                out[d][d] += m / 2.0;
                out[self.ndf + d][self.ndf + d] += m / 2.0;
            }
        }
        Ok(())
    }

    fn clone_box(&self) -> Box<dyn Element> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("Truss")),
            ("tag", StateValue::int(self.tag as i64)),
            ("i", StateValue::int(self.i as i64)),
            ("j", StateValue::int(self.j as i64)),
            ("A", StateValue::num(self.a)),
            ("rho", StateValue::num(self.rho)),
            ("consistent", StateValue::bool(self.consistent)),
            ("material", self.material.snapshot()?),
            (
                "state",
                StateValue::obj(vec![
                    ("axial", StateValue::num(self.axial)),
                    ("elongation", StateValue::num(self.elongation)),
                    ("length", StateValue::num(self.length)),
                    ("dir", StateValue::f64s(&self.dir)),
                    ("cAxial", StateValue::num(self.c_axial)),
                    ("cElongation", StateValue::num(self.c_elongation)),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "Truss snapshot",
            &[
                "type",
                "tag",
                "i",
                "j",
                "A",
                "rho",
                "consistent",
                "material",
                "state",
            ],
        )?;
        let mat = snapshot.req_obj("material")?;
        check_type(mat, self.material.type_name(), "Truss material")?;
        self.material.restore_state(mat)?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "Truss state",
            &[
                "axial",
                "elongation",
                "length",
                "dir",
                "cAxial",
                "cElongation",
            ],
        )?;
        self.axial = st.req_f64("axial")?;
        self.elongation = st.req_f64("elongation")?;
        self.length = st.req_f64("length")?;
        self.dir = read_fixed::<3>(st.req("dir")?, "Truss dir")?;
        self.c_axial = st.req_f64("cAxial")?;
        self.c_elongation = st.req_f64("cElongation")?;
        // 快照保存的 length/dir 为当前查询缓存（通常即 committed 状态）；恢复后作为回滚目标。
        self.c_length = self.length;
        self.c_dir = self.dir;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::needless_range_loop)]
    use super::*;
    use feajs_core::Node;
    use feajs_core::NodeMap;
    use feajs_materials::Elastic;

    fn nodes2d() -> NodeMap {
        let mut m = NodeMap::default();
        m.insert(1, Node::new(1, vec![0.0, 0.0], 2));
        m.insert(2, Node::new(2, vec![3.0, 4.0], 2));
        m
    }

    fn truss_2d() -> Truss {
        let mat = Elastic::new(1000.0).unwrap();
        Truss::new(1, 1, 2, 2.0, 2, 2, Box::new(mat)).unwrap()
    }

    #[test]
    fn stiffness_2d_matches_closed_form() {
        // L = 5, c = (0.6, 0.8), EA/L = 1000·2/5 = 400
        // C = [[0.36,0.48],[0.48,0.64]] → k = 400·C
        let mut nodes = nodes2d();
        let mut t = truss_2d();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 2,
            ndf: 2,
        };
        let mut k = Matrix::zeros(4, 4);
        t.tangent_stiff(&mut ctx, &mut k).unwrap();
        let expect = [
            [144.0, 192.0, -144.0, -192.0],
            [192.0, 256.0, -192.0, -256.0],
            [-144.0, -192.0, 144.0, 192.0],
            [-192.0, -256.0, 192.0, 256.0],
        ];
        for i in 0..4 {
            for j in 0..4 {
                assert!((k[i][j] - expect[i][j]).abs() < 1e-12, "k[{i}][{j}]");
            }
        }
        // symmetric
        for i in 0..4 {
            for j in 0..4 {
                assert!((k[i][j] - k[j][i]).abs() < 1e-12);
            }
        }
        // rigid translation is a null vector
        let rigid = Vector::from_vec(vec![1.0, 1.0, 1.0, 1.0]);
        let z = k.mul_vec(&rigid).unwrap();
        assert!(z.as_slice().iter().all(|v| v.abs() < 1e-9));
    }

    #[test]
    fn zero_length_is_rejected() {
        let mut nodes = NodeMap::default();
        nodes.insert(1, Node::new(1, vec![1.0, 1.0], 2));
        nodes.insert(2, Node::new(2, vec![1.0, 1.0], 2));
        let mat = Elastic::new(1000.0).unwrap();
        let mut t = Truss::new(1, 1, 2, 1.0, 2, 2, Box::new(mat)).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 2,
            ndf: 2,
        };
        assert!(matches!(t.update(&mut ctx), Err(FeaError::BadArgs(_))));
        let mut k = Matrix::zeros(4, 4);
        assert!(matches!(
            t.tangent_stiff(&mut ctx, &mut k),
            Err(FeaError::BadArgs(_))
        ));
    }

    #[test]
    fn missing_node_is_not_found() {
        let mut nodes = NodeMap::default();
        nodes.insert(1, Node::new(1, vec![0.0, 0.0], 2));
        let mat = Elastic::new(1000.0).unwrap();
        let mut t = Truss::new(7, 1, 2, 1.0, 2, 2, Box::new(mat)).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 2,
            ndf: 2,
        };
        assert!(matches!(
            t.update(&mut ctx),
            Err(FeaError::NotFound {
                kind: "node",
                tag: 2
            })
        ));
    }

    #[test]
    fn axial_force_tension_positive_3d() {
        // 3D bar along z, L = 2, A = 1, E = 200 → EA/L = 100
        let mut nodes = NodeMap::default();
        nodes.insert(1, Node::new(1, vec![0.0, 0.0, 0.0], 3));
        nodes.insert(2, Node::new(2, vec![0.0, 0.0, 2.0], 3));
        nodes.get_mut(&2).unwrap().disp[2] = 0.01; // uz = 0.01 → δ = 0.01
        let mat = Elastic::new(200.0).unwrap();
        let mut t = Truss::new(1, 1, 2, 1.0, 3, 3, Box::new(mat)).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 3,
            ndf: 3,
        };
        t.update(&mut ctx).unwrap();
        assert!((t.length() - 2.0).abs() < 1e-15);
        assert!((t.elongation() - 0.01).abs() < 1e-15);
        assert!((t.axial_force().unwrap() - 1.0).abs() < 1e-12); // N = EA·ε = 200·0.005

        // K: only z translational dofs non-zero
        let mut k = Matrix::zeros(6, 6);
        t.tangent_stiff(&mut ctx, &mut k).unwrap();
        assert!((k[2][2] - 100.0).abs() < 1e-12);
        assert!((k[2][5] + 100.0).abs() < 1e-12);
        assert!((k[5][5] - 100.0).abs() < 1e-12);
        for i in 0..6 {
            for j in 0..6 {
                if i != 2 && i != 5 {
                    assert_eq!(k[i][j], 0.0);
                }
                if j != 2 && j != 5 {
                    assert_eq!(k[i][j], 0.0);
                }
            }
        }
        // resisting force = [-N c; +N c] = [0,0,-1, 0,0,1]
        let mut f = Vector::zeros(6);
        t.resisting_force(&mut ctx, &mut f).unwrap();
        assert!((f[2] + 1.0).abs() < 1e-12);
        assert!((f[5] - 1.0).abs() < 1e-12);
    }

    #[test]
    fn tangent_is_consistent_with_resisting_force_fd() {
        // finite-difference check: (f(d + h e_k) − f(d)) / h ≈ K e_k
        let mut nodes = nodes2d();
        nodes.get_mut(&1).unwrap().disp = vec![0.02, -0.01];
        nodes.get_mut(&2).unwrap().disp = vec![0.05, 0.03];
        let mat = Elastic::new(2500.0).unwrap();
        let mut t = Truss::new(1, 1, 2, 3.0, 2, 2, Box::new(mat)).unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut nodes,
            ndm: 2,
            ndf: 2,
        };

        t.update(&mut ctx).unwrap();
        let mut k = Matrix::zeros(4, 4);
        t.tangent_stiff(&mut ctx, &mut k).unwrap();
        let mut f0 = Vector::zeros(4);
        t.resisting_force(&mut ctx, &mut f0).unwrap();

        let h = 1e-7;
        let disp0: Vec<f64> = ctx.nodes[&1].disp.clone();
        let disp1: Vec<f64> = ctx.nodes[&2].disp.clone();
        for col in 0..4 {
            // perturb node/dof
            if col < 2 {
                ctx.nodes.get_mut(&1).unwrap().disp[col] += h;
            } else {
                ctx.nodes.get_mut(&2).unwrap().disp[col - 2] += h;
            }
            t.update(&mut ctx).unwrap();
            let mut f1 = Vector::zeros(4);
            t.resisting_force(&mut ctx, &mut f1).unwrap();
            for row in 0..4 {
                let fd = (f1[row] - f0[row]) / h;
                assert!(
                    (fd - k[row][col]).abs() < 1e-6,
                    "K[{row}][{col}] = {} but fd = {fd}",
                    k[row][col]
                );
            }
            ctx.nodes.get_mut(&1).unwrap().disp.copy_from_slice(&disp0);
            ctx.nodes.get_mut(&2).unwrap().disp.copy_from_slice(&disp1);
            t.update(&mut ctx).unwrap();
        }
    }

    #[test]
    fn constructor_rejects_bad_area() {
        let mat = Elastic::new(1000.0).unwrap();
        assert!(matches!(
            Truss::new(1, 1, 2, 0.0, 2, 2, mat.clone_box()),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Truss::new(1, 1, 2, f64::NAN, 2, 2, mat.clone_box()),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            Truss::new(1, 1, 2, 1.0, 3, 2, Box::new(mat)),
            Err(FeaError::BadArgs(_))
        ));
    }
}
