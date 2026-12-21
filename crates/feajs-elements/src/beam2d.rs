// SPDX-License-Identifier: MIT OR Apache-2.0
//! `ElasticBeamColumn2D` — 2D 弹性 Euler–Bernoulli 梁柱单元（`Linear2D` 线性几何变换）。
//!
//! 公式出处：Cook, Malkus, Plesha & Witt, *Concepts and Applications of Finite Element
//! Analysis*, 4th ed. (2002), Ch. 3；Przemieniecki, *Theory of Matrix Structural Analysis*
//! (1968), Ch. 6；McGuire, Gallagher & Ziemian, *Matrix Structural Analysis*, 2nd ed.
//! (2000), Ch. 3 & 6。完整约定见 `docs/specs/M2-01-elastic-beam-2d.md`。
//!
//! - 局部 dof：`[u_i', v_i', θ_i, u_j', v_j', θ_j]`；全局 dof：`[u_x, u_y, θ_z] × 2`
//! - `T`：`u_local = T u_global`（`c = dx/L`, `s = dy/L`）
//! - `k_l`：Euler–Bernoulli 6×6；`K_g = Tᵀ k_l T`；抗力 `f_g = K_g d`
//! - 基本系统：`q = [δ, θ_i', θ_j']`（`δ = u_j' − u_i'`，`ψ = (v_j' − v_i')/L`，`θ' = θ − ψ`）
//!   `Q = [N, M_i, M_j] = k_b q`

use feajs_core::{ElemCtx, Element, FeaError, Matrix, StateValue, Tag, Vector};

use crate::state_util::read_fixed;

const NDOF: usize = 6;

pub struct ElasticBeamColumn2D {
    tag: Tag,
    i: Tag,
    j: Tag,
    a: f64,
    e: f64,
    iz: f64,
    pdelta: bool,
    // 质量参数（M3-02）：rho = 质量密度（0 = 无质量），consistent = 一致质量（false = 集中，默认）
    rho: f64,
    consistent: bool,
    // update() 缓存（查询 / 抗力 / 切线用）
    length: f64,
    dir_c: f64,
    dir_s: f64,
    basic_deformation: [f64; 3],
    basic_force: [f64; 3],
    force_global: [f64; NDOF],
    // 最近一次 commit 的快照（revert_to_last_commit 恢复查询缓存）
    c_basic_deformation: [f64; 3],
    c_basic_force: [f64; 3],
    c_force_global: [f64; NDOF],
}

/// `u_local = T d`
fn to_local(c: f64, s: f64, d: &[f64; NDOF]) -> [f64; NDOF] {
    [
        c * d[0] + s * d[1],
        -s * d[0] + c * d[1],
        d[2],
        c * d[3] + s * d[4],
        -s * d[3] + c * d[4],
        d[5],
    ]
}

/// `f_global = Tᵀ f_local`
fn to_global(c: f64, s: f64, f: &[f64; NDOF]) -> [f64; NDOF] {
    [
        c * f[0] - s * f[1],
        s * f[0] + c * f[1],
        f[2],
        c * f[3] - s * f[4],
        s * f[3] + c * f[4],
        f[5],
    ]
}

impl ElasticBeamColumn2D {
    /// 构造（校验：`A, E, I` 有限且 > 0）。
    pub fn new(tag: Tag, i: Tag, j: Tag, a: f64, e: f64, iz: f64) -> Result<Self, FeaError> {
        for (name, v) in [("A", a), ("E", e), ("I", iz)] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "ElasticBeamColumn2D {tag}: {name} = {v}"
                )));
            }
            if v <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "ElasticBeamColumn2D {tag}: {name} must be > 0, got {v}"
                )));
            }
        }
        Ok(Self {
            tag,
            i,
            j,
            a,
            e,
            iz,
            pdelta: false,
            rho: 0.0,
            consistent: false,
            length: 0.0,
            dir_c: 0.0,
            dir_s: 0.0,
            basic_deformation: [0.0; 3],
            basic_force: [0.0; 3],
            force_global: [0.0; NDOF],
            c_basic_deformation: [0.0; 3],
            c_basic_force: [0.0; 3],
            c_force_global: [0.0; NDOF],
        })
    }

    fn require_frame(&self, ctx: &ElemCtx) -> Result<(), FeaError> {
        if ctx.ndm != 2 || ctx.ndf != 3 {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn2D {}: requires ndm=2, ndf=3 (got ndm={}, ndf={})",
                self.tag, ctx.ndm, ctx.ndf
            )));
        }
        Ok(())
    }

    /// 几何：`(L, c, s)`；零长度 → `badArgs`。
    fn geometry(&self, ctx: &ElemCtx) -> Result<(f64, f64, f64), FeaError> {
        let ni = ctx.nodes.get(&self.i).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.i,
        })?;
        let nj = ctx.nodes.get(&self.j).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.j,
        })?;
        let dx = nj.coords[0] - ni.coords[0];
        let dy = nj.coords[1] - ni.coords[1];
        let l = (dx * dx + dy * dy).sqrt();
        if l <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn2D {}: zero length (nodes {} and {} at the same point)",
                self.tag, self.i, self.j
            )));
        }
        Ok((l, dx / l, dy / l))
    }

    /// 局部刚度 `k_l`（6×6，Euler–Bernoulli）。
    fn k_local(&self, l: f64) -> [[f64; NDOF]; NDOF] {
        let ea = self.e * self.a;
        let ei = self.e * self.iz;
        let a1 = ea / l;
        let a2 = 12.0 * ei / (l * l * l);
        let a3 = 6.0 * ei / (l * l);
        let a4 = 4.0 * ei / l;
        let a5 = 2.0 * ei / l;
        [
            [a1, 0.0, 0.0, -a1, 0.0, 0.0],
            [0.0, a2, a3, 0.0, -a2, a3],
            [0.0, a3, a4, 0.0, -a3, a5],
            [-a1, 0.0, 0.0, a1, 0.0, 0.0],
            [0.0, -a2, -a3, 0.0, a2, -a3],
            [0.0, a3, a5, 0.0, -a3, a4],
        ]
    }

    /// `PDelta2D` 几何变换（P-Δ：轴向力 N 经相对横向位移 Δ 的几何刚度项，M2-05b）。
    pub fn with_pdelta(mut self, pdelta: bool) -> Self {
        self.pdelta = pdelta;
        self
    }

    /// 质量参数（M3-02）：`rho` = **质量密度**（每单位体积，有限、`≥ 0`；`0` = 无质量；`m = rho·A·L`），
    /// `consistent` = 一致质量（`false` = 集中，默认）。分布形状（集中：平动 `m/2`、转动 0；一致：Euler–Bernoulli
    /// `m/420·[…]`、`m/6·[[2,1],[1,2]]` 轴向）与 OpenSees 3.8 实测一致；但 **OpenSees `-mass` 是单位长度质量**
    /// （`m_os = rho_os·L`）→ 等价换算 `rho_os = rho·A`。
    pub fn with_mass(mut self, rho: f64, consistent: bool) -> Result<Self, FeaError> {
        if !rho.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "ElasticBeamColumn2D {}: rho = {rho}",
                self.tag
            )));
        }
        if rho < 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn2D {}: rho must be >= 0, got {rho}",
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

    /// 当前基本变形 `[δ, θ_i', θ_j']`（最近一次 `update()` 之后有效）。
    pub fn basic_deformation(&self) -> [f64; 3] {
        self.basic_deformation
    }

    /// 当前基本力 `[N, M_i, M_j]`（最近一次 `update()` 之后有效）。
    pub fn basic_force(&self) -> [f64; 3] {
        self.basic_force
    }
}

impl Clone for ElasticBeamColumn2D {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            i: self.i,
            j: self.j,
            a: self.a,
            e: self.e,
            iz: self.iz,
            pdelta: self.pdelta,
            rho: self.rho,
            consistent: self.consistent,
            length: self.length,
            dir_c: self.dir_c,
            dir_s: self.dir_s,
            basic_deformation: self.basic_deformation,
            basic_force: self.basic_force,
            force_global: self.force_global,
            c_basic_deformation: self.c_basic_deformation,
            c_basic_force: self.c_basic_force,
            c_force_global: self.c_force_global,
        }
    }
}

impl Element for ElasticBeamColumn2D {
    fn type_name(&self) -> &'static str {
        "ElasticBeamColumn2D"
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
        self.require_frame(ctx)?;
        // M3-08：一次查表取两节点（几何 + 位移），并缓存 (l, c, s) 供 tangent_stiff 复用
        let ni = ctx.nodes.get(&self.i).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.i,
        })?;
        let nj = ctx.nodes.get(&self.j).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.j,
        })?;
        let dx = nj.coords[0] - ni.coords[0];
        let dy = nj.coords[1] - ni.coords[1];
        let l = (dx * dx + dy * dy).sqrt();
        if l <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn2D {}: zero length (nodes {} and {} at the same point)",
                self.tag, self.i, self.j
            )));
        }
        let c = dx / l;
        let s = dy / l;
        self.length = l;
        self.dir_c = c;
        self.dir_s = s;
        let d = [
            ni.disp[0], ni.disp[1], ni.disp[2], nj.disp[0], nj.disp[1], nj.disp[2],
        ];
        let ul = to_local(c, s, &d);

        let delta = ul[3] - ul[0];
        let psi = (ul[4] - ul[1]) / l;
        let ti = ul[2] - psi;
        let tj = ul[5] - psi;
        let ea_l = self.e * self.a / l;
        let ei_l = self.e * self.iz / l;
        let n = ea_l * delta;
        let mi = 2.0 * ei_l * (2.0 * ti + tj);
        let mj = 2.0 * ei_l * (ti + 2.0 * tj);
        self.basic_deformation = [delta, ti, tj];
        self.basic_force = [n, mi, mj];

        // f_g = Tᵀ k_l u_l
        let k = self.k_local(l);
        let mut fl = [0.0f64; NDOF];
        for r in 0..NDOF {
            let mut sum = 0.0;
            for p in 0..NDOF {
                sum += k[r][p] * ul[p];
            }
            fl[r] = sum;
        }
        self.force_global = to_global(c, s, &fl);
        if self.pdelta {
            // P-Δ：拉力为正的轴力 N；h·d = 局部横向相对位移 Δ = v_j' − v_i'
            let h = [s, -c, 0.0, -s, c, 0.0];
            let delta_v = ul[4] - ul[1];
            let nd_l = self.basic_force[0] / l;
            for (a, ha) in h.iter().enumerate() {
                self.force_global[a] += nd_l * delta_v * ha;
            }
        }
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        self.require_frame(ctx)?;
        // update 之后复用缓存的 (l, c, s)（M3-08：省 2 次节点查找）；未 update 过则现算
        let (l, c, s) = if self.length > 0.0 {
            (self.length, self.dir_c, self.dir_s)
        } else {
            self.geometry(ctx)?
        };
        if out.rows() != NDOF || out.cols() != NDOF {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn2D {}: tangent_stiff expects a {NDOF}x{NDOF} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        let k = self.k_local(l);
        // kt = k · T；K_g = Tᵀ · kt（M3-08：按 T 的稀疏结构只累加非零列/行项，
        // 求和顺序与原 6×6 全乘（p = 0..6，跳过 0 项）逐位一致）
        let mut kt = [[0.0f64; NDOF]; NDOF];
        for a in 0..NDOF {
            let row = &k[a];
            let mut s0 = 0.0;
            s0 += row[0] * c;
            s0 += row[1] * (-s);
            let mut s1 = 0.0;
            s1 += row[0] * s;
            s1 += row[1] * c;
            let mut s2 = 0.0;
            s2 += row[2] * 1.0;
            let mut s3 = 0.0;
            s3 += row[3] * c;
            s3 += row[4] * (-s);
            let mut s4 = 0.0;
            s4 += row[3] * s;
            s4 += row[4] * c;
            let mut s5 = 0.0;
            s5 += row[5] * 1.0;
            kt[a] = [s0, s1, s2, s3, s4, s5];
        }
        out.zero();
        for b in 0..NDOF {
            let mut s0 = 0.0;
            s0 += c * kt[0][b];
            s0 += (-s) * kt[1][b];
            let mut s1 = 0.0;
            s1 += s * kt[0][b];
            s1 += c * kt[1][b];
            let mut s2 = 0.0;
            s2 += 1.0 * kt[2][b];
            let mut s3 = 0.0;
            s3 += c * kt[3][b];
            s3 += (-s) * kt[4][b];
            let mut s4 = 0.0;
            s4 += s * kt[3][b];
            s4 += c * kt[4][b];
            let mut s5 = 0.0;
            s5 += 1.0 * kt[5][b];
            out[0][b] = s0;
            out[1][b] = s1;
            out[2][b] = s2;
            out[3][b] = s3;
            out[4][b] = s4;
            out[5][b] = s5;
        }
        if self.pdelta {
            let h = [s, -c, 0.0, -s, c, 0.0];
            let nd_l = self.basic_force[0] / l;
            for a in 0..NDOF {
                for b in 0..NDOF {
                    out[a][b] += nd_l * h[a] * h[b];
                }
            }
        }
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        self.require_frame(ctx)?;
        if out.len() != NDOF {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn2D {}: resisting_force expects a vector of len {NDOF}, got {}",
                self.tag,
                out.len()
            )));
        }
        out.zero();
        for k in 0..NDOF {
            // 归一化 -0.0 → 0.0
            let v = self.force_global[k];
            out[k] = if v == 0.0 { 0.0 } else { v };
        }
        Ok(())
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.c_basic_deformation = self.basic_deformation;
        self.c_basic_force = self.basic_force;
        self.c_force_global = self.force_global;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.basic_deformation = self.c_basic_deformation;
        self.basic_force = self.c_basic_force;
        self.force_global = self.c_force_global;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.basic_deformation = [0.0; 3];
        self.basic_force = [0.0; 3];
        self.force_global = [0.0; NDOF];
        self.c_basic_deformation = [0.0; 3];
        self.c_basic_force = [0.0; 3];
        self.c_force_global = [0.0; NDOF];
        Ok(())
    }

    fn axial_force(&self) -> Option<f64> {
        Some(self.basic_force[0])
    }

    fn basic_force(&self) -> Option<Vec<f64>> {
        Some(self.basic_force.to_vec())
    }

    fn basic_deformation(&self) -> Option<Vec<f64>> {
        Some(self.basic_deformation.to_vec())
    }

    fn has_mass(&self) -> bool {
        self.rho > 0.0
    }

    #[allow(clippy::needless_range_loop)]
    fn mass_matrix(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        if out.rows() != NDOF || out.cols() != NDOF {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn2D {}: mass_matrix expects a {NDOF}x{NDOF} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        if self.rho <= 0.0 {
            return Ok(());
        }
        self.require_frame(ctx)?;
        let (l, c, s) = self.geometry(ctx)?;
        let m = self.rho * self.a * l;
        let ml = crate::mass2d::local_mass_2d(l, m, self.consistent);
        let mg = crate::mass2d::global_mass_2d(c, s, &ml);
        for r in 0..NDOF {
            for k in 0..NDOF {
                out[r][k] = mg[r][k];
            }
        }
        Ok(())
    }

    fn clone_box(&self) -> Box<dyn Element> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("ElasticBeamColumn2D")),
            ("tag", StateValue::int(self.tag as i64)),
            ("i", StateValue::int(self.i as i64)),
            ("j", StateValue::int(self.j as i64)),
            ("A", StateValue::num(self.a)),
            ("E", StateValue::num(self.e)),
            ("I", StateValue::num(self.iz)),
            ("pdelta", StateValue::bool(self.pdelta)),
            ("rho", StateValue::num(self.rho)),
            ("consistent", StateValue::bool(self.consistent)),
            (
                "state",
                StateValue::obj(vec![
                    ("length", StateValue::num(self.length)),
                    ("dirC", StateValue::num(self.dir_c)),
                    ("dirS", StateValue::num(self.dir_s)),
                    (
                        "basicDeformation",
                        StateValue::f64s(&self.basic_deformation),
                    ),
                    ("basicForce", StateValue::f64s(&self.basic_force)),
                    ("forceGlobal", StateValue::f64s(&self.force_global)),
                    (
                        "cBasicDeformation",
                        StateValue::f64s(&self.c_basic_deformation),
                    ),
                    ("cBasicForce", StateValue::f64s(&self.c_basic_force)),
                    ("cForceGlobal", StateValue::f64s(&self.c_force_global)),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "ElasticBeamColumn2D snapshot",
            &[
                "type",
                "tag",
                "i",
                "j",
                "A",
                "E",
                "I",
                "pdelta",
                "rho",
                "consistent",
                "state",
            ],
        )?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "ElasticBeamColumn2D state",
            &[
                "length",
                "dirC",
                "dirS",
                "basicDeformation",
                "basicForce",
                "forceGlobal",
                "cBasicDeformation",
                "cBasicForce",
                "cForceGlobal",
            ],
        )?;
        self.length = st.req_f64("length")?;
        self.dir_c = st.req_f64("dirC")?;
        self.dir_s = st.req_f64("dirS")?;
        self.basic_deformation = read_fixed::<3>(
            st.req("basicDeformation")?,
            "ElasticBeamColumn2D basicDeformation",
        )?;
        self.basic_force =
            read_fixed::<3>(st.req("basicForce")?, "ElasticBeamColumn2D basicForce")?;
        self.force_global =
            read_fixed::<NDOF>(st.req("forceGlobal")?, "ElasticBeamColumn2D forceGlobal")?;
        self.c_basic_deformation = read_fixed::<3>(
            st.req("cBasicDeformation")?,
            "ElasticBeamColumn2D cBasicDeformation",
        )?;
        self.c_basic_force =
            read_fixed::<3>(st.req("cBasicForce")?, "ElasticBeamColumn2D cBasicForce")?;
        self.c_force_global =
            read_fixed::<NDOF>(st.req("cForceGlobal")?, "ElasticBeamColumn2D cForceGlobal")?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::needless_range_loop)]
    use super::*;
    use feajs_core::Node;
    use feajs_core::NodeMap;

    fn nodes(x2: f64, y2: f64) -> NodeMap {
        let mut m = NodeMap::default();
        m.insert(1, Node::new(1, vec![0.0, 0.0], 3));
        m.insert(2, Node::new(2, vec![x2, y2], 3));
        m
    }

    fn beam_2d() -> ElasticBeamColumn2D {
        // 水平悬臂 golden A：A=10, E=30000, I=100, L=120
        ElasticBeamColumn2D::new(1, 1, 2, 10.0, 30000.0, 100.0).unwrap()
    }

    fn ctx_of(m: &mut NodeMap) -> ElemCtx<'_> {
        ElemCtx {
            nodes: m,
            ndm: 2,
            ndf: 3,
        }
    }

    #[test]
    fn k_local_and_kg_match_closed_form_horizontal() {
        // 水平梁：c=1, s=0 → K_g == k_l
        let mut ns = nodes(120.0, 0.0);
        let mut el = beam_2d();
        let mut ctx = ctx_of(&mut ns);
        let mut k = Matrix::zeros(6, 6);
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        let a1 = 10.0 * 30000.0 / 120.0; // 2500
        let a2 = 12.0 * 30000.0 * 100.0 / 120f64.powi(3); // 20.8333…
        let a3 = 6.0 * 30000.0 * 100.0 / 120f64.powi(2); // 1250
        let a4 = 4.0 * 30000.0 * 100.0 / 120.0; // 100000
        let a5 = a4 / 2.0;
        assert!((k[0][0] - a1).abs() < 1e-9);
        assert!((k[0][3] + a1).abs() < 1e-9);
        assert!((k[1][1] - a2).abs() < 1e-9);
        assert!((k[1][2] - a3).abs() < 1e-9);
        assert!((k[2][2] - a4).abs() < 1e-9);
        assert!((k[2][5] - a5).abs() < 1e-9);
        assert!((k[4][4] - a2).abs() < 1e-9);
        assert!((k[4][5] + a3).abs() < 1e-9);
        assert!((k[5][5] - a4).abs() < 1e-9);
        // 对称
        for i in 0..6 {
            for j in 0..6 {
                assert!((k[i][j] - k[j][i]).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn kg_rigid_body_modes_are_null_for_inclined_beam() {
        // 斜梁 (0,0)→(3,4)：平移 x/y + 绕原点小转动 都是零能模态
        let mut ns = nodes(3.0, 4.0);
        let mut el = ElasticBeamColumn2D::new(1, 1, 2, 2.0, 1000.0, 0.5).unwrap();
        let mut ctx = ctx_of(&mut ns);
        let mut k = Matrix::zeros(6, 6);
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        let modes: [[f64; 6]; 3] = [
            [1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0, -4.0, 3.0, 1.0], // u = θ × r：u_x = −θ y, u_y = θ x
        ];
        for (m, mode) in modes.iter().enumerate() {
            for r in 0..6 {
                let mut sum = 0.0;
                for c in 0..6 {
                    sum += k[r][c] * mode[c];
                }
                assert!(sum.abs() < 1e-8, "mode {m} row {r}: {sum}");
            }
        }
        // 解析值：a1 = EA/L = 400，a2 = 12EI/L³ = 48；K[0][0] = a1 c² + a2 s²
        let a1: f64 = 2.0 * 1000.0 / 5.0;
        let a2: f64 = 12.0 * 1000.0 * 0.5 / 125.0;
        assert!((a1 - 400.0).abs() < 1e-12);
        assert!((a2 - 48.0).abs() < 1e-12);
        assert!((k[0][0] - (a1 * 0.36 + a2 * 0.64)).abs() < 1e-9);
        assert!((k[1][1] - (a1 * 0.64 + a2 * 0.36)).abs() < 1e-9);
        assert!((k[0][1] - (a1 - a2) * 0.48).abs() < 1e-9);
    }

    #[test]
    fn update_matches_golden_inclined_basic_and_global_force() {
        // golden B：nodes (0,0)-(3,4), A=2,E=1000,I=0.5, node2 disp = [0.2591666…, −0.21, −0.05]
        let mut ns = nodes(3.0, 4.0);
        let u2 = [
            0.259166666666667_f64,
            -0.21000000000000024,
            -0.050000000000000135,
        ];
        ns.get_mut(&2).unwrap().disp.copy_from_slice(&u2);
        let mut el = ElasticBeamColumn2D::new(1, 1, 2, 2.0, 1000.0, 0.5).unwrap();
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();

        let q = el.basic_deformation();
        let want_q = [-0.0125, 0.06666666666666676, 0.01666666666666663];
        for i in 0..3 {
            assert!((q[i] - want_q[i]).abs() < 1e-12, "q[{i}] = {}", q[i]);
        }
        let big_q = el.basic_force();
        let want_qf = [-5.0, 30.0, 20.0];
        for i in 0..3 {
            assert!(
                (big_q[i] - want_qf[i]).abs() < 1e-9,
                "Q[{i}] = {}",
                big_q[i]
            );
        }
        let mut f = Vector::zeros(6);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        let want_f = [-5.0, 10.0, 30.0, 5.0, -10.0, 20.0];
        for i in 0..6 {
            assert!((f[i] - want_f[i]).abs() < 1e-9, "f[{i}] = {}", f[i]);
        }
        assert!((el.axial_force().unwrap() + 5.0).abs() < 1e-9);
        // trait 方法（inherent 的 basic_force() 返回 [f64; 3]）
        assert_eq!(Element::basic_force(&el), Some(big_q.to_vec()));
        assert_eq!(Element::basic_deformation(&el), Some(q.to_vec()));
    }

    #[test]
    fn tangent_is_consistent_with_resisting_force_fd() {
        let mut ns = nodes(3.0, 4.0);
        let mut el = ElasticBeamColumn2D::new(1, 1, 2, 2.0, 1000.0, 0.5).unwrap();
        let mut ctx = ctx_of(&mut ns);
        let mut k = Matrix::zeros(6, 6);
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        let h = 1e-7;
        for col in 0..6 {
            ns.clear();
            ns.insert(1, Node::new(1, vec![0.0, 0.0], 3));
            ns.insert(2, Node::new(2, vec![3.0, 4.0], 3));
            let mut ctx = ctx_of(&mut ns);
            let mut d = [0.0f64; 6];
            d[col] = h;
            ctx.nodes
                .get_mut(&1)
                .unwrap()
                .disp
                .copy_from_slice(&d[0..3]);
            ctx.nodes
                .get_mut(&2)
                .unwrap()
                .disp
                .copy_from_slice(&d[3..6]);
            el.update(&mut ctx).unwrap();
            let mut f1 = Vector::zeros(6);
            el.resisting_force(&mut ctx, &mut f1).unwrap();
            for row in 0..6 {
                let fd = f1[row] / h;
                assert!(
                    (fd - k[row][col]).abs() < 1e-4,
                    "K[{row}][{col}] = {} but fd = {fd}",
                    k[row][col]
                );
            }
        }
    }

    #[test]
    fn horizontal_cantilever_closed_form() {
        // 水平悬臂 (0,0)-(120,0)，tip Fy=−10 → uy=−1.92, rz=−0.024
        let mut ns = nodes(120.0, 0.0);
        ns.get_mut(&2)
            .unwrap()
            .disp
            .copy_from_slice(&[0.0, -1.92, -0.024]);
        let mut el = beam_2d();
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        let q = el.basic_deformation();
        assert!((q[0]).abs() < 1e-12);
        assert!((q[1] - 0.016).abs() < 1e-12);
        assert!((q[2] + 0.008).abs() < 1e-12);
        let big = el.basic_force();
        assert!(big[0].abs() < 1e-12);
        assert!((big[1] - 1200.0).abs() < 1e-8);
        assert!(big[2].abs() < 1e-8);
        let mut f = Vector::zeros(6);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        assert!((f[1] - 10.0).abs() < 1e-9);
        assert!((f[2] - 1200.0).abs() < 1e-8);
        assert!((f[4] + 10.0).abs() < 1e-9);
        assert!(f[5].abs() < 1e-8);
    }

    #[test]
    fn zero_length_and_bad_params() {
        let mut ns = nodes(0.0, 0.0);
        let mut el = beam_2d();
        let mut ctx = ctx_of(&mut ns);
        assert!(matches!(el.update(&mut ctx), Err(FeaError::BadArgs(_))));
        let mut k = Matrix::zeros(6, 6);
        assert!(matches!(
            el.tangent_stiff(&mut ctx, &mut k),
            Err(FeaError::BadArgs(_))
        ));

        assert!(matches!(
            ElasticBeamColumn2D::new(1, 1, 2, 0.0, 1.0, 1.0),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticBeamColumn2D::new(1, 1, 2, 1.0, f64::NAN, 1.0),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            ElasticBeamColumn2D::new(1, 1, 2, 1.0, 1.0, -1.0),
            Err(FeaError::BadArgs(_))
        ));

        // ndf=2 的模型 → badArgs
        let mut ns2 = nodes(3.0, 0.0);
        let mut ctx2 = ElemCtx {
            nodes: &mut ns2,
            ndm: 2,
            ndf: 2,
        };
        let mut el = beam_2d();
        assert!(matches!(el.update(&mut ctx2), Err(FeaError::BadArgs(_))));
    }

    #[test]
    fn missing_node_is_not_found() {
        let mut ns = NodeMap::default();
        ns.insert(1, Node::new(1, vec![0.0, 0.0], 3));
        let mut el = beam_2d();
        let mut ctx = ctx_of(&mut ns);
        assert!(matches!(
            el.update(&mut ctx),
            Err(FeaError::NotFound {
                kind: "node",
                tag: 2
            })
        ));
    }

    #[test]
    fn sparse_t_kt_matches_full_multiply_bitwise() {
        // 旧实现（M3-08 前）`kt = k·T`、`K_g = Tᵀ·kt` 均按 6×6 全乘（含 0 项）；这里直接复刻
        // 旧公式，并与 M3-08 稀疏版 `tangent_stiff` 用 `to_bits()` 逐位比较（含 pdelta 项）。
        let t_old = |c: f64, s: f64| -> [[f64; 6]; 6] {
            let mut t = [[0.0f64; 6]; 6];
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
        };
        for (x2, y2, pdelta, axial) in [
            (120.0, 0.0, false, 0.0),
            (3.0, 4.0, false, 0.0),
            (3.0, 4.0, true, 7.5),
            (-2.5, 6.0, true, -3.25),
        ] {
            let mut ns = nodes(x2, y2);
            let mut el = ElasticBeamColumn2D::new(1, 1, 2, 2.0, 1000.0, 0.5)
                .unwrap()
                .with_pdelta(pdelta);
            let mut ctx = ctx_of(&mut ns);
            let (l, c, s) = el.geometry(&ctx).unwrap();
            let t = t_old(c, s);
            let k = el.k_local(l);
            let mut kt = [[0.0f64; 6]; 6];
            for a in 0..6 {
                for b in 0..6 {
                    let mut sum = 0.0;
                    for p in 0..6 {
                        sum += k[a][p] * t[p][b];
                    }
                    kt[a][b] = sum;
                }
            }
            let mut want = Matrix::zeros(6, 6);
            for a in 0..6 {
                for b in 0..6 {
                    let mut sum = 0.0;
                    for p in 0..6 {
                        sum += t[p][a] * kt[p][b];
                    }
                    want[a][b] = sum;
                }
            }
            el.basic_force[0] = axial;
            if pdelta {
                let h = [s, -c, 0.0, -s, c, 0.0];
                let nd_l = axial / l;
                for a in 0..6 {
                    for b in 0..6 {
                        want[a][b] += nd_l * h[a] * h[b];
                    }
                }
            }
            let mut got = Matrix::zeros(6, 6);
            el.tangent_stiff(&mut ctx, &mut got).unwrap();
            for a in 0..6 {
                for b in 0..6 {
                    let (gb, wb) = (got[a][b].to_bits(), want[a][b].to_bits());
                    assert!(
                        gb == wb || (got[a][b] == 0.0 && want[a][b] == 0.0),
                        "({x2},{y2},pdelta={pdelta}) [{a}][{b}]: got {} ({gb:#x}) != want {} ({wb:#x})",
                        got[a][b],
                        want[a][b]
                    );
                }
            }
        }
    }
}
