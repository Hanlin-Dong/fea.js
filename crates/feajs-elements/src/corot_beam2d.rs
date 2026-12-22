// SPDX-License-Identifier: MIT OR Apache-2.0
//! `CorotationalBeam2D` — 2D 共旋弹性梁单元（有限转动几何非线性；M7-14）。
//!
//! 公式出处（clean-room，独立推导）：M. A. Crisfield, *Non-linear Finite Element Analysis of
//! Solids and Structures*, Vol. 1 (1991), Ch. 7（共旋梁）；C. Pacoste & A. Eriksson, "Beam
//! elements in 2D and 3D based on the co-rotational approach", *Comput. Methods Appl. Mech.
//! Engrg.* 193 (2004)。完整约定与 OpenSees 3.8 黑盒对拍见
//! `docs/specs/M7-14-corot-beam2d.md`。
//!
//! - 节点 dof：`[ux, uy, θz] × 2`（`ndm = 2, ndf = 3`）；初构型直梁、初转角 0；
//! - 当前弦 `Δ = (X_j + u_jx − X_i − u_ix, Y_j + u_jy − Y_i − u_iy)`，`L_n = |Δ|`，`L_0 = |X_j − X_i|`；
//!   相对弦转角 `φ = atan2(ΔX_0·Δ_y − ΔY_0·Δ_x, ΔX_0·Δ_x + ΔY_0·Δ_y)`（主值归一化到 `(−π, π]`；
//!   相对弦转角跨度达到 π 的跨半周卷曲不支持；靠近 ±π 的初始弦小转动不会产生 2π 伪变形）；
//! - 基本变形 `v = [δ, θ̃_1, θ̃_2]`：`δ = L_n − L_0`、`θ̃_1 = θ_1 − φ`、`θ̃_2 = θ_2 − φ`；
//! - 基本刚度 `k_b`（L 取**初始长度** `L_0`；OpenSees `elasticBeamColumn` + `Corotational`
//!   实测一致）：`diag(EA/L_0, ·)` + 弯曲 `[[4EI/L_0, 2EI/L_0], [2EI/L_0, 4EI/L_0]]`；
//!   基本力 `q = k_b v = [N, M_1, M_2]`；全局抗力 `f = B^T q`（`B = ∂v/∂u`，3×6）；
//! - 精确切线 `K = B^T k_b B + N ∂²L_n/∂u² − (M_1 + M_2) ∂²φ/∂u²`（对称；FD 验证 `≈ ∂f/∂u`）；
//! - 质量矩阵基于**初始构型**（与 `ElasticBeamColumn2D` 同局部矩阵、同 `Tᵀ M T`，`L = L_0`）；
//! - `stress/strain/section_*` 为 `None`；`axial_force = N`（受拉为正）。

use feajs_core::{ElemCtx, Element, FeaError, Matrix, StateValue, Tag, Vector};

use crate::state_util::read_fixed;

const NDOF: usize = 6;

pub struct CorotationalBeam2D {
    tag: Tag,
    i: Tag,
    j: Tag,
    a: f64,
    e: f64,
    iz: f64,
    // 质量参数（沿用 ElasticBeamColumn2D 约定）：rho = 质量密度（0 = 无质量），consistent = 一致
    rho: f64,
    consistent: bool,
    // update() 缓存（几何 + 基本量 + 全局抗力）
    len0: f64,
    len_n: f64,
    cur_c: f64,
    cur_s: f64,
    basic_deformation: [f64; 3],
    basic_force: [f64; 3],
    force_global: [f64; NDOF],
    // 最近一次 commit 的快照（revert_to_last_commit 恢复查询缓存）
    c_basic_deformation: [f64; 3],
    c_basic_force: [f64; 3],
    c_force_global: [f64; NDOF],
}

impl CorotationalBeam2D {
    /// 构造（校验：`i != j`；`A, E, I` 有限且 `> 0`）。
    pub fn new(tag: Tag, i: Tag, j: Tag, a: f64, e: f64, iz: f64) -> Result<Self, FeaError> {
        if i == j {
            return Err(FeaError::bad_args(format!(
                "CorotationalBeam2D {tag}: i and j must be different nodes"
            )));
        }
        for (name, v) in [("A", a), ("E", e), ("I", iz)] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "CorotationalBeam2D {tag}: {name} = {v}"
                )));
            }
            if v <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "CorotationalBeam2D {tag}: {name} must be > 0, got {v}"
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
            rho: 0.0,
            consistent: false,
            len0: 0.0,
            len_n: 0.0,
            cur_c: 0.0,
            cur_s: 0.0,
            basic_deformation: [0.0; 3],
            basic_force: [0.0; 3],
            force_global: [0.0; NDOF],
            c_basic_deformation: [0.0; 3],
            c_basic_force: [0.0; 3],
            c_force_global: [0.0; NDOF],
        })
    }

    /// 质量参数（M7-14）：`rho` = 质量密度（有限、`>= 0`；`0` = 无质量；`m = rho·A·L_0`），
    /// `consistent` = 一致质量（`false` = 集中，默认）。
    pub fn with_mass(mut self, rho: f64, consistent: bool) -> Result<Self, FeaError> {
        if !rho.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "CorotationalBeam2D {}: rho = {rho}",
                self.tag
            )));
        }
        if rho < 0.0 {
            return Err(FeaError::bad_args(format!(
                "CorotationalBeam2D {}: rho must be >= 0, got {rho}",
                self.tag
            )));
        }
        self.rho = rho;
        self.consistent = consistent;
        Ok(self)
    }

    pub fn rho(&self) -> f64 {
        self.rho
    }

    pub fn consistent(&self) -> bool {
        self.consistent
    }

    /// 当前基本变形 `[δ, θ̃_1, θ̃_2]`（最近一次 `update()` 之后有效）。
    pub fn basic_deformation(&self) -> [f64; 3] {
        self.basic_deformation
    }

    /// 当前基本力 `[N, M_1, M_2]`（最近一次 `update()` 之后有效）。
    pub fn basic_force(&self) -> [f64; 3] {
        self.basic_force
    }

    fn require_frame(&self, ctx: &ElemCtx) -> Result<(), FeaError> {
        if ctx.ndm != 2 || ctx.ndf != 3 {
            return Err(FeaError::bad_args(format!(
                "CorotationalBeam2D {}: requires ndm=2, ndf=3 (got ndm={}, ndf={})",
                self.tag, ctx.ndm, ctx.ndf
            )));
        }
        Ok(())
    }

    /// 初始几何：`(L_0, c_0, s_0)`；零长度或非有限 → `badArgs`。`mass_matrix` 使用。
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
        if !l.is_finite() || l <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "CorotationalBeam2D {}: zero length (nodes {} and {} at the same point)",
                self.tag, self.i, self.j
            )));
        }
        Ok((l, dx / l, dy / l))
    }
}

impl Clone for CorotationalBeam2D {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            i: self.i,
            j: self.j,
            a: self.a,
            e: self.e,
            iz: self.iz,
            rho: self.rho,
            consistent: self.consistent,
            len0: self.len0,
            len_n: self.len_n,
            cur_c: self.cur_c,
            cur_s: self.cur_s,
            basic_deformation: self.basic_deformation,
            basic_force: self.basic_force,
            force_global: self.force_global,
            c_basic_deformation: self.c_basic_deformation,
            c_basic_force: self.c_basic_force,
            c_force_global: self.c_force_global,
        }
    }
}

impl Element for CorotationalBeam2D {
    fn type_name(&self) -> &'static str {
        "CorotationalBeam2D"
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
        let ni = ctx.nodes.get(&self.i).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.i,
        })?;
        let nj = ctx.nodes.get(&self.j).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.j,
        })?;
        let dx0 = nj.coords[0] - ni.coords[0];
        let dy0 = nj.coords[1] - ni.coords[1];
        let l0 = (dx0 * dx0 + dy0 * dy0).sqrt();
        if !l0.is_finite() || l0 <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "CorotationalBeam2D {}: zero length (nodes {} and {} at the same point)",
                self.tag, self.i, self.j
            )));
        }
        // 当前弦：初始构型 + 节点平动位移
        let dx = dx0 + nj.disp[0] - ni.disp[0];
        let dy = dy0 + nj.disp[1] - ni.disp[1];
        let ln = (dx * dx + dy * dy).sqrt();
        if !ln.is_finite() || ln <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "CorotationalBeam2D {}: deformed chord has zero length",
                self.tag
            )));
        }
        let c = dx / ln;
        let s = dy / ln;
        // 相对弦转角：atan2(Δ0 × Δ, Δ0 · Δ) 直接给出 (−π, π] 主值（等价于两 atan2 主值差再包裹），
        // 初始弦靠近 ±π 的小转动不会产生 2π 伪变形；相对弦转角跨度达到 π（跨半周卷曲）仍不支持。
        let phi = (dx0 * dy - dy0 * dx).atan2(dx0 * dx + dy0 * dy);
        let t1 = ni.disp[2] - phi;
        let t2 = nj.disp[2] - phi;
        let delta = ln - l0;
        let ea_l0 = self.e * self.a / l0;
        let k4 = 4.0 * self.e * self.iz / l0;
        let k2 = 2.0 * self.e * self.iz / l0;
        let n = ea_l0 * delta;
        let m1 = k4 * t1 + k2 * t2;
        let m2 = k2 * t1 + k4 * t2;
        self.len0 = l0;
        self.len_n = ln;
        self.cur_c = c;
        self.cur_s = s;
        self.basic_deformation = [delta, t1, t2];
        self.basic_force = [n, m1, m2];
        // 全局抗力 f = B^T q（B = ∂v/∂u）
        let msum = m1 + m2;
        let nx = c * n;
        let ny = s * n;
        let gx = (s / ln) * msum;
        let gy = (c / ln) * msum;
        self.force_global = [-nx - gx, -ny + gy, m1, nx + gx, ny - gy, m2];
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        self.require_frame(ctx)?;
        if out.rows() != NDOF || out.cols() != NDOF {
            return Err(FeaError::bad_args(format!(
                "CorotationalBeam2D {}: tangent_stiff expects a {NDOF}x{NDOF} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        // 以当前节点位移刷新几何与基本力缓存（与夹具调用顺序 update→tangent 等价）
        self.update(ctx)?;
        let (ln, c, s, l0) = (self.len_n, self.cur_c, self.cur_s, self.len0);
        let ea_l0 = self.e * self.a / l0;
        let k4 = 4.0 * self.e * self.iz / l0;
        let k2 = 2.0 * self.e * self.iz / l0;
        // B = ∂v/∂u（3×6）
        let inv_l = 1.0 / ln;
        let sl = s * inv_l;
        let cl = c * inv_l;
        let b = [
            [-c, -s, 0.0, c, s, 0.0],
            [-sl, cl, 1.0, sl, -cl, 0.0],
            [-sl, cl, 0.0, sl, -cl, 1.0],
        ];
        let kb = [[ea_l0, 0.0, 0.0], [0.0, k4, k2], [0.0, k2, k4]];
        // w = kb · B，K = Bᵀ · w
        let mut w = [[0.0f64; NDOF]; 3];
        for p in 0..3 {
            for r in 0..NDOF {
                w[p][r] = kb[p][0] * b[0][r] + kb[p][1] * b[1][r] + kb[p][2] * b[2][r];
            }
        }
        for r in 0..NDOF {
            for cc in 0..NDOF {
                out[r][cc] = b[0][r] * w[0][cc] + b[1][r] * w[1][cc] + b[2][r] * w[2][cc];
            }
        }
        // 几何切线：G = N·∂²L_n/∂Δ² − (M_1+M_2)·∂²φ/∂Δ²，分块 [[G, −G], [−G, G]]
        let n = self.basic_force[0];
        let msum = self.basic_force[1] + self.basic_force[2];
        let inv_l2 = inv_l * inv_l;
        let a00 = s * s * inv_l;
        let a01 = -s * c * inv_l;
        let a11 = c * c * inv_l;
        let b00 = 2.0 * c * s * inv_l2;
        let b01 = (s * s - c * c) * inv_l2;
        let b11 = -b00;
        let g00 = n * a00 - msum * b00;
        let g01 = n * a01 - msum * b01;
        let g11 = n * a11 - msum * b11;
        out[0][0] += g00;
        out[0][1] += g01;
        out[1][0] += g01;
        out[1][1] += g11;
        out[0][3] -= g00;
        out[0][4] -= g01;
        out[1][3] -= g01;
        out[1][4] -= g11;
        out[3][0] -= g00;
        out[3][1] -= g01;
        out[4][0] -= g01;
        out[4][1] -= g11;
        out[3][3] += g00;
        out[3][4] += g01;
        out[4][3] += g01;
        out[4][4] += g11;
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        self.require_frame(ctx)?;
        if out.len() != NDOF {
            return Err(FeaError::bad_args(format!(
                "CorotationalBeam2D {}: resisting_force expects a vector of len {NDOF}, got {}",
                self.tag,
                out.len()
            )));
        }
        out.zero();
        for k in 0..NDOF {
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
                "CorotationalBeam2D {}: mass_matrix expects a {NDOF}x{NDOF} matrix, got {}x{}",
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
        // 质量矩阵基于初始构型（参考构型；与 ElasticBeamColumn2D 同矩阵）
        let (l0, c0, s0) = self.geometry(ctx)?;
        let m = self.rho * self.a * l0;
        let ml = crate::mass2d::local_mass_2d(l0, m, self.consistent);
        let mg = crate::mass2d::global_mass_2d(c0, s0, &ml);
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
            ("type", StateValue::str("CorotationalBeam2D")),
            ("tag", StateValue::int(self.tag as i64)),
            ("i", StateValue::int(self.i as i64)),
            ("j", StateValue::int(self.j as i64)),
            ("A", StateValue::num(self.a)),
            ("E", StateValue::num(self.e)),
            ("I", StateValue::num(self.iz)),
            ("rho", StateValue::num(self.rho)),
            ("consistent", StateValue::bool(self.consistent)),
            (
                "state",
                StateValue::obj(vec![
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
            "CorotationalBeam2D snapshot",
            &[
                "type",
                "tag",
                "i",
                "j",
                "A",
                "E",
                "I",
                "rho",
                "consistent",
                "state",
            ],
        )?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "CorotationalBeam2D state",
            &[
                "basicDeformation",
                "basicForce",
                "forceGlobal",
                "cBasicDeformation",
                "cBasicForce",
                "cForceGlobal",
            ],
        )?;
        self.basic_deformation = read_fixed::<3>(
            st.req("basicDeformation")?,
            "CorotationalBeam2D basicDeformation",
        )?;
        self.basic_force = read_fixed::<3>(st.req("basicForce")?, "CorotationalBeam2D basicForce")?;
        self.force_global =
            read_fixed::<NDOF>(st.req("forceGlobal")?, "CorotationalBeam2D forceGlobal")?;
        self.c_basic_deformation = read_fixed::<3>(
            st.req("cBasicDeformation")?,
            "CorotationalBeam2D cBasicDeformation",
        )?;
        self.c_basic_force =
            read_fixed::<3>(st.req("cBasicForce")?, "CorotationalBeam2D cBasicForce")?;
        self.c_force_global =
            read_fixed::<NDOF>(st.req("cForceGlobal")?, "CorotationalBeam2D cForceGlobal")?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::needless_range_loop)]
    use super::*;
    use feajs_core::{Node, NodeMap};

    fn nodes(x2: f64, y2: f64) -> NodeMap {
        let mut m = NodeMap::default();
        m.insert(1, Node::new(1, vec![0.0, 0.0], 3));
        m.insert(2, Node::new(2, vec![x2, y2], 3));
        m
    }

    fn ctx_of(m: &mut NodeMap) -> ElemCtx<'_> {
        ElemCtx {
            nodes: m,
            ndm: 2,
            ndf: 3,
        }
    }

    #[test]
    fn small_displacement_matches_linear_beam() {
        // 水平悬臂 (0,0)-(120,0)：A=10,E=30000,I=100；tip Fy=-10 线性解 uy=-1.92, θ=-0.024
        // 取 1e-6 缩放（小变形极限；δ = L_n−L_0 为二阶量 O(u²)）
        let scale = 1e-6;
        let mut ns = nodes(120.0, 0.0);
        ns.get_mut(&2)
            .unwrap()
            .disp
            .copy_from_slice(&[0.0, -1.92 * scale, -0.024 * scale]);
        let mut el = CorotationalBeam2D::new(1, 1, 2, 10.0, 30000.0, 100.0).unwrap();
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        let q = el.basic_deformation();
        assert!(q[0].abs() < 1e-12);
        assert!((q[1] - 0.016 * scale).abs() < 1e-12);
        assert!((q[2] + 0.008 * scale).abs() < 1e-12);
        let mut f = Vector::zeros(6);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        assert!((f[1] - 10.0 * scale).abs() < 1e-10);
        assert!((f[2] - 1200.0 * scale).abs() < 1e-9);
        assert!((f[4] + 10.0 * scale).abs() < 1e-10);
        assert!(f[5].abs() < 1e-9);
        assert!((el.axial_force().unwrap()).abs() < 1e-10);
        // 小变形切线 == 线性梁切线
        let mut k = Matrix::zeros(6, 6);
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        let mut lin = crate::ElasticBeamColumn2D::new(1, 1, 2, 10.0, 30000.0, 100.0).unwrap();
        let mut kl = Matrix::zeros(6, 6);
        lin.tangent_stiff(&mut ctx, &mut kl).unwrap();
        let mut max_kl = 1.0f64;
        for r in 0..6 {
            for c in 0..6 {
                max_kl = max_kl.max(kl[r][c].abs());
            }
        }
        for r in 0..6 {
            for c in 0..6 {
                assert!(
                    (k[r][c] - kl[r][c]).abs() <= 1e-8 * max_kl,
                    "K[{r}][{c}] corot={} linear={}",
                    k[r][c],
                    kl[r][c]
                );
            }
        }
    }

    #[test]
    fn chord_angle_near_pi_rigid_rotation_gives_zero_force() {
        // 初始弦靠近 ±π（179°/181°/−179°）+ 精确刚体转动 θ=0.5 rad：归一化相对弦角后 v ≈ 0、内力 ≈ 0
        // （未归一化的 atan2 主值差会产生 2π 伪变形与 ~1e6 伪内力）
        let l = 100.0_f64;
        let theta = 0.5_f64;
        let (ct, st) = (theta.cos(), theta.sin());
        let mut max_bd = 0.0f64;
        let mut max_bf = 0.0f64;
        let mut max_f = 0.0f64;
        for deg in [179.0_f64, 181.0_f64, -179.0_f64] {
            let a0 = deg.to_radians();
            let (c0, s0) = (a0.cos(), a0.sin());
            let x2 = l * c0;
            let y2 = l * s0;
            let mut ns = nodes(x2, y2);
            ns.get_mut(&1)
                .unwrap()
                .disp
                .copy_from_slice(&[0.0, 0.0, theta]);
            ns.get_mut(&2).unwrap().disp.copy_from_slice(&[
                x2 * ct - y2 * st - x2,
                x2 * st + y2 * ct - y2,
                theta,
            ]);
            let mut el = CorotationalBeam2D::new(1, 1, 2, 10.0, 30000.0, 100.0).unwrap();
            let mut ctx = ctx_of(&mut ns);
            el.update(&mut ctx).unwrap();
            let bd = el.basic_deformation();
            let bf = el.basic_force();
            let mut f = Vector::zeros(6);
            el.resisting_force(&mut ctx, &mut f).unwrap();
            for v in bd.iter() {
                max_bd = max_bd.max(v.abs());
            }
            for v in bf.iter() {
                max_bf = max_bf.max(v.abs());
            }
            for v in f.as_slice() {
                max_f = max_f.max(v.abs());
            }
            assert!(
                bd.iter().all(|v| v.abs() < 1e-10),
                "deg {deg}: basicDeformation = {bd:?}"
            );
            assert!(
                bf.iter().all(|v| v.abs() < 1e-10),
                "deg {deg}: basicForce = {bf:?}"
            );
            assert!(
                f.as_slice().iter().all(|v| v.abs() < 1e-10),
                "deg {deg}: force = {:?}",
                f.as_slice()
            );
        }
        eprintln!(
            "chord near ±π rigid rotation (179/181/-179 deg, θ=0.5): max|bd| = {max_bd:.3e}, max|bf| = {max_bf:.3e}, max|f| = {max_f:.3e}"
        );
    }

    #[test]
    fn rigid_body_motion_gives_zero_force_and_tangent_is_fd_consistent() {
        // 刚体大转动 30° + 大平移：内力 0
        let theta = 30.0_f64.to_radians();
        let (c, s) = (theta.cos(), theta.sin());
        let mut ns = nodes(100.0, 0.0);
        let d = [
            5.0,
            -3.0,
            theta,
            100.0 * (c - 1.0) + 5.0,
            100.0 * s - 3.0,
            theta,
        ];
        ns.get_mut(&1).unwrap().disp.copy_from_slice(&d[0..3]);
        ns.get_mut(&2).unwrap().disp.copy_from_slice(&d[3..]);
        let mut el = CorotationalBeam2D::new(1, 1, 2, 10.0, 30000.0, 100.0).unwrap();
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        for (k, v) in el.basic_deformation().iter().enumerate() {
            assert!(v.abs() < 1e-12, "v[{k}] = {v}");
        }
        for (k, v) in el.basic_force().iter().enumerate() {
            assert!(v.abs() < 1e-8, "q[{k}] = {v}");
        }

        // 任意大变形状态：切线 FD 检验（中心差分，相对误差 <= 1e-6）
        let mut ns = nodes(3.0, 4.0);
        let state = [0.12, -0.35, 0.28, 0.31, -0.18, -0.42];
        let mut el = CorotationalBeam2D::new(1, 1, 2, 2.0, 1000.0, 0.5).unwrap();
        let eval = |ns: &mut NodeMap, el: &mut CorotationalBeam2D| -> [f64; 6] {
            let mut ctx = ctx_of(ns);
            el.update(&mut ctx).unwrap();
            let mut f = Vector::zeros(6);
            el.resisting_force(&mut ctx, &mut f).unwrap();
            let mut out = [0.0; 6];
            out.copy_from_slice(f.as_slice());
            out
        };
        {
            ns.get_mut(&1).unwrap().disp.copy_from_slice(&state[0..3]);
            ns.get_mut(&2).unwrap().disp.copy_from_slice(&state[3..6]);
            let mut ctx = ctx_of(&mut ns);
            el.update(&mut ctx).unwrap();
            let mut k = Matrix::zeros(6, 6);
            el.tangent_stiff(&mut ctx, &mut k).unwrap();
            for r in 0..6 {
                for c in 0..6 {
                    assert!((k[r][c] - k[c][r]).abs() < 1e-12, "sym {r},{c}");
                }
            }
            let h = 1e-6;
            let mut kref = [0.0; 36];
            for r in 0..6 {
                for c in 0..6 {
                    kref[r * 6 + c] = k[r][c];
                }
            }
            for col in 0..6 {
                let mut fp = state;
                let mut fm = state;
                fp[col] += h;
                fm[col] -= h;
                ns.get_mut(&1).unwrap().disp.copy_from_slice(&fp[0..3]);
                ns.get_mut(&2).unwrap().disp.copy_from_slice(&fp[3..6]);
                let f1 = eval(&mut ns, &mut el);
                ns.get_mut(&1).unwrap().disp.copy_from_slice(&fm[0..3]);
                ns.get_mut(&2).unwrap().disp.copy_from_slice(&fm[3..6]);
                let f2 = eval(&mut ns, &mut el);
                for row in 0..6 {
                    let fd = (f1[row] - f2[row]) / (2.0 * h);
                    let scale = kref[row * 6 + col].abs().max(1.0);
                    let err = (fd - kref[row * 6 + col]).abs() / scale;
                    assert!(err < 1e-6, "K[{row}][{col}] fd={fd} err={err}");
                }
            }
        }
    }

    #[test]
    fn validation_and_snapshot_roundtrip() {
        assert!(matches!(
            CorotationalBeam2D::new(1, 1, 1, 1.0, 1.0, 1.0),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            CorotationalBeam2D::new(1, 1, 2, 0.0, 1.0, 1.0),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            CorotationalBeam2D::new(1, 1, 2, 1.0, f64::NAN, 1.0),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            CorotationalBeam2D::new(1, 1, 2, 1.0, 1.0, -1.0),
            Err(FeaError::BadArgs(_))
        ));
        let el = CorotationalBeam2D::new(1, 1, 2, 1.0, 1.0, 1.0).unwrap();
        assert!(matches!(
            el.clone().with_mass(-1.0, false),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            el.with_mass(f64::INFINITY, false),
            Err(FeaError::NonFinite(_))
        ));
        let mut ns = nodes(1.0, 0.0);
        ns.get_mut(&2)
            .unwrap()
            .disp
            .copy_from_slice(&[0.01, 0.02, 0.03]);
        let mut el = CorotationalBeam2D::new(1, 1, 2, 1.0, 100.0, 0.1)
            .unwrap()
            .with_mass(2.0, true)
            .unwrap();
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        el.commit_state().unwrap();
        let snap = el.snapshot().unwrap();
        let mut el2 = CorotationalBeam2D::new(1, 1, 2, 1.0, 100.0, 0.1)
            .unwrap()
            .with_mass(2.0, true)
            .unwrap();
        el2.restore_state(&snap).unwrap();
        assert_eq!(el2.snapshot().unwrap(), snap);
        assert_eq!(el2.basic_force().to_vec(), el.basic_force().to_vec());
        // 零长度
        let mut ns0 = nodes(0.0, 0.0);
        let mut el = CorotationalBeam2D::new(1, 1, 2, 1.0, 1.0, 1.0).unwrap();
        let mut ctx = ctx_of(&mut ns0);
        assert!(matches!(el.update(&mut ctx), Err(FeaError::BadArgs(_))));
    }
}
