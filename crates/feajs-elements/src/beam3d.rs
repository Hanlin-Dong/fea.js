// SPDX-License-Identifier: MIT OR Apache-2.0
//! `ElasticBeamColumn3D` — 3D 线弹性 Euler–Bernoulli 梁柱单元（`ndm = 3, ndf = 6`，`Linear3D` 变换）。
//!
//! 局部 dof 序：`[u1, v1, w1, θx1, θy1, θz1, u2, v2, w2, θx2, θy2, θz2]`（局部 x 沿 i→j）。
//! 刚度（`A, E, G, J, Iy, Iz, L`）：
//! - 轴向 `EA/L`（u1,u2）；扭转 `GJ/L`（θx1,θx2）
//! - 绕 z 弯曲（v, θz，`EIz`）：`EIz/L³·[[12, 6L, −12, 6L],[6L, 4L², −6L, 2L²],[−12, −6L, 12, −6L],[6L, 2L², −6L, 4L²]]`
//! - 绕 y 弯曲（w, θy，`EIy`）：`EIy/L³·[[12, −6L, −12, −6L],[−6L, 4L², 6L, 2L²],[−12, 6L, 12, 6L],[−6L, 2L², 6L, 4L²]]`
//!
//! 坐标变换：`x = (pj − pi)/L`；`z = normalize(vecxz − (vecxz·x)x)`（`vecxz` 与杆轴平行 → `badArgs`）；
//! `y = z × x`；`R = [x; y; z]`（行 = 局部轴在全局的分量）；`T = diag(R, R, R, R)`；
//! `d_local = T d_global`，`f_global = Tᵀ f_local`，`K_global = Tᵀ k T`。
//! 约定与 OpenSees 3D 一致（`Linear` 几何变换，`vecxz` 指向局部 x-z 平面内的 z 方向；`y = z × x`）。
//!
//! 详见 `docs/specs/M2-06-elastic-beam-3d.md`。

use feajs_core::{ElemCtx, Element, FeaError, Matrix, StateValue, Tag, Vector};

use crate::state_util::read_fixed;

const NDOF: usize = 12;

/// 3D 线性几何变换参数：`vecxz` = 定义局部 x-z 平面（局部 z 方向）的全局向量。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Linear3D {
    /// 参考向量（非零、有限、不与杆轴平行）。
    pub vecxz: [f64; 3],
}

impl Linear3D {
    /// 校验并构造（`vecxz` 有限且非零）。
    pub fn new(vecxz: [f64; 3]) -> Result<Self, FeaError> {
        if vecxz.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite(format!("Linear3D: vecxz = {vecxz:?}")));
        }
        let n = (vecxz[0] * vecxz[0] + vecxz[1] * vecxz[1] + vecxz[2] * vecxz[2]).sqrt();
        if n <= 0.0 {
            return Err(FeaError::bad_args(
                "Linear3D: vecxz must be a non-zero vector",
            ));
        }
        Ok(Self { vecxz })
    }
}

impl Default for Linear3D {
    fn default() -> Self {
        Self {
            vecxz: [0.0, 0.0, 1.0],
        }
    }
}

/// 3D 弹性梁柱单元。
pub struct ElasticBeamColumn3D {
    tag: Tag,
    i: Tag,
    j: Tag,
    a: f64,
    e: f64,
    g: f64,
    jt: f64,
    iy: f64,
    iz: f64,
    transf: Linear3D,
    // 质量参数（M3-07）：rho = 质量密度（0 = 无质量），consistent = 一致质量（false = 集中，默认）
    rho: f64,
    consistent: bool,
    // update() 缓存
    basic_deformation: [f64; NDOF],
    basic_force: [f64; NDOF],
    force_global: [f64; NDOF],
    // 最近一次 commit 的快照（revert_to_last_commit 恢复查询缓存）
    c_basic_deformation: [f64; NDOF],
    c_basic_force: [f64; NDOF],
    c_force_global: [f64; NDOF],
}

impl ElasticBeamColumn3D {
    /// 构造（`A, E, G, J, Iy, Iz` 有限且 `> 0`；`i != j`）。
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        tag: Tag,
        i: Tag,
        j: Tag,
        a: f64,
        e: f64,
        g: f64,
        jt: f64,
        iy: f64,
        iz: f64,
        transf: Linear3D,
    ) -> Result<Self, FeaError> {
        if i == j {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn3D {tag}: i and j must be different nodes"
            )));
        }
        for (name, v) in [
            ("A", a),
            ("E", e),
            ("G", g),
            ("J", jt),
            ("Iy", iy),
            ("Iz", iz),
        ] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "ElasticBeamColumn3D: {name} = {v}"
                )));
            }
            if v <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "ElasticBeamColumn3D: {name} must be > 0, got {v}"
                )));
            }
        }
        Ok(Self {
            tag,
            i,
            j,
            a,
            e,
            g,
            jt,
            iy,
            iz,
            transf,
            rho: 0.0,
            consistent: false,
            basic_deformation: [0.0; NDOF],
            basic_force: [0.0; NDOF],
            force_global: [0.0; NDOF],
            c_basic_deformation: [0.0; NDOF],
            c_basic_force: [0.0; NDOF],
            c_force_global: [0.0; NDOF],
        })
    }

    fn require_frame(&self, ctx: &ElemCtx) -> Result<(), FeaError> {
        if ctx.ndm != 3 || ctx.ndf != 6 {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn3D {}: requires ndm=3, ndf=6 (got ndm={}, ndf={})",
                self.tag, ctx.ndm, ctx.ndf
            )));
        }
        Ok(())
    }

    /// `(L, R)`：杆长与方向余弦矩阵（行 = 局部 x, y, z 轴在全局的 3 分量）。
    fn geometry(&self, ctx: &ElemCtx) -> Result<(f64, [[f64; 3]; 3]), FeaError> {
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
        let dz = nj.coords[2] - ni.coords[2];
        let l = (dx * dx + dy * dy + dz * dz).sqrt();
        if l <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn3D {}: zero length (nodes {} and {} at the same point)",
                self.tag, self.i, self.j
            )));
        }
        let ex = [dx / l, dy / l, dz / l];
        let v = self.transf.vecxz;
        let vx = v[0] * ex[0] + v[1] * ex[1] + v[2] * ex[2];
        let mut zt = [v[0] - vx * ex[0], v[1] - vx * ex[1], v[2] - vx * ex[2]];
        let zn = (zt[0] * zt[0] + zt[1] * zt[1] + zt[2] * zt[2]).sqrt();
        let vn = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if zn <= 1e-10 * vn {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn3D {}: vecxz is parallel to the member axis",
                self.tag
            )));
        }
        zt = [zt[0] / zn, zt[1] / zn, zt[2] / zn];
        // y = z × x
        let ey = [
            zt[1] * ex[2] - zt[2] * ex[1],
            zt[2] * ex[0] - zt[0] * ex[2],
            zt[0] * ex[1] - zt[1] * ex[0],
        ];
        Ok((l, [ex, ey, zt]))
    }

    fn node_disp(&self, ctx: &ElemCtx, tag: Tag) -> Result<[f64; 6], FeaError> {
        let n = ctx
            .nodes
            .get(&tag)
            .ok_or(FeaError::NotFound { kind: "node", tag })?;
        let mut d = [0.0; 6];
        d.copy_from_slice(&n.disp[..6]);
        Ok(d)
    }

    /// 局部 12×12 刚度矩阵。
    fn local_stiffness(&self, l: f64) -> [[f64; NDOF]; NDOF] {
        let mut k = [[0.0f64; NDOF]; NDOF];
        let ea_l = self.e * self.a / l;
        k[0][0] = ea_l;
        k[0][6] = -ea_l;
        k[6][0] = -ea_l;
        k[6][6] = ea_l;
        let gj_l = self.g * self.jt / l;
        k[3][3] = gj_l;
        k[3][9] = -gj_l;
        k[9][3] = -gj_l;
        k[9][9] = gj_l;

        // 绕 z 弯曲（v, θz）：局部 dof 1, 5, 7, 11
        let idx_y = [1usize, 5, 7, 11];
        let c_y = self.e * self.iz / l.powi(3);
        let ky = [
            [12.0, 6.0 * l, -12.0, 6.0 * l],
            [6.0 * l, 4.0 * l * l, -6.0 * l, 2.0 * l * l],
            [-12.0, -6.0 * l, 12.0, -6.0 * l],
            [6.0 * l, 2.0 * l * l, -6.0 * l, 4.0 * l * l],
        ];
        for r in 0..4 {
            for c in 0..4 {
                k[idx_y[r]][idx_y[c]] = c_y * ky[r][c];
            }
        }
        // 绕 y 弯曲（w, θy）：局部 dof 2, 4, 8, 10
        let idx_z = [2usize, 4, 8, 10];
        let c_z = self.e * self.iy / l.powi(3);
        let kz = [
            [12.0, -6.0 * l, -12.0, -6.0 * l],
            [-6.0 * l, 4.0 * l * l, 6.0 * l, 2.0 * l * l],
            [-12.0, 6.0 * l, 12.0, 6.0 * l],
            [-6.0 * l, 2.0 * l * l, 6.0 * l, 4.0 * l * l],
        ];
        for r in 0..4 {
            for c in 0..4 {
                k[idx_z[r]][idx_z[c]] = c_z * kz[r][c];
            }
        }
        k
    }

    /// 变换矩阵 `T`（12×12，块对角 `R`）。
    fn transform(r: &[[f64; 3]; 3]) -> [[f64; NDOF]; NDOF] {
        let mut t = [[0.0f64; NDOF]; NDOF];
        for blk in 0..4 {
            let o = blk * 3;
            for a in 0..3 {
                for b in 0..3 {
                    t[o + a][o + b] = r[a][b];
                }
            }
        }
        t
    }

    /// 质量参数（M3-07）：`rho` = **质量密度**（每单位体积，有限、`≥ 0`；`0` = 无质量；`m = rho·A·L`），
    /// `consistent` = 一致质量（`false` = 集中，默认）。与 `ElasticBeamColumn2D`（M3-02）同一语义；
    /// OpenSees 的 `-mass` 是单位长度质量 → 等价换算 `rho_os = rho·A`。
    pub fn with_mass(mut self, rho: f64, consistent: bool) -> Result<Self, FeaError> {
        if !rho.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "ElasticBeamColumn3D {}: rho = {rho}",
                self.tag
            )));
        }
        if rho < 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn3D {}: rho must be >= 0, got {rho}",
                self.tag
            )));
        }
        self.rho = rho;
        self.consistent = consistent;
        Ok(self)
    }

    /// 质量密度（M3-07；0 = 无质量）。
    pub fn rho(&self) -> f64 {
        self.rho
    }

    /// 是否一致质量（false = 集中）。
    pub fn consistent(&self) -> bool {
        self.consistent
    }

    /// 当前局部（基本）变形 `[u, v, w, θx, θy, θz] × 2`（最近一次 `update()` 之后有效）。
    pub fn basic_deformation(&self) -> [f64; NDOF] {
        self.basic_deformation
    }

    /// 当前局部杆端力（`k_local · d_local`，12 维）。
    pub fn basic_force(&self) -> [f64; NDOF] {
        self.basic_force
    }

    fn clear_cache(&mut self) {
        self.basic_deformation = [0.0; NDOF];
        self.basic_force = [0.0; NDOF];
        self.force_global = [0.0; NDOF];
    }
}

impl Clone for ElasticBeamColumn3D {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            i: self.i,
            j: self.j,
            a: self.a,
            e: self.e,
            g: self.g,
            jt: self.jt,
            iy: self.iy,
            iz: self.iz,
            transf: self.transf,
            rho: self.rho,
            consistent: self.consistent,
            basic_deformation: self.basic_deformation,
            basic_force: self.basic_force,
            force_global: self.force_global,
            c_basic_deformation: self.c_basic_deformation,
            c_basic_force: self.c_basic_force,
            c_force_global: self.c_force_global,
        }
    }
}

impl Element for ElasticBeamColumn3D {
    fn type_name(&self) -> &'static str {
        "ElasticBeamColumn3D"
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
        let (l, r) = self.geometry(ctx)?;
        let ui = self.node_disp(ctx, self.i)?;
        let uj = self.node_disp(ctx, self.j)?;
        let mut d = [0.0f64; NDOF];
        d[..6].copy_from_slice(&ui);
        d[6..].copy_from_slice(&uj);
        let t = Self::transform(&r);
        let mut dl = [0.0f64; NDOF];
        for a in 0..NDOF {
            let mut sum = 0.0;
            for b in 0..NDOF {
                sum += t[a][b] * d[b];
            }
            dl[a] = sum;
        }
        let k = self.local_stiffness(l);
        let mut fl = [0.0f64; NDOF];
        for a in 0..NDOF {
            let mut sum = 0.0;
            for b in 0..NDOF {
                sum += k[a][b] * dl[b];
            }
            fl[a] = sum;
        }
        let mut fg = [0.0f64; NDOF];
        for b in 0..NDOF {
            let mut sum = 0.0;
            for a in 0..NDOF {
                sum += t[a][b] * fl[a];
            }
            fg[b] = sum;
        }
        self.basic_deformation = dl;
        self.basic_force = fl;
        self.force_global = fg;
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        self.require_frame(ctx)?;
        if out.rows() != NDOF || out.cols() != NDOF {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn3D {}: tangent_stiff expects a {NDOF}x{NDOF} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        let (l, r) = self.geometry(ctx)?;
        let t = Self::transform(&r);
        let k = self.local_stiffness(l);
        // out = Tᵀ k T
        let mut kt = [[0.0f64; NDOF]; NDOF];
        for a in 0..NDOF {
            for b in 0..NDOF {
                let mut sum = 0.0;
                for p in 0..NDOF {
                    sum += k[a][p] * t[p][b];
                }
                kt[a][b] = sum;
            }
        }
        out.zero();
        for a in 0..NDOF {
            for b in 0..NDOF {
                let mut sum = 0.0;
                for p in 0..NDOF {
                    sum += t[p][a] * kt[p][b];
                }
                out[a][b] = sum;
            }
        }
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        self.require_frame(ctx)?;
        if out.len() != NDOF {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn3D {}: resisting_force expects a vector of len {NDOF}, got {}",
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
        self.clear_cache();
        self.c_basic_deformation = [0.0; NDOF];
        self.c_basic_force = [0.0; NDOF];
        self.c_force_global = [0.0; NDOF];
        Ok(())
    }

    fn axial_force(&self) -> Option<f64> {
        Some(-self.basic_force[0])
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

    /// 局部 12×12 质量矩阵（dof 序 `[u1,v1,w1,θx1,θy1,θz1,u2,v2,w2,θx2,θy2,θz2]`）：
    /// - 集中：每节点平动 `(u,v,w)` 各 `m/2`，转动 `(θx,θy,θz)` 0；
    /// - 一致（Euler–Bernoulli，无转动惯量项）：轴向 `(u1,u2)` = `m/6·[[2,1],[1,2]]`；
    ///   xy 平面弯曲 `(v,θz)` = `m/420·[[156,22L,54,−13L],[22L,4L²,13L,−3L²],[54,13L,156,−22L],[−13L,−3L²,−22L,4L²]]`；
    ///   xz 平面弯曲 `(w,θy)` 同系数但 `w↔θy` 耦合项反号（`θy = −dw/dx` 约定）：
    ///   `m/420·[[156,−22L,54,13L],[−22L,4L²,−13L,−3L²],[54,−13L,156,22L],[13L,−3L²,22L,4L²]]`；
    ///   扭转 `(θx1,θx2)` 全 0（无转动惯量）。
    ///
    /// 全局 `M_g = Tᵀ M_l T`（`T = transform(R)`，同刚度变换）。
    #[allow(clippy::needless_range_loop)]
    fn mass_matrix(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        if out.rows() != NDOF || out.cols() != NDOF {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn3D {}: mass_matrix expects a {NDOF}x{NDOF} matrix, got {}x{}",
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
        let (l, r) = self.geometry(ctx)?;
        let m = self.rho * self.a * l;
        let mut ml = [[0.0f64; NDOF]; NDOF];
        if self.consistent {
            // 轴向一致质量（u1, u2 = dof 0, 6）
            ml[0][0] = m / 3.0;
            ml[6][6] = m / 3.0;
            ml[0][6] = m / 6.0;
            ml[6][0] = m / 6.0;
            // xy 平面弯曲一致质量（v, θz = dof 1, 5, 7, 11）
            let coef_xy = [
                [156.0, 22.0 * l, 54.0, -13.0 * l],
                [22.0 * l, 4.0 * l * l, 13.0 * l, -3.0 * l * l],
                [54.0, 13.0 * l, 156.0, -22.0 * l],
                [-13.0 * l, -3.0 * l * l, -22.0 * l, 4.0 * l * l],
            ];
            let idx_xy = [1usize, 5, 7, 11];
            for a in 0..4 {
                for b in 0..4 {
                    ml[idx_xy[a]][idx_xy[b]] = m / 420.0 * coef_xy[a][b];
                }
            }
            // xz 平面弯曲一致质量（w, θy = dof 2, 4, 8, 10）：θy = −dw/dx → w↔θy 耦合项反号
            let coef_xz = [
                [156.0, -22.0 * l, 54.0, 13.0 * l],
                [-22.0 * l, 4.0 * l * l, -13.0 * l, -3.0 * l * l],
                [54.0, -13.0 * l, 156.0, 22.0 * l],
                [13.0 * l, -3.0 * l * l, 22.0 * l, 4.0 * l * l],
            ];
            let idx_xz = [2usize, 4, 8, 10];
            for a in 0..4 {
                for b in 0..4 {
                    ml[idx_xz[a]][idx_xz[b]] = m / 420.0 * coef_xz[a][b];
                }
            }
            // 扭转 (θx1, θx2 = 3, 9)：无转动惯量项 → 0
        } else {
            // 集中质量：每节点平动 dof m/2、转动 0
            for d in [0usize, 1, 2, 6, 7, 8] {
                ml[d][d] = m / 2.0;
            }
        }
        let t = Self::transform(&r);
        // out = Tᵀ M_l T
        let mut mt = [[0.0f64; NDOF]; NDOF];
        for a in 0..NDOF {
            for b in 0..NDOF {
                let mut sum = 0.0;
                for p in 0..NDOF {
                    sum += ml[a][p] * t[p][b];
                }
                mt[a][b] = sum;
            }
        }
        for a in 0..NDOF {
            for b in 0..NDOF {
                let mut sum = 0.0;
                for p in 0..NDOF {
                    sum += t[p][a] * mt[p][b];
                }
                out[a][b] = sum;
            }
        }
        Ok(())
    }

    fn clone_box(&self) -> Box<dyn Element> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("ElasticBeamColumn3D")),
            ("tag", StateValue::int(self.tag as i64)),
            ("i", StateValue::int(self.i as i64)),
            ("j", StateValue::int(self.j as i64)),
            ("A", StateValue::num(self.a)),
            ("E", StateValue::num(self.e)),
            ("G", StateValue::num(self.g)),
            ("J", StateValue::num(self.jt)),
            ("Iy", StateValue::num(self.iy)),
            ("Iz", StateValue::num(self.iz)),
            ("vecXZ", StateValue::f64s(&self.transf.vecxz)),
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
            "ElasticBeamColumn3D snapshot",
            &[
                "type",
                "tag",
                "i",
                "j",
                "A",
                "E",
                "G",
                "J",
                "Iy",
                "Iz",
                "vecXZ",
                "rho",
                "consistent",
                "state",
            ],
        )?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "ElasticBeamColumn3D state",
            &[
                "basicDeformation",
                "basicForce",
                "forceGlobal",
                "cBasicDeformation",
                "cBasicForce",
                "cForceGlobal",
            ],
        )?;
        self.basic_deformation = read_fixed::<NDOF>(
            st.req("basicDeformation")?,
            "ElasticBeamColumn3D basicDeformation",
        )?;
        self.basic_force =
            read_fixed::<NDOF>(st.req("basicForce")?, "ElasticBeamColumn3D basicForce")?;
        self.force_global =
            read_fixed::<NDOF>(st.req("forceGlobal")?, "ElasticBeamColumn3D forceGlobal")?;
        self.c_basic_deformation = read_fixed::<NDOF>(
            st.req("cBasicDeformation")?,
            "ElasticBeamColumn3D cBasicDeformation",
        )?;
        self.c_basic_force =
            read_fixed::<NDOF>(st.req("cBasicForce")?, "ElasticBeamColumn3D cBasicForce")?;
        self.c_force_global =
            read_fixed::<NDOF>(st.req("cForceGlobal")?, "ElasticBeamColumn3D cForceGlobal")?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::needless_range_loop)]
    use super::*;
    use feajs_core::Node;
    use feajs_core::NodeMap;

    fn nodes(p2: [f64; 3]) -> NodeMap {
        let mut m = NodeMap::default();
        m.insert(1, Node::new(1, vec![0.0, 0.0, 0.0], 6));
        m.insert(2, Node::new(2, p2.to_vec(), 6));
        m
    }

    const A: f64 = 10.0;
    const E: f64 = 30000.0;
    const G: f64 = 12000.0;
    const J: f64 = 50.0;
    const IY: f64 = 60.0;
    const IZ: f64 = 100.0;

    fn beam(vecxz: [f64; 3]) -> ElasticBeamColumn3D {
        ElasticBeamColumn3D::new(1, 1, 2, A, E, G, J, IY, IZ, Linear3D::new(vecxz).unwrap())
            .unwrap()
    }

    fn ctx_of(m: &mut NodeMap) -> ElemCtx<'_> {
        ElemCtx {
            nodes: m,
            ndm: 3,
            ndf: 6,
        }
    }

    #[test]
    fn cantilever_closed_form_axial_torsion_bending() {
        // 全局 x 悬臂，vecxz=[0,0,1] → 局部 x=全局 x，y=全局 y，z=全局 z
        let l = 100.0f64;
        let mut el = beam([0.0, 0.0, 1.0]);
        // (1) 轴拉 Fx=2 → ux = FL/EA
        let mut ns = nodes([l, 0.0, 0.0]);
        let mut ctx = ctx_of(&mut ns);
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 2.0 * l / (E * A);
        el.update(&mut ctx).unwrap();
        assert!((el.basic_force()[0] + 2.0).abs() < 1e-9); // 局部端力 x = −2
        assert!((el.axial_force().unwrap() - 2.0).abs() < 1e-9);
        // (2) 扭矩 Mx=7 → θx = ML/GJ
        let t0 = 7.0 * l / (G * J);
        ctx.nodes
            .get_mut(&2)
            .unwrap()
            .disp
            .copy_from_slice(&[0.0, 0.0, 0.0, t0, 0.0, 0.0]);
        el.update(&mut ctx).unwrap();
        let f = el.basic_force();
        assert!((f[3] + 7.0).abs() < 1e-8, "Tx1 = {}", f[3]);
        assert!((f[9] - 7.0).abs() < 1e-8);
        // (3) Fy=5 → v = FL³/3EIz，θz = FL²/2EIz
        let v = 5.0 * l.powi(3) / (3.0 * E * IZ);
        let rz = 5.0 * l * l / (2.0 * E * IZ);
        ctx.nodes
            .get_mut(&2)
            .unwrap()
            .disp
            .copy_from_slice(&[0.0, v, 0.0, 0.0, 0.0, rz]);
        el.update(&mut ctx).unwrap();
        let f = el.basic_force();
        assert!((f[1] + 5.0).abs() < 1e-8, "Vy1 = {}", f[1]);
        assert!((f[5] + 5.0 * l).abs() < 1e-6, "Mz1 = {}", f[5]);
        // (4) Fz=−3 → w = FL³/3EIy，θy = −FL²/2EIy（绕 y 转角与 w 反号）
        let w = -3.0 * l.powi(3) / (3.0 * E * IY);
        let ry = 3.0 * l * l / (2.0 * E * IY);
        ctx.nodes
            .get_mut(&2)
            .unwrap()
            .disp
            .copy_from_slice(&[0.0, 0.0, w, 0.0, ry, 0.0]);
        el.update(&mut ctx).unwrap();
        // 局部杆端力：Vz1 = −Fz = +3；My1 = Fz·L = −300
        let f = el.basic_force();
        assert!((f[2] - 3.0).abs() < 1e-8, "Vz1 = {}", f[2]);
        assert!((f[4] + 3.0 * l).abs() < 1e-6, "My1 = {}", f[4]);
    }

    #[test]
    fn stiffness_symmetry_and_rigid_body_modes() {
        let l = 100.0f64;
        let mut ns = nodes([l, 0.0, 0.0]);
        let mut el = beam([0.0, 0.0, 1.0]);
        let mut ctx = ctx_of(&mut ns);
        let mut k = Matrix::zeros(NDOF, NDOF);
        el.update(&mut ctx).unwrap();
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        for a in 0..NDOF {
            for b in 0..NDOF {
                assert!((k[a][b] - k[b][a]).abs() < 1e-6 * (1.0 + k[a][b].abs()));
            }
        }
        // 刚体平移（3 个）+ 绕端点的刚体转动：K d = 0
        let mut modes = vec![];
        for dir in 0..3 {
            let mut d = [0.0f64; NDOF];
            d[dir] = 1.0;
            d[6 + dir] = 1.0;
            modes.push(d);
        }
        // 绕局部 z 轴刚体转动 ω=1：u2 = ω × r = (−ω_y? ) 对于杆轴 x：节点 2 位移 (0, L, 0)·ωz... θz2=θz1=1
        {
            let mut d = [0.0f64; NDOF];
            // θ=(0,0,1) 绕局部 z 轴刚体转动：θz1=θz2=1；u2 = θ × r = (0, L, 0)
            d[5] = 1.0;
            d[11] = 1.0;
            d[7] = l;
            modes.push(d);
        }
        for d in modes {
            for a in 0..NDOF {
                let mut s = 0.0;
                for b in 0..NDOF {
                    s += k[a][b] * d[b];
                }
                assert!(s.abs() < 1e-6, "rigid mode residual[{a}] = {s}");
            }
        }
    }

    #[test]
    fn inclined_member_rotation_matrix_is_orthonormal() {
        let mut ns = nodes([30.0, 40.0, 50.0]);
        let el = beam([1.0, 2.0, 3.0]);
        let ctx = ctx_of(&mut ns);
        let (l, r) = el.geometry(&ctx).unwrap();
        assert!((l - (30.0f64.powi(2) + 40.0f64.powi(2) + 50.0f64.powi(2)).sqrt()).abs() < 1e-12);
        // 行正交归一
        for a in 0..3 {
            for b in 0..3 {
                let dot = r[a][0] * r[b][0] + r[a][1] * r[b][1] + r[a][2] * r[b][2];
                let want = if a == b { 1.0 } else { 0.0 };
                assert!((dot - want).abs() < 1e-12, "R[{a}]·R[{b}] = {dot}");
            }
        }
        // 右手系：x × y = z
        let cx = [
            r[0][1] * r[1][2] - r[0][2] * r[1][1],
            r[0][2] * r[1][0] - r[0][0] * r[1][2],
            r[0][0] * r[1][1] - r[0][1] * r[1][0],
        ];
        for a in 0..3 {
            assert!((cx[a] - r[2][a]).abs() < 1e-12);
        }
        // vecxz 在局部 x-z 平面内（局部 y 分量为 0）且 z 分量为正
        let v = [1.0, 2.0, 3.0];
        let vy = v[0] * r[1][0] + v[1] * r[1][1] + v[2] * r[1][2];
        let vz = v[0] * r[2][0] + v[1] * r[2][1] + v[2] * r[2][2];
        assert!(vy.abs() < 1e-12);
        assert!(vz > 0.0);
    }

    #[test]
    fn update_matches_global_force_and_local_force_consistency() {
        // 用 OpenSeesPy 探针的模型：悬臂 100，A=10 E=30000 G=12000 J=50 Iy=60 Iz=100，vecxz=[0,0,1]
        // 端荷载 Fx=2, Fy=5, Fz=−3, Mx=7, My=11, Mz=−13（静态解见 oracle golden L2_beam3d）
        let l = 100.0f64;
        let u = [
            0.0006666666666666666,
            0.533888888888889,
            -0.5861111111111112,
            0.0011666666666666668,
            0.008944444444444446,
            0.0079,
        ];
        let mut ns = nodes([l, 0.0, 0.0]);
        ns.get_mut(&2).unwrap().disp.copy_from_slice(&u);
        let mut el = beam([0.0, 0.0, 1.0]);
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        let mut f = Vector::zeros(NDOF);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        let want = [
            -2.0, -5.0, 3.0, -7.0, -311.0, -487.0, 2.0, 5.0, -3.0, 7.0, 11.0, -13.0,
        ];
        for a in 0..NDOF {
            assert!(
                (f[a] - want[a]).abs() < 1e-8 * (1.0 + want[a].abs()),
                "f[{a}] = {} want {}",
                f[a],
                want[a]
            );
        }
        // K d = f
        let mut k = Matrix::zeros(NDOF, NDOF);
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        let mut d = [0.0f64; NDOF];
        d[6..].copy_from_slice(&u);
        for a in 0..NDOF {
            let mut s = 0.0;
            for b in 0..NDOF {
                s += k[a][b] * d[b];
            }
            assert!(
                (s - f[a]).abs() < 1e-8 * (1.0 + f[a].abs()),
                "Kd[{a}] = {s} vs {}",
                f[a]
            );
        }
        // 轴力 = 2（拉正）
        assert!((el.axial_force().unwrap() - 2.0).abs() < 1e-9);
    }

    #[test]
    fn errors_bad_params_wrong_frame_zero_length_missing_node_parallel_vecxz() {
        let mk =
            |a: f64| ElasticBeamColumn3D::new(1, 1, 2, a, E, G, J, IY, IZ, Linear3D::default());
        assert!(matches!(mk(0.0), Err(FeaError::BadArgs(_))));
        assert!(matches!(mk(f64::NAN), Err(FeaError::NonFinite(_))));
        assert!(matches!(
            ElasticBeamColumn3D::new(1, 1, 1, A, E, G, J, IY, IZ, Linear3D::default()),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Linear3D::new([0.0, 0.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Linear3D::new([0.0, f64::INFINITY, 1.0]),
            Err(FeaError::NonFinite(_))
        ));

        // 零长度
        let mut ns = nodes([0.0, 0.0, 0.0]);
        let mut el = beam([0.0, 0.0, 1.0]);
        let mut ctx = ctx_of(&mut ns);
        assert!(matches!(el.update(&mut ctx), Err(FeaError::BadArgs(_))));
        // 错维度
        let mut ns2 = nodes([1.0, 0.0, 0.0]);
        let mut ctx2 = ElemCtx {
            nodes: &mut ns2,
            ndm: 2,
            ndf: 3,
        };
        assert!(matches!(el.update(&mut ctx2), Err(FeaError::BadArgs(_))));
        // 缺节点
        let mut ns3 = NodeMap::default();
        ns3.insert(1, Node::new(1, vec![0.0, 0.0, 0.0], 6));
        let mut ctx3 = ctx_of(&mut ns3);
        assert!(matches!(
            el.update(&mut ctx3),
            Err(FeaError::NotFound {
                kind: "node",
                tag: 2
            })
        ));
        // vecxz 与杆轴平行 → badArgs
        let mut ns4 = nodes([100.0, 0.0, 0.0]);
        let mut el4 = beam([1.0, 0.0, 0.0]);
        let mut ctx4 = ctx_of(&mut ns4);
        assert!(matches!(el4.update(&mut ctx4), Err(FeaError::BadArgs(_))));
    }

    #[test]
    fn clone_box_is_independent() {
        let mut el = beam([0.0, 0.0, 1.0]);
        let mut ns = nodes([100.0, 0.0, 0.0]);
        ns.get_mut(&2).unwrap().disp[1] = 0.5;
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        let mut other = el.clone_box();
        let mut ns2 = nodes([100.0, 0.0, 0.0]);
        ns2.get_mut(&2).unwrap().disp[1] = 0.5;
        let mut ctx2 = ctx_of(&mut ns2);
        other.update(&mut ctx2).unwrap();
        assert!((el.axial_force().unwrap()).abs() < 1e-12);
        assert!(other.axial_force().unwrap().abs() < 1e-12);
        // 克隆后修改不影响原对象缓存
        el.revert_to_last_commit().unwrap();
        assert_eq!(el.basic_force(), [0.0; NDOF]);
        assert!(other.basic_force().unwrap()[1] != 0.0);
    }

    #[test]
    fn mass_lumped_consistent_formula_clone_and_validation() {
        // M3-07：m = rho·A·L；集中每节点平动 m/2、转动 0；一致轴向 / 两平面弯曲（无扭转项）
        let l = 100.0f64;
        let rho = 0.02;
        let m = rho * A * l;
        let mut ns = nodes([l, 0.0, 0.0]);
        let mut ctx = ctx_of(&mut ns);
        // 集中
        let mut el = beam([0.0, 0.0, 1.0]).with_mass(rho, false).unwrap();
        assert!(el.has_mass());
        let mut ml = Matrix::zeros(NDOF, NDOF);
        el.mass_matrix(&mut ctx, &mut ml).unwrap();
        for a in 0..NDOF {
            for b in 0..NDOF {
                let want = if a == b && [0usize, 1, 2, 6, 7, 8].contains(&a) {
                    m / 2.0
                } else {
                    0.0
                };
                assert!((ml[a][b] - want).abs() < 1e-12, "lumped [{a}][{b}]");
            }
        }
        // 一致（直梁沿 x、vecxz=[0,0,1] → 局部 = 全局）
        let mut el = beam([0.0, 0.0, 1.0]).with_mass(rho, true).unwrap();
        let mut mc = Matrix::zeros(NDOF, NDOF);
        el.mass_matrix(&mut ctx, &mut mc).unwrap();
        let mm = m / 420.0;
        assert!((mc[0][0] - m / 3.0).abs() < 1e-12);
        assert!((mc[0][6] - m / 6.0).abs() < 1e-12);
        // xy 弯曲 (v,θz) = dof 1,5,7,11
        assert!((mc[1][1] - mm * 156.0).abs() < 1e-12);
        assert!((mc[1][5] - mm * 22.0 * l).abs() < 1e-12);
        assert!((mc[1][7] - mm * 54.0).abs() < 1e-12);
        assert!((mc[1][11] + mm * 13.0 * l).abs() < 1e-12);
        // xz 弯曲 (w,θy) = dof 2,4,8,10：w↔θy 耦合项反号
        assert!((mc[2][2] - mm * 156.0).abs() < 1e-12);
        assert!((mc[2][4] + mm * 22.0 * l).abs() < 1e-12);
        assert!((mc[2][8] - mm * 54.0).abs() < 1e-12);
        assert!((mc[2][10] - mm * 13.0 * l).abs() < 1e-12);
        // 扭转（θx = 3, 9）全 0
        for k in 0..NDOF {
            assert_eq!(mc[3][k], 0.0);
            assert_eq!(mc[9][k], 0.0);
        }
        // 校验与克隆保留
        assert!(matches!(
            beam([0.0, 0.0, 1.0]).with_mass(f64::NAN, false),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            beam([0.0, 0.0, 1.0]).with_mass(-1.0, false),
            Err(FeaError::BadArgs(_))
        ));
        let mut c = el.clone_box();
        let mut cc = Matrix::zeros(NDOF, NDOF);
        c.mass_matrix(&mut ctx, &mut cc).unwrap();
        for a in 0..NDOF {
            for b in 0..NDOF {
                assert_eq!(mc[a][b], cc[a][b]);
            }
        }
    }
}
