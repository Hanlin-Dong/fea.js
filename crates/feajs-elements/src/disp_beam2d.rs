// SPDX-License-Identifier: MIT OR Apache-2.0
//! `DispBeamColumn2D` — 2D 位移法纤维梁柱单元（`ndm = 2, ndf = 3`，`Linear2D` 线性几何）。
//!
//! 位移法（displacement-based）Euler–Bernoulli 梁：沿杆长 `n` 个积分点（`GaussLegendre` / `GaussLobatto`，
//! 见 `integration.rs`），每个积分点一份独立的 `Section2D`（纤维截面，随长度演化塑性）。
//! 给定节点位移 → 基本变形 `q = [δ, θ_i', θ_j']` → 各积分点截面变形 → 截面力/切线 →
//! 基本力 `Q = Σ w_k B_kᵀ s_k`、基本切线 `K_b = L Σ w_k B_kᵀ D_k B_k` → 全局 `f = Gᵀ Q`、`K = Gᵀ K_b G`
//! （`G = A·T`：全局节点位移 → 基本变形；`T` 同 `ElasticBeamColumn2D` 的 `Linear2D` 变换）。
//!
//! 公式出处：Bathe, *Finite Element Procedures* (1996) §5.5、§6.5；Cook, Malkus, Plesha & Witt,
//! *Concepts and Applications of Finite Element Analysis* (2002) Ch. 3；Spacone, Filippou & Taucer (1996),
//! *Fibre beam-column model for non-linear analysis of R/C frames*, Earthquake Eng. Struct. Dyn. 25:711–725
//! （位移法纤维梁的截面变形插值）。完整约定与验证见 `docs/specs/M2-04-disp-beam-column-2d.md`。

use feajs_core::{ElemCtx, Element, FeaError, Matrix, Section2D, StateValue, Tag, Vector};

use crate::integration::IntegrationRule;
use crate::state_util::{
    check_len, check_type, read_fixed, read_matrix, read_vec2_exact, read_vec_exact, state_vec2,
};

/// 积分规则快照（`{ "type": "Legendre"|"Lobatto", "points": n }`）。
pub(crate) fn integration_snapshot(rule: IntegrationRule) -> StateValue {
    let (ty, points) = match rule {
        IntegrationRule::Legendre { points } => ("Legendre", points),
        IntegrationRule::Lobatto { points } => ("Lobatto", points),
    };
    StateValue::obj(vec![
        ("type", StateValue::str(ty)),
        ("points", StateValue::int(points as i64)),
    ])
}

const NDOF: usize = 6;

/// 位移法纤维梁柱单元（2D）。
pub struct DispBeamColumn2D {
    tag: Tag,
    i: Tag,
    j: Tag,
    rule: IntegrationRule,
    pdelta: bool,
    sections: Vec<Box<dyn Section2D>>,
    // 质量参数（M3-07）：rho = 质量密度（0 = 无质量），consistent = 一致质量（false = 集中，默认），
    // area = 截面面积（new() 时取 `section.area()`；各积分点截面由同一原型克隆 → 取原型一次即可；
    // 未知面积 → None，此时仅允许 rho = 0）
    rho: f64,
    consistent: bool,
    area: Option<f64>,
    /// 积分点位置 `ξ_k ∈ [0,1]`（升序）。
    points: Vec<f64>,
    /// 权重 `w_k`（`Σ w = 1`；`∫_0^L f dx = L Σ w_k f(ξ_k)`）。
    weights: Vec<f64>,
    // update() 缓存
    basic_deformation: [f64; 3],
    basic_force: [f64; 3],
    force_global: [f64; NDOF],
    tangent_global: [[f64; NDOF]; NDOF],
    section_deformations: Vec<[f64; 2]>,
    section_forces: Vec<[f64; 2]>,
    // 最近一次 commit 的快照（revert_to_last_commit 恢复查询缓存，与节点/材料回滚一致）
    c_basic_deformation: [f64; 3],
    c_basic_force: [f64; 3],
    c_force_global: [f64; NDOF],
    c_tangent_global: [[f64; NDOF]; NDOF],
    c_section_deformations: Vec<[f64; 2]>,
    c_section_forces: Vec<[f64; 2]>,
}

/// 6×6 变换 `T`：`u_local = T u_global`（与 `ElasticBeamColumn2D` 相同）。
fn transform_matrix(c: f64, s: f64) -> [[f64; NDOF]; NDOF] {
    let mut t = [[0.0; NDOF]; NDOF];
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
}

impl DispBeamColumn2D {
    /// 构造：`i != j`；截面原型按积分点数克隆（每点独立状态）；积分规则校验（`points_weights`）。
    pub fn new(
        tag: Tag,
        i: Tag,
        j: Tag,
        section: Box<dyn Section2D>,
        rule: IntegrationRule,
    ) -> Result<Self, FeaError> {
        if i == j {
            return Err(FeaError::bad_args(format!(
                "DispBeamColumn2D {tag}: i and j must be different nodes"
            )));
        }
        let pw = rule.points_weights()?;
        let n = pw.len();
        let points: Vec<f64> = pw.iter().map(|x| x.0).collect();
        let weights: Vec<f64> = pw.iter().map(|x| x.1).collect();
        let area = section.area();
        let sections: Vec<Box<dyn Section2D>> = (0..n).map(|_| section.clone_box()).collect();
        Ok(Self {
            tag,
            i,
            j,
            rule,
            pdelta: false,
            sections,
            rho: 0.0,
            consistent: false,
            area,
            points,
            weights,
            basic_deformation: [0.0; 3],
            basic_force: [0.0; 3],
            force_global: [0.0; NDOF],
            tangent_global: [[0.0; NDOF]; NDOF],
            section_deformations: vec![[0.0; 2]; n],
            section_forces: vec![[0.0; 2]; n],
            c_basic_deformation: [0.0; 3],
            c_basic_force: [0.0; 3],
            c_force_global: [0.0; NDOF],
            c_tangent_global: [[0.0; NDOF]; NDOF],
            c_section_deformations: vec![[0.0; 2]; n],
            c_section_forces: vec![[0.0; 2]; n],
        })
    }

    fn require_frame(&self, ctx: &ElemCtx) -> Result<(), FeaError> {
        if ctx.ndm != 2 || ctx.ndf != 3 {
            return Err(FeaError::bad_args(format!(
                "DispBeamColumn2D {}: requires ndm=2, ndf=3 (got ndm={}, ndf={})",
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
                "DispBeamColumn2D {}: zero length (nodes {} and {} at the same point)",
                self.tag, self.i, self.j
            )));
        }
        Ok((l, dx / l, dy / l))
    }

    fn node_disp(&self, ctx: &ElemCtx, tag: Tag) -> Result<[f64; 3], FeaError> {
        let n = ctx
            .nodes
            .get(&tag)
            .ok_or(FeaError::NotFound { kind: "node", tag })?;
        Ok([n.disp[0], n.disp[1], n.disp[2]])
    }

    /// `PDelta2D` 几何变换（P-Δ 几何刚度，M2-05b）。
    pub fn with_pdelta(mut self, pdelta: bool) -> Self {
        self.pdelta = pdelta;
        self
    }

    /// 质量参数（M3-07）：`rho` = **质量密度**（有限、`≥ 0`；`0` = 无质量），`consistent` = 一致质量
    /// （`false` = 集中，默认）。总质量 `m = rho·area·L`，`area = Σ 纤维 A`（`Section2D::area()`）。
    /// `rho > 0` 且截面面积未知（`area() == None` 或 `≤ 0`）→ `badArgs`；`rho = 0` 总是允许。
    /// 局部 6×6 集中/一致质量矩阵与 `ElasticBeamColumn2D` 相同（Euler–Bernoulli，无转动惯量项）。
    pub fn with_mass(mut self, rho: f64, consistent: bool) -> Result<Self, FeaError> {
        if !rho.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "DispBeamColumn2D {}: rho = {rho}",
                self.tag
            )));
        }
        if rho < 0.0 {
            return Err(FeaError::bad_args(format!(
                "DispBeamColumn2D {}: rho must be >= 0, got {rho}",
                self.tag
            )));
        }
        if rho > 0.0 && !matches!(self.area, Some(a) if a.is_finite() && a > 0.0) {
            return Err(FeaError::bad_args(format!(
                "DispBeamColumn2D {}: rho requires a section with known area",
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

    /// 截面面积（M3-07：`new()` 时取自截面原型 `area()`；未知 → `None`）。
    pub fn area(&self) -> Option<f64> {
        self.area
    }

    /// 积分点数。
    pub fn num_integration_points(&self) -> usize {
        self.sections.len()
    }

    /// 使用的积分规则。
    pub fn rule(&self) -> IntegrationRule {
        self.rule
    }

    /// 当前基本变形 `[δ, θ_i', θ_j']`。
    pub fn basic_deformation(&self) -> [f64; 3] {
        self.basic_deformation
    }

    /// 当前基本力 `[N, M_i, M_j]`。
    pub fn basic_force(&self) -> [f64; 3] {
        self.basic_force
    }

    /// 各积分点截面力 `[[N_k, M_k]]`。
    pub fn section_forces(&self) -> &[[f64; 2]] {
        &self.section_forces
    }

    /// 各积分点截面变形 `[[ε0_k, κ_k]]`。
    pub fn section_deformations(&self) -> &[[f64; 2]] {
        &self.section_deformations
    }

    fn clear_cache(&mut self) {
        self.basic_deformation = [0.0; 3];
        self.basic_force = [0.0; 3];
        self.force_global = [0.0; NDOF];
        self.tangent_global = [[0.0; NDOF]; NDOF];
        for e in self.section_deformations.iter_mut() {
            *e = [0.0; 2];
        }
        for f in self.section_forces.iter_mut() {
            *f = [0.0; 2];
        }
    }
}

impl Clone for DispBeamColumn2D {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            i: self.i,
            j: self.j,
            rule: self.rule,
            pdelta: self.pdelta,
            sections: self.sections.iter().map(|s| s.clone_box()).collect(),
            rho: self.rho,
            consistent: self.consistent,
            area: self.area,
            points: self.points.clone(),
            weights: self.weights.clone(),
            basic_deformation: self.basic_deformation,
            basic_force: self.basic_force,
            force_global: self.force_global,
            tangent_global: self.tangent_global,
            section_deformations: self.section_deformations.clone(),
            section_forces: self.section_forces.clone(),
            c_basic_deformation: self.c_basic_deformation,
            c_basic_force: self.c_basic_force,
            c_force_global: self.c_force_global,
            c_tangent_global: self.c_tangent_global,
            c_section_deformations: self.c_section_deformations.clone(),
            c_section_forces: self.c_section_forces.clone(),
        }
    }
}

impl Element for DispBeamColumn2D {
    fn type_name(&self) -> &'static str {
        "DispBeamColumn2D"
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
        let (l, c, s) = self.geometry(ctx)?;
        let ui = self.node_disp(ctx, self.i)?;
        let uj = self.node_disp(ctx, self.j)?;
        let d = [ui[0], ui[1], ui[2], uj[0], uj[1], uj[2]];
        // u_local = T d
        let t = transform_matrix(c, s);
        let mut ul = [0.0f64; NDOF];
        for a in 0..NDOF {
            let mut sum = 0.0;
            for b in 0..NDOF {
                sum += t[a][b] * d[b];
            }
            ul[a] = sum;
        }
        let delta = ul[3] - ul[0];
        let psi = (ul[4] - ul[1]) / l;
        let ti = ul[2] - psi;
        let tj = ul[5] - psi;
        let q = [delta, ti, tj];

        let mut qf = [0.0f64; 3];
        let mut kb = [[0.0f64; 3]; 3];
        let n = self.sections.len();
        for k in 0..n {
            let xi = self.points[k];
            let w = self.weights[k];
            let a1 = (6.0 * xi - 4.0) / l;
            let a2 = (6.0 * xi - 2.0) / l;
            let e = [delta / l, a1 * ti + a2 * tj];
            self.sections[k].set_trial_deformation(e)?;
            let sk = self.sections[k].force();
            let dk = self.sections[k].tangent();
            self.section_deformations[k] = e;
            self.section_forces[k] = sk;

            qf[0] += w * sk[0];
            qf[1] += w * sk[1] * (6.0 * xi - 4.0);
            qf[2] += w * sk[1] * (6.0 * xi - 2.0);

            // B = [[1/L, 0, 0], [0, a1, a2]]
            let b = [[1.0 / l, 0.0, 0.0], [0.0, a1, a2]];
            let lw = l * w;
            for r in 0..3 {
                for cidx in 0..3 {
                    let mut sum = 0.0;
                    for p in 0..2 {
                        for m in 0..2 {
                            sum += b[p][r] * dk[p][m] * b[m][cidx];
                        }
                    }
                    kb[r][cidx] += lw * sum;
                }
            }
        }
        self.basic_deformation = q;
        self.basic_force = qf;

        // G = A·T（3×6）：q = A ul，A = [[−1,0,0,1,0,0],[0,1/L,1,0,−1/L,0],[0,1/L,0,0,−1/L,1]]
        let a = [
            [-1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 1.0 / l, 1.0, 0.0, -1.0 / l, 0.0],
            [0.0, 1.0 / l, 0.0, 0.0, -1.0 / l, 1.0],
        ];
        let mut g = [[0.0f64; NDOF]; 3];
        for r in 0..3 {
            for cidx in 0..NDOF {
                let mut sum = 0.0;
                for p in 0..NDOF {
                    sum += a[r][p] * t[p][cidx];
                }
                g[r][cidx] = sum;
            }
        }
        // f_g = Gᵀ Q
        let mut fg = [0.0f64; NDOF];
        for cidx in 0..NDOF {
            let mut sum = 0.0;
            for r in 0..3 {
                sum += g[r][cidx] * qf[r];
            }
            fg[cidx] = sum;
        }
        self.force_global = fg;
        // K_g = Gᵀ K_b G
        let mut kg = [[0.0f64; NDOF]; NDOF];
        let mut kb_t = [[0.0f64; NDOF]; 3];
        for r in 0..3 {
            for cidx in 0..NDOF {
                let mut sum = 0.0;
                for m in 0..3 {
                    sum += kb[r][m] * g[m][cidx];
                }
                kb_t[r][cidx] = sum;
            }
        }
        for r in 0..NDOF {
            for cidx in 0..NDOF {
                let mut sum = 0.0;
                for m in 0..3 {
                    sum += g[m][r] * kb_t[m][cidx];
                }
                kg[r][cidx] = sum;
            }
        }
        self.tangent_global = kg;
        if self.pdelta {
            // P-Δ：f += (N/L)Δ h，K += (N/L) h hᵀ；N = 基本轴力（受拉为正），Δ = v_j' − v_i'
            let h = [s, -c, 0.0, -s, c, 0.0];
            let delta_v = ul[4] - ul[1];
            let nd_l = qf[0] / l;
            for (a, ha) in h.iter().enumerate() {
                self.force_global[a] += nd_l * delta_v * ha;
            }
            for a in 0..NDOF {
                for b in 0..NDOF {
                    self.tangent_global[a][b] += nd_l * h[a] * h[b];
                }
            }
        }
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        self.require_frame(ctx)?;
        if out.rows() != NDOF || out.cols() != NDOF {
            return Err(FeaError::bad_args(format!(
                "DispBeamColumn2D {}: tangent_stiff expects a {NDOF}x{NDOF} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        for a in 0..NDOF {
            for b in 0..NDOF {
                out[a][b] = self.tangent_global[a][b];
            }
        }
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        self.require_frame(ctx)?;
        if out.len() != NDOF {
            return Err(FeaError::bad_args(format!(
                "DispBeamColumn2D {}: resisting_force expects a vector of len {NDOF}, got {}",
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
        for s in self.sections.iter_mut() {
            s.commit_state()?;
        }
        // 快照：revert_to_last_commit 恢复查询缓存用（与节点位移/材料回滚保持一致）
        self.c_basic_deformation = self.basic_deformation;
        self.c_basic_force = self.basic_force;
        self.c_force_global = self.force_global;
        self.c_tangent_global = self.tangent_global;
        self.c_section_deformations = self.section_deformations.clone();
        self.c_section_forces = self.section_forces.clone();
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        for s in self.sections.iter_mut() {
            s.revert_to_last_commit()?;
        }
        // 恢复最近 commit 的查询缓存（不是清零、也不是保留失败 trial 值）
        self.basic_deformation = self.c_basic_deformation;
        self.basic_force = self.c_basic_force;
        self.force_global = self.c_force_global;
        self.tangent_global = self.c_tangent_global;
        self.section_deformations = self.c_section_deformations.clone();
        self.section_forces = self.c_section_forces.clone();
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        for s in self.sections.iter_mut() {
            s.revert_to_start()?;
        }
        self.clear_cache();
        self.c_basic_deformation = [0.0; 3];
        self.c_basic_force = [0.0; 3];
        self.c_force_global = [0.0; NDOF];
        self.c_tangent_global = [[0.0; NDOF]; NDOF];
        for e in self.c_section_deformations.iter_mut() {
            *e = [0.0; 2];
        }
        for f in self.c_section_forces.iter_mut() {
            *f = [0.0; 2];
        }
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

    fn section_force(&self) -> Option<Vec<f64>> {
        Some(self.section_forces.iter().flatten().copied().collect())
    }

    fn section_deformation(&self) -> Option<Vec<f64>> {
        Some(
            self.section_deformations
                .iter()
                .flatten()
                .copied()
                .collect(),
        )
    }

    fn has_mass(&self) -> bool {
        self.rho > 0.0
    }

    #[allow(clippy::needless_range_loop)]
    fn mass_matrix(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        if out.rows() != NDOF || out.cols() != NDOF {
            return Err(FeaError::bad_args(format!(
                "DispBeamColumn2D {}: mass_matrix expects a {NDOF}x{NDOF} matrix, got {}x{}",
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
        let area = match self.area {
            Some(a) if a.is_finite() && a > 0.0 => a,
            _ => {
                return Err(FeaError::bad_args(format!(
                    "DispBeamColumn2D {}: rho requires a section with known area",
                    self.tag
                )))
            }
        };
        let (l, c, s) = self.geometry(ctx)?;
        let m = self.rho * area * l;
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
        let sections = self
            .sections
            .iter()
            .map(|s| s.snapshot())
            .collect::<Result<Vec<_>, _>>()?;
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("DispBeamColumn2D")),
            ("tag", StateValue::int(self.tag as i64)),
            ("i", StateValue::int(self.i as i64)),
            ("j", StateValue::int(self.j as i64)),
            ("integration", integration_snapshot(self.rule)),
            ("pdelta", StateValue::bool(self.pdelta)),
            ("rho", StateValue::num(self.rho)),
            ("consistent", StateValue::bool(self.consistent)),
            ("sections", StateValue::arr(sections)),
            (
                "state",
                StateValue::obj(vec![
                    ("points", StateValue::f64s(&self.points)),
                    ("weights", StateValue::f64s(&self.weights)),
                    (
                        "basicDeformation",
                        StateValue::f64s(&self.basic_deformation),
                    ),
                    ("basicForce", StateValue::f64s(&self.basic_force)),
                    ("forceGlobal", StateValue::f64s(&self.force_global)),
                    (
                        "tangentGlobal",
                        StateValue::f64_matrix(&self.tangent_global),
                    ),
                    (
                        "sectionDeformations",
                        state_vec2(&self.section_deformations),
                    ),
                    ("sectionForces", state_vec2(&self.section_forces)),
                    (
                        "cBasicDeformation",
                        StateValue::f64s(&self.c_basic_deformation),
                    ),
                    ("cBasicForce", StateValue::f64s(&self.c_basic_force)),
                    ("cForceGlobal", StateValue::f64s(&self.c_force_global)),
                    (
                        "cTangentGlobal",
                        StateValue::f64_matrix(&self.c_tangent_global),
                    ),
                    (
                        "cSectionDeformations",
                        state_vec2(&self.c_section_deformations),
                    ),
                    ("cSectionForces", state_vec2(&self.c_section_forces)),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "DispBeamColumn2D snapshot",
            &[
                "type",
                "tag",
                "i",
                "j",
                "integration",
                "pdelta",
                "rho",
                "consistent",
                "sections",
                "state",
            ],
        )?;
        let secs = snapshot.req_arr("sections")?;
        if secs.len() != self.sections.len() {
            return Err(FeaError::bad_args(format!(
                "DispBeamColumn2D snapshot: section count {} does not match element ({})",
                secs.len(),
                self.sections.len()
            )));
        }
        for (i, (sec, snap)) in self.sections.iter_mut().zip(secs.iter()).enumerate() {
            check_type(
                snap,
                sec.type_name(),
                &format!("DispBeamColumn2D section {i}"),
            )?;
            sec.restore_state(snap)?;
        }
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "DispBeamColumn2D state",
            &[
                "points",
                "weights",
                "basicDeformation",
                "basicForce",
                "forceGlobal",
                "tangentGlobal",
                "sectionDeformations",
                "sectionForces",
                "cBasicDeformation",
                "cBasicForce",
                "cForceGlobal",
                "cTangentGlobal",
                "cSectionDeformations",
                "cSectionForces",
            ],
        )?;
        let n = self.sections.len();
        self.points = read_vec_exact(st.req("points")?, "DispBeamColumn2D points", n)?;
        self.weights = read_vec_exact(st.req("weights")?, "DispBeamColumn2D weights", n)?;
        let expected = self.rule.points_weights()?;
        for (k, ((px, wx), (gp, gw))) in expected
            .iter()
            .zip(self.points.iter().zip(self.weights.iter()))
            .enumerate()
        {
            if *px != *gp {
                return Err(FeaError::bad_args(format!(
                    "DispBeamColumn2D snapshot: points[{k}] = {gp} does not match integration rule ({px})"
                )));
            }
            if *wx != *gw {
                return Err(FeaError::bad_args(format!(
                    "DispBeamColumn2D snapshot: weights[{k}] = {gw} does not match integration rule ({wx})"
                )));
            }
        }
        check_len("DispBeamColumn2D points", self.points.len(), n)?;
        self.basic_deformation = read_fixed::<3>(
            st.req("basicDeformation")?,
            "DispBeamColumn2D basicDeformation",
        )?;
        self.basic_force = read_fixed::<3>(st.req("basicForce")?, "DispBeamColumn2D basicForce")?;
        self.force_global =
            read_fixed::<NDOF>(st.req("forceGlobal")?, "DispBeamColumn2D forceGlobal")?;
        self.tangent_global =
            read_matrix::<NDOF, NDOF>(st.req("tangentGlobal")?, "DispBeamColumn2D tangentGlobal")?;
        self.section_deformations = read_vec2_exact(
            st.req("sectionDeformations")?,
            "DispBeamColumn2D sectionDeformations",
            n,
        )?;
        self.section_forces = read_vec2_exact(
            st.req("sectionForces")?,
            "DispBeamColumn2D sectionForces",
            n,
        )?;
        self.c_basic_deformation = read_fixed::<3>(
            st.req("cBasicDeformation")?,
            "DispBeamColumn2D cBasicDeformation",
        )?;
        self.c_basic_force =
            read_fixed::<3>(st.req("cBasicForce")?, "DispBeamColumn2D cBasicForce")?;
        self.c_force_global =
            read_fixed::<NDOF>(st.req("cForceGlobal")?, "DispBeamColumn2D cForceGlobal")?;
        self.c_tangent_global = read_matrix::<NDOF, NDOF>(
            st.req("cTangentGlobal")?,
            "DispBeamColumn2D cTangentGlobal",
        )?;
        self.c_section_deformations = read_vec2_exact(
            st.req("cSectionDeformations")?,
            "DispBeamColumn2D cSectionDeformations",
            n,
        )?;
        self.c_section_forces = read_vec2_exact(
            st.req("cSectionForces")?,
            "DispBeamColumn2D cSectionForces",
            n,
        )?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::needless_range_loop)]
    use super::*;
    use crate::integration::IntegrationRule;
    use feajs_core::Node;
    use feajs_core::NodeMap;
    use feajs_materials::{Elastic, FiberSection2D};

    fn nodes(x2: f64, y2: f64) -> NodeMap {
        let mut m = NodeMap::default();
        m.insert(1, Node::new(1, vec![0.0, 0.0], 3));
        m.insert(2, Node::new(2, vec![x2, y2], 3));
        m
    }

    /// 弹性纤维截面：2 根纤维 y=±1, A=1, E=1000 → EA = 2000, EI = 2000。
    fn elastic_section() -> Box<dyn Section2D> {
        Box::new(
            FiberSection2D::new(vec![
                (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
                (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
            ])
            .unwrap(),
        )
    }

    fn beam(rule: IntegrationRule) -> DispBeamColumn2D {
        DispBeamColumn2D::new(1, 1, 2, elastic_section(), rule).unwrap()
    }

    fn ctx_of(m: &mut NodeMap) -> ElemCtx<'_> {
        ElemCtx {
            nodes: m,
            ndm: 2,
            ndf: 3,
        }
    }

    /// 解析 Euler–Bernoulli 刚度（EA=2000, EI=2000, L）：与 `ElasticBeamColumn2D(2, 1000, 2)` 同。
    fn k_exact(l: f64) -> [[f64; 6]; 6] {
        let ea = 2000.0;
        let ei = 2000.0;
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

    #[test]
    fn elastic_stiffness_matches_euler_bernoulli_for_exact_rules() {
        // 水平（c=1,s=0）与斜梁 (3,4)：Legendre n≥2 / Lobatto n≥3 均精确积分（B 线性、BᵀDB 二次）
        let pts: [(f64, f64); 2] = [(120.0, 0.0), (3.0, 4.0)];
        for &(x2, y2) in &pts {
            let l: f64 = (x2 * x2 + y2 * y2).sqrt();
            for rule in [
                IntegrationRule::Legendre { points: 2 },
                IntegrationRule::Legendre { points: 3 },
                IntegrationRule::Legendre { points: 5 },
                IntegrationRule::Lobatto { points: 3 },
                IntegrationRule::Lobatto { points: 4 },
                IntegrationRule::Lobatto { points: 5 },
            ] {
                let mut ns = nodes(x2, y2);
                let mut el = beam(rule);
                let mut ctx = ctx_of(&mut ns);
                let mut k = Matrix::zeros(6, 6);
                el.update(&mut ctx).unwrap();
                el.tangent_stiff(&mut ctx, &mut k).unwrap();
                // 水平：K == k_exact；斜梁：K = Tᵀ k_exact T
                let t = transform_matrix(x2 / l, y2 / l);
                let ke = k_exact(l);
                for r in 0..6 {
                    for c in 0..6 {
                        let want = if (x2 - 120.0).abs() < 1e-12 {
                            ke[r][c]
                        } else {
                            // Tᵀ ke T
                            let mut a = 0.0;
                            for p in 0..6 {
                                for q in 0..6 {
                                    a += t[p][r] * ke[p][q] * t[q][c];
                                }
                            }
                            a
                        };
                        assert!(
                            (k[r][c] - want).abs() < 1e-8 * (1.0 + want.abs()),
                            "rule {rule:?} at ({x2},{y2}) K[{r}][{c}] = {} vs {want}",
                            k[r][c]
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn lobatto_two_points_under_integrates_curvature_quadratic() {
        // Lobatto 2（ξ=0,1，w=1/2）：BᵀDB 二次不精确 → M 块刚度 10EI/L 而非 4EI/L
        let mut ns = nodes(120.0, 0.0);
        let mut el = beam(IntegrationRule::Lobatto { points: 2 });
        let mut ctx = ctx_of(&mut ns);
        let mut k = Matrix::zeros(6, 6);
        el.update(&mut ctx).unwrap();
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        let ei = 2000.0;
        let l = 120.0;
        // K[2][2]（θi）: L·½·[(−4/L)² + (2/L)²]·EI = 10EI/L
        assert!((k[2][2] - 10.0 * ei / l).abs() < 1e-8, "k22 = {}", k[2][2]);
        // K[2][5]: L·½·[(−4)(−2) + (2)(4)]/L²·EI = 8EI/L
        assert!((k[2][5] - 8.0 * ei / l).abs() < 1e-8, "k25 = {}", k[2][5]);
    }

    #[test]
    fn horizontal_cantilever_state_for_elastic_section() {
        // 悬臂 (0,0)-(120,0)，弹性截面 EA=EI=2000；位移状态 u2 = [0, −1.92, −0.024]
        //（几何上 q=[0, 0.016, −0.008]；力按 EI=2000 缩放 → 对应 golden 1200 的 1/1500）
        let mut ns = nodes(120.0, 0.0);
        ns.get_mut(&2)
            .unwrap()
            .disp
            .copy_from_slice(&[0.0, -1.92, -0.024]);
        let mut el = beam(IntegrationRule::Legendre { points: 3 });
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        let q = el.basic_deformation();
        assert!(q[0].abs() < 1e-12);
        assert!((q[1] - 0.016).abs() < 1e-12, "q1 = {}", q[1]);
        assert!((q[2] + 0.008).abs() < 1e-12, "q2 = {}", q[2]);
        // Q = [N, M_i, M_j] = EI/L·[0, 4θi' + 2θj', 2θi' + 4θj'] = [0, 0.8, 0]
        let big = el.basic_force();
        assert!(big[0].abs() < 1e-12, "N = {}", big[0]);
        assert!((big[1] - 0.8).abs() < 1e-10, "Mi = {}", big[1]);
        assert!(big[2].abs() < 1e-10, "Mj = {}", big[2]);
        // 全局节点力：f_vi = (Mi+Mj)/L = 1/150，f_θi = 0.8，f_vj = −1/150，f_θj = 0
        let mut f = Vector::zeros(6);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        assert!(f[0].abs() < 1e-12);
        assert!((f[1] - 0.8 / 120.0).abs() < 1e-10, "f_vi = {}", f[1]);
        assert!((f[2] - 0.8).abs() < 1e-10);
        assert!((f[3]).abs() < 1e-12);
        assert!((f[4] + 0.8 / 120.0).abs() < 1e-10);
        assert!((f[5]).abs() < 1e-10);
        assert!((el.axial_force().unwrap()).abs() < 1e-12);
        // 截面查询：3 点 × [N, M]；κ(ξ) = ((6ξ−4)0.016 + (6ξ−2)(−0.008))/120 = −0.0004(1−ξ)
        let sf = Element::section_force(&el).unwrap();
        assert_eq!(sf.len(), 6);
        let sd = Element::section_deformation(&el).unwrap();
        assert_eq!(sd.len(), 6);
        for k in 0..3 {
            let xi = el.points[k];
            assert!(sf[2 * k].abs() < 1e-12);
            assert!(
                (sf[2 * k + 1] + 0.8 * (1.0 - xi)).abs() < 1e-10,
                "M(ξ={xi}) = {} (expect −0.8(1−ξ))",
                sf[2 * k + 1]
            );
            assert!(sd[2 * k].abs() < 1e-12);
            assert!((sd[2 * k + 1] + 0.0004 * (1.0 - xi)).abs() < 1e-12);
        }
    }

    #[test]
    fn nonlinear_state_rolls_back_with_revert() {
        // FiberSection2D + Steel01：验证截面/材料状态与查询缓存（basicForce 等）都随 revert 回滚到最近 commit。
        use feajs_materials::Steel01;
        let sec = FiberSection2D::new(vec![
            (
                1.0,
                0.0,
                1.0,
                Box::new(Steel01::new(10.0, 1000.0, 0.05).unwrap()),
            ),
            (
                -1.0,
                0.0,
                1.0,
                Box::new(Steel01::new(10.0, 1000.0, 0.05).unwrap()),
            ),
        ])
        .unwrap();
        let mut el = DispBeamColumn2D::new(
            1,
            1,
            2,
            Box::new(sec),
            IntegrationRule::Lobatto { points: 3 },
        )
        .unwrap();
        // 轴向拉伸到位移 δ=0.15（截面 ε=0.0015 → σ=1.5 < Fy=10 弹性）
        let mut ns = nodes(100.0, 0.0);
        ns.get_mut(&2).unwrap().disp[0] = 0.15;
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        el.commit_state().unwrap();
        let q0 = el.basic_force();
        assert!((q0[0] - 3.0).abs() < 1e-9, "N0 = {}", q0[0]);
        // 更大拉伸（进入塑性）：δ=3.0 → ε=0.03 → ε_p=0.02, σ=11（两纤维）；Q_N=22
        ctx.nodes.get_mut(&2).unwrap().disp[0] = 3.0;
        el.update(&mut ctx).unwrap();
        let q1 = el.basic_force();
        assert!((q1[0] - 22.0).abs() < 1e-8, "N1 = {}", q1[0]);
        // revert → 查询缓存回到最近 commit 的 q0（不是清零、也不是失败 trial 的 q1）；重新 update → 仍为 q0
        let mut ns = nodes(100.0, 0.0);
        ns.get_mut(&2).unwrap().disp[0] = 0.15;
        let mut ctx = ctx_of(&mut ns);
        el.revert_to_last_commit().unwrap();
        assert_eq!(el.basic_force(), q0);
        assert_eq!(el.basic_deformation(), [0.15, 0.0, 0.0]);
        assert!(
            (el.force_global[0] + 3.0).abs() < 1e-9,
            "f = {:?}",
            el.force_global
        );
        el.update(&mut ctx).unwrap();
        let q2 = el.basic_force();
        assert!((q2[0] - q0[0]).abs() < 1e-9, "N after revert = {}", q2[0]);
    }

    #[test]
    fn errors_bad_rule_geometry_frame_and_constructor() {
        // i == j
        assert!(matches!(
            DispBeamColumn2D::new(
                1,
                1,
                1,
                elastic_section(),
                IntegrationRule::Legendre { points: 3 }
            ),
            Err(FeaError::BadArgs(_))
        ));
        // 规则点数越界
        assert!(matches!(
            DispBeamColumn2D::new(
                1,
                1,
                2,
                elastic_section(),
                IntegrationRule::Legendre { points: 0 }
            ),
            Err(FeaError::BadArgs(_))
        ));
        // 零长度
        let mut ns = nodes(0.0, 0.0);
        let mut el = beam(IntegrationRule::Lobatto { points: 3 });
        let mut ctx = ctx_of(&mut ns);
        assert!(matches!(el.update(&mut ctx), Err(FeaError::BadArgs(_))));
        // 非 2/3 模型
        let mut ns2 = nodes(1.0, 0.0);
        let mut ctx2 = ElemCtx {
            nodes: &mut ns2,
            ndm: 2,
            ndf: 2,
        };
        assert!(matches!(el.update(&mut ctx2), Err(FeaError::BadArgs(_))));
        // 缺节点
        let mut ns3 = NodeMap::default();
        ns3.insert(1, Node::new(1, vec![0.0, 0.0], 3));
        let mut ctx3 = ctx_of(&mut ns3);
        assert!(matches!(
            el.update(&mut ctx3),
            Err(FeaError::NotFound {
                kind: "node",
                tag: 2
            })
        ));
    }

    #[test]
    fn clone_box_is_independent() {
        let mut el = beam(IntegrationRule::Legendre { points: 3 });
        let mut ns = nodes(120.0, 0.0);
        ns.get_mut(&2).unwrap().disp[2] = 0.01;
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        let mut other = el.clone_box();
        let mut ns2 = nodes(120.0, 0.0);
        let mut ctx2 = ctx_of(&mut ns2);
        other.update(&mut ctx2).unwrap();
        // clone 的截面状态独立：修改 clone 不影响原单元的截面查询
        let s_before = el.section_deformation().unwrap();
        other.commit_state().unwrap();
        assert_eq!(el.section_deformation().unwrap(), s_before);
    }

    /// 未覆盖 `area()` 的截面（默认 `None`）：未知面积。
    struct NoAreaSection;
    impl Section2D for NoAreaSection {
        fn type_name(&self) -> &'static str {
            "NoAreaSection"
        }
        fn set_trial_deformation(&mut self, _e: [f64; 2]) -> Result<(), FeaError> {
            Ok(())
        }
        fn deformation(&self) -> [f64; 2] {
            [0.0, 0.0]
        }
        fn force(&self) -> [f64; 2] {
            [0.0, 0.0]
        }
        fn tangent(&self) -> [[f64; 2]; 2] {
            [[2000.0, 0.0], [0.0, 2000.0]]
        }
        fn commit_state(&mut self) -> Result<(), FeaError> {
            Ok(())
        }
        fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
            Ok(())
        }
        fn revert_to_start(&mut self) -> Result<(), FeaError> {
            Ok(())
        }
        fn clone_box(&self) -> Box<dyn Section2D> {
            Box::new(NoAreaSection)
        }
    }

    #[test]
    fn mass_matrix_matches_eb2d_unknown_area_rejected_and_clone_preserves() {
        // M3-07：纤维截面 ΣA=2（EA=EI=2000）↔ EB2D(A=2,E=1000,I=2)；m = rho·area·L
        let rho = 0.02;
        for consistent in [false, true] {
            let mut ns = nodes(3.0, 4.0);
            let mut ctx = ctx_of(&mut ns);
            let mut eb = crate::beam2d::ElasticBeamColumn2D::new(1, 1, 2, 2.0, 1000.0, 2.0)
                .unwrap()
                .with_mass(rho, consistent)
                .unwrap();
            let mut m_eb = Matrix::zeros(6, 6);
            eb.mass_matrix(&mut ctx, &mut m_eb).unwrap();
            let mut el = DispBeamColumn2D::new(
                1,
                1,
                2,
                elastic_section(),
                IntegrationRule::Legendre { points: 3 },
            )
            .unwrap()
            .with_mass(rho, consistent)
            .unwrap();
            assert!(el.has_mass());
            assert_eq!(el.area(), Some(2.0));
            let mut m = Matrix::zeros(6, 6);
            el.mass_matrix(&mut ctx, &mut m).unwrap();
            for r in 0..6 {
                for c in 0..6 {
                    assert!(
                        (m[r][c] - m_eb[r][c]).abs() < 1e-12,
                        "consistent={consistent} M[{r}][{c}]: {} vs {}",
                        m[r][c],
                        m_eb[r][c]
                    );
                }
            }
            // clone_box 保留质量参数（矩阵一致）
            let mut c = el.clone_box();
            assert!(c.has_mass());
            let mut mc = Matrix::zeros(6, 6);
            c.mass_matrix(&mut ctx, &mut mc).unwrap();
            for r in 0..6 {
                for k in 0..6 {
                    assert_eq!(m[r][k], mc[r][k]);
                }
            }
        }
        // rho = 0：无质量（has_mass false，矩阵全 0）
        let mut ns = nodes(3.0, 4.0);
        let mut ctx = ctx_of(&mut ns);
        let mut el = beam(IntegrationRule::Legendre { points: 3 })
            .with_mass(0.0, true)
            .unwrap();
        assert!(!el.has_mass());
        let mut m0 = Matrix::zeros(6, 6);
        el.mass_matrix(&mut ctx, &mut m0).unwrap();
        assert!((0..6).all(|r| (0..6).all(|c| m0[r][c] == 0.0)));
        // 未知面积截面：rho > 0 → badArgs；rho = 0 允许
        let mut na = DispBeamColumn2D::new(
            1,
            1,
            2,
            Box::new(NoAreaSection),
            IntegrationRule::Legendre { points: 2 },
        )
        .unwrap();
        assert_eq!(na.area(), None);
        let e = na.clone().with_mass(rho, false).err().unwrap();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("known area"), "{e}");
        let e = na.clone().with_mass(f64::NAN, false).err().unwrap();
        assert_eq!(e.code(), "nonFinite");
        let e = na.clone().with_mass(-1.0, false).err().unwrap();
        assert_eq!(e.code(), "badArgs");
        na = na.with_mass(0.0, false).unwrap();
        assert!(!na.has_mass());
    }
}
