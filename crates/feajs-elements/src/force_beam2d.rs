// SPDX-License-Identifier: MIT OR Apache-2.0
//! `ForceBeamColumn2D` — 2D 力法（柔度法）纤维梁柱单元（`ndm = 2, ndf = 3`，`Linear2D` 线性几何 + 可选 `PDelta2D`）。
//!
//! 力法（flexibility formulation；Spacone, Filippou & Taucer 1996, *Earthquake Eng. Struct. Dyn.* 25:711–725）：
//! 基本未知量 = 基本力 `Q = [N, M_i, M_j]`；截面力由平衡插值得到
//! `s(ξ) = b(ξ) Q`，`b(ξ) = [[1, 0, 0], [0, −(1−ξ), ξ]]`；截面变形 `e(ξ)` 由截面本构反解（`s(e(ξ)) = b(ξ)Q`）。
//! 相容条件（单元状态确定的内迭代，Newton）：
//! ```text
//! g(Q) = L·Σ_k w_k b(ξ_k)ᵀ e_k(Q) − q = 0          （q = [δ, θ_i', θ_j'] 由节点位移经 Linear2D 变换）
//! dg/dQ = F(Q) = L·Σ_k w_k b(ξ_k)ᵀ f_k b(ξ_k)       （f_k = D_k⁻¹ 截面柔度）
//! Q ← Q − F⁻¹ g
//! ```
//! 收敛后：`K_b = F⁻¹`，`f_global = Gᵀ Q`，`K_global = Gᵀ K_b G`（`G = A·T`，同位移法）。
//! `PDelta2D`：另加 `f += (N/L)Δ h`、`K += (N/L) h hᵀ`（`h = [s, −c, 0, −s, c, 0]`，`Δ = h·d`）。
//!
//! 完整约定、golden 与误差见 `docs/specs/M2-05b-force-beam-and-pdelta.md`。

use feajs_core::{ElemCtx, Element, FeaError, Matrix, Section2D, StateValue, Tag, Vector};

use crate::disp_beam2d::integration_snapshot;
use crate::integration::IntegrationRule;
use crate::state_util::{
    check_len, check_type, read_fixed, read_matrix, read_vec2_exact, read_vec_exact, state_vec2,
};

const NDOF: usize = 6;
const MAX_ELEM_ITER: usize = 60;
const MAX_SEC_ITER: usize = 50;

/// 力法纤维梁柱单元（2D）。
pub struct ForceBeamColumn2D {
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
    points: Vec<f64>,
    weights: Vec<f64>,
    /// committed 基本力 / 基本变形 / 基本切线刚度（下一次状态确定的预测初值；commit 时更新）
    c_basic_force: [f64; 3],
    c_basic_deformation: [f64; 3],
    c_kb: [[f64; 3]; 3],
    /// 最近一次收敛的基本切线刚度 `K_b = F⁻¹`
    k_b: [[f64; 3]; 3],
    // update() 缓存
    basic_deformation: [f64; 3],
    basic_force: [f64; 3],
    force_global: [f64; NDOF],
    tangent_global: [[f64; NDOF]; NDOF],
    section_deformations: Vec<[f64; 2]>,
    section_forces: Vec<[f64; 2]>,
    // 最近一次 commit 的查询缓存快照（revert_to_last_commit 恢复）
    c_force_global: [f64; NDOF],
    c_tangent_global: [[f64; NDOF]; NDOF],
    c_section_deformations: Vec<[f64; 2]>,
    c_section_forces: Vec<[f64; 2]>,
}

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

fn inv3(m: [[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if !det.is_finite() || det.abs() <= 1e-300 {
        return None;
    }
    let inv_det = 1.0 / det;
    let mut out = [[0.0; 3]; 3];
    out[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_det;
    out[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det;
    out[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det;
    out[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_det;
    out[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det;
    out[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det;
    out[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_det;
    out[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det;
    out[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det;
    Some(out)
}

fn mat3_vec3(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// 截面本构反解：给定截面力 `target = [N, M]`，Newton 求 `e = [ε0, κ]` 使 `section.force(e) = target`。
fn solve_section(
    sec: &mut dyn Section2D,
    target: [f64; 2],
    e: &mut [f64; 2],
) -> Result<(), FeaError> {
    let tol0 = 1e-10 * (1.0 + target[0].abs());
    let tol1 = 1e-10 * (1.0 + target[1].abs());
    for _ in 0..MAX_SEC_ITER {
        sec.set_trial_deformation(*e)?;
        let f = sec.force();
        let r = [target[0] - f[0], target[1] - f[1]];
        if r[0].abs() <= tol0 && r[1].abs() <= tol1 {
            return Ok(());
        }
        let k = sec.tangent();
        let det = k[0][0] * k[1][1] - k[0][1] * k[1][0];
        if !det.is_finite() || det.abs() <= 1e-300 {
            return Err(FeaError::Singular {
                stage: "sectionTangent",
            });
        }
        let de0 = (k[1][1] * r[0] - k[0][1] * r[1]) / det;
        let de1 = (-k[1][0] * r[0] + k[0][0] * r[1]) / det;
        e[0] += de0;
        e[1] += de1;
        if !e[0].is_finite() || !e[1].is_finite() {
            return Err(FeaError::Convergence {
                iter: MAX_SEC_ITER,
                norm: f64::INFINITY,
                test: "sectionInverse",
            });
        }
    }
    Err(FeaError::Convergence {
        iter: MAX_SEC_ITER,
        norm: f64::NAN,
        test: "sectionInverse",
    })
}

/// 给定基本力 `Q`，反解各积分点截面变形 `e_k` 并返回相容残差 `g0 = L Σ w bᵀ e_k`（调用方减 `q`）
/// 与柔度矩阵 `F = L Σ w bᵀ f_k b`。
#[allow(clippy::too_many_arguments)]
fn eval_g(
    sections: &mut [Box<dyn Section2D>],
    points: &[f64],
    weights: &[f64],
    l: f64,
    big_q: &[f64; 3],
    e: &mut [[f64; 2]],
    s_k: &mut [[f64; 2]],
    f_k: &mut [[[f64; 2]; 2]],
) -> Result<([f64; 3], [[f64; 3]; 3]), FeaError> {
    let n = sections.len();
    for k in 0..n {
        let xi = points[k];
        let target = [big_q[0], -(1.0 - xi) * big_q[1] + xi * big_q[2]];
        solve_section(&mut *sections[k], target, &mut e[k])?;
        let sk = sections[k].force();
        let dk = sections[k].tangent();
        let det = dk[0][0] * dk[1][1] - dk[0][1] * dk[1][0];
        if !det.is_finite() || det.abs() <= 1e-300 {
            return Err(FeaError::Singular {
                stage: "sectionTangent",
            });
        }
        let inv_det = 1.0 / det;
        f_k[k] = [
            [dk[1][1] * inv_det, -dk[0][1] * inv_det],
            [-dk[1][0] * inv_det, dk[0][0] * inv_det],
        ];
        s_k[k] = sk;
    }
    let mut g = [0.0f64; 3];
    let mut flex = [[0.0f64; 3]; 3];
    for k in 0..n {
        let xi = points[k];
        let lw = l * weights[k];
        let b = [[1.0, 0.0, 0.0], [0.0, -(1.0 - xi), xi]];
        g[0] += lw * e[k][0];
        g[1] += lw * b[1][1] * e[k][1];
        g[2] += lw * b[1][2] * e[k][1];
        for a in 0..3 {
            for bcol in 0..3 {
                let mut sum = 0.0;
                for p in 0..2 {
                    for m in 0..2 {
                        sum += b[p][a] * f_k[k][p][m] * b[m][bcol];
                    }
                }
                flex[a][bcol] += lw * sum;
            }
        }
    }
    Ok((g, flex))
}

fn vnorm3(v: &[f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

impl ForceBeamColumn2D {
    /// 构造：`i != j`；截面原型按积分点数克隆；积分规则校验。
    pub fn new(
        tag: Tag,
        i: Tag,
        j: Tag,
        section: Box<dyn Section2D>,
        rule: IntegrationRule,
    ) -> Result<Self, FeaError> {
        if i == j {
            return Err(FeaError::bad_args(format!(
                "ForceBeamColumn2D {tag}: i and j must be different nodes"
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
            c_basic_force: [0.0; 3],
            c_basic_deformation: [0.0; 3],
            c_kb: [[0.0; 3]; 3],
            k_b: [[0.0; 3]; 3],
            basic_deformation: [0.0; 3],
            basic_force: [0.0; 3],
            force_global: [0.0; NDOF],
            tangent_global: [[0.0; NDOF]; NDOF],
            section_deformations: vec![[0.0; 2]; n],
            section_forces: vec![[0.0; 2]; n],
            c_force_global: [0.0; NDOF],
            c_tangent_global: [[0.0; NDOF]; NDOF],
            c_section_deformations: vec![[0.0; 2]; n],
            c_section_forces: vec![[0.0; 2]; n],
        })
    }

    /// `PDelta2D` 几何变换（P-Δ 几何刚度项）。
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
                "ForceBeamColumn2D {}: rho = {rho}",
                self.tag
            )));
        }
        if rho < 0.0 {
            return Err(FeaError::bad_args(format!(
                "ForceBeamColumn2D {}: rho must be >= 0, got {rho}",
                self.tag
            )));
        }
        if rho > 0.0 && !matches!(self.area, Some(a) if a.is_finite() && a > 0.0) {
            return Err(FeaError::bad_args(format!(
                "ForceBeamColumn2D {}: rho requires a section with known area",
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

    fn require_frame(&self, ctx: &ElemCtx) -> Result<(), FeaError> {
        if ctx.ndm != 2 || ctx.ndf != 3 {
            return Err(FeaError::bad_args(format!(
                "ForceBeamColumn2D {}: requires ndm=2, ndf=3 (got ndm={}, ndf={})",
                self.tag, ctx.ndm, ctx.ndf
            )));
        }
        Ok(())
    }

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
                "ForceBeamColumn2D {}: zero length (nodes {} and {} at the same point)",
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

    pub fn num_integration_points(&self) -> usize {
        self.sections.len()
    }

    pub fn rule(&self) -> IntegrationRule {
        self.rule
    }

    pub fn basic_deformation(&self) -> [f64; 3] {
        self.basic_deformation
    }

    pub fn basic_force(&self) -> [f64; 3] {
        self.basic_force
    }

    pub fn section_forces(&self) -> &[[f64; 2]] {
        &self.section_forces
    }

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

impl Clone for ForceBeamColumn2D {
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
            c_basic_force: self.c_basic_force,
            c_basic_deformation: self.c_basic_deformation,
            c_kb: self.c_kb,
            k_b: self.k_b,
            basic_deformation: self.basic_deformation,
            basic_force: self.basic_force,
            force_global: self.force_global,
            tangent_global: self.tangent_global,
            section_deformations: self.section_deformations.clone(),
            section_forces: self.section_forces.clone(),
            c_force_global: self.c_force_global,
            c_tangent_global: self.c_tangent_global,
            c_section_deformations: self.c_section_deformations.clone(),
            c_section_forces: self.c_section_forces.clone(),
        }
    }
}

impl Element for ForceBeamColumn2D {
    fn type_name(&self) -> &'static str {
        "ForceBeamColumn2D"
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

        let n = self.sections.len();
        let mut e = self.section_deformations.clone();
        let mut s_k = vec![[0.0f64; 2]; n];
        let mut f_k = vec![[[0.0f64; 2]; 2]; n];

        // 初值：上一收敛态的切线预测 Q = Q_c + K_b,c (q − q_c)
        let dq3 = [
            q[0] - self.c_basic_deformation[0],
            q[1] - self.c_basic_deformation[1],
            q[2] - self.c_basic_deformation[2],
        ];
        let mut big_q = self.c_basic_force;
        for a in 0..3 {
            let mut sum = self.c_basic_force[a];
            for b in 0..3 {
                sum += self.c_kb[a][b] * dq3[b];
            }
            big_q[a] = sum;
        }

        let qnorm = vnorm3(&q);
        let tol_g = 1e-13 * (1.0 + qnorm);
        let eval = eval_g(
            &mut self.sections,
            &self.points,
            &self.weights,
            l,
            &big_q,
            &mut e,
            &mut s_k,
            &mut f_k,
        )?;
        let mut g = [eval.0[0] - q[0], eval.0[1] - q[1], eval.0[2] - q[2]];
        let mut flex = eval.1;
        let mut kbinv = inv3(flex).ok_or(FeaError::Singular {
            stage: "flexibility",
        })?;
        let mut converged = false;
        let mut gnorm_last = vnorm3(&g);
        for iter_no in 0..MAX_ELEM_ITER {
            let gnorm = vnorm3(&g);
            gnorm_last = gnorm;
            if gnorm <= tol_g {
                converged = true;
                break;
            }
            // Newton 方向 ΔQ = F⁻¹ g；带 Armijo 回溯线搜索（分段线性截面在屈服折点附近容易跨段振荡）
            let dq = mat3_vec3(&kbinv, g);
            let mut alpha = 1.0;
            let mut accepted = false;
            for _ls in 0..16 {
                let q_try = [
                    big_q[0] - alpha * dq[0],
                    big_q[1] - alpha * dq[1],
                    big_q[2] - alpha * dq[2],
                ];
                let mut e_try = e.clone();
                let mut s_try = s_k.clone();
                let mut f_try = f_k.clone();
                if let Ok((gt, flex_try)) = eval_g(
                    &mut self.sections,
                    &self.points,
                    &self.weights,
                    l,
                    &q_try,
                    &mut e_try,
                    &mut s_try,
                    &mut f_try,
                ) {
                    let g_try = [gt[0] - q[0], gt[1] - q[1], gt[2] - q[2]];
                    let gnorm_try = vnorm3(&g_try);
                    if gnorm_try <= (1.0 - 1e-4 * alpha) * gnorm || gnorm_try <= tol_g {
                        big_q = q_try;
                        e = e_try;
                        s_k = s_try;
                        f_k = f_try;
                        g = g_try;
                        flex = flex_try;
                        kbinv = inv3(flex).ok_or(FeaError::Singular {
                            stage: "flexibility",
                        })?;
                        accepted = true;
                        break;
                    }
                }
                alpha *= 0.5;
            }
            if !accepted {
                return Err(FeaError::Convergence {
                    iter: iter_no,
                    norm: gnorm,
                    test: "stateDetermination",
                });
            }
            if !big_q.iter().all(|v| v.is_finite()) {
                return Err(FeaError::Convergence {
                    iter: iter_no,
                    norm: f64::INFINITY,
                    test: "stateDetermination",
                });
            }
        }
        if !converged {
            return Err(FeaError::Convergence {
                iter: MAX_ELEM_ITER,
                norm: gnorm_last,
                test: "stateDetermination",
            });
        }
        self.k_b = kbinv;
        self.basic_deformation = q;
        self.basic_force = big_q;
        self.section_forces.copy_from_slice(&s_k);
        self.section_deformations.copy_from_slice(&e);

        // G = A·T，f = Gᵀ Q，K = Gᵀ K_b G
        let a = [
            [-1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 1.0 / l, 1.0, 0.0, -1.0 / l, 0.0],
            [0.0, 1.0 / l, 0.0, 0.0, -1.0 / l, 1.0],
        ];
        let mut gm = [[0.0f64; NDOF]; 3];
        for r in 0..3 {
            for cidx in 0..NDOF {
                let mut sum = 0.0;
                for p in 0..NDOF {
                    sum += a[r][p] * t[p][cidx];
                }
                gm[r][cidx] = sum;
            }
        }
        let mut fg = [0.0f64; NDOF];
        for cidx in 0..NDOF {
            let mut sum = 0.0;
            for r in 0..3 {
                sum += gm[r][cidx] * big_q[r];
            }
            fg[cidx] = sum;
        }
        let mut kg = [[0.0f64; NDOF]; NDOF];
        let mut kb_t = [[0.0f64; NDOF]; 3];
        for r in 0..3 {
            for cidx in 0..NDOF {
                let mut sum = 0.0;
                for m in 0..3 {
                    sum += kbinv[r][m] * gm[m][cidx];
                }
                kb_t[r][cidx] = sum;
            }
        }
        for r in 0..NDOF {
            for cidx in 0..NDOF {
                let mut sum = 0.0;
                for m in 0..3 {
                    sum += gm[m][r] * kb_t[m][cidx];
                }
                kg[r][cidx] = sum;
            }
        }
        if self.pdelta {
            let h = [s, -c, 0.0, -s, c, 0.0];
            let delta_v = ul[4] - ul[1];
            let nd_l = big_q[0] / l;
            for (a, ha) in h.iter().enumerate() {
                fg[a] += nd_l * delta_v * ha;
            }
            for r in 0..NDOF {
                for cidx in 0..NDOF {
                    kg[r][cidx] += nd_l * h[r] * h[cidx];
                }
            }
        }
        self.force_global = fg;
        self.tangent_global = kg;
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        self.require_frame(ctx)?;
        if out.rows() != NDOF || out.cols() != NDOF {
            return Err(FeaError::bad_args(format!(
                "ForceBeamColumn2D {}: tangent_stiff expects a {NDOF}x{NDOF} matrix, got {}x{}",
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
                "ForceBeamColumn2D {}: resisting_force expects a vector of len {NDOF}, got {}",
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
        self.c_basic_force = self.basic_force;
        self.c_basic_deformation = self.basic_deformation;
        self.c_kb = self.k_b;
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
        self.basic_force = self.c_basic_force;
        self.basic_deformation = self.c_basic_deformation;
        self.k_b = self.c_kb;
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
        self.c_basic_force = [0.0; 3];
        self.c_basic_deformation = [0.0; 3];
        self.c_kb = [[0.0; 3]; 3];
        self.k_b = [[0.0; 3]; 3];
        self.c_force_global = [0.0; NDOF];
        self.c_tangent_global = [[0.0; NDOF]; NDOF];
        for e in self.c_section_deformations.iter_mut() {
            *e = [0.0; 2];
        }
        for f in self.c_section_forces.iter_mut() {
            *f = [0.0; 2];
        }
        self.clear_cache();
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
                "ForceBeamColumn2D {}: mass_matrix expects a {NDOF}x{NDOF} matrix, got {}x{}",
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
                    "ForceBeamColumn2D {}: rho requires a section with known area",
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
            ("type", StateValue::str("ForceBeamColumn2D")),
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
                    ("cBasicForce", StateValue::f64s(&self.c_basic_force)),
                    (
                        "cBasicDeformation",
                        StateValue::f64s(&self.c_basic_deformation),
                    ),
                    ("cKb", StateValue::f64_matrix(&self.c_kb)),
                    ("kB", StateValue::f64_matrix(&self.k_b)),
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
            "ForceBeamColumn2D snapshot",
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
                "ForceBeamColumn2D snapshot: section count {} does not match element ({})",
                secs.len(),
                self.sections.len()
            )));
        }
        for (i, (sec, snap)) in self.sections.iter_mut().zip(secs.iter()).enumerate() {
            check_type(
                snap,
                sec.type_name(),
                &format!("ForceBeamColumn2D section {i}"),
            )?;
            sec.restore_state(snap)?;
        }
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "ForceBeamColumn2D state",
            &[
                "points",
                "weights",
                "cBasicForce",
                "cBasicDeformation",
                "cKb",
                "kB",
                "basicDeformation",
                "basicForce",
                "forceGlobal",
                "tangentGlobal",
                "sectionDeformations",
                "sectionForces",
                "cForceGlobal",
                "cTangentGlobal",
                "cSectionDeformations",
                "cSectionForces",
            ],
        )?;
        let n = self.sections.len();
        self.points = read_vec_exact(st.req("points")?, "ForceBeamColumn2D points", n)?;
        self.weights = read_vec_exact(st.req("weights")?, "ForceBeamColumn2D weights", n)?;
        let expected = self.rule.points_weights()?;
        for (k, ((px, wx), (gp, gw))) in expected
            .iter()
            .zip(self.points.iter().zip(self.weights.iter()))
            .enumerate()
        {
            if *px != *gp {
                return Err(FeaError::bad_args(format!(
                    "ForceBeamColumn2D snapshot: points[{k}] = {gp} does not match integration rule ({px})"
                )));
            }
            if *wx != *gw {
                return Err(FeaError::bad_args(format!(
                    "ForceBeamColumn2D snapshot: weights[{k}] = {gw} does not match integration rule ({wx})"
                )));
            }
        }
        check_len("ForceBeamColumn2D points", self.points.len(), n)?;
        self.c_basic_force =
            read_fixed::<3>(st.req("cBasicForce")?, "ForceBeamColumn2D cBasicForce")?;
        self.c_basic_deformation = read_fixed::<3>(
            st.req("cBasicDeformation")?,
            "ForceBeamColumn2D cBasicDeformation",
        )?;
        self.c_kb = read_matrix::<3, 3>(st.req("cKb")?, "ForceBeamColumn2D cKb")?;
        self.k_b = read_matrix::<3, 3>(st.req("kB")?, "ForceBeamColumn2D kB")?;
        self.basic_deformation = read_fixed::<3>(
            st.req("basicDeformation")?,
            "ForceBeamColumn2D basicDeformation",
        )?;
        self.basic_force = read_fixed::<3>(st.req("basicForce")?, "ForceBeamColumn2D basicForce")?;
        self.force_global =
            read_fixed::<NDOF>(st.req("forceGlobal")?, "ForceBeamColumn2D forceGlobal")?;
        self.tangent_global =
            read_matrix::<NDOF, NDOF>(st.req("tangentGlobal")?, "ForceBeamColumn2D tangentGlobal")?;
        self.section_deformations = read_vec2_exact(
            st.req("sectionDeformations")?,
            "ForceBeamColumn2D sectionDeformations",
            n,
        )?;
        self.section_forces = read_vec2_exact(
            st.req("sectionForces")?,
            "ForceBeamColumn2D sectionForces",
            n,
        )?;
        self.c_force_global =
            read_fixed::<NDOF>(st.req("cForceGlobal")?, "ForceBeamColumn2D cForceGlobal")?;
        self.c_tangent_global = read_matrix::<NDOF, NDOF>(
            st.req("cTangentGlobal")?,
            "ForceBeamColumn2D cTangentGlobal",
        )?;
        self.c_section_deformations = read_vec2_exact(
            st.req("cSectionDeformations")?,
            "ForceBeamColumn2D cSectionDeformations",
            n,
        )?;
        self.c_section_forces = read_vec2_exact(
            st.req("cSectionForces")?,
            "ForceBeamColumn2D cSectionForces",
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

    /// 弹性纤维截面：2 根纤维 y=±1, A=1, E=1000 → EA = EA = 2000, EI = 2000。
    fn elastic_section() -> Box<dyn Section2D> {
        Box::new(
            FiberSection2D::new(vec![
                (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
                (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
            ])
            .unwrap(),
        )
    }

    fn beam(rule: IntegrationRule) -> ForceBeamColumn2D {
        ForceBeamColumn2D::new(1, 1, 2, elastic_section(), rule).unwrap()
    }

    fn ctx_of(m: &mut NodeMap) -> ElemCtx<'_> {
        ElemCtx {
            nodes: m,
            ndm: 2,
            ndf: 3,
        }
    }

    #[test]
    fn elastic_force_beam_matches_euler_bernoulli_stiffness() {
        // 弹性截面 EA=EI=2000, L=120：Legendre/Lobatto n≥2 → K = GᵀK_bG 精确（flexibility 被积分精确）
        let l = 120.0f64;
        let mut ns = nodes(l, 0.0);
        let mut el = beam(IntegrationRule::Lobatto { points: 3 });
        let mut ctx = ctx_of(&mut ns);
        let mut k = Matrix::zeros(6, 6);
        el.update(&mut ctx).unwrap();
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        let ea = 2000.0;
        let ei = 2000.0;
        let a1 = ea / l;
        let a2 = 12.0 * ei / l.powi(3);
        let a3 = 6.0 * ei / l.powi(2);
        let a4 = 4.0 * ei / l;
        let a5 = 2.0 * ei / l;
        let want = [
            [a1, 0.0, 0.0, -a1, 0.0, 0.0],
            [0.0, a2, a3, 0.0, -a2, a3],
            [0.0, a3, a4, 0.0, -a3, a5],
            [-a1, 0.0, 0.0, a1, 0.0, 0.0],
            [0.0, -a2, -a3, 0.0, a2, -a3],
            [0.0, a3, a5, 0.0, -a3, a4],
        ];
        for r in 0..6 {
            for c in 0..6 {
                assert!(
                    (k[r][c] - want[r][c]).abs() < 1e-8 * (1.0 + want[r][c].abs()),
                    "K[{r}][{c}] = {} vs {}",
                    k[r][c],
                    want[r][c]
                );
            }
        }
    }

    #[test]
    fn elastic_cantilever_state_matches_closed_form_and_disp_beam() {
        // 位移状态 u2 = [0, −1.92, −0.024]（EI=2000 → 力按 1/1500 缩放：Mi=0.8）
        let mut ns = nodes(120.0, 0.0);
        ns.get_mut(&2)
            .unwrap()
            .disp
            .copy_from_slice(&[0.0, -1.92, -0.024]);
        let mut el = beam(IntegrationRule::Legendre { points: 3 });
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        let q = el.basic_deformation();
        assert!(q[0].abs() < 1e-10);
        assert!((q[1] - 0.016).abs() < 1e-10, "q1 = {}", q[1]);
        assert!((q[2] + 0.008).abs() < 1e-10, "q2 = {}", q[2]);
        let big = el.basic_force();
        assert!(big[0].abs() < 1e-8);
        assert!((big[1] - 0.8).abs() < 1e-8, "Mi = {}", big[1]);
        assert!(big[2].abs() < 1e-8, "Mj = {}", big[2]);
        let mut f = Vector::zeros(6);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        assert!((f[1] - 0.8 / 120.0).abs() < 1e-8);
        assert!((f[2] - 0.8).abs() < 1e-8);
        assert!((f[4] + 0.8 / 120.0).abs() < 1e-8);
        // 截面力/变形查询：3 点
        let sf = Element::section_force(&el).unwrap();
        let sd = Element::section_deformation(&el).unwrap();
        assert_eq!(sf.len(), 6);
        assert_eq!(sd.len(), 6);
        for k in 0..3 {
            let xi = el.points[k];
            assert!((sf[2 * k].abs()) < 1e-7);
            assert!(
                (sf[2 * k + 1] + 0.8 * (1.0 - xi)).abs() < 1e-7,
                "M(ξ={xi}) = {}",
                sf[2 * k + 1]
            );
            assert!((sd[2 * k] - 1e-16).abs() < 1e-10);
            assert!(((sd[2 * k + 1]) + 0.0004 * (1.0 - xi)).abs() < 1e-9);
        }
    }

    #[test]
    fn nonlinear_steel_section_elastic_range_and_state_rollback() {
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
        let mut el = ForceBeamColumn2D::new(
            1,
            1,
            2,
            Box::new(sec),
            IntegrationRule::Lobatto { points: 3 },
        )
        .unwrap();
        // 轴拉：u2x = 0.15 → ε0 = 0.0015 → σ = 1.5 < 10：N = 3.0
        let mut ns = nodes(100.0, 0.0);
        ns.get_mut(&2).unwrap().disp[0] = 0.15;
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        let q0 = el.basic_force();
        assert!((q0[0] - 3.0).abs() < 1e-9, "N0 = {}", q0[0]);
        assert!(q0[1].abs() < 1e-9 && q0[2].abs() < 1e-9);
        el.commit_state().unwrap();
        // 大拉伸：u = 3.0 → ε0=0.03 → σ=11（σy=10, Et=50）→ N=22
        let mut ns1 = nodes(100.0, 0.0);
        ns1.get_mut(&2).unwrap().disp[0] = 3.0;
        let mut ctx1 = ctx_of(&mut ns1);
        el.update(&mut ctx1).unwrap();
        let q1 = el.basic_force();
        assert!((q1[0] - 22.0).abs() < 1e-7, "N1 = {}", q1[0]);
        // revert → 查询缓存回到最近 commit 的 q0（不是清零、也不是失败 trial 的 q1）；重新 update → 仍为 q0
        let mut ns = nodes(100.0, 0.0);
        ns.get_mut(&2).unwrap().disp[0] = 0.15;
        let mut ctx = ctx_of(&mut ns);
        el.revert_to_last_commit().unwrap();
        assert_eq!(el.basic_force(), q0);
        assert_eq!(el.basic_deformation(), [0.15, 0.0, 0.0]);
        el.update(&mut ctx).unwrap();
        let q2 = el.basic_force();
        assert!((q2[0] - q0[0]).abs() < 1e-8, "N after revert = {}", q2[0]);
    }

    #[test]
    fn errors_bad_rule_i_eq_j_zero_length_frame_missing_node() {
        assert!(matches!(
            ForceBeamColumn2D::new(
                1,
                1,
                1,
                elastic_section(),
                IntegrationRule::Legendre { points: 3 }
            ),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ForceBeamColumn2D::new(
                1,
                1,
                2,
                elastic_section(),
                IntegrationRule::Legendre { points: 0 }
            ),
            Err(FeaError::BadArgs(_))
        ));
        let mut ns = nodes(0.0, 0.0);
        let mut el = beam(IntegrationRule::Lobatto { points: 3 });
        let mut ctx = ctx_of(&mut ns);
        assert!(matches!(el.update(&mut ctx), Err(FeaError::BadArgs(_))));
        let mut ns2 = nodes(1.0, 0.0);
        let mut ctx2 = ElemCtx {
            nodes: &mut ns2,
            ndm: 2,
            ndf: 2,
        };
        assert!(matches!(el.update(&mut ctx2), Err(FeaError::BadArgs(_))));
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
    fn pdelta_force_beam_geometric_terms() {
        // 竖柱 (0,0)-(0,100) 弹性 EA=EI=2000：轴压 N 与横向位移 Δ 的几何刚度项
        let mut ns = nodes(0.0, 100.0);
        ns.get_mut(&2)
            .unwrap()
            .disp
            .copy_from_slice(&[0.2325, -0.01, -0.003]);
        let mut el = ForceBeamColumn2D::new(
            1,
            1,
            2,
            elastic_section(),
            IntegrationRule::Lobatto { points: 3 },
        )
        .unwrap()
        .with_pdelta(true);
        let mut ctx = ctx_of(&mut ns);
        el.update(&mut ctx).unwrap();
        let n = el.basic_force()[0];
        // 无 PDelta 的对照
        let mut el0 = ForceBeamColumn2D::new(
            1,
            1,
            2,
            elastic_section(),
            IntegrationRule::Lobatto { points: 3 },
        )
        .unwrap();
        let mut ns0 = nodes(0.0, 100.0);
        ns0.get_mut(&2)
            .unwrap()
            .disp
            .copy_from_slice(&[0.2325, -0.01, -0.003]);
        let mut ctx0 = ctx_of(&mut ns0);
        el0.update(&mut ctx0).unwrap();
        let mut f = Vector::zeros(6);
        let mut f0 = Vector::zeros(6);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        el0.resisting_force(&mut ctx0, &mut f0).unwrap();
        // 竖向柱 c=0,s=1 → h=[1,0,0,−1,0,0]，Δ = −ux2
        let delta = -0.2325;
        let want_dx = n / 100.0 * delta; // 作用在节点 1 的 x 向附加力
        assert!(
            (f[0] - f0[0] - want_dx).abs() < 1e-8,
            "f0 diff {} vs {want_dx}",
            f[0] - f0[0]
        );
        assert!((f[3] - f0[3] + want_dx).abs() < 1e-8);
        // 几何刚度：Kxx 差 = N/L（N 受压时为负 → 软化）
        let mut k = Matrix::zeros(6, 6);
        let mut k0 = Matrix::zeros(6, 6);
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        el0.tangent_stiff(&mut ctx0, &mut k0).unwrap();
        assert!((k[0][0] - k0[0][0] - n / 100.0).abs() < 1e-7);
        assert!((k[0][3] - k0[0][3] + n / 100.0).abs() < 1e-7);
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
            let mut el = ForceBeamColumn2D::new(
                1,
                1,
                2,
                elastic_section(),
                IntegrationRule::Lobatto { points: 3 },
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
        // rho = 0：无质量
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
        let mut na = ForceBeamColumn2D::new(
            1,
            1,
            2,
            Box::new(NoAreaSection),
            IntegrationRule::Lobatto { points: 3 },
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
