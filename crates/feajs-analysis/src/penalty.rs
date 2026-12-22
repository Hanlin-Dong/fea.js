// SPDX-License-Identifier: MIT OR Apache-2.0
//! 罚函数约束（M7-15）：`equalDOF` / `rigidLink` 的可选 `method:"penalty"` + `alpha`。
//!
//! 每约束行 `g(u) = bᵀu`（`b` 在全 dof 空间：从节点项系数 +1；主节点项按 M7-09 变换公式取负）：
//! - `equalDOF` / `rigidLink("bar")`：`g = u_s[d] − u_m[d]`；
//! - `rigidLink("beam")` 2D：`g_ux = ux_s − ux_m + Δy·rz_m`、`g_uy = uy_s − uy_m − Δx·rz_m`、
//!   `g_rz = rz_s − rz_m`；
//! - `rigidLink("beam")` 3D：`g_u = u_s − u_m − θ_m × Δx`、`g_θ = θ_s − θ_m`。
//!
//! 罚能 `½·α·g²` → 内力贡献 `f_pen = α·g·b`、切线 `K_pen = α·b bᵀ`（对称；每行 ≤ 4 项 → 三元组）。
//! 各行独立惩罚（主从链不递归展开；环亦不报错）；同一模型不可与变换法 / 隔板混用（由 `Domain` 校验，
//! 这里对公开字段直接注入做防御性校验）。

use feajs_core::{
    rigid_link_slave_dofs, ConstraintMethod, Domain, FeaError, FxHashMap, RigidLinkKind, Tag,
};

/// 罚约束项：`(节点 tag, 局部 dof, 系数)`。
type Term = (Tag, usize, f64);
/// beam 约束的一行：`(从节点局部 dof, 项列表)`。
type BeamRow = (usize, Vec<Term>);

/// 一条罚约束行：`g = Σ terms[i].1 · u[terms[i].0]`（全局 dof 索引，节点 tag 升序 × ndf）。
pub(crate) struct PenaltyRow {
    /// 罚参数（有限且 `> 0`）。
    pub alpha: f64,
    /// `(global dof, coefficient b_i)`；已去掉零系数；从节点项系数 +1。
    pub terms: Vec<(usize, f64)>,
}

/// 收集模型内全部罚约束行（`equal_dofs` 顺序后 `rigid_links` 顺序）；无罚约束 → 空。
pub(crate) fn build_penalty_rows(
    domain: &Domain,
    pos: &FxHashMap<Tag, usize>,
) -> Result<Vec<PenaltyRow>, FeaError> {
    if !domain.has_penalty_constraints() {
        return Ok(Vec::new());
    }
    if domain.has_transform_constraints() {
        return Err(FeaError::bad_args(
            "cannot mix transformation and penalty constraints in the same model",
        ));
    }
    let ndf = domain.ndf;
    let mut used = vec![false; pos.len() * ndf];
    let mut rows: Vec<PenaltyRow> = Vec::new();

    // ---- equalDOF：u_s[d] = u_m[d] → g = u_s[d] − u_m[d] ----
    for ed in &domain.equal_dofs {
        let alpha = match ed.method {
            ConstraintMethod::Penalty { alpha } => alpha,
            ConstraintMethod::Transformation => continue,
        };
        if !alpha.is_finite() || alpha <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "equalDOF: penalty alpha must be finite and > 0, got {alpha}"
            )));
        }
        if ed.dofs.is_empty() {
            return Err(FeaError::bad_args(format!(
                "equalDOF: dofs list for master {} -> slave {} must not be empty",
                ed.master, ed.slave
            )));
        }
        if ed.master == ed.slave {
            return Err(FeaError::bad_args(format!(
                "equalDOF: master and slave must differ (node {})",
                ed.master
            )));
        }
        for &d in &ed.dofs {
            let terms = [(ed.slave, d, 1.0), (ed.master, d, -1.0)];
            push_row(
                domain, pos, "equalDOF", alpha, ed.slave, d, &terms, &mut used, &mut rows,
            )?;
        }
    }

    // ---- rigidLink：bar = 平动相等；beam = 刚体运动学（小转动，与 diaphragm.rs 公式同源） ----
    for rl in &domain.rigid_links {
        let alpha = match rl.method {
            ConstraintMethod::Penalty { alpha } => alpha,
            ConstraintMethod::Transformation => continue,
        };
        if !alpha.is_finite() || alpha <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "rigidLink: penalty alpha must be finite and > 0, got {alpha}"
            )));
        }
        let what = match rl.kind {
            RigidLinkKind::Bar => "rigidLink(\"bar\")",
            RigidLinkKind::Beam => "rigidLink(\"beam\")",
        };
        if rl.master == rl.slave {
            return Err(FeaError::bad_args(format!(
                "{what}: master and slave must differ (node {})",
                rl.master
            )));
        }
        let m = domain.node(rl.master)?;
        let s = domain.node(rl.slave)?;
        match rl.kind {
            RigidLinkKind::Bar => {
                if ndf < 1
                    || domain.ndm < 1
                    || m.coords.len() < domain.ndm
                    || s.coords.len() < domain.ndm
                {
                    return Err(FeaError::bad_args(format!(
                        "rigidLink: invalid node coordinates or dof layout (ndm={}, ndf={ndf})",
                        domain.ndm
                    )));
                }
                for d in rigid_link_slave_dofs(RigidLinkKind::Bar, domain.ndm, ndf) {
                    let terms = [(rl.slave, d, 1.0), (rl.master, d, -1.0)];
                    push_row(
                        domain, pos, what, alpha, rl.slave, d, &terms, &mut used, &mut rows,
                    )?;
                }
            }
            RigidLinkKind::Beam => {
                let need_dims = (ndf == 3 && domain.ndm == 2) || (ndf == 6 && domain.ndm == 3);
                if !need_dims {
                    return Err(FeaError::bad_args(format!(
                        "{what} requires ndm=2, ndf=3 (2D) or ndm=3, ndf=6 (3D); model has ndm={}, ndf={}",
                        domain.ndm, ndf
                    )));
                }
                if m.coords.len() < domain.ndm || s.coords.len() < domain.ndm {
                    return Err(FeaError::bad_args(format!(
                        "rigidLink: node {} or {} has too few coordinates (ndm={})",
                        rl.master, rl.slave, domain.ndm
                    )));
                }
                let dx = s.coords[0] - m.coords[0];
                let dy = s.coords[1] - m.coords[1];
                let rows_terms: Vec<BeamRow> = if ndf == 3 {
                    vec![
                        (
                            0,
                            vec![(rl.slave, 0, 1.0), (rl.master, 0, -1.0), (rl.master, 2, dy)],
                        ),
                        (
                            1,
                            vec![
                                (rl.slave, 1, 1.0),
                                (rl.master, 1, -1.0),
                                (rl.master, 2, -dx),
                            ],
                        ),
                        (2, vec![(rl.slave, 2, 1.0), (rl.master, 2, -1.0)]),
                    ]
                } else {
                    let dz = s.coords[2] - m.coords[2];
                    // g_u = u_s − u_m − θ_m × Δx
                    vec![
                        (
                            0,
                            vec![
                                (rl.slave, 0, 1.0),
                                (rl.master, 0, -1.0),
                                (rl.master, 4, -dz),
                                (rl.master, 5, dy),
                            ],
                        ),
                        (
                            1,
                            vec![
                                (rl.slave, 1, 1.0),
                                (rl.master, 1, -1.0),
                                (rl.master, 5, -dx),
                                (rl.master, 3, dz),
                            ],
                        ),
                        (
                            2,
                            vec![
                                (rl.slave, 2, 1.0),
                                (rl.master, 2, -1.0),
                                (rl.master, 3, -dy),
                                (rl.master, 4, dx),
                            ],
                        ),
                        (3, vec![(rl.slave, 3, 1.0), (rl.master, 3, -1.0)]),
                        (4, vec![(rl.slave, 4, 1.0), (rl.master, 4, -1.0)]),
                        (5, vec![(rl.slave, 5, 1.0), (rl.master, 5, -1.0)]),
                    ]
                };
                for (sdof, terms) in rows_terms {
                    push_row(
                        domain, pos, what, alpha, rl.slave, sdof, &terms, &mut used, &mut rows,
                    )?;
                }
            }
        }
    }
    Ok(rows)
}

/// 校验并压入一行：从 dof 未固定、未被占用、dof 范围合法、节点存在；零系数项跳过。
#[allow(clippy::too_many_arguments)]
fn push_row(
    domain: &Domain,
    pos: &FxHashMap<Tag, usize>,
    what: &str,
    alpha: f64,
    slave: Tag,
    slave_dof: usize,
    terms: &[Term],
    used: &mut [bool],
    rows: &mut Vec<PenaltyRow>,
) -> Result<(), FeaError> {
    let ndf = domain.ndf;
    let s_pos = *pos.get(&slave).ok_or_else(|| {
        FeaError::bad_args(format!("{what}: constrained node {slave} does not exist"))
    })?;
    if slave_dof >= ndf {
        return Err(FeaError::bad_args(format!(
            "{what}: dof index {slave_dof} (0-based) out of range for ndf={ndf}"
        )));
    }
    let sn = domain.node(slave)?;
    if sn.fixed[slave_dof] {
        return Err(FeaError::bad_args(format!(
            "{what}: constrained slave node {slave} dof {slave_dof} is fixed (conflicting constraints)"
        )));
    }
    let s_g = s_pos * ndf + slave_dof;
    if used[s_g] {
        return Err(FeaError::bad_args(format!(
            "{what}: conflicting constraints on node {slave} dof {slave_dof}"
        )));
    }
    used[s_g] = true;
    let mut row_terms: Vec<(usize, f64)> = Vec::with_capacity(terms.len());
    for &(tag, d, coeff) in terms {
        if d >= ndf {
            return Err(FeaError::bad_args(format!(
                "{what}: dof index {d} (0-based) out of range for ndf={ndf}"
            )));
        }
        let p = *pos.get(&tag).ok_or_else(|| {
            FeaError::bad_args(format!("{what}: constrained node {tag} does not exist"))
        })?;
        if coeff == 0.0 {
            continue;
        }
        row_terms.push((p * ndf + d, coeff));
    }
    rows.push(PenaltyRow {
        alpha,
        terms: row_terms,
    });
    Ok(())
}

/// 按当前节点 trial 位移收集全 dof 位移向量（长度 = `pos.len() · ndf`）。
pub(crate) fn gather_disp(domain: &Domain, pos: &FxHashMap<Tag, usize>) -> Vec<f64> {
    let ndf = domain.ndf;
    let mut u = vec![0.0f64; pos.len() * ndf];
    for (tag, &idx) in pos {
        if let Some(n) = domain.nodes.get(tag) {
            let base = idx * ndf;
            u[base..base + ndf].copy_from_slice(&n.disp[..ndf]);
        }
    }
    u
}

/// 罚内力 `f_pen = Σ_rows α·(bᵀu)·b` 累加到 `f`。
pub(crate) fn add_penalty_force(rows: &[PenaltyRow], u: &[f64], f: &mut [f64]) {
    for row in rows {
        let mut g = 0.0;
        for &(dof, coeff) in &row.terms {
            g += coeff * u[dof];
        }
        let ag = row.alpha * g;
        for &(dof, coeff) in &row.terms {
            f[dof] += ag * coeff;
        }
    }
}

/// 罚切线 `K_pen = Σ_rows α·b bᵀ` 追加到三元组（对称；同位置重复项由求解器累加）。
pub(crate) fn add_penalty_tangent(rows: &[PenaltyRow], triplets: &mut Vec<(usize, usize, f64)>) {
    for row in rows {
        for &(i, ci) in &row.terms {
            for &(j, cj) in &row.terms {
                let v = row.alpha * ci * cj;
                if v != 0.0 {
                    triplets.push((i, j, v));
                }
            }
        }
    }
}
