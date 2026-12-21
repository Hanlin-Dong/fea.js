// SPDX-License-Identifier: MIT OR Apache-2.0
//! 主从约束变换（`u_full = T·u_retained`）：刚性隔板（`rigidDiaphragm`，M4-03）、
//! 等自由度（`equalDOF`，M7-09）与刚性连接（`rigidLink("bar"|"beam")`，M7-09）。
//!
//! 约束公式（小转动；`dir` = 隔板平面法向轴 1=x / 2=y / 3=z）：
//! - 隔板 dir=1（yz 平面）：`uy_s = uy_m − (z_s−z_m)·rx_m`，`uz_s = uz_m + (y_s−y_m)·rx_m`，
//!   `rx_s = rx_m`；
//! - 隔板 dir=2（xz 平面）：`ux_s = ux_m + (z_s−z_m)·ry_m`，`uz_s = uz_m − (x_s−x_m)·ry_m`，
//!   `ry_s = ry_m`；
//! - 隔板 dir=3（xy 平面）：`ux_s = ux_m − (y_s−y_m)·rz_m`，`uy_s = uy_m + (x_s−x_m)·rz_m`，
//!   `rz_s = rz_m`；
//! - `equalDOF`：`u_s[d] = u_m[d]`（同一 dof 索引 `d`，0-based，任意 `ndf` 的合法 dof）；
//! - `rigidLink("bar")`：从节点平动 `0..min(ndm, ndf)` 等于主节点，转动不约束；
//! - `rigidLink("beam")`：2D（`ndf=3`）`ux_s = ux_m − (y_s−y_m)·rz_m`，
//!   `uy_s = uy_m + (x_s−x_m)·rz_m`，`rz_s = rz_m`；3D（`ndf=6`）`u_s = u_m + θ_m × (x_s−x_m)`、
//!   `θ_s = θ_m`（展开：`ux_s = ux_m + Δz·ry_m − Δy·rz_m`、`uy_s = uy_m + Δx·rz_m − Δz·rx_m`、
//!   `uz_s = uz_m + Δy·rx_m − Δx·ry_m`、`rx_s = rx_m`、`ry_s = ry_m`、`rz_s = rz_m`）。
//!
//! 保留自由度 = 未固定的非从约束自由度（主节点被固定的 dof 其系数项自然消失；从约束
//! 链递归展开并检测环）。求解用 `K_r = Tᵀ K T`、`P_r = Tᵀ P`，残差同用 `Tᵀ` 投影；
//! `reactions()` 仍在全部 dof 上给 `f_int − P`（固定 dof 为支座反力，从 dof 为约束力）。

use feajs_core::{rigid_link_slave_dofs, Domain, FeaError, FxHashMap, RigidLinkKind, Tag};

/// 主从变换（稀疏行：`u_full[g] = Σ_{(r,c) ∈ rows[g]} c·u_r[r]`）。
pub(crate) struct ConstraintTransform {
    pub ndof: usize,
    pub nretained: usize,
    pub rows: Vec<Vec<(usize, f64)>>,
}

/// 由 `domain.{diaphragms, equal_dofs, rigid_links}` 与节点固定标记构造主从变换。
/// `order` / `pos` 为全 dof 顺序。
pub(crate) fn build_transform(
    domain: &Domain,
    order: &[Tag],
    pos: &FxHashMap<Tag, usize>,
) -> Result<ConstraintTransform, FeaError> {
    let ndf = domain.ndf;
    if !domain.diaphragms.is_empty() && ndf != 6 {
        return Err(FeaError::bad_args(format!(
            "rigidDiaphragm requires ndf=6 (model has ndf={ndf})"
        )));
    }
    let ndof = order.len() * ndf;
    let mut fixed = vec![false; ndof];
    for (i, &tag) in order.iter().enumerate() {
        let n = domain.node(tag)?;
        for d in 0..ndf {
            fixed[i * ndf + d] = n.fixed[d];
        }
    }
    let mut raw: Vec<Option<Vec<(usize, f64)>>> = vec![None; ndof];
    for dia in &domain.diaphragms {
        let m_pos = *pos.get(&dia.master).ok_or(FeaError::NotFound {
            kind: "node",
            tag: dia.master,
        })?;
        let m = domain.node(dia.master)?;
        if m.coords.len() < 3 {
            return Err(FeaError::bad_args(format!(
                "rigidDiaphragm: master node {} has fewer than 3 coordinates",
                dia.master
            )));
        }
        let mc = [m.coords[0], m.coords[1], m.coords[2]];
        for &s in &dia.slaves {
            let s_pos = *pos.get(&s).ok_or(FeaError::NotFound {
                kind: "node",
                tag: s,
            })?;
            let sn = domain.node(s)?;
            if sn.coords.len() < 3 {
                return Err(FeaError::bad_args(format!(
                    "rigidDiaphragm: slave node {s} has fewer than 3 coordinates"
                )));
            }
            let dx = sn.coords[0] - mc[0];
            let dy = sn.coords[1] - mc[1];
            let dz = sn.coords[2] - mc[2];
            let md = |d: usize| m_pos * ndf + d;
            let sd = |d: usize| s_pos * ndf + d;
            let exprs: [(usize, Vec<(usize, f64)>); 3] = match dia.axis {
                0 => [
                    (sd(1), vec![(md(1), 1.0), (md(3), -dz)]),
                    (sd(2), vec![(md(2), 1.0), (md(3), dy)]),
                    (sd(3), vec![(md(3), 1.0)]),
                ],
                1 => [
                    (sd(0), vec![(md(0), 1.0), (md(4), dz)]),
                    (sd(2), vec![(md(2), 1.0), (md(4), -dx)]),
                    (sd(4), vec![(md(4), 1.0)]),
                ],
                2 => [
                    (sd(0), vec![(md(0), 1.0), (md(5), -dy)]),
                    (sd(1), vec![(md(1), 1.0), (md(5), dx)]),
                    (sd(5), vec![(md(5), 1.0)]),
                ],
                _ => {
                    return Err(FeaError::bad_args(format!(
                        "rigidDiaphragm: invalid direction axis {}",
                        dia.axis + 1
                    )))
                }
            };
            for (sdof, terms) in exprs {
                if fixed[sdof] {
                    return Err(FeaError::bad_args(format!(
                        "rigidDiaphragm: constrained slave node {s} dof {} is fixed (conflicting constraints)",
                        sdof % ndf
                    )));
                }
                if raw[sdof].is_some() {
                    return Err(FeaError::bad_args(format!(
                        "rigidDiaphragm: conflicting constraints on node {s} dof {}",
                        sdof % ndf
                    )));
                }
                raw[sdof] = Some(terms);
            }
        }
    }
    // ---- equalDOF（M7-09）：u_slave[d] = u_master[d]（同一 dof 索引 d） ----
    for ed in &domain.equal_dofs {
        let m_pos = constraint_pos(pos, ed.master, "equalDOF")?;
        let s_pos = constraint_pos(pos, ed.slave, "equalDOF")?;
        // M7-09 审查修订：防御公开字段直接注入（绕过 Session 校验）的空/自约束条目。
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
            if d >= ndf {
                return Err(FeaError::bad_args(format!(
                    "equalDOF: dof index {d} (0-based) out of range for ndf={ndf}"
                )));
            }
            let sdof = s_pos * ndf + d;
            if fixed[sdof] {
                return Err(FeaError::bad_args(format!(
                    "equalDOF: constrained slave node {} dof {d} is fixed (conflicting constraints)",
                    ed.slave
                )));
            }
            if raw[sdof].is_some() {
                return Err(FeaError::bad_args(format!(
                    "equalDOF: conflicting constraints on node {} dof {d}",
                    ed.slave
                )));
            }
            raw[sdof] = Some(vec![(m_pos * ndf + d, 1.0)]);
        }
    }
    // ---- rigidLink（M7-09）：bar = 平动相等；beam = 刚体运动学（小转动） ----
    for rl in &domain.rigid_links {
        let what = match rl.kind {
            RigidLinkKind::Bar => "rigidLink(\"bar\")",
            RigidLinkKind::Beam => "rigidLink(\"beam\")",
        };
        let m_pos = constraint_pos(pos, rl.master, what)?;
        let s_pos = constraint_pos(pos, rl.slave, what)?;
        let m = domain.node(rl.master)?;
        let s = domain.node(rl.slave)?;
        if rl.master == rl.slave {
            return Err(FeaError::bad_args(format!(
                "{what}: master and slave must differ (node {})",
                rl.master
            )));
        }
        let md = |d: usize| m_pos * ndf + d;
        let sd = |d: usize| s_pos * ndf + d;
        let mut exprs: Vec<(usize, Vec<(usize, f64)>)> = Vec::new();
        // M7-09 审查修订：公开字段 `Domain.rigid_links` 可直接注入（绕过 Session 校验），
        // 这里做防御性校验，畸形条目返回 `badArgs` 而不是在坐标索引处 panic。
        match rl.kind {
            RigidLinkKind::Beam => {
                let need_dims = (ndf == 3 && domain.ndm == 2) || (ndf == 6 && domain.ndm == 3);
                if !need_dims {
                    return Err(FeaError::bad_args(format!(
                        "rigidLink(\"beam\") requires ndm=2, ndf=3 (2D) or ndm=3, ndf=6 (3D); model has ndm={}, ndf={}",
                        domain.ndm, ndf
                    )));
                }
                if m.coords.len() < domain.ndm || s.coords.len() < domain.ndm {
                    return Err(FeaError::bad_args(format!(
                        "rigidLink: node {} or {} has too few coordinates (ndm={})",
                        rl.master, rl.slave, domain.ndm
                    )));
                }
            }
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
            }
        }
        match rl.kind {
            RigidLinkKind::Bar => {
                for d in rigid_link_slave_dofs(RigidLinkKind::Bar, domain.ndm, ndf) {
                    exprs.push((sd(d), vec![(md(d), 1.0)]));
                }
            }
            RigidLinkKind::Beam => {
                if ndf == 3 && domain.ndm == 2 {
                    let dx = s.coords[0] - m.coords[0];
                    let dy = s.coords[1] - m.coords[1];
                    exprs.push((sd(0), vec![(md(0), 1.0), (md(2), -dy)]));
                    exprs.push((sd(1), vec![(md(1), 1.0), (md(2), dx)]));
                    exprs.push((sd(2), vec![(md(2), 1.0)]));
                } else if ndf == 6 && domain.ndm == 3 {
                    let dx = s.coords[0] - m.coords[0];
                    let dy = s.coords[1] - m.coords[1];
                    let dz = s.coords[2] - m.coords[2];
                    // u_s = u_m + θ_m × Δx：θ × Δx = (ry·Δz − rz·Δy, rz·Δx − rx·Δz, rx·Δy − ry·Δx)
                    exprs.push((sd(0), vec![(md(0), 1.0), (md(4), dz), (md(5), -dy)]));
                    exprs.push((sd(1), vec![(md(1), 1.0), (md(5), dx), (md(3), -dz)]));
                    exprs.push((sd(2), vec![(md(2), 1.0), (md(3), dy), (md(4), -dx)]));
                    exprs.push((sd(3), vec![(md(3), 1.0)]));
                    exprs.push((sd(4), vec![(md(4), 1.0)]));
                    exprs.push((sd(5), vec![(md(5), 1.0)]));
                } else {
                    return Err(FeaError::bad_args(format!(
                        "rigidLink(\"beam\") requires ndm=2, ndf=3 (2D) or ndm=3, ndf=6 (3D); model has ndm={}, ndf={}",
                        domain.ndm, ndf
                    )));
                }
            }
        }
        for (sdof, terms) in exprs {
            if fixed[sdof] {
                return Err(FeaError::bad_args(format!(
                    "{what}: constrained slave node {} dof {} is fixed (conflicting constraints)",
                    rl.slave,
                    sdof % ndf
                )));
            }
            if raw[sdof].is_some() {
                return Err(FeaError::bad_args(format!(
                    "{what}: conflicting constraints on node {} dof {}",
                    rl.slave,
                    sdof % ndf
                )));
            }
            raw[sdof] = Some(terms);
        }
    }

    let mut rows: Vec<Option<Vec<(usize, f64)>>> = vec![None; ndof];
    let mut state = vec![0u8; ndof];
    let mut next = 0usize;
    for g in 0..ndof {
        resolve(g, &fixed, &raw, &mut rows, &mut state, &mut next)?;
    }
    let rows: Vec<Vec<(usize, f64)>> = rows.into_iter().map(|r| r.unwrap_or_default()).collect();
    Ok(ConstraintTransform {
        ndof,
        nretained: next,
        rows,
    })
}

fn constraint_pos(pos: &FxHashMap<Tag, usize>, tag: Tag, what: &str) -> Result<usize, FeaError> {
    pos.get(&tag)
        .copied()
        .ok_or_else(|| FeaError::bad_args(format!("{what}: constrained node {tag} does not exist")))
}

fn resolve(
    g: usize,
    fixed: &[bool],
    raw: &[Option<Vec<(usize, f64)>>],
    rows: &mut [Option<Vec<(usize, f64)>>],
    state: &mut [u8],
    next: &mut usize,
) -> Result<(), FeaError> {
    if state[g] == 2 {
        return Ok(());
    }
    if state[g] == 1 {
        return Err(FeaError::bad_args(
            "constraints (rigidDiaphragm/equalDOF/rigidLink): cyclic master/slave constraint dependency",
        ));
    }
    state[g] = 1;
    if fixed[g] {
        rows[g] = Some(Vec::new());
        state[g] = 2;
        return Ok(());
    }
    if let Some(terms) = &raw[g] {
        let terms = terms.clone();
        let mut acc: Vec<(usize, f64)> = Vec::new();
        for (m, coeff) in terms {
            if coeff == 0.0 {
                continue;
            }
            resolve(m, fixed, raw, rows, state, next)?;
            if let Some(mrow) = &rows[m] {
                for &(ridx, mc) in mrow {
                    let val = coeff * mc;
                    if val == 0.0 {
                        continue;
                    }
                    if let Some(entry) = acc.iter_mut().find(|(r, _)| *r == ridx) {
                        entry.1 += val;
                    } else {
                        acc.push((ridx, val));
                    }
                }
            }
        }
        rows[g] = Some(acc);
    } else {
        let ridx = *next;
        *next += 1;
        rows[g] = Some(vec![(ridx, 1.0)]);
    }
    state[g] = 2;
    Ok(())
}

/// `Tᵀ K T`（COO 三元组；允许重复位置，求解器累加）。
pub(crate) fn project_triplets(
    triplets: &[(usize, usize, f64)],
    transform: &ConstraintTransform,
) -> Vec<(usize, usize, f64)> {
    let mut out = Vec::new();
    for &(i, j, v) in triplets {
        if v == 0.0 {
            continue;
        }
        for &(a, ca) in &transform.rows[i] {
            for &(b, cb) in &transform.rows[j] {
                let val = v * ca * cb;
                if val != 0.0 {
                    out.push((a, b, val));
                }
            }
        }
    }
    out
}

/// `Tᵀ v`（长度 = `nretained`）。
pub(crate) fn project_vector(v: &[f64], transform: &ConstraintTransform) -> Vec<f64> {
    let mut out = vec![0.0f64; transform.nretained];
    for g in 0..transform.ndof {
        let vg = v[g];
        if vg == 0.0 {
            continue;
        }
        for &(a, ca) in &transform.rows[g] {
            out[a] += ca * vg;
        }
    }
    out
}

/// `T u_r`（长度 = `ndof`）。
pub(crate) fn expand_vector(u_r: &[f64], transform: &ConstraintTransform) -> Vec<f64> {
    let mut out = vec![0.0f64; transform.ndof];
    for g in 0..transform.ndof {
        let mut s = 0.0;
        for &(a, ca) in &transform.rows[g] {
            s += ca * u_r[a];
        }
        out[g] = if s == 0.0 { 0.0 } else { s };
    }
    out
}
