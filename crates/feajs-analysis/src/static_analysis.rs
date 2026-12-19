// SPDX-License-Identifier: MIT OR Apache-2.0
//! 线性静力（Static + LoadControl + Linear）—— M1 第一片。
//!
//! 对应 `docs/specs/M1-01-truss-elastic-static.md` §2.3–2.4：
//! 装配 `K` → 划去固定 dof → 解 `K_ff u_f = P_f` → 反力 `R = K u − P` → 提交。

use std::collections::BTreeMap;

use feajs_core::{Domain, ElemCtx, FeaError, Matrix, Tag, Vector};
use feajs_numerics::SolverKind;

/// 一次静态求解的统计。
#[derive(Clone, Debug, Default)]
pub struct RunStats {
    pub steps: usize,
    pub iterations: Vec<usize>,
    pub time: f64,
}

/// 装配全局切线刚度（**完整 dof 编号**：节点 tag 升序 × ndf；不消去约束）。
///
/// 返回坐标三元组 `(row, col, value)`（0-based，只含非零项；同位置多条相加即为该元）。
/// 会先对每个单元调用 `update`（按当前节点位移更新材料 trial 状态）。
pub fn assemble_tangent(domain: &mut Domain) -> Result<Vec<(usize, usize, f64)>, FeaError> {
    let ndm = domain.ndm;
    let ndf = domain.ndf;
    let order = domain.node_order();
    let pos: BTreeMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
    let mut triplets: Vec<(usize, usize, f64)> = Vec::new();
    {
        let Domain {
            nodes, elements, ..
        } = domain;
        let mut ctx = ElemCtx { nodes, ndm, ndf };
        for el in elements.values_mut() {
            el.update(&mut ctx)?;
            let nd = el.num_dof();
            let mut ke = Matrix::zeros(nd, nd);
            el.tangent_stiff(&mut ctx, &mut ke)?;
            let tags = el.node_tags();
            debug_assert_eq!(tags.len() * ndf, nd);
            for a in 0..nd {
                let ga = pos[&tags[a / ndf]] * ndf + (a % ndf);
                for b in 0..nd {
                    let v = ke[a][b];
                    if v != 0.0 {
                        let gb = pos[&tags[b / ndf]] * ndf + (b % ndf);
                        triplets.push((ga, gb, v));
                    }
                }
            }
        }
    }
    Ok(triplets)
}

/// 一步线性静力（`P` 为**本步**的全局荷载向量，按节点 tag 升序 × ndf 排列）。
///
/// 固定 dof 的位移保持 0（不参与求解）。结束后提交状态（nodes + elements）。
pub fn run_static_step(
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
) -> Result<RunStats, FeaError> {
    let ndm = domain.ndm;
    let ndf = domain.ndf;
    let order: Vec<Tag> = domain.node_order();
    let nn = order.len();
    let ndof = nn * ndf;
    if load_vector.len() != ndof {
        return Err(FeaError::bad_args(format!(
            "run_static_step: load vector length {} != ndof {ndof}",
            load_vector.len()
        )));
    }
    if load_vector.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite("load vector".to_string()));
    }

    // tag → 节点在 order 里的位置
    let pos: BTreeMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();

    // 固定 dof → None；自由 dof → Some(缩减序号)
    let mut free_of: Vec<Option<usize>> = vec![None; ndof];
    let mut nfree = 0usize;
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node(*tag)?;
        for d in 0..ndf {
            if !n.fixed[d] {
                free_of[i * ndf + d] = Some(nfree);
                nfree += 1;
            }
        }
    }

    // ---- 装配 K（完整 dof），再筛出自由 dof 的项 ----
    let all = assemble_tangent(domain)?;
    let mut triplets: Vec<(usize, usize, f64)> = Vec::with_capacity(all.len());
    for (i, j, v) in all {
        if let (Some(a), Some(b)) = (free_of[i], free_of[j]) {
            triplets.push((a, b, v));
        }
    }

    // ---- 右端项（缩减） ----
    let mut rhs = vec![0.0f64; nfree];
    for g in 0..ndof {
        if let Some(f) = free_of[g] {
            rhs[f] = load_vector[g];
        }
    }

    // ---- 求解 ----
    let u_free = feajs_numerics::solve(solver, nfree, &triplets, &rhs)?;

    // ---- 写回 trial 位移（固定 dof 保持 0） ----
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for (d, disp) in n.disp.iter_mut().enumerate() {
            let g = i * ndf + d;
            *disp = match free_of[g] {
                Some(f) => u_free[f],
                None => 0.0,
            };
        }
    }

    // ---- 反力 R = Σ_e f_e − P ----
    let mut r_global = vec![0.0f64; ndof];
    {
        let Domain {
            nodes, elements, ..
        } = domain;
        let mut ctx = ElemCtx { nodes, ndm, ndf };
        for el in elements.values_mut() {
            el.update(&mut ctx)?;
            let nd = el.num_dof();
            let mut fe = Vector::zeros(nd);
            el.resisting_force(&mut ctx, &mut fe)?;
            let tags = el.node_tags();
            for a in 0..nd {
                let ga = pos[&tags[a / ndf]] * ndf + (a % ndf);
                r_global[ga] += fe[a];
            }
        }
    }
    for (g, r) in r_global.iter_mut().enumerate() {
        *r -= load_vector[g];
    }
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for d in 0..ndf {
            n.reaction[d] = r_global[i * ndf + d];
        }
    }

    // ---- 提交（nodes + elements） ----
    domain.commit_state()?;

    Ok(RunStats {
        steps: 1,
        iterations: vec![1],
        time: 0.0,
    })
}

#[cfg(test)]
mod tests {
    #![allow(clippy::needless_range_loop)]
    use super::*;
    use feajs_elements::Truss;
    use feajs_materials::Elastic;

    #[test]
    fn single_bar_extension() {
        // 杆：节点 1 (0,0) 固定；节点 2 (L,0) 受 P → u = P L/(EA)
        let a = 10.0;
        let e = 1000.0;
        let l = 4.0;
        let p = 50.0;
        let mut d = Domain::new(2, 2).unwrap();
        d.add_node(1, vec![0.0, 0.0]).unwrap();
        d.add_node(2, vec![l, 0.0]).unwrap();
        d.node_mut(1).unwrap().fix_dof(0);
        d.node_mut(1).unwrap().fix_dof(1);
        d.node_mut(2).unwrap().fix_dof(1);
        let mat = Elastic::new(e).unwrap();
        let t = Truss::new(1, 1, 2, a, 2, 2, Box::new(mat)).unwrap();
        d.add_element(Box::new(t)).unwrap();

        let pv = vec![0.0, 0.0, p, 0.0]; // global order: node1(ux,uy), node2(ux,uy)
        let stats = run_static_step(&mut d, &pv, SolverKind::BandGeneral).unwrap();
        assert_eq!(stats.iterations, vec![1]);

        let expect = p * l / (e * a);
        let u = &d.node(2).unwrap().disp;
        assert!((u[0] - expect).abs() < 1e-12, "u = {u:?}");
        assert_eq!(u[1], 0.0);
        // reaction at node 1 = -P
        assert!((d.node(1).unwrap().reaction[0] + p).abs() < 1e-10);
        assert_eq!(d.node(1).unwrap().reaction[1], 0.0);
        // nodal residual at the free dof is ~0
        assert!(d.node(2).unwrap().reaction[0].abs() < 1e-9);
        // axial force = P (tension)
        let el = d.elements.values().next().unwrap();
        assert!((el.axial_force().unwrap() - p).abs() < 1e-10);
    }
}
