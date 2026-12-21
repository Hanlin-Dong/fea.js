// SPDX-License-Identifier: MIT OR Apache-2.0
//! 线性静力（Static + LoadControl + Linear）—— M1 第一片。
//!
//! 对应 `docs/specs/M1-01-truss-elastic-static.md` §2.3–2.4：
//! 装配 `K` → 划去固定 dof → 解 `K_ff u_f = P_f` → 反力 `R = K u − P` → 提交。

use feajs_core::{Domain, ElemCtx, FeaError, FxHashMap, Matrix, Tag, Vector};
use feajs_numerics::SolverKind;

use crate::algorithms::{l2_norm, run_algorithm, validate_fields, AlgoSpec, Conv, Eval};
use crate::diaphragm::{
    build_transform, expand_vector, project_triplets, project_vector, ConstraintTransform,
};

/// 一次静态求解的统计。
#[derive(Clone, Debug, Default)]
pub struct RunStats {
    pub steps: usize,
    pub iterations: Vec<usize>,
    /// 每步收敛测试的最终范数（M3-04；M7-01/M7-04 修订明确语义）：
    /// - 静力 `LoadControl` + `Linear` = 自由 dof 总位移范数 `‖u_free‖₂`；
    /// - `LoadControl` / `MinUnbalDispNorm` + `NewtonRaphson` / `ModifiedNewton` = 最终 `‖Δu‖₂`（`NormDispIncr`）；
    /// - `LoadControl` / `MinUnbalDispNorm` + 四种新算法（M7-04：`NewtonLineSearch` / `Broyden` / `BFGS` /
    ///   `KrylovNewton`）= 最终 `‖αΔu‖₂`（位移增量判据；隔板路径为完整 `‖T αΔu_r‖₂`）；
    /// - `DisplacementControl` / `ArcLength` = 最终残差 `‖R_free‖₂`（`NormUnbalance`；新算法在两者下沿用
    ///   积分器既有残差判据）；
    /// - 时程 = 最终 `‖Δu‖₂`（`NormDispIncr`）。
    pub norms: Vec<f64>,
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
    let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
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

/// 单遍装配的返回：`(切线刚度三元组, 内力向量)`。
type TangentAndResisting = (Vec<(usize, usize, f64)>, Vec<f64>);

/// 单遍装配：切线刚度三元组 + 内力向量（M3-04 性能：`update` → `tangent_stiff` → `resisting_force`
/// 每单元一次，复用一个 `Matrix`/`Vector` 缓冲，只查一遍 `node_tags`）。
///
/// 返回 `(k_triplets, f_int)`：`K` 与 `assemble_tangent` 同约定（完整 dof、只含非零项），
/// `f_int` 长度 = `pos.len() · ndf`（节点 tag 升序 × ndf）。
pub(crate) fn assemble_tangent_and_resisting(
    domain: &mut Domain,
    pos: &FxHashMap<Tag, usize>,
) -> Result<TangentAndResisting, FeaError> {
    let ndm = domain.ndm;
    let ndf = domain.ndf;
    let mut f = vec![0.0f64; pos.len() * ndf];
    let mut triplets: Vec<(usize, usize, f64)> = Vec::new();
    {
        let Domain {
            nodes, elements, ..
        } = domain;
        let mut ctx = ElemCtx { nodes, ndm, ndf };
        let mut ke = Matrix::zeros(0, 0);
        let mut fe = Vector::zeros(0);
        for el in elements.values_mut() {
            el.update(&mut ctx)?;
            let nd = el.num_dof();
            ke.reset_zeros(nd, nd);
            el.tangent_stiff(&mut ctx, &mut ke)?;
            fe.reset_zeros(nd);
            el.resisting_force(&mut ctx, &mut fe)?;
            let tags = el.node_tags();
            debug_assert_eq!(tags.len() * ndf, nd);
            for a in 0..nd {
                let ga = pos[&tags[a / ndf]] * ndf + (a % ndf);
                f[ga] += fe[a];
            }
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
    Ok((triplets, f))
}

/// 同 [`assemble_tangent_and_resisting`]，但用 `TransientContext` 预计算的单元全局 dof 映射
/// （`elem_offsets` / `elem_gmap`，M3-08）：热路径不分配 `node_tags()`、不逐 dof 查 `pos` 哈希表、
/// 不逐元素虚调用 `num_dof()`（由映射长度给出）；`f`（长度 = ndof）与 `triplets` 由调用方复用，
/// 进函数先清零。输出与 `assemble_tangent_and_resisting(domain, pos)` 逐位一致（单元顺序与累加顺序相同）。
pub(crate) fn assemble_tangent_and_resisting_map(
    domain: &mut Domain,
    elem_offsets: &[usize],
    elem_gmap: &[usize],
    f: &mut [f64],
    triplets: &mut Vec<(usize, usize, f64)>,
) -> Result<(), FeaError> {
    let ndm = domain.ndm;
    let ndf = domain.ndf;
    f.fill(0.0);
    triplets.clear();
    let Domain {
        nodes, elements, ..
    } = domain;
    if elem_offsets.len() != elements.len() + 1 {
        return Err(FeaError::bad_args(
            "TransientContext: element count changed since new() — rebuild the context",
        ));
    }
    let mut ctx = ElemCtx { nodes, ndm, ndf };
    let mut ke = Matrix::zeros(0, 0);
    let mut fe = Vector::zeros(0);
    for (idx, el) in elements.values_mut().enumerate() {
        let lo = elem_offsets[idx];
        let hi = elem_offsets[idx + 1];
        if hi < lo || hi > elem_gmap.len() {
            return Err(FeaError::bad_args(format!(
                "TransientContext: element dof map mismatch (offsets [{lo}, {hi})) — rebuild the context"
            )));
        }
        let nd = hi - lo;
        let gm = &elem_gmap[lo..hi];
        el.update(&mut ctx)?;
        ke.reset_zeros(nd, nd);
        el.tangent_stiff(&mut ctx, &mut ke)?;
        fe.reset_zeros(nd);
        el.resisting_force(&mut ctx, &mut fe)?;
        for a in 0..nd {
            f[gm[a]] += fe[a];
        }
        for a in 0..nd {
            let ga = gm[a];
            for b in 0..nd {
                let v = ke[a][b];
                if v != 0.0 {
                    triplets.push((ga, gm[b], v));
                }
            }
        }
    }
    Ok(())
}

/// 同 [`assemble_internal_force`]，但走预计算 dof 映射（`elem_offsets` / `elem_gmap`，M3-08）；
/// `f`（长度 = ndof）由调用方复用、进函数先清零。输出与原函数逐位一致（单元顺序与累加顺序相同）。
pub(crate) fn assemble_internal_force_map(
    domain: &mut Domain,
    elem_offsets: &[usize],
    elem_gmap: &[usize],
    update: bool,
    f: &mut [f64],
) -> Result<(), FeaError> {
    let ndm = domain.ndm;
    let ndf = domain.ndf;
    f.fill(0.0);
    let Domain {
        nodes, elements, ..
    } = domain;
    if elem_offsets.len() != elements.len() + 1 {
        return Err(FeaError::bad_args(
            "TransientContext: element count changed since new() — rebuild the context",
        ));
    }
    let mut ctx = ElemCtx { nodes, ndm, ndf };
    let mut fe = Vector::zeros(0);
    for (idx, el) in elements.values_mut().enumerate() {
        if update {
            el.update(&mut ctx)?;
        }
        let lo = elem_offsets[idx];
        let hi = elem_offsets[idx + 1];
        if hi < lo || hi > elem_gmap.len() {
            return Err(FeaError::bad_args(format!(
                "TransientContext: element dof map mismatch (offsets [{lo}, {hi})) — rebuild the context"
            )));
        }
        let nd = hi - lo;
        let gm = &elem_gmap[lo..hi];
        fe.reset_zeros(nd);
        el.resisting_force(&mut ctx, &mut fe)?;
        for a in 0..nd {
            f[gm[a]] += fe[a];
        }
    }
    Ok(())
}

/// 装配全局质量矩阵三元组（完整 dof，按节点 tag 升序 × ndf 编号；对称）：节点对角质量（`Node::mass`）
/// + 各单元质量矩阵（M3-02：`rho > 0` 的 `Truss` / `ElasticBeamColumn2D`）。重复项由求解器累加。
pub fn assemble_mass_matrix(domain: &mut Domain) -> Result<Vec<(usize, usize, f64)>, FeaError> {
    let ndm = domain.ndm;
    let ndf = domain.ndf;
    let order = domain.node_order();
    let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
    let mut triplets: Vec<(usize, usize, f64)> = Vec::new();
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node(*tag)?;
        for (d, &v) in n.mass.iter().enumerate() {
            if v != 0.0 {
                triplets.push((i * ndf + d, i * ndf + d, v));
            }
        }
    }
    {
        let Domain {
            nodes, elements, ..
        } = domain;
        let mut ctx = ElemCtx { nodes, ndm, ndf };
        for el in elements.values_mut() {
            if !el.has_mass() {
                continue;
            }
            let nd = el.num_dof();
            let mut me = Matrix::zeros(nd, nd);
            el.mass_matrix(&mut ctx, &mut me)?;
            let tags = el.node_tags();
            debug_assert_eq!(tags.len() * ndf, nd);
            for a in 0..nd {
                let ga = pos[&tags[a / ndf]] * ndf + (a % ndf);
                for b in 0..nd {
                    let v = me[a][b];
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

/// 静力步的收敛算法（M2-02；M7-04 增 4 种收敛算法）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Algorithm {
    /// 线性：一次求解、不做迭代（`iterations = [1]`）。
    Linear,
    /// 全 Newton-Raphson：每迭代重算切线；`‖Δu‖₂ < tol` 判收敛。
    NewtonRaphson {
        /// 收敛容差（绝对，`‖Δu‖₂ < tol`）。
        tol: f64,
        /// 每步最大迭代次数。
        max_iter: usize,
    },
    /// 修正 Newton：每步内复用该步第一次迭代的切线（初始刚度）。
    ModifiedNewton {
        /// 收敛容差（绝对，`‖Δu‖₂ < tol`）。
        tol: f64,
        /// 每步最大迭代次数。
        max_iter: usize,
    },
    /// Newton + Armijo 回溯线搜索（M7-04，clean-room）：每迭代 `K_t d = R`，沿 `d` 回溯选 `α`；
    /// `‖αΔu‖₂ < tol` 判收敛。`eta ∈ (0,1)` 为回退因子、`min_alpha ∈ (0,1)` 为最小步长。
    NewtonLineSearch {
        /// 收敛容差（绝对，`‖αΔu‖₂ < tol`）。
        tol: f64,
        /// 每步最大迭代次数（`>= 1`）。
        max_iter: usize,
        /// 线搜索回退因子（`(0,1)`）。
        eta: f64,
        /// 线搜索最小步长（`(0,1)`）。
        min_alpha: f64,
    },
    /// good Broyden 逆 Jacobian 更新（M7-04）：每步 `H₀ = K_t⁻¹`，`d = H R`，逆 Broyden 更新；
    /// `‖αΔu‖₂ < tol` 判收敛。
    Broyden {
        /// 收敛容差（绝对，`‖αΔu‖₂ < tol`）。
        tol: f64,
        /// 每步最大迭代次数（`>= 1`）。
        max_iter: usize,
    },
    /// BFGS 逆 Hessian 更新（M7-04）：每步 `H₀ = K_t⁻¹`，`d = H R`，BFGS 逆更新；
    /// `‖αΔu‖₂ < tol` 判收敛。
    #[allow(non_camel_case_types)]
    BFGS {
        /// 收敛容差（绝对，`‖αΔu‖₂ < tol`）。
        tol: f64,
        /// 每步最大迭代次数（`>= 1`）。
        max_iter: usize,
    },
    /// Newton + Anderson/Krylov(m) 加速（M7-04）：每迭代重算切线 Newton 方向并用最近 `max_dim` 个
    /// `(Δv, Δd)` 做 type-II Anderson 加速；`‖αΔu‖₂ < tol` 判收敛。`max_dim ∈ 1..=8`。
    KrylovNewton {
        /// 收敛容差（绝对，`‖αΔu‖₂ < tol`）。
        tol: f64,
        /// 每步最大迭代次数（`>= 1`）。
        max_iter: usize,
        /// Anderson 历史深度（`1..=8`）。
        max_dim: usize,
    },
}

/// 装配全局内力向量 `f_int = Σ_e f_e(u)`（会按当前 trial 位移调用 `el.update()`）。
pub(crate) fn assemble_internal_force(
    domain: &mut Domain,
    pos: &FxHashMap<Tag, usize>,
) -> Result<Vec<f64>, FeaError> {
    assemble_internal_force_inner(domain, pos, true)
}

fn assemble_internal_force_inner(
    domain: &mut Domain,
    pos: &FxHashMap<Tag, usize>,
    update: bool,
) -> Result<Vec<f64>, FeaError> {
    let ndm = domain.ndm;
    let ndf = domain.ndf;
    let mut f = vec![0.0f64; domain.node_order().len() * ndf];
    {
        let Domain {
            nodes, elements, ..
        } = domain;
        let mut ctx = ElemCtx { nodes, ndm, ndf };
        let mut fe = Vector::zeros(0);
        for el in elements.values_mut() {
            if update {
                el.update(&mut ctx)?;
            }
            let nd = el.num_dof();
            fe.reset_zeros(nd);
            el.resisting_force(&mut ctx, &mut fe)?;
            let tags = el.node_tags();
            for a in 0..nd {
                let ga = pos[&tags[a / ndf]] * ndf + (a % ndf);
                f[ga] += fe[a];
            }
        }
    }
    Ok(f)
}

/// 写反力：`R = f_int − P`。
fn write_reactions(
    domain: &mut Domain,
    order: &[Tag],
    f_int: &[f64],
    load_vector: &[f64],
) -> Result<(), FeaError> {
    let ndf = domain.ndf;
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for d in 0..ndf {
            n.reaction[d] = f_int[i * ndf + d] - load_vector[i * ndf + d];
        }
    }
    Ok(())
}

/// 自由 dof 表：`None` = 固定；`Some(k)` = 缩减后的第 k 个自由 dof。
pub(crate) fn free_dof_map(
    domain: &Domain,
    order: &[Tag],
) -> Result<(Vec<Option<usize>>, usize), FeaError> {
    let ndf = domain.ndf;
    let ndof = order.len() * ndf;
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
    Ok((free_of, nfree))
}

/// 一步线性静力（`P` 为**本步**的全局荷载向量，按节点 tag 升序 × ndf 排列）。
///
/// 固定 dof 的位移保持 0（不参与求解）。结束后提交状态（nodes + elements）。
pub fn run_static_step(
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
) -> Result<RunStats, FeaError> {
    match run_static_step_inner(domain, load_vector, solver) {
        Ok(stats) => Ok(stats),
        Err(e) => {
            // 任何失败（求解奇异 / 状态确定错误等）→ 回滚到上一收敛步（节点 + 单元查询缓存）
            domain.revert_to_last_commit()?;
            Err(e)
        }
    }
}

fn run_static_step_inner(
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
) -> Result<RunStats, FeaError> {
    let ndf = domain.ndf;
    let order: Vec<Tag> = domain.node_order();
    let ndof = order.len() * ndf;
    if load_vector.len() != ndof {
        return Err(FeaError::bad_args(format!(
            "run_static_step: load vector length {} != ndof {ndof}",
            load_vector.len()
        )));
    }
    if load_vector.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite("load vector".to_string()));
    }
    if !domain.diaphragms.is_empty() {
        return run_static_step_with_diaphragm(domain, load_vector, solver);
    }

    // tag → 节点在 order 里的位置
    let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
    let (free_of, nfree) = free_dof_map(domain, &order)?;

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
    let norm = u_free.iter().map(|x| x * x).sum::<f64>().sqrt();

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

    // ---- 反力 R = f_int − P ----
    let f_int = assemble_internal_force(domain, &pos)?;
    write_reactions(domain, &order, &f_int, load_vector)?;

    // ---- 提交（nodes + elements） ----
    domain.commit_state()?;

    Ok(RunStats {
        steps: 1,
        iterations: vec![1],
        norms: vec![norm],
        time: 0.0,
    })
}

/// 带刚性隔板约束的一步线性静力（`K_r = Tᵀ K T`、`P_r = Tᵀ P`；`u = T u_r`）。
fn run_static_step_with_diaphragm(
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
) -> Result<RunStats, FeaError> {
    let ndf = domain.ndf;
    let order: Vec<Tag> = domain.node_order();
    let ndof = order.len() * ndf;
    if load_vector.len() != ndof {
        return Err(FeaError::bad_args(format!(
            "run_static_step: load vector length {} != ndof {ndof}",
            load_vector.len()
        )));
    }
    if load_vector.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite("load vector".to_string()));
    }
    let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
    let tr = build_transform(domain, &order, &pos)?;
    let all = assemble_tangent(domain)?;
    let k_r = project_triplets(&all, &tr);
    let p_r = project_vector(load_vector, &tr);
    let u_r = if tr.nretained == 0 {
        Vec::new()
    } else {
        feajs_numerics::solve(solver, tr.nretained, &k_r, &p_r)?
    };
    let norm = u_r.iter().map(|x| x * x).sum::<f64>().sqrt();
    let u_full = expand_vector(&u_r, &tr);
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node_mut(*tag)?;
        for d in 0..ndf {
            n.disp[d] = u_full[i * ndf + d];
        }
    }
    let f_int = assemble_internal_force(domain, &pos)?;
    write_reactions(domain, &order, &f_int, load_vector)?;
    domain.commit_state()?;
    Ok(RunStats {
        steps: 1,
        iterations: vec![1],
        norms: vec![norm],
        time: 0.0,
    })
}

/// 一步非线性静力（Newton-Raphson / ModifiedNewton）。
///
/// 迭代结构与 OpenSees 的 NewtonRaphson 同构：每迭代
/// `K_t = assemble_tangent(u)`（ModifiedNewton 只在第 1 次迭代算）→ `R = P − f_int(u)` →
/// 解 `K_ff Δu = R_f` → `u ← u + Δu` → `‖Δu‖₂ < tol` 则收敛。
/// 超过 `max_iter` 未收敛 → 回滚到上一收敛步并返回 `FeaError::Convergence`。
/// 收敛后写反力 `R = f_int − P` 并提交。
pub fn run_newton_step(
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
    algorithm: Algorithm,
) -> Result<RunStats, FeaError> {
    match run_newton_step_inner(domain, load_vector, solver, algorithm) {
        Ok(stats) => Ok(stats),
        Err(e) => {
            // 不收敛 / 求解奇异 / 状态确定错误 → 统一回滚到上一收敛步
            domain.revert_to_last_commit()?;
            Err(e)
        }
    }
}

fn run_newton_step_inner(
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
    algorithm: Algorithm,
) -> Result<RunStats, FeaError> {
    let (tol, max_iter, modified) = if let Algorithm::Linear = algorithm {
        return run_static_step(domain, load_vector, solver);
    } else {
        validate_fields(algorithm)?;
        match algorithm {
            Algorithm::NewtonRaphson { tol, max_iter } => (tol, max_iter, false),
            Algorithm::ModifiedNewton { tol, max_iter } => (tol, max_iter, true),
            Algorithm::NewtonLineSearch { tol, max_iter, .. }
            | Algorithm::Broyden { tol, max_iter }
            | Algorithm::BFGS { tol, max_iter }
            | Algorithm::KrylovNewton { tol, max_iter, .. } => (tol, max_iter, false),
            Algorithm::Linear => unreachable!(),
        }
    };

    let ndf = domain.ndf;
    let order: Vec<Tag> = domain.node_order();
    let ndof = order.len() * ndf;
    if load_vector.len() != ndof {
        return Err(FeaError::bad_args(format!(
            "run_newton_step: load vector length {} != ndof {ndof}",
            load_vector.len()
        )));
    }
    if load_vector.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite("load vector".to_string()));
    }
    let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
    if !matches!(
        algorithm,
        Algorithm::NewtonRaphson { .. } | Algorithm::ModifiedNewton { .. }
    ) {
        // M7-04：四种新收敛算法（含刚性隔板投影路径）
        if !domain.diaphragms.is_empty() {
            let tr = build_transform(domain, &order, &pos)?;
            return run_load_algorithm(
                domain,
                load_vector,
                solver,
                algorithm,
                &order,
                &pos,
                AlgoSpace::Diaphragm(&tr),
            );
        }
        let (free_of, nfree) = free_dof_map(domain, &order)?;
        return run_load_algorithm(
            domain,
            load_vector,
            solver,
            algorithm,
            &order,
            &pos,
            AlgoSpace::Free {
                free_of: &free_of,
                nfree,
            },
        );
    }
    if !domain.diaphragms.is_empty() {
        return run_newton_step_with_diaphragm(
            domain,
            load_vector,
            solver,
            tol,
            max_iter,
            modified,
        );
    }
    let (free_of, nfree) = free_dof_map(domain, &order)?;

    let mut iterations = 0usize;
    let mut last_norm = f64::INFINITY;
    let mut converged = false;
    let mut k_first: Option<Vec<(usize, usize, f64)>> = None;

    while iterations < max_iter {
        // ---- 切线刚度（完整 dof） ----
        // 非 modified（或 modified 首次迭代）：单遍装配 K + f_int（M3-04：每迭代一次 update）；
        // ModifiedNewton 复用旧切线时仅装配内力（update + resisting_force）
        let (k_full, f_int): (Vec<(usize, usize, f64)>, Vec<f64>) = if modified {
            match &k_first {
                Some(k) => (k.clone(), assemble_internal_force(domain, &pos)?),
                None => {
                    let (k, f) = assemble_tangent_and_resisting(domain, &pos)?;
                    k_first = Some(k.clone());
                    (k, f)
                }
            }
        } else {
            assemble_tangent_and_resisting(domain, &pos)?
        };

        // ---- 缩减残差 R_f = (P − f_int)_free ----
        let mut rhs = vec![0.0f64; nfree];
        for g in 0..ndof {
            if let Some(f) = free_of[g] {
                rhs[f] = load_vector[g] - f_int[g];
            }
        }

        // ---- 解 K_ff Δu = R_f ----
        let mut trip: Vec<(usize, usize, f64)> = Vec::with_capacity(k_full.len());
        for (i, j, v) in &k_full {
            if let (Some(a), Some(b)) = (free_of[*i], free_of[*j]) {
                trip.push((a, b, *v));
            }
        }
        let du = feajs_numerics::solve(solver, nfree, &trip, &rhs)?;

        // ---- u ← u + Δu ----
        let mut norm2 = 0.0f64;
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node_mut(*tag)?;
            for (d, disp) in n.disp.iter_mut().enumerate() {
                let g = i * ndf + d;
                if let Some(f) = free_of[g] {
                    *disp += du[f];
                    norm2 += du[f] * du[f];
                }
            }
        }
        iterations += 1;
        last_norm = norm2.sqrt();
        if last_norm < tol {
            converged = true;
            break;
        }
    }

    if !converged {
        // 不收敛 → 由外层包装回滚到上一收敛步
        return Err(FeaError::Convergence {
            iter: iterations,
            norm: last_norm,
            test: "NormDispIncr",
        });
    }

    // ---- 反力 R = f_int − P，再提交 ----
    let f_int = assemble_internal_force(domain, &pos)?;
    write_reactions(domain, &order, &f_int, load_vector)?;
    domain.commit_state()?;

    Ok(RunStats {
        steps: 1,
        iterations: vec![iterations],
        norms: vec![last_norm],
        time: 0.0,
    })
}

/// 一步新算法（M7-04）的变量空间映射：自由 dof 或刚性隔板保留坐标。
enum AlgoSpace<'a> {
    /// 无隔板：变量 = 自由 dof 位移（固定 dof 不参与）。
    Free {
        free_of: &'a [Option<usize>],
        nfree: usize,
    },
    /// 刚性隔板：变量 = 保留坐标 `u_r`，`u_full = T u_r`。
    Diaphragm(&'a ConstraintTransform),
}

impl AlgoSpace<'_> {
    fn dim(&self) -> usize {
        match self {
            AlgoSpace::Free { nfree, .. } => *nfree,
            AlgoSpace::Diaphragm(tr) => tr.nretained,
        }
    }

    fn initial_x(&self, domain: &Domain, order: &[Tag], ndf: usize) -> Result<Vec<f64>, FeaError> {
        let mut x = vec![0.0f64; self.dim()];
        match self {
            AlgoSpace::Free { free_of, nfree } => {
                for (i, tag) in order.iter().enumerate() {
                    let n = domain.node(*tag)?;
                    for d in 0..ndf {
                        if let Some(r) = free_of[i * ndf + d] {
                            x[r] = n.disp[d];
                        }
                    }
                }
                debug_assert_eq!(x.len(), *nfree);
            }
            AlgoSpace::Diaphragm(tr) => {
                // 保留坐标 r 对应唯一（未固定、非从属）dof 行 [(r, 1.0)]；
                // 退化为主从同坐标且约束合并为 [(r, 1.0)] 时写入同一保留值（相容）。
                for (i, tag) in order.iter().enumerate() {
                    let n = domain.node(*tag)?;
                    for (d, &val) in n.disp.iter().enumerate().take(ndf) {
                        let g = i * ndf + d;
                        let row = &tr.rows[g];
                        if row.len() == 1 && row[0].1 == 1.0 {
                            x[row[0].0] = val;
                        }
                    }
                }
            }
        }
        Ok(x)
    }

    fn write_x(
        &self,
        domain: &mut Domain,
        order: &[Tag],
        ndf: usize,
        x: &[f64],
    ) -> Result<(), FeaError> {
        match self {
            AlgoSpace::Free { free_of, .. } => {
                for (i, tag) in order.iter().enumerate() {
                    let n = domain.node_mut(*tag)?;
                    for d in 0..ndf {
                        if let Some(r) = free_of[i * ndf + d] {
                            n.disp[d] = x[r];
                        }
                    }
                }
            }
            AlgoSpace::Diaphragm(tr) => {
                let full = expand_vector(x, tr);
                for (i, tag) in order.iter().enumerate() {
                    let n = domain.node_mut(*tag)?;
                    for d in 0..ndf {
                        n.disp[d] = full[i * ndf + d];
                    }
                }
            }
        }
        Ok(())
    }

    fn step_norm(&self, dx: &[f64]) -> f64 {
        match self {
            AlgoSpace::Free { .. } => l2_norm(dx),
            AlgoSpace::Diaphragm(tr) => l2_norm(&expand_vector(dx, tr)),
        }
    }
}

/// 新算法（M7-04）的 `(tol, max_iter, spec, test_name)`。
fn algorithm_exec(algorithm: Algorithm) -> (f64, usize, AlgoSpec, &'static str) {
    match algorithm {
        Algorithm::NewtonLineSearch {
            tol,
            max_iter,
            eta,
            min_alpha,
        } => (
            tol,
            max_iter,
            AlgoSpec::NewtonLineSearch { eta, min_alpha },
            "NewtonLineSearch",
        ),
        Algorithm::Broyden { tol, max_iter } => (tol, max_iter, AlgoSpec::Broyden, "Broyden"),
        Algorithm::BFGS { tol, max_iter } => (tol, max_iter, AlgoSpec::Bfgs, "BFGS"),
        Algorithm::KrylovNewton {
            tol,
            max_iter,
            max_dim,
        } => (
            tol,
            max_iter,
            AlgoSpec::KrylovNewton { max_dim },
            "KrylovNewton",
        ),
        _ => unreachable!("algorithm_exec requires one of the M7-04 algorithms"),
    }
}

/// 一步 `LoadControl` / `MinUnbalDispNorm` + M7-04 新算法（含刚性隔板投影）。
///
/// 收敛判据 `‖αΔu‖₂ < tol`（隔板路径为完整 `‖T αΔu_r‖₂`）；`norms = [最终 ‖αΔu‖₂]`；
/// 超过 `max_iter` / 奇异 → 错误（由外层 `run_newton_step` 回滚）。
#[allow(clippy::too_many_arguments)]
fn run_load_algorithm(
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
    algorithm: Algorithm,
    order: &[Tag],
    pos: &FxHashMap<Tag, usize>,
    space: AlgoSpace,
) -> Result<RunStats, FeaError> {
    let ndf = domain.ndf;
    let n = space.dim();
    let x0 = space.initial_x(domain, order, ndf)?;
    let (tol, max_iter, spec, test_name) = algorithm_exec(algorithm);
    let mut eval = |domain: &mut Domain, x: &[f64], tangent: bool| -> Result<Eval, FeaError> {
        space.write_x(domain, order, ndf, x)?;
        let (k_opt, f_int) = if tangent {
            let (k, f) = assemble_tangent_and_resisting(domain, pos)?;
            (Some(k), f)
        } else {
            (None, assemble_internal_force(domain, pos)?)
        };
        let (r, jac) = match &space {
            AlgoSpace::Free { free_of, .. } => {
                let mut r = vec![0.0f64; n];
                for g in 0..load_vector.len() {
                    if let Some(rr) = free_of[g] {
                        r[rr] = load_vector[g] - f_int[g];
                    }
                }
                if r.iter().any(|v| !v.is_finite()) {
                    return Err(FeaError::NonFinite(format!(
                        "{test_name}: residual is not finite"
                    )));
                }
                let jac = match k_opt {
                    Some(k) => {
                        let mut trip = Vec::with_capacity(k.len());
                        for (i, j, v) in k {
                            if let (Some(a), Some(b)) = (free_of[i], free_of[j]) {
                                trip.push((a, b, v));
                            }
                        }
                        trip
                    }
                    None => Vec::new(),
                };
                (r, jac)
            }
            AlgoSpace::Diaphragm(tr) => {
                let r_full: Vec<f64> = load_vector
                    .iter()
                    .zip(f_int.iter())
                    .map(|(p, f)| p - f)
                    .collect();
                if r_full.iter().any(|v| !v.is_finite()) {
                    return Err(FeaError::NonFinite(format!(
                        "{test_name}: residual is not finite"
                    )));
                }
                let r = project_vector(&r_full, tr);
                let jac = match k_opt {
                    Some(k) => project_triplets(&k, tr),
                    None => Vec::new(),
                };
                (r, jac)
            }
        };
        Ok(Eval { r, jac })
    };
    let step_norm = |dx: &[f64]| space.step_norm(dx);
    let conv = Conv::Step {
        step_norm: &step_norm,
    };
    let outcome = run_algorithm(
        domain, n, x0, solver, tol, max_iter, spec, test_name, conv, &mut eval,
    )?;
    // 最终状态写入（收敛点；随后装配反力并提交）
    let _ = eval(domain, &outcome.x, false)?;
    let f_int = assemble_internal_force(domain, pos)?;
    write_reactions(domain, order, &f_int, load_vector)?;
    domain.commit_state()?;
    Ok(RunStats {
        steps: 1,
        iterations: vec![outcome.iterations],
        norms: vec![outcome.last_norm],
        time: 0.0,
    })
}

/// 带刚性隔板约束的一步 Newton（收敛判据与无隔板 Newton 一致：每轮先解
/// `K_r Δu_r = Tᵀ(P − f_int)`（`K_r = Tᵀ K T`）、更新 `u ← u + T Δu_r`，再以
/// `‖Δu‖₂ < tol` 判收敛（`NormDispIncr`）；线性弹性步与无隔板一致为 2 次迭代）。
/// `iterations` / `norms` 语义同无隔板路径（`RunStats.norms` 记最终 `‖Δu‖₂`）。
fn run_newton_step_with_diaphragm(
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
    tol: f64,
    max_iter: usize,
    modified: bool,
) -> Result<RunStats, FeaError> {
    let ndf = domain.ndf;
    let order: Vec<Tag> = domain.node_order();
    let ndof = order.len() * ndf;
    if load_vector.len() != ndof {
        return Err(FeaError::bad_args(format!(
            "run_newton_step: load vector length {} != ndof {ndof}",
            load_vector.len()
        )));
    }
    if load_vector.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite("load vector".to_string()));
    }
    let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
    let tr = build_transform(domain, &order, &pos)?;
    let mut iterations = 0usize;
    let mut last_norm = f64::INFINITY;
    let mut converged = false;
    let mut k_first: Option<Vec<(usize, usize, f64)>> = None;
    while iterations < max_iter {
        // ---- 切线刚度（完整 dof）与内力（与无隔板 Newton 同构） ----
        let (k_full, f_int): (Vec<(usize, usize, f64)>, Vec<f64>) = if modified {
            match &k_first {
                Some(k) => (k.clone(), assemble_internal_force(domain, &pos)?),
                None => {
                    let (k, f) = assemble_tangent_and_resisting(domain, &pos)?;
                    k_first = Some(k.clone());
                    (k, f)
                }
            }
        } else {
            assemble_tangent_and_resisting(domain, &pos)?
        };
        // ---- 缩减残差 R_r = Tᵀ(P − f_int) ----
        let mut r_full = vec![0.0f64; ndof];
        for g in 0..ndof {
            r_full[g] = load_vector[g] - f_int[g];
        }
        let r_r = project_vector(&r_full, &tr);
        // ---- 解 K_r Δu_r = R_r（K_r = Tᵀ K T） ----
        let k_r = project_triplets(&k_full, &tr);
        let du_r = if tr.nretained == 0 {
            Vec::new()
        } else {
            feajs_numerics::solve(solver, tr.nretained, &k_r, &r_r)?
        };
        // ---- u ← u + T Δu_r；收敛测试 ‖Δu‖₂ < tol（NormDispIncr） ----
        let du_full = expand_vector(&du_r, &tr);
        let mut norm2 = 0.0f64;
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node_mut(*tag)?;
            for d in 0..ndf {
                let inc = du_full[i * ndf + d];
                n.disp[d] += inc;
                norm2 += inc * inc;
            }
        }
        iterations += 1;
        last_norm = norm2.sqrt();
        if last_norm < tol {
            converged = true;
            break;
        }
    }
    if !converged {
        // 不收敛 → 由外层包装回滚到上一收敛步
        return Err(FeaError::Convergence {
            iter: iterations,
            norm: last_norm,
            test: "NormDispIncr",
        });
    }
    // ---- 反力 R = f_int − P（全部 dof：固定 dof 为支座反力，从 dof 为约束力），再提交 ----
    let f_int = assemble_internal_force(domain, &pos)?;
    write_reactions(domain, &order, &f_int, load_vector)?;
    domain.commit_state()?;
    Ok(RunStats {
        steps: 1,
        iterations: vec![iterations],
        norms: vec![last_norm],
        time: 0.0,
    })
}

/// 静力积分器（M2-03 / M7-01）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Integrator {
    /// 荷载控制：每步 `t += step`；荷载 = `P(t)`。
    LoadControl {
        /// 步长（非 0、有限）。
        step: f64,
    },
    /// 位移控制：每步把节点 `node` 的 dof（0-based）**位移增加 `step`**；荷载因子/伪时间 `t`
    /// 由外加约束下的平衡解出（`P(t)` 中 Constant 序列不变，Linear 序列 = `t` 倍）。
    DisplacementControl {
        /// 受控节点。
        node: Tag,
        /// 受控自由度（0-based，须为自由 dof）。
        dof: usize,
        /// 每步位移增量（非 0、有限）。
        step: f64,
    },
    /// 柱面弧长法（M7-01）：位移范数约束 `‖Δu‖₂ = Δs`（Crisfield 1981 柱面弧长，自写）。
    /// 参数仅 `step = Δs > 0`（有限）；需非零 `dP/dt`（非冻结 `LinearSeries` 等）。
    ArcLength {
        /// 弧长半径（每步位移增量 2-范数；有限且 `> 0`）。
        step: f64,
    },
    /// 自适应荷载控制（M7-01）：每步荷载增量 `Δλ` 按上一成功步迭代次数 `k` 调整：
    /// `Δλ_next = sign(Δλ) · clamp(|Δλ| · jd / max(k, 1), min_lambda, max_lambda)`。
    MinUnbalDispNorm {
        /// 首步荷载增量（非 0、有限；符号即荷载方向）。
        dlambda1: f64,
        /// 目标迭代次数（`>= 1`）。
        jd: usize,
        /// 步长绝对值下限（`> 0`，有限）。
        min_lambda: f64,
        /// 步长绝对值上限（`>= min_lambda`，有限）。
        max_lambda: f64,
    },
}

/// 校验「需要迭代」的静力算法（`ArcLength` / `DisplacementControl` / `MinUnbalDispNorm`）：
/// `Linear` → `badArgs`；`tol` 有限且 `> 0`；`max_iter >= 1`。返回 `(tol, max_iter, modified)`。
///
/// 供各步函数与 `Session` 的循环前校验共用（因此 `run(0)` 也执行同样的校验）。
pub fn validate_nonlinear_algorithm(
    algorithm: Algorithm,
    what: &str,
) -> Result<(f64, usize, bool), FeaError> {
    if let Algorithm::Linear = algorithm {
        return Err(FeaError::bad_args(format!(
            "{what} requires a nonlinear algorithm (NewtonRaphson / ModifiedNewton / NewtonLineSearch / Broyden / BFGS / KrylovNewton); Linear is not supported"
        )));
    }
    validate_fields(algorithm)?;
    Ok(match algorithm {
        Algorithm::NewtonRaphson { tol, max_iter } => (tol, max_iter, false),
        Algorithm::ModifiedNewton { tol, max_iter } => (tol, max_iter, true),
        Algorithm::NewtonLineSearch { tol, max_iter, .. }
        | Algorithm::Broyden { tol, max_iter }
        | Algorithm::BFGS { tol, max_iter }
        | Algorithm::KrylovNewton { tol, max_iter, .. } => (tol, max_iter, false),
        Algorithm::Linear => unreachable!(),
    })
}

/// 一步位移控制（DisplacementControl，2D 截面 / 1D 试验常用）。
///
/// 流程（每迭代）：`K = assemble_tangent(u)`（ModifiedNewton 复用第 1 次）→ `f_int = Σ f_e(u)` →
/// `(P, dP/dt) = load_fn(t)` → 残差 `R_g = P_g − f_int,g`（**全部**自由 dof，含受控 dof 的平衡行）→
/// `‖R‖₂ < tol` 则收敛；否则解增广系统 `K Δu − (dP/dt) Δt = R`（受控 dof 的 Δu 列换成 Δt 列）→
/// 更新 `u += Δu`、`t += Δt`。受控 dof 的位移在本步开始时直接 `+= incr` 并保持不动。
///
/// 返回 `(RunStats, t_final)`。不收敛 / 求解失败 → 回滚 + 错误。
#[allow(clippy::too_many_arguments)]
pub fn run_disp_ctrl_step<F>(
    domain: &mut Domain,
    load_fn: &F,
    t0: f64,
    node: Tag,
    dof: usize,
    incr: f64,
    solver: SolverKind,
    algorithm: Algorithm,
) -> Result<(RunStats, f64), FeaError>
where
    F: Fn(f64) -> Result<(Vec<f64>, Vec<f64>), FeaError>,
{
    match run_disp_ctrl_step_inner(domain, load_fn, t0, node, dof, incr, solver, algorithm) {
        Ok(v) => Ok(v),
        Err(e) => {
            // 不收敛 / 求解奇异 / 状态确定错误 → 统一回滚到上一收敛步
            domain.revert_to_last_commit()?;
            Err(e)
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn run_disp_ctrl_step_inner<F>(
    domain: &mut Domain,
    load_fn: &F,
    t0: f64,
    node: Tag,
    dof: usize,
    incr: f64,
    solver: SolverKind,
    algorithm: Algorithm,
) -> Result<(RunStats, f64), FeaError>
where
    F: Fn(f64) -> Result<(Vec<f64>, Vec<f64>), FeaError>,
{
    if !domain.diaphragms.is_empty() {
        return Err(FeaError::Unimplemented(
            "DisplacementControl with rigidDiaphragm is not supported (use LoadControl)"
                .to_string(),
        ));
    }
    let (tol, max_iter, modified) = validate_nonlinear_algorithm(algorithm, "DisplacementControl")?;
    if !incr.is_finite() {
        return Err(FeaError::NonFinite(format!(
            "DisplacementControl: step = {incr}"
        )));
    }
    if incr == 0.0 {
        return Err(FeaError::bad_args(
            "DisplacementControl: step must be non-zero",
        ));
    }
    let ndf = domain.ndf;
    let order: Vec<Tag> = domain.node_order();
    let ndof = order.len() * ndf;
    let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
    let node_pos = *pos.get(&node).ok_or(FeaError::NotFound {
        kind: "node",
        tag: node,
    })?;
    if dof >= ndf {
        return Err(FeaError::bad_args(format!(
            "DisplacementControl: dof {dof} out of range (ndf = {ndf})"
        )));
    }
    {
        let n = domain.node(node)?;
        if n.fixed[dof] {
            return Err(FeaError::bad_args(format!(
                "DisplacementControl: dof {dof} of node {node} is fixed"
            )));
        }
    }
    let (free_of, nfree) = free_dof_map(domain, &order)?;
    let g_c = node_pos * ndf + dof;
    let c_col = free_of[g_c].ok_or_else(|| {
        FeaError::bad_args(format!(
            "DisplacementControl: dof {dof} of node {node} is fixed"
        ))
    })?;

    if !matches!(
        algorithm,
        Algorithm::NewtonRaphson { .. } | Algorithm::ModifiedNewton { .. }
    ) {
        // M7-04：四种新算法（增广系统：变量 = 非受控自由 dof 位移增量 + 荷载因子 t）
        return run_disp_ctrl_step_algorithm(
            domain, load_fn, t0, &order, &pos, &free_of, nfree, node, dof, incr, c_col, solver,
            algorithm,
        );
    }

    // 受控 dof 前进 incr（固定；迭代中 Δu_c = 0）
    domain.node_mut(node)?.disp[dof] += incr;

    let mut t = t0;
    let mut iterations = 0usize;
    let mut last_norm: f64;
    let mut converged = false;
    let mut k_first: Option<Vec<(usize, usize, f64)>> = None;

    loop {
        // ---- 切线 ----
        // 非 modified（或 modified 首次迭代）：单遍装配 K + f_int（M3-04：每迭代一次 update）；
        // ModifiedNewton 复用旧切线时仅装配内力（update + resisting_force）
        let (k_full, f_int): (Vec<(usize, usize, f64)>, Vec<f64>) = if modified {
            match &k_first {
                Some(k) => (k.clone(), assemble_internal_force(domain, &pos)?),
                None => {
                    let (k, f) = assemble_tangent_and_resisting(domain, &pos)?;
                    k_first = Some(k.clone());
                    (k, f)
                }
            }
        } else {
            assemble_tangent_and_resisting(domain, &pos)?
        };
        let (p, dp) = load_fn(t)?;
        if p.len() != ndof || dp.len() != ndof {
            return Err(FeaError::bad_args(
                "DisplacementControl: load vector length mismatch",
            ));
        }
        // ---- 残差 R_g = P_g − f_int,g（自由 dof） ----
        let mut rhs = vec![0.0f64; nfree];
        let mut norm2 = 0.0f64;
        for g in 0..ndof {
            if let Some(r) = free_of[g] {
                let v = p[g] - f_int[g];
                rhs[r] = v;
                norm2 += v * v;
            }
        }
        last_norm = norm2.sqrt();
        if last_norm < tol {
            converged = true;
            break;
        }
        if iterations >= max_iter {
            break;
        }
        // ---- 增广系统：列 = 自由 dof 编号；受控 dof 列 c_col 换成 Δt 列（系数 −dP_g） ----
        let mut trip: Vec<(usize, usize, f64)> = Vec::with_capacity(k_full.len() + nfree);
        for (i, j, v) in &k_full {
            if let (Some(r), Some(c)) = (free_of[*i], free_of[*j]) {
                if c != c_col {
                    trip.push((r, c, *v));
                }
            }
        }
        for g in 0..ndof {
            if let Some(r) = free_of[g] {
                if dp[g] != 0.0 {
                    trip.push((r, c_col, -dp[g]));
                }
            }
        }
        let du = feajs_numerics::solve(solver, nfree, &trip, &rhs)?;
        // ---- 更新 u（受控 dof 除外）与 t ----
        let dt = du[c_col];
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node_mut(*tag)?;
            for (d, disp) in n.disp.iter_mut().enumerate() {
                let g = i * ndf + d;
                if g == g_c {
                    continue;
                }
                if let Some(r) = free_of[g] {
                    *disp += du[r];
                }
            }
        }
        t += dt;
        iterations += 1;
    }

    if !converged {
        return Err(FeaError::Convergence {
            iter: iterations,
            norm: last_norm,
            test: "NormUnbalance",
        });
    }

    // ---- 反力 R = f_int − P（最终 t）；提交 ----
    let f_int = assemble_internal_force(domain, &pos)?;
    let (p, _) = load_fn(t)?;
    write_reactions(domain, &order, &f_int, &p)?;
    domain.commit_state()?;

    Ok((
        RunStats {
            steps: 1,
            iterations: vec![iterations],
            norms: vec![last_norm],
            time: t,
        },
        t,
    ))
}

/// 一步位移控制 + M7-04 新算法（增广系统，收敛判据沿用 `DisplacementControl` 的残差 `‖R_free‖₂ < tol`）。
///
/// 未知量 `x ∈ R^{nfree}`：`r ≠ c_col` 为自由 dof `r` 相对步首（受控 dof 已前移 `incr`）的位移增量，
/// `r = c_col` 为荷载因子 `t`（受控 dof 位移固定为步首值）。残差 `R_g = P_g(t) − f_int,g(u)`（全部自由 dof 行）；
/// 雅可比列 `r ≠ c_col` 为 `K[:, r]`，列 `c_col` 为 `−dP/dt`（既有 Newton 增广矩阵同一约定）。
/// 算法方向作用于该增广系统；`iterations` 为更新次数，`norms = [最终 ‖R‖₂]`，失败 `test = 算法名`。
#[allow(clippy::too_many_arguments)]
fn run_disp_ctrl_step_algorithm<F>(
    domain: &mut Domain,
    load_fn: &F,
    t0: f64,
    order: &[Tag],
    pos: &FxHashMap<Tag, usize>,
    free_of: &[Option<usize>],
    nfree: usize,
    node: Tag,
    dof: usize,
    incr: f64,
    c_col: usize,
    solver: SolverKind,
    algorithm: Algorithm,
) -> Result<(RunStats, f64), FeaError>
where
    F: Fn(f64) -> Result<(Vec<f64>, Vec<f64>), FeaError>,
{
    let ndf = domain.ndf;
    let ndof = order.len() * ndf;
    // 受控 dof 前进 incr 后固定；记录步首完整位移（base_u）
    domain.node_mut(node)?.disp[dof] += incr;
    let mut base_u = vec![0.0f64; ndof];
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node(*tag)?;
        for d in 0..ndf {
            base_u[i * ndf + d] = n.disp[d];
        }
    }
    let mut x0 = vec![0.0f64; nfree];
    x0[c_col] = t0;

    let mut eval = |domain: &mut Domain, x: &[f64], tangent: bool| -> Result<Eval, FeaError> {
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node_mut(*tag)?;
            for (d, disp) in n.disp.iter_mut().enumerate().take(ndf) {
                let g = i * ndf + d;
                if let Some(r) = free_of[g] {
                    *disp = if r == c_col {
                        base_u[g]
                    } else {
                        base_u[g] + x[r]
                    };
                }
            }
        }
        let t = x[c_col];
        let (k_opt, f_int) = if tangent {
            let (k, f) = assemble_tangent_and_resisting(domain, pos)?;
            (Some(k), f)
        } else {
            (None, assemble_internal_force(domain, pos)?)
        };
        let (p, dp) = load_fn(t)?;
        if p.len() != ndof || dp.len() != ndof {
            return Err(FeaError::bad_args(
                "DisplacementControl: load vector length mismatch",
            ));
        }
        if p.iter().any(|v| !v.is_finite()) || dp.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite(
                "DisplacementControl: non-finite load / load rate".to_string(),
            ));
        }
        let mut r = vec![0.0f64; nfree];
        for g in 0..ndof {
            if let Some(rr) = free_of[g] {
                r[rr] = p[g] - f_int[g];
            }
        }
        if r.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite(
                "DisplacementControl: non-finite residual".to_string(),
            ));
        }
        let jac = match k_opt {
            Some(k) => {
                let mut trip = Vec::with_capacity(k.len() + nfree);
                for (i, j, v) in k {
                    if let (Some(a), Some(b)) = (free_of[i], free_of[j]) {
                        if b != c_col {
                            trip.push((a, b, v));
                        }
                    }
                }
                for g in 0..ndof {
                    if let Some(a) = free_of[g] {
                        if dp[g] != 0.0 {
                            trip.push((a, c_col, -dp[g]));
                        }
                    }
                }
                trip
            }
            None => Vec::new(),
        };
        Ok(Eval { r, jac })
    };
    let (tol, max_iter, spec, test_name) = algorithm_exec(algorithm);
    let conv_norm = |r: &[f64]| l2_norm(r);
    let conv = Conv::Resid {
        norm: &conv_norm,
        min_iter: 0,
    };
    let outcome = run_algorithm(
        domain, nfree, x0, solver, tol, max_iter, spec, test_name, conv, &mut eval,
    )?;
    // 收敛点：写回状态、最终反力、提交
    let _ = eval(domain, &outcome.x, false)?;
    let t_final = outcome.x[c_col];
    let f_int = assemble_internal_force(domain, pos)?;
    let (p_final, _) = load_fn(t_final)?;
    if p_final.len() != ndof {
        return Err(FeaError::bad_args(
            "DisplacementControl: load vector length mismatch",
        ));
    }
    write_reactions(domain, order, &f_int, &p_final)?;
    domain.commit_state()?;
    let stats = RunStats {
        steps: 1,
        iterations: vec![outcome.iterations],
        norms: vec![outcome.last_norm],
        time: t_final,
    };
    Ok((stats, t_final))
}

fn vec_dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

fn vec_norm(a: &[f64]) -> f64 {
    vec_dot(a, a).sqrt()
}

/// 弧长约束二次方程 `a δt² + b δt + c = 0` 的根选择（M7-01）。
///
/// 两实根 `δt1/δt2` 中取使新增量 `w = v + δu_q·δt` 与当前增量 `du` 内积更大者
/// （位移范数柱面弧长：保持沿当前加载方向前进；1-DOF 下唯一对应 `w = ±Δs` 中与 `du` 同向的根）；
/// 两方向几乎相同（重根 / `δu_q ⊥ du`）时取 `|δt|` 更小者。
fn arc_select_root(v: &[f64], du_q: &[f64], du: &[f64], dt1: f64, dt2: f64) -> f64 {
    let score = |dt: f64| -> f64 {
        (0..v.len())
            .map(|k| (v[k] + du_q[k] * dt) * du[k])
            .sum::<f64>()
    };
    let s1 = score(dt1);
    let s2 = score(dt2);
    let scale = s1.abs().max(s2.abs()).max(1e-300);
    if (s1 - s2).abs() <= 1e-13 * scale {
        if dt1.abs() <= dt2.abs() {
            dt1
        } else {
            dt2
        }
    } else if s1 > s2 {
        dt1
    } else {
        dt2
    }
}

/// 一步柱面弧长法（`ArcLength`；位移范数约束 `‖Δu‖₂ = Δs`，M7-01）。
///
/// 算法（Crisfield 1981 柱面弧长标准形式，自写）：
/// 1. 从 committed `(u0, t0)` 出发：`K_t = K(u0)`（ModifiedNewton 整步复用该切线）；
///    `R0 = P(t0) − f_int(u0)`、`q = K⁻¹ dP/dt`、`r = K⁻¹ R0`（自由 dof）。
/// 2. 预测：`‖q‖ > 0`（`dP/dt` 在自由 dof 上全零 → `badArgs`）。
///    - `r = 0`（`P(t0) = f_int(u0)`，含 `P(0)=0` 的常规路径）：`sign = +1`（首步）或
///      `sign(q·Δu_prev)`；`Δt_pred = sign·Δs/‖q‖`、`Δu_pred = q·Δt_pred`。
///    - `r ≠ 0`（`Path`/`Trig` 等非零初始荷载）：解 `a Δt² + b Δt + c = 0`
///      （`a = ‖q‖²`、`b = 2 r·q`、`c = ‖r‖² − Δs²`），两实根中取使 `Δu_pred = r + q·Δt`
///      与方向参考（上一步 `Δu_prev`，无则 `q`）内积更大的根；无实根 → `badArgs`。
///      两种情形均满足 `‖Δu_pred‖ = Δs`。
/// 3. 校正（每迭代）：在当前 trial 装配 `K`、`f_int`；`R = P(t) − f_int`；解 `K δu_r = R`、
///    `K δu_q = dP/dt`；令 `v = Δu + δu_r`，解约束二次方程
///    `a δt² + b δt + c = 0`（`a = ‖δu_q‖²`、`b = 2 v·δu_q`、`c = ‖v‖² − Δs²`），按
///    [`arc_select_root`] 选根；更新 `Δu ← v + δu_q δt`、`Δt ← Δt + δt`、`u = u0 + Δu`、`t = t0 + Δt`。
/// 4. 收敛判据 `‖R_free‖₂ < tol`（`NormUnbalance`，与 `DisplacementControl` 一致）；`RunStats.norms`
///    记最终 `‖R‖₂`。每步至少做 1 次校正迭代（线性弹性步预测即精确，迭代 1 次、校正量 ~0）。
/// 5. 无实根 / 不收敛 / 求解奇异 → 回滚到步前 committed 状态（节点 + 单元 + 查询缓存）并返回错误；
///    返回的 `t_new = t0 + Δt` 仅在成功时有效。
///
/// 返回 `(RunStats, t_new, Δu_free)`：`Δu_free` 是本步收敛的位移增量（自由 dof 缩减向量），
/// 供上一步方向延续（`prev_du`）。`prev_du` 长度不等于自由 dof 数时视为 `None`。
#[allow(clippy::too_many_arguments)]
pub fn run_arc_length_step<F>(
    domain: &mut Domain,
    load_fn: &F,
    t0: f64,
    step: f64,
    solver: SolverKind,
    algorithm: Algorithm,
    prev_du: Option<&[f64]>,
) -> Result<(RunStats, f64, Vec<f64>), FeaError>
where
    F: Fn(f64) -> Result<(Vec<f64>, Vec<f64>), FeaError>,
{
    match run_arc_length_step_inner(domain, load_fn, t0, step, solver, algorithm, prev_du) {
        Ok(v) => Ok(v),
        Err(e) => {
            // 不收敛 / 无实根 / 求解奇异 / 状态确定错误 → 统一回滚到上一收敛步
            domain.revert_to_last_commit()?;
            Err(e)
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn run_arc_length_step_inner<F>(
    domain: &mut Domain,
    load_fn: &F,
    t0: f64,
    step: f64,
    solver: SolverKind,
    algorithm: Algorithm,
    prev_du: Option<&[f64]>,
) -> Result<(RunStats, f64, Vec<f64>), FeaError>
where
    F: Fn(f64) -> Result<(Vec<f64>, Vec<f64>), FeaError>,
{
    let (tol, max_iter, modified) = validate_nonlinear_algorithm(algorithm, "ArcLength")?;
    if !step.is_finite() {
        return Err(FeaError::NonFinite(format!("ArcLength: step = {step}")));
    }
    if step <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "ArcLength: step (Δs) must be > 0, got {step}"
        )));
    }
    if !t0.is_finite() {
        return Err(FeaError::NonFinite(format!("ArcLength: t0 = {t0}")));
    }
    if !domain.diaphragms.is_empty() {
        return Err(FeaError::Unimplemented(
            "ArcLength with rigidDiaphragm is not supported (use LoadControl or DisplacementControl)"
                .to_string(),
        ));
    }
    let ndf = domain.ndf;
    let order: Vec<Tag> = domain.node_order();
    let ndof = order.len() * ndf;
    let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &t)| (t, i)).collect();
    let (free_of, nfree) = free_dof_map(domain, &order)?;
    if nfree == 0 {
        return Err(FeaError::bad_args("ArcLength: no free dofs to solve"));
    }

    if !matches!(
        algorithm,
        Algorithm::NewtonRaphson { .. } | Algorithm::ModifiedNewton { .. }
    ) {
        // M7-04：四种新算法（增广系统：变量 = 自由 dof 总位移增量 Δu 与荷载因子 t；
        // 约束残差 ½(‖Δu‖² − Δs²)，收敛沿用 ArcLength 的残差块 ‖P−f_int‖₂）。
        return run_arc_length_step_algorithm(
            domain, load_fn, t0, step, solver, algorithm, prev_du, &order, &pos, &free_of, nfree,
        );
    }

    // ---- committed 位移 u0（步开始 trial = committed） ----
    let mut u0 = vec![0.0f64; ndof];
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node(*tag)?;
        for d in 0..ndf {
            u0[i * ndf + d] = n.disp[d];
        }
    }
    let extract = |v: &[f64]| -> Vec<f64> {
        let mut out = vec![0.0f64; nfree];
        for g in 0..ndof {
            if let Some(r) = free_of[g] {
                out[r] = v[g];
            }
        }
        out
    };
    let reduce_k = |k_full: &[(usize, usize, f64)]| -> Vec<(usize, usize, f64)> {
        let mut trip = Vec::with_capacity(k_full.len());
        for &(i, j, v) in k_full {
            if let (Some(a), Some(b)) = (free_of[i], free_of[j]) {
                trip.push((a, b, v));
            }
        }
        trip
    };
    let write_disp = |domain: &mut Domain, du: &[f64]| -> Result<(), FeaError> {
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node_mut(*tag)?;
            for (d, disp) in n.disp.iter_mut().enumerate().take(ndf) {
                let g = i * ndf + d;
                *disp = match free_of[g] {
                    Some(r) => u0[g] + du[r],
                    None => u0[g],
                };
            }
        }
        Ok(())
    };

    // ---- 步首装配（u0 处切线 + 内力）与预测 ----
    let (k_full0, f_int0) = assemble_tangent_and_resisting(domain, &pos)?;
    let (p0, dp0) = load_fn(t0)?;
    if p0.len() != ndof || dp0.len() != ndof {
        return Err(FeaError::bad_args("ArcLength: load vector length mismatch"));
    }
    if p0.iter().any(|v| !v.is_finite()) || dp0.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite(
            "ArcLength: non-finite load / load rate".to_string(),
        ));
    }
    let k_trip0 = reduce_k(&k_full0);
    let dp_f0 = extract(&dp0);
    let q_vec = feajs_numerics::solve(solver, nfree, &k_trip0, &dp_f0)?;
    let q_norm = vec_norm(&q_vec);
    if !q_norm.is_finite() || q_norm <= 0.0 {
        return Err(FeaError::bad_args(
            "ArcLength: dP/dt is zero on all free dofs — use a non-frozen LinearSeries pattern",
        ));
    }
    // 步首不平衡 R0 = P(t0) − f_int(u0)（自由 dof）：支持 Path/Trig 等 P(t0) ≠ 0 的荷载
    let mut r0_f = vec![0.0f64; nfree];
    let mut r0_norm2 = 0.0f64;
    for g in 0..ndof {
        if let Some(r) = free_of[g] {
            let v = p0[g] - f_int0[g];
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "ArcLength: non-finite initial residual at dof {g}"
                )));
            }
            r0_f[r] = v;
            r0_norm2 += v * v;
        }
    }
    let r0_norm = r0_norm2.sqrt();
    let (dt, mut du) = if r0_norm == 0.0 {
        // 纯平衡起点（P(t0) = f_int(u0)，含 P(0)=0 且 u0=0 的常规 LinearSeries 路径）：
        // 保持既有公式逐位不变。
        let sign = match prev_du {
            Some(d) if d.len() == nfree && vec_dot(&q_vec, d) < 0.0 => -1.0,
            _ => 1.0,
        };
        let dt = sign * step / q_norm;
        let du = q_vec.iter().map(|v| v * dt).collect();
        (dt, du)
    } else {
        // 非零初始不平衡：r = K⁻¹R0；预测 Δu = r + q·Δt 满足 ‖Δu‖ = Δs
        // → a Δt² + b Δt + c = 0（a=‖q‖², b=2 r·q, c=‖r‖²−Δs²）。
        let r_vec = feajs_numerics::solve(solver, nfree, &k_trip0, &r0_f)?;
        if r_vec.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite(
                "ArcLength: non-finite K⁻¹R0 predictor".to_string(),
            ));
        }
        let a = vec_dot(&q_vec, &q_vec);
        let b = 2.0 * vec_dot(&r_vec, &q_vec);
        let c = vec_dot(&r_vec, &r_vec) - step * step;
        let mut disc = b * b - 4.0 * a * c;
        let scale = b * b + (4.0 * a * c).abs();
        if disc < 0.0 {
            if disc >= -1e-13 * scale.max(1e-300) {
                disc = 0.0;
            } else {
                return Err(FeaError::bad_args(format!(
                    "ArcLength: predictor constraint ‖r + q·Δt‖ = Δs has no real root (‖r‖ = {:.3e}, Δs = {step:.3e}); increase step or balance the model at t0",
                    vec_norm(&r_vec)
                )));
            }
        }
        let sqrt_d = disc.sqrt();
        let qv = -0.5 * (b + if b >= 0.0 { sqrt_d } else { -sqrt_d });
        let dt1 = qv / a;
        let dt2 = if qv != 0.0 { c / qv } else { dt1 };
        // 方向参考：上一成功步 Δu（有效时）；否则 q（推进加载方向，r=0 时等价首步 sign=+1）。
        let dir_ref: Vec<f64> = match prev_du {
            Some(d) if d.len() == nfree => d.to_vec(),
            _ => q_vec.clone(),
        };
        let dt = arc_select_root(&r_vec, &q_vec, &dir_ref, dt1, dt2);
        let du: Vec<f64> = (0..nfree).map(|k| r_vec[k] + q_vec[k] * dt).collect();
        let du_norm = vec_norm(&du);
        if !du_norm.is_finite() || (du_norm - step).abs() > 1e-8 * step.max(1e-300) {
            return Err(FeaError::bad_args(format!(
                "ArcLength: predictor failed to satisfy ‖Δu‖ = Δs (‖Δu‖ = {du_norm:.6e}, Δs = {step:.6e})"
            )));
        }
        (dt, du)
    };
    let mut t = t0 + dt;
    write_disp(domain, &du)?;

    // ModifiedNewton：整步复用步首切线
    let k_first: Option<Vec<(usize, usize, f64)>> = if modified { Some(k_full0) } else { None };

    let mut iterations = 0usize;
    let (f_int_final, p_final, last_norm) = loop {
        // ---- 当前 trial 的切线 + 内力 ----
        let (k_full, f_int) = match &k_first {
            Some(k) => (k.clone(), assemble_internal_force(domain, &pos)?),
            None => assemble_tangent_and_resisting(domain, &pos)?,
        };
        let (p, dp) = load_fn(t)?;
        if p.len() != ndof || dp.len() != ndof {
            return Err(FeaError::bad_args("ArcLength: load vector length mismatch"));
        }
        if p.iter().any(|v| !v.is_finite()) || dp.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite(
                "ArcLength: non-finite load / load rate".to_string(),
            ));
        }
        // ---- 残差 R_f = (P − f_int)_free ----
        let mut r_f = vec![0.0f64; nfree];
        let mut res2 = 0.0f64;
        for g in 0..ndof {
            if let Some(r) = free_of[g] {
                let v = p[g] - f_int[g];
                r_f[r] = v;
                res2 += v * v;
            }
        }
        let last_norm = res2.sqrt();
        // 每步至少做 1 次校正（线性弹性步预测即满足约束与平衡，校正量 ~0）
        if iterations > 0 && last_norm < tol {
            break (f_int, p, last_norm);
        }
        if iterations >= max_iter {
            return Err(FeaError::Convergence {
                iter: iterations,
                norm: last_norm,
                test: "NormUnbalance",
            });
        }
        // ---- 校正：K δu_r = R、K δu_q = dP/dt ----
        let k_trip = reduce_k(&k_full);
        let du_r = feajs_numerics::solve(solver, nfree, &k_trip, &r_f)?;
        let du_q = feajs_numerics::solve(solver, nfree, &k_trip, &extract(&dp))?;
        // v = Δu + δu_r
        let v: Vec<f64> = (0..nfree).map(|k| du[k] + du_r[k]).collect();
        let a: f64 = vec_dot(&du_q, &du_q);
        let b: f64 = 2.0 * vec_dot(&v, &du_q);
        let c: f64 = vec_dot(&v, &v) - step * step;
        let (dt1, dt2) = if a > 0.0 {
            let mut disc = b * b - 4.0 * a * c;
            let scale = b * b + (4.0 * a * c).abs();
            if disc < 0.0 {
                if disc >= -1e-13 * scale.max(1e-300) {
                    disc = 0.0;
                } else {
                    // 无实根 → 约束不可达（步失败）
                    return Err(FeaError::Convergence {
                        iter: iterations,
                        norm: last_norm,
                        test: "ArcLength",
                    });
                }
            }
            let sqrt_d = disc.sqrt();
            // 数值稳定求根：q = −½(b + sign(b)·√disc)，根 = q/a 与 c/q
            let qv = -0.5 * (b + if b >= 0.0 { sqrt_d } else { -sqrt_d });
            let r1 = qv / a;
            let r2 = if qv != 0.0 { c / qv } else { r1 };
            (r1, r2)
        } else if b.abs() > 1e-300 {
            let r = -c / b;
            (r, r)
        } else if c.abs() <= 1e-14 * step * step {
            (0.0, 0.0)
        } else {
            return Err(FeaError::Convergence {
                iter: iterations,
                norm: last_norm,
                test: "ArcLength",
            });
        };
        let dt_corr = arc_select_root(&v, &du_q, &du, dt1, dt2);
        // Δu ← v + δu_q·δt；Δt ← Δt + δt；trial u = u0 + Δu；t = t0 + Δt
        for k in 0..nfree {
            du[k] = v[k] + du_q[k] * dt_corr;
        }
        t += dt_corr;
        write_disp(domain, &du)?;
        iterations += 1;
    };

    // ---- 反力 R = f_int − P（最终 t）；提交 ----
    write_reactions(domain, &order, &f_int_final, &p_final)?;
    domain.commit_state()?;

    Ok((
        RunStats {
            steps: 1,
            iterations: vec![iterations],
            norms: vec![last_norm],
            time: t,
        },
        t,
        du,
    ))
}

/// 一步柱面弧长 + M7-04 新算法（增广系统形式）。
///
/// 变量 `x = (Δu_free, t) ∈ R^{nfree+1}`（`Δu` 为相对步首 committed 位移的总增量）；
/// 预测与既有 `ArcLength` 相同（`R0 = P(t0) − f_int(u0)`、`q = K⁻¹ dP/dt`、`r = K⁻¹ R0`，
/// `r = 0` 用 `Δu = q·sign·Δs/‖q‖`，否则解 `‖r + q Δt‖ = Δs`）。
/// 校正求解增广残差系统 `F(x) = [f_int(u0+Δu) − P(t); ½(‖Δu‖² − Δs²)] = 0`（无隔板）；
/// 牛顿右端 `r_aug = [P − f_int; −½(‖Δu‖²−Δs²)]`，雅可比
/// `J = [[K_ff, −dP/dt], [Δuᵀ, 0]]`。收敛判据沿用 `ArcLength`：校正至少 1 次后
/// `‖P − f_int‖₂ < tol`（`norms` 记该残差块；约束残差随牛顿步同步收敛）。失败 `test = 算法名`。
#[allow(clippy::too_many_arguments)]
fn run_arc_length_step_algorithm<F>(
    domain: &mut Domain,
    load_fn: &F,
    t0: f64,
    step: f64,
    solver: SolverKind,
    algorithm: Algorithm,
    prev_du: Option<&[f64]>,
    order: &[Tag],
    pos: &FxHashMap<Tag, usize>,
    free_of: &[Option<usize>],
    nfree: usize,
) -> Result<(RunStats, f64, Vec<f64>), FeaError>
where
    F: Fn(f64) -> Result<(Vec<f64>, Vec<f64>), FeaError>,
{
    let ndf = domain.ndf;
    let ndof = order.len() * ndf;
    // committed 位移 u0
    let mut u0 = vec![0.0f64; ndof];
    for (i, tag) in order.iter().enumerate() {
        let n = domain.node(*tag)?;
        for d in 0..ndf {
            u0[i * ndf + d] = n.disp[d];
        }
    }
    let extract = |v: &[f64]| -> Vec<f64> {
        let mut out = vec![0.0f64; nfree];
        for g in 0..ndof {
            if let Some(r) = free_of[g] {
                out[r] = v[g];
            }
        }
        out
    };
    let reduce_k = |k_full: &[(usize, usize, f64)]| -> Vec<(usize, usize, f64)> {
        let mut trip = Vec::with_capacity(k_full.len());
        for &(i, j, v) in k_full {
            if let (Some(a), Some(b)) = (free_of[i], free_of[j]) {
                trip.push((a, b, v));
            }
        }
        trip
    };

    // ---- 步首装配（u0 处切线 + 内力）与预测（与既有 ArcLength 同公式） ----
    let (k_full0, f_int0) = assemble_tangent_and_resisting(domain, pos)?;
    let (p0, dp0) = load_fn(t0)?;
    if p0.len() != ndof || dp0.len() != ndof {
        return Err(FeaError::bad_args("ArcLength: load vector length mismatch"));
    }
    if p0.iter().any(|v| !v.is_finite()) || dp0.iter().any(|v| !v.is_finite()) {
        return Err(FeaError::NonFinite(
            "ArcLength: non-finite load / load rate".to_string(),
        ));
    }
    let k_trip0 = reduce_k(&k_full0);
    let dp_f0 = extract(&dp0);
    let q_vec = feajs_numerics::solve(solver, nfree, &k_trip0, &dp_f0)?;
    let q_norm = vec_norm(&q_vec);
    if !q_norm.is_finite() || q_norm <= 0.0 {
        return Err(FeaError::bad_args(
            "ArcLength: dP/dt is zero on all free dofs — use a non-frozen LinearSeries pattern",
        ));
    }
    let mut r0_f = vec![0.0f64; nfree];
    let mut r0_norm2 = 0.0f64;
    for g in 0..ndof {
        if let Some(r) = free_of[g] {
            let v = p0[g] - f_int0[g];
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "ArcLength: non-finite initial residual at dof {g}"
                )));
            }
            r0_f[r] = v;
            r0_norm2 += v * v;
        }
    }
    let r0_norm = r0_norm2.sqrt();
    let (dt, du) = if r0_norm == 0.0 {
        let sign = match prev_du {
            Some(d) if d.len() == nfree && vec_dot(&q_vec, d) < 0.0 => -1.0,
            _ => 1.0,
        };
        let dt = sign * step / q_norm;
        let du = q_vec.iter().map(|v| v * dt).collect();
        (dt, du)
    } else {
        let r_vec = feajs_numerics::solve(solver, nfree, &k_trip0, &r0_f)?;
        if r_vec.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite(
                "ArcLength: non-finite K⁻¹R0 predictor".to_string(),
            ));
        }
        let a = vec_dot(&q_vec, &q_vec);
        let b = 2.0 * vec_dot(&r_vec, &q_vec);
        let c = vec_dot(&r_vec, &r_vec) - step * step;
        let mut disc = b * b - 4.0 * a * c;
        let scale = b * b + (4.0 * a * c).abs();
        if disc < 0.0 {
            if disc >= -1e-13 * scale.max(1e-300) {
                disc = 0.0;
            } else {
                return Err(FeaError::bad_args(format!(
                    "ArcLength: predictor constraint ‖r + q·Δt‖ = Δs has no real root (‖r‖ = {:.3e}, Δs = {step:.3e}); increase step or balance the model at t0",
                    vec_norm(&r_vec)
                )));
            }
        }
        let sqrt_d = disc.sqrt();
        let qv = -0.5 * (b + if b >= 0.0 { sqrt_d } else { -sqrt_d });
        let dt1 = qv / a;
        let dt2 = if qv != 0.0 { c / qv } else { dt1 };
        let dir_ref: Vec<f64> = match prev_du {
            Some(d) if d.len() == nfree => d.to_vec(),
            _ => q_vec.clone(),
        };
        let dt = arc_select_root(&r_vec, &q_vec, &dir_ref, dt1, dt2);
        let du: Vec<f64> = (0..nfree).map(|k| r_vec[k] + q_vec[k] * dt).collect();
        let du_norm = vec_norm(&du);
        if !du_norm.is_finite() || (du_norm - step).abs() > 1e-8 * step.max(1e-300) {
            return Err(FeaError::bad_args(format!(
                "ArcLength: predictor failed to satisfy ‖Δu‖ = Δs (‖Δu‖ = {du_norm:.6e}, Δs = {step:.6e})"
            )));
        }
        (dt, du)
    };
    let t_pred = t0 + dt;
    let mut x0 = du;
    x0.push(t_pred);

    let mut eval = |domain: &mut Domain, x: &[f64], tangent: bool| -> Result<Eval, FeaError> {
        // 写回 trial 位移：u = u0 + Δu（固定 dof 保持 u0）
        for (i, tag) in order.iter().enumerate() {
            let n = domain.node_mut(*tag)?;
            for (d, disp) in n.disp.iter_mut().enumerate().take(ndf) {
                let g = i * ndf + d;
                *disp = match free_of[g] {
                    Some(r) => u0[g] + x[r],
                    None => u0[g],
                };
            }
        }
        let t = x[nfree];
        let (k_opt, f_int) = if tangent {
            let (k, f) = assemble_tangent_and_resisting(domain, pos)?;
            (Some(k), f)
        } else {
            (None, assemble_internal_force(domain, pos)?)
        };
        let (p, dp) = load_fn(t)?;
        if p.len() != ndof || dp.len() != ndof {
            return Err(FeaError::bad_args("ArcLength: load vector length mismatch"));
        }
        if p.iter().any(|v| !v.is_finite()) || dp.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite(
                "ArcLength: non-finite load / load rate".to_string(),
            ));
        }
        let mut r = vec![0.0f64; nfree + 1];
        for g in 0..ndof {
            if let Some(rr) = free_of[g] {
                r[rr] = p[g] - f_int[g];
            }
        }
        let du_norm2: f64 = x[..nfree].iter().map(|v| v * v).sum();
        let c = 0.5 * (du_norm2 - step * step);
        if !c.is_finite() {
            return Err(FeaError::NonFinite(
                "ArcLength: non-finite constraint residual".to_string(),
            ));
        }
        r[nfree] = -c;
        let jac = match k_opt {
            Some(k) => {
                let mut trip = reduce_k(&k);
                for g in 0..ndof {
                    if let Some(rr) = free_of[g] {
                        if dp[g] != 0.0 {
                            trip.push((rr, nfree, -dp[g]));
                        }
                    }
                }
                for (rr, &val) in x.iter().enumerate().take(nfree) {
                    if val != 0.0 {
                        trip.push((nfree, rr, val));
                    }
                }
                trip
            }
            None => Vec::new(),
        };
        Ok(Eval { r, jac })
    };
    let (tol, max_iter, spec, test_name) = algorithm_exec(algorithm);
    let conv_norm = |r: &[f64]| l2_norm(&r[..nfree]);
    let conv = Conv::Resid {
        norm: &conv_norm,
        min_iter: 1,
    };
    let outcome = run_algorithm(
        domain,
        nfree + 1,
        x0,
        solver,
        tol,
        max_iter,
        spec,
        test_name,
        conv,
        &mut eval,
    )?;
    // 收敛点：写回状态、最终反力、提交
    let _ = eval(domain, &outcome.x, false)?;
    let t_final = outcome.x[nfree];
    let du_final = outcome.x[..nfree].to_vec();
    let f_int = assemble_internal_force(domain, pos)?;
    let (p_final, _) = load_fn(t_final)?;
    if p_final.len() != ndof {
        return Err(FeaError::bad_args("ArcLength: load vector length mismatch"));
    }
    write_reactions(domain, order, &f_int, &p_final)?;
    domain.commit_state()?;
    Ok((
        RunStats {
            steps: 1,
            iterations: vec![outcome.iterations],
            norms: vec![outcome.last_norm],
            time: t_final,
        },
        t_final,
        du_final,
    ))
}

/// 一步自适应荷载控制（`MinUnbalDispNorm`；M7-01）：以给定荷载增量求解
/// `P(t0 + Δλ)` 下的平衡（复用现有 LoadControl 式 Newton，含刚性隔板支持）。
///
/// `Algorithm::Linear` 明确拒绝（`badArgs`）：线性路径不做平衡迭代，在非线性模型上会静默输出
/// 不平衡状态；`MinUnbalDispNorm` 的收敛判据依赖迭代次数，必须用非线性算法
/// （`NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）。
/// 收敛后返回该步 `RunStats`（`iterations = [k]` 为该步迭代次数）；不收敛 / 奇异 → 由
/// `run_newton_step` 回滚到步前 committed 状态并返回错误。
/// 自适应步长公式由调用方（`Session`）按上一成功步 `k` 更新下一步 `Δλ`：
/// `Δλ_next = sign(Δλ) · clamp(|Δλ| · jd / max(k, 1), min_lambda, max_lambda)`。
pub fn run_min_unbal_step(
    domain: &mut Domain,
    load_vector: &[f64],
    solver: SolverKind,
    algorithm: Algorithm,
) -> Result<RunStats, FeaError> {
    match algorithm {
        Algorithm::Linear => Err(FeaError::bad_args(
            "MinUnbalDispNorm requires a nonlinear algorithm (NewtonRaphson / ModifiedNewton / NewtonLineSearch / Broyden / BFGS / KrylovNewton); Linear does not check equilibrium",
        )),
        alg => run_newton_step(domain, load_vector, solver, alg),
    }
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

    #[test]
    fn min_unbal_step_rejects_linear_algorithm() {
        let mut d = Domain::new(1, 1).unwrap();
        d.add_node(1, vec![0.0]).unwrap();
        d.add_node(2, vec![1.0]).unwrap();
        d.node_mut(1).unwrap().fix_dof(0);
        let mat = Elastic::new(100.0).unwrap();
        let t = Truss::new(1, 1, 2, 1.0, 1, 1, Box::new(mat)).unwrap();
        d.add_element(Box::new(t)).unwrap();
        let p = vec![0.0, 1.0];
        let e = run_min_unbal_step(&mut d, &p, SolverKind::BandGeneral, Algorithm::Linear)
            .expect_err("Linear must be rejected by run_min_unbal_step");
        assert_eq!(e.code(), "badArgs", "unexpected: {e}");
        assert!(e.to_string().contains("MinUnbalDispNorm"), "{e}");
        // 弹性模型下 Newton 正常：k=2、u=0.01
        let st = run_min_unbal_step(
            &mut d,
            &p,
            SolverKind::BandGeneral,
            crate::Algorithm::NewtonRaphson {
                tol: 1e-10,
                max_iter: 30,
            },
        )
        .unwrap();
        assert_eq!(st.iterations, vec![2]);
        assert!((d.node(2).unwrap().disp[0] - 0.01).abs() < 1e-12);
    }
}
