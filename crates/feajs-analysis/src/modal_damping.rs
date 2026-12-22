// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-08 · 模态阻尼（按振型指定阻尼比，clean-room：Chopra / Clough & Penzien 经典模态阻尼）：
//!
//! ```text
//! C = M Φ diag(2 ζ_i ω_i) Φᵀ M
//! ```
//!
//! `Φ` = 调用 [`solve_modal_damping`] 时刻的**自由 dof** M-归一振型（`φ_iᵀ M φ_i = 1`，取自当前
//! 切线 `K` 与质量 `M`；与 `eigen` 完全同源：`solve_eigen` + `assemble_mass_matrix` + 克隆域，
//! **只读**，不 commit、不改 `time`/位移/`toJSON()`）；`ω_i` = 对应圆频率（rad/s）；`ζ_i` = 用户
//! 给定阻尼比（`0 <= ζ_i < 1`，mode 0-based）。
//!
//! 性质（`Φᵀ M Φ = I` 时）：
//! - `Φᵀ C Φ = diag(2 ζ_i ω_i)`：第 i 阶模态阻尼比为 `ζ_i`，且 `C` 不耦合模态（经典模态阻尼）；
//! - `C` 对称半正定（`C = Σ_i (2 ζ_i ω_i) (M φ_i)(M φ_i)ᵀ`，外积和，秩 ≤ 指定模态数 r）。
//!
//! 实现：`C_modal` 在自由 dof 子空间上稠密（`n_free × n_free`），以**全 dof 索引**三元组
//! `(row, col, value)` 存储（固定 dof 行/列为 0，故只存自由 dof 条目）。时程模块直接把它当
//! 「稀疏三元组」并入 `K_eff`（`push_scaled` 缩减到自由 dof）与 `C·v`（`matvec_into`）。
//! 存储 / 每次乘向量 / 每次切线装配均为 `O(n_free²)`（`r` 为指定模态数时构建 `O(r·n_free²)`）→
//! 面向小-中模型（`n_free ≤ 300` 与 `eigen` 同一量级建议）。
//!
//! 限制（详见 `docs/specs/M7-08-modal-damping.md`）：
//! - 模态基与频率绑定**调用时刻**的切线 `K` / 质量 `M`：材料屈服 / 模型改动后**不自动更新**
//!   （需重新 `set_modal_damping`）；
//! - 不支持 `rigidDiaphragm`（`unimplemented`）；`K` 非 SPD / `M` 全零 / 正特征值不足 → `badArgs`；
//! - 与 Rayleigh 阻尼互斥（后设置者生效，见 `Session::set_modal_damping` / `set_rayleigh_full`）；
//! - `ExplicitDifference` 不支持模态阻尼（`badArgs`）；启用期间快照 `toJSON()` / `saveBinary()` 拒绝
//!   （`unimplemented`，消息含 `modal damping`）。

use feajs_core::{Domain, FeaError};

use crate::eigen::{assemble_dense, solve_eigen};
use crate::static_analysis::{assemble_mass_matrix, free_dof_map};

/// 模态阻尼算子（M7-08）：`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`（自由 dof 子空间）。
///
/// 由 [`solve_modal_damping`] 构造；存于 `Session::modal_damping`（`Option<ModalDamping>`）。
#[derive(Clone, Debug)]
pub struct ModalDamping {
    /// 自由 dof 数（`C_modal` 的维数；与 `EigenResult::num_free` 同源）。
    pub num_free: usize,
    /// 被指定阻尼的模态序号（0-based，按用户给出的 `ratios` 顺序）。
    pub mode_indices: Vec<usize>,
    /// 对应圆频率 `ω_i = √λ_i`（rad/s，与 `mode_indices` 一一对应）。
    pub omegas: Vec<f64>,
    /// 对应阻尼比 `ζ_i`（`0 <= ζ_i < 1`，与 `mode_indices` 一一对应）。
    pub zetas: Vec<f64>,
    /// 对应自由 dof 振型（每个长度 = `num_free`；M-归一 `φ_iᵀ M φ_i = 1`，最大幅值分量取正）。
    pub mode_shapes: Vec<Vec<f64>>,
    /// `C_modal = Σ_i (2 ζ_i ω_i) · (M φ_i)(M φ_i)ᵀ` 的三元组（**全 dof 索引**；固定 dof 行/列为 0，
    /// 只含自由 dof 条目与精确非零值；对称；重复位置不存在 → 直接累加即可）。
    pub c_trip: Vec<(usize, usize, f64)>,
}

impl ModalDamping {
    /// `y = C_modal · x`（全 dof 向量；固定 dof 分量为 0）。`O(nnz) = O(n_free²)`。
    pub fn matvec(&self, ndof: usize, x: &[f64]) -> Vec<f64> {
        let mut y = vec![0.0f64; ndof];
        for &(i, j, v) in &self.c_trip {
            y[i] += v * x[j];
        }
        y
    }
}

/// 由当前切线 `K` 与质量 `M`（与 `eigen` 同源，只读克隆域）计算模态阻尼算子（M7-08）。
///
/// `ratios`：`(mode_index, zeta)` 对（mode 0-based），须满足：
/// - 非空（否则 `badArgs`）；
/// - `0 <= zeta < 1` 且有限（范围 → `badArgs`，非有限 → `nonFinite`）；
/// - 同一 mode 不得重复（`badArgs`）；
/// - `mode < n_free`（否则 `badArgs`）；`K` 非正定 / `M` 全零 / 可用正特征值不足 / 无自由 dof
///   → `eigen` 同源错误 `badArgs`；`rigidDiaphragm` → `unimplemented`。
///
/// 只读：`K`/`M` 在 `Domain::clone()` 上装配（同 `solve_eigen`），原 `Domain` 与 `toJSON()` 逐位不变。
pub fn solve_modal_damping(
    domain: &Domain,
    ratios: &[(usize, f64)],
) -> Result<ModalDamping, FeaError> {
    if ratios.is_empty() {
        return Err(FeaError::bad_args(
            "modalDamping: ratios must be non-empty (give at least one [modeIndex, zeta] pair)",
        ));
    }
    let mut seen: Vec<usize> = Vec::with_capacity(ratios.len());
    let mut max_mode = 0usize;
    for &(mode, zeta) in ratios {
        if !zeta.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "modalDamping: zeta for mode {mode} = {zeta}"
            )));
        }
        if !(0.0..1.0).contains(&zeta) {
            return Err(FeaError::bad_args(format!(
                "modalDamping: zeta for mode {mode} must be in [0, 1), got {zeta}"
            )));
        }
        if seen.contains(&mode) {
            return Err(FeaError::bad_args(format!(
                "modalDamping: duplicate mode index {mode} (each mode may be given at most once)"
            )));
        }
        seen.push(mode);
        max_mode = max_mode.max(mode);
    }
    if domain.has_constraints() {
        return Err(FeaError::Unimplemented(
            "modalDamping with rigidDiaphragm/equalDOF/rigidLink/penalty constraints is not supported (eigen/modal basis needs K and M on the free dof subspace)"
                .to_string(),
        ));
    }
    let ndf = domain.ndf;
    let order = domain.node_order();
    let (free_of, nfree) = free_dof_map(domain, &order)?;
    if nfree == 0 {
        return Err(FeaError::bad_args(
            "modalDamping: no free dofs (all dofs are fixed)",
        ));
    }
    // M7-08 审查修订：先判越界再 +1，避免 `usize::MAX` 整数溢出 panic（越界统一 `badArgs`）。
    if max_mode >= nfree {
        return Err(FeaError::bad_args(format!(
            "modalDamping: mode index {max_mode} out of range (free dofs = {nfree}; valid mode indices 0..{})",
            nfree - 1
        )));
    }
    let n_modes = max_mode + 1;
    let ndof = order.len() * ndf;

    // ---- 与 eigen 同源：克隆域上装配当前切线 K 与质量 M（只读），前 n_modes 阶 M-归一振型 ----
    let mut work = domain.clone();
    let eig = solve_eigen(&mut work, n_modes)?;
    let m_trip = assemble_mass_matrix(&mut work)?;
    let m = assemble_dense(&m_trip, &free_of, nfree, "modalDamping M")?;
    // 自由 dof 全局索引（按自由 dof 缩减序号升序：free_of 按全局 dof 升序编号）
    let gfree: Vec<usize> = free_of
        .iter()
        .take(ndof)
        .enumerate()
        .filter_map(|(g, f)| f.map(|_| g))
        .collect();
    if gfree.len() != nfree {
        return Err(FeaError::Other(
            "internal: modalDamping free dof map mismatch".to_string(),
        ));
    }

    let r = ratios.len();
    let mut mode_indices = Vec::with_capacity(r);
    let mut omegas = Vec::with_capacity(r);
    let mut zetas = Vec::with_capacity(r);
    let mut mode_shapes: Vec<Vec<f64>> = Vec::with_capacity(r);
    // C_modal = Σ_i c_i w_i w_iᵀ，w_i = M φ_i（自由 dof），c_i = 2 ζ_i ω_i
    let mut c_dense = vec![vec![0.0f64; nfree]; nfree];
    for &(mode, zeta) in ratios {
        let omega = eig.frequencies[mode];
        let full = &eig.eigenvectors[mode];
        let phi: Vec<f64> = gfree.iter().map(|&g| full[g]).collect();
        // w = M φ（稠密 matvec；O(nfree²)）
        let mut w = vec![0.0f64; nfree];
        for a in 0..nfree {
            let mut s = 0.0f64;
            for b in 0..nfree {
                s += m[a][b] * phi[b];
            }
            w[a] = s;
        }
        let ck = 2.0 * zeta * omega;
        if !ck.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "modalDamping: modal coefficient 2*zeta*omega for mode {mode} = {ck}"
            )));
        }
        // 上三角计算一次镜像写回 → C_modal 逐位对称
        for a in 0..nfree {
            for b in a..nfree {
                let v = ck * w[a] * w[b];
                if !v.is_finite() {
                    return Err(FeaError::NonFinite(format!(
                        "modalDamping: C_modal entry ({a}, {b}) for mode {mode} is non-finite"
                    )));
                }
                c_dense[a][b] += v;
                if a != b {
                    c_dense[b][a] += v;
                }
            }
        }
        mode_indices.push(mode);
        omegas.push(omega);
        zetas.push(zeta);
        mode_shapes.push(phi);
    }

    // 自由 dof 稠密块 → 全 dof 索引三元组（只存精确非零项；固定 dof 行/列缺省 = 0）
    let mut c_trip: Vec<(usize, usize, f64)> = Vec::new();
    for a in 0..nfree {
        for b in 0..nfree {
            let v = c_dense[a][b];
            if v != 0.0 {
                if !v.is_finite() {
                    return Err(FeaError::NonFinite(format!(
                        "modalDamping: non-finite C_modal entry ({a}, {b})"
                    )));
                }
                c_trip.push((gfree[a], gfree[b], v));
            }
        }
    }

    Ok(ModalDamping {
        num_free: nfree,
        mode_indices,
        omegas,
        zetas,
        mode_shapes,
        c_trip,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 2-DOF chain: k=100, m=1 → λ = 100·(3 ∓ √5)/2；ω1 = 6.18034, ω2 = 16.18034。
    fn chain2() -> Domain {
        let mut d = Domain::new(2, 2).unwrap();
        for tag in 1..=3i32 {
            d.add_node(tag, vec![(tag - 1) as f64, 0.0]).unwrap();
        }
        d.node_mut(1).unwrap().fix_dof(0);
        d.node_mut(1).unwrap().fix_dof(1);
        for tag in 2..=3i32 {
            d.node_mut(tag).unwrap().fix_dof(1);
            d.node_mut(tag).unwrap().mass[0] = 1.0;
        }
        for tag in 1..=2i32 {
            let el = feajs_elements::Truss::new(
                tag,
                tag,
                tag + 1,
                1.0,
                2,
                2,
                Box::new(feajs_materials::Elastic::new(100.0).unwrap()),
            )
            .unwrap();
            d.add_element(Box::new(el)).unwrap();
        }
        d
    }

    #[test]
    fn modal_damping_operator_properties_2dof_chain() {
        let d = chain2();
        let md = solve_modal_damping(&d, &[(0, 0.05), (1, 0.02)]).unwrap();
        assert_eq!(md.num_free, 2);
        assert_eq!(md.mode_indices, vec![0, 1]);
        // λ = 100·(3 ∓ √5)/2 = 150 ∓ 50√5
        let w1 = (150.0 - 50.0 * 5.0f64.sqrt()).sqrt();
        let w2 = (150.0 + 50.0 * 5.0f64.sqrt()).sqrt();
        assert!((md.omegas[0] - w1).abs() < 1e-10, "ω1 = {}", md.omegas[0]);
        assert!((md.omegas[1] - w2).abs() < 1e-10, "ω2 = {}", md.omegas[1]);
        assert_eq!(md.zetas, vec![0.05, 0.02]);
        // C_modal 对称、自由 dof 2×2（全 dof 长度 6）
        let mut c = vec![vec![0.0f64; 6]; 6];
        for &(i, j, v) in &md.c_trip {
            c[i][j] += v;
        }
        for g in 0..6 {
            for h in 0..6 {
                assert_eq!(c[g][h], c[h][g], "C_modal[{g},{h}] not symmetric");
            }
        }
        for g in [0, 1, 3, 5] {
            for h in 0..6 {
                assert_eq!(c[g][h], 0.0, "fixed dof row/col {g},{h} must be 0");
                assert_eq!(c[h][g], 0.0, "fixed dof row/col {h},{g} must be 0");
            }
        }
        // 模态解耦：φ_iᵀ C φ_j = 2 ζ_i ω_i δ_ij（φ 为自由 dof 振型）
        for i in 0..2 {
            for j in 0..2 {
                let mut s = 0.0f64;
                for a in 0..2 {
                    for b in 0..2 {
                        s += md.mode_shapes[i][a] * c[2 + 2 * a][2 + 2 * b] * md.mode_shapes[j][b];
                    }
                }
                let want = if i == j {
                    2.0 * md.zetas[i] * md.omegas[i]
                } else {
                    0.0
                };
                assert!((s - want).abs() < 1e-9, "ΦᵀCΦ[{i},{j}] = {s} (want {want})");
            }
        }
        // matvec 与稠密乘一致
        let x = vec![0.3, 0.0, -0.2, 0.0, 0.5, 0.0];
        let y = md.matvec(6, &x);
        for g in 0..6 {
            let want: f64 = (0..6).map(|h| c[g][h] * x[h]).sum();
            assert!((y[g] - want).abs() < 1e-15, "matvec[{g}]");
        }
    }

    #[test]
    fn modal_damping_validation_errors() {
        let d = chain2();
        assert_eq!(solve_modal_damping(&d, &[]).unwrap_err().code(), "badArgs");
        assert_eq!(
            solve_modal_damping(&d, &[(0, 0.05), (0, 0.02)])
                .unwrap_err()
                .code(),
            "badArgs"
        );
        assert_eq!(
            solve_modal_damping(&d, &[(0, -0.01)]).unwrap_err().code(),
            "badArgs"
        );
        assert_eq!(
            solve_modal_damping(&d, &[(0, 1.0)]).unwrap_err().code(),
            "badArgs"
        );
        assert_eq!(
            solve_modal_damping(&d, &[(0, 1.5)]).unwrap_err().code(),
            "badArgs"
        );
        assert_eq!(
            solve_modal_damping(&d, &[(0, f64::NAN)])
                .unwrap_err()
                .code(),
            "nonFinite"
        );
        assert_eq!(
            solve_modal_damping(&d, &[(0, f64::INFINITY)])
                .unwrap_err()
                .code(),
            "nonFinite"
        );
        // mode 越界（n_free = 2）
        let e = solve_modal_damping(&d, &[(2, 0.05)]).unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("out of range"), "{e}");
        // ζ = 0 允许（无阻尼算子 → 空三元组）
        let md = solve_modal_damping(&d, &[(0, 0.0)]).unwrap();
        assert!(md.c_trip.is_empty(), "ζ=0 must give a zero operator");
    }
}
