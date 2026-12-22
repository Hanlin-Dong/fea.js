// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-15 · Penalty 罚函数约束法（`equalDOF` / `rigidLink` 可选 `method: "penalty"` + `alpha`）测试。
//!
//! 语义（`docs/specs/M7-15-penalty-constraints.md`）：
//! - 每约束行 `g(u) = bᵀu`（从 dof 系数 +1；主节点项按 M7-09 变换公式取负）；
//! - 罚能 `½·α·g²` → 罚力 `f_pen = α·g·b`、罚切线 `K_pen = α·b bᵀ`；
//! - 缺省 `alpha = 1e8`；约束误差 `|g| = O(1/α)`；同一模型不可与变换法 / 隔板混用；
//! - 静力全部路径支持（LoadControl 全算法 / DisplacementControl / ArcLength / MinUnbalDispNorm）；
//!   时程 5 积分器 / eigen / modalDamping / responseSpectrum → `unimplemented`；
//! - M6.5 快照：transform 条目字节不变；penalty 条目追加 `method:"penalty","alpha"`；严格校验。

#![allow(clippy::needless_range_loop)]

use feajs_api::{
    Algorithm, ConstraintMethod, ExplicitDifference, GeneralizedAlpha, GeneralizedAlphaOptions,
    Hht, Integrator, Newmark, NodeResponse, RecorderSpec, ResponseSpectrumOptions, RigidLinkKind,
    Session, TransientIntegrator, Trbdf2,
};
use feajs_core::{EqualDof, FeaError, RigidLink, StateValue};
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;
use serde_json::Value;

const BG: SolverKind = SolverKind::BandGeneral;

fn assert_close(got: f64, want: f64, tol: f64, what: &str) {
    let d = (got - want).abs();
    let scale = want.abs().max(1.0);
    assert!(
        d <= tol * scale,
        "{what}: got {got:.12e}, want {want:.12e}, |Δ| = {d:.3e} > {:.1e}",
        tol * scale
    );
}

fn rel_close(got: f64, want: f64, tol: f64, what: &str) {
    let scale = want.abs().max(1e-12);
    let rel = (got - want).abs() / scale;
    assert!(
        rel <= tol,
        "{what}: got {got:.12e}, want {want:.12e}, rel = {rel:.3e} > {tol:.1e}"
    );
}

/// 逐分量反力/位移对照（参考量最大 1 的绝对/相对混合容差；零分量按绝对值 tol 比较）。
fn assert_closer_rel(got: &f64, want: &f64, tol: f64, what: &str) {
    let d = (*got - *want).abs();
    let scale = want.abs().max(1.0);
    assert!(
        d <= tol * scale,
        "{what}: got {got:.12e}, want {want:.12e}, |Δ| = {d:.3e} > {:.1e}",
        tol * scale
    );
}

/// 2D 整体力平衡：`ΣR_F = −ΣP_F`；`moment = true` 时另校验对原点力矩
/// （仅对自平衡约束力系成立：`rigidLink("beam")`；非中心约束如 `equalDOF` / `bar` 的罚力对
/// 在分离点上会形成内部力偶，支座反力力矩不单独平衡外载力矩）。
fn check_balance_2d(
    m: &Session,
    coords: &[(i32, [f64; 2])],
    loads: &[(i32, [f64; 3])],
    moment: bool,
) {
    let r = m.reactions();
    let order = m.domain.node_order();
    let mut sf = [0.0f64; 2];
    let mut sm = 0.0f64;
    for (i, tag) in order.iter().enumerate() {
        let c = coords.iter().find(|(t, _)| t == tag).unwrap().1;
        let (fx, fy, mz) = (r[i * 3], r[i * 3 + 1], r[i * 3 + 2]);
        sf[0] += fx;
        sf[1] += fy;
        sm += mz + c[0] * fy - c[1] * fx;
    }
    let mut pf = [0.0f64; 2];
    let mut pm = 0.0f64;
    for &(tag, l) in loads {
        let c = coords.iter().find(|(t, _)| *t == tag).unwrap().1;
        pf[0] += l[0];
        pf[1] += l[1];
        pm += l[2] + c[0] * l[1] - c[1] * l[0];
    }
    assert_close(sf[0], -pf[0], 1e-5, "ΣFx = −ΣPx");
    assert_close(sf[1], -pf[1], 1e-5, "ΣFy = −ΣPy");
    if moment {
        assert_close(sm, -pm, 1e-5, "ΣM(origin) = −ΣM_P");
    }
}

/// 3D 整体力平衡：`ΣR_F = −ΣP_F`；`moment = true` 时另校验对原点力矩（同上）。
fn check_balance_3d(
    m: &Session,
    coords: &[(i32, [f64; 3])],
    loads: &[(i32, [f64; 6])],
    moment: bool,
) {
    let r = m.reactions();
    let order = m.domain.node_order();
    let mut sf = [0.0f64; 3];
    let mut sm = [0.0f64; 3];
    for (i, tag) in order.iter().enumerate() {
        let c = coords.iter().find(|(t, _)| t == tag).unwrap().1;
        let f = [r[i * 6], r[i * 6 + 1], r[i * 6 + 2]];
        let mm = [r[i * 6 + 3], r[i * 6 + 4], r[i * 6 + 5]];
        for k in 0..3 {
            sf[k] += f[k];
        }
        sm[0] += mm[0] + c[1] * f[2] - c[2] * f[1];
        sm[1] += mm[1] + c[2] * f[0] - c[0] * f[2];
        sm[2] += mm[2] + c[0] * f[1] - c[1] * f[0];
    }
    let mut pf = [0.0f64; 3];
    let mut pm = [0.0f64; 3];
    for &(tag, l) in loads {
        let c = coords.iter().find(|(t, _)| *t == tag).unwrap().1;
        for k in 0..3 {
            pf[k] += l[k];
        }
        pm[0] += l[3] + c[1] * l[2] - c[2] * l[1];
        pm[1] += l[4] + c[2] * l[0] - c[0] * l[2];
        pm[2] += l[5] + c[0] * l[1] - c[1] * l[0];
    }
    for k in 0..3 {
        assert_close(sf[k], -pf[k], 1e-5, &format!("ΣF[{k}] = −ΣP[{k}]"));
        if moment {
            assert_close(sm[k], -pm[k], 1e-5, &format!("ΣM[{k}] = −ΣM_P[{k}]"));
        }
    }
}

fn pen(alpha: f64) -> ConstraintMethod {
    ConstraintMethod::penalty(alpha).unwrap()
}

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 30,
    }
}

fn modified() -> Algorithm {
    Algorithm::ModifiedNewton {
        tol: 1e-10,
        max_iter: 120,
    }
}

/// 残差判据（DC / ArcLength）在罚刚度 α=1e8、模型刚度 ~25 时条件数 ~4e6，残差下限 ~1e-9；
/// 用 1e-7 容差（仍保证位移解相对误差 ≪ 1e-6）。
fn newton_loose() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-7,
        max_iter: 100,
    }
}

fn modified_loose() -> Algorithm {
    Algorithm::ModifiedNewton {
        tol: 1e-7,
        max_iter: 200,
    }
}

// ---------------------------------------------------------------------------
// 模型构造器（刚度刻意取小，使 α = 1e8 时离散误差 ≪ 1e-6 相对）
// ---------------------------------------------------------------------------

/// 1D 杆链（`ndm = 1, ndf = 1`）：`n` 节点，`L = 4`，`A = 1, E = 100` → `k = EA/L = 25`；节点 1 固定。
fn p_chain(n: i32) -> Session {
    let mut m = Session::new(1, 1).unwrap();
    for k in 1..=n {
        m.add_node(k, &[((k - 1) as f64) * 4.0]).unwrap();
    }
    m.fix_node(1, &[0]).unwrap();
    for k in 1..n {
        m.add_truss(k, k + 1, 1.0, Box::new(Elastic::new(100.0).unwrap()))
            .unwrap();
    }
    m
}

/// 2D 两层竖柱 1(0,0)–2(0,4)–3(0,8)：`A = 1, E = 10, I = 1`（`EA = EI = 10`）；节点 1 全固。
const H2: f64 = 4.0;

fn p_column_2d() -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, H2]).unwrap();
    m.add_node(3, &[0.0, 2.0 * H2]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 1.0, 10.0, 1.0).unwrap();
    m.add_beam2d(2, 3, 1.0, 10.0, 1.0).unwrap();
    m
}

/// 2D 单层悬臂 1(0,0) 固支 – 2(0,4)。
fn p_cantilever_2d() -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, H2]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 1.0, 10.0, 1.0).unwrap();
    m
}

/// 2D 双柱并联：1(0,0)–2(0,4) 与 3(1,0)–4(1,4)；底部全固；`EA = EI = 10`。
fn p_twin_columns_2d() -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, H2]).unwrap();
    m.add_node(3, &[1.0, 0.0]).unwrap();
    m.add_node(4, &[1.0, H2]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.fix_node(3, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 1.0, 10.0, 1.0).unwrap();
    m.add_beam2d(3, 4, 1.0, 10.0, 1.0).unwrap();
    m
}

/// 3D 单柱 1(0,0,0) 固支 – 2(0,0,4)；`A=1, E=10, G=5, J=1, Iy=1, Iz=1`，`vecxz=[0,1,0]`。
fn p_column_3d() -> Session {
    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0, H2]).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.add_beam3d(1, 2, 1.0, 10.0, 5.0, 1.0, 1.0, 1.0, [0.0, 1.0, 0.0])
        .unwrap();
    m
}

/// 3D 双柱并联：1(0,0,0)–2(0,0,4) 与 3(2,0,0)–4(2,0,4)；底部全固。
fn p_twin_columns_3d() -> Session {
    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0, H2]).unwrap();
    m.add_node(3, &[2.0, 0.0, 0.0]).unwrap();
    m.add_node(4, &[2.0, 0.0, H2]).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.fix_node(3, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.add_beam3d(1, 2, 1.0, 10.0, 5.0, 1.0, 1.0, 1.0, [0.0, 1.0, 0.0])
        .unwrap();
    m.add_beam3d(3, 4, 1.0, 10.0, 5.0, 1.0, 1.0, 1.0, [0.0, 1.0, 0.0])
        .unwrap();
    m
}

// ---------------------------------------------------------------------------
// 1. equalDOF penalty vs transformation（1D / 主固定 / 链 / 2D / 3D）
// ---------------------------------------------------------------------------

fn tie_chain_1d(alpha: Option<f64>) -> Session {
    let mut m = p_chain(3);
    match alpha {
        None => m.equal_dof(2, 3, &[0]).unwrap(),
        Some(a) => m.equal_dof_with(2, 3, &[0], pen(a)).unwrap(),
    }
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![30.0]).unwrap();
    m
}

#[test]
fn equal_dof_penalty_1d_matches_transform_and_error_scales_inverse_alpha() {
    let mut tr = tie_chain_1d(None);
    tr.run_static(BG, 1, 1.0).unwrap();
    let u_tr = (tr.node_disp(2).unwrap()[0], tr.node_disp(3).unwrap()[0]);
    let r_tr = tr.reactions();
    assert_close(u_tr.0, 1.2, 1e-12, "transform u2");
    assert_close(u_tr.1, 1.2, 1e-12, "transform u3");
    assert_close(r_tr[2], -30.0, 1e-12, "transform slave reaction");

    let mut errs = Vec::new();
    let mut gs = Vec::new();
    for alpha in [1e4_f64, 1e6, 1e8] {
        let mut m = tie_chain_1d(Some(alpha));
        m.run_static(BG, 1, 1.0).unwrap();
        let d2 = m.node_disp(2).unwrap()[0];
        let d3 = m.node_disp(3).unwrap()[0];
        let g = d3 - d2;
        let e = (d3 - u_tr.1).abs();
        let rel = e / u_tr.1.abs();
        let f_c = alpha * g;
        let r = m.reactions();
        println!(
            "equalDOF 1D alpha={alpha:.0e}: u2={d2:.12e} u3={d3:.12e} g={g:.6e} |err|={e:.6e} rel={rel:.3e} alpha*g={f_c:.12e} sumR={:.12e}",
            r.iter().sum::<f64>()
        );
        if alpha == 1e8 {
            // 主节点位移与 1.2 的差为条件数 ~ α/k 下的舍入（~1e-9 相对）；从节点误差 O(1/α)
            assert_close(d2, 1.2, 1e-8, "penalty u2 (master ≈ exact)");
            assert!(
                rel <= 1e-6,
                "alpha=1e8 displacement must match transformation within 1e-6 relative: {rel:.3e}"
            );
            // 约束力 α·g 与变换法从 dof 约束反力一致（符号：R_tr_slave = −α·g）
            rel_close(f_c, -r_tr[2], 1e-6, "alpha*g vs -R_tr_slave");
            // 平衡 ΣR = −ΣP
            assert_close(r.iter().sum::<f64>(), -30.0, 1e-6, "ΣR = −ΣP");
            assert!(
                r[1].abs() < 1e-6 && r[2].abs() < 1e-6,
                "free dof reactions must vanish: {:?}",
                &r[1..]
            );
        }
        errs.push(e);
        gs.push(g);
    }
    // 误差 ~ 1/α：1e4 → 1e6 → 1e8 每十倍 α 误差缩小 ~100 倍
    let r46 = errs[0] / errs[1];
    let r68 = errs[1] / errs[2];
    println!("error ratios: e(1e4)/e(1e6)={r46:.4} e(1e6)/e(1e8)={r68:.4}");
    assert!(
        (99.0..=101.0).contains(&r46) && (99.0..=101.0).contains(&r68),
        "expected ~1/alpha scaling: {r46} {r68}"
    );
    // g 同样 O(1/α)（且 α·g ≈ P）
    assert!((gs[0] / gs[1] - 100.0).abs() < 1.0);
    assert!((gs[1] / gs[2] - 100.0).abs() < 1.0);
}

#[test]
fn equal_dof_penalty_chain_rows_are_independent_and_match_transform() {
    // A ← B ← C 链：3 节点链 2←3、3←4 各自独立成罚行（不递归展开）
    let build = |alpha: Option<f64>| -> Session {
        let mut m = p_chain(4);
        match alpha {
            None => {
                m.equal_dof(2, 3, &[0]).unwrap();
                m.equal_dof(3, 4, &[0]).unwrap();
            }
            Some(a) => {
                m.equal_dof_with(2, 3, &[0], pen(a)).unwrap();
                m.equal_dof_with(3, 4, &[0], pen(a)).unwrap();
            }
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 4, vec![30.0]).unwrap();
        m
    };
    let mut tr = build(None);
    tr.run_static(BG, 1, 1.0).unwrap();
    let mut m = build(Some(1e8));
    m.run_static(BG, 1, 1.0).unwrap();
    let mut max_rel = 0.0f64;
    for tag in 2..=4 {
        let a = m.node_disp(tag).unwrap()[0];
        let b = tr.node_disp(tag).unwrap()[0];
        let rel = (a - b).abs() / b.abs().max(1.0);
        max_rel = max_rel.max(rel);
        assert!(rel <= 1e-6, "chain node {tag}: pen {a} vs tr {b} rel {rel}");
    }
    let g1 = m.node_disp(3).unwrap()[0] - m.node_disp(2).unwrap()[0];
    let g2 = m.node_disp(4).unwrap()[0] - m.node_disp(3).unwrap()[0];
    println!("chain penalty alpha=1e8: max_rel={max_rel:.3e} g1={g1:.3e} g2={g2:.3e}");
    assert!(g1.abs() <= 1e-6 && g2.abs() <= 1e-6, "|g| = {g1}, {g2}");
    // 反力平衡
    let r = m.reactions();
    assert_close(r.iter().sum::<f64>(), -30.0, 1e-6, "chain ΣR");

    // 菱形（同一主节点 2←3、2←4）同样允许且收敛到同一 transform 解
    let mut dia = p_chain(4);
    dia.equal_dof_with(2, 3, &[0], pen(1e8)).unwrap();
    dia.equal_dof_with(2, 4, &[0], pen(1e8)).unwrap();
    let p = dia.plain_pattern();
    dia.nodal_load(p, 4, vec![30.0]).unwrap();
    dia.run_static(BG, 1, 1.0).unwrap();
    for tag in 2..=4 {
        let a = dia.node_disp(tag).unwrap()[0];
        let b = tr.node_disp(tag).unwrap()[0];
        rel_close(a, b, 1e-6, &format!("diamond node {tag}"));
    }
    // 菱形 penalty 也可求解（等价于两行独立惩罚）；g 均小
    let gd = (dia.node_disp(3).unwrap()[0] - dia.node_disp(2).unwrap()[0]).abs()
        + (dia.node_disp(4).unwrap()[0] - dia.node_disp(2).unwrap()[0]).abs();
    assert!(gd <= 1e-6, "diamond |g| = {gd}");
}

#[test]
fn equal_dof_penalty_with_fixed_master_constrains_slave_to_zero_and_reactions_include_penalty() {
    let build = |alpha: Option<f64>| -> Session {
        let mut m = p_chain(3);
        match alpha {
            None => m.equal_dof(1, 2, &[0]).unwrap(),
            Some(a) => m.equal_dof_with(1, 2, &[0], pen(a)).unwrap(),
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 3, vec![30.0]).unwrap();
        m
    };
    let mut tr = build(None);
    tr.run_static(BG, 1, 1.0).unwrap();
    let d_tr = (tr.node_disp(2).unwrap()[0], tr.node_disp(3).unwrap()[0]);
    let r_tr = tr.reactions();
    assert_eq!(d_tr.0, 0.0, "transform: slave tied to fixed master = 0");
    assert_close(d_tr.1, 1.2, 1e-12, "transform u3");
    assert_close(r_tr[1], -30.0, 1e-12, "transform slave reaction");

    let alpha = 1e8_f64;
    let mut m = build(Some(alpha));
    m.run_static(BG, 1, 1.0).unwrap();
    let u2 = m.node_disp(2).unwrap()[0];
    let u3 = m.node_disp(3).unwrap()[0];
    let g = u2; // g = u2 − u1, u1 = 0 (固定)
    let fc = alpha * g;
    let r = m.reactions();
    println!(
        "fixed-master penalty alpha=1e8: u2={u2:.6e} u3={u3:.12e} alpha*g={fc:.12e} R={:?}",
        r
    );
    assert!(u2.abs() <= 1e-6, "u2 ≈ 0, got {u2}");
    rel_close(u3, d_tr.1, 1e-6, "u3 vs transform");
    // slave 侧罚力 α·g = +α·u2 ≈ +30 = −R_tr_slave
    rel_close(fc, -r_tr[1], 1e-6, "alpha*g vs -R_tr_slave");
    // 罚力出现在反力（固定主节点 1）：R1 ≈ −α·g（+元素项）
    assert_close(r[0], -30.0, 1e-6, "R1 (master reaction includes penalty)");
    assert!(r[1].abs() <= 1e-6 && r[2].abs() <= 1e-6, "free R: {r:?}");
    assert_close(r.iter().sum::<f64>(), -30.0, 1e-6, "ΣR");
}

#[test]
fn equal_dof_penalty_2d_column_matches_transformation() {
    let build = |alpha: Option<f64>| -> Session {
        let mut m = p_column_2d();
        match alpha {
            None => m.equal_dof(2, 3, &[0, 1, 2]).unwrap(),
            Some(a) => m.equal_dof_with(2, 3, &[0, 1, 2], pen(a)).unwrap(),
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 3, vec![5.0, -2.0, 3.0]).unwrap();
        m
    };
    let mut tr = build(None);
    tr.run_static(BG, 1, 1.0).unwrap();
    let mut m = build(Some(1e8));
    m.run_static(BG, 1, 1.0).unwrap();
    let mut max_rel = 0.0f64;
    for tag in 1..=3 {
        let a = m.node_disp(tag).unwrap();
        let b = tr.node_disp(tag).unwrap();
        for k in 0..3 {
            let rel = (a[k] - b[k]).abs() / b[k].abs().max(1.0);
            max_rel = max_rel.max(rel);
            assert!(rel <= 1e-6, "2D node {tag} dof {k}: {a:?} vs {b:?}");
        }
    }
    // 反力：固定 dof（节点 1 的 ux/uy/rz）与 transform 一致；自由 dof（含从 dof）残差 ≈ 0
    let r = m.reactions();
    let rt = tr.reactions();
    for k in 0..3 {
        assert_closer_rel(&r[k], &rt[k], 1e-6, &format!("2D fixed reaction[{k}]"));
    }
    for k in 3..r.len() {
        assert!(r[k].abs() <= 1e-6, "2D free reaction[{k}] = {}", r[k]);
    }
    // 约束误差 g = u3 − u2
    let d2 = m.node_disp(2).unwrap();
    let d3 = m.node_disp(3).unwrap();
    let gmax = (0..3).map(|k| (d3[k] - d2[k]).abs()).fold(0.0, f64::max);
    println!("equalDOF 2D penalty alpha=1e8: max_rel={max_rel:.3e} max|g|={gmax:.3e}");
    assert!(gmax <= 1e-6, "|g| = {gmax}");
    check_balance_2d(
        &m,
        &[(1, [0.0, 0.0]), (2, [0.0, H2]), (3, [0.0, 2.0 * H2])],
        &[(3, [5.0, -2.0, 3.0])],
        false,
    );
}

#[test]
fn equal_dof_penalty_3d_twin_columns_matches_transformation() {
    let build = |alpha: Option<f64>| -> Session {
        let mut m = p_twin_columns_3d();
        match alpha {
            None => m.equal_dof(2, 4, &[2]).unwrap(),
            Some(a) => m.equal_dof_with(2, 4, &[2], pen(a)).unwrap(),
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 4, vec![1.0, 0.5, 10.0, 0.2, -0.1, 0.3])
            .unwrap();
        m
    };
    let mut tr = build(None);
    tr.run_static(BG, 1, 1.0).unwrap();
    let mut m = build(Some(1e8));
    m.run_static(BG, 1, 1.0).unwrap();
    let mut max_rel = 0.0f64;
    for tag in 1..=4 {
        let a = m.node_disp(tag).unwrap();
        let b = tr.node_disp(tag).unwrap();
        for k in 0..6 {
            let rel = (a[k] - b[k]).abs() / b[k].abs().max(1.0);
            max_rel = max_rel.max(rel);
            assert!(rel <= 1e-6, "3D node {tag} dof {k}: {a:?} vs {b:?}");
        }
    }
    let r = m.reactions();
    let rt = tr.reactions();
    // 固定 dof：节点 1（0..6）与节点 3（12..18）
    for k in 0..6 {
        assert_closer_rel(&r[k], &rt[k], 1e-6, &format!("3D fixed1 reaction[{k}]"));
        assert_closer_rel(
            &r[12 + k],
            &rt[12 + k],
            1e-6,
            &format!("3D fixed3 reaction[{k}]"),
        );
    }
    for k in 6..12 {
        assert!(r[k].abs() <= 1e-6, "3D free reaction[{k}] = {}", r[k]);
    }
    for k in 18..24 {
        assert!(r[k].abs() <= 1e-6, "3D free reaction[{k}] = {}", r[k]);
    }
    let g = m.node_disp(4).unwrap()[2] - m.node_disp(2).unwrap()[2];
    println!("equalDOF 3D penalty alpha=1e8: max_rel={max_rel:.3e} g={g:.3e}");
    assert!(g.abs() <= 1e-6, "|g| = {g}");
    check_balance_3d(
        &m,
        &[
            (1, [0.0, 0.0, 0.0]),
            (2, [0.0, 0.0, H2]),
            (3, [2.0, 0.0, 0.0]),
            (4, [2.0, 0.0, H2]),
        ],
        &[(4, [1.0, 0.5, 10.0, 0.2, -0.1, 0.3])],
        false,
    );
}

// ---------------------------------------------------------------------------
// 2. rigidLink ("bar" / "beam") penalty vs transformation
// ---------------------------------------------------------------------------

#[test]
fn rigid_link_bar_penalty_matches_transformation_and_rotations_stay_free() {
    let build = |alpha: Option<f64>| -> Session {
        let mut m = p_twin_columns_2d();
        match alpha {
            None => m.rigid_link(RigidLinkKind::Bar, 2, 4).unwrap(),
            Some(a) => m.rigid_link_with(RigidLinkKind::Bar, 2, 4, pen(a)).unwrap(),
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 4, vec![5.0, -2.0, 1.5]).unwrap();
        m
    };
    let mut tr = build(None);
    tr.run_static(BG, 1, 1.0).unwrap();
    let mut m = build(Some(1e8));
    m.run_static(BG, 1, 1.0).unwrap();
    let mut max_rel = 0.0f64;
    for tag in 1..=4 {
        let a = m.node_disp(tag).unwrap();
        let b = tr.node_disp(tag).unwrap();
        for k in 0..3 {
            let rel = (a[k] - b[k]).abs() / b[k].abs().max(1.0);
            max_rel = max_rel.max(rel);
            assert!(rel <= 1e-6, "bar 2D node {tag} dof {k}: {a:?} vs {b:?}");
        }
    }
    let r = m.reactions();
    let rt = tr.reactions();
    // 固定 dof（节点 1、3 全固）；自由 dof（含从节点 4）残差 ≈ 0
    for k in 0..3 {
        assert_closer_rel(&r[k], &rt[k], 1e-6, &format!("bar 2D fixed1 reaction[{k}]"));
        assert_closer_rel(
            &r[6 + k],
            &rt[6 + k],
            1e-6,
            &format!("bar 2D fixed3 reaction[{k}]"),
        );
    }
    for k in 3..6 {
        assert!(r[k].abs() <= 1e-6, "bar 2D free reaction[{k}] = {}", r[k]);
    }
    for k in 9..12 {
        assert!(r[k].abs() <= 1e-6, "bar 2D free reaction[{k}] = {}", r[k]);
    }
    let d2 = m.node_disp(2).unwrap();
    let d4 = m.node_disp(4).unwrap();
    let gmax = (d4[0] - d2[0]).abs().max((d4[1] - d2[1]).abs());
    let rz_gap = (d4[2] - d2[2]).abs();
    println!(
        "rigidLink bar penalty alpha=1e8: max_rel={max_rel:.3e} max|g|={gmax:.3e} |rz2-rz4|={rz_gap:.3e}"
    );
    assert!(gmax <= 1e-6, "bar translational g = {gmax}");
    // 转动不被 bar 约束：两柱端转角不同（有外加 Mz）
    assert!(
        rz_gap > 1e-4,
        "bar must leave rotations free, gap = {rz_gap}"
    );
    check_balance_2d(
        &m,
        &[
            (1, [0.0, 0.0]),
            (2, [0.0, H2]),
            (3, [1.0, 0.0]),
            (4, [1.0, H2]),
        ],
        &[(4, [5.0, -2.0, 1.5])],
        false,
    );
}

#[test]
fn rigid_link_beam_penalty_2d_lever_arm_matches_transformation_and_constraint_forces() {
    let dx = 1.0_f64;
    let dy = 0.5_f64;
    let load = [5.0_f64, -2.0, 1.0];
    let build = |alpha: Option<f64>| -> Session {
        let mut m = p_cantilever_2d();
        m.add_node(3, &[dx, H2 + dy]).unwrap();
        match alpha {
            None => m.rigid_link(RigidLinkKind::Beam, 2, 3).unwrap(),
            Some(a) => m
                .rigid_link_with(RigidLinkKind::Beam, 2, 3, pen(a))
                .unwrap(),
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 3, load.to_vec()).unwrap();
        m
    };
    let mut tr = build(None);
    tr.run_static(BG, 1, 1.0).unwrap();
    let mut m = build(Some(1e8));
    m.run_static(BG, 1, 1.0).unwrap();
    let mut max_rel = 0.0f64;
    for tag in 1..=3 {
        let a = m.node_disp(tag).unwrap();
        let b = tr.node_disp(tag).unwrap();
        for k in 0..3 {
            let rel = (a[k] - b[k]).abs() / b[k].abs().max(1.0);
            max_rel = max_rel.max(rel);
            assert!(rel <= 1e-6, "beam 2D node {tag} dof {k}: {a:?} vs {b:?}");
        }
    }
    let d2 = m.node_disp(2).unwrap();
    let d3 = m.node_disp(3).unwrap();
    // 约束函数 g：ux_s − ux_m + dy·rz_m；uy_s − uy_m − dx·rz_m；rz_s − rz_m
    let g = [
        d3[0] - d2[0] + dy * d2[2],
        d3[1] - d2[1] - dx * d2[2],
        d3[2] - d2[2],
    ];
    let mut gmax = 0.0f64;
    for k in 0..3 {
        gmax = gmax.max(g[k].abs());
        // α·g_k = 从节点外载（=−R_tr_slave）
        rel_close(
            1e8 * g[k],
            load[k],
            1e-6,
            &format!("alpha*g[{k}] vs P_slave"),
        );
        rel_close(
            -tr.reactions()[2 * 3 + k],
            load[k],
            1e-10,
            "R_tr_slave = −P",
        );
    }
    let r = m.reactions();
    let rt = tr.reactions();
    for k in 0..3 {
        assert_closer_rel(&r[k], &rt[k], 1e-6, &format!("beam 2D fixed reaction[{k}]"));
    }
    for k in 3..r.len() {
        assert!(r[k].abs() <= 1e-6, "beam 2D free reaction[{k}] = {}", r[k]);
    }
    let rz2 = tr.node_disp(2).unwrap()[2];
    let lever = (d3[1] - d2[1]).abs();
    println!(
        "rigidLink beam 2D penalty alpha=1e8: max_rel={max_rel:.3e} max|g|={gmax:.3e} lever |uy3-uy2|={lever:.6e} rz2={rz2:.6e}"
    );
    assert!(gmax <= 1e-6, "beam 2D |g| = {gmax}");
    assert!(lever > 1e-3, "lever arm term must be visible: {lever}");
    check_balance_2d(
        &m,
        &[(1, [0.0, 0.0]), (2, [0.0, H2]), (3, [dx, H2 + dy])],
        &[(3, load)],
        true,
    );
}

#[test]
fn rigid_link_beam_penalty_3d_matches_transformation_and_constraint_forces() {
    let offset = [1.0_f64, -0.5, 0.75];
    let load = [3.0_f64, -5.0, 8.0, 1.5, -2.5, 4.0];
    let build = |alpha: Option<f64>| -> Session {
        let mut m = p_column_3d();
        m.add_node(3, &[offset[0], offset[1], H2 + offset[2]])
            .unwrap();
        match alpha {
            None => m.rigid_link(RigidLinkKind::Beam, 2, 3).unwrap(),
            Some(a) => m
                .rigid_link_with(RigidLinkKind::Beam, 2, 3, pen(a))
                .unwrap(),
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 3, load.to_vec()).unwrap();
        m
    };
    let mut tr = build(None);
    tr.run_static(BG, 1, 1.0).unwrap();
    let mut m = build(Some(1e8));
    m.run_static(BG, 1, 1.0).unwrap();
    let mut max_rel = 0.0f64;
    for tag in 1..=3 {
        let a = m.node_disp(tag).unwrap();
        let b = tr.node_disp(tag).unwrap();
        for k in 0..6 {
            let rel = (a[k] - b[k]).abs() / b[k].abs().max(1.0);
            max_rel = max_rel.max(rel);
            assert!(rel <= 1e-6, "beam 3D node {tag} dof {k}: {a:?} vs {b:?}");
        }
    }
    let d2 = m.node_disp(2).unwrap();
    let d3 = m.node_disp(3).unwrap();
    // θ × Δ 展开（Δ = offset）：(ry·dz − rz·dy, rz·dx − rx·dz, rx·dy − ry·dx)
    let cross = [
        d2[4] * offset[2] - d2[5] * offset[1],
        d2[5] * offset[0] - d2[3] * offset[2],
        d2[3] * offset[1] - d2[4] * offset[0],
    ];
    let mut g = [0.0f64; 6];
    for k in 0..3 {
        g[k] = d3[k] - d2[k] - cross[k];
        g[3 + k] = d3[3 + k] - d2[3 + k];
    }
    let mut gmax = 0.0f64;
    for k in 0..6 {
        gmax = gmax.max(g[k].abs());
        rel_close(
            1e8 * g[k],
            load[k],
            1e-6,
            &format!("beam3d alpha*g[{k}] vs P_slave"),
        );
    }
    let r = m.reactions();
    let rt = tr.reactions();
    for k in 0..6 {
        assert_closer_rel(&r[k], &rt[k], 1e-6, &format!("beam 3D fixed reaction[{k}]"));
    }
    for k in 6..r.len() {
        assert!(r[k].abs() <= 1e-6, "beam 3D free reaction[{k}] = {}", r[k]);
    }
    println!("rigidLink beam 3D penalty alpha=1e8: max_rel={max_rel:.3e} max|g|={gmax:.3e}");
    assert!(gmax <= 1e-6, "beam 3D |g| = {gmax}");
    // 杠杆项可见：从节点平动 ≠ 主节点平动
    let lever = (0..3).map(|k| (d3[k] - d2[k]).abs()).fold(0.0, f64::max);
    assert!(lever > 1e-3, "3D lever term must be visible: {lever}");
    check_balance_3d(
        &m,
        &[
            (1, [0.0, 0.0, 0.0]),
            (2, [0.0, 0.0, H2]),
            (3, [offset[0], offset[1], H2 + offset[2]]),
        ],
        &[(3, load)],
        true,
    );
}

#[test]
fn rigid_link_beam_penalty_chain_matches_single_link_and_transform() {
    // 悬臂 1–2；transform 链：节点 3 = 2 + (1, 0.5)、节点 4 = 3 + (1.5, 0.5)（累积偏移 (2.5, 1.0)）；
    // transform 单条：2 → 4 直接偏移 (2.5, 1.0)（无节点 3）；penalty 链：同 transform 链节点。
    let with_chain = |alpha: Option<f64>| -> Session {
        let mut m = p_cantilever_2d();
        m.add_node(3, &[1.0, H2 + 0.5]).unwrap();
        m.add_node(4, &[2.5, H2 + 1.0]).unwrap();
        match alpha {
            None => {
                m.rigid_link(RigidLinkKind::Beam, 2, 3).unwrap();
                m.rigid_link(RigidLinkKind::Beam, 3, 4).unwrap();
            }
            Some(a) => {
                m.rigid_link_with(RigidLinkKind::Beam, 2, 3, pen(a))
                    .unwrap();
                m.rigid_link_with(RigidLinkKind::Beam, 3, 4, pen(a))
                    .unwrap();
            }
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 4, vec![3.0, -1.0, 0.5]).unwrap();
        m
    };
    let single = || -> Session {
        let mut m = p_cantilever_2d();
        m.add_node(4, &[2.5, H2 + 1.0]).unwrap();
        m.rigid_link(RigidLinkKind::Beam, 2, 4).unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 4, vec![3.0, -1.0, 0.5]).unwrap();
        m
    };
    let mut tr_chain = with_chain(None);
    tr_chain.run_static(BG, 1, 1.0).unwrap();
    let mut tr_single = single();
    tr_single.run_static(BG, 1, 1.0).unwrap();
    let mut m = with_chain(Some(1e8));
    m.run_static(BG, 1, 1.0).unwrap();
    let mut max_rel = 0.0f64;
    for tag in [1, 2, 4] {
        let a = m.node_disp(tag).unwrap();
        let b = tr_single.node_disp(tag).unwrap();
        let c = tr_chain.node_disp(tag).unwrap();
        for k in 0..3 {
            rel_close(
                c[k],
                b[k],
                1e-10,
                &format!("tr chain vs single n{tag} d{k}"),
            );
            let rel = (a[k] - b[k]).abs() / b[k].abs().max(1.0);
            max_rel = max_rel.max(rel);
            assert!(rel <= 1e-6, "beam chain n{tag} d{k}: {a:?} vs {b:?}");
        }
    }
    // 节点 3（链中间从节点）与 transform 链一致
    for k in 0..3 {
        let a = m.node_disp(3).unwrap()[k];
        let c = tr_chain.node_disp(3).unwrap()[k];
        let rel = (a - c).abs() / c.abs().max(1.0);
        max_rel = max_rel.max(rel);
        assert!(rel <= 1e-6, "beam chain n3 d{k}: {a} vs {c}");
    }
    println!("rigidLink beam chain penalty alpha=1e8: max_rel={max_rel:.3e}");
    // 链的接合误差小：节点 3/4 均满足各自刚体运动学
    let d2 = m.node_disp(2).unwrap();
    let d3 = m.node_disp(3).unwrap();
    let d4 = m.node_disp(4).unwrap();
    let g23 = (d3[0] - d2[0] + 0.5 * d2[2]).abs()
        + (d3[1] - d2[1] - 1.0 * d2[2]).abs()
        + (d3[2] - d2[2]).abs();
    let g34 = (d4[0] - d3[0] + 0.5 * d3[2]).abs()
        + (d4[1] - d3[1] - 1.5 * d3[2]).abs()
        + (d4[2] - d3[2]).abs();
    assert!(g23 <= 1e-6 && g34 <= 1e-6, "chain g = {g23}, {g34}");
}

// ---------------------------------------------------------------------------
// 3. 切线装配 / 注入点检查
// ---------------------------------------------------------------------------

#[test]
fn penalty_tangent_is_injected_in_system_matrix() {
    // 1D 链 1–2–3（k = 25），equalDOF(2←3) penalty α；节点 1 固定。
    // 全 dof 刚度（dof 0=节点1、1=节点2、2=节点3）：
    //   K = [[k, −k, 0], [−k, 2k, −k], [0, −k, k]] + α·[[0,0,0],[0,1,−1],[0,−1,1]]
    let alpha = 1e8_f64;
    let mut m = p_chain(3);
    m.equal_dof_with(2, 3, &[0], pen(alpha)).unwrap();
    let (n, trip) = m.system_matrix().unwrap();
    assert_eq!(n, 3);
    let k = 25.0_f64;
    let mut dense = vec![vec![0.0f64; 3]; 3];
    for &(i, j, v) in &trip {
        dense[i][j] += v;
    }
    let expect = [
        [k, -k, 0.0],
        [-k, 2.0 * k + alpha, -k - alpha],
        [0.0, -k - alpha, k + alpha],
    ];
    for i in 0..3 {
        for j in 0..3 {
            rel_close(dense[i][j], expect[i][j], 1e-12, &format!("K[{i}][{j}]"));
        }
    }
    // 对称性
    for i in 0..3 {
        for j in 0..3 {
            assert!(
                (dense[i][j] - dense[j][i]).abs() <= 1e-9 * dense[i][j].abs().max(1.0),
                "K not symmetric at ({i},{j})"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// 4. 静力全部路径
// ---------------------------------------------------------------------------

#[test]
fn load_control_all_algorithms_penalty_match_transformation() {
    let algs: Vec<(&str, Algorithm)> = vec![
        ("Linear", Algorithm::Linear),
        ("NewtonRaphson", newton()),
        ("ModifiedNewton", modified()),
        (
            "NewtonLineSearch",
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 30,
                eta: 0.5,
                min_alpha: 0.1,
            },
        ),
        (
            "Broyden",
            Algorithm::Broyden {
                tol: 1e-10,
                max_iter: 30,
            },
        ),
        (
            "BFGS",
            Algorithm::BFGS {
                tol: 1e-10,
                max_iter: 30,
            },
        ),
        (
            "KrylovNewton",
            Algorithm::KrylovNewton {
                tol: 1e-10,
                max_iter: 30,
                max_dim: 4,
            },
        ),
    ];
    for (label, alg) in algs {
        let build = |alpha: Option<f64>| -> Session {
            let mut m = p_chain(3);
            match alpha {
                None => m.equal_dof(2, 3, &[0]).unwrap(),
                Some(a) => m.equal_dof_with(2, 3, &[0], pen(a)).unwrap(),
            }
            let p = m.plain_pattern();
            m.nodal_load(p, 3, vec![30.0]).unwrap();
            m
        };
        let mut tr = build(None);
        let st = tr
            .run_with(BG, 2, Integrator::LoadControl { step: 0.5 }, alg)
            .unwrap();
        assert_eq!(st.steps, 2, "{label}: steps");
        let mut m = build(Some(1e8));
        let sp = m
            .run_with(BG, 2, Integrator::LoadControl { step: 0.5 }, alg)
            .unwrap();
        assert_eq!(sp.steps, 2, "{label}: penalty steps");
        rel_close(sp.time, st.time, 1e-12, &format!("{label}: time"));
        let d2p = m.node_disp(2).unwrap()[0];
        let d3p = m.node_disp(3).unwrap()[0];
        let d2t = tr.node_disp(2).unwrap()[0];
        let d3t = tr.node_disp(3).unwrap()[0];
        let rel =
            ((d3p - d3t).abs() / d3t.abs().max(1.0)).max((d2p - d2t).abs() / d2t.abs().max(1.0));
        println!(
            "{label}: t={:.3} u2p={d2p:.9e} u3p={d3p:.9e} max_rel={rel:.3e} iters={:?}",
            sp.time, sp.iterations
        );
        assert!(rel <= 1e-6, "{label}: penalty vs transform rel={rel}");
        let rp = m.reactions();
        let rt = tr.reactions();
        // 固定 dof（节点 1）反力与 transform 一致；自由 dof（含从 dof）残差 ≈ 0
        assert_closer_rel(&rp[0], &rt[0], 1e-6, &format!("{label}: fixed reaction"));
        for k in 1..rp.len() {
            assert!(
                rp[k].abs() <= 1e-6,
                "{label}: free reaction[{k}] = {}",
                rp[k]
            );
        }
        assert_close(rp.iter().sum::<f64>(), -30.0, 1e-6, &format!("{label}: ΣR"));
        assert!(sp.iterations.iter().all(|&it| it >= 1) && !sp.iterations.is_empty());
    }
}

#[test]
fn min_unbal_disp_norm_penalty_matches_equilibrium_and_adaptive_step() {
    // 弹性模型各算法迭代次数受罚刚度舍入影响（penalty 3 vs transform 2），因此自适应步长 t 不同；
    // 验证 penalty 路径（a）按迭代次数正确更新 Δλ、（b）在该 t 下满足平衡（与 transform 同 t 解一致）。
    let build = |alpha: Option<f64>| -> Session {
        let mut m = p_chain(3);
        match alpha {
            None => m.equal_dof(2, 3, &[0]).unwrap(),
            Some(a) => m.equal_dof_with(2, 3, &[0], pen(a)).unwrap(),
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 3, vec![30.0]).unwrap();
        m
    };
    let integ = Integrator::MinUnbalDispNorm {
        dlambda1: 0.5,
        jd: 1,
        min_lambda: 0.05,
        max_lambda: 1.0,
    };
    let mut m = build(Some(1e8));
    let sp = m.run_with(BG, 2, integ, newton()).unwrap();
    assert_eq!(sp.steps, 2);
    let k1 = sp.iterations[0].max(1) as f64;
    let dl2 = (0.5_f64 * 1.0 / k1).clamp(0.05, 1.0);
    let t_want = 0.5 + dl2;
    rel_close(
        sp.time,
        t_want,
        1e-12,
        "adaptive time t = dλ1 + clamp(dλ1·jd/k1)",
    );
    let p_tot = 30.0 * sp.time;
    let k = 25.0_f64;
    let alpha = 1e8_f64;
    let u2 = m.node_disp(2).unwrap()[0];
    let u3 = m.node_disp(3).unwrap()[0];
    let u2_want = p_tot / k;
    let u3_want = u2_want + p_tot / (k + alpha);
    println!(
        "MinUnbalDispNorm penalty: t={:.12} iters={:?} u2={u2:.9e} u3={u3:.9e}",
        sp.time, sp.iterations
    );
    rel_close(u2, u2_want, 1e-7, "u2 equilibrium at t");
    rel_close(u3, u3_want, 1e-7, "u3 equilibrium at t");
    // 与 transform 同 t 解一致（差 O(1/α)）
    let rel_tr = (u3 - u2_want).abs() / u2_want.abs().max(1.0);
    assert!(rel_tr <= 1e-6, "penalty vs transform at same t: {rel_tr}");
    // 对照：transform MinUnbal 自身按迭代次数更新（k=2 → Δλ2=0.25 → t=0.75）
    let mut tr = build(None);
    let st = tr.run_with(BG, 2, integ, newton()).unwrap();
    let kt1 = st.iterations[0].max(1) as f64;
    let expected_tr_t = 0.5 + (0.5_f64 * 1.0 / kt1).clamp(0.05, 1.0);
    rel_close(st.time, expected_tr_t, 1e-12, "transform adaptive time");
    let d_tr = tr.node_disp(3).unwrap()[0];
    rel_close(d_tr, 30.0 * st.time / k, 1e-9, "transform equilibrium at t");
    assert_close(m.reactions().iter().sum::<f64>(), -p_tot, 1e-6, "ΣR");
}

#[test]
fn displacement_control_penalty_supported_and_matches_analytic() {
    // 1D 链 1–2–3（k=25），equalDOF(2←3) penalty α；DC 控制节点 2 的 dof 0，每步 +0.2。
    // 荷载在节点 3：P = t·30。平衡：节点 2 的约束罚力 (k+α)(u3−u2) = k·u2；
    // 节点 3：(k+α)(u3−u2) = 30·t → t = k·u2/30，g = u3−u2 = k·u2/(k+α)。
    let k = 25.0_f64;
    let alpha = 1e8_f64;
    let p0 = 30.0_f64;
    let for_alg = |alg: Algorithm, steps: usize| -> (f64, f64, f64, f64, Vec<f64>) {
        let mut m = p_chain(3);
        m.equal_dof_with(2, 3, &[0], pen(alpha)).unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 3, vec![p0]).unwrap();
        let st = m
            .run_with(
                BG,
                steps,
                Integrator::DisplacementControl {
                    node: 2,
                    dof: 0,
                    step: 0.2,
                },
                alg,
            )
            .unwrap();
        (
            st.time,
            m.node_disp(2).unwrap()[0],
            m.node_disp(3).unwrap()[0],
            st.steps as f64,
            m.reactions(),
        )
    };
    for (label, alg) in [
        ("NewtonRaphson", newton_loose()),
        ("ModifiedNewton", modified_loose()),
        (
            "Broyden",
            Algorithm::Broyden {
                tol: 1e-7,
                max_iter: 100,
            },
        ),
    ] {
        let (t, u2, u3, _steps, r) = for_alg(alg, 2);
        let u2_want = 0.4;
        let t_want = k * u2_want / p0;
        let g_want = k * u2_want / (k + alpha);
        let u3_want = u2_want + g_want;
        println!(
            "DC {label}: t={t:.12} (want {t_want:.12}) u2={u2:.12} u3={u3:.12} g={:.3e} sumR={:.12}",
            u3 - u2,
            r.iter().sum::<f64>()
        );
        rel_close(u2, u2_want, 1e-7, &format!("DC {label} u2"));
        rel_close(t, t_want, 1e-6, &format!("DC {label} t"));
        rel_close(u3, u3_want, 1e-7, &format!("DC {label} u3"));
        let rel_to_tr = (u3 - u2_want).abs() / u2_want;
        assert!(
            rel_to_tr <= 1e-6,
            "DC {label}: u3 vs transform-equivalent within 1e-6: {rel_to_tr}"
        );
        assert_close(r.iter().sum::<f64>(), -t_want * p0, 1e-6, "DC ΣR");
    }
    // 显式对照：alpha=1e6 时误差 ~1/α（约束误差按 α 缩小）
    let mk = |a: f64| -> f64 {
        let mut m = p_chain(3);
        m.equal_dof_with(2, 3, &[0], pen(a)).unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 3, vec![p0]).unwrap();
        m.run_with(
            BG,
            1,
            Integrator::DisplacementControl {
                node: 2,
                dof: 0,
                step: 0.2,
            },
            newton_loose(),
        )
        .unwrap();
        m.node_disp(3).unwrap()[0] - m.node_disp(2).unwrap()[0]
    };
    let g6 = mk(1e6);
    let g8 = mk(1e8);
    println!(
        "DC constraint error scaling: g(1e6)={g6:.3e} g(1e8)={g8:.3e} ratio={:.2}",
        g6 / g8
    );
    assert!((g6 / g8 - 100.0).abs() < 2.0, "DC g ~ 1/alpha: {g6} / {g8}");
}

#[test]
fn arc_length_penalty_supported_and_matches_reference() {
    // 1D 链 1–2–3（k=25），equalDOF(2←3) penalty α，节点 3 荷载 P(t)=t·30（Linear）；
    // 自由 dof = (u2, u3)。t=1 单位解：u2 = 1.2，u3 = 1.2 + 30/(25+α)，‖u‖₂ = Δs → t = Δs/‖u‖₂。
    let k = 25.0_f64;
    let p0 = 30.0_f64;
    let alpha = 1e8_f64;
    let ds = 0.1_f64;
    let build = |a: Option<f64>| -> Session {
        let mut m = p_chain(3);
        match a {
            None => m.equal_dof(2, 3, &[0]).unwrap(),
            Some(v) => m.equal_dof_with(2, 3, &[0], pen(v)).unwrap(),
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 3, vec![p0]).unwrap();
        m
    };
    let u2_unit = p0 / k;
    let g_unit = p0 / (k + alpha);
    let u3_unit = u2_unit + g_unit;
    let norm_unit = (u2_unit * u2_unit + u3_unit * u3_unit).sqrt();
    let t_want = ds / norm_unit;
    for (label, alg) in [
        ("NewtonRaphson", newton_loose()),
        ("ModifiedNewton", modified_loose()),
    ] {
        let mut m = build(Some(alpha));
        let st = m
            .run_with(BG, 1, Integrator::ArcLength { step: ds }, alg)
            .unwrap();
        let u2 = m.node_disp(2).unwrap()[0];
        let u3 = m.node_disp(3).unwrap()[0];
        let norm = (u2 * u2 + u3 * u3).sqrt();
        println!(
            "ArcLength {label}: t={:.12e} (want {t_want:.12e}) u2={u2:.12e} u3={u3:.12e} |du|={norm:.12e} iters={:?}",
            st.time, st.iterations
        );
        rel_close(st.time, t_want, 1e-7, &format!("ArcLength {label} t"));
        rel_close(u2, t_want * u2_unit, 1e-7, &format!("ArcLength {label} u2"));
        rel_close(u3, t_want * u3_unit, 1e-7, &format!("ArcLength {label} u3"));
        assert_close(norm, ds, 1e-8, &format!("ArcLength {label} |Δu|=Δs"));
        assert_close(m.reactions().iter().sum::<f64>(), -p0 * st.time, 1e-6, "ΣR");
    }
    // 对照 transformation 模型在同一荷载因子 t 下的解（LoadControl 一步 step = t）：
    // transform 不支持 ArcLength（M7-09），但线性问题同一 t 下位移与路径无关；解差 O(1/α)。
    let t_arc = {
        let mut m = build(Some(alpha));
        let st = m
            .run_with(BG, 1, Integrator::ArcLength { step: ds }, newton_loose())
            .unwrap();
        st.time
    };
    let mut tr = build(None);
    tr.run_static(BG, 1, t_arc).unwrap();
    let mut m = build(Some(alpha));
    m.run_with(BG, 1, Integrator::ArcLength { step: ds }, newton_loose())
        .unwrap();
    let rel_u2 = (m.node_disp(2).unwrap()[0] - tr.node_disp(2).unwrap()[0]).abs()
        / tr.node_disp(2).unwrap()[0].abs().max(1.0);
    let rel_u3 = (m.node_disp(3).unwrap()[0] - tr.node_disp(3).unwrap()[0]).abs()
        / tr.node_disp(3).unwrap()[0].abs().max(1.0);
    println!(
        "ArcLength penalty vs transform at t={t_arc:.9e}: rel_u2={rel_u2:.3e} rel_u3={rel_u3:.3e}"
    );
    assert!(
        rel_u2 <= 1e-6 && rel_u3 <= 1e-6,
        "ArcLength rel {rel_u2} {rel_u3}"
    );
}

#[test]
fn penalty_failed_step_rolls_back_state() {
    // 弹性模型 Newton 线性系统 1 次迭代即可得解；max_iter=1 + tol 极小 → 第 1 次 Δu 范数未达 tol → Convergence
    let mut m = p_chain(3);
    m.equal_dof_with(2, 3, &[0], pen(1e8)).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![30.0]).unwrap();
    m.run_static(BG, 1, 1.0).unwrap();
    let before_disp: Vec<Vec<f64>> = (1..=3).map(|t| m.node_disp(t).unwrap()).collect();
    let before_r = m.reactions();
    let before_json = m.to_json_string().unwrap();
    let mut fail = p_chain(3);
    fail.equal_dof_with(2, 3, &[0], pen(1e8)).unwrap();
    let pf = fail.plain_pattern();
    fail.nodal_load(pf, 3, vec![30.0]).unwrap();
    fail.run_static(BG, 1, 1.0).unwrap();
    let json_f = fail.to_json_string().unwrap();
    let disp_f: Vec<Vec<f64>> = (1..=3).map(|t| fail.node_disp(t).unwrap()).collect();
    let e = fail
        .run_with(
            BG,
            1,
            Integrator::LoadControl { step: 0.5 },
            Algorithm::NewtonRaphson {
                tol: 1e-15,
                max_iter: 1,
            },
        )
        .unwrap_err();
    assert_eq!(e.code(), "convergence", "{e}");
    assert_eq!(
        fail.to_json_string().unwrap(),
        json_f,
        "failed step must rollback toJSON"
    );
    assert_eq!(
        (1..=3)
            .map(|t| fail.node_disp(t).unwrap())
            .collect::<Vec<_>>(),
        disp_f
    );
    assert_close(fail.time, 1.0, 1e-12, "time rolled back");
    assert_eq!(fail.reactions(), {
        let mut f2 = p_chain(3);
        f2.equal_dof_with(2, 3, &[0], pen(1e8)).unwrap();
        let p2 = f2.plain_pattern();
        f2.nodal_load(p2, 3, vec![30.0]).unwrap();
        f2.run_static(BG, 1, 1.0).unwrap();
        f2.reactions()
    });
    // 原 OK 模型未受影响（占位使用变量，避免未用告警）
    assert_eq!(m.to_json_string().unwrap(), before_json);
    assert_eq!(
        (1..=3).map(|t| m.node_disp(t).unwrap()).collect::<Vec<_>>(),
        before_disp
    );
    assert_eq!(m.reactions(), before_r);
}

// ---------------------------------------------------------------------------
// 5. 校验 / 冲突 / 混用
// ---------------------------------------------------------------------------

#[test]
fn constraint_method_penalty_constructor_and_validation_errors() {
    assert_eq!(
        ConstraintMethod::penalty(1e8).unwrap(),
        ConstraintMethod::Penalty { alpha: 1e8 }
    );
    assert!(!ConstraintMethod::Transformation.is_penalty());
    assert!(ConstraintMethod::penalty(1e8).unwrap().is_penalty());
    for a in [0.0, -1.0, -1e-300] {
        let e = ConstraintMethod::penalty(a).unwrap_err();
        assert_eq!(e.code(), "badArgs", "alpha={a}: {e}");
        assert!(e.to_string().contains("alpha"), "{e}");
    }
    for a in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let e = ConstraintMethod::penalty(a).unwrap_err();
        assert_eq!(e.code(), "nonFinite", "alpha={a}: {e}");
    }
    // 创建校验：节点不存在 / 自约束 / 空 dofs / 越界 / 重复 dof / 同一从 dof 冲突 / beam ndf=2
    let mut m = p_chain(3);
    let j0 = m.to_json_string().unwrap();
    let stamp0 = m.domain.stamp;
    let cases: Vec<(&str, Result<(), FeaError>)> = vec![
        ("missing master", m.equal_dof_with(99, 2, &[0], pen(1e8))),
        ("missing slave", m.equal_dof_with(1, 99, &[0], pen(1e8))),
        ("self", m.equal_dof_with(2, 2, &[0], pen(1e8))),
        ("empty", m.equal_dof_with(2, 3, &[], pen(1e8))),
        ("range", m.equal_dof_with(2, 3, &[1], pen(1e8))),
        ("dup dof", m.equal_dof_with(2, 3, &[0, 0], pen(1e8))),
        (
            "bad alpha 0 (direct method)",
            m.equal_dof_with(2, 3, &[0], ConstraintMethod::Penalty { alpha: 0.0 }),
        ),
        (
            "bad alpha -1 (direct method)",
            m.equal_dof_with(2, 3, &[0], ConstraintMethod::Penalty { alpha: -1.0 }),
        ),
    ];
    for (label, res) in cases {
        let e = res.unwrap_err();
        assert_eq!(e.code(), "badArgs", "{label}: {e}");
    }
    // NaN alpha via direct method → nonFinite（构造器校验）
    let e = m
        .equal_dof_with(2, 3, &[0], ConstraintMethod::Penalty { alpha: f64::NAN })
        .unwrap_err();
    assert_eq!(e.code(), "nonFinite", "{e}");
    assert_eq!(m.equal_dof_count(), 0);
    assert_eq!(m.domain.stamp, stamp0);
    assert_eq!(
        m.to_json_string().unwrap(),
        j0,
        "failed calls must not change state"
    );

    // 成功创建后同一从 dof 重复 / 与 rigidLink 冲突
    let mut m2 = p_chain(3);
    m2.equal_dof_with(2, 3, &[0], pen(1e8)).unwrap();
    let e = m2.equal_dof_with(1, 3, &[0], pen(1e8)).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    let e = m2
        .rigid_link_with(RigidLinkKind::Bar, 1, 3, pen(1e8))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    assert_eq!(m2.equal_dof_count(), 1);
    assert_eq!(m2.rigid_link_count(), 0);

    // beam 在 ndf=2 → badArgs（创建期）
    let mut t2 = Session::new(2, 2).unwrap();
    t2.add_node(1, &[0.0, 0.0]).unwrap();
    t2.add_node(2, &[1.0, 0.0]).unwrap();
    let e = t2
        .rigid_link_with(RigidLinkKind::Beam, 1, 2, pen(1e8))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("rotational"), "{e}");
    // bar 在 ndf=2 合法
    t2.rigid_link_with(RigidLinkKind::Bar, 1, 2, pen(1e8))
        .unwrap();
    assert_eq!(t2.rigid_link_count(), 1);
}

#[test]
fn penalty_mixing_with_transformation_or_diaphragm_is_bad_args() {
    // 1) transform equalDOF 后加 penalty equalDOF → badArgs
    let mut a = p_chain(3);
    a.equal_dof(2, 3, &[0]).unwrap();
    let stamp = a.domain.stamp;
    let e = a.equal_dof_with(1, 3, &[0], pen(1e8)).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("cannot mix"), "{e}");
    assert!(e.to_string().contains("penalty"), "{e}");
    assert_eq!(a.equal_dof_count(), 1);
    assert_eq!(a.domain.stamp, stamp);

    // 2) penalty equalDOF 后加 transform equalDOF / transform rigidLink → badArgs
    let mut b = p_twin_columns_2d();
    b.equal_dof_with(2, 4, &[0], pen(1e8)).unwrap();
    let stamp_b = b.domain.stamp;
    let e = b.equal_dof(1, 3, &[0]).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("cannot mix"), "{e}");
    let e = b.rigid_link(RigidLinkKind::Bar, 2, 4).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("cannot mix"), "{e}");
    assert_eq!(b.equal_dof_count(), 1);
    assert_eq!(b.rigid_link_count(), 0);
    assert_eq!(b.domain.stamp, stamp_b);

    // 3) penalty equalDOF 后加 transform rigidLink（从 dof 不冲突也要报混用）
    let mut c = p_twin_columns_2d();
    c.equal_dof_with(2, 4, &[0], pen(1e8)).unwrap();
    let e = c.rigid_link(RigidLinkKind::Bar, 1, 3).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("cannot mix"), "{e}");

    // 4) 同 method 混合允许：penalty equalDOF + penalty rigidLink（从节点 2 与 4 不同）
    let mut ok = p_twin_columns_2d();
    ok.equal_dof_with(1, 2, &[0], pen(1e8)).unwrap(); // 从节点 2 dof 0
    ok.rigid_link_with(RigidLinkKind::Bar, 1, 4, pen(1e6))
        .unwrap(); // 从节点 4 dof 0/1
    assert_eq!(ok.equal_dof_count(), 1);
    assert_eq!(ok.rigid_link_count(), 1);
    let p = ok.plain_pattern();
    ok.nodal_load(p, 4, vec![1.0, 0.0, 0.0]).unwrap();
    ok.run_static(BG, 1, 1.0).unwrap();

    // 5) 3D 隔板 ↔ penalty 双向冲突
    let build3 = || -> Session {
        let mut s = Session::new(3, 6).unwrap();
        s.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
        s.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
        s.add_node(3, &[1.0, 1.0, 0.0]).unwrap();
        s
    };
    let mut d = build3();
    d.rigid_diaphragm(3, 1, &[2, 3]).unwrap();
    let e = d.equal_dof_with(1, 2, &[2], pen(1e8)).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("cannot mix"), "{e}");
    let e = d
        .rigid_link_with(RigidLinkKind::Bar, 1, 2, pen(1e8))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("cannot mix"), "{e}");
    assert_eq!(d.equal_dof_count(), 0);
    assert_eq!(d.rigid_link_count(), 0);

    let mut e3 = build3();
    e3.equal_dof_with(1, 2, &[3], pen(1e8)).unwrap(); // rx（隔板 axis2 不占，仍因混用被拒）
    let e = e3.rigid_diaphragm(3, 1, &[2, 3]).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("cannot mix"), "{e}");
    assert_eq!(e3.domain.diaphragms.len(), 0);
    assert_eq!(e3.equal_dof_count(), 1);

    let mut e4 = build3();
    e4.rigid_link_with(RigidLinkKind::Bar, 1, 3, pen(1e8))
        .unwrap();
    let e = e4.rigid_diaphragm(3, 1, &[2, 3]).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("cannot mix"), "{e}");
    assert_eq!(e4.rigid_link_count(), 1);
    assert_eq!(e4.domain.diaphragms.len(), 0);
}

#[test]
fn penalty_fixed_slave_dof_is_bad_args_at_solve_and_state_untouched() {
    let mut m = p_chain(3);
    m.fix_node(3, &[0]).unwrap();
    m.equal_dof_with(2, 3, &[0], pen(1e8)).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![30.0]).unwrap();
    let before = m.to_json_string().unwrap();
    let e = m.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("fixed"), "{e}");
    // 失败不改状态：位移仍 0、time 仍 0、约束仍在
    assert_eq!(m.node_disp(2).unwrap()[0], 0.0);
    assert_eq!(m.time, 0.0);
    assert_eq!(m.equal_dof_count(), 1);
    assert!(!before.is_empty());

    // rigidLink beam penalty：从节点 rz 固定 → 求解期 badArgs
    let mut mb = p_cantilever_2d();
    mb.add_node(3, &[1.0, H2 + 0.5]).unwrap();
    mb.fix_node(3, &[2]).unwrap();
    mb.rigid_link_with(RigidLinkKind::Beam, 2, 3, pen(1e8))
        .unwrap();
    let p = mb.plain_pattern();
    mb.nodal_load(p, 2, vec![1.0, 0.0, 0.0]).unwrap();
    let e = mb.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("fixed"), "{e}");
    assert_eq!(mb.node_disp(2).unwrap(), vec![0.0, 0.0, 0.0]);
    assert_eq!(mb.time, 0.0);
}

#[test]
fn penalty_direct_domain_injection_is_rejected_as_bad_args() {
    // alpha = 0 直接注入
    let mut m = p_chain(3);
    m.domain.equal_dofs.push(EqualDof {
        master: 2,
        slave: 3,
        dofs: vec![0],
        method: ConstraintMethod::Penalty { alpha: 0.0 },
    });
    let e = m.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("alpha"), "{e}");

    // 混用直接注入：transform + penalty
    let mut m = p_chain(4);
    m.domain.equal_dofs.push(EqualDof {
        master: 2,
        slave: 3,
        dofs: vec![0],
        method: ConstraintMethod::Penalty { alpha: 1e8 },
    });
    m.domain.equal_dofs.push(EqualDof {
        master: 3,
        slave: 4,
        dofs: vec![0],
        method: ConstraintMethod::Transformation,
    });
    let e = m.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("cannot mix"), "{e}");

    // penalty equalDOF 空 dofs / 自约束 / 越界
    for (master, slave, dofs, needle) in [
        (2, 3, vec![], "must not be empty"),
        (2, 2, vec![0], "must differ"),
        (2, 3, vec![1], "out of range"),
    ] {
        let mut m = p_chain(3);
        m.domain.equal_dofs.push(EqualDof {
            master,
            slave,
            dofs,
            method: ConstraintMethod::Penalty { alpha: 1e8 },
        });
        let e = m.run_static(BG, 1, 1.0).unwrap_err();
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains(needle), "{e}");
    }

    // penalty rigidLink beam 节点坐标被清空 → badArgs 而非 panic
    let mut m = p_cantilever_2d();
    m.add_node(3, &[1.0, H2 + 0.5]).unwrap();
    m.domain.nodes.get_mut(&3).unwrap().coords.clear();
    m.domain.rigid_links.push(RigidLink {
        kind: RigidLinkKind::Beam,
        master: 2,
        slave: 3,
        method: ConstraintMethod::Penalty { alpha: 1e8 },
    });
    let e = m.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("too few coordinates"), "{e}");

    // penalty rigidLink beam 在 ndf=2 上直接注入 → badArgs
    let mut t = Session::new(2, 2).unwrap();
    t.add_node(1, &[0.0, 0.0]).unwrap();
    t.add_node(2, &[1.0, 0.0]).unwrap();
    t.fix_node(1, &[0, 1]).unwrap();
    t.domain.rigid_links.push(RigidLink {
        kind: RigidLinkKind::Beam,
        master: 1,
        slave: 2,
        method: ConstraintMethod::Penalty { alpha: 1e8 },
    });
    let e = t.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("ndf=3"), "{e}");
}

// ---------------------------------------------------------------------------
// 6. 不支持路径（transient / eigen / modalDamping / responseSpectrum）
// ---------------------------------------------------------------------------

#[test]
fn penalty_unsupported_in_transient_eigen_modal_damping_and_response_spectrum() {
    let build = |alpha: f64| -> Session {
        let mut m = p_chain(3);
        m.equal_dof_with(2, 3, &[0], pen(alpha)).unwrap();
        m
    };
    let integrators: [(&str, TransientIntegrator); 5] = [
        ("Newmark", TransientIntegrator::Newmark(Newmark::default())),
        ("HHT", TransientIntegrator::Hht(Hht::new(0.9).unwrap())),
        ("TRBDF2", TransientIntegrator::Trbdf2(Trbdf2)),
        (
            "GeneralizedAlpha",
            TransientIntegrator::GeneralizedAlpha(
                GeneralizedAlpha::new(GeneralizedAlphaOptions {
                    rho_inf: Some(0.8),
                    ..Default::default()
                })
                .unwrap(),
            ),
        ),
        (
            "ExplicitDifference",
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
        ),
    ];
    for (label, integ) in integrators {
        for steps in [0usize, 1] {
            let mut m = build(1e8);
            let e = m
                .run_transient_integrator(BG, steps, 0.01, integ, Algorithm::Linear)
                .unwrap_err();
            assert_eq!(e.code(), "unimplemented", "{label} run({steps}): {e}");
            assert!(
                e.to_string().contains("penalty"),
                "{label} run({steps}) message must contain penalty: {e}"
            );
            assert_eq!(m.time, 0.0);
        }
    }
    // eigen / modalDamping / responseSpectrum → unimplemented 且消息含 penalty
    let mut e1 = build(1e8);
    e1.set_node_mass(2, &[1.0]).unwrap();
    let err = e1.eigen(1).unwrap_err();
    assert_eq!(err.code(), "unimplemented", "{err}");
    assert!(err.to_string().contains("penalty"), "{err}");
    let err = e1.set_modal_damping(&[(0, 0.05)]).unwrap_err();
    assert_eq!(err.code(), "unimplemented", "{err}");
    assert!(err.to_string().contains("penalty"), "{err}");
    let opts = ResponseSpectrumOptions {
        spectrum: vec![(0.0, 1.0), (1.0, 1.0)],
        direction: 0,
        num_modes: None,
        combine: None,
        damping: None,
    };
    let err = e1.response_spectrum(&opts).unwrap_err();
    assert_eq!(err.code(), "unimplemented", "{err}");
    assert!(err.to_string().contains("penalty"), "{err}");
    // 无 penalty 的同模型路径正常（eigen 可跑）
    let mut e2 = p_chain(3);
    e2.set_node_mass(2, &[1.0]).unwrap();
    e2.set_node_mass(3, &[1.0]).unwrap();
    let eigen = e2.eigen(1).unwrap();
    assert_eq!(eigen.eigenvalues.len(), 1);
}

// ---------------------------------------------------------------------------
// 7. 快照（JSON / 二进制）：往返、续算、旧兼容、畸形
// ---------------------------------------------------------------------------

/// 罚函数混合模型（2D）：柱 1(0,0) 固支–2(0,4)–3(0,8)；从节点 4(2,4.5) 无单元（rigidLink beam 2→4
/// penalty α=1e6）；equalDOF(2←3, dof 0) penalty α=1e8；荷载在 3、4。
fn build_penalty_mixed() -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, H2]).unwrap();
    m.add_node(3, &[0.0, 2.0 * H2]).unwrap();
    m.add_node(4, &[2.0, H2 + 0.5]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 1.0, 10.0, 1.0).unwrap();
    m.add_beam2d(2, 3, 1.0, 10.0, 1.0).unwrap();
    m.equal_dof_with(2, 3, &[0], pen(1e8)).unwrap();
    m.rigid_link_with(RigidLinkKind::Beam, 2, 4, pen(1e6))
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![4.0, -1.0, 2.0]).unwrap();
    m.nodal_load(p, 4, vec![2.0, 1.0, 0.5]).unwrap();
    m
}

fn json_of(m: &Session) -> Value {
    serde_json::from_str(&m.to_json_string().unwrap()).unwrap()
}

fn mutate_and_reject(m: &Session, needles: &[&str], f: impl FnOnce(&mut Value)) -> FeaError {
    let mut v = json_of(m);
    f(&mut v);
    let text = serde_json::to_string(&v).unwrap();
    let e = Session::from_json_str(&text).err().unwrap_or_else(|| {
        panic!("fromJSON unexpectedly accepted malformed snapshot (needles {needles:?})")
    });
    assert_eq!(e.code(), "badArgs", "unexpected error: {e}");
    for n in needles {
        assert!(
            e.to_string().contains(n),
            "error {e:?} should contain {n:?} (needles {needles:?})"
        );
    }
    e
}

#[test]
fn penalty_snapshot_json_binary_roundtrip_and_transform_bytes_unchanged() {
    // A. 纯 transform 模型：JSON 形态与 M7-09 完全一致（不写 method/alpha）
    let mut tr = p_cantilever_2d();
    tr.add_node(3, &[1.0, H2 + 0.5]).unwrap();
    tr.equal_dof(2, 3, &[2]).unwrap(); // rz3 = rz2（只占 dof 2，使 bar 可用 dof 0/1）
    tr.add_node(4, &[0.0, 2.0 * H2]).unwrap();
    tr.add_beam2d(2, 4, 1.0, 10.0, 1.0).unwrap();
    tr.rigid_link(RigidLinkKind::Bar, 2, 3).unwrap(); // bar 占 3 的平动 dof 0/1
    let p = tr.plain_pattern();
    tr.nodal_load(p, 4, vec![1.0, 0.0, 0.0]).unwrap();
    tr.run_static(BG, 1, 1.0).unwrap();
    let tr_json = tr.to_json_string().unwrap();
    assert!(
        !tr_json.contains("\"method\"") && !tr_json.contains("\"alpha\""),
        "transform snapshot must not contain new fields: {tr_json}"
    );
    let v = json_of(&tr);
    assert_eq!(
        v["equalDofs"],
        serde_json::json!([{ "master": 2, "slave": 3, "dofs": [2] }])
    );
    assert_eq!(
        v["rigidLinks"],
        serde_json::json!([{ "type": "bar", "master": 2, "slave": 3 }])
    );
    let back = Session::from_json_str(&tr_json).unwrap();
    assert_eq!(
        back.to_json_string().unwrap(),
        tr_json,
        "transform roundtrip bytes"
    );
    assert_eq!(
        back.domain.equal_dofs[0].method,
        ConstraintMethod::Transformation
    );
    assert_eq!(
        back.domain.rigid_links[0].method,
        ConstraintMethod::Transformation
    );
    // 二进制往返
    let bytes_tr = tr.to_binary().unwrap();
    let back_bin = Session::from_binary(&bytes_tr).unwrap();
    assert_eq!(
        back_bin.to_binary().unwrap(),
        bytes_tr,
        "transform binary bytes"
    );

    // 旧快照（无 equalDofs / rigidLinks 字段）→ 空列表兼容
    let mut old = json_of(&tr);
    let obj = old.as_object_mut().unwrap();
    assert!(obj.remove("equalDofs").is_some());
    assert!(obj.remove("rigidLinks").is_some());
    let old_text = serde_json::to_string(&old).unwrap();
    let back_old = Session::from_json_str(&old_text).unwrap();
    assert_eq!(back_old.equal_dof_count(), 0);
    assert_eq!(back_old.rigid_link_count(), 0);
    assert!(!back_old.domain.has_constraints());

    // B. penalty 模型：JSON 字段结构（追加 method/alpha）与往返
    let mut m = build_penalty_mixed();
    m.run_with(BG, 2, Integrator::LoadControl { step: 0.5 }, newton())
        .unwrap();
    let v = json_of(&m);
    assert_eq!(
        v["equalDofs"],
        serde_json::json!([{ "master": 2, "slave": 3, "dofs": [0], "method": "penalty", "alpha": 1e8 }])
    );
    assert_eq!(
        v["rigidLinks"],
        serde_json::json!([{ "type": "beam", "master": 2, "slave": 4, "method": "penalty", "alpha": 1e6 }])
    );
    let text = m.to_json_string().unwrap();
    assert!(text.contains("\"method\": \"penalty\""), "{text}");
    let back = Session::from_json_str(&text).unwrap();
    assert_eq!(
        back.to_json_string().unwrap(),
        text,
        "penalty JSON roundtrip bytes"
    );
    assert_eq!(back.domain.equal_dofs, m.domain.equal_dofs);
    assert_eq!(back.domain.rigid_links, m.domain.rigid_links);
    assert_eq!(
        back.domain.equal_dofs[0].method,
        ConstraintMethod::Penalty { alpha: 1e8 }
    );
    assert_eq!(
        back.domain.rigid_links[0].method,
        ConstraintMethod::Penalty { alpha: 1e6 }
    );
    for tag in 1..=4 {
        assert_eq!(back.node_disp(tag).unwrap(), m.node_disp(tag).unwrap());
    }
    assert_eq!(back.reactions(), m.reactions());
    // 二进制往返
    let bytes = m.to_binary().unwrap();
    let back2 = Session::from_binary(&bytes).unwrap();
    assert_eq!(
        back2.to_binary().unwrap(),
        bytes,
        "penalty binary roundtrip bytes"
    );
    assert_eq!(
        back2.to_json_string().unwrap(),
        text,
        "binary == JSON state"
    );
    assert_eq!(back2.domain.equal_dofs, m.domain.equal_dofs);
    assert_eq!(back2.domain.rigid_links, m.domain.rigid_links);
    // 显式 method:"transformation" 可读入（规范输出省略该字段；不经 serde_json 重排，直接改原文本）
    let explicit_text = tr_json.replace(
        "\"dofs\": [2]",
        "\"dofs\": [2],\n      \"method\": \"transformation\"",
    );
    assert_ne!(
        explicit_text, tr_json,
        "method field should have been injected"
    );
    let back_explicit = Session::from_json_str(&explicit_text).unwrap();
    assert_eq!(
        back_explicit.domain.equal_dofs[0].method,
        ConstraintMethod::Transformation
    );
    assert_eq!(
        back_explicit.to_json_string().unwrap(),
        tr_json,
        "explicit transformation canonicalizes to old byte form"
    );
}

#[test]
fn penalty_snapshot_resume_matches_continuous() {
    let run_total = 5usize;
    let split = 2usize;
    let mk = || -> Session { build_penalty_mixed() };
    let mut cont = mk();
    cont.run_with(
        BG,
        run_total,
        Integrator::LoadControl { step: 0.2 },
        newton(),
    )
    .unwrap();
    let want_d: Vec<Vec<f64>> = (1..=4).map(|t| cont.node_disp(t).unwrap()).collect();
    let want_r = cont.reactions();
    let want_j = cont.to_json_string().unwrap();

    for via_binary in [false, true] {
        let mut m = mk();
        m.run_with(BG, split, Integrator::LoadControl { step: 0.2 }, newton())
            .unwrap();
        let mut back = if via_binary {
            let bytes = m.to_binary().unwrap();
            Session::from_binary(&bytes).unwrap()
        } else {
            Session::from_json_str(&m.to_json_string().unwrap()).unwrap()
        };
        back.run_with(
            BG,
            run_total - split,
            Integrator::LoadControl { step: 0.2 },
            newton(),
        )
        .unwrap();
        for tag in 1..=4 {
            let got = back.node_disp(tag).unwrap();
            for k in 0..3 {
                assert_eq!(
                    got[k],
                    want_d[tag as usize - 1][k],
                    "resume (binary={via_binary}) node {tag} dof {k}"
                );
            }
        }
        assert_eq!(
            back.reactions(),
            want_r,
            "resume reactions (binary={via_binary})"
        );
        assert_eq!(
            back.to_json_string().unwrap(),
            want_j,
            "resume JSON (binary={via_binary})"
        );
        assert_close(back.time, 1.0, 1e-12, "resume time");
    }
}

#[test]
fn penalty_snapshot_malformed_is_rejected_at_from_json() {
    let m = build_penalty_mixed();
    // method 非法 / 类型错
    mutate_and_reject(&m, &["equalDofs[0]", "unknown constraint method"], |v| {
        v["equalDofs"][0]["method"] = Value::from("lagrange");
    });
    mutate_and_reject(&m, &["equalDofs[0]", "method"], |v| {
        v["equalDofs"][0]["method"] = Value::from(1);
    });
    mutate_and_reject(&m, &["rigidLinks[0]", "unknown constraint method"], |v| {
        v["rigidLinks"][0]["method"] = Value::from("equality");
    });
    // penalty 缺 alpha / alpha 值域 / 类型
    mutate_and_reject(&m, &["equalDofs[0]", "alpha", "requires"], |v| {
        v["equalDofs"][0].as_object_mut().unwrap().remove("alpha");
    });
    mutate_and_reject(&m, &["rigidLinks[0]", "alpha", "requires"], |v| {
        v["rigidLinks"][0].as_object_mut().unwrap().remove("alpha");
    });
    for bad in [
        Value::from(0.0),
        Value::from(-1.0),
        Value::from(0),
        Value::from(-2),
    ] {
        mutate_and_reject(&m, &["equalDofs[0]", "alpha"], |v| {
            v["equalDofs"][0]["alpha"] = bad.clone();
        });
        mutate_and_reject(&m, &["rigidLinks[0]", "alpha"], |v| {
            v["rigidLinks"][0]["alpha"] = bad.clone();
        });
    }
    for bad in [
        Value::from("1e8"),
        Value::from(true),
        Value::Null,
        Value::from([1.0]),
    ] {
        mutate_and_reject(&m, &["equalDofs[0]", "alpha"], |v| {
            v["equalDofs"][0]["alpha"] = bad.clone();
        });
    }
    // transform 条目带 alpha / transform 显式带 alpha
    mutate_and_reject(&m, &["equalDofs[0]", "alpha", "only allowed"], |v| {
        v["equalDofs"][0]["method"] = Value::from("transformation");
    });
    mutate_and_reject(&m, &["rigidLinks[0]", "alpha", "only allowed"], |v| {
        v["rigidLinks"][0]["method"] = Value::from("transformation");
    });
    mutate_and_reject(&m, &["equalDofs[0]", "alpha", "only allowed"], |v| {
        v["equalDofs"][0].as_object_mut().unwrap().remove("method");
    });
    mutate_and_reject(&m, &["rigidLinks[0]", "alpha", "only allowed"], |v| {
        v["rigidLinks"][0].as_object_mut().unwrap().remove("method");
    });
    // 未知键仍拒绝
    mutate_and_reject(&m, &["equalDofs[0]", "extra"], |v| {
        v["equalDofs"][0]["extra"] = Value::from(1);
    });
    mutate_and_reject(&m, &["rigidLinks[0]", "extra"], |v| {
        v["rigidLinks"][0]["extra"] = Value::from(1);
    });
    // 混用：同一快照里一条 transform、一条 penalty → badArgs（cannot mix）
    // 恢复顺序 equalDofs → rigidLinks：先加 transform equalDOF，后加 penalty rigidLink → 报在 rigidLinks[0]
    mutate_and_reject(&m, &["rigidLinks[0]", "cannot mix"], |v| {
        v["equalDofs"][0].as_object_mut().unwrap().remove("method");
        v["equalDofs"][0].as_object_mut().unwrap().remove("alpha");
    });
    mutate_and_reject(&m, &["rigidLinks[0]", "cannot mix"], |v| {
        v["equalDofs"][0]["method"] = Value::from("transformation");
        v["equalDofs"][0].as_object_mut().unwrap().remove("alpha");
    });
    // 隔板 + penalty 冲突（3D 模型先有隔板 → 插入 penalty equalDOF → badArgs）
    let md = {
        let mut s = Session::new(3, 6).unwrap();
        for (i, c) in [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]]
            .into_iter()
            .enumerate()
        {
            s.add_node((i + 1) as i32, &c).unwrap();
        }
        s.rigid_diaphragm(3, 1, &[2, 3]).unwrap();
        s
    };
    mutate_and_reject(&md, &["equalDofs[0]", "cannot mix"], |v| {
        v["equalDofs"] = serde_json::json!([{ "master": 1, "slave": 2, "dofs": [3], "method": "penalty", "alpha": 1e8 }]);
    });
    // 语义校验仍在：节点不存在 / 从 dof 已固定等
    mutate_and_reject(&m, &["equalDofs[0]", "99"], |v| {
        v["equalDofs"][0]["master"] = Value::from(99);
    });
}

#[test]
fn penalty_snapshot_malformed_binary_is_rejected() {
    use feajs_io::{decode_snapshot, encode_snapshot};
    let m = build_penalty_mixed();
    let bytes = m.to_binary().unwrap();
    let (header, records) = decode_snapshot(&bytes).unwrap();

    // 1) penalty alpha = 0 → badArgs
    {
        let mut recs = records.clone();
        let k = recs
            .iter()
            .position(|r| r.type_name == "EqualDof")
            .expect("EqualDof record");
        recs[k].state = StateValue::obj(vec![
            ("master", StateValue::int(2)),
            ("slave", StateValue::int(3)),
            ("dofs", StateValue::Arr(vec![StateValue::int(0)])),
            ("method", StateValue::str("penalty")),
            ("alpha", StateValue::int(0)),
        ]);
        let bad = encode_snapshot(&header, &recs).unwrap();
        let e = Session::from_binary(&bad).err().expect("expected badArgs");
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("alpha"), "{e}");
    }
    // 2) penalty 缺 alpha → badArgs
    {
        let mut recs = records.clone();
        let k = recs
            .iter()
            .position(|r| r.type_name == "EqualDof")
            .expect("EqualDof record");
        recs[k].state = StateValue::obj(vec![
            ("master", StateValue::int(2)),
            ("slave", StateValue::int(3)),
            ("dofs", StateValue::Arr(vec![StateValue::int(0)])),
            ("method", StateValue::str("penalty")),
        ]);
        let bad = encode_snapshot(&header, &recs).unwrap();
        let e = Session::from_binary(&bad).err().expect("expected badArgs");
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("requires"), "{e}");
    }
    // 3) 未知 method → badArgs
    {
        let mut recs = records.clone();
        let k = recs
            .iter()
            .position(|r| r.type_name == "RigidLink")
            .expect("RigidLink record");
        recs[k].state = StateValue::obj(vec![
            ("type", StateValue::str("beam")),
            ("master", StateValue::int(2)),
            ("slave", StateValue::int(4)),
            ("method", StateValue::str("penalty")),
            ("alpha", StateValue::str("1e8")),
        ]);
        let bad = encode_snapshot(&header, &recs).unwrap();
        let e = Session::from_binary(&bad).err().expect("expected badArgs");
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("alpha"), "{e}");
    }
    // 4) transform 条目带 alpha → badArgs
    {
        let mut recs = records.clone();
        let k = recs
            .iter()
            .position(|r| r.type_name == "EqualDof")
            .expect("EqualDof record");
        recs[k].state = StateValue::obj(vec![
            ("master", StateValue::int(2)),
            ("slave", StateValue::int(3)),
            ("dofs", StateValue::Arr(vec![StateValue::int(0)])),
            ("alpha", StateValue::num(1e8)),
        ]);
        let bad = encode_snapshot(&header, &recs).unwrap();
        let e = Session::from_binary(&bad).err().expect("expected badArgs");
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("only allowed"), "{e}");
    }
    // 5) 混用（EqualDof penalty + RigidLink transform）→ badArgs
    {
        let mut recs = records.clone();
        let k = recs
            .iter()
            .position(|r| r.type_name == "RigidLink")
            .expect("RigidLink record");
        recs[k].state = StateValue::obj(vec![
            ("type", StateValue::str("beam")),
            ("master", StateValue::int(2)),
            ("slave", StateValue::int(4)),
        ]);
        let bad = encode_snapshot(&header, &recs).unwrap();
        let e = Session::from_binary(&bad).err().expect("expected badArgs");
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("cannot mix"), "{e}");
    }
    // 6) 无罚约束的旧二进制（去掉 method/alpha 的 transform 状态）→ 按 transform 加载
    {
        let mut recs = records.clone();
        for rec in recs.iter_mut() {
            if rec.type_name == "EqualDof" || rec.type_name == "RigidLink" {
                if let StateValue::Obj(pairs) = &mut rec.state {
                    pairs.retain(|(k, _)| k != "method" && k != "alpha");
                }
            }
        }
        let ok = encode_snapshot(&header, &recs).unwrap();
        let back = Session::from_binary(&ok).unwrap();
        assert_eq!(back.equal_dof_count(), 1);
        assert_eq!(back.rigid_link_count(), 1);
        assert_eq!(
            back.domain.equal_dofs[0].method,
            ConstraintMethod::Transformation
        );
        assert_eq!(
            back.domain.rigid_links[0].method,
            ConstraintMethod::Transformation
        );
        // 该 transform 模型可正常求解（old-format 二进制兼容）
        let mut b = back;
        let p = b.plain_pattern();
        b.nodal_load(p, 3, vec![1.0, 0.0, 0.0]).unwrap();
        b.run_static(BG, 1, 1.0).unwrap();
    }
}

// ---------------------------------------------------------------------------
// 8. recorder / envelope 在 penalty 模型上正常
// ---------------------------------------------------------------------------

#[test]
fn recorder_and_envelope_work_on_penalty_model() {
    let mut m = p_chain(3);
    m.equal_dof_with(2, 3, &[0], pen(1e8)).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![30.0]).unwrap();
    let r_node = m
        .add_recorder(RecorderSpec::Node {
            node: 3,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap();
    let r_react = m
        .add_recorder(RecorderSpec::Node {
            node: 3,
            dof: 0,
            response: NodeResponse::Reaction,
        })
        .unwrap();
    let e_node = m
        .add_envelope_recorder(RecorderSpec::Node {
            node: 3,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap();
    let st = m
        .run_with(
            BG,
            2,
            Integrator::LoadControl { step: 0.5 },
            Algorithm::NewtonRaphson {
                tol: 1e-10,
                max_iter: 30,
            },
        )
        .unwrap();
    assert_eq!(st.iterations.len(), 2);
    let rec = &m.recorders[r_node];
    assert_eq!(rec.times, vec![0.5, 1.0]);
    assert_eq!(rec.values.len(), 2);
    assert!((rec.values[1] - m.node_disp(3).unwrap()[0]).abs() < 1e-12);
    let rr = &m.recorders[r_react];
    assert!(
        rr.values[1].abs() < 1e-6,
        "free slave reaction ≈ 0: {}",
        rr.values[1]
    );
    let env = &m.envelopes[e_node];
    assert_eq!(env.count, 2);
    assert!((env.max - rec.values[1]).abs() < 1e-12);
    assert!((env.abs_max - rec.values[1]).abs() < 1e-12);
    assert_eq!(env.max_time, 1.0);
    // 快照保留 recorder / envelope 并与 penalty 约束共存
    let json = m.to_json_string().unwrap();
    let back = Session::from_json_str(&json).unwrap();
    assert_eq!(back.to_json_string().unwrap(), json);
    assert_eq!(back.recorders.len(), 2);
    assert_eq!(back.envelopes.len(), 1);
    // 续算仍记录
    let mut back = back;
    back.run_with(BG, 1, Integrator::LoadControl { step: 0.5 }, newton())
        .unwrap();
    assert_eq!(back.recorders[r_node].times.len(), 3);
    assert_eq!(back.envelopes[e_node].count, 3);
}

// ---------------------------------------------------------------------------
// 9. 静力回归：默认（无 method）仍走 transform（既有行为逐位不变，抽 1 例）
// ---------------------------------------------------------------------------

#[test]
fn default_method_stays_transformation_and_is_exact() {
    let mut m = p_chain(3);
    m.equal_dof(2, 3, &[0]).unwrap();
    assert_eq!(
        m.domain.equal_dofs[0].method,
        ConstraintMethod::Transformation
    );
    assert!(m.domain.has_transform_constraints());
    assert!(!m.domain.has_penalty_constraints());
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![30.0]).unwrap();
    m.run_static(BG, 1, 1.0).unwrap();
    // transform 约束精确相等（逐位相同）
    assert_eq!(m.node_disp(2).unwrap()[0], m.node_disp(3).unwrap()[0]);
    assert!(m.domain.has_constraints());

    // penalty 模型路由：只有 penalty（无 transform）
    let mut p2 = p_chain(3);
    p2.equal_dof_with(2, 3, &[0], pen(1e8)).unwrap();
    assert!(!p2.domain.has_transform_constraints());
    assert!(p2.domain.has_penalty_constraints());
    assert!(p2.domain.has_constraints());
}

// M7-15 审查修订（Minor）：低层 `run_static_step_prescribed` 对纯 penalty 模型 + 非空 prescribed
// 与 `run_newton_step_inner` 一致 → `unimplemented`（不静默误用）。
#[test]
fn low_level_prescribed_rejected_for_penalty_only_model() {
    let mut m = tie_chain_1d(Some(1e8));
    let ndof = m.domain.node_order().len() * m.domain.ndf;
    let load = vec![0.0f64; ndof];
    let mut pres = vec![None; ndof];
    pres[0] = Some(0.01);
    let e =
        feajs_analysis::run_static_step_prescribed(&mut m.domain, &load, BG, &pres).unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert!(e.to_string().contains("penalty"), "{e}");
    assert_eq!(
        m.time, 0.0,
        "rejected low-level step must not advance state"
    );
}
