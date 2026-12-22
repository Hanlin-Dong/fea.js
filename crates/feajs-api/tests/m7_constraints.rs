// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-09 · `equalDOF` 与 `rigidLink("bar"|"beam")` 约束测试（clean-room）。
//!
//! 语义（`docs/specs/M7-09-constraints-equal-dof-rigid-link.md`）：
//! - `equalDOF(master, slave, dofs)`：`u_slave[d] = u_master[d]`（Rust 0-based dof、JS 1-based）；
//! - `rigidLink("bar")`：从节点平动 = 主节点（2D `ux,uy`；3D `ux,uy,uz`；`ndf=2` 仅 `ux,uy`），转动不约束；
//! - `rigidLink("beam")`：2D `ndf=3`：`ux_s = ux_m − Δy·rz_m`、`uy_s = uy_m + Δx·rz_m`、`rz_s = rz_m`；
//!   3D `ndf=6`：`u_s = u_m + θ_m × Δx`、`θ_s = θ_m`。
//!
//! 覆盖：解析对照（1D 串联 / 主固定 / 链 / 环 / 2D 全 dof vs 部分 dof / 3D / P-Delta）、bar（平动相等 +
//! 转动自由 + 荷载传递 + 反力平衡 + 3D）、beam（2D 偏心杠杆项 / 3D 刚体运动学 / 链）、多步 LoadControl
//! 与全部静力算法、校验错误（含同一从 dof 冲突）、不支持路径（transient / eigen / modalDamping /
//! responseSpectrum / DisplacementControl / ArcLength）、隔板回归、快照往返 / 续算 / 旧快照 / 畸形。

#![allow(clippy::needless_range_loop)]

use feajs_api::{
    Algorithm, Constant, ExplicitDifference, GeneralizedAlpha, GeneralizedAlphaOptions, Hht,
    Integrator, Newmark, ResponseSpectrumOptions, RigidLinkKind, Session, TransientIntegrator,
    Trbdf2,
};
use feajs_core::{EqualDof, FeaError, RigidLink};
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

// ---------------------------------------------------------------------------
// 模型构造器
// ---------------------------------------------------------------------------

/// 1D 杆链（`ndm = 1, ndf = 1`）：`n` 个节点（`x = 0, L, 2L, …`，`L = 4`），节点 1 固定，
/// 单元 `k–k+1`（`A = 2, E = 1000` → `EA = 2000`，单杆刚度 `k = EA/L = 500`）。单元 tag = 1..n−1。
fn bar_chain(n: i32) -> Session {
    let mut m = Session::new(1, 1).unwrap();
    for k in 1..=n {
        m.add_node(k, &[((k - 1) as f64) * 4.0]).unwrap();
    }
    m.fix_node(1, &[0]).unwrap();
    for k in 1..n {
        m.add_truss(k, k + 1, 2.0, Box::new(Elastic::new(1000.0).unwrap()))
            .unwrap();
    }
    m
}

/// 2D 竖柱（`ndm = 2, ndf = 3`）：节点 1 `(0,0)` 固支、2 `(0,H)` 自由；`EA = 8000`、`EI = 200000`。
const H2D: f64 = 10.0;
const EI2D: f64 = 200000.0;

fn cantilever_2d() -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, H2D]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 4.0, 2000.0, 100.0).unwrap();
    m
}

/// 3D 竖柱（`ndm = 3, ndf = 6`，`vecxz = [0,1,0]`）：节点 1 `(0,0,0)` 全固、2 `(0,0,H)` 自由；
/// `A = 2, E = 1000, G = 500, J = 1, Iy = 1, Iz = 1` → `EA = 2000`，柱长 `H = 4`。
const H3D: f64 = 4.0;

fn add_column_3d(m: &mut Session, i: i32, j: i32) {
    m.add_beam3d(i, j, 2.0, 1000.0, 500.0, 1.0, 1.0, 1.0, [0.0, 1.0, 0.0])
        .unwrap();
}

// ---------------------------------------------------------------------------
// 1. equalDOF 解析对照
// ---------------------------------------------------------------------------

#[test]
fn equal_dof_1d_master_free_matches_series_analytic() {
    // 1–2–3 串联（k = 500）：equalDOF(2 ← 3, dof 0) → u2 = u3；单元 2–3 零应变 → 只由 1–2 承载
    // → u2 = u3 = P/k = 30/500 = 0.06（无约束时 u2 = 0.06、u3 = 0.12）。
    let mut m = bar_chain(3);
    m.equal_dof(2, 3, &[0]).unwrap();
    assert_eq!(m.equal_dof_count(), 1);
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![30.0]).unwrap();
    m.run_static(BG, 1, 1.0).unwrap();

    let d2 = m.node_disp(2).unwrap()[0];
    let d3 = m.node_disp(3).unwrap()[0];
    assert_close(d2, 0.06, 1e-12, "u2");
    assert_close(d3, 0.06, 1e-12, "u3");
    assert_eq!(d2, d3, "equalDOF: u_slave == u_master (bitwise)");
    // 内力：单元 1–2 拉力 = P；单元 2–3 = 0
    assert_close(m.axial_force(1).unwrap(), 30.0, 1e-12, "N1");
    assert_close(m.axial_force(2).unwrap(), 0.0, 1e-12, "N2");
    // 反力：R = f_int − P = [−30, +30, −30]（从节点约束力 −P；主节点 +P；ΣR = −30 = −ΣP）
    let r = m.reactions();
    assert_close(r[0], -30.0, 1e-12, "R1");
    assert_close(r[1], 30.0, 1e-12, "R2(master constraint force)");
    assert_close(r[2], -30.0, 1e-12, "R3(slave constraint force)");
    assert_close(r.iter().sum::<f64>(), -30.0, 1e-12, "ΣR = −ΣP");

    // 对照：无约束模型 u2 = 0.06、u3 = 0.12
    let mut free = bar_chain(3);
    let p = free.plain_pattern();
    free.nodal_load(p, 3, vec![30.0]).unwrap();
    free.run_static(BG, 1, 1.0).unwrap();
    assert_close(free.node_disp(2).unwrap()[0], 0.06, 1e-12, "free u2");
    assert_close(free.node_disp(3).unwrap()[0], 0.12, 1e-12, "free u3");
}

#[test]
fn equal_dof_1d_master_fixed_constrains_slave_to_zero() {
    // 主节点 dof 固定 → 从 dof 约束为 0（与隔板一致：主节点固定 dof 项自然消失）
    // equalDOF(1 ← 2, dof 0)（节点 1 固定）：u2 = 0；单元 1–2 无应变；单元 2–3 承载 P → u3 = PL/EA = 0.06。
    let mut m = bar_chain(3);
    m.equal_dof(1, 2, &[0]).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![30.0]).unwrap();
    m.run_static(BG, 1, 1.0).unwrap();
    assert_eq!(m.node_disp(2).unwrap()[0], 0.0, "u2 must be exactly 0");
    assert_close(m.node_disp(3).unwrap()[0], 0.06, 1e-12, "u3");
    assert_close(m.axial_force(1).unwrap(), 0.0, 1e-12, "N1");
    assert_close(m.axial_force(2).unwrap(), 30.0, 1e-12, "N2");
    // R = [0, −30, 0]：从节点 2（受约束为 0）承担 −P
    let r = m.reactions();
    assert_close(r[0], 0.0, 1e-12, "R1");
    assert_close(r[1], -30.0, 1e-12, "R2(slave constraint force)");
    assert_close(r[2], 0.0, 1e-12, "R3");
    assert_close(r.iter().sum::<f64>(), -30.0, 1e-12, "ΣR = −ΣP");
}

#[test]
fn equal_dof_1d_chain_and_diamond_match_direct_tie() {
    // 4 节点链（k = 500）：A ← B ← C 链由 resolve 递归展开；菱形（同一主节点两次）等价。
    // 链：equalDOF(2←3) + equalDOF(3←4) → u2 = u3 = u4 = P/k = 0.06（无约束 u4 = 0.12）。
    let mut chain = bar_chain(4);
    chain.equal_dof(2, 3, &[0]).unwrap();
    chain.equal_dof(3, 4, &[0]).unwrap();
    let p = chain.plain_pattern();
    chain.nodal_load(p, 4, vec![30.0]).unwrap();
    chain.run_static(BG, 1, 1.0).unwrap();
    for tag in 2..=4 {
        assert_close(
            chain.node_disp(tag).unwrap()[0],
            0.06,
            1e-12,
            &format!("chain u{tag}"),
        );
    }
    assert_close(chain.axial_force(1).unwrap(), 30.0, 1e-12, "chain N1");
    assert_close(chain.axial_force(3).unwrap(), 0.0, 1e-12, "chain N3");

    // 菱形：equalDOF(2←3) + equalDOF(2←4)（同一主节点）→ 与链逐分量一致
    let mut dia = bar_chain(4);
    dia.equal_dof(2, 3, &[0]).unwrap();
    dia.equal_dof(2, 4, &[0]).unwrap();
    let p = dia.plain_pattern();
    dia.nodal_load(p, 4, vec![30.0]).unwrap();
    dia.run_static(BG, 1, 1.0).unwrap();
    for tag in 1..=4 {
        let a = chain.node_disp(tag).unwrap()[0];
        let b = dia.node_disp(tag).unwrap()[0];
        assert_eq!(a, b, "chain vs diamond u{tag}");
    }
    for k in 0..chain.reactions().len() {
        assert_eq!(
            chain.reactions()[k],
            dia.reactions()[k],
            "chain vs diamond R[{k}]"
        );
    }

    // 对照：仅 tie 2←3（节点 4 仍自由）→ u2 = u3 = 0.06、u4 = 0.12
    let mut partial = bar_chain(4);
    partial.equal_dof(2, 3, &[0]).unwrap();
    let p = partial.plain_pattern();
    partial.nodal_load(p, 4, vec![30.0]).unwrap();
    partial.run_static(BG, 1, 1.0).unwrap();
    assert_close(partial.node_disp(3).unwrap()[0], 0.06, 1e-12, "partial u3");
    assert_close(partial.node_disp(4).unwrap()[0], 0.12, 1e-12, "partial u4");
}

#[test]
fn equal_dof_cycle_is_bad_args_at_solve_and_state_untouched() {
    // 主从环（2←3 与 3←2，从 dof 不同 → 创建合法）→ 求解期由 resolve 检测环 → badArgs（沿用隔板语义）
    let mut m = bar_chain(3);
    m.equal_dof(2, 3, &[0]).unwrap();
    m.equal_dof(3, 2, &[0]).unwrap();
    assert_eq!(m.equal_dof_count(), 2);
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![30.0]).unwrap();
    let e = m.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("cyclic"), "{e}");
    // 失败不改状态：位移仍为 0、时间未前进
    for tag in 1..=3 {
        assert_eq!(m.node_disp(tag).unwrap()[0], 0.0);
    }
    assert_eq!(m.time, 0.0);

    // 自约束（master == slave）在创建期即 badArgs
    let mut s = bar_chain(3);
    let e = s.equal_dof(2, 2, &[0]).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("self"), "{e}");
    assert_eq!(s.equal_dof_count(), 0, "failed call must not change state");
}

#[test]
fn equal_dof_2d_full_vs_partial_dof_matches_analytic() {
    // 竖柱两层 1(0,0)–2(0,10)–3(0,20)，H = 10，EA = 8000，EI = 200000；P = 12（+x）作用于节点 3。
    //
    // 顶端竖单元 2–3 在绑定下 v_i = v_j = −ux2、θ_i = rz2、θ_j = rz3：
    //   - 全 dof 绑定 [0,1,2]（ux,uy,rz 全等）：θ_j = θ_i → 顶端单元只贡献转动刚度 12EI/H
    //     （两端等转角、弦转角 0 的剪切型变形）；保留坐标 (ux2, rz2) 的刚度：
    //     [[12EI/H³, 6EI/H²], [6EI/H², 4EI/H + 12EI/H]] → 9.75 EI/H³ ux2 = P，
    //     rz2 = −(6/16)·ux2/H → ux2 = ux3 = 12/1950 = 4PH³/(39EI) = 0.006153846153846154，
    //     rz2 = rz3 = −0.00023076923076923076。
    //   - 部分 dof 绑定 [0]（仅 ux）：θ_j 自由 → M_j = 0 → θ_j = −θ_i/2，顶端单元等效转动弹簧
    //     3EI/H：[[12EI/H³, 6EI/H²], [6EI/H², 7EI/H]] → ux2 = ux3 = 7PH³/(48EI) = 0.00875，
    //     rz2 = −6 ux2/(7H) = −0.00075，rz3 = −rz2/2 = +0.000375。
    //   - 无约束：ux3 = P(2H)³/(3EI) = 0.16、rz3 = −P(2H)²/(2EI) = −0.012。
    let build = |dofs: &[usize]| -> Session {
        let mut m = Session::new(2, 3).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[0.0, H2D]).unwrap();
        m.add_node(3, &[0.0, 2.0 * H2D]).unwrap();
        m.fix_node(1, &[0, 1, 2]).unwrap();
        m.add_beam2d(1, 2, 4.0, 2000.0, 100.0).unwrap();
        m.add_beam2d(2, 3, 4.0, 2000.0, 100.0).unwrap();
        m.equal_dof(2, 3, dofs).unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 3, vec![12.0, 0.0, 0.0]).unwrap();
        m.run_static(BG, 1, 1.0).unwrap();
        m
    };

    let full = build(&[0, 1, 2]);
    let d2 = full.node_disp(2).unwrap();
    let d3 = full.node_disp(3).unwrap();
    let ux_full = 4.0 * 12.0 * H2D.powi(3) / (39.0 * EI2D);
    assert_close(ux_full, 0.006153846153846154, 1e-12, "ux_full formula");
    assert_close(d2[0], ux_full, 1e-11, "full ux2");
    assert_close(d2[2], -(6.0 / 16.0) * ux_full / H2D, 1e-11, "full rz2");
    assert_close(d2[1], 0.0, 1e-12, "full uy2");
    assert_eq!(d2, d3, "full tie: node 3 displacement == node 2 (bitwise)");
    // 单元 2–3 在两端的等转角变形下产生端弯矩（非零）
    assert!(
        full.basic_force(2).unwrap()[1].abs() > 1.0,
        "full tie: top element end moments nonzero: {:?}",
        full.basic_force(2).unwrap()
    );
    assert_close(full.axial_force(1).unwrap(), 0.0, 1e-10, "full N1");

    // 部分 dof 绑定 [0]（仅 ux）
    let part = build(&[0]);
    let p2 = part.node_disp(2).unwrap();
    let p3 = part.node_disp(3).unwrap();
    let ux_part = 7.0 * 12.0 * H2D.powi(3) / (48.0 * EI2D);
    assert_close(ux_part, 0.00875, 1e-12, "ux_part formula");
    assert_close(p2[0], ux_part, 1e-11, "partial ux2");
    assert_eq!(p2[0], p3[0], "partial tie: ux3 == ux2 (bitwise)");
    assert_close(p2[2], -6.0 * ux_part / (7.0 * H2D), 1e-11, "partial rz2");
    assert_close(
        p3[2],
        6.0 * ux_part / (14.0 * H2D),
        1e-11,
        "partial rz3 = −rz2/2",
    );
    assert_close(p2[1], 0.0, 1e-12, "partial uy2");
    // 多 dof 绑定（含 rz）明显比仅绑定 ux 更刚，且两者都与自由悬臂不同
    assert!(
        d2[0] < 0.8 * p2[0],
        "full tie (rz tied) must be stiffer than partial [ux] only"
    );

    // 对照：无约束 → ux3 = 0.16、rz3 = −0.012、ux2 = 0.02、rz2 = −0.003
    let mut free = Session::new(2, 3).unwrap();
    free.add_node(1, &[0.0, 0.0]).unwrap();
    free.add_node(2, &[0.0, H2D]).unwrap();
    free.add_node(3, &[0.0, 2.0 * H2D]).unwrap();
    free.fix_node(1, &[0, 1, 2]).unwrap();
    free.add_beam2d(1, 2, 4.0, 2000.0, 100.0).unwrap();
    free.add_beam2d(2, 3, 4.0, 2000.0, 100.0).unwrap();
    let p = free.plain_pattern();
    free.nodal_load(p, 3, vec![12.0, 0.0, 0.0]).unwrap();
    free.run_static(BG, 1, 1.0).unwrap();
    assert_close(free.node_disp(3).unwrap()[0], 0.16, 1e-10, "free ux3");
    assert_close(free.node_disp(3).unwrap()[2], -0.012, 1e-10, "free rz3");
    assert_close(
        free.node_disp(2).unwrap()[0],
        0.05,
        1e-10,
        "free ux2 = P x²(3L−x)/(6EI), x=10",
    );
    assert_close(
        free.node_disp(2).unwrap()[2],
        -0.009,
        1e-10,
        "free rz2 = −P x(2L−x)/(2EI)",
    );
    assert_close(free.axial_force(1).unwrap(), 0.0, 1e-10, "free N1");
}

#[test]
fn equal_dof_3d_axial_tie_matches_analytic() {
    // 两根 3D 竖柱（1–2 与 3–4）顶节点 equalDOF(2 ← 4, dof 2 = uz)；节点 4 施加 Fz = −10。
    // 两根柱轴向并联：uz2 = uz4 = −V H/(2EA) = −10·4/(2·2000) = −0.01。
    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0, H3D]).unwrap();
    m.add_node(3, &[3.0, 0.0, 0.0]).unwrap();
    m.add_node(4, &[3.0, 0.0, H3D]).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.fix_node(3, &[0, 1, 2, 3, 4, 5]).unwrap();
    add_column_3d(&mut m, 1, 2);
    add_column_3d(&mut m, 3, 4);
    m.equal_dof(2, 4, &[2]).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 4, vec![0.0, 0.0, -10.0, 0.0, 0.0, 0.0])
        .unwrap();
    m.run_static(BG, 1, 1.0).unwrap();

    let d2 = m.node_disp(2).unwrap();
    let d4 = m.node_disp(4).unwrap();
    assert_close(d2[2], -0.01, 1e-11, "uz2");
    assert_close(d4[2], -0.01, 1e-11, "uz4");
    assert_eq!(d2[2], d4[2], "tied uz (bitwise)");
    for k in [0, 1, 3, 4, 5] {
        assert_close(d2[k], 0.0, 1e-13, &format!("d2[{k}]"));
        assert_close(d4[k], 0.0, 1e-13, &format!("d4[{k}]"));
    }
    // 轴力各 −V/2（压为负）
    assert_close(m.axial_force(1).unwrap(), -5.0, 1e-11, "N1");
    assert_close(m.axial_force(2).unwrap(), -5.0, 1e-11, "N2");
    // 反力：R1z = R3z = +V/2；约束从节点 R2z = −V/2；从节点 4 承外载 R4z = −V/2 + V = +V/2
    let r = m.reactions();
    assert_close(r[2], 5.0, 1e-11, "R1z");
    assert_close(r[8], -5.0, 1e-11, "R2z (master)");
    assert_close(r[2 * 6 + 2], 5.0, 1e-11, "R3z");
    assert_close(r[3 * 6 + 2], 5.0, 1e-11, "R4z (slave)");
    assert_close(r.iter().sum::<f64>(), 10.0, 1e-11, "ΣR = −ΣP = +10");
    // 其余分量全 0
    for (k, &v) in r.iter().enumerate() {
        if k % 6 != 2 {
            assert_close(v, 0.0, 1e-11, &format!("R[{k}]"));
        }
    }
}

// ---------------------------------------------------------------------------
// 2. 静力路径（多步 LoadControl / Newton / Modified / M7-04 算法 / MinUnbal / P-Delta）
// ---------------------------------------------------------------------------

#[test]
fn equal_dof_survives_multistep_loadcontrol_all_static_algorithms() {
    // 1D 链（k = 500）equalDOF(2 ← 3)：Linear 序列 × LoadControl step 0.25 × 4 步（t = 0.25…1.0），
    // 每步 u2 = u3 = 0.06 t；Linear / Newton / ModifiedNewton / 4 种 M7-04 算法 / MinUnbalDispNorm 全一致。
    let algorithms: [(&str, Algorithm); 7] = [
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
                max_iter: 40,
            },
        ),
        (
            "BFGS",
            Algorithm::BFGS {
                tol: 1e-10,
                max_iter: 40,
            },
        ),
        (
            "KrylovNewton",
            Algorithm::KrylovNewton {
                tol: 1e-10,
                max_iter: 40,
                max_dim: 3,
            },
        ),
    ];
    for (label, alg) in algorithms {
        let mut m = bar_chain(3);
        m.equal_dof(2, 3, &[0]).unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 3, vec![30.0]).unwrap();
        let mut prev = 0.0;
        for step in 1..=4 {
            let st = m
                .run_with(BG, 1, Integrator::LoadControl { step: 0.25 }, alg)
                .unwrap();
            let u2 = m.node_disp(2).unwrap()[0];
            let u3 = m.node_disp(3).unwrap()[0];
            assert_eq!(u2, u3, "{label} step {step}: u2 == u3 (bitwise)");
            assert_close(
                u2,
                0.015 * step as f64,
                1e-8,
                &format!("{label} u step {step}"),
            );
            assert!(st.iterations[0] >= 1, "{label}: iterations");
            assert!(u2 > prev, "{label}: monotone step {step}");
            prev = u2;
            // 每步都保持约束：单元 2–3 零轴力、单元 1–2 = 荷载
            assert_close(
                m.axial_force(2).unwrap(),
                0.0,
                1e-8,
                &format!("{label} N2 step {step}"),
            );
        }
        assert_close(m.time, 1.0, 1e-12, &format!("{label} time"));
        assert_close(
            m.axial_force(1).unwrap(),
            30.0,
            1e-8,
            &format!("{label} N1"),
        );
    }

    // MinUnbalDispNorm（dlambda1 = 0.25，jd = 2，clamp [0.1, 1.0]）：弹性 2 次迭代/步 → 步长保持 0.25
    let mut m = bar_chain(3);
    m.equal_dof(2, 3, &[0]).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![30.0]).unwrap();
    m.run_with(
        BG,
        4,
        Integrator::MinUnbalDispNorm {
            dlambda1: 0.25,
            jd: 2,
            min_lambda: 0.1,
            max_lambda: 1.0,
        },
        newton(),
    )
    .unwrap();
    assert_close(m.node_disp(2).unwrap()[0], 0.06, 1e-9, "MinUnbal u2");
    assert_close(m.node_disp(3).unwrap()[0], 0.06, 1e-9, "MinUnbal u3");
    assert_close(m.time, 1.0, 1e-12, "MinUnbal time");
}

#[test]
fn equal_dof_pdelta_column_matches_analytic_and_unconstrained_twin() {
    // 竖柱 (0,0)–(0,100)（A=10, E=30000, I=100, PDelta2D），轴向 −80（Constant）后侧向 Fx = 1（Linear）
    // × LoadControl 0.25 × 8 步（t = 1.25 … 3.0 → Fx = 3.0）。
    // 约束模型：节点 3 与 2 全 dof equalDOF（[0,1,2]），荷载加在从节点 3 上（经 TᵀP 传到主节点 2）；
    // 节点 3 无单元 → 顶层无转动弹簧。P-Δ 切线 k = 3EI/H³ + N/H = 9 − 0.8 = 8.2 → ux = 3.0/8.2；
    // 轴向 uy = −80·100/(10·30000) = −0.0266667。
    let build = |tied: bool| -> Session {
        let mut m = Session::new(2, 3).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[0.0, 100.0]).unwrap();
        if tied {
            m.add_node(3, &[0.0, 100.0]).unwrap();
            m.add_beam2d_with(1, 2, 10.0, 30000.0, 100.0, true).unwrap();
            m.equal_dof(2, 3, &[0, 1, 2]).unwrap();
        } else {
            m.add_beam2d_with(1, 2, 10.0, 30000.0, 100.0, true).unwrap();
        }
        m.fix_node(1, &[0, 1, 2]).unwrap();
        let load_node = if tied { 3 } else { 2 };
        let pa = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(pa, load_node, vec![0.0, -80.0, 0.0]).unwrap();
        m.run_with(BG, 1, Integrator::LoadControl { step: 1.0 }, newton())
            .unwrap();
        let pl = m.plain_pattern();
        m.nodal_load(pl, load_node, vec![1.0, 0.0, 0.0]).unwrap();
        m.run_with(BG, 8, Integrator::LoadControl { step: 0.25 }, newton())
            .unwrap();
        m
    };
    let tied = build(true);
    let free = build(false);
    let dt = tied.node_disp(3).unwrap();
    let dm = tied.node_disp(2).unwrap();
    let df = free.node_disp(2).unwrap();
    assert_eq!(dt, dm, "P-Delta tie: node 3 == node 2 (bitwise)");
    for k in 0..3 {
        assert_close(dt[k], df[k], 1e-12, &format!("tied vs free d[{k}]"));
    }
    assert_close(dm[0], 3.0 / 8.2, 1e-9, "P-Delta ux = 3.0/(3EI/H³ + N/H)");
    assert_close(dm[1], -80.0 * 100.0 / (10.0 * 30000.0), 1e-10, "axial uy");
    assert_close(tied.time, 3.0, 1e-12, "time");
    // 对照：无 P-Δ 的同一模型（Linear2D）ux = 2/9
    let mut lin = Session::new(2, 3).unwrap();
    lin.add_node(1, &[0.0, 0.0]).unwrap();
    lin.add_node(2, &[0.0, 100.0]).unwrap();
    lin.fix_node(1, &[0, 1, 2]).unwrap();
    lin.add_beam2d(1, 2, 10.0, 30000.0, 100.0).unwrap();
    let pa = lin.plain_pattern_with(Box::new(Constant::new(1.0)));
    lin.nodal_load(pa, 2, vec![0.0, -80.0, 0.0]).unwrap();
    lin.run_with(BG, 1, Integrator::LoadControl { step: 1.0 }, newton())
        .unwrap();
    let pl = lin.plain_pattern();
    lin.nodal_load(pl, 2, vec![1.0, 0.0, 0.0]).unwrap();
    lin.run_with(BG, 8, Integrator::LoadControl { step: 0.25 }, newton())
        .unwrap();
    assert_close(lin.node_disp(2).unwrap()[0], 3.0 / 9.0, 1e-9, "Linear2D ux");
}

// ---------------------------------------------------------------------------
// 3. rigidLink("bar")
// ---------------------------------------------------------------------------

#[test]
fn rigid_link_bar_2d_translations_tied_rotation_free_matches_analytic() {
    // 下柱 1(0,0)–2(0,10)（EI = 200000）+ 上柱 3(0,10)–4(0,15)（EI = 200000，节点 4 固支）；
    // rigidLink("bar", 2 → 3)：ux3 = ux2、uy3 = uy2，rz3 自由。P = 27 作用于主节点 2（+x）。
    // 两根悬臂（下柱固定端 1，上柱固定端 4）在平动上并联：
    //   k = 3EI/H1³ + 3EI/H2³ = 600 + 1920 = 2520？→ 3·200000·(1/1000 + 1/125) = 5400 → ux = 27/5400 = 0.005。
    // 转动各自独立：rz2 = 1.5·ux/H1 = 0.00075，rz3 = 1.5·ux/H2 = 0.0015（≠ rz2）。
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 10.0]).unwrap();
    m.add_node(3, &[0.0, 10.0]).unwrap();
    m.add_node(4, &[0.0, 15.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.fix_node(4, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 4.0, 2000.0, 100.0).unwrap();
    m.add_beam2d(3, 4, 4.0, 2000.0, 100.0).unwrap();
    m.rigid_link(RigidLinkKind::Bar, 2, 3).unwrap();
    assert_eq!(m.rigid_link_count(), 1);
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![27.0, 0.0, 0.0]).unwrap();
    m.run_static(BG, 1, 1.0).unwrap();

    let d2 = m.node_disp(2).unwrap();
    let d3 = m.node_disp(3).unwrap();
    assert_close(d2[0], 0.005, 1e-11, "ux2");
    assert_close(d3[0], 0.005, 1e-11, "ux3 = ux2");
    assert_close(d3[1], d2[1], 1e-12, "uy3 = uy2");
    assert_close(d2[1], 0.0, 1e-12, "uy2");
    // 竖直单元的符号约定：全局 +x 尖端荷载 → 局部 v 荷载为 −P；
    // 下柱（i = 固定端 1、j = 自由端 2）rz2 = −1.5·ux/H1 = −0.00075；上柱（i = 自由端 3、j = 固定端 4）
    // rz3 = +1.5·ux/H2 = +0.0015 → 两个转动各自独立、且都非零。
    assert_close(d2[2], -0.00075, 1e-11, "rz2");
    assert_close(d3[2], 0.0015, 1e-11, "rz3 (free, != rz2)");
    assert!(
        (d3[2] - d2[2]).abs() > 1e-4,
        "bar must NOT tie rotations: rz2 = {}, rz3 = {}",
        d2[2],
        d3[2]
    );
    // 反力平衡：ΣR = −ΣP = (−27, 0, 0)（x 向），对原点力矩 Σ(Rz + x·Ry − y·Rx) = −(−10·27) = +270
    let r = m.reactions();
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut mz = 0.0;
    let coords = [[0.0, 0.0], [0.0, 10.0], [0.0, 10.0], [0.0, 15.0]];
    for (i, c) in coords.iter().enumerate() {
        sx += r[i * 3];
        sy += r[i * 3 + 1];
        mz += r[i * 3 + 2] + c[0] * r[i * 3 + 1] - c[1] * r[i * 3];
    }
    assert_close(sx, -27.0, 1e-11, "ΣRx");
    assert_close(sy, 0.0, 1e-11, "ΣRy");
    assert_close(mz, 270.0, 1e-11, "ΣMz about origin");
}

#[test]
fn rigid_link_bar_2d_load_at_slave_transfers_to_master() {
    // 悬臂柱 1(0,0)–2(0,10)（固定旋转的从节点 3(5,10)）；bar 2 → 3。
    // 从节点 3 施加 (Fx, Fy) = (15, −6)：经约束传到主节点 2（平动相等）→
    //   ux2 = ux3 = P H³/(3EI) = 15·1000/600000 = 0.025；rz2 = P H²/(2EI) = 15·100/400000 = 0.00375（负号见下）；
    //   uy2 = uy3 = −6·H/(EA) = −6·10/8000 = −0.0075；rz3 = 0（固定，与 rz2 无关）。
    // 注意竖直悬臂的符号约定：全局 +x 尖端荷载 → 局部 v 荷载为 −P → rz2 = −P H²/(2EI) = −0.00375。
    let mut m = cantilever_2d();
    m.add_node(3, &[5.0, 10.0]).unwrap();
    m.fix_node(3, &[2]).unwrap(); // 仅固定 rz（bar 不约束转动 → 必须由支座稳定）
    m.rigid_link(RigidLinkKind::Bar, 2, 3).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![15.0, -6.0, 0.0]).unwrap();
    m.run_static(BG, 1, 1.0).unwrap();

    let d2 = m.node_disp(2).unwrap();
    let d3 = m.node_disp(3).unwrap();
    assert_close(d2[0], 0.025, 1e-11, "ux2");
    assert_close(d3[0], 0.025, 1e-11, "ux3 = ux2 (load at slave transferred)");
    assert_close(d2[1], -0.0075, 1e-11, "uy2");
    assert_close(d3[1], -0.0075, 1e-11, "uy3 = uy2");
    assert_close(d2[2], -0.00375, 1e-11, "rz2");
    assert_eq!(d3[2], 0.0, "rz3 fixed (not tied to master rotation)");
    // 反力：R3 = f_int3 − P3 = (0,0,0) − (15, −6, 0) = (−15, +6, 0)（从节点约束力 = −外载）
    //       R2 = f_int2（主节点约束传递）= (+15, −6, 0)；R1 = (−15, +6, 0)
    let r = m.reactions();
    assert_close(r[6], -15.0, 1e-11, "R3x");
    assert_close(r[7], 6.0, 1e-11, "R3y");
    assert_eq!(r[8], 0.0, "R3z (dof fixed, no reaction load)");
    assert_close(r[3], 15.0, 1e-11, "R2x (master)");
    assert_close(r[4], -6.0, 1e-11, "R2y (master)");
    assert_close(r[5], 0.0, 1e-11, "R2z (master)");
    assert_close(r[0], -15.0, 1e-11, "R1x (base)");
    assert_close(r[1], 6.0, 1e-11, "R1y (base)");
    // 平动合计：ΣFx = −15、ΣFy = +6（ΣR 的平动分量 = −ΣP）；对原点力矩：外载 (15, −6) 作用于 (5, 10)
    // → 外载力矩 = 5·(−6) − 10·15 = −180 → ΣMz = +180 = ΣRz + Σ(x·Ry − y·Rx)
    let coords = [[0.0, 0.0], [0.0, 10.0], [5.0, 10.0]];
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut mz = 0.0;
    for (i, c) in coords.iter().enumerate() {
        sx += r[i * 3];
        sy += r[i * 3 + 1];
        mz += r[i * 3 + 2] + c[0] * r[i * 3 + 1] - c[1] * r[i * 3];
    }
    assert_close(sx, -15.0, 1e-11, "ΣFx = −ΣPx");
    assert_close(sy, 6.0, 1e-11, "ΣFy = −ΣPy");
    assert_close(mz, 180.0, 1e-10, "ΣMz about origin = +180");
}

#[test]
fn rigid_link_bar_3d_translations_tied_rotations_free() {
    // 3D 悬臂柱 1(0,0,0)–2(0,0,4)；从节点 3(2, 1.5, 4) 仅固定转动（[3,4,5]）；bar 2 → 3。
    // 从节点施加 (Fx, Fy, Fz) = (3, −5, 8)：与「无约束模型、同一荷载作用于主节点 2」逐分量一致；
    // 从节点平动 = 主节点平动；从节点转动 = 0（固定）而主节点转动 ≠ 0 → bar 不约束转动。
    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0, H3D]).unwrap();
    m.add_node(3, &[2.0, 1.5, H3D]).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.fix_node(3, &[3, 4, 5]).unwrap();
    add_column_3d(&mut m, 1, 2);
    m.rigid_link(RigidLinkKind::Bar, 2, 3).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![3.0, -5.0, 8.0, 0.0, 0.0, 0.0])
        .unwrap();
    m.run_static(BG, 1, 1.0).unwrap();

    let mut free = Session::new(3, 6).unwrap();
    free.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    free.add_node(2, &[0.0, 0.0, H3D]).unwrap();
    free.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    add_column_3d(&mut free, 1, 2);
    let p = free.plain_pattern();
    free.nodal_load(p, 2, vec![3.0, -5.0, 8.0, 0.0, 0.0, 0.0])
        .unwrap();
    free.run_static(BG, 1, 1.0).unwrap();

    let d2 = m.node_disp(2).unwrap();
    let d3 = m.node_disp(3).unwrap();
    let df = free.node_disp(2).unwrap();
    for k in 0..3 {
        assert_close(
            d3[k],
            d2[k],
            1e-12,
            &format!("bar3d u{}: slave == master", k + 1),
        );
        assert_close(
            d2[k],
            df[k],
            1e-11,
            &format!("bar3d u{} vs free model", k + 1),
        );
    }
    for k in 3..6 {
        assert_eq!(d3[k], 0.0, "bar3d: slave rotation {k} fixed (free)");
    }
    // 主节点转动（rx / ry，来自 Fx / Fy 的弯曲）非零；rz（扭转）为 0（荷载通过柱轴、无扭矩）
    assert!(
        d2[3].abs() > 1e-9,
        "bar3d: master rx must be nonzero: {}",
        d2[3]
    );
    assert!(
        d2[4].abs() > 1e-9,
        "bar3d: master ry must be nonzero: {}",
        d2[4]
    );
    assert_close(d2[5], 0.0, 1e-12, "bar3d: master rz (no torsion)");
    // 反力平衡：ΣF = −ΣP；对原点的力矩 Σ(Rm + x × Rf) = −(x_load × P)
    let r = m.reactions();
    let coords = [[0.0, 0.0, 0.0], [0.0, 0.0, H3D], [2.0, 1.5, H3D]];
    let mut sf = [0.0f64; 3];
    let mut sm = [0.0f64; 3];
    for (i, c) in coords.iter().enumerate() {
        let f = [r[i * 6], r[i * 6 + 1], r[i * 6 + 2]];
        for k in 0..3 {
            sf[k] += f[k];
        }
        let rm = [
            r[i * 6 + 3] + c[1] * f[2] - c[2] * f[1],
            r[i * 6 + 4] + c[2] * f[0] - c[0] * f[2],
            r[i * 6 + 5] + c[0] * f[1] - c[1] * f[0],
        ];
        for k in 0..3 {
            sm[k] += rm[k];
        }
    }
    let want_f = [-3.0, 5.0, -8.0];
    // 外载 (3, −5, 8) 作用于 (2, 1.5, 4) → 力矩 = r × F = (32, −4, −14.5) → ΣM = −(32, −4, −14.5)
    let want_m = [-32.0, 4.0, 14.5];
    for k in 0..3 {
        assert_close(sf[k], want_f[k], 1e-11, &format!("ΣF[{k}]"));
        assert_close(sm[k], want_m[k], 1e-10, &format!("ΣM[{k}] about origin"));
    }
}

// ---------------------------------------------------------------------------
// 4. rigidLink("beam")
// ---------------------------------------------------------------------------

#[test]
fn rigid_link_beam_2d_eccentric_lever_arm_matches_analytic() {
    // 竖向悬臂 1(0,0)–2(0,10)（EA = 8000, EI = 200000）；从节点 3 在主节点 2 的偏移 (e = 2, e2 = 1)
    // 处（3 = (2, 11)，无单元）；rigidLink("beam", 2 → 3)；F = (Fx, Fy) = (10, 0) 作用于从节点 3。
    //
    // 等效荷载（主节点 2）：Fx = 10、Mz = Δx·Fy − Δy·Fx = −e2·P = −10。
    // 竖直悬臂（局部 v 荷载 = −Fx）：ux2 = +P H³/(3EI) + (−M)H²/(2EI)？按局部公式展开：
    //   ux2 = P H³/(3EI) − M H²/(2EI)（M = −10 → +10·100/400000 = +0.0025）→ 0.0166667 + 0.0025 = 0.0191667
    //   rz2 = −P H²/(2EI) + M H/EI = −0.0025 − 0.0005 = −0.003
    // 刚梁运动学：ux3 = ux2 − Δy·rz2 = 0.0191667 + 0.003 = 0.0221667；
    //             uy3 = uy2 + Δx·rz2 = 0 + 2·(−0.003) = −0.006；rz3 = rz2 = −0.003。
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, H2D]).unwrap();
    m.add_node(3, &[2.0, H2D + 1.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 4.0, 2000.0, 100.0).unwrap();
    m.rigid_link(RigidLinkKind::Beam, 2, 3).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![10.0, 0.0, 0.0]).unwrap();
    m.run_static(BG, 1, 1.0).unwrap();

    let d2 = m.node_disp(2).unwrap();
    let d3 = m.node_disp(3).unwrap();
    let p_load = 10.0_f64;
    let e = 2.0_f64;
    let e2 = 1.0_f64;
    let ux2 = p_load * H2D.powi(3) / (3.0 * EI2D) + e2 * p_load * H2D.powi(2) / (2.0 * EI2D);
    let rz2 = -p_load * H2D.powi(2) / (2.0 * EI2D) - e2 * p_load * H2D / EI2D;
    assert_close(d2[0], ux2, 1e-10, "ux2");
    assert_close(d2[1], 0.0, 1e-12, "uy2");
    assert_close(d2[2], rz2, 1e-10, "rz2");
    assert_close(d3[0], ux2 - e2 * rz2, 1e-10, "ux3 = ux2 − Δy·rz2");
    assert_close(d3[1], 0.0 + e * rz2, 1e-10, "uy3 = uy2 + Δx·rz2");
    assert_close(d3[2], rz2, 1e-12, "rz3 = rz2");
    // 杠杆项显著（uy3 = −0.006 ≠ uy2 = 0）
    assert!(
        d3[1].abs() > 1e-3,
        "lever arm term must be visible: uy3 = {}",
        d3[1]
    );
    // 反力：从节点 R3 = −P3 = (−10, 0, 0)；ΣR = (−10, 0, 0)
    let r = m.reactions();
    assert_close(r[6], -10.0, 1e-11, "R3x");
    assert_close(r[7], 0.0, 1e-12, "R3y");
    assert_close(r[8], 0.0, 1e-12, "R3z");
    let sx: f64 = (0..3).map(|i| r[i * 3]).sum();
    let sy: f64 = (0..3).map(|i| r[i * 3 + 1]).sum();
    let sz: f64 = (0..3).map(|i| r[i * 3 + 2]).sum();
    let coords = [[0.0, 0.0], [0.0, H2D], [2.0, H2D + 1.0]];
    let mut mz = sz;
    for (i, c) in coords.iter().enumerate() {
        mz += c[0] * r[i * 3 + 1] - c[1] * r[i * 3];
    }
    assert_close(sx, -10.0, 1e-11, "ΣRx");
    assert_close(sy, 0.0, 1e-12, "ΣRy");
    // 外载 (10, 0) 作用在 (2, 11) → 对原点力矩 −11·10 = −110 → ΣMz = +110
    assert_close(mz, 110.0, 1e-10, "ΣMz about origin");
}

#[test]
fn rigid_link_beam_2d_rz_tied_and_chain_matches_single_offset() {
    // 链：beam 2 → 3（偏移 (a1, b1)）与 beam 3 → 4（偏移 (a2, b2)）→ 与单条 beam 2 → 4（偏移 a1+a2, b1+b2）
    // 的平动/转动逐分量一致（resolve 递归展开）；rz4 = rz3 = rz2。
    let build = |chain: bool| -> Session {
        let mut m = Session::new(2, 3).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[0.0, H2D]).unwrap();
        m.add_node(4, &[3.0, H2D + 2.0]).unwrap();
        m.fix_node(1, &[0, 1, 2]).unwrap();
        m.add_beam2d(1, 2, 4.0, 2000.0, 100.0).unwrap();
        if chain {
            m.add_node(3, &[1.5, H2D + 0.5]).unwrap();
            m.rigid_link(RigidLinkKind::Beam, 2, 3).unwrap();
            m.rigid_link(RigidLinkKind::Beam, 3, 4).unwrap();
        } else {
            m.rigid_link(RigidLinkKind::Beam, 2, 4).unwrap();
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 4, vec![7.0, -3.0, 2.0]).unwrap();
        m.run_static(BG, 1, 1.0).unwrap();
        m
    };
    let ch = build(true);
    let single = build(false);
    let d2 = ch.node_disp(2).unwrap();
    let d3 = ch.node_disp(3).unwrap();
    let d4 = ch.node_disp(4).unwrap();
    // 链式刚体运动学：d3 = d2 + θ2 × Δ23；d4 = d3 + θ3 × Δ34 = d2 + θ2 × (Δ23 + Δ34)
    let dz = |th: f64, dx: f64, dy: f64| -> (f64, f64) { (-dy * th, dx * th) };
    let (ux3, uy3) = dz(d2[2], 1.5, 0.5);
    assert_close(d3[0], d2[0] + ux3, 1e-10, "chain ux3 = ux2 − Δy·rz2");
    assert_close(d3[1], d2[1] + uy3, 1e-10, "chain uy3 = uy2 + Δx·rz2");
    assert_close(d3[2], d2[2], 1e-12, "chain rz3 = rz2");
    let (ux4, uy4) = dz(d2[2], 1.5 + 1.5, 0.5 + 1.5);
    assert_close(d4[0], d2[0] + ux4, 1e-10, "chain ux4 = ux2 − (ΣΔy)·rz2");
    assert_close(d4[1], d2[1] + uy4, 1e-10, "chain uy4 = uy2 + (ΣΔx)·rz2");
    assert_close(d4[2], d2[2], 1e-12, "chain rz4 = rz2");
    // 与单条 offset = 累积偏移的模型逐分量一致
    let ds = single.node_disp(4).unwrap();
    for k in 0..3 {
        assert_close(d4[k], ds[k], 1e-11, &format!("chain vs single d4[{k}]"));
    }
    assert!(d4[2].abs() > 1e-6, "rz must be nonzero: {}", d4[2]);
}

#[test]
fn rigid_link_beam_3d_rigid_body_kinematics_matches() {
    // 3D 悬臂柱 1(0,0,0)–2(0,0,4)；从节点 3 = 主节点 2 + Δ = (a, b, c) = (1.2, −0.8, 0.6)；
    // rigidLink("beam", 2 → 3)；6 分量荷载 F = (3, −4, 5)、M = (1.5, −2.5, 0.75) 作用于从节点 3。
    // 检验：① 刚体运动学 u3 = u2 + θ2 × Δ、θ3 = θ2（精确到求解器精度）；
    //       ② 主节点 2 位移 == 无约束模型在主节点 2 施加静力等效荷载 (F, M + Δ × F) 的位移；
    //       ③ 反力平衡 ΣR = −ΣP（含力矩）。
    let delta = [1.2_f64, -0.8, 0.6];
    let load = [3.0_f64, -4.0, 5.0, 1.5, -2.5, 0.75];
    let r = [
        0.0 + delta[1] * load[2] - delta[2] * load[1],
        0.0 + delta[2] * load[0] - delta[0] * load[2],
        0.0 + delta[0] * load[1] - delta[1] * load[0],
    ];
    let equiv = [
        load[0],
        load[1],
        load[2],
        load[3] + r[0],
        load[4] + r[1],
        load[5] + r[2],
    ];

    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0, H3D]).unwrap();
    m.add_node(3, &[delta[0], delta[1], H3D + delta[2]])
        .unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    add_column_3d(&mut m, 1, 2);
    m.rigid_link(RigidLinkKind::Beam, 2, 3).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, load.to_vec()).unwrap();
    m.run_static(BG, 1, 1.0).unwrap();

    let mut free = Session::new(3, 6).unwrap();
    free.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    free.add_node(2, &[0.0, 0.0, H3D]).unwrap();
    free.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    add_column_3d(&mut free, 1, 2);
    let p = free.plain_pattern();
    free.nodal_load(p, 2, equiv.to_vec()).unwrap();
    free.run_static(BG, 1, 1.0).unwrap();

    let d2 = m.node_disp(2).unwrap();
    let d3 = m.node_disp(3).unwrap();
    let df = free.node_disp(2).unwrap();
    // ① 刚体运动学：u3 = u2 + θ × Δ；θ3 = θ2
    let cross = [
        d2[4] * delta[2] - d2[5] * delta[1],
        d2[5] * delta[0] - d2[3] * delta[2],
        d2[3] * delta[1] - d2[4] * delta[0],
    ];
    for k in 0..3 {
        assert_close(
            d3[k],
            d2[k] + cross[k],
            1e-10,
            &format!("3D beam u{} = u_m + (θ × Δ){}", k + 1, k + 1),
        );
        assert!(
            cross[k].abs() > 1e-6,
            "lever term component {k} must be nonzero: {}",
            cross[k]
        );
    }
    for k in 3..6 {
        assert_close(
            d3[k],
            d2[k],
            1e-12,
            &format!("3D beam θ{}_s = θ{}_m", k - 2, k - 2),
        );
        assert!(
            d2[k].abs() > 1e-7,
            "master rotation {} nonzero: {}",
            k,
            d2[k]
        );
    }
    // ② 与静力等效荷载的无约束模型一致
    for k in 0..6 {
        assert_close(
            d2[k],
            df[k],
            1e-11,
            &format!("3D beam equivalent-load d2[{k}]"),
        );
    }
    // ③ 反力平衡（力 + 对原点力矩）
    let rv = m.reactions();
    let coords = [
        [0.0, 0.0, 0.0],
        [0.0, 0.0, H3D],
        [delta[0], delta[1], H3D + delta[2]],
    ];
    let mut sf = [0.0f64; 3];
    let mut sm = [0.0f64; 3];
    for (i, c) in coords.iter().enumerate() {
        let f = [rv[i * 6], rv[i * 6 + 1], rv[i * 6 + 2]];
        for k in 0..3 {
            sf[k] += f[k];
        }
        let rm = [
            rv[i * 6 + 3] + c[1] * f[2] - c[2] * f[1],
            rv[i * 6 + 4] + c[2] * f[0] - c[0] * f[2],
            rv[i * 6 + 5] + c[0] * f[1] - c[1] * f[0],
        ];
        for k in 0..3 {
            sm[k] += rm[k];
        }
    }
    let c3 = [delta[0], delta[1], H3D + delta[2]];
    let want_m = [
        -(load[3] + c3[1] * load[2] - c3[2] * load[1]),
        -(load[4] + c3[2] * load[0] - c3[0] * load[2]),
        -(load[5] + c3[0] * load[1] - c3[1] * load[0]),
    ];
    for k in 0..3 {
        assert_close(sf[k], -load[k], 1e-11, &format!("ΣF[{k}]"));
        assert_close(sm[k], want_m[k], 1e-10, &format!("ΣM[{k}] about origin"));
    }
}

// ---------------------------------------------------------------------------
// 5. 校验 / 错误
// ---------------------------------------------------------------------------

#[test]
fn equal_dof_creation_validation_errors() {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 10.0]).unwrap();
    m.add_node(3, &[0.0, 20.0]).unwrap();
    let before = m.domain.stamp;
    let ok = |m: &Session, code: &str, needle: &str, e: FeaError| {
        assert_eq!(e.code(), code, "unexpected error: {e}");
        assert!(
            e.to_string().contains(needle),
            "error {e:?} should contain {needle:?}"
        );
        assert_eq!(m.equal_dof_count(), 0, "failed call must not change state");
        assert_eq!(m.domain.stamp, before, "failed call must not bump stamp");
    };
    // 节点不存在（badArgs，消息含 tag）
    let e = m.equal_dof(99, 2, &[0]).unwrap_err();
    ok(&m, "badArgs", "99", e);
    let e = m.equal_dof(1, 99, &[0]).unwrap_err();
    ok(&m, "badArgs", "99", e);
    // 自约束
    let e = m.equal_dof(2, 2, &[0]).unwrap_err();
    ok(&m, "badArgs", "self", e);
    // 空 dofs
    let e = m.equal_dof(1, 2, &[]).unwrap_err();
    ok(&m, "badArgs", "at least one dof", e);
    // dof 越界（ndf = 3 → 合法 0..=2）
    let e = m.equal_dof(1, 2, &[3]).unwrap_err();
    ok(&m, "badArgs", "out of range", e);
    let e = m.equal_dof(1, 2, &[0, 7]).unwrap_err();
    ok(&m, "badArgs", "out of range", e);
    // 同一调用内重复 dof
    let e = m.equal_dof(1, 2, &[1, 1]).unwrap_err();
    ok(&m, "badArgs", "duplicate", e);
    // 合法：dofs 可乱序（按调用顺序保存）
    m.equal_dof(1, 2, &[2, 0]).unwrap();
    assert_eq!(m.equal_dof_count(), 1);
    assert_eq!(m.domain.equal_dofs[0].dofs, vec![2usize, 0]);
    assert_eq!(m.domain.equal_dofs[0].master, 1);
    assert_eq!(m.domain.equal_dofs[0].slave, 2);

    // 冲突：同一从 dof 重复约束（equalDOF + equalDOF：从节点 2 dof 0 已被占）
    let e = m.equal_dof(3, 2, &[0]).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    assert_eq!(m.equal_dof_count(), 1, "failed call must not change state");
    // 同一从节点不同 dof 合法（dof 1 尚未占用）
    m.equal_dof(3, 2, &[1]).unwrap();
    assert_eq!(m.equal_dof_count(), 2);
    assert_eq!(m.domain.constrained_slave_dofs(2), vec![0, 1, 2]);
    // rigidLink("bar") 需要从节点平动 dof 0/1 → 与既有 equalDOF 冲突
    let e = m.rigid_link(RigidLinkKind::Bar, 3, 2).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    assert_eq!(m.rigid_link_count(), 0, "failed call must not change state");

    // 从节点 3：bar 合法（占平动 0,1）→ 之后 equalDOF 到 dof 0 冲突；dof 2（rz）仍可绑
    m.rigid_link(RigidLinkKind::Bar, 1, 3).unwrap();
    assert_eq!(m.rigid_link_count(), 1);
    assert_eq!(m.domain.rigid_links[0].kind, RigidLinkKind::Bar);
    assert_eq!(m.domain.constrained_slave_dofs(3), vec![0, 1]);
    let e = m.equal_dof(1, 3, &[0]).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    m.equal_dof(1, 3, &[2]).unwrap();
    assert_eq!(m.domain.constrained_slave_dofs(3), vec![0, 1, 2]);
    // 同一从节点再 rigidLink（bar 的平动已占）→ 冲突
    let e = m.rigid_link(RigidLinkKind::Bar, 3, 3).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("self"), "{e}");
    let e = m.rigid_link(RigidLinkKind::Beam, 1, 3).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    // 节点不存在（rigidLink）→ badArgs 消息含 tag
    let e = m.rigid_link(RigidLinkKind::Bar, 77, 3).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("77"), "{e}");
    let e = m.rigid_link(RigidLinkKind::Beam, 1, 88).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("88"), "{e}");
    // 主节点不受约束限制：节点 1 已是主节点，仍可作为另一条约束的从节点（dof 未占）
    let before = m.equal_dof_count();
    m.equal_dof(3, 1, &[0]).unwrap();
    assert_eq!(m.equal_dof_count(), before + 1);
    assert!(m.domain.constrained_slave_dofs(1).contains(&0));
}

#[test]
fn rigid_link_beam_requires_rotational_dofs() {
    // ndf = 2（2D 连续体，无转动）→ beam badArgs（消息含 beam / ndf），bar 合法
    let mut m2 = Session::new(2, 2).unwrap();
    m2.add_node(1, &[0.0, 0.0]).unwrap();
    m2.add_node(2, &[1.0, 0.0]).unwrap();
    let e = m2.rigid_link(RigidLinkKind::Beam, 1, 2).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("rotational"), "{e}");
    assert!(e.to_string().contains("ndf=2"), "{e}");
    assert_eq!(m2.rigid_link_count(), 0);
    m2.rigid_link(RigidLinkKind::Bar, 1, 2).unwrap();
    assert_eq!(m2.rigid_link_count(), 1);
    assert_eq!(m2.domain.rigid_links[0].kind, RigidLinkKind::Bar);
    // bar 在 ndf=2 下约束从节点全部平动 (ux,uy) → 同从节点再加 equalDOF 冲突
    assert_eq!(m2.domain.constrained_slave_dofs(2), vec![0, 1]);
    let e = m2.equal_dof(1, 2, &[1]).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");

    // ndf = 1 / ndm = 3, ndf = 3 / (3,4) 等组合 → beam badArgs
    for (ndm, ndf) in [(1usize, 1usize), (3, 3), (2, 6), (3, 5), (2, 4)] {
        let mut m = Session::new(ndm, ndf).unwrap();
        let c1 = vec![0.0; ndm];
        let mut c2 = vec![0.0; ndm];
        c2[0] = 1.0;
        m.add_node(1, &c1).unwrap();
        m.add_node(2, &c2).unwrap();
        let e = m.rigid_link(RigidLinkKind::Beam, 1, 2).unwrap_err();
        assert_eq!(e.code(), "badArgs", "ndm={ndm} ndf={ndf}: {e}");
        assert!(e.to_string().contains("beam"), "{e}");
        // bar 对这些组合仍合法（只约束平动 min(ndm, ndf) 个）
        m.rigid_link(RigidLinkKind::Bar, 1, 2).unwrap();
        let want: Vec<usize> = (0..ndm.min(ndf)).collect();
        assert_eq!(
            m.domain.constrained_slave_dofs(2),
            want,
            "bar slave dofs (ndm={ndm}, ndf={ndf})"
        );
    }
    // 3D (3,6) 与 2D (2,3) 的 beam 合法
    let mut m3 = Session::new(3, 6).unwrap();
    m3.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m3.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
    m3.rigid_link(RigidLinkKind::Beam, 1, 2).unwrap();
    assert_eq!(m3.domain.constrained_slave_dofs(2), vec![0, 1, 2, 3, 4, 5]);
    let mut m2b = Session::new(2, 3).unwrap();
    m2b.add_node(1, &[0.0, 0.0]).unwrap();
    m2b.add_node(2, &[1.0, 0.0]).unwrap();
    m2b.rigid_link(RigidLinkKind::Beam, 1, 2).unwrap();
    assert_eq!(m2b.domain.constrained_slave_dofs(2), vec![0, 1, 2]);
}

#[test]
fn constraint_conflicts_with_diaphragm_and_fixed_slave_dof() {
    // 3D shell 模型：隔板从 dof（axis 2 → ux,uy,rz = 0,1,5）与 equalDOF / rigidLink 的冲突（双向）
    let build = || -> Session {
        let mut m = Session::new(3, 6).unwrap();
        m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
        m.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
        m.add_node(3, &[1.0, 1.0, 0.0]).unwrap();
        m
    };
    // 1) 先 equalDOF（从节点 3 dof 1）再隔板（slave 3，axis 2 约束 0,1,5）→ 冲突 badArgs
    let mut a = build();
    a.equal_dof(1, 3, &[1]).unwrap();
    let e = a.rigid_diaphragm(3, 2, &[3]).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    assert_eq!(
        a.domain.diaphragms.len(),
        0,
        "failed diaphragm must not be added"
    );
    // 2) 先隔板（slave 3）再 equalDOF（从节点 3 dof 0）→ 冲突
    let mut b = build();
    b.rigid_diaphragm(3, 2, &[3]).unwrap();
    let e = b.equal_dof(1, 3, &[0]).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    // 隔板（axis 2）未占的 dof 3（rx）可被 equalDOF
    b.equal_dof(1, 3, &[3]).unwrap();
    // 3) 先 rigidLink(bar)（从节点 3 平动 0,1,2）再隔板（axis 2 含 0,1）→ 冲突；axis 0 含 1,2 → 冲突
    let mut c = build();
    c.rigid_link(RigidLinkKind::Bar, 1, 3).unwrap();
    for dir in [1usize, 2, 3] {
        let e = c.rigid_diaphragm(dir, 2, &[3]).unwrap_err();
        assert_eq!(e.code(), "badArgs", "dir {dir}: {e}");
        assert!(
            e.to_string().contains("already constrained"),
            "dir {dir}: {e}"
        );
    }
    // 4) 先隔板再 rigidLink → 冲突
    let mut d = build();
    d.rigid_diaphragm(3, 2, &[3]).unwrap();
    let e = d.rigid_link(RigidLinkKind::Bar, 1, 3).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    let e = d.rigid_link(RigidLinkKind::Beam, 1, 3).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");

    // 5) 从节点被约束的 dof 已固定 → 求解期 badArgs（与隔板一致）
    let mut m = cantilever_2d();
    m.add_node(3, &[1.0, 10.0]).unwrap();
    m.fix_node(3, &[0]).unwrap(); // 从节点 ux 固定
    m.equal_dof(2, 3, &[0]).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![0.0, 0.0, 1.0]).unwrap();
    let e = m.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("fixed"), "{e}");

    let mut mb = cantilever_2d();
    mb.add_node(3, &[1.0, 10.0]).unwrap();
    mb.fix_node(3, &[2]).unwrap(); // 从节点 rz 固定（beam 约束全部 dof）
    mb.rigid_link(RigidLinkKind::Beam, 2, 3).unwrap();
    let p = mb.plain_pattern();
    mb.nodal_load(p, 2, vec![1.0, 0.0, 0.0]).unwrap();
    let e = mb.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("fixed"), "{e}");

    // 6) 主节点 dof 固定但不在从约束内 → 正常（主 dof 固定 → 从 dof 约束为 0，见 equal_dof 测试）
}

// ---------------------------------------------------------------------------
// 6. 不支持路径 / 隔板回归
// ---------------------------------------------------------------------------

fn build_tied_truss_2d() -> Session {
    // 2D 三杆桁架（ndm=2, ndf=2），含 units: 节点 4 与 3 用 equalDOF 绑定
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[4.0, 0.0]).unwrap();
    m.add_node(3, &[2.0, 3.0]).unwrap();
    m.add_node(4, &[2.0, 3.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[0, 1]).unwrap();
    for (i, j) in [(1, 3), (2, 3), (1, 4), (2, 4)] {
        m.add_truss(i, j, 1.0, Box::new(Elastic::new(1000.0).unwrap()))
            .unwrap();
    }
    m.equal_dof(3, 4, &[0, 1]).unwrap();
    m
}

#[test]
fn constraints_are_unsupported_in_transient_eigen_modal_damping_and_response_spectrum() {
    // transient：5 种积分器 run(0) / run(1) 一致 → unimplemented（消息含 rigidDiaphragm 系列的约束名）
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
            let mut m = build_tied_truss_2d();
            m.set_node_mass(3, &[1.0, 1.0]).unwrap();
            let e = m
                .run_transient_integrator(BG, steps, 0.01, integ, Algorithm::Linear)
                .unwrap_err();
            assert_eq!(e.code(), "unimplemented", "{label} run({steps}): {e}");
            assert!(
                e.to_string().contains("rigidDiaphragm")
                    && e.to_string().contains("equalDOF")
                    && e.to_string().contains("rigidLink"),
                "{label} run({steps}): {e}"
            );
        }
    }
    // 同一构型对 rigidLink 也生效（bar）
    {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[4.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1]).unwrap();
        m.add_truss(1, 2, 1.0, Box::new(Elastic::new(1000.0).unwrap()))
            .unwrap();
        m.set_node_mass(2, &[1.0, 1.0]).unwrap();
        m.rigid_link(RigidLinkKind::Bar, 1, 2).unwrap();
        let e = m
            .run_transient_integrator(
                BG,
                0,
                0.01,
                TransientIntegrator::Newmark(Newmark::default()),
                Algorithm::Linear,
            )
            .unwrap_err();
        assert_eq!(e.code(), "unimplemented", "{e}");
    }
    // eigen / modalDamping / responseSpectrum → unimplemented（隔板同语义）
    let mut e1 = build_tied_truss_2d();
    let err = e1.eigen(1).unwrap_err();
    assert_eq!(err.code(), "unimplemented", "{err}");
    assert!(err.to_string().contains("equalDOF"), "{err}");
    let err = e1.set_modal_damping(&[(0, 0.05)]).unwrap_err();
    assert_eq!(err.code(), "unimplemented", "{err}");
    assert!(err.to_string().contains("equalDOF"), "{err}");
    let opts = ResponseSpectrumOptions {
        spectrum: vec![(0.0, 1.0), (1.0, 1.0)],
        direction: 0,
        num_modes: None,
        combine: None,
        damping: None,
    };
    let err = e1.response_spectrum(&opts).unwrap_err();
    assert_eq!(err.code(), "unimplemented", "{err}");
    assert!(err.to_string().contains("equalDOF"), "{err}");

    // DisplacementControl / ArcLength 遇约束 → unimplemented（与隔板同集合）
    let mut d = build_tied_truss_2d();
    let p = d.plain_pattern();
    d.nodal_load(p, 3, vec![1.0, 0.0]).unwrap();
    let e = d
        .run_with(
            BG,
            1,
            Integrator::DisplacementControl {
                node: 3,
                dof: 0,
                step: 0.01,
            },
            newton(),
        )
        .unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert!(e.to_string().contains("DisplacementControl"), "{e}");
    let mut a = build_tied_truss_2d();
    let p = a.plain_pattern();
    a.nodal_load(p, 3, vec![1.0, 0.0]).unwrap();
    let e = a
        .run_with(BG, 1, Integrator::ArcLength { step: 0.01 }, newton())
        .unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert!(e.to_string().contains("ArcLength"), "{e}");
    // 约束模型本身在 LoadControl 下可正常求解（对照，证明上面不是模型错误）
    let mut ok = build_tied_truss_2d();
    let p = ok.plain_pattern();
    ok.nodal_load(p, 3, vec![1.0, 0.0]).unwrap();
    ok.run_with(BG, 1, Integrator::LoadControl { step: 1.0 }, newton())
        .unwrap();
    let d3 = ok.node_disp(3).unwrap();
    let d4 = ok.node_disp(4).unwrap();
    assert_eq!(d3, d4, "equalDOF [ux,uy]: node 4 == node 3");
    assert!(d3[0].abs() > 1e-6, "node 3 must move: {d3:?}");
}

#[test]
fn rigid_diaphragm_behaviour_unchanged_with_constraints_present() {
    // 隔板回归 + 混合：4 节点壳板（节点 1、2 全固），隔板 dir=3 主节点 3 ← 从节点 4（约束 ux,uy,rz）；
    // 变体 B 另加 equalDOF(1 ← 3, dof 5 = rz)：主节点 1 固定 → 节点 3 的 rz = 0（隔板从节点 4 的 rz 随之 = 0）。
    let run = |tied_rz: bool| -> Session {
        let mut m = Session::new(3, 6).unwrap();
        for (i, c) in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
        .into_iter()
        .enumerate()
        {
            m.add_node((i + 1) as i32, &c).unwrap();
        }
        let sec = feajs_api::ElasticMembranePlateSection::new(1000.0, 0.3, 0.1).unwrap();
        m.add_shell_mitc4([1, 2, 3, 4], sec).unwrap();
        m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
        m.fix_node(2, &[0, 1, 2, 3, 4, 5]).unwrap();
        m.rigid_diaphragm(3, 3, &[4]).unwrap();
        if tied_rz {
            m.equal_dof(1, 3, &[5]).unwrap();
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 3, vec![0.0, 0.0, 0.4, 0.0, 0.0, 0.0])
            .unwrap();
        m.nodal_load(p, 4, vec![0.2, 0.1, 0.3, 0.0, 0.0, 0.0])
            .unwrap();
        m.run_static(BG, 1, 1.0).unwrap();
        m
    };
    let base = run(false);
    let both = run(true);
    // 隔板运动学（两种模型均满足）：节点 4 的 ux,uy 与 rz 按主节点 3 的刚体运动学确定
    for (label, m) in [("diaphragm only", &base), ("diaphragm + equalDOF", &both)] {
        let d3 = m.node_disp(3).unwrap();
        let d4 = m.node_disp(4).unwrap();
        let dx = -1.0_f64; // x4 − x3 = 0 − 1
        let dy = 0.0_f64; // y4 − y3 = 1 − 1
        assert_close(d4[0], d3[0] - dy * d3[5], 1e-11, &format!("{label}: ux4"));
        assert_close(d4[1], d3[1] + dx * d3[5], 1e-11, &format!("{label}: uy4"));
        assert_close(d4[5], d3[5], 1e-12, &format!("{label}: rz4 = rz3"));
    }
    // 基础模型 rz3 ≠ 0；加入 equalDOF 到固定主节点后 rz3 = rz4 = 0
    assert!(
        base.node_disp(3).unwrap()[5].abs() > 1e-9,
        "diaphragm-only rz3 must be nonzero: {}",
        base.node_disp(3).unwrap()[5]
    );
    assert_eq!(
        both.node_disp(3).unwrap()[5],
        0.0,
        "equalDOF to fixed master dof → rz3 = 0"
    );
    assert_eq!(
        both.node_disp(4).unwrap()[5],
        0.0,
        "diaphragm slave rz follows master (= 0)"
    );
    assert_eq!(both.equal_dof_count(), 1);
    // 仅隔板模型其它位移不变：uz4 = uz3、ux4/uy4 由隔板关系确定（已断言）；反力合计平衡外载
    let r = base.reactions();
    let sum_z: f64 = (0..4).map(|i| r[i * 6 + 2]).sum();
    assert_close(sum_z, -0.7, 1e-11, "ΣRz = −ΣPz");
    let sum_z_b: f64 = (0..4).map(|i| both.reactions()[i * 6 + 2]).sum();
    assert_close(sum_z_b, -0.7, 1e-11, "ΣRz (with equalDOF)");
}

// ---------------------------------------------------------------------------
// 7. 快照（JSON / 二进制）：往返、续算、旧快照、畸形
// ---------------------------------------------------------------------------

/// 混合约束模型（2D, ndm=2, ndf=3）：
/// - 分量 A：竖柱 1(0,0)–2(0,10)（固支）–4(0,20)；beam 从节点 3(2,11)（rigidLink beam 2 → 3）；
///   bar 从节点 5(0,21)（rigidLink bar 4 → 5，rz 固定）；equalDOF(2 ← 4, dof 0)（ux4 = ux2）；
/// - 分量 B：竖柱 7(5,0)（固支）–6(5,10)；equalDOF(7 ← 6, dof 0)（主节点固定 → ux6 = 0）。
fn build_mixed_constraints() -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, H2D]).unwrap();
    m.add_node(3, &[2.0, H2D + 1.0]).unwrap();
    m.add_node(4, &[0.0, 2.0 * H2D]).unwrap();
    m.add_node(5, &[0.0, 2.0 * H2D + 1.0]).unwrap();
    m.add_node(6, &[5.0, H2D]).unwrap();
    m.add_node(7, &[5.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.fix_node(5, &[2]).unwrap();
    m.fix_node(7, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 4.0, 2000.0, 100.0).unwrap();
    m.add_beam2d(2, 4, 4.0, 2000.0, 100.0).unwrap();
    m.add_beam2d(7, 6, 4.0, 2000.0, 100.0).unwrap();
    m.rigid_link(RigidLinkKind::Beam, 2, 3).unwrap();
    m.rigid_link(RigidLinkKind::Bar, 4, 5).unwrap();
    m.equal_dof(2, 4, &[0]).unwrap();
    m.equal_dof(7, 6, &[0]).unwrap();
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
fn constraints_snapshot_json_binary_roundtrip_and_bytes() {
    let mut m = build_mixed_constraints();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![5.0, -2.0, 1.0]).unwrap();
    m.nodal_load(p, 4, vec![2.0, 0.0, 0.0]).unwrap();
    m.run_with(BG, 2, Integrator::LoadControl { step: 0.5 }, newton())
        .unwrap();
    assert_eq!(m.equal_dof_count(), 2);
    assert_eq!(m.rigid_link_count(), 2);

    // JSON 字段：equalDofs / rigidLinks 结构
    let v = json_of(&m);
    assert_eq!(
        v["equalDofs"],
        serde_json::json!([
            { "master": 2, "slave": 4, "dofs": [0] },
            { "master": 7, "slave": 6, "dofs": [0] }
        ])
    );
    assert_eq!(
        v["rigidLinks"],
        serde_json::json!([
            { "type": "beam", "master": 2, "slave": 3 },
            { "type": "bar", "master": 4, "slave": 5 }
        ])
    );

    // JSON 往返逐字节 + 恢复后状态一致
    let text = m.to_json_string().unwrap();
    let back = Session::from_json_str(&text).unwrap();
    assert_eq!(back.to_json_string().unwrap(), text, "JSON roundtrip bytes");
    assert_eq!(back.equal_dof_count(), 2);
    assert_eq!(back.rigid_link_count(), 2);
    assert_eq!(back.domain.equal_dofs, m.domain.equal_dofs);
    assert_eq!(back.domain.rigid_links, m.domain.rigid_links);
    assert_eq!(back.reactions(), m.reactions(), "restored reactions");
    for tag in 1..=7 {
        assert_eq!(
            back.node_disp(tag).unwrap(),
            m.node_disp(tag).unwrap(),
            "restored disp node {tag}"
        );
    }
    // 二进制往返（loadBinary → to_binary 逐字节）+ 恢复后 JSON 一致
    let bytes = m.to_binary().unwrap();
    let back2 = Session::from_binary(&bytes).unwrap();
    assert_eq!(back2.to_binary().unwrap(), bytes, "binary roundtrip bytes");
    assert_eq!(
        back2.to_json_string().unwrap(),
        text,
        "binary == JSON state"
    );
    assert_eq!(back2.domain.equal_dofs, m.domain.equal_dofs);
    assert_eq!(back2.domain.rigid_links, m.domain.rigid_links);

    // Session 经快照复制（约束表 / stamp 一并保留）；Domain::clone 同步
    let copy = Session::from_json_str(&text).unwrap();
    assert_eq!(copy.domain.equal_dofs, m.domain.equal_dofs);
    assert_eq!(copy.domain.rigid_links, m.domain.rigid_links);
    assert_eq!(copy.domain.stamp, m.domain.stamp);
    assert!(copy.domain.has_constraints());
    let dclone = m.domain.clone();
    assert_eq!(dclone.equal_dofs, m.domain.equal_dofs);
    assert_eq!(dclone.rigid_links, m.domain.rigid_links);
    assert!(dclone.has_constraints());
    let fresh = feajs_core::Domain::new(2, 3).unwrap();
    assert!(!fresh.has_constraints());
    assert!(fresh.equal_dofs.is_empty() && fresh.rigid_links.is_empty());
}

#[test]
fn constraints_snapshot_mid_multistep_resume_matches_continuous() {
    // 多步静力中途快照（第 2 步后）→ JSON / 二进制恢复 → 续算 3 步，与连续 5 步逐分量一致。
    let mk = || -> Session {
        let mut m = build_mixed_constraints();
        let p = m.plain_pattern();
        m.nodal_load(p, 3, vec![5.0, -2.0, 1.0]).unwrap();
        m.nodal_load(p, 4, vec![2.0, 0.0, 0.0]).unwrap();
        m
    };
    let mut cont = mk();
    cont.run_with(BG, 5, Integrator::LoadControl { step: 0.2 }, newton())
        .unwrap();
    let want_d: Vec<Vec<f64>> = (1..=7).map(|t| cont.node_disp(t).unwrap()).collect();
    let want_r = cont.reactions();
    let want_j = cont.to_json_string().unwrap();

    for via_binary in [false, true] {
        let mut m = mk();
        m.run_with(BG, 2, Integrator::LoadControl { step: 0.2 }, newton())
            .unwrap();
        let mut back = if via_binary {
            let bytes = m.to_binary().unwrap();
            Session::from_binary(&bytes).unwrap()
        } else {
            Session::from_json_str(&m.to_json_string().unwrap()).unwrap()
        };
        back.run_with(BG, 3, Integrator::LoadControl { step: 0.2 }, newton())
            .unwrap();
        for tag in 1..=7 {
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
        assert_eq!(back.to_json_string().unwrap(), want_j);
        assert_close(back.time, 1.0, 1e-12, "resume time");
    }
}

#[test]
fn constraints_snapshot_old_format_without_fields_is_accepted() {
    // 旧快照（M7-09 之前生成：无 equalDofs / rigidLinks 字段）→ 按空列表兼容
    let mut m = cantilever_2d();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0, 0.0]).unwrap();
    m.run_static(BG, 1, 1.0).unwrap();
    let mut v = json_of(&m);
    let obj = v.as_object_mut().unwrap();
    assert!(
        obj.remove("equalDofs").is_some(),
        "new JSON must contain equalDofs"
    );
    assert!(
        obj.remove("rigidLinks").is_some(),
        "new JSON must contain rigidLinks"
    );
    let old_text = serde_json::to_string(&v).unwrap();
    let back = Session::from_json_str(&old_text).unwrap();
    assert_eq!(back.equal_dof_count(), 0);
    assert_eq!(back.rigid_link_count(), 0);
    assert!(!back.domain.has_constraints());
    assert_eq!(back.node_disp(2).unwrap(), m.node_disp(2).unwrap());
    // 旧快照（无约束）二进制：无 EqualDof / RigidLink 记录 → 正常加载
    let bytes = m.to_binary().unwrap();
    let back_bin = Session::from_binary(&bytes).unwrap();
    assert_eq!(back_bin.equal_dof_count(), 0);
    assert_eq!(
        back_bin.to_json_string().unwrap(),
        m.to_json_string().unwrap()
    );
    // 旧快照恢复后可继续添加约束并求解
    let mut back = back;
    back.add_node(3, &[0.0, 20.0]).unwrap();
    back.equal_dof(2, 3, &[0]).unwrap();
    assert_eq!(back.equal_dof_count(), 1);
}

#[test]
fn constraints_snapshot_malformed_is_rejected_at_from_json() {
    let m = build_mixed_constraints();
    // 顶层类型错误
    mutate_and_reject(&m, &["equalDofs", "array"], |v| {
        v["equalDofs"] = Value::from(5);
    });
    mutate_and_reject(&m, &["rigidLinks", "array"], |v| {
        v["rigidLinks"] = Value::from("x");
    });
    // 未知键
    mutate_and_reject(&m, &["equalDofs[0]", "extra"], |v| {
        v["equalDofs"][0]["extra"] = Value::from(1);
    });
    mutate_and_reject(&m, &["rigidLinks[0]", "extra"], |v| {
        v["rigidLinks"][0]["extra"] = Value::from(1);
    });
    // 缺字段
    mutate_and_reject(&m, &["equalDofs[0]", "dofs"], |v| {
        v["equalDofs"][0].as_object_mut().unwrap().remove("dofs");
    });
    mutate_and_reject(&m, &["rigidLinks[1]", "master"], |v| {
        v["rigidLinks"][1].as_object_mut().unwrap().remove("master");
    });
    // 类型错
    mutate_and_reject(&m, &["equalDofs[0]", "dofs"], |v| {
        v["equalDofs"][0]["dofs"] = Value::from("0");
    });
    mutate_and_reject(&m, &["equalDofs[0].dofs[0]", "integer"], |v| {
        v["equalDofs"][0]["dofs"][0] = Value::from(0.5);
    });
    mutate_and_reject(&m, &["equalDofs[0].dofs[0]", ">= 0"], |v| {
        v["equalDofs"][0]["dofs"][0] = Value::from(-1);
    });
    mutate_and_reject(&m, &["equalDofs[0]", "master"], |v| {
        v["equalDofs"][0]["master"] = Value::from("two");
    });
    // dof 越界（ndf = 3）
    mutate_and_reject(&m, &["equalDofs[0]", "out of range"], |v| {
        v["equalDofs"][0]["dofs"][0] = Value::from(3);
    });
    // 重复 dof
    mutate_and_reject(&m, &["equalDofs[0]", "duplicate"], |v| {
        v["equalDofs"][0]["dofs"] = serde_json::json!([1, 1]);
    });
    // 空 dofs
    mutate_and_reject(&m, &["equalDofs[0]", "at least one dof"], |v| {
        v["equalDofs"][0]["dofs"] = serde_json::json!([]);
    });
    // 引用不存在节点
    mutate_and_reject(&m, &["equalDofs[0]", "99"], |v| {
        v["equalDofs"][0]["master"] = Value::from(99);
    });
    mutate_and_reject(&m, &["rigidLinks[0]", "98"], |v| {
        v["rigidLinks"][0]["slave"] = Value::from(98);
    });
    // 自约束
    mutate_and_reject(&m, &["equalDofs[0]", "self"], |v| {
        v["equalDofs"][0]["slave"] = Value::from(2);
    });
    mutate_and_reject(&m, &["rigidLinks[0]", "self"], |v| {
        v["rigidLinks"][0]["master"] = Value::from(3);
    });
    // 同一从 dof 重复约束（equalDofs[0] 用 (slave 4, dof 0)；加一条同从 dof）
    mutate_and_reject(&m, &["equalDofs[1]", "already constrained"], |v| {
        v["equalDofs"][1] = serde_json::json!({ "master": 1, "slave": 4, "dofs": [0] });
    });
    // 与 rigidLink 冲突（rigidLinks[1] 为 bar 4 → 5；equalDOF 从节点 5 dof 0 冲突）
    mutate_and_reject(&m, &["rigidLinks[1]", "already constrained"], |v| {
        v["equalDofs"][1] = serde_json::json!({ "master": 1, "slave": 5, "dofs": [0] });
    });
    // 未知 rigidLink type
    mutate_and_reject(
        &m,
        &["rigidLinks[0]", "unknown rigidLink type", "bar, beam"],
        |v| {
            v["rigidLinks"][0]["type"] = Value::from("truss");
        },
    );
    // rigidLink type 非字符串
    mutate_and_reject(&m, &["rigidLinks[0]", "type"], |v| {
        v["rigidLinks"][0]["type"] = Value::from(1);
    });
    // beam 在 ndf = 2 → badArgs
    let m2 = {
        let mut s = Session::new(2, 2).unwrap();
        s.add_node(1, &[0.0, 0.0]).unwrap();
        s.add_node(2, &[1.0, 0.0]).unwrap();
        s.rigid_link(RigidLinkKind::Bar, 1, 2).unwrap();
        s
    };
    mutate_and_reject(&m2, &["rigidLinks[0]", "rotational"], |v| {
        v["rigidLinks"][0]["type"] = Value::from("beam");
    });
    // 与隔板冲突：先有隔板的模型快照，再插入与隔板从 dof 冲突的 equalDOF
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
    mutate_and_reject(&md, &["equalDofs[0]", "already constrained"], |v| {
        v["equalDofs"] = serde_json::json!([{ "master": 1, "slave": 2, "dofs": [0] }]);
    });
}

#[test]
fn constraints_snapshot_malformed_binary_is_rejected() {
    use feajs_io::{decode_snapshot, encode_snapshot};
    let m = build_mixed_constraints();
    let bytes = m.to_binary().unwrap();
    let (header, records) = decode_snapshot(&bytes).unwrap();

    // 1) 未知记录类型 → badArgs（支持名单含 EqualDof / RigidLink）
    {
        let mut recs = records.clone();
        recs.push(feajs_io::SnapshotRecord {
            type_name: "EqualDofX".to_string(),
            tag: 0,
            state: feajs_core::StateValue::Obj(Vec::new()),
        });
        let bad = encode_snapshot(&header, &recs).unwrap();
        let e = Session::from_binary(&bad).err().expect("expected badArgs");
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("EqualDofX"), "{e}");
        assert!(e.to_string().contains("EqualDof"), "{e}");
        assert!(e.to_string().contains("RigidLink"), "{e}");
    }
    // 2) EqualDof 记录 tag 与序号不符 → badArgs
    {
        let mut recs = records.clone();
        let k = recs
            .iter()
            .position(|r| r.type_name == "EqualDof")
            .expect("EqualDof record");
        recs[k].tag = 5;
        let bad = encode_snapshot(&header, &recs).unwrap();
        let e = Session::from_binary(&bad).err().expect("expected badArgs");
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("equalDof record tag"), "{e}");
        assert!(e.to_string().contains("must equal its index"), "{e}");
    }
    // 3) RigidLink 记录 payload 非法（未知 type）→ badArgs
    {
        let mut recs = records.clone();
        let k = recs
            .iter()
            .position(|r| r.type_name == "RigidLink")
            .expect("RigidLink record");
        recs[k].state = feajs_core::StateValue::obj(vec![
            ("type", feajs_core::StateValue::str("nope")),
            ("master", feajs_core::StateValue::int(2)),
            ("slave", feajs_core::StateValue::int(3)),
        ]);
        let bad = encode_snapshot(&header, &recs).unwrap();
        let e = Session::from_binary(&bad).err().expect("expected badArgs");
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("rigidLinks[0]"), "{e}");
        assert!(e.to_string().contains("nope"), "{e}");
    }
    // 4) EqualDof 记录 payload 缺字段 → badArgs
    {
        let mut recs = records.clone();
        let k = recs
            .iter()
            .position(|r| r.type_name == "EqualDof")
            .expect("EqualDof record");
        recs[k].state = feajs_core::StateValue::obj(vec![
            ("master", feajs_core::StateValue::int(2)),
            ("slave", feajs_core::StateValue::int(4)),
        ]);
        let bad = encode_snapshot(&header, &recs).unwrap();
        let e = Session::from_binary(&bad).err().expect("expected badArgs");
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("dofs"), "{e}");
    }
    // 5) 删掉全部 EqualDof / RigidLink 记录（等价于旧二进制快照）→ 正常加载为空约束
    {
        let recs: Vec<_> = records
            .iter()
            .filter(|r| r.type_name != "EqualDof" && r.type_name != "RigidLink")
            .cloned()
            .collect();
        let ok = encode_snapshot(&header, &recs).unwrap();
        let back = Session::from_binary(&ok).unwrap();
        assert_eq!(back.equal_dof_count(), 0);
        assert_eq!(back.rigid_link_count(), 0);
    }
}

// M7-09 审查修订（Minor）：约束模型上 `DisplacementControl` 在入口前置拒绝，`run(0)` 与 `run(1)` 一致。
#[test]
fn displacement_control_run0_with_constraints_is_unimplemented() {
    let mut d = build_tied_truss_2d();
    let p = d.plain_pattern();
    d.nodal_load(p, 3, vec![1.0, 0.0]).unwrap();
    for steps in [0usize, 1] {
        let e = d
            .run_with(
                BG,
                steps,
                Integrator::DisplacementControl {
                    node: 3,
                    dof: 0,
                    step: 0.01,
                },
                newton(),
            )
            .unwrap_err();
        assert_eq!(e.code(), "unimplemented", "steps={steps}: {e}");
        assert!(
            e.to_string().contains("DisplacementControl"),
            "steps={steps}: {e}"
        );
    }
    assert_eq!(d.time, 0.0, "rejected run must not advance state");
    // 无约束同模型可正常 DisplacementControl（对照，证明不是模型错误）
    let mut free = Session::new(2, 2).unwrap();
    free.add_node(1, &[0.0, 0.0]).unwrap();
    free.add_node(2, &[4.0, 0.0]).unwrap();
    free.add_node(3, &[2.0, 3.0]).unwrap();
    free.fix_node(1, &[0, 1]).unwrap();
    free.fix_node(2, &[0, 1]).unwrap();
    for (i, j) in [(1, 3), (2, 3)] {
        free.add_truss(i, j, 1.0, Box::new(Elastic::new(1000.0).unwrap()))
            .unwrap();
    }
    let p = free.plain_pattern();
    free.nodal_load(p, 3, vec![0.0, 1.0]).unwrap();
    free.run_with(
        BG,
        1,
        Integrator::DisplacementControl {
            node: 3,
            dof: 1,
            step: 0.01,
        },
        newton(),
    )
    .unwrap();
}

// M7-09 审查修订（Minor）：直接改公开 `Domain` 字段（绕过 Session 校验）→ 求解前防御性 `badArgs`，不 panic/不静默忽略。
#[test]
fn direct_domain_injection_is_rejected_as_bad_args_not_panic() {
    // 空 dofs 的 EqualDof
    let mut m = cantilever_2d();
    m.domain.equal_dofs.push(EqualDof {
        master: 1,
        slave: 2,
        dofs: Vec::new(),
        method: feajs_core::ConstraintMethod::Transformation,
    });
    let e = m.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("must not be empty"), "{e}");

    // 自约束 EqualDof
    let mut m = cantilever_2d();
    m.domain.equal_dofs.push(EqualDof {
        master: 2,
        slave: 2,
        dofs: vec![0],
        method: feajs_core::ConstraintMethod::Transformation,
    });
    let e = m.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("must differ"), "{e}");

    // Beam 链接但节点坐标被清空 → badArgs 而非坐标索引 panic
    let mut m = cantilever_2d();
    m.domain.nodes.get_mut(&2).unwrap().coords.clear();
    m.domain.rigid_links.push(RigidLink {
        kind: RigidLinkKind::Beam,
        master: 1,
        slave: 2,
        method: feajs_core::ConstraintMethod::Transformation,
    });
    let e = m.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("too few coordinates"), "{e}");

    // Beam 链接在 ndf=2 模型上直接注入 → badArgs（Session API 已拒绝，这里防御直接字段）
    let mut t = build_tied_truss_2d();
    t.domain.rigid_links.push(RigidLink {
        kind: RigidLinkKind::Beam,
        master: 3,
        slave: 4,
        method: feajs_core::ConstraintMethod::Transformation,
    });
    t.domain.equal_dofs.clear();
    let p = t.plain_pattern();
    t.nodal_load(p, 3, vec![1.0, 0.0]).unwrap();
    let e = t.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("ndf=3"), "{e}");
}
