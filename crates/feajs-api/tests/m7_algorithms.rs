// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-04 · 四种静力收敛算法（`NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）测试。
//!
//! 覆盖：与既有 `NewtonRaphson` 在 Concrete01 软化（1-DOF / 2-DOF 链）、Steel01 杆、BoucWen 大应变
//! 上的 `LoadControl` / `DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` 对照（位移/反力 ≤1e-8，
//! 迭代数表）、Krylov 迭代数优势（BoucWen n=10 大应变 9 < Newton 10，`maxIter=9` 时 Newton 失败而
//! KrylovNewton 成功）、NewtonLineSearch 非单调 GLL 回溯保护（柔性复合杆/近峰值软化）、
//! `max_iter=1` 失败回滚（`toJSON` 逐位不变 + 续跑成功）、参数校验与 `run(0)`、刚性隔板壳墙。
//!
//! 说明：线搜索在现有材料/单元上（Concrete01 软化近峰值、2-DOF 极限点、Steel01、BoucWen n=10/软化、
//! 纤维截面推覆、复合杆）参数扫描未找到「纯 Newton 在 `max_iter` 内失败而 NLS 收敛」的场景；
//! 已保留一般对照与近峰值/非凸折点（非单调回溯避免停滞）测试，见 spec `docs/specs/M7-04-solvers.md`。

#![allow(clippy::needless_range_loop)]

use feajs_api::{Algorithm, Constant, ElasticMembranePlateSection, Integrator, RunStats, Session};
use feajs_core::FeaError;
use feajs_materials::{BoucWen, Concrete01, Steel01};
use feajs_numerics::SolverKind;

fn newton(tol: f64, max_iter: usize) -> Algorithm {
    Algorithm::NewtonRaphson { tol, max_iter }
}
fn nls(tol: f64, max_iter: usize) -> Algorithm {
    Algorithm::NewtonLineSearch {
        tol,
        max_iter,
        eta: 0.5,
        min_alpha: 1e-4,
    }
}
fn broyden(tol: f64, max_iter: usize) -> Algorithm {
    Algorithm::Broyden { tol, max_iter }
}
fn bfgs(tol: f64, max_iter: usize) -> Algorithm {
    Algorithm::BFGS { tol, max_iter }
}
fn krylov(tol: f64, max_iter: usize) -> Algorithm {
    Algorithm::KrylovNewton {
        tol,
        max_iter,
        max_dim: 4,
    }
}
fn new_algs(tol: f64, max_iter: usize) -> [(&'static str, Algorithm); 4] {
    [
        ("NewtonLineSearch", nls(tol, max_iter)),
        ("Broyden", broyden(tol, max_iter)),
        ("BFGS", bfgs(tol, max_iter)),
        ("KrylovNewton", krylov(tol, max_iter)),
    ]
}

// ---------------------------------------------------------------------------
// 模型
// ---------------------------------------------------------------------------

/// 1-DOF Concrete01 受压软化桁架（L=10, A=2；参考荷载 fx=-1 → P=-t；峰值 t=8 @ u=-0.02）。
fn build_concrete_1dof() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[10.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(
        1,
        2,
        2.0,
        Box::new(Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![-1.0, 0.0]).unwrap();
    m
}

/// 2-DOF Concrete01 桁架链（A1=2, A2=1；P=(-t, -0.5t)；极限点 t=16/3）。
fn build_concrete_chain() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[10.0, 0.0]).unwrap();
    m.add_node(3, &[20.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.fix_node(3, &[1]).unwrap();
    m.add_truss(
        1,
        2,
        2.0,
        Box::new(Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap()),
    )
    .unwrap();
    m.add_truss(
        2,
        3,
        1.0,
        Box::new(Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![-1.0, 0.0]).unwrap();
    m.nodal_load(p, 3, vec![-0.5, 0.0]).unwrap();
    m
}

/// 1-DOF Steel01 杆（L=10, A=1, E=1000, Fy=10, b=0.05；参考 fx=5）。
fn build_steel_1dof() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[10.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(
        1,
        2,
        1.0,
        Box::new(Steel01::new(10.0, 1000.0, 0.05).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![5.0, 0.0]).unwrap();
    m
}

/// 1-DOF BoucWen 大应变杆（L=1, A=1, α=0, ko=1000, n, γ=β=0.5, Ao=1；参考 fx=load）。
fn build_boucwen_1dof(n: f64, load: f64) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(
        1,
        2,
        1.0,
        Box::new(BoucWen::new(0.0, 1000.0, n, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![load, 0.0]).unwrap();
    m
}

/// 刚性隔板壳墙（L4_shell golden `shell_wall_diaphragm` 几何：9 节点 4 壳，底部 3 节点固支，
/// direction=2 隔板 master=8、slaves=[7,9]；恒载 fx(9)=1、fy(7)=-0.3）。
fn build_shell_wall() -> Session {
    let mut m = Session::new(3, 6).unwrap();
    let coords = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [2.0, 0.0, 1.0],
        [0.0, 0.0, 2.0],
        [1.0, 0.0, 2.0],
        [2.0, 0.0, 2.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        m.add_node((i + 1) as i32, c).unwrap();
    }
    for tag in 1..=3 {
        m.fix_node(tag, &[0, 1, 2, 3, 4, 5]).unwrap();
    }
    let sec = ElasticMembranePlateSection::new(2000.0, 0.25, 0.1).unwrap();
    for nodes in [[1, 2, 5, 4], [2, 3, 6, 5], [4, 5, 8, 7], [5, 6, 9, 8]] {
        m.add_shell_mitc4(nodes, sec.clone()).unwrap();
    }
    m.rigid_diaphragm(2, 8, &[7, 9]).unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 9, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        .unwrap();
    m.nodal_load(p, 7, vec![0.0, -0.3, 0.0, 0.0, 0.0, 0.0])
        .unwrap();
    m
}

/// 并行复合 1-DOF 杆（Concrete01 A=2 + Steel01 A=0.5, Fy=5, E=1000, b=0.05；参考 fx=-12）：
/// 混凝土软化与钢屈服硬化叠加使残差范数在 Newton 方向上非凸（单调线搜索会停在局部极小）；
/// Newton 全步跨过势垒到钢硬化支路 u=-3.45（平衡）。
fn build_composite_1dof() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[10.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(
        1,
        2,
        2.0,
        Box::new(Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap()),
    )
    .unwrap();
    m.add_truss(
        1,
        2,
        0.5,
        Box::new(Steel01::new(5.0, 1000.0, 0.05).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![-12.0, 0.0]).unwrap();
    m
}

fn expect_err(r: Result<RunStats, FeaError>, code: &str) -> String {
    match r {
        Ok(_) => panic!("expected error {code}, got Ok"),
        Err(e) => {
            assert_eq!(e.code(), code, "unexpected error: {e}");
            e.to_string()
        }
    }
}

fn expect_conv_test(r: Result<RunStats, FeaError>, expected_test: &str) -> (usize, f64) {
    match r {
        Ok(_) => panic!("expected convergence failure {expected_test}, got Ok"),
        Err(FeaError::Convergence { iter, norm, test }) => {
            assert_eq!(test, expected_test, "wrong convergence test name");
            assert!(norm.is_finite());
            (iter, norm)
        }
        Err(e) => panic!("expected FeaError::Convergence, got {e}"),
    }
}

// ---------------------------------------------------------------------------
// 1. 收敛正确性（LoadControl / DisplacementControl）
// ---------------------------------------------------------------------------

#[test]
fn concrete01_softening_load_control_all_algorithms_match_newton() {
    let steps = 8;
    let step = 0.5;
    let tol = 1e-10;
    // 参考 Newton
    let mut m_ref = build_concrete_1dof();
    let mut ref_its = Vec::new();
    let mut ref_u = Vec::new();
    for _ in 0..steps {
        let st = m_ref
            .run_static_with(SolverKind::BandGeneral, 1, step, newton(tol, 50))
            .unwrap();
        ref_its.push(st.iterations[0]);
        ref_u.push(m_ref.node_disp(2).unwrap()[0]);
    }
    let ref_u_end = *ref_u.last().unwrap();
    let ref_n_end = m_ref.axial_force(1).unwrap();
    let ref_r = m_ref.reactions();
    println!(
        "Concrete01 1-DOF LoadControl (0.5×{steps}): Newton its={ref_its:?} u_end={ref_u_end:.12e} N_end={ref_n_end:.12e}"
    );
    for (name, alg) in new_algs(tol, 50) {
        let mut m = build_concrete_1dof();
        let mut its = Vec::new();
        let mut max_du = 0.0f64;
        for k in 0..steps {
            let st = m
                .run_static_with(SolverKind::BandGeneral, 1, step, alg)
                .unwrap_or_else(|e| panic!("{name} step {}: {e}", k + 1));
            assert_eq!(st.steps, 1);
            assert!(
                st.norms[0] < tol,
                "{name} step {}: norm {}",
                k + 1,
                st.norms[0]
            );
            its.push(st.iterations[0]);
            let u = m.node_disp(2).unwrap()[0];
            max_du = max_du.max((u - ref_u[k]).abs());
            assert!(
                (u - ref_u[k]).abs() < 1e-8,
                "{name} step {}: u {u} vs Newton {}",
                k + 1,
                ref_u[k]
            );
        }
        assert!((m.time - 4.0).abs() < 1e-12);
        assert!((m.axial_force(1).unwrap() - ref_n_end).abs() < 1e-8);
        let r = m.reactions();
        for i in 0..r.len() {
            assert!(
                (r[i] - ref_r[i]).abs() < 1e-8,
                "{name}: reaction[{i}] {} vs {}",
                r[i],
                ref_r[i]
            );
        }
        println!(
            "{name} LoadControl: its={its:?} max|Δu vs Newton|={max_du:.3e} u_end={:.12e} N_end={:.12e}",
            m.node_disp(2).unwrap()[0],
            m.axial_force(1).unwrap()
        );
        assert!(max_du < 1e-8);
    }
}

#[test]
fn concrete_chain_load_control_all_algorithms_match_newton() {
    let steps = 8;
    let step = 0.25;
    let tol = 1e-10;
    let mut m_ref = build_concrete_chain();
    let mut ref_its = Vec::new();
    for _ in 0..steps {
        let st = m_ref
            .run_static_with(SolverKind::BandGeneral, 1, step, newton(tol, 50))
            .unwrap();
        ref_its.push(st.iterations[0]);
    }
    let ref_u2 = m_ref.node_disp(2).unwrap()[0];
    let ref_u3 = m_ref.node_disp(3).unwrap()[0];
    let ref_n1 = m_ref.axial_force(1).unwrap();
    let ref_n2 = m_ref.axial_force(2).unwrap();
    let ref_r = m_ref.reactions();
    println!(
        "Concrete01 2-DOF chain LoadControl (0.25×{steps}): Newton its={ref_its:?} u2={ref_u2:.12e} u3={ref_u3:.12e}"
    );
    for (name, alg) in new_algs(tol, 50) {
        let mut m = build_concrete_chain();
        let mut its = Vec::new();
        for k in 0..steps {
            let st = m
                .run_static_with(SolverKind::BandGeneral, 1, step, alg)
                .unwrap_or_else(|e| panic!("{name} step {}: {e}", k + 1));
            assert!(
                st.norms[0] < tol,
                "{name} step {} norm {}",
                k + 1,
                st.norms[0]
            );
            its.push(st.iterations[0]);
        }
        let u2 = m.node_disp(2).unwrap()[0];
        let u3 = m.node_disp(3).unwrap()[0];
        assert!((u2 - ref_u2).abs() < 1e-8, "{name}: u2 {u2} vs {ref_u2}");
        assert!((u3 - ref_u3).abs() < 1e-8, "{name}: u3 {u3} vs {ref_u3}");
        assert!((m.axial_force(1).unwrap() - ref_n1).abs() < 1e-8);
        assert!((m.axial_force(2).unwrap() - ref_n2).abs() < 1e-8);
        let r = m.reactions();
        for i in 0..r.len() {
            assert!(
                (r[i] - ref_r[i]).abs() < 1e-8,
                "{name}: R[{i}] {} vs {}",
                r[i],
                ref_r[i]
            );
        }
        println!(
            "{name} chain LC: its={its:?} u2={u2:.12e} u3={u3:.12e} max|Δu2|={:.3e}",
            (u2 - ref_u2).abs()
        );
    }
}

#[test]
fn steel01_load_control_and_displacement_control_all_algorithms() {
    let tol = 1e-10;
    // LoadControl: 5 × 1.0（参考 fx=5 → P=5t；k=3 起屈服，末态 u=3.1）
    let mut m_ref = build_steel_1dof();
    let mut ref_its = Vec::new();
    for _ in 0..5 {
        let st = m_ref
            .run_static_with(SolverKind::BandGeneral, 1, 1.0, newton(tol, 50))
            .unwrap();
        ref_its.push(st.iterations[0]);
    }
    let ref_u = m_ref.node_disp(2).unwrap()[0];
    let ref_n = m_ref.axial_force(1).unwrap();
    assert!((ref_u - 3.1).abs() < 1e-9, "Steel01 Newton u={ref_u}");
    println!("Steel01 1-DOF LoadControl (1.0×5): Newton its={ref_its:?} u_end={ref_u:.12e} N_end={ref_n:.12e}");
    for (name, alg) in new_algs(tol, 50) {
        let mut m = build_steel_1dof();
        let mut its = Vec::new();
        for _ in 0..5 {
            let st = m
                .run_static_with(SolverKind::BandGeneral, 1, 1.0, alg)
                .unwrap_or_else(|e| panic!("{name}: {e}"));
            assert!(st.norms[0] < tol);
            its.push(st.iterations[0]);
        }
        let u = m.node_disp(2).unwrap()[0];
        assert!((u - ref_u).abs() < 1e-8, "{name}: u {u} vs {ref_u}");
        assert!((m.axial_force(1).unwrap() - ref_n).abs() < 1e-8);
        println!(
            "{name} Steel01 LC: its={its:?} u_end={u:.12e} N_end={:.12e}",
            m.axial_force(1).unwrap()
        );
    }
    // DisplacementControl: 受控 ux 0.2 × 4 步（末态 u=0.8）
    let integ = Integrator::DisplacementControl {
        node: 2,
        dof: 0,
        step: 0.2,
    };
    let mut md_ref = build_steel_1dof();
    let mut ref_t = 0.0;
    let mut dc_ref_its = Vec::new();
    for _ in 0..4 {
        let st = md_ref
            .run_with(SolverKind::BandGeneral, 1, integ, newton(tol, 50))
            .unwrap();
        ref_t = st.time;
        dc_ref_its.push(st.iterations[0]);
    }
    let ref_udc = md_ref.node_disp(2).unwrap()[0];
    assert!((ref_udc - 0.8).abs() < 1e-12);
    println!("Steel01 DC (0.2×4): Newton its={dc_ref_its:?} t={ref_t:.12e} u={ref_udc:.12e}");
    for (name, alg) in new_algs(tol, 50) {
        let mut m = build_steel_1dof();
        let mut its = Vec::new();
        let mut t_end = 0.0;
        for _ in 0..4 {
            let st = m
                .run_with(SolverKind::BandGeneral, 1, integ, alg)
                .unwrap_or_else(|e| panic!("{name} DC: {e}"));
            assert!(st.norms[0] < tol, "{name} DC norm {}", st.norms[0]);
            its.push(st.iterations[0]);
            t_end = st.time;
        }
        let u = m.node_disp(2).unwrap()[0];
        assert!((u - ref_udc).abs() < 1e-12);
        assert!(
            (t_end - ref_t).abs() < 1e-8,
            "{name} DC t {t_end} vs {ref_t}"
        );
        println!("{name} Steel01 DC: its={its:?} t={t_end:.12e} u={u:.12e}");
    }
}

#[test]
fn boucwen_large_strain_all_algorithms_and_krylov_fewer_iterations() {
    let tol = 1e-10;
    let load = 970.0; // u_end≈3.694（大应变，材料内部 Newton 20 次容差内）
    let mut refs: Vec<(&str, Vec<usize>, f64, f64)> = Vec::new();
    for (name, alg) in std::iter::once(("NewtonRaphson", newton(tol, 80))).chain(new_algs(tol, 80))
    {
        let mut m = build_boucwen_1dof(10.0, load);
        let st = m
            .run_static_with(SolverKind::BandGeneral, 1, 1.0, alg)
            .unwrap_or_else(|e| panic!("{name}: {e}"));
        assert!(st.norms[0] < tol, "{name}: norm {}", st.norms[0]);
        let u = m.node_disp(2).unwrap()[0];
        let n = m.axial_force(1).unwrap();
        assert!((n - load).abs() < 1e-8, "{name}: N {n} vs {load}");
        println!(
            "BoucWen n=10 load={load} {name}: its={:?} u={u:.12e} N={n:.9}",
            st.iterations
        );
        refs.push((name, st.iterations.clone(), u, n));
    }
    let (_, newton_its, u_ref, n_ref) = &refs[0];
    for (name, its, u, n) in &refs[1..] {
        assert!((u - u_ref).abs() < 1e-8, "{name}: u {u} vs {u_ref}");
        assert!((n - n_ref).abs() < 1e-8, "{name}: N {n} vs {n_ref}");
        let _ = its;
    }
    let kry_its = refs.iter().find(|r| r.0 == "KrylovNewton").unwrap().1[0];
    assert!(
        kry_its < newton_its[0],
        "KrylovNewton should use fewer iterations than Newton: {kry_its} vs {}",
        newton_its[0]
    );
    // max_iter=9：KrylovNewton（9 次收敛）成功、NewtonRaphson（需 10 次）失败
    let mut mk = build_boucwen_1dof(10.0, load);
    let sk = mk
        .run_static_with(SolverKind::BandGeneral, 1, 1.0, krylov(tol, 9))
        .expect("KrylovNewton should converge in 9 iterations");
    assert_eq!(sk.iterations, vec![9]);
    let mut mn = build_boucwen_1dof(10.0, load);
    let e = mn
        .run_static_with(SolverKind::BandGeneral, 1, 1.0, newton(tol, 9))
        .expect_err("NewtonRaphson needs 10 iterations, max_iter=9 must fail");
    match e {
        FeaError::Convergence { iter, test, .. } => {
            assert_eq!(iter, 9);
            assert_eq!(test, "NormDispIncr");
        }
        other => panic!("unexpected error: {other}"),
    }
    assert_eq!(mn.time, 0.0);
    assert_eq!(mn.node_disp(2).unwrap()[0], 0.0);
}

#[test]
fn displacement_control_concrete_chain_all_algorithms_match_newton() {
    let tol = 1e-10;
    let steps = 8;
    let integ = Integrator::DisplacementControl {
        node: 3,
        dof: 0,
        step: -0.003,
    };
    let mut m_ref = build_concrete_chain();
    let mut ref_its = Vec::new();
    for _ in 0..steps {
        let st = m_ref
            .run_with(SolverKind::BandGeneral, 1, integ, newton(tol, 50))
            .unwrap();
        assert!(st.norms[0] < tol, "Newton DC norm {}", st.norms[0]);
        ref_its.push(st.iterations[0]);
    }
    let ref_u2 = m_ref.node_disp(2).unwrap()[0];
    let ref_u3 = m_ref.node_disp(3).unwrap()[0];
    let ref_t = m_ref.time;
    let ref_n1 = m_ref.axial_force(1).unwrap();
    let ref_n2 = m_ref.axial_force(2).unwrap();
    let ref_r = m_ref.reactions();
    println!("Concrete01 chain DC (node3 ux -0.003×{steps}): Newton its={ref_its:?} t={ref_t:.12e} u2={ref_u2:.12e} u3={ref_u3:.12e}");
    for (name, alg) in new_algs(tol, 60) {
        let mut m = build_concrete_chain();
        let mut its = Vec::new();
        for k in 0..steps {
            let st = m
                .run_with(SolverKind::BandGeneral, 1, integ, alg)
                .unwrap_or_else(|e| panic!("{name} DC step {}: {e}", k + 1));
            assert!(
                st.norms[0] < tol,
                "{name} step {} norm {}",
                k + 1,
                st.norms[0]
            );
            its.push(st.iterations[0]);
        }
        let u2 = m.node_disp(2).unwrap()[0];
        let u3 = m.node_disp(3).unwrap()[0];
        let t = m.time;
        assert!((u2 - ref_u2).abs() < 1e-8, "{name}: u2 {u2} vs {ref_u2}");
        assert!((u3 - ref_u3).abs() < 1e-8, "{name}: u3 {u3} vs {ref_u3}");
        assert!((t - ref_t).abs() < 1e-8, "{name}: t {t} vs {ref_t}");
        assert!((m.axial_force(1).unwrap() - ref_n1).abs() < 1e-8);
        assert!((m.axial_force(2).unwrap() - ref_n2).abs() < 1e-8);
        let r = m.reactions();
        for i in 0..r.len() {
            assert!(
                (r[i] - ref_r[i]).abs() < 1e-8,
                "{name}: R[{i}] {} vs {}",
                r[i],
                ref_r[i]
            );
        }
        println!(
            "{name} chain DC: its={its:?} t={t:.12e} max|Δt|={:.3e} max|Δu2|={:.3e}",
            (t - ref_t).abs(),
            (u2 - ref_u2).abs()
        );
    }
}

#[test]
fn boucwen_displacement_control_accepts_new_algorithms() {
    let tol = 1e-10;
    let integ = Integrator::DisplacementControl {
        node: 2,
        dof: 0,
        step: 0.5,
    };
    let mut m_ref = build_boucwen_1dof(10.0, 976.0);
    for _ in 0..4 {
        m_ref
            .run_with(SolverKind::BandGeneral, 1, integ, newton(tol, 50))
            .unwrap();
    }
    let ref_t = m_ref.time;
    let ref_u = m_ref.node_disp(2).unwrap()[0];
    assert!((ref_u - 2.0).abs() < 1e-12);
    for (name, alg) in new_algs(tol, 50) {
        let mut m = build_boucwen_1dof(10.0, 976.0);
        let mut its = Vec::new();
        for _ in 0..4 {
            let st = m
                .run_with(SolverKind::BandGeneral, 1, integ, alg)
                .unwrap_or_else(|e| panic!("{name}: {e}"));
            assert!(st.norms[0] < tol, "{name}: norm {}", st.norms[0]);
            its.push(st.iterations[0]);
        }
        let u = m.node_disp(2).unwrap()[0];
        let t = m.time;
        assert!((u - ref_u).abs() < 1e-12);
        assert!((t - ref_t).abs() < 1e-8, "{name}: t {t} vs {ref_t}");
        println!("{name} BoucWen DC: its={its:?} t={t:.12e} u={u:.12e}");
    }
}

// ---------------------------------------------------------------------------
// 2. NewtonLineSearch：近峰值强非线性 + 非单调 GLL 回溯保护
// ---------------------------------------------------------------------------

#[test]
fn newton_line_search_near_peak_and_nonconvex_residual_safeguard() {
    let tol = 1e-10;
    // (a) 1-DOF Concrete01 单步到接近峰值 t=7.9999（强软化，需 ~12 次迭代）
    let mut a = build_concrete_1dof();
    let sa = a
        .run_static_with(SolverKind::BandGeneral, 1, 7.9999, newton(tol, 40))
        .unwrap();
    let mut b = build_concrete_1dof();
    let sb = b
        .run_static_with(SolverKind::BandGeneral, 1, 7.9999, nls(tol, 40))
        .unwrap();
    let ua = a.node_disp(2).unwrap()[0];
    let ub = b.node_disp(2).unwrap()[0];
    assert!((ua - ub).abs() < 1e-8, "NLS u {ub} vs Newton {ua}");
    assert!(
        sb.iterations[0] <= sa.iterations[0] + 1,
        "NLS it {} vs Newton {}",
        sb.iterations[0],
        sa.iterations[0]
    );
    println!(
        "NLS near-peak t=7.9999: Newton it={} u={ua:.12e} | NLS it={} u={ub:.12e} max|Δu|={:.3e}",
        sa.iterations[0],
        sb.iterations[0],
        (ua - ub).abs()
    );
    // (b) 并行复合杆（混凝土软化 + 钢硬化）：残差范数沿 Newton 方向非凸；
    // 单调 Armijo 会停在局部极小，GLL 非单调回溯（最近 10 步最大残差）跨过势垒与 Newton 同解。
    let mut c = build_composite_1dof();
    let sc = c
        .run_static_with(SolverKind::BandGeneral, 1, 1.0, newton(tol, 40))
        .unwrap();
    let mut d = build_composite_1dof();
    let sd = d
        .run_static_with(SolverKind::BandGeneral, 1, 1.0, nls(tol, 40))
        .unwrap();
    let uc = c.node_disp(2).unwrap()[0];
    let ud = d.node_disp(2).unwrap()[0];
    assert!((uc - (-3.45)).abs() < 1e-8, "composite Newton u={uc}");
    assert!(
        (ud - uc).abs() < 1e-8,
        "composite NLS u={ud} vs Newton {uc}"
    );
    assert!(
        sd.iterations[0] <= sc.iterations[0] + 1,
        "NLS it {} vs Newton {}",
        sd.iterations[0],
        sc.iterations[0]
    );
    println!(
        "NLS nonconvex composite load=12: Newton it={} u={uc:.12e} | NLS it={} u={ud:.12e} max|Δu|={:.3e}",
        sc.iterations[0],
        sd.iterations[0],
        (ud - uc).abs()
    );
}

// ---------------------------------------------------------------------------
// 3. ArcLength / MinUnbalDispNorm 组合
// ---------------------------------------------------------------------------

#[test]
fn arc_length_softening_all_algorithms_match_newton() {
    let tol = 1e-10;
    let step = 0.003;
    let steps = 15;
    let integ = Integrator::ArcLength { step };
    let mut m_ref = build_concrete_1dof();
    let mut ref_its = Vec::new();
    let mut ref_ts = Vec::new();
    let mut ref_us = Vec::new();
    for _ in 0..steps {
        let st = m_ref
            .run_with(SolverKind::BandGeneral, 1, integ, newton(tol, 30))
            .unwrap();
        assert!(st.norms[0] < tol, "Arc Newton norm {}", st.norms[0]);
        ref_its.push(st.iterations[0]);
        ref_ts.push(st.time);
        ref_us.push(m_ref.node_disp(2).unwrap()[0]);
    }
    println!(
        "ArcLength Newton (Δs={step}×{steps}): its={ref_its:?} t_end={:.12} u_end={:.12e}",
        ref_ts[14], ref_us[14]
    );
    for (name, alg) in new_algs(tol, 60) {
        let mut m = build_concrete_1dof();
        let mut its = Vec::new();
        let mut prev_u = 0.0;
        let mut max_dt = 0.0f64;
        let mut max_du = 0.0f64;
        let mut max_con = 0.0f64;
        for k in 0..steps {
            let st = m
                .run_with(SolverKind::BandGeneral, 1, integ, alg)
                .unwrap_or_else(|e| panic!("{name} Arc step {}: {e}", k + 1));
            assert!(
                st.norms[0] < tol,
                "{name} step {} norm {}",
                k + 1,
                st.norms[0]
            );
            let u = m.node_disp(2).unwrap()[0];
            max_dt = max_dt.max((st.time - ref_ts[k]).abs());
            max_du = max_du.max((u - ref_us[k]).abs());
            max_con = max_con.max(((u - prev_u).abs() - step).abs());
            its.push(st.iterations[0]);
            prev_u = u;
        }
        assert!(max_dt < 1e-8, "{name}: max|Δt| {max_dt}");
        assert!(max_du < 1e-8, "{name}: max|Δu| {max_du}");
        assert!(max_con < 1e-9, "{name}: constraint {max_con}");
        println!(
            "{name} ArcLength: its={its:?} max|Δt|={max_dt:.3e} max|Δu|={max_du:.3e} max|con|={max_con:.3e} t_end={:.12}",
            m.time
        );
    }
}

#[test]
fn min_unbal_disp_norm_accepts_new_algorithms() {
    let tol = 1e-10;
    let integ = Integrator::MinUnbalDispNorm {
        dlambda1: 0.5,
        jd: 5,
        min_lambda: 1e-8,
        max_lambda: 1.0,
    };
    let mut m_ref = build_concrete_1dof();
    let st_ref = m_ref
        .run_with(SolverKind::BandGeneral, 1, integ, newton(tol, 50))
        .unwrap();
    let ref_t = st_ref.time;
    let ref_u = m_ref.node_disp(2).unwrap()[0];
    for (name, alg) in new_algs(tol, 60) {
        let mut m = build_concrete_1dof();
        let st = m
            .run_with(SolverKind::BandGeneral, 1, integ, alg)
            .unwrap_or_else(|e| panic!("{name} MinUnbal: {e}"));
        assert!(st.norms[0] < tol, "{name}: norm {}", st.norms[0]);
        assert!(
            (st.time - ref_t).abs() < 1e-8,
            "{name}: t {} vs {ref_t}",
            st.time
        );
        assert!((m.node_disp(2).unwrap()[0] - ref_u).abs() < 1e-8);
        println!(
            "{name} MinUnbalDispNorm: its={:?} t={:.12} u={:.12e}",
            st.iterations,
            st.time,
            m.node_disp(2).unwrap()[0]
        );
    }
}

// ---------------------------------------------------------------------------
// 4. 失败回滚（max_iter=1）与续跑
// ---------------------------------------------------------------------------

#[test]
fn max_iter_one_convergence_error_rolls_back_bitwise_and_retries() {
    let tol = 1e-10;
    let expected = [
        ("NewtonLineSearch", "NewtonLineSearch", nls(tol, 1)),
        ("Broyden", "Broyden", broyden(tol, 1)),
        ("BFGS", "BFGS", bfgs(tol, 1)),
        ("KrylovNewton", "KrylovNewton", krylov(tol, 1)),
    ];
    // 参考：正常 maxIter 一步结果
    let mut m_ref = build_concrete_1dof();
    let s_ref = m_ref
        .run_static_with(SolverKind::BandGeneral, 1, 0.5, newton(tol, 40))
        .unwrap();
    assert_eq!(s_ref.iterations, vec![4]);
    let ref_json = m_ref.to_json_string().unwrap();
    assert!(!ref_json.is_empty());
    let ref_u = m_ref.node_disp(2).unwrap()[0];
    let ref_n = m_ref.axial_force(1).unwrap();
    let ref_r = m_ref.reactions();
    for (label, test_name, bad_alg) in expected {
        let (good_name, good_alg) = new_algs(tol, 40)
            .into_iter()
            .find(|(n, _)| *n == label)
            .unwrap();
        assert_eq!(good_name, label);
        let mut m = build_concrete_1dof();
        let json0 = m.to_json_string().unwrap();
        let disp0 = m.node_disp(2).unwrap();
        let time0 = m.time;
        let r0 = m.reactions();
        let (iter, norm) = expect_conv_test(
            m.run_static_with(SolverKind::BandGeneral, 1, 0.5, bad_alg),
            test_name,
        );
        assert_eq!(iter, 1);
        assert!(norm.is_finite() && norm >= tol, "{label}: norm {norm}");
        // 回滚到步前：time/位移/反力/toJSON 逐位不变
        assert_eq!(m.time, time0);
        assert_eq!(m.node_disp(2).unwrap(), disp0);
        assert_eq!(m.reactions(), r0);
        assert_eq!(
            m.to_json_string().unwrap(),
            json0,
            "{label}: toJSON changed after rollback"
        );
        // 换回正常 maxIter 继续同一荷载步：成功且与参考一步结果一致
        let st = m
            .run_static_with(SolverKind::BandGeneral, 1, 0.5, good_alg)
            .unwrap_or_else(|e| panic!("{label}: retry failed: {e}"));
        assert_eq!(st.iterations, vec![4], "{label}: retry iterations");
        assert_eq!(m.time, 0.5);
        assert!((m.node_disp(2).unwrap()[0] - ref_u).abs() < 1e-8);
        assert!((m.axial_force(1).unwrap() - ref_n).abs() < 1e-8);
        let r = m.reactions();
        for i in 0..r.len() {
            assert!((r[i] - ref_r[i]).abs() < 1e-8);
        }
        println!("{label} rollback: test={test_name} iter={iter} norm={norm:.3e} rollback=bitwise retry ok");
    }
}

// ---------------------------------------------------------------------------
// 5. 参数校验 / run(0)
// ---------------------------------------------------------------------------

#[test]
fn parameter_validation_and_run_zero() {
    let model = build_concrete_1dof;
    let mut bads: Vec<(Algorithm, &str, &str)> = vec![
        // (algorithm, expected code, label)
        (
            Algorithm::NewtonLineSearch {
                tol: 0.0,
                max_iter: 30,
                eta: 0.5,
                min_alpha: 1e-4,
            },
            "badArgs",
            "NLS tol=0",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: -1.0,
                max_iter: 30,
                eta: 0.5,
                min_alpha: 1e-4,
            },
            "badArgs",
            "NLS tol<0",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: f64::NAN,
                max_iter: 30,
                eta: 0.5,
                min_alpha: 1e-4,
            },
            "nonFinite",
            "NLS tol=NaN",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: f64::INFINITY,
                max_iter: 30,
                eta: 0.5,
                min_alpha: 1e-4,
            },
            "nonFinite",
            "NLS tol=Inf",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 0,
                eta: 0.5,
                min_alpha: 1e-4,
            },
            "badArgs",
            "NLS max_iter=0",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 30,
                eta: 0.0,
                min_alpha: 1e-4,
            },
            "badArgs",
            "NLS eta=0",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 30,
                eta: 1.0,
                min_alpha: 1e-4,
            },
            "badArgs",
            "NLS eta=1",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 30,
                eta: -0.1,
                min_alpha: 1e-4,
            },
            "badArgs",
            "NLS eta<0",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 30,
                eta: 1.5,
                min_alpha: 1e-4,
            },
            "badArgs",
            "NLS eta>1",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 30,
                eta: f64::NAN,
                min_alpha: 1e-4,
            },
            "nonFinite",
            "NLS eta=NaN",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 30,
                eta: 0.5,
                min_alpha: 0.0,
            },
            "badArgs",
            "NLS min_alpha=0",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 30,
                eta: 0.5,
                min_alpha: 1.0,
            },
            "badArgs",
            "NLS min_alpha=1",
        ),
        (
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 30,
                eta: 0.5,
                min_alpha: f64::INFINITY,
            },
            "nonFinite",
            "NLS min_alpha=Inf",
        ),
        (
            Algorithm::Broyden {
                tol: 0.0,
                max_iter: 30,
            },
            "badArgs",
            "Broyden tol=0",
        ),
        (
            Algorithm::Broyden {
                tol: f64::NAN,
                max_iter: 30,
            },
            "nonFinite",
            "Broyden tol=NaN",
        ),
        (
            Algorithm::Broyden {
                tol: 1e-10,
                max_iter: 0,
            },
            "badArgs",
            "Broyden max_iter=0",
        ),
        (
            Algorithm::BFGS {
                tol: -1e-3,
                max_iter: 30,
            },
            "badArgs",
            "BFGS tol<0",
        ),
        (
            Algorithm::BFGS {
                tol: f64::INFINITY,
                max_iter: 30,
            },
            "nonFinite",
            "BFGS tol=Inf",
        ),
        (
            Algorithm::BFGS {
                tol: 1e-10,
                max_iter: 0,
            },
            "badArgs",
            "BFGS max_iter=0",
        ),
        (
            Algorithm::KrylovNewton {
                tol: 1e-10,
                max_iter: 30,
                max_dim: 0,
            },
            "badArgs",
            "Krylov max_dim=0",
        ),
        (
            Algorithm::KrylovNewton {
                tol: 1e-10,
                max_iter: 30,
                max_dim: 9,
            },
            "badArgs",
            "Krylov max_dim=9",
        ),
        (
            Algorithm::KrylovNewton {
                tol: 0.0,
                max_iter: 30,
                max_dim: 4,
            },
            "badArgs",
            "Krylov tol=0",
        ),
        (
            Algorithm::KrylovNewton {
                tol: f64::NAN,
                max_iter: 30,
                max_dim: 4,
            },
            "nonFinite",
            "Krylov tol=NaN",
        ),
        (
            Algorithm::KrylovNewton {
                tol: 1e-10,
                max_iter: 0,
                max_dim: 4,
            },
            "badArgs",
            "Krylov max_iter=0",
        ),
    ];
    for (alg, code, label) in bads.drain(..) {
        // run(1) & run(0)（LoadControl）均校验
        let msg = expect_err(
            model().run_static_with(SolverKind::BandGeneral, 1, 0.5, alg),
            code,
        );
        assert!(
            msg.to_lowercase().contains("tol")
                || msg.to_lowercase().contains("eta")
                || msg.to_lowercase().contains("alpha")
                || msg.to_lowercase().contains("max")
                || msg.to_lowercase().contains("dim"),
            "{label}: msg={msg}"
        );
        let _ = expect_err(
            model().run_with(
                SolverKind::BandGeneral,
                0,
                Integrator::LoadControl { step: 0.5 },
                alg,
            ),
            code,
        );
        // DisplacementControl run(0) 也校验新算法参数
        let _ = expect_err(
            model().run_with(
                SolverKind::BandGeneral,
                0,
                Integrator::DisplacementControl {
                    node: 2,
                    dof: 0,
                    step: 0.1,
                },
                alg,
            ),
            code,
        );
        // ArcLength / MinUnbalDispNorm run(0) 复用 validate_nonlinear_algorithm → 同样校验
        let _ = expect_err(
            model().run_with(
                SolverKind::BandGeneral,
                0,
                Integrator::ArcLength { step: 0.01 },
                alg,
            ),
            code,
        );
        let _ = expect_err(
            model().run_with(
                SolverKind::BandGeneral,
                0,
                Integrator::MinUnbalDispNorm {
                    dlambda1: 0.1,
                    jd: 5,
                    min_lambda: 1e-8,
                    max_lambda: 1.0,
                },
                alg,
            ),
            code,
        );
    }
    // 合法参数 run(0) → 空操作；各新算法构造器默认/自定义均可 run(1)
    for (name, alg) in new_algs(1e-10, 30) {
        for integ in [
            Integrator::LoadControl { step: 0.5 },
            Integrator::DisplacementControl {
                node: 2,
                dof: 0,
                step: 0.1,
            },
            Integrator::ArcLength { step: 0.003 },
            Integrator::MinUnbalDispNorm {
                dlambda1: 0.1,
                jd: 5,
                min_lambda: 1e-8,
                max_lambda: 1.0,
            },
        ] {
            let mut m = model();
            let st = m
                .run_with(SolverKind::BandGeneral, 0, integ, alg)
                .unwrap_or_else(|e| panic!("{name} run(0): {e}"));
            assert_eq!(st.steps, 0);
            assert_eq!(m.time, 0.0);
            assert_eq!(m.node_disp(2).unwrap()[0], 0.0);
        }
    }
    // 直接调用 feajs_analysis::run_newton_step 入口同样校验（与 Session::run_static_with 共用）
    let mut md = model();
    let p = vec![0.0, 0.0, 0.5, 0.0];
    let e = feajs_analysis::run_newton_step(
        &mut md.domain,
        &p,
        SolverKind::BandGeneral,
        Algorithm::NewtonLineSearch {
            tol: 1e-10,
            max_iter: 30,
            eta: 2.0,
            min_alpha: 1e-4,
        },
    )
    .expect_err("invalid eta must be rejected by run_newton_step");
    assert_eq!(e.code(), "badArgs");
}

// ---------------------------------------------------------------------------
// 6. 刚性隔板壳墙
// ---------------------------------------------------------------------------

#[test]
fn rigid_diaphragm_shell_wall_all_algorithms_match_newton() {
    let tol = 1e-10;
    // 参考 Newton：2 步 Constant 荷载（第 1 步 2 次迭代；第 2 步 1 次迭代 ~ 零增量）
    let mut m_ref = build_shell_wall();
    let mut ref_its = Vec::new();
    for k in 0..2 {
        let st = m_ref
            .run_static_with(SolverKind::BandGeneral, 1, 1.0, newton(tol, 30))
            .unwrap_or_else(|e| panic!("Newton wall step {}: {e}", k + 1));
        ref_its.push(st.iterations[0]);
    }
    let ref_disp: Vec<Vec<f64>> = (1..=9).map(|t| m_ref.node_disp(t).unwrap()).collect();
    let ref_r = m_ref.reactions();
    println!(
        "Wall (rigidDiaphragm dir=2, 2 Constant steps): Newton its={ref_its:?} ux8={:.12e}",
        ref_disp[7][0]
    );
    assert_eq!(ref_its, vec![2, 1]);
    for (name, alg) in new_algs(tol, 40) {
        let mut m = build_shell_wall();
        let mut its = Vec::new();
        for k in 0..2 {
            let st = m
                .run_static_with(SolverKind::BandGeneral, 1, 1.0, alg)
                .unwrap_or_else(|e| panic!("{name} wall step {}: {e}", k + 1));
            assert!(
                st.norms[0] < tol,
                "{name} step {} norm {}",
                k + 1,
                st.norms[0]
            );
            its.push(st.iterations[0]);
        }
        for tag in 1..=9usize {
            let u = m.node_disp(tag as i32).unwrap();
            for d in 0..6 {
                assert!(
                    (u[d] - ref_disp[tag - 1][d]).abs() < 1e-9,
                    "{name}: node {tag} dof {d}: {} vs {}",
                    u[d],
                    ref_disp[tag - 1][d]
                );
            }
        }
        let r = m.reactions();
        for i in 0..r.len() {
            assert!(
                (r[i] - ref_r[i]).abs() < 1e-9,
                "{name}: R[{i}] {} vs {}",
                r[i],
                ref_r[i]
            );
        }
        let mut max_du = 0.0f64;
        for tag in 0..9usize {
            let u = m.node_disp((tag + 1) as i32).unwrap();
            for d in 0..6 {
                max_du = max_du.max((u[d] - ref_disp[tag][d]).abs());
            }
        }
        println!(
            "{name} wall: its={its:?} max|Δu|={max_du:.3e} ux8={:.12e}",
            m.node_disp(8).unwrap()[0]
        );
    }
}
