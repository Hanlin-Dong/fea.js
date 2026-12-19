// SPDX-License-Identifier: MIT OR Apache-2.0
//! L3 · 诊断 / 记录器 / 质量矩阵导出（M3-04）。
//!
//! - `RunStats::{iterations, norms}`（`a.iterations()` / `a.testNorms()` 的 Rust 面）
//! - `Session::{add_recorder, recorders}`（节点 disp/vel/accel/reaction、单元轴力）
//! - `Session::mass_matrix()`（COO：节点对角 + 单元质量）

use feajs_api::{Algorithm, Constant, Linear, Newmark, NodeResponse, RecorderSpec, Session};
use feajs_materials::{Elastic, Steel01};
use feajs_numerics::SolverKind;

fn sdof_static(series: Box<dyn feajs_api::TimeSeries>) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern_with(series);
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m
}

fn sdof_dynamic() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m
}

#[test]
fn runstats_iterations_and_norms() {
    // 静力线性（Linear 序列）：2 步 → iterations [1,1]；norms = ‖Δu‖₂（每步解出的位移）
    let mut m = sdof_static(Box::new(Linear::default()));
    let s = m
        .run_static_with(SolverKind::BandGeneral, 2, 0.5, Algorithm::Linear)
        .unwrap();
    assert_eq!(s.iterations, vec![1, 1]);
    assert_eq!(s.norms.len(), 2);
    assert!((s.norms[0] - 0.005).abs() < 1e-12, "norm0 = {}", s.norms[0]);
    assert!((s.norms[1] - 0.010).abs() < 1e-12, "norm1 = {}", s.norms[1]);

    // Newton（弹性）：每步 2 次迭代，最终范数 < tol
    let mut m = sdof_static(Box::new(Linear::default()));
    let s = m
        .run_static_with(
            SolverKind::BandGeneral,
            2,
            0.5,
            Algorithm::NewtonRaphson {
                tol: 1e-10,
                max_iter: 30,
            },
        )
        .unwrap();
    assert_eq!(s.iterations, vec![2, 2]);
    assert_eq!(s.norms.len(), 2);
    assert!(s.norms.iter().all(|n| *n < 1e-10), "norms = {:?}", s.norms);

    // 时程（Linear 算法）：3 步 → iterations [1,1,1]；norms[0] = ‖Δu₁‖ = 1/1700（m=1,k=100,a0=1600）
    let mut m = sdof_dynamic();
    let s = m
        .run_transient(
            SolverKind::BandGeneral,
            3,
            0.05,
            Newmark::default(),
            Algorithm::Linear,
        )
        .unwrap();
    assert_eq!(s.iterations, vec![1, 1, 1]);
    assert_eq!(s.norms.len(), 3);
    assert!(
        (s.norms[0] - 1.0 / 1700.0).abs() < 1e-14,
        "norms = {:?}",
        s.norms
    );
    assert!(s.norms.iter().all(|n| *n > 0.0));

    // 位移控制：norms = 最终残差 ‖R‖₂；弹性线性问题第一步迭代后收敛 → norm < tol
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern_with(Box::new(Linear::default()));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    let s = m
        .run_displacement_control(
            SolverKind::BandGeneral,
            1,
            2,
            0,
            0.01,
            Algorithm::NewtonRaphson {
                tol: 1e-10,
                max_iter: 20,
            },
        )
        .unwrap();
    assert_eq!(s.norms.len(), 1);
    assert!(s.norms[0] < 1e-10, "DC norm = {}", s.norms[0]);
}

#[test]
fn recorder_records_node_responses_and_element_axial() {
    // ---- 时程：disp / vel / accel / reaction + 单元轴力 ----
    let mut m = sdof_dynamic();
    let r_disp = m
        .add_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap();
    let r_vel = m
        .add_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Vel,
        })
        .unwrap();
    let r_axial = m
        .add_recorder(RecorderSpec::ElementAxial { element: 1 })
        .unwrap();
    assert_eq!(r_disp, 0);
    m.run_transient(
        SolverKind::BandGeneral,
        3,
        0.05,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    let rec = &m.recorders[r_disp];
    assert_eq!(rec.times.len(), 3);
    assert!((rec.times[0] - 0.05).abs() < 1e-15 && (rec.times[2] - 0.15).abs() < 1e-15);
    assert!((rec.values[2] - m.node_disp(2).unwrap()[0]).abs() < 1e-15);
    let v_last = m.node_vel(2).unwrap()[0];
    assert!((m.recorders[r_vel].values[2] - v_last).abs() < 1e-15);
    let n_last = m.axial_force(1).unwrap();
    assert!((m.recorders[r_axial].values[2] - n_last).abs() < 1e-12);
    // 丢步不记录（不消耗 recorder）：多跑一步长度 +1
    m.run_transient(
        SolverKind::BandGeneral,
        1,
        0.05,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    assert_eq!(m.recorders[r_disp].values.len(), 4);
    assert!((m.recorders[r_disp].times[3] - 0.20).abs() < 1e-15);

    // ---- 静力：disp 记录 ----
    let mut m = sdof_static(Box::new(Linear::default()));
    let r = m
        .add_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap();
    m.run_static_with(SolverKind::BandGeneral, 2, 0.5, Algorithm::Linear)
        .unwrap();
    let rec = &m.recorders[r];
    assert_eq!(rec.values.len(), 2);
    assert!((rec.values[0] - 0.005).abs() < 1e-12);
    assert!((rec.values[1] - 0.010).abs() < 1e-12);
    assert!((rec.times[0] - 0.5).abs() < 1e-15 && (rec.times[1] - 1.0).abs() < 1e-15);
}

#[test]
fn mass_matrix_coo_matches_node_and_element_mass() {
    // 2D 框架 ndm=2 ndf=3：节点 tag 升序 × ndf → [n1.ux, n1.uy, n1.rz, n2.ux, n2.uy, n2.rz]
    // 梁 A=1,E=100,I=0.01,rho=0.02（集中：m_el = rho·A·L = 0.02 → 平动每节点 0.01）+ 节点 2 uy 质量 0.1
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.set_node_mass(2, &[0.0, 0.1, 0.0]).unwrap();
    m.add_beam2d_with_mass(1, 2, 1.0, 100.0, 0.01, false, 0.02, false)
        .unwrap();
    let (n, trip) = m.mass_matrix().unwrap();
    assert_eq!(n, 6);
    let mut diag = vec![0.0f64; n];
    let mut total = 0.0;
    for &(i, j, v) in &trip {
        assert!(i < n && j < n, "index out of range");
        total += v;
        if i == j {
            diag[i] += v;
        }
    }
    let want_diag = [0.01, 0.01, 0.0, 0.01, 0.11, 0.0];
    for (k, w) in want_diag.iter().enumerate() {
        assert!(
            (diag[k] - w).abs() < 1e-15,
            "diag[{k}] = {} vs {w}",
            diag[k]
        );
    }
    // 集中梁质量：每节点每个平动 dof m/2 = 0.01（2 节点 × ux/uy 4 项 → 0.04；各向同性集中，与 OpenSees 同）
    // + 节点 2 uy 质量 0.1 → 全三元组之和 = 0.14
    assert!((total - 0.14).abs() < 1e-15, "total = {total}");
}

#[test]
fn recorder_validation() {
    let mut m = sdof_dynamic();
    // 节点不存在 → notFound
    let e = m
        .add_recorder(RecorderSpec::Node {
            node: 99,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap_err();
    assert_eq!(e.code(), "notFound");
    // dof 越界 → badArgs
    let e = m
        .add_recorder(RecorderSpec::Node {
            node: 2,
            dof: 5,
            response: NodeResponse::Disp,
        })
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    // 单元不存在 → notFound
    let e = m
        .add_recorder(RecorderSpec::ElementAxial { element: 77 })
        .unwrap_err();
    assert_eq!(e.code(), "notFound");
    // 合法
    assert!(m
        .add_recorder(RecorderSpec::ElementAxial { element: 1 })
        .is_ok());
    assert!(m
        .add_recorder(RecorderSpec::Node {
            node: 2,
            dof: 1,
            response: NodeResponse::Reaction,
        })
        .is_ok());
}

#[test]
fn partial_run_keeps_history_and_matches_recorder() {
    // Steel01 杆（同 L2_steel01：iterations = [2,2,3,…]）：maxIter=2 时第 3 步不收敛。
    // `run_static_with_into` 应保留前 2 个成功步的 iterations/norms（与 recorder 的 2 条记录一致）。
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
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, vec![5.0, 0.0]).unwrap();
    let r = m
        .add_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap();
    let mut total = feajs_api::RunStats::default();
    let err = m
        .run_static_with_into(
            SolverKind::BandGeneral,
            3,
            1.0,
            Algorithm::NewtonRaphson {
                tol: 1e-10,
                max_iter: 2,
            },
            &mut total,
        )
        .unwrap_err();
    assert_eq!(err.code(), "convergence");
    assert_eq!(total.steps, 2);
    assert_eq!(total.iterations, vec![2, 2]);
    assert_eq!(total.norms.len(), 2);
    assert!(total.norms.iter().all(|n| *n < 1e-10));
    assert_eq!(total.time, 2.0);
    assert_eq!(m.time, 2.0);
    assert_eq!(m.recorders[r].values.len(), 2);
    // 公开的 run_static_with 语义不变：出错即 Err（不返回 total）
    let mut m2 = Session::new(2, 2).unwrap();
    m2.add_node(1, &[0.0, 0.0]).unwrap();
    m2.add_node(2, &[10.0, 0.0]).unwrap();
    m2.fix_node(1, &[0, 1]).unwrap();
    m2.fix_node(2, &[1]).unwrap();
    m2.add_truss(
        1,
        2,
        1.0,
        Box::new(Steel01::new(10.0, 1000.0, 0.05).unwrap()),
    )
    .unwrap();
    let p2 = m2.plain_pattern();
    m2.nodal_load(p2, 2, vec![5.0, 0.0]).unwrap();
    let e2 = m2
        .run_static_with(
            SolverKind::BandGeneral,
            3,
            1.0,
            Algorithm::NewtonRaphson {
                tol: 1e-10,
                max_iter: 2,
            },
        )
        .unwrap_err();
    assert_eq!(e2.code(), "convergence");
    assert_eq!(m2.time, 2.0);
}

#[test]
fn static_load_failure_leaves_time_unchanged() {
    // 零长度带质量 Truss + UniformExcitation：装配 M·r 时失败（badArgs）→ time 不应前进
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss_with_mass(
        1,
        2,
        1.0,
        Box::new(Elastic::new(100.0).unwrap()),
        1.0,
        false,
    )
    .unwrap();
    m.add_uniform_excitation(0, Box::new(Constant::new(1.0)))
        .unwrap();
    let e = m
        .run_static_with(SolverKind::BandGeneral, 1, 1.0, Algorithm::Linear)
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    // 关键：荷载装配失败（发生在进入求解之前）也不得让 time 前移
    assert_eq!(m.time, 0.0);
    // 再试一次仍然失败、time 仍为 0
    let e2 = m
        .run_static_with(SolverKind::BandGeneral, 2, 1.0, Algorithm::Linear)
        .unwrap_err();
    assert_eq!(e2.code(), "badArgs");
    assert_eq!(m.time, 0.0);
}

#[test]
fn mass_matrix_rejects_non_finite_overflow() {
    // A=rho=1e308 → rho·A·L 溢出 inf → massMatrix 必须报 nonFinite（而不是返回 Infinity）
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.add_truss_with_mass(
        1,
        2,
        1e308,
        Box::new(Elastic::new(1.0).unwrap()),
        1e308,
        false,
    )
    .unwrap();
    let e = m.mass_matrix().unwrap_err();
    assert_eq!(e.code(), "nonFinite");
}
