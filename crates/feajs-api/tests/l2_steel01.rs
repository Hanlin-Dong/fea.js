// SPDX-License-Identifier: MIT OR Apache-2.0
//! L2 · Steel01 杆 + Newton-Raphson — 端到端对拍 `tests/golden/L2_steel01.json`
//! （oracle: openseespy 3.8.0，`Steel01` 10 / 1000 / 0.05，LoadControl 1.0 × 5 步，Newton + NormDispIncr 1e-10）。
//!
//! 解析：单杆 A=1, L=10, E=1000, Fy=10, b=0.05（Et=50）。
//! 第 k 步 P = 5k → u = k·0.05（k≤2 弹性）；k=3 起屈服：u = 0.1 + (P−10)/5 = [1.1, 2.1, 3.1]。

use feajs_api::{Algorithm, Session};
use feajs_materials::Steel01;
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L2_steel01.json"
    ))
    .expect("tests/golden/L2_steel01.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn build() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[10.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    let steel = Steel01::new(10.0, 1000.0, 0.05).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(steel)).unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, vec![5.0, 0.0]).unwrap();
    m
}

#[test]
fn newton_steel01_matches_golden() {
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap_or(1e-10);
    let atol = g["tolerance"]["atol"].as_f64().unwrap_or(1e-12);
    let steps = g["values"]["steps"].as_array().unwrap();

    let mut m = build();
    let alg = Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 30,
    };
    for (k, want) in steps.iter().enumerate() {
        let stats = m
            .run_static_with(SolverKind::BandGeneral, 1, 1.0, alg)
            .unwrap();
        let ux = m.node_disp(2).unwrap()[0];
        let axial = m.axial_force(1).unwrap();
        let w_ux = want["ux"].as_f64().unwrap();
        let w_n = want["axial"].as_f64().unwrap();
        let w_it = want["iterations"].as_f64().unwrap() as usize;
        assert!(
            close(ux, w_ux, rtol, atol),
            "step {}: ux = {ux} vs golden {w_ux}",
            k + 1
        );
        assert!(
            close(axial, w_n, rtol, atol),
            "step {}: N = {axial} vs golden {w_n}",
            k + 1
        );
        assert_eq!(
            stats.iterations,
            vec![w_it],
            "step {}: iterations must match oracle (±0)",
            k + 1
        );
        assert!((stats.time - want["time"].as_f64().unwrap()).abs() < 1e-12);
    }
    assert!((m.time - 5.0).abs() < 1e-12);
}

#[test]
fn modified_newton_converges_to_same_solution() {
    let g = golden();
    let steps = g["values"]["steps"].as_array().unwrap();
    let mut m = build();
    // ModifiedNewton 线性收敛（收缩比 ≈ 1 − b = 0.95）→ 需要 ~400 次迭代才到 1e-10
    let alg = Algorithm::ModifiedNewton {
        tol: 1e-10,
        max_iter: 2000,
    };
    for want in steps {
        m.run_static_with(SolverKind::BandGeneral, 1, 1.0, alg)
            .unwrap();
        let ux = m.node_disp(2).unwrap()[0];
        let w_ux = want["ux"].as_f64().unwrap();
        assert!((ux - w_ux).abs() < 1e-8, "ux = {ux} vs golden {w_ux}");
    }
}

#[test]
fn newton_on_linear_problem_matches_linear_solution() {
    // Example 1.1（弹性桁架）：Newton 解 == golden 位移；第 1 步迭代次数 = 2（第二次 Δu ≈ 0）
    let golden = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L1_example1_1.json"
    ))
    .unwrap();
    let g: serde_json::Value = serde_json::from_str(&golden).unwrap();
    let w = &g["values"]["nodeDisp"]["4"];

    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[144.0, 0.0]).unwrap();
    m.add_node(3, &[168.0, 0.0]).unwrap();
    m.add_node(4, &[72.0, 96.0]).unwrap();
    for t in [1, 2, 3] {
        m.fix_node(t, &[0, 1]).unwrap();
    }
    let steel = feajs_materials::Elastic::new(3000.0).unwrap();
    m.add_truss(1, 4, 10.0, Box::new(steel.clone())).unwrap();
    m.add_truss(2, 4, 5.0, Box::new(steel.clone())).unwrap();
    m.add_truss(3, 4, 5.0, Box::new(steel)).unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 4, vec![100.0, -50.0]).unwrap();

    let stats = m
        .run_static_with(
            SolverKind::BandSpd,
            1,
            1.0,
            Algorithm::NewtonRaphson {
                tol: 1e-10,
                max_iter: 30,
            },
        )
        .unwrap();
    assert_eq!(stats.iterations, vec![2]);
    let u4 = m.node_disp(4).unwrap();
    assert!((u4[0] - w[0].as_f64().unwrap()).abs() < 1e-10);
    assert!((u4[1] - w[1].as_f64().unwrap()).abs() < 1e-10);
}

#[test]
fn non_convergence_rolls_back_and_reports_convergence() {
    let mut m = build();
    // max_iter=1：弹性步需要 2 次迭代（第 2 次确认 Δu ≈ 0）→ 不收敛
    let bad = Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 1,
    };
    let err = m
        .run_static_with(SolverKind::BandGeneral, 1, 1.0, bad)
        .unwrap_err();
    assert_eq!(err.code(), "convergence");
    // 回滚：time / 位移 / 单元状态都回到 0
    assert_eq!(m.time, 0.0);
    assert_eq!(m.node_disp(2).unwrap()[0], 0.0);
    assert_eq!(m.axial_force(1).unwrap(), 0.0);

    // 之后用正常算法重跑 → 与 golden 第 1 步一致
    let g = golden();
    let w1 = g["values"]["steps"][0].clone();
    let stats = m
        .run_static_with(
            SolverKind::BandGeneral,
            1,
            1.0,
            Algorithm::NewtonRaphson {
                tol: 1e-10,
                max_iter: 30,
            },
        )
        .unwrap();
    assert_eq!(
        stats.iterations,
        vec![w1["iterations"].as_f64().unwrap() as usize]
    );
    assert!((m.node_disp(2).unwrap()[0] - w1["ux"].as_f64().unwrap()).abs() < 1e-12);
}

#[test]
fn algorithm_argument_validation() {
    let mut m = build();
    assert_eq!(
        m.run_static_with(
            SolverKind::BandGeneral,
            1,
            1.0,
            Algorithm::NewtonRaphson {
                tol: 0.0,
                max_iter: 10
            }
        )
        .unwrap_err()
        .code(),
        "badArgs"
    );
    assert_eq!(
        m.run_static_with(
            SolverKind::BandGeneral,
            1,
            1.0,
            Algorithm::NewtonRaphson {
                tol: f64::NAN,
                max_iter: 10
            }
        )
        .unwrap_err()
        .code(),
        "nonFinite"
    );
    assert_eq!(
        m.run_static_with(
            SolverKind::BandGeneral,
            1,
            1.0,
            Algorithm::NewtonRaphson {
                tol: 1e-10,
                max_iter: 0
            }
        )
        .unwrap_err()
        .code(),
        "badArgs"
    );
    // 失败的调用不应改变 time
    assert_eq!(m.time, 0.0);
}
