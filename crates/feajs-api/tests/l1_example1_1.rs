// SPDX-License-Identifier: MIT OR Apache-2.0
//! L1 · Example 1.1 — 端到端对拍：`Session` 建模 → `run_static` → 对比
//! `tests/golden/L1_example1_1.json`（oracle: openseespy 3.8.0）。

use feajs_api::Session;
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L1_example1_1.json"
    ))
    .expect("tests/golden/L1_example1_1.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

/// 跑 Example 1.1（3 杆桁架），返回 (node4 disp, reactions[6], axial[3])。
fn solve_example_1_1(solver: &str) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut m = Session::new(2, 2).unwrap();
    for (tag, x, y) in [
        (1, 0.0, 0.0),
        (2, 144.0, 0.0),
        (3, 168.0, 0.0),
        (4, 72.0, 96.0),
    ] {
        m.add_node(tag, &[x, y]).unwrap();
    }
    for tag in [1, 2, 3] {
        m.fix_node(tag, &[0, 1]).unwrap();
    }
    let steel = Elastic::new(3000.0).unwrap();
    m.add_truss(1, 4, 10.0, Box::new(steel.clone())).unwrap();
    m.add_truss(2, 4, 5.0, Box::new(steel.clone())).unwrap();
    m.add_truss(3, 4, 5.0, Box::new(steel)).unwrap();

    let pat = m.plain_pattern();
    m.nodal_load(pat, 4, vec![100.0, -50.0]).unwrap();

    let stats = m
        .run_static(SolverKind::parse(solver).unwrap(), 1, 1.0)
        .unwrap();
    assert_eq!(stats.steps, 1);
    assert_eq!(stats.iterations, vec![1]);

    let u4 = m.node_disp(4).unwrap();
    let reactions = m.reactions();
    let axial = (1..=3).map(|t| m.axial_force(t).unwrap()).collect();
    (u4, reactions, axial)
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

#[test]
fn example_1_1_matches_golden_all_solvers() {
    let g = golden();
    let v = &g["values"];
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap_or(1e-10);
    let atol = g["tolerance"]["atol"].as_f64().unwrap_or(1e-12);

    let g_disp: Vec<f64> = v["nodeDisp"]["4"]
        .as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect();
    let g_axial: Vec<f64> = (1..=3)
        .map(|t| v["eleAxialForce"][t.to_string()].as_f64().unwrap())
        .collect();
    let mut g_react = Vec::new();
    for t in 1..=3 {
        for c in v["reactions"][t.to_string()].as_array().unwrap() {
            g_react.push(c.as_f64().unwrap());
        }
    }

    let mut reference: Option<(Vec<f64>, Vec<f64>, Vec<f64>)> = None;
    for solver in [
        "bandGeneral",
        "bandSPD",
        "fullGeneral",
        "profileSPD",
        "sparseGeneral",
        "sparseSYM",
    ] {
        let (u4, reactions, axial) = solve_example_1_1(solver);

        for k in 0..2 {
            assert!(
                close(u4[k], g_disp[k], rtol, atol),
                "{solver}: node4.disp[{k}] = {} vs golden {}",
                u4[k],
                g_disp[k]
            );
        }
        for k in 0..6 {
            assert!(
                close(reactions[k], g_react[k], rtol, atol),
                "{solver}: reactions[{k}] = {} vs golden {}",
                reactions[k],
                g_react[k]
            );
        }
        for k in 0..3 {
            assert!(
                close(axial[k], g_axial[k], rtol, atol),
                "{solver}: eleAxialForce[{}] = {} vs golden {}",
                k + 1,
                axial[k],
                g_axial[k]
            );
        }

        // 各 solver 互相一致（更严：1e-12）
        if let Some((ru, rr, ra)) = &reference {
            for k in 0..2 {
                assert!(close(u4[k], ru[k], 1e-12, 1e-12), "{solver} u mismatch");
            }
            for k in 0..6 {
                assert!(
                    close(reactions[k], rr[k], 1e-12, 1e-10),
                    "{solver} R mismatch"
                );
            }
            for k in 0..3 {
                assert!(close(axial[k], ra[k], 1e-12, 1e-10), "{solver} N mismatch");
            }
        } else {
            reference = Some((u4.clone(), reactions.clone(), axial.clone()));
        }
    }
}

#[test]
fn example_1_1_analytic_equilibrium() {
    let (u4, reactions, axial) = solve_example_1_1("bandSPD");
    // 平衡：ΣR = −ΣP = (−100, +50)
    let sum_x: f64 = (0..6).step_by(2).map(|k| reactions[k]).sum();
    let sum_y: f64 = (1..6).step_by(2).map(|k| reactions[k]).sum();
    assert!((sum_x + 100.0).abs() < 1e-9, "ΣRx = {sum_x}");
    assert!((sum_y - 50.0).abs() < 1e-9, "ΣRy = {sum_y}");
    // 1 号杆受拉，2、3 号杆受压（golden 的符号约定）
    assert!(axial[0] > 0.0 && axial[1] < 0.0 && axial[2] < 0.0);
    // 独立解析解：K_red⁻¹ [100, −50]（见 spec §4.2）
    let k11 = 190.24271728019903_f64;
    let k12 = 4.757282719800955_f64;
    let k22 = 295.2427172801991_f64;
    let det = k11 * k22 - k12 * k12;
    let ux = (k22 * 100.0 + k12 * 50.0) / det;
    let uy = (-k12 * 100.0 - k11 * 50.0) / det;
    assert!((u4[0] - ux).abs() < 1e-12);
    assert!((u4[1] - uy).abs() < 1e-12);
}

#[test]
fn nonfinite_guard_singular_and_notfound() {
    let mut m = Session::new(2, 2).unwrap();
    let err = m.add_node(1, &[f64::NAN, 0.0]).unwrap_err();
    assert_eq!(err.code(), "nonFinite");
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();

    // 无约束 → singular
    let steel = Elastic::new(100.0).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(steel)).unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, vec![1.0, 0.0]).unwrap();
    let err = m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap_err();
    assert_eq!(err.code(), "singular");

    // 节点不存在 → notFound（荷载）
    let mut m2 = Session::new(2, 2).unwrap();
    m2.add_node(1, &[0.0, 0.0]).unwrap();
    let err = m2.nodal_load(0, 9, vec![1.0, 0.0]).unwrap_err();
    assert_eq!(err.code(), "notFound");
    // 节点不存在 → notFound（单元）
    let steel2 = Elastic::new(100.0).unwrap();
    let err = m2.add_truss(1, 99, 1.0, Box::new(steel2)).unwrap_err();
    assert_eq!(err.code(), "notFound");
}
