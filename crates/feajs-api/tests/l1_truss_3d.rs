// SPDX-License-Identifier: MIT OR Apache-2.0
//! L1 · 3D 桁架 — 端到端对拍（ndm=3, ndf=3）：`Session` → `run_static` → 对比
//! `tests/golden/L1_truss_3d.json`（oracle: openseespy 3.8.0）。

use feajs_api::Session;
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L1_truss_3d.json"
    ))
    .expect("tests/golden/L1_truss_3d.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

/// 3 杆空间桁架（三脚架）：底 1,2,3 固定，顶点 4 受 (10, −5, −20)。
fn solve_truss_3d(solver: &str) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut m = Session::new(3, 3).unwrap();
    for (tag, x, y, z) in [
        (1, 0.0, 0.0, 0.0),
        (2, 4.0, 0.0, 0.0),
        (3, 0.0, 4.0, 0.0),
        (4, 1.5, 1.5, 3.0),
    ] {
        m.add_node(tag, &[x, y, z]).unwrap();
    }
    for tag in [1, 2, 3] {
        m.fix_node(tag, &[0, 1, 2]).unwrap();
    }
    let steel = Elastic::new(29000.0).unwrap();
    m.add_truss(1, 4, 2.0, Box::new(steel.clone())).unwrap();
    m.add_truss(2, 4, 1.5, Box::new(steel.clone())).unwrap();
    m.add_truss(3, 4, 1.5, Box::new(steel)).unwrap();

    let pat = m.plain_pattern();
    m.nodal_load(pat, 4, vec![10.0, -5.0, -20.0]).unwrap();

    let stats = m
        .run_static(SolverKind::parse(solver).unwrap(), 1, 1.0)
        .unwrap();
    assert_eq!(stats.iterations, vec![1]);

    let u4 = m.node_disp(4).unwrap();
    let reactions = m.reactions(); // 节点 1..4 × 3 dofs = 12 个
    let axial = (1..=3).map(|t| m.axial_force(t).unwrap()).collect();
    (u4, reactions, axial)
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

#[test]
fn truss_3d_matches_golden() {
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

    for solver in [
        "bandGeneral",
        "bandSPD",
        "fullGeneral",
        "profileSPD",
        "sparseGeneral",
        "sparseSYM",
    ] {
        let (u4, reactions, axial) = solve_truss_3d(solver);
        for k in 0..3 {
            assert!(
                close(u4[k], g_disp[k], rtol, atol),
                "{solver}: u4[{k}] = {} vs golden {}",
                u4[k],
                g_disp[k]
            );
        }
        // reactions: 节点 1,2,3 的 3 dof（节点 4 是自由 dof，≈0）
        for k in 0..9 {
            assert!(
                close(reactions[k], g_react[k], rtol, atol),
                "{solver}: R[{k}] = {} vs golden {}",
                reactions[k],
                g_react[k]
            );
        }
        for k in 0..3 {
            assert!(
                close(axial[k], g_axial[k], rtol, atol),
                "{solver}: N[{}] = {} vs golden {}",
                k + 1,
                axial[k],
                g_axial[k]
            );
        }
        // 平衡：ΣR + ΣP = 0（P = (10, −5, −20) 仅在节点 4）
        let sx: f64 = (0..12).step_by(3).map(|k| reactions[k]).sum();
        let sy: f64 = (1..12).step_by(3).map(|k| reactions[k]).sum();
        let sz: f64 = (2..12).step_by(3).map(|k| reactions[k]).sum();
        assert!((sx + 10.0).abs() < 1e-8, "ΣRx = {sx}");
        assert!((sy - 5.0).abs() < 1e-8, "ΣRy = {sy}");
        assert!((sz - 20.0).abs() < 1e-8, "ΣRz = {sz}");
    }
}
