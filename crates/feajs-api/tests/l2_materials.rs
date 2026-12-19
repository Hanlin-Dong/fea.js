// SPDX-License-Identifier: MIT OR Apache-2.0
//! L2 · Materials `ElasticPP` / `Steel02` — 单杆位移控制循环，对拍 `tests/golden/L2_materials.json`
//! （oracle: openseespy 3.8.0）。

use feajs_api::{Algorithm, Integrator, Session};
use feajs_materials::{Elastic, ElasticPP, Steel02};
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L2_materials.json"
    ))
    .expect("tests/golden/L2_materials.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn model(mat: Box<dyn feajs_core::UniaxialMaterial>) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.add_node(3, &[1.0, 1.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(3, &[0, 1]).unwrap();
    m.add_truss(1, 2, 1.0, mat).unwrap();
    m.add_truss(2, 3, 1.0, Box::new(Elastic::new(1000.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m
}

fn run_case(mat: Box<dyn feajs_core::UniaxialMaterial>, key: &str) {
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let case = &g["values"][key];
    let steps = case["steps"].as_array().unwrap();
    let segments: Vec<(f64, usize)> = case["segments"]
        .as_array()
        .unwrap()
        .iter()
        .map(|s| (s[0].as_f64().unwrap(), s[1].as_u64().unwrap() as usize))
        .collect();
    let mut m = model(mat);
    let alg = Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 30,
    };
    let mut k = 0usize;
    for &(du, count) in &segments {
        let integrator = Integrator::DisplacementControl {
            node: 2,
            dof: 0,
            step: du,
        };
        for _ in 0..count {
            let st = m
                .run_with(SolverKind::BandGeneral, 1, integrator, alg)
                .unwrap();
            let w = &steps[k];
            let u = m.node_disp(2).unwrap()[0];
            let n = m.axial_force(1).unwrap();
            let wu = w["u"].as_f64().unwrap();
            let wn = w["N"].as_f64().unwrap();
            let wt = w["t"].as_f64().unwrap();
            assert!(close(u, wu, rtol, atol), "{key} step {k}: u {u} vs {wu}");
            assert!(close(n, wn, rtol, atol), "{key} step {k}: N {n} vs {wn}");
            assert!(
                close(st.time, wt, rtol, atol),
                "{key} step {k}: t {} vs {wt}",
                st.time
            );
            k += 1;
        }
    }
    assert_eq!(k, steps.len());
}

#[test]
fn elastic_pp_cycle_matches_golden() {
    run_case(
        Box::new(ElasticPP::new(1000.0, 0.01, -0.02, 0.0).unwrap()),
        "elastic_pp",
    );
}

#[test]
fn steel02_cycle_matches_golden() {
    run_case(
        Box::new(Steel02::new(60.0, 29000.0, 0.01, 15.0, 0.925, 0.15).unwrap()),
        "steel02",
    );
}
