// SPDX-License-Identifier: MIT OR Apache-2.0
//! L2 · PDelta2D — 三种 2D 梁柱单元（`ElasticBeamColumn2D` / `DispBeamColumn2D` / `ForceBeamColumn2D`）×
//! {`Linear2D`, `PDelta2D`}，端到端对拍 `tests/golden/L2_pdelta.json`（oracle: openseespy 3.8.0）。
//!
//! 竖柱 (0,0)-(0,100)，底固支；轴向 −80（Constant 序列，LoadControl 1.0 → t=1），
//! 侧向参考 Fx=1（Linear 序列）+ LoadControl 0.25 × 8 步（t = 1.25 … 3.0）；Newton + tol 1e-9。

use feajs_api::{Algorithm, Constant, IntegrationRule, Integrator, Session};
use feajs_materials::{rect_patch_fibers, Elastic, FiberSection2D};
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L2_pdelta.json"
    ))
    .expect("tests/golden/L2_pdelta.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 30,
    }
}

fn build(kind: &str, pdelta: bool) -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 100.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    match kind {
        "elastic" => {
            m.add_beam2d_with(1, 2, 10.0, 30000.0, 100.0, pdelta)
                .unwrap();
        }
        "disp" => {
            let fibers = rect_patch_fibers(
                -10.0,
                -10.0,
                10.0,
                10.0,
                10,
                1,
                Box::new(Elastic::new(30000.0).unwrap()),
            )
            .unwrap();
            let sec = FiberSection2D::new(fibers).unwrap();
            m.add_disp_beam2d_with(
                1,
                2,
                Box::new(sec),
                IntegrationRule::Lobatto { points: 5 },
                pdelta,
            )
            .unwrap();
        }
        "force" => {
            let fibers = rect_patch_fibers(
                -10.0,
                -10.0,
                10.0,
                10.0,
                10,
                1,
                Box::new(Elastic::new(30000.0).unwrap()),
            )
            .unwrap();
            let sec = FiberSection2D::new(fibers).unwrap();
            m.add_force_beam2d(
                1,
                2,
                Box::new(sec),
                IntegrationRule::Lobatto { points: 5 },
                pdelta,
            )
            .unwrap();
        }
        other => panic!("unknown kind {other}"),
    }
    m
}

fn pdelta_case(kind: &str, pdelta: bool, key: &str) {
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let want = &g["values"][key];

    let mut m = build(kind, pdelta);
    // 1) 轴向 −80（Constant 序列，LoadControl 1.0 → t = 1）
    let p_axial = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p_axial, 2, vec![0.0, -80.0, 0.0]).unwrap();
    let st0 = m
        .run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::LoadControl { step: 1.0 },
            newton(),
        )
        .unwrap();
    assert!(
        close(st0.time, 1.0, 0.0, 1e-12),
        "t after axial = {}",
        st0.time
    );
    let d = m.node_disp(2).unwrap();
    let r = m.reactions();
    let ax = &want["axial"];
    for (i, name) in ["ux", "uy", "rz"].iter().enumerate() {
        let w = ax[*name].as_f64().unwrap();
        assert!(
            close(d[i], w, rtol, atol),
            "{key} axial {name}: {} vs {w}",
            d[i]
        );
    }
    for (i, name) in ["R1x", "R1y", "R1z"].iter().enumerate() {
        let w = ax[*name].as_f64().unwrap();
        assert!(
            close(r[i], w, rtol, atol),
            "{key} axial {name}: {} vs {w}",
            r[i]
        );
    }

    // 2) 侧向 Fx=1（Linear）+ LoadControl 0.25 × 8
    let p_lat = m.plain_pattern();
    m.nodal_load(p_lat, 2, vec![1.0, 0.0, 0.0]).unwrap();
    let steps = want["steps"].as_array().unwrap();
    assert_eq!(steps.len(), 8);
    for (k, w) in steps.iter().enumerate() {
        let st = m
            .run_with(
                SolverKind::BandGeneral,
                1,
                Integrator::LoadControl { step: 0.25 },
                newton(),
            )
            .unwrap();
        let d = m.node_disp(2).unwrap();
        let r = m.reactions();
        let get = |key: &str| w[key].as_f64().unwrap();
        let n = k + 1;
        assert!(
            close(st.time, get("t"), rtol, atol),
            "{key} step {n}: t {} vs {}",
            st.time,
            get("t")
        );
        for (i, name) in ["ux", "uy", "rz"].iter().enumerate() {
            assert!(
                close(d[i], get(name), rtol, atol),
                "{key} step {n}: {name} {} vs {}",
                d[i],
                get(name)
            );
        }
        for (i, name) in ["R1x", "R1y", "R1z"].iter().enumerate() {
            assert!(
                close(r[i], get(name), rtol, atol),
                "{key} step {n}: {name} {} vs {}",
                r[i],
                get(name)
            );
        }
    }
}

#[test]
fn elastic_linear_matches_golden() {
    pdelta_case("elastic", false, "elastic_linear");
}

#[test]
fn elastic_pdelta_matches_golden() {
    pdelta_case("elastic", true, "elastic_pdelta");
}

#[test]
fn disp_linear_matches_golden() {
    pdelta_case("disp", false, "disp_linear");
}

#[test]
fn disp_pdelta_matches_golden() {
    pdelta_case("disp", true, "disp_pdelta");
}

#[test]
fn force_linear_matches_golden() {
    pdelta_case("force", false, "force_linear");
}

#[test]
fn force_pdelta_matches_golden() {
    pdelta_case("force", true, "force_pdelta");
}

#[test]
fn pdelta_changes_lateral_response_but_not_axial() {
    // PDelta 只影响横向：轴压 −80 时 lateral ux 变大（几何软化），uy 不变
    let mut lin = build("elastic", false);
    let mut pd = build("elastic", true);
    for m in [&mut lin, &mut pd] {
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 2, vec![0.0, -80.0, 0.0]).unwrap();
        m.run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::LoadControl { step: 1.0 },
            newton(),
        )
        .unwrap();
        let p2 = m.plain_pattern();
        m.nodal_load(p2, 2, vec![1.0, 0.0, 0.0]).unwrap();
        m.run_with(
            SolverKind::BandGeneral,
            4,
            Integrator::LoadControl { step: 0.25 },
            newton(),
        )
        .unwrap();
    }
    let ul = lin.node_disp(2).unwrap();
    let up = pd.node_disp(2).unwrap();
    assert!(
        (ul[1] - up[1]).abs() < 1e-12,
        "uy must be equal: {} vs {}",
        ul[1],
        up[1]
    );
    assert!(
        up[0] > ul[0],
        "PDelta must increase lateral disp: {} vs {}",
        up[0],
        ul[0]
    );
    // 比例：K_lat,linear / K_lat,pdelta = (3EI/L³) / (3EI/L³ + N/L)；此处 N = −80, L=100 → 9/(9−0.8)
    let ratio = up[0] / ul[0];
    let want = 9.0 / 8.2;
    assert!((ratio - want).abs() < 1e-9, "ratio {ratio} vs {want}");
}
