// SPDX-License-Identifier: MIT OR Apache-2.0
//! L4 · 3D 实体（M4-02）—— `Brick` / `SSPbrick` / `SSPquad` + 3D `eleLoad` + `stress()/strain()`。
//!
//! - 端到端对拍 `tests/golden/L4_continuum_3d.json`（oracle: openseespy 3.8.0，9 case）：
//!   `example8_1`（Example 8.1 3D 砖悬臂）· `brick_body_distorted` · `brick_face_load` ·
//!   `sspbrick_cube_body` · `sspbrick_distorted_face` · `sspbrick_nodal_cube` ·
//!   `sspquad_square_body` · `sspquad_distorted_face` · `sspquad_nodal_square`。
//! - patch test（常应变场 → 位移误差 ≤ 1e-12）· 3D `eleLoad` 校验/等价节点荷载 ·
//!   构造/查询校验。

#![allow(clippy::needless_range_loop)]

use feajs_api::{EleLoad, Session, StressForm};
use feajs_materials::ElasticIsotropic;
use feajs_numerics::SolverKind;
use serde_json::Value;

fn golden() -> Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L4_continuum_3d.json"
    ))
    .expect("tests/golden/L4_continuum_3d.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn form_from(name: &str) -> StressForm {
    match name {
        "PlaneStress" => StressForm::PlaneStress,
        "PlaneStrain" => StressForm::PlaneStrain,
        other => panic!("unknown form {other}"),
    }
}

fn build_from_spec(spec: &Value) -> Session {
    let ndm = spec["ndm"].as_u64().unwrap() as usize;
    let ndf = spec["ndf"].as_u64().unwrap() as usize;
    let mut m = Session::new(ndm, ndf).unwrap();
    let nodes = spec["nodes"].as_array().unwrap();
    for (i, node) in nodes.iter().enumerate() {
        let tag = (i + 1) as i32;
        let coords: Vec<f64> = node
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_f64().unwrap())
            .collect();
        m.add_node(tag, &coords).unwrap();
    }
    for fix in spec["fix"].as_array().unwrap() {
        let tag = fix[0].as_i64().unwrap() as i32;
        let dofs: Vec<usize> = fix[1]
            .as_array()
            .unwrap()
            .iter()
            .map(|d| d.as_u64().unwrap() as usize)
            .collect();
        m.fix_node(tag, &dofs).unwrap();
    }
    let e = spec["E"].as_f64().unwrap();
    let nu = spec["nu"].as_f64().unwrap();
    let el_type = spec["element_type"].as_str().unwrap();
    let form = spec
        .get("type")
        .and_then(|v| v.as_str())
        .map(form_from)
        .unwrap_or(StressForm::PlaneStress);
    let thickness = spec["thickness"].as_f64().unwrap_or(1.0);
    for (k, el) in spec["elements"].as_array().unwrap().iter().enumerate() {
        let tags: Vec<i32> = el
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_i64().unwrap() as i32)
            .collect();
        let mat = Box::new(ElasticIsotropic::new(e, nu).unwrap());
        let tag = match el_type {
            "Brick" => {
                assert_eq!(tags.len(), 8);
                m.add_brick(
                    [
                        tags[0], tags[1], tags[2], tags[3], tags[4], tags[5], tags[6], tags[7],
                    ],
                    mat,
                )
            }
            "SSPbrick" => {
                assert_eq!(tags.len(), 8);
                m.add_ssp_brick(
                    [
                        tags[0], tags[1], tags[2], tags[3], tags[4], tags[5], tags[6], tags[7],
                    ],
                    mat,
                )
            }
            "SSPquad" => {
                assert_eq!(tags.len(), 4);
                m.add_ssp_quad([tags[0], tags[1], tags[2], tags[3]], thickness, form, mat)
            }
            other => panic!("unknown element type {other}"),
        }
        .unwrap();
        assert_eq!(tag, (k + 1) as i32, "auto tags are sequential");
    }
    let series = spec
        .get("series")
        .and_then(|v| v.as_str())
        .unwrap_or("Constant");
    let p = match series {
        "Linear" => m.plain_pattern_with(Box::new(feajs_api::Linear::default())),
        "Constant" => m.plain_pattern_with(Box::new(feajs_api::Constant::new(1.0))),
        other => panic!("unknown series {other}"),
    };
    for ld in spec["nodal_loads"].as_array().unwrap() {
        let tag = ld[0].as_i64().unwrap() as i32;
        let vals: Vec<f64> = ld
            .as_array()
            .unwrap()
            .iter()
            .skip(1)
            .map(|v| v.as_f64().unwrap())
            .collect();
        m.nodal_load(p, tag, vals).unwrap();
    }
    for ld in spec["ele_loads"].as_array().unwrap() {
        let tag = ld["element"].as_i64().unwrap() as i32;
        let vals: Vec<f64> = ld["values"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_f64().unwrap())
            .collect();
        let load = match ld["type"].as_str().unwrap() {
            "bodyForce" => EleLoad::BodyForce { values: vals },
            "surfaceLoad" => {
                let idx = ld
                    .get("edge")
                    .or_else(|| ld.get("face"))
                    .and_then(|v| v.as_u64())
                    .expect("surfaceLoad edge/face") as usize;
                EleLoad::SurfaceLoad {
                    edge: idx,
                    values: vals,
                }
            }
            other => panic!("unknown ele load {other}"),
        };
        m.ele_load(p, tag, load).unwrap();
    }
    m
}

fn check_case(g: &Value, name: &str) {
    let spec = &g["values"][name];
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let ndf = spec["ndf"].as_u64().unwrap() as usize;
    let steps = spec["steps"].as_u64().unwrap() as usize;
    let mut m = build_from_spec(spec);
    m.run_static(SolverKind::BandGeneral, steps, 1.0)
        .unwrap_or_else(|e| panic!("{name}: static solve failed: {e}"));

    // 位移
    let u_g = spec["u"].as_array().unwrap();
    for (i, row) in u_g.iter().enumerate() {
        let tag = (i + 1) as i32;
        let u = m.node_disp(tag).unwrap();
        for d in 0..ndf {
            let want = row[d].as_f64().unwrap();
            assert!(
                close(u[d], want, rtol, atol),
                "{name}: node {tag} dof {d} u = {} vs golden {want}",
                u[d]
            );
        }
    }
    // 反力
    let r_g = spec["reactions"].as_array().unwrap();
    let r = m.reactions();
    for (i, row) in r_g.iter().enumerate() {
        for d in 0..ndf {
            let want = row[d].as_f64().unwrap();
            let got = r[i * ndf + d];
            assert!(
                close(got, want, rtol, atol),
                "{name}: node {} dof {d} reaction = {got} vs golden {want}",
                i + 1
            );
        }
    }
    let ne = spec["elements"].as_array().unwrap().len();
    if let Some(stress_g) = spec.get("stress") {
        assert_eq!(stress_g.as_array().unwrap().len(), ne);
        for (k, row) in stress_g.as_array().unwrap().iter().enumerate() {
            let tag = (k + 1) as i32;
            let got = m.element_stress(tag).unwrap();
            let want: Vec<f64> = row
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_f64().unwrap())
                .collect();
            assert_eq!(got.len(), want.len(), "{name}: stress len element {tag}");
            for j in 0..want.len() {
                assert!(
                    close(got[j], want[j], rtol, atol),
                    "{name}: element {tag} stress[{j}] = {} vs golden {}",
                    got[j],
                    want[j]
                );
            }
        }
    }
    if let Some(strain_g) = spec.get("strain") {
        assert_eq!(strain_g.as_array().unwrap().len(), ne);
        for (k, row) in strain_g.as_array().unwrap().iter().enumerate() {
            let tag = (k + 1) as i32;
            let got = m.element_strain(tag).unwrap();
            let want: Vec<f64> = row
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_f64().unwrap())
                .collect();
            assert_eq!(got.len(), want.len(), "{name}: strain len element {tag}");
            for j in 0..want.len() {
                assert!(
                    close(got[j], want[j], rtol, atol),
                    "{name}: element {tag} strain[{j}] = {} vs golden {}",
                    got[j],
                    want[j]
                );
            }
        }
    }
    if let Some(forces_g) = spec.get("forces") {
        assert_eq!(forces_g.as_array().unwrap().len(), ne);
        for (k, row) in forces_g.as_array().unwrap().iter().enumerate() {
            let tag = (k + 1) as i32;
            let got = m.element_force(tag).unwrap();
            let want: Vec<f64> = row
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_f64().unwrap())
                .collect();
            assert_eq!(got.len(), want.len(), "{name}: forces len element {tag}");
            for j in 0..want.len() {
                assert!(
                    close(got[j], want[j], rtol, atol),
                    "{name}: element {tag} force[{j}] = {} vs golden {}",
                    got[j],
                    want[j]
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 1. Golden 对拍
// ---------------------------------------------------------------------------

#[test]
fn example8_1_matches_golden() {
    let g = golden();
    check_case(&g, "example8_1");
    // 反力总和 = −总外载：5 步 × (0.1, 0.1, 0) → ΣR = (−0.5, −0.5, 0)
    let spec = &g["values"]["example8_1"];
    let mut m = build_from_spec(spec);
    m.run_static(SolverKind::BandGeneral, 5, 1.0).unwrap();
    let r = m.reactions();
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut sz = 0.0;
    for chunk in r.chunks(3) {
        sx += chunk[0];
        sy += chunk[1];
        sz += chunk[2];
    }
    assert!(
        (sx + 0.5).abs() < 1e-9 && (sy + 0.5).abs() < 1e-9 && sz.abs() < 1e-9,
        "ΣR = ({sx},{sy},{sz})"
    );
}

#[test]
fn brick_cases_match_golden() {
    let g = golden();
    for name in ["brick_body_distorted", "brick_face_load"] {
        check_case(&g, name);
    }
}

#[test]
fn sspbrick_cases_match_golden() {
    let g = golden();
    for name in [
        "sspbrick_cube_body",
        "sspbrick_distorted_face",
        "sspbrick_nodal_cube",
    ] {
        check_case(&g, name);
    }
}

#[test]
fn sspquad_cases_match_golden() {
    let g = golden();
    for name in [
        "sspquad_square_body",
        "sspquad_distorted_face",
        "sspquad_nodal_square",
    ] {
        check_case(&g, name);
    }
}

// ---------------------------------------------------------------------------
// 2. Patch tests（常应变精确解 ≤ 1e-12）
// ---------------------------------------------------------------------------

#[test]
fn brick_uniform_tension_patch_test_1e12() {
    // 2×1×1 网格（12 节点 / 2 个 Brick），E=1000, nu=0.3，右端 x=2 面均布 σ0=5。
    let e = 1000.0;
    let nu = 0.3;
    let sigma0 = 5.0;
    let mut m = Session::new(3, 3).unwrap();
    let mut tags = [[[0i32; 2]; 2]; 3]; // [i][j][k]
    for i in 0..3 {
        for j in 0..2 {
            for k in 0..2 {
                let tag = (1 + i + 3 * j + 6 * k) as i32;
                tags[i][j][k] = tag;
                m.add_node(tag, &[i as f64, j as f64, k as f64]).unwrap();
            }
        }
    }
    // 左端 x=0 面 ux=0；node 1 全固定，node 4(0,1,0) uz=0 + ux=0，node 7(0,0,1) ux=0，node10 ux=0
    m.fix_node(tags[0][0][0], &[0, 1, 2]).unwrap();
    m.fix_node(tags[0][1][0], &[0, 2]).unwrap();
    m.fix_node(tags[0][0][1], &[0]).unwrap();
    m.fix_node(tags[0][1][1], &[0]).unwrap();
    let mat = ElasticIsotropic::new(e, nu).unwrap();
    let left = m
        .add_brick(
            [
                tags[0][0][0],
                tags[1][0][0],
                tags[1][1][0],
                tags[0][1][0],
                tags[0][0][1],
                tags[1][0][1],
                tags[1][1][1],
                tags[0][1][1],
            ],
            Box::new(mat.clone()),
        )
        .unwrap();
    let right = m
        .add_brick(
            [
                tags[1][0][0],
                tags[2][0][0],
                tags[2][1][0],
                tags[1][1][0],
                tags[1][0][1],
                tags[2][0][1],
                tags[2][1][1],
                tags[1][1][1],
            ],
            Box::new(mat),
        )
        .unwrap();
    let p = m.plain_pattern_with(Box::new(feajs_api::Constant::new(1.0)));
    // 右块面 4（x=+1 局部面）→ 全局 x=2 面，traction [σ0,0,0]，面积 1
    m.ele_load(
        p,
        right,
        EleLoad::SurfaceLoad {
            edge: 4,
            values: vec![sigma0, 0.0, 0.0],
        },
    )
    .unwrap();
    let _ = left;
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let ex = sigma0 / e;
    let ey = -nu * sigma0 / e;
    for i in 0..3 {
        for j in 0..2 {
            for k in 0..2 {
                let tag = tags[i][j][k];
                let u = m.node_disp(tag).unwrap();
                let x = i as f64;
                let y = j as f64;
                let z = k as f64;
                assert!((u[0] - ex * x).abs() < 1e-12, "ux at {tag}: {}", u[0]);
                assert!((u[1] - ey * y).abs() < 1e-12, "uy at {tag}: {}", u[1]);
                assert!((u[2] - ey * z).abs() < 1e-12, "uz at {tag}: {}", u[2]);
            }
        }
    }
    for tag in [1, 2] {
        let s = m.element_stress(tag).unwrap();
        let eps = m.element_strain(tag).unwrap();
        assert_eq!(s.len(), 48);
        assert_eq!(eps.len(), 48);
        for gp in 0..8 {
            let base = 6 * gp;
            assert!((s[base] - sigma0).abs() < 1e-8);
            for j in 1..6 {
                assert!(s[base + j].abs() < 1e-8, "stress[{j}] = {}", s[base + j]);
            }
            assert!((eps[base] - ex).abs() < 1e-11);
            assert!((eps[base + 1] - ey).abs() < 1e-11);
            assert!((eps[base + 2] - ey).abs() < 1e-11);
            for j in 3..6 {
                assert!(eps[base + j].abs() < 1e-11);
            }
        }
    }
}

#[test]
fn sspbrick_uniform_tension_patch_test_1e12() {
    // 同 Brick 的 2×1×1 网格，SSPbrick（单点稳定化）也应通过常应变 patch test。
    let e = 1000.0;
    let nu = 0.3;
    let sigma0 = 5.0;
    let mut m = Session::new(3, 3).unwrap();
    let mut tags = [[[0i32; 2]; 2]; 3];
    for i in 0..3 {
        for j in 0..2 {
            for k in 0..2 {
                let tag = (1 + i + 3 * j + 6 * k) as i32;
                tags[i][j][k] = tag;
                m.add_node(tag, &[i as f64, j as f64, k as f64]).unwrap();
            }
        }
    }
    m.fix_node(tags[0][0][0], &[0, 1, 2]).unwrap();
    m.fix_node(tags[0][1][0], &[0, 2]).unwrap();
    m.fix_node(tags[0][0][1], &[0]).unwrap();
    m.fix_node(tags[0][1][1], &[0]).unwrap();
    let mat = ElasticIsotropic::new(e, nu).unwrap();
    let _left = m
        .add_ssp_brick(
            [
                tags[0][0][0],
                tags[1][0][0],
                tags[1][1][0],
                tags[0][1][0],
                tags[0][0][1],
                tags[1][0][1],
                tags[1][1][1],
                tags[0][1][1],
            ],
            Box::new(mat.clone()),
        )
        .unwrap();
    let right = m
        .add_ssp_brick(
            [
                tags[1][0][0],
                tags[2][0][0],
                tags[2][1][0],
                tags[1][1][0],
                tags[1][0][1],
                tags[2][0][1],
                tags[2][1][1],
                tags[1][1][1],
            ],
            Box::new(mat),
        )
        .unwrap();
    let p = m.plain_pattern_with(Box::new(feajs_api::Constant::new(1.0)));
    m.ele_load(
        p,
        right,
        EleLoad::SurfaceLoad {
            edge: 4,
            values: vec![sigma0, 0.0, 0.0],
        },
    )
    .unwrap();
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let ex = sigma0 / e;
    let ey = -nu * sigma0 / e;
    for i in 0..3 {
        for j in 0..2 {
            for k in 0..2 {
                let tag = tags[i][j][k];
                let u = m.node_disp(tag).unwrap();
                let x = i as f64;
                let y = j as f64;
                let z = k as f64;
                assert!((u[0] - ex * x).abs() < 1e-12, "ux at {tag}: {}", u[0]);
                assert!((u[1] - ey * y).abs() < 1e-12, "uy at {tag}: {}", u[1]);
                assert!((u[2] - ey * z).abs() < 1e-12, "uz at {tag}: {}", u[2]);
            }
        }
    }
    for tag in [1, 2] {
        let s = m.element_stress(tag).unwrap();
        let eps = m.element_strain(tag).unwrap();
        assert_eq!(s.len(), 6);
        assert_eq!(eps.len(), 6);
        assert!((s[0] - sigma0).abs() < 1e-8, "stress = {:?}", s);
        for j in 1..6 {
            assert!(s[j].abs() < 1e-8, "stress[{j}] = {}", s[j]);
        }
        assert!((eps[0] - ex).abs() < 1e-11);
        assert!((eps[1] - ey).abs() < 1e-11);
        assert!((eps[2] - ey).abs() < 1e-11);
        for j in 3..6 {
            assert!(eps[j].abs() < 1e-11);
        }
    }
}

#[test]
fn sspquad_uniform_tension_patch_test_1e12() {
    // 2×1 网格（6 节点 / 2 个 SSPquad），PlaneStress，t=1.2，右端 edge 2 均布 σ0=5。
    let e = 1000.0;
    let nu = 0.3;
    let sigma0 = 5.0;
    let t = 1.2;
    let mut m = Session::new(2, 2).unwrap();
    let coords = [
        (0.0, 0.0),
        (1.0, 0.0),
        (2.0, 0.0),
        (0.0, 1.0),
        (1.0, 1.0),
        (2.0, 1.0),
    ];
    for (i, (x, y)) in coords.iter().enumerate() {
        m.add_node((i + 1) as i32, &[*x, *y]).unwrap();
    }
    // 左端 ux=0；node 1 同时 uy=0（消刚体）
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(4, &[0]).unwrap();
    let mat = ElasticIsotropic::new(e, nu).unwrap();
    let _left = m
        .add_ssp_quad(
            [1, 2, 5, 4],
            t,
            StressForm::PlaneStress,
            Box::new(mat.clone()),
        )
        .unwrap();
    let right = m
        .add_ssp_quad([2, 3, 6, 5], t, StressForm::PlaneStress, Box::new(mat))
        .unwrap();
    let p = m.plain_pattern_with(Box::new(feajs_api::Constant::new(1.0)));
    m.ele_load(
        p,
        right,
        EleLoad::SurfaceLoad {
            edge: 2,
            values: vec![sigma0, 0.0],
        },
    )
    .unwrap();
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let ex = sigma0 / e;
    let ey = -nu * sigma0 / e;
    for (i, (x, y)) in coords.iter().enumerate() {
        let u = m.node_disp((i + 1) as i32).unwrap();
        assert!((u[0] - ex * x).abs() < 1e-12, "ux at {}: {}", i + 1, u[0]);
        assert!((u[1] - ey * y).abs() < 1e-12, "uy at {}: {}", i + 1, u[1]);
    }
    for tag in [1, 2] {
        let s = m.element_stress(tag).unwrap();
        let eps = m.element_strain(tag).unwrap();
        assert_eq!(s.len(), 3);
        assert_eq!(eps.len(), 3);
        assert!((s[0] - sigma0).abs() < 1e-8);
        assert!(s[1].abs() < 1e-8 && s[2].abs() < 1e-8);
        assert!((eps[0] - ex).abs() < 1e-11);
        assert!((eps[1] - ey).abs() < 1e-11);
        assert!(eps[2].abs() < 1e-11);
    }
}

// ---------------------------------------------------------------------------
// 3. 3D eleLoad 等价荷载 / 校验；构造/查询校验
// ---------------------------------------------------------------------------

#[test]
fn ele_load_equivalents_and_validation_3d() {
    // 单位立方体 Brick，面 4（x=+1，面积 1）surfaceLoad [1,2,3] 等价节点力 = 每节点 [0.25,0.5,0.75]
    let mut m = Session::new(3, 3).unwrap();
    let coords = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        m.add_node((i + 1) as i32, c).unwrap();
    }
    for t in 1..=4 {
        m.fix_node(t, &[0, 1, 2]).unwrap();
    }
    let mat = ElasticIsotropic::new(1000.0, 0.3).unwrap();
    let el = m
        .add_brick([1, 2, 3, 4, 5, 6, 7, 8], Box::new(mat.clone()))
        .unwrap();
    let p = m.plain_pattern_with(Box::new(feajs_api::Constant::new(1.0)));
    m.ele_load(
        p,
        el,
        EleLoad::SurfaceLoad {
            edge: 4,
            values: vec![1.0, 2.0, 3.0],
        },
    )
    .unwrap();
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let r = m.reactions();
    // 总反力 = −总外载 = −(面积 1 × [1,2,3]) = (−1,−2,−3)
    let mut sum = [0.0f64; 3];
    for chunk in r.chunks(3) {
        for d in 0..3 {
            sum[d] += chunk[d];
        }
    }
    assert!(
        (sum[0] + 1.0).abs() < 1e-9 && (sum[1] + 2.0).abs() < 1e-9 && (sum[2] + 3.0).abs() < 1e-9,
        "ΣR = {sum:?}"
    );
    // 等价节点力：面 4 节点 [2,3,7,6]（1-based）各 0.25×[1,2,3]；与显式节点荷载模型逐点对拍
    let mut m_ref = Session::new(3, 3).unwrap();
    for (i, c) in coords.iter().enumerate() {
        m_ref.add_node((i + 1) as i32, c).unwrap();
    }
    for t in 1..=4 {
        m_ref.fix_node(t, &[0, 1, 2]).unwrap();
    }
    let _ = m_ref
        .add_brick([1, 2, 3, 4, 5, 6, 7, 8], Box::new(mat.clone()))
        .unwrap();
    let p_ref = m_ref.plain_pattern_with(Box::new(feajs_api::Constant::new(1.0)));
    for tag in [2, 3, 6, 7] {
        m_ref.nodal_load(p_ref, tag, vec![0.25, 0.5, 0.75]).unwrap();
    }
    m_ref.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    for tag in 1..=8 {
        let ua = m.node_disp(tag).unwrap();
        let ub = m_ref.node_disp(tag).unwrap();
        for d in 0..3 {
            assert!((ua[d] - ub[d]).abs() < 1e-12, "node {tag} dof {d} mismatch");
        }
    }
    // 错误：face 0/7、values 长度 ≠ ndm、NaN
    assert!(matches!(
        m.ele_load(
            p,
            el,
            EleLoad::SurfaceLoad {
                edge: 0,
                values: vec![1.0, 0.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            el,
            EleLoad::SurfaceLoad {
                edge: 7,
                values: vec![1.0, 0.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            el,
            EleLoad::SurfaceLoad {
                edge: 1,
                values: vec![1.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            el,
            EleLoad::BodyForce {
                values: vec![1.0, f64::NAN, 0.0]
            }
        ),
        Err(feajs_core::FeaError::NonFinite(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            el,
            EleLoad::BodyForce {
                values: vec![1.0, 2.0]
            }
        ),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    // 无依赖：用另一模型检查静力平衡（底面固定，体重 b 的总反力 = −b）
    let mut m2 = Session::new(3, 3).unwrap();
    for (i, c) in coords.iter().enumerate() {
        m2.add_node((i + 1) as i32, c).unwrap();
    }
    for t in 1..=4 {
        m2.fix_node(t, &[0, 1, 2]).unwrap();
    }
    let el2 = m2
        .add_ssp_brick(
            [1, 2, 3, 4, 5, 6, 7, 8],
            Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap()),
        )
        .unwrap();
    let p2 = m2.plain_pattern_with(Box::new(feajs_api::Constant::new(1.0)));
    m2.ele_load(
        p2,
        el2,
        EleLoad::BodyForce {
            values: vec![8.0, -4.0, 2.0],
        },
    )
    .unwrap();
    m2.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let r2 = m2.reactions();
    let mut sum = [0.0f64; 3];
    for chunk in r2.chunks(3) {
        for d in 0..3 {
            sum[d] += chunk[d];
        }
    }
    assert!(
        (sum[0] + 8.0).abs() < 1e-9 && (sum[1] - 4.0).abs() < 1e-9 && (sum[2] + 2.0).abs() < 1e-9,
        "SSPbrick body ΣR = {sum:?}"
    );
}

#[test]
fn construction_and_query_validation_3d() {
    // 3D 模型
    let mut m = Session::new(3, 3).unwrap();
    let coords = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ];
    for (i, c) in coords.iter().enumerate() {
        m.add_node((i + 1) as i32, c).unwrap();
    }
    // 重复节点 / 顺时针 / 缺节点 / 维度错误
    let mat = || Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap());
    assert!(matches!(
        m.add_brick([1, 1, 3, 4, 5, 6, 7, 8], mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.add_ssp_brick([1, 1, 3, 4, 5, 6, 7, 8], mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    // 底面 1-2-3-4 逆序（1,4,3,2）→ 翻转
    assert!(matches!(
        m.add_brick([1, 4, 3, 2, 5, 8, 7, 6], mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.add_ssp_brick([1, 4, 3, 2, 5, 8, 7, 6], mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.add_brick([1, 2, 3, 4, 5, 6, 7, 99], mat()),
        Err(feajs_core::FeaError::NotFound { .. })
    ));
    assert!(matches!(
        m.add_ssp_brick([1, 2, 3, 4, 5, 6, 7, 99], mat()),
        Err(feajs_core::FeaError::NotFound { .. })
    ));
    // 2D 模型上添加 3D 单元 / 3D 模型上添加 2D 单元 → badArgs
    let mut m2 = Session::new(2, 2).unwrap();
    let qcoords = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
    for (i, (x, y)) in qcoords.iter().enumerate() {
        m2.add_node((i + 1) as i32, &[*x, *y]).unwrap();
    }
    let mat_dummy = || Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap());
    assert!(matches!(
        m2.add_brick([1, 2, 3, 4, 1, 2, 3, 4], mat_dummy()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m2.add_ssp_brick([1, 2, 3, 4, 1, 2, 3, 4], mat_dummy()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    // SSPquad 在 3D 模型 → badArgs
    assert!(matches!(
        m.add_ssp_quad([1, 2, 3, 4], 1.0, StressForm::PlaneStress, mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    // 正常添加后查询长度
    let e = m.add_brick([1, 2, 3, 4, 5, 6, 7, 8], mat()).unwrap();
    assert_eq!(m.element_stress(e).unwrap().len(), 48);
    assert_eq!(m.element_strain(e).unwrap().len(), 48);
    assert_eq!(m.element_force(e).unwrap().len(), 24);
    let e2 = m.add_ssp_brick([1, 2, 3, 4, 5, 6, 7, 8], mat()).unwrap();
    assert_eq!(m.element_stress(e2).unwrap().len(), 6);
    assert_eq!(m.element_strain(e2).unwrap().len(), 6);
    assert_eq!(m.element_force(e2).unwrap().len(), 24);
    // 2D SSPquad 在 2D 模型
    let q = m2
        .add_ssp_quad([1, 2, 3, 4], 1.0, StressForm::PlaneStress, mat())
        .unwrap();
    assert_eq!(m2.element_stress(q).unwrap().len(), 3);
    assert_eq!(m2.element_strain(q).unwrap().len(), 3);
    assert_eq!(m2.element_force(q).unwrap().len(), 8);
    // 查询未知单元 → notFound
    assert!(matches!(
        m.element_stress(99),
        Err(feajs_core::FeaError::NotFound { .. })
    ));
}
