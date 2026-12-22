// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-11 · `TwoNodeLink` 两节点连接单元（2D / 3D，按局部方向配单轴材料）测试（clean-room）。
//!
//! 语义见 `docs/specs/M7-11-two-node-link.md`：
//! - 零长度连接：`d_k = t_k·(u_j − u_i)`（平动槽）/ `t_k·(θ_j − θ_i)`（3D 转动槽）/
//!   `rz_j − rz_i`（2D 转动槽）；`q_k = σ_k(d_k)`；`K = Σ k_k b_k b_kᵀ`；i 侧 `−q_k t_k`、j 侧 `+q_k t_k`。
//! - 2D 槽位 0/1/2 = 局部 x 平动 / 局部 y 平动 / 转动；3D 0..2 平动、3..5 转动；
//!   `orientation` 缺省节点 `j − i`（重合 → `[1,0]`/`[1,0,0]`）；3D `vecxz` 与 `beam3d.rs` 约定一致。
//! - 每槽 `Some` 单轴材料或 `None`；`basicForce`/`basicDeformation` 长度 = 槽位数（空槽 0）；
//!   `axialForce` 仅槽 0 有材料时 `Some(q0)`；`stress/strain/section*` 为 `None`。
//! - 覆盖：OpenSees 3.8 golden 对拍（`tests/golden/M7_two_node_link.json`）、解析解/45° 解耦、
//!   null 槽位、3D 6 槽 + vecxz、Steel01 循环、等效 Truss 逐点、静力全部算法/DC/ArcLength/
//!   MinUnbalDispNorm、时程 5 积分器 + Steel01 非线性、eigen、recorder/envelope、全部校验错误、
//!   快照往返/续算/旧快照/畸形（JSON + 二进制）。

#![allow(clippy::needless_range_loop, clippy::type_complexity)]

use feajs_api::{
    Algorithm, Constant, ElementField, ExplicitDifference, GeneralizedAlpha,
    GeneralizedAlphaOptions, Hht, Integrator, Newmark, RecorderSpec, Session, TransientIntegrator,
    Trbdf2, ELEMENT_TYPE_NAMES,
};
use feajs_core::{FeaError, StateValue, UniaxialMaterial};
use feajs_materials::{Elastic, Steel01};
use feajs_numerics::SolverKind;
use serde_json::Value;

const BG: SolverKind = SolverKind::BandGeneral;

fn elastic(e: f64) -> Box<dyn UniaxialMaterial> {
    Box::new(Elastic::new(e).unwrap())
}

fn steel(fy: f64, e: f64, b: f64) -> Box<dyn UniaxialMaterial> {
    Box::new(Steel01::new(fy, e, b).unwrap())
}

fn assert_close(got: f64, want: f64, tol: f64, what: &str) {
    let d = (got - want).abs();
    let scale = want.abs().max(1.0);
    assert!(
        d <= tol * scale,
        "{what}: got {got:.15e}, want {want:.15e}, |Δ| = {d:.3e} > {:.1e}",
        tol * scale
    );
}

fn assert_vec_close(got: &[f64], want: &[f64], tol: f64, what: &str) -> f64 {
    assert_eq!(
        got.len(),
        want.len(),
        "{what}: length {} vs {}",
        got.len(),
        want.len()
    );
    let mut m = 0.0f64;
    for (i, (g, w)) in got.iter().zip(want.iter()).enumerate() {
        let d = (g - w).abs();
        m = m.max(d);
        assert!(
            d <= tol * w.abs().max(1.0),
            "{what}[{i}]: got {g:.15e}, want {w:.15e}, |Δ| = {d:.3e}"
        );
    }
    m
}

fn expect_err<T: std::fmt::Debug>(r: Result<T, FeaError>, code: &str, what: &str) -> String {
    match r {
        Ok(v) => panic!("{what}: expected {code}, got Ok({v:?})"),
        Err(e) => {
            assert_eq!(e.code(), code, "{what}: unexpected error: {e}");
            e.to_string()
        }
    }
}

fn golden() -> Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/M7_two_node_link.json"
    ))
    .expect("tests/golden/M7_two_node_link.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn mat_from_json(v: &Value) -> Box<dyn UniaxialMaterial> {
    let ty = v["type"].as_str().unwrap();
    let p = &v["params"];
    match ty {
        "Elastic" => elastic(p["E"].as_f64().unwrap()),
        "Steel01" => steel(
            p["Fy"].as_f64().unwrap(),
            p["E"].as_f64().unwrap(),
            p["b"].as_f64().unwrap(),
        ),
        other => panic!("unsupported golden material {other}"),
    }
}

fn vec_f64(v: &Value) -> Vec<f64> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect()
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

fn nonlinear_algorithms() -> Vec<(&'static str, Algorithm)> {
    vec![
        ("NewtonRaphson", newton()),
        ("ModifiedNewton", modified()),
        (
            "NewtonLineSearch",
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 30,
                eta: 0.5,
                min_alpha: 1e-4,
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
    ]
}

// ---------------------------------------------------------------------------
// 1. OpenSees 3.8 golden 对拍
// ---------------------------------------------------------------------------

#[test]
fn golden_linear_protocols_match_opensees() {
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let tol = rtol.max(g["tolerance"]["atol"].as_f64().unwrap());
    let mut max_d = 0.0f64;
    let mut n = 0usize;
    let mut n_ef = 0usize;
    for p in g["values"]["protocols"].as_array().unwrap() {
        let name = p["name"].as_str().unwrap();
        if name == "2d_steel01_cycle" {
            continue;
        }
        let ndm = p["ndm"].as_u64().unwrap() as usize;
        let ndf = p["ndf"].as_u64().unwrap() as usize;
        let mut m = Session::new(ndm, ndf).unwrap();
        for (k, c) in p["coords"].as_array().unwrap().iter().enumerate() {
            m.add_node((k + 1) as i32, &vec_f64(c)).unwrap();
        }
        m.fix_node(1, &(0..ndf).collect::<Vec<_>>()).unwrap();
        let fix2: Vec<usize> = p["fix2"]
            .as_array()
            .unwrap()
            .iter()
            .enumerate()
            .filter(|(_, v)| v.as_u64().unwrap() == 1)
            .map(|(i, _)| i)
            .collect();
        if !fix2.is_empty() {
            m.fix_node(2, &fix2).unwrap();
        }
        let mats: Vec<Option<Box<dyn UniaxialMaterial>>> = p["materials"]
            .as_array()
            .unwrap()
            .iter()
            .map(|mv| {
                if mv.is_null() {
                    None
                } else {
                    Some(mat_from_json(mv))
                }
            })
            .collect();
        let orientation = if p["orientation"].is_null() {
            None
        } else {
            Some(vec_f64(&p["orientation"]))
        };
        let vecxz = if p["vecxz"].is_null() {
            None
        } else {
            let v = vec_f64(&p["vecxz"]);
            Some([v[0], v[1], v[2]])
        };
        let tag = m
            .add_two_node_link(1, 2, mats, orientation.as_deref(), vecxz)
            .unwrap();
        assert_eq!(tag, 1);
        let pat = m.plain_pattern();
        m.nodal_load(pat, 2, vec_f64(&p["load"])).unwrap();
        let st = m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
        assert_eq!(st.steps, 1);
        max_d = max_d.max(assert_vec_close(
            &m.node_disp(2).unwrap(),
            &vec_f64(&p["disp"]),
            tol,
            &format!("{name} disp"),
        ));
        // 非重合节点且含转动 dof：OpenSees `eleForce` 的端力变换含局部 x 臂长 L 的力矩项
        // （`M_i += −L·(x×F_j)`），fea.js `force()` = K_e·d 为零长度弹簧节点力；
        // 两者 `disp` / `basicForce` / `basicDeformation` 一致，`eleForce` 仅重合节点（及
        // ndf=2 无转动 dof 的协议）对拍（见 spec §7）。
        let coincident = p["coords"][0] == p["coords"][1];
        if coincident || ndf == 2 {
            max_d = max_d.max(assert_vec_close(
                &m.element_force(1).unwrap(),
                &vec_f64(&p["eleForce"]),
                tol,
                &format!("{name} eleForce"),
            ));
            n_ef += 1;
        }
        max_d = max_d.max(assert_vec_close(
            &m.basic_force(1).unwrap(),
            &vec_f64(&p["basicForce"]),
            tol,
            &format!("{name} basicForce"),
        ));
        max_d = max_d.max(assert_vec_close(
            &m.basic_deformation(1).unwrap(),
            &vec_f64(&p["basicDeformation"]),
            tol,
            &format!("{name} basicDeformation"),
        ));
        assert_eq!(
            m.domain.elements[&1].type_name(),
            "TwoNodeLink",
            "{name}: element type"
        );
        n += 1;
    }
    assert_eq!(n, 7, "linear golden protocols");
    assert_eq!(n_ef, 5, "coincident/ndf=2 protocols compared on eleForce");
    assert!(max_d <= 1e-10, "golden max diff {max_d:e}");
    eprintln!(
        "TwoNodeLink linear golden: {n} protocols ({n_ef} eleForce), max|diff| = {max_d:.3e}"
    );
}

#[test]
fn golden_steel01_cycle_matches_opensees() {
    let g = golden();
    let p = g["values"]["protocols"]
        .as_array()
        .unwrap()
        .iter()
        .find(|p| p["name"] == "2d_steel01_cycle")
        .unwrap();
    let tol = g["tolerance"]["rtol"].as_f64().unwrap();
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![Some(steel(2.0, 100.0, 0.05)), None],
        Some(&[1.0, 0.0]),
        None,
    )
    .unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, vec![1.0, 0.0]).unwrap();
    let mut max_d = 0.0f64;
    let steps = p["steps"].as_array().unwrap();
    let incs = vec_f64(&p["increments"]);
    assert_eq!(steps.len(), incs.len());
    for (k, (du, want)) in incs.iter().zip(steps.iter()).enumerate() {
        m.run_with(
            BG,
            1,
            Integrator::DisplacementControl {
                node: 2,
                dof: 0,
                step: *du,
            },
            newton(),
        )
        .unwrap_or_else(|e| panic!("step {k}: {e}"));
        max_d = max_d.max(assert_vec_close(
            &m.node_disp(2).unwrap(),
            &vec_f64(&want["u"]),
            tol,
            &format!("steel step {k} u"),
        ));
        max_d = max_d.max(assert_vec_close(
            &m.element_force(1).unwrap(),
            &vec_f64(&want["eleForce"]),
            tol,
            &format!("steel step {k} eleForce"),
        ));
        let bf = m.basic_force(1).unwrap();
        let want_bf = vec_f64(&want["basicForce"]);
        assert_eq!(bf.len(), 2, "slot count 2");
        max_d = max_d.max(assert_vec_close(
            &bf[..1],
            &want_bf,
            tol,
            &format!("steel step {k} basicForce"),
        ));
        assert_eq!(bf[1], 0.0, "null slot force must be 0");
        let bd = m.basic_deformation(1).unwrap();
        let want_bd = vec_f64(&want["basicDeformation"]);
        max_d = max_d.max(assert_vec_close(
            &bd[..1],
            &want_bd,
            tol,
            &format!("steel step {k} basicDeformation"),
        ));
        assert_eq!(bd[1], 0.0);
        assert_close(m.axial_force(1).unwrap(), bf[0], 1e-14, "axialForce == q0");
    }
    assert!(max_d <= 1e-9, "steel golden max diff {max_d:e}");
    eprintln!(
        "TwoNodeLink Steel01 golden: {} steps, max|diff| = {max_d:.3e}",
        steps.len()
    );
}

// ---------------------------------------------------------------------------
// 2. 解析解 / 方向 / 槽位 / 3D
// ---------------------------------------------------------------------------

#[test]
fn analytic_axial_shear_rotation_springs() {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![
            Some(elastic(1000.0)),
            Some(elastic(500.0)),
            Some(elastic(300.0)),
        ],
        Some(&[0.6, 0.8]),
        None,
    )
    .unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, vec![1.2, -0.6, 0.3]).unwrap();
    m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let bd = m.basic_deformation(1).unwrap();
    assert_close(bd[0], 0.00024, 1e-12, "d0");
    assert_close(bd[1], -0.00264, 1e-12, "d1");
    assert_close(bd[2], 0.001, 1e-12, "d2");
    let bf = m.basic_force(1).unwrap();
    assert_close(bf[0], 0.24, 1e-12, "q0");
    assert_close(bf[1], -1.32, 1e-12, "q1");
    assert_close(bf[2], 0.3, 1e-12, "q2");
    let u = m.node_disp(2).unwrap();
    assert_close(u[0], 0.002256, 1e-12, "ux");
    assert_close(u[1], -0.001392, 1e-12, "uy");
    assert_close(u[2], 0.001, 1e-12, "rz");
    let f = m.element_force(1).unwrap();
    assert_vec_close(
        &f,
        &[-1.2, 0.6, -0.3, 1.2, -0.6, 0.3],
        1e-11,
        "element force",
    );
    assert_close(m.axial_force(1).unwrap(), 0.24, 1e-12, "axialForce");
    let r = m.reactions();
    assert_vec_close(&r, &[-1.2, 0.6, -0.3, 0.0, 0.0, 0.0], 1e-11, "reactions");
}

#[test]
fn orientation_45_degrees_decoupling_and_default_axis() {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![Some(elastic(100.0)), Some(elastic(200.0))],
        Some(&[1.0, 1.0]),
        None,
    )
    .unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, vec![1.0, 0.0]).unwrap();
    m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let s2 = 2.0f64.sqrt();
    let bd = m.basic_deformation(1).unwrap();
    assert_close(bd[0], 1.0 / (100.0 * s2), 1e-12, "d0 = (F/√2)/100");
    assert_close(bd[1], -1.0 / (200.0 * s2), 1e-12, "d1 = (−F/√2)/200");
    let bf = m.basic_force(1).unwrap();
    assert_close(bf[0], 1.0 / s2, 1e-12, "q0");
    assert_close(bf[1], -1.0 / s2, 1e-12, "q1");
    let u = m.node_disp(2).unwrap();
    assert_close(u[0], (bd[0] - bd[1]) / s2, 1e-12, "ux = (d0−d1)/√2");
    assert_close(u[1], (bd[0] + bd[1]) / s2, 1e-12, "uy = (d0+d1)/√2");
    let (_, trip) = m.system_matrix().unwrap();
    let get = |r: usize, c: usize| -> f64 {
        trip.iter()
            .filter(|(a, b, _)| *a == r && *b == c)
            .map(|(_, _, v)| *v)
            .sum()
    };
    assert_close(get(0, 0), 150.0, 1e-12, "K00");
    assert_close(get(0, 1), -50.0, 1e-12, "K01");
    assert_close(get(1, 1), 150.0, 1e-12, "K11");
    assert_close(get(0, 2), -150.0, 1e-12, "K02");
    assert_close(get(1, 3), -150.0, 1e-12, "K13");

    let mut m2 = Session::new(2, 2).unwrap();
    m2.add_node(1, &[3.0, 4.0]).unwrap();
    m2.add_node(2, &[0.0, 0.0]).unwrap();
    m2.fix_node(1, &[0, 1]).unwrap();
    m2.add_two_node_link(
        1,
        2,
        vec![Some(elastic(100.0)), Some(elastic(200.0))],
        None,
        None,
    )
    .unwrap();
    let p2 = m2.plain_pattern();
    m2.nodal_load(p2, 2, vec![1.0, 2.0]).unwrap();
    m2.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let bd2 = m2.basic_deformation(1).unwrap();
    assert_close(bd2[0], -0.022, 1e-12, "default orient d0");
    assert_close(bd2[1], -0.002, 1e-12, "default orient d1");
}

#[test]
fn null_slots_are_uncoupled_and_basic_arrays_keep_slot_length() {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![Some(elastic(100.0)), None, Some(elastic(300.0))],
        None,
        None,
    )
    .unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, vec![1.0, 0.0, 0.6]).unwrap();
    m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let u = m.node_disp(2).unwrap();
    assert_close(u[0], 0.01, 1e-12, "ux");
    assert_eq!(u[1], 0.0);
    assert_close(u[2], 0.002, 1e-12, "rz");
    assert_eq!(m.basic_force(1).unwrap(), vec![1.0, 0.0, 0.6]);
    let bd = m.basic_deformation(1).unwrap();
    assert_eq!(bd.len(), 3);
    assert_close(bd[0], 0.01, 1e-12, "bd0");
    assert_eq!(bd[1], 0.0);
    assert_close(bd[2], 0.002, 1e-12, "bd2");
    assert_close(m.axial_force(1).unwrap(), 1.0, 1e-12, "axialForce");
    let f = m.element_force(1).unwrap();
    assert_vec_close(&f, &[-1.0, 0.0, -0.6, 1.0, 0.0, 0.6], 1e-12, "force");
    let (_, trip) = m.system_matrix().unwrap();
    assert!(trip
        .iter()
        .filter(|(r, c, _)| *r == 1 || *c == 1 || *r == 4 || *c == 4)
        .all(|(_, _, v)| *v == 0.0));

    let mut m2 = Session::new(2, 3).unwrap();
    m2.add_node(1, &[0.0, 0.0]).unwrap();
    m2.add_node(2, &[0.0, 0.0]).unwrap();
    m2.fix_node(1, &[0, 1, 2]).unwrap();
    m2.fix_node(2, &[0]).unwrap();
    m2.add_two_node_link(
        1,
        2,
        vec![None, Some(elastic(200.0)), Some(elastic(300.0))],
        None,
        None,
    )
    .unwrap();
    let p2 = m2.plain_pattern();
    m2.nodal_load(p2, 2, vec![0.0, 2.0, 0.6]).unwrap();
    m2.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let u2 = m2.node_disp(2).unwrap();
    assert_close(u2[1], 0.01, 1e-12, "uy");
    assert_close(u2[2], 0.002, 1e-12, "rz");
    assert!(m2.axial_force(1).is_err());
    assert_eq!(m2.basic_force(1).unwrap(), vec![0.0, 2.0, 0.6]);
    let e_new = expect_err(
        m2.add_recorder(RecorderSpec::Element {
            element: 1,
            field: ElementField::AxialForce,
            component: 0,
        }),
        "badArgs",
        "explicit axialForce with null slot0",
    );
    assert!(e_new.contains("axialForce"), "{e_new}");
    let e_old = expect_err(
        m2.add_recorder(RecorderSpec::ElementAxial { element: 1 }),
        "unimplemented",
        "legacy axialForce with null slot0",
    );
    assert!(e_old.contains("axialForce"), "{e_old}");

    let mut m3 = Session::new(2, 2).unwrap();
    m3.add_node(1, &[0.0, 0.0]).unwrap();
    m3.add_node(2, &[0.0, 0.0]).unwrap();
    m3.fix_node(1, &[0, 1]).unwrap();
    m3.fix_node(2, &[0]).unwrap();
    m3.add_two_node_link(1, 2, vec![None, Some(elastic(500.0))], None, None)
        .unwrap();
    let p3 = m3.plain_pattern();
    m3.nodal_load(p3, 2, vec![0.0, 5.0]).unwrap();
    m3.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    assert_close(m3.node_disp(2).unwrap()[1], 0.01, 1e-12, "shear uy");
    assert_eq!(m3.basic_force(1).unwrap(), vec![0.0, 5.0]);
    assert!(m3.axial_force(1).is_err());
}

#[test]
fn three_d_six_slots_and_vecxz() {
    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![
            Some(elastic(100.0)),
            Some(elastic(200.0)),
            Some(elastic(300.0)),
            Some(elastic(400.0)),
            Some(elastic(500.0)),
            Some(elastic(600.0)),
        ],
        Some(&[0.0, 0.0, 1.0]),
        Some([-1.0, 0.0, 0.0]),
    )
    .unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, vec![1.0, 2.0, 3.0, 0.4, 0.5, 0.6])
        .unwrap();
    m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let u = m.node_disp(2).unwrap();
    assert_vec_close(
        &u,
        &[
            0.0033333333333333335,
            0.01,
            0.03,
            0.0006666666666666666,
            0.001,
            0.0015,
        ],
        1e-12,
        "3D rotated disp",
    );
    let bd = m.basic_deformation(1).unwrap();
    assert_vec_close(
        &bd,
        &[
            0.03,
            0.01,
            -0.0033333333333333335,
            0.0015,
            0.001,
            -0.0006666666666666666,
        ],
        1e-12,
        "3D rotated bd",
    );
    let bf = m.basic_force(1).unwrap();
    assert_vec_close(
        &bf,
        &[3.0, 2.0, -1.0, 0.6, 0.5, -0.4],
        1e-12,
        "3D rotated bf",
    );
    let f = m.element_force(1).unwrap();
    assert_eq!(f.len(), 12);
    assert_vec_close(&f[..3], &[-1.0, -2.0, -3.0], 1e-12, "3D fi trans");
    assert_vec_close(&f[3..6], &[-0.4, -0.5, -0.6], 1e-12, "3D fi rot");
    assert_vec_close(&f[6..12], &[1.0, 2.0, 3.0, 0.4, 0.5, 0.6], 1e-12, "3D fj");
    assert_close(m.axial_force(1).unwrap(), 3.0, 1e-12, "axialForce");

    let mut m2 = Session::new(3, 6).unwrap();
    m2.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m2.add_node(2, &[0.0, 3.0, 4.0]).unwrap();
    m2.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m2.fix_node(2, &[3, 4, 5]).unwrap();
    m2.add_two_node_link(
        1,
        2,
        vec![
            Some(elastic(100.0)),
            Some(elastic(200.0)),
            Some(elastic(300.0)),
        ],
        None,
        None,
    )
    .unwrap();
    let p2 = m2.plain_pattern();
    m2.nodal_load(p2, 2, vec![1.0, 2.0, 3.0, 0.0, 0.0, 0.0])
        .unwrap();
    m2.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let u2 = m2.node_disp(2).unwrap();
    assert_close(u2[0], 0.005, 1e-12, "default 3D ux");
    assert_close(
        u2[1],
        0.0216 - 0.0005333333333333334,
        1e-12,
        "default 3D uy",
    );
    assert_close(u2[2], 0.0292, 1e-12, "default 3D uz");
}

// ---------------------------------------------------------------------------
// 3. 等效 Truss 一致
// ---------------------------------------------------------------------------

#[test]
fn equivalent_truss_matches_pointwise() {
    fn build(is_link: bool) -> Session {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[1.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1]).unwrap();
        m.fix_node(2, &[1]).unwrap();
        if is_link {
            m.add_two_node_link(1, 2, vec![Some(elastic(1000.0))], None, None)
                .unwrap();
        } else {
            m.add_truss(1, 2, 1.0, elastic(1000.0)).unwrap();
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 2, vec![10.0, 0.0]).unwrap();
        m
    }
    let (mut a, mut b) = (build(true), build(false));
    for step in 1..=5 {
        a.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
        b.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
        assert_eq!(
            a.node_disp(2).unwrap(),
            b.node_disp(2).unwrap(),
            "step {step}: disp bitwise identical"
        );
        assert_eq!(
            a.axial_force(1).unwrap(),
            b.axial_force(1).unwrap(),
            "step {step}: axialForce"
        );
        assert_eq!(a.element_force(1).unwrap(), b.element_force(1).unwrap());
        assert_close(a.axial_force(1).unwrap(), 10.0 * step as f64, 1e-12, "N");
    }
}

// ---------------------------------------------------------------------------
// 4. 静力分析支持矩阵
// ---------------------------------------------------------------------------

#[test]
fn static_load_control_all_algorithms_and_dc() {
    let build = || {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[0.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1]).unwrap();
        m.add_two_node_link(
            1,
            2,
            vec![Some(elastic(1000.0)), Some(elastic(500.0))],
            Some(&[1.0, 0.0]),
            None,
        )
        .unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 2, vec![1.0, 2.0]).unwrap();
        m
    };
    let mut algs = nonlinear_algorithms();
    algs.insert(0, ("Linear", Algorithm::Linear));
    for (name, alg) in &algs {
        let mut m = build();
        let st = m
            .run_with(BG, 1, Integrator::LoadControl { step: 1.0 }, *alg)
            .unwrap_or_else(|e| panic!("LoadControl/{name}: {e}"));
        assert_eq!(st.steps, 1);
        let u = m.node_disp(2).unwrap();
        assert_close(u[0], 0.001, 1e-9, &format!("{name} ux"));
        assert_close(u[1], 0.004, 1e-9, &format!("{name} uy"));
        assert_close(m.axial_force(1).unwrap(), 1.0, 1e-8, &format!("{name} N"));
    }
    let mut m = build();
    m.run_static_with(BG, 3, 1.0, newton()).unwrap();
    let u = m.node_disp(2).unwrap();
    assert_close(u[0], 0.003, 1e-9, "3-step ux");
    assert_close(u[1], 0.012, 1e-9, "3-step uy");

    let build_dc = || {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[0.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1]).unwrap();
        m.fix_node(2, &[1]).unwrap();
        m.add_two_node_link(1, 2, vec![Some(elastic(1000.0)), None], None, None)
            .unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        m
    };
    for (name, alg) in &nonlinear_algorithms() {
        let mut m = build_dc();
        m.run_with(
            BG,
            1,
            Integrator::DisplacementControl {
                node: 2,
                dof: 0,
                step: 0.002,
            },
            *alg,
        )
        .unwrap_or_else(|e| panic!("DC/{name}: {e}"));
        assert_close(
            m.node_disp(2).unwrap()[0],
            0.002,
            1e-9,
            &format!("DC {name} ux"),
        );
        assert_close(
            m.axial_force(1).unwrap(),
            2.0,
            1e-8,
            &format!("DC {name} N"),
        );
    }
}

#[test]
fn static_arc_length_and_min_unbal_disp_norm() {
    fn build(load: f64) -> Session {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[0.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1]).unwrap();
        m.fix_node(2, &[1]).unwrap();
        m.add_two_node_link(1, 2, vec![Some(elastic(1000.0)), None], None, None)
            .unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 2, vec![load, 0.0]).unwrap();
        m
    }
    for (name, alg) in [("NewtonRaphson", newton()), ("ModifiedNewton", modified())] {
        let mut m = build(1.0);
        for step in 1..=3 {
            m.run_with(BG, 1, Integrator::ArcLength { step: 0.002 }, alg)
                .unwrap_or_else(|e| panic!("ArcLength/{name} step {step}: {e}"));
            let ux = m.node_disp(2).unwrap()[0];
            assert_close(
                ux,
                0.002 * step as f64,
                1e-9,
                &format!("ArcLength {name} ux"),
            );
            assert_close(
                m.axial_force(1).unwrap(),
                2.0 * step as f64,
                1e-8,
                "ArcLength N",
            );
        }
    }
    let mut m = build(10.0);
    let integ = Integrator::MinUnbalDispNorm {
        dlambda1: 1.0,
        jd: 1,
        min_lambda: 1e-4,
        max_lambda: 5.0,
    };
    for step in 1..=3 {
        m.run_with(BG, 1, integ, newton())
            .unwrap_or_else(|e| panic!("MinUnbal step {step}: {e}"));
        assert_close(
            m.axial_force(1).unwrap(),
            10.0 * m.time,
            1e-8,
            &format!("MinUnbal step {step} N = P(t)"),
        );
        assert_close(
            m.node_disp(2).unwrap()[0],
            0.01 * m.time,
            1e-9,
            &format!("MinUnbal step {step} ux"),
        );
    }
    assert!(m.time > 0.0 && m.time.is_finite());
}

// ---------------------------------------------------------------------------
// 5. 时程 / eigen
// ---------------------------------------------------------------------------

const OMEGA: f64 = 10.0;

fn build_sdof_link(mass: f64) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[mass, 0.0]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![Some(elastic(100.0)), None],
        Some(&[1.0, 0.0]),
        None,
    )
    .unwrap();
    m
}

fn init_vibration(m: &mut Session) {
    let n = m.domain.node_mut(2).unwrap();
    n.disp[0] = 1.0;
    n.disp_commit[0] = 1.0;
    n.vel[0] = 0.0;
    n.vel_commit[0] = 0.0;
    n.accel[0] = -100.0;
    n.accel_commit[0] = -100.0;
}

#[test]
fn transient_five_integrators_sdof() {
    let cases: Vec<(&str, TransientIntegrator, f64, usize, f64)> = vec![
        (
            "Newmark",
            TransientIntegrator::Newmark(Newmark::new(0.5, 0.25).unwrap()),
            0.005,
            126,
            2e-3,
        ),
        (
            "HHT",
            TransientIntegrator::Hht(Hht::new(0.9).unwrap()),
            0.005,
            126,
            5e-3,
        ),
        (
            "TRBDF2",
            TransientIntegrator::Trbdf2(Trbdf2),
            0.005,
            126,
            5e-3,
        ),
        (
            "GeneralizedAlpha",
            TransientIntegrator::GeneralizedAlpha(
                GeneralizedAlpha::new(GeneralizedAlphaOptions {
                    rho_inf: Some(1.0),
                    ..Default::default()
                })
                .unwrap(),
            ),
            0.005,
            126,
            2e-3,
        ),
        (
            "ExplicitDifference",
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            0.002,
            315,
            2e-3,
        ),
    ];
    let mut nm_u = None;
    let mut ga_u = None;
    for (name, integ, dt, steps, tol) in cases {
        let mut m = build_sdof_link(1.0);
        init_vibration(&mut m);
        let mut max_err = 0.0f64;
        for _ in 0..steps {
            m.run_transient_integrator(BG, 1, dt, integ, newton())
                .unwrap_or_else(|e| panic!("{name}: {e}"));
            let u = m.node_disp(2).unwrap()[0];
            let t = m.time;
            max_err = max_err.max((u - (OMEGA * t).cos()).abs());
        }
        assert!(
            max_err <= tol,
            "{name}: max |u − cos(ωt)| = {max_err:e} > {tol:e}"
        );
        let u = m.node_disp(2).unwrap()[0];
        if name == "Newmark" {
            nm_u = Some(u);
        }
        if name == "GeneralizedAlpha" {
            ga_u = Some(u);
        }
        eprintln!("{name}: max err = {max_err:.3e} (u_end = {u:.9})");
    }
    assert!(
        (nm_u.unwrap() - ga_u.unwrap()).abs() < 1e-10,
        "GA rho=1 vs Newmark"
    );

    let mut md = build_sdof_link(1.0);
    init_vibration(&mut md);
    md.set_rayleigh(2.0, 0.0).unwrap();
    let nw = TransientIntegrator::Newmark(Newmark::new(0.5, 0.25).unwrap());
    let mut env = 0.0f64;
    for _ in 0..130 {
        md.run_transient_integrator(BG, 1, 0.005, nw, Algorithm::Linear)
            .unwrap();
        let u = md.node_disp(2).unwrap()[0];
        assert!(u.is_finite());
        if md.time >= 0.55 {
            env = env.max(u.abs());
        }
    }
    assert!(env > 0.4 && env < 0.65, "damped envelope = {env}");
}

#[test]
fn transient_steel01_nonlinear_newmark() {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![Some(steel(5.0, 100.0, 0.01)), None],
        Some(&[1.0, 0.0]),
        None,
    )
    .unwrap();
    let pat = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(pat, 2, vec![10.0, 0.0]).unwrap();
    let nw = TransientIntegrator::Newmark(Newmark::new(0.5, 0.25).unwrap());
    let mut max_force = 0.0f64;
    for _ in 0..40 {
        m.run_transient_integrator(BG, 1, 0.02, nw, newton())
            .unwrap();
        let q = m.basic_force(1).unwrap()[0];
        assert!(q.is_finite());
        max_force = max_force.max(q.abs());
    }
    assert!(
        max_force > 5.0,
        "Steel01 should yield: max|q| = {max_force}"
    );
    assert!(m.time > 0.79 && m.time.is_finite());

    let json = m.to_json_string().unwrap();
    let mut r = Session::from_json_str(&json).unwrap();
    m.run_transient_integrator(BG, 2, 0.02, nw, newton())
        .unwrap();
    r.run_transient_integrator(BG, 2, 0.02, nw, newton())
        .unwrap();
    assert_eq!(m.to_json_string().unwrap(), r.to_json_string().unwrap());
}

#[test]
fn eigen_modal_with_two_node_link() {
    let mut m = build_sdof_link(1.0);
    let before = m.to_json_string().unwrap();
    let res = m.eigen(1).unwrap();
    assert_eq!(res.eigenvalues.len(), 1);
    assert_close(res.eigenvalues[0], 100.0, 1e-12, "lambda");
    assert_close(res.frequencies[0], 10.0, 1e-12, "omega");
    assert_close(
        res.periods[0],
        2.0 * std::f64::consts::PI / 10.0,
        1e-12,
        "T",
    );
    assert_eq!(res.eigenvectors[0].len(), 4);
    assert_vec_close(&res.eigenvectors[0], &[0.0, 0.0, 1.0, 0.0], 1e-10, "mode");
    assert_eq!(
        m.to_json_string().unwrap(),
        before,
        "eigen must be read-only"
    );
}

// ---------------------------------------------------------------------------
// 6. recorder / envelope
// ---------------------------------------------------------------------------

#[test]
fn recorders_and_envelopes_for_two_node_link() {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![Some(elastic(100.0)), Some(elastic(200.0))],
        Some(&[1.0, 0.0]),
        None,
    )
    .unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, vec![2.0, 4.0]).unwrap();
    let r_bf0 = m
        .add_recorder(RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicForce,
            component: 0,
        })
        .unwrap();
    let r_bf1 = m
        .add_recorder(RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicForce,
            component: 1,
        })
        .unwrap();
    let r_bd0 = m
        .add_recorder(RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicDeformation,
            component: 0,
        })
        .unwrap();
    let r_ax = m
        .add_recorder(RecorderSpec::ElementAxial { element: 1 })
        .unwrap();
    let r_ax_new = m
        .add_recorder(RecorderSpec::Element {
            element: 1,
            field: ElementField::AxialForce,
            component: 0,
        })
        .unwrap();
    let env = m
        .add_envelope_recorder(RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicForce,
            component: 1,
        })
        .unwrap();
    let mut want = Vec::new();
    for step in 1..=3 {
        m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
        let bf = m.basic_force(1).unwrap();
        let bd = m.basic_deformation(1).unwrap();
        let ax = m.axial_force(1).unwrap();
        want.push((bf[0], bf[1], bd[0], ax));
        assert_eq!(m.recorders[r_bf0].values.last().copied().unwrap(), bf[0]);
        assert_eq!(m.recorders[r_bf1].values.last().copied().unwrap(), bf[1]);
        assert_eq!(m.recorders[r_bd0].values.last().copied().unwrap(), bd[0]);
        assert_eq!(m.recorders[r_ax].values.last().copied().unwrap(), ax);
        assert_eq!(m.recorders[r_ax_new].values.last().copied().unwrap(), ax);
        assert_eq!(m.recorders[r_bf0].times.len(), step);
        assert_eq!(m.envelopes[env].count, step);
    }
    let max_bf1 = want.iter().map(|w| w.1).fold(f64::NEG_INFINITY, f64::max);
    assert_close(m.envelopes[env].max, max_bf1, 1e-12, "envelope max");
    assert_close(m.envelopes[env].abs_max, max_bf1, 1e-12, "envelope absMax");
    let json = m.to_json_string().unwrap();
    let r = Session::from_json_str(&json).unwrap();
    assert_eq!(r.to_json_string().unwrap(), json);
    assert_eq!(r.recorders.len(), 5);
    assert_eq!(r.envelopes.len(), 1);

    for (field, comp, what) in [
        (ElementField::Stress, 0, "stress"),
        (ElementField::Strain, 0, "strain"),
        (ElementField::SectionForce, 0, "sectionForce"),
        (ElementField::SectionDeformation, 0, "sectionDeformation"),
        (ElementField::BasicForce, 2, "basicForce component 2"),
        (ElementField::AxialForce, 1, "axialForce component 1"),
    ] {
        let msg = expect_err(
            m.add_recorder(RecorderSpec::Element {
                element: 1,
                field,
                component: comp,
            }),
            "badArgs",
            what,
        );
        assert!(
            msg.contains(what.split(' ').next().unwrap()),
            "{what}: {msg}"
        );
    }
    assert_eq!(m.element_stress(1).err().unwrap().code(), "unimplemented");
    assert_eq!(m.element_strain(1).err().unwrap().code(), "unimplemented");
    assert_eq!(m.section_force(1).err().unwrap().code(), "unimplemented");
    assert_eq!(
        m.section_deformation(1).err().unwrap().code(),
        "unimplemented"
    );
}

// ---------------------------------------------------------------------------
// 7. 校验错误 / 平行单元 / element 查询
// ---------------------------------------------------------------------------

fn check_failed_add(
    m: &mut Session,
    json0: &str,
    tag0: i32,
    res: Result<i32, FeaError>,
    code: &str,
    what: &str,
) {
    expect_err(res, code, what);
    assert_eq!(m.to_json_string().unwrap(), json0, "{what}: state mutated");
    assert_eq!(m.next_elem_tag(), tag0, "{what}: next tag advanced");
}

#[test]
fn creation_validation_errors_leave_state_unchanged() {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    let json0 = m.to_json_string().unwrap();
    let tag0 = m.next_elem_tag();

    let r = m.add_two_node_link(1, 1, vec![Some(elastic(1.0))], None, None);
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "i == j");
    let r = m.add_two_node_link(1, 3, vec![Some(elastic(1.0))], None, None);
    check_failed_add(&mut m, &json0, tag0, r, "notFound", "missing node");
    let r = m.add_two_node_link(1, 2, vec![], None, None);
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "empty materials");
    let r = m.add_two_node_link(1, 2, vec![None, None], None, None);
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "all null materials");
    let r = m.add_two_node_link(
        1,
        2,
        vec![Some(elastic(1.0)), Some(elastic(2.0)), Some(elastic(3.0))],
        None,
        None,
    );
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "slots > ndf");
    let r = m.add_two_node_link(1, 2, vec![Some(elastic(1.0))], Some(&[f64::NAN, 0.0]), None);
    check_failed_add(&mut m, &json0, tag0, r, "nonFinite", "orientation NaN");
    let r = m.add_two_node_link(
        1,
        2,
        vec![Some(elastic(1.0))],
        Some(&[f64::INFINITY, 0.0]),
        None,
    );
    check_failed_add(&mut m, &json0, tag0, r, "nonFinite", "orientation Inf");
    let r = m.add_two_node_link(1, 2, vec![Some(elastic(1.0))], Some(&[0.0, 0.0]), None);
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "orientation zero");
    let r = m.add_two_node_link(1, 2, vec![Some(elastic(1.0))], Some(&[1.0, 0.0, 0.0]), None);
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "orientation len");
    let r = m.add_two_node_link(1, 2, vec![Some(elastic(1.0))], None, Some([0.0, 0.0, 1.0]));
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "2D rejects vecxz");

    let mut m1 = Session::new(1, 1).unwrap();
    m1.add_node(1, &[0.0]).unwrap();
    m1.add_node(2, &[1.0]).unwrap();
    let r = m1.add_two_node_link(1, 2, vec![Some(elastic(1.0))], None, None);
    expect_err(r, "badArgs", "ndm=1");
    let mut m4 = Session::new(2, 4).unwrap();
    m4.add_node(1, &[0.0, 0.0]).unwrap();
    m4.add_node(2, &[0.0, 0.0]).unwrap();
    let r = m4.add_two_node_link(1, 2, vec![Some(elastic(1.0))], None, None);
    expect_err(r, "badArgs", "ndm=2 ndf=4");
    let mut m33 = Session::new(3, 3).unwrap();
    m33.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m33.add_node(2, &[0.0, 0.0, 0.0]).unwrap();
    let r = m33.add_two_node_link(1, 2, vec![Some(elastic(1.0))], None, None);
    expect_err(r, "badArgs", "ndm=3 ndf=3");

    let mk3 = |c1: [f64; 3], c2: [f64; 3]| {
        let mut s = Session::new(3, 6).unwrap();
        s.add_node(1, &c1).unwrap();
        s.add_node(2, &c2).unwrap();
        s
    };
    let mats3 = || vec![Some(elastic(1.0)), Some(elastic(2.0)), Some(elastic(3.0))];
    let mut s = mk3([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
    let r = s.add_two_node_link(
        1,
        2,
        mats3(),
        Some(&[1.0, 0.0, 0.0]),
        Some([f64::NAN, 0.0, 1.0]),
    );
    expect_err(r, "nonFinite", "vecxz NaN");
    let r = s.add_two_node_link(1, 2, mats3(), Some(&[1.0, 0.0, 0.0]), Some([0.0, 0.0, 0.0]));
    expect_err(r, "badArgs", "vecxz zero");
    let r = s.add_two_node_link(1, 2, mats3(), Some(&[1.0, 0.0, 0.0]), Some([2.0, 0.0, 0.0]));
    expect_err(r, "badArgs", "vecxz parallel to explicit orientation");
    let mut sp = mk3([0.0, 0.0, 0.0], [0.0, 0.0, 2.0]);
    let r = sp.add_two_node_link(1, 2, mats3(), None, Some([0.0, 0.0, 1.0]));
    expect_err(r, "badArgs", "vecxz parallel to default orientation");
    // 3D 缺省方向沿 z + 缺省 vecxz=[0,0,1] → 创建期 badArgs（不再等到 systemMatrix）
    let mut defz = mk3([0.0, 0.0, 0.0], [0.0, 0.0, 2.0]);
    let r = defz.add_two_node_link(1, 2, mats3(), None, None);
    let msg = expect_err(
        r,
        "badArgs",
        "3D default orientation along z + default vecxz",
    );
    assert!(msg.contains("parallel"), "{msg}");
    // 合法缺省：节点沿 x，缺省方向 + 缺省 vecxz → 通过
    let mut defx = mk3([0.0, 0.0, 0.0], [2.0, 0.0, 0.0]);
    defx.add_two_node_link(1, 2, mats3(), None, None).unwrap();
    assert!(defx.basic_force(1).is_ok());
    let mut ok3 = mk3([0.0, 0.0, 0.0], [0.0, 0.0, 2.0]);
    ok3.add_two_node_link(1, 2, mats3(), None, Some([0.0, 1.0, 0.0]))
        .unwrap();
    assert!(ok3.basic_force(1).is_ok());
}

#[test]
fn parallel_elements_allowed_and_element_queries() {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    let t1 = m
        .add_two_node_link(
            1,
            2,
            vec![Some(elastic(100.0)), Some(elastic(200.0))],
            None,
            None,
        )
        .unwrap();
    let t2 = m
        .add_two_node_link(1, 2, vec![Some(elastic(300.0)), None], None, None)
        .unwrap();
    assert_eq!((t1, t2), (1, 2));
    assert_eq!(m.domain.elements.len(), 2);
    assert_eq!(m.domain.elements[&1].type_name(), "TwoNodeLink");
    assert_eq!(m.domain.elements[&2].node_tags(), vec![1, 2]);
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![4.0, 6.0]).unwrap();
    m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let u = m.node_disp(2).unwrap();
    assert_close(u[0], 0.01, 1e-12, "parallel ux");
    assert_close(u[1], 0.03, 1e-12, "parallel uy");
    assert_close(m.axial_force(1).unwrap(), 1.0, 1e-12, "el1 q0");
    assert_close(m.axial_force(2).unwrap(), 3.0, 1e-12, "el2 q0");
    assert_eq!(m.basic_force(2).unwrap(), vec![3.0, 0.0]);
    assert_eq!(m.basic_deformation(2).unwrap(), vec![0.01, 0.03]);
    assert_eq!(m.element_force(2).unwrap().len(), 4);
    assert!(m.domain.elements.contains_key(&1));
    assert!(m.domain.elements.contains_key(&2));
}

// ---------------------------------------------------------------------------
// 8. M6.5 快照：往返 / 续算 / 旧快照 / 畸形
// ---------------------------------------------------------------------------

fn build_steel_link() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![Some(steel(2.0, 100.0, 0.05)), None],
        Some(&[1.0, 0.0]),
        None,
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m
}

fn dc_step(m: &mut Session, du: f64) {
    m.run_with(
        BG,
        1,
        Integrator::DisplacementControl {
            node: 2,
            dof: 0,
            step: du,
        },
        newton(),
    )
    .unwrap();
}

#[test]
fn snapshot_roundtrip_and_resume_steel01_cycle() {
    let incs = [0.01, 0.01, 0.01, -0.01, -0.02, -0.01, 0.01, 0.02, 0.03];
    let mut m = build_steel_link();
    for du in &incs[..4] {
        dc_step(&mut m, *du);
    }
    let json = m.to_json_string().unwrap();
    assert!(json.contains("\"type\": \"TwoNodeLink\""), "snapshot type");
    assert!(json.contains("\"materials\""), "materials field");
    assert!(json.contains("\"orientation\""), "orientation field");
    let v: Value = serde_json::from_str(&json).unwrap();
    let e = &v["elements"][0];
    assert_eq!(e["orientation"], serde_json::json!([1.0, 0.0]));
    assert_eq!(e["vecxz"], Value::Null);
    assert_eq!(e["materials"][1], Value::Null);
    assert_eq!(e["state"]["deformation"].as_array().unwrap().len(), 2);
    assert_eq!(e["state"]["tangent"].as_array().unwrap().len(), 2);

    let mut rj = Session::from_json_str(&json).unwrap();
    let bin = m.to_binary().unwrap();
    let mut rb = Session::from_binary(&bin).unwrap();
    assert_eq!(rj.to_json_string().unwrap(), json, "JSON roundtrip");
    assert_eq!(rb.to_json_string().unwrap(), json, "binary → JSON");
    assert_eq!(rb.to_binary().unwrap(), bin, "binary roundtrip");

    let mut cont = build_steel_link();
    for du in &incs {
        dc_step(&mut cont, *du);
    }
    for du in &incs[4..] {
        dc_step(&mut m, *du);
        dc_step(&mut rj, *du);
        dc_step(&mut rb, *du);
    }
    let cj = cont.to_json_string().unwrap();
    assert_eq!(m.to_json_string().unwrap(), cj, "continuous resume JSON");
    assert_eq!(rj.to_json_string().unwrap(), cj, "JSON resume");
    assert_eq!(rb.to_json_string().unwrap(), cj, "binary resume");
    assert_eq!(m.to_binary().unwrap(), cont.to_binary().unwrap());
    assert_eq!(rj.node_disp(2).unwrap(), cont.node_disp(2).unwrap());
    assert_eq!(
        rj.basic_force(1).unwrap(),
        cont.basic_force(1).unwrap(),
        "resumed basicForce bitwise"
    );
    let q = cont.basic_force(1).unwrap()[0];
    assert!(q.is_finite());
    assert_eq!(cont.axial_force(1).unwrap(), q);
}

#[test]
fn snapshot_legacy_and_orientation_preservation() {
    assert!(ELEMENT_TYPE_NAMES.contains(&"TwoNodeLink"));
    // M7-14 新增 CorotationalBeam2D 后内置单元类型数 13 → 14（旧类型全部保留）
    assert_eq!(ELEMENT_TYPE_NAMES.len(), 14);
    let mut t = Session::new(2, 2).unwrap();
    t.add_node(1, &[0.0, 0.0]).unwrap();
    t.add_node(2, &[1.0, 0.0]).unwrap();
    t.fix_node(1, &[0, 1]).unwrap();
    t.fix_node(2, &[1]).unwrap();
    t.add_truss(1, 2, 1.0, elastic(1000.0)).unwrap();
    let p = t.plain_pattern();
    t.nodal_load(p, 2, vec![10.0, 0.0]).unwrap();
    t.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let tj = t.to_json_string().unwrap();
    assert!(!tj.contains("TwoNodeLink"));
    let tr = Session::from_json_str(&tj).unwrap();
    assert_eq!(tr.to_json_string().unwrap(), tj);
    let tb = Session::from_binary(&t.to_binary().unwrap()).unwrap();
    assert_eq!(tb.to_json_string().unwrap(), tj);

    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 3.0, 4.0]).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.fix_node(2, &[0, 3, 4, 5]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![Some(elastic(100.0)), None, Some(elastic(300.0))],
        None,
        Some([0.0, 1.0, 0.0]),
    )
    .unwrap();
    let p2 = m.plain_pattern();
    m.nodal_load(p2, 2, vec![0.0, 2.0, 3.0, 0.0, 0.0, 0.0])
        .unwrap();
    m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let json = m.to_json_string().unwrap();
    let v: Value = serde_json::from_str(&json).unwrap();
    let e = &v["elements"][0];
    assert_eq!(e["orientation"], Value::Null);
    assert_eq!(e["vecxz"], serde_json::json!([0.0, 1.0, 0.0]));
    assert_eq!(e["materials"][1], Value::Null);
    let rj = Session::from_json_str(&json).unwrap();
    assert_eq!(rj.to_json_string().unwrap(), json);
    let rb = Session::from_binary(&m.to_binary().unwrap()).unwrap();
    assert_eq!(rb.to_json_string().unwrap(), json);
    assert_eq!(rb.to_binary().unwrap(), m.to_binary().unwrap());
}

fn link_snapshot_json_2d() -> String {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![Some(elastic(100.0)), None],
        Some(&[1.0, 0.0]),
        None,
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    m.to_json_string().unwrap()
}

fn check_bad_json(what: &str, mutate: impl FnOnce(&mut Value)) {
    let src = link_snapshot_json_2d();
    let mut v: Value = serde_json::from_str(&src).unwrap();
    mutate(&mut v);
    let s = serde_json::to_string(&v).unwrap();
    let e = match Session::from_json_str(&s) {
        Ok(_) => panic!("{what}: malformed snapshot accepted"),
        Err(e) => e,
    };
    assert_eq!(e.code(), "badArgs", "{what}: unexpected code: {e}");
}

#[test]
fn snapshot_malformed_json_rejected() {
    let orig = link_snapshot_json_2d();
    assert!(orig.contains("TwoNodeLink"));
    check_bad_json("unknown element type", |v| {
        v["elements"][0]["type"] = Value::String("TwoNodeLinkX".into());
    });
    check_bad_json("missing materials", |v| {
        v["elements"][0]
            .as_object_mut()
            .unwrap()
            .remove("materials");
    });
    check_bad_json("empty materials", |v| {
        v["elements"][0]["materials"] = serde_json::json!([]);
    });
    check_bad_json("all null slots", |v| {
        v["elements"][0]["materials"] = serde_json::json!([null, null]);
    });
    check_bad_json("too many slots", |v| {
        let m0 = v["elements"][0]["materials"][0].clone();
        v["elements"][0]["materials"] = serde_json::json!([m0.clone(), m0.clone(), m0]);
    });
    check_bad_json("bad material type", |v| {
        v["elements"][0]["materials"][0]["type"] = Value::String("Nope".into());
    });
    check_bad_json("materials not array", |v| {
        v["elements"][0]["materials"] = Value::String("x".into());
    });
    check_bad_json("2D vecxz present", |v| {
        v["elements"][0]["vecxz"] = serde_json::json!([0.0, 0.0, 1.0]);
    });
    check_bad_json("orientation zero", |v| {
        v["elements"][0]["orientation"] = serde_json::json!([0.0, 0.0]);
    });
    check_bad_json("orientation wrong length", |v| {
        v["elements"][0]["orientation"] = serde_json::json!([1.0, 0.0, 0.0]);
    });
    check_bad_json("orientation non-number", |v| {
        v["elements"][0]["orientation"] = serde_json::json!(["x", 0.0]);
    });
    check_bad_json("i == j", |v| {
        v["elements"][0]["i"] = serde_json::json!(2);
    });
    check_bad_json("missing state", |v| {
        v["elements"][0].as_object_mut().unwrap().remove("state");
    });
    check_bad_json("missing deformation", |v| {
        v["elements"][0]["state"]
            .as_object_mut()
            .unwrap()
            .remove("deformation");
    });
    check_bad_json("deformation length", |v| {
        v["elements"][0]["state"]["deformation"] = serde_json::json!([0.0]);
    });
    check_bad_json("deformation non-number", |v| {
        v["elements"][0]["state"]["deformation"] = serde_json::json!(["NaN", 0.0]);
    });
    check_bad_json("unknown state key", |v| {
        v["elements"][0]["state"]["extra"] = serde_json::json!(1.0);
    });
    check_bad_json("unknown element key", |v| {
        v["elements"][0]["extra"] = serde_json::json!(1.0);
    });
    check_bad_json("missing node i=99", |v| {
        v["elements"][0]["i"] = serde_json::json!(99);
    });
    for (field, val) in [
        ("force", 7.0),
        ("tangent", 9.0),
        ("cForce", 7.0),
        ("cTangent", 9.0),
    ] {
        check_bad_json(&format!("null slot {field} nonzero"), |v| {
            v["elements"][0]["state"][field][1] = serde_json::json!(val);
        });
    }

    let mut m3 = Session::new(3, 6).unwrap();
    m3.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m3.add_node(2, &[0.0, 0.0, 0.0]).unwrap();
    m3.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m3.fix_node(2, &[3, 4, 5]).unwrap();
    m3.add_two_node_link(
        1,
        2,
        vec![
            Some(elastic(100.0)),
            Some(elastic(200.0)),
            Some(elastic(300.0)),
        ],
        Some(&[1.0, 0.0, 0.0]),
        Some([0.0, 0.0, 1.0]),
    )
    .unwrap();
    let src3 = m3.to_json_string().unwrap();
    for (what, field, val) in [
        ("3D vecxz zero", "vecxz", serde_json::json!([0.0, 0.0, 0.0])),
        (
            "3D vecxz parallel",
            "vecxz",
            serde_json::json!([1.0, 0.0, 0.0]),
        ),
        ("3D vecxz length", "vecxz", serde_json::json!([0.0, 1.0])),
        (
            "3D orientation length",
            "orientation",
            serde_json::json!([1.0, 0.0]),
        ),
    ] {
        let mut v: Value = serde_json::from_str(&src3).unwrap();
        v["elements"][0][field] = val;
        let e = Session::from_json_str(&v.to_string())
            .err()
            .unwrap_or_else(|| panic!("{what}: accepted"));
        assert_eq!(e.code(), "badArgs", "{what}: {e}");
    }
}

fn set_field(v: &mut StateValue, key: &str, val: StateValue) -> bool {
    if let StateValue::Obj(pairs) = v {
        if let Some((_, slot)) = pairs.iter_mut().find(|(k, _)| k == key) {
            *slot = val;
            return true;
        }
    }
    false
}

fn remove_field(v: &mut StateValue, key: &str) -> bool {
    if let StateValue::Obj(pairs) = v {
        if let Some(pos) = pairs.iter().position(|(k, _)| k == key) {
            pairs.remove(pos);
            return true;
        }
    }
    false
}

#[test]
fn snapshot_malformed_binary_rejected() {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![Some(elastic(100.0)), None],
        Some(&[1.0, 0.0]),
        None,
    )
    .unwrap();
    let good = m.to_binary().unwrap();
    let mutations: Vec<(&str, Box<dyn Fn(&mut StateValue)>)> = vec![
        (
            "i == j",
            Box::new(|st| {
                assert!(set_field(st, "i", StateValue::int(2)));
            }),
        ),
        (
            "orientation zero",
            Box::new(|st| {
                assert!(set_field(
                    st,
                    "orientation",
                    StateValue::Arr(vec![StateValue::num(0.0), StateValue::num(0.0)]),
                ));
            }),
        ),
        (
            "missing materials",
            Box::new(|st| {
                assert!(remove_field(st, "materials"));
            }),
        ),
        (
            "short state",
            Box::new(|st| {
                let mut state = st.get("state").unwrap().clone();
                assert!(set_field(
                    &mut state,
                    "force",
                    StateValue::Arr(vec![StateValue::num(0.0)]),
                ));
                assert!(set_field(st, "state", state));
            }),
        ),
        (
            "missing node i=99",
            Box::new(|st| {
                assert!(set_field(st, "i", StateValue::int(99)));
            }),
        ),
        (
            "null slot force nonzero",
            Box::new(|st| {
                let mut state = st.get("state").unwrap().clone();
                assert!(set_field(
                    &mut state,
                    "force",
                    StateValue::Arr(vec![StateValue::num(0.0), StateValue::num(7.0)]),
                ));
                assert!(set_field(st, "state", state));
            }),
        ),
        (
            "null slot tangent nonzero",
            Box::new(|st| {
                let mut state = st.get("state").unwrap().clone();
                assert!(set_field(
                    &mut state,
                    "tangent",
                    StateValue::Arr(vec![StateValue::num(0.0), StateValue::num(9.0)]),
                ));
                assert!(set_field(st, "state", state));
            }),
        ),
    ];
    for (what, f) in mutations {
        let (header, mut recs) = feajs_io::decode_snapshot(&good).unwrap();
        let rec = recs
            .iter_mut()
            .find(|r| r.type_name == "TwoNodeLink")
            .unwrap();
        f(&mut rec.state);
        let bin = feajs_io::encode_snapshot(&header, &recs).unwrap();
        let e = Session::from_binary(&bin)
            .err()
            .unwrap_or_else(|| panic!("{what}: accepted"));
        assert_eq!(e.code(), "badArgs", "{what}: {e}");
    }
}

// ---------------------------------------------------------------------------
// 9. 独立审查修订回归（空槽几何投影、默认轴校验、大有限数范数、快照错误码）
// ---------------------------------------------------------------------------

#[test]
fn null_slot_keeps_geometric_projection_with_rotated_orientation() {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[0]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![None, Some(elastic(500.0))],
        Some(&[0.6, 0.8]),
        None,
    )
    .unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, vec![0.0, 2.0]).unwrap();
    m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let u = m.node_disp(2).unwrap();
    assert_close(u[0], 0.0, 1e-12, "ux fixed");
    assert_close(u[1], 0.011111111111111112, 1e-12, "uy = 2/(500*0.6^2)");
    let bd = m.basic_deformation(1).unwrap();
    assert_close(
        bd[0],
        0.008888888888888889,
        1e-12,
        "null slot bd0 (geometric projection)",
    );
    assert_close(bd[1], 0.006666666666666667, 1e-12, "bd1");
    let bf = m.basic_force(1).unwrap();
    assert_eq!(bf[0], 0.0);
    assert_close(bf[1], 3.3333333333333335, 1e-12, "bf1");
    // 快照往返保留空槽 deformation/cDeformation 几何投影（非零），force/tangent 为 0
    let json = m.to_json_string().unwrap();
    let r = Session::from_json_str(&json).unwrap();
    assert_eq!(r.basic_deformation(1).unwrap(), bd);
    assert_eq!(r.basic_force(1).unwrap(), bf);
    assert_eq!(r.to_json_string().unwrap(), json);
    let rb = Session::from_binary(&m.to_binary().unwrap()).unwrap();
    assert_eq!(rb.to_json_string().unwrap(), json);
}

fn build_3d_link_z_valid() -> Session {
    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0, 2.0]).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.fix_node(2, &[3, 4, 5]).unwrap();
    m.add_two_node_link(
        1,
        2,
        vec![
            Some(elastic(100.0)),
            Some(elastic(200.0)),
            Some(elastic(300.0)),
        ],
        Some(&[0.0, 0.0, 1.0]),
        Some([0.0, 1.0, 0.0]),
    )
    .unwrap();
    m
}

#[test]
fn default_3d_axes_validation_creation_and_snapshot_paths() {
    let mats = || {
        vec![
            Some(elastic(100.0)),
            Some(elastic(200.0)),
            Some(elastic(300.0)),
        ]
    };
    let mk3 = |c1: [f64; 3], c2: [f64; 3]| {
        let mut s = Session::new(3, 6).unwrap();
        s.add_node(1, &c1).unwrap();
        s.add_node(2, &c2).unwrap();
        s
    };
    // 创建：3D 缺省方向沿 z + 缺省 vecxz → badArgs；显式 vecxz 平行 → badArgs；沿 x 合法
    let mut m = mk3([0.0, 0.0, 0.0], [0.0, 0.0, 2.0]);
    let json0 = m.to_json_string().unwrap();
    let tag0 = m.next_elem_tag();
    let msg = expect_err(
        m.add_two_node_link(1, 2, mats(), None, None),
        "badArgs",
        "3D default along z + default vecxz",
    );
    assert!(msg.contains("parallel"), "{msg}");
    assert_eq!(m.to_json_string().unwrap(), json0);
    assert_eq!(m.next_elem_tag(), tag0);
    let msg = expect_err(
        m.add_two_node_link(1, 2, mats(), Some(&[0.0, 0.0, 1.0]), Some([0.0, 0.0, 1.0])),
        "badArgs",
        "explicit orientation + parallel vecxz",
    );
    assert!(msg.contains("parallel"), "{msg}");
    let mut okx = mk3([0.0, 0.0, 0.0], [2.0, 0.0, 0.0]);
    okx.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    okx.fix_node(2, &[3, 4, 5]).unwrap();
    okx.add_two_node_link(1, 2, mats(), None, None).unwrap();
    let pat = okx.plain_pattern();
    okx.nodal_load(pat, 2, vec![1.0, 2.0, 3.0, 0.0, 0.0, 0.0])
        .unwrap();
    okx.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    assert!(okx.basic_force(1).unwrap().iter().all(|v| v.is_finite()));

    // JSON 快照：合法模型（显式 orientation [0,0,1] + vecxz [0,1,0]，节点沿 z）
    let m = build_3d_link_z_valid();
    let src = m.to_json_string().unwrap();
    let try_json = |mutate: &dyn Fn(&mut Value)| -> Result<Session, FeaError> {
        let mut v: Value = serde_json::from_str(&src).unwrap();
        mutate(&mut v);
        Session::from_json_str(&v.to_string())
    };
    // orientation 改 null 后解析 x=(0,0,1)；vecxz 改 [0,0,1] 平行 → badArgs
    let e = try_json(&|v| {
        v["elements"][0]["orientation"] = Value::Null;
        v["elements"][0]["vecxz"] = serde_json::json!([0.0, 0.0, 1.0]);
    })
    .err()
    .unwrap();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("parallel"), "{e}");
    // orientation null + vecxz null（缺省 [0,0,1]）→ badArgs
    let e = try_json(&|v| {
        v["elements"][0]["orientation"] = Value::Null;
        v["elements"][0]["vecxz"] = Value::Null;
    })
    .err()
    .unwrap();
    assert_eq!(e.code(), "badArgs", "{e}");
    // orientation [0,0,1] + vecxz [0,0,1] 平行 → badArgs
    let e = try_json(&|v| {
        v["elements"][0]["vecxz"] = serde_json::json!([0.0, 0.0, 1.0]);
    })
    .err()
    .unwrap();
    assert_eq!(e.code(), "badArgs", "{e}");
    // orientation null + 原 vecxz [0,1,0] 不平行 → 合法（解析 x 仍为 (0,0,1)）
    let mut ok_v: Value = serde_json::from_str(&src).unwrap();
    ok_v["elements"][0]["orientation"] = Value::Null;
    let rj = Session::from_json_str(&ok_v.to_string()).unwrap();
    let ok_json = rj.to_json_string().unwrap();
    assert!(ok_json.contains("\"orientation\": null"), "{ok_json}");
    assert!(
        ok_json.contains("\"vecxz\": [\n          0.0,\n          1.0,\n          0.0\n        ]")
            || ok_json.contains("\"vecxz\": [0.0, 1.0, 0.0]"),
        "{ok_json}"
    );

    // 二进制：同一变异（重算 FNV）→ loadBinary 等价的 from_binary → badArgs
    let bin = m.to_binary().unwrap();
    let (header, recs) = feajs_io::decode_snapshot(&bin).unwrap();
    let idx = recs
        .iter()
        .position(|r| r.type_name == "TwoNodeLink")
        .unwrap();
    let mut recs_bad = recs.clone();
    {
        let st = &mut recs_bad[idx].state;
        assert!(set_field(st, "orientation", StateValue::Null));
        assert!(set_field(
            st,
            "vecxz",
            StateValue::Arr(vec![
                StateValue::num(0.0),
                StateValue::num(0.0),
                StateValue::num(1.0)
            ])
        ));
    }
    let bad_bin = feajs_io::encode_snapshot(&header, &recs_bad).unwrap();
    let e = Session::from_binary(&bad_bin).err().unwrap();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("parallel"), "{e}");
    // 二进制：orientation null + vecxz [0,1,0] → 合法
    let mut recs_ok = recs.clone();
    assert!(set_field(
        &mut recs_ok[idx].state,
        "orientation",
        StateValue::Null
    ));
    let ok_bin = feajs_io::encode_snapshot(&header, &recs_ok).unwrap();
    let rb = Session::from_binary(&ok_bin).unwrap();
    assert_eq!(rb.to_json_string().unwrap(), ok_json);
    // 二进制：orientation null + vecxz null（缺省平行）→ badArgs
    let mut recs_bad2 = recs.clone();
    {
        let st = &mut recs_bad2[idx].state;
        assert!(set_field(st, "orientation", StateValue::Null));
        assert!(set_field(st, "vecxz", StateValue::Null));
    }
    let bad_bin2 = feajs_io::encode_snapshot(&header, &recs_bad2).unwrap();
    let e = Session::from_binary(&bad_bin2).err().unwrap();
    assert_eq!(e.code(), "badArgs", "{e}");
}

#[test]
fn large_finite_orientation_and_vecxz_are_scale_invariant() {
    fn solve_2d(ori: &[f64]) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[0.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1]).unwrap();
        m.add_two_node_link(
            1,
            2,
            vec![Some(elastic(100.0)), Some(elastic(200.0))],
            Some(ori),
            None,
        )
        .unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 2, vec![1.0, 2.0]).unwrap();
        m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
        (
            m.node_disp(2).unwrap(),
            m.basic_force(1).unwrap(),
            m.basic_deformation(1).unwrap(),
        )
    }
    assert_eq!(solve_2d(&[1e308, 1e308]), solve_2d(&[1.0, 1.0]));

    fn solve_3d_ori(ori: &[f64]) -> (Vec<f64>, Vec<f64>) {
        let mut m = Session::new(3, 6).unwrap();
        m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
        m.add_node(2, &[0.0, 0.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
        m.fix_node(2, &[3, 4, 5]).unwrap();
        m.add_two_node_link(
            1,
            2,
            vec![
                Some(elastic(100.0)),
                Some(elastic(200.0)),
                Some(elastic(300.0)),
            ],
            Some(ori),
            None,
        )
        .unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 2, vec![1.0, 2.0, 3.0, 0.0, 0.0, 0.0])
            .unwrap();
        m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
        (m.node_disp(2).unwrap(), m.basic_force(1).unwrap())
    }
    assert_eq!(
        solve_3d_ori(&[1e308, 1e308, 0.0]),
        solve_3d_ori(&[1.0, 1.0, 0.0])
    );

    fn solve_3d_vecxz(vx: [f64; 3]) -> (Vec<f64>, Vec<f64>) {
        let mut m = Session::new(3, 6).unwrap();
        m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
        m.add_node(2, &[0.0, 0.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
        m.fix_node(2, &[3, 4, 5]).unwrap();
        m.add_two_node_link(
            1,
            2,
            vec![
                Some(elastic(100.0)),
                Some(elastic(200.0)),
                Some(elastic(300.0)),
            ],
            Some(&[0.0, 0.0, 1.0]),
            Some(vx),
        )
        .unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 2, vec![1.0, 2.0, 3.0, 0.0, 0.0, 0.0])
            .unwrap();
        m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
        (m.node_disp(2).unwrap(), m.basic_force(1).unwrap())
    }
    assert_eq!(
        solve_3d_vecxz([1e308, 1e308, 0.0]),
        solve_3d_vecxz([1.0, 1.0, 0.0])
    );
}
