// SPDX-License-Identifier: MIT OR Apache-2.0
//! L2 · 弹性梁柱 2D（`ElasticBeamColumn2D` + `Linear2D`）— 端到端对拍
//! `tests/golden/L2_beam2d.json`（oracle: openseespy 3.8.0）。
//!
//! 两个模型：水平悬臂（闭合解 PL³/3EI）· 斜悬臂（判别全局/局部坐标变换）。

use feajs_api::Session;
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L2_beam2d.json"
    ))
    .expect("tests/golden/L2_beam2d.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn nums(v: &serde_json::Value) -> Vec<f64> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect()
}

struct Solved {
    disp2: Vec<f64>,
    reactions: Vec<f64>,
    force: Vec<f64>,
    basic_force: Vec<f64>,
    basic_deformation: Vec<f64>,
}

/// 悬臂：节点 1 (0,0) 固定（ux,uy,rz），节点 2 (x2,y2)；1 个 ElasticBeamColumn2D。
fn solve(x2: f64, y2: f64, a: f64, e: f64, iz: f64, load: [f64; 3], solver: &str) -> Solved {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[x2, y2]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, a, e, iz).unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, load.to_vec()).unwrap();
    let stats = m
        .run_static(SolverKind::parse(solver).unwrap(), 1, 1.0)
        .unwrap();
    assert_eq!(stats.iterations, vec![1]);
    Solved {
        disp2: m.node_disp(2).unwrap(),
        reactions: m.reactions(),
        force: m.element_force(1).unwrap(),
        basic_force: m.basic_force(1).unwrap(),
        basic_deformation: m.basic_deformation(1).unwrap(),
    }
}

const SOLVERS: [&str; 6] = [
    "bandGeneral",
    "bandSPD",
    "fullGeneral",
    "profileSPD",
    "sparseGeneral",
    "sparseSYM",
];

struct ModelSpec {
    label: &'static str,
    x2: f64,
    y2: f64,
    a: f64,
    e: f64,
    iz: f64,
    load: [f64; 3],
}

fn check_model(v: &serde_json::Value, m: &ModelSpec) {
    let ModelSpec {
        label,
        x2,
        y2,
        a,
        e,
        iz,
        load,
    } = *m;
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap_or(1e-10);
    let atol = g["tolerance"]["atol"].as_f64().unwrap_or(1e-12);
    let g_disp = nums(&v["nodeDisp"]["2"]);
    let g_r1 = nums(&v["reactions"]["1"]);
    let g_r2 = nums(&v["reactions"]["2"]);
    let g_force = nums(&v["eleForce"]);
    let g_bf = nums(&v["basicForce"]);
    let g_bd = nums(&v["basicDeformation"]);

    for solver in SOLVERS {
        let s = solve(x2, y2, a, e, iz, load, solver);
        for k in 0..3 {
            assert!(
                close(s.disp2[k], g_disp[k], rtol, atol),
                "{label}/{solver}: disp2[{k}] = {} vs golden {}",
                s.disp2[k],
                g_disp[k]
            );
            assert!(
                close(s.basic_force[k], g_bf[k], rtol, atol),
                "{label}/{solver}: basicForce[{k}] = {} vs golden {}",
                s.basic_force[k],
                g_bf[k]
            );
            assert!(
                close(s.basic_deformation[k], g_bd[k], rtol, atol),
                "{label}/{solver}: basicDeformation[{k}] = {} vs golden {}",
                s.basic_deformation[k],
                g_bd[k]
            );
        }
        for k in 0..6 {
            assert!(
                close(s.force[k], g_force[k], rtol, atol),
                "{label}/{solver}: force[{k}] = {} vs golden {}",
                s.force[k],
                g_force[k]
            );
        }
        // reactions: node1[0..3] + node2[0..3]（node2 是自由 dof → ≈0）
        for k in 0..3 {
            assert!(
                close(s.reactions[k], g_r1[k], rtol, atol),
                "{label}/{solver}: R1[{k}] = {} vs golden {}",
                s.reactions[k],
                g_r1[k]
            );
            assert!(
                close(s.reactions[3 + k], g_r2[k], rtol, atol),
                "{label}/{solver}: R2[{k}] = {} vs golden {}",
                s.reactions[3 + k],
                g_r2[k]
            );
        }
        // 平衡：ΣR + ΣP = 0（合力 + 对原点的合力矩）
        let mut sx = 0.0;
        let mut sy = 0.0;
        let mut sm = 0.0;
        for (ni, (nx, ny)) in [(1usize, (0.0f64, 0.0f64)), (2, (x2, y2))] {
            let r = &s.reactions[(ni - 1) * 3..ni * 3];
            sx += r[0];
            sy += r[1];
            sm += r[2] + nx * r[1] - ny * r[0];
        }
        sx += load[0];
        sy += load[1];
        sm += load[2] + x2 * load[1] - y2 * load[0];
        assert!(sx.abs() < 1e-8, "{label}/{solver}: ΣFx = {sx}");
        assert!(sy.abs() < 1e-8, "{label}/{solver}: ΣFy = {sy}");
        assert!(sm.abs() < 1e-6, "{label}/{solver}: ΣM = {sm}");
    }
}

#[test]
fn horizontal_cantilever_matches_golden_all_solvers() {
    let g = golden();
    check_model(
        &g["values"]["horizontal"],
        &ModelSpec {
            label: "horizontal",
            x2: 120.0,
            y2: 0.0,
            a: 10.0,
            e: 30000.0,
            iz: 100.0,
            load: [0.0, -10.0, 0.0],
        },
    );
}

#[test]
fn inclined_cantilever_matches_golden_all_solvers() {
    let g = golden();
    check_model(
        &g["values"]["inclined"],
        &ModelSpec {
            label: "inclined",
            x2: 3.0,
            y2: 4.0,
            a: 2.0,
            e: 1000.0,
            iz: 0.5,
            load: [5.0, -10.0, 20.0],
        },
    );
}

#[test]
fn closed_form_cantilever_pl3_3ei() {
    // 水平悬臂：uy = −PL³/3EI, rz = −PL²/2EI；反力 [0, P, PL]
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[120.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 10.0, 30000.0, 100.0).unwrap();
    let pat = m.plain_pattern();
    m.nodal_load(pat, 2, vec![0.0, -10.0, 0.0]).unwrap();
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();

    let p = 10.0_f64;
    let (l, e, iz): (f64, f64, f64) = (120.0, 30000.0, 100.0);
    let u = m.node_disp(2).unwrap();
    assert!((u[0]).abs() < 1e-12);
    assert!((u[1] + p * l.powi(3) / (3.0 * e * iz)).abs() < 1e-9);
    assert!((u[2] + p * l.powi(2) / (2.0 * e * iz)).abs() < 1e-12);

    let r = m.reactions();
    assert!(r[0].abs() < 1e-9);
    assert!((r[1] - p).abs() < 1e-9);
    assert!((r[2] - p * l).abs() < 1e-7);
    // 自由 dof 上 ≈ 0
    for (k, v) in r.iter().enumerate().skip(3) {
        assert!(v.abs() < 1e-8, "R[{k}] = {v}");
    }
    // axialForce = N（此例为纯弯 → 0）
    assert!(m.axial_force(1).unwrap().abs() < 1e-10);
}

#[test]
fn system_matrix_and_queries() {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[3.0, 4.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 2.0, 1000.0, 0.5).unwrap();

    // is_fixed / dof 名称（ndm=2, ndf=3 → [ux, uy, rz]）
    assert!(m.is_fixed(1, 0).unwrap());
    assert!(m.is_fixed(1, 2).unwrap());
    assert!(!m.is_fixed(2, 2).unwrap());
    assert_eq!(m.is_fixed(2, 3).unwrap_err().code(), "badArgs");

    // systemMatrix：6×6，对称；刚体平动零能
    let (n, trip) = m.system_matrix().unwrap();
    assert_eq!(n, 6);
    let mut k = vec![0.0f64; 36];
    for (r, c, v) in &trip {
        k[r * 6 + c] += *v;
    }
    for r in 0..6 {
        for c in 0..6 {
            assert!((k[r * 6 + c] - k[c * 6 + r]).abs() < 1e-9, "not symmetric");
        }
    }
    // 刚体模态零能：x 平动、y 平动、绕原点转动（i 在原点，j 在 (3,4)）
    let modes: [[f64; 6]; 3] = [
        [1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0, -4.0, 3.0, 1.0],
    ];
    for (mi, mode) in modes.iter().enumerate() {
        for r in 0..6 {
            let f: f64 = (0..6).map(|c| k[r * 6 + c] * mode[c]).sum();
            assert!(f.abs() < 1e-8, "rigid mode {mi} row {r}: {f}");
        }
    }
    // 解析值：EA/L=400, EI=500 → a1=400, a2=12EI/L³=48, a3=6EI/L²=120；c=0.6, s=0.8
    // K[0] = [a1 c² + a2 s², (a1−a2) c s, −a3 s, −(a1 c² + a2 s²), −(a1−a2) c s, −a3 s]
    assert!((k[0] - (400.0 * 0.36 + 48.0 * 0.64)).abs() < 1e-9);
    assert!((k[1] - (400.0 - 48.0) * 0.48).abs() < 1e-9);
    assert!((k[2] + 120.0 * 0.8).abs() < 1e-9);
    assert!((k[3] + k[0]).abs() < 1e-9);
    assert!((k[4] + k[1]).abs() < 1e-9);

    // Truss 没有 basicForce → unimplemented
    let mut m2 = Session::new(2, 2).unwrap();
    m2.add_node(1, &[0.0, 0.0]).unwrap();
    m2.add_node(2, &[1.0, 0.0]).unwrap();
    m2.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    assert_eq!(m2.basic_force(1).unwrap_err().code(), "unimplemented");
    assert_eq!(m2.basic_deformation(1).unwrap_err().code(), "unimplemented");
    assert_eq!(m2.basic_force(99).unwrap_err().code(), "notFound");
    assert_eq!(m2.axial_force(99).unwrap_err().code(), "notFound");
}

#[test]
fn beam_errors() {
    // ndm/ndf 不匹配
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    assert_eq!(
        m.add_beam2d(1, 2, 1.0, 1.0, 1.0).unwrap_err().code(),
        "badArgs"
    );
    let mut m3 = Session::new(3, 3).unwrap();
    m3.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m3.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
    assert_eq!(
        m3.add_beam2d(1, 2, 1.0, 1.0, 1.0).unwrap_err().code(),
        "badArgs"
    );

    let mut f = Session::new(2, 3).unwrap();
    f.add_node(1, &[0.0, 0.0]).unwrap();
    f.add_node(2, &[0.0, 0.0]).unwrap(); // 同点 → 零长度
    f.add_node(3, &[5.0, 0.0]).unwrap();
    assert_eq!(
        f.add_beam2d(1, 2, 1.0, 1.0, 1.0).unwrap_err().code(),
        "badArgs"
    );
    assert_eq!(
        f.add_beam2d(1, 3, 0.0, 1.0, 1.0).unwrap_err().code(),
        "badArgs"
    );
    assert_eq!(
        f.add_beam2d(1, 3, 1.0, f64::NAN, 1.0).unwrap_err().code(),
        "nonFinite"
    );
    assert_eq!(
        f.add_beam2d(1, 3, 1.0, 1.0, -1.0).unwrap_err().code(),
        "badArgs"
    );
    assert_eq!(
        f.add_beam2d(1, 99, 1.0, 1.0, 1.0).unwrap_err().code(),
        "notFound"
    );
}
