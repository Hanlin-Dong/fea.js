// SPDX-License-Identifier: MIT OR Apache-2.0
//! L2 · ElasticBeamColumn3D — 3D 线弹性梁柱单元（`ndm = 3, ndf = 6`, `Linear3D` / `vecxz`），
//! 端到端对拍 `tests/golden/L2_beam3d.json`（oracle: openseespy 3.8.0）。
//!
//! 三个 case：`cantilever`（悬臂 x 向，vecxz=[0,0,1]）· `inclined`（斜杆 (30,40,50)，vecxz=[1,2,3]）·
//! `frame3d`（柱 + 两根水平梁的 3 杆 3D 刚架）。线性静力（`Algorithm::Linear`，一步 LoadControl）。

use feajs_api::{Algorithm, Integrator, Session};
use feajs_numerics::SolverKind;

const PROPS: (f64, f64, f64, f64, f64, f64) = (10.0, 30000.0, 12000.0, 50.0, 60.0, 100.0);
const LOADS: [f64; 6] = [2.0, 5.0, -3.0, 7.0, 11.0, -13.0];

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L2_beam3d.json"
    ))
    .expect("tests/golden/L2_beam3d.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn cmp_vec(got: &[f64], want: &serde_json::Value, rtol: f64, atol: f64, what: &str) {
    let arr = want.as_array().unwrap();
    assert_eq!(
        got.len(),
        arr.len(),
        "{what}: len {} vs {}",
        got.len(),
        arr.len()
    );
    for (i, w) in arr.iter().enumerate() {
        let wv = w.as_f64().unwrap();
        assert!(
            close(got[i], wv, rtol, atol),
            "{what}[{i}]: {} vs {wv}",
            got[i]
        );
    }
}

fn add_beam(m: &mut Session, i: i32, j: i32, vecxz: [f64; 3]) {
    let (a, e, g, jt, iy, iz) = PROPS;
    m.add_beam3d(i, j, a, e, g, jt, iy, iz, vecxz).unwrap();
}

fn single_case(key: &str, p2: [f64; 3], vecxz: [f64; 3]) {
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let want = &g["values"][key];

    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &p2).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    add_beam(&mut m, 1, 2, vecxz);
    let p = m.plain_pattern();
    m.nodal_load(p, 2, LOADS.to_vec()).unwrap();
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        Algorithm::Linear,
    )
    .unwrap();
    let d2 = m.node_disp(2).unwrap();
    cmp_vec(&d2, &want["disp2"], rtol, atol, &format!("{key} disp2"));
    let r1 = m.reactions();
    cmp_vec(&r1[..6], &want["R1"], rtol, atol, &format!("{key} R1"));
    let f = m.element_force(1).unwrap();
    cmp_vec(&f, &want["force"], rtol, atol, &format!("{key} force"));
    let lf = m.basic_force(1).unwrap();
    cmp_vec(
        &lf,
        &want["localForce"],
        rtol,
        atol,
        &format!("{key} localForce"),
    );
    // 轴力（拉正）与 localForce[0] 反号；OpenSees basicForce[0] 即 N
    assert!((m.axial_force(1).unwrap() + lf[0]).abs() < 1e-9);
}

#[test]
fn beam3d_cantilever_matches_golden() {
    single_case("cantilever", [100.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
}

#[test]
fn beam3d_inclined_matches_golden() {
    single_case("inclined", [30.0, 40.0, 50.0], [1.0, 2.0, 3.0]);
}

#[test]
fn beam3d_frame3d_matches_golden() {
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let want = &g["values"]["frame3d"];

    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0, 100.0]).unwrap();
    m.add_node(3, &[120.0, 0.0, 100.0]).unwrap();
    m.add_node(4, &[0.0, -80.0, 100.0]).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    add_beam(&mut m, 1, 2, [1.0, 0.0, 0.0]); // 柱（沿 z）
    add_beam(&mut m, 2, 3, [0.0, 0.0, 1.0]); // 梁（沿 x）
    add_beam(&mut m, 2, 4, [0.0, 0.0, 1.0]); // 梁（沿 −y）
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![0.0, 5.0, -2.0, 3.0, 0.0, 0.0])
        .unwrap();
    m.nodal_load(p, 4, vec![4.0, 0.0, 0.0, 0.0, -6.0, 0.0])
        .unwrap();
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        Algorithm::Linear,
    )
    .unwrap();
    cmp_vec(
        &m.node_disp(2).unwrap(),
        &want["disp2"],
        rtol,
        atol,
        "frame3d disp2",
    );
    cmp_vec(
        &m.node_disp(3).unwrap(),
        &want["disp3"],
        rtol,
        atol,
        "frame3d disp3",
    );
    cmp_vec(
        &m.node_disp(4).unwrap(),
        &want["disp4"],
        rtol,
        atol,
        "frame3d disp4",
    );
    let r1 = m.reactions();
    cmp_vec(&r1[..6], &want["R1"], rtol, atol, "frame3d R1");
    for (k, key) in [(1, "localForce1"), (2, "localForce2"), (3, "localForce3")] {
        cmp_vec(
            &m.basic_force(k).unwrap(),
            &want[key],
            rtol,
            atol,
            &format!("frame3d {key}"),
        );
    }
    // 全局平衡（对原点取矩）：ΣF = 0；ΣM = R1[3..6] + Σ(r×F + M_applied) = 0
    let f3 = [0.0, 5.0, -2.0];
    let f4 = [4.0, 0.0, 0.0];
    let m3 = [3.0, 0.0, 0.0];
    let m4 = [0.0, -6.0, 0.0];
    for a in 0..3 {
        let force_sum = r1[a] + f3[a] + f4[a];
        assert!(
            force_sum.abs() < 1e-8,
            "global force equilibrium[{a}] = {force_sum}"
        );
    }
    let cross = |r: [f64; 3], f: [f64; 3]| -> [f64; 3] {
        [
            r[1] * f[2] - r[2] * f[1],
            r[2] * f[0] - r[0] * f[2],
            r[0] * f[1] - r[1] * f[0],
        ]
    };
    let c3 = cross([120.0, 0.0, 100.0], f3);
    let c4 = cross([0.0, -80.0, 100.0], f4);
    for a in 0..3 {
        let mm = r1[3 + a] + c3[a] + c4[a] + m3[a] + m4[a];
        assert!(mm.abs() < 1e-7, "global moment equilibrium[{a}] = {mm}");
    }
}

#[test]
fn beam3d_errors() {
    // 2D 模型不能用 3D 梁
    let mut m2 = Session::new(2, 3).unwrap();
    m2.add_node(1, &[0.0, 0.0]).unwrap();
    m2.add_node(2, &[1.0, 0.0]).unwrap();
    assert_eq!(
        m2.add_beam3d(
            1,
            2,
            10.0,
            30000.0,
            12000.0,
            50.0,
            60.0,
            100.0,
            [0.0, 0.0, 1.0]
        )
        .unwrap_err()
        .code(),
        "badArgs"
    );
    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[100.0, 0.0, 0.0]).unwrap();
    // 零长度
    m.add_node(3, &[0.0, 0.0, 0.0]).unwrap();
    assert_eq!(
        m.add_beam3d(
            1,
            3,
            10.0,
            30000.0,
            12000.0,
            50.0,
            60.0,
            100.0,
            [0.0, 0.0, 1.0]
        )
        .unwrap_err()
        .code(),
        "badArgs"
    );
    // vecxz 平行杆轴
    assert_eq!(
        m.add_beam3d(
            1,
            2,
            10.0,
            30000.0,
            12000.0,
            50.0,
            60.0,
            100.0,
            [1.0, 0.0, 0.0]
        )
        .unwrap_err()
        .code(),
        "badArgs"
    );
    // vecxz 零向量 / NaN
    assert_eq!(
        m.add_beam3d(
            1,
            2,
            10.0,
            30000.0,
            12000.0,
            50.0,
            60.0,
            100.0,
            [0.0, 0.0, 0.0]
        )
        .unwrap_err()
        .code(),
        "badArgs"
    );
    assert_eq!(
        m.add_beam3d(
            1,
            2,
            10.0,
            30000.0,
            12000.0,
            50.0,
            60.0,
            100.0,
            [f64::NAN, 0.0, 1.0]
        )
        .unwrap_err()
        .code(),
        "nonFinite"
    );
    // 参数非正 / NaN
    assert_eq!(
        m.add_beam3d(
            1,
            2,
            0.0,
            30000.0,
            12000.0,
            50.0,
            60.0,
            100.0,
            [0.0, 0.0, 1.0]
        )
        .unwrap_err()
        .code(),
        "badArgs"
    );
    assert_eq!(
        m.add_beam3d(
            1,
            2,
            10.0,
            f64::INFINITY,
            12000.0,
            50.0,
            60.0,
            100.0,
            [0.0, 0.0, 1.0]
        )
        .unwrap_err()
        .code(),
        "nonFinite"
    );
    // 缺节点
    assert_eq!(
        m.add_beam3d(
            1,
            42,
            10.0,
            30000.0,
            12000.0,
            50.0,
            60.0,
            100.0,
            [0.0, 0.0, 1.0]
        )
        .unwrap_err()
        .code(),
        "notFound"
    );
}
