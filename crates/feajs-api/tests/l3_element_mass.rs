// SPDX-License-Identifier: MIT OR Apache-2.0
//! L3 · 单元质量（M3-02）—— `Truss` / `ElasticBeamColumn2D` 的集中 / 一致质量矩阵，
//! 端到端对拍 `tests/golden/L3_element_mass.json`（oracle: openseespy 3.8.0）。
//!
//! 7 个 golden case：`truss_lumped` / `truss_consistent`（2D 桁架 A=1, E=100, rho=0.02 → m=rho·A·L=0.02；
//! 节点 2 固定 uy、Fx=1）· `truss_consistent_a2`（A=2、rho=0.02 → m=0.04，锁定「rho = 质量密度」语义：
//! OpenSees 的 `-rho` 是单位长度质量 `rho_os = rho·A`）；`beam2d_lumped` / `beam2d_lumped_a2` / `beam2d_consistent` /
//! `beam2d_consistent_inclined`（悬臂梁 A=1 或 2, E=100, I=0.01, rho=0.02、Fy=1；(0,0)-(3,4) 斜梁检验 `Tᵀ m T`）。
//! 都是 Constant 序列、dt=0.05、10 步。
//! 每步记录节点 2 全部 dof 的 `[disp, vel, accel]`。
//! 首步闭式：Truss 集中 `u₁ = 1/(100 + 1600·(m/2)) = 1/116`；一致 `u₁ = 1/(100 + 1600·(m/3))`。

use feajs_api::{Algorithm, Constant, Newmark, Session};
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L3_element_mass.json"
    ))
    .expect("tests/golden/L3_element_mass.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn check_case(
    m: &mut Session,
    node: i32,
    ndf: usize,
    dt: f64,
    steps: usize,
    g: &serde_json::Value,
    key: &str,
) {
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let want = &g["values"][key];
    let t_w = want["t"].as_array().unwrap();
    let r_w = want["r"].as_array().unwrap();
    assert_eq!(r_w.len(), steps, "{key}: golden steps");
    assert_eq!(want["dt"].as_f64().unwrap(), dt, "{key}: golden dt");
    let nm = Newmark::default();
    for k in 0..steps {
        let st = m
            .run_transient(SolverKind::BandGeneral, 1, dt, nm, Algorithm::Linear)
            .unwrap_or_else(|e| panic!("{key} step {}: {e}", k + 1));
        let tw = t_w[k].as_f64().unwrap();
        assert!(
            close(st.time, tw, rtol, atol),
            "{key} step {}: t {} vs {tw}",
            k + 1,
            st.time
        );
        let u = m.node_disp(node).unwrap();
        let v = m.node_vel(node).unwrap();
        let a = m.node_accel(node).unwrap();
        let row = r_w[k].as_array().unwrap();
        assert_eq!(row.len(), 3 * ndf, "{key}: record width");
        for d in 0..ndf {
            let (uw, vw, aw) = (
                row[3 * d].as_f64().unwrap(),
                row[3 * d + 1].as_f64().unwrap(),
                row[3 * d + 2].as_f64().unwrap(),
            );
            assert!(
                close(u[d], uw, rtol, atol),
                "{key} step {} dof {d}: u {} vs {uw}",
                k + 1,
                u[d]
            );
            assert!(
                close(v[d], vw, rtol, atol),
                "{key} step {} dof {d}: v {} vs {vw}",
                k + 1,
                v[d]
            );
            assert!(
                close(a[d], aw, rtol, atol),
                "{key} step {} dof {d}: a {} vs {aw}",
                k + 1,
                a[d]
            );
        }
    }
}

fn build_truss(consistent: bool, a: f64) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss_with_mass(
        1,
        2,
        a,
        Box::new(Elastic::new(100.0).unwrap()),
        0.02,
        consistent,
    )
    .unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m
}

fn build_beam(consistent: bool, xj: f64, yj: f64, a: f64) -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[xj, yj]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d_with_mass(1, 2, a, 100.0, 0.01, false, 0.02, consistent)
        .unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![0.0, 1.0, 0.0]).unwrap();
    m
}

#[test]
fn truss_lumped_matches_golden_and_closed_form() {
    let g = golden();
    let dt = g["values"]["truss_lumped"]["dt"].as_f64().unwrap();
    let steps = g["values"]["truss_lumped"]["r"].as_array().unwrap().len();
    let mut m = build_truss(false, 1.0);
    check_case(&mut m, 2, 2, dt, steps, &g, "truss_lumped");
    // 首步闭式：K = 100，集中质量 M22 = m/2 = 0.01，a0 = 1/(0.25·0.05²) = 1600
    // → u₁ = 1 / (100 + 1600·0.01) = 1/116
    let u1 = g["values"]["truss_lumped"]["r"][0][0].as_f64().unwrap();
    assert!(close(u1, 1.0 / 116.0, 1e-14, 1e-15), "u1 = {u1}");
}

#[test]
fn truss_consistent_matches_golden_and_closed_form() {
    let g = golden();
    let dt = g["values"]["truss_consistent"]["dt"].as_f64().unwrap();
    let steps = g["values"]["truss_consistent"]["r"]
        .as_array()
        .unwrap()
        .len();
    let mut m = build_truss(true, 1.0);
    check_case(&mut m, 2, 2, dt, steps, &g, "truss_consistent");
    // 首步闭式：一致质量 M22 = m/3 = 0.02/3 → u₁ = 1 / (100 + 1600·0.02/3)
    let u1 = g["values"]["truss_consistent"]["r"][0][0].as_f64().unwrap();
    assert!(
        close(u1, 1.0 / (100.0 + 1600.0 * 0.02 / 3.0), 1e-14, 1e-15),
        "u1 = {u1}"
    );
}

#[test]
fn truss_mass_density_scales_with_area_a2_matches_golden() {
    // rho = 质量密度：A=2 → m = rho·A·L = 0.04（m/3 一致）；EA/L = 200
    // u₁ = 1 / (200 + 1600·0.04/3) = 1/221.3333… = 0.004518072289156626
    let g = golden();
    let dt = g["values"]["truss_consistent_a2"]["dt"].as_f64().unwrap();
    let steps = g["values"]["truss_consistent_a2"]["r"]
        .as_array()
        .unwrap()
        .len();
    let mut m = build_truss(true, 2.0);
    check_case(&mut m, 2, 2, dt, steps, &g, "truss_consistent_a2");
    let u1 = g["values"]["truss_consistent_a2"]["r"][0][0]
        .as_f64()
        .unwrap();
    assert!(
        close(u1, 1.0 / (200.0 + 1600.0 * 0.04 / 3.0), 1e-14, 1e-15),
        "u1 = {u1}"
    );
}

#[test]
fn beam2d_lumped_and_consistent_match_golden() {
    let g = golden();
    let dt = g["values"]["beam2d_lumped"]["dt"].as_f64().unwrap();
    let steps = g["values"]["beam2d_lumped"]["r"].as_array().unwrap().len();
    let mut m = build_beam(false, 1.0, 0.0, 1.0);
    check_case(&mut m, 2, 3, dt, steps, &g, "beam2d_lumped");
    let mut m = build_beam(false, 1.0, 0.0, 2.0);
    check_case(&mut m, 2, 3, dt, steps, &g, "beam2d_lumped_a2");
    let mut m = build_beam(true, 1.0, 0.0, 1.0);
    check_case(&mut m, 2, 3, dt, steps, &g, "beam2d_consistent");
    let mut m = build_beam(true, 3.0, 4.0, 1.0);
    check_case(&mut m, 2, 3, dt, steps, &g, "beam2d_consistent_inclined");
}

#[test]
fn beam2d_first_step_closed_forms() {
    let g = golden();
    // 集中：K_ff = [[12,−6],[−6,4]]（EI=1, L=1 的弯剪块），M_ff = [[m/2,0],[0,0]]，a0 = 1600，F = [1,0]
    // → (K + a0·M) = [[12+16, −6],[−6, 4]] → det = 76 → uy = 4/76 = 1/19，rz = 6/76 = 3/38
    let row = &g["values"]["beam2d_lumped"]["r"][0];
    let (uy, rz) = (row[3].as_f64().unwrap(), row[6].as_f64().unwrap());
    assert!(close(uy, 1.0 / 19.0, 1e-13, 1e-15), "lumped uy = {uy}");
    assert!(close(rz, 3.0 / 38.0, 1e-13, 1e-15), "lumped rz = {rz}");
    // A=2 集中：m = rho·A·L = 0.04 → a0·m/2 = 32 → [[44,−6],[−6,4]] → uy = 4/140 = 1/35，rz = 6/140 = 3/70
    let row = &g["values"]["beam2d_lumped_a2"]["r"][0];
    let (uy2, rz2) = (row[3].as_f64().unwrap(), row[6].as_f64().unwrap());
    assert!(close(uy2, 1.0 / 35.0, 1e-13, 1e-15), "lumped a2 uy = {uy2}");
    assert!(close(rz2, 3.0 / 70.0, 1e-13, 1e-15), "lumped a2 rz = {rz2}");
    // 一致：M_ff = m/420·[[156,−22],[−22,4]]（m=0.02）→ 解 2×2：(K + a0·M)·d = [1,0]
    let mm = 0.02 / 420.0;
    let (k11, k12, k22) = (
        12.0 + 1600.0 * 156.0 * mm,
        -6.0 - 1600.0 * 22.0 * mm,
        4.0 + 1600.0 * 4.0 * mm,
    );
    let det = k11 * k22 - k12 * k12;
    let row = &g["values"]["beam2d_consistent"]["r"][0];
    let (uy, rz) = (row[3].as_f64().unwrap(), row[6].as_f64().unwrap());
    assert!(close(uy, k22 / det, 1e-13, 1e-15), "consistent uy = {uy}");
    assert!(close(rz, -k12 / det, 1e-13, 1e-15), "consistent rz = {rz}");
}

#[test]
fn element_mass_validation() {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    let e = m
        .add_truss_with_mass(
            1,
            2,
            1.0,
            Box::new(Elastic::new(100.0).unwrap()),
            -0.01,
            false,
        )
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    let e = m
        .add_truss_with_mass(
            1,
            2,
            1.0,
            Box::new(Elastic::new(100.0).unwrap()),
            f64::NAN,
            false,
        )
        .unwrap_err();
    assert_eq!(e.code(), "nonFinite");
    let mut b = Session::new(2, 3).unwrap();
    b.add_node(1, &[0.0, 0.0]).unwrap();
    b.add_node(2, &[1.0, 0.0]).unwrap();
    let e = b
        .add_beam2d_with_mass(1, 2, 1.0, 100.0, 0.01, false, -0.01, false)
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    let e = b
        .add_beam2d_with_mass(1, 2, 1.0, 100.0, 0.01, false, f64::INFINITY, false)
        .unwrap_err();
    assert_eq!(e.code(), "nonFinite");
    // rho = 0 等价于无质量：能加单元且不产生质量
    b.add_beam2d_with_mass(1, 2, 1.0, 100.0, 0.01, false, 0.0, true)
        .unwrap();
}
