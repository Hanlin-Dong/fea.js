// SPDX-License-Identifier: MIT OR Apache-2.0
//! L3 · 时程分析核心（M3-01）—— Newmark(0.5, 0.25) + 对角节点质量 + Rayleigh 阻尼，
//! 端到端对拍 `tests/golden/L3_newmark.json`（oracle: openseespy 3.8.0）。
//!
//! 4 个 golden case：`point_mass`（无单元质点，Constant 荷载）、`point_mass_linear`（Linear 序列）、
//! `sdof_undamped`（Truss k=100、m=1 单自由度）、`sdof_rayleigh`（同上加 αM=0.2 → C = 0.2·M；
//! βK 项用闭式单步解另测：u₁ = 1/1788，见 `sdof_beta_k_damping_matches_closed_form_first_step`）。

use feajs_api::{Algorithm, Constant, Linear, Newmark, Session};
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L3_newmark.json"
    ))
    .expect("tests/golden/L3_newmark.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn check_case(
    m: &mut Session,
    node: i32,
    dt: f64,
    steps: usize,
    algorithm: Algorithm,
    g: &serde_json::Value,
    key: &str,
) {
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let want = &g["values"][key];
    let t_w = want["t"].as_array().unwrap();
    let u_w = want["u"].as_array().unwrap();
    let v_w = want["v"].as_array().unwrap();
    let a_w = want["a"].as_array().unwrap();
    assert_eq!(u_w.len(), steps, "{key}: golden steps");

    let nm = Newmark::default();
    for k in 0..steps {
        let st = m
            .run_transient(SolverKind::BandGeneral, 1, dt, nm, algorithm)
            .unwrap_or_else(|e| panic!("{key} step {}: {e}", k + 1));
        assert_eq!(st.steps, 1);
        let u = m.node_disp(node).unwrap()[0];
        let v = m.node_vel(node).unwrap()[0];
        let a = m.node_accel(node).unwrap()[0];
        let (tw, uw, vw, aw) = (
            t_w[k].as_f64().unwrap(),
            u_w[k].as_f64().unwrap(),
            v_w[k].as_f64().unwrap(),
            a_w[k].as_f64().unwrap(),
        );
        assert!(
            close(st.time, tw, rtol, atol),
            "{key} step {}: t {} vs {tw}",
            k + 1,
            st.time
        );
        assert!(
            close(u, uw, rtol, atol),
            "{key} step {}: u {u} vs {uw}",
            k + 1
        );
        assert!(
            close(v, vw, rtol, atol),
            "{key} step {}: v {v} vs {vw}",
            k + 1
        );
        assert!(
            close(a, aw, rtol, atol),
            "{key} step {}: a {a} vs {aw}",
            k + 1
        );
    }
}

fn build_point_mass(series: Box<dyn feajs_api::TimeSeries>) -> Session {
    let mut m = Session::new(1, 1).unwrap();
    m.add_node(1, &[0.0]).unwrap();
    m.add_node(2, &[0.0]).unwrap();
    m.fix_node(1, &[0]).unwrap();
    m.set_node_mass(2, &[2.0]).unwrap();
    let p = m.plain_pattern_with(series);
    m.nodal_load(p, 2, vec![10.0]).unwrap();
    m
}

fn build_sdof(rayleigh: Option<(f64, f64)>) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    if let Some((am, bk)) = rayleigh {
        m.set_rayleigh(am, bk).unwrap();
    }
    m
}

#[test]
fn point_mass_constant_force_matches_golden() {
    let g = golden();
    let dt = g["values"]["point_mass"]["dt"].as_f64().unwrap();
    let steps = g["values"]["point_mass"]["u"].as_array().unwrap().len();
    let mut m = build_point_mass(Box::new(Constant::new(1.0)));
    check_case(&mut m, 2, dt, steps, Algorithm::Linear, &g, "point_mass");
    // 解析解：a = F/m = 5（每步）；末步 u 按梯形累积为 2.2625
    assert!((m.node_accel(2).unwrap()[0] - 5.0).abs() < 1e-9);
    assert!((m.node_disp(2).unwrap()[0] - 2.2625).abs() < 1e-9);
}

#[test]
fn point_mass_linear_series_matches_golden() {
    let g = golden();
    let dt = g["values"]["point_mass_linear"]["dt"].as_f64().unwrap();
    let steps = g["values"]["point_mass_linear"]["u"]
        .as_array()
        .unwrap()
        .len();
    let mut m = build_point_mass(Box::new(Linear::new(1.0)));
    check_case(
        &mut m,
        2,
        dt,
        steps,
        Algorithm::Linear,
        &g,
        "point_mass_linear",
    );
    // 第 1 步荷载 = 10·dt = 1 → a = 1/2 = 0.5
    assert!(close(
        m.node_accel(2).unwrap()[0],
        0.5 * steps as f64,
        1e-9,
        1e-12
    ));
}

#[test]
fn sdof_undamped_and_rayleigh_match_golden() {
    let g = golden();
    let dt = g["values"]["sdof_undamped"]["dt"].as_f64().unwrap();
    let steps = g["values"]["sdof_undamped"]["u"].as_array().unwrap().len();

    // 无阻尼：Linear 算法（线性系统一步精确）
    let mut m = build_sdof(None);
    check_case(&mut m, 2, dt, steps, Algorithm::Linear, &g, "sdof_undamped");

    // 有阻尼（αM=0.2）：对拍 golden；再用 NewtonRaphson 迭代（tol 1e-9）——与 Linear 一致
    let mut m = build_sdof(Some((0.2, 0.0)));
    check_case(&mut m, 2, dt, steps, Algorithm::Linear, &g, "sdof_rayleigh");
    let mut m2 = build_sdof(Some((0.2, 0.0)));
    let st = m2
        .run_transient(
            SolverKind::BandGeneral,
            1,
            dt,
            Newmark::default(),
            Algorithm::NewtonRaphson {
                tol: 1e-9,
                max_iter: 30,
            },
        )
        .unwrap();
    assert_eq!(st.steps, 1);
    assert!(st.iterations[0] >= 1);
    let u_want = g["values"]["sdof_rayleigh"]["u"][0].as_f64().unwrap();
    assert!(close(m2.node_disp(2).unwrap()[0], u_want, 1e-9, 1e-12));
}

#[test]
fn sdof_beta_k_damping_matches_closed_form_first_step() {
    // C = αM·M + βK·K：K=100, m=1, dt=0.05, Newmark(0.5, 0.25)：
    // a0=1600, a1=40 → K_eff = K + a0·m + a1·C = 100 + 1600 + 40·(0.2 + 0.02·100) = 1788 → u1 = 1/1788。
    let dt = 0.05;
    let mut m = build_sdof(Some((0.2, 0.02)));
    m.run_transient(
        SolverKind::BandGeneral,
        1,
        dt,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    let u1 = m.node_disp(2).unwrap()[0];
    assert!(
        (u1 - 1.0 / 1788.0).abs() < 1e-15,
        "u1 = {u1} vs {}",
        1.0 / 1788.0
    );
    // 有 βK 时阻尼更大：与无的 βK（只有 αM）相比，第 1 步位移更小
    let mut m0 = build_sdof(Some((0.2, 0.0)));
    m0.run_transient(
        SolverKind::BandGeneral,
        1,
        dt,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    assert!(u1 < m0.node_disp(2).unwrap()[0]);
}

#[test]
fn transient_failure_rolls_back_disp_vel_accel_and_time() {
    let dt = 0.05;
    let mut m = build_sdof(Some((0.2, 0.02)));
    // 先成功 2 步
    m.run_transient(
        SolverKind::BandGeneral,
        2,
        dt,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    let (t0, u0, v0, a0) = (
        m.time,
        m.node_disp(2).unwrap(),
        m.node_vel(2).unwrap(),
        m.node_accel(2).unwrap(),
    );
    assert!(u0[0].abs() > 1e-6);
    assert!(v0[0].abs() > 1e-6);
    assert!(a0[0].abs() > 1e-6);

    // 第 3 步：Newton 只给 1 次迭代 → 不收敛（‖Δu‖ 不会低于 tol）→ 回滚
    let e = m
        .run_transient(
            SolverKind::BandGeneral,
            1,
            dt,
            Newmark::default(),
            Algorithm::NewtonRaphson {
                tol: 1e-9,
                max_iter: 1,
            },
        )
        .unwrap_err();
    assert_eq!(e.code(), "convergence");
    assert_eq!(m.time, t0);
    assert_eq!(m.node_disp(2).unwrap(), u0);
    assert_eq!(m.node_vel(2).unwrap(), v0);
    assert_eq!(m.node_accel(2).unwrap(), a0);

    // 回滚后仍可继续（正常 Newton 多迭代）
    let st = m
        .run_transient(
            SolverKind::BandGeneral,
            1,
            dt,
            Newmark::default(),
            Algorithm::NewtonRaphson {
                tol: 1e-9,
                max_iter: 30,
            },
        )
        .unwrap();
    assert_eq!(st.steps, 1);
    assert!(close(m.time, t0 + dt, 1e-12, 1e-12));
    assert_ne!(m.node_disp(2).unwrap(), u0);
}
