// SPDX-License-Identifier: MIT OR Apache-2.0
//! L3 · 时程积分器补全（M3-05）—— 端到端对拍 `tests/golden/L3_integrators.json`（oracle: openseespy 3.8.0）。
//!
//! 覆盖：
//! - `HHT`（alpha = 0.0 / 0.5 / 0.9 / 1.0；`Constant` 与 `Linear` 荷载 → 验证 `P_n` / `f_n` 加权）；
//! - `TRBDF2`（`Linear` / `Constant` 荷载 → 验证梯形 ↔ BDF2 交替整步）；
//! - Rayleigh 4 项（`alphaM` / `betaK` / `betaKinit` / `betaKcomm`）：悬臂 `ElasticBeamColumn2D`
//!   （Newmark & HHT）与悬臂 `DispBeamColumn2D` + Steel01 纤维截面（屈服后 `K_t` / `K_0` / `K_c` 分离）。
//!
//! 另含 fea.js 语义测试：失败步不推进 TRBDF2 奇偶/历史；非 TRBDF2 步打断交替链后从梯形重开。

use feajs_api::{
    Algorithm, Constant, Hht, IntegrationRule, Linear, Newmark, Session, TransientIntegrator,
    Trbdf2,
};
use feajs_materials::{rect_patch_fibers, Elastic, FiberSection2D, Steel01};
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L3_integrators.json"
    ))
    .expect("tests/golden/L3_integrators.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

/// 逐步跑 `m`（每次 1 步），与 golden 的 `t` / 节点 `node` 全部 ndf 的 `[u, v, a]` 对拍。
fn check(
    m: &mut Session,
    node: i32,
    ndf: usize,
    integrator: TransientIntegrator,
    alg: Algorithm,
    g: &serde_json::Value,
    key: &str,
) {
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let want = &g["values"][key];
    let dt = want["dt"].as_f64().unwrap();
    let t_w = want["t"].as_array().unwrap();
    let r_w = want["r"].as_array().unwrap();
    for k in 0..r_w.len() {
        let st = m
            .run_transient_integrator(SolverKind::BandGeneral, 1, dt, integrator, alg)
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

fn build_sdof(series: Box<dyn feajs_api::TimeSeries>) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern_with(series);
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m
}

/// 水平悬臂 (0,0)-(1,0)：A=0.1, E=100, I=0.01；节点 2 质量 (0.5, 0.5, 0.01)、集中力 Fy=0.2。
fn build_beam(ray: [f64; 4]) -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.set_node_mass(2, &[0.5, 0.5, 0.01]).unwrap();
    m.add_beam2d(1, 2, 0.1, 100.0, 0.01).unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![0.0, 0.2, 0.0]).unwrap();
    m.set_rayleigh_full(ray[0], ray[1], ray[2], ray[3]).unwrap();
    m
}

/// 非线性悬臂 `DispBeamColumn2D` + Steel01(Fy=1, E=100, b=0.01) 纤维截面（rect 4×1，Lobatto 5）；
/// 节点 2 质量 ux=0.002、Fx=0.1（屈服）。
fn build_steel(ray: [f64; 4]) -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[0.002, 0.0, 0.0]).unwrap();
    let steel = Steel01::new(1.0, 100.0, 0.01).unwrap();
    let fibers = rect_patch_fibers(-0.2, -0.1, 0.2, 0.1, 4, 1, Box::new(steel)).unwrap();
    let sec = FiberSection2D::new(fibers).unwrap();
    m.add_disp_beam2d_with(
        1,
        2,
        Box::new(sec),
        IntegrationRule::Lobatto { points: 5 },
        false,
    )
    .unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![0.1, 0.0, 0.0]).unwrap();
    m.set_rayleigh_full(ray[0], ray[1], ray[2], ray[3]).unwrap();
    m
}

#[test]
fn hht_cases_match_golden() {
    let g = golden();
    for (key, alpha, linear) in [
        ("hht_a05_const", 0.5, false),
        ("hht_a09_linear", 0.9, true),
        ("hht_a00_const", 0.0, false),
        ("hht_a10_linear", 1.0, true),
    ] {
        let mut m: Session = if linear {
            build_sdof(Box::new(Linear::new(1.0)))
        } else {
            build_sdof(Box::new(Constant::new(1.0)))
        };
        check(
            &mut m,
            2,
            2,
            TransientIntegrator::Hht(Hht::new(alpha).unwrap()),
            Algorithm::Linear,
            &g,
            key,
        );
    }
}

#[test]
fn trbdf2_cases_match_golden() {
    let g = golden();
    let mut m = build_sdof(Box::new(Linear::new(1.0)));
    check(
        &mut m,
        2,
        2,
        TransientIntegrator::Trbdf2(Trbdf2),
        Algorithm::Linear,
        &g,
        "trbdf2_linear",
    );
    let mut m = build_sdof(Box::new(Constant::new(1.0)));
    check(
        &mut m,
        2,
        2,
        TransientIntegrator::Trbdf2(Trbdf2),
        Algorithm::Linear,
        &g,
        "trbdf2_const",
    );
}

#[test]
fn rayleigh_four_terms_linear_beam_matches_golden() {
    let g = golden();
    let ray = [0.05, 0.02, 0.01, 0.03];
    let mut m = build_beam(ray);
    check(
        &mut m,
        2,
        3,
        TransientIntegrator::Newmark(Newmark::default()),
        Algorithm::Linear,
        &g,
        "ray4_beam",
    );
    let mut m = build_beam(ray);
    check(
        &mut m,
        2,
        3,
        TransientIntegrator::Hht(Hht::new(0.8).unwrap()),
        Algorithm::Linear,
        &g,
        "ray4_hht",
    );
}

#[test]
fn rayleigh_four_terms_nonlinear_steel_matches_golden() {
    let g = golden();
    let newton = Algorithm::NewtonRaphson {
        tol: 1e-12,
        max_iter: 50,
    };
    let nm = TransientIntegrator::Newmark(Newmark::default());
    for (key, ray) in [
        ("steel_bK", [0.0, 0.05, 0.0, 0.0]),
        ("steel_bKi", [0.0, 0.0, 0.05, 0.0]),
        ("steel_bKc", [0.0, 0.0, 0.0, 0.05]),
        ("steel_aM_bKi", [0.05, 0.0, 0.05, 0.0]),
        ("steel_aM_bKc", [0.05, 0.0, 0.0, 0.05]),
    ] {
        let mut m = build_steel(ray);
        check(&mut m, 2, 3, nm, newton, &g, key);
    }
}

#[test]
fn failed_trbdf2_step_does_not_advance_state() {
    // 对照：连续 4 步 TRBDF2（TR, BDF2, TR, BDF2）
    let mut a = build_sdof(Box::new(Linear::new(1.0)));
    let tr = TransientIntegrator::Trbdf2(Trbdf2);
    let dt = 0.05;
    a.run_transient_integrator(SolverKind::BandGeneral, 4, dt, tr, Algorithm::Linear)
        .unwrap();

    // 实验：第 1 步成功后，第 2 步用 max_iter=1 的 NewtonRaphson 强制失败（线性一步后 ‖Δu‖ 仍大，
    // 未到 tol 即超限 → Convergence），随后继续 3 步
    let mut b = build_sdof(Box::new(Linear::new(1.0)));
    b.run_transient_integrator(SolverKind::BandGeneral, 1, dt, tr, Algorithm::Linear)
        .unwrap();
    let t1 = b.time;
    let u1 = b.node_disp(2).unwrap();
    let e = b
        .run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            tr,
            Algorithm::NewtonRaphson {
                tol: 1e-12,
                max_iter: 1,
            },
        )
        .unwrap_err();
    assert_eq!(e.code(), "convergence");
    assert_eq!(b.time, t1, "failed step must not advance time");
    assert_eq!(b.node_disp(2).unwrap(), u1, "failed step must roll back");
    // 失败不翻转奇偶：第 2 步仍是 BDF2，重跑后与对照 4 步一致
    assert_eq!(b.trbdf2.parity, 1);
    b.run_transient_integrator(SolverKind::BandGeneral, 3, dt, tr, Algorithm::Linear)
        .unwrap();
    assert_eq!(b.time, a.time);
    assert_eq!(b.node_disp(2).unwrap(), a.node_disp(2).unwrap());
    assert_eq!(b.node_vel(2).unwrap(), a.node_vel(2).unwrap());
    assert_eq!(b.node_accel(2).unwrap(), a.node_accel(2).unwrap());
}

#[test]
fn non_trbdf2_step_breaks_trbdf2_chain() {
    let tr = TransientIntegrator::Trbdf2(Trbdf2);
    let nm = TransientIntegrator::Newmark(Newmark::default());
    let dt = 0.05;
    let mut m = build_sdof(Box::new(Constant::new(1.0)));
    m.run_transient_integrator(SolverKind::BandGeneral, 1, dt, tr, Algorithm::Linear)
        .unwrap();
    assert!(m.trbdf2.valid && m.trbdf2.parity == 1);
    // 插入一步 Newmark → TRBDF2 链作废
    m.run_transient_integrator(SolverKind::BandGeneral, 1, dt, nm, Algorithm::Linear)
        .unwrap();
    assert!(!m.trbdf2.valid);
    // 再跑 TRBDF2：第 1 步必为梯形（parity 回到 0 → 成功后 1）
    m.run_transient_integrator(SolverKind::BandGeneral, 1, dt, tr, Algorithm::Linear)
        .unwrap();
    assert!(m.trbdf2.valid && m.trbdf2.parity == 1);

    // 等价对照：同一路径上 TRBDF2 第 1 步（梯形）与 Newmark 默认（也是 0.5/0.25 单步）结果相同
    let mut r1 = build_sdof(Box::new(Constant::new(1.0)));
    r1.run_transient_integrator(SolverKind::BandGeneral, 1, dt, tr, Algorithm::Linear)
        .unwrap();
    let mut r2 = build_sdof(Box::new(Constant::new(1.0)));
    r2.run_transient_integrator(SolverKind::BandGeneral, 1, dt, nm, Algorithm::Linear)
        .unwrap();
    assert_eq!(r1.node_disp(2).unwrap(), r2.node_disp(2).unwrap());
    assert_eq!(r1.node_vel(2).unwrap(), r2.node_vel(2).unwrap());
    assert_eq!(r1.node_accel(2).unwrap(), r2.node_accel(2).unwrap());
}

#[test]
fn alpha_m_only_rayleigh_reaction_is_balanced() {
    // 回归（M3-05 审查 major）：仅 alphaM 时最终反力的 C·v 项不得漏；自由 dof 物理残差应 ≈ 0。
    let mut m = build_sdof(Box::new(Constant::new(1.0)));
    m.set_rayleigh(0.2, 0.0).unwrap();
    m.run_transient(
        SolverKind::BandGeneral,
        5,
        0.05,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    let v = m.node_vel(2).unwrap()[0];
    assert!(v.abs() > 1e-3, "sanity: non-trivial velocity {v}");
    let r = m.reactions();
    assert!(
        r[2].abs() < 1e-12,
        "free dof reaction (node 2 ux) = {}",
        r[2]
    );
}

#[test]
fn hht_alpha_one_matches_newmark_with_damping() {
    // alpha = 1 直接走 Newmark 路径：含 alphaM/betaK/betaKinit 阻尼时与 Newmark() 逐位一致（含反力）。
    let ray = [0.05, 0.001, 0.0005, 0.0];
    let hht1 = TransientIntegrator::Hht(Hht::new(1.0).unwrap());
    let nm = TransientIntegrator::Newmark(Newmark::default());
    let mut a = build_sdof(Box::new(Linear::new(1.0)));
    a.set_rayleigh_full(ray[0], ray[1], ray[2], ray[3]).unwrap();
    a.run_transient_integrator(SolverKind::BandGeneral, 4, 0.05, hht1, Algorithm::Linear)
        .unwrap();
    let mut b = build_sdof(Box::new(Linear::new(1.0)));
    b.set_rayleigh_full(ray[0], ray[1], ray[2], ray[3]).unwrap();
    b.run_transient_integrator(SolverKind::BandGeneral, 4, 0.05, nm, Algorithm::Linear)
        .unwrap();
    assert_eq!(a.time, b.time);
    assert_eq!(a.node_disp(2).unwrap(), b.node_disp(2).unwrap());
    assert_eq!(a.node_vel(2).unwrap(), b.node_vel(2).unwrap());
    assert_eq!(a.node_accel(2).unwrap(), b.node_accel(2).unwrap());
    assert_eq!(a.reactions(), b.reactions());
}
