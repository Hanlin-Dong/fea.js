// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-05 · 时程积分器补全：`GeneralizedAlpha`（Chung–Hulbert 1993）与 `ExplicitDifference`
//! （中心差分显式）测试。
//!
//! 解析对照（SDOF 自由/受迫振动、Rayleigh 阻尼、离散色散）；谱半径/数值阻尼；多 DOF 与梁
//! Rayleigh 4 项权重；条件稳定与超临界 dt；对角/集中质量与参数/`run(0)` 校验；M6.5 快照续算。

#![allow(clippy::needless_range_loop)]

use feajs_api::{
    Algorithm, Constant, ExplicitDifference, GeneralizedAlpha, GeneralizedAlphaOptions, Newmark,
    Session, TransientIntegrator,
};
use feajs_core::FeaError;
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;

const W: f64 = 10.0; // sqrt(k/m) = sqrt(100/1)

fn ga_rho(rho_inf: f64) -> GeneralizedAlpha {
    GeneralizedAlpha::new(GeneralizedAlphaOptions {
        rho_inf: Some(rho_inf),
        ..Default::default()
    })
    .unwrap()
}

fn ga_alpha(am: f64, af: f64) -> GeneralizedAlpha {
    GeneralizedAlpha::new(GeneralizedAlphaOptions {
        alpha_m: Some(am),
        alpha_f: Some(af),
        ..Default::default()
    })
    .unwrap()
}

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 30,
    }
}

fn modified_newton() -> Algorithm {
    Algorithm::ModifiedNewton {
        tol: 1e-10,
        max_iter: 30,
    }
}

fn expect_err(r: Result<feajs_api::RunStats, FeaError>, code: &str) -> String {
    match r {
        Ok(_) => panic!("expected error {code}, got Ok"),
        Err(e) => {
            assert_eq!(e.code(), code, "unexpected error: {e}");
            e.to_string()
        }
    }
}

fn max_abs_diff(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len());
    a.iter()
        .zip(b.iter())
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

/// SDOF：节点 1 (0,0) 全固；节点 2 (1,0) 固定 uy、ux 自由、m=1；Truss A=1 E=100 → k=100。
fn build_sdof(mass: f64) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[mass, 0.0]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    m
}

fn set_initial_state(m: &mut Session, tag: i32, u: f64, v: f64, a: f64) {
    let n = m.domain.node_mut(tag).unwrap();
    n.disp[0] = u;
    n.disp_commit[0] = u;
    n.vel[0] = v;
    n.vel_commit[0] = v;
    n.accel[0] = a;
    n.accel_commit[0] = a;
}

/// 3-DOF 链：节点 1(0) 全固，节点 2/3/4 (1/2/3, 0) 仅 ux 自由、m=1；3 根 Truss A=1 E=100。
fn build_chain3() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    for tag in 1..=4i32 {
        m.add_node(tag, &[(tag - 1) as f64, 0.0]).unwrap();
    }
    m.fix_node(1, &[0, 1]).unwrap();
    for tag in 2..=4i32 {
        m.fix_node(tag, &[1]).unwrap();
        m.set_node_mass(tag, &[1.0, 0.0]).unwrap();
    }
    for tag in 1..=3i32 {
        m.add_truss(tag, tag + 1, 1.0, Box::new(Elastic::new(100.0).unwrap()))
            .unwrap();
    }
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 4, vec![1.0, 0.0]).unwrap();
    m
}

/// 1 单元悬臂梁（L=1, A=0.1, E=100, I=0.01；节点 2 质量 [0.5,0.5,0.01]；Fy=0.2）。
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

#[test]
fn generalized_alpha_parameters_and_validation() {
    // 默认 rhoInf = 1.0 → alphaM=alphaF=0.5, gamma=0.5, beta=0.25
    let d = GeneralizedAlpha::default();
    assert_eq!(d.rho_inf, 1.0);
    assert!((d.alpha_m - 0.5).abs() < 1e-15);
    assert!((d.alpha_f - 0.5).abs() < 1e-15);
    assert!((d.gamma - 0.5).abs() < 1e-15);
    assert!((d.beta - 0.25).abs() < 1e-15);
    let d2 = GeneralizedAlpha::new(GeneralizedAlphaOptions::default()).unwrap();
    assert_eq!(d, d2);

    // rhoInf = 0 → alphaM=-1, alphaF=0, gamma=1.5, beta=1
    let g0 = ga_rho(0.0);
    assert_eq!((g0.alpha_m, g0.alpha_f), (-1.0, 0.0));
    assert!((g0.gamma - 1.5).abs() < 1e-15 && (g0.beta - 1.0).abs() < 1e-15);

    // rhoInf = 0.5 → alphaM=0, alphaF=1/3, gamma=5/6, beta=4/9
    let g5 = ga_rho(0.5);
    assert!((g5.alpha_m - 0.0).abs() < 1e-15);
    assert!((g5.alpha_f - 1.0 / 3.0).abs() < 1e-15);
    assert!((g5.gamma - 5.0 / 6.0).abs() < 1e-15);
    assert!((g5.beta - 4.0 / 9.0).abs() < 1e-15);

    // rhoInf = 0.8 → alphaM=1/3, alphaF=4/9, gamma=11/18, beta=25/81
    let g8 = ga_rho(0.8);
    assert!((g8.alpha_m - 1.0 / 3.0).abs() < 1e-15);
    assert!((g8.alpha_f - 4.0 / 9.0).abs() < 1e-15);
    assert!((g8.gamma - 11.0 / 18.0).abs() < 1e-15);
    assert!((g8.beta - 25.0 / 81.0).abs() < 1e-15);

    // 显式 alphaM/alphaF：缺省 gamma/beta 由公式导出；alphaM=0, alphaF=1/3 与 rhoInf=0.5 等价
    let e = ga_alpha(0.0, 1.0 / 3.0);
    assert_eq!(e.alpha_m, g5.alpha_m);
    assert_eq!(e.alpha_f, g5.alpha_f);
    assert_eq!(e.gamma, g5.gamma);
    assert_eq!(e.beta, g5.beta);
    assert!((e.rho_inf - 0.5).abs() < 1e-15);
    // alphaM=-1, alphaF=0 → 等效 rhoInf=0
    let e0 = ga_alpha(-1.0, 0.0);
    assert!((e0.rho_inf - 0.0).abs() < 1e-15);
    // 显式 gamma/beta 允许（满足稳定条件）：gamma=0.6, beta=0.3025 (= (0.6+0.5)^2/4)
    let eg = GeneralizedAlpha::new(GeneralizedAlphaOptions {
        alpha_m: Some(0.0),
        alpha_f: Some(0.0),
        gamma: Some(0.6),
        beta: Some(0.3025),
        ..Default::default()
    })
    .unwrap();
    assert_eq!((eg.gamma, eg.beta), (0.6, 0.3025));

    let bad = |opts: GeneralizedAlphaOptions| GeneralizedAlpha::new(opts).unwrap_err();
    assert_eq!(
        bad(GeneralizedAlphaOptions {
            rho_inf: Some(-0.1),
            ..Default::default()
        })
        .code(),
        "badArgs"
    );
    assert_eq!(
        bad(GeneralizedAlphaOptions {
            rho_inf: Some(1.1),
            ..Default::default()
        })
        .code(),
        "badArgs"
    );
    assert_eq!(
        bad(GeneralizedAlphaOptions {
            rho_inf: Some(f64::NAN),
            ..Default::default()
        })
        .code(),
        "nonFinite"
    );
    assert_eq!(
        bad(GeneralizedAlphaOptions {
            rho_inf: Some(f64::INFINITY),
            ..Default::default()
        })
        .code(),
        "nonFinite"
    );
    // 冲突：rhoInf + alphaM/alphaF
    let c = bad(GeneralizedAlphaOptions {
        rho_inf: Some(0.8),
        alpha_m: Some(0.0),
        alpha_f: Some(0.3),
        ..Default::default()
    });
    assert!(c.to_string().contains("conflict"), "{c}");
    let c2 = bad(GeneralizedAlphaOptions {
        rho_inf: Some(0.8),
        alpha_m: Some(0.0),
        ..Default::default()
    });
    assert!(c2.to_string().contains("conflict"), "{c2}");
    // 成对要求
    assert_eq!(
        bad(GeneralizedAlphaOptions {
            alpha_m: Some(0.0),
            ..Default::default()
        })
        .code(),
        "badArgs"
    );
    assert_eq!(
        bad(GeneralizedAlphaOptions {
            alpha_f: Some(0.3),
            ..Default::default()
        })
        .code(),
        "badArgs"
    );
    // 范围与 alphaM <= alphaF
    assert_eq!(
        bad(GeneralizedAlphaOptions {
            alpha_m: Some(-1.1),
            alpha_f: Some(0.0),
            ..Default::default()
        })
        .code(),
        "badArgs"
    );
    assert_eq!(
        bad(GeneralizedAlphaOptions {
            alpha_m: Some(0.5),
            alpha_f: Some(0.6),
            ..Default::default()
        })
        .code(),
        "badArgs"
    );
    assert_eq!(
        bad(GeneralizedAlphaOptions {
            alpha_m: Some(0.0),
            alpha_f: Some(-0.1),
            ..Default::default()
        })
        .code(),
        "badArgs"
    );
    assert_eq!(
        bad(GeneralizedAlphaOptions {
            alpha_m: Some(0.3),
            alpha_f: Some(0.2),
            ..Default::default()
        })
        .code(),
        "badArgs"
    );
    // 显式 gamma / beta 约束（alphaM=0, alphaF=1/3 → gamma_min=5/6, beta_min=(γ+1/2)²/4）
    let gb = |g: Option<f64>, b: Option<f64>| {
        bad(GeneralizedAlphaOptions {
            alpha_m: Some(0.0),
            alpha_f: Some(1.0 / 3.0),
            gamma: g,
            beta: b,
            ..Default::default()
        })
    };
    assert_eq!(gb(Some(0.8), None).code(), "badArgs"); // gamma < 5/6
    assert_eq!(gb(None, Some(0.4)).code(), "badArgs"); // beta < 4/9
    assert_eq!(gb(Some(0.8), Some(f64::NAN)).code(), "nonFinite");
    assert_eq!(gb(Some(0.9), Some(0.48)).code(), "badArgs"); // beta < (0.9+0.5)^2/4 = 0.49
                                                             // gamma=0.9 → beta=0.49 恰为下界（含容差）→ Ok
    assert!(GeneralizedAlpha::new(GeneralizedAlphaOptions {
        alpha_m: Some(0.0),
        alpha_f: Some(1.0 / 3.0),
        gamma: Some(0.9),
        beta: Some(0.49),
        ..Default::default()
    })
    .is_ok());

    // validate() 直接复核 struct literal（运行前防手工构造非法参数）
    let invalid = GeneralizedAlpha {
        rho_inf: 0.8,
        alpha_m: 0.0,
        alpha_f: 0.5,
        gamma: 0.5,
        beta: 0.25,
    };
    assert_eq!(invalid.validate().unwrap_err().code(), "badArgs");
    let nan = GeneralizedAlpha {
        rho_inf: 0.8,
        alpha_m: f64::NAN,
        alpha_f: 0.2,
        gamma: 0.7,
        beta: 0.36,
    };
    assert_eq!(nan.validate().unwrap_err().code(), "nonFinite");
}

#[test]
fn generalized_alpha_sdof_free_vibration_analytic_and_newmark_equivalence() {
    let dt = 0.02; // T/31.4
    let steps = 63usize; // t = 1.26 ≈ 2T
    let rhos = [1.0, 0.8, 0.0];
    let mut errs = [0.0f64; 3];
    for (ri, &rho) in rhos.iter().enumerate() {
        let mut m = build_sdof(1.0);
        set_initial_state(&mut m, 2, 1.0, 0.0, 0.0);
        let ga = ga_rho(rho);
        let mut err = 0.0f64;
        for k in 1..=steps {
            let st = m
                .run_transient_integrator(
                    SolverKind::BandGeneral,
                    1,
                    dt,
                    TransientIntegrator::GeneralizedAlpha(ga),
                    newton(),
                )
                .unwrap_or_else(|e| panic!("rho={rho} step {k}: {e}"));
            assert_eq!(st.iterations.len(), 1);
            let t = k as f64 * dt;
            let u = m.node_disp(2).unwrap()[0];
            err = err.max((u - (W * t).cos()).abs());
            let a = m.node_accel(2).unwrap()[0];
            assert!(a.is_finite());
        }
        errs[ri] = err;
        eprintln!(
            "GA free rhoInf={rho}: max |u − cos(ωt)| over {steps} steps (dt={dt}) = {err:.6e}"
        );
    }
    for (ri, &e) in errs.iter().enumerate() {
        let lim = if rhos[ri] == 0.0 { 0.25 } else { 0.05 };
        assert!(
            e < lim,
            "GA free vibration error too large (rho={}): {e}",
            rhos[ri]
        );
    }

    // dt 减半误差约 4×（rhoInf=1）
    let mut prev = errs[0];
    for &dt2 in &[0.01f64, 0.005] {
        let mut m = build_sdof(1.0);
        set_initial_state(&mut m, 2, 1.0, 0.0, 0.0);
        let ga = ga_rho(1.0);
        let n = (1.26 / dt2).round() as usize;
        let mut e = 0.0f64;
        for k in 1..=n {
            m.run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt2,
                TransientIntegrator::GeneralizedAlpha(ga),
                newton(),
            )
            .unwrap();
            e = e.max((m.node_disp(2).unwrap()[0] - (W * k as f64 * dt2).cos()).abs());
        }
        eprintln!("GA free rho=1 dt={dt2}: max err = {e:.6e}");
        assert!(
            e < prev * 0.35,
            "dt halving did not reduce error ~4x: {e} vs {prev}"
        );
        prev = e;
    }

    // rhoInf = 1 与 Newmark(0.5, 0.25) 在一致的初始加速度 a0 = −ω²u0 = −100 下等价
    let mut a = build_sdof(1.0);
    set_initial_state(&mut a, 2, 1.0, 0.0, -100.0);
    let mut b = build_sdof(1.0);
    set_initial_state(&mut b, 2, 1.0, 0.0, -100.0);
    let ga1 = ga_rho(1.0);
    let mut max_d = 0.0f64;
    let mut max_acc = 0.0f64;
    for _ in 0..63 {
        a.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga1),
            Algorithm::Linear,
        )
        .unwrap();
        b.run_transient(
            SolverKind::BandGeneral,
            1,
            dt,
            Newmark::default(),
            Algorithm::Linear,
        )
        .unwrap();
        max_d = max_d
            .max(max_abs_diff(
                &a.node_disp(2).unwrap(),
                &b.node_disp(2).unwrap(),
            ))
            .max(max_abs_diff(
                &a.node_vel(2).unwrap(),
                &b.node_vel(2).unwrap(),
            ));
        max_acc = max_acc
            .max(max_abs_diff(
                &a.node_accel(2).unwrap(),
                &b.node_accel(2).unwrap(),
            ))
            .max(max_abs_diff(&a.reactions(), &b.reactions()));
    }
    eprintln!(
        "GA(rhoInf=1) vs Newmark(0.5,0.25), consistent a0: max |Δu,Δv| = {max_d:.6e}; max |Δa,ΔR| = {max_acc:.6e}"
    );
    assert!(
        max_d < 1e-11,
        "GA rhoInf=1 should match Newmark (u,v): {max_d}"
    );
    assert!(
        max_acc < 1e-8,
        "GA rhoInf=1 should match Newmark (a,R): {max_acc}"
    );

    // 不一致初加速度（a0=0）：rhoInf=1 仍按 t=0 平衡自动确定 a0，给出 O(dt²) 精度
    let mut c = build_sdof(1.0);
    set_initial_state(&mut c, 2, 1.0, 0.0, 0.0);
    for _ in 0..63 {
        c.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga1),
            newton(),
        )
        .unwrap();
    }
    let u_c = c.node_disp(2).unwrap()[0];
    let exact_c = (W * 1.26).cos();
    eprintln!(
        "GA rhoInf=1 with stored a0=0 (auto equilibrium at t=0): u={u_c:.9} vs cos={exact_c:.9}"
    );
}

#[test]
fn generalized_alpha_rho_inf_zero_dissipation_and_spectral_radius() {
    // ω=10, dt=0.2 → Ω=ωdt=2；rhoInf=0 (αm=−1, αf=0, γ=1.5, β=1) 理论谱半径 ρ=1/√2（3×3 放大矩阵
    // 复特征值 1/4 ± i√7/4，模 √(1/16+7/16)=1/√2；实特征值 1/3）。
    let dt = 0.2;
    let steps = 120usize;
    let mut u0_hist = Vec::new();
    let mut m = build_sdof(1.0);
    set_initial_state(&mut m, 2, 1.0, 0.0, 0.0);
    let ga0 = ga_rho(0.0);
    u0_hist.push(1.0);
    for k in 1..=steps {
        let st = m
            .run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt,
                TransientIntegrator::GeneralizedAlpha(ga0),
                newton(),
            )
            .unwrap_or_else(|e| panic!("step {k}: {e}"));
        assert_eq!(st.iterations.len(), 1);
        u0_hist.push(m.node_disp(2).unwrap()[0]);
    }
    // 窗口幅值（每 20 步最大值）估计衰减率
    let mut amps = Vec::new();
    for w in 0..6 {
        let seg = &u0_hist[w * 20..=(w + 1) * 20];
        amps.push(seg.iter().fold(0.0f64, |a, &v| a.max(v.abs())));
    }
    let mut ratio = 0.0f64;
    for w in 1..5 {
        ratio += (amps[w + 1] / amps[w]).powf(1.0 / 20.0);
    }
    ratio /= 4.0;
    let rho_theory = 1.0 / 2.0f64.sqrt();
    eprintln!(
        "GA rhoInf=0 Ω=2: window amps = {amps:.6?}, measured per-step decay = {ratio:.8}, theory ρ = {rho_theory:.8}"
    );
    assert!(
        (ratio - rho_theory).abs() < 0.01,
        "spectral decay {ratio} vs theory {rho_theory}"
    );
    assert!(amps[5] < 1e-3, "amplitude did not decay: {:e}", amps[5]);

    // 对照 rhoInf=1（无高频耗散）：振幅不衰减
    let mut m1 = build_sdof(1.0);
    set_initial_state(&mut m1, 2, 1.0, 0.0, 0.0);
    let ga1 = ga_rho(1.0);
    let mut max_u = 0.0f64;
    for _ in 0..steps {
        m1.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga1),
            newton(),
        )
        .unwrap();
        max_u = max_u.max(m1.node_disp(2).unwrap()[0].abs());
    }
    eprintln!("GA rhoInf=1 Ω=2: max |u| = {max_u:.6} (should stay ~1)");
    assert!(
        max_u > 0.99 && max_u < 1.001,
        "rhoInf=1 amplitude drifted: {max_u}"
    );
}

#[test]
fn generalized_alpha_step_load_analytic_and_startup_acceleration() {
    // 恒定阶跃荷载 P=1（P(0)=P(1)=1）：解析 u(t) = (1/k)(1 − cos ωt)，a(t) = (1/m)cos ωt
    let dt = 0.01;
    let steps = 100usize; // t=1.0
    for &rho in &[1.0, 0.8, 0.0] {
        let mut m = build_sdof(1.0);
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        let ga = ga_rho(rho);
        let mut max_err = 0.0f64;
        let mut max_a = 0.0f64;
        for k in 1..=steps {
            let st = m
                .run_transient_integrator(
                    SolverKind::BandGeneral,
                    1,
                    dt,
                    TransientIntegrator::GeneralizedAlpha(ga),
                    newton(),
                )
                .unwrap_or_else(|e| panic!("rho={rho} step {k}: {e}"));
            assert!(st.norms[0] < 1e-9, "step {k} norm {}", st.norms[0]);
            let t = k as f64 * dt;
            let u = m.node_disp(2).unwrap()[0];
            let u_ex = (1.0 - (W * t).cos()) / 100.0;
            max_err = max_err.max((u - u_ex).abs());
            max_a = max_a.max(m.node_accel(2).unwrap()[0].abs());
            assert!(m.reactions()[2].is_finite());
        }
        eprintln!(
            "GA step load rhoInf={rho}: max |u − (1−cos ωt)/k| = {max_err:.6e}, max|a| = {max_a:.6}"
        );
        assert!(max_err < 1e-3, "rho={rho}: error {max_err}");
        assert!(
            max_a < 1.3,
            "initial acceleration oscillation? max|a|={max_a}"
        );
    }
    // 首步平衡初始加速度：a_1 应接近 cos(ωdt)（不会出现 ±2 交替）
    let mut m = build_sdof(1.0);
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    let ga = ga_rho(0.0);
    for _ in 0..5 {
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap();
        let a = m.node_accel(2).unwrap()[0];
        eprintln!("  GA rhoInf=0 a={a:.6}");
    }
}

#[test]
fn generalized_alpha_rayleigh_analytic_and_four_terms() {
    // αM=0.2, βK=0.002 → c = 0.2·m + 0.002·k = 0.4；ζ = c/(2√km) = 0.02；ωd = ω√(1−ζ²)
    let alpha_m = 0.2;
    let beta_k = 0.002;
    let c = alpha_m + beta_k * 100.0;
    let zeta = c / (2.0 * W);
    let wd = W * (1.0 - zeta * zeta).sqrt();
    let dt = 0.002;
    let steps = 250usize; // t = 0.5
    for &rho in &[1.0, 0.5] {
        let mut m = build_sdof(1.0);
        set_initial_state(&mut m, 2, 1.0, 0.0, -100.0);
        m.set_rayleigh(alpha_m, beta_k).unwrap();
        let ga = ga_rho(rho);
        let mut err = 0.0f64;
        for k in 1..=steps {
            m.run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt,
                TransientIntegrator::GeneralizedAlpha(ga),
                newton(),
            )
            .unwrap();
            let t = k as f64 * dt;
            let u_ex = (-zeta * W * t).exp() * ((wd * t).cos() + (zeta * W / wd) * (wd * t).sin());
            err = err.max((m.node_disp(2).unwrap()[0] - u_ex).abs());
        }
        eprintln!("GA Rayleigh(αM=0.2, βK=0.002) rhoInf={rho}: max |u − u_analytic| = {err:.6e}");
        assert!(err < 5e-4, "rho={rho}: Rayleigh error {err}");
    }

    // Rayleigh 4 项（线性 SDOF；K_t=K_0=K_c=K → 等效 c = αM·m + (βK+βKinit+βKcomm)·k）：
    // rhoInf=1 与 Newmark(0.5, 0.25)（一致 a0）逐位级一致；且与解析衰减对照。
    let ray = [0.2, 0.01, 0.02, 0.005];
    let c4 = ray[0] + (ray[1] + ray[2] + ray[3]) * 100.0;
    let zeta4 = c4 / (2.0 * W);
    let wd4 = W * (1.0 - zeta4 * zeta4).sqrt();
    let dt4 = 0.001;
    let steps4 = 200usize; // t = 0.2
    let mut a = build_sdof(1.0);
    set_initial_state(&mut a, 2, 1.0, 0.0, -100.0);
    a.set_rayleigh_full(ray[0], ray[1], ray[2], ray[3]).unwrap();
    let mut b = build_sdof(1.0);
    set_initial_state(&mut b, 2, 1.0, 0.0, -100.0);
    b.set_rayleigh_full(ray[0], ray[1], ray[2], ray[3]).unwrap();
    let ga1 = ga_rho(1.0);
    let mut max_diff = 0.0f64;
    let mut max_acc = 0.0f64;
    let mut err_an = 0.0f64;
    for k in 1..=steps4 {
        a.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt4,
            TransientIntegrator::GeneralizedAlpha(ga1),
            Algorithm::Linear,
        )
        .unwrap();
        b.run_transient(
            SolverKind::BandGeneral,
            1,
            dt4,
            Newmark::default(),
            Algorithm::Linear,
        )
        .unwrap();
        let du_d = max_abs_diff(&a.node_disp(2).unwrap(), &b.node_disp(2).unwrap());
        let dv_d = max_abs_diff(&a.node_vel(2).unwrap(), &b.node_vel(2).unwrap());
        let da_d = max_abs_diff(&a.node_accel(2).unwrap(), &b.node_accel(2).unwrap());
        let dr_d = max_abs_diff(&a.reactions(), &b.reactions());
        max_diff = max_diff.max(du_d).max(dv_d);
        max_acc = max_acc.max(da_d).max(dr_d);
        let t = k as f64 * dt4;
        let u_ex = (-zeta4 * W * t).exp() * ((wd4 * t).cos() + (zeta4 * W / wd4) * (wd4 * t).sin());
        err_an = err_an.max((a.node_disp(2).unwrap()[0] - u_ex).abs());
    }
    eprintln!(
        "GA rhoInf=1 vs Newmark with Rayleigh 4 terms: max |Δu,Δv| = {max_diff:.6e}; max |Δa,ΔR| = {max_acc:.6e}; vs analytic = {err_an:.6e}"
    );
    assert!(
        max_diff < 1e-11,
        "4-term Rayleigh weight mismatch (u,v): {max_diff}"
    );
    // 加速度/反力经运动学 1/(βdt²) 放大舍入（dt=0.001 → a0 = 4e6）：相对量级 1e-11
    assert!(
        max_acc < 1e-8,
        "4-term Rayleigh weight mismatch (a,R): {max_acc}"
    );
    assert!(err_an < 5e-4, "4-term analytical error {err_an}");
}

#[test]
fn generalized_alpha_multidof_chain_and_beam_four_term_equivalence() {
    // 3-DOF 链恒载 P=1：t=0 平衡 a0 = [0, 0, 1]（节点 4 ux）；GA(rho=1) 与 Newmark 一致（一致 a0）
    let dt = 0.01;
    let mut a = build_chain3();
    let n4 = a.domain.node_mut(4).unwrap();
    (n4.accel[0], n4.accel_commit[0]) = (1.0, 1.0);
    let mut b = build_chain3();
    let n4 = b.domain.node_mut(4).unwrap();
    (n4.accel[0], n4.accel_commit[0]) = (1.0, 1.0);
    let ga1 = ga_rho(1.0);
    let mut max_d = 0.0f64;
    for _ in 0..100 {
        a.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga1),
            Algorithm::Linear,
        )
        .unwrap();
        b.run_transient(
            SolverKind::BandGeneral,
            1,
            dt,
            Newmark::default(),
            Algorithm::Linear,
        )
        .unwrap();
        for tag in 2..=4i32 {
            max_d = max_d
                .max(max_abs_diff(
                    &a.node_disp(tag).unwrap(),
                    &b.node_disp(tag).unwrap(),
                ))
                .max(max_abs_diff(
                    &a.node_vel(tag).unwrap(),
                    &b.node_vel(tag).unwrap(),
                ))
                .max(max_abs_diff(
                    &a.node_accel(tag).unwrap(),
                    &b.node_accel(tag).unwrap(),
                ));
        }
    }
    eprintln!("GA rhoInf=1 vs Newmark 3-DOF chain (100 steps): max diff = {max_d:.6e}");
    assert!(max_d < 1e-11, "3-DOF GA/Newmark mismatch {max_d}");

    // GA(rho=0.8) 小 dt 与 Newmark 误差 O(dt²)：dt 减半误差约 4×
    let mut prev_err = 0.0f64;
    for &dt2 in &[0.01f64, 0.005] {
        let mut g = build_chain3();
        let mut nw = build_chain3();
        let ga8 = ga_rho(0.8);
        let mut err = 0.0f64;
        for _ in 0..40 {
            g.run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt2,
                TransientIntegrator::GeneralizedAlpha(ga8),
                newton(),
            )
            .unwrap();
            nw.run_transient(
                SolverKind::BandGeneral,
                1,
                dt2,
                Newmark::default(),
                newton(),
            )
            .unwrap();
            for tag in 2..=4i32 {
                err = err.max((g.node_disp(tag).unwrap()[0] - nw.node_disp(tag).unwrap()[0]).abs());
            }
        }
        eprintln!("GA rhoInf=0.8 vs Newmark 3-DOF chain dt={dt2}: max |Δu| = {err:.6e}");
        if prev_err > 0.0 {
            let ratio = prev_err / err;
            eprintln!("  error ratio on dt halving = {ratio:.3}");
            assert!(ratio > 1.8, "error should decrease with dt: ratio {ratio}");
        }
        prev_err = err;
    }

    // 1 单元悬臂梁 + Rayleigh 4 项：t=0 平衡 a0 = M⁻¹[0,0.2,0] = [0, 0.4, 0]
    let ray = [0.05, 0.02, 0.01, 0.03];
    let mut ga_b = build_beam(ray);
    let n2 = ga_b.domain.node_mut(2).unwrap();
    (n2.accel[1], n2.accel_commit[1]) = (0.4, 0.4);
    let mut nm_b = build_beam(ray);
    let n2 = nm_b.domain.node_mut(2).unwrap();
    (n2.accel[1], n2.accel_commit[1]) = (0.4, 0.4);
    let mut max_beam = 0.0f64;
    for _ in 0..5 {
        ga_b.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.05,
            TransientIntegrator::GeneralizedAlpha(ga1),
            Algorithm::Linear,
        )
        .unwrap();
        nm_b.run_transient(
            SolverKind::BandGeneral,
            1,
            0.05,
            Newmark::default(),
            Algorithm::Linear,
        )
        .unwrap();
        max_beam = max_beam
            .max(max_abs_diff(
                &ga_b.node_disp(2).unwrap(),
                &nm_b.node_disp(2).unwrap(),
            ))
            .max(max_abs_diff(
                &ga_b.node_vel(2).unwrap(),
                &nm_b.node_vel(2).unwrap(),
            ))
            .max(max_abs_diff(
                &ga_b.node_accel(2).unwrap(),
                &nm_b.node_accel(2).unwrap(),
            ))
            .max(max_abs_diff(&ga_b.reactions(), &nm_b.reactions()));
    }
    eprintln!("GA rhoInf=1 vs Newmark beam + Rayleigh 4 terms: max diff = {max_beam:.6e}");
    assert!(
        max_beam < 1e-11,
        "beam 4-term GA/Newmark mismatch {max_beam}"
    );
}

#[test]
fn generalized_alpha_rollback_resume_and_modified_newton() {
    let dt = 0.05;
    // 连续 5 步（Newton）
    let mut cont = build_sdof(1.0);
    let p = cont.plain_pattern_with(Box::new(Constant::new(1.0)));
    cont.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    cont.set_rayleigh(0.1, 0.0).unwrap();
    let ga = ga_rho(0.8);
    for _ in 0..5 {
        cont.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap();
    }
    let want_u = cont.node_disp(2).unwrap();
    let want_v = cont.node_vel(2).unwrap();
    let want_a = cont.node_accel(2).unwrap();
    let want_r = cont.reactions();

    // 第 3 步用 Newton max_iter=1（tol=1e-12）强制不收敛 → 回滚
    let mut m = build_sdof(1.0);
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m.set_rayleigh(0.1, 0.0).unwrap();
    for _ in 0..2 {
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap();
    }
    let json_before = m.to_json_string().unwrap();
    let t_before = m.time;
    let u_before = m.node_disp(2).unwrap();
    let e = expect_err(
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            Algorithm::NewtonRaphson {
                tol: 1e-12,
                max_iter: 1,
            },
        ),
        "convergence",
    );
    assert!(
        e.contains("NormDispIncr") || e.contains("convergence"),
        "{e}"
    );
    assert_eq!(m.time, t_before, "failed GA step advanced time");
    assert_eq!(
        m.node_disp(2).unwrap(),
        u_before,
        "failed GA step did not roll back"
    );
    assert_eq!(
        m.to_json_string().unwrap(),
        json_before,
        "failed GA step mutated snapshot"
    );
    // 续跑 3 步与连续 5 步一致
    for _ in 0..3 {
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap();
    }
    assert_eq!(m.time, cont.time);
    let d = max_abs_diff(&m.node_disp(2).unwrap(), &want_u)
        .max(max_abs_diff(&m.node_vel(2).unwrap(), &want_v))
        .max(max_abs_diff(&m.node_accel(2).unwrap(), &want_a))
        .max(max_abs_diff(&m.reactions(), &want_r));
    eprintln!("GA rollback + resume vs continuous 5 steps: max diff = {d:.6e}");
    assert!(d < 1e-12, "GA resume diff {d}");

    // ModifiedNewton 与 Newton 收敛到同一解（误差 ≤ 1e-9）
    let mut mm = build_sdof(1.0);
    let p = mm.plain_pattern_with(Box::new(Constant::new(1.0)));
    mm.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    mm.set_rayleigh(0.1, 0.0).unwrap();
    for _ in 0..5 {
        mm.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            modified_newton(),
        )
        .unwrap();
    }
    let dm = max_abs_diff(&mm.node_disp(2).unwrap(), &want_u);
    eprintln!("GA ModifiedNewton vs Newton: max |Δu| = {dm:.6e}");
    assert!(dm < 1e-9, "GA ModifiedNewton mismatch {dm}");
}

#[test]
fn generalized_alpha_snapshot_interrupt_resume() {
    let ray = [0.1, 0.02, 0.01, 0.005];
    let ga = ga_rho(0.8);
    let dt = 0.1;
    let build = || {
        let mut m = build_sdof(1.0);
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        m.set_rayleigh_full(ray[0], ray[1], ray[2], ray[3]).unwrap();
        m
    };
    let step = |m: &mut Session| {
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap();
    };
    let snap = |m: &Session| {
        (
            m.time,
            m.node_disp(2).unwrap(),
            m.node_vel(2).unwrap(),
            m.node_accel(2).unwrap(),
            m.reactions(),
        )
    };
    let mut cont = build();
    for _ in 0..3 {
        step(&mut cont);
    }
    let mut want = Vec::new();
    for _ in 0..3 {
        step(&mut cont);
        want.push(snap(&cont));
    }

    let mut m = build();
    for _ in 0..3 {
        step(&mut m);
    }
    let json = m.to_json_string().unwrap();
    let bin = m.to_binary().unwrap();
    let mut rj = Session::from_json_str(&json).unwrap();
    let mut rb = Session::from_binary(&bin).unwrap();
    assert_eq!(rj.to_json_string().unwrap(), json, "GA JSON roundtrip");
    assert_eq!(rb.to_binary().unwrap(), bin, "GA binary roundtrip");
    assert_eq!(rb.to_json_string().unwrap(), json, "GA binary/JSON");
    let mut dmax = 0.0f64;
    for (k, w) in want.iter().enumerate() {
        for r in [&mut rj, &mut rb] {
            step(r);
            let s = snap(r);
            let d = (s.0 - w.0)
                .abs()
                .max(max_abs_diff(&s.1, &w.1))
                .max(max_abs_diff(&s.2, &w.2))
                .max(max_abs_diff(&s.3, &w.3))
                .max(max_abs_diff(&s.4, &w.4));
            assert!(d <= 1e-12, "GA snapshot step {} diff {d:e}", k + 4);
            dmax = dmax.max(d);
        }
    }
    eprintln!("GA snapshot interrupt/resume max diff = {dmax:.6e}");
    assert!(dmax <= 1e-12);
}

#[test]
fn generalized_alpha_run_zero_and_validation_errors() {
    let mut m = build_sdof(1.0);
    let ga = ga_rho(0.8);
    // run(0) 正常
    let st = m
        .run_transient_integrator(
            SolverKind::BandGeneral,
            0,
            0.05,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap();
    assert_eq!(st.steps, 0);
    assert_eq!(m.time, 0.0);
    // run(0) 校验非法参数（struct literal 手工构造）
    let bad = GeneralizedAlpha {
        rho_inf: 0.8,
        alpha_m: 0.0,
        alpha_f: 0.5,
        gamma: 0.5,
        beta: 0.25,
    };
    let e = expect_err(
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            0,
            0.05,
            TransientIntegrator::GeneralizedAlpha(bad),
            newton(),
        ),
        "badArgs",
    );
    assert!(e.contains("gamma"), "{e}");
    let e = expect_err(
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.0,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        ),
        "badArgs",
    );
    assert!(e.contains("dt"), "{e}");
    let e = expect_err(
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            f64::NAN,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        ),
        "nonFinite",
    );
    assert!(e.contains("dt"), "{e}");
    // Newton 不合法 tol：run(0) 保持既有瞬态语义（仅校验积分器/dt，不迭代）；
    // run(1) 进入 validate_common → badArgs 且回滚
    m.run_transient_integrator(
        SolverKind::BandGeneral,
        0,
        0.05,
        TransientIntegrator::GeneralizedAlpha(ga),
        Algorithm::NewtonRaphson {
            tol: 0.0,
            max_iter: 30,
        },
    )
    .unwrap();
    let _ = expect_err(
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.05,
            TransientIntegrator::GeneralizedAlpha(ga),
            Algorithm::NewtonRaphson {
                tol: 0.0,
                max_iter: 30,
            },
        ),
        "badArgs",
    );
    assert_eq!(m.time, 0.0);
    // M7-04 算法 + transient → unimplemented（既有约束）
    let e = expect_err(
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.05,
            TransientIntegrator::GeneralizedAlpha(ga),
            Algorithm::Broyden {
                tol: 1e-10,
                max_iter: 30,
            },
        ),
        "unimplemented",
    );
    assert!(e.contains("transient"), "{e}");
}

/// SDOF 模型（可指定单元质量模式）：node2 ux 自由，质量 `node_mass`；Truss A=1 E=100。
fn build_sdof_mass(node_mass: f64, elem_rho: f64, consistent: bool) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    if node_mass != 0.0 {
        m.set_node_mass(2, &[node_mass, 0.0]).unwrap();
    }
    if elem_rho > 0.0 {
        m.add_truss_with_mass(
            1,
            2,
            1.0,
            Box::new(Elastic::new(100.0).unwrap()),
            elem_rho,
            consistent,
        )
        .unwrap();
    } else {
        m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
            .unwrap();
    }
    m
}

#[test]
fn explicit_difference_mass_and_damping_validation() {
    // 合法：节点集中质量 + 单元集中质量（对角累加）→ run(0)/run(1) OK
    let mut m = build_sdof_mass(1.0, 0.1, false);
    let st = m
        .run_transient_integrator(
            SolverKind::BandGeneral,
            0,
            0.05,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
    assert_eq!(st.steps, 0);
    assert_eq!(m.time, 0.0);
    // 首步：u0=1,v0=0 → a0 = −k u0 / m_tot（m_tot = 1 + rho·A·L/2 = 1.05）
    let n = m.domain.node_mut(2).unwrap();
    n.disp[0] = 1.0;
    n.disp_commit[0] = 1.0;
    let dt = 0.01;
    m.run_transient_integrator(
        SolverKind::BandGeneral,
        1,
        dt,
        TransientIntegrator::ExplicitDifference(ExplicitDifference),
        newton(),
    )
    .unwrap();
    let u1 = m.node_disp(2).unwrap()[0];
    let u1_expect = 1.0 - 0.5 * dt * dt * 100.0 / 1.05;
    eprintln!("Explicit lumped mass (node 1 + truss 0.05): u1={u1:.12} vs {u1_expect:.12}");
    assert!((u1 - u1_expect).abs() < 1e-12, "u1 {u1} vs {u1_expect}");

    // 一致质量（非对角项）→ run(0) 与 run(1) 均 badArgs，消息含 diagonal/lumped
    let mut mc = build_sdof_mass(1.0, 0.1, true);
    let e = expect_err(
        mc.run_transient_integrator(
            SolverKind::BandGeneral,
            0,
            0.05,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        ),
        "badArgs",
    );
    assert!(e.contains("diagonal") && e.contains("lumped"), "{e}");
    let e = expect_err(
        mc.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.05,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        ),
        "badArgs",
    );
    assert!(e.contains("off-diagonal") || e.contains("diagonal"), "{e}");
    assert_eq!(mc.time, 0.0, "rejected explicit step advanced time");

    // 自由 dof 零质量 → badArgs
    let mut mz = build_sdof_mass(0.0, 0.0, false);
    let e = expect_err(
        mz.run_transient_integrator(
            SolverKind::BandGeneral,
            0,
            0.05,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        ),
        "badArgs",
    );
    assert!(e.contains("mass"), "{e}");
    let e = expect_err(
        mz.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.05,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        ),
        "badArgs",
    );
    assert!(e.contains("mass"), "{e}");

    // 负质量（直接篡改 domain）→ badArgs
    let mut mn = build_sdof(1.0);
    mn.domain.node_mut(2).unwrap().mass[0] = -1.0;
    let e = expect_err(
        mn.run_transient_integrator(
            SolverKind::BandGeneral,
            0,
            0.05,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        ),
        "badArgs",
    );
    assert!(e.contains("mass"), "{e}");

    // 阻尼：betaK / betaKinit / betaKcomm 任一非 0 → badArgs（run(0) 与 run(1) 同）
    for (label, ray) in [
        ("betaK", [0.1, 0.01, 0.0, 0.0]),
        ("betaKinit", [0.1, 0.0, 0.01, 0.0]),
        ("betaKcomm", [0.1, 0.0, 0.0, 0.01]),
    ] {
        let mut md = build_sdof_mass(1.0, 0.0, false);
        md.set_rayleigh_full(ray[0], ray[1], ray[2], ray[3])
            .unwrap();
        let e = expect_err(
            md.run_transient_integrator(
                SolverKind::BandGeneral,
                0,
                0.05,
                TransientIntegrator::ExplicitDifference(ExplicitDifference),
                newton(),
            ),
            "badArgs",
        );
        assert!(e.contains("mass-proportional damping only"), "{label}: {e}");
        let e = expect_err(
            md.run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                0.05,
                TransientIntegrator::ExplicitDifference(ExplicitDifference),
                newton(),
            ),
            "badArgs",
        );
        assert!(e.contains("mass-proportional damping only"), "{label}: {e}");
        assert_eq!(md.time, 0.0);
    }
    // 仅 alphaM 阻尼合法
    let mut ma = build_sdof_mass(1.0, 0.0, false);
    ma.set_rayleigh(0.3, 0.0).unwrap();
    ma.run_transient_integrator(
        SolverKind::BandGeneral,
        1,
        0.05,
        TransientIntegrator::ExplicitDifference(ExplicitDifference),
        newton(),
    )
    .unwrap();
    // 阻尼非有限（篡改 rayleigh）→ nonFinite
    let mut mnan = build_sdof_mass(1.0, 0.0, false);
    mnan.rayleigh.alpha_m = f64::NAN;
    let _ = expect_err(
        mnan.run_transient_integrator(
            SolverKind::BandGeneral,
            0,
            0.05,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        ),
        "nonFinite",
    );
}

#[test]
fn explicit_difference_free_vibration_dispersion_and_convergence() {
    // 无阻尼中心差分解析离散解：θ = 2 asin(ωdt/2)，u_n = cos(nθ)，
    // v_n = −(sinθ/dt) sin(nθ)，a_n = −ω² u_n（线性离散精确，舍入级）
    let dt = 0.05;
    let theta = 2.0 * (W * dt / 2.0).asin();
    let mut m = build_sdof(1.0);
    set_initial_state(&mut m, 2, 1.0, 0.0, 0.0);
    let mut max_u = 0.0f64;
    let mut max_v = 0.0f64;
    let mut max_a = 0.0f64;
    for n in 1..=200usize {
        let st = m
            .run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt,
                TransientIntegrator::ExplicitDifference(ExplicitDifference),
                newton(),
            )
            .unwrap();
        assert_eq!(st.iterations, vec![1]);
        assert_eq!(st.norms, vec![0.0]);
        let u = m.node_disp(2).unwrap()[0];
        let v = m.node_vel(2).unwrap()[0];
        let a = m.node_accel(2).unwrap()[0];
        let u_ex = (n as f64 * theta).cos();
        let v_ex = -(theta.sin() / dt) * (n as f64 * theta).sin();
        let a_ex = -W * W * u_ex;
        max_u = max_u.max((u - u_ex).abs());
        max_v = max_v.max((v - v_ex).abs());
        max_a = max_a.max((a - a_ex).abs());
        // 自由 dof 反力 ≈ 0
        let r = m.reactions();
        assert!(r[2].abs() < 1e-9, "step {n}: free reaction {}", r[2]);
    }
    eprintln!(
        "Explicit free vibration (dt=0.05, 200 steps): max |Δu|={max_u:.3e}, |Δv|={max_v:.3e}, |Δa|={max_a:.3e} vs discrete analytic"
    );
    assert!(max_u < 1e-11 && max_v < 1e-10 && max_a < 1e-8);

    // 与连续解析解 cos(ωt) 的误差 O(dt²)：t=1.0 固定，dt 减半误差 ~4×
    let mut prev = 0.0f64;
    for &dt2 in &[0.02f64, 0.01, 0.005] {
        let mut m = build_sdof(1.0);
        set_initial_state(&mut m, 2, 1.0, 0.0, 0.0);
        let n = (1.0 / dt2).round() as usize;
        for _ in 0..n {
            m.run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt2,
                TransientIntegrator::ExplicitDifference(ExplicitDifference),
                newton(),
            )
            .unwrap();
        }
        let err = (m.node_disp(2).unwrap()[0] - (W * 1.0).cos()).abs();
        eprintln!("Explicit free vibration dt={dt2}: |u(1) − cos(10)| = {err:.6e}");
        if prev > 0.0 {
            let ratio = prev / err;
            eprintln!("  error ratio on dt halving = {ratio:.3}");
            assert!(ratio > 3.5, "expected ~4x, got {ratio}");
        }
        prev = err;
        assert!(err > 0.0);
    }
}

#[test]
fn explicit_difference_load_timing_and_forced_analytic() {
    // 阶跃恒载 P=1：u(t) = (1/k)(1 − cos ωt)；t=1.0
    let dt = 0.005;
    for &dt2 in &[0.005f64, 0.0025] {
        let mut m = build_sdof(1.0);
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        let n = (1.0 / dt2).round() as usize;
        let mut max_err = 0.0f64;
        for k in 1..=n {
            let st = m
                .run_transient_integrator(
                    SolverKind::BandGeneral,
                    1,
                    dt2,
                    TransientIntegrator::ExplicitDifference(ExplicitDifference),
                    newton(),
                )
                .unwrap();
            assert_eq!(st.iterations, vec![1]);
            assert_eq!(st.norms, vec![0.0]);
            let t = k as f64 * dt2;
            let u_ex = (1.0 - (W * t).cos()) / 100.0;
            max_err = max_err.max((m.node_disp(2).unwrap()[0] - u_ex).abs());
        }
        eprintln!("Explicit step load dt={dt2}: max |u − (1−cos ωt)/k| = {max_err:.6e}");
        assert!(max_err < 2e-4, "dt={dt2}: error {max_err}");
    }

    // 外载时刻语义：P(t) = t（LinearSeries）→ 首步用 P_0 = P(0) = 0 → u_1 = 0 精确
    let mut m = build_sdof(1.0);
    let p = m.plain_pattern_with(Box::new(feajs_core::Linear::new(1.0)));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m.run_transient_integrator(
        SolverKind::BandGeneral,
        1,
        dt,
        TransientIntegrator::ExplicitDifference(ExplicitDifference),
        newton(),
    )
    .unwrap();
    assert_eq!(m.time, dt);
    let u1 = m.node_disp(2).unwrap()[0];
    eprintln!("Explicit Linear ramp P(t)=t: u1 = {u1:e} (must be 0, P_0=0 used for u_1)");
    assert_eq!(u1, 0.0);
    // 续算到 t=1.0 对照解析 u(t) = t/k − sin(ωt)/(kω)（P(t)=t）
    let n_rest = (1.0 / dt).round() as usize - 1;
    for _ in 0..n_rest {
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
    }
    let t = 1.0;
    let u_ex = t / 100.0 - (W * t).sin() / (100.0 * W);
    let err = (m.node_disp(2).unwrap()[0] - u_ex).abs();
    eprintln!(
        "Explicit Linear ramp t=1.0: u={:.9} vs analytic {u_ex:.9}, err={err:.6e}",
        m.node_disp(2).unwrap()[0]
    );
    assert!(err < 5e-4, "ramp analytic error {err}");
}

#[test]
fn explicit_difference_rayleigh_mass_damping_and_multidof() {
    // 质量比例阻尼 αM=0.5（C = 0.5 M）：自由振动衰减对照解析
    let alpha_m = 0.5;
    let zeta = alpha_m / (2.0 * W);
    let wd = W * (1.0 - zeta * zeta).sqrt();
    let dt = 0.002;
    let steps = 250usize; // t=0.5
    let mut m = build_sdof(1.0);
    set_initial_state(&mut m, 2, 1.0, 0.0, 0.0);
    m.set_rayleigh(alpha_m, 0.0).unwrap();
    let mut max_err = 0.0f64;
    for k in 1..=steps {
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
        let t = k as f64 * dt;
        let u_ex = (-zeta * W * t).exp() * ((wd * t).cos() + (zeta * W / wd) * (wd * t).sin());
        max_err = max_err.max((m.node_disp(2).unwrap()[0] - u_ex).abs());
    }
    let u_end = m.node_disp(2).unwrap()[0].abs();
    eprintln!(
        "Explicit αM=0.5 free vibration: max |u − u_analytic| = {max_err:.6e}, |u(0.5)|={u_end:.6}"
    );
    assert!(max_err < 2e-4, "explicit damping error {max_err}");
    assert!(u_end < 0.91, "damping did not decay: {u_end}");

    // 3-DOF 链恒载 P=1 与 Newmark（一致 a0=[0,0,1]）小 dt 对照
    let dtc = 0.002;
    let mut me = build_chain3();
    let mut mn = build_chain3();
    let n4 = mn.domain.node_mut(4).unwrap();
    (n4.accel[0], n4.accel_commit[0]) = (1.0, 1.0);
    let mut max_d = 0.0f64;
    for _ in 0..50 {
        me.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dtc,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
        mn.run_transient(
            SolverKind::BandGeneral,
            1,
            dtc,
            Newmark::default(),
            Algorithm::NewtonRaphson {
                tol: 1e-12,
                max_iter: 30,
            },
        )
        .unwrap();
        for tag in 2..=4i32 {
            max_d =
                max_d.max((me.node_disp(tag).unwrap()[0] - mn.node_disp(tag).unwrap()[0]).abs());
        }
    }
    eprintln!("Explicit vs Newmark 3-DOF chain (dt=0.002, 50 steps): max |Δu| = {max_d:.6e}");
    assert!(max_d < 1e-6, "explicit/newmark chain mismatch {max_d}");
    let r = me.reactions();
    for g in [2usize, 4, 6] {
        assert!(r[g].abs() < 1e-9, "explicit free reaction [{g}] = {}", r[g]);
    }
}

#[test]
fn explicit_difference_supercritical_dt_diverges_then_nonfinite() {
    // ω=10 → 稳定条件 dt < 2/ω = 0.2；dt=0.3（ωdt=3）超临界：放大因子 6.854^n
    let dt = 0.3;
    let mut m = build_sdof(1.0);
    set_initial_state(&mut m, 2, 1.0, 0.0, 0.0);
    let mut max_u = 0.0f64;
    for _ in 0..8 {
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
        max_u = max_u.max(m.node_disp(2).unwrap()[0].abs());
    }
    eprintln!("Explicit dt=0.3 (ωdt=3 > 2) after 8 steps: |u| = {max_u:.6e} (爆炸)");
    assert!(
        max_u > 1e5,
        "expected divergence at supercritical dt, got {max_u}"
    );

    // 继续长跑：状态溢出非有限 → nonFinite 错误并回滚到上一步（时间/状态保持有限）
    let mut m2 = build_sdof(1.0);
    set_initial_state(&mut m2, 2, 1.0, 0.0, 0.0);
    let e = expect_err(
        m2.run_transient_integrator(
            SolverKind::BandGeneral,
            400,
            dt,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        ),
        "nonFinite",
    );
    eprintln!("Explicit dt=0.3 400-step overflow error: {e}");
    assert!(
        e.contains("conditionally stable") || e.contains("non-finite"),
        "{e}"
    );
    assert!(
        m2.time > 0.0 && m2.time < 400.0 * dt,
        "time should be last finite step: {}",
        m2.time
    );
    assert!(
        m2.to_json_string().is_ok(),
        "rolled-back state must serialize (finite)"
    );
    assert!(m2.node_disp(2).unwrap()[0].is_finite());
}

#[test]
fn explicit_difference_algorithm_ignored_and_snapshot_cycle() {
    // 算法参数被接受但不参与（Linear / Newton / ModifiedNewton 同结果；M7-04 → unimplemented）
    let dt = 0.05;
    let run_with = |alg: Algorithm| {
        let mut m = build_sdof(1.0);
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        m.set_rayleigh(0.1, 0.0).unwrap();
        let mut its = Vec::new();
        for _ in 0..6 {
            let st = m
                .run_transient_integrator(
                    SolverKind::BandGeneral,
                    1,
                    dt,
                    TransientIntegrator::ExplicitDifference(ExplicitDifference),
                    alg,
                )
                .unwrap();
            its.push(st.iterations.clone());
        }
        (
            m.node_disp(2).unwrap(),
            m.node_vel(2).unwrap(),
            m.node_accel(2).unwrap(),
            its,
        )
    };
    let r_lin = run_with(Algorithm::Linear);
    let r_new = run_with(Algorithm::NewtonRaphson {
        tol: 1e-12,
        max_iter: 1,
    });
    let r_mod = run_with(Algorithm::ModifiedNewton {
        tol: 1e-12,
        max_iter: 1,
    });
    assert_eq!(r_lin.0, r_new.0);
    assert_eq!(r_lin.1, r_new.1);
    assert_eq!(r_lin.2, r_new.2);
    assert_eq!(r_lin.0, r_mod.0);
    assert!(r_lin.3.iter().all(|v| v == &vec![1usize]));
    let e = expect_err(
        {
            let mut m = build_sdof(1.0);
            m.run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt,
                TransientIntegrator::ExplicitDifference(ExplicitDifference),
                Algorithm::Broyden {
                    tol: 1e-10,
                    max_iter: 30,
                },
            )
        },
        "unimplemented",
    );
    assert!(e.contains("transient"), "{e}");

    // M6.5 快照：JSON + 二进制 中断续算与连续路径逐位一致
    let build = || {
        let mut m = build_sdof(1.0);
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        m.set_rayleigh(0.1, 0.0).unwrap();
        m
    };
    let step = |m: &mut Session| {
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.1,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
    };
    let snap = |m: &Session| {
        (
            m.time,
            m.node_disp(2).unwrap(),
            m.node_vel(2).unwrap(),
            m.node_accel(2).unwrap(),
            m.reactions(),
        )
    };
    let mut cont = build();
    for _ in 0..3 {
        step(&mut cont);
    }
    let mut want = Vec::new();
    for _ in 0..3 {
        step(&mut cont);
        want.push(snap(&cont));
    }
    let mut m = build();
    for _ in 0..3 {
        step(&mut m);
    }
    let json = m.to_json_string().unwrap();
    let bin = m.to_binary().unwrap();
    let mut rj = Session::from_json_str(&json).unwrap();
    let mut rb = Session::from_binary(&bin).unwrap();
    assert_eq!(
        rj.to_json_string().unwrap(),
        json,
        "explicit JSON roundtrip"
    );
    assert_eq!(rb.to_binary().unwrap(), bin, "explicit binary roundtrip");
    assert_eq!(rb.to_json_string().unwrap(), json, "explicit binary/JSON");
    let mut dmax = 0.0f64;
    for (k, w) in want.iter().enumerate() {
        for r in [&mut rj, &mut rb] {
            step(r);
            let s = snap(r);
            let d = (s.0 - w.0)
                .abs()
                .max(max_abs_diff(&s.1, &w.1))
                .max(max_abs_diff(&s.2, &w.2))
                .max(max_abs_diff(&s.3, &w.3))
                .max(max_abs_diff(&s.4, &w.4));
            assert!(d <= 1e-12, "explicit snapshot step {} diff {d:e}", k + 4);
            dmax = dmax.max(d);
        }
    }
    eprintln!("Explicit snapshot interrupt/resume max diff = {dmax:.6e}");
    assert!(dmax <= 1e-12);
}

#[test]
fn generalized_alpha_nonlinear_steel_iterates_and_rolls_back() {
    // 非线性 SDOF：Steel01（Fy=1, E=100, b=0.05）杆 A=1, L=1, m=1；恒载 P=1.5（屈服后振动）
    let build = || {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[1.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1]).unwrap();
        m.fix_node(2, &[1]).unwrap();
        m.set_node_mass(2, &[1.0, 0.0]).unwrap();
        m.add_truss(
            1,
            2,
            1.0,
            Box::new(feajs_materials::Steel01::new(1.0, 100.0, 0.05).unwrap()),
        )
        .unwrap();
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 2, vec![1.5, 0.0]).unwrap();
        m
    };
    let ga = ga_rho(0.8);
    let dt = 0.02;
    let mut m = build();
    let mut its = Vec::new();
    let mut max_u = 0.0f64;
    for k in 1..=40usize {
        let st = m
            .run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt,
                TransientIntegrator::GeneralizedAlpha(ga),
                newton(),
            )
            .unwrap_or_else(|e| panic!("nonlinear GA step {k}: {e}"));
        assert!(st.norms[0] < 1e-9, "step {k}: norm {}", st.norms[0]);
        its.push(st.iterations[0]);
        max_u = max_u.max(m.node_disp(2).unwrap()[0].abs());
    }
    let it_max = *its.iter().max().unwrap();
    eprintln!("GA nonlinear Steel01 P=1.5 (40 steps): iterations={its:?}, max={it_max}, max|u|={max_u:.6}");
    assert!(
        it_max >= 2,
        "nonlinear GA should require Newton iterations: {its:?}"
    );
    assert!(max_u > 0.01, "expected yielding/deformation: {max_u}");

    // ModifiedNewton 与 Newton 同解（容差 1e-8）
    let mut mm = build();
    for _ in 0..40 {
        mm.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            modified_newton(),
        )
        .unwrap();
    }
    let dm = (mm.node_disp(2).unwrap()[0] - m.node_disp(2).unwrap()[0]).abs();
    eprintln!("GA nonlinear ModifiedNewton vs Newton: |Δu| = {dm:.6e}");
    assert!(dm < 1e-8, "nonlinear GA ModifiedNewton mismatch {dm}");

    // max_iter=1 失败 → convergence 回滚（time / toJSON 逐位保持）
    let mut mf = build();
    for _ in 0..5 {
        mf.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap();
    }
    let t0 = mf.time;
    let json0 = mf.to_json_string().unwrap();
    let _ = expect_err(
        mf.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            Algorithm::NewtonRaphson {
                tol: 1e-12,
                max_iter: 1,
            },
        ),
        "convergence",
    );
    assert_eq!(mf.time, t0);
    assert_eq!(mf.to_json_string().unwrap(), json0);
}
