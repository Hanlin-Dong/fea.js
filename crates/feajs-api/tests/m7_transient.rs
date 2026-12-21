// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-05 · 时程积分器补全：`GeneralizedAlpha`（Chung–Hulbert 1993）与 `ExplicitDifference`
//! （中心差分显式）测试。
//!
//! 解析对照（SDOF 自由/受迫振动、Rayleigh 阻尼、离散色散）；谱半径/数值阻尼；多 DOF 与梁
//! Rayleigh 4 项权重；条件稳定与超临界 dt；对角/集中质量与参数/`run(0)` 校验；M6.5 快照续算。

#![allow(clippy::needless_range_loop)]

use feajs_api::{
    Algorithm, Constant, ElasticMembranePlateSection, ExplicitDifference, GeneralizedAlpha,
    GeneralizedAlphaOptions, Newmark, Path, Session, TimeSeries, TransientIntegrator, Trig,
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

/// 独立标量 GA 线性 SDOF 单步参考递推（不调用内部 K_eff / 三对角装配）：
/// 加权方程 `(1−αm)a_{n+1}+αm a_n`、`c[(1−αf)v_{n+1}+αf v_n]`、`k[(1−αf)u_{n+1}+αf u_n]`
/// `= (1−αf)P_{n+1}+αf P_n`，Newmark 运动学使用当前 `dt`。
#[allow(clippy::too_many_arguments)]
fn ga_linear_reference_step(
    ga: &GeneralizedAlpha,
    u: f64,
    v: f64,
    a: f64,
    dt: f64,
    m: f64,
    c: f64,
    k: f64,
    pn: f64,
    pn1: f64,
) -> (f64, f64, f64) {
    let (am, af, gamma, beta) = (ga.alpha_m, ga.alpha_f, ga.gamma, ga.beta);
    let a0 = 1.0 / (beta * dt * dt);
    let a1 = gamma / (beta * dt);
    let a2 = 1.0 / (beta * dt);
    let a3 = 1.0 / (2.0 * beta) - 1.0;
    let cv = 1.0 - gamma / beta;
    let ca = dt * (1.0 - gamma / (2.0 * beta));
    let wm = 1.0 - am;
    let wf = 1.0 - af;
    let coeff = wm * a0 * m + c * wf * a1 + k * wf;
    let const_part = wm * (-a0 * u - a2 * v - a3 * a) * m
        + am * a
        + c * (wf * (-a1 * u + cv * v + ca * a) + af * v)
        + k * af * u;
    let p_w = wf * pn1 + af * pn;
    let un = (p_w - const_part) / coeff;
    let an = a0 * (un - u) - a2 * v - a3 * a;
    let vn = a1 * (un - u) + cv * v + ca * a;
    (un, vn, an)
}

/// 2 节点梁（L=1, A=0.1, E=100, I=0.01；节点 2 仅平动质量 0.5/0.5，rz=0；单元无质量）。
fn build_beam_zero_rot_mass() -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.set_node_mass(2, &[0.5, 0.5, 0.0]).unwrap();
    m.add_beam2d(1, 2, 0.1, 100.0, 0.01).unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![1.0, 0.2, 0.0]).unwrap();
    m
}

/// 旋转倾角 `theta` 的 2 节点梁：节点 2 集中质量 [0.5,0.5,0.01]，单元 `rho=0.1` 集中/一致。
fn build_rotated_beam(theta: f64, consistent: bool) -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[theta.cos(), theta.sin()]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.set_node_mass(2, &[0.5, 0.5, 0.01]).unwrap();
    m.add_beam2d_with_mass(1, 2, 0.1, 100.0, 0.01, false, 0.1, consistent)
        .unwrap();
    m
}

/// 4 节点壳板（xy 平面）+ rigidDiaphragm（direction=3，master=2，slave=3）。
fn build_diaphragm_shell() -> Session {
    let mut m = Session::new(3, 6).unwrap();
    for (tag, xyz) in [
        (1, [0.0, 0.0, 0.0]),
        (2, [1.0, 0.0, 0.0]),
        (3, [1.0, 1.0, 0.0]),
        (4, [0.0, 1.0, 0.0]),
    ] {
        m.add_node(tag, &xyz).unwrap();
    }
    let sec = ElasticMembranePlateSection::new(1000.0, 0.3, 0.1).unwrap();
    m.add_shell_mitc4([1, 2, 3, 4], sec).unwrap();
    m.rigid_diaphragm(3, 2, &[3]).unwrap();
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
    // rho_inf 交叉校验（M7-05 审查修订）：与 (1+alphaM)/(2-alphaM) 不一致 → badArgs；一致 → Ok
    let mismatch = GeneralizedAlpha {
        rho_inf: 0.8,
        alpha_m: 0.0,
        alpha_f: 1.0 / 3.0,
        gamma: 5.0 / 6.0,
        beta: 4.0 / 9.0,
    };
    let em = mismatch.validate().unwrap_err();
    assert_eq!(em.code(), "badArgs");
    assert!(em.to_string().contains("rhoInf"), "{em}");
    let consistent = GeneralizedAlpha {
        rho_inf: 0.5,
        ..ga_rho(0.5)
    };
    assert!(consistent.validate().is_ok());
    // 仅给 gamma/beta（未给 rhoInf / alphaM / alphaF）→ 默认 rhoInf = 1（alphaM=alphaF=0.5）
    let only_gb = GeneralizedAlpha::new(GeneralizedAlphaOptions {
        gamma: Some(0.6),
        beta: Some(0.3025),
        ..Default::default()
    })
    .unwrap();
    assert_eq!(only_gb.rho_inf, 1.0);
    assert_eq!((only_gb.alpha_m, only_gb.alpha_f), (0.5, 0.5));
    assert_eq!((only_gb.gamma, only_gb.beta), (0.6, 0.3025));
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

#[test]
fn generalized_alpha_nondefault_alpha_m_alpha_f_and_dt_change_reference() {
    // 非默认双参数（alphaM=-0.5, alphaF=0.25 → gamma=1.25, beta=0.765625）：与独立标量递推逐步对照；
    // 同时覆盖 dt 变化（每步独立使用当前 dt，无跨步缓存）。
    let ga = ga_alpha(-0.5, 0.25);
    assert!((ga.gamma - 1.25).abs() < 1e-15);
    assert!((ga.beta - 0.765625).abs() < 1e-15);
    let mut m = build_sdof(1.0);
    set_initial_state(&mut m, 2, 1.0, 0.0, -100.0);
    let mut ur = 1.0f64;
    let mut vr = 0.0f64;
    let mut ar = -100.0f64;
    let dts = [0.02, 0.02, 0.02, 0.02, 0.01, 0.01, 0.01, 0.01, 0.02, 0.02];
    let mut max_d = 0.0f64;
    let mut t_acc = 0.0f64;
    for (k, &dt) in dts.iter().enumerate() {
        let st = m
            .run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt,
                TransientIntegrator::GeneralizedAlpha(ga),
                Algorithm::Linear,
            )
            .unwrap_or_else(|e| panic!("step {} dt={dt}: {e}", k + 1));
        assert_eq!(st.steps, 1);
        t_acc += dt;
        assert!((m.time - t_acc).abs() < 1e-12);
        let (un, vn, an) = ga_linear_reference_step(&ga, ur, vr, ar, dt, 1.0, 0.0, 100.0, 0.0, 0.0);
        max_d = max_d
            .max((m.node_disp(2).unwrap()[0] - un).abs())
            .max((m.node_vel(2).unwrap()[0] - vn).abs())
            .max((m.node_accel(2).unwrap()[0] - an).abs());
        ur = un;
        vr = vn;
        ar = an;
    }
    eprintln!(
        "GA alphaM=-0.5 alphaF=0.25 vs independent scalar recurrence (10 steps, dt changed): max diff = {max_d:.6e}"
    );
    assert!(
        max_d < 1e-10,
        "independent GA alphaM/alphaF/dtmismatch {max_d}"
    );
}

#[test]
fn generalized_alpha_path_and_trig_weighted_load_knots() {
    // Path 折点/端点（useLast=false 端点本身为 0）与 Trig 边界（tEnd 含入、之外为 0）：
    // 用独立标量递推按 (1−αf)P_{n+1}+αf P_n 对照，锁定加权外载取值。
    let dt = 0.05;
    let ga = ga_rho(0.8);
    let path_ref = Path::new(0.05, vec![0.0, 1.0, 2.0, 1.0, 0.0], 1.0, 0.0, false).unwrap();
    assert_eq!(path_ref.factor_at(0.0), 0.0);
    for (t, v) in [(0.05, 1.0), (0.10, 2.0), (0.15, 1.0)] {
        assert!(
            (path_ref.factor_at(t) - v).abs() < 1e-12,
            "Path({t}) = {} vs {v}",
            path_ref.factor_at(t)
        );
    }
    assert!(path_ref.factor_at(0.20).abs() < 1e-12); // 端点 useLast=false → 0
    let mut m = build_sdof(1.0);
    let p = m.plain_pattern_with(Box::new(
        Path::new(0.05, vec![0.0, 1.0, 2.0, 1.0, 0.0], 1.0, 0.0, false).unwrap(),
    ));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    let (mut ur, mut vr, mut ar) = (0.0f64, 0.0f64, 0.0f64);
    let mut max_d = 0.0f64;
    for _ in 1..=6usize {
        let t_old = m.time;
        let t_new = t_old + dt;
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            Algorithm::Linear,
        )
        .unwrap();
        let (un, vn, an) = ga_linear_reference_step(
            &ga,
            ur,
            vr,
            ar,
            dt,
            1.0,
            0.0,
            100.0,
            path_ref.factor_at(t_old),
            path_ref.factor_at(t_new),
        );
        max_d = max_d
            .max((m.node_disp(2).unwrap()[0] - un).abs())
            .max((m.node_vel(2).unwrap()[0] - vn).abs())
            .max((m.node_accel(2).unwrap()[0] - an).abs());
        ur = un;
        vr = vn;
        ar = an;
    }
    eprintln!(
        "GA Path weighted load (knots/endpoint) vs independent recurrence: max diff = {max_d:.6e}"
    );
    assert!(max_d < 1e-10, "Path weighted load mismatch {max_d}");

    let trig_ref = Trig::new(0.0, 0.2, 0.2, 1.0, 0.0, 0.0).unwrap();
    assert_eq!(trig_ref.factor_at(0.0), 0.0);
    assert!((trig_ref.factor_at(0.05) - 1.0).abs() < 1e-12);
    assert!((trig_ref.factor_at(0.15) + 1.0).abs() < 1e-12);
    assert!(trig_ref.factor_at(0.2).abs() < 1e-12); // 上边界含入（sin 2π）
    assert_eq!(trig_ref.factor_at(0.25), 0.0); // 边界外 0
    let mut m2 = build_sdof(1.0);
    let p2 = m2.plain_pattern_with(Box::new(Trig::new(0.0, 0.2, 0.2, 1.0, 0.0, 0.0).unwrap()));
    m2.nodal_load(p2, 2, vec![1.0, 0.0]).unwrap();
    let (mut ur, mut vr, mut ar) = (0.0f64, 0.0f64, 0.0f64);
    let mut max_d2 = 0.0f64;
    for _ in 1..=6usize {
        let t_old = m2.time;
        let t_new = t_old + dt;
        m2.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            Algorithm::Linear,
        )
        .unwrap();
        let (un, vn, an) = ga_linear_reference_step(
            &ga,
            ur,
            vr,
            ar,
            dt,
            1.0,
            0.0,
            100.0,
            trig_ref.factor_at(t_old),
            trig_ref.factor_at(t_new),
        );
        max_d2 = max_d2
            .max((m2.node_disp(2).unwrap()[0] - un).abs())
            .max((m2.node_vel(2).unwrap()[0] - vn).abs())
            .max((m2.node_accel(2).unwrap()[0] - an).abs());
        ur = un;
        vr = vn;
        ar = an;
    }
    eprintln!(
        "GA Trig weighted load (tEnd boundary/outside) vs independent recurrence: max diff = {max_d2:.6e}"
    );
    assert!(max_d2 < 1e-10, "Trig weighted load mismatch {max_d2}");
}

#[test]
fn run_one_loop_matches_run_n_for_ga_explicit_and_nonlinear() {
    let ga = ga_rho(0.8);
    let dt = 0.05;
    // GA + Rayleigh 4 项 + 恒载
    let build_ga = || {
        let mut m = build_sdof(1.0);
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        m.set_rayleigh_full(0.2, 0.01, 0.02, 0.005).unwrap();
        m
    };
    let mut a = build_ga();
    let mut b = build_ga();
    a.run_transient_integrator(
        SolverKind::BandGeneral,
        6,
        dt,
        TransientIntegrator::GeneralizedAlpha(ga),
        newton(),
    )
    .unwrap();
    for _ in 0..6 {
        b.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap();
    }
    let mut d_ga = (a.time - b.time).abs();
    for (x, y) in [
        a.node_disp(2).unwrap(),
        a.node_vel(2).unwrap(),
        a.node_accel(2).unwrap(),
        a.reactions(),
    ]
    .iter()
    .zip(
        [
            b.node_disp(2).unwrap(),
            b.node_vel(2).unwrap(),
            b.node_accel(2).unwrap(),
            b.reactions(),
        ]
        .iter(),
    ) {
        d_ga = d_ga.max(max_abs_diff(x, y));
    }
    eprintln!("GA Rayleigh 4 terms run(1)x6 vs run(6): max diff = {d_ga:.6e}");
    assert!(d_ga <= 1e-12, "GA run(1) loop vs run(n): {d_ga}");

    // Explicit + alphaM 阻尼 + 恒载
    let build_ex = || {
        let mut m = build_sdof(1.0);
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        m.set_rayleigh(0.5, 0.0).unwrap();
        m
    };
    let mut a = build_ex();
    let mut b = build_ex();
    a.run_transient_integrator(
        SolverKind::BandGeneral,
        6,
        0.01,
        TransientIntegrator::ExplicitDifference(ExplicitDifference),
        newton(),
    )
    .unwrap();
    for _ in 0..6 {
        b.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.01,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
    }
    let d_ex = max_abs_diff(&a.node_disp(2).unwrap(), &b.node_disp(2).unwrap())
        .max(max_abs_diff(
            &a.node_vel(2).unwrap(),
            &b.node_vel(2).unwrap(),
        ))
        .max(max_abs_diff(
            &a.node_accel(2).unwrap(),
            &b.node_accel(2).unwrap(),
        ))
        .max(max_abs_diff(&a.reactions(), &b.reactions()));
    eprintln!("Explicit alphaM=0.5 run(1)x6 vs run(6): max diff = {d_ex:.6e}");
    assert!(d_ex <= 1e-12, "Explicit run(1) loop vs run(n): {d_ex}");

    // 非线性 GA（Steel01）
    let build_nl = || {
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
    let mut a = build_nl();
    let mut b = build_nl();
    a.run_transient_integrator(
        SolverKind::BandGeneral,
        6,
        0.02,
        TransientIntegrator::GeneralizedAlpha(ga),
        newton(),
    )
    .unwrap();
    for _ in 0..6 {
        b.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.02,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap();
    }
    let d_nl = max_abs_diff(&a.node_disp(2).unwrap(), &b.node_disp(2).unwrap())
        .max(max_abs_diff(
            &a.node_vel(2).unwrap(),
            &b.node_vel(2).unwrap(),
        ))
        .max(max_abs_diff(&a.reactions(), &b.reactions()));
    eprintln!("GA nonlinear Steel01 run(1)x6 vs run(6): max diff = {d_nl:.6e}");
    assert!(d_nl <= 1e-12, "GA nonlinear run(1) loop vs run(n): {d_nl}");
}

#[test]
fn time_zero_reopen_recomputes_ga_initial_acceleration() {
    // 运行 3 步后 set_time(0)：下一次 GA 步按 t=0 平衡重新求 a_0（等价于把已提交 a_n 设为平衡值后
    // 在 t_old>0 续算），而不是沿用旧 a_n。
    let ga = ga_rho(0.8);
    let dt = 0.05;
    let build = || {
        let mut m = build_sdof(1.0);
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        m
    };
    let mut a = build();
    let mut b = build();
    for _ in 0..3 {
        a.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap();
        b.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap();
    }
    assert!((a.time - 3.0 * dt).abs() < 1e-12);
    let u_n = a.node_disp(2).unwrap()[0];
    let v_n = a.node_vel(2).unwrap()[0];
    // 常数荷载 P=1；平衡初始加速度 a_bal = (P - k u_n)/m（C=0）
    let a_bal = 1.0 - 100.0 * u_n;
    {
        let nb = b.domain.node_mut(2).unwrap();
        nb.accel[0] = a_bal;
        nb.accel_commit[0] = a_bal;
    }
    a.set_time(0.0).unwrap();
    a.run_transient_integrator(
        SolverKind::BandGeneral,
        1,
        dt,
        TransientIntegrator::GeneralizedAlpha(ga),
        newton(),
    )
    .unwrap();
    b.run_transient_integrator(
        SolverKind::BandGeneral,
        1,
        dt,
        TransientIntegrator::GeneralizedAlpha(ga),
        newton(),
    )
    .unwrap();
    let d = max_abs_diff(&a.node_disp(2).unwrap(), &b.node_disp(2).unwrap())
        .max(max_abs_diff(
            &a.node_vel(2).unwrap(),
            &b.node_vel(2).unwrap(),
        ))
        .max(max_abs_diff(
            &a.node_accel(2).unwrap(),
            &b.node_accel(2).unwrap(),
        ));
    eprintln!(
        "GA time=0 reopen vs stored balanced a_n: u_prev={u_n:.9}, v_prev={v_n:.9}, a_bal={a_bal:.9}, max diff = {d:.6e}"
    );
    assert!(d <= 1e-12, "time=0 reopen mismatch {d}");
    assert!((a.time - dt).abs() < 1e-12);
    assert!((b.time - 4.0 * dt).abs() < 1e-12);

    // Explicit 无跨步历史：set_time(0) 后下一步也直接成功（使用 P(0) 作为 load_old 与当前状态）
    let mut e = build();
    for _ in 0..3 {
        e.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
    }
    e.set_time(0.0).unwrap();
    let st = e
        .run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
    assert_eq!(st.steps, 1);
    assert!((e.time - dt).abs() < 1e-12);
    assert!(e.node_disp(2).unwrap()[0].is_finite());
}

#[test]
fn generalized_alpha_zero_mass_rotational_dof_first_step() {
    // Major 2 回归：2 节点梁，节点 2 仅 ux/uy 质量 0.5、rz=0，单元无质量；
    // GA rhoInf=0.8 首步不再因零质量 rz 奇异；rhoInf=1 与 Newmark（一致 a0）一致。
    let ga8 = ga_rho(0.8);
    let mut m = build_beam_zero_rot_mass();
    let st = m
        .run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.01,
            TransientIntegrator::GeneralizedAlpha(ga8),
            newton(),
        )
        .unwrap_or_else(|e| panic!("GA zero-mass rotation first step failed: {e}"));
    assert_eq!(st.steps, 1);
    assert!(st.norms[0] < 1e-9, "norm {}", st.norms[0]);
    let u = m.node_disp(2).unwrap();
    let v = m.node_vel(2).unwrap();
    let a = m.node_accel(2).unwrap();
    assert!(u.iter().all(|x| x.is_finite()));
    assert!(v.iter().all(|x| x.is_finite()));
    assert!(a.iter().all(|x| x.is_finite()));
    eprintln!(
        "GA zero-mass rz beam (rhoInf=0.8, dt=0.01) step 1: u={u:.6?}, v={v:.6?}, a={a:.6?}, it={}",
        st.iterations[0]
    );
    assert!(
        u[0].abs() > 1e-10 || u[1].abs() > 1e-10,
        "expected nonzero motion: {u:?}"
    );
    // 多步保持有限
    for k in 2..=10 {
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.01,
            TransientIntegrator::GeneralizedAlpha(ga8),
            newton(),
        )
        .unwrap_or_else(|e| panic!("GA zero-mass rz beam step {k}: {e}"));
        assert!(m.node_disp(2).unwrap().iter().all(|x| x.is_finite()));
    }

    // rhoInf=1 与 Newmark（一致初始 a0 = [P_ux/m_ux, P_uy/m_uy, 0] = [2, 0.4, 0]）线性等价
    let mut ga = build_beam_zero_rot_mass();
    let mut nm = build_beam_zero_rot_mass();
    {
        let n = nm.domain.node_mut(2).unwrap();
        n.accel = vec![2.0, 0.4, 0.0];
        n.accel_commit = vec![2.0, 0.4, 0.0];
    }
    ga.run_transient_integrator(
        SolverKind::BandGeneral,
        1,
        0.01,
        TransientIntegrator::GeneralizedAlpha(ga_rho(1.0)),
        Algorithm::Linear,
    )
    .unwrap();
    nm.run_transient(
        SolverKind::BandGeneral,
        1,
        0.01,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    let d_u = max_abs_diff(&ga.node_disp(2).unwrap(), &nm.node_disp(2).unwrap());
    let d_v = max_abs_diff(&ga.node_vel(2).unwrap(), &nm.node_vel(2).unwrap());
    let d_a = max_abs_diff(&ga.node_accel(2).unwrap(), &nm.node_accel(2).unwrap());
    let d_r = max_abs_diff(&ga.reactions(), &nm.reactions());
    eprintln!(
        "GA(rhoInf=1) zero-mass rz beam vs Newmark: |Δu|={d_u:.6e}, |Δv|={d_v:.6e}, |Δa|={d_a:.6e}, |ΔR|={d_r:.6e}"
    );
    assert!(d_u < 1e-10 && d_v < 1e-9 && d_a < 1e-7 && d_r < 1e-10);
}

#[test]
fn explicit_rotated_lumped_mass_rounding_tolerated_consistent_rejected() {
    // Major 3 回归：旋转梁集中质量（node mass + 单元 lumped）合并后仅 ~1e-19 舍入非对角 → 通过；
    // 一致质量仍有真实非对角项 → badArgs。
    for &theta in &[0.0, std::f64::consts::FRAC_PI_4, 0.3, 1.2] {
        let mut m = build_rotated_beam(theta, false);
        let st = m
            .run_transient_integrator(
                SolverKind::BandGeneral,
                0,
                0.05,
                TransientIntegrator::ExplicitDifference(ExplicitDifference),
                newton(),
            )
            .unwrap_or_else(|e| panic!("rotated lumped beam theta={theta} run(0): {e}"));
        assert_eq!(st.steps, 0);
        let st = m
            .run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                0.05,
                TransientIntegrator::ExplicitDifference(ExplicitDifference),
                newton(),
            )
            .unwrap_or_else(|e| panic!("rotated lumped beam theta={theta} run(1): {e}"));
        assert_eq!(st.steps, 1);
        assert!(m.node_disp(2).unwrap().iter().all(|x| x.is_finite()));
    }
    eprintln!("Explicit rotated lumped mass beam theta=0/pi/4/0.3/1.2: run(0)/run(1) accepted");
    for &theta in &[0.0, 0.3, 1.2] {
        let mut mc = build_rotated_beam(theta, true);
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
    }
    eprintln!(
        "Explicit rotated consistent mass beam theta=0/0.3/1.2: badArgs (off-diagonal rejected)"
    );
}

#[test]
fn rigid_diaphragm_run_zero_consistent_across_integrators() {
    // m5：有刚性隔板时 run(0)/run(1) 对所有瞬态积分器一致 → unimplemented（消息含 rigidDiaphragm）
    let integrators = [
        ("Newmark", TransientIntegrator::Newmark(Newmark::default())),
        (
            "GeneralizedAlpha",
            TransientIntegrator::GeneralizedAlpha(ga_rho(0.8)),
        ),
        (
            "ExplicitDifference",
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
        ),
    ];
    for (label, integ) in integrators {
        let mut m = build_diaphragm_shell();
        let e0 = expect_err(
            m.run_transient_integrator(SolverKind::BandGeneral, 0, 0.1, integ, newton()),
            "unimplemented",
        );
        assert!(e0.contains("rigidDiaphragm"), "{label} run(0): {e0}");
        let e1 = expect_err(
            m.run_transient_integrator(SolverKind::BandGeneral, 1, 0.1, integ, newton()),
            "unimplemented",
        );
        assert!(e1.contains("rigidDiaphragm"), "{label} run(1): {e1}");
    }
    eprintln!("rigidDiaphragm run(0)/run(1): Newmark / GeneralizedAlpha / ExplicitDifference all unimplemented");
}

#[test]
fn generalized_alpha_rho_half_dissipation_and_second_order() {
    // rhoInf=0.5：Ω=2 时域窗口衰减 ≈ 0.93888652（独立 3×3 放大矩阵谱半径 0.9371323065）
    let ga = ga_rho(0.5);
    let dt = 0.2;
    let steps = 120usize;
    let mut m = build_sdof(1.0);
    set_initial_state(&mut m, 2, 1.0, 0.0, 0.0);
    let mut hist = vec![1.0f64];
    for k in 1..=steps {
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga),
            newton(),
        )
        .unwrap_or_else(|e| panic!("rho=0.5 step {k}: {e}"));
        hist.push(m.node_disp(2).unwrap()[0]);
    }
    let amps: Vec<f64> = (0..6)
        .map(|w| {
            hist[w * 20..=(w + 1) * 20]
                .iter()
                .fold(0.0f64, |a, &v| a.max(v.abs()))
        })
        .collect();
    let mut ratio = 0.0f64;
    for w in 1..5 {
        ratio += (amps[w + 1] / amps[w]).powf(1.0 / 20.0);
    }
    ratio /= 4.0;
    let rho_theory = 0.9371323065;
    eprintln!(
        "GA rhoInf=0.5 Ω=2: amps={amps:.6?}, measured per-step decay={ratio:.8}, spectral theory={rho_theory:.10}"
    );
    assert!(
        (ratio - rho_theory).abs() < 0.005,
        "rhoInf=0.5 decay {ratio} vs {rho_theory}"
    );
    assert!(amps[5] < 0.01, "rhoInf=0.5 did not decay: {:e}", amps[5]);

    // rhoInf=0.8 / 0 的干净二阶收敛（t=1.26 自由振动，dt 减半误差比 ~4）
    for &rho in &[0.8, 0.0] {
        let ga_c = ga_rho(rho);
        let mut prev_err: Option<f64> = None;
        let mut errs = Vec::new();
        for &dt2 in &[0.02f64, 0.01, 0.005] {
            let mut mc = build_sdof(1.0);
            set_initial_state(&mut mc, 2, 1.0, 0.0, 0.0);
            let n = (1.26 / dt2).round() as usize;
            let mut err = 0.0f64;
            for k in 1..=n {
                mc.run_transient_integrator(
                    SolverKind::BandGeneral,
                    1,
                    dt2,
                    TransientIntegrator::GeneralizedAlpha(ga_c),
                    newton(),
                )
                .unwrap();
                err = err.max((mc.node_disp(2).unwrap()[0] - (W * k as f64 * dt2).cos()).abs());
            }
            if let Some(p) = prev_err {
                let r = p / err;
                eprintln!("GA rhoInf={rho} dt={dt2}: max err={err:.6e}, ratio={r:.3}");
                assert!(r > 3.5, "rho={rho} dt={dt2}: convergence ratio {r}");
            } else {
                eprintln!("GA rhoInf={rho} dt={dt2}: max err={err:.6e}");
            }
            errs.push(err);
            prev_err = Some(err);
        }
        assert!(errs[2] < errs[1] && errs[1] < errs[0]);
    }
}

#[test]
fn explicit_alpha_m_characteristic_polynomial_and_large_dt() {
    // alphaM=0.5：位移序列满足特征多项式 (1+h)u_{n+1} − (2−ω²dt²)u_n + (1−h)u_{n−1} = 0，
    // h = ½αM dt；并覆盖大 dt（临界边界 dt=2/ω 中性稳定、略超临界发散、略低于临界衰减）。
    let alpha_m = 0.5;
    let dt = 0.05;
    let mut m = build_sdof(1.0);
    set_initial_state(&mut m, 2, 1.0, 0.0, 0.0);
    m.set_rayleigh(alpha_m, 0.0).unwrap();
    let mut us = vec![1.0f64];
    for _ in 0..10 {
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
        us.push(m.node_disp(2).unwrap()[0]);
    }
    let h = 0.5 * alpha_m * dt;
    let s = (W * dt) * (W * dt);
    let mut max_res = 0.0f64;
    for n in 1..us.len() - 1 {
        let res = ((1.0 + h) * us[n + 1] - (2.0 - s) * us[n] + (1.0 - h) * us[n - 1]).abs();
        max_res = max_res.max(res);
    }
    eprintln!("Explicit alphaM=0.5 characteristic polynomial max residual = {max_res:.6e}");
    assert!(
        max_res < 1e-11,
        "characteristic polynomial residual {max_res}"
    );

    // dt = 0.199（ωdt=1.99 < 2）：有阻尼衰减、有界
    let mut m1 = build_sdof(1.0);
    set_initial_state(&mut m1, 2, 1.0, 0.0, 0.0);
    m1.set_rayleigh(alpha_m, 0.0).unwrap();
    let mut max1 = 0.0f64;
    for _ in 0..200 {
        m1.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.199,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
        max1 = max1.max(m1.node_disp(2).unwrap()[0].abs());
    }
    eprintln!(
        "Explicit alphaM=0.5 dt=0.199 (ωdt=1.99) 200 steps: max|u|={max1:.6e}, |u_end|={:.3e}",
        m1.node_disp(2).unwrap()[0].abs()
    );
    assert!(max1 < 1.05, "near-critical stable case grew: {max1}");
    assert!(m1.node_disp(2).unwrap()[0].abs() < 1e-2);

    // dt = 0.2（ωdt=2 中性稳定边界）：有界交替（v0=0 时 |u|≈1）
    let mut m2 = build_sdof(1.0);
    set_initial_state(&mut m2, 2, 1.0, 0.0, 0.0);
    m2.set_rayleigh(alpha_m, 0.0).unwrap();
    let mut max2 = 0.0f64;
    for k in 1..=200 {
        m2.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.2,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
        let u = m2.node_disp(2).unwrap()[0];
        max2 = max2.max(u.abs());
        let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
        assert!((u - sign).abs() < 1e-6, "step {k}: u={u} expected {sign}");
    }
    eprintln!(
        "Explicit alphaM=0.5 dt=0.2 (ωdt=2 boundary) 200 steps: max|u|={max2:.6} (bounded ±1)"
    );
    assert!(max2 < 1.01);

    // dt = 0.201（ωdt=2.01 > 2）：略超临界指数发散（50 步已显著放大）
    let mut m3 = build_sdof(1.0);
    set_initial_state(&mut m3, 2, 1.0, 0.0, 0.0);
    m3.set_rayleigh(alpha_m, 0.0).unwrap();
    let mut max3 = 0.0f64;
    for _ in 0..50 {
        m3.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.201,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        )
        .unwrap();
        max3 = max3.max(m3.node_disp(2).unwrap()[0].abs());
    }
    eprintln!("Explicit alphaM=0.5 dt=0.201 (ωdt=2.01) 50 steps: max|u|={max3:.6e} (diverging)");
    assert!(max3 > 1e2, "supercritical dt did not grow: {max3}");
}

#[test]
fn explicit_nonlinear_steel_commit_rollback_and_resume() {
    // 非线性 Explicit：Steel01 SDOF，验证提交/快照续算一致与失败回滚（质量/阻尼校验失败不改状态）。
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
    let step = |m: &mut Session, dt: f64| {
        let st = m
            .run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt,
                TransientIntegrator::ExplicitDifference(ExplicitDifference),
                newton(),
            )
            .unwrap_or_else(|e| panic!("nonlinear explicit step: {e}"));
        assert_eq!(st.iterations, vec![1]);
        assert_eq!(st.norms, vec![0.0]);
    };
    let dt = 0.01;
    // 连续 5 步
    let mut cont = build();
    for _ in 0..5 {
        step(&mut cont, dt);
    }
    let want_disp = cont.node_disp(2).unwrap();
    let want_vel = cont.node_vel(2).unwrap();
    let want_acc = cont.node_accel(2).unwrap();
    let want_r = cont.reactions();
    assert!(want_disp.iter().all(|x| x.is_finite()));
    // 中途失败回滚（切换非法阻尼 betaK=0.01 → badArgs）
    let mut m = build();
    for _ in 0..3 {
        step(&mut m, dt);
    }
    let t0 = m.time;
    let json0 = m.to_json_string().unwrap();
    m.set_rayleigh(0.0, 0.01).unwrap();
    let e = expect_err(
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            newton(),
        ),
        "badArgs",
    );
    assert!(e.contains("mass-proportional damping only"), "{e}");
    assert_eq!(m.time, t0);
    // 失败步未推进 domain/时间；session.rayleigh 是求解配置（不随 domain 回滚），恢复后再比对 JSON
    m.set_rayleigh(0.0, 0.0).unwrap();
    assert_eq!(m.to_json_string().unwrap(), json0);
    // 恢复合法阻尼后继续 2 步 vs 连续 5 步一致（含材料屈服状态提交）
    for _ in 0..2 {
        step(&mut m, dt);
    }
    let d = max_abs_diff(&m.node_disp(2).unwrap(), &want_disp)
        .max(max_abs_diff(&m.node_vel(2).unwrap(), &want_vel))
        .max(max_abs_diff(&m.node_accel(2).unwrap(), &want_acc))
        .max(max_abs_diff(&m.reactions(), &want_r));
    eprintln!("Explicit nonlinear Steel01 commit/rollback/resume: max diff = {d:.6e}");
    assert!(
        d <= 1e-12,
        "nonlinear explicit commit/rollback mismatch {d}"
    );
    // 快照 JSON+二进制往返（非线性材料状态）逐位一致
    let json = m.to_json_string().unwrap();
    let bin = m.to_binary().unwrap();
    let rj = Session::from_json_str(&json).unwrap();
    let rb = Session::from_binary(&bin).unwrap();
    assert_eq!(rj.to_json_string().unwrap(), json);
    assert_eq!(rb.to_json_string().unwrap(), json);
}
