// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-08 · 模态阻尼（按振型指定阻尼比 `C = M Φ diag(2 ζ_i ω_i) Φᵀ M`）测试。
//!
//! 覆盖：2-DOF 串联链解析解（模态隔离 / 衰减率 / O(dt²) 收敛）；与 Rayleigh 2 参数等价
//! （Newmark / HHT / TRBDF2 / GeneralizedAlpha，含 `rhoInf=0.8`）；四隐式积分器（含 `iterations/norms`）；
//! `run(1)` 循环 vs `run(n)`、`dt` 变化、`t=0` 重开；首步 `a_0`（GA，`v0≠0`）与反力 `C v`；
//! 互斥切换 / `clear_modal_damping`；错误与校验（含 `eigen` 错误透传、隔板）；`ExplicitDifference`
//! 拒绝（`run(0)` 也校验）；快照拒绝（`toJSON`/`toBinary`/`saveBinary`）与清除后恢复；模型只读；
//! 六种 solver；非线性回滚与续算；模态基绑定调用时刻切线（屈服后重新设置频率变化）；悬臂梁。

#![allow(clippy::needless_range_loop)]

use feajs_api::{
    Algorithm, Constant, ExplicitDifference, GeneralizedAlpha, GeneralizedAlphaOptions, Hht,
    ModalDamping, Newmark, Rayleigh, Session, TransientIntegrator, Trbdf2,
};
use feajs_core::FeaError;
use feajs_materials::{Concrete01, Elastic, Steel01};
use feajs_numerics::SolverKind;

const K_SPRING: f64 = 100.0; // k = EA/L = 100/1（每根 Truss）

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 30,
    }
}

fn expect_err_code(r: Result<feajs_api::RunStats, FeaError>, code: &str) -> String {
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

/// 2-DOF 串联弹簧-质量链：节点 1 全固；节点 2/3 仅 ux 自由、m=1；两根 Truss k=100。
/// 自由 dof：全局 dof 2（节点 2 ux）与 4（节点 3 ux）；K = [[200,−100],[−100,100]]，M = I。
fn build_chain2() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    for tag in 1..=3i32 {
        m.add_node(tag, &[(tag - 1) as f64, 0.0]).unwrap();
    }
    m.fix_node(1, &[0, 1]).unwrap();
    for tag in 2..=3i32 {
        m.fix_node(tag, &[1]).unwrap();
        m.set_node_mass(tag, &[1.0, 0.0]).unwrap();
    }
    for tag in 1..=2i32 {
        m.add_truss(tag, tag + 1, 1.0, Box::new(Elastic::new(K_SPRING).unwrap()))
            .unwrap();
    }
    m
}

/// 2-DOF 链解析：λ1,2 = 150 ∓ 50√5；ω = √λ；M-归一振型 φ_i = [1, 2 − λ_i/100] / norm（M = I）。
fn chain2_analytic() -> ([f64; 2], [[f64; 2]; 2]) {
    let s5 = 5.0f64.sqrt();
    let lambda = [150.0 - 50.0 * s5, 150.0 + 50.0 * s5];
    let omega = [lambda[0].sqrt(), lambda[1].sqrt()];
    let mut phi = [[0.0f64; 2]; 2];
    for i in 0..2 {
        let r = 2.0 - lambda[i] / K_SPRING; // φ2/φ1 = 2 − λ/k（第 1 行：2k−λ 乘 φ1 − k φ2 = 0）
        let n = (1.0 + r * r).sqrt();
        phi[i] = [1.0 / n, r / n];
    }
    (omega, phi)
}

/// 写自由 dof 初始状态（节点 2/3 的 ux；vel 同）——trial 与 committed 同时写。
fn set_free_state(m: &mut Session, u: [f64; 2], v: [f64; 2], a: [f64; 2]) {
    for (i, tag) in [2i32, 3i32].into_iter().enumerate() {
        let n = m.domain.node_mut(tag).unwrap();
        n.disp[0] = u[i];
        n.disp_commit[0] = u[i];
        n.vel[0] = v[i];
        n.vel_commit[0] = v[i];
        n.accel[0] = a[i];
        n.accel_commit[0] = a[i];
    }
}

/// 自由 dof 当前位移 / 速度 / 加速度（节点 2、3 的 ux）。
fn free_disp(m: &Session) -> [f64; 2] {
    [m.node_disp(2).unwrap()[0], m.node_disp(3).unwrap()[0]]
}
fn free_vel(m: &Session) -> [f64; 2] {
    [m.node_vel(2).unwrap()[0], m.node_vel(3).unwrap()[0]]
}
fn free_accel(m: &Session) -> [f64; 2] {
    [m.node_accel(2).unwrap()[0], m.node_accel(3).unwrap()[0]]
}

/// 解析自由振动（初始 u0 = q0（模态坐标），v0 = 0）：u(t) = Σ_i φ_i q_i(t)，
/// q_i(t) = e^{−ζ_i ω_i t} q0_i [cos(ω_di t) + (ζ_i ω_i/ω_di) sin(ω_di t)]。
fn analytic_free(
    omega: &[f64; 2],
    phi: &[[f64; 2]; 2],
    zeta: &[f64; 2],
    q0: &[f64; 2],
    t: f64,
) -> [f64; 2] {
    let mut u = [0.0f64; 2];
    for i in 0..2 {
        let wd = omega[i] * (1.0 - zeta[i] * zeta[i]).sqrt();
        let e = (-zeta[i] * omega[i] * t).exp();
        let q = e * q0[i] * ((wd * t).cos() + (zeta[i] * omega[i] / wd) * (wd * t).sin());
        for j in 0..2 {
            u[j] += phi[i][j] * q;
        }
    }
    u
}

/// 稠密 2×2：K（链）、C_modal = Σ 2 ζ_i ω_i φ_i φ_iᵀ（M = I）。
fn chain2_c_modal(omega: &[f64; 2], phi: &[[f64; 2]; 2], zeta: &[f64; 2]) -> [[f64; 2]; 2] {
    let mut c = [[0.0f64; 2]; 2];
    for i in 0..2 {
        let ck = 2.0 * zeta[i] * omega[i];
        for a in 0..2 {
            for b in 0..2 {
                c[a][b] += ck * phi[i][a] * phi[i][b];
            }
        }
    }
    c
}

/// 等价 Rayleigh 系数：`ζ_i = αM/(2ω_i) + βK·ω_i/2`（i = 1,2）。
fn rayleigh_for(omega: &[f64; 2], zeta: &[f64; 2]) -> (f64, f64) {
    let (w1, w2) = (omega[0], omega[1]);
    let alpha = 2.0 * w1 * w2 * (zeta[0] * w2 - zeta[1] * w1) / (w2 * w2 - w1 * w1);
    let beta = 2.0 * (zeta[1] * w2 - zeta[0] * w1) / (w2 * w2 - w1 * w1);
    (alpha, beta)
}

fn mat2_mul(a: &[[f64; 2]; 2], x: &[f64; 2]) -> [f64; 2] {
    [
        a[0][0] * x[0] + a[0][1] * x[1],
        a[1][0] * x[0] + a[1][1] * x[1],
    ]
}

fn mat2_solve(a: &[[f64; 2]; 2], b: &[f64; 2]) -> [f64; 2] {
    let det = a[0][0] * a[1][1] - a[0][1] * a[1][0];
    [
        (b[0] * a[1][1] - a[0][1] * b[1]) / det,
        (a[0][0] * b[1] - b[0] * a[1][0]) / det,
    ]
}

/// 独立标量（2×2 矩阵）GA 线性参考单步：加权方程 + Newmark 运动学（与实现无共享代码路径）。
/// `k` = 刚度 2×2；`c` = 阻尼 2×2；`m` = 单位阵（本测试模型：M = I）。
#[allow(clippy::too_many_arguments)]
fn ga_ref_step_2dof(
    ga: &GeneralizedAlpha,
    u: &[f64; 2],
    v: &[f64; 2],
    a: &[f64; 2],
    dt: f64,
    k: &[[f64; 2]; 2],
    c: &[[f64; 2]; 2],
    pn: &[f64; 2],
    pn1: &[f64; 2],
) -> ([f64; 2], [f64; 2], [f64; 2]) {
    let (am, af, gamma, beta) = (ga.alpha_m, ga.alpha_f, ga.gamma, ga.beta);
    let a0 = 1.0 / (beta * dt * dt);
    let a1 = gamma / (beta * dt);
    let a2 = 1.0 / (beta * dt);
    let a3 = 1.0 / (2.0 * beta) - 1.0;
    let cv = 1.0 - gamma / beta;
    let ca = dt * (1.0 - gamma / (2.0 * beta));
    let wm = 1.0 - am;
    let wf = 1.0 - af;
    // 加权方程：M(wm·a_{n+1}+am·a_n) + C(wf·v_{n+1}+af·v_n) + K(wf·u_{n+1}+af·u_n) = wf·P_{n+1} + af·P_n
    // 运动学：a_{n+1} = a0(un−u) − a2 v − a3 a；v_{n+1} = a1(un−u) + cv v + ca a
    // K_eff = wm·a0·I + wf·a1·C + wf·K
    let mut keff = [[0.0f64; 2]; 2];
    for i in 0..2 {
        for j in 0..2 {
            keff[i][j] = wf * k[i][j] + wf * a1 * c[i][j] + if i == j { wm * a0 } else { 0.0 };
        }
    }
    // 常量项（un = 0 时的加权残差）
    let const_m = [
        wm * (-a0 * u[0] - a2 * v[0] - a3 * a[0]) + am * a[0],
        wm * (-a0 * u[1] - a2 * v[1] - a3 * a[1]) + am * a[1],
    ];
    let vel_const = [
        -a1 * u[0] + cv * v[0] + ca * a[0],
        -a1 * u[1] + cv * v[1] + ca * a[1],
    ];
    let c_const = mat2_mul(c, &vel_const);
    let c_v = mat2_mul(c, v);
    let k_u = mat2_mul(k, u);
    let mut rhs = [0.0f64; 2];
    for i in 0..2 {
        let cst = const_m[i] + wf * c_const[i] + af * c_v[i] + af * k_u[i];
        rhs[i] = wf * pn1[i] + af * pn[i] - cst;
    }
    let un = mat2_solve(&keff, &rhs);
    let an = [
        a0 * (un[0] - u[0]) - a2 * v[0] - a3 * a[0],
        a0 * (un[1] - u[1]) - a2 * v[1] - a3 * a[1],
    ];
    let vn = [
        a1 * (un[0] - u[0]) + cv * v[0] + ca * a[0],
        a1 * (un[1] - u[1]) + cv * v[1] + ca * a[1],
    ];
    (un, vn, an)
}

fn ga_rho(rho: f64) -> GeneralizedAlpha {
    GeneralizedAlpha::new(GeneralizedAlphaOptions {
        rho_inf: Some(rho),
        ..Default::default()
    })
    .unwrap()
}

// ---------------------------------------------------------------------------
// 1. 2-DOF 解析：模态隔离 + 衰减率 + O(dt²) 收敛
// ---------------------------------------------------------------------------

#[test]
fn modal_damping_2dof_analytic_isolation_and_decay() {
    let (omega, phi) = chain2_analytic();
    let zeta = [0.05, 0.02];
    println!(
        "chain2 analytic: ω1 = {:.12}, ω2 = {:.12}",
        omega[0], omega[1]
    );
    // eigen 振型与解析一致（M-归一、最大幅值取正）
    {
        let mut m = build_chain2();
        let e = m.eigen(2).unwrap();
        for i in 0..2 {
            let (a, b) = (e.eigenvectors[i][2], e.eigenvectors[i][4]);
            assert!(
                (a - phi[i][0]).abs() < 1e-12,
                "φ{}[0]: {a} vs {}",
                i,
                phi[i][0]
            );
            assert!(
                (b - phi[i][1]).abs() < 1e-12,
                "φ{}[1]: {b} vs {}",
                i,
                phi[i][1]
            );
        }
        m.set_modal_damping(&[(0, zeta[0]), (1, zeta[1])]).unwrap();
        let md = m.modal_damping().unwrap();
        assert_eq!(md.mode_indices, vec![0, 1]);
        assert_eq!(md.zetas, vec![zeta[0], zeta[1]]);
        for i in 0..2 {
            assert!(
                (md.omegas[i] - omega[i]).abs() < 1e-10,
                "ω{i} = {}",
                md.omegas[i]
            );
        }
        assert_eq!(md.num_free, 2);
    }

    // 初始位移 = 1×φ1（仅模态 1）：u(t) = φ1·e^{−ζ1ω1 t}(cos ω_d1 t + (ζ1ω1/ω_d1) sin ω_d1 t)
    let amplitude = 1.0;
    for (mode, zeta_here) in [(0usize, [zeta[0], 0.37]), (1usize, [0.37, zeta[1]])] {
        let u0 = [amplitude * phi[mode][0], amplitude * phi[mode][1]];
        let mut m = build_chain2();
        // 一致初始加速度 a0 = −M⁻¹K u0 = −ω_mode²·u0（纯模态自由振动精确解）
        let lam = omega[mode] * omega[mode];
        set_free_state(&mut m, u0, [0.0, 0.0], [-lam * u0[0], -lam * u0[1]]);
        m.set_modal_damping(&[(0, zeta_here[0]), (1, zeta_here[1])])
            .unwrap();
        let q0 = if mode == 0 {
            [amplitude, 0.0]
        } else {
            [0.0, amplitude]
        };
        let dt = 0.002f64;
        let t_end = 2.0f64;
        let steps = (t_end / dt).round() as usize;
        let mut max_err = 0.0f64;
        let mut max_other_mode = 0.0f64;
        for _ in 0..steps {
            m.run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt,
                TransientIntegrator::Newmark(Newmark::default()),
                Algorithm::Linear,
            )
            .unwrap();
            let t = m.time;
            let u = free_disp(&m);
            let u_ex = analytic_free(&omega, &phi, &zeta_here, &q0, t);
            max_err = max_err.max(max_abs_diff(&u, &u_ex));
            // 另一模态坐标（投影 φ_other·u，M = I）
            let other = 1 - mode;
            let q_other = phi[other][0] * u[0] + phi[other][1] * u[1];
            max_other_mode = max_other_mode.max(q_other.abs());
        }
        println!(
            "modal isolation mode {mode}: max|u−u_exact| = {max_err:.6e}, max|q_other| = {max_other_mode:.3e}"
        );
        // 一致 a0 下 Newmark 平均加速度误差 O(dt²)：mode 0（ω1）约 8e-5，mode 1（ω2）约 1.4e-3
        assert!(max_err < 4e-3, "mode {mode}: analytic error {max_err:.3e}");
        assert!(
            max_other_mode < 1e-10,
            "mode {mode}: other modal coordinate must stay 0, got {max_other_mode:.3e}"
        );
        // 末步衰减（解析包络）：|q_mode(T)| ≈ A·e^{−ζ ω T}
        let q_end = phi[mode][0] * free_disp(&m)[0] + phi[mode][1] * free_disp(&m)[1];
        let envelope = (-zeta_here[mode] * omega[mode] * t_end).exp();
        println!(
            "mode {mode}: |q(T)| = {:.6e} vs envelope A·e^(−ζωT) = {envelope:.6e}",
            q_end.abs()
        );
        assert!(
            q_end.abs() <= amplitude * envelope * 1.05 + 1e-9,
            "mode {mode}: decay envelope violated"
        );
        // 无阻尼模态（ζ = 0.37 的另一模态未被激励；验证 ζ=0 模态在本设置下不衰减）
        let q_other_end = phi[1 - mode][0] * free_disp(&m)[0] + phi[1 - mode][1] * free_disp(&m)[1];
        assert!(q_other_end.abs() < 1e-10);
    }

    // O(dt²) 收敛：dt = 0.004 / 0.002 / 0.001，t_end = 1.0；误差比 ≈ 4
    let u0 = [phi[0][0], phi[0][1]];
    let q0 = [1.0, 0.0];
    let mut prev_err = 0.0f64;
    for dt in [0.004f64, 0.002, 0.001] {
        let mut m = build_chain2();
        let lam = omega[0] * omega[0];
        set_free_state(&mut m, u0, [0.0, 0.0], [-lam * u0[0], -lam * u0[1]]);
        m.set_modal_damping(&[(0, zeta[0]), (1, zeta[1])]).unwrap();
        let n = (1.0 / dt).round() as usize;
        let mut max_err = 0.0f64;
        for _ in 0..n {
            m.run_transient_integrator(
                SolverKind::BandGeneral,
                1,
                dt,
                TransientIntegrator::Newmark(Newmark::default()),
                Algorithm::Linear,
            )
            .unwrap();
            let ex = analytic_free(&omega, &phi, &zeta, &q0, m.time);
            max_err = max_err.max(max_abs_diff(&free_disp(&m), &ex));
        }
        println!("Newmark free vibration dt = {dt}: max|u−u_exact| = {max_err:.6e}");
        if prev_err > 0.0 {
            let ratio = prev_err / max_err;
            println!("  convergence ratio = {ratio:.3}");
            assert!(
                (3.5..4.5).contains(&ratio),
                "expected O(dt²) ratio ~4, got {ratio}"
            );
        }
        prev_err = max_err;
    }
}

// ---------------------------------------------------------------------------
// 2. 与 Rayleigh 2 参数等价（四隐式积分器 + GA rhoInf=0.8 / 1）
// ---------------------------------------------------------------------------

#[test]
fn modal_damping_matches_equivalent_rayleigh_all_integrators() {
    let (omega, _phi) = chain2_analytic();
    let zeta = [0.05, 0.02];
    let (alpha_m, beta_k) = rayleigh_for(&omega, &zeta);
    println!("equivalent Rayleigh: αM = {alpha_m:.15}, βK = {beta_k:.15}");
    for i in 0..2 {
        let z = alpha_m / (2.0 * omega[i]) + beta_k * omega[i] / 2.0;
        assert!(
            (z - zeta[i]).abs() < 1e-12,
            "ζ{i} mapping: {z} vs {}",
            zeta[i]
        );
    }
    // 混合模态初值 + 非零初速度
    let u0 = [0.3, -0.2];
    let v0 = [0.1, 0.05];
    let dt = 0.01;
    let steps = 60usize;
    let integrators: Vec<(&str, TransientIntegrator)> = vec![
        ("Newmark", TransientIntegrator::Newmark(Newmark::default())),
        ("HHT(0.9)", TransientIntegrator::Hht(Hht::new(0.9).unwrap())),
        ("HHT(1.0)", TransientIntegrator::Hht(Hht::new(1.0).unwrap())),
        ("TRBDF2", TransientIntegrator::Trbdf2(Trbdf2)),
        (
            "GA(rhoInf=0.8)",
            TransientIntegrator::GeneralizedAlpha(ga_rho(0.8)),
        ),
        (
            "GA(rhoInf=1.0)",
            TransientIntegrator::GeneralizedAlpha(ga_rho(1.0)),
        ),
    ];
    for (name, integ) in &integrators {
        let mut a = build_chain2();
        set_free_state(&mut a, u0, v0, [0.0, 0.0]);
        a.set_modal_damping(&[(0, zeta[0]), (1, zeta[1])]).unwrap();
        let mut b = build_chain2();
        set_free_state(&mut b, u0, v0, [0.0, 0.0]);
        b.set_rayleigh_full(alpha_m, beta_k, 0.0, 0.0).unwrap();
        let mut max_d = 0.0f64;
        for k in 0..steps {
            let sa = a
                .run_transient_integrator(SolverKind::BandGeneral, 1, dt, *integ, Algorithm::Linear)
                .unwrap();
            let sb = b
                .run_transient_integrator(SolverKind::BandGeneral, 1, dt, *integ, Algorithm::Linear)
                .unwrap();
            assert_eq!(sa.iterations, sb.iterations, "{name} step {k} iterations");
            max_d = max_d
                .max(max_abs_diff(&free_disp(&a), &free_disp(&b)))
                .max(max_abs_diff(&free_vel(&a), &free_vel(&b)))
                .max(max_abs_diff(&free_accel(&a), &free_accel(&b)));
            // 自由 dof 反力（≈0 残差）也一致；固定 dof 反力口径不同（Rayleigh βK·K v 在全 dof 行
            // 非零，模态 C 按自由 dof 子空间在固定 dof 行为 0）→ 不比较
            let (ra, rb) = (a.reactions(), b.reactions());
            max_d = max_d.max((ra[2] - rb[2]).abs()).max((ra[4] - rb[4]).abs());
        }
        println!("{name}: modal vs Rayleigh-equivalent max|Δ(u,v,a,R_free)| = {max_d:.6e}");
        assert!(
            max_d <= 1e-9,
            "{name}: modal vs Rayleigh max diff {max_d:.3e} > 1e-9"
        );
        // 阻尼真实生效：末态与无阻尼不同
        let mut c = build_chain2();
        set_free_state(&mut c, u0, v0, [0.0, 0.0]);
        for _ in 0..steps {
            c.run_transient_integrator(SolverKind::BandGeneral, 1, dt, *integ, Algorithm::Linear)
                .unwrap();
        }
        let diff_undamped = max_abs_diff(&free_disp(&a), &free_disp(&c));
        assert!(
            diff_undamped > 1e-3,
            "{name}: damping must affect response ({diff_undamped:.3e})"
        );
    }
}

// ---------------------------------------------------------------------------
// 3. 四隐式积分器：衰减率与解析一致 + iterations/norms 合理
// ---------------------------------------------------------------------------

#[test]
fn modal_damping_four_integrators_decay_vs_analytic() {
    let (omega, phi) = chain2_analytic();
    let zeta = [0.06, 0.03];
    let u0 = [phi[0][0], phi[0][1]];
    let q0 = [1.0, 0.0];
    let dt = 0.002;
    let steps = 1000usize; // t = 2.0
    let integrators: Vec<(&str, TransientIntegrator)> = vec![
        ("Newmark", TransientIntegrator::Newmark(Newmark::default())),
        ("HHT(0.9)", TransientIntegrator::Hht(Hht::new(0.9).unwrap())),
        ("TRBDF2", TransientIntegrator::Trbdf2(Trbdf2)),
        (
            "GA(rhoInf=0.8)",
            TransientIntegrator::GeneralizedAlpha(ga_rho(0.8)),
        ),
    ];
    for (name, integ) in &integrators {
        let mut m = build_chain2();
        let lam = omega[0] * omega[0];
        set_free_state(&mut m, u0, [0.0, 0.0], [-lam * u0[0], -lam * u0[1]]);
        m.set_modal_damping(&[(0, zeta[0]), (1, zeta[1])]).unwrap();
        let mut max_err = 0.0f64;
        let mut its: Vec<usize> = Vec::new();
        let mut norms: Vec<f64> = Vec::new();
        for _ in 0..steps {
            let st = m
                .run_transient_integrator(SolverKind::BandGeneral, 1, dt, *integ, newton())
                .unwrap();
            its.extend(st.iterations.iter().copied());
            norms.extend(st.norms.iter().copied());
            let ex = analytic_free(&omega, &phi, &zeta, &q0, m.time);
            max_err = max_err.max(max_abs_diff(&free_disp(&m), &ex));
        }
        let max_it = its.iter().copied().max().unwrap_or(0);
        let max_norm = norms.iter().cloned().fold(0.0f64, f64::max);
        println!(
            "{name}: max|u−u_exact| = {max_err:.6e}, iterations max = {max_it}, norms max = {max_norm:.3e}, steps = {}",
            its.len()
        );
        assert_eq!(its.len(), steps, "{name}: one iteration record per step");
        assert!(
            its.iter().all(|&i| (1..=8).contains(&i)),
            "{name}: iterations {its:?}"
        );
        assert!(
            norms.iter().all(|v| v.is_finite() && *v < 1e-8),
            "{name}: norms last {max_norm}"
        );
        assert!(max_err < 3e-3, "{name}: analytic error {max_err:.3e}");
        // 模态隔离 + 末步包络
        let q_end = phi[0][0] * free_disp(&m)[0] + phi[0][1] * free_disp(&m)[1];
        let envelope = (-zeta[0] * omega[0] * 2.0).exp();
        assert!(
            q_end.abs() <= envelope * 1.1 + 1e-9,
            "{name}: decay envelope"
        );
        let q2 = phi[1][0] * free_disp(&m)[0] + phi[1][1] * free_disp(&m)[1];
        assert!(q2.abs() < 1e-9, "{name}: mode 2 leaked {q2:.3e}");
    }
}

// ---------------------------------------------------------------------------
// 4. run(1) 循环 vs run(n)；dt 变化；t=0 重开
// ---------------------------------------------------------------------------

#[test]
fn modal_damping_run_one_loop_matches_run_n_and_reopen() {
    let zeta = [0.05, 0.02];
    let u0 = [0.25, 0.1];
    let v0 = [-0.05, 0.08];
    let dt = 0.01;
    let steps = 8usize;
    let integrators: Vec<(&str, TransientIntegrator)> = vec![
        ("Newmark", TransientIntegrator::Newmark(Newmark::default())),
        ("HHT(0.9)", TransientIntegrator::Hht(Hht::new(0.9).unwrap())),
        ("TRBDF2", TransientIntegrator::Trbdf2(Trbdf2)),
        (
            "GA(rhoInf=0.8)",
            TransientIntegrator::GeneralizedAlpha(ga_rho(0.8)),
        ),
    ];
    for (name, integ) in &integrators {
        let mk = || {
            let mut m = build_chain2();
            set_free_state(&mut m, u0, v0, [0.0, 0.0]);
            m.set_modal_damping(&[(0, zeta[0]), (1, zeta[1])]).unwrap();
            m
        };
        let mut a = mk();
        a.run_transient_integrator(SolverKind::BandGeneral, steps, dt, *integ, newton())
            .unwrap();
        let mut b = mk();
        for _ in 0..steps {
            b.run_transient_integrator(SolverKind::BandGeneral, 1, dt, *integ, newton())
                .unwrap();
        }
        let d = max_abs_diff(&free_disp(&a), &free_disp(&b))
            .max(max_abs_diff(&free_vel(&a), &free_vel(&b)))
            .max(max_abs_diff(&free_accel(&a), &free_accel(&b)))
            .max(max_abs_diff(&a.reactions(), &b.reactions()));
        println!("{name}: run(1)×{steps} vs run({steps}) max diff = {d:.3e}");
        assert!(
            d == 0.0,
            "{name}: run(1) loop must match run(n) bitwise, got {d:.3e}"
        );
        assert_eq!(a.time, b.time);

        // dt 变化：继续 2 步 dt=0.005（新 analysis）+ t=0 重开 1 步
        let mut c = mk();
        c.run_transient_integrator(SolverKind::BandGeneral, 2, 0.02, *integ, newton())
            .unwrap();
        let a2 = c
            .run_transient_integrator(SolverKind::BandGeneral, 2, 0.01, *integ, newton())
            .unwrap();
        assert!((c.time - 0.06).abs() < 1e-12);
        assert_eq!(a2.steps, 2);
        assert!(free_disp(&c).iter().all(|v| v.is_finite()));
        c.set_time(0.0).unwrap();
        let a3 = c
            .run_transient_integrator(SolverKind::BandGeneral, 1, 0.02, *integ, newton())
            .unwrap();
        assert_eq!(a3.steps, 1);
        assert!((c.time - 0.02).abs() < 1e-12);
        assert!(free_disp(&c).iter().all(|v| v.is_finite()));
    }
}

// ---------------------------------------------------------------------------
// 5. 首步 a_0（GA，v0≠0）含模态阻尼 + 反力含 C v
// ---------------------------------------------------------------------------

#[test]
fn modal_damping_ga_first_step_a0_and_reactions_include_damping() {
    let (omega, phi) = chain2_analytic();
    let zeta = [0.05, 0.02];
    let k = [[2.0 * K_SPRING, -K_SPRING], [-K_SPRING, K_SPRING]];
    let c_modal = chain2_c_modal(&omega, &phi, &zeta);
    let (alpha_m, beta_k) = rayleigh_for(&omega, &zeta);
    let dt = 0.01;
    let ga = ga_rho(0.8);
    // 初始：u = 0、v = [0.3, −0.2]（v0 ≠ 0 → 首步 a0 = M⁻¹(P0 − C v0 − f_int(u0)) 含 C v0）
    let u0 = [0.0, 0.0];
    let v0 = [0.3, -0.2];
    let p0 = [0.2, -0.1]; // 恒载 P(t) = p0（P0 = P1 = p0）
    let mut m = build_chain2();
    let pat = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(pat, 2, vec![p0[0], 0.0]).unwrap();
    m.nodal_load(pat, 3, vec![p0[1], 0.0]).unwrap();
    set_free_state(&mut m, u0, v0, [0.0, 0.0]);
    m.set_modal_damping(&[(0, zeta[0]), (1, zeta[1])]).unwrap();
    m.run_transient_integrator(
        SolverKind::BandGeneral,
        1,
        dt,
        TransientIntegrator::GeneralizedAlpha(ga),
        Algorithm::Linear,
    )
    .unwrap();
    // 独立参考：a0 = P0 − C v0（M = I，f_int(0) = 0）
    let cv0 = mat2_mul(&c_modal, &v0);
    let a0 = [p0[0] - cv0[0], p0[1] - cv0[1]];
    println!(
        "GA 首步 a0 = [{:.9}, {:.9}]（含 C v0 = [{:.6e}, {:.6e}]）",
        a0[0], a0[1], cv0[0], cv0[1]
    );
    let (un, vn, an) = ga_ref_step_2dof(&ga, &u0, &v0, &a0, dt, &k, &c_modal, &p0, &p0);
    let du = max_abs_diff(&free_disp(&m), &un);
    let dv = max_abs_diff(&free_vel(&m), &vn);
    let da = max_abs_diff(&free_accel(&m), &an);
    println!(
        "GA 首步 vs 独立参考（含 C v0 于 a0）：|Δu| = {du:.3e}, |Δv| = {dv:.3e}, |Δa| = {da:.3e}"
    );
    assert!(
        du < 1e-12 && dv < 1e-12 && da < 1e-12,
        "GA first step mismatch: {du:.3e}/{dv:.3e}/{da:.3e}"
    );

    // 若 a0 不含 C v0（u0=0 → a0=P0）：首步 a1 明显不同 → 证明 a0 里的阻尼项真实生效
    let a0_nodamp = p0;
    let (_, _, an2) = ga_ref_step_2dof(&ga, &u0, &v0, &a0_nodamp, dt, &k, &c_modal, &p0, &p0);
    let diff_a0 = max_abs_diff(&an, &an2);
    println!("首步 a0 含/不含 C v0 的 a1 差 = {diff_a0:.3e}（模型 a1 与含阻尼参考差 {da:.3e}）");
    assert!(
        diff_a0 > 1e-2,
        "a0 damping term must matter, diff {diff_a0:.3e}"
    );

    // 等价 Rayleigh GA 首步（v0≠0）一致 ≤1e-9
    let mut r = build_chain2();
    let pat_r = r.plain_pattern_with(Box::new(Constant::new(1.0)));
    r.nodal_load(pat_r, 2, vec![p0[0], 0.0]).unwrap();
    r.nodal_load(pat_r, 3, vec![p0[1], 0.0]).unwrap();
    set_free_state(&mut r, u0, v0, [0.0, 0.0]);
    r.set_rayleigh_full(alpha_m, beta_k, 0.0, 0.0).unwrap();
    r.run_transient_integrator(
        SolverKind::BandGeneral,
        1,
        dt,
        TransientIntegrator::GeneralizedAlpha(ga),
        Algorithm::Linear,
    )
    .unwrap();
    let draw = max_abs_diff(&free_disp(&m), &free_disp(&r))
        .max(max_abs_diff(&free_vel(&m), &free_vel(&r)))
        .max(max_abs_diff(&free_accel(&m), &free_accel(&r)));
    println!("GA 首步 modal vs 等价 Rayleigh max diff = {draw:.3e}");
    assert!(draw <= 1e-9, "GA first step modal vs Rayleigh {draw:.3e}");

    // ---- 反力含 C v：自由振动 2-DOF（无外力）每一步自由 dof 反力 = K u + M a + C v − P ≈ 0，
    // 且与解析 C 独立重算一致；|C v| 不可忽略（若漏掉则残差明显）
    let zeta2 = [0.06, 0.02];
    let c2 = chain2_c_modal(&omega, &phi, &zeta2);
    let mut f = build_chain2();
    let lam0 = omega[0] * omega[0];
    set_free_state(
        &mut f,
        [phi[0][0], phi[0][1]],
        [0.0, 0.0],
        [-lam0 * phi[0][0], -lam0 * phi[0][1]],
    );
    f.set_modal_damping(&[(0, zeta2[0]), (1, zeta2[1])])
        .unwrap();
    let mut max_res = 0.0f64;
    let mut max_cv = 0.0f64;
    for _ in 0..40 {
        f.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.002,
            TransientIntegrator::Newmark(Newmark::default()),
            newton(),
        )
        .unwrap();
        let u = free_disp(&f);
        let v = free_vel(&f);
        let a = free_accel(&f);
        let ku = mat2_mul(&k, &u);
        let cv = mat2_mul(&c2, &v);
        let res = [ku[0] + a[0] + cv[0], ku[1] + a[1] + cv[1]];
        // 模型反力（全 dof 6 个；自由 dof 反力索引 2、4）
        let r_all = f.reactions();
        let r_free = [r_all[2], r_all[4]];
        max_res = max_res.max(max_abs_diff(&res, &r_free));
        max_cv = max_cv.max(cv[0].abs().max(cv[1].abs()));
    }
    println!("反力：max|R_free − (Ku+Ma+Cv)| = {max_res:.3e}, max|C v| = {max_cv:.6e}");
    assert!(
        max_res < 1e-8,
        "free-dof reaction equilibrium residual {max_res:.3e}"
    );
    assert!(
        max_cv > 1e-3,
        "C v must be significant in reaction test ({max_cv:.3e})"
    );
    // 固定端反力：节点 1 ux 反力 = f_int − P（自由振动无外载）≠ 0（惯性力传入基础）
    let r_all = f.reactions();
    println!(
        "末步固定端反力 R[0] = {:.6e}, 自由 dof R[2] = {:.3e}, R[4] = {:.3e}",
        r_all[0], r_all[2], r_all[4]
    );
    assert!(r_all[0].abs() > 1e-3);
}

// ---------------------------------------------------------------------------
// 6. 互斥切换 / clear_modal_damping / 只读视图
// ---------------------------------------------------------------------------

#[test]
fn modal_damping_mutual_exclusion_clear_and_query() {
    let mut m = build_chain2();
    assert!(m.modal_damping().is_none());
    m.set_rayleigh_full(0.1, 0.02, 0.03, 0.04).unwrap();
    m.rayleigh_k0 = Some(vec![(0, 0, 1.0)]);
    m.rayleigh_kc = Some(vec![(0, 0, 2.0)]);
    // 设置模态阻尼 → 清空 Rayleigh 4 项与 K0/Kc 缓存
    m.set_modal_damping(&[(0, 0.05), (1, 0.02)]).unwrap();
    assert_eq!(m.rayleigh, Rayleigh::default());
    assert!(m.rayleigh_k0.is_none() && m.rayleigh_kc.is_none());
    let md: &ModalDamping = m.modal_damping().unwrap();
    assert_eq!(md.mode_indices, vec![0, 1]);
    assert_eq!(md.zetas, vec![0.05, 0.02]);
    assert_eq!(md.mode_shapes.len(), 2);
    assert_eq!(md.mode_shapes[0].len(), 2);
    // C_modal 三元组：对称、非零、仅自由 dof 行/列（全局 dof 2、4）
    assert!(!md.c_trip.is_empty());
    for &(i, j, v) in &md.c_trip {
        assert!(v.is_finite());
        assert!(i == 2 || i == 4, "row {i} must be a free dof");
        assert!(j == 2 || j == 4, "col {j} must be a free dof");
    }
    let dense = |md: &ModalDamping| {
        let mut c = vec![vec![0.0f64; 6]; 6];
        for &(i, j, v) in &md.c_trip {
            c[i][j] += v;
        }
        c
    };
    let c = dense(md);
    for a in 0..6 {
        for b in 0..6 {
            assert_eq!(c[a][b], c[b][a], "C_modal not symmetric at ({a},{b})");
        }
    }
    // 与解析 C_modal 对照：M = I，全 dof 索引映射 [2,4] → [0,1]
    let (omega, phi) = chain2_analytic();
    let c_an = chain2_c_modal(&omega, &phi, &[0.05, 0.02]);
    for a in 0..2 {
        for b in 0..2 {
            let d = (c[2 + 2 * a][2 + 2 * b] - c_an[a][b]).abs();
            assert!(d < 1e-10, "C_modal[{a},{b}] diff {d:.3e}");
        }
    }
    // matvec 与稠密一致
    let x = [0.1, 0.0, 0.3, 0.0, -0.2, 0.0];
    let y = md.matvec(6, &x);
    for g in 0..6 {
        let want: f64 = (0..6).map(|h| c[g][h] * x[h]).sum();
        assert!((y[g] - want).abs() < 1e-14);
    }

    // 再设置 Rayleigh（2 参数 / 4 参数）→ 清空模态阻尼
    m.set_rayleigh(0.2, 0.01).unwrap();
    assert!(m.modal_damping().is_none());
    assert_eq!(
        m.rayleigh,
        Rayleigh {
            alpha_m: 0.2,
            beta_k: 0.01,
            beta_k_init: 0.0,
            beta_k_comm: 0.0
        }
    );
    m.set_modal_damping(&[(1, 0.03)]).unwrap();
    assert!(m.modal_damping().is_some());
    assert_eq!(m.rayleigh, Rayleigh::default());
    m.set_rayleigh_full(0.05, 0.0, 0.01, 0.02).unwrap();
    assert!(m.modal_damping().is_none());
    assert_eq!(m.rayleigh.beta_k_init, 0.01);

    // clear_modal_damping：回到无阻尼
    m.set_modal_damping(&[(0, 0.05)]).unwrap();
    m.clear_modal_damping();
    assert!(m.modal_damping().is_none());
    assert_eq!(m.rayleigh, Rayleigh::default());
    // 重复 clear 无副作用
    m.clear_modal_damping();
    assert!(m.modal_damping().is_none());
    // ζ = 0 允许（零算子）；mode 只需 < n_free（2-DOF 链：mode 0 或 1）
    m.set_modal_damping(&[(1, 0.0)]).unwrap();
    let md0 = m.modal_damping().unwrap();
    assert!(md0.c_trip.is_empty(), "ζ=0 → zero operator");
    assert_eq!(md0.mode_indices, vec![1]);
    m.set_modal_damping(&[(1, 0.99)]).unwrap();
    assert!(m.modal_damping().is_some());
}

// ---------------------------------------------------------------------------
// 7. 校验 / 错误路径
// ---------------------------------------------------------------------------

#[test]
fn modal_damping_validation_and_error_paths() {
    let mut m = build_chain2();
    // ratios 非空 / 重复 mode / ζ 范围 / 非有限
    for bad in [
        &[][..],
        &[(0, 0.05), (0, 0.02)][..],
        &[(0, -0.01)][..],
        &[(0, 1.0)][..],
        &[(1, 1.5)][..],
    ] {
        let e = m.set_modal_damping(bad).unwrap_err();
        assert_eq!(e.code(), "badArgs", "{bad:?}: {e}");
    }
    for bad in [
        &[(0, f64::NAN)][..],
        &[(0, f64::INFINITY)][..],
        &[(0, f64::NEG_INFINITY)][..],
    ] {
        let e = m.set_modal_damping(bad).unwrap_err();
        assert_eq!(e.code(), "nonFinite", "{bad:?}: {e}");
    }
    // mode 越界（n_free = 2）
    let e = m.set_modal_damping(&[(2, 0.05)]).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("out of range"), "{e}");
    // 失败不改变既有状态（Rayleigh / 原 modal 保持）
    m.set_rayleigh(0.3, 0.0).unwrap();
    assert!(m.set_modal_damping(&[(5, 0.05)]).is_err());
    assert!(m.modal_damping().is_none());
    assert_eq!(m.rayleigh.alpha_m, 0.3);

    // 无自由 dof（全固定）
    let mut fixed = Session::new(2, 2).unwrap();
    fixed.add_node(1, &[0.0, 0.0]).unwrap();
    fixed.fix_node(1, &[0, 1]).unwrap();
    let e = fixed.set_modal_damping(&[(0, 0.05)]).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("no free dofs"), "{e}");

    // 机构 / 未约束刚体模态：K 奇异 → badArgs「not positive definite」
    let mut mech = Session::new(2, 2).unwrap();
    mech.add_node(1, &[0.0, 0.0]).unwrap();
    mech.add_node(2, &[1.0, 0.0]).unwrap();
    mech.set_node_mass(2, &[1.0, 0.0]).unwrap();
    mech.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let e = mech.set_modal_damping(&[(0, 0.05)]).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("not positive definite"), "{e}");

    // 无质量（M = 0）→ badArgs「mass matrix is zero」
    let mut nm = Session::new(2, 2).unwrap();
    nm.add_node(1, &[0.0, 0.0]).unwrap();
    nm.add_node(2, &[1.0, 0.0]).unwrap();
    nm.fix_node(1, &[0, 1]).unwrap();
    nm.fix_node(2, &[1]).unwrap();
    nm.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let e = nm.set_modal_damping(&[(0, 0.05)]).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("mass matrix is zero"), "{e}");

    // 软化后切线 K 非正定（Concrete01 越过峰值）→ badArgs「not positive definite」
    let mut ms = Session::new(2, 2).unwrap();
    ms.add_node(1, &[0.0, 0.0]).unwrap();
    ms.add_node(2, &[10.0, 0.0]).unwrap();
    ms.fix_node(1, &[0, 1]).unwrap();
    ms.fix_node(2, &[1]).unwrap();
    ms.set_node_mass(2, &[1.0, 0.0]).unwrap();
    ms.add_truss(
        1,
        2,
        2.0,
        Box::new(Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap()),
    )
    .unwrap();
    let p = ms.plain_pattern();
    ms.nodal_load(p, 2, vec![-1.0, 0.0]).unwrap();
    ms.run_with(
        SolverKind::BandGeneral,
        7,
        feajs_api::Integrator::ArcLength { step: 0.003 },
        Algorithm::NewtonRaphson {
            tol: 1e-10,
            max_iter: 40,
        },
    )
    .unwrap();
    let e = ms.set_modal_damping(&[(0, 0.05)]).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("not positive definite"), "{e}");

    // rigidDiaphragm → unimplemented
    let mut md = Session::new(3, 6).unwrap();
    md.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    md.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
    md.add_node(3, &[0.0, 0.0, 1.0]).unwrap();
    md.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    md.set_node_mass(2, &[1.0, 1.0, 1.0, 0.0, 0.0, 0.0])
        .unwrap();
    md.rigid_diaphragm(2, 2, &[3]).unwrap();
    let e = md.set_modal_damping(&[(0, 0.05)]).unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert!(e.to_string().contains("rigidDiaphragm"), "{e}");
}

// ---------------------------------------------------------------------------
// 8. ExplicitDifference 拒绝（run(0) / run(1)）
// ---------------------------------------------------------------------------

#[test]
fn explicit_difference_rejects_modal_damping() {
    let mut m = build_chain2();
    set_free_state(&mut m, [0.1, 0.0], [0.0, 0.0], [0.0, 0.0]);
    m.set_modal_damping(&[(0, 0.05)]).unwrap();
    // run(0) 也校验 → badArgs
    let e = expect_err_code(
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            0,
            0.01,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            Algorithm::Linear,
        ),
        "badArgs",
    );
    assert!(
        e.contains("ExplicitDifference does not support modal damping"),
        "{e}"
    );
    assert_eq!(m.time, 0.0);
    let e = expect_err_code(
        m.run_transient_integrator(
            SolverKind::BandGeneral,
            2,
            0.01,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            Algorithm::Linear,
        ),
        "badArgs",
    );
    assert!(
        e.contains("ExplicitDifference does not support modal damping"),
        "{e}"
    );
    assert_eq!(m.time, 0.0);
    assert_eq!(free_disp(&m), [0.1, 0.0]);
    // 模态阻尼仍保留（未因失败被清）
    assert!(m.modal_damping().is_some());
    // 显式 + 解耦 Rayleigh（set_rayleigh 清 modal）可恢复使用
    m.set_rayleigh(0.1, 0.0).unwrap();
    assert!(m.modal_damping().is_none());
    let s = m
        .run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.01,
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            Algorithm::Linear,
        )
        .unwrap();
    assert_eq!(s.steps, 1);
    assert!((m.time - 0.01).abs() < 1e-12);
}

// ---------------------------------------------------------------------------
// 9. 快照拒绝（modal damping 生效时）与清除后恢复；模型只读
// ---------------------------------------------------------------------------

#[test]
fn snapshot_rejected_while_modal_active_and_model_read_only() {
    let mut m = build_chain2();
    // 冷启动（Truss length/dir 尚未更新）
    let json_before = m.to_json_string().unwrap();
    let v: serde_json::Value = serde_json::from_str(&json_before).unwrap();
    assert_eq!(v["elements"][0]["state"]["length"], 0.0);
    // set_modal_damping 本身只读：失败/清除后 toJSON 与之前逐位一致；eigen 前后也不变
    let eig_before = m.eigen(2).unwrap();
    m.set_modal_damping(&[(0, 0.05), (1, 0.02)]).unwrap();
    let eig_after = m.eigen(2).unwrap();
    assert_eq!(eig_before.eigenvalues, eig_after.eigenvalues);
    for i in 0..2 {
        assert_eq!(eig_before.eigenvectors[i], eig_after.eigenvectors[i]);
    }
    // 快照拒绝：toJSON / toBinary / saveBinary → unimplemented（消息含 modal damping）
    let e = m.to_json_value().unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert!(e.to_string().contains("modal damping"), "{e}");
    let e = m.to_json_string().unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert!(e.to_string().contains("modal damping"), "{e}");
    let e = m.to_binary().unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert!(e.to_string().contains("modal damping"), "{e}");
    let tmp = std::env::temp_dir().join("feajs_m7_08_modal_snap.bin");
    let _ = std::fs::remove_file(&tmp);
    let e = m.save_binary(&tmp).unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert!(e.to_string().contains("modal damping"), "{e}");
    assert!(
        !tmp.exists(),
        "save_binary must not create a file when rejected"
    );

    // eigen / responseSpectrum 仍可用；时程可跑（快照被拒不影响求解）
    let s = m
        .run_transient_integrator(
            SolverKind::BandGeneral,
            2,
            0.01,
            TransientIntegrator::Newmark(Newmark::default()),
            Algorithm::Linear,
        )
        .unwrap();
    assert_eq!(s.steps, 2);

    // 清除后快照恢复正常；与设置前的 JSON 逐位一致（set/clear 不污染模型）
    m.set_time(0.0).unwrap();
    // 先撤销上面的两步行（回到初始状态）：用新会话验证 set+clear 不污染模型
    let mut c = build_chain2();
    let j0 = c.to_json_string().unwrap();
    c.set_modal_damping(&[(0, 0.05), (1, 0.02)]).unwrap();
    assert!(c.to_json_string().is_err());
    c.clear_modal_damping();
    assert_eq!(
        c.to_json_string().unwrap(),
        j0,
        "set+clear modalDamping must leave toJSON bitwise"
    );
    // 清除后 to_binary 可用并往返
    let bin = c.to_binary().unwrap();
    let back = Session::from_binary(&bin).unwrap();
    assert_eq!(back.to_json_string().unwrap(), j0);
    // 清除后默认阻尼：rayleigh 默认 0
    assert_eq!(c.rayleigh, Rayleigh::default());
    // 失败路径不污染：set_modal_damping 校验失败后 toJSON 仍逐位一致
    let mut f = build_chain2();
    let jf = f.to_json_string().unwrap();
    assert!(f.set_modal_damping(&[(0, 1.5)]).is_err());
    assert_eq!(f.to_json_string().unwrap(), jf);
}

// ---------------------------------------------------------------------------
// 10. 六种 solver 种类均可用
// ---------------------------------------------------------------------------

#[test]
fn modal_damping_works_with_all_solver_kinds() {
    let dt = 0.01;
    let steps = 10usize;
    let integs: Vec<(&str, TransientIntegrator)> = vec![
        ("Newmark", TransientIntegrator::Newmark(Newmark::default())),
        ("HHT", TransientIntegrator::Hht(Hht::new(0.9).unwrap())),
        ("TRBDF2", TransientIntegrator::Trbdf2(Trbdf2)),
        ("GA", TransientIntegrator::GeneralizedAlpha(ga_rho(0.8))),
    ];
    let solvers = [
        ("bandGeneral", SolverKind::BandGeneral),
        ("bandSPD", SolverKind::BandSpd),
        ("fullGeneral", SolverKind::FullGeneral),
        ("profileSPD", SolverKind::ProfileSpd),
        ("sparseGeneral", SolverKind::SparseGeneral),
        ("sparseSYM", SolverKind::SparseSym),
    ];
    for (iname, integ) in &integs {
        let mut reference: Option<([f64; 2], [f64; 2])> = None;
        for (sname, solver) in &solvers {
            let mut m = build_chain2();
            set_free_state(&mut m, [0.2, -0.1], [0.05, 0.02], [0.0, 0.0]);
            m.set_modal_damping(&[(0, 0.05), (1, 0.02)]).unwrap();
            m.run_transient_integrator(*solver, steps, dt, *integ, newton())
                .unwrap();
            let state = (free_disp(&m), free_vel(&m));
            assert!(state.0.iter().chain(state.1.iter()).all(|v| v.is_finite()));
            match &reference {
                None => reference = Some(state),
                Some(r) => {
                    let d = max_abs_diff(&r.0, &state.0).max(max_abs_diff(&r.1, &state.1));
                    println!("{iname} solver {sname}: max diff vs bandGeneral = {d:.3e}");
                    assert!(d < 1e-9, "{iname}/{sname}: solver diff {d:.3e}");
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 11. 非线性：回滚 / 续算；模态基绑定调用时刻切线
// ---------------------------------------------------------------------------

/// 1-DOF Steel01 硬化杆（E=100, Fy=1, b=0.1, A=1, L=1, m=1）：弹性 ω=10；屈服后切线 bE=10 → ω=√10。
fn build_steel_sdof() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Steel01::new(1.0, 100.0, 0.1).unwrap()))
        .unwrap();
    m
}

#[test]
fn modal_damping_nonlinear_rollback_resume_and_tangent_at_call_time() {
    use feajs_api::Integrator;
    // 模态基绑定调用时刻切线：弹性 ω=10 → 屈服后切线 bE=10 → ω=√10
    let mut m = build_steel_sdof();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m.set_modal_damping(&[(0, 0.05)]).unwrap();
    let w_el = m.modal_damping().unwrap().omegas[0];
    assert!((w_el - 10.0).abs() < 1e-9, "elastic ω = {w_el}");
    // 推到屈服后：t = 1.5（u = 0.06，切线 bE = 10）
    let st = m
        .run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::LoadControl { step: 1.5 },
            Algorithm::NewtonRaphson {
                tol: 1e-12,
                max_iter: 30,
            },
        )
        .unwrap();
    assert!((st.time - 1.5).abs() < 1e-12);
    let u = m.node_disp(2).unwrap()[0];
    assert!((u - 0.06).abs() < 1e-9, "post-yield u = {u}");
    // 既往 modal damping 不自动更新（仍为调用时刻 ω=10）
    assert_eq!(m.modal_damping().unwrap().omegas[0], w_el);
    // 重新调用 set_modal_damping → 用当前切线，ω = √10
    m.set_modal_damping(&[(0, 0.05)]).unwrap();
    let w_y = m.modal_damping().unwrap().omegas[0];
    println!(
        "modal basis follows tangent at call time: elastic ω = {w_el:.9} → post-yield ω = {w_y:.9}"
    );
    assert!((w_y - 10.0f64.sqrt()).abs() < 1e-8, "post-yield ω = {w_y}");

    // 回滚：1-DOF Steel01 弹性段（ω=10）+ 模态阻尼，恒载 P=2 首步用 max_iter=1 → convergence 并回滚
    let mut r = build_steel_sdof();
    let pr = r.plain_pattern_with(Box::new(feajs_api::Constant::new(1.0)));
    r.nodal_load(pr, 2, vec![2.0, 0.0]).unwrap();
    r.set_modal_damping(&[(0, 0.05)]).unwrap();
    let before_disp = r.node_disp(2).unwrap();
    let before_reac = r.reactions();
    let e = expect_err_code(
        r.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.01,
            TransientIntegrator::Newmark(Newmark::default()),
            Algorithm::NewtonRaphson {
                tol: 1e-12,
                max_iter: 1,
            },
        ),
        "convergence",
    );
    println!("rollback error: {e}");
    assert_eq!(r.time, 0.0);
    assert_eq!(r.node_disp(2).unwrap(), before_disp);
    assert_eq!(r.node_vel(2).unwrap(), vec![0.0, 0.0]);
    assert_eq!(r.reactions(), before_reac);
    assert!(r.modal_damping().is_some());
    // 续算成功（非线性 + 模态阻尼）
    let s = r
        .run_transient_integrator(
            SolverKind::BandGeneral,
            3,
            0.01,
            TransientIntegrator::Newmark(Newmark::default()),
            newton(),
        )
        .unwrap();
    assert_eq!(s.steps, 3);
    assert!(
        s.iterations.iter().all(|&i| (1..=10).contains(&i)),
        "{:?}",
        s.iterations
    );
    assert!(r.node_disp(2).unwrap()[0] > 1e-4);
    // 1-DOF 下与等价 Rayleigh（alphaM = 2ζω）响应一致（线性小步范围内）：用弹性小荷载重新对比
    let zeta = 0.05f64;
    let alpha_m = 2.0 * zeta * 10.0;
    let mk = |ray: bool| {
        let mut x = build_steel_sdof();
        let pp = x.plain_pattern_with(Box::new(feajs_api::Constant::new(1.0)));
        x.nodal_load(pp, 2, vec![0.02, 0.0]).unwrap();
        if ray {
            x.set_rayleigh(alpha_m, 0.0).unwrap();
        } else {
            x.set_modal_damping(&[(0, zeta)]).unwrap();
        }
        x
    };
    let mut a = mk(false);
    let mut b = mk(true);
    let mut max_d = 0.0f64;
    for _ in 0..30 {
        a.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.005,
            TransientIntegrator::Newmark(Newmark::default()),
            newton(),
        )
        .unwrap();
        b.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            0.005,
            TransientIntegrator::Newmark(Newmark::default()),
            newton(),
        )
        .unwrap();
        max_d = max_d.max((a.node_disp(2).unwrap()[0] - b.node_disp(2).unwrap()[0]).abs());
    }
    println!("1-DOF nonlinear (small load) modal vs Rayleigh(αM=2ζω) max|Δu| = {max_d:.3e}");
    assert!(max_d < 1e-9, "1-DOF modal vs Rayleigh diff {max_d:.3e}");
    // 快照在 modal 状态下仍被拒（非线性模型也一样）
    let e = r.to_json_string().unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert!(e.to_string().contains("modal damping"), "{e}");
}

// ---------------------------------------------------------------------------
// 12. 悬臂梁（一致质量，含转动 dof）：四积分器 + 与 Rayleigh 等价
// ---------------------------------------------------------------------------

fn build_cantilever_modal() -> Session {
    // 4×ElasticBeamColumn2D（L=10, E=1000, A=1, I=0.01, rho=1, consistent）→ 自由 dof 12
    let mut m = Session::new(2, 3).unwrap();
    let n_el = 4usize;
    for k in 0..=n_el {
        m.add_node(k as i32 + 1, &[10.0 * k as f64 / n_el as f64, 0.0])
            .unwrap();
    }
    m.fix_node(1, &[0, 1, 2]).unwrap();
    for k in 1..=n_el {
        m.add_beam2d_with_mass(k as i32, k as i32 + 1, 1.0, 1000.0, 0.01, false, 1.0, true)
            .unwrap();
    }
    m
}

#[test]
fn modal_damping_cantilever_beam_consistent_mass() {
    let mut m = build_cantilever_modal();
    let eig = m.eigen(3).unwrap();
    println!(
        "cantilever eigen ω = [{:.6e}, {:.6e}, {:.6e}]",
        eig.frequencies[0], eig.frequencies[1], eig.frequencies[2]
    );
    let zeta = [0.02, 0.03];
    m.set_modal_damping(&[(0, zeta[0]), (1, zeta[1])]).unwrap();
    let md = m.modal_damping().unwrap();
    assert_eq!(md.num_free, 12);
    for i in 0..2 {
        assert!((md.omegas[i] - eig.frequencies[i]).abs() < 1e-10);
    }
    // 初始位移 = 模态 1 形状（全 dof 向量，节点 2..5 的 3 dof；一致初始加速度 a0 = −ω1² φ1、v0 = 0）
    let phi1 = &eig.eigenvectors[0];
    let w1 = eig.frequencies[0];
    let dt = 0.1; // 周期约 56.5 s（ω1≈0.111）；dt 远小于 T
    let mut m2 = build_cantilever_modal();
    {
        let order2 = m2.domain.node_order();
        for (i, tag) in order2.iter().enumerate().skip(1) {
            let n = m2.domain.node_mut(*tag).unwrap();
            for d in 0..3 {
                let g = i * 3 + d;
                n.disp[d] = phi1[g];
                n.disp_commit[d] = phi1[g];
                n.vel[d] = 0.0;
                n.vel_commit[d] = 0.0;
                n.accel[d] = -w1 * w1 * phi1[g];
                n.accel_commit[d] = -w1 * w1 * phi1[g];
            }
        }
    }
    m2.set_modal_damping(&[(0, zeta[0]), (1, zeta[1])]).unwrap();
    let steps = 300usize; // t = 30 s
    let mut max_err = 0.0f64;
    for _ in 0..steps {
        m2.run_transient_integrator(
            SolverKind::BandGeneral,
            1,
            dt,
            TransientIntegrator::GeneralizedAlpha(ga_rho(0.8)),
            newton(),
        )
        .unwrap();
        let t = m2.time;
        let wd = w1 * (1.0 - zeta[0] * zeta[0]).sqrt();
        let env = (-zeta[0] * w1 * t).exp();
        let scale = env * ((wd * t).cos() + (zeta[0] * w1 / wd) * (wd * t).sin());
        let order2 = m2.domain.node_order();
        for (i, tag) in order2.iter().enumerate().skip(1) {
            let n = m2.domain.node(*tag).unwrap();
            for d in 0..3 {
                let g = i * 3 + d;
                let ex = phi1[g] * scale;
                max_err = max_err.max((n.disp[d] - ex).abs());
            }
        }
    }
    println!(
        "cantilever modal damping (GA rhoInf=0.8, dt={dt}, t=30): max|u−φ1·decay| = {max_err:.3e}, |u_tip(T)| = {:.3e}",
        m2.node_disp(5).unwrap()[0]
    );
    assert!(max_err < 5e-3, "cantilever analytic error {max_err:.3e}");
    assert!(m2.node_disp(5).unwrap()[0].abs() < 0.05);

    // 等价 Rayleigh 三积分器（梁 + GA/Newmark/HHT/TRBDF2）：与 modal 一致 ≤1e-9
    let (alpha_m, beta_k) = rayleigh_for(&[w1, eig.frequencies[1]], &zeta);
    let integrators: Vec<(&str, TransientIntegrator)> = vec![
        ("Newmark", TransientIntegrator::Newmark(Newmark::default())),
        ("HHT", TransientIntegrator::Hht(Hht::new(0.9).unwrap())),
        ("TRBDF2", TransientIntegrator::Trbdf2(Trbdf2)),
        ("GA", TransientIntegrator::GeneralizedAlpha(ga_rho(0.8))),
    ];
    for (name, integ) in &integrators {
        let build = |is_ray: bool| {
            let mut x = build_cantilever_modal();
            let o = x.domain.node_order();
            for (i, tag) in o.iter().enumerate().skip(1) {
                let n = x.domain.node_mut(*tag).unwrap();
                for d in 0..3 {
                    let g = i * 3 + d;
                    n.disp[d] = 0.2 * phi1[g];
                    n.disp_commit[d] = 0.2 * phi1[g];
                }
            }
            if is_ray {
                x.set_rayleigh_full(alpha_m, beta_k, 0.0, 0.0).unwrap();
            } else {
                x.set_modal_damping(&[(0, zeta[0]), (1, zeta[1])]).unwrap();
            }
            x
        };
        let mut a = build(false);
        let mut b = build(true);
        let mut max_d = 0.0f64;
        for _ in 0..20 {
            a.run_transient_integrator(SolverKind::BandGeneral, 1, 0.05, *integ, newton())
                .unwrap();
            b.run_transient_integrator(SolverKind::BandGeneral, 1, 0.05, *integ, newton())
                .unwrap();
            // 固定 dof（0..3）反力口径不同（Rayleigh βK·K v 全 dof 行非零，模态 C 固定 dof 行为 0）→ 只比自由 dof
            max_d = max_d.max(max_abs_diff(&a.reactions()[3..], &b.reactions()[3..]));
            for tag in 2..=5 {
                max_d = max_d.max(max_abs_diff(
                    &a.node_disp(tag).unwrap(),
                    &b.node_disp(tag).unwrap(),
                ));
                max_d = max_d.max(max_abs_diff(
                    &a.node_vel(tag).unwrap(),
                    &b.node_vel(tag).unwrap(),
                ));
            }
        }
        println!("cantilever {name}: modal vs Rayleigh max diff = {max_d:.3e}");
        assert!(max_d <= 1e-9, "cantilever {name}: diff {max_d:.3e}");
    }
}

// ---------------------------------------------------------------------------
// 13. 模态阻尼对 GA 加权外载/阻尼权重（恒载 + 变载）与 Rayleigh 等价的附加核对
// ---------------------------------------------------------------------------

#[test]
fn modal_damping_weighted_load_and_hht_alpha_weights() {
    let (omega, phi) = chain2_analytic();
    let zeta = [0.05, 0.02];
    let (alpha_m, beta_k) = rayleigh_for(&omega, &zeta);
    let _ = phi;
    // Path 折线外载（GA/HHT 加权外载 + 加权速度）
    let mut a = build_chain2();
    {
        let p = a.plain_pattern_with(Box::new(
            feajs_core::Path::new(0.01, vec![0.0, 1.0, 2.0, 1.0, 0.0], 1.0, 0.0, false).unwrap(),
        ));
        a.nodal_load(p, 3, vec![1.0, 0.0]).unwrap();
    }
    set_free_state(&mut a, [0.05, 0.1], [0.02, -0.01], [0.0, 0.0]);
    a.set_modal_damping(&[(0, zeta[0]), (1, zeta[1])]).unwrap();
    let mut b = build_chain2();
    {
        let p = b.plain_pattern_with(Box::new(
            feajs_core::Path::new(0.01, vec![0.0, 1.0, 2.0, 1.0, 0.0], 1.0, 0.0, false).unwrap(),
        ));
        b.nodal_load(p, 3, vec![1.0, 0.0]).unwrap();
    }
    set_free_state(&mut b, [0.05, 0.1], [0.02, -0.01], [0.0, 0.0]);
    b.set_rayleigh_full(alpha_m, beta_k, 0.0, 0.0).unwrap();
    let integrators: Vec<(&str, TransientIntegrator)> = vec![
        ("HHT", TransientIntegrator::Hht(Hht::new(0.8).unwrap())),
        (
            "GA(rhoInf=0.5)",
            TransientIntegrator::GeneralizedAlpha(ga_rho(0.5)),
        ),
    ];
    for (name, integ) in &integrators {
        let mut max_d = 0.0f64;
        for _ in 0..40 {
            a.run_transient_integrator(SolverKind::BandGeneral, 1, 0.01, *integ, newton())
                .unwrap();
            b.run_transient_integrator(SolverKind::BandGeneral, 1, 0.01, *integ, newton())
                .unwrap();
            max_d = max_d
                .max(max_abs_diff(&free_disp(&a), &free_disp(&b)))
                .max(max_abs_diff(&free_vel(&a), &free_vel(&b)))
                .max(max_abs_diff(&free_accel(&a), &free_accel(&b)));
        }
        println!("Path load + modal vs Rayleigh ({name}): max diff = {max_d:.3e}");
        assert!(max_d <= 1e-9, "{name}: weighted path load diff {max_d:.3e}");
    }
}

// M7-08 审查修订（Major）：`mode = usize::MAX` 在 `max_mode + 1` 前先判越界 → `badArgs` 而非溢出 panic；
// 失败不改动既有 modal/rayleigh 状态。
#[test]
fn modal_damping_usize_max_mode_is_bad_args_without_overflow() {
    let mut m = build_chain2();
    let msg = match m.set_modal_damping(&[(usize::MAX, 0.05)]) {
        Ok(_) => panic!("expected badArgs for usize::MAX mode"),
        Err(e) => {
            assert_eq!(e.code(), "badArgs", "unexpected error: {e}");
            e.to_string()
        }
    };
    assert!(msg.contains("out of range"), "message: {msg}");
    assert!(m.modal_damping().is_none());
    assert_eq!(m.rayleigh.alpha_m, 0.0);
    // 既有模态阻尼在失败后保持不变
    m.set_modal_damping(&[(0, 0.05)]).unwrap();
    let omega_before = m.modal_damping().unwrap().omegas.clone();
    let _ = m
        .set_modal_damping(&[(1, 0.02), (usize::MAX, 0.03)])
        .unwrap_err();
    let md = m
        .modal_damping()
        .expect("previous modal damping must be kept");
    assert_eq!(md.omegas, omega_before);
    assert_eq!(md.zetas, vec![0.05]);
    // 越界边界：mode == nfree 同样 badArgs
    let msg = match m.set_modal_damping(&[(2, 0.05)]) {
        Ok(_) => panic!("expected badArgs for mode == nfree"),
        Err(e) => e.to_string(),
    };
    assert!(msg.contains("out of range"), "message: {msg}");
}

// M7-08 审查修订（Minor）：公开字段 `rayleigh` 被直接改写导致 modal+Rayleigh 同时非零时，入口拒绝
// （`run(0)` 与 `run(n)` 一致，状态不推进）；清零后恢复；setter 仍正常互斥。
#[test]
fn modal_damping_rejects_direct_rayleigh_field_bypass() {
    let mut m = build_chain2();
    let integrator = TransientIntegrator::Newmark(Newmark::new(0.5, 0.25).unwrap());
    let mut alg = newton();
    m.set_modal_damping(&[(0, 0.05), (1, 0.02)]).unwrap();
    assert_eq!(m.rayleigh.alpha_m, 0.0);
    m.rayleigh = Rayleigh::new(0.1, 0.0, 0.0, 0.0).unwrap();
    assert!(m.modal_damping().is_some() && m.rayleigh.alpha_m == 0.1);
    // run(0) 也校验
    let msg = expect_err_code(
        m.run_transient_integrator(SolverKind::BandGeneral, 0, 0.01, integrator, alg),
        "badArgs",
    );
    assert!(msg.contains("mutually exclusive"), "message: {msg}");
    let msg = expect_err_code(
        m.run_transient_integrator(SolverKind::BandGeneral, 3, 0.01, integrator, alg),
        "badArgs",
    );
    assert!(msg.contains("mutually exclusive"), "message: {msg}");
    assert_eq!(m.time, 0.0, "state must not advance on rejected run");
    assert!(max_abs_diff(&free_disp(&m), &[0.0, 0.0]) == 0.0);
    // 逐项非零（betaK / betaKInit / betaKComm）同样拒绝
    for r in [
        Rayleigh::new(0.0, 0.02, 0.0, 0.0).unwrap(),
        Rayleigh::new(0.0, 0.0, 0.01, 0.0).unwrap(),
        Rayleigh::new(0.0, 0.0, 0.0, 0.01).unwrap(),
    ] {
        m.rayleigh = r;
        let msg = expect_err_code(
            m.run_transient_integrator(SolverKind::BandGeneral, 1, 0.01, integrator, alg),
            "badArgs",
        );
        assert!(msg.contains("mutually exclusive"), "message: {msg}");
    }
    // 清零 rayleigh 后 modal 运行恢复
    m.rayleigh = Rayleigh::new(0.0, 0.0, 0.0, 0.0).unwrap();
    let st = m
        .run_transient_integrator(SolverKind::BandGeneral, 2, 0.01, integrator, alg)
        .unwrap();
    assert_eq!(st.steps, 2);
    assert!(m.time > 0.0);
    // setter 互斥仍然有效：modal 活跃时 set_rayleigh 清 modal（不报错）
    m.set_rayleigh(0.1, 0.0).unwrap();
    assert!(m.modal_damping().is_none());
    let _ = &mut alg;
}

// 保持未使用导入不告警（Constant 在其它测试中使用；此处显式引用一次）
#[allow(dead_code)]
fn _keep_imports() -> Option<(Constant, FeaError)> {
    None
}
