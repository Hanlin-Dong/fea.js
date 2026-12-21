// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-02 · `eigen` 特征值 / 模态测试（自写 Cholesky + 循环 Jacobi）。
//!
//! 覆盖：1-DOF 弹簧-质量解析；3-DOF 串联弹簧-质量链解析特征值；2D 悬臂梁一致质量
//! vs Euler–Bernoulli 理论（网格加密收敛）与残差/正交性；非线性切线频率变化且不污染状态；
//! K 非正定 / 机构 / 无质量 / 无自由 dof / 隔板 / 参数错误。

use feajs_api::{Algorithm, Integrator, Session};
use feajs_materials::{Concrete01, Elastic, Steel01};
use feajs_numerics::SolverKind;

/// 由自由 dof 列表（全局 dof 编号）从 `Session::system_matrix()` / `mass_matrix()` 取稠密子矩阵。
fn dense_free(trip: &[(usize, usize, f64)], ndof: usize, free: &[usize]) -> Vec<Vec<f64>> {
    let mut full = vec![vec![0.0f64; ndof]; ndof];
    for &(i, j, v) in trip {
        full[i][j] += v;
    }
    free.iter()
        .map(|&gi| free.iter().map(|&gj| full[gi][gj]).collect())
        .collect()
}

fn mat_vec(a: &[Vec<f64>], x: &[f64]) -> Vec<f64> {
    a.iter()
        .map(|row| row.iter().zip(x.iter()).map(|(a, b)| a * b).sum())
        .collect()
}

/// 校验特征对：自由 dof 上 `K φ = λ M φ` 相对残差 ≤ 1e-9、`Φᵀ M Φ = I`（非对角 ≤ 1e-9）且升序。
fn check_eigenpair(
    m: &mut Session,
    eigenvalues: &[f64],
    eigenvectors: &[Vec<f64>],
    free: &[usize],
    label: &str,
) {
    let (ndof, k_trip) = m.system_matrix().unwrap();
    let (_, m_trip) = m.mass_matrix().unwrap();
    let k = dense_free(&k_trip, ndof, free);
    let mass = dense_free(&m_trip, ndof, free);
    let nf = free.len();
    for i in 1..eigenvalues.len() {
        assert!(
            eigenvalues[i] > eigenvalues[i - 1],
            "{label}: eigenvalues must be ascending: {eigenvalues:?}"
        );
    }
    let mut eff = Vec::new();
    for (mi, (lam, phi_full)) in eigenvalues.iter().zip(eigenvectors.iter()).enumerate() {
        assert_eq!(phi_full.len(), ndof, "{label}: mode len");
        // 固定 dof 处必须为 0
        for (g, &v) in phi_full.iter().enumerate() {
            if !free.contains(&g) {
                assert_eq!(v, 0.0, "{label}: mode {mi} fixed dof {g} must be 0");
            }
        }
        let phi: Vec<f64> = free.iter().map(|&g| phi_full[g]).collect();
        let kphi = mat_vec(&k, &phi);
        let mphi = mat_vec(&mass, &phi);
        let mut res = 0.0f64;
        let mut scale = 0.0f64;
        for i in 0..nf {
            let r = kphi[i] - lam * mphi[i];
            res = res.max(r.abs());
            scale = scale.max(kphi[i].abs().max((lam * mphi[i]).abs()));
        }
        let rel = res / scale.max(1e-300);
        assert!(
            rel <= 1e-9,
            "{label}: mode {mi} residual {rel:.3e} (λ={lam}) > 1e-9"
        );
        eff.push(phi);
    }
    // M-正交归一
    for a in 0..eff.len() {
        for b in 0..eff.len() {
            let mv = mat_vec(&mass, &eff[b]);
            let dot: f64 = eff[a].iter().zip(mv.iter()).map(|(x, y)| x * y).sum();
            let want = if a == b { 1.0 } else { 0.0 };
            assert!(
                (dot - want).abs() <= 1e-9,
                "{label}: ΦᵀMΦ[{a},{b}] = {dot} (want {want})"
            );
        }
    }
}

fn build_sdof_truss(mass: f64) -> Session {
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

#[test]
fn sdof_spring_mass_eigen_matches_analytic() {
    // k = EA/L = 100, m = 2 → λ = k/m = 50；ω = √50；f = ω/(2π)；T = 1/f
    let mut m = build_sdof_truss(2.0);
    let res = m.eigen(1).unwrap();
    assert_eq!(res.eigenvalues.len(), 1);
    assert_eq!(res.num_free, 1);
    let lam = res.eigenvalues[0];
    assert!((lam - 50.0).abs() <= 1e-12 * 50.0, "λ = {lam}");
    let omega = 50.0f64.sqrt();
    assert!((res.frequencies[0] - omega).abs() < 1e-12);
    assert!(
        (res.periods[0] - 2.0 * std::f64::consts::PI / omega).abs() < 1e-12,
        "T = {}",
        res.periods[0]
    );
    let phi = &res.eigenvectors[0];
    assert_eq!(phi.len(), 4);
    assert_eq!(phi[0], 0.0);
    assert_eq!(phi[1], 0.0);
    assert_eq!(phi[3], 0.0);
    // M-归一：φᵀMφ = m·φ_ux² = 1（最大分量取正 → φ_ux = +1/√m）
    assert!((phi[2] - 1.0 / 2.0f64.sqrt()).abs() < 1e-12, "φ = {phi:?}");
    check_eigenpair(&mut m, &res.eigenvalues, &res.eigenvectors, &[2], "sdof");
    // 全 dof 数 = 4 → numModes = 2 越界
    assert_eq!(m.eigen(2).unwrap_err().code(), "badArgs");
    // 默认（eigen(1)）不改状态
    assert_eq!(m.time, 0.0);
    assert_eq!(m.node_disp(2).unwrap()[0], 0.0);

    // 单元质量（Truss 集中质量 rho=2, A=1, L=1 → m=2 → 每端 m/2 = 1）也进入 M：
    // 无节点质量时 λ = k / (m/2) = 100/1 = 100
    let mut me = Session::new(2, 2).unwrap();
    me.add_node(1, &[0.0, 0.0]).unwrap();
    me.add_node(2, &[1.0, 0.0]).unwrap();
    me.fix_node(1, &[0, 1]).unwrap();
    me.fix_node(2, &[1]).unwrap();
    me.add_truss_with_mass(
        1,
        2,
        1.0,
        Box::new(Elastic::new(100.0).unwrap()),
        2.0,
        false,
    )
    .unwrap();
    let re = me.eigen(1).unwrap();
    assert!(
        (re.eigenvalues[0] - 100.0).abs() < 1e-10,
        "element lumped mass λ = {}",
        re.eigenvalues[0]
    );
}

#[test]
fn three_dof_chain_eigen_matches_analytic() {
    // 3 质量块串联（固定-自由，k=100, m=1, L=1）：
    // λ_j = (4k/m)·sin²((2j−1)π/(2(2N+1))), N=3, j=1..3 → 400·sin²((2j−1)π/14)
    let mut m = Session::new(2, 2).unwrap();
    for k in 0..4 {
        m.add_node(k + 1, &[k as f64, 0.0]).unwrap();
    }
    m.fix_node(1, &[0, 1]).unwrap();
    for tag in 2..=4 {
        m.fix_node(tag, &[1]).unwrap();
        m.set_node_mass(tag, &[1.0, 0.0]).unwrap();
    }
    for i in 1..=3 {
        m.add_truss(i, i + 1, 1.0, Box::new(Elastic::new(100.0).unwrap()))
            .unwrap();
    }
    let res = m.eigen(3).unwrap();
    assert_eq!(res.num_free, 3);
    assert_eq!(res.eigenvalues.len(), 3);
    let expect: Vec<f64> = (1..=3)
        .map(|j| {
            let ang = ((2 * j - 1) as f64) * std::f64::consts::PI / 14.0;
            400.0 * ang.sin().powi(2)
        })
        .collect();
    let mut max_rel = 0.0f64;
    for i in 0..3 {
        let rel = (res.eigenvalues[i] - expect[i]).abs() / expect[i];
        max_rel = max_rel.max(rel);
        assert!(
            rel < 1e-10,
            "mode {i}: λ {} vs analytic {} (rel {rel:.3e})",
            res.eigenvalues[i],
            expect[i]
        );
    }
    println!(
        "3-DOF chain: computed={:?}\nanalytic={:?}\nmax_rel={max_rel:.3e}",
        res.eigenvalues, expect
    );
    for (i, lam) in res.eigenvalues.iter().enumerate() {
        assert!((res.frequencies[i] - lam.sqrt()).abs() < 1e-12);
        assert!((res.periods[i] - 1.0 / (lam.sqrt() / (2.0 * std::f64::consts::PI))).abs() < 1e-10);
    }
    // 自由 dof：node2 ux = 2, node3 ux = 4, node4 ux = 6
    check_eigenpair(
        &mut m,
        &res.eigenvalues,
        &res.eigenvectors,
        &[2, 4, 6],
        "3dof-chain",
    );
    // 越界
    assert_eq!(m.eigen(4).unwrap_err().code(), "badArgs");
}

fn build_cantilever(n_el: usize, consistent: bool) -> Session {
    let l = 10.0f64;
    let e = 1000.0f64;
    let a = 1.0f64;
    let i_z = 0.01f64;
    let rho = 1.0f64;
    let mut m = Session::new(2, 3).unwrap();
    for k in 0..=n_el {
        m.add_node(k as i32 + 1, &[l * k as f64 / n_el as f64, 0.0])
            .unwrap();
    }
    m.fix_node(1, &[0, 1, 2]).unwrap();
    for k in 1..=n_el {
        m.add_beam2d_with_mass(k as i32, k as i32 + 1, a, e, i_z, false, rho, consistent)
            .unwrap();
    }
    m
}

#[test]
fn cantilever_beam_frequencies_approach_euler_bernoulli() {
    // 悬臂梁（L=10, E=1000, A=1, I=0.01, rho=1；一致质量）：Euler–Bernoulli 理论
    // ω_n = (β_n L)² / L² · √(EI/(ρA))；β1L=1.8751040687, β2L=4.6940911330, β3L=7.8547574382
    let beta_l = [1.875104068711961, 4.694091132974175, 7.854757438237613];
    let l = 10.0f64;
    let sqrt_ei_rhoa = (1000.0 * 0.01 / 1.0f64).sqrt();
    let omega_theory: Vec<f64> = beta_l
        .iter()
        .map(|&b| b * b / (l * l) * sqrt_ei_rhoa)
        .collect();
    let lam_theory: Vec<f64> = omega_theory.iter().map(|w| w * w).collect();

    let mut errs = Vec::new();
    let mut last_res = None;
    for &n_el in &[4usize, 8usize] {
        let mut m = build_cantilever(n_el, true);
        let res = m.eigen(3).unwrap();
        let free: Vec<usize> = (0..3 * n_el)
            .map(|k| 3 + k) // 节点 1 固定 3 dof；自由 = 全局 dof 3..3+3*n_el
            .collect();
        check_eigenpair(
            &mut m,
            &res.eigenvalues,
            &res.eigenvectors,
            &free,
            &format!("cantilever-{n_el}"),
        );
        let mut rel = Vec::new();
        for i in 0..3 {
            let r = (res.eigenvalues[i] - lam_theory[i]).abs() / lam_theory[i];
            rel.push(r);
            let w = res.frequencies[i];
            println!(
                "cantilever {n_el} el mode {}: ω_FEM={w:.6} theory={:.6} rel={r:.3e}",
                i + 1,
                omega_theory[i]
            );
        }
        // 一致质量 EB2D 离散：8 单元一阶频率误差应 < 0.2%
        assert!(
            rel[0] < 2e-3,
            "n_el={n_el}: first bending frequency error {:.3e} too large",
            rel[0]
        );
        // ω 与 λ 一致性
        for i in 0..3 {
            assert!((res.frequencies[i] - res.eigenvalues[i].sqrt()).abs() < 1e-10);
            assert!(
                (res.periods[i] - 2.0 * std::f64::consts::PI / res.frequencies[i]).abs() < 1e-9
            );
        }
        errs.push(rel);
        last_res = Some(res);
    }
    // 网格加密：前三阶误差均下降
    for i in 0..3 {
        assert!(
            errs[1][i] < errs[0][i],
            "refinement must reduce mode {} error: 4el {:.3e} vs 8el {:.3e}",
            i + 1,
            errs[0][i],
            errs[1][i]
        );
    }

    // 集中质量（M 半正定：转动 dof 无质量）→ 最低 2 阶仍可求；请求全部自由 dof 数 → 正特征值不足报错
    let n_el = 2usize;
    let mut ml = build_cantilever(n_el, false);
    let rl = ml.eigen(2).unwrap();
    assert!(rl.eigenvalues[0] > 0.0 && rl.eigenvalues[1] > rl.eigenvalues[0]);
    let free_l: Vec<usize> = (0..3 * n_el).map(|k| 3 + k).collect();
    check_eigenpair(
        &mut ml,
        &rl.eigenvalues,
        &rl.eigenvectors,
        &free_l,
        "lumped-2el",
    );
    // 自由 dof = 6；集中质量秩 = 4（转动无质量）→ numModes = 5 应报「正特征值不足」
    let e = ml
        .eigen(5)
        .expect_err("singular M must reject numModes > rank(M)");
    assert_eq!(e.code(), "badArgs");
    assert!(
        e.to_string().contains("positive generalized eigenvalues"),
        "unexpected message: {e}"
    );
    let _ = last_res;
}

#[test]
fn nonlinear_tangent_eigen_frequency_drops_without_state_change() {
    // 1-DOF Steel01 硬化杆（E=100, Fy=1, b=0.1, A=1, L=1, m=1）：弹性 λ=100；屈服后切线 bE=10 → λ=10
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Steel01::new(1.0, 100.0, 0.1).unwrap()))
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();

    let before = m.eigen(1).unwrap();
    assert!(
        (before.eigenvalues[0] - 100.0).abs() < 1e-9,
        "elastic λ = {}",
        before.eigenvalues[0]
    );
    // 推到屈服后：t = 1.5（LoadControl 一步，Newton）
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
    let axial_before = m.axial_force(1).unwrap();
    let disp_before = m.node_disp(2).unwrap();
    let t_before = m.time;

    let after = m.eigen(1).unwrap();
    println!(
        "Steel01 tangent eigen: elastic λ={} → post-yield λ={}",
        before.eigenvalues[0], after.eigenvalues[0]
    );
    assert!(
        (after.eigenvalues[0] - 10.0).abs() < 1e-8,
        "post-yield λ = {} (expected bE/m = 10)",
        after.eigenvalues[0]
    );
    assert!(
        (after.frequencies[0] - 10.0f64.sqrt()).abs() < 1e-8,
        "post-yield ω"
    );
    // eigen 不污染模型状态：位移 / 轴力 / time 不变（不 commit）
    assert_eq!(m.node_disp(2).unwrap(), disp_before);
    assert_eq!(m.time, t_before);
    assert!(
        (m.axial_force(1).unwrap() - axial_before).abs() < 1e-15,
        "axial changed: {} vs {axial_before}",
        m.axial_force(1).unwrap()
    );
    // 仍可继续求解（状态一致）：再 LoadControl 0.5 步 → t=2.0, u = 0.01 + 0.5/10 = 0.11
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 0.5 },
        Algorithm::NewtonRaphson {
            tol: 1e-12,
            max_iter: 30,
        },
    )
    .unwrap();
    assert!((m.time - 2.0).abs() < 1e-12);
    assert!((m.node_disp(2).unwrap()[0] - 0.11).abs() < 1e-8);
}

#[test]
fn eigen_is_read_only_to_json_bitwise_cold_and_warm() {
    // 冷启动：Truss 查询缓存 length=0/dir=[0,0,0]、Concrete01 trial 状态尚未被 update 触及；
    // eigen 在 Domain 克隆上装配切线 → 原模型 toJSON() 逐位不变（含 -0.0 与几何缓存）。
    let build = || {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[10.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1]).unwrap();
        m.fix_node(2, &[1]).unwrap();
        m.set_node_mass(2, &[1.0, 0.0]).unwrap();
        m.add_truss(
            1,
            2,
            2.0,
            Box::new(Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap()),
        )
        .unwrap();
        m
    };
    let mut cold = build();
    let json_before = cold.to_json_string().unwrap();
    let v: serde_json::Value = serde_json::from_str(&json_before).unwrap();
    assert_eq!(v["elements"][0]["state"]["length"], 0.0);
    assert_eq!(
        v["elements"][0]["state"]["dir"],
        serde_json::json!([0.0, 0.0, 0.0])
    );
    let res = cold.eigen(1).unwrap();
    assert!(
        res.eigenvalues[0].is_finite() && res.eigenvalues[0] > 0.0,
        "λ = {}",
        res.eigenvalues[0]
    );
    assert_eq!(
        cold.to_json_string().unwrap(),
        json_before,
        "cold-start eigen must leave toJSON() bitwise identical"
    );

    // 预热：先 systemMatrix() 同步 trial 状态 → eigen 前后仍逐位一致
    let mut warm = build();
    let _ = warm.system_matrix().unwrap();
    let json_warm = warm.to_json_string().unwrap();
    let vw: serde_json::Value = serde_json::from_str(&json_warm).unwrap();
    assert_eq!(vw["elements"][0]["state"]["length"], 10.0);
    let _ = warm.eigen(1).unwrap();
    assert_eq!(
        warm.to_json_string().unwrap(),
        json_warm,
        "warm eigen must leave toJSON() bitwise identical"
    );
}

#[test]
fn eigen_error_paths() {
    // numModes = 0 / 越界
    let mut m = build_sdof_truss(1.0);
    assert_eq!(m.eigen(0).unwrap_err().code(), "badArgs");
    assert_eq!(m.eigen(2).unwrap_err().code(), "badArgs");

    // 自由 dof = 0（全固定）
    let mut fixed = Session::new(2, 2).unwrap();
    fixed.add_node(1, &[0.0, 0.0]).unwrap();
    fixed.fix_node(1, &[0, 1]).unwrap();
    let e = fixed.eigen(1).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("no free dofs"), "{e}");

    // 机构 / 未约束刚体模态：K 奇异 → badArgs「not positive definite」，不 panic
    let mut mech = Session::new(2, 2).unwrap();
    mech.add_node(1, &[0.0, 0.0]).unwrap();
    mech.add_node(2, &[1.0, 0.0]).unwrap();
    mech.set_node_mass(2, &[1.0, 0.0]).unwrap();
    mech.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let e = mech.eigen(1).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(
        e.to_string().contains("not positive definite"),
        "unexpected message: {e}"
    );

    // 无质量（M = 0）
    let mut nm = Session::new(2, 2).unwrap();
    nm.add_node(1, &[0.0, 0.0]).unwrap();
    nm.add_node(2, &[1.0, 0.0]).unwrap();
    nm.fix_node(1, &[0, 1]).unwrap();
    nm.fix_node(2, &[1]).unwrap();
    nm.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let e = nm.eigen(1).unwrap_err();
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
    ms.set_node_mass(2, &[1.0, 0.0]).unwrap();
    let p = ms.plain_pattern();
    ms.nodal_load(p, 2, vec![-1.0, 0.0]).unwrap();
    let alg = Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 40,
    };
    // 7 步 → u = -0.021（越过峰值 u=-0.02，K_t < 0）
    ms.run_with(
        SolverKind::BandGeneral,
        7,
        Integrator::ArcLength { step: 0.003 },
        alg,
    )
    .unwrap();
    let e = ms.eigen(1).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(
        e.to_string().contains("not positive definite"),
        "softening tangent: {e}"
    );

    // rigidDiaphragm → unimplemented
    let mut md = Session::new(3, 6).unwrap();
    md.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    md.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
    md.add_node(3, &[0.0, 0.0, 1.0]).unwrap();
    md.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    md.set_node_mass(2, &[1.0, 1.0, 1.0, 0.0, 0.0, 0.0])
        .unwrap();
    md.rigid_diaphragm(2, 2, &[3]).unwrap();
    let e = md.eigen(1).unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert!(e.to_string().contains("rigidDiaphragm"), "{e}");
}
