// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-06 · 反应谱分析 `responseSpectrum` 测试（clean-room：参与系数 / 有效模态质量 / 谱位移 /
//! 模态基底剪力 / SRSS / CQC）。
//!
//! 覆盖：1-DOF 解析（u = Sa/ω²、V = m·Sa）；2-DOF / 3-DOF 串联链独立解析振型手算（SRSS / CQC /
//! ρ 对称与正定）；2D 悬臂梁方向 0/1 差异与默认 numModes；谱插值边界/外推/校验；错误路径与
//! eigen 错误透传；`toJSON()` 逐位只读。

#![allow(clippy::needless_range_loop)]

use feajs_api::{
    cqc_correlation, interpolate_spectrum, validate_spectrum, Algorithm, Integrator,
    ResponseSpectrumOptions, Session, SpectrumCombine,
};
use feajs_materials::{Concrete01, Elastic};
use feajs_numerics::SolverKind;

const PI: f64 = std::f64::consts::PI;

fn opts(spectrum: &[(f64, f64)], direction: usize) -> ResponseSpectrumOptions {
    ResponseSpectrumOptions {
        spectrum: spectrum.to_vec(),
        direction,
        num_modes: None,
        combine: None,
        damping: None,
    }
}

fn cqc_opts(
    spectrum: &[(f64, f64)],
    direction: usize,
    damping: Option<f64>,
) -> ResponseSpectrumOptions {
    ResponseSpectrumOptions {
        spectrum: spectrum.to_vec(),
        direction,
        num_modes: None,
        combine: Some(SpectrumCombine::Cqc),
        damping,
    }
}

/// 相对/绝对混合容差断言（`scale = max(|expected|, 1)`）。
fn assert_close(actual: f64, expected: f64, tol: f64, label: &str) {
    let err = (actual - expected).abs();
    let scale = expected.abs().max(1.0);
    assert!(
        err <= tol * scale,
        "{label}: actual {actual:.16e} vs expected {expected:.16e} (|Δ| = {err:.3e}, tol = {tol:.1e})"
    );
}

/// 独立手算分段线性插值（端点常值外推）。
fn hand_sa(spec: &[(f64, f64)], t: f64) -> f64 {
    if t <= spec[0].0 {
        return spec[0].1;
    }
    let last = spec.len() - 1;
    if t >= spec[last].0 {
        return spec[last].1;
    }
    for i in 0..last {
        let (t0, s0) = spec[i];
        let (t1, s1) = spec[i + 1];
        if t >= t0 && t <= t1 {
            return s0 + (s1 - s0) * (t - t0) / (t1 - t0);
        }
    }
    spec[last].1
}

/// 独立手算 CQC 相关系数（Der Kiureghian 1981，等阻尼）：`r = ω_i/ω_j`。
fn hand_rho(wi: f64, wj: f64, z: f64) -> f64 {
    let r = wi / wj;
    let num = 8.0 * z * z * (1.0 + r) * r.powf(1.5);
    let den = (1.0 - r * r).powi(2) + 4.0 * z * z * r * (1.0 + r).powi(2);
    num / den
}

/// 独立手算：最大幅值分量取正（与 eigen 的符号约定一致）。
fn max_component_positive(v: &mut [f64]) {
    let mut imax = 0usize;
    for i in 1..v.len() {
        if v[i].abs() > v[imax].abs() {
            imax = i;
        }
    }
    if v[imax] < 0.0 {
        for x in v.iter_mut() {
            *x = -*x;
        }
    }
}

/// 对称矩阵正定（Cholesky 主元 > 0）。
fn is_positive_definite(a: &[Vec<f64>]) -> bool {
    let n = a.len();
    let mut l = vec![vec![0.0f64; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let mut s = a[i][j];
            for p in 0..j {
                s -= l[i][p] * l[j][p];
            }
            if i == j {
                if s.is_nan() || s <= 1e-14 {
                    return false;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    true
}

/// 1-DOF 弹簧-质量：节点 1 全固；节点 2 ux 自由（m = `mass`）、uy 固定；k = EA/L = 100。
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

/// 固定-自由串联弹簧-质量链：k = 100（Truss A=1 E=100 L=1），每质量 m = 1；仅 ux 自由。
fn build_chain(n_mass: usize) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    for k in 0..=n_mass {
        m.add_node(k as i32 + 1, &[k as f64, 0.0]).unwrap();
    }
    m.fix_node(1, &[0, 1]).unwrap();
    for tag in 2..=(n_mass as i32 + 1) {
        m.fix_node(tag, &[1]).unwrap();
        m.set_node_mass(tag, &[1.0, 0.0]).unwrap();
    }
    for i in 1..=(n_mass as i32) {
        m.add_truss(i, i + 1, 1.0, Box::new(Elastic::new(100.0).unwrap()))
            .unwrap();
    }
    m
}

/// 2D 悬臂梁：L=10, E=1000, A=1, I=0.01, rho=1；`n_el` 个 ElasticBeamColumn2D；节点 1 全固。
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
fn sdof_response_spectrum_matches_analytic_and_defaults() {
    // 1-DOF：k = 100, m = 2 → λ = 50, ω = √50, T = 2π/ω；M-归一 φ = 1/√m → Γ = √m、M_eff = m
    let mut m = build_sdof_truss(2.0);
    let spec = [(0.0, 0.3), (10.0, 0.3)];
    let res = m.response_spectrum(&opts(&spec, 0)).unwrap();
    // 默认：numModes = min(n_free=1, 6) = 1；combine = SRSS；damping = 0.05
    assert_eq!(res.num_modes, 1);
    assert_eq!(res.direction, 0);
    assert_eq!(res.combine, SpectrumCombine::Srss);
    assert_eq!(res.damping, 0.05);
    assert_eq!(res.modes.len(), 1);
    assert_eq!(res.mode_correlation, vec![vec![1.0]]);
    let lambda = 50.0f64;
    let omega = lambda.sqrt();
    let sa = 0.3f64;
    let sd = sa / lambda;
    let md = &res.modes[0];
    assert_eq!(md.mode, 1);
    assert_close(md.eigenvalue, lambda, 1e-12, "λ");
    assert_close(md.omega, omega, 1e-12, "ω");
    assert_close(md.period, 2.0 * PI / omega, 1e-12, "T");
    assert_close(md.frequency, omega / (2.0 * PI), 1e-12, "f");
    assert_close(md.participation_factor, 2.0f64.sqrt(), 1e-12, "Γ = √m");
    assert_close(md.effective_modal_mass, 2.0, 1e-12, "M_eff = m");
    assert_close(md.mass_ratio, 1.0, 1e-12, "massRatio");
    assert_close(md.spectral_accel, sa, 1e-12, "Sa");
    assert_close(md.spectral_disp, sd, 1e-12, "Sd = Sa/ω²");
    assert_close(md.spectral_vel, sa / omega, 1e-12, "Sv = Sa/ω");
    assert_close(md.base_shear, 2.0 * sa, 1e-12, "V = m·Sa");
    assert_close(res.total_mass, 2.0, 1e-12, "M_tot");
    // 组合：1-DOF 解析 u = Sd = Sa/ω²（≤1e-12）；V = m·Sa；massRatioSum = 1
    assert_eq!(res.combined.combine, SpectrumCombine::Srss);
    assert_eq!(res.combined.displacements.len(), 4);
    assert_eq!(res.combined.displacements[0], 0.0);
    assert_eq!(res.combined.displacements[1], 0.0);
    assert_eq!(res.combined.displacements[3], 0.0);
    assert_close(res.combined.displacements[2], sd, 1e-12, "u = Sa/ω²");
    assert_close(res.combined.base_shear, 0.6, 1e-12, "V_comb = m·Sa");
    assert_close(res.combined.mass_ratio_sum, 1.0, 1e-12, "massRatioSum");

    // 斜谱（段内线性插值）：Sa(T1) = 0.2 + 0.8·T1；u = Sa/λ；Sv = Sa/ω
    let eig = m.eigen(1).unwrap();
    let t1 = eig.periods[0];
    let spec2 = [(0.0, 0.2), (1.0, 1.0)];
    let res2 = m.response_spectrum(&opts(&spec2, 0)).unwrap();
    let sa_hand = 0.2 + 0.8 * t1;
    assert_close(res2.modes[0].spectral_accel, sa_hand, 1e-12, "sloped Sa");
    assert_close(
        res2.modes[0].spectral_disp,
        sa_hand / lambda,
        1e-12,
        "sloped Sd",
    );
    assert_close(
        res2.modes[0].spectral_vel,
        sa_hand / omega,
        1e-12,
        "sloped Sv",
    );
    assert_close(
        res2.combined.displacements[2],
        sa_hand / lambda,
        1e-12,
        "sloped u",
    );
    assert_close(res2.combined.base_shear, 2.0 * sa_hand, 1e-12, "sloped V");
    println!(
        "SDOF: λ={:.12} ω={:.12} T={:.12} Γ={:.12} M_eff={:.12} M_tot={:.12} ratio={:.12} Sa={:.12} Sd={:.12} Sv={:.12} V={:.12} u={:.12} massRatioSum={:.12}; sloped Sa={:.12} u={:.12}",
        md.eigenvalue,
        md.omega,
        md.period,
        md.participation_factor,
        md.effective_modal_mass,
        res.total_mass,
        md.mass_ratio,
        md.spectral_accel,
        md.spectral_disp,
        md.spectral_vel,
        md.base_shear,
        res.combined.displacements[2],
        res.combined.mass_ratio_sum,
        res2.modes[0].spectral_accel,
        res2.combined.displacements[2],
    );
}

#[test]
fn spectrum_interpolation_boundaries_and_extrapolation() {
    // 直接测插值：点值精确、段内线性、两端常值外推、空/非有限 → NaN
    let s = [(0.0, 0.2), (0.5, 0.7), (2.0, 0.1)];
    assert_eq!(interpolate_spectrum(&s, 0.0), 0.2);
    assert_eq!(interpolate_spectrum(&s, 0.5), 0.7);
    assert_eq!(interpolate_spectrum(&s, 2.0), 0.1);
    assert_close(interpolate_spectrum(&s, 0.25), 0.45, 1e-15, "mid 1");
    assert_close(interpolate_spectrum(&s, 1.25), 0.4, 1e-15, "mid 2");
    assert_eq!(
        interpolate_spectrum(&s, -1.0),
        0.2,
        "below T_min → Sa(T_min)"
    );
    assert_eq!(
        interpolate_spectrum(&s, 100.0),
        0.1,
        "above T_max → Sa(T_max)"
    );
    assert!(interpolate_spectrum(&[], 0.5).is_nan());
    assert!(interpolate_spectrum(&s, f64::NAN).is_nan());
    assert!(interpolate_spectrum(&s, f64::INFINITY).is_nan());

    // 模型级：T1 = 0.8885765876 s
    let mut m = build_sdof_truss(2.0);
    let eig = m.eigen(1).unwrap();
    let t1 = eig.periods[0];
    // 谱点恰好等于 T1 → 精确取该点 Sa
    let exact = vec![(0.0, 0.1), (t1, 0.25), (2.0, 0.05)];
    let r = m.response_spectrum(&opts(&exact, 0)).unwrap();
    assert_eq!(
        r.modes[0].spectral_accel, 0.25,
        "T_i exactly at a spectrum point must return that exact Sa"
    );
    // T1 < T_min → 取首点 Sa(T_min) 常值
    let above = [(1.0, 0.9), (2.0, 0.1)];
    let r = m.response_spectrum(&opts(&above, 0)).unwrap();
    assert_eq!(r.modes[0].spectral_accel, 0.9);
    assert_close(
        r.combined.displacements[2],
        0.9 / 50.0,
        1e-12,
        "below-range u",
    );
    // T1 > T_max → 取末点 Sa(T_max) 常值
    let below = [(0.0, 0.9), (0.2, 0.1)];
    let r = m.response_spectrum(&opts(&below, 0)).unwrap();
    assert_eq!(r.modes[0].spectral_accel, 0.1);
    assert_close(
        r.combined.displacements[2],
        0.1 / 50.0,
        1e-12,
        "above-range u",
    );
    // 单点谱 → 任意周期都取该点 Sa
    let single = [(0.4, 0.33)];
    let r = m.response_spectrum(&opts(&single, 0)).unwrap();
    assert_eq!(r.modes[0].spectral_accel, 0.33);
}

#[test]
fn spectrum_validation_errors() {
    // 合法：T = 0 允许（PGA 点）；Sa = 0 允许
    assert!(validate_spectrum(&[(0.0, 0.1), (0.5, 0.2), (2.0, 0.0)]).is_ok());
    assert!(validate_spectrum(&[(0.0, 0.0)]).is_ok());
    // 空 / 重复 T / 非递增 / 负 T / 负 Sa → badArgs
    assert_eq!(validate_spectrum(&[]).unwrap_err().code(), "badArgs");
    assert_eq!(
        validate_spectrum(&[(0.0, 0.1), (0.0, 0.2)])
            .unwrap_err()
            .code(),
        "badArgs"
    );
    assert_eq!(
        validate_spectrum(&[(0.2, 0.1), (0.1, 0.2)])
            .unwrap_err()
            .code(),
        "badArgs"
    );
    assert_eq!(
        validate_spectrum(&[(-0.1, 0.1)]).unwrap_err().code(),
        "badArgs"
    );
    assert_eq!(
        validate_spectrum(&[(0.1, -0.1)]).unwrap_err().code(),
        "badArgs"
    );
    // 非有限 T / Sa → nonFinite
    for bad in [
        [(f64::NAN, 0.1)],
        [(0.1, f64::NAN)],
        [(f64::INFINITY, 0.1)],
        [(0.1, f64::NEG_INFINITY)],
    ] {
        assert_eq!(
            validate_spectrum(&bad).unwrap_err().code(),
            "nonFinite",
            "{bad:?}"
        );
    }
    let e = validate_spectrum(&[(0.1, 0.2), (0.1, 0.3)]).unwrap_err();
    assert!(e.to_string().contains("strictly increasing"), "{e}");
    let e = validate_spectrum(&[(0.1, -0.2)]).unwrap_err();
    assert!(e.to_string().contains("Sa"), "{e}");

    // 模型级：非法谱经 response_spectrum 透传同码
    let mut m = build_sdof_truss(1.0);
    let dup = [(0.1, 0.2), (0.1, 0.3)];
    assert_eq!(
        m.response_spectrum(&opts(&dup, 0)).unwrap_err().code(),
        "badArgs"
    );
    let neg = [(0.1, 0.2), (0.2, -0.1)];
    assert_eq!(
        m.response_spectrum(&opts(&neg, 0)).unwrap_err().code(),
        "badArgs"
    );
    let nan = [(0.1, f64::NAN)];
    assert_eq!(
        m.response_spectrum(&opts(&nan, 0)).unwrap_err().code(),
        "nonFinite"
    );
    let empty: [(f64, f64); 0] = [];
    assert_eq!(
        m.response_spectrum(&opts(&empty, 0)).unwrap_err().code(),
        "badArgs"
    );
}

#[test]
fn cqc_correlation_symmetry_diagonal_and_limits() {
    let z = 0.05f64;
    let w = [6.180339887498948, 16.18033988749895, 30.0];
    for &wi in &w {
        // ρ_ii = 1
        assert_eq!(cqc_correlation(wi, wi, z), 1.0);
        for &wj in &w {
            let a = cqc_correlation(wi, wj, z);
            let b = cqc_correlation(wj, wi, z);
            assert!((a - b).abs() <= 1e-15, "ρ symmetry: {wi} {wj}: {a} vs {b}");
            assert!(a.abs() <= 1.0 + 1e-15, "|ρ| <= 1: {a}");
            assert!(a >= 0.0, "ρ >= 0 for positive frequencies: {a}");
        }
    }
    // r 远离 1 → ρ → 0；ζ→0（r≠1）→ ρ → 0（退化为 SRSS）
    // r = 1/100, ζ=0.05：ρ ≈ 8·0.0025·1.01·0.001 ≈ 2.02e-5
    assert!(cqc_correlation(1.0, 100.0, z).abs() < 1e-4);
    assert!(cqc_correlation(1.0, 2.0, 1e-8) < 1e-14);
    // r = ω_i/ω_j = 0.5 解析值
    let want = 8.0 * 0.05f64.powi(2) * 1.5 * 0.5f64.powf(1.5)
        / ((1.0 - 0.25f64).powi(2) + 4.0 * 0.05f64.powi(2) * 0.5 * 1.5f64.powi(2));
    assert_close(cqc_correlation(1.0, 2.0, 0.05), want, 1e-14, "ρ(r=0.5)");
    // 2×2 相关矩阵正定
    let rho = cqc_correlation(1.0, 2.0, 0.05);
    assert!(rho > 0.0 && rho < 1.0);
    assert!(is_positive_definite(&[vec![1.0, rho], vec![rho, 1.0]]));
}

#[test]
fn two_dof_chain_srss_cqc_matches_hand_calc() {
    // 2 质量固定-自由链（k=100, m=1）：λ = 100(3∓√5)/2；振型 [1, (1+√5)/2] 与 [1, −2/(1+√5)]
    let mut m = build_chain(2);
    let k = 100.0f64;
    let lam = [k * (3.0 - 5f64.sqrt()) / 2.0, k * (3.0 + 5f64.sqrt()) / 2.0];
    let omega = [lam[0].sqrt(), lam[1].sqrt()];
    let period = [2.0 * PI / omega[0], 2.0 * PI / omega[1]];
    let g = (1.0 + 5f64.sqrt()) / 2.0;
    let raw = [[1.0, g], [1.0, -1.0 / g]];
    let spec = [(0.0, 0.3), (0.1, 1.0), (0.5, 0.6), (2.0, 0.1)];
    let mut phi = [[0.0f64; 2]; 2];
    let mut gamma = [0.0f64; 2];
    let mut sa = [0.0f64; 2];
    let mut sd = [0.0f64; 2];
    let mut v = [0.0f64; 2];
    for i in 0..2 {
        let nrm = (raw[i][0] * raw[i][0] + raw[i][1] * raw[i][1]).sqrt();
        phi[i][0] = raw[i][0] / nrm;
        phi[i][1] = raw[i][1] / nrm;
        max_component_positive(&mut phi[i]);
        // M = I（每质量 m=1）；r = [1, 1]（仅 ux 自由）
        gamma[i] = phi[i][0] + phi[i][1];
        sa[i] = hand_sa(&spec, period[i]);
        sd[i] = sa[i] / lam[i];
        v[i] = gamma[i] * gamma[i] * sa[i];
    }
    let mut u_hand = [[0.0f64; 2]; 2];
    for i in 0..2 {
        for r in 0..2 {
            u_hand[i][r] = gamma[i] * phi[i][r] * sd[i];
        }
    }

    // ---- SRSS（默认 2 模态） ----
    let srss = m.response_spectrum(&opts(&spec, 0)).unwrap();
    assert_eq!(srss.num_modes, 2, "default numModes = min(n_free=2, 6) = 2");
    assert_eq!(srss.combine, SpectrumCombine::Srss);
    assert_eq!(srss.modes.len(), 2);
    assert_eq!(srss.mode_correlation, vec![vec![1.0, 0.0], vec![0.0, 1.0]]);
    assert_close(srss.total_mass, 2.0, 1e-12, "M_tot");
    assert_close(
        srss.combined.mass_ratio_sum,
        1.0,
        1e-12,
        "massRatioSum (all modes)",
    );
    // 全 dof 长度 = 3 节点 × 2；固定 dof 为 0；自由 ux：node2 → 2、node3 → 4
    assert_eq!(srss.combined.displacements.len(), 6);
    for g in [0usize, 1, 3, 5] {
        assert_eq!(srss.combined.displacements[g], 0.0, "fixed dof {g}");
    }
    for i in 0..2 {
        let md = &srss.modes[i];
        assert_eq!(md.mode, i + 1);
        assert_close(md.eigenvalue, lam[i], 1e-12, "λ");
        assert_close(md.omega, omega[i], 1e-12, "ω");
        assert_close(md.period, period[i], 1e-12, "T");
        assert_close(md.frequency, omega[i] / (2.0 * PI), 1e-12, "f");
        assert_close(md.participation_factor, gamma[i], 1e-12, "Γ");
        assert_close(md.effective_modal_mass, gamma[i] * gamma[i], 1e-12, "M_eff");
        assert_close(md.mass_ratio, gamma[i] * gamma[i] / 2.0, 1e-12, "ratio");
        assert_close(md.spectral_accel, sa[i], 1e-12, "Sa");
        assert_close(md.spectral_disp, sd[i], 1e-12, "Sd");
        assert_close(md.spectral_vel, sa[i] / omega[i], 1e-12, "Sv");
        assert_close(md.base_shear, v[i], 1e-12, "V");
    }
    let u_srss = [
        (u_hand[0][0].powi(2) + u_hand[1][0].powi(2)).sqrt(),
        (u_hand[0][1].powi(2) + u_hand[1][1].powi(2)).sqrt(),
    ];
    let v_srss = (v[0] * v[0] + v[1] * v[1]).sqrt();
    assert_close(
        srss.combined.displacements[2],
        u_srss[0],
        1e-12,
        "SRSS u node2",
    );
    assert_close(
        srss.combined.displacements[4],
        u_srss[1],
        1e-12,
        "SRSS u node3",
    );
    assert_close(srss.combined.base_shear, v_srss, 1e-12, "SRSS V");

    // ---- CQC（默认 ζ = 0.05） ----
    let rho12 = hand_rho(omega[0], omega[1], 0.05);
    let rho21 = hand_rho(omega[1], omega[0], 0.05);
    assert!(
        (rho12 - rho21).abs() <= 1e-15,
        "formula ρ symmetry: {rho12} vs {rho21}"
    );
    let cqc = m.response_spectrum(&cqc_opts(&spec, 0, None)).unwrap();
    assert_eq!(cqc.combine, SpectrumCombine::Cqc);
    assert_eq!(cqc.damping, 0.05);
    assert_eq!(
        cqc.mode_correlation[0][1], cqc.mode_correlation[1][0],
        "stored ρ must be exactly symmetric"
    );
    assert_eq!(cqc.mode_correlation[0][0], 1.0);
    assert_eq!(cqc.mode_correlation[1][1], 1.0);
    assert_close(cqc.mode_correlation[0][1], rho12, 1e-12, "ρ12");
    assert_close(cqc.mode_correlation[1][0], rho12, 1e-12, "ρ21");
    assert!(is_positive_definite(&cqc.mode_correlation));
    let u_cqc = [
        (u_hand[0][0].powi(2) + u_hand[1][0].powi(2) + 2.0 * rho12 * u_hand[0][0] * u_hand[1][0])
            .sqrt(),
        (u_hand[0][1].powi(2) + u_hand[1][1].powi(2) + 2.0 * rho12 * u_hand[0][1] * u_hand[1][1])
            .sqrt(),
    ];
    let v_cqc = (v[0] * v[0] + v[1] * v[1] + 2.0 * rho12 * v[0] * v[1]).sqrt();
    assert_close(
        cqc.combined.displacements[2],
        u_cqc[0],
        1e-12,
        "CQC u node2",
    );
    assert_close(
        cqc.combined.displacements[4],
        u_cqc[1],
        1e-12,
        "CQC u node3",
    );
    assert_close(cqc.combined.base_shear, v_cqc, 1e-12, "CQC V");
    assert!(
        cqc.combined.base_shear > srss.combined.base_shear,
        "positive ρ and V_i ≥ 0 → CQC base shear > SRSS"
    );
    // 模态量不随组合方式变化
    for i in 0..2 {
        assert_eq!(
            cqc.modes[i].participation_factor,
            srss.modes[i].participation_factor
        );
        assert_eq!(
            cqc.modes[i].effective_modal_mass,
            srss.modes[i].effective_modal_mass
        );
        assert_eq!(cqc.modes[i].spectral_accel, srss.modes[i].spectral_accel);
        assert_eq!(cqc.modes[i].base_shear, srss.modes[i].base_shear);
    }
    // ζ → 0 ⇒ ρ → 0 ⇒ CQC 退化为 SRSS（≤1e-10）
    let cqc_small = m
        .response_spectrum(&cqc_opts(&spec, 0, Some(1e-8)))
        .unwrap();
    assert_close(
        cqc_small.combined.base_shear,
        srss.combined.base_shear,
        1e-10,
        "CQC(ζ→0) V ≈ SRSS",
    );
    for g in 0..6 {
        assert_close(
            cqc_small.combined.displacements[g],
            srss.combined.displacements[g],
            1e-10,
            "CQC(ζ→0) u ≈ SRSS",
        );
    }
    // ζ 较大 → ρ 较大 → CQC 与 SRSS 差异更大（2 模态手算对照）
    let cqc_005 = m
        .response_spectrum(&cqc_opts(&spec, 0, Some(0.05)))
        .unwrap();
    let cqc_002 = m
        .response_spectrum(&cqc_opts(&spec, 0, Some(0.02)))
        .unwrap();
    assert!(cqc_005.mode_correlation[0][1] > cqc_002.mode_correlation[0][1]);
    assert!(cqc_005.combined.base_shear > cqc_002.combined.base_shear);

    // numModes 越界（n_free = 2）
    let mut over = opts(&spec, 0);
    over.num_modes = Some(3);
    assert_eq!(m.response_spectrum(&over).unwrap_err().code(), "badArgs");
    let mut max_mode_err = 0.0f64;
    for i in 0..2 {
        let md = &srss.modes[i];
        max_mode_err = max_mode_err
            .max((md.participation_factor - gamma[i]).abs())
            .max((md.effective_modal_mass - gamma[i] * gamma[i]).abs())
            .max((md.spectral_accel - sa[i]).abs())
            .max((md.base_shear - v[i]).abs());
    }
    let max_srss_err = [
        (srss.combined.displacements[2] - u_srss[0]).abs(),
        (srss.combined.displacements[4] - u_srss[1]).abs(),
        (srss.combined.base_shear - v_srss).abs(),
    ]
    .into_iter()
    .fold(0.0f64, f64::max);
    let max_cqc_err = [
        (cqc.combined.displacements[2] - u_cqc[0]).abs(),
        (cqc.combined.displacements[4] - u_cqc[1]).abs(),
        (cqc.combined.base_shear - v_cqc).abs(),
    ]
    .into_iter()
    .fold(0.0f64, f64::max);
    println!(
        "2-DOF chain: λ={lam:?} Γ={gamma:?} M_eff={:?} ratioSum={:.16} ρ12(0.05)={rho12:.12e} (ρ12−ρ21={:+.3e}) SRSS V={v_srss:.12} CQC V={v_cqc:.12} max|Δmode|={max_mode_err:.3e} max|ΔSRSS|={max_srss_err:.3e} max|ΔCQC|={max_cqc_err:.3e}",
        [gamma[0] * gamma[0], gamma[1] * gamma[1]],
        srss.combined.mass_ratio_sum,
        rho12 - rho21,
    );
}

#[test]
fn three_dof_chain_srss_cqc_matches_independent_hand_calc() {
    // 3 质量固定-自由链（k=100, m=1）：解析 λ_j = 400 sin²((2j−1)π/14)，
    // 振型 φ_j(r) = sin((2j−1)π r/7)（r=1..3，M=I → L2 归一）
    let mut m = build_chain(3);
    let lambda: Vec<f64> = (1..=3)
        .map(|j| 400.0 * (((2 * j - 1) as f64) * PI / 14.0).sin().powi(2))
        .collect();
    let omega: Vec<f64> = lambda.iter().map(|l| l.sqrt()).collect();
    let spec = [(0.0, 0.3), (0.1, 1.0), (0.5, 0.6), (2.0, 0.1)];
    let mut phi = vec![vec![0.0f64; 3]; 3];
    for j in 0..3 {
        for r in 0..3 {
            phi[j][r] = (((2 * (j + 1) - 1) as f64) * PI * (r + 1) as f64 / 7.0).sin();
        }
        let nrm = (phi[j][0].powi(2) + phi[j][1].powi(2) + phi[j][2].powi(2)).sqrt();
        for r in 0..3 {
            phi[j][r] /= nrm;
        }
        max_component_positive(&mut phi[j]);
    }
    let gamma: Vec<f64> = phi.iter().map(|p| p[0] + p[1] + p[2]).collect();
    let m_eff: Vec<f64> = gamma.iter().map(|g| g * g).collect();
    let m_tot = 3.0f64;
    let sa: Vec<f64> = (0..3)
        .map(|j| hand_sa(&spec, 2.0 * PI / omega[j]))
        .collect();
    let sd: Vec<f64> = (0..3).map(|j| sa[j] / lambda[j]).collect();
    let v: Vec<f64> = (0..3).map(|j| m_eff[j] * sa[j]).collect();
    let u: Vec<Vec<f64>> = (0..3)
        .map(|j| (0..3).map(|r| gamma[j] * phi[j][r] * sd[j]).collect())
        .collect();

    // ---- SRSS（默认 numModes = min(3, 6) = 3） ----
    let srss = m.response_spectrum(&opts(&spec, 0)).unwrap();
    assert_eq!(srss.num_modes, 3, "default numModes = min(n_free=3, 6) = 3");
    assert_eq!(srss.modes.len(), 3);
    assert_eq!(srss.combine, SpectrumCombine::Srss);
    assert_close(srss.total_mass, m_tot, 1e-12, "M_tot");
    assert_close(
        srss.combined.mass_ratio_sum,
        1.0,
        1e-10,
        "massRatioSum (all modes)",
    );
    for j in 0..3 {
        let md = &srss.modes[j];
        assert_eq!(md.mode, j + 1);
        assert_close(md.eigenvalue, lambda[j], 1e-10, "λ");
        assert_close(md.omega, omega[j], 1e-10, "ω");
        assert_close(md.period, 2.0 * PI / omega[j], 1e-10, "T");
        assert_close(md.frequency, omega[j] / (2.0 * PI), 1e-10, "f");
        assert_close(md.participation_factor, gamma[j], 1e-10, "Γ");
        assert_close(md.effective_modal_mass, m_eff[j], 1e-10, "M_eff");
        assert_close(md.mass_ratio, m_eff[j] / m_tot, 1e-10, "ratio");
        assert_close(md.spectral_accel, sa[j], 1e-10, "Sa");
        assert_close(md.spectral_disp, sd[j], 1e-10, "Sd");
        assert_close(md.spectral_vel, sa[j] / omega[j], 1e-10, "Sv");
        assert_close(md.base_shear, v[j], 1e-10, "V");
    }
    for r in 0..3 {
        let hand = (0..3).map(|j| u[j][r] * u[j][r]).sum::<f64>().sqrt();
        // 自由 ux 全局 dof = 2·(r+1)：node2→2、node3→4、node4→6
        assert_close(
            srss.combined.displacements[2 * (r + 1)],
            hand,
            1e-10,
            "SRSS u",
        );
    }
    let v_srss = v.iter().map(|x| x * x).sum::<f64>().sqrt();
    assert_close(srss.combined.base_shear, v_srss, 1e-10, "SRSS V");
    assert_eq!(srss.mode_correlation.len(), 3);
    for i in 0..3 {
        for k in 0..3 {
            assert_eq!(
                srss.mode_correlation[i][k],
                if i == k { 1.0 } else { 0.0 },
                "SRSS correlation = I"
            );
        }
    }

    // ---- CQC ζ = 0.05 ----
    let mut cqc_o = cqc_opts(&spec, 0, Some(0.05));
    cqc_o.num_modes = Some(3);
    let cqc = m.response_spectrum(&cqc_o).unwrap();
    assert_eq!(cqc.combine, SpectrumCombine::Cqc);
    assert_eq!(cqc.damping, 0.05);
    let mut rho_hand = vec![vec![0.0f64; 3]; 3];
    for i in 0..3 {
        rho_hand[i][i] = 1.0;
        for k in (i + 1)..3 {
            let r = hand_rho(omega[i], omega[k], 0.05);
            // 独立公式验证对称：交换 ω_i/ω_k 代入同式同值
            let r_rev = hand_rho(omega[k], omega[i], 0.05);
            assert!(
                (r - r_rev).abs() <= 1e-14,
                "ρ symmetry (independent formula) i={i} k={k}: {r} vs {r_rev}"
            );
            rho_hand[i][k] = r;
            rho_hand[k][i] = r;
        }
    }
    for i in 0..3 {
        assert_eq!(cqc.mode_correlation[i][i], 1.0, "ρ_ii = 1");
        for k in 0..3 {
            assert_eq!(
                cqc.mode_correlation[i][k], cqc.mode_correlation[k][i],
                "stored ρ_ik == ρ_ki (i={i}, k={k})"
            );
            assert_close(cqc.mode_correlation[i][k], rho_hand[i][k], 1e-12, "ρ value");
            assert!(cqc.mode_correlation[i][k].abs() <= 1.0 + 1e-15);
        }
    }
    assert!(
        is_positive_definite(&cqc.mode_correlation),
        "CQC correlation matrix must be positive definite"
    );
    for r in 0..3 {
        let mut q = 0.0f64;
        for i in 0..3 {
            for k in 0..3 {
                q += rho_hand[i][k] * u[i][r] * u[k][r];
            }
        }
        assert_close(
            cqc.combined.displacements[2 * (r + 1)],
            q.sqrt(),
            1e-10,
            "CQC u",
        );
    }
    let mut qv = 0.0f64;
    for i in 0..3 {
        for k in 0..3 {
            qv += rho_hand[i][k] * v[i] * v[k];
        }
    }
    assert_close(cqc.combined.base_shear, qv.sqrt(), 1e-10, "CQC V");
    assert_close(cqc.combined.mass_ratio_sum, 1.0, 1e-10, "CQC massRatioSum");
    assert!(
        cqc.combined.base_shear > srss.combined.base_shear,
        "CQC base shear > SRSS (ρ ≥ 0, V_i ≥ 0)"
    );
    // 顶层模态 3 与模态 1/2 反号 → 顶层 CQC 位移略小于 SRSS；底层同号 → 略大于 SRSS
    assert!(
        cqc.combined.displacements[6] < srss.combined.displacements[6],
        "top floor CQC {} vs SRSS {}",
        cqc.combined.displacements[6],
        srss.combined.displacements[6]
    );
    assert!(
        cqc.combined.displacements[2] > srss.combined.displacements[2],
        "first mass CQC {} vs SRSS {}",
        cqc.combined.displacements[2],
        srss.combined.displacements[2]
    );

    // ---- 2 模态组合（numModes = 2）独立手算 ----
    let mut o2 = opts(&spec, 0);
    o2.num_modes = Some(2);
    let srss2 = m.response_spectrum(&o2).unwrap();
    let mut o2c = cqc_opts(&spec, 0, Some(0.05));
    o2c.num_modes = Some(2);
    let cqc2 = m.response_spectrum(&o2c).unwrap();
    assert_eq!(srss2.num_modes, 2);
    assert_eq!(cqc2.mode_correlation.len(), 2);
    assert_close(
        cqc2.mode_correlation[0][1],
        rho_hand[0][1],
        1e-12,
        "2-mode ρ12",
    );
    for r in 0..3 {
        let s2 = (u[0][r] * u[0][r] + u[1][r] * u[1][r]).sqrt();
        assert_close(
            srss2.combined.displacements[2 * (r + 1)],
            s2,
            1e-10,
            "2-mode SRSS u",
        );
        let q2 = u[0][r] * u[0][r] + u[1][r] * u[1][r] + 2.0 * rho_hand[0][1] * u[0][r] * u[1][r];
        assert_close(
            cqc2.combined.displacements[2 * (r + 1)],
            q2.sqrt(),
            1e-10,
            "2-mode CQC u",
        );
    }
    let v_srss2 = (v[0] * v[0] + v[1] * v[1]).sqrt();
    let v_cqc2 = (v[0] * v[0] + v[1] * v[1] + 2.0 * rho_hand[0][1] * v[0] * v[1]).sqrt();
    assert_close(srss2.combined.base_shear, v_srss2, 1e-10, "2-mode SRSS V");
    assert_close(cqc2.combined.base_shear, v_cqc2, 1e-10, "2-mode CQC V");
    assert!(cqc2.combined.base_shear > srss2.combined.base_shear);
    assert!(
        srss2.combined.mass_ratio_sum < 1.0,
        "2 modes omit mode 3 mass"
    );
    assert!(cqc2.combined.mass_ratio_sum < 1.0);
    assert_close(
        srss2.combined.mass_ratio_sum,
        (m_eff[0] + m_eff[1]) / m_tot,
        1e-10,
        "2-mode massRatioSum = Σ M_eff/M_tot",
    );
    let mut max_mode_err = 0.0f64;
    for j in 0..3 {
        let md = &srss.modes[j];
        max_mode_err = max_mode_err
            .max((md.eigenvalue - lambda[j]).abs())
            .max((md.participation_factor - gamma[j]).abs())
            .max((md.effective_modal_mass - m_eff[j]).abs())
            .max((md.spectral_accel - sa[j]).abs())
            .max((md.base_shear - v[j]).abs());
    }
    let max_srss_err = (0..3)
        .map(|r| {
            let hand = (0..3).map(|j| u[j][r] * u[j][r]).sum::<f64>().sqrt();
            (srss.combined.displacements[2 * (r + 1)] - hand).abs()
        })
        .chain(std::iter::once((srss.combined.base_shear - v_srss).abs()))
        .fold(0.0f64, f64::max);
    let mut max_cqc_err = (cqc.combined.base_shear - qv.sqrt()).abs();
    for r in 0..3 {
        let mut q = 0.0f64;
        for i in 0..3 {
            for k in 0..3 {
                q += rho_hand[i][k] * u[i][r] * u[k][r];
            }
        }
        max_cqc_err = max_cqc_err.max((cqc.combined.displacements[2 * (r + 1)] - q.sqrt()).abs());
    }
    println!(
        "3-DOF chain: λ={lambda:?} Γ={gamma:?} M_eff={m_eff:?} ratioSum={:.16} max|Δmode|={max_mode_err:.3e} max|ΔSRSS|={max_srss_err:.3e} max|ΔCQC|={max_cqc_err:.3e} SRSS V={v_srss:.12} CQC V={:.12} 2-mode SRSS V={v_srss2:.12} 2-mode CQC V={v_cqc2:.12} 2-mode ratioSum={:.12} top u SRSS={:.12} CQC={:.12}\nρ(0.05)={rho_hand:?}",
        srss.combined.mass_ratio_sum,
        cqc.combined.base_shear,
        srss2.combined.mass_ratio_sum,
        srss.combined.displacements[6],
        cqc.combined.displacements[6],
    );
}

#[test]
fn cantilever_direction_effects_and_default_num_modes() {
    // 2 单元一致质量悬臂梁（L=10, E=1000, A=1, I=0.01, rho=1）+ 端节点质量（ux=uy=1）
    let build = || {
        let mut m = build_cantilever(2, true);
        m.set_node_mass(3, &[1.0, 1.0, 0.0]).unwrap();
        m
    };
    let spec = [(0.0, 0.3), (0.1, 0.8), (0.5, 0.5), (2.0, 0.1)];
    let mut m = build();
    let eig = m.eigen(2).unwrap();
    let mut o0 = opts(&spec, 0);
    o0.num_modes = Some(6);
    let r0 = m.response_spectrum(&o0).unwrap();
    let mut o1 = opts(&spec, 1);
    o1.num_modes = Some(6);
    let r1 = m.response_spectrum(&o1).unwrap();
    assert_eq!(r0.num_modes, 6);
    assert_eq!(r1.num_modes, 6);
    assert_eq!(r0.direction, 0);
    assert_eq!(r1.direction, 1);
    // 同一模态来源（与 eigen 一致）
    for i in 0..2 {
        assert_close(r0.modes[i].eigenvalue, eig.eigenvalues[i], 1e-12, "eigen λ");
        assert_close(r1.modes[i].eigenvalue, eig.eigenvalues[i], 1e-12, "eigen λ");
    }
    // M_tot = rᵀ M r（自由 dof 子空间；固定 dof 排除）——独立由导出的 massMatrix 手算
    let (ndof, m_trip) = m.mass_matrix().unwrap();
    assert_eq!(ndof, 9);
    let mut m_full = vec![vec![0.0f64; ndof]; ndof];
    for &(i, j, v) in &m_trip {
        m_full[i][j] += v;
    }
    let free: Vec<usize> = (3..9).collect(); // node1 固定 [ux, uy, rz]
    let mut m_tot_hand = [0.0f64; 3];
    for dir in 0..3 {
        let mut s = 0.0f64;
        for &gi in &free {
            if gi % 3 != dir {
                continue;
            }
            for &gj in &free {
                if gj % 3 == dir {
                    s += m_full[gi][gj];
                }
            }
        }
        m_tot_hand[dir] = s;
    }
    // 一致质量：轴向与弯曲质量分布不同 → 方向 0（ux）与 1（uy）的 M_tot 不同
    assert_close(r0.total_mass, m_tot_hand[0], 1e-10, "M_tot x = rᵀMr");
    assert_close(r1.total_mass, m_tot_hand[1], 1e-10, "M_tot y = rᵀMr");
    assert!(
        (r0.total_mass - r1.total_mass).abs() > 0.1,
        "consistent mass M_tot differs by direction: {} vs {}",
        r0.total_mass,
        r1.total_mass
    );
    assert_close(r0.total_mass, 23.0 / 3.0, 1e-10, "M_tot x = 7.6667");
    assert_close(r1.total_mass, 55.0 / 7.0, 1e-10, "M_tot y = 7.8571");
    // 全 6 模态（= nfree）ratio sum = 1（Σ M_eff = rᵀMr 完整性）
    assert_close(
        r0.combined.mass_ratio_sum,
        1.0,
        1e-9,
        "all-mode ratio sum x",
    );
    assert_close(
        r1.combined.mass_ratio_sum,
        1.0,
        1e-9,
        "all-mode ratio sum y",
    );
    // dof 顺序：节点 1..3 × [ux, uy, rz]；node2: 3=ux,4=uy,5=rz；node3: 6=ux,7=uy,8=rz
    assert_eq!(r0.combined.displacements.len(), 9);
    assert_eq!(r1.combined.displacements.len(), 9);
    // 水平梁轴向/弯曲解耦：direction=0 仅 ux 非零；direction=1 仅 uy/rz 非零
    assert!(r0.combined.displacements[3] > 0.0);
    assert!(r0.combined.displacements[6] > 0.0);
    for g in [4usize, 5, 7, 8] {
        assert_eq!(r0.combined.displacements[g], 0.0, "dir 0 dof {g}");
    }
    assert_eq!(r1.combined.displacements[3], 0.0);
    assert_eq!(r1.combined.displacements[6], 0.0);
    assert!(r1.combined.displacements[4] > 0.0);
    assert!(r1.combined.displacements[7] > 0.0);
    // 方向不同 → 参与系数 / 基底剪力 / 位移不同；横向柔 → 顶层 uy > 轴向 ux
    let mut max_gamma_diff = 0.0f64;
    for i in 0..6 {
        max_gamma_diff = max_gamma_diff
            .max((r0.modes[i].participation_factor - r1.modes[i].participation_factor).abs());
    }
    assert!(
        max_gamma_diff > 0.1,
        "direction 0 vs 1 must yield different participation factors (max |ΔΓ| = {max_gamma_diff})"
    );
    assert!(
        (r0.combined.base_shear - r1.combined.base_shear).abs() > 1e-3,
        "base shear differs by direction: {} vs {}",
        r0.combined.base_shear,
        r1.combined.base_shear
    );
    assert!(
        r1.combined.displacements[7] > r0.combined.displacements[6],
        "lateral tip displacement {} must exceed axial {}",
        r1.combined.displacements[7],
        r0.combined.displacements[6]
    );
    // direction 越界（ndf = 3）→ badArgs「out of range」
    let mut bad = opts(&spec, 3);
    bad.num_modes = Some(6);
    let e = m.response_spectrum(&bad).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("out of range"), "{e}");

    // 集中质量 2 单元梁：转动 dof 无质量（rank(M)=4：ux/uy × 2 节点）
    let mut ml = build_cantilever(2, false);
    let mut o_lumped = opts(&spec, 1);
    o_lumped.num_modes = Some(2);
    let rl = ml.response_spectrum(&o_lumped).unwrap();
    assert_eq!(rl.num_modes, 2);
    // 集中质量 2 单元：自由 uy 质量 = node2 (2.5+2.5) + node3 2.5 = 7.5（固定端节点质量不入自由子空间）
    assert_close(rl.total_mass, 7.5, 1e-10, "lumped M_tot y");
    // direction = 2（rz）无质量 → badArgs「no mass in direction」
    let mut o_rot = opts(&spec, 2);
    o_rot.num_modes = Some(2);
    let e = ml.response_spectrum(&o_rot).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("no mass in direction"), "{e}");
    // 默认 numModes = min(nfree=6, 6) = 6，但集中质量梁只有 4 个正特征值 → eigen 透传 badArgs
    let e = ml.response_spectrum(&opts(&spec, 1)).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(
        e.to_string().contains("positive generalized eigenvalues"),
        "{e}"
    );

    // 一致质量 4 单元梁：默认 numModes = min(nfree=12, 6) = 6；计入模态质量比 < 1
    let mut m4 = build_cantilever(4, true);
    let r4 = m4.response_spectrum(&opts(&spec, 1)).unwrap();
    assert_eq!(r4.num_modes, 6);
    assert_eq!(r4.modes.len(), 6);
    assert!(
        r4.combined.mass_ratio_sum > 0.5 && r4.combined.mass_ratio_sum < 1.0,
        "partial-mode ratio sum = {}",
        r4.combined.mass_ratio_sum
    );
    // 4 单元一致质量：自由 dof 的 M_tot_y = 156/420·2.5（首单元固定端侧）+ 3×2.5 = 59/7 ≈ 8.4286
    assert_close(r4.total_mass, 59.0 / 7.0, 1e-9, "M_tot 4el y");
    println!(
        "cantilever 2el: M_tot(dir0)={:.12} M_tot(dir1)={:.12} max|ΔΓ|={max_gamma_diff:.6} V(dir0)={:.12} V(dir1)={:.12} tip ux(dir0)={:.12} tip uy(dir1)={:.12} ratioSum(dir0)={:.12} ratioSum(dir1)={:.12}; lumped M_tot_y={:.12}; 4el default numModes={} ratioSum={:.12} M_tot_y={:.12}",
        r0.total_mass,
        r1.total_mass,
        r0.combined.base_shear,
        r1.combined.base_shear,
        r0.combined.displacements[6],
        r1.combined.displacements[7],
        r0.combined.mass_ratio_sum,
        r1.combined.mass_ratio_sum,
        rl.total_mass,
        r4.num_modes,
        r4.combined.mass_ratio_sum,
        r4.total_mass,
    );
}

#[test]
fn response_spectrum_error_paths_and_eigen_passthrough() {
    let mut sdof = build_sdof_truss(1.0);
    let spec = [(0.0, 0.3), (1.0, 0.3)];
    // numModes = 0 / 越界
    let mut o = opts(&spec, 0);
    o.num_modes = Some(0);
    let e = sdof.response_spectrum(&o).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("numModes must be >= 1"), "{e}");
    let mut o = opts(&spec, 0);
    o.num_modes = Some(2);
    let e = sdof.response_spectrum(&o).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("exceeds number of free dofs"), "{e}");
    // direction 越界（ndf = 2）
    let e = sdof.response_spectrum(&opts(&spec, 2)).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("out of range"), "{e}");
    // direction = 1（uy：两节点均固定）→ M_tot = 0 → badArgs「no mass in direction」
    let e = sdof.response_spectrum(&opts(&spec, 1)).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("no mass in direction"), "{e}");

    // damping：CQC 下 0 / 1 / 负 / >1 → badArgs；NaN/Inf → nonFinite
    for bad in [0.0, 1.0, -0.1, 1.5] {
        let mut oc = cqc_opts(&spec, 0, Some(bad));
        oc.num_modes = Some(1);
        let e = sdof.response_spectrum(&oc).unwrap_err();
        assert_eq!(e.code(), "badArgs", "damping = {bad}: {e}");
        assert!(e.to_string().contains("damping"), "{e}");
    }
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let e = sdof
            .response_spectrum(&cqc_opts(&spec, 0, Some(bad)))
            .unwrap_err();
        assert_eq!(e.code(), "nonFinite", "damping = {bad}: {e}");
    }
    // SRSS：合法 damping 校验后忽略（结果与默认逐位一致）；非法 damping 同样拒绝
    let base = sdof.response_spectrum(&opts(&spec, 0)).unwrap();
    let mut os = opts(&spec, 0);
    os.damping = Some(0.2);
    let same = sdof.response_spectrum(&os).unwrap();
    assert_eq!(same.damping, 0.2);
    assert_eq!(same.combine, SpectrumCombine::Srss);
    assert_eq!(same.combined.displacements, base.combined.displacements);
    assert_eq!(same.combined.base_shear, base.combined.base_shear);
    assert_eq!(same.modes[0].base_shear, base.modes[0].base_shear);
    let mut obad = opts(&spec, 0);
    obad.damping = Some(0.0);
    assert_eq!(sdof.response_spectrum(&obad).unwrap_err().code(), "badArgs");

    // 全固定 → no free dofs
    let mut fixed = Session::new(2, 2).unwrap();
    fixed.add_node(1, &[0.0, 0.0]).unwrap();
    fixed.fix_node(1, &[0, 1]).unwrap();
    let e = fixed.response_spectrum(&opts(&spec, 0)).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("no free dofs"), "{e}");

    // 无质量（M = 0）→ eigen 透传「mass matrix is zero」
    let mut nm = Session::new(2, 2).unwrap();
    nm.add_node(1, &[0.0, 0.0]).unwrap();
    nm.add_node(2, &[1.0, 0.0]).unwrap();
    nm.fix_node(1, &[0, 1]).unwrap();
    nm.fix_node(2, &[1]).unwrap();
    nm.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let e = nm.response_spectrum(&opts(&spec, 0)).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("mass matrix is zero"), "{e}");

    // 机构（K 奇异：无约束刚体模态）→ eigen 透传「not positive definite」
    let mut mech = Session::new(2, 2).unwrap();
    mech.add_node(1, &[0.0, 0.0]).unwrap();
    mech.add_node(2, &[1.0, 0.0]).unwrap();
    mech.set_node_mass(2, &[1.0, 0.0]).unwrap();
    mech.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let e = mech.response_spectrum(&opts(&spec, 0)).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("not positive definite"), "{e}");

    // 软化后切线 K 非正定（Concrete01 越过峰值）→ eigen 透传「not positive definite」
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
    ms.run_with(
        SolverKind::BandGeneral,
        7,
        Integrator::ArcLength { step: 0.003 },
        alg,
    )
    .unwrap();
    let e = ms.response_spectrum(&opts(&spec, 0)).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(
        e.to_string().contains("not positive definite"),
        "softening tangent: {e}"
    );

    // rigidDiaphragm → eigen 透传 unimplemented
    let mut md = Session::new(3, 6).unwrap();
    md.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    md.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
    md.add_node(3, &[0.0, 0.0, 1.0]).unwrap();
    md.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    md.set_node_mass(2, &[1.0, 1.0, 1.0, 0.0, 0.0, 0.0])
        .unwrap();
    md.rigid_diaphragm(2, 2, &[3]).unwrap();
    let e = md.response_spectrum(&opts(&spec, 0)).unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert!(e.to_string().contains("rigidDiaphragm"), "{e}");

    // 组合结果溢出为非有限 → nonFinite（Sa = 1e308：u = Sa/50，u² 溢出 → inf）
    let huge = [(0.0, 1.0e308)];
    let e = sdof.response_spectrum(&opts(&huge, 0)).unwrap_err();
    assert_eq!(e.code(), "nonFinite", "{e}");
    assert!(e.to_string().contains("responseSpectrum"), "{e}");
}

#[test]
fn response_spectrum_is_read_only_to_json_bitwise_and_eigen_unchanged() {
    // 冷启动：Truss 查询缓存 length=0、Concrete01 trial 状态未被 update 触及 →
    // responseSpectrum 在 Domain 克隆上装配 → toJSON() 逐位不变（含 -0.0 与几何缓存）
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
    let spec = [(0.0, 0.3), (0.1, 0.8), (0.5, 0.5), (2.0, 0.1)];
    let mut cold = build();
    let json_before = cold.to_json_string().unwrap();
    let v: serde_json::Value = serde_json::from_str(&json_before).unwrap();
    assert_eq!(v["elements"][0]["state"]["length"], 0.0);
    let res_cold = cold.response_spectrum(&opts(&spec, 0)).unwrap();
    assert!(res_cold.modes[0].eigenvalue > 0.0);
    assert_eq!(
        cold.to_json_string().unwrap(),
        json_before,
        "cold-start responseSpectrum must leave toJSON() bitwise identical"
    );
    assert_eq!(cold.time, 0.0);
    assert_eq!(cold.node_disp(2).unwrap(), vec![0.0, 0.0]);

    // 预热：先 systemMatrix() 同步 trial 状态（length=10）；eigen 与 responseSpectrum 前后逐位一致
    let mut warm = build();
    let _ = warm.system_matrix().unwrap();
    let json_warm = warm.to_json_string().unwrap();
    let vw: serde_json::Value = serde_json::from_str(&json_warm).unwrap();
    assert_eq!(vw["elements"][0]["state"]["length"], 10.0);
    let eig_before = warm.eigen(1).unwrap();
    let res_warm = warm.response_spectrum(&opts(&spec, 0)).unwrap();
    let eig_after = warm.eigen(1).unwrap();
    assert_eq!(
        warm.to_json_string().unwrap(),
        json_warm,
        "warm responseSpectrum must leave toJSON() bitwise identical"
    );
    // eigen 行为不变：调用前后特征值逐位一致；responseSpectrum 的 λ 与 eigen 一致
    assert_eq!(eig_before.eigenvalues, eig_after.eigenvalues);
    assert_eq!(res_warm.modes[0].eigenvalue, eig_before.eigenvalues[0]);
    assert_close(
        res_warm.modes[0].omega,
        eig_before.frequencies[0],
        1e-15,
        "omega matches eigen",
    );
    assert_close(
        res_warm.modes[0].period,
        eig_before.periods[0],
        1e-15,
        "period matches eigen",
    );
}
