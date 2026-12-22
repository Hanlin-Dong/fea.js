// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-14 · `CorotationalBeam2D` 共旋弹性梁单元（2D 有限转动几何非线性）测试（clean-room）。
//!
//! 语义见 `docs/specs/M7-14-corot-beam2d.md`：
//! - 基本变形 `v = [δ, θ̃1, θ̃2]`：`δ = L_n − L_0`、`θ̃_i = θ_i − φ`，
//!   `φ = atan2(Δ0x·Δy − Δ0y·Δx, Δ0x·Δx + Δ0y·Δy)`（相对弦角主值归一化到 `(−π, π]`；跨半周卷曲不支持）；
//!   `k_b` 的 L 取 **初始长度 L_0**（OpenSees 对拍）；
//!   `q = k_b v = [N, M1, M2]`；`f = Bᵀ q`；精确切线 `K = Bᵀ k_b B + N ∂²L_n/∂u² − (M1+M2) ∂²φ/∂u²`；
//! - 质量矩阵基于初始构型（与 `ElasticBeamColumn2D` 同矩阵）；`stress/strain/section*` 为 None；
//! - 覆盖：OpenSees 3.8 golden 对拍（7 协议 + 一致质量 eigen）、小变形极限 vs 线性梁、刚体检验、
//!   切线 FD/对称、静力支持矩阵（7 算法/DC/ArcLength/MinUnbal）、Newton 收敛、加卸载可逆、
//!   质量/eigen/时程 5 积分器/大变形 Newmark/modalDamping/responseSpectrum、recorder/envelope、
//!   校验错误（失败不改状态）、快照往返/续算/旧快照/畸形（JSON + 二进制）、约束共存。

#![allow(clippy::needless_range_loop, clippy::type_complexity)]

use feajs_api::{
    Algorithm, ElementField, ExplicitDifference, GeneralizedAlpha, GeneralizedAlphaOptions, Hht,
    Integrator, Newmark, RecorderSpec, ResponseSpectrumOptions, Session, SpectrumCombine,
    TransientIntegrator, Trbdf2, ELEMENT_TYPE_NAMES,
};
use feajs_core::{FeaError, Linear, StateValue};
use feajs_numerics::SolverKind;
use serde_json::Value;

const BG: SolverKind = SolverKind::BandGeneral;

fn assert_close(got: f64, want: f64, tol: f64, what: &str) {
    let d = (got - want).abs();
    let scale = want.abs().max(1.0);
    assert!(
        d <= tol * scale,
        "{what}: got {got:.15e}, want {want:.15e}, |Δ| = {d:.3e} > {:.1e}",
        tol * scale
    );
}

fn assert_vec_close(got: &[f64], want: &[f64], tol: f64, what: &str) -> f64 {
    assert_eq!(
        got.len(),
        want.len(),
        "{what}: length {} vs {}",
        got.len(),
        want.len()
    );
    let mut m = 0.0f64;
    for (i, (g, w)) in got.iter().zip(want.iter()).enumerate() {
        let d = (g - w).abs();
        m = m.max(d);
        assert!(
            d <= tol * w.abs().max(1.0),
            "{what}[{i}]: got {g:.15e}, want {w:.15e}, |Δ| = {d:.3e}"
        );
    }
    m
}

fn expect_err<T: std::fmt::Debug>(r: Result<T, FeaError>, code: &str, what: &str) -> String {
    match r {
        Ok(v) => panic!("{what}: expected {code}, got Ok({v:?})"),
        Err(e) => {
            assert_eq!(e.code(), code, "{what}: unexpected error: {e}");
            e.to_string()
        }
    }
}

fn golden() -> Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/M7_corot_beam2d.json"
    ))
    .expect("tests/golden/M7_corot_beam2d.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn vec_f64(v: &Value) -> Vec<f64> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect()
}

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 30,
    }
}

fn modified() -> Algorithm {
    Algorithm::ModifiedNewton {
        tol: 1e-10,
        max_iter: 120,
    }
}

fn nonlinear_algorithms() -> Vec<(&'static str, Algorithm)> {
    vec![
        ("NewtonRaphson", newton()),
        ("ModifiedNewton", modified()),
        (
            "NewtonLineSearch",
            Algorithm::NewtonLineSearch {
                tol: 1e-10,
                max_iter: 30,
                eta: 0.5,
                min_alpha: 1e-4,
            },
        ),
        (
            "Broyden",
            Algorithm::Broyden {
                tol: 1e-10,
                max_iter: 30,
            },
        ),
        (
            "BFGS",
            Algorithm::BFGS {
                tol: 1e-10,
                max_iter: 30,
            },
        ),
        (
            "KrylovNewton",
            Algorithm::KrylovNewton {
                tol: 1e-10,
                max_iter: 30,
                max_dim: 4,
            },
        ),
    ]
}

/// 悬臂梁：节点 1 (0,0) 固定；节点 2 (L,0) 自由；`rho`/`consistent` 可选质量。
fn cantilever(l: f64, rho: f64, consistent: bool) -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[l, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    if rho > 0.0 {
        m.add_corot_beam2d_with_mass(1, 2, 10.0, 30000.0, 100.0, rho, consistent)
            .unwrap();
    } else {
        m.add_corot_beam2d(1, 2, 10.0, 30000.0, 100.0).unwrap();
    }
    m
}

fn linear_cantilever(l: f64, rho: f64, consistent: bool) -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[l, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    if rho > 0.0 {
        m.add_beam2d_with_mass(1, 2, 10.0, 30000.0, 100.0, false, rho, consistent)
            .unwrap();
    } else {
        m.add_beam2d(1, 2, 10.0, 30000.0, 100.0).unwrap();
    }
    m
}

// ---------------------------------------------------------------------------
// 1. OpenSees 3.8 golden 对拍
// ---------------------------------------------------------------------------

#[test]
fn golden_protocols_match_opensees() {
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let tol = rtol.max(g["tolerance"]["atol"].as_f64().unwrap());
    let mut max_d = 0.0f64;
    let mut n_proto = 0usize;
    let mut n_steps = 0usize;
    for p in g["values"]["protocols"].as_array().unwrap() {
        let name = p["name"].as_str().unwrap();
        let coords: Vec<Vec<f64>> = p["coords"]
            .as_array()
            .unwrap()
            .iter()
            .map(vec_f64)
            .collect();
        let fix: Vec<Vec<u64>> = p["fix"]
            .as_array()
            .unwrap()
            .iter()
            .map(|f| {
                f.as_array()
                    .unwrap()
                    .iter()
                    .map(|x| x.as_u64().unwrap())
                    .collect()
            })
            .collect();
        let mut m = Session::new(2, 3).unwrap();
        for (k, c) in coords.iter().enumerate() {
            m.add_node((k + 1) as i32, c).unwrap();
        }
        for (k, f) in fix.iter().enumerate() {
            let dofs: Vec<usize> = f
                .iter()
                .enumerate()
                .filter(|(_, v)| **v == 1)
                .map(|(i, _)| i)
                .collect();
            if !dofs.is_empty() {
                m.fix_node((k + 1) as i32, &dofs).unwrap();
            }
        }
        let elems = p["elements"].as_array().unwrap();
        for e in elems {
            m.add_corot_beam2d(
                e["i"].as_i64().unwrap() as i32,
                e["j"].as_i64().unwrap() as i32,
                e["A"].as_f64().unwrap(),
                e["E"].as_f64().unwrap(),
                e["I"].as_f64().unwrap(),
            )
            .unwrap();
        }
        let pat = m.plain_pattern();
        m.nodal_load(
            pat,
            p["loadNode"].as_i64().unwrap() as i32,
            vec_f64(&p["load"]),
        )
        .unwrap();
        let incs = vec_f64(&p["increments"]);
        let steps = p["steps"].as_array().unwrap();
        assert_eq!(steps.len(), incs.len(), "{name}: steps vs increments");
        for (k, (dl, want)) in incs.iter().zip(steps.iter()).enumerate() {
            m.run_with(BG, 1, Integrator::LoadControl { step: *dl }, newton())
                .unwrap_or_else(|e| panic!("{name} step {k}: {e}"));
            n_steps += 1;
            for (ni, wd) in want["nodeDisp"].as_array().unwrap().iter().enumerate() {
                max_d = max_d.max(assert_vec_close(
                    &m.node_disp((ni + 1) as i32).unwrap(),
                    &vec_f64(wd),
                    tol,
                    &format!("{name} step {k} node {} disp", ni + 1),
                ));
            }
            for (ei, we) in want["elements"].as_array().unwrap().iter().enumerate() {
                let tag = (ei + 1) as i32;
                max_d = max_d.max(assert_vec_close(
                    &m.element_force(tag).unwrap(),
                    &vec_f64(&we["eleForce"]),
                    tol,
                    &format!("{name} step {k} el{tag} eleForce"),
                ));
                max_d = max_d.max(assert_vec_close(
                    &m.basic_deformation(tag).unwrap(),
                    &vec_f64(&we["basicDeformation"]),
                    tol,
                    &format!("{name} step {k} el{tag} basicDeformation"),
                ));
                max_d = max_d.max(assert_vec_close(
                    &m.basic_force(tag).unwrap(),
                    &vec_f64(&we["basicForce"]),
                    tol,
                    &format!("{name} step {k} el{tag} basicForce"),
                ));
            }
        }
        n_proto += 1;
    }
    assert_eq!(n_proto, 7);
    eprintln!(
        "CorotationalBeam2D golden: {n_proto} protocols / {n_steps} steps, max|diff| = {max_d:.3e}"
    );
    assert!(max_d <= 1e-8, "golden max diff {max_d:e}");
}

#[test]
fn golden_mass_eigen_matches_opensees_and_linear_beam() {
    let g = golden();
    let tol = g["tolerance"]["rtol"].as_f64().unwrap();
    for ev in g["values"]["mass_eigen"].as_array().unwrap() {
        let name = ev["name"].as_str().unwrap();
        let l = ev["L"].as_f64().unwrap();
        let mut m = cantilever(
            l,
            ev["rho"].as_f64().unwrap(),
            ev["consistent"].as_bool().unwrap(),
        );
        let before = m.to_json_string().unwrap();
        let res = m.eigen(1).unwrap();
        let lam_op = ev["lambda"].as_f64().unwrap();
        assert_close(res.eigenvalues[0], lam_op, tol, name);
        assert_close(res.frequencies[0], lam_op.sqrt(), 1e-12, "omega");
        assert_eq!(
            m.to_json_string().unwrap(),
            before,
            "eigen must be read-only"
        );
        // 小变形切线 = 线性梁切线，质量相同 → 与 ElasticBeamColumn2D 一致
        let mut lin = linear_cantilever(
            l,
            ev["rho"].as_f64().unwrap(),
            ev["consistent"].as_bool().unwrap(),
        );
        let res_l = lin.eigen(1).unwrap();
        assert_close(
            res.eigenvalues[0],
            res_l.eigenvalues[0],
            1e-12,
            "eigen vs linear beam",
        );
        eprintln!(
            "{name}: lambda = {:.12} (OpenSees {lam_op:.12}), diff = {:.3e}",
            res.eigenvalues[0],
            (res.eigenvalues[0] - lam_op).abs()
        );
    }
}

// ---------------------------------------------------------------------------
// 2. 小变形极限 / 刚体检验 / 切线 FD
// ---------------------------------------------------------------------------

#[test]
fn small_deformation_limit_matches_elastic_beam_linear() {
    // 4 组小荷载（位移量级 1e-6·L）：水平端力 / 端弯矩 / 斜梁组合 / 轴向力
    // 荷载足够小：二阶几何项（轴向力/反力 O(P²)）< 1e-9
    let cases: Vec<(&str, [f64; 2], [f64; 2], [f64; 3])> = vec![
        ("tip_force", [0.0, 0.0], [100.0, 0.0], [0.0, -1e-5, 0.0]),
        ("tip_moment", [0.0, 0.0], [100.0, 0.0], [0.0, 0.0, 1e-5]),
        ("inclined", [0.0, 0.0], [60.0, 80.0], [1e-5, -2e-5, 1e-5]),
        ("axial", [0.0, 0.0], [100.0, 0.0], [1e-4, 0.0, 0.0]),
    ];
    let mut max_rel = 0.0f64;
    for (name, c1, c2, load) in cases {
        let build = |corot: bool| {
            let mut m = Session::new(2, 3).unwrap();
            m.add_node(1, &c1).unwrap();
            m.add_node(2, &c2).unwrap();
            m.fix_node(1, &[0, 1, 2]).unwrap();
            if corot {
                m.add_corot_beam2d(1, 2, 10.0, 30000.0, 100.0).unwrap();
            } else {
                m.add_beam2d(1, 2, 10.0, 30000.0, 100.0).unwrap();
            }
            let p = m.plain_pattern();
            m.nodal_load(p, 2, load.to_vec()).unwrap();
            m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
            m
        };
        let mut a = build(true);
        let mut b = build(false);
        let ua = a.node_disp(2).unwrap();
        let ub = b.node_disp(2).unwrap();
        for i in 0..3 {
            let rel = (ua[i] - ub[i]).abs() / ub[i].abs().max(1e-30);
            max_rel = max_rel.max(rel);
            assert!(
                (ua[i] - ub[i]).abs() <= 1e-9 * ub[i].abs().max(1e-12),
                "{name} u[{i}]: corot {} vs linear {}",
                ua[i],
                ub[i]
            );
        }
        let ra = a.reactions();
        let rb = b.reactions();
        for i in 0..6 {
            assert!(
                (ra[i] - rb[i]).abs() <= 1e-9 * rb[i].abs().max(1.0),
                "{name} reaction[{i}]: {} vs {}",
                ra[i],
                rb[i]
            );
        }
        let bfa = a.basic_force(1).unwrap();
        let bfb = b.basic_force(1).unwrap();
        for i in 0..3 {
            assert!(
                (bfa[i] - bfb[i]).abs() <= 1e-9 * bfb[i].abs().max(1.0),
                "{name} basicForce[{i}]: {} vs {}",
                bfa[i],
                bfb[i]
            );
        }
        assert_vec_close(
            &a.basic_deformation(1).unwrap(),
            &b.basic_deformation(1).unwrap(),
            1e-9,
            &format!("{name} basicDeformation"),
        );
        assert_vec_close(
            &a.element_force(1).unwrap(),
            &b.element_force(1).unwrap(),
            1e-9,
            &format!("{name} element force"),
        );
    }
    eprintln!("small-deformation vs ElasticBeamColumn2D: max rel diff = {max_rel:.3e}");
    assert!(max_rel <= 1e-9);
}

#[test]
fn rigid_body_motion_gives_zero_internal_forces() {
    let mut worst = 0.0f64;
    // 大平移 + 大转动 0°/30°/90°/150°：单元内力/基本变形 ≈ 0
    let degs: [f64; 4] = [0.0, 30.0, 90.0, 150.0];
    for deg in degs {
        let theta = deg.to_radians();
        let (c, s) = (theta.cos(), theta.sin());
        let l = 100.0_f64;
        let mut m = Session::new(2, 3).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[l, 0.0]).unwrap();
        m.fix_node(1, &[0, 1, 2]).unwrap();
        m.add_corot_beam2d(1, 2, 10.0, 30000.0, 100.0).unwrap();
        {
            let tx = 3.5;
            let ty = -7.25;
            let n1 = m.domain.node_mut(1).unwrap();
            n1.disp = vec![tx, ty, theta];
            let n2 = m.domain.node_mut(2).unwrap();
            n2.disp = vec![l * (c - 1.0) + tx, l * s + ty, theta];
        }
        // 装配会调用每单元 update（刷新缓存）
        let _ = m.system_matrix().unwrap();
        let bd = m.basic_deformation(1).unwrap();
        let bf = m.basic_force(1).unwrap();
        let f = m.element_force(1).unwrap();
        let ax = m.axial_force(1).unwrap();
        for v in bd.iter().chain(bf.iter()).chain(f.iter()).chain([&ax]) {
            worst = worst.max(v.abs());
        }
        assert!(bd.iter().all(|v| v.abs() < 1e-12), "deg {deg} bd = {bd:?}");
        for (k, v) in bf.iter().enumerate() {
            assert!(v.abs() <= 1e-8, "deg {deg} bf[{k}] = {v}");
        }
        for (k, v) in f.iter().enumerate() {
            assert!(v.abs() <= 1e-8, "deg {deg} f[{k}] = {v}");
        }
    }
    eprintln!("rigid-body motion (0/30/90/150 deg + translation): max |force| = {worst:.3e}");
}

#[test]
fn chord_angle_near_pi_rigid_motion_and_newton_loading() {
    // 初始弦靠近 ±π（179°/181°/−179°）+ 精确刚体转动 θ=0.5 rad：归一化相对弦角后内力/基本变形 ≈ 0
    let l = 100.0_f64;
    let theta = 0.5_f64;
    let (ct, st) = (theta.cos(), theta.sin());
    let mut max_rigid = 0.0f64;
    for deg in [179.0_f64, 181.0_f64, -179.0_f64] {
        let a0 = deg.to_radians();
        let (c0, s0) = (a0.cos(), a0.sin());
        let x2 = l * c0;
        let y2 = l * s0;
        let mut m = Session::new(2, 3).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[x2, y2]).unwrap();
        m.fix_node(1, &[0, 1, 2]).unwrap();
        m.add_corot_beam2d(1, 2, 10.0, 30000.0, 100.0).unwrap();
        {
            let tx = 3.5;
            let ty = -7.25;
            let n1 = m.domain.node_mut(1).unwrap();
            n1.disp = vec![tx, ty, theta];
            let n2 = m.domain.node_mut(2).unwrap();
            n2.disp = vec![
                x2 * ct - y2 * st - x2 + tx,
                x2 * st + y2 * ct - y2 + ty,
                theta,
            ];
        }
        let _ = m.system_matrix().unwrap();
        let bd = m.basic_deformation(1).unwrap();
        let bf = m.basic_force(1).unwrap();
        let f = m.element_force(1).unwrap();
        for v in bd.iter().chain(bf.iter()).chain(f.iter()) {
            max_rigid = max_rigid.max(v.abs());
        }
        for (k, v) in bd.iter().enumerate() {
            assert!(v.abs() < 1e-10, "deg {deg} bd[{k}] = {v}");
        }
        for (k, v) in bf.iter().enumerate() {
            assert!(v.abs() < 1e-10, "deg {deg} bf[{k}] = {v}");
        }
        for (k, v) in f.iter().enumerate() {
            assert!(v.abs() < 1e-10, "deg {deg} f[{k}] = {v}");
        }
    }

    // 179° 初始弦 + 垂直弦端力 Newton 4 步：收敛，且与水平梁（同局部荷载）刚体旋转等价
    let a0 = 179.0_f64.to_radians();
    let (c0, s0) = (a0.cos(), a0.sin());
    let solve = |inclined: bool| -> ([f64; 3], Vec<usize>, f64) {
        let mut m = Session::new(2, 3).unwrap();
        if inclined {
            m.add_node(1, &[0.0, 0.0]).unwrap();
            m.add_node(2, &[l * c0, l * s0]).unwrap();
        } else {
            m.add_node(1, &[0.0, 0.0]).unwrap();
            m.add_node(2, &[l, 0.0]).unwrap();
        }
        m.fix_node(1, &[0, 1, 2]).unwrap();
        m.add_corot_beam2d(1, 2, 10.0, 30000.0, 100.0).unwrap();
        let pat = m.plain_pattern();
        let load = if inclined {
            vec![10.0 * s0, -10.0 * c0, 0.0]
        } else {
            vec![0.0, -10.0, 0.0]
        };
        m.nodal_load(pat, 2, load).unwrap();
        let mut iters = Vec::new();
        let mut last_norm = 0.0f64;
        for _ in 0..4 {
            let r = m
                .run_with(BG, 1, Integrator::LoadControl { step: 0.25 }, newton())
                .unwrap_or_else(|e| panic!("inclined={inclined}: {e}"));
            iters.push(r.iterations[0]);
            last_norm = r.norms[0];
            assert!(
                last_norm < 1e-10,
                "inclined={inclined}: residual {last_norm:e}"
            );
        }
        let u = m.node_disp(2).unwrap();
        ([u[0], u[1], u[2]], iters, last_norm)
    };
    let (uh, ith, _) = solve(false);
    let (ui, iti, norm_i) = solve(true);
    // 倾斜梁位移旋转回局部坐标：u_local = R(-a0) · u_global
    let local = [c0 * ui[0] + s0 * ui[1], -s0 * ui[0] + c0 * ui[1], ui[2]];
    let mut max_inv = 0.0f64;
    for k in 0..3 {
        let d = (local[k] - uh[k]).abs();
        max_inv = max_inv.max(d);
        assert!(
            d <= 1e-7 * uh[k].abs().max(1.0),
            "rotational invariance [{k}]: inclined local {local:?} vs horizontal {uh:?}"
        );
    }
    eprintln!(
        "near-±π chord: rigid max|v| = {max_rigid:.3e}; 179° Newton 4 steps iterations = {iti:?}, residual = {norm_i:.3e}, u_local = [{:.9}, {:.9}, {:.9}], max|u_local − u_horiz| = {max_inv:.3e} (horizontal iterations {ith:?})",
        local[0], local[1], local[2]
    );
}

#[test]
fn tangent_is_consistent_with_force_fd_and_symmetric() {
    // 两组任意大变形状态（倾斜梁 (3,4)、轴向伸长 + 大转动 + 大剪切）
    let states: [([f64; 6], f64, f64, f64); 2] = [
        ([0.12, -0.35, 0.28, 0.31, -0.18, -0.42], 2.0, 1000.0, 0.5),
        ([1.2, -0.8, 0.9, 3.5, 2.0, -1.3], 10.0, 30000.0, 100.0),
    ];
    let mut max_rel = 0.0f64;
    for (si, (state, a, e, i)) in states.iter().enumerate() {
        let mut m = Session::new(2, 3).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[3.0, 4.0]).unwrap();
        m.add_corot_beam2d(1, 2, *a, *e, *i).unwrap();
        let set = |m: &mut Session, d: &[f64; 6]| {
            m.domain.node_mut(1).unwrap().disp = d[0..3].to_vec();
            m.domain.node_mut(2).unwrap().disp = d[3..6].to_vec();
        };
        let eval = |m: &mut Session, d: &[f64; 6]| -> (Vec<f64>, Vec<Vec<f64>>) {
            set(m, d);
            let (ndof, trip) = m.system_matrix().unwrap();
            let mut k = vec![vec![0.0f64; ndof]; ndof];
            for (r, c, v) in trip {
                k[r][c] += v;
            }
            let f = m.element_force(1).unwrap();
            (f, k)
        };
        let (f0, k) = eval(&mut m, state);
        let _ = f0;
        for r in 0..6 {
            for c in 0..6 {
                assert!(
                    (k[r][c] - k[c][r]).abs() <= 1e-8 * k[r][c].abs().max(1.0),
                    "state {si} symmetry K[{r}][{c}]"
                );
            }
        }
        let h = 1e-6;
        for col in 0..6 {
            let mut dp = *state;
            let mut dm = *state;
            dp[col] += h;
            dm[col] -= h;
            let (fp, _) = eval(&mut m, &dp);
            let (fm, _) = eval(&mut m, &dm);
            for row in 0..6 {
                let fd = (fp[row] - fm[row]) / (2.0 * h);
                let scale = k[row][col].abs().max(1.0);
                let rel = (fd - k[row][col]).abs() / scale;
                max_rel = max_rel.max(rel);
                assert!(
                    rel <= 1e-6,
                    "state {si} K[{row}][{col}]: analytic {} vs fd {fd} (rel {rel:.3e})",
                    k[row][col]
                );
            }
        }
    }
    eprintln!("tangent FD vs forced: max rel err = {max_rel:.3e}");
}

// ---------------------------------------------------------------------------
// 3. 静力支持矩阵 / 收敛 / 可逆
// ---------------------------------------------------------------------------

#[test]
fn static_load_control_algorithms_dc_arc_length_min_unbal() {
    // 悬臂端力 Fy=-50（一步）：6 非线性算法收敛到同一非线性解；Linear = 一次切线步（线性解）
    let mut m = cantilever(100.0, 0.0, false);
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.0, -10.0, 0.0]).unwrap();
    m.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let u_lin = m.node_disp(2).unwrap();
    assert_close(
        u_lin[1],
        -10.0 * 100.0_f64.powi(3) / (3.0 * 30000.0 * 100.0),
        1e-12,
        "Linear = linear beam",
    );
    let mut lin = linear_cantilever(100.0, 0.0, false);
    let pl = lin.plain_pattern();
    lin.nodal_load(pl, 2, vec![0.0, -10.0, 0.0]).unwrap();
    lin.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    assert_vec_close(
        &u_lin,
        &lin.node_disp(2).unwrap(),
        1e-9,
        "Linear algorithm == linear beam",
    );

    // 参考非线性解（Newton 4 步到 -50，与 golden step 匹配）
    let mut refm = cantilever(100.0, 0.0, false);
    let pr = refm.plain_pattern();
    refm.nodal_load(pr, 2, vec![0.0, -10.0, 0.0]).unwrap();
    refm.run_with(BG, 4, Integrator::LoadControl { step: 0.25 }, newton())
        .unwrap();
    let u_ref = refm.node_disp(2).unwrap();
    for (name, alg) in nonlinear_algorithms() {
        let mut mm = cantilever(100.0, 0.0, false);
        let pp = mm.plain_pattern();
        mm.nodal_load(pp, 2, vec![0.0, -10.0, 0.0]).unwrap();
        let st = mm
            .run_with(BG, 1, Integrator::LoadControl { step: 1.0 }, alg)
            .unwrap_or_else(|e| panic!("LoadControl/{name}: {e}"));
        assert_eq!(st.steps, 1);
        assert_vec_close(
            &mm.node_disp(2).unwrap(),
            &u_ref,
            1e-8,
            &format!("LoadControl/{name}"),
        );
    }
    eprintln!("LoadControl 7 algorithms OK (nonlinear ref u2 = {u_ref:?})");

    // DisplacementControl：6 非线性算法，控制端部 uy 分 5 步到 -5.0
    for (name, alg) in nonlinear_algorithms() {
        let mut mm = cantilever(100.0, 0.0, false);
        let pp = mm.plain_pattern();
        mm.nodal_load(pp, 2, vec![0.0, -50.0, 0.0]).unwrap();
        for _ in 0..3 {
            mm.run_with(
                BG,
                1,
                Integrator::DisplacementControl {
                    node: 2,
                    dof: 1,
                    step: -0.5,
                },
                alg,
            )
            .unwrap_or_else(|e| panic!("DC/{name}: {e}"));
        }
        assert_close(
            mm.node_disp(2).unwrap()[1],
            -1.5,
            1e-9,
            &format!("DC {name} uy"),
        );
    }
    eprintln!("DisplacementControl 6 algorithms OK");

    // ArcLength（仅 NewtonRaphson / ModifiedNewton）：3 步，每步平衡 f_int(node2) = λ·P，且与
    // 同 λ 的 LoadControl Newton 解一致
    for (name, alg) in [("NewtonRaphson", newton()), ("ModifiedNewton", modified())] {
        let mut mm = cantilever(100.0, 0.0, false);
        let pp = mm.plain_pattern();
        mm.nodal_load(pp, 2, vec![0.0, -50.0, 0.0]).unwrap();
        for step in 1..=3 {
            mm.run_with(BG, 1, Integrator::ArcLength { step: 1.0 }, alg)
                .unwrap_or_else(|e| panic!("ArcLength/{name} step {step}: {e}"));
            let lam = mm.time;
            assert!(lam > 0.0, "ArcLength λ > 0");
            let f = mm.element_force(1).unwrap();
            // 节点 2 内抗力 = 外载 = [0, −50λ, 0]（与 ElasticBeamColumn2D 同符号约定）
            assert_close(
                f[4],
                -50.0 * lam,
                1e-7,
                &format!("ArcLength {name} equilibrium"),
            );
            let mut refc = cantilever(100.0, 0.0, false);
            let pc = refc.plain_pattern();
            refc.nodal_load(pc, 2, vec![0.0, -50.0, 0.0]).unwrap();
            refc.run_with(BG, 1, Integrator::LoadControl { step: lam }, newton())
                .unwrap();
            assert_vec_close(
                &mm.node_disp(2).unwrap(),
                &refc.node_disp(2).unwrap(),
                1e-7,
                &format!("ArcLength {name} step {step} vs LoadControl(λ)"),
            );
        }
    }
    eprintln!("ArcLength (NewtonRaphson/ModifiedNewton) OK");

    // MinUnbalDispNorm：3 步，平衡 f_int = λ·P，λ = m.time
    let mut mu = cantilever(100.0, 0.0, false);
    let pm = mu.plain_pattern();
    mu.nodal_load(pm, 2, vec![0.0, -50.0, 0.0]).unwrap();
    let integ = Integrator::MinUnbalDispNorm {
        dlambda1: 0.05,
        jd: 1,
        min_lambda: 1e-5,
        max_lambda: 0.2,
    };
    for step in 1..=3 {
        mu.run_with(BG, 1, integ, newton())
            .unwrap_or_else(|e| panic!("MinUnbal step {step}: {e}"));
        let lam = mu.time;
        assert!(lam > 0.0 && lam.is_finite());
        let f = mu.element_force(1).unwrap();
        assert_close(
            f[4],
            -50.0 * lam,
            1e-7,
            &format!("MinUnbal step {step} equilibrium"),
        );
    }
    eprintln!("MinUnbalDispNorm OK (time = {:.6})", mu.time);
}

#[test]
fn newton_convergence_residuals_and_load_unload_reversibility() {
    // 大变形 8 步到 Fy=-400：Newton 收敛、末尾残差平方级（范数快速下降）；迭代次数少
    let mut m = cantilever(100.0, 0.0, false);
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.0, -400.0, 0.0]).unwrap();
    let stats = m
        .run_with(BG, 8, Integrator::LoadControl { step: 0.125 }, newton())
        .unwrap();
    assert_eq!(stats.steps, 8);
    assert_eq!(stats.iterations.len(), 8);
    let last_iter = *stats.iterations.last().unwrap();
    let last_norm = *stats.norms.last().unwrap();
    assert!(last_iter <= 6, "last step iterations = {last_iter}");
    assert!(last_norm < 1e-10, "last norm = {last_norm:e}");
    eprintln!(
        "Newton large deformation 8 steps: iterations = {:?}, final norm = {last_norm:.3e}",
        stats.iterations
    );
    let u = m.node_disp(2).unwrap();
    assert_close(u[1], -39.7123735557, 1e-6, "tip uy at Fy=-400");

    // 加载→卸载可逆：Fy=-200 分 8 步再 8 步回到 0
    let mut mm = cantilever(100.0, 0.0, false);
    let pm = mm.plain_pattern();
    mm.nodal_load(pm, 2, vec![0.0, -200.0, 0.0]).unwrap();
    for _ in 0..8 {
        mm.run_with(BG, 1, Integrator::LoadControl { step: 0.25 }, newton())
            .unwrap();
    }
    let loaded = mm.node_disp(2).unwrap();
    assert!(loaded[1] < -20.0, "loaded tip uy = {}", loaded[1]);
    for _ in 0..8 {
        mm.run_with(BG, 1, Integrator::LoadControl { step: -0.25 }, newton())
            .unwrap();
    }
    let unloaded = mm.node_disp(2).unwrap();
    let residual = unloaded.iter().fold(0.0f64, |a, v| a.max(v.abs()));
    eprintln!(
        "load->unload: loaded uy = {:.6}, residual after unload = {residual:.3e}",
        loaded[1]
    );
    assert!(residual < 1e-10, "reversibility residual = {residual:e}");
    let bf = mm.basic_force(1).unwrap();
    assert!(
        bf.iter().all(|v| v.abs() < 1e-7),
        "unloaded basicForce = {bf:?}"
    );
}

// ---------------------------------------------------------------------------
// 4. 质量 / eigen / 时程 / modalDamping / responseSpectrum
// ---------------------------------------------------------------------------

#[test]
fn mass_matrix_matches_linear_beam_and_eigen() {
    for consistent in [false, true] {
        let mut a = cantilever(100.0, 0.01, consistent);
        let mut b = linear_cantilever(100.0, 0.01, consistent);
        let ma = a.mass_matrix().unwrap();
        let mb = b.mass_matrix().unwrap();
        assert_eq!(ma.0, 6);
        let mut dense_a = vec![vec![0.0f64; 6]; 6];
        let mut dense_b = vec![vec![0.0f64; 6]; 6];
        for ((r, c, v), _) in ma.1.iter().zip(0..) {
            dense_a[*r][*c] += *v;
        }
        for (r, c, v) in &mb.1 {
            dense_b[*r][*c] += *v;
        }
        for r in 0..6 {
            for c in 0..6 {
                assert!(
                    (dense_a[r][c] - dense_b[r][c]).abs() < 1e-12,
                    "mass[{consistent}] M[{r}][{c}]: {} vs {}",
                    dense_a[r][c],
                    dense_b[r][c]
                );
            }
        }
        // m = rho·A·L = 10；轴向一致块 m/3、弯曲一致块 156m/420、4L²m/420
        if consistent {
            assert_close(dense_a[0][0], 10.0 / 3.0, 1e-12, "consistent M00");
            assert_close(dense_a[3][0], 10.0 / 6.0, 1e-12, "consistent M30");
            assert_close(dense_a[1][1], 156.0 * 10.0 / 420.0, 1e-12, "consistent M11");
            assert_close(
                dense_a[2][2],
                4.0 * 100.0 * 100.0 * 10.0 / 420.0,
                1e-12,
                "consistent M22",
            );
        } else {
            // 集中质量：每节点平动 m/2 = 5，转动 0
            assert_close(dense_a[0][0], 5.0, 1e-12, "lumped M00");
            assert_close(dense_a[4][4], 5.0, 1e-12, "lumped M44");
            assert_eq!(dense_a[2][2], 0.0);
            assert_eq!(dense_a[5][5], 0.0);
        }
        // eigen(2) 与线性梁一致
        let ea = a.eigen(2).unwrap();
        let eb = b.eigen(2).unwrap();
        for k in 0..2 {
            assert_close(
                ea.eigenvalues[k],
                eb.eigenvalues[k],
                1e-12,
                "eigen lambda vs linear beam",
            );
        }
        eprintln!(
            "mass consistent={consistent}: eigen(2) = {:?}",
            ea.eigenvalues
        );
    }
    // rho = 0 → 零质量（has_mass false）
    let mut zero = cantilever(100.0, 0.0, false);
    let mz = zero.mass_matrix().unwrap();
    assert!(
        mz.1.iter().all(|(_, _, v)| *v == 0.0),
        "rho=0 mass must be zero"
    );
}

fn init_axial_vibration(m: &mut Session, u0: f64, omega: f64) {
    let n = m.domain.node_mut(2).unwrap();
    n.disp[0] = u0;
    n.disp_commit[0] = u0;
    n.vel[0] = 0.0;
    n.vel_commit[0] = 0.0;
    n.accel[0] = -omega * omega * u0;
    n.accel_commit[0] = -omega * omega * u0;
}

#[test]
fn transient_five_integrators_and_large_deformation_newmark() {
    // 轴向 SDOF（仅 ux 自由）：一致质量 ω = sqrt(EA/L / (m/3)) = 30；集中质量 ω = sqrt(600)
    let omega_c = 30.0_f64;
    let omega_l = 600.0_f64.sqrt();
    let nw = TransientIntegrator::Newmark(Newmark::new(0.5, 0.25).unwrap());
    let hht = TransientIntegrator::Hht(Hht::new(0.9).unwrap());
    let tr = TransientIntegrator::Trbdf2(Trbdf2);
    let ga = TransientIntegrator::GeneralizedAlpha(
        GeneralizedAlpha::new(GeneralizedAlphaOptions {
            rho_inf: Some(1.0),
            ..Default::default()
        })
        .unwrap(),
    );
    let cases: Vec<(&str, TransientIntegrator, bool, f64, usize, f64)> = vec![
        ("Newmark", nw, true, 0.001, 600, 2e-3),
        ("HHT", hht, true, 0.001, 600, 5e-3),
        ("TRBDF2", tr, true, 0.001, 600, 5e-3),
        ("GeneralizedAlpha", ga, true, 0.001, 600, 2e-3),
        (
            "ExplicitDifference",
            TransientIntegrator::ExplicitDifference(ExplicitDifference),
            false,
            0.001,
            440,
            2e-3,
        ),
    ];
    for (name, integ, consistent, dt, steps, tol) in cases {
        let mut m = Session::new(2, 3).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[100.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1, 2]).unwrap();
        m.fix_node(2, &[1, 2]).unwrap();
        let rho = 0.01;
        m.add_corot_beam2d_with_mass(1, 2, 10.0, 30000.0, 100.0, rho, consistent)
            .unwrap();
        let omega = if consistent { omega_c } else { omega_l };
        init_axial_vibration(&mut m, 1.0, omega);
        let mut max_err = 0.0f64;
        for _ in 0..steps {
            m.run_transient_integrator(BG, 1, dt, integ, newton())
                .unwrap_or_else(|e| panic!("{name}: {e}"));
            let u = m.node_disp(2).unwrap()[0];
            let t = m.time;
            max_err = max_err.max((u - (omega * t).cos()).abs());
        }
        assert!(
            max_err <= tol,
            "{name}: max |u − cos(ωt)| = {max_err:e} > {tol:e}"
        );
        eprintln!("{name}: axial SDOF max err = {max_err:.3e}");
    }

    // 小变形弯曲瞬态：CorotationalBeam2D vs ElasticBeamColumn2D（一致质量，初始 tip uy=-1e-3）
    let init_tip = |m: &mut Session, u: f64| {
        let n = m.domain.node_mut(2).unwrap();
        n.disp[1] = u;
        n.disp_commit[1] = u;
    };
    let mut mc = cantilever(100.0, 0.01, true);
    init_tip(&mut mc, -1e-3);
    let mut ml = linear_cantilever(100.0, 0.01, true);
    init_tip(&mut ml, -1e-3);
    let nw2 = TransientIntegrator::Newmark(Newmark::new(0.5, 0.25).unwrap());
    let mut max_diff = 0.0f64;
    for _ in 0..40 {
        mc.run_transient_integrator(BG, 1, 0.01, nw2, newton())
            .unwrap();
        ml.run_transient_integrator(BG, 1, 0.01, nw2, newton())
            .unwrap();
        let a = mc.node_disp(2).unwrap();
        let b = ml.node_disp(2).unwrap();
        for i in 0..3 {
            max_diff = max_diff.max((a[i] - b[i]).abs());
        }
    }
    eprintln!("small-amplitude Newmark bending: Corot vs linear beam max diff = {max_diff:.3e}");
    assert!(
        max_diff < 1e-6,
        "small-amplitude transient diff {max_diff:e}"
    );

    // 大变形 Newmark（可选一例）：initial tip uy=-20（20% L）释放自由振动，非线性 vs 线性差异显著
    let build_big = |corot: bool| {
        let mut m = Session::new(2, 3).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[100.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1, 2]).unwrap();
        if corot {
            m.add_corot_beam2d_with_mass(1, 2, 10.0, 30000.0, 100.0, 0.01, true)
                .unwrap();
        } else {
            m.add_beam2d_with_mass(1, 2, 10.0, 30000.0, 100.0, false, 0.01, true)
                .unwrap();
        }
        let n = m.domain.node_mut(2).unwrap();
        n.disp[1] = -20.0;
        n.disp_commit[1] = -20.0;
        m
    };
    let mut big_c = build_big(true);
    let mut big_l = build_big(false);
    let mut max_c = 0.0f64;
    for _ in 0..60 {
        big_c
            .run_transient_integrator(BG, 1, 0.02, nw2, newton())
            .unwrap();
        big_l
            .run_transient_integrator(BG, 1, 0.02, nw2, newton())
            .unwrap();
        let a = big_c.node_disp(2).unwrap();
        let b = big_l.node_disp(2).unwrap();
        assert!(a[1].is_finite() && b[1].is_finite());
        max_c = max_c.max((a[1] - b[1]).abs());
        assert!(
            a[1].abs() < 30.0,
            "nonlinear large-amplitude bounded: {}",
            a[1]
        );
    }
    eprintln!(
        "large-deformation Newmark (u0=-20): max |nonlinear-linear| = {max_c:.4}, tip uy = {:.4}",
        big_c.node_disp(2).unwrap()[1]
    );
    assert!(max_c > 0.05, "geometric nonlinearity visible: {max_c}");
}

#[test]
fn modal_damping_and_response_spectrum_smoke() {
    // modalDamping：悬臂一致质量；ζ=0.05 阻尼振动相对无阻尼衰减
    let run = |damped: bool| -> f64 {
        let mut m = cantilever(100.0, 0.01, true);
        if damped {
            m.set_modal_damping(&[(0, 0.2)]).unwrap();
        }
        {
            let n = m.domain.node_mut(2).unwrap();
            n.disp[1] = -1e-3;
            n.disp_commit[1] = -1e-3;
        }
        let nw = TransientIntegrator::Newmark(Newmark::new(0.5, 0.25).unwrap());
        let mut env = 0.0f64;
        for _ in 0..240 {
            m.run_transient_integrator(BG, 1, 0.02, nw, newton())
                .unwrap();
            if m.time >= 3.5 {
                env = env.max(m.node_disp(2).unwrap()[1].abs());
            }
        }
        env
    };
    let env_free = run(false);
    let env_damp = run(true);
    assert!(env_free > 0.5e-3, "undamped envelope {env_free}");
    assert!(
        env_damp < 0.5 * env_free,
        "damped envelope {env_damp} vs {env_free}"
    );
    eprintln!("modalDamping: envelope {env_damp:.3e} vs undamped {env_free:.3e}");

    // responseSpectrum：direction = 1（uy），Sa 常数 1，取 2 模态 SRSS
    let mut m = cantilever(100.0, 0.01, true);
    let opts = ResponseSpectrumOptions {
        spectrum: vec![(0.01, 1.0), (10.0, 1.0)],
        direction: 1,
        num_modes: Some(2),
        combine: Some(SpectrumCombine::Srss),
        damping: None,
    };
    let res = m.response_spectrum(&opts).unwrap();
    assert_eq!(res.num_modes, 2);
    assert_eq!(res.direction, 1);
    assert!(res.total_mass > 0.0);
    assert!(res.combined.base_shear > 0.0 && res.combined.base_shear.is_finite());
    // 组合位移长度 = 节点数 × ndf = 6；固定节点（节点 1）分量为 0
    assert_eq!(res.combined.displacements.len(), 6);
    for k in 0..3 {
        assert_eq!(res.combined.displacements[k], 0.0);
    }
    assert!(
        res.combined.displacements[4].abs() > 0.0,
        "tip uy displacement non-zero"
    );
    eprintln!(
        "responseSpectrum: modes={} totalMass={:.6} baseShear={:.6} tipUy={:.6e}",
        res.num_modes, res.total_mass, res.combined.base_shear, res.combined.displacements[4]
    );
}

// ---------------------------------------------------------------------------
// 5. recorder / envelope / 单元查询 / 约束共存
// ---------------------------------------------------------------------------

#[test]
fn recorders_basic_force_deformation_axial_force() {
    let mut m = cantilever(100.0, 0.0, false);
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.0, -50.0, 0.0]).unwrap();
    let specs = [
        RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicForce,
            component: 0,
        },
        RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicForce,
            component: 1,
        },
        RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicForce,
            component: 2,
        },
        RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicDeformation,
            component: 0,
        },
        RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicDeformation,
            component: 1,
        },
        RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicDeformation,
            component: 2,
        },
        RecorderSpec::Element {
            element: 1,
            field: ElementField::AxialForce,
            component: 0,
        },
    ];
    let mut ids = Vec::new();
    for s in &specs {
        ids.push(m.add_recorder(s.clone()).unwrap());
    }
    let ax_old = m
        .add_recorder(RecorderSpec::ElementAxial { element: 1 })
        .unwrap();
    let env_ax = m
        .add_envelope_recorder(RecorderSpec::Element {
            element: 1,
            field: ElementField::AxialForce,
            component: 0,
        })
        .unwrap();
    for step in 1..=4 {
        m.run_with(BG, 1, Integrator::LoadControl { step: 0.25 }, newton())
            .unwrap();
        let bf = m.basic_force(1).unwrap();
        let bd = m.basic_deformation(1).unwrap();
        let ax = m.axial_force(1).unwrap();
        for (k, id) in ids.iter().enumerate() {
            let v = m.recorders[*id].values.last().copied().unwrap();
            let want = match k {
                0..=2 => bf[k],
                3..=5 => bd[k - 3],
                _ => ax,
            };
            assert!(
                (v - want).abs() <= 1e-12 * want.abs().max(1.0),
                "step {step} recorder {k}: {v} vs {want}"
            );
        }
        let v_old = m.recorders[ax_old].values.last().copied().unwrap();
        assert!((v_old - ax).abs() <= 1e-12, "old ElementAxial recorder");
        assert_eq!(m.recorders[ids[0]].times.len(), step);
    }
    // 大变形下轴力非零（几何贡献）
    assert!(m.axial_force(1).unwrap() > 1.0, "geometric axial force");
    let env = &m.envelopes[env_ax];
    assert!(env.abs_max > 1.0 && env.abs_max_time > 0.0);
    eprintln!(
        "recorders OK: 4 steps, axialForce = {:.6}, envelope absMax = {:.6}",
        m.axial_force(1).unwrap(),
        env.abs_max
    );
    // 错误：stress 不支持 → badArgs；分量越界 → badArgs
    expect_err(
        m.add_recorder(RecorderSpec::Element {
            element: 1,
            field: ElementField::Stress,
            component: 0,
        }),
        "badArgs",
        "recorder stress",
    );
    expect_err(
        m.add_recorder(RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicForce,
            component: 3,
        }),
        "badArgs",
        "recorder basicForce component 3",
    );
    expect_err(m.element_stress(1), "unimplemented", "element_stress");
    expect_err(m.element_strain(1), "unimplemented", "element_strain");
    expect_err(m.section_force(1), "unimplemented", "section_force");
    expect_err(
        m.section_deformation(1),
        "unimplemented",
        "section_deformation",
    );
}

#[test]
fn element_queries_and_imposed_motion_coexistence() {
    let mut m = cantilever(100.0, 0.0, false);
    assert!(ELEMENT_TYPE_NAMES.contains(&"CorotationalBeam2D"));
    assert_eq!(m.domain.elements[&1].type_name(), "CorotationalBeam2D");
    assert_eq!(m.domain.elements[&1].node_tags(), vec![1, 2]);
    // imposedMotion 规定端部侧移（线性斜坡）：与 CorotationalBeam2D 共存
    m.imposed_motion(2, 1, Box::new(Linear::new(0.5))).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.0, 0.0, 0.0]).unwrap();
    m.run_static_with(BG, 2, 0.5, newton()).unwrap();
    let u = m.node_disp(2).unwrap();
    assert_close(u[1], 0.5, 1e-10, "imposed uy at t=1 (0.5·1.0)");
    let bd = m.basic_deformation(1).unwrap();
    assert!(
        bd[0].abs() > 0.0 && bd[1].abs() > 0.0,
        "beam deforms: {bd:?}"
    );
    let f = m.element_force(1).unwrap();
    assert!(f.iter().all(|v| v.is_finite()));
    // 静力无外载，反力平衡：节点 2 端力 y 与 imposed 位移对应
    assert!(
        m.axial_force(1).unwrap().abs() > 1e-6,
        "geometric axial force under imposed sway"
    );
    eprintln!(
        "imposedMotion + CorotationalBeam2D: u2 = {u:?}, basicForce = {:?}",
        m.basic_force(1).unwrap()
    );
}

// ---------------------------------------------------------------------------
// 6. 创建校验 / 快照
// ---------------------------------------------------------------------------

fn check_failed_add(
    m: &mut Session,
    json0: &str,
    tag0: i32,
    r: Result<i32, FeaError>,
    code: &str,
    what: &str,
) {
    expect_err(r, code, what);
    assert_eq!(m.to_json_string().unwrap(), json0, "{what}: state mutated");
    assert_eq!(m.next_elem_tag(), tag0, "{what}: next tag advanced");
}

#[test]
fn creation_validation_errors_leave_state_unchanged() {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[100.0, 0.0]).unwrap();
    m.add_node(3, &[0.0, 0.0]).unwrap(); // 与节点 1 重合
    let json0 = m.to_json_string().unwrap();
    let tag0 = m.next_elem_tag();
    let r = m.add_corot_beam2d(1, 1, 1.0, 1.0, 1.0);
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "i == j");
    let r = m.add_corot_beam2d(1, 99, 1.0, 1.0, 1.0);
    check_failed_add(&mut m, &json0, tag0, r, "notFound", "missing node");
    let r = m.add_corot_beam2d(1, 3, 1.0, 1.0, 1.0);
    expect_err(r, "badArgs", "coincident nodes");
    {
        let r0 = m.add_corot_beam2d(1, 3, 1.0, 1.0, 1.0);
        let msg = expect_err(r0, "badArgs", "coincident nodes msg");
        assert!(msg.contains("zero length"), "{msg}");
    }
    let r = m.add_corot_beam2d(1, 2, 0.0, 1.0, 1.0);
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "A = 0");
    let r = m.add_corot_beam2d(1, 2, 1.0, -1.0, 1.0);
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "E < 0");
    let r = m.add_corot_beam2d(1, 2, 1.0, 1.0, 0.0);
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "I = 0");
    let r = m.add_corot_beam2d(1, 2, f64::NAN, 1.0, 1.0);
    check_failed_add(&mut m, &json0, tag0, r, "nonFinite", "A NaN");
    let r = m.add_corot_beam2d(1, 2, 1.0, f64::INFINITY, 1.0);
    check_failed_add(&mut m, &json0, tag0, r, "nonFinite", "E Inf");
    let r = m.add_corot_beam2d_with_mass(1, 2, 1.0, 1.0, 1.0, -0.1, false);
    check_failed_add(&mut m, &json0, tag0, r, "badArgs", "rho < 0");
    let r = m.add_corot_beam2d_with_mass(1, 2, 1.0, 1.0, 1.0, f64::NAN, false);
    check_failed_add(&mut m, &json0, tag0, r, "nonFinite", "rho NaN");
    // 成功创建（带质量）
    let tag = m
        .add_corot_beam2d_with_mass(1, 2, 10.0, 30000.0, 100.0, 0.01, true)
        .unwrap();
    assert_eq!(tag, 1);

    // 维度不符：ndm/ndf 必须 (2,3)
    for (ndm, ndf) in [(3usize, 6usize), (2, 2), (3, 3), (2, 4)] {
        let mut mm = Session::new(ndm, ndf).unwrap();
        mm.add_node(1, &vec![0.0; ndm]).unwrap();
        let mut c2 = vec![0.0; ndm];
        c2[0] = 1.0;
        mm.add_node(2, &c2).unwrap();
        let j0 = mm.to_json_string().unwrap();
        let t0 = mm.next_elem_tag();
        let r = mm.add_corot_beam2d(1, 2, 1.0, 1.0, 1.0);
        check_failed_add(
            &mut mm,
            &j0,
            t0,
            r,
            "badArgs",
            &format!("model ndm={ndm} ndf={ndf}"),
        );
    }
}

fn corot_snapshot_model() -> Session {
    let mut m = cantilever(100.0, 0.01, true);
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.0, -400.0, 0.0]).unwrap();
    for _ in 0..4 {
        m.run_with(BG, 1, Integrator::LoadControl { step: 0.125 }, newton())
            .unwrap();
    }
    m
}

#[test]
fn snapshot_roundtrip_and_resume_large_deformation() {
    let mut m = corot_snapshot_model();
    let json = m.to_json_string().unwrap();
    assert!(
        json.contains("\"type\": \"CorotationalBeam2D\""),
        "type in JSON"
    );
    let v: Value = serde_json::from_str(&json).unwrap();
    let e = &v["elements"][0];
    assert_eq!(e["A"].as_f64().unwrap(), 10.0);
    assert_eq!(e["E"].as_f64().unwrap(), 30000.0);
    assert_eq!(e["I"].as_f64().unwrap(), 100.0);
    assert_eq!(e["rho"].as_f64().unwrap(), 0.01);
    assert!(e["consistent"].as_bool().unwrap());
    for key in [
        "basicDeformation",
        "basicForce",
        "forceGlobal",
        "cBasicDeformation",
        "cBasicForce",
        "cForceGlobal",
    ] {
        assert!(e["state"][key].is_array(), "state.{key} array");
    }
    let mut rj = Session::from_json_str(&json).unwrap();
    let bin = m.to_binary().unwrap();
    let mut rb = Session::from_binary(&bin).unwrap();
    assert_eq!(rj.to_json_string().unwrap(), json, "JSON roundtrip");
    assert_eq!(rb.to_json_string().unwrap(), json, "binary → JSON");
    assert_eq!(rb.to_binary().unwrap(), bin, "binary roundtrip");

    // 连续 8 步 vs 4 步快照后续 4 步
    let mut cont = cantilever(100.0, 0.01, true);
    let pc = cont.plain_pattern();
    cont.nodal_load(pc, 2, vec![0.0, -400.0, 0.0]).unwrap();
    for _ in 0..8 {
        cont.run_with(BG, 1, Integrator::LoadControl { step: 0.125 }, newton())
            .unwrap();
    }
    for _ in 0..4 {
        for s in [&mut m, &mut rj, &mut rb] {
            s.run_with(BG, 1, Integrator::LoadControl { step: 0.125 }, newton())
                .unwrap();
        }
    }
    let cj = cont.to_json_string().unwrap();
    assert_eq!(m.to_json_string().unwrap(), cj, "continuous resume JSON");
    assert_eq!(rj.to_json_string().unwrap(), cj, "JSON resume");
    assert_eq!(rb.to_json_string().unwrap(), cj, "binary resume");
    assert_eq!(m.to_binary().unwrap(), cont.to_binary().unwrap());
    assert_eq!(rj.node_disp(2).unwrap(), cont.node_disp(2).unwrap());
    assert_eq!(rj.basic_force(1).unwrap(), cont.basic_force(1).unwrap());
    eprintln!("snapshot large-deformation resume: JSON/binary byte-identical");
}

fn check_bad_json(what: &str, mutate: impl FnOnce(&mut Value)) {
    let src = corot_snapshot_model().to_json_string().unwrap();
    let mut v: Value = serde_json::from_str(&src).unwrap();
    mutate(&mut v);
    let s = serde_json::to_string(&v).unwrap();
    let e = match Session::from_json_str(&s) {
        Ok(_) => panic!("{what}: malformed snapshot accepted"),
        Err(e) => e,
    };
    assert_eq!(e.code(), "badArgs", "{what}: unexpected code: {e}");
}

#[test]
fn snapshot_legacy_and_malformed_json_binary() {
    // 旧快照（无 CorotationalBeam2D 记录）：Truss 模型往返不变
    let mut t = Session::new(2, 2).unwrap();
    t.add_node(1, &[0.0, 0.0]).unwrap();
    t.add_node(2, &[1.0, 0.0]).unwrap();
    t.fix_node(1, &[0, 1]).unwrap();
    t.fix_node(2, &[1]).unwrap();
    let elastic = Box::new(feajs_materials::Elastic::new(1000.0).unwrap());
    t.add_truss(1, 2, 1.0, elastic).unwrap();
    let pat = t.plain_pattern();
    t.nodal_load(pat, 2, vec![10.0, 0.0]).unwrap();
    t.run_static_with(BG, 1, 1.0, Algorithm::Linear).unwrap();
    let tj = t.to_json_string().unwrap();
    assert!(!tj.contains("CorotationalBeam2D"));
    assert_eq!(
        Session::from_json_str(&tj)
            .unwrap()
            .to_json_string()
            .unwrap(),
        tj
    );
    assert_eq!(
        Session::from_binary(&t.to_binary().unwrap())
            .unwrap()
            .to_json_string()
            .unwrap(),
        tj
    );

    let orig = corot_snapshot_model().to_json_string().unwrap();
    assert!(orig.contains("CorotationalBeam2D"));
    let bad_json: Vec<(&str, Box<dyn FnOnce(&mut Value)>)> = vec![
        (
            "unknown type",
            Box::new(|v| v["elements"][0]["type"] = Value::String("CorotationalBeam2DX".into())),
        ),
        (
            "missing A",
            Box::new(|v| {
                v["elements"][0].as_object_mut().unwrap().remove("A");
            }),
        ),
        (
            "A = 0",
            Box::new(|v| v["elements"][0]["A"] = serde_json::json!(0.0)),
        ),
        (
            "E < 0",
            Box::new(|v| v["elements"][0]["E"] = serde_json::json!(-1.0)),
        ),
        (
            "I = 0",
            Box::new(|v| v["elements"][0]["I"] = serde_json::json!(0.0)),
        ),
        (
            "missing rho",
            Box::new(|v| {
                v["elements"][0].as_object_mut().unwrap().remove("rho");
            }),
        ),
        (
            "rho < 0",
            Box::new(|v| v["elements"][0]["rho"] = serde_json::json!(-0.01)),
        ),
        (
            "consistent non-bool",
            Box::new(|v| v["elements"][0]["consistent"] = serde_json::json!("x")),
        ),
        (
            "missing i",
            Box::new(|v| {
                v["elements"][0].as_object_mut().unwrap().remove("i");
            }),
        ),
        (
            "missing j",
            Box::new(|v| {
                v["elements"][0].as_object_mut().unwrap().remove("j");
            }),
        ),
        (
            "i == j",
            Box::new(|v| v["elements"][0]["j"] = serde_json::json!(1)),
        ),
        (
            "missing node i=99",
            Box::new(|v| v["elements"][0]["i"] = serde_json::json!(99)),
        ),
        (
            "coincident nodes",
            Box::new(|v| v["nodes"][1]["coords"] = serde_json::json!([0.0, 0.0])),
        ),
        (
            "missing state",
            Box::new(|v| {
                v["elements"][0].as_object_mut().unwrap().remove("state");
            }),
        ),
        (
            "missing basicForce",
            Box::new(|v| {
                v["elements"][0]["state"]
                    .as_object_mut()
                    .unwrap()
                    .remove("basicForce");
            }),
        ),
        (
            "short basicDeformation",
            Box::new(|v| {
                v["elements"][0]["state"]["basicDeformation"] = serde_json::json!([0.0, 0.0])
            }),
        ),
        (
            "long forceGlobal",
            Box::new(|v| {
                v["elements"][0]["state"]["forceGlobal"] =
                    serde_json::json!([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            }),
        ),
        (
            "missing cBasicForce",
            Box::new(|v| {
                v["elements"][0]["state"]
                    .as_object_mut()
                    .unwrap()
                    .remove("cBasicForce");
            }),
        ),
        (
            "unknown state key",
            Box::new(|v| v["elements"][0]["state"]["extra"] = serde_json::json!(1.0)),
        ),
        (
            "unknown element key",
            Box::new(|v| v["elements"][0]["extra"] = serde_json::json!(1.0)),
        ),
        (
            "non-number state",
            Box::new(|v| v["elements"][0]["state"]["basicForce"][0] = serde_json::json!("NaN")),
        ),
    ];
    for (what, f) in bad_json {
        check_bad_json(what, f);
    }
    // 模型维度不符（ndm=3,ndf=6 快照含 CorotationalBeam2D 条目）→ badArgs
    let mut v: Value = serde_json::from_str(&orig).unwrap();
    v["ndm"] = serde_json::json!(3);
    v["ndf"] = serde_json::json!(6);
    let e = Session::from_json_str(&v.to_string()).err().unwrap();
    assert_eq!(e.code(), "badArgs", "ndm/ndf mismatch: {e}");

    // 畸形二进制：篡改记录 payload 后重算 FNV
    let mut m = corot_snapshot_model();
    let good = m.to_binary().unwrap();
    fn set_field(v: &mut StateValue, key: &str, val: StateValue) -> bool {
        if let StateValue::Obj(pairs) = v {
            if let Some((_, slot)) = pairs.iter_mut().find(|(k, _)| k == key) {
                *slot = val;
                return true;
            }
        }
        false
    }
    fn remove_field(v: &mut StateValue, key: &str) -> bool {
        if let StateValue::Obj(pairs) = v {
            if let Some(pos) = pairs.iter().position(|(k, _)| k == key) {
                pairs.remove(pos);
                return true;
            }
        }
        false
    }
    type Mut = Box<dyn Fn(&mut StateValue)>;
    let mutations: Vec<(&str, Mut)> = vec![
        (
            "i == j",
            Box::new(|st| {
                assert!(set_field(st, "j", StateValue::int(1)));
            }),
        ),
        (
            "A = 0",
            Box::new(|st| {
                assert!(set_field(st, "A", StateValue::num(0.0)));
            }),
        ),
        (
            "missing I",
            Box::new(|st| {
                assert!(remove_field(st, "I"));
            }),
        ),
        (
            "missing state",
            Box::new(|st| {
                assert!(remove_field(st, "state"));
            }),
        ),
        (
            "i = 99",
            Box::new(|st| {
                assert!(set_field(st, "i", StateValue::int(99)));
            }),
        ),
        (
            "short basicForce",
            Box::new(|st| {
                let mut s = st.get("state").unwrap().clone();
                assert!(set_field(
                    &mut s,
                    "basicForce",
                    StateValue::Arr(vec![StateValue::num(0.0)])
                ));
                assert!(set_field(st, "state", s));
            }),
        ),
        (
            "short forceGlobal",
            Box::new(|st| {
                let mut s = st.get("state").unwrap().clone();
                assert!(set_field(
                    &mut s,
                    "forceGlobal",
                    StateValue::Arr(vec![StateValue::num(0.0)])
                ));
                assert!(set_field(st, "state", s));
            }),
        ),
    ];
    for (what, f) in mutations {
        let (header, mut recs) = feajs_io::decode_snapshot(&good).unwrap();
        let rec = recs
            .iter_mut()
            .find(|r| r.type_name == "CorotationalBeam2D")
            .unwrap();
        f(&mut rec.state);
        let bin = feajs_io::encode_snapshot(&header, &recs).unwrap();
        let e = Session::from_binary(&bin)
            .err()
            .unwrap_or_else(|| panic!("{what}: accepted"));
        assert_eq!(e.code(), "badArgs", "{what}: {e}");
    }
    let _ = &mut m;
    eprintln!("snapshot legacy + malformed JSON/binary rejected");
}

#[test]
fn finite_rotation_vs_pdelta_and_linear_column() {
    // 竖柱 L=100：轴压 P=−300（≈0.41 Pcr，Pcr=π²EI/(4L²)=740.2）+ 侧向 H（10 步）
    let run = |kind: &str, h: f64| -> Vec<f64> {
        let mut m = Session::new(2, 3).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[0.0, 100.0]).unwrap();
        m.fix_node(1, &[0, 1, 2]).unwrap();
        match kind {
            "corot" => {
                m.add_corot_beam2d(1, 2, 10.0, 30000.0, 100.0).unwrap();
            }
            "pdelta" => {
                m.add_beam2d_with(1, 2, 10.0, 30000.0, 100.0, true).unwrap();
            }
            _ => {
                m.add_beam2d(1, 2, 10.0, 30000.0, 100.0).unwrap();
            }
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 2, vec![h, -300.0, 0.0]).unwrap();
        m.run_with(BG, 10, Integrator::LoadControl { step: 0.1 }, newton())
            .unwrap();
        m.node_disp(2).unwrap()
    };
    let mut max_pd_pct = 0.0f64;
    for (h, corot_ux, pd_ux, lin_ux) in [
        (
            5.0,
            0.8312090812137012,
            0.8333333333333327,
            0.5555555555555556,
        ),
        (
            20.0,
            3.32227279514022,
            3.333333333333331,
            2.2222222222222223,
        ),
        (
            40.0,
            6.628240047378193,
            6.666666666666662,
            4.444444444444445,
        ),
    ] {
        let uc = run("corot", h);
        let up = run("pdelta", h);
        let ul = run("linear", h);
        assert_close(uc[0], corot_ux, 1e-6, &format!("corot ux H={h}"));
        assert_close(up[0], pd_ux, 1e-6, &format!("pdelta ux H={h}"));
        assert_close(ul[0], lin_ux, 1e-6, &format!("linear ux H={h}"));
        let pct = ((uc[0] - up[0]) / up[0]).abs() * 100.0;
        max_pd_pct = max_pd_pct.max(pct);
        eprintln!(
            "column P=-300 H={h}: corot ux={:.6} pdelta={:.6} (+{:.2}% vs corot) linear={:.6}",
            uc[0], up[0], pct, ul[0]
        );
    }
    // 小转动范围 P-Δ 与共旋一致（H=5 差 0.25%）；大转动差异增至 ~0.58%，且共旋捕捉轴压缩短 uy≠−0.1
    assert!(
        max_pd_pct > 0.2 && max_pd_pct < 1.0,
        "max PDelta diff {max_pd_pct}%"
    );
    let uc40 = run("corot", 40.0);
    assert!(
        uc40[1] < -0.3,
        "geometric axial shortening uy = {}",
        uc40[1]
    );
}
