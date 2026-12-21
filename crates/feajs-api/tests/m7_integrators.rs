// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-01 · 静力积分器 `ArcLength`（柱面弧长）与 `MinUnbalDispNorm`（自适应荷载步）测试。
//!
//! 不依赖 OpenSees oracle：用 `Concrete01` 单轴包络的**解析平衡路径**与 `DisplacementControl` /
//! 固定步长 `LoadControl` 交叉验证；同时覆盖约束/残差、峰值（极限点）越过、步长自适应公式、
//! 失败回滚与参数错误。

#![allow(clippy::needless_range_loop)]

use feajs_api::{Algorithm, Constant, Integrator, Path, RunStats, Session, TimeSeries, Trig};
use feajs_core::FeaError;
use feajs_materials::{Concrete01, Elastic};
use feajs_numerics::SolverKind;

const FPC: f64 = -4.0;
const EPSC0: f64 = -0.002;
const FPCU: f64 = -0.5;
const EPSCU: f64 = -0.02;

/// Concrete01 单调受压包络 σ(ε)（与材料实现同一公式；解析对照用）。
fn concrete_sigma(eps: f64) -> f64 {
    if eps > EPSC0 {
        let eta = eps / EPSC0;
        FPC * (2.0 * eta - eta * eta)
    } else if eps > EPSCU {
        let tan = (FPC - FPCU) / (EPSC0 - EPSCU);
        FPC + tan * (eps - EPSC0)
    } else {
        FPCU
    }
}

/// 1-DOF 受压软化桁架（L=10, A=2；节点 2 仅 ux 自由；参考荷载 fx=-1 → P = -t）：
/// 平衡路径 `t(u) = -A·σ(u/L)`，峰值 `t = 8` 在 `u = -0.02`（ε = epsc0）。
fn build_softening_1dof() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[10.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(
        1,
        2,
        2.0,
        Box::new(Concrete01::new(FPC, EPSC0, FPCU, EPSCU).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![-1.0, 0.0]).unwrap();
    m
}

/// 1-DOF 解析荷载因子 `t(u)`（参考荷载 -1 → 平衡时 t = -A·σ(ε)）。
fn t_analytic_1dof(u: f64) -> f64 {
    -2.0 * concrete_sigma(u / 10.0)
}

/// 2-DOF Concrete01 桁架链（L=10；杆 1：A=2；杆 2：A=1；节点 2/3 仅 ux 自由；
/// 参考荷载节点 2 fx=-1、节点 3 fx=-0.5 → P = (-t, -0.5t)）。
/// 平衡：`N1 = -1.5t`（杆 1，A=2 先到峰值：t=5.3333 @ u2=-0.02）、`N2 = -0.5t`（杆 2 弹性/上升段）；
/// 极限点 t = 16/3 ≈ 5.3333；之后杆 1 软化、t 下降、杆 2 卸载。
fn build_concrete_chain() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[10.0, 0.0]).unwrap();
    m.add_node(3, &[20.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.fix_node(3, &[1]).unwrap();
    m.add_truss(
        1,
        2,
        2.0,
        Box::new(Concrete01::new(FPC, EPSC0, FPCU, EPSCU).unwrap()),
    )
    .unwrap();
    m.add_truss(
        2,
        3,
        1.0,
        Box::new(Concrete01::new(FPC, EPSC0, FPCU, EPSCU).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![-1.0, 0.0]).unwrap();
    m.nodal_load(p, 3, vec![-0.5, 0.0]).unwrap();
    m
}

/// 2-DOF 链在上升段的解析位移（单调加载；`t ≤ 16/3`）：
/// 杆 1：`|σ1| = 0.75t` → `2η1 - η1² = 0.75t/4`；杆 2：`|σ2| = 0.5t` → `2η2 - η2² = 0.5t/4`；
/// `u2 = L·ε1 = -0.02·η1`、`u3 = u2 - 0.02·η2`。
fn chain_analytic_u(t: f64) -> (f64, f64) {
    let eta1 = 1.0 - (1.0 - 0.1875 * t).sqrt();
    let eta2 = 1.0 - (1.0 - 0.125 * t).sqrt();
    let u2 = -0.02 * eta1;
    let u3 = u2 - 0.02 * eta2;
    (u2, u3)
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

/// 1-DOF 弹性桁架（L=10, A=2, E=1000 → K = EA/L = 200；参考荷载 fx = −1 → P = −factor(t)）。
fn build_elastic_with_series(series: Box<dyn TimeSeries>) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[10.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 2.0, Box::new(Elastic::new(1000.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern_with(series);
    m.nodal_load(p, 2, vec![-1.0, 0.0]).unwrap();
    m
}

fn build_elastic_1dof_simple() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m
}

fn expect_err(r: Result<RunStats, FeaError>, code: &str) -> String {
    match r {
        Ok(_) => panic!("expected error {code}, got Ok"),
        Err(e) => {
            assert_eq!(e.code(), code, "unexpected error: {e}");
            e.to_string()
        }
    }
}

#[test]
fn concrete_softening_truss_arc_length_crosses_peak() {
    let step = 0.003;
    let integ = Integrator::ArcLength { step };
    let mut m = build_softening_1dof();
    let mut prev_u = 0.0f64;
    let mut ts = Vec::new();
    for k in 1..=15 {
        let st = m
            .run_with(SolverKind::BandGeneral, 1, integ, newton())
            .unwrap_or_else(|e| panic!("step {k}: {e}"));
        let u = m.node_disp(2).unwrap()[0];
        let t = st.time;
        // 1-DOF 位移约束：|Δu| = Δs（精确步进）
        let u_expect = -step * k as f64;
        assert!(
            (u - u_expect).abs() < 1e-11,
            "step {k}: u {u} vs {u_expect}"
        );
        assert!(
            ((u - prev_u).abs() - step).abs() < 1e-12,
            "step {k}: |Δu| = {} vs Δs {step}",
            (u - prev_u).abs()
        );
        // 平衡路径 t(u)（解析）
        let t_expect = t_analytic_1dof(u_expect);
        assert!(
            (t - t_expect).abs() < 1e-9,
            "step {k}: t {t} vs analytic {t_expect} (u={u})"
        );
        // 残差 = P − f_int（自由 dof）：P = -t，f_int = N
        let n = m.axial_force(1).unwrap();
        let res = (-t - n).abs();
        assert!(res < 1e-9, "step {k}: residual {res}");
        assert!(st.norms[0] < 1e-10, "step {k}: norm {}", st.norms[0]);
        assert!(st.iterations[0] >= 1);
        // 反力：节点 1 支座反力 = -N = t；自由节点 2 ≈ 0
        let r = m.reactions();
        assert!((r[0] - t).abs() < 1e-9, "step {k}: R1x {} vs t {t}", r[0]);
        assert!(r[2].abs() < 1e-9, "step {k}: free reaction {}", r[2]);
        ts.push(t);
        prev_u = u;
    }
    // 峰值：t 先升后降（step 7 采样最大 7.9611，理论峰值 8 在 u=-0.02）
    let max_idx = ts
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.partial_cmp(b.1).unwrap())
        .unwrap()
        .0;
    assert_eq!(max_idx, 6, "peak sampled at step 7 (0-based 6), ts={ts:?}");
    assert!(
        ts[6] > ts[5] && ts[6] > ts[7],
        "t must rise then fall: {ts:?}"
    );
    assert!(
        (ts[6] - 7.961111111111111).abs() < 1e-6,
        "peak sampled t = {}",
        ts[6]
    );
    assert!(
        (ts[14] - 7.027777777777778).abs() < 1e-6,
        "final t = {}",
        ts[14]
    );
    assert!(ts[14] < ts[6] - 0.9, "descending branch must drop clearly");
}

#[test]
fn arc_length_matches_displacement_control_on_softening_path() {
    let step = 0.003;
    let mut ma = build_softening_1dof();
    let mut md = build_softening_1dof();
    let mut max_dt = 0.0f64;
    for k in 1..=15 {
        let sa = ma
            .run_with(
                SolverKind::BandGeneral,
                1,
                Integrator::ArcLength { step },
                newton(),
            )
            .unwrap();
        let sd = md
            .run_with(
                SolverKind::BandGeneral,
                1,
                Integrator::DisplacementControl {
                    node: 2,
                    dof: 0,
                    step: -step,
                },
                newton(),
            )
            .unwrap_or_else(|e| panic!("DC step {k}: {e}"));
        let ua = ma.node_disp(2).unwrap()[0];
        let ud = md.node_disp(2).unwrap()[0];
        assert!((ua - ud).abs() < 1e-12, "step {k}: u {} vs {}", ua, ud);
        max_dt = max_dt.max((sa.time - sd.time).abs());
        assert!(
            (sa.time - sd.time).abs() <= 1e-9,
            "step {k}: t ArcLength {} vs DC {}",
            sa.time,
            sd.time
        );
    }
    println!("ArcLength vs DisplacementControl max |Δt| = {max_dt:.3e}");
}

#[test]
fn arc_length_two_dof_concrete_chain_crosses_limit_point() {
    let step = 0.005;
    let integ = Integrator::ArcLength { step };
    let mut m = build_concrete_chain();
    let alg = Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 50,
    };
    let mut prev = (0.0f64, 0.0f64);
    let mut ts = Vec::new();
    let mut max_res = 0.0f64;
    let mut max_con = 0.0f64;
    for k in 1..=12 {
        let st = m
            .run_with(SolverKind::BandGeneral, 1, integ, alg)
            .unwrap_or_else(|e| panic!("step {k}: {e}"));
        let u2 = m.node_disp(2).unwrap()[0];
        let u3 = m.node_disp(3).unwrap()[0];
        let d = ((u2 - prev.0).powi(2) + (u3 - prev.1).powi(2)).sqrt();
        max_con = max_con.max((d - step).abs());
        assert!(
            (d - step).abs() < 1e-10,
            "step {k}: ‖Δu‖ = {d} vs Δs {step}"
        );
        let n1 = m.axial_force(1).unwrap();
        let n2 = m.axial_force(2).unwrap();
        let t = st.time;
        // 自由 dof 残差：节点 2：P2 − (N1 − N2)；节点 3：P3 − N2
        let r2 = (-t) - (n1 - n2);
        let r3 = (-0.5 * t) - n2;
        let res = r2.abs().max(r3.abs());
        max_res = max_res.max(res);
        assert!(res < 1e-8, "step {k}: residual {res} (r2={r2}, r3={r3})");
        assert!(st.norms[0] < 1e-9);
        ts.push(t);
        prev = (u2, u3);
    }
    println!("2-DOF ArcLength: ts = {ts:?}\nmax_res={max_res:.3e} max_con={max_con:.3e}");
    let max_idx = ts
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.partial_cmp(b.1).unwrap())
        .unwrap()
        .0;
    // 越过极限点：t 先升后降；理论极限 t = 16/3
    assert!(
        max_idx >= 3 && max_idx < ts.len() - 1,
        "limit point must be crossed: ts={ts:?}"
    );
    assert!(ts[max_idx] > ts[max_idx + 1], "t must decrease after peak");
    assert!(ts[max_idx] > ts[0] && ts[max_idx] > *ts.last().unwrap());
    assert!(
        ts[max_idx] <= 16.0 / 3.0 + 1e-6,
        "t above limit: {}",
        ts[max_idx]
    );
    assert!(ts[max_idx] > 4.8, "peak sampled too low: {}", ts[max_idx]);
    assert!(
        *ts.last().unwrap() < ts[max_idx] - 0.3,
        "descending branch must be clearly below peak"
    );
}

#[test]
fn arc_length_failure_rolls_back_and_resumes_to_same_path() {
    let step = 0.005;
    let integ = Integrator::ArcLength { step };
    let alg = Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 50,
    };
    // 连续 12 步参考
    let mut mc = build_concrete_chain();
    let mut refs = Vec::new();
    for _ in 0..12 {
        let st = mc.run_with(SolverKind::BandGeneral, 1, integ, alg).unwrap();
        refs.push((
            st.time,
            mc.node_disp(2).unwrap()[0],
            mc.node_disp(3).unwrap()[0],
        ));
    }
    // 先跑 6 步，再用 maxIter=1 触发不收敛 → 回滚 → 换 maxIter 续跑
    let mut m = build_concrete_chain();
    for k in 0..6 {
        let st = m.run_with(SolverKind::BandGeneral, 1, integ, alg).unwrap();
        assert!((st.time - refs[k].0).abs() < 1e-12);
    }
    let t_before = m.time;
    let u2_before = m.node_disp(2).unwrap()[0];
    let u3_before = m.node_disp(3).unwrap()[0];
    let n1_before = m.axial_force(1).unwrap();
    let n2_before = m.axial_force(2).unwrap();
    let json_before = m.to_json_string().unwrap();
    let bad_alg = Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 1,
    };
    let e = m
        .run_with(SolverKind::BandGeneral, 1, integ, bad_alg)
        .expect_err("maxIter=1 must fail on a nonlinear arc-length step");
    assert_eq!(e.code(), "convergence", "unexpected error: {e}");
    // 回滚：time / 位移 / 材料状态（轴力）/ 方向状态 / toJSON 逐位不变
    assert_eq!(m.time, t_before);
    assert_eq!(m.node_disp(2).unwrap()[0], u2_before);
    assert_eq!(m.node_disp(3).unwrap()[0], u3_before);
    assert!((m.axial_force(1).unwrap() - n1_before).abs() < 1e-15);
    assert!((m.axial_force(2).unwrap() - n2_before).abs() < 1e-15);
    assert_eq!(m.to_json_string().unwrap(), json_before);
    // 换 maxIter 续跑剩余 6 步：与连续路径一致
    for k in 6..12 {
        let st = m
            .run_with(SolverKind::BandGeneral, 1, integ, alg)
            .unwrap_or_else(|e2| panic!("resume step {}: {e2}", k + 1));
        assert!(
            (st.time - refs[k].0).abs() < 1e-9,
            "resume step {}: t {} vs {}",
            k + 1,
            st.time,
            refs[k].0
        );
        assert!((m.node_disp(2).unwrap()[0] - refs[k].1).abs() < 1e-9);
        assert!((m.node_disp(3).unwrap()[0] - refs[k].2).abs() < 1e-9);
    }
}

#[test]
fn arc_length_modified_newton_matches_newton() {
    let step = 0.003;
    let mut mn = build_softening_1dof();
    let mut mm = build_softening_1dof();
    for k in 1..=15 {
        let sn = mn
            .run_with(
                SolverKind::BandGeneral,
                1,
                Integrator::ArcLength { step },
                newton(),
            )
            .unwrap();
        let sm = mm
            .run_with(
                SolverKind::BandGeneral,
                1,
                Integrator::ArcLength { step },
                Algorithm::ModifiedNewton {
                    tol: 1e-10,
                    max_iter: 30,
                },
            )
            .unwrap_or_else(|e| panic!("ModifiedNewton step {k}: {e}"));
        assert!((sn.time - sm.time).abs() < 1e-9, "step {k}");
        assert!(
            (mn.node_disp(2).unwrap()[0] - mm.node_disp(2).unwrap()[0]).abs() < 1e-11,
            "step {k}"
        );
    }
}

#[test]
fn arc_length_run_zero_is_noop() {
    let mut m = build_softening_1dof();
    let st = m
        .run_with(
            SolverKind::BandGeneral,
            0,
            Integrator::ArcLength { step: 0.003 },
            newton(),
        )
        .unwrap();
    assert_eq!(st.steps, 0);
    assert_eq!(m.time, 0.0);
    assert_eq!(m.node_disp(2).unwrap()[0], 0.0);
}

#[test]
fn arc_length_nonzero_initial_load_path_and_trig() {
    let integ = Integrator::ArcLength { step: 0.01 };
    // Path([1,2]) dt=1 useLast=true：P(0) = −1 → R0 = −1、r = q = K⁻¹dP/dt = −1/200 = −0.005；
    // step=0.01 的预测二次方程给出 Δt=1 → t=1、Δu=−0.01；末端 factor=2 → P=−2 = f_int（残差 0）。
    let path = Path::new(1.0, vec![1.0, 2.0], 1.0, 0.0, true).unwrap();
    let mut m = build_elastic_with_series(Box::new(path));
    let st = m
        .run_with(SolverKind::BandGeneral, 1, integ, newton())
        .unwrap();
    assert!((st.time - 1.0).abs() < 1e-12, "Path([1,2]) t = {}", st.time);
    let u = m.node_disp(2).unwrap()[0];
    assert!((u + 0.01).abs() < 1e-12, "Path([1,2]) u = {u}");
    assert!((u.abs() - 0.01).abs() < 1e-12);
    let n = m.axial_force(1).unwrap();
    assert!(
        (-2.0 - n).abs() < 1e-12,
        "Path([1,2]) residual = {}",
        (-2.0 - n).abs()
    );
    assert!(st.norms[0] < 1e-12, "norms = {:?}", st.norms);

    // Path([0.001, 0.002]) step=1e-5：P(0)=−0.001、r=q=−5e-6、Δs=1e-5 → Δt=1、u=−1e-5
    let path2 = Path::new(1.0, vec![0.001, 0.002], 1.0, 0.0, true).unwrap();
    let mut m2 = build_elastic_with_series(Box::new(path2));
    let integ2 = Integrator::ArcLength { step: 1e-5 };
    let st2 = m2
        .run_with(SolverKind::BandGeneral, 1, integ2, newton())
        .unwrap();
    assert!((st2.time - 1.0).abs() < 1e-9, "small Path t = {}", st2.time);
    let u2 = m2.node_disp(2).unwrap()[0];
    assert!((u2 + 1e-5).abs() < 1e-14, "small Path u = {u2}");
    assert!((u2.abs() - 1e-5).abs() < 1e-14);
    let n2 = m2.axial_force(1).unwrap();
    assert!(
        (-0.002 - n2).abs() < 1e-12,
        "small Path residual = {}",
        (-0.002 - n2).abs()
    );
    assert!(st2.norms[0] < 1e-12, "norms = {:?}", st2.norms);

    // 非零偏移 Trig：zeroShift=1、factor=4、shift=0.25 → factor(0) = 1 + 4·sin(0.25 − asin(0.25)/(2π))
    // ≈ 1.833 ≠ 0；平衡要求 factor=2（u=−0.01）与 4（u=−0.02），均在 [0, 5] 内。
    let tr = Trig::new(0.0, 10.0, 1.0, 4.0, 0.25, 1.0).unwrap();
    let tr_ref = tr.clone();
    let mut m3 = build_elastic_with_series(Box::new(tr));
    let mut prev_u = 0.0;
    let mut max_res = 0.0f64;
    let mut max_con = 0.0f64;
    let mut ts = Vec::new();
    for k in 1..=2 {
        let st3 = m3
            .run_with(SolverKind::BandGeneral, 1, integ, newton())
            .unwrap_or_else(|e| panic!("Trig step {k}: {e}"));
        let u3 = m3.node_disp(2).unwrap()[0];
        let con = ((u3 - prev_u).abs() - 0.01).abs();
        max_con = max_con.max(con);
        assert!(con < 1e-12, "Trig step {k}: constraint err {con}");
        let p = -tr_ref.factor_at(st3.time);
        let n3 = m3.axial_force(1).unwrap();
        let res = (p - n3).abs();
        max_res = max_res.max(res);
        assert!(res < 1e-9, "Trig step {k}: residual {res} (t={})", st3.time);
        assert!(st3.norms[0] < 1e-9);
        ts.push(st3.time);
        prev_u = u3;
    }
    println!(
        "ArcLength Trig nonzero offset: ts={ts:?} max_res={max_res:.3e} max_con={max_con:.3e}"
    );
    assert!(ts[0] != 0.0, "Trig initial load must move t");
    assert!((ts[0] - 0.006827).abs() < 1e-2, "Trig step1 t = {}", ts[0]);
}

#[test]
fn arc_length_path_segments_then_frozen_rejected() {
    // Path([0,1,2,1]) dt=1 useLast=false：前两段正常（t=1,2），冻结段 dP/dt=0 → badArgs
    let path = Path::new(1.0, vec![0.0, 1.0, 2.0, 1.0], 1.0, 0.0, false).unwrap();
    let mut m = build_elastic_with_series(Box::new(path));
    let integ = Integrator::ArcLength { step: 0.005 };
    let mut prev_u = 0.0;
    for k in 1..=2usize {
        let st = m
            .run_with(SolverKind::BandGeneral, 1, integ, newton())
            .unwrap_or_else(|e| panic!("step {k}: {e}"));
        let u = m.node_disp(2).unwrap()[0];
        assert!((st.time - k as f64).abs() < 1e-12, "step {k} t={}", st.time);
        assert!(
            ((u - prev_u).abs() - 0.005).abs() < 1e-12,
            "step {k} constraint"
        );
        let n = m.axial_force(1).unwrap();
        assert!((-st.time - n).abs() < 1e-9, "step {k} residual");
        prev_u = u;
    }
    // 冻结段：t = t_last = 3（useLast=false → factor=0、dP/dt=0）→ 明确 badArgs
    m.set_time(3.0).unwrap();
    let e = m
        .run_with(SolverKind::BandGeneral, 1, integ, newton())
        .expect_err("frozen Path segment must be rejected");
    assert_eq!(e.code(), "badArgs", "unexpected: {e}");
    assert!(e.to_string().contains("dP/dt"), "{e}");
}

#[test]
fn arc_length_snapshot_restores_post_peak_direction() {
    let step = 0.003;
    let integ = Integrator::ArcLength { step };
    let alg = newton();
    // 连续 12 步参考
    let mut mc = build_softening_1dof();
    let mut refs = Vec::new();
    for _ in 0..12 {
        let st = mc.run_with(SolverKind::BandGeneral, 1, integ, alg).unwrap();
        refs.push((st.time, mc.node_disp(2).unwrap()[0]));
    }
    let mut max_dt = 0.0f64;
    let mut max_du = 0.0f64;
    for cut in [6usize, 8, 10] {
        // ---- JSON 快照 ----
        let mut m = build_softening_1dof();
        for k in 0..cut {
            let st = m.run_with(SolverKind::BandGeneral, 1, integ, alg).unwrap();
            assert!((st.time - refs[k].0).abs() < 1e-12);
        }
        let json = m.to_json_string().unwrap();
        let mut r = Session::from_json_str(&json).unwrap();
        assert_eq!(r.to_json_string().unwrap(), json, "cut={cut}: JSON 往返");
        assert_eq!(
            r.arc_length_prev_du.as_ref().map(|v| v.len()),
            Some(1),
            "cut={cut}: prev_du serialized"
        );
        for k in cut..12 {
            let st = r.run_with(SolverKind::BandGeneral, 1, integ, alg).unwrap();
            let u = r.node_disp(2).unwrap()[0];
            max_dt = max_dt.max((st.time - refs[k].0).abs());
            max_du = max_du.max((u - refs[k].1).abs());
            assert!(
                (st.time - refs[k].0).abs() <= 1e-12,
                "cut={cut} step {}: t {} vs {}",
                k + 1,
                st.time,
                refs[k].0
            );
            assert!(
                (u - refs[k].1).abs() <= 1e-12,
                "cut={cut} step {}: u {u} vs {}",
                k + 1,
                refs[k].1
            );
        }
        // ---- 二进制快照 ----
        let mut mb = build_softening_1dof();
        for k in 0..cut {
            mb.run_with(SolverKind::BandGeneral, 1, integ, alg).unwrap();
            assert!((mb.time - refs[k].0).abs() < 1e-12);
        }
        let bin = mb.to_binary().unwrap();
        let mut rb = Session::from_binary(&bin).unwrap();
        assert_eq!(rb.to_json_string().unwrap(), json, "cut={cut}: binary/JSON");
        for k in cut..12 {
            let st = rb.run_with(SolverKind::BandGeneral, 1, integ, alg).unwrap();
            let u = rb.node_disp(2).unwrap()[0];
            max_dt = max_dt.max((st.time - refs[k].0).abs());
            max_du = max_du.max((u - refs[k].1).abs());
            assert!(
                (st.time - refs[k].0).abs() <= 1e-12,
                "binary cut={cut} step {}: t {} vs {}",
                k + 1,
                st.time,
                refs[k].0
            );
        }
    }
    println!(
        "ArcLength snapshot resume (cut 6/8/10 JSON+binary): max |Δt|={max_dt:.3e} max |Δu|={max_du:.3e}"
    );

    // 旧快照缺 arcLengthPrevDu：按 None 兼容（不报错）；畸形长度 → badArgs
    let mut m = build_softening_1dof();
    for _ in 0..8 {
        m.run_with(SolverKind::BandGeneral, 1, integ, alg).unwrap();
    }
    let mut v: serde_json::Value = serde_json::from_str(&m.to_json_string().unwrap()).unwrap();
    v.as_object_mut().unwrap().remove("arcLengthPrevDu");
    let old = Session::from_json_str(&v.to_string()).unwrap();
    assert!(old.arc_length_prev_du.is_none());
    assert!((old.time - m.time).abs() < 1e-15);
    let mut bad = v.clone();
    bad["arcLengthPrevDu"] = serde_json::json!([1.0, 2.0]);
    let e = match Session::from_json_str(&bad.to_string()) {
        Ok(_) => panic!("mismatched arcLengthPrevDu length must be rejected"),
        Err(e) => e,
    };
    assert_eq!(e.code(), "badArgs", "unexpected: {e}");
    assert!(e.to_string().contains("arcLengthPrevDu"), "{e}");
}

#[test]
fn run_zero_validates_parameters_and_combinations() {
    // ArcLength：step<=0 / NaN / Linear / rigidDiaphragm 在 steps=0 时也报错
    let mut m = build_softening_1dof();
    for (step, code) in [
        (0.0, "badArgs"),
        (-0.003, "badArgs"),
        (f64::NAN, "nonFinite"),
        (f64::INFINITY, "nonFinite"),
    ] {
        let r = m.run_with(
            SolverKind::BandGeneral,
            0,
            Integrator::ArcLength { step },
            newton(),
        );
        expect_err(r, code);
    }
    let r = m.run_with(
        SolverKind::BandGeneral,
        0,
        Integrator::ArcLength { step: 0.003 },
        Algorithm::Linear,
    );
    let msg = expect_err(r, "badArgs");
    assert!(msg.contains("ArcLength"), "{msg}");
    {
        let mut md = Session::new(3, 6).unwrap();
        md.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
        md.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
        md.add_node(3, &[0.0, 0.0, 1.0]).unwrap();
        md.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
        md.rigid_diaphragm(2, 2, &[3]).unwrap();
        let p = md.plain_pattern();
        md.nodal_load(p, 3, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            .unwrap();
        let r = md.run_with(
            SolverKind::BandGeneral,
            0,
            Integrator::ArcLength { step: 0.01 },
            newton(),
        );
        let msg = expect_err(r, "unimplemented");
        assert!(msg.contains("rigidDiaphragm"), "{msg}");
    }
    // MinUnbalDispNorm：steps=0 仍校验参数与算法（Linear → badArgs）
    let mut me = build_elastic_1dof_simple();
    let integ = Integrator::MinUnbalDispNorm {
        dlambda1: 0.1,
        jd: 5,
        min_lambda: 1e-8,
        max_lambda: 1.0,
    };
    let r = me.run_with(SolverKind::BandGeneral, 0, integ, Algorithm::Linear);
    let msg = expect_err(r, "badArgs");
    assert!(msg.contains("MinUnbalDispNorm"), "{msg}");
    let r = me.run_with(
        SolverKind::BandGeneral,
        0,
        Integrator::MinUnbalDispNorm {
            dlambda1: 0.1,
            jd: 0,
            min_lambda: 1e-8,
            max_lambda: 1.0,
        },
        newton(),
    );
    expect_err(r, "badArgs");
    // 合法参数 steps=0 仍为空操作
    let st = me
        .run_with(SolverKind::BandGeneral, 0, integ, newton())
        .unwrap();
    assert_eq!(st.steps, 0);
    assert_eq!(me.time, 0.0);
    assert_eq!(me.node_disp(2).unwrap()[0], 0.0);
    let st = m
        .run_with(
            SolverKind::BandGeneral,
            0,
            Integrator::ArcLength { step: 0.003 },
            newton(),
        )
        .unwrap();
    assert_eq!(st.steps, 0);
    assert_eq!(m.time, 0.0);
}

#[test]
fn min_unbal_newton_on_nonlinear_model_rejects_linear() {
    // 非线性 Concrete01 模型（wasm/JS 未显式给 algorithm 时的默认即 NewtonRaphson 1e-10/30）：
    // 5 步自适应荷载步全部收敛且残差小。
    let mut m = build_softening_1dof();
    let integ = Integrator::MinUnbalDispNorm {
        dlambda1: 0.5,
        jd: 5,
        min_lambda: 1e-8,
        max_lambda: 1.0,
    };
    let default_newton = Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 30,
    };
    let mut max_res = 0.0f64;
    let mut ts = Vec::new();
    for _ in 0..5 {
        let st = m
            .run_with(SolverKind::BandGeneral, 1, integ, default_newton)
            .unwrap();
        let n = m.axial_force(1).unwrap();
        let res = (-st.time - n).abs();
        max_res = max_res.max(res);
        assert!(res < 1e-8, "residual = {res} at t={}", st.time);
        assert!(st.iterations[0] >= 2, "iterations = {:?}", st.iterations);
        ts.push(st.time);
    }
    println!("MinUnbal nonlinear default-Newton: ts={ts:?} max_res={max_res:.3e}");
    assert!(max_res < 1e-8, "max residual {max_res}");
    // 显式 Linear → badArgs（steps=1 与 steps=0 均拒绝）
    let mut m2 = build_softening_1dof();
    for steps in [1usize, 0] {
        let r = m2.run_with(SolverKind::BandGeneral, steps, integ, Algorithm::Linear);
        let msg = expect_err(r, "badArgs");
        assert!(msg.contains("MinUnbalDispNorm"), "{msg}");
        assert_eq!(m2.time, 0.0);
    }
}

#[test]
fn min_unbal_disp_norm_adaptive_two_dof_chain() {
    let mut m = build_concrete_chain();
    let dlambda1 = 0.05;
    let jd = 5usize;
    let min_l = 1e-8;
    let max_l = 0.3;
    let integ = Integrator::MinUnbalDispNorm {
        dlambda1,
        jd,
        min_lambda: min_l,
        max_lambda: max_l,
    };
    let alg = Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 30,
    };
    let n_steps = 15usize;
    let stats = m
        .run_with(SolverKind::BandGeneral, n_steps, integ, alg)
        .unwrap();
    assert_eq!(stats.steps, n_steps);
    assert_eq!(stats.iterations.len(), n_steps);
    assert_eq!(stats.norms.len(), n_steps);
    // 用每一步的 node_disp/axial 检查残差 + 自适应公式（逐步重跑一轮）
    let mut m2 = build_concrete_chain();
    let mut t_prev = 0.0f64;
    let mut dlambda_prev = dlambda1;
    let mut max_k = 0usize;
    let mut max_res = 0.0f64;
    let mut max_u_err = 0.0f64;
    let mut deltas = Vec::new();
    let mut ts2 = Vec::new();
    for k in 1..=n_steps {
        let st = m2
            .run_with(SolverKind::BandGeneral, 1, integ, alg)
            .unwrap_or_else(|e| panic!("step {k}: {e}"));
        let t_now = st.time;
        let dt = t_now - t_prev;
        assert!(
            (dt - dlambda_prev).abs() < 1e-12,
            "step {k}: Δt {dt} vs expected Δλ {dlambda_prev}"
        );
        if k == 1 {
            assert!(
                (dt - dlambda1).abs() < 1e-12,
                "first step must use dlambda1"
            );
        }
        let it = st.iterations[0];
        max_k = max_k.max(it);
        // 下一步增量公式
        let mag_next = ((dt.abs() * jd as f64) / (it.max(1) as f64)).clamp(min_l, max_l);
        let dlambda_next = if dt >= 0.0 { mag_next } else { -mag_next };
        deltas.push(dt);
        assert!(st.norms[0] < 1e-9, "step {k}: norm {}", st.norms[0]);
        // 残差（自由 dof 平衡，用实际轴力）
        let n1 = m2.axial_force(1).unwrap();
        let n2 = m2.axial_force(2).unwrap();
        let r2 = (-t_now) - (n1 - n2);
        let r3 = (-0.5 * t_now) - n2;
        let res = r2.abs().max(r3.abs());
        max_res = max_res.max(res);
        assert!(res < 1e-8, "step {k}: residual {res}");
        // 解析位移（上升段单调加载）
        let (u2a, u3a) = chain_analytic_u(t_now);
        let u2 = m2.node_disp(2).unwrap()[0];
        let u3 = m2.node_disp(3).unwrap()[0];
        max_u_err = max_u_err.max((u2 - u2a).abs().max((u3 - u3a).abs()));
        assert!(
            (u2 - u2a).abs() < 1e-8 && (u3 - u3a).abs() < 1e-8,
            "step {k}: u=({u2}, {u3}) vs analytic ({u2a}, {u3a}) at t={t_now}"
        );
        assert!(t_now > t_prev, "t must increase");
        ts2.push(t_now);
        t_prev = t_now;
        dlambda_prev = dlambda_next;
    }
    println!(
        "MinUnbal 2-DOF: deltas={deltas:?}\nt={ts2:?}\nmax_k={max_k} max_res={max_res:.3e} max_u_err={max_u_err:.3e}"
    );
    assert!(max_k <= 10, "iterations per step too many: {max_k}");
    assert!(
        deltas.iter().any(|&d| d > dlambda1 + 1e-6),
        "Δλ must grow when k < Jd"
    );
    assert!(
        deltas.iter().all(|&d| d <= max_l + 1e-12),
        "Δλ must respect maxLambda"
    );
    // 注意：第二次逐步重跑与一次性 run(15) 结果一致（自适应状态持久化）
    let u2_batch = m.node_disp(2).unwrap()[0];
    let u3_batch = m.node_disp(3).unwrap()[0];
    assert!((u2_batch - m2.node_disp(2).unwrap()[0]).abs() < 1e-12);
    assert!((u3_batch - m2.node_disp(3).unwrap()[0]).abs() < 1e-12);
    assert!((m.time - m2.time).abs() < 1e-12);

    // 与固定小步长 LoadControl 在同一 t 的位移一致（≤1e-8）
    let t_final = m.time;
    let mut ml = build_concrete_chain();
    let sub = 10;
    let step = t_final / sub as f64;
    for _ in 0..sub {
        ml.run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::LoadControl { step },
            newton(),
        )
        .unwrap();
    }
    assert!((ml.time - t_final).abs() < 1e-10);
    let du2 = (ml.node_disp(2).unwrap()[0] - u2_batch).abs();
    let du3 = (ml.node_disp(3).unwrap()[0] - u3_batch).abs();
    println!("MinUnbal vs LoadControl @ t={t_final:.6}: |Δu2|={du2:.3e} |Δu3|={du3:.3e}");
    assert!(du2 < 1e-8 && du3 < 1e-8, "du2={du2}, du3={du3}");
}

#[test]
fn min_unbal_disp_norm_linear_adaptation_clamps_and_sign() {
    // 1) Newton on linear elastic：k = 2 → Δλ_next = Δλ·Jd/2；min clamp
    let mut m = {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[1.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1]).unwrap();
        m.fix_node(2, &[1]).unwrap();
        m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
            .unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        m
    };
    let integ = Integrator::MinUnbalDispNorm {
        dlambda1: 0.1,
        jd: 1,
        min_lambda: 0.02,
        max_lambda: 1.0,
    };
    let st = m
        .run_with(SolverKind::BandGeneral, 8, integ, newton())
        .unwrap();
    assert_eq!(st.steps, 8);
    assert_eq!(st.iterations, vec![2; 8]);
    // 增量序列：0.1, 0.05, 0.025, 0.02(clamp), 0.02, 0.02, 0.02, 0.02
    let expect = [0.1, 0.05, 0.025, 0.02, 0.02, 0.02, 0.02, 0.02];
    let mut t = 0.0;
    let mut prev_t = 0.0;
    // 逐值重跑以取每步 time
    let mut m1 = Session::new(2, 2).unwrap();
    m1.add_node(1, &[0.0, 0.0]).unwrap();
    m1.add_node(2, &[1.0, 0.0]).unwrap();
    m1.fix_node(1, &[0, 1]).unwrap();
    m1.fix_node(2, &[1]).unwrap();
    m1.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m1.plain_pattern();
    m1.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    for (k, &de) in expect.iter().enumerate() {
        let s = m1
            .run_with(SolverKind::BandGeneral, 1, integ, newton())
            .unwrap();
        let dt = s.time - prev_t;
        assert!((dt - de).abs() < 1e-12, "step {}: Δλ {dt} vs {de}", k + 1);
        assert!((m1.node_disp(2).unwrap()[0] - 0.01 * s.time).abs() < 1e-12);
        prev_t = s.time;
        t = s.time;
    }
    assert!((t - expect.iter().sum::<f64>()).abs() < 1e-12);
    assert!((m.time - t).abs() < 1e-12);

    // 2) max clamp + Jd = 5：k = 2 → ×2.5：0.01, 0.025, 0.0625, 0.1, 0.1
    let mut m2 = Session::new(2, 2).unwrap();
    m2.add_node(1, &[0.0, 0.0]).unwrap();
    m2.add_node(2, &[1.0, 0.0]).unwrap();
    m2.fix_node(1, &[0, 1]).unwrap();
    m2.fix_node(2, &[1]).unwrap();
    m2.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p2 = m2.plain_pattern();
    m2.nodal_load(p2, 2, vec![1.0, 0.0]).unwrap();
    let integ2 = Integrator::MinUnbalDispNorm {
        dlambda1: 0.01,
        jd: 5,
        min_lambda: 1e-8,
        max_lambda: 0.1,
    };
    let expect2 = [0.01, 0.025, 0.0625, 0.1, 0.1, 0.1];
    let mut prev = 0.0;
    for (k, &de) in expect2.iter().enumerate() {
        let s = m2
            .run_with(SolverKind::BandGeneral, 1, integ2, newton())
            .unwrap();
        let dt = s.time - prev;
        assert!(
            (dt - de).abs() < 1e-12,
            "max-clamp step {}: Δλ {dt} vs {de}",
            k + 1
        );
        prev = s.time;
    }

    // 3) ModifiedNewton on linear elastic：k = 2 → Δλ_next = clamp(Δλ·Jd/2)
    //    （原 Linear(k=1) 分支已移除：MinUnbalDispNorm + Linear 现报 badArgs，见下）
    let mut m3 = build_elastic_1dof_simple();
    let integ3 = Integrator::MinUnbalDispNorm {
        dlambda1: 0.05,
        jd: 3,
        min_lambda: 1e-8,
        max_lambda: 1.0,
    };
    let s1 = m3
        .run_with(SolverKind::BandGeneral, 1, integ3, modified_newton())
        .unwrap();
    assert_eq!(s1.iterations, vec![2]);
    assert!((s1.time - 0.05).abs() < 1e-14);
    let s2 = m3
        .run_with(SolverKind::BandGeneral, 1, integ3, modified_newton())
        .unwrap();
    assert_eq!(s2.iterations, vec![2]);
    let dt2 = s2.time - s1.time;
    assert!(
        (dt2 - 0.05 * 3.0 / 2.0).abs() < 1e-12,
        "ModifiedNewton k=2 → next Δλ = 0.05·3/2 = 0.075, got {dt2}"
    );
    assert!((m3.node_disp(2).unwrap()[0] - 0.01 * s2.time).abs() < 1e-12);
    // 显式 Linear 算法 → badArgs（即使 steps = 0）；错误消息含 MinUnbalDispNorm
    for steps in [1usize, 0] {
        let r = m3.run_with(SolverKind::BandGeneral, steps, integ3, Algorithm::Linear);
        let msg = expect_err(r, "badArgs");
        assert!(msg.contains("MinUnbalDispNorm"), "{msg}");
    }

    // 4) 负 dlambda1：符号保持
    let mut m4 = Session::new(2, 2).unwrap();
    m4.add_node(1, &[0.0, 0.0]).unwrap();
    m4.add_node(2, &[1.0, 0.0]).unwrap();
    m4.fix_node(1, &[0, 1]).unwrap();
    m4.fix_node(2, &[1]).unwrap();
    m4.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p4 = m4.plain_pattern();
    m4.nodal_load(p4, 2, vec![1.0, 0.0]).unwrap();
    let integ4 = Integrator::MinUnbalDispNorm {
        dlambda1: -0.1,
        jd: 1,
        min_lambda: 0.02,
        max_lambda: 1.0,
    };
    let mut prev = 0.0;
    let expect4 = [-0.1, -0.05, -0.025, -0.02, -0.02];
    for &de in &expect4 {
        let s = m4
            .run_with(SolverKind::BandGeneral, 1, integ4, newton())
            .unwrap();
        assert!(((s.time - prev) - de).abs() < 1e-12, "negative step sign");
        assert!((m4.node_disp(2).unwrap()[0] - 0.01 * s.time).abs() < 1e-12);
        prev = s.time;
    }

    // 5) 首步固定为 dlambda1（不 clamp）；min/max 只约束后续步
    //    dlambda1=0.5 > maxLambda=0.1 → 增量 [0.5, 0.1, 0.05, …]
    let mut m5 = build_elastic_1dof_simple();
    let integ5 = Integrator::MinUnbalDispNorm {
        dlambda1: 0.5,
        jd: 1,
        min_lambda: 0.01,
        max_lambda: 0.1,
    };
    let mut prev5 = 0.0;
    for (k, &de) in [0.5, 0.1, 0.05].iter().enumerate() {
        let s = m5
            .run_with(SolverKind::BandGeneral, 1, integ5, newton())
            .unwrap();
        assert!(
            ((s.time - prev5) - de).abs() < 1e-12,
            "first-step-unclamped step {}: Δλ {} vs {de}",
            k + 1,
            s.time - prev5
        );
        prev5 = s.time;
    }
    //    dlambda1=0.001 < minLambda=0.02 → 增量 [0.001, 0.02, 0.02, …]
    let mut m6 = build_elastic_1dof_simple();
    let integ6 = Integrator::MinUnbalDispNorm {
        dlambda1: 0.001,
        jd: 1,
        min_lambda: 0.02,
        max_lambda: 1.0,
    };
    let mut prev6 = 0.0;
    for &de in &[0.001, 0.02, 0.02] {
        let s = m6
            .run_with(SolverKind::BandGeneral, 1, integ6, newton())
            .unwrap();
        assert!(
            ((s.time - prev6) - de).abs() < 1e-12,
            "first-step-below-min: Δλ {} vs {de}",
            s.time - prev6
        );
        prev6 = s.time;
    }
}

#[test]
fn min_unbal_disp_norm_failure_rollback_and_continue() {
    // (a) maxIter=1 不足以收敛 → Convergence，状态回滚（含 toJSON 逐位一致：Truss length/dir 缓存）
    let mut m = build_softening_1dof();
    let json_before = m.to_json_string().unwrap();
    let fail_alg = Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 1,
    };
    let integ = Integrator::MinUnbalDispNorm {
        dlambda1: 5.0,
        jd: 5,
        min_lambda: 1e-8,
        max_lambda: 100.0,
    };
    let e = m
        .run_with(SolverKind::BandGeneral, 1, integ, fail_alg)
        .expect_err("maxIter=1 must fail");
    assert_eq!(e.code(), "convergence", "unexpected: {e}");
    assert_eq!(m.time, 0.0);
    assert_eq!(m.node_disp(2).unwrap()[0], 0.0);
    assert_eq!(m.axial_force(1).unwrap(), 0.0);
    assert_eq!(m.to_json_string().unwrap(), json_before);

    // (b) 更大迭代上限 + dlambda1=5 成功（爬升段解析解）
    let st = m
        .run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::MinUnbalDispNorm {
                dlambda1: 5.0,
                jd: 5,
                min_lambda: 1e-8,
                max_lambda: 100.0,
            },
            newton(),
        )
        .unwrap();
    assert!((st.time - 5.0).abs() < 1e-12);
    let s = 5.0f64; // 单步 t=5：σ = -t/A = -2.5 → 2η−η² = 0.625
    let eta = 1.0 - (1.0 - s / 8.0).sqrt();
    let u_expect = -0.02 * eta;
    let u = m.node_disp(2).unwrap()[0];
    assert!((u - u_expect).abs() < 1e-9, "u {u} vs analytic {u_expect}");
    assert!((m.axial_force(1).unwrap() + 5.0).abs() < 1e-9);

    // (c) dlambda1 过大（越过峰值 t=8 无平衡解）→ 失败回滚 t 不变；小步长可继续
    let mut mb = build_softening_1dof();
    let big = mb.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::MinUnbalDispNorm {
            dlambda1: 8.5,
            jd: 5,
            min_lambda: 1e-8,
            max_lambda: 100.0,
        },
        newton(),
    );
    match big {
        Ok(_) => panic!("dlambda1=8.5 beyond peak t=8 must not converge"),
        Err(e) => assert!(
            e.code() == "convergence" || e.code() == "singular",
            "unexpected error code: {e}"
        ),
    }
    assert_eq!(mb.time, 0.0);
    assert_eq!(mb.node_disp(2).unwrap()[0], 0.0);
    assert_eq!(mb.axial_force(1).unwrap(), 0.0);
    // 换小步长继续
    let ok = Integrator::MinUnbalDispNorm {
        dlambda1: 0.5,
        jd: 1,
        min_lambda: 1e-8,
        max_lambda: 10.0,
    };
    let st1 = mb
        .run_with(SolverKind::BandGeneral, 1, ok, newton())
        .unwrap();
    assert!((st1.time - 0.5).abs() < 1e-12);
    let eta05 = 1.0 - (1.0f64 - 0.5 / 8.0).sqrt();
    assert!((mb.node_disp(2).unwrap()[0] + 0.02 * eta05).abs() < 1e-9);
    let st2 = mb
        .run_with(SolverKind::BandGeneral, 1, ok, newton())
        .unwrap();
    // 第二步增量 = 0.5·jd/k；k = 第二步迭代次数（此处 4 或 5）→ 用实际结果核对
    let dt2 = st2.time - st1.time;
    let k1 = st1.iterations[0];
    let exp2 = (0.5 * 1.0 / k1.max(1) as f64).clamp(1e-8, 10.0);
    assert!(
        (dt2 - exp2).abs() < 1e-12,
        "continued step 2: Δλ {dt2} vs {exp2} (k1={k1})"
    );
    assert!(st2.iterations[0] <= 10);
    assert!(mb.time > 0.5);
}

#[test]
fn min_unbal_disp_norm_supports_rigid_diaphragm() {
    // xz 平面壳墙（3×3 节点，底边固定）+ 顶层刚性隔板（master 8，slaves [7,9]；dir=2）
    fn build_wall() -> Session {
        let mut m = Session::new(3, 6).unwrap();
        for j in 0..3 {
            for i in 0..3 {
                let tag = 1 + j * 3 + i;
                m.add_node(tag, &[i as f64, 0.0, j as f64]).unwrap();
            }
        }
        let sec = feajs_api::ElasticMembranePlateSection::new(2000.0, 0.25, 0.1).unwrap();
        for j in 0..2 {
            for i in 0..2 {
                let a = 1 + j * 3 + i;
                m.add_shell_mitc4([a, a + 1, a + 4, a + 3], sec.clone())
                    .unwrap();
            }
        }
        for tag in 1..=3 {
            m.fix_node(tag, &[0, 1, 2, 3, 4, 5]).unwrap();
        }
        m.rigid_diaphragm(2, 8, &[7, 9]).unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 8, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            .unwrap();
        m
    }
    let integ = Integrator::MinUnbalDispNorm {
        dlambda1: 0.2,
        jd: 2,
        min_lambda: 1e-8,
        max_lambda: 1.0,
    };
    let alg = Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 30,
    };
    let mut a = build_wall();
    let st = a.run_with(SolverKind::BandGeneral, 3, integ, alg).unwrap();
    assert_eq!(st.steps, 3);
    assert_eq!(st.iterations, vec![2, 2, 2]);
    assert!((st.time - 0.6).abs() < 1e-12);
    // 与固定 LoadControl 0.2×3 同一 t 的位移一致（隔板 Newton 路径）
    let mut b = build_wall();
    let sb = b
        .run_with(
            SolverKind::BandGeneral,
            3,
            Integrator::LoadControl { step: 0.2 },
            alg,
        )
        .unwrap();
    assert!((sb.time - 0.6).abs() < 1e-12);
    let da = a.node_disp(8).unwrap();
    let db = b.node_disp(8).unwrap();
    for d in 0..6 {
        assert!(
            (da[d] - db[d]).abs() < 1e-10,
            "dof {d}: {} vs {}",
            da[d],
            db[d]
        );
    }
    // 隔板主从关系在 MinUnbalDispNorm 下仍满足：slave 7 与 master 8 同 ux
    assert!((a.node_disp(7).unwrap()[0] - da[0]).abs() < 1e-12);
}

#[test]
fn integrator_parameter_errors() {
    // --- ArcLength 参数 ---
    let mut m = build_softening_1dof();
    for (bad, code) in [
        (0.0, "badArgs"),
        (-0.003, "badArgs"),
        (f64::NAN, "nonFinite"),
        (f64::INFINITY, "nonFinite"),
    ] {
        let r = m.run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::ArcLength { step: bad },
            newton(),
        );
        expect_err(r, code);
        assert_eq!(m.time, 0.0);
    }
    // Linear 算法 + ArcLength → badArgs
    let r = m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::ArcLength { step: 0.003 },
        Algorithm::Linear,
    );
    let msg = expect_err(r, "badArgs");
    assert!(msg.contains("ArcLength"), "{msg}");
    // Constant 系列：dP/dt = 0 → badArgs（消息含 dP/dt）
    {
        let mut mc = Session::new(2, 2).unwrap();
        mc.add_node(1, &[0.0, 0.0]).unwrap();
        mc.add_node(2, &[10.0, 0.0]).unwrap();
        mc.fix_node(1, &[0, 1]).unwrap();
        mc.fix_node(2, &[1]).unwrap();
        mc.add_truss(
            1,
            2,
            2.0,
            Box::new(Concrete01::new(FPC, EPSC0, FPCU, EPSCU).unwrap()),
        )
        .unwrap();
        let p = mc.plain_pattern_with(Box::new(Constant::new(1.0)) as Box<dyn TimeSeries>);
        mc.nodal_load(p, 2, vec![-1.0, 0.0]).unwrap();
        let r = mc.run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::ArcLength { step: 0.003 },
            newton(),
        );
        let msg = expect_err(r, "badArgs");
        assert!(msg.contains("dP/dt"), "{msg}");
        // 无荷载（dP/dt=0）同样 badArgs
        let mut mz = Session::new(2, 2).unwrap();
        mz.add_node(1, &[0.0, 0.0]).unwrap();
        mz.add_node(2, &[10.0, 0.0]).unwrap();
        mz.fix_node(1, &[0, 1]).unwrap();
        mz.fix_node(2, &[1]).unwrap();
        mz.add_truss(
            1,
            2,
            2.0,
            Box::new(Concrete01::new(FPC, EPSC0, FPCU, EPSCU).unwrap()),
        )
        .unwrap();
        let r = mz.run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::ArcLength { step: 0.003 },
            newton(),
        );
        expect_err(r, "badArgs");
    }
    // ArcLength + rigidDiaphragm → unimplemented
    {
        let mut md = Session::new(3, 6).unwrap();
        md.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
        md.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
        md.add_node(3, &[0.0, 0.0, 1.0]).unwrap();
        md.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
        md.rigid_diaphragm(2, 2, &[3]).unwrap();
        let p = md.plain_pattern();
        md.nodal_load(p, 3, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            .unwrap();
        let r = md.run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::ArcLength { step: 0.01 },
            newton(),
        );
        let msg = expect_err(r, "unimplemented");
        assert!(msg.contains("rigidDiaphragm"), "{msg}");
    }

    // --- MinUnbalDispNorm 参数 ---
    let mut me = {
        let mut x = Session::new(2, 2).unwrap();
        x.add_node(1, &[0.0, 0.0]).unwrap();
        x.add_node(2, &[1.0, 0.0]).unwrap();
        x.fix_node(1, &[0, 1]).unwrap();
        x.fix_node(2, &[1]).unwrap();
        x.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
            .unwrap();
        let p = x.plain_pattern();
        x.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        x
    };
    for (integ, code) in [
        (
            Integrator::MinUnbalDispNorm {
                dlambda1: 0.0,
                jd: 5,
                min_lambda: 1e-8,
                max_lambda: 1.0,
            },
            "badArgs",
        ),
        (
            Integrator::MinUnbalDispNorm {
                dlambda1: f64::NAN,
                jd: 5,
                min_lambda: 1e-8,
                max_lambda: 1.0,
            },
            "nonFinite",
        ),
        (
            Integrator::MinUnbalDispNorm {
                dlambda1: 0.05,
                jd: 0,
                min_lambda: 1e-8,
                max_lambda: 1.0,
            },
            "badArgs",
        ),
        (
            Integrator::MinUnbalDispNorm {
                dlambda1: 0.05,
                jd: 5,
                min_lambda: 0.0,
                max_lambda: 1.0,
            },
            "badArgs",
        ),
        (
            Integrator::MinUnbalDispNorm {
                dlambda1: 0.05,
                jd: 5,
                min_lambda: 2.0,
                max_lambda: 1.0,
            },
            "badArgs",
        ),
        (
            Integrator::MinUnbalDispNorm {
                dlambda1: 0.05,
                jd: 5,
                min_lambda: 1e-8,
                max_lambda: f64::INFINITY,
            },
            "nonFinite",
        ),
        (
            Integrator::MinUnbalDispNorm {
                dlambda1: 0.05,
                jd: 5,
                min_lambda: f64::NAN,
                max_lambda: 1.0,
            },
            "nonFinite",
        ),
    ] {
        let r = me.run_with(SolverKind::BandGeneral, 1, integ, newton());
        expect_err(r, code);
        assert_eq!(me.time, 0.0);
        assert_eq!(me.node_disp(2).unwrap()[0], 0.0);
    }

    // Checkpoint: 旧积分器行为不变（LoadControl 仍线性/新参数无影响）
    let mut ml = {
        let mut x = Session::new(2, 2).unwrap();
        x.add_node(1, &[0.0, 0.0]).unwrap();
        x.add_node(2, &[1.0, 0.0]).unwrap();
        x.fix_node(1, &[0, 1]).unwrap();
        x.fix_node(2, &[1]).unwrap();
        x.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
            .unwrap();
        let p = x.plain_pattern();
        x.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
        x
    };
    let s = ml
        .run_with(
            SolverKind::BandGeneral,
            2,
            Integrator::LoadControl { step: 0.5 },
            Algorithm::Linear,
        )
        .unwrap();
    assert_eq!(s.steps, 2);
    assert!((s.time - 1.0).abs() < 1e-14);
    assert!((ml.node_disp(2).unwrap()[0] - 0.01).abs() < 1e-12);
}
