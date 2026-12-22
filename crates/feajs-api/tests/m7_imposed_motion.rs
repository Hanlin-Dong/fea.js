// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-10 · `imposedMotion`（规定节点位移时程 / 支座位移，静力 LoadControl）测试（clean-room）。
//!
//! 语义（`docs/specs/M7-10-imposed-motion.md`）：
//! - `Session::imposed_motion(node, dof, series)`（Rust `dof` 0-based；JS 1-based）：LoadControl 每步末
//!   `t_new = t + stepSize` 把节点 `node` 的 `dof` 位移置为 `series.factor_at(t_new)`（与荷载 `P(t)` 同口径）；
//!   其余自由 dof 正常求解（含几何/材料非线性、P-Delta）；`disp == disp_commit == series(t_new)`；
//! - t=0 初始状态：创建成功时 `disp`/`disp_commit = series.factor_at(self.time)`（Path 首值 / Constant 常数即生效，
//!   Linear 为 0）；不触发平衡求解；
//! - 反力 `R = f_int − P` 全 dof（规定 dof 非零且平衡）；固定与未固定 dof 均可；
//! - 仅 LoadControl（Linear / NewtonRaphson / ModifiedNewton / M7-04 四算法）；其他路径 → `unimplemented`；
//! - 与 `rigidDiaphragm` / `equalDOF` / `rigidLink` 互斥（模型有约束 → `unimplemented`，被约束从 dof → `badArgs`）；
//! - M6.5 快照 `imposedMotions: [{node, dof, series}]`（旧快照空列表兼容）。

#![allow(clippy::needless_range_loop)]

use feajs_api::{
    Algorithm, Constant, ExplicitDifference, GeneralizedAlpha, GeneralizedAlphaOptions, Hht,
    ImposedMotion, Integrator, Linear, Newmark, Path, ResponseSpectrumOptions, Session, TimeSeries,
    TransientIntegrator, Trbdf2, Trig,
};
use feajs_core::{FeaError, UniaxialMaterial};
use feajs_materials::{Elastic, Steel01};
use feajs_numerics::SolverKind;
use serde_json::Value;

const BG: SolverKind = SolverKind::BandGeneral;

fn assert_close(got: f64, want: f64, tol: f64, what: &str) {
    let d = (got - want).abs();
    let scale = want.abs().max(1.0);
    assert!(
        d <= tol * scale,
        "{what}: got {got:.12e}, want {want:.12e}, |Δ| = {d:.3e} > {:.1e}",
        tol * scale
    );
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

fn all_algorithms() -> Vec<(&'static str, Algorithm)> {
    vec![
        ("Linear", Algorithm::Linear),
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

/// 1D 杆链（`ndm = 1, ndf = 1`）：`n` 个节点 `x = 0, 4, …`，单元 `k–k+1`（`A = 2, E = 1000`
/// → `EA = 2000`、单杆刚度 `k = EA/L = 500`）。不自动固定任何节点（测试自行 fix / 规定位移）。
fn chain(n: i32) -> Session {
    let mut m = Session::new(1, 1).unwrap();
    for k in 1..=n {
        m.add_node(k, &[((k - 1) as f64) * 4.0]).unwrap();
    }
    for k in 1..n {
        m.add_truss(k, k + 1, 2.0, Box::new(Elastic::new(1000.0).unwrap()))
            .unwrap();
    }
    m
}

/// 2D 悬臂梁：节点 1 `(0,0)` → 2 `(0,10)`；`A=4, E=2000, I=100` → `EA=8000, EI=200000`。
fn beam2d(pdelta: bool) -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 10.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d_with(1, 2, 4.0, 2000.0, 100.0, pdelta).unwrap();
    m
}

fn err_of<T>(r: Result<T, FeaError>) -> FeaError {
    match r {
        Ok(_) => panic!("expected Err"),
        Err(e) => e,
    }
}

fn json_of(m: &Session) -> Value {
    serde_json::from_str(&m.to_json_string().unwrap()).unwrap()
}

struct ConstNaN;
impl TimeSeries for ConstNaN {
    fn type_name(&self) -> &'static str {
        "ConstNaN"
    }
    fn factor_at(&self, _t: f64) -> f64 {
        f64::NAN
    }
    fn clone_box(&self) -> Box<dyn TimeSeries> {
        Box::new(ConstNaN)
    }
}

struct CustomSeries;
impl TimeSeries for CustomSeries {
    fn type_name(&self) -> &'static str {
        "CustomSeries"
    }
    fn factor_at(&self, t: f64) -> f64 {
        t
    }
    fn clone_box(&self) -> Box<dyn TimeSeries> {
        Box::new(CustomSeries)
    }
}

// ---------------------------------------------------------------------------
// 1. 轴向杆支座沉降（解析对照）
// ---------------------------------------------------------------------------

#[test]
fn axial_bar_support_settlement_matches_analytic_linear_series() {
    // 两杆串联 1(0)–2(4)–3(8)，k = 500；节点 1、3 固定；节点 1 支座沉降 δ(t) = 0.01·t（LinearSeries）。
    // 线性解：u2 = δ/2；N = EA(u2 − δ)/L = −250δ（压）；R1 = +250δ、R2 = 0、R3 = −250δ、ΣR = 0。
    let mut m = chain(3);
    m.fix_node(1, &[0]).unwrap();
    m.fix_node(3, &[0]).unwrap();
    m.imposed_motion(1, 0, Box::new(Linear::new(0.01))).unwrap();
    assert_eq!(m.imposed_motion_count(), 1);
    assert_eq!(m.node_disp(1).unwrap()[0], 0.0, "Linear t=0 → 0");

    let r = m.run_static(BG, 3, 1.0).unwrap();
    assert_eq!(r.steps, 3);
    assert_eq!(r.time, 3.0);

    // 逐步验证（每步末 t = 1, 2, 3 → δ = 0.01, 0.02, 0.03）
    for (step, t) in [1.0_f64, 2.0, 3.0].iter().enumerate() {
        let mut mm = chain(3);
        mm.fix_node(1, &[0]).unwrap();
        mm.fix_node(3, &[0]).unwrap();
        mm.imposed_motion(1, 0, Box::new(Linear::new(0.01)))
            .unwrap();
        mm.run_static(BG, step + 1, 1.0).unwrap();
        let delta = 0.01 * t;
        assert_close(mm.node_disp(1).unwrap()[0], delta, 1e-12, "u1 = series(t)");
        assert_close(mm.node_disp(2).unwrap()[0], delta / 2.0, 1e-12, "u2 = δ/2");
        assert_close(mm.node_disp(3).unwrap()[0], 0.0, 1e-12, "u3 = 0");
        let n = -250.0 * delta;
        assert_close(mm.axial_force(1).unwrap(), n, 1e-11, "N1 = EA(u2−u1)/L");
        assert_close(mm.axial_force(2).unwrap(), n, 1e-11, "N2 = N1");
        let rr = mm.reactions();
        assert_close(rr[0], 250.0 * delta, 1e-11, "R1 = −N");
        assert_close(rr[1], 0.0, 1e-11, "R2 = 0");
        assert_close(rr[2], -250.0 * delta, 1e-11, "R3 = N");
        assert_close(rr.iter().sum::<f64>(), 0.0, 1e-10, "ΣR = 0");
        // 规定 dof 的 disp == dispCommit（JSON 核对）
        let v = json_of(&mm);
        let d = v["nodes"][0]["disp"][0].as_f64().unwrap();
        let dc = v["nodes"][0]["dispCommit"][0].as_f64().unwrap();
        assert_eq!(d, delta, "disp = series(t)");
        assert_eq!(dc, delta, "dispCommit = series(t)");
    }

    // 连续 3 步末态 = 单步 t=3 状态
    assert_close(m.node_disp(1).unwrap()[0], 0.03, 1e-12, "u1(3)");
    assert_close(m.node_disp(2).unwrap()[0], 0.015, 1e-12, "u2(3)");
    assert_close(m.axial_force(1).unwrap(), -7.5, 1e-11, "N1(3)");
    let rr = m.reactions();
    assert_close(rr[0], 7.5, 1e-11, "R1(3)");
    assert_close(rr[2], -7.5, 1e-11, "R3(3)");
    assert_close(rr.iter().sum::<f64>(), 0.0, 1e-10, "ΣR(3)");
}

#[test]
fn single_bar_fixed_both_ends_and_nonfixed_dof_prescribed() {
    // (a) 两端固定单杆：节点 1 固定 + 规定 δ，节点 2 固定 → 无自由 dof；N = −EAδ/L = −500δ。
    let mut m = Session::new(1, 1).unwrap();
    m.add_node(1, &[0.0]).unwrap();
    m.add_node(2, &[4.0]).unwrap();
    m.fix_node(1, &[0]).unwrap();
    m.fix_node(2, &[0]).unwrap();
    m.add_truss(1, 2, 2.0, Box::new(Elastic::new(1000.0).unwrap()))
        .unwrap();
    m.imposed_motion(1, 0, Box::new(Constant::new(0.02)))
        .unwrap();
    // t=0 初始状态：Constant 常数立即生效（disp = dispCommit = 0.02；未求解）
    assert_eq!(m.node_disp(1).unwrap()[0], 0.02);
    assert_eq!(
        json_of(&m)["nodes"][0]["dispCommit"][0].as_f64().unwrap(),
        0.02
    );
    assert_eq!(m.reactions(), vec![0.0, 0.0], "creation does not solve");
    m.run_static(BG, 1, 1.0).unwrap();
    assert_close(m.axial_force(1).unwrap(), -10.0, 1e-11, "N = −500δ");
    let rr = m.reactions();
    assert_close(rr[0], 10.0, 1e-11, "R1 = −N");
    assert_close(rr[1], -10.0, 1e-11, "R2 = N");
    assert_eq!(rr[0], 10.0);
    assert_eq!(rr[1], -10.0);
    assert_close(rr.iter().sum::<f64>(), 0.0, 1e-12, "ΣR = 0");

    // (b) 节点 1 固定、节点 2 自由但被规定位移（非固定 dof）：u2 = δ、N = +EAδ/L = +500δ。
    let mut f = Session::new(1, 1).unwrap();
    f.add_node(1, &[0.0]).unwrap();
    f.add_node(2, &[4.0]).unwrap();
    f.fix_node(1, &[0]).unwrap();
    f.add_truss(1, 2, 2.0, Box::new(Elastic::new(1000.0).unwrap()))
        .unwrap();
    f.imposed_motion(2, 0, Box::new(Linear::new(0.03))).unwrap();
    f.run_static(BG, 1, 1.0).unwrap();
    assert_eq!(
        f.node_disp(2).unwrap()[0],
        0.03,
        "non-fixed dof = series(t)"
    );
    let v = json_of(&f);
    assert_eq!(v["nodes"][1]["disp"][0].as_f64().unwrap(), 0.03);
    assert_eq!(v["nodes"][1]["dispCommit"][0].as_f64().unwrap(), 0.03);
    assert_close(f.axial_force(1).unwrap(), 15.0, 1e-11, "N = +500δ");
    let rr = f.reactions();
    assert_close(rr[0], -15.0, 1e-11, "R1 = −N");
    assert_close(rr[1], 15.0, 1e-11, "R2 = +N");
    assert_close(rr.iter().sum::<f64>(), 0.0, 1e-12, "ΣR = 0");
}

// ---------------------------------------------------------------------------
// 2. LoadControl 全部算法 + 悬臂梁支座转动 / 平动
// ---------------------------------------------------------------------------

#[test]
fn loadcontrol_all_algorithms_with_imposed_motion_match() {
    // 两杆串联，节点 1 规定 δ(t) = 0.01·t；7 种算法（Linear / Newton / Modified + M7-04 四算法）
    // 每步 u2 = δ/2、N = −250δ、反力一致。
    let mut reference: Option<(Vec<f64>, Vec<f64>, Vec<f64>)> = None;
    for (name, alg) in all_algorithms() {
        let mut m = chain(3);
        m.fix_node(1, &[0]).unwrap();
        m.fix_node(3, &[0]).unwrap();
        m.imposed_motion(1, 0, Box::new(Linear::new(0.01))).unwrap();
        let r = m.run_static_with(BG, 3, 1.0, alg).unwrap();
        assert_eq!(r.steps, 3, "{name}");
        assert_eq!(r.time, 3.0, "{name}");
        let u2 = m.node_disp(2).unwrap()[0];
        assert_close(u2, 0.015, 1e-9, &format!("{name}: u2(3)"));
        assert_close(
            m.axial_force(1).unwrap(),
            -7.5,
            1e-9,
            &format!("{name}: N(3)"),
        );
        let rr = m.reactions();
        assert_close(rr[0], 7.5, 1e-9, &format!("{name}: R1"));
        assert_close(rr[2], -7.5, 1e-9, &format!("{name}: R3"));
        let snap = (m.node_disp(1).unwrap(), m.node_disp(2).unwrap(), rr);
        match &reference {
            None => reference = Some(snap),
            Some((u1r, u2r, rref)) => {
                assert_close(snap.0[0], u1r[0], 1e-10, &format!("{name}: u1 vs ref"));
                assert_close(snap.1[0], u2r[0], 1e-10, &format!("{name}: u2 vs ref"));
                for (k, (a, b)) in snap.2.iter().zip(rref.iter()).enumerate() {
                    assert_close(*a, *b, 1e-10, &format!("{name}: R[{k}] vs ref"));
                }
            }
        }
    }
}

#[test]
fn cantilever_support_rotation_and_translation_rigid_motion() {
    // 悬臂梁 1(0,0)–2(0,10)，EI = 200000；节点 1 固定三 dof。
    // (a) 节点 1 rz 规定 θ(t) = Trig(period=4, factor=0.01) = 0.01·sin(πt/2)：
    //     自由端刚体转动 u2 = [−θH, 0, θ]，零内力/零反力。
    let mut m = beam2d(false);
    m.imposed_motion(
        1,
        2,
        Box::new(Trig::new(0.0, 100.0, 4.0, 0.01, 0.0, 0.0).unwrap()),
    )
    .unwrap();
    for step in 1..=4 {
        m.run_static(BG, 1, 1.0).unwrap();
        let t = step as f64;
        let theta = 0.01 * (std::f64::consts::PI * t / 2.0).sin();
        let d1 = m.node_disp(1).unwrap();
        let d2 = m.node_disp(2).unwrap();
        assert_close(d1[2], theta, 1e-12, "θ1 = series(t)");
        assert_close(d2[0], -theta * 10.0, 1e-11, "u2x = −θH");
        assert_close(d2[1], 0.0, 1e-11, "u2y = 0");
        assert_close(d2[2], theta, 1e-12, "rz2 = θ");
        assert_close(m.axial_force(1).unwrap(), 0.0, 1e-10, "N = 0");
        for (k, r) in m.reactions().iter().enumerate() {
            assert_close(*r, 0.0, 1e-9, &format!("R[{k}] = 0 (rigid rotation)"));
        }
    }

    // (b) 节点 1 ux 规定 δ(t) = Path([0, 0.02, 0, −0.02], useLast=true)：刚体平动 u2 = [δ, 0, 0]。
    let mut t = beam2d(false);
    t.imposed_motion(
        1,
        0,
        Box::new(Path::new(1.0, vec![0.0, 0.02, 0.0, -0.02], 1.0, 0.0, true).unwrap()),
    )
    .unwrap();
    for (step, want) in [0.02, 0.0, -0.02].iter().enumerate() {
        t.run_static(BG, 1, 1.0).unwrap();
        let d2 = t.node_disp(2).unwrap();
        assert_close(t.node_disp(1).unwrap()[0], *want, 1e-12, "u1x = series(t)");
        assert_close(d2[0], *want, 1e-12, &format!("u2x step {}", step + 1));
        assert_close(d2[1], 0.0, 1e-12, "u2y = 0");
        assert_close(d2[2], 0.0, 1e-12, "rz2 = 0");
        for r in t.reactions() {
            assert_close(r, 0.0, 1e-8, "R = 0 (rigid translation)");
        }
    }
}

#[test]
fn beam_rotation_settlement_matches_stiffness_equation() {
    // 竖向梁 1(0,0)–2(0,10)：EI = 200000。节点 1 固定 ux,uy；节点 2 固定 ux,uy（转动自由）；
    // 节点 1 rz 规定 θ（Path：t=1 → 0.01、t=2 → 0、t=3 → −0.01）。
    // 手算刚度：节点 2 rz 自由（M2 = 0）→ θ2 = −θ/2；M1 = 3EIθ/L = 600；剪力 V = 3EIθ/L² = 60。
    // 局部 v = −ux → 全局 R1x = −60、R2x = +60；R1rz = +600、R2rz = 0。
    let mut m = beam2d(false);
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[0, 1]).unwrap();
    m.imposed_motion(
        1,
        2,
        Box::new(Path::new(1.0, vec![0.0, 0.01, 0.0, -0.01], 1.0, 0.0, true).unwrap()),
    )
    .unwrap();
    let ei = 200000.0_f64;
    let l = 10.0_f64;
    for (step, theta) in [0.01_f64, 0.0, -0.01].iter().enumerate() {
        m.run_static(BG, 1, 1.0).unwrap();
        let d1 = m.node_disp(1).unwrap();
        let d2 = m.node_disp(2).unwrap();
        assert_close(d1[2], *theta, 1e-12, "θ1 = series(t)");
        assert_close(
            d2[2],
            -theta / 2.0,
            1e-11,
            &format!("θ2 = −θ/2 (step {})", step + 1),
        );
        let rr = m.reactions();
        assert_close(rr[0], -3.0 * ei * theta / (l * l), 1e-10, "R1x = −3EIθ/L²");
        assert_close(rr[1], 0.0, 1e-10, "R1y = 0");
        assert_close(rr[2], 3.0 * ei * theta / l, 1e-10, "R1rz = 3EIθ/L");
        assert_close(rr[3], 3.0 * ei * theta / (l * l), 1e-10, "R2x = +3EIθ/L²");
        assert_close(rr[4], 0.0, 1e-10, "R2y = 0");
        assert_close(rr[5], 0.0, 1e-10, "R2rz = 0");
        // 平衡：ΣFx = 0、ΣFy = 0、对原点 ΣMz = R1rz + R2rz + x2·R2y − y2·R2x = 600 − 10·60 = 0
        assert_close(rr[0] + rr[3], 0.0, 1e-10, "ΣFx = 0");
        assert_close(rr[1] + rr[4], 0.0, 1e-10, "ΣFy = 0");
        assert_close(
            rr[2] + rr[5] + (0.0 * rr[1] - 0.0 * rr[0]) + (0.0 * rr[4] - l * rr[3]),
            0.0,
            1e-9,
            "ΣMz(0) = 0",
        );
    }
}

#[test]
fn beam_axial_settlement_and_two_dof_superposition() {
    // (a) 轴向沉降：竖向梁 1(0,0)–2(0,10)，EA = 8000；节点 2 固定 ux,uy；节点 1 uy 规定 δ（ux,rz 固定）。
    //     N = EAδ/L = 800δ；R1y = −N、R2y = +N。
    let mut m = beam2d(false);
    m.fix_node(1, &[0, 2]).unwrap();
    m.fix_node(2, &[0, 1]).unwrap();
    m.imposed_motion(1, 1, Box::new(Linear::new(0.001)))
        .unwrap();
    m.run_static(BG, 1, 1.0).unwrap();
    assert_close(m.node_disp(1).unwrap()[1], 0.001, 1e-12, "u1y = δ");
    assert_close(m.node_disp(2).unwrap()[1], 0.0, 1e-12, "u2y = 0");
    let rr = m.reactions();
    assert_close(rr[1], 0.8, 1e-10, "R1y = +EA·(u1−u2)/L = +0.8 (受压)");
    assert_close(rr[4], -0.8, 1e-10, "R2y = −0.8");
    assert_close(rr[1] + rr[4], 0.0, 1e-10, "ΣFy = 0");

    // (b) 同节点两 dof 同时规定（ux 平动 + rz 转动）：悬臂自由端 u2x = δ − θH、rz2 = θ；
    //     与单独施加两分量的位移/反力叠加逐位一致（线性叠加）。
    let build = |ux: Option<f64>, rz: Option<f64>| {
        let mut s = beam2d(false);
        if let Some(d) = ux {
            s.imposed_motion(1, 0, Box::new(Constant::new(d))).unwrap();
        }
        if let Some(th) = rz {
            s.imposed_motion(1, 2, Box::new(Constant::new(th))).unwrap();
        }
        s.run_static(BG, 1, 1.0).unwrap();
        s
    };
    let both = build(Some(0.01), Some(0.004));
    let only_ux = build(Some(0.01), None);
    let only_rz = build(None, Some(0.004));
    let d2 = both.node_disp(2).unwrap();
    assert_close(d2[0], 0.01 - 0.004 * 10.0, 1e-11, "u2x = δ − θH");
    assert_close(d2[1], 0.0, 1e-11, "u2y = 0");
    assert_close(d2[2], 0.004, 1e-12, "rz2 = θ");
    let d_ux = only_ux.node_disp(2).unwrap();
    let d_rz = only_rz.node_disp(2).unwrap();
    for k in 0..3 {
        assert_close(
            d2[k],
            d_ux[k] + d_rz[k],
            1e-11,
            &format!("superpose d2[{k}]"),
        );
    }
    for (k, (a, b)) in both
        .reactions()
        .iter()
        .zip(only_ux.reactions().iter())
        .enumerate()
    {
        assert_close(
            *a,
            *b,
            1e-10,
            &format!("ux part only R[{k}] (rz rigid on cantilever)"),
        );
    }
}

// ---------------------------------------------------------------------------
// 3. P-Delta + 材料非线性循环
// ---------------------------------------------------------------------------

#[test]
fn pdelta_column_with_prescribed_tip_displacement_matches_analytic() {
    // 柱 1(0,0)–2(0,100)：A=10, E=30000, I=100, PDelta2D；EA=300000，EI=3000000，3EI/H³=9。
    // 顶节点 2：轴压 fy = −80（ConstantSeries，每步 −80）；规定 ux = δ（LinearSeries 0.02 → t=1 处 0.02）。
    // 几何刚度（N = −80 压）：K_eff = 3EI/H³ + N/H = 9 − 0.8 = 8.2 → R2x = 8.2·δ = 0.164、R1x = −0.164。
    // 轴向：uy2 = N·H/EA = −80·100/300000 = −0.0266667。
    let build = || {
        let mut m = Session::new(2, 3).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[0.0, 100.0]).unwrap();
        m.fix_node(1, &[0, 1, 2]).unwrap();
        m.add_beam2d_with(1, 2, 10.0, 30000.0, 100.0, true).unwrap();
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 2, vec![0.0, -80.0, 0.0]).unwrap();
        m
    };
    let mut m = build();
    m.imposed_motion(2, 0, Box::new(Linear::new(0.02))).unwrap();
    let r = m.run_static_with(BG, 1, 1.0, newton()).unwrap();
    assert_eq!(r.steps, 1);
    assert!(
        r.iterations[0] >= 2,
        "geometric nonlinearity needs iterations: {r:?}"
    );
    let d2 = m.node_disp(2).unwrap();
    assert_close(d2[0], 0.02, 1e-12, "ux2 = δ");
    assert_close(d2[1], -80.0 * 100.0 / 300000.0, 1e-10, "uy2 = NH/EA");
    let rr = m.reactions();
    assert_close(rr[3], 8.2 * 0.02, 1e-9, "R2x = (3EI/H³ + N/H)·δ");
    assert_close(rr[0], -8.2 * 0.02, 1e-9, "R1x = −R2x");
    assert_close(rr[4], 0.0, 1e-9, "R2y = 0 (free dof equilibrium)");
    assert_close(rr[1], 80.0, 1e-9, "R1y = +80 = −P_ext");
    // 对照：同模型无 imposedMotion，施加静力等效侧向荷载 F = 8.2·0.02 = 0.164（load control）
    let mut twin = build();
    let p = twin.plain_pattern_with(Box::new(Constant::new(1.0)));
    twin.nodal_load(p, 2, vec![0.164, 0.0, 0.0]).unwrap();
    twin.run_static_with(BG, 1, 1.0, newton()).unwrap();
    let dt = twin.node_disp(2).unwrap();
    for (k, (a, b)) in d2.iter().zip(dt.iter()).enumerate() {
        assert_close(*b, *a, 1e-8, &format!("load-control twin d2[{k}]"));
    }
    // 多步：pdelta 下 3 步线性 δ 递增（t = 1,2,3 → δ = 0.02,0.04,0.06）反应力线性 8.2·δ
    let mut ms = build();
    ms.imposed_motion(2, 0, Box::new(Linear::new(0.02)))
        .unwrap();
    ms.run_static_with(BG, 3, 1.0, newton()).unwrap();
    let d3 = ms.node_disp(2).unwrap();
    assert_close(d3[0], 0.06, 1e-11, "ux2(3)");
    assert_close(ms.reactions()[3], 8.2 * 0.06, 1e-9, "R2x(3)");

    // 审查修订（Nit）：P-Delta + imposedMotion 对全部 7 种 LoadControl 算法一致
    for (name, alg) in all_algorithms() {
        let mut ma = build();
        ma.imposed_motion(2, 0, Box::new(Linear::new(0.02)))
            .unwrap();
        let ra = ma.run_static_with(BG, 1, 1.0, alg).unwrap();
        let da = ma.node_disp(2).unwrap();
        assert_close(da[0], 0.02, 1e-10, &format!("{name}: ux2"));
        assert_close(
            da[1],
            -80.0 * 100.0 / 300000.0,
            1e-9,
            &format!("{name}: uy2"),
        );
        let rra = ma.reactions();
        assert_close(rra[3], 0.164, 1e-8, &format!("{name}: R2x"));
        assert_close(rra[0], -0.164, 1e-8, &format!("{name}: R1x"));
        assert_close(rra[1], 80.0, 1e-8, &format!("{name}: R1y"));
        assert_eq!(ra.steps, 1);
    }
}

#[test]
fn steel01_single_bar_cyclic_path_matches_material() {
    // 单杆（A=1, L=4, Steel01 Fy=1, E=1000, b=0.02）：节点 1 固定，节点 2 规定三角循环位移。
    // 屈服位移 uy = Fy·L/E = 0.004；路径到 ±0.008（2 倍屈服）后卸载反向。
    // 每步：ε = u/4；与独立 Steel01（set_trial_strain/commit_state）逐点对照；应变/应力/轴力一致。
    let mut m = Session::new(1, 1).unwrap();
    m.add_node(1, &[0.0]).unwrap();
    m.add_node(2, &[4.0]).unwrap();
    m.fix_node(1, &[0]).unwrap();
    m.add_truss(
        1,
        2,
        1.0,
        Box::new(Steel01::new(1.0, 1000.0, 0.02).unwrap()),
    )
    .unwrap();
    let disp = vec![
        0.0, 0.002, 0.004, 0.006, 0.008, 0.006, 0.004, 0.002, 0.0, -0.002, -0.004, -0.006, -0.008,
        -0.006, -0.004, -0.002, 0.0,
    ];
    let steps = disp.len() - 1;
    m.imposed_motion(
        2,
        0,
        Box::new(Path::new(1.0, disp.clone(), 1.0, 0.0, false).unwrap()),
    )
    .unwrap();
    let mut mat = Steel01::new(1.0, 1000.0, 0.02).unwrap();
    let mut yielded = false;
    let mut reversed = false;
    let mut prev_n = 0.0_f64;
    for k in 1..=steps {
        m.run_static_with(BG, 1, 1.0, newton()).unwrap();
        let u = m.node_disp(2).unwrap()[0];
        assert_close(u, disp[k], 1e-12, &format!("step {k}: u = Path(t)"));
        let eps = u / 4.0;
        mat.set_trial_strain(eps, 0.0).unwrap();
        mat.commit_state().unwrap();
        let n_el = m.axial_force(1).unwrap();
        let n_mat = mat.stress();
        assert_close(n_el, n_mat, 1e-9, &format!("step {k}: N = σ_Steel01"));
        if n_mat.abs() > 0.99 {
            yielded = true;
        }
        if yielded && n_mat * prev_n < 0.0 {
            reversed = true;
        }
        prev_n = n_mat;
        let rr = m.reactions();
        assert_close(rr[0], -n_el, 1e-9, &format!("step {k}: R1 = −N"));
        assert_close(rr[1], n_el, 1e-9, &format!("step {k}: R2 = +N"));
        assert_close(rr[0] + rr[1], 0.0, 1e-9, &format!("step {k}: ΣR = 0"));
        let v = json_of(&m);
        assert_eq!(v["nodes"][1]["disp"][0].as_f64().unwrap(), u);
        assert_eq!(v["nodes"][1]["dispCommit"][0].as_f64().unwrap(), u);
    }
    assert!(yielded, "path must yield (|σ| > 0.99)");
    assert!(reversed, "path must unload/reverse sign");

    // 全部算法在同一循环上给出一致的轴力/位移（nfree = 0，但验证每条路径的状态确定/提交）
    for (name, alg) in all_algorithms() {
        let mut mm = Session::new(1, 1).unwrap();
        mm.add_node(1, &[0.0]).unwrap();
        mm.add_node(2, &[4.0]).unwrap();
        mm.fix_node(1, &[0]).unwrap();
        mm.add_truss(
            1,
            2,
            1.0,
            Box::new(Steel01::new(1.0, 1000.0, 0.02).unwrap()),
        )
        .unwrap();
        mm.imposed_motion(
            2,
            0,
            Box::new(Path::new(1.0, disp.clone(), 1.0, 0.0, false).unwrap()),
        )
        .unwrap();
        mm.run_static_with(BG, steps, 1.0, alg).unwrap();
        assert_close(
            mm.node_disp(2).unwrap()[0],
            0.0,
            1e-12,
            &format!("{name}: u end"),
        );
        let mut mat2 = Steel01::new(1.0, 1000.0, 0.02).unwrap();
        for k in 1..=steps {
            // 复核末态：再走一遍材料（与 v 等价）
            mat2.set_trial_strain(disp[k] / 4.0, 0.0).unwrap();
            if k < steps {
                mat2.commit_state().unwrap();
            }
        }
        assert_close(
            mm.axial_force(1).unwrap(),
            mat2.stress(),
            1e-9,
            &format!("{name}: end stress after cyclic path"),
        );
    }
}

#[test]
fn steel01_two_bar_chain_with_free_node_cyclic_support_motion() {
    // 三节点链 1(0)–2(4)–3(8)：节点 1 固定；节点 3 固定 + 规定循环位移（支座往复）；
    // 两杆均 Steel01（A=2 → EA=2000, k=500; Fy=1, E=1000, b=0.02）；节点 2 自由（非线性平衡 N1 = N2）。
    let disp = vec![
        0.0, 0.004, 0.008, 0.012, 0.008, 0.004, 0.0, -0.004, -0.008, -0.012, -0.008, -0.004, 0.0,
    ];
    let steps = disp.len() - 1;
    let build = || {
        let mut m = Session::new(1, 1).unwrap();
        for k in 1..=3 {
            m.add_node(k, &[((k - 1) as f64) * 4.0]).unwrap();
        }
        m.fix_node(1, &[0]).unwrap();
        m.fix_node(3, &[0]).unwrap();
        m.add_truss(
            1,
            2,
            2.0,
            Box::new(Steel01::new(1.0, 1000.0, 0.02).unwrap()),
        )
        .unwrap();
        m.add_truss(
            2,
            3,
            2.0,
            Box::new(Steel01::new(1.0, 1000.0, 0.02).unwrap()),
        )
        .unwrap();
        m.imposed_motion(
            3,
            0,
            Box::new(Path::new(1.0, disp.clone(), 1.0, 0.0, false).unwrap()),
        )
        .unwrap();
        m
    };

    let mut m = build();
    let mut mat1 = Steel01::new(1.0, 1000.0, 0.02).unwrap();
    let mut mat2 = Steel01::new(1.0, 1000.0, 0.02).unwrap();
    let mut yielded = false;
    let mut max_u2 = 0.0_f64;
    for k in 1..=steps {
        let r = m.run_static_with(BG, 1, 1.0, newton()).unwrap();
        assert_eq!(r.steps, 1, "step {k}");
        let u2 = m.node_disp(2).unwrap()[0];
        let u3 = m.node_disp(3).unwrap()[0];
        assert_close(u3, disp[k], 1e-12, &format!("step {k}: u3 = Path(t)"));
        // 对称性：两杆同性质串联 → 应变相同 → u2 = u3/2
        assert_close(u2, u3 / 2.0, 1e-9, &format!("step {k}: u2 = u3/2"));
        max_u2 = max_u2.max(u2.abs());
        let n1 = m.axial_force(1).unwrap();
        let n2 = m.axial_force(2).unwrap();
        assert_close(n1, n2, 1e-8, &format!("step {k}: equilibrium N1 = N2"));
        // 独立材料对照（应变由收敛位移给出）
        mat1.set_trial_strain(u2 / 4.0, 0.0).unwrap();
        mat2.set_trial_strain((u3 - u2) / 4.0, 0.0).unwrap();
        mat1.commit_state().unwrap();
        mat2.commit_state().unwrap();
        assert_close(
            n1,
            2.0 * mat1.stress(),
            1e-8,
            &format!("step {k}: N1 = 2σ1"),
        );
        assert_close(
            n2,
            2.0 * mat2.stress(),
            1e-8,
            &format!("step {k}: N2 = 2σ2"),
        );
        if n1.abs() > 1.5 {
            yielded = true;
        }
        let rr = m.reactions();
        assert_close(rr[0], -n1, 1e-8, &format!("step {k}: R1 = −N1"));
        assert_close(rr[1], 0.0, 1e-8, &format!("step {k}: R2 = 0"));
        assert_close(rr[2], n2, 1e-8, &format!("step {k}: R3 = +N2"));
        assert_close(
            rr.iter().sum::<f64>(),
            0.0,
            1e-7,
            &format!("step {k}: ΣR = 0"),
        );
    }
    assert!(yielded, "chain must yield");
    assert!(max_u2 > 1e-3, "free node must move: max |u2| = {max_u2}");

    // 其他算法在强非线性链上收敛到相同（取峰值第 3 步与末态对照）
    let ref_after = |mm: &Session, k: usize| -> (f64, f64, f64) {
        // 由 callers 逐步 run；此闭包仅取当前状态
        let _ = k;
        (
            mm.node_disp(2).unwrap()[0],
            mm.axial_force(1).unwrap(),
            mm.axial_force(2).unwrap(),
        )
    };
    let mut ref_peak: Option<(f64, f64, f64)> = None;
    let mut ref_m = build();
    for k in 1..=steps {
        ref_m.run_static_with(BG, 1, 1.0, newton()).unwrap();
        if k == 3 {
            ref_peak = Some(ref_after(&ref_m, k));
        }
    }
    let ref_end = ref_after(&ref_m, steps);
    for (name, alg) in [
        (
            "ModifiedNewton",
            Algorithm::ModifiedNewton {
                tol: 1e-10,
                max_iter: 5000,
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
                max_iter: 60,
            },
        ),
        (
            "BFGS",
            Algorithm::BFGS {
                tol: 1e-10,
                max_iter: 60,
            },
        ),
    ] {
        let mut mm = build();
        for k in 1..=steps {
            mm.run_static_with(BG, 1, 1.0, alg).unwrap();
            if k == 3 {
                let p = ref_after(&mm, k);
                let r = ref_peak.unwrap();
                assert_close(p.0, r.0, 1e-7, &format!("{name}: peak u2"));
                assert_close(p.1, r.1, 1e-7, &format!("{name}: peak N1"));
                assert_close(p.2, r.2, 1e-7, &format!("{name}: peak N2"));
            }
        }
        let e = ref_after(&mm, steps);
        assert_close(e.0, ref_end.0, 1e-7, &format!("{name}: end u2"));
        assert_close(e.1, ref_end.1, 1e-7, &format!("{name}: end N1"));
        assert_close(e.2, ref_end.2, 1e-7, &format!("{name}: end N2"));
    }
}

// ---------------------------------------------------------------------------
// 4. 多 imposedMotion / 首值 / 时间序列
// ---------------------------------------------------------------------------

#[test]
fn multiple_imposed_motions_two_supports_and_mixed_fixed_free() {
    // 4 节点链（k=500）：节点 1 固定 + 规定 δ1(t)=0.01·t；节点 4 规定 δ4(t)=0.04·t（未固定 dof）；
    // 节点 2、3 自由。t=1：δ1=0.01、δ4=0.04 → 总伸长 0.03 / 3 杆 → 每杆伸长 0.01：
    // u2 = 0.02、u3 = 0.03、N = k·0.01 = 5（全拉）；R1 = −5、R4 = +5、R2 = R3 = 0，ΣR = 0。
    let mut m = chain(4);
    m.fix_node(1, &[0]).unwrap();
    m.imposed_motion(1, 0, Box::new(Linear::new(0.01))).unwrap();
    m.imposed_motion(4, 0, Box::new(Linear::new(0.04))).unwrap();
    assert_eq!(m.imposed_motion_count(), 2);
    m.run_static(BG, 1, 1.0).unwrap();
    assert_close(m.node_disp(1).unwrap()[0], 0.01, 1e-12, "u1");
    assert_close(m.node_disp(2).unwrap()[0], 0.02, 1e-12, "u2 = (2δ1+δ4)/3");
    assert_close(m.node_disp(3).unwrap()[0], 0.03, 1e-12, "u3 = (δ1+2δ4)/3");
    assert_close(
        m.node_disp(4).unwrap()[0],
        0.04,
        1e-12,
        "u4 = series(t) (non-fixed dof)",
    );
    for e in 1..=3 {
        assert_close(
            m.axial_force(e).unwrap(),
            5.0,
            1e-10,
            &format!("N{e} = k(δ4−δ1)/3"),
        );
    }
    let rr = m.reactions();
    assert_close(rr[0], -5.0, 1e-10, "R1");
    assert_close(rr[1], 0.0, 1e-10, "R2");
    assert_close(rr[2], 0.0, 1e-10, "R3");
    assert_close(rr[3], 5.0, 1e-10, "R4");
    assert_close(rr.iter().sum::<f64>(), 0.0, 1e-9, "ΣR = 0");

    // 两节点固定支座、两种不同序列（Linear / Constant）：δ1(t)=0.01·t、δ3=0.02（常值）
    // u2 = (δ1+δ3)/2；N1 = N2 = EA(u2−δ1)/L = 250(δ3−δ1)。
    let mut s = chain(3);
    s.fix_node(1, &[0]).unwrap();
    s.fix_node(3, &[0]).unwrap();
    s.imposed_motion(1, 0, Box::new(Linear::new(0.01))).unwrap();
    s.imposed_motion(3, 0, Box::new(Constant::new(0.02)))
        .unwrap();
    for (step, d1) in [0.01_f64, 0.02, 0.03].iter().enumerate() {
        s.run_static(BG, 1, 1.0).unwrap();
        let d3 = 0.02;
        assert_close(s.node_disp(2).unwrap()[0], (d1 + d3) / 2.0, 1e-12, "u2");
        let n = 250.0 * (d3 - d1);
        assert_close(
            s.axial_force(1).unwrap(),
            n,
            1e-10,
            &format!("N1 step {}", step + 1),
        );
        assert_close(s.axial_force(2).unwrap(), n, 1e-10, "N2 = N1");
    }
}

#[test]
fn constant_series_jump_and_path_first_value_and_t0_semantics() {
    // LinearSeries：t=0 → 0（创建时不改位移/反力）
    let mut lin = chain(3);
    lin.fix_node(1, &[0]).unwrap();
    lin.fix_node(3, &[0]).unwrap();
    lin.imposed_motion(1, 0, Box::new(Linear::new(0.01)))
        .unwrap();
    assert_eq!(lin.node_disp(1).unwrap()[0], 0.0);
    assert_eq!(lin.reactions(), vec![0.0, 0.0, 0.0]);

    // PathSeries 首值非零：[0.01, 0.02, 0.03, 0.01]（dt=1, start=0, useLast=false）
    // 创建时 disp = dispCommit = series(0) = 0.01（不求解）；t=1 → 0.02、t=2 → 0.03、t=3 → 0（端点 0）。
    let mut p = chain(3);
    p.fix_node(1, &[0]).unwrap();
    p.fix_node(3, &[0]).unwrap();
    p.imposed_motion(
        1,
        0,
        Box::new(Path::new(1.0, vec![0.01, 0.02, 0.03, 0.01], 1.0, 0.0, false).unwrap()),
    )
    .unwrap();
    assert_eq!(p.node_disp(1).unwrap()[0], 0.01, "Path t=0 = first value");
    assert_eq!(
        json_of(&p)["nodes"][0]["dispCommit"][0].as_f64().unwrap(),
        0.01
    );
    assert_eq!(p.reactions(), vec![0.0, 0.0, 0.0], "no solve at creation");
    for (step, want) in [0.02_f64, 0.03, 0.0].iter().enumerate() {
        p.run_static(BG, 1, 1.0).unwrap();
        let u1 = p.node_disp(1).unwrap()[0];
        assert_close(u1, *want, 1e-12, &format!("Path step {}: u1", step + 1));
        assert_close(p.node_disp(2).unwrap()[0], want / 2.0, 1e-12, "u2 = δ/2");
        assert_close(p.axial_force(1).unwrap(), -250.0 * want, 1e-10, "N = −250δ");
        let v = json_of(&p);
        assert_eq!(v["nodes"][0]["disp"][0].as_f64().unwrap(), *want);
        assert_eq!(v["nodes"][0]["dispCommit"][0].as_f64().unwrap(), *want);
    }

    // ConstantSeries 阶跃：创建时 u1 = δ；首步 t=1 即 δ（阶跃直接施加）：u2 = δ/2、N = −250δ、R1 = +250δ。
    let mut c = chain(3);
    c.fix_node(1, &[0]).unwrap();
    c.fix_node(3, &[0]).unwrap();
    c.imposed_motion(1, 0, Box::new(Constant::new(0.02)))
        .unwrap();
    assert_eq!(c.node_disp(1).unwrap()[0], 0.02, "Constant t=0 = δ");
    assert_eq!(c.reactions(), vec![0.0, 0.0, 0.0]);
    c.run_static(BG, 1, 1.0).unwrap();
    assert_close(c.node_disp(2).unwrap()[0], 0.01, 1e-12, "u2 = δ/2");
    assert_close(c.axial_force(1).unwrap(), -5.0, 1e-10, "N = −250δ");
    let rr = c.reactions();
    assert_close(rr[0], 5.0, 1e-10, "R1 = +250δ");
    assert_close(rr[2], -5.0, 1e-10, "R3 = −250δ");
    assert_close(rr.iter().sum::<f64>(), 0.0, 1e-10, "ΣR = 0");
}

#[test]
fn trig_series_inside_and_outside_window() {
    // Trig(tStart=0, tEnd=2, period=4, factor=0.01, shift=0, zeroShift=0)：
    // t=0 → 0；t=1 → 0.01；t=2 → 0；t=3,4 → 0（窗口外）。
    let mut m = chain(3);
    m.fix_node(1, &[0]).unwrap();
    m.fix_node(3, &[0]).unwrap();
    m.imposed_motion(
        1,
        0,
        Box::new(Trig::new(0.0, 2.0, 4.0, 0.01, 0.0, 0.0).unwrap()),
    )
    .unwrap();
    assert_eq!(m.node_disp(1).unwrap()[0], 0.0, "Trig(0) = 0");
    for (step, want) in [(1, 0.01_f64), (2, 0.0), (3, 0.0), (4, 0.0)] {
        for _ in 0..1 {
            m.run_static(BG, 1, 1.0).unwrap();
        }
        assert_close(
            m.node_disp(1).unwrap()[0],
            want,
            1e-12,
            &format!("t={step}"),
        );
        assert_close(
            m.node_disp(2).unwrap()[0],
            want / 2.0,
            1e-12,
            &format!("u2 t={step}"),
        );
        assert_close(
            m.axial_force(1).unwrap(),
            -250.0 * want,
            1e-10,
            &format!("N t={step}"),
        );
    }

    // 窗口内多步正弦（tEnd=100）：每步 u1 = 0.01·sin(πt/2)（Trig 内部同一公式）
    let mut s = chain(3);
    s.fix_node(1, &[0]).unwrap();
    s.fix_node(3, &[0]).unwrap();
    s.imposed_motion(
        1,
        0,
        Box::new(Trig::new(0.0, 100.0, 4.0, 0.01, 0.0, 0.0).unwrap()),
    )
    .unwrap();
    for step in 1..=6 {
        s.run_static(BG, 1, 1.0).unwrap();
        let want = 0.01 * (std::f64::consts::PI * step as f64 / 2.0).sin();
        assert_close(
            s.node_disp(1).unwrap()[0],
            want,
            1e-12,
            &format!("trig t={step}"),
        );
        assert_close(s.node_disp(2).unwrap()[0], want / 2.0, 1e-12, "u2");
    }
}

// ---------------------------------------------------------------------------
// 5. 校验错误 / 不支持路径
// ---------------------------------------------------------------------------

#[test]
fn creation_validation_errors_and_state_unchanged() {
    let mut m = chain(3);
    m.fix_node(1, &[0]).unwrap();
    m.fix_node(3, &[0]).unwrap();
    let before = m.to_json_string().unwrap();

    // 节点不存在 → badArgs
    let e = m
        .imposed_motion(99, 0, Box::new(Linear::new(1.0)))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("does not exist"), "{e}");
    // dof 越界（0-based ndf=1 → dof 1）→ badArgs
    let e = m
        .imposed_motion(1, 1, Box::new(Linear::new(1.0)))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("out of range"), "{e}");
    let e = m
        .imposed_motion(1, 7, Box::new(Linear::new(1.0)))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert_eq!(m.imposed_motion_count(), 0);
    assert_eq!(
        m.to_json_string().unwrap(),
        before,
        "failed calls leave state untouched"
    );

    // 非有限初值（自定义 TimeSeries 返回 NaN）→ nonFinite
    let e = m.imposed_motion(1, 0, Box::new(ConstNaN)).unwrap_err();
    assert_eq!(e.code(), "nonFinite", "{e}");
    assert_eq!(m.imposed_motion_count(), 0);
    assert_eq!(m.to_json_string().unwrap(), before);

    // 成功创建 → 重复 (node, dof) → badArgs
    m.imposed_motion(1, 0, Box::new(Linear::new(0.01))).unwrap();
    let after_one = m.to_json_string().unwrap();
    let e = m
        .imposed_motion(1, 0, Box::new(Linear::new(0.02)))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(
        e.to_string().contains("already has an imposedMotion"),
        "{e}"
    );
    assert_eq!(m.imposed_motion_count(), 1);
    assert_eq!(m.to_json_string().unwrap(), after_one);

    // 已有 imposedMotion 时再加约束 → unimplemented（消息含 imposedMotion）
    let e = m.equal_dof(2, 3, &[0]).unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert!(e.to_string().contains("imposedMotion"), "{e}");
    let e = m
        .rigid_link(feajs_core::RigidLinkKind::Bar, 2, 3)
        .unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    let e = m.rigid_diaphragm(3, 1, &[2]).unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert_eq!(m.to_json_string().unwrap(), after_one);

    // 约束冲突（创建 imposedMotion 时）：equalDOF 从 dof → badArgs「already constrained」
    let mut c = chain(3);
    c.fix_node(1, &[0]).unwrap();
    c.equal_dof(2, 3, &[0]).unwrap();
    let before_c = c.to_json_string().unwrap();
    let e = c
        .imposed_motion(3, 0, Box::new(Linear::new(1.0)))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    assert!(e.to_string().contains("equalDOF"), "{e}");
    assert_eq!(c.imposed_motion_count(), 0);
    assert_eq!(c.to_json_string().unwrap(), before_c);
    // 模型有约束（无关 dof）→ unimplemented（消息含 imposedMotion 与三类约束名）
    let e = c
        .imposed_motion(1, 0, Box::new(Linear::new(1.0)))
        .unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert!(e.to_string().contains("imposedMotion"), "{e}");
    assert!(e.to_string().contains("rigidDiaphragm"), "{e}");
    assert!(e.to_string().contains("equalDOF"), "{e}");
    assert!(e.to_string().contains("rigidLink"), "{e}");
    assert_eq!(c.imposed_motion_count(), 0);
    assert_eq!(c.to_json_string().unwrap(), before_c);

    // rigidLink("bar") 从节点平动冲突 → badArgs；主节点无冲突但模型有约束 → unimplemented
    let mut r = Session::new(2, 3).unwrap();
    r.add_node(1, &[0.0, 0.0]).unwrap();
    r.add_node(2, &[0.0, 10.0]).unwrap();
    r.add_node(3, &[2.0, 10.0]).unwrap();
    r.rigid_link(feajs_core::RigidLinkKind::Bar, 2, 3).unwrap();
    let e = r
        .imposed_motion(3, 0, Box::new(Linear::new(1.0)))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    let e = r
        .imposed_motion(3, 2, Box::new(Linear::new(1.0)))
        .unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert!(e.to_string().contains("imposedMotion"), "{e}");

    // 隔板从 dof 冲突 → badArgs（ndm=3, ndf=6，direction=3 → xy 平面从 dof {0,1,5}）
    let mut d = Session::new(3, 6).unwrap();
    d.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    d.add_node(2, &[2.0, 0.0, 0.0]).unwrap();
    d.rigid_diaphragm(3, 1, &[2]).unwrap();
    let e = d
        .imposed_motion(2, 1, Box::new(Linear::new(1.0)))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");
    let e = d
        .imposed_motion(2, 2, Box::new(Linear::new(1.0)))
        .unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert!(e.to_string().contains("imposedMotion"), "{e}");
}

#[test]
fn unsupported_paths_return_unimplemented_and_leave_state() {
    let build = || {
        let mut m = chain(3);
        m.fix_node(1, &[0]).unwrap();
        m.fix_node(3, &[0]).unwrap();
        m.imposed_motion(1, 0, Box::new(Linear::new(0.01))).unwrap();
        let p = m.plain_pattern();
        m.nodal_load(p, 2, vec![1.0]).unwrap();
        m.set_node_mass(2, &[1.0]).unwrap();
        m
    };
    let check = |m: &mut Session, e: &FeaError, needle: &str| {
        assert_eq!(e.code(), "unimplemented", "{e}");
        assert!(e.to_string().contains("imposedMotion"), "{e}");
        assert!(e.to_string().contains(needle), "{e}");
        let _ = m;
    };
    // DisplacementControl / ArcLength / MinUnbalDispNorm：run(0) 与 run(1) 均前置拒绝
    for steps in [0usize, 1] {
        let mut m = build();
        let before = m.to_json_string().unwrap();
        let e = m
            .run_with(
                BG,
                steps,
                Integrator::DisplacementControl {
                    node: 2,
                    dof: 0,
                    step: 0.01,
                },
                newton(),
            )
            .unwrap_err();
        check(&mut m, &e, "DisplacementControl");
        assert_eq!(m.time, 0.0);
        assert_eq!(m.to_json_string().unwrap(), before);

        let mut m = build();
        let e = m
            .run_with(BG, steps, Integrator::ArcLength { step: 0.01 }, newton())
            .unwrap_err();
        check(&mut m, &e, "ArcLength");

        let mut m = build();
        let e = m
            .run_with(
                BG,
                steps,
                Integrator::MinUnbalDispNorm {
                    dlambda1: 0.1,
                    jd: 5,
                    min_lambda: 1e-8,
                    max_lambda: 1.0,
                },
                newton(),
            )
            .unwrap_err();
        check(&mut m, &e, "MinUnbalDispNorm");

        // transient：5 种积分器
        let integs: Vec<(&str, TransientIntegrator)> = vec![
            ("Newmark", TransientIntegrator::Newmark(Newmark::default())),
            ("HHT", TransientIntegrator::Hht(Hht::new(0.9).unwrap())),
            ("TRBDF2", TransientIntegrator::Trbdf2(Trbdf2)),
            (
                "GeneralizedAlpha",
                TransientIntegrator::GeneralizedAlpha(
                    GeneralizedAlpha::new(GeneralizedAlphaOptions::default()).unwrap(),
                ),
            ),
            (
                "ExplicitDifference",
                TransientIntegrator::ExplicitDifference(ExplicitDifference),
            ),
        ];
        for (_, integ) in &integs {
            let mut m = build();
            let before = m.to_json_string().unwrap();
            let e = m
                .run_transient_integrator(BG, steps, 0.01, *integ, newton())
                .unwrap_err();
            check(&mut m, &e, "transient");
            assert_eq!(m.time, 0.0);
            assert_eq!(m.to_json_string().unwrap(), before);
        }
    }
    // eigen / modalDamping / responseSpectrum → unimplemented
    let mut m = build();
    let before = m.to_json_string().unwrap();
    let e = m.eigen(1).unwrap_err();
    check(&mut m, &e, "eigen");
    let e = m.set_modal_damping(&[(0, 0.05)]).unwrap_err();
    check(&mut m, &e, "modalDamping");
    assert!(m.modal_damping().is_none());
    let opts = ResponseSpectrumOptions {
        spectrum: vec![(0.0, 1.0), (1.0, 1.0)],
        direction: 0,
        num_modes: None,
        combine: None,
        damping: None,
    };
    let e = m.response_spectrum(&opts).unwrap_err();
    check(&mut m, &e, "responseSpectrum");
    assert_eq!(
        m.to_json_string().unwrap(),
        before,
        "rejections leave state untouched"
    );

    // 快照仍可用（imposedMotion 支持）
    let text = m.to_json_string().unwrap();
    assert!(text.contains("\"imposedMotions\""));

    // 回归：无 imposedMotion 的模型这些路径照常（Linear 连杆 DisplacementControl 可用）
    let mut ok = chain(3);
    ok.fix_node(1, &[0]).unwrap();
    ok.fix_node(3, &[0]).unwrap();
    let p = ok.plain_pattern();
    ok.nodal_load(p, 2, vec![0.5]).unwrap();
    let r = ok
        .run_with(
            BG,
            1,
            Integrator::DisplacementControl {
                node: 2,
                dof: 0,
                step: 0.01,
            },
            newton(),
        )
        .unwrap();
    assert_eq!(r.steps, 1);
    assert_close(
        ok.node_disp(2).unwrap()[0],
        0.01,
        1e-12,
        "DC controlled disp",
    );
    let mut te = chain(3);
    te.fix_node(1, &[0]).unwrap();
    te.fix_node(3, &[0]).unwrap();
    te.set_node_mass(2, &[1.0]).unwrap();
    let r = te
        .run_transient(BG, 1, 0.01, Newmark::default(), newton())
        .unwrap();
    assert_eq!(r.steps, 1);
}

// ---------------------------------------------------------------------------
// 6. 记录器
// ---------------------------------------------------------------------------

#[test]
fn recorder_and_envelope_record_imposed_motion_steps() {
    use feajs_api::{NodeResponse, RecorderSpec};
    let mut m = chain(3);
    m.fix_node(1, &[0]).unwrap();
    m.fix_node(3, &[0]).unwrap();
    m.imposed_motion(1, 0, Box::new(Linear::new(0.01))).unwrap();
    let rec_disp = m
        .add_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap();
    let rec_react = m
        .add_recorder(RecorderSpec::Node {
            node: 1,
            dof: 0,
            response: NodeResponse::Reaction,
        })
        .unwrap();
    let env = m
        .add_envelope_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap();
    m.run_static(BG, 3, 1.0).unwrap();
    assert_eq!(m.recorders[rec_disp].times, vec![1.0, 2.0, 3.0]);
    for (k, want) in [0.005_f64, 0.01, 0.015].iter().enumerate() {
        assert_close(m.recorders[rec_disp].values[k], *want, 1e-11, "u2 recorder");
        assert_close(
            m.recorders[rec_react].values[k],
            250.0 * (0.01 * (k + 1) as f64),
            1e-10,
            "R1 recorder",
        );
    }
    let e = &m.envelopes[env];
    assert_eq!(e.count, 3);
    assert_close(e.max, 0.015, 1e-11, "env max");
    assert_close(e.min, 0.005, 1e-11, "env min");
    assert_close(e.abs_max, 0.015, 1e-11, "env absMax");
    assert_eq!(e.max_time, 3.0);
    assert_eq!(e.min_time, 1.0);
}

// ---------------------------------------------------------------------------
// 7. M6.5 快照
// ---------------------------------------------------------------------------

fn build_imposed_chain() -> Session {
    // 两杆串联 1(0)–2(4)–3(8)：节点 1 固定 + 规定 Path 循环；节点 3 固定；节点 2 自由。
    let mut m = chain(3);
    m.fix_node(1, &[0]).unwrap();
    m.fix_node(3, &[0]).unwrap();
    m.imposed_motion(
        1,
        0,
        Box::new(Path::new(1.0, vec![0.0, 0.01, 0.02, 0.01, 0.0, -0.01], 1.0, 0.0, true).unwrap()),
    )
    .unwrap();
    m.imposed_motion(2, 0, Box::new(Linear::new(0.001)))
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.0]).unwrap();
    m
}

#[test]
fn snapshot_roundtrip_json_binary_all_series_types() {
    let mut m = chain(3);
    m.fix_node(1, &[0]).unwrap();
    m.fix_node(3, &[0]).unwrap();
    m.imposed_motion(1, 0, Box::new(Linear::new(0.01))).unwrap();
    m.imposed_motion(
        3,
        0,
        Box::new(Path::new(1.0, vec![0.001, 0.002, 0.003], 1.0, 0.0, true).unwrap()),
    )
    .unwrap();
    m.run_static(BG, 2, 1.0).unwrap();
    let text = m.to_json_string().unwrap();
    let v: Value = serde_json::from_str(&text).unwrap();
    assert_eq!(
        v["imposedMotions"],
        serde_json::json!([
            {"node": 1, "dof": 0, "series": {"type": "Linear", "factor": 0.01}},
            {"node": 3, "dof": 0, "series": {"type": "Path", "dt": 1.0, "values": [0.001, 0.002, 0.003], "factor": 1.0, "startTime": 0.0, "useLast": true}},
        ])
    );
    // JSON 往返逐字节 + 恢复后状态一致
    let back = Session::from_json_str(&text).unwrap();
    assert_eq!(back.imposed_motion_count(), 2);
    assert_eq!(back.to_json_string().unwrap(), text);
    assert_eq!(back.node_disp(2).unwrap(), m.node_disp(2).unwrap());
    assert_eq!(back.reactions(), m.reactions());
    // 二进制往返逐字节 + JSON 一致
    let bin = m.to_binary().unwrap();
    let b2 = Session::from_binary(&bin).unwrap();
    assert_eq!(b2.to_json_string().unwrap(), text);
    assert_eq!(b2.to_binary().unwrap(), bin);
    assert_eq!(b2.imposed_motion_count(), 2);

    // 四种时间序列类型均保留（Linear / Constant / Path / Trig）
    let mut t = chain(4);
    t.fix_node(1, &[0]).unwrap();
    t.fix_node(4, &[0]).unwrap();
    t.imposed_motion(1, 0, Box::new(Constant::new(0.005)))
        .unwrap();
    t.imposed_motion(2, 0, Box::new(Linear::new(0.003)))
        .unwrap();
    t.imposed_motion(
        3,
        0,
        Box::new(Path::new(0.5, vec![0.001, 0.002, 0.003], 2.0, 0.25, true).unwrap()),
    )
    .unwrap();
    t.imposed_motion(
        4,
        0,
        Box::new(Trig::new(0.0, 2.0, 1.0, 0.004, 0.25, 0.002).unwrap()),
    )
    .unwrap();
    let ts = t.to_json_string().unwrap();
    let tv: Value = serde_json::from_str(&ts).unwrap();
    let types: Vec<&str> = tv["imposedMotions"]
        .as_array()
        .unwrap()
        .iter()
        .map(|e| e["series"]["type"].as_str().unwrap())
        .collect();
    assert_eq!(types, vec!["Constant", "Linear", "Path", "Trig"]);
    let tb = Session::from_json_str(&ts).unwrap();
    assert_eq!(tb.to_json_string().unwrap(), ts);
    let tbb = Session::from_binary(&t.to_binary().unwrap()).unwrap();
    assert_eq!(tbb.to_json_string().unwrap(), ts);
    assert_eq!(tbb.to_binary().unwrap(), t.to_binary().unwrap());
    assert_eq!(tbb.imposed_motion_count(), 4);
}

#[test]
fn snapshot_mid_analysis_resume_matches_continuous() {
    // 循环规定位移（Path 含正负往返）中途 2 步快照 → JSON / 二进制恢复 → 续 3 步 == 连续 5 步
    let mut a = build_imposed_chain();
    a.run_static_with(BG, 5, 1.0, newton()).unwrap();
    let text5 = a.to_json_string().unwrap();
    let disp5 = a.node_disp(2).unwrap();
    let react5 = a.reactions();

    let mut b = build_imposed_chain();
    b.run_static_with(BG, 2, 1.0, newton()).unwrap();
    let text2 = b.to_json_string().unwrap();
    let mut mid = Session::from_json_str(&text2).unwrap();
    assert_eq!(mid.imposed_motion_count(), 2);
    let r = mid.run_static_with(BG, 3, 1.0, newton()).unwrap();
    assert_eq!(r.steps, 3);
    assert_eq!(
        mid.to_json_string().unwrap(),
        text5,
        "JSON resume == continuous"
    );
    assert_eq!(mid.node_disp(2).unwrap(), disp5);
    assert_eq!(mid.reactions(), react5);

    let mut mid_bin = Session::from_binary(&b.to_binary().unwrap()).unwrap();
    mid_bin.run_static_with(BG, 3, 1.0, newton()).unwrap();
    assert_eq!(
        mid_bin.to_json_string().unwrap(),
        text5,
        "binary resume == continuous"
    );
    assert_eq!(mid_bin.node_disp(2).unwrap(), disp5);
    assert_eq!(mid_bin.reactions(), react5);
    assert_eq!(mid_bin.to_binary().unwrap(), a.to_binary().unwrap());
}

#[test]
fn snapshot_t0_initial_value_roundtrips_without_reapply() {
    // 创建时 t=0 初值（Path 首值 0.01 / Constant 0.02）随节点 disp/dispCommit 保存；
    // 恢复**不**用 series(恢复时刻) 重写（例如 setTime 之后快照仍逐字节往返）。
    let mut m = chain(3);
    m.fix_node(1, &[0]).unwrap();
    m.fix_node(3, &[0]).unwrap();
    m.imposed_motion(
        1,
        0,
        Box::new(Path::new(1.0, vec![0.01, 0.02, 0.03, 0.01], 1.0, 0.0, false).unwrap()),
    )
    .unwrap();
    let t0 = m.to_json_string().unwrap();
    assert_eq!(json_of(&m)["nodes"][0]["disp"][0].as_f64().unwrap(), 0.01);
    let back = Session::from_json_str(&t0).unwrap();
    assert_eq!(back.to_json_string().unwrap(), t0);
    assert_eq!(back.node_disp(1).unwrap()[0], 0.01, "t=0 value preserved");
    let bb = Session::from_binary(&m.to_binary().unwrap()).unwrap();
    assert_eq!(bb.to_json_string().unwrap(), t0);

    // setTime 后（time=5，disp 仍为首值）：快照恢复不得重放 series(5) 覆盖 disp
    m.set_time(5.0).unwrap();
    let ts = m.to_json_string().unwrap();
    let tb = Session::from_json_str(&ts).unwrap();
    assert_eq!(tb.to_json_string().unwrap(), ts);
    assert_eq!(tb.node_disp(1).unwrap()[0], 0.01);
}

#[test]
fn snapshot_old_format_compatible_and_malformed_rejected() {
    let mut m = build_imposed_chain();
    m.run_static_with(BG, 2, 1.0, newton()).unwrap();
    let text = m.to_json_string().unwrap();
    let v: Value = serde_json::from_str(&text).unwrap();

    // 旧快照：删除 imposedMotions 字段 → 空列表兼容，重发空数组
    let mut old = v.clone();
    old.as_object_mut().unwrap().remove("imposedMotions");
    let back = Session::from_json_str(&serde_json::to_string(&old).unwrap()).unwrap();
    assert_eq!(back.imposed_motion_count(), 0);
    let re: Value = serde_json::from_str(&back.to_json_string().unwrap()).unwrap();
    assert_eq!(re["imposedMotions"], serde_json::json!([]));
    // 其余状态保留
    assert_eq!(back.node_disp(2).unwrap(), m.node_disp(2).unwrap());

    // 畸形 JSON → badArgs
    let bad = |f: &dyn Fn(&mut Value), needles: &[&str]| {
        let mut x = v.clone();
        f(&mut x);
        let e = err_of(Session::from_json_str(&serde_json::to_string(&x).unwrap()));
        assert_eq!(e.code(), "badArgs", "{needles:?}: {e}");
        for n in needles {
            assert!(e.to_string().contains(n), "missing {n:?} in {e}");
        }
    };
    bad(
        &|x| x["imposedMotions"] = serde_json::json!({}),
        &["imposedMotions", "array"],
    );
    bad(
        &|x| x["imposedMotions"][0]["extra"] = serde_json::json!(1),
        &["imposedMotions[0]", "extra"],
    );
    bad(
        &|x| {
            x["imposedMotions"][0]
                .as_object_mut()
                .unwrap()
                .remove("node");
        },
        &["imposedMotions[0]", "node"],
    );
    bad(
        &|x| {
            x["imposedMotions"][0]
                .as_object_mut()
                .unwrap()
                .remove("dof");
        },
        &["imposedMotions[0]", "dof"],
    );
    bad(
        &|x| {
            x["imposedMotions"][0]
                .as_object_mut()
                .unwrap()
                .remove("series");
        },
        &["imposedMotions[0]", "series"],
    );
    bad(
        &|x| x["imposedMotions"][0]["node"] = serde_json::json!(99),
        &["imposedMotions[0]", "99", "does not exist"],
    );
    bad(
        &|x| x["imposedMotions"][0]["dof"] = serde_json::json!(1),
        &["imposedMotions[0]", "out of range"],
    );
    bad(
        &|x| x["imposedMotions"][0]["dof"] = serde_json::json!(-1),
        &["imposedMotions[0]", "dof"],
    );
    bad(
        &|x| x["imposedMotions"][0]["dof"] = serde_json::json!(1.5),
        &["imposedMotions[0]", "dof"],
    );
    bad(
        &|x| x["imposedMotions"][1] = x["imposedMotions"][0].clone(),
        &["imposedMotions[1]", "already has"],
    );
    bad(
        &|x| x["imposedMotions"][0]["series"] = serde_json::json!("Linear"),
        &["imposedMotions[0]", "series"],
    );
    bad(
        &|x| x["imposedMotions"][0]["series"] = serde_json::json!({"type": "Spline"}),
        &["imposedMotions[0].series", "Spline"],
    );
    bad(
        &|x| x["imposedMotions"][0]["series"] = serde_json::json!({"type": "Linear"}),
        &["imposedMotions[0].series", "factor"],
    );
    bad(
        &|x| {
            x["imposedMotions"][0]["series"] =
                serde_json::json!({"type": "Linear", "factor": 1.0, "x": 2})
        },
        &["imposedMotions[0].series", "x"],
    );
    bad(
        &|x| x["imposedMotions"][0]["series"] = serde_json::json!({"type": "Path", "dt": 0.0, "values": [1.0], "factor": 1.0, "startTime": 0.0, "useLast": false}),
        &["imposedMotions[0].series", "dt"],
    );
    bad(
        &|x| x["imposedMotions"][0]["series"] = serde_json::json!({"type": "Trig", "tStart": 0.0, "tEnd": 1.0, "period": 0.0, "factor": 1.0, "shift": 0.0, "zeroShift": 0.0}),
        &["imposedMotions[0].series", "period"],
    );

    // 与约束冲突 / 约束共存 → badArgs / unimplemented
    let mut conflict = v.clone();
    conflict["equalDofs"] = serde_json::json!([{"master": 2, "slave": 1, "dofs": [0]}]);
    let e = err_of(Session::from_json_str(
        &serde_json::to_string(&conflict).unwrap(),
    ));
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("imposedMotions[0]"), "{e}");
    assert!(e.to_string().contains("already constrained"), "{e}");

    let mut co = v.clone();
    co["equalDofs"] = serde_json::json!([{"master": 2, "slave": 3, "dofs": [0]}]);
    let e = err_of(Session::from_json_str(&serde_json::to_string(&co).unwrap()));
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert!(e.to_string().contains("imposedMotion"), "{e}");

    // 二进制：旧记录（删 ImposedMotion 记录）→ 空列表；畸形 → badArgs
    use feajs_io::{decode_snapshot, encode_snapshot};
    let bytes = m.to_binary().unwrap();
    let (header, records) = decode_snapshot(&bytes).unwrap();
    assert_eq!(
        records
            .iter()
            .filter(|r| r.type_name == "ImposedMotion")
            .count(),
        2
    );
    let old_recs: Vec<_> = records
        .iter()
        .filter(|r| r.type_name != "ImposedMotion")
        .cloned()
        .collect();
    let ob = Session::from_binary(&encode_snapshot(&header, &old_recs).unwrap()).unwrap();
    assert_eq!(ob.imposed_motion_count(), 0);

    // 未知记录类型 → badArgs（支持名单含 ImposedMotion）
    {
        let mut recs = records.clone();
        recs.push(feajs_io::SnapshotRecord {
            type_name: "ImposedMotionX".to_string(),
            tag: 0,
            state: feajs_core::StateValue::Obj(Vec::new()),
        });
        let e = err_of(Session::from_binary(
            &encode_snapshot(&header, &recs).unwrap(),
        ));
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("ImposedMotionX"), "{e}");
        assert!(e.to_string().contains("ImposedMotion"), "{e}");
    }
    // tag 与序号不符 → badArgs
    {
        let mut recs = records.clone();
        let k = recs
            .iter()
            .position(|r| r.type_name == "ImposedMotion")
            .unwrap();
        recs[k].tag = 7;
        let e = err_of(Session::from_binary(
            &encode_snapshot(&header, &recs).unwrap(),
        ));
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("imposedMotion record tag"), "{e}");
        assert!(e.to_string().contains("must equal its index"), "{e}");
    }
    // payload 非法（未知 series type）→ badArgs
    {
        let mut recs = records.clone();
        let k = recs
            .iter()
            .position(|r| r.type_name == "ImposedMotion")
            .unwrap();
        recs[k].state = feajs_core::StateValue::obj(vec![
            ("node", feajs_core::StateValue::int(1)),
            ("dof", feajs_core::StateValue::uint(0)),
            (
                "series",
                feajs_core::StateValue::obj(vec![("type", feajs_core::StateValue::str("Nope"))]),
            ),
        ]);
        let e = err_of(Session::from_binary(
            &encode_snapshot(&header, &recs).unwrap(),
        ));
        assert_eq!(e.code(), "badArgs", "{e}");
        assert!(e.to_string().contains("imposedMotions[0]"), "{e}");
        assert!(e.to_string().contains("Nope"), "{e}");
    }
}

#[test]
fn custom_series_snapshot_and_nonfinite_step_value_errors() {
    // 自定义 TimeSeries（默认 snapshot → unimplemented）
    let mut m = chain(3);
    m.fix_node(1, &[0]).unwrap();
    m.fix_node(3, &[0]).unwrap();
    m.imposed_motion(1, 0, Box::new(CustomSeries)).unwrap();
    let e = m.to_json_string().unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert!(e.to_string().contains("CustomSeries"), "{e}");
    let e = m.to_binary().unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");

    // 步内 series 返回非有限 → nonFinite；失败步回滚（time/disp/toJSON 不变）
    struct ExplodeAt2;
    impl TimeSeries for ExplodeAt2 {
        fn type_name(&self) -> &'static str {
            "ExplodeAt2"
        }
        fn factor_at(&self, t: f64) -> f64 {
            if t >= 1.5 {
                f64::INFINITY
            } else {
                0.01 * t
            }
        }
        fn clone_box(&self) -> Box<dyn TimeSeries> {
            Box::new(ExplodeAt2)
        }
    }
    let mut s = chain(3);
    s.fix_node(1, &[0]).unwrap();
    s.fix_node(3, &[0]).unwrap();
    s.imposed_motion(1, 0, Box::new(ExplodeAt2)).unwrap();
    s.run_static(BG, 1, 1.0).unwrap();
    let before_u1 = s.node_disp(1).unwrap();
    let before_u2 = s.node_disp(2).unwrap();
    let before_r = s.reactions();
    let e = s.run_static(BG, 1, 1.0).unwrap_err();
    assert_eq!(e.code(), "nonFinite", "{e}");
    assert!(e.to_string().contains("imposedMotion"), "{e}");
    assert_eq!(s.time, 1.0, "failed step does not advance time");
    assert_eq!(
        s.node_disp(1).unwrap(),
        before_u1,
        "failed step rolls back u1"
    );
    assert_eq!(
        s.node_disp(2).unwrap(),
        before_u2,
        "failed step rolls back u2"
    );
    assert_eq!(s.reactions(), before_r, "failed step rolls back reactions");
    // 之后续跑一步（仍非有限）同样失败；node 位移/时间不变
    assert_eq!(s.imposed_motion_count(), 1);
}

// M7-10 审查修订（Major）：公开 `Session.imposed_motions` 直接注入（node 不存在 / dof 越界 / 重复）→
// 求解前重新校验，`badArgs` 而非 panic 或静默覆盖；状态不推进。
#[test]
fn direct_session_imposed_motions_injection_is_rejected_without_panic() {
    // node 不存在
    let mut s = chain(2);
    s.fix_node(1, &[0]).unwrap();
    s.imposed_motions.push(ImposedMotion {
        node: 999,
        dof: 0,
        series: Box::new(Linear::new(0.01)),
    });
    let e = err_of(s.run_static_with(BG, 1, 1.0, newton()));
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("does not exist"), "{e}");
    assert_eq!(s.time, 0.0);

    // dof 越界（ndf = 1，dof = 7）
    let mut s = chain(2);
    s.fix_node(1, &[0]).unwrap();
    s.imposed_motions.push(ImposedMotion {
        node: 1,
        dof: 7,
        series: Box::new(Linear::new(0.01)),
    });
    let e = err_of(s.run_static_with(BG, 1, 1.0, newton()));
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("out of range"), "{e}");
    assert_eq!(s.time, 0.0);

    // 重复 (node, dof) → badArgs（不再静默以后者覆盖前者）
    let mut s = chain(2);
    s.fix_node(1, &[0]).unwrap();
    s.imposed_motions.push(ImposedMotion {
        node: 1,
        dof: 0,
        series: Box::new(Linear::new(0.01)),
    });
    s.imposed_motions.push(ImposedMotion {
        node: 1,
        dof: 0,
        series: Box::new(Linear::new(0.05)),
    });
    let e = err_of(s.run_static_with(BG, 1, 1.0, newton()));
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("duplicate"), "{e}");
    assert_eq!(s.time, 0.0, "rejected run must not advance time");
    assert_eq!(s.node_disp(1).unwrap()[0], 0.0);
    assert_eq!(s.node_disp(2).unwrap()[0], 0.0);
}
