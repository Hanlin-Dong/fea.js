// SPDX-License-Identifier: MIT OR Apache-2.0
//! L1 · multi-step LoadControl 语义 — `Linear` vs `Constant` 时间序列（对拍 OpenSeesPy）。
//!
//! OpenSees 实测（`tests/golden/L1_multistep.json`）：`LoadControl 1.0` 每步伪时间 `t += 1`，
//! 荷载 = `pattern_factor · series.factor_at(t) · p`（没有额外的 λ 乘子）：
//! - `Linear`（默认，factor=1）→ factor(t)=t → 位移 [1, 2, 3]（线性静力）
//! - `Constant` → factor(t)=1 → 位移 [1, 1, 1]

use feajs_api::{Constant, Linear, Session, TimeSeries};
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L1_multistep.json"
    ))
    .expect("tests/golden/L1_multistep.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn step_list(g: &serde_json::Value, key: &str) -> Vec<f64> {
    g["values"][key]["dispByStep"]
        .as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect()
}

/// 单杆：1(0,0) 固定；2(2,0) uy 固定；E=100, A=1；节点 2 受 Fx=50。
/// 单步解：u = P·L/(EA) = 50·2/(100·1) = 1.0。
fn build(series: Option<Box<dyn TimeSeries>>) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[2.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    let steel = Elastic::new(100.0).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(steel)).unwrap();
    let pat = match series {
        Some(s) => m.plain_pattern_with(s),
        None => m.plain_pattern(),
    };
    m.nodal_load(pat, 2, vec![50.0, 0.0]).unwrap();
    m
}

fn run_three(mut m: Session) -> Vec<f64> {
    let mut out = Vec::new();
    for _ in 0..3 {
        let stats = m.run_static_step(SolverKind::BandGeneral, 1.0).unwrap();
        assert_eq!(stats.iterations, vec![1]);
        out.push(m.node_disp(2).unwrap()[0]);
        // 每步位移 = 该步荷载下的平衡解（不累积）
    }
    out
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-12 + 1e-10 * b.abs().max(a.abs())
}

#[test]
fn linear_default_and_constant_series_match_golden() {
    let g = golden();

    // 默认（Linear, factor=1）
    let got = run_three(build(None));
    let want = step_list(&g, "linear");
    assert_eq!(want, vec![1.0, 2.0, 3.0], "golden sanity");
    for k in 0..3 {
        assert!(
            close(got[k], want[k]),
            "default linear step {k}: {} vs {}",
            got[k],
            want[k]
        );
    }

    // Constant
    let got = run_three(build(Some(Box::new(Constant::new(1.0)))));
    let want = step_list(&g, "constant");
    assert_eq!(want, vec![1.0, 1.0, 1.0], "golden sanity");
    for k in 0..3 {
        assert!(
            close(got[k], want[k]),
            "constant step {k}: {} vs {}",
            got[k],
            want[k]
        );
    }

    // Linear 带 factor：factor(t) = factor·t ⇒ 位移 = factor·t·u1
    let got = run_three(build(Some(Box::new(Linear::new(2.0)))));
    for (k, &u) in got.iter().enumerate() {
        let want = 2.0 * (k as f64 + 1.0);
        assert!(close(u, want), "Linear{{factor:2}} step {k}: {u} vs {want}");
    }
}

#[test]
fn analysis_run_counts_steps_and_time() {
    // a.run(2) = 连续两步（t 从 0 到 1 再到 2）
    let mut m = build(None);
    let stats = m.run_static(SolverKind::BandGeneral, 2, 1.0).unwrap();
    assert_eq!(stats.steps, 2);
    assert_eq!(stats.iterations, vec![1, 1]);
    assert_eq!(m.time, 2.0);
    assert!(close(m.node_disp(2).unwrap()[0], 2.0));
}

#[test]
fn loadcontrol_step_size_scales_time() {
    // LoadControl stepSize 0.5 + Linear series：t = 0.5, 1.0, 1.5 → u = 0.5, 1.0, 1.5
    // （与 OpenSees 实测一致；见 oracle 探针 LoadControl 0.5）
    let mut m = build(None);
    let stats = m.run_static(SolverKind::BandGeneral, 3, 0.5).unwrap();
    assert_eq!(stats.steps, 3);
    assert_eq!(stats.iterations, vec![1, 1, 1]);
    assert!((stats.time - 1.5).abs() < 1e-15);
    assert!((m.time - 1.5).abs() < 1e-15);
    assert!(close(m.node_disp(2).unwrap()[0], 1.5));

    // stepSize 0 / NaN 校验
    let mut m = build(None);
    assert_eq!(
        m.run_static(SolverKind::BandGeneral, 1, 0.0)
            .unwrap_err()
            .code(),
        "badArgs"
    );
    assert_eq!(
        m.run_static(SolverKind::BandGeneral, 1, f64::NAN)
            .unwrap_err()
            .code(),
        "nonFinite"
    );
    // NaN 失败时不应改变 time / 位移
    assert_eq!(m.time, 0.0);
    assert_eq!(m.node_disp(2).unwrap()[0], 0.0);
}

#[test]
fn failed_step_restores_time() {
    // 正常一步：time = 1，stats.time 与 session.time 同步
    let mut m = build(None);
    let stats = m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    assert!((m.time - 1.0).abs() < 1e-15);
    assert!((stats.time - 1.0).abs() < 1e-15);

    // 奇异模型（node 2 的 uy 无约束 → 零刚度 dof）：求解失败，time 不得前进
    let mut s = Session::new(2, 2).unwrap();
    s.add_node(1, &[0.0, 0.0]).unwrap();
    s.add_node(2, &[2.0, 0.0]).unwrap();
    s.fix_node(1, &[0, 1]).unwrap();
    s.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let pat = s.plain_pattern();
    s.nodal_load(pat, 2, vec![50.0, 0.0]).unwrap();
    let err = s.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap_err();
    assert_eq!(err.code(), "singular");
    assert_eq!(s.time, 0.0);
    assert_eq!(s.node_disp(2).unwrap(), vec![0.0, 0.0]);

    // 负步长合法（t 减小）
    let mut m = build(None);
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    m.run_static(SolverKind::BandGeneral, 1, -1.0).unwrap();
    assert!(m.time.abs() < 1e-15);
}
