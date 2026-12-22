// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-13 · 多节点/多自由度向量 recorder（`nodes × dofs`，单条 recorder 多通道）。
//!
//! 覆盖：
//! - 通道宽度 `width = nodes.len() * dofs.len()`、扁平 `values[s*width + c]`、节点外层/dof 内层
//!   顺序（非排序）、重复节点/dof、标量宽度=1 逐位不变；
//! - 四响应（disp/vel/accel/reaction）向量通道与对应标量 recorder 同一次运行逐位一致；
//! - `every` 组合（静力/时程、过滤逐位、相位）、`run(1)×N == run(n)`、`run(0)`、失败步不推进；
//! - `equalDOF` 约束模型与 `imposedMotion` 模型上的向量 recorder；
//! - 校验（空 nodes/dofs、缺失节点 notFound、dof 越界、envelope 不支持 NodeSet → badArgs）；
//! - 快照 JSON/二进制：`kind:"nodeSet"` 规格、扁平 values、往返逐字节、奇偶步中断续算
//!   （静力 + transient `every=2`）与连续运行逐字节一致；旧快照兼容；畸形 JSON/二进制 → badArgs。

use feajs_api::{Algorithm, Newmark, NodeResponse, RecorderSpec, Session, StateValue};
use feajs_core::Linear;
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;
use serde_json::{json, Value};

/// 记录器 `spec` 对象的有序字段表（二进制快照变异辅助）。
type SpecPairs = Vec<(String, StateValue)>;

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 30,
    }
}

fn run_linear(m: &mut Session, steps: usize) {
    m.run_static_with(SolverKind::BandGeneral, steps, 1.0, Algorithm::Linear)
        .unwrap();
}

fn run_newton(m: &mut Session, steps: usize) {
    m.run_with(
        SolverKind::BandGeneral,
        steps,
        feajs_api::Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
}

/// 2D 弹性悬臂梁（单单元，3 dof/节点；端部斜荷载 → 弯曲/轴向/转动响应）。
fn build_beam2d() -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 3.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 1.0, 1000.0, 0.01).unwrap();
    let p = m.plain_pattern_with(Box::new(Linear::default()));
    m.nodal_load(p, 2, vec![0.2, -0.1, 0.05]).unwrap();
    m
}

/// 3 节点 2D 悬臂梁 + 节点质量（时程多节点/多 dof 响应）。
fn build_dynamic_beam() -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 3.0]).unwrap();
    m.add_node(3, &[0.0, 6.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 1.0, 1000.0, 0.01).unwrap();
    m.add_beam2d(2, 3, 1.0, 1000.0, 0.01).unwrap();
    m.set_node_mass(2, &[1.0, 1.0, 0.1]).unwrap();
    m.set_node_mass(3, &[1.0, 1.0, 0.1]).unwrap();
    let p = m.plain_pattern_with(Box::new(Linear::default()));
    m.nodal_load(p, 3, vec![0.2, -0.1, 0.05]).unwrap();
    m
}

/// 1-DOF 弹性静态（用于 imposedMotion / 约束小模型）。
fn build_sdof_static() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern_with(Box::new(Linear::default()));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m
}

fn node_spec(node: i32, dof: usize, response: NodeResponse) -> RecorderSpec {
    RecorderSpec::Node {
        node,
        dof,
        response,
    }
}

fn nodeset_spec(nodes: &[i32], dofs: &[usize], response: NodeResponse) -> RecorderSpec {
    RecorderSpec::NodeSet {
        nodes: nodes.to_vec(),
        dofs: dofs.to_vec(),
        response,
    }
}

fn assert_bits_eq(got: &[f64], want: &[f64], what: &str) {
    assert_eq!(got.len(), want.len(), "{what}: length {got:?} vs {want:?}");
    for (i, (g, w)) in got.iter().zip(want.iter()).enumerate() {
        assert_eq!(g.to_bits(), w.to_bits(), "{what}[{i}]: {g} vs {w}");
    }
}

/// 向量 recorder 的每通道 == 对应标量 recorder 同一样本（逐位），并校验宽度/扁平长度。
fn assert_vector_matches_scalars(m: &Session, v: usize, scalars: &[usize], label: &str) {
    let r = &m.recorders[v];
    let w = r.width();
    assert_eq!(w, scalars.len(), "{label}: width");
    assert_eq!(
        r.values.len(),
        r.times.len() * w,
        "{label}: values.len() == times.len() * width"
    );
    for (ci, &si) in scalars.iter().enumerate() {
        let s = &m.recorders[si];
        assert_eq!(s.width(), 1, "{label}: scalar width");
        assert_eq!(
            s.values.len(),
            s.times.len(),
            "{label}: scalar sample count"
        );
        assert_bits_eq(&r.times, &s.times, &format!("{label}: times ch{ci}"));
        for k in 0..s.times.len() {
            let got = r.values[k * w + ci];
            let want = s.values[k];
            assert_eq!(
                got.to_bits(),
                want.to_bits(),
                "{label}: ch{ci} sample {k}: {got} vs {want}"
            );
        }
    }
}

/// 多通道序列按 `every` 过滤样本（每个样本 width 个连续值）。
fn filter_vector(vals: &[f64], width: usize, every: usize) -> Vec<f64> {
    vals.chunks(width)
        .enumerate()
        .filter(|(s, _)| (s + 1) % every == 0)
        .flat_map(|(_, c)| c.iter().copied())
        .collect()
}

fn filter_times(times: &[f64], every: usize) -> Vec<f64> {
    times
        .iter()
        .enumerate()
        .filter(|(s, _)| (s + 1) % every == 0)
        .map(|(_, t)| *t)
        .collect()
}

// ---------------------------------------------------------------------------
// 1. 宽度 / 通道布局 / 重复 / 标量不变
// ---------------------------------------------------------------------------

#[test]
fn width_and_channel_layout_non_sorted_match_scalars() {
    let mut m = build_beam2d();
    let nodes = [2i32, 1i32];
    let dofs = [1usize, 0usize];
    let mut scalars = Vec::new();
    for &n in &nodes {
        for &d in &dofs {
            scalars.push(m.add_recorder(node_spec(n, d, NodeResponse::Disp)).unwrap());
        }
    }
    let v = m
        .add_recorder(nodeset_spec(&nodes, &dofs, NodeResponse::Disp))
        .unwrap();
    assert_eq!(m.recorders[v].width(), 4);
    assert_eq!(m.recorders[v].spec.width(), 4);
    for &si in &scalars {
        assert_eq!(m.recorders[si].width(), 1);
        assert_eq!(m.recorders[si].spec.width(), 1);
    }
    run_newton(&mut m, 5);
    assert_eq!(m.recorders[v].times.len(), 5);
    assert_eq!(m.recorders[v].values.len(), 20);
    assert_vector_matches_scalars(&m, v, &scalars, "disp nodes=[2,1] dofs=[1,0]");
    // 非排序：通道 0 = 节点 2 dof 1；通道 1 = 节点 2 dof 0；通道 2/3 = 节点 1（固定 → 0）
    let w = 4;
    for s in 0..5 {
        assert_eq!(
            m.recorders[v].values[s * w].to_bits(),
            m.recorders[scalars[0]].values[s].to_bits()
        );
        assert_eq!(m.recorders[v].values[s * w + 2].to_bits(), 0f64.to_bits());
        assert_eq!(m.recorders[v].values[s * w + 3].to_bits(), 0f64.to_bits());
    }
    assert_ne!(
        m.recorders[v].values[0].to_bits(),
        m.recorders[v].values[1].to_bits(),
        "node2 uy (dof 1) and ux (dof 0) should differ"
    );
    // 快照规格形态：kind nodeSet / 0-based dofs / 原始顺序 / 扁平 values
    let parsed: Value = serde_json::from_str(&m.to_json_string().unwrap()).unwrap();
    assert_eq!(
        parsed["recorders"][4]["spec"],
        json!({"kind": "nodeSet", "nodes": [2, 1], "dofs": [1, 0], "response": "disp"})
    );
    assert_eq!(
        parsed["recorders"][4]["values"].as_array().unwrap().len(),
        20
    );
    assert_eq!(parsed["recorders"][4]["times"].as_array().unwrap().len(), 5);
}

#[test]
fn duplicate_nodes_and_dofs_repeat_channels() {
    let mut m = build_beam2d();
    let v = m
        .add_recorder(nodeset_spec(&[2, 2], &[1, 1], NodeResponse::Disp))
        .unwrap();
    let s = m.add_recorder(node_spec(2, 1, NodeResponse::Disp)).unwrap();
    run_newton(&mut m, 4);
    let r = &m.recorders[v];
    assert_eq!(r.width(), 4);
    for k in 0..3 {
        for c in 0..4 {
            assert_eq!(
                r.values[k * 4 + c].to_bits(),
                m.recorders[s].values[k].to_bits(),
                "sample {k} channel {c}"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// 2. 四响应 / 时程 / 约束与 imposedMotion 模型
// ---------------------------------------------------------------------------

#[test]
fn four_responses_transient_match_scalar_per_channel() {
    let responses = [
        NodeResponse::Disp,
        NodeResponse::Vel,
        NodeResponse::Accel,
        NodeResponse::Reaction,
    ];
    let mut m = build_dynamic_beam();
    let nodes = [3i32, 2i32];
    let dofs = [1usize, 0usize];
    let mut refs = Vec::new();
    for &resp in &responses {
        let mut scalars = Vec::new();
        for &n in &nodes {
            for &d in &dofs {
                scalars.push(m.add_recorder(node_spec(n, d, resp)).unwrap());
            }
        }
        let v = m.add_recorder(nodeset_spec(&nodes, &dofs, resp)).unwrap();
        refs.push((v, scalars));
    }
    let steps = 8usize;
    m.run_transient(
        SolverKind::BandGeneral,
        steps,
        0.02,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    for (i, (v, scalars)) in refs.iter().enumerate() {
        assert_eq!(m.recorders[*v].width(), 4);
        assert_eq!(m.recorders[*v].times.len(), steps);
        assert_eq!(m.recorders[*v].values.len(), steps * 4);
        assert_vector_matches_scalars(&m, *v, scalars, &format!("response {i}"));
    }
    // vel / accel 序列非零（避免与 disp 恒等掩盖响应分派错误）
    let nonzero = |idx: usize| m.recorders[idx].values.iter().any(|v| *v != 0.0);
    assert!(nonzero(refs[1].0), "vel response should be non-zero");
    assert!(nonzero(refs[2].0), "accel response should be non-zero");
    assert!(nonzero(refs[3].0), "reaction response should be non-zero");
    // disp 与 vel 的通道 0 样本 0 不同（不同响应）
    assert_ne!(
        m.recorders[refs[0].0].values[0].to_bits(),
        m.recorders[refs[1].0].values[0].to_bits()
    );
}

#[test]
fn vector_recorder_on_imposed_motion_and_equal_dof_models() {
    // imposedMotion：节点 2 ux = 0.01·t（Linear）；向量 [节点 2, 节点 1] × [ux, uy]
    let mut m = build_sdof_static();
    m.imposed_motion(2, 0, Box::new(Linear::new(0.01))).unwrap();
    let mut scalars = Vec::new();
    for &n in &[2i32, 1] {
        for &d in &[0usize, 1] {
            scalars.push(m.add_recorder(node_spec(n, d, NodeResponse::Disp)).unwrap());
        }
    }
    let v = m
        .add_recorder_with_every(nodeset_spec(&[2, 1], &[0, 1], NodeResponse::Disp), 2)
        .unwrap();
    run_linear(&mut m, 4);
    assert_eq!(m.recorders[v].times, vec![2.0, 4.0]);
    // every=2：向量样本 0/1 == 标量 every=1 参考的第 2/4 步（索引 1/3）逐通道逐位一致
    assert_eq!(m.recorders[v].width(), 4);
    for (ci, &si) in scalars.iter().enumerate() {
        for (s, ref_k) in [(0usize, 1usize), (1, 3)] {
            let got = m.recorders[v].values[s * 4 + ci];
            let want = m.recorders[si].values[ref_k];
            assert_eq!(
                got.to_bits(),
                want.to_bits(),
                "imposedMotion ch{ci} sample {s}"
            );
        }
    }
    assert_bits_eq(
        &m.recorders[v].values,
        &[0.02, 0.0, 0.0, 0.0, 0.04, 0.0, 0.0, 0.0],
        "imposedMotion vector values",
    );

    // equalDOF：2D 悬臂梁 ux(2) = ux(1) = 0（主从约束）；向量 [节点 2, 节点 1] × [ux, uy, rz]
    let mut c = build_beam2d();
    c.equal_dof(1, 2, &[0]).unwrap();
    let nodes = [2i32, 1i32];
    let dofs = [0usize, 1usize, 2usize];
    let mut scalars = Vec::new();
    for &n in &nodes {
        for &d in &dofs {
            scalars.push(c.add_recorder(node_spec(n, d, NodeResponse::Disp)).unwrap());
        }
    }
    let cv = c
        .add_recorder(nodeset_spec(&nodes, &dofs, NodeResponse::Disp))
        .unwrap();
    c.run_with(
        SolverKind::BandGeneral,
        4,
        feajs_api::Integrator::LoadControl { step: 1.0 },
        Algorithm::Linear,
    )
    .unwrap();
    assert_eq!(c.recorders[cv].width(), 6);
    assert_vector_matches_scalars(&c, cv, &scalars, "equalDOF");
    // equalDOF 使节点 2 ux 恒 0（通道 0）而 uy 非零（通道 1）
    assert!(c.recorders[cv].values.iter().step_by(6).all(|v| *v == 0.0));
    assert!(c.recorders[cv].values[1] != 0.0);
}

// ---------------------------------------------------------------------------
// 3. every 组合 / run(1) vs run(n) / run(0) / 失败步
// ---------------------------------------------------------------------------

#[test]
fn every_combinations_vector_static_and_transient() {
    let mut m = build_beam2d();
    let nodes = [2i32, 1i32];
    let dofs = [1usize, 0usize];
    let full = m
        .add_recorder(nodeset_spec(&nodes, &dofs, NodeResponse::Disp))
        .unwrap();
    let e2 = m
        .add_recorder_with_every(nodeset_spec(&nodes, &dofs, NodeResponse::Disp), 2)
        .unwrap();
    let e3 = m
        .add_recorder_with_every(nodeset_spec(&nodes, &dofs, NodeResponse::Disp), 3)
        .unwrap();
    let e20 = m
        .add_recorder_with_every(nodeset_spec(&nodes, &dofs, NodeResponse::Disp), 20)
        .unwrap();
    // 同 every 的标量参考（每个通道）
    let mut s_e2 = Vec::new();
    for &n in &nodes {
        for &d in &dofs {
            s_e2.push(
                m.add_recorder_with_every(node_spec(n, d, NodeResponse::Disp), 2)
                    .unwrap(),
            );
        }
    }
    run_newton(&mut m, 10);
    let ft = m.recorders[full].times.clone();
    let fv = m.recorders[full].values.clone();
    assert_eq!(ft.len(), 10);
    assert_eq!(fv.len(), 40);
    for (idx, k) in [(e2, 2usize), (e3, 3), (e20, 20)] {
        let r = &m.recorders[idx];
        assert_eq!(r.width(), 4);
        let want_t = filter_times(&ft, k);
        let want_v = filter_vector(&fv, 4, k);
        assert_bits_eq(&r.times, &want_t, &format!("vector every={k} times"));
        assert_bits_eq(&r.values, &want_v, &format!("vector every={k} values"));
        assert_eq!(r.values.len(), r.times.len() * 4);
        assert_eq!(r.every, k);
        assert_eq!(r.steps_since_record, if k == 20 { 10 } else { 10 % k });
    }
    assert_eq!(m.recorders[e2].times, vec![2.0, 4.0, 6.0, 8.0, 10.0]);
    assert_eq!(m.recorders[e3].times, vec![3.0, 6.0, 9.0]);
    assert!(m.recorders[e20].times.is_empty() && m.recorders[e20].values.is_empty());
    assert_vector_matches_scalars(&m, e2, &s_e2, "vector every=2 vs scalar every=2");

    // 时程 every=2/3（2 节点 × 2 dof，response=disp）
    let mut t = build_dynamic_beam();
    let tf = t
        .add_recorder(nodeset_spec(&[3, 2], &[1, 0], NodeResponse::Disp))
        .unwrap();
    let te2 = t
        .add_recorder_with_every(nodeset_spec(&[3, 2], &[1, 0], NodeResponse::Disp), 2)
        .unwrap();
    let te3 = t
        .add_recorder_with_every(nodeset_spec(&[3, 2], &[1, 0], NodeResponse::Disp), 3)
        .unwrap();
    t.run_transient(
        SolverKind::BandGeneral,
        9,
        0.02,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    let tft = t.recorders[tf].times.clone();
    let tfv = t.recorders[tf].values.clone();
    assert_eq!(tft.len(), 9);
    for (idx, k) in [(te2, 2usize), (te3, 3)] {
        assert_bits_eq(
            &t.recorders[idx].times,
            &filter_times(&tft, k),
            &format!("transient vector every={k} times"),
        );
        assert_bits_eq(
            &t.recorders[idx].values,
            &filter_vector(&tfv, 4, k),
            &format!("transient vector every={k} values"),
        );
    }
}

#[test]
fn run_one_by_one_matches_run_n_and_run_zero_is_noop() {
    let build = || {
        let mut m = build_beam2d();
        let v = m
            .add_recorder_with_every(nodeset_spec(&[2, 1], &[1, 0], NodeResponse::Disp), 2)
            .unwrap();
        (m, v)
    };
    let (mut batch, _) = build();
    run_newton(&mut batch, 7);
    let want = batch.to_json_string().unwrap();
    let want_bin = batch.to_binary().unwrap();
    let (mut stepwise, v) = build();
    for _ in 0..7 {
        run_newton(&mut stepwise, 1);
    }
    assert_eq!(
        stepwise.to_json_string().unwrap(),
        want,
        "run(1)×N == run(N)"
    );
    assert_eq!(stepwise.to_binary().unwrap(), want_bin, "binary bytes");
    assert_eq!(stepwise.recorders[v].times, vec![2.0, 4.0, 6.0]);
    assert_eq!(stepwise.recorders[v].values.len(), 12);
    assert_eq!(stepwise.recorders[v].steps_since_record, 1);

    // run(0)：不采样、不推进相位、JSON 逐字节不变
    let (mut zero, z) = build();
    run_newton(&mut zero, 1);
    let before = zero.to_json_string().unwrap();
    let phase_before = zero.recorders[z].steps_since_record;
    run_linear(&mut zero, 0);
    assert_eq!(zero.to_json_string().unwrap(), before);
    assert_eq!(zero.recorders[z].steps_since_record, phase_before);
    assert_eq!(phase_before, 1);
    assert!(zero.recorders[z].times.is_empty() && zero.recorders[z].values.is_empty());
}

#[test]
fn failed_step_does_not_record_or_advance_vector_phase() {
    let mut m = build_beam2d();
    let v = m
        .add_recorder_with_every(nodeset_spec(&[2, 1], &[1, 0], NodeResponse::Disp), 2)
        .unwrap();
    let r1 = m
        .add_recorder(nodeset_spec(&[2, 1], &[1, 0], NodeResponse::Disp))
        .unwrap();
    run_linear(&mut m, 1);
    let before = m.to_json_string().unwrap();
    assert_eq!(m.recorders[v].steps_since_record, 1);
    let e = m
        .run_static_with(
            SolverKind::BandGeneral,
            1,
            1.0,
            Algorithm::NewtonRaphson {
                tol: 1e-12,
                max_iter: 1,
            },
        )
        .unwrap_err();
    assert_eq!(e.code(), "convergence");
    assert_eq!(m.to_json_string().unwrap(), before);
    assert_eq!(m.recorders[v].steps_since_record, 1);
    assert!(m.recorders[v].times.is_empty());
    // 之后第 2 个成功步到期，值 == every=1 参考的第 2 个样本
    run_linear(&mut m, 1);
    assert_eq!(m.recorders[v].times, vec![2.0]);
    assert_eq!(m.recorders[v].values.len(), 4);
    for c in 0..4 {
        assert_eq!(
            m.recorders[v].values[c].to_bits(),
            m.recorders[r1].values[4 + c].to_bits(),
            "channel {c}"
        );
    }
}

// ---------------------------------------------------------------------------
// 4. 校验 / Envelope 不支持
// ---------------------------------------------------------------------------

#[test]
fn validation_and_envelope_unsupported() {
    let mut m = build_beam2d();
    let bad = |m: &mut Session, spec, needles: &[&str], label: &str| {
        let before = m.recorders.len();
        let e = m.add_recorder(spec).unwrap_err();
        assert_eq!(e.code(), "badArgs", "{label}: {e}");
        for n in needles {
            assert!(e.to_string().contains(n), "{label}: {e} missing {n:?}");
        }
        assert_eq!(
            m.recorders.len(),
            before,
            "{label}: failed add must not append"
        );
    };
    bad(
        &mut m,
        nodeset_spec(&[], &[0], NodeResponse::Disp),
        &["recorder", "nodes"],
        "empty nodes",
    );
    bad(
        &mut m,
        nodeset_spec(&[2], &[], NodeResponse::Disp),
        &["recorder", "dofs"],
        "empty dofs",
    );
    bad(
        &mut m,
        nodeset_spec(&[2], &[3], NodeResponse::Disp),
        &["node 2", "dof 3", "out of range"],
        "dof out of range",
    );
    // 节点不存在 → notFound（与 Node 标量一致；规格校验先于 every）
    let before = m.recorders.len();
    let e = m
        .add_recorder_with_every(nodeset_spec(&[2, 99], &[0], NodeResponse::Disp), 0)
        .unwrap_err();
    assert_eq!(e.code(), "notFound", "{e}");
    assert_eq!(m.recorders.len(), before);
    let e = m
        .add_recorder(nodeset_spec(&[99], &[0], NodeResponse::Disp))
        .unwrap_err();
    assert_eq!(e.code(), "notFound", "{e}");

    // 包络不支持向量 NodeSet（badArgs，消息含 envelopeRecorder 与 nodeSet；不追加）
    let e = m
        .add_envelope_recorder(nodeset_spec(&[2], &[0], NodeResponse::Disp))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(
        e.to_string().contains("envelopeRecorder") && e.to_string().contains("nodeSet"),
        "{e}"
    );
    let e = m
        .add_envelope_recorder_with_every(nodeset_spec(&[2], &[0], NodeResponse::Disp), 2)
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(
        m.envelopes.is_empty(),
        "failed envelope add must not append"
    );

    // 标量 spec width = 1
    assert_eq!(node_spec(2, 0, NodeResponse::Disp).width(), 1);
    assert_eq!(RecorderSpec::ElementAxial { element: 1 }.width(), 1);
    assert_eq!(
        RecorderSpec::Element {
            element: 1,
            field: feajs_api::ElementField::BasicForce,
            component: 0,
        }
        .width(),
        1
    );
}

// ---------------------------------------------------------------------------
// 5. 快照：往返 / 续算相位 / 旧快照 / 畸形（JSON + 二进制）
// ---------------------------------------------------------------------------

fn build_vector_snapshot_model() -> Session {
    let mut m = build_beam2d();
    m.add_recorder_with_every(nodeset_spec(&[2, 1], &[1, 0], NodeResponse::Disp), 2)
        .unwrap();
    m.add_recorder_with_every(nodeset_spec(&[2, 2], &[1, 0], NodeResponse::Disp), 1)
        .unwrap();
    m.add_recorder_with_every(nodeset_spec(&[2, 1], &[0, 1, 2], NodeResponse::Disp), 3)
        .unwrap();
    m.add_recorder_with_every(node_spec(2, 0, NodeResponse::Disp), 2)
        .unwrap();
    m.add_envelope_recorder_with_every(node_spec(2, 0, NodeResponse::Disp), 3)
        .unwrap();
    m
}

#[test]
fn snapshot_roundtrip_and_resume_static_every_two_bitwise() {
    let total = 6usize;
    let mut cont = build_vector_snapshot_model();
    run_newton(&mut cont, total);
    let cont_json = cont.to_json_string().unwrap();
    let cont_bin = cont.to_binary().unwrap();
    let parsed: Value = serde_json::from_str(&cont_json).unwrap();
    assert_eq!(
        parsed["recorders"][0]["spec"],
        json!({"kind": "nodeSet", "nodes": [2, 1], "dofs": [1, 0], "response": "disp"})
    );
    assert_eq!(parsed["recorders"][0]["every"], 2);
    assert_eq!(parsed["recorders"][0]["stepsSinceRecord"], 0);
    assert_eq!(parsed["recorders"][0]["times"], json!([2.0, 4.0, 6.0]));
    assert_eq!(
        parsed["recorders"][0]["values"].as_array().unwrap().len(),
        12,
        "3 samples × width 4"
    );
    // 重复节点允许：values 长度 = 3 × 4
    assert_eq!(
        parsed["recorders"][1]["spec"],
        json!({"kind": "nodeSet", "nodes": [2, 2], "dofs": [1, 0], "response": "disp"})
    );
    assert_eq!(
        parsed["recorders"][1]["values"].as_array().unwrap().len(),
        24
    );
    // 3 通道组合 × 2 样本 = 12
    assert_eq!(
        parsed["recorders"][2]["values"].as_array().unwrap().len(),
        12
    );
    assert_eq!(parsed["recorders"][3]["spec"]["kind"], "node");
    assert_eq!(
        parsed["recorders"][3]["values"].as_array().unwrap().len(),
        3
    );

    for cut in 1..total {
        let mut mid = build_vector_snapshot_model();
        run_newton(&mut mid, cut);
        let json = mid.to_json_string().unwrap();
        let bin = mid.to_binary().unwrap();
        let p: Value = serde_json::from_str(&json).unwrap();
        for (i, every) in [2usize, 1, 3, 2].iter().enumerate() {
            assert_eq!(p["recorders"][i]["every"], *every as u64);
            assert_eq!(p["recorders"][i]["stepsSinceRecord"], (cut % every) as u64);
            let width = match i {
                0 => 4,
                1 => 4,
                2 => 6,
                _ => 1,
            };
            let times = p["recorders"][i]["times"].as_array().unwrap().len();
            let values = p["recorders"][i]["values"].as_array().unwrap().len();
            assert_eq!(values, times * width, "cut={cut} recorder[{i}] flat len");
        }
        assert_eq!(p["envelopes"][0]["every"], 3);
        assert_eq!(p["envelopes"][0]["stepsSinceRecord"], (cut % 3) as u64);

        let mut rj = Session::from_json_str(&json).unwrap();
        let mut rb = Session::from_binary(&bin).unwrap();
        assert_eq!(
            rj.to_json_string().unwrap(),
            json,
            "cut={cut} JSON roundtrip"
        );
        assert_eq!(rb.to_json_string().unwrap(), json, "cut={cut} binary→JSON");
        assert_eq!(rb.to_binary().unwrap(), bin, "cut={cut} binary roundtrip");
        assert_eq!(rj.recorders[0].width(), 4);
        assert_eq!(rj.recorders[0].spec, mid.recorders[0].spec);

        run_newton(&mut rj, total - cut);
        run_newton(&mut rb, total - cut);
        assert_eq!(
            rj.to_json_string().unwrap(),
            cont_json,
            "cut={cut} JSON resume == continuous"
        );
        assert_eq!(
            rb.to_json_string().unwrap(),
            cont_json,
            "cut={cut} binary resume == continuous"
        );
        assert_eq!(
            rj.to_binary().unwrap(),
            cont_bin,
            "cut={cut} resumed binary bytes"
        );
        for i in 0..4 {
            assert_bits_eq(
                &rj.recorders[i].values,
                &cont.recorders[i].values,
                &format!("cut={cut} recorder[{i}] values"),
            );
        }
    }
}

#[test]
fn snapshot_roundtrip_and_resume_transient_every_two_bitwise() {
    let total = 8usize;
    let build = || {
        let mut m = build_dynamic_beam();
        m.add_recorder_with_every(nodeset_spec(&[3, 2], &[1, 0], NodeResponse::Disp), 2)
            .unwrap();
        m.add_recorder_with_every(nodeset_spec(&[3, 2], &[1, 0], NodeResponse::Accel), 2)
            .unwrap();
        m
    };
    let run = |m: &mut Session, steps: usize| {
        m.run_transient(
            SolverKind::BandGeneral,
            steps,
            0.02,
            Newmark::default(),
            Algorithm::Linear,
        )
        .unwrap();
    };
    let mut cont = build();
    run(&mut cont, total);
    let cont_json = cont.to_json_string().unwrap();
    let cont_bin = cont.to_binary().unwrap();
    let parsed: Value = serde_json::from_str(&cont_json).unwrap();
    assert_eq!(parsed["recorders"][0]["spec"]["kind"], "nodeSet");
    let ts = parsed["recorders"][0]["times"].as_array().unwrap();
    assert_eq!(ts.len(), 4, "every=2 × 8 steps → 4 samples");
    assert_eq!(ts[0], json!(0.04));
    assert_eq!(ts[3], json!(0.16));
    assert_eq!(
        parsed["recorders"][0]["values"].as_array().unwrap().len(),
        16
    );

    for cut in 1..total {
        let mut mid = build();
        run(&mut mid, cut);
        let json = mid.to_json_string().unwrap();
        let bin = mid.to_binary().unwrap();
        let p: Value = serde_json::from_str(&json).unwrap();
        assert_eq!(p["recorders"][0]["stepsSinceRecord"], (cut % 2) as u64);
        assert_eq!(p["recorders"][1]["stepsSinceRecord"], (cut % 2) as u64);
        let mut rj = Session::from_json_str(&json).unwrap();
        let mut rb = Session::from_binary(&bin).unwrap();
        assert_eq!(
            rj.to_json_string().unwrap(),
            json,
            "cut={cut} JSON roundtrip"
        );
        assert_eq!(rb.to_binary().unwrap(), bin, "cut={cut} binary roundtrip");
        run(&mut rj, total - cut);
        run(&mut rb, total - cut);
        assert_eq!(
            rj.to_json_string().unwrap(),
            cont_json,
            "cut={cut} transient JSON resume == continuous"
        );
        assert_eq!(
            rb.to_json_string().unwrap(),
            cont_json,
            "cut={cut} transient binary resume == continuous"
        );
        assert_eq!(
            rb.to_binary().unwrap(),
            cont_bin,
            "cut={cut} transient resumed binary bytes"
        );
    }
}

#[test]
fn old_snapshot_without_node_set_or_timing_fields_is_compatible() {
    // 仅标量 recorders/envelopes 的旧快照（无 nodeSet、缺 every/stepsSinceRecord）正常加载。
    let mut m = build_beam2d();
    m.add_recorder(node_spec(2, 0, NodeResponse::Disp)).unwrap();
    m.add_recorder(node_spec(2, 1, NodeResponse::Disp)).unwrap();
    m.add_envelope_recorder(node_spec(2, 0, NodeResponse::Disp))
        .unwrap();
    run_linear(&mut m, 2);
    let json = m.to_json_string().unwrap();
    let mut value = m.to_json_value().unwrap();
    let mut stripped = 0;
    if let StateValue::Obj(pairs) = &mut value {
        for key in ["recorders", "envelopes"] {
            if let Some((_, StateValue::Arr(items))) = pairs.iter_mut().find(|(k, _)| k == key) {
                for item in items {
                    if let StateValue::Obj(fields) = item {
                        let before = fields.len();
                        fields.retain(|(k, _)| k != "every" && k != "stepsSinceRecord");
                        stripped += before - fields.len();
                    }
                }
            }
        }
    }
    assert_eq!(stripped, 6);
    let old_json = feajs_io::to_json_pretty(&value).unwrap();
    assert!(!old_json.contains("nodeSet"));
    let r = Session::from_json_str(&old_json).unwrap();
    assert_eq!(
        (r.recorders[0].every, r.recorders[0].steps_since_record),
        (1, 0)
    );
    assert_eq!(
        (r.recorders[1].every, r.recorders[1].steps_since_record),
        (1, 0)
    );
    assert_eq!(
        (r.envelopes[0].every, r.envelopes[0].steps_since_record),
        (1, 0)
    );
    assert_eq!(r.to_json_string().unwrap(), json, "old → canonical re-emit");

    // 旧二进制（剥离定时字段）同样加载。
    let bin = m.to_binary().unwrap();
    let (header, mut records) = feajs_io::decode_snapshot(&bin).unwrap();
    for rec in records.iter_mut() {
        if rec.type_name == "Session" {
            if let StateValue::Obj(pairs) = &mut rec.state {
                for key in ["recorders", "envelopes"] {
                    if let Some((_, StateValue::Arr(items))) =
                        pairs.iter_mut().find(|(k, _)| k == key)
                    {
                        for item in items {
                            if let StateValue::Obj(fields) = item {
                                fields.retain(|(k, _)| k != "every" && k != "stepsSinceRecord");
                            }
                        }
                    }
                }
            }
        }
    }
    let old_bin = feajs_io::encode_snapshot(&header, &records).unwrap();
    let rb = Session::from_binary(&old_bin).unwrap();
    assert_eq!(
        rb.to_json_string().unwrap(),
        json,
        "old binary → canonical JSON"
    );
}

fn mutate_json(m: &Session, f: impl FnOnce(&mut Value)) -> Value {
    let mut v: Value = serde_json::from_str(&m.to_json_string().unwrap()).unwrap();
    f(&mut v);
    v
}

#[test]
fn malformed_node_set_json_rejected() {
    let mut m = build_beam2d();
    // recorder[0]：nodeSet 2×2（width=4，every=2，跑 2 步 → 1 样本 4 值）
    m.add_recorder_with_every(nodeset_spec(&[2, 1], &[1, 0], NodeResponse::Disp), 2)
        .unwrap();
    // recorder[1]：标量（width=1，2 样本 2 值）验证标量等长校验保持
    m.add_recorder(node_spec(2, 0, NodeResponse::Disp)).unwrap();
    m.add_envelope_recorder(node_spec(2, 0, NodeResponse::Disp))
        .unwrap();
    run_newton(&mut m, 2);

    let reject = |f: &dyn Fn(&mut Value), needles: &[&str]| {
        let v = mutate_json(&m, |v| f(v));
        let text = serde_json::to_string(&v).unwrap();
        let e = Session::from_json_str(&text)
            .err()
            .unwrap_or_else(|| panic!("malformed nodeSet accepted ({needles:?})"));
        assert_eq!(
            e.code(),
            "badArgs",
            "unexpected error: {e} (needles {needles:?})"
        );
        for n in needles {
            assert!(
                e.to_string().contains(n),
                "error {e:?} should contain {n:?} (needles {needles:?})"
            );
        }
    };

    // 缺字段 / 空数组
    reject(
        &|v| {
            v["recorders"][0]["spec"]
                .as_object_mut()
                .unwrap()
                .remove("nodes");
        },
        &["recorders[0].spec", "nodes"],
    );
    reject(
        &|v| {
            v["recorders"][0]["spec"]["nodes"] = json!([]);
        },
        &["recorders[0].spec", "nodes", "empty"],
    );
    reject(
        &|v| {
            v["recorders"][0]["spec"]
                .as_object_mut()
                .unwrap()
                .remove("dofs");
        },
        &["recorders[0].spec", "dofs"],
    );
    reject(
        &|v| {
            v["recorders"][0]["spec"]["dofs"] = json!([]);
        },
        &["recorders[0].spec", "dofs", "empty"],
    );
    reject(
        &|v| {
            v["recorders"][0]["spec"]
                .as_object_mut()
                .unwrap()
                .remove("response");
        },
        &["recorders[0].spec", "response"],
    );
    // 非整数 / 类型错 nodes
    for bad in [json!(1.5), json!("2"), json!(null), json!(true)] {
        let bad2 = bad.clone();
        reject(
            &move |v| {
                v["recorders"][0]["spec"]["nodes"] = json!([2, bad2.clone()]);
            },
            &["recorders[0].spec", "nodes"],
        );
    }
    // 节点不存在 → badArgs 包装（消息含路径与 not found）
    reject(
        &|v| {
            v["recorders"][0]["spec"]["nodes"] = json!([2, 99]);
        },
        &["recorders[0].spec", "node 99 not found"],
    );
    // dof 越界（合法整数但 >= ndf）→ 校验错误
    reject(
        &|v| {
            v["recorders"][0]["spec"]["dofs"] = json!([1, 3]);
        },
        &["recorders[0].spec", "dof 3", "out of range"],
    );
    // 非整数/负/串/超范围 dofs
    for bad in [
        json!([1, -1]),
        json!([1, 0.5]),
        json!([1, "0"]),
        json!([1, null]),
        json!([1, true]),
    ] {
        let bad2 = bad.clone();
        reject(
            &move |v| {
                v["recorders"][0]["spec"]["dofs"] = bad2.clone();
            },
            &["recorders[0].spec", "dofs"],
        );
    }
    // 超出 usize 的巨大索引（原生按越界拒绝；wasm32 按 usize 溢出拒绝）→ badArgs
    reject(
        &|v| {
            v["recorders"][0]["spec"]["dofs"] = json!([1, 4294967296i64]);
        },
        &["recorders[0].spec", "4294967296"],
    );
    // response 未知
    reject(
        &|v| {
            v["recorders"][0]["spec"]["response"] = json!("bogus");
        },
        &["recorders[0].spec", "unknown response"],
    );
    // 未知键（spec / recorder 级）
    reject(
        &|v| {
            v["recorders"][0]["spec"]["extraSpec"] = json!(1);
        },
        &["recorders[0].spec", "extraSpec"],
    );
    reject(
        &|v| {
            v["recorders"][0]["extraRec"] = json!(1);
        },
        &["recorders[0]", "extraRec"],
    );
    // 旧 kind 混入新字段 → badArgs
    reject(
        &|v| {
            v["recorders"][0]["spec"]["kind"] = json!("node");
        },
        &["recorders[0].spec", "unknown field"],
    );
    // values 长度 ≠ times.len()*width（width=4）：少/多
    reject(
        &|v| {
            v["recorders"][0]["values"].as_array_mut().unwrap().pop();
        },
        &["recorders[0]", "width 4", "expected 4"],
    );
    reject(
        &|v| {
            v["recorders"][0]["values"]
                .as_array_mut()
                .unwrap()
                .push(json!(1.0));
        },
        &["recorders[0]", "width 4", "expected 4"],
    );
    reject(
        &|v| {
            v["recorders"][0]["times"]
                .as_array_mut()
                .unwrap()
                .push(json!(3.0));
        },
        &["recorders[0]", "expected 8"],
    );
    // 标量宽度校验保持旧消息（等长）
    reject(
        &|v| {
            v["recorders"][1]["values"].as_array_mut().unwrap().pop();
        },
        &["recorders[1]", "times", "values", "must be equal"],
    );
    // envelope 的 spec 不得为 nodeSet
    reject(
        &|v| {
            let spec = v["recorders"][0]["spec"].clone();
            v["envelopes"][0]["spec"] = spec;
        },
        &["envelopes[0]", "envelopeRecorder", "nodeSet"],
    );
    // 合法边界：重复节点/dof 恢复成功；缺省 every/stepsSinceRecord 兼容
    let dup = mutate_json(&m, |v| {
        v["recorders"][0]["spec"]["nodes"] = json!([2, 2]);
        v["recorders"][0]["spec"]["dofs"] = json!([1, 1]);
    });
    let text = serde_json::to_string(&dup).unwrap();
    let r = Session::from_json_str(&text).unwrap();
    assert_eq!(r.recorders[0].width(), 4);
    assert_eq!(r.recorders[0].values.len(), 4);
    assert_eq!(
        Session::from_json_str(&r.to_json_string().unwrap())
            .unwrap()
            .to_json_string()
            .unwrap(),
        r.to_json_string().unwrap()
    );
}

#[test]
fn malformed_node_set_binary_rejected() {
    let mut m = build_beam2d();
    m.add_recorder_with_every(nodeset_spec(&[2, 1], &[1, 0], NodeResponse::Disp), 2)
        .unwrap();
    run_newton(&mut m, 2);
    let bin = m.to_binary().unwrap();
    let (header, records) = feajs_io::decode_snapshot(&bin).unwrap();

    let make_bad = |f: &dyn Fn(&mut SpecPairs)| {
        let mut recs = records.clone();
        for rec in recs.iter_mut() {
            if rec.type_name == "Session" {
                if let StateValue::Obj(pairs) = &mut rec.state {
                    if let Some((_, StateValue::Arr(items))) =
                        pairs.iter_mut().find(|(k, _)| k == "recorders")
                    {
                        if let Some(StateValue::Obj(entry)) = items.get_mut(0) {
                            if let Some((_, StateValue::Obj(spec_pairs))) =
                                entry.iter_mut().find(|(k, _)| k == "spec")
                            {
                                f(spec_pairs);
                            }
                        }
                    }
                }
            }
        }
        feajs_io::encode_snapshot(&header, &recs).unwrap()
    };

    // 变异 1：nodes = [] → badArgs
    let bad = make_bad(&|spec| {
        let (_, v) = spec.iter_mut().find(|(k, _)| k == "nodes").unwrap();
        *v = StateValue::Arr(Vec::new());
    });
    let e = Session::from_binary(&bad)
        .err()
        .expect("empty nodes must reject");
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(
        e.to_string().contains("recorders[0]") && e.to_string().contains("nodes"),
        "{e}"
    );

    // 变异 2：dofs = [9]（越界）→ badArgs
    let bad = make_bad(&|spec| {
        let (_, v) = spec.iter_mut().find(|(k, _)| k == "dofs").unwrap();
        *v = StateValue::Arr(vec![StateValue::uint(9)]);
    });
    let e = Session::from_binary(&bad)
        .err()
        .expect("dof out of range must reject");
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(
        e.to_string().contains("recorders[0].spec") && e.to_string().contains("out of range"),
        "{e}"
    );

    // 变异 3：nodes 里放非整数标签 → badArgs
    let bad = make_bad(&|spec| {
        let (_, v) = spec.iter_mut().find(|(k, _)| k == "nodes").unwrap();
        *v = StateValue::Arr(vec![StateValue::num(2.5)]);
    });
    let e = Session::from_binary(&bad)
        .err()
        .expect("non-int node tag must reject");
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("recorders[0].spec"), "{e}");

    // 变异 4：values 删一个（长度 ≠ times*width=4）→ badArgs
    let bad = {
        let mut recs = records.clone();
        for rec in recs.iter_mut() {
            if rec.type_name == "Session" {
                if let StateValue::Obj(pairs) = &mut rec.state {
                    if let Some((_, StateValue::Arr(items))) =
                        pairs.iter_mut().find(|(k, _)| k == "recorders")
                    {
                        if let Some(StateValue::Obj(entry)) = items.get_mut(0) {
                            if let Some((_, StateValue::Arr(vals))) =
                                entry.iter_mut().find(|(k, _)| k == "values")
                            {
                                vals.pop();
                            }
                        }
                    }
                }
            }
        }
        feajs_io::encode_snapshot(&header, &recs).unwrap()
    };
    let e = Session::from_binary(&bad)
        .err()
        .expect("values length mismatch must reject");
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(
        e.to_string().contains("recorders[0]") && e.to_string().contains("width 4"),
        "{e}"
    );
}
