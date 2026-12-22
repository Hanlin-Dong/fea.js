// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-12 · recorder 采样定时器 `every`（每 k 个成功步采样）。
//!
//! 覆盖：
//! - 默认 `every = 1` 语义与既有行为一致（recorder / envelope / 相位保持 0）；
//! - 静力 `LoadControl` / `DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` 与瞬态 `Newmark`
//!   下 `every = k` 的采样点 == `every = 1` 完整序列按步索引 `[k-1, 2k-1, …]` 过滤（逐位一致）；
//! - `Envelope` 手算对照（max/min/absMax 与首次时刻只来自采样点）；
//! - 多 recorder / envelope 各自独立计数；`run(0)` 不推进；失败步不推进/不记录；`clear` 重置相位；
//! - 快照：JSON/二进制往返逐字节、奇/偶步中途快照恢复续跑与连续运行逐字节一致（相位连续）、
//!   旧快照缺 `every`/`stepsSinceRecord` 按 1/0 兼容、畸形字段与二进制变异 → `badArgs`；
//! - `every` 创建校验与上限边界；`imposedMotion` 模型上的采样；
//! - `toCSV` 之类文本导出不在本文件（wasm 侧 JS 测试覆盖）。

use feajs_api::{
    Algorithm, Envelope, Integrator, Newmark, NodeResponse, RecorderSpec, Session, StateValue,
    MAX_RECORDER_EVERY,
};
use feajs_core::{Constant, Linear};
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;
use serde_json::{json, Value};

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
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
}

/// 1-DOF 弹性静态桁架（L=1, A=1, E=100；节点 2 仅 ux 自由；参考荷载 fx=1，Linear 序列）。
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

/// 1-DOF 弹性动态（m=1, k=100；阶跃荷载 Constant）。
fn build_sdof_dynamic() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m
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

fn node_ux(node: i32) -> RecorderSpec {
    RecorderSpec::Node {
        node,
        dof: 0,
        response: NodeResponse::Disp,
    }
}

fn filtered<T: Copy>(seq: &[T], every: usize) -> Vec<T> {
    seq.iter()
        .enumerate()
        .filter(|(i, _)| (i + 1) % every == 0)
        .map(|(_, v)| *v)
        .collect()
}

fn assert_bits_eq(got: &[f64], want: &[f64], what: &str) {
    assert_eq!(got.len(), want.len(), "{what}: length {got:?} vs {want:?}");
    for (i, (g, w)) in got.iter().zip(want.iter()).enumerate() {
        assert_eq!(g.to_bits(), w.to_bits(), "{what}[{i}]: {g} vs {w}");
    }
}

/// 独立手算包络（并列保留首次；NaN 计 count 不参与极值）。
fn manual_envelope(times: &[f64], values: &[f64]) -> (usize, [f64; 6]) {
    let mut out = [f64::NAN; 6];
    for (&t, &v) in times.iter().zip(values.iter()) {
        if v.is_nan() {
            continue;
        }
        if out[0].is_nan() || v > out[0] {
            out[0] = v;
            out[1] = t;
        }
        if out[2].is_nan() || v < out[2] {
            out[2] = v;
            out[3] = t;
        }
        if out[4].is_nan() || v.abs() > out[4].abs() {
            out[4] = v;
            out[5] = t;
        }
    }
    (values.len(), out)
}

fn env_fields(e: &Envelope) -> [f64; 6] {
    [
        e.max,
        e.max_time,
        e.min,
        e.min_time,
        e.abs_max,
        e.abs_max_time,
    ]
}

// ---------------------------------------------------------------------------
// 1. 默认 every = 1 回归 + 基本采样
// ---------------------------------------------------------------------------

#[test]
fn default_every_is_one_and_unchanged() {
    let mut m = build_beam2d();
    let r = m.add_recorder(node_ux(2)).unwrap();
    let r1 = m.add_recorder_with_every(node_ux(2), 1).unwrap();
    let e = m.add_envelope_recorder(node_ux(2)).unwrap();
    let e1 = m.add_envelope_recorder_with_every(node_ux(2), 1).unwrap();
    assert_eq!(
        (m.recorders[r].every, m.recorders[r].steps_since_record),
        (1, 0)
    );
    assert_eq!(m.envelopes[e].every, 1);
    run_newton(&mut m, 4);
    for i in [r, r1] {
        assert_eq!(m.recorders[i].times, vec![1.0, 2.0, 3.0, 4.0]);
        assert_eq!(m.recorders[i].values.len(), 4);
        assert_eq!(m.recorders[i].steps_since_record, 0);
        assert_eq!(m.recorders[i].every, 1);
    }
    // 默认入口与显式 every=1 逐位一致
    assert_bits_eq(&m.recorders[r].values, &m.recorders[r1].values, "values");
    for i in [e, e1] {
        let env = &m.envelopes[i];
        assert_eq!((env.count, env.every, env.steps_since_record), (4, 1, 0));
        let (cnt, fields) = manual_envelope(&m.recorders[r].times, &m.recorders[r].values);
        assert_eq!(cnt, env.count);
        for (k, (a, b)) in fields.iter().zip(env_fields(env).iter()).enumerate() {
            assert_eq!(a.to_bits(), b.to_bits(), "env field {k}");
        }
    }
}

#[test]
fn static_every_k_matches_filtered_every_one() {
    let mut m = build_beam2d();
    let r1 = m.add_recorder(node_ux(2)).unwrap();
    let r2 = m.add_recorder_with_every(node_ux(2), 2).unwrap();
    let r3 = m.add_recorder_with_every(node_ux(2), 3).unwrap();
    let r5 = m.add_recorder_with_every(node_ux(2), 5).unwrap();
    let r20 = m.add_recorder_with_every(node_ux(2), 20).unwrap();
    let e2 = m.add_envelope_recorder_with_every(node_ux(2), 2).unwrap();
    let e20 = m.add_envelope_recorder_with_every(node_ux(2), 20).unwrap();
    run_newton(&mut m, 10);

    let ref_t = m.recorders[r1].times.clone();
    let ref_v = m.recorders[r1].values.clone();
    assert_eq!(ref_t.len(), 10);
    for (idx, k) in [(r2, 2usize), (r3, 3), (r5, 5), (r20, 20)] {
        let want_t = filtered(&ref_t, k);
        let want_v = filtered(&ref_v, k);
        assert_bits_eq(
            &m.recorders[idx].times,
            &want_t,
            &format!("every={k} times"),
        );
        assert_bits_eq(
            &m.recorders[idx].values,
            &want_v,
            &format!("every={k} values"),
        );
        assert_eq!(m.recorders[idx].every, k);
        assert_eq!(
            m.recorders[idx].steps_since_record,
            if k == 20 { 10 } else { 10 % k }
        );
    }
    // every=20 > 总步数 → 空样本；包络 count=0 / 极值 NaN
    assert!(m.recorders[r20].times.is_empty() && m.recorders[r20].values.is_empty());
    let e = &m.envelopes[e20];
    assert_eq!((e.count, e.every, e.steps_since_record), (0, 20, 10));
    assert!(env_fields(e).iter().all(|v| v.is_nan()));
    // 包络 every=2：样本 = 采样点（第 2,4,6,8,10 步），与手算一致
    let env = &m.envelopes[e2];
    let want_t = filtered(&ref_t, 2);
    let want_v = filtered(&ref_v, 2);
    let (cnt, fields) = manual_envelope(&want_t, &want_v);
    assert_eq!((env.count, env.every, env.steps_since_record), (cnt, 2, 0));
    for (k, (a, b)) in fields.iter().zip(env_fields(env).iter()).enumerate() {
        assert_eq!(a.to_bits(), b.to_bits(), "envelope field {k}");
    }
    // 采样时刻与值确实来自第 k 步
    assert_eq!(m.recorders[r3].times, vec![3.0, 6.0, 9.0]);
    assert_eq!(m.envelopes[e2].max_time, fields[1]);
}

#[test]
fn transient_every_k_matches_filtered_every_one() {
    let mut m = build_sdof_dynamic();
    let r1 = m.add_recorder(node_ux(2)).unwrap();
    let r2 = m.add_recorder_with_every(node_ux(2), 2).unwrap();
    let r3 = m.add_recorder_with_every(node_ux(2), 3).unwrap();
    let r4 = m.add_recorder_with_every(node_ux(2), 4).unwrap();
    let e3 = m.add_envelope_recorder_with_every(node_ux(2), 3).unwrap();
    m.run_transient(
        SolverKind::BandGeneral,
        12,
        0.05,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    let ref_t = m.recorders[r1].times.clone();
    let ref_v = m.recorders[r1].values.clone();
    assert_eq!(ref_t.len(), 12);
    for (idx, k) in [(r2, 2usize), (r3, 3), (r4, 4)] {
        assert_bits_eq(
            &m.recorders[idx].times,
            &filtered(&ref_t, k),
            &format!("transient every={k} times"),
        );
        assert_bits_eq(
            &m.recorders[idx].values,
            &filtered(&ref_v, k),
            &format!("transient every={k} values"),
        );
    }
    assert_eq!(m.recorders[r3].times.len(), 4);
    let env = &m.envelopes[e3];
    let (cnt, fields) = manual_envelope(&filtered(&ref_t, 3), &filtered(&ref_v, 3));
    assert_eq!((env.count, env.every, env.steps_since_record), (cnt, 3, 0));
    for (k, (a, b)) in fields.iter().zip(env_fields(env).iter()).enumerate() {
        assert_eq!(a.to_bits(), b.to_bits(), "transient envelope field {k}");
    }
}

#[test]
fn other_integrators_honor_every() {
    // DisplacementControl：每步受控 ux += 0.01，t 由平衡解出
    let mut dc = build_sdof_static();
    let d1 = dc.add_recorder(node_ux(2)).unwrap();
    let d2 = dc.add_recorder_with_every(node_ux(2), 2).unwrap();
    dc.run_displacement_control(SolverKind::BandGeneral, 6, 2, 0, 0.01, newton())
        .unwrap();
    assert_bits_eq(
        &dc.recorders[d2].times,
        &filtered(&dc.recorders[d1].times, 2),
        "DC times",
    );
    assert_bits_eq(
        &dc.recorders[d2].values,
        &filtered(&dc.recorders[d1].values, 2),
        "DC values",
    );
    assert_eq!(dc.recorders[d2].times.len(), 3);

    // ArcLength：弹性 1-DOF 每步 Δs=0.01（Newton 校正）
    let mut al = build_sdof_static();
    let a1 = al.add_recorder(node_ux(2)).unwrap();
    let a2 = al.add_recorder_with_every(node_ux(2), 2).unwrap();
    al.run_with(
        SolverKind::BandGeneral,
        6,
        Integrator::ArcLength { step: 0.01 },
        newton(),
    )
    .unwrap();
    assert_bits_eq(
        &al.recorders[a2].times,
        &filtered(&al.recorders[a1].times, 2),
        "ArcLength times",
    );
    assert_bits_eq(
        &al.recorders[a2].values,
        &filtered(&al.recorders[a1].values, 2),
        "ArcLength values",
    );
    assert_eq!(al.recorders[a2].times.len(), 3);

    // MinUnbalDispNorm：自适应 Δλ
    let mut mu = build_sdof_static();
    let m1 = mu.add_recorder(node_ux(2)).unwrap();
    let m2 = mu.add_recorder_with_every(node_ux(2), 2).unwrap();
    mu.run_with(
        SolverKind::BandGeneral,
        6,
        Integrator::MinUnbalDispNorm {
            dlambda1: 0.5,
            jd: 2,
            min_lambda: 1e-3,
            max_lambda: 2.0,
        },
        newton(),
    )
    .unwrap();
    assert_bits_eq(
        &mu.recorders[m2].times,
        &filtered(&mu.recorders[m1].times, 2),
        "MinUnbal times",
    );
    assert_bits_eq(
        &mu.recorders[m2].values,
        &filtered(&mu.recorders[m1].values, 2),
        "MinUnbal values",
    );
    assert_eq!(mu.recorders[m2].times.len(), 3);
}

#[test]
fn multiple_recorders_count_independently() {
    let mut m = build_beam2d();
    let r1 = m.add_recorder_with_every(node_ux(2), 1).unwrap();
    let r2 = m.add_recorder_with_every(node_ux(2), 2).unwrap();
    let r3 = m.add_recorder_with_every(node_ux(2), 3).unwrap();
    let e2 = m.add_envelope_recorder_with_every(node_ux(2), 2).unwrap();
    let e3 = m.add_envelope_recorder_with_every(node_ux(2), 3).unwrap();
    // 步 1：every=1 到期；2/3 未到
    run_newton(&mut m, 1);
    assert_eq!(m.recorders[r1].times.len(), 1);
    assert_eq!(m.recorders[r2].steps_since_record, 1);
    assert_eq!(m.recorders[r3].steps_since_record, 1);
    assert_eq!(m.envelopes[e2].count, 0);
    assert_eq!(m.envelopes[e3].steps_since_record, 1);
    // 步 2：every=2 到期
    run_newton(&mut m, 1);
    assert_eq!(m.recorders[r1].times, vec![1.0, 2.0]);
    assert_eq!(m.recorders[r2].times, vec![2.0]);
    assert_eq!(m.recorders[r3].steps_since_record, 2);
    assert_eq!(m.envelopes[e2].count, 1);
    assert_eq!(m.envelopes[e3].steps_since_record, 2);
    // 步 3：every=3 到期；every=2 相位 1
    run_newton(&mut m, 1);
    assert_eq!(m.recorders[r3].times, vec![3.0]);
    assert_eq!(m.recorders[r2].times, vec![2.0]);
    assert_eq!(m.recorders[r2].steps_since_record, 1);
    assert_eq!(m.envelopes[e3].count, 1);
    assert_eq!(m.envelopes[e2].steps_since_record, 1);
    assert_eq!(m.recorders[r1].times, vec![1.0, 2.0, 3.0]);
    assert_eq!(m.envelopes[e2].max_time, 2.0);
    assert_eq!(m.envelopes[e3].max_time, 3.0);
}

#[test]
fn run_zero_does_not_advance_phase() {
    let mut m = build_beam2d();
    let r = m.add_recorder_with_every(node_ux(2), 2).unwrap();
    let e = m.add_envelope_recorder_with_every(node_ux(2), 2).unwrap();
    run_linear(&mut m, 1);
    let json_before = m.to_json_string().unwrap();
    assert_eq!(
        (
            m.recorders[r].steps_since_record,
            m.envelopes[e].steps_since_record
        ),
        (1, 1)
    );
    // run(0)：空操作，不记录、相位/状态逐字节不变
    run_linear(&mut m, 0);
    assert_eq!(m.to_json_string().unwrap(), json_before);
    assert_eq!(
        (
            m.recorders[r].steps_since_record,
            m.envelopes[e].steps_since_record
        ),
        (1, 1)
    );
    assert!(m.recorders[r].times.is_empty());
    // 下一步（第 2 个成功步）到期
    run_linear(&mut m, 1);
    assert_eq!(m.recorders[r].times, vec![2.0]);
    assert_eq!(m.recorders[r].steps_since_record, 0);
    assert_eq!(m.envelopes[e].count, 1);
}

#[test]
fn failed_step_does_not_advance_phase_or_record() {
    let mut m = build_beam2d();
    let r1 = m.add_recorder(node_ux(2)).unwrap();
    let r2 = m.add_recorder_with_every(node_ux(2), 2).unwrap();
    let e2 = m.add_envelope_recorder_with_every(node_ux(2), 2).unwrap();
    run_linear(&mut m, 1);
    let json_before = m.to_json_string().unwrap();
    assert_eq!(m.recorders[r2].steps_since_record, 1);
    // 弹性 Newton 首迭代不满足 tol → max_iter=1 必然 convergence；失败步不记录/不推进
    let err = m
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
    assert_eq!(err.code(), "convergence");
    assert_eq!(m.to_json_string().unwrap(), json_before);
    assert_eq!(m.recorders[r2].steps_since_record, 1);
    assert_eq!(m.envelopes[e2].count, 0);
    assert!(m.recorders[r2].times.is_empty());
    // 之后恢复线性步：第 2 个成功步才采样，值等于 every=1 参考在 t=2 的样本
    run_linear(&mut m, 1);
    assert_eq!(m.recorders[r2].times, vec![2.0]);
    assert_eq!(m.envelopes[e2].count, 1);
    assert_eq!(m.recorders[r1].times, vec![1.0, 2.0]);
    assert_eq!(
        m.recorders[r2].values[0].to_bits(),
        m.recorders[r1].values[1].to_bits()
    );
}

#[test]
fn clear_resets_history_and_phase_keeps_every() {
    let mut m = build_beam2d();
    let r = m.add_recorder_with_every(node_ux(2), 3).unwrap();
    let e = m.add_envelope_recorder_with_every(node_ux(2), 3).unwrap();
    run_newton(&mut m, 4); // 第 3 步记录；第 4 步相位 1
    assert_eq!(m.recorders[r].times, vec![3.0]);
    assert_eq!(m.envelopes[e].count, 1);
    assert_eq!(m.recorders[r].steps_since_record, 1);
    // Rust 面 Envelope::clear：保留 every，重置相位/极值
    m.envelopes[e].clear();
    assert_eq!(m.envelopes[e].every, 3);
    assert_eq!(
        (m.envelopes[e].count, m.envelopes[e].steps_since_record),
        (0, 0)
    );
    assert!(env_fields(&m.envelopes[e]).iter().all(|v| v.is_nan()));
    // 再跑 3 步：第 3 个成功步（t=7）采样
    run_newton(&mut m, 3);
    assert_eq!(m.envelopes[e].count, 1);
    assert_eq!(m.envelopes[e].max_time, 7.0);
    assert_eq!(m.envelopes[e].every, 3);
    assert_eq!(m.envelopes[e].steps_since_record, 0);
}

#[test]
fn envelope_every_k_manual_crosscheck_nonlinear() {
    // 2D 纤维梁（位移法）非线性 Newton：多步不同响应值（便于检验极值来自采样点）
    let sec = feajs_materials::FiberSection2D::new(vec![
        (
            1.0,
            0.0,
            1.0,
            Box::new(feajs_materials::Steel01::new(2.0, 1000.0, 0.05).unwrap()),
        ),
        (
            -1.0,
            0.0,
            1.0,
            Box::new(feajs_materials::Steel01::new(2.0, 1000.0, 0.05).unwrap()),
        ),
    ])
    .unwrap();
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 3.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_disp_beam2d(
        1,
        2,
        Box::new(sec),
        feajs_api::IntegrationRule::Legendre { points: 3 },
    )
    .unwrap();
    let p = m.plain_pattern_with(Box::new(Linear::default()));
    m.nodal_load(p, 2, vec![0.2, -0.1, 0.05]).unwrap();

    let r1 = m.add_recorder(node_ux(2)).unwrap();
    let e3 = m.add_envelope_recorder_with_every(node_ux(2), 3).unwrap();
    let e1 = m.add_envelope_recorder(node_ux(2)).unwrap();
    run_newton(&mut m, 11);
    let times = m.recorders[r1].times.clone();
    let values = m.recorders[r1].values.clone();
    assert_eq!(times.len(), 11);

    let (cnt, fields) = manual_envelope(&filtered(&times, 3), &filtered(&values, 3));
    assert_eq!(
        (
            m.envelopes[e3].count,
            m.envelopes[e3].every,
            m.envelopes[e3].steps_since_record
        ),
        (cnt, 3, 2)
    );
    for (k, (a, b)) in fields
        .iter()
        .zip(env_fields(&m.envelopes[e3]).iter())
        .enumerate()
    {
        assert_eq!(a.to_bits(), b.to_bits(), "nonlinear envelope field {k}");
    }
    // 与 every=1 包络独立手算对照，且采样点包络可不同于 11 步全样本包络
    let (cnt1, fields1) = manual_envelope(&times, &values);
    assert_eq!(m.envelopes[e1].count, cnt1);
    for (k, (a, b)) in fields1
        .iter()
        .zip(env_fields(&m.envelopes[e1]).iter())
        .enumerate()
    {
        assert_eq!(a.to_bits(), b.to_bits(), "every=1 envelope field {k}");
    }
    assert_eq!(
        m.envelopes[e3].max_time % 3.0,
        0.0,
        "maxTime must be a sampled step"
    );
}

#[test]
fn run_one_by_one_matches_run_n() {
    let build = || {
        let mut m = build_beam2d();
        let r = m.add_recorder_with_every(node_ux(2), 2).unwrap();
        let e = m.add_envelope_recorder_with_every(node_ux(2), 3).unwrap();
        (m, r, e)
    };
    let (mut batch, _, _) = build();
    run_newton(&mut batch, 7);
    let want = batch.to_json_string().unwrap();
    let (mut stepwise, r, e) = build();
    for _ in 0..7 {
        run_newton(&mut stepwise, 1);
    }
    assert_eq!(
        stepwise.to_json_string().unwrap(),
        want,
        "run(1)×N == run(N)"
    );
    assert_eq!(stepwise.recorders[r].times, vec![2.0, 4.0, 6.0]);
    assert_eq!(stepwise.envelopes[e].count, 2); // 步 3 与 6（步 9 未到）
    assert_eq!(stepwise.envelopes[e].steps_since_record, 1);
    assert_eq!(
        stepwise.to_binary().unwrap(),
        batch.to_binary().unwrap(),
        "binary equal"
    );
}

// ---------------------------------------------------------------------------
// 2. 快照：往返、相位续算、旧快照、畸形
// ---------------------------------------------------------------------------

fn build_sampling_snapshot_model() -> Session {
    let mut m = build_beam2d();
    m.add_recorder_with_every(node_ux(2), 1).unwrap();
    m.add_recorder_with_every(node_ux(2), 2).unwrap();
    m.add_recorder_with_every(node_ux(2), 3).unwrap();
    m.add_envelope_recorder_with_every(node_ux(2), 2).unwrap();
    m.add_envelope_recorder_with_every(node_ux(2), 3).unwrap();
    m
}

#[test]
fn snapshot_roundtrip_and_resume_preserves_phase_json_binary() {
    let total = 6usize;
    let mut cont = build_sampling_snapshot_model();
    run_newton(&mut cont, total);
    let cont_json = cont.to_json_string().unwrap();
    let cont_bin = cont.to_binary().unwrap();
    let cont_parsed: Value = serde_json::from_str(&cont_json).unwrap();
    // 连续 6 步：every=2 → 样本 3 个；every=3 → 样本 2 个（相位 0）
    assert_eq!(
        cont_parsed["recorders"][1]["times"]
            .as_array()
            .unwrap()
            .len(),
        3
    );
    assert_eq!(
        cont_parsed["recorders"][2]["times"]
            .as_array()
            .unwrap()
            .len(),
        2
    );
    assert_eq!(cont_parsed["recorders"][1]["every"], 2);
    assert_eq!(cont_parsed["recorders"][1]["stepsSinceRecord"], 0);
    assert_eq!(cont_parsed["recorders"][2]["every"], 3);
    assert_eq!(cont_parsed["recorders"][2]["stepsSinceRecord"], 0);
    assert_eq!(cont_parsed["envelopes"][0]["count"], 3);
    assert_eq!(cont_parsed["envelopes"][1]["count"], 2);
    assert_eq!(cont_parsed["envelopes"][1]["every"], 3);

    for cut in 1..total {
        let mut mid = build_sampling_snapshot_model();
        run_newton(&mut mid, cut);
        let json = mid.to_json_string().unwrap();
        let bin = mid.to_binary().unwrap();
        let parsed: Value = serde_json::from_str(&json).unwrap();
        // 相位字段与步数一致（奇/偶步均覆盖）
        for (i, every) in [1usize, 2, 3].iter().enumerate() {
            assert_eq!(
                parsed["recorders"][i]["every"], *every as u64,
                "cut={cut} rec[{i}] every"
            );
            assert_eq!(
                parsed["recorders"][i]["stepsSinceRecord"],
                (cut % every) as u64,
                "cut={cut} rec[{i}] phase"
            );
        }
        for (i, every) in [2usize, 3].iter().enumerate() {
            assert_eq!(
                parsed["envelopes"][i]["every"], *every as u64,
                "cut={cut} env[{i}] every"
            );
            assert_eq!(
                parsed["envelopes"][i]["stepsSinceRecord"],
                (cut % every) as u64,
                "cut={cut} env[{i}] phase"
            );
        }
        // 往返逐字节（JSON 与二进制）
        let mut rj = Session::from_json_str(&json).unwrap();
        let mut rb = Session::from_binary(&bin).unwrap();
        assert_eq!(
            rj.to_json_string().unwrap(),
            json,
            "cut={cut} JSON roundtrip"
        );
        assert_eq!(rb.to_json_string().unwrap(), json, "cut={cut} binary→JSON");
        assert_eq!(rb.to_binary().unwrap(), bin, "cut={cut} binary roundtrip");
        for (i, every) in [1usize, 2, 3].iter().enumerate() {
            assert_eq!(
                (rj.recorders[i].every, rj.recorders[i].steps_since_record),
                (*every, cut % every)
            );
        }
        for (i, every) in [2usize, 3].iter().enumerate() {
            assert_eq!(
                (rj.envelopes[i].every, rj.envelopes[i].steps_since_record),
                (*every, cut % every)
            );
        }
        // 恢复续跑：与连续 6 步逐字节一致（含采样时刻/值与相位）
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
        assert_eq!(
            rb.to_binary().unwrap(),
            cont_bin,
            "cut={cut} resumed binary bytes (bin)"
        );
        for i in 0..3 {
            assert_bits_eq(
                &rj.recorders[i].times,
                &cont.recorders[i].times,
                "resumed times",
            );
            assert_bits_eq(
                &rj.recorders[i].values,
                &cont.recorders[i].values,
                "resumed values",
            );
        }
        for i in 0..2 {
            for (k, (a, b)) in env_fields(&rj.envelopes[i])
                .iter()
                .zip(env_fields(&cont.envelopes[i]).iter())
                .enumerate()
            {
                assert_eq!(a.to_bits(), b.to_bits(), "cut={cut} env[{i}] field {k}");
            }
        }
    }
}

#[test]
fn old_snapshots_without_timing_fields_are_compatible() {
    // 旧 JSON：缺 every / stepsSinceRecord → 默认 1 / 0
    let mut m = build_beam2d();
    m.add_recorder(node_ux(2)).unwrap();
    m.add_envelope_recorder(node_ux(2)).unwrap();
    run_linear(&mut m, 2);
    let json = m.to_json_string().unwrap();
    let mut value = m.to_json_value().unwrap();
    if let StateValue::Obj(pairs) = &mut value {
        for key in ["recorders", "envelopes"] {
            if let Some((_, StateValue::Arr(items))) = pairs.iter_mut().find(|(k, _)| k == key) {
                for item in items {
                    if let StateValue::Obj(fields) = item {
                        fields.retain(|(k, _)| k != "every" && k != "stepsSinceRecord");
                    }
                }
            }
        }
    }
    let old_json = feajs_io::to_json_pretty(&value).unwrap();
    assert!(!old_json.contains("\"every\""));
    let r = Session::from_json_str(&old_json).unwrap();
    assert_eq!(
        (r.recorders[0].every, r.recorders[0].steps_since_record),
        (1, 0)
    );
    assert_eq!(
        (r.envelopes[0].every, r.envelopes[0].steps_since_record),
        (1, 0)
    );
    assert_eq!(
        r.to_json_string().unwrap(),
        json,
        "re-emits every=1 / phase=0"
    );

    // 旧二进制：从 Session 记录删除两个字段 → 成功加载并默认 1/0
    let bin = m.to_binary().unwrap();
    let (header, mut records) = feajs_io::decode_snapshot(&bin).unwrap();
    let mut stripped = 0;
    for rec in records.iter_mut() {
        if rec.type_name == "Session" {
            if let StateValue::Obj(pairs) = &mut rec.state {
                for key in ["recorders", "envelopes"] {
                    if let Some((_, StateValue::Arr(items))) =
                        pairs.iter_mut().find(|(k, _)| k == key)
                    {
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
        }
    }
    assert_eq!(stripped, 4, "2 entries × 2 fields stripped");
    let old_bin = feajs_io::encode_snapshot(&header, &records).unwrap();
    let rb = Session::from_binary(&old_bin).unwrap();
    assert_eq!(
        (rb.recorders[0].every, rb.recorders[0].steps_since_record),
        (1, 0)
    );
    assert_eq!(
        (rb.envelopes[0].every, rb.envelopes[0].steps_since_record),
        (1, 0)
    );
    assert_eq!(rb.to_json_string().unwrap(), json, "old binary == new JSON");
}

fn mutate_json(m: &Session, f: impl FnOnce(&mut Value)) -> Value {
    let mut v: Value = serde_json::from_str(&m.to_json_string().unwrap()).unwrap();
    f(&mut v);
    v
}

#[test]
fn malformed_timing_fields_are_rejected() {
    // every=2，跑 1 步（相位 1）便于构造 phase 越界变异
    let mut m = build_beam2d();
    m.add_recorder_with_every(node_ux(2), 2).unwrap();
    m.add_envelope_recorder_with_every(node_ux(2), 2).unwrap();
    run_newton(&mut m, 1);

    let reject = |f: &dyn Fn(&mut Value), needles: &[&str]| {
        let v = mutate_json(&m, |v| f(v));
        let text = serde_json::to_string(&v).unwrap();
        let e = Session::from_json_str(&text)
            .err()
            .unwrap_or_else(|| panic!("malformed timing accepted ({needles:?})"));
        assert_eq!(e.code(), "badArgs", "unexpected error: {e}");
        for n in needles {
            assert!(
                e.to_string().contains(n),
                "error {e:?} should contain {n:?} (needles {needles:?})"
            );
        }
    };

    // recorder / envelope 的 every 变异：0 / -1 / 1.5 / "2" / "NaN" / null / 超上限 / 布尔 / 数组
    for key in ["recorders", "envelopes"] {
        let path = format!("{key}[0]");
        for bad in [
            json!(0),
            json!(-1),
            json!(1.5),
            json!("2"),
            json!("NaN"),
            Value::Null,
            json!((MAX_RECORDER_EVERY as u64) + 1),
            json!(true),
            json!([2]),
        ] {
            let key2 = key.to_string();
            let p = path.clone();
            reject(
                &move |v| {
                    if key2 == "recorders" {
                        v["recorders"][0]["every"] = bad.clone();
                    } else {
                        v["envelopes"][0]["every"] = bad.clone();
                    }
                },
                &[&p, "every"],
            );
        }
        // stepsSinceRecord 变异：负 / >=every / 小数 / 字符串 / NaN / null / 布尔
        for bad in [
            json!(-1),
            json!(2),
            json!(3),
            json!(0.5),
            json!("0"),
            json!("NaN"),
            Value::Null,
            json!(false),
        ] {
            let key2 = key.to_string();
            let p = path.clone();
            reject(
                &move |v| {
                    if key2 == "recorders" {
                        v["recorders"][0]["stepsSinceRecord"] = bad.clone();
                    } else {
                        v["envelopes"][0]["stepsSinceRecord"] = bad.clone();
                    }
                },
                &[&p, "stepsSinceRecord"],
            );
        }
        // 未知键
        let key2 = key.to_string();
        let p = path.clone();
        reject(
            &move |v| {
                if key2 == "recorders" {
                    v["recorders"][0]["pending"] = json!(1);
                } else {
                    v["envelopes"][0]["pending"] = json!(1);
                }
            },
            &[&p, "pending"],
        );
    }

    // 合法边界：phase = every-1 接受并稳定往返；缺省字段保留 1/0
    let ok = mutate_json(&m, |v| {
        v["recorders"][0]["stepsSinceRecord"] = json!(1);
        v["envelopes"][0]["stepsSinceRecord"] = json!(1);
    });
    let ok_text = serde_json::to_string(&ok).unwrap();
    let r = Session::from_json_str(&ok_text).unwrap();
    assert_eq!(
        (r.recorders[0].every, r.recorders[0].steps_since_record),
        (2, 1)
    );
    assert_eq!(
        (r.envelopes[0].every, r.envelopes[0].steps_since_record),
        (2, 1)
    );
    let out = r.to_json_string().unwrap();
    assert_eq!(
        Session::from_json_str(&out)
            .unwrap()
            .to_json_string()
            .unwrap(),
        out
    );

    let missing = mutate_json(&m, |v| {
        // 同时删去 recorder 的两个定时字段 → 默认 1/0（相位 1 在默认 every=1 下非法，
        // 故只删单字段组合：recorder 删 both；envelope 只删 stepsSinceRecord → 相位默认 0）
        let r0 = v["recorders"][0].as_object_mut().unwrap();
        r0.remove("every");
        r0.remove("stepsSinceRecord");
        v["envelopes"][0]
            .as_object_mut()
            .unwrap()
            .remove("stepsSinceRecord");
    });
    let r = Session::from_json_str(&serde_json::to_string(&missing).unwrap()).unwrap();
    assert_eq!(
        (r.recorders[0].every, r.recorders[0].steps_since_record),
        (1, 0)
    );
    assert_eq!(r.envelopes[0].steps_since_record, 0);
    assert_eq!(r.envelopes[0].every, 2);
    // 仅缺 every（保留 phase=1）→ 默认 every=1 与 phase=1 矛盾 → badArgs
    let only_every_removed = mutate_json(&m, |v| {
        v["recorders"][0].as_object_mut().unwrap().remove("every");
    });
    let e = Session::from_json_str(&serde_json::to_string(&only_every_removed).unwrap())
        .err()
        .expect("phase=1 with default every=1 must reject");
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("every"), "{e}");
}

#[test]
fn binary_timing_malformation_is_rejected() {
    let mut m = build_beam2d();
    m.add_recorder_with_every(node_ux(2), 2).unwrap();
    m.add_envelope_recorder_with_every(node_ux(2), 2).unwrap();
    run_newton(&mut m, 1);
    let bin = m.to_binary().unwrap();
    let (header, records) = feajs_io::decode_snapshot(&bin).unwrap();

    // 变异 1：recorder every = 0
    let mut recs = records.clone();
    for rec in recs.iter_mut() {
        if rec.type_name == "Session" {
            if let StateValue::Obj(pairs) = &mut rec.state {
                if let Some((_, StateValue::Arr(items))) =
                    pairs.iter_mut().find(|(k, _)| k == "recorders")
                {
                    if let Some(StateValue::Obj(fields)) = items.get_mut(0) {
                        if let Some((_, ev)) = fields.iter_mut().find(|(k, _)| k == "every") {
                            *ev = StateValue::Int(0);
                        }
                    }
                }
            }
        }
    }
    let bad = feajs_io::encode_snapshot(&header, &recs).unwrap();
    let e = Session::from_binary(&bad)
        .err()
        .expect("every=0 must reject");
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(
        e.to_string().contains("recorders[0]") && e.to_string().contains("every"),
        "{e}"
    );

    // 变异 2：envelope stepsSinceRecord = 2 (>= every=2)
    let mut recs = records;
    for rec in recs.iter_mut() {
        if rec.type_name == "Session" {
            if let StateValue::Obj(pairs) = &mut rec.state {
                if let Some((_, StateValue::Arr(items))) =
                    pairs.iter_mut().find(|(k, _)| k == "envelopes")
                {
                    if let Some(StateValue::Obj(fields)) = items.get_mut(0) {
                        if let Some((_, pv)) =
                            fields.iter_mut().find(|(k, _)| k == "stepsSinceRecord")
                        {
                            *pv = StateValue::Int(2);
                        }
                    }
                }
            }
        }
    }
    let bad = feajs_io::encode_snapshot(&header, &recs).unwrap();
    let e = Session::from_binary(&bad)
        .err()
        .expect("phase>=every must reject");
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(
        e.to_string().contains("envelopes[0]") && e.to_string().contains("stepsSinceRecord"),
        "{e}"
    );
}

// ---------------------------------------------------------------------------
// 3. 校验 / 边界 / 其它模型
// ---------------------------------------------------------------------------

#[test]
fn every_validation_and_boundaries() {
    let mut m = build_beam2d();
    let spec = node_ux(2);
    let before = m.recorders.len();
    for bad in [0usize, MAX_RECORDER_EVERY + 1] {
        let e = m.add_recorder_with_every(spec.clone(), bad).unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("every"), "{e}");
        let e = m
            .add_envelope_recorder_with_every(spec.clone(), bad)
            .unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("every"), "{e}");
    }
    assert_eq!(m.recorders.len(), before, "failed add must not append");
    assert!(m.envelopes.is_empty());
    // 上限接受；快照往返正常
    let r = m
        .add_recorder_with_every(spec.clone(), MAX_RECORDER_EVERY)
        .unwrap();
    let e = m
        .add_envelope_recorder_with_every(spec, MAX_RECORDER_EVERY)
        .unwrap();
    assert_eq!(m.recorders[r].every, MAX_RECORDER_EVERY);
    assert_eq!(m.envelopes[e].every, MAX_RECORDER_EVERY);
    run_linear(&mut m, 1);
    assert_eq!(m.recorders[r].steps_since_record, 1);
    assert!(m.recorders[r].times.is_empty());
    let json = m.to_json_string().unwrap();
    let parsed: Value = serde_json::from_str(&json).unwrap();
    assert_eq!(parsed["recorders"][0]["every"], MAX_RECORDER_EVERY as u64);
    assert_eq!(parsed["recorders"][0]["stepsSinceRecord"], 1);
    let rj = Session::from_json_str(&json).unwrap();
    assert_eq!(rj.to_json_string().unwrap(), json);
    assert_eq!(rj.recorders[0].every, MAX_RECORDER_EVERY);

    // 规格校验优先于 every 校验：缺失节点仍 notFound（不因 every=0 变 badArgs）
    let e = m
        .add_recorder_with_every(
            RecorderSpec::Node {
                node: 99,
                dof: 0,
                response: NodeResponse::Disp,
            },
            0,
        )
        .unwrap_err();
    assert_eq!(e.code(), "notFound");
}

#[test]
fn recorder_every_with_imposed_motion_model() {
    // imposedMotion：节点 2 ux 按 Linear(0.01) 规定（t=0 为 0，步末 t=1..4 → 0.01..0.04）
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern_with(Box::new(Linear::default()));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m.imposed_motion(2, 0, Box::new(Linear::new(0.01))).unwrap();
    let r1 = m.add_recorder(node_ux(2)).unwrap();
    let r2 = m.add_recorder_with_every(node_ux(2), 2).unwrap();
    let e2 = m.add_envelope_recorder_with_every(node_ux(2), 2).unwrap();
    run_linear(&mut m, 4);
    assert_bits_eq(
        &m.recorders[r2].times,
        &[2.0, 4.0],
        "imposedMotion every=2 times",
    );
    assert_bits_eq(
        &m.recorders[r2].values,
        &[0.02, 0.04],
        "imposedMotion values",
    );
    assert_bits_eq(
        &m.recorders[r2].values,
        &filtered(&m.recorders[r1].values, 2),
        "imposedMotion filtered",
    );
    assert_eq!(
        (
            m.envelopes[e2].count,
            m.envelopes[e2].max,
            m.envelopes[e2].max_time
        ),
        (2, 0.04, 4.0)
    );
}

#[test]
fn every_upper_bound_is_u32_max() {
    // MAX_RECORDER_EVERY 公开导出、值稳定（u32::MAX，wasm32/64 位一致）
    assert_eq!(MAX_RECORDER_EVERY, 4_294_967_295usize);
}
