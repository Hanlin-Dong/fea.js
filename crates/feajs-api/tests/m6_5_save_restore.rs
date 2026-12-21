// SPDX-License-Identifier: MIT OR Apache-2.0
//! M6.5 · save / restore：模型 JSON（`to_json_string/from_json_str`）与二进制快照
//! （`to_binary/from_binary`）端到端测试。
//!
//! 覆盖：
//! - 非线性 pushover（DispBeamColumn2D + Steel01/Concrete02 纤维截面 + DisplacementControl）中断续算
//!   JSON / 二进制均与连续路径 ≤1e-12（节点位移/反力/单元基本力/截面力/迭代记录）；
//! - committed + trial 状态（节点/单元/材料）快照与回滚；
//! - 二进制格式校验：截断/坏魔数/坏版本/非 0 flags/坏校验/未知 type_name → 明确 FeaError 不 panic；
//! - 时程：Newmark + Rayleigh 4 项（含 `rayleigh_k0` 缓存）与 TRBDF2（奇偶/历史）中断续算；
//! - M4 线性：FourNodeQuad + eleLoad（bodyForce/surfaceLoad）+ PlainPattern(Linear) + `loadConst`、
//!   ShellMITC4 + ElasticMembranePlateSection + rigidDiaphragm、Brick + ElasticIsotropic；
//! - 全部 12 种内置单元、8 种内置单轴材料、4 种时间序列的往返；
//! - 不支持项：uniformExcitation / 自定义材料（recorders/envelopes 自 M7-07 起支持）；
//!   空模型与单节点边界；
//! - `save_binary/load_binary` 文件便捷方法与错误码。

use feajs_api::{
    Algorithm, Constant, EleLoad, Integrator, Newmark, NodeResponse, Path, RecorderSpec, RunStats,
    Session, StressForm, TimeSeries, TransientIntegrator, Trbdf2, Trig,
};
use feajs_core::{ElemCtx, FeaError, UniaxialMaterial};
use feajs_materials::{
    rect_patch_fibers, straight_layer_fibers, BoucWen, Concrete01, Concrete02, Concrete04, Elastic,
    ElasticIsotropic, ElasticPP, FiberSection2D, Steel01, Steel02,
};
use feajs_numerics::SolverKind;

// ---------------------------------------------------------------------------
// 通用工具
// ---------------------------------------------------------------------------

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 30,
    }
}

fn run_one_newton(m: &mut Session) -> RunStats {
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .expect("static step with NewtonRaphson")
}

/// 连续 2 步（默认 Linear 序列 → 荷载因子 1、2；用于多步中断-恢复-续算对比）。
fn run_two_newton(m: &mut Session) -> RunStats {
    m.run_with(
        SolverKind::BandGeneral,
        2,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .expect("two static steps with NewtonRaphson")
}

fn max_abs_diff(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len(), "vector length mismatch");
    a.iter()
        .zip(b.iter())
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

#[derive(Debug)]
struct ModelSnap {
    time: f64,
    disp: Vec<Vec<f64>>,
    reactions: Vec<f64>,
    forces: Vec<Vec<f64>>,
    iters: Vec<usize>,
    norms: Vec<f64>,
}

fn model_snap(m: &mut Session, stats: RunStats) -> ModelSnap {
    let mut disp = Vec::new();
    for tag in m.domain.node_order() {
        disp.push(m.node_disp(tag).unwrap());
    }
    let tags: Vec<i32> = m.domain.elements.keys().copied().collect();
    let mut forces = Vec::new();
    for tag in tags {
        forces.push(m.element_force(tag).unwrap());
    }
    ModelSnap {
        time: m.time,
        disp,
        reactions: m.reactions(),
        forces,
        iters: stats.iterations,
        norms: stats.norms,
    }
}

fn snap_max_diff(a: &ModelSnap, b: &ModelSnap) -> f64 {
    let mut d = (a.time - b.time).abs();
    assert_eq!(a.disp.len(), b.disp.len(), "node count");
    for (x, y) in a.disp.iter().zip(b.disp.iter()) {
        d = d.max(max_abs_diff(x, y));
    }
    d = d.max(max_abs_diff(&a.reactions, &b.reactions));
    assert_eq!(a.forces.len(), b.forces.len(), "element count");
    for (x, y) in a.forces.iter().zip(b.forces.iter()) {
        d = d.max(max_abs_diff(x, y));
    }
    assert_eq!(a.norms.len(), b.norms.len(), "norm count");
    d = d.max(max_abs_diff(&a.norms, &b.norms));
    assert!(d.is_finite(), "diff must be finite, got {d}");
    d
}

/// 跑一步 → JSON + 二进制快照 → 恢复 → 再跑一步；与原模型续算结果对拍 ≤1e-12，
/// 并验证 JSON/binary 往返后状态文本/字节完全一致（逐位恢复）。返回 max diff。
fn check_cycle(mut m: Session, mut step: impl FnMut(&mut Session) -> RunStats, label: &str) -> f64 {
    let _ = step(&mut m);
    let json = m
        .to_json_string()
        .unwrap_or_else(|e| panic!("{label}: to_json_string: {e}"));
    let bin = m
        .to_binary()
        .unwrap_or_else(|e| panic!("{label}: to_binary: {e}"));
    let mut rj =
        Session::from_json_str(&json).unwrap_or_else(|e| panic!("{label}: from_json_str: {e}"));
    let mut rb = Session::from_binary(&bin).unwrap_or_else(|e| panic!("{label}: from_binary: {e}"));
    assert_eq!(
        rj.to_json_string().unwrap(),
        json,
        "{label}: JSON roundtrip changed state"
    );
    assert_eq!(
        rb.to_binary().unwrap(),
        bin,
        "{label}: binary roundtrip changed bytes"
    );
    assert_eq!(
        rb.to_json_string().unwrap(),
        json,
        "{label}: binary and JSON snapshots disagree"
    );
    let sc = step(&mut m);
    let sj = step(&mut rj);
    let sb = step(&mut rb);
    let ac = model_snap(&mut m, sc);
    let aj = model_snap(&mut rj, sj);
    let ab = model_snap(&mut rb, sb);
    let dj = snap_max_diff(&ac, &aj);
    let db = snap_max_diff(&ac, &ab);
    assert!(
        dj <= 1e-12,
        "{label}: JSON continue max diff {dj:e} > 1e-12"
    );
    assert!(
        db <= 1e-12,
        "{label}: binary continue max diff {db:e} > 1e-12"
    );
    assert_eq!(ac.iters, aj.iters, "{label}: JSON iterations differ");
    assert_eq!(ac.iters, ab.iters, "{label}: binary iterations differ");
    dj.max(db)
}

// ---------------------------------------------------------------------------
// 1. 非线性 pushover 中断续算
// ---------------------------------------------------------------------------

fn build_pushover() -> Session {
    let conc = Concrete02::new(-4.0, -0.002, -0.5, -0.02, 0.1, 0.4, 200.0).unwrap();
    let steel = Steel01::new(60.0, 29000.0, 0.01).unwrap();
    let mut fibers = rect_patch_fibers(-10.0, -10.0, 10.0, 10.0, 8, 1, Box::new(conc)).unwrap();
    fibers.extend(
        straight_layer_fibers(3, 0.8, &[8.0], &[-8.0, 0.0, 8.0], Box::new(steel.clone())).unwrap(),
    );
    fibers.extend(
        straight_layer_fibers(3, 0.8, &[-8.0], &[-8.0, 0.0, 8.0], Box::new(steel)).unwrap(),
    );
    let sec = FiberSection2D::new(fibers).unwrap();
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 100.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_disp_beam2d(
        1,
        2,
        Box::new(sec),
        feajs_api::IntegrationRule::Lobatto { points: 5 },
    )
    .unwrap();
    // 轴压 −80（Constant）
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![0.0, -80.0, 0.0]).unwrap();
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
    // 侧向参考 Fx = 1（默认 Linear）
    let p2 = m.plain_pattern();
    m.nodal_load(p2, 2, vec![1.0, 0.0, 0.0]).unwrap();
    m
}

#[derive(Debug)]
struct PushoverStep {
    disp: Vec<f64>,
    reactions: Vec<f64>,
    basic_force: Vec<f64>,
    section_force: Vec<f64>,
    iters: Vec<usize>,
    norms: Vec<f64>,
}

fn pushover_step(m: &mut Session) -> PushoverStep {
    let st = m
        .run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::DisplacementControl {
                node: 2,
                dof: 0,
                step: 0.05,
            },
            newton(),
        )
        .unwrap();
    PushoverStep {
        disp: m.node_disp(2).unwrap(),
        reactions: m.reactions(),
        basic_force: m.basic_force(1).unwrap(),
        section_force: m.section_force(1).unwrap(),
        iters: st.iterations,
        norms: st.norms,
    }
}

fn pushover_diff(a: &PushoverStep, b: &PushoverStep) -> f64 {
    assert_eq!(a.iters, b.iters, "pushover iterations differ");
    assert_eq!(a.norms.len(), b.norms.len());
    max_abs_diff(&a.disp, &b.disp)
        .max(max_abs_diff(&a.reactions, &b.reactions))
        .max(max_abs_diff(&a.basic_force, &b.basic_force))
        .max(max_abs_diff(&a.section_force, &b.section_force))
        .max(max_abs_diff(&a.norms, &b.norms))
}

#[test]
fn json_pushover_interrupt_resume_matches_continuous() {
    // 连续 10 步
    let mut cont = build_pushover();
    for _ in 0..5 {
        let _ = pushover_step(&mut cont);
    }
    let state_at_5 = pushover_step_at(&mut cont);
    let mut want = Vec::new();
    for _ in 0..5 {
        want.push(pushover_step(&mut cont));
    }
    // 中断：5 步 → JSON → 恢复 → 5 步
    let mut m = build_pushover();
    for _ in 0..5 {
        let _ = pushover_step(&mut m);
    }
    let json = m.to_json_string().unwrap();
    assert!(!json.contains("NaN"), "JSON must not contain NaN");
    // JSON 结构稳定性：version=1、节点按 tag 升序、单元按 tag、type 字段
    let parsed: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(parsed["version"], 1);
    let node_tags: Vec<i64> = parsed["nodes"]
        .as_array()
        .unwrap()
        .iter()
        .map(|n| n["tag"].as_i64().unwrap())
        .collect();
    assert_eq!(node_tags, vec![1, 2]);
    assert_eq!(parsed["elements"][0]["type"], "DispBeamColumn2D");
    assert_eq!(parsed["elements"][0]["tag"], 1);
    assert!(
        parsed["elements"][0]["section"].is_null()
            || parsed["elements"][0].get("section").is_none()
    );
    assert_eq!(parsed["patterns"].as_array().unwrap().len(), 2);
    assert_eq!(parsed["patterns"][0]["frozen"], serde_json::Value::Null);

    let mut r = Session::from_json_str(&json).unwrap();
    assert_eq!(
        r.to_json_string().unwrap(),
        json,
        "JSON roundtrip must be exact"
    );
    let restored_at_5 = pushover_step_at(&mut r);
    assert_eq!(restored_at_5.iters, state_at_5.iters);
    let d0 = pushover_diff(&state_at_5, &restored_at_5);
    assert!(d0 <= 1e-12, "state at step 5 diff {d0:e}");

    let mut dmax = 0.0f64;
    for (k, w) in want.iter().enumerate() {
        let got = pushover_step(&mut r);
        let d = pushover_diff(w, &got);
        assert!(d <= 1e-12, "step {} diff {d:e}", k + 6);
        dmax = dmax.max(d);
    }
    eprintln!("json pushover max diff = {dmax:e}");
}

/// 不推进求解、只读取当前已提交状态的等价快照（用于对比第 5 步状态）。
fn pushover_step_at(m: &mut Session) -> PushoverStep {
    PushoverStep {
        disp: m.node_disp(2).unwrap(),
        reactions: m.reactions(),
        basic_force: m.basic_force(1).unwrap(),
        section_force: m.section_force(1).unwrap(),
        iters: Vec::new(),
        norms: Vec::new(),
    }
}

fn pushover_state_diff(a: &PushoverStep, b: &PushoverStep) -> f64 {
    max_abs_diff(&a.disp, &b.disp)
        .max(max_abs_diff(&a.reactions, &b.reactions))
        .max(max_abs_diff(&a.basic_force, &b.basic_force))
        .max(max_abs_diff(&a.section_force, &b.section_force))
}

#[test]
fn binary_pushover_matches_json_and_continuous() {
    let mut cont = build_pushover();
    for _ in 0..5 {
        let _ = pushover_step(&mut cont);
    }
    let want = pushover_step_at(&mut cont);
    let mut tail = Vec::new();
    for _ in 0..5 {
        tail.push(pushover_step(&mut cont));
    }

    let mut m = build_pushover();
    for _ in 0..5 {
        let _ = pushover_step(&mut m);
    }
    let json = m.to_json_string().unwrap();
    let bin = m.to_binary().unwrap();
    assert_eq!(&bin[..8], b"FEAJSNAP");
    assert_eq!(&bin[8..12], &1u32.to_le_bytes());
    assert_eq!(&bin[12..16], &0u32.to_le_bytes());
    // 头 48 B：ndm=2, ndf=3
    assert_eq!(&bin[16..20], &2u32.to_le_bytes());
    assert_eq!(&bin[20..24], &3u32.to_le_bytes());

    let mut rj = Session::from_json_str(&json).unwrap();
    let mut rb = Session::from_binary(&bin).unwrap();
    assert_eq!(
        rb.to_json_string().unwrap(),
        json,
        "binary state == JSON state"
    );
    assert_eq!(rb.to_binary().unwrap(), bin, "binary roundtrip exact");
    assert_eq!(
        rj.to_binary().unwrap(),
        bin,
        "JSON → binary equals original binary"
    );

    let s5j = pushover_step_at(&mut rj);
    let s5b = pushover_step_at(&mut rb);
    let d0j = pushover_state_diff(&want, &s5j);
    let d0b = pushover_state_diff(&want, &s5b);
    assert!(
        d0j <= 1e-12 && d0b <= 1e-12,
        "step5 state diff json={d0j:e} bin={d0b:e}"
    );

    let mut dmax = 0.0f64;
    for (k, w) in tail.iter().enumerate() {
        let gj = pushover_step(&mut rj);
        let gb = pushover_step(&mut rb);
        let dj = pushover_diff(w, &gj);
        let db = pushover_diff(w, &gb);
        assert!(dj <= 1e-12, "JSON step {} diff {dj:e}", k + 6);
        assert!(db <= 1e-12, "binary step {} diff {db:e}", k + 6);
        dmax = dmax.max(dj).max(db);
    }
    eprintln!("binary pushover max diff = {dmax:e}");
}

// ---------------------------------------------------------------------------
// 2. committed + trial 状态
// ---------------------------------------------------------------------------

fn build_trial_truss() -> Session {
    let mut s = Session::new(2, 2).unwrap();
    s.add_node(1, &[0.0, 0.0]).unwrap();
    s.add_node(2, &[1.0, 0.0]).unwrap();
    s.fix_node(1, &[0, 1]).unwrap();
    s.fix_node(2, &[1]).unwrap();
    s.add_truss(
        1,
        2,
        1.0,
        Box::new(Steel01::new(10.0, 1000.0, 0.05).unwrap()),
    )
    .unwrap();
    let p = s.plain_pattern_with(Box::new(Constant::new(1.0)));
    s.nodal_load(p, 2, vec![10.0, 0.0]).unwrap();
    s.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
    // 未提交 trial 步：直接把节点 trial 位移设到 0.02 并让单元 update（材料 trial ≠ commit）
    s.domain.node_mut(2).unwrap().disp[0] = 0.02;
    let (ndm, ndf) = (s.domain.ndm, s.domain.ndf);
    {
        let nodes = &mut s.domain.nodes;
        let elements = &mut s.domain.elements;
        let mut ctx = ElemCtx { nodes, ndm, ndf };
        elements.get_mut(&1).unwrap().update(&mut ctx).unwrap();
    }
    s
}

#[test]
fn trial_and_committed_state_snapshot_roundtrip() {
    let mut s = build_trial_truss();
    let n2 = s.domain.node(2).unwrap();
    assert!((n2.disp[0] - 0.02).abs() < 1e-15);
    assert!((n2.disp_commit[0] - 0.01).abs() < 1e-12);
    let trial_axial = s.axial_force(1).unwrap();
    assert!(
        trial_axial > 10.0,
        "trial strain must be past yield, N = {trial_axial}"
    );
    let stamp = s.domain.stamp;

    // JSON
    let json = s.to_json_string().unwrap();
    assert!(
        json.contains("\"commit\""),
        "material committed state present"
    );
    assert!(json.contains("\"trial\""), "material trial state present");
    let parsed: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert!(
        (parsed["elements"][0]["material"]["state"]["trial"]["stress"]
            .as_f64()
            .unwrap()
            - trial_axial)
            .abs()
            < 1e-12
    );
    assert_eq!(parsed["nodes"][1]["disp"][0].as_f64().unwrap(), 0.02);
    assert_eq!(parsed["nodes"][1]["dispCommit"][0].as_f64().unwrap(), 0.01);

    let mut rj = Session::from_json_str(&json).unwrap();
    assert_eq!(
        rj.to_json_string().unwrap(),
        json,
        "trial JSON roundtrip exact"
    );
    assert_eq!(rj.domain.stamp, stamp);
    {
        let rn2 = rj.domain.node(2).unwrap();
        assert!((rn2.disp[0] - 0.02).abs() < 1e-15);
        assert!((rn2.disp_commit[0] - 0.01).abs() < 1e-12);
    }
    assert!((rj.axial_force(1).unwrap() - trial_axial).abs() < 1e-12);

    // 二进制
    let bin = s.to_binary().unwrap();
    let mut rb = Session::from_binary(&bin).unwrap();
    assert_eq!(rb.to_binary().unwrap(), bin);
    assert_eq!(rb.to_json_string().unwrap(), json);
    assert_eq!(rb.domain.stamp, stamp);

    // 回滚到 last commit：试态被丢弃，committed 保留
    s.domain.revert_to_last_commit().unwrap();
    rj.domain.revert_to_last_commit().unwrap();
    rb.domain.revert_to_last_commit().unwrap();
    assert!((s.domain.node(2).unwrap().disp[0] - 0.01).abs() < 1e-12);
    assert_eq!(rj.to_json_string().unwrap(), s.to_json_string().unwrap());
    assert_eq!(rb.to_json_string().unwrap(), s.to_json_string().unwrap());
    assert!((s.axial_force(1).unwrap() - 10.0).abs() < 1e-9);
    assert!((rj.axial_force(1).unwrap() - 10.0).abs() < 1e-9);

    // 回滚后继续求解：路径与原模型一致
    let st_s = run_one_newton(&mut s);
    let st_j = run_one_newton(&mut rj);
    let st_b = run_one_newton(&mut rb);
    assert_eq!(st_s.iterations, st_j.iterations);
    assert_eq!(st_s.iterations, st_b.iterations);
    let ds = s.node_disp(2).unwrap();
    let dj = rj.node_disp(2).unwrap();
    let db = rb.node_disp(2).unwrap();
    assert!(max_abs_diff(&ds, &dj) <= 1e-12 && max_abs_diff(&ds, &db) <= 1e-12);
}

#[test]
fn elastic_pp_trial_plastic_state_roundtrip() {
    // ElasticPP（理想塑性）无硬化 → 静力 LoadControl 只能在 ≤ 屈服承载力下平衡；
    // 用未提交 trial 步（位移直接设到屈服后）覆盖其塑性历史 ep 的保存/恢复。
    let mut s = Session::new(2, 2).unwrap();
    s.add_node(1, &[0.0, 0.0]).unwrap();
    s.add_node(2, &[1.0, 0.0]).unwrap();
    s.fix_node(1, &[0, 1]).unwrap();
    s.fix_node(2, &[1]).unwrap();
    s.add_truss(
        1,
        2,
        1.0,
        Box::new(ElasticPP::new(1000.0, 0.005, -0.01, 0.0).unwrap()),
    )
    .unwrap();
    let p = s.plain_pattern_with(Box::new(Constant::new(1.0)));
    s.nodal_load(p, 2, vec![5.0, 0.0]).unwrap();
    // 恰好屈服：用线性一步求解（Newton 会在零切线处再迭代）
    s.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    assert!((s.axial_force(1).unwrap() - 5.0).abs() < 1e-9);

    // 未提交 trial：应变 0.008 → 塑性应变 ep = 0.003
    s.domain.node_mut(2).unwrap().disp[0] = 0.008;
    let (ndm, ndf) = (s.domain.ndm, s.domain.ndf);
    {
        let nodes = &mut s.domain.nodes;
        let elements = &mut s.domain.elements;
        let mut ctx = ElemCtx { nodes, ndm, ndf };
        elements.get_mut(&1).unwrap().update(&mut ctx).unwrap();
    }
    assert!((s.axial_force(1).unwrap() - 5.0).abs() < 1e-9);
    let json = s.to_json_string().unwrap();
    let parsed: serde_json::Value = serde_json::from_str(&json).unwrap();
    let mat_state = &parsed["elements"][0]["material"]["state"];
    let t_ep = mat_state["trial"]["ep"].as_f64().unwrap();
    let c_ep = mat_state["commit"]["ep"].as_f64().unwrap();
    assert!((t_ep - 0.003).abs() < 1e-12, "trial ep = {t_ep}");
    assert!(c_ep.abs() < 1e-15, "commit ep = {c_ep}");

    let r = Session::from_json_str(&json).unwrap();
    assert_eq!(r.to_json_string().unwrap(), json);
    let rb = Session::from_binary(&s.to_binary().unwrap()).unwrap();
    assert_eq!(rb.to_json_string().unwrap(), json);

    let mut rr = Session::from_json_str(&json).unwrap();
    rr.domain.revert_to_last_commit().unwrap();
    let reverted = rr.to_json_string().unwrap();
    let rv: serde_json::Value = serde_json::from_str(&reverted).unwrap();
    assert!(
        rv["elements"][0]["material"]["state"]["trial"]["ep"]
            .as_f64()
            .unwrap()
            .abs()
            < 1e-15
    );
    assert!(!rr.to_json_string().unwrap().is_empty());
}

// ---------------------------------------------------------------------------
// 3. 二进制损坏 / 未知类型 / JSON 错误路径
// ---------------------------------------------------------------------------

fn tiny_truss() -> Session {
    let mut s = Session::new(2, 2).unwrap();
    s.add_node(1, &[0.0, 0.0]).unwrap();
    s.add_node(2, &[1.0, 0.0]).unwrap();
    s.fix_node(1, &[0, 1]).unwrap();
    s.fix_node(2, &[1]).unwrap();
    s.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = s.plain_pattern_with(Box::new(Constant::new(1.0)));
    s.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    s.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    s
}

fn resign(bin: &mut [u8]) {
    let n = bin.len();
    let sum = feajs_io::fnv1a32(&bin[..n - 4]);
    bin[n - 4..].copy_from_slice(&sum.to_le_bytes());
}

#[test]
fn binary_corruption_and_unknown_type_are_rejected_cleanly() {
    let s = tiny_truss();
    let good = s.to_binary().unwrap();
    assert!(good.len() > 100);

    // 截断 → io（头长度不足给 "truncated"；切在校验和区先报 "checksum"）
    for cut in [0usize, 7, 20, 47, 48] {
        let e = Session::from_binary(&good[..cut]).err().unwrap();
        assert_eq!(e.code(), "io", "cut {cut}: {e}");
        assert!(e.to_string().contains("truncated"), "cut {cut}: {e}");
    }
    for cut in [good.len() - 1, good.len() - 5] {
        let e = Session::from_binary(&good[..cut]).err().unwrap();
        assert_eq!(e.code(), "io", "cut {cut}: {e}");
    }
    // 坏魔数 → badArgs ("bad magic")
    let mut b = good.clone();
    b[0] = b'X';
    let e = Session::from_binary(&b).err().unwrap();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("magic"), "{e}");
    // 坏版本 → badArgs ("version 2")
    let mut b = good.clone();
    b[8..12].copy_from_slice(&2u32.to_le_bytes());
    let e = Session::from_binary(&b).err().unwrap();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("version 2"), "{e}");
    // 非 0 flags → badArgs
    let mut b = good.clone();
    b[12..16].copy_from_slice(&1u32.to_le_bytes());
    let e = Session::from_binary(&b).err().unwrap();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("flags"), "{e}");
    // 坏校验（翻转负载区字节）→ io ("checksum")
    let mut b = good.clone();
    b[60] ^= 0x01;
    let e = Session::from_binary(&b).err().unwrap();
    assert_eq!(e.code(), "io");
    assert!(e.to_string().contains("checksum"), "{e}");
    // 坏校验（翻转校验和自身）
    let mut b = good.clone();
    let last = b.len() - 1;
    b[last] ^= 0xff;
    let e = Session::from_binary(&b).err().unwrap();
    assert_eq!(e.code(), "io");
    assert!(e.to_string().contains("checksum"), "{e}");

    // 未知 type_name：把第一条 "Truss" 记录替换成等长 "Xruss" 并重签校验和
    let mut b = good.clone();
    let pos = good
        .windows(5)
        .position(|w| w == b"Truss")
        .expect("Truss type_name present");
    b[pos..pos + 5].copy_from_slice(b"Xruss");
    resign(&mut b);
    let e = Session::from_binary(&b).err().unwrap();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("Xruss"), "{e}");
    assert!(e.to_string().contains("unknown type_name"), "{e}");

    // 直接篡改 header 的 record_count 太大（重签）→ io truncated
    let mut b = good.clone();
    b[44..48].copy_from_slice(&999u32.to_le_bytes());
    resign(&mut b);
    let e = Session::from_binary(&b).err().unwrap();
    assert_eq!(e.code(), "io");
    assert!(e.to_string().contains("truncated"), "{e}");
}

#[test]
fn json_errors_and_unsupported_objects_are_explicit() {
    let s = tiny_truss();
    let json = s.to_json_string().unwrap();

    // 未知 type_name（元素）
    let bad = json.replacen("\"type\": \"Truss\"", "\"type\": \"Xruss\"", 1);
    assert_ne!(bad, json);
    let e = Session::from_json_str(&bad).err().unwrap();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("Xruss"), "{e}");

    // 坏版本 → badArgs
    let bad = json.replacen("\"version\": 1", "\"version\": 2", 1);
    let e = Session::from_json_str(&bad).err().unwrap();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("version 2"), "{e}");

    // 截断/语法错误 → io
    for bad in ["", "{", "not json", "{\"a\":}"] {
        let e = Session::from_json_str(bad).err().unwrap();
        assert_eq!(e.code(), "io", "{bad:?}: {e}");
    }
    // 语法合法但缺必需字段 → badArgs
    let e = Session::from_json_str("{\"version\":1}").err().unwrap();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("missing field"), "{e}");

    // recorder / envelope 自 M7-07 起可序列化（JSON + 二进制）：空历史往返一致、规格恢复
    let mut r = tiny_truss();
    r.add_recorder(RecorderSpec::Node {
        node: 2,
        dof: 0,
        response: NodeResponse::Disp,
    })
    .unwrap();
    let r_json = r.to_json_string().unwrap();
    assert!(r_json.contains("\"recorders\""), "recorders field present");
    let rr = Session::from_json_str(&r_json).unwrap();
    assert_eq!(rr.to_json_string().unwrap(), r_json);
    assert_eq!(rr.recorders.len(), 1);
    assert!(rr.recorders[0].times.is_empty() && rr.recorders[0].values.is_empty());
    let r_bin = r.to_binary().unwrap();
    let rb = Session::from_binary(&r_bin).unwrap();
    assert_eq!(rb.to_json_string().unwrap(), r_json);
    assert_eq!(rb.to_binary().unwrap(), r_bin);

    let mut r = tiny_truss();
    r.add_envelope_recorder(RecorderSpec::Node {
        node: 2,
        dof: 0,
        response: NodeResponse::Disp,
    })
    .unwrap();
    let e_json = r.to_json_string().unwrap();
    assert!(e_json.contains("\"envelopes\""), "envelopes field present");
    let re = Session::from_json_str(&e_json).unwrap();
    assert_eq!(re.to_json_string().unwrap(), e_json);
    assert_eq!(re.envelopes.len(), 1);
    assert_eq!(re.envelopes[0].count, 0);
    assert!(re.envelopes[0].max.is_nan());
    let e_bin = r.to_binary().unwrap();
    assert_eq!(
        Session::from_binary(&e_bin)
            .unwrap()
            .to_json_string()
            .unwrap(),
        e_json
    );

    let mut u = Session::new(1, 1).unwrap();
    u.add_node(1, &[0.0]).unwrap();
    u.add_node(2, &[1.0]).unwrap();
    u.fix_node(1, &[0]).unwrap();
    u.add_uniform_excitation(0, Box::new(Constant::new(1.0)))
        .unwrap();
    let e = u.to_binary().unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert!(e.to_string().contains("cannot serialize"), "{e}");
    assert!(e.to_string().contains("uniformExcitation"), "{e}");

    // 自定义材料（默认 snapshot）→ unimplemented，消息含 type_name
    let mut c = Session::new(2, 2).unwrap();
    c.add_node(1, &[0.0, 0.0]).unwrap();
    c.add_node(2, &[1.0, 0.0]).unwrap();
    c.fix_node(1, &[0, 1]).unwrap();
    c.fix_node(2, &[1]).unwrap();
    c.add_truss(1, 2, 1.0, Box::new(CustomMat)).unwrap();
    let e = c.to_json_string().unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert!(e.to_string().contains("cannot serialize"), "{e}");
    assert!(e.to_string().contains("CustomMat"), "{e}");
    let e = c.to_binary().unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert!(e.to_string().contains("CustomMat"), "{e}");
}

struct CustomMat;

impl UniaxialMaterial for CustomMat {
    fn type_name(&self) -> &'static str {
        "CustomMat"
    }
    fn set_trial_strain(&mut self, _strain: f64, _rate: f64) -> Result<(), FeaError> {
        Ok(())
    }
    fn strain(&self) -> f64 {
        0.0
    }
    fn stress(&self) -> f64 {
        0.0
    }
    fn tangent(&self) -> f64 {
        1.0
    }
    fn initial_tangent(&self) -> f64 {
        1.0
    }
    fn commit_state(&mut self) -> Result<(), FeaError> {
        Ok(())
    }
    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        Ok(())
    }
    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        Ok(())
    }
    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        Box::new(CustomMat)
    }
}

// ---------------------------------------------------------------------------
// 4. 时程（Newmark + Rayleigh；TRBDF2）
// ---------------------------------------------------------------------------

fn build_sdof(ray: [f64; 4]) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    m.add_truss_with_mass(
        1,
        2,
        1.0,
        Box::new(Elastic::new(100.0).unwrap()),
        0.1,
        false,
    )
    .unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m.set_rayleigh_full(ray[0], ray[1], ray[2], ray[3]).unwrap();
    m
}

#[derive(Debug)]
struct TransSnap {
    time: f64,
    u: Vec<f64>,
    v: Vec<f64>,
    a: Vec<f64>,
    reactions: Vec<f64>,
    iters: Vec<usize>,
    norms: Vec<f64>,
}

fn trans_step(
    m: &mut Session,
    dt: f64,
    integrator: TransientIntegrator,
    alg: Algorithm,
) -> TransSnap {
    let st = m
        .run_transient_integrator(SolverKind::BandGeneral, 1, dt, integrator, alg)
        .unwrap();
    TransSnap {
        time: m.time,
        u: m.node_disp(2).unwrap(),
        v: m.node_vel(2).unwrap(),
        a: m.node_accel(2).unwrap(),
        reactions: m.reactions(),
        iters: st.iterations,
        norms: st.norms,
    }
}

fn trans_diff(a: &TransSnap, b: &TransSnap) -> f64 {
    assert_eq!(a.iters, b.iters, "transient iterations differ");
    (a.time - b.time)
        .abs()
        .max(max_abs_diff(&a.u, &b.u))
        .max(max_abs_diff(&a.v, &b.v))
        .max(max_abs_diff(&a.a, &b.a))
        .max(max_abs_diff(&a.reactions, &b.reactions))
        .max(max_abs_diff(&a.norms, &b.norms))
}

fn check_transient_cycle(dt: f64, integrator: TransientIntegrator, label: &str) {
    let ray = [0.1, 0.02, 0.01, 0.005];
    let alg = newton();
    let mut cont = build_sdof(ray);
    for _ in 0..3 {
        let _ = trans_step(&mut cont, dt, integrator, alg);
    }
    let s3 = trans_step_at(&cont);
    let mut want = Vec::new();
    for _ in 0..3 {
        want.push(trans_step(&mut cont, dt, integrator, alg));
    }

    let mut m = build_sdof(ray);
    for _ in 0..3 {
        let _ = trans_step(&mut m, dt, integrator, alg);
    }
    let json = m.to_json_string().unwrap();
    let bin = m.to_binary().unwrap();
    let mut rj = Session::from_json_str(&json).unwrap();
    let mut rb = Session::from_binary(&bin).unwrap();
    assert_eq!(
        rj.to_json_string().unwrap(),
        json,
        "{label}: JSON roundtrip"
    );
    assert_eq!(rb.to_binary().unwrap(), bin, "{label}: binary roundtrip");
    assert_eq!(rb.to_json_string().unwrap(), json, "{label}: binary/JSON");
    let d3j = trans_diff(&s3, &trans_step_at(&rj));
    let d3b = trans_diff(&s3, &trans_step_at(&rb));
    assert!(
        d3j <= 1e-12 && d3b <= 1e-12,
        "{label}: step3 state diff {d3j:e}/{d3b:e}"
    );

    let mut dmax = 0.0f64;
    for (k, w) in want.iter().enumerate() {
        let gj = trans_step(&mut rj, dt, integrator, alg);
        let gb = trans_step(&mut rb, dt, integrator, alg);
        let dj = trans_diff(w, &gj);
        let db = trans_diff(w, &gb);
        assert!(dj <= 1e-12, "{label}: JSON step {} diff {dj:e}", k + 4);
        assert!(db <= 1e-12, "{label}: binary step {} diff {db:e}", k + 4);
        dmax = dmax.max(dj).max(db);
    }
    eprintln!("{label} max diff = {dmax:e}");
}

fn trans_step_at(m: &Session) -> TransSnap {
    TransSnap {
        time: m.time,
        u: m.node_disp(2).unwrap(),
        v: m.node_vel(2).unwrap(),
        a: m.node_accel(2).unwrap(),
        reactions: m.reactions(),
        iters: Vec::new(),
        norms: Vec::new(),
    }
}

fn trans_state_diff(a: &TransSnap, b: &TransSnap) -> f64 {
    (a.time - b.time)
        .abs()
        .max(max_abs_diff(&a.u, &b.u))
        .max(max_abs_diff(&a.v, &b.v))
        .max(max_abs_diff(&a.a, &b.a))
        .max(max_abs_diff(&a.reactions, &b.reactions))
}

#[test]
fn transient_newmark_rayleigh_interrupt_resume() {
    let ray = [0.1, 0.02, 0.01, 0.005];
    let mut m = build_sdof(ray);
    let integ = TransientIntegrator::Newmark(Newmark::default());
    for _ in 0..3 {
        let _ = trans_step(&mut m, 0.1, integ, newton());
    }
    assert!(
        m.rayleigh_k0.is_some(),
        "rayleigh_k0 cache after transient steps"
    );
    let json = m.to_json_string().unwrap();
    assert!(
        json.contains("\"rayleighK0\": [") || json.contains("\"rayleighK0\":["),
        "rayleigh_k0 saved"
    );
    let r = Session::from_json_str(&json).unwrap();
    assert_eq!(
        r.to_json_string().unwrap(),
        json,
        "rayleigh_k0/k_c roundtrip"
    );
    check_transient_cycle(0.1, integ, "Newmark+Rayleigh");
    let _ = trans_state_diff;
}

#[test]
fn transient_trbdf2_interrupt_resume() {
    let mut m = build_sdof([0.0; 4]);
    let integ = TransientIntegrator::Trbdf2(Trbdf2);
    for _ in 0..3 {
        let _ = trans_step(&mut m, 0.1, integ, newton());
    }
    assert!(m.trbdf2.valid);
    assert_eq!(m.trbdf2.parity, 1);
    let json = m.to_json_string().unwrap();
    let parsed: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(parsed["trbdf2"]["valid"], true);
    assert_eq!(parsed["trbdf2"]["parity"], 1);
    assert!((parsed["trbdf2"]["dt"].as_f64().unwrap() - 0.1).abs() < 1e-15);
    assert!(!parsed["trbdf2"]["prevU"].as_array().unwrap().is_empty());
    let bin = m.to_binary().unwrap();
    let rb = Session::from_binary(&bin).unwrap();
    assert_eq!(rb.to_json_string().unwrap(), json);
    check_transient_cycle(0.1, integ, "TRBDF2");
}

// ---------------------------------------------------------------------------
// 5. M4 线性：eleLoad / PlainPattern(Linear) / 隔板 / 壳 / 实体
// ---------------------------------------------------------------------------

fn build_quad_eleload() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    for (i, c) in [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
        .into_iter()
        .enumerate()
    {
        m.add_node((i + 1) as i32, &c).unwrap();
    }
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.fix_node(4, &[0]).unwrap();
    let el = m
        .add_four_node_quad(
            [1, 2, 3, 4],
            2.0,
            StressForm::PlaneStress,
            Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap()),
        )
        .unwrap();
    let p = m.plain_pattern(); // Linear
    m.ele_load(
        p,
        el,
        EleLoad::BodyForce {
            values: vec![1.0, -0.5],
        },
    )
    .unwrap();
    m.ele_load(
        p,
        el,
        EleLoad::SurfaceLoad {
            edge: 2,
            values: vec![0.3, -0.7],
        },
    )
    .unwrap();
    m.nodal_load(p, 2, vec![0.25, -0.4]).unwrap();
    m
}

#[test]
fn m4_quad_eleload_pattern_and_loadconst_restore() {
    let mut m = build_quad_eleload();
    let _ = run_one_newton(&mut m);
    m.load_const(None).unwrap(); // 冻结在 t = 1
    let json = m.to_json_string().unwrap();
    let parsed: serde_json::Value = serde_json::from_str(&json).unwrap();
    // bodyForce 4 条 + surfaceLoad 4 条 + nodalLoad 1 条 = 9 条等价节点荷载
    assert_eq!(parsed["patterns"][0]["loads"].as_array().unwrap().len(), 9);
    assert_eq!(parsed["patterns"][0]["frozen"].as_f64().unwrap(), 1.0);
    assert_eq!(parsed["patterns"][0]["series"]["type"], "Linear");
    let bin = m.to_binary().unwrap();
    let mut rj = Session::from_json_str(&json).unwrap();
    let mut rb = Session::from_binary(&bin).unwrap();
    assert_eq!(rj.to_json_string().unwrap(), json);
    assert_eq!(rb.to_binary().unwrap(), bin);
    assert!(rj.to_json_string().unwrap().contains("\"frozen\": 1.0"));
    // 冻结后继续：与连续路径一致
    let sc = run_one_newton(&mut m);
    let sj = run_one_newton(&mut rj);
    let sb = run_one_newton(&mut rb);
    let ac = model_snap(&mut m, sc);
    let aj = model_snap(&mut rj, sj);
    let ab = model_snap(&mut rb, sb);
    assert!(snap_max_diff(&ac, &aj) <= 1e-12);
    assert!(snap_max_diff(&ac, &ab) <= 1e-12);
    assert_eq!(ac.iters, aj.iters);
}

fn build_shell_diaphragm() -> Session {
    let mut m = Session::new(3, 6).unwrap();
    for (i, c) in [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [1.0, 1.0, 0.0],
        [2.0, 1.0, 0.0],
    ]
    .into_iter()
    .enumerate()
    {
        m.add_node((i + 1) as i32, &c).unwrap();
    }
    let sec = feajs_api::ElasticMembranePlateSection::new(1500.0, 0.3, 0.1).unwrap();
    m.add_shell_mitc4([1, 2, 5, 4], sec.clone()).unwrap();
    m.add_shell_mitc4([2, 3, 6, 5], sec).unwrap();
    for tag in [1, 4] {
        m.fix_node(tag, &[0, 1, 2, 3, 4, 5]).unwrap();
    }
    m.rigid_diaphragm(3, 5, &[2, 3]).unwrap();
    let p = m.plain_pattern(); // Linear
    m.nodal_load(p, 6, vec![0.4, 0.2, -0.3, 0.0, 0.0, 0.05])
        .unwrap();
    m.nodal_load(p, 3, vec![0.0, 0.1, 0.0, 0.0, 0.0, 0.0])
        .unwrap();
    m
}

#[test]
fn m4_shell_diaphragm_plate_section_restore() {
    let mut m = build_shell_diaphragm();
    let _ = run_one_newton(&mut m);
    let json = m.to_json_string().unwrap();
    let parsed: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(parsed["elements"].as_array().unwrap().len(), 2);
    assert_eq!(parsed["elements"][0]["type"], "ShellMITC4");
    assert_eq!(
        parsed["elements"][0]["section"]["type"],
        "ElasticMembranePlateSection"
    );
    assert_eq!(parsed["diaphragms"].as_array().unwrap().len(), 1);
    assert_eq!(parsed["diaphragms"][0]["axis"], 2);
    assert_eq!(parsed["diaphragms"][0]["master"], 5);
    assert_eq!(parsed["diaphragms"][0]["slaves"], serde_json::json!([2, 3]));
    let mut rj = Session::from_json_str(&json).unwrap();
    let mut rb = Session::from_binary(&m.to_binary().unwrap()).unwrap();
    assert_eq!(rj.to_json_string().unwrap(), json);
    assert_eq!(rb.to_json_string().unwrap(), json);
    let sc = run_one_newton(&mut m);
    let sj = run_one_newton(&mut rj);
    let sb = run_one_newton(&mut rb);
    let ac = model_snap(&mut m, sc);
    let aj = model_snap(&mut rj, sj);
    let ab = model_snap(&mut rb, sb);
    let d = snap_max_diff(&ac, &aj).max(snap_max_diff(&ac, &ab));
    assert!(d <= 1e-12, "shell diaphragm continue diff {d:e}");
    assert_eq!(ac.iters, aj.iters);
}

#[test]
fn m4_brick_elastic_isotropic_eleload_restore() {
    let mut m = Session::new(3, 3).unwrap();
    for (i, c) in [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ]
    .into_iter()
    .enumerate()
    {
        m.add_node((i + 1) as i32, &c).unwrap();
    }
    for tag in 1..=4 {
        m.fix_node(tag, &[0, 1, 2]).unwrap();
    }
    let el = m
        .add_brick(
            [1, 2, 3, 4, 5, 6, 7, 8],
            Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap()),
        )
        .unwrap();
    let p = m.plain_pattern(); // Linear
    m.ele_load(
        p,
        el,
        EleLoad::SurfaceLoad {
            edge: 4,
            values: vec![1.0, 2.0, 3.0],
        },
    )
    .unwrap();
    let d = check_cycle(m, run_one_newton, "Brick+ElasticIsotropic");
    assert!(d <= 1e-12);
}

// ---------------------------------------------------------------------------
// 6. 全部 12 种内置单元 / 8 种内置材料 / 4 种时间序列
// ---------------------------------------------------------------------------

#[test]
fn all_builtin_elements_roundtrip_and_continue() {
    let mut results = Vec::new();

    // 1) Truss
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(1000.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    results.push(("Truss", check_cycle(m, run_two_newton, "Truss")));

    // 2) ElasticBeamColumn2D（pdelta + 质量）
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 2.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d_with_mass(1, 2, 0.1, 100.0, 0.01, true, 1.0, true)
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.5, -1.0, 0.1]).unwrap();
    results.push((
        "ElasticBeamColumn2D",
        check_cycle(m, run_two_newton, "ElasticBeamColumn2D"),
    ));

    // 3) ElasticBeamColumn3D（质量）
    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0, 2.0]).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.add_beam3d_with_mass(
        1,
        2,
        0.1,
        100.0,
        50.0,
        0.001,
        0.002,
        0.003,
        [0.0, 1.0, 0.0],
        1.0,
        true,
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.3, 0.2, -0.1, 0.05, -0.02, 0.01])
        .unwrap();
    results.push((
        "ElasticBeamColumn3D",
        check_cycle(m, run_two_newton, "ElasticBeamColumn3D"),
    ));

    // 4) DispBeamColumn2D（纤维截面）
    let sec = FiberSection2D::new(vec![
        (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
        (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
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
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.2, -0.1, 0.05]).unwrap();
    results.push((
        "DispBeamColumn2D",
        check_cycle(m, run_two_newton, "DispBeamColumn2D"),
    ));

    // 5) ForceBeamColumn2D
    let sec = FiberSection2D::new(vec![
        (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
        (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
    ])
    .unwrap();
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 3.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_force_beam2d(
        1,
        2,
        Box::new(sec),
        feajs_api::IntegrationRule::Lobatto { points: 3 },
        false,
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.2, -0.1, 0.05]).unwrap();
    results.push((
        "ForceBeamColumn2D",
        check_cycle(m, run_two_newton, "ForceBeamColumn2D"),
    ));

    // 6) ZeroLengthSection
    let sec = FiberSection2D::new(vec![
        (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
        (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
    ])
    .unwrap();
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_zero_length_section(1, 2, Box::new(sec)).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0, 0.5]).unwrap();
    results.push((
        "ZeroLengthSection",
        check_cycle(m, run_two_newton, "ZeroLengthSection"),
    ));

    // 7) FourNodeQuad
    let mut m = Session::new(2, 2).unwrap();
    for (i, c) in [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
        .into_iter()
        .enumerate()
    {
        m.add_node((i + 1) as i32, &c).unwrap();
    }
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.fix_node(4, &[0]).unwrap();
    m.add_four_node_quad(
        [1, 2, 3, 4],
        1.0,
        StressForm::PlaneStress,
        Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![1.0, 0.5]).unwrap();
    results.push((
        "FourNodeQuad",
        check_cycle(m, run_two_newton, "FourNodeQuad"),
    ));

    // 8) Tri31
    let mut m = Session::new(2, 2).unwrap();
    for (i, c) in [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]].into_iter().enumerate() {
        m.add_node((i + 1) as i32, &c).unwrap();
    }
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.fix_node(3, &[0]).unwrap();
    m.add_tri31(
        [1, 2, 3],
        1.0,
        StressForm::PlaneStrain,
        Box::new(ElasticIsotropic::new(1000.0, 0.25).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.0, 1.0]).unwrap();
    m.nodal_load(p, 3, vec![1.0, 0.0]).unwrap();
    results.push(("Tri31", check_cycle(m, run_two_newton, "Tri31")));

    // 9) SSPquad
    let mut m = Session::new(2, 2).unwrap();
    for (i, c) in [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
        .into_iter()
        .enumerate()
    {
        m.add_node((i + 1) as i32, &c).unwrap();
    }
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.fix_node(4, &[0]).unwrap();
    m.add_ssp_quad(
        [1, 2, 3, 4],
        1.0,
        StressForm::PlaneStress,
        Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![1.0, 0.5]).unwrap();
    results.push(("SSPquad", check_cycle(m, run_two_newton, "SSPquad")));

    // 10) Brick & 11) SSPbrick 共用节点/约束
    let cube = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ];
    for (name, ssp) in [("Brick", false), ("SSPbrick", true)] {
        let mut m = Session::new(3, 3).unwrap();
        for (i, c) in cube.into_iter().enumerate() {
            m.add_node((i + 1) as i32, &c).unwrap();
        }
        for tag in 1..=4 {
            m.fix_node(tag, &[0, 1, 2]).unwrap();
        }
        let mat = Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap());
        if ssp {
            m.add_ssp_brick([1, 2, 3, 4, 5, 6, 7, 8], mat).unwrap();
        } else {
            m.add_brick([1, 2, 3, 4, 5, 6, 7, 8], mat).unwrap();
        }
        let p = m.plain_pattern();
        m.nodal_load(p, 8, vec![1.0, -2.0, 0.5]).unwrap();
        results.push((name, check_cycle(m, run_two_newton, name)));
    }

    // 12) ShellMITC4（ElasticMembranePlateSection）
    let mut m = Session::new(3, 6).unwrap();
    for (i, c) in [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
    ]
    .into_iter()
    .enumerate()
    {
        m.add_node((i + 1) as i32, &c).unwrap();
    }
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.fix_node(4, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.add_shell_mitc4(
        [1, 2, 3, 4],
        feajs_api::ElasticMembranePlateSection::new(1000.0, 0.3, 0.2).unwrap(),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.1, 0.0, 0.2, 0.0, 0.0, 0.05])
        .unwrap();
    results.push(("ShellMITC4", check_cycle(m, run_two_newton, "ShellMITC4")));

    assert_eq!(results.len(), 12);
    for (name, d) in &results {
        assert!(*d <= 1e-12, "{name}: diff {d:e}");
    }
    eprintln!(
        "all element continuation max diff = {:.3e}",
        results.iter().map(|(_, d)| *d).fold(0.0, f64::max)
    );
}

#[test]
fn all_builtin_uniaxial_materials_roundtrip_and_continue() {
    let mats: Vec<(&str, Box<dyn UniaxialMaterial>, f64)> = vec![
        ("Elastic", Box::new(Elastic::new(1000.0).unwrap()), 12.0),
        (
            "ElasticPP",
            Box::new(ElasticPP::new(1000.0, 0.005, -0.01, 0.0).unwrap()),
            2.0,
        ),
        (
            "Steel01",
            Box::new(Steel01::new(10.0, 1000.0, 0.05).unwrap()),
            12.0,
        ),
        (
            "Steel02",
            Box::new(Steel02::new(10.0, 1000.0, 0.05, 15.0, 0.925, 0.15).unwrap()),
            12.0,
        ),
        (
            "Concrete01",
            Box::new(Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap()),
            -1.5,
        ),
        (
            "Concrete02",
            Box::new(Concrete02::new(-4.0, -0.002, -0.5, -0.02, 0.1, 0.4, 200.0).unwrap()),
            -1.5,
        ),
        (
            "Concrete04",
            Box::new(Concrete04::new(-4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.5).unwrap()),
            -1.0,
        ),
        (
            "BoucWen",
            Box::new(BoucWen::new(0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.02, 0.01, 0.01).unwrap()),
            1.0,
        ),
    ];
    let mut dmax = 0.0f64;
    for (name, mat, load) in mats {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[1.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1]).unwrap();
        m.fix_node(2, &[1]).unwrap();
        m.add_truss(1, 2, 1.0, mat).unwrap();
        let p = m.plain_pattern(); // Linear：第 2 步荷载翻倍，继续进入非线性
        m.nodal_load(p, 2, vec![load, 0.0]).unwrap();
        let json = m.to_json_string().unwrap();
        assert!(
            json.contains(&format!("\"type\": \"{name}\"")),
            "{name}: type in JSON"
        );
        let d = check_cycle(m, run_one_newton, name);
        assert!(d <= 1e-12, "{name}: continue diff {d:e}");
        dmax = dmax.max(d);
    }
    eprintln!("all materials continuation max diff = {dmax:e}");
}

#[test]
fn all_time_series_variants_roundtrip() {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p_const = m.plain_pattern_with(Box::new(Constant::new(2.0)));
    m.nodal_load(p_const, 2, vec![1.0, 0.0]).unwrap();
    let p_path = m.plain_pattern_with(Box::new(
        Path::new(0.5, vec![1.0, 2.0, 4.0], 1.0, 0.0, true).unwrap(),
    ));
    m.nodal_load(p_path, 2, vec![0.5, 0.0]).unwrap();
    let p_trig = m.plain_pattern_with(Box::new(Trig::new(0.0, 2.0, 1.0, 2.0, 0.25, 0.0).unwrap()));
    m.nodal_load(p_trig, 2, vec![0.25, 0.0]).unwrap();
    let p_lin = m.plain_pattern();
    m.nodal_load(p_lin, 2, vec![0.1, 0.0]).unwrap();
    let _ = run_one_newton(&mut m);

    let json = m.to_json_string().unwrap();
    for ty in ["Constant", "Path", "Trig", "Linear"] {
        assert!(
            json.contains(&format!("\"type\": \"{ty}\"")),
            "missing {ty}"
        );
    }
    let mut rj = Session::from_json_str(&json).unwrap();
    let mut rb = Session::from_binary(&m.to_binary().unwrap()).unwrap();
    assert_eq!(rj.to_json_string().unwrap(), json);
    assert_eq!(rb.to_json_string().unwrap(), json);
    let sc = run_one_newton(&mut m);
    let sj = run_one_newton(&mut rj);
    let sb = run_one_newton(&mut rb);
    let ac = model_snap(&mut m, sc);
    let aj = model_snap(&mut rj, sj);
    let ab = model_snap(&mut rb, sb);
    assert!(snap_max_diff(&ac, &aj) <= 1e-12);
    assert!(snap_max_diff(&ac, &ab) <= 1e-12);
}

// ---------------------------------------------------------------------------
// 7. 边界：空模型 / 单节点 / 文件便捷方法
// ---------------------------------------------------------------------------

#[test]
fn empty_and_single_node_models_roundtrip() {
    let empty = Session::new(2, 2).unwrap();
    let json = empty.to_json_string().unwrap();
    let parsed: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(parsed["version"], 1);
    assert_eq!(parsed["nodes"].as_array().unwrap().len(), 0);
    assert_eq!(parsed["elements"].as_array().unwrap().len(), 0);
    assert_eq!(parsed["patterns"].as_array().unwrap().len(), 0);
    let r = Session::from_json_str(&json).unwrap();
    assert_eq!(r.to_json_string().unwrap(), json);
    let bin = empty.to_binary().unwrap();
    assert_eq!(&bin[..8], b"FEAJSNAP");
    let rb = Session::from_binary(&bin).unwrap();
    assert_eq!(rb.to_binary().unwrap(), bin);

    let mut one = Session::new(3, 6).unwrap();
    one.add_node(7, &[1.5, -2.5, 3.5]).unwrap();
    one.fix_node(7, &[0, 2, 5]).unwrap();
    one.set_node_mass(7, &[1.0, 2.0, 3.0, 0.1, 0.2, 0.3])
        .unwrap();
    one.set_time(0.75).unwrap();
    let json = one.to_json_string().unwrap();
    let r = Session::from_json_str(&json).unwrap();
    assert_eq!(r.to_json_string().unwrap(), json);
    assert_eq!(r.to_binary().unwrap(), one.to_binary().unwrap());
    let rb = Session::from_binary(&one.to_binary().unwrap()).unwrap();
    assert_eq!(rb.to_json_string().unwrap(), json);
    let n = rb.domain.node(7).unwrap();
    assert_eq!(n.coords, vec![1.5, -2.5, 3.5]);
    assert_eq!(n.fixed, vec![true, false, true, false, false, true]);
    assert_eq!(n.mass, vec![1.0, 2.0, 3.0, 0.1, 0.2, 0.3]);
    assert_eq!(rb.time, 0.75);
}

#[test]
fn save_binary_load_binary_files_and_errors() {
    let s = build_sdof([0.1, 0.0, 0.0, 0.0]);
    let mut path = std::env::temp_dir();
    path.push(format!("feajs_m6_5_snapshot_{}.bin", std::process::id()));
    let _ = std::fs::remove_file(&path);
    s.save_binary(&path).unwrap();
    let bytes = std::fs::read(&path).unwrap();
    assert_eq!(&bytes[..8], b"FEAJSNAP");
    let loaded = Session::load_binary(&path).unwrap();
    assert_eq!(loaded.to_binary().unwrap(), s.to_binary().unwrap());
    assert_eq!(
        loaded.to_json_string().unwrap(),
        s.to_json_string().unwrap()
    );
    std::fs::remove_file(&path).unwrap();

    let missing = path.join("definitely_missing.bin");
    let e = Session::load_binary(&missing).err().unwrap();
    assert_eq!(e.code(), "io");
    assert!(e.to_string().contains("load_binary"), "{e}");

    // 目录路径写入失败 → io
    let e = s.save_binary(std::env::temp_dir()).unwrap_err();
    assert_eq!(e.code(), "io");
    assert!(e.to_string().contains("save_binary"), "{e}");
}

#[test]
fn time_series_trait_object_snapshot_is_available() {
    // 4 种内置序列的 snapshot 直接可读（`TimeSeries` trait 默认实现拒绝自定义序列）。
    let series: Vec<Box<dyn TimeSeries>> = vec![
        Box::new(feajs_api::Linear::new(2.0)),
        Box::new(Constant::new(3.0)),
        Box::new(Path::new(0.5, vec![1.0, 2.0], 1.0, 0.0, false).unwrap()),
        Box::new(Trig::new(0.0, 2.0, 1.0, 2.0, 0.25, 0.0).unwrap()),
    ];
    let names: Vec<&str> = series
        .iter()
        .map(|ts| ts.snapshot().unwrap().req_str("type").unwrap().to_string())
        .map(|s| Box::leak(s.into_boxed_str()) as &str)
        .collect();
    assert_eq!(names, vec!["Linear", "Constant", "Path", "Trig"]);
}

// ---------------------------------------------------------------------------
// 8. 审查修订回归（B1 / M1 / m1 / m3 / n1）
// ---------------------------------------------------------------------------

use serde_json::{json, Value};

fn mutate_json(m: &Session, f: impl FnOnce(&mut Value)) -> Value {
    let mut v: Value = serde_json::from_str(&m.to_json_string().unwrap()).unwrap();
    f(&mut v);
    v
}

/// 变异后的快照必须在 `fromJSON` 阶段失败（不是续算 trap）：错误码 `code`，消息含全部 needles。
fn mutate_and_reject(
    m: &Session,
    code: &str,
    needles: &[&str],
    f: impl FnOnce(&mut Value),
) -> FeaError {
    let v = mutate_json(m, f);
    let text = serde_json::to_string(&v).unwrap();
    let e = Session::from_json_str(&text).err().unwrap_or_else(|| {
        panic!("fromJSON unexpectedly accepted malformed snapshot (needles {needles:?})")
    });
    assert_eq!(e.code(), code, "unexpected error: {e}");
    for n in needles {
        assert!(
            e.to_string().contains(n),
            "error {e:?} should contain {n:?} (needles {needles:?})"
        );
    }
    e
}

/// 构建 8 类受影响单元之一的已求解（1 步）模型。
fn build_element_case(kind: &str) -> Session {
    let mut m = match kind {
        "FourNodeQuad" | "SSPquad" => {
            let mut m = Session::new(2, 2).unwrap();
            for (i, c) in [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
                .into_iter()
                .enumerate()
            {
                m.add_node((i + 1) as i32, &c).unwrap();
            }
            m.fix_node(1, &[0, 1]).unwrap();
            m.fix_node(2, &[1]).unwrap();
            m.fix_node(4, &[0]).unwrap();
            let mat = Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap());
            if kind == "FourNodeQuad" {
                m.add_four_node_quad([1, 2, 3, 4], 1.0, StressForm::PlaneStress, mat)
                    .unwrap();
            } else {
                m.add_ssp_quad([1, 2, 3, 4], 1.0, StressForm::PlaneStress, mat)
                    .unwrap();
            }
            let p = m.plain_pattern();
            m.nodal_load(p, 3, vec![1.0, 0.5]).unwrap();
            m
        }
        "Tri31" => {
            let mut m = Session::new(2, 2).unwrap();
            for (i, c) in [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]].into_iter().enumerate() {
                m.add_node((i + 1) as i32, &c).unwrap();
            }
            m.fix_node(1, &[0, 1]).unwrap();
            m.fix_node(2, &[1]).unwrap();
            m.fix_node(3, &[0]).unwrap();
            m.add_tri31(
                [1, 2, 3],
                1.0,
                StressForm::PlaneStrain,
                Box::new(ElasticIsotropic::new(1000.0, 0.25).unwrap()),
            )
            .unwrap();
            let p = m.plain_pattern();
            m.nodal_load(p, 2, vec![0.0, 1.0]).unwrap();
            m.nodal_load(p, 3, vec![1.0, 0.0]).unwrap();
            m
        }
        "Brick" | "SSPbrick" => {
            let cube = [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 1.0],
                [1.0, 1.0, 1.0],
                [0.0, 1.0, 1.0],
            ];
            let mut m = Session::new(3, 3).unwrap();
            for (i, c) in cube.into_iter().enumerate() {
                m.add_node((i + 1) as i32, &c).unwrap();
            }
            for tag in 1..=4 {
                m.fix_node(tag, &[0, 1, 2]).unwrap();
            }
            let mat = Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap());
            if kind == "Brick" {
                m.add_brick([1, 2, 3, 4, 5, 6, 7, 8], mat).unwrap();
            } else {
                m.add_ssp_brick([1, 2, 3, 4, 5, 6, 7, 8], mat).unwrap();
            }
            let p = m.plain_pattern();
            m.nodal_load(p, 8, vec![1.0, -2.0, 0.5]).unwrap();
            m
        }
        "ShellMITC4" => {
            let mut m = Session::new(3, 6).unwrap();
            for (i, c) in [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ]
            .into_iter()
            .enumerate()
            {
                m.add_node((i + 1) as i32, &c).unwrap();
            }
            m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
            m.fix_node(4, &[0, 1, 2, 3, 4, 5]).unwrap();
            m.add_shell_mitc4(
                [1, 2, 3, 4],
                feajs_api::ElasticMembranePlateSection::new(1000.0, 0.3, 0.2).unwrap(),
            )
            .unwrap();
            let p = m.plain_pattern();
            m.nodal_load(p, 2, vec![0.1, 0.0, 0.2, 0.0, 0.0, 0.05])
                .unwrap();
            m
        }
        "DispBeamColumn2D" | "ForceBeamColumn2D" => {
            let sec = FiberSection2D::new(vec![
                (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
                (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
            ])
            .unwrap();
            let mut m = Session::new(2, 3).unwrap();
            m.add_node(1, &[0.0, 0.0]).unwrap();
            m.add_node(2, &[0.0, 3.0]).unwrap();
            m.fix_node(1, &[0, 1, 2]).unwrap();
            if kind == "DispBeamColumn2D" {
                m.add_disp_beam2d(
                    1,
                    2,
                    Box::new(sec),
                    feajs_api::IntegrationRule::Legendre { points: 3 },
                )
                .unwrap();
            } else {
                m.add_force_beam2d(
                    1,
                    2,
                    Box::new(sec),
                    feajs_api::IntegrationRule::Lobatto { points: 3 },
                    false,
                )
                .unwrap();
            }
            let p = m.plain_pattern();
            m.nodal_load(p, 2, vec![0.2, -0.1, 0.05]).unwrap();
            m
        }
        other => panic!("unknown element case {other}"),
    };
    let _ = run_one_newton(&mut m);
    m
}

#[test]
fn malformed_state_snapshots_are_rejected_at_from_json() {
    // 8 种受影响单元：state.* 变长/定长数组空或短一位 → fromJSON 阶段直接 badArgs
    type JsonMut = Box<dyn Fn(&mut Value)>;
    let cases: Vec<(&str, JsonMut)> = vec![
        (
            "FourNodeQuad",
            Box::new(|v| v["elements"][0]["state"]["strain"] = json!([])),
        ),
        (
            "FourNodeQuad",
            Box::new(|v| {
                v["elements"][0]["state"]["resisting"]
                    .as_array_mut()
                    .unwrap()
                    .pop();
            }),
        ),
        (
            "Tri31",
            Box::new(|v| v["elements"][0]["state"]["resisting"] = json!([])),
        ),
        (
            "SSPquad",
            Box::new(|v| v["elements"][0]["state"]["cResisting"] = json!([])),
        ),
        (
            "Brick",
            Box::new(|v| v["elements"][0]["state"]["stress"] = json!([])),
        ),
        (
            "SSPbrick",
            Box::new(|v| v["elements"][0]["state"]["cStrain"] = json!([])),
        ),
        (
            "ShellMITC4",
            Box::new(|v| v["elements"][0]["state"]["resisting"] = json!([])),
        ),
        (
            "DispBeamColumn2D",
            Box::new(|v| v["elements"][0]["state"]["points"] = json!([])),
        ),
        (
            "DispBeamColumn2D",
            Box::new(|v| v["elements"][0]["state"]["sectionDeformations"] = json!([])),
        ),
        (
            "ForceBeamColumn2D",
            Box::new(|v| v["elements"][0]["state"]["sectionForces"] = json!([])),
        ),
        (
            "ForceBeamColumn2D",
            Box::new(|v| {
                v["elements"][0]["state"]["cSectionDeformations"]
                    .as_array_mut()
                    .unwrap()
                    .pop();
            }),
        ),
    ];
    for (kind, f) in cases {
        let m = build_element_case(kind);
        mutate_and_reject(&m, "badArgs", &["elements[0]", kind, "expected"], f);
    }
    // 精确长度/字段名（四节点四边形：4 GP × 3 分量 = 12）
    let quad = build_element_case("FourNodeQuad");
    mutate_and_reject(
        &quad,
        "badArgs",
        &["FourNodeQuad strain", "expected 12 entries, got 0"],
        |v| v["elements"][0]["state"]["strain"] = json!([]),
    );
    // 空数组/短一位不仅在 fromJSON 失败，且失败模型不可用于续算（无 trap 路径）
    let bad = mutate_json(&quad, |v| {
        v["elements"][0]["state"]["strain"] = json!([]);
    });
    assert!(
        Session::from_json_str(&serde_json::to_string(&bad).unwrap()).is_err(),
        "fromJSON itself must fail"
    );
}

/// 二进制快照同样在 `from_binary`/`loadBinary` 重建阶段应用同一校验（不只是 JSON 路径）。
#[test]
fn malformed_binary_state_is_rejected_at_load_binary() {
    let quad = build_element_case("FourNodeQuad");
    let bin = quad.to_binary().unwrap();
    let (header, mut records) = feajs_io::decode_snapshot(&bin).unwrap();
    let mut mutated = false;
    for rec in records.iter_mut() {
        if rec.type_name == "FourNodeQuad" {
            if let feajs_api::StateValue::Obj(pairs) = &mut rec.state {
                if let Some((_, feajs_api::StateValue::Obj(st))) =
                    pairs.iter_mut().find(|(k, _)| k == "state")
                {
                    if let Some((_, v)) = st.iter_mut().find(|(k, _)| k == "strain") {
                        *v = feajs_api::StateValue::Arr(Vec::new());
                        mutated = true;
                    }
                }
            }
        }
    }
    assert!(
        mutated,
        "FourNodeQuad strain field present in binary payload"
    );
    let bad = feajs_io::encode_snapshot(&header, &records).unwrap();
    let e = Session::from_binary(&bad)
        .err()
        .expect("from_binary must reject malformed state payload");
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("FourNodeQuad strain"), "{e}");

    // Session 记录的 rayleighK0 越界 → from_binary badArgs（同一校验路径）
    let mut t = build_sdof([0.1, 0.02, 0.01, 0.005]);
    let _ = trans_step(
        &mut t,
        0.1,
        TransientIntegrator::Newmark(Newmark::default()),
        newton(),
    );
    let bin = t.to_binary().unwrap();
    let (header, mut records) = feajs_io::decode_snapshot(&bin).unwrap();
    let mut mutated = false;
    for rec in records.iter_mut() {
        if rec.type_name == "Session" {
            if let feajs_api::StateValue::Obj(pairs) = &mut rec.state {
                if let Some((_, v)) = pairs.iter_mut().find(|(k, _)| k == "rayleighK0") {
                    *v = feajs_api::StateValue::Arr(vec![feajs_api::StateValue::Arr(vec![
                        feajs_api::StateValue::int(999),
                        feajs_api::StateValue::int(999),
                        feajs_api::StateValue::num(1.0),
                    ])]);
                    mutated = true;
                }
            }
        }
    }
    assert!(mutated, "Session rayleighK0 present in binary payload");
    let bad = feajs_io::encode_snapshot(&header, &records).unwrap();
    let e = Session::from_binary(&bad)
        .err()
        .expect("from_binary must reject out-of-bounds rayleighK0");
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("rayleighK0"), "{e}");
    assert!(e.to_string().contains("out of bounds"), "{e}");
}

#[test]
fn rayleigh_cache_bounds_and_trbdf2_history_are_validated_on_restore() {
    // Newmark + Rayleigh：K0/Kc 缓存稀疏索引以 ndof 为上界
    let integ = TransientIntegrator::Newmark(Newmark::default());
    let mut m = build_sdof([0.1, 0.02, 0.01, 0.005]);
    let _ = trans_step(&mut m, 0.1, integ, newton());
    assert!(m.rayleigh_k0.is_some());
    // kc 在成功步后置 None（下一步前按最新状态重装配）；直接注入缓存以验证恢复边界
    m.rayleigh_kc = Some(vec![(0, 0, 1.0)]);
    mutate_and_reject(
        &m,
        "badArgs",
        &["rayleighK0", "out of bounds", "ndof"],
        |v| v["rayleighK0"] = json!([[999, 999, 1.0]]),
    );
    mutate_and_reject(&m, "badArgs", &["rayleighKc", "out of bounds"], |v| {
        v["rayleighKc"] = json!([[0, 999, 1.0]])
    });
    mutate_and_reject(&m, "badArgs", &["rayleighK0", "duplicate"], |v| {
        v["rayleighK0"] = json!([[0, 0, 1.0], [0, 0, 2.0]])
    });
    mutate_and_reject(&m, "badArgs", &["rayleighK0"], |v| {
        v["rayleighK0"] = json!([[-1, 0, 1.0]])
    });
    mutate_and_reject(&m, "badArgs", &["rayleighK0", "triplet"], |v| {
        v["rayleighK0"] = json!([[0, 0]])
    });

    // TRBDF2：prevU/prevV 长度与奇偶/valid 组合
    let ti = TransientIntegrator::Trbdf2(Trbdf2);
    let mut t = build_sdof([0.0; 4]);
    for _ in 0..2 {
        let _ = trans_step(&mut t, 0.1, ti, newton());
    }
    assert!(t.trbdf2.valid);
    let tv = mutate_json(&t, |_| {});
    assert_eq!(tv["trbdf2"]["valid"], true);
    assert!(tv["trbdf2"]["prevU"].as_array().unwrap().len() == 4);
    mutate_and_reject(&t, "badArgs", &["trbdf2", "prevU", "requires"], |v| {
        v["trbdf2"]["parity"] = json!(1);
        v["trbdf2"]["prevU"] = json!([]);
        v["trbdf2"]["prevV"] = json!([]);
    });
    mutate_and_reject(&t, "badArgs", &["trbdf2", "length mismatch"], |v| {
        v["trbdf2"]["prevU"].as_array_mut().unwrap().pop();
    });
    mutate_and_reject(
        &t,
        "badArgs",
        &["trbdf2", "must have 4 entries (ndof)"],
        |v| {
            v["trbdf2"]["prevU"].as_array_mut().unwrap().pop();
            v["trbdf2"]["prevV"].as_array_mut().unwrap().pop();
        },
    );
    mutate_and_reject(&t, "badArgs", &["trbdf2", "valid=false"], |v| {
        v["trbdf2"]["valid"] = json!(false);
    });
    mutate_and_reject(&t, "badArgs", &["trbdf2", "parity"], |v| {
        v["trbdf2"]["parity"] = json!(2);
    });
}

#[test]
fn node_and_pattern_state_validation_on_restore() {
    let s = tiny_truss();
    mutate_and_reject(&s, "badArgs", &["nodes[1]", "disp", "expected 2"], |v| {
        v["nodes"][1]["disp"].as_array_mut().unwrap().pop();
    });
    mutate_and_reject(&s, "badArgs", &["nodes[0]", "coords", "expected 2"], |v| {
        v["nodes"][0]["coords"].as_array_mut().unwrap().pop();
    });
    mutate_and_reject(&s, "badArgs", &["nodes[1]", "fixed", "expected 2"], |v| {
        v["nodes"][1]["fixed"].as_array_mut().unwrap().pop();
    });
    mutate_and_reject(&s, "badArgs", &["nodes[1]", "vel", "expected 2"], |v| {
        v["nodes"][1]["vel"].as_array_mut().unwrap().pop();
    });
    mutate_and_reject(
        &s,
        "badArgs",
        &["patterns[0]", "values", "expected 2"],
        |v| {
            v["patterns"][0]["loads"][0]["values"]
                .as_array_mut()
                .unwrap()
                .pop();
        },
    );
    // 荷载引用不存在的节点 → fromJSON 阶段 notFound
    mutate_and_reject(&s, "notFound", &["node", "999"], |v| {
        v["patterns"][0]["loads"][0]["node"] = json!(999);
    });
}

#[test]
fn fiber_section_integration_point_parameters_are_verified_on_restore() {
    for kind in ["DispBeamColumn2D", "ForceBeamColumn2D"] {
        let m = build_element_case(kind);
        let json = m.to_json_string().unwrap();
        let parsed: Value = serde_json::from_str(&json).unwrap();
        assert_eq!(
            parsed["elements"][0]["sections"].as_array().unwrap().len(),
            3,
            "{kind}: 3 integration points"
        );

        // 未修改快照：逐字节往返一致、继续求解与连续路径一致
        let mut r = Session::from_json_str(&json).unwrap();
        assert_eq!(r.to_json_string().unwrap(), json, "{kind}: exact roundtrip");
        let mut cont = build_element_case(kind);
        let sc = run_one_newton(&mut cont);
        let sr = run_one_newton(&mut r);
        let ac = model_snap(&mut cont, sc);
        let ar = model_snap(&mut r, sr);
        let d = snap_max_diff(&ac, &ar);
        assert!(d <= 1e-12, "{kind}: continue diff {d:e}");
        assert_eq!(ac.iters, ar.iters, "{kind}: iterations differ");

        // 后续积分点几何/材料参数被篡改 → fromJSON 必须拒绝（不得静默丢弃）
        let prefix = format!("{kind} snapshot sections[1]");
        mutate_and_reject(&m, "badArgs", &[&prefix, "fibers[0].yRel"], |v| {
            v["elements"][0]["sections"][1]["fibers"][0]["yRel"] = json!(0.75)
        });
        mutate_and_reject(&m, "badArgs", &[&prefix, "fibers[0].area"], |v| {
            v["elements"][0]["sections"][1]["fibers"][0]["area"] = json!(2.5)
        });
        mutate_and_reject(&m, "badArgs", &[&prefix, "fibers[0].material.E"], |v| {
            v["elements"][0]["sections"][1]["fibers"][0]["material"]["E"] = json!(2000.0)
        });
        mutate_and_reject(&m, "badArgs", &[&prefix, "length"], |v| {
            v["elements"][0]["sections"][1]["fibers"]
                .as_array_mut()
                .unwrap()
                .pop();
        });
        // 状态不同是允许的（仅参数必须与原型一致）
        let with_state = mutate_json(&m, |v| {
            v["elements"][0]["sections"][1]["fibers"][0]["material"]["state"]["commitStrain"] =
                json!(0.001234);
        });
        let rs = Session::from_json_str(&serde_json::to_string(&with_state).unwrap()).unwrap();
        let out: Value = serde_json::from_str(&rs.to_json_string().unwrap()).unwrap();
        assert_eq!(
            out["elements"][0]["sections"][1]["fibers"][0]["material"]["state"]["commitStrain"],
            json!(0.001234),
            "{kind}: later section state restored independently"
        );
    }
}

#[test]
fn steel02_direction_state_must_be_enum_value() {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(
        1,
        2,
        1.0,
        Box::new(Steel02::new(10.0, 1000.0, 0.05, 15.0, 0.925, 0.15).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![2.0, 0.0]).unwrap();
    let _ = run_one_newton(&mut m);
    let json = m.to_json_string().unwrap();
    assert_eq!(
        Session::from_json_str(&json)
            .unwrap()
            .to_json_string()
            .unwrap(),
        json,
        "valid Steel02 snapshot roundtrip"
    );
    for bad in [257i64, -2, 2, 128, -129] {
        mutate_and_reject(
            &m,
            "badArgs",
            &[
                "Steel02",
                "commit",
                "dir must be -1, 0 or 1",
                &bad.to_string(),
            ],
            |v| v["elements"][0]["material"]["state"]["commit"]["dir"] = json!(bad),
        );
        mutate_and_reject(
            &m,
            "badArgs",
            &[
                "Steel02",
                "trial",
                "dir must be -1, 0 or 1",
                &bad.to_string(),
            ],
            |v| v["elements"][0]["material"]["state"]["trial"]["dir"] = json!(bad),
        );
    }
    mutate_and_reject(&m, "badArgs", &["Steel02", "dir"], |v| {
        v["elements"][0]["material"]["state"]["trial"]["dir"] = json!(1.5)
    });
}

#[test]
fn unknown_json_fields_are_rejected_with_paths() {
    let s = tiny_truss();
    mutate_and_reject(&s, "badArgs", &["model snapshot", "extra"], |v| {
        v["extra"] = json!(1);
    });
    mutate_and_reject(&s, "badArgs", &["nodes[0] (tag 1)", "extraNested"], |v| {
        v["nodes"][0]["extraNested"] = json!(true);
    });
    mutate_and_reject(&s, "badArgs", &["elements[0]", "extraEl"], |v| {
        v["elements"][0]["extraEl"] = json!(1);
    });
    mutate_and_reject(&s, "badArgs", &["elements[0]", "extraState"], |v| {
        v["elements"][0]["state"]["extraState"] = json!(1);
    });
    mutate_and_reject(&s, "badArgs", &["extraMat"], |v| {
        v["elements"][0]["material"]["extraMat"] = json!(1);
    });
    // 材料嵌套 state（Steel02: state.trial）未知键
    let mut sm = Session::new(2, 2).unwrap();
    sm.add_node(1, &[0.0, 0.0]).unwrap();
    sm.add_node(2, &[1.0, 0.0]).unwrap();
    sm.fix_node(1, &[0, 1]).unwrap();
    sm.fix_node(2, &[1]).unwrap();
    sm.add_truss(
        1,
        2,
        1.0,
        Box::new(Steel02::new(10.0, 1000.0, 0.05, 15.0, 0.925, 0.15).unwrap()),
    )
    .unwrap();
    let sp = sm.plain_pattern();
    sm.nodal_load(sp, 2, vec![1.0, 0.0]).unwrap();
    let _ = run_one_newton(&mut sm);
    mutate_and_reject(&sm, "badArgs", &["extraTrial"], |v| {
        v["elements"][0]["material"]["state"]["trial"]["extraTrial"] = json!(1);
    });
    mutate_and_reject(&s, "badArgs", &["patterns[0]", "extraPat"], |v| {
        v["patterns"][0]["extraPat"] = json!(1);
    });
    mutate_and_reject(&s, "badArgs", &["extraSeries"], |v| {
        v["patterns"][0]["series"]["extraSeries"] = json!(1);
    });
    mutate_and_reject(&s, "badArgs", &["extraLoad"], |v| {
        v["patterns"][0]["loads"][0]["extraLoad"] = json!(1);
    });
    mutate_and_reject(&s, "badArgs", &["extraRay"], |v| {
        v["rayleigh"]["extraRay"] = json!(1);
    });
    mutate_and_reject(&s, "badArgs", &["extraTrb"], |v| {
        v["trbdf2"]["extraTrb"] = json!(1);
    });
    // 纤维 / 截面 / 壳截面
    let beam = build_element_case("DispBeamColumn2D");
    mutate_and_reject(&beam, "badArgs", &["extraFiber"], |v| {
        v["elements"][0]["sections"][0]["fibers"][0]["extraFiber"] = json!(1);
    });
    mutate_and_reject(&beam, "badArgs", &["extraSec"], |v| {
        v["elements"][0]["sections"][0]["extraSec"] = json!(1);
    });
    let sh = build_element_case("ShellMITC4");
    mutate_and_reject(&sh, "badArgs", &["extraPlate"], |v| {
        v["elements"][0]["section"]["extraPlate"] = json!(1);
    });
    // 合法旧快照（无未知字段）仍通过
    assert_eq!(
        Session::from_json_str(&s.to_json_string().unwrap())
            .unwrap()
            .to_json_string()
            .unwrap(),
        s.to_json_string().unwrap()
    );
}
