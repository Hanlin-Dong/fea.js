// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-03 · `BoucWen` 与 `Concrete04` 单轴材料测试：
//! OpenSees 3.8 golden 对拍（应力/切线）、registry/Params 默认值与错误、M6.5
//! 状态序列化（JSON + 二进制快照恢复续算与连续路径一致）。
//!
//! golden：`tests/golden/M7_materials_boucwen.json` / `M7_materials_concrete04.json`
//! （由 `oracle/cases/M7_materials_*.py` 经 `oracle/gen.py` 生成，OpenSeesPy 3.8.0）。

use feajs_api::{Algorithm, Integrator, Params, Registry, Session, UNIAXIAL_TYPE_NAMES};
use feajs_core::{StateValue, UniaxialMaterial};
use feajs_materials::{builtin_registry, BoucWen, Concrete04};
use feajs_numerics::SolverKind;

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-10,
        max_iter: 40,
    }
}

fn params_from_json(v: &serde_json::Value) -> Params {
    let mut p = Params::new();
    for (k, val) in v.as_object().expect("params object") {
        p.insert(k.clone(), val.as_f64().expect("param number"));
    }
    p
}

fn create_from_golden(
    r: &Registry,
    kind: &str,
    params: &serde_json::Value,
) -> Box<dyn UniaxialMaterial> {
    r.create_uniaxial(kind, &params_from_json(params))
        .unwrap_or_else(|e| panic!("{kind}: create failed: {e}"))
}

fn check_protocols(
    file: &str,
    kind: &str,
    construct: impl Fn(&Registry, &serde_json::Value) -> Box<dyn UniaxialMaterial>,
) -> (f64, f64, usize) {
    let path = format!(
        "{}{}",
        concat!(env!("CARGO_MANIFEST_DIR"), "/../../tests/golden/"),
        file
    );
    let raw = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("read {path}: {e}"));
    let g: serde_json::Value = serde_json::from_str(&raw).expect("golden json");
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let protocols = g["values"]["protocols"].as_array().expect("protocols");
    let r = builtin_registry();
    let mut max_abs_s = 0.0f64;
    let mut max_abs_t = 0.0f64;
    let mut total_pts = 0usize;
    for proto in protocols {
        let name = proto["name"].as_str().unwrap();
        let mut m = construct(&r, &proto["params"]);
        let pts = proto["points"].as_array().unwrap();
        for (i, pt) in pts.iter().enumerate() {
            let e = pt[0].as_f64().unwrap();
            let sw = pt[1].as_f64().unwrap();
            let tw = pt[2].as_f64().unwrap();
            m.set_trial_strain(e, 0.0).unwrap();
            let s = m.stress();
            let t = m.tangent();
            let ds = (s - sw).abs();
            let dt = (t - tw).abs();
            max_abs_s = max_abs_s.max(ds);
            max_abs_t = max_abs_t.max(dt);
            assert!(
                ds <= atol + rtol * sw.abs().max(s.abs()),
                "{kind}/{name} pt {i} (eps={e}): stress {s} vs {sw} (|d|={ds:e})"
            );
            assert!(
                dt <= atol + rtol * tw.abs().max(t.abs()),
                "{kind}/{name} pt {i} (eps={e}): tangent {t} vs {tw} (|d|={dt:e})"
            );
            m.commit_state().unwrap();
            total_pts += 1;
        }
    }
    eprintln!(
        "{kind} golden: {} protocols / {} points, max|dsigma|={max_abs_s:.3e}, max|dtan|={max_abs_t:.3e}",
        protocols.len(),
        total_pts
    );
    (max_abs_s, max_abs_t, total_pts)
}

#[test]
fn boucwen_golden_matches_opensees() {
    let (ms, mt, n) = check_protocols("M7_materials_boucwen.json", "BoucWen", |r, p| {
        create_from_golden(r, "BoucWen", p)
    });
    assert_eq!(n, 28 + 16 + 21 + 17 + 12 + 7 + 7 + 6);
    assert!(ms <= 1e-10, "boucwen golden max stress diff {ms:e}");
    assert!(mt <= 1e-9, "boucwen golden max tangent diff {mt:e}");
}

#[test]
fn concrete04_golden_matches_opensees() {
    let (ms, mt, n) = check_protocols("M7_materials_concrete04.json", "Concrete04", |r, p| {
        create_from_golden(r, "Concrete04", p)
    });
    assert_eq!(n, 42 + 16 + 7 + 13 + 17 + 9 + 13 + 10 + 11);
    assert!(ms <= 1e-10, "concrete04 golden max stress diff {ms:e}");
    assert!(mt <= 1e-9, "concrete04 golden max tangent diff {mt:e}");
}

#[test]
fn review_regressions_prepeak_ao_initial_tangent_and_multiroot() {
    // M1：Concrete04 峰前早期卸载被 Ec0 截断（OpenSees 实测 σ=-1.2, E_t=4000）
    let mut c = Concrete04::new(-4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.5).unwrap();
    for e in [-0.001, -0.0005] {
        c.set_trial_strain(e, 0.0).unwrap();
        c.commit_state().unwrap();
    }
    assert!((c.stress() - -1.2).abs() < 1e-12, "got {}", c.stress());
    assert_eq!(c.tangent(), 4000.0);

    // M3：BoucWen Ao≠1 的 initial_tangent / 初始 tangent / setStrain(0) / revert_to_start / commit
    let mut b = BoucWen::new(0.0, 1000.0, 1.0, 0.5, 0.5, 0.01, 0.0, 0.0, 0.0).unwrap();
    assert_eq!(b.initial_tangent(), 10.0);
    assert_eq!(b.tangent(), 10.0);
    b.commit_state().unwrap();
    assert_eq!(b.tangent(), 10.0);
    b.set_trial_strain(0.0, 0.0).unwrap();
    assert_eq!(b.tangent(), 1000.0);
    b.commit_state().unwrap();
    b.set_trial_strain(0.001, 0.0).unwrap();
    assert!((b.stress() - 0.00999000999000999).abs() < 1e-12);
    assert!((b.tangent() - 9.980029960049942).abs() < 1e-9);
    b.commit_state().unwrap();
    b.revert_to_start().unwrap();
    assert_eq!(b.tangent(), 10.0);
    assert_eq!(b.initial_tangent(), 10.0);
    let mut b2 = BoucWen::new(0.0, 1000.0, 1.0, 0.5, 0.5, 2.0, 0.0, 0.0, 0.0).unwrap();
    assert_eq!(b2.initial_tangent(), 2000.0);
    assert_eq!(b2.tangent(), 2000.0);
    b2.set_trial_strain(0.0, 0.0).unwrap();
    assert_eq!(b2.tangent(), 1000.0);
    b2.revert_to_start().unwrap();
    assert_eq!(b2.tangent(), 2000.0);

    // M2：n=10 多根路径（固定初值 z=0.01 与 OpenSees 同根）与极端失败回滚
    let mut bw = BoucWen::new(0.0, 1000.0, 10.0, 1.0, 0.5, 2.0, 0.0, 0.0, 0.0).unwrap();
    for (e, s, t) in [
        (0.5, 850.8539872886652, 618.1515136963961),
        (-0.5, -850.8539872886653, 377.6709123064399),
        (0.25, 636.8081804941596, 1661.6193261933852),
    ] {
        bw.set_trial_strain(e, 0.0).unwrap();
        assert!(
            (bw.stress() - s).abs() < 1e-7,
            "n10({e}) sig={}",
            bw.stress()
        );
        assert!(
            (bw.tangent() - t).abs() < 1e-6,
            "n10({e}) tan={}",
            bw.tangent()
        );
        bw.commit_state().unwrap();
    }
    let mut bw = BoucWen::new(0.0, 1000.0, 0.5, -1.0, 1.0, 0.01, 0.1, 0.1, 0.1).unwrap();
    let snap = bw.snapshot().unwrap();
    let err = bw.set_trial_strain(1000.0, 0.0).unwrap_err();
    assert_eq!(err.code(), "convergence");
    assert_eq!(bw.snapshot().unwrap(), snap);
    bw.set_trial_strain(0.001, 0.0).unwrap();
    assert!(bw.stress().is_finite());
}

#[test]
fn registry_and_params_validation_for_new_materials() {
    assert!(UNIAXIAL_TYPE_NAMES.contains(&"BoucWen"));
    assert!(UNIAXIAL_TYPE_NAMES.contains(&"Concrete04"));
    let r = builtin_registry();
    assert!(r.contains_uniaxial("BoucWen"));
    assert!(r.contains_uniaxial("Concrete04"));

    // BoucWen 9 参数全部必填
    let missing = r
        .create_uniaxial(
            "BoucWen",
            &params_from_json(&serde_json::json!({
                "alpha": 0.02, "ko": 1000.0, "n": 1.0, "gamma": 0.5, "beta": 0.5
            })),
        )
        .err()
        .unwrap();
    assert_eq!(missing.code(), "badArgs");
    assert!(
        missing.to_string().contains("missing parameter"),
        "{missing}"
    );
    for (key, val) in [
        ("alpha", -0.1),
        ("alpha", 1.0),
        ("ko", 0.0),
        ("n", 0.0),
        ("Ao", 0.0),
        ("deltaA", -0.01),
        ("deltaNu", -0.01),
        ("deltaEta", -0.01),
    ] {
        let mut p = serde_json::json!({
            "alpha": 0.02, "ko": 1000.0, "n": 1.0, "gamma": 0.5, "beta": 0.5,
            "Ao": 1.0, "deltaA": 0.0, "deltaNu": 0.0, "deltaEta": 0.0
        });
        p[key] = serde_json::json!(val);
        assert_eq!(
            r.create_uniaxial("BoucWen", &params_from_json(&p))
                .err()
                .unwrap()
                .code(),
            "badArgs",
            "BoucWen {key}={val}"
        );
    }
    assert_eq!(
        BoucWen::new(f64::NAN, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0)
            .unwrap_err()
            .code(),
        "nonFinite"
    );

    // Concrete04 默认 ft=0/etu=0/beta=0.1；仅给 ft 时受拉忽略（与 OpenSees 5 参数一致）
    let def = params_from_json(&serde_json::json!({
        "fpc": -4.0, "epsc0": -0.002, "epscu": -0.02, "Ec0": 4000.0
    }));
    let mut m = r.create_uniaxial("Concrete04", &def).unwrap();
    m.set_trial_strain(0.0001, 0.0).unwrap();
    assert_eq!(m.stress(), 0.0);
    let only_ft = params_from_json(&serde_json::json!({
        "fpc": -4.0, "epsc0": -0.002, "epscu": -0.02, "Ec0": 4000.0, "ft": 0.4
    }));
    let mut m = r.create_uniaxial("Concrete04", &only_ft).unwrap();
    m.set_trial_strain(0.0001, 0.0).unwrap();
    assert_eq!(
        m.stress(),
        0.0,
        "5-arg quirk: ft without etu disables tension"
    );
    let with_etu = params_from_json(&serde_json::json!({
        "fpc": -4.0, "epsc0": -0.002, "epscu": -0.02, "Ec0": 4000.0, "ft": 0.4, "etu": 0.001
    }));
    let mut m = r.create_uniaxial("Concrete04", &with_etu).unwrap();
    m.set_trial_strain(0.0001, 0.0).unwrap();
    assert!((m.stress() - 0.4).abs() < 1e-12);
    let mut m = Concrete04::new(-4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.5).unwrap();
    assert_eq!(m.type_name(), "Concrete04");
    assert_eq!(m.initial_tangent(), 4000.0);
    m.set_trial_strain(0.001, 0.0).unwrap();
    assert!((m.tangent() + 154.03270679109895).abs() < 1e-9);

    for (label, p) in [
        (
            "fpc",
            serde_json::json!({"fpc": 4.0, "epsc0": -0.002, "epscu": -0.02, "Ec0": 4000.0}),
        ),
        (
            "epsc0",
            serde_json::json!({"fpc": -4.0, "epsc0": 0.002, "epscu": -0.02, "Ec0": 4000.0}),
        ),
        (
            "epscu",
            serde_json::json!({"fpc": -4.0, "epsc0": -0.002, "epscu": -0.001, "Ec0": 4000.0}),
        ),
        (
            "Ec0",
            serde_json::json!({"fpc": -4.0, "epsc0": -0.002, "epscu": -0.02, "Ec0": 1000.0}),
        ),
        (
            "ft",
            serde_json::json!({"fpc": -4.0, "epsc0": -0.002, "epscu": -0.02, "Ec0": 4000.0, "ft": -0.1, "etu": 0.001}),
        ),
        (
            "etu",
            serde_json::json!({"fpc": -4.0, "epsc0": -0.002, "epscu": -0.02, "Ec0": 4000.0, "ft": 0.1, "etu": -0.1}),
        ),
        (
            "beta",
            serde_json::json!({"fpc": -4.0, "epsc0": -0.002, "epscu": -0.02, "Ec0": 4000.0, "ft": 0.1, "etu": 0.001, "beta": 0.0}),
        ),
    ] {
        assert_eq!(
            r.create_uniaxial("Concrete04", &params_from_json(&p))
                .err()
                .unwrap()
                .code(),
            "badArgs",
            "Concrete04 {label}"
        );
    }
    assert_eq!(
        Concrete04::new(-4.0, -0.002, -0.02, f64::INFINITY, 0.0, 0.0, 0.1)
            .unwrap_err()
            .code(),
        "nonFinite"
    );
}

// ---------------------------------------------------------------------------
// M6.5 快照（JSON + 二进制）恢复续算
// ---------------------------------------------------------------------------

fn build_truss(mat: Box<dyn UniaxialMaterial>) -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.add_node(3, &[1.0, 1.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.fix_node(3, &[0, 1]).unwrap();
    m.add_truss(1, 2, 1.0, mat).unwrap();
    m.add_truss(
        2,
        3,
        1.0,
        Box::new(feajs_materials::Elastic::new(1000.0).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m
}

struct State {
    time: f64,
    ux: f64,
    force: f64,
    reactions: Vec<f64>,
}

fn step(m: &mut Session, du: f64) -> State {
    let _st = m
        .run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::DisplacementControl {
                node: 2,
                dof: 0,
                step: du,
            },
            newton(),
        )
        .unwrap_or_else(|e| panic!("DC step du={du}: {e}"));
    State {
        time: m.time,
        ux: m.node_disp(2).unwrap()[0],
        force: m.axial_force(1).unwrap(),
        reactions: m.reactions(),
    }
}

fn state_diff(a: &State, b: &State) -> f64 {
    let mut d = (a.time - b.time).abs();
    d = d.max((a.ux - b.ux).abs());
    d = d.max((a.force - b.force).abs());
    assert_eq!(a.reactions.len(), b.reactions.len());
    for (x, y) in a.reactions.iter().zip(b.reactions.iter()) {
        d = d.max((x - y).abs());
    }
    d
}

fn check_snapshot_cycle(
    make: impl Fn() -> Box<dyn UniaxialMaterial>,
    steps: &[f64],
    split: usize,
    type_name: &str,
) -> f64 {
    // 连续运行
    let mut mc = build_truss(make());
    let mut continuous = Vec::new();
    for &du in steps {
        continuous.push(step(&mut mc, du));
    }
    // 运行到 split → JSON/二进制快照 → 恢复 → 续算
    let mut m = build_truss(make());
    for &du in &steps[..split] {
        step(&mut m, du);
    }
    let json = m.to_json_string().unwrap();
    assert!(
        json.contains(&format!("\"type\": \"{type_name}\"")),
        "snapshot must contain material type {type_name}"
    );
    let bin = m.to_binary().unwrap();
    let mut rj = Session::from_json_str(&json).unwrap();
    let mut rb = Session::from_binary(&bin).unwrap();
    assert_eq!(rj.to_json_string().unwrap(), json);
    assert_eq!(rb.to_binary().unwrap(), bin);
    assert_eq!(rb.to_json_string().unwrap(), json);
    let mut max_d = 0.0f64;
    for (i, &du) in steps[split..].iter().enumerate() {
        let expected = &continuous[split + i];
        let sj = step(&mut rj, du);
        let sb = step(&mut rb, du);
        max_d = max_d.max(state_diff(&sj, expected));
        max_d = max_d.max(state_diff(&sb, expected));
    }
    assert!(
        max_d <= 1e-12,
        "{type_name}: snapshot continuation max diff {max_d:e}"
    );
    max_d
}

#[test]
fn boucwen_json_and_binary_snapshot_continuation() {
    // 加载/反向/再加载（路径相关）——切在步 4 处（含 committed + trial + z/e 状态）
    let steps = [
        0.002, 0.002, 0.004, -0.003, -0.003, 0.006, -0.004, 0.003, -0.002, 0.004,
    ];
    let make = || -> Box<dyn UniaxialMaterial> {
        Box::new(BoucWen::new(0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.02, 0.01, 0.01).unwrap())
    };
    let d = check_snapshot_cycle(make, &steps, 4, "BoucWen");
    eprintln!("BoucWen snapshot continuation max diff = {d:.3e}");
}

#[test]
fn concrete04_json_and_binary_snapshot_continuation() {
    // 受压卸载 → 受拉 → 反向受压 → 再受拉（路径相关；避开精确峰值零切线点）
    let steps = [
        0.0003, -0.0005, 0.0007, -0.001, 0.0012, -0.0005, 0.0004, -0.0006,
    ];
    let make = || -> Box<dyn UniaxialMaterial> {
        Box::new(Concrete04::new(-4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.5).unwrap())
    };
    let d = check_snapshot_cycle(make, &steps, 3, "Concrete04");
    eprintln!("Concrete04 snapshot continuation max diff = {d:.3e}");
}

#[test]
fn snapshot_support_matrix_includes_both_materials() {
    for ty in ["BoucWen", "Concrete04"] {
        assert!(UNIAXIAL_TYPE_NAMES.contains(&ty));
    }
    // 未知 type_name 仍报 badArgs（不因扩展而放宽）
    let snap = StateValue::obj(vec![("type", StateValue::str("Nope"))]);
    let err = feajs_api::uniaxial_from_state(&snap).err().unwrap();
    assert_eq!(err.code(), "badArgs");
    assert!(err.to_string().contains("unknown type_name"), "{err}");
    assert!(err.to_string().contains("BoucWen"), "{err}");
    assert!(err.to_string().contains("Concrete04"), "{err}");
}
