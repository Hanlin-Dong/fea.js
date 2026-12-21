// SPDX-License-Identifier: MIT OR Apache-2.0
//! M6-02 · Rust 侧四形态 Gate（builtin vs dylib）与 `tests/golden/M6_four_forms.json`。
//!
//! 同一 `MyDamper` 单轴材料（BoucWen-like，K0=100, ALPHA=0.05, A=1.0, BETA=0.5）以两种形态注册：
//! - (a) Rust 内置参考实现（本文件 `MyDamperRef` 直接实现 `UniaxialMaterial`）；
//! - (b) 原生动态库插件 `target/debug/my_damper.dll`（`feajs-plugin-host::LoadedPlugin::install`）。
//!
//! 两者进入**同一** `FiberSection2D`（RectPatch y∈[-1,1], z∈[-0.5,0.5], 4×1 纤维）与
//! `DispBeamColumn2D`（Lobatto 5 点）悬臂梁（节点 1 (0,0) 固支，节点 2 (100,0)），
//! `DisplacementControl` 节点 2 `uy` 每步 +0.5 × 10 步、`NewtonRaphson(1e-9, 30)`。
//! 断言 builtin vs dylib 全部结果差 ≤ 1e-14（目标 0 / 位级一致）。
//!
//! Golden：`tests/golden/M6_four_forms.json`（值由 builtin 运行得到）。设置环境变量
//! `FEAJS_DUMP_M6_GOLDEN=1` 时本测试会把 builtin 结果写回 golden（golden 生成器），
//! 正常测试只读 golden 并比对（wasm / JS class 形态由 M6-03 复用本 golden）。
//!
//! 前置：`cargo build -p my-damper -p bad-abi`（测试内不嵌套调用 cargo）。

use std::path::{Path, PathBuf};
use std::sync::Arc;

use feajs_api::{Algorithm, IntegrationRule, Session};
use feajs_core::{FeaError, Params, Registry, UniaxialMaterial};
use feajs_materials::{rect_patch_fibers, FiberSection2D};
use feajs_numerics::SolverKind;
use feajs_plugin_host::LoadedPlugin;

// ---------------------------------------------------------------------------
// 模型/材料常量（golden 与 spec 共用）
// ---------------------------------------------------------------------------

const K0: f64 = 100.0;
const ALPHA: f64 = 0.05;
const A: f64 = 1.0;
const BETA: f64 = 0.5;

const STEP: f64 = 0.5;
const STEPS: usize = 10;
const NEWTON_TOL: f64 = 1e-9;
const NEWTON_MAX_ITER: usize = 30;

const GOLDEN_PATH: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../tests/golden/M6_four_forms.json"
);

// ---------------------------------------------------------------------------
// (a) Rust 内置参考材料：与 plugins/my-damper 严格同序
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct MyDamperRef {
    eps_commit: f64,
    z_commit: f64,
    trial_strain: f64,
    z_trial: f64,
}

impl MyDamperRef {
    fn new() -> Self {
        Self {
            eps_commit: 0.0,
            z_commit: 0.0,
            trial_strain: 0.0,
            z_trial: 0.0,
        }
    }
}

impl UniaxialMaterial for MyDamperRef {
    fn type_name(&self) -> &'static str {
        "MyDamper"
    }

    fn set_trial_strain(&mut self, strain: f64, _rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "MyDamper: non-finite strain {strain}"
            )));
        }
        let de = strain - self.eps_commit;
        let ad = de.abs();
        let denom = 1.0 + BETA * ad;
        let z = (self.z_commit + A * de) / denom;
        self.trial_strain = strain;
        self.z_trial = z;
        Ok(())
    }

    fn strain(&self) -> f64 {
        self.trial_strain
    }

    fn stress(&self) -> f64 {
        ALPHA * K0 * self.trial_strain + (1.0 - ALPHA) * K0 * self.z_trial
    }

    fn tangent(&self) -> f64 {
        let de = self.trial_strain - self.eps_commit;
        let ad = de.abs();
        let denom = 1.0 + BETA * ad;
        let sgn = if de >= 0.0 { 1.0 } else { -1.0 };
        let dz = (A * denom - (self.z_commit + A * de) * BETA * sgn) / (denom * denom);
        ALPHA * K0 + (1.0 - ALPHA) * K0 * dz
    }

    fn initial_tangent(&self) -> f64 {
        K0
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.eps_commit = self.trial_strain;
        self.z_commit = self.z_trial;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.trial_strain = self.eps_commit;
        self.z_trial = self.z_commit;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.eps_commit = 0.0;
        self.z_commit = 0.0;
        self.trial_strain = 0.0;
        self.z_trial = 0.0;
        Ok(())
    }

    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        Box::new(self.clone())
    }
}

fn builtin_registry_with_mydamper() -> Registry {
    let mut registry = Registry::new();
    registry
        .register_uniaxial(
            "MyDamper",
            Arc::new(
                |_p: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                    Ok(Box::new(MyDamperRef::new()))
                },
            ),
        )
        .unwrap();
    registry
}

// ---------------------------------------------------------------------------
// 插件定位
// ---------------------------------------------------------------------------

fn dylib_file_name(stem: &str) -> String {
    if cfg!(target_os = "windows") {
        format!("{stem}.dll")
    } else if cfg!(target_os = "macos") {
        format!("lib{stem}.dylib")
    } else {
        format!("lib{stem}.so")
    }
}

fn my_damper_path() -> PathBuf {
    let base = if let Ok(dir) = std::env::var("CARGO_TARGET_DIR") {
        if dir.trim().is_empty() {
            Path::new(env!("CARGO_MANIFEST_DIR"))
                .ancestors()
                .nth(2)
                .expect("repo root")
                .join("target")
        } else {
            PathBuf::from(dir)
        }
    } else {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .ancestors()
            .nth(2)
            .expect("repo root")
            .join("target")
    };
    let file = dylib_file_name("my_damper");
    for profile in ["debug", "release"] {
        let p = base.join(profile).join(&file);
        if p.is_file() {
            return p;
        }
    }
    panic!(
        "未找到插件动态库 {file}（已查 {:?} 与 {:?}）。请先在仓库根执行 `cargo build -p my-damper -p bad-abi`（测试内不嵌套调用 cargo）。",
        base.join("debug"),
        base.join("release")
    );
}

fn plugin_registry_with_mydamper() -> Registry {
    let plugin = LoadedPlugin::load(&my_damper_path()).expect("load my-damper plugin");
    let mut registry = Registry::new();
    plugin.install(&mut registry).expect("install my-damper");
    registry
}

// ---------------------------------------------------------------------------
// 统一模型与运行（两种形态共用同一代码路径）
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct StepRecord {
    step: usize,
    t: f64,
    iterations: usize,
    norm: f64,
    u: Vec<f64>,
    reactions: Vec<f64>,
}

#[derive(Clone, Debug)]
struct Outcome {
    u_final: Vec<f64>,
    reactions_final: Vec<f64>,
    t_final: f64,
    basic_force_final: Vec<f64>,
    section_force_final: Vec<f64>,
    section_deformation_final: Vec<f64>,
    steps: Vec<StepRecord>,
}

fn run_model(registry: Registry) -> Outcome {
    let mut s = Session::with_registry(2, 3, registry).unwrap();
    s.add_node(1, &[0.0, 0.0]).unwrap();
    s.add_node(2, &[100.0, 0.0]).unwrap();
    s.fix_node(1, &[0, 1, 2]).unwrap();

    let mat = s.make_uniaxial("MyDamper", &Params::new()).unwrap();
    assert_eq!(mat.type_name(), "MyDamper");
    let fibers = rect_patch_fibers(-1.0, -0.5, 1.0, 0.5, 4, 1, mat).unwrap();
    let section = FiberSection2D::new(fibers).unwrap();
    let elem_tag = s
        .add_disp_beam2d(
            1,
            2,
            Box::new(section),
            IntegrationRule::Lobatto { points: 5 },
        )
        .unwrap();
    assert_eq!(elem_tag, 1);

    // 参考荷载：节点 2 横向 +1（位移控制方向；荷载因子 t 由平衡解出）。
    let pattern = s.plain_pattern();
    s.nodal_load(pattern, 2, vec![0.0, 1.0, 0.0]).unwrap();

    let algorithm = Algorithm::NewtonRaphson {
        tol: NEWTON_TOL,
        max_iter: NEWTON_MAX_ITER,
    };
    let mut steps = Vec::with_capacity(STEPS);
    for step in 1..=STEPS {
        let stats = s
            .run_displacement_control(SolverKind::BandGeneral, 1, 2, 1, STEP, algorithm)
            .unwrap_or_else(|e| panic!("step {step} failed: {e}"));
        assert_eq!(stats.steps, 1);
        let mut u = s.node_disp(1).unwrap();
        u.extend_from_slice(&s.node_disp(2).unwrap());
        steps.push(StepRecord {
            step,
            t: s.time,
            iterations: stats.iterations.first().copied().unwrap_or(0),
            norm: stats.norms.first().copied().unwrap_or(f64::NAN),
            u,
            reactions: s.reactions(),
        });
    }

    let mut u_final = s.node_disp(1).unwrap();
    u_final.extend_from_slice(&s.node_disp(2).unwrap());
    Outcome {
        u_final,
        reactions_final: s.reactions(),
        t_final: s.time,
        basic_force_final: s.basic_force(elem_tag).unwrap(),
        section_force_final: s.section_force(elem_tag).unwrap(),
        section_deformation_final: s.section_deformation(elem_tag).unwrap(),
        steps,
    }
}

// ---------------------------------------------------------------------------
// 比较
// ---------------------------------------------------------------------------

fn max_abs_diff(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len(), "length mismatch");
    a.iter()
        .zip(b.iter())
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

fn compare_outcomes(a: &Outcome, b: &Outcome) -> f64 {
    assert_eq!(a.steps.len(), b.steps.len());
    let mut m = max_abs_diff(&a.u_final, &b.u_final);
    m = m.max(max_abs_diff(&a.reactions_final, &b.reactions_final));
    m = m.max((a.t_final - b.t_final).abs());
    m = m.max(max_abs_diff(&a.basic_force_final, &b.basic_force_final));
    m = m.max(max_abs_diff(&a.section_force_final, &b.section_force_final));
    m = m.max(max_abs_diff(
        &a.section_deformation_final,
        &b.section_deformation_final,
    ));
    for (sa, sb) in a.steps.iter().zip(b.steps.iter()) {
        assert_eq!(sa.step, sb.step);
        assert_eq!(
            sa.iterations, sb.iterations,
            "step {} iterations differ: {} vs {}",
            sa.step, sa.iterations, sb.iterations
        );
        m = m.max((sa.t - sb.t).abs());
        m = m.max((sa.norm - sb.norm).abs());
        m = m.max(max_abs_diff(&sa.u, &sb.u));
        m = m.max(max_abs_diff(&sa.reactions, &sb.reactions));
    }
    m
}

// ---------------------------------------------------------------------------
// Golden JSON（手写序列化，避免测试依赖额外序列化库；数值用 `{:?}` 最短往返表示）
// ---------------------------------------------------------------------------

fn num(x: f64) -> String {
    assert!(x.is_finite(), "golden: non-finite number");
    format!("{x:?}")
}

fn arr(v: &[f64]) -> String {
    let items: Vec<String> = v.iter().map(|&x| num(x)).collect();
    format!("[{}]", items.join(", "))
}

fn golden_json(o: &Outcome) -> String {
    let mut s = String::new();
    s.push_str("{\n");
    s.push_str("  \"case\": \"M6_four_forms\",\n");
    s.push_str("  \"schema\": \"feajs-golden-v1\",\n");
    s.push_str("  \"oracle\": \"feajs Rust builtin MyDamper (M6-02)\",\n");
    s.push_str(
        "  \"description\": \"同一 MyDamper 单轴材料四形态（Rust 内置 / native dylib / wasm 插件 / JS class）悬臂梁 pushover 基准；M6-03 的 wasm 与 JS class 形态复用本 golden\",\n",
    );
    s.push_str("  \"tolerance\": { \"rtol\": 1e-14, \"atol\": 1e-14 },\n");
    s.push_str("  \"params\": { \"K0\": 100.0, \"ALPHA\": 0.05, \"A\": 1.0, \"BETA\": 0.5 },\n");
    s.push_str("  \"material\": {\n");
    s.push_str("    \"name\": \"MyDamper\",\n");
    s.push_str("    \"kind\": \"uniaxial\",\n");
    s.push_str("    \"initial_tangent\": 100.0,\n");
    s.push_str(
        "    \"formula\": \"BoucWen-like: de=strain-eps_commit; ad=|de|; denom=1+BETA*ad; z=(z_commit+A*de)/denom; sgn=if de>=0 {1} else {-1}; dz=(A*denom-(z_commit+A*de)*BETA*sgn)/(denom*denom); stress=ALPHA*K0*strain+(1-ALPHA)*K0*z; tangent=ALPHA*K0+(1-ALPHA)*K0*dz; initial_tangent=K0; commit: eps_commit=trial_strain,z_commit=z_trial; revert_to_last_commit: trial_strain=eps_commit,z_trial=z_commit; revert_to_start: all=0\",\n",
    );
    s.push_str("    \"state\": [\"eps_commit\", \"z_commit\", \"trial_strain\", \"z_trial\"]\n");
    s.push_str("  },\n");
    s.push_str("  \"model\": {\n");
    s.push_str("    \"ndm\": 2,\n");
    s.push_str("    \"ndf\": 3,\n");
    s.push_str("    \"nodes\": [\n");
    s.push_str("      { \"tag\": 1, \"coords\": [0.0, 0.0] },\n");
    s.push_str("      { \"tag\": 2, \"coords\": [100.0, 0.0] }\n");
    s.push_str("    ],\n");
    s.push_str("    \"fix\": [ { \"node\": 1, \"dofs\": [0, 1, 2] } ],\n");
    s.push_str("    \"section\": {\n");
    s.push_str("      \"kind\": \"FiberSection2D\",\n");
    s.push_str("      \"fibers\": {\n");
    s.push_str("        \"kind\": \"RectPatch\",\n");
    s.push_str("        \"yI\": -1.0, \"zI\": -0.5, \"yJ\": 1.0, \"zJ\": 0.5,\n");
    s.push_str("        \"ny\": 4, \"nz\": 1,\n");
    s.push_str("        \"material\": \"MyDamper\"\n");
    s.push_str("      }\n");
    s.push_str("    },\n");
    s.push_str("    \"element\": {\n");
    s.push_str("      \"tag\": 1,\n");
    s.push_str("      \"kind\": \"DispBeamColumn2D\",\n");
    s.push_str("      \"nodes\": [1, 2],\n");
    s.push_str("      \"integration\": { \"kind\": \"Lobatto\", \"points\": 5 },\n");
    s.push_str("      \"transform\": \"Linear2D\"\n");
    s.push_str("    },\n");
    s.push_str("    \"load\": {\n");
    s.push_str("      \"pattern\": \"Plain\",\n");
    s.push_str("      \"nodal\": [ { \"node\": 2, \"values\": [0.0, 1.0, 0.0] } ]\n");
    s.push_str("    },\n");
    s.push_str("    \"analysis\": {\n");
    s.push_str("      \"solver\": \"BandGeneral\",\n");
    s.push_str(&format!(
        "      \"integrator\": {{ \"kind\": \"DisplacementControl\", \"node\": 2, \"dof\": 1, \"step\": {}, \"steps\": {} }},\n",
        num(STEP),
        STEPS
    ));
    s.push_str(&format!(
        "      \"algorithm\": {{ \"kind\": \"NewtonRaphson\", \"tol\": {}, \"max_iter\": {} }}\n",
        num(NEWTON_TOL),
        NEWTON_MAX_ITER
    ));
    s.push_str("    }\n");
    s.push_str("  },\n");
    s.push_str("  \"dof_order\": \"node 1 [ux, uy, rz], node 2 [ux, uy, rz]\",\n");
    s.push_str(&format!("  \"u_final\": {},\n", arr(&o.u_final)));
    s.push_str(&format!(
        "  \"reactions_final\": {},\n",
        arr(&o.reactions_final)
    ));
    s.push_str(&format!("  \"t_final\": {},\n", num(o.t_final)));
    s.push_str(&format!(
        "  \"basic_force_final\": {},\n",
        arr(&o.basic_force_final)
    ));
    s.push_str(&format!(
        "  \"section_force_final\": {},\n",
        arr(&o.section_force_final)
    ));
    s.push_str(&format!(
        "  \"section_deformation_final\": {},\n",
        arr(&o.section_deformation_final)
    ));
    s.push_str("  \"steps\": [\n");
    for (i, st) in o.steps.iter().enumerate() {
        let comma = if i + 1 == o.steps.len() { "" } else { "," };
        s.push_str(&format!(
            "    {{ \"step\": {}, \"t\": {}, \"iterations\": {}, \"norm\": {}, \"u\": {}, \"reactions\": {} }}{}\n",
            st.step,
            num(st.t),
            st.iterations,
            num(st.norm),
            arr(&st.u),
            arr(&st.reactions),
            comma
        ));
    }
    s.push_str("  ]\n");
    s.push_str("}\n");
    s
}

// 容差口径：golden 记 rtol=atol=1e-14；Rust 侧用 atol + rtol·max(|a|,|b|)（与 JS 侧更严格的
// 绝对差 max|a−b| ≤ 1e-14 相比略宽松，但实测差均为 0）。
fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * a.abs().max(b.abs())
}

fn value_f64s(v: &serde_json::Value) -> Vec<f64> {
    v.as_array()
        .expect("array in golden")
        .iter()
        .map(|x| x.as_f64().expect("number in golden"))
        .collect()
}

fn assert_golden_matches(golden: &serde_json::Value, o: &Outcome, tol: (f64, f64)) {
    let (rtol, atol) = tol;
    let g = golden;
    assert_eq!(g["case"], "M6_four_forms");
    assert_eq!(g["params"]["K0"].as_f64(), Some(K0));
    assert_eq!(g["params"]["ALPHA"].as_f64(), Some(ALPHA));
    assert_eq!(g["params"]["A"].as_f64(), Some(A));
    assert_eq!(g["params"]["BETA"].as_f64(), Some(BETA));
    assert_eq!(g["model"]["ndm"].as_u64(), Some(2));
    assert_eq!(g["model"]["ndf"].as_u64(), Some(3));
    assert_eq!(g["model"]["element"]["kind"], "DispBeamColumn2D");
    assert_eq!(g["model"]["section"]["fibers"]["kind"], "RectPatch");
    assert_eq!(
        g["model"]["analysis"]["integrator"]["steps"].as_u64(),
        Some(STEPS as u64)
    );
    assert_eq!(
        g["model"]["analysis"]["integrator"]["step"].as_f64(),
        Some(STEP)
    );

    let mut max_diff = 0.0f64;
    let check_vec = |name: &str, got: &[f64], want: &serde_json::Value, max_diff: &mut f64| {
        let want = value_f64s(want);
        assert_eq!(got.len(), want.len(), "golden {name} length");
        for (i, (a, b)) in got.iter().zip(want.iter()).enumerate() {
            assert!(close(*a, *b, rtol, atol), "golden {name}[{i}]: {a} vs {b}");
            *max_diff = max_diff.max((*a - *b).abs());
        }
    };
    check_vec("u_final", &o.u_final, &g["u_final"], &mut max_diff);
    check_vec(
        "reactions_final",
        &o.reactions_final,
        &g["reactions_final"],
        &mut max_diff,
    );
    let want_t = g["t_final"].as_f64().unwrap();
    assert!(close(o.t_final, want_t, rtol, atol), "golden t_final");
    max_diff = max_diff.max((o.t_final - want_t).abs());
    check_vec(
        "basic_force_final",
        &o.basic_force_final,
        &g["basic_force_final"],
        &mut max_diff,
    );
    check_vec(
        "section_force_final",
        &o.section_force_final,
        &g["section_force_final"],
        &mut max_diff,
    );
    check_vec(
        "section_deformation_final",
        &o.section_deformation_final,
        &g["section_deformation_final"],
        &mut max_diff,
    );

    let gsteps = g["steps"].as_array().expect("golden steps array");
    assert_eq!(gsteps.len(), o.steps.len(), "golden steps length");
    for (gs, os) in gsteps.iter().zip(o.steps.iter()) {
        assert_eq!(gs["step"].as_u64(), Some(os.step as u64));
        assert_eq!(
            gs["iterations"].as_u64(),
            Some(os.iterations as u64),
            "golden step {} iterations",
            os.step
        );
        let gt = gs["t"].as_f64().unwrap();
        assert!(close(os.t, gt, rtol, atol), "golden step {} t", os.step);
        max_diff = max_diff.max((os.t - gt).abs());
        let gn = gs["norm"].as_f64().unwrap();
        assert!(
            close(os.norm, gn, rtol, atol),
            "golden step {} norm",
            os.step
        );
        max_diff = max_diff.max((os.norm - gn).abs());
        check_vec(
            &format!("step {} u", os.step),
            &os.u,
            &gs["u"],
            &mut max_diff,
        );
        check_vec(
            &format!("step {} reactions", os.step),
            &os.reactions,
            &gs["reactions"],
            &mut max_diff,
        );
    }
    assert!(
        max_diff <= 1e-14,
        "builtin vs golden max diff {max_diff:e} exceeds 1e-14"
    );
    println!("M6 golden check: max |builtin - golden| = {max_diff:e}");
}

// ---------------------------------------------------------------------------
// Gate 测试
// ---------------------------------------------------------------------------

#[test]
fn gate_builtin_vs_dylib_and_golden() {
    let builtin = run_model(builtin_registry_with_mydamper());
    let dylib = run_model(plugin_registry_with_mydamper());

    // 1) builtin vs dylib ≤ 1e-14（目标 0 / 位级一致）
    let max_diff = compare_outcomes(&builtin, &dylib);
    println!(
        "M6 gate builtin vs dylib: max |diff| = {max_diff:e}; steps = {}; iterations = {:?}; t_final = {:.17e}",
        builtin.steps.len(),
        builtin.steps.iter().map(|s| s.iterations).collect::<Vec<_>>(),
        builtin.t_final
    );
    println!("M6 gate u_final = {:?}", builtin.u_final);
    assert!(
        max_diff <= 1e-14,
        "builtin vs dylib max |diff| = {max_diff:e} > 1e-14"
    );
    assert_eq!(
        builtin.u_final, dylib.u_final,
        "u_final should be bitwise identical"
    );

    // 2) golden：可选生成（FEAJS_DUMP_M6_GOLDEN=1），否则读取比对
    if std::env::var("FEAJS_DUMP_M6_GOLDEN").as_deref() == Ok("1") {
        let json = golden_json(&builtin);
        std::fs::write(GOLDEN_PATH, json).expect("write M6_four_forms golden");
        println!("M6 golden written: {GOLDEN_PATH}");
    }
    let raw = std::fs::read_to_string(GOLDEN_PATH)
        .expect("tests/golden/M6_four_forms.json 缺失：设置 FEAJS_DUMP_M6_GOLDEN=1 运行本测试生成");
    let golden: serde_json::Value = serde_json::from_str(&raw).expect("golden JSON 解析失败");
    let rtol = golden["tolerance"]["rtol"].as_f64().unwrap_or(1e-14);
    let atol = golden["tolerance"]["atol"].as_f64().unwrap_or(1e-14);
    assert_golden_matches(&golden, &builtin, (rtol, atol));
}
