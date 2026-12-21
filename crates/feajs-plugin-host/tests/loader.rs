// SPDX-License-Identifier: MIT OR Apache-2.0
//! M6-02 · 原生动态库插件加载器集成测试（`feajs-plugin-host`）。
//!
//! 前置：先执行 `cargo build -p my-damper -p bad-abi -p bad-short-abi -p bad-clone`
//! 生成动态库（**测试内不嵌套调用 cargo**）。缺失动态库时测试 panic 并提示该命令。

use std::path::{Path, PathBuf};

use feajs_core::{params_from_pairs, FeaError, Params, Registry, UniaxialMaterial};
use feajs_plugin_host::LoadedPlugin;

const K0: f64 = 100.0;
const ALPHA: f64 = 0.05;
const A: f64 = 1.0;
const BETA: f64 = 0.5;

/// 测试仓库的 `target` 目录：`CARGO_TARGET_DIR` 优先，否则 `<repo>/target`
/// （`CARGO_MANIFEST_DIR` = `<repo>/crates/feajs-plugin-host`，上两级即仓库根）。
fn target_dir() -> PathBuf {
    if let Ok(dir) = std::env::var("CARGO_TARGET_DIR") {
        if !dir.trim().is_empty() {
            return PathBuf::from(dir);
        }
    }
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .expect("repo root")
        .join("target")
}

fn dylib_file_name(stem: &str) -> String {
    if cfg!(target_os = "windows") {
        format!("{stem}.dll")
    } else if cfg!(target_os = "macos") {
        format!("lib{stem}.dylib")
    } else {
        format!("lib{stem}.so")
    }
}

/// 定位构建产物（debug 优先，其次 release）。缺失时给出明确前置命令。
fn plugin_path(stem: &str) -> PathBuf {
    let file = dylib_file_name(stem);
    let base = target_dir();
    for profile in ["debug", "release"] {
        let p = base.join(profile).join(&file);
        if p.is_file() {
            return p;
        }
    }
    panic!(
        "未找到插件动态库 {file}（已查 {:?} 与 {:?}）。请先在仓库根执行 `cargo build -p my-damper -p bad-abi -p bad-short-abi -p bad-clone`（测试内不嵌套调用 cargo）。",
        base.join("debug"),
        base.join("release")
    );
}

fn my_damper_path() -> PathBuf {
    plugin_path("my_damper")
}

fn bad_abi_path() -> PathBuf {
    plugin_path("bad_abi")
}

fn bad_short_abi_path() -> PathBuf {
    plugin_path("bad_short_abi")
}

fn bad_clone_path() -> PathBuf {
    plugin_path("bad_clone")
}

/// 与 `PluginUniaxial` 参考实现完全同序的公式（测试内手算用）。
fn formula(eps_commit: f64, z_commit: f64, strain: f64) -> (f64, f64, f64) {
    let de = strain - eps_commit;
    let ad = de.abs();
    let denom = 1.0 + BETA * ad;
    let z = (z_commit + A * de) / denom;
    let sgn = if de >= 0.0 { 1.0 } else { -1.0 };
    let dz = (A * denom - (z_commit + A * de) * BETA * sgn) / (denom * denom);
    let stress = ALPHA * K0 * strain + (1.0 - ALPHA) * K0 * z;
    let tangent = ALPHA * K0 + (1.0 - ALPHA) * K0 * dz;
    (z, stress, tangent)
}

#[test]
fn load_my_damper_reports_name_and_materials() {
    let plugin = LoadedPlugin::load(&my_damper_path()).expect("load my-damper");
    assert_eq!(plugin.plugin_name(), "my-damper");
    assert_eq!(plugin.material_names(), vec!["MyDamper".to_string()]);
    assert!(plugin.logs().is_empty());

    let mat = plugin.create_uniaxial("MyDamper").expect("create MyDamper");
    assert_eq!(mat.type_name(), "MyDamper");
    assert_eq!(mat.initial_tangent(), K0);

    // 未知材料名 → badArgs，消息含 unknown material 与已注册名单
    let err = plugin
        .create_uniaxial("Nope")
        .err()
        .expect("unknown material");
    assert_eq!(err.code(), "badArgs");
    let msg = err.to_string();
    assert!(msg.contains("unknown material"), "{msg}");
    assert!(msg.contains("MyDamper"), "{msg}");
}

#[test]
fn missing_file_is_io_error() {
    let p = target_dir().join("definitely-not-a-plugin-file.dll");
    let err = LoadedPlugin::load(&p)
        .err()
        .expect("missing file must fail");
    assert_eq!(err.code(), "io", "err = {err:?}");
    let msg = err.to_string();
    assert!(msg.contains("plugin load failed"), "{msg}");
}

#[test]
fn material_single_step_matches_formula() {
    let plugin = LoadedPlugin::load(&my_damper_path()).unwrap();
    let mut m = plugin.create_uniaxial("MyDamper").unwrap();

    // 初始（零）状态
    assert_eq!(m.strain(), 0.0);
    assert_eq!(m.stress(), 0.0);
    assert_eq!(m.tangent(), K0);
    assert_eq!(m.initial_tangent(), K0);

    // +0.01
    m.set_trial_strain(0.01, 0.0).unwrap();
    let (z, stress, tangent) = formula(0.0, 0.0, 0.01);
    assert_eq!(m.strain(), 0.01);
    assert_eq!(m.stress(), stress);
    assert_eq!(m.tangent(), tangent);
    // 与独立手算数值（python3）核对
    assert!((m.stress() - 0.995_273_631_840_796_2).abs() < 1e-15);
    assert!((m.tangent() - 99.057_077_795_104_09).abs() < 1e-13);
    assert_eq!(m.initial_tangent(), 100.0);

    // 提交后进入 trial -0.01（基于 committed z）
    m.commit_state().unwrap();
    m.set_trial_strain(-0.01, 0.0).unwrap();
    let (_, stress2, tangent2) = formula(0.01, z, -0.01);
    assert_eq!(m.stress(), stress2);
    assert_eq!(m.tangent(), tangent2);
    assert!((m.stress() - (-0.995_273_631_840_795_9)).abs() < 1e-15);
    assert!((m.tangent() - 98.591_448_697_108_52).abs() < 1e-13);

    // revert_to_last_commit：trial 回到已提交的 0.01 状态
    // 注：de = 0 时切线公式仍含 `-z_commit·BETA·sgn(0)`，故此时 tangent != initial_tangent（= K0）。
    m.revert_to_last_commit().unwrap();
    assert_eq!(m.strain(), 0.01);
    let (_, stress_c, tangent_c) = formula(0.01, z, 0.01);
    assert_eq!(m.stress(), stress_c);
    assert_eq!(m.tangent(), tangent_c);
    assert_eq!(m.initial_tangent(), K0);

    // revert_to_start：全部归零
    m.revert_to_start().unwrap();
    assert_eq!(m.strain(), 0.0);
    assert_eq!(m.stress(), 0.0);
    assert_eq!(m.tangent(), K0);
}

#[test]
fn negative_commit_and_positive_subsequent_step() {
    let plugin = LoadedPlugin::load(&my_damper_path()).unwrap();
    let mut m = plugin.create_uniaxial("MyDamper").unwrap();

    // 负应变单步（sgn = -1）
    m.set_trial_strain(-0.02, 0.0).unwrap();
    let (z_c, stress, tangent) = formula(0.0, 0.0, -0.02);
    assert_eq!(m.stress(), stress);
    assert_eq!(m.tangent(), tangent);
    assert!((m.stress() - (-1.981_188_118_811_881_4)).abs() < 1e-15);
    assert!((m.tangent() - 98.128_124_693_657_48).abs() < 1e-13);

    // 提交前 revert_to_last_commit（lastCommit 仍为零）→ 回零
    m.revert_to_last_commit().unwrap();
    assert_eq!(m.strain(), 0.0);
    assert_eq!(m.stress(), 0.0);

    // 负向提交，再正向 trial（sgn = +1，z_commit 为负）
    m.set_trial_strain(-0.02, 0.0).unwrap();
    m.commit_state().unwrap();
    m.set_trial_strain(0.005, 0.0).unwrap();
    let (_, stress2, tangent2) = formula(-0.02, z_c, 0.005);
    assert_eq!(m.stress(), stress2);
    assert_eq!(m.tangent(), tangent2);
}

#[test]
fn clone_box_copies_full_state_independently() {
    let plugin = LoadedPlugin::load(&my_damper_path()).unwrap();
    let mut a = plugin.create_uniaxial("MyDamper").unwrap();
    a.set_trial_strain(0.02, 0.0).unwrap();
    a.commit_state().unwrap();

    // 克隆（未提交 trial 状态也应复制）
    a.set_trial_strain(0.03, 0.0).unwrap();
    let b = a.clone_box();
    assert_eq!(b.type_name(), "MyDamper");
    assert_eq!(b.strain(), 0.03);
    assert_eq!(b.stress(), a.stress());
    assert_eq!(b.tangent(), a.tangent());

    // 独立演化：a 改到负向，b 保持原 trial
    a.set_trial_strain(-0.01, 0.0).unwrap();
    assert_eq!(b.strain(), 0.03);
    let (_, sa, _) = formula(0.02, formula(0.0, 0.0, 0.02).0, -0.01);
    assert_eq!(a.stress(), sa);
    assert_eq!(b.stress(), formula(0.02, formula(0.0, 0.0, 0.02).0, 0.03).1);

    // 克隆句柄独立销毁：drop(b) 后 a 仍可用
    drop(b);
    a.commit_state().unwrap();
    a.revert_to_start().unwrap();
    assert_eq!(a.strain(), 0.0);
}

#[test]
fn install_into_registry_and_create_via_registry() {
    let plugin = LoadedPlugin::load(&my_damper_path()).unwrap();
    let mut registry = Registry::new();
    plugin.install(&mut registry).unwrap();
    assert!(registry.contains_uniaxial("MyDamper"));
    assert_eq!(registry.uniaxial_names(), vec!["MyDamper".to_string()]);

    // 无参创建可行
    let mut m = registry
        .create_uniaxial("MyDamper", &Params::new())
        .unwrap();
    m.set_trial_strain(0.01, 0.0).unwrap();
    let (_, stress, tangent) = formula(0.0, 0.0, 0.01);
    assert_eq!(m.stress(), stress);
    assert_eq!(m.tangent(), tangent);

    // 非空参数 → badArgs（M6-02 无参插件材料）
    let err = registry
        .create_uniaxial("MyDamper", &params_from_pairs(&[("K0", 50.0)]))
        .err()
        .unwrap();
    assert_eq!(err.code(), "badArgs");
    assert!(err.to_string().contains("no parameters"), "{err}");

    // 重复安装同名 → badArgs（来自 Registry）
    let err = plugin.install(&mut registry).err().unwrap();
    assert_eq!(err.code(), "badArgs");

    // 未知材料经 Registry → badArgs
    let err = registry
        .create_uniaxial("Nope", &Params::new())
        .err()
        .unwrap();
    assert_eq!(err.code(), "badArgs");
    assert!(err.to_string().contains("unknown material"), "{err}");

    // 直接创建（不经 registry）也已覆盖；此处再验证 install 的工厂确实捕获插件
    let mut m2 = registry
        .create_uniaxial("MyDamper", &Params::new())
        .unwrap();
    m2.set_trial_strain(-0.02, 0.0).unwrap();
    assert_eq!(m2.stress(), formula(0.0, 0.0, -0.02).1);
}

#[test]
fn registry_keeps_library_alive_after_plugin_handle_is_dropped() {
    // 先加载插件、安装进注册表，然后 drop 掉 LoadedPlugin；
    // 工厂闭包/材料通过 Arc<PluginInner> 保活动态库，之后创建/使用材料必须仍可用。
    let registry = {
        let plugin = LoadedPlugin::load(&my_damper_path()).unwrap();
        let mut reg = Registry::new();
        plugin.install(&mut reg).unwrap();
        reg
    };
    let mut m = registry
        .create_uniaxial("MyDamper", &Params::new())
        .unwrap();
    let mut m2 = m.clone_box();
    m.set_trial_strain(0.01, 0.0).unwrap();
    m.commit_state().unwrap();
    m.set_trial_strain(-0.005, 0.0).unwrap();
    let (_, stress, tangent) = formula(0.01, formula(0.0, 0.0, 0.01).0, -0.005);
    assert_eq!(m.stress(), stress);
    assert_eq!(m.tangent(), tangent);
    m2.set_trial_strain(0.02, 0.0).unwrap();
    assert_eq!(m2.stress(), formula(0.0, 0.0, 0.02).1);
}

#[test]
fn string_material_factory_and_material_are_send_sync() {
    fn assert_send<T: Send>() {}
    fn assert_send_sync<T: Send + Sync>() {}
    assert_send::<Box<dyn UniaxialMaterial>>();
    assert_send_sync::<Registry>();
    assert_send_sync::<LoadedPlugin>();
    // 材料可跨线程移动（同一句柄不并发访问）
    let plugin = LoadedPlugin::load(&my_damper_path()).unwrap();
    let mut m = plugin.create_uniaxial("MyDamper").unwrap();
    let handle = std::thread::spawn(move || {
        m.set_trial_strain(0.01, 0.0).unwrap();
        (m.stress(), m.tangent())
    });
    let (stress, tangent) = handle.join().unwrap();
    let (_, want_s, want_t) = formula(0.0, 0.0, 0.01);
    assert_eq!(stress, want_s);
    assert_eq!(tangent, want_t);
}

#[test]
fn bad_abi_plugin_reports_version_mismatch() {
    let err = LoadedPlugin::load(&bad_abi_path())
        .err()
        .expect("bad-abi must be rejected");
    assert!(
        matches!(err, FeaError::AbiMismatch { got: 999, want: 1 }),
        "expected AbiMismatch {{ got: 999, want: 1 }}, got {err:?}"
    );
    assert_eq!(err.code(), "abiMismatch");
    let msg = err.to_string();
    assert!(msg.contains("999"), "{msg}");
    assert!(msg.contains("1"), "{msg}");
    assert!(msg.contains("ABI mismatch"), "{msg}");
}

#[test]
fn bad_short_abi_plugin_is_rejected_before_full_table_read() {
    // bad-short-abi 返回只有公共前缀（16 B）且 size = 8 的短表：宿主必须在前缀校验阶段
    // 拒绝（AbiMismatch { got: 0, want: 1 }），不得按完整 FeajsPluginV1（48 B）越界读取。
    let err = LoadedPlugin::load(&bad_short_abi_path())
        .err()
        .expect("bad-short-abi must be rejected");
    assert!(
        matches!(err, FeaError::AbiMismatch { got: 0, want: 1 }),
        "expected AbiMismatch {{ got: 0, want: 1 }}, got {err:?}"
    );
    assert_eq!(err.code(), "abiMismatch");
    let msg = err.to_string();
    assert!(msg.contains("ABI mismatch"), "{msg}");
}

#[test]
fn bad_clone_plugin_loads_but_clone_box_panics_on_null_clone() {
    // 外形合法（全部必需函数指针非空、clone 存在）但 clone() 返回 null：加载成功，
    // 运行 clone_box 时按 ABI 契约违约 panic（消息含 clone）。用 catch_unwind 显式捕获以
    // 避免仅依赖 should_panic 且可同时验证加载/创建阶段正常。
    let plugin = LoadedPlugin::load(&bad_clone_path()).expect("bad-clone loads");
    assert_eq!(plugin.plugin_name(), "bad-clone");
    assert_eq!(plugin.material_names(), vec!["BadClone".to_string()]);
    let mat = plugin.create_uniaxial("BadClone").expect("create BadClone");
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let _ = mat.clone_box();
    }));
    let payload = result.expect_err("clone_box must panic on null clone");
    let msg = payload
        .downcast_ref::<String>()
        .map(String::as_str)
        .or_else(|| payload.downcast_ref::<&str>().copied())
        .unwrap_or("");
    assert!(
        msg.contains("clone"),
        "panic message must mention clone: {msg:?}"
    );
    assert!(msg.contains("ABI violation"), "{msg:?}");
}

#[test]
fn non_finite_strain_and_rate_are_rejected_before_plugin_call() {
    let plugin = LoadedPlugin::load(&my_damper_path()).unwrap();
    let mut m = plugin.create_uniaxial("MyDamper").unwrap();
    for (strain, rate) in [
        (f64::NAN, 0.0),
        (f64::INFINITY, 0.0),
        (0.01, f64::NAN),
        (0.01, f64::NEG_INFINITY),
    ] {
        let err = m.set_trial_strain(strain, rate).err().unwrap();
        assert_eq!(err.code(), "nonFinite", "{err:?}");
    }
    // 失败调用未改变状态
    assert_eq!(m.strain(), 0.0);
    assert_eq!(m.stress(), 0.0);
}
