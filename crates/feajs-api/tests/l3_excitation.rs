// SPDX-License-Identifier: MIT OR Apache-2.0
//! L3 · 地震动激励与时程序列 / loadConst / setTime（M3-03）—— 端到端对拍 `tests/golden/L3_excitation.json`
//! （oracle: openseespy 3.8.0）。
//!
//! 6 个 golden case：`sdof_path` / `sdof_trig`（SDOF + `UniformExcitation`，`Path`/`Trig` 序列）；
//! `beam_nodal_dir2`（悬臂梁 + 节点质量 0.1，dir 2）；`truss_elem_dir1`（Truss 单元质量 A=2 rho=0.02，
//! m=0.04，dir 1）；`static_loadconst` / `static_settime`（静力 `loadConst` / `setTime` 语义）。
//! 另：`beam_element_mass_uniform_excitation_uses_full_M` 锁定 fea.js 的 `−(M·r)` 语义
//! （OpenSees 3.8 对梁单元质量给 `−2·M_el·r`，见 spec M3-03 §5，不跟随）。

use feajs_api::{Algorithm, Constant, Linear, Newmark, Path, Session, Trig};
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L3_excitation.json"
    ))
    .expect("tests/golden/L3_excitation.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn check_transient(m: &mut Session, node: i32, ndf: usize, g: &serde_json::Value, key: &str) {
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let want = &g["values"][key];
    let dt = want["dt"].as_f64().unwrap();
    let t_w = want["t"].as_array().unwrap();
    let r_w = want["r"].as_array().unwrap();
    let nm = Newmark::default();
    for k in 0..r_w.len() {
        let st = m
            .run_transient(SolverKind::BandGeneral, 1, dt, nm, Algorithm::Linear)
            .unwrap_or_else(|e| panic!("{key} step {}: {e}", k + 1));
        let tw = t_w[k].as_f64().unwrap();
        assert!(
            close(st.time, tw, rtol, atol),
            "{key} step {}: t {} vs {tw}",
            k + 1,
            st.time
        );
        let u = m.node_disp(node).unwrap();
        let v = m.node_vel(node).unwrap();
        let a = m.node_accel(node).unwrap();
        let row = r_w[k].as_array().unwrap();
        assert_eq!(row.len(), 3 * ndf, "{key}: record width");
        for d in 0..ndf {
            let (uw, vw, aw) = (
                row[3 * d].as_f64().unwrap(),
                row[3 * d + 1].as_f64().unwrap(),
                row[3 * d + 2].as_f64().unwrap(),
            );
            assert!(
                close(u[d], uw, rtol, atol),
                "{key} step {} dof {d}: u {} vs {uw}",
                k + 1,
                u[d]
            );
            assert!(
                close(v[d], vw, rtol, atol),
                "{key} step {} dof {d}: v {} vs {vw}",
                k + 1,
                v[d]
            );
            assert!(
                close(a[d], aw, rtol, atol),
                "{key} step {} dof {d}: a {} vs {aw}",
                k + 1,
                a[d]
            );
        }
    }
}

fn sdof() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    m
}

#[test]
fn sdof_uniform_excitation_path_and_trig_match_golden() {
    let g = golden();
    // Path：dt=0.05, values=[0,1,2,1,0,−1], factor=2
    let mut m = sdof();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    let path = Path::new(0.05, vec![0.0, 1.0, 2.0, 1.0, 0.0, -1.0], 2.0, 0.0, false).unwrap();
    m.add_uniform_excitation(0, Box::new(path)).unwrap();
    check_transient(&mut m, 2, 2, &g, "sdof_path");
    // 首步闭式：a_g = 2·1.0 = 2 → P = −m·a_g = −2 → u1 = −2/(100+1600) = −1/850
    let u1 = g["values"]["sdof_path"]["r"][0][0].as_f64().unwrap();
    assert!(close(u1, -1.0 / 850.0, 1e-13, 1e-15), "u1 = {u1}");
    assert!(close(
        m.node_disp(2).unwrap()[0],
        g["values"]["sdof_path"]["r"][11][0].as_f64().unwrap(),
        1e-9,
        1e-12
    ));

    // Trig：tStart=0, tEnd=0.5, period=0.4, factor=2, shift=0.3, zeroShift=0.5
    let mut m = sdof();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    let trig = Trig::new(0.0, 0.5, 0.4, 2.0, 0.3, 0.5).unwrap();
    m.add_uniform_excitation(0, Box::new(trig)).unwrap();
    check_transient(&mut m, 2, 2, &g, "sdof_trig");
    // 首步：t=0.05 → a_g = 0.5 + 2·sin(2π·0.05/0.4 + φ)，φ = 0.3 − (0.4/2π)·asin(0.25)
    let phi = 0.3 - (0.4 / (2.0 * std::f64::consts::PI)) * (0.25_f64).asin();
    let ag = 0.5 + 2.0 * (2.0 * std::f64::consts::PI * 0.05 / 0.4 + phi).sin();
    let u1 = g["values"]["sdof_trig"]["r"][0][0].as_f64().unwrap();
    assert!(
        close(u1, -ag / 1700.0, 1e-13, 1e-15),
        "u1 = {u1} vs {}",
        -ag / 1700.0
    );
}

#[test]
fn beam_nodal_and_truss_element_mass_uniform_match_golden() {
    let g = golden();
    // 悬臂梁（无单元质量）+ 节点质量 uy=0.1，dir 2（uy）
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.set_node_mass(2, &[0.0, 0.1, 0.0]).unwrap();
    m.add_beam2d(1, 2, 1.0, 100.0, 0.01).unwrap();
    m.add_uniform_excitation(1, Box::new(Constant::new(1.0)))
        .unwrap();
    check_transient(&mut m, 2, 3, &g, "beam_nodal_dir2");
    // 首步闭式：K_eff = [[12+160,−6],[−6,4]]（a0·m=160）→ uy = −0.1·4/556? 直接对拍 golden 已覆盖；
    // 这里再核 uy 符号与量级：uy1 < 0
    let uy1 = g["values"]["beam_nodal_dir2"]["r"][0][3].as_f64().unwrap();
    assert!(uy1 < 0.0);

    // Truss A=2, rho=0.02（m=0.04，集中 M22=0.02；K=200），dir 1
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss_with_mass(
        1,
        2,
        2.0,
        Box::new(Elastic::new(100.0).unwrap()),
        0.02,
        false,
    )
    .unwrap();
    m.add_uniform_excitation(0, Box::new(Constant::new(1.0)))
        .unwrap();
    check_transient(&mut m, 2, 2, &g, "truss_elem_dir1");
    // 首步闭式：F = −(M r) = −0.02 → u1 = −0.02/(200 + 1600·0.02) = −0.02/232 = −8.620689655172414e-5
    let u1 = g["values"]["truss_elem_dir1"]["r"][0][0].as_f64().unwrap();
    assert!(close(u1, -0.02 / 232.0, 1e-13, 1e-15), "u1 = {u1}");
}

#[test]
fn static_loadconst_and_settime_match_golden() {
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    // loadConst：Linear 序列 F=1，LoadControl 0.5
    let mut m = sdof();
    let p = m.plain_pattern_with(Box::new(Linear::default()));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    let want = &g["values"]["static_loadconst"];
    let ts = want["t"].as_array().unwrap();
    let fs = want["f"].as_array().unwrap();
    for k in 0..2 {
        let st = m
            .run_static_with(SolverKind::BandGeneral, 1, 0.5, Algorithm::Linear)
            .unwrap();
        let f = 100.0 * m.node_disp(2).unwrap()[0];
        assert!(
            close(st.time, ts[k].as_f64().unwrap(), rtol, atol),
            "t[{k}]"
        );
        assert!(
            close(f, fs[k].as_f64().unwrap(), rtol, atol),
            "f[{k}] = {f}"
        );
    }
    m.load_const(Some(0.0)).unwrap();
    assert_eq!(m.time, 0.0);
    for k in 2..4 {
        let st = m
            .run_static_with(SolverKind::BandGeneral, 1, 0.5, Algorithm::Linear)
            .unwrap();
        let f = 100.0 * m.node_disp(2).unwrap()[0];
        assert!(
            close(st.time, ts[k].as_f64().unwrap(), rtol, atol),
            "t[{k}]"
        );
        assert!(
            close(f, fs[k].as_f64().unwrap(), rtol, atol),
            "f[{k}] = {f}"
        );
    }

    // setTime
    let mut m = sdof();
    let p = m.plain_pattern_with(Box::new(Linear::default()));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    let want = &g["values"]["static_settime"];
    let ts = want["t"].as_array().unwrap();
    let fs = want["f"].as_array().unwrap();
    let st = m
        .run_static_with(SolverKind::BandGeneral, 1, 0.5, Algorithm::Linear)
        .unwrap();
    assert!(close(st.time, ts[0].as_f64().unwrap(), rtol, atol));
    assert!(close(
        100.0 * m.node_disp(2).unwrap()[0],
        fs[0].as_f64().unwrap(),
        rtol,
        atol
    ));
    m.set_time(2.0).unwrap();
    assert_eq!(m.time, 2.0);
    let st = m
        .run_static_with(SolverKind::BandGeneral, 1, 0.5, Algorithm::Linear)
        .unwrap();
    assert!(close(st.time, ts[1].as_f64().unwrap(), rtol, atol));
    assert!(close(
        100.0 * m.node_disp(2).unwrap()[0],
        fs[1].as_f64().unwrap(),
        rtol,
        atol
    ));
}

#[test]
fn beam_element_mass_uniform_excitation_uses_full_m() {
    // fea.js 语义：P_eff = −(M·r)·a_g（含梁单元质量；OpenSees 3.8 的梁单元质量给 2×，不跟随）。
    // 悬臂梁 A=1,E=100,I=0.01,rho=0.02（m=0.02，集中质量：平动 0.01/节点），节点 2 无节点质量；
    // dir 2（uy）→ F_node2 = [0, −0.01, 0]；K_eff = [[12+16, −6],[−6, 4]] → uy = −0.01·4/76 = −1/1900，rz = −0.01·6/76 = −3/3800。
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d_with_mass(1, 2, 1.0, 100.0, 0.01, false, 0.02, false)
        .unwrap();
    m.add_uniform_excitation(1, Box::new(Constant::new(1.0)))
        .unwrap();
    m.run_transient(
        SolverKind::BandGeneral,
        1,
        0.05,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    let d = m.node_disp(2).unwrap();
    assert!(close(d[1], -1.0 / 1900.0, 1e-12, 1e-15), "uy = {}", d[1]);
    assert!(close(d[2], -3.0 / 3800.0, 1e-12, 1e-15), "rz = {}", d[2]);
}

#[test]
fn excitation_and_time_api_validation() {
    let mut m = sdof();
    // 方向越界（ndm=2 → dir 0/1 合法，2 越界）
    let e = m
        .add_uniform_excitation(2, Box::new(Constant::new(1.0)))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    // 负时间/NaN
    assert_eq!(
        m.load_const(Some(f64::NAN)).unwrap_err().code(),
        "nonFinite"
    );
    assert_eq!(m.set_time(f64::INFINITY).unwrap_err().code(), "nonFinite");
    m.set_time(1.5).unwrap();
    assert_eq!(m.time, 1.5);
    // loadConst 只冻结调用时已存在的模式（Plain / UniformExcitation）；不传 time → time 不变
    let p = m.plain_pattern_with(Box::new(Linear::default()));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m.add_uniform_excitation(0, Box::new(Constant::new(1.0)))
        .unwrap();
    m.load_const(None).unwrap();
    assert_eq!(m.time, 1.5);
    assert_eq!(m.patterns[0].frozen, Some(1.5));
    assert_eq!(m.uniform_excitations[0].frozen, Some(1.5));
    m.set_time(3.0).unwrap();
    m.load_const(Some(0.25)).unwrap();
    assert_eq!(m.time, 0.25);
    assert_eq!(m.patterns[0].frozen, Some(1.5));
    assert_eq!(m.uniform_excitations[0].frozen, Some(1.5));
    // Path / Trig 校验
    assert_eq!(
        Path::new(0.0, vec![1.0], 1.0, 0.0, false)
            .unwrap_err()
            .code(),
        "badArgs"
    );
    assert_eq!(
        Trig::new(0.0, 1.0, 0.0, 1.0, 0.0, 0.0).unwrap_err().code(),
        "badArgs"
    );
    assert_eq!(
        Trig::new(1.0, 0.0, 1.0, 1.0, 0.0, 0.0).unwrap_err().code(),
        "badArgs"
    );
    assert_eq!(
        Trig::new(0.0, 1.0, 1.0, 0.0, 0.0, 1.0).unwrap_err().code(),
        "badArgs"
    );
    assert_eq!(
        Trig::new(0.0, 1.0, 1.0, 1.0, 0.0, 2.0).unwrap_err().code(),
        "badArgs"
    );
}

#[test]
fn loadconst_new_patterns_and_uniform_combos() {
    // 1) loadConst 冻结调用时已存在的模式；之后新增的 Plain 模式不冻结（与 OpenSees 一致）
    let mut m = sdof();
    let p0 = m.plain_pattern_with(Box::new(Linear::default()));
    m.nodal_load(p0, 2, vec![1.0, 0.0]).unwrap();
    m.run_static_with(SolverKind::BandGeneral, 2, 0.5, Algorithm::Linear)
        .unwrap(); // t=1, f=1
    m.load_const(None).unwrap(); // 冻结 p0 @ t=1
    let p1 = m.plain_pattern_with(Box::new(Linear::default()));
    m.nodal_load(p1, 2, vec![1.0, 0.0]).unwrap();
    let st = m
        .run_static_with(SolverKind::BandGeneral, 1, 0.5, Algorithm::Linear)
        .unwrap(); // t=1.5
    assert!((st.time - 1.5).abs() < 1e-12);
    // p0 冻结 f=1；p1 未冻结按 t=1.5 → 合计 2.5 → u = 0.025
    let u = m.node_disp(2).unwrap()[0];
    assert!((u - 0.025).abs() < 1e-12, "u = {u}");
    assert_eq!(m.patterns[0].frozen, Some(1.0));
    assert_eq!(m.patterns[1].frozen, None);

    // 2) 多激励叠加 + Rayleigh：NewtonRaphson 与 Linear 一致（线性体系）；阻尼改变结果
    let build = |rayleigh: (f64, f64)| -> Session {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[1.0, 0.0]).unwrap();
        m.fix_node(1, &[0, 1]).unwrap();
        m.fix_node(2, &[1]).unwrap();
        m.set_node_mass(2, &[1.0, 0.0]).unwrap();
        m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
            .unwrap();
        m.set_rayleigh(rayleigh.0, rayleigh.1).unwrap();
        let path = Path::new(0.05, vec![0.0, 1.0, 2.0, 1.0, 0.0, -1.0], 2.0, 0.0, false).unwrap();
        m.add_uniform_excitation(0, Box::new(path)).unwrap();
        m.add_uniform_excitation(0, Box::new(Constant::new(0.25)))
            .unwrap();
        m
    };
    let mut a = build((0.2, 0.01));
    let mut b = build((0.2, 0.01));
    let sa = a
        .run_transient(
            SolverKind::BandGeneral,
            5,
            0.05,
            Newmark::default(),
            Algorithm::Linear,
        )
        .unwrap();
    let sb = b
        .run_transient(
            SolverKind::BandGeneral,
            5,
            0.05,
            Newmark::default(),
            Algorithm::NewtonRaphson {
                tol: 1e-10,
                max_iter: 30,
            },
        )
        .unwrap();
    let ua = a.node_disp(2).unwrap()[0];
    let ub = b.node_disp(2).unwrap()[0];
    assert!((ua - ub).abs() < 1e-10, "linear {ua} vs newton {ub}");
    assert_eq!(sa.steps, 5);
    assert_eq!(sb.steps, 5);
    let mut c = build((0.0, 0.0));
    c.run_transient(
        SolverKind::BandGeneral,
        5,
        0.05,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    let uc = c.node_disp(2).unwrap()[0];
    assert!((ua - uc).abs() > 1e-6, "rayleigh effect: {ua} vs {uc}");

    // 3) DisplacementControl + UniformExcitation（Linear 序列 a_g = t → P = −t·M22 = −t，dP/dt = −1）：
    //    SDOF 控制 ux = 0.01 → 平衡 100·0.01 = −t → t = −1
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    m.add_uniform_excitation(0, Box::new(Linear::default()))
        .unwrap();
    let st = m
        .run_displacement_control(
            SolverKind::BandGeneral,
            1,
            2,
            0,
            0.01,
            Algorithm::NewtonRaphson {
                tol: 1e-10,
                max_iter: 20,
            },
        )
        .unwrap();
    assert!((m.node_disp(2).unwrap()[0] - 0.01).abs() < 1e-12);
    assert!((st.time + 1.0).abs() < 1e-8, "t = {}", st.time);
}
