// SPDX-License-Identifier: MIT OR Apache-2.0
//! L2 · Moment–curvature — `FiberSection2D`(Concrete01+Steel01) + `ZeroLengthSection` +
//! `DisplacementControl`，端到端对拍 `tests/golden/L2_moment_curvature.json`
//! （oracle: openseespy 3.8.0；Concrete01 −4/−0.002/−0.5/−0.02，Steel01 60/29000/0.01，
//! 24×24 矩形 10×1 + 上下各 3 根 A=0.6 @ y=±9；轴压 −100 后 30 步 dK=2e-5）。

use feajs_api::{Algorithm, Constant, Integrator, Session};
use feajs_materials::{
    rect_patch_fibers, straight_layer_fibers, Concrete01, FiberSection2D, Steel01,
};
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L2_moment_curvature.json"
    ))
    .expect("tests/golden/L2_moment_curvature.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

const TOL: f64 = 1e-9;

fn build() -> Session {
    let conc = Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap();
    let steel = Steel01::new(60.0, 29000.0, 0.01).unwrap();
    let mut fibers = rect_patch_fibers(-12.0, -12.0, 12.0, 12.0, 10, 1, Box::new(conc)).unwrap();
    fibers.extend(
        straight_layer_fibers(3, 0.6, &[9.0], &[-9.0, 0.0, 9.0], Box::new(steel.clone())).unwrap(),
    );
    fibers.extend(
        straight_layer_fibers(3, 0.6, &[-9.0], &[-9.0, 0.0, 9.0], Box::new(steel)).unwrap(),
    );
    let sec = FiberSection2D::new(fibers).unwrap();
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_zero_length_section(1, 2, Box::new(sec)).unwrap();
    m
}

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: TOL,
        max_iter: 20,
    }
}

#[test]
fn moment_curvature_matches_golden() {
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap_or(1e-6);
    let atol = g["tolerance"]["atol"].as_f64().unwrap_or(1e-9);

    let mut m = build();
    // 轴压 −100：Constant 序列（每步 factor 恒 1）；LoadControl 1.0 只让伪时间 +1，不影响恒载
    let p_axial = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p_axial, 2, vec![-100.0, 0.0, 0.0]).unwrap();
    let stats = m
        .run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::LoadControl { step: 1.0 },
            newton(),
        )
        .unwrap();
    assert_eq!(stats.steps, 1);

    let g_ux = g["values"]["axial"]["ux"].as_f64().unwrap();
    let g_n = g["values"]["axial"]["N"].as_f64().unwrap();
    let ux0 = m.node_disp(2).unwrap()[0];
    assert!(
        close(ux0, g_ux, rtol, atol),
        "axial ux = {ux0} vs golden {g_ux}"
    );
    let bf = m.basic_force(1).unwrap();
    assert!(
        close(bf[0], g_n, rtol, atol),
        "axial N = {} vs {g_n}",
        bf[0]
    );

    // 参考弯矩：Linear 序列 unit Mz=1（默认 plain_pattern 即 LinearSeries factor 1）
    let p_m = m.plain_pattern();
    m.nodal_load(p_m, 2, vec![0.0, 0.0, 1.0]).unwrap();

    let steps = g["values"]["steps"].as_array().unwrap();
    let integrator = Integrator::DisplacementControl {
        node: 2,
        dof: 2, // rz（ndm=2, ndf=3）
        step: 2e-5,
    };
    for (k, w) in steps.iter().enumerate() {
        let st = m
            .run_with(SolverKind::BandGeneral, 1, integrator, newton())
            .unwrap();
        assert_eq!(st.steps, 1, "step {}", k + 1);
        let disp = m.node_disp(2).unwrap();
        let bf = m.basic_force(1).unwrap();
        let (gk, gm, gu) = (
            w["kappa"].as_f64().unwrap(),
            w["M"].as_f64().unwrap(),
            w["ux"].as_f64().unwrap(),
        );
        assert!(
            close(disp[2], gk, rtol, atol),
            "step {}: kappa = {} vs golden {gk}",
            k + 1,
            disp[2]
        );
        assert!(
            close(bf[1], gm, rtol, atol),
            "step {}: M = {} vs golden {gm}",
            k + 1,
            bf[1]
        );
        assert!(
            close(disp[0], gu, rtol, atol),
            "step {}: ux = {} vs golden {gu}",
            k + 1,
            disp[0]
        );
        // 伪时间 t = 荷载因子 = 外加参考弯矩（1.0）的倍数 → t ≈ M
        assert!(
            (st.time - gm).abs() < 1e-6,
            "step {}: t = {} vs M {gm}",
            k + 1,
            st.time
        );
    }
    // 末步：M ≈ 3286.64，κ = 6e-4
    assert!((m.time - 3286.643665746356).abs() < 1e-6);
    assert!((m.node_disp(2).unwrap()[2] - 6e-4).abs() < 1e-15);
    // 反力：受控 dof 上 M 反力；自由 uy 无刚度已固定 → 0
    let r = m.reactions();
    assert!(r[1].abs() < 1e-9);
}

#[test]
fn displacement_control_errors_and_rollback() {
    let mut m = build();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.0, 0.0, 1.0]).unwrap();
    let integrator = Integrator::DisplacementControl {
        node: 2,
        dof: 2,
        step: 2e-5,
    };

    // Linear 算法不支持 DC → badArgs
    assert_eq!(
        m.run_with(SolverKind::BandGeneral, 1, integrator, Algorithm::Linear)
            .unwrap_err()
            .code(),
        "badArgs"
    );
    // 受控 dof 固定 → badArgs（node 1 全固定）
    assert_eq!(
        m.run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::DisplacementControl {
                node: 1,
                dof: 2,
                step: 1e-3
            },
            newton(),
        )
        .unwrap_err()
        .code(),
        "badArgs"
    );
    // 节点不存在 → notFound
    assert_eq!(
        m.run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::DisplacementControl {
                node: 99,
                dof: 2,
                step: 1e-3
            },
            newton(),
        )
        .unwrap_err()
        .code(),
        "notFound"
    );
    // step 0 → badArgs；NaN → nonFinite
    assert_eq!(
        m.run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::DisplacementControl {
                node: 2,
                dof: 2,
                step: 0.0
            },
            newton(),
        )
        .unwrap_err()
        .code(),
        "badArgs"
    );
    assert_eq!(
        m.run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::DisplacementControl {
                node: 2,
                dof: 2,
                step: f64::NAN
            },
            newton(),
        )
        .unwrap_err()
        .code(),
        "nonFinite"
    );
    // dof 越界 → badArgs
    assert_eq!(
        m.run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::DisplacementControl {
                node: 2,
                dof: 5,
                step: 1e-3
            },
            newton(),
        )
        .unwrap_err()
        .code(),
        "badArgs"
    );

    // 不收敛（max_iter=1）→ convergence，状态与 time 回滚
    let before_disp = m.node_disp(2).unwrap();
    let before_time = m.time;
    let bad = Algorithm::NewtonRaphson {
        tol: TOL,
        max_iter: 1,
    };
    let err = m
        .run_with(SolverKind::BandGeneral, 1, integrator, bad)
        .unwrap_err();
    assert_eq!(err.code(), "convergence");
    assert_eq!(m.node_disp(2).unwrap(), before_disp);
    assert_eq!(m.time, before_time);

    // 之后用正常算法成功
    let st = m
        .run_with(SolverKind::BandGeneral, 1, integrator, newton())
        .unwrap();
    assert!(st.iterations[0] >= 1);
    assert!((m.node_disp(2).unwrap()[2] - 2e-5).abs() < 1e-12);
}

#[test]
fn a_run_of_three_steps_accumulates_iterations() {
    let mut m = build();
    let p_axial = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p_axial, 2, vec![-100.0, 0.0, 0.0]).unwrap();
    let p_m = m.plain_pattern();
    m.nodal_load(p_m, 2, vec![0.0, 0.0, 1.0]).unwrap();
    let st = m
        .run_with(
            SolverKind::BandGeneral,
            3,
            Integrator::DisplacementControl {
                node: 2,
                dof: 2,
                step: 2e-5,
            },
            newton(),
        )
        .unwrap();
    assert_eq!(st.steps, 3);
    assert_eq!(st.iterations.len(), 3);
    let g = golden();
    let g3 = g["values"]["steps"][2]["M"].as_f64().unwrap();
    assert!(close(m.basic_force(1).unwrap()[1], g3, 1e-6, 1e-9));
}
