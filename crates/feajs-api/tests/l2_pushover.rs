// SPDX-License-Identifier: MIT OR Apache-2.0
//! L2 · Pushover — `DispBeamColumn2D`（纤维截面 Concrete01+Steel01，Lobatto/Legendre 5 点）+
//! `DisplacementControl`，端到端对拍 `tests/golden/L2_pushover.json`（oracle: openseespy 3.8.0）。
//!
//! 柱：竖向悬臂 (0,0)-(0,100)，底固支；截面 20×20 Concrete01 RectPatch 10×1 + 上下 3 根 A=0.8 @ y=±8；
//! 轴压 −80 后侧向位移控制 ux(2) 每步 0.05，共 80 步（4.0）。

use feajs_api::{Algorithm, Constant, IntegrationRule, Integrator, Session};
use feajs_materials::{
    rect_patch_fibers, straight_layer_fibers, Concrete01, FiberSection2D, Steel01,
};
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L2_pushover.json"
    ))
    .expect("tests/golden/L2_pushover.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn build(rule: IntegrationRule) -> Session {
    let conc = Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap();
    let steel = Steel01::new(60.0, 29000.0, 0.01).unwrap();
    let mut fibers = rect_patch_fibers(-10.0, -10.0, 10.0, 10.0, 10, 1, Box::new(conc)).unwrap();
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
    m.add_disp_beam2d(1, 2, Box::new(sec), rule).unwrap();
    m
}

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 30,
    }
}

fn pushover(rule: IntegrationRule, key: &str) {
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let want = &g["values"][key];

    let mut m = build(rule);

    // 1) 轴压 −80（Constant 序列）
    let p_axial = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p_axial, 2, vec![0.0, -80.0, 0.0]).unwrap();
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
    let d0 = m.node_disp(2).unwrap();
    let r0 = m.reactions();
    let ax = &want["axial"];
    for (i, name) in ["ux", "uy", "rz"].iter().enumerate() {
        let w = ax[*name].as_f64().unwrap();
        assert!(
            close(d0[i], w, rtol, atol),
            "axial {name}: {} vs {w}",
            d0[i]
        );
    }
    for (i, name) in ["R1x", "R1y", "R1z"].iter().enumerate() {
        let w = ax[*name].as_f64().unwrap();
        assert!(
            close(r0[i], w, rtol, atol),
            "axial {name}: {} vs {w}",
            r0[i]
        );
    }

    // 2) 侧向参考 Fx=1（Linear）+ DisplacementControl ux(2) step 0.05
    let p_lat = m.plain_pattern();
    m.nodal_load(p_lat, 2, vec![1.0, 0.0, 0.0]).unwrap();
    let integrator = Integrator::DisplacementControl {
        node: 2,
        dof: 0,
        step: 0.05,
    };
    let steps = want["steps"].as_array().unwrap();
    assert_eq!(steps.len(), 80);
    for (k, w) in steps.iter().enumerate() {
        let st = m
            .run_with(SolverKind::BandGeneral, 1, integrator, newton())
            .unwrap();
        let d = m.node_disp(2).unwrap();
        let r = m.reactions();
        let bf = m.basic_force(1).unwrap();
        let bd = m.basic_deformation(1).unwrap();
        let get = |key: &str| w[key].as_f64().unwrap();
        let n = k + 1;
        assert!(
            close(d[0], get("ux"), rtol, atol),
            "step {n}: ux {} vs {}",
            d[0],
            get("ux")
        );
        assert!(
            close(d[1], get("uy"), rtol, atol),
            "step {n}: uy {} vs {}",
            d[1],
            get("uy")
        );
        assert!(
            close(d[2], get("rz"), rtol, atol),
            "step {n}: rz {} vs {}",
            d[2],
            get("rz")
        );
        assert!(
            close(r[0], get("R1x"), rtol, atol),
            "step {n}: R1x {} vs {}",
            r[0],
            get("R1x")
        );
        assert!(
            close(r[1], get("R1y"), rtol, atol),
            "step {n}: R1y {} vs {}",
            r[1],
            get("R1y")
        );
        assert!(
            close(r[2], get("R1z"), rtol, atol),
            "step {n}: R1z {} vs {}",
            r[2],
            get("R1z")
        );
        assert!(
            close(st.time, get("t"), rtol, atol),
            "step {n}: t {} vs {}",
            st.time,
            get("t")
        );
        assert!(
            close(bf[0], get("N"), rtol, atol),
            "step {n}: N {} vs {}",
            bf[0],
            get("N")
        );
        assert!(
            close(bf[1], get("Mi"), rtol, atol),
            "step {n}: Mi {} vs {}",
            bf[1],
            get("Mi")
        );
        assert!(
            close(bf[2], get("Mj"), rtol, atol),
            "step {n}: Mj {} vs {}",
            bf[2],
            get("Mj")
        );
        assert!(
            close(bd[0], get("delta"), rtol, atol),
            "step {n}: delta {} vs {}",
            bd[0],
            get("delta")
        );
        assert!(
            close(bd[1], get("ti"), rtol, atol),
            "step {n}: ti {} vs {}",
            bd[1],
            get("ti")
        );
        assert!(
            close(bd[2], get("tj"), rtol, atol),
            "step {n}: tj {} vs {}",
            bd[2],
            get("tj")
        );
    }
    // 末态一致性
    assert!((m.node_disp(2).unwrap()[0] - 4.0).abs() < 1e-9);
    let last_mi = steps[79]["Mi"].as_f64().unwrap();
    assert!(close(m.basic_force(1).unwrap()[1], last_mi, rtol, atol));
}

#[test]
fn pushover_lobatto_matches_golden() {
    pushover(IntegrationRule::Lobatto { points: 5 }, "lobatto");
}

#[test]
fn pushover_legendre_matches_golden() {
    pushover(IntegrationRule::Legendre { points: 5 }, "legendre");
}

#[test]
fn section_queries_and_errors() {
    let mut m = build(IntegrationRule::Lobatto { points: 5 });
    let p_axial = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p_axial, 2, vec![0.0, -80.0, 0.0]).unwrap();
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
    let p_lat = m.plain_pattern();
    m.nodal_load(p_lat, 2, vec![1.0, 0.0, 0.0]).unwrap();
    let integrator = Integrator::DisplacementControl {
        node: 2,
        dof: 0,
        step: 0.05,
    };
    m.run_with(SolverKind::BandGeneral, 3, integrator, newton())
        .unwrap();

    let sf = m.section_force(1).unwrap();
    let sd = m.section_deformation(1).unwrap();
    assert_eq!(sf.len(), 10);
    assert_eq!(sd.len(), 10);
    // Lobatto-5 权重；basicForce 由截面力积分得到：N = Σw N_k，Mi = Σw M_k (6ξ−4)
    let s = (3.0f64 / 7.0).sqrt();
    let pts = [0.0, 0.5 - 0.5 * s, 0.5, 0.5 + 0.5 * s, 1.0];
    let w = [
        1.0 / 20.0,
        49.0 / 180.0,
        16.0 / 45.0,
        49.0 / 180.0,
        1.0 / 20.0,
    ];
    let sum_n: f64 = (0..5).map(|k| w[k] * sf[2 * k]).sum();
    let sum_mi: f64 = (0..5)
        .map(|k| w[k] * sf[2 * k + 1] * (6.0 * pts[k] - 4.0))
        .sum();
    let bf = m.basic_force(1).unwrap();
    assert!((sum_n - bf[0]).abs() < 1e-8, "N {sum_n} vs {}", bf[0]);
    assert!((sum_mi - bf[1]).abs() < 1e-6, "Mi {sum_mi} vs {}", bf[1]);
    // ε0 沿杆长常数
    for k in 1..5 {
        assert!((sd[2 * k] - sd[0]).abs() < 1e-15);
    }

    // 无截面单元查询 → unimplemented
    let mut m2 = Session::new(2, 2).unwrap();
    m2.add_node(1, &[0.0, 0.0]).unwrap();
    m2.add_node(2, &[1.0, 0.0]).unwrap();
    m2.add_truss(
        1,
        2,
        1.0,
        Box::new(feajs_materials::Elastic::new(1.0).unwrap()),
    )
    .unwrap();
    assert_eq!(m2.section_force(1).unwrap_err().code(), "unimplemented");
    assert_eq!(
        m2.section_deformation(1).unwrap_err().code(),
        "unimplemented"
    );
    assert_eq!(m2.section_force(99).unwrap_err().code(), "notFound");

    // 添加错误：ndf=2 模型 / 零长度 / 缺节点
    assert_eq!(
        m2.add_disp_beam2d(
            1,
            2,
            Box::new(
                FiberSection2D::new(vec![(
                    0.0,
                    0.0,
                    1.0,
                    Box::new(feajs_materials::Elastic::new(1.0).unwrap())
                )])
                .unwrap()
            ),
            IntegrationRule::Legendre { points: 3 },
        )
        .unwrap_err()
        .code(),
        "badArgs"
    );
    let sec = FiberSection2D::new(vec![(
        0.0,
        0.0,
        1.0,
        Box::new(feajs_materials::Elastic::new(1.0).unwrap()),
    )])
    .unwrap();
    let mut m3 = Session::new(2, 3).unwrap();
    m3.add_node(1, &[0.0, 0.0]).unwrap();
    m3.add_node(2, &[0.0, 0.0]).unwrap();
    assert_eq!(
        m3.add_disp_beam2d(1, 2, Box::new(sec), IntegrationRule::Legendre { points: 3 })
            .unwrap_err()
            .code(),
        "badArgs"
    );
    let sec2 = FiberSection2D::new(vec![(
        0.0,
        0.0,
        1.0,
        Box::new(feajs_materials::Elastic::new(1.0).unwrap()),
    )])
    .unwrap();
    assert_eq!(
        m3.add_disp_beam2d(
            1,
            42,
            Box::new(sec2),
            IntegrationRule::Legendre { points: 3 }
        )
        .unwrap_err()
        .code(),
        "notFound"
    );
}
