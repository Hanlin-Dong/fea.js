// SPDX-License-Identifier: MIT OR Apache-2.0
//! L2 · Concrete02 — 单杆桁架 DisplacementControl 循环加载，端到端对拍
//! `tests/golden/L2_concrete02.json` 的 `truss_cycle`（oracle: openseespy 3.8.0）。
//!
//! 模型（同 `L2_materials` 约定）：ndm=2, ndf=2；节点 1 (0,0) 全固、2 (1,0) 自由、3 (1,1) 全固；
//! 杆 1–2：A=1, L=1, Concrete02(−4, −0.002, −0.5, −0.02, λ=0.1, ft=0.4, Ets=200)（应变 = ux(2)）；
//! 杆 2–3：A=1, Elastic(1000)（给 uy 自由度刚度）；参考荷载 fx=1（Linear）；DisplacementControl node 2 dof 0。
//! 分区段位移路径：+0.0005 → −0.001 → −0.002 → −0.005 → +0.001 → −0.005 → −0.003 → −0.005 → +0.003（76 步）。

use feajs_api::{Algorithm, Integrator, Session};
use feajs_materials::{Concrete02, Elastic};
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L2_concrete02.json"
    ))
    .expect("tests/golden/L2_concrete02.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 30,
    }
}

fn material() -> Concrete02 {
    Concrete02::new(-4.0, -0.002, -0.5, -0.02, 0.1, 0.4, 200.0).unwrap()
}

fn build() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.add_node(3, &[1.0, 1.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(3, &[0, 1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(material())).unwrap();
    m.add_truss(2, 3, 1.0, Box::new(Elastic::new(1000.0).unwrap()))
        .unwrap();
    m
}

const SEGMENTS: [(f64, usize); 9] = [
    (0.0001, 5),
    (-0.0001, 15),
    (-0.00025, 4),
    (-0.0005, 6),
    (0.0006, 10),
    (-0.0006, 10),
    (0.0004, 5),
    (-0.0004, 5),
    (0.0005, 16),
];

#[test]
fn concrete02_truss_cycle_matches_golden() {
    let g = golden();
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let steps = g["values"]["truss_cycle"].as_array().unwrap();
    assert_eq!(steps.len(), 76);

    let mut m = build();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();

    let mut k = 0usize;
    for (du, count) in SEGMENTS {
        let integ = Integrator::DisplacementControl {
            node: 2,
            dof: 0,
            step: du,
        };
        for _ in 0..count {
            let st = m
                .run_with(SolverKind::BandGeneral, 1, integ, newton())
                .unwrap();
            let w = &steps[k];
            let u = m.node_disp(2).unwrap()[0];
            let n = m.axial_force(1).unwrap();
            let wu = w["u"].as_f64().unwrap();
            let wn = w["N"].as_f64().unwrap();
            let wt = w["t"].as_f64().unwrap();
            assert!(close(u, wu, rtol, atol), "step {}: u {u} vs {wu}", k + 1);
            assert!(close(n, wn, rtol, atol), "step {}: N {n} vs {wn}", k + 1);
            assert!(
                close(st.time, wt, rtol, atol),
                "step {}: t {} vs {wt}",
                k + 1,
                st.time
            );
            k += 1;
        }
    }
    assert_eq!(k, 76);
    // 末态：u = +0.003，试件已完全开裂卸载完成 → N = 0
    assert!((m.node_disp(2).unwrap()[0] - 0.003).abs() < 1e-9);
    assert!(m.axial_force(1).unwrap().abs() < 1e-9);
}

#[test]
fn concrete02_add_failures_and_basic_force() {
    // 参数非法 → badArgs / nonFinite
    assert_eq!(
        Concrete02::new(4.0, -0.002, -0.5, -0.02, 0.1, 0.4, 200.0)
            .unwrap_err()
            .code(),
        "badArgs"
    );
    assert_eq!(
        Concrete02::new(-4.0, -0.002, -0.5, -0.02, 1.5, 0.4, 200.0)
            .unwrap_err()
            .code(),
        "badArgs"
    );
    assert_eq!(
        Concrete02::new(-4.0, -0.002, -0.5, -0.02, 0.1, f64::NAN, 200.0)
            .unwrap_err()
            .code(),
        "nonFinite"
    );
    // 弹性阶段：单步小荷载，N = E0·u（抛物线起点切线）
    let mut m = build();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    let st = m
        .run_with(
            SolverKind::BandGeneral,
            1,
            Integrator::DisplacementControl {
                node: 2,
                dof: 0,
                step: 0.0001,
            },
            newton(),
        )
        .unwrap();
    // 应变 0.0001 < 屈服前 → 抛物线包络 σ = fpc(2η − η²)，η = ε/epsc0 = −0.05 → σ = −4(−0.1 − 0.0025) = 0.41? 符号：
    // 正应变走受拉分支：σ = E0·u = 4000·0.0001 = 0.4（= ft 恰好）
    assert!(
        (m.axial_force(1).unwrap() - 0.4).abs() < 1e-9,
        "N = {}",
        m.axial_force(1).unwrap()
    );
    assert!(close(st.time, 0.4, 1e-9, 1e-9));
}
