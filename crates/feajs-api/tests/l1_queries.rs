// SPDX-License-Identifier: MIT OR Apache-2.0
//! L1 · 查询类 API：`isFixed()` · `el.force()` · `m.systemMatrix()`。
//!
//! 直接断言解析值（单杆）+ 与 golden 一致性（Example 1.1）。

use feajs_api::Session;
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L1_example1_1.json"
    ))
    .unwrap();
    serde_json::from_str(&raw).unwrap()
}

/// 单杆：1(0,0) 固定；2(2,0) uy 固定；E=100, A=1, L=2 ⇒ EA/L=50；Fx=50 → u=1, N=50。
fn single_bar() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[2.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![50.0, 0.0]).unwrap();
    m
}

fn example_1_1() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    for (tag, x, y) in [
        (1, 0.0, 0.0),
        (2, 144.0, 0.0),
        (3, 168.0, 0.0),
        (4, 72.0, 96.0),
    ] {
        m.add_node(tag, &[x, y]).unwrap();
    }
    for tag in [1, 2, 3] {
        m.fix_node(tag, &[0, 1]).unwrap();
    }
    let steel = Elastic::new(3000.0).unwrap();
    m.add_truss(1, 4, 10.0, Box::new(steel.clone())).unwrap();
    m.add_truss(2, 4, 5.0, Box::new(steel.clone())).unwrap();
    m.add_truss(3, 4, 5.0, Box::new(steel)).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 4, vec![100.0, -50.0]).unwrap();
    m
}

#[test]
fn is_fixed() {
    let m = example_1_1();
    assert!(m.is_fixed(1, 0).unwrap() && m.is_fixed(1, 1).unwrap());
    assert!(!m.is_fixed(4, 0).unwrap() && !m.is_fixed(4, 1).unwrap());

    let m = single_bar();
    assert!(m.is_fixed(1, 1).unwrap());
    assert!(m.is_fixed(2, 1).unwrap());
    assert!(!m.is_fixed(2, 0).unwrap());
    // 越界 / 不存在的节点
    assert!(m.is_fixed(2, 2).is_err());
    assert!(m.is_fixed(99, 0).is_err());
}

#[test]
fn element_force_single_bar() {
    let mut m = single_bar();
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let f = m.element_force(1).unwrap();
    assert_eq!(f.len(), 4, "len = 2·ndf");
    // N = 50, c = (1, 0) → [−N c; +N c] = [−50, 0, +50, 0]
    let expect = [-50.0, 0.0, 50.0, 0.0];
    for k in 0..4 {
        assert!((f[k] - expect[k]).abs() < 1e-10, "f[{k}] = {}", f[k]);
    }
    assert!(m.element_force(9).is_err(), "unknown element → notFound");
}

#[test]
fn element_force_matches_golden_reactions() {
    // Example 1.1：节点 1 只连单元 1 且无外载 ⇒ 单元 1 在 i 端的节点力 == 节点 1 反力（golden）
    let g = golden();
    let r1: Vec<f64> = g["values"]["reactions"]["1"]
        .as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect();
    let n1_axial = g["values"]["eleAxialForce"]["1"].as_f64().unwrap();

    let mut m = example_1_1();
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let f = m.element_force(1).unwrap();
    assert_eq!(f.len(), 4);
    assert!(
        (f[0] - r1[0]).abs() < 1e-9,
        "f[0] = {} vs R1x {}",
        f[0],
        r1[0]
    );
    assert!(
        (f[1] - r1[1]).abs() < 1e-9,
        "f[1] = {} vs R1y {}",
        f[1],
        r1[1]
    );
    // 对称：j 端 = −i 端
    assert!((f[2] + f[0]).abs() < 1e-9 && (f[3] + f[1]).abs() < 1e-9);
    // 与轴力一致：‖f_i‖ = N
    assert!((f[0].hypot(f[1]) - n1_axial.abs()).abs() < 1e-9);
}

#[test]
fn system_matrix_single_bar() {
    let mut m = single_bar();
    let (n, trip) = m.system_matrix().unwrap();
    assert_eq!(n, 4);
    let mut dense = [0.0f64; 16];
    for (i, j, v) in &trip {
        dense[i * 4 + j] += v;
    }
    // 只有 ux dof (0, 2) 有刚度：EA/L = 50
    let expect = [
        [50.0, 0.0, -50.0, 0.0],
        [0.0, 0.0, 0.0, 0.0],
        [-50.0, 0.0, 50.0, 0.0],
        [0.0, 0.0, 0.0, 0.0],
    ];
    for i in 0..4 {
        for j in 0..4 {
            assert!(
                (dense[i * 4 + j] - expect[i][j]).abs() < 1e-12,
                "K[{i}][{j}] = {}",
                dense[i * 4 + j]
            );
        }
    }
}

#[test]
fn system_matrix_example_1_1_consistency() {
    let mut m = example_1_1();
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let (n, trip) = m.system_matrix().unwrap();
    assert_eq!(n, 8, "4 nodes × 2 dof");

    // 稠密化
    let mut k = vec![0.0f64; n * n];
    for (i, j, v) in &trip {
        assert!(*i < n && *j < n);
        k[i * n + j] += v;
    }
    // 对称
    for i in 0..n {
        for j in 0..n {
            assert!(
                (k[i * n + j] - k[j * n + i]).abs() < 1e-9,
                "K asym at ({i},{j})"
            );
        }
    }
    // 刚体平动是零能模态：行和 = 0
    for i in 0..n {
        let row_sum: f64 = (0..n).map(|j| k[i * n + j]).sum();
        assert!(row_sum.abs() < 1e-8, "row {i} sum = {row_sum}");
    }
    // K·u = R + P（u=位移, R=反力, P=外载）
    let mut u = Vec::new();
    for tag in 1..=4 {
        u.extend(m.node_disp(tag).unwrap());
    }
    let r = m.reactions();
    let mut p = [0.0; 8];
    p[6] = 100.0;
    p[7] = -50.0;
    for i in 0..n {
        let ku: f64 = (0..n).map(|j| k[i * n + j] * u[j]).sum();
        assert!(
            (ku - (r[i] + p[i])).abs() < 1e-8,
            "K u[{i}] = {ku} vs R+P = {}",
            r[i] + p[i]
        );
    }
}
