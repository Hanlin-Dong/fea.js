// SPDX-License-Identifier: MIT OR Apache-2.0
//! L3 · 单元质量补全（M3-07）—— `ElasticBeamColumn3D` / `DispBeamColumn2D` / `ForceBeamColumn2D` 的
//! `rho` / `consistent` 单元质量（集中 / 一致）。
//!
//! - 端到端对拍 `tests/golden/L3_element_mass_completion.json`（oracle: openseespy 3.8.0）：
//!   `beam3d_lumped` · `beam3d_consistent` · `beam3d_consistent_fz` · `beam3d_consistent_inclined` ·
//!   `disp_beam2d_lumped` · `disp_beam2d_consistent` · `force_beam2d_lumped`。
//!   模型：3D 悬臂 (0,0,0)-(5,0,0) A=2,E=100,G=50,J=1,Iy=2,Iz=3, rho=0.02（OpenSees `-mass` 0.04 = rho·A）；
//!   纤维悬臂 (0,0)-(5,0) 纤维 y=±1,A=1,E=1000（ΣA=2, EA=EI=2000），rho=0.02；Constant 序列、F=1、dt=0.05、10 步。
//! - 单元级：3D 梁局部一致质量解析系数（含 xz 平面 `w↔θy` 反号）、集中对角、倾斜梁 `Tᵀ M_l T` 与
//!   对称 / 刚体平移总量守恒；纤维梁质量矩阵与 `ElasticBeamColumn2D`（同几何 / 同 m）逐项一致；
//!   未知面积截面 `with_mass(>0)` → `badArgs`、`rho = 0` 允许（无质量）；`clone_box` 保留质量参数。

#![allow(clippy::needless_range_loop)]

use std::collections::HashMap;

use feajs_api::{Algorithm, Constant, IntegrationRule, Newmark, Session};
use feajs_core::{ElemCtx, Element, FeaError, Matrix, Node, Section2D, Tag};
use feajs_elements::{
    DispBeamColumn2D, ElasticBeamColumn2D, ElasticBeamColumn3D, ForceBeamColumn2D, Linear3D,
};
use feajs_materials::{Elastic, FiberSection2D};
use feajs_numerics::SolverKind;

const A3: f64 = 2.0;
const E3: f64 = 100.0;
const G3: f64 = 50.0;
const J3: f64 = 1.0;
const IY3: f64 = 2.0;
const IZ3: f64 = 3.0;
const RHO: f64 = 0.02;
const L3: f64 = 5.0;

fn golden() -> serde_json::Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L3_element_mass_completion.json"
    ))
    .expect("tests/golden/L3_element_mass_completion.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn check_case(
    m: &mut Session,
    node: i32,
    ndf: usize,
    dt: f64,
    steps: usize,
    g: &serde_json::Value,
    key: &str,
) {
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let want = &g["values"][key];
    let t_w = want["t"].as_array().unwrap();
    let r_w = want["r"].as_array().unwrap();
    assert_eq!(r_w.len(), steps, "{key}: golden steps");
    assert_eq!(want["dt"].as_f64().unwrap(), dt, "{key}: golden dt");
    let nm = Newmark::default();
    for k in 0..steps {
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

fn build_beam3d(consistent: bool, j2: [f64; 3], vecxz: [f64; 3], load: [f64; 6]) -> Session {
    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &j2).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.add_beam3d_with_mass(1, 2, A3, E3, G3, J3, IY3, IZ3, vecxz, RHO, consistent)
        .unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, load.to_vec()).unwrap();
    m
}

fn fiber_section() -> Box<dyn Section2D> {
    Box::new(
        FiberSection2D::new(vec![
            (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
            (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
        ])
        .unwrap(),
    )
}

/// 纤维悬臂 (0,0)-(5,0)：2 纤维 ΣA=2, E=1000 → EA=EI=2000；`kind` = "disp" / "force"。
fn build_fiber(kind: &str, consistent: bool, rho: f64) -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[5.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    if kind == "disp" {
        m.add_disp_beam2d_with_mass(
            1,
            2,
            fiber_section(),
            IntegrationRule::Legendre { points: 3 },
            false,
            rho,
            consistent,
        )
        .unwrap();
    } else {
        m.add_force_beam2d_with_mass(
            1,
            2,
            fiber_section(),
            IntegrationRule::Lobatto { points: 3 },
            false,
            rho,
            consistent,
        )
        .unwrap();
    }
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![0.0, 1.0, 0.0]).unwrap();
    m
}

/// 等价弹性梁：A=2, E=1000, I=2, rho 同 → 同几何 / 同 `m = rho·A·L`。
fn build_eb2d(consistent: bool, rho: f64) -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[5.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d_with_mass(1, 2, 2.0, 1000.0, 2.0, false, rho, consistent)
        .unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![0.0, 1.0, 0.0]).unwrap();
    m
}

fn solve2(k11: f64, k12: f64, k22: f64, f1: f64, f2: f64) -> (f64, f64) {
    let det = k11 * k22 - k12 * k12;
    ((k22 * f1 - k12 * f2) / det, (-k12 * f1 + k11 * f2) / det)
}

// ---------------------------------------------------------------------------
// 1. Golden 对拍（Session 端到端）
// ---------------------------------------------------------------------------

#[test]
fn beam3d_mass_matches_golden() {
    let g = golden();
    let dt = g["values"]["beam3d_lumped"]["dt"].as_f64().unwrap();
    let steps = g["values"]["beam3d_lumped"]["r"].as_array().unwrap().len();
    let mut m = build_beam3d(
        false,
        [L3, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
    );
    check_case(&mut m, 2, 6, dt, steps, &g, "beam3d_lumped");

    let mut m = build_beam3d(
        true,
        [L3, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
    );
    check_case(&mut m, 2, 6, dt, steps, &g, "beam3d_consistent");

    // Fz 荷载：锁定 xz 平面 `w↔θy` 耦合项与 xy 平面反号
    let mut m = build_beam3d(
        true,
        [L3, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
    );
    check_case(&mut m, 2, 6, dt, steps, &g, "beam3d_consistent_fz");

    // 倾斜梁 (3,4,5)、vecxz=[1,2,3]：检验 Tᵀ M_l T
    let mut m = build_beam3d(
        true,
        [3.0, 4.0, 5.0],
        [1.0, 2.0, 3.0],
        [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
    );
    check_case(&mut m, 2, 6, dt, steps, &g, "beam3d_consistent_inclined");
}

#[test]
fn fiber_beam_mass_matches_golden() {
    let g = golden();
    let dt = g["values"]["disp_beam2d_lumped"]["dt"].as_f64().unwrap();
    let steps = g["values"]["disp_beam2d_lumped"]["r"]
        .as_array()
        .unwrap()
        .len();
    let mut m = build_fiber("disp", false, RHO);
    check_case(&mut m, 2, 3, dt, steps, &g, "disp_beam2d_lumped");
    let mut m = build_fiber("disp", true, RHO);
    check_case(&mut m, 2, 3, dt, steps, &g, "disp_beam2d_consistent");
    let mut m = build_fiber("force", false, RHO);
    check_case(&mut m, 2, 3, dt, steps, &g, "force_beam2d_lumped");
}

#[test]
fn beam3d_first_step_closed_forms() {
    let g = golden();
    let dt = g["values"]["beam3d_lumped"]["dt"].as_f64().unwrap();
    let a0 = 4.0 / (dt * dt);
    let m = RHO * A3 * L3;
    let eiz = E3 * IZ3;
    let eiy = E3 * IY3;
    // 直梁沿 x：自由 dof (v2, θz2)（Fy 荷载）/ (w2, θy2)（Fz 荷载）
    // 集中：M_ff = diag(m/2, 0)
    let (k11, k12, k22) = (
        12.0 * eiz / L3.powi(3),
        -6.0 * eiz / (L3 * L3),
        4.0 * eiz / L3,
    );
    let (uy, rz) = solve2(k11 + a0 * m / 2.0, k12, k22, 1.0, 0.0);
    let row = &g["values"]["beam3d_lumped"]["r"][0];
    assert!(
        close(row[3].as_f64().unwrap(), uy, 1e-12, 1e-15),
        "lumped uy"
    );
    assert!(
        close(row[15].as_f64().unwrap(), rz, 1e-12, 1e-15),
        "lumped rz"
    );
    // 一致：M_ff = m/420·[[156, −22L], [−22L, 4L²]]
    let mm = m / 420.0;
    let (uy, rz) = solve2(
        k11 + a0 * mm * 156.0,
        k12 + a0 * mm * (-22.0 * L3),
        k22 + a0 * mm * 4.0 * L3 * L3,
        1.0,
        0.0,
    );
    let row = &g["values"]["beam3d_consistent"]["r"][0];
    assert!(
        close(row[3].as_f64().unwrap(), uy, 1e-12, 1e-15),
        "consist uy"
    );
    assert!(
        close(row[15].as_f64().unwrap(), rz, 1e-12, 1e-15),
        "consist rz"
    );
    // Fz 一致：xz 平面刚度块 [[12EIy/L³, +6EIy/L²], [+6EIy/L², 4EIy/L]]、质量块 m/420·[[156, +22L], [+22L, 4L²]]
    let (k11, k12, k22) = (
        12.0 * eiy / L3.powi(3),
        6.0 * eiy / (L3 * L3),
        4.0 * eiy / L3,
    );
    let (uz, ry) = solve2(
        k11 + a0 * mm * 156.0,
        k12 + a0 * mm * (22.0 * L3),
        k22 + a0 * mm * 4.0 * L3 * L3,
        1.0,
        0.0,
    );
    let row = &g["values"]["beam3d_consistent_fz"]["r"][0];
    assert!(
        close(row[6].as_f64().unwrap(), uz, 1e-12, 1e-15),
        "consist uz"
    );
    assert!(
        close(row[12].as_f64().unwrap(), ry, 1e-12, 1e-15),
        "consist ry"
    );
}

// ---------------------------------------------------------------------------
// 2. 单元级：EB3D 局部 / 倾斜梁质量矩阵
// ---------------------------------------------------------------------------

fn nodes3d(p2: [f64; 3]) -> HashMap<Tag, Node> {
    let mut m = HashMap::new();
    m.insert(1, Node::new(1, vec![0.0, 0.0, 0.0], 6));
    m.insert(2, Node::new(2, p2.to_vec(), 6));
    m
}

fn eb3d(vecxz: [f64; 3], rho: f64, consistent: bool) -> ElasticBeamColumn3D {
    ElasticBeamColumn3D::new(
        1,
        1,
        2,
        A3,
        E3,
        G3,
        J3,
        IY3,
        IZ3,
        Linear3D::new(vecxz).unwrap(),
    )
    .unwrap()
    .with_mass(rho, consistent)
    .unwrap()
}

/// 局部（杆轴沿 x、vecxz=[0,0,1] 时 = 全局）一致质量解析矩阵。
fn analytic_consistent_local(l: f64, m: f64) -> [[f64; 12]; 12] {
    let mut a = [[0.0f64; 12]; 12];
    a[0][0] = m / 3.0;
    a[6][6] = m / 3.0;
    a[0][6] = m / 6.0;
    a[6][0] = m / 6.0;
    let cxy = [
        [156.0, 22.0 * l, 54.0, -13.0 * l],
        [22.0 * l, 4.0 * l * l, 13.0 * l, -3.0 * l * l],
        [54.0, 13.0 * l, 156.0, -22.0 * l],
        [-13.0 * l, -3.0 * l * l, -22.0 * l, 4.0 * l * l],
    ];
    let ixy = [1usize, 5, 7, 11];
    for r in 0..4 {
        for c in 0..4 {
            a[ixy[r]][ixy[c]] = m / 420.0 * cxy[r][c];
        }
    }
    let cxz = [
        [156.0, -22.0 * l, 54.0, 13.0 * l],
        [-22.0 * l, 4.0 * l * l, -13.0 * l, -3.0 * l * l],
        [54.0, -13.0 * l, 156.0, 22.0 * l],
        [13.0 * l, -3.0 * l * l, 22.0 * l, 4.0 * l * l],
    ];
    let ixz = [2usize, 4, 8, 10];
    for r in 0..4 {
        for c in 0..4 {
            a[ixz[r]][ixz[c]] = m / 420.0 * cxz[r][c];
        }
    }
    a
}

fn check_symmetric(m: &Matrix, scale: f64) {
    for a in 0..m.rows() {
        for b in 0..m.cols() {
            assert!(
                (m[a][b] - m[b][a]).abs() <= 1e-12 * scale,
                "M[{a}][{b}] = {} vs M[{b}][{a}] = {}",
                m[a][b],
                m[b][a]
            );
        }
    }
}

#[test]
fn eb3d_straight_mass_exact_local_formulas() {
    let l = L3;
    let m = RHO * A3 * l; // 0.2
                          // 集中：每节点平动 (u,v,w) m/2，转动 0
    let mut el = eb3d([0.0, 0.0, 1.0], RHO, false);
    let mut ns = nodes3d([l, 0.0, 0.0]);
    let mut ctx = ElemCtx {
        nodes: &mut ns,
        ndm: 3,
        ndf: 6,
    };
    let mut mg = Matrix::zeros(12, 12);
    el.mass_matrix(&mut ctx, &mut mg).unwrap();
    for a in 0..12 {
        for b in 0..12 {
            let want = if a == b && [0usize, 1, 2, 6, 7, 8].contains(&a) {
                m / 2.0
            } else {
                0.0
            };
            assert!(
                (mg[a][b] - want).abs() < 1e-12,
                "lumped M[{a}][{b}] = {} vs {want}",
                mg[a][b]
            );
        }
    }
    // 一致：逐项等于解析矩阵（直梁沿 x、vecxz=[0,0,1] → 局部 = 全局）
    let mut el = eb3d([0.0, 0.0, 1.0], RHO, true);
    let mut mg = Matrix::zeros(12, 12);
    el.mass_matrix(&mut ctx, &mut mg).unwrap();
    let want = analytic_consistent_local(l, m);
    for a in 0..12 {
        for b in 0..12 {
            assert!(
                (mg[a][b] - want[a][b]).abs() < 1e-12,
                "consistent M[{a}][{b}] = {} vs {}",
                mg[a][b],
                want[a][b]
            );
        }
    }
    check_symmetric(&mg, m);
    // 扭转 dof (3, 9) 行/列全 0（无转动惯量项）
    for k in 0..12 {
        assert!(mg[3][k].abs() < 1e-15 && mg[k][3].abs() < 1e-15, "θx1 col");
        assert!(mg[9][k].abs() < 1e-15 && mg[k][9].abs() < 1e-15, "θx2 col");
    }
}

#[test]
fn eb3d_consistent_rigid_translation_invariants() {
    let l = L3;
    let m = RHO * A3 * l;
    let mut el = eb3d([0.0, 0.0, 1.0], RHO, true);
    let mut ns = nodes3d([l, 0.0, 0.0]);
    let mut ctx = ElemCtx {
        nodes: &mut ns,
        ndm: 3,
        ndf: 6,
    };
    let mut mg = Matrix::zeros(12, 12);
    el.mass_matrix(&mut ctx, &mut mg).unwrap();
    // 刚体平移（x / y / z）：每节点平动合力 = m/2（同方向），其他平动分量 0；
    // 一致质量下转动 dof 有 Hermite 惯性矩：绕 z 平移 y → θz1 = +mL/12；平移 z → θy1 = −mL/12。
    let dirs = [0usize, 1, 2];
    for (idx, &dir) in dirs.iter().enumerate() {
        let mut d = [0.0f64; 12];
        d[dir] = 1.0;
        d[6 + dir] = 1.0;
        let mut f = [0.0f64; 12];
        for a in 0..12 {
            for b in 0..12 {
                f[a] += mg[a][b] * d[b];
            }
        }
        for node in 0..2 {
            for comp in 0..3 {
                let want = if comp == dir { m / 2.0 } else { 0.0 };
                assert!(
                    (f[node * 6 + comp] - want).abs() < 1e-12,
                    "dir {dir} node {node} comp {comp}: {} vs {want}",
                    f[node * 6 + comp]
                );
            }
        }
        // 总量守恒：Σ 平动 = m·e_dir
        let total: f64 = (0..2).map(|n| f[n * 6 + dir]).sum();
        assert!(
            (total - m).abs() < 1e-12,
            "dir {dir} total mass {total} vs {m}"
        );
        match idx {
            1 => {
                assert!((f[5] - m * l / 12.0).abs() < 1e-12, "θz1 = {}", f[5]);
                assert!((f[11] + m * l / 12.0).abs() < 1e-12, "θz2 = {}", f[11]);
                assert!(f[4].abs() < 1e-15 && f[10].abs() < 1e-15);
            }
            2 => {
                assert!((f[4] + m * l / 12.0).abs() < 1e-12, "θy1 = {}", f[4]);
                assert!((f[10] - m * l / 12.0).abs() < 1e-12, "θy2 = {}", f[10]);
                assert!(f[5].abs() < 1e-15 && f[11].abs() < 1e-15);
            }
            _ => {
                assert!(f[3].abs() < 1e-15 && f[9].abs() < 1e-15, "torsion");
            }
        }
    }
}

fn rotation_matrix(p2: [f64; 3], vecxz: [f64; 3]) -> [[f64; 3]; 3] {
    let l = (p2[0] * p2[0] + p2[1] * p2[1] + p2[2] * p2[2]).sqrt();
    let ex = [p2[0] / l, p2[1] / l, p2[2] / l];
    let v = vecxz;
    let vx = v[0] * ex[0] + v[1] * ex[1] + v[2] * ex[2];
    let zt = [v[0] - vx * ex[0], v[1] - vx * ex[1], v[2] - vx * ex[2]];
    let zn = (zt[0] * zt[0] + zt[1] * zt[1] + zt[2] * zt[2]).sqrt();
    let ez = [zt[0] / zn, zt[1] / zn, zt[2] / zn];
    let ey = [
        ez[1] * ex[2] - ez[2] * ex[1],
        ez[2] * ex[0] - ez[0] * ex[2],
        ez[0] * ex[1] - ez[1] * ex[0],
    ];
    [ex, ey, ez]
}

#[test]
fn eb3d_inclined_mass_is_t_transpose_local_t_and_translation_invariant() {
    let p2 = [3.0, 4.0, 5.0];
    let vecxz = [1.0, 2.0, 3.0];
    let l = (3.0f64 * 3.0 + 4.0 * 4.0 + 5.0 * 5.0).sqrt();
    let m = RHO * A3 * l;
    let mut el = eb3d(vecxz, RHO, true);
    let mut ns = nodes3d(p2);
    let mut ctx = ElemCtx {
        nodes: &mut ns,
        ndm: 3,
        ndf: 6,
    };
    let mut mg = Matrix::zeros(12, 12);
    el.mass_matrix(&mut ctx, &mut mg).unwrap();
    // 独立重建 T = diag(R,R,R,R)，期望值 = Tᵀ M_l T
    let r = rotation_matrix(p2, vecxz);
    let mut t = [[0.0f64; 12]; 12];
    for blk in 0..4 {
        for a in 0..3 {
            for b in 0..3 {
                t[blk * 3 + a][blk * 3 + b] = r[a][b];
            }
        }
    }
    let ml = analytic_consistent_local(l, m);
    let mut want = [[0.0f64; 12]; 12];
    for a in 0..12 {
        for b in 0..12 {
            let mut s = 0.0;
            for p in 0..12 {
                for q in 0..12 {
                    s += t[p][a] * ml[p][q] * t[q][b];
                }
            }
            want[a][b] = s;
        }
    }
    for a in 0..12 {
        for b in 0..12 {
            assert!(
                (mg[a][b] - want[a][b]).abs() < 1e-11 * (1.0 + m),
                "inclined M[{a}][{b}] = {} vs {}",
                mg[a][b],
                want[a][b]
            );
        }
    }
    check_symmetric(&mg, m);
    // 刚体平移（全局 3 方向）：总量守恒（Σ 平动 = m·e_dir）、每节点平动合力 m/2
    for dir in 0..3 {
        let mut d = [0.0f64; 12];
        d[dir] = 1.0;
        d[6 + dir] = 1.0;
        let mut f = [0.0f64; 12];
        for a in 0..12 {
            for b in 0..12 {
                f[a] += mg[a][b] * d[b];
            }
        }
        for node in 0..2 {
            for comp in 0..3 {
                let want = if comp == dir { m / 2.0 } else { 0.0 };
                assert!(
                    (f[node * 6 + comp] - want).abs() < 1e-11 * (1.0 + m),
                    "dir {dir} node {node} comp {comp}: {} vs {want}",
                    f[node * 6 + comp]
                );
            }
        }
        let total: f64 = (0..2).map(|n| f[n * 6 + dir]).sum();
        assert!((total - m).abs() < 1e-11 * (1.0 + m), "total mass {total}");
    }
}

#[test]
fn eb3d_with_mass_validation_and_clone_preserves() {
    let base = || {
        ElasticBeamColumn3D::new(
            1,
            1,
            2,
            A3,
            E3,
            G3,
            J3,
            IY3,
            IZ3,
            Linear3D::new([0.0, 0.0, 1.0]).unwrap(),
        )
        .unwrap()
    };
    assert!(!Element::has_mass(&base()));
    assert!(matches!(
        base().with_mass(f64::NAN, false),
        Err(FeaError::NonFinite(_))
    ));
    assert!(matches!(
        base().with_mass(f64::INFINITY, true),
        Err(FeaError::NonFinite(_))
    ));
    assert!(matches!(
        base().with_mass(-0.1, false),
        Err(FeaError::BadArgs(_))
    ));
    let zero = base().with_mass(0.0, true).unwrap();
    assert!(!Element::has_mass(&zero));
    assert_eq!(zero.rho(), 0.0);
    assert!(zero.consistent());
    let mut ns = nodes3d([L3, 0.0, 0.0]);
    let mut ctx = ElemCtx {
        nodes: &mut ns,
        ndm: 3,
        ndf: 6,
    };
    let mut mz = Matrix::zeros(12, 12);
    Element::mass_matrix(&mut zero.clone(), &mut ctx, &mut mz).unwrap();
    assert!((0..12).all(|a| (0..12).all(|b| mz[a][b] == 0.0)));

    let mut el = eb3d([0.0, 0.0, 1.0], RHO, true);
    assert!(Element::has_mass(&el));
    let mut m0 = Matrix::zeros(12, 12);
    Element::mass_matrix(&mut el, &mut ctx, &mut m0).unwrap();
    let mut cloned = el.clone_box();
    assert!(cloned.has_mass());
    let mut m1 = Matrix::zeros(12, 12);
    cloned.mass_matrix(&mut ctx, &mut m1).unwrap();
    for a in 0..12 {
        for b in 0..12 {
            assert_eq!(m0[a][b], m1[a][b], "clone M[{a}][{b}]");
        }
    }
    // 直接 clone（非 boxed）同样保留
    let c2 = el.clone();
    assert_eq!(c2.rho(), RHO);
    assert!(c2.consistent());
}

// ---------------------------------------------------------------------------
// 3. 纤维梁（Disp / Force）单元级 & Session 级
// ---------------------------------------------------------------------------

fn element_mass_2d(el: &mut dyn Element, ns: &mut HashMap<Tag, Node>) -> [[f64; 6]; 6] {
    let mut ctx = ElemCtx {
        nodes: ns,
        ndm: 2,
        ndf: 3,
    };
    let mut out = Matrix::zeros(6, 6);
    el.mass_matrix(&mut ctx, &mut out).unwrap();
    let mut a = [[0.0f64; 6]; 6];
    for r in 0..6 {
        for c in 0..6 {
            a[r][c] = out[r][c];
        }
    }
    a
}

fn nodes2d(p2: [f64; 2]) -> HashMap<Tag, Node> {
    let mut m = HashMap::new();
    m.insert(1, Node::new(1, vec![0.0, 0.0], 3));
    m.insert(2, Node::new(2, p2.to_vec(), 3));
    m
}

#[test]
fn fiber_beam_mass_matrix_equals_eb2d_lumped_and_consistent() {
    for consistent in [false, true] {
        for p2 in [[5.0, 0.0], [3.0, 4.0]] {
            let mut ns = nodes2d(p2);
            let mut eb = ElasticBeamColumn2D::new(1, 1, 2, 2.0, 1000.0, 2.0)
                .unwrap()
                .with_mass(RHO, consistent)
                .unwrap();
            let m_eb = element_mass_2d(&mut eb, &mut ns);
            let mut disp = DispBeamColumn2D::new(
                1,
                1,
                2,
                fiber_section(),
                IntegrationRule::Legendre { points: 3 },
            )
            .unwrap()
            .with_mass(RHO, consistent)
            .unwrap();
            assert_eq!(disp.area(), Some(2.0));
            let m_d = element_mass_2d(&mut disp, &mut ns);
            let mut force = ForceBeamColumn2D::new(
                1,
                1,
                2,
                fiber_section(),
                IntegrationRule::Lobatto { points: 3 },
            )
            .unwrap()
            .with_mass(RHO, consistent)
            .unwrap();
            assert_eq!(force.area(), Some(2.0));
            let m_f = element_mass_2d(&mut force, &mut ns);
            for r in 0..6 {
                for c in 0..6 {
                    assert!(
                        (m_d[r][c] - m_eb[r][c]).abs() < 1e-12,
                        "Disp vs EB2D consistent={consistent} ({p2:?}) M[{r}][{c}]"
                    );
                    assert!(
                        (m_f[r][c] - m_eb[r][c]).abs() < 1e-12,
                        "Force vs EB2D consistent={consistent} ({p2:?}) M[{r}][{c}]"
                    );
                }
            }
        }
    }
}

/// 未知面积截面（不覆盖 `area()` → `None`）。
struct NoAreaSection {
    k: [[f64; 2]; 2],
}

impl NoAreaSection {
    fn new() -> Self {
        Self {
            k: [[2000.0, 0.0], [0.0, 2000.0]],
        }
    }
}

impl Section2D for NoAreaSection {
    fn type_name(&self) -> &'static str {
        "NoAreaSection"
    }
    fn set_trial_deformation(&mut self, _e: [f64; 2]) -> Result<(), FeaError> {
        Ok(())
    }
    fn deformation(&self) -> [f64; 2] {
        [0.0, 0.0]
    }
    fn force(&self) -> [f64; 2] {
        [0.0, 0.0]
    }
    fn tangent(&self) -> [[f64; 2]; 2] {
        self.k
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
    fn clone_box(&self) -> Box<dyn Section2D> {
        Box::new(NoAreaSection { k: self.k })
    }
}

#[test]
fn fiber_beam_unknown_area_section_allows_rho_zero_and_rejects_rho_positive() {
    assert_eq!(NoAreaSection::new().area(), None);
    assert_eq!(Section2D::area(&*fiber_section()), Some(2.0));
    // 单元级：rho = 0 允许（无质量）；rho > 0 → badArgs（消息说明需要已知面积）
    let mut d = DispBeamColumn2D::new(
        1,
        1,
        2,
        Box::new(NoAreaSection::new()),
        IntegrationRule::Legendre { points: 2 },
    )
    .unwrap();
    assert_eq!(d.area(), None);
    assert!(matches!(
        d.clone().with_mass(f64::NAN, false),
        Err(FeaError::NonFinite(_))
    ));
    assert!(matches!(
        d.clone().with_mass(-1.0, false),
        Err(FeaError::BadArgs(_))
    ));
    d = d.with_mass(0.0, true).unwrap();
    assert!(!Element::has_mass(&d));
    let mut ns = nodes2d([5.0, 0.0]);
    let m0 = element_mass_2d(&mut d, &mut ns);
    assert!((0..6).all(|r| (0..6).all(|c| m0[r][c] == 0.0)));
    let d2 = DispBeamColumn2D::new(
        1,
        1,
        2,
        Box::new(NoAreaSection::new()),
        IntegrationRule::Legendre { points: 2 },
    )
    .unwrap();
    let e = d2.with_mass(RHO, false).err().unwrap();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("known area"), "{e}");

    let f2 = ForceBeamColumn2D::new(
        1,
        1,
        2,
        Box::new(NoAreaSection::new()),
        IntegrationRule::Lobatto { points: 3 },
    )
    .unwrap();
    let e = f2.with_mass(RHO, false).err().unwrap();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("known area"), "{e}");
    let f0 = ForceBeamColumn2D::new(
        1,
        1,
        2,
        Box::new(NoAreaSection::new()),
        IntegrationRule::Lobatto { points: 3 },
    )
    .unwrap()
    .with_mass(0.0, false)
    .unwrap();
    assert!(!Element::has_mass(&f0));

    // Session 级
    let mut s = Session::new(2, 3).unwrap();
    s.add_node(1, &[0.0, 0.0]).unwrap();
    s.add_node(2, &[5.0, 0.0]).unwrap();
    s.fix_node(1, &[0, 1, 2]).unwrap();
    let e = s
        .add_disp_beam2d_with_mass(
            1,
            2,
            Box::new(NoAreaSection::new()),
            IntegrationRule::Legendre { points: 2 },
            false,
            RHO,
            false,
        )
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    let e = s
        .add_force_beam2d_with_mass(
            1,
            2,
            Box::new(NoAreaSection::new()),
            IntegrationRule::Lobatto { points: 3 },
            false,
            RHO,
            false,
        )
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    // rho = 0 允许且不产生质量
    s.add_disp_beam2d_with_mass(
        1,
        2,
        Box::new(NoAreaSection::new()),
        IntegrationRule::Legendre { points: 2 },
        false,
        0.0,
        true,
    )
    .unwrap();
    let (_, trip) = s.mass_matrix().unwrap();
    assert!(trip.is_empty(), "rho=0 must add no mass: {trip:?}");
}

#[test]
fn fiber_beam_clone_preserves_mass_params() {
    for kind in ["disp", "force"] {
        let mut ns = nodes2d([5.0, 0.0]);
        let mut el: Box<dyn Element> = if kind == "disp" {
            Box::new(
                DispBeamColumn2D::new(
                    1,
                    1,
                    2,
                    fiber_section(),
                    IntegrationRule::Legendre { points: 3 },
                )
                .unwrap()
                .with_mass(RHO, true)
                .unwrap(),
            )
        } else {
            Box::new(
                ForceBeamColumn2D::new(
                    1,
                    1,
                    2,
                    fiber_section(),
                    IntegrationRule::Lobatto { points: 3 },
                )
                .unwrap()
                .with_mass(RHO, true)
                .unwrap(),
            )
        };
        let mut ctx = ElemCtx {
            nodes: &mut ns,
            ndm: 2,
            ndf: 3,
        };
        let mut m0 = Matrix::zeros(6, 6);
        el.mass_matrix(&mut ctx, &mut m0).unwrap();
        let mut c = el.clone_box();
        assert!(c.has_mass());
        let mut m1 = Matrix::zeros(6, 6);
        c.mass_matrix(&mut ctx, &mut m1).unwrap();
        for r in 0..6 {
            for k in 0..6 {
                assert_eq!(m0[r][k], m1[r][k], "{kind} clone M[{r}][{k}]");
            }
        }
    }
}

#[test]
fn session_mass_matrix_fiber_matches_eb2d_lumped_and_consistent() {
    for consistent in [false, true] {
        let mut eb = build_eb2d(consistent, RHO);
        let (n_eb, t_eb) = eb.mass_matrix().unwrap();
        assert_eq!(n_eb, 6);
        assert!(!t_eb.is_empty());
        for kind in ["disp", "force"] {
            let mut s = build_fiber(kind, consistent, RHO);
            let (n, t) = s.mass_matrix().unwrap();
            assert_eq!(n, n_eb, "{kind} n");
            assert_eq!(t.len(), t_eb.len(), "{kind} consistent={consistent} nnz");
            for (i, (a, b)) in t.iter().zip(t_eb.iter()).enumerate() {
                assert_eq!((a.0, a.1), (b.0, b.1), "{kind} entry {i} index");
                assert!(
                    (a.2 - b.2).abs() <= 1e-14,
                    "{kind} consistent={consistent} entry {i}: {} vs {}",
                    a.2,
                    b.2
                );
            }
        }
    }
}

#[test]
fn elastic_fiber_disp_force_and_eb2d_dynamic_responses_agree() {
    for consistent in [false, true] {
        let dt = 0.05;
        let steps = 10;
        let mut eb = build_eb2d(consistent, RHO);
        let mut disp = build_fiber("disp", consistent, RHO);
        let mut force = build_fiber("force", consistent, RHO);
        let nm = Newmark::default();
        for k in 0..steps {
            for m in [&mut eb, &mut disp, &mut force] {
                m.run_transient(SolverKind::BandGeneral, 1, dt, nm, Algorithm::Linear)
                    .unwrap_or_else(|e| panic!("step {}: {e}", k + 1));
            }
            let ue = eb.node_disp(2).unwrap();
            let ud = disp.node_disp(2).unwrap();
            let uf = force.node_disp(2).unwrap();
            let ve = eb.node_vel(2).unwrap();
            let vf = force.node_vel(2).unwrap();
            for d in 0..3 {
                assert!(
                    (ud[d] - ue[d]).abs() < 1e-11,
                    "consistent={consistent} step {} dof {d}: disp {} vs eb {}",
                    k + 1,
                    ud[d],
                    ue[d]
                );
                assert!(
                    (uf[d] - ue[d]).abs() < 1e-11,
                    "consistent={consistent} step {} dof {d}: force {} vs eb {}",
                    k + 1,
                    uf[d],
                    ue[d]
                );
                assert!(
                    (vf[d] - ve[d]).abs() < 1e-10,
                    "consistent={consistent} step {} dof {d}: force vel {} vs eb {}",
                    k + 1,
                    vf[d],
                    ve[d]
                );
            }
        }
        // 有质量响应必须与无质量不同（证明质量确实进入 M）
        let mut massless = build_eb2d(false, 0.0);
        let mut dyn_m = build_eb2d(consistent, RHO);
        massless
            .run_transient(SolverKind::BandGeneral, steps, dt, nm, Algorithm::Linear)
            .unwrap();
        dyn_m
            .run_transient(SolverKind::BandGeneral, steps, dt, nm, Algorithm::Linear)
            .unwrap();
        let u0 = massless.node_disp(2).unwrap();
        let u1 = dyn_m.node_disp(2).unwrap();
        assert!(
            (u1[1] - u0[1]).abs() > 1e-6,
            "consistent={consistent}: mass must change response ({} vs {})",
            u1[1],
            u0[1]
        );
    }
}

#[test]
fn session_mass_validation_for_new_elements() {
    // EB3D
    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[5.0, 0.0, 0.0]).unwrap();
    let e = m
        .add_beam3d_with_mass(
            1,
            2,
            A3,
            E3,
            G3,
            J3,
            IY3,
            IZ3,
            [0.0, 0.0, 1.0],
            -0.01,
            false,
        )
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    let e = m
        .add_beam3d_with_mass(
            1,
            2,
            A3,
            E3,
            G3,
            J3,
            IY3,
            IZ3,
            [0.0, 0.0, 1.0],
            f64::NAN,
            false,
        )
        .unwrap_err();
    assert_eq!(e.code(), "nonFinite");
    let e = m
        .add_beam3d_with_mass(
            1,
            2,
            A3,
            E3,
            G3,
            J3,
            IY3,
            IZ3,
            [0.0, 0.0, 1.0],
            f64::INFINITY,
            true,
        )
        .unwrap_err();
    assert_eq!(e.code(), "nonFinite");
    // rho = 0 合法（无质量）且不产生质量
    m.add_beam3d_with_mass(1, 2, A3, E3, G3, J3, IY3, IZ3, [0.0, 0.0, 1.0], 0.0, true)
        .unwrap();
    let (n, trip) = m.mass_matrix().unwrap();
    assert_eq!(n, 12);
    assert!(trip.is_empty());

    // 2D 纤维梁
    for kind in ["disp", "force"] {
        let mut s = Session::new(2, 3).unwrap();
        s.add_node(1, &[0.0, 0.0]).unwrap();
        s.add_node(2, &[5.0, 0.0]).unwrap();
        let rule = IntegrationRule::Legendre { points: 3 };
        let add = |s: &mut Session, rho: f64| -> Result<Tag, FeaError> {
            if kind == "disp" {
                s.add_disp_beam2d_with_mass(1, 2, fiber_section(), rule, false, rho, false)
            } else {
                s.add_force_beam2d_with_mass(1, 2, fiber_section(), rule, false, rho, false)
            }
        };
        assert_eq!(add(&mut s, -0.05).unwrap_err().code(), "badArgs");
        assert_eq!(add(&mut s, f64::NAN).unwrap_err().code(), "nonFinite");
        assert_eq!(add(&mut s, f64::INFINITY).unwrap_err().code(), "nonFinite");
        // rho = 0 允许（无论 consistent）且模型无质量
        add(&mut s, 0.0).unwrap();
        let (_, trip) = s.mass_matrix().unwrap();
        assert!(trip.is_empty(), "{kind} rho=0 must add no mass");
    }
}
