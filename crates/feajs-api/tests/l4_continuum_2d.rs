// SPDX-License-Identifier: MIT OR Apache-2.0
//! L4 · 2D 连续体（M4-01）—— `ElasticIsotropic` + `FourNodeQuad` / `Tri31` + 2D `eleLoad` + `stress/strain`。
//!
//! - 端到端对拍 `tests/golden/L4_continuum_2d.json`（oracle: openseespy 3.8.0，9 case）：
//!   `example6_1`（Example 6.1 2D 实体简支梁，8×2 四边形，PlaneStrain）· `quad_body_plane_stress` ·
//!   `quad_body_distorted` · `quad_edge_load` · `quad_edge_load_wrap` · `quad_nodal_distorted` ·
//!   `tri31_body_plane_stress` · `tri31_nodal_plane_strain` · `tri31_edge_load`。
//! - patch test（常应变场 → 位移误差 ≤ 1e-12）· `eleLoad` 语义（体/边等价荷载、模式缩放、冻结）·
//!   校验/错误码/回滚。

#![allow(clippy::needless_range_loop)]

use feajs_api::{EleLoad, Session, StressForm};
use feajs_materials::ElasticIsotropic;
use feajs_numerics::SolverKind;
use serde_json::Value;

fn golden() -> Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L4_continuum_2d.json"
    ))
    .expect("tests/golden/L4_continuum_2d.json must exist");
    serde_json::from_str(&raw).expect("golden json")
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * b.abs().max(a.abs())
}

fn form_from(name: &str) -> StressForm {
    match name {
        "PlaneStress" => StressForm::PlaneStress,
        "PlaneStrain" => StressForm::PlaneStrain,
        other => panic!("unknown form {other}"),
    }
}

/// 从 golden 元数据重建 Session（fea.js 侧：`eleLoad` 走 pattern，不经 OpenSees）。
fn build_from_spec(spec: &Value) -> Session {
    let ndm = spec["ndm"].as_u64().unwrap() as usize;
    let ndf = spec["ndf"].as_u64().unwrap() as usize;
    let mut m = Session::new(ndm, ndf).unwrap();
    let nodes = spec["nodes"].as_array().unwrap();
    for (i, xy) in nodes.iter().enumerate() {
        let tag = (i + 1) as i32;
        m.add_node(tag, &[xy[0].as_f64().unwrap(), xy[1].as_f64().unwrap()])
            .unwrap();
    }
    for fix in spec["fix"].as_array().unwrap() {
        let tag = fix[0].as_i64().unwrap() as i32;
        let dofs: Vec<usize> = fix[1]
            .as_array()
            .unwrap()
            .iter()
            .map(|d| d.as_u64().unwrap() as usize)
            .collect();
        m.fix_node(tag, &dofs).unwrap();
    }
    let e = spec["E"].as_f64().unwrap();
    let nu = spec["nu"].as_f64().unwrap();
    let form = form_from(spec["type"].as_str().unwrap());
    let thickness = spec["thickness"].as_f64().unwrap();
    let el_type = spec["element_type"].as_str().unwrap();
    for (k, el) in spec["elements"].as_array().unwrap().iter().enumerate() {
        let tags: Vec<i32> = el
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_i64().unwrap() as i32)
            .collect();
        let mat = Box::new(ElasticIsotropic::new(e, nu).unwrap());
        let tag = match el_type {
            "FourNodeQuad" => {
                assert_eq!(tags.len(), 4);
                m.add_four_node_quad([tags[0], tags[1], tags[2], tags[3]], thickness, form, mat)
            }
            "Tri31" => {
                assert_eq!(tags.len(), 3);
                m.add_tri31([tags[0], tags[1], tags[2]], thickness, form, mat)
            }
            other => panic!("unknown element type {other}"),
        }
        .unwrap();
        assert_eq!(tag, (k + 1) as i32, "auto tags are sequential");
    }
    let p = m.plain_pattern_with(Box::new(feajs_api::Constant::new(1.0)));
    for ld in spec["nodal_loads"].as_array().unwrap() {
        let tag = ld[0].as_i64().unwrap() as i32;
        let fx = ld[1].as_f64().unwrap();
        let fy = ld[2].as_f64().unwrap();
        m.nodal_load(p, tag, vec![fx, fy]).unwrap();
    }
    for ld in spec["ele_loads"].as_array().unwrap() {
        let tag = ld["element"].as_i64().unwrap() as i32;
        let vals: Vec<f64> = ld["values"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_f64().unwrap())
            .collect();
        let load = match ld["type"].as_str().unwrap() {
            "bodyForce" => EleLoad::BodyForce { values: vals },
            "surfaceLoad" => EleLoad::SurfaceLoad {
                edge: ld["edge"].as_u64().unwrap() as usize,
                values: vals,
            },
            other => panic!("unknown ele load {other}"),
        };
        m.ele_load(p, tag, load).unwrap();
    }
    m
}

fn check_case(g: &Value, name: &str) {
    let spec = &g["values"][name];
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let ndf = spec["ndf"].as_u64().unwrap() as usize;
    let mut m = build_from_spec(spec);
    m.run_static(SolverKind::BandGeneral, 1, 1.0)
        .unwrap_or_else(|e| panic!("{name}: static solve failed: {e}"));

    // 位移
    let u_g = spec["u"].as_array().unwrap();
    for (i, row) in u_g.iter().enumerate() {
        let tag = (i + 1) as i32;
        let u = m.node_disp(tag).unwrap();
        for d in 0..ndf {
            let want = row[d].as_f64().unwrap();
            assert!(
                close(u[d], want, rtol, atol),
                "{name}: node {tag} dof {d} u = {} vs golden {want}",
                u[d]
            );
        }
    }
    // 反力
    let r_g = spec["reactions"].as_array().unwrap();
    let r = m.reactions();
    for (i, row) in r_g.iter().enumerate() {
        for d in 0..ndf {
            let want = row[d].as_f64().unwrap();
            let got = r[i * ndf + d];
            assert!(
                close(got, want, rtol, atol),
                "{name}: node {} dof {d} reaction = {got} vs golden {want}",
                i + 1
            );
        }
    }
    // 应力 / 应变 / 单元力
    let ne = spec["elements"].as_array().unwrap().len();
    let stress_g = spec["stress"].as_array().unwrap();
    assert_eq!(stress_g.len(), ne);
    for (k, row) in stress_g.iter().enumerate() {
        let tag = (k + 1) as i32;
        let got = m.element_stress(tag).unwrap();
        let want: Vec<f64> = row
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_f64().unwrap())
            .collect();
        assert_eq!(got.len(), want.len(), "{name}: stress len element {tag}");
        for j in 0..want.len() {
            assert!(
                close(got[j], want[j], rtol, atol),
                "{name}: element {tag} stress[{j}] = {} vs golden {}",
                got[j],
                want[j]
            );
        }
    }
    if let Some(strain_g) = spec.get("strain") {
        for (k, row) in strain_g.as_array().unwrap().iter().enumerate() {
            let tag = (k + 1) as i32;
            let got = m.element_strain(tag).unwrap();
            let want: Vec<f64> = row
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_f64().unwrap())
                .collect();
            assert_eq!(got.len(), want.len(), "{name}: strain len element {tag}");
            for j in 0..want.len() {
                assert!(
                    close(got[j], want[j], rtol, atol),
                    "{name}: element {tag} strain[{j}] = {} vs golden {}",
                    got[j],
                    want[j]
                );
            }
        }
    }
    if let Some(forces_g) = spec.get("forces") {
        for (k, row) in forces_g.as_array().unwrap().iter().enumerate() {
            let tag = (k + 1) as i32;
            let got = m.element_force(tag).unwrap();
            let want: Vec<f64> = row
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_f64().unwrap())
                .collect();
            assert_eq!(got.len(), want.len(), "{name}: forces len element {tag}");
            for j in 0..want.len() {
                assert!(
                    close(got[j], want[j], rtol, atol),
                    "{name}: element {tag} force[{j}] = {} vs golden {}",
                    got[j],
                    want[j]
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 1. Golden 对拍
// ---------------------------------------------------------------------------

#[test]
fn example6_1_matches_golden() {
    let g = golden();
    check_case(&g, "example6_1");
    // 额外检查：总反力 = 总外载（两节点 fy=-1）→ ΣRy = +2, ΣRx = 0
    let spec = &g["values"]["example6_1"];
    let mut m = build_from_spec(spec);
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let r = m.reactions();
    let mut sx = 0.0;
    let mut sy = 0.0;
    for chunk in r.chunks(2) {
        sx += chunk[0];
        sy += chunk[1];
    }
    assert!(sx.abs() < 1e-9, "ΣRx = {sx}");
    assert!((sy - 2.0).abs() < 1e-9, "ΣRy = {sy}");
}

#[test]
fn quad_cases_match_golden() {
    let g = golden();
    for name in [
        "quad_body_plane_stress",
        "quad_body_distorted",
        "quad_edge_load",
        "quad_edge_load_wrap",
        "quad_nodal_distorted",
    ] {
        check_case(&g, name);
    }
}

#[test]
fn tri31_cases_match_golden() {
    let g = golden();
    for name in [
        "tri31_body_plane_stress",
        "tri31_nodal_plane_strain",
        "tri31_edge_load",
    ] {
        check_case(&g, name);
    }
}

// ---------------------------------------------------------------------------
// 2. Patch test（常应变场 → 位移误差 ≤ 1e-12）
// ---------------------------------------------------------------------------

/// 矩形条 [0,L]×[0,H] 均匀拉伸 σ0（plane stress）：
/// 左边界 ux=0，左下角 uy=0；右边界用 `surfaceLoad` 施加 σ0。
/// 解析解：ux = σ0/E·x，uy = −νσ0/E·y，σ = [σ0, 0, 0]。
fn uniform_tension_check(el_type: &str) {
    let e = 1000.0;
    let nu = 0.3;
    let sigma0 = 5.0;
    let t = 1.2;
    let l = 2.0;
    let h = 1.0;
    let mut m = Session::new(2, 2).unwrap();
    let mat = || Box::new(ElasticIsotropic::new(e, nu).unwrap());
    let p = m.plain_pattern_with(Box::new(feajs_api::Constant::new(1.0)));
    match el_type {
        "FourNodeQuad" => {
            // 3×3 节点（2×2 单元）
            for j in 0..3 {
                for i in 0..3 {
                    m.add_node(1 + j * 3 + i, &[i as f64, 0.5 * j as f64])
                        .unwrap();
                }
            }
            for j in 0..3 {
                m.fix_node(1 + j * 3, &[0]).unwrap(); // 左边界 ux=0
            }
            m.fix_node(1, &[1]).unwrap(); // 左下角 uy=0
            for j in 0..2 {
                for i in 0..2 {
                    let a = 1 + j * 3 + i;
                    let tag = m
                        .add_four_node_quad(
                            [a, a + 1, a + 4, a + 3],
                            t,
                            StressForm::PlaneStress,
                            mat(),
                        )
                        .unwrap();
                    // 右列单元（i=1）的 edge 2（节点 2→3）在 x=2
                    if i == 1 {
                        // tag 顺序：j=0,i=0→1；j=0,i=1→2；j=1,i=0→3；j=1,i=1→4
                        let _ = tag;
                    }
                }
            }
            // 右列单元 tag = 2, 4
            for tag in [2, 4] {
                m.ele_load(
                    p,
                    tag,
                    EleLoad::SurfaceLoad {
                        edge: 2,
                        values: vec![sigma0, 0.0],
                    },
                )
                .unwrap();
            }
        }
        "Tri31" => {
            // 4 节点 + 2 三角形：[1,2,3]（右边界 2→3 = edge 2）与 [1,3,4]
            m.add_node(1, &[0.0, 0.0]).unwrap();
            m.add_node(2, &[l, 0.0]).unwrap();
            m.add_node(3, &[l, h]).unwrap();
            m.add_node(4, &[0.0, h]).unwrap();
            m.fix_node(1, &[0, 1]).unwrap();
            m.fix_node(4, &[0]).unwrap();
            let t1 = m
                .add_tri31([1, 2, 3], t, StressForm::PlaneStress, mat())
                .unwrap();
            m.add_tri31([1, 3, 4], t, StressForm::PlaneStress, mat())
                .unwrap();
            m.ele_load(
                p,
                t1,
                EleLoad::SurfaceLoad {
                    edge: 2,
                    values: vec![sigma0, 0.0],
                },
            )
            .unwrap();
        }
        _ => unreachable!(),
    }
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let exx = sigma0 / e;
    let eyy = -nu * sigma0 / e;
    let nodes = m.domain.node_order();
    for tag in nodes {
        let n = m.domain.node(tag).unwrap();
        let (x, y) = (n.coords[0], n.coords[1]);
        let u = m.node_disp(tag).unwrap();
        assert!(
            (u[0] - exx * x).abs() < 1e-12,
            "{el_type}: node {tag} ux = {} vs {}",
            u[0],
            exx * x
        );
        assert!(
            (u[1] - eyy * y).abs() < 1e-12,
            "{el_type}: node {tag} uy = {} vs {}",
            u[1],
            eyy * y
        );
    }
    for tag in m.domain.elements.keys().copied().collect::<Vec<_>>() {
        let s = m.element_stress(tag).unwrap();
        for chunk in s.chunks(3) {
            assert!(close(chunk[0], sigma0, 1e-10, 1e-10), "σ11 = {}", chunk[0]);
            assert!(close(chunk[1], 0.0, 1e-10, 1e-10), "σ22 = {}", chunk[1]);
            assert!(close(chunk[2], 0.0, 1e-10, 1e-10), "τ12 = {}", chunk[2]);
        }
        let eps = m.element_strain(tag).unwrap();
        for chunk in eps.chunks(3) {
            assert!(close(chunk[0], exx, 1e-12, 1e-14), "ε11 = {}", chunk[0]);
            assert!(close(chunk[1], eyy, 1e-12, 1e-14), "ε22 = {}", chunk[1]);
            assert!(close(chunk[2], 0.0, 1e-12, 1e-14), "γ12 = {}", chunk[2]);
        }
    }
}

#[test]
fn quad_uniform_tension_patch_test_1e12() {
    uniform_tension_check("FourNodeQuad");
}

#[test]
fn tri31_uniform_tension_patch_test_1e12() {
    uniform_tension_check("Tri31");
}

// ---------------------------------------------------------------------------
// 3. eleLoad 等价荷载与模式语义
// ---------------------------------------------------------------------------

#[test]
fn ele_load_equivalents_and_pattern_scaling_freeze() {
    // 单位正方形 1 个 quad，t=2，E=1000，nu=0.3；只检查荷载向量（不求解）
    let mut m = Session::new(2, 2).unwrap();
    for (i, (x, y)) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
        .into_iter()
        .enumerate()
    {
        m.add_node((i + 1) as i32, &[x, y]).unwrap();
    }
    let tag = m
        .add_four_node_quad(
            [1, 2, 3, 4],
            2.0,
            StressForm::PlaneStress,
            Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap()),
        )
        .unwrap();
    assert_eq!(tag, 1);
    let p = m.plain_pattern();
    // 体荷载 (1, 0)：总力 = b·t·A = 2 → 每节点 0.5（x）
    m.ele_load(
        p,
        1,
        EleLoad::BodyForce {
            values: vec![1.0, 0.0],
        },
    )
    .unwrap();
    let (pv, dpv) = m.load_and_rate(1.0).unwrap();
    for n in 0..4 {
        assert!(close(pv[2 * n], 0.5, 1e-14, 1e-14));
        assert_eq!(pv[2 * n + 1], 0.0);
        assert!(close(dpv[2 * n], 0.5, 1e-14, 1e-14)); // Linear 默认 factor=1 → dP/dt = p
        assert_eq!(dpv[2 * n + 1], 0.0);
    }
    // 叠加边荷载：edge 1（节点 1→2，长 1），t̄=[0, -2] → 每端 t·L/2·t̄ = (0, -2)
    m.ele_load(
        p,
        1,
        EleLoad::SurfaceLoad {
            edge: 1,
            values: vec![0.0, -2.0],
        },
    )
    .unwrap();
    let (pv, _) = m.load_and_rate(1.0).unwrap();
    for n in 0..4 {
        let ex = 0.5; // 体荷载仍在
        let ey = if n < 2 { -2.0 } else { 0.0 };
        assert!(close(pv[2 * n], ex, 1e-14, 1e-14));
        assert!(close(pv[2 * n + 1], ey, 1e-14, 1e-14));
    }
    // pattern factor 与时间序列：P(t) = lf · factor_at(t) · p
    m.patterns[p].load_factor = 2.0;
    let (pv2, dpv2) = m.load_and_rate(3.0).unwrap();
    for g in 0..8 {
        assert!(close(pv2[g], 6.0 * pv[g], 1e-13, 1e-13));
        assert!(close(dpv2[g], 2.0 * pv[g], 1e-13, 1e-13));
    }
    // loadConst 冻结（M3-03：冻结调用时的当前 time）
    m.set_time(1.5).unwrap();
    m.load_const(None).unwrap();
    let (pv3, dpv3) = m.load_and_rate(9.0).unwrap();
    // 冻结时刻 t=1.5；load_factor=2; Linear factor_at(1.5)=1.5 → 3·pv
    for g in 0..8 {
        assert!(close(pv3[g], 3.0 * pv[g], 1e-13, 1e-13));
        assert_eq!(dpv3[g], 0.0);
    }
    // setTime 不改冻结
    m.set_time(50.0).unwrap();
    let (pv4, dpv4) = m.load_and_rate(50.0).unwrap();
    for g in 0..8 {
        assert!(close(pv4[g], 3.0 * pv[g], 1e-13, 1e-13));
        assert_eq!(dpv4[g], 0.0);
    }
    // Clone 保留 eleLoad 节点条目（PlainPattern::clone）
    let pc = m.patterns[p].clone();
    let orig_loads = m.patterns[p].loads.len();
    assert_eq!(pc.loads.len(), orig_loads);
    assert_eq!(pc.loads.len(), 4 + 4); // bodyForce 4 条 + surfaceLoad 4 条（每个节点一条）
}

#[test]
fn ele_load_validation_errors() {
    let mut m = Session::new(2, 2).unwrap();
    for (i, (x, y)) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
        .into_iter()
        .enumerate()
    {
        m.add_node((i + 1) as i32, &[x, y]).unwrap();
    }
    let mat = || Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap());
    let quad = m
        .add_four_node_quad([1, 2, 3, 4], 1.0, StressForm::PlaneStress, mat())
        .unwrap();
    let truss = m
        .add_truss(
            1,
            2,
            1.0,
            Box::new(feajs_materials::Elastic::new(1000.0).unwrap()),
        )
        .unwrap();
    let p = m.plain_pattern();
    // 未知模式 → badArgs（即使单元不存在）
    assert!(matches!(
        m.ele_load(
            99,
            999,
            EleLoad::BodyForce {
                values: vec![1.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    // 单元不存在 → notFound
    assert!(matches!(
        m.ele_load(
            p,
            999,
            EleLoad::BodyForce {
                values: vec![1.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::NotFound {
            kind: "element",
            tag: 999
        })
    ));
    // 不支持 eleLoad 的单元 → unimplemented（Truss）
    assert!(matches!(
        m.ele_load(
            p,
            truss,
            EleLoad::BodyForce {
                values: vec![1.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::Unimplemented(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            truss,
            EleLoad::SurfaceLoad {
                edge: 1,
                values: vec![1.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::Unimplemented(_))
    ));
    // 值长度 / 边号 / 非有限值
    assert!(matches!(
        m.ele_load(p, quad, EleLoad::BodyForce { values: vec![1.0] }),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            quad,
            EleLoad::SurfaceLoad {
                edge: 0,
                values: vec![1.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            quad,
            EleLoad::SurfaceLoad {
                edge: 5,
                values: vec![1.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            quad,
            EleLoad::BodyForce {
                values: vec![f64::NAN, 0.0]
            }
        ),
        Err(feajs_core::FeaError::NonFinite(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            quad,
            EleLoad::SurfaceLoad {
                edge: 1,
                values: vec![0.0, f64::INFINITY]
            }
        ),
        Err(feajs_core::FeaError::NonFinite(_))
    ));
}

// ---------------------------------------------------------------------------
// 4. 校验 / 错误码 / 查询边界
// ---------------------------------------------------------------------------

#[test]
fn construction_and_query_validation() {
    let mat = || Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap());
    // 非 2D 模型 → badArgs
    {
        let mut m = Session::new(3, 3).unwrap();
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
        assert!(matches!(
            m.add_four_node_quad([1, 2, 3, 4], 1.0, StressForm::PlaneStress, mat()),
            Err(feajs_core::FeaError::BadArgs(_))
        ));
        assert!(matches!(
            m.add_tri31([1, 2, 3], 1.0, StressForm::PlaneStress, mat()),
            Err(feajs_core::FeaError::BadArgs(_))
        ));
    }
    let mut m = Session::new(2, 2).unwrap();
    for (i, (x, y)) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
        .into_iter()
        .enumerate()
    {
        m.add_node((i + 1) as i32, &[x, y]).unwrap();
    }
    // 缺节点 → notFound
    assert!(matches!(
        m.add_four_node_quad([1, 2, 3, 99], 1.0, StressForm::PlaneStress, mat()),
        Err(feajs_core::FeaError::NotFound {
            kind: "node",
            tag: 99
        })
    ));
    assert!(matches!(
        m.add_tri31([1, 2, 99], 1.0, StressForm::PlaneStress, mat()),
        Err(feajs_core::FeaError::NotFound {
            kind: "node",
            tag: 99
        })
    ));
    // 顺时针 / 退化 → badArgs
    assert!(matches!(
        m.add_four_node_quad([1, 4, 3, 2], 1.0, StressForm::PlaneStress, mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.add_tri31([1, 3, 2], 1.0, StressForm::PlaneStress, mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    // 节点 tag 重复 → badArgs
    assert!(matches!(
        m.add_four_node_quad([1, 2, 3, 1], 1.0, StressForm::PlaneStress, mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.add_tri31([1, 2, 1], 1.0, StressForm::PlaneStress, mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    // ThreeD → badArgs
    assert!(matches!(
        m.add_four_node_quad([1, 2, 3, 4], 1.0, StressForm::ThreeD, mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.add_tri31([1, 2, 3], 1.0, StressForm::ThreeD, mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    // 厚度非法
    assert!(matches!(
        m.add_four_node_quad([1, 2, 3, 4], 0.0, StressForm::PlaneStress, mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.add_four_node_quad([1, 2, 3, 4], f64::NAN, StressForm::PlaneStress, mat()),
        Err(feajs_core::FeaError::NonFinite(_))
    ));
    assert!(matches!(
        m.add_tri31([1, 2, 3], -1.0, StressForm::PlaneStress, mat()),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.add_tri31([1, 2, 3], f64::INFINITY, StressForm::PlaneStress, mat()),
        Err(feajs_core::FeaError::NonFinite(_))
    ));
    // 成功添加后的查询：非连续体 → unimplemented / notFound
    let quad = m
        .add_four_node_quad([1, 2, 3, 4], 1.0, StressForm::PlaneStress, mat())
        .unwrap();
    let truss = m
        .add_truss(
            1,
            2,
            1.0,
            Box::new(feajs_materials::Elastic::new(1000.0).unwrap()),
        )
        .unwrap();
    assert!(matches!(
        m.element_stress(truss),
        Err(feajs_core::FeaError::Unimplemented(_))
    ));
    assert!(matches!(
        m.element_strain(truss),
        Err(feajs_core::FeaError::Unimplemented(_))
    ));
    assert!(matches!(
        m.element_stress(999),
        Err(feajs_core::FeaError::NotFound {
            kind: "element",
            tag: 999
        })
    ));
    assert!(matches!(
        m.element_strain(999),
        Err(feajs_core::FeaError::NotFound {
            kind: "element",
            tag: 999
        })
    ));
    // 未求解前连续体查询返回 12 个零（quad）/ 3 个零（tri）
    assert_eq!(m.element_stress(quad).unwrap(), vec![0.0; 12]);
    assert_eq!(m.element_strain(quad).unwrap(), vec![0.0; 12]);
    let tri = m
        .add_tri31([1, 2, 3], 1.0, StressForm::PlaneStress, mat())
        .unwrap();
    assert_eq!(m.element_stress(tri).unwrap(), vec![0.0; 3]);
    assert_eq!(m.element_strain(tri).unwrap(), vec![0.0; 3]);
}
