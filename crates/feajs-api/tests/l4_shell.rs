// SPDX-License-Identifier: MIT OR Apache-2.0
//! L4 · 壳（M4-03）—— `ElasticMembranePlateSection` + `ShellMITC4` + `rigidDiaphragm`。
//!
//! - 端到端对拍 `tests/golden/L4_shell.json`（oracle: openseespy 3.8.0，8 case）：
//!   `example7_1`（block2D 8×2 曲面壳屋顶 · 5 步）· `shell_plate_bending` ·
//!   `shell_membrane_patch` · `shell_inclined_or_vertical` · `shell_surface_or_body_load` ·
//!   `shell_wall_diaphragm` · `shell_distorted` · `shell_warped`；
//!   比 `u` / `reactions` / `forces`（OpenSees 3.8 ShellMITC4 的 stress/strain 返回空）。
//! - 壳刚度对 OpenSees 3.8 逐列提取参考值（单位正方形 / 倾斜 / 畸变 / 翘曲）与 6 刚体模态。
//! - 膜 patch 精确解 · eleLoad 等价节点荷载与错误码 · 隔板三方向约束关系 / 多层 / 主节点
//!   部分固定 · 隔板错误码与 transient / DisplacementControl 未实现路径 · 壳构造/几何错误。

#![allow(clippy::needless_range_loop)]

use feajs_api::{
    Algorithm, Constant, ElasticMembranePlateSection, EleLoad, Linear, Newmark, RunStats, Session,
};
use feajs_numerics::SolverKind;
use serde_json::Value;

const GOLDEN: &str = "tests/golden/L4_shell.json";

/// 单个几何的 OpenSees 提取刚度参考：`(标签, 4 节点坐标, 采样元 (i,j,K), trace)`。
type StiffnessGeom = (
    &'static str,
    [[f64; 3]; 4],
    &'static [(usize, usize, f64)],
    f64,
);

fn golden() -> Value {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/golden/L4_shell.json"
    ))
    .expect("tests/golden/L4_shell.json must exist");
    let parsed: Value = serde_json::from_str(&raw).expect("golden json");
    let _ = GOLDEN;
    parsed
}

fn close(a: f64, b: f64, rtol: f64, atol: f64) -> bool {
    (a - b).abs() <= atol + rtol * a.abs().max(b.abs())
}

fn build_from_spec(spec: &Value) -> (Session, usize) {
    let ndm = spec["ndm"].as_u64().unwrap() as usize;
    let ndf = spec["ndf"].as_u64().unwrap() as usize;
    let mut m = Session::new(ndm, ndf).unwrap();
    for (i, node) in spec["nodes"].as_array().unwrap().iter().enumerate() {
        let coords: Vec<f64> = node
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_f64().unwrap())
            .collect();
        m.add_node((i + 1) as i32, &coords).unwrap();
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
    let h = spec["h"].as_f64().unwrap();
    let section = ElasticMembranePlateSection::new(e, nu, h).unwrap();
    for (k, el) in spec["elements"].as_array().unwrap().iter().enumerate() {
        let tags: Vec<i32> = el
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_i64().unwrap() as i32)
            .collect();
        assert_eq!(tags.len(), 4);
        let tag = m
            .add_shell_mitc4([tags[0], tags[1], tags[2], tags[3]], section.clone())
            .unwrap();
        assert_eq!(tag, (k + 1) as i32);
    }
    for dia in spec["diaphragms"].as_array().unwrap() {
        let direction = dia["direction"].as_u64().unwrap() as usize;
        let master = dia["master"].as_i64().unwrap() as i32;
        let nodes: Vec<i32> = dia["nodes"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_i64().unwrap() as i32)
            .collect();
        m.rigid_diaphragm(direction, master, &nodes).unwrap();
    }
    let series = spec["series"].as_str().unwrap_or("Constant");
    let p = match series {
        "Linear" => m.plain_pattern_with(Box::new(Linear::default())),
        "Constant" => m.plain_pattern_with(Box::new(Constant::new(1.0))),
        other => panic!("unknown series {other}"),
    };
    for ld in spec["nodal_loads"].as_array().unwrap() {
        let tag = ld[0].as_i64().unwrap() as i32;
        let vals: Vec<f64> = ld
            .as_array()
            .unwrap()
            .iter()
            .skip(1)
            .map(|v| v.as_f64().unwrap())
            .collect();
        m.nodal_load(p, tag, vals).unwrap();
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
            "surfaceLoad" => {
                let idx = ld
                    .get("edge")
                    .or_else(|| ld.get("face"))
                    .and_then(|v| v.as_u64())
                    .unwrap_or(1) as usize;
                EleLoad::SurfaceLoad {
                    edge: idx,
                    values: vals,
                }
            }
            other => panic!("unknown ele load {other}"),
        };
        m.ele_load(p, tag, load).unwrap();
    }
    (m, p)
}

fn check_case(g: &Value, name: &str) -> Session {
    let spec = &g["values"][name];
    let rtol = g["tolerance"]["rtol"].as_f64().unwrap();
    let atol = g["tolerance"]["atol"].as_f64().unwrap();
    let ndf = spec["ndf"].as_u64().unwrap() as usize;
    let steps = spec["steps"].as_u64().unwrap() as usize;
    let (mut m, _) = build_from_spec(spec);
    m.run_static(SolverKind::BandGeneral, steps, 1.0)
        .unwrap_or_else(|e| panic!("{name}: static solve failed: {e}"));
    let u_g = spec["u"].as_array().unwrap();
    assert_eq!(u_g.len(), spec["nodes"].as_array().unwrap().len());
    for (i, row) in u_g.iter().enumerate() {
        let u = m.node_disp((i + 1) as i32).unwrap();
        for d in 0..ndf {
            let want = row[d].as_f64().unwrap();
            assert!(
                close(u[d], want, rtol, atol),
                "{name}: node {} dof {d} u = {} vs golden {want}",
                i + 1,
                u[d]
            );
        }
    }
    let r_g = spec["reactions"].as_array().unwrap();
    let r = m.reactions();
    assert_eq!(r.len(), r_g.len() * ndf);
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
    let f_g = spec["forces"].as_array().unwrap();
    assert_eq!(f_g.len(), spec["elements"].as_array().unwrap().len());
    for (k, row) in f_g.iter().enumerate() {
        let got = m.element_force((k + 1) as i32).unwrap();
        assert_eq!(got.len(), row.as_array().unwrap().len());
        for (j, want_v) in row.as_array().unwrap().iter().enumerate() {
            let want = want_v.as_f64().unwrap();
            assert!(
                close(got[j], want, rtol, atol),
                "{name}: element {} force[{j}] = {} vs golden {want}",
                k + 1,
                got[j]
            );
        }
    }
    m
}

fn dense_system_matrix(m: &mut Session) -> Vec<Vec<f64>> {
    let (n, trip) = m.system_matrix().unwrap();
    let mut k = vec![vec![0.0f64; n]; n];
    for (i, j, v) in trip {
        k[i][j] += v;
    }
    k
}

fn node_disp_vec(m: &Session, n_nodes: usize) -> Vec<Vec<f64>> {
    (1..=n_nodes)
        .map(|t| m.node_disp(t as i32).unwrap())
        .collect()
}

#[test]
fn golden_cases_match_all_fields() {
    let g = golden();
    let names = [
        "example7_1",
        "shell_plate_bending",
        "shell_membrane_patch",
        "shell_inclined_or_vertical",
        "shell_surface_or_body_load",
        "shell_wall_diaphragm",
        "shell_distorted",
        "shell_warped",
    ];
    for name in names {
        check_case(&g, name);
    }
}

#[test]
fn example7_1_key_values_and_reaction_balance() {
    let g = golden();
    let mut m = check_case(&g, "example7_1");
    let spec = &g["values"]["example7_1"];
    // tip/mid 位移关键值（5 步线性放大）
    let mid = m.node_disp(14).unwrap();
    assert!((mid[1] + 0.016_153_506_708_064_674).abs() < 1e-9);
    let side1 = m.node_disp(5).unwrap();
    assert!((side1[0] + 0.000_116_260_5).abs() < 1e-8);
    // 反力总和 = −总外载（5 步 × (0, −1, 0) → (0, +5, 0)）
    let r = m.reactions();
    let mut sum = [0.0f64; 6];
    for row in r.chunks(6) {
        for d in 0..6 {
            sum[d] += row[d];
        }
    }
    for d in 0..6 {
        let want = if d == 1 { 5.0 } else { 0.0 };
        assert!((sum[d] - want).abs() < 1e-9, "sumR[{d}] = {}", sum[d]);
    }
    // 固定节点的固定 dof 位移为 0（rx 自由，且非零）
    for &tag in &[1, 9, 10, 18, 19, 27] {
        let u = m.node_disp(tag).unwrap();
        for d in [0usize, 1, 2, 4, 5] {
            assert!(u[d].abs() < 1e-15, "node {tag} dof {d} = {}", u[d]);
        }
        assert!(u[3].abs() > 1e-9, "node {tag} rx should be free/nonzero");
    }
    // 总自由 dof 数 = 27×6
    let (n, _) = m.system_matrix().unwrap();
    assert_eq!(n, 27 * 6);
    let _ = spec;
}

#[test]
fn membrane_patch_exact_linear_field_and_stress() {
    let g = golden();
    let spec = &g["values"]["shell_membrane_patch"];
    let (mut m, _) = build_from_spec(spec);
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let ndf = 6usize;
    let e = spec["E"].as_f64().unwrap();
    let nu = spec["nu"].as_f64().unwrap();
    let h = spec["h"].as_f64().unwrap();
    let sigma0 = 5.0;
    let exx = sigma0 / e;
    let eyy = -nu * sigma0 / e;
    for (i, node) in spec["nodes"].as_array().unwrap().iter().enumerate() {
        let x = node[0].as_f64().unwrap();
        let y = node[1].as_f64().unwrap();
        let u = m.node_disp((i + 1) as i32).unwrap();
        assert!((u[0] - exx * x).abs() < 1e-12, "ux node {}", i + 1);
        assert!((u[1] - eyy * y).abs() < 1e-12, "uy node {}", i + 1);
        assert!(u[2].abs() < 1e-12);
    }
    // 单元应力/应变（4 GP × 6：[N11,N22,N12,M11,M22,M12] / [eps11,eps22,g12,k11,k22,k12]）
    for k in 1..=spec["elements"].as_array().unwrap().len() {
        let st = m.element_stress(k as i32).unwrap();
        let sr = m.element_strain(k as i32).unwrap();
        assert_eq!(st.len(), 24);
        assert_eq!(sr.len(), 24);
        for gp in 0..4 {
            assert!((st[gp * 6] - sigma0 * h).abs() < 1e-9, "N11");
            assert!(st[gp * 6 + 1].abs() < 1e-9, "N22");
            assert!(st[gp * 6 + 2].abs() < 1e-9, "N12");
            assert!(st[gp * 6 + 3].abs() < 1e-9, "M11");
            assert!(st[gp * 6 + 4].abs() < 1e-9, "M22");
            assert!(st[gp * 6 + 5].abs() < 1e-9, "M12");
            assert!((sr[gp * 6] - exx).abs() < 1e-12);
            assert!((sr[gp * 6 + 1] - eyy).abs() < 1e-12);
            assert!(sr[gp * 6 + 2].abs() < 1e-12);
            for j in 3..6 {
                assert!(sr[gp * 6 + j].abs() < 1e-12);
            }
        }
    }
    let r = m.reactions();
    let mut sx = 0.0;
    for row in r.chunks(ndf) {
        sx += row[0];
    }
    assert!((sx + sigma0 * h * 1.0).abs() < 1e-9, "sum Rx = {sx}");
}

fn check_entries(k: &[Vec<f64>], refs: &[(usize, usize, f64)], label: &str) {
    for &(i, j, want) in refs {
        let got = k[i][j];
        assert!(
            (got - want).abs() <= 1e-10 * want.abs().max(1.0),
            "{label}: K[{i}][{j}] = {got} vs {want} (rel {:.3e})",
            (got - want).abs() / want.abs().max(1.0)
        );
    }
}

#[test]
fn shell_stiffness_reference_matches_opensees_extraction_and_rigid_modes() {
    // OpenSees 3.8 ShellMITC4 逐列刚度提取（E=1000, nu=0.3, h=0.1；完整 24×24 见
    // oracle/probes/probe_shell_mitc4.py；此处嵌入代表性采样元）。
    let geoms: [StiffnessGeom; 4] = [
        (
            "unit",
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &[
                (0, 0, 52.655_677_655_677_65),
                (0, 5, -3.205_128_205_128_205),
                (2, 2, 21.367_521_367_521_366),
                (2, 3, 5.341_880_341_880_341_6),
                (2, 4, -5.341_880_341_880_34),
                (5, 5, 4.273_504_273_504_273),
                (2, 8, -5.341_880_341_880_341_6),
                (2, 14, -10.683_760_683_760_68),
            ],
            545.506_715_506_715_4,
        ),
        (
            "tilt",
            [
                [0.0, 0.0, 0.0],
                [2.0, 0.0, 0.5],
                [2.0, 1.0, 0.5],
                [0.0, 1.0, 0.0],
            ],
            &[
                (0, 0, 49.417_744_112_256_486),
                (0, 5, -6.866_660_324_212_416_5),
                (2, 2, 28.595_660_918_889_987),
                (2, 3, 10.753_449_186_974_162),
                (2, 4, -5.182_385_150_348_995_5),
                (5, 5, 8.619_721_862_319_336),
                (0, 2, 5.552_555_518_231_065),
                (2, 8, 5.413_741_630_275_285),
                (2, 14, -14.297_830_459_444_992),
            ],
            724.917_217_215_967_6,
        ),
        (
            "distorted",
            [
                [0.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [1.5, 1.0, 0.0],
                [0.2, 0.8, 0.0],
            ],
            &[
                (0, 0, 48.641_839_072_819_444),
                (0, 5, -5.769_230_769_230_769),
                (2, 2, 28.269_991_942_203_774),
                (2, 3, 8.708_729_677_593_409),
                (2, 4, -8.675_350_167_618_603),
                (5, 5, 6.623_931_623_931_625),
                (2, 8, 4.181_198_087_736_766_5),
                (2, 14, -14.667_746_475_170_228),
            ],
            675.357_356_438_462_8,
        ),
        (
            "warped",
            [
                [0.0, 0.0, 0.0],
                [2.0, 0.0, 0.15],
                [1.5, 1.0, 0.1],
                [0.2, 0.8, -0.12],
            ],
            &[
                (0, 0, 48.818_899_260_382_62),
                (0, 5, -5.906_185_042_513_058),
                (2, 2, 28.698_705_261_526_47),
                (2, 3, 8.722_085_000_717_374),
                (2, 4, -8.555_606_826_273_785),
                (5, 5, 6.668_330_905_578_063),
                (0, 2, 1.253_868_465_152_335_3),
                (1, 4, -0.446_364_547_092_885_76),
                (2, 8, 4.338_854_943_417_654),
                (2, 14, -14.882_312_270_195_087),
            ],
            676.212_239_119_075_5,
        ),
    ];
    for (label, coords, refs, trace_want) in geoms {
        let mut m = Session::new(3, 6).unwrap();
        for (i, c) in coords.iter().enumerate() {
            m.add_node((i + 1) as i32, c).unwrap();
        }
        let sec = ElasticMembranePlateSection::new(1000.0, 0.3, 0.1).unwrap();
        m.add_shell_mitc4([1, 2, 3, 4], sec).unwrap();
        let k = dense_system_matrix(&mut m);
        assert_eq!(k.len(), 24);
        check_entries(&k, refs, label);
        let trace: f64 = (0..24).map(|i| k[i][i]).sum();
        assert!(
            (trace - trace_want).abs() <= 1e-10 * trace_want.abs(),
            "{label}: trace {trace} vs {trace_want}"
        );
        // 对称
        for i in 0..24 {
            for j in 0..24 {
                assert!((k[i][j] - k[j][i]).abs() < 1e-8, "{label}: sym {i},{j}");
            }
        }
        // 6 刚体模态（对平面 z=0 的元素用局部/全局一致的坐标公式；对倾斜/翘曲仍以
        // 刚体平动 + 对节点坐标的刚体转动构造，任意 3D 刚体运动零能）
        let mut modes: Vec<[f64; 24]> = Vec::new();
        for axis in 0..3 {
            let mut v = [0.0f64; 24];
            for a in 0..4 {
                v[a * 6 + axis] = 1.0;
            }
            modes.push(v);
        }
        for axis in 0..3 {
            let mut v = [0.0f64; 24];
            // θ = e_axis；u = θ × r
            for a in 0..4 {
                let r = coords[a];
                let u = match axis {
                    0 => [0.0, -r[2], r[1]],
                    1 => [r[2], 0.0, -r[0]],
                    _ => [-r[1], r[0], 0.0],
                };
                v[a * 6] = u[0];
                v[a * 6 + 1] = u[1];
                v[a * 6 + 2] = u[2];
                v[a * 6 + 3 + axis] = 1.0;
            }
            modes.push(v);
        }
        let planar = label != "warped";
        for (mi, mode) in modes.iter().enumerate() {
            if !planar && mi >= 3 {
                // 翘曲四边形用平均平面投影（与 OpenSees 一致）：绕轴刚体转动会因
                // 节点离面翘曲产生少量伪应变能，故只验证 3 个平动模态零能。
                continue;
            }
            let mut norm2 = 0.0;
            for i in 0..24 {
                let mut f = 0.0;
                for j in 0..24 {
                    f += k[i][j] * mode[j];
                }
                norm2 += f * f;
            }
            assert!(
                norm2.sqrt() < 1e-8,
                "{label}: rigid mode {mi} norm = {}",
                norm2.sqrt()
            );
        }
    }
}

#[test]
fn surface_and_body_eleload_match_explicit_nodal_loads_and_errors() {
    // 单壳单位正方形，左边（节点 1,4）固支：eleLoad 与显式等价节点荷载一致
    let build = |use_eleload: bool| -> Session {
        let mut m = Session::new(3, 6).unwrap();
        let coords = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        for (i, c) in coords.iter().enumerate() {
            m.add_node((i + 1) as i32, c).unwrap();
        }
        m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
        m.fix_node(4, &[0, 1, 2, 3, 4, 5]).unwrap();
        let sec = ElasticMembranePlateSection::new(1000.0, 0.3, 0.2).unwrap();
        let tag = m.add_shell_mitc4([1, 2, 3, 4], sec).unwrap();
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        if use_eleload {
            m.ele_load(
                p,
                tag,
                EleLoad::BodyForce {
                    values: vec![0.0, 0.0, -1.0],
                },
            )
            .unwrap();
            m.ele_load(
                p,
                tag,
                EleLoad::SurfaceLoad {
                    edge: 1,
                    values: vec![1.0, 0.0, 0.0],
                },
            )
            .unwrap();
        } else {
            // 等价节点力：体 h·A/4·b = 0.05[0,0,-1]；面 A/4·t = 0.25[1,0,0]
            for t in 1..=4 {
                m.nodal_load(p, t, vec![0.25, 0.0, -0.05, 0.0, 0.0, 0.0])
                    .unwrap();
            }
        }
        m
    };
    let mut ma = build(true);
    let mut mb = build(false);
    ma.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    mb.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    for t in 1..=4 {
        let ua = ma.node_disp(t).unwrap();
        let ub = mb.node_disp(t).unwrap();
        for d in 0..6 {
            assert!((ua[d] - ub[d]).abs() < 1e-12, "node {t} dof {d}");
        }
    }
    let ra = ma.reactions();
    let rb = mb.reactions();
    for i in 0..ra.len() {
        assert!((ra[i] - rb[i]).abs() < 1e-9, "reaction {i}");
    }
    let fa = ma.element_force(1).unwrap();
    let fb = mb.element_force(1).unwrap();
    for i in 0..24 {
        assert!((fa[i] - fb[i]).abs() < 1e-9, "force {i}");
    }
    // eleLoad 错误码
    let mut m = Session::new(3, 6).unwrap();
    for (i, c) in [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
    ]
    .iter()
    .enumerate()
    {
        m.add_node((i + 1) as i32, c).unwrap();
    }
    let sec = ElasticMembranePlateSection::new(1000.0, 0.3, 0.1).unwrap();
    let el = m.add_shell_mitc4([1, 2, 3, 4], sec).unwrap();
    let truss = m
        .add_truss(
            1,
            2,
            1.0,
            Box::new(feajs_materials::Elastic::new(1000.0).unwrap()),
        )
        .unwrap();
    let p = m.plain_pattern();
    assert!(matches!(
        m.ele_load(
            p,
            el,
            EleLoad::SurfaceLoad {
                edge: 2,
                values: vec![1.0, 0.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            el,
            EleLoad::SurfaceLoad {
                edge: 0,
                values: vec![1.0, 0.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            el,
            EleLoad::BodyForce {
                values: vec![1.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            el,
            EleLoad::SurfaceLoad {
                edge: 1,
                values: vec![1.0, f64::NAN, 0.0]
            }
        ),
        Err(feajs_core::FeaError::NonFinite(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            el,
            EleLoad::BodyForce {
                values: vec![0.0, 0.0, f64::INFINITY]
            }
        ),
        Err(feajs_core::FeaError::NonFinite(_))
    ));
    assert!(matches!(
        m.ele_load(
            p,
            truss,
            EleLoad::BodyForce {
                values: vec![1.0, 0.0, 0.0]
            }
        ),
        Err(feajs_core::FeaError::Unimplemented(_))
    ));
}

fn assert_plane_relation(
    disp: &[Vec<f64>],
    coords: &[[f64; 3]],
    dir: usize,
    master: usize,
    slaves: &[usize],
) {
    let um = &disp[master];
    let cm = coords[master];
    for &s in slaves {
        let us = &disp[s];
        let cs = coords[s];
        let dx = cs[0] - cm[0];
        let dy = cs[1] - cm[1];
        let dz = cs[2] - cm[2];
        let (got, want) = match dir {
            1 => (
                (us[1], us[2], us[3]),
                (um[1] - dz * um[3], um[2] + dy * um[3], um[3]),
            ),
            2 => (
                (us[0], us[2], us[4]),
                (um[0] + dz * um[4], um[2] - dx * um[4], um[4]),
            ),
            3 => (
                (us[0], us[1], us[5]),
                (um[0] - dy * um[5], um[1] + dx * um[5], um[5]),
            ),
            _ => unreachable!(),
        };
        let g = [got.0, got.1, got.2];
        let w = [want.0, want.1, want.2];
        for k in 0..3 {
            assert!(
                (g[k] - w[k]).abs() < 1e-9 * (1.0 + w[k].abs()),
                "dir {dir} slave {s} component {k}: {} vs {}",
                g[k],
                w[k]
            );
        }
    }
}

/// 竖直壳墙网格：`dir=2` 为 xz 平面（y=0）；节点 tag = 1 + j*3 + i（i 沿 x，j 沿 z）。
fn build_xz_wall() -> (Session, [[f64; 3]; 9]) {
    let mut coords = [[0.0f64; 3]; 9];
    let mut m = Session::new(3, 6).unwrap();
    for j in 0..3 {
        for i in 0..3 {
            let tag = 1 + j * 3 + i;
            coords[(tag - 1) as usize] = [i as f64, 0.0, j as f64];
            m.add_node(tag, &[i as f64, 0.0, j as f64]).unwrap();
        }
    }
    let sec = ElasticMembranePlateSection::new(2000.0, 0.25, 0.1).unwrap();
    for j in 0..2 {
        for i in 0..2 {
            let a = 1 + j * 3 + i;
            m.add_shell_mitc4([a, a + 1, a + 4, a + 3], sec.clone())
                .unwrap();
        }
    }
    for tag in 1..=3 {
        m.fix_node(tag, &[0, 1, 2, 3, 4, 5]).unwrap();
    }
    (m, coords)
}

#[test]
fn diaphragm_three_directions_relations_and_multiple_levels() {
    // ---- dir=2：xz 平面墙（两层隔板：中层 master 5 slaves [4,6]，顶层 master 8 slaves [7,9]）
    {
        let (mut m, coords) = build_xz_wall();
        m.rigid_diaphragm(2, 5, &[4, 6]).unwrap();
        m.rigid_diaphragm(2, 8, &[7, 9]).unwrap();
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 9, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            .unwrap();
        m.nodal_load(p, 4, vec![0.0, -0.2, 0.0, 0.0, 0.0, 0.0])
            .unwrap();
        m.nodal_load(p, 8, vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            .unwrap();
        m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
        let disp = node_disp_vec(&m, 9);
        assert_plane_relation(&disp, &coords, 2, 4, &[3, 5]);
        assert_plane_relation(&disp, &coords, 2, 7, &[6, 8]);
        let r = m.reactions();
        let mut sum = [0.0f64; 6];
        for row in r.chunks(6) {
            for d in 0..6 {
                sum[d] += row[d];
            }
        }
        // 总荷载 (1, -0.2, 0) → 反力和 (−1, +0.2, 0)
        assert!((sum[0] + 1.0).abs() < 1e-9);
        assert!((sum[1] - 0.2).abs() < 1e-9);
    }
    // ---- dir=1：yz 平面墙（x=0），base z=0 固定，顶层 master 8 slaves [7,9]
    {
        let mut m = Session::new(3, 6).unwrap();
        let mut coords = [[0.0f64; 3]; 9];
        for j in 0..3 {
            for i in 0..3 {
                let tag = 1 + j * 3 + i;
                let c = [0.0, i as f64, j as f64];
                coords[(tag - 1) as usize] = c;
                m.add_node(tag, &c).unwrap();
            }
        }
        let sec = ElasticMembranePlateSection::new(1500.0, 0.25, 0.1).unwrap();
        for j in 0..2 {
            for i in 0..2 {
                let a = 1 + j * 3 + i;
                m.add_shell_mitc4([a, a + 1, a + 4, a + 3], sec.clone())
                    .unwrap();
            }
        }
        for tag in 1..=3 {
            m.fix_node(tag, &[0, 1, 2, 3, 4, 5]).unwrap();
        }
        m.rigid_diaphragm(1, 8, &[7, 9]).unwrap();
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 7, vec![0.5, 0.0, 0.0, 0.0, 0.0, 0.0])
            .unwrap();
        m.nodal_load(p, 9, vec![0.0, 0.4, 0.2, 0.0, 0.0, 0.0])
            .unwrap();
        m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
        let disp = node_disp_vec(&m, 9);
        assert_plane_relation(&disp, &coords, 1, 7, &[6, 8]);
    }
    // ---- dir=3：xy 平面板 [0,2]×[0,1]（左边界 x=0 全固定），master 6 slaves [3,9]
    {
        let mut m = Session::new(3, 6).unwrap();
        let mut coords = [[0.0f64; 3]; 9];
        for j in 0..3 {
            for i in 0..3 {
                let tag = 1 + j * 3 + i;
                let c = [i as f64, 0.5 * j as f64, 0.0];
                coords[(tag - 1) as usize] = c;
                m.add_node(tag, &c).unwrap();
            }
        }
        let sec = ElasticMembranePlateSection::new(1500.0, 0.3, 0.1).unwrap();
        for j in 0..2 {
            for i in 0..2 {
                let a = 1 + j * 3 + i;
                m.add_shell_mitc4([a, a + 1, a + 4, a + 3], sec.clone())
                    .unwrap();
            }
        }
        for tag in [1, 4, 7] {
            m.fix_node(tag, &[0, 1, 2, 3, 4, 5]).unwrap();
        }
        m.rigid_diaphragm(3, 6, &[3, 9]).unwrap();
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 9, vec![0.0, 0.0, 0.2, 0.0, 0.0, 0.0])
            .unwrap();
        m.nodal_load(p, 6, vec![0.4, 0.0, 0.0, 0.0, 0.0, 0.0])
            .unwrap();
        m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
        let disp = node_disp_vec(&m, 9);
        assert_plane_relation(&disp, &coords, 3, 5, &[2, 8]);
    }
}

#[test]
fn wall_diaphragm_full_k_residual_and_master_fixed_dofs() {
    // golden 墙模型：检查约束关系、反力平衡、systemMatrix() 仍返回完整 K 且 R = K u − P
    let g = golden();
    let spec = &g["values"]["shell_wall_diaphragm"];
    let (mut m, _) = build_from_spec(spec);
    let k = dense_system_matrix(&mut m);
    assert_eq!(k.len(), 9 * 6);
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let coords: Vec<[f64; 3]> = spec["nodes"]
        .as_array()
        .unwrap()
        .iter()
        .map(|n| {
            [
                n[0].as_f64().unwrap(),
                n[1].as_f64().unwrap(),
                n[2].as_f64().unwrap(),
            ]
        })
        .collect();
    let disp = node_disp_vec(&m, 9);
    // master = node8 (index7), slaves nodes 7(index6),9(index8)
    assert_plane_relation(&disp, &coords, 2, 7, &[6, 8]);
    // 完整 K 响应：K u − P = reactions（含固定/从节点约束反力）
    let n = 9 * 6;
    let mut u = vec![0.0f64; n];
    for (i, row) in disp.iter().enumerate() {
        for d in 0..6 {
            u[i * 6 + d] = row[d];
        }
    }
    let mut p = vec![0.0f64; n];
    p[8 * 6] += 1.0; // node9 fx
    p[6 * 6 + 1] += -0.3; // node7 fy
    let mut ku = vec![0.0f64; n];
    for i in 0..n {
        for j in 0..n {
            ku[i] += k[i][j] * u[j];
        }
    }
    let r = m.reactions();
    for i in 0..n {
        assert!((ku[i] - p[i] - r[i]).abs() < 1e-9, "residual {i}");
    }
    let mut sum = [0.0f64; 6];
    for row in r.chunks(6) {
        for d in 0..6 {
            sum[d] += row[d];
        }
    }
    assert!((sum[0] + 1.0).abs() < 1e-9);
    assert!((sum[1] - 0.3).abs() < 1e-9);

    // 主节点部分固定：固定 node8 的 ux（dof0，dir=2 平面内平动）；从节点 ux 随之 = 0，
    // 约束关系仍成立（out-of-plane uy 与 uz/ry 自由）。
    let (mut m2, coords2) = build_xz_wall();
    m2.fix_node(8, &[0]).unwrap();
    m2.rigid_diaphragm(2, 8, &[7, 9]).unwrap();
    let p2 = m2.plain_pattern_with(Box::new(Constant::new(1.0)));
    m2.nodal_load(p2, 9, vec![0.5, 0.6, 0.0, 0.0, 0.0, 0.0])
        .unwrap();
    m2.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let disp2 = node_disp_vec(&m2, 9);
    assert!(disp2[7][0].abs() < 1e-12);
    assert!(disp2[6][0].abs() < 1e-12);
    assert!(disp2[8][0].abs() < 1e-12);
    assert_plane_relation(&disp2, &coords2, 2, 7, &[6, 8]);
    // 隔板约束从节点面内位移关系在主节点固定后仍满足（沿 z 平移由 master 提供）
    let r2 = m2.reactions();
    let mut sum2 = [0.0f64; 6];
    for row in r2.chunks(6) {
        for d in 0..6 {
            sum2[d] += row[d];
        }
    }
    assert!((sum2[0] + 0.5).abs() < 1e-9);
    assert!((sum2[1] + 0.6).abs() < 1e-9);
}

#[test]
fn rigid_diaphragm_validation_and_unsupported_paths() {
    use feajs_core::FeaError;
    // 维度不符
    {
        let mut m = Session::new(2, 2).unwrap();
        m.add_node(1, &[0.0, 0.0]).unwrap();
        m.add_node(2, &[1.0, 0.0]).unwrap();
        assert!(matches!(
            m.rigid_diaphragm(3, 1, &[2]),
            Err(FeaError::BadArgs(_))
        ));
    }
    {
        let mut m = Session::new(3, 3).unwrap();
        m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
        m.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
        assert!(matches!(
            m.rigid_diaphragm(3, 1, &[2]),
            Err(FeaError::BadArgs(_))
        ));
    }
    let mut m = Session::new(3, 6).unwrap();
    for (i, c) in [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
    ]
    .iter()
    .enumerate()
    {
        m.add_node((i + 1) as i32, c).unwrap();
    }
    assert!(matches!(
        m.rigid_diaphragm(0, 1, &[2]),
        Err(FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.rigid_diaphragm(4, 1, &[2]),
        Err(FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.rigid_diaphragm(3, 1, &[]),
        Err(FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.rigid_diaphragm(3, 99, &[2]),
        Err(FeaError::NotFound { kind: "node", .. })
    ));
    assert!(matches!(
        m.rigid_diaphragm(3, 1, &[99]),
        Err(FeaError::NotFound { kind: "node", .. })
    ));
    assert!(matches!(
        m.rigid_diaphragm(3, 1, &[2, 2]),
        Err(FeaError::BadArgs(_))
    ));
    // master 不能在 slaves 中
    assert!(matches!(
        m.rigid_diaphragm(3, 1, &[1, 2]),
        Err(FeaError::BadArgs(_))
    ));
    // 不共面（dir=3 为 xy 平面；节点 3 z=0，节点 4 z=0；把节点 4 改到 z=0.5 的模型）
    {
        let mut mc = Session::new(3, 6).unwrap();
        mc.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
        mc.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
        mc.add_node(3, &[2.0, 0.0, 0.5]).unwrap();
        let err = mc.rigid_diaphragm(3, 1, &[2, 3]).unwrap_err();
        assert_eq!(err.code(), "badArgs");
        assert!(err.to_string().contains("plane"), "message: {err}");
    }
    // 重复从节点（跨隔板）
    assert!(m.rigid_diaphragm(3, 1, &[2]).is_ok());
    assert!(matches!(
        m.rigid_diaphragm(3, 3, &[2]),
        Err(FeaError::BadArgs(_))
    ));
    // 从节点被固定的受约束 dof → 求解时 badArgs（dir3 约束 ux,uy,rz）
    {
        let mut mf = Session::new(3, 6).unwrap();
        for (i, c) in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
        .iter()
        .enumerate()
        {
            mf.add_node((i + 1) as i32, c).unwrap();
        }
        let sec = ElasticMembranePlateSection::new(1000.0, 0.3, 0.1).unwrap();
        mf.add_shell_mitc4([1, 2, 3, 4], sec).unwrap();
        mf.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
        mf.fix_node(2, &[0]).unwrap(); // slave constrained ux fixed
        mf.rigid_diaphragm(3, 1, &[2]).unwrap();
        let p = mf.plain_pattern();
        mf.nodal_load(p, 3, vec![0.0, 0.0, 0.1, 0.0, 0.0, 0.0])
            .unwrap();
        assert!(matches!(
            mf.run_static(SolverKind::BandGeneral, 1, 1.0),
            Err(FeaError::BadArgs(_))
        ));
    }
    // transient 遇隔板 → unimplemented（Session 入口与 TransientContext 都拒绝）
    {
        let mut mt = Session::new(3, 6).unwrap();
        mt.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
        mt.add_node(2, &[1.0, 0.0, 0.0]).unwrap();
        mt.rigid_diaphragm(3, 1, &[2]).unwrap();
        let err = mt
            .run_transient(
                SolverKind::BandGeneral,
                1,
                0.1,
                Newmark::default(),
                Algorithm::Linear,
            )
            .unwrap_err();
        assert_eq!(err.code(), "unimplemented");
        assert!(err.to_string().contains("rigidDiaphragm"), "message: {err}");
    }
    // DisplacementControl 遇隔板 → unimplemented
    {
        let (mut md, _) = build_xz_wall();
        md.rigid_diaphragm(2, 8, &[7, 9]).unwrap();
        let err = md
            .run_displacement_control(
                SolverKind::BandGeneral,
                1,
                9,
                0,
                0.1,
                Algorithm::NewtonRaphson {
                    tol: 1e-8,
                    max_iter: 20,
                },
            )
            .unwrap_err();
        assert_eq!(err.code(), "unimplemented");
        assert!(err.to_string().contains("DisplacementControl"));
    }
}

#[test]
fn shell_construction_geometry_errors_and_queries() {
    use feajs_core::FeaError;
    // 维度不符 / 缺节点 / 几何非法
    {
        let mut m = Session::new(2, 2).unwrap();
        let sec = ElasticMembranePlateSection::new(1000.0, 0.3, 0.1).unwrap();
        assert!(matches!(
            m.add_shell_mitc4([1, 2, 3, 4], sec),
            Err(FeaError::BadArgs(_))
        ));
    }
    {
        let mut m = Session::new(3, 3).unwrap();
        let sec = ElasticMembranePlateSection::new(1000.0, 0.3, 0.1).unwrap();
        assert!(matches!(
            m.add_shell_mitc4([1, 2, 3, 4], sec),
            Err(FeaError::BadArgs(_))
        ));
    }
    let mut m = Session::new(3, 6).unwrap();
    // 凹 / 自交（蝶形）/ 共线退化
    for (idx, coords) in [
        [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [1.5, 0.1, 0.0],
            [0.0, 1.0, 0.0],
        ],
        [
            [0.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ],
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
        ],
    ]
    .iter()
    .enumerate()
    {
        let mut mg = Session::new(3, 6).unwrap();
        for (i, c) in coords.iter().enumerate() {
            mg.add_node((i + 1) as i32, c).unwrap();
        }
        let sec = ElasticMembranePlateSection::new(1000.0, 0.3, 0.1).unwrap();
        assert!(
            matches!(
                mg.add_shell_mitc4([1, 2, 3, 4], sec),
                Err(FeaError::BadArgs(_))
            ),
            "geometry case {idx} should be rejected"
        );
    }
    // 重复节点 tag / 缺失节点
    for (i, c) in [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
    ]
    .iter()
    .enumerate()
    {
        m.add_node((i + 1) as i32, c).unwrap();
    }
    let sec = ElasticMembranePlateSection::new(1000.0, 0.3, 0.1).unwrap();
    assert!(matches!(
        m.add_shell_mitc4([1, 1, 2, 3], sec.clone()),
        Err(FeaError::BadArgs(_))
    ));
    assert!(matches!(
        m.add_shell_mitc4([1, 2, 3, 99], sec.clone()),
        Err(FeaError::NotFound { kind: "node", .. })
    ));
    let el = m.add_shell_mitc4([1, 2, 3, 4], sec.clone()).unwrap();
    // 未求解前 stress/strain = 24×0
    assert_eq!(m.element_stress(el).unwrap(), vec![0.0; 24]);
    assert_eq!(m.element_strain(el).unwrap(), vec![0.0; 24]);
    // 单壳 model：K u = element_force，reactions = K u − P
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![0.2, -0.1, 0.3, 0.01, -0.02, 0.03])
        .unwrap();
    m.nodal_load(p, 3, vec![0.0, 0.0, -0.2, 0.0, 0.0, 0.0])
        .unwrap();
    let k = dense_system_matrix(&mut m);
    m.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let u_nodes = node_disp_vec(&m, 4);
    let mut u = [0.0f64; 24];
    for (i, row) in u_nodes.iter().enumerate() {
        for d in 0..6 {
            u[i * 6 + d] = row[d];
        }
    }
    let f = m.element_force(el).unwrap();
    let mut pv = [0.0f64; 24];
    pv[6] = 0.2;
    pv[7] = -0.1;
    pv[8] = 0.3;
    pv[9] = 0.01;
    pv[10] = -0.02;
    pv[11] = 0.03;
    pv[12 + 2] = -0.2;
    for i in 0..24 {
        let mut ku = 0.0;
        for j in 0..24 {
            ku += k[i][j] * u[j];
        }
        assert!(
            (ku - f[i]).abs() < 1e-8,
            "K u[{i}] = {ku} vs force {}",
            f[i]
        );
    }
    let r = m.reactions();
    for i in 0..24 {
        assert!(
            (r[i] - (f[i] - pv[i])).abs() < 1e-8,
            "reaction {i}: {} vs {}",
            r[i],
            f[i] - pv[i]
        );
    }
    // 非法壳截面 / 载荷已由 shell_section 与 eleLoad 测试覆盖；此处检查壳 stress/strain 查询长度
    let st = m.element_stress(el).unwrap();
    let sr = m.element_strain(el).unwrap();
    assert_eq!(st.len(), 24);
    assert_eq!(sr.len(), 24);
    assert!(st.iter().any(|v| v.abs() > 1e-9));
}

/// M4-03 审查修订：隔板 Newton 与无隔板统一为 `NormDispIncr`（先解 K_r Δu_r = TᵀR、
/// 更新 u、再判 `‖Δu‖₂ < tol`）——线性弹性步 2 次迭代；小荷载不得在求解前按力残差早退。
#[test]
fn diaphragm_newton_norm_disp_semantics_and_tiny_load() {
    // 背景墙：2×2 ShellMITC4 + 顶层刚性隔板（dir=2, master=8, slaves=[7,9]）
    let build = |fx: f64| -> (Session, RunStats) {
        let (mut m, _) = build_xz_wall();
        m.rigid_diaphragm(2, 8, &[7, 9]).unwrap();
        let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
        m.nodal_load(p, 9, vec![fx, 0.0, 0.0, 0.0, 0.0, 0.0])
            .unwrap();
        let st = m
            .run_static_with(
                SolverKind::BandGeneral,
                1,
                1.0,
                Algorithm::NewtonRaphson {
                    tol: 1e-10,
                    max_iter: 20,
                },
            )
            .unwrap();
        (m, st)
    };
    // 正常荷载 fx=1：Newton 线性弹性步 = 2 次迭代，最终 ‖Δu‖₂ < tol
    let (m_n, st_n) = build(1.0);
    assert_eq!(
        st_n.iterations,
        vec![2],
        "linear elastic Newton step = 2 iters"
    );
    assert!(
        st_n.norms[0] < 1e-10,
        "final NormDispIncr = {}",
        st_n.norms[0]
    );
    // 与 Linear 解一致
    let (mut m_l, _) = build_xz_wall();
    m_l.rigid_diaphragm(2, 8, &[7, 9]).unwrap();
    let pl = m_l.plain_pattern_with(Box::new(Constant::new(1.0)));
    m_l.nodal_load(pl, 9, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        .unwrap();
    let st_l = m_l
        .run_static_with(SolverKind::BandGeneral, 1, 1.0, Algorithm::Linear)
        .unwrap();
    assert_eq!(st_l.iterations, vec![1]);
    for d in 0..6 {
        let a = node_disp_vec(&m_n, 9)[8][d];
        let b = node_disp_vec(&m_l, 9)[8][d];
        assert!((a - b).abs() < 1e-12, "dof {d}: newton {a} vs linear {b}");
    }
    // 极小荷载 fx=1e-12（< tol）：仍须真正求解一次（iterations=[1]，位移非零且与 Linear 一致），
    // 不得以 ‖R‖₂=1e-12<tol 在求解前返回 u=0（审查 M1 反例）。
    let (m_t, st_t) = build(1e-12);
    assert_eq!(st_t.iterations, vec![1]);
    let (mut m_tl, _) = build_xz_wall();
    m_tl.rigid_diaphragm(2, 8, &[7, 9]).unwrap();
    let pt = m_tl.plain_pattern_with(Box::new(Constant::new(1.0)));
    m_tl.nodal_load(pt, 9, vec![1e-12, 0.0, 0.0, 0.0, 0.0, 0.0])
        .unwrap();
    m_tl.run_static_with(SolverKind::BandGeneral, 1, 1.0, Algorithm::Linear)
        .unwrap();
    let ut = node_disp_vec(&m_t, 9);
    let ult = node_disp_vec(&m_tl, 9);
    assert!(ut[8][0].abs() > 1e-16, "tiny-load ux must be non-zero");
    for d in 0..6 {
        let scale = ult[8][d].abs().max(1e-30);
        assert!(
            (ut[8][d] - ult[8][d]).abs() <= 1e-9 * scale,
            "tiny-load dof {d}: {} vs {}",
            ut[8][d],
            ult[8][d]
        );
    }
}

/// 隔板链：同一从节点同时作为下一层隔板主节点（`8 ← 7 ← 9`）应递归展开为与
/// 单隔板 `8 ← {7, 9}` 等价的约束（`diaphragm::resolve` 递归 + 环检测）。
#[test]
fn diaphragm_chain_slave_as_master_matches_single_diaphragm() {
    // 基线：单隔板 master 8, slaves [7, 9]
    let (mut base, _) = build_xz_wall();
    base.rigid_diaphragm(2, 8, &[7, 9]).unwrap();
    let pb = base.plain_pattern_with(Box::new(Constant::new(1.0)));
    base.nodal_load(pb, 9, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        .unwrap();
    base.nodal_load(pb, 7, vec![0.0, -0.3, 0.0, 0.0, 0.0, 0.0])
        .unwrap();
    base.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let ub = node_disp_vec(&base, 9);

    // 链式：隔板 A（8 ← 7），隔板 B（7 ← 9）——7 同时是从节点与主节点
    let (mut ch, _) = build_xz_wall();
    ch.rigid_diaphragm(2, 8, &[7]).unwrap();
    ch.rigid_diaphragm(2, 7, &[9]).unwrap();
    let pc = ch.plain_pattern_with(Box::new(Constant::new(1.0)));
    ch.nodal_load(pc, 9, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        .unwrap();
    ch.nodal_load(pc, 7, vec![0.0, -0.3, 0.0, 0.0, 0.0, 0.0])
        .unwrap();
    ch.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let uc = node_disp_vec(&ch, 9);
    for n in 0..9 {
        for d in 0..6 {
            assert!(
                (uc[n][d] - ub[n][d]).abs() < 1e-10,
                "node {} dof {d}: chain {} vs single {}",
                n + 1,
                uc[n][d],
                ub[n][d]
            );
        }
    }
    let rb = base.reactions();
    let rc = ch.reactions();
    for i in 0..rb.len() {
        assert!(
            (rb[i] - rc[i]).abs() < 1e-9,
            "reaction {i}: chain {} vs single {}",
            rc[i],
            rb[i]
        );
    }
    // 环（8 ← 7 与 7 ← 8 同时约束）→ badArgs，不得死循环
    let (mut cyc, _) = build_xz_wall();
    cyc.rigid_diaphragm(2, 8, &[7]).unwrap();
    cyc.rigid_diaphragm(2, 7, &[8]).unwrap();
    let pcy = cyc.plain_pattern_with(Box::new(Constant::new(1.0)));
    cyc.nodal_load(pcy, 9, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        .unwrap();
    let err = cyc.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap_err();
    assert!(
        matches!(err, feajs_core::FeaError::BadArgs(ref m) if m.contains("cyclic")),
        "cycle error = {err:?}"
    );
}

/// M4-03 审查修订：直接构造 `TransientContext::new` 遇隔板必须 `unimplemented`
/// （此前只经 `Session::run_transient` 间接覆盖）。
#[test]
fn transient_context_new_rejects_diaphragm_directly() {
    let (mut m, _) = build_xz_wall();
    m.rigid_diaphragm(2, 8, &[7, 9]).unwrap();
    let err = match feajs_analysis::TransientContext::new(&mut m.domain) {
        Ok(_) => panic!("expected TransientContext::new to reject diaphragm"),
        Err(e) => e,
    };
    assert!(
        matches!(err, feajs_core::FeaError::Unimplemented(_)),
        "expected unimplemented, got {err:?}"
    );
}
