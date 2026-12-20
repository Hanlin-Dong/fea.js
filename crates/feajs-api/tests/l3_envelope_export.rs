// SPDX-License-Identifier: MIT OR Apache-2.0
//! L3 · M3-06：`EnvelopeRecorder`（包络极值 + 首次时刻）与二进制矩阵导出（COO 字节布局）。

use feajs_api::{
    coo_to_bytes, Algorithm, Constant, Envelope, Linear, Newmark, NodeResponse, RecorderSpec,
    Session,
};
use feajs_materials::Elastic;
use feajs_numerics::SolverKind;

fn build_sdof() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.set_node_mass(2, &[1.0, 0.0]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    m.set_rayleigh(0.2, 0.0).unwrap();
    m
}

fn u32_at(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes(b[off..off + 4].try_into().unwrap())
}

fn f64_at(b: &[u8], off: usize) -> f64 {
    f64::from_le_bytes(b[off..off + 8].try_into().unwrap())
}

/// 解码二进制 COO 并对照三元组列表（`n`, `nnz`, 逐项值/行/列）。
fn check_coo_bytes(bytes: &[u8], n: usize, trip: &[(usize, usize, f64)]) {
    let nnz = trip.len();
    assert_eq!(bytes.len(), 8 + 16 * nnz, "byte length");
    assert_eq!(u32_at(bytes, 0) as usize, n, "header n");
    assert_eq!(u32_at(bytes, 4) as usize, nnz, "header nnz");
    for (k, &(r, c, v)) in trip.iter().enumerate() {
        assert_eq!(f64_at(bytes, 8 + 8 * k), v, "value[{k}]");
        assert_eq!(u32_at(bytes, 8 + 8 * nnz + 4 * k) as usize, r, "row[{k}]");
        assert_eq!(u32_at(bytes, 8 + 12 * nnz + 4 * k) as usize, c, "col[{k}]");
    }
}

#[test]
fn envelope_tracks_extremes_and_times_like_recorder_history() {
    let mut m = build_sdof();
    let spec = RecorderSpec::Node {
        node: 2,
        dof: 0,
        response: NodeResponse::Disp,
    };
    let r = m.add_recorder(spec).unwrap();
    let e = m.add_envelope_recorder(spec).unwrap();
    m.run_transient(
        SolverKind::BandGeneral,
        40,
        0.05,
        Newmark::default(),
        Algorithm::Linear,
    )
    .unwrap();
    let (times, vals) = {
        let rec = &m.recorders[r];
        (rec.times.clone(), rec.values.clone())
    };
    assert_eq!(vals.len(), 40);
    // 由 recorder 历史独立计算包络（并列保留首次出现）
    let (mut mx, mut mxt, mut mn, mut mnt, mut ax, mut axt) =
        (f64::NAN, f64::NAN, f64::NAN, f64::NAN, f64::NAN, f64::NAN);
    for (&t, &v) in times.iter().zip(vals.iter()) {
        if mx.is_nan() || v > mx {
            mx = v;
            mxt = t;
        }
        if mn.is_nan() || v < mn {
            mn = v;
            mnt = t;
        }
        if ax.is_nan() || v.abs() > ax.abs() {
            ax = v;
            axt = t;
        }
    }
    let env = &m.envelopes[e];
    assert_eq!(env.count, 40);
    assert_eq!(env.max, mx);
    assert_eq!(env.max_time, mxt);
    assert_eq!(env.min, mn);
    assert_eq!(env.min_time, mnt);
    assert_eq!(env.abs_max, ax);
    assert_eq!(env.abs_max_time, axt);
    // 非平凡：有响应变化（αM 阻尼下位移接近单调趋稳，极值不同）
    assert!(env.max > env.min + 1e-3, "max={} min={}", env.max, env.min);
}

#[test]
fn envelope_ties_first_occurrence_and_nan_skipped() {
    let spec = RecorderSpec::Node {
        node: 1,
        dof: 0,
        response: NodeResponse::Disp,
    };
    let mut e = Envelope::new(spec);
    // 空包络 → 全部 NaN、count 0
    assert_eq!(e.count, 0);
    assert!(e.max.is_nan() && e.max_time.is_nan() && e.min.is_nan());
    assert!(e.abs_max.is_nan() && e.abs_max_time.is_nan());

    e.update(0.1, 1.0);
    e.update(0.2, 2.0);
    e.update(0.3, 2.0); // 并列 max → 保留首次 0.2
    e.update(0.4, -3.0);
    e.update(0.5, 3.0); // max 刷新为 3；|3| 与 |-3| 并列 → absMax 保留首次 0.4（带符号值 -3.0）
    e.update(0.55, 3.0); // 并列 max → 保留首次 0.5
    e.update(0.6, f64::NAN); // NaN 计入 count，不参与极值
    assert_eq!(e.count, 7);
    assert_eq!((e.max, e.max_time), (3.0, 0.5));
    assert_eq!((e.min, e.min_time), (-3.0, 0.4));
    assert_eq!((e.abs_max, e.abs_max_time), (-3.0, 0.4));

    e.clear();
    assert_eq!(e.count, 0);
    assert!(e.max.is_nan() && e.min.is_nan() && e.abs_max.is_nan());
    // clear 后继续记录
    e.update(0.7, -1.0);
    assert_eq!(e.count, 1);
    assert_eq!((e.max, e.min, e.abs_max), (-1.0, -1.0, -1.0));
}

#[test]
fn envelope_validation_and_element_axial() {
    let mut m = build_sdof();
    // 节点不存在 → notFound
    let e = m
        .add_envelope_recorder(RecorderSpec::Node {
            node: 99,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap_err();
    assert_eq!(e.code(), "notFound");
    // dof 越界 → badArgs
    let e = m
        .add_envelope_recorder(RecorderSpec::Node {
            node: 2,
            dof: 5,
            response: NodeResponse::Disp,
        })
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    // 单元不存在 → notFound
    let e = m
        .add_envelope_recorder(RecorderSpec::ElementAxial { element: 77 })
        .unwrap_err();
    assert_eq!(e.code(), "notFound");
    // 单元轴力包络：静力 3 步（Linear 序列 F=t → 轴力 0.5 / 1.0 / 1.5）
    let mut m2 = Session::new(2, 2).unwrap();
    m2.add_node(1, &[0.0, 0.0]).unwrap();
    m2.add_node(2, &[1.0, 0.0]).unwrap();
    m2.fix_node(1, &[0, 1]).unwrap();
    m2.fix_node(2, &[1]).unwrap();
    m2.set_node_mass(2, &[1.0, 0.0]).unwrap();
    m2.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m2.plain_pattern_with(Box::new(Linear::new(1.0)));
    m2.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    let ea = m2
        .add_envelope_recorder(RecorderSpec::ElementAxial { element: 1 })
        .unwrap();
    m2.run_static(SolverKind::BandGeneral, 3, 0.5).unwrap();
    let env = &m2.envelopes[ea];
    assert_eq!(env.count, 3);
    assert_eq!(env.min, 0.5);
    assert_eq!(env.max, 1.5);
    assert_eq!(env.max_time, 1.5);
}

#[test]
fn system_matrix_binary_matches_coo_and_layout() {
    let mut m = build_sdof();
    let (n, trip) = m.system_matrix().unwrap();
    assert!(!trip.is_empty());
    let bytes = m.system_matrix_binary().unwrap();
    check_coo_bytes(&bytes, n, &trip);
    // 直接调用 coo_to_bytes 与 Session 方法一致
    assert_eq!(coo_to_bytes(n, &trip).unwrap(), bytes);
    // 偏移对齐：values 起始于 8（8 字节对齐），rows/cols 4 字节对齐
    assert_eq!(8 % 8, 0);
    assert_eq!((8 + 8 * trip.len()) % 4, 0);
    assert_eq!((8 + 12 * trip.len()) % 4, 0);
}

#[test]
fn mass_matrix_binary_matches_coo_and_overflow_guard() {
    let mut m = build_sdof();
    let (n, trip) = m.mass_matrix().unwrap();
    assert!(!trip.is_empty());
    let bytes = m.mass_matrix_binary().unwrap();
    check_coo_bytes(&bytes, n, &trip);

    // 非有限（溢出）沿用 massMatrix 校验 → nonFinite：用超大 rho 触发 rho*A*L 溢出（Truss 单元质量）
    let mut m3 = Session::new(2, 2).unwrap();
    m3.add_node(1, &[0.0, 0.0]).unwrap();
    m3.add_node(2, &[1.0, 0.0]).unwrap();
    m3.fix_node(1, &[0, 1]).unwrap();
    let big = Elastic::new(100.0).unwrap();
    let truss = feajs_elements::Truss::new(1, 1, 2, 1e308, 2, 2, Box::new(big))
        .unwrap()
        .with_mass(1e308, false)
        .unwrap();
    m3.domain.add_element(Box::new(truss)).unwrap();
    let e = m3.mass_matrix_binary().unwrap_err();
    assert_eq!(e.code(), "nonFinite");

    // 超出 u32 的 n → badArgs
    let e = coo_to_bytes(u32::MAX as usize + 1, &[]).unwrap_err();
    assert_eq!(e.code(), "badArgs");
}
