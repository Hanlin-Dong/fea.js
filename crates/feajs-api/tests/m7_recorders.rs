// SPDX-License-Identifier: MIT OR Apache-2.0
//! M7-07 · recorder 更多单元字段 + 快照保留 recorder / envelope 历史。
//!
//! 覆盖：
//! - `ElementField::{AxialForce, BasicForce, BasicDeformation, SectionForce, SectionDeformation, Stress, Strain}`
//!   与 `component`（0-based）：与 `Session::element_*` / `basic_*` / `axial_force` 查询逐位一致；
//! - 不支持字段 / 分量越界 / 缺失元素 → `badArgs` / `notFound`（创建期即失败，不静默降级）；
//! - Envelope 同步支持新字段（极值/首次时刻与 recorder 历史一致、NaN 计入 count 不参与极值）；
//! - `toJSON/fromJSON` 与 `saveBinary/loadBinary` 保留并恢复 recorder/envelope（规格规范化、
//!   times/values 等长、NaN/±Infinity 字符串标签编码、往返逐字节一致）；
//! - 中断续跑：快照恢复后续步与连续运行 `toJSON()` 逐字节一致；
//! - 旧快照缺 `recorders`/`envelopes` 按空列表兼容；畸形 recorder/envelope 字段 → `badArgs`；
//! - `uniformExcitation` / 自定义对象仍 `unimplemented`（既有 M6.5 测试覆盖）。

use feajs_api::{
    Algorithm, ElasticMembranePlateSection, ElementField, Envelope, IntegrationRule, NodeResponse,
    RecorderSpec, Session, StateValue, StressForm,
};
use feajs_core::{ElemCtx, Element, FeaError, Matrix, Vector};
use feajs_materials::{Elastic, ElasticIsotropic, FiberSection2D};
use feajs_numerics::SolverKind;
use serde_json::{json, Value};

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 30,
    }
}

fn run_linear(m: &mut Session, steps: usize) {
    m.run_static_with(SolverKind::BandGeneral, steps, 1.0, Algorithm::Linear)
        .unwrap();
}

fn run_newton(m: &mut Session, steps: usize) {
    m.run_with(
        SolverKind::BandGeneral,
        steps,
        feajs_api::Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
}

// ---------------------------------------------------------------------------
// 模型
// ---------------------------------------------------------------------------

/// 2D 弹性梁柱（单单元）：支持 axialForce / basicForce(3) / basicDeformation(3)。
fn build_elastic_beam2d() -> Session {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 3.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_beam2d(1, 2, 1.0, 1000.0, 0.01).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.2, -0.1, 0.05]).unwrap();
    m
}

/// 2D 纤维梁（位移法，Legendre 3 点）：支持 axialForce / basic* / section*(6)。
fn build_disp_beam2d() -> Session {
    let sec = FiberSection2D::new(vec![
        (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
        (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
    ])
    .unwrap();
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 3.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_disp_beam2d(1, 2, Box::new(sec), IntegrationRule::Legendre { points: 3 })
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.2, -0.1, 0.05]).unwrap();
    m
}

/// 2D 力法纤维梁（Legendre 3 点）：支持 axialForce / basic* / section*(6)。
fn build_force_beam2d() -> Session {
    let sec = FiberSection2D::new(vec![
        (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
        (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
    ])
    .unwrap();
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 3.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.add_force_beam2d(
        1,
        2,
        Box::new(sec),
        IntegrationRule::Legendre { points: 3 },
        false,
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.2, -0.1, 0.05]).unwrap();
    m
}

/// 2D 零长度截面单元：只实现 basicForce/basicDeformation（无 axialForce）。
fn build_zero_length_section() -> Session {
    let sec = FiberSection2D::new(vec![
        (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
        (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
    ])
    .unwrap();
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_zero_length_section(1, 2, Box::new(sec)).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0, 0.0]).unwrap();
    m
}

/// 2D 四节点平面单元（PlaneStress，2×2 Gauss → stress/strain 长 12）。
fn build_quad() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    for (i, c) in [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
        .into_iter()
        .enumerate()
    {
        m.add_node((i + 1) as i32, &c).unwrap();
    }
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.fix_node(4, &[0]).unwrap();
    m.add_four_node_quad(
        [1, 2, 3, 4],
        1.0,
        StressForm::PlaneStress,
        Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 3, vec![1.0, 0.5]).unwrap();
    m
}

/// 2D 三节点常应变三角形（1 积分点 → stress/strain 长 3）。
fn build_tri31() -> Session {
    let mut m = Session::new(2, 2).unwrap();
    for (i, c) in [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]].into_iter().enumerate() {
        m.add_node((i + 1) as i32, &c).unwrap();
    }
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.fix_node(3, &[0]).unwrap();
    m.add_tri31(
        [1, 2, 3],
        1.0,
        StressForm::PlaneStrain,
        Box::new(ElasticIsotropic::new(1000.0, 0.25).unwrap()),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.0, 1.0]).unwrap();
    m.nodal_load(p, 3, vec![1.0, 0.0]).unwrap();
    m
}

/// 3D 壳（ShellMITC4，4 GP × 6 → stress/strain 长 24）。
fn build_shell() -> Session {
    let mut m = Session::new(3, 6).unwrap();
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
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.fix_node(4, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.add_shell_mitc4(
        [1, 2, 3, 4],
        ElasticMembranePlateSection::new(1000.0, 0.3, 0.2).unwrap(),
    )
    .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.1, 0.0, 0.2, 0.0, 0.0, 0.05])
        .unwrap();
    m
}

fn elem(field: ElementField, component: usize) -> RecorderSpec {
    RecorderSpec::Element {
        element: 1,
        field,
        component,
    }
}

// ---------------------------------------------------------------------------
// 1. 新字段与查询一致
// ---------------------------------------------------------------------------

#[test]
fn beam_fields_match_element_queries() {
    // 弹性梁：axialForce / basicForce[0..3] / basicDeformation[0..3]
    let mut m = build_elastic_beam2d();
    let mut recs = Vec::new();
    recs.push(
        m.add_recorder(RecorderSpec::ElementAxial { element: 1 })
            .unwrap(),
    );
    for c in 0..3 {
        recs.push(m.add_recorder(elem(ElementField::BasicForce, c)).unwrap());
        recs.push(
            m.add_recorder(elem(ElementField::BasicDeformation, c))
                .unwrap(),
        );
    }
    run_linear(&mut m, 2);

    assert_eq!(
        m.recorders[recs[0]].spec,
        RecorderSpec::ElementAxial { element: 1 }
    );
    let last = |idx: usize| *m.recorders[idx].values.last().unwrap();
    assert_eq!(last(recs[0]), m.axial_force(1).unwrap());
    let bf = m.basic_force(1).unwrap();
    let bd = m.basic_deformation(1).unwrap();
    assert_eq!(bf.len(), 3);
    assert_eq!(bd.len(), 3);
    for c in 0..3 {
        assert_eq!(last(recs[1 + 2 * c]), bf[c], "basicForce[{c}]");
        assert_eq!(last(recs[2 + 2 * c]), bd[c], "basicDeformation[{c}]");
    }
    // 轴力 = basicForce[0]（Truss/2D 弹性梁约定）
    assert_eq!(last(recs[0]), bf[0]);
    // 时刻严格按成功步：t = 1, 2
    assert_eq!(m.recorders[recs[0]].times, vec![1.0, 2.0]);

    // 纤维梁：sectionForce / sectionDeformation（3 积分点 × 2 = 6 分量）
    let mut m = build_disp_beam2d();
    let r_ax = m
        .add_recorder(RecorderSpec::ElementAxial { element: 1 })
        .unwrap();
    let r_bf = m.add_recorder(elem(ElementField::BasicForce, 2)).unwrap();
    let r_sf0 = m.add_recorder(elem(ElementField::SectionForce, 0)).unwrap();
    let r_sf5 = m.add_recorder(elem(ElementField::SectionForce, 5)).unwrap();
    let r_sd1 = m
        .add_recorder(elem(ElementField::SectionDeformation, 1))
        .unwrap();
    run_newton(&mut m, 2);

    let last = |idx: usize| *m.recorders[idx].values.last().unwrap();
    assert_eq!(last(r_ax), m.axial_force(1).unwrap());
    assert_eq!(last(r_bf), m.basic_force(1).unwrap()[2]);
    let sf = m.section_force(1).unwrap();
    let sd = m.section_deformation(1).unwrap();
    assert_eq!(sf.len(), 6, "3 IPs × [N, M]");
    assert_eq!(sd.len(), 6, "3 IPs × [ε0, κ]");
    assert_eq!(last(r_sf0), sf[0]);
    assert_eq!(last(r_sf5), sf[5]);
    assert_eq!(last(r_sd1), sd[1]);
}

#[test]
fn stress_and_strain_fields_match_element_queries() {
    // FourNodeQuad：4 GP × 3 = 12
    let mut m = build_quad();
    let r_s0 = m.add_recorder(elem(ElementField::Stress, 0)).unwrap();
    let r_s11 = m.add_recorder(elem(ElementField::Stress, 11)).unwrap();
    let r_e2 = m.add_recorder(elem(ElementField::Strain, 2)).unwrap();
    let r_e11 = m.add_recorder(elem(ElementField::Strain, 11)).unwrap();
    run_linear(&mut m, 1);
    let stress = m.element_stress(1).unwrap();
    let strain = m.element_strain(1).unwrap();
    assert_eq!(stress.len(), 12);
    assert_eq!(strain.len(), 12);
    assert_eq!(m.recorders[r_s0].values[0], stress[0]);
    assert_eq!(m.recorders[r_s11].values[0], stress[11]);
    assert_eq!(m.recorders[r_e2].values[0], strain[2]);
    assert_eq!(m.recorders[r_e11].values[0], strain[11]);
    assert!(stress.iter().any(|v| *v != 0.0), "non-trivial stress");

    // Tri31：1 GP × 3 = 3
    let mut m = build_tri31();
    let r_s2 = m.add_recorder(elem(ElementField::Stress, 2)).unwrap();
    let r_e0 = m.add_recorder(elem(ElementField::Strain, 0)).unwrap();
    run_linear(&mut m, 1);
    assert_eq!(m.element_stress(1).unwrap().len(), 3);
    assert_eq!(m.element_strain(1).unwrap().len(), 3);
    assert_eq!(m.recorders[r_s2].values[0], m.element_stress(1).unwrap()[2]);
    assert_eq!(m.recorders[r_e0].values[0], m.element_strain(1).unwrap()[0]);

    // ShellMITC4：4 GP × 6 = 24
    let mut m = build_shell();
    let r_s23 = m.add_recorder(elem(ElementField::Stress, 23)).unwrap();
    let r_e7 = m.add_recorder(elem(ElementField::Strain, 7)).unwrap();
    run_linear(&mut m, 1);
    let stress = m.element_stress(1).unwrap();
    let strain = m.element_strain(1).unwrap();
    assert_eq!(stress.len(), 24);
    assert_eq!(strain.len(), 24);
    assert_eq!(m.recorders[r_s23].values[0], stress[23]);
    assert_eq!(m.recorders[r_e7].values[0], strain[7]);
}

#[test]
fn legacy_axial_spec_and_canonicalization() {
    // 旧 ElementAxial 行为保持（Truss）：轴力与 axial_force 一致
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![5.0, 0.0]).unwrap();
    let r = m
        .add_recorder(RecorderSpec::ElementAxial { element: 1 })
        .unwrap();
    run_linear(&mut m, 1);
    assert_eq!(m.recorders[r].values[0], m.axial_force(1).unwrap());
    assert_eq!(m.recorders[r].values[0], 5.0);

    // 新形态 axialForce 同值；快照中两者规范化为同一 `element/axialForce/component 0`
    let r2 = m
        .add_recorder(RecorderSpec::Element {
            element: 1,
            field: ElementField::AxialForce,
            component: 0,
        })
        .unwrap();
    run_linear(&mut m, 1);
    assert_eq!(m.recorders[r2].values[0], m.recorders[r].values[1]);
    let json = m.to_json_string().unwrap();
    assert!(json.contains("\"field\": \"axialForce\""), "{json}");
}

/// 2D 四节点平面单元不实现 `axial_force()`。
/// 旧 `RecorderSpec::ElementAxial` 路径必须保持基线错误码 `unimplemented` 与消息
/// （与 `el.axialForce()` / `Session::axial_force` 一致）；仅新显式 `Element` 字段走
/// 通用 `badArgs`。`ZeroLengthSection` 同样只实现 `basic_force`/`basic_deformation`。
#[test]
fn legacy_axial_unsupported_elements_keep_unimplemented() {
    // FourNodeQuad
    let mut m = build_quad();
    let msg = "unimplemented: element 1 (FourNodeQuad) has no axialForce";
    let e = m
        .add_recorder(RecorderSpec::ElementAxial { element: 1 })
        .unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert_eq!(e.to_string(), msg);
    let e = m
        .add_envelope_recorder(RecorderSpec::ElementAxial { element: 1 })
        .unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert_eq!(e.to_string(), msg);
    let e = m.axial_force(1).unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert_eq!(e.to_string(), msg);
    // 新显式字段路径（含 axialForce/component 0）仍是 badArgs
    let e = m
        .add_recorder(elem(ElementField::AxialForce, 0))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert!(e.to_string().contains("does not support field"), "{e}");
    let e = m
        .add_envelope_recorder(elem(ElementField::AxialForce, 0))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    assert_eq!(m.recorders.len(), 0, "failed add must not append");
    assert_eq!(m.envelopes.len(), 0);

    // ZeroLengthSection：只支持 basicForce/basicDeformation
    let mut m = build_zero_length_section();
    let msg = "unimplemented: element 1 (ZeroLengthSection) has no axialForce";
    let e = m
        .add_recorder(RecorderSpec::ElementAxial { element: 1 })
        .unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert_eq!(e.to_string(), msg);
    let e = m
        .add_envelope_recorder(RecorderSpec::ElementAxial { element: 1 })
        .unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
    assert_eq!(e.to_string(), msg);
    let e = m.axial_force(1).unwrap_err();
    assert_eq!(e.code(), "unimplemented");
    assert_eq!(e.to_string(), msg);
    let e = m
        .add_recorder(elem(ElementField::AxialForce, 0))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs", "{e}");
    // basicForce / basicDeformation 仍可用，长度为 2（[N, M] / [Δux, Δrz]）
    assert!(m.add_recorder(elem(ElementField::BasicForce, 1)).is_ok());
    assert!(m
        .add_recorder(elem(ElementField::BasicDeformation, 1))
        .is_ok());
    assert_eq!(m.basic_force(1).unwrap().len(), 2);
    assert_eq!(m.basic_deformation(1).unwrap().len(), 2);
    // 缺失元素仍 notFound（旧/新一致；非 unimplemented）
    let e = m
        .add_recorder(RecorderSpec::ElementAxial { element: 99 })
        .unwrap_err();
    assert_eq!(e.code(), "notFound", "{e}");
}

/// 力法纤维梁（ForceBeamColumn2D）：basic/basicDeformation/section/sectionDeformation
/// 长度与值均与 ElementRef 查询逐位一致（Legendre 3 → 3/3/6/6）。
#[test]
fn force_beam_fields_match_element_queries() {
    let mut m = build_force_beam2d();
    let r_ax = m
        .add_recorder(RecorderSpec::ElementAxial { element: 1 })
        .unwrap();
    let mut r_bf = Vec::new();
    let mut r_bd = Vec::new();
    for c in 0..3 {
        r_bf.push(m.add_recorder(elem(ElementField::BasicForce, c)).unwrap());
        r_bd.push(
            m.add_recorder(elem(ElementField::BasicDeformation, c))
                .unwrap(),
        );
    }
    let mut r_sf = Vec::new();
    let mut r_sd = Vec::new();
    for c in 0..6 {
        r_sf.push(m.add_recorder(elem(ElementField::SectionForce, c)).unwrap());
        r_sd.push(
            m.add_recorder(elem(ElementField::SectionDeformation, c))
                .unwrap(),
        );
    }
    let env = m
        .add_envelope_recorder(elem(ElementField::SectionForce, 5))
        .unwrap();
    run_newton(&mut m, 2);

    let bf = m.basic_force(1).unwrap();
    let bd = m.basic_deformation(1).unwrap();
    let sf = m.section_force(1).unwrap();
    let sd = m.section_deformation(1).unwrap();
    assert_eq!((bf.len(), bd.len(), sf.len(), sd.len()), (3, 3, 6, 6));
    let last = |idx: usize| *m.recorders[idx].values.last().unwrap();
    assert_eq!(last(r_ax), m.axial_force(1).unwrap());
    assert_eq!(last(r_ax), bf[0]);
    for c in 0..3 {
        assert_eq!(last(r_bf[c]), bf[c], "basicForce[{c}]");
        assert_eq!(last(r_bd[c]), bd[c], "basicDeformation[{c}]");
    }
    for c in 0..6 {
        assert_eq!(last(r_sf[c]), sf[c], "sectionForce[{c}]");
        assert_eq!(last(r_sd[c]), sd[c], "sectionDeformation[{c}]");
    }
    assert_eq!(m.recorders[r_ax].times, vec![1.0, 2.0]);
    assert_eq!(m.recorders[r_sf[5]].times, vec![1.0, 2.0]);
    // 包络与 sectionForce[5] 历史一致
    let e = &m.envelopes[env];
    assert_eq!(e.count, 2);
    let hist = &m.recorders[r_sf[5]].values;
    assert_eq!(e.max, hist[0].max(hist[1]));
    assert_eq!(e.min, hist[0].min(hist[1]));
    assert!(e.max.is_finite() && e.min.is_finite());
    let abs = if hist[0].abs() >= hist[1].abs() {
        (hist[0], 1.0)
    } else {
        (hist[1], 2.0)
    };
    assert_eq!((e.abs_max, e.abs_max_time), abs);
    // 快照往返保留新字段规格与历史
    let json = m.to_json_string().unwrap();
    let r = Session::from_json_str(&json).unwrap();
    assert_eq!(r.to_json_string().unwrap(), json);
    assert_eq!(r.recorders[1].spec, elem(ElementField::BasicForce, 0));
    assert_eq!(
        r.recorders[8].spec,
        elem(ElementField::SectionDeformation, 0)
    );
}

/// 记录期元素响应变短（mock Element：`basic_force` 由 3 维缩成 1 维）→ 越界分量写 `NaN`，
/// 包络计 `count` 不参与极值；不改变成功步语义。
#[derive(Clone)]
struct ShrinkingFieldElement {
    tag: i32,
    shrunk: bool,
}

impl Element for ShrinkingFieldElement {
    fn type_name(&self) -> &'static str {
        "ShrinkingField"
    }
    fn tag(&self) -> i32 {
        self.tag
    }
    fn node_tags(&self) -> Vec<i32> {
        vec![1, 2]
    }
    fn num_dof(&self) -> usize {
        4
    }
    fn update(&mut self, _ctx: &mut ElemCtx) -> Result<(), FeaError> {
        self.shrunk = true;
        Ok(())
    }
    fn tangent_stiff(&mut self, _ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        let n = out.rows().min(out.cols());
        for i in 0..n {
            out[i][i] = 1.0;
        }
        Ok(())
    }
    fn resisting_force(&mut self, _ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        out.zero();
        Ok(())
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
    fn basic_force(&self) -> Option<Vec<f64>> {
        if self.shrunk {
            Some(vec![4.0])
        } else {
            Some(vec![1.0, 2.0, 3.0])
        }
    }
    fn clone_box(&self) -> Box<dyn Element> {
        Box::new(self.clone())
    }
}

#[test]
fn shrinking_response_at_record_time_writes_nan() {
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    let tag = m.next_elem_tag();
    m.add_boxed_element(Box::new(ShrinkingFieldElement { tag, shrunk: false }))
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![1.0, 0.0]).unwrap();
    // 创建期：basic_force 长 3 → component 2 合法
    let r2 = m.add_recorder(elem(ElementField::BasicForce, 2)).unwrap();
    let r0 = m.add_recorder(elem(ElementField::BasicForce, 0)).unwrap();
    let env = m
        .add_envelope_recorder(elem(ElementField::BasicForce, 2))
        .unwrap();
    run_linear(&mut m, 1);
    // 记录期：update 后响应缩为 [4.0]，component 2 越界 → NaN
    assert_eq!(m.basic_force(1).unwrap(), vec![4.0]);
    assert_eq!(m.recorders[r2].times, vec![1.0]);
    assert!(m.recorders[r2].values[0].is_nan(), "shrunk component → NaN");
    assert_eq!(m.recorders[r0].values[0], 4.0);
    assert_eq!(m.envelopes[env].count, 1);
    assert!(m.envelopes[env].max.is_nan());
    assert!(m.envelopes[env].min.is_nan());
    assert!(m.envelopes[env].abs_max.is_nan());
    // 自定义 Element 无快照协议（M6.5 拒绝语义不变）：含此元素时 toJSON 仍 unimplemented
    let e = m.to_json_string().unwrap_err();
    assert_eq!(e.code(), "unimplemented", "{e}");
}

/// 恢复后新增 recorder/envelope：旧历史保留、新项追加在新索引，续跑正确累积。
#[test]
fn restore_then_add_recorder_and_envelope_appends() {
    let mut m = build_elastic_beam2d();
    let _old_rec = m
        .add_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap();
    let _old_env = m
        .add_envelope_recorder(elem(ElementField::AxialForce, 0))
        .unwrap();
    run_linear(&mut m, 2);
    let json = m.to_json_string().unwrap();
    let bin = m.to_binary().unwrap();
    let mut rj = Session::from_json_str(&json).unwrap();
    let mut rb = Session::from_binary(&bin).unwrap();
    assert_eq!((rj.recorders.len(), rj.envelopes.len()), (1, 1));
    assert_eq!((rb.recorders.len(), rb.envelopes.len()), (1, 1));

    let nrj = rj.add_recorder(elem(ElementField::BasicForce, 2)).unwrap();
    let nej = rj
        .add_envelope_recorder(elem(ElementField::BasicDeformation, 1))
        .unwrap();
    assert_eq!((nrj, nej), (1, 1), "new recorder/envelope append after old");
    assert_eq!(rj.recorders[0].times, vec![1.0, 2.0]);
    assert_eq!(rj.envelopes[0].count, 2);

    let nrb = rb.add_recorder(elem(ElementField::BasicForce, 2)).unwrap();
    let neb = rb
        .add_envelope_recorder(elem(ElementField::BasicDeformation, 1))
        .unwrap();
    assert_eq!((nrb, neb), (1, 1));

    run_linear(&mut rj, 1);
    run_linear(&mut rb, 1);
    for r in [&rj, &rb] {
        // 旧历史 [1,2] 追加新步 3；新 recorder 只记录恢复后的新步 [3]
        assert_eq!(r.recorders[0].times, vec![1.0, 2.0, 3.0]);
        assert_eq!(r.recorders[1].times, vec![3.0]);
        assert_eq!(r.recorders[1].values[0], r.basic_force(1).unwrap()[2]);
        assert_eq!(r.envelopes[0].count, 3);
        assert_eq!(r.envelopes[1].count, 1);
        assert_eq!(r.envelopes[1].max, r.basic_deformation(1).unwrap()[1]);
    }
    assert_eq!(rj.to_json_string().unwrap(), rb.to_json_string().unwrap());
    // 扩展后的快照再次往返稳定（含旧 + 新项）
    let json2 = rj.to_json_string().unwrap();
    let r2 = Session::from_json_str(&json2).unwrap();
    assert_eq!((r2.recorders.len(), r2.envelopes.len()), (2, 2));
    assert_eq!(r2.to_json_string().unwrap(), json2);
}

/// 非单调 `times`：接受、保持原顺序、往返稳定；后续步追加到末尾（不排序/不去重）。
#[test]
fn non_monotonic_times_roundtrip_stable() {
    let mut m = build_elastic_beam2d();
    let r = m.add_recorder(elem(ElementField::BasicForce, 0)).unwrap();
    m.recorders[r].times = vec![2.0, 1.0, 0.5, 3.0];
    m.recorders[r].values = vec![10.0, 20.0, 30.0, 40.0];
    let json = m.to_json_string().unwrap();
    let parsed: Value = serde_json::from_str(&json).unwrap();
    assert_eq!(parsed["recorders"][0]["times"], json!([2.0, 1.0, 0.5, 3.0]));
    let mut rj = Session::from_json_str(&json).unwrap();
    let rb = Session::from_binary(&m.to_binary().unwrap()).unwrap();
    assert_eq!(rj.recorders[0].times, vec![2.0, 1.0, 0.5, 3.0]);
    assert_eq!(rj.recorders[0].values, vec![10.0, 20.0, 30.0, 40.0]);
    assert_eq!(rj.to_json_string().unwrap(), json);
    assert_eq!(rb.to_json_string().unwrap(), json);
    run_linear(&mut rj, 1);
    assert_eq!(rj.recorders[0].times, vec![2.0, 1.0, 0.5, 3.0, 1.0]);
    let json2 = rj.to_json_string().unwrap();
    let r2 = Session::from_json_str(&json2).unwrap();
    assert_eq!(r2.to_json_string().unwrap(), json2);
}

// ---------------------------------------------------------------------------
// 2. 校验（不支持字段 / 分量越界 / 缺失引用）
// ---------------------------------------------------------------------------

#[test]
fn unsupported_fields_and_component_overflow_are_rejected_at_creation() {
    // Truss 仅支持 axialForce（标量：component 只能 0）
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    m.add_truss(1, 2, 1.0, Box::new(Elastic::new(100.0).unwrap()))
        .unwrap();
    for field in [
        ElementField::BasicForce,
        ElementField::BasicDeformation,
        ElementField::SectionForce,
        ElementField::SectionDeformation,
        ElementField::Stress,
        ElementField::Strain,
    ] {
        let e = m.add_recorder(elem(field, 0)).unwrap_err();
        assert_eq!(e.code(), "badArgs", "{field:?}: {e}");
        let msg = e.to_string();
        assert!(msg.contains("element 1"), "{field:?}: {msg}");
        assert!(msg.contains(field.as_str()), "{field:?}: {msg}");
        assert!(msg.contains("does not support field"), "{field:?}: {msg}");
        let e = m.add_envelope_recorder(elem(field, 0)).unwrap_err();
        assert_eq!(e.code(), "badArgs", "envelope {field:?}: {e}");
        assert!(e.to_string().contains(field.as_str()), "{e}");
    }
    let e = m
        .add_recorder(elem(ElementField::AxialForce, 1))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("axialForce"), "{e}");
    assert!(e.to_string().contains("out of range"), "{e}");
    assert_eq!(m.recorders.len(), 0, "failed add must not append");
    assert_eq!(m.envelopes.len(), 0);

    // 弹性梁：basicForce/basicDeformation 长 3；section*/stress/strain 不支持
    let mut m = build_elastic_beam2d();
    for field in [ElementField::BasicForce, ElementField::BasicDeformation] {
        for c in 0..3 {
            assert!(m.add_recorder(elem(field, c)).is_ok());
            assert!(m.add_envelope_recorder(elem(field, c)).is_ok());
        }
        let e = m.add_recorder(elem(field, 3)).unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains(field.as_str()), "{e}");
        assert!(e.to_string().contains("component 3"), "{e}");
        assert!(e.to_string().contains("length 3"), "{e}");
        let e = m.add_envelope_recorder(elem(field, 3)).unwrap_err();
        assert_eq!(e.code(), "badArgs");
    }
    for field in [
        ElementField::SectionForce,
        ElementField::SectionDeformation,
        ElementField::Stress,
        ElementField::Strain,
    ] {
        let e = m.add_recorder(elem(field, 0)).unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("does not support field"), "{e}");
    }

    // 纤维梁：sectionForce 长 6
    let mut m = build_disp_beam2d();
    assert!(m.add_recorder(elem(ElementField::SectionForce, 5)).is_ok());
    let e = m
        .add_recorder(elem(ElementField::SectionForce, 6))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("component 6"), "{e}");
    assert!(e.to_string().contains("length 6"), "{e}");
    assert!(m
        .add_recorder(elem(ElementField::SectionDeformation, 5))
        .is_ok());
    let e = m
        .add_recorder(elem(ElementField::SectionDeformation, 6))
        .unwrap_err();
    assert_eq!(e.code(), "badArgs");

    // 连续体：stress/strain 长 12；其余字段不支持
    let mut m = build_quad();
    assert!(m.add_recorder(elem(ElementField::Stress, 11)).is_ok());
    assert!(m.add_recorder(elem(ElementField::Strain, 11)).is_ok());
    let e = m.add_recorder(elem(ElementField::Stress, 12)).unwrap_err();
    assert_eq!(e.code(), "badArgs");
    assert!(e.to_string().contains("length 12"), "{e}");
    for field in [
        ElementField::AxialForce,
        ElementField::BasicForce,
        ElementField::BasicDeformation,
        ElementField::SectionForce,
        ElementField::SectionDeformation,
    ] {
        let e = m.add_recorder(elem(field, 0)).unwrap_err();
        assert_eq!(e.code(), "badArgs", "{field:?}: {e}");
        assert!(e.to_string().contains("does not support field"), "{e}");
    }

    // 缺失元素 → notFound（旧/新一致）
    let e = m
        .add_recorder(RecorderSpec::Element {
            element: 77,
            field: ElementField::Stress,
            component: 0,
        })
        .unwrap_err();
    assert_eq!(e.code(), "notFound");
    let e = m
        .add_envelope_recorder(RecorderSpec::ElementAxial { element: 77 })
        .unwrap_err();
    assert_eq!(e.code(), "notFound");
}

// ---------------------------------------------------------------------------
// 3. Envelope 新字段
// ---------------------------------------------------------------------------

#[test]
fn envelope_tracks_new_fields_and_nan_policy() {
    let mut m = build_disp_beam2d();
    let spec = elem(ElementField::SectionForce, 4);
    let r = m.add_recorder(spec.clone()).unwrap();
    let e = m.add_envelope_recorder(spec.clone()).unwrap();
    run_newton(&mut m, 4);

    let rec = &m.recorders[r];
    assert_eq!(rec.values.len(), 4);
    // 由 recorder 历史独立计算包络（并列保留首次；NaN 计 count 不参与极值）
    let (mut mx, mut mxt, mut mn, mut mnt, mut ax, mut axt) =
        (f64::NAN, f64::NAN, f64::NAN, f64::NAN, f64::NAN, f64::NAN);
    for (&t, &v) in rec.times.iter().zip(rec.values.iter()) {
        if v.is_nan() {
            continue;
        }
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
    assert_eq!(env.spec, spec);
    assert_eq!(env.count, 4);
    assert_eq!(env.max, mx);
    assert_eq!(env.max_time, mxt);
    assert_eq!(env.min, mn);
    assert_eq!(env.min_time, mnt);
    assert_eq!(env.abs_max, ax);
    assert_eq!(env.abs_max_time, axt);
    assert!(mx.is_finite() && mn.is_finite());

    // Envelope 直接 update：NaN 样本计入 count、不参与极值；并列保留首次
    let spec = elem(ElementField::Stress, 2);
    let mut env = Envelope::new(spec);
    assert_eq!(env.count, 0);
    assert!(env.max.is_nan() && env.min.is_nan() && env.abs_max.is_nan());
    env.update(0.5, f64::NAN);
    env.update(1.0, 2.0);
    env.update(1.5, f64::NAN);
    env.update(2.0, 2.0); // 并列 → 保留首次 1.0
    env.update(2.5, -3.0);
    env.update(3.0, 3.0); // |3| 与 |-3| 并列 → 保留首次 -3.0
    assert_eq!(env.count, 6);
    assert_eq!((env.max, env.max_time), (3.0, 3.0));
    assert_eq!((env.min, env.min_time), (-3.0, 2.5));
    assert_eq!((env.abs_max, env.abs_max_time), (-3.0, 2.5));
}

// ---------------------------------------------------------------------------
// 4. 快照：往返、续跑、旧快照兼容
// ---------------------------------------------------------------------------

/// 带 7 个 recorder + 2 个 envelope 的模型（节点 disp/vel/accel/reaction + 单元 legacy/新字段）。
fn build_snapshot_model() -> (Session, Vec<usize>, Vec<usize>) {
    let mut m = build_disp_beam2d();
    let recs = vec![
        m.add_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap(),
        m.add_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Vel,
        })
        .unwrap(),
        m.add_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Accel,
        })
        .unwrap(),
        m.add_recorder(RecorderSpec::Node {
            node: 1,
            dof: 1,
            response: NodeResponse::Reaction,
        })
        .unwrap(),
        m.add_recorder(RecorderSpec::ElementAxial { element: 1 })
            .unwrap(),
        m.add_recorder(elem(ElementField::BasicForce, 2)).unwrap(),
        m.add_recorder(elem(ElementField::SectionForce, 4)).unwrap(),
    ];
    let envs = vec![
        m.add_envelope_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap(),
        m.add_envelope_recorder(elem(ElementField::SectionForce, 1))
            .unwrap(),
    ];
    (m, recs, envs)
}

#[test]
fn snapshot_preserves_history_and_resume_matches_continuous() {
    // 连续 4 步基准
    let (mut cont, cr, ce) = build_snapshot_model();
    run_newton(&mut cont, 4);
    let cont_json = cont.to_json_string().unwrap();

    // 中断模型：2 步 → JSON / binary 快照 → 恢复 → 2 步
    let (mut mid, _, _) = build_snapshot_model();
    run_newton(&mut mid, 2);
    let json = mid.to_json_string().unwrap();
    let bin = mid.to_binary().unwrap();
    let parsed: Value = serde_json::from_str(&json).unwrap();
    assert_eq!(parsed["recorders"].as_array().unwrap().len(), 7);
    assert_eq!(parsed["envelopes"].as_array().unwrap().len(), 2);
    assert_eq!(parsed["recorders"][4]["spec"]["kind"], "element");
    assert_eq!(parsed["recorders"][4]["spec"]["field"], "axialForce");
    assert_eq!(parsed["recorders"][4]["spec"]["component"], 0);
    assert_eq!(parsed["recorders"][5]["spec"]["field"], "basicForce");
    assert_eq!(parsed["recorders"][5]["spec"]["component"], 2);
    assert_eq!(parsed["recorders"][6]["spec"]["field"], "sectionForce");
    assert_eq!(parsed["recorders"][0]["spec"]["kind"], "node");
    assert_eq!(parsed["recorders"][0]["spec"]["response"], "disp");
    assert_eq!(parsed["envelopes"][0]["count"], 2);
    assert_eq!(parsed["envelopes"][1]["count"], 2);

    let mut rj = Session::from_json_str(&json).unwrap();
    let mut rb = Session::from_binary(&bin).unwrap();
    assert_eq!(rj.to_json_string().unwrap(), json, "JSON roundtrip exact");
    assert_eq!(rb.to_binary().unwrap(), bin, "binary roundtrip exact");
    assert_eq!(rb.to_json_string().unwrap(), json, "binary/JSON agree");

    // 规格/历史恢复：7 recorder × 2 条；2 envelope count 2；legacy 规范化为 Element
    for (i, idx) in cr.iter().enumerate() {
        assert_eq!(
            rj.recorders[i].times, mid.recorders[*idx].times,
            "times[{i}]"
        );
        assert_eq!(
            rj.recorders[i].values, mid.recorders[*idx].values,
            "values[{i}]"
        );
        assert_eq!(rb.recorders[i].times, mid.recorders[*idx].times);
        assert_eq!(rb.recorders[i].values, mid.recorders[*idx].values);
    }
    assert_eq!(
        rj.recorders[4].spec,
        RecorderSpec::Element {
            element: 1,
            field: ElementField::AxialForce,
            component: 0,
        },
        "legacy ElementAxial canonicalized on restore"
    );
    for (i, idx) in ce.iter().enumerate() {
        let a = &mid.envelopes[*idx];
        let b = &rj.envelopes[i];
        assert_eq!(
            (&b.spec, b.count),
            (&a.spec, a.count),
            "env[{i}] spec/count"
        );
        assert_eq!(
            (
                b.max,
                b.max_time,
                b.min,
                b.min_time,
                b.abs_max,
                b.abs_max_time
            ),
            (
                a.max,
                a.max_time,
                a.min,
                a.min_time,
                a.abs_max,
                a.abs_max_time
            ),
            "env[{i}] extremes"
        );
    }

    // 续跑 2 步：与连续 4 步 `toJSON()` 逐字节一致（cont 已在步 4）
    run_newton(&mut rj, 2);
    run_newton(&mut rb, 2);
    assert_eq!(cont.to_json_string().unwrap(), cont_json);
    assert_eq!(
        rj.to_json_string().unwrap(),
        cont_json,
        "JSON resume == continuous"
    );
    assert_eq!(
        rb.to_json_string().unwrap(),
        cont_json,
        "binary resume == continuous"
    );
    assert_eq!(rj.to_binary().unwrap(), cont.to_binary().unwrap());
    assert_eq!(rb.to_binary().unwrap(), cont.to_binary().unwrap());
    // recorder 追加与连续一致（4 条；times [1,2,3,4]）
    for i in 0..7 {
        assert_eq!(rj.recorders[i].times, cont.recorders[i].times, "times {i}");
        assert_eq!(
            rj.recorders[i].values, cont.recorders[i].values,
            "values {i}"
        );
        assert_eq!(rj.recorders[i].times, vec![1.0, 2.0, 3.0, 4.0]);
    }
}

#[test]
fn snapshot_nan_infinity_values_and_envelopes_roundtrip() {
    // 手工注入 NaN / ±Infinity 样本（测试编码/恢复；模型本身有限）
    let mut m = build_elastic_beam2d();
    let r = m
        .add_recorder(RecorderSpec::Element {
            element: 1,
            field: ElementField::BasicForce,
            component: 0,
        })
        .unwrap();
    m.recorders[r].times = vec![0.5, 1.0, 1.5, 2.0, 2.5];
    m.recorders[r].values = vec![1.25, f64::NAN, -0.5, f64::INFINITY, f64::NEG_INFINITY];

    // 3 个 envelope：正常记录（有限极值）、全 NaN 样本（count>0）、空（count=0）
    let e_fin = m
        .add_envelope_recorder(RecorderSpec::Node {
            node: 2,
            dof: 0,
            response: NodeResponse::Disp,
        })
        .unwrap();
    m.envelopes[e_fin].update(1.0, -3.0);
    m.envelopes[e_fin].update(2.0, 3.0);
    m.envelopes[e_fin].update(2.5, f64::NAN);
    assert_eq!(m.envelopes[e_fin].count, 3);
    let e_nan = m
        .add_envelope_recorder(elem(ElementField::BasicForce, 1))
        .unwrap();
    m.envelopes[e_nan].update(1.0, f64::NAN);
    m.envelopes[e_nan].update(2.0, f64::NAN);
    assert_eq!(m.envelopes[e_nan].count, 2);
    let e_empty = m
        .add_envelope_recorder(elem(ElementField::BasicDeformation, 2))
        .unwrap();
    assert_eq!(m.envelopes[e_empty].count, 0);

    let json = m.to_json_string().unwrap();
    assert!(json.contains("\"NaN\""), "NaN tag present in JSON");
    assert!(
        json.contains("\"Infinity\""),
        "Infinity tag present in JSON"
    );
    assert!(json.contains("\"-Infinity\""), "-Infinity tag present");
    // 确认没有写出非法裸 NaN/Infinity 字面量（JSON 可被严格 serde_json 解析）
    let parsed: Value = serde_json::from_str(&json).expect("snapshot JSON must be valid JSON");
    assert_eq!(parsed["recorders"][0]["values"][1], "NaN");
    assert_eq!(parsed["recorders"][0]["values"][3], "Infinity");
    assert_eq!(parsed["recorders"][0]["values"][4], "-Infinity");
    assert_eq!(parsed["envelopes"][1]["max"], "NaN");
    assert_eq!(parsed["envelopes"][2]["count"], 0);

    let bin = m.to_binary().unwrap();
    let mut rj = Session::from_json_str(&json).unwrap();
    let rb = Session::from_binary(&bin).unwrap();
    assert_eq!(
        rj.to_json_string().unwrap(),
        json,
        "JSON NaN roundtrip exact"
    );
    assert_eq!(
        rb.to_json_string().unwrap(),
        json,
        "binary NaN roundtrip == JSON"
    );
    assert_eq!(
        rb.to_binary().unwrap(),
        bin,
        "binary NaN roundtrip bytes exact"
    );

    let vals = &rj.recorders[0].values;
    assert_eq!(vals.len(), 5);
    assert_eq!(vals[0], 1.25);
    assert!(vals[1].is_nan());
    assert_eq!(vals[2], -0.5);
    assert_eq!(vals[3], f64::INFINITY);
    assert_eq!(vals[4], f64::NEG_INFINITY);
    assert_eq!(rj.recorders[0].times, vec![0.5, 1.0, 1.5, 2.0, 2.5]);

    let ef = &rj.envelopes[e_fin];
    assert_eq!(ef.count, 3);
    assert_eq!((ef.max, ef.max_time), (3.0, 2.0));
    assert_eq!((ef.min, ef.min_time), (-3.0, 1.0));
    assert_eq!((ef.abs_max, ef.abs_max_time), (-3.0, 1.0));
    let en = &rb.envelopes[e_nan];
    assert_eq!(en.count, 2);
    assert!(en.max.is_nan() && en.max_time.is_nan() && en.min.is_nan());
    assert!(en.min_time.is_nan() && en.abs_max.is_nan() && en.abs_max_time.is_nan());
    let ee = &rb.envelopes[e_empty];
    assert_eq!(ee.count, 0);
    assert!(ee.max.is_nan() && ee.min.is_nan() && ee.abs_max.is_nan());

    // 恢复后可继续追加记录（NaN 保持不影响后续步）
    run_linear(&mut rj, 1);
    assert_eq!(rj.recorders[0].values.len(), 6);
    assert_eq!(rj.recorders[0].times[5], 1.0);
    assert!(rj.recorders[0].values[5].is_finite());
}

fn mutate_json(m: &Session, f: impl FnOnce(&mut Value)) -> Value {
    let mut v: Value = serde_json::from_str(&m.to_json_string().unwrap()).unwrap();
    f(&mut v);
    v
}

fn mutate_and_reject(
    m: &Session,
    needles: &[&str],
    f: impl FnOnce(&mut Value),
) -> feajs_core::FeaError {
    let v = mutate_json(m, f);
    let text = serde_json::to_string(&v).unwrap();
    let e = Session::from_json_str(&text).err().unwrap_or_else(|| {
        panic!("malformed snapshot unexpectedly accepted (needles {needles:?})")
    });
    assert_eq!(e.code(), "badArgs", "unexpected error: {e}");
    for n in needles {
        assert!(
            e.to_string().contains(n),
            "error {e:?} should contain {n:?} (needles {needles:?})"
        );
    }
    e
}

#[test]
fn envelope_time_consistency_and_infinity_are_rejected() {
    let mut m = build_elastic_beam2d();
    m.add_envelope_recorder(elem(ElementField::BasicForce, 0))
        .unwrap();
    run_linear(&mut m, 2);
    let base = m.to_json_string().unwrap();
    let keys = ["max", "maxTime", "min", "minTime", "absMax", "absMaxTime"];
    let reject = |set: &dyn Fn(&mut Value), needles: &[&str]| {
        let mut v: Value = serde_json::from_str(&base).unwrap();
        set(&mut v);
        let text = serde_json::to_string(&v).unwrap();
        let e = Session::from_json_str(&text)
            .err()
            .unwrap_or_else(|| panic!("malformed envelope times accepted ({needles:?})"));
        assert_eq!(e.code(), "badArgs", "unexpected error: {e}");
        for n in needles {
            assert!(
                e.to_string().contains(n),
                "error {e:?} should contain {n:?}"
            );
        }
    };
    let fill = |v: &mut Value, count: u64, vals: [Value; 6]| {
        v["envelopes"][0]["count"] = json!(count);
        for (k, val) in keys.iter().zip(vals) {
            v["envelopes"][0][*k] = val;
        }
    };

    // absMax == max → absMaxTime 必须等于 maxTime
    reject(
        &|v| {
            fill(
                v,
                3,
                [
                    json!(3.0),
                    json!(99.0),
                    json!(-1.0),
                    json!(1.0),
                    json!(3.0),
                    json!(2.0),
                ],
            );
        },
        &["envelopes[0]", "absMaxTime", "maxTime"],
    );
    reject(
        &|v| {
            fill(
                v,
                3,
                [
                    json!(3.0),
                    json!(2.0),
                    json!(-1.0),
                    json!(1.0),
                    json!(3.0),
                    json!(77.0),
                ],
            );
        },
        &["envelopes[0]", "absMaxTime", "maxTime"],
    );
    // absMax == min → absMaxTime 必须等于 minTime
    reject(
        &|v| {
            fill(
                v,
                3,
                [
                    json!(1.0),
                    json!(1.0),
                    json!(-3.0),
                    json!(2.0),
                    json!(-3.0),
                    json!(77.0),
                ],
            );
        },
        &["envelopes[0]", "absMaxTime", "minTime"],
    );
    reject(
        &|v| {
            fill(
                v,
                3,
                [
                    json!(1.0),
                    json!(1.0),
                    json!(-3.0),
                    json!(99.0),
                    json!(-3.0),
                    json!(2.0),
                ],
            );
        },
        &["envelopes[0]", "absMaxTime", "minTime"],
    );
    // max == min → maxTime 必须等于 minTime（并列保留首次）
    reject(
        &|v| {
            fill(
                v,
                2,
                [
                    json!(2.0),
                    json!(1.0),
                    json!(2.0),
                    json!(3.0),
                    json!(2.0),
                    json!(1.0),
                ],
            );
        },
        &["envelopes[0]", "maxTime", "minTime", "max equals min"],
    );
    // count > 0 的包络极值/时刻不接受 ±Infinity（只允许全 NaN 或全有限）
    reject(
        &|v| {
            fill(
                v,
                3,
                [
                    json!("Infinity"),
                    json!(2.0),
                    json!(-1.0),
                    json!(1.0),
                    json!("Infinity"),
                    json!(2.0),
                ],
            );
        },
        &["envelopes[0]", "all finite or all NaN"],
    );
    reject(
        &|v| {
            fill(
                v,
                3,
                [
                    json!(1.0),
                    json!(1.0),
                    json!("-Infinity"),
                    json!(2.0),
                    json!("-Infinity"),
                    json!(2.0),
                ],
            );
        },
        &["envelopes[0]", "all finite or all NaN"],
    );
    reject(
        &|v| {
            fill(
                v,
                3,
                [
                    json!(1.0),
                    json!("Infinity"),
                    json!(-1.0),
                    json!(1.0),
                    json!(1.0),
                    json!(2.0),
                ],
            );
        },
        &["envelopes[0]", "all finite or all NaN"],
    );

    // 合法自洽（含 max == min 并列首次）仍接受且往返稳定
    let mut ok: Value = serde_json::from_str(&base).unwrap();
    fill(
        &mut ok,
        2,
        [
            json!(2.0),
            json!(1.0),
            json!(2.0),
            json!(1.0),
            json!(2.0),
            json!(1.0),
        ],
    );
    let ok_text = serde_json::to_string(&ok).unwrap();
    let r = Session::from_json_str(&ok_text).unwrap();
    let out = r.to_json_string().unwrap();
    assert_eq!(
        Session::from_json_str(&out)
            .unwrap()
            .to_json_string()
            .unwrap(),
        out
    );
    let parsed: Value = serde_json::from_str(&out).unwrap();
    assert_eq!(parsed["envelopes"][0]["max"], json!(2.0));
    assert_eq!(parsed["envelopes"][0]["maxTime"], json!(1.0));
    assert_eq!(parsed["envelopes"][0]["minTime"], json!(1.0));
    assert_eq!(parsed["envelopes"][0]["absMaxTime"], json!(1.0));
}

#[test]
fn malformed_recorder_and_envelope_snapshots_are_rejected() {
    let (mut m, _, _) = build_snapshot_model();
    run_newton(&mut m, 2);
    // 现有字段结构：recorders[0] node disp（times 长 2）、recorders[5] Element basicForce comp 2、
    // envelopes[0] node disp（count 2）；reuse 既有字段位置。

    mutate_and_reject(&m, &["recorders"], |v| v["recorders"] = json!({}));
    mutate_and_reject(&m, &["envelopes"], |v| v["envelopes"] = json!(1));
    mutate_and_reject(&m, &["recorders[0]", "extraRec"], |v| {
        v["recorders"][0]["extraRec"] = json!(1)
    });
    mutate_and_reject(&m, &["recorders[0].spec", "extraSpec"], |v| {
        v["recorders"][0]["spec"]["extraSpec"] = json!(1)
    });
    mutate_and_reject(&m, &["recorders[5].spec", "extraSpec"], |v| {
        v["recorders"][5]["spec"]["extraSpec"] = json!(1)
    });
    mutate_and_reject(&m, &["envelopes[0]", "extraEnv"], |v| {
        v["envelopes"][0]["extraEnv"] = json!(1)
    });
    mutate_and_reject(&m, &["envelopes[0].spec", "extraSpec"], |v| {
        v["envelopes"][0]["spec"]["extraSpec"] = json!(1)
    });
    mutate_and_reject(&m, &["recorders[0].spec", "unknown spec kind"], |v| {
        v["recorders"][0]["spec"]["kind"] = json!("bogus")
    });
    mutate_and_reject(&m, &["recorders[0].spec", "unknown response"], |v| {
        v["recorders"][0]["spec"]["response"] = json!("bogus")
    });
    mutate_and_reject(&m, &["recorders[0].spec", "dof", "out of range"], |v| {
        v["recorders"][0]["spec"]["dof"] = json!(3)
    });
    mutate_and_reject(&m, &["recorders[0].spec", "node 99 not found"], |v| {
        v["recorders"][0]["spec"]["node"] = json!(99)
    });
    mutate_and_reject(&m, &["recorders[5].spec", "unknown field"], |v| {
        v["recorders"][5]["spec"]["field"] = json!("bogus")
    });
    mutate_and_reject(&m, &["recorders[5].spec", "does not support field"], |v| {
        v["recorders"][5]["spec"]["field"] = json!("stress")
    });
    mutate_and_reject(
        &m,
        &["recorders[5].spec", "component 3", "out of range"],
        |v| v["recorders"][5]["spec"]["component"] = json!(3),
    );
    mutate_and_reject(&m, &["recorders[5].spec", "element 99 not found"], |v| {
        v["recorders"][5]["spec"]["element"] = json!(99)
    });
    mutate_and_reject(
        &m,
        &["recorders[0]", "times", "values", "must be equal"],
        |v| {
            v["recorders"][0]["times"].as_array_mut().unwrap().pop();
        },
    );
    mutate_and_reject(&m, &["recorders[0].values[0]", "must be a number"], |v| {
        v["recorders"][0]["values"][0] = json!(true)
    });
    mutate_and_reject(&m, &["recorders[0]", "unknown non-finite tag"], |v| {
        v["recorders"][0]["values"][0] = json!("foo")
    });
    mutate_and_reject(&m, &["recorders[0]", "times"], |v| {
        v["recorders"][0]["times"][0] = json!("NaN")
    });
    mutate_and_reject(&m, &["envelopes[0]", "empty envelope", "count 0"], |v| {
        v["envelopes"][0]["count"] = json!(0)
    });
    mutate_and_reject(&m, &["envelopes[0]", "all finite or all NaN"], |v| {
        v["envelopes"][0]["max"] = json!("NaN")
    });
    mutate_and_reject(&m, &["envelopes[0]", "max"], |v| {
        v["envelopes"][0]["max"] = json!(-100.0)
    });
    mutate_and_reject(&m, &["envelopes[0]", "absMax", "must equal max"], |v| {
        v["envelopes"][0]["absMax"] = json!(999.0)
    });
    mutate_and_reject(&m, &["envelopes[0]", "|absMax|"], |v| {
        let min = v["envelopes"][0]["min"].clone();
        v["envelopes"][0]["max"] = json!(100.0);
        v["envelopes"][0]["absMax"] = min;
    });
    mutate_and_reject(&m, &["envelopes[0]", "count"], |v| {
        v["envelopes"][0]["count"] = json!(-1)
    });
    mutate_and_reject(&m, &["envelopes[0]", "unknown field"], |v| {
        v["envelopes"][0]["spec"]["field"] = json!("bogus")
    });
    mutate_and_reject(&m, &["envelopes[1].spec", "does not support field"], |v| {
        v["envelopes"][1]["spec"]["field"] = json!("stress")
    });
    mutate_and_reject(&m, &["envelopes[0]", "unknown non-finite tag"], |v| {
        v["envelopes"][0]["max"] = json!("Bogus")
    });
}

#[test]
fn binary_recorder_malformation_is_rejected() {
    let (mut m, _, _) = build_snapshot_model();
    run_newton(&mut m, 2);
    let bin = m.to_binary().unwrap();
    let (header, mut records) = feajs_io::decode_snapshot(&bin).unwrap();
    let mut mutated = false;
    for rec in records.iter_mut() {
        if rec.type_name == "Session" {
            if let StateValue::Obj(pairs) = &mut rec.state {
                if let Some((_, StateValue::Arr(recs))) =
                    pairs.iter_mut().find(|(k, _)| k == "recorders")
                {
                    if let Some(StateValue::Obj(rp)) = recs.get_mut(0) {
                        if let Some((_, StateValue::Arr(vals))) =
                            rp.iter_mut().find(|(k, _)| k == "values")
                        {
                            vals.pop();
                            mutated = true;
                        }
                    }
                }
            }
        }
    }
    assert!(mutated, "recorders values present in binary Session record");
    let bad = feajs_io::encode_snapshot(&header, &records).unwrap();
    let e = Session::from_binary(&bad).err().expect("must reject");
    assert_eq!(e.code(), "badArgs");
    let msg = e.to_string();
    assert!(msg.contains("recorders[0]"), "{msg}");
    assert!(msg.contains("times") && msg.contains("values"), "{msg}");
}

#[test]
fn old_snapshots_without_recorder_fields_are_compatible() {
    // JSON：删去 recorders/envelopes（旧快照）→ 按空列表兼容
    let mut m = build_elastic_beam2d();
    run_linear(&mut m, 1);
    let json = m.to_json_string().unwrap();
    // 用 StateValue 直接删除新字段（保留 feajs-io 最短往返数字格式，避免 serde_json 重排浮点文本）
    let mut value = m.to_json_value().unwrap();
    if let StateValue::Obj(pairs) = &mut value {
        pairs.retain(|(k, _)| k != "recorders" && k != "envelopes");
    }
    let old_json = feajs_io::to_json_pretty(&value).unwrap();
    let r = Session::from_json_str(&old_json).unwrap();
    assert!(r.recorders.is_empty());
    assert!(r.envelopes.is_empty());
    assert_eq!(r.to_json_string().unwrap(), json, "re-emits empty arrays");

    // 二进制：从 Session 记录移除 recorders/envelopes → 旧快照可加载
    let bin = m.to_binary().unwrap();
    let (header, mut records) = feajs_io::decode_snapshot(&bin).unwrap();
    let mut removed = 0;
    for rec in records.iter_mut() {
        if rec.type_name == "Session" {
            if let StateValue::Obj(pairs) = &mut rec.state {
                let before = pairs.len();
                pairs.retain(|(k, _)| k != "recorders" && k != "envelopes");
                removed = before - pairs.len();
            }
        }
    }
    assert_eq!(removed, 2, "both new fields stripped from Session record");
    let old_bin = feajs_io::encode_snapshot(&header, &records).unwrap();
    let rb = Session::from_binary(&old_bin).expect("old binary snapshot must load");
    assert!(rb.recorders.is_empty() && rb.envelopes.is_empty());
    assert_eq!(rb.to_json_string().unwrap(), json, "old binary == new JSON");
}
