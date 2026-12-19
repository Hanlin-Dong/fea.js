// SPDX-License-Identifier: MIT OR Apache-2.0
//! L2 · 失败步回滚语义（独立审查 Major 发现的回归测试）。
//!
//! 契约：`run_*` 失败（不收敛 / 求解奇异 / 状态确定错误）后，
//! 节点位移、材料/截面状态以及**单元查询 API**
//! （`basicForce` / `basicDeformation` / `force` / `sectionForce` / `sectionDeformation` / `axialForce`）
//! 都必须等于最近一次收敛步——既不归零、也不保留失败 trial 的值；
//! 之后继续正常步进不受影响。
//! 覆盖：`DispBeamColumn2D`、`ForceBeamColumn2D`、`ElasticBeamColumn2D`、`ElasticBeamColumn3D`、
//! `ZeroLengthSection`、`Truss`。

use feajs_api::{Algorithm, Constant, IntegrationRule, Integrator, Session};
use feajs_core::FeaError;
use feajs_materials::{rect_patch_fibers, Concrete01, FiberSection2D, Steel01};
use feajs_numerics::SolverKind;

fn newton() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 30,
    }
}

fn one_iter() -> Algorithm {
    Algorithm::NewtonRaphson {
        tol: 1e-9,
        max_iter: 1,
    }
}

/// 一个单元全部查询结果的快照（逐位比较）。
#[derive(Clone, Debug, PartialEq)]
struct Query {
    axial: Option<f64>,
    bf: Vec<f64>,
    bd: Vec<f64>,
    force: Vec<f64>,
    sf: Option<Vec<f64>>,
    sd: Option<Vec<f64>>,
}

fn query(m: &mut Session, tag: i32) -> Query {
    Query {
        axial: m.axial_force(tag).ok(),
        bf: m.basic_force(tag).unwrap(),
        bd: m.basic_deformation(tag).unwrap(),
        force: m.element_force(tag).unwrap(),
        sf: m.section_force(tag).ok(),
        sd: m.section_deformation(tag).ok(),
    }
}

/// 混凝土（RectPatch 10×1）+ 上下各 3 根 Steel01 的纤维截面（配 pushover 柱）。
fn composite_section() -> FiberSection2D {
    let conc = Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap();
    let mut fibers = rect_patch_fibers(-10.0, -10.0, 10.0, 10.0, 10, 1, Box::new(conc)).unwrap();
    for y in [8.0, -8.0] {
        for z in [-8.0, 0.0, 8.0] {
            fibers.push((
                y,
                z,
                0.8,
                Box::new(Steel01::new(60.0, 29000.0, 0.01).unwrap()),
            ));
        }
    }
    FiberSection2D::new(fibers).unwrap()
}

#[test]
fn disp_beam_failed_step_keeps_committed_queries() {
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 100.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    let tag = m
        .add_disp_beam2d(
            1,
            2,
            Box::new(composite_section()),
            IntegrationRule::Lobatto { points: 5 },
        )
        .unwrap();
    // 轴压 −80（Constant）
    let pa = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(pa, 2, vec![0.0, -80.0, 0.0]).unwrap();
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
    // 侧向参考 Fx=1 + 位移控制 0.05，第 1 步收敛
    let pl = m.plain_pattern();
    m.nodal_load(pl, 2, vec![1.0, 0.0, 0.0]).unwrap();
    let dc = Integrator::DisplacementControl {
        node: 2,
        dof: 0,
        step: 0.05,
    };
    m.run_with(SolverKind::BandGeneral, 1, dc, newton())
        .unwrap();
    let disp0 = m.node_disp(2).unwrap();
    let q0 = query(&mut m, tag);
    assert!(
        q0.bf[1].abs() > 1.0,
        "precondition: committed moment non-trivial, got {:?}",
        q0.bf
    );
    assert!(q0.sf.as_ref().unwrap().iter().any(|v| v.abs() > 1.0));
    assert!(q0.force.iter().any(|v| v.abs() > 1.0));

    // 第 2 步：Newton 只给 1 次迭代 → 不收敛
    let r = m.run_with(SolverKind::BandGeneral, 1, dc, one_iter());
    assert!(
        matches!(r, Err(FeaError::Convergence { .. })),
        "expected Convergence, got {r:?}"
    );
    // 节点位移 + 全部 ElementRef 查询都 == 上一收敛步（不是 0，也不是失败 trial 值）
    assert_eq!(m.node_disp(2).unwrap(), disp0);
    assert_eq!(query(&mut m, tag), q0);

    // 失败后仍可继续：正常一步推进到 ux = 0.10
    let r = m
        .run_with(SolverKind::BandGeneral, 1, dc, newton())
        .unwrap();
    assert_eq!(r.steps, 1);
    assert!((m.node_disp(2).unwrap()[0] - 0.10).abs() < 1e-9);
    assert_ne!(query(&mut m, tag).bf, q0.bf);
}

#[test]
fn force_beam_failed_step_keeps_committed_queries() {
    let steel = Steel01::new(60.0, 29000.0, 0.01).unwrap();
    let sec = FiberSection2D::new(
        rect_patch_fibers(-10.0, -10.0, 10.0, 10.0, 10, 1, Box::new(steel)).unwrap(),
    )
    .unwrap();
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 100.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    let tag = m
        .add_force_beam2d(
            1,
            2,
            Box::new(sec),
            IntegrationRule::Lobatto { points: 5 },
            false,
        )
        .unwrap();
    let pa = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(pa, 2, vec![0.0, -80.0, 0.0]).unwrap();
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
    let pl = m.plain_pattern();
    m.nodal_load(pl, 2, vec![1.0, 0.0, 0.0]).unwrap();
    let dc = Integrator::DisplacementControl {
        node: 2,
        dof: 0,
        step: 0.05,
    };
    m.run_with(SolverKind::BandGeneral, 1, dc, newton())
        .unwrap();
    let disp0 = m.node_disp(2).unwrap();
    let q0 = query(&mut m, tag);
    assert!(
        q0.bf[1].abs() > 1.0,
        "precondition: committed moment non-trivial, got {:?}",
        q0.bf
    );
    assert!(q0.sf.as_ref().unwrap().iter().any(|v| v.abs() > 1.0));

    // 力法单元在 DC 下 1 次迭代即精确收敛 → 用 LoadControl + max_iter=1 强制失败
    let r = m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        one_iter(),
    );
    assert!(
        matches!(r, Err(FeaError::Convergence { .. })),
        "expected Convergence, got {r:?}"
    );
    assert_eq!(m.node_disp(2).unwrap(), disp0);
    assert_eq!(query(&mut m, tag), q0);

    let r = m
        .run_with(SolverKind::BandGeneral, 1, dc, newton())
        .unwrap();
    assert_eq!(r.steps, 1);
    assert!((m.node_disp(2).unwrap()[0] - 0.10).abs() < 1e-9);
    assert_ne!(query(&mut m, tag).bf, q0.bf);
}

#[test]
fn elastic_beams_failed_step_keeps_committed_queries_2d_and_3d() {
    // ---- 2D 悬臂（节点 2 只留 rz 自由），Mz=1，Linear 序列（P = t）
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[2.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.fix_node(2, &[0, 1]).unwrap();
    let tag = m.add_beam2d(1, 2, 1.0, 100.0, 1.0).unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.0, 0.0, 1.0]).unwrap();
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        Algorithm::Linear,
    )
    .unwrap();
    let disp0 = m.node_disp(2).unwrap();
    let q0 = query(&mut m, tag);
    assert!(q0.bf[2].abs() > 1e-6, "precondition: Mj = {}", q0.bf[2]);
    let r = m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        one_iter(),
    );
    assert!(
        matches!(r, Err(FeaError::Convergence { .. })),
        "expected Convergence, got {r:?}"
    );
    assert_eq!(m.node_disp(2).unwrap(), disp0);
    assert_eq!(query(&mut m, tag), q0);
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
    assert!((m.node_disp(2).unwrap()[2] - 2.0 * disp0[2]).abs() < 1e-9);

    // ---- 3D 悬臂（节点 2 只留 ry, rz 自由），My=1、Mz=1
    let mut m = Session::new(3, 6).unwrap();
    m.add_node(1, &[0.0, 0.0, 0.0]).unwrap();
    m.add_node(2, &[2.0, 0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2, 3, 4, 5]).unwrap();
    m.fix_node(2, &[0, 1, 2, 3]).unwrap();
    let tag = m
        .add_beam3d(1, 2, 1.0, 100.0, 50.0, 1.0, 1.0, 1.0, [0.0, 0.0, 1.0])
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0])
        .unwrap();
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        Algorithm::Linear,
    )
    .unwrap();
    let disp0 = m.node_disp(2).unwrap();
    let q0 = query(&mut m, tag);
    assert!(
        q0.bf.iter().any(|v| v.abs() > 1e-6),
        "precondition: 3D basicForce {:?}",
        q0.bf
    );
    let r = m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        one_iter(),
    );
    assert!(
        matches!(r, Err(FeaError::Convergence { .. })),
        "expected Convergence, got {r:?}"
    );
    assert_eq!(m.node_disp(2).unwrap(), disp0);
    assert_eq!(query(&mut m, tag), q0);
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
    assert!((m.node_disp(2).unwrap()[4] - 2.0 * disp0[4]).abs() < 1e-9);
}

#[test]
fn zero_length_section_failed_step_keeps_committed_queries() {
    // Moment–curvature 式：轴压 −100（Constant）+ 参考 Mz=1 + DC rz 步长 2e-5
    let mut m = Session::new(2, 3).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[0.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1, 2]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    let tag = m
        .add_zero_length_section(1, 2, Box::new(composite_section()))
        .unwrap();
    let pa = m.plain_pattern_with(Box::new(Constant::new(1.0)));
    m.nodal_load(pa, 2, vec![-100.0, 0.0, 0.0]).unwrap();
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
    let pl = m.plain_pattern();
    m.nodal_load(pl, 2, vec![0.0, 0.0, 1.0]).unwrap();
    let dc = Integrator::DisplacementControl {
        node: 2,
        dof: 2,
        step: 2e-5,
    };
    m.run_with(SolverKind::BandGeneral, 1, dc, newton())
        .unwrap();
    let disp0 = m.node_disp(2).unwrap();
    let q0 = query(&mut m, tag);
    assert!(
        q0.bf[1].abs() > 100.0,
        "precondition: committed M non-trivial, got {}",
        q0.bf[1]
    );

    // 第 2 步失败
    let r = m.run_with(SolverKind::BandGeneral, 1, dc, one_iter());
    assert!(
        matches!(r, Err(FeaError::Convergence { .. })),
        "expected Convergence, got {r:?}"
    );
    // 关键：查询不能是失败 trial 的值（如 bf=[−32.7, 2540.9]、bd=[0.00356, 0.0004]），也不能清零
    assert_eq!(m.node_disp(2).unwrap(), disp0);
    assert_eq!(query(&mut m, tag), q0);
    assert!(q0.bf[1].abs() > 100.0);
    // 继续一步：rz = 4e-5
    m.run_with(SolverKind::BandGeneral, 1, dc, newton())
        .unwrap();
    assert!((m.node_disp(2).unwrap()[2] - 4e-5).abs() < 1e-15);
    assert!(query(&mut m, tag).bf[1] > q0.bf[1]);
}

#[test]
fn truss_failed_step_keeps_committed_queries() {
    // 2D 单杆：n1 固支，n2 只留 ux；Steel01 非线性材料；Force 5 → LoadControl 步长 1
    let mut m = Session::new(2, 2).unwrap();
    m.add_node(1, &[0.0, 0.0]).unwrap();
    m.add_node(2, &[1.0, 0.0]).unwrap();
    m.fix_node(1, &[0, 1]).unwrap();
    m.fix_node(2, &[1]).unwrap();
    let tag = m
        .add_truss(
            1,
            2,
            1.0,
            Box::new(Steel01::new(10.0, 1000.0, 0.05).unwrap()),
        )
        .unwrap();
    let p = m.plain_pattern();
    m.nodal_load(p, 2, vec![5.0, 0.0]).unwrap();
    m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        newton(),
    )
    .unwrap();
    let disp0 = m.node_disp(2).unwrap();
    let ax0 = m.axial_force(tag).unwrap();
    let f0 = m.element_force(tag).unwrap();
    assert!((ax0 - 5.0).abs() < 1e-9, "precondition: N = {ax0}");

    let r = m.run_with(
        SolverKind::BandGeneral,
        1,
        Integrator::LoadControl { step: 1.0 },
        one_iter(),
    );
    assert!(
        matches!(r, Err(FeaError::Convergence { .. })),
        "expected Convergence, got {r:?}"
    );
    assert_eq!(m.node_disp(2).unwrap(), disp0);
    assert_eq!(m.axial_force(tag).unwrap(), ax0);
    assert_eq!(m.element_force(tag).unwrap(), f0);
}
