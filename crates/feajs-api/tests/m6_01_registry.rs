// SPDX-License-Identifier: MIT OR Apache-2.0
//! M6-01 · `Session` 实例级 `Registry` 集成：内置材料经 registry 创建、自定义工厂注册、
//! `with_registry` / `registry_mut` / `make_uniaxial` / `make_nd`。

use std::sync::Arc;

use feajs_api::{Params, Registry, Session};
use feajs_core::{FeaError, UniaxialMaterial};
use feajs_numerics::SolverKind;

/// 测试用线性材料（半刚度 `E/2`），用于验证自定义工厂经 registry 进入 Session。
#[derive(Clone, Debug)]
struct HalfElastic {
    e: f64,
    strain: f64,
}

impl UniaxialMaterial for HalfElastic {
    fn type_name(&self) -> &'static str {
        "HalfElastic"
    }
    fn set_trial_strain(&mut self, strain: f64, _rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() {
            return Err(FeaError::NonFinite(format!("strain = {strain}")));
        }
        self.strain = strain;
        Ok(())
    }
    fn strain(&self) -> f64 {
        self.strain
    }
    fn stress(&self) -> f64 {
        self.e * self.strain
    }
    fn tangent(&self) -> f64 {
        self.e
    }
    fn initial_tangent(&self) -> f64 {
        self.e
    }
    fn commit_state(&mut self) -> Result<(), FeaError> {
        Ok(())
    }
    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        Ok(())
    }
    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.strain = 0.0;
        Ok(())
    }
    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        Box::new(self.clone())
    }
}

fn params(pairs: &[(&str, f64)]) -> Params {
    pairs.iter().map(|(k, v)| ((*k).to_string(), *v)).collect()
}

#[test]
fn session_new_exposes_builtin_registry_and_make_materials() {
    let mut s = Session::new(2, 2).unwrap();
    assert!(s.registry().contains_uniaxial("Elastic"));
    assert!(s.registry().contains_uniaxial("Concrete02"));
    assert!(s.registry().contains_nd("ElasticIsotropic"));

    let mat = s
        .make_uniaxial("Elastic", &params(&[("E", 100.0)]))
        .unwrap();
    assert_eq!(mat.type_name(), "Elastic");
    let nd = s
        .make_nd("ElasticIsotropic", &params(&[("E", 1000.0), ("nu", 0.25)]))
        .unwrap();
    assert_eq!(nd.type_name(), "ElasticIsotropic");

    // 错误语义：未知材料 badArgs；越界 badArgs；非有限 nonFinite
    assert_eq!(
        s.make_uniaxial("Nope", &Params::new())
            .err()
            .unwrap()
            .code(),
        "badArgs"
    );
    assert_eq!(
        s.make_uniaxial("Elastic", &params(&[("E", -1.0)]))
            .err()
            .unwrap()
            .code(),
        "badArgs"
    );
    assert_eq!(
        s.make_uniaxial("Elastic", &params(&[("E", f64::NAN)]))
            .err()
            .unwrap()
            .code(),
        "nonFinite"
    );
    assert_eq!(
        s.make_nd("Nope", &Params::new()).err().unwrap().code(),
        "badArgs"
    );

    // 用 registry 创建的材料直接进 Truss / add_truss（既有签名不变）
    s.add_node(1, &[0.0, 0.0]).unwrap();
    s.add_node(2, &[2.0, 0.0]).unwrap();
    s.fix_node(1, &[0, 1]).unwrap();
    s.fix_node(2, &[1]).unwrap();
    let mat = s
        .make_uniaxial("Elastic", &params(&[("E", 100.0)]))
        .unwrap();
    s.add_truss(1, 2, 1.0, mat).unwrap();
    let p = s.plain_pattern();
    s.nodal_load(p, 2, vec![50.0, 0.0]).unwrap();
    s.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let d = s.node_disp(2).unwrap();
    // EA/L = 50 → u = 1
    assert!((d[0] - 1.0).abs() < 1e-10, "ux = {}", d[0]);
}

#[test]
fn session_with_registry_uses_custom_factory() {
    let mut reg = Registry::new();
    reg.register_uniaxial(
        "HalfElastic",
        Arc::new(
            |p: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                let e = p
                    .get("E")
                    .copied()
                    .ok_or_else(|| FeaError::bad_args("HalfElastic: missing parameter \"E\""))?;
                if !e.is_finite() {
                    return Err(FeaError::NonFinite(format!("HalfElastic: E = {e}")));
                }
                if e <= 0.0 {
                    return Err(FeaError::bad_args(format!(
                        "HalfElastic: E must be > 0, got {e}"
                    )));
                }
                Ok(Box::new(HalfElastic {
                    e: e / 2.0,
                    strain: 0.0,
                }))
            },
        ),
    )
    .unwrap();
    assert!(!reg.contains_uniaxial("Elastic"));

    let mut s = Session::with_registry(2, 2, reg).unwrap();
    // 自定义注册表不含内置材料
    assert_eq!(
        s.make_uniaxial("Elastic", &params(&[("E", 100.0)]))
            .err()
            .unwrap()
            .code(),
        "badArgs"
    );

    s.add_node(1, &[0.0, 0.0]).unwrap();
    s.add_node(2, &[2.0, 0.0]).unwrap();
    s.fix_node(1, &[0, 1]).unwrap();
    s.fix_node(2, &[1]).unwrap();
    let mat = s
        .make_uniaxial("HalfElastic", &params(&[("E", 100.0)]))
        .unwrap();
    assert_eq!(mat.type_name(), "HalfElastic");
    s.add_truss(1, 2, 1.0, mat).unwrap();
    let p = s.plain_pattern();
    s.nodal_load(p, 2, vec![50.0, 0.0]).unwrap();
    s.run_static(SolverKind::BandGeneral, 1, 1.0).unwrap();
    let d = s.node_disp(2).unwrap();
    // 有效刚度 E/2 = 50 → EA/L = 25 → u = 2
    assert!((d[0] - 2.0).abs() < 1e-10, "ux = {}", d[0]);
}

#[test]
fn session_registry_mut_registers_runtime_material() {
    let mut s = Session::new(2, 2).unwrap();
    s.registry_mut()
        .register_uniaxial(
            "HalfElastic",
            Arc::new(
                |p: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                    let e = p.get("E").copied().ok_or_else(|| {
                        FeaError::bad_args("HalfElastic: missing parameter \"E\"")
                    })?;
                    Ok(Box::new(HalfElastic {
                        e: e / 2.0,
                        strain: 0.0,
                    }))
                },
            ),
        )
        .unwrap();
    // 重复注册 → badArgs
    assert_eq!(
        s.registry_mut()
            .register_uniaxial(
                "HalfElastic",
                Arc::new(|_p: &Params| Err(FeaError::bad_args("unused")))
            )
            .err()
            .unwrap()
            .code(),
        "badArgs"
    );
    let mat = s
        .make_uniaxial("HalfElastic", &params(&[("E", 10.0)]))
        .unwrap();
    assert_eq!(mat.type_name(), "HalfElastic");
    assert_eq!(mat.initial_tangent(), 5.0);
}
