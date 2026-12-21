// SPDX-License-Identifier: MIT OR Apache-2.0
//! 内置材料注册（M6-01）：`feajs_materials::builtin_registry() -> Registry`。
//!
//! 为什么放在 `feajs-materials` 而不是 `feajs-core`：材料实现依赖 core 的 trait/错误类型
//! （`feajs-materials → feajs-core`），若 `Registry::builtin()` 写在 core 内会形成依赖环。
//! 因此 core 只提供实例级 [`Registry`]（空表 + 注册/创建 API），本 crate 负责把全部内置材料
//! 按统一参数键（= JS 选项名）登记进去；`feajs-api` / `feajs-wasm` 通过
//! [`builtin_registry`] 使用。
//!
//! 内置集合（本切片）：单轴 `Elastic` · `ElasticPP` · `Steel01` · `Steel02` · `Concrete01` ·
//! `Concrete02` · `Concrete04` · `BoucWen`；连续体 `ElasticIsotropic`。参数校验/错误码完全沿用各材料构造函数
//! （缺参数 → `badArgs`；NaN/Inf → `nonFinite`；越界 → `badArgs`）。

use std::sync::Arc;

use feajs_core::{FeaError, NDMaterial, Params, Registry, UniaxialMaterial};

use crate::{
    BoucWen, Concrete01, Concrete02, Concrete04, Elastic, ElasticIsotropic, ElasticPP, Steel01,
    Steel02,
};

/// 读必需参数（缺失 → `badArgs`）。
fn need(params: &Params, kind: &str, key: &str) -> Result<f64, FeaError> {
    params
        .get(key)
        .copied()
        .ok_or_else(|| FeaError::bad_args(format!("{kind}: missing parameter {key:?}")))
}

/// 读可选参数（缺失 → 默认值；存在则原样交给构造函数校验有限性/范围）。
fn opt(params: &Params, key: &str, default: f64) -> f64 {
    params.get(key).copied().unwrap_or(default)
}

/// 构造包含全部内置材料工厂的注册表。
///
/// 单轴材料：`Elastic`（`E`）、`ElasticPP`（`E`, `epsyP`, `epsyN`, 可选 `eps0`）、
/// `Steel01`（`Fy`, `E`, `b`）、`Steel02`（`Fy`, `E`, `b`, 可选 `R0`, `cR1`, `cR2`）、
/// `Concrete01`（`fpc`, `epsc0`, `fpcu`, `epsU`）、`Concrete02`（`fpc`, `epsc0`, `fpcu`, `epsU`,
/// 可选 `lambda`, `ft`, `Ets`）、`Concrete04`（`fpc`, `epsc0`, `epscu`, `Ec0`, 可选 `ft`, `etu`,
/// `beta`；仅 `ft` 缺少 `etu` 时受拉关闭）、`BoucWen`（`alpha`, `ko`, `n`, `gamma`, `beta`, `Ao`,
/// `deltaA`, `deltaNu`, `deltaEta` 全部必填）；连续体：`ElasticIsotropic`（`E`, `nu`）。
///
/// 每次调用返回一份独立 `Registry`；工厂是 `Arc<dyn Fn ...>`，克隆/多份注册表共享同一批函数。
pub fn builtin_registry() -> Registry {
    let mut r = Registry::new();

    r.register_uniaxial(
        "Elastic",
        Arc::new(
            |p: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                let e = need(p, "Elastic", "E")?;
                Ok(Box::new(Elastic::new(e)?))
            },
        ),
    )
    .expect("builtin Elastic registration");

    r.register_uniaxial(
        "ElasticPP",
        Arc::new(
            |p: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                let e = need(p, "ElasticPP", "E")?;
                let epsy_p = need(p, "ElasticPP", "epsyP")?;
                let epsy_n = need(p, "ElasticPP", "epsyN")?;
                let eps0 = opt(p, "eps0", 0.0);
                Ok(Box::new(ElasticPP::new(e, epsy_p, epsy_n, eps0)?))
            },
        ),
    )
    .expect("builtin ElasticPP registration");

    r.register_uniaxial(
        "Steel01",
        Arc::new(
            |p: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                let fy = need(p, "Steel01", "Fy")?;
                let e = need(p, "Steel01", "E")?;
                let b = need(p, "Steel01", "b")?;
                Ok(Box::new(Steel01::new(fy, e, b)?))
            },
        ),
    )
    .expect("builtin Steel01 registration");

    r.register_uniaxial(
        "Steel02",
        Arc::new(
            |p: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                let fy = need(p, "Steel02", "Fy")?;
                let e = need(p, "Steel02", "E")?;
                let b = need(p, "Steel02", "b")?;
                let r0 = opt(p, "R0", 15.0);
                let cr1 = opt(p, "cR1", 0.925);
                let cr2 = opt(p, "cR2", 0.15);
                Ok(Box::new(Steel02::new(fy, e, b, r0, cr1, cr2)?))
            },
        ),
    )
    .expect("builtin Steel02 registration");

    r.register_uniaxial(
        "Concrete01",
        Arc::new(
            |p: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                let fpc = need(p, "Concrete01", "fpc")?;
                let epsc0 = need(p, "Concrete01", "epsc0")?;
                let fpcu = need(p, "Concrete01", "fpcu")?;
                let eps_u = need(p, "Concrete01", "epsU")?;
                Ok(Box::new(Concrete01::new(fpc, epsc0, fpcu, eps_u)?))
            },
        ),
    )
    .expect("builtin Concrete01 registration");

    r.register_uniaxial(
        "Concrete02",
        Arc::new(
            |p: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                let fpc = need(p, "Concrete02", "fpc")?;
                let epsc0 = need(p, "Concrete02", "epsc0")?;
                let fpcu = need(p, "Concrete02", "fpcu")?;
                let eps_u = need(p, "Concrete02", "epsU")?;
                let lambda = opt(p, "lambda", 0.1);
                let ft = opt(p, "ft", 0.1 * fpc.abs());
                let ets = opt(p, "Ets", 0.1 * fpc.abs() / epsc0.abs());
                Ok(Box::new(Concrete02::new(
                    fpc, epsc0, fpcu, eps_u, lambda, ft, ets,
                )?))
            },
        ),
    )
    .expect("builtin Concrete02 registration");

    r.register_uniaxial(
        "BoucWen",
        Arc::new(
            |p: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                let alpha = need(p, "BoucWen", "alpha")?;
                let ko = need(p, "BoucWen", "ko")?;
                let n = need(p, "BoucWen", "n")?;
                let gamma = need(p, "BoucWen", "gamma")?;
                let beta = need(p, "BoucWen", "beta")?;
                let ao = need(p, "BoucWen", "Ao")?;
                let delta_a = need(p, "BoucWen", "deltaA")?;
                let delta_nu = need(p, "BoucWen", "deltaNu")?;
                let delta_eta = need(p, "BoucWen", "deltaEta")?;
                Ok(Box::new(BoucWen::new(
                    alpha, ko, n, gamma, beta, ao, delta_a, delta_nu, delta_eta,
                )?))
            },
        ),
    )
    .expect("builtin BoucWen registration");

    r.register_uniaxial(
        "Concrete04",
        Arc::new(
            |p: &Params| -> Result<Box<dyn UniaxialMaterial>, FeaError> {
                let fpc = need(p, "Concrete04", "fpc")?;
                let epsc0 = need(p, "Concrete04", "epsc0")?;
                let epscu = need(p, "Concrete04", "epscu")?;
                let ec0 = need(p, "Concrete04", "Ec0")?;
                let ft_given = p.get("ft").is_some();
                let etu_given = p.get("etu").is_some();
                let beta = opt(p, "beta", 0.1);
                // OpenSees 3.8.0 5 参数解析：只给 ft 不给 etu 时受拉被忽略（按 ft=etu=0）。
                let (ft, etu) = if ft_given && !etu_given {
                    (0.0, 0.0)
                } else {
                    (
                        p.get("ft").copied().unwrap_or(0.0),
                        p.get("etu").copied().unwrap_or(0.0),
                    )
                };
                Ok(Box::new(Concrete04::new(
                    fpc, epsc0, epscu, ec0, ft, etu, beta,
                )?))
            },
        ),
    )
    .expect("builtin Concrete04 registration");

    r.register_nd(
        "ElasticIsotropic",
        Arc::new(|p: &Params| -> Result<Box<dyn NDMaterial>, FeaError> {
            let e = need(p, "ElasticIsotropic", "E")?;
            let nu = need(p, "ElasticIsotropic", "nu")?;
            Ok(Box::new(ElasticIsotropic::new(e, nu)?))
        }),
    )
    .expect("builtin ElasticIsotropic registration");

    r
}

#[cfg(test)]
mod tests {
    use super::*;
    use feajs_core::{params_from_pairs, StressForm};

    fn p(pairs: &[(&str, f64)]) -> Params {
        params_from_pairs(pairs)
    }

    #[test]
    fn builtin_registry_contains_all_builtin_names() {
        let r = builtin_registry();
        assert_eq!(
            r.uniaxial_names(),
            vec![
                "BoucWen",
                "Concrete01",
                "Concrete02",
                "Concrete04",
                "Elastic",
                "ElasticPP",
                "Steel01",
                "Steel02"
            ]
        );
        assert_eq!(r.nd_names(), vec!["ElasticIsotropic"]);
        for name in [
            "Elastic",
            "ElasticPP",
            "Steel01",
            "Steel02",
            "Concrete01",
            "Concrete02",
            "Concrete04",
            "BoucWen",
        ] {
            assert!(r.contains_uniaxial(name), "{name}");
        }
        assert!(r.contains_nd("ElasticIsotropic"));
    }

    #[test]
    fn each_builtin_creates_with_expected_basics() {
        let r = builtin_registry();

        let mut m = r.create_uniaxial("Elastic", &p(&[("E", 1000.0)])).unwrap();
        assert_eq!(m.type_name(), "Elastic");
        m.set_trial_strain(0.002, 0.0).unwrap();
        assert_eq!(m.stress(), 2.0);
        assert_eq!(m.tangent(), 1000.0);

        let mut m = r
            .create_uniaxial(
                "ElasticPP",
                &p(&[("E", 1000.0), ("epsyP", 0.01), ("epsyN", -0.02)]),
            )
            .unwrap();
        assert_eq!(m.type_name(), "ElasticPP");
        m.set_trial_strain(0.005, 0.0).unwrap();
        assert_eq!(m.stress(), 5.0);
        m.set_trial_strain(0.05, 0.0).unwrap();
        assert_eq!(m.stress(), 10.0);
        assert_eq!(m.tangent(), 0.0);

        let mut m = r
            .create_uniaxial("Steel01", &p(&[("Fy", 10.0), ("E", 1000.0), ("b", 0.05)]))
            .unwrap();
        assert_eq!(m.type_name(), "Steel01");
        m.set_trial_strain(0.03, 0.0).unwrap();
        assert!((m.stress() - 11.0).abs() < 1e-12, "{}", m.stress());

        let mut m = r
            .create_uniaxial("Steel02", &p(&[("Fy", 60.0), ("E", 29000.0), ("b", 0.01)]))
            .unwrap();
        assert_eq!(m.type_name(), "Steel02");
        m.set_trial_strain(0.001, 0.0).unwrap();
        // GMP 光滑过渡：屈服前应力略低于 E·ε（≈29）
        assert!((m.stress() - 29.0).abs() < 1e-3, "{}", m.stress());

        let mut m = r
            .create_uniaxial(
                "Concrete01",
                &p(&[
                    ("fpc", -4.0),
                    ("epsc0", -0.002),
                    ("fpcu", -0.5),
                    ("epsU", -0.02),
                ]),
            )
            .unwrap();
        assert_eq!(m.type_name(), "Concrete01");
        m.set_trial_strain(-0.002, 0.0).unwrap();
        assert!((m.stress() + 4.0).abs() < 1e-12, "{}", m.stress());

        let mut m = r
            .create_uniaxial(
                "Concrete02",
                &p(&[
                    ("fpc", -4.0),
                    ("epsc0", -0.002),
                    ("fpcu", -0.5),
                    ("epsU", -0.02),
                ]),
            )
            .unwrap();
        assert_eq!(m.type_name(), "Concrete02");
        m.set_trial_strain(-0.002, 0.0).unwrap();
        assert!((m.stress() + 4.0).abs() < 1e-9, "{}", m.stress());

        let mut m = r
            .create_uniaxial(
                "Concrete04",
                &p(&[
                    ("fpc", -4.0),
                    ("epsc0", -0.002),
                    ("epscu", -0.02),
                    ("Ec0", 4000.0),
                ]),
            )
            .unwrap();
        assert_eq!(m.type_name(), "Concrete04");
        m.set_trial_strain(-0.002, 0.0).unwrap();
        assert!((m.stress() + 4.0).abs() < 1e-12, "{}", m.stress());

        let mut m = r
            .create_uniaxial(
                "BoucWen",
                &p(&[
                    ("alpha", 0.02),
                    ("ko", 1000.0),
                    ("n", 1.0),
                    ("gamma", 0.5),
                    ("beta", 0.5),
                    ("Ao", 1.0),
                    ("deltaA", 0.0),
                    ("deltaNu", 0.0),
                    ("deltaEta", 0.0),
                ]),
            )
            .unwrap();
        assert_eq!(m.type_name(), "BoucWen");
        m.set_trial_strain(0.001, 0.0).unwrap();
        assert!(
            (m.stress() - 0.999020979020979).abs() < 1e-9,
            "{}",
            m.stress()
        );

        let nd = r
            .create_nd("ElasticIsotropic", &p(&[("E", 1000.0), ("nu", 0.25)]))
            .unwrap();
        assert_eq!(nd.type_name(), "ElasticIsotropic");
        assert_eq!(nd.dim(), 6);
        let plane = nd.clone_for_form(StressForm::PlaneStress).unwrap();
        assert_eq!(plane.dim(), 3);
    }

    #[test]
    fn optional_parameters_use_existing_defaults() {
        let r = builtin_registry();
        // ElasticPP eps0 默认 0
        let mut m = r
            .create_uniaxial(
                "ElasticPP",
                &p(&[("E", 1000.0), ("epsyP", 0.01), ("epsyN", -0.02)]),
            )
            .unwrap();
        m.set_trial_strain(0.001, 0.0).unwrap();
        assert!((m.stress() - 1.0).abs() < 1e-12);

        // Steel02 缺省 R0=15, cR1=0.925, cR2=0.15（与显式给出等价）
        let mut a = r
            .create_uniaxial("Steel02", &p(&[("Fy", 60.0), ("E", 29000.0), ("b", 0.01)]))
            .unwrap();
        let mut b = r
            .create_uniaxial(
                "Steel02",
                &p(&[
                    ("Fy", 60.0),
                    ("E", 29000.0),
                    ("b", 0.01),
                    ("R0", 15.0),
                    ("cR1", 0.925),
                    ("cR2", 0.15),
                ]),
            )
            .unwrap();
        for strain in [0.001, 0.004, 0.02, -0.01] {
            a.set_trial_strain(strain, 0.0).unwrap();
            b.set_trial_strain(strain, 0.0).unwrap();
            assert!((a.stress() - b.stress()).abs() < 1e-12);
            assert!((a.tangent() - b.tangent()).abs() < 1e-12);
        }

        // Concrete02 缺省 lambda=0.1, ft=0.1|fpc|=0.4, Ets=0.1|fpc|/|epsc0|=200
        let mut a = r
            .create_uniaxial(
                "Concrete02",
                &p(&[
                    ("fpc", -4.0),
                    ("epsc0", -0.002),
                    ("fpcu", -0.5),
                    ("epsU", -0.02),
                ]),
            )
            .unwrap();
        let mut b = r
            .create_uniaxial(
                "Concrete02",
                &p(&[
                    ("fpc", -4.0),
                    ("epsc0", -0.002),
                    ("fpcu", -0.5),
                    ("epsU", -0.02),
                    ("lambda", 0.1),
                    ("ft", 0.4),
                    ("Ets", 200.0),
                ]),
            )
            .unwrap();
        for strain in [0.00005, -0.002, -0.01, -0.03] {
            a.set_trial_strain(strain, 0.0).unwrap();
            b.set_trial_strain(strain, 0.0).unwrap();
            assert!((a.stress() - b.stress()).abs() < 1e-12);
            assert!((a.tangent() - b.tangent()).abs() < 1e-12);
        }

        // Concrete04 缺省 ft=0, etu=0, beta=0.1（与显式给出等价）
        let mut a = r
            .create_uniaxial(
                "Concrete04",
                &p(&[
                    ("fpc", -4.0),
                    ("epsc0", -0.002),
                    ("epscu", -0.02),
                    ("Ec0", 4000.0),
                ]),
            )
            .unwrap();
        let mut b = r
            .create_uniaxial(
                "Concrete04",
                &p(&[
                    ("fpc", -4.0),
                    ("epsc0", -0.002),
                    ("epscu", -0.02),
                    ("Ec0", 4000.0),
                    ("ft", 0.0),
                    ("etu", 0.0),
                    ("beta", 0.1),
                ]),
            )
            .unwrap();
        for strain in [-0.001, -0.02, 0.0001] {
            a.set_trial_strain(strain, 0.0).unwrap();
            b.set_trial_strain(strain, 0.0).unwrap();
            assert!((a.stress() - b.stress()).abs() < 1e-12);
            assert!((a.tangent() - b.tangent()).abs() < 1e-12);
        }
        // 仅给 ft（无 etu）：OpenSees 3.8 5 参数行为 → 受拉忽略
        let mut c = r
            .create_uniaxial(
                "Concrete04",
                &p(&[
                    ("fpc", -4.0),
                    ("epsc0", -0.002),
                    ("epscu", -0.02),
                    ("Ec0", 4000.0),
                    ("ft", 0.4),
                ]),
            )
            .unwrap();
        c.set_trial_strain(0.0001, 0.0).unwrap();
        assert_eq!(c.stress(), 0.0);
    }

    #[test]
    fn missing_nan_and_out_of_range_errors_match_constructors() {
        let r = builtin_registry();

        let err = r.create_uniaxial("Elastic", &Params::new()).err().unwrap();
        assert_eq!(err.code(), "badArgs");
        assert!(err.to_string().contains("missing parameter \"E\""), "{err}");

        let err = r
            .create_uniaxial("Elastic", &p(&[("E", f64::NAN)]))
            .err()
            .unwrap();
        assert_eq!(err.code(), "nonFinite");
        let err = r
            .create_uniaxial("Elastic", &p(&[("E", -1.0)]))
            .err()
            .unwrap();
        assert_eq!(err.code(), "badArgs");
        assert!(err.to_string().contains("E must be > 0"), "{err}");

        let err = r
            .create_uniaxial("Steel01", &p(&[("Fy", 10.0), ("E", 1000.0), ("b", 1.0)]))
            .err()
            .unwrap();
        assert_eq!(err.code(), "badArgs");

        let err = r
            .create_uniaxial(
                "Steel02",
                &p(&[
                    ("Fy", 10.0),
                    ("E", 1000.0),
                    ("b", 0.01),
                    ("R0", f64::INFINITY),
                ]),
            )
            .err()
            .unwrap();
        assert_eq!(err.code(), "nonFinite");

        let err = r
            .create_uniaxial(
                "Concrete01",
                &p(&[
                    ("fpc", 4.0),
                    ("epsc0", -0.002),
                    ("fpcu", -0.5),
                    ("epsU", -0.02),
                ]),
            )
            .err()
            .unwrap();
        assert_eq!(err.code(), "badArgs");

        let err = r
            .create_uniaxial(
                "Concrete02",
                &p(&[
                    ("fpc", -4.0),
                    ("epsc0", -0.002),
                    ("fpcu", -0.5),
                    ("epsU", -0.02),
                    ("lambda", 2.0),
                ]),
            )
            .err()
            .unwrap();
        assert_eq!(err.code(), "badArgs");

        let err = r
            .create_uniaxial(
                "BoucWen",
                &p(&[("alpha", 0.02), ("ko", 1000.0), ("n", 1.0)]),
            )
            .err()
            .unwrap();
        assert_eq!(err.code(), "badArgs");
        assert!(err.to_string().contains("missing parameter"), "{err}");
        let err = r
            .create_uniaxial(
                "Concrete04",
                &p(&[
                    ("fpc", 4.0),
                    ("epsc0", -0.002),
                    ("epscu", -0.02),
                    ("Ec0", 4000.0),
                ]),
            )
            .err()
            .unwrap();
        assert_eq!(err.code(), "badArgs");

        let err = r
            .create_nd("ElasticIsotropic", &p(&[("E", 1000.0), ("nu", 0.5)]))
            .err()
            .unwrap();
        assert_eq!(err.code(), "badArgs");
        let err = r
            .create_nd("ElasticIsotropic", &p(&[("E", f64::NAN), ("nu", 0.25)]))
            .err()
            .unwrap();
        assert_eq!(err.code(), "nonFinite");
    }

    #[test]
    fn builtin_factories_create_independent_instances() {
        let r = builtin_registry();
        let mut a = r.create_uniaxial("Elastic", &p(&[("E", 100.0)])).unwrap();
        let mut b = r.create_uniaxial("Elastic", &p(&[("E", 100.0)])).unwrap();
        a.set_trial_strain(1.0, 0.0).unwrap();
        b.set_trial_strain(2.0, 0.0).unwrap();
        assert_eq!(a.stress(), 100.0);
        assert_eq!(b.stress(), 200.0);
    }
}
