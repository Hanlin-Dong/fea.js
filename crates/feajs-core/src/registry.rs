// SPDX-License-Identifier: MIT OR Apache-2.0
//! 实例级材料注册表（M6-01）：内置材料与外部插件/JS class 材料走同一条创建路径。
//!
//! 设计见 `docs/specs/M6-01-registry-js-materials.md`：
//! - [`Registry`] 持有名称 → 工厂（[`UniaxialFactory`] / [`NDFactory`]）映射；每个 `Session` 一份，
//!   可独立注册/覆盖扩展，不依赖全局可变状态。
//! - 参数统一为 [`Params`]（`BTreeMap<String, f64>`，键名 = JS 选项名，如 `E` / `Fy` / `epsyP`）。
//! - 创建时未知名称 → `badArgs`（消息含 `unknown material` 与已注册名单）；工厂返回的错误原样透传。
//! - 内置材料**不在** `feajs-core` 注册（core 不依赖 `feajs-materials`，避免环）：
//!   `feajs_materials::builtin_registry()` 负责把全部内置单轴/ND 材料登记进来。
//! - 元素/截面注册表留待 M6 第二批（`elements` / `sections` 字段暂不提供）。

use std::collections::BTreeMap;
use std::sync::Arc;

use crate::{FeaError, NDMaterial, UniaxialMaterial};

/// 材料构造参数：键 = JS 选项名（`E`、`Fy`、`b`、`fpc`、`epsU`…），值 = 有限 `f64`。
///
/// 用 `BTreeMap` 保证遍历/错误信息顺序确定。可用 [`FromIterator`] 或 [`params_from_pairs`] 构造。
pub type Params = BTreeMap<String, f64>;

/// 单轴材料工厂：由参数构造一份新的材料实例（每次调用状态独立）。
pub type UniaxialFactory =
    Arc<dyn Fn(&Params) -> Result<Box<dyn UniaxialMaterial>, FeaError> + Send + Sync>;

/// 连续体（多轴）材料工厂。
pub type NDFactory = Arc<dyn Fn(&Params) -> Result<Box<dyn NDMaterial>, FeaError> + Send + Sync>;

/// 由 `("E", 3000.0)` 之类键值对构造 [`Params`]。
pub fn params_from_pairs(pairs: &[(&str, f64)]) -> Params {
    pairs.iter().map(|(k, v)| ((*k).to_string(), *v)).collect()
}

/// 实例级材料注册表（单轴 + 连续体；元素/截面扩展点见模块文档）。
#[derive(Clone)]
pub struct Registry {
    uniaxial: BTreeMap<String, UniaxialFactory>,
    nd: BTreeMap<String, NDFactory>,
}

impl Default for Registry {
    fn default() -> Self {
        Self::new()
    }
}

impl Registry {
    /// 空注册表（不含任何内置材料；测试/自定义场景用）。
    pub fn new() -> Self {
        Self {
            uniaxial: BTreeMap::new(),
            nd: BTreeMap::new(),
        }
    }

    /// 注册单轴材料工厂。名称非空（去空白后）且不得与已注册名称重复，否则 `badArgs`。
    pub fn register_uniaxial(&mut self, name: &str, f: UniaxialFactory) -> Result<(), FeaError> {
        if name.trim().is_empty() {
            return Err(FeaError::bad_args(
                "Registry: uniaxial material name must not be empty",
            ));
        }
        if self.uniaxial.contains_key(name) {
            return Err(FeaError::bad_args(format!(
                "Registry: uniaxial material {name:?} is already registered"
            )));
        }
        self.uniaxial.insert(name.to_string(), f);
        Ok(())
    }

    /// 注册连续体（ND）材料工厂。名称非空且不得重复，否则 `badArgs`。
    pub fn register_nd(&mut self, name: &str, f: NDFactory) -> Result<(), FeaError> {
        if name.trim().is_empty() {
            return Err(FeaError::bad_args(
                "Registry: NDMaterial name must not be empty",
            ));
        }
        if self.nd.contains_key(name) {
            return Err(FeaError::bad_args(format!(
                "Registry: NDMaterial {name:?} is already registered"
            )));
        }
        self.nd.insert(name.to_string(), f);
        Ok(())
    }

    /// 是否已注册该单轴材料名。
    pub fn contains_uniaxial(&self, name: &str) -> bool {
        self.uniaxial.contains_key(name)
    }

    /// 是否已注册该 ND 材料名。
    pub fn contains_nd(&self, name: &str) -> bool {
        self.nd.contains_key(name)
    }

    /// 已注册单轴材料名（字典序）。
    pub fn uniaxial_names(&self) -> Vec<String> {
        self.uniaxial.keys().cloned().collect()
    }

    /// 已注册 ND 材料名（字典序）。
    pub fn nd_names(&self) -> Vec<String> {
        self.nd.keys().cloned().collect()
    }

    /// 按名称与参数创建单轴材料。
    ///
    /// - 未知名称 → `badArgs`，消息含 `unknown material` 与已注册名单；
    /// - 工厂返回的错误原样透传（不包装）。
    pub fn create_uniaxial(
        &self,
        name: &str,
        params: &Params,
    ) -> Result<Box<dyn UniaxialMaterial>, FeaError> {
        let Some(f) = self.uniaxial.get(name) else {
            return Err(FeaError::bad_args(format!(
                "unknown material {name:?} (registered: {})",
                format_names(&self.uniaxial_names())
            )));
        };
        f(params)
    }

    /// 按名称与参数创建连续体（ND）材料。错误语义同 [`Self::create_uniaxial`]。
    pub fn create_nd(&self, name: &str, params: &Params) -> Result<Box<dyn NDMaterial>, FeaError> {
        let Some(f) = self.nd.get(name) else {
            return Err(FeaError::bad_args(format!(
                "unknown NDMaterial {name:?} (registered: {})",
                format_names(&self.nd_names())
            )));
        };
        f(params)
    }
}

fn format_names(names: &[String]) -> String {
    if names.is_empty() {
        "(none)".to_string()
    } else {
        names.join(", ")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{StressForm, UniaxialMaterial};

    /// 测试用线性材料（仅在本 crate 单测内）。
    #[derive(Clone, Debug)]
    struct Linear {
        e: f64,
        strain: f64,
    }

    impl UniaxialMaterial for Linear {
        fn type_name(&self) -> &'static str {
            "Linear"
        }
        fn set_trial_strain(&mut self, strain: f64, _rate: f64) -> Result<(), FeaError> {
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

    /// 测试用 ND 弹性材料（只用于注册表测试，不实现本构）。
    #[derive(Clone, Debug)]
    struct DummyNd;

    impl NDMaterial for DummyNd {
        fn type_name(&self) -> &'static str {
            "DummyNd"
        }
        fn dim(&self) -> usize {
            3
        }
        fn set_trial_strain(&mut self, _strain: &[f64]) -> Result<(), FeaError> {
            Ok(())
        }
        fn strain(&self) -> &[f64] {
            &[]
        }
        fn stress(&self) -> &[f64] {
            &[]
        }
        fn tangent(&self) -> &[f64] {
            &[]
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
        fn clone_for_form(&self, _form: StressForm) -> Result<Box<dyn NDMaterial>, FeaError> {
            Ok(Box::new(self.clone()))
        }
        fn clone_box(&self) -> Box<dyn NDMaterial> {
            Box::new(self.clone())
        }
    }

    fn linear_factory() -> UniaxialFactory {
        Arc::new(|p: &Params| {
            let e = p
                .get("E")
                .copied()
                .ok_or_else(|| FeaError::bad_args("Linear: missing parameter \"E\""))?;
            if !e.is_finite() {
                return Err(FeaError::NonFinite(format!("Linear: E = {e}")));
            }
            if e <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "Linear: E must be > 0, got {e}"
                )));
            }
            Ok(Box::new(Linear { e, strain: 0.0 }) as Box<dyn UniaxialMaterial>)
        })
    }

    fn assert_send_sync<T: Send + Sync>() {}

    #[test]
    fn registry_is_send_sync_and_starts_empty() {
        assert_send_sync::<Registry>();
        assert_send_sync::<UniaxialFactory>();
        assert_send_sync::<NDFactory>();
        let r = Registry::new();
        assert!(r.uniaxial_names().is_empty());
        assert!(r.nd_names().is_empty());
        assert!(!r.contains_uniaxial("Elastic"));
        assert!(!r.contains_nd("ElasticIsotropic"));
    }

    #[test]
    fn register_create_and_names_sorted() {
        let mut r = Registry::new();
        r.register_uniaxial("Zeta", linear_factory()).unwrap();
        r.register_uniaxial("Alpha", linear_factory()).unwrap();
        r.register_nd(
            "NDB",
            Arc::new(|_p| Ok(Box::new(DummyNd) as Box<dyn NDMaterial>)),
        )
        .unwrap();

        assert_eq!(r.uniaxial_names(), vec!["Alpha", "Zeta"]);
        assert_eq!(r.nd_names(), vec!["NDB"]);
        assert!(r.contains_uniaxial("Alpha"));
        assert!(!r.contains_uniaxial("Beta"));
        assert!(r.contains_nd("NDB"));

        let params = params_from_pairs(&[("E", 1000.0)]);
        let mut m = r.create_uniaxial("Alpha", &params).unwrap();
        assert_eq!(m.type_name(), "Linear");
        m.set_trial_strain(0.002, 0.0).unwrap();
        assert_eq!(m.stress(), 2.0);
        assert_eq!(m.tangent(), 1000.0);

        let nd = r.create_nd("NDB", &Params::new()).unwrap();
        assert_eq!(nd.type_name(), "DummyNd");
    }

    #[test]
    fn duplicate_empty_and_unknown_names_are_bad_args() {
        let mut r = Registry::new();
        r.register_uniaxial("Linear", linear_factory()).unwrap();
        assert!(matches!(
            r.register_uniaxial("Linear", linear_factory()),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            r.register_uniaxial("", linear_factory()),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            r.register_uniaxial("   ", linear_factory()),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            r.register_nd(
                "",
                Arc::new(|_p| Ok(Box::new(DummyNd) as Box<dyn NDMaterial>))
            ),
            Err(FeaError::BadArgs(_))
        ));
        r.register_nd(
            "ND",
            Arc::new(|_p| Ok(Box::new(DummyNd) as Box<dyn NDMaterial>)),
        )
        .unwrap();
        assert!(matches!(
            r.register_nd(
                "ND",
                Arc::new(|_p| Ok(Box::new(DummyNd) as Box<dyn NDMaterial>))
            ),
            Err(FeaError::BadArgs(_))
        ));

        let err = r
            .create_uniaxial("Nope", &Params::new())
            .err()
            .expect("unknown name must fail");
        assert_eq!(err.code(), "badArgs");
        let msg = err.to_string();
        assert!(msg.contains("unknown material"), "{msg}");
        assert!(msg.contains("Linear"), "{msg}");

        let err = r.create_nd("Nope", &Params::new()).err().unwrap();
        assert_eq!(err.code(), "badArgs");
        assert!(err.to_string().contains("unknown"), "{err}");
        assert!(err.to_string().contains("ND"), "{err}");
    }

    #[test]
    fn factory_errors_pass_through_unchanged() {
        let mut r = Registry::new();
        r.register_uniaxial("Linear", linear_factory()).unwrap();

        let err = r.create_uniaxial("Linear", &Params::new()).err().unwrap();
        assert_eq!(err.code(), "badArgs");
        assert!(err.to_string().contains("missing parameter \"E\""), "{err}");

        let err = r.create_uniaxial("Nope", &Params::new()).err().unwrap();
        assert_eq!(err.code(), "badArgs");

        let err = r
            .create_uniaxial("Linear", &params_from_pairs(&[("E", f64::NAN)]))
            .err()
            .unwrap();
        assert_eq!(err.code(), "nonFinite");

        let err = r
            .create_uniaxial("Linear", &params_from_pairs(&[("E", 0.0)]))
            .err()
            .unwrap();
        assert_eq!(err.code(), "badArgs");
        assert!(err.to_string().contains("E must be > 0"), "{err}");
    }

    #[test]
    fn parses_params_from_iterator() {
        let p: Params = [("E".to_string(), 100.0), ("nu".to_string(), 0.3)]
            .into_iter()
            .collect();
        assert_eq!(p.get("E"), Some(&100.0));
        assert_eq!(p.get("nu"), Some(&0.3));
        let q = params_from_pairs(&[("Fy", 10.0), ("b", 0.05)]);
        assert_eq!(q.len(), 2);
        assert_eq!(q["Fy"], 10.0);
    }
}
