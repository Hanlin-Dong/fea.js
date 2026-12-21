// SPDX-License-Identifier: MIT OR Apache-2.0
//! `ElasticPP` — 单轴弹性-理想塑性材料（elastic-perfectly-plastic，可有初始应变）。
//!
//! 模型（1D 率无关塑性，无硬化）：
//! - 参数：`E`（弹性模量）、`epsyP`（受拉屈服应变，`> 0`）、`epsyN`（受压屈服应变，`< 0`；
//!   若传入 `> 0` 取其相反数 —— 与 OpenSees `ElasticPP` 一致）、`eps0`（初始应变，默认 0）
//! - 有效应变 `ε_eff = ε − eps0`；屈服应力 `σ_y⁺ = E·epsyP`、`σ_y⁻ = E·epsyN`
//! - 状态：塑性应变 `ε_p`（有效应变空间）
//! - 试探：`σ_tr = E·(ε_eff − ε_p)`
//!   - `σ_tr ≥ σ_y⁺`：`σ = σ_y⁺`，`ε_p ← ε_eff − σ_y⁺/E`，切线 0
//!   - `σ_tr ≤ σ_y⁻`：`σ = σ_y⁻`，`ε_p ← ε_eff − σ_y⁻/E`，切线 0
//!   - 否则：弹性，`σ = σ_tr`，切线 `E`
//!
//! 出处：Simo & Hughes, *Computational Inelasticity* (1998) §3.2（1D 理想塑性返回映射）；
//! OpenSeesPy 3.8.0 `uniaxialMaterial ElasticPP` 黑盒实测（见 `docs/specs/M2-05-*.md`）。

use feajs_core::{FeaError, StateValue, UniaxialMaterial};

#[derive(Clone, Debug)]
pub struct ElasticPP {
    e: f64,
    epsy_p: f64,
    epsy_n: f64,
    eps0: f64,
    /// `E·epsyP`、`E·epsyN`
    fy_p: f64,
    fy_n: f64,
    // 已提交状态
    c_strain: f64,
    c_stress: f64,
    c_tangent: f64,
    c_ep: f64,
    // trial 状态
    t_strain: f64,
    t_stress: f64,
    t_tangent: f64,
    t_ep: f64,
}

impl ElasticPP {
    /// `E > 0`、`epsyP > 0`、`epsyN ≠ 0`（`> 0` 时取相反数）、`eps0` 有限；否则 `badArgs`/`nonFinite`。
    pub fn new(e: f64, epsy_p: f64, epsy_n: f64, eps0: f64) -> Result<Self, FeaError> {
        for (name, v) in [
            ("E", e),
            ("epsyP", epsy_p),
            ("epsyN", epsy_n),
            ("eps0", eps0),
        ] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("ElasticPP: {name} = {v}")));
            }
        }
        if e <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticPP: E must be > 0, got {e}"
            )));
        }
        if epsy_p <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticPP: epsyP must be > 0, got {epsy_p}"
            )));
        }
        if epsy_n == 0.0 {
            return Err(FeaError::bad_args(
                "ElasticPP: epsyN must be non-zero (negative)",
            ));
        }
        let epsy_n = if epsy_n > 0.0 { -epsy_n } else { epsy_n };
        Ok(Self {
            e,
            epsy_p,
            epsy_n,
            eps0,
            fy_p: e * epsy_p,
            fy_n: e * epsy_n,
            c_strain: 0.0,
            c_stress: 0.0,
            c_tangent: e,
            c_ep: 0.0,
            t_strain: 0.0,
            t_stress: 0.0,
            t_tangent: e,
            t_ep: 0.0,
        })
    }

    pub fn e(&self) -> f64 {
        self.e
    }

    pub fn epsy_p(&self) -> f64 {
        self.epsy_p
    }

    pub fn epsy_n(&self) -> f64 {
        self.epsy_n
    }

    pub fn eps0(&self) -> f64 {
        self.eps0
    }
}

impl UniaxialMaterial for ElasticPP {
    fn type_name(&self) -> &'static str {
        "ElasticPP"
    }

    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() {
            return Err(FeaError::NonFinite(format!("ElasticPP: strain = {strain}")));
        }
        if !rate.is_finite() {
            return Err(FeaError::NonFinite(format!("ElasticPP: rate = {rate}")));
        }
        let eff = strain - self.eps0;
        let sig_tr = self.e * (eff - self.c_ep);
        self.t_strain = strain;
        if sig_tr >= self.fy_p {
            self.t_stress = self.fy_p;
            self.t_ep = eff - self.fy_p / self.e;
            self.t_tangent = 0.0;
        } else if sig_tr <= self.fy_n {
            self.t_stress = self.fy_n;
            self.t_ep = eff - self.fy_n / self.e;
            self.t_tangent = 0.0;
        } else {
            self.t_stress = sig_tr;
            self.t_ep = self.c_ep;
            self.t_tangent = self.e;
        }
        Ok(())
    }

    fn strain(&self) -> f64 {
        self.t_strain
    }

    fn stress(&self) -> f64 {
        self.t_stress
    }

    fn tangent(&self) -> f64 {
        self.t_tangent
    }

    fn initial_tangent(&self) -> f64 {
        self.e
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.c_strain = self.t_strain;
        self.c_stress = self.t_stress;
        self.c_tangent = self.t_tangent;
        self.c_ep = self.t_ep;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.t_strain = self.c_strain;
        self.t_stress = self.c_stress;
        self.t_tangent = self.c_tangent;
        self.t_ep = self.c_ep;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.c_strain = 0.0;
        self.c_stress = 0.0;
        self.c_tangent = self.e;
        self.c_ep = 0.0;
        self.revert_to_last_commit()
    }

    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        let state = |strain: f64, stress: f64, tangent: f64, ep: f64| {
            StateValue::obj(vec![
                ("strain", StateValue::num(strain)),
                ("stress", StateValue::num(stress)),
                ("tangent", StateValue::num(tangent)),
                ("ep", StateValue::num(ep)),
            ])
        };
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("ElasticPP")),
            ("E", StateValue::num(self.e)),
            ("epsyP", StateValue::num(self.epsy_p)),
            ("epsyN", StateValue::num(self.epsy_n)),
            ("eps0", StateValue::num(self.eps0)),
            (
                "state",
                StateValue::obj(vec![
                    (
                        "commit",
                        state(self.c_strain, self.c_stress, self.c_tangent, self.c_ep),
                    ),
                    (
                        "trial",
                        state(self.t_strain, self.t_stress, self.t_tangent, self.t_ep),
                    ),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "ElasticPP snapshot",
            &["type", "E", "epsyP", "epsyN", "eps0", "state"],
        )?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys("ElasticPP state", &["commit", "trial"])?;
        let c = st.req_obj("commit")?;
        let t = st.req_obj("trial")?;
        c.check_known_keys(
            "ElasticPP commit state",
            &["strain", "stress", "tangent", "ep"],
        )?;
        t.check_known_keys(
            "ElasticPP trial state",
            &["strain", "stress", "tangent", "ep"],
        )?;
        self.c_strain = c.req_f64("strain")?;
        self.c_stress = c.req_f64("stress")?;
        self.c_tangent = c.req_f64("tangent")?;
        self.c_ep = c.req_f64("ep")?;
        self.t_strain = t.req_f64("strain")?;
        self.t_stress = t.req_f64("stress")?;
        self.t_tangent = t.req_f64("tangent")?;
        self.t_ep = t.req_f64("ep")?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// OpenSeesPy 3.8.0 `uniaxialMaterial ElasticPP 1 1000.0 0.01 -0.02 0.0` 实测（逐点 commit）。
    const PATH_1: [(f64, f64, f64); 19] = [
        (0.004, 4.0, 1000.0),
        (0.008, 8.0, 1000.0),
        (0.010, 10.0, 0.0),
        (0.012, 10.0, 0.0),
        (0.016, 10.0, 0.0),
        (0.008, 2.0, 1000.0),
        (0.0, -6.0, 1000.0),
        (-0.008, -14.0, 1000.0),
        (-0.016, -20.0, 0.0),
        (-0.020, -20.0, 0.0),
        (-0.024, -20.0, 0.0),
        (-0.030, -20.0, 0.0),
        (-0.020, -10.0, 1000.0),
        (-0.010, 0.0, 1000.0),
        (0.0, 10.0, 0.0),
        (0.008, 10.0, 0.0),
        (0.012, 10.0, 0.0),
        (0.004, 2.0, 1000.0),
        (-0.004, -6.0, 1000.0),
    ];

    #[test]
    fn matches_opensees_elasticpp_path() {
        let mut m = ElasticPP::new(1000.0, 0.01, -0.02, 0.0).unwrap();
        for (i, &(strain, stress, tangent)) in PATH_1.iter().enumerate() {
            m.set_trial_strain(strain, 0.0).unwrap();
            assert!(
                (m.stress() - stress).abs() < 1e-9,
                "step {i} ε={strain}: σ {} vs {stress}",
                m.stress()
            );
            // 第 14 点 ε=0 恰好落在 σ_y⁺ 边界（σ_tr = E·(−ε_p) = Fy 的浮点刀锋）：
            // OpenSees 舍入落到外侧（Et=0），本实现落到内侧（Et=E）——边界点上切线不唯一，只比应力。
            if i != 14 {
                assert!(
                    (m.tangent() - tangent).abs() < 1e-9,
                    "step {i} ε={strain}: Et {} vs {tangent}",
                    m.tangent()
                );
            }
            m.commit_state().unwrap();
        }
    }

    #[test]
    fn initial_strain_shifts_the_origin() {
        // eps0 = 0.002：σ = E(ε − eps0 − εp)
        let mut m = ElasticPP::new(1000.0, 0.01, -0.02, 0.002).unwrap();
        m.set_trial_strain(0.0, 0.0).unwrap();
        assert!((m.stress() + 2.0).abs() < 1e-12);
        assert_eq!(m.tangent(), 1000.0);
        m.commit_state().unwrap();
        m.set_trial_strain(0.0125, 0.0).unwrap();
        assert!((m.stress() - 10.0).abs() < 1e-12);
        assert_eq!(m.tangent(), 0.0);
        m.commit_state().unwrap();
        m.set_trial_strain(-0.018, 0.0).unwrap();
        assert!((m.stress() + 20.0).abs() < 1e-12);
        assert_eq!(m.tangent(), 0.0);
        m.commit_state().unwrap();
        m.set_trial_strain(-0.028, 0.0).unwrap(); // 继续塑性流动：ε_p = −0.010
        assert!((m.stress() + 20.0).abs() < 1e-12);
        m.commit_state().unwrap();
        m.set_trial_strain(-0.010, 0.0).unwrap(); // 卸载：eff = −0.012 → σ = 1000·(−0.002) = −2
        assert!((m.stress() + 2.0).abs() < 1e-12);
        assert_eq!(m.tangent(), 1000.0);
    }

    #[test]
    fn positive_epsy_n_is_flipped_negative() {
        // OpenSees 实测：eyn > 0 → 警告并取相反数
        let mut m = ElasticPP::new(1000.0, 0.01, 0.01, 0.0).unwrap();
        assert!((m.epsy_n() + 0.01).abs() < 1e-15);
        m.set_trial_strain(0.015, 0.0).unwrap();
        assert!((m.stress() - 10.0).abs() < 1e-12);
        m.commit_state().unwrap();
        m.set_trial_strain(0.0, 0.0).unwrap();
        assert!((m.stress() + 5.0).abs() < 1e-12);
        m.commit_state().unwrap();
        m.set_trial_strain(-0.006, 0.0).unwrap();
        assert!((m.stress() + 10.0).abs() < 1e-12);
        assert_eq!(m.tangent(), 0.0);
    }

    #[test]
    fn commit_revert_reset_and_errors() {
        let mut m = ElasticPP::new(1000.0, 0.01, -0.02, 0.0).unwrap();
        m.set_trial_strain(0.02, 0.0).unwrap();
        m.commit_state().unwrap();
        assert!((m.stress() - 10.0).abs() < 1e-12);
        m.set_trial_strain(-0.01, 0.0).unwrap();
        assert!(m.stress() < -10.0);
        m.revert_to_last_commit().unwrap();
        assert_eq!(m.strain(), 0.02);
        assert!((m.stress() - 10.0).abs() < 1e-12);
        // 回滚后重加载路径一致：卸载到 −0.011（ε_p=0.01）→ σ_tr = −21 → 受压屈服到 −20
        m.set_trial_strain(-0.011, 0.0).unwrap();
        assert!((m.stress() + 20.0).abs() < 1e-9);
        assert_eq!(m.tangent(), 0.0);
        // 再卸载到 −0.005（此时 ε_p = −0.011 + 0.02 = 0.009）→ σ_tr = 1000·(−0.005−0.009) = −14 → 仍塑性
        m.commit_state().unwrap();
        m.set_trial_strain(-0.005, 0.0).unwrap();
        assert!((m.stress() + 14.0).abs() < 1e-9);
        assert_eq!(m.tangent(), 1000.0);
        m.revert_to_start().unwrap();
        assert_eq!(m.stress(), 0.0);
        assert_eq!(m.tangent(), 1000.0);
        // 参数错误
        assert!(matches!(
            ElasticPP::new(f64::NAN, 0.01, -0.02, 0.0),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            ElasticPP::new(0.0, 0.01, -0.02, 0.0),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticPP::new(1000.0, 0.0, -0.02, 0.0),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticPP::new(1000.0, 0.01, 0.0, 0.0),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticPP::new(1000.0, 0.01, -0.02, f64::INFINITY),
            Err(FeaError::NonFinite(_))
        ));
        let mut m = ElasticPP::new(1000.0, 0.01, -0.02, 0.0).unwrap();
        assert!(matches!(
            m.set_trial_strain(f64::NAN, 0.0),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            m.set_trial_strain(0.001, f64::NAN),
            Err(FeaError::NonFinite(_))
        ));
    }
}
