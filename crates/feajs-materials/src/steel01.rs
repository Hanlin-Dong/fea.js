// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Steel01` — 单轴双线性随动硬化钢（bilinear kinematic hardening）。
//!
//! 模型（1D 率无关塑性，线性随动硬化）：
//! - 参数：`Fy`（屈服应力）、`E`（初始弹性模量）、`b`（硬化比，`0 ≤ b < 1`）
//! - `H = b·E / (1−b)`（随动硬化模量）⇒ 屈服后切线 `E_t = E·H/(E+H) = b·E`
//! - 状态：塑性应变 `ε_p`、背应力 `α`
//! - 试探：`σ_tr = E(ε − ε_p)`，`η = σ_tr − α`
//!   - `|η| ≤ Fy`：弹性，`σ = σ_tr`，切线 `E`
//!   - `|η| > Fy`：`Δλ = (|η| − Fy)/(E + H)`，`s = sign(η)`
//!     `ε_p ← ε_p + Δλ·s`，`α ← α + H·Δλ·s`，`σ = σ_tr − E·Δλ·s`，切线 `b·E`
//!
//! 出处：Simo & Hughes, *Computational Inelasticity* (1998), §3.2（1D 率无关塑性）；
//! Lubliner, *Plasticity Theory* (2008), Ch. 3（随动硬化 / Prager 模型）。
//! 测试向量对照 OpenSeesPy 3.8.0 `uniaxialMaterial Steel01` 实测（见 `docs/specs/M2-02-*.md`）。

use feajs_core::{FeaError, StateValue, UniaxialMaterial};

#[derive(Clone, Debug)]
pub struct Steel01 {
    fy: f64,
    e0: f64,
    b: f64,
    h: f64,
    // 已提交状态
    c_strain: f64,
    c_stress: f64,
    c_tangent: f64,
    c_ep: f64,
    c_alpha: f64,
    // trial 状态
    t_strain: f64,
    t_stress: f64,
    t_tangent: f64,
    t_ep: f64,
    t_alpha: f64,
}

impl Steel01 {
    /// `Fy > 0`、`E > 0`、`0 ≤ b < 1`；否则 `badArgs`（NaN/Inf → `nonFinite`）。
    pub fn new(fy: f64, e0: f64, b: f64) -> Result<Self, FeaError> {
        for (name, v) in [("Fy", fy), ("E", e0), ("b", b)] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("Steel01: {name} = {v}")));
            }
        }
        if fy <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Steel01: Fy must be > 0, got {fy}"
            )));
        }
        if e0 <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Steel01: E must be > 0, got {e0}"
            )));
        }
        if !(0.0..1.0).contains(&b) {
            return Err(FeaError::bad_args(format!(
                "Steel01: b (hardening ratio) must be in [0, 1), got {b}"
            )));
        }
        let h = b * e0 / (1.0 - b);
        Ok(Self {
            fy,
            e0,
            b,
            h,
            c_strain: 0.0,
            c_stress: 0.0,
            c_tangent: e0,
            c_ep: 0.0,
            c_alpha: 0.0,
            t_strain: 0.0,
            t_stress: 0.0,
            t_tangent: e0,
            t_ep: 0.0,
            t_alpha: 0.0,
        })
    }

    pub fn fy(&self) -> f64 {
        self.fy
    }

    pub fn e0(&self) -> f64 {
        self.e0
    }

    pub fn b(&self) -> f64 {
        self.b
    }

    /// 随动硬化模量 `H = b·E/(1−b)`。
    pub fn h(&self) -> f64 {
        self.h
    }

    /// 屈服后切线 `b·E`。
    pub fn post_yield_tangent(&self) -> f64 {
        self.b * self.e0
    }
}

impl UniaxialMaterial for Steel01 {
    fn type_name(&self) -> &'static str {
        "Steel01"
    }

    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() {
            return Err(FeaError::NonFinite(format!("Steel01: strain = {strain}")));
        }
        if !rate.is_finite() {
            return Err(FeaError::NonFinite(format!("Steel01: rate = {rate}")));
        }
        if strain == self.c_strain {
            // 无应变增量：保持 committed 状态与切线（延续上一步的加载/塑性状态；
            // 与 OpenSees Steel01 实测一致：塑性收敛后的下一步第 1 次迭代用屈服后切线）
            self.t_strain = self.c_strain;
            self.t_stress = self.c_stress;
            self.t_tangent = self.c_tangent;
            self.t_ep = self.c_ep;
            self.t_alpha = self.c_alpha;
            return Ok(());
        }
        let sig_tr = self.e0 * (strain - self.c_ep);
        let eta = sig_tr - self.c_alpha;
        self.t_strain = strain;
        if eta.abs() <= self.fy {
            // 弹性（含从屈服面卸载）
            self.t_stress = sig_tr;
            self.t_ep = self.c_ep;
            self.t_alpha = self.c_alpha;
            self.t_tangent = self.e0;
        } else {
            let s = eta.signum();
            let d_lambda = (eta.abs() - self.fy) / (self.e0 + self.h);
            self.t_ep = self.c_ep + d_lambda * s;
            self.t_alpha = self.c_alpha + self.h * d_lambda * s;
            self.t_stress = sig_tr - self.e0 * d_lambda * s;
            self.t_tangent = self.post_yield_tangent();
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
        self.e0
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.c_strain = self.t_strain;
        self.c_stress = self.t_stress;
        self.c_tangent = self.t_tangent;
        self.c_ep = self.t_ep;
        self.c_alpha = self.t_alpha;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.t_strain = self.c_strain;
        self.t_stress = self.c_stress;
        self.t_tangent = self.c_tangent;
        self.t_ep = self.c_ep;
        self.t_alpha = self.c_alpha;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.c_strain = 0.0;
        self.c_stress = 0.0;
        self.c_tangent = self.e0;
        self.c_ep = 0.0;
        self.c_alpha = 0.0;
        self.revert_to_last_commit()
    }

    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        let state = |strain: f64, stress: f64, tangent: f64, ep: f64, alpha: f64| {
            StateValue::obj(vec![
                ("strain", StateValue::num(strain)),
                ("stress", StateValue::num(stress)),
                ("tangent", StateValue::num(tangent)),
                ("ep", StateValue::num(ep)),
                ("alpha", StateValue::num(alpha)),
            ])
        };
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("Steel01")),
            ("Fy", StateValue::num(self.fy)),
            ("E", StateValue::num(self.e0)),
            ("b", StateValue::num(self.b)),
            (
                "state",
                StateValue::obj(vec![
                    (
                        "commit",
                        state(
                            self.c_strain,
                            self.c_stress,
                            self.c_tangent,
                            self.c_ep,
                            self.c_alpha,
                        ),
                    ),
                    (
                        "trial",
                        state(
                            self.t_strain,
                            self.t_stress,
                            self.t_tangent,
                            self.t_ep,
                            self.t_alpha,
                        ),
                    ),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys("Steel01 snapshot", &["type", "Fy", "E", "b", "state"])?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys("Steel01 state", &["commit", "trial"])?;
        let c = st.req_obj("commit")?;
        let t = st.req_obj("trial")?;
        let state_keys = ["strain", "stress", "tangent", "ep", "alpha"];
        c.check_known_keys("Steel01 commit state", &state_keys)?;
        t.check_known_keys("Steel01 trial state", &state_keys)?;
        self.c_strain = c.req_f64("strain")?;
        self.c_stress = c.req_f64("stress")?;
        self.c_tangent = c.req_f64("tangent")?;
        self.c_ep = c.req_f64("ep")?;
        self.c_alpha = c.req_f64("alpha")?;
        self.t_strain = t.req_f64("strain")?;
        self.t_stress = t.req_f64("stress")?;
        self.t_tangent = t.req_f64("tangent")?;
        self.t_ep = t.req_f64("ep")?;
        self.t_alpha = t.req_f64("alpha")?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// OpenSeesPy 3.8.0 `uniaxialMaterial Steel01 1 10.0 1000.0 0.05` 实测（逐点 commit）：
    /// (strain, stress, tangent)
    const OPENSEES_PATH: [(f64, f64, f64); 15] = [
        (0.0, 0.0, 1000.0),
        (0.005, 5.0, 1000.0),
        (0.01, 10.0, 1000.0),
        (0.012, 10.1, 50.0),
        (0.02, 10.5, 50.0),
        (0.03, 11.0, 50.0),
        (0.02, 1.0, 1000.0),
        (0.01, -9.0, 1000.0),
        (0.005, -9.25, 50.0),
        (0.0, -9.5, 50.0),
        (-0.005, -9.75, 50.0),
        (-0.02, -10.5, 50.0),
        (-0.05, -12.0, 50.0),
        (-0.04, -2.0, 1000.0),
        (-0.03, 8.0, 50.0),
    ];

    #[test]
    fn matches_opensees_steel01_strain_path() {
        let mut m = Steel01::new(10.0, 1000.0, 0.05).unwrap();
        for (i, &(strain, stress, tangent)) in OPENSEES_PATH.iter().enumerate() {
            m.set_trial_strain(strain, 0.0).unwrap();
            assert!(
                (m.stress() - stress).abs() < 1e-9,
                "step {i} strain {strain}: stress {} vs {stress}",
                m.stress()
            );
            // 最后一步 strain=−0.03：试探应力恰落在屈服面（|η| = Fy，浮点刀锋）。
            // 本实现：|η| ≤ Fy → 弹性（切线 E0）；OpenSees 实测因浮点舍入落到外侧（切线 Et）。
            // 边界点上切线不唯一，这里只比应力。
            if i + 1 < OPENSEES_PATH.len() {
                assert!(
                    (m.tangent() - tangent).abs() < 1e-9,
                    "step {i} strain {strain}: tangent {} vs {tangent}",
                    m.tangent()
                );
            }
            m.commit_state().unwrap();
        }
        // 关键内部量：H = bE/(1−b) = 50/0.95
        assert!((m.h() - 0.05 * 1000.0 / 0.95).abs() < 1e-12);
        assert!((m.post_yield_tangent() - 50.0).abs() < 1e-12);
    }

    #[test]
    fn elastic_below_yield_and_initial_tangent() {
        let mut m = Steel01::new(10.0, 1000.0, 0.05).unwrap();
        assert_eq!(m.initial_tangent(), 1000.0);
        assert_eq!(m.type_name(), "Steel01");
        m.set_trial_strain(0.004, 0.0).unwrap();
        assert!((m.stress() - 4.0).abs() < 1e-12);
        assert_eq!(m.tangent(), 1000.0);
        // 恰好到屈服：|η| == Fy → 仍走弹性（切线 E）
        m.set_trial_strain(0.01, 0.0).unwrap();
        assert!((m.stress() - 10.0).abs() < 1e-12);
        assert_eq!(m.tangent(), 1000.0);
        // 再加载 → 塑性
        m.set_trial_strain(0.0105, 0.0).unwrap();
        assert!((m.stress() - (10.0 + 50.0 * 0.0005)).abs() < 1e-12);
        assert_eq!(m.tangent(), 50.0);
    }

    #[test]
    fn perfectly_plastic_when_b_zero() {
        let mut m = Steel01::new(10.0, 1000.0, 0.0).unwrap();
        assert_eq!(m.post_yield_tangent(), 0.0);
        m.set_trial_strain(0.05, 0.0).unwrap();
        assert!((m.stress() - 10.0).abs() < 1e-9);
        assert_eq!(m.tangent(), 0.0);
        m.commit_state().unwrap();
        // 卸载 → 弹性
        m.set_trial_strain(0.04, 0.0).unwrap();
        assert!((m.stress() - (10.0 - 1000.0 * 0.01)).abs() < 1e-9);
        assert_eq!(m.tangent(), 1000.0);
    }

    #[test]
    fn commit_and_revert_restore_state() {
        let mut m = Steel01::new(10.0, 1000.0, 0.05).unwrap();
        m.set_trial_strain(0.02, 0.0).unwrap();
        m.commit_state().unwrap();
        assert!((m.stress() - 10.5).abs() < 1e-12);
        // trial 走远再回滚 → 回到 commit 状态（0.02 / 10.5）
        m.set_trial_strain(0.5, 0.0).unwrap();
        assert!(m.stress() > 30.0);
        m.revert_to_last_commit().unwrap();
        assert!((m.strain() - 0.02).abs() < 1e-15);
        assert!((m.stress() - 10.5).abs() < 1e-12);
        assert_eq!(m.tangent(), 50.0);
        // 回滚后重新加载路径与直接加载一致（塑性状态也被回滚）
        m.set_trial_strain(0.03, 0.0).unwrap();
        assert!((m.stress() - 11.0).abs() < 1e-9);
        // revert_to_start
        m.revert_to_start().unwrap();
        assert_eq!(m.stress(), 0.0);
        assert_eq!(m.tangent(), 1000.0);
        m.set_trial_strain(0.005, 0.0).unwrap();
        assert!((m.stress() - 5.0).abs() < 1e-12);
    }

    #[test]
    fn rejects_bad_parameters_and_inputs() {
        assert!(matches!(
            Steel01::new(f64::NAN, 1000.0, 0.05),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            Steel01::new(10.0, f64::INFINITY, 0.05),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            Steel01::new(0.0, 1000.0, 0.05),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Steel01::new(10.0, -1.0, 0.05),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Steel01::new(10.0, 1000.0, 1.0),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Steel01::new(10.0, 1000.0, -0.01),
            Err(FeaError::BadArgs(_))
        ));
        let mut m = Steel01::new(10.0, 1000.0, 0.05).unwrap();
        assert!(matches!(
            m.set_trial_strain(f64::NAN, 0.0),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            m.set_trial_strain(0.01, f64::NAN),
            Err(FeaError::NonFinite(_))
        ));
    }

    #[test]
    fn clone_box_is_independent() {
        let mut m = Steel01::new(10.0, 1000.0, 0.05).unwrap();
        m.set_trial_strain(0.02, 0.0).unwrap();
        m.commit_state().unwrap();
        let mut c = m.clone_box();
        c.set_trial_strain(0.03, 0.0).unwrap();
        m.set_trial_strain(0.03, 0.0).unwrap();
        assert!((m.stress() - 11.0).abs() < 1e-9);
        c.set_trial_strain(-0.03, 0.0).unwrap();
        assert!(c.stress() < -9.0);
        assert!((m.stress() - 11.0).abs() < 1e-9);
    }
}
