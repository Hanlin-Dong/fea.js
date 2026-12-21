// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Elastic` — 线弹性单轴材料：σ = E·ε。
//!
//! 公式出处：Hooke 定律；见 `docs/specs/M1-01-truss-elastic-static.md` §2.1。

use feajs_core::{FeaError, StateValue, UniaxialMaterial};

/// 线弹性单轴材料（参数 `E`）。
#[derive(Clone, Debug)]
pub struct Elastic {
    e: f64,
    trial_strain: f64,
    commit_strain: f64,
}

impl Elastic {
    /// `E` 必须有限且 > 0（否则 `nonFinite` / `badArgs`）。
    pub fn new(e: f64) -> Result<Self, FeaError> {
        if !e.is_finite() {
            return Err(FeaError::NonFinite(format!("Elastic: E = {e}")));
        }
        if e <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Elastic: E must be > 0, got {e}"
            )));
        }
        Ok(Self {
            e,
            trial_strain: 0.0,
            commit_strain: 0.0,
        })
    }

    /// 弹性模量。
    pub fn e(&self) -> f64 {
        self.e
    }
}

impl UniaxialMaterial for Elastic {
    fn type_name(&self) -> &'static str {
        "Elastic"
    }

    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() {
            return Err(FeaError::NonFinite(format!("Elastic: strain = {strain}")));
        }
        if !rate.is_finite() {
            return Err(FeaError::NonFinite(format!("Elastic: rate = {rate}")));
        }
        self.trial_strain = strain;
        Ok(())
    }

    fn strain(&self) -> f64 {
        self.trial_strain
    }

    fn stress(&self) -> f64 {
        self.e * self.trial_strain
    }

    fn tangent(&self) -> f64 {
        self.e
    }

    fn initial_tangent(&self) -> f64 {
        self.e
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.commit_strain = self.trial_strain;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.trial_strain = self.commit_strain;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.trial_strain = 0.0;
        self.commit_strain = 0.0;
        Ok(())
    }

    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("Elastic")),
            ("E", StateValue::num(self.e)),
            (
                "state",
                StateValue::obj(vec![
                    ("trialStrain", StateValue::num(self.trial_strain)),
                    ("commitStrain", StateValue::num(self.commit_strain)),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys("Elastic snapshot", &["type", "E", "state"])?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys("Elastic state", &["trialStrain", "commitStrain"])?;
        self.trial_strain = st.req_f64("trialStrain")?;
        self.commit_strain = st.req_f64("commitStrain")?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linear_stress_tangent() {
        let mut m = Elastic::new(3000.0).unwrap();
        assert_eq!(m.type_name(), "Elastic");
        m.set_trial_strain(0.002, 0.0).unwrap();
        assert_eq!(m.strain(), 0.002);
        assert_eq!(m.stress(), 6.0);
        assert_eq!(m.tangent(), 3000.0);
        assert_eq!(m.initial_tangent(), 3000.0);
    }

    #[test]
    fn state_commit_and_revert() {
        let mut m = Elastic::new(100.0).unwrap();
        m.set_trial_strain(0.5, 0.0).unwrap();
        m.commit_state().unwrap();
        m.set_trial_strain(9.0, 0.0).unwrap();
        m.revert_to_last_commit().unwrap();
        assert_eq!(m.strain(), 0.5);
        m.revert_to_start().unwrap();
        assert_eq!(m.strain(), 0.0);
        m.revert_to_last_commit().unwrap();
        assert_eq!(m.strain(), 0.0, "start also resets the committed state");
    }

    #[test]
    fn rejects_bad_parameters() {
        assert!(matches!(
            Elastic::new(f64::NAN),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            Elastic::new(f64::INFINITY),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(Elastic::new(0.0), Err(FeaError::BadArgs(_))));
        assert!(matches!(Elastic::new(-1.0), Err(FeaError::BadArgs(_))));

        let mut m = Elastic::new(100.0).unwrap();
        assert!(matches!(
            m.set_trial_strain(f64::NAN, 0.0),
            Err(FeaError::NonFinite(_))
        ));
    }

    #[test]
    fn clone_box_is_independent() {
        let mut m = Elastic::new(10.0).unwrap();
        m.set_trial_strain(0.1, 0.0).unwrap();
        let mut c = m.clone_box();
        c.set_trial_strain(0.9, 0.0).unwrap();
        assert_eq!(m.strain(), 0.1);
        assert_eq!(c.strain(), 0.9);
    }
}
