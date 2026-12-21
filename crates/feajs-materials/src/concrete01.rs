// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Concrete01` — 单轴 Kent–Scott–Park 混凝土（无受拉；线性卸载/再加载，刚度按 Karsan–Jirsa 退化）。
//!
//! 公式出处（clean-room）：Kent & Park (1971)；Scott, Park & Priestley (1982) 的修正 Kent–Park 包络；
//! Karsan & Jirsa (1969), *Behavior of Concrete under Compressive Loadings*, ASCE J. Struct. Div. 95(ST12)
//! 的残余塑性应变经验式（卸载/再加载为过 `(ε_end, 0)` 的直线）。
//! 黑盒对照：OpenSeesPy 3.8.0 `uniaxialMaterial Concrete01`（见 `docs/specs/M2-03-*.md`）。
//!
//! 状态（committed / trial 两份）：`strain, stress, tangent, min_strain, unload_slope, end_strain`。

use feajs_core::{FeaError, StateValue, UniaxialMaterial};

#[derive(Clone, Debug)]
pub struct Concrete01 {
    fpc: f64,
    epsc0: f64,
    fpcu: f64,
    epscu: f64,
    ec0: f64, // 初始切线 2·fpc/epsc0
    // committed
    c_strain: f64,
    c_stress: f64,
    c_tangent: f64,
    c_min_strain: f64,
    c_unload_slope: f64,
    c_end_strain: f64,
    // trial
    t_strain: f64,
    t_stress: f64,
    t_tangent: f64,
    t_min_strain: f64,
    t_unload_slope: f64,
    t_end_strain: f64,
}

impl Concrete01 {
    /// 参数校验：全部有限；`fpc < 0`、`epsc0 < 0`、`fpcu ≤ 0`、`epscu < epsc0`。
    pub fn new(fpc: f64, epsc0: f64, fpcu: f64, epscu: f64) -> Result<Self, FeaError> {
        for (name, v) in [
            ("fpc", fpc),
            ("epsc0", epsc0),
            ("fpcu", fpcu),
            ("epscu", epscu),
        ] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("Concrete01: {name} = {v}")));
            }
        }
        if fpc >= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete01: fpc must be < 0 (compression negative), got {fpc}"
            )));
        }
        if epsc0 >= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete01: epsc0 must be < 0, got {epsc0}"
            )));
        }
        if fpcu > 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete01: fpcu must be <= 0, got {fpcu}"
            )));
        }
        if epscu >= epsc0 {
            return Err(FeaError::bad_args(format!(
                "Concrete01: epscu must be < epsc0 ({epsc0}), got {epscu}"
            )));
        }
        let ec0 = 2.0 * fpc / epsc0;
        Ok(Self {
            fpc,
            epsc0,
            fpcu,
            epscu,
            ec0,
            c_strain: 0.0,
            c_stress: 0.0,
            c_tangent: ec0,
            c_min_strain: 0.0,
            c_unload_slope: ec0,
            c_end_strain: 0.0,
            t_strain: 0.0,
            t_stress: 0.0,
            t_tangent: ec0,
            t_min_strain: 0.0,
            t_unload_slope: ec0,
            t_end_strain: 0.0,
        })
    }

    pub fn fpc(&self) -> f64 {
        self.fpc
    }
    pub fn epsc0(&self) -> f64 {
        self.epsc0
    }
    pub fn fpcu(&self) -> f64 {
        self.fpcu
    }
    pub fn epscu(&self) -> f64 {
        self.epscu
    }

    /// 包络（单调受压）：返回 `(σ, E_t)`。
    fn envelope(&self, strain: f64) -> (f64, f64) {
        if strain > self.epsc0 {
            // 抛物线上升段：σ = fpc (2η − η²)，η = ε/epsc0
            let eta = strain / self.epsc0;
            (self.fpc * (2.0 * eta - eta * eta), self.ec0 * (1.0 - eta))
        } else if strain > self.epscu {
            // 线性下降段：(epsc0, fpc) → (epscu, fpcu)
            let tan = (self.fpc - self.fpcu) / (self.epsc0 - self.epscu);
            (self.fpc + tan * (strain - self.epsc0), tan)
        } else {
            // 残余平台
            (self.fpcu, 0.0)
        }
    }

    /// 由（新的）最小受压应变点 `(min_strain, stress)` 计算卸载/再加载状态：
    /// `(end_strain, unload_slope)`。
    fn unload_state(&self, min_strain: f64, stress: f64) -> (f64, f64) {
        // Karsan–Jirsa 残余塑性应变（超出 epscu 时按 epscu 取值）
        let temp_strain = if min_strain < self.epscu {
            self.epscu
        } else {
            min_strain
        };
        let eta = temp_strain / self.epsc0;
        let ratio = if eta < 2.0 {
            0.145 * eta * eta + 0.13 * eta
        } else {
            0.707 * (eta - 2.0) + 0.834
        };
        let end = ratio * self.epsc0;
        let temp1 = min_strain - end; // 负
        let temp2 = stress / self.ec0; // 负
        if temp1 > -f64::EPSILON {
            // 几乎没进入塑性：弹性卸载
            (end, self.ec0)
        } else if temp1 <= temp2 {
            // 直线 (min_strain, stress) → (end, 0)
            (end, stress / temp1)
        } else {
            // 以初始切线 ec0 卸载
            (min_strain - temp2, self.ec0)
        }
    }
}

impl UniaxialMaterial for Concrete01 {
    fn type_name(&self) -> &'static str {
        "Concrete01"
    }

    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "Concrete01: strain = {strain}"
            )));
        }
        if !rate.is_finite() {
            return Err(FeaError::NonFinite(format!("Concrete01: rate = {rate}")));
        }
        self.t_strain = strain;
        if strain > 0.0 {
            // 无受拉强度
            self.t_stress = 0.0;
            self.t_tangent = 0.0;
            return Ok(());
        }
        let d_strain = strain - self.c_strain;
        let temp_stress = self.c_stress + self.c_unload_slope * d_strain;

        if d_strain <= 0.0 {
            // 进一步受压（或在同一点）
            self.t_min_strain = self.c_min_strain;
            self.t_end_strain = self.c_end_strain;
            self.t_unload_slope = self.c_unload_slope;
            if strain <= self.t_min_strain {
                // 新最小受压应变点：走包络，再更新卸载线
                self.t_min_strain = strain;
                let (sig, tan) = self.envelope(strain);
                self.t_stress = sig;
                self.t_tangent = tan;
                let (end, slope) = self.unload_state(strain, sig);
                self.t_end_strain = end;
                self.t_unload_slope = slope;
            } else if strain <= self.t_end_strain {
                self.t_tangent = self.t_unload_slope;
                self.t_stress = self.t_tangent * (strain - self.t_end_strain);
            } else {
                self.t_stress = 0.0;
                self.t_tangent = 0.0;
            }
            // 沿旧卸载线若应力更高则取旧线（再加载早期）
            if temp_stress > self.t_stress {
                self.t_stress = temp_stress;
                self.t_tangent = self.c_unload_slope;
            }
        } else if temp_stress <= 0.0 {
            // 向受拉方向卸载
            self.t_stress = temp_stress;
            self.t_tangent = self.c_unload_slope;
            self.t_min_strain = self.c_min_strain;
            self.t_end_strain = self.c_end_strain;
            self.t_unload_slope = self.c_unload_slope;
        } else {
            // 进入受拉区
            self.t_stress = 0.0;
            self.t_tangent = 0.0;
            self.t_min_strain = self.c_min_strain;
            self.t_end_strain = self.c_end_strain;
            self.t_unload_slope = self.c_unload_slope;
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
        self.ec0
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.c_strain = self.t_strain;
        self.c_stress = self.t_stress;
        self.c_tangent = self.t_tangent;
        self.c_min_strain = self.t_min_strain;
        self.c_unload_slope = self.t_unload_slope;
        self.c_end_strain = self.t_end_strain;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.t_strain = self.c_strain;
        self.t_stress = self.c_stress;
        self.t_tangent = self.c_tangent;
        self.t_min_strain = self.c_min_strain;
        self.t_unload_slope = self.c_unload_slope;
        self.t_end_strain = self.c_end_strain;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.c_strain = 0.0;
        self.c_stress = 0.0;
        self.c_tangent = self.ec0;
        self.c_min_strain = 0.0;
        self.c_unload_slope = self.ec0;
        self.c_end_strain = 0.0;
        self.revert_to_last_commit()
    }

    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        let state = |strain: f64,
                     stress: f64,
                     tangent: f64,
                     min_strain: f64,
                     unload_slope: f64,
                     end_strain: f64| {
            StateValue::obj(vec![
                ("strain", StateValue::num(strain)),
                ("stress", StateValue::num(stress)),
                ("tangent", StateValue::num(tangent)),
                ("minStrain", StateValue::num(min_strain)),
                ("unloadSlope", StateValue::num(unload_slope)),
                ("endStrain", StateValue::num(end_strain)),
            ])
        };
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("Concrete01")),
            ("fpc", StateValue::num(self.fpc)),
            ("epsc0", StateValue::num(self.epsc0)),
            ("fpcu", StateValue::num(self.fpcu)),
            ("epsU", StateValue::num(self.epscu)),
            (
                "state",
                StateValue::obj(vec![
                    (
                        "commit",
                        state(
                            self.c_strain,
                            self.c_stress,
                            self.c_tangent,
                            self.c_min_strain,
                            self.c_unload_slope,
                            self.c_end_strain,
                        ),
                    ),
                    (
                        "trial",
                        state(
                            self.t_strain,
                            self.t_stress,
                            self.t_tangent,
                            self.t_min_strain,
                            self.t_unload_slope,
                            self.t_end_strain,
                        ),
                    ),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "Concrete01 snapshot",
            &["type", "fpc", "epsc0", "fpcu", "epsU", "state"],
        )?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys("Concrete01 state", &["commit", "trial"])?;
        let c = st.req_obj("commit")?;
        let t = st.req_obj("trial")?;
        let state_keys = [
            "strain",
            "stress",
            "tangent",
            "minStrain",
            "unloadSlope",
            "endStrain",
        ];
        c.check_known_keys("Concrete01 commit state", &state_keys)?;
        t.check_known_keys("Concrete01 trial state", &state_keys)?;
        self.c_strain = c.req_f64("strain")?;
        self.c_stress = c.req_f64("stress")?;
        self.c_tangent = c.req_f64("tangent")?;
        self.c_min_strain = c.req_f64("minStrain")?;
        self.c_unload_slope = c.req_f64("unloadSlope")?;
        self.c_end_strain = c.req_f64("endStrain")?;
        self.t_strain = t.req_f64("strain")?;
        self.t_stress = t.req_f64("stress")?;
        self.t_tangent = t.req_f64("tangent")?;
        self.t_min_strain = t.req_f64("minStrain")?;
        self.t_unload_slope = t.req_f64("unloadSlope")?;
        self.t_end_strain = t.req_f64("endStrain")?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// OpenSeesPy 3.8.0 `uniaxialMaterial Concrete01 1 -4.0 -0.002 -0.5 -0.02` 实测路径
    /// （逐点 commit）：(strain, stress, tangent)。probe 打印 6/4 位小数 → 容差 2e-5 / 2e-3。
    const OPENSEES_PATH: [(f64, f64, f64); 29] = [
        (-0.0005, -1.750000, 3000.0),
        (-0.001, -3.000000, 2000.0),
        (-0.0015, -3.750000, 1000.0),
        (-0.002, -4.000000, -194.4444),
        (-0.003, -3.805556, -194.4444),
        (-0.005, -3.416667, -194.4444),
        (-0.01, -2.444444, -194.4444),
        (-0.02, -0.500000, 0.0),
        (-0.03, -0.500000, 0.0),
        (-0.018, -0.147474, 29.3772),
        (-0.012, 0.0, 0.0),
        (-0.006, 0.0, 0.0),
        (-0.003, 0.0, 0.0),
        (-0.001, 0.0, 0.0),
        (-0.0005, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (-0.001, 0.0, 0.0),
        (-0.002, 0.0, 0.0),
        (-0.004, 0.0, 0.0),
        (-0.008, 0.0, 0.0),
        (-0.015, -0.059342, 29.3772),
        (-0.025, -0.353114, 29.3772),
        (-0.02, -0.206228, 29.3772),
        (-0.01, 0.0, 0.0),
        (-0.002, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (0.001, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (-0.0002, 0.0, 0.0),
    ];

    #[test]
    fn matches_opensees_concrete01_strain_path() {
        let mut m = Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap();
        assert_eq!(m.initial_tangent(), 4000.0);
        for (i, &(strain, stress, tangent)) in OPENSEES_PATH.iter().enumerate() {
            m.set_trial_strain(strain, 0.0).unwrap();
            assert!(
                (m.stress() - stress).abs() < 2e-5,
                "step {i} strain {strain}: stress {} vs {stress}",
                m.stress()
            );
            assert!(
                (m.tangent() - tangent).abs() < 2e-3,
                "step {i} strain {strain}: tangent {} vs {tangent}",
                m.tangent()
            );
            m.commit_state().unwrap();
        }
    }

    #[test]
    fn envelope_envelope_values() {
        let m = Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap();
        // 抛物线：fpc*(2η−η²)
        let (s, t) = m.envelope(-0.0005); // η=0.25
        assert!((s + 1.75).abs() < 1e-12);
        assert!((t - 3000.0).abs() < 1e-9);
        // 峰值
        let (s, t) = m.envelope(-0.002);
        assert!((s + 4.0).abs() < 1e-12);
        assert!((t + 194.44444444444443).abs() < 1e-9);
        // 下降段
        let (s, _) = m.envelope(-0.011);
        assert!((s + 4.0 - 194.44444444444443 * 0.009).abs() < 1e-9);
        // 平台
        let (s, t) = m.envelope(-0.05);
        assert_eq!(s, -0.5);
        assert_eq!(t, 0.0);
    }

    #[test]
    fn no_tension_and_reversals() {
        let mut m = Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap();
        m.set_trial_strain(0.002, 0.0).unwrap();
        assert_eq!(m.stress(), 0.0);
        assert_eq!(m.tangent(), 0.0);
        // 受压 → 卸载到 0 → 再加载回包络
        let mut m = Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap();
        m.set_trial_strain(-0.005, 0.0).unwrap();
        let s_min = m.stress();
        m.commit_state().unwrap();
        m.set_trial_strain(-0.0025, 0.0).unwrap();
        let s_unload = m.stress();
        assert!(s_unload > s_min && s_unload < 0.0);
        // 再加载到更负的应变 → 回到包络
        m.set_trial_strain(-0.006, 0.0).unwrap();
        assert!((m.stress() - (-3.2222222222222224)).abs() < 1e-9);
    }

    #[test]
    fn commit_revert_and_reset() {
        let mut m = Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap();
        m.set_trial_strain(-0.005, 0.0).unwrap();
        m.commit_state().unwrap();
        let s_c = m.stress();
        m.set_trial_strain(0.001, 0.0).unwrap();
        assert_eq!(m.stress(), 0.0);
        m.revert_to_last_commit().unwrap();
        assert!((m.strain() + 0.005).abs() < 1e-15);
        assert!((m.stress() - s_c).abs() < 1e-12);
        m.revert_to_start().unwrap();
        assert_eq!(m.stress(), 0.0);
        assert_eq!(m.tangent(), 4000.0);
        m.set_trial_strain(-0.0005, 0.0).unwrap();
        assert!((m.stress() + 1.75).abs() < 1e-12);
    }

    #[test]
    fn rejects_bad_parameters_and_inputs() {
        assert!(matches!(
            Concrete01::new(f64::NAN, -0.002, -0.5, -0.02),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            Concrete01::new(4.0, -0.002, -0.5, -0.02),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Concrete01::new(-4.0, 0.002, -0.5, -0.02),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Concrete01::new(-4.0, -0.002, 0.5, -0.02),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Concrete01::new(-4.0, -0.002, -0.5, -0.001),
            Err(FeaError::BadArgs(_))
        ));
        let mut m = Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap();
        assert!(matches!(
            m.set_trial_strain(f64::NAN, 0.0),
            Err(FeaError::NonFinite(_))
        ));
    }

    #[test]
    fn clone_box_is_independent() {
        let mut m = Concrete01::new(-4.0, -0.002, -0.5, -0.02).unwrap();
        m.set_trial_strain(-0.01, 0.0).unwrap();
        m.commit_state().unwrap();
        let mut c = m.clone_box();
        c.set_trial_strain(-0.03, 0.0).unwrap();
        m.set_trial_strain(0.0, 0.0).unwrap();
        assert!((c.stress() + 0.5).abs() < 1e-9);
        assert_eq!(m.stress(), 0.0);
    }
}
