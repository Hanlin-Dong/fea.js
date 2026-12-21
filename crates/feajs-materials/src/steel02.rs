// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Steel02` — Giuffré–Menegotto–Pinto 钢（带 Filippou 型曲率软化，各向同性硬化关闭）。
//!
//! 本构（Menegotto & Pinto 1973；Filippou, Popov & Bertero 1983；曲率参数软化形式
//! `R = R0·(1 − cR1·ξ/(cR2+ξ))` 见 OpenSees 手册 / Giuffrè–Pinto 1970 参数化）：
//! - 参数：`Fy`、`E`、`b`（屈服后切线比）、`R0`（初始过渡曲率，默认 15）、`cR1`（默认 0.925）、
//!   `cR2`（默认 0.15）；`ε_y = Fy/E`
//! - 每条分支（branch）由**反向点** `(ε_r, σ_r)` 与加载方向 `d = ±1` 定义：
//!   - 弹性渐近线（过反向点、斜率 E）与塑性渐近线（斜率 bE、过 `(d·ε_y, d·Fy)`）的交点：
//!     `ε_0 = d·ε_y + (E·ε_r − σ_r)/(E(1−b))`，`σ_0 = σ_r + E(ε_0 − ε_r)`
//!   - `ε* = (ε − ε_r)/(ε_0 − ε_r)`，`σ = σ_r + (σ_0 − σ_r)·[b ε* + (1−b)·ε*/(1+|ε*|^R)^{1/R}]`
//!   - `dσ/dε = [b + (1−b)/(1+|ε*|^R)^{1+1/R}]·(σ_0 − σ_r)/(ε_0 − ε_r)`
//!   - 曲率 `R`：在分支起点由历史的拉/压最大应变 `ε_max / ε_min`（初始化为 `±ε_y`）决定：
//!     `ξ = |ε_m − ε_0|/ε_y`（`ε_m = ε_max` 若 `d = +1`，否则 `ε_min`），`R = R0(1 − cR1 ξ/(cR2+ξ))`
//! - 反向检测：`d_trial = sign(ε − ε_committed)` 与已提交分支方向不同 → 以已提交点
//!   `(ε_c, σ_c)` 为新反向点开启新分支；`ε == ε_committed`（零增量）→ 保持 committed 状态与切线
//!
//! 测试向量：OpenSeesPy 3.8.0 `uniaxialMaterial Steel02 1 60.0 29000.0 0.01`（默认 R0/cR1/cR2）
//! 30 点循环应变路径（应力/切线对到 1e-9；见 `docs/specs/M2-05-materials-nonlinear.md` §1）。

use feajs_core::{FeaError, StateValue, UniaxialMaterial};

#[derive(Clone, Debug)]
pub struct Steel02 {
    fy: f64,
    e0: f64,
    b: f64,
    r0: f64,
    cr1: f64,
    cr2: f64,
    ey: f64,
    // committed 状态
    c_strain: f64,
    c_stress: f64,
    c_tangent: f64,
    c_eps_r: f64,
    c_sig_r: f64,
    c_dir: i8,
    c_r: f64,
    c_eps0: f64,
    c_sig0: f64,
    c_emax: f64,
    c_emin: f64,
    // trial 状态
    t_strain: f64,
    t_stress: f64,
    t_tangent: f64,
    t_eps_r: f64,
    t_sig_r: f64,
    t_dir: i8,
    t_r: f64,
    t_eps0: f64,
    t_sig0: f64,
    t_emax: f64,
    t_emin: f64,
}

impl Steel02 {
    /// `Fy > 0`、`E > 0`、`0 ≤ b < 1`、`R0 > 0`、`cR1 ≥ 0`、`cR2 > 0`（`cR2+ξ` 为分母，ξ 可为 0）；NaN/Inf → `nonFinite`。
    pub fn new(fy: f64, e0: f64, b: f64, r0: f64, cr1: f64, cr2: f64) -> Result<Self, FeaError> {
        for (name, v) in [
            ("Fy", fy),
            ("E", e0),
            ("b", b),
            ("R0", r0),
            ("cR1", cr1),
            ("cR2", cr2),
        ] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("Steel02: {name} = {v}")));
            }
        }
        if fy <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Steel02: Fy must be > 0, got {fy}"
            )));
        }
        if e0 <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Steel02: E must be > 0, got {e0}"
            )));
        }
        if !(0.0..1.0).contains(&b) {
            return Err(FeaError::bad_args(format!(
                "Steel02: b (hardening ratio) must be in [0, 1), got {b}"
            )));
        }
        if r0 <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Steel02: R0 must be > 0, got {r0}"
            )));
        }
        if cr1 < 0.0 || cr2 <= 0.0 {
            // cR2 是 R 退化公式分母项 `cR2 + ξ` 的常数（ξ≥0，首次进入弹塑性分支时 ξ 可为 0）→ 必须 > 0
            return Err(FeaError::bad_args(format!(
                "Steel02: cR1 must be >= 0 and cR2 must be > 0, got cR1={cr1}, cR2={cr2}"
            )));
        }
        let ey = fy / e0;
        Ok(Self {
            fy,
            e0,
            b,
            r0,
            cr1,
            cr2,
            ey,
            c_strain: 0.0,
            c_stress: 0.0,
            c_tangent: e0,
            c_eps_r: 0.0,
            c_sig_r: 0.0,
            c_dir: 0,
            c_r: r0,
            c_eps0: ey,
            c_sig0: fy,
            c_emax: ey,
            c_emin: -ey,
            t_strain: 0.0,
            t_stress: 0.0,
            t_tangent: e0,
            t_eps_r: 0.0,
            t_sig_r: 0.0,
            t_dir: 0,
            t_r: r0,
            t_eps0: ey,
            t_sig0: fy,
            t_emax: ey,
            t_emin: -ey,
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

    pub fn r0(&self) -> f64 {
        self.r0
    }

    pub fn cr1(&self) -> f64 {
        self.cr1
    }

    pub fn cr2(&self) -> f64 {
        self.cr2
    }
}

impl UniaxialMaterial for Steel02 {
    fn type_name(&self) -> &'static str {
        "Steel02"
    }

    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() {
            return Err(FeaError::NonFinite(format!("Steel02: strain = {strain}")));
        }
        if !rate.is_finite() {
            return Err(FeaError::NonFinite(format!("Steel02: rate = {rate}")));
        }
        if strain == self.c_strain {
            // 零增量：保持 committed 状态与切线
            self.t_strain = self.c_strain;
            self.t_stress = self.c_stress;
            self.t_tangent = self.c_tangent;
            self.t_eps_r = self.c_eps_r;
            self.t_sig_r = self.c_sig_r;
            self.t_dir = self.c_dir;
            self.t_r = self.c_r;
            self.t_eps0 = self.c_eps0;
            self.t_sig0 = self.c_sig0;
            self.t_emax = self.c_emax;
            self.t_emin = self.c_emin;
            return Ok(());
        }
        // 以 committed 状态为起点计算 trial
        let d_new: i8 = if strain > self.c_strain { 1 } else { -1 };
        let (mut eps_r, mut sig_r, mut dir, mut r, mut eps0, mut sig0) = (
            self.c_eps_r,
            self.c_sig_r,
            self.c_dir,
            self.c_r,
            self.c_eps0,
            self.c_sig0,
        );
        if self.c_dir == 0 || d_new != self.c_dir {
            // 新分支：反向点 = committed 点
            eps_r = self.c_strain;
            sig_r = self.c_stress;
            dir = d_new;
            eps0 = dir as f64 * self.ey + (self.e0 * eps_r - sig_r) / (self.e0 * (1.0 - self.b));
            sig0 = sig_r + self.e0 * (eps0 - eps_r);
            let em = if dir > 0 { self.c_emax } else { self.c_emin };
            let xi = (em - eps0).abs() / self.ey;
            r = self.r0 * (1.0 - self.cr1 * xi / (self.cr2 + xi));
        }
        let emax = self.c_emax.max(strain);
        let emin = self.c_emin.min(strain);

        let es = (strain - eps_r) / (eps0 - eps_r);
        let a = es.abs();
        let ar = a.powf(r);
        let denom = (1.0 + ar).powf(1.0 / r);
        let sstar = self.b * es + (1.0 - self.b) * es / denom;
        let stress = sig_r + sstar * (sig0 - sig_r);
        let tangent = (self.b + (1.0 - self.b) / (1.0 + ar).powf(1.0 + 1.0 / r)) * (sig0 - sig_r)
            / (eps0 - eps_r);

        self.t_strain = strain;
        self.t_stress = stress;
        self.t_tangent = tangent;
        self.t_eps_r = eps_r;
        self.t_sig_r = sig_r;
        self.t_dir = dir;
        self.t_r = r;
        self.t_eps0 = eps0;
        self.t_sig0 = sig0;
        self.t_emax = emax;
        self.t_emin = emin;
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
        self.c_eps_r = self.t_eps_r;
        self.c_sig_r = self.t_sig_r;
        self.c_dir = self.t_dir;
        self.c_r = self.t_r;
        self.c_eps0 = self.t_eps0;
        self.c_sig0 = self.t_sig0;
        self.c_emax = self.t_emax;
        self.c_emin = self.t_emin;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.t_strain = self.c_strain;
        self.t_stress = self.c_stress;
        self.t_tangent = self.c_tangent;
        self.t_eps_r = self.c_eps_r;
        self.t_sig_r = self.c_sig_r;
        self.t_dir = self.c_dir;
        self.t_r = self.c_r;
        self.t_eps0 = self.c_eps0;
        self.t_sig0 = self.c_sig0;
        self.t_emax = self.c_emax;
        self.t_emin = self.c_emin;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.c_strain = 0.0;
        self.c_stress = 0.0;
        self.c_tangent = self.e0;
        self.c_eps_r = 0.0;
        self.c_sig_r = 0.0;
        self.c_dir = 0;
        self.c_r = self.r0;
        self.c_eps0 = self.ey;
        self.c_sig0 = self.fy;
        self.c_emax = self.ey;
        self.c_emin = -self.ey;
        self.revert_to_last_commit()
    }

    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        let state = |strain: f64,
                     stress: f64,
                     tangent: f64,
                     eps_r: f64,
                     sig_r: f64,
                     dir: i8,
                     r: f64,
                     eps0: f64,
                     sig0: f64,
                     emax: f64,
                     emin: f64| {
            StateValue::obj(vec![
                ("strain", StateValue::num(strain)),
                ("stress", StateValue::num(stress)),
                ("tangent", StateValue::num(tangent)),
                ("epsR", StateValue::num(eps_r)),
                ("sigR", StateValue::num(sig_r)),
                ("dir", StateValue::int(dir as i64)),
                ("r", StateValue::num(r)),
                ("eps0", StateValue::num(eps0)),
                ("sig0", StateValue::num(sig0)),
                ("epsMax", StateValue::num(emax)),
                ("epsMin", StateValue::num(emin)),
            ])
        };
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("Steel02")),
            ("Fy", StateValue::num(self.fy)),
            ("E", StateValue::num(self.e0)),
            ("b", StateValue::num(self.b)),
            ("R0", StateValue::num(self.r0)),
            ("cR1", StateValue::num(self.cr1)),
            ("cR2", StateValue::num(self.cr2)),
            (
                "state",
                StateValue::obj(vec![
                    (
                        "commit",
                        state(
                            self.c_strain,
                            self.c_stress,
                            self.c_tangent,
                            self.c_eps_r,
                            self.c_sig_r,
                            self.c_dir,
                            self.c_r,
                            self.c_eps0,
                            self.c_sig0,
                            self.c_emax,
                            self.c_emin,
                        ),
                    ),
                    (
                        "trial",
                        state(
                            self.t_strain,
                            self.t_stress,
                            self.t_tangent,
                            self.t_eps_r,
                            self.t_sig_r,
                            self.t_dir,
                            self.t_r,
                            self.t_eps0,
                            self.t_sig0,
                            self.t_emax,
                            self.t_emin,
                        ),
                    ),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "Steel02 snapshot",
            &["type", "Fy", "E", "b", "R0", "cR1", "cR2", "state"],
        )?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys("Steel02 state", &["commit", "trial"])?;
        let c = st.req_obj("commit")?;
        let t = st.req_obj("trial")?;
        let state_keys = [
            "strain", "stress", "tangent", "epsR", "sigR", "dir", "r", "eps0", "sig0", "epsMax",
            "epsMin",
        ];
        c.check_known_keys("Steel02 commit state", &state_keys)?;
        t.check_known_keys("Steel02 trial state", &state_keys)?;
        let dir_from_state = |v: &StateValue, what: &str| -> Result<i8, FeaError> {
            let dir = v.req_i32("dir")?;
            if !matches!(dir, -1..=1) {
                return Err(FeaError::bad_args(format!(
                    "Steel02 snapshot: {what} dir must be -1, 0 or 1, got {dir}"
                )));
            }
            Ok(dir as i8)
        };
        self.c_strain = c.req_f64("strain")?;
        self.c_stress = c.req_f64("stress")?;
        self.c_tangent = c.req_f64("tangent")?;
        self.c_eps_r = c.req_f64("epsR")?;
        self.c_sig_r = c.req_f64("sigR")?;
        self.c_dir = dir_from_state(c, "commit")?;
        self.c_r = c.req_f64("r")?;
        self.c_eps0 = c.req_f64("eps0")?;
        self.c_sig0 = c.req_f64("sig0")?;
        self.c_emax = c.req_f64("epsMax")?;
        self.c_emin = c.req_f64("epsMin")?;
        self.t_strain = t.req_f64("strain")?;
        self.t_stress = t.req_f64("stress")?;
        self.t_tangent = t.req_f64("tangent")?;
        self.t_eps_r = t.req_f64("epsR")?;
        self.t_sig_r = t.req_f64("sigR")?;
        self.t_dir = dir_from_state(t, "trial")?;
        self.t_r = t.req_f64("r")?;
        self.t_eps0 = t.req_f64("eps0")?;
        self.t_sig0 = t.req_f64("sig0")?;
        self.t_emax = t.req_f64("epsMax")?;
        self.t_emin = t.req_f64("epsMin")?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// OpenSeesPy 3.8.0 `uniaxialMaterial Steel02 1 60.0 29000.0 0.01`（默认 R0=15,cR1=0.925,cR2=0.15）
    /// 实测 30 点循环路径（逐点 commit）：(strain, stress, tangent)。
    const PATH: [(f64, f64, f64); 30] = [
        (0.0005, 14.5, 29000.0),
        (0.001, 28.9999648732, 28999.4379759597),
        (0.0015, 43.4770253915, 28755.9156045560),
        (0.002, 56.2255159900, 17664.2059106752),
        (0.003, 60.2549928921, 364.8840592563),
        (0.004, 60.5597990526, 290.7535322841),
        (0.006, 61.1399995411, 290.0011472688),
        (0.008, 61.7199999939, 290.0000114986),
        (0.006, 10.7452537429, 20173.3487305708),
        (0.004, -19.1434778746, 10559.3403230319),
        (0.002, -34.7055821173, 5616.4097413781),
        (0.0, -43.3116486613, 3269.9560771256),
        (-0.001, -46.2207686947, 2586.1614838814),
        (-0.002, -48.5466279475, 2091.3672939788),
        (-0.003, -50.4465656837, 1726.4164400269),
        (-0.004, -52.0296086441, 1452.3280553266),
        (-0.006, -54.5312276700, 1080.6778416424),
        (-0.008, -56.4458884311, 851.3251262809),
        (-0.004, 16.0464974068, 9130.9449610223),
        (-0.001, 34.5984480700, 4120.2697812276),
        (0.002, 43.7705763374, 2266.3766232679),
        (0.005, 49.1907486203, 1446.4306118820),
        (0.008, 52.8409428369, 1029.5942606250),
        (0.010, 54.7201510572, 859.8002582425),
        (0.004, -29.2674497767, 5076.4486502486),
        (0.0, -42.7663331793, 2237.6895392138),
        (-0.004, -49.5075370473, 1280.2556216305),
        (-0.008, -53.7044638858, 869.0200814692),
        (-0.010, -55.3165655597, 749.4973967335),
        (-0.012, -56.7235278682, 661.7864558185),
    ];

    #[test]
    fn matches_opensees_steel02_path() {
        let mut m = Steel02::new(60.0, 29000.0, 0.01, 15.0, 0.925, 0.15).unwrap();
        for (i, &(strain, stress, tangent)) in PATH.iter().enumerate() {
            m.set_trial_strain(strain, 0.0).unwrap();
            assert!(
                (m.stress() - stress).abs() < 1e-8,
                "step {i} ε={strain}: σ {} vs {stress}",
                m.stress()
            );
            let rel_t = (m.tangent() - tangent).abs() / tangent.abs().max(1.0);
            assert!(
                rel_t < 1e-8,
                "step {i} ε={strain}: Et {} vs {tangent}",
                m.tangent()
            );
            m.commit_state().unwrap();
        }
    }

    #[test]
    fn monotonic_envelope_and_initial_tangent() {
        let mut m = Steel02::new(60.0, 29000.0, 0.01, 15.0, 0.925, 0.15).unwrap();
        assert_eq!(m.initial_tangent(), 29000.0);
        assert_eq!(m.type_name(), "Steel02");
        // 单调：渐进到 b·E
        m.set_trial_strain(0.05, 0.0).unwrap();
        let expected_asym = 0.01 * 29000.0 * 0.05 + 0.99 * 60.0;
        assert!(
            (m.stress() - expected_asym).abs() < 0.2,
            "σ = {}",
            m.stress()
        );
        assert!((m.tangent() - 290.0).abs() < 30.0);
        // 小应变弹性
        m.revert_to_start().unwrap();
        m.set_trial_strain(0.0002, 0.0).unwrap();
        assert!((m.stress() - 5.8).abs() < 1e-9);
        assert!((m.tangent() - 29000.0).abs() < 1e-6);
    }

    #[test]
    fn zero_increment_keeps_committed_state() {
        // OpenSees 实测：同一应变重复 setStrain → 应力/切线不变
        let mut m = Steel02::new(60.0, 29000.0, 0.01, 15.0, 0.925, 0.15).unwrap();
        m.set_trial_strain(0.008, 0.0).unwrap();
        m.commit_state().unwrap();
        let (s, t) = (m.stress(), m.tangent());
        m.set_trial_strain(0.008, 0.0).unwrap();
        assert_eq!(m.stress(), s);
        assert_eq!(m.tangent(), t);
        // 反向卸载到 0.006 再回到 0.007（再反向）→ 与 OpenSees 探针一致：39.7235138471
        m.set_trial_strain(0.006, 0.0).unwrap();
        assert!((m.stress() - 10.7452537429).abs() < 1e-8);
        m.commit_state().unwrap();
        m.set_trial_strain(0.007, 0.0).unwrap();
        assert!(
            (m.stress() - 39.7235138471).abs() < 1e-8,
            "σ = {}",
            m.stress()
        );
        assert!((m.tangent() - 28785.8650302256).abs() < 1e-3);
    }

    #[test]
    fn commit_revert_and_errors() {
        let mut m = Steel02::new(60.0, 29000.0, 0.01, 15.0, 0.925, 0.15).unwrap();
        m.set_trial_strain(0.008, 0.0).unwrap();
        m.commit_state().unwrap();
        m.set_trial_strain(-0.004, 0.0).unwrap();
        assert!(m.stress() < 0.0);
        m.revert_to_last_commit().unwrap();
        assert_eq!(m.strain(), 0.008);
        assert!((m.stress() - 61.7199999939).abs() < 1e-6);
        // 回滚后走同一路径结果一致
        m.set_trial_strain(0.006, 0.0).unwrap();
        assert!((m.stress() - 10.7452537429).abs() < 1e-6);
        m.revert_to_start().unwrap();
        assert_eq!(m.stress(), 0.0);
        assert_eq!(m.tangent(), 29000.0);

        assert!(matches!(
            Steel02::new(f64::NAN, 29000.0, 0.01, 15.0, 0.925, 0.15),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            Steel02::new(-60.0, 29000.0, 0.01, 15.0, 0.925, 0.15),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Steel02::new(60.0, 0.0, 0.01, 15.0, 0.925, 0.15),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Steel02::new(60.0, 29000.0, 1.0, 15.0, 0.925, 0.15),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Steel02::new(60.0, 29000.0, 0.01, 0.0, 0.925, 0.15),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            Steel02::new(60.0, 29000.0, 0.01, 15.0, -0.1, 0.15),
            Err(FeaError::BadArgs(_))
        ));
        let mut m = Steel02::new(60.0, 29000.0, 0.01, 15.0, 0.925, 0.15).unwrap();
        assert!(matches!(
            m.set_trial_strain(f64::NAN, 0.0),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            m.set_trial_strain(0.001, f64::INFINITY),
            Err(FeaError::NonFinite(_))
        ));
    }

    #[test]
    fn clone_box_is_independent() {
        let mut m = Steel02::new(60.0, 29000.0, 0.01, 15.0, 0.925, 0.15).unwrap();
        m.set_trial_strain(0.008, 0.0).unwrap();
        m.commit_state().unwrap();
        let mut c = m.clone_box();
        c.set_trial_strain(0.006, 0.0).unwrap();
        m.set_trial_strain(0.006, 0.0).unwrap();
        assert!((m.stress() - 10.7452537429).abs() < 1e-6);
        c.set_trial_strain(-0.004, 0.0).unwrap();
        assert!(c.stress() < 0.0);
        // 原对象已提交到 0.008 → 再卸载结果不变
        m.set_trial_strain(0.006, 0.0).unwrap();
        assert!((m.stress() - 10.7452537429).abs() < 1e-6);
    }
}
