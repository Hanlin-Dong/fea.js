// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Concrete04` — 单轴 Popovics 混凝土：Popovics (1973) 受压包络 + Karsan–Jirsa (1969)
//! 线性卸载/再加载刚度退化 + 指数衰减受拉软化（M7-03）。
//!
//! 公式出处（clean-room，公开文献）：Popovics (1973), *A Numerical Approach to the Complete
//! Stress-Strain Curve of Concrete*, Mag. Concrete Res. 25(83)；Karsan & Jirsa (1969),
//! *Behavior of Concrete under Compressive Loadings*, ASCE J. Struct. Div. 95(ST12)（残余
//! 塑性应变经验式与线性卸载/再加载）；OpenSees 手册 *Concrete04 — Popovics Concrete Material*
//! 对指数受拉段与 `beta` 的定义（`etu` 处残余拉应力 = `beta·ft`）。
//!
//! 公式（参数 `fpc<0, epsc0<0, epscu<epsc0, Ec0>0, ft>=0, etu>=0, 0<beta<=1`）：
//! ```text
//! r = Ec0 / (Ec0 - fpc/epsc0)                 （Popovics 曲线形状参数）
//! 受压包络 x = ε/epsc0 (>0):
//!   σ = fpc·r·x / (r - 1 + x^r)
//!   E_t = (fpc/epsc0)·r·(r-1)·(1 - x^r) / (r - 1 + x^r)^2
//! 受压卸载/再加载（Karsan–Jirsa）：
//!   η = ε_min/epsc0；η<2: ρ=0.145η²+0.13η，η≥2: ρ=0.707(η-2)+0.834
//!   ε_p = ρ·epsc0，E_un = min(σ_min/(ε_min - ε_p), Ec0)
//!   若 E_un 被 Ec0 截断（峰前早期卸载），有效 ε_p = ε_min - σ_min/Ec0
//!   线性段 ε_min ≥ ε ≤ ε_p：σ = E_un(ε - ε_p)；ε_p < ε < 0 间隙 σ=0
//! 受拉包络（ε > 0）：
//!   ε_cr = ft/Ec0；ε ≤ ε_cr: σ = Ec0·ε；ε_cr < ε ≤ etu:
//!   σ = ft·beta^((ε-ε_cr)/(etu-ε_cr))，E_t = σ·ln(beta)/(etu-ε_cr)；ε > etu 受拉失效（后续受拉为 0）
//! 受拉卸载/再加载：过原点的割线 σ = (σ_tmax/ε_tmax)·ε（ε < ε_tmax），ε ≥ ε_tmax 回到包络。
//! ```
//! 额外规则（OpenSees 3.8.0 黑盒实测）：`ε < epscu` 触发压碎（此后受压恒 0，受拉仍可用）；
//! `ε > etu` 触发受拉失效（此后受拉恒 0，受压仍可用）；仅 `ft>0` 时启用受拉（`ft=0` 不置失效）；
//! `ε == 0` 的切线按进入方向与历史状态取（见 `set_trial_strain`）；零增量按 OpenSees 的
//! `|Δε| < DBL_EPSILON`（= `f64::EPSILON`）判定：保持 committed 状态与 trial 应变/切线。
//! 注意 OpenSees 3.8.0 会把正的 `fpc/epsc0/epscu` 静默取负、且不做值域校验；fea.js 按上述
//! 物理域以 `bad_args` 拒绝（差异见 `docs/specs/M7-03-*.md`）。
//!
//! 黑盒对拍：`oracle/cases/M7_materials_concrete04.py` → `tests/golden/M7_materials_concrete04.json`
//! （OpenSeesPy 3.8.0；多组参数/受拉/卸载/压碎/受拉失效路径）。

use feajs_core::{FeaError, StateValue, UniaxialMaterial};

#[derive(Clone, Debug)]
struct C04State {
    strain: f64,
    stress: f64,
    tangent: f64,
    min_strain: f64,
    min_stress: f64,
    eps_p: f64,
    crushed: bool,
    tmax_strain: f64,
    tmax_stress: f64,
    tfailed: bool,
}

impl C04State {
    fn initial(ec0: f64) -> Self {
        Self {
            strain: 0.0,
            stress: 0.0,
            tangent: ec0,
            min_strain: 0.0,
            min_stress: 0.0,
            eps_p: 0.0,
            crushed: false,
            tmax_strain: 0.0,
            tmax_stress: 0.0,
            tfailed: false,
        }
    }
}

/// `Concrete04` 单轴混凝土（Popovics + Karsan–Jirsa + 指数受拉软化）。
#[derive(Clone, Debug)]
pub struct Concrete04 {
    // 参数
    fpc: f64,
    epsc0: f64,
    epscu: f64,
    ec0: f64,
    ft: f64,
    etu: f64,
    beta: f64,
    // 导出量
    r: f64,
    eps_cr: f64,
    // committed / trial
    c: C04State,
    t: C04State,
}

impl Concrete04 {
    /// 参数校验：全部有限；`fpc<0`、`epsc0<0`、`epscu<epsc0`、`Ec0>fpc/epsc0`（`r>0`）、
    /// `ft>=0`、`etu>=0`、`0<beta<=1`。
    ///
    /// 可选参数默认值（OpenSees 3.8.0 / registry）：`ft=0`、`etu=0`、`beta=0.1`；仅提供 `ft`
    /// 而未提供 `etu` 时与 OpenSees 3.8.0 5 参数解析一致地忽略受拉（按 `ft=etu=0` 处理）。
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        fpc: f64,
        epsc0: f64,
        epscu: f64,
        ec0: f64,
        ft: f64,
        etu: f64,
        beta: f64,
    ) -> Result<Self, FeaError> {
        for (name, v) in [
            ("fpc", fpc),
            ("epsc0", epsc0),
            ("epscu", epscu),
            ("Ec0", ec0),
            ("ft", ft),
            ("etu", etu),
            ("beta", beta),
        ] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("Concrete04: {name} = {v}")));
            }
        }
        if fpc >= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete04: fpc must be < 0 (compression negative), got {fpc}"
            )));
        }
        if epsc0 >= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete04: epsc0 must be < 0, got {epsc0}"
            )));
        }
        if epscu >= epsc0 {
            return Err(FeaError::bad_args(format!(
                "Concrete04: epscu must be < epsc0 ({epsc0}), got {epscu}"
            )));
        }
        if ec0 <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete04: Ec0 must be > 0, got {ec0}"
            )));
        }
        let secant = fpc / epsc0;
        if ec0 <= secant {
            return Err(FeaError::bad_args(format!(
                "Concrete04: Ec0 must be > fpc/epsc0 = {secant} (positive Popovics r), got {ec0}"
            )));
        }
        if ft < 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete04: ft must be >= 0, got {ft}"
            )));
        }
        if etu < 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete04: etu must be >= 0, got {etu}"
            )));
        }
        if beta <= 0.0 || beta > 1.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete04: beta must be in (0, 1], got {beta}"
            )));
        }
        let r = ec0 / (ec0 - secant);
        let eps_cr = ft / ec0;
        Ok(Self {
            fpc,
            epsc0,
            epscu,
            ec0,
            ft,
            etu,
            beta,
            r,
            eps_cr,
            c: C04State::initial(ec0),
            t: C04State::initial(ec0),
        })
    }

    pub fn fpc(&self) -> f64 {
        self.fpc
    }
    pub fn epsc0(&self) -> f64 {
        self.epsc0
    }
    pub fn epscu(&self) -> f64 {
        self.epscu
    }
    pub fn ec0(&self) -> f64 {
        self.ec0
    }
    pub fn ft(&self) -> f64 {
        self.ft
    }
    pub fn etu(&self) -> f64 {
        self.etu
    }
    pub fn beta(&self) -> f64 {
        self.beta
    }

    /// Popovics 受压包络（`ε` 为负应变，`epsc0<ε≤0` 或以下）：`(σ, E_t)`。
    fn popovics(&self, strain: f64) -> (f64, f64) {
        let x = strain / self.epsc0;
        let xr = x.powf(self.r);
        let den = self.r - 1.0 + xr;
        let sig = self.fpc * self.r * x / den;
        let tan = (self.fpc / self.epsc0) * self.r * (self.r - 1.0) * (1.0 - xr) / (den * den);
        (sig, tan)
    }

    /// Karsan–Jirsa 残余塑性应变 `ε_p(ε_min)`。
    fn eps_p_of(&self, min_strain: f64) -> f64 {
        let eta = min_strain / self.epsc0;
        let ratio = if eta < 2.0 {
            0.145 * eta * eta + 0.13 * eta
        } else {
            0.707 * (eta - 2.0) + 0.834
        };
        ratio * self.epsc0
    }
}

impl UniaxialMaterial for Concrete04 {
    fn type_name(&self) -> &'static str {
        "Concrete04"
    }

    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "Concrete04: strain = {strain}"
            )));
        }
        if !rate.is_finite() {
            return Err(FeaError::NonFinite(format!("Concrete04: rate = {rate}")));
        }
        // OpenSees 用 `|Δε| < DBL_EPSILON` 判定零增量（Rust `f64::EPSILON` 与 C `DBL_EPSILON`
        // 同为 2.220446049250313e-16）：保持 committed 状态，trial 应变/切线不更新。
        if (strain - self.c.strain).abs() < f64::EPSILON {
            self.t = self.c.clone();
            return Ok(());
        }
        self.t = self.c.clone();
        self.t.strain = strain;
        if strain > 0.0 {
            if self.c.tfailed || self.ft <= 0.0 {
                self.t.stress = 0.0;
                self.t.tangent = 0.0;
            } else if strain >= self.c.tmax_strain {
                if strain <= self.eps_cr {
                    let sig = self.ec0 * strain;
                    self.t.stress = sig;
                    self.t.tangent = self.ec0;
                    self.t.tmax_strain = strain;
                    self.t.tmax_stress = sig;
                } else if strain <= self.etu {
                    let span = self.etu - self.eps_cr;
                    let sig = self.ft * self.beta.powf((strain - self.eps_cr) / span);
                    self.t.stress = sig;
                    self.t.tangent = sig * self.beta.ln() / span;
                    self.t.tmax_strain = strain;
                    self.t.tmax_stress = sig;
                } else {
                    self.t.tfailed = true;
                    self.t.stress = 0.0;
                    self.t.tangent = 0.0;
                }
            } else {
                let slope = self.c.tmax_stress / self.c.tmax_strain;
                self.t.stress = slope * strain;
                self.t.tangent = slope;
            }
        } else if strain < 0.0 {
            if self.c.crushed {
                self.t.stress = 0.0;
                self.t.tangent = 0.0;
            } else if strain <= self.c.min_strain {
                if strain < self.epscu {
                    self.t.crushed = true;
                    self.t.stress = 0.0;
                    self.t.tangent = 0.0;
                } else {
                    let (sig, tan) = self.popovics(strain);
                    self.t.stress = sig;
                    self.t.tangent = tan;
                    self.t.min_strain = strain;
                    self.t.min_stress = sig;
                    // 卸载线刚度上限 Ec0：Karsan–Jirsa 的 ε_p 在峰前早期卸载时会使
                    // σ_min/(ε_min−ε_p) > Ec0；此时封顶 E_un = Ec0 并同步有效
                    // ε_p = ε_min − σ_min/Ec0（之后卸载/再加载斜率由 (min_stress,
                    // min_strain, eps_p) 推出即为 Ec0）。
                    let mut eps_p = self.eps_p_of(strain);
                    let e_un = sig / (strain - eps_p);
                    if e_un > self.ec0 {
                        eps_p = strain - sig / self.ec0;
                    }
                    self.t.eps_p = eps_p;
                }
            } else if strain < self.c.eps_p {
                let slope = self.c.min_stress / (self.c.min_strain - self.c.eps_p);
                self.t.stress = slope * (strain - self.c.eps_p);
                self.t.tangent = slope;
            } else {
                self.t.stress = 0.0;
                self.t.tangent = 0.0;
            }
        } else {
            // strain == 0，且 committed 应变非零：应力为 0；切线由进入方向/历史决定
            self.t.stress = 0.0;
            if self.c.strain > 0.0 {
                self.t.tangent = if self.c.crushed || self.c.min_strain < 0.0 {
                    0.0
                } else {
                    self.ec0
                };
            } else if self.c.tfailed {
                self.t.tangent = 0.0;
            } else if self.c.tmax_strain > 0.0 {
                self.t.tangent = self.c.tmax_stress / self.c.tmax_strain;
            } else {
                self.t.tangent = self.ec0;
            }
        }
        Ok(())
    }

    fn strain(&self) -> f64 {
        self.t.strain
    }

    fn stress(&self) -> f64 {
        self.t.stress
    }

    fn tangent(&self) -> f64 {
        self.t.tangent
    }

    fn initial_tangent(&self) -> f64 {
        self.ec0
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.c = self.t.clone();
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.t = self.c.clone();
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.c = C04State::initial(self.ec0);
        self.t = self.c.clone();
        Ok(())
    }

    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        let state = |s: &C04State| {
            StateValue::obj(vec![
                ("strain", StateValue::num(s.strain)),
                ("stress", StateValue::num(s.stress)),
                ("tangent", StateValue::num(s.tangent)),
                ("minStrain", StateValue::num(s.min_strain)),
                ("minStress", StateValue::num(s.min_stress)),
                ("epsP", StateValue::num(s.eps_p)),
                ("crushed", StateValue::bool(s.crushed)),
                ("tmaxStrain", StateValue::num(s.tmax_strain)),
                ("tmaxStress", StateValue::num(s.tmax_stress)),
                ("tfailed", StateValue::bool(s.tfailed)),
            ])
        };
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("Concrete04")),
            ("fpc", StateValue::num(self.fpc)),
            ("epsc0", StateValue::num(self.epsc0)),
            ("epscu", StateValue::num(self.epscu)),
            ("Ec0", StateValue::num(self.ec0)),
            ("ft", StateValue::num(self.ft)),
            ("etu", StateValue::num(self.etu)),
            ("beta", StateValue::num(self.beta)),
            (
                "state",
                StateValue::obj(vec![("commit", state(&self.c)), ("trial", state(&self.t))]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "Concrete04 snapshot",
            &[
                "type", "fpc", "epsc0", "epscu", "Ec0", "ft", "etu", "beta", "state",
            ],
        )?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys("Concrete04 state", &["commit", "trial"])?;
        let c = st.req_obj("commit")?;
        let t = st.req_obj("trial")?;
        let state_keys = [
            "strain",
            "stress",
            "tangent",
            "minStrain",
            "minStress",
            "epsP",
            "crushed",
            "tmaxStrain",
            "tmaxStress",
            "tfailed",
        ];
        c.check_known_keys("Concrete04 commit state", &state_keys)?;
        t.check_known_keys("Concrete04 trial state", &state_keys)?;
        let read = |v: &StateValue| -> Result<C04State, FeaError> {
            Ok(C04State {
                strain: v.req_f64("strain")?,
                stress: v.req_f64("stress")?,
                tangent: v.req_f64("tangent")?,
                min_strain: v.req_f64("minStrain")?,
                min_stress: v.req_f64("minStress")?,
                eps_p: v.req_f64("epsP")?,
                crushed: v.req_bool("crushed")?,
                tmax_strain: v.req_f64("tmaxStrain")?,
                tmax_stress: v.req_f64("tmaxStress")?,
                tfailed: v.req_bool("tfailed")?,
            })
        };
        self.c = read(c)?;
        self.t = read(t)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mat() -> Concrete04 {
        Concrete04::new(-4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.5).unwrap()
    }

    fn drive(m: &mut Concrete04, e: f64) -> (f64, f64) {
        m.set_trial_strain(e, 0.0).unwrap();
        let out = (m.stress(), m.tangent());
        m.commit_state().unwrap();
        out
    }

    #[test]
    fn rejects_bad_params_and_type() {
        let m = mat();
        assert_eq!(m.type_name(), "Concrete04");
        assert_eq!(m.initial_tangent(), 4000.0);
        assert_eq!(m.fpc(), -4.0);
        assert_eq!(m.ec0(), 4000.0);
        for (name, r) in [
            (
                "fpc+",
                Concrete04::new(4.0, -0.002, -0.02, 4000.0, 0.0, 0.0, 0.1),
            ),
            (
                "epsc0+",
                Concrete04::new(-4.0, 0.002, -0.02, 4000.0, 0.0, 0.0, 0.1),
            ),
            (
                "epscu>=epsc0",
                Concrete04::new(-4.0, -0.002, -0.001, 4000.0, 0.0, 0.0, 0.1),
            ),
            (
                "Ec0<=0",
                Concrete04::new(-4.0, -0.002, -0.02, 0.0, 0.0, 0.0, 0.1),
            ),
            (
                "Ec0<=fpc/epsc0",
                Concrete04::new(-4.0, -0.002, -0.02, 1500.0, 0.0, 0.0, 0.1),
            ),
            (
                "ft<0",
                Concrete04::new(-4.0, -0.002, -0.02, 4000.0, -0.1, 0.001, 0.1),
            ),
            (
                "etu<0",
                Concrete04::new(-4.0, -0.002, -0.02, 4000.0, 0.4, -0.001, 0.1),
            ),
            (
                "beta 0",
                Concrete04::new(-4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 0.0),
            ),
            (
                "beta>1",
                Concrete04::new(-4.0, -0.002, -0.02, 4000.0, 0.4, 0.001, 1.2),
            ),
        ] {
            assert_eq!(r.unwrap_err().code(), "badArgs", "{name}");
        }
        assert_eq!(
            Concrete04::new(f64::NAN, -0.002, -0.02, 4000.0, 0.0, 0.0, 0.1)
                .unwrap_err()
                .code(),
            "nonFinite"
        );
        let mut m = mat();
        assert_eq!(
            m.set_trial_strain(f64::INFINITY, 0.0).unwrap_err().code(),
            "nonFinite"
        );
        assert_eq!(
            m.set_trial_strain(0.0, f64::NAN).unwrap_err().code(),
            "nonFinite"
        );
    }

    #[test]
    fn popovics_envelope_points_and_analytics() {
        let mut m = mat();
        for (e, s, t) in [
            (-0.0001, -0.399002493765586, 3970.1245639),
            (-0.0005, -1.8823529411764706, 3321.79930796),
            (-0.001, -3.2, 1920.0),
            (-0.002, -4.0, 0.0),
            (-0.0025, -3.902439024390244, -342.6531826),
            (-0.004, -3.2, -480.0),
            (-0.01, -1.5384615384615383, -142.01183432),
            (-0.02, -0.7920792079207921, -38.81972356),
        ] {
            m.set_trial_strain(e, 0.0).unwrap();
            assert!((m.stress() - s).abs() < 1e-9, "env({e}) = {}", m.stress());
            assert!((m.tangent() - t).abs() < 1e-4, "tan({e}) = {}", m.tangent());
            m.commit_state().unwrap();
        }
        // 超过 epscu → 压碎（应力 0）；回压仍 0
        m.set_trial_strain(-0.025, 0.0).unwrap();
        assert_eq!(m.stress(), 0.0);
        m.commit_state().unwrap();
        drive(&mut m, -0.01);
        let (s, t) = drive(&mut m, -0.02);
        assert_eq!((s, t), (0.0, 0.0));
    }

    #[test]
    fn unloading_reloading_karsan_jirsa() {
        // 加载至 -0.004 后卸载（E_un = 1372.2127，零应力点 -0.001668）并再加载
        let mut m = mat();
        for e in [-0.002, -0.003, -0.004] {
            drive(&mut m, e);
        }
        for (e, s, t) in [
            (-0.0036, -2.651114923, 1372.212693),
            (-0.0028, -1.553344768, 1372.212693),
            (-0.002, -0.4555746141, 1372.212693),
            (-0.0016, 0.0, 0.0),
            (-0.001, 0.0, 0.0),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-8, "unload({e}) sig={gs} vs {s}");
            assert!((gt - t).abs() < 1e-5, "unload({e}) tan={gt} vs {t}");
        }
        // 再加载沿同一卸载线回到旧峰值，再沿包络下降
        for (e, s, t) in [
            (-0.002, -0.4555746141, 1372.212693),
            (-0.003, -1.827787307, 1372.212693),
            (-0.004, -3.2, -480.0),
            (-0.005, -2.75862069, -399.5243757),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-7, "reload({e}) sig={gs} vs {s}");
            assert!((gt - t).abs() < 1e-4, "reload({e}) tan={gt} vs {t}");
        }
    }

    #[test]
    fn prepeak_unloading_caps_slope_at_ec0() {
        // 峰前早期卸载：Karsan–Jirsa 的 ε_p 在峰前使 E_un = σ_min/(ε_min−ε_p) > Ec0；
        // OpenSees 取 min(E_un, Ec0) 并同步有效 ε_p = ε_min − σ_min/Ec0。
        // 数值为 OpenSeesPy 3.8.0 实测（0→-0.001→-0.0005 时 σ=-1.2, E_t=4000）。
        let mut m = mat();
        for (e, s, t) in [
            (0.0, 0.0, 4000.0),
            (-0.001, -3.2, 1920.0),
            (-0.0005, -1.2000000000000002, 4000.0),
            (-0.00025, -0.2000000000000001, 4000.0),
            (-0.0001, 0.0, 0.0),
            (0.0, 0.0, 4000.0),
            (-0.0003, -0.39999999999999997, 4000.0),
            (-0.001, -3.2, 1920.0),
            (-0.0015, -3.84, 716.8),
            (-0.0005, -0.47711001642036144, 3362.8899835796383),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-9, "prepeak({e}) sig={gs} vs {s}");
            assert!((gt - t).abs() < 1e-6, "prepeak({e}) tan={gt} vs {t}");
        }
        // 不同 Ec0 的峰前卸载同样封顶（OpenSeesPy 3.8.0 实测）
        let mut m = Concrete04::new(-4.0, -0.002, -0.02, 3000.0, 0.4, 0.001, 0.5).unwrap();
        for (e, s, t) in [
            (0.0, 0.0, 3000.0),
            (-0.0003, -0.8984838085730329, 2979.8096569342533),
            (-0.001, -2.823529411764706, 2325.2595155709346),
            (-0.0006, -1.6235294117647057, 3000.0),
            (-0.0002, -0.42352941176470593, 3000.0),
            (0.0, 0.0, 3000.0),
            (-0.002, -4.0, 0.0),
            (-0.0005, 0.0, 0.0),
            (-0.0012, -1.7931034482758614, 2758.6206896551726),
            (-0.0004, 0.0, 0.0),
            (0.0, 0.0, 3000.0),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-9, "Ec3000({e}) sig={gs} vs {s}");
            assert!((gt - t).abs() < 1e-6, "Ec3000({e}) tan={gt} vs {t}");
        }
    }

    #[test]
    fn zero_increment_threshold_matches_dbl_epsilon() {
        // Rust f64::EPSILON == C DBL_EPSILON = 2.220446049250313e-16
        assert_eq!(f64::EPSILON, 2.220446049250313e-16);
        let mut m = mat();
        let (s0, t0) = drive(&mut m, -0.001);
        // |Δε| < f64::EPSILON：OpenSees 保持状态，trial 应变也不更新（实测 getStrain=-0.001）
        let tiny: f64 = -0.001 + 1e-17;
        assert!(tiny != -0.001 && (tiny - (-0.001f64)).abs() < f64::EPSILON);
        m.set_trial_strain(tiny, 0.0).unwrap();
        assert_eq!(m.strain(), -0.001);
        assert_eq!(m.stress(), s0);
        assert_eq!(m.tangent(), t0);
        // |Δε| 刚超过阈值：按卸载线更新（峰前封顶斜率 Ec0）
        let just_above: f64 = -0.001 + 1e-15;
        assert!((just_above - (-0.001f64)).abs() > f64::EPSILON);
        m.set_trial_strain(just_above, 0.0).unwrap();
        assert!(
            (m.stress() - s0).abs() > 1e-12,
            "expected unloading update, got {}",
            m.stress()
        );
        assert_eq!(m.tangent(), 4000.0);
    }

    #[test]
    fn tension_envelope_softening_and_failure() {
        let mut m = mat();
        // 线性受拉至 eps_cr=0.0001
        for (e, s, t) in [
            (0.00005, 0.2, 4000.0),
            (0.0001, 0.4, 4000.0),
            (0.0002, 0.370349884915, -285.229976166),
            (0.0005, 0.293946898455, -226.387182109),
            (0.001, 0.2, -154.032706791),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-9, "tens({e}) sig={gs} vs {s}");
            assert!((gt - t).abs() < 1e-6, "tens({e}) tan={gt} vs {t}");
        }
        // 超过 etu → 受拉失效
        let (s, t) = drive(&mut m, 0.00101);
        assert_eq!((s, t), (0.0, 0.0));
        let (s, t) = drive(&mut m, 0.0005);
        assert_eq!((s, t), (0.0, 0.0));
        // 反向受压仍可按包络/卸载线工作
        let (s, _t) = drive(&mut m, -0.001);
        assert!(
            (s + 3.2).abs() < 1e-9,
            "compression after tension fail: {s}"
        );

        // 受拉卸载/再加载：过原点割线斜率 = σmax/εmax
        let mut m = mat();
        for e in [0.0005, 0.0002, 0.0001, 0.00005] {
            drive(&mut m, e);
        }
        let (s, t) = drive(&mut m, 0.0002);
        assert!((s - 0.117578759382).abs() < 1e-9);
        assert!((t - 587.89379691).abs() < 1e-5);
        let (s, _) = drive(&mut m, 0.0005);
        assert!((s - 0.293946898455).abs() < 1e-9);
        let (s, t) = drive(&mut m, 0.0007);
        assert!((s - 0.25198421).abs() < 1e-8);
        assert!((t + 194.0690497).abs() < 1e-4);
    }

    #[test]
    fn zero_strain_tangent_rules_history_dependent() {
        // 无历史：0 处切线 = Ec0
        let mut m = mat();
        m.set_trial_strain(0.0, 0.0).unwrap();
        assert_eq!(m.tangent(), 4000.0);
        // 受拉最大后卸载到 0：从正侧（无受压历史）→ Ec0
        let mut m = mat();
        for e in [0.0005, 0.0002, 0.0001, 0.0] {
            drive(&mut m, e);
        }
        assert_eq!(m.tangent(), 4000.0);
        assert_eq!(m.stress(), 0.0);
        // 经过受压历史后从正侧到 0 → 0
        let mut m = mat();
        for e in [-0.003, 0.0008, 0.0] {
            drive(&mut m, e);
        }
        assert_eq!(m.tangent(), 0.0);
        // 从负侧到 0（受压历史 + 受拉历史）→ 受拉割线斜率
        let mut m = mat();
        for e in [-0.003, 0.0008, -0.0005, 0.0] {
            drive(&mut m, e);
        }
        assert!((m.tangent() - 291.632259894).abs() < 1e-6);
        // 重复同应变保持 committed 切线
        let t0 = m.tangent();
        m.set_trial_strain(0.0, 0.0).unwrap();
        assert_eq!(m.tangent(), t0);
    }

    #[test]
    fn commit_revert_clone_and_snapshot() {
        let mut m = mat();
        let (s1, t1) = drive(&mut m, -0.004);
        assert!((s1 + 3.2).abs() < 1e-12);
        m.set_trial_strain(0.001, 0.0).unwrap();
        let trial_s = m.stress();
        m.revert_to_last_commit().unwrap();
        assert_eq!(m.strain(), -0.004);
        assert_eq!(m.stress(), s1);
        assert_eq!(m.tangent(), t1);
        m.set_trial_strain(0.0002, 0.0).unwrap();
        assert!((m.stress() - 0.370349884915).abs() < 1e-9);
        let _ = trial_s;
        m.commit_state().unwrap();

        let mut c = m.clone_box();
        c.set_trial_strain(-0.01, 0.0).unwrap();
        let cs = c.stress();
        m.set_trial_strain(0.0005, 0.0).unwrap();
        assert!(m.stress() > 0.0);
        c.revert_to_start().unwrap();
        assert_eq!(c.stress(), 0.0);
        assert_eq!(c.tangent(), 4000.0);
        // clone 独立
        let mut c2 = m.clone_box();
        c2.set_trial_strain(-0.002, 0.0).unwrap();
        assert!(cs.is_finite());

        // 快照往返（含 committed 与 trial）
        let mut m = mat();
        for e in [-0.002, -0.004, 0.0005] {
            drive(&mut m, e);
        }
        m.set_trial_strain(0.0008, 0.0).unwrap();
        let snap = m.snapshot().unwrap();
        let mut r = mat();
        r.restore_state(&snap).unwrap();
        assert_eq!(r.snapshot().unwrap(), snap);
        m.set_trial_strain(-0.001, 0.0).unwrap();
        r.set_trial_strain(-0.001, 0.0).unwrap();
        assert!((m.stress() - r.stress()).abs() < 1e-12);
        assert!((m.tangent() - r.tangent()).abs() < 1e-12);
        let mut bad = snap.clone();
        if let StateValue::Obj(ref mut pairs) = bad {
            pairs.push(("extra".to_string(), StateValue::num(1.0)));
        }
        assert_eq!(r.restore_state(&bad).unwrap_err().code(), "badArgs");
    }
}
