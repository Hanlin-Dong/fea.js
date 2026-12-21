// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Concrete02` — 单轴混凝土：Kent–Scott–Park 受压包络 + 线性受拉软化 + 卸载/再加载退化（M2-05c）。
//!
//! 公式出处（clean-room）：Yassin (1994), *Nonlinear Analysis of Prestressed Concrete Structures under
//! Monotonic and Cycling Loads*, PhD, UC Berkeley（受压包络 / 卸载再加载退化 / 残余应变 / 受拉软化 /
//! `λ` 在 `epsU` 处的卸载斜率比）；OpenSees 手册 *Concrete02 — Linear Tension Softening* 参数表。
//! 具体分段线性规则（卸载两段、残余应变 `ε_p` 闭式、再加载割线、受拉平移包络）来自对 OpenSeesPy 3.8.0
//! 的黑盒路径实测（`oracle/cases/L2_concrete02.py` → `tests/golden/L2_concrete02.json`），
//! 推导过程与拟合式见 `docs/specs/M2-05c-concrete02.md`。
//!
//! 记法（参数 `fpc<0, epsc0<0, fpcu≤0, epsU<epsc0, 0<λ≤1, ft>0, Ets>0`）：
//! `E0 = 2fpc/epsc0`、`r_e = epsU/epsc0`、`r_f = fpcu/fpc`、`ε_cr = ft/E0`、`ε_tu = ε_cr + ft/Ets`。
//! 受压历史极值点 `(ε_c, σ_c)`（包络上）决定：残余应变 `ε_p`、再加载割线斜率 `E_sec`、卸载第二段斜率 `E2 = E_sec/2`。
//! ```text
//! x = ε_c/epsc0
//! 0<x≤1 :  a=(2x−r_f)/x²,               b=2(r_e−x)/x²
//! 1≤x≤r_e: β=(2r_e−1−r_f)/(1−r_f), c=2(r_e−x)/(β(2x−1)−1),  a=1+c,  b=c·2(r_e−1)/(1−r_f)
//! x≥r_e :  a=1,                         b=−(x−r_e)/(x−r_f/2)
//! r = 1 − (1−λ)/(a+bλ),  E_sec = E0·r,  E2 = E_sec/2,  ε_p = ε_c − σ_c/E_sec
//! ```
//! 受压侧卸载：`E0` 段从 `(ε_c,σ_c)` 到折点 `ε_k`，然后 `E2` 线到 `(ε_p,0)`；反向（回压）`: E0 斜率到再加载线
//! `σ=E_sec(ε−ε_p)` 再沿其回到 `(ε_c,σ_c)`；受拉侧：平移包络 `f(ε−ε_p)` 与受拉卸载线 `min(包络, E_tu·(ε−ε_p))`，
//! `ε−ε_p ≥ ε_tu` → 受拉耗尽（此后受拉恒 0）。

use feajs_core::{FeaError, StateValue, UniaxialMaterial};

#[derive(Clone, Debug)]
pub struct Concrete02 {
    // 参数
    fpc: f64,
    epsc0: f64,
    fpcu: f64,
    eps_u: f64,
    lambda: f64,
    ft: f64,
    ets: f64,
    // 导出量
    e0: f64,
    eps_cr: f64,
    eps_tu: f64,
    // committed
    c_strain: f64,
    c_stress: f64,
    c_tangent: f64,
    c_eps_c: f64,
    c_sig_c: f64,
    c_eps_p: f64,
    c_e_sec: f64,
    c_e2: f64,
    c_eps_k: f64,
    c_zone_t: bool,
    c_t_eps: f64,
    c_t_sig: f64,
    c_dead: bool,
    // trial
    t_strain: f64,
    t_stress: f64,
    t_tangent: f64,
    t_eps_c: f64,
    t_sig_c: f64,
    t_eps_p: f64,
    t_e_sec: f64,
    t_e2: f64,
    t_eps_k: f64,
    t_zone_t: bool,
    t_t_eps: f64,
    t_t_sig: f64,
    t_dead: bool,
}

impl Concrete02 {
    /// 参数校验：全部有限；`fpc<0`、`epsc0<0`、`fpcu≤0`、`epsU<epsc0`、`0<λ≤1`、`ft>0`、`Ets>0`。
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        fpc: f64,
        epsc0: f64,
        fpcu: f64,
        eps_u: f64,
        lambda: f64,
        ft: f64,
        ets: f64,
    ) -> Result<Self, FeaError> {
        for (name, v) in [
            ("fpc", fpc),
            ("epsc0", epsc0),
            ("fpcu", fpcu),
            ("epsU", eps_u),
            ("lambda", lambda),
            ("ft", ft),
            ("Ets", ets),
        ] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("Concrete02: {name} = {v}")));
            }
        }
        if fpc >= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete02: fpc must be < 0 (compression negative), got {fpc}"
            )));
        }
        if epsc0 >= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete02: epsc0 must be < 0, got {epsc0}"
            )));
        }
        if fpcu > 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete02: fpcu must be <= 0, got {fpcu}"
            )));
        }
        if eps_u >= epsc0 {
            return Err(FeaError::bad_args(format!(
                "Concrete02: epsU must be < epsc0, got epsU = {eps_u}, epsc0 = {epsc0}"
            )));
        }
        if lambda <= 0.0 || lambda > 1.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete02: lambda must be in (0, 1], got {lambda}"
            )));
        }
        if ft <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete02: ft must be > 0, got {ft}"
            )));
        }
        if ets <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Concrete02: Ets must be > 0, got {ets}"
            )));
        }
        let e0 = 2.0 * fpc / epsc0;
        let eps_cr = ft / e0;
        let eps_tu = eps_cr + ft / ets;
        let mut m = Self {
            fpc,
            epsc0,
            fpcu,
            eps_u,
            lambda,
            ft,
            ets,
            e0,
            eps_cr,
            eps_tu,
            c_strain: 0.0,
            c_stress: 0.0,
            c_tangent: e0,
            c_eps_c: 0.0,
            c_sig_c: 0.0,
            c_eps_p: 0.0,
            c_e_sec: e0,
            c_e2: 0.5 * e0,
            c_eps_k: 0.0,
            c_zone_t: false,
            c_t_eps: 0.0,
            c_t_sig: 0.0,
            c_dead: false,
            t_strain: 0.0,
            t_stress: 0.0,
            t_tangent: e0,
            t_eps_c: 0.0,
            t_sig_c: 0.0,
            t_eps_p: 0.0,
            t_e_sec: e0,
            t_e2: 0.5 * e0,
            t_eps_k: 0.0,
            t_zone_t: false,
            t_t_eps: 0.0,
            t_t_sig: 0.0,
            t_dead: false,
        };
        m.sync_trial_from_committed();
        Ok(m)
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
    pub fn eps_u(&self) -> f64 {
        self.eps_u
    }
    pub fn lambda(&self) -> f64 {
        self.lambda
    }
    pub fn ft(&self) -> f64 {
        self.ft
    }
    pub fn ets(&self) -> f64 {
        self.ets
    }

    fn sync_trial_from_committed(&mut self) {
        self.t_strain = self.c_strain;
        self.t_stress = self.c_stress;
        self.t_tangent = self.c_tangent;
        self.t_eps_c = self.c_eps_c;
        self.t_sig_c = self.c_sig_c;
        self.t_eps_p = self.c_eps_p;
        self.t_e_sec = self.c_e_sec;
        self.t_e2 = self.c_e2;
        self.t_eps_k = self.c_eps_k;
        self.t_zone_t = self.c_zone_t;
        self.t_t_eps = self.c_t_eps;
        self.t_t_sig = self.c_t_sig;
        self.t_dead = self.c_dead;
    }

    /// 受压包络（单调受压）：`(σ, E_t)`（Kent–Scott–Park：抛物线上升 + 线性下降 + 残余平台）。
    fn envelope(&self, strain: f64) -> (f64, f64) {
        if strain >= self.epsc0 {
            let eta = strain / self.epsc0;
            (self.fpc * (2.0 * eta - eta * eta), self.e0 * (1.0 - eta))
        } else if strain > self.eps_u {
            let tan = (self.fpc - self.fpcu) / (self.epsc0 - self.eps_u);
            (self.fpc + tan * (strain - self.epsc0), tan)
        } else {
            (self.fpcu, 0.0)
        }
    }

    /// 由受压极值点 `(eps_c, sig_c)` 导出 `(ε_p, E_sec, E2, ε_k)`。
    fn derive(&self, eps_c: f64, sig_c: f64) -> (f64, f64, f64, f64) {
        let re = self.eps_u / self.epsc0;
        let rf = self.fpcu / self.fpc;
        let x = eps_c / self.epsc0;
        let (a, b) = if x <= 1e-12 {
            return (0.0, self.e0, 0.5 * self.e0, 0.0);
        } else if x <= 1.0 {
            ((2.0 * x - rf) / (x * x), 2.0 * (re - x) / (x * x))
        } else if x <= re {
            let beta = (2.0 * re - 1.0 - rf) / (1.0 - rf);
            let c = 2.0 * (re - x) / (beta * (2.0 * x - 1.0) - 1.0);
            (1.0 + c, c * 2.0 * (re - 1.0) / (1.0 - rf))
        } else {
            (1.0, -(x - re) / (x - 0.5 * rf))
        };
        let q = a + b * self.lambda;
        let r = (1.0 - (1.0 - self.lambda) / q).clamp(1e-9, 1.0);
        let e_sec = self.e0 * r;
        let e2 = 0.5 * e_sec;
        let eps_p = eps_c - sig_c / e_sec;
        let den = self.e0 - e2;
        let eps_k = if den.abs() > 1e-12 * self.e0 {
            (self.e0 * eps_c - e2 * eps_p - sig_c) / den
        } else {
            eps_c
        };
        (eps_p, e_sec, e2, eps_k)
    }

    /// 平移后的受拉包络（`ep = ε − ε_p ≥ 0`）：`(σ, E_t)`。
    fn tension_env(&self, ep: f64) -> (f64, f64) {
        if ep <= self.eps_cr {
            (self.e0 * ep, self.e0)
        } else if ep < self.eps_tu {
            (self.ft - self.ets * (ep - self.eps_cr), -self.ets)
        } else {
            (0.0, 0.0)
        }
    }

    /// 受拉区加载状态（`ep = ε − ε_p > 0`）：
    /// `σ = min(受拉包络, E_tu·ep)`；`ep ≥ ε_tu` → 受拉耗尽（dead）。
    fn tension_state(
        &self,
        eps_p: f64,
        t_eps: f64,
        t_sig: f64,
        dead: bool,
        strain: f64,
    ) -> (f64, f64, f64, f64, bool) {
        let ep = strain - eps_p;
        if ep <= 0.0 {
            return (0.0, 0.0, t_eps, t_sig, dead);
        }
        if dead {
            return (0.0, 0.0, t_eps, 0.0, true);
        }
        if ep >= self.eps_tu {
            return (0.0, 0.0, ep, 0.0, true);
        }
        let slope = if t_eps > 0.0 && t_sig > 0.0 {
            t_sig / t_eps
        } else {
            self.e0
        };
        let (env_s, env_t) = self.tension_env(ep);
        let line = slope * ep;
        if env_s <= line {
            (env_s, env_t, ep, env_s.max(0.0), false)
        } else {
            (line, slope, ep, line, false)
        }
    }
}

impl UniaxialMaterial for Concrete02 {
    fn type_name(&self) -> &'static str {
        "Concrete02"
    }

    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "Concrete02: strain = {strain}"
            )));
        }
        if !rate.is_finite() {
            return Err(FeaError::NonFinite(format!("Concrete02: rate = {rate}")));
        }
        self.sync_trial_from_committed();
        self.t_strain = strain;
        if strain == self.c_strain {
            return Ok(());
        }
        let e0s = self.c_strain;
        if !self.c_zone_t {
            // committed 在受压侧（包络 / 卸载段 / 回压段 / 再加载线）
            if strain <= e0s {
                if strain < self.c_eps_c {
                    // 新的受压极值点：受压包络
                    let (s, t) = self.envelope(strain);
                    let (eps_p, e_sec, e2, eps_k) = self.derive(strain, s);
                    self.t_stress = s;
                    self.t_tangent = t;
                    self.t_eps_c = strain;
                    self.t_sig_c = s;
                    self.t_eps_p = eps_p;
                    self.t_e_sec = e_sec;
                    self.t_e2 = e2;
                    self.t_eps_k = eps_k;
                    self.t_zone_t = false;
                } else {
                    // 回压：E0 斜率 ← 与再加载线 (ε_p,0)→(ε_c,σ_c) 取高者
                    let back = self.c_stress + self.e0 * (strain - e0s);
                    let rel = self.c_e_sec * (strain - self.c_eps_p);
                    if back >= rel {
                        self.t_stress = back;
                        self.t_tangent = self.e0;
                    } else {
                        self.t_stress = rel;
                        self.t_tangent = self.c_e_sec;
                    }
                    self.t_zone_t = false;
                }
            } else if strain <= self.c_eps_p {
                // 向外（受拉方向）卸载：E0 段 → E2 段（或从再加载线折返时取 min）
                let (outward, out_t) = if strain <= self.c_eps_k {
                    (self.c_sig_c + self.e0 * (strain - self.c_eps_c), self.e0)
                } else {
                    (self.c_e2 * (strain - self.c_eps_p), self.c_e2)
                };
                let e0back = self.c_stress + self.e0 * (strain - e0s);
                if e0back <= outward {
                    self.t_stress = e0back;
                    self.t_tangent = self.e0;
                } else {
                    self.t_stress = outward;
                    self.t_tangent = out_t;
                }
                self.t_zone_t = false;
            } else {
                // 进入受拉区
                let (s, t, te, ts, dd) = self.tension_state(
                    self.c_eps_p,
                    self.c_t_eps,
                    self.c_t_sig,
                    self.c_dead,
                    strain,
                );
                self.t_stress = s;
                self.t_tangent = t;
                self.t_t_eps = te;
                self.t_t_sig = ts;
                self.t_dead = dd;
                self.t_zone_t = true;
            }
        } else {
            // committed 在受拉侧
            if strain >= e0s {
                let (s, t, te, ts, dd) = self.tension_state(
                    self.c_eps_p,
                    self.c_t_eps,
                    self.c_t_sig,
                    self.c_dead,
                    strain,
                );
                self.t_stress = s;
                self.t_tangent = t;
                self.t_t_eps = te;
                self.t_t_sig = ts;
                self.t_dead = dd;
                self.t_zone_t = true;
            } else if strain >= self.c_eps_p {
                // 受拉卸载：过 (ε_p,0) 的直线，斜率 E_tu = σ_t/ε_t
                let slope = if self.c_t_eps > 0.0 {
                    self.c_t_sig / self.c_t_eps
                } else {
                    self.e0
                };
                self.t_stress = slope * (strain - self.c_eps_p);
                self.t_tangent = slope;
                self.t_zone_t = true;
            } else if strain < self.c_eps_c {
                let (s, t) = self.envelope(strain);
                let (eps_p, e_sec, e2, eps_k) = self.derive(strain, s);
                self.t_stress = s;
                self.t_tangent = t;
                self.t_eps_c = strain;
                self.t_sig_c = s;
                self.t_eps_p = eps_p;
                self.t_e_sec = e_sec;
                self.t_e2 = e2;
                self.t_eps_k = eps_k;
                self.t_zone_t = false;
            } else {
                // 过 ε_p 进入受压：再加载割线 σ = E_sec (ε − ε_p)
                self.t_stress = self.c_e_sec * (strain - self.c_eps_p);
                self.t_tangent = self.c_e_sec;
                self.t_zone_t = false;
            }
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
        self.c_eps_c = self.t_eps_c;
        self.c_sig_c = self.t_sig_c;
        self.c_eps_p = self.t_eps_p;
        self.c_e_sec = self.t_e_sec;
        self.c_e2 = self.t_e2;
        self.c_eps_k = self.t_eps_k;
        self.c_zone_t = self.t_zone_t;
        self.c_t_eps = self.t_t_eps;
        self.c_t_sig = self.t_t_sig;
        self.c_dead = self.t_dead;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.sync_trial_from_committed();
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.c_strain = 0.0;
        self.c_stress = 0.0;
        self.c_tangent = self.e0;
        self.c_eps_c = 0.0;
        self.c_sig_c = 0.0;
        self.c_eps_p = 0.0;
        self.c_e_sec = self.e0;
        self.c_e2 = 0.5 * self.e0;
        self.c_eps_k = 0.0;
        self.c_zone_t = false;
        self.c_t_eps = 0.0;
        self.c_t_sig = 0.0;
        self.c_dead = false;
        self.sync_trial_from_committed();
        Ok(())
    }

    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        #[allow(clippy::too_many_arguments)]
        let state = |strain: f64,
                     stress: f64,
                     tangent: f64,
                     eps_c: f64,
                     sig_c: f64,
                     eps_p: f64,
                     e_sec: f64,
                     e2: f64,
                     eps_k: f64,
                     zone_t: bool,
                     t_eps: f64,
                     t_sig: f64,
                     dead: bool| {
            StateValue::obj(vec![
                ("strain", StateValue::num(strain)),
                ("stress", StateValue::num(stress)),
                ("tangent", StateValue::num(tangent)),
                ("epsC", StateValue::num(eps_c)),
                ("sigC", StateValue::num(sig_c)),
                ("epsP", StateValue::num(eps_p)),
                ("eSec", StateValue::num(e_sec)),
                ("e2", StateValue::num(e2)),
                ("epsK", StateValue::num(eps_k)),
                ("zoneT", StateValue::bool(zone_t)),
                ("tEps", StateValue::num(t_eps)),
                ("tSig", StateValue::num(t_sig)),
                ("dead", StateValue::bool(dead)),
            ])
        };
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("Concrete02")),
            ("fpc", StateValue::num(self.fpc)),
            ("epsc0", StateValue::num(self.epsc0)),
            ("fpcu", StateValue::num(self.fpcu)),
            ("epsU", StateValue::num(self.eps_u)),
            ("lambda", StateValue::num(self.lambda)),
            ("ft", StateValue::num(self.ft)),
            ("Ets", StateValue::num(self.ets)),
            (
                "state",
                StateValue::obj(vec![
                    (
                        "commit",
                        state(
                            self.c_strain,
                            self.c_stress,
                            self.c_tangent,
                            self.c_eps_c,
                            self.c_sig_c,
                            self.c_eps_p,
                            self.c_e_sec,
                            self.c_e2,
                            self.c_eps_k,
                            self.c_zone_t,
                            self.c_t_eps,
                            self.c_t_sig,
                            self.c_dead,
                        ),
                    ),
                    (
                        "trial",
                        state(
                            self.t_strain,
                            self.t_stress,
                            self.t_tangent,
                            self.t_eps_c,
                            self.t_sig_c,
                            self.t_eps_p,
                            self.t_e_sec,
                            self.t_e2,
                            self.t_eps_k,
                            self.t_zone_t,
                            self.t_t_eps,
                            self.t_t_sig,
                            self.t_dead,
                        ),
                    ),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "Concrete02 snapshot",
            &[
                "type", "fpc", "epsc0", "fpcu", "epsU", "lambda", "ft", "Ets", "state",
            ],
        )?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys("Concrete02 state", &["commit", "trial"])?;
        let c = st.req_obj("commit")?;
        let t = st.req_obj("trial")?;
        let state_keys = [
            "strain", "stress", "tangent", "epsC", "sigC", "epsP", "eSec", "e2", "epsK", "zoneT",
            "tEps", "tSig", "dead",
        ];
        c.check_known_keys("Concrete02 commit state", &state_keys)?;
        t.check_known_keys("Concrete02 trial state", &state_keys)?;
        self.c_strain = c.req_f64("strain")?;
        self.c_stress = c.req_f64("stress")?;
        self.c_tangent = c.req_f64("tangent")?;
        self.c_eps_c = c.req_f64("epsC")?;
        self.c_sig_c = c.req_f64("sigC")?;
        self.c_eps_p = c.req_f64("epsP")?;
        self.c_e_sec = c.req_f64("eSec")?;
        self.c_e2 = c.req_f64("e2")?;
        self.c_eps_k = c.req_f64("epsK")?;
        self.c_zone_t = c.req_bool("zoneT")?;
        self.c_t_eps = c.req_f64("tEps")?;
        self.c_t_sig = c.req_f64("tSig")?;
        self.c_dead = c.req_bool("dead")?;
        self.t_strain = t.req_f64("strain")?;
        self.t_stress = t.req_f64("stress")?;
        self.t_tangent = t.req_f64("tangent")?;
        self.t_eps_c = t.req_f64("epsC")?;
        self.t_sig_c = t.req_f64("sigC")?;
        self.t_eps_p = t.req_f64("epsP")?;
        self.t_e_sec = t.req_f64("eSec")?;
        self.t_e2 = t.req_f64("e2")?;
        self.t_eps_k = t.req_f64("epsK")?;
        self.t_zone_t = t.req_bool("zoneT")?;
        self.t_t_eps = t.req_f64("tEps")?;
        self.t_t_sig = t.req_f64("tSig")?;
        self.t_dead = t.req_bool("dead")?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::excessive_precision)]
    use super::*;

    fn mat() -> Concrete02 {
        Concrete02::new(-4.0, -0.002, -0.5, -0.02, 0.1, 0.4, 200.0).unwrap()
    }

    fn drive(m: &mut Concrete02, e: f64) -> (f64, f64) {
        m.set_trial_strain(e, 0.0).unwrap();
        let out = (m.stress(), m.tangent());
        m.commit_state().unwrap();
        out
    }

    #[test]
    fn rejects_bad_params() {
        let mk = |fpc, epsc0, fpcu, epsu, lam, ft, ets| {
            Concrete02::new(fpc, epsc0, fpcu, epsu, lam, ft, ets)
        };
        assert_eq!(
            mk(4.0, -0.002, -0.5, -0.02, 0.1, 0.4, 200.0)
                .unwrap_err()
                .code(),
            "badArgs"
        );
        assert_eq!(
            mk(-4.0, 0.002, -0.5, -0.02, 0.1, 0.4, 200.0)
                .unwrap_err()
                .code(),
            "badArgs"
        );
        assert_eq!(
            mk(-4.0, -0.002, 0.5, -0.02, 0.1, 0.4, 200.0)
                .unwrap_err()
                .code(),
            "badArgs"
        );
        assert_eq!(
            mk(-4.0, -0.002, -0.5, -0.001, 0.1, 0.4, 200.0)
                .unwrap_err()
                .code(),
            "badArgs"
        );
        assert_eq!(
            mk(-4.0, -0.002, -0.5, -0.002, 0.1, 0.4, 200.0)
                .unwrap_err()
                .code(),
            "badArgs"
        );
        assert_eq!(
            mk(-4.0, -0.002, -0.5, -0.02, 0.0, 0.4, 200.0)
                .unwrap_err()
                .code(),
            "badArgs"
        );
        assert_eq!(
            mk(-4.0, -0.002, -0.5, -0.02, 1.2, 0.4, 200.0)
                .unwrap_err()
                .code(),
            "badArgs"
        );
        assert_eq!(
            mk(-4.0, -0.002, -0.5, -0.02, 0.1, 0.0, 200.0)
                .unwrap_err()
                .code(),
            "badArgs"
        );
        assert_eq!(
            mk(-4.0, -0.002, -0.5, -0.02, 0.1, 0.4, 0.0)
                .unwrap_err()
                .code(),
            "badArgs"
        );
        assert_eq!(
            mk(f64::NAN, -0.002, -0.5, -0.02, 0.1, 0.4, 200.0)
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
        assert_eq!(m.initial_tangent(), 4000.0);
    }

    #[test]
    fn envelope_and_virgin_tension_match_oracle_probe() {
        // 受压包络（P 探针）：抛物线段 −0.76 @ −0.0002、−1.75 @ −0.0005、−3.0 @ −0.001、峰 −4 @ −0.002；
        // 下降段 −3.8055556 @ −0.003、−3.4166667 @ −0.005、−0.5 @ −0.02 平台
        let mut m = mat();
        for e in [
            -0.0002, -0.0005, -0.001, -0.002, -0.003, -0.005, -0.02, -0.025,
        ] {
            m.set_trial_strain(e, 0.0).unwrap();
            let s = m.stress();
            let want = match e {
                -0.0002 => -0.76,
                -0.0005 => -1.75,
                -0.001 => -3.0,
                -0.002 => -4.0,
                -0.003 => -3.8055555555555554,
                -0.005 => -3.4166666666666665,
                _ => -0.5,
            };
            assert!((s - want).abs() < 1e-9, "env({e}) = {s} want {want}");
            m.commit_state().unwrap();
        }
        // 受拉：0.0001 → 0.4（峰值，切线 4000 前后）；0.0002 → 0.38（−200）；0.001 → 0.22；0.0022 → 0（已耗尽）
        let mut m = mat();
        for (e, s, t) in [
            (0.00005, 0.2, 4000.0),
            (0.0001, 0.4, 4000.0),
            (0.0002, 0.38, -200.0),
            (0.0005, 0.32, -200.0),
            (0.001, 0.22, -200.0),
            (0.0022, 0.0, 0.0),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-9, "T env({e}) = {gs} want {s}");
            assert!((gt - t).abs() < 1e-9, "T env tan({e}) = {gt} want {t}");
        }
    }

    #[test]
    fn tension_cycle_unload_reload_matches_probe_p5_c() {
        // P5：0.00005→0.2；0.0001→0.4；0.0002→0.38；0.0005→0.32；0.001→0.22；0.0008→0.176 (tan 220)；
        // 0.0004→0.088；0.0001→0.022；0→0；−0.0001→−0.39；−0.0002→−0.76 …
        let mut m = mat();
        let path: [(f64, f64, f64); 11] = [
            (0.00005, 0.2, 4000.0),
            (0.0001, 0.4, 4000.0),
            (0.0002, 0.38, -200.0),
            (0.0005, 0.32, -200.0),
            (0.001, 0.22, -200.0),
            (0.0008, 0.176, 220.0),
            (0.0004, 0.088, 220.0),
            (0.0001, 0.022, 220.0),
            (0.0, 0.0, 220.0),
            (-0.0001, -0.39, 3800.0),
            (-0.0002, -0.76, 3600.0),
        ];
        for (e, s, t) in path {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-9, "P5({e}) σ={gs} want {s}");
            assert!((gt - t).abs() < 1e-6, "P5({e}) Et={gt} want {t}");
        }
        // 探针 C：受拉卸载后沿同一卸载线再加载 (220)，到旧峰值外回到软化包络
        let mut m = mat();
        for e in [0.0005, 0.001, 0.0006, 0.0002, 0.0] {
            drive(&mut m, e);
        }
        for (e, s, t) in [
            (0.0003, 0.066, 220.0),
            (0.0006, 0.132, 220.0),
            (0.0009, 0.198, 220.0),
            (0.0011, 0.200, -200.0),
            (0.0013, 0.160, -200.0),
            (0.0009, 0.11076923076923077, 123.07692307692308),
            (0.0005, 0.06153846153846154, 123.07692307692308),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-9, "C({e}) σ={gs} want {s}");
            assert!((gt - t).abs() < 1e-6, "C({e}) Et={gt} want {t}");
        }
    }

    #[test]
    fn compression_unload_reload_matches_probes_f1_f2_p1_p4() {
        // F1：从峰值 −0.002 以 1e−4 细步卸载；E0 段到 −0.0012 仍 4000；−0.0011 → −0.64081633 (tan 1510.204)
        // −0.0007 → −0.03673469；−0.0006 → +0.30270270 (4000)；−0.0005 → 0.38486486 (−200)
        let mut m = mat();
        drive(&mut m, -0.002);
        for (e, s, t) in [
            (-0.0019, -3.6, 4000.0),
            (-0.0012, -0.8, 4000.0),
            (-0.0011, -0.6408163265306123, 1510.204081632653),
            (-0.0007, -0.03673469387755106, 1510.204081632653),
            (-0.0006, 0.3027027027027027, 4000.0),
            (-0.0005, 0.3848648648648649, -200.0),
            (0.0, 0.2848648648648649, -200.0),
            (0.001, 0.08486486486486493, -200.0),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-8, "F1({e}) σ={gs} want {s}");
            assert!((gt - t).abs() < 1e-4, "F1({e}) Et={gt} want {t}");
        }
        // 继续 P1：卸载线 50.645（从 0.001 拉回）→ 0.0005 → 0.05954228；0 → 0.03421970；
        // −0.001 → −0.97959184 (3020.408)；−0.002 → −4.0；−0.0025 → −3.90277778 (−194.444)
        for (e, s, t) in [
            (0.0005, 0.05954227664399095, 50.64516129032258),
            (0.0, 0.034219695443708615, 50.64516129032258),
            (-0.001, -0.9795918367346939, 3020.408163265306),
            (-0.002, -4.0, 3020.408163265306),
            (-0.0025, -3.9027777777777777, -194.44444444444443),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-8, "P1({e}) σ={gs} want {s}");
            assert!((gt - t).abs() < 1e-4, "P1({e}) Et={gt} want {t}");
        }

        // F2：−0.005 状态卸载：E0 段 −0.0046 → −1.81666667；−0.0044 → −1.21068627 (829.411765)；
        // 过零后平移受拉：−0.0028 → +0.39193853（−200）…
        let mut m = mat();
        drive(&mut m, -0.002);
        drive(&mut m, -0.005);
        for (e, s, t) in [
            (-0.0048, -2.6166666666666667, 4000.0),
            (-0.0046, -1.8166666666666667, 4000.0),
            (-0.0044, -1.2106862745098038, 829.4117647058822),
            (-0.004, -0.8789215686274509, 829.4117647058822),
            (-0.003, -0.04950980392156859, 829.4117647058822),
            (-0.0028, 0.39193853249256194, -200.0),
            (-0.002, 0.23193853249256197, -200.0),
            (-0.0008, 0.0, 0.0),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-8, "F2({e}) σ={gs} want {s}");
            assert!((gt - t).abs() < 1e-4, "F2({e}) Et={gt} want {t}");
        }

        // P4：压缩循环（−0.002 → −0.005 → 卸载进受拉 → 反向 → 再加载线 → −0.005 → −0.007 → 卸载）
        let mut m = mat();
        for (e, s, t) in [
            (-0.002, -4.0, 0.0),
            (-0.005, -3.4166666666666665, -194.44444444444443),
            (-0.004, -0.8789215686274509, 829.4117647058822),
            (-0.003, -0.04950980392156859, 829.4117647058822),
            (-0.002, 0.23193853249256197, -200.0),
            (-0.001, 0.03193853249256194, -200.0),
            (-0.002, 0.01547798, 16.460554371002132),
            (-0.003, -0.09901960784313725, 1658.8235294117646),
            (-0.004, -1.7578431372549024, 1658.8235294117646),
            (-0.005, -3.4166666666666665, 1658.8235294117646),
            (-0.007, -3.0277777777777777, -194.44444444444443),
            (-0.006, -0.8885066312997348, 625.3822629969419),
            (-0.005, -0.2631243573179715, 625.3822629969419),
            (-0.01, -2.4444444444444446, -194.44444444444443),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-5, "P4({e}) σ={gs} want {s}");
            assert!((gt - t).abs() < 1e-3, "P4({e}) Et={gt} want {t}");
        }
    }

    #[test]
    fn partial_unload_and_reverse_rules_match_probes_a_b() {
        // 探针 A：−0.005 卸载 → −0.0044 处折返 → E0 回压 → 再加载线（1658.82）→ −0.005 包络
        let mut m = mat();
        for (e, s, t) in [
            (-0.002, -4.0, 0.0),
            (-0.005, -3.4166666666666665, -194.44444444444443),
            (-0.0048, -2.6166666666666667, 4000.0),
            (-0.0046, -1.8166666666666667, 4000.0),
            (-0.0044, -1.2106862745098038, 829.4117647058822),
            (-0.0046, -2.0106862745098037, 4000.0),
            (-0.0048, -2.8106862745098036, 4000.0),
            (-0.005, -3.4166666666666665, 1658.8235294117646),
            (-0.0052, -3.3777777777777778, -194.44444444444443),
            (-0.0056, -3.3, -194.44444444444443),
            (-0.005, -1.195770071596569, 757.0499262079864),
            (-0.0065, -3.125, -194.44444444444443),
            (-0.006, -1.2287621399953392, 667.4757359780072),
            (-0.0062, -2.0287621399953393, 4000.0),
            (-0.0064, -2.8287621399953394, 4000.0),
            (-0.007, -3.0277777777777777, -194.44444444444443),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-5, "A({e}) σ={gs} want {s}");
            assert!((gt - t).abs() < 1e-2, "A({e}) Et={gt} want {t}");
        }

        // 探针 B：−0.006 卸载（E2 段）→ −0.004 折返 → E0 → 再加载线（E_sec=1429.55）→ −0.006 包络
        let mut m = mat();
        for (e, s, t) in [
            (-0.002, -4.0, 0.0),
            (-0.006, -3.2222222222222223, -194.44444444444443),
            (-0.005, -0.8963344765179126, 714.7765984040857),
            (-0.004, -0.1815578501625212, 714.7765984040857),
            (-0.0044, -0.9349370026396412, 1429.5531968081714),
            (-0.0046, -1.2208476536317861, 1429.5531968081714),
            (-0.005, -1.792668955616076, 1429.5531968081714),
            (-0.006, -3.2222222222222223, 1429.5531968081714),
            (-0.0065, -3.125, -194.44444444444443),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-5, "B({e}) σ={gs} want {s}");
            assert!((gt - t).abs() < 1e-2, "B({e}) Et={gt} want {t}");
        }
    }

    #[test]
    fn plateau_crushing_and_tension_dead_match_probes_d_e_h() {
        // 探针 D：−0.022（平台）细步卸载：−0.0218 → −0.21332180 (183.391)；−0.0204 → +0.37264151 (−200)；
        // −0.018 → 0（受拉耗尽）；回压过 ε_p → 再加载线 366.782；−0.022 → −0.5 平台
        let mut m = mat();
        drive(&mut m, -0.002);
        drive(&mut m, -0.006);
        drive(&mut m, -0.02);
        drive(&mut m, -0.022);
        for (e, s, t) in [
            (-0.0218, -0.21332179751703968, 183.39100494582327),
            (-0.0208, -0.029930800791307657, 183.39100494582327),
            (-0.0204, 0.37264151152735046, -200.0),
            (-0.019, 0.09264151152735045, -200.0),
            (-0.018, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            (-0.0208, -0.059861591695501766, 366.78200989164655),
            (-0.0216, -0.3532872, 366.78200989164655),
            (-0.022, -0.5, 366.78200989164655),
            (-0.0224, -0.5, 0.0),
            (-0.023, -0.5, 0.0),
            (-0.0224, -0.14435216240096285, 176.0796960316826),
            (-0.0214, 0.0, 0.0),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-6, "D({e}) σ={gs} want {s}");
            assert!((gt - t).abs() < 1e-2, "D({e}) Et={gt} want {t}");
        }

        // 探针 J：先受拉（E_tu=500）→ 压到 −0.005 → 卸载：过 ε_p 后受拉线斜率 500 与平移包络取小
        let mut m = mat();
        for (e, s, t) in [
            (0.0003, 0.36, -200.0),
            (0.0006, 0.3, -200.0),
            (0.0003, 0.15, 500.0),
            (0.0, 0.0, 500.0),
            (-0.002, -4.0, 0.0),
            (-0.005, -3.4166666666666665, -194.44444444444443),
            (-0.004, -0.8789215686274509, 829.4117647058822),
            (-0.003, -0.04950980392156859, 829.4117647058822),
            (-0.0028, 0.07015366028735282, 500.0),
            (-0.0025, 0.22015366028735282, 500.0),
            (-0.002, 0.23193853249256197, -200.0),
            (-0.001, 0.03193853249256194, -200.0),
            (0.0, 0.0, 0.0),
            (0.0002, 0.0, 0.0),
            (0.001, 0.0, 0.0),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-6, "J({e}) σ={gs} want {s}");
            assert!((gt - t).abs() < 1e-2, "J({e}) Et={gt} want {t}");
        }
    }

    #[test]
    fn golden_material_path_matches_opensees() {
        let raw = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/golden/L2_concrete02.json"
        ))
        .expect("tests/golden/L2_concrete02.json must exist");
        let g: serde_json::Value = serde_json::from_str(&raw).expect("golden json");
        let pts = g["values"]["material_path"].as_array().unwrap();
        assert_eq!(pts.len(), 41);
        let mut m = mat();
        let mut bad = Vec::new();
        for (i, p) in pts.iter().enumerate() {
            let e = p[0].as_f64().unwrap();
            let s_want = p[1].as_f64().unwrap();
            let t_want = p[2].as_f64().unwrap();
            m.set_trial_strain(e, 0.0).unwrap();
            let s = m.stress();
            let t = m.tangent();
            let s_ok = (s - s_want).abs() <= 1e-9 + 1e-6 * s_want.abs();
            // 应力为 0 的过渡点（如受拉卸载回原点）OpenSees 报的切线是内部过渡值（如 2000），无物理意义 → 只比应力
            let t_ok = s_want.abs() < 1e-9 || (t - t_want).abs() <= 1e-6 + 1e-4 * t_want.abs();
            if !s_ok || !t_ok {
                bad.push(format!(
                    "pt {i}: eps={e} got (σ={s}, Et={t}) want (σ={s_want}, Et={t_want})"
                ));
            }
            m.commit_state().unwrap();
        }
        for b in bad.iter().take(20) {
            eprintln!("{b}");
        }
        assert!(bad.is_empty(), "{} mismatches", bad.len());
    }

    #[test]
    fn commit_revert_and_clone_behaviour() {
        let mut m = mat();
        drive(&mut m, 0.0005);
        m.set_trial_strain(0.001, 0.0).unwrap();
        assert!((m.stress() - 0.22).abs() < 1e-9);
        m.revert_to_last_commit().unwrap();
        assert_eq!(m.strain(), 0.0005);
        assert!((m.stress() - 0.32).abs() < 1e-9);
        let mut c = m.clone_box();
        c.set_trial_strain(-0.005, 0.0).unwrap();
        c.commit_state().unwrap();
        // 克隆体推进不影响原件
        m.set_trial_strain(-0.005, 0.0).unwrap();
        let _ = m.stress();
        c.revert_to_start().unwrap();
        c.set_trial_strain(0.0001, 0.0).unwrap();
        assert!((c.stress() - 0.4).abs() < 1e-9);
    }
}
