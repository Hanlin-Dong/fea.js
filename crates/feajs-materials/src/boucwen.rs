// SPDX-License-Identifier: MIT OR Apache-2.0
//! `BoucWen` — 单轴光滑滞回（Bouc–Wen–Baber–Noori，含强度/刚度退化与捏缩参数，M7-03）。
//!
//! 公式出处（clean-room，公开文献）：Bouc (1971)、Wen (1976) 的 Bouc–Wen 光滑滞回模型；
//! Baber & Noori (1985), *Random Vibration of Degrading, Pinching Systems*, J. Eng. Mech.
//! 111(8), 1010–1026 的 A/ν/η 滞回耗能退化；Haukaas & Der Kiureghian (2003) 的隐式
//! Newton 增量实现（OpenSees 手册 *BoucWen Material* 同一方程与参数定义）。
//!
//! 记号（参数 `alpha, ko, n, gamma, beta, Ao, deltaA, deltaNu, deltaEta`）：
//! ```text
//! F = alpha·ko·u + (1 - alpha)·ko·z
//! dz/du = [ A - nu·( beta·|\dot u|·|z|^{n-1}·z + gamma·\dot u·|z|^n ) ] / eta
//! A = Ao - deltaA·e,  nu = 1 + deltaNu·e,  eta = 1 + deltaEta·e
//! ```
//! 其中 `e` 为滞回耗能（增量式 `e = e_commit + (1-alpha)·ko·Δu·z`）。在每步内以隐式
//! 后向 Euler 离散并 Newton 迭代求解 `z`（每步固定从 `z = 0.01` 起算，`|Δz| ≤ 1e-8` 或
//! 最多 20 次；与 OpenSees 3.8.0 默认 `tol/maxNumIter` 一致；`z=0` 时 `|z|^n` 及其导数按 0 处理）；
//! 迭代后检查残差 `|f| ≤ 1e-8`、有限性与 `|f_z|`，失败则回滚 trial 到 committed 状态并返回
//! `FeaError::Convergence` / `FeaError::NonFinite`（OpenSees 仅告警并返回最后迭代值——差异见
//! `docs/specs/M7-03-*.md`）。切线由隐函数微分给出解析式（`z=0` 时与 OpenSees 一致返回 `ko`）。
//! 被积函数对 `dStrain·z` 的符号判别：`x > 0` 为 `+1`，否则 `-1`
//! （与 OpenSees 3.8.0 实测一致；零增量时为 `gamma - beta`）。
//! `initial_tangent()` = `α·ko + (1−α)·ko·Ao`（OpenSees `getInitialTangent`；构造初值与
//! `revert_to_start()` 的切线同此式；`set_trial_strain(0)` 处 `z=0` 切线为 `ko`）。
//!
//! 黑盒对拍：`oracle/cases/M7_materials_boucwen.py` → `tests/golden/M7_materials_boucwen.json`
//! （OpenSeesPy 3.8.0；多组参数/多步循环，应力/切线误差见 spec `docs/specs/M7-03-*.md`）。

use feajs_core::{FeaError, StateValue, UniaxialMaterial};

/// Newton 求解容差（OpenSees `BoucWen` 可选参数 `tol` 默认值）。
const TOL: f64 = 1.0e-8;
/// Newton 最大迭代数（OpenSees `BoucWen` 可选参数 `maxNumIter` 默认值）。
const MAX_ITER: usize = 20;
/// Newton 固定初值：OpenSees 3.8 每步 trial 求解都从 `z = 0.01` 起算（而非 committed `z`）。
const Z_INIT: f64 = 0.01;
/// `|f_z|` 近零判据（奇异/停滞 → `convergence` 错误，不静默返回最后迭代值）。
const FZ_MIN: f64 = 1.0e-12;

#[derive(Clone, Debug)]
pub struct BoucWen {
    // 参数
    alpha: f64,
    ko: f64,
    n: f64,
    gamma: f64,
    beta: f64,
    ao: f64,
    delta_a: f64,
    delta_nu: f64,
    delta_eta: f64,
    // committed 状态
    c_strain: f64,
    c_stress: f64,
    c_tangent: f64,
    c_z: f64,
    c_energy: f64,
    // trial 状态
    t_strain: f64,
    t_stress: f64,
    t_tangent: f64,
    t_z: f64,
    t_energy: f64,
}

/// 与 OpenSees 3.8.0 实测一致的符号函数：`x > 0 → 1`，否则 `-1`（0 取 -1）。
fn signum_open(x: f64) -> f64 {
    if x > 0.0 {
        1.0
    } else {
        -1.0
    }
}

impl BoucWen {
    /// 参数校验：全部有限；`ko > 0`、`0 ≤ alpha < 1`、`n > 0`、`Ao > 0`、
    /// `deltaA/deltaNu/deltaEta ≥ 0`；`gamma/beta` 仅要求有限（允许软化/硬化组合）。
    ///
    /// OpenSees 3.8.0 对数值本身不做范围校验（只校验参数个数），fea.js 采用上述物理域
    /// 约束并在 `badArgs` 中说明（差异见 `docs/specs/M7-03-*.md`）。
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        alpha: f64,
        ko: f64,
        n: f64,
        gamma: f64,
        beta: f64,
        ao: f64,
        delta_a: f64,
        delta_nu: f64,
        delta_eta: f64,
    ) -> Result<Self, FeaError> {
        for (name, v) in [
            ("alpha", alpha),
            ("ko", ko),
            ("n", n),
            ("gamma", gamma),
            ("beta", beta),
            ("Ao", ao),
            ("deltaA", delta_a),
            ("deltaNu", delta_nu),
            ("deltaEta", delta_eta),
        ] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("BoucWen: {name} = {v}")));
            }
        }
        if ko <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "BoucWen: ko must be > 0, got {ko}"
            )));
        }
        if !(0.0..1.0).contains(&alpha) {
            return Err(FeaError::bad_args(format!(
                "BoucWen: alpha (post-yield/initial stiffness ratio) must be in [0, 1), got {alpha}"
            )));
        }
        if n <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "BoucWen: n must be > 0, got {n}"
            )));
        }
        if ao <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "BoucWen: Ao must be > 0, got {ao}"
            )));
        }
        if delta_a < 0.0 || delta_nu < 0.0 || delta_eta < 0.0 {
            return Err(FeaError::bad_args(format!(
                "BoucWen: degradation parameters deltaA/deltaNu/deltaEta must be >= 0, \
                 got deltaA={delta_a}, deltaNu={delta_nu}, deltaEta={delta_eta}"
            )));
        }
        let k_init = alpha * ko + (1.0 - alpha) * ko * ao;
        Ok(Self {
            alpha,
            ko,
            n,
            gamma,
            beta,
            ao,
            delta_a,
            delta_nu,
            delta_eta,
            c_strain: 0.0,
            c_stress: 0.0,
            c_tangent: k_init,
            c_z: 0.0,
            c_energy: 0.0,
            t_strain: 0.0,
            t_stress: 0.0,
            t_tangent: k_init,
            t_z: 0.0,
            t_energy: 0.0,
        })
    }

    pub fn alpha(&self) -> f64 {
        self.alpha
    }
    pub fn ko(&self) -> f64 {
        self.ko
    }
    pub fn n(&self) -> f64 {
        self.n
    }
    pub fn gamma(&self) -> f64 {
        self.gamma
    }
    pub fn beta(&self) -> f64 {
        self.beta
    }
    pub fn ao(&self) -> f64 {
        self.ao
    }
    pub fn delta_a(&self) -> f64 {
        self.delta_a
    }
    pub fn delta_nu(&self) -> f64 {
        self.delta_nu
    }
    pub fn delta_eta(&self) -> f64 {
        self.delta_eta
    }

    /// 给定 trial 状态与 `z`：返回 `(f, f_z, f_u, energy)`，其中
    /// `f = z - z_commit - Δ·Φ/η`、`f_z = ∂f/∂z`、`f_u = ∂f/∂u`（隐函数微分求切线）。
    fn eval(&self, z: f64, d: f64, cz: f64, ce: f64) -> (f64, f64, f64, f64) {
        let k_e = (1.0 - self.alpha) * self.ko;
        let e = ce + k_e * d * z;
        let a = self.ao - self.delta_a * e;
        let nu = 1.0 + self.delta_nu * e;
        let eta = 1.0 + self.delta_eta * e;
        let psi = self.gamma + self.beta * signum_open(d * z);
        let az = if z == 0.0 { 0.0 } else { z.abs().powf(self.n) };
        let phi = a - az * psi * nu;

        let de_dz = k_e * d;
        let de_du = k_e * z;
        let a_z = -self.delta_a * de_dz;
        let a_u = -self.delta_a * de_du;
        let nu_z = self.delta_nu * de_dz;
        let nu_u = self.delta_nu * de_du;
        let eta_z = self.delta_eta * de_dz;
        let eta_u = self.delta_eta * de_du;
        let daz_dz = if z == 0.0 {
            0.0
        } else {
            self.n * z.abs().powf(self.n - 1.0) * signum_open(z)
        };
        let phi_z = a_z - (daz_dz * psi * nu + az * psi * nu_z);
        let phi_u = a_u - az * psi * nu_u;
        let f = z - cz - d * phi / eta;
        let f_z = 1.0 - d * ((phi_z * eta - phi * eta_z) / (eta * eta));
        let f_u = -(phi / eta) - d * ((phi_u * eta - phi * eta_u) / (eta * eta));
        (f, f_z, f_u, e)
    }

    /// 求解 trial `(z, energy, tangent)`。
    ///
    /// Newton 每步固定从 `Z_INIT = 0.01` 起算（与 OpenSees 3.8 一致；多根/强非线性方程
    /// 由此选取与 OpenSees 相同的根）。收敛判据 `|Δz| ≤ TOL`（最多 `MAX_ITER` 次）；
    /// 迭代后检查残差 `|f| ≤ TOL`、所有量有限且 `|f_z| ≥ FZ_MIN`。任何失败返回
    /// `FeaError::Convergence`（`test = "BoucWen Newton"`，`iter`/`norm=残差`）或
    /// `FeaError::NonFinite`（消息含材料/应变/迭代/中间量），由调用方回滚 trial 状态。
    fn solve_trial(&self, strain: f64) -> Result<(f64, f64, f64), FeaError> {
        let d = strain - self.c_strain;
        let mut z = Z_INIT;
        let mut converged = false;
        let mut iter = 0usize;
        for i in 1..=MAX_ITER {
            let (f, f_z, ..) = self.eval(z, d, self.c_z, self.c_energy);
            if !f.is_finite() || !f_z.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "BoucWen: non-finite Newton iterate at strain={strain}, iter={i}, \
                     z={z}, f={f}, f_z={f_z}"
                )));
            }
            if f_z.abs() < FZ_MIN {
                return Err(FeaError::Convergence {
                    iter: i,
                    norm: f.abs(),
                    test: "BoucWen Newton (f_z≈0)",
                });
            }
            let znew = z - f / f_z;
            if !znew.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "BoucWen: non-finite z iterate at strain={strain}, iter={i}, \
                     z={z}, f={f}, f_z={f_z}"
                )));
            }
            let dz = znew - z;
            z = znew;
            iter = i;
            if dz.abs() <= TOL {
                converged = true;
                break;
            }
        }
        let (f, f_z, f_u, e) = self.eval(z, d, self.c_z, self.c_energy);
        if !(f.is_finite() && f_z.is_finite() && f_u.is_finite() && e.is_finite()) {
            return Err(FeaError::NonFinite(format!(
                "BoucWen: non-finite residual at strain={strain}, iter={iter}, \
                 z={z}, f={f}, f_z={f_z}, e={e}"
            )));
        }
        if !converged || f.abs() > TOL || f_z.abs() < FZ_MIN {
            return Err(FeaError::Convergence {
                iter,
                norm: f.abs(),
                test: "BoucWen Newton",
            });
        }
        let tangent = if z == 0.0 {
            self.ko
        } else {
            let dzdu = -f_u / f_z;
            self.alpha * self.ko + (1.0 - self.alpha) * self.ko * dzdu
        };
        if !tangent.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "BoucWen: non-finite tangent at strain={strain}, iter={iter}, \
                 z={z}, f_z={f_z}, f_u={f_u}"
            )));
        }
        Ok((z, e, tangent))
    }

    fn reset_trial_to_commit(&mut self) {
        self.t_strain = self.c_strain;
        self.t_stress = self.c_stress;
        self.t_tangent = self.c_tangent;
        self.t_z = self.c_z;
        self.t_energy = self.c_energy;
    }
}

impl UniaxialMaterial for BoucWen {
    fn type_name(&self) -> &'static str {
        "BoucWen"
    }

    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() {
            self.reset_trial_to_commit();
            return Err(FeaError::NonFinite(format!("BoucWen: strain = {strain}")));
        }
        if !rate.is_finite() {
            self.reset_trial_to_commit();
            return Err(FeaError::NonFinite(format!("BoucWen: rate = {rate}")));
        }
        match self.solve_trial(strain) {
            Ok((z, e, tan)) => {
                let stress = self.alpha * self.ko * strain + (1.0 - self.alpha) * self.ko * z;
                if !stress.is_finite() {
                    self.reset_trial_to_commit();
                    return Err(FeaError::NonFinite(format!(
                        "BoucWen: non-finite stress at strain={strain}, z={z}"
                    )));
                }
                self.t_strain = strain;
                self.t_z = z;
                self.t_energy = e;
                self.t_stress = stress;
                self.t_tangent = tan;
                Ok(())
            }
            Err(err) => {
                self.reset_trial_to_commit();
                Err(err)
            }
        }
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
        self.alpha * self.ko + (1.0 - self.alpha) * self.ko * self.ao
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.c_strain = self.t_strain;
        self.c_stress = self.t_stress;
        self.c_tangent = self.t_tangent;
        self.c_z = self.t_z;
        self.c_energy = self.t_energy;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.reset_trial_to_commit();
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.c_strain = 0.0;
        self.c_stress = 0.0;
        self.c_tangent = self.initial_tangent();
        self.c_z = 0.0;
        self.c_energy = 0.0;
        self.revert_to_last_commit()
    }

    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        let state = |strain: f64, stress: f64, tangent: f64, z: f64, e: f64| {
            StateValue::obj(vec![
                ("strain", StateValue::num(strain)),
                ("stress", StateValue::num(stress)),
                ("tangent", StateValue::num(tangent)),
                ("z", StateValue::num(z)),
                ("e", StateValue::num(e)),
            ])
        };
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("BoucWen")),
            ("alpha", StateValue::num(self.alpha)),
            ("ko", StateValue::num(self.ko)),
            ("n", StateValue::num(self.n)),
            ("gamma", StateValue::num(self.gamma)),
            ("beta", StateValue::num(self.beta)),
            ("Ao", StateValue::num(self.ao)),
            ("deltaA", StateValue::num(self.delta_a)),
            ("deltaNu", StateValue::num(self.delta_nu)),
            ("deltaEta", StateValue::num(self.delta_eta)),
            (
                "state",
                StateValue::obj(vec![
                    (
                        "commit",
                        state(
                            self.c_strain,
                            self.c_stress,
                            self.c_tangent,
                            self.c_z,
                            self.c_energy,
                        ),
                    ),
                    (
                        "trial",
                        state(
                            self.t_strain,
                            self.t_stress,
                            self.t_tangent,
                            self.t_z,
                            self.t_energy,
                        ),
                    ),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "BoucWen snapshot",
            &[
                "type", "alpha", "ko", "n", "gamma", "beta", "Ao", "deltaA", "deltaNu", "deltaEta",
                "state",
            ],
        )?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys("BoucWen state", &["commit", "trial"])?;
        let c = st.req_obj("commit")?;
        let t = st.req_obj("trial")?;
        let state_keys = ["strain", "stress", "tangent", "z", "e"];
        c.check_known_keys("BoucWen commit state", &state_keys)?;
        t.check_known_keys("BoucWen trial state", &state_keys)?;
        self.c_strain = c.req_f64("strain")?;
        self.c_stress = c.req_f64("stress")?;
        self.c_tangent = c.req_f64("tangent")?;
        self.c_z = c.req_f64("z")?;
        self.c_energy = c.req_f64("e")?;
        self.t_strain = t.req_f64("strain")?;
        self.t_stress = t.req_f64("stress")?;
        self.t_tangent = t.req_f64("tangent")?;
        self.t_z = t.req_f64("z")?;
        self.t_energy = t.req_f64("e")?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mat() -> BoucWen {
        BoucWen::new(0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0).unwrap()
    }

    fn drive(m: &mut BoucWen, e: f64) -> (f64, f64) {
        m.set_trial_strain(e, 0.0).unwrap();
        let out = (m.stress(), m.tangent());
        m.commit_state().unwrap();
        out
    }

    #[test]
    fn type_initial_tangent_and_rejects_bad_params() {
        let m = mat();
        assert_eq!(m.type_name(), "BoucWen");
        assert_eq!(m.initial_tangent(), 1000.0);
        assert_eq!(m.alpha(), 0.02);
        assert_eq!(m.ko(), 1000.0);
        assert_eq!(m.n(), 1.0);
        for (name, r) in [
            (
                "alpha -0.1",
                BoucWen::new(-0.1, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0),
            ),
            (
                "alpha 1",
                BoucWen::new(1.0, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0),
            ),
            (
                "ko 0",
                BoucWen::new(0.02, 0.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0),
            ),
            (
                "n 0",
                BoucWen::new(0.02, 1000.0, 0.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0),
            ),
            (
                "Ao 0",
                BoucWen::new(0.02, 1000.0, 1.0, 0.5, 0.5, 0.0, 0.0, 0.0, 0.0),
            ),
            (
                "deltaA -1",
                BoucWen::new(0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, -1.0, 0.0, 0.0),
            ),
            (
                "deltaNu -1",
                BoucWen::new(0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, -1.0, 0.0),
            ),
            (
                "deltaEta -1",
                BoucWen::new(0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, -1.0),
            ),
        ] {
            assert_eq!(r.unwrap_err().code(), "badArgs", "{name}");
        }
        assert_eq!(
            BoucWen::new(f64::NAN, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0)
                .unwrap_err()
                .code(),
            "nonFinite"
        );
        assert_eq!(
            BoucWen::new(0.02, f64::INFINITY, 1.0, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0)
                .unwrap_err()
                .code(),
            "nonFinite"
        );
        let mut m = mat();
        assert_eq!(
            m.set_trial_strain(f64::NAN, 0.0).unwrap_err().code(),
            "nonFinite"
        );
        assert_eq!(
            m.set_trial_strain(0.0, f64::INFINITY).unwrap_err().code(),
            "nonFinite"
        );
    }

    #[test]
    fn monotone_one_step_matches_closed_form() {
        // One-step implicit Euler with beta+gamma=1, n=1: z = eps/(1+eps)
        let mut m = mat();
        for e in [1e-5, 1e-4, 1e-3, 1e-2, 0.05, 0.1] {
            let mut mm = mat();
            mm.set_trial_strain(e, 0.0).unwrap();
            let z = e / (1.0 + e);
            let sig = 0.02 * 1000.0 * e + 0.98 * 1000.0 * z;
            let tan = 0.02 * 1000.0 + 0.98 * 1000.0 / (1.0 + e) / (1.0 + e);
            assert!(
                (mm.stress() - sig).abs() < 1e-10,
                "e={e} sig={}",
                mm.stress()
            );
            assert!(
                (mm.tangent() - tan).abs() < 1e-7,
                "e={e} tan={}",
                mm.tangent()
            );
        }
        // 大应变单向：z→1，切线→alpha*ko=20
        m.set_trial_strain(100.0, 0.0).unwrap();
        assert!((m.tangent() - 20.0).abs() < 0.2, "tan={}", m.tangent());
        m.commit_state().unwrap();
        // 同一点从不同方向到达的应力不同（滞回）
        let mut up = mat();
        let (s_up, _) = {
            let (a, b) = drive(&mut up, 0.001);
            drive(&mut up, 0.002);
            // redo legacy: use separate fresh for clean compare below
            (a, b)
        };
        let _ = s_up;
        let mut fresh = mat();
        let (s_load, _) = drive(&mut fresh, 0.002);
        let mut looped = mat();
        for e in [0.004, 0.002] {
            looped.set_trial_strain(e, 0.0).unwrap();
            looped.commit_state().unwrap();
        }
        let s_unload = looped.stress();
        assert!(
            (s_unload - s_load).abs() > 1e-3,
            "load {s_load} vs unload {s_unload}"
        );
    }

    #[test]
    fn hysteresis_dissipates_energy_and_closes() {
        // 闭合循环：回到同一点的应力低于/高于初始包络并形成滞回，循环耗能 > 0。
        let mut m = mat();
        // 正向加载到 0.05，反向到 -0.05，再回到 0.05
        let path = [
            0.01, 0.02, 0.05, 0.02, 0.0, -0.02, -0.05, -0.02, 0.0, 0.02, 0.05,
        ];
        let mut work = 0.0;
        let mut prev_e = 0.0;
        let mut prev_s = 0.0;
        let mut peak_pos = 0.0f64;
        for e in path {
            let (s, _t) = drive(&mut m, e);
            work += 0.5 * (s + prev_s) * (e - prev_e);
            prev_e = e;
            prev_s = s;
            peak_pos = peak_pos.max(e);
        }
        // 循环加载→卸载→反向→再加载的净耗散功为正（trapezoid 积分）
        assert!(work > 0.0, "closed hysteresis work = {work}");
        assert!(peak_pos == 0.05);
        // 加载与反向卸载到同一应变应力不同
        let mut a = mat();
        let (s_peak, _) = drive(&mut a, 0.02);
        let mut b = mat();
        for e in [0.02, 0.01] {
            b.set_trial_strain(e, 0.0).unwrap();
            b.commit_state().unwrap();
        }
        assert!(
            b.stress() < s_peak,
            "unload {} vs load {}",
            b.stress(),
            s_peak
        );
    }

    #[test]
    fn commit_revert_clone_and_zero_increment() {
        let mut m = mat();
        let (s1, t1) = drive(&mut m, 0.002);
        assert!((s1 - 1.99608782435).abs() < 1e-10);
        assert!((t1 - 996.091728718).abs() < 1e-8);
        m.set_trial_strain(0.004, 0.0).unwrap();
        assert!(m.stress() > s1);
        m.revert_to_last_commit().unwrap();
        assert_eq!(m.strain(), 0.002);
        assert!((m.stress() - s1).abs() < 1e-12);
        assert!((m.tangent() - t1).abs() < 1e-12);
        // 零增量（同应变）保持应力，但切线按 OpenSees 公式重算（非 committed 切线）
        m.set_trial_strain(0.002, 0.0).unwrap();
        assert!((m.stress() - s1).abs() < 1e-12);
        let zero_tan = m.tangent();
        assert!(
            (zero_tan - 1000.0).abs() < 1.0,
            "zero-increment tan {zero_tan}"
        );
        m.commit_state().unwrap();

        let mut c = m.clone_box();
        c.set_trial_strain(-0.004, 0.0).unwrap();
        let cs = c.stress();
        m.set_trial_strain(0.006, 0.0).unwrap();
        assert!(m.stress() > s1);
        assert_eq!(c.stress(), cs, "clone independent");
        m.revert_to_start().unwrap();
        assert_eq!(m.strain(), 0.0);
        assert_eq!(m.stress(), 0.0);
        assert_eq!(m.tangent(), 1000.0);
    }

    #[test]
    fn degradation_params_affect_response() {
        let mut a = mat();
        let mut b = BoucWen::new(0.02, 1000.0, 1.0, 0.5, 0.5, 1.0, 0.05, 0.05, 0.05).unwrap();
        for e in [0.001, 0.005, 0.02, 0.05, 0.02, 0.0, -0.02] {
            a.set_trial_strain(e, 0.0).unwrap();
            b.set_trial_strain(e, 0.0).unwrap();
            a.commit_state().unwrap();
            b.commit_state().unwrap();
        }
        assert!(b.stress() != a.stress());
    }

    #[test]
    fn initial_tangent_and_state_with_ao_not_one() {
        // OpenSees 3.8 实测：initialTangent = α·ko + (1−α)·ko·Ao；
        // setStrain(0) 后 z=0 → getTangent = ko；revert_to_start 回到初始切线。
        let mut m = BoucWen::new(0.0, 1000.0, 1.0, 0.5, 0.5, 0.01, 0.0, 0.0, 0.0).unwrap();
        assert_eq!(m.initial_tangent(), 10.0);
        assert_eq!(m.tangent(), 10.0);
        assert_eq!(m.stress(), 0.0);
        m.commit_state().unwrap();
        assert_eq!(m.tangent(), 10.0);
        m.set_trial_strain(0.0, 0.0).unwrap();
        assert_eq!(m.stress(), 0.0);
        assert_eq!(m.tangent(), 1000.0);
        m.commit_state().unwrap();
        assert_eq!(m.tangent(), 1000.0);
        // OpenSees 实测响应（alpha=0, ko=1000, Ao=0.01, ε=0.001）
        m.set_trial_strain(0.001, 0.0).unwrap();
        assert!((m.stress() - 0.00999000999000999).abs() < 1e-12);
        assert!((m.tangent() - 9.980029960049942).abs() < 1e-9);
        m.commit_state().unwrap();
        m.revert_to_start().unwrap();
        assert_eq!(m.strain(), 0.0);
        assert_eq!(m.stress(), 0.0);
        assert_eq!(m.tangent(), 10.0);
        assert_eq!(m.initial_tangent(), 10.0);

        // alpha 非零 + Ao=2（OpenSees 实测 fresh=1980 / setStrain(0)=1000）
        let mut m = BoucWen::new(0.02, 1000.0, 1.0, 0.5, 0.5, 2.0, 0.0, 0.0, 0.0).unwrap();
        assert_eq!(m.initial_tangent(), 1980.0);
        assert_eq!(m.tangent(), 1980.0);
        m.set_trial_strain(0.0, 0.0).unwrap();
        assert_eq!(m.tangent(), 1000.0);
        m.commit_state().unwrap();
        assert_eq!(m.tangent(), 1000.0);
        m.revert_to_start().unwrap();
        assert_eq!(m.tangent(), 1980.0);
        assert_eq!(m.initial_tangent(), 1980.0);

        // alpha=0, Ao=2：initial = 2000；setStrain(0) = 1000；revert_to_start 恢复 2000
        let mut m = BoucWen::new(0.0, 1000.0, 1.0, 0.5, 0.5, 2.0, 0.0, 0.0, 0.0).unwrap();
        assert_eq!(m.initial_tangent(), 2000.0);
        assert_eq!(m.tangent(), 2000.0);
        m.set_trial_strain(0.0, 0.0).unwrap();
        assert_eq!(m.tangent(), 1000.0);
        m.revert_to_start().unwrap();
        assert_eq!(m.tangent(), 2000.0);
        // alpha=0.3, Ao=2：300 + 0.7·1000·2 = 1700（OpenSees 实测）
        let m = BoucWen::new(0.3, 1000.0, 1.0, 0.5, 0.5, 2.0, 0.0, 0.0, 0.0).unwrap();
        assert_eq!(m.initial_tangent(), 1700.0);
        assert_eq!(m.tangent(), 1700.0);
    }

    #[test]
    fn multi_root_n10_and_large_reverse_match_opensees() {
        // n=10 多根路径（OpenSees 3.8 固定初值 z=0.01 选根；旧实现从 committed z 起算给
        // 1641.756072 / 159.928561 而非以下 OpenSees 值）。含重复点（零增量重算切线）。
        let mut m = BoucWen::new(0.0, 1000.0, 10.0, 1.0, 0.5, 2.0, 0.0, 0.0, 0.0).unwrap();
        for (e, s, t) in [
            (0.0, 0.0, 1000.0),
            (0.5, 850.8539872886652, 618.1515136963961),
            (0.5, 850.8539872886652, 1900.56932485911),
            (-0.5, -850.8539872886653, 377.6709123064399),
            (0.25, 636.8081804941596, 1661.6193261933852),
            (0.0, 136.80818078125802, 2000.00004082254),
            (-0.5, -791.1443637032834, 971.3353229367642),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-7, "n10({e}) sig={gs} vs {s}");
            assert!((gt - t).abs() < 1e-6, "n10({e}) tan={gt} vs {t}");
        }
        // 大步长反向（n=1）
        let mut m = mat();
        for (e, s, t) in [
            (0.0, 0.0, 1000.0),
            (0.25, 201.0, 647.2),
            (-0.35, -251.99999999999997, 479.375),
            (0.5, 327.8378378378379, 377.9254930606282),
            (-0.1, -170.8513513513513, 526.9679054054054),
            (0.2, 100.26819126819134, 699.7936990244682),
        ] {
            let (gs, gt) = drive(&mut m, e);
            assert!((gs - s).abs() < 1e-8, "big({e}) sig={gs} vs {s}");
            assert!((gt - t).abs() < 1e-7, "big({e}) tan={gt} vs {t}");
        }
        // 零增量重算切线：同应变重复调用应力不变、切线按公式重算（可与新状态一致）
        let mut z = mat();
        drive(&mut z, 0.002);
        let s_commit = z.stress();
        let t_commit = z.tangent();
        z.set_trial_strain(0.002, 0.0).unwrap();
        assert_eq!(z.stress(), s_commit);
        assert!((z.tangent() - 1000.0).abs() < 1e-9);
        assert!(
            (z.tangent() - t_commit).abs() > 1e-3,
            "zero increment recomputes"
        );
        let t_zero = z.tangent();
        z.set_trial_strain(0.002, 0.0).unwrap();
        assert_eq!(z.tangent(), t_zero);
    }

    #[test]
    fn newton_failure_rolls_back_and_recovers() {
        let params = || BoucWen::new(0.0, 1000.0, 0.5, -1.0, 1.0, 0.01, 0.1, 0.1, 0.1).unwrap();
        let mut m = params();
        m.set_trial_strain(0.0, 0.0).unwrap();
        assert_eq!(m.tangent(), 1000.0);
        m.commit_state().unwrap();
        let committed = m.snapshot().unwrap();
        // 极端 n=0.5, ε=1000：OpenSees 告警并返回最后迭代值（σ=938693.108）；
        // fea.js 返回 convergence 并回滚 trial 到 committed 等价状态。
        let err = m.set_trial_strain(1000.0, 0.0).unwrap_err();
        assert_eq!(err.code(), "convergence");
        let msg = err.to_string();
        assert!(msg.contains("BoucWen"), "{msg}");
        assert!(msg.contains("iter=20"), "{msg}");
        assert_eq!(m.strain(), 0.0);
        assert_eq!(m.stress(), 0.0);
        assert_eq!(m.tangent(), 1000.0);
        assert_eq!(m.snapshot().unwrap(), committed, "trial must roll back");
        m.revert_to_last_commit().unwrap();
        assert_eq!(m.snapshot().unwrap(), committed);
        // 后续合法应变不受污染：与新鲜材料同路径一致
        m.set_trial_strain(0.002, 0.0).unwrap();
        assert!((m.stress() - 0.019991923295282477).abs() < 1e-12);
        assert!((m.tangent() - 9.987888236849237).abs() < 1e-9);
        m.commit_state().unwrap();
        let after_commit = m.snapshot().unwrap();
        // 已 committed 非零状态下另一应变失败：仍保持该 committed 状态
        let err2 = m.set_trial_strain(1000.0, 0.0).unwrap_err();
        assert_eq!(err2.code(), "convergence");
        assert_eq!(m.snapshot().unwrap(), after_commit);
        m.set_trial_strain(-0.001, 0.0).unwrap();
        assert!((m.stress() - -0.009986883670178004).abs() < 1e-12);
        assert!((m.tangent() - 9.980837217615036).abs() < 1e-9);
        m.commit_state().unwrap();

        // f_z = 0（奇异）：n=2、0→50→-50 首步即 f_z=0 → convergence，状态回滚
        let mut m = BoucWen::new(0.0, 1000.0, 2.0, 1.0, 0.5, 2.0, 0.0, 0.0, 0.0).unwrap();
        for e in [0.0, 50.0] {
            m.set_trial_strain(e, 0.0).unwrap();
            m.commit_state().unwrap();
        }
        let committed = m.snapshot().unwrap();
        let err = m.set_trial_strain(-50.0, 0.0).unwrap_err();
        assert_eq!(err.code(), "convergence");
        assert!(err.to_string().contains("iter=1"), "{err}");
        assert!(err.to_string().contains("f_z"), "{err}");
        assert_eq!(m.snapshot().unwrap(), committed);
        // 失败后其他应变仍可继续（与连续路径一致）
        let mut fresh = BoucWen::new(0.0, 1000.0, 2.0, 1.0, 0.5, 2.0, 0.0, 0.0, 0.0).unwrap();
        for e in [0.0, 50.0, 10.0] {
            fresh.set_trial_strain(e, 0.0).unwrap();
            fresh.commit_state().unwrap();
        }
        m.set_trial_strain(10.0, 0.0).unwrap();
        assert_eq!(m.stress(), fresh.stress());
        assert_eq!(m.tangent(), fresh.tangent());

        // 非有限中间量：ε=1e308 → eval 溢出 NaN → nonFinite，状态回滚
        let mut m = mat();
        let committed = m.snapshot().unwrap();
        let err = m.set_trial_strain(1e308, 0.0).unwrap_err();
        assert_eq!(err.code(), "nonFinite");
        let msg = err.to_string();
        assert!(msg.contains("BoucWen"), "{msg}");
        assert!(msg.contains("strain="), "{msg}");
        assert!(msg.contains("iter="), "{msg}");
        assert_eq!(m.snapshot().unwrap(), committed);
        // 非有限输入同样回滚并报 nonFinite
        let err = m.set_trial_strain(f64::NAN, 0.0).unwrap_err();
        assert_eq!(err.code(), "nonFinite");
        assert_eq!(m.snapshot().unwrap(), committed);
        m.set_trial_strain(0.001, 0.0).unwrap();
        assert!(m.stress().is_finite());
    }

    #[test]
    fn snapshot_roundtrip_and_errors() {
        let mut m = mat();
        for e in [0.01, 0.03, -0.02] {
            drive(&mut m, e);
        }
        m.set_trial_strain(0.015, 0.0).unwrap();
        let snap = m.snapshot().unwrap();
        let mut r = mat();
        r.restore_state(&snap).unwrap();
        assert_eq!(r.snapshot().unwrap(), snap);
        assert_eq!(r.strain(), m.strain());
        assert_eq!(r.stress(), m.stress());
        assert_eq!(r.tangent(), m.tangent());
        // restore 后继续与原件一致
        m.set_trial_strain(-0.01, 0.0).unwrap();
        r.set_trial_strain(-0.01, 0.0).unwrap();
        assert!((m.stress() - r.stress()).abs() < 1e-12);
        assert!((m.tangent() - r.tangent()).abs() < 1e-12);
        // 未知字段严格拒绝
        let mut bad = snap.clone();
        if let StateValue::Obj(ref mut pairs) = bad {
            pairs.push(("extra".to_string(), StateValue::num(1.0)));
        }
        let mut q = mat();
        assert_eq!(q.restore_state(&bad).unwrap_err().code(), "badArgs");
    }
}
