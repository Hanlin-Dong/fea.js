// SPDX-License-Identifier: MIT OR Apache-2.0
//! `ElasticIsotropic` — 线弹性各向同性连续体材料（M4-01；3D 母本，`clone_for_form` 生成平面/三维形式）。
//!
//! 本构（Hooke 定律；应变顺序 `[ε11, ε22, (ε33,) γ12, (γ23, γ31)]`，工程剪应变 `γ = 2ε`）：
//! - 平面应力 `PlaneStress`（`dim = 3`）：`σ = E/(1−ν²)·[[1,ν,0],[ν,1,0],[0,0,(1−ν)/2]]·ε`
//! - 平面应变 `PlaneStrain`（`dim = 3`）：`σ = E/((1+ν)(1−2ν))·[[1−ν,ν,0],[ν,1−ν,0],[0,0,(1−2ν)/2]]·ε`
//! - 三维 `ThreeD`（`dim = 6`）：`σ = λ·tr(ε)·I + 2μ·ε`（剪切块 `μ·γ`），`λ = Eν/((1+ν)(1−2ν))`、
//!   `μ = E/(2(1+ν))`。
//!
//! 公式出处：Timoshenko & Goodier, *Theory of Elasticity*, 3rd ed. (1970) §3；Bathe, *Finite Element
//! Procedures* (1996) §4.3.2。验证见 `docs/specs/M4-01-ndmaterial-2d-continuum.md`。

use feajs_core::{FeaError, NDMaterial, StateValue, StressForm};

/// 线弹性各向同性材料（参数 `E`、`nu`）。
#[derive(Clone, Debug)]
pub struct ElasticIsotropic {
    e: f64,
    nu: f64,
    form: StressForm,
    dim: usize,
    strain: Vec<f64>,
    stress: Vec<f64>,
    tangent: Vec<f64>,
    c_strain: Vec<f64>,
}

impl ElasticIsotropic {
    /// 构造 3D 母本（`dim = 6`）：`E` 有限且 `> 0`；`nu` 有限且 `-1 < nu < 0.5`。
    pub fn new(e: f64, nu: f64) -> Result<Self, FeaError> {
        Self::with_form(e, nu, StressForm::ThreeD)
    }

    /// 指定应力形式构造材料（单元构造时由 `clone_for_form` 使用）。
    pub fn with_form(e: f64, nu: f64, form: StressForm) -> Result<Self, FeaError> {
        if !e.is_finite() {
            return Err(FeaError::NonFinite(format!("ElasticIsotropic: E = {e}")));
        }
        if e <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticIsotropic: E must be > 0, got {e}"
            )));
        }
        if !nu.is_finite() {
            return Err(FeaError::NonFinite(format!("ElasticIsotropic: nu = {nu}")));
        }
        if !(-1.0 < nu && nu < 0.5) {
            return Err(FeaError::bad_args(format!(
                "ElasticIsotropic: nu must satisfy -1 < nu < 0.5, got {nu}"
            )));
        }
        let dim = match form {
            StressForm::PlaneStress | StressForm::PlaneStrain => 3,
            StressForm::ThreeD => 6,
        };
        let tangent = isotropic_tangent(e, nu, form);
        Ok(Self {
            e,
            nu,
            form,
            dim,
            strain: vec![0.0; dim],
            stress: vec![0.0; dim],
            tangent,
            c_strain: vec![0.0; dim],
        })
    }

    /// 弹性模量。
    pub fn e(&self) -> f64 {
        self.e
    }

    /// 泊松比。
    pub fn nu(&self) -> f64 {
        self.nu
    }

    /// 当前应力形式。
    pub fn form(&self) -> StressForm {
        self.form
    }

    fn recompute_stress(&mut self) {
        for i in 0..self.dim {
            let mut s = 0.0;
            for j in 0..self.dim {
                s += self.tangent[i * self.dim + j] * self.strain[j];
            }
            self.stress[i] = if s == 0.0 { 0.0 } else { s };
        }
    }
}

/// `dim × dim` 行主序弹性矩阵（`D = ∂σ/∂ε`）。
fn isotropic_tangent(e: f64, nu: f64, form: StressForm) -> Vec<f64> {
    match form {
        StressForm::PlaneStress => {
            let c = e / (1.0 - nu * nu);
            let g = e / (2.0 * (1.0 + nu));
            vec![c, c * nu, 0.0, c * nu, c, 0.0, 0.0, 0.0, g]
        }
        StressForm::PlaneStrain => {
            let c = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
            let g = e / (2.0 * (1.0 + nu));
            vec![
                c * (1.0 - nu),
                c * nu,
                0.0,
                c * nu,
                c * (1.0 - nu),
                0.0,
                0.0,
                0.0,
                g,
            ]
        }
        StressForm::ThreeD => {
            let c = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
            let lam = c * nu;
            let diag = c * (1.0 - nu);
            let g = e / (2.0 * (1.0 + nu));
            vec![
                diag, lam, lam, 0.0, 0.0, 0.0, //
                lam, diag, lam, 0.0, 0.0, 0.0, //
                lam, lam, diag, 0.0, 0.0, 0.0, //
                0.0, 0.0, 0.0, g, 0.0, 0.0, //
                0.0, 0.0, 0.0, 0.0, g, 0.0, //
                0.0, 0.0, 0.0, 0.0, 0.0, g,
            ]
        }
    }
}

impl NDMaterial for ElasticIsotropic {
    fn type_name(&self) -> &'static str {
        "ElasticIsotropic"
    }

    fn dim(&self) -> usize {
        self.dim
    }

    fn set_trial_strain(&mut self, strain: &[f64]) -> Result<(), FeaError> {
        if strain.len() != self.dim {
            return Err(FeaError::bad_args(format!(
                "ElasticIsotropic: expected {} strain components, got {}",
                self.dim,
                strain.len()
            )));
        }
        for (i, &v) in strain.iter().enumerate() {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "ElasticIsotropic: strain[{i}] = {v}"
                )));
            }
        }
        self.strain.copy_from_slice(strain);
        self.recompute_stress();
        Ok(())
    }

    fn strain(&self) -> &[f64] {
        &self.strain
    }

    fn stress(&self) -> &[f64] {
        &self.stress
    }

    fn tangent(&self) -> &[f64] {
        &self.tangent
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.c_strain.copy_from_slice(&self.strain);
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.strain.copy_from_slice(&self.c_strain);
        self.recompute_stress();
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.strain.fill(0.0);
        self.stress.fill(0.0);
        self.c_strain.fill(0.0);
        Ok(())
    }

    fn clone_for_form(&self, form: StressForm) -> Result<Box<dyn NDMaterial>, FeaError> {
        Ok(Box::new(Self::with_form(self.e, self.nu, form)?))
    }

    fn clone_box(&self) -> Box<dyn NDMaterial> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        let form = match self.form {
            StressForm::PlaneStress => "PlaneStress",
            StressForm::PlaneStrain => "PlaneStrain",
            StressForm::ThreeD => "ThreeD",
        };
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("ElasticIsotropic")),
            ("E", StateValue::num(self.e)),
            ("nu", StateValue::num(self.nu)),
            ("form", StateValue::str(form)),
            (
                "state",
                StateValue::obj(vec![
                    ("strain", StateValue::f64s(&self.strain)),
                    ("stress", StateValue::f64s(&self.stress)),
                    ("tangent", StateValue::f64s(&self.tangent)),
                    ("cStrain", StateValue::f64s(&self.c_strain)),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "ElasticIsotropic snapshot",
            &["type", "E", "nu", "form", "state"],
        )?;
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "ElasticIsotropic state",
            &["strain", "stress", "tangent", "cStrain"],
        )?;
        let strain = st.req_f64_vec("strain")?;
        let stress = st.req_f64_vec("stress")?;
        let tangent = st.req_f64_vec("tangent")?;
        let c_strain = st.req_f64_vec("cStrain")?;
        let dim = self.dim;
        if strain.len() != dim
            || stress.len() != dim
            || tangent.len() != dim * dim
            || c_strain.len() != dim
        {
            return Err(FeaError::bad_args(format!(
                "ElasticIsotropic snapshot: vector lengths do not match dim={dim}"
            )));
        }
        self.strain = strain;
        self.stress = stress;
        self.tangent = tangent;
        self.c_strain = c_strain;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-12
    }

    #[test]
    fn validation() {
        assert!(matches!(
            ElasticIsotropic::new(f64::NAN, 0.3),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            ElasticIsotropic::new(f64::INFINITY, 0.3),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            ElasticIsotropic::new(1000.0, f64::NAN),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            ElasticIsotropic::new(1000.0, f64::INFINITY),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            ElasticIsotropic::new(0.0, 0.3),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticIsotropic::new(-1.0, 0.3),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticIsotropic::new(1000.0, -1.0),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticIsotropic::new(1000.0, 0.5),
            Err(FeaError::BadArgs(_))
        ));
        assert!(ElasticIsotropic::new(1000.0, -0.999).is_ok());
        assert!(ElasticIsotropic::new(1000.0, 0.499).is_ok());
        // 3D 母本 dim = 6
        let m = ElasticIsotropic::new(1000.0, 0.3).unwrap();
        assert_eq!(m.type_name(), "ElasticIsotropic");
        assert_eq!(m.dim(), 6);
        assert_eq!(m.form(), StressForm::ThreeD);
    }

    #[test]
    fn plane_stress_and_plane_strain_matrices() {
        let e = 1000.0;
        let nu = 0.3;
        let eps = [0.001, -0.0005, 0.002];

        let mut ps = ElasticIsotropic::with_form(e, nu, StressForm::PlaneStress).unwrap();
        assert_eq!(ps.dim(), 3);
        ps.set_trial_strain(&eps).unwrap();
        let c = e / (1.0 - nu * nu);
        let g = e / (2.0 * (1.0 + nu));
        assert!(close(ps.stress()[0], c * (eps[0] + nu * eps[1])));
        assert!(close(ps.stress()[1], c * (nu * eps[0] + eps[1])));
        assert!(close(ps.stress()[2], g * eps[2]));
        assert_eq!(ps.tangent().len(), 9);
        assert!(close(ps.tangent()[0], c));
        assert!(close(ps.tangent()[1], c * nu));
        assert!(close(ps.tangent()[8], g));
        // 对称
        assert_eq!(ps.tangent()[1], ps.tangent()[3]);
        assert_eq!(ps.tangent()[2], ps.tangent()[6]);

        let mut pe = ElasticIsotropic::with_form(e, nu, StressForm::PlaneStrain).unwrap();
        pe.set_trial_strain(&eps).unwrap();
        let cc = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
        assert!(close(
            pe.stress()[0],
            cc * ((1.0 - nu) * eps[0] + nu * eps[1])
        ));
        assert!(close(
            pe.stress()[1],
            cc * (nu * eps[0] + (1.0 - nu) * eps[1])
        ));
        assert!(close(pe.stress()[2], g * eps[2]));
        assert!(close(pe.tangent()[0], cc * (1.0 - nu)));
        assert!(close(pe.tangent()[8], g));
        // 平面应变 σ33 = ν(σ11 + σ22)（线弹性结果）
        let s33 = pe.stress()[0] + pe.stress()[1];
        assert!(close(s33, cc * (eps[0] + eps[1])));
    }

    #[test]
    fn three_d_material_behavior() {
        let e = 2100.0;
        let nu = 0.25;
        let mut m = ElasticIsotropic::new(e, nu).unwrap();
        let g = e / (2.0 * (1.0 + nu));
        let lam = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
        // 单轴应变状态 ε11 = 0.001，其余 0 → σ11 = (λ + 2μ)·0.001；σ22 = σ33 = λ·0.001
        m.set_trial_strain(&[0.001, 0.0, 0.0, 0.0, 0.0, 0.0])
            .unwrap();
        assert!(close(m.stress()[0], (lam + 2.0 * g) * 0.001));
        assert!(close(m.stress()[1], lam * 0.001));
        assert!(close(m.stress()[2], lam * 0.001));
        assert_eq!(m.stress()[3..], [0.0, 0.0, 0.0]);
        // 剪切：τ12 = G γ12
        m.set_trial_strain(&[0.0, 0.0, 0.0, 0.002, -0.001, 0.003])
            .unwrap();
        assert!(close(m.stress()[3], g * 0.002));
        assert!(close(m.stress()[4], g * -0.001));
        assert!(close(m.stress()[5], g * 0.003));
        let t = m.tangent();
        assert_eq!(t.len(), 36);
        assert!(close(t[0], lam + 2.0 * g));
        assert!(close(t[1], lam));
        assert!(close(t[3 * 6 + 3], g));
        assert!(close(t[5 * 6 + 5], g));
    }

    #[test]
    fn errors_on_bad_strain_and_state_commit_revert_clone() {
        let mut m = ElasticIsotropic::with_form(1000.0, 0.3, StressForm::PlaneStress).unwrap();
        assert!(matches!(
            m.set_trial_strain(&[0.0, 0.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            m.set_trial_strain(&[f64::NAN, 0.0, 0.0]),
            Err(FeaError::NonFinite(_))
        ));
        m.set_trial_strain(&[0.001, 0.0, 0.0]).unwrap();
        m.commit_state().unwrap();
        m.set_trial_strain(&[0.002, 0.0, 0.0]).unwrap();
        m.revert_to_last_commit().unwrap();
        assert_eq!(m.strain(), &[0.001, 0.0, 0.0]);
        assert!(close(m.stress()[0], 1000.0 / (1.0 - 0.09) * 0.001));
        m.revert_to_start().unwrap();
        assert_eq!(m.strain(), &[0.0, 0.0, 0.0]);
        assert_eq!(m.stress(), &[0.0, 0.0, 0.0]);
        // clone_box 独立
        m.set_trial_strain(&[0.001, 0.0, 0.0]).unwrap();
        let mut c = m.clone_box();
        c.set_trial_strain(&[0.003, 0.0, 0.0]).unwrap();
        assert!(close(m.stress()[0], 1000.0 / 0.91 * 0.001));
        assert!(close(c.stress()[0], 1000.0 / 0.91 * 0.003));
        // clone_for_form 生成独立的新材料，dim 对应
        let ps = m.clone_for_form(StressForm::PlaneStress).unwrap();
        assert_eq!(ps.dim(), 3);
        assert_eq!(ps.strain(), &[0.0, 0.0, 0.0]);
        let pe = m.clone_for_form(StressForm::PlaneStrain).unwrap();
        assert_eq!(pe.dim(), 3);
        let t3 = m.clone_for_form(StressForm::ThreeD).unwrap();
        assert_eq!(t3.dim(), 6);
    }
}
