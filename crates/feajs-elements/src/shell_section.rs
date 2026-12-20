// SPDX-License-Identifier: MIT OR Apache-2.0
//! `ElasticMembranePlateSection` — 弹性膜-板壳截面（M4-03）。
//!
//! 平壳截面参数：`E`（弹性模量，`> 0`）、`nu`（泊松比，`-1 < nu < 0.5`）、
//! `h`（壳厚，`> 0`）。用于 `ShellMITC4` 的膜（平面应力）+ 板弯曲（Mindlin–Reissner）
//! 本构矩阵：
//! - 膜刚度 `C_m = E·h/(1−ν²) · [[1, ν, 0], [ν, 1, 0], [0, 0, (1−ν)/2]]`
//! - 弯曲刚度 `D_b = E·h³/(12(1−ν²)) · [[1, ν, 0], [ν, 1, 0], [0, 0, (1−ν)/2]]`
//! - 横向剪切刚度 `C_s = (5/6)·G·h·I₂`，`G = E/(2(1+ν))`
//! - 钻转（drilling）稳定化系数 `G·h`
//!
//! 公式出处：Bathe, *Finite Element Procedures* (1996) §5.3/§5.4；Cook, Malkus,
//! Plesha & Witt, *Concepts and Applications of Finite Element Analysis*, 4th ed.
//! (2002) §6/§11。实现按论文公式独立完成，以 OpenSees 3.8 `ShellMITC4` 黑盒对拍
//! 校准离散约定（见 `docs/specs/M4-03-shell-mitc4-rigid-diaphragm.md`）。

use feajs_core::FeaError;

/// 弹性膜-板壳截面（`E, nu, h`）。
#[derive(Clone, Debug, PartialEq)]
pub struct ElasticMembranePlateSection {
    e: f64,
    nu: f64,
    h: f64,
}

impl ElasticMembranePlateSection {
    /// 构造并校验：`E > 0`、`-1 < nu < 0.5`、`h > 0`；任一非有限 → `nonFinite`；
    /// 越界 → `badArgs`。
    pub fn new(e: f64, nu: f64, h: f64) -> Result<Self, FeaError> {
        if !e.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "ElasticMembranePlateSection: E = {e}"
            )));
        }
        if !nu.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "ElasticMembranePlateSection: nu = {nu}"
            )));
        }
        if !h.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "ElasticMembranePlateSection: h = {h}"
            )));
        }
        if e <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticMembranePlateSection: E must be > 0, got {e}"
            )));
        }
        if !(nu > -1.0 && nu < 0.5) {
            return Err(FeaError::bad_args(format!(
                "ElasticMembranePlateSection: nu must satisfy -1 < nu < 0.5, got {nu}"
            )));
        }
        if h <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticMembranePlateSection: h must be > 0, got {h}"
            )));
        }
        Ok(Self { e, nu, h })
    }

    /// 弹性模量 `E`。
    pub fn e(&self) -> f64 {
        self.e
    }

    /// 泊松比 `ν`。
    pub fn nu(&self) -> f64 {
        self.nu
    }

    /// 壳厚 `h`。
    pub fn h(&self) -> f64 {
        self.h
    }

    /// 剪切模量 `G = E / (2(1+ν))`。
    pub fn shear_modulus(&self) -> f64 {
        self.e / (2.0 * (1.0 + self.nu))
    }

    /// 膜面内刚度 `C_m`（3×3 行主序）：`E h/(1−ν²) · [[1,ν,0],[ν,1,0],[0,0,(1−ν)/2]]`。
    pub fn membrane_matrix(&self) -> [[f64; 3]; 3] {
        let c = self.e * self.h / (1.0 - self.nu * self.nu);
        let g = c * (1.0 - self.nu) / 2.0;
        [[c, c * self.nu, 0.0], [c * self.nu, c, 0.0], [0.0, 0.0, g]]
    }

    /// 板弯曲刚度 `D_b`（3×3 行主序）：`E h³/(12(1−ν²))` 乘同一无量纲矩阵。
    pub fn bending_matrix(&self) -> [[f64; 3]; 3] {
        let c = self.e * self.h.powi(3) / (12.0 * (1.0 - self.nu * self.nu));
        let g = c * (1.0 - self.nu) / 2.0;
        [[c, c * self.nu, 0.0], [c * self.nu, c, 0.0], [0.0, 0.0, g]]
    }

    /// 横向剪切刚度系数 `(5/6)·G·h`（工程剪应变 `γ` 对应 `Q = k_s·G·h·γ`）。
    pub fn shear_stiffness(&self) -> f64 {
        (5.0 / 6.0) * self.shear_modulus() * self.h
    }

    /// 钻转稳定化系数 `G·h`。
    pub fn drilling_stiffness(&self) -> f64 {
        self.shear_modulus() * self.h
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn section_validation_getters_and_matrices() {
        let s = ElasticMembranePlateSection::new(1000.0, 0.3, 0.1).unwrap();
        assert_eq!(s.e(), 1000.0);
        assert_eq!(s.nu(), 0.3);
        assert_eq!(s.h(), 0.1);
        assert!((s.shear_modulus() - 1000.0 / 2.6).abs() < 1e-12);
        let cm = s.membrane_matrix();
        let c = 1000.0 * 0.1 / (1.0 - 0.09);
        assert!((cm[0][0] - c).abs() < 1e-10);
        assert!((cm[0][1] - 0.3 * c).abs() < 1e-10);
        assert!((cm[2][2] - c * 0.35).abs() < 1e-10);
        assert_eq!(cm[0][2], 0.0);
        let db = s.bending_matrix();
        assert!((db[0][0] - cm[0][0] * 0.01 / 12.0).abs() < 1e-12);
        assert!((s.shear_stiffness() - (5.0 / 6.0) * s.shear_modulus() * 0.1).abs() < 1e-12);
        assert!((s.drilling_stiffness() - s.shear_modulus() * 0.1).abs() < 1e-12);
        // 克隆与相等
        let c2 = s.clone();
        assert_eq!(c2, s);

        // 非有限 → nonFinite
        assert!(matches!(
            ElasticMembranePlateSection::new(f64::NAN, 0.3, 0.1),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            ElasticMembranePlateSection::new(1000.0, f64::INFINITY, 0.1),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            ElasticMembranePlateSection::new(1000.0, 0.3, f64::NAN),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            ElasticMembranePlateSection::new(1000.0, f64::NEG_INFINITY, 0.1),
            Err(FeaError::NonFinite(_))
        ));
        // 越界 → badArgs
        assert!(matches!(
            ElasticMembranePlateSection::new(0.0, 0.3, 0.1),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticMembranePlateSection::new(-1.0, 0.3, 0.1),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticMembranePlateSection::new(1000.0, -1.0, 0.1),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticMembranePlateSection::new(1000.0, 0.5, 0.1),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticMembranePlateSection::new(1000.0, 0.3, 0.0),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ElasticMembranePlateSection::new(1000.0, 0.3, -0.1),
            Err(FeaError::BadArgs(_))
        ));
        // 负泊松比（>-1）合法
        assert!(ElasticMembranePlateSection::new(1000.0, -0.9, 0.1).is_ok());
        assert_eq!(
            ElasticMembranePlateSection::new(1000.0, 0.3, 0.1)
                .unwrap()
                .e(),
            1000.0
        );
    }
}
