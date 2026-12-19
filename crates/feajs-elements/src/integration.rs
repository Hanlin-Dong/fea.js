// SPDX-License-Identifier: MIT OR Apache-2.0
//! 梁单元沿杆长数值积分规则（M2-04）：`Legendre`（Gauss–Legendre）与 `Lobatto`（Gauss–Lobatto）。
//!
//! 约定：返回 `[(ξ_k, w_k)]`，`ξ ∈ [0, 1]`（0 = 节点 i，1 = 节点 j），`Σ w_k = 1`，
//! 于是 `∫_0^L f(x) dx = L · Σ w_k f(ξ_k)`。节点按 `ξ` 升序。
//!
//! 公式出处：Abramowitz & Stegun, *Handbook of Mathematical Functions* (1964), §25.4；
//! Bathe, *Finite Element Procedures* (1996), §5.5.4；Gauss–Lobatto 节点 = `P'_{n-1}` 的零点。

use feajs_core::FeaError;

/// 积分规则（梁单元沿长度方向）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntegrationRule {
    /// Gauss–Legendre：`n` 个点，代数精度 `2n − 1`（`n = 1..=5`）。
    Legendre { points: usize },
    /// Gauss–Lobatto：`n` 个点（含两端），代数精度 `2n − 3`（`n = 2..=5`）。
    Lobatto { points: usize },
}

impl IntegrationRule {
    /// `[(ξ, w)]`（`ξ ∈ [0,1]` 升序，`Σ w = 1`）。
    pub fn points_weights(&self) -> Result<Vec<(f64, f64)>, FeaError> {
        match *self {
            IntegrationRule::Legendre { points: n } => {
                let table: &[(f64, f64)] = match n {
                    1 => &[(0.0, 2.0)],
                    2 => &[
                        (-0.577_350_269_189_625_8, 1.0),
                        (0.577_350_269_189_625_8, 1.0),
                    ],
                    3 => &[
                        (-0.774_596_669_241_483_4, 5.0 / 9.0),
                        (0.0, 8.0 / 9.0),
                        (0.774_596_669_241_483_4, 5.0 / 9.0),
                    ],
                    4 => &[
                        (-0.861_136_311_594_052_6, 0.347_854_845_137_453_86),
                        (-0.339_981_043_584_856_2, 0.652_145_154_862_546_1),
                        (0.339_981_043_584_856_2, 0.652_145_154_862_546_1),
                        (0.861_136_311_594_052_6, 0.347_854_845_137_453_86),
                    ],
                    5 => &[
                        (-0.906_179_845_938_664, 0.236_926_885_056_189_1),
                        (-0.538_469_310_105_683, 0.478_628_670_499_366_46),
                        (0.0, 0.568_888_888_888_888_9),
                        (0.538_469_310_105_683, 0.478_628_670_499_366_46),
                        (0.906_179_845_938_664, 0.236_926_885_056_189_1),
                    ],
                    other => {
                        return Err(FeaError::bad_args(format!(
                            "Legendre: points must be in 1..=5, got {other}"
                        )))
                    }
                };
                Ok(map_to_unit(table))
            }
            IntegrationRule::Lobatto { points: n } => {
                let s = (3.0_f64 / 7.0).sqrt();
                let table: &[(f64, f64)] = match n {
                    2 => &[(-1.0, 1.0), (1.0, 1.0)],
                    3 => &[(-1.0, 1.0 / 3.0), (0.0, 4.0 / 3.0), (1.0, 1.0 / 3.0)],
                    4 => &[
                        (-1.0, 1.0 / 6.0),
                        (-0.447_213_595_499_958, 5.0 / 6.0),
                        (0.447_213_595_499_958, 5.0 / 6.0),
                        (1.0, 1.0 / 6.0),
                    ],
                    5 => &[
                        (-1.0, 0.1),
                        (-s, 49.0 / 90.0),
                        (0.0, 32.0 / 45.0),
                        (s, 49.0 / 90.0),
                        (1.0, 0.1),
                    ],
                    other => {
                        return Err(FeaError::bad_args(format!(
                            "Lobatto: points must be in 2..=5, got {other}"
                        )))
                    }
                };
                Ok(map_to_unit(table))
            }
        }
    }
}

/// `[-1,1]` 表 → `[0,1]`：`ξ = (x+1)/2`，`w = w/2`。
fn map_to_unit(table: &[(f64, f64)]) -> Vec<(f64, f64)> {
    table
        .iter()
        .map(|&(x, w)| (0.5 * (x + 1.0), 0.5 * w))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn weights_sum_to_one_and_points_ascending() {
        for n in 1..=5 {
            let r = IntegrationRule::Legendre { points: n }
                .points_weights()
                .unwrap();
            assert_eq!(r.len(), n);
            let sum: f64 = r.iter().map(|x| x.1).sum();
            assert!((sum - 1.0).abs() < 1e-14, "Legendre {n}: sum {sum}");
            for k in 1..n {
                assert!(r[k].0 > r[k - 1].0, "Legendre {n}: not ascending");
            }
            assert!(r[0].0 >= 0.0 && r[n - 1].0 <= 1.0);
        }
        for n in 2..=5 {
            let r = IntegrationRule::Lobatto { points: n }
                .points_weights()
                .unwrap();
            assert_eq!(r.len(), n);
            let sum: f64 = r.iter().map(|x| x.1).sum();
            assert!((sum - 1.0).abs() < 1e-14, "Lobatto {n}: sum {sum}");
            assert!(r[0].0.abs() < 1e-15 && (r[n - 1].0 - 1.0).abs() < 1e-15);
            for k in 1..n {
                assert!(r[k].0 > r[k - 1].0, "Lobatto {n}: not ascending");
            }
        }
    }

    #[test]
    fn legendre_exactness_degree_2n_minus_1() {
        for n in 1..=5 {
            let r = IntegrationRule::Legendre { points: n }
                .points_weights()
                .unwrap();
            let deg = 2 * n - 1;
            for p in 0..=deg {
                let exact = 1.0 / (p as f64 + 1.0);
                let got: f64 = r.iter().map(|&(x, w)| w * x.powi(p as i32)).sum();
                assert!(
                    (got - exact).abs() < 1e-12,
                    "Legendre n={n} x^{p}: {got} vs {exact}"
                );
            }
            // 下一阶一般不精确（n=1..4 时 x^{2n} 误差 > 1e-6）
            if n < 5 {
                let p = 2 * n;
                let exact = 1.0 / (p as f64 + 1.0);
                let got: f64 = r.iter().map(|&(x, w)| w * x.powi(p as i32)).sum();
                assert!(
                    (got - exact).abs() > 1e-7,
                    "Legendre n={n} x^{p} unexpectedly exact"
                );
            }
        }
    }

    #[test]
    fn lobatto_exactness_degree_2n_minus_3() {
        for n in 2..=5 {
            let r = IntegrationRule::Lobatto { points: n }
                .points_weights()
                .unwrap();
            let deg = 2 * n - 3;
            for p in 0..=deg {
                let exact = 1.0 / (p as f64 + 1.0);
                let got: f64 = r.iter().map(|&(x, w)| w * x.powi(p as i32)).sum();
                assert!(
                    (got - exact).abs() < 1e-12,
                    "Lobatto n={n} x^{p}: {got} vs {exact}"
                );
            }
        }
    }

    #[test]
    fn known_point_values() {
        // Legendre 3：[0.1127016653792583, 0.5, 0.8872983346207417]，w=[5/18, 4/9, 5/18]
        let r = IntegrationRule::Legendre { points: 3 }
            .points_weights()
            .unwrap();
        assert!((r[0].0 - 0.112_701_665_379_258_3).abs() < 1e-15);
        assert!((r[1].0 - 0.5).abs() < 1e-15);
        assert!((r[0].1 - 5.0 / 18.0).abs() < 1e-15);
        assert!((r[1].1 - 4.0 / 9.0).abs() < 1e-15);
        // Lobatto 3: [0, 0.5, 1], w=[1/6, 2/3, 1/6]
        let r = IntegrationRule::Lobatto { points: 3 }
            .points_weights()
            .unwrap();
        assert!((r[0].1 - 1.0 / 6.0).abs() < 1e-15);
        assert!((r[1].1 - 2.0 / 3.0).abs() < 1e-15);
        // Lobatto 4: inner ±1/√5 → ξ = 0.5 ± 0.5/√5
        let r = IntegrationRule::Lobatto { points: 4 }
            .points_weights()
            .unwrap();
        assert!((r[1].0 - (0.5 - 0.5 / 5.0_f64.sqrt())).abs() < 1e-15);
        assert!((r[1].1 - 5.0 / 12.0).abs() < 1e-15);
        assert!((r[0].1 - 1.0 / 12.0).abs() < 1e-15);
    }

    #[test]
    fn rejects_bad_points() {
        assert!(matches!(
            IntegrationRule::Legendre { points: 0 }.points_weights(),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            IntegrationRule::Legendre { points: 6 }.points_weights(),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            IntegrationRule::Lobatto { points: 1 }.points_weights(),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            IntegrationRule::Lobatto { points: 6 }.points_weights(),
            Err(FeaError::BadArgs(_))
        ));
    }
}
