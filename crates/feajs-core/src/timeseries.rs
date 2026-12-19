// SPDX-License-Identifier: MIT OR Apache-2.0
//! `TimeSeries` — 荷载随时间（伪时间 t）的缩放因子。
//!
//! v0.1 只用于静力的 LoadControl：每步 `t += stepSize`；荷载 = `pattern_factor · series_factor(t) · p_load`。
//! （与 OpenSees 的 `Linear` / `Constant` 时间序列在 `LoadControl` 下的实测行为一致：
//! `Linear`: factor = t（默认，factor 默认 1）；`Constant`: factor = 常数。）

/// 时间序列：`factor_at(t)` 返回 t 时刻的缩放因子；`factor_rate(t) = d factor/dt`（M2-03 起，位移控制用）。
pub trait TimeSeries: Send {
    fn type_name(&self) -> &'static str;
    fn factor_at(&self, t: f64) -> f64;
    /// `d factor_at / dt`（默认 0：常序列；线性序列覆盖为 `factor`）。
    fn factor_rate(&self, _t: f64) -> f64 {
        0.0
    }
    fn clone_box(&self) -> Box<dyn TimeSeries>;
}

/// `Linear` — `factor(t) = factor · t`。`factor` 默认 1.0。
#[derive(Clone, Debug, PartialEq)]
pub struct Linear {
    /// 乘在 t 上的系数（默认 1）。
    pub factor: f64,
}

impl Linear {
    pub fn new(factor: f64) -> Self {
        Self { factor }
    }
}

impl Default for Linear {
    fn default() -> Self {
        Self { factor: 1.0 }
    }
}

impl TimeSeries for Linear {
    fn type_name(&self) -> &'static str {
        "Linear"
    }
    fn factor_at(&self, t: f64) -> f64 {
        self.factor * t
    }
    fn factor_rate(&self, _t: f64) -> f64 {
        self.factor
    }
    fn clone_box(&self) -> Box<dyn TimeSeries> {
        Box::new(self.clone())
    }
}

/// `Constant` — `factor(t) = factor`（不随 t 变）。`factor` 默认 1.0。
#[derive(Clone, Debug, PartialEq)]
pub struct Constant {
    /// 常数因子（默认 1）。
    pub factor: f64,
}

impl Constant {
    pub fn new(factor: f64) -> Self {
        Self { factor }
    }
}

impl Default for Constant {
    fn default() -> Self {
        Self { factor: 1.0 }
    }
}

impl TimeSeries for Constant {
    fn type_name(&self) -> &'static str {
        "Constant"
    }
    fn factor_at(&self, _t: f64) -> f64 {
        self.factor
    }
    fn clone_box(&self) -> Box<dyn TimeSeries> {
        Box::new(self.clone())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linear_and_constant() {
        let l = Linear::default();
        assert_eq!(l.factor_at(1.0), 1.0);
        assert_eq!(l.factor_at(2.5), 2.5);
        assert_eq!(Linear::new(2.0).factor_at(3.0), 6.0);

        let c = Constant::default();
        assert_eq!(c.factor_at(1.0), 1.0);
        assert_eq!(c.factor_at(9.0), 1.0);
        assert_eq!(Constant::new(2.0).factor_at(9.0), 2.0);

        assert_eq!(l.factor_rate(2.5), 1.0);
        assert_eq!(Linear::new(2.0).factor_rate(2.5), 2.0);
        assert_eq!(c.factor_rate(2.5), 0.0);
        assert_eq!(l.type_name(), "Linear");
        assert_eq!(c.type_name(), "Constant");
        // clone_box
        let mut b = l.clone_box();
        assert_eq!(b.factor_at(4.0), 4.0);
        b = c.clone_box();
        assert_eq!(b.factor_at(4.0), 1.0);
    }
}
