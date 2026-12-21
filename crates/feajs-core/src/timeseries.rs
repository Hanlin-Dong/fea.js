// SPDX-License-Identifier: MIT OR Apache-2.0
//! `TimeSeries` — 荷载随时间（伪时间 t）的缩放因子。
//!
//! v0.1 只用于静力的 LoadControl：每步 `t += stepSize`；荷载 = `pattern_factor · series_factor(t) · p_load`。
//! （与 OpenSees 的 `Linear` / `Constant` 时间序列在 `LoadControl` 下的实测行为一致：
//! `Linear`: factor = t（默认，factor 默认 1）；`Constant`: factor = 常数。）

use crate::{FeaError, StateValue};

/// 时间序列：`factor_at(t)` 返回 t 时刻的缩放因子；`factor_rate(t) = d factor/dt`（M2-03 起，位移控制用）。
pub trait TimeSeries: Send {
    fn type_name(&self) -> &'static str;
    fn factor_at(&self, t: f64) -> f64;
    /// `d factor_at / dt`（默认 0：常序列；线性序列覆盖为 `factor`）。
    fn factor_rate(&self, _t: f64) -> f64 {
        0.0
    }
    fn clone_box(&self) -> Box<dyn TimeSeries>;
    /// 快照参数（M6.5：`{"type": "...", ...}`；时间序列无跨步可变状态）。
    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Err(FeaError::Unimplemented(format!(
            "cannot serialize time series {} (custom series are not supported by save/restore)",
            self.type_name()
        )))
    }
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
    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("Linear")),
            ("factor", StateValue::num(self.factor)),
        ]))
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
    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("Constant")),
            ("factor", StateValue::num(self.factor)),
        ]))
    }
}

/// `Path` — 分段线性时程（M3-03；OpenSees 3.8 `timeSeries Path` 黑盒实测）：
///
/// 采样点 `t_i = start_time + i·dt`，值 `values[i]`（`i = 0..n-1`，`n = values.len()`），
/// `factor_at(t) = factor · v(t)`，其中：
/// - `t < start_time` → 0；
/// - `start_time ≤ t < t_last`（`t_last = start_time + (n−1)·dt`）→ 相邻两点线性插值；
/// - `t ≥ t_last` → `use_last ? values[n−1] : 0`（`use_last = false` 时**端点 `t_last` 本身也是 0**——
///   OpenSees 实测；`use_last = true` 时端点取 `values[n−1]` 并保持到最后）。
///
/// `n = 1`：`t < start_time` → 0；`t ≥ start_time` → `use_last ? values[0] : 0`。
#[derive(Clone, Debug, PartialEq)]
pub struct Path {
    dt: f64,
    values: Vec<f64>,
    factor: f64,
    start_time: f64,
    use_last: bool,
}

impl Path {
    /// 校验：`dt` 有限且 `> 0`（`nonFinite`/`badArgs`）；`values` 非空（`badArgs`）且全部有限（`nonFinite`）；
    /// `factor`、`start_time` 有限（`nonFinite`）。
    pub fn new(
        dt: f64,
        values: Vec<f64>,
        factor: f64,
        start_time: f64,
        use_last: bool,
    ) -> Result<Self, FeaError> {
        for (name, v) in [("dt", dt), ("factor", factor), ("startTime", start_time)] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("Path: {name} = {v}")));
            }
        }
        if dt <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Path: dt must be > 0, got {dt}"
            )));
        }
        if values.is_empty() {
            return Err(FeaError::bad_args("Path: values must not be empty"));
        }
        if let Some((i, v)) = values.iter().enumerate().find(|(_, v)| !v.is_finite()) {
            return Err(FeaError::NonFinite(format!("Path: values[{i}] = {v}")));
        }
        Ok(Self {
            dt,
            values,
            factor,
            start_time,
            use_last,
        })
    }
    pub fn dt(&self) -> f64 {
        self.dt
    }
    pub fn values(&self) -> &[f64] {
        &self.values
    }
    pub fn factor(&self) -> f64 {
        self.factor
    }
    pub fn start_time(&self) -> f64 {
        self.start_time
    }
    pub fn use_last(&self) -> bool {
        self.use_last
    }
    /// 采样点个数。
    pub fn len(&self) -> usize {
        self.values.len()
    }
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }
}

impl TimeSeries for Path {
    fn type_name(&self) -> &'static str {
        "Path"
    }
    fn factor_at(&self, t: f64) -> f64 {
        if t.is_nan() || t < self.start_time {
            return 0.0; // t < start_time（或 NaN）
        }
        let n = self.values.len();
        let last = self.start_time + (n as f64 - 1.0) * self.dt;
        if n == 1 || t >= last {
            return if self.use_last {
                self.factor * self.values[n - 1]
            } else {
                0.0
            };
        }
        let x = (t - self.start_time) / self.dt;
        let i = (x.floor() as usize).min(n - 2);
        let frac = x - i as f64;
        self.factor * (self.values[i] + (self.values[i + 1] - self.values[i]) * frac)
    }
    fn factor_rate(&self, t: f64) -> f64 {
        if t.is_nan() || t < self.start_time {
            return 0.0;
        }
        let n = self.values.len();
        if n < 2 {
            return 0.0;
        }
        let last = self.start_time + (n as f64 - 1.0) * self.dt;
        if t >= last {
            return 0.0;
        }
        let x = (t - self.start_time) / self.dt;
        let i = (x.floor() as usize).min(n - 2);
        self.factor * (self.values[i + 1] - self.values[i]) / self.dt
    }
    fn clone_box(&self) -> Box<dyn TimeSeries> {
        Box::new(self.clone())
    }
    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("Path")),
            ("dt", StateValue::num(self.dt)),
            ("values", StateValue::f64s(&self.values)),
            ("factor", StateValue::num(self.factor)),
            ("startTime", StateValue::num(self.start_time)),
            ("useLast", StateValue::bool(self.use_last)),
        ]))
    }
}

/// `Trig` — 正弦时程（M3-03；OpenSees 3.8 `timeSeries Trig` 黑盒实测）：
///
/// `t_start ≤ t ≤ t_end` 时 `factor_at(t) = zero_shift + factor · sin(2π(t − t_start)/period + φ)`，
/// 其中 `φ = shift − (period/2π)·arcsin(zero_shift / factor)`；其余时间 → 0。
#[derive(Clone, Debug, PartialEq)]
pub struct Trig {
    t_start: f64,
    t_end: f64,
    period: f64,
    factor: f64,
    shift: f64,
    zero_shift: f64,
    phi: f64,
}

impl Trig {
    /// 校验：各量有限（`nonFinite`）；`period > 0`、`t_end ≥ t_start`、`factor ≠ 0`、
    /// `|zero_shift| ≤ |factor|`（`badArgs`）。
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        t_start: f64,
        t_end: f64,
        period: f64,
        factor: f64,
        shift: f64,
        zero_shift: f64,
    ) -> Result<Self, FeaError> {
        for (name, v) in [
            ("tStart", t_start),
            ("tEnd", t_end),
            ("period", period),
            ("factor", factor),
            ("shift", shift),
            ("zeroShift", zero_shift),
        ] {
            if !v.is_finite() {
                return Err(FeaError::NonFinite(format!("Trig: {name} = {v}")));
            }
        }
        if period <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "Trig: period must be > 0, got {period}"
            )));
        }
        if t_end < t_start {
            return Err(FeaError::bad_args(format!(
                "Trig: tEnd ({t_end}) must be >= tStart ({t_start})"
            )));
        }
        if factor == 0.0 {
            return Err(FeaError::bad_args("Trig: factor must be non-zero"));
        }
        let ratio = zero_shift / factor;
        if ratio.abs() > 1.0 {
            return Err(FeaError::bad_args(format!(
                "Trig: |zeroShift| ({}) must be <= |factor| ({})",
                zero_shift.abs(),
                factor.abs()
            )));
        }
        let phi = shift - (period / (2.0 * std::f64::consts::PI)) * ratio.asin();
        Ok(Self {
            t_start,
            t_end,
            period,
            factor,
            shift,
            zero_shift,
            phi,
        })
    }
    pub fn t_start(&self) -> f64 {
        self.t_start
    }
    pub fn t_end(&self) -> f64 {
        self.t_end
    }
    pub fn period(&self) -> f64 {
        self.period
    }
    pub fn factor(&self) -> f64 {
        self.factor
    }
    pub fn shift(&self) -> f64 {
        self.shift
    }
    pub fn zero_shift(&self) -> f64 {
        self.zero_shift
    }
}

impl TimeSeries for Trig {
    fn type_name(&self) -> &'static str {
        "Trig"
    }
    fn factor_at(&self, t: f64) -> f64 {
        if t < self.t_start || t > self.t_end {
            return 0.0;
        }
        let arg = 2.0 * std::f64::consts::PI * (t - self.t_start) / self.period + self.phi;
        self.zero_shift + self.factor * arg.sin()
    }
    fn factor_rate(&self, t: f64) -> f64 {
        if t < self.t_start || t > self.t_end {
            return 0.0;
        }
        let w = 2.0 * std::f64::consts::PI / self.period;
        self.factor * w * (w * (t - self.t_start) + self.phi).cos()
    }
    fn clone_box(&self) -> Box<dyn TimeSeries> {
        Box::new(self.clone())
    }
    fn snapshot(&self) -> Result<StateValue, FeaError> {
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("Trig")),
            ("tStart", StateValue::num(self.t_start)),
            ("tEnd", StateValue::num(self.t_end)),
            ("period", StateValue::num(self.period)),
            ("factor", StateValue::num(self.factor)),
            ("shift", StateValue::num(self.shift)),
            ("zeroShift", StateValue::num(self.zero_shift)),
        ]))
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

    #[test]
    fn path_matches_opensees_probe() {
        // OpenSees 3.8：dt=0.5, values=[1,2,4], start=0 → t=0.125→1.25, 0.5→2.0, 0.875→3.5, 1.0→0（端点 0）
        let p = Path::new(0.5, vec![1.0, 2.0, 4.0], 1.0, 0.0, false).unwrap();
        assert!((p.factor_at(0.125) - 1.25).abs() < 1e-15);
        assert!((p.factor_at(0.5) - 2.0).abs() < 1e-15);
        assert!((p.factor_at(0.875) - 3.5).abs() < 1e-15);
        assert_eq!(p.factor_at(1.0), 0.0);
        assert_eq!(p.factor_at(1.5), 0.0);
        assert_eq!(p.factor_at(-0.1), 0.0);
        // useLast：t=1.0 → 4.0 并保持
        let pl = Path::new(0.5, vec![1.0, 2.0, 4.0], 1.0, 0.0, true).unwrap();
        assert!((pl.factor_at(1.0) - 4.0).abs() < 1e-15);
        assert!((pl.factor_at(3.0) - 4.0).abs() < 1e-15);
        // startTime=0.5：t<0.5 → 0；0.5→1.0；1.0→2.0；1.25→3.0；1.5→0
        let ps = Path::new(0.5, vec![1.0, 2.0, 4.0], 1.0, 0.5, false).unwrap();
        assert_eq!(ps.factor_at(0.25), 0.0);
        assert!((ps.factor_at(0.5) - 1.0).abs() < 1e-15);
        assert!((ps.factor_at(1.0) - 2.0).abs() < 1e-15);
        assert!((ps.factor_at(1.25) - 3.0).abs() < 1e-15);
        assert_eq!(ps.factor_at(1.5), 0.0);
        // factor 2 → 双倍
        let pf = Path::new(0.5, vec![1.0, 2.0, 4.0], 2.0, 0.0, false).unwrap();
        assert!((pf.factor_at(0.25) - 3.0).abs() < 1e-15);
        // rate
        assert!((pf.factor_rate(0.25) - 4.0).abs() < 1e-15);
        assert_eq!(pf.factor_rate(1.0), 0.0);
        // 校验
        assert_eq!(
            Path::new(0.0, vec![1.0], 1.0, 0.0, false)
                .unwrap_err()
                .code(),
            "badArgs"
        );
        assert_eq!(
            Path::new(0.5, vec![], 1.0, 0.0, false).unwrap_err().code(),
            "badArgs"
        );
        assert_eq!(
            Path::new(0.5, vec![1.0, f64::NAN], 1.0, 0.0, false)
                .unwrap_err()
                .code(),
            "nonFinite"
        );
        assert_eq!(
            Path::new(f64::INFINITY, vec![1.0], 1.0, 0.0, false)
                .unwrap_err()
                .code(),
            "nonFinite"
        );
        assert_eq!(p.type_name(), "Path");
    }

    #[test]
    fn trig_matches_opensees_probe() {
        use std::f64::consts::PI;
        // OpenSees 3.8：tStart=0, tEnd=2, period=1, factor=2, shift=0.25 → t=0.125: 1.720131…
        let tr = Trig::new(0.0, 2.0, 1.0, 2.0, 0.25, 0.0).unwrap();
        let phi = 0.25;
        for t in [0.0_f64, 0.125, 0.375, 0.5, 1.0, 1.875, 2.0] {
            let want = 2.0 * (2.0 * PI * t + phi).sin();
            assert!((tr.factor_at(t) - want).abs() < 1e-15, "t={t}");
        }
        assert_eq!(tr.factor_at(2.125), 0.0);
        assert_eq!(tr.factor_at(-0.001), 0.0);
        // zeroShift=0.5：λ = zeroShift + factor·sin(...φ)，φ = shift − (period/2π)·asin(zeroShift/factor)
        let tz = Trig::new(0.0, 0.5, 0.4, 2.0, 0.3, 0.5).unwrap();
        let phz = 0.3 - (0.4 / (2.0 * PI)) * (0.5_f64 / 2.0).asin();
        for t in [0.05_f64, 0.2, 0.35] {
            let want = 0.5 + 2.0 * (2.0 * PI * t / 0.4 + phz).sin();
            assert!((tz.factor_at(t) - want).abs() < 1e-14, "t={t}");
        }
        assert_eq!(tz.factor_at(0.55), 0.0);
        // 校验
        assert_eq!(
            Trig::new(0.0, 1.0, 0.0, 1.0, 0.0, 0.0).unwrap_err().code(),
            "badArgs"
        );
        assert_eq!(
            Trig::new(2.0, 1.0, 1.0, 1.0, 0.0, 0.0).unwrap_err().code(),
            "badArgs"
        );
        assert_eq!(
            Trig::new(0.0, 1.0, 1.0, 1.0, 0.0, 2.0).unwrap_err().code(),
            "badArgs"
        );
        assert_eq!(
            Trig::new(0.0, 1.0, 1.0, f64::NAN, 0.0, 0.0)
                .unwrap_err()
                .code(),
            "nonFinite"
        );
    }
}
