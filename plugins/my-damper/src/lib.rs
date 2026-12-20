// SPDX-License-Identifier: MIT OR Apache-2.0
//! `my-damper` 示例插件：BoucWen-like 单轴材料 `MyDamper`（fea.js C ABI v1）。
//!
//! 构建（仓库根）：`cargo build -p my-damper` → `target/debug/my_damper.dll`（Windows）/
//! `libmy_damper.so` / `libmy_damper.dylib`。
//! WASM 目标：`cargo build -p my-damper --target wasm32-unknown-unknown --release`
//! → `target/wasm32-unknown-unknown/release/my_damper.wasm`（导出见 `feajs_plugin.h`）。
//!
//! # 公式（四种形态严格按同一运算顺序，保证位级一致）
//!
//! 常量：`K0 = 100.0`、`ALPHA = 0.05`、`A = 1.0`、`BETA = 0.5`。
//! 状态：`eps_commit`、`z_commit`、`trial_strain`、`z_trial`（初值全 0）。
//!
//! `set_trial_strain(strain, _rate)`：
//! ```text
//! de    = strain - eps_commit
//! ad    = |de|
//! denom = 1 + BETA * ad
//! z     = (z_commit + A * de) / denom
//! sgn   = if de >= 0 { 1 } else { -1 }
//! dz    = (A * denom - (z_commit + A * de) * BETA * sgn) / (denom * denom)
//! trial_strain = strain; z_trial = z
//! ```
//! `stress()` = `ALPHA * K0 * trial_strain + (1 - ALPHA) * K0 * z_trial`；
//! `tangent()` 按当前状态重算 `dz` 后 = `ALPHA * K0 + (1 - ALPHA) * K0 * dz`；
//! `initial_tangent()` = `K0`（固定常量）；
//! `commit_state`：`eps_commit = trial_strain; z_commit = z_trial`；
//! `revert_to_last_commit`：`trial_strain = eps_commit; z_trial = z_commit`；
//! `revert_to_start`：四字段全部清零。

use feajs_plugin_sdk::{feajs_plugin, PluginUniaxial};

/// 弹性参考刚度 `K0`。
pub const K0: f64 = 100.0;
/// 屈服后刚度比 `ALPHA`。
pub const ALPHA: f64 = 0.05;
/// Bouc-Wen 线性项系数 `A`。
pub const A: f64 = 1.0;
/// Bouc-Wen 光滑性系数 `BETA`。
pub const BETA: f64 = 0.5;

/// BoucWen-like 阻尼器单轴材料（默认常量参数）。
#[feajs_plugin(name = "MyDamper", plugin = "my-damper")]
#[derive(Clone, Debug)]
pub struct MyDamper {
    eps_commit: f64,
    z_commit: f64,
    trial_strain: f64,
    z_trial: f64,
}

impl PluginUniaxial for MyDamper {
    fn new_default() -> Self {
        Self {
            eps_commit: 0.0,
            z_commit: 0.0,
            trial_strain: 0.0,
            z_trial: 0.0,
        }
    }

    fn set_trial_strain(&mut self, strain: f64, _rate: f64) -> Result<(), String> {
        if !strain.is_finite() {
            return Err(format!("MyDamper: non-finite strain {strain}"));
        }
        let de = strain - self.eps_commit;
        let ad = de.abs();
        let denom = 1.0 + BETA * ad;
        let z = (self.z_commit + A * de) / denom;
        self.trial_strain = strain;
        self.z_trial = z;
        Ok(())
    }

    fn strain(&self) -> f64 {
        self.trial_strain
    }

    fn stress(&self) -> f64 {
        ALPHA * K0 * self.trial_strain + (1.0 - ALPHA) * K0 * self.z_trial
    }

    fn tangent(&self) -> f64 {
        let de = self.trial_strain - self.eps_commit;
        let ad = de.abs();
        let denom = 1.0 + BETA * ad;
        let sgn = if de >= 0.0 { 1.0 } else { -1.0 };
        let dz = (A * denom - (self.z_commit + A * de) * BETA * sgn) / (denom * denom);
        ALPHA * K0 + (1.0 - ALPHA) * K0 * dz
    }

    fn initial_tangent(&self) -> f64 {
        K0
    }

    fn commit_state(&mut self) -> Result<(), String> {
        self.eps_commit = self.trial_strain;
        self.z_commit = self.z_trial;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), String> {
        self.trial_strain = self.eps_commit;
        self.z_trial = self.z_commit;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), String> {
        self.eps_commit = 0.0;
        self.z_commit = 0.0;
        self.trial_strain = 0.0;
        self.z_trial = 0.0;
        Ok(())
    }
}
