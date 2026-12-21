// SPDX-License-Identifier: MIT OR Apache-2.0
//! 单元快照读取辅助（M6.5）：固定长度数组 / 2 维矩阵 / `Vec<[f64; 2]>`。
//!
//! 写侧直接使用 `StateValue::f64s` / `StateValue::f64_matrix` / `StateValue::obj`；
//! 本模块只集中读侧转换与长度校验，错误统一 `badArgs`（消息带字段名）。

use feajs_core::{FeaError, StateValue, StressForm};

/// 长度校验（不符 → `badArgs`，消息含字段名/期望/实际）。
pub(crate) fn check_len(what: &str, got: usize, expected: usize) -> Result<(), FeaError> {
    if got != expected {
        return Err(FeaError::bad_args(format!(
            "{what}: expected {expected} entries, got {got}"
        )));
    }
    Ok(())
}

/// 读取长度 = `N` 的数值数组（长度不符 → `badArgs`）。
pub(crate) fn read_fixed<const N: usize>(v: &StateValue, what: &str) -> Result<[f64; N], FeaError> {
    let values = v.to_f64_vec(what)?;
    values.try_into().map_err(|values: Vec<f64>| {
        FeaError::bad_args(format!(
            "{what}: expected {N} entries, got {}",
            values.len()
        ))
    })
}

/// 读取 `R × C` 数值矩阵。
pub(crate) fn read_matrix<const R: usize, const C: usize>(
    v: &StateValue,
    what: &str,
) -> Result<[[f64; C]; R], FeaError> {
    let rows = v.as_arr(what)?;
    if rows.len() != R {
        return Err(FeaError::bad_args(format!(
            "{what}: expected {R} rows, got {}",
            rows.len()
        )));
    }
    let mut out = [[0.0f64; C]; R];
    for (r, row) in rows.iter().enumerate() {
        out[r] = read_fixed::<C>(row, &format!("{what}[{r}]"))?;
    }
    Ok(out)
}

/// 读取动态长度 `expected` 的数值数组（长度不符 → `badArgs`）。
pub(crate) fn read_vec_exact(
    v: &StateValue,
    what: &str,
    expected: usize,
) -> Result<Vec<f64>, FeaError> {
    let values = v.to_f64_vec(what)?;
    check_len(what, values.len(), expected)?;
    Ok(values)
}

/// 读取 `Vec<[f64; 2]>`（积分点截面变形/力）。
pub(crate) fn read_vec2(v: &StateValue, what: &str) -> Result<Vec<[f64; 2]>, FeaError> {
    let rows = v.as_arr(what)?;
    let mut out = Vec::with_capacity(rows.len());
    for (i, row) in rows.iter().enumerate() {
        out.push(read_fixed::<2>(row, &format!("{what}[{i}]"))?);
    }
    Ok(out)
}

/// 读取行数 = `expected_rows` 的 `Vec<[f64; 2]>`（行数不符 → `badArgs`）。
pub(crate) fn read_vec2_exact(
    v: &StateValue,
    what: &str,
    expected_rows: usize,
) -> Result<Vec<[f64; 2]>, FeaError> {
    let rows = read_vec2(v, what)?;
    check_len(what, rows.len(), expected_rows)?;
    Ok(rows)
}

/// 将 `Vec<[f64; 2]>` 写成嵌套数组。
pub(crate) fn state_vec2(items: &[[f64; 2]]) -> StateValue {
    StateValue::Arr(items.iter().map(|p| StateValue::f64s(p)).collect())
}

/// 将定长 tag 数组写成数值数组。
pub(crate) fn state_tags<const N: usize>(tags: &[i32; N]) -> StateValue {
    StateValue::Arr(tags.iter().map(|&t| StateValue::int(t as i64)).collect())
}

/// 应力形式名称（快照字符串）。
pub(crate) fn stress_form_str(form: StressForm) -> &'static str {
    match form {
        StressForm::PlaneStress => "PlaneStress",
        StressForm::PlaneStrain => "PlaneStrain",
        StressForm::ThreeD => "ThreeD",
    }
}

/// 校验子对象快照的 `type` 与期望类型名一致。
pub(crate) fn check_type(v: &StateValue, expected: &str, what: &str) -> Result<(), FeaError> {
    let got = v.req_str("type")?;
    if got != expected {
        return Err(FeaError::bad_args(format!(
            "{what}: snapshot type {got:?} does not match {expected:?}"
        )));
    }
    Ok(())
}
