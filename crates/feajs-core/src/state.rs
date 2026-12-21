// SPDX-License-Identifier: MIT OR Apache-2.0
//! `StateValue` — 快照状态树（M6.5）：无外部依赖的 JSON 类值模型。
//!
//! - 对象字段用 `Vec<(String, StateValue)>` 保留插入顺序（`toJSON()` 输出/字段顺序确定）；
//! - `Int` / `Num` 区分整数字面量与浮点，浮点经 `feajs-io` 以最短可回读十进制输出；
//! - 所有快照路径统一经 `StateValue`：JSON 文档与二进制快照的记录载荷（紧凑 JSON）共用同一编码，
//!   因此两条路线的状态字段完全一致。

use crate::FeaError;

/// 快照状态值（JSON 数据模型）。
#[derive(Clone, Debug, PartialEq)]
pub enum StateValue {
    Null,
    Bool(bool),
    /// 整数字面量（tag、计数、奇偶等；不丢精度）。
    Int(i64),
    /// 浮点数（须有限，序列化时校验）。
    Num(f64),
    Str(String),
    Arr(Vec<StateValue>),
    /// 有序对象：字段顺序即输出顺序。
    Obj(Vec<(String, StateValue)>),
}

impl StateValue {
    /// 对象（保持给定字段顺序）。
    pub fn obj(pairs: Vec<(&str, StateValue)>) -> Self {
        StateValue::Obj(pairs.into_iter().map(|(k, v)| (k.to_string(), v)).collect())
    }

    pub fn arr(items: Vec<StateValue>) -> Self {
        StateValue::Arr(items)
    }

    pub fn str(s: &str) -> Self {
        StateValue::Str(s.to_string())
    }

    pub fn num(v: f64) -> Self {
        StateValue::Num(v)
    }

    pub fn int(v: i64) -> Self {
        StateValue::Int(v)
    }

    pub fn uint(v: usize) -> Self {
        StateValue::Int(v as i64)
    }

    pub fn bool(b: bool) -> Self {
        StateValue::Bool(b)
    }

    pub fn null() -> Self {
        StateValue::Null
    }

    /// `[f64]` → 数值数组。
    pub fn f64s(values: &[f64]) -> Self {
        StateValue::Arr(values.iter().map(|&v| StateValue::Num(v)).collect())
    }

    /// `[[f64; C]; R]` → 二维数值数组（行主序）。
    pub fn f64_matrix<const R: usize, const C: usize>(m: &[[f64; C]; R]) -> Self {
        StateValue::Arr(m.iter().map(|row| StateValue::f64s(row)).collect())
    }

    /// 对象字段读取（非对象/无字段 → `None`）。
    pub fn get(&self, key: &str) -> Option<&StateValue> {
        match self {
            StateValue::Obj(pairs) => pairs.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }

    /// 要求字段存在。
    pub fn req(&self, key: &str) -> Result<&StateValue, FeaError> {
        match self {
            StateValue::Obj(pairs) => pairs
                .iter()
                .find(|(k, _)| k == key)
                .map(|(_, v)| v)
                .ok_or_else(|| FeaError::bad_args(format!("snapshot: missing field {key:?}"))),
            _ => Err(FeaError::bad_args(format!(
                "snapshot: expected an object while reading field {key:?}"
            ))),
        }
    }

    /// 字段类型名（错误消息用）。
    pub fn kind(&self) -> &'static str {
        match self {
            StateValue::Null => "null",
            StateValue::Bool(_) => "bool",
            StateValue::Int(_) => "int",
            StateValue::Num(_) => "number",
            StateValue::Str(_) => "string",
            StateValue::Arr(_) => "array",
            StateValue::Obj(_) => "object",
        }
    }

    pub fn as_str(&self, what: &str) -> Result<&str, FeaError> {
        match self {
            StateValue::Str(s) => Ok(s),
            other => Err(FeaError::bad_args(format!(
                "snapshot: {what} must be a string, got {}",
                other.kind()
            ))),
        }
    }

    pub fn as_bool(&self, what: &str) -> Result<bool, FeaError> {
        match self {
            StateValue::Bool(b) => Ok(*b),
            other => Err(FeaError::bad_args(format!(
                "snapshot: {what} must be a boolean, got {}",
                other.kind()
            ))),
        }
    }

    pub fn as_arr(&self, what: &str) -> Result<&[StateValue], FeaError> {
        match self {
            StateValue::Arr(a) => Ok(a),
            other => Err(FeaError::bad_args(format!(
                "snapshot: {what} must be an array, got {}",
                other.kind()
            ))),
        }
    }

    pub fn as_obj(&self, what: &str) -> Result<&StateValue, FeaError> {
        match self {
            StateValue::Obj(_) => Ok(self),
            other => Err(FeaError::bad_args(format!(
                "snapshot: {what} must be an object, got {}",
                other.kind()
            ))),
        }
    }

    pub fn to_f64(&self, what: &str) -> Result<f64, FeaError> {
        match self {
            StateValue::Num(v) => {
                if !v.is_finite() {
                    return Err(FeaError::NonFinite(format!(
                        "snapshot: {what} is non-finite ({v})"
                    )));
                }
                Ok(*v)
            }
            StateValue::Int(i) => Ok(*i as f64),
            other => Err(FeaError::bad_args(format!(
                "snapshot: {what} must be a number, got {}",
                other.kind()
            ))),
        }
    }

    pub fn to_i64(&self, what: &str) -> Result<i64, FeaError> {
        match self {
            StateValue::Int(i) => Ok(*i),
            StateValue::Num(v)
                if v.is_finite()
                    && v.fract() == 0.0
                    && *v >= -(2f64.powi(53))
                    && *v <= 2f64.powi(53) =>
            {
                Ok(*v as i64)
            }
            other => Err(FeaError::bad_args(format!(
                "snapshot: {what} must be an integer, got {}",
                other.kind()
            ))),
        }
    }

    pub fn to_usize(&self, what: &str) -> Result<usize, FeaError> {
        let i = self.to_i64(what)?;
        if i < 0 {
            return Err(FeaError::bad_args(format!(
                "snapshot: {what} must be >= 0, got {i}"
            )));
        }
        // M7-09 审查修订：wasm32 的 usize 为 32 位，`i as usize` 会把 2^32 截断为 0
        // （合法的 0-based dof）而绕过严格校验 → 用 try_from 显式拒绝溢出。
        usize::try_from(i)
            .map_err(|_| FeaError::bad_args(format!("snapshot: {what} out of usize range: {i}")))
    }

    pub fn to_i32(&self, what: &str) -> Result<i32, FeaError> {
        let i = self.to_i64(what)?;
        i32::try_from(i)
            .map_err(|_| FeaError::bad_args(format!("snapshot: {what} out of i32 range: {i}")))
    }

    pub fn to_u8(&self, what: &str) -> Result<u8, FeaError> {
        let i = self.to_i64(what)?;
        u8::try_from(i)
            .map_err(|_| FeaError::bad_args(format!("snapshot: {what} out of u8 range: {i}")))
    }

    pub fn to_tag(&self, what: &str) -> Result<i32, FeaError> {
        self.to_i32(what)
    }

    /// 校验对象所有字段都在 `allowed` 白名单内（未知键 → `badArgs`，消息含路径 `what` 与键名）。
    pub fn check_known_keys(&self, what: &str, allowed: &[&str]) -> Result<(), FeaError> {
        match self {
            StateValue::Obj(pairs) => {
                for (key, _) in pairs {
                    if !allowed.contains(&key.as_str()) {
                        return Err(FeaError::bad_args(format!(
                            "snapshot: {what}: unknown field {key:?} (supported: {})",
                            allowed.join(", ")
                        )));
                    }
                }
                Ok(())
            }
            other => Err(FeaError::bad_args(format!(
                "snapshot: {what} must be an object, got {}",
                other.kind()
            ))),
        }
    }

    pub fn req_str(&self, key: &str) -> Result<&str, FeaError> {
        self.req(key)?.as_str(key)
    }

    pub fn req_bool(&self, key: &str) -> Result<bool, FeaError> {
        self.req(key)?.as_bool(key)
    }

    pub fn req_arr(&self, key: &str) -> Result<&[StateValue], FeaError> {
        self.req(key)?.as_arr(key)
    }

    pub fn req_obj(&self, key: &str) -> Result<&StateValue, FeaError> {
        self.req(key)?.as_obj(key)
    }

    pub fn req_f64(&self, key: &str) -> Result<f64, FeaError> {
        self.req(key)?.to_f64(key)
    }

    pub fn req_i64(&self, key: &str) -> Result<i64, FeaError> {
        self.req(key)?.to_i64(key)
    }

    pub fn req_usize(&self, key: &str) -> Result<usize, FeaError> {
        self.req(key)?.to_usize(key)
    }

    pub fn req_i32(&self, key: &str) -> Result<i32, FeaError> {
        self.req(key)?.to_i32(key)
    }

    pub fn req_u8(&self, key: &str) -> Result<u8, FeaError> {
        self.req(key)?.to_u8(key)
    }

    /// `[f64]` 数组字段。
    pub fn to_f64_vec(&self, what: &str) -> Result<Vec<f64>, FeaError> {
        let arr = self.as_arr(what)?;
        arr.iter()
            .enumerate()
            .map(|(i, v)| v.to_f64(&format!("{what}[{i}]")))
            .collect()
    }

    pub fn req_f64_vec(&self, key: &str) -> Result<Vec<f64>, FeaError> {
        self.req(key)?.to_f64_vec(key)
    }

    /// `[i32]` 数组（节点 tag 列表）。
    pub fn to_tag_vec(&self, what: &str) -> Result<Vec<i32>, FeaError> {
        let arr = self.as_arr(what)?;
        arr.iter()
            .enumerate()
            .map(|(i, v)| v.to_tag(&format!("{what}[{i}]")))
            .collect()
    }

    pub fn req_tag_vec(&self, key: &str) -> Result<Vec<i32>, FeaError> {
        self.req(key)?.to_tag_vec(key)
    }

    /// `[bool]` 数组。
    pub fn to_bool_vec(&self, what: &str) -> Result<Vec<bool>, FeaError> {
        let arr = self.as_arr(what)?;
        arr.iter()
            .enumerate()
            .map(|(i, v)| v.as_bool(&format!("{what}[{i}]")))
            .collect()
    }

    pub fn req_bool_vec(&self, key: &str) -> Result<Vec<bool>, FeaError> {
        self.req(key)?.to_bool_vec(key)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accessors_read_objects_and_reject_bad_types() {
        let v = StateValue::obj(vec![
            ("type", StateValue::str("X")),
            ("n", StateValue::int(3)),
            ("x", StateValue::num(1.5)),
            ("ok", StateValue::bool(true)),
        ]);
        assert_eq!(v.req_str("type").unwrap(), "X");
        assert_eq!(v.req_usize("n").unwrap(), 3);
        assert_eq!(v.req_f64("x").unwrap(), 1.5);
        assert!(v.req_bool("ok").unwrap());
        assert!(v.get("nope").is_none());
        assert!(v.req("nope").is_err());
        assert_eq!(v.req("n").unwrap().kind(), "int");
        assert!(v.req_str("n").is_err());
        assert!(v.req_bool("n").is_err());
        assert!(StateValue::num(f64::NAN).to_f64("nan").is_err());
    }
}
