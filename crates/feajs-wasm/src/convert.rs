// SPDX-License-Identifier: MIT OR Apache-2.0
//! JS 边界的错误转换 + 选项对象读取小工具。

use feajs_core::FeaError;
use wasm_bindgen::JsValue;

/// `FeaError` → 真正的 JS `Error`：`name = "FeaError"`、`code = err.code()`、`message = Display`。
pub fn to_js_err(err: FeaError) -> JsValue {
    let e = js_sys::Error::new(&err.to_string());
    e.set_name("FeaError");
    let _ = js_sys::Reflect::set(
        &e,
        &JsValue::from_str("code"),
        &JsValue::from_str(err.code()),
    );
    e.into()
}

/// 读对象上的属性（undefined / null / 取不到 → None；调用方按「缺省」处理——既有 `get_prop` 风格）。
pub fn get_prop(obj: &JsValue, key: &str) -> Option<JsValue> {
    let v = js_sys::Reflect::get(obj, &JsValue::from_str(key)).ok()?;
    if v.is_undefined() || v.is_null() {
        None
    } else {
        Some(v)
    }
}

/// 读数值属性。
pub fn get_f64(obj: &JsValue, key: &str) -> Result<f64, FeaError> {
    match get_prop(obj, key) {
        Some(v) => v
            .as_f64()
            .ok_or_else(|| FeaError::bad_args(format!("option {key:?} must be a finite number"))),
        None => Err(FeaError::bad_args(format!("missing option {key:?}"))),
    }
}

/// 读对象属性并转成 `f64`（不存在 → `None`）。
pub fn opt_f64(obj: &JsValue, key: &str) -> Result<Option<f64>, FeaError> {
    match get_prop(obj, key) {
        Some(v) => v
            .as_f64()
            .map(Some)
            .ok_or_else(|| FeaError::bad_args(format!("option {key:?} must be a number"))),
        None => Ok(None),
    }
}
