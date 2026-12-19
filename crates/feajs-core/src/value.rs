// SPDX-License-Identifier: MIT OR Apache-2.0
//! 轻量返回值（内部查询用；JS 边界再转 `Float64Array` / `number` / `string`）。

/// 轻量查询返回值（`el.response(path)` 一类内部查询；JS 边界转 number / Float64Array / string）。
#[derive(Clone, Debug, PartialEq)]
pub enum Response {
    Unit,
    Float(f64),
    Int(i64),
    Bool(bool),
    Str(String),
    Vec(Vec<f64>),
    Map(Vec<(String, Response)>),
}
