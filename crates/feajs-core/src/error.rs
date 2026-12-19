// SPDX-License-Identifier: MIT OR Apache-2.0
//! 统一错误类型：Rust 侧 `FeaError`，JS 侧映射为 `Error`（`name = "FeaError"`, `code = code()`）。

use std::fmt;

/// 所有对外错误的统一类型。
#[derive(Debug, Clone, PartialEq)]
pub enum FeaError {
    /// 参数错误（未知选项、类型不符、越界…）。
    BadArgs(String),
    /// 找不到对象（节点/单元/材料/截面…）。
    NotFound {
        /// 对象类别："node" | "element" | "uniaxialMaterial" | ...
        kind: &'static str,
        tag: i32,
    },
    /// 非有限数值（NaN / Inf）输入或中间量。
    NonFinite(String),
    /// 线性方程组奇异 / 主元过小。
    Singular {
        /// "tangent" | "solve" | ...
        stage: &'static str,
    },
    /// 迭代不收敛（已回滚到上一收敛状态）。
    Convergence {
        iter: usize,
        norm: f64,
        test: &'static str,
    },
    /// 尚未实现（功能或选项），消息里带提示。
    Unimplemented(String),
    /// 句柄所属的 Model 已 dispose。
    Disposed,
    /// 插件 ABI 版本不匹配。
    AbiMismatch {
        got: u32,
        want: u32,
    },
    /// IO / 序列化错误。
    Io(String),
    Other(String),
}

impl FeaError {
    /// 稳定的字符串错误码（JS 侧 `err.code`）。
    pub fn code(&self) -> &'static str {
        match self {
            FeaError::BadArgs(_) => "badArgs",
            FeaError::NotFound { .. } => "notFound",
            FeaError::NonFinite(_) => "nonFinite",
            FeaError::Singular { .. } => "singular",
            FeaError::Convergence { .. } => "convergence",
            FeaError::Unimplemented(_) => "unimplemented",
            FeaError::Disposed => "disposed",
            FeaError::AbiMismatch { .. } => "abiMismatch",
            FeaError::Io(_) => "io",
            FeaError::Other(_) => "other",
        }
    }

    /// 便捷构造：badArgs。
    pub fn bad_args(msg: impl Into<String>) -> Self {
        FeaError::BadArgs(msg.into())
    }
}

impl fmt::Display for FeaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FeaError::BadArgs(m) => write!(f, "bad arguments: {m}"),
            FeaError::NotFound { kind, tag } => write!(f, "not found: {kind} tag={tag}"),
            FeaError::NonFinite(m) => write!(f, "non-finite value: {m}"),
            FeaError::Singular { stage } => write!(f, "singular system at stage: {stage}"),
            FeaError::Convergence { iter, norm, test } => {
                write!(
                    f,
                    "convergence failed: test={test}, iter={iter}, norm={norm:.6e}"
                )
            }
            FeaError::Unimplemented(m) => write!(f, "unimplemented: {m}"),
            FeaError::Disposed => write!(f, "model has been disposed"),
            FeaError::AbiMismatch { got, want } => {
                write!(f, "plugin ABI mismatch: got {got}, want {want}")
            }
            FeaError::Io(m) => write!(f, "io error: {m}"),
            FeaError::Other(m) => write!(f, "{m}"),
        }
    }
}

impl std::error::Error for FeaError {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_are_stable() {
        assert_eq!(FeaError::bad_args("x").code(), "badArgs");
        assert_eq!(
            FeaError::NotFound {
                kind: "node",
                tag: 3
            }
            .code(),
            "notFound"
        );
        assert_eq!(FeaError::NonFinite("E".into()).code(), "nonFinite");
        assert_eq!(FeaError::Singular { stage: "solve" }.code(), "singular");
        assert_eq!(
            FeaError::Convergence {
                iter: 30,
                norm: 1e-3,
                test: "normUnbalance"
            }
            .code(),
            "convergence"
        );
        assert_eq!(FeaError::Unimplemented("x".into()).code(), "unimplemented");
        assert_eq!(FeaError::Disposed.code(), "disposed");
        assert_eq!(
            FeaError::AbiMismatch { got: 1, want: 2 }.code(),
            "abiMismatch"
        );
        assert_eq!(FeaError::Io("x".into()).code(), "io");
        assert_eq!(FeaError::Other("x".into()).code(), "other");
    }

    #[test]
    fn display_is_readable() {
        assert_eq!(
            FeaError::NotFound {
                kind: "node",
                tag: 7
            }
            .to_string(),
            "not found: node tag=7"
        );
    }
}
