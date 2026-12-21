// SPDX-License-Identifier: MIT OR Apache-2.0
//! JSON 编解码（M6.5）：`StateValue` → 可读（2 空格缩进）/紧凑文本，以及解析回 `StateValue`。
//!
//! 约定：
//! - 字符串输出合法 JSON 转义（`\" \\ \n \r \t` 与其余 `< 0x20` 控制字符 `\u00XX`）；非 ASCII 原样 UTF-8；
//! - 浮点用 Rust `{:?}`（最短可回读十进制）；非有限（NaN/Inf）→ `nonFinite`；
//! - 对象保留字段插入顺序；数组在紧凑模式下无空白，在 pretty 模式下纯标量数组单行、含对象/数组时逐项换行；
//! - 解析：RFC 8259 子集（数字/字符串/布尔/null/数组/对象）；整数无小数/指数且落入 i64 → `Int`，否则 `Num`；
//!   拒绝重复对象键、非法转义/孤立代理、尾随字符与过深嵌套（深度上限 256）；错误统一 `io`。

use feajs_core::{FeaError, StateValue};

const MAX_DEPTH: usize = 256;

/// 可读多行 JSON（2 空格缩进）。
pub fn to_json_pretty(value: &StateValue) -> Result<String, FeaError> {
    let mut out = String::new();
    write_value(&mut out, value, true, 0)?;
    out.push('\n');
    Ok(out)
}

/// 紧凑 JSON（无空白；二进制快照记录负载用）。
pub fn to_json_compact(value: &StateValue) -> Result<String, FeaError> {
    let mut out = String::new();
    write_value(&mut out, value, false, 0)?;
    Ok(out)
}

fn push_indent(out: &mut String, level: usize) {
    for _ in 0..level {
        out.push_str("  ");
    }
}

fn write_string(out: &mut String, s: &str) {
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0c}' => out.push_str("\\f"),
            c if (c as u32) < 0x20 => {
                out.push_str(&format!("\\u{:04x}", c as u32));
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

fn write_value(
    out: &mut String,
    value: &StateValue,
    pretty: bool,
    indent: usize,
) -> Result<(), FeaError> {
    match value {
        StateValue::Null => out.push_str("null"),
        StateValue::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        StateValue::Int(i) => out.push_str(&i.to_string()),
        StateValue::Num(x) => {
            if !x.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "JSON: non-finite number {x} cannot be serialized"
                )));
            }
            out.push_str(&format!("{x:?}"));
        }
        StateValue::Str(s) => write_string(out, s),
        StateValue::Arr(items) => {
            if items.is_empty() {
                out.push_str("[]");
                return Ok(());
            }
            let scalar_only = items.iter().all(|it| {
                matches!(
                    it,
                    StateValue::Null
                        | StateValue::Bool(_)
                        | StateValue::Int(_)
                        | StateValue::Num(_)
                        | StateValue::Str(_)
                )
            });
            if !pretty || scalar_only {
                out.push('[');
                for (i, it) in items.iter().enumerate() {
                    if i > 0 {
                        out.push_str(if pretty { ", " } else { "," });
                    }
                    write_value(out, it, false, 0)?;
                }
                out.push(']');
            } else {
                out.push_str("[\n");
                for (i, it) in items.iter().enumerate() {
                    if i > 0 {
                        out.push_str(",\n");
                    }
                    push_indent(out, indent + 1);
                    write_value(out, it, true, indent + 1)?;
                }
                out.push('\n');
                push_indent(out, indent);
                out.push(']');
            }
        }
        StateValue::Obj(pairs) => {
            if pairs.is_empty() {
                out.push_str("{}");
                return Ok(());
            }
            if pretty {
                out.push_str("{\n");
                for (i, (k, v)) in pairs.iter().enumerate() {
                    if i > 0 {
                        out.push_str(",\n");
                    }
                    push_indent(out, indent + 1);
                    write_string(out, k);
                    out.push_str(": ");
                    write_value(out, v, true, indent + 1)?;
                }
                out.push('\n');
                push_indent(out, indent);
                out.push('}');
            } else {
                out.push('{');
                for (i, (k, v)) in pairs.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    write_string(out, k);
                    out.push(':');
                    write_value(out, v, false, 0)?;
                }
                out.push('}');
            }
        }
    }
    Ok(())
}

/// 解析 JSON 文本 → `StateValue`。
pub fn parse_json(text: &str) -> Result<StateValue, FeaError> {
    let mut p = Parser {
        bytes: text.as_bytes(),
        pos: 0,
        depth: 0,
    };
    let value = p.parse_value()?;
    p.skip_ws();
    if p.pos != p.bytes.len() {
        return Err(p.err("trailing characters after JSON value"));
    }
    Ok(value)
}

struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
    depth: usize,
}

impl<'a> Parser<'a> {
    fn err(&self, msg: &str) -> FeaError {
        FeaError::Io(format!("malformed JSON at byte {}: {msg}", self.pos))
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn skip_ws(&mut self) {
        while let Some(c) = self.peek() {
            if matches!(c, b' ' | b'\t' | b'\n' | b'\r') {
                self.pos += 1;
            } else {
                break;
            }
        }
    }

    fn expect_literal(&mut self, literal: &str) -> Result<(), FeaError> {
        let bytes = literal.as_bytes();
        if self.bytes.len() - self.pos < bytes.len()
            || &self.bytes[self.pos..self.pos + bytes.len()] != bytes
        {
            return Err(self.err(&format!("expected {literal}")));
        }
        self.pos += bytes.len();
        Ok(())
    }

    fn parse_value(&mut self) -> Result<StateValue, FeaError> {
        self.skip_ws();
        let Some(c) = self.peek() else {
            return Err(self.err("unexpected end of input"));
        };
        match c {
            b'n' => {
                self.expect_literal("null")?;
                Ok(StateValue::Null)
            }
            b't' => {
                self.expect_literal("true")?;
                Ok(StateValue::Bool(true))
            }
            b'f' => {
                self.expect_literal("false")?;
                Ok(StateValue::Bool(false))
            }
            b'"' => Ok(StateValue::Str(self.parse_string()?)),
            b'[' => self.parse_array(),
            b'{' => self.parse_object(),
            b'-' | b'0'..=b'9' => self.parse_number(),
            other => Err(self.err(&format!("unexpected character {:?}", other as char))),
        }
    }

    fn enter(&mut self) -> Result<(), FeaError> {
        self.depth += 1;
        if self.depth > MAX_DEPTH {
            return Err(self.err("nesting too deep"));
        }
        Ok(())
    }

    fn parse_array(&mut self) -> Result<StateValue, FeaError> {
        self.enter()?;
        self.pos += 1; // '['
        let mut items = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b']') {
            self.pos += 1;
            self.depth -= 1;
            return Ok(StateValue::Arr(items));
        }
        loop {
            let v = self.parse_value()?;
            items.push(v);
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.pos += 1;
                }
                Some(b']') => {
                    self.pos += 1;
                    self.depth -= 1;
                    return Ok(StateValue::Arr(items));
                }
                Some(other) => {
                    return Err(self.err(&format!(
                        "expected ',' or ']' in array, got {:?}",
                        other as char
                    )))
                }
                None => return Err(self.err("unterminated array")),
            }
        }
    }

    fn parse_object(&mut self) -> Result<StateValue, FeaError> {
        self.enter()?;
        self.pos += 1; // '{'
        let mut pairs: Vec<(String, StateValue)> = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            self.depth -= 1;
            return Ok(StateValue::Obj(pairs));
        }
        loop {
            self.skip_ws();
            if self.peek() != Some(b'"') {
                return Err(self.err("expected string key in object"));
            }
            let key = self.parse_string()?;
            if pairs.iter().any(|(k, _)| *k == key) {
                return Err(self.err(&format!("duplicate object key {key:?}")));
            }
            self.skip_ws();
            if self.peek() != Some(b':') {
                return Err(self.err("expected ':' after object key"));
            }
            self.pos += 1;
            let value = self.parse_value()?;
            pairs.push((key, value));
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.pos += 1;
                }
                Some(b'}') => {
                    self.pos += 1;
                    self.depth -= 1;
                    return Ok(StateValue::Obj(pairs));
                }
                Some(other) => {
                    return Err(self.err(&format!(
                        "expected ',' or '}}' in object, got {:?}",
                        other as char
                    )))
                }
                None => return Err(self.err("unterminated object")),
            }
        }
    }

    fn parse_string(&mut self) -> Result<String, FeaError> {
        debug_assert_eq!(self.peek(), Some(b'"'));
        self.pos += 1;
        let mut buf: Vec<u8> = Vec::new();
        loop {
            let Some(c) = self.peek() else {
                return Err(self.err("unterminated string"));
            };
            self.pos += 1;
            match c {
                b'"' => {
                    return String::from_utf8(buf).map_err(|_| {
                        FeaError::Io("malformed JSON: invalid UTF-8 in string".into())
                    });
                }
                b'\\' => {
                    let Some(e) = self.peek() else {
                        return Err(self.err("unterminated escape sequence"));
                    };
                    self.pos += 1;
                    match e {
                        b'"' => buf.push(b'"'),
                        b'\\' => buf.push(b'\\'),
                        b'/' => buf.push(b'/'),
                        b'b' => buf.push(0x08),
                        b'f' => buf.push(0x0c),
                        b'n' => buf.push(b'\n'),
                        b'r' => buf.push(b'\r'),
                        b't' => buf.push(b'\t'),
                        b'u' => {
                            let code = self.parse_hex4()?;
                            let ch = if (0xD800..=0xDBFF).contains(&code) {
                                if self.bytes.get(self.pos) != Some(&b'\\')
                                    || self.bytes.get(self.pos + 1) != Some(&b'u')
                                {
                                    return Err(self.err("unpaired high surrogate in \\u escape"));
                                }
                                self.pos += 2;
                                let low = self.parse_hex4()?;
                                if !(0xDC00..=0xDFFF).contains(&low) {
                                    return Err(self.err("invalid low surrogate in \\u escape"));
                                }
                                let combined = 0x10000 + ((code - 0xD800) << 10) + (low - 0xDC00);
                                char::from_u32(combined)
                                    .ok_or_else(|| self.err("invalid surrogate pair"))?
                            } else if (0xDC00..=0xDFFF).contains(&code) {
                                return Err(self.err("unpaired low surrogate in \\u escape"));
                            } else {
                                char::from_u32(code)
                                    .ok_or_else(|| self.err("invalid \\u escape"))?
                            };
                            let mut tmp = [0u8; 4];
                            buf.extend_from_slice(ch.encode_utf8(&mut tmp).as_bytes());
                        }
                        other => {
                            return Err(
                                self.err(&format!("invalid escape sequence \\{:?}", other as char))
                            )
                        }
                    }
                }
                0x00..=0x1f => {
                    return Err(self.err("unescaped control character in string"));
                }
                other => buf.push(other),
            }
        }
    }

    fn parse_hex4(&mut self) -> Result<u32, FeaError> {
        let mut value = 0u32;
        for _ in 0..4 {
            let Some(b) = self.peek() else {
                return Err(self.err("truncated \\u escape"));
            };
            let d = match b {
                b'0'..=b'9' => (b - b'0') as u32,
                b'a'..=b'f' => (b - b'a' + 10) as u32,
                b'A'..=b'F' => (b - b'A' + 10) as u32,
                _ => return Err(self.err("invalid hex digit in \\u escape")),
            };
            value = value * 16 + d;
            self.pos += 1;
        }
        Ok(value)
    }

    fn parse_number(&mut self) -> Result<StateValue, FeaError> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        match self.peek() {
            Some(b'0') => {
                self.pos += 1;
                if matches!(self.peek(), Some(b'0'..=b'9')) {
                    return Err(self.err("invalid number (leading zero)"));
                }
            }
            Some(b'1'..=b'9') => {
                while let Some(b'0'..=b'9') = self.peek() {
                    self.pos += 1;
                }
            }
            _ => return Err(self.err("invalid number (missing integer digits)")),
        }
        let mut is_float = false;
        if self.peek() == Some(b'.') {
            is_float = true;
            self.pos += 1;
            let frac_start = self.pos;
            while let Some(b'0'..=b'9') = self.peek() {
                self.pos += 1;
            }
            if self.pos == frac_start {
                return Err(self.err("invalid number (missing fraction digits)"));
            }
        }
        if matches!(self.peek(), Some(b'e') | Some(b'E')) {
            is_float = true;
            self.pos += 1;
            if matches!(self.peek(), Some(b'+') | Some(b'-')) {
                self.pos += 1;
            }
            let exp_start = self.pos;
            while let Some(b'0'..=b'9') = self.peek() {
                self.pos += 1;
            }
            if self.pos == exp_start {
                return Err(self.err("invalid number (missing exponent digits)"));
            }
        }
        let text = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|_| FeaError::Io("malformed JSON: invalid UTF-8 in number".into()))?;
        if !is_float {
            if let Ok(i) = text.parse::<i64>() {
                return Ok(StateValue::Int(i));
            }
        }
        let v: f64 = text
            .parse()
            .map_err(|_| self.err(&format!("invalid number {text:?}")))?;
        if !v.is_finite() {
            return Err(self.err(&format!("number out of range {text:?}")));
        }
        Ok(StateValue::Num(v))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_compact_and_pretty() {
        let v = StateValue::obj(vec![
            ("type", StateValue::str("Test")),
            ("n", StateValue::int(-3)),
            ("x", StateValue::num(0.1)),
            ("ok", StateValue::bool(true)),
            ("nil", StateValue::Null),
            (
                "arr",
                StateValue::Arr(vec![StateValue::int(1), StateValue::num(2.5)]),
            ),
            ("rows", StateValue::f64_matrix(&[[1.0, 2.0], [3.0, 4.0]])),
        ]);
        let compact = to_json_compact(&v).unwrap();
        assert_eq!(
            compact,
            "{\"type\":\"Test\",\"n\":-3,\"x\":0.1,\"ok\":true,\"nil\":null,\"arr\":[1,2.5],\"rows\":[[1.0,2.0],[3.0,4.0]]}"
        );
        assert_eq!(parse_json(&compact).unwrap(), v);
        let pretty = to_json_pretty(&v).unwrap();
        assert!(pretty.contains("\n  \"type\": \"Test\""));
        assert_eq!(parse_json(&pretty).unwrap(), v);
    }

    #[test]
    fn strings_escapes_and_unicode() {
        let v = StateValue::str("a\"b\\c\n\t\u{1}中😀");
        let s = to_json_compact(&v).unwrap();
        assert_eq!(parse_json(&s).unwrap(), v);
        let parsed = parse_json("\"\\u4e2d\\ud83d\\ude00\"").unwrap();
        assert_eq!(parsed, StateValue::str("中😀"));
        assert!(parse_json("\"\\ud800\"").is_err());
        assert!(parse_json("\"\\udc00\"").is_err());
        assert!(parse_json("\"a\nb\"").is_err());
    }

    #[test]
    fn rejects_malformed_and_non_finite() {
        for bad in [
            "",
            "{",
            "{\"a\":}",
            "{\"a\":1,}",
            "{\"a\":1,\"a\":2}",
            "[1 2]",
            "nul",
            "01",
            "1.",
            "1e",
            "\"x\" trailing",
            "{'a':1}",
        ] {
            let e = parse_json(bad).expect_err(bad);
            assert_eq!(e.code(), "io", "{bad}: {e}");
        }
        let e = to_json_compact(&StateValue::Num(f64::NAN)).unwrap_err();
        assert_eq!(e.code(), "nonFinite");
        let e = to_json_pretty(&StateValue::Num(f64::INFINITY)).unwrap_err();
        assert_eq!(e.code(), "nonFinite");
    }

    #[test]
    fn deep_nesting_is_rejected() {
        let deep = format!("{}1{}", "[".repeat(300), "]".repeat(300));
        assert!(parse_json(&deep).is_err());
    }
}
