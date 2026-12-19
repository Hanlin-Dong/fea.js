// SPDX-License-Identifier: MIT OR Apache-2.0
//! 日志：`LogSink` trait（浏览器 console / 内存缓冲 / 测试）。

/// 日志去向。
pub trait LogSink {
    fn write(&self, line: &str);
}

impl<F: Fn(&str)> LogSink for F {
    fn write(&self, line: &str) {
        self(line);
    }
}

/// 丢弃日志。
pub struct NullLog;
impl LogSink for NullLog {
    fn write(&self, _line: &str) {}
}

/// 收集到最后 N 行（dev/测试用）。
pub struct MemoryLog {
    lines: std::cell::RefCell<Vec<String>>,
}

impl MemoryLog {
    pub fn new() -> Self {
        Self {
            lines: std::cell::RefCell::new(Vec::new()),
        }
    }
    pub fn lines(&self) -> Vec<String> {
        self.lines.borrow().clone()
    }
}
impl Default for MemoryLog {
    fn default() -> Self {
        Self::new()
    }
}
impl LogSink for MemoryLog {
    fn write(&self, line: &str) {
        self.lines.borrow_mut().push(line.to_string());
    }
}
