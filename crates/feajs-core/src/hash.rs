// SPDX-License-Identifier: MIT OR Apache-2.0
//! 极小的 FxHash 哈希器（M3-08 性能）：用于内部整数键热表（节点表、tag→位置表），
//! 不用于外部不可信输入。
//!
//! 算法即 rustc 使用的 multiply-rotate FxHash：`hash = (hash.rotate_left(5) ^ word) · K`，
//! `K = 0x517cc1b727220a95`。只依赖标准库，无 unsafe。

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

const FX_SEED: u64 = 0x517c_c1b7_2722_0a95;

/// FxHash 状态（`Default` 从 0 开始）。
#[derive(Default, Clone, Copy)]
pub struct FxHasher {
    hash: u64,
}

impl FxHasher {
    #[inline]
    fn add(&mut self, word: u64) {
        self.hash = (self.hash.rotate_left(5) ^ word).wrapping_mul(FX_SEED);
    }
}

impl Hasher for FxHasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.hash
    }

    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        let mut chunks = bytes.chunks_exact(8);
        for c in &mut chunks {
            let mut word = [0u8; 8];
            word.copy_from_slice(c);
            self.add(u64::from_ne_bytes(word));
        }
        let rem = chunks.remainder();
        if !rem.is_empty() {
            let mut word = [0u8; 8];
            word[..rem.len()].copy_from_slice(rem);
            self.add(u64::from_ne_bytes(word));
        }
    }

    #[inline]
    fn write_u8(&mut self, i: u8) {
        self.add(i as u64);
    }

    #[inline]
    fn write_u16(&mut self, i: u16) {
        self.add(i as u64);
    }

    #[inline]
    fn write_u32(&mut self, i: u32) {
        self.add(i as u64);
    }

    #[inline]
    fn write_u64(&mut self, i: u64) {
        self.add(i);
    }

    #[inline]
    fn write_usize(&mut self, i: usize) {
        self.add(i as u64);
    }

    #[inline]
    fn write_i8(&mut self, i: i8) {
        self.add(i as i64 as u64);
    }

    #[inline]
    fn write_i16(&mut self, i: i16) {
        self.add(i as i64 as u64);
    }

    #[inline]
    fn write_i32(&mut self, i: i32) {
        self.add(i as i64 as u64);
    }

    #[inline]
    fn write_i64(&mut self, i: i64) {
        self.add(i as u64);
    }

    #[inline]
    fn write_isize(&mut self, i: isize) {
        self.add(i as i64 as u64);
    }
}

/// `BuildHasher` 适配器（`Default`）。
pub type FxBuildHasher = BuildHasherDefault<FxHasher>;

/// 使用 FxHash 的 `HashMap` **类型别名**（整数键内部热表用；`= HashMap<K, V, FxBuildHasher>`）。
///
/// 构造约定：`HashMap::new()` / `with_capacity()` 只为默认 `RandomState` 实现，别名不支持；
/// 请用 `FxHashMap::default()`、`FxHashMap::with_capacity_and_hasher(n, FxBuildHasher::default())`
/// 或 `.collect()`（仓库内调用均为 `default()` / `with_hasher` / `collect`）。
pub type FxHashMap<K, V> = HashMap<K, V, FxBuildHasher>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hashes_differ_for_different_keys_and_are_deterministic() {
        fn h(v: i32) -> u64 {
            let mut s = FxHasher::default();
            s.write_i32(v);
            s.finish()
        }
        assert_eq!(h(1), h(1));
        assert_ne!(h(1), h(2));
        let mut m: FxHashMap<i32, i32> = FxHashMap::default();
        for i in 0..100 {
            m.insert(i, i * 2);
        }
        assert_eq!(m.len(), 100);
        assert_eq!(m[&42], 84);
    }
}
