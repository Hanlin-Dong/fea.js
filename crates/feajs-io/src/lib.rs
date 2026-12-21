// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs-io — 快照 IO 基础层（M6.5）：`StateValue` ↔ JSON 文本 + 二进制快照帧 + FNV-1a 校验。
//!
//! 分层：
//! - 本 crate 只负责**通用编码**（不依赖材料/单元/分析）：`json`（可读 pretty / 紧凑输出 + 解析）
//!   与 `snapshot`（魔数 `FEAJSNAP` + 版本 + 头 + 逐对象记录 `(type_name, tag, state_bytes)` + 校验和，
//!   全部 little-endian）；
//! - 模型语义（节点/单元/材料/模式…的字段与 `type_name` 路由）在 `feajs-api` 的 `model_io` 模块，
//!   记录负载 = 对象快照的紧凑 JSON UTF-8 字节（version 1）。

#![forbid(unsafe_code)]

pub mod json;
pub mod snapshot;

pub use json::{parse_json, to_json_compact, to_json_pretty};
pub use snapshot::{
    decode_snapshot, encode_snapshot, fnv1a32, SnapshotHeader, SnapshotRecord, SNAPSHOT_HEADER_LEN,
    SNAPSHOT_MAGIC, SNAPSHOT_MIN_LEN, SNAPSHOT_VERSION,
};
