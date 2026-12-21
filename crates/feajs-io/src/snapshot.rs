// SPDX-License-Identifier: MIT OR Apache-2.0
//! 二进制快照帧（M6.5）：魔数 + 版本 + 头部 + 逐对象记录 `(type_name, tag, state_bytes)` + FNV-1a 校验和。
//!
//! 布局（全部 little-endian；`state_bytes` = 对象快照的紧凑 JSON UTF-8）：
//! ```text
//! 头（48 B）:
//!   0  ..8   magic        8 B = "FEAJSNAP"
//!   8  ..12  version      u32 = 1
//!   12 ..16  flags        u32 = 0（保留；非 0 → badArgs）
//!   16 ..20  ndm          u32
//!   20 ..24  ndf          u32
//!   24 ..32  time         f64
//!   32 ..36  next_elem_tag i32
//!   36 ..44  stamp        u64
//!   44 ..48  record_count u32
//! 记录 × record_count:
//!   type_len u16 | type_name [u8; type_len] (UTF-8)
//!   tag i32 | payload_len u32 | payload [u8; payload_len]
//! 尾部:
//!   checksum u32 = FNV-1a-32(头 + 全部记录)
//! ```
//! 错误约定：长度不足/截断 → `io`；坏魔数/坏版本/非 0 flags → `badArgs`；
//! 校验和不匹配 → `io`（在解析记录之前校验）；记录内 JSON 负载非法 → `io`。

use feajs_core::{FeaError, StateValue};

use crate::json::{parse_json, to_json_compact};

/// 快照魔数（8 字节 ASCII）。
pub const SNAPSHOT_MAGIC: [u8; 8] = *b"FEAJSNAP";
/// 当前快照格式版本。
pub const SNAPSHOT_VERSION: u32 = 1;
/// 头部字节数。
pub const SNAPSHOT_HEADER_LEN: usize = 48;
/// 最小合法快照长度（头 + 校验和）。
pub const SNAPSHOT_MIN_LEN: usize = SNAPSHOT_HEADER_LEN + 4;

/// 快照头（`ndm/ndf/time/next_elem_tag/stamp` 来自会话）。
#[derive(Clone, Debug, PartialEq)]
pub struct SnapshotHeader {
    pub version: u32,
    pub ndm: u32,
    pub ndf: u32,
    pub time: f64,
    pub next_elem_tag: i32,
    pub stamp: u64,
}

/// 逐对象记录：`type_name`（"Node" / 单元 type_name / "Diaphragm" / "PlainPattern" / "Session"）、
/// `tag`（节点或单元 tag / 序号 / 0）与状态对象。
#[derive(Clone, Debug, PartialEq)]
pub struct SnapshotRecord {
    pub type_name: String,
    pub tag: i32,
    pub state: StateValue,
}

/// FNV-1a 32 位校验和（偏移基数 `0x811c9dc5`、质数 `0x01000193`）。
pub fn fnv1a32(bytes: &[u8]) -> u32 {
    let mut h: u32 = 0x811c_9dc5;
    for &b in bytes {
        h ^= b as u32;
        h = h.wrapping_mul(0x0100_0193);
    }
    h
}

/// 编码二进制快照（version 1）。
pub fn encode_snapshot(
    header: &SnapshotHeader,
    records: &[SnapshotRecord],
) -> Result<Vec<u8>, FeaError> {
    if header.version != SNAPSHOT_VERSION {
        return Err(FeaError::bad_args(format!(
            "binary snapshot: unsupported version {} (supported: {SNAPSHOT_VERSION})",
            header.version
        )));
    }
    if !header.time.is_finite() {
        return Err(FeaError::NonFinite(format!(
            "binary snapshot: time = {}",
            header.time
        )));
    }
    if records.len() > u32::MAX as usize {
        return Err(FeaError::bad_args(
            "binary snapshot: too many records for u32 count",
        ));
    }
    let mut out = Vec::with_capacity(SNAPSHOT_HEADER_LEN + 4);
    out.extend_from_slice(&SNAPSHOT_MAGIC);
    out.extend_from_slice(&header.version.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&header.ndm.to_le_bytes());
    out.extend_from_slice(&header.ndf.to_le_bytes());
    out.extend_from_slice(&header.time.to_le_bytes());
    out.extend_from_slice(&header.next_elem_tag.to_le_bytes());
    out.extend_from_slice(&header.stamp.to_le_bytes());
    out.extend_from_slice(&(records.len() as u32).to_le_bytes());
    for rec in records {
        let name = rec.type_name.as_bytes();
        if name.is_empty() || name.len() > u16::MAX as usize {
            return Err(FeaError::bad_args(format!(
                "binary snapshot: type_name {:?} length must be 1..=65535",
                rec.type_name
            )));
        }
        let payload = to_json_compact(&rec.state)?;
        let payload = payload.as_bytes();
        if payload.len() > u32::MAX as usize {
            return Err(FeaError::bad_args(
                "binary snapshot: record payload too large for u32 length",
            ));
        }
        out.extend_from_slice(&(name.len() as u16).to_le_bytes());
        out.extend_from_slice(name);
        out.extend_from_slice(&rec.tag.to_le_bytes());
        out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        out.extend_from_slice(payload);
    }
    let sum = fnv1a32(&out);
    out.extend_from_slice(&sum.to_le_bytes());
    Ok(out)
}

fn read_u16(bytes: &[u8], pos: usize, what: &str) -> Result<u16, FeaError> {
    let end = pos + 2;
    if end > bytes.len() {
        return Err(FeaError::Io(format!(
            "binary snapshot: truncated {what} at offset {pos}"
        )));
    }
    Ok(u16::from_le_bytes([bytes[pos], bytes[pos + 1]]))
}

fn read_u32(bytes: &[u8], pos: usize, what: &str) -> Result<u32, FeaError> {
    let end = pos + 4;
    if end > bytes.len() {
        return Err(FeaError::Io(format!(
            "binary snapshot: truncated {what} at offset {pos}"
        )));
    }
    Ok(u32::from_le_bytes([
        bytes[pos],
        bytes[pos + 1],
        bytes[pos + 2],
        bytes[pos + 3],
    ]))
}

/// 解码二进制快照，返回 `(header, records)`；语义校验/对象恢复由调用方完成。
pub fn decode_snapshot(bytes: &[u8]) -> Result<(SnapshotHeader, Vec<SnapshotRecord>), FeaError> {
    if bytes.len() < SNAPSHOT_MIN_LEN {
        return Err(FeaError::Io(format!(
            "binary snapshot: truncated (need at least {SNAPSHOT_MIN_LEN} bytes, got {})",
            bytes.len()
        )));
    }
    if bytes[..8] != SNAPSHOT_MAGIC {
        return Err(FeaError::bad_args(format!(
            "binary snapshot: bad magic {:02x?} (expected ASCII \"FEAJSNAP\")",
            &bytes[..8]
        )));
    }
    let version = read_u32(bytes, 8, "version")?;
    if version != SNAPSHOT_VERSION {
        return Err(FeaError::bad_args(format!(
            "binary snapshot: unsupported version {version} (supported: {SNAPSHOT_VERSION})"
        )));
    }
    let flags = read_u32(bytes, 12, "flags")?;
    if flags != 0 {
        return Err(FeaError::bad_args(format!(
            "binary snapshot: unsupported flags 0x{flags:08x} (must be 0)"
        )));
    }
    let body = &bytes[..bytes.len() - 4];
    let stored = read_u32(bytes, bytes.len() - 4, "checksum")?;
    let computed = fnv1a32(body);
    if stored != computed {
        return Err(FeaError::Io(format!(
            "binary snapshot: checksum mismatch (stored 0x{stored:08x}, computed 0x{computed:08x})"
        )));
    }
    let ndm = read_u32(bytes, 16, "ndm")?;
    let ndf = read_u32(bytes, 20, "ndf")?;
    let time = f64::from_le_bytes([
        bytes[24], bytes[25], bytes[26], bytes[27], bytes[28], bytes[29], bytes[30], bytes[31],
    ]);
    if !time.is_finite() {
        return Err(FeaError::NonFinite(format!(
            "binary snapshot: time = {time}"
        )));
    }
    let next_elem_tag = read_u32(bytes, 32, "next_elem_tag")? as i32;
    let stamp = u64::from_le_bytes([
        bytes[36], bytes[37], bytes[38], bytes[39], bytes[40], bytes[41], bytes[42], bytes[43],
    ]);
    let count = read_u32(bytes, 44, "record_count")?;
    let mut pos = SNAPSHOT_HEADER_LEN;
    let end = body.len();
    // 每条记录至少 2(type_len)+1(name)+4(tag)+4(payload_len) = 11 字节 → 防恶意 count 巨值循环/分配。
    if count as usize > (end - pos) / 11 {
        return Err(FeaError::Io(format!(
            "binary snapshot: truncated (record_count {count} exceeds remaining {} bytes)",
            end - pos
        )));
    }
    let mut records = Vec::with_capacity(count as usize);
    for idx in 0..count {
        let type_len = read_u16(bytes, pos, "record type_len")? as usize;
        pos += 2;
        if type_len == 0 {
            return Err(FeaError::bad_args(format!(
                "binary snapshot: record {idx} has empty type_name"
            )));
        }
        if end - pos < type_len + 8 {
            return Err(FeaError::Io(format!(
                "binary snapshot: truncated record {idx} header at offset {pos}"
            )));
        }
        let type_name = std::str::from_utf8(&bytes[pos..pos + type_len])
            .map_err(|_| {
                FeaError::Io(format!(
                    "binary snapshot: record {idx} type_name is not valid UTF-8"
                ))
            })?
            .to_string();
        pos += type_len;
        let tag = read_u32(bytes, pos, "record tag")? as i32;
        pos += 4;
        let payload_len = read_u32(bytes, pos, "record payload_len")? as usize;
        pos += 4;
        if payload_len > end - pos {
            return Err(FeaError::Io(format!(
                "binary snapshot: truncated record {idx} ({type_name}, tag {tag}) payload \
                 (need {payload_len} bytes, {} remaining)",
                end - pos
            )));
        }
        let payload = &bytes[pos..pos + payload_len];
        pos += payload_len;
        let payload_str = std::str::from_utf8(payload).map_err(|_| {
            FeaError::Io(format!(
                "binary snapshot: record {idx} ({type_name}, tag {tag}) payload is not valid UTF-8"
            ))
        })?;
        let state = parse_json(payload_str).map_err(|e| {
            FeaError::Io(format!(
                "binary snapshot: record {idx} ({type_name}, tag {tag}) has invalid state payload: {e}"
            ))
        })?;
        records.push(SnapshotRecord {
            type_name,
            tag,
            state,
        });
    }
    if pos != end {
        return Err(FeaError::Io(format!(
            "binary snapshot: {} trailing bytes after records",
            end - pos
        )));
    }
    Ok((
        SnapshotHeader {
            version,
            ndm,
            ndf,
            time,
            next_elem_tag,
            stamp,
        },
        records,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> (SnapshotHeader, Vec<SnapshotRecord>) {
        (
            SnapshotHeader {
                version: 1,
                ndm: 2,
                ndf: 3,
                time: 1.25,
                next_elem_tag: 3,
                stamp: 9,
            },
            vec![
                SnapshotRecord {
                    type_name: "Node".into(),
                    tag: 1,
                    state: StateValue::obj(vec![
                        ("tag", StateValue::int(1)),
                        ("disp", StateValue::f64s(&[0.0, 0.0, 0.0])),
                    ]),
                },
                SnapshotRecord {
                    type_name: "Session".into(),
                    tag: 0,
                    state: StateValue::obj(vec![("time", StateValue::num(1.25))]),
                },
            ],
        )
    }

    #[test]
    fn header_layout_and_roundtrip() {
        let (h, recs) = sample();
        let bytes = encode_snapshot(&h, &recs).unwrap();
        assert_eq!(&bytes[..8], b"FEAJSNAP");
        assert_eq!(&bytes[8..12], &1u32.to_le_bytes());
        assert_eq!(&bytes[12..16], &0u32.to_le_bytes());
        assert_eq!(&bytes[16..20], &2u32.to_le_bytes());
        assert_eq!(&bytes[20..24], &3u32.to_le_bytes());
        assert_eq!(&bytes[44..48], &2u32.to_le_bytes());
        assert!(bytes.len() > SNAPSHOT_HEADER_LEN + 4);
        let (h2, r2) = decode_snapshot(&bytes).unwrap();
        assert_eq!(h, h2);
        assert_eq!(recs, r2);
        // FNV-1a 标准向量：空串 = 0x811c9dc5，'a' = 0xe40c292c
        assert_eq!(fnv1a32(b""), 0x811c_9dc5);
        assert_eq!(fnv1a32(b"a"), 0xe40c_292c);
    }

    #[test]
    fn rejects_corruption_with_clear_errors() {
        let (h, recs) = sample();
        let good = encode_snapshot(&h, &recs).unwrap();

        // 截断
        for cut in [
            0usize,
            8,
            20,
            SNAPSHOT_HEADER_LEN,
            good.len() - 1,
            good.len() - 5,
        ] {
            let e = decode_snapshot(&good[..cut]).unwrap_err();
            assert_eq!(e.code(), "io", "cut {cut}: {e}");
        }
        // 坏魔数
        let mut b = good.clone();
        b[0] = b'X';
        assert_eq!(decode_snapshot(&b).unwrap_err().code(), "badArgs");
        // 坏版本
        let mut b = good.clone();
        b[8..12].copy_from_slice(&2u32.to_le_bytes());
        let e = decode_snapshot(&b).unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("version 2"), "{e}");
        // 非 0 flags
        let mut b = good.clone();
        b[12..16].copy_from_slice(&1u32.to_le_bytes());
        assert_eq!(decode_snapshot(&b).unwrap_err().code(), "badArgs");
        // 坏校验和（翻转负载字节）
        let mut b = good.clone();
        let mid = SNAPSHOT_HEADER_LEN + 5;
        b[mid] ^= 0x01;
        let e = decode_snapshot(&b).unwrap_err();
        assert_eq!(e.code(), "io");
        assert!(e.to_string().contains("checksum"), "{e}");
        // 坏校验和（尾部自身）
        let mut b = good.clone();
        let last = b.len() - 1;
        b[last] ^= 0xff;
        assert_eq!(decode_snapshot(&b).unwrap_err().code(), "io");
    }

    #[test]
    fn rejects_bad_payload_and_counts() {
        let h = SnapshotHeader {
            version: 1,
            ndm: 1,
            ndf: 1,
            time: 0.0,
            next_elem_tag: 1,
            stamp: 0,
        };
        // 空 type_name
        let e = encode_snapshot(
            &h,
            &[SnapshotRecord {
                type_name: String::new(),
                tag: 0,
                state: StateValue::Null,
            }],
        )
        .unwrap_err();
        assert_eq!(e.code(), "badArgs");

        // 手工构造：坏负载 JSON + 正确校验和
        let mut b = Vec::new();
        b.extend_from_slice(&SNAPSHOT_MAGIC);
        b.extend_from_slice(&1u32.to_le_bytes());
        b.extend_from_slice(&0u32.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        b.extend_from_slice(&0.0f64.to_le_bytes());
        b.extend_from_slice(&1i32.to_le_bytes());
        b.extend_from_slice(&0u64.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        b.extend_from_slice(&4u16.to_le_bytes());
        b.extend_from_slice(b"Node");
        b.extend_from_slice(&1i32.to_le_bytes());
        b.extend_from_slice(&5u32.to_le_bytes());
        b.extend_from_slice(b"{oops");
        let sum = fnv1a32(&b);
        b.extend_from_slice(&sum.to_le_bytes());
        let e = decode_snapshot(&b).unwrap_err();
        assert_eq!(e.code(), "io");
        assert!(e.to_string().contains("invalid state payload"), "{e}");

        // record_count 虚高（合法校验和）
        let mut b = Vec::new();
        b.extend_from_slice(&SNAPSHOT_MAGIC);
        b.extend_from_slice(&1u32.to_le_bytes());
        b.extend_from_slice(&0u32.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        b.extend_from_slice(&0.0f64.to_le_bytes());
        b.extend_from_slice(&1i32.to_le_bytes());
        b.extend_from_slice(&0u64.to_le_bytes());
        b.extend_from_slice(&9999u32.to_le_bytes());
        let sum = fnv1a32(&b);
        b.extend_from_slice(&sum.to_le_bytes());
        let e = decode_snapshot(&b).unwrap_err();
        assert_eq!(e.code(), "io");
        assert!(e.to_string().contains("truncated"), "{e}");
    }
}
