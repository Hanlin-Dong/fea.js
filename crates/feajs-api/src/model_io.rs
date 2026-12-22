// SPDX-License-Identifier: MIT OR Apache-2.0
//! 模型 JSON 与二进制快照（M6.5）：`Session::to_json_string/from_json_str`、
//! `Session::to_binary/from_binary`、`Session::save_binary/load_binary`（原生文件便捷方法）。
//!
//! ## JSON schema（`version = 1`）
//! ```json
//! {
//!   "version": 1, "ndm": 2, "ndf": 3, "time": 1.0, "nextElemTag": 3, "stamp": 12,
//!   "nodes": [{ "tag": 1, "coords": [...], "mass": [...], "fixed": [...],
//!               "disp": [...], "dispCommit": [...], "reaction": [...],
//!               "vel": [...], "velCommit": [...], "accel": [...], "accelCommit": [...] }],
//!   "elements": [{ "type": "Truss", "tag": 1, "i": 1, "j": 2, "A": 1.0, "rho": 0.0,
//!                  "consistent": false, "material": {...}, "state": {...} }],
//!   "diaphragms": [{ "axis": 2, "master": 1, "slaves": [2, 3] }],
//!   "equalDofs": [{ "master": 1, "slave": 2, "dofs": [0, 1] }],
//!   "rigidLinks": [{ "type": "bar" | "beam", "master": 1, "slave": 2 }],
//!   "imposedMotions": [{ "node": 1, "dof": 0, "series": { "type": "Linear", "factor": 1.0 } }],
//!   "patterns": [{ "loadFactor": 1.0, "series": { "type": "Linear", "factor": 1.0 },
//!                  "loads": [{ "node": 2, "values": [1.0, 0.0, 0.0] }], "frozen": null }],
//!   "rayleigh": { ... },
//!   "rayleighK0": null, "rayleighKc": null,
//!   "trbdf2": { "valid": false, "parity": 0, "dt": 0.0, "prevU": [], "prevV": [] },
//!   "arcLengthPrevDu": null,
//!   "recorders": [{ "spec": {...}, "every": 1, "stepsSinceRecord": 0, "times": [...], "values": [...] }],
//!   "envelopes": [{ "spec": {...}, "every": 1, "stepsSinceRecord": 0, "count": 3, "max": ..., ... }]
//! }
//! ```
//! 节点按 tag 升序、单元按 tag 升序；对象字段顺序由本模块固定（输出稳定、可 diff）。
//! `arcLengthPrevDu` 为 `ArcLength` 方向延续状态（自由 dof 缩减向量或 `null`；旧快照缺失该字段按
//! `null` 兼容；长度须等于自由 dof 数且元素有限）。`recorders` / `envelopes`（M7-07）保存记录器规格
//! 与已记录历史/包络状态（旧快照缺这两个字段按空列表兼容）；样本值与包络极值/时刻中的非有限数用
//! 字符串标签 `"NaN"` / `"Infinity"` / `"-Infinity"` 编码（JSON 拒绝非有限数字字面量），`times` 必须
//! 有限。`MinUnbalDispNorm` 的自适应步长状态仍不序列化。
//!
//! ## 二进制快照
//! 帧格式见 [`feajs_io::snapshot`]（魔数 `FEAJSNAP`、版本 1、头 48 B、
//! 逐对象记录 `(type_name, tag, state_bytes)`、FNV-1a-32 校验和；全部 LE）。
//! 记录顺序：`Node`（tag 升序）→ 各内置单元（类型名 = `Element::type_name()`，tag 升序）→
//! `Diaphragm`（序号）→ `EqualDof`（序号）→ `RigidLink`（序号）→ `ImposedMotion`（序号）→
//! `PlainPattern`（序号）→ `Session`（tag 0，含 rayleigh/k0/kc/trbdf2/arcLengthPrevDu/recorders/envelopes）。
//!
//! ## 支持矩阵（version 1）
//! - 节点全部字段（coords/mass/fixed/disp/dispCommit/reaction/vel/accel/velCommit/accelCommit）；
//! - 单轴材料 8 种：`Elastic` `ElasticPP` `Steel01` `Steel02` `Concrete01` `Concrete02`
//!   `Concrete04` `BoucWen`（参数 + committed + trial 全部内部字段）；
//! - 连续体材料：`ElasticIsotropic`；截面：`FiberSection2D`（相对形心纤维 + 全部材料状态 +
//!   trial/commit 变形/力/切线）、`ElasticMembranePlateSection`（壳单元内嵌）；
//! - 单元 14 种：`Truss` `ElasticBeamColumn2D` `ElasticBeamColumn3D` `DispBeamColumn2D`
//!   `ForceBeamColumn2D` `ZeroLengthSection` `FourNodeQuad` `Tri31` `SSPquad` `Brick` `SSPbrick`
//!   `ShellMITC4` `TwoNodeLink` `CorotationalBeam2D`；
//! - 模式：`PlainPattern`（`Linear`/`Constant`/`Path`/`Trig` 时间序列、全部节点荷载条目、`frozen`）；
//! - 隔板 `Domain.diaphragms`、`equalDOF`（`equalDofs`：`{master, slave, dofs}`，`dofs` 为 0-based 内部
//!   dof 索引数组）与 `rigidLink`（`rigidLinks`：`{type: "bar"|"beam", master, slave}`）（M7-09；旧快照缺这
//!   两个字段按空列表兼容；恢复时逐条走创建校验 → 畸形即 `badArgs`）；
//!   `imposedMotion`（`imposedMotions`：`{node, dof, series}`，`dof` 为 0-based；`series` 复用
//!   `time_series_from_state`：`Linear`/`Constant`/`Path`/`Trig`；M7-10；旧快照缺该字段按空列表兼容；
//!   恢复逐条走创建校验：节点存在 / `dof < ndf` / 不重复 / 未被约束占用 → `badArgs`，与主从约束共存 →
//!   `unimplemented`；自定义 series → `unimplemented`）；
//!   `time`、`next_elem_tag`、`Domain.stamp`、Rayleigh 4 系数、
//!   `rayleigh_k0/kc` 切线缓存、`Trbdf2State`（奇偶/`dt`/`prev_u`/`prev_v`）、
//!   `arcLengthPrevDu`（`ArcLength` 跨步方向延续；自由 dof 缩减向量，恢复后峰后续算沿原分支）；
//!   记录器/包络采样定时器 `every`/`stepsSinceRecord`（M7-12：旧快照缺字段按 1/0 兼容）；
//! - 记录器与包络记录器（M7-07；M7-12 采样定时器）：`spec`（`node{node,dof,response}` / `element{element,field,component}`；
//!   旧 `ElementAxial` 规范化为 `field:"axialForce", component:0`）+ `every`（采样间隔 ≥ 1，缺省 1）+
//!   `stepsSinceRecord`（采样相位 `0 <= phase < every`，缺省 0）+ 逐样本 `times`/`values`（记录器，等长）
//!   或 `count` + `max/maxTime/min/minTime/absMax/absMaxTime`（包络；全 NaN 或全部有限且自洽）。
//!   非有限样本值用字符串标签编码（`"NaN"`/`"Infinity"`/`"-Infinity"`）。旧快照缺 `every`/`stepsSinceRecord`
//!   按 1/0 兼容；显式非法值（0/负数/小数/字符串/NaN/null、phase 越界）→ `badArgs`。
//!
//! ## 明确不支持（报错而非静默丢弃）
//! - `uniform_excitations` 非空 → `unimplemented`（"cannot serialize …"）；
//! - 插件 / JS class / 自定义材料、单元、截面（未覆盖 `snapshot`）→ `unimplemented`，消息含 `type_name`；
//! - 恢复时未知 `type_name` → `badArgs`，消息含该名称与支持名单；
//! - 求解器/分析设置（`analysis(...)` 的算法/积分器/步长）属于脚本层，不保存：恢复后重新配置并 `run`。
//! - 跨版本兼容仅 `version = 1`。

use std::collections::HashSet;
use std::path::Path as FsPath;

use feajs_core::{
    Constant, ConstraintMethod, Element, FeaError, Linear, NDMaterial, Node, NodeMap,
    Path as CorePath, RigidLinkKind, Section2D, StateValue, StressForm, Tag, TimeSeries, Trig,
    UniaxialMaterial,
};
use feajs_elements::{
    Brick, CorotationalBeam2D, DispBeamColumn2D, ElasticBeamColumn2D, ElasticBeamColumn3D,
    ElasticMembranePlateSection, ForceBeamColumn2D, FourNodeQuad, IntegrationRule, Linear3D,
    ShellMitc4, SspBrick, SspQuad, Tri31, Truss, TwoNodeLink, ZeroLengthSection,
};
use feajs_io::{
    decode_snapshot, encode_snapshot, parse_json, to_json_pretty, SnapshotHeader, SnapshotRecord,
};
use feajs_materials::{
    BoucWen, Concrete01, Concrete02, Concrete04, Elastic, ElasticIsotropic, ElasticPP,
    FiberSection2D, Steel01, Steel02,
};

use crate::session::{
    validate_recorder_every, ElementField, Envelope, ImposedMotion, NodalLoad, NodeResponse,
    PlainPattern, Recorder, RecorderSpec, Session,
};
use crate::{Rayleigh, Trbdf2State};

/// 模型 JSON `version`（当前唯一支持值）。
pub const MODEL_JSON_VERSION: u32 = 1;

/// 内置单轴材料类型名（恢复路由表）。
pub const UNIAXIAL_TYPE_NAMES: &[&str] = &[
    "Elastic",
    "ElasticPP",
    "Steel01",
    "Steel02",
    "Concrete01",
    "Concrete02",
    "Concrete04",
    "BoucWen",
];
/// 内置连续体材料类型名（恢复路由表）。
pub const ND_TYPE_NAMES: &[&str] = &["ElasticIsotropic"];
/// 内置截面类型名（恢复路由表）。
pub const SECTION_TYPE_NAMES: &[&str] = &["FiberSection2D"];
/// 内置单元类型名（恢复路由表；与 `Element::type_name()` 一致）。
pub const ELEMENT_TYPE_NAMES: &[&str] = &[
    "Truss",
    "ElasticBeamColumn2D",
    "ElasticBeamColumn3D",
    "DispBeamColumn2D",
    "ForceBeamColumn2D",
    "ZeroLengthSection",
    "FourNodeQuad",
    "Tri31",
    "SSPquad",
    "Brick",
    "SSPbrick",
    "ShellMITC4",
    "TwoNodeLink",
    "CorotationalBeam2D",
];
/// 内置时间序列类型名。
pub const SERIES_TYPE_NAMES: &[&str] = &["Linear", "Constant", "Path", "Trig"];

// ---------------------------------------------------------------------------
// StateValue 小工具
// ---------------------------------------------------------------------------

fn bools_state(values: &[bool]) -> StateValue {
    StateValue::Arr(values.iter().map(|&b| StateValue::Bool(b)).collect())
}

fn tags_state(values: &[Tag]) -> StateValue {
    StateValue::Arr(values.iter().map(|&t| StateValue::Int(t as i64)).collect())
}

fn check_len(ctx: &str, field: &str, got: usize, want: usize) -> Result<(), FeaError> {
    if got == want {
        Ok(())
    } else {
        Err(FeaError::bad_args(format!(
            "{ctx}: field {field:?} has {got} entries, expected {want}"
        )))
    }
}

/// 给错误消息加路径上下文（保留错误码）。
fn add_ctx(e: FeaError, ctx: &str) -> FeaError {
    match e {
        FeaError::BadArgs(m) => FeaError::BadArgs(format!("{ctx}: {m}")),
        FeaError::NonFinite(m) => FeaError::NonFinite(format!("{ctx}: {m}")),
        FeaError::Unimplemented(m) => FeaError::Unimplemented(format!("{ctx}: {m}")),
        other => other,
    }
}

fn numeric(v: &StateValue) -> Option<f64> {
    match v {
        StateValue::Num(x) => Some(*x),
        StateValue::Int(i) => Some(*i as f64),
        _ => None,
    }
}

/// 比较两个快照对象的模型参数（忽略每个对象里的 `state` 子树；数值 Int/Num 视为同值），
/// 返回第一处差异的字段路径（如 `fibers[0].yRel (1 vs 2)`）。
fn first_param_diff(a: &StateValue, b: &StateValue, path: &str) -> Option<String> {
    let sub = |key: &str| {
        if path.is_empty() {
            key.to_string()
        } else {
            format!("{path}.{key}")
        }
    };
    match (a, b) {
        (StateValue::Obj(pa), StateValue::Obj(pb)) => {
            for (k, av) in pa {
                if k == "state" {
                    continue;
                }
                let p = sub(k);
                match pb.iter().find(|(bk, _)| bk == k) {
                    Some((_, bv)) => {
                        if let Some(d) = first_param_diff(av, bv, &p) {
                            return Some(d);
                        }
                    }
                    None => return Some(format!("{p} (missing)")),
                }
            }
            for (k, _) in pb {
                if k == "state" {
                    continue;
                }
                if !pa.iter().any(|(ak, _)| ak == k) {
                    return Some(format!("{} (unexpected parameter)", sub(k)));
                }
            }
            None
        }
        (StateValue::Arr(xa), StateValue::Arr(xb)) => {
            if xa.len() != xb.len() {
                return Some(format!("{path} (length {} vs {})", xa.len(), xb.len()));
            }
            for (i, (av, bv)) in xa.iter().zip(xb.iter()).enumerate() {
                let p = if path.is_empty() {
                    format!("[{i}]")
                } else {
                    format!("{path}[{i}]")
                };
                if let Some(d) = first_param_diff(av, bv, &p) {
                    return Some(d);
                }
            }
            None
        }
        _ => {
            if let (Some(x), Some(y)) = (numeric(a), numeric(b)) {
                if x != y {
                    return Some(format!("{path} ({x} vs {y})"));
                }
                return None;
            }
            if a != b {
                return Some(format!("{path} (parameter differs)"));
            }
            None
        }
    }
}

fn check_params_match(
    proto: &StateValue,
    other: &StateValue,
    what: &str,
    expected: &str,
) -> Result<(), FeaError> {
    if let Some(diff) = first_param_diff(proto, other, "") {
        return Err(FeaError::bad_args(format!(
            "{what}: parameters differ from {expected} at {diff} (only state may differ)"
        )));
    }
    Ok(())
}

fn read_fixed<const N: usize>(v: &StateValue, what: &str) -> Result<[f64; N], FeaError> {
    let values = v.to_f64_vec(what)?;
    values.try_into().map_err(|values: Vec<f64>| {
        FeaError::bad_args(format!(
            "{what}: expected {N} entries, got {}",
            values.len()
        ))
    })
}

fn read_tags<const N: usize>(v: &StateValue, what: &str) -> Result<[Tag; N], FeaError> {
    let tags = v.to_tag_vec(what)?;
    tags.try_into().map_err(|tags: Vec<Tag>| {
        FeaError::bad_args(format!(
            "{what}: expected {N} node tags, got {}",
            tags.len()
        ))
    })
}

fn option_f64_state(v: Option<f64>) -> StateValue {
    match v {
        Some(x) => StateValue::Num(x),
        None => StateValue::Null,
    }
}

fn option_f64_from_state(v: &StateValue, what: &str) -> Result<Option<f64>, FeaError> {
    match v {
        StateValue::Null => Ok(None),
        StateValue::Num(_) | StateValue::Int(_) => Ok(Some(v.to_f64(what)?)),
        other => Err(FeaError::bad_args(format!(
            "{what}: expected null or number, got {}",
            other.kind()
        ))),
    }
}

/// 矩阵稀疏三元组（Rayleigh `K_0` / `K_c` 缓存）。
type Trip = Vec<(usize, usize, f64)>;

fn trip_option_state(v: Option<&Trip>) -> StateValue {
    match v {
        None => StateValue::Null,
        Some(trip) => StateValue::Arr(
            trip.iter()
                .map(|&(r, c, val)| {
                    StateValue::Arr(vec![
                        StateValue::Int(r as i64),
                        StateValue::Int(c as i64),
                        StateValue::Num(val),
                    ])
                })
                .collect(),
        ),
    }
}

fn trip_option_from_state(
    v: &StateValue,
    what: &str,
    ndof: usize,
) -> Result<Option<Trip>, FeaError> {
    match v {
        StateValue::Null => Ok(None),
        StateValue::Arr(items) => {
            let mut out = Vec::with_capacity(items.len());
            let mut seen: HashSet<(usize, usize)> = HashSet::with_capacity(items.len());
            for (i, item) in items.iter().enumerate() {
                let row = item.as_arr(&format!("{what}[{i}]"))?;
                check_len(&format!("{what}[{i}]"), "triplet", row.len(), 3)?;
                let r = row[0].to_usize(&format!("{what}[{i}][0]"))?;
                let c = row[1].to_usize(&format!("{what}[{i}][1]"))?;
                let val = row[2].to_f64(&format!("{what}[{i}][2]"))?;
                if r >= ndof || c >= ndof {
                    return Err(FeaError::bad_args(format!(
                        "{what}[{i}]: sparse index ({r}, {c}) out of bounds for ndof {ndof}"
                    )));
                }
                if !val.is_finite() {
                    return Err(FeaError::NonFinite(format!("{what}[{i}][2] = {val}")));
                }
                if !seen.insert((r, c)) {
                    return Err(FeaError::bad_args(format!(
                        "{what}: duplicate sparse index ({r}, {c})"
                    )));
                }
                out.push((r, c, val));
            }
            Ok(Some(out))
        }
        other => Err(FeaError::bad_args(format!(
            "{what}: expected null or an array of [row, col, value], got {}",
            other.kind()
        ))),
    }
}

fn rayleigh_state(r: &Rayleigh) -> StateValue {
    StateValue::obj(vec![
        ("alphaM", StateValue::num(r.alpha_m)),
        ("betaK", StateValue::num(r.beta_k)),
        ("betaKinit", StateValue::num(r.beta_k_init)),
        ("betaKcomm", StateValue::num(r.beta_k_comm)),
    ])
}

fn rayleigh_from_state(v: &StateValue) -> Result<Rayleigh, FeaError> {
    v.as_obj("rayleigh")?;
    v.check_known_keys("rayleigh", &["alphaM", "betaK", "betaKinit", "betaKcomm"])?;
    Rayleigh::new(
        v.req_f64("alphaM")?,
        v.req_f64("betaK")?,
        v.req_f64("betaKinit")?,
        v.req_f64("betaKcomm")?,
    )
}

fn trbdf2_state(t: &Trbdf2State) -> StateValue {
    StateValue::obj(vec![
        ("valid", StateValue::bool(t.valid)),
        ("parity", StateValue::int(t.parity as i64)),
        ("dt", StateValue::num(t.dt)),
        ("prevU", StateValue::f64s(&t.prev_u)),
        ("prevV", StateValue::f64s(&t.prev_v)),
    ])
}

/// `ArcLength` 方向状态（M7-01）：`null` 或自由 dof 缩减向量 `[f64]`。
fn arc_length_prev_du_state(v: &Option<Vec<f64>>) -> StateValue {
    match v {
        Some(d) => StateValue::f64s(d),
        None => StateValue::Null,
    }
}

fn arc_length_prev_du_from_state(
    v: Option<&StateValue>,
    nfree: usize,
) -> Result<Option<Vec<f64>>, FeaError> {
    match v {
        None | Some(StateValue::Null) => Ok(None),
        Some(other) => {
            let d = other.to_f64_vec("arcLengthPrevDu")?;
            if d.len() != nfree {
                return Err(FeaError::bad_args(format!(
                    "arcLengthPrevDu: must have {nfree} entries (number of free dofs), got {}",
                    d.len()
                )));
            }
            Ok(Some(d))
        }
    }
}

fn trbdf2_from_state(v: &StateValue, ndof: usize) -> Result<Trbdf2State, FeaError> {
    v.as_obj("trbdf2")?;
    v.check_known_keys("trbdf2", &["valid", "parity", "dt", "prevU", "prevV"])?;
    let valid = v.req_bool("valid")?;
    let parity = v.req_u8("parity")?;
    if parity > 1 {
        return Err(FeaError::bad_args(format!(
            "trbdf2 snapshot: parity must be 0 or 1, got {parity}"
        )));
    }
    let dt = v.req_f64("dt")?;
    let prev_u = v.req_f64_vec("prevU")?;
    let prev_v = v.req_f64_vec("prevV")?;
    if prev_u.len() != prev_v.len() {
        return Err(FeaError::bad_args(format!(
            "trbdf2 snapshot: prevU/prevV length mismatch ({} vs {})",
            prev_u.len(),
            prev_v.len()
        )));
    }
    if valid {
        if dt <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "trbdf2 snapshot: valid chain requires dt > 0, got {dt}"
            )));
        }
        if !prev_u.is_empty() && prev_u.len() != ndof {
            return Err(FeaError::bad_args(format!(
                "trbdf2 snapshot: prevU/prevV must have {ndof} entries (ndof), got {}",
                prev_u.len()
            )));
        }
        if parity == 1 && prev_u.is_empty() {
            return Err(FeaError::bad_args(format!(
                "trbdf2 snapshot: parity 1 (BDF2) requires prevU/prevV history of length {ndof}"
            )));
        }
    } else if parity != 0 || dt != 0.0 || !prev_u.is_empty() || !prev_v.is_empty() {
        return Err(FeaError::bad_args(
            "trbdf2 snapshot: valid=false requires parity=0, dt=0 and empty prevU/prevV",
        ));
    }
    Ok(Trbdf2State {
        prev_u,
        prev_v,
        parity,
        dt,
        valid,
    })
}

// ---------------------------------------------------------------------------
// 节点
// ---------------------------------------------------------------------------

fn node_state(n: &Node) -> StateValue {
    StateValue::obj(vec![
        ("tag", StateValue::int(n.tag as i64)),
        ("coords", StateValue::f64s(&n.coords)),
        ("mass", StateValue::f64s(&n.mass)),
        ("fixed", bools_state(&n.fixed)),
        ("disp", StateValue::f64s(&n.disp)),
        ("dispCommit", StateValue::f64s(&n.disp_commit)),
        ("reaction", StateValue::f64s(&n.reaction)),
        ("vel", StateValue::f64s(&n.vel)),
        ("velCommit", StateValue::f64s(&n.vel_commit)),
        ("accel", StateValue::f64s(&n.accel)),
        ("accelCommit", StateValue::f64s(&n.accel_commit)),
    ])
}

fn node_from_state(v: &StateValue, ndm: usize, ndf: usize) -> Result<Node, FeaError> {
    v.as_obj("node")?;
    v.check_known_keys(
        "node",
        &[
            "tag",
            "coords",
            "mass",
            "fixed",
            "disp",
            "dispCommit",
            "reaction",
            "vel",
            "velCommit",
            "accel",
            "accelCommit",
        ],
    )?;
    let tag = v.req_i32("tag")?;
    let ctx = format!("node {tag}");
    let coords = v.req_f64_vec("coords")?;
    check_len(&ctx, "coords", coords.len(), ndm)?;
    let mass = v.req_f64_vec("mass")?;
    check_len(&ctx, "mass", mass.len(), ndf)?;
    if let Some((i, &m)) = mass.iter().enumerate().find(|(_, m)| **m < 0.0) {
        return Err(FeaError::bad_args(format!(
            "{ctx}: mass[{i}] must be >= 0, got {m}"
        )));
    }
    let fixed = v.req_bool_vec("fixed")?;
    check_len(&ctx, "fixed", fixed.len(), ndf)?;
    let disp = v.req_f64_vec("disp")?;
    check_len(&ctx, "disp", disp.len(), ndf)?;
    let disp_commit = v.req_f64_vec("dispCommit")?;
    check_len(&ctx, "dispCommit", disp_commit.len(), ndf)?;
    let reaction = v.req_f64_vec("reaction")?;
    check_len(&ctx, "reaction", reaction.len(), ndf)?;
    let vel = v.req_f64_vec("vel")?;
    check_len(&ctx, "vel", vel.len(), ndf)?;
    let vel_commit = v.req_f64_vec("velCommit")?;
    check_len(&ctx, "velCommit", vel_commit.len(), ndf)?;
    let accel = v.req_f64_vec("accel")?;
    check_len(&ctx, "accel", accel.len(), ndf)?;
    let accel_commit = v.req_f64_vec("accelCommit")?;
    check_len(&ctx, "accelCommit", accel_commit.len(), ndf)?;
    let mut node = Node::new(tag, coords, ndf);
    node.mass = mass;
    node.fixed = fixed;
    node.disp = disp;
    node.disp_commit = disp_commit;
    node.reaction = reaction;
    node.vel = vel;
    node.vel_commit = vel_commit;
    node.accel = accel;
    node.accel_commit = accel_commit;
    Ok(node)
}

fn diaphragm_state(d: &feajs_core::Diaphragm) -> StateValue {
    StateValue::obj(vec![
        ("axis", StateValue::uint(d.axis)),
        ("master", StateValue::int(d.master as i64)),
        ("slaves", tags_state(&d.slaves)),
    ])
}

fn equal_dof_state(e: &feajs_core::EqualDof) -> StateValue {
    let mut fields = vec![
        ("master", StateValue::int(e.master as i64)),
        ("slave", StateValue::int(e.slave as i64)),
        (
            "dofs",
            StateValue::Arr(e.dofs.iter().map(|&d| StateValue::uint(d)).collect()),
        ),
    ];
    // M7-15：仅 penalty 条目追加 `method` / `alpha`；transform 条目形态与 M7-09 完全一致（不加字段）。
    if let ConstraintMethod::Penalty { alpha } = e.method {
        fields.push(("method", StateValue::str("penalty")));
        fields.push(("alpha", StateValue::num(alpha)));
    }
    StateValue::obj(fields)
}

fn rigid_link_state(r: &feajs_core::RigidLink) -> StateValue {
    let mut fields = vec![
        (
            "type",
            StateValue::str(match r.kind {
                RigidLinkKind::Bar => "bar",
                RigidLinkKind::Beam => "beam",
            }),
        ),
        ("master", StateValue::int(r.master as i64)),
        ("slave", StateValue::int(r.slave as i64)),
    ];
    if let ConstraintMethod::Penalty { alpha } = r.method {
        fields.push(("method", StateValue::str("penalty")));
        fields.push(("alpha", StateValue::num(alpha)));
    }
    StateValue::obj(fields)
}

/// 解析约束条目的可选 `method` / `alpha`（M7-15）：
/// - 无 `method` → `Transformation`（旧快照兼容）；带 `alpha` → `badArgs`；
/// - `"transformation"` → 不允许带 `alpha`；
/// - `"penalty"` → 必须带有限 `alpha > 0`（快照写出总是显式）；缺 `alpha`/值非数/非有限/`<= 0` → `badArgs`；
/// - 其它字符串 / 非字符串 → `badArgs`。
fn constraint_method_from_state(sv: &StateValue, what: &str) -> Result<ConstraintMethod, FeaError> {
    let Some(mv) = sv.get("method") else {
        if sv.get("alpha").is_some() {
            return Err(FeaError::bad_args(format!(
                "{what}: alpha is only allowed with method \"penalty\""
            )));
        }
        return Ok(ConstraintMethod::Transformation);
    };
    let name = mv.as_str("method").map_err(|e| add_ctx(e, what))?;
    match name {
        "transformation" => {
            if sv.get("alpha").is_some() {
                return Err(FeaError::bad_args(format!(
                    "{what}: alpha is only allowed with method \"penalty\""
                )));
            }
            Ok(ConstraintMethod::Transformation)
        }
        "penalty" => {
            let av = sv.get("alpha").ok_or_else(|| {
                FeaError::bad_args(format!(
                    "{what}: method \"penalty\" requires field \"alpha\" (finite number > 0)"
                ))
            })?;
            let alpha = match av {
                StateValue::Num(x) => *x,
                StateValue::Int(i) => *i as f64,
                other => {
                    return Err(FeaError::bad_args(format!(
                        "{what}: alpha must be a finite number > 0, got {}",
                        other.kind()
                    )))
                }
            };
            if !alpha.is_finite() || alpha <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "{what}: alpha must be a finite number > 0, got {alpha}"
                )));
            }
            Ok(ConstraintMethod::Penalty { alpha })
        }
        other => Err(FeaError::bad_args(format!(
            "{what}: unknown constraint method {other:?} (supported: transformation, penalty)"
        ))),
    }
}

/// 校验并读取一条 `equalDofs[i]`：`{master, slave, dofs, method?, alpha?}`（严格键白名单；
/// `dofs` 每项为非负整数；`method`/`alpha` 见 [`constraint_method_from_state`]）；
/// 结构与类型错误 → `badArgs`；语义校验由 [`feajs_core::Domain::add_equal_dof_with`] 完成。
fn equal_dof_from_state(
    sv: &StateValue,
    what: &str,
) -> Result<(Tag, Tag, Vec<usize>, ConstraintMethod), FeaError> {
    sv.as_obj(what)?;
    sv.check_known_keys(what, &["master", "slave", "dofs", "method", "alpha"])?;
    let master = sv.req_i32("master").map_err(|e| add_ctx(e, what))?;
    let slave = sv.req_i32("slave").map_err(|e| add_ctx(e, what))?;
    let arr = sv.req_arr("dofs").map_err(|e| add_ctx(e, what))?;
    let mut dofs = Vec::with_capacity(arr.len());
    for (k, dv) in arr.iter().enumerate() {
        dofs.push(dv.to_usize(&format!("{what}.dofs[{k}]"))?);
    }
    let method = constraint_method_from_state(sv, what)?;
    Ok((master, slave, dofs, method))
}

/// 校验并读取一条 `rigidLinks[i]`：`{type: "bar"|"beam", master, slave, method?, alpha?}`（严格键
/// 白名单；未知 `type` → `badArgs`）；语义校验由 [`feajs_core::Domain::add_rigid_link_with`] 完成。
fn rigid_link_from_state(
    sv: &StateValue,
    what: &str,
) -> Result<(RigidLinkKind, Tag, Tag, ConstraintMethod), FeaError> {
    sv.as_obj(what)?;
    sv.check_known_keys(what, &["type", "master", "slave", "method", "alpha"])?;
    let ty = sv.req_str("type").map_err(|e| add_ctx(e, what))?;
    let kind = match ty {
        "bar" => RigidLinkKind::Bar,
        "beam" => RigidLinkKind::Beam,
        other => {
            return Err(FeaError::bad_args(format!(
                "{what}: unknown rigidLink type {other:?} (supported: bar, beam)"
            )))
        }
    };
    let master = sv.req_i32("master").map_err(|e| add_ctx(e, what))?;
    let slave = sv.req_i32("slave").map_err(|e| add_ctx(e, what))?;
    let method = constraint_method_from_state(sv, what)?;
    Ok((kind, master, slave, method))
}

fn imposed_motion_state(m: &ImposedMotion) -> Result<StateValue, FeaError> {
    Ok(StateValue::obj(vec![
        ("node", StateValue::int(m.node as i64)),
        ("dof", StateValue::uint(m.dof)),
        ("series", m.series.snapshot()?),
    ]))
}

/// 校验并读取一条 `imposedMotions[i]`：`{node, dof, series}`（严格键白名单；`dof` 为非负整数
/// 0-based；`series` 复用 [`time_series_from_state`]：`Linear`/`Constant`/`Path`/`Trig`）。
/// 结构与类型错误 → `badArgs`；语义校验（节点存在 / `dof < ndf` / 重复 / 与约束冲突 → `badArgs`；
/// 模型有主从约束 → `unimplemented`）由 [`Session::restore_imposed_motion`] 完成（M7-10）。
fn imposed_motion_from_state(
    sv: &StateValue,
    what: &str,
) -> Result<(Tag, usize, Box<dyn TimeSeries>), FeaError> {
    sv.as_obj(what)?;
    sv.check_known_keys(what, &["node", "dof", "series"])?;
    let node = sv.req_i32("node").map_err(|e| add_ctx(e, what))?;
    let dof = sv.req_usize("dof").map_err(|e| add_ctx(e, what))?;
    let series_v = sv.req("series").map_err(|e| add_ctx(e, what))?;
    let series =
        time_series_from_state(series_v).map_err(|e| add_ctx(e, &format!("{what}.series")))?;
    Ok((node, dof, series))
}

// ---------------------------------------------------------------------------
// 模式 / 时间序列
// ---------------------------------------------------------------------------

fn pattern_state(p: &PlainPattern) -> Result<StateValue, FeaError> {
    let loads = p
        .loads
        .iter()
        .map(|l| {
            StateValue::obj(vec![
                ("node", StateValue::int(l.node as i64)),
                ("values", StateValue::f64s(&l.values)),
            ])
        })
        .collect();
    Ok(StateValue::obj(vec![
        ("loadFactor", StateValue::num(p.load_factor)),
        ("series", p.series.snapshot()?),
        ("loads", StateValue::Arr(loads)),
        ("frozen", option_f64_state(p.frozen)),
    ]))
}

fn time_series_from_state(v: &StateValue) -> Result<Box<dyn TimeSeries>, FeaError> {
    v.as_obj("series")?;
    let ty = v.req_str("type")?;
    let ts: Box<dyn TimeSeries> = match ty {
        "Linear" => {
            v.check_known_keys("series Linear", &["type", "factor"])?;
            Box::new(Linear::new(v.req_f64("factor")?))
        }
        "Constant" => {
            v.check_known_keys("series Constant", &["type", "factor"])?;
            Box::new(Constant::new(v.req_f64("factor")?))
        }
        "Path" => {
            v.check_known_keys(
                "series Path",
                &["type", "dt", "values", "factor", "startTime", "useLast"],
            )?;
            Box::new(CorePath::new(
                v.req_f64("dt")?,
                v.req_f64_vec("values")?,
                v.req_f64("factor")?,
                v.req_f64("startTime")?,
                v.req_bool("useLast")?,
            )?)
        }
        "Trig" => {
            v.check_known_keys(
                "series Trig",
                &[
                    "type",
                    "tStart",
                    "tEnd",
                    "period",
                    "factor",
                    "shift",
                    "zeroShift",
                ],
            )?;
            Box::new(Trig::new(
                v.req_f64("tStart")?,
                v.req_f64("tEnd")?,
                v.req_f64("period")?,
                v.req_f64("factor")?,
                v.req_f64("shift")?,
                v.req_f64("zeroShift")?,
            )?)
        }
        other => {
            return Err(FeaError::bad_args(format!(
                "unknown type_name {other:?} in time series snapshot (supported: {})",
                SERIES_TYPE_NAMES.join(", ")
            )))
        }
    };
    Ok(ts)
}

fn pattern_from_state(v: &StateValue, ndf: usize) -> Result<PlainPattern, FeaError> {
    v.as_obj("pattern")?;
    v.check_known_keys("pattern", &["loadFactor", "series", "loads", "frozen"])?;
    let load_factor = v.req_f64("loadFactor")?;
    let series = time_series_from_state(v.req("series")?)?;
    let frozen = option_f64_from_state(v.req("frozen")?, "pattern frozen")?;
    let mut loads = Vec::new();
    for (i, item) in v.req_arr("loads")?.iter().enumerate() {
        item.as_obj(&format!("pattern load {i}"))?;
        item.check_known_keys(&format!("pattern load {i}"), &["node", "values"])?;
        let node = item.req_i32("node")?;
        let values = item.req_f64_vec("values")?;
        check_len(&format!("pattern load {i}"), "values", values.len(), ndf)?;
        loads.push(NodalLoad { node, values });
    }
    Ok(PlainPattern {
        load_factor,
        series,
        loads,
        frozen,
    })
}

// ---------------------------------------------------------------------------
// 材料 / 截面（type_name 路由表）
// ---------------------------------------------------------------------------

fn stress_form_from_str(s: &str, what: &str) -> Result<StressForm, FeaError> {
    match s {
        "PlaneStress" => Ok(StressForm::PlaneStress),
        "PlaneStrain" => Ok(StressForm::PlaneStrain),
        "ThreeD" => Ok(StressForm::ThreeD),
        other => Err(FeaError::bad_args(format!(
            "{what}: unknown stress form {other:?} (expected PlaneStress/PlaneStrain/ThreeD)"
        ))),
    }
}

/// 由快照构造内置单轴材料（`type_name` 路由：`UNIAXIAL_TYPE_NAMES`）并回填状态。
pub fn uniaxial_from_state(v: &StateValue) -> Result<Box<dyn UniaxialMaterial>, FeaError> {
    v.as_obj("uniaxial material")?;
    let ty = v.req_str("type")?;
    let mut mat: Box<dyn UniaxialMaterial> = match ty {
        "Elastic" => Box::new(Elastic::new(v.req_f64("E")?)?),
        "ElasticPP" => Box::new(ElasticPP::new(
            v.req_f64("E")?,
            v.req_f64("epsyP")?,
            v.req_f64("epsyN")?,
            v.req_f64("eps0")?,
        )?),
        "Steel01" => Box::new(Steel01::new(
            v.req_f64("Fy")?,
            v.req_f64("E")?,
            v.req_f64("b")?,
        )?),
        "Steel02" => Box::new(Steel02::new(
            v.req_f64("Fy")?,
            v.req_f64("E")?,
            v.req_f64("b")?,
            v.req_f64("R0")?,
            v.req_f64("cR1")?,
            v.req_f64("cR2")?,
        )?),
        "Concrete01" => Box::new(Concrete01::new(
            v.req_f64("fpc")?,
            v.req_f64("epsc0")?,
            v.req_f64("fpcu")?,
            v.req_f64("epsU")?,
        )?),
        "Concrete02" => Box::new(Concrete02::new(
            v.req_f64("fpc")?,
            v.req_f64("epsc0")?,
            v.req_f64("fpcu")?,
            v.req_f64("epsU")?,
            v.req_f64("lambda")?,
            v.req_f64("ft")?,
            v.req_f64("Ets")?,
        )?),
        "Concrete04" => Box::new(Concrete04::new(
            v.req_f64("fpc")?,
            v.req_f64("epsc0")?,
            v.req_f64("epscu")?,
            v.req_f64("Ec0")?,
            v.req_f64("ft")?,
            v.req_f64("etu")?,
            v.req_f64("beta")?,
        )?),
        "BoucWen" => Box::new(BoucWen::new(
            v.req_f64("alpha")?,
            v.req_f64("ko")?,
            v.req_f64("n")?,
            v.req_f64("gamma")?,
            v.req_f64("beta")?,
            v.req_f64("Ao")?,
            v.req_f64("deltaA")?,
            v.req_f64("deltaNu")?,
            v.req_f64("deltaEta")?,
        )?),
        other => {
            return Err(FeaError::bad_args(format!(
                "unknown type_name {other:?} in uniaxial material snapshot (supported: {}; \
                 custom/plugin/JS materials have no state protocol)",
                UNIAXIAL_TYPE_NAMES.join(", ")
            )))
        }
    };
    mat.restore_state(v)
        .map_err(|e| add_ctx(e, &format!("uniaxial material {ty}")))?;
    Ok(mat)
}

/// 由快照构造内置连续体材料（`type_name` 路由：`ND_TYPE_NAMES`）并回填状态。
pub fn nd_from_state(v: &StateValue) -> Result<Box<dyn NDMaterial>, FeaError> {
    v.as_obj("ND material")?;
    let ty = v.req_str("type")?;
    let mut mat: Box<dyn NDMaterial> = match ty {
        "ElasticIsotropic" => {
            let form = stress_form_from_str(v.req_str("form")?, "ElasticIsotropic form")?;
            Box::new(ElasticIsotropic::with_form(
                v.req_f64("E")?,
                v.req_f64("nu")?,
                form,
            )?)
        }
        other => {
            return Err(FeaError::bad_args(format!(
                "unknown type_name {other:?} in NDMaterial snapshot (supported: {}; \
                 custom/plugin/JS materials have no state protocol)",
                ND_TYPE_NAMES.join(", ")
            )))
        }
    };
    mat.restore_state(v)
        .map_err(|e| add_ctx(e, &format!("ND material {ty}")))?;
    Ok(mat)
}

/// 由快照构造内置 2D 截面（`type_name` 路由：`SECTION_TYPE_NAMES`）并回填状态。
pub fn section_from_state(v: &StateValue) -> Result<Box<dyn Section2D>, FeaError> {
    v.as_obj("section")?;
    let ty = v.req_str("type")?;
    match ty {
        "FiberSection2D" => {
            let mut inputs = Vec::new();
            for (i, f) in v.req_arr("fibers")?.iter().enumerate() {
                f.as_obj(&format!("FiberSection2D fiber {i}"))?;
                let y_rel = f.req_f64("yRel")?;
                let area = f.req_f64("area")?;
                let mat = uniaxial_from_state(f.req_obj("material")?)
                    .map_err(|e| add_ctx(e, &format!("FiberSection2D fiber {i}")))?;
                inputs.push((y_rel, 0.0, area, mat));
            }
            let mut sec = FiberSection2D::from_relative_fibers(inputs)
                .map_err(|e| add_ctx(e, "FiberSection2D section"))?;
            sec.restore_state(v)
                .map_err(|e| add_ctx(e, "FiberSection2D section"))?;
            Ok(Box::new(sec))
        }
        other => Err(FeaError::bad_args(format!(
            "unknown type_name {other:?} in section snapshot (supported: {})",
            SECTION_TYPE_NAMES.join(", ")
        ))),
    }
}

fn plate_section_from_state(v: &StateValue) -> Result<ElasticMembranePlateSection, FeaError> {
    v.as_obj("plate section")?;
    let ty = v.req_str("type")?;
    if ty != "ElasticMembranePlateSection" {
        return Err(FeaError::bad_args(format!(
            "unknown type_name {ty:?} in plate section snapshot \
             (supported: ElasticMembranePlateSection)"
        )));
    }
    v.check_known_keys(
        "ElasticMembranePlateSection snapshot",
        &["type", "E", "nu", "h"],
    )?;
    ElasticMembranePlateSection::new(v.req_f64("E")?, v.req_f64("nu")?, v.req_f64("h")?)
        .map_err(|e| add_ctx(e, "ElasticMembranePlateSection section"))
}

fn integration_from_state(v: &StateValue) -> Result<IntegrationRule, FeaError> {
    v.as_obj("integration")?;
    v.check_known_keys("integration", &["type", "points"])?;
    let ty = v.req_str("type")?;
    let points = v.req_usize("points")?;
    match ty {
        "Legendre" => Ok(IntegrationRule::Legendre { points }),
        "Lobatto" => Ok(IntegrationRule::Lobatto { points }),
        other => Err(FeaError::bad_args(format!(
            "unknown integration type {other:?} (supported: Legendre, Lobatto)"
        ))),
    }
}

// ---------------------------------------------------------------------------
// 单元（14 种内置；type_name 路由）
// ---------------------------------------------------------------------------

/// 由快照构造内置单元（`type_name` 路由：`ELEMENT_TYPE_NAMES`，含子材料/截面）并回填状态。
pub fn element_from_state(
    v: &StateValue,
    ndm: usize,
    ndf: usize,
) -> Result<Box<dyn Element>, FeaError> {
    element_from_state_impl(v, ndm, ndf, None)
}

fn element_from_state_impl(
    v: &StateValue,
    ndm: usize,
    ndf: usize,
    nodes: Option<&NodeMap>,
) -> Result<Box<dyn Element>, FeaError> {
    v.as_obj("element")?;
    let ty = v.req_str("type")?;
    let tag = v.req_i32("tag")?;
    let require_model = |ok: bool, name: &str, need: &str| -> Result<(), FeaError> {
        if ok {
            Ok(())
        } else {
            Err(FeaError::bad_args(format!(
                "{name} snapshot requires {need} (model has ndm={ndm}, ndf={ndf})"
            )))
        }
    };
    let ctx = format!("element {ty} tag {tag}");
    let el: Box<dyn Element> = match ty {
        "Truss" => {
            let i = v.req_i32("i")?;
            let j = v.req_i32("j")?;
            let a = v.req_f64("A")?;
            let material = uniaxial_from_state(v.req_obj("material")?)?;
            let mut el = Truss::new(tag, i, j, a, ndm, ndf, material)?
                .with_mass(v.req_f64("rho")?, v.req_bool("consistent")?)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "ElasticBeamColumn2D" => {
            require_model(ndm == 2 && ndf == 3, ty, "ndm=2, ndf=3")?;
            let mut el = ElasticBeamColumn2D::new(
                tag,
                v.req_i32("i")?,
                v.req_i32("j")?,
                v.req_f64("A")?,
                v.req_f64("E")?,
                v.req_f64("I")?,
            )?
            .with_pdelta(v.req_bool("pdelta")?)
            .with_mass(v.req_f64("rho")?, v.req_bool("consistent")?)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "CorotationalBeam2D" => {
            require_model(ndm == 2 && ndf == 3, ty, "ndm=2, ndf=3")?;
            let i_node = v.req_i32("i")?;
            let j_node = v.req_i32("j")?;
            let mut el = CorotationalBeam2D::new(
                tag,
                i_node,
                j_node,
                v.req_f64("A")?,
                v.req_f64("E")?,
                v.req_f64("I")?,
            )?
            .with_mass(v.req_f64("rho")?, v.req_bool("consistent")?)?;
            if let Some(nodes) = nodes {
                if let (Some(ni), Some(nj)) = (nodes.get(&i_node), nodes.get(&j_node)) {
                    let (dx, dy) = (nj.coords[0] - ni.coords[0], nj.coords[1] - ni.coords[1]);
                    let l2 = dx * dx + dy * dy;
                    if !l2.is_finite() || l2 <= 0.0 {
                        return Err(FeaError::bad_args(format!(
                            "CorotationalBeam2D {tag}: zero length (nodes {i_node} and {j_node} at the same point)"
                        )));
                    }
                }
            }
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "ElasticBeamColumn3D" => {
            require_model(ndm == 3 && ndf == 6, ty, "ndm=3, ndf=6")?;
            let vecxz = read_fixed::<3>(v.req("vecXZ")?, "ElasticBeamColumn3D vecXZ")?;
            let transf = Linear3D::new(vecxz)?;
            let mut el = ElasticBeamColumn3D::new(
                tag,
                v.req_i32("i")?,
                v.req_i32("j")?,
                v.req_f64("A")?,
                v.req_f64("E")?,
                v.req_f64("G")?,
                v.req_f64("J")?,
                v.req_f64("Iy")?,
                v.req_f64("Iz")?,
                transf,
            )?
            .with_mass(v.req_f64("rho")?, v.req_bool("consistent")?)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "DispBeamColumn2D" => {
            require_model(ndm == 2 && ndf == 3, ty, "ndm=2, ndf=3")?;
            let rule = integration_from_state(v.req("integration")?)?;
            let secs = v.req_arr("sections")?;
            if secs.is_empty() {
                return Err(FeaError::bad_args(
                    "DispBeamColumn2D snapshot: sections must not be empty",
                ));
            }
            let proto =
                section_from_state(&secs[0]).map_err(|e| add_ctx(e, &format!("{ty} section 0")))?;
            let proto_snap = proto
                .snapshot()
                .map_err(|e| add_ctx(e, &format!("{ty} section 0")))?;
            for (i, snap) in secs.iter().enumerate().skip(1) {
                let other = section_from_state(snap)
                    .map_err(|e| add_ctx(e, &format!("{ty} section {i}")))?;
                let other_snap = other
                    .snapshot()
                    .map_err(|e| add_ctx(e, &format!("{ty} section {i}")))?;
                check_params_match(
                    &proto_snap,
                    &other_snap,
                    &format!("{ty} snapshot sections[{i}]"),
                    "sections[0]",
                )?;
            }
            let mut el = DispBeamColumn2D::new(tag, v.req_i32("i")?, v.req_i32("j")?, proto, rule)?
                .with_pdelta(v.req_bool("pdelta")?)
                .with_mass(v.req_f64("rho")?, v.req_bool("consistent")?)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "ForceBeamColumn2D" => {
            require_model(ndm == 2 && ndf == 3, ty, "ndm=2, ndf=3")?;
            let rule = integration_from_state(v.req("integration")?)?;
            let secs = v.req_arr("sections")?;
            if secs.is_empty() {
                return Err(FeaError::bad_args(
                    "ForceBeamColumn2D snapshot: sections must not be empty",
                ));
            }
            let proto =
                section_from_state(&secs[0]).map_err(|e| add_ctx(e, &format!("{ty} section 0")))?;
            let proto_snap = proto
                .snapshot()
                .map_err(|e| add_ctx(e, &format!("{ty} section 0")))?;
            for (i, snap) in secs.iter().enumerate().skip(1) {
                let other = section_from_state(snap)
                    .map_err(|e| add_ctx(e, &format!("{ty} section {i}")))?;
                let other_snap = other
                    .snapshot()
                    .map_err(|e| add_ctx(e, &format!("{ty} section {i}")))?;
                check_params_match(
                    &proto_snap,
                    &other_snap,
                    &format!("{ty} snapshot sections[{i}]"),
                    "sections[0]",
                )?;
            }
            let mut el =
                ForceBeamColumn2D::new(tag, v.req_i32("i")?, v.req_i32("j")?, proto, rule)?
                    .with_pdelta(v.req_bool("pdelta")?)
                    .with_mass(v.req_f64("rho")?, v.req_bool("consistent")?)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "ZeroLengthSection" => {
            require_model(ndm == 2 && ndf == 3, ty, "ndm=2, ndf=3")?;
            let sec = section_from_state(v.req_obj("section")?)?;
            let mut el = ZeroLengthSection::new(tag, v.req_i32("i")?, v.req_i32("j")?, sec)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "TwoNodeLink" => {
            require_model(
                matches!((ndm, ndf), (2, 2) | (2, 3) | (3, 6)),
                ty,
                "(ndm=2, ndf=2|3) or (ndm=3, ndf=6)",
            )?;
            let mats_arr = v.req_arr("materials")?;
            let mut mats = Vec::with_capacity(mats_arr.len());
            for (k, mv) in mats_arr.iter().enumerate() {
                if matches!(mv, StateValue::Null) {
                    mats.push(None);
                } else {
                    let m = uniaxial_from_state(mv)
                        .map_err(|e| add_ctx(e, &format!("TwoNodeLink material slot {k}")))?;
                    mats.push(Some(m));
                }
            }
            let orientation = match v.req("orientation")? {
                StateValue::Null => None,
                ov => {
                    let vals = ov.to_f64_vec("TwoNodeLink orientation")?;
                    if vals.len() != ndm {
                        return Err(FeaError::bad_args(format!(
                            "TwoNodeLink orientation: expected {ndm} entries, got {}",
                            vals.len()
                        )));
                    }
                    let mut o = [0.0f64; 3];
                    for (k, &x) in vals.iter().enumerate() {
                        o[k] = x;
                    }
                    Some(o)
                }
            };
            let vecxz = match v.req("vecxz")? {
                StateValue::Null => None,
                vv => {
                    let vals = vv.to_f64_vec("TwoNodeLink vecxz")?;
                    if vals.len() != 3 {
                        return Err(FeaError::bad_args(format!(
                            "TwoNodeLink vecxz: expected 3 entries, got {}",
                            vals.len()
                        )));
                    }
                    Some([vals[0], vals[1], vals[2]])
                }
            };
            let i_node = v.req_i32("i")?;
            let j_node = v.req_i32("j")?;
            let mut el = TwoNodeLink::new(tag, i_node, j_node, ndm, ndf, mats, orientation, vecxz)?;
            if let Some(nodes) = nodes {
                if let (Some(ni), Some(nj)) = (nodes.get(&i_node), nodes.get(&j_node)) {
                    // 节点坐标可用时统一解析局部轴并校验（含 3D 缺省方向 + 有效 vecxz 平行）
                    el.validate_axes(&ni.coords, &nj.coords)?;
                }
            }
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "FourNodeQuad" => {
            require_model(
                ndm == 2 && (2..=6).contains(&ndf),
                ty,
                "ndm=2, ndf in 2..=6",
            )?;
            let nodes = read_tags::<4>(v.req("nodes")?, "FourNodeQuad nodes")?;
            let thickness = v.req_f64("thickness")?;
            let form = stress_form_from_str(v.req_str("form")?, "FourNodeQuad form")?;
            let mats = v.req_arr("materials")?;
            check_len("FourNodeQuad", "materials", mats.len(), 4)?;
            for (i, m) in mats.iter().enumerate().skip(1) {
                check_params_match(
                    &mats[0],
                    m,
                    &format!("FourNodeQuad snapshot materials[{i}]"),
                    "materials[0]",
                )?;
            }
            let material = nd_from_state(&mats[0])?;
            let mut el = FourNodeQuad::new(tag, nodes, thickness, form, material, ndm, ndf)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "Tri31" => {
            require_model(
                ndm == 2 && (2..=6).contains(&ndf),
                ty,
                "ndm=2, ndf in 2..=6",
            )?;
            let nodes = read_tags::<3>(v.req("nodes")?, "Tri31 nodes")?;
            let thickness = v.req_f64("thickness")?;
            let form = stress_form_from_str(v.req_str("form")?, "Tri31 form")?;
            let material = nd_from_state(v.req_obj("material")?)?;
            let mut el = Tri31::new(tag, nodes, thickness, form, material, ndm, ndf)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "SSPquad" => {
            require_model(
                ndm == 2 && (2..=6).contains(&ndf),
                ty,
                "ndm=2, ndf in 2..=6",
            )?;
            let nodes = read_tags::<4>(v.req("nodes")?, "SSPquad nodes")?;
            let thickness = v.req_f64("thickness")?;
            let form = stress_form_from_str(v.req_str("form")?, "SSPquad form")?;
            let material = nd_from_state(v.req_obj("material")?)?;
            let mut el = SspQuad::new(tag, nodes, thickness, form, material, ndm, ndf)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "Brick" => {
            require_model(
                ndm == 3 && (3..=6).contains(&ndf),
                ty,
                "ndm=3, ndf in 3..=6",
            )?;
            let nodes = read_tags::<8>(v.req("nodes")?, "Brick nodes")?;
            let mats = v.req_arr("materials")?;
            check_len("Brick", "materials", mats.len(), 8)?;
            for (i, m) in mats.iter().enumerate().skip(1) {
                check_params_match(
                    &mats[0],
                    m,
                    &format!("Brick snapshot materials[{i}]"),
                    "materials[0]",
                )?;
            }
            let material = nd_from_state(&mats[0])?;
            let mut el = Brick::new(tag, nodes, material, ndm, ndf)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "SSPbrick" => {
            require_model(
                ndm == 3 && (3..=6).contains(&ndf),
                ty,
                "ndm=3, ndf in 3..=6",
            )?;
            let nodes = read_tags::<8>(v.req("nodes")?, "SSPbrick nodes")?;
            let material = nd_from_state(v.req_obj("material")?)?;
            let mut el = SspBrick::new(tag, nodes, material, ndm, ndf)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        "ShellMITC4" => {
            require_model(ndm == 3 && ndf == 6, ty, "ndm=3, ndf=6")?;
            let nodes = read_tags::<4>(v.req("nodes")?, "ShellMITC4 nodes")?;
            let section = plate_section_from_state(v.req_obj("section")?)?;
            let mut el = ShellMitc4::new(tag, nodes, section, ndm, ndf)?;
            el.restore_state(v).map_err(|e| add_ctx(e, &ctx))?;
            Box::new(el)
        }
        other => {
            return Err(FeaError::bad_args(format!(
                "unknown type_name {other:?} in element snapshot (tag {tag}) (supported: {}; \
                 custom/plugin/JS elements have no state protocol)",
                ELEMENT_TYPE_NAMES.join(", ")
            )))
        }
    };
    Ok(el)
}

// ---------------------------------------------------------------------------
// 记录器 / 包络记录器（M7-07 快照保留历史与规格）
// ---------------------------------------------------------------------------

fn node_response_name(r: NodeResponse) -> &'static str {
    match r {
        NodeResponse::Disp => "disp",
        NodeResponse::Vel => "vel",
        NodeResponse::Accel => "accel",
        NodeResponse::Reaction => "reaction",
    }
}

fn node_response_from_name(s: &str) -> Option<NodeResponse> {
    match s {
        "disp" => Some(NodeResponse::Disp),
        "vel" => Some(NodeResponse::Vel),
        "accel" => Some(NodeResponse::Accel),
        "reaction" => Some(NodeResponse::Reaction),
        _ => None,
    }
}

/// 记录器样本值 → JSON 值：有限数用数值字面量；`NaN` / `±Infinity` 用字符串标签
/// `"NaN"` / `"Infinity"` / `"-Infinity"`（JSON 编解码器拒绝非有限数字字面量）。
fn sample_value_state(v: f64) -> StateValue {
    if v.is_finite() {
        StateValue::Num(v)
    } else if v.is_nan() {
        StateValue::str("NaN")
    } else if v.is_sign_positive() {
        StateValue::str("Infinity")
    } else {
        StateValue::str("-Infinity")
    }
}

/// JSON 值 → 记录器样本值（数值或上述字符串标签；其他字符串/类型 → `badArgs`）。
fn sample_value_from_state(v: &StateValue, what: &str) -> Result<f64, FeaError> {
    match v {
        StateValue::Num(x) => {
            if x.is_finite() {
                Ok(*x)
            } else {
                Err(FeaError::NonFinite(format!(
                    "snapshot: {what} is non-finite ({x})"
                )))
            }
        }
        StateValue::Int(i) => Ok(*i as f64),
        StateValue::Str(s) => match s.as_str() {
            "NaN" => Ok(f64::NAN),
            "Infinity" => Ok(f64::INFINITY),
            "-Infinity" => Ok(f64::NEG_INFINITY),
            other => Err(FeaError::bad_args(format!(
                "snapshot: {what} has unknown non-finite tag {other:?} \
                 (expected \"NaN\", \"Infinity\" or \"-Infinity\")"
            ))),
        },
        other => Err(FeaError::bad_args(format!(
            "snapshot: {what} must be a number or \"NaN\"/\"Infinity\"/\"-Infinity\" string, got {}",
            other.kind()
        ))),
    }
}

/// 记录器时刻数组：全部有限，否则 `nonFinite`。
fn finite_times_state(times: &[f64], what: &str) -> Result<StateValue, FeaError> {
    for (i, t) in times.iter().enumerate() {
        if !t.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "snapshot: {what}[{i}] = {t} must be finite"
            )));
        }
    }
    Ok(StateValue::f64s(times))
}

/// 记录器规格 → 规范 JSON 形态（`ElementAxial` 规范化为 `{kind:"element", field:"axialForce", component:0}`；
/// M7-13 `nodeSet`：`{kind:"nodeSet", nodes:[...], dofs:[0-based...], response}`）。
fn recorder_spec_state(spec: &RecorderSpec) -> StateValue {
    match spec {
        RecorderSpec::Node {
            node,
            dof,
            response,
        } => StateValue::obj(vec![
            ("kind", StateValue::str("node")),
            ("node", StateValue::int(*node as i64)),
            ("dof", StateValue::uint(*dof)),
            ("response", StateValue::str(node_response_name(*response))),
        ]),
        RecorderSpec::NodeSet {
            nodes,
            dofs,
            response,
        } => StateValue::obj(vec![
            ("kind", StateValue::str("nodeSet")),
            (
                "nodes",
                StateValue::Arr(nodes.iter().map(|&n| StateValue::int(n as i64)).collect()),
            ),
            (
                "dofs",
                StateValue::Arr(dofs.iter().map(|&d| StateValue::uint(d)).collect()),
            ),
            ("response", StateValue::str(node_response_name(*response))),
        ]),
        RecorderSpec::ElementAxial { element } => StateValue::obj(vec![
            ("kind", StateValue::str("element")),
            ("element", StateValue::int(*element as i64)),
            ("field", StateValue::str(ElementField::AxialForce.as_str())),
            ("component", StateValue::int(0)),
        ]),
        RecorderSpec::Element {
            element,
            field,
            component,
        } => StateValue::obj(vec![
            ("kind", StateValue::str("element")),
            ("element", StateValue::int(*element as i64)),
            ("field", StateValue::str(field.as_str())),
            ("component", StateValue::uint(*component)),
        ]),
    }
}

fn recorder_state(r: &Recorder) -> Result<StateValue, FeaError> {
    Ok(StateValue::obj(vec![
        ("spec", recorder_spec_state(&r.spec)),
        ("every", StateValue::uint(r.every)),
        ("stepsSinceRecord", StateValue::uint(r.steps_since_record)),
        ("times", finite_times_state(&r.times, "recorder times")?),
        (
            "values",
            StateValue::Arr(r.values.iter().map(|&v| sample_value_state(v)).collect()),
        ),
    ]))
}

/// 校验包络极值/时刻自洽（编码与恢复共用）：
/// - `count == 0`：六个极值/时刻全为 `NaN`；
/// - `count > 0`：全为 `NaN`（所有样本均 NaN）或全部有限（`±Infinity` 不接受——包络极值/时刻
///   只允许「全 NaN」或「全有限」）且 `max >= min`、`absMax ∈ {max, min}`、
///   `|absMax| = max(|max|, |min|)`，并满足时刻自洽（`Envelope::update` 并列保留首次）：
///   - `max == min` → `maxTime == minTime`；
///   - `absMax == max` → `absMaxTime == maxTime`；
///   - `absMax == min` → `absMaxTime == minTime`。
fn check_envelope_fields(what: &str, count: usize, vals: [f64; 6]) -> Result<(), FeaError> {
    let all_nan = vals.iter().all(|v| v.is_nan());
    if count == 0 {
        if !all_nan {
            return Err(FeaError::bad_args(format!(
                "{what}: empty envelope (count 0) must have NaN max/maxTime/min/minTime/absMax/absMaxTime"
            )));
        }
        return Ok(());
    }
    if all_nan {
        return Ok(());
    }
    if !vals.iter().all(|v| v.is_finite()) {
        return Err(FeaError::bad_args(format!(
            "{what}: envelope extremes/times must be all finite or all NaN (count {count})"
        )));
    }
    let [max, max_time, min, min_time, abs_max, abs_max_time] = vals;
    if max < min {
        return Err(FeaError::bad_args(format!(
            "{what}: max ({max}) must be >= min ({min})"
        )));
    }
    if abs_max != max && abs_max != min {
        return Err(FeaError::bad_args(format!(
            "{what}: absMax ({abs_max}) must equal max ({max}) or min ({min})"
        )));
    }
    let largest = max.abs().max(min.abs());
    if abs_max.abs() != largest {
        return Err(FeaError::bad_args(format!(
            "{what}: |absMax| ({}) must equal max(|max|, |min|) ({largest})",
            abs_max.abs()
        )));
    }
    if max == min && max_time != min_time {
        return Err(FeaError::bad_args(format!(
            "{what}: maxTime ({max_time}) must equal minTime ({min_time}) when max equals min"
        )));
    }
    if abs_max == max && abs_max_time != max_time {
        return Err(FeaError::bad_args(format!(
            "{what}: absMaxTime ({abs_max_time}) must equal maxTime ({max_time}) when absMax equals max"
        )));
    }
    if abs_max == min && abs_max_time != min_time {
        return Err(FeaError::bad_args(format!(
            "{what}: absMaxTime ({abs_max_time}) must equal minTime ({min_time}) when absMax equals min"
        )));
    }
    Ok(())
}

fn envelope_state(e: &Envelope) -> Result<StateValue, FeaError> {
    check_envelope_fields(
        "snapshot: envelope",
        e.count,
        [
            e.max,
            e.max_time,
            e.min,
            e.min_time,
            e.abs_max,
            e.abs_max_time,
        ],
    )?;
    Ok(StateValue::obj(vec![
        ("spec", recorder_spec_state(&e.spec)),
        ("every", StateValue::uint(e.every)),
        ("stepsSinceRecord", StateValue::uint(e.steps_since_record)),
        ("count", StateValue::uint(e.count)),
        ("max", sample_value_state(e.max)),
        ("maxTime", sample_value_state(e.max_time)),
        ("min", sample_value_state(e.min)),
        ("minTime", sample_value_state(e.min_time)),
        ("absMax", sample_value_state(e.abs_max)),
        ("absMaxTime", sample_value_state(e.abs_max_time)),
    ]))
}

/// 读取记录器/包络快照的采样定时器字段（M7-12）：`every` 缺省 1、`stepsSinceRecord` 缺省 0
/// （旧快照兼容）；`every` 须为 `1..=MAX_RECORDER_EVERY` 整数、`0 <= stepsSinceRecord < every`，
/// 否则 `badArgs`（消息含字段名与路径）。
fn recorder_timing_from_state(v: &StateValue, what: &str) -> Result<(usize, usize), FeaError> {
    let every = match v.get("every") {
        None => 1,
        Some(ev) => ev
            .to_usize(&format!("{what}.every"))
            .map_err(|e| add_ctx(e, what))?,
    };
    validate_recorder_every(every, what)?;
    let phase = match v.get("stepsSinceRecord") {
        None => 0,
        Some(pv) => pv
            .to_usize(&format!("{what}.stepsSinceRecord"))
            .map_err(|e| add_ctx(e, what))?,
    };
    if phase >= every {
        return Err(FeaError::bad_args(format!(
            "{what}: stepsSinceRecord ({phase}) must be in [0, every={every})"
        )));
    }
    Ok((every, phase))
}

/// 恢复时把规格校验错误统一映射为 `badArgs`（含路径上下文）：引用缺失节点/元素也视为畸形快照。
fn spec_restore_error(e: FeaError, what: &str) -> FeaError {
    match e {
        FeaError::NotFound { kind, tag } => {
            FeaError::BadArgs(format!("{what}: {kind} {tag} not found"))
        }
        other => other,
    }
}

/// 快照恢复统一错误包装：先加路径上下文，再把 `NotFound` 包装为 `badArgs`（消息保留原因）。
fn restore_ctx(e: FeaError, what: &str) -> FeaError {
    spec_restore_error(add_ctx(e, what), what)
}

fn recorder_spec_from_state(
    v: &StateValue,
    session: &Session,
    what: &str,
) -> Result<RecorderSpec, FeaError> {
    v.as_obj(what)?;
    let kind = v.req_str("kind").map_err(|e| add_ctx(e, what))?;
    let spec = match kind {
        "node" => {
            v.check_known_keys(what, &["kind", "node", "dof", "response"])
                .map_err(|e| add_ctx(e, what))?;
            let node = v.req_i32("node").map_err(|e| add_ctx(e, what))?;
            let dof = v.req_usize("dof").map_err(|e| add_ctx(e, what))?;
            let response_name = v.req_str("response").map_err(|e| add_ctx(e, what))?;
            let response = node_response_from_name(response_name).ok_or_else(|| {
                FeaError::bad_args(format!(
                    "{what}: unknown response {response_name:?} \
                     (supported: \"disp\", \"vel\", \"accel\", \"reaction\")"
                ))
            })?;
            RecorderSpec::Node {
                node,
                dof,
                response,
            }
        }
        "nodeSet" => {
            // M7-13：多节点/多自由度向量记录器（nodes/dofs 0-based；重复允许）。
            v.check_known_keys(what, &["kind", "nodes", "dofs", "response"])
                .map_err(|e| add_ctx(e, what))?;
            let nodes = v.req_tag_vec("nodes").map_err(|e| add_ctx(e, what))?;
            let dofs_arr = v.req_arr("dofs").map_err(|e| add_ctx(e, what))?;
            let mut dofs = Vec::with_capacity(dofs_arr.len());
            for (k, item) in dofs_arr.iter().enumerate() {
                dofs.push(
                    item.to_usize(&format!("{what}.dofs[{k}]"))
                        .map_err(|e| add_ctx(e, what))?,
                );
            }
            let response_name = v.req_str("response").map_err(|e| add_ctx(e, what))?;
            let response = node_response_from_name(response_name).ok_or_else(|| {
                FeaError::bad_args(format!(
                    "{what}: unknown response {response_name:?} \
                     (supported: \"disp\", \"vel\", \"accel\", \"reaction\")"
                ))
            })?;
            RecorderSpec::NodeSet {
                nodes,
                dofs,
                response,
            }
        }
        "element" => {
            v.check_known_keys(what, &["kind", "element", "field", "component"])
                .map_err(|e| add_ctx(e, what))?;
            let element = v.req_i32("element").map_err(|e| add_ctx(e, what))?;
            let field_name = v.req_str("field").map_err(|e| add_ctx(e, what))?;
            let field = ElementField::parse(field_name).ok_or_else(|| {
                FeaError::bad_args(format!(
                    "{what}: unknown field {field_name:?} (supported: \"axialForce\", \"basicForce\", \
                     \"basicDeformation\", \"sectionForce\", \"sectionDeformation\", \"stress\", \"strain\")"
                ))
            })?;
            let component = v.req_usize("component").map_err(|e| add_ctx(e, what))?;
            RecorderSpec::Element {
                element,
                field,
                component,
            }
        }
        other => {
            return Err(FeaError::bad_args(format!(
            "{what}: unknown spec kind {other:?} (supported: \"node\", \"nodeSet\", \"element\")"
        )))
        }
    };
    session
        .validate_recorder_spec(&spec, what)
        .map_err(|e| spec_restore_error(e, what))?;
    Ok(spec)
}

fn recorder_from_state(
    v: &StateValue,
    session: &Session,
    what: &str,
) -> Result<Recorder, FeaError> {
    v.as_obj(what)?;
    v.check_known_keys(
        what,
        &["spec", "every", "stepsSinceRecord", "times", "values"],
    )
    .map_err(|e| add_ctx(e, what))?;
    let (every, steps_since_record) = recorder_timing_from_state(v, what)?;
    let spec = recorder_spec_from_state(
        v.req("spec").map_err(|e| add_ctx(e, what))?,
        session,
        &format!("{what}.spec"),
    )?;
    let times = v.req_f64_vec("times").map_err(|e| add_ctx(e, what))?;
    let values_arr = v.req_arr("values").map_err(|e| add_ctx(e, what))?;
    // M7-13：`values.len() == times.len() * width`（标量 width = 1 等价于等长）。
    let width = spec.width();
    let expected = times.len() * width;
    if values_arr.len() != expected {
        if width == 1 {
            return Err(FeaError::bad_args(format!(
                "{what}: times has {} entries, values has {} (must be equal)",
                times.len(),
                values_arr.len()
            )));
        }
        return Err(FeaError::bad_args(format!(
            "{what}: times has {} entries (width {}), values has {} (expected {})",
            times.len(),
            width,
            values_arr.len(),
            expected
        )));
    }
    let mut values = Vec::with_capacity(values_arr.len());
    for (k, item) in values_arr.iter().enumerate() {
        values.push(sample_value_from_state(
            item,
            &format!("{what}.values[{k}]"),
        )?);
    }
    Ok(Recorder {
        spec,
        every,
        steps_since_record,
        times,
        values,
    })
}

fn envelope_from_state(
    v: &StateValue,
    session: &Session,
    what: &str,
) -> Result<Envelope, FeaError> {
    v.as_obj(what)?;
    v.check_known_keys(
        what,
        &[
            "spec",
            "every",
            "stepsSinceRecord",
            "count",
            "max",
            "maxTime",
            "min",
            "minTime",
            "absMax",
            "absMaxTime",
        ],
    )
    .map_err(|e| add_ctx(e, what))?;
    let (every, steps_since_record) = recorder_timing_from_state(v, what)?;
    let spec = recorder_spec_from_state(
        v.req("spec").map_err(|e| add_ctx(e, what))?,
        session,
        &format!("{what}.spec"),
    )?;
    // M7-13：包络不支持向量 nodeSet 规格（畸形快照 → badArgs）。
    if matches!(spec, RecorderSpec::NodeSet { .. }) {
        return Err(FeaError::bad_args(format!(
            "{what}: envelopeRecorder does not support nodeSet specs"
        )));
    }
    let count = v.req_usize("count").map_err(|e| add_ctx(e, what))?;
    let num = |key: &str| -> Result<f64, FeaError> {
        sample_value_from_state(
            v.req(key).map_err(|e| add_ctx(e, what))?,
            &format!("{what}.{key}"),
        )
    };
    let max = num("max")?;
    let max_time = num("maxTime")?;
    let min = num("min")?;
    let min_time = num("minTime")?;
    let abs_max = num("absMax")?;
    let abs_max_time = num("absMaxTime")?;
    check_envelope_fields(
        what,
        count,
        [max, max_time, min, min_time, abs_max, abs_max_time],
    )?;
    Ok(Envelope {
        spec,
        every,
        steps_since_record,
        count,
        max,
        max_time,
        min,
        min_time,
        abs_max,
        abs_max_time,
    })
}

// ---------------------------------------------------------------------------
// Session → StateValue / 二进制记录
// ---------------------------------------------------------------------------

fn check_serializable(s: &Session) -> Result<(), FeaError> {
    if !s.uniform_excitations.is_empty() {
        return Err(FeaError::Unimplemented(format!(
            "cannot serialize session with {} uniformExcitation pattern(s): uniformExcitation is not supported by save/restore \
             (remove them before snapshot)",
            s.uniform_excitations.len()
        )));
    }
    // M7-08：模态阻尼不随快照保存（模态基/频率绑定调用时刻切线 K 与质量 M，且 C_modal 为稠密算子；
    // 恢复后若继续用旧基会与连续计算不一致）→ 明确拒绝（消息含 modal damping）。
    if s.modal_damping.is_some() {
        return Err(FeaError::Unimplemented(
            "cannot serialize session with modal damping: modalDamping is not supported by save/restore \
             (call clearModalDamping() before snapshot, then re-apply modalDamping after restore)"
                .to_string(),
        ));
    }
    Ok(())
}

fn session_extras_state(s: &Session) -> Result<StateValue, FeaError> {
    let mut recorders = Vec::with_capacity(s.recorders.len());
    for r in &s.recorders {
        recorders.push(recorder_state(r)?);
    }
    let mut envelopes = Vec::with_capacity(s.envelopes.len());
    for e in &s.envelopes {
        envelopes.push(envelope_state(e)?);
    }
    Ok(StateValue::obj(vec![
        ("rayleigh", rayleigh_state(&s.rayleigh)),
        ("rayleighK0", trip_option_state(s.rayleigh_k0.as_ref())),
        ("rayleighKc", trip_option_state(s.rayleigh_kc.as_ref())),
        ("trbdf2", trbdf2_state(&s.trbdf2)),
        (
            "arcLengthPrevDu",
            arc_length_prev_du_state(&s.arc_length_prev_du),
        ),
        ("recorders", StateValue::Arr(recorders)),
        ("envelopes", StateValue::Arr(envelopes)),
    ]))
}

fn session_to_state(s: &Session) -> Result<StateValue, FeaError> {
    check_serializable(s)?;
    let mut nodes = Vec::new();
    for tag in s.domain.node_order() {
        nodes.push(node_state(s.domain.node(tag)?));
    }
    let mut elements = Vec::new();
    for el in s.domain.elements.values() {
        elements.push(el.snapshot()?);
    }
    let diaphragms: Vec<StateValue> = s.domain.diaphragms.iter().map(diaphragm_state).collect();
    let equal_dofs: Vec<StateValue> = s.domain.equal_dofs.iter().map(equal_dof_state).collect();
    let rigid_links: Vec<StateValue> = s.domain.rigid_links.iter().map(rigid_link_state).collect();
    let mut imposed_motions = Vec::with_capacity(s.imposed_motions.len());
    for m in &s.imposed_motions {
        imposed_motions.push(imposed_motion_state(m)?);
    }
    let mut patterns = Vec::new();
    for p in &s.patterns {
        patterns.push(pattern_state(p)?);
    }
    let mut recorders = Vec::with_capacity(s.recorders.len());
    for r in &s.recorders {
        recorders.push(recorder_state(r)?);
    }
    let mut envelopes = Vec::with_capacity(s.envelopes.len());
    for e in &s.envelopes {
        envelopes.push(envelope_state(e)?);
    }
    let stamp = i64::try_from(s.domain.stamp).map_err(|_| {
        FeaError::bad_args(format!(
            "snapshot: stamp {} does not fit in i64",
            s.domain.stamp
        ))
    })?;
    Ok(StateValue::obj(vec![
        ("version", StateValue::int(MODEL_JSON_VERSION as i64)),
        ("ndm", StateValue::uint(s.domain.ndm)),
        ("ndf", StateValue::uint(s.domain.ndf)),
        ("time", StateValue::num(s.time)),
        ("nextElemTag", StateValue::int(s.next_elem_tag as i64)),
        ("stamp", StateValue::int(stamp)),
        ("nodes", StateValue::Arr(nodes)),
        ("elements", StateValue::Arr(elements)),
        ("diaphragms", StateValue::Arr(diaphragms)),
        ("equalDofs", StateValue::Arr(equal_dofs)),
        ("rigidLinks", StateValue::Arr(rigid_links)),
        ("imposedMotions", StateValue::Arr(imposed_motions)),
        ("patterns", StateValue::Arr(patterns)),
        ("rayleigh", rayleigh_state(&s.rayleigh)),
        ("rayleighK0", trip_option_state(s.rayleigh_k0.as_ref())),
        ("rayleighKc", trip_option_state(s.rayleigh_kc.as_ref())),
        ("trbdf2", trbdf2_state(&s.trbdf2)),
        (
            "arcLengthPrevDu",
            arc_length_prev_du_state(&s.arc_length_prev_du),
        ),
        ("recorders", StateValue::Arr(recorders)),
        ("envelopes", StateValue::Arr(envelopes)),
    ]))
}

fn session_to_records(s: &Session) -> Result<(SnapshotHeader, Vec<SnapshotRecord>), FeaError> {
    check_serializable(s)?;
    let mut records = Vec::new();
    for tag in s.domain.node_order() {
        let node = s.domain.node(tag)?;
        records.push(SnapshotRecord {
            type_name: "Node".to_string(),
            tag,
            state: node_state(node),
        });
    }
    for (&tag, el) in &s.domain.elements {
        records.push(SnapshotRecord {
            type_name: el.type_name().to_string(),
            tag,
            state: el.snapshot()?,
        });
    }
    for (i, d) in s.domain.diaphragms.iter().enumerate() {
        records.push(SnapshotRecord {
            type_name: "Diaphragm".to_string(),
            tag: i as Tag,
            state: diaphragm_state(d),
        });
    }
    for (i, e) in s.domain.equal_dofs.iter().enumerate() {
        records.push(SnapshotRecord {
            type_name: "EqualDof".to_string(),
            tag: i as Tag,
            state: equal_dof_state(e),
        });
    }
    for (i, r) in s.domain.rigid_links.iter().enumerate() {
        records.push(SnapshotRecord {
            type_name: "RigidLink".to_string(),
            tag: i as Tag,
            state: rigid_link_state(r),
        });
    }
    for (i, m) in s.imposed_motions.iter().enumerate() {
        records.push(SnapshotRecord {
            type_name: "ImposedMotion".to_string(),
            tag: i as Tag,
            state: imposed_motion_state(m)?,
        });
    }
    for (i, p) in s.patterns.iter().enumerate() {
        records.push(SnapshotRecord {
            type_name: "PlainPattern".to_string(),
            tag: i as Tag,
            state: pattern_state(p)?,
        });
    }
    records.push(SnapshotRecord {
        type_name: "Session".to_string(),
        tag: 0,
        state: session_extras_state(s)?,
    });
    let header = SnapshotHeader {
        version: feajs_io::SNAPSHOT_VERSION,
        ndm: u32::try_from(s.domain.ndm).map_err(|_| FeaError::bad_args("ndm out of u32"))?,
        ndf: u32::try_from(s.domain.ndf).map_err(|_| FeaError::bad_args("ndf out of u32"))?,
        time: s.time,
        next_elem_tag: s.next_elem_tag,
        stamp: s.domain.stamp,
    };
    Ok((header, records))
}

// ---------------------------------------------------------------------------
// StateValue / 记录 → Session
// ---------------------------------------------------------------------------

struct SessionParts<'a> {
    node_states: Vec<(Tag, &'a StateValue)>,
    element_states: Vec<(&'a str, Tag, &'a StateValue)>,
    diaphragm_states: Vec<(Tag, &'a StateValue)>,
    /// `equalDofs`（M7-09）：旧快照缺失按空列表兼容。
    equal_dof_states: Vec<(Tag, &'a StateValue)>,
    /// `rigidLinks`（M7-09）：旧快照缺失按空列表兼容。
    rigid_link_states: Vec<(Tag, &'a StateValue)>,
    /// `imposedMotions`（M7-10）：旧快照缺失按空列表兼容。
    imposed_motion_states: Vec<(Tag, &'a StateValue)>,
    pattern_states: Vec<(Tag, &'a StateValue)>,
}

/// `Session` 附加状态（JSON 顶层与二进制 `Session` 记录；`arcLengthPrevDu` 可缺省）。
struct SessionExtras<'a> {
    rayleigh: &'a StateValue,
    rayleigh_k0: &'a StateValue,
    rayleigh_kc: &'a StateValue,
    trbdf2: &'a StateValue,
    arc_length_prev_du: Option<&'a StateValue>,
    /// `recorders`（M7-07）：旧快照缺失按空列表兼容。
    recorders: Option<&'a StateValue>,
    /// `envelopes`（M7-07）：旧快照缺失按空列表兼容。
    envelopes: Option<&'a StateValue>,
}

fn session_extras_from_object<'a>(
    v: &'a StateValue,
    what: &str,
) -> Result<SessionExtras<'a>, FeaError> {
    v.as_obj(what)?;
    v.check_known_keys(
        what,
        &[
            "rayleigh",
            "rayleighK0",
            "rayleighKc",
            "trbdf2",
            "arcLengthPrevDu",
            "recorders",
            "envelopes",
        ],
    )?;
    Ok(SessionExtras {
        rayleigh: v.req("rayleigh")?,
        rayleigh_k0: v.req("rayleighK0")?,
        rayleigh_kc: v.req("rayleighKc")?,
        trbdf2: v.req("trbdf2")?,
        arc_length_prev_du: v.get("arcLengthPrevDu"),
        recorders: v.get("recorders"),
        envelopes: v.get("envelopes"),
    })
}

fn assemble_session(
    ndm: usize,
    ndf: usize,
    time: f64,
    next_elem_tag: Tag,
    stamp: u64,
    mut parts: SessionParts<'_>,
    extras: SessionExtras<'_>,
) -> Result<Session, FeaError> {
    if !time.is_finite() {
        return Err(FeaError::NonFinite(format!(
            "snapshot: time = {time} must be finite"
        )));
    }
    let mut session = Session::new(ndm, ndf)?;

    parts.node_states.sort_by_key(|(tag, _)| *tag);
    for (i, (tag, sv)) in parts.node_states.iter().enumerate() {
        if i > 0 && parts.node_states[i - 1].0 == *tag {
            return Err(FeaError::bad_args(format!(
                "snapshot: duplicate node tag {tag}"
            )));
        }
        let node = node_from_state(sv, ndm, ndf)
            .map_err(|e| add_ctx(e, &format!("nodes[{i}] (tag {tag})")))?;
        if node.tag != *tag {
            return Err(FeaError::bad_args(format!(
                "snapshot: node record tag {tag} does not match payload tag {}",
                node.tag
            )));
        }
        session.domain.nodes.insert(*tag, node);
    }

    parts.element_states.sort_by_key(|(_, tag, _)| *tag);
    for (i, (name, tag, sv)) in parts.element_states.iter().enumerate() {
        if i > 0 && parts.element_states[i - 1].1 == *tag {
            return Err(FeaError::bad_args(format!(
                "snapshot: duplicate element tag {tag}"
            )));
        }
        let payload_type = sv.req_str("type")?;
        if payload_type != *name {
            return Err(FeaError::bad_args(format!(
                "snapshot: element record type_name {name:?} (tag {tag}) does not match payload type {payload_type:?}"
            )));
        }
        let el = element_from_state_impl(sv, ndm, ndf, Some(&session.domain.nodes))
            .map_err(|e| restore_ctx(e, &format!("elements[{i}] (type {name} tag {tag})")))?;
        if el.tag() != *tag {
            return Err(FeaError::bad_args(format!(
                "snapshot: element record tag {tag} does not match element tag {}",
                el.tag()
            )));
        }
        for nt in el.node_tags() {
            if !session.domain.nodes.contains_key(&nt) {
                return Err(FeaError::bad_args(format!(
                    "elements[{i}] (type {name} tag {tag}): node {nt} not found"
                )));
            }
        }
        session.domain.elements.insert(*tag, el);
    }

    parts.diaphragm_states.sort_by_key(|(tag, _)| *tag);
    for (i, (tag, sv)) in parts.diaphragm_states.iter().enumerate() {
        if *tag != i as Tag {
            return Err(FeaError::bad_args(format!(
                "snapshot: diaphragm record tag {tag} must equal its index {i}"
            )));
        }
        sv.as_obj("diaphragm")?;
        sv.check_known_keys(&format!("diaphragms[{i}]"), &["axis", "master", "slaves"])?;
        let axis = sv.req_usize("axis")?;
        let master = sv.req_i32("master")?;
        let slaves = sv.req_tag_vec("slaves")?;
        session
            .domain
            .add_diaphragm(axis, master, &slaves)
            .map_err(|e| restore_ctx(e, &format!("diaphragms[{i}]")))?;
    }

    // equalDOF（M7-09）：逐条走创建校验（节点存在 / 自约束 / dof 范围与重复 / 冲突 → badArgs）
    parts.equal_dof_states.sort_by_key(|(tag, _)| *tag);
    for (i, (tag, sv)) in parts.equal_dof_states.iter().enumerate() {
        if *tag != i as Tag {
            return Err(FeaError::bad_args(format!(
                "snapshot: equalDof record tag {tag} must equal its index {i}"
            )));
        }
        let what = format!("equalDofs[{i}]");
        let (master, slave, dofs, method) = equal_dof_from_state(sv, &what)?;
        session
            .domain
            .add_equal_dof_with(master, slave, &dofs, method)
            .map_err(|e| restore_ctx(e, &what))?;
    }

    // rigidLink（M7-09）：逐条走创建校验（未知 type / beam 的 ndf 要求 / 冲突 → badArgs）
    parts.rigid_link_states.sort_by_key(|(tag, _)| *tag);
    for (i, (tag, sv)) in parts.rigid_link_states.iter().enumerate() {
        if *tag != i as Tag {
            return Err(FeaError::bad_args(format!(
                "snapshot: rigidLink record tag {tag} must equal its index {i}"
            )));
        }
        let what = format!("rigidLinks[{i}]");
        let (kind, master, slave, method) = rigid_link_from_state(sv, &what)?;
        session
            .domain
            .add_rigid_link_with(kind, master, slave, method)
            .map_err(|e| restore_ctx(e, &what))?;
    }

    // imposedMotion（M7-10）：逐条走创建校验（节点存在 / dof 范围 / 重复 / 与约束冲突 → badArgs；
    // 模型有主从约束 → unimplemented）；不改写已恢复的节点位移（快照逐字节往返）
    parts.imposed_motion_states.sort_by_key(|(tag, _)| *tag);
    for (i, (tag, sv)) in parts.imposed_motion_states.iter().enumerate() {
        if *tag != i as Tag {
            return Err(FeaError::bad_args(format!(
                "snapshot: imposedMotion record tag {tag} must equal its index {i}"
            )));
        }
        let what = format!("imposedMotions[{i}]");
        let (node, dof, series) = imposed_motion_from_state(sv, &what)?;
        session
            .restore_imposed_motion(node, dof, series)
            .map_err(|e| restore_ctx(e, &what))?;
    }

    parts.pattern_states.sort_by_key(|(tag, _)| *tag);
    for (i, (tag, sv)) in parts.pattern_states.iter().enumerate() {
        if *tag != i as Tag {
            return Err(FeaError::bad_args(format!(
                "snapshot: pattern record tag {tag} must equal its index {i}"
            )));
        }
        let pat = pattern_from_state(sv, ndf).map_err(|e| add_ctx(e, &format!("patterns[{i}]")))?;
        for l in &pat.loads {
            if !session.domain.nodes.contains_key(&l.node) {
                return Err(FeaError::NotFound {
                    kind: "node",
                    tag: l.node,
                });
            }
        }
        session.patterns.push(pat);
    }

    let ndof = session.domain.num_dof();
    let nfree: usize = session
        .domain
        .nodes
        .values()
        .map(|n| n.fixed.iter().filter(|&&f| !f).count())
        .sum();
    session.rayleigh = rayleigh_from_state(extras.rayleigh).map_err(|e| add_ctx(e, "rayleigh"))?;
    session.rayleigh_k0 = trip_option_from_state(extras.rayleigh_k0, "rayleighK0", ndof)?;
    session.rayleigh_kc = trip_option_from_state(extras.rayleigh_kc, "rayleighKc", ndof)?;
    session.trbdf2 = trbdf2_from_state(extras.trbdf2, ndof)?;
    session.arc_length_prev_du = arc_length_prev_du_from_state(extras.arc_length_prev_du, nfree)?;

    // 记录器 / 包络记录器（M7-07）：旧快照缺字段按空列表；规格复用创建校验（错误统一 badArgs）
    let recorder_states: Vec<&StateValue> = match extras.recorders {
        Some(v) => v.as_arr("recorders")?.iter().collect(),
        None => Vec::new(),
    };
    for (i, rv) in recorder_states.iter().enumerate() {
        let rec = recorder_from_state(rv, &session, &format!("recorders[{i}]"))?;
        session.recorders.push(rec);
    }
    let envelope_states: Vec<&StateValue> = match extras.envelopes {
        Some(v) => v.as_arr("envelopes")?.iter().collect(),
        None => Vec::new(),
    };
    for (i, ev) in envelope_states.iter().enumerate() {
        session.envelopes.push(envelope_from_state(
            ev,
            &session,
            &format!("envelopes[{i}]"),
        )?);
    }

    session.time = time;
    session.next_elem_tag = next_elem_tag;
    session.domain.stamp = stamp;
    Ok(session)
}

fn session_from_state(v: &StateValue) -> Result<Session, FeaError> {
    v.as_obj("model")?;
    v.check_known_keys(
        "model snapshot",
        &[
            "version",
            "ndm",
            "ndf",
            "time",
            "nextElemTag",
            "stamp",
            "nodes",
            "elements",
            "diaphragms",
            "equalDofs",
            "rigidLinks",
            "imposedMotions",
            "patterns",
            "rayleigh",
            "rayleighK0",
            "rayleighKc",
            "trbdf2",
            "arcLengthPrevDu",
            "recorders",
            "envelopes",
        ],
    )?;
    let version = v.req_i64("version")?;
    if version != MODEL_JSON_VERSION as i64 {
        return Err(FeaError::bad_args(format!(
            "unsupported model JSON version {version} (supported: {MODEL_JSON_VERSION})"
        )));
    }
    let ndm = v.req_usize("ndm")?;
    let ndf = v.req_usize("ndf")?;
    let time = v.req_f64("time")?;
    let next_elem_tag = v.req_i32("nextElemTag")?;
    let stamp_i = v.req("stamp")?.to_i64("stamp")?;
    if stamp_i < 0 {
        return Err(FeaError::bad_args(format!(
            "snapshot: stamp must be >= 0, got {stamp_i}"
        )));
    }
    let stamp = stamp_i as u64;

    let mut node_states = Vec::new();
    for (i, nv) in v.req_arr("nodes")?.iter().enumerate() {
        let tag = nv
            .req_i32("tag")
            .map_err(|e| add_ctx(e, &format!("nodes[{i}]")))?;
        node_states.push((tag, nv));
    }
    let mut element_states = Vec::new();
    for (i, ev) in v.req_arr("elements")?.iter().enumerate() {
        let ty = ev
            .req_str("type")
            .map_err(|e| add_ctx(e, &format!("elements[{i}]")))?;
        let tag = ev
            .req_i32("tag")
            .map_err(|e| add_ctx(e, &format!("elements[{i}]")))?;
        element_states.push((ty, tag, ev));
    }
    let mut diaphragm_states = Vec::new();
    for (i, dv) in v.req_arr("diaphragms")?.iter().enumerate() {
        diaphragm_states.push((i as Tag, dv));
    }
    // M7-09：旧快照（无 equalDofs / rigidLinks 字段）按空列表兼容；字段存在时须为数组
    let mut equal_dof_states = Vec::new();
    if let Some(ev) = v.get("equalDofs") {
        for (i, dv) in ev
            .as_arr("equalDofs")
            .map_err(|e| add_ctx(e, "model snapshot"))?
            .iter()
            .enumerate()
        {
            equal_dof_states.push((i as Tag, dv));
        }
    }
    let mut rigid_link_states = Vec::new();
    if let Some(rv) = v.get("rigidLinks") {
        for (i, dv) in rv
            .as_arr("rigidLinks")
            .map_err(|e| add_ctx(e, "model snapshot"))?
            .iter()
            .enumerate()
        {
            rigid_link_states.push((i as Tag, dv));
        }
    }
    // M7-10：旧快照（无 imposedMotions 字段）按空列表兼容；字段存在时须为数组
    let mut imposed_motion_states = Vec::new();
    if let Some(mv) = v.get("imposedMotions") {
        for (i, dv) in mv
            .as_arr("imposedMotions")
            .map_err(|e| add_ctx(e, "model snapshot"))?
            .iter()
            .enumerate()
        {
            imposed_motion_states.push((i as Tag, dv));
        }
    }
    let mut pattern_states = Vec::new();
    for (i, pv) in v.req_arr("patterns")?.iter().enumerate() {
        pattern_states.push((i as Tag, pv));
    }
    let extras = SessionExtras {
        rayleigh: v.req("rayleigh")?,
        rayleigh_k0: v.req("rayleighK0")?,
        rayleigh_kc: v.req("rayleighKc")?,
        trbdf2: v.req("trbdf2")?,
        arc_length_prev_du: v.get("arcLengthPrevDu"),
        recorders: v.get("recorders"),
        envelopes: v.get("envelopes"),
    };
    assemble_session(
        ndm,
        ndf,
        time,
        next_elem_tag,
        stamp,
        SessionParts {
            node_states,
            element_states,
            diaphragm_states,
            equal_dof_states,
            rigid_link_states,
            imposed_motion_states,
            pattern_states,
        },
        extras,
    )
}

fn session_from_records(
    header: &SnapshotHeader,
    records: &[SnapshotRecord],
) -> Result<Session, FeaError> {
    let ndm = header.ndm as usize;
    let ndf = header.ndf as usize;
    let mut node_states = Vec::new();
    let mut element_states = Vec::new();
    let mut diaphragm_states = Vec::new();
    let mut equal_dof_states = Vec::new();
    let mut rigid_link_states = Vec::new();
    let mut imposed_motion_states = Vec::new();
    let mut pattern_states = Vec::new();
    let mut extras: Option<&StateValue> = None;
    for rec in records {
        match rec.type_name.as_str() {
            "Node" => node_states.push((rec.tag, &rec.state)),
            "Diaphragm" => diaphragm_states.push((rec.tag, &rec.state)),
            "EqualDof" => equal_dof_states.push((rec.tag, &rec.state)),
            "RigidLink" => rigid_link_states.push((rec.tag, &rec.state)),
            "ImposedMotion" => imposed_motion_states.push((rec.tag, &rec.state)),
            "PlainPattern" => pattern_states.push((rec.tag, &rec.state)),
            "Session" => {
                if extras.is_some() {
                    return Err(FeaError::bad_args(
                        "binary snapshot: duplicate Session record",
                    ));
                }
                if rec.tag != 0 {
                    return Err(FeaError::bad_args(format!(
                        "binary snapshot: Session record tag must be 0, got {}",
                        rec.tag
                    )));
                }
                extras = Some(&rec.state);
            }
            name if ELEMENT_TYPE_NAMES.contains(&name) => {
                element_states.push((name, rec.tag, &rec.state))
            }
            other => {
                return Err(FeaError::bad_args(format!(
                    "unknown type_name {other:?} in binary snapshot record (tag {}) \
                     (supported: Node, {}, Diaphragm, EqualDof, RigidLink, ImposedMotion, PlainPattern, Session)",
                    rec.tag,
                    ELEMENT_TYPE_NAMES.join(", ")
                )))
            }
        }
    }
    let extras = extras.ok_or_else(|| {
        FeaError::bad_args("binary snapshot: missing Session record (rayleigh/trbdf2 state)")
    })?;
    let extras = session_extras_from_object(extras, "binary Session record")?;
    assemble_session(
        ndm,
        ndf,
        header.time,
        header.next_elem_tag,
        header.stamp,
        SessionParts {
            node_states,
            element_states,
            diaphragm_states,
            equal_dof_states,
            rigid_link_states,
            imposed_motion_states,
            pattern_states,
        },
        extras,
    )
}

// ---------------------------------------------------------------------------
// Session 公开 API
// ---------------------------------------------------------------------------

impl Session {
    /// 模型状态树（JSON schema 的 `StateValue` 形式）。
    pub fn to_json_value(&self) -> Result<StateValue, FeaError> {
        session_to_state(self)
    }

    /// 可读、可 diff 的模型 JSON 字符串（`version = 1`；节点/单元按 tag 排序）。
    pub fn to_json_string(&self) -> Result<String, FeaError> {
        to_json_pretty(&self.to_json_value()?)
    }

    /// 由 JSON 字符串重建完整模型与状态（committed + trial）。
    pub fn from_json_str(json: &str) -> Result<Session, FeaError> {
        let value = parse_json(json)?;
        Self::from_json_value(&value)
    }

    /// 由状态树重建完整模型与状态。
    pub fn from_json_value(value: &StateValue) -> Result<Session, FeaError> {
        session_from_state(value)
    }

    /// 二进制快照（见 [`feajs_io::snapshot`]；魔数 `FEAJSNAP`、版本 1、FNV-1a-32 校验）。
    pub fn to_binary(&self) -> Result<Vec<u8>, FeaError> {
        let (header, records) = session_to_records(self)?;
        encode_snapshot(&header, &records)
    }

    /// 由二进制快照重建完整模型与状态；截断/坏魔数/坏版本/坏校验/未知 `type_name` → 明确 `FeaError`。
    pub fn from_binary(bytes: &[u8]) -> Result<Session, FeaError> {
        let (header, records) = decode_snapshot(bytes)?;
        session_from_records(&header, &records)
    }

    /// 把二进制快照写入文件（原生 Rust 便捷方法；浏览器侧用 bytes API）。
    pub fn save_binary<P: AsRef<FsPath>>(&self, path: P) -> Result<(), FeaError> {
        let bytes = self.to_binary()?;
        std::fs::write(path.as_ref(), bytes)
            .map_err(|e| FeaError::Io(format!("save_binary: {}: {e}", path.as_ref().display())))
    }

    /// 从文件读取二进制快照并重建模型（原生 Rust 便捷方法）。
    pub fn load_binary<P: AsRef<FsPath>>(path: P) -> Result<Session, FeaError> {
        let bytes = std::fs::read(path.as_ref())
            .map_err(|e| FeaError::Io(format!("load_binary: {}: {e}", path.as_ref().display())))?;
        Session::from_binary(&bytes)
    }
}
