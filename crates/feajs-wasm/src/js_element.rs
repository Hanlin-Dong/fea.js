// SPDX-License-Identifier: MIT OR Apache-2.0
//! WASM 插件单元适配（M6-03）：`registerPluginElement(kind, factory)` 与实现
//! `feajs_core::Element` 的 [`JsElement`]。
//!
//! ## 协议（bridge）
//!
//! `loadWasmPlugin`（facade）在加载 element 类 `.wasm` 插件后调用
//! `wasm.registerPluginElement(kind, factory)`；`factory(spec) -> bridge` 返回一个 JS 对象：
//!
//! - `stiffness(coords: Float64Array(4)) -> Float64Array(16)`（必需；`coords =
//!   [x1, y1, x2, y2]`，返回值行主序 4×4 全局切线刚度）；
//! - `force(coords: Float64Array(4), disp: Float64Array(4)) -> Float64Array(4)`（必需；
//!   `disp = [u1x, u1y, u2x, u2y]`，返回值全局抗力 `[f1x, f1y, f2x, f2y]`）；
//! - `update(coords, disp)` / `commit()` / `revert()` / `revertToStart()` / `clone()`（可选）。
//!
//! `spec` 是 JS 侧 `m.addElement({ kind, nodes: [Node, Node], ... })` 传入的规格对象；
//! Rust 解析 `kind` / `nodes`（两个节点句柄）/ `ka` / `kt`（有限数）后，在**不持有 RefCell 借用**
//! 时调用 `factory(spec)`，把 bridge 对象与 spec 存入线程局部表。factory 返回非对象 / 缺少
//! 必需方法 `stiffness` / `force` → `FeaError("badArgs")`（前置校验，在 `addElement` 时报错）。
//!
//! ## Send 安全
//!
//! `Element: Send` 而 `JsValue` 不是 `Send`：`JsElement` 只存 `kind: &'static str`（一个 kind
//! 字符串只泄漏一次，缓存在线程局部表）、`tag` / `i` / `j` / `id: u32`（全部天然 `Send`），
//! 实际 JS 对象放在线程局部 `BRIDGES: RefCell<HashMap<u32, Bridge>>`（wasm 单线程下等价句柄）。
//! `Drop` 移除表项。
//!
//! `clone_box` 协议：优先调用 bridge 可选 `clone()` 并把返回对象（须为非 null/非数组对象且带
//! `stiffness`/`force`）登记为新 bridge id（保留同一 spec）；bridge 无 `clone`、抛异常或返回
//! 非法值时回退「用保存的 spec 重新调用注册 factory」；两者均失败视为 ABI 契约违约 panic。
//!
//! ## 错误映射
//!
//! bridge 方法抛出的 JS 异常若带 `code === "badArgs"` / `"nonFinite"` → 映射为对应
//! `FeaError`（保留消息前缀）；其他 → `FeaError::Other`。返回值长度不符 → `FeaError::Other`；
//! 返回非有限数值 → `FeaError::NonFinite`。JS 层不是安全边界（文档写明）。

use std::cell::{Cell, RefCell};
use std::collections::HashMap;

use feajs_core::{ElemCtx, Element, FeaError, Matrix, Tag, Vector};
use wasm_bindgen::prelude::*;
use wasm_bindgen::JsCast;

use crate::convert::to_js_err;

/// 内置单元 kind（不可被插件单元覆盖；与 facade `addElement` 分派列表一致）。
const RESERVED_KINDS: [&str; 14] = [
    "Truss",
    "ElasticBeamColumn2D",
    "ElasticBeamColumn3D",
    "FourNodeQuad",
    "Tri31",
    "SSPquad",
    "Brick",
    "SSPbrick",
    "ShellMITC4",
    "ZeroLengthSection",
    "DispBeamColumn2D",
    "ForceBeamColumn2D",
    "TwoNodeLink",
    "CorotationalBeam2D",
];

struct Bridge {
    /// 插件侧 bridge 对象（`stiffness` / `force` / 可选方法）。
    bridge: JsValue,
    /// `m.addElement(spec)` 的原始规格对象（`clone_box` 重新调用 factory 时复用）。
    spec: JsValue,
}

thread_local! {
    /// 已注册的插件单元工厂（kind → JS 函数 `(spec) => bridge`）。
    static FACTORIES: RefCell<HashMap<String, JsValue>> = RefCell::new(HashMap::new());
    /// 活跃的 bridge 表（句柄 id → bridge + spec）。
    static BRIDGES: RefCell<HashMap<u32, Bridge>> = RefCell::new(HashMap::new());
    /// 下一个 bridge id（从 1 开始；0 保留）。
    static NEXT_ID: Cell<u32> = const { Cell::new(1) };
    /// kind 字符串驻留（`Element::type_name() -> &'static str`；每 kind 只泄漏一次）。
    static KIND_STRS: RefCell<HashMap<String, &'static str>> = RefCell::new(HashMap::new());
}

/// 是否已注册某 kind 的插件单元。
pub fn has_plugin_element(kind: &str) -> bool {
    FACTORIES.with(|m| m.borrow().contains_key(kind))
}

fn static_kind(kind: &str) -> &'static str {
    KIND_STRS.with(|m| {
        if let Some(s) = m.borrow().get(kind) {
            return *s;
        }
        let leaked: &'static str = Box::leak(kind.to_string().into_boxed_str());
        m.borrow_mut().insert(kind.to_string(), leaked);
        leaked
    })
}

fn next_id() -> u32 {
    NEXT_ID.with(|c| {
        let mut v = c.get();
        if v == 0 {
            v = 1;
        }
        let id = v;
        c.set(v.wrapping_add(1));
        id
    })
}

/// 注册插件单元工厂。`kind` 非空、不得与内置单元或其他已注册插件单元重名；
/// `factory` 必须是函数（否则 `badArgs`）。
pub fn register(kind: &str, factory: JsValue) -> Result<(), FeaError> {
    if kind.trim().is_empty() {
        return Err(FeaError::bad_args(
            "registerPluginElement: kind must be a non-empty string",
        ));
    }
    if !factory.is_function() {
        return Err(FeaError::bad_args(format!(
            "registerPluginElement({kind:?}): factory must be a function (spec) => bridge"
        )));
    }
    if RESERVED_KINDS.contains(&kind) {
        return Err(FeaError::bad_args(format!(
            "registerPluginElement: kind {kind:?} conflicts with a built-in element"
        )));
    }
    if has_plugin_element(kind) {
        return Err(FeaError::bad_args(format!(
            "registerPluginElement: kind {kind:?} is already registered"
        )));
    }
    FACTORIES.with(|m| {
        m.borrow_mut().insert(kind.to_string(), factory);
    });
    Ok(())
}

/// wasm 导出：`fea` 内部由 `loadWasmPlugin` 调用（`registerPluginElement(kind, factory)`）。
#[wasm_bindgen(js_name = "registerPluginElement")]
pub fn register_plugin_element(kind: &str, factory: JsValue) -> Result<(), JsValue> {
    register(kind, factory).map_err(to_js_err)
}

/// wasm 导出：`__feajsHasPluginElement(kind)`（facade `addElement` 分派用）。
#[wasm_bindgen(js_name = "__feajsHasPluginElement")]
pub fn has_plugin_element_js(kind: &str) -> bool {
    has_plugin_element(kind)
}

fn js_error_message(err: &JsValue) -> String {
    if let Some(e) = err.dyn_ref::<js_sys::Error>() {
        String::from(e.message())
    } else if let Some(s) = err.as_string() {
        s
    } else {
        format!("{err:?}")
    }
}

fn js_error_code(err: &JsValue) -> Option<String> {
    js_sys::Reflect::get(err, &JsValue::from_str("code"))
        .ok()
        .and_then(|v| v.as_string())
}

fn map_js_error(kind: &str, method: &str, err: &JsValue) -> FeaError {
    let msg = format!(
        "plugin element {kind:?}: {method} failed: {}",
        js_error_message(err)
    );
    match js_error_code(err).as_deref() {
        Some("badArgs") => FeaError::BadArgs(msg),
        Some("nonFinite") => FeaError::NonFinite(msg),
        _ => FeaError::Other(msg),
    }
}

fn get_function(obj: &JsValue, name: &str) -> Option<js_sys::Function> {
    let v = js_sys::Reflect::get(obj, &JsValue::from_str(name)).ok()?;
    v.dyn_ref::<js_sys::Function>().cloned()
}

/// 插件单元句柄（`Element: Send`：仅存 kind 静态串 + 整数 tag/id；JS 对象在线程局部表）。
pub struct JsElement {
    kind: &'static str,
    tag: Tag,
    i: Tag,
    j: Tag,
    id: u32,
}

impl JsElement {
    /// 由已解析的规格创建：调用注册的 `factory(spec) -> bridge`，登记 bridge 并返回
    /// 绑定 `tag` / 节点 / kind 的 `JsElement`（尚未加入 `Session`）。
    pub fn create(kind: &str, tag: Tag, i: Tag, j: Tag, spec: &JsValue) -> Result<Self, FeaError> {
        let factory = FACTORIES
            .with(|m| m.borrow().get(kind).cloned())
            .ok_or_else(|| {
                FeaError::bad_args(format!(
                    "unknown plugin element kind {kind:?} (load the plugin with loadWasmPlugin first)"
                ))
            })?;
        let Some(func) = factory.dyn_ref::<js_sys::Function>() else {
            return Err(FeaError::Other(format!(
                "plugin element {kind:?}: registered factory is not a function"
            )));
        };
        let bridge = func
            .call1(&JsValue::UNDEFINED, spec)
            .map_err(|e| map_js_error(kind, "factory", &e))?;
        if bridge.is_null() || !bridge.is_object() || js_sys::Array::is_array(&bridge) {
            return Err(FeaError::bad_args(format!(
                "plugin element {kind:?}: factory must return a bridge object"
            )));
        }
        if get_function(&bridge, "stiffness").is_none() || get_function(&bridge, "force").is_none()
        {
            return Err(FeaError::bad_args(format!(
                "plugin element {kind:?}: bridge must provide stiffness(coords) and force(coords, disp)"
            )));
        }
        Ok(Self::from_bridge(kind, tag, i, j, bridge, spec.clone()))
    }

    /// 登记一个已校验的 bridge 对象（新 id）并构造 `JsElement`。
    fn from_bridge(kind: &str, tag: Tag, i: Tag, j: Tag, bridge: JsValue, spec: JsValue) -> Self {
        let id = next_id();
        BRIDGES.with(|m| {
            m.borrow_mut().insert(id, Bridge { bridge, spec });
        });
        Self {
            kind: static_kind(kind),
            tag,
            i,
            j,
            id,
        }
    }

    fn bridge(&self) -> Result<JsValue, FeaError> {
        BRIDGES
            .try_with(|m| m.borrow().get(&self.id).map(|b| b.bridge.clone()))
            .ok()
            .flatten()
            .ok_or_else(|| {
                FeaError::Other(format!(
                    "plugin element {:?}: bridge handle {} is no longer valid",
                    self.kind, self.id
                ))
            })
    }

    fn call1(&self, method: &str, a0: &JsValue) -> Result<JsValue, FeaError> {
        let bridge = self.bridge()?;
        let f = get_function(&bridge, method).ok_or_else(|| {
            FeaError::Other(format!(
                "plugin element {:?}: bridge method {method:?} is missing",
                self.kind
            ))
        })?;
        f.call1(&bridge, a0)
            .map_err(|e| map_js_error(self.kind, method, &e))
    }

    fn call2(&self, method: &str, a0: &JsValue, a1: &JsValue) -> Result<JsValue, FeaError> {
        let bridge = self.bridge()?;
        let f = get_function(&bridge, method).ok_or_else(|| {
            FeaError::Other(format!(
                "plugin element {:?}: bridge method {method:?} is missing",
                self.kind
            ))
        })?;
        f.call2(&bridge, a0, a1)
            .map_err(|e| map_js_error(self.kind, method, &e))
    }

    /// 可选方法：缺失 → `Ok(())`；存在则调用并传播异常。
    fn call_optional0(&self, method: &str) -> Result<(), FeaError> {
        let bridge = self.bridge()?;
        let Some(f) = get_function(&bridge, method) else {
            return Ok(());
        };
        f.call0(&bridge)
            .map(|_| ())
            .map_err(|e| map_js_error(self.kind, method, &e))
    }

    /// 可选两参方法（`update(coords, disp)`）：缺失 → `Ok(())`。
    fn call_optional2(&self, method: &str, a0: &JsValue, a1: &JsValue) -> Result<(), FeaError> {
        let bridge = self.bridge()?;
        let Some(f) = get_function(&bridge, method) else {
            return Ok(());
        };
        f.call2(&bridge, a0, a1)
            .map(|_| ())
            .map_err(|e| map_js_error(self.kind, method, &e))
    }
}

impl Drop for JsElement {
    fn drop(&mut self) {
        let _ = BRIDGES.try_with(|m| {
            m.borrow_mut().remove(&self.id);
        });
    }
}

/// 读取两节点坐标与 trial 位移（`ndm = ndf = 2`；`[x1, y1, x2, y2]` / `[u1x, u1y, u2x, u2y]`）。
fn node_coords_disp(ctx: &ElemCtx, i: Tag, j: Tag) -> Result<([f64; 4], [f64; 4]), FeaError> {
    let ni = ctx.nodes.get(&i).ok_or(FeaError::NotFound {
        kind: "node",
        tag: i,
    })?;
    let nj = ctx.nodes.get(&j).ok_or(FeaError::NotFound {
        kind: "node",
        tag: j,
    })?;
    if ni.coords.len() < 2 || nj.coords.len() < 2 {
        return Err(FeaError::bad_args(
            "plugin element: nodes must have 2 coordinates (ndm = 2)",
        ));
    }
    if ni.disp.len() < 2 || nj.disp.len() < 2 {
        return Err(FeaError::bad_args(
            "plugin element: nodes must have 2 dofs (ndf = 2)",
        ));
    }
    let coords = [ni.coords[0], ni.coords[1], nj.coords[0], nj.coords[1]];
    let disp = [ni.disp[0], ni.disp[1], nj.disp[0], nj.disp[1]];
    Ok((coords, disp))
}

/// 把 JS 返回值（`Float64Array` 或普通 number 数组）转成定长 `Vec<f64>`。
fn expect_f64_values(
    v: &JsValue,
    kind: &str,
    method: &str,
    n: usize,
) -> Result<Vec<f64>, FeaError> {
    let vals: Vec<f64> = if let Some(arr) = v.dyn_ref::<js_sys::Float64Array>() {
        arr.to_vec()
    } else if js_sys::Array::is_array(v) {
        let arr = js_sys::Array::from(v);
        let mut out = Vec::with_capacity(arr.length() as usize);
        for x in arr.iter() {
            let f = x.as_f64().ok_or_else(|| {
                FeaError::Other(format!(
                    "plugin element {kind:?}: {method} result must contain numbers"
                ))
            })?;
            out.push(f);
        }
        out
    } else {
        return Err(FeaError::Other(format!(
            "plugin element {kind:?}: {method} must return a Float64Array of length {n}"
        )));
    };
    if vals.len() != n {
        return Err(FeaError::Other(format!(
            "plugin element {kind:?}: {method} returned {} values (expected {n})",
            vals.len()
        )));
    }
    Ok(vals)
}

impl Element for JsElement {
    fn type_name(&self) -> &'static str {
        self.kind
    }

    fn tag(&self) -> Tag {
        self.tag
    }

    fn node_tags(&self) -> Vec<Tag> {
        vec![self.i, self.j]
    }

    fn num_dof(&self) -> usize {
        4
    }

    fn update(&mut self, ctx: &mut ElemCtx) -> Result<(), FeaError> {
        let (coords, disp) = node_coords_disp(ctx, self.i, self.j)?;
        let c: JsValue = js_sys::Float64Array::from(coords.as_slice()).into();
        let d: JsValue = js_sys::Float64Array::from(disp.as_slice()).into();
        self.call_optional2("update", &c, &d)
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        if out.rows() != 4 || out.cols() != 4 {
            return Err(FeaError::bad_args(format!(
                "plugin element {:?} {}: tangent_stiff expects a 4x4 matrix, got {}x{}",
                self.kind,
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        let (coords, _disp) = node_coords_disp(ctx, self.i, self.j)?;
        let c: JsValue = js_sys::Float64Array::from(coords.as_slice()).into();
        let res = self.call1("stiffness", &c)?;
        let vals = expect_f64_values(&res, self.kind, "stiffness", 16)?;
        if !vals.iter().all(|v| v.is_finite()) {
            return Err(FeaError::NonFinite(format!(
                "plugin element {:?} {}: stiffness returned non-finite values",
                self.kind, self.tag
            )));
        }
        for r in 0..4 {
            for c in 0..4 {
                out[r][c] = vals[r * 4 + c];
            }
        }
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        if out.len() != 4 {
            return Err(FeaError::bad_args(format!(
                "plugin element {:?} {}: resisting_force expects a vector of len 4, got {}",
                self.kind,
                self.tag,
                out.len()
            )));
        }
        let (coords, disp) = node_coords_disp(ctx, self.i, self.j)?;
        let c: JsValue = js_sys::Float64Array::from(coords.as_slice()).into();
        let d: JsValue = js_sys::Float64Array::from(disp.as_slice()).into();
        let res = self.call2("force", &c, &d)?;
        let vals = expect_f64_values(&res, self.kind, "force", 4)?;
        if !vals.iter().all(|v| v.is_finite()) {
            return Err(FeaError::NonFinite(format!(
                "plugin element {:?} {}: force returned non-finite values",
                self.kind, self.tag
            )));
        }
        for (k, v) in vals.iter().enumerate() {
            out[k] = *v;
        }
        Ok(())
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.call_optional0("commit")
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.call_optional0("revert")
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        self.call_optional0("revertToStart")
    }

    fn has_mass(&self) -> bool {
        false
    }

    fn clone_box(&self) -> Box<dyn Element> {
        let Some((bridge, spec)) = BRIDGES
            .try_with(|m| {
                m.borrow()
                    .get(&self.id)
                    .map(|b| (b.bridge.clone(), b.spec.clone()))
            })
            .ok()
            .flatten()
        else {
            panic!(
                "plugin element {:?}: bridge handle {} is no longer valid (clone_box)",
                self.kind, self.id
            );
        };
        // 1) 优先 bridge 可选 clone()：返回对象须为非 null/非数组对象且带必需方法；
        //    成功则登记为新 bridge id（状态由 bridge 自己复制）。
        if let Some(f) = get_function(&bridge, "clone") {
            if let Ok(cloned) = f.call0(&bridge) {
                if !cloned.is_null()
                    && cloned.is_object()
                    && !js_sys::Array::is_array(&cloned)
                    && get_function(&cloned, "stiffness").is_some()
                    && get_function(&cloned, "force").is_some()
                {
                    let el = Self::from_bridge(self.kind, self.tag, self.i, self.j, cloned, spec);
                    return Box::new(el);
                }
            }
        }
        // 2) 回退：重新调用注册的 factory（用保存的 spec）得到独立 bridge；失败视为 ABI 契约违约（panic）。
        match JsElement::create(self.kind, self.tag, self.i, self.j, &spec) {
            Ok(el) => Box::new(el),
            Err(e) => panic!("plugin element {:?}: clone_box failed: {e}", self.kind),
        }
    }
}
