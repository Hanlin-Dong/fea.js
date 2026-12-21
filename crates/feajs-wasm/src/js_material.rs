// SPDX-License-Identifier: MIT OR Apache-2.0
//! JS class 单轴材料适配（M6-01）：`fea.registerUniaxialMaterial(name, proto)` 与
//! 实现 `feajs_core::UniaxialMaterial` 的 [`JsUniaxialMaterial`]。
//!
//! ## 协议
//!
//! - 用户注册一个**原型对象** `proto`（普通对象或 `class` 的 `.prototype`），必须包含函数成员
//!   `setTrialStrain(strain, rate)` · `stress()` · `tangent()` · `commit()` · `revert()`；
//!   可选 `getStrain()` · `initialTangent()` · `revertToStart()` · `clone()`。
//! - 模型里使用材料规格 `{ kind: "<注册名>", ...参数 }`：创建材料时以 `Object.create(proto)`
//!   生成实例，并把规格对象上除 `kind` 外的自有可枚举属性浅拷贝到实例（**保留键 `__h` /
//!   `__proto__` 始终跳过**，防止覆盖 WASM 插件内部句柄（`Symbol` 属性）或污染原型；数组/对象按引用共享——
//!   需要深拷贝请实现 `clone()`）；所有方法以 `this = 实例` 调用，状态应存于实例自有属性
//!   （不要放在共享的 proto 上）。
//! - **Send 安全**：`UniaxialMaterial: Send` 而 `JsValue` 不是 `Send`。适配器本身只存
//!   `name: String` + `id: u32`（天然 `Send`），实际 JS 对象放在线程局部表
//!   `OBJECTS: RefCell<HashMap<u32, JsValue>>`；`Drop` 移除表项。wasm 单线程下即安全句柄。
//! - 方法映射：
//!   - `set_trial_strain(strain, rate)` → `obj.setTrialStrain(strain, rate)`（非有限应变/速率 →
//!     `nonFinite`；JS 抛异常 → `FeaError("other")`，消息含材料名与方法名）；
//!   - `strain()` → 有 `getStrain` 调用之，否则返回宿主记录的最近 trial 应变；
//!   - `stress()` / `tangent()` → `obj.stress()` / `obj.tangent()`（trait 方法不可失败：JS 抛异常或
//!     非数值返回 `NaN`，下游会以 `nonFinite`/不收敛报错）；
//!   - `initial_tangent()` → 有 `initialTangent` 调用之，否则 `tangent()`；
//!   - `commit_state()` → `obj.commit()` 并把宿主记录的 trial 应变写入 committed；
//!   - `revert_to_last_commit()` → `obj.revert()` 并恢复宿主记录的 committed 应变；
//!   - `revert_to_start()` → 有 `revertToStart` 调用之（异常传播），无该方法时不动 JS 对象状态，
//!     仅清零宿主记录应变（文档约定）；
//!   - `clone_box()` → 有 `clone` 调用之，返回对象须仍带必需方法；`clone` 抛异常或返回非法值时
//!     退化为浅拷贝（`Object.create` + 复制实例自有可枚举属性），不 panic；
//!   - `type_name()` → 固定 `"JsUniaxialMaterial"`。
//!
//! 注：JS 层不是安全边界；回调每次跨越 wasm↔JS 边界，性能敏感内层循环建议用 Rust 内置材料或
//! 后续原生/WASM 插件（M6-02）。

use std::cell::{Cell, RefCell};
use std::collections::HashMap;

use feajs_core::{FeaError, Registry, UniaxialMaterial};
use wasm_bindgen::prelude::*;
use wasm_bindgen::JsCast;

use crate::convert::to_js_err;

/// 必需方法（注册时校验）。
const REQUIRED_METHODS: [&str; 5] = ["setTrialStrain", "stress", "tangent", "commit", "revert"];

thread_local! {
    /// 已注册的 JS 材料原型（名称 → 原型对象；wasm 单线程）。
    static PROTOS: RefCell<HashMap<String, JsValue>> = RefCell::new(HashMap::new());
    /// 活跃的 JS 材料实例（句柄 id → 对象）。
    static OBJECTS: RefCell<HashMap<u32, JsValue>> = RefCell::new(HashMap::new());
    /// 下一个句柄 id（从 1 开始；0 保留）。
    static NEXT_ID: Cell<u32> = const { Cell::new(1) };
    /// 内置注册表缓存（线程局部，避免每次构造内置材料都重建注册表）。
    static BUILTIN: Registry = feajs_materials::builtin_registry();
}

/// 读取缓存的内置材料注册表（只读借用，闭包内不得再调用 `with_builtin_registry` 嵌套借同表——
/// 实际无嵌套：内置工厂只调用各材料构造函数）。
pub(crate) fn with_builtin_registry<R>(f: impl FnOnce(&Registry) -> R) -> R {
    BUILTIN.with(f)
}

/// 是否已注册同名 JS 材料。
pub(crate) fn has_js_material(name: &str) -> bool {
    PROTOS.with(|m| m.borrow().contains_key(name))
}

/// 名称是否已被占用（内置单轴/ND 材料或已注册 JS 材料——含 wasm 插件注册的材料原型）。
pub fn has_uniaxial_material(name: &str) -> bool {
    with_builtin_registry(|r| r.contains_uniaxial(name) || r.contains_nd(name))
        || has_js_material(name)
}

/// wasm 导出：`__feajsHasUniaxialMaterial(name)`（facade `loadWasmPlugin` 幂等注册用）。
#[wasm_bindgen(js_name = "__feajsHasUniaxialMaterial")]
pub fn has_uniaxial_material_js(name: &str) -> bool {
    has_uniaxial_material(name)
}

fn get_function(obj: &JsValue, name: &str) -> Option<js_sys::Function> {
    let v = js_sys::Reflect::get(obj, &JsValue::from_str(name)).ok()?;
    v.dyn_ref::<js_sys::Function>().cloned()
}

fn has_all_required_methods(obj: &JsValue) -> bool {
    REQUIRED_METHODS
        .iter()
        .all(|m| get_function(obj, m).is_some())
}

fn next_object_id() -> u32 {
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

fn insert_object(obj: JsValue) -> u32 {
    let id = next_object_id();
    OBJECTS.with(|m| {
        m.borrow_mut().insert(id, obj);
    });
    id
}

fn lookup_object(id: u32) -> Option<JsValue> {
    OBJECTS
        .try_with(|m| m.borrow().get(&id).cloned())
        .ok()
        .flatten()
}

/// `Object.create(proto)` 并复制 `src` 的自有可枚举属性（跳过 `skip` 指定键）。
fn create_with_proto(
    proto: &JsValue,
    src: &JsValue,
    skip: Option<&str>,
) -> Result<JsValue, FeaError> {
    let Some(proto_obj) = proto.dyn_ref::<js_sys::Object>() else {
        return Err(FeaError::bad_args(
            "registerUniaxialMaterial: prototype must be an object",
        ));
    };
    let created = js_sys::Object::create(proto_obj);
    let dst: JsValue = created.into();
    copy_own_props(src, &dst, skip)?;
    Ok(dst)
}

/// 规格对象中的内部保留键（始终跳过：`__h` 为插件句柄旧式键/防注入，`__proto__` 防原型污染）。
fn is_reserved_spec_key(key: &str) -> bool {
    matches!(key, "__h" | "__proto__")
}

fn copy_own_props(src: &JsValue, dst: &JsValue, skip: Option<&str>) -> Result<(), FeaError> {
    let src_obj: &js_sys::Object = src.dyn_ref().ok_or_else(|| {
        FeaError::bad_args("material: JS material spec must be a plain object (e.g. { kind, ... })")
    })?;
    for k in js_sys::Object::keys(src_obj).iter() {
        let Some(key) = k.as_string() else {
            continue;
        };
        if skip.is_some_and(|s| s == key) || is_reserved_spec_key(&key) {
            continue;
        }
        let key_js = JsValue::from_str(&key);
        let val = js_sys::Reflect::get(src, &key_js).map_err(|e| {
            FeaError::Other(format!(
                "JS material: failed to read property {key:?}: {}",
                js_error_message(&e)
            ))
        })?;
        let ok = js_sys::Reflect::set(dst, &key_js, &val).map_err(|e| {
            FeaError::Other(format!(
                "JS material: failed to copy property {key:?}: {}",
                js_error_message(&e)
            ))
        })?;
        if !ok {
            return Err(FeaError::Other(format!(
                "JS material: failed to copy property {key:?}"
            )));
        }
    }
    Ok(())
}

/// 从 JS 异常值提取可读消息。
fn js_error_message(err: &JsValue) -> String {
    if let Some(e) = err.dyn_ref::<js_sys::Error>() {
        String::from(e.message())
    } else if let Some(s) = err.as_string() {
        s
    } else {
        format!("{err:?}")
    }
}

/// 校验并注册 JS 单轴材料原型。
///
/// 名称非空、不得与内置或已注册 JS 材料重名；`proto` 必须是非 null/非数组对象且包含必需方法
/// `setTrialStrain` / `stress` / `tangent` / `commit` / `revert`（均为函数）。失败 → `badArgs`。
pub fn register(name: &str, proto: JsValue) -> Result<(), FeaError> {
    if name.trim().is_empty() {
        return Err(FeaError::bad_args(
            "registerUniaxialMaterial: material name must be a non-empty string",
        ));
    }
    if proto.is_null() || !proto.is_object() || js_sys::Array::is_array(&proto) {
        return Err(FeaError::bad_args(format!(
            "registerUniaxialMaterial({name:?}): prototype must be an object (not null/array)"
        )));
    }
    let conflicts_builtin =
        with_builtin_registry(|r| r.contains_uniaxial(name) || r.contains_nd(name));
    if conflicts_builtin {
        return Err(FeaError::bad_args(format!(
            "registerUniaxialMaterial: name {name:?} conflicts with a built-in material"
        )));
    }
    if has_js_material(name) {
        return Err(FeaError::bad_args(format!(
            "registerUniaxialMaterial: name {name:?} is already registered"
        )));
    }
    let missing: Vec<&str> = REQUIRED_METHODS
        .iter()
        .filter(|m| get_function(&proto, m).is_none())
        .copied()
        .collect();
    if !missing.is_empty() {
        return Err(FeaError::bad_args(format!(
            "registerUniaxialMaterial({name:?}): prototype is missing required method(s): {}",
            missing.join(", ")
        )));
    }
    PROTOS.with(|m| {
        m.borrow_mut().insert(name.to_string(), proto);
    });
    Ok(())
}

/// wasm 导出：`fea.registerUniaxialMaterial(name, proto)`（M6-01）。
#[wasm_bindgen(js_name = "registerUniaxialMaterial")]
pub fn register_uniaxial_material(name: &str, proto: JsValue) -> Result<(), JsValue> {
    register(name, proto).map_err(to_js_err)
}

/// 适配 JS class 材料的 `UniaxialMaterial` 实现（Send 安全 id 句柄）。
pub struct JsUniaxialMaterial {
    name: String,
    id: u32,
    /// 宿主记录的最近 trial 应变（无 `getStrain` 时兜底）。
    trial_strain: f64,
    /// 宿主记录的最近提交应变（`revert` 恢复用）。
    commit_strain: f64,
}

impl JsUniaxialMaterial {
    /// 由材料规格对象 `{ kind: name, ...参数 }` 实例化（`Object.create(proto)` + 浅拷贝自有属性）。
    pub fn from_spec(name: &str, spec: &JsValue) -> Result<Self, FeaError> {
        let proto = PROTOS
            .with(|m| m.borrow().get(name).cloned())
            .ok_or_else(|| {
                FeaError::bad_args(format!(
                    "unknown material {name:?} (not registered as a JS uniaxial material)"
                ))
            })?;
        let obj = create_with_proto(&proto, spec, Some("kind"))?;
        let id = insert_object(obj);
        Ok(Self {
            name: name.to_string(),
            id,
            trial_strain: 0.0,
            commit_strain: 0.0,
        })
    }

    /// 从已有 JS 实例对象包装（`clone` 返回值 / 浅拷贝兜底）。
    fn from_object(name: &str, obj: JsValue, trial_strain: f64, commit_strain: f64) -> Self {
        let id = insert_object(obj);
        Self {
            name: name.to_string(),
            id,
            trial_strain,
            commit_strain,
        }
    }

    fn object(&self) -> Result<JsValue, FeaError> {
        lookup_object(self.id).ok_or_else(|| {
            FeaError::Other(format!(
                "JS material {:?}: object handle {} is no longer valid",
                self.name, self.id
            ))
        })
    }

    fn map_js_error(&self, method: &str, err: &JsValue) -> FeaError {
        FeaError::Other(format!(
            "JS material {:?}: {method} failed: {}",
            self.name,
            js_error_message(err)
        ))
    }

    fn call0(&self, method: &str) -> Result<JsValue, FeaError> {
        let obj = self.object()?;
        let f = get_function(&obj, method).ok_or_else(|| {
            FeaError::Other(format!(
                "JS material {:?}: method {method:?} is missing",
                self.name
            ))
        })?;
        f.call0(&obj).map_err(|e| self.map_js_error(method, &e))
    }

    fn call_method_f64(&self, method: &str) -> Option<f64> {
        self.call0(method).ok().and_then(|v| v.as_f64())
    }

    /// 浅拷贝实例（`clone` 缺省/失败时的兜底）：保留原型并复制自有可枚举属性。
    fn shallow_clone(&self, obj: &JsValue) -> JsValue {
        let proto = PROTOS
            .with(|m| m.borrow().get(&self.name).cloned())
            .or_else(|| {
                js_sys::Reflect::get_prototype_of(obj)
                    .ok()
                    .map(JsValue::from)
            });
        if let Some(proto) = proto {
            if let Ok(copy) = create_with_proto(&proto, obj, Some("kind")) {
                return copy;
            }
        }
        // 最后兜底：空对象（不应发生）
        js_sys::Object::new().into()
    }
}

impl Drop for JsUniaxialMaterial {
    fn drop(&mut self) {
        let _ = OBJECTS.try_with(|m| {
            m.borrow_mut().remove(&self.id);
        });
    }
}

impl UniaxialMaterial for JsUniaxialMaterial {
    fn type_name(&self) -> &'static str {
        "JsUniaxialMaterial"
    }

    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError> {
        if !strain.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "JS material {:?}: strain = {strain}",
                self.name
            )));
        }
        if !rate.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "JS material {:?}: rate = {rate}",
                self.name
            )));
        }
        let obj = self.object()?;
        let f = get_function(&obj, "setTrialStrain").ok_or_else(|| {
            FeaError::Other(format!(
                "JS material {:?}: method \"setTrialStrain\" is missing",
                self.name
            ))
        })?;
        f.call2(&obj, &JsValue::from_f64(strain), &JsValue::from_f64(rate))
            .map_err(|e| self.map_js_error("setTrialStrain", &e))?;
        self.trial_strain = strain;
        Ok(())
    }

    fn strain(&self) -> f64 {
        if let Ok(obj) = self.object() {
            if let Some(f) = get_function(&obj, "getStrain") {
                if let Ok(v) = f.call0(&obj) {
                    if let Some(x) = v.as_f64() {
                        return x;
                    }
                }
            }
        }
        self.trial_strain
    }

    fn stress(&self) -> f64 {
        self.call_method_f64("stress").unwrap_or(f64::NAN)
    }

    fn tangent(&self) -> f64 {
        self.call_method_f64("tangent").unwrap_or(f64::NAN)
    }

    fn initial_tangent(&self) -> f64 {
        let has_initial = self
            .object()
            .ok()
            .map(|obj| get_function(&obj, "initialTangent").is_some())
            .unwrap_or(false);
        if has_initial {
            self.call_method_f64("initialTangent")
                .unwrap_or_else(|| self.tangent())
        } else {
            self.tangent()
        }
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        self.call0("commit")?;
        self.commit_strain = self.trial_strain;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        self.call0("revert")?;
        self.trial_strain = self.commit_strain;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        let obj = self.object()?;
        if let Some(f) = get_function(&obj, "revertToStart") {
            f.call0(&obj)
                .map_err(|e| self.map_js_error("revertToStart", &e))?;
        }
        self.trial_strain = 0.0;
        self.commit_strain = 0.0;
        Ok(())
    }

    fn clone_box(&self) -> Box<dyn UniaxialMaterial> {
        let Ok(obj) = self.object() else {
            // 句柄丢失（不应发生）：返回一个共享兜底对象；不会 panic。
            let empty: JsValue = js_sys::Object::new().into();
            return Box::new(Self::from_object(
                &self.name,
                empty,
                self.trial_strain,
                self.commit_strain,
            ));
        };
        if get_function(&obj, "clone").is_some() {
            if let Ok(result) = self.call0("clone").and_then(|v| {
                if v.is_null() || !v.is_object() || js_sys::Array::is_array(&v) {
                    Err(FeaError::Other(format!(
                        "JS material {:?}: clone() must return an object",
                        self.name
                    )))
                } else if !has_all_required_methods(&v) {
                    Err(FeaError::Other(format!(
                        "JS material {:?}: clone() result is missing required methods",
                        self.name
                    )))
                } else {
                    Ok(v)
                }
            }) {
                return Box::new(Self::from_object(
                    &self.name,
                    result,
                    self.trial_strain,
                    self.commit_strain,
                ));
            }
        }
        // clone 缺省/失败：浅拷贝当前实例
        let copy = self.shallow_clone(&obj);
        Box::new(Self::from_object(
            &self.name,
            copy,
            self.trial_strain,
            self.commit_strain,
        ))
    }
}
