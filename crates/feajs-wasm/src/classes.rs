// SPDX-License-Identifier: MIT OR Apache-2.0
//! wasm-bindgen 类导出（M1 + M2）：`Model` · `Node` · `Elastic` · `Steel01` · `Truss` · `Linear2D` ·
//! `ElasticBeamColumn2D` · `PlainPattern` · `Analysis` · `ElementRef` · 时间序列 / 积分器 / 算法对象。
//!
//! 设计（ADR-0004）：
//! - 句柄 = `Rc<RefCell<Session>>` + tag；
//! - 每个方法 `borrow()` 一次，不持借回调 JS；
//! - 错误统一 `FeaError`（`name="FeaError"` + `code`）。

use std::cell::RefCell;
use std::rc::Rc;

use feajs_api::{Algorithm, Session};
use feajs_core::{Constant as CoreConstant, FeaError, Linear as CoreLinear};
use feajs_materials::{Elastic as CoreElastic, Steel01 as CoreSteel01};
use feajs_numerics::SolverKind;
use wasm_bindgen::prelude::*;

use crate::convert::{get_f64, get_prop, opt_f64, to_js_err};

// ---------------------------------------------------------------------------
// Model
// ---------------------------------------------------------------------------

/// `new Model({ ndm, ndf })`
#[wasm_bindgen]
pub struct Model {
    inner: Rc<RefCell<Session>>,
}

#[wasm_bindgen]
impl Model {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Model, JsValue> {
        let ndm = get_f64(&opts, "ndm").map_err(to_js_err)?;
        let ndf = get_f64(&opts, "ndf").map_err(to_js_err)?;
        if !ndm.is_finite() || !ndf.is_finite() {
            return Err(to_js_err(FeaError::NonFinite(
                "Model: ndm/ndf must be finite".to_string(),
            )));
        }
        if ndm.fract() != 0.0 || ndf.fract() != 0.0 || ndm < 1.0 || ndf < 1.0 {
            return Err(to_js_err(FeaError::bad_args(
                "Model: ndm/ndf must be positive integers",
            )));
        }
        let session = Session::new(ndm as usize, ndf as usize).map_err(to_js_err)?;
        Ok(Model {
            inner: Rc::new(RefCell::new(session)),
        })
    }

    /// `m.addNode(tag, ...coords) → Node`
    #[wasm_bindgen(js_name = addNode)]
    pub fn add_node(&self, tag: i32, coords: &[f64]) -> Result<Node, JsValue> {
        self.inner
            .borrow_mut()
            .add_node(tag, coords)
            .map_err(to_js_err)?;
        Ok(Node {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addTruss(new Truss({...})) → ElementRef`（通常经 facade `addElement(spec)` 按 `spec.kind` 分派）
    #[wasm_bindgen(js_name = addTruss)]
    pub fn add_truss_el(&self, el: &Truss) -> Result<ElementRef, JsValue> {
        let material = el.material().map_err(to_js_err)?;
        let tag = self
            .inner
            .borrow_mut()
            .add_truss(el.i, el.j, el.a, material)
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addBeam2D(new ElasticBeamColumn2D({...})) → ElementRef`（经 facade `addElement(spec)` 分派）
    #[wasm_bindgen(js_name = addBeam2D)]
    pub fn add_beam2d_el(&self, el: &ElasticBeamColumn2D) -> Result<ElementRef, JsValue> {
        let tag = self
            .inner
            .borrow_mut()
            .add_beam2d(el.i, el.j, el.a, el.e, el.iz)
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.plainPattern(series?) → PlainPattern`
    ///
    /// `series` 可选：`new Linear({factor?})`（默认）或 `new Constant({factor?})`。
    #[wasm_bindgen(js_name = plainPattern)]
    pub fn plain_pattern(&self, series: Option<JsValue>) -> Result<PlainPattern, JsValue> {
        let index = {
            let mut inner = self.inner.borrow_mut();
            match series {
                None => inner.plain_pattern(),
                Some(v) if v.is_undefined() || v.is_null() => inner.plain_pattern(),
                Some(v) => {
                    let kind = get_prop(&v, "kind")
                        .and_then(|k| k.as_string())
                        .ok_or_else(|| {
                            to_js_err(FeaError::bad_args(
                                "plainPattern: series must be a Linear or Constant time series",
                            ))
                        })?;
                    let factor = opt_f64(&v, "factor").map_err(to_js_err)?.unwrap_or(1.0);
                    if !factor.is_finite() {
                        return Err(to_js_err(FeaError::NonFinite(format!(
                            "time series factor = {factor}"
                        ))));
                    }
                    match kind.as_str() {
                        "Linear" => inner.plain_pattern_with(Box::new(CoreLinear::new(factor))),
                        "Constant" => inner.plain_pattern_with(Box::new(CoreConstant::new(factor))),
                        other => {
                            return Err(to_js_err(FeaError::bad_args(format!(
                                "plainPattern: unknown time series kind {other:?}"
                            ))))
                        }
                    }
                }
            }
        };
        Ok(PlainPattern {
            model: Rc::clone(&self.inner),
            index,
        })
    }

    /// `m.analysis("static", { solver?, integrator?, algorithm? }) → Analysis`
    ///
    /// - `integrator`：`new LoadControl({ stepSize? })`（默认 stepSize = 1）；其他积分器 → `unimplemented`
    /// - `algorithm`：`new Linear()`（默认）；非线性算法 → `unimplemented`（M2）
    /// - `numberer` / `constraints`：M1 未实现 → `unimplemented`（不静默忽略）
    #[wasm_bindgen(js_name = analysis)]
    pub fn analysis(&self, kind: &str, opts: Option<JsValue>) -> Result<Analysis, JsValue> {
        if kind != "static" {
            return Err(to_js_err(FeaError::Unimplemented(format!(
                "analysis type {kind:?}: M1 supports only \"static\""
            ))));
        }
        let mut solver = SolverKind::BandGeneral;
        let mut step_size = 1.0f64;
        let mut algorithm = Algorithm::Linear;
        if let Some(o) = opts {
            if !o.is_undefined() && !o.is_null() {
                if let Some(s) = get_prop(&o, "solver") {
                    let s = s.as_string().ok_or_else(|| {
                        to_js_err(FeaError::bad_args("analysis: solver must be a string"))
                    })?;
                    solver = SolverKind::parse(&s).map_err(to_js_err)?;
                }
                if let Some(integ) = get_prop(&o, "integrator") {
                    let k = get_prop(&integ, "kind")
                        .and_then(|v| v.as_string())
                        .ok_or_else(|| {
                            to_js_err(FeaError::bad_args(
                                "analysis: integrator must be a LoadControl instance (new LoadControl({ stepSize }))",
                            ))
                        })?;
                    match k.as_str() {
                        "LoadControl" => {
                            step_size = opt_f64(&integ, "stepSize")
                                .map_err(to_js_err)?
                                .unwrap_or(1.0);
                            if !step_size.is_finite() {
                                return Err(to_js_err(FeaError::NonFinite(format!(
                                    "LoadControl: stepSize = {step_size}"
                                ))));
                            }
                            if step_size == 0.0 {
                                return Err(to_js_err(FeaError::bad_args(
                                    "LoadControl: stepSize must be non-zero",
                                )));
                            }
                        }
                        other
                            if ["DisplacementControl", "Newmark", "HHT", "TRBDF2"]
                                .contains(&other) =>
                        {
                            return Err(to_js_err(FeaError::Unimplemented(format!(
                                "integrator {other:?}: M1 supports only LoadControl"
                            ))));
                        }
                        other => {
                            return Err(to_js_err(FeaError::bad_args(format!(
                                "analysis: unknown integrator kind {other:?}"
                            ))));
                        }
                    }
                }
                if let Some(alg) = get_prop(&o, "algorithm") {
                    let k = get_prop(&alg, "kind")
                        .and_then(|v| v.as_string())
                        .ok_or_else(|| {
                            to_js_err(FeaError::bad_args(
                                "analysis: algorithm must be an algorithm instance (new Linear())",
                            ))
                        })?;
                    match k.as_str() {
                        "Linear" => algorithm = Algorithm::Linear,
                        "NewtonRaphson" => {
                            let (tol, max_iter) =
                                parse_algo_opts(Some(alg.clone()), "NewtonRaphson")?;
                            algorithm = Algorithm::NewtonRaphson { tol, max_iter };
                        }
                        "ModifiedNewton" => {
                            let (tol, max_iter) =
                                parse_algo_opts(Some(alg.clone()), "ModifiedNewton")?;
                            algorithm = Algorithm::ModifiedNewton { tol, max_iter };
                        }
                        other
                            if ["KrylovNewton", "NewtonLineSearch", "BFGS", "Broyden"]
                                .contains(&other) =>
                        {
                            return Err(to_js_err(FeaError::Unimplemented(format!(
                                "algorithm {other:?}: not implemented yet (Linear / NewtonRaphson / ModifiedNewton only)"
                            ))));
                        }
                        other => {
                            return Err(to_js_err(FeaError::bad_args(format!(
                                "analysis: unknown algorithm kind {other:?}"
                            ))));
                        }
                    }
                }
                // 不静默忽略尚未实现的选项
                for key in ["numberer", "constraints"] {
                    if get_prop(&o, key).is_some() {
                        return Err(to_js_err(FeaError::Unimplemented(format!(
                            "analysis option {key:?}: M1 uses plain numbering + plain constraints only"
                        ))));
                    }
                }
            }
        }
        Ok(Analysis {
            model: Rc::clone(&self.inner),
            solver,
            step_size,
            algorithm,
        })
    }

    /// `m.reactions() → Float64Array`（节点 tag 升序 × ndf）
    #[wasm_bindgen(js_name = reactions)]
    pub fn reactions(&self) -> Vec<f64> {
        self.inner.borrow().reactions()
    }

    /// `m.systemMatrix() → { n, values: Float64Array, rowIndices: Uint32Array, colIndices: Uint32Array }`
    ///
    /// 全局切线刚度（完整 dof，未消去约束；dof 编号 = 节点 tag 升序 × ndf）。基于当前位移状态。
    #[wasm_bindgen(js_name = systemMatrix)]
    pub fn system_matrix(&self) -> Result<JsValue, JsValue> {
        let (n, trip) = self.inner.borrow_mut().system_matrix().map_err(to_js_err)?;
        let rows: Vec<u32> = trip.iter().map(|t| t.0 as u32).collect();
        let cols: Vec<u32> = trip.iter().map(|t| t.1 as u32).collect();
        let vals: Vec<f64> = trip.iter().map(|t| t.2).collect();
        let obj = js_sys::Object::new();
        let _ = js_sys::Reflect::set(&obj, &JsValue::from_str("n"), &JsValue::from_f64(n as f64));
        let _ = js_sys::Reflect::set(
            &obj,
            &JsValue::from_str("values"),
            &js_sys::Float64Array::from(vals.as_slice()).into(),
        );
        let _ = js_sys::Reflect::set(
            &obj,
            &JsValue::from_str("rowIndices"),
            &js_sys::Uint32Array::from(rows.as_slice()).into(),
        );
        let _ = js_sys::Reflect::set(
            &obj,
            &JsValue::from_str("colIndices"),
            &js_sys::Uint32Array::from(cols.as_slice()).into(),
        );
        Ok(obj.into())
    }
}

// ---------------------------------------------------------------------------
// Node
// ---------------------------------------------------------------------------

/// 节点句柄：`m.addNode(...)` 的返回值。
#[wasm_bindgen]
pub struct Node {
    model: Rc<RefCell<Session>>,
    tag: i32,
}

#[wasm_bindgen]
impl Node {
    #[wasm_bindgen(getter)]
    pub fn tag(&self) -> i32 {
        self.tag
    }

    /// 固定 dof（JS 侧由 facet 把 `n.fix("ux","uy")` 的变参收成数组传进来）。
    ///
    /// 接受：数组 / 单个值；值为 `"ux" | "uy" | "uz" | "rx" | "ry" | "rz" | "all"` 或 1-based dof 数字。
    #[wasm_bindgen(js_name = __fix)]
    pub fn fix(&self, dofs: JsValue) -> Result<(), JsValue> {
        let (ndm, ndf) = {
            let b = self.model.borrow();
            (b.domain.ndm, b.domain.ndf)
        };
        let items: Vec<JsValue> = if js_sys::Array::is_array(&dofs) {
            js_sys::Array::from(&dofs).iter().collect()
        } else {
            vec![dofs]
        };
        let mut idx: Vec<usize> = Vec::new();
        for v in &items {
            if v.as_string().as_deref() == Some("all") {
                idx.extend(0..ndf);
            } else {
                idx.push(single_dof(v, ndm, ndf).map_err(to_js_err)?);
            }
        }
        self.model
            .borrow_mut()
            .fix_node(self.tag, &idx)
            .map_err(to_js_err)
    }

    /// `n.isFixed("ux")` / `n.isFixed(1)` → boolean
    #[wasm_bindgen(js_name = isFixed)]
    pub fn is_fixed(&self, dof: JsValue) -> Result<bool, JsValue> {
        let (ndm, ndf) = {
            let b = self.model.borrow();
            (b.domain.ndm, b.domain.ndf)
        };
        let d = single_dof(&dof, ndm, ndf).map_err(to_js_err)?;
        self.model.borrow().is_fixed(self.tag, d).map_err(to_js_err)
    }

    /// `n.disp() → Float64Array`（当前位移，长度 ndf）
    pub fn disp(&self) -> Result<Vec<f64>, JsValue> {
        self.model.borrow().node_disp(self.tag).map_err(to_js_err)
    }

    /// `n.coords() → Float64Array`
    pub fn coords(&self) -> Result<Vec<f64>, JsValue> {
        self.model
            .borrow()
            .domain
            .node(self.tag)
            .map(|n| n.coords.clone())
            .map_err(to_js_err)
    }
}

// ---------------------------------------------------------------------------
// Elastic
// ---------------------------------------------------------------------------

/// `new Elastic({ E })` — 线弹性单轴材料（可复用规格对象）。
#[wasm_bindgen]
pub struct Elastic {
    e: f64,
}

#[wasm_bindgen]
impl Elastic {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Elastic, JsValue> {
        let e = get_f64(&opts, "E").map_err(to_js_err)?;
        CoreElastic::new(e).map_err(to_js_err)?; // 校验 E
        Ok(Elastic { e })
    }

    /// `steel.E`
    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn E(&self) -> f64 {
        self.e
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Elastic".to_string()
    }
}

/// `new Steel01({ Fy, E, b })` — 单轴双线性随动硬化钢（bilinear kinematic hardening）。
#[wasm_bindgen]
pub struct Steel01 {
    fy: f64,
    e: f64,
    b: f64,
}

#[wasm_bindgen]
impl Steel01 {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Steel01, JsValue> {
        let fy = get_f64(&opts, "Fy").map_err(to_js_err)?;
        let e = get_f64(&opts, "E").map_err(to_js_err)?;
        let b = get_f64(&opts, "b").map_err(to_js_err)?;
        CoreSteel01::new(fy, e, b).map_err(to_js_err)?; // 校验
        Ok(Steel01 { fy, e, b })
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn Fy(&self) -> f64 {
        self.fy
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn E(&self) -> f64 {
        self.e
    }

    #[wasm_bindgen(getter)]
    pub fn b(&self) -> f64 {
        self.b
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Steel01".to_string()
    }
}

// ---------------------------------------------------------------------------
// Truss
// ---------------------------------------------------------------------------

/// `Truss` 规格对象里存下的材料参数（`Elastic{ E }` 或 `Steel01{ Fy, E, b }`）。
enum TrussMat {
    Elastic { e: f64 },
    Steel01 { fy: f64, e: f64, b: f64 },
}

/// `new Truss({ i, j, A, material })` — 桁架单元规格对象（`material`: `Elastic` 或 `Steel01`）。
#[wasm_bindgen]
pub struct Truss {
    i: i32,
    j: i32,
    a: f64,
    mat: TrussMat,
}

impl Truss {
    fn material(&self) -> Result<Box<dyn feajs_core::UniaxialMaterial>, FeaError> {
        match &self.mat {
            TrussMat::Elastic { e } => Ok(Box::new(CoreElastic::new(*e)?)),
            TrussMat::Steel01 { fy, e, b } => Ok(Box::new(CoreSteel01::new(*fy, *e, *b)?)),
        }
    }
}

fn node_tag_from(v: &JsValue, what: &str) -> Result<i32, FeaError> {
    match get_prop(v, "tag").and_then(|t| t.as_f64()) {
        Some(t) if t.fract() == 0.0 => Ok(t as i32),
        _ => Err(FeaError::bad_args(format!(
            "{what} must be a Node handle returned by addNode()"
        ))),
    }
}

#[wasm_bindgen]
impl Truss {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Truss, JsValue> {
        let i_js = get_prop(&opts, "i")
            .ok_or_else(|| to_js_err(FeaError::bad_args("Truss: option \"i\" is required")))?;
        let j_js = get_prop(&opts, "j")
            .ok_or_else(|| to_js_err(FeaError::bad_args("Truss: option \"j\" is required")))?;
        let i = node_tag_from(&i_js, "Truss: i").map_err(to_js_err)?;
        let j = node_tag_from(&j_js, "Truss: j").map_err(to_js_err)?;
        let a = get_f64(&opts, "A").map_err(to_js_err)?;
        if !a.is_finite() {
            return Err(to_js_err(FeaError::NonFinite(format!("Truss: A = {a}"))));
        }
        if a <= 0.0 {
            return Err(to_js_err(FeaError::bad_args(format!(
                "Truss: A must be > 0, got {a}"
            ))));
        }
        let mat = get_prop(&opts, "material").ok_or_else(|| {
            to_js_err(FeaError::bad_args("Truss: option \"material\" is required"))
        })?;
        let kind = get_prop(&mat, "kind")
            .and_then(|v| v.as_string())
            .ok_or_else(|| {
                to_js_err(FeaError::bad_args(
                    "Truss: material must be an Elastic or Steel01 instance",
                ))
            })?;
        let mat = match kind.as_str() {
            "Elastic" => {
                let e = get_prop(&mat, "E")
                    .and_then(|v| v.as_f64())
                    .ok_or_else(|| {
                        to_js_err(FeaError::bad_args("Truss: Elastic material needs E"))
                    })?;
                CoreElastic::new(e).map_err(to_js_err)?;
                TrussMat::Elastic { e }
            }
            "Steel01" => {
                let fy = get_prop(&mat, "Fy")
                    .and_then(|v| v.as_f64())
                    .ok_or_else(|| {
                        to_js_err(FeaError::bad_args("Truss: Steel01 material needs Fy"))
                    })?;
                let e = get_prop(&mat, "E")
                    .and_then(|v| v.as_f64())
                    .ok_or_else(|| {
                        to_js_err(FeaError::bad_args("Truss: Steel01 material needs E"))
                    })?;
                let b = get_prop(&mat, "b")
                    .and_then(|v| v.as_f64())
                    .ok_or_else(|| {
                        to_js_err(FeaError::bad_args("Truss: Steel01 material needs b"))
                    })?;
                CoreSteel01::new(fy, e, b).map_err(to_js_err)?;
                TrussMat::Steel01 { fy, e, b }
            }
            other => {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "Truss: unsupported material kind {other:?} (expected Elastic or Steel01)"
                ))))
            }
        };
        Ok(Truss { i, j, a, mat })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Truss".to_string()
    }
}

// ---------------------------------------------------------------------------
// Linear2D（几何变换）
// ---------------------------------------------------------------------------

/// `new Linear2D()` — 2D 线性几何变换（小变形；无 P-Δ）。
#[wasm_bindgen]
pub struct Linear2D;

#[wasm_bindgen]
impl Linear2D {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Linear2D {
        Linear2D
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Linear2D".to_string()
    }
}

impl Default for Linear2D {
    fn default() -> Self {
        Linear2D
    }
}

// ---------------------------------------------------------------------------
// ElasticBeamColumn2D
// ---------------------------------------------------------------------------

/// `new ElasticBeamColumn2D({ i, j, A, E, I, transform? })` — 2D 弹性梁柱单元规格对象。
#[wasm_bindgen]
pub struct ElasticBeamColumn2D {
    i: i32,
    j: i32,
    a: f64,
    e: f64,
    iz: f64,
}

#[wasm_bindgen]
impl ElasticBeamColumn2D {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<ElasticBeamColumn2D, JsValue> {
        let i_js = get_prop(&opts, "i").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "ElasticBeamColumn2D: option \"i\" is required",
            ))
        })?;
        let j_js = get_prop(&opts, "j").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "ElasticBeamColumn2D: option \"j\" is required",
            ))
        })?;
        let i = node_tag_from(&i_js, "ElasticBeamColumn2D: i").map_err(to_js_err)?;
        let j = node_tag_from(&j_js, "ElasticBeamColumn2D: j").map_err(to_js_err)?;
        let mut vals = [0.0f64; 3];
        for (idx, name) in ["A", "E", "I"].into_iter().enumerate() {
            let v = get_f64(&opts, name).map_err(to_js_err)?;
            if !v.is_finite() {
                return Err(to_js_err(FeaError::NonFinite(format!(
                    "ElasticBeamColumn2D: {name} = {v}"
                ))));
            }
            if v <= 0.0 {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "ElasticBeamColumn2D: {name} must be > 0, got {v}"
                ))));
            }
            vals[idx] = v;
        }
        if let Some(t) = get_prop(&opts, "transform") {
            let k = get_prop(&t, "kind")
                .and_then(|v| v.as_string())
                .ok_or_else(|| {
                    to_js_err(FeaError::bad_args(
                        "ElasticBeamColumn2D: transform must be a transform instance (new Linear2D())",
                    ))
                })?;
            match k.as_str() {
                "Linear2D" => {}
                "PDelta2D" => {
                    return Err(to_js_err(FeaError::Unimplemented(
                        "transform PDelta2D: not implemented yet (M2 later)".to_string(),
                    )))
                }
                other => {
                    return Err(to_js_err(FeaError::bad_args(format!(
                        "ElasticBeamColumn2D: unknown transform kind {other:?}"
                    ))))
                }
            }
        }
        Ok(ElasticBeamColumn2D {
            i,
            j,
            a: vals[0],
            e: vals[1],
            iz: vals[2],
        })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "ElasticBeamColumn2D".to_string()
    }
}

// ---------------------------------------------------------------------------
// PlainPattern
// ---------------------------------------------------------------------------

/// `m.plainPattern()` 的返回值。
#[wasm_bindgen]
pub struct PlainPattern {
    model: Rc<RefCell<Session>>,
    index: usize,
}

#[wasm_bindgen]
impl PlainPattern {
    /// `p.nodalLoad(n4, { fx: 100, fy: -50 })`
    #[wasm_bindgen(js_name = nodalLoad)]
    pub fn nodal_load(&self, node: &Node, opts: JsValue) -> Result<(), JsValue> {
        let (ndm, ndf) = {
            let b = self.model.borrow();
            (b.domain.ndm, b.domain.ndf)
        };
        let names = dof_names(ndm, ndf);
        let mut values = vec![0.0f64; ndf];
        for (key, dof_name) in [
            ("fx", "ux"),
            ("fy", "uy"),
            ("fz", "uz"),
            ("mx", "rx"),
            ("my", "ry"),
            ("mz", "rz"),
        ] {
            let Some(d) = names.iter().position(|&n| n == dof_name) else {
                continue;
            };
            if let Some(v) = opt_f64(&opts, key).map_err(to_js_err)? {
                values[d] = v;
            }
        }
        self.model
            .borrow_mut()
            .nodal_load(self.index, node.tag, values)
            .map_err(to_js_err)
    }
}

// ---------------------------------------------------------------------------
// Analysis
// ---------------------------------------------------------------------------

/// `m.analysis("static", {...})` 的返回值。
#[wasm_bindgen]
pub struct Analysis {
    model: Rc<RefCell<Session>>,
    solver: SolverKind,
    step_size: f64,
    algorithm: Algorithm,
}

#[wasm_bindgen]
impl Analysis {
    /// `a.run(1) → { ok: true, steps: 1, iterations: [1], time: 0 }`
    #[wasm_bindgen(js_name = run)]
    pub fn run(&mut self, steps: f64) -> Result<JsValue, JsValue> {
        if !steps.is_finite() {
            return Err(to_js_err(FeaError::NonFinite(format!(
                "run: steps = {steps}"
            ))));
        }
        if steps.fract() != 0.0 || steps < 0.0 {
            return Err(to_js_err(FeaError::bad_args(format!(
                "run: steps must be a non-negative integer, got {steps}"
            ))));
        }
        let stats = self
            .model
            .borrow_mut()
            .run_static_with(self.solver, steps as usize, self.step_size, self.algorithm)
            .map_err(to_js_err)?;

        let obj = js_sys::Object::new();
        let set = |k: &str, v: JsValue| {
            let _ = js_sys::Reflect::set(&obj, &JsValue::from_str(k), &v);
        };
        set("ok", JsValue::TRUE);
        set("steps", JsValue::from_f64(stats.steps as f64));
        let arr = js_sys::Array::new();
        for it in &stats.iterations {
            arr.push(&JsValue::from_f64(*it as f64));
        }
        set("iterations", arr.into());
        set("time", JsValue::from_f64(stats.time));
        Ok(obj.into())
    }
}

// ---------------------------------------------------------------------------
// ElementRef
// ---------------------------------------------------------------------------

/// `m.addElement(...)` 的返回值：单元句柄（查询用）。
#[wasm_bindgen]
pub struct ElementRef {
    model: Rc<RefCell<Session>>,
    tag: i32,
}

#[wasm_bindgen]
impl ElementRef {
    #[wasm_bindgen(getter)]
    pub fn tag(&self) -> i32 {
        self.tag
    }

    /// `el.axialForce() → number`（受拉为正）
    #[wasm_bindgen(js_name = axialForce)]
    pub fn axial_force(&self) -> Result<f64, JsValue> {
        self.model.borrow().axial_force(self.tag).map_err(to_js_err)
    }

    /// `el.basicForce() → Float64Array`（2D 梁：`[N, M_i, M_j]`）
    #[wasm_bindgen(js_name = basicForce)]
    pub fn basic_force(&self) -> Result<Vec<f64>, JsValue> {
        self.model.borrow().basic_force(self.tag).map_err(to_js_err)
    }

    /// `el.basicDeformation() → Float64Array`（2D 梁：`[δ, θ_i', θ_j']`）
    #[wasm_bindgen(js_name = basicDeformation)]
    pub fn basic_deformation(&self) -> Result<Vec<f64>, JsValue> {
        self.model
            .borrow()
            .basic_deformation(self.tag)
            .map_err(to_js_err)
    }

    /// `el.force() → Float64Array` — 全局节点力 `K_e d`（长度 `2·ndf`；仅前 `ndm` 个平动分量非零）
    pub fn force(&self) -> Result<Vec<f64>, JsValue> {
        self.model
            .borrow_mut()
            .element_force(self.tag)
            .map_err(to_js_err)
    }
}

// ---------------------------------------------------------------------------
// TimeSeries（静态 M1 只用于 LoadControl 的 t 缩放）
// ---------------------------------------------------------------------------

fn parse_series_factor(opts: Option<JsValue>) -> Result<f64, JsValue> {
    match opts {
        None => Ok(1.0),
        Some(v) if v.is_undefined() || v.is_null() => Ok(1.0),
        Some(v) => {
            let f = opt_f64(&v, "factor").map_err(to_js_err)?.unwrap_or(1.0);
            if !f.is_finite() {
                return Err(to_js_err(FeaError::NonFinite(format!(
                    "time series factor = {f}"
                ))));
            }
            Ok(f)
        }
    }
}

/// `new LinearSeries({ factor? })` — 时间序列 `factor(t) = factor · t`（默认 factor = 1）。
#[wasm_bindgen]
pub struct LinearSeries {
    factor: f64,
}

#[wasm_bindgen]
impl LinearSeries {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: Option<JsValue>) -> Result<LinearSeries, JsValue> {
        Ok(LinearSeries {
            factor: parse_series_factor(opts)?,
        })
    }
    #[wasm_bindgen(getter)]
    pub fn factor(&self) -> f64 {
        self.factor
    }
    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Linear".to_string()
    }
}

/// `new ConstantSeries({ factor? })` — 时间序列 `factor(t) = factor`（默认 factor = 1）。
#[wasm_bindgen]
pub struct ConstantSeries {
    factor: f64,
}

#[wasm_bindgen]
impl ConstantSeries {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: Option<JsValue>) -> Result<ConstantSeries, JsValue> {
        Ok(ConstantSeries {
            factor: parse_series_factor(opts)?,
        })
    }
    #[wasm_bindgen(getter)]
    pub fn factor(&self) -> f64 {
        self.factor
    }
    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Constant".to_string()
    }
}

// ---------------------------------------------------------------------------
// dof 解析
// ---------------------------------------------------------------------------

/// 按 `ndm/ndf` 生成 dof 名称表（与节点 dof 顺序一致）：
/// - `ndm=2, ndf=2` → `[ux, uy]`；`ndm=2, ndf=3` → `[ux, uy, rz]`
/// - `ndm=3, ndf=3` → `[ux, uy, uz]`；`ndm=3, ndf=6` → `[ux, uy, uz, rx, ry, rz]`
pub(crate) fn dof_names(ndm: usize, ndf: usize) -> Vec<&'static str> {
    let mut v: Vec<&'static str> = Vec::with_capacity(ndf);
    let transl = ["ux", "uy", "uz"];
    let n_t = ndm.min(3);
    v.extend_from_slice(&transl[..n_t]);
    if ndf > n_t {
        let rot = ["rx", "ry", "rz"];
        let n_rot = (ndf - n_t).min(3);
        v.extend_from_slice(&rot[3 - n_rot..]);
    }
    v.truncate(ndf);
    v
}

/// 解析单个 dof（`"ux" … "rz"` 或 1-based 数字）→ 0-based 索引；越界 / 未知 → 错误。
pub(crate) fn single_dof(v: &JsValue, ndm: usize, ndf: usize) -> Result<usize, FeaError> {
    if let Some(f) = v.as_f64() {
        if !f.is_finite() {
            return Err(FeaError::NonFinite(format!("dof index = {f}")));
        }
        if f.fract() != 0.0 || f < 1.0 {
            return Err(FeaError::bad_args(format!(
                "dof index must be a 1-based integer, got {f}"
            )));
        }
        let d = f as usize - 1;
        if d >= ndf {
            return Err(FeaError::bad_args(format!(
                "dof index {} out of range (ndf = {ndf})",
                f as usize
            )));
        }
        return Ok(d);
    }
    if let Some(s) = v.as_string() {
        let names = dof_names(ndm, ndf);
        let d = names.iter().position(|&n| n == s).ok_or_else(|| {
            FeaError::bad_args(format!(
                "unknown dof name {s:?} (expected one of {names:?} or a 1-based index)"
            ))
        })?;
        return Ok(d);
    }
    Err(FeaError::bad_args(
        "dof must be a string name or 1-based number",
    ))
}

// ---------------------------------------------------------------------------
// 非线性算法对象（M2-02）：NewtonRaphson / ModifiedNewton
// ---------------------------------------------------------------------------

/// 解析 `{ tol?, maxIter? }`：默认 `tol = 1e-10`、`maxIter = 30`。
fn parse_algo_opts(opts: Option<JsValue>, what: &str) -> Result<(f64, usize), JsValue> {
    let mut tol = 1e-10f64;
    let mut max_iter = 30usize;
    if let Some(o) = opts {
        if !o.is_undefined() && !o.is_null() {
            if let Some(v) = opt_f64(&o, "tol").map_err(to_js_err)? {
                tol = v;
            }
            if let Some(v) = opt_f64(&o, "maxIter").map_err(to_js_err)? {
                if !v.is_finite() {
                    return Err(to_js_err(FeaError::NonFinite(format!(
                        "{what}: maxIter = {v}"
                    ))));
                }
                if v.fract() != 0.0 || v < 1.0 {
                    return Err(to_js_err(FeaError::bad_args(format!(
                        "{what}: maxIter must be an integer >= 1, got {v}"
                    ))));
                }
                max_iter = v as usize;
            }
        }
    }
    if !tol.is_finite() {
        return Err(to_js_err(FeaError::NonFinite(format!(
            "{what}: tol = {tol}"
        ))));
    }
    if tol <= 0.0 {
        return Err(to_js_err(FeaError::bad_args(format!(
            "{what}: tol must be > 0, got {tol}"
        ))));
    }
    Ok((tol, max_iter))
}

/// `new NewtonRaphson({ tol?, maxIter? })` — 全 Newton-Raphson（默认 tol=1e-10, maxIter=30）。
#[wasm_bindgen]
pub struct NewtonRaphson {
    tol: f64,
    max_iter: usize,
}

#[wasm_bindgen]
impl NewtonRaphson {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: Option<JsValue>) -> Result<NewtonRaphson, JsValue> {
        let (tol, max_iter) = parse_algo_opts(opts, "NewtonRaphson")?;
        Ok(NewtonRaphson { tol, max_iter })
    }

    #[wasm_bindgen(getter)]
    pub fn tol(&self) -> f64 {
        self.tol
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn maxIter(&self) -> f64 {
        self.max_iter as f64
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "NewtonRaphson".to_string()
    }
}

/// `new ModifiedNewton({ tol?, maxIter? })` — 修正 Newton（每步复用第一次迭代的切线）。
#[wasm_bindgen]
pub struct ModifiedNewton {
    tol: f64,
    max_iter: usize,
}

#[wasm_bindgen]
impl ModifiedNewton {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: Option<JsValue>) -> Result<ModifiedNewton, JsValue> {
        let (tol, max_iter) = parse_algo_opts(opts, "ModifiedNewton")?;
        Ok(ModifiedNewton { tol, max_iter })
    }

    #[wasm_bindgen(getter)]
    pub fn tol(&self) -> f64 {
        self.tol
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn maxIter(&self) -> f64 {
        self.max_iter as f64
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "ModifiedNewton".to_string()
    }
}

// ---------------------------------------------------------------------------
// Integrator / Algorithm 对象（M1：只有 LoadControl + Linear）
// ---------------------------------------------------------------------------

/// `new LoadControl({ stepSize? })` — 静力荷载控制积分器（每步 `t += stepSize`，默认 1）。
#[wasm_bindgen]
pub struct LoadControl {
    step_size: f64,
}

#[wasm_bindgen]
impl LoadControl {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: Option<JsValue>) -> Result<LoadControl, JsValue> {
        let step_size = match opts {
            None => 1.0,
            Some(v) if v.is_undefined() || v.is_null() => 1.0,
            Some(v) => opt_f64(&v, "stepSize").map_err(to_js_err)?.unwrap_or(1.0),
        };
        if !step_size.is_finite() {
            return Err(to_js_err(FeaError::NonFinite(format!(
                "LoadControl: stepSize = {step_size}"
            ))));
        }
        if step_size == 0.0 {
            return Err(to_js_err(FeaError::bad_args(
                "LoadControl: stepSize must be non-zero",
            )));
        }
        Ok(LoadControl { step_size })
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn stepSize(&self) -> f64 {
        self.step_size
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "LoadControl".to_string()
    }
}

impl Default for Linear {
    fn default() -> Self {
        Linear
    }
}

/// `new Linear()` — 线性（一次求解）解法算法（M1 唯一算法）。
#[wasm_bindgen]
pub struct Linear;

#[wasm_bindgen]
impl Linear {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Linear {
        Linear
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Linear".to_string()
    }
}
