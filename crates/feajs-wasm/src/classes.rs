// SPDX-License-Identifier: MIT OR Apache-2.0
//! wasm-bindgen 类导出（M1 + M2）：`Model` · `Node` · `Elastic` · `Steel01` · `Truss` · `Linear2D` ·
//! `ElasticBeamColumn2D` · `PlainPattern` · `Analysis` · `ElementRef` · 时间序列 / 积分器 / 算法对象。
//!
//! 设计（ADR-0004）：
//! - 句柄 = `Rc<RefCell<Session>>` + tag；
//! - 每个方法 `borrow()` 一次，不持借回调 JS；
//! - 错误统一 `FeaError`（`name="FeaError"` + `code`）。

use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

use feajs_api::{
    Algorithm, ConstraintMethod, ElasticMembranePlateSection as CoreElasticMembranePlateSection,
    EleLoad, ElementField, Envelope, ExplicitDifference as CoreExplicitDifference,
    GeneralizedAlpha as CoreGeneralizedAlpha, GeneralizedAlphaOptions, Hht as CoreHht,
    IntegrationRule, Integrator, Linear3D as CoreLinear3D, Newmark as CoreNewmark, NodeResponse,
    Rayleigh as CoreRayleigh, RecorderSpec, ResponseSpectrumOptions, RigidLinkKind, RunStats,
    Session, SpectrumCombine, StressForm, TransientIntegrator, MAX_RECORDER_EVERY,
};
use feajs_core::{
    params_from_pairs, Constant as CoreConstant, FeaError, Linear as CoreLinear, NDMaterial,
    Params, Path as CorePath, TimeSeries, Trig as CoreTrig, UniaxialMaterial,
};
use feajs_materials::{
    circ_patch_fibers, rect_patch_fibers, straight_layer_fibers, BoucWen as CoreBoucWen,
    Concrete01 as CoreConcrete01, Concrete02 as CoreConcrete02, Concrete04 as CoreConcrete04,
    Elastic as CoreElastic, ElasticIsotropic as CoreElasticIsotropic, ElasticPP as CoreElasticPP,
    FiberInput, FiberSection2D, Steel01 as CoreSteel01, Steel02 as CoreSteel02,
};
use feajs_numerics::SolverKind;
use wasm_bindgen::prelude::*;
use wasm_bindgen::JsCast;

use crate::convert::{get_f64, get_prop, opt_f64, to_js_err};

/// JS 数组（`Array` / `Float64Array`）→ `Vec<f64>`（`Linear3D.vecxz` 用）。
fn to_f64_array(v: &JsValue, what: &str) -> Result<Vec<f64>, JsValue> {
    if js_sys::Array::is_array(v) {
        let mut out = Vec::new();
        for x in js_sys::Array::from(v).iter() {
            let f = x.as_f64().ok_or_else(|| {
                to_js_err(FeaError::bad_args(format!("{what}: must contain numbers")))
            })?;
            out.push(f);
        }
        return Ok(out);
    }
    if let Some(arr) = v.dyn_ref::<js_sys::Float64Array>() {
        return Ok(arr.to_vec());
    }
    Err(to_js_err(FeaError::bad_args(format!(
        "{what}: expected an array of numbers"
    ))))
}

/// `obj[key] = val`（忽略失败；属性设置仅用于构造返回对象）。
fn js_set(obj: &js_sys::Object, key: &str, val: JsValue) {
    let _ = js_sys::Reflect::set(obj, &JsValue::from_str(key), &val);
}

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

    /// `m.toJSON() → string`（M6.5：可读模型 JSON，version 1；M7-07 起保留 `recorders`/`envelopes`
    /// 规格与历史；仅 `uniformExcitation` 非空与自定义/插件对象 → FeaError("unimplemented")）。
    #[wasm_bindgen(js_name = toJSON)]
    pub fn to_json(&self) -> Result<String, JsValue> {
        self.inner.borrow().to_json_string().map_err(to_js_err)
    }

    /// `Model.fromJSON(json) → Model`（M6.5；json 为 JSON 字符串或普通对象）。
    #[wasm_bindgen(js_name = fromJSON)]
    pub fn from_json(json: JsValue) -> Result<Model, JsValue> {
        let text = if let Some(s) = json.as_string() {
            s
        } else {
            let s = js_sys::JSON::stringify(&json).map_err(|_| {
                to_js_err(FeaError::bad_args(
                    "Model.fromJSON: expected a JSON string or object",
                ))
            })?;
            s.as_string().ok_or_else(|| {
                to_js_err(FeaError::bad_args("Model.fromJSON: JSON.stringify failed"))
            })?
        };
        let session = Session::from_json_str(&text).map_err(to_js_err)?;
        Ok(Model {
            inner: Rc::new(RefCell::new(session)),
        })
    }

    /// `m.saveBinary() → Uint8Array`（M6.5：二进制快照，魔数 `FEAJSNAP` + FNV-1a-32 校验）。
    #[wasm_bindgen(js_name = saveBinary)]
    pub fn save_binary(&self) -> Result<js_sys::Uint8Array, JsValue> {
        let bytes = self.inner.borrow().to_binary().map_err(to_js_err)?;
        Ok(js_sys::Uint8Array::from(bytes.as_slice()))
    }

    /// `Model.loadBinary(bytes) → Model`（M6.5；`bytes` = Uint8Array / ArrayBufferView）。
    #[wasm_bindgen(js_name = loadBinary)]
    pub fn load_binary(bytes: &[u8]) -> Result<Model, JsValue> {
        let session = Session::from_binary(bytes).map_err(to_js_err)?;
        Ok(Model {
            inner: Rc::new(RefCell::new(session)),
        })
    }

    /// `m.node(tag) → Node`（M6.5：按 tag 取节点句柄；恢复后的模型继续用；缺失 → `notFound`）。
    #[wasm_bindgen(js_name = node)]
    pub fn node(&self, tag: i32) -> Result<Node, JsValue> {
        if !self.inner.borrow().domain.nodes.contains_key(&tag) {
            return Err(to_js_err(FeaError::NotFound { kind: "node", tag }));
        }
        Ok(Node {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.element(tag) → ElementRef`（M6.5：按 tag 取单元句柄；恢复后的模型继续用；缺失 → `notFound`）。
    #[wasm_bindgen(js_name = element)]
    pub fn element(&self, tag: i32) -> Result<ElementRef, JsValue> {
        if !self.inner.borrow().domain.elements.contains_key(&tag) {
            return Err(to_js_err(FeaError::NotFound {
                kind: "element",
                tag,
            }));
        }
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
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
            .add_truss_with_mass(el.i, el.j, el.a, material, el.rho, el.consistent)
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
            .add_beam2d_with_mass(
                el.i,
                el.j,
                el.a,
                el.e,
                el.iz,
                el.pdelta,
                el.rho,
                el.consistent,
            )
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addCorotBeam2D(new CorotationalBeam2D({...})) → ElementRef`（M7-14；facade `addElement` 分派）
    #[wasm_bindgen(js_name = addCorotBeam2D)]
    pub fn add_corot_beam2d_el(&self, el: &CorotationalBeam2D) -> Result<ElementRef, JsValue> {
        let tag = self
            .inner
            .borrow_mut()
            .add_corot_beam2d_with_mass(el.i, el.j, el.a, el.e, el.iz, el.rho, el.consistent)
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addBeam3D(new ElasticBeamColumn3D({...})) → ElementRef`（M2-06；facade `addElement` 分派）
    #[wasm_bindgen(js_name = addBeam3D)]
    pub fn add_beam3d_el(&self, el: &ElasticBeamColumn3D) -> Result<ElementRef, JsValue> {
        let tag = self
            .inner
            .borrow_mut()
            .add_beam3d_with_mass(
                el.i,
                el.j,
                el.a,
                el.e,
                el.g,
                el.jt,
                el.iy,
                el.iz,
                el.vecxz,
                el.rho,
                el.consistent,
            )
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addZeroLengthSection(iNode, jNode, section) → ElementRef`（facade `addElement` 按 kind 分派）
    ///
    /// `section`：`{ kind: "FiberSection", patches: [...], layers: [...] }`（`RectPatch` / `StraightLayer`）。
    #[wasm_bindgen(js_name = addZeroLengthSection)]
    pub fn add_zero_length_section_el(
        &self,
        i: &Node,
        j: &Node,
        section: JsValue,
    ) -> Result<ElementRef, JsValue> {
        let sec = parse_fiber_section(&section).map_err(to_js_err)?;
        let tag = self
            .inner
            .borrow_mut()
            .add_zero_length_section(i.tag, j.tag, Box::new(sec))
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addTwoNodeLink(iNode, jNode, materials, orientation?, vecxz?) → ElementRef`（M7-11；
    /// facade `addElement(new TwoNodeLink({...}))` 分派）。
    ///
    /// `materials`：数组（长度 1..=ndf；元素为单轴材料规格或 `null`/`undefined` 不耦合）+
    /// 至少一个非空；`orientation`：`[ux, uy]`（2D）/ `[ux, uy, uz]`（3D）；`vecxz` 仅 3D
    /// （`[vx, vy, vz]`；2D 传 `vecxz` → `badArgs`）。
    #[wasm_bindgen(js_name = addTwoNodeLink)]
    pub fn add_two_node_link_el(
        &self,
        i: &Node,
        j: &Node,
        materials: JsValue,
        orientation: JsValue,
        vecxz: JsValue,
    ) -> Result<ElementRef, JsValue> {
        let (ndm, ndf) = {
            let b = self.inner.borrow();
            (b.domain.ndm, b.domain.ndf)
        };
        let mats = parse_two_node_link_materials(&materials, ndf).map_err(to_js_err)?;
        let orient = if orientation.is_null() || orientation.is_undefined() {
            None
        } else {
            let v =
                two_node_link_vec(&orientation, "TwoNodeLink orientation").map_err(to_js_err)?;
            if v.len() != ndm {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "TwoNodeLink: orientation must have {ndm} components, got {}",
                    v.len()
                ))));
            }
            Some(v)
        };
        let vec = if vecxz.is_null() || vecxz.is_undefined() {
            None
        } else {
            if ndm != 3 {
                return Err(to_js_err(FeaError::bad_args(
                    "TwoNodeLink: vecxz is only valid for 3D models",
                )));
            }
            let v = two_node_link_vec(&vecxz, "TwoNodeLink vecxz").map_err(to_js_err)?;
            if v.len() != 3 {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "TwoNodeLink: vecxz must have 3 components, got {}",
                    v.len()
                ))));
            }
            Some([v[0], v[1], v[2]])
        };
        let tag = self
            .inner
            .borrow_mut()
            .add_two_node_link(i.tag, j.tag, mats, orient.as_deref(), vec)
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addElement({ kind: "<插件单元名>", nodes: [Node, Node], ...参数 })`（M6-03；facade
    /// `addElement` 仅对已注册 WASM 插件单元 kind 分派到本方法）。
    #[wasm_bindgen(js_name = "__addPluginElement")]
    pub fn add_plugin_element(&self, spec: JsValue) -> Result<ElementRef, JsValue> {
        let tag = self.add_plugin_element_inner(&spec).map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addDispBeam2D(iNode, jNode, section, integration, transform, mass?) → ElementRef`（M2-04；facade 分派）
    ///
    /// `section`：`FiberSection` 数据对象；`integration`：`Legendre`/`Lobatto`（wasm 类）或 `null`（默认
    /// `Legendre{points:3}`）；`mass`（M3-07，可选）：`{ rho?, consistent? }`，缺省/`null` → 无质量。
    #[wasm_bindgen(js_name = addDispBeam2D)]
    pub fn add_disp_beam2d_el(
        &self,
        i: &Node,
        j: &Node,
        section: JsValue,
        integration: JsValue,
        transform: JsValue,
        mass: Option<JsValue>,
    ) -> Result<ElementRef, JsValue> {
        let sec = parse_fiber_section(&section).map_err(to_js_err)?;
        let rule = parse_integration(&integration).map_err(to_js_err)?;
        let pdelta = parse_pdelta(&transform).map_err(to_js_err)?;
        let (rho, consistent) = match &mass {
            None => (0.0, false),
            Some(m) => parse_mass_options(m, "DispBeamColumn2D").map_err(to_js_err)?,
        };
        let tag = self
            .inner
            .borrow_mut()
            .add_disp_beam2d_with_mass(i.tag, j.tag, Box::new(sec), rule, pdelta, rho, consistent)
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addForceBeam2D(iNode, jNode, section, integration, transform, mass?) → ElementRef`（M2-05b；facade 分派）
    ///
    /// `section`：`FiberSection`；`integration`：`Legendre`/`Lobatto` 或 `null`（默认 `Lobatto{points:3}`）；
    /// `transform`：`null`/`Linear2D`/`PDelta2D`；`mass`（M3-07，可选）：`{ rho?, consistent? }`。
    #[wasm_bindgen(js_name = addForceBeam2D)]
    pub fn add_force_beam2d_el(
        &self,
        i: &Node,
        j: &Node,
        section: JsValue,
        integration: JsValue,
        transform: JsValue,
        mass: Option<JsValue>,
    ) -> Result<ElementRef, JsValue> {
        let sec = parse_fiber_section(&section).map_err(to_js_err)?;
        let rule = if integration.is_undefined() || integration.is_null() {
            IntegrationRule::Lobatto { points: 3 }
        } else {
            parse_integration(&integration).map_err(to_js_err)?
        };
        let pdelta = parse_pdelta(&transform).map_err(to_js_err)?;
        let (rho, consistent) = match &mass {
            None => (0.0, false),
            Some(m) => parse_mass_options(m, "ForceBeamColumn2D").map_err(to_js_err)?,
        };
        let tag = self
            .inner
            .borrow_mut()
            .add_force_beam2d_with_mass(i.tag, j.tag, Box::new(sec), rule, pdelta, rho, consistent)
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addFourNodeQuad(new FourNodeQuad({...})) → ElementRef`（M4-01；facade 分派）
    #[wasm_bindgen(js_name = addFourNodeQuad)]
    pub fn add_four_node_quad_el(&self, el: &FourNodeQuad) -> Result<ElementRef, JsValue> {
        let mat = el.mat.build().map_err(to_js_err)?;
        let tag = self
            .inner
            .borrow_mut()
            .add_four_node_quad(el.nodes, el.thickness, el.stress_form, mat)
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addTri31(new Tri31({...})) → ElementRef`（M4-01；facade 分派）
    #[wasm_bindgen(js_name = addTri31)]
    pub fn add_tri31_el(&self, el: &Tri31) -> Result<ElementRef, JsValue> {
        let mat = el.mat.build().map_err(to_js_err)?;
        let tag = self
            .inner
            .borrow_mut()
            .add_tri31(el.nodes, el.thickness, el.stress_form, mat)
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addSSPquad(new SSPquad({...})) → ElementRef`（M4-02；facade 分派）
    #[wasm_bindgen(js_name = addSSPquad)]
    pub fn add_ssp_quad_el(&self, el: &SSPquad) -> Result<ElementRef, JsValue> {
        let mat = el.mat.build().map_err(to_js_err)?;
        let tag = self
            .inner
            .borrow_mut()
            .add_ssp_quad(el.nodes, el.thickness, el.stress_form, mat)
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addBrick(new Brick({...})) → ElementRef`（M4-02；facade 分派）
    #[wasm_bindgen(js_name = addBrick)]
    pub fn add_brick_el(&self, el: &Brick) -> Result<ElementRef, JsValue> {
        let mat = el.mat.build().map_err(to_js_err)?;
        let tag = self
            .inner
            .borrow_mut()
            .add_brick(el.nodes, mat)
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addSSPbrick(new SSPbrick({...})) → ElementRef`（M4-02；facade 分派）
    #[wasm_bindgen(js_name = addSSPbrick)]
    pub fn add_ssp_brick_el(&self, el: &SSPbrick) -> Result<ElementRef, JsValue> {
        let mat = el.mat.build().map_err(to_js_err)?;
        let tag = self
            .inner
            .borrow_mut()
            .add_ssp_brick(el.nodes, mat)
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.addShellMITC4(new ShellMITC4({...})) → ElementRef`（M4-03；facade 分派）
    #[wasm_bindgen(js_name = addShellMITC4)]
    pub fn add_shell_mitc4_el(&self, el: &ShellMITC4) -> Result<ElementRef, JsValue> {
        let tag = self
            .inner
            .borrow_mut()
            .add_shell_mitc4(el.nodes, el.section.clone())
            .map_err(to_js_err)?;
        Ok(ElementRef {
            model: Rc::clone(&self.inner),
            tag,
        })
    }

    /// `m.rigidDiaphragm({ direction: 1|2|3|"x"|"y"|"z", master: Node, nodes: Node[] }) → void`（M4-03）
    #[wasm_bindgen(js_name = rigidDiaphragm)]
    pub fn rigid_diaphragm(&self, opts: JsValue) -> Result<(), JsValue> {
        check_opts_keys(&opts, "rigidDiaphragm", &["direction", "master", "nodes"])
            .map_err(to_js_err)?;
        let dir_js = get_prop(&opts, "direction").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "rigidDiaphragm: option \"direction\" is required",
            ))
        })?;
        let direction: usize = if let Some(s) = dir_js.as_string() {
            match s.as_str() {
                "x" => 1,
                "y" => 2,
                "z" => 3,
                other => {
                    return Err(to_js_err(FeaError::bad_args(format!(
                        "rigidDiaphragm: unknown direction {other:?} (expected 1|2|3 or \"x\"|\"y\"|\"z\")"
                    ))))
                }
            }
        } else if let Some(f) = dir_js.as_f64() {
            if !f.is_finite() {
                return Err(to_js_err(FeaError::NonFinite(format!(
                    "rigidDiaphragm: direction = {f}"
                ))));
            }
            if f.fract() != 0.0 || !(1.0..=3.0).contains(&f) {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "rigidDiaphragm: direction must be 1, 2 or 3, got {f}"
                ))));
            }
            f as usize
        } else {
            return Err(to_js_err(FeaError::bad_args(
                "rigidDiaphragm: direction must be 1|2|3 or \"x\"|\"y\"|\"z\"",
            )));
        };
        let master_js = get_prop(&opts, "master").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "rigidDiaphragm: option \"master\" is required",
            ))
        })?;
        let master = node_tag_from(&master_js, "rigidDiaphragm: master").map_err(to_js_err)?;
        let nodes_js = get_prop(&opts, "nodes").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "rigidDiaphragm: option \"nodes\" is required",
            ))
        })?;
        if !js_sys::Array::is_array(&nodes_js) {
            return Err(to_js_err(FeaError::bad_args(
                "rigidDiaphragm: nodes must be an array of Node handles",
            )));
        }
        let arr = js_sys::Array::from(&nodes_js);
        if arr.length() == 0 {
            return Err(to_js_err(FeaError::bad_args(
                "rigidDiaphragm: nodes must contain at least one slave node",
            )));
        }
        let mut tags = Vec::with_capacity(arr.length() as usize);
        for (i, x) in arr.iter().enumerate() {
            tags.push(
                node_tag_from(&x, &format!("rigidDiaphragm: nodes[{i}]")).map_err(to_js_err)?,
            );
        }
        self.inner
            .borrow_mut()
            .rigid_diaphragm(direction, master, &tags)
            .map_err(to_js_err)
    }

    /// `m.equalDOF(masterNode, slaveNode, dofs, opts?) → void`（M7-09；M7-15 增可选 `opts`；
    /// `dofs` 为 **1-based** 整数数组，非空、每项在 `1..=ndf`；从节点这些 dof 与主节点同号 dof 相等）。
    /// - `opts`：`{ method?: "transformation" | "penalty", alpha?: number }`；省略 / `undefined` / `null` /
    ///   `{}` → 变换法；`method:"penalty"` 时 `alpha` 缺省 `1e8`（有限且 `> 0`；非数/`<=0` → `badArgs`，
    ///   `NaN`/±Infinity → `nonFinite`）；未知键 / 非对象 / 数组 / 非法 method / transform 带 alpha → `badArgs`。
    /// - 缺失 / 非 Node 句柄 / 非数组 / 空 / 非数 / 非整数 / 越界 → FeaError("badArgs")；
    /// - `NaN` / `±Infinity` → FeaError("nonFinite")（与 `fix`/`nodalLoad` 的 dof 解析一致）；
    /// - 语义校验（节点存在 / 自约束 / 重复 dof / 同一从 dof 重复约束 / 方法混用）由 Rust 侧 `Domain`。
    #[wasm_bindgen(js_name = equalDOF)]
    pub fn equal_dof(
        &self,
        master: Option<JsValue>,
        slave: Option<JsValue>,
        dofs: Option<JsValue>,
        opts: Option<JsValue>,
    ) -> Result<(), JsValue> {
        let master_js = match master {
            Some(v) if !v.is_undefined() && !v.is_null() => v,
            _ => {
                return Err(to_js_err(FeaError::bad_args(
                    "equalDOF: master node is required (1st argument must be a Node handle)",
                )))
            }
        };
        let slave_js = match slave {
            Some(v) if !v.is_undefined() && !v.is_null() => v,
            _ => {
                return Err(to_js_err(FeaError::bad_args(
                    "equalDOF: slave node is required (2nd argument must be a Node handle)",
                )))
            }
        };
        let dofs_js = match dofs {
            Some(v) if !v.is_undefined() && !v.is_null() => v,
            _ => {
                return Err(to_js_err(FeaError::bad_args(
                    "equalDOF: dofs is required (3rd argument must be an array of 1-based dof indices, e.g. [1, 2])",
                )))
            }
        };
        let master = node_tag_from(&master_js, "equalDOF: master").map_err(to_js_err)?;
        let slave = node_tag_from(&slave_js, "equalDOF: slave").map_err(to_js_err)?;
        if !js_sys::Array::is_array(&dofs_js) {
            return Err(to_js_err(FeaError::bad_args(
                "equalDOF: dofs must be an array of 1-based dof indices (e.g. [1, 2])",
            )));
        }
        let arr = js_sys::Array::from(&dofs_js);
        if arr.length() == 0 {
            return Err(to_js_err(FeaError::bad_args(
                "equalDOF: dofs must contain at least one 1-based dof index",
            )));
        }
        let ndf = self.inner.borrow().domain.ndf;
        let mut zero_based: Vec<usize> = Vec::with_capacity(arr.length() as usize);
        for (i, x) in arr.iter().enumerate() {
            let f = match x.as_f64() {
                Some(f) => f,
                None => {
                    return Err(to_js_err(FeaError::bad_args(format!(
                    "equalDOF: dofs[{i}] must be a 1-based integer dof index in 1..={ndf} (got {})",
                    if x.is_string() {
                        "a string"
                    } else {
                        "a non-number"
                    }
                ))))
                }
            };
            if !f.is_finite() {
                return Err(to_js_err(FeaError::NonFinite(format!(
                    "equalDOF: dofs[{i}] = {f}"
                ))));
            }
            if f.fract() != 0.0 || f < 1.0 || f > ndf as f64 {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "equalDOF: dofs[{i}] = {f} must be a 1-based integer dof index in 1..={ndf}"
                ))));
            }
            zero_based.push(f as usize - 1);
        }
        let method = parse_constraint_opts(opts, "equalDOF").map_err(to_js_err)?;
        self.inner
            .borrow_mut()
            .equal_dof_with(master, slave, &zero_based, method)
            .map_err(to_js_err)
    }

    /// `m.rigidLink("bar" | "beam", masterNode, slaveNode, opts?) → void`（M7-09；M7-15 增可选 `opts`）
    /// - `"bar"`：从节点全部平动 dof = 主节点，转动不约束；
    /// - `"beam"`：从节点全部 dof 按主节点刚体运动学（2D `ndm=2, ndf=3`；3D `ndm=3, ndf=6`；
    ///   `ndf=2` → FeaError("badArgs")）；
    /// - `opts` 同 `equalDOF`（`{ method?: "transformation" | "penalty", alpha?: number }`）；
    /// - 类型非字符串 / 未知字符串 / 缺失参数 / 非 Node 句柄 → FeaError("badArgs")。
    #[wasm_bindgen(js_name = rigidLink)]
    pub fn rigid_link(
        &self,
        kind: Option<JsValue>,
        master: Option<JsValue>,
        slave: Option<JsValue>,
        opts: Option<JsValue>,
    ) -> Result<(), JsValue> {
        let kind_js = match kind {
            Some(v) if !v.is_undefined() && !v.is_null() => v,
            _ => {
                return Err(to_js_err(FeaError::bad_args(
                    "rigidLink: type is required (1st argument must be \"bar\" or \"beam\")",
                )))
            }
        };
        let ty = match kind_js.as_string() {
            Some(s) => s,
            None => {
                return Err(to_js_err(FeaError::bad_args(
                    "rigidLink: type must be the string \"bar\" or \"beam\"",
                )))
            }
        };
        let kind = match ty.as_str() {
            "bar" => RigidLinkKind::Bar,
            "beam" => RigidLinkKind::Beam,
            other => {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "rigidLink: unknown type {other:?} (expected \"bar\" or \"beam\")"
                ))))
            }
        };
        let master_js = match master {
            Some(v) if !v.is_undefined() && !v.is_null() => v,
            _ => {
                return Err(to_js_err(FeaError::bad_args(
                    "rigidLink: master node is required (2nd argument must be a Node handle)",
                )))
            }
        };
        let slave_js = match slave {
            Some(v) if !v.is_undefined() && !v.is_null() => v,
            _ => {
                return Err(to_js_err(FeaError::bad_args(
                    "rigidLink: slave node is required (3rd argument must be a Node handle)",
                )))
            }
        };
        let master = node_tag_from(&master_js, "rigidLink: master").map_err(to_js_err)?;
        let slave = node_tag_from(&slave_js, "rigidLink: slave").map_err(to_js_err)?;
        let method = parse_constraint_opts(opts, "rigidLink").map_err(to_js_err)?;
        self.inner
            .borrow_mut()
            .rigid_link_with(kind, master, slave, method)
            .map_err(to_js_err)
    }

    /// `m.imposedMotion({ node, dof, series }) → void`（M7-10；规定节点位移时程）
    ///
    /// - `node`：`Node` 句柄；`dof`：**1-based** 整数 `1..=ndf`；`series`：`LinearSeries` / `ConstantSeries` /
    ///   `Path` / `Trig`（复用既有 series 解析；`factor_at(t)` 即规定位移值，`t` 为步末伪时间）。
    /// - 未知键 / 缺项 / 非对象 / 非 Node 句柄 / dof 非整数或在 `1..=ndf` 外 / 非法 series → `badArgs`；
    ///   dof 为 `NaN` / `±Infinity` → `nonFinite`；节点不存在 / dof 越界 / 重复 `(node, dof)` / 该 dof 已被
    ///   `rigidDiaphragm`/`equalDOF`/`rigidLink` 约束 → `badArgs`；模型存在主从约束 → `unimplemented`。
    /// - 仅静力 `LoadControl`（`Linear` / `NewtonRaphson` / `ModifiedNewton` / 四新算法）；其余路径 → `unimplemented`。
    #[wasm_bindgen(js_name = imposedMotion)]
    pub fn imposed_motion(&self, opts: Option<JsValue>) -> Result<(), JsValue> {
        let opts = match opts {
            Some(v) if !v.is_undefined() && !v.is_null() => v,
            _ => {
                return Err(to_js_err(FeaError::bad_args(
                    "imposedMotion: options object is required ({ node, dof, series })",
                )))
            }
        };
        check_opts_keys(&opts, "imposedMotion", &["node", "dof", "series"]).map_err(to_js_err)?;
        let node_js = get_prop(&opts, "node").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "imposedMotion: option \"node\" is required (Node handle)",
            ))
        })?;
        let dof_js = get_prop(&opts, "dof").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "imposedMotion: option \"dof\" is required (1-based dof index)",
            ))
        })?;
        let series_js = get_prop(&opts, "series").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "imposedMotion: option \"series\" is required (LinearSeries / ConstantSeries / Path / Trig)",
            ))
        })?;
        let node = node_tag_from(&node_js, "imposedMotion: node").map_err(to_js_err)?;
        let ndf = self.inner.borrow().domain.ndf;
        let f = match dof_js.as_f64() {
            Some(f) => f,
            None => {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "imposedMotion: dof must be a 1-based integer in 1..={ndf} (got {})",
                    if dof_js.is_string() {
                        "a string"
                    } else {
                        "a non-number"
                    }
                ))))
            }
        };
        if !f.is_finite() {
            return Err(to_js_err(FeaError::NonFinite(format!(
                "imposedMotion: dof = {f}"
            ))));
        }
        if f.fract() != 0.0 || f < 1.0 || f > ndf as f64 {
            return Err(to_js_err(FeaError::bad_args(format!(
                "imposedMotion: dof = {f} must be a 1-based integer in 1..={ndf}"
            ))));
        }
        let series = series_from_js(&series_js, "imposedMotion")?;
        self.inner
            .borrow_mut()
            .imposed_motion(node, f as usize - 1, series)
            .map_err(to_js_err)
    }

    /// `m.plainPattern(series?) → PlainPattern`
    ///
    /// `series` 可选：`new LinearSeries({factor?})`（默认）/ `ConstantSeries` / `Path` / `Trig`。
    #[wasm_bindgen(js_name = plainPattern)]
    pub fn plain_pattern(&self, series: Option<JsValue>) -> Result<PlainPattern, JsValue> {
        let index = {
            let mut inner = self.inner.borrow_mut();
            match series {
                None => inner.plain_pattern(),
                Some(v) if v.is_undefined() || v.is_null() => inner.plain_pattern(),
                Some(v) => inner.plain_pattern_with(series_from_js(&v, "plainPattern")?),
            }
        };
        Ok(PlainPattern {
            model: Rc::clone(&self.inner),
            index,
        })
    }

    /// `m.analysis("static" | "transient", opts?) → Analysis`
    ///
    /// - `"static"`：`opts = { solver?, integrator?: LoadControl | DisplacementControl | ArcLength | MinUnbalDispNorm, algorithm? }`（默认 `LoadControl(1)`）
    /// - `"transient"`：`opts = { dt, solver?, integrator?: Newmark | HHT | TRBDF2, algorithm? }`（`dt` 必填、`> 0`；默认 `new Newmark()`）
    /// - `opts.algorithm` 默认：普通静力/时程路径为 `Linear`；`ArcLength` / `MinUnbalDispNorm` **未显式给出**
    ///   时默认 `NewtonRaphson { tol: 1e-10, maxIter: 30 }`（显式 `Linear` → `badArgs`，M7-01 修订；
    ///   `ArcLength` 仅支持 `NewtonRaphson` / `ModifiedNewton`，四种 M7-04 新算法 → `badArgs`，
    ///   `MinUnbalDispNorm` 支持六种非线性算法）
    /// - 未知选项键 → `badArgs`；`numberer` / `constraints` 识别但未实现 → `unimplemented`（不静默忽略）
    #[wasm_bindgen(js_name = analysis)]
    pub fn analysis(&self, kind: &str, opts: Option<JsValue>) -> Result<Analysis, JsValue> {
        if kind != "static" && kind != "transient" {
            return Err(to_js_err(FeaError::Unimplemented(format!(
                "analysis type {kind:?}: only \"static\" and \"transient\" are supported"
            ))));
        }
        let is_transient = kind == "transient";
        let mut solver = SolverKind::BandGeneral;
        let mut static_integrator: Option<Integrator> = None;
        let mut reset_min_unbal = false;
        let mut saw_transient_integrator: Option<&'static str> = None;
        let mut transient_integrator = TransientIntegrator::default();
        let mut dt: Option<f64> = None;
        let mut algorithm = Algorithm::Linear;
        let mut algorithm_explicit = false;
        let (ndm, ndf) = {
            let b = self.inner.borrow();
            (b.domain.ndm, b.domain.ndf)
        };
        if let Some(o) = opts {
            if !o.is_undefined() && !o.is_null() {
                // 白名单：未知选项 → badArgs（不静默忽略）；numberer / constraints 识别但未实现 → unimplemented
                let obj: &js_sys::Object = o.unchecked_ref();
                for k in js_sys::Object::keys(obj).iter() {
                    if let Some(key) = k.as_string() {
                        let known = match key.as_str() {
                            "solver" | "integrator" | "algorithm" | "numberer" | "constraints" => {
                                true
                            }
                            "dt" => is_transient,
                            _ => false,
                        };
                        if !known {
                            if key == "dt" {
                                return Err(to_js_err(FeaError::bad_args(
                                    "analysis: option \"dt\" is only valid for transient analysis",
                                )));
                            }
                            return Err(to_js_err(FeaError::bad_args(format!(
                                "analysis: unknown option {key:?} (supported: solver, integrator, algorithm{})",
                                if is_transient { ", dt" } else { "" }
                            ))));
                        }
                    }
                }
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
                                "analysis: integrator must be an integrator instance (new LoadControl(...) / new Newmark(...))",
                            ))
                        })?;
                    match k.as_str() {
                        "LoadControl" => {
                            let step = opt_f64(&integ, "stepSize")
                                .map_err(to_js_err)?
                                .unwrap_or(1.0);
                            if !step.is_finite() {
                                return Err(to_js_err(FeaError::NonFinite(format!(
                                    "LoadControl: stepSize = {step}"
                                ))));
                            }
                            if step == 0.0 {
                                return Err(to_js_err(FeaError::bad_args(
                                    "LoadControl: stepSize must be non-zero",
                                )));
                            }
                            static_integrator = Some(Integrator::LoadControl { step });
                        }
                        "DisplacementControl" => {
                            let (node, dof, step) =
                                parse_disp_ctl(&integ, ndm, ndf).map_err(to_js_err)?;
                            self.inner.borrow().domain.node(node).map_err(to_js_err)?;
                            static_integrator =
                                Some(Integrator::DisplacementControl { node, dof, step });
                        }
                        "ArcLength" => {
                            let step = parse_arc_length_js(&integ).map_err(to_js_err)?;
                            static_integrator = Some(Integrator::ArcLength { step });
                        }
                        "MinUnbalDispNorm" => {
                            let (dlambda1, jd, min_lambda, max_lambda) =
                                parse_min_unbal_js(&integ).map_err(to_js_err)?;
                            static_integrator = Some(Integrator::MinUnbalDispNorm {
                                dlambda1,
                                jd,
                                min_lambda,
                                max_lambda,
                            });
                            reset_min_unbal = true;
                        }
                        "Newmark" => {
                            require_integrator_instance(&integ, CLASS_NEWMARK, "new Newmark(...)")
                                .map_err(to_js_err)?;
                            let g = opt_f64(&integ, "gamma").map_err(to_js_err)?.unwrap_or(0.5);
                            let b = opt_f64(&integ, "beta").map_err(to_js_err)?.unwrap_or(0.25);
                            let nm = CoreNewmark::new(g, b).map_err(to_js_err)?;
                            transient_integrator = TransientIntegrator::Newmark(nm);
                            saw_transient_integrator = Some("Newmark");
                        }
                        "HHT" => {
                            require_integrator_instance(&integ, CLASS_HHT, "new HHT(...)")
                                .map_err(to_js_err)?;
                            let a = opt_f64(&integ, "alpha").map_err(to_js_err)?.unwrap_or(0.9);
                            let h = CoreHht::new(a).map_err(to_js_err)?;
                            transient_integrator = TransientIntegrator::Hht(h);
                            saw_transient_integrator = Some("HHT");
                        }
                        "TRBDF2" => {
                            require_integrator_instance(&integ, CLASS_TRBDF2, "new TRBDF2()")
                                .map_err(to_js_err)?;
                            transient_integrator = TransientIntegrator::Trbdf2(feajs_api::Trbdf2);
                            saw_transient_integrator = Some("TRBDF2");
                        }
                        "GeneralizedAlpha" => {
                            require_integrator_instance(
                                &integ,
                                CLASS_GENERALIZED_ALPHA,
                                "new GeneralizedAlpha(...)",
                            )
                            .map_err(to_js_err)?;
                            // 实例 getter 导出全部参数（单/双参数模式均给出 alphaM/alphaF/gamma/beta）；
                            // 由这些一致值重建（与构造器同一校验规则），避免把派生 rhoInf 与 alphaM/alphaF 同传。
                            let opts = GeneralizedAlphaOptions {
                                rho_inf: None,
                                alpha_m: opt_f64(&integ, "alphaM").map_err(to_js_err)?,
                                alpha_f: opt_f64(&integ, "alphaF").map_err(to_js_err)?,
                                gamma: opt_f64(&integ, "gamma").map_err(to_js_err)?,
                                beta: opt_f64(&integ, "beta").map_err(to_js_err)?,
                            };
                            let ga = CoreGeneralizedAlpha::new(opts).map_err(to_js_err)?;
                            transient_integrator = TransientIntegrator::GeneralizedAlpha(ga);
                            saw_transient_integrator = Some("GeneralizedAlpha");
                        }
                        "ExplicitDifference" => {
                            require_integrator_instance(
                                &integ,
                                CLASS_EXPLICIT_DIFFERENCE,
                                "new ExplicitDifference()",
                            )
                            .map_err(to_js_err)?;
                            transient_integrator =
                                TransientIntegrator::ExplicitDifference(CoreExplicitDifference);
                            saw_transient_integrator = Some("ExplicitDifference");
                        }
                        other => {
                            return Err(to_js_err(FeaError::bad_args(format!(
                                "analysis: unknown integrator kind {other:?}"
                            ))));
                        }
                    }
                }
                if let Some(alg) = get_prop(&o, "algorithm") {
                    algorithm_explicit = true;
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
                        "NewtonLineSearch" | "Broyden" | "BFGS" | "KrylovNewton" => {
                            // M7-04：必须由对应 wasm 类构造（裸对象 {kind:"..."} 保持旧行为 → unimplemented）
                            algorithm = parse_new_algorithm_instance(k.as_str(), &alg)
                                .map_err(to_js_err)?;
                        }
                        other => {
                            return Err(to_js_err(FeaError::bad_args(format!(
                                "analysis: unknown algorithm kind {other:?}"
                            ))));
                        }
                    }
                }
                if let Some(d) = get_prop(&o, "dt") {
                    let v = d.as_f64().ok_or_else(|| {
                        to_js_err(FeaError::bad_args("analysis: dt must be a finite number"))
                    })?;
                    if !v.is_finite() {
                        return Err(to_js_err(FeaError::NonFinite(format!(
                            "analysis: dt = {v}"
                        ))));
                    }
                    if v <= 0.0 {
                        return Err(to_js_err(FeaError::bad_args(format!(
                            "analysis: dt must be > 0, got {v}"
                        ))));
                    }
                    dt = Some(v);
                }
                // 不静默忽略尚未实现的选项
                for key in ["numberer", "constraints"] {
                    if get_prop(&o, key).is_some() {
                        return Err(to_js_err(FeaError::Unimplemented(format!(
                            "analysis option {key:?}: not implemented yet (plain numbering + plain constraints only)"
                        ))));
                    }
                }
            }
        }
        if is_transient && is_m7_04_algorithm(algorithm) {
            return Err(to_js_err(FeaError::Unimplemented(
                "transient analysis supports algorithm Linear / NewtonRaphson / ModifiedNewton only (M7-04 algorithms are static-only)"
                    .to_string(),
            )));
        }
        let flow = if is_transient {
            if static_integrator.is_some() {
                return Err(to_js_err(FeaError::bad_args(
                    "analysis: transient requires a Newmark / HHT / TRBDF2 / GeneralizedAlpha / ExplicitDifference integrator (not LoadControl / DisplacementControl)",
                )));
            }
            let dt = dt.ok_or_else(|| {
                to_js_err(FeaError::bad_args(
                    "analysis: transient requires option \"dt\" (time step > 0)",
                ))
            })?;
            AnalysisKind::Transient {
                dt,
                integrator: transient_integrator,
            }
        } else {
            if let Some(kind) = saw_transient_integrator {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "analysis: static requires a static integrator (LoadControl / DisplacementControl / ArcLength / MinUnbalDispNorm), got {kind}"
                ))));
            }
            AnalysisKind::Static {
                integrator: static_integrator.unwrap_or(Integrator::LoadControl { step: 1.0 }),
            }
        };
        if !is_transient {
            // M7-01 修订：ArcLength / MinUnbalDispNorm 需要迭代算法 —— 未显式给 algorithm 时默认
            // NewtonRaphson（tol=1e-10, maxIter=30，与 new NewtonRaphson() 默认一致）；显式 Linear
            // 在 analysis 构造期即拒绝（Rust run_* 亦拒绝，双重防护）。
            match static_integrator {
                Some(Integrator::ArcLength { .. }) => {
                    if algorithm_explicit && matches!(algorithm, Algorithm::Linear) {
                        return Err(to_js_err(FeaError::bad_args(
                            "ArcLength requires a nonlinear algorithm (NewtonRaphson / ModifiedNewton); explicit Linear is not supported",
                        )));
                    }
                    if algorithm_explicit && is_m7_04_algorithm(algorithm) {
                        return Err(to_js_err(FeaError::bad_args(
                            "ArcLength supports only NewtonRaphson/ModifiedNewton (NewtonLineSearch / Broyden / BFGS / KrylovNewton are not supported with ArcLength)",
                        )));
                    }
                    if !algorithm_explicit {
                        algorithm = Algorithm::NewtonRaphson {
                            tol: 1e-10,
                            max_iter: 30,
                        };
                    }
                }
                Some(Integrator::MinUnbalDispNorm { .. }) => {
                    if algorithm_explicit && matches!(algorithm, Algorithm::Linear) {
                        return Err(to_js_err(FeaError::bad_args(
                            "MinUnbalDispNorm requires a nonlinear algorithm (NewtonRaphson / ModifiedNewton / NewtonLineSearch / Broyden / BFGS / KrylovNewton); explicit Linear is not supported",
                        )));
                    }
                    if !algorithm_explicit {
                        algorithm = Algorithm::NewtonRaphson {
                            tol: 1e-10,
                            max_iter: 30,
                        };
                    }
                }
                _ => {}
            }
        }
        if reset_min_unbal {
            // 新 analysis 的 MinUnbalDispNorm 首步从 dlambda1 重新开始（M7-01）
            self.inner.borrow_mut().reset_min_unbal();
        }
        Ok(Analysis {
            model: Rc::clone(&self.inner),
            solver,
            algorithm,
            flow,
            iterations_hist: Vec::new(),
            norms_hist: Vec::new(),
        })
    }

    /// `m.rayleigh({ alphaM?, betaK?, betaKinit?, betaKcomm? })` — Rayleigh 阻尼（M3-01/M3-05）
    /// `C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c`（`K_t` 当前切线；`K_0` 段首切线；
    /// `K_c` 上一收敛步切线；缺省 0）。
    #[wasm_bindgen(js_name = rayleigh)]
    pub fn rayleigh(&self, opts: JsValue) -> Result<(), JsValue> {
        if opts.is_undefined() || opts.is_null() {
            return Err(to_js_err(FeaError::bad_args(
                "rayleigh: options object required (e.g. { alphaM: 0.1, betaK: 0.01 })",
            )));
        }
        if !opts.is_object() {
            return Err(to_js_err(FeaError::bad_args(
                "rayleigh: options must be an object (e.g. { alphaM: 0.1, betaK: 0.01 })",
            )));
        }
        let obj: &js_sys::Object = opts.unchecked_ref();
        for k in js_sys::Object::keys(obj).iter() {
            if let Some(key) = k.as_string() {
                let known = matches!(key.as_str(), "alphaM" | "betaK" | "betaKinit" | "betaKcomm");
                if !known {
                    return Err(to_js_err(FeaError::bad_args(format!(
                        "rayleigh: unknown option {key:?} (supported: alphaM, betaK, betaKinit, betaKcomm)"
                    ))));
                }
            }
        }
        let alpha = opt_f64(&opts, "alphaM").map_err(to_js_err)?.unwrap_or(0.0);
        let beta = opt_f64(&opts, "betaK").map_err(to_js_err)?.unwrap_or(0.0);
        let beta_init = opt_f64(&opts, "betaKinit")
            .map_err(to_js_err)?
            .unwrap_or(0.0);
        let beta_comm = opt_f64(&opts, "betaKcomm")
            .map_err(to_js_err)?
            .unwrap_or(0.0);
        let r = CoreRayleigh::new(alpha, beta, beta_init, beta_comm).map_err(to_js_err)?;
        self.inner
            .borrow_mut()
            .set_rayleigh_full(r.alpha_m, r.beta_k, r.beta_k_init, r.beta_k_comm)
            .map_err(to_js_err)
    }

    /// `m.modalDamping({ ratios: [[modeIndex, zeta], ...] })` — 模态阻尼（M7-08）
    ///
    /// `C = M Φ diag(2 ζ_i ω_i) Φᵀ M`：`Φ` / `ω` 取自**调用时刻**当前切线 `K` 与质量 `M` 的前
    /// `max_mode+1` 阶 M-归一自由 dof 振型（与 `m.eigen()` 同源，只读不改模型状态；之后材料屈服 /
    /// 模型改动**不自动更新**，需重新调用）。`ratios` = 非空 `[modeIndex, zeta]` 对数组：
    /// - `modeIndex` 0-based 模态序号（非负整数，`< 自由 dof 数`）；同一 mode 不得重复；
    /// - `zeta` ∈ `[0, 1)`（`0` 允许无阻尼；`>= 1` → `badArgs`）；NaN/±Inf → `nonFinite`。
    ///
    /// 与 `m.rayleigh(...)` **互斥**（后设置者生效：调用本方法清空 Rayleigh 4 项与 `K_0`/`K_c` 缓存；
    /// 调用 `m.rayleigh(...)` 清空模态阻尼）。仅 `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` 支持
    /// （`ExplicitDifference` → `badArgs`，`run(0)` 也校验）；启用期间 `toJSON()` / `saveBinary()` →
    /// `unimplemented`（先 `m.clearModalDamping()`）。未知键 / `ratios` 缺失或非法 → `badArgs`；
    /// `K` 非正定 / `M` 全零 / 特征值不足 / 无自由 dof → `badArgs`；`rigidDiaphragm` → `unimplemented`。
    #[wasm_bindgen(js_name = modalDamping)]
    pub fn modal_damping(&self, opts: JsValue) -> Result<(), JsValue> {
        let ratios = parse_modal_damping_ratios(&opts).map_err(to_js_err)?;
        self.inner
            .borrow_mut()
            .set_modal_damping(&ratios)
            .map_err(to_js_err)
    }

    /// `m.clearModalDamping()` — 清除模态阻尼（M7-08）：回到默认（无阻尼 / 可再用 `m.rayleigh(...)`）；
    /// 清除后快照 `toJSON()` / `saveBinary()` 恢复可用。
    #[wasm_bindgen(js_name = clearModalDamping)]
    pub fn clear_modal_damping(&self) {
        self.inner.borrow_mut().clear_modal_damping();
    }

    /// `m.uniformExcitation({ direction, series }) → void`（M3-03 地震动激励）
    ///
    /// `direction`：`1..=ndm`（1 = x 向平动 …）或平动 dof 名 `"ux"`/`"uy"`/`"uz"`；
    /// `series`：`LinearSeries` / `ConstantSeries` / `Path` / `Trig`（其 `factor_at(t)` 即地面加速度 `a_g(t)`）。
    /// 有效荷载 `P_eff(t) = −a_g(t)·(M·r_dir)`（`M` = 节点 + 单元质量；`r_dir` = 该方向所有节点平动 dof 上的 1）。
    /// 可多次调用（多个激励叠加）；未知键 / 缺项 / 越界 → `badArgs`。
    #[wasm_bindgen(js_name = uniformExcitation)]
    pub fn uniform_excitation(&self, opts: JsValue) -> Result<(), JsValue> {
        check_opts_keys(&opts, "uniformExcitation", &["direction", "series"]).map_err(to_js_err)?;
        let (ndm, ndf) = {
            let b = self.inner.borrow();
            (b.domain.ndm, b.domain.ndf)
        };
        let dir_js = get_prop(&opts, "direction").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "uniformExcitation: option \"direction\" is required",
            ))
        })?;
        let dir: usize = if let Some(s) = dir_js.as_string() {
            let names = dof_names(ndm, ndf);
            let idx = names.iter().position(|n| *n == s.as_str()).ok_or_else(|| {
                to_js_err(FeaError::bad_args(format!(
                    "uniformExcitation: unknown direction {s:?} (expected one of {:?})",
                    &names[..ndm.min(names.len())]
                )))
            })?;
            if idx >= ndm {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "uniformExcitation: direction {s:?} is not a translational dof (expected one of {:?})",
                    &names[..ndm.min(names.len())]
                ))));
            }
            idx
        } else if let Some(f) = dir_js.as_f64() {
            if !f.is_finite() {
                return Err(to_js_err(FeaError::NonFinite(format!(
                    "uniformExcitation: direction = {f}"
                ))));
            }
            if f.fract() != 0.0 || f < 1.0 || f > ndm as f64 || f > ndf as f64 {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "uniformExcitation: direction must be 1..={} or a translational dof name (\"ux\"/\"uy\"/\"uz\"), got {f}",
                    ndm.min(ndf)
                ))));
            }
            (f as usize) - 1
        } else {
            return Err(to_js_err(FeaError::bad_args(
                "uniformExcitation: direction must be a number (1..=ndm) or a translational dof name",
            )));
        };
        let series_js = get_prop(&opts, "series").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "uniformExcitation: option \"series\" is required",
            ))
        })?;
        let series = series_from_js(&series_js, "uniformExcitation")?;
        self.inner
            .borrow_mut()
            .add_uniform_excitation(dir, series)
            .map_err(to_js_err)
    }

    /// `m.loadConst(opts?) → void`（M3-03）：冻结当前荷载因子并（可选）重设时间。
    ///
    /// - `m.loadConst()`：冻结当前荷载（按当前 `time` 求值），`time` 不变；
    /// - `m.loadConst({ time })`：冻结当前荷载后把 `time` 设为 `time`（如 `{ time: 0 }` 重置时间轴，荷载保持）。
    ///   之后时间可继续推进，但荷载不随 `t` 变（`dP/dt = 0`）。未知键 → `badArgs`；`time` 非有限 → `nonFinite`。
    #[wasm_bindgen(js_name = loadConst)]
    pub fn load_const(&self, opts: Option<JsValue>) -> Result<(), JsValue> {
        let mut time: Option<f64> = None;
        if let Some(o) = opts {
            if !o.is_undefined() && !o.is_null() {
                check_opts_keys(&o, "loadConst", &["time"]).map_err(to_js_err)?;
                time = opt_f64(&o, "time").map_err(to_js_err)?;
            }
        }
        self.inner.borrow_mut().load_const(time).map_err(to_js_err)
    }

    /// `m.setTime(t) → void`（M3-03）：直接设当前时间（`setTime(0)` 重置时间轴）；不改变已冻结的荷载。
    #[wasm_bindgen(js_name = setTime)]
    pub fn set_time(&self, t: JsValue) -> Result<(), JsValue> {
        let t = t
            .as_f64()
            .ok_or_else(|| to_js_err(FeaError::bad_args("setTime: time must be a number")))?;
        if !t.is_finite() {
            return Err(to_js_err(FeaError::NonFinite(format!("setTime: t = {t}"))));
        }
        self.inner.borrow_mut().set_time(t).map_err(to_js_err)
    }

    /// `m.reactions() → Float64Array`（节点 tag 升序 × ndf）
    #[wasm_bindgen(js_name = reactions)]
    pub fn reactions(&self) -> Vec<f64> {
        self.inner.borrow().reactions()
    }

    /// `m.systemMatrix(opts?) → COO 对象 | ArrayBuffer`（M3-04 / M3-06）
    ///
    /// 全局切线刚度（完整 dof，未消去约束；dof 编号 = 节点 tag 升序 × ndf）。基于当前位移状态。
    /// - 无参 / `{}` / `{ binary: false }` → `{ n, values, rowIndices, colIndices }`；
    /// - `{ binary: true }` → `ArrayBuffer`（二进制 COO：`u32 n | u32 nnz | f64 values[nnz] | u32 rows[nnz] | u32 cols[nnz]`，
    ///   little-endian；`Float64Array(buf, 8, nnz)` / `Uint32Array(buf, 8+8nnz, nnz)` / `Uint32Array(buf, 8+12nnz, nnz)`）。
    /// 未知键 / `binary` 非布尔 / opts 非对象 → `badArgs`。
    #[wasm_bindgen(js_name = systemMatrix)]
    pub fn system_matrix(&self, opts: Option<JsValue>) -> Result<JsValue, JsValue> {
        if parse_binary_flag(&opts, "systemMatrix")? {
            let bytes = self
                .inner
                .borrow_mut()
                .system_matrix_binary()
                .map_err(to_js_err)?;
            return Ok(js_sys::Uint8Array::from(bytes.as_slice()).buffer().into());
        }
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

    /// `m.massMatrix(opts?) → COO 对象 | ArrayBuffer`（M3-04 / M3-06）
    ///
    /// 全局质量矩阵 COO（完整 dof；`M` = 节点对角质量 + 单元质量；与 `systemMatrix()` 同形）。
    /// `{ binary: true }` → 与 `systemMatrix({ binary: true })` 同布局的 `ArrayBuffer`（含有限性校验 → `nonFinite`）。
    #[wasm_bindgen(js_name = massMatrix)]
    pub fn mass_matrix(&self, opts: Option<JsValue>) -> Result<JsValue, JsValue> {
        if parse_binary_flag(&opts, "massMatrix")? {
            let bytes = self
                .inner
                .borrow_mut()
                .mass_matrix_binary()
                .map_err(to_js_err)?;
            return Ok(js_sys::Uint8Array::from(bytes.as_slice()).buffer().into());
        }
        let (n, trip) = self.inner.borrow_mut().mass_matrix().map_err(to_js_err)?;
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

    /// `m.eigen(numModes?) → { numModes, eigenvalues, frequencies, periods, modeShapes }`（M7-02）
    ///
    /// 自由 dof 上 `K φ = λ M φ`（`K` = 当前切线刚度，`M` = 节点对角质量 + 单元质量）；自写
    /// Cholesky + 循环 Jacobi；振型 M-归一（`φᵀMφ = 1`，最大幅值分量取正号），固定 dof 处为 0。
    /// `numModes`：正整数（缺省 1）或 `{ numModes?: number }`。返回：
    /// - `eigenvalues`（λ，升序）、`frequencies`（ω = √λ rad/s）、`periods`（T = 2π/ω s）；
    /// - `modeShapes`：`Float64Array[]`，每个长度 = `节点数 × ndf`（节点 tag 升序 × ndf）。
    /// 不修改模型状态（不 commit、不改 time/位移）。K 非正定 / 奇异 / 无自由 dof / numModes 越界 /
    /// M 全零或正特征值不足 → `badArgs`；`rigidDiaphragm` → `unimplemented`。
    #[wasm_bindgen(js_name = eigen)]
    pub fn eigen(&self, num_modes: Option<JsValue>) -> Result<JsValue, JsValue> {
        let n = parse_eigen_modes(&num_modes).map_err(to_js_err)?;
        let res = self.inner.borrow_mut().eigen(n).map_err(to_js_err)?;
        let obj = js_sys::Object::new();
        let set = |k: &str, v: JsValue| {
            let _ = js_sys::Reflect::set(&obj, &JsValue::from_str(k), &v);
        };
        set("numModes", JsValue::from_f64(res.eigenvalues.len() as f64));
        let arr_of = |xs: &[f64]| -> JsValue {
            let a = js_sys::Array::new();
            for v in xs {
                a.push(&JsValue::from_f64(*v));
            }
            a.into()
        };
        set("eigenvalues", arr_of(&res.eigenvalues));
        set("frequencies", arr_of(&res.frequencies));
        set("periods", arr_of(&res.periods));
        let shapes = js_sys::Array::new();
        for shape in &res.eigenvectors {
            shapes.push(&js_sys::Float64Array::from(shape.as_slice()).into());
        }
        set("modeShapes", shapes.into());
        Ok(obj.into())
    }

    /// `m.responseSpectrum(opts) → ResponseSpectrumResult`（M7-06 反应谱分析）
    ///
    /// 选项 `{ spectrum: [[T, Sa], ...], direction, numModes?, combine?: "SRSS"|"CQC", damping? }`：
    /// - `spectrum` 必填：非空 `[T, Sa]` 点列（`T` 单位 s、`Sa` 单位 m/s²；`T >= 0` 严格递增、`Sa >= 0`、
    ///   有限；分段线性插值，范围外取端点常值）；`direction` 必填：**0-based 每节点 dof 索引**（`< ndf`）；
    /// - `numModes` 缺省 `min(自由 dof 数, 6)`；`combine` 缺省 `"SRSS"`；`damping` 缺省 `0.05`（`0 < ζ < 1`，
    ///   CQC 用；SRSS 下校验后忽略）；可选字段 `null`/`undefined` 取默认；未知键 → `badArgs`。
    ///
    /// 返回 `{ numModes, direction, combine, damping, totalMass, modes: [{ mode, eigenvalue, omega, frequency,
    /// period, participationFactor, effectiveModalMass, massRatio, spectralAccel, spectralDisp, spectralVel,
    /// baseShear }], combined: { displacements: Float64Array, baseShear, massRatioSum, combine },
    /// modeCorrelation: number[][] }`。不修改模型状态（`toJSON()` 逐位不变）。
    #[wasm_bindgen(js_name = responseSpectrum)]
    pub fn response_spectrum(&self, opts: JsValue) -> Result<JsValue, JsValue> {
        let parsed = parse_response_spectrum_opts(&opts).map_err(to_js_err)?;
        let res = self
            .inner
            .borrow_mut()
            .response_spectrum(&parsed)
            .map_err(to_js_err)?;
        let obj = js_sys::Object::new();
        js_set(&obj, "numModes", JsValue::from_f64(res.num_modes as f64));
        js_set(&obj, "direction", JsValue::from_f64(res.direction as f64));
        js_set(&obj, "combine", JsValue::from_str(res.combine.as_str()));
        js_set(&obj, "damping", JsValue::from_f64(res.damping));
        js_set(&obj, "totalMass", JsValue::from_f64(res.total_mass));
        let modes = js_sys::Array::new();
        for m in &res.modes {
            let mo = js_sys::Object::new();
            js_set(&mo, "mode", JsValue::from_f64(m.mode as f64));
            js_set(&mo, "eigenvalue", JsValue::from_f64(m.eigenvalue));
            js_set(&mo, "omega", JsValue::from_f64(m.omega));
            js_set(&mo, "frequency", JsValue::from_f64(m.frequency));
            js_set(&mo, "period", JsValue::from_f64(m.period));
            js_set(
                &mo,
                "participationFactor",
                JsValue::from_f64(m.participation_factor),
            );
            js_set(
                &mo,
                "effectiveModalMass",
                JsValue::from_f64(m.effective_modal_mass),
            );
            js_set(&mo, "massRatio", JsValue::from_f64(m.mass_ratio));
            js_set(&mo, "spectralAccel", JsValue::from_f64(m.spectral_accel));
            js_set(&mo, "spectralDisp", JsValue::from_f64(m.spectral_disp));
            js_set(&mo, "spectralVel", JsValue::from_f64(m.spectral_vel));
            js_set(&mo, "baseShear", JsValue::from_f64(m.base_shear));
            modes.push(&mo);
        }
        js_set(&obj, "modes", modes.into());
        let combined = js_sys::Object::new();
        js_set(
            &combined,
            "displacements",
            js_sys::Float64Array::from(res.combined.displacements.as_slice()).into(),
        );
        js_set(
            &combined,
            "baseShear",
            JsValue::from_f64(res.combined.base_shear),
        );
        js_set(
            &combined,
            "massRatioSum",
            JsValue::from_f64(res.combined.mass_ratio_sum),
        );
        js_set(
            &combined,
            "combine",
            JsValue::from_str(res.combined.combine.as_str()),
        );
        js_set(&obj, "combined", combined.into());
        let corr = js_sys::Array::new();
        for row in &res.mode_correlation {
            let r = js_sys::Array::new();
            for &v in row {
                r.push(&JsValue::from_f64(v));
            }
            corr.push(&r);
        }
        js_set(&obj, "modeCorrelation", corr.into());
        Ok(obj.into())
    }

    /// `m.recorder(opts) → Recorder`（M3-04 记录器；M7-07 单元字段泛化；M7-12 采样定时器 `every`）
    ///
    /// - 节点记录器：`{ node, dof, response?, every? }`，`response` ∈ `"disp"`（默认）/ `"vel"` / `"accel"` / `"reaction"`；
    ///   节点选项带 `field`/`component` 的非 `null`/`undefined` 值 → `badArgs`（`null`/`undefined` 视同未给，
    ///   与 `get_prop` 一致）；
    /// - 单元记录器：`{ element, field, component?, every? }`（`ElementRef` 句柄）。`field` ∈ `"axialForce"` /
    ///   `"basicForce"` / `"basicDeformation"` / `"sectionForce"` / `"sectionDeformation"` / `"stress"` / `"strain"`；
    ///   `component` 为 0-based 非负整数（默认 0；`null`/`undefined` 视同缺省 0；`axialForce` 仅 0 合法）。
    ///   旧形态 `{ element, field: "axialForce" }`（`component` 缺省/`null`/`undefined`/0）保持旧
    ///   `ElementAxial` 路径：不支持轴力的元素 → `unimplemented`（消息
    ///   `element <tag> (<type>) has no axialForce`，与 `el.axialForce()` 一致）；显式其它字段或
    ///   `component > 0` → 新字段校验：不支持/越界 → `badArgs`。
    /// - `every`（M7-12）：正整数采样间隔（默认 1 = 每个成功步记录；`null`/`undefined` 视同缺省 1）；
    ///   每 `every` 个成功步（第 `every`、`2·every`… 个成功步）记录 `(time, value)`；`0`/负数/小数/
    ///   非数值/超 `u32::MAX` → `badArgs`，`NaN`/`±Infinity` → `nonFinite`（消息含 `every`）。
    /// 每个成功步（commit 与 `time` 更新之后）自动记 `(time, value)`。未知键 / 非法 dof / 未知 response /
    /// 非法 field / 非负整数外的 component / 该单元不支持字段或越界（新字段路径）/ 非法 every → `badArgs`
    /// （缺失节点/单元 → `notFound`）。
    #[wasm_bindgen(js_name = recorder)]
    pub fn recorder(&self, opts: JsValue) -> Result<Recorder, JsValue> {
        let (spec, every) = self.parse_recorder_spec(&opts, "recorder")?;
        let index = self
            .inner
            .borrow_mut()
            .add_recorder_with_every(spec, every)
            .map_err(to_js_err)?;
        Ok(Recorder {
            model: Rc::clone(&self.inner),
            index,
        })
    }

    /// `m.envelopeRecorder(opts) → EnvelopeRecorder`（M3-06 包络记录器；M7-07 同步支持单元新字段；
    /// M7-12 采样定时器 `every`）
    ///
    /// 选项形状 / 校验同 `m.recorder(opts)`（`{ node, dof, response?, every? }` 或
    /// `{ element, field, component?, every? }`）；每 `every` 个成功步更新 `max / min / absMax` 与首次达到
    /// 时刻（不保留逐 step 历史；`count`/`length` = 采样样本数）。
    #[wasm_bindgen(js_name = envelopeRecorder)]
    pub fn envelope_recorder(&self, opts: JsValue) -> Result<EnvelopeRecorder, JsValue> {
        let (spec, every) = self.parse_recorder_spec(&opts, "envelopeRecorder")?;
        let index = self
            .inner
            .borrow_mut()
            .add_envelope_recorder_with_every(spec, every)
            .map_err(to_js_err)?;
        Ok(EnvelopeRecorder {
            model: Rc::clone(&self.inner),
            index,
        })
    }
}

impl Model {
    /// 解析并添加 WASM 插件单元（M6-03；由 facade `addElement` 对已注册插件元素 kind 分派）。
    ///
    /// 规格 `{ kind, nodes: [Node, Node], ka, kt, ... }`：`kind` 须已注册（`loadWasmPlugin`）；
    /// 模型须 `ndm = 2, ndf = 2`；`nodes` 为两个**不同**节点句柄；`ka` / `kt` 必须存在且有限
    /// （缺省 / 非数 / 非有限 → `badArgs`）。在不持有 `RefCell` 借用时调用插件 JS factory 得
    /// bridge，再经 `Session::add_boxed_element` 以 `next_elem_tag()` 加入模型。
    fn add_plugin_element_inner(&self, spec: &JsValue) -> Result<i32, FeaError> {
        if spec.is_null() || !spec.is_object() || js_sys::Array::is_array(spec) {
            return Err(FeaError::bad_args(
                "addElement: plugin element spec must be a plain object (e.g. { kind, nodes: [i, j], ka, kt })",
            ));
        }
        let kind = get_prop(spec, "kind")
            .and_then(|v| v.as_string())
            .ok_or_else(|| {
                FeaError::bad_args("addElement: plugin element spec requires string \"kind\"")
            })?;
        if !crate::js_element::has_plugin_element(&kind) {
            return Err(FeaError::bad_args(format!(
                "addElement: unknown plugin element kind {kind:?} (load a wasm element plugin with loadWasmPlugin first)"
            )));
        }
        let (ndm, ndf, next_tag) = {
            let b = self.inner.borrow();
            (b.domain.ndm, b.domain.ndf, b.next_elem_tag())
        };
        if ndm != 2 || ndf != 2 {
            return Err(FeaError::bad_args(format!(
                "plugin element {kind:?} requires ndm=2, ndf=2 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        let nodes_js = get_prop(spec, "nodes").ok_or_else(|| {
            FeaError::bad_args(format!(
                "addElement: plugin element {kind:?} requires \"nodes\": [Node, Node]"
            ))
        })?;
        if !js_sys::Array::is_array(&nodes_js) {
            return Err(FeaError::bad_args(format!(
                "addElement: plugin element {kind:?}: \"nodes\" must be an array of two Node handles"
            )));
        }
        let arr = js_sys::Array::from(&nodes_js);
        if arr.length() != 2 {
            return Err(FeaError::bad_args(format!(
                "addElement: plugin element {kind:?} requires exactly 2 nodes, got {}",
                arr.length()
            )));
        }
        let i = node_tag_from(
            &arr.get(0),
            &format!("addElement: plugin element {kind:?} nodes[0]"),
        )?;
        let j = node_tag_from(
            &arr.get(1),
            &format!("addElement: plugin element {kind:?} nodes[1]"),
        )?;
        if i == j {
            return Err(FeaError::bad_args(format!(
                "addElement: plugin element {kind:?} requires two distinct nodes (got {i} twice)"
            )));
        }
        let _ = plugin_finite_opt(spec, &kind, "ka")?;
        let _ = plugin_finite_opt(spec, &kind, "kt")?;
        // 节点须存在于当前模型（不持借用调用 JS factory）
        {
            let b = self.inner.borrow();
            b.domain.node(i)?;
            b.domain.node(j)?;
        }
        // 调 JS factory(spec)（可能在 JS 层以 badArgs 拒绝零长度坐标等）
        let el = crate::js_element::JsElement::create(&kind, next_tag, i, j, spec)?;
        let tag = self.inner.borrow_mut().add_boxed_element(Box::new(el))?;
        Ok(tag)
    }

    /// 解析 `recorder` / `envelopeRecorder` 共用选项 → `(RecorderSpec, every)`（M3-04/M3-06/M7-07/M7-12）。
    fn parse_recorder_spec(
        &self,
        opts: &JsValue,
        label: &str,
    ) -> Result<(RecorderSpec, usize), JsValue> {
        check_opts_keys(
            opts,
            label,
            &[
                "node",
                "dof",
                "response",
                "element",
                "field",
                "component",
                "every",
                "nodes",
                "dofs",
            ],
        )
        .map_err(to_js_err)?;
        let node_js = get_prop(opts, "node");
        let el_js = get_prop(opts, "element");
        let nodes_js = get_prop(opts, "nodes");
        let spec = if let Some(nj) = nodes_js {
            // M7-13：多节点/多自由度向量记录器 `{ nodes: [Node...], dofs: [1-based...], response?, every? }`
            if node_js.is_some()
                || el_js.is_some()
                || get_prop(opts, "dof").is_some()
                || get_prop(opts, "field").is_some()
                || get_prop(opts, "component").is_some()
            {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "{label}: \"nodes\"/\"dofs\" cannot be combined with \"node\", \"dof\", \"element\", \"field\" or \"component\""
                ))));
            }
            if !js_sys::Array::is_array(&nj) {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "{label}: option \"nodes\" must be an array of Node handles"
                ))));
            }
            let nodes_arr = js_sys::Array::from(&nj);
            if nodes_arr.length() == 0 {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "{label}: option \"nodes\" must not be empty"
                ))));
            }
            let mut nodes = Vec::with_capacity(nodes_arr.length() as usize);
            for i in 0..nodes_arr.length() {
                let tag = node_tag_from(&nodes_arr.get(i), &format!("{label}: nodes[{i}]"))
                    .map_err(to_js_err)?;
                nodes.push(tag);
            }
            let dj = get_prop(opts, "dofs").ok_or_else(|| {
                to_js_err(FeaError::bad_args(format!(
                    "{label}: option \"dofs\" is required for a nodes recorder"
                )))
            })?;
            if !js_sys::Array::is_array(&dj) {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "{label}: option \"dofs\" must be an array of 1-based dofs"
                ))));
            }
            let dofs_arr = js_sys::Array::from(&dj);
            if dofs_arr.length() == 0 {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "{label}: option \"dofs\" must not be empty"
                ))));
            }
            let (ndm, ndf) = {
                let b = self.inner.borrow();
                (b.domain.ndm, b.domain.ndf)
            };
            let mut dofs = Vec::with_capacity(dofs_arr.length() as usize);
            for i in 0..dofs_arr.length() {
                let d = single_dof(&dofs_arr.get(i), ndm, ndf).map_err(to_js_err)?;
                dofs.push(d);
            }
            let response = parse_node_response_option(opts, label).map_err(to_js_err)?;
            RecorderSpec::NodeSet {
                nodes,
                dofs,
                response,
            }
        } else if get_prop(opts, "dofs").is_some() {
            return Err(to_js_err(FeaError::bad_args(format!(
                "{label}: option \"dofs\" is only valid with \"nodes\""
            ))));
        } else {
            match (node_js, el_js) {
                (Some(_), Some(_)) | (None, None) => {
                    return Err(to_js_err(FeaError::bad_args(format!(
                        "{label}: give exactly one of \"node\" or \"element\""
                    ))))
                }
                (Some(nj), None) => {
                    // `get_prop` 把 `null`/`undefined` 视同缺省：节点选项 `{ component: null }` 视同未给；
                    // 仅给出非 `null` 的 `field`/`component` 才按「只属 element」拒绝。
                    if get_prop(opts, "field").is_some() || get_prop(opts, "component").is_some() {
                        return Err(to_js_err(FeaError::bad_args(format!(
                        "{label}: option \"field\"/\"component\" is only valid with \"element\""
                    ))));
                    }
                    let node = node_tag_from(&nj, &format!("{label}: node")).map_err(to_js_err)?;
                    let (ndm, ndf) = {
                        let b = self.inner.borrow();
                        (b.domain.ndm, b.domain.ndf)
                    };
                    let dof_js = get_prop(opts, "dof").ok_or_else(|| {
                        to_js_err(FeaError::bad_args(format!(
                            "{label}: option \"dof\" is required for a node recorder"
                        )))
                    })?;
                    let dof = single_dof(&dof_js, ndm, ndf).map_err(to_js_err)?;
                    let response = parse_node_response_option(opts, label).map_err(to_js_err)?;
                    RecorderSpec::Node {
                        node,
                        dof,
                        response,
                    }
                }
                (None, Some(ej)) => {
                    if get_prop(opts, "dof").is_some() || get_prop(opts, "response").is_some() {
                        return Err(to_js_err(FeaError::bad_args(format!(
                            "{label}: \"dof\"/\"response\" are only valid with \"node\""
                        ))));
                    }
                    let element =
                        element_tag_from(&ej, &format!("{label}: element")).map_err(to_js_err)?;
                    let field_s = get_prop(opts, "field")
                        .and_then(|f| f.as_string())
                        .ok_or_else(|| {
                            to_js_err(FeaError::bad_args(format!(
                                "{label}: option \"field\" is required for an element recorder"
                            )))
                        })?;
                    let field = ElementField::parse(&field_s).ok_or_else(|| {
                    to_js_err(FeaError::bad_args(format!(
                        "{label}: unknown field {field_s:?} (supported: \"axialForce\", \"basicForce\", \
                         \"basicDeformation\", \"sectionForce\", \"sectionDeformation\", \"stress\", \"strain\")"
                    )))
                })?;
                    let component = parse_component_option(opts, label).map_err(to_js_err)?;
                    if field == ElementField::AxialForce && component == 0 {
                        RecorderSpec::ElementAxial { element }
                    } else {
                        RecorderSpec::Element {
                            element,
                            field,
                            component,
                        }
                    }
                }
            }
        };
        // M7-12 审查修订：先校验记录器规格再解析 `every`（与 Rust `add_recorder` 校验顺序一致）。
        let every = parse_every_option(opts, label).map_err(to_js_err)?;
        Ok((spec, every))
    }
}

/// 解析可选节点响应 `response`（M3-04）：缺省/`null`/`undefined` → `Disp`；
/// `"disp"|"vel"|"accel"|"reaction"`，其余 → `badArgs`。
fn parse_node_response_option(opts: &JsValue, label: &str) -> Result<NodeResponse, FeaError> {
    match get_prop(opts, "response") {
        None => Ok(NodeResponse::Disp),
        Some(v) => match v.as_string().as_deref() {
            Some("disp") => Ok(NodeResponse::Disp),
            Some("vel") => Ok(NodeResponse::Vel),
            Some("accel") => Ok(NodeResponse::Accel),
            Some("reaction") => Ok(NodeResponse::Reaction),
            _ => Err(FeaError::bad_args(format!(
                "{label}: response must be \"disp\" | \"vel\" | \"accel\" | \"reaction\""
            ))),
        },
    }
}

/// 解析可选采样间隔 `every`（M7-12）：缺省/`null`/`undefined` → 1；须为 `1..=MAX_RECORDER_EVERY`
/// 的整数值；`NaN`/`±Infinity` → `nonFinite`；非数（字符串/布尔/对象/数组）、`0`、负数、小数、
/// 超过上限 → `badArgs`（消息含 `every`）。
fn parse_every_option(opts: &JsValue, label: &str) -> Result<usize, FeaError> {
    let Some(v) = get_prop(opts, "every") else {
        return Ok(1);
    };
    let Some(f) = v.as_f64() else {
        return Err(FeaError::bad_args(format!(
            "{label}: option \"every\" must be an integer >= 1"
        )));
    };
    if !f.is_finite() {
        return Err(FeaError::NonFinite(format!(
            "{label}: option \"every\" = {f}"
        )));
    }
    if f.fract() != 0.0 || f < 1.0 || f > MAX_RECORDER_EVERY as f64 {
        return Err(FeaError::bad_args(format!(
            "{label}: option \"every\" must be an integer >= 1 and <= {MAX_RECORDER_EVERY}, got {f}"
        )));
    }
    Ok(f as usize)
}

/// 解析可选 `component`（M7-07）：缺省/`null`/`undefined` → 0；须为非负整数值（≤ usize 范围）。
/// 非数 / 非有限 / 负数 / 小数 / 非 number 类型 → `badArgs`。
fn parse_component_option(opts: &JsValue, label: &str) -> Result<usize, FeaError> {
    match get_prop(opts, "component") {
        None => Ok(0),
        Some(v) => {
            let Some(f) = v.as_f64() else {
                return Err(FeaError::bad_args(format!(
                    "{label}: option \"component\" must be a non-negative integer"
                )));
            };
            if !f.is_finite() || f.fract() != 0.0 || f < 0.0 || f > usize::MAX as f64 {
                return Err(FeaError::bad_args(format!(
                    "{label}: option \"component\" must be a non-negative integer, got {f}"
                )));
            }
            Ok(f as usize)
        }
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

    /// `n.mass({ ux?, uy?, uz?, rx?, ry?, rz? })` — 对角质量（M3-01；未给的 dof = 0；`< 0` → `badArgs`）。
    #[wasm_bindgen(js_name = mass)]
    pub fn mass(&self, opts: JsValue) -> Result<(), JsValue> {
        if opts.is_undefined() || opts.is_null() {
            return Err(to_js_err(FeaError::bad_args(
                "mass: options object required (e.g. { ux: 1, uy: 1 })",
            )));
        }
        if !opts.is_object() {
            return Err(to_js_err(FeaError::bad_args(
                "mass: options must be an object (e.g. { ux: 1, uy: 1 })",
            )));
        }
        let (ndm, ndf) = {
            let b = self.model.borrow();
            (b.domain.ndm, b.domain.ndf)
        };
        let obj: &js_sys::Object = opts.unchecked_ref();
        let mut masses = vec![0.0f64; ndf];
        for k in js_sys::Object::keys(obj).iter() {
            let key = k
                .as_string()
                .ok_or_else(|| to_js_err(FeaError::bad_args("mass: bad option key")))?;
            let dof_val: JsValue = match key.parse::<f64>() {
                Ok(n) => JsValue::from_f64(n),
                Err(_) => JsValue::from_str(&key),
            };
            let dof = single_dof(&dof_val, ndm, ndf).map_err(to_js_err)?;
            let v = js_sys::Reflect::get(&opts, &JsValue::from_str(&key))
                .map_err(|_| to_js_err(FeaError::bad_args("mass: bad option")))?;
            let m = v.as_f64().ok_or_else(|| {
                to_js_err(FeaError::bad_args(format!(
                    "mass: {key} must be a finite number"
                )))
            })?;
            masses[dof] = m;
        }
        self.model
            .borrow_mut()
            .set_node_mass(self.tag, &masses)
            .map_err(to_js_err)
    }

    /// `n.vel() → Float64Array`（速度，最近一次提交；长度 ndf）
    #[wasm_bindgen(js_name = vel)]
    pub fn vel(&self) -> Result<Vec<f64>, JsValue> {
        self.model.borrow().node_vel(self.tag).map_err(to_js_err)
    }

    /// `n.accel() → Float64Array`（加速度，最近一次提交；长度 ndf）
    #[wasm_bindgen(js_name = accel)]
    pub fn accel(&self) -> Result<Vec<f64>, JsValue> {
        self.model.borrow().node_accel(self.tag).map_err(to_js_err)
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

// ---------------------------------------------------------------------------
// ElasticIsotropic（M4-01：连续体材料）
// ---------------------------------------------------------------------------

/// `new ElasticIsotropic({ E, nu })` — 线弹性各向同性连续体材料（M4-01；3D 母本，单元按应力形式克隆）。
#[wasm_bindgen]
pub struct ElasticIsotropic {
    e: f64,
    nu: f64,
}

#[wasm_bindgen]
impl ElasticIsotropic {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<ElasticIsotropic, JsValue> {
        check_opts_keys(&opts, "ElasticIsotropic", &["E", "nu"]).map_err(to_js_err)?;
        let e = get_f64(&opts, "E").map_err(to_js_err)?;
        let nu = get_f64(&opts, "nu").map_err(to_js_err)?;
        CoreElasticIsotropic::new(e, nu).map_err(to_js_err)?; // 校验 E / nu
        Ok(ElasticIsotropic { e, nu })
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn E(&self) -> f64 {
        self.e
    }

    #[wasm_bindgen(getter)]
    pub fn nu(&self) -> f64 {
        self.nu
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "ElasticIsotropic".to_string()
    }
}

// ---------------------------------------------------------------------------
// ElasticMembranePlateSection（M4-03：壳截面）
// ---------------------------------------------------------------------------

/// `new ElasticMembranePlateSection({ E, nu, h })` — 弹性膜-板壳截面（`E > 0`、
/// `-1 < nu < 0.5`、`h > 0`；NaN/Inf → `nonFinite`，越界 → `badArgs`）。
#[wasm_bindgen]
pub struct ElasticMembranePlateSection {
    e: f64,
    nu: f64,
    h: f64,
}

#[wasm_bindgen]
impl ElasticMembranePlateSection {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<ElasticMembranePlateSection, JsValue> {
        check_opts_keys(&opts, "ElasticMembranePlateSection", &["E", "nu", "h"])
            .map_err(to_js_err)?;
        let e = get_f64(&opts, "E").map_err(to_js_err)?;
        let nu = get_f64(&opts, "nu").map_err(to_js_err)?;
        let h = get_f64(&opts, "h").map_err(to_js_err)?;
        CoreElasticMembranePlateSection::new(e, nu, h).map_err(to_js_err)?;
        Ok(ElasticMembranePlateSection { e, nu, h })
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn E(&self) -> f64 {
        self.e
    }

    #[wasm_bindgen(getter)]
    pub fn nu(&self) -> f64 {
        self.nu
    }

    #[wasm_bindgen(getter)]
    pub fn h(&self) -> f64 {
        self.h
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "ElasticMembranePlateSection".to_string()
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

/// `new ElasticPP({ E, epsyP, epsyN, eps0? })` — 单轴弹性-理想塑性材料（M2-05）。
#[wasm_bindgen]
pub struct ElasticPP {
    e: f64,
    epsy_p: f64,
    epsy_n: f64,
    eps0: f64,
}

#[wasm_bindgen]
impl ElasticPP {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<ElasticPP, JsValue> {
        let e = get_f64(&opts, "E").map_err(to_js_err)?;
        let epsy_p = get_f64(&opts, "epsyP").map_err(to_js_err)?;
        let epsy_n = get_f64(&opts, "epsyN").map_err(to_js_err)?;
        let eps0 = opt_f64(&opts, "eps0").map_err(to_js_err)?.unwrap_or(0.0);
        let m = CoreElasticPP::new(e, epsy_p, epsy_n, eps0).map_err(to_js_err)?;
        Ok(ElasticPP {
            e,
            epsy_p,
            epsy_n: m.epsy_n(),
            eps0,
        })
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn E(&self) -> f64 {
        self.e
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn epsyP(&self) -> f64 {
        self.epsy_p
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn epsyN(&self) -> f64 {
        self.epsy_n
    }

    #[wasm_bindgen(getter)]
    pub fn eps0(&self) -> f64 {
        self.eps0
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "ElasticPP".to_string()
    }
}

/// `new Steel02({ Fy, E, b, R0?, cR1?, cR2? })` — Giuffré–Menegotto–Pinto 钢（M2-05）。
#[wasm_bindgen]
pub struct Steel02 {
    fy: f64,
    e: f64,
    b: f64,
    r0: f64,
    cr1: f64,
    cr2: f64,
}

#[wasm_bindgen]
impl Steel02 {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Steel02, JsValue> {
        let fy = get_f64(&opts, "Fy").map_err(to_js_err)?;
        let e = get_f64(&opts, "E").map_err(to_js_err)?;
        let b = get_f64(&opts, "b").map_err(to_js_err)?;
        let r0 = opt_f64(&opts, "R0").map_err(to_js_err)?.unwrap_or(15.0);
        let cr1 = opt_f64(&opts, "cR1").map_err(to_js_err)?.unwrap_or(0.925);
        let cr2 = opt_f64(&opts, "cR2").map_err(to_js_err)?.unwrap_or(0.15);
        CoreSteel02::new(fy, e, b, r0, cr1, cr2).map_err(to_js_err)?;
        Ok(Steel02 {
            fy,
            e,
            b,
            r0,
            cr1,
            cr2,
        })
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
    #[allow(non_snake_case)]
    pub fn R0(&self) -> f64 {
        self.r0
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn cR1(&self) -> f64 {
        self.cr1
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn cR2(&self) -> f64 {
        self.cr2
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Steel02".to_string()
    }
}

// ---------------------------------------------------------------------------
// Truss
// ---------------------------------------------------------------------------

/// `TwoNodeLink` 向量参数（JS `Array` / `Float64Array`；非数组/非数 → `badArgs`；
/// 非有限数保留给内核校验 → `nonFinite`）。
fn two_node_link_vec(v: &JsValue, what: &str) -> Result<Vec<f64>, FeaError> {
    if js_sys::Array::is_array(v) {
        let mut out = Vec::new();
        for x in js_sys::Array::from(v).iter() {
            let f = x
                .as_f64()
                .ok_or_else(|| FeaError::bad_args(format!("{what}: must contain numbers")))?;
            if !f.is_finite() {
                return Err(FeaError::NonFinite(format!("{what}: {f}")));
            }
            out.push(f);
        }
        return Ok(out);
    }
    if let Some(arr) = v.dyn_ref::<js_sys::Float64Array>() {
        let out = arr.to_vec();
        for &f in &out {
            if !f.is_finite() {
                return Err(FeaError::NonFinite(format!("{what}: {f}")));
            }
        }
        return Ok(out);
    }
    Err(FeaError::bad_args(format!(
        "{what}: expected an array of numbers"
    )))
}

/// `TwoNodeLink` 材料槽位数组：`Array`（长度 1..=ndf；`null`/`undefined` → 不耦合；其余
/// 经 `MatSpec` 构造单轴材料）。未知/非法材料 → `badArgs`。
fn parse_two_node_link_materials(
    v: &JsValue,
    ndf: usize,
) -> Result<Vec<Option<Box<dyn UniaxialMaterial>>>, FeaError> {
    if !js_sys::Array::is_array(v) {
        return Err(FeaError::bad_args(
            "TwoNodeLink: materials must be an array of uniaxial materials or null",
        ));
    }
    let arr = js_sys::Array::from(v);
    let n = arr.length() as usize;
    if n == 0 {
        return Err(FeaError::bad_args(
            "TwoNodeLink: materials must not be empty",
        ));
    }
    if n > ndf {
        return Err(FeaError::bad_args(format!(
            "TwoNodeLink: too many material slots ({n} > ndf {ndf})"
        )));
    }
    let mut out = Vec::with_capacity(n);
    for k in 0..n {
        let item = arr.get(k as u32);
        if item.is_null() || item.is_undefined() {
            out.push(None);
        } else {
            let spec = MatSpec::from_js(&item)?;
            out.push(Some(spec.build()?));
        }
    }
    Ok(out)
}

/// 材料规格（从 JS 材料对象按 `kind` 读出；`build()` 生成内核材料）。
///
/// 内置材料经 `feajs_materials::builtin_registry()`（线程局部缓存）按统一参数键创建；
/// 非内置但已在 JS 注册表登记的 `kind` 走 [`MatSpec::Custom`]（M6-01
/// `fea.registerUniaxialMaterial`），规格对象原样保留供 `Object.create(proto)` + 属性拷贝。
#[derive(Clone, Debug)]
enum MatSpec {
    Builtin { kind: String, params: Params },
    Custom { name: String, spec: JsValue },
}

impl MatSpec {
    fn from_js(v: &JsValue) -> Result<MatSpec, FeaError> {
        let kind = get_prop(v, "kind")
            .and_then(|k| k.as_string())
            .ok_or_else(|| {
                FeaError::bad_args(
                    "material: expected Elastic / Steel01 / Steel02 / Concrete01 / Concrete02 / Concrete04 / BoucWen / ElasticPP",
                )
            })?;
        let params: Params = match kind.as_str() {
            "Elastic" => {
                let e = get_f64(v, "E")?;
                params_from_pairs(&[("E", e)])
            }
            "Steel01" => {
                let fy = get_f64(v, "Fy")?;
                let e = get_f64(v, "E")?;
                let b = get_f64(v, "b")?;
                params_from_pairs(&[("Fy", fy), ("E", e), ("b", b)])
            }
            "Concrete01" => {
                let fpc = get_f64(v, "fpc")?;
                let epsc0 = get_f64(v, "epsc0")?;
                let fpcu = get_f64(v, "fpcu")?;
                let epsu = get_f64(v, "epsU")?;
                params_from_pairs(&[
                    ("fpc", fpc),
                    ("epsc0", epsc0),
                    ("fpcu", fpcu),
                    ("epsU", epsu),
                ])
            }
            "Concrete02" => {
                let fpc = get_f64(v, "fpc")?;
                let epsc0 = get_f64(v, "epsc0")?;
                let fpcu = get_f64(v, "fpcu")?;
                let epsu = get_f64(v, "epsU")?;
                let mut p = params_from_pairs(&[
                    ("fpc", fpc),
                    ("epsc0", epsc0),
                    ("fpcu", fpcu),
                    ("epsU", epsu),
                ]);
                // 可选参数：仅当用户给出时传入（缺省由内置工厂按既有规则计算）
                if let Some(lambda) = opt_f64(v, "lambda")? {
                    p.insert("lambda".to_string(), lambda);
                }
                if let Some(ft) = opt_f64(v, "ft")? {
                    p.insert("ft".to_string(), ft);
                }
                if let Some(ets) = opt_f64(v, "Ets")? {
                    p.insert("Ets".to_string(), ets);
                }
                p
            }
            "ElasticPP" => {
                let e = get_f64(v, "E")?;
                let epsy_p = get_f64(v, "epsyP")?;
                let epsy_n = get_f64(v, "epsyN")?;
                let mut p = params_from_pairs(&[("E", e), ("epsyP", epsy_p), ("epsyN", epsy_n)]);
                if let Some(eps0) = opt_f64(v, "eps0")? {
                    p.insert("eps0".to_string(), eps0);
                }
                p
            }
            "Steel02" => {
                let fy = get_f64(v, "Fy")?;
                let e = get_f64(v, "E")?;
                let b = get_f64(v, "b")?;
                let mut p = params_from_pairs(&[("Fy", fy), ("E", e), ("b", b)]);
                if let Some(r0) = opt_f64(v, "R0")? {
                    p.insert("R0".to_string(), r0);
                }
                if let Some(cr1) = opt_f64(v, "cR1")? {
                    p.insert("cR1".to_string(), cr1);
                }
                if let Some(cr2) = opt_f64(v, "cR2")? {
                    p.insert("cR2".to_string(), cr2);
                }
                p
            }
            "Concrete04" => {
                let fpc = get_f64(v, "fpc")?;
                let epsc0 = get_f64(v, "epsc0")?;
                let epscu = get_f64(v, "epscu")?;
                let ec0 = get_f64(v, "Ec0")?;
                let mut p = params_from_pairs(&[
                    ("fpc", fpc),
                    ("epsc0", epsc0),
                    ("epscu", epscu),
                    ("Ec0", ec0),
                ]);
                if let Some(ft) = opt_f64(v, "ft")? {
                    p.insert("ft".to_string(), ft);
                }
                if let Some(etu) = opt_f64(v, "etu")? {
                    p.insert("etu".to_string(), etu);
                }
                if let Some(beta) = opt_f64(v, "beta")? {
                    p.insert("beta".to_string(), beta);
                }
                p
            }
            "BoucWen" => {
                let alpha = get_f64(v, "alpha")?;
                let ko = get_f64(v, "ko")?;
                let n = get_f64(v, "n")?;
                let gamma = get_f64(v, "gamma")?;
                let beta = get_f64(v, "beta")?;
                let ao = get_f64(v, "Ao")?;
                let delta_a = get_f64(v, "deltaA")?;
                let delta_nu = get_f64(v, "deltaNu")?;
                let delta_eta = get_f64(v, "deltaEta")?;
                params_from_pairs(&[
                    ("alpha", alpha),
                    ("ko", ko),
                    ("n", n),
                    ("gamma", gamma),
                    ("beta", beta),
                    ("Ao", ao),
                    ("deltaA", delta_a),
                    ("deltaNu", delta_nu),
                    ("deltaEta", delta_eta),
                ])
            }
            other => {
                if crate::js_material::has_js_material(other) {
                    return Ok(MatSpec::Custom {
                        name: other.to_string(),
                        spec: v.clone(),
                    });
                }
                return Err(FeaError::bad_args(format!(
                    "material: unsupported kind {other:?} (expected Elastic / Steel01 / Steel02 / Concrete01 / Concrete02 / Concrete04 / BoucWen / ElasticPP)"
                )));
            }
        };
        // 经内置注册表构造一次以保持既有错误时机/错误码（构造结果丢弃，build() 再建）
        crate::js_material::with_builtin_registry(|r| r.create_uniaxial(&kind, &params))?;
        Ok(MatSpec::Builtin { kind, params })
    }

    fn build(&self) -> Result<Box<dyn UniaxialMaterial>, FeaError> {
        match self {
            MatSpec::Builtin { kind, params } => {
                crate::js_material::with_builtin_registry(|r| r.create_uniaxial(kind, params))
            }
            MatSpec::Custom { name, spec } => Ok(Box::new(
                crate::js_material::JsUniaxialMaterial::from_spec(name, spec)?,
            )),
        }
    }
}

/// `new Truss({ i, j, A, material })` — 桁架单元规格对象（`material`: `Elastic` 或 `Steel01`）。
#[wasm_bindgen]
pub struct Truss {
    i: i32,
    j: i32,
    a: f64,
    mat: MatSpec,
    rho: f64,
    consistent: bool,
}

impl Truss {
    fn material(&self) -> Result<Box<dyn UniaxialMaterial>, FeaError> {
        self.mat.build()
    }
}

const CLASS_NODE: &str = "Node";
const CLASS_SHELL_SECTION: &str = "ElasticMembranePlateSection";
const CLASS_NEWTON_LINE_SEARCH: &str = "NewtonLineSearch";
const CLASS_BROYDEN: &str = "Broyden";
const CLASS_BFGS: &str = "BFGS";
const CLASS_KRYLOV_NEWTON: &str = "KrylovNewton";
const CLASS_NEWMARK: &str = "Newmark";
const CLASS_HHT: &str = "HHT";
const CLASS_TRBDF2: &str = "TRBDF2";
const CLASS_GENERALIZED_ALPHA: &str = "GeneralizedAlpha";
const CLASS_EXPLICIT_DIFFERENCE: &str = "ExplicitDifference";

thread_local! {
    /// facade 在模块加载（node）/ `init()`（web）时登记的 wasm-bindgen 类构造器（M4-03）。
    /// 句柄校验用 `instanceof`（沿原型链）+ 原型 getter 读值，取代只反射 `__wbg_ptr`/属性的做法。
    static CLASS_CTORS: RefCell<HashMap<&'static str, JsValue>> = RefCell::new(HashMap::new());
}

/// facade 内部用：登记 wasm 类构造器（`Node` / `ElasticMembranePlateSection`）。
/// 不登记（直接 import 底层 `feajs_wasm.js`）时句柄校验一律拒绝（文档写明应使用 `fea.js` facade）。
#[wasm_bindgen(js_name = "__feajsRegisterClass")]
pub fn feajs_register_class(name: &str, ctor: JsValue) -> Result<(), JsValue> {
    if !ctor.is_function() {
        return Err(to_js_err(FeaError::bad_args(format!(
            "__feajsRegisterClass({name:?}): constructor must be a function"
        ))));
    }
    let key: &'static str = match name {
        CLASS_NODE => CLASS_NODE,
        CLASS_SHELL_SECTION => CLASS_SHELL_SECTION,
        CLASS_NEWTON_LINE_SEARCH => CLASS_NEWTON_LINE_SEARCH,
        CLASS_BROYDEN => CLASS_BROYDEN,
        CLASS_BFGS => CLASS_BFGS,
        CLASS_KRYLOV_NEWTON => CLASS_KRYLOV_NEWTON,
        CLASS_NEWMARK => CLASS_NEWMARK,
        CLASS_HHT => CLASS_HHT,
        CLASS_TRBDF2 => CLASS_TRBDF2,
        CLASS_GENERALIZED_ALPHA => CLASS_GENERALIZED_ALPHA,
        CLASS_EXPLICIT_DIFFERENCE => CLASS_EXPLICIT_DIFFERENCE,
        other => {
            return Err(to_js_err(FeaError::bad_args(format!(
                "__feajsRegisterClass: unknown class {other:?}"
            ))))
        }
    };
    CLASS_CTORS.with(|m| {
        m.borrow_mut().insert(key, ctor);
    });
    Ok(())
}

fn class_ctor(name: &'static str) -> Option<JsValue> {
    CLASS_CTORS.with(|m| m.borrow().get(name).cloned())
}

/// `v instanceof Ctor`（沿 `Object.getPrototypeOf` 链；子类实例也通过）。
/// 注：JS 层不是安全边界——Proxy 若谎报 `__wbg_ptr` 仍可造成越界，与 wasm-bindgen 自身封具同级；
/// 这里防止的是裸 `{ __wbg_ptr: 1, ... }` 鸭子对象 / 普通 Proxy 伪造属性值的误用与类型混淆。
fn is_instance_of_registered(v: &JsValue, name: &'static str) -> bool {
    let Some(ctor) = class_ctor(name) else {
        return false;
    };
    let Ok(proto) = js_sys::Reflect::get(&ctor, &JsValue::from_str("prototype")) else {
        return false;
    };
    if proto.is_null() || proto.is_undefined() {
        return false;
    }
    let mut cur: JsValue = match js_sys::Reflect::get_prototype_of(v) {
        Ok(p) => p.into(),
        Err(_) => return false,
    };
    let mut depth = 0;
    while !cur.is_null() && depth < 64 {
        if cur == proto {
            return true;
        }
        cur = match js_sys::Reflect::get_prototype_of(&cur) {
            Ok(p) => p.into(),
            Err(_) => return false,
        };
        depth += 1;
    }
    false
}

/// 经**注册类的原型 getter** 读实例属性（读取属性描述符取 `get` 函数再 `call(v)`，
/// 不读实例自有属性 / 不被普通 Proxy 的 `get` 伪造值）。
fn class_getter_value(v: &JsValue, name: &'static str, prop: &str) -> Option<JsValue> {
    let ctor = class_ctor(name)?;
    let proto = js_sys::Reflect::get(&ctor, &JsValue::from_str("prototype")).ok()?;
    let proto_obj: &js_sys::Object = proto.dyn_ref()?;
    let key = js_sys::JsString::from(prop);
    let desc = js_sys::Object::get_own_property_descriptor_str::<JsValue>(proto_obj, &key).ok()?;
    let getter = desc.get_get()?;
    getter.call0(v).ok()
}

/// 读插件单元规格的必需有限数值选项（`ka` / `kt` 等）；缺省 / 非数 / 非有限 → `badArgs`。
fn plugin_finite_opt(spec: &JsValue, kind: &str, key: &str) -> Result<f64, FeaError> {
    let v = get_prop(spec, key).ok_or_else(|| {
        FeaError::bad_args(format!(
            "addElement: plugin element {kind:?}: missing numeric option {key:?}"
        ))
    })?;
    let f = v.as_f64().ok_or_else(|| {
        FeaError::bad_args(format!(
            "addElement: plugin element {kind:?}: option {key:?} must be a finite number"
        ))
    })?;
    if !f.is_finite() {
        return Err(FeaError::bad_args(format!(
            "addElement: plugin element {kind:?}: option {key:?} must be a finite number, got {f}"
        )));
    }
    Ok(f)
}

fn node_tag_from(v: &JsValue, what: &str) -> Result<i32, FeaError> {
    // 必须是 wasm `Node` 实例（`instanceof` 注册类；`{ __wbg_ptr: 1, ... }` 鸭子对象拒绝）
    if !is_instance_of_registered(v, CLASS_NODE) {
        return Err(FeaError::bad_args(format!(
            "{what} must be a Node handle returned by addNode()"
        )));
    }
    match class_getter_value(v, CLASS_NODE, "tag").and_then(|t| t.as_f64()) {
        Some(t) if t.fract() == 0.0 => Ok(t as i32),
        _ => Err(FeaError::bad_args(format!(
            "{what} must be a Node handle returned by addNode()"
        ))),
    }
}

/// 规格对象校验（M3-02）：必须是对象（`null`/primitive 拒绝）；`Object.keys` 中不在 `allowed` 的键 → `badArgs`。
fn check_opts_keys(opts: &JsValue, what: &str, allowed: &[&str]) -> Result<(), FeaError> {
    if opts.is_null() || !opts.is_object() || js_sys::Array::is_array(opts) {
        return Err(FeaError::bad_args(format!(
            "{what}: options must be a plain object (e.g. {{ i, j, ... }})"
        )));
    }
    let obj: &js_sys::Object = opts.unchecked_ref();
    for k in js_sys::Object::keys(obj).iter() {
        if let Some(key) = k.as_string() {
            if !allowed.contains(&key.as_str()) {
                return Err(FeaError::bad_args(format!(
                    "{what}: unknown option {key:?} (supported: {})",
                    allowed.join(", ")
                )));
            }
        }
    }
    Ok(())
}

/// 读可选布尔项（缺省/`undefined`/`null` → 默认值；非布尔 → `badArgs`）。
fn opt_bool(opts: &JsValue, what: &str, key: &str, default: bool) -> Result<bool, FeaError> {
    match get_prop(opts, key) {
        None => Ok(default),
        Some(v) if v.is_undefined() => Ok(default),
        Some(v) => v
            .as_bool()
            .ok_or_else(|| FeaError::bad_args(format!("{what}: option {key:?} must be a boolean"))),
    }
}

/// 读可选质量密度 `rho`（缺省/`undefined`/`null` → 0；有限、`≥ 0`；非数字/负 → `badArgs`，`NaN`/±Inf → `nonFinite`）。
fn opt_rho(opts: &JsValue, what: &str) -> Result<f64, FeaError> {
    let rho = opt_f64(opts, "rho")?.unwrap_or(0.0);
    if !rho.is_finite() {
        return Err(FeaError::NonFinite(format!("{what}: rho = {rho}")));
    }
    if rho < 0.0 {
        return Err(FeaError::bad_args(format!(
            "{what}: rho must be >= 0, got {rho}"
        )));
    }
    Ok(rho)
}

/// 解析单元质量选项对象（M3-07）：`{ rho?, consistent? }`；`undefined`/`null` → 缺省（`rho = 0`、
/// `consistent = false`）；非对象 / 未知键 / `consistent` 非布尔 / `rho` 非数 → `badArgs`；
/// `rho` NaN/Inf → `nonFinite`；`rho < 0` → `badArgs`。
fn parse_mass_options(v: &JsValue, what: &str) -> Result<(f64, bool), FeaError> {
    if v.is_undefined() || v.is_null() {
        return Ok((0.0, false));
    }
    check_opts_keys(v, what, &["rho", "consistent"])?;
    let rho = opt_rho(v, what)?;
    let consistent = opt_bool(v, what, "consistent", false)?;
    Ok((rho, consistent))
}

/// 解析 `equalDOF` / `rigidLink` 的可选第 4 参数（M7-15）：
/// `{ method?: "transformation" | "penalty", alpha?: number }`；省略 / `undefined` / `null` → 变换法。
/// `method` 缺省 `"transformation"`；`"penalty"` 的 `alpha` 缺省 `1e8`（须有限且 `> 0`：`NaN`/±Infinity →
/// `nonFinite`；`<= 0` / 非数 / 字符串 / 布尔 → `badArgs`）；未知键 / 非对象 / 数组 / 非法 method /
/// 变换法带 `alpha` → `badArgs`。
fn parse_constraint_opts(opts: Option<JsValue>, what: &str) -> Result<ConstraintMethod, FeaError> {
    let Some(v) = opts else {
        return Ok(ConstraintMethod::Transformation);
    };
    if v.is_undefined() || v.is_null() {
        return Ok(ConstraintMethod::Transformation);
    }
    // M7-15 审查修订：仅接受普通对象（`Object.prototype` 或 `null` 原型）；拒绝 `Date`/`RegExp`/类实例/
    // `Object.create({...})` 等带自定义原型的对象，避免原型链上的 `method`/`alpha` 被误读。
    let is_plain = js_sys::Function::new_with_args(
        "o",
        "const p = Object.getPrototypeOf(o); return p === Object.prototype || p === null;",
    )
    .call1(&JsValue::UNDEFINED, &v)
    .ok()
    .and_then(|b| b.as_bool())
    .unwrap_or(false);
    if !is_plain {
        return Err(FeaError::bad_args(format!(
            "{what}: options must be a plain object (e.g. {{ method: \"penalty\", alpha: 1e8 }})"
        )));
    }
    check_opts_keys(&v, what, &["method", "alpha"])?;
    let own = |key: &str| -> Option<JsValue> {
        // 仅读自有属性（普通对象 + 无原型污染）；`undefined` 视同未给（与 `get_prop` 风格一致）。
        let got = js_sys::Function::new_with_args(
            "o,k",
            "return Object.prototype.hasOwnProperty.call(o,k) ? o[k] : undefined",
        )
        .call2(&JsValue::UNDEFINED, &v, &JsValue::from_str(key))
        .ok()?;
        if got.is_undefined() || got.is_null() {
            None
        } else {
            Some(got)
        }
    };
    let method_name = match own("method") {
        None => "transformation".to_string(),
        Some(mv) => mv.as_string().ok_or_else(|| {
            FeaError::bad_args(format!(
                "{what}: method must be \"transformation\" or \"penalty\""
            ))
        })?,
    };
    match method_name.as_str() {
        "transformation" => {
            if own("alpha").is_some() {
                return Err(FeaError::bad_args(format!(
                    "{what}: alpha is only allowed with method \"penalty\""
                )));
            }
            Ok(ConstraintMethod::Transformation)
        }
        "penalty" => {
            let alpha = match own("alpha") {
                None => ConstraintMethod::DEFAULT_PENALTY_ALPHA,
                Some(av) => {
                    let f = av.as_f64().ok_or_else(|| {
                        FeaError::bad_args(format!("{what}: alpha must be a finite number > 0"))
                    })?;
                    if !f.is_finite() {
                        return Err(FeaError::NonFinite(format!("{what}: alpha = {f}")));
                    }
                    if f <= 0.0 {
                        return Err(FeaError::bad_args(format!(
                            "{what}: alpha must be > 0, got {f}"
                        )));
                    }
                    f
                }
            };
            Ok(ConstraintMethod::Penalty { alpha })
        }
        other => Err(FeaError::bad_args(format!(
            "{what}: unknown method {other:?} (expected \"transformation\" or \"penalty\")"
        ))),
    }
}

fn element_tag_from(v: &JsValue, what: &str) -> Result<i32, FeaError> {
    // 必须是 wasm `ElementRef` 实例（带 `__wbg_ptr` 与整数 `tag`）；拒绝裸对象
    let is_instance = js_sys::Reflect::get(v, &JsValue::from_str("__wbg_ptr"))
        .ok()
        .and_then(|p| p.as_f64())
        .map(|p| p != 0.0)
        .unwrap_or(false);
    // 且必须带 ElementRef 的 `basicForce()` 方法（Node 等其它 wasm 实例无此方法 → 拒绝错类型句柄）
    let has_basic_force = js_sys::Reflect::get(v, &JsValue::from_str("basicForce"))
        .ok()
        .map(|f| f.is_function())
        .unwrap_or(false);
    if !is_instance || !has_basic_force {
        return Err(FeaError::bad_args(format!(
            "{what} must be an ElementRef returned by addElement()"
        )));
    }
    match get_prop(v, "tag").and_then(|t| t.as_f64()) {
        Some(t) if t.fract() == 0.0 => Ok(t as i32),
        _ => Err(FeaError::bad_args(format!(
            "{what} must be an ElementRef returned by addElement()"
        ))),
    }
}

#[wasm_bindgen]
impl Truss {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Truss, JsValue> {
        check_opts_keys(
            &opts,
            "Truss",
            &["i", "j", "A", "material", "rho", "consistent"],
        )
        .map_err(to_js_err)?;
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
        let mat_js = get_prop(&opts, "material").ok_or_else(|| {
            to_js_err(FeaError::bad_args("Truss: option \"material\" is required"))
        })?;
        let mat = MatSpec::from_js(&mat_js).map_err(to_js_err)?;
        let rho = opt_rho(&opts, "Truss").map_err(to_js_err)?;
        let consistent = opt_bool(&opts, "Truss", "consistent", false).map_err(to_js_err)?;
        Ok(Truss {
            i,
            j,
            a,
            mat,
            rho,
            consistent,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Truss".to_string()
    }

    /// 质量密度（M3-02；0 = 无质量）。
    #[wasm_bindgen(getter)]
    pub fn rho(&self) -> f64 {
        self.rho
    }

    /// 是否一致质量（false = 集中，默认）。
    #[wasm_bindgen(getter)]
    pub fn consistent(&self) -> bool {
        self.consistent
    }
}

// ---------------------------------------------------------------------------
// 2D/3D 连续体单元规格（M4）：FourNodeQuad / Tri31 / SSPquad / Brick / SSPbrick
// ---------------------------------------------------------------------------

/// 连续体材料规格（M4-01：目前仅 `ElasticIsotropic`；从 JS 材料对象读取，`build()` 生成内核材料）。
#[derive(Clone, Debug)]
struct NDMaterialSpec {
    e: f64,
    nu: f64,
}

impl NDMaterialSpec {
    fn from_js(v: &JsValue) -> Result<Self, FeaError> {
        // 必须是真实 wasm `ElasticIsotropic` 实例（带内部指针 `__wbg_ptr`），拒绝
        // `{ kind: "ElasticIsotropic", E, nu }` 之类手写鸭子对象（M4-01 审查 minor）。
        let is_instance = js_sys::Reflect::get(v, &JsValue::from_str("__wbg_ptr"))
            .ok()
            .and_then(|p| p.as_f64())
            .map(|p| p != 0.0)
            .unwrap_or(false);
        if !is_instance {
            return Err(FeaError::bad_args(
                "material: expected an ElasticIsotropic instance (new ElasticIsotropic({ E, nu }))",
            ));
        }
        let kind = get_prop(v, "kind")
            .and_then(|k| k.as_string())
            .ok_or_else(|| {
                FeaError::bad_args("material: expected ElasticIsotropic ({ kind, E, nu })")
            })?;
        if kind != "ElasticIsotropic" {
            return Err(FeaError::bad_args(format!(
                "material: unsupported kind {kind:?} (expected ElasticIsotropic)"
            )));
        }
        let e = get_f64(v, "E")?;
        let nu = get_f64(v, "nu")?;
        let params = params_from_pairs(&[("E", e), ("nu", nu)]);
        crate::js_material::with_builtin_registry(|r| r.create_nd("ElasticIsotropic", &params))?;
        Ok(Self { e, nu })
    }

    fn build(&self) -> Result<Box<dyn NDMaterial>, FeaError> {
        let params = params_from_pairs(&[("E", self.e), ("nu", self.nu)]);
        crate::js_material::with_builtin_registry(|r| r.create_nd("ElasticIsotropic", &params))
    }
}

fn node_array_from(v: &JsValue, what: &str, n: usize) -> Result<Vec<i32>, FeaError> {
    if !js_sys::Array::is_array(v) {
        return Err(FeaError::bad_args(format!(
            "{what}: expected an array of {n} Node handles"
        )));
    }
    let arr = js_sys::Array::from(v);
    if arr.length() as usize != n {
        return Err(FeaError::bad_args(format!(
            "{what}: expected {n} Node handles, got {}",
            arr.length()
        )));
    }
    let mut out = Vec::with_capacity(n);
    for (i, x) in arr.iter().enumerate() {
        out.push(node_tag_from(&x, &format!("{what}[{i}]"))?);
    }
    Ok(out)
}

/// 解析壳截面对象（M4-03）：必须是真实 wasm `ElasticMembranePlateSection` 实例
/// （带 `__wbg_ptr` 且 `kind == "ElasticMembranePlateSection"`），拒绝手写鸭子对象。
fn shell_section_from_js(
    v: &JsValue,
    what: &str,
) -> Result<CoreElasticMembranePlateSection, FeaError> {
    // 必须是 wasm `ElasticMembranePlateSection` 实例（`instanceof` 注册类；鸭子对象/属性伪造拒绝）
    if !is_instance_of_registered(v, CLASS_SHELL_SECTION) {
        return Err(FeaError::bad_args(format!(
            "{what}: expected an ElasticMembranePlateSection instance (new ElasticMembranePlateSection({{ E, nu, h }}))"
        )));
    }
    let read = |prop: &str| -> Result<f64, FeaError> {
        class_getter_value(v, CLASS_SHELL_SECTION, prop)
            .and_then(|x| x.as_f64())
            .ok_or_else(|| {
                FeaError::bad_args(format!(
                    "{what}: ElasticMembranePlateSection.{prop} is not readable"
                ))
            })
    };
    let e = read("E")?;
    let nu = read("nu")?;
    let h = read("h")?;
    CoreElasticMembranePlateSection::new(e, nu, h)
}

fn parse_thickness(opts: &JsValue, what: &str) -> Result<f64, FeaError> {
    let t = opt_f64(opts, "thickness")?.unwrap_or(1.0);
    if !t.is_finite() {
        return Err(FeaError::NonFinite(format!("{what}: thickness = {t}")));
    }
    if t <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "{what}: thickness must be > 0, got {t}"
        )));
    }
    Ok(t)
}

fn parse_stress_form(opts: &JsValue, what: &str) -> Result<(StressForm, String), FeaError> {
    let Some(v) = get_prop(opts, "type") else {
        return Ok((StressForm::PlaneStress, "PlaneStress".to_string()));
    };
    let s = v.as_string().ok_or_else(|| {
        FeaError::bad_args(format!(
            "{what}: option \"type\" must be \"PlaneStress\" or \"PlaneStrain\""
        ))
    })?;
    match s.as_str() {
        "PlaneStress" => Ok((StressForm::PlaneStress, s)),
        "PlaneStrain" => Ok((StressForm::PlaneStrain, s)),
        other => Err(FeaError::bad_args(format!(
            "{what}: unknown type {other:?} (expected \"PlaneStress\" or \"PlaneStrain\")"
        ))),
    }
}

/// `new FourNodeQuad({ nodes: [n1,n2,n3,n4], material, thickness?, type? })` — 4 节点平面连续体规格对象。
#[wasm_bindgen]
pub struct FourNodeQuad {
    nodes: [i32; 4],
    thickness: f64,
    stress_form: StressForm,
    mat: NDMaterialSpec,
}

#[wasm_bindgen]
impl FourNodeQuad {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<FourNodeQuad, JsValue> {
        check_opts_keys(
            &opts,
            "FourNodeQuad",
            &["nodes", "material", "thickness", "type"],
        )
        .map_err(to_js_err)?;
        let nodes_js = get_prop(&opts, "nodes").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "FourNodeQuad: option \"nodes\" is required",
            ))
        })?;
        let nodes = node_array_from(&nodes_js, "FourNodeQuad: nodes", 4).map_err(to_js_err)?;
        let mat_js = get_prop(&opts, "material").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "FourNodeQuad: option \"material\" is required",
            ))
        })?;
        let mat = NDMaterialSpec::from_js(&mat_js).map_err(to_js_err)?;
        let thickness = parse_thickness(&opts, "FourNodeQuad").map_err(to_js_err)?;
        let (stress_form, _) = parse_stress_form(&opts, "FourNodeQuad").map_err(to_js_err)?;
        Ok(FourNodeQuad {
            nodes: [nodes[0], nodes[1], nodes[2], nodes[3]],
            thickness,
            stress_form,
            mat,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "FourNodeQuad".to_string()
    }

    #[wasm_bindgen(getter)]
    pub fn thickness(&self) -> f64 {
        self.thickness
    }
}

/// `new Tri31({ nodes: [n1,n2,n3], material, thickness?, type? })` — 3 节点常应变三角形规格对象。
#[wasm_bindgen]
pub struct Tri31 {
    nodes: [i32; 3],
    thickness: f64,
    stress_form: StressForm,
    mat: NDMaterialSpec,
}

#[wasm_bindgen]
impl Tri31 {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Tri31, JsValue> {
        check_opts_keys(&opts, "Tri31", &["nodes", "material", "thickness", "type"])
            .map_err(to_js_err)?;
        let nodes_js = get_prop(&opts, "nodes")
            .ok_or_else(|| to_js_err(FeaError::bad_args("Tri31: option \"nodes\" is required")))?;
        let nodes = node_array_from(&nodes_js, "Tri31: nodes", 3).map_err(to_js_err)?;
        let mat_js = get_prop(&opts, "material").ok_or_else(|| {
            to_js_err(FeaError::bad_args("Tri31: option \"material\" is required"))
        })?;
        let mat = NDMaterialSpec::from_js(&mat_js).map_err(to_js_err)?;
        let thickness = parse_thickness(&opts, "Tri31").map_err(to_js_err)?;
        let (stress_form, _) = parse_stress_form(&opts, "Tri31").map_err(to_js_err)?;
        Ok(Tri31 {
            nodes: [nodes[0], nodes[1], nodes[2]],
            thickness,
            stress_form,
            mat,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Tri31".to_string()
    }

    #[wasm_bindgen(getter)]
    pub fn thickness(&self) -> f64 {
        self.thickness
    }
}

/// `new SSPquad({ nodes: [n1,n2,n3,n4], material, thickness?, type? })` — 4 节点单点稳定化平面连续体规格对象（M4-02）。
#[allow(non_camel_case_types)]
#[wasm_bindgen]
pub struct SSPquad {
    nodes: [i32; 4],
    thickness: f64,
    stress_form: StressForm,
    mat: NDMaterialSpec,
}

#[wasm_bindgen]
impl SSPquad {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<SSPquad, JsValue> {
        check_opts_keys(
            &opts,
            "SSPquad",
            &["nodes", "material", "thickness", "type"],
        )
        .map_err(to_js_err)?;
        let nodes_js = get_prop(&opts, "nodes").ok_or_else(|| {
            to_js_err(FeaError::bad_args("SSPquad: option \"nodes\" is required"))
        })?;
        let nodes = node_array_from(&nodes_js, "SSPquad: nodes", 4).map_err(to_js_err)?;
        let mat_js = get_prop(&opts, "material").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "SSPquad: option \"material\" is required",
            ))
        })?;
        let mat = NDMaterialSpec::from_js(&mat_js).map_err(to_js_err)?;
        let thickness = parse_thickness(&opts, "SSPquad").map_err(to_js_err)?;
        let (stress_form, _) = parse_stress_form(&opts, "SSPquad").map_err(to_js_err)?;
        Ok(SSPquad {
            nodes: [nodes[0], nodes[1], nodes[2], nodes[3]],
            thickness,
            stress_form,
            mat,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "SSPquad".to_string()
    }

    #[wasm_bindgen(getter)]
    pub fn thickness(&self) -> f64 {
        self.thickness
    }
}

/// `new Brick({ nodes: [n1..n8], material })` — 8 节点全积分六面体规格对象（M4-02）。
#[wasm_bindgen]
pub struct Brick {
    nodes: [i32; 8],
    mat: NDMaterialSpec,
}

#[wasm_bindgen]
impl Brick {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Brick, JsValue> {
        check_opts_keys(&opts, "Brick", &["nodes", "material"]).map_err(to_js_err)?;
        let nodes_js = get_prop(&opts, "nodes")
            .ok_or_else(|| to_js_err(FeaError::bad_args("Brick: option \"nodes\" is required")))?;
        let nodes = node_array_from(&nodes_js, "Brick: nodes", 8).map_err(to_js_err)?;
        let mat_js = get_prop(&opts, "material").ok_or_else(|| {
            to_js_err(FeaError::bad_args("Brick: option \"material\" is required"))
        })?;
        let mat = NDMaterialSpec::from_js(&mat_js).map_err(to_js_err)?;
        Ok(Brick {
            nodes: [
                nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[7],
            ],
            mat,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Brick".to_string()
    }
}

/// `new SSPbrick({ nodes: [n1..n8], material })` — 8 节点单点稳定化六面体规格对象（M4-02）。
#[allow(non_camel_case_types)]
#[wasm_bindgen]
pub struct SSPbrick {
    nodes: [i32; 8],
    mat: NDMaterialSpec,
}

#[wasm_bindgen]
impl SSPbrick {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<SSPbrick, JsValue> {
        check_opts_keys(&opts, "SSPbrick", &["nodes", "material"]).map_err(to_js_err)?;
        let nodes_js = get_prop(&opts, "nodes").ok_or_else(|| {
            to_js_err(FeaError::bad_args("SSPbrick: option \"nodes\" is required"))
        })?;
        let nodes = node_array_from(&nodes_js, "SSPbrick: nodes", 8).map_err(to_js_err)?;
        let mat_js = get_prop(&opts, "material").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "SSPbrick: option \"material\" is required",
            ))
        })?;
        let mat = NDMaterialSpec::from_js(&mat_js).map_err(to_js_err)?;
        Ok(SSPbrick {
            nodes: [
                nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[7],
            ],
            mat,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "SSPbrick".to_string()
    }
}

/// `new ShellMITC4({ nodes: [n1,n2,n3,n4], section })` — 4 节点 MITC4 平壳规格对象（M4-03）。
#[allow(non_camel_case_types)]
#[wasm_bindgen]
pub struct ShellMITC4 {
    nodes: [i32; 4],
    section: CoreElasticMembranePlateSection,
}

#[wasm_bindgen]
impl ShellMITC4 {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<ShellMITC4, JsValue> {
        check_opts_keys(&opts, "ShellMITC4", &["nodes", "section"]).map_err(to_js_err)?;
        let nodes_js = get_prop(&opts, "nodes").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "ShellMITC4: option \"nodes\" is required",
            ))
        })?;
        let nodes = node_array_from(&nodes_js, "ShellMITC4: nodes", 4).map_err(to_js_err)?;
        let sec_js = get_prop(&opts, "section").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "ShellMITC4: option \"section\" is required",
            ))
        })?;
        let section = shell_section_from_js(&sec_js, "ShellMITC4: section").map_err(to_js_err)?;
        Ok(ShellMITC4 {
            nodes: [nodes[0], nodes[1], nodes[2], nodes[3]],
            section,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "ShellMITC4".to_string()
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

/// `new PDelta2D()` — 2D P-Δ 几何变换（M2-05b）。仅作为 `transform` 选项传给单元构造器。
#[wasm_bindgen]
pub struct PDelta2D;

#[wasm_bindgen]
impl PDelta2D {
    #[wasm_bindgen(constructor)]
    pub fn new() -> PDelta2D {
        PDelta2D
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "PDelta2D".to_string()
    }
}

impl Default for PDelta2D {
    fn default() -> Self {
        PDelta2D
    }
}

/// `new Linear3D({ vecxz?: [x, y, z] })` — 3D 线性几何变换（M2-06）。`vecxz` 缺省 `[0, 0, 1]`。
#[wasm_bindgen]
pub struct Linear3D {
    vecxz: [f64; 3],
}

#[wasm_bindgen]
impl Linear3D {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Linear3D, JsValue> {
        let mut vecxz = [0.0f64, 0.0, 1.0];
        let mut provided = false;
        if !opts.is_undefined() && !opts.is_null() {
            if let Some(v) = get_prop(&opts, "vecxz") {
                if !v.is_undefined() && !v.is_null() {
                    let vals = to_f64_array(&v, "Linear3D: vecxz")?;
                    if vals.len() != 3 {
                        return Err(to_js_err(FeaError::bad_args(format!(
                            "Linear3D: vecxz must have 3 components, got {}",
                            vals.len()
                        ))));
                    }
                    vecxz = [vals[0], vals[1], vals[2]];
                    provided = true;
                }
            }
        }
        let _ = provided;
        let lin = CoreLinear3D::new(vecxz).map_err(to_js_err)?;
        Ok(Linear3D { vecxz: lin.vecxz })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Linear3D".to_string()
    }

    /// `vecxz`（3 元数组）。
    #[wasm_bindgen(getter)]
    pub fn vecxz(&self) -> Vec<f64> {
        self.vecxz.to_vec()
    }
}

// ---------------------------------------------------------------------------
// ElasticBeamColumn3D
// ---------------------------------------------------------------------------

/// `new ElasticBeamColumn3D({ i, j, A, E, G, J, Iy, Iz, transform?, rho?, consistent? })` — 3D 弹性梁柱单元规格对象（M2-06；`rho`/`consistent`：M3-07）。
#[wasm_bindgen]
pub struct ElasticBeamColumn3D {
    i: i32,
    j: i32,
    a: f64,
    e: f64,
    g: f64,
    jt: f64,
    iy: f64,
    iz: f64,
    vecxz: [f64; 3],
    rho: f64,
    consistent: bool,
}

#[wasm_bindgen]
impl ElasticBeamColumn3D {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<ElasticBeamColumn3D, JsValue> {
        check_opts_keys(
            &opts,
            "ElasticBeamColumn3D",
            &[
                "i",
                "j",
                "A",
                "E",
                "G",
                "J",
                "Iy",
                "Iz",
                "transform",
                "rho",
                "consistent",
            ],
        )
        .map_err(to_js_err)?;
        let i_js = get_prop(&opts, "i").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "ElasticBeamColumn3D: option \"i\" is required",
            ))
        })?;
        let j_js = get_prop(&opts, "j").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "ElasticBeamColumn3D: option \"j\" is required",
            ))
        })?;
        let i = node_tag_from(&i_js, "ElasticBeamColumn3D: i").map_err(to_js_err)?;
        let j = node_tag_from(&j_js, "ElasticBeamColumn3D: j").map_err(to_js_err)?;
        let mut vals = [0.0f64; 6];
        for (idx, name) in ["A", "E", "G", "J", "Iy", "Iz"].into_iter().enumerate() {
            let v = get_f64(&opts, name).map_err(to_js_err)?;
            if !v.is_finite() {
                return Err(to_js_err(FeaError::NonFinite(format!(
                    "ElasticBeamColumn3D: {name} = {v}"
                ))));
            }
            if v <= 0.0 {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "ElasticBeamColumn3D: {name} must be > 0, got {v}"
                ))));
            }
            vals[idx] = v;
        }
        let mut vecxz = [0.0f64, 0.0, 1.0];
        if let Some(t) = get_prop(&opts, "transform") {
            if !t.is_null() && !t.is_undefined() {
                let k = get_prop(&t, "kind")
                    .and_then(|v| v.as_string())
                    .ok_or_else(|| {
                        to_js_err(FeaError::bad_args(
                            "ElasticBeamColumn3D: transform must be a Linear3D instance",
                        ))
                    })?;
                if k != "Linear3D" {
                    return Err(to_js_err(FeaError::bad_args(format!(
                        "ElasticBeamColumn3D: unknown transform kind {k:?} (expected Linear3D)"
                    ))));
                }
                let v = get_prop(&t, "vecxz")
                    .ok_or_else(|| to_js_err(FeaError::bad_args("Linear3D: missing vecxz")))?;
                let arr = to_f64_array(&v, "Linear3D: vecxz")?;
                if arr.len() != 3 {
                    return Err(to_js_err(FeaError::bad_args(format!(
                        "Linear3D: vecxz must have 3 components, got {}",
                        arr.len()
                    ))));
                }
                vecxz = [arr[0], arr[1], arr[2]];
                CoreLinear3D::new(vecxz).map_err(to_js_err)?;
            }
        }
        let rho = opt_rho(&opts, "ElasticBeamColumn3D").map_err(to_js_err)?;
        let consistent =
            opt_bool(&opts, "ElasticBeamColumn3D", "consistent", false).map_err(to_js_err)?;
        Ok(ElasticBeamColumn3D {
            i,
            j,
            a: vals[0],
            e: vals[1],
            g: vals[2],
            jt: vals[3],
            iy: vals[4],
            iz: vals[5],
            vecxz,
            rho,
            consistent,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "ElasticBeamColumn3D".to_string()
    }

    /// 质量密度（M3-07；0 = 无质量）。
    #[wasm_bindgen(getter)]
    pub fn rho(&self) -> f64 {
        self.rho
    }

    /// 是否一致质量（false = 集中，默认）。
    #[wasm_bindgen(getter)]
    pub fn consistent(&self) -> bool {
        self.consistent
    }
}

/// 解析 `transform` 选项：`null/undefined` 或 `Linear2D` → `false`；`PDelta2D` → `true`。
fn parse_pdelta(v: &JsValue) -> Result<bool, FeaError> {
    if v.is_undefined() || v.is_null() {
        return Ok(false);
    }
    let kind = get_prop(v, "kind")
        .and_then(|k| k.as_string())
        .ok_or_else(|| FeaError::bad_args("transform: expected Linear2D or PDelta2D"))?;
    match kind.as_str() {
        "Linear2D" => Ok(false),
        "PDelta2D" => Ok(true),
        other => Err(FeaError::bad_args(format!(
            "transform: unknown transform kind {other:?} (expected Linear2D or PDelta2D)"
        ))),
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
    pdelta: bool,
    rho: f64,
    consistent: bool,
}

#[wasm_bindgen]
impl ElasticBeamColumn2D {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<ElasticBeamColumn2D, JsValue> {
        check_opts_keys(
            &opts,
            "ElasticBeamColumn2D",
            &["i", "j", "A", "E", "I", "transform", "rho", "consistent"],
        )
        .map_err(to_js_err)?;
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
        let mut pdelta = false;
        if let Some(t) = get_prop(&opts, "transform") {
            if !t.is_null() && !t.is_undefined() {
                let k = get_prop(&t, "kind")
                    .and_then(|v| v.as_string())
                    .ok_or_else(|| {
                        to_js_err(FeaError::bad_args(
                            "ElasticBeamColumn2D: transform must be a transform instance (new Linear2D() / new PDelta2D())",
                        ))
                    })?;
                match k.as_str() {
                    "Linear2D" => {}
                    "PDelta2D" => pdelta = true,
                    other => {
                        return Err(to_js_err(FeaError::bad_args(format!(
                            "ElasticBeamColumn2D: unknown transform kind {other:?}"
                        ))))
                    }
                }
            }
        }
        let rho = opt_rho(&opts, "ElasticBeamColumn2D").map_err(to_js_err)?;
        let consistent =
            opt_bool(&opts, "ElasticBeamColumn2D", "consistent", false).map_err(to_js_err)?;
        Ok(ElasticBeamColumn2D {
            i,
            j,
            a: vals[0],
            e: vals[1],
            iz: vals[2],
            pdelta,
            rho,
            consistent,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "ElasticBeamColumn2D".to_string()
    }

    /// 质量密度（M3-02；0 = 无质量）。
    #[wasm_bindgen(getter)]
    pub fn rho(&self) -> f64 {
        self.rho
    }

    /// 是否一致质量（false = 集中，默认）。
    #[wasm_bindgen(getter)]
    pub fn consistent(&self) -> bool {
        self.consistent
    }
}

// ---------------------------------------------------------------------------
// CorotationalBeam2D（M7-14）
// ---------------------------------------------------------------------------

/// `new CorotationalBeam2D({ i, j, A, E, I, rho?, consistent? })` — 2D 共旋弹性梁单元规格对象。
#[wasm_bindgen]
pub struct CorotationalBeam2D {
    i: i32,
    j: i32,
    a: f64,
    e: f64,
    iz: f64,
    rho: f64,
    consistent: bool,
}

#[wasm_bindgen]
impl CorotationalBeam2D {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<CorotationalBeam2D, JsValue> {
        check_opts_keys(
            &opts,
            "CorotationalBeam2D",
            &["i", "j", "A", "E", "I", "rho", "consistent"],
        )
        .map_err(to_js_err)?;
        let i_js = get_prop(&opts, "i").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "CorotationalBeam2D: option \"i\" is required",
            ))
        })?;
        let j_js = get_prop(&opts, "j").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "CorotationalBeam2D: option \"j\" is required",
            ))
        })?;
        let i = node_tag_from(&i_js, "CorotationalBeam2D: i").map_err(to_js_err)?;
        let j = node_tag_from(&j_js, "CorotationalBeam2D: j").map_err(to_js_err)?;
        let mut vals = [0.0f64; 3];
        for (idx, name) in ["A", "E", "I"].into_iter().enumerate() {
            let v = get_f64(&opts, name).map_err(to_js_err)?;
            if !v.is_finite() {
                return Err(to_js_err(FeaError::NonFinite(format!(
                    "CorotationalBeam2D: {name} = {v}"
                ))));
            }
            if v <= 0.0 {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "CorotationalBeam2D: {name} must be > 0, got {v}"
                ))));
            }
            vals[idx] = v;
        }
        let rho = opt_rho(&opts, "CorotationalBeam2D").map_err(to_js_err)?;
        let consistent =
            opt_bool(&opts, "CorotationalBeam2D", "consistent", false).map_err(to_js_err)?;
        Ok(CorotationalBeam2D {
            i,
            j,
            a: vals[0],
            e: vals[1],
            iz: vals[2],
            rho,
            consistent,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "CorotationalBeam2D".to_string()
    }

    /// 质量密度（0 = 无质量）。
    #[wasm_bindgen(getter)]
    pub fn rho(&self) -> f64 {
        self.rho
    }

    /// 是否一致质量（false = 集中，默认）。
    #[wasm_bindgen(getter)]
    pub fn consistent(&self) -> bool {
        self.consistent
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

    /// `p.eleLoad(elRef, { type: "bodyForce", values: [bx, by] })` /
    /// `p.eleLoad(elRef, { type: "surfaceLoad", edge, values: [tx, ty] })`（M4-01）
    #[wasm_bindgen(js_name = eleLoad)]
    pub fn ele_load(&self, el: JsValue, opts: JsValue) -> Result<(), JsValue> {
        let element_tag = element_tag_from(&el, "eleLoad: el").map_err(to_js_err)?;
        check_opts_keys(&opts, "eleLoad", &["type", "values", "edge", "face"])
            .map_err(to_js_err)?;
        let type_js = get_prop(&opts, "type")
            .ok_or_else(|| to_js_err(FeaError::bad_args("eleLoad: option \"type\" is required")))?;
        let typ = type_js.as_string().ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "eleLoad: option \"type\" must be \"bodyForce\" or \"surfaceLoad\"",
            ))
        })?;
        let values_js = get_prop(&opts, "values").ok_or_else(|| {
            to_js_err(FeaError::bad_args("eleLoad: option \"values\" is required"))
        })?;
        let values = to_f64_array(&values_js, "eleLoad: values")?;
        if let Some((i, v)) = values.iter().enumerate().find(|(_, v)| !v.is_finite()) {
            return Err(to_js_err(FeaError::NonFinite(format!(
                "eleLoad: values[{i}] = {v}"
            ))));
        }
        let load = match typ.as_str() {
            "bodyForce" => {
                if get_prop(&opts, "edge").is_some() || get_prop(&opts, "face").is_some() {
                    return Err(to_js_err(FeaError::bad_args(
                        "eleLoad: bodyForce does not accept \"edge\"/\"face\"",
                    )));
                }
                EleLoad::BodyForce { values }
            }
            "surfaceLoad" => {
                // `edge`（2D 边）与 `face`（3D 面）同义且互斥；二选一必填（1-based 正整数）。
                // M4-03：`ShellMITC4` 整面荷载允许 `edge`/`face = 1` 或**省略**（省略 = 1）。
                let edge_prop = get_prop(&opts, "edge");
                let face_prop = get_prop(&opts, "face");
                if edge_prop.is_some() && face_prop.is_some() {
                    return Err(to_js_err(FeaError::bad_args(
                        "eleLoad: surfaceLoad accepts either \"edge\" (2D) or \"face\" (3D), not both",
                    )));
                }
                let edge = match (edge_prop, face_prop) {
                    (None, None) => {
                        let is_shell = {
                            let b = self.model.borrow();
                            b.domain
                                .elements
                                .get(&element_tag)
                                .map(|el| el.type_name() == "ShellMITC4")
                                .unwrap_or(false)
                        };
                        if is_shell {
                            1usize
                        } else {
                            return Err(to_js_err(FeaError::bad_args(
                                "eleLoad: surfaceLoad requires option \"edge\" (2D, 1-based) or \"face\" (3D, 1-based)",
                            )));
                        }
                    }
                    (Some(v), None) => {
                        let f = v.as_f64().ok_or_else(|| {
                            to_js_err(FeaError::bad_args(
                                "eleLoad: option \"edge\" must be an integer >= 1",
                            ))
                        })?;
                        if !f.is_finite() || f.fract() != 0.0 || f < 1.0 {
                            return Err(to_js_err(FeaError::bad_args(format!(
                                "eleLoad: option \"edge\" must be an integer >= 1, got {f}"
                            ))));
                        }
                        f as usize
                    }
                    (None, Some(v)) => {
                        let f = v.as_f64().ok_or_else(|| {
                            to_js_err(FeaError::bad_args(
                                "eleLoad: option \"face\" must be an integer >= 1",
                            ))
                        })?;
                        if !f.is_finite() || f.fract() != 0.0 || f < 1.0 {
                            return Err(to_js_err(FeaError::bad_args(format!(
                                "eleLoad: option \"face\" must be an integer >= 1, got {f}"
                            ))));
                        }
                        f as usize
                    }
                    (Some(_), Some(_)) => unreachable!(),
                };
                EleLoad::SurfaceLoad { edge, values }
            }
            other => {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "eleLoad: unknown type {other:?} (expected bodyForce / surfaceLoad)"
                ))))
            }
        };
        self.model
            .borrow_mut()
            .ele_load(self.index, element_tag, load)
            .map_err(to_js_err)
    }
}

// ---------------------------------------------------------------------------
// Analysis
// ---------------------------------------------------------------------------

/// `new Newmark({ gamma?, beta? })` — Newmark 时程积分参数（M3-01；默认 `gamma=0.5, beta=0.25` 平均加速度法）。
#[wasm_bindgen]
pub struct Newmark {
    gamma: f64,
    beta: f64,
}

#[wasm_bindgen]
impl Newmark {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Newmark, JsValue> {
        let (gamma, beta) = if opts.is_undefined() {
            (0.5, 0.25)
        } else {
            if opts.is_null() || !opts.is_object() {
                return Err(to_js_err(FeaError::bad_args(
                    "Newmark: options must be an object (e.g. { gamma: 0.5, beta: 0.25 })",
                )));
            }
            let obj: &js_sys::Object = opts.unchecked_ref();
            for k in js_sys::Object::keys(obj).iter() {
                if let Some(key) = k.as_string() {
                    if !matches!(key.as_str(), "gamma" | "beta") {
                        return Err(to_js_err(FeaError::bad_args(format!(
                            "Newmark: unknown option {key:?} (supported: gamma, beta)"
                        ))));
                    }
                }
            }
            let g = opt_f64(&opts, "gamma").map_err(to_js_err)?.unwrap_or(0.5);
            let b = opt_f64(&opts, "beta").map_err(to_js_err)?.unwrap_or(0.25);
            (g, b)
        };
        let nm = CoreNewmark::new(gamma, beta).map_err(to_js_err)?;
        Ok(Newmark {
            gamma: nm.gamma,
            beta: nm.beta,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn gamma(&self) -> f64 {
        self.gamma
    }

    #[wasm_bindgen(getter)]
    pub fn beta(&self) -> f64 {
        self.beta
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Newmark".to_string()
    }
}

/// `new HHT({ alpha? })` — HHT-α 时程积分器（M3-05；`alpha ∈ [0, 1]` 默认 `0.9`；`alpha = 1` 等价 Newmark
/// (0.5, 0.25)，越小数值阻尼越强）。`γ = 1.5 − alpha`，`β = (2 − alpha)²/4`。
#[wasm_bindgen]
pub struct HHT {
    alpha: f64,
}

#[wasm_bindgen]
impl HHT {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<HHT, JsValue> {
        let alpha = if opts.is_undefined() {
            0.9
        } else {
            if opts.is_null() || !opts.is_object() {
                return Err(to_js_err(FeaError::bad_args(
                    "HHT: options must be an object (e.g. { alpha: 0.9 })",
                )));
            }
            let obj: &js_sys::Object = opts.unchecked_ref();
            for k in js_sys::Object::keys(obj).iter() {
                if let Some(key) = k.as_string() {
                    if key != "alpha" {
                        return Err(to_js_err(FeaError::bad_args(format!(
                            "HHT: unknown option {key:?} (supported: alpha)"
                        ))));
                    }
                }
            }
            opt_f64(&opts, "alpha").map_err(to_js_err)?.unwrap_or(0.9)
        };
        let h = CoreHht::new(alpha).map_err(to_js_err)?;
        Ok(HHT { alpha: h.alpha })
    }

    #[wasm_bindgen(getter)]
    pub fn alpha(&self) -> f64 {
        self.alpha
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "HHT".to_string()
    }
}

/// `new TRBDF2()` — TRBDF2 时程积分器（M3-05；无参数；OpenSees 约定：不做子步，交替整步梯形 / BDF2）。
#[wasm_bindgen]
pub struct TRBDF2;

#[wasm_bindgen]
impl TRBDF2 {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<TRBDF2, JsValue> {
        if !opts.is_undefined() {
            if opts.is_null() || !opts.is_object() {
                return Err(to_js_err(FeaError::bad_args(
                    "TRBDF2: takes no options (construct as new TRBDF2())",
                )));
            }
            let obj: &js_sys::Object = opts.unchecked_ref();
            for k in js_sys::Object::keys(obj).iter() {
                if let Some(key) = k.as_string() {
                    return Err(to_js_err(FeaError::bad_args(format!(
                        "TRBDF2: unknown option {key:?} (takes no options)"
                    ))));
                }
            }
        }
        Ok(TRBDF2)
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "TRBDF2".to_string()
    }
}

/// 要求时程积分器为注册 wasm 类实例（M7-05 审查修订：拒绝裸 `{ kind, ... }` 对象；五种积分器一致契约）。
fn require_integrator_instance(
    v: &JsValue,
    class_name: &'static str,
    ctor: &str,
) -> Result<(), FeaError> {
    if is_instance_of_registered(v, class_name) {
        Ok(())
    } else {
        Err(FeaError::bad_args(format!(
            "analysis: transient integrator must be a {class_name} instance (construct with {ctor}); plain {{ kind: ... }} objects are not accepted"
        )))
    }
}

/// `new GeneralizedAlpha({ rhoInf?, alphaM?, alphaF?, gamma?, beta? })` — 广义-α 时程积分器（M7-05；
/// Chung–Hulbert 1993，clean-room）。
///
/// 默认 `rhoInf = 1.0`（无高频耗散；`alphaM = alphaF = 0.5, gamma = 0.5, beta = 0.25`）；
/// `rhoInf ∈ [0,1]` → `alphaM = (2ρ∞−1)/(ρ∞+1)`、`alphaF = ρ∞/(ρ∞+1)`、`gamma = 1/2 − alphaM + alphaF`、
/// `beta = (1 − alphaM + alphaF)²/4`。也可显式给 `alphaM`/`alphaF`（须成对；`alphaM ∈ [-1, 0.5]`、
/// `alphaF ∈ [0, 0.5]`、`alphaM ≤ alphaF`；与 `rhoInf` 同时给出 → `badArgs`）；显式 `gamma`/`beta`
/// 须满足 `gamma ≥ 1/2 − alphaM + alphaF`、`beta ≥ (gamma + 1/2)²/4`。`null`/`undefined` 视同缺省；
/// 未知键 → `badArgs`。
#[wasm_bindgen]
pub struct GeneralizedAlpha {
    rho_inf: f64,
    alpha_m: f64,
    alpha_f: f64,
    gamma: f64,
    beta: f64,
}

#[wasm_bindgen]
impl GeneralizedAlpha {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<GeneralizedAlpha, JsValue> {
        let (rho_inf, alpha_m, alpha_f, gamma, beta) = if opts.is_undefined() || opts.is_null() {
            (None, None, None, None, None)
        } else {
            check_opts_keys(
                &opts,
                "GeneralizedAlpha",
                &["rhoInf", "alphaM", "alphaF", "gamma", "beta"],
            )
            .map_err(to_js_err)?;
            (
                opt_f64(&opts, "rhoInf").map_err(to_js_err)?,
                opt_f64(&opts, "alphaM").map_err(to_js_err)?,
                opt_f64(&opts, "alphaF").map_err(to_js_err)?,
                opt_f64(&opts, "gamma").map_err(to_js_err)?,
                opt_f64(&opts, "beta").map_err(to_js_err)?,
            )
        };
        let ga = CoreGeneralizedAlpha::new(GeneralizedAlphaOptions {
            rho_inf,
            alpha_m,
            alpha_f,
            gamma,
            beta,
        })
        .map_err(to_js_err)?;
        Ok(GeneralizedAlpha {
            rho_inf: ga.rho_inf,
            alpha_m: ga.alpha_m,
            alpha_f: ga.alpha_f,
            gamma: ga.gamma,
            beta: ga.beta,
        })
    }

    #[wasm_bindgen(getter, js_name = rhoInf)]
    pub fn rho_inf(&self) -> f64 {
        self.rho_inf
    }

    #[wasm_bindgen(getter, js_name = alphaM)]
    pub fn alpha_m(&self) -> f64 {
        self.alpha_m
    }

    #[wasm_bindgen(getter, js_name = alphaF)]
    pub fn alpha_f(&self) -> f64 {
        self.alpha_f
    }

    #[wasm_bindgen(getter)]
    pub fn gamma(&self) -> f64 {
        self.gamma
    }

    #[wasm_bindgen(getter)]
    pub fn beta(&self) -> f64 {
        self.beta
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "GeneralizedAlpha".to_string()
    }
}

/// `new ExplicitDifference()` — 中心差分显式时程积分器（M7-05；无参数；`{}`/`null`/`undefined` 均可）。
///
/// 要求对角/集中质量（非对角非零项 → `badArgs`；自由 dof 对角质量须 > 0）且仅支持质量比例阻尼
/// `alphaM`（任一 `betaK* != 0` → `badArgs`）；条件稳定 `dt < 2/ω_max`（不自动调整 `dt`）。
/// 外载取 `P(t_n)` 推进 `u_{n+1}`（首步含 `P(0)`）；`iterations = [1]`、`norms = [0]`。
#[wasm_bindgen]
pub struct ExplicitDifference;

#[wasm_bindgen]
impl ExplicitDifference {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<ExplicitDifference, JsValue> {
        if !opts.is_undefined() && !opts.is_null() {
            check_opts_keys(&opts, "ExplicitDifference", &[]).map_err(to_js_err)?;
        }
        Ok(ExplicitDifference)
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "ExplicitDifference".to_string()
    }
}

enum AnalysisKind {
    Static {
        integrator: Integrator,
    },
    Transient {
        dt: f64,
        integrator: TransientIntegrator,
    },
}

/// `m.analysis("static" | "transient", {...})` 的返回值。
#[wasm_bindgen]
pub struct Analysis {
    model: Rc<RefCell<Session>>,
    solver: SolverKind,
    flow: AnalysisKind,
    algorithm: Algorithm,
    /// `a.iterations()` 历史（M3-04）：每次成功 `run` 的每步迭代次数。
    iterations_hist: Vec<f64>,
    /// `a.testNorms()` 历史（M3-04）：每步收敛测试的最终范数。
    norms_hist: Vec<f64>,
}

#[wasm_bindgen]
impl Analysis {
    /// `a.run(1) → { ok: true, steps: 1, iterations: [1], norms: [‖Δu‖], time: 0 }`
    ///
    /// 批量 `run(n)` 中途失败：已成功步仍计入诊断历史（`a.iterations()` / `a.testNorms()`，与
    /// recorder 一致）、错误照常抛出；失败步不计。见 spec M3-04 §2.2。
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
        let mut stats = RunStats::default();
        let res = {
            let mut m = self.model.borrow_mut();
            match self.flow {
                AnalysisKind::Static { integrator } => m.run_with_into(
                    self.solver,
                    steps as usize,
                    integrator,
                    self.algorithm,
                    &mut stats,
                ),
                AnalysisKind::Transient { dt, integrator } => m.run_transient_integrator_into(
                    self.solver,
                    steps as usize,
                    dt,
                    integrator,
                    self.algorithm,
                    &mut stats,
                ),
            }
        };
        // M3-04：累积诊断历史（先累计：成功后返回结果；中途失败时已成功步也入历史）
        self.iterations_hist
            .extend(stats.iterations.iter().map(|&v| v as f64));
        self.norms_hist.extend(stats.norms.iter().copied());
        res.map_err(to_js_err)?;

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
        let narr = js_sys::Array::new();
        for n in &stats.norms {
            narr.push(&JsValue::from_f64(*n));
        }
        set("norms", narr.into());
        set("time", JsValue::from_f64(stats.time));
        Ok(obj.into())
    }

    /// `a.iterations() → number[]`（M3-04）：自创建以来每次成功步的迭代次数（累积）。
    #[wasm_bindgen(js_name = iterations)]
    pub fn iterations(&self) -> js_sys::Array {
        let arr = js_sys::Array::new();
        for v in &self.iterations_hist {
            arr.push(&JsValue::from_f64(*v));
        }
        arr
    }

    /// `a.testNorms() → number[]`（M3-04）：每步收敛测试的最终范数（`‖Δu‖₂`；位移控制为 `‖R‖₂`）。
    #[wasm_bindgen(js_name = testNorms)]
    pub fn test_norms(&self) -> js_sys::Array {
        let arr = js_sys::Array::new();
        for v in &self.norms_hist {
            arr.push(&JsValue::from_f64(*v));
        }
        arr
    }

    /// `a.time`（M3-04）：当前模型时间。
    #[wasm_bindgen(getter)]
    pub fn time(&self) -> f64 {
        self.model.borrow().time
    }
}

/// 解析矩阵导出选项 `opts?`：`undefined`/`null`/`{}`/`{ binary: undefined }` → `false`；`{ binary: boolean }`；
/// 其他（含 `{ binary: null }` 等非布尔）→ `badArgs`。
fn parse_binary_flag(opts: &Option<JsValue>, what: &str) -> Result<bool, JsValue> {
    let Some(o) = opts else { return Ok(false) };
    if o.is_undefined() || o.is_null() {
        return Ok(false);
    }
    if !o.is_object() || js_sys::Array::is_array(o) {
        return Err(to_js_err(FeaError::bad_args(format!(
            "{what}: options must be an object (e.g. {{ binary: true }})"
        ))));
    }
    check_opts_keys(o, what, &["binary"]).map_err(to_js_err)?;
    // 显式检查属性是否存在：`{ binary: undefined }` 视为缺省；`{ binary: null }` 等非布尔 → badArgs
    let key = JsValue::from_str("binary");
    let has = js_sys::Reflect::has(o, &key).unwrap_or(false);
    if !has {
        return Ok(false);
    }
    let v = js_sys::Reflect::get(o, &key).unwrap_or(JsValue::UNDEFINED);
    if v.is_undefined() {
        return Ok(false);
    }
    v.as_bool().ok_or_else(|| {
        to_js_err(FeaError::bad_args(format!(
            "{what}: option \"binary\" must be a boolean"
        )))
    })
}

// ---------------------------------------------------------------------------
// Recorder（M3-04）
// ---------------------------------------------------------------------------

/// `m.recorder(...)` 的返回值：记录历史读取与文本导出（M3-04）。
#[wasm_bindgen]
pub struct Recorder {
    model: Rc<RefCell<Session>>,
    index: usize,
}

#[wasm_bindgen]
impl Recorder {
    /// `rec.values() → Float64Array`（按成功步顺序的响应值）
    pub fn values(&self) -> Vec<f64> {
        self.model
            .borrow()
            .recorders
            .get(self.index)
            .map(|r| r.values.clone())
            .unwrap_or_default()
    }

    /// `rec.times() → Float64Array`（对应时刻）
    pub fn times(&self) -> Vec<f64> {
        self.model
            .borrow()
            .recorders
            .get(self.index)
            .map(|r| r.times.clone())
            .unwrap_or_default()
    }

    /// `rec.length` → number（已记录样本数 = `times.len()`；M7-13 起与 `values.len()/width` 一致）
    #[wasm_bindgen(getter)]
    pub fn length(&self) -> usize {
        self.model
            .borrow()
            .recorders
            .get(self.index)
            .map(|r| r.times.len())
            .unwrap_or(0)
    }

    /// `rec.width` → number（通道宽度；M7-13：标量 1，`nodes × dofs` 向量 = `nodes.len()*dofs.len()`）
    #[wasm_bindgen(getter)]
    pub fn width(&self) -> usize {
        self.model
            .borrow()
            .recorders
            .get(self.index)
            .map(|r| r.width())
            .unwrap_or(1)
    }

    /// `rec.every` → number（采样间隔；M7-12，默认 1）
    #[wasm_bindgen(getter)]
    pub fn every(&self) -> usize {
        self.model
            .borrow()
            .recorders
            .get(self.index)
            .map(|r| r.every)
            .unwrap_or(1)
    }

    /// `rec.stepsSinceRecord` → number（距上次采样的成功步数；M7-12，`0 <= phase < every`）
    #[wasm_bindgen(getter, js_name = stepsSinceRecord)]
    pub fn steps_since_record(&self) -> usize {
        self.model
            .borrow()
            .recorders
            .get(self.index)
            .map(|r| r.steps_since_record)
            .unwrap_or(0)
    }

    /// `rec.toCSV() → string`：`time,value\n` 表头 + 每采样点一行（Rust `Display` 最短往返精度）。
    /// M7-13：`width == 1` 逐位不变；`width > 1` 时表头 `time,c0,c1,...,c{width-1}`、每样本一行
    /// width 个扁平值（第 s 行第 c 列 = `values[s*width + c]`）。
    #[wasm_bindgen(js_name = toCSV)]
    pub fn to_csv(&self) -> String {
        let b = self.model.borrow();
        let Some(r) = b.recorders.get(self.index) else {
            return String::new();
        };
        let w = r.width();
        if w == 1 {
            let mut s = String::from("time,value\n");
            for (t, v) in r.times.iter().zip(r.values.iter()) {
                s.push_str(&format!("{t},{v}\n"));
            }
            return s;
        }
        let mut s = String::from("time");
        for c in 0..w {
            s.push_str(&format!(",c{c}"));
        }
        s.push('\n');
        for (i, &t) in r.times.iter().enumerate() {
            let Some(row) = r.values.get(i * w..(i + 1) * w) else {
                break;
            };
            s.push_str(&format!("{t}"));
            for v in row {
                s.push_str(&format!(",{v}"));
            }
            s.push('\n');
        }
        s
    }

    /// `rec.clear() → void`：清空历史并把采样相位归零（`every` 不变；记录器仍挂在模型上，后续步继续记录）。
    pub fn clear(&self) {
        if let Some(r) = self.model.borrow_mut().recorders.get_mut(self.index) {
            r.times.clear();
            r.values.clear();
            r.steps_since_record = 0;
        }
    }
}

// ---------------------------------------------------------------------------
// EnvelopeRecorder（M3-06）
// ---------------------------------------------------------------------------

/// `m.envelopeRecorder(...)` 的返回值：包络极值与首次达到时刻（M3-06）。
/// 无有限样本时数值 getter 返回 `NaN`；`length` = 已记录成功步数。
#[wasm_bindgen]
pub struct EnvelopeRecorder {
    model: Rc<RefCell<Session>>,
    index: usize,
}

impl EnvelopeRecorder {
    fn with<R>(&self, f: impl FnOnce(&Envelope) -> R, default: R) -> R {
        self.model
            .borrow()
            .envelopes
            .get(self.index)
            .map(f)
            .unwrap_or(default)
    }
}

#[wasm_bindgen]
impl EnvelopeRecorder {
    /// `env.max() → number`（最大样本值；无有限样本 → NaN）
    pub fn max(&self) -> f64 {
        self.with(|e| e.max, f64::NAN)
    }

    /// `env.maxTime() → number`（`max` 首次达到时刻）
    #[wasm_bindgen(js_name = maxTime)]
    pub fn max_time(&self) -> f64 {
        self.with(|e| e.max_time, f64::NAN)
    }

    /// `env.min() → number`（最小样本值；无有限样本 → NaN）
    pub fn min(&self) -> f64 {
        self.with(|e| e.min, f64::NAN)
    }

    /// `env.minTime() → number`（`min` 首次达到时刻）
    #[wasm_bindgen(js_name = minTime)]
    pub fn min_time(&self) -> f64 {
        self.with(|e| e.min_time, f64::NAN)
    }

    /// `env.absMax() → number`（`|v|` 最大样本值本身，带符号；并列保留首次）
    #[wasm_bindgen(js_name = absMax)]
    pub fn abs_max(&self) -> f64 {
        self.with(|e| e.abs_max, f64::NAN)
    }

    /// `env.absMaxTime() → number`（`absMax` 首次达到时刻）
    #[wasm_bindgen(js_name = absMaxTime)]
    pub fn abs_max_time(&self) -> f64 {
        self.with(|e| e.abs_max_time, f64::NAN)
    }

    /// `env.length → number`（已记录采样样本数）
    #[wasm_bindgen(getter)]
    pub fn length(&self) -> usize {
        self.with(|e| e.count, 0)
    }

    /// `env.every` → number（采样间隔；M7-12，默认 1）
    #[wasm_bindgen(getter)]
    pub fn every(&self) -> usize {
        self.with(|e| e.every, 1)
    }

    /// `env.stepsSinceRecord` → number（距上次采样的成功步数；M7-12，`0 <= phase < every`）
    #[wasm_bindgen(getter, js_name = stepsSinceRecord)]
    pub fn steps_since_record(&self) -> usize {
        self.with(|e| e.steps_since_record, 0)
    }

    /// `env.clear() → void`（清空包络并把采样相位归零，`every` 不变；后续成功步继续记录）
    pub fn clear(&self) {
        if let Some(e) = self.model.borrow_mut().envelopes.get_mut(self.index) {
            e.clear();
        }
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

    /// `el.sectionForce() → Float64Array`（M2-04 纤维梁：各积分点 `[N, M]` 展平）
    #[wasm_bindgen(js_name = sectionForce)]
    pub fn section_force(&self) -> Result<Vec<f64>, JsValue> {
        self.model
            .borrow()
            .section_force(self.tag)
            .map_err(to_js_err)
    }

    /// `el.sectionDeformation() → Float64Array`（M2-04 纤维梁：各积分点 `[ε0, κ]` 展平）
    #[wasm_bindgen(js_name = sectionDeformation)]
    pub fn section_deformation(&self) -> Result<Vec<f64>, JsValue> {
        self.model
            .borrow()
            .section_deformation(self.tag)
            .map_err(to_js_err)
    }

    /// `el.stress() → Float64Array`（M4-01 连续体：各 GP `[σ11, σ22, τ12]` 展平；quad 12 元、tri31 3 元）
    pub fn stress(&self) -> Result<Vec<f64>, JsValue> {
        self.model
            .borrow()
            .element_stress(self.tag)
            .map_err(to_js_err)
    }

    /// `el.strain() → Float64Array`（M4-01 连续体：各 GP `[ε11, ε22, γ12]` 展平；quad 12 元、tri31 3 元）
    pub fn strain(&self) -> Result<Vec<f64>, JsValue> {
        self.model
            .borrow()
            .element_strain(self.tag)
            .map_err(to_js_err)
    }
}

// ---------------------------------------------------------------------------
// 梁积分规则（M2-04）：Legendre / Lobatto
// ---------------------------------------------------------------------------

fn integration_from_opts(opts: &JsValue, kind: &str) -> Result<IntegrationRule, FeaError> {
    let points = int_prop(opts, "points")?;
    let rule = match kind {
        "Legendre" => IntegrationRule::Legendre { points },
        "Lobatto" => IntegrationRule::Lobatto { points },
        other => {
            return Err(FeaError::bad_args(format!(
                "unknown integration kind {other:?} (expected Legendre / Lobatto)"
            )))
        }
    };
    rule.points_weights()?;
    Ok(rule)
}

/// `new Legendre({ points })` — Gauss–Legendre 积分（`points = 1..=5`，默认 `3`）。
#[wasm_bindgen]
pub struct Legendre {
    points: usize,
}

#[wasm_bindgen]
impl Legendre {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Legendre, JsValue> {
        let points = if opts.is_undefined() || opts.is_null() {
            3
        } else {
            int_prop(&opts, "points").map_err(to_js_err)?
        };
        IntegrationRule::Legendre { points }
            .points_weights()
            .map_err(to_js_err)?;
        Ok(Legendre { points })
    }

    #[wasm_bindgen(getter)]
    pub fn points(&self) -> u32 {
        self.points as u32
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Legendre".to_string()
    }
}

/// `new Lobatto({ points })` — Gauss–Lobatto 积分（含两端；`points = 2..=5`，默认 `3`）。
#[wasm_bindgen]
pub struct Lobatto {
    points: usize,
}

#[wasm_bindgen]
impl Lobatto {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Lobatto, JsValue> {
        let points = if opts.is_undefined() || opts.is_null() {
            3
        } else {
            int_prop(&opts, "points").map_err(to_js_err)?
        };
        IntegrationRule::Lobatto { points }
            .points_weights()
            .map_err(to_js_err)?;
        Ok(Lobatto { points })
    }

    #[wasm_bindgen(getter)]
    pub fn points(&self) -> u32 {
        self.points as u32
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Lobatto".to_string()
    }
}

/// 解析 `DispBeamColumn2D` 的 `integration` 选项：`null/undefined` → `Legendre{3}`；
/// 否则须为 `Legendre`/`Lobatto` 对象（读 `kind` 与 `points`）。
fn parse_integration(v: &JsValue) -> Result<IntegrationRule, FeaError> {
    if v.is_undefined() || v.is_null() {
        return Ok(IntegrationRule::Legendre { points: 3 });
    }
    let kind = get_prop(v, "kind")
        .and_then(|k| k.as_string())
        .ok_or_else(|| FeaError::bad_args("integration: expected Legendre or Lobatto"))?;
    let points = get_f64(v, "points")?;
    if !points.is_finite() {
        return Err(FeaError::NonFinite(format!(
            "integration: points = {points}"
        )));
    }
    if points.fract() != 0.0 || points < 1.0 {
        return Err(FeaError::bad_args(format!(
            "integration: points must be a positive integer, got {points}"
        )));
    }
    integration_from_opts(v, &kind)
}

// ---------------------------------------------------------------------------
// Concrete01
// ---------------------------------------------------------------------------

/// `new Concrete01({ fpc, epsc0, fpcu, epsU })` — 单轴 Kent–Scott–Park 混凝土（无受拉）。
#[wasm_bindgen]
pub struct Concrete01 {
    fpc: f64,
    epsc0: f64,
    fpcu: f64,
    epsu: f64,
}

#[wasm_bindgen]
impl Concrete01 {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Concrete01, JsValue> {
        let fpc = get_f64(&opts, "fpc").map_err(to_js_err)?;
        let epsc0 = get_f64(&opts, "epsc0").map_err(to_js_err)?;
        let fpcu = get_f64(&opts, "fpcu").map_err(to_js_err)?;
        let epsu = get_f64(&opts, "epsU").map_err(to_js_err)?;
        CoreConcrete01::new(fpc, epsc0, fpcu, epsu).map_err(to_js_err)?;
        Ok(Concrete01 {
            fpc,
            epsc0,
            fpcu,
            epsu,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn fpc(&self) -> f64 {
        self.fpc
    }

    #[wasm_bindgen(getter)]
    pub fn epsc0(&self) -> f64 {
        self.epsc0
    }

    #[wasm_bindgen(getter)]
    pub fn fpcu(&self) -> f64 {
        self.fpcu
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn epsU(&self) -> f64 {
        self.epsu
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Concrete01".to_string()
    }
}

/// `new Concrete02({ fpc, epsc0, fpcu, epsU, lambda?, ft?, Ets? })` — 单轴混凝土（M2-05c；线性受拉软化 + 循环退化）。
/// `lambda` 缺省 0.1；`ft` 缺省 0.1·|fpc|；`Ets` 缺省 0.1·|fpc|/|epsc0|（OpenSees 缺省值）。
#[wasm_bindgen]
pub struct Concrete02 {
    fpc: f64,
    epsc0: f64,
    fpcu: f64,
    epsu: f64,
    lambda: f64,
    ft: f64,
    ets: f64,
}

#[wasm_bindgen]
impl Concrete02 {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Concrete02, JsValue> {
        let fpc = get_f64(&opts, "fpc").map_err(to_js_err)?;
        let epsc0 = get_f64(&opts, "epsc0").map_err(to_js_err)?;
        let fpcu = get_f64(&opts, "fpcu").map_err(to_js_err)?;
        let epsu = get_f64(&opts, "epsU").map_err(to_js_err)?;
        let lambda = opt_f64(&opts, "lambda").map_err(to_js_err)?.unwrap_or(0.1);
        let ft = opt_f64(&opts, "ft")
            .map_err(to_js_err)?
            .unwrap_or(0.1 * fpc.abs());
        let ets = opt_f64(&opts, "Ets")
            .map_err(to_js_err)?
            .unwrap_or(0.1 * fpc.abs() / epsc0.abs());
        CoreConcrete02::new(fpc, epsc0, fpcu, epsu, lambda, ft, ets).map_err(to_js_err)?;
        Ok(Concrete02 {
            fpc,
            epsc0,
            fpcu,
            epsu,
            lambda,
            ft,
            ets,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn fpc(&self) -> f64 {
        self.fpc
    }

    #[wasm_bindgen(getter)]
    pub fn epsc0(&self) -> f64 {
        self.epsc0
    }

    #[wasm_bindgen(getter)]
    pub fn fpcu(&self) -> f64 {
        self.fpcu
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn epsU(&self) -> f64 {
        self.epsu
    }

    #[wasm_bindgen(getter)]
    pub fn lambda(&self) -> f64 {
        self.lambda
    }

    #[wasm_bindgen(getter)]
    pub fn ft(&self) -> f64 {
        self.ft
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn Ets(&self) -> f64 {
        self.ets
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Concrete02".to_string()
    }
}

/// `new Concrete04({ fpc, epsc0, epscu, Ec0, ft?, etu?, beta? })` — Popovics 混凝土 + Karsan–Jirsa 卸载退化 + 指数受拉软化（M7-03）。
/// 缺省 `ft=0`、`etu=0`、`beta=0.1`；仅给 `ft` 未给 `etu` 时按 OpenSees 3.8.0 5 参数解析忽略受拉。
#[wasm_bindgen]
pub struct Concrete04 {
    fpc: f64,
    epsc0: f64,
    epscu: f64,
    ec0: f64,
    ft: f64,
    etu: f64,
    beta: f64,
}

#[wasm_bindgen]
impl Concrete04 {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Concrete04, JsValue> {
        let fpc = get_f64(&opts, "fpc").map_err(to_js_err)?;
        let epsc0 = get_f64(&opts, "epsc0").map_err(to_js_err)?;
        let epscu = get_f64(&opts, "epscu").map_err(to_js_err)?;
        let ec0 = get_f64(&opts, "Ec0").map_err(to_js_err)?;
        let ft_opt = opt_f64(&opts, "ft").map_err(to_js_err)?;
        let etu_opt = opt_f64(&opts, "etu").map_err(to_js_err)?;
        let beta = opt_f64(&opts, "beta").map_err(to_js_err)?.unwrap_or(0.1);
        let (ft, etu) = if ft_opt.is_some() && etu_opt.is_none() {
            (0.0, 0.0)
        } else {
            (ft_opt.unwrap_or(0.0), etu_opt.unwrap_or(0.0))
        };
        CoreConcrete04::new(fpc, epsc0, epscu, ec0, ft, etu, beta).map_err(to_js_err)?;
        Ok(Concrete04 {
            fpc,
            epsc0,
            epscu,
            ec0,
            ft,
            etu,
            beta,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn fpc(&self) -> f64 {
        self.fpc
    }

    #[wasm_bindgen(getter)]
    pub fn epsc0(&self) -> f64 {
        self.epsc0
    }

    #[wasm_bindgen(getter)]
    pub fn epscu(&self) -> f64 {
        self.epscu
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn Ec0(&self) -> f64 {
        self.ec0
    }

    #[wasm_bindgen(getter)]
    pub fn ft(&self) -> f64 {
        self.ft
    }

    #[wasm_bindgen(getter)]
    pub fn etu(&self) -> f64 {
        self.etu
    }

    #[wasm_bindgen(getter)]
    pub fn beta(&self) -> f64 {
        self.beta
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Concrete04".to_string()
    }
}

/// `new BoucWen({ alpha, ko, n, gamma, beta, Ao, deltaA, deltaNu, deltaEta })` — Bouc–Wen–Baber–Noori 光滑滞回（M7-03）。
/// 9 个参数全部必填（OpenSees 3.8.0 同）。
#[wasm_bindgen]
pub struct BoucWen {
    alpha: f64,
    ko: f64,
    n: f64,
    gamma: f64,
    beta: f64,
    ao: f64,
    delta_a: f64,
    delta_nu: f64,
    delta_eta: f64,
}

#[wasm_bindgen]
impl BoucWen {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<BoucWen, JsValue> {
        let alpha = get_f64(&opts, "alpha").map_err(to_js_err)?;
        let ko = get_f64(&opts, "ko").map_err(to_js_err)?;
        let n = get_f64(&opts, "n").map_err(to_js_err)?;
        let gamma = get_f64(&opts, "gamma").map_err(to_js_err)?;
        let beta = get_f64(&opts, "beta").map_err(to_js_err)?;
        let ao = get_f64(&opts, "Ao").map_err(to_js_err)?;
        let delta_a = get_f64(&opts, "deltaA").map_err(to_js_err)?;
        let delta_nu = get_f64(&opts, "deltaNu").map_err(to_js_err)?;
        let delta_eta = get_f64(&opts, "deltaEta").map_err(to_js_err)?;
        CoreBoucWen::new(alpha, ko, n, gamma, beta, ao, delta_a, delta_nu, delta_eta)
            .map_err(to_js_err)?;
        Ok(BoucWen {
            alpha,
            ko,
            n,
            gamma,
            beta,
            ao,
            delta_a,
            delta_nu,
            delta_eta,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn alpha(&self) -> f64 {
        self.alpha
    }

    #[wasm_bindgen(getter)]
    pub fn ko(&self) -> f64 {
        self.ko
    }

    #[wasm_bindgen(getter)]
    pub fn n(&self) -> f64 {
        self.n
    }

    #[wasm_bindgen(getter)]
    pub fn gamma(&self) -> f64 {
        self.gamma
    }

    #[wasm_bindgen(getter)]
    pub fn beta(&self) -> f64 {
        self.beta
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn Ao(&self) -> f64 {
        self.ao
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn deltaA(&self) -> f64 {
        self.delta_a
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn deltaNu(&self) -> f64 {
        self.delta_nu
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn deltaEta(&self) -> f64 {
        self.delta_eta
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "BoucWen".to_string()
    }
}

// ---------------------------------------------------------------------------
// FiberSection / patch / layer 解析（JS facade 数据对象 → FiberSection2D）
// ---------------------------------------------------------------------------

fn int_prop(obj: &JsValue, key: &str) -> Result<usize, FeaError> {
    let v = get_f64(obj, key)?;
    if !v.is_finite() {
        return Err(FeaError::NonFinite(format!("{key} = {v}")));
    }
    if v.fract() != 0.0 || v < 1.0 {
        return Err(FeaError::bad_args(format!(
            "{key} must be an integer >= 1, got {v}"
        )));
    }
    Ok(v as usize)
}

/// 读坐标/列表：数 → 长度 1；数组 → 逐项 `f64`。
fn coord_values(obj: &JsValue, key: &str) -> Result<Vec<f64>, FeaError> {
    let v = get_prop(obj, key)
        .ok_or_else(|| FeaError::bad_args(format!("StraightLayer: option {key:?} is required")))?;
    if let Some(f) = v.as_f64() {
        return Ok(vec![f]);
    }
    if js_sys::Array::is_array(&v) {
        let mut out = Vec::new();
        for x in js_sys::Array::from(&v).iter() {
            let f = x.as_f64().ok_or_else(|| {
                FeaError::bad_args(format!("StraightLayer: {key} must contain numbers"))
            })?;
            out.push(f);
        }
        return Ok(out);
    }
    Err(FeaError::bad_args(format!(
        "StraightLayer: {key} must be a number or an array of numbers"
    )))
}

fn parse_fiber_section(v: &JsValue) -> Result<FiberSection2D, FeaError> {
    let kind = get_prop(v, "kind").and_then(|k| k.as_string());
    if kind.as_deref() != Some("FiberSection") {
        return Err(FeaError::bad_args(
            "ZeroLengthSection: section must be a FiberSection (new FiberSection({patches, layers}))",
        ));
    }
    let mut fibers: Vec<FiberInput> = Vec::new();
    if let Some(patches) = get_prop(v, "patches") {
        if !js_sys::Array::is_array(&patches) {
            return Err(FeaError::bad_args("FiberSection: patches must be an array"));
        }
        for p in js_sys::Array::from(&patches).iter() {
            let pk = get_prop(&p, "kind")
                .and_then(|k| k.as_string())
                .ok_or_else(|| FeaError::bad_args("FiberSection: patch needs kind"))?;
            match pk.as_str() {
                "RectPatch" => {
                    let y_i = get_f64(&p, "yI")?;
                    let z_i = get_f64(&p, "zI")?;
                    let y_j = get_f64(&p, "yJ")?;
                    let z_j = get_f64(&p, "zJ")?;
                    let ny = int_prop(&p, "ny")?;
                    let nz = int_prop(&p, "nz")?;
                    let mat_js = get_prop(&p, "material").ok_or_else(|| {
                        FeaError::bad_args("RectPatch: option \"material\" is required")
                    })?;
                    let mat = MatSpec::from_js(&mat_js)?;
                    fibers.extend(rect_patch_fibers(y_i, z_i, y_j, z_j, ny, nz, mat.build()?)?);
                }
                "CircPatch" => {
                    let n_circ = int_prop(&p, "nCirc")?;
                    let n_rad = int_prop(&p, "nRad")?;
                    let y_c = get_f64(&p, "yCenter")?;
                    let z_c = get_f64(&p, "zCenter")?;
                    let r_in = get_f64(&p, "intRad")?;
                    let r_out = get_f64(&p, "extRad")?;
                    let mat_js = get_prop(&p, "material").ok_or_else(|| {
                        FeaError::bad_args("CircPatch: option \"material\" is required")
                    })?;
                    let mat = MatSpec::from_js(&mat_js)?;
                    fibers.extend(circ_patch_fibers(
                        n_circ,
                        n_rad,
                        y_c,
                        z_c,
                        r_in,
                        r_out,
                        mat.build()?,
                    )?);
                }
                other => {
                    return Err(FeaError::bad_args(format!(
                        "FiberSection: unknown patch kind {other:?}"
                    )))
                }
            }
        }
    }
    if let Some(layers) = get_prop(v, "layers") {
        if !js_sys::Array::is_array(&layers) {
            return Err(FeaError::bad_args("FiberSection: layers must be an array"));
        }
        for l in js_sys::Array::from(&layers).iter() {
            let lk = get_prop(&l, "kind")
                .and_then(|k| k.as_string())
                .ok_or_else(|| FeaError::bad_args("FiberSection: layer needs kind"))?;
            match lk.as_str() {
                "StraightLayer" => {
                    let n = int_prop(&l, "n")?;
                    let area = get_f64(&l, "area")?;
                    let y = coord_values(&l, "y")?;
                    let z = coord_values(&l, "z")?;
                    let mat_js = get_prop(&l, "material").ok_or_else(|| {
                        FeaError::bad_args("StraightLayer: option \"material\" is required")
                    })?;
                    let mat = MatSpec::from_js(&mat_js)?;
                    fibers.extend(straight_layer_fibers(n, area, &y, &z, mat.build()?)?);
                }
                other => {
                    return Err(FeaError::bad_args(format!(
                        "FiberSection: unknown layer kind {other:?}"
                    )))
                }
            }
        }
    }
    FiberSection2D::new(fibers)
}

// ---------------------------------------------------------------------------
// DisplacementControl
// ---------------------------------------------------------------------------

/// `new DisplacementControl({ node, dof, step })` — 位移控制积分器。
///
/// `node`：`Node` 句柄；`dof`：dof 名（`"rz"`…）或 1-based 数字；`step`：每步位移增量。
#[wasm_bindgen]
pub struct DisplacementControl {
    node: i32,
    dof_name: Option<String>,
    dof_num: Option<f64>,
    step: f64,
}

#[wasm_bindgen]
impl DisplacementControl {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<DisplacementControl, JsValue> {
        let node_js = get_prop(&opts, "node").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "DisplacementControl: option \"node\" is required",
            ))
        })?;
        let node = node_tag_from(&node_js, "DisplacementControl: node").map_err(to_js_err)?;
        let dof_js = get_prop(&opts, "dof").ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "DisplacementControl: option \"dof\" is required",
            ))
        })?;
        let (dof_name, dof_num) = if let Some(s) = dof_js.as_string() {
            (Some(s), None)
        } else if let Some(f) = dof_js.as_f64() {
            if !f.is_finite() {
                return Err(to_js_err(FeaError::NonFinite(format!(
                    "DisplacementControl: dof = {f}"
                ))));
            }
            if f.fract() != 0.0 || f < 1.0 {
                return Err(to_js_err(FeaError::bad_args(format!(
                    "DisplacementControl: dof must be a name or 1-based integer, got {f}"
                ))));
            }
            (None, Some(f))
        } else {
            return Err(to_js_err(FeaError::bad_args(
                "DisplacementControl: dof must be a string name or 1-based number",
            )));
        };
        let step = get_f64(&opts, "step").map_err(to_js_err)?;
        if !step.is_finite() {
            return Err(to_js_err(FeaError::NonFinite(format!(
                "DisplacementControl: step = {step}"
            ))));
        }
        if step == 0.0 {
            return Err(to_js_err(FeaError::bad_args(
                "DisplacementControl: step must be non-zero",
            )));
        }
        Ok(DisplacementControl {
            node,
            dof_name,
            dof_num,
            step,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn node(&self) -> i32 {
        self.node
    }

    #[wasm_bindgen(getter)]
    pub fn dof(&self) -> JsValue {
        match (&self.dof_name, self.dof_num) {
            (Some(s), _) => JsValue::from_str(s),
            (_, Some(f)) => JsValue::from_f64(f),
            _ => JsValue::UNDEFINED,
        }
    }

    #[wasm_bindgen(getter)]
    pub fn step(&self) -> f64 {
        self.step
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "DisplacementControl".to_string()
    }
}

/// 从 `DisplacementControl` 对象读 `(node, dof 0-based, step)`；dof 名按 `dof_names(ndm, ndf)` 解析。
fn parse_disp_ctl(integ: &JsValue, ndm: usize, ndf: usize) -> Result<(i32, usize, f64), FeaError> {
    let node = get_prop(integ, "node")
        .and_then(|v| v.as_f64())
        .filter(|f| f.is_finite() && f.fract() == 0.0)
        .ok_or_else(|| FeaError::bad_args("DisplacementControl: bad node"))? as i32;
    let dof_v = get_prop(integ, "dof")
        .ok_or_else(|| FeaError::bad_args("DisplacementControl: missing dof"))?;
    let dof = if let Some(s) = dof_v.as_string() {
        let names = dof_names(ndm, ndf);
        names.iter().position(|&n| n == s).ok_or_else(|| {
            FeaError::bad_args(format!(
                "DisplacementControl: unknown dof name {s:?} (expected one of {names:?})"
            ))
        })?
    } else if let Some(f) = dof_v.as_f64() {
        if !f.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "DisplacementControl: dof = {f}"
            )));
        }
        if f.fract() != 0.0 || f < 1.0 {
            return Err(FeaError::bad_args(format!(
                "DisplacementControl: dof must be a 1-based integer, got {f}"
            )));
        }
        let d = f as usize - 1;
        if d >= ndf {
            return Err(FeaError::bad_args(format!(
                "DisplacementControl: dof index {} out of range (ndf = {ndf})",
                f as usize
            )));
        }
        d
    } else {
        return Err(FeaError::bad_args(
            "DisplacementControl: dof must be a string name or 1-based number",
        ));
    };
    let step = get_prop(integ, "step")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| FeaError::bad_args("DisplacementControl: missing step"))?;
    Ok((node, dof, step))
}

// ---------------------------------------------------------------------------
// ArcLength / MinUnbalDispNorm（M7-01）
// ---------------------------------------------------------------------------

/// `new ArcLength({ step })` — 柱面弧长法积分器（位移范数约束 `‖Δu‖₂ = Δs`，M7-01）。
///
/// 仅选项 `step`（弧长半径 `Δs`，有限且 `> 0`）；`kind = "ArcLength"`。
/// 与 `analysis("static", { integrator: new ArcLength({ step }), algorithm: new NewtonRaphson(...) })`
/// 配合；算法仅支持 `NewtonRaphson` / `ModifiedNewton`（其余非线性算法 → `badArgs`）；
/// `Linear` 算法 / 仅 Constant（`dP/dt = 0`）/ `rigidDiaphragm` → 明确错误。
#[wasm_bindgen]
pub struct ArcLength {
    step: f64,
}

#[wasm_bindgen]
impl ArcLength {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<ArcLength, JsValue> {
        if opts.is_undefined() || opts.is_null() {
            return Err(to_js_err(FeaError::bad_args(
                "ArcLength: options object required (e.g. { step: 0.01 })",
            )));
        }
        check_opts_keys(&opts, "ArcLength", &["step"]).map_err(to_js_err)?;
        let step_js = get_prop(&opts, "step").ok_or_else(|| {
            to_js_err(FeaError::bad_args("ArcLength: option \"step\" is required"))
        })?;
        let step = step_js.as_f64().ok_or_else(|| {
            to_js_err(FeaError::bad_args(
                "ArcLength: step must be a finite number",
            ))
        })?;
        if !step.is_finite() {
            return Err(to_js_err(FeaError::NonFinite(format!(
                "ArcLength: step = {step}"
            ))));
        }
        if step <= 0.0 {
            return Err(to_js_err(FeaError::bad_args(format!(
                "ArcLength: step must be > 0, got {step}"
            ))));
        }
        Ok(ArcLength { step })
    }

    #[wasm_bindgen(getter)]
    pub fn step(&self) -> f64 {
        self.step
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "ArcLength".to_string()
    }
}

/// `new MinUnbalDispNorm({ dlambda1, Jd?, minLambda?, maxLambda? })` — 自适应荷载步积分器（M7-01）。
///
/// `dlambda1` 首步荷载增量（非 0 有限；负值允许，方向保持）；`Jd` 目标迭代次数（整数 `>= 1`，默认 5）；
/// `minLambda`（默认 `1e-8`）/ `maxLambda`（默认 `1e6`）步长绝对值上下限（`0 < minLambda <= maxLambda`）；
/// 两者只约束后续步（首步固定为 `dlambda1`）。
/// 收敛后下一步 `Δλ_next = sign(Δλ)·clamp(|Δλ|·Jd/max(k,1), minLambda, maxLambda)`。
/// 算法须 `NewtonRaphson` / `ModifiedNewton`（`analysis("static", {...})` 未给 `algorithm` 时默认
/// `NewtonRaphson`；显式 `Linear` → `badArgs`，避免非线性模型静默不平衡）。
#[wasm_bindgen]
pub struct MinUnbalDispNorm {
    dlambda1: f64,
    jd: usize,
    min_lambda: f64,
    max_lambda: f64,
}

#[wasm_bindgen]
impl MinUnbalDispNorm {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<MinUnbalDispNorm, JsValue> {
        if opts.is_undefined() || opts.is_null() {
            return Err(to_js_err(FeaError::bad_args(
                "MinUnbalDispNorm: options object required (e.g. { dlambda1: 0.1 })",
            )));
        }
        check_opts_keys(
            &opts,
            "MinUnbalDispNorm",
            &["dlambda1", "Jd", "minLambda", "maxLambda"],
        )
        .map_err(to_js_err)?;
        let (dlambda1, jd, min_lambda, max_lambda) =
            parse_min_unbal_js(&opts).map_err(to_js_err)?;
        Ok(MinUnbalDispNorm {
            dlambda1,
            jd,
            min_lambda,
            max_lambda,
        })
    }

    #[wasm_bindgen(getter)]
    pub fn dlambda1(&self) -> f64 {
        self.dlambda1
    }

    #[wasm_bindgen(getter, js_name = Jd)]
    pub fn jd(&self) -> f64 {
        self.jd as f64
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn minLambda(&self) -> f64 {
        self.min_lambda
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn maxLambda(&self) -> f64 {
        self.max_lambda
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "MinUnbalDispNorm".to_string()
    }
}

/// 从 `ArcLength` 对象读 `step`（有限且 `> 0`）。
fn parse_arc_length_js(integ: &JsValue) -> Result<f64, FeaError> {
    let step = get_prop(integ, "step")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| FeaError::bad_args("ArcLength: missing numeric step"))?;
    if !step.is_finite() {
        return Err(FeaError::NonFinite(format!("ArcLength: step = {step}")));
    }
    if step <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "ArcLength: step must be > 0, got {step}"
        )));
    }
    Ok(step)
}

/// 从 `MinUnbalDispNorm` 对象读 `(dlambda1, Jd, minLambda, maxLambda)`（校验同构造器）。
fn parse_min_unbal_js(integ: &JsValue) -> Result<(f64, usize, f64, f64), FeaError> {
    let dlambda1 = match get_prop(integ, "dlambda1") {
        None => {
            return Err(FeaError::bad_args(
                "MinUnbalDispNorm: option \"dlambda1\" is required",
            ))
        }
        Some(v) => {
            let f = v.as_f64().ok_or_else(|| {
                FeaError::bad_args("MinUnbalDispNorm: dlambda1 must be a finite number")
            })?;
            if !f.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "MinUnbalDispNorm: dlambda1 = {f}"
                )));
            }
            f
        }
    };
    if dlambda1 == 0.0 {
        return Err(FeaError::bad_args(
            "MinUnbalDispNorm: dlambda1 must be non-zero",
        ));
    }
    let opt_num = |key: &str| -> Result<Option<f64>, FeaError> {
        match get_prop(integ, key) {
            None => Ok(None),
            Some(v) if v.is_undefined() || v.is_null() => Ok(None),
            Some(v) => {
                let f = v.as_f64().ok_or_else(|| {
                    FeaError::bad_args(format!("MinUnbalDispNorm: {key} must be a finite number"))
                })?;
                if !f.is_finite() {
                    return Err(FeaError::NonFinite(format!(
                        "MinUnbalDispNorm: {key} = {f}"
                    )));
                }
                Ok(Some(f))
            }
        }
    };
    let jd_f = opt_num("Jd")?.unwrap_or(5.0);
    if jd_f.fract() != 0.0 || jd_f < 1.0 || jd_f > 1e15 {
        return Err(FeaError::bad_args(format!(
            "MinUnbalDispNorm: Jd must be an integer >= 1, got {jd_f}"
        )));
    }
    let jd = jd_f as usize;
    let min_lambda = opt_num("minLambda")?.unwrap_or(1e-8);
    let max_lambda = opt_num("maxLambda")?.unwrap_or(1e6);
    if min_lambda <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "MinUnbalDispNorm: minLambda must be > 0, got {min_lambda}"
        )));
    }
    if max_lambda <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "MinUnbalDispNorm: maxLambda must be > 0, got {max_lambda}"
        )));
    }
    if min_lambda > max_lambda {
        return Err(FeaError::bad_args(format!(
            "MinUnbalDispNorm: minLambda ({min_lambda}) must be <= maxLambda ({max_lambda})"
        )));
    }
    Ok((dlambda1, jd, min_lambda, max_lambda))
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
// TimeSeries（M3-03）：Path / Trig
// ---------------------------------------------------------------------------

/// `new Path({ dt, values, factor?, startTime?, useLast? })` — 分段线性时程（M3-03）。
///
/// 采样点 `t_i = startTime + i·dt`、值 `values[i]`；`t < startTime` → 0；`t_i ≤ t < t_{i+1}` 线性插值；
/// `t ≥ t_last`（`t_last = startTime + (n−1)·dt`）→ `useLast ? values[n−1] : 0`；最后乘 `factor`。
#[wasm_bindgen]
pub struct Path {
    inner: CorePath,
}

#[wasm_bindgen]
impl Path {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Path, JsValue> {
        check_opts_keys(
            &opts,
            "Path",
            &["dt", "values", "factor", "startTime", "useLast"],
        )
        .map_err(to_js_err)?;
        let dt = get_f64(&opts, "dt").map_err(to_js_err)?;
        let values_js = get_prop(&opts, "values")
            .ok_or_else(|| to_js_err(FeaError::bad_args("Path: option \"values\" is required")))?;
        let values = to_f64_array(&values_js, "Path: values")?;
        let factor = opt_f64(&opts, "factor").map_err(to_js_err)?.unwrap_or(1.0);
        let start_time = opt_f64(&opts, "startTime")
            .map_err(to_js_err)?
            .unwrap_or(0.0);
        let use_last = opt_bool(&opts, "Path", "useLast", false).map_err(to_js_err)?;
        let inner = CorePath::new(dt, values, factor, start_time, use_last).map_err(to_js_err)?;
        Ok(Path { inner })
    }
    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Path".to_string()
    }
    #[wasm_bindgen(getter)]
    pub fn dt(&self) -> f64 {
        self.inner.dt()
    }
    #[wasm_bindgen(getter)]
    pub fn values(&self) -> js_sys::Float64Array {
        js_sys::Float64Array::from(self.inner.values())
    }
    #[wasm_bindgen(getter)]
    pub fn factor(&self) -> f64 {
        self.inner.factor()
    }
    #[wasm_bindgen(getter, js_name = startTime)]
    pub fn start_time(&self) -> f64 {
        self.inner.start_time()
    }
    #[wasm_bindgen(getter, js_name = useLast)]
    pub fn use_last(&self) -> bool {
        self.inner.use_last()
    }
}

/// `new Trig({ tStart, tEnd, period, factor?, shift?, zeroShift? })` — 正弦时程（M3-03）。
///
/// `tStart ≤ t ≤ tEnd`：`factor_at(t) = zeroShift + factor·sin(2π(t−tStart)/period + φ)`，
/// `φ = shift − (period/2π)·arcsin(zeroShift/factor)`；其余时间 → 0。
#[wasm_bindgen]
pub struct Trig {
    inner: CoreTrig,
}

#[wasm_bindgen]
impl Trig {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: JsValue) -> Result<Trig, JsValue> {
        check_opts_keys(
            &opts,
            "Trig",
            &["tStart", "tEnd", "period", "factor", "shift", "zeroShift"],
        )
        .map_err(to_js_err)?;
        let t_start = get_f64(&opts, "tStart").map_err(to_js_err)?;
        let t_end = get_f64(&opts, "tEnd").map_err(to_js_err)?;
        let period = get_f64(&opts, "period").map_err(to_js_err)?;
        let factor = opt_f64(&opts, "factor").map_err(to_js_err)?.unwrap_or(1.0);
        let shift = opt_f64(&opts, "shift").map_err(to_js_err)?.unwrap_or(0.0);
        let zero_shift = opt_f64(&opts, "zeroShift")
            .map_err(to_js_err)?
            .unwrap_or(0.0);
        let inner =
            CoreTrig::new(t_start, t_end, period, factor, shift, zero_shift).map_err(to_js_err)?;
        Ok(Trig { inner })
    }
    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "Trig".to_string()
    }
    #[wasm_bindgen(getter, js_name = tStart)]
    pub fn t_start(&self) -> f64 {
        self.inner.t_start()
    }
    #[wasm_bindgen(getter, js_name = tEnd)]
    pub fn t_end(&self) -> f64 {
        self.inner.t_end()
    }
    #[wasm_bindgen(getter)]
    pub fn period(&self) -> f64 {
        self.inner.period()
    }
    #[wasm_bindgen(getter)]
    pub fn factor(&self) -> f64 {
        self.inner.factor()
    }
    #[wasm_bindgen(getter)]
    pub fn shift(&self) -> f64 {
        self.inner.shift()
    }
    #[wasm_bindgen(getter, js_name = zeroShift)]
    pub fn zero_shift(&self) -> f64 {
        self.inner.zero_shift()
    }
}

/// 从 JS 时间序列对象取 `Box<dyn TimeSeries>`：`kind` = `Linear` / `Constant` / `Path` / `Trig`。
fn series_from_js(v: &JsValue, what: &str) -> Result<Box<dyn TimeSeries>, JsValue> {
    let kind = get_prop(v, "kind")
        .and_then(|k| k.as_string())
        .ok_or_else(|| {
            to_js_err(FeaError::bad_args(format!(
                "{what}: expected a time series (LinearSeries / ConstantSeries / Path / Trig)"
            )))
        })?;
    let factor = opt_f64(v, "factor").map_err(to_js_err)?.unwrap_or(1.0);
    match kind.as_str() {
        "Linear" => {
            if !factor.is_finite() {
                return Err(to_js_err(FeaError::NonFinite(format!(
                    "time series factor = {factor}"
                ))));
            }
            Ok(Box::new(CoreLinear::new(factor)))
        }
        "Constant" => {
            if !factor.is_finite() {
                return Err(to_js_err(FeaError::NonFinite(format!(
                    "time series factor = {factor}"
                ))));
            }
            Ok(Box::new(CoreConstant::new(factor)))
        }
        "Path" => {
            let dt = get_f64(v, "dt").map_err(to_js_err)?;
            let values_js = get_prop(v, "values").ok_or_else(|| {
                to_js_err(FeaError::bad_args(format!(
                    "{what}: Path series requires \"values\""
                )))
            })?;
            let values = to_f64_array(&values_js, &format!("{what}: Path.values"))?;
            let start_time = opt_f64(v, "startTime").map_err(to_js_err)?.unwrap_or(0.0);
            let use_last = opt_bool(v, what, "useLast", false).map_err(to_js_err)?;
            Ok(Box::new(
                CorePath::new(dt, values, factor, start_time, use_last).map_err(to_js_err)?,
            ))
        }
        "Trig" => {
            let t_start = get_f64(v, "tStart").map_err(to_js_err)?;
            let t_end = get_f64(v, "tEnd").map_err(to_js_err)?;
            let period = get_f64(v, "period").map_err(to_js_err)?;
            let shift = opt_f64(v, "shift").map_err(to_js_err)?.unwrap_or(0.0);
            let zero_shift = opt_f64(v, "zeroShift").map_err(to_js_err)?.unwrap_or(0.0);
            Ok(Box::new(
                CoreTrig::new(t_start, t_end, period, factor, shift, zero_shift)
                    .map_err(to_js_err)?,
            ))
        }
        other => Err(to_js_err(FeaError::bad_args(format!(
            "{what}: unknown time series kind {other:?}"
        )))),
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

/// 解析 `m.modalDamping(opts)` 的选项对象（M7-08）：`{ ratios: [[modeIndex, zeta], ...] }`。
///
/// - 必须是普通对象（`null`/`undefined`/数组/原始值 → `badArgs`）；未知键 → `badArgs`（仅 `ratios`）；
/// - `ratios` 必填（`null`/`undefined` 视同缺失 → `badArgs`）：非空 `Array`，每项为长度 2 的 `Array`
///   `[modeIndex, zeta]`；
/// - `modeIndex`：非负整数（`< 自由 dof 数` 由 Rust 校验）；非数/负数/小数 → `badArgs`；非有限 → `nonFinite`；
/// - `zeta`：数（`0 <= zeta < 1` 与重复 mode 由 Rust 校验）；非数 → `badArgs`；非有限 → `nonFinite`。
fn parse_modal_damping_ratios(v: &JsValue) -> Result<Vec<(usize, f64)>, FeaError> {
    if v.is_null() || v.is_undefined() || !v.is_object() || js_sys::Array::is_array(v) {
        return Err(FeaError::bad_args(
            "modalDamping: options must be an object { ratios: [[modeIndex, zeta], ...] }",
        ));
    }
    check_opts_keys(v, "modalDamping", &["ratios"])?;
    let ratios_js = get_prop(v, "ratios").ok_or_else(|| {
        FeaError::bad_args(
            "modalDamping: missing option \"ratios\" (non-empty array of [modeIndex, zeta] pairs)",
        )
    })?;
    if !js_sys::Array::is_array(&ratios_js) {
        return Err(FeaError::bad_args(
            "modalDamping: option \"ratios\" must be an array of [modeIndex, zeta] pairs",
        ));
    }
    let arr = js_sys::Array::from(&ratios_js);
    if arr.length() == 0 {
        return Err(FeaError::bad_args(
            "modalDamping: ratios must be non-empty (at least one [modeIndex, zeta] pair)",
        ));
    }
    let mut out: Vec<(usize, f64)> = Vec::with_capacity(arr.length() as usize);
    for (i, item) in arr.iter().enumerate() {
        if !js_sys::Array::is_array(&item) {
            return Err(FeaError::bad_args(format!(
                "modalDamping: ratios[{i}] must be a [modeIndex, zeta] pair (array of length 2)"
            )));
        }
        let pair = js_sys::Array::from(&item);
        if pair.length() != 2 {
            return Err(FeaError::bad_args(format!(
                "modalDamping: ratios[{i}] must be a [modeIndex, zeta] pair (length 2, got {})",
                pair.length()
            )));
        }
        let mode_f = pair.get(0).as_f64().ok_or_else(|| {
            FeaError::bad_args(format!(
                "modalDamping: ratios[{i}][0] (mode index) must be a non-negative integer"
            ))
        })?;
        if !mode_f.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "modalDamping: ratios[{i}][0] (mode index) = {mode_f}"
            )));
        }
        if mode_f.fract() != 0.0 || mode_f < 0.0 || mode_f > 1e15 {
            return Err(FeaError::bad_args(format!(
                "modalDamping: ratios[{i}][0] (mode index) must be a non-negative integer, got {mode_f}"
            )));
        }
        let zeta = pair.get(1).as_f64().ok_or_else(|| {
            FeaError::bad_args(format!(
                "modalDamping: ratios[{i}][1] (zeta) must be a number"
            ))
        })?;
        if !zeta.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "modalDamping: ratios[{i}][1] (zeta) = {zeta}"
            )));
        }
        out.push((mode_f as usize, zeta));
    }
    Ok(out)
}

/// 解析 `m.responseSpectrum(opts)` 的选项对象（M7-06）：
/// `{ spectrum: [[T, Sa], ...], direction, numModes?, combine?: "SRSS"|"CQC", damping? }`。
///
/// - 必须是普通对象（`null`/`undefined`/数组/原始值 → `badArgs`）；未知键 → `badArgs`；
/// - `spectrum`：非空 `Array`，每项为长度 2 的 `Array` `[T, Sa]`；非数 → `badArgs`；NaN/±Inf → `nonFinite`；
/// - `direction`：**必填**，0-based 每节点 dof 索引（有限、整数、`>= 0`；非有限 → `nonFinite`）；
/// - `numModes`：可选；缺省/`null`/`undefined` → 默认；有限、正整数（非有限 → `nonFinite`）；
/// - `combine`：可选；`"SRSS"` / `"CQC"`（大小写敏感），其它 → `badArgs`；
/// - `damping`：可选；缺省/`null`/`undefined` → 默认 0.05；非数 → `badArgs`；非有限 → `nonFinite`（范围在分析层校验）。
fn parse_response_spectrum_opts(v: &JsValue) -> Result<ResponseSpectrumOptions, FeaError> {
    let what = "responseSpectrum";
    if v.is_null() || v.is_undefined() || !v.is_object() || js_sys::Array::is_array(v) {
        return Err(FeaError::bad_args(
            "responseSpectrum: options must be an object { spectrum, direction, numModes?, combine?, damping? }",
        ));
    }
    check_opts_keys(
        v,
        what,
        &["spectrum", "direction", "numModes", "combine", "damping"],
    )?;
    // spectrum
    let spectrum_js = get_prop(v, "spectrum").ok_or_else(|| {
        FeaError::bad_args(
            "responseSpectrum: missing option \"spectrum\" (non-empty array of [T, Sa] pairs)",
        )
    })?;
    if !js_sys::Array::is_array(&spectrum_js) {
        return Err(FeaError::bad_args(
            "responseSpectrum: option \"spectrum\" must be an array of [T, Sa] pairs",
        ));
    }
    let arr = js_sys::Array::from(&spectrum_js);
    let mut spectrum = Vec::with_capacity(arr.length() as usize);
    for (i, pair) in arr.iter().enumerate() {
        if !js_sys::Array::is_array(&pair) {
            return Err(FeaError::bad_args(format!(
                "responseSpectrum: spectrum[{i}] must be a [T, Sa] pair (array of length 2)"
            )));
        }
        let p = js_sys::Array::from(&pair);
        if p.length() != 2 {
            return Err(FeaError::bad_args(format!(
                "responseSpectrum: spectrum[{i}] must be a [T, Sa] pair (length 2, got {})",
                p.length()
            )));
        }
        let t = p.get(0).as_f64().ok_or_else(|| {
            FeaError::bad_args(format!(
                "responseSpectrum: spectrum[{i}][0] (period T) must be a number"
            ))
        })?;
        let sa = p.get(1).as_f64().ok_or_else(|| {
            FeaError::bad_args(format!(
                "responseSpectrum: spectrum[{i}][1] (spectral acceleration Sa) must be a number"
            ))
        })?;
        if !t.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "responseSpectrum: spectrum[{i}] T = {t}"
            )));
        }
        if !sa.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "responseSpectrum: spectrum[{i}] Sa = {sa}"
            )));
        }
        spectrum.push((t, sa));
    }
    // direction（必填，0-based）
    let dir_js = get_prop(v, "direction").ok_or_else(|| {
        FeaError::bad_args(
            "responseSpectrum: missing option \"direction\" (0-based dof index, e.g. 0 = ux)",
        )
    })?;
    let dir_f = dir_js.as_f64().ok_or_else(|| {
        FeaError::bad_args(
            "responseSpectrum: option \"direction\" must be a non-negative integer (0-based dof index)",
        )
    })?;
    if !dir_f.is_finite() {
        return Err(FeaError::NonFinite(format!(
            "responseSpectrum: direction = {dir_f}"
        )));
    }
    if dir_f.fract() != 0.0 || dir_f < 0.0 || dir_f > 1e15 {
        return Err(FeaError::bad_args(format!(
            "responseSpectrum: direction must be a non-negative integer (0-based dof index), got {dir_f}"
        )));
    }
    let direction = dir_f as usize;
    // numModes（可选）
    let num_modes = match get_prop(v, "numModes") {
        None => None,
        Some(x) => {
            let f = x.as_f64().ok_or_else(|| {
                FeaError::bad_args(
                    "responseSpectrum: option \"numModes\" must be a positive integer",
                )
            })?;
            if !f.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "responseSpectrum: numModes = {f}"
                )));
            }
            if f.fract() != 0.0 || f < 1.0 || f > 1e15 {
                return Err(FeaError::bad_args(format!(
                    "responseSpectrum: numModes must be a positive integer, got {f}"
                )));
            }
            Some(f as usize)
        }
    };
    // combine（可选）
    let combine = match get_prop(v, "combine") {
        None => None,
        Some(x) => {
            let s = x.as_string().ok_or_else(|| {
                FeaError::bad_args(
                    "responseSpectrum: option \"combine\" must be \"SRSS\" or \"CQC\"",
                )
            })?;
            match s.as_str() {
                "SRSS" => Some(SpectrumCombine::Srss),
                "CQC" => Some(SpectrumCombine::Cqc),
                other => {
                    return Err(FeaError::bad_args(format!(
                        "responseSpectrum: unknown combine {other:?} (supported: \"SRSS\", \"CQC\")"
                    )));
                }
            }
        }
    };
    // damping（可选；范围在分析层校验）
    let damping = match get_prop(v, "damping") {
        None => None,
        Some(x) => {
            let f = x.as_f64().ok_or_else(|| {
                FeaError::bad_args("responseSpectrum: option \"damping\" must be a number")
            })?;
            if !f.is_finite() {
                return Err(FeaError::NonFinite(format!(
                    "responseSpectrum: damping = {f}"
                )));
            }
            Some(f)
        }
    };
    Ok(ResponseSpectrumOptions {
        spectrum,
        direction,
        num_modes,
        combine,
        damping,
    })
}

/// 解析 `m.eigen(numModes?)` 的入参（M7-02）：缺省 / `undefined` / `null` → `1`；正整数字面量，
/// 或 `{ numModes?: number }`（未知键 → `badArgs`）；非有限 → `nonFinite`；0 / 负数 / 小数 /
/// 非数类型 → `badArgs`。
fn parse_eigen_modes(v: &Option<JsValue>) -> Result<usize, FeaError> {
    let parse_num = |x: &JsValue| -> Result<usize, FeaError> {
        let f = x
            .as_f64()
            .ok_or_else(|| FeaError::bad_args("eigen: numModes must be a positive integer"))?;
        if !f.is_finite() {
            return Err(FeaError::NonFinite(format!("eigen: numModes = {f}")));
        }
        if f.fract() != 0.0 || f < 1.0 || f > 1e15 {
            return Err(FeaError::bad_args(format!(
                "eigen: numModes must be a positive integer, got {f}"
            )));
        }
        Ok(f as usize)
    };
    let Some(v) = v else {
        return Ok(1);
    };
    if v.is_undefined() || v.is_null() {
        return Ok(1);
    }
    if let Some(f) = v.as_f64() {
        return parse_num(&JsValue::from_f64(f));
    }
    if v.is_object() && !js_sys::Array::is_array(v) {
        let obj: &js_sys::Object = v.unchecked_ref();
        for k in js_sys::Object::keys(obj).iter() {
            if let Some(key) = k.as_string() {
                if key != "numModes" {
                    return Err(FeaError::bad_args(format!(
                        "eigen: unknown option {key:?} (supported: numModes)"
                    )));
                }
            }
        }
        match get_prop(v, "numModes") {
            None => Ok(1),
            Some(x) if x.is_undefined() || x.is_null() => Ok(1),
            Some(x) => parse_num(&x),
        }
    } else {
        Err(FeaError::bad_args(
            "eigen: numModes must be a positive integer or { numModes }",
        ))
    }
}

/// 解析区间 `(0, 1)` 的可选数值键（未知键不读取；与 `parse_algo_opts` 行为一致）。
fn parse_unit_interval_opt(
    opts: Option<&JsValue>,
    what: &str,
    key: &str,
    default: f64,
) -> Result<f64, JsValue> {
    let mut out = default;
    if let Some(o) = opts {
        if !o.is_undefined() && !o.is_null() {
            if let Some(v) = opt_f64(o, key).map_err(to_js_err)? {
                if !v.is_finite() {
                    return Err(to_js_err(FeaError::NonFinite(format!(
                        "{what}: {key} = {v}"
                    ))));
                }
                if v <= 0.0 || v >= 1.0 {
                    return Err(to_js_err(FeaError::bad_args(format!(
                        "{what}: {key} must be in (0, 1), got {v}"
                    ))));
                }
                out = v;
            }
        }
    }
    Ok(out)
}

/// 读注册类实例的原型 getter 数值（实例校验已由 `is_instance_of_registered` 完成）。
fn algo_getter_f64(
    v: &JsValue,
    class: &'static str,
    prop: &str,
    what: &str,
) -> Result<f64, FeaError> {
    let x = class_getter_value(v, class, prop)
        .and_then(|z| z.as_f64())
        .ok_or_else(|| FeaError::bad_args(format!("{what}: missing numeric getter {prop:?}")))?;
    if !x.is_finite() {
        return Err(FeaError::NonFinite(format!("{what}: {prop} = {x}")));
    }
    Ok(x)
}

fn algo_getter_usize(
    v: &JsValue,
    class: &'static str,
    prop: &str,
    what: &str,
) -> Result<usize, FeaError> {
    let x = algo_getter_f64(v, class, prop, what)?;
    if x.fract() != 0.0 || x < 1.0 || x > 1e15 {
        return Err(FeaError::bad_args(format!(
            "{what}: {prop} must be a positive integer, got {x}"
        )));
    }
    Ok(x as usize)
}

/// M7-04 算法实例解析（必须由对应 wasm 类构造；裸 `{kind}` 对象保持旧 `unimplemented` 行为）。
fn parse_new_algorithm_instance(kind: &str, alg: &JsValue) -> Result<Algorithm, FeaError> {
    match kind {
        "NewtonLineSearch" => {
            if !is_instance_of_registered(alg, CLASS_NEWTON_LINE_SEARCH) {
                return Err(FeaError::Unimplemented(
                    "algorithm \"NewtonLineSearch\": plain objects are not supported; construct with new NewtonLineSearch({ tol?, maxIter?, eta?, minAlpha? })"
                        .to_string(),
                ));
            }
            let tol = algo_getter_f64(alg, CLASS_NEWTON_LINE_SEARCH, "tol", kind)?;
            let max_iter = algo_getter_usize(alg, CLASS_NEWTON_LINE_SEARCH, "maxIter", kind)?;
            let eta = algo_getter_f64(alg, CLASS_NEWTON_LINE_SEARCH, "eta", kind)?;
            let min_alpha = algo_getter_f64(alg, CLASS_NEWTON_LINE_SEARCH, "minAlpha", kind)?;
            if tol <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "{kind}: tol must be > 0, got {tol}"
                )));
            }
            if eta <= 0.0 || eta >= 1.0 || min_alpha <= 0.0 || min_alpha >= 1.0 {
                return Err(FeaError::bad_args(format!(
                    "{kind}: eta/minAlpha must be in (0, 1), got {eta}/{min_alpha}"
                )));
            }
            Ok(Algorithm::NewtonLineSearch {
                tol,
                max_iter,
                eta,
                min_alpha,
            })
        }
        "Broyden" => {
            if !is_instance_of_registered(alg, CLASS_BROYDEN) {
                return Err(FeaError::Unimplemented(
                    "algorithm \"Broyden\": plain objects are not supported; construct with new Broyden({ tol?, maxIter? })"
                        .to_string(),
                ));
            }
            let tol = algo_getter_f64(alg, CLASS_BROYDEN, "tol", kind)?;
            let max_iter = algo_getter_usize(alg, CLASS_BROYDEN, "maxIter", kind)?;
            if tol <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "{kind}: tol must be > 0, got {tol}"
                )));
            }
            Ok(Algorithm::Broyden { tol, max_iter })
        }
        "BFGS" => {
            if !is_instance_of_registered(alg, CLASS_BFGS) {
                return Err(FeaError::Unimplemented(
                    "algorithm \"BFGS\": plain objects are not supported; construct with new BFGS({ tol?, maxIter? })"
                        .to_string(),
                ));
            }
            let tol = algo_getter_f64(alg, CLASS_BFGS, "tol", kind)?;
            let max_iter = algo_getter_usize(alg, CLASS_BFGS, "maxIter", kind)?;
            if tol <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "{kind}: tol must be > 0, got {tol}"
                )));
            }
            Ok(Algorithm::BFGS { tol, max_iter })
        }
        "KrylovNewton" => {
            if !is_instance_of_registered(alg, CLASS_KRYLOV_NEWTON) {
                return Err(FeaError::Unimplemented(
                    "algorithm \"KrylovNewton\": plain objects are not supported; construct with new KrylovNewton({ tol?, maxIter?, maxDim? })"
                        .to_string(),
                ));
            }
            let tol = algo_getter_f64(alg, CLASS_KRYLOV_NEWTON, "tol", kind)?;
            let max_iter = algo_getter_usize(alg, CLASS_KRYLOV_NEWTON, "maxIter", kind)?;
            let max_dim = algo_getter_usize(alg, CLASS_KRYLOV_NEWTON, "maxDim", kind)?;
            if tol <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "{kind}: tol must be > 0, got {tol}"
                )));
            }
            if max_dim > 8 {
                return Err(FeaError::bad_args(format!(
                    "{kind}: maxDim must be in 1..=8, got {max_dim}"
                )));
            }
            Ok(Algorithm::KrylovNewton {
                tol,
                max_iter,
                max_dim,
            })
        }
        other => Err(FeaError::bad_args(format!(
            "unknown algorithm kind {other:?}"
        ))),
    }
}

fn is_m7_04_algorithm(algorithm: Algorithm) -> bool {
    matches!(
        algorithm,
        Algorithm::NewtonLineSearch { .. }
            | Algorithm::Broyden { .. }
            | Algorithm::BFGS { .. }
            | Algorithm::KrylovNewton { .. }
    )
}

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

/// `new NewtonLineSearch({ tol?, maxIter?, eta?, minAlpha? })` — Newton + Armijo 回溯线搜索（M7-04）。
///
/// 默认 `tol = 1e-10`、`maxIter = 30`（与 `NewtonRaphson` 一致）、`eta = 0.5`、`minAlpha = 1e-4`；
/// 已知键读取并校验（tol 有限 `>0`、maxIter 整数 `>=1`、eta/minAlpha 有限且 `∈ (0,1)`）；
/// 与既有 `parse_algo_opts` 一致，未知键被忽略（不报错）。
#[wasm_bindgen]
pub struct NewtonLineSearch {
    tol: f64,
    max_iter: usize,
    eta: f64,
    min_alpha: f64,
}

#[wasm_bindgen]
impl NewtonLineSearch {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: Option<JsValue>) -> Result<NewtonLineSearch, JsValue> {
        let (tol, max_iter) = parse_algo_opts(opts.clone(), "NewtonLineSearch")?;
        let eta = parse_unit_interval_opt(opts.as_ref(), "NewtonLineSearch", "eta", 0.5)?;
        let min_alpha =
            parse_unit_interval_opt(opts.as_ref(), "NewtonLineSearch", "minAlpha", 1e-4)?;
        Ok(NewtonLineSearch {
            tol,
            max_iter,
            eta,
            min_alpha,
        })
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
    pub fn eta(&self) -> f64 {
        self.eta
    }

    #[wasm_bindgen(getter)]
    #[allow(non_snake_case)]
    pub fn minAlpha(&self) -> f64 {
        self.min_alpha
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "NewtonLineSearch".to_string()
    }
}

/// `new Broyden({ tol?, maxIter? })` — good Broyden 逆 Jacobian 更新（M7-04）。
/// 默认 `tol = 1e-10`、`maxIter = 30`；与 `parse_algo_opts` 一致未知键忽略。
#[wasm_bindgen]
pub struct Broyden {
    tol: f64,
    max_iter: usize,
}

#[wasm_bindgen]
impl Broyden {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: Option<JsValue>) -> Result<Broyden, JsValue> {
        let (tol, max_iter) = parse_algo_opts(opts, "Broyden")?;
        Ok(Broyden { tol, max_iter })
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
        "Broyden".to_string()
    }
}

/// `new BFGS({ tol?, maxIter? })` — BFGS 逆 Hessian 更新（M7-04）。
/// 默认 `tol = 1e-10`、`maxIter = 30`；与 `parse_algo_opts` 一致未知键忽略。
#[wasm_bindgen]
pub struct BFGS {
    tol: f64,
    max_iter: usize,
}

#[wasm_bindgen]
impl BFGS {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: Option<JsValue>) -> Result<BFGS, JsValue> {
        let (tol, max_iter) = parse_algo_opts(opts, "BFGS")?;
        Ok(BFGS { tol, max_iter })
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
        "BFGS".to_string()
    }
}

/// `new KrylovNewton({ tol?, maxIter?, maxDim? })` — Newton + Anderson/Krylov(m) 加速（M7-04）。
/// 默认 `tol = 1e-10`、`maxIter = 30`、`maxDim = 4`；`maxDim` 整数 `∈ [1, 8]`；未知键按既有行为忽略。
#[wasm_bindgen]
pub struct KrylovNewton {
    tol: f64,
    max_iter: usize,
    max_dim: usize,
}

#[wasm_bindgen]
impl KrylovNewton {
    #[wasm_bindgen(constructor)]
    pub fn new(opts: Option<JsValue>) -> Result<KrylovNewton, JsValue> {
        let (tol, max_iter) = parse_algo_opts(opts.clone(), "KrylovNewton")?;
        let mut max_dim = 4usize;
        if let Some(o) = opts {
            if !o.is_undefined() && !o.is_null() {
                if let Some(v) = opt_f64(&o, "maxDim").map_err(to_js_err)? {
                    if !v.is_finite() {
                        return Err(to_js_err(FeaError::NonFinite(format!(
                            "KrylovNewton: maxDim = {v}"
                        ))));
                    }
                    if v.fract() != 0.0 || !(1.0..=8.0).contains(&v) {
                        return Err(to_js_err(FeaError::bad_args(format!(
                            "KrylovNewton: maxDim must be an integer in 1..=8, got {v}"
                        ))));
                    }
                    max_dim = v as usize;
                }
            }
        }
        Ok(KrylovNewton {
            tol,
            max_iter,
            max_dim,
        })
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
    #[allow(non_snake_case)]
    pub fn maxDim(&self) -> f64 {
        self.max_dim as f64
    }

    #[wasm_bindgen(getter)]
    pub fn kind(&self) -> String {
        "KrylovNewton".to_string()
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
