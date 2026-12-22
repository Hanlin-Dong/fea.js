// SPDX-License-Identifier: MIT OR Apache-2.0
// Build fea.js: wasm-pack (node + web targets) → dist/, plus the thin JS entries.
// M1: `version()` + Model/Node/Elastic/Truss/PlainPattern/Analysis/ElementRef + series/integrator/algorithm.
// M2-01: Linear2D + ElasticBeamColumn2D (+ facade addElement dispatch).
// M2-02: Steel01 + NewtonRaphson + ModifiedNewton.
// M2-03: Concrete01 + FiberSection (RectPatch/StraightLayer) + ZeroLengthSection + DisplacementControl.
// M2-04: DispBeamColumn2D (fiber beam) + Legendre/Lobatto integration + CircPatch.
// M3-07: 单元质量补全：ElasticBeamColumn3D / DispBeamColumn2D / ForceBeamColumn2D 的 rho/consistent。
// M4-01: 2D 连续体：ElasticIsotropic + FourNodeQuad / Tri31 + eleLoad + stress/strain。
// M4-02: 3D 实体：Brick / SSPbrick + SSPquad + 3D eleLoad + stress/strain。
// M4-03: 壳：ElasticMembranePlateSection + ShellMITC4 + rigidDiaphragm。
// M5: 绑定复核 — node 入口补同构 `init()`（异步 no-op），d.ts 补 `init` 声明（浏览器入口加载 wasm）。
// M6-03: WASM 插件运行时 `loadWasmPlugin(source, opts)`（uniaxial + element）、`addElement` 插件分派、
//        d.ts `PluginElement` / `WasmPluginInfo`。
// M7: `ArcLength` / `MinUnbalDispNorm` 静力积分器 + `Model.eigen()` 特征值/模态；M7-03: `BoucWen` / `Concrete04`；M7-06: `Model.responseSpectrum()` 反应谱分析。
// M7-09: `Model.equalDOF(master, slave, dofs)`（1-based dofs）与 `Model.rigidLink("bar"|"beam", master, slave)` 约束。
// M7-10: `Model.imposedMotion({ node, dof, series })`（规定节点位移时程 / 支座位移，静力 LoadControl；dof 1-based）。
// M7-11: `TwoNodeLink` 两节点连接单元（2D/3D，按局部方向配单轴材料；materials 槽位可 null）。
// M7-12: recorder/envelopeRecorder 采样间隔 `every`（每 k 个成功步采样，默认 1）、`Recorder.every`/`stepsSinceRecord`。
// M7-13: 多节点/多自由面向量 recorder `m.recorder({ nodes, dofs, response?, every? })`（通道宽 nodes×dofs，values 扁平；`Recorder.width`；envelopeRecorder 不支持）。
// M7-14: `CorotationalBeam2D` 共旋弹性梁单元（2D 有限转动几何非线性；`new CorotationalBeam2D({...})` + `m.addElement` 分派 + `m.addCorotBeam2d(i, j, A, E, I, rho?, consistent?)`）。
// M7-15: `equalDOF` / `rigidLink` 可选 `method: "penalty"` + `alpha`（`opts?: ConstraintOptions`；缺省 transformation、alpha 缺省 1e8；静态全路径、不可与 transform/隔板混用）。
// M7-16: Node 入口 `m.recorder(opts)` 可选 `sink: "path" | { path, format?: "csv"|"text" }`（创建时覆盖写初文件；每次
//        `Analysis.run()` 成功后同步覆盖写完整当前内容；`Recorder.flushSink()`；`envelopeRecorder` 不支持 sink；浏览器入口拦截报错）。
import { execFileSync } from "node:child_process";
import { mkdirSync, writeFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const pkgDir = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const root = path.resolve(pkgDir, "..", "..");
const crate = path.join(root, "crates", "feajs-wasm");
const dist = path.join(pkgDir, "dist");
const mode = process.argv.includes("--release") ? "--release" : "--dev";

mkdirSync(dist, { recursive: true });
// NOTE: no rmSync(dist) here — wasm-pack overwrites its out-dir in place.

const wasmPack = process.platform === "win32" ? "wasm-pack.exe" : "wasm-pack";
for (const [target, out] of [
  ["nodejs", "wasm-node"],
  ["web", "wasm-web"],
]) {
  execFileSync(
    wasmPack,
    ["build", crate, "--target", target, "--out-dir", path.join(dist, out), "--out-name", "feajs_wasm", mode],
    { stdio: "inherit" },
  );
}

// The variadic `n.fix("ux", "uy")` → wasm `__fix(array)` shim (wasm-bindgen has no
// variadic exports). Shared by both entries.
const fixShim = `
// facade: variadic n.fix("ux", "uy") → wasm __fix(array)
const Node_ = wasm.Node;
const __fix = Node_.prototype.__fix;
Node_.prototype.fix = function (...dofs) {
  return __fix.call(this, dofs.length === 1 && Array.isArray(dofs[0]) ? dofs[0] : dofs);
};
// facade: variadic m.addNode(tag, x, y) → wasm addNode(tag, [x, y])
const Model_ = wasm.Model;
const __addNode = Model_.prototype.addNode;
Model_.prototype.addNode = function (tag, ...coords) {
  const arr = coords.length === 1 && (Array.isArray(coords[0]) || ArrayBuffer.isView(coords[0])) ? coords[0] : coords;
  return __addNode.call(this, tag, arr);
};
// facade: equalDOF / rigidLink 最多 4 个实参（多余实参 → FeaError("badArgs")；M7-15）
for (const __cname of ["equalDOF", "rigidLink"]) {
  const __cfn = Model_.prototype[__cname];
  Model_.prototype[__cname] = function (...args) {
    if (args.length > 4) {
      const e = new Error(__cname + ": too many arguments (expected at most 4)");
      e.name = "FeaError"; e.code = "badArgs";
      throw e;
    }
    return __cfn.apply(this, args);
  };
}
// facade: Model.loadBinary(bytes) 归一化 Uint8Array / ArrayBuffer / ArrayBufferView（尊重 byteOffset/byteLength）
const __loadBinary = Model_.loadBinary;
if (typeof __loadBinary === "function") {
  Model_.loadBinary = function (bytes) {
    let u8;
    const tag = Object.prototype.toString.call(bytes);
    if (bytes instanceof Uint8Array) {
      u8 = bytes;
    } else if (bytes instanceof ArrayBuffer || tag === "[object ArrayBuffer]") {
      u8 = new Uint8Array(bytes);
    } else if (ArrayBuffer.isView(bytes)) {
      u8 = new Uint8Array(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    } else {
      const e = new Error(
        "Model.loadBinary: bytes must be a Uint8Array, ArrayBuffer or ArrayBufferView (got " +
          (bytes === null ? "null" : typeof bytes) +
          ")",
      );
      e.name = "FeaError";
      e.code = "badArgs";
      throw e;
    }
    return __loadBinary.call(this, u8.slice());
  };
}
// facade: 纤维截面 / 零长度截面 的规格对象（纯数据容器；数值由 wasm addZeroLengthSection 校验）
class RectPatch {
  constructor(opts) { Object.assign(this, opts); this.kind = "RectPatch"; }
}
class StraightLayer {
  constructor(opts) { Object.assign(this, opts); this.kind = "StraightLayer"; }
}
class FiberSection {
  constructor(opts) { Object.assign(this, opts); this.kind = "FiberSection"; }
}
class CircPatch {
  constructor(opts) { Object.assign(this, opts); this.kind = "CircPatch"; }
}
// 单元规格类（facade 数据容器）：未知键 / 非对象 → FeaError("badArgs")（M3-02 起）
function __checkSpecKeys(what, opts, allowed) {
  if (opts === null || typeof opts !== "object") {
    const e = new Error(what + ": options must be an object");
    e.name = "FeaError"; e.code = "badArgs";
    throw e;
  }
  for (const k of Object.keys(opts)) {
    if (allowed.indexOf(k) < 0) {
      const e = new Error(what + ': unknown option "' + k + '" (supported: ' + allowed.join(", ") + ")");
      e.name = "FeaError"; e.code = "badArgs";
      throw e;
    }
  }
}
class ZeroLengthSection {
  constructor(opts) {
    __checkSpecKeys("ZeroLengthSection", opts, ["i", "j", "section"]);
    this.opts = opts; this.kind = "ZeroLengthSection";
  }
}
class DispBeamColumn2D {
  constructor(opts) {
    __checkSpecKeys("DispBeamColumn2D", opts, ["i", "j", "section", "integration", "transform", "rho", "consistent"]);
    this.opts = opts; this.kind = "DispBeamColumn2D";
  }
}
class ForceBeamColumn2D {
  constructor(opts) {
    __checkSpecKeys("ForceBeamColumn2D", opts, ["i", "j", "section", "integration", "transform", "rho", "consistent"]);
    this.opts = opts; this.kind = "ForceBeamColumn2D";
  }
}
class TwoNodeLink {
  constructor(opts) {
    __checkSpecKeys("TwoNodeLink", opts, ["i", "j", "materials", "orientation", "vecxz"]);
    this.opts = opts; this.kind = "TwoNodeLink";
  }
}
// facade: m.addElement(spec) → 按 spec.kind 分派到 wasm addTruss / addBeam2D / addZeroLengthSection
const __addTruss = Model_.prototype.addTruss;
const __addBeam2D = Model_.prototype.addBeam2D;
const __addCorotBeam2D = Model_.prototype.addCorotBeam2D;
const __addBeam3D = Model_.prototype.addBeam3D;
const __addZLS = Model_.prototype.addZeroLengthSection;
const __addDispBeam2D = Model_.prototype.addDispBeam2D;
const __addForceBeam2D = Model_.prototype.addForceBeam2D;
const __addFourNodeQuad = Model_.prototype.addFourNodeQuad;
const __addTri31 = Model_.prototype.addTri31;
const __addSSPquad = Model_.prototype.addSSPquad;
const __addBrick = Model_.prototype.addBrick;
const __addSSPbrick = Model_.prototype.addSSPbrick;
const __addShellMITC4 = Model_.prototype.addShellMITC4;
const __addTwoNodeLink = Model_.prototype.addTwoNodeLink;
Model_.prototype.addElement = function (el) {
  const kind = el && el.kind;
  if (typeof kind === "string" && wasm.__feajsHasPluginElement(kind)) return this.__addPluginElement(el);
  if (kind === "Truss") return __addTruss.call(this, el);
  if (kind === "ElasticBeamColumn2D") return __addBeam2D.call(this, el);
  if (kind === "CorotationalBeam2D") return __addCorotBeam2D.call(this, el);
  if (kind === "ElasticBeamColumn3D") return __addBeam3D.call(this, el);
  if (kind === "FourNodeQuad") return __addFourNodeQuad.call(this, el);
  if (kind === "Tri31") return __addTri31.call(this, el);
  if (kind === "SSPquad") return __addSSPquad.call(this, el);
  if (kind === "Brick") return __addBrick.call(this, el);
  if (kind === "SSPbrick") return __addSSPbrick.call(this, el);
  if (kind === "ShellMITC4") {
    if (!(el instanceof wasm.ShellMITC4)) {
      const ne = new Error("ShellMITC4: expected a ShellMITC4 instance");
      ne.name = "FeaError";
      ne.code = "badArgs";
      throw ne;
    }
    return __addShellMITC4.call(this, el);
  }
  if (kind === "ZeroLengthSection") {
    const o = el.opts || {};
    if (!(o.i instanceof Node_) || !(o.j instanceof Node_)) {
      const ne = new Error("ZeroLengthSection: i and j must be Node handles");
      ne.name = "FeaError";
      ne.code = "badArgs";
      throw ne;
    }
    return __addZLS.call(this, o.i, o.j, o.section);
  }
  if (kind === "TwoNodeLink") {
    const o = el.opts || {};
    if (!(o.i instanceof Node_) || !(o.j instanceof Node_)) {
      const ne = new Error("TwoNodeLink: i and j must be Node handles");
      ne.name = "FeaError";
      ne.code = "badArgs";
      throw ne;
    }
    return __addTwoNodeLink.call(
      this,
      o.i,
      o.j,
      o.materials === undefined ? null : o.materials,
      o.orientation === undefined ? null : o.orientation,
      o.vecxz === undefined ? null : o.vecxz,
    );
  }
  if (kind === "DispBeamColumn2D") {
    const o = el.opts || {};
    if (!(o.i instanceof Node_) || !(o.j instanceof Node_)) {
      const ne = new Error("DispBeamColumn2D: i and j must be Node handles");
      ne.name = "FeaError";
      ne.code = "badArgs";
      throw ne;
    }
    if (o.transform !== undefined && (!o.transform || (o.transform.kind !== "Linear2D" && o.transform.kind !== "PDelta2D"))) {
      const tk = o.transform && o.transform.kind;
      const te = new Error("DispBeamColumn2D: transform" + (tk ? ' "' + tk + '"' : "") + " must be Linear2D or PDelta2D");
      te.name = "FeaError";
      te.code = "badArgs";
      throw te;
    }
    return __addDispBeam2D.call(this, o.i, o.j, o.section, o.integration === undefined ? null : o.integration, o.transform === undefined ? null : o.transform, o.rho === undefined && o.consistent === undefined ? null : { rho: o.rho, consistent: o.consistent });
  }
  if (kind === "ForceBeamColumn2D") {
    const o = el.opts || {};
    if (!(o.i instanceof Node_) || !(o.j instanceof Node_)) {
      const ne = new Error("ForceBeamColumn2D: i and j must be Node handles");
      ne.name = "FeaError";
      ne.code = "badArgs";
      throw ne;
    }
    if (o.transform !== undefined && (!o.transform || (o.transform.kind !== "Linear2D" && o.transform.kind !== "PDelta2D"))) {
      const tk = o.transform && o.transform.kind;
      const te = new Error("ForceBeamColumn2D: transform" + (tk ? ' "' + tk + '"' : "") + " must be Linear2D or PDelta2D");
      te.name = "FeaError";
      te.code = "badArgs";
      throw te;
    }
    return __addForceBeam2D.call(this, o.i, o.j, o.section, o.integration === undefined ? null : o.integration, o.transform === undefined ? null : o.transform, o.rho === undefined && o.consistent === undefined ? null : { rho: o.rho, consistent: o.consistent });
  }
  const err = new Error("addElement: unsupported element spec" + (kind ? ' (kind="' + kind + '")' : ""));
  err.name = "FeaError";
  err.code = "badArgs";
  throw err;
};
// facade: M7-14 便捷方法 m.addCorotBeam2d(iNode, jNode, A, E, I, rho?, consistent?) → ElementRef
Model_.prototype.addCorotBeam2d = function (i, j, A, E, I, rho, consistent) {
  const o = { i, j, A, E, I };
  if (rho !== undefined) o.rho = rho;
  if (consistent !== undefined) o.consistent = consistent;
  return __addCorotBeam2D.call(this, new wasm.CorotationalBeam2D(o));
};
// facade: M4-03 向 wasm 登记 JS 类构造器（句柄 instanceof 校验；node 入口立即登记、web 入口在 init() 后登记）
const __registerFacadeClasses = () => {
  wasm.__feajsRegisterClass("Node", wasm.Node);
  wasm.__feajsRegisterClass("ElasticMembranePlateSection", wasm.ElasticMembranePlateSection);
  // M7-04 静力收敛算法类（instanceof 校验；裸 {kind} 对象仍按旧行为拒绝）
  wasm.__feajsRegisterClass("NewtonLineSearch", wasm.NewtonLineSearch);
  wasm.__feajsRegisterClass("Broyden", wasm.Broyden);
  wasm.__feajsRegisterClass("BFGS", wasm.BFGS);
  wasm.__feajsRegisterClass("KrylovNewton", wasm.KrylovNewton);
  // M7-05 时程积分器实例识别（analysis 解析严格要求注册类实例；裸 {kind} 对象拒绝）
  wasm.__feajsRegisterClass("Newmark", wasm.Newmark);
  wasm.__feajsRegisterClass("HHT", wasm.HHT);
  wasm.__feajsRegisterClass("TRBDF2", wasm.TRBDF2);
  wasm.__feajsRegisterClass("GeneralizedAlpha", wasm.GeneralizedAlpha);
  wasm.__feajsRegisterClass("ExplicitDifference", wasm.ExplicitDifference);
};
// facade: M6-03 WASM 插件运行时（loadWasmPlugin；Node / 浏览器 / Worker 通用）
//   - uniaxial：校验 feajs_abi_version() === 1 → 构造 proto（内部句柄存 Symbol("feajs.plugin.handle")
//     属性——Object.keys / 普通属性规格无法覆盖；惰性 feajs_create；取值类 op 用
//     feajs_out_ptr() + 每次重新取 memory.buffer 的 DataView 小端读取）→ registerUniaxialMaterial；
//   - element：校验 abi 与 feajs_elem_nnodes/ndm/ndf（2/2/2）→ 工厂 bridge（stiffness/force）→
//     registerPluginElement；随后 m.addElement({ kind, nodes: [i, j], ka, kt }) 可用。
//   - 幂等：同进程同名已注册（wasm.__feajsHasUniaxialMaterial / __feajsHasPluginElement）即跳过注册；
//     loadWasmPlugin 另按 kind + name + source 标识缓存 Promise，重复调用返回同一 info（不重新实例化）。
function __pluginError(message, code) {
  const e = new Error(message);
  e.name = "FeaError";
  e.code = code;
  return e;
}
function __pluginAbiMismatch(got, want) {
  return __pluginError("plugin ABI mismatch: got " + got + ", want " + want, "abiMismatch");
}
function __pluginCheckOpts(opts) {
  if (opts === undefined || opts === null) return {};
  if (typeof opts !== "object" || Array.isArray(opts)) {
    throw __pluginError("loadWasmPlugin: options must be an object (e.g. { manifest, name, kind })", "badArgs");
  }
  const allowed = ["manifest", "manifestUrl", "name", "kind"];
  for (const k of Object.keys(opts)) {
    if (allowed.indexOf(k) < 0) {
      throw __pluginError('loadWasmPlugin: unknown option "' + k + '" (supported: manifest, manifestUrl, name, kind)', "badArgs");
    }
  }
  if (opts.manifest !== undefined && opts.manifest !== null && (typeof opts.manifest !== "object" || Array.isArray(opts.manifest))) {
    throw __pluginError('loadWasmPlugin: option "manifest" must be an object', "badArgs");
  }
  if (opts.manifestUrl !== undefined && typeof opts.manifestUrl !== "string") {
    throw __pluginError('loadWasmPlugin: option "manifestUrl" must be a string URL', "badArgs");
  }
  if (opts.name !== undefined && (typeof opts.name !== "string" || opts.name.trim() === "")) {
    throw __pluginError('loadWasmPlugin: option "name" must be a non-empty string', "badArgs");
  }
  if (opts.kind !== undefined && opts.kind !== "uniaxial" && opts.kind !== "element") {
    throw __pluginError('loadWasmPlugin: option "kind" must be "uniaxial" or "element"', "badArgs");
  }
  return opts;
}
async function __pluginFetch(url, what) {
  let resp;
  try {
    resp = await fetch(url);
  } catch (e) {
    throw __pluginError("loadWasmPlugin: failed to fetch " + what + " (" + url + "): " + (e && e.message ? e.message : e), "io");
  }
  if (!resp || resp.ok === false) {
    throw __pluginError("loadWasmPlugin: failed to fetch " + what + " (" + url + "): HTTP " + (resp ? resp.status : "?"), "io");
  }
  return resp;
}
function __pluginIsArrayBuffer(src) {
  return src instanceof ArrayBuffer || Object.prototype.toString.call(src) === "[object ArrayBuffer]";
}
function __pluginIsBytes(src) {
  return __pluginIsArrayBuffer(src) || ArrayBuffer.isView(src);
}
// loadWasmPlugin 幂等缓存：键 = kind + "|" + name（或空）+ "|" + source 标识。
//   - URL 字符串 / URL：source 标识 = "url:" + String(source)；
//   - ArrayBuffer / ArrayBufferView：source 标识 = "bytes:" + 字节长度 + ":" + FNV-1a 32 位内容哈希；
//   - Response / WebAssembly.Module：无法稳定标识内容，不缓存（但注册阶段仍由
//     __feajsHasUniaxialMaterial / __feajsHasPluginElement 幂等跳过，不重复注册）。
// 缓存 Promise（并发去重）；失败时移除缓存项允许重试；成功后同时写入 finalKey（kind|info.name|source）。
// 约定：同进程同名首次注册为准（已存在同名材料/单元即视为已加载，不重复注册/不抛错）。
const __pluginCache = new Map();
function __pluginSourceKey(source) {
  if (typeof source === "string") return "url:" + source;
  if (typeof URL !== "undefined" && source instanceof URL) return "url:" + String(source);
  if (__pluginIsBytes(source)) {
    const bytes = __pluginIsArrayBuffer(source)
      ? new Uint8Array(source)
      : new Uint8Array(source.buffer, source.byteOffset, source.byteLength);
    let h = 0x811c9dc5;
    for (let i = 0; i < bytes.length; i++) {
      h ^= bytes[i];
      h = Math.imul(h, 0x01000193) >>> 0;
    }
    return "bytes:" + bytes.length + ":" + h.toString(16);
  }
  return null;
}
function __pluginManifestName(manifest, kind) {
  if (!manifest) return undefined;
  if (kind === "uniaxial" && Array.isArray(manifest.materials) && manifest.materials.length === 1) {
    const m = manifest.materials[0];
    if (m && typeof m === "object" && !Array.isArray(m) && typeof m.name === "string" && m.name.trim() !== "") {
      return m.name;
    }
  }
  if (kind === "element" && Array.isArray(manifest.elements) && manifest.elements.length === 1) {
    const e = manifest.elements[0];
    if (e && typeof e === "object" && !Array.isArray(e) && typeof e.name === "string" && e.name.trim() !== "") {
      return e.name;
    }
  }
  return undefined;
}
async function __pluginCompile(source) {
  if (typeof WebAssembly === "undefined") {
    throw __pluginError("loadWasmPlugin: WebAssembly is not available in this environment", "abiMismatch");
  }
  const isUrl = typeof source === "string" || (typeof URL !== "undefined" && source instanceof URL);
  if (typeof WebAssembly.Module !== "undefined" && source instanceof WebAssembly.Module) return source;
  if (isUrl) {
    const url = String(source);
    const resp = await __pluginFetch(url, "plugin wasm");
    let mod = null;
    let streamErr = null;
    if (typeof WebAssembly.compileStreaming === "function" && typeof resp.clone === "function") {
      try {
        mod = await WebAssembly.compileStreaming(Promise.resolve(resp.clone()));
      } catch (e) {
        streamErr = e;
        mod = null;
      }
    }
    if (!mod) {
      let bytes;
      try {
        bytes = await resp.arrayBuffer();
      } catch (e) {
        throw __pluginError("loadWasmPlugin: failed to read wasm response (" + url + "): " + (e && e.message ? e.message : e), "io");
      }
      try {
        mod = await WebAssembly.compile(bytes);
      } catch (e) {
        throw __pluginError(
          "loadWasmPlugin: invalid wasm plugin (" + url + "): " + (e && e.message ? e.message : e) +
            (streamErr ? " [streaming: " + (streamErr.message || streamErr) + "]" : ""),
          "abiMismatch",
        );
      }
    }
    return mod;
  }
  if (typeof Response !== "undefined" && source instanceof Response) {
    let bytes;
    try {
      bytes = await source.arrayBuffer();
    } catch (e) {
      throw __pluginError("loadWasmPlugin: failed to read wasm response: " + (e && e.message ? e.message : e), "io");
    }
    try {
      return await WebAssembly.compile(bytes);
    } catch (e) {
      throw __pluginError("loadWasmPlugin: invalid wasm plugin: " + (e && e.message ? e.message : e), "abiMismatch");
    }
  }
  if (__pluginIsBytes(source)) {
    const bytes = __pluginIsArrayBuffer(source)
      ? new Uint8Array(source)
      : new Uint8Array(source.buffer, source.byteOffset, source.byteLength);
    try {
      return await WebAssembly.compile(bytes);
    } catch (e) {
      throw __pluginError("loadWasmPlugin: invalid wasm plugin bytes: " + (e && e.message ? e.message : e), "abiMismatch");
    }
  }
  throw __pluginError(
    "loadWasmPlugin: source must be a URL string, Response, WebAssembly.Module, ArrayBuffer or ArrayBufferView",
    "badArgs",
  );
}
async function __pluginInstantiate(mod) {
  let imports = 0;
  try {
    imports = WebAssembly.Module.imports(mod).length;
  } catch (e) {
    imports = 0;
  }
  if (imports > 0) {
    throw __pluginError(
      "plugin ABI mismatch: wasm plugin declares " + imports + " import(s); only self-contained plugins (0 imports) are supported",
      "abiMismatch",
    );
  }
  try {
    const inst = await WebAssembly.instantiate(mod, {});
    return inst && inst.instance ? inst.instance.exports : inst.exports;
  } catch (e) {
    throw __pluginError("plugin ABI mismatch: failed to instantiate wasm plugin: " + (e && e.message ? e.message : e), "abiMismatch");
  }
}
function __pluginRequireFn(exp, name) {
  const f = exp[name];
  if (typeof f !== "function") {
    throw __pluginError('plugin ABI mismatch: missing required wasm export "' + name + '"', "abiMismatch");
  }
  return f;
}
function __pluginCheckAbi(exp) {
  const f = __pluginRequireFn(exp, "feajs_abi_version");
  const got = f();
  if (got !== 1) throw __pluginAbiMismatch(got, 1);
  return got;
}
function __pluginReadUtf8(exp, ptrFn, lenFn, what) {
  const ptr = ptrFn() >>> 0;
  const len = lenFn() >>> 0;
  if (len === 0) return "";
  const mem = exp.memory;
  if (!mem || !mem.buffer) {
    throw __pluginError("plugin ABI mismatch: plugin does not export wasm memory", "abiMismatch");
  }
  try {
    const bytes = new Uint8Array(mem.buffer, ptr, len);
    return new TextDecoder("utf-8", { fatal: true }).decode(bytes);
  } catch (e) {
    throw __pluginError(
      "plugin ABI mismatch: " + what + " is not valid UTF-8 or lies outside wasm memory: " + (e && e.message ? e.message : e),
      "abiMismatch",
    );
  }
}
function __pluginCheckManifestAbi(manifest) {
  if (!manifest || manifest.abi_version === undefined) return;
  if (typeof manifest.abi_version !== "number") {
    throw __pluginError("loadWasmPlugin: manifest abi_version must be a number", "badArgs");
  }
  if (manifest.abi_version !== 1) throw __pluginAbiMismatch(manifest.abi_version, 1);
}
function __pluginMergeKind(opts, manifest) {
  let kind = opts.kind;
  if (manifest && manifest.kind !== undefined) {
    if (manifest.kind !== "uniaxial" && manifest.kind !== "element") {
      throw __pluginError('loadWasmPlugin: manifest.kind must be "uniaxial" or "element"', "badArgs");
    }
    if (kind !== undefined && kind !== manifest.kind) {
      throw __pluginError(
        "loadWasmPlugin: option kind " + JSON.stringify(kind) + " conflicts with manifest.kind " + JSON.stringify(manifest.kind),
        "badArgs",
      );
    }
    kind = manifest.kind;
  }
  return kind === undefined ? "uniaxial" : kind;
}
function __pluginLoadUniaxial(exp, opts, manifest, abiVersion) {
  __pluginRequireFn(exp, "feajs_create");
  __pluginRequireFn(exp, "feajs_call");
  __pluginRequireFn(exp, "feajs_clone");
  __pluginRequireFn(exp, "feajs_destroy");
  const namePtr = __pluginRequireFn(exp, "feajs_material_name_ptr");
  const nameLen = __pluginRequireFn(exp, "feajs_material_name_len");
  const outPtrFn = __pluginRequireFn(exp, "feajs_out_ptr");
  const exportedName = __pluginReadUtf8(exp, namePtr, nameLen, "material name");
  if (!exportedName || exportedName.trim() === "") {
    throw __pluginError("plugin ABI mismatch: plugin exports an empty material name", "abiMismatch");
  }
  __pluginCheckManifestAbi(manifest);
  let requested;
  if (manifest && manifest.materials !== undefined) {
    if (!Array.isArray(manifest.materials)) {
      throw __pluginError("loadWasmPlugin: manifest materials must be an array", "badArgs");
    }
    if (manifest.materials.length > 1) {
      throw __pluginError(
        "plugin ABI v1 exports one uniaxial material per .wasm (manifest lists " + manifest.materials.length + ")",
        "badArgs",
      );
    }
    if (manifest.materials.length === 1) {
      const m = manifest.materials[0];
      if (!m || typeof m !== "object" || Array.isArray(m)) {
        throw __pluginError("loadWasmPlugin: manifest materials[0] must be an object", "badArgs");
      }
      if (m.kind !== undefined && m.kind !== "uniaxial") {
        throw __pluginError('loadWasmPlugin: manifest materials[0].kind must be "uniaxial"', "badArgs");
      }
      if (m.name !== undefined) {
        if (typeof m.name !== "string" || m.name.trim() === "") {
          throw __pluginError("loadWasmPlugin: manifest materials[0].name must be a non-empty string", "badArgs");
        }
        requested = m.name;
      }
    }
  }
  if (opts.name !== undefined) {
    if (requested !== undefined && requested !== opts.name) {
      throw __pluginError(
        "loadWasmPlugin: option name " + JSON.stringify(opts.name) + " conflicts with manifest material name " + JSON.stringify(requested),
        "badArgs",
      );
    }
    requested = opts.name;
  }
  if (requested !== undefined && requested !== exportedName) {
    throw __pluginError(
      "plugin ABI mismatch: exported material name " + JSON.stringify(exportedName) + " does not match requested name " + JSON.stringify(requested),
      "abiMismatch",
    );
  }
  const name = requested !== undefined ? requested : exportedName;
  // 幂等：同进程同名已注册（内置/JS/插件）直接返回 info，不重复注册、不抛错（首次注册为准）。
  if (typeof wasm.__feajsHasUniaxialMaterial === "function" && wasm.__feajsHasUniaxialMaterial(name)) {
    return { name: name, kind: "uniaxial", materials: [name], abiVersion: abiVersion };
  }
  const OP_SET = 1, OP_STRESS = 2, OP_TANGENT = 3, OP_COMMIT = 4, OP_REVERT = 5, OP_STRAIN = 6, OP_INITIAL_TANGENT = 7, OP_REVERT_TO_START = 8;
  // 内部句柄存 Symbol 键：Object.keys / 规格自有字符串属性复制无法触及，恶意规格 { __h: 4 } 无效。
  const H = Symbol("feajs.plugin.handle");
  function ensureH(self) {
    if (self[H] === undefined || self[H] === null || self[H] === 0) {
      const h = exp.feajs_create();
      if (!h) throw __pluginError("plugin material " + JSON.stringify(name) + ": feajs_create returned null", "other");
      self[H] = h;
    }
    return self[H];
  }
  function callStatus(self, op, a0, a1) {
    const h = ensureH(self);
    const st = exp.feajs_call(h, op, a0, a1, 0);
    if (st !== 0) {
      throw __pluginError("plugin material " + JSON.stringify(name) + ": feajs_call(op=" + op + ") failed with status " + st, "other");
    }
  }
  function callValue(self, op, a0, a1) {
    const h = ensureH(self);
    const outPtr = outPtrFn() >>> 0;
    const st = exp.feajs_call(h, op, a0, a1, outPtr);
    if (st !== 0) {
      throw __pluginError("plugin material " + JSON.stringify(name) + ": feajs_call(op=" + op + ") failed with status " + st, "other");
    }
    // 每次调用后重新取 memory.buffer（feajs_call 可能触发 memory.grow，旧视图会失效）
    const dv = new DataView(exp.memory.buffer);
    return dv.getFloat64(outPtr, true);
  }
  const proto = {
    setTrialStrain(strain, rate) {
      callStatus(this, OP_SET, strain, rate === undefined ? 0 : rate);
    },
    getStrain() {
      return callValue(this, OP_STRAIN, 0, 0);
    },
    stress() {
      return callValue(this, OP_STRESS, 0, 0);
    },
    tangent() {
      return callValue(this, OP_TANGENT, 0, 0);
    },
    initialTangent() {
      return callValue(this, OP_INITIAL_TANGENT, 0, 0);
    },
    commit() {
      callStatus(this, OP_COMMIT, 0, 0);
    },
    revert() {
      callStatus(this, OP_REVERT, 0, 0);
    },
    revertToStart() {
      callStatus(this, OP_REVERT_TO_START, 0, 0);
    },
    clone() {
      const h = ensureH(this);
      const nh = exp.feajs_clone(h);
      if (!nh) throw __pluginError("plugin material " + JSON.stringify(name) + ": feajs_clone returned null", "other");
      const o = Object.create(proto);
      o[H] = nh;
      return o;
    },
  };
  wasm.registerUniaxialMaterial(name, proto);
  return { name: name, kind: "uniaxial", materials: [name], abiVersion: abiVersion };
}
function __pluginLoadElement(exp, opts, manifest, abiVersion) {
  const nnodes = __pluginRequireFn(exp, "feajs_elem_nnodes")();
  const ndm = __pluginRequireFn(exp, "feajs_elem_ndm")();
  const ndf = __pluginRequireFn(exp, "feajs_elem_ndf")();
  __pluginRequireFn(exp, "feajs_elem_stiffness");
  __pluginRequireFn(exp, "feajs_elem_force");
  if (nnodes !== 2 || ndm !== 2 || ndf !== 2) {
    throw __pluginError(
      "plugin ABI mismatch: element wasm plugin must export 2 nodes / ndm=2 / ndf=2 (got " + nnodes + " / " + ndm + " / " + ndf + ")",
      "abiMismatch",
    );
  }
  __pluginCheckManifestAbi(manifest);
  let exportedName = "";
  if (typeof exp.feajs_elem_name_ptr === "function" && typeof exp.feajs_elem_name_len === "function") {
    exportedName = __pluginReadUtf8(exp, exp.feajs_elem_name_ptr, exp.feajs_elem_name_len, "element name");
  }
  let requested;
  if (manifest && manifest.elements !== undefined) {
    if (!Array.isArray(manifest.elements)) {
      throw __pluginError("loadWasmPlugin: manifest elements must be an array", "badArgs");
    }
    if (manifest.elements.length > 1) {
      throw __pluginError(
        "plugin ABI v1 exports one element per .wasm (manifest lists " + manifest.elements.length + ")",
        "badArgs",
      );
    }
    if (manifest.elements.length === 1) {
      const e = manifest.elements[0];
      if (!e || typeof e !== "object" || Array.isArray(e)) {
        throw __pluginError("loadWasmPlugin: manifest elements[0] must be an object", "badArgs");
      }
      if (e.kind !== undefined && e.kind !== "element") {
        throw __pluginError('loadWasmPlugin: manifest elements[0].kind must be "element"', "badArgs");
      }
      for (const key of ["nnodes", "ndm", "ndf"]) {
        if (e[key] !== undefined && e[key] !== 2) {
          throw __pluginError(
            "plugin ABI mismatch: manifest elements[0]." + key + " must be 2 for this runtime (got " + e[key] + ")",
            "abiMismatch",
          );
        }
      }
      if (e.name !== undefined) {
        if (typeof e.name !== "string" || e.name.trim() === "") {
          throw __pluginError("loadWasmPlugin: manifest elements[0].name must be a non-empty string", "badArgs");
        }
        requested = e.name;
      }
    }
  }
  if (opts.name !== undefined) {
    if (requested !== undefined && requested !== opts.name) {
      throw __pluginError(
        "loadWasmPlugin: option name " + JSON.stringify(opts.name) + " conflicts with manifest element name " + JSON.stringify(requested),
        "badArgs",
      );
    }
    requested = opts.name;
  }
  if (exportedName && exportedName.trim() !== "") {
    if (requested !== undefined && requested !== exportedName) {
      throw __pluginError(
        "plugin ABI mismatch: exported element name " + JSON.stringify(exportedName) + " does not match requested name " + JSON.stringify(requested),
        "abiMismatch",
      );
    }
  }
  if (requested === undefined) requested = exportedName;
  if (requested === undefined || requested.trim() === "") {
    throw __pluginError(
      "loadWasmPlugin: element plugin requires a name (opts.name, manifest.elements[0].name or feajs_elem_name_ptr/len)",
      "badArgs",
    );
  }
  const name = requested;
  // 幂等：同进程同名插件单元已注册（首次注册为准）直接返回 info，不重复注册/不抛错。
  if (typeof wasm.__feajsHasPluginElement === "function" && wasm.__feajsHasPluginElement(name)) {
    return { name: name, kind: "element", elements: [name], abiVersion: abiVersion };
  }
  function checkCoords(coords) {
    if (!coords || typeof coords.length !== "number" || coords.length !== 4) {
      throw __pluginError("plugin element " + JSON.stringify(name) + ": expected coords Float64Array [x1, y1, x2, y2]", "badArgs");
    }
    for (let i = 0; i < 4; i++) {
      if (typeof coords[i] !== "number" || !Number.isFinite(coords[i])) {
        throw __pluginError("plugin element " + JSON.stringify(name) + ": coords must be 4 finite numbers", "badArgs");
      }
    }
    const dx = coords[2] - coords[0];
    const dy = coords[3] - coords[1];
    const L = Math.sqrt(dx * dx + dy * dy);
    if (!(L > 1e-12)) {
      throw __pluginError("plugin element " + JSON.stringify(name) + ": zero-length element (L = " + L + " <= 1e-12)", "badArgs");
    }
    return L;
  }
  function checkDisp(disp) {
    if (!disp || typeof disp.length !== "number" || disp.length !== 4) {
      throw __pluginError("plugin element " + JSON.stringify(name) + ": expected disp Float64Array(4)", "badArgs");
    }
    for (let i = 0; i < 4; i++) {
      if (typeof disp[i] !== "number" || !Number.isFinite(disp[i])) {
        throw __pluginError("plugin element " + JSON.stringify(name) + ": disp must be 4 finite numbers", "badArgs");
      }
    }
  }
  function readSpecCoords(spec) {
    const nodes = spec && spec.nodes;
    if (!Array.isArray(nodes) || nodes.length !== 2) {
      throw __pluginError("plugin element " + JSON.stringify(name) + ': spec requires "nodes": [Node, Node]', "badArgs");
    }
    const one = (n, label) => {
      if (!n || typeof n.coords !== "function") {
        throw __pluginError("plugin element " + JSON.stringify(name) + ": nodes" + label + " must be a Node handle", "badArgs");
      }
      let c;
      try {
        c = n.coords();
      } catch (e) {
        throw __pluginError(
          "plugin element " + JSON.stringify(name) + ": failed to read node coords: " + (e && e.message ? e.message : e),
          "badArgs",
        );
      }
      if (!c || c.length < 2 || !Number.isFinite(c[0]) || !Number.isFinite(c[1])) {
        throw __pluginError("plugin element " + JSON.stringify(name) + ": node coords must be finite", "badArgs");
      }
      return [c[0], c[1]];
    };
    const a = one(nodes[0], "[0]");
    const b = one(nodes[1], "[1]");
    return [a[0], a[1], b[0], b[1]];
  }
  function makeBridge(spec) {
    if (!spec || typeof spec !== "object" || Array.isArray(spec)) {
      throw __pluginError("plugin element " + JSON.stringify(name) + ": spec must be an object", "badArgs");
    }
    const ka = spec.ka;
    const kt = spec.kt;
    if (typeof ka !== "number" || !Number.isFinite(ka)) {
      throw __pluginError("plugin element " + JSON.stringify(name) + ': option "ka" must be a finite number', "badArgs");
    }
    if (typeof kt !== "number" || !Number.isFinite(kt)) {
      throw __pluginError("plugin element " + JSON.stringify(name) + ': option "kt" must be a finite number', "badArgs");
    }
    // 建元（addElement）时即校验节点存在性由 Rust 侧完成；此处校验坐标有限且 L > 1e-12
    checkCoords(readSpecCoords(spec));
    return {
      stiffness(coords) {
        checkCoords(coords);
        const ptr = exp.feajs_elem_stiffness(coords[0], coords[1], coords[2], coords[3], ka, kt) >>> 0;
        if (!ptr) {
          throw __pluginError("plugin element " + JSON.stringify(name) + ": feajs_elem_stiffness returned null", "abiMismatch");
        }
        return new Float64Array(exp.memory.buffer, ptr, 16).slice();
      },
      force(coords, disp) {
        checkCoords(coords);
        checkDisp(disp);
        const ptr = exp.feajs_elem_force(
          coords[0], coords[1], coords[2], coords[3], ka, kt, disp[0], disp[1], disp[2], disp[3],
        ) >>> 0;
        if (!ptr) {
          throw __pluginError("plugin element " + JSON.stringify(name) + ": feajs_elem_force returned null", "abiMismatch");
        }
        return new Float64Array(exp.memory.buffer, ptr, 4).slice();
      },
      update(coords, disp) {
        checkCoords(coords);
        checkDisp(disp);
      },
      commit() {},
      revert() {},
      revertToStart() {},
      clone() {
        return makeBridge(spec);
      },
    };
  }
  wasm.registerPluginElement(name, (spec) => makeBridge(spec));
  return { name: name, kind: "element", elements: [name], abiVersion: abiVersion };
}
export async function loadWasmPlugin(source, opts) {
  const o = __pluginCheckOpts(opts);
  let manifest = o.manifest !== undefined && o.manifest !== null ? o.manifest : null;
  if (!manifest && o.manifestUrl !== undefined) {
    const resp = await __pluginFetch(o.manifestUrl, "manifest");
    try {
      manifest = await resp.json();
    } catch (e) {
      throw __pluginError("loadWasmPlugin: invalid manifest JSON (" + o.manifestUrl + "): " + (e && e.message ? e.message : e), "badArgs");
    }
  }
  if (manifest !== null && (typeof manifest !== "object" || Array.isArray(manifest))) {
    throw __pluginError("loadWasmPlugin: manifest must be an object", "badArgs");
  }
  const kind = __pluginMergeKind(o, manifest);
  // manifest abi_version 校验在任何缓存命中之前（相同 source/name 但 manifest 声明错误版本仍需报错）。
  __pluginCheckManifestAbi(manifest);
  const sourceKey = __pluginSourceKey(source);
  const preName = o.name !== undefined ? o.name : __pluginManifestName(manifest, kind);
  const attemptKey = sourceKey ? kind + "|" + (preName === undefined ? "" : preName) + "|" + sourceKey : null;
  if (attemptKey) {
    const cached = __pluginCache.get(attemptKey);
    if (cached) return cached;
  }
  async function run() {
    const mod = await __pluginCompile(source);
    const exp = await __pluginInstantiate(mod);
    const abiVersion = __pluginCheckAbi(exp);
    return kind === "element" ? __pluginLoadElement(exp, o, manifest, abiVersion) : __pluginLoadUniaxial(exp, o, manifest, abiVersion);
  }
  if (!attemptKey) return run();
  let tracked = null;
  const p = (async () => {
    const info = await run();
    if (sourceKey) {
      const finalKey = info.kind + "|" + info.name + "|" + sourceKey;
      // 注意：finalKey 可能与 attemptKey 相同（此时缓存条目就是本 Promise 自身，
      // 不能在 run 内回读它，否则 Promise 自等待永不 settle）。
      if (finalKey !== attemptKey) {
        const existing = __pluginCache.get(finalKey);
        if (existing) return existing;
        __pluginCache.set(finalKey, Promise.resolve(info));
      }
    }
    return info;
  })().catch((e) => {
    if (__pluginCache.get(attemptKey) === tracked) __pluginCache.delete(attemptKey);
    throw e;
  });
  tracked = p;
  __pluginCache.set(attemptKey, p);
  return p;
}
`;

// M7-16: Node 入口 recorder 文件 sink（facade；wasm 键白名单不含 sink，故先校验并剥离）。
//   - sink: "path" 或 { path, format?: "csv" | "text" }（缺省 csv）；创建 recorder 时覆盖写初文件；
//   - 每次 Analysis.run() 成功返回后同步覆盖写该 model 所有 sink（完整当前内容 == rec.toCSV()；run 抛错不写）；
//   - envelopeRecorder 无 CSV/text 导出 → 传 sink 抛 FeaError("badArgs")；
//   - Recorder.flushSink() 手动重写（无 sink → no-op）；sink 不进入 toJSON()/saveBinary() 快照。
const nodeSinkShim = `
// facade: M7-16 recorder 文件 sink（仅 Node 入口）
const Recorder_ = wasm.Recorder;
const Analysis_ = wasm.Analysis;
const __modelSinks = new WeakMap();
const __recorderSinks = new WeakMap();
const __analysisModels = new WeakMap();
function __sinkError(what, msg) {
  const e = new Error(what + ": " + msg);
  e.name = "FeaError";
  e.code = "badArgs";
  return e;
}
function __parseSink(what, opts) {
  if (opts === null || typeof opts !== "object" || Array.isArray(opts)) return { opts, sink: null };
  if (!Object.prototype.hasOwnProperty.call(opts, "sink")) return { opts, sink: null };
  const raw = opts.sink;
  if (raw === undefined) {
    const copy = { ...opts };
    delete copy.sink;
    return { opts: copy, sink: null };
  }
  let path;
  let format = "csv";
  if (typeof raw === "string") {
    path = raw;
  } else if (raw !== null && typeof raw === "object" && !Array.isArray(raw)) {
    for (const k of Object.keys(raw)) {
      if (k !== "path" && k !== "format") {
        throw __sinkError(what, 'unknown sink option "' + k + '" (supported: path, format)');
      }
    }
    if (typeof raw.path !== "string" || raw.path.length === 0) {
      throw __sinkError(what, "sink.path must be a non-empty string");
    }
    path = raw.path;
    if (raw.format !== undefined) {
      if (raw.format !== "csv" && raw.format !== "text") {
        throw __sinkError(what, 'sink.format must be "csv" or "text"');
      }
      format = raw.format;
    }
  } else {
    throw __sinkError(what, 'sink must be a non-empty path string or { path, format?: "csv" | "text" }');
  }
  if (typeof path !== "string" || path.length === 0) {
    throw __sinkError(what, "sink path must be a non-empty string");
  }
  const copy = { ...opts };
  delete copy.sink;
  return { opts: copy, sink: { path, format } };
}
// 本仓库 Recorder 仅导出 toCSV()（无独立 toText()）；format "csv"/"text" 同为该文本导出。
function __sinkContent(rec) {
  return rec.toCSV();
}
function __writeSink(path, rec) {
  writeFileSync(path, __sinkContent(rec), "utf8");
}
const __recorderImpl = Model_.prototype.recorder;
Model_.prototype.recorder = function (opts) {
  const parsed = __parseSink("recorder", opts);
  const rec = __recorderImpl.call(this, parsed.opts);
  if (parsed.sink) {
    // 写初文件失败：向上抛原始 Node 错误（recorder 已在模型上创建，但不登记 sink，后续 run 不自动写）。
    __writeSink(parsed.sink.path, rec);
    __recorderSinks.set(rec, parsed.sink);
    let entries = __modelSinks.get(this);
    if (!entries) {
      entries = [];
      __modelSinks.set(this, entries);
    }
    entries.push({ rec, path: parsed.sink.path, format: parsed.sink.format });
  }
  return rec;
};
const __envelopeRecorderImpl = Model_.prototype.envelopeRecorder;
Model_.prototype.envelopeRecorder = function (opts) {
  const parsed = __parseSink("envelopeRecorder", opts);
  if (parsed.sink) {
    throw __sinkError(
      "envelopeRecorder",
      "sink is only supported for recorder (EnvelopeRecorder has no CSV/text export)",
    );
  }
  return __envelopeRecorderImpl.call(this, parsed.opts);
};
Object.defineProperty(Recorder_.prototype, "flushSink", {
  value: function () {
    const sink = __recorderSinks.get(this);
    if (!sink) return;
    __writeSink(sink.path, this);
  },
  writable: true,
  configurable: true,
  enumerable: false,
});
const __analysisImpl = Model_.prototype.analysis;
Model_.prototype.analysis = function (kind, opts) {
  const analysis = __analysisImpl.call(this, kind, opts);
  __analysisModels.set(analysis, this);
  return analysis;
};
const __runImpl = Analysis_.prototype.run;
Analysis_.prototype.run = function (steps) {
  const result = __runImpl.call(this, steps);
  const model = __analysisModels.get(this);
  if (model) {
    const entries = __modelSinks.get(model);
    if (entries) {
      for (const entry of entries) __writeSink(entry.path, entry.rec);
    }
  }
  return result;
};
`;

// M7-16: 浏览器入口拦截 sink（仅 Node 入口支持；本入口不引入 node 文件系统模块）。
const webSinkShim = `
// facade: M7-16 浏览器入口拦截 recorder sink（仅 Node 入口 dist/index.js 支持；本入口不引入 node 文件系统模块）
function __webRejectSink(opts) {
  if (opts === null || typeof opts !== "object" || Array.isArray(opts)) return opts;
  if (!Object.prototype.hasOwnProperty.call(opts, "sink")) return opts;
  if (opts.sink === undefined) {
    const copy = { ...opts };
    delete copy.sink;
    return copy;
  }
  const e = new Error("recorder sink is only available in the Node entry (fea.js/dist/index.js)");
  e.name = "FeaError";
  e.code = "badArgs";
  throw e;
}
for (const __sinkName of ["recorder", "envelopeRecorder"]) {
  const __sinkImpl = Model_.prototype[__sinkName];
  Model_.prototype[__sinkName] = function (opts) {
    return __sinkImpl.call(this, __webRejectSink(opts));
  };
}
`;

writeFileSync(
  path.join(dist, "index.js"),
  `// SPDX-License-Identifier: MIT OR Apache-2.0
// node entry (M1/M2; M5: init() 同构 no-op — 浏览器入口加载 wasm，node 入口无需异步初始化)
// M7-16: recorder 文件 sink（node:fs 仅在本入口引入；浏览器入口不引入）
import { writeFileSync } from "node:fs";
import * as wasm from "./wasm-node/feajs_wasm.js";
${fixShim}
${nodeSinkShim}
__registerFacadeClasses();
export const init = async () => {};
export const Node = Node_;
export const Model = Model_;
export const { Elastic, ElasticIsotropic, ElasticMembranePlateSection, Steel01, Steel02, ElasticPP, Concrete01, Concrete02, Concrete04, BoucWen, Truss, FourNodeQuad, Tri31, SSPquad, Brick, SSPbrick, ShellMITC4, Linear2D, PDelta2D, ElasticBeamColumn2D, CorotationalBeam2D, Linear3D, ElasticBeamColumn3D, Legendre, Lobatto, LinearSeries, ConstantSeries, Path, Trig, LoadControl, DisplacementControl, ArcLength, MinUnbalDispNorm, Newmark, HHT, TRBDF2, GeneralizedAlpha, ExplicitDifference, Linear, NewtonRaphson, ModifiedNewton, NewtonLineSearch, Broyden, BFGS, KrylovNewton, Recorder, EnvelopeRecorder, PlainPattern, Analysis, ElementRef, version, registerUniaxialMaterial } = wasm;
export { RectPatch, StraightLayer, CircPatch, FiberSection, ZeroLengthSection, DispBeamColumn2D, ForceBeamColumn2D, TwoNodeLink };
`,
);

writeFileSync(
  path.join(dist, "fea.js"),
  `// SPDX-License-Identifier: MIT OR Apache-2.0
// browser entry (M1/M2; M5: 修复默认导入 init 与导出 function init 重名 — 默认导入改名 __wasmInit)
import __wasmInit, * as wasm from "./wasm-web/feajs_wasm.js";
${fixShim}
${webSinkShim}
const __initWasm = __wasmInit;
export async function init(...args) {
  const out = await __initWasm(...args);
  __registerFacadeClasses();
  return out;
}
export const Node = Node_;
export const Model = Model_;
export const { Elastic, ElasticIsotropic, ElasticMembranePlateSection, Steel01, Steel02, ElasticPP, Concrete01, Concrete02, Concrete04, BoucWen, Truss, FourNodeQuad, Tri31, SSPquad, Brick, SSPbrick, ShellMITC4, Linear2D, PDelta2D, ElasticBeamColumn2D, CorotationalBeam2D, Linear3D, ElasticBeamColumn3D, Legendre, Lobatto, LinearSeries, ConstantSeries, Path, Trig, LoadControl, DisplacementControl, ArcLength, MinUnbalDispNorm, Newmark, HHT, TRBDF2, GeneralizedAlpha, ExplicitDifference, Linear, NewtonRaphson, ModifiedNewton, NewtonLineSearch, Broyden, BFGS, KrylovNewton, Recorder, EnvelopeRecorder, PlainPattern, Analysis, ElementRef, version, registerUniaxialMaterial } = wasm;
export { RectPatch, StraightLayer, CircPatch, FiberSection, ZeroLengthSection, DispBeamColumn2D, ForceBeamColumn2D, TwoNodeLink };
`,
);

writeFileSync(
  path.join(dist, "index.d.ts"),
  `// SPDX-License-Identifier: MIT OR Apache-2.0
/** 浏览器入口：加载并初始化 wasm；node 入口为异步 no-op（同构脚本统一 await init()）。 */
export declare function init(input?: any): Promise<any>;
export declare function version(): string;
/**
 * 注册 JS class 单轴材料（材料规格 { kind: "<name>", ...参数 } 即可使用）。
 *
 * proto 必须是对象（非 null/数组），包含必需方法（均为函数）：
 * setTrialStrain(strain, rate) · stress() · tangent() · commit() · revert()。
 * 可选方法：getStrain() · initialTangent() · revertToStart() · clone()（缺省按浅拷贝克隆）。
 * 方法以 this = 材料实例 调用；实例由 Object.create(proto) 创建，并浅拷贝材料规格中除 kind
 * 外的自有可枚举属性（保留键 __h / __proto__ 始终跳过；数组/对象为引用共享，需要深拷贝请
 * 实现 clone()）；状态应存于实例自有属性。
 * name 非空且不得与内置材料或已注册名称重名；缺失必需方法 / 非法 proto → FeaError("badArgs")。
 */
export declare function registerUniaxialMaterial(name: string, proto: Record<string, any>): void;
/**
 * 运行时加载 fea.js WASM 插件（ABI v1；自包含 wasm 模块，0 imports）。
 *
 * - source：URL 字符串（fetch + WebAssembly.compileStreaming，流式失败回退
 *   arrayBuffer + compile）、Response、WebAssembly.Module、ArrayBuffer 或
 *   ArrayBufferView（Node 传 fs.readFileSync 的 Buffer）；错误 → FeaError（name="FeaError"）。
 * - opts.manifest / opts.manifestUrl：{ name, abi_version?, kind?: "uniaxial"|"element",
 *   materials?: [{ name, kind? }], elements?: [{ name, kind?, nnodes?, ndm?, ndf? }] }；
 *   也可用 opts.name / opts.kind 直接指定。
 * - uniaxial：校验 feajs_abi_version() === 1（否则 FeaError("abiMismatch")）、读取
 *   feajs_material_name_ptr/len 与 manifest 名一致（不一致 → abiMismatch），构造共享原型
 *   并调用 registerUniaxialMaterial(name, proto)；返回 { name, kind: "uniaxial",
 *   materials: [name], abiVersion: 1 }。之后模型材料规格 { kind: "<name>" } 可用。
 *   内部句柄（feajs_create / feajs_clone）保存在实例的 Symbol 属性中（规格 { __h: ... } 无效），
 *   不自动 feajs_destroy（实例生命周期内保留，页面卸载回收）。
 * - element：校验 feajs_elem_nnodes/ndm/ndf 为 2/2/2 并注册插件单元；
 *   m.addElement({ kind: "<name>", nodes: [Node, Node], ka, kt }) 可用。返回
 *   { name, kind: "element", elements: [name], abiVersion: 1 }。
 * - 幂等/缓存：按 kind + name + source 标识缓存 Promise（URL 用 url 字符串；bytes 用
 *   长度 + FNV-1a 内容哈希；Response/Module 不缓存）。同进程重复调用同一 source/name 返回
 *   同一 info（不重复实例化/注册）；同名已注册（内置/JS/插件，首次注册为准）也直接返回 info
 *   而不抛错。不同 name 用同一 wasm（导出名不匹配）仍抛 FeaError("abiMismatch")。
 */
export declare function loadWasmPlugin(
  source: string | URL | Response | WebAssembly.Module | ArrayBuffer | ArrayBufferView,
  opts?: {
    manifest?: WasmPluginManifest;
    manifestUrl?: string;
    name?: string;
    kind?: "uniaxial" | "element";
  },
): Promise<WasmPluginInfo>;
export interface WasmPluginManifest {
  name?: string;
  version?: string;
  abi_version?: number;
  kind?: "uniaxial" | "element";
  materials?: Array<{ name?: string; kind?: "uniaxial" }>;
  elements?: Array<{ name?: string; kind?: "element"; nnodes?: number; ndm?: number; ndf?: number }>;
  [key: string]: any;
}
export type WasmPluginInfo =
  | { name: string; kind: "uniaxial"; materials: string[]; abiVersion: number; elements?: undefined }
  | { name: string; kind: "element"; elements: string[]; abiVersion: number; materials?: undefined };
/** 已通过 loadWasmPlugin 注册的自定义单元规格（kind = 插件单元名，如 "Truss2"）。 */
export interface PluginElement {
  kind: string;
  nodes: Node[];
  [key: string]: any;
}
/** 约束方法选项（M7-15）：omitted/null/{} → transformation；penalty 时 alpha 缺省 1e8（须有限 > 0）。 */
export interface ConstraintOptions {
  method?: "transformation" | "penalty";
  alpha?: number;
}
export declare class Model {
  constructor(opts: { ndm: number; ndf: number });
  addNode(tag: number, ...coords: number[]): Node;
  addElement(el: Truss | ElasticBeamColumn2D | CorotationalBeam2D | ElasticBeamColumn3D | ZeroLengthSection | TwoNodeLink | DispBeamColumn2D | ForceBeamColumn2D | FourNodeQuad | Tri31 | SSPquad | Brick | SSPbrick | ShellMITC4 | PluginElement): ElementRef;
  /** 便捷方法（M7-14）：等价 m.addElement(new CorotationalBeam2D({ i, j, A, E, I, rho?, consistent? }))。 */
  addCorotBeam2d(i: Node, j: Node, A: number, E: number, I: number, rho?: number, consistent?: boolean): ElementRef;
  addShellMITC4(el: ShellMITC4): ElementRef;
  rigidDiaphragm(opts: { direction: 1 | 2 | 3 | "x" | "y" | "z"; master: Node; nodes: Node[] }): void;
  /** 等自由度约束（M7-09 / M7-15）：从节点 slave 的 dofs（1-based 整数数组，非空、每项 1..=ndf）与主节点 master 的同号 dof 相等。opts 可选：{ method?: "transformation" | "penalty", alpha?: number }（省略/null/{} → transformation；penalty 时 alpha 缺省 1e8，须有限 > 0；未知键/非法 method/transform 带 alpha → FeaError("badArgs")；alpha 为 NaN/±Infinity → FeaError("nonFinite")）。变换法：静力 LoadControl 全算法 / MinUnbalDispNorm；罚函数法：静力全部路径（LoadControl / DisplacementControl / ArcLength / MinUnbalDispNorm），与 transformation 或 rigidDiaphragm 不可混用（FeaError("badArgs")）；存在约束时时程 / eigen / modalDamping / responseSpectrum → FeaError("unimplemented")。错误：缺失/非 Node 句柄/非数组/空/非整数/越界 → FeaError("badArgs")；dofs 为 NaN/±Infinity → FeaError("nonFinite")；节点不存在/自约束/重复 dof/同一从 dof 重复约束 → FeaError("badArgs")。 */
  equalDOF(master: Node, slave: Node, dofs: number[]): void;
  equalDOF(master: Node, slave: Node, dofs: number[], opts?: ConstraintOptions): void;
  /** 刚性连接约束（M7-09 / M7-15）："bar" = 从节点全部平动 dof 等于主节点（转动不约束）；"beam" = 从节点全部 dof 按主节点刚体运动学（2D ndm=2/ndf=3：ux_s = ux_m − Δy·rz_m、uy_s = uy_m + Δx·rz_m、rz_s = rz_m；3D ndm=3/ndf=6：u_s = u_m + θ_m × Δx、θ_s = θ_m；ndf=2 等无转动组合 → FeaError("badArgs")）。opts 同 equalDOF（method/alpha；两者支持范围与混用限制相同）。未知 type/缺失参数/非 Node 句柄/多余实参（>4 个）→ FeaError("badArgs")。 */
  rigidLink(type: "bar" | "beam", master: Node, slave: Node): void;
  rigidLink(type: "bar" | "beam", master: Node, slave: Node, opts?: ConstraintOptions): void;
  /** 规定节点位移时程（M7-10）：静力 LoadControl 每步末 t_new 把 node 的 dof（1-based 整数 1..=ndf）位移置为 series.factor_at(t_new)（支座沉降 / 规定位移；固定与未固定 dof 均可，t=0 初始值 series(0)）。支持 LoadControl 全部算法（Linear / NewtonRaphson / ModifiedNewton / NewtonLineSearch / Broyden / BFGS / KrylovNewton）。与 rigidDiaphragm/equalDOF/rigidLink 约束互斥（模型有约束 → FeaError("unimplemented")）；DisplacementControl / ArcLength / MinUnbalDispNorm / 时程 / eigen / modalDamping / responseSpectrum → FeaError("unimplemented")。未知键/缺项/非法 dof/非法 series → FeaError("badArgs")；dof 为 NaN/±Infinity → FeaError("nonFinite")；重复 (node, dof) 或被约束 dof → FeaError("badArgs")。 */
  imposedMotion(opts: { node: Node; dof: number; series: LinearSeries | ConstantSeries | Path | Trig }): void;
  plainPattern(series?: LinearSeries | ConstantSeries | Path | Trig): PlainPattern;
  analysis(kind: "static", opts?: { solver?: SolverName; integrator?: LoadControl | DisplacementControl | ArcLength | MinUnbalDispNorm; algorithm?: Linear | NewtonRaphson | ModifiedNewton | NewtonLineSearch | Broyden | BFGS | KrylovNewton }): Analysis;
  analysis(kind: "transient", opts: { dt: number; solver?: SolverName; integrator?: Newmark | HHT | TRBDF2 | GeneralizedAlpha | ExplicitDifference; algorithm?: Linear | NewtonRaphson | ModifiedNewton }): Analysis;
  rayleigh(opts: { alphaM?: number; betaK?: number; betaKinit?: number; betaKcomm?: number }): void;
  /** 模态阻尼（M7-08）：C = M Φ diag(2 ζ_i ω_i) Φᵀ M（Φ/ω 取自调用时刻切线 K 与质量 M 的 M-归一振型，不自动更新）。与 rayleigh 互斥（后设置者生效）；仅 Newmark/HHT/TRBDF2/GeneralizedAlpha；ExplicitDifference → FeaError("badArgs")；启用期间 toJSON()/saveBinary() → FeaError("unimplemented")。 */
  modalDamping(opts: { ratios: [number, number][] }): void;
  /** 清除模态阻尼（回到默认无阻尼；快照恢复可用）。 */
  clearModalDamping(): void;
  /** 特征值 / 模态分析：自由 dof 上 K φ = λ M φ（当前切线刚度 K + 节点/单元质量 M；不修改模型状态）。 */
  eigen(numModes?: number | { numModes?: number }): EigenResult;
  /** 反应谱分析（基于 eigen 模态 + 设计反应谱 Sa(T) 分段线性插值 + SRSS/CQC 组合；不修改模型状态）。 */
  responseSpectrum(opts: ResponseSpectrumOptions): ResponseSpectrumResult;
  uniformExcitation(opts: { direction: number | "ux" | "uy" | "uz"; series: LinearSeries | ConstantSeries | Path | Trig }): void;
  loadConst(opts?: { time?: number }): void;
  setTime(t: number): void;
  massMatrix(): MatrixCOO;
  massMatrix(opts: { binary: true }): ArrayBuffer;
  massMatrix(opts: { binary?: false }): MatrixCOO;
  massMatrix(opts?: { binary?: boolean }): MatrixCOO | ArrayBuffer;
  /** 记录器（M7-16 Node 入口支持 sink 落盘：创建时覆盖写初文件，每次 Analysis.run() 成功后同步覆盖写完整当前内容 == toCSV()；sink 不进入快照；浏览器入口含 sink → FeaError("badArgs")）。 */
  recorder(opts: RecorderOptions): Recorder;
  /** 包络记录器（不支持 sink：EnvelopeRecorder 无 CSV/text 导出，传 sink → FeaError("badArgs")）。 */
  envelopeRecorder(opts: EnvelopeRecorderOptions): EnvelopeRecorder;
  reactions(): Float64Array;
  systemMatrix(): MatrixCOO;
  systemMatrix(opts: { binary: true }): ArrayBuffer;
  systemMatrix(opts: { binary?: false }): MatrixCOO;
  systemMatrix(opts?: { binary?: boolean }): MatrixCOO | ArrayBuffer;
  /** 模型 JSON（version 1）：保留 imposedMotions/equalDofs/rigidLinks 与 recorders/envelopes 规格与历史；uniformExcitation 非空与自定义/插件对象 → FeaError("unimplemented")。 */
  toJSON(): string;
  static fromJSON(json: string | object): Model;
  saveBinary(): Uint8Array;
  static loadBinary(bytes: Uint8Array | ArrayBuffer | ArrayBufferView): Model;
  node(tag: number): Node;
  element(tag: number): ElementRef;
}
export type SolverName = "bandGeneral" | "bandSPD" | "fullGeneral" | "profileSPD" | "sparseGeneral" | "sparseSYM" | "diagonal";
export declare class Node {
  readonly tag: number;
  fix(...dofs: Array<string | number>): void;
  isFixed(dof: string | number): boolean;
  disp(): Float64Array;
  vel(): Float64Array;
  accel(): Float64Array;
  mass(opts: { ux?: number; uy?: number; uz?: number; rx?: number; ry?: number; rz?: number }): void;
  coords(): Float64Array;
}
export declare class Elastic {
  constructor(opts: { E: number });
  readonly E: number;
  readonly kind: "Elastic";
}
export declare class ElasticIsotropic {
  constructor(opts: { E: number; nu: number });
  readonly E: number;
  readonly nu: number;
  readonly kind: "ElasticIsotropic";
}
export declare class ElasticMembranePlateSection {
  constructor(opts: { E: number; nu: number; h: number });
  readonly E: number;
  readonly nu: number;
  readonly h: number;
  readonly kind: "ElasticMembranePlateSection";
}
export declare class ShellMITC4 {
  constructor(opts: { nodes: Node[]; section: ElasticMembranePlateSection });
  readonly kind: "ShellMITC4";
}
export declare class Steel01 {
  constructor(opts: { Fy: number; E: number; b: number });
  readonly Fy: number;
  readonly E: number;
  readonly b: number;
  readonly kind: "Steel01";
}
export declare class Steel02 {
  constructor(opts: { Fy: number; E: number; b: number; R0?: number; cR1?: number; cR2?: number });
  readonly Fy: number;
  readonly E: number;
  readonly b: number;
  readonly R0: number;
  readonly cR1: number;
  readonly cR2: number;
  readonly kind: "Steel02";
}
export declare class ElasticPP {
  constructor(opts: { E: number; epsyP: number; epsyN: number; eps0?: number });
  readonly E: number;
  readonly epsyP: number;
  readonly epsyN: number;
  readonly eps0: number;
  readonly kind: "ElasticPP";
}
export declare class Concrete01 {
  constructor(opts: { fpc: number; epsc0: number; fpcu: number; epsU: number });
  readonly fpc: number;
  readonly epsc0: number;
  readonly fpcu: number;
  readonly epsU: number;
  readonly kind: "Concrete01";
}
export declare class Concrete02 {
  constructor(opts: { fpc: number; epsc0: number; fpcu: number; epsU: number; lambda?: number; ft?: number; Ets?: number });
  readonly fpc: number;
  readonly epsc0: number;
  readonly fpcu: number;
  readonly epsU: number;
  readonly lambda: number;
  readonly ft: number;
  readonly Ets: number;
  readonly kind: "Concrete02";
}
export declare class Concrete04 {
  constructor(opts: { fpc: number; epsc0: number; epscu: number; Ec0: number; ft?: number; etu?: number; beta?: number });
  readonly fpc: number;
  readonly epsc0: number;
  readonly epscu: number;
  readonly Ec0: number;
  readonly ft: number;
  readonly etu: number;
  readonly beta: number;
  readonly kind: "Concrete04";
}
export declare class BoucWen {
  constructor(opts: { alpha: number; ko: number; n: number; gamma: number; beta: number; Ao: number; deltaA: number; deltaNu: number; deltaEta: number });
  readonly alpha: number;
  readonly ko: number;
  readonly n: number;
  readonly gamma: number;
  readonly beta: number;
  readonly Ao: number;
  readonly deltaA: number;
  readonly deltaNu: number;
  readonly deltaEta: number;
  readonly kind: "BoucWen";
}
/** 自定义 JS 单轴材料规格（registerUniaxialMaterial 注册的 kind + 数值/其它参数）。 */
export interface CustomUniaxialMaterial {
  kind: string;
  [key: string]: any;
}
/** 可传给 Truss / RectPatch / StraightLayer / CircPatch 的单轴材料规格。 */
export type UniaxialMaterialSpec = Elastic | Steel01 | Steel02 | ElasticPP | Concrete01 | Concrete02 | Concrete04 | BoucWen | CustomUniaxialMaterial;
export declare class RectPatch {
  constructor(opts: { yI: number; zI: number; yJ: number; zJ: number; ny: number; nz: number; material: UniaxialMaterialSpec });
  readonly kind: "RectPatch";
}
export declare class StraightLayer {
  constructor(opts: { n: number; area: number; y: number | number[]; z: number | number[]; material: UniaxialMaterialSpec });
  readonly kind: "StraightLayer";
}
export declare class CircPatch {
  constructor(opts: { nCirc: number; nRad: number; yCenter: number; zCenter: number; intRad: number; extRad: number; material: UniaxialMaterialSpec });
  readonly kind: "CircPatch";
}
export declare class FiberSection {
  constructor(opts: { patches?: Array<RectPatch | CircPatch>; layers?: StraightLayer[] });
  readonly kind: "FiberSection";
}
export declare class ZeroLengthSection {
  constructor(opts: { i: Node; j: Node; section: FiberSection });
  readonly kind: "ZeroLengthSection";
}
export declare class TwoNodeLink {
  constructor(opts: { i: Node; j: Node; materials: Array<UniaxialMaterialSpec | null>; orientation?: number[] | Float64Array; vecxz?: number[] | Float64Array });
  readonly kind: "TwoNodeLink";
}
export declare class Legendre {
  constructor(opts?: { points?: number });
  readonly points: number;
  readonly kind: "Legendre";
}
export declare class Lobatto {
  constructor(opts?: { points?: number });
  readonly points: number;
  readonly kind: "Lobatto";
}
export declare class DispBeamColumn2D {
  constructor(opts: { i: Node; j: Node; section: FiberSection; integration?: Legendre | Lobatto; transform?: Linear2D | PDelta2D; rho?: number; consistent?: boolean });
  readonly kind: "DispBeamColumn2D";
}
export declare class ForceBeamColumn2D {
  constructor(opts: { i: Node; j: Node; section: FiberSection; integration?: Legendre | Lobatto; transform?: Linear2D | PDelta2D; rho?: number; consistent?: boolean });
  readonly kind: "ForceBeamColumn2D";
}
export declare class PDelta2D {
  constructor();
  readonly kind: "PDelta2D";
}
export declare class Truss {
  constructor(opts: { i: Node; j: Node; A: number; material: UniaxialMaterialSpec; rho?: number; consistent?: boolean });
  readonly rho: number;
  readonly consistent: boolean;
  readonly kind: "Truss";
}
export declare class FourNodeQuad {
  constructor(opts: { nodes: Node[]; material: ElasticIsotropic; thickness?: number; type?: "PlaneStress" | "PlaneStrain" });
  readonly thickness: number;
  readonly kind: "FourNodeQuad";
}
export declare class Tri31 {
  constructor(opts: { nodes: Node[]; material: ElasticIsotropic; thickness?: number; type?: "PlaneStress" | "PlaneStrain" });
  readonly thickness: number;
  readonly kind: "Tri31";
}
export declare class SSPquad {
  constructor(opts: { nodes: Node[]; material: ElasticIsotropic; thickness?: number; type?: "PlaneStress" | "PlaneStrain" });
  readonly thickness: number;
  readonly kind: "SSPquad";
}
export declare class Brick {
  constructor(opts: { nodes: Node[]; material: ElasticIsotropic });
  readonly kind: "Brick";
}
export declare class SSPbrick {
  constructor(opts: { nodes: Node[]; material: ElasticIsotropic });
  readonly kind: "SSPbrick";
}
export declare class Linear2D {
  constructor();
  readonly kind: "Linear2D";
}
export declare class ElasticBeamColumn2D {
  constructor(opts: { i: Node; j: Node; A: number; E: number; I: number; transform?: Linear2D | PDelta2D; rho?: number; consistent?: boolean });
  readonly rho: number;
  readonly consistent: boolean;
  readonly kind: "ElasticBeamColumn2D";
}
/** M7-14 共旋弹性梁单元（2D 有限转动几何非线性；初始构型直梁；L0 固定；质量按初始构型）。 */
export declare class CorotationalBeam2D {
  constructor(opts: { i: Node; j: Node; A: number; E: number; I: number; rho?: number; consistent?: boolean });
  readonly rho: number;
  readonly consistent: boolean;
  readonly kind: "CorotationalBeam2D";
}
export declare class Linear3D {
  constructor(opts?: { vecxz?: number[] | Float64Array });
  readonly vecxz: Float64Array;
  readonly kind: "Linear3D";
}
export declare class ElasticBeamColumn3D {
  constructor(opts: { i: Node; j: Node; A: number; E: number; G: number; J: number; Iy: number; Iz: number; transform?: Linear3D; rho?: number; consistent?: boolean });
  readonly rho: number;
  readonly consistent: boolean;
  readonly kind: "ElasticBeamColumn3D";
}
export declare class LinearSeries {
  constructor(opts?: { factor?: number });
  readonly factor: number;
  readonly kind: "Linear";
}
export declare class ConstantSeries {
  constructor(opts?: { factor?: number });
  readonly factor: number;
  readonly kind: "Constant";
}
export declare class Path {
  constructor(opts: { dt: number; values: number[] | Float64Array; factor?: number; startTime?: number; useLast?: boolean });
  readonly dt: number;
  readonly values: Float64Array;
  readonly factor: number;
  readonly startTime: number;
  readonly useLast: boolean;
  readonly kind: "Path";
}
export declare class Trig {
  constructor(opts: { tStart: number; tEnd: number; period: number; factor?: number; shift?: number; zeroShift?: number });
  readonly tStart: number;
  readonly tEnd: number;
  readonly period: number;
  readonly factor: number;
  readonly shift: number;
  readonly zeroShift: number;
  readonly kind: "Trig";
}
export declare class LoadControl {
  constructor(opts?: { stepSize?: number });
  readonly stepSize: number;
  readonly kind: "LoadControl";
}
export declare class DisplacementControl {
  constructor(opts: { node: Node; dof: string | number; step: number });
  readonly node: number;
  readonly dof: string | number;
  readonly step: number;
  readonly kind: "DisplacementControl";
}
/** 柱面弧长积分器（位移范数 ‖Δu‖₂ = Δs）；static analysis 未给 algorithm 时默认 NewtonRaphson；显式 Linear → badArgs。 */
export declare class ArcLength {
  constructor(opts: { step: number });
  readonly step: number;
  readonly kind: "ArcLength";
}
/** 自适应荷载步积分器；Δλ_next = sign·clamp(|Δλ|·Jd/max(k,1), minLambda, maxLambda)（首步固定 dlambda1，不裁剪）；未给 algorithm 时默认 NewtonRaphson；显式 Linear → badArgs。 */
export declare class MinUnbalDispNorm {
  constructor(opts: { dlambda1: number; Jd?: number; minLambda?: number; maxLambda?: number });
  readonly dlambda1: number;
  readonly Jd: number;
  readonly minLambda: number;
  readonly maxLambda: number;
  readonly kind: "MinUnbalDispNorm";
}
export interface EigenResult {
  numModes: number;
  eigenvalues: number[];
  frequencies: number[];
  periods: number[];
  modeShapes: Float64Array[];
}
export type ResponseSpectrumCombine = "SRSS" | "CQC";
export interface ResponseSpectrumOptions {
  /** 设计反应谱点列 [T (s), Sa (m/s²)]：非空、有限、T >= 0 严格递增、Sa >= 0；分段线性；范围外取端点常值。 */
  spectrum: Array<[number, number]>;
  /** 地震方向：必填，0-based 每节点 dof 索引（ux=0, uy=1, rz=2；< ndf）。 */
  direction: number;
  /** 模态数；缺省/null → min(自由 dof 数, 6)；1..=自由 dof 数。 */
  numModes?: number | null;
  /** 组合方式；缺省/null → "SRSS"。 */
  combine?: ResponseSpectrumCombine | null;
  /** 阻尼比 ζ；缺省/null → 0.05；0 < ζ < 1；CQC 用（SRSS 下校验后忽略）。 */
  damping?: number | null;
}
export interface ResponseSpectrumMode {
  mode: number;
  eigenvalue: number;
  omega: number;
  frequency: number;
  period: number;
  participationFactor: number;
  effectiveModalMass: number;
  massRatio: number;
  spectralAccel: number;
  spectralDisp: number;
  spectralVel: number;
  baseShear: number;
}
export interface ResponseSpectrumCombined {
  /** 全 dof 组合位移（长度 = 节点数 × ndf；节点 tag 升序 × ndf；固定 dof = 0）。 */
  displacements: Float64Array;
  baseShear: number;
  massRatioSum: number;
  combine: ResponseSpectrumCombine;
}
export interface ResponseSpectrumResult {
  numModes: number;
  direction: number;
  combine: ResponseSpectrumCombine;
  damping: number;
  totalMass: number;
  modes: ResponseSpectrumMode[];
  combined: ResponseSpectrumCombined;
  /** 模态相关系数矩阵 ρ（CQC 为 Der Kiureghian 公式；SRSS 为单位阵）。 */
  modeCorrelation: number[][];
}
export declare class Newmark {
  constructor(opts?: { gamma?: number; beta?: number });
  readonly gamma: number;
  readonly beta: number;
  readonly kind: "Newmark";
}
export declare class HHT {
  constructor(opts?: { alpha?: number });
  readonly alpha: number;
  readonly kind: "HHT";
}
export declare class TRBDF2 {
  constructor();
  readonly kind: "TRBDF2";
}
/** 广义-α 时程积分器（Chung–Hulbert）：默认 rhoInf=1（alphaM=alphaF=0.5, gamma=0.5, beta=0.25）；rhoInf∈[0,1] 或成对 alphaM∈[-1,0.5]、alphaF∈[0,0.5]（alphaM≤alphaF）；显式 gamma/beta 须满足稳定性条件；null/undefined 取默认。 */
export declare class GeneralizedAlpha {
  constructor(opts?: { rhoInf?: number; alphaM?: number; alphaF?: number; gamma?: number; beta?: number } | null);
  readonly rhoInf: number;
  readonly alphaM: number;
  readonly alphaF: number;
  readonly gamma: number;
  readonly beta: number;
  readonly kind: "GeneralizedAlpha";
}
/** 中心差分显式时程积分器：要求对角/集中质量（非对角质量 → badArgs；自由 dof 质量 > 0）、仅 alphaM 质量比例阻尼（betaK* → badArgs）；条件稳定 dt < 2/ω_max；外载取 P(t_n)；iterations=[1]、norms=[0]。 */
export declare class ExplicitDifference {
  constructor(opts?: Record<string, never> | null);
  readonly kind: "ExplicitDifference";
}
export declare class Linear {
  constructor();
  readonly kind: "Linear";
}
export declare class NewtonRaphson {
  constructor(opts?: { tol?: number; maxIter?: number });
  readonly tol: number;
  readonly maxIter: number;
  readonly kind: "NewtonRaphson";
}
export declare class ModifiedNewton {
  constructor(opts?: { tol?: number; maxIter?: number });
  readonly tol: number;
  readonly maxIter: number;
  readonly kind: "ModifiedNewton";
}
/** M7-04 Newton + Armijo 回溯线搜索（默认 tol=1e-10, maxIter=30, eta=0.5, minAlpha=1e-4；未知键忽略）。 */
export declare class NewtonLineSearch {
  constructor(opts?: { tol?: number; maxIter?: number; eta?: number; minAlpha?: number });
  readonly tol: number;
  readonly maxIter: number;
  readonly eta: number;
  readonly minAlpha: number;
  readonly kind: "NewtonLineSearch";
}
/** M7-04 good Broyden 逆 Jacobian 更新（默认 tol=1e-10, maxIter=30；未知键忽略）。 */
export declare class Broyden {
  constructor(opts?: { tol?: number; maxIter?: number });
  readonly tol: number;
  readonly maxIter: number;
  readonly kind: "Broyden";
}
/** M7-04 BFGS 逆 Hessian 更新（默认 tol=1e-10, maxIter=30；未知键忽略）。 */
export declare class BFGS {
  constructor(opts?: { tol?: number; maxIter?: number });
  readonly tol: number;
  readonly maxIter: number;
  readonly kind: "BFGS";
}
/** M7-04 Newton + Anderson/Krylov(m) 加速（默认 tol=1e-10, maxIter=30, maxDim=4；maxDim ∈ [1,8]；未知键忽略）。 */
export declare class KrylovNewton {
  constructor(opts?: { tol?: number; maxIter?: number; maxDim?: number });
  readonly tol: number;
  readonly maxIter: number;
  readonly maxDim: number;
  readonly kind: "KrylovNewton";
}
export declare class PlainPattern {
  nodalLoad(node: Node, opts: { fx?: number; fy?: number; fz?: number; mx?: number; my?: number; mz?: number }): void;
  eleLoad(el: ElementRef, opts: { type: "bodyForce"; values: number[] | Float64Array } | { type: "surfaceLoad"; edge?: number; face?: number; values: number[] | Float64Array }): void;
}
export declare class Analysis {
  run(steps: number): { ok: true; steps: number; iterations: number[]; norms: number[]; time: number };
  iterations(): number[];
  testNorms(): number[];
  readonly time: number;
}
export interface MatrixCOO {
  n: number;
  values: Float64Array;
  rowIndices: Uint32Array;
  colIndices: Uint32Array;
}
/** 单元记录字段（M7-07）：对应 ElementRef 的查询方法；不支持字段 / component 越界 → FeaError("badArgs")。 */
export type ElementField =
  | "axialForce"
  | "basicForce"
  | "basicDeformation"
  | "sectionForce"
  | "sectionDeformation"
  | "stress"
  | "strain";
/** recorder 文件 sink（M7-16，仅 Node 入口 dist/index.js；浏览器入口 dist/fea.js 对含 sink 的选项抛 FeaError("badArgs")）：字符串 = { path, format: "csv" }；path 非空字符串；format 缺省 "csv"，可选 "text"（本库 Recorder 仅导出 toCSV()，无独立 toText()，两者写入同一文本导出）。 */
export type RecorderSink = string | { path: string; format?: "csv" | "text" };
/** 标量/单元 recorder 基础选项（M3-04 / M3-06 / M7-07 / M7-12）：recorder 与 envelopeRecorder 共用；every = 采样间隔（正整数，默认 1；可选字段 null/undefined 视同缺省）。 */
export type RecorderBaseOptions =
  | { node: Node; dof: string | number; response?: "disp" | "vel" | "accel" | "reaction"; every?: number }
  | { element: ElementRef; field: ElementField; component?: number; every?: number };
/** m.recorder / m.envelopeRecorder 基础选项（M3-04 / M3-06 / M7-07 / M7-12 / M7-13）：节点标量响应、多节点向量响应（nodes × dofs，仅 recorder；envelopeRecorder 不支持）或单元字段分量；every = 采样间隔（正整数，默认 1；可选字段 null/undefined 视同缺省）。 */
export type RecorderOptionsBase =
  | { node: Node; dof: string | number; response?: "disp" | "vel" | "accel" | "reaction"; every?: number }
  | { nodes: Node[]; dofs: Array<string | number>; response?: "disp" | "vel" | "accel" | "reaction"; every?: number }
  | { element: ElementRef; field: ElementField; component?: number; every?: number };
/** m.recorder 选项（含 M7-16 文件 sink；sink 仅 Node 入口，浏览器入口含 sink → FeaError("badArgs")；sink 不进入 toJSON()/saveBinary() 快照）。 */
export type RecorderOptions = RecorderOptionsBase & { sink?: RecorderSink };
/** m.envelopeRecorder 选项（M7-16 审查修订）：不支持向量 recorder（nodes/dofs）与文件 sink（运行时均 → FeaError("badArgs")），故类型上排除。 */
export type EnvelopeRecorderOptions = RecorderBaseOptions;
export declare class Recorder {
  values(): Float64Array;
  times(): Float64Array;
  toCSV(): string;
  clear(): void;
  /** 手动把当前完整内容（toCSV()）覆盖写回 sink 文件（仅 Node 入口提供；浏览器入口为 undefined；无 sink 时 no-op；写失败抛原始 Node 错误）。 */
  flushSink?(): void;
  readonly length: number;
  readonly width: number;
  readonly every: number;
  readonly stepsSinceRecord: number;
}
export declare class EnvelopeRecorder {
  max(): number;
  min(): number;
  maxTime(): number;
  minTime(): number;
  absMax(): number;
  absMaxTime(): number;
  clear(): void;
  readonly length: number;
  readonly every: number;
  readonly stepsSinceRecord: number;
}
export declare class ElementRef {
  readonly tag: number;
  axialForce(): number;
  force(): Float64Array;
  basicForce(): Float64Array;
  basicDeformation(): Float64Array;
  sectionForce(): Float64Array;
  sectionDeformation(): Float64Array;
  stress(): Float64Array;
  strain(): Float64Array;
}
`,
);

console.log("fea.js dist built:", dist);
