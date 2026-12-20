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
// facade: m.addElement(spec) → 按 spec.kind 分派到 wasm addTruss / addBeam2D / addZeroLengthSection
const __addTruss = Model_.prototype.addTruss;
const __addBeam2D = Model_.prototype.addBeam2D;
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
Model_.prototype.addElement = function (el) {
  const kind = el && el.kind;
  if (kind === "Truss") return __addTruss.call(this, el);
  if (kind === "ElasticBeamColumn2D") return __addBeam2D.call(this, el);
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
// facade: M4-03 向 wasm 登记 JS 类构造器（句柄 instanceof 校验；node 入口立即登记、web 入口在 init() 后登记）
const __registerFacadeClasses = () => {
  wasm.__feajsRegisterClass("Node", wasm.Node);
  wasm.__feajsRegisterClass("ElasticMembranePlateSection", wasm.ElasticMembranePlateSection);
};
`;

writeFileSync(
  path.join(dist, "index.js"),
  `// SPDX-License-Identifier: MIT OR Apache-2.0
// node entry (M1/M2; M5: init() 同构 no-op — 浏览器入口加载 wasm，node 入口无需异步初始化)
import * as wasm from "./wasm-node/feajs_wasm.js";
${fixShim}
__registerFacadeClasses();
export const init = async () => {};
export const Node = Node_;
export const Model = Model_;
export const { Elastic, ElasticIsotropic, ElasticMembranePlateSection, Steel01, Steel02, ElasticPP, Concrete01, Concrete02, Truss, FourNodeQuad, Tri31, SSPquad, Brick, SSPbrick, ShellMITC4, Linear2D, PDelta2D, ElasticBeamColumn2D, Linear3D, ElasticBeamColumn3D, Legendre, Lobatto, LinearSeries, ConstantSeries, Path, Trig, LoadControl, DisplacementControl, Newmark, HHT, TRBDF2, Linear, NewtonRaphson, ModifiedNewton, Recorder, EnvelopeRecorder, PlainPattern, Analysis, ElementRef, version, registerUniaxialMaterial } = wasm;
export { RectPatch, StraightLayer, CircPatch, FiberSection, ZeroLengthSection, DispBeamColumn2D, ForceBeamColumn2D };
`,
);

writeFileSync(
  path.join(dist, "fea.js"),
  `// SPDX-License-Identifier: MIT OR Apache-2.0
// browser entry (M1/M2; M5: 修复默认导入 init 与导出 function init 重名 — 默认导入改名 __wasmInit)
import __wasmInit, * as wasm from "./wasm-web/feajs_wasm.js";
${fixShim}
const __initWasm = __wasmInit;
export async function init(...args) {
  const out = await __initWasm(...args);
  __registerFacadeClasses();
  return out;
}
export const Node = Node_;
export const Model = Model_;
export const { Elastic, ElasticIsotropic, ElasticMembranePlateSection, Steel01, Steel02, ElasticPP, Concrete01, Concrete02, Truss, FourNodeQuad, Tri31, SSPquad, Brick, SSPbrick, ShellMITC4, Linear2D, PDelta2D, ElasticBeamColumn2D, Linear3D, ElasticBeamColumn3D, Legendre, Lobatto, LinearSeries, ConstantSeries, Path, Trig, LoadControl, DisplacementControl, Newmark, HHT, TRBDF2, Linear, NewtonRaphson, ModifiedNewton, Recorder, EnvelopeRecorder, PlainPattern, Analysis, ElementRef, version, registerUniaxialMaterial } = wasm;
export { RectPatch, StraightLayer, CircPatch, FiberSection, ZeroLengthSection, DispBeamColumn2D, ForceBeamColumn2D };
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
 * 外的自有可枚举属性（数组/对象为引用共享，需要深拷贝请实现 clone()）；状态应存于实例自有属性。
 * name 非空且不得与内置材料或已注册名称重名；缺失必需方法 / 非法 proto → FeaError("badArgs")。
 */
export declare function registerUniaxialMaterial(name: string, proto: Record<string, any>): void;
export declare class Model {
  constructor(opts: { ndm: number; ndf: number });
  addNode(tag: number, ...coords: number[]): Node;
  addElement(el: Truss | ElasticBeamColumn2D | ElasticBeamColumn3D | ZeroLengthSection | DispBeamColumn2D | ForceBeamColumn2D | FourNodeQuad | Tri31 | SSPquad | Brick | SSPbrick | ShellMITC4): ElementRef;
  addShellMITC4(el: ShellMITC4): ElementRef;
  rigidDiaphragm(opts: { direction: 1 | 2 | 3 | "x" | "y" | "z"; master: Node; nodes: Node[] }): void;
  plainPattern(series?: LinearSeries | ConstantSeries | Path | Trig): PlainPattern;
  analysis(kind: "static", opts?: { solver?: SolverName; integrator?: LoadControl | DisplacementControl; algorithm?: Linear | NewtonRaphson | ModifiedNewton }): Analysis;
  analysis(kind: "transient", opts: { dt: number; solver?: SolverName; integrator?: Newmark | HHT | TRBDF2; algorithm?: Linear | NewtonRaphson | ModifiedNewton }): Analysis;
  rayleigh(opts: { alphaM?: number; betaK?: number; betaKinit?: number; betaKcomm?: number }): void;
  uniformExcitation(opts: { direction: number | "ux" | "uy" | "uz"; series: LinearSeries | ConstantSeries | Path | Trig }): void;
  loadConst(opts?: { time?: number }): void;
  setTime(t: number): void;
  massMatrix(): MatrixCOO;
  massMatrix(opts: { binary: true }): ArrayBuffer;
  massMatrix(opts: { binary?: false }): MatrixCOO;
  massMatrix(opts?: { binary?: boolean }): MatrixCOO | ArrayBuffer;
  recorder(opts: { node: Node; dof: string | number; response?: "disp" | "vel" | "accel" | "reaction" } | { element: ElementRef; field: "axialForce" }): Recorder;
  envelopeRecorder(opts: { node: Node; dof: string | number; response?: "disp" | "vel" | "accel" | "reaction" } | { element: ElementRef; field: "axialForce" }): EnvelopeRecorder;
  reactions(): Float64Array;
  systemMatrix(): MatrixCOO;
  systemMatrix(opts: { binary: true }): ArrayBuffer;
  systemMatrix(opts: { binary?: false }): MatrixCOO;
  systemMatrix(opts?: { binary?: boolean }): MatrixCOO | ArrayBuffer;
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
/** 自定义 JS 单轴材料规格（registerUniaxialMaterial 注册的 kind + 数值/其它参数）。 */
export interface CustomUniaxialMaterial {
  kind: string;
  [key: string]: any;
}
/** 可传给 Truss / RectPatch / StraightLayer / CircPatch 的单轴材料规格。 */
export type UniaxialMaterialSpec = Elastic | Steel01 | Steel02 | ElasticPP | Concrete01 | Concrete02 | CustomUniaxialMaterial;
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
export declare class Recorder {
  values(): Float64Array;
  times(): Float64Array;
  toCSV(): string;
  clear(): void;
  readonly length: number;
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
