# API · `Model` and `Node`

## `Model`

```js
const m = new Model({ ndm: 2, ndf: 2 });
```

| Option | Type | Description |
|---|---|---|
| `ndm` | `number` | Spatial dimension (1–3, integer) |
| `ndf` | `number` | Number of DOFs per node (1–6, integer) |

Each `Model` is independent (no global singleton): multiple models do not affect one another.

### Methods

| Method | Returns | Description / errors |
|---|---|---|
| `addNode(tag, ...coords)` | `Node` | The number of `coords` must equal `ndm`. Duplicate tag → `badArgs`; coordinate `NaN`/`Inf` → `nonFinite` |
| `addElement(spec)` | `ElementRef` | `spec` may be `new Truss({...})` / `new ElasticBeamColumn2D({...})` / `new ElasticBeamColumn3D({...})` / `new ZeroLengthSection({...})` / `new DispBeamColumn2D({...})` / `new ForceBeamColumn2D({...})` / `new FourNodeQuad({...})` / `new Tri31({...})` / `new SSPquad({...})` / `new Brick({...})` / `new SSPbrick({...})` / `new ShellMITC4({...})` (dispatched by `spec.kind`; unknown kind → `badArgs`); element tags are assigned automatically (1,2,3…); referenced nodes must already exist (`notFound`) |
| `addShellMITC4(spec)` | `ElementRef` | Equivalent to `addElement(new ShellMITC4({ nodes, section }))`; the model must be `ndm=3, ndf=6` |
| `rigidDiaphragm({ direction, master, nodes })` | `void` | Rigid diaphragm master-slave constraint (**static only**): `direction` = plane normal axis `1\|2\|3` or `"x"\|"y"\|"z"` (1=yz, 2=xz, 3=xy plane); `master` a real `Node`; `nodes` a non-empty array of slave `Node`s; validates `ndm=3, ndf=6`, same plane (tolerance `1e-9·max(1,scale)`, otherwise `badArgs` with `plane` in the message), no duplicates / must not contain master; `transient` and `DisplacementControl` return `unimplemented` (see [Analysis](/en/guide/analysis)) |
| `equalDOF(master, slave, dofs, opts?)` | `void` | Equal-DOF constraint (**static only**): the slave node `slave`'s `dofs` (**1-based** integer array, non-empty, each entry `1..=ndf`, no duplicates) are set equal to the same-numbered DOFs of the master node `master` (`u_s[d] = u_m[d]`). `master`/`slave` must be real `Node` handles with `master != slave`; the nodes must exist. Errors: missing / non-Node handle / non-array / empty / non-number / string / non-integer / out of range → `badArgs`; `NaN`/`±Infinity` → `nonFinite`; nonexistent node / self-constraint / duplicate DOF / the same slave DOF constrained twice (including conflicts with `rigidLink` or a diaphragm slave DOF) → `badArgs`. Master-slave chains are allowed; cycles give `badArgs` at solve time; a fixed master DOF → the slave DOF is constrained to 0; an already fixed slave DOF → `badArgs` at solve time. Supported for static `LoadControl` (`Linear` / `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`) and `MinUnbalDispNorm`; `DisplacementControl` / `ArcLength` / time-history (including `run(0)`) / `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented` (same as `rigidDiaphragm`). Snapshots preserve `equalDofs`. **Optional penalty method**: 4th argument `opts = { method?: "transformation" \| "penalty", alpha?: number }` (omitted/`undefined`/`null`/`{}` → transformation method; `method:"penalty"` defaults to `alpha = 1e8`, which must be finite and `> 0`; `<=0`/string/boolean/object/array → `badArgs`, `NaN`/`±Infinity` → `nonFinite`; unknown keys/array/non-object/unknown method/`alpha` with the transformation method → `badArgs`; failure leaves state unchanged); `g = bᵀu`, `f = α g b`, `K = α b bᵀ`; cannot be mixed with transformation-method constraints or `rigidDiaphragm` (`badArgs`); for a pure-penalty model, static `LoadControl` with all 7 algorithms / `MinUnbalDispNorm` / `DisplacementControl` / `ArcLength` are supported, while time-history / `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`; `reactions()` includes penalty forces; penalty snapshot entries carry extra `method`/`alpha` (transformation entries are unchanged) |
| `rigidLink(type, master, slave, opts?)` | `void` | Rigid link constraint (**static only**): `type = "bar"` (rigid bar: slave translational DOFs `ux,uy` / `ux,uy,uz` (3D, `ndf=6`) equal the master's; rotations are not constrained) or `"beam"` (rigid beam: all slave DOFs follow the master's small-rotation rigid-body kinematics: 2D `ux_s = ux_m − (y_s−y_m)·rz_m`, `uy_s = uy_m + (x_s−x_m)·rz_m`, `rz_s = rz_m`; 3D `u_s = u_m + θ_m × (x_s−x_m)`, `θ_s = θ_m`). Non-string/unknown `type`, nonexistent node, self-constraint, the same slave DOF constrained twice → `badArgs`; `"beam"` supports only 2D (`ndm=2, ndf=3`) and 3D (`ndm=3, ndf=6`); anything else (including `ndf=2` with no rotations) → `badArgs`; `"bar"` works for any valid `(ndm, ndf)`. Supported scope / unsupported paths are the same as `equalDOF`; `opts` (`{ method?: "transformation" \| "penalty", alpha? }`) as in `equalDOF` (penalty `g`: bar `u_s[d] − u_m[d]`; beam 2D `ux_s − ux_m + Δy·rz_m`, `uy_s − uy_m − Δx·rz_m`, `rz_s − rz_m`; beam 3D `u_s − u_m − θ_m × Δx`, `θ_s − θ_m`); snapshots preserve `rigidLinks` (penalty entries carry extra `method`/`alpha`) |
| `plainPattern(series?)` | `PlainPattern` | Creates a new Plain load pattern; `series` may be `new LinearSeries({factor?})` (default) / `new ConstantSeries({factor?})` / `new Path({...})` / `new Trig({...})`; `PlainPattern` has `nodalLoad(node, opts)` and `eleLoad(el, opts)` (continuum body/edge/surface loads; 2D uses `edge`, 3D uses `face`; the two are synonymous and mutually exclusive) |
| `analysis(kind, opts?)` | `Analysis` | `"static"` (static) or `"transient"` (dynamic time-history, requires `dt`); `opts = { solver?, integrator?, algorithm?, dt? }`, see [Analysis](/en/guide/analysis) |
| `rayleigh(opts)` | `void` | Rayleigh damping `C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c` (`K_t` current tangent, `K_0` tangent at segment start, `K_c` tangent at the last converged step). `{ alphaM?, betaK?, betaKinit?, betaKcomm? }` default 0, all must be `≥ 0`; each call resets `K_0`/`K_c` (starts a new segment) |
| `imposedMotion(opts)` | `void` | Prescribed nodal displacement history (**static `LoadControl` only**): `{ node: Node, dof: number, series: LinearSeries \| ConstantSeries \| Path \| Trig }`. `node` a real `Node`; `dof` a **1-based** integer value `1..=ndf` (both fixed and unfixed DOFs are allowed; an unfixed DOF is treated as a constrained DOF and excluded from the free set); `series` reuses the series parsing of `uniformExcitation`. At the end of each step, at `t_new`, that DOF's displacement is set to `series.factor_at(t_new)` (`disp == dispCommit == series(t_new)`), and the remaining free DOFs are solved for equilibrium; `reactions()` is still the all-DOF `f_int − P` (the reaction at the prescribed DOF is nonzero and in equilibrium). **Initial state at t=0**: as soon as creation succeeds, `disp = dispCommit = series(0)` (`Path` first value, `Constant` constant takes effect immediately; `Linear` gives 0) — no solve, no reaction change. Validation: unknown keys/missing keys/non-object/bare `Node` handle/invalid `series` → `badArgs`; `dof` non-number/string/boolean/`null`/fractional/out of range → `badArgs` (message contains `1-based`, `1..=ndf`), `NaN`/`±Infinity` → `nonFinite`; nonexistent node/`dof >= ndf`/duplicate `(node, dof)`/that DOF is a constrained slave DOF → `badArgs` (`already constrained`); if the model has any master-slave constraint → `unimplemented`; non-finite `series` initial value → `nonFinite`; failure leaves state unchanged. **Mutually exclusive in both directions with `rigidDiaphragm` / `equalDOF` / `rigidLink`.** Supported: `LoadControl` (`Linear` / `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`); `DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` / time-history (including `run(0)`) / `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented` (message contains `imposedMotion`). Snapshots preserve `imposedMotions` (`[{node, dof, series}]`, `dof` 0-based; old snapshots missing the field are treated as an empty list) |
| `modalDamping(opts)` | `void` | Modal damping: `{ ratios: [[modeIndex, zeta], ...] }` → `C_modal = M Φ diag(2 ζ_i ω_i) Φᵀ M` (free-DOF subspace; `Φ`/`ω` come from the first `max_mode+1` M-normalized modes of the tangent `K` and mass `M` **at the time of the call** — same source as `eigen`, read-only). `ratios` non-empty, `mode` a 0-based integer, duplicate modes rejected, `0 ≤ ζ < 1`, `mode < n_free`; `K` not SPD / `M` all zero / no free DOFs → `badArgs`; `rigidDiaphragm` → `unimplemented`; unknown keys/non-object/invalid pair → `badArgs`, non-finite `ζ`/mode → `nonFinite`. On success, **clears the 4 Rayleigh terms and `K_0`/`K_c`** (mutually exclusive; the last one set wins); supported only with `Newmark`/`HHT`/`TRBDF2`/`GeneralizedAlpha` (`ExplicitDifference` → `badArgs`, also validated by `run(0)`); while enabled, `toJSON()`/`saveBinary()` → `unimplemented` (message contains `modal damping`); `C_modal` is dense `O(n_free²)` → small-to-medium models |
| `clearModalDamping()` | `void` | Clears modal damping and returns to the default undamped state (snapshots and explicit integrators become available again) |
| `uniformExcitation(opts)` | `void` | Ground-motion excitation: `{ direction, series }`; equivalent load `P_eff(t) = −a_g(t)·(M·r_dir)`; may be added multiple times (superposes) |
| `loadConst(opts?)` | `void` | Freezes the Plain / UniformExcitation patterns that exist at the time of the call (`opts.time` optional: also resets `time`); patterns added afterwards are not frozen |
| `setTime(t)` | `void` | Directly sets `time = t` (does not touch frozen loads) |
| `reactions()` | `Float64Array` | Length `n_nodes · ndf`, node tag ascending × DOF order; ≈ 0 at free DOFs, support reactions at fixed DOFs; with master-slave constraints (`rigidDiaphragm` / `equalDOF` / `rigidLink`), constrained slave DOFs and constrained master directions report constraint reactions (all-DOF `f_int − P`; total reactions balance the external load) |
| `systemMatrix()` | `{ n, values, rowIndices, colIndices }` | Global tangent stiffness (**all DOFs**, constraints not eliminated; with master-slave constraints it still returns the **uncondensed** full `K`; DOF numbering = node tag ascending × ndf). Sparse coordinate format: `values/rowIndices/colIndices` are `Float64Array` / `Uint32Array` (duplicate entries are summed); `systemMatrix({ binary: true })` → `ArrayBuffer` (COO little-endian, `u32 n \| u32 nnz \| f64 values \| u32 rows \| u32 cols`) |
| `massMatrix()` | `{ n, values, rowIndices, colIndices }` | Global mass matrix `M` (same shape as `systemMatrix()`): nodal diagonal masses + element masses; `massMatrix({ binary: true })` → `ArrayBuffer` (same layout) |
| `recorder(opts)` | `Recorder` | Recorder: nodal `{ node, dof, response?, every? }` (`"disp"` (default) / `"vel"` / `"accel"` / `"reaction"`), multi-node vector `{ nodes: Node[], dofs: Array<string\|number>, response?, every? }` (`nodes` non-empty, `dofs` non-empty 1-based integers or DOF names; width `width = nodes.len()*dofs.len()`, channel `c = node_idx*dofs.len() + dof_idx` (node outer / DOF inner, input order preserved, duplicates allowed); `values` is flat: sample s, channel c = `values[s*width + c]`, `values.len() == times.len()*width`; cannot be mixed with `node`/`dof`/`element`/`field`/`component`; `envelopeRecorder` does not support `{ nodes, dofs }` → `badArgs`), or element `{ element, field, component?, every? }`: `field` ∈ `"axialForce"` (scalar) / `"basicForce"` / `"basicDeformation"` / `"sectionForce"` / `"sectionDeformation"` / `"stress"` / `"strain"`, `component` a 0-based non-negative integer (default 0; `null`/`undefined` treated as omitted; `axialForce` only 0). `every` = sampling interval (positive integer `1..=4294967295`, default 1; `null`/`undefined` treated as omitted → 1; `NaN`/`±Infinity` → `nonFinite`, `0`/negative/fractional/string/boolean/object/array/above the limit → `badArgs`, message contains `every`): record `(time, value)` every `every` successful steps (the `every`-th, `2·every`-th … successful step); failed steps / `run(0)` do not advance the phase. `Recorder`: `values()` (scalar: one value per sample; vector: flat `length*width` values) / `times()` (one time per sample) / `length` (number of samples) / `width` (channel width, 1 for scalar) / `every` / `stepsSinceRecord` / `toCSV()` (`width=1` → `time,value`; `width>1` → `time,c0,...,c{width-1}`, one row per sample) / `clear()` (clears history and resets the phase to zero; `every`/`width` unchanged). Unknown keys / unknown field / invalid `component` / field unsupported by that element / component out of range → `badArgs` (message includes element tag/field/component); nonexistent node or element → `notFound`; legacy `{ element, field: "axialForce" }` (`component` omitted/`null`/0) stays `unimplemented` for elements that do not support axial force (consistent with `el.axialForce()`); nodal options `component:null`/`field:null`/`response:null` treated as not given; response missing/shortened at record time → `NaN`. **File sink (Node entry `dist/index.js` only)**: optional `sink: "path" \| { path, format?: "csv" \| "text" }` (default `csv`; object has only `path`/`format`, `path` a non-empty string; `sink: undefined` treated as omitted; invalid sink → `FeaError("badArgs")` and no recorder is created); on creation it synchronously overwrite-writes the initial file (header text only); after each successful `Analysis.run()` it synchronously overwrite-writes the full current content `rec.toCSV()` (`static`/`transient`/`run(0)` all refresh; a throwing `run` does not refresh; `every`/vector multi-columns preserved as-is); `Recorder.flushSink()` rewrites manually (no-op without a sink); multiple sinks on the same model are independent; `envelopeRecorder` does not support sink → `FeaError("badArgs")`; write failures throw the original Node error (failure at creation: the recorder has been created but the sink is not registered; failure at refresh: the run has already advanced); `sink` does not enter `toJSON()`/`saveBinary()` snapshots (restored models have no sink); this library only has `toCSV()` (no `toText()`), and `format:"text"` writes the same text export; the browser entry given `sink` → `FeaError("badArgs")` (message `recorder sink is only available in the Node entry (fea.js/dist/index.js)`) and does not import `node:fs` |
| `envelopeRecorder(opts)` | `EnvelopeRecorder` | Envelope recorder: options/validation the same as the scalar `recorder(opts)` (including the new element fields/components and `every`); **does not support the multi-node vector `{ nodes, dofs, ... }` → `badArgs`**; every `every` successful steps updates `max()`/`min()`/`absMax()` and the first-reached times `maxTime()`/`minTime()`/`absMaxTime()` (no samples → `NaN`; NaN samples count in `length` but do not participate in extrema); `length` (number of samples), `every`, `stepsSinceRecord`, `clear()` (clears and resets the phase to zero); **no `sink` support** (no CSV/text export; passing sink → `FeaError("badArgs")`) |
| `toJSON()` | `string` | Model JSON (`version: 1`, readable, deterministic field order): top-level `version/ndm/ndf/time/nextElemTag/stamp/nodes/elements/diaphragms/equalDofs/rigidLinks/imposedMotions/patterns/rayleigh/rayleighK0/rayleighKc/trbdf2/arcLengthPrevDu/recorders/envelopes` (`equalDofs: [{master, slave, dofs}]` 0-based; `rigidLinks: [{type:"bar"\|"beam", master, slave}]`; `imposedMotions: [{node, dof, series}]` (`dof` 0-based; `series` in `Linear`/`Constant`/`Path`/`Trig` format); old snapshots missing these fields are treated as empty lists) (`arcLengthPrevDu` is `null` or a free-DOF direction vector; old snapshots missing it are treated as `null`); saves all state (committed + trial: nodal displacement/velocity/acceleration/reaction, material internal history, fiber/integration-point state, load freezing, Rayleigh cache, TRBDF2 parity/history). `recorders`/`envelopes` save specs plus history/envelope: `{ spec, every, stepsSinceRecord, times, values }` (`values` flat, length = `times.len()*width`; `width = nodes.len()*dofs.len()` of the nodeSet, 1 for other specs; `spec` may be `{kind:"node",...}`, `{kind:"nodeSet", nodes:[tag...], dofs:[0-based...], response}` or `{kind:"element",...}`; `envelopes` does not accept `nodeSet`) / `{ spec, every, stepsSinceRecord, count, max, maxTime, min, minTime, absMax, absMaxTime }` (`every` = sampling interval, default 1; `stepsSinceRecord` = sampling phase `0 <= phase < every`, default 0; old snapshots missing the fields are treated as 1/0; explicitly invalid values → `badArgs`); non-finite recorder sample values are encoded with the strings `"NaN"`/`"Infinity"`/`"-Infinity"`; envelope extrema/times must be all `NaN` or all finite — `±Infinity` with `count>0` → `badArgs`, and `max>=min`, `absMax` consistency with the times are validated; `times` must be finite; old snapshots missing these two fields are treated as empty lists). Containing `uniformExcitation` or plugin/custom objects → `unimplemented` (`cannot serialize …`) |
| `Model.fromJSON(json)` | `Model` | Static method; `json` is a string or a plain object; rebuilds the full model and state. After restoring, call `analysis(...)` again and then `run` (solver configuration is not saved); obtain handles with `m.node(tag)` / `m.element(tag)`. Invalid JSON / non-finite numbers → `io`; bad version / unknown `type` / missing fields / unknown fields (at the top level and in all known object levels, message includes path and key name) / state array length or index out of range / inconsistent section parameters at subsequent integration points → `badArgs`; all are thrown during `fromJSON` |
| `saveBinary()` | `Uint8Array` | Binary snapshot: magic `FEAJSNAP` + version 1 + 48 B header + per-object records `(type_name, tag, payload)` + FNV-1a-32 checksum (little-endian; the `Session` record includes `recorders`/`envelopes`); more compact than JSON (≈ 0.47× for the example). Unsupported objects are the same as `toJSON()` → `unimplemented` (`uniformExcitation` / custom) |
| `Model.loadBinary(bytes)` | `Model` | Static method; `bytes` is a `Uint8Array` / `ArrayBuffer` / any `ArrayBufferView` (`DataView` and other TypedArrays are taken as raw byte views honoring `byteOffset`/`byteLength`; Node `Buffer` works); any other type (`number[]`/string/`null`, etc.) → `badArgs`. Routes by `type_name` into the built-in type table; truncation/bad checksum/bad payload → `io`; bad magic/bad version/nonzero flags/unknown `type_name`/duplicate or mismatched tags/unknown fields/state array length or index out of range/inconsistent section parameters → `badArgs`; never panics |
| `node(tag)` | `Node` | Get a node handle by tag; nonexistent → `notFound` |
| `element(tag)` | `ElementRef` | Get an element handle by tag; nonexistent → `notFound` |
| `eigen(numModes?)` | `EigenResult` | Eigenvalue / modal analysis: `K φ = λ M φ` on the free DOFs (current tangent stiffness `K` + nodal/element mass `M`); `numModes` a positive integer (default 1) or `{ numModes? }`; returns `{ numModes, eigenvalues[], frequencies[], periods[], modeShapes: Float64Array[] }`; mode shapes M-normalized `φᵀMφ=1`, fixed DOFs are 0; truly read-only (tangent assembled on a model clone; `toJSON()` is bitwise identical before and after the call). `K` not positive definite / singular (mechanism) / no free DOFs / `numModes` out of range / no mass → `badArgs`; diaphragm → `unimplemented` |
| `responseSpectrum(opts)` | `ResponseSpectrumResult` | Response spectrum analysis: `{ spectrum: [[T,Sa],...], direction, numModes?, combine?: "SRSS"\|"CQC", damping? }`; based on `eigen` modes + piecewise-linear interpolation of `Sa(T)` (constant extrapolation beyond the endpoints) → participation factors / effective modal masses / spectral displacements / modal base shears → SRSS / CQC combination; `direction` is **required**, a 0-based per-node DOF index; returns `{ numModes, direction, combine, damping, totalMass, modes[], combined{ displacements: Float64Array, baseShear, massRatioSum, combine }, modeCorrelation }`; read-only (`toJSON()` bitwise identical). See below for details |

> **save / restore support range** (`version = 1`): all node fields · the 8 built-in uniaxial materials (`Elastic`/`ElasticPP`/`Steel01`/`Steel02`/`Concrete01`/`Concrete02`/`Concrete04`/`BoucWen`, parameters + all committed/trial fields) · `ElasticIsotropic` · `FiberSection2D` (fibers and each fiber's material state) · `ElasticMembranePlateSection` (with `ShellMITC4`) · 14 built-in elements (`Truss` / `ElasticBeamColumn2D/3D` / `DispBeamColumn2D` / `ForceBeamColumn2D` / `ZeroLengthSection` / `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` / `ShellMITC4` / `TwoNodeLink` / `CorotationalBeam2D`) · `PlainPattern` (`LinearSeries`/`ConstantSeries`/`Path`/`Trig` + nodal loads and `eleLoad` converted entries + `loadConst` freezing) · diaphragm · `equalDOF`/`rigidLink` · `imposedMotions` · `time` · Rayleigh 4 terms and tangent caches · TRBDF2 parity/history · `recorders`/`envelopes` (spec + history/envelope + `every`/`stepsSinceRecord` sampling phase; recorder samples may carry `±Infinity` string labels; envelope extrema/times only all-`NaN` or all-finite; continued computation after restore is consistent).
> **Not supported** (explicit `unimplemented`): non-empty `uniformExcitation`; plugins (native / WASM) and JS class custom materials/elements; cross-version (version 1 only). `eleLoad` keeps only the converted equivalent nodal loads; solver/integrator/step-size and other analysis configuration are not saved. **Unknown JSON fields** are strictly rejected (at the top level and in all known object levels; `badArgs` includes the path and key name); on restore, all state array lengths, integration-point/section array row counts and integration rules, `rayleighK0/Kc` sparse indices `< ndof` with no duplicates, TRBDF2 history lengths, node/pattern array lengths, `recorders`/`envelopes` specs and history (`values.len() == times.len()*width`, `nodes`/`dofs` non-empty integers with existing nodes/`< ndf`, valid fields/components, envelope `count`/extrema self-consistency, `nodeSet` forbidden for envelopes), and consistency of `sections[1..]`/`materials[1..]` parameters with the prototype (state may differ) are validated; failures all throw `FeaError` during `fromJSON`/`loadBinary`.

```js
const json = m.toJSON();
const m2 = Model.fromJSON(json);
const n2 = m2.node(2), el = m2.element(1);
m2.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
}).run(1);                              // continue from the saved state

const bytes = m.saveBinary();           // Uint8Array
const m3 = Model.loadBinary(bytes);     // bitwise identical to JSON restore
```

> Passing the `numberer` / `constraints` options yields `unimplemented` (they are not silently ignored); an unknown option key → `badArgs`.

### Example

```js
const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);     // tag 1, coordinates (0, 0)
const n2 = m.addNode(2, 144, 0);
const n4 = m.addNode(4, 72, 96);   // tags need not be consecutive
```

## `Node`

The handle returned by `m.addNode(tag, ...coords)`.

| Member | Type | Description |
|---|---|---|
| `node.tag` | `number` (getter) | Node tag |
| `node.fix(...dofs)` | `void` | Fix DOFs: `"ux" \| "uy" \| "uz" \| "rx" \| "ry" \| "rz" \| "all"` or 1-based numbers (`1` = ux). Unknown name / out of range → `badArgs` |
| `node.isFixed(dof)` | `boolean` | Whether that DOF is fixed (`dof`: DOF name or 1-based number; unknown/out of range → `badArgs`) |
| `node.disp()` | `Float64Array` | Current displacement (length `ndf`) |
| `node.coords()` | `Float64Array` | Node coordinates (length `ndm`) |
| `node.mass({ ux?, uy?, uz?, rx?, ry?, rz? })` | `void` | Nodal diagonal mass (omitted DOFs = 0; `< 0` → `badArgs`, NaN → `nonFinite`) |
| `node.vel()` | `Float64Array` | Velocity (most recent commit, length `ndf`) |
| `node.accel()` | `Float64Array` | Acceleration (most recent commit, length `ndf`) |

```js
n1.fix("ux", "uy");   // fix two translations
n1.fix("all");        // fix all ndf DOFs
n1.fix(1, 2);         // 1-based DOF numbers, equivalent to "ux","uy"
```

> Tip: to fix everything use `fix("all")`; do not write `fix("ux","uy","uz","rx","ry","rz")` (when `ndf` is less than 6 this raises an out-of-range `badArgs`).

### Reading results

```js
n4.disp();            // Float64Array(2) [0.5300927771322838, -0.1778936384693177]
n4.disp()[0];         // ux
n4.disp()[1];         // uy
```

- The returned value is a **copy**: modifying it does not affect the model's internal state.
- Displacements are updated after `a.run(...)` succeeds (= the most recently committed values); on failure they stay at the last converged step.

### Sharing across models

A `Node` handle is bound to its own `Model`. Passing a `Node` from model A to model B's `addElement` does not "cross models": `Truss` stores only the tag at construction; if `B.addElement(...)` cannot find that tag in B → `notFound`.

## Return of `m.systemMatrix()`

```js
const sm = m.systemMatrix();
// { n: 8, values: Float64Array, rowIndices: Uint32Array, colIndices: Uint32Array }
```

- Coordinate triplet (COO) format: the `t`-th nonzero is `(rowIndices[t], colIndices[t], values[t])`.
- `n` = total DOFs = `node count × ndf`; DOF numbering = **node tag ascending × ndf** (same order as `reactions()`).
- The matrix is the global tangent stiffness `K` **with constraints not eliminated**: rows/columns of fixed DOFs are also present (they are actually removed during solution).
- In the linear elastic case it is constant; in nonlinear analysis it is the tangent stiffness of the "current state".
- Properties: symmetric; rigid-body translation is a zero-energy mode (each row sum = 0); `K·u = R + P` (u = displacement, R = reaction, P = external load).

## `m.eigen(numModes?)` — eigen / modal

```js
const res = m.eigen(3);          // or m.eigen() / m.eigen({ numModes: 3 })
res.numModes;                    // 3
res.eigenvalues;                 // [λ1, λ2, λ3] (ascending; K φ = λ M φ)
res.frequencies;                 // [ω1, ω2, ω3] rad/s (ω = √λ)
res.periods;                     // [T1, T2, T3] s (T = 2π/ω = 1/f)
res.modeShapes[0];               // Float64Array(node count × ndf), 0 at fixed DOFs, M-normalized (φᵀ M φ = 1)
```

- `K` = tangent stiffness of the current state (same assembly as `m.systemMatrix()`, with fixed DOFs removed); `M` = mass matrix (`m.massMatrix()` same source: nodal `node.mass()` + element `rho` / `consistent`).
- Algorithm (own implementation, no new dependencies): `K` Cholesky `L Lᵀ` → `C = L⁻¹ M L⁻ᵀ` → cyclic Jacobi symmetric eigendecomposition → largest `μ = 1/λ` → `φ = L⁻ᵀ y`; mode shapes normalized by `φᵀ M φ = 1`, with the largest-magnitude component taken positive; `eigenvalues` ascending.
- Mode-shape vector order: node tag ascending × `[ux, uy, (uz), rx, …]` (same DOF numbering as `reactions()` / `systemMatrix()`); length = `node count × ndf`.
- **Does not modify model state (truly read-only)**: tangent/mass assembly happens on a clone of the model; it does not commit, and does not change `time` / displacements / reactions / material trial/committed state / element query caches (Truss `length`/`dir`); `toJSON()` is bitwise identical before and after the call (both cold start and warm); may be called at any time, and you can continue with `analysis(...).run()` afterwards.
- Nonlinear: `K` uses the **current tangent** (e.g. after yielding in `Steel01` the tangent is `bE` → frequencies drop); softening / negative tangent (`K` not positive definite) → `badArgs`.
- Errors: `K` not positive definite / singular (mechanism, unconstrained rigid-body modes) → `badArgs` (message contains `K not positive definite`); all fixed (no free DOFs) / `numModes = 0` / more than the number of free DOFs / `M` all zero / `M` singular leaving too few positive eigenvalues → `badArgs`; with master-slave constraints (`rigidDiaphragm` / `equalDOF` / `rigidLink`) → `unimplemented`; non-finite `numModes` → `nonFinite`; unknown option keys / non-integer / negative → `badArgs`.
- Limitations: dense `O(n³)` (`n` = number of free DOFs; `n ≤ 300` is acceptable); when `M` is positive semidefinite (e.g. lumped-mass beams have massless rotational DOFs) only modes for positive eigenvalues are returned, and requesting too many → `badArgs`; no `rigidDiaphragm` projection; mode-shape damping see `m.modalDamping` above; response spectrum analysis see `m.responseSpectrum(opts)` in the next section.

```js
// 2D cantilever beam (ElasticBeamColumn2D consistent mass), first 3 modes
const m = new Model({ ndm: 2, ndf: 3 });
// ... nodes + m.addElement(new ElasticBeamColumn2D({ i, j, A, E, I, rho: 1, consistent: true })) ...
const r = m.eigen({ numModes: 3 });
console.log(r.frequencies[0], r.periods[0], r.modeShapes[0].length);
```

> Example: `examples/modal_analysis.js` (first 3 modes of a cantilever beam + Euler–Bernoulli theoretical comparison + residuals/orthogonality + tangent frequency change of Steel01 before/after yielding).

## `m.responseSpectrum(opts)` — response spectrum analysis

```js
const res = m.responseSpectrum({
  spectrum: [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]], // [T (s), Sa (m/s²)]
  direction: 0,          // required: 0-based per-node DOF index (ux=0, uy=1, rz=2; < ndf)
  numModes: 3,           // optional: default min(free DOF count, 6)
  combine: "CQC",        // optional: default "SRSS"
  damping: 0.05,         // optional: default 0.05 (used by CQC; validated then ignored for SRSS)
});
res.numModes;                    // 3
res.direction;                   // 0
res.combine;                     // "SRSS" | "CQC"
res.damping;                     // 0.05
res.totalMass;                   // M_tot = rᵀ M r (free-DOF subspace)
res.modes[0];                    // { mode: 1, eigenvalue, omega, frequency, period, participationFactor,
                                 //   effectiveModalMass, massRatio, spectralAccel, spectralDisp,
                                 //   spectralVel, baseShear }
res.combined.displacements;      // Float64Array(node count × ndf), node tag ascending × ndf, fixed DOFs = 0
res.combined.baseShear;          // combined base shear
res.combined.massRatioSum;       // Σ M_eff / M_tot
res.combined.combine;            // "SRSS" | "CQC"
res.modeCorrelation;             // number[][]: ρ matrix for CQC; identity matrix for SRSS
```

**Options**

| Option | Required | Default | Description / validation |
|---|---|---|---|
| `spectrum` | yes | — | Non-empty `Array` of `[T, Sa]` points (`T` in s, `Sa` in m/s²; **only `number[][]` pairs** are accepted — no flat arrays/objects/TypedArrays). Every point finite; `T >= 0` and **strictly increasing**; `Sa >= 0`. Empty / negative / duplicate T / non-increasing / wrong shape or type → `badArgs`; non-finite → `nonFinite` |
| `direction` | yes | — | **0-based per-node DOF index** (e.g. a 2D frame: `ux=0, uy=1, rz=2`; `< ndf`). Missing/non-integer/negative/out of range → `badArgs`; `NaN`/`±Inf` → `nonFinite`. Note this differs from the 1-based or DOF-name convention of `fix`/`nodalLoad` |
| `numModes` | no | `min(free DOF count, 6)` | `1..=free DOF count`; fractional/0/negative/out of range → `badArgs`; non-finite → `nonFinite` |
| `combine` | no | `"SRSS"` | `"SRSS"` or `"CQC"` (case-sensitive); anything else/non-string → `badArgs` |
| `damping` | no | `0.05` | `0 < ζ < 1`; **validated for both SRSS and CQC** (invalid → `badArgs`; non-finite → `nonFinite`); used only by the CQC combination — the SRSS result is independent of ζ |

- Optional fields `null` / `undefined` are treated as omitted and take the default; options must be a plain object, and **unknown keys are rejected** (`badArgs`).
- **Interpolation**: piecewise linear; when `T` is exactly at a spectrum point → that point's `Sa` is used; outside the range **constant endpoint extrapolation**: `T <= T_min → Sa(T_min)`, `T >= T_max → Sa(T_max)` (no error).
- **Computation** (read-only; `K`/`M` assembled on a model clone, same as `eigen`): influence vector `r` = 1 at each node's `direction` DOF (fixed DOFs do not participate); `Γ_i = φ_iᵀ M r`, `M_eff_i = Γ_i²`, `M_tot = rᵀ M r` (free-DOF subspace; fixed-end mass share not counted), `massRatio = M_eff_i / M_tot`; `Sa_i = interp(T_i)`, `Sd_i = Sa_i/ω_i²`, `Sv_i = Sa_i/ω_i`, `u_i = Γ_i φ_i Sd_i` (all DOFs, fixed DOFs = 0), `V_i = M_eff_i · Sa_i` (modal base shear, non-negative).
- **SRSS**: `u[j] = sqrt(Σ_i u_i[j]²)`, `V = sqrt(Σ_i V_i²)`.
- **CQC** (Der Kiureghian 1981, equal damping): `ρ_ik = 8ζ²(1+r)r^{3/2}/((1−r²)² + 4ζ²r(1+r)²)`, `r = ω_i/ω_k` (`ρ_ii = 1`, `ρ_ik = ρ_ki`, correlation matrix positive definite); `u[j] = sqrt(Σ_i Σ_k ρ_ik u_i[j]u_k[j])`, `V` likewise (negative quadratic forms clipped to 0). As `ζ → 0`, CQC ≈ SRSS; `CQC base shear ≥ SRSS` (`ρ ≥ 0`, `V_i ≥ 0`); whether CQC or SRSS displacements are larger depends on the signs of the modal contributions at each DOF.
- **Does not modify model state (truly read-only)**: `toJSON()` is bitwise identical before and after the call (both cold start and warm); does not commit or change `time`/displacements/reactions/material state; may be called at any time and you can continue with `analysis(...).run()` afterwards.
- **Errors**: spectrum/options/`damping`/`numModes` out of range/`direction` out of range/all fixed → `badArgs`; non-finite → `nonFinite`; no mass in that direction (`M_tot <= 0`, e.g. `rz` of a lumped-mass beam) → `badArgs` (message contains `no mass in direction`); `eigen` errors pass through: `K` not positive definite / singular (mechanism / softening negative tangent) → `badArgs` (`K not positive definite`), `M` all zero → `badArgs`, too few positive eigenvalues (requesting too many modes in a lumped-mass model, which the default `numModes=min(n_free,6)` may also trigger) → `badArgs`, `rigidDiaphragm` → `unimplemented`; results overflowing to non-finite → `nonFinite`.
- **Limitations**: linear-elastic current tangent `K` only (same as `eigen`); inherits `eigen` limitations (`K` SPD, dense `O(n³)`, no diaphragm projection, `M` positive semidefinite/limited positive eigenvalues); single-direction / single-point influence vector only (no bidirectional/torsional combination, no multi-support excitation); CQC only for a single equal damping ζ; only combined per-component displacements and base shear (no combined internal forces / interstorey drift).

```js
// Response spectrum analysis of a 3-storey shear frame (Truss equivalent stiffness k=1000 per storey, floor mass m=1)
const m = new Model({ ndm: 2, ndf: 2 });
const nodes = [m.addNode(1, 0, 0), m.addNode(2, 1, 0), m.addNode(3, 2, 0), m.addNode(4, 3, 0)];
nodes[0].fix("all");
for (let i = 1; i <= 3; i++) { nodes[i].fix("uy"); nodes[i].mass({ ux: 1 }); }
for (let i = 0; i < 3; i++) m.addElement(new Truss({ i: nodes[i], j: nodes[i + 1], A: 1, material: new Elastic({ E: 1000 }) }));
const spec = [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]];
console.log(m.responseSpectrum({ spectrum: spec, direction: 0, numModes: 3 }).combined.baseShear);              // SRSS
console.log(m.responseSpectrum({ spectrum: spec, direction: 0, numModes: 3, combine: "CQC" }).modeCorrelation); // ρ matrix
```

> Example: `examples/response_spectrum.js` (modal table of a 3-storey shear frame + SRSS/CQC top displacement/base shear/`massRatioSum` + independent hand calculation comparison + 1-DOF `u = Sd` analytical check).
