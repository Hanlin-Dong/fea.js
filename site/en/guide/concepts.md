# Core Concepts

## 1. Dimensions and DOFs: `ndm` / `ndf`

```js
new Model({ ndm, ndf })
```

| Option | Meaning | Values |
|---|---|---|
| `ndm` | Spatial dimension (number of coordinates) | 1–3 |
| `ndf` | Number of degrees of freedom per node | 1–6 |

- **DOF order**: translations first, then rotations, determined by `ndm`/`ndf`: `ndm=2, ndf=2` → `[ux, uy]`; `ndm=2, ndf=3` → `[ux, uy, rz]`; `ndm=3, ndf=3` → `[ux, uy, uz]`; `ndm=3, ndf=6` → `[ux, uy, uz, rx, ry, rz]`.
- 2D structures commonly use `ndm: 2, ndf: 2` (only `ux, uy`) or `ndm: 2, ndf: 3` (`ux, uy, rz`, for beam-column models); 3D commonly uses `ndm: 3, ndf: 3` or `ndf: 6`.
- `Truss` uses only the first `ndm` translational DOFs (so it requires `ndf >= ndm`).
- The shell element `ShellMITC4` requires `ndm = 3, ndf = 6` (per node `[ux, uy, uz, rx, ry, rz]`); its shell section is `ElasticMembranePlateSection({ E, nu, h })`.
- The rigid diaphragm `m.rigidDiaphragm({ direction, master, nodes })` requires `ndm = 3, ndf = 6` and constrains the in-plane translations and rotation about the normal of master/slave nodes in the same plane (see [Analysis](/en/guide/analysis)).

**DOF names**: `"ux" "uy" "uz" "rx" "ry" "rz"` (which names are available depends on the model's `ndm`/`ndf`, e.g. a 2D frame with `ndf=3` uses `"rz"`); **1-based numbers** are also accepted (`1 == "ux"`); `"all"` = all `ndf` DOFs. The same applies to `fx/fy/fz/mx/my/mz` in `nodalLoad` (`mz` maps to `rz` when `ndm=2, ndf=3`).

**Global DOF ordering**: node tag ascending × `ndf` per node — this order determines the layout of `m.reactions()` and `m.systemMatrix()`.

## 2. Tags

- `addNode(tag, ...coords)`: the `tag` is **supplied by the user** (an integer; a duplicate → `badArgs`).
- `addElement(...)`: element tags are **assigned automatically** (1, 2, 3 … in the order added); read them back via `ElementRef.tag`.
- An element's `i` / `j` take `Node` handles (the return value of `m.addNode(...)`), not numeric tags; passing anything else → `badArgs`.

## 3. Units

The library performs **no built-in unit checking**: you keep units consistent yourself (for example kip-inch-sec or kN-m-s, as long as `E`, `A`, `L`, and `F` are self-consistent).

## 4. Numerical conventions

- All vectors are returned as **`Float64Array`** (fresh copies; length = `ndf` or `len(nodes)·ndf`).
- All intermediate computations use **f64**; no precision is reduced.
- Any `NaN` / `±Infinity` input → throws `FeaError` with `code = "nonFinite"` (never crashes, and never leaves `Infinity` in results).

## 5. State: trial / committed

Every nodal displacement and every material strain exists in two copies: **trial** (the current step's trial state) and **last-commit** (the last converged step).

- A successful step → commit: the trial state is written to committed.
- A failed step (`singular` / `convergence` / state-determination error) → automatically **rolls back** to the last converged step (nodal displacements, material and section state, and all element query results are rolled back together), and the error is thrown.
- Read methods (`disp()`, `reactions()`, `axialForce()`, `basicForce()` …) read the current (= most recently committed) state.

## 6. Loads and pseudo-time t (static)

- `m.plainPattern(series?)` creates a Plain load pattern; `p.nodalLoad(node, { fx?, fy?, fz?, mx?, my?, mz? })` adds nodal loads (omitted components = 0); continuum elements can use `p.eleLoad(el, { type: "bodyForce" | "surfaceLoad", values, edge?, face? })` to add body loads / edge loads (2D uses `edge`) / surface loads (3D uses `face`, synonymous and mutually exclusive with `edge`; equivalent nodal loads; see [Analysis](/en/guide/analysis)).
- Static `LoadControl`: **each call to `a.run(1)` advances pseudo-time `t += stepSize` (default 1)**; the load for the step is `P(t) = pattern_factor · series.factor_at(t) · p_load` (there is no extra λ multiplier).
- `series` is a time series, by default `new LinearSeries()` (`factor(t) = t`):
  - `LinearSeries` → loads grow linearly with t → displacements `[u₁, 2u₁, 3u₁, …]`
  - `ConstantSeries` → constant load → the same equilibrium solution at every step
  - `new LinearSeries({ factor: f })` / `new ConstantSeries({ factor: f })` → multiplied by the factor f
- Multiple `Plain` patterns may be created, or use `m.uniformExcitation(...)` (ground motion); loads from multiple patterns superpose.
- Time series: `LinearSeries` / `ConstantSeries` (default `LinearSeries`) · `Path` (piecewise linear) · `Trig` (sine).

## 7. Error model: `FeaError`

All errors are **JS exceptions**: `err instanceof Error`, and

```js
err.name    // "FeaError"
err.code    // stable string error code
err.message // human-readable message
```

| `code` | Meaning | Example |
|---|---|---|
| `badArgs` | Bad arguments (unknown option, duplicate tag, out of range, `A ≤ 0`, non-`Node` handle) | `new Elastic({ E: 0 })`, `fix("bogus")` |
| `notFound` | Object not found (node/element) | `Truss` references a nonexistent node |
| `nonFinite` | `NaN`/`Inf` input or intermediate value | `m.addNode(3, NaN, 0)` |
| `singular` | Singular linear system (e.g. insufficient constraints) | `run(1)` on an unconstrained model |
| `unimplemented` | Feature/option exists but is not yet implemented | `m.analysis("static", { numberer: "rcm" })`, `m.analysis("static", { algorithm: { kind: "KrylovNewton" } })` |
| `convergence` | Iteration failed to converge | Newton / DisplacementControl reaching `maxIter` |
| `disposed` | The Model owning the handle is no longer active (reserved code) | — |
| `abiMismatch` · `io` · `other` | Plugin ABI / IO / other (reserved codes) | — |

**No error codes are returned**: failure means an exception is thrown. **Nothing is silently ignored**: an unimplemented option → `unimplemented`, an unknown option → `badArgs`.

```js
try {
  m.analysis("static", { solver: "nope" });
} catch (e) {
  console.log(e.name, e.code); // FeaError badArgs
}
```

## 8. Version

```js
import { version } from "fea.js"; // "0.0.2-dev"
```
