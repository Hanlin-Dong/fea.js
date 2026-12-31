# Analysis

```js
const a = m.analysis("static", {
  solver: "bandGeneral",                   // optional, default bandGeneral
  integrator: new LoadControl({ stepSize: 1 }),   // optional, default LoadControl(1)
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),  // optional, default Linear
});
const res = a.run(1);   // { ok: true, steps: 1, iterations: [...], norms: [...], time }
```

## `m.analysis(kind, opts?)`

| Option | Type | Default | Description |
|---|---|---|---|
| `kind` | `"static"` \| `"transient"` | — | Static / dynamic time history (`"transient"` requires `dt`); other values → `unimplemented` |
| `opts.dt` | `number` | — | Required for transient: time step (`> 0`); not accepted for static (→ `badArgs`) |
| `opts.solver` | `SolverName` | `"bandGeneral"` | Linear solver (see table below) |
| `opts.integrator` | `LoadControl` \| `DisplacementControl` \| `ArcLength` \| `MinUnbalDispNorm` \| `Newmark` \| `HHT` \| `TRBDF2` \| `GeneralizedAlpha` \| `ExplicitDifference` | static: `new LoadControl({ stepSize: 1 })`; transient: `new Newmark()` | Load control / displacement control / arc-length / adaptive load step / time integration (Newmark, HHT-α, TRBDF2, generalized-α, central-difference explicit) |
| `opts.algorithm` | `Linear` \| `NewtonRaphson` \| `ModifiedNewton` \| `NewtonLineSearch` \| `Broyden` \| `BFGS` \| `KrylovNewton` | plain static `new Linear()`; `ArcLength` / `MinUnbalDispNorm` default to `NewtonRaphson` (`tol=1e-10`, `maxIter=30`) when unspecified | One linear solve or 6 nonlinear iterative algorithms (new `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`); explicit `Linear` with `ArcLength` / `MinUnbalDispNorm` → `badArgs`; **`ArcLength` supports only `NewtonRaphson` / `ModifiedNewton`** (the other four new algorithms + `ArcLength` → `badArgs`) |

- **Unknown option keys** (anything outside `solver` / `integrator` / `algorithm` / `numberer` / `constraints`, plus transient-only `dt`) → `FeaError("badArgs")`.
- `numberer` / `constraints` are recognized but not yet implemented options → `FeaError("unimplemented")`.
- Unknown `solver` string / unknown `integrator` / `algorithm` type → `badArgs`; known but unimplemented names → `unimplemented`; `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` are supported (static only).

### Solver `solver`

| Name | Description |
|---|---|
| `"bandGeneral"` | Banded general matrix (default) |
| `"bandSPD"` | Banded symmetric positive definite |
| `"profileSPD"` | Profile symmetric positive definite |
| `"sparseGeneral"` | Sparse general (direct) |
| `"sparseSYM"` | Sparse symmetric |
| `"fullGeneral"` | Dense general |
| `"diagonal"` | Diagonal only (diagonally dominant pure mass / spring systems) |

All use the pure-Rust `faer` sparse/dense direct solvers; singular → `FeaError("singular")`.

## `LoadControl`

```js
new LoadControl();                    // stepSize = 1
new LoadControl({ stepSize: 0.25 });  // each step t += 0.25
```

- Pseudo-time `t` starts at 0; **each successful step `t += stepSize`**, and the load for the step is `series.factor_at(t) · p_load`.
- Default time series `LinearSeries`: `factor(t) = t` → the load grows linearly with `t` each step (at `t = 1, 2, 3 …` the displacements are `[u₁, 2u₁, 3u₁, …]`).
- `ConstantSeries`: the load is constant, so every step produces the same equilibrium solution (commonly used to apply dead load first, then switch to displacement control).
- If a step fails to converge → throws `FeaError("convergence")` and rolls back, `t` does not advance.

### `PlainPattern.eleLoad(el, opts)` — element loads

```js
const p = m.plainPattern(new ConstantSeries());
p.nodalLoad(n3, { fx: 1 });
p.eleLoad(quad, { type: "bodyForce", values: [0, -1] });               // 2D force per unit volume [bx, by]
p.eleLoad(quad, { type: "surfaceLoad", edge: 2, values: [0, -2] });    // 2D: 1-based edge number; surface traction (times thickness)
p.eleLoad(brick, { type: "bodyForce", values: [0, 0, -1] });           // 3D force per unit volume [bx, by, bz]
p.eleLoad(brick, { type: "surfaceLoad", face: 2, values: [0, 0, -2] }); // 3D: 1-based face number 1..6; force per unit area
p.eleLoad(shell, { type: "bodyForce", values: [0, 0, -1] });           // shell: h·∫Nᵀ b dA
p.eleLoad(shell, { type: "surfaceLoad", values: [1, 0, 0] });          // shell: whole face (omit edge/face → 1)
```

- Equivalent nodal loads are converted by the element (body load `∫Nᵀ b dV`; edge/face load `∫Nᵀ t̄ dS`, multiplied by thickness in 2D; edge k = local nodes k→k+1,
  cyclically; quad / SSPquad 1..4, tri31 1..3; 3D face numbers 1 = z bottom, 2 = z top, 3..6 = the side faces) and appended to that Plain pattern's
  nodal loads, so they participate in `load_factor · series.factor_at(t)`, `loadConst`, `setTime` and displacement control just like `nodalLoad`.
- **`edge` and `face` are synonymous and mutually exclusive**: use `edge` in 2D and `face` in 3D (they may also be swapped as aliases); giving both or neither → `badArgs`
  (exception: `ShellMITC4` whole-face `surfaceLoad` may omit both, defaulting to whole face 1).
  Non-integer / `< 1` / out-of-range index / `values` length ≠ `ndm` → `badArgs`; non-finite values → `nonFinite`;
  unsupported elements (`Truss` / beams, etc.) → `unimplemented`.
- Supported elements: `FourNodeQuad` / `Tri31` / `SSPquad` (2D) · `Brick` / `SSPbrick` (3D) · `ShellMITC4` (shell).
  Shell: `bodyForce` (force per unit volume `[bx,by,bz]`, `h·∫Nᵀ b dA`); `surfaceLoad` is a whole-face traction (`[tx,ty,tz]`, `∫Nᵀ t dA`),
  `edge/face` may be omitted (default 1) or given as `face: 1` / `edge: 1`; `face/edge ≠ 1` or `< 1` → `badArgs`.
  Note: `SSPquad` / `SSPbrick` body loads use the same nodal volume weights as OpenSees 3.8 (identical to `∫N b dV` on rectangles / rectangular bricks;
  on distorted elements they may differ slightly from exact 2×2 Gauss integration); `Brick` uses exact 2×2×2 Gauss integration.

### Rigid diaphragm `m.rigidDiaphragm(opts)` — static constraint

```js
import { ElasticMembranePlateSection, ShellMITC4 } from "fea.js";
const m = new Model({ ndm: 3, ndf: 6 });
// ... nodes 1..9 (xz-plane wall, y=0), elements 1..4 (ShellMITC4), bottom-edge nodes 1,2,3 fixed ...
m.rigidDiaphragm({ direction: 2, master: n8, nodes: [n7, n9] });  // normal y (xz plane): constrains slave ux/uz/ry
const a = m.analysis("static", { solver: "bandGeneral" });
const res = a.run(1);                    // master-slave transformation K_r = Tᵀ K T, P_r = Tᵀ P; u = T u_r
```

- `direction`: the plane's **normal axis** `1 | 2 | 3` or `"x" | "y" | "z"`: `1` = yz plane, `2` = xz plane, `3` = xy plane.
  The model must be `ndm = 3, ndf = 6` (otherwise `badArgs`); invalid direction / NaN/Inf → `badArgs` / `nonFinite`.
- `master` is a real `Node` handle; `nodes` is a non-empty array of `Node` handles (the slave list; excludes the master, no duplicates, no duplicates across diaphragms).
- Coplanarity check: the slave coordinate along the normal must equal the master's (tolerance `1e-9 · max(1, scale)`); otherwise `badArgs` (message contains `plane`).
- Small-rotation master-slave kinematics (example `dir=2`): `ux_s = ux_m + (z_s−z_m) ry_m`, `uz_s = uz_m − (x_s−x_m) ry_m`,
  `ry_s = ry_m`; `dir=1`: `uy_s = uy_m − (z_s−z_m) rx_m`, `uz_s = uz_m + (y_s−y_m) rx_m`, `rx_s = rx_m`;
  `dir=3`: `ux_s = ux_m − (y_s−y_m) rz_m`, `uy_s = uy_m + (x_s−x_m) rz_m`, `rz_s = rz_m`. All other dofs are free.
- Solution: retained dofs = unfixed non-slave dofs; `K_r = Tᵀ K T`, `P_r = Tᵀ P`; after solving for `u_r`, `u = T u_r`. Supports static
  LoadControl with `Linear` / `NewtonRaphson` / `ModifiedNewton` (each Newton iteration first solves `K_r Δu_r = Tᵀ(P−f_int)`, updates `u`, then checks `‖Δu‖₂ < tol`, same as without a diaphragm; a linear-elastic step takes 2 iterations; still solves for very small loads); failure rolls back.
- Multiple diaphragms / multiple levels are supported; some master-node dofs may also be `fix`ed; if a constrained slave dof is already `fix`ed → `badArgs` at solve time.
- `m.reactions()`: all dofs are `f_int − P` (fixed dof = support reaction, slave dof = constraint reaction; the master node's corresponding dof is the
  sum of the slave constraint forces, self-equilibrating with the slave constraint forces; other free dofs ≈ 0); the sum of reactions = −total external load.
  `m.systemMatrix()` still returns the **uncondensed** full `K`. **Static only**: `transient` and `DisplacementControl` with a diaphragm return
  `unimplemented`.

### Equal DOF and rigid links `m.equalDOF` / `m.rigidLink` — static constraint

```js
m.equalDOF(n2, n3, [1, 2, 3]);         // slave node n3 dofs 1,2,3 (1-based) = same-numbered dofs of master node n2
m.rigidLink("bar", n2, n3);            // rigid bar: slave translations = master, rotations unconstrained
m.rigidLink("beam", n2, n3);           // rigid beam: 2D ux_s = ux_m − Δy·rz_m, uy_s = uy_m + Δx·rz_m, rz_s = rz_m; 3D u_s = u_m + θ_m × Δx, θ_s = θ_m
```

- `m.equalDOF(master, slave, dofs)`: `dofs` is a **1-based** integer array (non-empty, each `1..=ndf`, no duplicates); `master`/`slave` are real `Node` handles and `master != slave`; missing / non-handle / non-array / empty / non-integer / out-of-range → `badArgs` (message contains `1-based`, `1..=ndf`); `NaN`/±Infinity → `nonFinite`; node missing / self-constraint / duplicate dof → `badArgs`.
- `m.rigidLink(type, master, slave)`: `type` ∈ `"bar"` (translations equal, rotations unconstrained) / `"beam"` (all dofs follow the master's small-rotation rigid-body kinematics; only 2D `ndm=2, ndf=3` or 3D `ndm=3, ndf=6`, anything else including `ndf=2` → `badArgs`).
- **Only one constraint per slave dof**: `equalDOF`–`equalDOF`, `equalDOF` ↔ `rigidLink`, and `rigidDiaphragm` slave-dof conflicts in both directions → `badArgs` at creation (`already constrained`); failure leaves state unchanged; master-slave chains are allowed, cycles → `badArgs` at solve time (`cyclic`); fixed master dof → slave dof constrained to 0; fixed slave dof → `badArgs` at solve time (`fixed (conflicting constraints)`).
- Supported scope is the same as `rigidDiaphragm`: static `LoadControl` with all algorithms and `MinUnbalDispNorm`; `DisplacementControl` / `ArcLength` / transient (including `run(0)`) / `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`. `m.reactions()` is still full-dof `f_int − P`; snapshots keep `equalDofs` / `rigidLinks` (old snapshots missing the fields are treated as empty lists).
- **Optional penalty method**: 4th argument `opts = { method?: "transformation" \| "penalty", alpha?: number }` (default transformation method; with `method:"penalty"` `alpha` defaults to `1e8`, must be finite and `> 0`: `<=0`/non-number/string/boolean/object/array → `badArgs`, `NaN`/±Infinity → `nonFinite`; transformation method with `alpha`/unknown keys/unknown method → `badArgs`; failure leaves state unchanged). `g = bᵀu` (equalDOF/bar `u_s[d] − u_m[d]`; beam 2D `ux_s − ux_m + Δy·rz_m`, `uy_s − uy_m − Δx·rz_m`, `rz_s − rz_m`; beam 3D `u_s − u_m − θ_m × Δx`, `θ_s − θ_m`; chain rows are independent), `f = α g b`, `K = α b bᵀ`; **cannot be mixed with transformation constraints or `rigidDiaphragm`** (`badArgs`, `cannot mix`); pure penalty models support static `LoadControl` 7 algorithms / `MinUnbalDispNorm` / `DisplacementControl` / `ArcLength`, while transient (including `run(0)`) / `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented` (message contains `penalty`); `reactions()` includes the penalty forces; snapshots add `method`/`alpha` only to penalty entries (transformation entries unchanged, strictly validated); example `penalty_constraints.js`.

### Prescribed nodal displacement time history `m.imposedMotion(opts)` — static `LoadControl`

```js
// Support settlement: fixed-end node 1 ux (dof 1, 1-based) settles as 0.01·t; other dofs are solved as usual
m.imposedMotion({ node: n1, dof: 1, series: new LinearSeries({ factor: 0.01 }) });
m.analysis("static", {}).run(3);              // t=3: u1 = 0.03; reactions = f_int − P (all dofs)
n1.disp();                                    // prescribed dof = series(t_new)
m.reactions();                                // prescribed-dof reactions are nonzero and balanced

// Cantilever support rotation (Trig) / cyclic displacement (Path) / unfixed dof (node 2 uy is also allowed)
m.imposedMotion({ node: base, dof: 3, series: new Trig({ tStart: 0, tEnd: 100, period: 4, factor: 0.01 }) });
m.imposedMotion({ node: n2, dof: 1, series: new Path({ dt: 1, values: [0, 0.02, 0, -0.02], useLast: true }) });
```

- **Options**: `{ node: Node, dof: number, series }`; `node` is a real `Node` handle; `dof` is a **1-based** integer `1..=ndf` (both fixed and unfixed dofs are allowed: an unfixed dof is treated as a constrained dof and excluded from the free list); `series` = `LinearSeries` / `ConstantSeries` / `Path` / `Trig` (reuses the series parsing of `uniformExcitation`). Unknown keys / missing keys / non-object / bare Node handle / invalid `series` → `badArgs`; `dof` non-number / string / boolean / `null` / fractional / out of range → `badArgs` (message contains `1-based`, `1..=ndf`); `NaN`/±Infinity → `nonFinite`; a failed call leaves state unchanged.
- **Semantics**: at the end of each step `t_new = t_old + stepSize` sets that dof's displacement to `series.factor_at(t_new)` (`disp == dispCommit == series(t_new)`); the remaining free dofs are solved from equilibrium (linear `K_ff u_f = P_f − K_fc u_c`; Newton iterations only on free dofs); `f_int` is assembled on the full displacement including prescribed displacements, and `reactions()` is still full-dof `f_int − P` (with no external load `ΣR = 0`). Equivalent to support settlement / prescribed displacement (axial bar with both ends settling `N = EA·(u2 − u1)/L`, beam rotational settlement `M = 3EIθ/L`, rigid-body translation/rotation zero internal force).
- **t=0 initial state**: a successful creation immediately sets `disp = dispCommit = series(0)` (`Path` first value, `Constant` constant takes effect immediately; `Linear` is 0), **without solving, changing reactions, or updating element state**; the first step solves with `t_new = stepSize`. `loadConst` does not affect prescribed displacements (always evaluated at `t_new`).
- **Validation and mutual exclusion**: node missing / `dof >= ndf` / duplicate `(node, dof)` / that dof is already a slave dof of `rigidDiaphragm`·`equalDOF`·`rigidLink` → `badArgs` (`already constrained`); the model has any master-slave constraint → `unimplemented`; creating `rigidDiaphragm`/`equalDOF`/`rigidLink` while an imposedMotion exists → `unimplemented`; `series` initial value or in-step `t_new` non-finite → `nonFinite` (rolls back within the step).
- **Supported scope**: static `LoadControl` only (`Linear` / `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`); `DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` / all transient integrators (including `run(0)`) / `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented` (message contains `imposedMotion`, checked up front, state unchanged).
- **Snapshot**: `toJSON()` adds `imposedMotions: [{node, dof, series}]` (`dof` 0-based; `series` in `Linear`/`Constant`/`Path`/`Trig` format; located after `rigidLinks` and before `patterns`); the binary format adds `ImposedMotion` records; old snapshots missing the field/records → empty-list compatible; malformed → `badArgs` (with an `imposedMotions[i]` path); restore does not replay `series(time)` (keeps `disp`/`dispCommit`, round-trip byte-for-byte, mid-way restore continuation byte-for-byte identical to continuous); custom `TimeSeries` snapshot → `unimplemented`.

## `DisplacementControl`

```js
const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});

m.plainPattern().nodalLoad(n2, { fx: 1 });   // reference load (Linear series) → makes t solvable
const r1 = a.run(1);   // controlled dof displacement += step; r1.time = reference load factor
```

- Each step **increases the displacement of node `node`'s dof (name `"ux"`… or 1-based number) by `step`**, and holds that dof's displacement fixed for the step.
- The load factor / pseudo-time `t` is unknown, solved together with the remaining free dof displacements from the augmented equation `K·Δu − (dP/dt)·Δt = R` (residual criterion `‖R‖₂ < tol`).
- Requires a reference load (a pattern with a Linear series, e.g. `m.plainPattern().nodalLoad(n2, { fx: 1 })`) to determine `t`; without one the augmented matrix is singular → `singular`.
- `res.time` returned by `run(1)` is the current load factor `t` (for a linear reference load = the amplification factor of that reference load).
- `dof` is a fixed dof → `badArgs`; `step` is 0 → `badArgs`; the algorithm cannot be `Linear` (use `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`).
- A suitable `step` size directly affects convergence: use smaller steps on descending branches.

## `ArcLength` (arc-length method)

```js
import { ArcLength, NewtonRaphson } from "fea.js";

const a = m.analysis("static", {
  integrator: new ArcLength({ step: 0.003 }),   // displacement-norm constraint ‖Δu‖₂ = Δs
  algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
});
const r = a.run(1);   // r.time = load factor (may decrease past the peak); r.norms[0] = final residual ‖R‖₂
```

- Each step starts from the current converged state, and the free-dof displacement increment satisfies `‖Δu‖₂ = Δs` (**displacement-norm** cylindrical arc length, no additional load-weight parameter).
- Predictor: at the start of the step `R0 = P(t0) − f_int(u0)`, `q = K⁻¹ dP/dt`, `r = K⁻¹ R0`; when `r = 0`, `Δu_pred = q·sign·Δs/‖q‖`
  (first step `sign=+1`, afterwards continues the previous step's displacement-increment direction); when `r ≠ 0` (nonzero initial load such as `Path` / nonzero-offset `Trig`) solve
  the quadratic `‖r + q·Δt‖ = Δs` and take the root in the same direction as the previous step. Corrector: solve `K δu_r = R`, `K δu_q = dP/dt`, obtain the load-factor increment `δt`
  from the constraint quadratic (take the root in the same direction as the current `Δu`), then update `Δu`, `Δt`, `t`.
- Convergence criterion `‖R_free‖₂ < tol` (`NormUnbalance`); `r.norms` records the final residual `‖R_free‖₂`. At least 1 correction per step
  (a linear-elastic step has `iterations = [1]`); after convergence, reactions are written and the state is committed.
- Requires nonzero `dP/dt` (default `LinearSeries` reference load; `ConstantSeries` / `loadConst` freeze / no load / `Path` frozen segment /
  outside the `Trig` window → `badArgs`).
- The algorithm **supports only `NewtonRaphson` / `ModifiedNewton`** (defaults to `NewtonRaphson` when unspecified; explicit `new Linear()` → `badArgs`);
  combining the new `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` with `ArcLength` returns `badArgs` already when `analysis(...)` is constructed
  (message `ArcLength supports only NewtonRaphson/ModifiedNewton`), and never silently produces a state violating
  `‖Δu‖₂ = Δs`; **does not support** `rigidDiaphragm` / `equalDOF` / `rigidLink` (`unimplemented`).
- `run(0)` still validates `step` / algorithm / master-slave constraints (`rigidDiaphragm` / `equalDOF` / `rigidLink`); with valid arguments it is a no-op.
- Failure (no real root / non-convergence / singular) → returns to the previous converged step (displacements / materials / `time`) and throws `FeaError`; you can continue with a different `maxIter`
  or a smaller `step`.
- Post-peak `toJSON()` / `saveBinary()` snapshots save the direction state; after restoring, a newly created `ArcLength` continues along the original branch (if an old snapshot lacks the direction field,
  the first-step direction is unknown and it may snap back).
- Suited to softening / limit-point pushover (`r.time` rises then falls); near the limit point, some sampling / many free dofs / numerically zero tangent may cause
  the solve to report `singular`; sampling with a finite `Δs` usually passes smoothly.

## `MinUnbalDispNorm` (adaptive load step)

```js
import { MinUnbalDispNorm, NewtonRaphson } from "fea.js";

const a = m.analysis("static", {
  integrator: new MinUnbalDispNorm({ dlambda1: 0.05, Jd: 5, minLambda: 1e-8, maxLambda: 0.3 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});
a.run(15);   // each step t += Δλ; the next Δλ adapts from the previous step's iteration count k
```

| Option | Default | Description |
|---|---|---|
| `dlambda1` | — | First-step load increment (nonzero finite; negative values allowed → preserves direction) |
| `Jd` | `5` | Target iteration count (integer `>= 1`) |
| `minLambda` | `1e-8` | Lower bound on the increment magnitude (`> 0`) |
| `maxLambda` | `1e6` | Upper bound on the increment magnitude (`>= minLambda`) |

- Each step applies `P(t_new)` with `t_new = t + Δλ` and solves equilibrium with load-control-style Newton; convergence criterion `‖αΔu‖₂ < tol`
  (`NormDispIncr`), `r.norms` records the final norm (existing Newton: `‖Δu‖₂`, the four new algorithms: `‖αΔu‖₂`; diaphragm path:
  `‖T αΔu_r‖₂`).
- The algorithm must be a nonlinear algorithm (`NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` /
  `KrylovNewton`; defaults to `NewtonRaphson` when unspecified; explicit `new Linear()` → `badArgs`, rejected when `analysis(...)` is constructed).
- After a successful step: `Δλ_next = sign(Δλ) · clamp(|Δλ| · Jd / max(k, 1), minLambda, maxLambda)`, where `k` = iteration count of that step
  (more iterations shrink the step, fewer grow it). **The first step is fixed at `dlambda1` (not clipped); `minLambda` / `maxLambda` only bound subsequent steps**.
- Note that the `NormDispIncr` criterion uses the displacement increment rather than the residual: if `tol` is too loose or `ModifiedNewton` reuses an old tangent, the residual may still be large while convergence is declared,
  and the iteration-count-based step adaptation then enlarges the next step; moreover it is an **absolute displacement-scale** criterion, so stiff / small-displacement models (e.g. `E=1e12`, default
  `tol=1e-10`, measured `‖Δu‖=2e-12` but residual `0.95`) may falsely converge — tighten `tol` relative to the displacement scale (≤1e-9 or smaller) and diagnose with the residual.
- Adaptive state persists across `run(1)` calls; a new `analysis(...)` restarts from `dlambda1`; snapshots do not save the adaptive state.
- Supports `rigidDiaphragm` / `equalDOF` / `rigidLink`; non-convergence / singularity → rollback (displacements / materials / `time` unchanged) and throws; continue with a smaller `dlambda1`.

## Algorithm `algorithm`

| Class | Description |
|---|---|
| `new Linear()` | One solve, no iteration (exact only for linear problems) |
| `new NewtonRaphson({ tol?, maxIter? })` | Full Newton: recomputes the tangent stiffness every iteration; converges when `‖Δu‖₂ < tol` (default `tol = 1e-10`, `maxIter = 30`) |
| `new ModifiedNewton({ tol?, maxIter? })` | Modified Newton: reuses the first iteration's tangent within a step (defaults as above) |
| `new NewtonLineSearch({ tol?, maxIter?, eta?, minAlpha? })` | Newton direction + Armijo backtracking (non-monotone reference from the last 10 residual norms); default `eta=0.5`, `minAlpha=1e-4` |
| `new Broyden({ tol?, maxIter? })` | Good Broyden inverse update; resets each step to the current tangent inverse `H₀=K_t⁻¹`, tangent not reassembled within the step |
| `new BFGS({ tol?, maxIter? })` | BFGS inverse Hessian update; resets each step to the current tangent inverse; supports the nonsymmetric augmented systems of displacement control / arc length |
| `new KrylovNewton({ tol?, maxIter?, maxDim? })` | Newton direction + Anderson(m) type-II acceleration; default `maxDim=4` (integer `1..=8`) |

- The 6 nonlinear algorithms default to `tol = 1e-10`, `maxIter = 30`; `NewtonLineSearch`'s `eta` / `minAlpha` must lie in `(0,1)`; `KrylovNewton`'s `maxDim` must be an integer in `1..=8`.
- The convergence criterion for `LoadControl` / `MinUnbalDispNorm` is `‖αΔu‖₂ < tol` (`NormDispIncr`; diaphragm path `‖T αΔu_r‖₂`);
  for `DisplacementControl` it is the residual `‖R_free‖₂ < tol`; `ArcLength` supports only `NewtonRaphson` / `ModifiedNewton`
  (the four new algorithms + `ArcLength` → `badArgs`). `r.norms` records the corresponding final norm: `LoadControl` / `MinUnbalDispNorm`
  use `‖αΔu‖₂` (existing Newton: `‖Δu‖₂`), `DisplacementControl` / `ArcLength` use `‖R_free‖₂`.
- Constructor options `null` / `undefined` are treated as omitted, taking the defaults (e.g. `{ eta: null }` → 0.5); invalid types such as strings → `badArgs`.
- Exceeding `maxIter` without convergence → `FeaError("convergence")` (`err.code`; `err.message` contains the algorithm name); displacements/materials/`time` roll back to the previous converged step.
- Nonlinear materials (`Steel01` / `Steel02` / `Concrete01` / `Concrete02` / `ElasticPP` / fiber section beam-columns) must be paired with a nonlinear iterative algorithm; `Linear` performs only one solve and cannot track yielding.
- The four new algorithms are for static analysis only; `analysis("transient", { dt, algorithm: new KrylovNewton() })` etc. → `unimplemented`.
- Measured reference: Concrete01 1-DOF softening `LoadControl 0.5×8`: NLS/Krylov `[4×8]`, Broyden/BFGS `[4,4,4,5,5,5,5,5]`; BoucWen `n=10` single step `P=970`: Newton 10 iterations, **KrylovNewton 9** (with `maxIter=9` Newton fails, KrylovNewton succeeds); `NewtonLineSearch` is more stable in non-convex softening regions, but with too large a step it may take more iterations than Newton and is not a universal replacement. On the single model scanned, no case of "Newton fails while NLS succeeds" was observed, but a 3×2 mesh Steel01 (`load=20, step=1, maxIter=100`, 5 steps) is a stable counterexample: Newton fails (`NormDispIncr iter=100 norm=8.781189e-1`), NLS succeeds `[2,5,5,3,2]`, Broyden/BFGS/Krylov also succeed, final-state difference ≤3.55e-15.

## `Analysis.run(steps)`

```js
const res = a.run(1);   // run 1 step
// { ok: true, steps: 1, iterations: [2], time: 2 }
```

- Runs `steps` consecutive steps with the current integrator / algorithm; if any step fails → throws `FeaError` (`convergence` / `singular` / `nonFinite` …) and later steps are not executed.
- `iterations`: iteration counts of each step in this `run` (`[1]` for `Linear`); `norms`: final convergence-test norm of each step.
- If `a.run(n)` fails mid-way, the already successful steps still count in `a.iterations()` / `a.testNorms()` (consistent with recorders), while the failed step does not.
- `time`: pseudo-time / load factor at the end.

## Failure and rollback

Any failure (non-convergence, singular solve, state determination error) will:

1. **Roll back** nodal displacements, material/section state, `time`, and **all element query results** (`basicForce()` / `basicDeformation()` / `force()` / `sectionForce()` / `sectionDeformation()` / `axialForce()` / `stress()` / `strain()`) **to the previous converged step**;
2. Throw `FeaError`;
3. Leave the model at "the last converged step", so you can keep calling `a.run(...)` (with a smaller step / more iterations) to continue.

## Dynamic time history (`"transient"`)

```js
const a = m.analysis("transient", {
  dt: 0.05,                                              // required: time step (> 0)
  integrator: new Newmark({ gamma: 0.5, beta: 0.25 }),   // may be omitted (default average-acceleration method)
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),  // may be omitted (default Linear)
});
const r = a.run(1);      // 1 step: t += dt
```

| Entry point | Description |
|---|---|
| `new Newmark({ gamma?, beta? })` | Default `gamma = 0.5, beta = 0.25` (average acceleration); `beta > 0`, `gamma ≥ 0` |
| `new HHT({ alpha? })` | HHT-α; `alpha ∈ [0, 1]` default `0.9` (`alpha = 1` ≡ Newmark average acceleration, smaller = stronger numerical damping); `γ = 1.5 − alpha`, `β = (2 − alpha)²/4` |
| `new TRBDF2()` | TRBDF2 (no options); alternates full "trapezoidal = Newmark(0.5, 0.25)" steps with "BDF2" |
| `new GeneralizedAlpha({ rhoInf?, alphaM?, alphaF?, gamma?, beta? })` | Generalized-α (Chung–Hulbert 1993). Default `rhoInf = 1` (`alphaM = alphaF = 0.5, gamma = 0.5, beta = 0.25`, equivalent to `Newmark(0.5, 0.25)` for linear problems, not equivalent for nonlinear); `rhoInf ∈ [0, 1]` → `α_m = (2ρ−1)/(ρ+1)`, `α_f = ρ/(ρ+1)`, `γ = 1/2 − α_m + α_f`, `β = (1 − α_m + α_f)²/4`; or give the pair `alphaM ∈ [-1, 0.5]`, `alphaF ∈ [0, 0.5]`, `alphaM ≤ alphaF` (giving both with `rhoInf` → `badArgs`; the `rhoInf` getter back-computes `(1+alphaM)/(2−alphaM)` and validates consistency; when only `gamma/beta` are given `rhoInf=1`); explicit `gamma/beta` must satisfy `γ ≥ 1/2 − α_m + α_f` and `β ≥ (γ + 1/2)²/4`. `rhoInf = 0` gives the strongest high-frequency dissipation, `0.8` is a common compromise; `null`/`undefined` take the default, unknown keys → `badArgs`; the first-step `t=0` `a_0` is solved only in the subspace of free dofs with mass (zero-mass free dofs have `a_0=0`, singular reduced system → `badArgs`) |
| `new ExplicitDifference()` | Central-difference explicit (no options; `null`/`undefined`/`{}` accepted; unknown keys → `badArgs`). Requires **diagonal/lumped mass** (first merge triples at the same location, off-diagonal `|M_ij| > 1e-12·max|M_kk|` → `badArgs`, rotational lumped-mass rounding noise tolerated; free-dof mass `> 0`), **only `alphaM` mass-proportional damping** (`betaK`/`betaKinit`/`betaKcomm` nonzero → `badArgs`); conditionally stable `ω_max·dt < 2` (does not adjust `dt` automatically; `dt > 2/ω_max` diverges; `dt = 2/ω_max` is the neutral-stability boundary: for `v0=0` bounded alternating, for `v0≠0` bounded linear drift; beyond critical up to non-finite → `nonFinite`) |
| `n.mass({ ux?, uy?, … })` | Nodal **diagonal mass** (dofs not given = 0) |
| `m.rayleigh({ alphaM?, betaK?, betaKinit?, betaKcomm? })` | `C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c` (`K_t` current tangent, `K_0` segment-start tangent, `K_c` previous converged step's tangent; all 4 terms default 0 and must be `≥ 0`; calling resets `K_0`/`K_c` to start a new segment and clears modal damping) |
| `m.modalDamping({ ratios: [[mode, zeta], ...] })` | Damping ratios per mode: `C_modal = M Φ diag(2 ζ_i ω_i) Φᵀ M` (free dofs; `Φ`/`ω` come from the first `max_mode+1` M-normalized modes of the tangent `K` and mass `M` at call time, same source as `eigen`, read-only). `ratios` non-empty, `mode` 0-based integer, duplicate modes rejected, `0 ≤ ζ < 1`, `mode < number of free dofs`; `K` not positive definite / `M` all zero / no free dofs → `badArgs`; mutually exclusive with `m.rayleigh` (the later setting wins; a successful set clears the 4 Rayleigh terms and `K_0`/`K_c`); `rigidDiaphragm` → `unimplemented`; supported only by `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` (`ExplicitDifference` → `badArgs`, also checked in `run(0)`); while enabled `toJSON()` / `saveBinary()` → `unimplemented` (message contains `modal damping`); `C_modal` is dense (`O(n_free²)`) → small-to-medium models |
| `m.clearModalDamping()` | Clears modal damping, back to the default undamped state (snapshots and the explicit integrator are available again) |
| `n.vel()` / `n.accel()` | Velocity / acceleration (most recently committed values) |
| `res.time` of `a.run(steps)` | End time (each step `+ dt`) |

- Equations of motion: `M·a + C·v + f_int(u) = P(t)`, each step `t_new = time + dt`, load evaluated as `P(t_new)`
  (`ConstantSeries` constant; `LinearSeries` → step k load ∝ k·dt).
- Per step: Newmark recurrence → solve `K_eff = K_t + a0·M + a1·C` (`a0 = 1/(β·dt²)`, `a1 = γ/(β·dt)`) → after convergence write back `vel` / `accel` and commit.
  The `Linear` algorithm solves in one step (exact for linear problems); `NewtonRaphson` / `ModifiedNewton` iterate until `‖Δu‖₂ < tol`.
- Any failure (non-convergence / singular / state error) → throws `FeaError` and rolls back: nodal displacements/velocities/accelerations, material and section state, element query results, and time all return to the previous converged step.
- Mass matrix `M` = nodal diagonal mass (`node.mass`) + element mass (`rho` and `consistent` of `Truss` / `ElasticBeamColumn2D` / `ElasticBeamColumn3D` / `DispBeamColumn2D` / `ForceBeamColumn2D`, `m = rho·A·L`, fiber beams `A = Σ fiber A`). Rayleigh damping `C = αM·M + βK·K` acts on the total `M`.
- HHT-α: `M a_{n+1} + [alpha·C v_{n+1} + (1−alpha)·C v_n] + [alpha·f_{n+1} + (1−alpha)·f_n] = alpha·P_{n+1} + (1−alpha)·P_n` (`f_n` assembled at the start of the step; reactions from the final state `f_int + M a + C v − P_{n+1}`).
- TRBDF2: step 1 (and after a change in `dt` / `time = 0`) performs a full trapezoidal step; the next step performs BDF2: `u_{n+1} = (4/3)u_n − (1/3)u_{n−1} + (2/3)dt·v_{n+1}`, `v_{n+1} = (4/3)v_n − (1/3)v_{n−1} + (2/3)dt·a_{n+1}` (`k_h = 3/(2dt)`, `K_eff = K_t + k_h² M + k_h C`), then alternates. Odd/even state and history persist across `a.run` calls; failed steps do not advance; inserting steps of another integrator in between restarts from trapezoidal.
- GeneralizedAlpha: `M a_{n+1−α_m} + C v_{n+1−α_f} + f_int(u_{n+1−α_f}) = (1−α_f)P_{n+1} + α_f P_n`, `a_{n+1−α_m}=(1−α_m)a_{n+1}+α_m a_n`, `v_{n+1−α_f}=(1−α_f)v_{n+1}+α_f v_n`, `u_{n+1−α_f}=(1−α_f)u_{n+1}+α_f u_n`; Newmark kinematics (`γ, β`); `K_eff = (1−α_m)/(βdt²)·M + (1−α_f)·[(1 + βK·γ/(βdt))K_t + (βKinit·K_0 + βKcomm·K_c)·γ/(βdt) + αM·γ/(βdt)·M]` (`K_t` evaluated at `u_{n+1−α_f}`; Rayleigh 4-term weights); the first step (`t = 0`) automatically determines `a_0 = M⁻¹(P_0 − C v_0 − f_int(u_0))` from `t = 0` equilibrium (solved only in the subspace of free dofs with mass; zero-mass free dofs have `a_0=0`, singular reduced system → `badArgs`); reactions from the final state `f_int + M a + C v − P_{n+1}`. For `rhoInf = 0`, at Ω = 2 the spectral radius is about `0.7071`; for `rhoInf = 0.5`, at Ω = 1 / 2 / 10 the spectral radii are `0.9893127860 / 0.9371323065 / 0.6825284215`; `rhoInf = 1` has no high-frequency dissipation.
- ExplicitDifference: `a_n = M⁻¹(P_n − f_n) − αM v_n`, Taylor start `u_{n−1} = u_n − dt·v_n + ½dt²·a_n`, `u_{n+1} = 2u_n − u_{n−1} + dt²·a_n`; `A_{n+1} = M⁻¹(P_{n+1} − f_{n+1})`, `v_{n+1} = (v_n + ½dt(a_n + A_{n+1}))/(1 + ½αM·dt)`, `a_{n+1} = A_{n+1} − αM v_{n+1}`. **External load timing**: displacement advancement uses `P(t_n)` (first step includes `P(0)`; unlike other transient integrators which use `P(t_{n+1})`), while velocity/acceleration use `P(t_{n+1})`. `iterations = [1]`, `norms = [0]`; `Linear` / `NewtonRaphson` / `ModifiedNewton` may be passed but iteration is skipped. Mass/damping validation runs already in `run(0)` (off-diagonal check first merges triples, threshold `1e-12·max|M_kk|`); conditionally stable `dt < 2/ω_max`, `dt > 2/ω_max` diverges exponentially, `dt = 2/ω_max` is the neutral-stability boundary (undamped eigenvalues `±i`, bounded alternating / linear drift); no cross-step history (`u_{n−1}` is rebuilt by Taylor each step), snapshot restore continuation is consistent.
- Element mass supported: `Truss`, `ElasticBeamColumn2D`, `ElasticBeamColumn3D`, `DispBeamColumn2D`, `ForceBeamColumn2D` (`rho` + `consistent`); `ZeroLengthSection` is a zero-length element with no distributed mass (inertia comes from nodal mass and adjacent element mass).
- Modal damping: `C_modal = M Φ diag(2 ζ_i ω_i) Φᵀ M` (`ΦᵀMΦ = I` → `ΦᵀC_modalΦ = diag(2 ζ_i ω_i)`, symmetric positive semi-definite, rank ≤ number of specified modes; fixed dof rows/columns are 0). The tangent `K_eff` includes `w·a1·C_modal` (Newmark family: `w = 1` / HHT `w = alpha`), `k_h·C_modal` (TRBDF2 BDF2, `k_h = 3/(2dt)`), `(1−α_f)·a1·C_modal` (GeneralizedAlpha); the residual/reaction term `C v` and the GA first-step `a_0 = M⁻¹(P_0 − C v_0 − f_int(u_0))` likewise include `C_modal`; all solver types work. `ExplicitDifference` is not supported (`badArgs`, message contains `ExplicitDifference does not support modal damping`); `Φ`/`ω` are tied to the tangent **at call time** (not updated automatically after material yielding / element changes; call `m.modalDamping` again); while modal damping is active, snapshots `toJSON()` / `saveBinary()` are rejected (`unimplemented`, message contains `modal damping`), restored by `clearModalDamping()`; mutually exclusive with `m.rayleigh` (the later setting wins); after `set + clear`, `toJSON()` is bit-for-bit identical.

## Ground-motion excitation and time-history series

```js
import { Path, Trig } from "fea.js";

const ag = new Path({ dt: 0.05, values: [0, 1, 2, 1, 0, -1], factor: 2 });   // a_g(t) = 2·v(t)
m.uniformExcitation({ direction: "ux", series: ag });   // direction: 1..ndm or "ux"/"uy"/"uz"
m.loadConst({ time: 0 });        // freeze current load factors and reset time to 0
m.setTime(2.0);                  // change time only (frozen loads unchanged)
```

| Entry point | Description |
|---|---|
| `new Path({ dt, values, factor?, startTime?, useLast? })` | Piecewise-linear series: `t < startTime` → 0; linear interpolation inside; `t ≥ startTime+(n−1)·dt` → `useLast ? last value : 0` (default endpoint is also 0); result ×`factor` |
| `new Trig({ tStart, tEnd, period, factor?, shift?, zeroShift? })` | Sinusoidal series: inside the window `[tStart, tEnd]`, `zeroShift + factor·sin(2π(t−tStart)/period + φ)`, `φ = shift − (period/2π)·arcsin(zeroShift/factor)`; 0 outside the window |
| `m.uniformExcitation({ direction, series })` | Ground-motion excitation: effective load `P_eff(t) = −a_g(t)·(M·r_dir)` (`M` = nodal + element mass; `a_g(t) = series.factor_at(t)`). `direction`: `1..ndm` or `"ux"`/`"uy"`/`"uz"`; multiple excitations may be superposed |
| `m.loadConst(opts?)` | Freezes the Plain / UniformExcitation patterns that exist at call time (`loadConst()` does not change `time`; `{ time }` also resets `time`); patterns added afterwards are not frozen |
| `m.setTime(t)` | Directly sets `time = t` |

## Reading results

| Call | Description |
|---|---|
| `node.disp()` | Nodal displacement `Float64Array(ndf)` (most recent commit) |
| `m.reactions()` | Full-length reactions `Float64Array(n_nodes·ndf)`; fixed dofs are support reactions, free dofs ≈ 0; with a rigid diaphragm it is `f_int − P` (constrained slave dofs are constraint reactions, the master node's corresponding dof is the sum of slave constraint forces) |
| `el.axialForce()` / `el.force()` / `el.basicForce()` / `el.basicDeformation()` / `el.sectionForce()` / `el.sectionDeformation()` | Element queries, see [Elements and Sections](/en/guide/elements) |
| `m.systemMatrix()` | Global tangent stiffness of the current state (COO triples, constraints not eliminated); `m.systemMatrix({ binary: true })` → `ArrayBuffer` (COO little-endian: `u32 n \| u32 nnz \| f64 values[nnz] \| u32 rows[nnz] \| u32 cols[nnz]`, total length `8 + 16·nnz`) |
| `m.massMatrix()` | Global mass matrix `M` (COO triples, same shape as `systemMatrix()`; nodal mass + element mass); `m.massMatrix({ binary: true })` → `ArrayBuffer` (same layout) |
| `a.iterations()` | Iteration count of each successful step since creation (`number[]`, accumulated across multiple `run` calls) |
| `res.norms` | Final convergence-test norm of each step in this `run` (transient / load control or adaptive step + existing Newton = `‖Δu‖₂`; + the four new algorithms = `‖αΔu‖₂` (diaphragm path `‖T αΔu_r‖₂`); static `Linear` = that step's `‖u_free‖₂`; displacement control and arc length = residual `‖R_free‖₂`) |
| `a.testNorms()` | Convergence norm of each successful step since creation (accumulated; definition same as `res.norms`) |
| `a.time` | Current model time |
| `res.time` | Current pseudo-time / load factor |
| `m.envelopeRecorder(opts)` | Envelope recorder: options/validation same as `recorder` (including new element fields/components and `every`); every `every` successful steps it updates `max()`/`min()`/`absMax()` + `maxTime()`/`minTime()`/`absMaxTime()` (first occurrence; no samples → `NaN`; NaN samples count toward `length` but do not participate in extremes) · `length` (number of samples) · `every` · `stepsSinceRecord` · `clear()` (clears and resets phase) |

## Diagnostics and recording (recorder)

```js
const rDisp = m.recorder({ node: n2, dof: "ux" });                    // response defaults to "disp"
const rVel  = m.recorder({ node: n2, dof: "ux", response: "vel" });   // "disp" | "vel" | "accel" | "reaction"
const rAx   = m.recorder({ element: el, field: "axialForce" });       // scalar
const rBf1  = m.recorder({ element: el, field: "basicForce", component: 1 }); // component 0-based
const rStr  = m.recorder({ element: quad, field: "stress", component: 0 });
// multi-node/multi-dof vector: nodes outer × dofs inner; width = nodes.length * dofs.length
const rVec  = m.recorder({ nodes: [n2, n3], dofs: ["ux", "uy"] });
rVec.width;      // 4 (1 for scalar recorders); sample s channel c = values[s*width + c]
rVec.toCSV();    // "time,c0,c1,c2,c3\n..."; width=1 still "time,value\n..."
// m.envelopeRecorder({ nodes: [n2], dofs: [1] }) → FeaError("badArgs") (envelope does not support vectors)

// File sink (Node entry dist/index.js only): on creation overwrites the initial file (header only);
// after each successful a.run(...) synchronously overwrites the full current content rec.toCSV(); run throwing does not refresh; sink is not in snapshots
const rSink = m.recorder({ node: n2, dof: "ux", sink: "out/ux.csv" });              // string = { path, format: "csv" }
const rSink2 = m.recorder({ node: n2, dof: "uy", sink: { path: "out/uy.txt", format: "text" } });
rSink.flushSink();        // manually rewrite the full current content (no-op without a sink)
// m.envelopeRecorder({ ..., sink }) → FeaError("badArgs") (Envelope has no CSV/text export)
// browser entry with sink → FeaError("badArgs") (Node entry only), and does not import node:fs
// element field: axialForce | basicForce | basicDeformation | sectionForce | sectionDeformation | stress | strain
// sampling timer: every = positive integer interval (default 1 = record every successful step; sample at the every-th, 2·every… successful step)
const rSlow = m.recorder({ node: n2, dof: "ux", every: 2 });
const eSlow = m.envelopeRecorder({ node: n2, dof: "ux", every: 3 });

a.run(10);
rDisp.length;        // 10 (one per successful step; failed steps not counted)
rDisp.values();      // Float64Array(10)
rDisp.times();       // Float64Array(10) — time after each step
rDisp.toCSV();       // "time,value\n…"
rDisp.clear();       // clear history and reset phase (every unchanged; recording continues)
rSlow.length;        // 5 (every=2 → steps 2,4,6,8,10)
rSlow.every;         // 2
rSlow.stepsSinceRecord; // 0..every-1

// Envelope recorder: keeps only extremes and first-occurrence times
const eUx = m.envelopeRecorder({ node: n2, dof: "ux" });
eUx.max(); eUx.maxTime(); eUx.min(); eUx.minTime(); eUx.absMax(); eUx.absMaxTime();
eUx.length; eUx.clear();

// Binary matrix export: { binary: true } → ArrayBuffer (COO little-endian)
const kbuf = m.systemMatrix({ binary: true });
const nnz = new DataView(kbuf).getUint32(4, true);
const kvals = new Float64Array(kbuf, 8, nnz);
```

- Recording happens after each successful step completes (state committed, time updated); `disp`/`vel`/`accel`/`reaction` read the node's committed state, element fields read that `Element`'s response (the `component`-th component, 0-based, in the flattened order of `basicForce()` / `sectionForce()` / `stress()` etc.). `every` (default 1) is the sampling interval: each recorder counts independently and samples once every `every` successful steps (the `every`-th, `2·every`… successful step); failed steps and `run(0)` do not advance the phase; `every` must be an integer in `1..=4294967295` (`null`/`undefined` default 1; `NaN`/±Infinity → `nonFinite`, other invalid → `badArgs`).
- Vector recorders (`{ nodes, dofs, response?, every? }`): `nodes` is a non-empty array of `Node` handles, `dofs` a non-empty array of 1-based integers or dof names (input order preserved, duplicates allowed); `width = nodes.length*dofs.length`; `values` is flat (`values.length == times.length*width`), sample s channel c = `values[s*width + c]` (`c = node index * dofs.length + dof index`); cannot be mixed with `node`/`dof`/`element`/`field`/`component`; only `recorder` supports vectors, `envelopeRecorder` returns `badArgs` for `{ nodes, dofs }`.
- `dof` may be a dof name (`"ux"`/`"uy"`/`"rz"`…) or a 1-based index; choose one of node scalar, vector, or element recording; options are strictly validated (unknown keys / unknown fields / `component` outside non-negative integers / invalid `every` → `badArgs`; optional fields `null`/`undefined` are treated as omitted, and node `component:null`/`field:null`/`response:null` as not given); if the element does not support the field or `component` is out of range, `badArgs` at creation (message contains element tag/field/component); the legacy `{ element, field: "axialForce" }` (`component` omitted/`null`/0) still returns `unimplemented` for elements that do not support axial force; during recording a missing/short response records `NaN` (counted by envelopes but not participating in extremes).
- Snapshots: `toJSON()` / `saveBinary()` preserve recorder specs and history, envelope state and sampling phase (`recorders[{spec, every, stepsSinceRecord, times, values}]`, `envelopes[{spec, every, stepsSinceRecord, count, max, maxTime, min, minTime, absMax, absMaxTime}]`; vector spec `spec = {kind:"nodeSet", nodes:[tag...], dofs:[0-based...], response}`, `values` flat with length = `times.length*width` (scalar `width=1`); old snapshots missing fields are compatible as empty lists / `every=1`, `stepsSinceRecord=0`; mid-way snapshot restore continues sampling from the saved phase, byte-for-byte identical to a continuous run); recorder sample values `NaN`/`±Infinity` are encoded as the strings `"NaN"`/`"Infinity"`/`"-Infinity"`; envelope extremes/times must be either all `NaN` or all finite (`±Infinity` with `count>0` is rejected), and validate `max>=min`, self-consistency of `absMax` and times, and validity of `every`/`stepsSinceRecord` (otherwise `fromJSON`/`loadBinary` itself returns `badArgs`).

## Modal and response spectrum (`eigen` / `responseSpectrum`)

```js
const eig = m.eigen(3);                 // { numModes, eigenvalues, frequencies, periods, modeShapes }
const rs = m.responseSpectrum({
  spectrum: [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]], // [T (s), Sa (m/s²)]; piecewise linear, constant endpoint values outside range
  direction: 0,          // required: 0-based per-node dof index (ux=0, uy=1, rz=2)
  numModes: 3,           // optional: default min(number of free dofs, 6)
  combine: "CQC",        // optional: default "SRSS"
  damping: 0.05,         // optional: default 0.05 (used by CQC)
});
rs.combined.displacements; // Float64Array(n_nodes × ndf), fixed dofs = 0
rs.combined.baseShear;     // combined base shear
rs.modes[0];               // { mode, eigenvalue, omega, frequency, period, participationFactor,
                           //   effectiveModalMass, massRatio, spectralAccel, spectralDisp, spectralVel, baseShear }
rs.modeCorrelation;        // number[][]：ρ matrix for CQC; identity for SRSS
```

- Based on `m.eigen` modes (current tangent `K` + nodal/element mass `M`, M-normalized mode shapes): `Γ_i = φ_iᵀ M r`, `M_eff_i = Γ_i²`, `M_tot = rᵀ M r` (free dof subspace), `Sa_i = interp(T_i)`, `Sd_i = Sa_i/ω_i²`, `Sv_i = Sa_i/ω_i`, `u_i = Γ_i φ_i Sd_i`, `V_i = M_eff_i Sa_i`; then SRSS or CQC combination (Der Kiureghian 1981, equal damping `ρ_ik = 8ζ²(1+r)r^{3/2}/((1−r²)²+4ζ²r(1+r)²)`, `r=ω_i/ω_k`).
- Does not modify model state: `toJSON()` is bit-for-bit identical before and after the call; it can be called at any time and followed by `analysis(...).run()`.
- Errors: invalid spectrum / unknown keys / `direction` out of range / `numModes` out of range / `damping` not in `(0,1)` / no mass in that direction (`M_tot<=0`) → `badArgs`; non-finite → `nonFinite`; `eigen` errors pass through (`K` not positive definite → `badArgs`, `M` all zero / insufficient positive eigenvalues → `badArgs`, `rigidDiaphragm` → `unimplemented`).
- Limitations: linear-elastic current tangent only; single-direction influence vector; equal-damping CQC; combines only displacements and base shear. See [`api-model`](/en/guide/model) and the example `examples/response_spectrum.js`.

## Error quick reference

| Call | Error code |
|---|---|
| `m.analysis("transient")` (missing `dt`) | `badArgs` |
| `m.analysis("static", { dt: 0.1 })` | `badArgs` (`dt` is for transient only) |
| `new Newmark({ beta: 0 })` | `badArgs` |
| `new HHT({ alpha: 1.5 })` / `new HHT({ alpha: NaN })` / `new TRBDF2({ alpha: 1 })` | `badArgs` / `nonFinite` / `badArgs` |
| `new GeneralizedAlpha({ rhoInf: -0.1 })` / `{ rhoInf: 0.8, alphaM: 0, alphaF: 0.3 }` / `{ alphaM: 0 }` / `{ rhoInf: NaN }` | `badArgs` / `badArgs` / `badArgs` / `nonFinite` |
| `m.analysis("transient", { dt: 0.1, integrator: { kind: "GeneralizedAlpha", rhoInf: 0.8 } })` (bare object) | `badArgs` (all five transient integrators must be `new` instances; message contains `instance`) |
| `new ExplicitDifference({ any: 1 })` etc. constructor unknown keys / consistent mass (off-diagonal) / zero free-dof mass / nonzero `betaK` damping | `badArgs` (message contains `diagonal/lumped mass` / `mass` / `mass-proportional damping only`); rotational lumped-mass beams θ=0/π/4/0.3/1.2 pass |
| `ExplicitDifference` supercritical `dt` (e.g. `ω = 10, dt = 0.3`) | diverges; eventually non-finite → `nonFinite` (`conditionally stable`) and rolls back; `dt = 2/ω_max` is the neutral-stability boundary (bounded alternating / linear drift) |
| after `m.rigidDiaphragm` / `m.equalDOF` / `m.rigidLink`, `analysis("transient").run(0)` / `run(1)` | `unimplemented` (`run(0)` consistent with `run(1)`; same for all five transient integrators) |
| `m.equalDOF` / `m.rigidLink` invalid arguments (missing / non-Node handle / `dofs` non-array·empty·non-integer·out of range / unknown `type` / duplicate slave dof / `"beam"` with `ndf=2`) | `badArgs` (`dofs` element `NaN`/±Infinity → `nonFinite`) |
| `m.analysis("static", { integrator: new HHT() })` | `badArgs` (transient integrators cannot be used for static) |
| `m.rayleigh({ betaKinit: -1 })` | `badArgs` |
| `m.modalDamping({ ratios: [] })` / duplicate mode / `ζ<0` / `ζ≥1` / `mode` out of range / unknown key / `ratios` missing | `badArgs` |
| `m.modalDamping({ ratios: [[0, NaN]] })` / `[[Infinity, 0.05]]` | `nonFinite` |
| `m.modalDamping({ ratios: [[0, 0.05]] })` (`K` not positive definite / mechanism, `M` all zero, no free dofs) | `badArgs` (message contains `not positive definite` etc.) |
| `m.modalDamping(...)` with `rigidDiaphragm` / `equalDOF` / `rigidLink` | `unimplemented` (message contains `rigidDiaphragm`) |
| while modal damping is active, `analysis("transient", { integrator: new ExplicitDifference() }).run(0)` / `run(1)` | `badArgs` (message contains `ExplicitDifference does not support modal damping`; restored after `m.rayleigh(...)`) |
| while modal damping is active, `m.toJSON()` / `m.saveBinary()` | `unimplemented` (message contains `modal damping`; restored after `m.clearModalDamping()`) |
| `m.analysis("static", { solver: "nope" })` | `badArgs` |
| `m.analysis("static", { algorithm: { kind: "KrylovNewton" } })` (bare object) | `unimplemented` (must use `new KrylovNewton(...)`) |
| `m.analysis("transient", { dt: 0.1, algorithm: new KrylovNewton() })` | `unimplemented` (the four new algorithms are static only) |
| `new NewtonLineSearch({ tol: 0 })` / `{ eta: 1 }` / `{ minAlpha: 0 }` / `{ maxIter: 0 }` | `badArgs` |
| `new Broyden({ tol: NaN })` / `new BFGS({ maxIter: 0 })` / `new KrylovNewton({ maxDim: 9 })` | `nonFinite` / `badArgs` / `badArgs` |
| `m.analysis("static", { bogus: 1 })` | `badArgs` (unknown option) |
| `m.analysis("static", { numberer: "rcm" })` / `{ constraints: "plain" }` | `unimplemented` |
| `new LoadControl({ stepSize: 0 })` / `{ stepSize: NaN }` | `badArgs` / `nonFinite` |
| `new ArcLength({ step: 0 })` / `{ step: NaN }` / missing `step` | `badArgs` / `nonFinite` / `badArgs` |
| `ArcLength` + `Linear` algorithm / only `ConstantSeries` / no load / `Path` frozen segment | `badArgs` |
| `ArcLength` + `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` | `badArgs` (rejected at `analysis` construction / `run(0)` / `run(1)`: `ArcLength supports only NewtonRaphson/ModifiedNewton`) |
| `ArcLength` + `rigidDiaphragm` / `equalDOF` / `rigidLink` | `unimplemented` (also checked in `run(0)`) |
| `new MinUnbalDispNorm({})` / `dlambda1: 0` / `Jd: 0` or fractional / `minLambda <= 0` / `minLambda > maxLambda` | `badArgs` |
| `MinUnbalDispNorm` parameters `NaN`/`Inf` | `nonFinite` |
| `MinUnbalDispNorm` + `Linear` algorithm | `badArgs` (rejected at `analysis` construction / `run(0)` / `run(1)`) |
| `a.run(1)` (under-constrained) | `singular` |
| `a.run(1)` (Newton / DC non-convergence) | `convergence` (and rolls back to the previous converged step) |
| `m.rigidDiaphragm` non-coplanar / duplicate slave / master mixed into slaves / invalid direction | `badArgs` (non-coplanar message contains `plane`) |
| `m.rigidDiaphragm` constrained slave dof already fixed | `badArgs` (at `run` time) |
| after `m.rigidDiaphragm`, `transient` or `DisplacementControl` | `unimplemented` |
| `ShellMITC4` model `ndm≠3` or `ndf≠6`; concave/self-intersecting/degenerate geometry | `badArgs` |
| `p.eleLoad(shell, { type: "surfaceLoad", face: 2, … })` (or `edge:0` / giving both) | `badArgs` |
| `new ElasticMembranePlateSection({ E: 0, … })` / NaN parameters | `badArgs` / `nonFinite` |
| `new ShellMITC4({ nodes, section: hand-written object })` | `badArgs` |
