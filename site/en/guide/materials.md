# Materials

Material objects are **reusable specifications**: the same instance can be passed to multiple elements / multiple patches or layers of a section (each keeps its own independent state evolution internally).

```js
import { Elastic, ElasticIsotropic, ElasticMembranePlateSection, Steel01, Steel02, ElasticPP, Concrete01, Concrete02, Concrete04, BoucWen } from "fea.js";
```

Conventions shared by all materials:

- All parameters must be finite numbers: `NaN` / `Infinity` → `FeaError("nonFinite")`; out of range → `FeaError("badArgs")`.
- Every class has a `kind` getter (e.g. `"Steel01"`) and read-only getters for each parameter field.
- Uniaxial materials (`Elastic` / `Steel01` / `Steel02` / `ElasticPP` / `Concrete01` / `Concrete02` / `Concrete04` / `BoucWen`) can be the `material` of a `Truss`, and also the `material` of a `FiberSection`'s `RectPatch` / `CircPatch` / `StraightLayer`.
- Continuum materials (`ElasticIsotropic`) are the `material` of `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` (see [Elements](/en/guide/elements)).
- The shell section (`ElasticMembranePlateSection`) is the `section` of `ShellMITC4` (see [Elements](/en/guide/elements)).

---

## `Elastic` — linear elastic

```js
new Elastic({ E: 29000 });
```

| Option | Constraint | Description |
|---|---|---|
| `E` | `> 0` | Modulus of elasticity |

`σ = E·ε`; the tangent is always `E`.

## `ElasticIsotropic` — linear elastic isotropic continuum material

```js
new ElasticIsotropic({ E: 1000, nu: 0.25 });
```

| Option | Constraint | Description |
|---|---|---|
| `E` | `> 0` | Modulus of elasticity |
| `nu` | `−1 < nu < 0.5` | Poisson's ratio |

getters: `E` · `nu` · `kind = "ElasticIsotropic"`. Used for 2D continuum elements (`FourNodeQuad` / `Tri31` / `SSPquad`) and 3D solid elements (`Brick` / `SSPbrick`): in 2D the element option `type` (`"PlaneStress"` / `"PlaneStrain"`) selects the corresponding stress form (3 components `[ε11, ε22, γ12]`, engineering shear strain); in 3D the 6-component form is used (`[ε11, ε22, ε33, γ12, γ23, γ31]` / `[σ11, σ22, σ33, τ12, τ23, τ31]`). Each element/integration point holds an independent copy of the material state.

## `ElasticMembranePlateSection` — linear elastic membrane-plate shell section

```js
new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
```

| Option | Constraint | Description |
|---|---|---|
| `E` | `> 0` | Modulus of elasticity |
| `nu` | `−1 < nu < 0.5` | Poisson's ratio |
| `h` | `> 0` | Shell thickness |

getters: `E` · `nu` · `h` · `kind = "ElasticMembranePlateSection"`. Used for the `ShellMITC4` flat shell element; defines:

- Membrane (plane stress): `N = E h/(1−ν²)·[[1,ν,0],[ν,1,0],[0,0,(1−ν)/2]]·ε_m`
- Plate bending (Mindlin–Reissner): `M = E h³/(12(1−ν²))·[[1,ν,0],[ν,1,0],[0,0,(1−ν)/2]]·κ`
- Transverse shear: `Q = (5/6)·G·h·γ`, `G = E/(2(1+ν))`
- Drilling stabilization coefficient: `G·h`

NaN/Inf → `FeaError("nonFinite")`; `E ≤ 0`, `nu ∉ (−1, 0.5)`, `h ≤ 0`, missing/unknown keys → `FeaError("badArgs")`. The same section object can be reused across multiple shell elements. No mass density is included (static shells are massless).

## `Steel01` — bilinear kinematic hardening steel

```js
new Steel01({ Fy: 60, E: 29000, b: 0.01 });
```

| Option | Constraint | Description |
|---|---|---|
| `Fy` | `> 0` | Yield strength |
| `E` | `> 0` | Initial elastic modulus |
| `b` | `[0, 1)` | Post-yield tangent stiffness ratio: post-yield tangent = `b·E` (plastic modulus `H = bE/(1−b)`) |

The classic bilinear model of two straight lines (elastic branch `E` + kinematic hardening branch `bE`); on load reversal it unloads elastically and then advances along a new yield point.

## `Steel02` — Giuffré–Menegotto–Pinto steel (smooth transition)

```js
new Steel02({ Fy: 60, E: 29000, b: 0.01 });                          // R0=15, cR1=0.925, cR2=0.15
new Steel02({ Fy: 60, E: 29000, b: 0.01, R0: 18, cR1: 0.9, cR2: 0.1 });
```

| Option | Default | Constraint | Description |
|---|---|---|---|
| `Fy` | — | `> 0` | Yield strength |
| `E` | — | `> 0` | Initial elastic modulus |
| `b` | — | `[0, 1)` | Hardening ratio |
| `R0` | `15` | `> 0` | Transition curvature parameter (initial value) |
| `cR1` | `0.925` | `≥ 0` | `R` degradation parameter |
| `cR2` | `0.15` | `> 0` (`cR2 + ξ` is a denominator) | `R` degradation parameter |

- `R(ξ) = R0 · (1 − cR1·ξ/(cR2 + ξ))`, where `ξ` is the loading amplitude normalized by the current max/min strain history; `R` is computed once at the start of each branch and stays constant within the branch.
- The isotropic hardening parameters (`a1..a4`) and initial stress `sigInit` are not currently exposed (equivalent to off).

getters: `Fy` · `E` · `b` · `R0` · `cR1` · `cR2` · `kind = "Steel02"`.

## `ElasticPP` — elastic-perfectly plastic

```js
new ElasticPP({ E: 29000, epsyP: 0.002, epsyN: -0.002 });
new ElasticPP({ E: 29000, epsyP: 0.002, epsyN: 0.002, eps0: 0.0005 });  // epsyN>0 → automatically taken as −0.002
```

| Option | Default | Description |
|---|---|---|
| `E` | — | Elastic modulus (`> 0`) |
| `epsyP` | — | Tensile yield strain (`≠ 0`; `σ_y⁺ = E·epsyP`) |
| `epsyN` | — | Compressive yield strain (`≠ 0`; `σ_y⁻ = E·epsyN`; **passing a `> 0` value takes its negation**) |
| `eps0` | `0` | Initial strain offset: effective strain `ε_eff = ε − eps0` |

Before yielding `σ = E·ε_eff`; after yielding perfectly plastic (tangent = 0). Suitable as a simplified model for ideally elastic-plastic steel/rebar.

## `Concrete01` — Kent–Scott–Park concrete (no tension)

```js
new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
```

| Option | Constraint | Description |
|---|---|---|
| `fpc` | `< 0` | Peak compressive strength |
| `epsc0` | `< 0` | Peak strain |
| `fpcu` | `≤ 0` | Residual strength |
| `epsU` | `< epsc0` | Strain at the residual strength |

Compressive envelope: parabolic rising branch (`0 ≥ ε ≥ epsc0`) → linear descending branch (to `(epsU, fpcu)`) → residual plateau; cyclic unloading/reloading follows the Karsan–Jirsa rules (unloading points toward an interior point, reloading toward the historical extreme). **The tensile branch stress is always 0.**

## `Concrete02` — Kent–Scott–Park + linear tension softening + cyclic degradation

```js
new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02, lambda: 0.1, ft: 0.4, Ets: 200 });
new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });   // lambda=0.1, ft=0.4, Ets=200 (defaults)
```

| Option | Default | Constraint | Description |
|---|---|---|---|
| `fpc` | — | `< 0` | Peak compressive strength |
| `epsc0` | — | `< 0` | Peak strain |
| `fpcu` | — | `≤ 0` | Residual strength |
| `epsU` | — | `< epsc0` | Strain at the residual strength |
| `lambda` | `0.1` | `(0, 1]` | Ratio of the unloading slope at `epsU` to the initial slope |
| `ft` | `0.1·\|fpc\|` | `> 0` | Tensile strength |
| `Ets` | `0.1·\|fpc\|/\|epsc0\|` | `> 0` | Tension softening stiffness (absolute slope) |

Constitutive notes:

- Compressive envelope = Kent–Scott–Park (parabolic rise → linear descent → residual plateau); initial tangent `E0 = 2·fpc/epsc0`.
- Cyclic unloading / reloading: the compressive extreme point determines the residual strain `ε_p`, the reloading secant `E_sec`, and the second unloading branch `E2 = E_sec/2`; unloading goes first with `E0` and then with `E2` toward `(ε_p, 0)`, and reloading after a reversal goes first with `E0` and then along `E_sec(ε − ε_p)` back to the extreme point.
- Tension: linear rise with `E0` to `ft` (`ε_cr = ft/E0`) → linear softening at `−Ets` to 0 (`ε_tu = ε_cr + ft/Ets`); the tensile envelope shifts with `ε_p`; the tensile unloading slope `E_tu` is retained across compressive cycles; once `ε − ε_p ≥ ε_tu`, tension is exhausted (stress always 0).
- To model the tensile contribution of "concrete + rebar", you can also model the rebar fibers separately as a `Steel01` / `Steel02` layer.

getters: `fpc` · `epsc0` · `fpcu` · `epsU` · `lambda` · `ft` · `Ets` · `kind = "Concrete02"`.

## `Concrete04` — Popovics concrete + Karsan–Jirsa unloading/reloading + exponential tension softening

```js
new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000, ft: 0.4, etu: 0.001, beta: 0.5 });
new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000 });  // ft=0, etu=0, beta=0.1 (defaults)
```

| Option | Default | Constraint | Description |
|---|---|---|---|
| `fpc` | — | `< 0` | Compressive strength (compression negative) |
| `epsc0` | — | `< 0` | Peak strain |
| `epscu` | — | `< epsc0` | Crushing strain (compression stress is 0 for strain `< epscu`) |
| `Ec0` | — | `> 0` and `> fpc/epsc0` | Initial elastic modulus |
| `ft` | `0` | `≥ 0` | Tensile strength; `0` disables tension |
| `etu` | `0` | `≥ 0` | Ultimate tensile strain; tension is disabled if `ft` is given without `etu` |
| `beta` | `0.1` | `(0, 1]` | Residual tensile stress ratio at `etu` (exponential softening) |

Constitutive notes:
- Compression: Popovics envelope `σ = fpc·r·x/(r−1+x^r)` (`x=ε/epsc0`, `r=Ec0/(Ec0−fpc/epsc0)`); `initialTangent=Ec0`.
- Unloading/reloading: Karsan–Jirsa linear rules (residual strain `ε_p` + unloading slope `E_un = min(σ_min/(ε_min−ε_p), Ec0)`; when truncated by `Ec0` before the peak, effective `ε_p = ε_min − σ_min/Ec0`; stress is 0 in the gap `ε_p<ε<0`).
- Tension: linear for `ε≤ε_cr=ft/Ec0`; exponential softening `ft·beta^((ε−ε_cr)/(etu−ε_cr))` for `ε_cr<ε≤etu`; tension fails for `ε>etu` (tension is then always 0 while compression still works); tensile unloading/reloading is a secant through the origin.
- Crushing (`ε<epscu`) and tensile failure are independent and irreversible; for `ε==0` the tangent follows the arrival direction and history; `|Δε| < f64::EPSILON` is treated as a zero increment (the committed state is kept).
- Errors: NaN/Inf → `nonFinite`; positive `fpc/epsc0/epscu`, `epscu≥epsc0`, `Ec0≤0` or `≤fpc/epsc0`, `ft<0`, `etu<0`, `beta∉(0,1]` → `badArgs`.

getters: `fpc` · `epsc0` · `epscu` · `Ec0` · `ft` · `etu` · `beta` · `kind = "Concrete04"`.

## `BoucWen` — Bouc–Wen–Baber–Noori smooth hysteresis + degradation/pinching

```js
const bw = new BoucWen({
  alpha: 0.02, ko: 1000, n: 1, gamma: 0.5, beta: 0.5,
  Ao: 1, deltaA: 0.05, deltaNu: 0.02, deltaEta: 0.02,
});
```

| Option | Constraint | Description |
|---|---|---|
| `alpha` | `[0, 1)` | Post-yield / initial stiffness ratio |
| `ko` | `> 0` | Initial elastic stiffness (`initialTangent = α·ko + (1−α)·ko·Ao`) |
| `n` | `> 0` | Smoothness exponent |
| `gamma` | finite | Hysteretic loop shape parameter (sign not restricted) |
| `beta` | finite | Hysteretic loop shape parameter (sign not restricted) |
| `Ao` | `> 0` | `A(0)` (tangent/strength control) |
| `deltaA` | `≥ 0` | Degradation rate of `A` with hysteretic energy |
| `deltaNu` | `≥ 0` | Strength degradation rate |
| `deltaEta` | `≥ 0` | Stiffness degradation rate |

All 9 parameters are required. Constitutive: `F = α·ko·ε + (1−α)·ko·z`, `dz/dε = [A − ν(β|dε||z|^{n−1}z + γ·dε·|z|^n)]/η`, `A=Ao−δA·e`, `ν=1+δNu·e`, `η=1+δEta·e` (`e` = hysteretic energy); each step uses implicit backward Euler + Newton (fixed start from `z=0.01` each step, `|Δz|≤1e-8`, at most 20 iterations), with the tangent obtained by analytic differentiation of the implicit function.
Initial tangent `α·ko + (1−α)·ko·Ao` (after `setTrialStrain(0)` it is `ko` because `z=0`). A zero increment keeps the stress and recomputes the tangent from the formula (`ko` when `z=0`).
Non-convergence/singular → `FeaError("convergence")`, non-finite → `FeaError("nonFinite")`, and the trial state is rolled back to committed.
Missing parameters / out of range / non-finite → `badArgs` / `nonFinite`.

getters: `alpha` · `ko` · `n` · `gamma` · `beta` · `Ao` · `deltaA` · `deltaNu` · `deltaEta` · `kind = "BoucWen"`.

## Custom uniaxial materials (JS class registration)

No Rust and no wasm rebuild: register a prototype object with `registerUniaxialMaterial(name, proto)`, then use the material spec `{ kind: "<registered name>", ...params }` in the model (works for `Truss` and for a `FiberSection`'s `RectPatch` / `CircPatch` / `StraightLayer`).

```js
import { registerUniaxialMaterial, Model, Truss, NewtonRaphson, DisplacementControl } from "fea.js";

const MyDamperProto = {
  trial: 0, commitStrain: 0, epsP: 0, commitEpsP: 0, sig: 0, tan: 0, commitTan: 0,
  setTrialStrain(strain) {
    this.trial = strain;
    const e = this.E, fy = this.Fy;
    let sig = e * (strain - this.epsP), tan = e;
    if (sig > fy) { sig = fy; this.epsP = strain - fy / e; tan = 0; }
    else if (sig < -fy) { sig = -fy; this.epsP = strain + fy / e; tan = 0; }
    this.sig = sig; this.tan = tan;
  },
  stress() { return this.sig; },
  tangent() { return this.tan; },
  commit() { this.commitStrain = this.trial; this.commitEpsP = this.epsP; this.commitTan = this.tan; },
  revert() { this.trial = this.commitStrain; this.epsP = this.commitEpsP; this.tan = this.commitTan; },
  clone() { const c = Object.create(MyDamperProto); Object.assign(c, this); return c; },
};

registerUniaxialMaterial("MyDamper", MyDamperProto);

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
n1.fix("all"); n2.fix("uy");
const el = m.addElement(
  new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper", E: 1000, Fy: 10 } }),
);
m.plainPattern().nodalLoad(n2, { fx: 1 });
const an = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});
an.run(2);
console.log(el.axialForce());   // after yielding ≈ 10
```

**Required methods**: `setTrialStrain(strain, rate)` · `stress()` · `tangent()` · `commit()` · `revert()`
(all functions; missing → `FeaError("badArgs")` listing the missing method names).
**Optional methods**: `getStrain()` · `initialTangent()` · `revertToStart()` · `clone()`
(`clone` defaults to cloning the instance by shallow copy; `getStrain` defaults to the host recording the latest trial strain; `initialTangent` defaults to `tangent()`).

**Conventions and errors**

- Instances are created with `Object.create(proto)`; own enumerable properties in the material spec other than `kind` are shallow-copied onto the instance (arrays/objects are shared by reference; deep-copy inside `clone()` if you need independent copies). Methods are called with `this = instance`; state must be written to own properties of `this` (do not put it on the shared `proto`).
- Registration names must be non-empty and must not collide with built-in or already registered names; `proto` must be a non-`null`, non-array object.
- A JS method throwing → `FeaError("other")` (`setTrialStrain` / `commit` / `revert` / `revertToStart`; the message includes the material name and the exception message); `stress()` / `tangent()` throwing or returning a non-number → `NaN` (downstream `nonFinite` / convergence failure); `clone()` throwing or returning an invalid object falls back to a shallow copy without panicking.
- Performance: every material call crosses the wasm↔JS boundary — suitable for teaching/prototyping; use built-in materials for performance-sensitive models. Uniaxial materials only.
- For a complete example see `examples/js_material_damper.js` in the repository (`Truss` cycle + fiber cantilever pushover).

## Custom elements and WASM plugins

Besides JS class uniaxial materials, fea.js can also load `.wasm` plugins at runtime in the browser / Node: uniaxial materials (`loadWasmPlugin(..., { manifest })`, e.g. `MyDamper`) and 2-node 2D custom elements (`Truss2`, `m.addElement({ kind: "Truss2", nodes: [i, j], ka, kt })`). See [Plugins and Custom Materials](/en/guide/plugins) for details.
