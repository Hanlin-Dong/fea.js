# Elements and Sections

Every element is passed to `m.addElement(new Xxx({...}))` as a **spec object** and returns an `ElementRef` (the element tag is assigned automatically).
`i` / `j` must be `Node` handles returned by `m.addNode(...)` (not numeric tags), and `i !== j`; coincident end nodes (zero length) → `badArgs`.
The model's `ndm` / `ndf` must satisfy the element's requirements, otherwise `addElement` → `badArgs`.

| Element | Model dimensions | Description |
|---|---|---|
| `Truss` | `ndm` 2/3 · `ndf ≥ ndm` | Two-force bar |
| `ElasticBeamColumn2D` | `ndm=2, ndf=3` | 2D linear-elastic Euler–Bernoulli beam-column |
| `ElasticBeamColumn3D` | `ndm=3, ndf=6` | 3D linear-elastic beam-column (`Linear3D` transformation) |
| `ZeroLengthSection` | `ndm=2, ndf=3` | Zero-length section element (fiber section constitutive response) |
| `TwoNodeLink` | `ndm=2, ndf=2\|3` · `ndm=3, ndf=6` | Two-node link element (zero-length connection, uniaxial materials assigned per local direction, slots may be `null`) |
| `CorotationalBeam2D` | `ndm=2, ndf=3` | 2D corotational elastic beam (finite-rotation geometric nonlinearity, `A/E/I` + optional mass) |
| `DispBeamColumn2D` | `ndm=2, ndf=3` | Displacement-based fiber beam-column (numerical integration along the member) |
| `ForceBeamColumn2D` | `ndm=2, ndf=3` | Force-based fiber beam-column (flexibility-based state determination) |
| `FourNodeQuad` | `ndm=2, ndf ≥ 2` | 2D 4-node isoparametric continuum (plane stress / plane strain) |
| `Tri31` | `ndm=2, ndf ≥ 2` | 2D 3-node constant-strain triangle continuum (plane stress / plane strain) |
| `SSPquad` | `ndm=2, ndf ≥ 2` | 2D 4-node one-point integration + hourglass-stabilized continuum (plane stress / plane strain) |
| `Brick` | `ndm=3, ndf ∈ 3..=6` | 3D 8-node hexahedral continuum (2×2×2 full Gauss integration) |
| `SSPbrick` | `ndm=3, ndf ∈ 3..=6` | 3D 8-node one-point integration + stabilized hexahedral continuum |
| `ShellMITC4` | `ndm=3, ndf=6` | 4-node MITC4 flat shell (membrane + Mindlin–Reissner plate bending + assumed transverse shear + drilling stabilization) |

---

## `Truss`

```js
new Truss({ i: n1, j: n2, A: 10, material: new Elastic({ E: 3000 }) });
```

| Option | Description |
|---|---|
| `i`, `j` | `Node` handles |
| `A` | Cross-sectional area (`> 0`) |
| `material` | Any uniaxial material (`Elastic` / `Steel01` / `Steel02` / `ElasticPP` / `Concrete01` / `Concrete02`) |
| `rho` | Optional: mass density (mass/volume, `≥ 0`, default 0); total mass `m = rho·A·L` |
| `consistent` | Optional: `true` = consistent mass; default `false` = lumped (`m/2` per node per translational dof, isotropic) |

Only the first `ndm` translational dofs are used. Axial strain = projection of the relative nodal displacement onto the bar axis / original length; `axialForce()` = `σ·A` (tension positive).

## 2D continuum: `FourNodeQuad` / `Tri31`

```js
import { ElasticIsotropic, FourNodeQuad, Tri31 } from "fea.js";

const mat = new ElasticIsotropic({ E: 1000, nu: 0.25 });

const q = m.addElement(new FourNodeQuad({
  nodes: [n1, n2, n3, n4],      // 4 Node handles, counterclockwise (CCW)
  material: mat,
  thickness: 1,                 // optional, default 1 (> 0)
  type: "PlaneStress",          // optional, default "PlaneStress"; or "PlaneStrain"
}));

const t = m.addElement(new Tri31({
  nodes: [n1, n2, n3],          // 3 Node handles, counterclockwise
  material: mat, thickness: 2, type: "PlaneStrain",
}));
```

| Option | Description |
|---|---|
| `nodes` | 4 (quad) / 3 (tri31) `Node` handles, numbered counterclockwise (CCW) |
| `material` | `ElasticIsotropic` (continuum material) |
| `thickness` | Optional, default `1` (finite and `> 0`) |
| `type` | Optional, `"PlaneStress"` (default) or `"PlaneStrain"` |

- Requires model `ndm=2, ndf ≥ 2`; missing node → `notFound`; clockwise / degenerate / duplicate nodes → `badArgs`.
- `FourNodeQuad`: bilinear shape functions + 2×2 Gauss; `Tri31`: constant-strain triangle (one-point integration).
- Queries: `el.stress()` / `el.strain()` return `[σ11, σ22, τ12]` / `[ε11, ε22, γ12]` flattened over the integration points (quad: 12 values, GP order `(−,−),(+,−),(+,+,),(−,+)`; tri31: 3 values); `el.force()` returns the global nodal force vector `K_e d`.
- Body / edge loads via `p.eleLoad(el, {...})` (see [Analysis](/en/guide/analysis)):
  `{ type: "bodyForce", values: [bx, by] }` (force per unit volume); `{ type: "surfaceLoad", edge, values: [tx, ty] }`
  (1-based edge number: quad 1..4 / tri31 1..3, local nodes k→k+1 cyclically; global surface traction, multiplied by thickness in 2D).

## `SSPquad` — 2D one-point stabilized continuum

```js
import { ElasticIsotropic, SSPquad } from "fea.js";

const q = m.addElement(new SSPquad({
  nodes: [n1, n2, n3, n4],      // 4 Node handles, counterclockwise
  material: new ElasticIsotropic({ E: 1000, nu: 0.3 }),
  thickness: 1,                 // optional, default 1 (> 0)
  type: "PlaneStress",          // optional, default "PlaneStress"; or "PlaneStrain"
}));
```

- Options / validation are the same as `FourNodeQuad` (`thickness` / `type` / CCW nodes / concave–inverted–degenerate checks).
- One-point integration (at the center) + hourglass stabilization (stabilization formulation matches OpenSees `SSPquad`);
- `el.stress()` / `el.strain()` each return 3 values (single integration point `[σ11, σ22, τ12]` / `[ε11, ε22, γ12]`);
- `p.eleLoad` supports `bodyForce` and `surfaceLoad` (`edge` 1..4, or the synonymous `face` alias).

## 3D solids: `Brick` / `SSPbrick`

```js
import { ElasticIsotropic, Brick, SSPbrick } from "fea.js";

const mat = new ElasticIsotropic({ E: 100, nu: 0.25 });
const b = m.addElement(new Brick({
  nodes: [n1, n2, n3, n4, n5, n6, n7, n8],
  material: mat,
}));
const sb = m.addElement(new SSPbrick({ nodes: [n1, n2, n3, n4, n5, n6, n7, n8], material: mat }));
```

| Option | Description |
|---|---|
| `nodes` | 8 `Node` handles: bottom face 1-2-3-4 counterclockwise when viewed from +z, top face 5-6-7-8 directly above |
| `material` | `ElasticIsotropic` (3D form, 6 components `[ε11,ε22,ε33,γ12,γ23,γ31]`) |

- Requires model `ndm=3, ndf ∈ 3..=6`; missing node → `notFound`; clockwise / degenerate / duplicate nodes / severe distortion (geometry pre-check) → `badArgs`.
- `Brick`: trilinear isoparametric + 2×2×2 Gauss (8 integration points, GP order: ξ outermost / η middle / ζ innermost);
  `stress()` / `strain()` return 48 values (8 GP × 6 components).
- `SSPbrick`: one-point integration + enhanced assumed strain stabilization; `stress()` / `strain()` return 6 values (single GP).
- `p.eleLoad`: `bodyForce` (`values: [bx, by, bz]`); `surfaceLoad` (`face` 1..6 or the synonymous `edge`;
  `values: [tx, ty, tz]` global traction per unit area, integrated with 2×2 Gauss in the face). Face numbering: 1 = z bottom (1-2-3-4),
  2 = z top (5-6-7-8), 3 = 1-2-6-5, 4 = 2-3-7-6, 5 = 3-4-8-7, 6 = 4-1-5-8.
- For examples see [Examples](/en/guide/examples) (Example 8.1 cantilever brick beam).

## Shell: `ShellMITC4`

```js
import { ElasticMembranePlateSection, ShellMITC4 } from "fea.js";

const sec = new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
const sh = m.addElement(new ShellMITC4({
  nodes: [n1, n2, n3, n4],   // 4 Node handles, counterclockwise 1-2-3-4 viewed from local +z
  section: sec,              // a real ElasticMembranePlateSection instance
}));
```

| Option | Description |
|---|---|
| `nodes` | Array of 4 `Node` handles (validated item by item: `instanceof` + prototype getter; hand-written `{__wbg_ptr:1,…}` objects are rejected; duplicate / missing nodes → `badArgs` / `notFound`) |
| `section` | `ElasticMembranePlateSection` (real instance: `instanceof` + prototype getter; hand-written objects / Proxy-spoofed properties / other classes → `badArgs`) |

- Requires model `ndm=3, ndf=6` (per node `[ux, uy, uz, rx, ry, rz]`); node order is counterclockwise viewed from local `+z` (a clockwise convex quadrilateral is
  accepted as the equivalent flipped face); local frame `ez = normalize(d13 × d24)`, `ex = normalize((p2−p1) − proj_ez)`, `ey = ez × ex`;
  warped quadrilaterals are projected onto the mean plane. Self-intersecting / concave / degenerate / non-finite coordinates → `badArgs`; unknown keys → `badArgs`.
- Formulation highlights: membrane (plane stress) + plate bending (Mindlin–Reissner) + **MITC4 assumed transverse shear strain** (covariant shear strain
  interpolated linearly from edge-midpoint tying points) + drilling stabilization; 2×2 Gauss. Shear correction factor `5/6`.
- Distorted-quadrilateral convention: rectangles / parallelograms match standard MITC4; general distorted quadrilaterals use the **OpenSees 3.8-compatible `M` variant**
  (different from the standard Gauss-point `J⁻¹`: distorted `K22` differs by +7.255%), and the golden values follow OpenSees 3.8.
- Queries: `sh.stress()` / `sh.strain()` each return 24 values = 4 GP × local generalized quantities:
  `stress = [N11, N22, N12, M11, M22, M12]` (membrane forces + bending moments, per unit length);
  `strain = [ε11, ε22, γ12, κ11, κ22, κ12]`; `sh.force()` returns 24 values (global nodal forces `K d`).
- Element loads: `bodyForce` (`[bx,by,bz]`, `h·∫Nᵀ b dA`); `surfaceLoad` (whole face, `[tx,ty,tz]`, `∫Nᵀ t dA`) —
  `edge`/`face` may be omitted (defaults to whole face 1) or given as `face: 1` / `edge: 1`; other face numbers or giving both → `badArgs` (see [Analysis](/en/guide/analysis)).
- Limitations: linear-elastic flat shell with small deformation; no shell mass, damping or geometric nonlinearity. For examples see [Examples](/en/guide/examples) (Example 7.1 curved shell roof, shell shear wall).

## Geometric transformation objects (2D beam-columns)

```js
new Linear2D();   // linear geometry (default)
new PDelta2D();   // linear geometry + P-Δ geometric stiffness (axial force contribution to transverse stiffness/resisting force)
```

The `PDelta2D` effect is `∝ N·Δ/L` (using the current basic axial force `N`): the geometric stiffness omits the `∂N/∂d` term (consistent with OpenSees' `PDelta` transformation).

## `ElasticBeamColumn2D`

```js
new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 100, I: 1, transform: new Linear2D() });
```

| Option | Description |
|---|---|
| `A`, `E`, `I` | Area, elastic modulus, second moment of area (all `> 0`) |
| `transform` | `Linear2D` (default when omitted) or `PDelta2D` |
| `rho` | Optional: mass density (default 0); total mass `m = rho·A·L` |
| `consistent` | Optional: `true` = Euler–Bernoulli consistent mass (`m/420·[…]`); default `false` = lumped (translational `m/2`, rotational 0) |

Local stiffness: standard 6×6 Euler–Bernoulli stiffness with axial `EA/L` and bending `EI` (`[ux, uy, rz]` × 2 ends); global `K = Tᵀ k T`.
With `rho`, the element mass matrix is likewise transformed to global as `Tᵀ m T` and enters `M` in time-history analysis (`K_eff = K + a0·M + a1·C`).

## `ElasticBeamColumn3D`

```js
new ElasticBeamColumn3D({
  i: n1, j: n2, A: 1, E: 29000, G: 11000, J: 1, Iy: 1, Iz: 1,
  transform: new Linear3D({ vecxz: [0, 0, 1] }),   // transform may be omitted (default vecxz = [0, 0, 1])
});
```

| Option | Description |
|---|---|
| `A`, `E`, `G`, `J`, `Iy`, `Iz` | Area, elastic modulus, shear modulus, torsional constant, moments of inertia about local y / z axes (all `> 0`) |
| `transform` | `new Linear3D({ vecxz? })`: `vecxz` is the reference vector defining the section's local x–z plane (default `[0, 0, 1]`); must be nonzero and not parallel to the member axis, otherwise `badArgs` |
| `rho` | Optional: mass density (mass/volume, `≥ 0`, default 0); total mass `m = rho·A·L` |
| `consistent` | Optional: `true` = Euler–Bernoulli consistent mass (axial + xy / xz bending planes, no torsion / rotary inertia terms); default `false` = lumped (translational `m/2` per node, rotational 0) |

12×12 local stiffness: axial `EA/L`, torsion `GJ/L`, bending about z (`EIz`) and about y (`EIy`); dof order `[ux, uy, uz, rx, ry, rz]` × 2 ends.
With `rho`, the local lumped / consistent mass matrix is transformed to global via `T = diag(R, R, R, R)` (`Tᵀ M_l T`) and enters `M` in time-history analysis.
In the consistent mass, the coupling terms for xz-plane bending (`uz ↔ ry`) have the opposite sign to the xy plane (`uy ↔ rz`) (because `ry = −duz/dx`).

---

## Fiber sections: `FiberSection`

```js
const sec = new FiberSection({
  patches: [
    new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 10, nz: 1, material: conc }),
    new CircPatch({ nCirc: 8, nRad: 2, yCenter: 0, zCenter: 0, intRad: 0, extRad: 5, material: conc }),
  ],
  layers: [
    new StraightLayer({ n: 3, area: 0.6, y: 9, z: [-9, 0, 9], material: steel }),
    new StraightLayer({ n: 3, area: 0.6, y: -9, z: [-9, 0, 9], material: steel }),
  ],
});
```

The section object is a **spec**: when placed in `ZeroLengthSection` / `DispBeamColumn2D` / `ForceBeamColumn2D`, independent copies of the state are created internally as needed.

### `RectPatch` — rectangular patch

| Option | Description |
|---|---|
| `yI`, `zI`, `yJ`, `zJ` | Rectangle bounds (require `yJ > yI`, `zJ > zI`, finite numbers) |
| `ny`, `nz` | Number of subdivisions in each direction (integers `≥ 1`); fibers sit at cell centers, area = cell area |
| `material` | Any uniaxial material |

### `CircPatch` — circular / annular patch

| Option | Description |
|---|---|
| `nCirc`, `nRad` | Number of circumferential, radial subdivisions (integers `≥ 1`) |
| `yCenter`, `zCenter` | Circle center |
| `intRad`, `extRad` | Inner radius (may be 0), outer radius (`extRad > intRad ≥ 0`) |
| `material` | Any uniaxial material |

### `StraightLayer` — equal-area fiber layer

| Option | Description |
|---|---|
| `n` | Number of fibers |
| `area` | Area of each fiber (`> 0`) |
| `y`, `z` | Coordinates: may be a **number (constant)**, an **array of length `n` (one per fiber)**, or an **array of length 2 (evenly interpolated between the two ends)** |
| `material` | Any uniaxial material |

> The fiber section uses the **area centroid** as reference axis; section deformation `[ε0, κ]` → fiber strain `εᵢ = ε0 − κ·ŷᵢ`; `N = ΣσᵢAᵢ`, `M = −ΣσᵢAᵢŷᵢ`.

## `ZeroLengthSection`

```js
const sec = new FiberSection({ patches: [...], layers: [...] });
const el = m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: sec }));
```

The two nodes are usually coincident (geometric length 0). Basic deformation = nodal displacement difference in `(ux, rz)`: `[Δux, Δrz]` → section deformation `[ε0, κ]`; section force `[N, M]` is `basicForce()`.
`require ndm = 2, ndf = 3`; the usual arrangement with `i` fully fixed and `j` free only in `rz`/`ux` is a "section under axial force + bending moment" test (e.g. moment–curvature).

> The zero-length element has **no distributed mass** (it does not accept `rho` / `consistent` options): inertia comes from nodal mass `node.mass(...)` and the mass of adjacent elements.

## `DispBeamColumn2D` — displacement-based fiber beam-column

```js
const el = m.addElement(new DispBeamColumn2D({
  i: n1, j: n2, section: sec,
  integration: new Lobatto({ points: 5 }),   // may be omitted: defaults to 3-point Legendre
  transform: new Linear2D(),                 // may be omitted; or new PDelta2D()
}));
```

`n` integration points along the member, each with its own independent fiber section. Default integration is `Legendre({ points: 3 })`.

| Option | Description |
|---|---|
| `integration` | `Legendre` / `Lobatto` (omitted = `Legendre({ points: 3 })`) |
| `transform` | `Linear2D` (default when omitted) or `PDelta2D` |
| `rho` | Optional: mass density (default 0); total mass `m = rho·area·L`, `area = Σ fiber A` |
| `consistent` | Optional: `true` = Euler–Bernoulli consistent mass; default `false` = lumped (translational `m/2`, rotational 0) |

With `rho`, the local 6×6 mass matrix is the same as `ElasticBeamColumn2D`, global `Tᵀ M T`. `rho > 0` requires the section area to be known (for a fiber section it is taken automatically as `Σ fiber A`).

## `ForceBeamColumn2D` — force-based fiber beam-column

```js
const el = m.addElement(new ForceBeamColumn2D({
  i: n1, j: n2, section: sec,
  integration: new Lobatto({ points: 5 }),   // may be omitted: defaults to 3-point Lobatto
  transform: new Linear2D(),                 // may be omitted; or new PDelta2D()
  rho: 0.02,                                 // optional: mass density; m = rho·area·L
  consistent: false,                         // optional: false = lumped (default), true = consistent
}));
```

A flexibility-based (force-interpolated) fiber beam: the element performs state determination iterations on the basic forces `[N, M_i, M_j]` internally, satisfying equilibrium along the member by construction. Default integration is `Lobatto({ points: 3 })` (force-based convention).
Mass options are the same as `DispBeamColumn2D` (local 6×6 lumped / consistent matrix identical to `ElasticBeamColumn2D`, `m = rho·area·L`).

## Integration rules: `Legendre` / `Lobatto`

```js
new Legendre({ points: 5 });   // Gauss–Legendre: points 1–5, default 3
new Lobatto({ points: 5 });    // Gauss–Lobatto: points 2–5, default 3
```

Integration is performed on the normalized coordinate `ξ ∈ [0, 1]` with weights satisfying `Σ w = 1`; out-of-range or non-integer `points` → `badArgs`.

---

## `TwoNodeLink` — two-node link element

```js
import { TwoNodeLink, Elastic, Steel01 } from "fea.js";

const link = m.addElement(new TwoNodeLink({
  i: n1, j: n2,                       // coincident coordinates allowed (zero-length link); i !== j
  materials: [new Elastic({ E: 1000 }), new Elastic({ E: 500 }), new Steel01({ Fy: 2, E: 100, b: 0.05 })],
  orientation: [0.6, 0.8],            // optional: local x; default j−i, coincident → [1,0] / [1,0,0]
  // vecxz: [0, 0, 1],                // 3D only: default [0,0,1], parallel to x → badArgs; not accepted in 2D
}));
```

| Option | Description |
|---|---|
| `i`, `j` | `Node` handles at both ends (`i !== j`, coordinates may coincide) |
| `materials` | Array of slots (length `1..=ndf`, at least one non-`null`; `null`/`undefined` = that direction is uncoupled): 2D slots 0/1/2 = local x translation / y translation / rotation (`ndf=3`); 3D slots 0..2 = x/y/z translation, 3..5 = rx/ry/rz rotation |
| `orientation` | Optional, local x vector (2 components in 2D / 3 components in 3D, nonzero finite); default is the `j − i` direction, falling back to `[1,0]` / `[1,0,0]` when nodes coincide |
| `vecxz` | Optional, 3D only (passing it in 2D → `badArgs`): z reference vector, default `[0,0,1]`; local `z = normalize(vecxz − (vecxz·x)x)`, `y = z × x`; parallel to the resolved x (including the 3D default direction along z with the default `vecxz`) → `badArgs` |

- Model dimensions: 2D `ndm=2, ndf=2|3`; 3D `ndm=3, ndf=6`; anything else → `badArgs`.
- In 2D, local y is always local x rotated 90° counterclockwise (independent of the y component of `orientation`).
- Zero-length link semantics: translation `d_k = t_k·(u_j − u_i)`; 3D rotation `d_k = t_k·(θ_j − θ_i)`; 2D rotation `d_2 = rz_j − rz_i`; `q_k = σ_k(d_k)`; `K = Σ k_k b_k b_kᵀ`; at end i `−q_k t_k`, at end j `+q_k t_k`. When the nodal coordinates do not coincide it is still computed as a zero-length spring (no rigid offset / length correction).
- Queries: `force()` = `[f_i, f_j]`; `basicForce()` length = number of slots (empty slots always 0); `basicDeformation()` length = number of slots (all slots keep the geometric projection, including empty ones); `axialForce()` is available only when slot 0 has a material; `stress()` / `strain()` / `sectionForce()` / `sectionDeformation()` are not supported (`unimplemented`).
- Element has zero mass and no geometric nonlinearity; supports all static integrators, transient analysis, `eigen`, recorders, and `toJSON()/fromJSON()` / `saveBinary()/loadBinary()` snapshots.
- Errors: `i === j`, empty / all-`null` / too many slots, zero / wrong-length `orientation`, `vecxz` in 2D, zero / parallel `vecxz` (including the 3D default direction along z with the default `vecxz`), unknown keys, invalid material → `badArgs`; `orientation`/`vecxz` containing `NaN`/±Infinity → `nonFinite`; failures leave state unchanged.

## `CorotationalBeam2D` — 2D corotational elastic beam (finite-rotation geometric nonlinearity)

```js
import { Model, CorotationalBeam2D } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 100, 0);
n1.fix("all");
const el = m.addElement(new CorotationalBeam2D({
  i: n1, j: n2, A: 10, E: 30000, I: 100,
  rho: 0.01, consistent: true,      // optional: mass (default rho=0, consistent=false lumped)
}));
// convenience method: m.addCorotBeam2d(n1, n2, 10, 30000, 100, 0.01, true)
```

| Option | Description |
|---|---|
| `i`, `j` | `Node` handles at both ends (`i !== j`, nodal coordinates must not coincide; non-`Node` handle → `badArgs`) |
| `A`, `E`, `I` | Area / elastic modulus / second moment of area, finite and `> 0` (`NaN`/±Infinity → `nonFinite`) |
| `rho` | Optional, mass density (default `0` = massless; `null`/`undefined` treated as default), finite and `≥ 0`; `m = rho·A·L0` |
| `consistent` | Optional, `true` = consistent mass, `false` (default) = lumped mass (`null`/`undefined` treated as default); based on the initial configuration |

- Model dimensions: `ndm=2, ndf=3`; anything else → `badArgs`.
- Corotational formulation: initial chord `L0, φ0`; current chord `Δ = Δ0 + (u2 − u1)`, `Ln = |Δ|`, `φ = atan2(Δ0x·Δy − Δ0y·Δx, Δ0x·Δx + Δ0y·Δy)` (principal value of the relative chord rotation, normalized to `(−π, π]`); basic deformation `v = [Ln − L0, θ1 − φ, θ2 − φ]`; basic stiffness `k_b` uses the **initial** `L0` (`EA/L0`, `[4EI/L0, 2EI/L0; 2EI/L0, 4EI/L0]`); `q = k_b v = [N, M1, M2]` (tension positive); `f = Bᵀ q`; exact consistent tangent `K = Bᵀ k_b B + G` (the geometric term is built from `q0`, `q1+q2` and `A2 = ∂²Ln/∂Δ²`, `B2 = ∂²φ/∂Δ²`), consistent with a central difference of `∂f/∂u`.
- Queries: `force()` 6 values; `basicForce()` = `[N, M1, M2]`; `basicDeformation()` = `[Ln − L0, θ1 − φ, θ2 − φ]`; `axialForce()` = `N`; `stress()` / `strain()` / `sectionForce()` / `sectionDeformation()` are not supported (`unimplemented`).
- Analysis: static `LoadControl` with 7 algorithms (`Linear` one-step tangent solution), `DisplacementControl` with 6 nonlinear algorithms, `ArcLength` (`NewtonRaphson`/`ModifiedNewton`), `MinUnbalDispNorm`; transient `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` / `ExplicitDifference` (explicit requires lumped mass); `eigen`, `modalDamping`, `responseSpectrum`; recorders `basicForce` / `basicDeformation` / `axialForce` + `component` + `envelopeRecorder`. Large deformations require a Newton-type algorithm.
- Errors: unknown keys, `A/E/I ≤ 0`, `rho < 0`, non-boolean `consistent`, `i === j`, coincident nodes, dimension mismatch → `badArgs`; `NaN`/±Infinity → `nonFinite`; failures leave state unchanged. Node handles are resolved by `tag` (a node with the same tag in the target model is accepted; missing tag → `notFound` on creation); optional `rho`/`consistent` given as `null` are treated as defaults (non-numeric strings, negative `rho`, non-booleans, etc. are still `badArgs`).
- Snapshot: `toJSON()` / `saveBinary()` store `{type:"CorotationalBeam2D", i, j, A, E, I, rho, consistent, state:{basicDeformation, basicForce, forceGlobal, cBasicDeformation, cBasicForce, cForceGlobal}}`; restoring mid-way through large deformations and continuing is byte-for-byte identical; old snapshots are compatible; malformed → `badArgs`.
- Limitations: 2D only, linear elastic, small strain; no plasticity / fiber sections / distributed loads; the chord angle `φ` uses the principal value of the relative chord rotation (normalized to `(−π, π]`; small rigid-body rotations of an initial chord near ±π do not produce spurious 2π deformation); half-cycle wrapping where the relative chord rotation span reaches π is not supported.

## `ElementRef` — element queries

```js
const el = m.addElement(new Truss({ i: n1, j: n2, A: 10, material: steel }));
el.tag;               // automatically assigned element tag
```

| Method | Returns | Description |
|---|---|---|
| `tag` | `number` | Element tag |
| `axialForce()` | `number` | Axial force (tension positive). `Truss`: `N`; 2D beams: `basicForce()[0]`; `ElasticBeamColumn3D`: `−basicForce()[0]` (`basicForce` is the local 12-component end-force vector, `[0] = −N`) |
| `force()` | `Float64Array` | Element global nodal force vector (length `2·ndf`); for `Truss` it is `[−N·c; +N·c]` |
| `basicForce()` | `Float64Array` | Basic (natural) system forces: 2D beams `[N, M_i, M_j]`; `ZeroLengthSection` `[N, M]`; `ElasticBeamColumn3D` local 12-component end forces. Not available for `Truss` → `unimplemented` |
| `basicDeformation()` | `Float64Array` | Basic deformations: 2D beams `[δ, θ_i′, θ_j′]` (`δ` = axial elongation); `ZeroLengthSection` `[Δux, Δrz]` |
| `sectionForce()` | `Float64Array` | Fiber beams: `[N_k, M_k]` at each integration point flattened in order `[N₀, M₀, N₁, M₁, …]`; other elements → `unimplemented` |
| `sectionDeformation()` | `Float64Array` | Fiber beams: `[ε0_k, κ_k]` at each integration point flattened; other elements → `unimplemented` |
| `stress()` | `Float64Array` | Continuum stresses flattened over GPs: 2D `[σ11,σ22,τ12]` (quad 12 values, tri31 3 values, SSPquad 3 values); 3D `[σ11,σ22,σ33,τ12,τ23,τ31]` (Brick 48 values, SSPbrick 6 values); other elements → `unimplemented` |
| `strain()` | `Float64Array` | Continuum strains flattened over GPs: 2D `[ε11,ε22,γ12]`; 3D `[ε11,ε22,ε33,γ12,γ23,γ31]` (same lengths as above); other elements → `unimplemented` |

- All queries read the state of the **most recent successful commit**; after `a.run(...)` fails and rolls back, query values also return to the previous converged step.
- Querying an element type that does not support the query throws `FeaError`, `code = "unimplemented"` (never returns `null` / `undefined`).
