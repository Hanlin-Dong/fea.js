# Examples

The repository's `examples/` directory contains a set of scripts that run directly with `node examples/<name>.js` (from the repository root, after `pnpm build:js`).
Each script prints the key results (displacements / reactions / end forces / load factor), so they work well as templates to adapt.

| Script | Demonstrates |
|---|---|
| `example1_1.js` | 2D three-bar truss (linear static, `Truss` + `Elastic`) — the first model |
| `truss_3d.js` | 3D truss (`ndm=3, ndf=3`) |
| `queries.js` | Result queries: `disp()` / `reactions()` / `axialForce()` / `isFixed()` / `systemMatrix()` |
| `multistep_loadcontrol.js` | Multi-step `LoadControl`: default `Linear` series → linear load/displacement growth |
| `cantilever_beam2d.js` | `ElasticBeamColumn2D` + `Linear2D` (cantilever beam) |
| `steel01_bar.js` | `Steel01` + `NewtonRaphson` (single bar in tension into yielding) |
| `moment_curvature.js` | `FiberSection` (`Concrete01` + `Steel01`) + `ZeroLengthSection` + `DisplacementControl` → moment–curvature |
| `pushover_column.js` | `DispBeamColumn2D` (`Lobatto` 5 points) fiber column pushover: axial compression first via `ConstantSeries`, then lateral displacement control for 80 steps |
| `force_beam_pushover.js` | `ForceBeamColumn2D` (force-based fiber beam) pushover of the same problem |
| `pdelta_column.js` | Column drift amplification with `Linear2D` vs `PDelta2D` geometric transformation |
| `beam3d_frame.js` | `ElasticBeamColumn3D` + `Linear3D` (3-member 3D frame) |
| `concrete02_cycle.js` | `Concrete02` single-bar truss displacement-controlled cycle (tension softening / unloading / reloading) |
| `sdof_newmark.js` | SDOF time history: `Newmark` + `n.mass` + `rayleigh({ alphaM })`, constant load F=1, dt=0.05, 200 steps |
| `beam2d_mass_newmark.js` | Cantilever beam element mass: `ElasticBeamColumn2D({ rho, consistent })` lumped / consistent + Newmark time history |
| `uniform_excitation.js` | Ground-motion excitation: `m.uniformExcitation` + `Path` / `Trig` time-history series |
| `diagnostics_recorder.js` | Diagnostics and recording: `a.iterations()` / `a.testNorms()` / `a.time` · `m.recorder(...)` (`toCSV()`) · `m.massMatrix()` |
| `hht_trbdf2_rayleigh.js` | Integrator comparison: `HHT({ alpha })` / `TRBDF2()` + `rayleigh` 4 terms (αM / βK / βKinit / βKcomm) |
| `envelope_export.js` | `envelopeRecorder` (envelope extremes + first-occurrence time) and binary matrix export (`systemMatrix/massMatrix({ binary: true })`) |
| `element_mass_3d_fiber.js` | Element mass completion: `ElasticBeamColumn3D` cantilever (`rho` lumped / consistent) + fiber beams `DispBeamColumn2D` / `ForceBeamColumn2D` (`rho` lumped / consistent) |
| `example6_1_solid_beam.js` | Example 6.1 · 2D solid simply supported beam: `FourNodeQuad` (8×2, `PlaneStrain`) + `ElasticIsotropic` |
| `continuum_eleload.js` | 2D continuum `eleLoad` (quad `bodyForce` + tri31 `surfaceLoad`) and `stress()` / `strain()` |
| `example8_1_brick_cantilever.js` | Example 8.1 · 3D brick cantilever: `Brick` (2×2×6) + `ElasticIsotropic` + 5 linear load steps |
| `continuum_3d_eleload.js` | 3D continuum `eleLoad` (`SSPbrick` body load / `SSPquad` edge-face load / `Brick` face load) and `stress()` / `strain()` |
| `example7_1_shell.js` | Example 7.1 · 3D curved shell roof: `ShellMITC4` (8×2, 27 nodes / 16 elements) + `ElasticMembranePlateSection` + 5 linear load steps |
| `shell_wall_diaphragm.js` | Shell shear wall + `rigidDiaphragm` (direction=2, xz plane): 3-node rigid diaphragm at the top level, showing master-slave displacement relations and reaction equilibrium |
| `js_material_damper.js` | JS class custom uniaxial material: `registerUniaxialMaterial("MyDamper", proto)` → `Truss` cyclic comparison with the analytical solution + fiber cantilever `DispBeamColumn2D` pushover |
| `save_restore_pushover.js` | Model snapshot and restore: 10 continuous pushover steps vs `toJSON/fromJSON` and `saveBinary/loadBinary` after step 5 to continue for 5 more steps (max diff 0) |
| `arc_length_pushover.js` | Arc-length pushover: `ArcLength({ step })` passes the Concrete01 softening peak (`t` rises then falls) + displacement-control comparison + `MinUnbalDispNorm` adaptive `Δλ` |
| `advanced_algorithms.js` | Convergence algorithm comparison: under Concrete01 softening `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` vs `NewtonRaphson`; BoucWen large strain `KrylovNewton` 9 iterations < Newton 10 (`maxIter=9` rolls back); `ArcLength` supports only `NewtonRaphson`/`ModifiedNewton` (2-DOF constraint error ≤ `1e-12`) |
| `modal_analysis.js` | Modal analysis: `m.eigen(3)` first 3 frequencies / mode shapes of a cantilever (Euler–Bernoulli comparison, residuals / orthogonality) + tangent frequency change before/after yielding |
| `modal_damping.js` | Modal damping `m.modalDamping({ ratios })`: `C = M Φ diag(2 ζ_i ω_i) Φᵀ M`; 2-DOF analytical decoupling / decay / O(dt²), equivalence with Rayleigh (four integrators), GA first-step `a0` and reactions, mutual exclusion / snapshot rejection / explicit rejection, cantilever consistent mass, re-basing after Steel01 yielding |
| `constraints_equal_dof_rigid_link.js` | Master-slave constraints `m.equalDOF(master, slave, dofs)` (1-based dofs) and `m.rigidLink("bar" \| "beam", master, slave)`: 1D serial / fixed master / chain, 2D all dofs vs partial dofs, 3D two-column, bar free rotation and load transfer to slave nodes, beam 2D eccentric lever terms / 3D rigid-body kinematics, P-Delta, validation errors and unsupported paths (transient / eigen / displacement control → `unimplemented`), snapshot round-trip and continuation |
| `imposed_motion.js` | Prescribed nodal displacement time history `m.imposedMotion({ node, dof, series })` (dof 1-based): axial bar support settlement analytical, cantilever support rotation (`Trig` rigid-body motion) / translation (`Path`) / rotational settlement (`M = 3EIθ/L`), P-Delta tip prescribed displacement vs equivalent load comparison, Steel01 `Path` cycling vs independent material reference, multiple imposedMotion (fixed + free) / `Constant` step / `Path` first-value t=0 semantics, validation errors and unsupported paths (transient / displacement control / arc length / adaptive / eigen / modal damping / response spectrum → `unimplemented`), snapshot round-trip / continuation / old snapshots / malformed, recorder and envelope |
| `two_node_link.js` | Two-node link element `TwoNodeLink` (2D/3D, uniaxial materials per local direction, slots may be `null`): 2D axial/shear/rotational three-slot analytical, 45° `orientation` decoupling, default direction, `null` slots, parallel elements, point-by-point equivalence with `Truss`, 3D 6 slots + `vecxz` and default direction, Steel01 cycling vs equivalent `Truss`, static 7 algorithms / displacement control / arc length / adaptive, transient Newmark, `eigen`, recorder/envelope, validation errors, snapshot round-trip / continuation / malformed |
| `vector_recorder.js` | Multi-node/multi-DOF vector recorder (`nodes × dofs`): 2D three-node cantilever 10 steps, `width = nodes.length*dofs.length = 4`, `values` flat (sample s, channel c = `values[s*width+c]`, nodes outer / dofs inner, input order preserved, duplicates allowed), channels bit-for-bit identical to scalar recorders; transient disp/vel/accel/reaction four responses; `every=2/3/20` filtering; static + transient odd/even interruption snapshot continuation byte-for-byte, malformed JSON, old snapshots; parameter validation matrix, `envelopeRecorder` does not support vectors, `toCSV` multi-column (`time,c0,...,c{width-1}`) |
| `corotational_beam.js` | Corotational elastic beam `CorotationalBeam2D` (2D finite-rotation geometric nonlinearity): small-deformation limit vs `ElasticBeamColumn2D`, `Linear` one-step tangent, `m.addCorotBeam2d`; large-deformation cantilever tip force 2 levels (`Fy=−50` / `−400`, `u_tip/L=0.3971`), end moment 90° curling, inclined beam combination, load→unload reversibility, two-element chain; vertical column Corot vs PΔ/Linear; rigid-body 30°/90°/150° zero internal force, tangent FD; LoadControl 7 algorithms / DC 6 algorithms / ArcLength / MinUnbalDispNorm; mass / eigen / transient 5 integrators / large-deformation Newmark / modalDamping / responseSpectrum; recorder/envelope, validation errors, snapshot round-trip / mid-large-deformation continuation / old snapshots / malformed |
| `recorder_sampling.js` | Recorder sampling timer `every` (sample every k successful steps): 2D cantilever `every=1` reference vs `every=2/3/20` filtering bit-for-bit comparison, Envelope hand calculation, `run(1)×7 == run(7)`, 6-step continuous vs odd/even mid-way `toJSON`/`saveBinary` snapshot phase continuation byte-for-byte identical, option validation (`0`/negative/decimal/string/`NaN`/Inf/`null`) and snapshot malformed/old-snapshot compatibility |
| `penalty_constraints.js` | Penalty constraint method (`method:"penalty"` + `alpha` default `1e8`): equalDOF 1D transformation-method comparison + `α=1e4/1e6/1e8` error `∝1/α`, constraint forces / equilibrium; 2D/3D, bar 2D, beam 2D lever terms / 3D rigid-body kinematics; LoadControl (Linear/Newton/Broyden), DisplacementControl, ArcLength, failure rollback; validation / mixing / diaphragm / unsupported paths; snapshot JSON+binary round-trip / continuation / transform bytes unchanged / old snapshots / malformed (54/54 checks) |
| `recorder_file_sink.js` | Recorder file sink (Node entry `sink` option: CSV/text written to disk): 2D cantilever 5 steps scalar/vector/text/`every=2`/element field sink creates initial file (header only) + after each successful `Analysis.run()` the file == `rec.toCSV()` (overwrite accumulating, multi-column / sampling preserved); transient / `run(0)` / `flushSink()`; invalid sink / `envelopeRecorder` / missing directory / `run` throws without refresh / refresh write failure; snapshot excludes sink; browser entry static interception check + d.ts; writes to `os.tmpdir()` temp directory and cleans up (34/34 checks) |

## Example A: `Steel01` single bar in tension + Newton iterations

```js
import { Model, Steel01, Truss, NewtonRaphson } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 100, 0);
n1.fix("all");
n2.fix("uy");                                   // single bar: only ux remains free

const bar = m.addElement(
  new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 60, E: 29000, b: 0.01 }) }),
);
m.plainPattern().nodalLoad(n2, { fx: 30 });      // Linear series: t = 1 → P=30, t = 2 → P=60 …

const a = m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }) });
for (let k = 1; k <= 4; k++) {
  const r = a.run(1);
  console.log(k, n2.disp()[0].toFixed(6), bar.axialForce().toFixed(4), r.iterations);
}
```

While the load is below `Fy·A`, the displacement grows linearly with `P`; after yielding, the displacement increment per step becomes `1/b` times the original (`b = 0.01` → tangent stiffness is only 1% of elastic).

## Example B: Fiber column pushover (displacement control)

```js
import {
  Model, Concrete01, Steel01, FiberSection, RectPatch, StraightLayer,
  DispBeamColumn2D, Lobatto, ConstantSeries, DisplacementControl, NewtonRaphson,
} from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 0, 100);                 // cantilever column height 100
n1.fix("all");

const conc = new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });
const sec = new FiberSection({
  patches: [new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 10, nz: 1, material: conc })],
  layers: [
    new StraightLayer({ n: 3, area: 0.8, y: 8, z: [-8, 0, 8], material: steel }),
    new StraightLayer({ n: 3, area: 0.8, y: -8, z: [-8, 0, 8], material: steel }),
  ],
});
const col = m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: sec, integration: new Lobatto({ points: 5 }) }));

// ① Axial compression −80 (dead load)
const pAxial = m.plainPattern(new ConstantSeries());
pAxial.nodalLoad(n2, { fy: -80 });
m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }) }).run(1);

// ② Lateral reference load Fx = 1 + displacement control (ux += 0.05 per step, 80 steps → 4.0)
m.plainPattern().nodalLoad(n2, { fx: 1 });
const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});
for (let k = 0; k < 80; k++) {
  const r = a.run(1);              // r.time = reference load factor (= base shear)
  if ((k + 1) % 10 === 0) {
    const [N, Mi] = col.basicForce();     // [axial force, end moments…]; Mi = base moment
    console.log(n2.disp()[0].toFixed(2), r.time.toFixed(2), Mi.toFixed(1));
  }
}
```

`ForceBeamColumn2D` is used in exactly the same way, just replace `new DispBeamColumn2D(...)` with `new ForceBeamColumn2D(...)` (default integration `Lobatto({ points: 3 })`).

## Example C: Example 6.1 · 2D solid simply supported beam (`FourNodeQuad`)

```js
import { Model, ElasticIsotropic, FourNodeQuad, ConstantSeries } from "fea.js";

const nx = 8, ny = 2, L = 40, H = 10;
const m = new Model({ ndm: 2, ndf: 2 });
const nodes = [];
for (let j = 0; j <= ny; j++)
  for (let i = 0; i <= nx; i++) nodes.push(m.addNode(1 + j * (nx + 1) + i, (L * i) / nx, (H * j) / ny));

nodes[0].fix("ux", "uy");          // bottom-left pinned support
nodes[nx].fix("uy");               // bottom-right roller

const mat = new ElasticIsotropic({ E: 1000, nu: 0.25 });
for (let j = 0; j < ny; j++)
  for (let i = 0; i < nx; i++) {
    const a = 1 + j * (nx + 1) + i;
    m.addElement(new FourNodeQuad({
      nodes: [nodes[a - 1], nodes[a], nodes[a + nx + 1], nodes[a + nx]],
      material: mat, thickness: 1, type: "PlaneStrain",
    }));
  }

const l1 = nx / 2 + 1, l2 = l1 + ny * (nx + 1);
const p = m.plainPattern(new ConstantSeries());
p.nodalLoad(nodes[l1 - 1], { fy: -1 });   // bottom-middle node 5
p.nodalLoad(nodes[l2 - 1], { fy: -1 });   // top-middle node 23

m.analysis("static", { solver: "bandGeneral" }).run(1);
console.log(nodes[l1 - 1].disp());        // [1.045290e-2, -3.235626e-2]
console.log(m.reactions());               // total reaction [0, +2] (+1 at each support)
```

For continuum elements, use `el.stress()` / `el.strain()` to read the stress / strain at each Gauss point; `p.eleLoad(el, ...)` can apply body loads
(`bodyForce`) or edge loads (`surfaceLoad`, `edge` is a 1-based edge number, `values` is the global surface traction, multiplied by thickness in 2D).

## Example D: Example 8.1 · 3D brick cantilever (`Brick`) + 3D `eleLoad`

```js
import { Model, ElasticIsotropic, Brick, SSPbrick, SSPquad, LinearSeries, ConstantSeries } from "fea.js";

const m = new Model({ ndm: 3, ndf: 3 });
const nodes = [];
for (let k = 0; k <= 6; k++)
  for (let j = 0; j <= 2; j++)
    for (let i = 0; i <= 2; i++) {
      const tag = 1 + k * 9 + j * 3 + i;
      nodes[tag] = m.addNode(tag, -1 + i, -1 + j, (10 * k) / 6);
    }
for (let t = 1; t <= 9; t++) nodes[t].fix("ux", "uy", "uz");   // z=0 face fixed

const mat = new ElasticIsotropic({ E: 100, nu: 0.25 });
for (let k = 0; k < 6; k++)
  for (let j = 0; j < 2; j++)
    for (let i = 0; i < 2; i++) {
      const b = 1 + k * 9 + j * 3 + i;
      m.addElement(new Brick({
        nodes: [nodes[b], nodes[b + 1], nodes[b + 4], nodes[b + 3],
                nodes[b + 9], nodes[b + 10], nodes[b + 13], nodes[b + 12]],
        material: mat,
      }));
    }

const p = m.plainPattern(new LinearSeries());
p.nodalLoad(nodes[63], { fx: 0.1, fy: 0.1 });                  // 5 steps → final total load (0.5, 0.5, 0)
m.analysis("static", { solver: "bandGeneral" }).run(5);
console.log(nodes[63].disp());                                 // ≈ [0.980388, 0.980388, -0.291947]

// 3D solid loads (bodyForce / surfaceLoad face 1..6)
const p3 = m.plainPattern(new ConstantSeries());
p3.eleLoad(elBrick, { type: "bodyForce", values: [0, 0, -1] });
p3.eleLoad(elBrick, { type: "surfaceLoad", face: 2, values: [0, 0, -2] });
```

`SSPbrick` (one-point stabilized hexahedron) and `SSPquad` (2D one-point stabilized quadrilateral) are used in the same way as `Brick` and
`FourNodeQuad` respectively; for one-point elements `el.stress()` / `el.strain()` return 6 and 3 values (single integration point).

## Example E: Example 7.1 · 3D curved shell roof (`ShellMITC4`)

```js
import { Model, ElasticMembranePlateSection, ShellMITC4, LinearSeries } from "fea.js";

const m = new Model({ ndm: 3, ndf: 6 });
const nodes = [];
for (let c = 0; c < 3; c++) {
  const sgn = c - 1;                       // -1, 0, +1
  for (let r = 0; r < 9; r++) {
    const z = 5 * r;
    const q = 1 - ((z - 20) / 20) ** 2;    // 0 → 1 → 0
    nodes.push(m.addNode(1 + c * 9 + r, sgn * (20 - 10 * q), 10 * q, z));
  }
}
const sec = new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
for (let c = 0; c < 2; c++)
  for (let r = 0; r < 8; r++) {
    const a = c * 9 + r;
    m.addElement(new ShellMITC4({ nodes: [nodes[a], nodes[a + 1], nodes[a + 10], nodes[a + 9]], section: sec }));
  }
for (let c = 0; c < 3; c++) for (const r of [0, 8]) nodes[c * 9 + r].fix("ux", "uy", "uz", "ry", "rz");

const p = m.plainPattern(new LinearSeries());
p.nodalLoad(nodes[4], { fy: -0.25 });
p.nodalLoad(nodes[13], { fy: -0.5 });
p.nodalLoad(nodes[22], { fy: -0.25 });
m.analysis("static", { solver: "bandGeneral" }).run(5);
console.log(nodes[13].disp());   // ≈ [0, -0.0161535, 0, 0, 0, 0] (5-step total load fy = -5)
```

For the shell shear wall + rigid diaphragm (`rigidDiaphragm({ direction: 2, master: n8, nodes: [n7, n9] })`, normal y i.e. the xz plane),
see `examples/shell_wall_diaphragm.js` and the "Rigid diaphragm" section in [Analysis](/en/guide/analysis); for the full numerical tables see
[Examples](/en/guide/examples) and `examples/README.md`.

## Example F: JS class custom uniaxial material (`js_material_damper.js`)

Register a prototype object with `registerUniaxialMaterial(name, proto)`, then use it as a material spec `{ kind, ...params }`
(see [Materials](/en/guide/materials), "Custom uniaxial materials (JS class registration)"):

```js
import { registerUniaxialMaterial, Model, Truss, NewtonRaphson, DisplacementControl } from "fea.js";

const MyDamperProto = {
  trial: 0, epsP: 0, sig: 0, tan: 0,
  setTrialStrain(strain) {
    this.trial = strain;
    let sig = this.E * (strain - this.epsP), tan = this.E;
    if (sig > this.Fy) { sig = this.Fy; this.epsP = strain - this.Fy / this.E; tan = 0; }
    else if (sig < -this.Fy) { sig = -this.Fy; this.epsP = strain + this.Fy / this.E; tan = 0; }
    this.sig = sig; this.tan = tan;
  },
  stress() { return this.sig; },
  tangent() { return this.tan; },
  commit() { this.commitEpsP = this.epsP; },
  revert() { this.epsP = this.commitEpsP; },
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
console.log(el.axialForce());   // ≈ 10 after yielding
```

It can also be placed in a `FiberSection`'s `RectPatch` / `CircPatch` / `StraightLayer` for use with `DispBeamColumn2D` and other
fiber beams (each fiber clones its own independent state). For the complete script (`Truss` cycling + fiber cantilever pushover), see
`examples/js_material_damper.js` in the repository.

## Example G: Model snapshot and restore (`save_restore_pushover.js`)

Run the model for 5 steps, save, restore, then run 5 more steps; compare with an uninterrupted 10-step run (displacements, reactions, element basic forces, section forces, iteration counts).

```js
const json = m.toJSON();                 // readable JSON (can be saved to a file / transferred)
const bytes = m.saveBinary();            // Uint8Array binary snapshot (more compact)

const m2 = Model.fromJSON(json);         // or Model.loadBinary(bytes)
const n2 = m2.node(2), el = m2.element(1);
m2.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
}).run(1);                              // continue from the saved trial/commit state
```

- Snapshot size (example, step 5): JSON 101,811 characters ↔ binary 47,647 B; round-trip is byte-for-byte identical.
- Example continuous 10 steps vs interrupted-and-restored: max difference over steps 6–10 is **0.000e+0** (0 for both JSON and binary).
- Supported: full nodal state, 8 built-in uniaxial materials, `ElasticIsotropic`, `FiberSection2D`, `ElasticMembranePlateSection`,
  12 built-in elements, `PlainPattern` (series + nodal loads and `eleLoad` converted entries + `loadConst` freeze),
  diaphragms, Rayleigh 4 terms and caches, TRBDF2 odd/even state and history.
- Not supported (explicitly `unimplemented`): non-empty `recorder`/`envelopeRecorder`/`uniformExcitation`,
  plugins and JS class custom objects; analysis configuration such as solver/integrator/step size is not saved (call `analysis(...)` again after restoring).

For the complete script see `examples/save_restore_pushover.js`.

## Example H: BoucWen and Concrete04 uniaxial materials (`materials_boucwen_concrete04.js`)

Both built-in uniaxial materials can be used directly in a `Truss` or at any material position in a fiber section (the `{ kind: "BoucWen" | "Concrete04", ... }` spec is also supported).

```js
const bw = new BoucWen({
  alpha: 0.02, ko: 1000, n: 1, gamma: 0.5, beta: 0.5,
  Ao: 1, deltaA: 0.05, deltaNu: 0.02, deltaEta: 0.02,
});
// classes to import from "fea.js" as needed: Model / Truss / DisplacementControl / NewtonRaphson /
// FiberSection / RectPatch / StraightLayer / DispBeamColumn2D / Lobatto / BoucWen / Concrete04
const c4 = new Concrete04({
  fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000,
  ft: 0.4, etu: 0.001, beta: 0.5,
});

// Uniaxial cycle (displacement control)
const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
n1.fix("all"); n2.fix("uy");
const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: c4 }));
m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.0002 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
}).run(10);
console.log(el.axialForce());
```

They can also be placed in a `FiberSection`'s `RectPatch` / `CircPatch` / `StraightLayer` for use with `DispBeamColumn2D` and other fiber beams:

```js
const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 0, 2);
n1.fix("all"); n2.fix("ux", "uy");
const section = new FiberSection({
  patches: [
    new RectPatch({
      yI: -0.1, zI: -0.1, yJ: 0.1, zJ: 0.1, ny: 4, nz: 4,
      material: new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000 }),
    }),
  ],
  layers: [
    new StraightLayer({
      n: 2, area: 0.001, y: 0.08, z: [-0.08, 0.08],
      material: new BoucWen({
        alpha: 0.02, ko: 1000, n: 1, gamma: 0.5, beta: 0.5,
        Ao: 1, deltaA: 0.05, deltaNu: 0.02, deltaEta: 0.02,
      }),
    }),
  ],
});
```

- `BoucWen`: Bouc–Wen–Baber–Noori smooth hysteresis + strength/stiffness degradation; `F = α·ko·ε + (1−α)·ko·z`, implicit backward Euler + Newton each step;
  all 9 parameters are required. Example 40-step closed loop: `peak σ=46.945879`, `min σ=-47.125582`, loop energy dissipation `0.095365`.
- `Concrete04`: Popovics compression + Karsan–Jirsa unloading/reloading + exponential tension softening; `fpc/epsc0/epscu` are negative, `Ec0 > |fpc/epsc0|`,
  `ft≥0, etu≥0, 0<beta≤1`; example 18-step cycle: compression peak `-4.000000`, tension peak `0.400000`, loop energy dissipation `0.009177`.
- Snapshots: both support `m.toJSON()` / `m.saveBinary()`; restoring and continuing matches the continuous path.
- Complete script: `examples/materials_boucwen_concrete04.js` in the repository (includes the uniaxial cycle and the three-stage fiber section compression-bending test).
