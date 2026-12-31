# Getting Started

fea.js is a **finite element library you can `import` directly in the browser / Node**: the Rust kernel is compiled to WebAssembly and exposes only a JS class API.

```js
import { Model, Elastic, Truss } from "fea.js";
```

## 1. Installation

> The current development version is `0.0.2-dev` (latest release `0.0.1`).

```bash
# In the fea.js repository: install JS dependencies and build the wasm package
pnpm install
pnpm build:js          # → packages/fea.js/dist (two entries: node + browser)

# Then you can import "fea.js" from node at the repository root
node examples/example1_1.js
```

In the browser (with a bundler such as Vite):

```js
import { init, Model, Elastic, Truss } from "fea.js";
await init();          // the browser entry must initialize wasm first (init is an async no-op in the Node entry)
```

## 2. First model: a 2D three-bar truss

```js
import { Model, Elastic, Truss } from "fea.js";

// ① Model: 4 nodes, 2 DOFs per node (ux, uy)
const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 144, 0);
const n3 = m.addNode(3, 168, 0);
const n4 = m.addNode(4, 72, 96);

// ② Supports: fix ux, uy at nodes 1, 2, 3
n1.fix("ux", "uy");
n2.fix("ux", "uy");
n3.fix("ux", "uy");

// ③ Material (reusable) + three truss elements
const steel = new Elastic({ E: 3000 });
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 5,  material: steel }));
const e3 = m.addElement(new Truss({ i: n3, j: n4, A: 5,  material: steel }));

// ④ Load: Plain pattern, (Fx, Fy) = (100, −50) at node 4
const p = m.plainPattern();
p.nodalLoad(n4, { fx: 100, fy: -50 });

// ⑤ Static analysis: LoadControl(1) + Linear by default
const a = m.analysis("static", { solver: "bandSPD" });
const res = a.run(1);            // { ok: true, steps: 1, iterations: [1], time: 0 }

// ⑥ Results
n4.disp();          // Float64Array [0.5300927771322838, -0.1778936384693177]
m.reactions();      // Float64Array (node tag ascending × ndf)
e1.axialForce();    // 43.93518887597903 (tension positive)
```

Expected output (`node examples/example1_1.js`):

```text
run(1): ok=true steps=1 iterations=[1]
node 4 disp  : [0.530093, -0.177894]
reactions    : [-26.361113, -35.148151, -34.527793, 46.037058, -39.111093, 39.111093] ...
axial forces : [43.935189, -57.546322, -55.311439]  (tension +)
```

## 3. 3D is just as direct

```js
const m = new Model({ ndm: 3, ndf: 3 });
const n1 = m.addNode(1, 0, 0, 0);
const n2 = m.addNode(2, 100, 0, 0);
n1.fix("all");                     // fix all three translations
const el = m.addElement(new Truss({ i: n1, j: n2, A: 2, material: new Elastic({ E: 29000 }) }));
```

## 4. Shells and rigid diaphragms (3D flat shell)

```js
import { Model, ElasticMembranePlateSection, ShellMITC4, ConstantSeries } from "fea.js";

const m = new Model({ ndm: 3, ndf: 6 });          // per node [ux, uy, uz, rx, ry, rz]
const n1 = m.addNode(1, 0, 0, 0);
const n2 = m.addNode(2, 1, 0, 0);
const n3 = m.addNode(3, 1, 1, 0);
const n4 = m.addNode(4, 0, 1, 0);
const sec = new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.1 });
const sh = m.addElement(new ShellMITC4({ nodes: [n1, n2, n3, n4], section: sec }));
n1.fix("all"); n4.fix("all");                      // clamped left edge

// Rigid diaphragm (static only): constrain top-plane slave node n3 to master node n2 in ux / uy / rz
m.rigidDiaphragm({ direction: 3, master: n2, nodes: [n3] });

const p = m.plainPattern(new ConstantSeries());
p.nodalLoad(n3, { fx: 0.2 });
const a = m.analysis("static", { solver: "bandGeneral" });
const res = a.run(1);
sh.stress();   // Float64Array(24): 4 GP × [N11, N22, N12, M11, M22, M12]
```

## 5. What you can do now

| Area | Support |
|---|---|
| Model dimensions | 2D / 3D; `ndm` 1–3, `ndf` 1–6 (choose according to the element's requirements) |
| Elements | `Truss` · `ElasticBeamColumn2D` · `ElasticBeamColumn3D` · `ZeroLengthSection` · `DispBeamColumn2D` · `ForceBeamColumn2D` · `FourNodeQuad` · `Tri31` · `SSPquad` · `Brick` · `SSPbrick` · `ShellMITC4` |
| Materials | `Elastic` · `ElasticIsotropic` · `Steel01` · `Steel02` · `ElasticPP` · `Concrete01` · `Concrete02` |
| Sections | `FiberSection` + `RectPatch` / `CircPatch` / `StraightLayer`; shell section `ElasticMembranePlateSection`; integration `Legendre` / `Lobatto` |
| Analysis | Static: `LoadControl` / `DisplacementControl`; `Linear` / `NewtonRaphson` / `ModifiedNewton`; element loads `eleLoad` (body/edge/surface); rigid diaphragm `rigidDiaphragm` (static only) |
| Results | `node.disp()` · `m.reactions()` · `m.systemMatrix()` · `ElementRef` queries (`axialForce` / `force` / `basicForce` / `basicDeformation` / `sectionForce` / `sectionDeformation` / `stress` / `strain`) |

Next: [Core Concepts](/en/guide/concepts) · [API Reference](/en/guide/model) · [Examples](/en/guide/examples)
