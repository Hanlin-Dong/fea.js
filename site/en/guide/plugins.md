# Plugins and Custom Materials

fea.js lets you extend the analysis capabilities with your own materials or elements: you can **register a JS class material with zero build step**, or **load a `.wasm` plugin at runtime** in the browser / Node (a uniaxial material or a custom element). Built-in materials and plugins go through the same registry / element path, so they are used the same way.

## 1. JS class uniaxial material (`registerUniaxialMaterial`)

```js
import {
  registerUniaxialMaterial,
  Model,
  Truss,
  DisplacementControl,
  NewtonRaphson,
} from "fea.js";

const MyDamperProto = {
  eps: 0, sig: 0, commitStrain: 0, commitSig: 0,
  setTrialStrain(strain) {
    this.eps = strain;
    this.sig = this.E * strain; // E on the spec object is shallow-copied onto the instance
  },
  stress() { return this.sig; },
  tangent() { return this.E; },
  commit() { this.commitStrain = this.eps; this.commitSig = this.sig; },
  revert() { this.eps = this.commitStrain; this.sig = this.commitSig; },
  clone() {
    const c = Object.create(MyDamperProto);
    Object.assign(c, this);
    return c;
  },
};
registerUniaxialMaterial("MyDamper", MyDamperProto);

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
n1.fix("all"); n2.fix("uy");
const el = m.addElement(
  new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper", E: 1000 } }),
);
m.plainPattern().nodalLoad(n2, { fx: 1 });
m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
}).run(1);
```

- **Required methods**: `setTrialStrain(strain, rate)` · `stress()` · `tangent()` · `commit()` · `revert()`;
  **optional**: `getStrain()` · `initialTangent()` · `revertToStart()` · `clone()`.
- Each material instance is created with `Object.create(proto)`; own properties of the spec object other than `kind` are shallow-copied onto the instance.
  Keep state in own properties of `this` (not on the shared prototype).
- The registered name must be non-empty and must not collide with a built-in or another registered material; a missing method → `FeaError` (`code = "badArgs"`).
- The material can be used anywhere a uniaxial material is accepted: `Truss`, `FiberSection` (`RectPatch` / `StraightLayer` / `CircPatch`), and so on.
- Every material call crosses the wasm↔JS boundary, which is fine for teaching and prototyping; for performance-sensitive models prefer built-in materials or compile a WASM plugin.

## 2. WASM plugins (`loadWasmPlugin`)

`loadWasmPlugin(source, opts)` works in Node, browsers and Workers: pass a URL string (`fetch` inside a browser/Worker),
an `ArrayBuffer` / `Uint8Array` (Node `Buffer`), or a `WebAssembly.Module`, to load a self-contained
`.wasm` plugin (ABI version 1). Returns `{ name, kind, materials | elements, abiVersion }`.

### 2.1 Uniaxial material plugin

```js
import { readFileSync } from "node:fs";
import { loadWasmPlugin, Model, Truss, DisplacementControl, NewtonRaphson } from "fea.js";

const info = await loadWasmPlugin(
  readFileSync("apps/web/public/plugins/my-damper/plugin.wasm"),
  {
    manifest: {
      name: "my-damper",
      abi_version: 1,
      kind: "uniaxial",
      materials: [{ name: "MyDamper", kind: "uniaxial" }],
    },
  },
);
// { name: "MyDamper", kind: "uniaxial", materials: ["MyDamper"], abiVersion: 1 }

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
n1.fix("all"); n2.fix("uy");
const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper" } }));
m.plainPattern().nodalLoad(n2, { fx: 1 });
m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
  algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 30 }),
}).run(1);
el.axialForce(); // 0.9952736318407962
```

- In a browser / Worker: `await init()` first, then `await loadWasmPlugin("/plugins/my-damper/plugin.wasm", { manifest })`
  (the browser simulator's "WASM plugin · MyDamper cantilever" example does exactly this).
- `opts`: `manifest` (describes name/kind/material or element list), `manifestUrl` (`fetch` that URL when no manifest is passed),
  `name`, `kind` (`"uniaxial"` or `"element"`). Without a manifest, the material name exported by the plugin is used.
- Name mismatch, ABI version other than 1, missing required exports, wasm with imports, or bad bytes → `FeaError`, `code = "abiMismatch"`.
- Loading the same plugin repeatedly in one process (same kind + name + source) is idempotent: it returns the same `info`, does not register again and does not throw;
  the first registration of a given name wins. Reserved keys such as `__h` / `__proto__` in plugin material specs are ignored.
- Plugin materials use the fixed parameters inside the plugin; handles are not destroyed automatically (they live as long as the instance and are reclaimed on page unload).

### 2.2 Custom element plugin (example `Truss2`)

`Truss2` is a 2-node 2D spring element (the model must be `ndm = 2, ndf = 2`) with both axial stiffness `ka` and transverse stiffness `kt`:

```js
import { readFileSync } from "node:fs";
import { loadWasmPlugin, Model } from "fea.js";

await loadWasmPlugin(readFileSync("apps/web/public/plugins/truss2/plugin.wasm"), {
  manifest: {
    name: "truss2",
    abi_version: 1,
    kind: "element",
    elements: [{ name: "Truss2", kind: "element", nnodes: 2, ndm: 2, ndf: 2 }],
  },
});

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 3, 4);
n1.fix("all");
const el = m.addElement({ kind: "Truss2", nodes: [n1, n2], ka: 100, kt: 40 });
m.plainPattern().nodalLoad(n2, { fx: 2, fy: 1 });
m.analysis("static", { solver: "bandGeneral" }).run(1);
el.force();       // Float64Array(4) = global nodal force [f1x, f1y, f2x, f2y] = K·u
m.systemMatrix(); // includes this element's stiffness contribution
```

- `nodes` must be two distinct node handles; `ka` and `kt` must be finite numbers; the model must be `ndm = 2, ndf = 2`, otherwise
  `FeaError("badArgs")`.
- Formulas: `e = (dx/L, dy/L)`, `t = (−e_y, e_x)`, `A = ka·e·eᵀ + kt·t·tᵀ`, `K = [[A, −A], [−A, A]]`;
  nodal force `f = ka(e·u_rel)e + kt(t·u_rel)t`, resisting vector `[−f, +f]`.
- `kt = 0` is equivalent to an ordinary 2D two-force bar (axial stiffness `ka = E·A/L`); with `kt > 0` it has transverse stiffness.
- Plugin elements have no mass, do not support `eleLoad`, and do not expose axial force / section force queries.

## 3. Errors and limitations

| Situation | Error code |
|---|---|
| ABI version mismatch / missing required export / wasm with imports / bad wasm / name or manifest mismatch | `abiMismatch` |
| Unknown option / invalid `source` / invalid plugin material or element spec (nodes, dimensions, `ka/kt`, zero length, etc.) | `badArgs` |
| `fetch` failure / HTTP non-2xx | `io` |
| Plugin method returns failure / handle creation fails | `other` |

- One `.wasm` provides one uniaxial material or one 2-node 2D element; single-threaded; no imports; ABI version 1.
- Plugins are not a security sandbox: only load `.wasm` or JS code from trusted sources.
- Browser example: open the browser simulator and choose "WASM plugin · MyDamper cantilever"; at runtime it `fetch`es
  `/plugins/my-damper/plugin.wasm` and solves a 10-step cantilever; you can click run again on the same page (same results, no repeated fetch).

For native dynamic library plugins (Rust) and the full SDK documentation, see `docs/plugins.md` in the repository.
