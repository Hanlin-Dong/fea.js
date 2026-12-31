---
layout: home

hero:
  name: fea.js
  text: Structural finite element analysis in the browser
  tagline: A Rust kernel → WebAssembly, exposing only a JS class API; import it directly in the browser or in Node.
  actions:
    - theme: brand
      text: Getting Started
      link: /en/guide/getting-started
    - theme: alt
      text: Core Concepts
      link: /en/guide/concepts

features:
  - title: Pure front end · a single npm package
    details: No server and no native dependencies; import "fea.js" in the browser or in Node to build models, solve them, and read results.
  - title: Class-based API
    details: Model → Node → material → element → analysis → results. Call n4.disp(), m.reactions(), and e1.axialForce() directly.
  - title: Nonlinear materials and fiber sections
    details: Linear elastic, bilinear steel, Giuffré–Menegotto–Pinto steel, Kent–Scott–Park concrete (with tension softening), elastic-perfectly plastic; fiber-section beam-columns (displacement-based / force-based).
  - title: 2D / 3D beam-columns, trusses, continua and shells
    details: Truss · ElasticBeamColumn2D / 3D · DispBeamColumn2D · ForceBeamColumn2D · PDelta2D · FourNodeQuad / Tri31 / SSPquad (2D) · Brick / SSPbrick (3D solids) · ShellMITC4 + ElasticMembranePlateSection (shells) · rigidDiaphragm (static rigid diaphragm) · ElasticIsotropic · eleLoad body/edge/surface loads · stress()/strain().
  - title: Nonlinear static analysis
    details: LoadControl / DisplacementControl · ArcLength (arc-length method to pass softening limit points; only supports NewtonRaphson / ModifiedNewton) · MinUnbalDispNorm (adaptive load steps) · 7 static convergence algorithms (Linear / NewtonRaphson / ModifiedNewton / NewtonLineSearch / Broyden / BFGS / KrylovNewton) · automatic rollback to the last converged step on failure.
  - title: Eigenvalue / modal analysis
    details: m.eigen(numModes?) solves K φ = λ M φ on the free DOFs using the current tangent stiffness K and nodal/element mass M, returning eigenvalues / frequencies / periods / M-normalized mode shapes (without modifying model state); usable to track tangent-frequency changes under nonlinearity.
  - title: Stable error model
    details: Every error is a FeaError (name + stable code) — badArgs / nonFinite / singular / convergence / unimplemented …
  - title: Browser simulator v0.1
    details: A built-in front-end simulator — Monaco editor + wasm running in a Worker + Three.js deformation animation; includes Example 1.1 / 3.1 / 3.3 / 6.1, with deformation animation and result panels for the 2D steel frame pushover (Example 3.1) and the 3D space frame linear loading (Example 3.3). See the "Browser Simulator" page.
---
