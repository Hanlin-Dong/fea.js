# About fea.js

**fea.js** is a structural finite element library for the Web: the numerical kernel is written in Rust and compiled to WebAssembly, exposing only a JS class API (TypeScript type declarations ship with the package).

## Current status

| Item | Details |
|---|---|
| Version | `0.0.2-dev` (development branch; latest release `0.0.1`; `import { version } from "fea.js"`) |
| Analysis types | Static (linear + material/geometric nonlinearity) · dynamic time-history (Newmark / HHT / TRBDF2) |
| Elements | `Truss` · `ElasticBeamColumn2D` · `ElasticBeamColumn3D` · `ZeroLengthSection` · `DispBeamColumn2D` · `ForceBeamColumn2D` · `FourNodeQuad` · `Tri31` · `SSPquad` · `Brick` · `SSPbrick` · `ShellMITC4` |
| Materials / sections | `Elastic` · `ElasticIsotropic` · `ElasticMembranePlateSection` · `Steel01` · `Steel02` · `ElasticPP` · `Concrete01` · `Concrete02`; fiber sections: `RectPatch` · `CircPatch` · `StraightLayer` (`FiberSection`) |
| Analysis | `LoadControl` · `DisplacementControl`; `Linear` · `NewtonRaphson` · `ModifiedNewton`; 7 linear solvers; `rigidDiaphragm` (static) · `eleLoad` (body/edge/surface/full shell face) · `stress()/strain()` |
| Numerics | f64 throughout; pure-Rust direct solvers (`faer`); wasm package (Node / browser) |

## License and attribution

- License: **MIT OR Apache-2.0** (either one).
- fea.js is a **clean-room independent implementation**: rewritten from the formulas in public textbooks, papers, and manuals, and contains no source code from any third-party finite element software.
- **Not affiliated with OpenSees, UC Berkeley or PEER.** This project has no connection to OpenSees, the University of California, Berkeley, or PEER; all API names, package names, and documentation are this project's own naming.

## Documentation

- This site is the **user documentation** (source in the repository's `site/`, built with VitePress: `pnpm docs:dev` for local preview, `pnpm docs:build` for the static site).
- For project source, examples, and contribution guidelines, see `README.md` and `CONTRIBUTING.md` at the repository root.
