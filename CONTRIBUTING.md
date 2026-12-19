# Contributing to fea.js

## Clean-room rules (MUST follow)

1. **Never copy or translate** OpenSees C++ source (including comments, variable names, magic numbers, file structure, documentation text).
2. Every material / element file states its **formula source** (paper / code standard / textbook) in the file header; do not cite OpenSees `.cpp` files.
3. Implement from `docs/` specs and public papers only. If in doubt: read the paper, not the OpenSees source.
4. Upstream `tests/` and `EXAMPLES/` are for **local behaviour comparison only** — never commit them, never ship them. All shipped tests are written by us.
5. Public names / packages / domains / logos must not be confusable with OpenSees / UC Berkeley / PEER. Docs carry the "not affiliated" notice.

## Conventions

- License header on every source file: `// SPDX-License-Identifier: MIT OR Apache-2.0`.
- `#![forbid(unsafe_code)]` in every crate.
- Errors: `FeaError { code }` — `badArgs · notFound · nonFinite · singular · convergence · unimplemented · disposed · abiMismatch · io · other`.
- NaN/Inf inputs must produce `FeaError::NonFinite`, never a panic and never Infinity.
- Every new element/material needs **≥ 2 oracle-checked test cases** before it lands.

## Dev commands (M0)

```bash
export PATH="$HOME/.cargo/bin:$PATH"
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
wasm-pack build crates/feajs-wasm --target nodejs --dev
```
