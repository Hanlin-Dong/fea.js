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

## Branching & versioning

- **`dev`**：日常开发分支（功能 / 里程碑切片都合入这里）。
- **`master`**：只放发行版（release）；每个发行提交在 `master` 上打 tag `v0.0.x`。
- 版本命名：开发期统一 **`0.0.x`**（语义化版本，`MAJOR=0, MINOR=0`，只递增 `PATCH`）。例如首个发行 `0.0.1`，下一发行 `0.0.2`。
- `dev` 分支的 `Cargo.toml` / `packages/fea.js/package.json` 写**下一个待发行版本**并带 `-dev` 预发布后缀（如 `0.0.2-dev`）；`master` 发行提交写正式版（如 `0.0.1`）并打 `v0.0.1` tag。
- 发行流程：`dev` 验收 → 合入 `master` → 在 `master` 把版本改为 `0.0.x`、提交并 `git tag v0.0.x` → push（`master` 推送会触发 GitHub Pages 重建：用户文档 + 模拟器）。

## Dev commands (M0)

```bash
export PATH="$HOME/.cargo/bin:$PATH"
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
wasm-pack build crates/feajs-wasm --target nodejs --dev
```
