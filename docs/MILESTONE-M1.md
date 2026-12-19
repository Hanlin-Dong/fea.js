# MILESTONE M1 — 线性静力骨架（Truss + Elastic + Static）

> 状态：**完成（2026-12-19）** · 版本 `0.1.0-dev`
> 实现依据：[`specs/M1-01-truss-elastic-static.md`](specs/M1-01-truss-elastic-static.md) · oracle golden：`tests/golden/L1_*.json`（openseespy 3.8.0，dev-only）

---

## 1. 范围与实现清单

| crate | 内容 |
|---|---|
| `feajs-core` | `Node`（坐标 / 固定标记 / trial·commit 位移 / 反力）· `Domain`（BTreeMap arena + `commit_state` / `revert_*`）· trait `UniaxialMaterial`、`Element`、`TimeSeries` · `ElemCtx` · `Linear` / `Constant`（TimeSeries）· `FeaError` · `Response` · `Vector` / `Matrix` · `LogSink` |
| `feajs-materials` | `Elastic`（σ=Eε；commit / revert / clone_box） |
| `feajs-elements` | `Truss`（2D/3D：`K_e=(EA/L₀)[C −C; −C C]`、`N=(EA/L₀)cᵀ(u_j−u_i)` 拉为正、抗力 `[−Nc; +Nc]`） |
| `feajs-numerics` | `SolverKind`（7 种）+ `solve()`：faer 0.24 sparse LU / sparse LLT（对称才走）/ dense LU / diagonal；奇异→`singular`、NaN→`nonFinite` |
| `feajs-analysis` | `assemble_tangent(domain)`（完整 dof COO）· `run_static_step(domain, P, solver)`（划去固定 dof → 解 → `R=Ku−P` → commit） |
| `feajs-api` | `Session`：`new` · `add_node` · `fix_node` · `add_truss` · `plain_pattern(_with)` · `nodal_load` · `run_static(_step)(solver, steps, step_size)` · `node_disp` · `reactions` · `axial_force` · `element_force` · `system_matrix` · `is_fixed` |
| `feajs-wasm` | 类：`Model` `Node` `Elastic` `Truss` `PlainPattern` `Analysis` `ElementRef` `LinearSeries` `ConstantSeries` `LoadControl` `Linear`；错误 → `FeaError{code}` |
| `packages/fea.js` | `scripts/build.mjs` → wasm（node + web 双 target）+ facade（变参 shim：`n.fix(...)`→`__fix(array)`、`m.addNode(tag, x, y)`→数组）+ `index.d.ts` |
| JS 测试 | `tests/js/l1_*.test.ts`（**vitest**，`pnpm test`） |

## 2. 对拍数字（oracle：OpenSeesPy 3.8.0，`rtol 1e-10, atol 1e-12`）

| golden | 内容 | 关键值 |
|---|---|---|
| `L1_example1_1.json` | Example 1.1 · 2D 三杆桁架 | `u4 = [0.5300927771322838, −0.1778936384693177]`；`N = [43.935189, −57.546322, −55.311439]` |
| `L1_truss_3d.json` | 3D 三脚架桁架 | `u4 = [0.0020145866915523463, 0.0004368334087564064, −0.0013444891863884745]`；ΣR = (−10, +5, +20) |
| `L1_multistep.json` | LoadControl 多步 + TimeSeries | `LinearSeries` → `[1, 2, 3]`；`ConstantSeries` → `[1, 1, 1]` |

6 种直接法（`bandGeneral` / `bandSPD` / `fullGeneral` / `profileSPD` / `sparseGeneral` / `sparseSYM`）在 2D/3D 上都过 golden，互差 ≤ 1e-12；`diagonal` 单独有单测。

## 3. OpenSees 语义对齐（本机 oracle 实测）

- **LoadControl**：每步 `t += stepSize`（默认 1）；荷载 `P(t) = pattern_factor · series.factor_at(t) · p_load`，**无额外 λ 乘子**（`L1_multistep` + `LoadControl 0.5` 探针：t=0.5,1.0,1.5 → u=0.5,1.0,1.5）。
- **轴向力符号**：受拉为正；单元节点力 `K_e d = [−Nc; +Nc]`；`R = Ku − P`（`ΣR + ΣP = 0`）。
- **反力展开**：节点 tag 升序 × ndf；自由 dof 上 ≈ 0。
- solver 字符串 → faer 分解映射（`bandGeneral`/`sparseGeneral` → sparse LU；`bandSPD`/`profileSPD`/`sparseSYM` → sparse LLT，非对称/失败回退 sparse LU；`fullGeneral` → dense LU；`diagonal` → 自写）。

## 4. 测试与验证（本机实测）

| 项 | 结果 |
|---|---|
| `cargo test --workspace` | **38 passed, 0 failed**（core 8 · materials 4 · elements 6 · numerics 5 · analysis 1 · api 集成 13（`l1_example1_1` 3 / `l1_multistep` 4 / `l1_queries` 5 / `l1_truss_3d` 1）· wasm 1） |
| `cargo clippy --workspace --all-targets -- -D warnings` | clean |
| `cargo fmt --all --check` | clean |
| `pnpm test`（vitest 5.1.2） | **4 files / 26 tests passed** |
| `pnpm build:js` | wasm node + web target 构建通过 |
| `node examples/*.js` | 4 个示例全部可跑（`examples/README.md` 有预期输出） |

## 5. 已知缺口 / 推迟

- **`numberer`（rcm）**：按决定**暂缓**——现在固定按节点 tag 升序（= plain）；传 `numberer` 选项 → `unimplemented`。
- `constraints` 选项（`plain` 之外）：未实现 → `unimplemented`。
- 多 pattern 叠加、`Path`/`Trig` 时间序列、非线性（Steel01/Concrete01/Newton）→ M2。
- 动力（Newmark / HHT / transient）→ M3。连续体（Tri31 / quad / brick）→ M4。
- `systemMatrix()` 只有 COO 稀疏格式（无 dense 选项）；不含约束消去/变换后的矩阵。
- `analysis` 的 `kind` 只有 `"static"`；`integrator` 只有 `LoadControl`；`algorithm` 只有 `Linear`。
- wasm 体积门槛 / wasm-opt / Playwright E2E → M5。
- CLI（`feajs run model.js`）未接（`feajs-cli` 仍是 `--version` 空壳）。
- `m.dispose()` / 句柄失活语义 → M5 前后补。

## 6. 复现

```bash
export PATH="$HOME/.cargo/bin:$PATH"
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
pnpm install && pnpm build:js && pnpm test
node examples/example1_1.js && node examples/truss_3d.js
node examples/multistep_loadcontrol.js && node examples/queries.js
# oracle（dev-only）：oracle/.venv/Scripts/python.exe oracle/gen.py [L1_example1_1]
```

## 7. 下一里程碑（M2）

见 [`02-feajs-开发计划.md`](02-feajs-开发计划.md) §6 M2：`ElasticBeamColumn2D/3D`、`FiberSection`、`Steel01` / `Concrete01`、`NewtonRaphson` + 收敛判据、`DisplacementControl`、`forceBeamColumn` vs `dispBeamColumn` 对拍（L2）。
