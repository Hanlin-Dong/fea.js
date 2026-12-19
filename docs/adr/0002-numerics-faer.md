# ADR-0002 · 数值层：faer（纯 Rust）+ 自写对角；不自写 banded/skyline

- 状态：**Accepted（M0 spike 已做完，2026-12-18）**
- 相关：[`../06-Rust科学计算库与WebGPU对比.md`](../06-Rust科学计算库与WebGPU对比.md) · [`../02-feajs-开发计划.md`](../02-feajs-开发计划.md) §3.6

## 决策

- 线性代数主力：**`faer = "=0.24.x"`**，`default-features = false`，`features = ["std", "linalg", "sparse", "sparse-linalg"]`（**不开 `rayon`**：浏览器无 wasm threads）。
- solver 字符串 → faer 分解映射：
  - `bandGeneral` / `sparseGeneral` → faer sparse LU（+AMD）
  - `bandSPD` / `profileSPD` → faer sparse LLT（失败回退 LDLT）
  - `sparseSYM` → faer sparse LDLT
  - `fullGeneral` → faer dense LU
  - `diagonal` → 自写（10 行）
- **删掉**原计划的 banded LU / banded Cholesky / skyline 自写（~600–800 行）。
- 迭代（CG）、特征值（Lanczos）：M7 后置；能复用 faer 的就复用（注意 `unstable` feature 的 API 需核实）。
- 锁 `=0.24` 小版本；升级走 ADR + 全量测试。
- **WebGPU 不在 v0.1**（M8，见 `05-GPU-WebGPU-加速路线.md`）。

## M0 spike 结果（2026-12-18，Gate 通过 ✅）

**环境**：Windows 10 · rustc 1.100.1 (x86_64-pc-windows-gnu) · faer 0.24.4（`std/linalg/sparse/sparse-linalg`，无 rayon）· release profile（`opt-level="z"`, `lto`, `codegen-units=1`, panic abort, strip）· 单线程。
**模型**：3 dof/node 的 m×m 网格模式（块对角 4·I₃、邻块 −I₃、边界 +1 → SPD，带宽 ≈ m）；探针代码 `crates/feajs-numerics/examples/spike_faer.rs` + `feajs_numerics::spike::grid_llt`（wasm 里导出为 `spike_llt`）。

### 体积（wasm32-unknown-unknown，release）

| 构建 | raw wasm | gzip -9 |
|---|---|---|
| 基线：只有 `version()` | 31,463 B | — |
| **+ faer（sparse LLT + LU + 装配 + 探针）** | **292,949 B**（+261,486 B ≈ **+255 KB**） | 97,543 B |
| 经 wasm-bindgen 处理后（`bg.wasm`） | 262,192 B | **90,906 B（≈ 89 KB）** |

→ 远低于预算（raw ≤ 1.5 MB / gz ≤ 500 KB）。结论：**faer 的体积代价可接受**。

### 速度（单线程；host = 本机 x86_64 release；wasm = node 22 加载 release wasm）

| DOF (n) | m | nnz | host LLT | host LU | wasm LLT（node） | 残差 ‖Ax−b‖∞ |
|---|---|---|---|---|---|---|
| 972 | 18 | 4,644 | 2.0 ms + 0.14 ms | 4.9 ms + 0.14 ms | ~8–16 ms | 2.2e-15 |
| 10,092 | 58 | 49,764 | 28.7 ms + 1.22 ms | 99.8 ms + 1.52 ms | **~109–132 ms** | 5.8e-15 |
| 100,467 | 183 | 500,139 | 267 ms + 63.7 ms | 808 ms + 68.2 ms | **~1,533 ms** | 6.7e-15 |

- 精度：残差 ≤ 6.7e-15（f64 直接法，符合预期）。
- wasm ≈ host 的 **3.5–4.6×** 慢（无 AVX、无多线程）——在预期内。
- **10k DOF 约 0.1 s / 100k DOF 约 1.5 s**（单次 LLT+解）；M1–M5 的目标模型规模（< 5–10 万 DOF、载荷步不多）**够用**。若某天成为瓶颈 → M7 的迭代法/AMG 或 M8 的 GPU（另议）。
- 注意：`strip = true` 会让 wasm-bindgen 报 `target_features custom section is missing` 警告（无害；上 wasm-opt 时再调）。

## 后果

- `feajs-numerics` 从 ~3k 行缩到 ~1.5k 行。
- 风险 R10：faer 0.x API 会动；锁版本 + 测试（已锁 `=0.24.4`）。
- M1 清理（已完成 2026-12-19）：`feajs-wasm::spike_llt` 与 `feajs_numerics::spike` 已删；基准保留为 `crates/feajs-numerics/examples/bench_sparse.rs`（`cargo run --release -p feajs-numerics --example bench_sparse`）。

## 修订（M3-04，2026-12-19）：`bandGeneral` 增加自写带状 LU 快速路径

- 事实：faer 的 `sp_lu()` 每次调用都重建 symbolic（+AMD）分析；1000 dof 三对角真 release 实测 ~1.48 ms/次（native），
  占单步时程的一半以上；1000 dof × 1000 步 Newmark 门限（wasm < 2 s）靠它过不去。
- 决定：`bandGeneral` 先走**自写带状 LU（部分主元）**（`crates/feajs-numerics/src/banded.rs`，`kl/ku` 由三元组带宽定，
  行主序带状存储宽 `2kl+ku+1`，LAPACK `dgbtrf` 布局，前代交替「换 b / 减乘子」）；`n·(2kl+ku+1) > 4·10⁶` 时回退 faer sparse LU。
  `sparseGeneral` / `bandSPD` / `profileSPD` / `sparseSYM` / `fullGeneral` / `diagonal` 映射不变。
- 影响：原「不自写 banded LU」仅限 `bandGeneral` 的快速路径（~200 行含测试）；带主元的带状 LU 与 faer sparse LU 只差末位舍入，
  golden（rtol 1e-9）与对拍断言全过；6×6 以内小系统的行为与之前一致（`l1_*` / `l2_*` 全部通过）。
- 另：`[profile.release]` `opt-level` `"z"` → `3`（M3-04 性能；wasm raw 705 KB → 725 KB，仍 ≤ 1.5 MB）；
  `wasm-pack --release` 的 `wasm-opt` 因本机无法下载 binaryen 而禁用（`crates/feajs-wasm/Cargo.toml`
  `[package.metadata.wasm-pack.profile.release] wasm-opt = false`）。⚠ 该字段是**包级配置，对所有 release 构建
  （含 CI / 发布）生效**，属长期取舍：当前 raw ≈ 708 KB（预算 ≤ 1.5 MB）余量充足；日后要启用 wasm-opt，
  可在 CI 安装 binaryen 后删掉该字段（本机仍可保留跳过）。
