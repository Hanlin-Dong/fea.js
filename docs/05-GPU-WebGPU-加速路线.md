# GPU / WebGPU 加速路线（能否用浏览器的 GPU 来算）

> 状态：调研结论 + 后置路线（**不进 v0.1**；列为 **M8**，先 1–2 周 spike 再决定投入）
> 日期：2026-12-18 · 配套：[`02-feajs-开发计划.md`](./02-feajs-开发计划.md) §3.6 / M7

---

## 0. 一句话结论

**能实现，但不能「把 LAPACK 换成 GPU」那么简单。**
WebGPU 在 2026 年已经三大引擎齐备（Chrome 113+ / Safari 26 / Firefox 141+），Rust 的 `wgpu` 也能编到 wasm 走浏览器 WebGPU。
**关键约束：WGSL 没有 f64**（只有 i32/u32/f32/f16，f64 提案 gpuweb#2805 从 2022 年开到现在还是 open）。
所以正确姿势是 **混合精度**：**CPU(f64) 外层 + GPU(f32) 内层**（迭代改进：残差/范数/直接分解留 CPU，PCG/SpMV/matrix-free 算子放 GPU）—— 这是 Göddeke–Strzodka–Turek (2007) 的配方，近年的误差分析（arXiv:2510.11379）也支持它。
**GPU 只适合一部分内核**：SpMV / PCG、matrix-free 乘积、**显式动力学**（每步 element-by-element，最契合）、批量材料/单元更新。
**稀疏直接分解（SuperLU / UMFPACK 那一类）不适合 GPU** → 留 CPU（`faer` via wasm）。
**小模型不适合 GPU**（一次 dispatch 24–71 µs）→ 用 DOF 阈值（< ~1 万 DOF 走 CPU）+ 自动回退。

---

## 1. 事实核查（2026-12 核实）

### 1.1 浏览器支持（WebGPU 已齐）

| 引擎 | 支持 |
|---|---|
| Chrome / Edge | 113+（Windows D3D12、macOS、ChromeOS）；Android Chrome 121+（Android 12+、Qualcomm/ARM GPU）；Linux 推进中 |
| Firefox | 141（Windows，2025-07）；145（macOS Tahoe 26、Apple Silicon）；Linux / Android / Intel Mac 推进中 |
| Safari | 26（macOS Tahoe 26 / iOS 26 / iPadOS 26 / visionOS 26，2025-09） |

→ 桌面三大引擎都有；但 **不保证每台设备都有**（旧浏览器、Linux 部分、移动端）→ `if (!navigator.gpu) 回退 CPU`，`requestAdapter()` 也可能返回 null。

### 1.2 WGSL 的数值能力（决定性约束）

- 标量只有 `i32` / `u32` / `f32`（`f16` 需 `shader-f16` 特性）——**没有 f64**。
- `gpuweb/gpuweb#2805`（f64 提案）：**open**，里程碑 "Milestone 4+"，10 条评论，最后更新 2025-12-15。Chrome WebGPU 负责人（2025-08）："还没开始干……工作量很大……消费级 GPU 上 f64 常慢 8 倍"。→ **不要等 f64**。
- **没有浮点 atomic**（`atomic<T>` 只有 i32/u32）→ 装配只能 gather / 着色（colouring）/ 整数技巧。
- 默认 limits：128 MiB storage binding、256 MiB buffer、8 storage buffers/stage、65 535 workgroups/dim、256 invocations/workgroup。真实桌面适配器 1–2 GiB buffer（`requestDevice({requiredLimits})` 按 adapter limits 申请）。
- 无 COOP/COEP 也能用 WebGPU（单线程 WASM + WebGPU 没问题）；线程（WASM threads）才需要。

### 1.3 开销与现实的量级（M2 级硬件，back-of-envelope）

- **dispatch 开销**：24–36 µs（Vulkan）/ 32–71 µs（Metal）（arXiv:2604.02344，2026-02）。一次 PCG 迭代 ~8 次 dispatch → 0.3–0.5 ms 开销 → **< ~10k DOF 的模型别上 GPU**（CPU 更快）。
- **1M DOF 3D 弹性（hex8）**：CSR f32 ~81 nnz/行 → 650 MB（超默认 binding，要 request limits 或 chunk/matrix-free）。SpMV ≈ 6.5 ms（100 GB/s）；一次 PCG 迭代 8–10 ms；Jacobi-PCG 要 1000–3000 迭代 → **10–30 s**；带聚合 AMG 预条件器 → **1–3 s**。
- **matrix-free hex8**（共享 24×24 K_e）：每元素只读 8 节点 id + 24 位移 ≈100 B/elem（vs 1.6 kB/elem CSR）→ compute-bound，每迭代比 CSR 快 2–4×。
- **wgpu vs 直连**：M3 Max 上比直连 Metal/Vulkan 慢 1.65–2×（wgpu v23–v25）；带宽型 SpMV 浏览器 WebGPU 预计在原生 1.2–2× 之内。
- **永远不要每迭代回读点积**（readback 会毁掉性能）→ 在 GPU 上算 `rᵀr`，每 k 次迭代回读一次判收敛。

### 1.4 Rust 侧

- `wgpu` 支持 `wasm32-unknown-unknown` → 浏览器 WebGPU 后端（**在 wasm 里调 GPU** 的正路）。
- `faer` 0.24（纯 Rust，2026-06）有真正的稀疏 LLT/LDLT/LU/QR + AMD/COLAMD + supernodal，可编到 wasm → **CPU 直接解法主力**。
- WASM SIMD128 自 2021 年普及（Chrome 91 / Firefox 89 / Safari 16.4）；Relaxed SIMD Chrome 114+ / Firefox 146+ / Safari 暂无。

---

## 2. 双精度怎么办：三条路

| 方案 | 精度 | 性能 | 结论 |
|---|---|---|---|
| **A. 混合精度 + 迭代改进** | f64 级（外层 f64 残差） | GPU f32 的速度 | ✅ **首选**。CPU f64 外层：装配、残差、范数、迭代改进、直接分解；GPU f32 内层：PCG/SpMV/矩阵自由算子 |
| B. df64 双-单浮点（two-sum/two-prod 模拟 64 位） | ~48 bit | f32 的 ~40%，比原生 f64 还慢一个量级 | 只用于**归约**（点积、残差范数）与大偏移坐标；WGSL 允许 reassociation/fma 合并 → 需整数 limb 路径或逐适配器验证（Metal 上 luma.gl 就这么干） |
| C. 直接 f32 | 24 bit | 最快 | **显式动力学是业界惯例**（LS-DYNA：double 贵 ~30%）；隐式静力不要赌 |

依据：Göddeke–Strzodka–Turek 2007（mixed-precision FEM，~1.7× 于纯 double）；arXiv:2510.11379（低精度预条件器不破坏 PCG 的可达精度，外层工作精度即可）；Thall 2006（df64）；luma.gl fp64（WGSL 实现与坑）。

---

## 3. 哪些内核适合 GPU，哪些不适合

**适合（收益大）**
- **SpMV（CSR）** 与向量运算（点积、AXPY）→ 包在 PCG 里
- **matrix-free 算子乘积**（低阶 hex8 的 24×24 块 / tet4 的 12×12 块）→ 每迭代比 CSR 快 2–4×
- 预条件器：Jacobi / Chebyshev；聚合 AMG（smoothing 并行友好）
- **显式动力学**（`ExplicitDifference` / `CentralDifference`）：每步就是 element-by-element 内力（+ 对角质量）→ 完全数据并行 → **GPU 最契的应用**（文献里 WebGPU 的"爆炸墙"类 app 就是这么做的）
- **批量单元/材料点更新**：10⁴–10⁵ 个单元、每单元 24×24 装配 → f32、状态驻留 GPU
- 稠密 BLAS-3 块（supernodal 分解前沿）—— 高阶/超大规模时再说

**不适合（留 CPU）**
- 稀疏**直接** LU / Cholesky（SuperLU/UMFPACK 那套）：符号分析、消元树、pivoting → 不规则、串行
- **小模型 / 小步长非线性**：每步 loadControl/Newton 都要 CPU↔GPU 同步
- 需要逐迭代回读的自适应控制（每迭代回读=灾难）
- 1D/2D 小框架（千级 DOF）—— CPU 已够快

---

## 4. 怎么接进 fea.js（架构）

**不动 CPU 主路线**，GPU 是一个可选 `LinearSoe`/求解后端 + 一条显式动力学的 batch 路径：

```
CPU (f64, wasm)                             GPU (f32, WebGPU via wgpu)
───────────────                             ──────────────────────────
装配 K (f64 CSR)  ──上传 f32 A──▶  [Cu] SpMV / PCG / 预条件器 ── 每 k 次回读 (rᵀr)
残差 r = f − K x  ◀────── x ───────── 解向量 / 迭代增量
迭代改进 / 收敛判定 / 直接分解(faer)         （显式动力学：element-by-element 内力，整步在 GPU）
```

**API（草案）**

```js
m.analysis("static", { solver: "gpuCg" })           // 显式选 GPU 迭代解（自动回退 CPU）
m.analysis("transient", { integrator: new ExplicitDifference(), device: "gpu" })
// 自动：device: "auto" → navigator.gpu 存在 && DOF ≥ 阈值 && 有 GPU 内核 → GPU，否则 CPU
```

**内部**
- 新 crate：`feajs-gpu`（wasm only）：`wgpu` + WGSL 内核（SpMV、dot/AXPY、PCG 主循环、Jacobi/Chebyshev，后加聚合 AMG；显式动力学的 element kernel）。
- **第一阶段（G1）只做「线性解法器层」**：CPU 装配好 CSR → 转 f32 上传 → GPU PCG → 回读 → f64 残差/迭代改进。**与单元类型无关**（任何模型都能用）。
- **第二阶段（G2）做「显式动力学 batch」**：需要「数据导向的批量路径」——按单元类型分组的 SoA 数组（`Truss` 一批、`hex8` 一批…）+ 对应 WGSL 内核（`feajs-elements` 里给每个单元提供 `batch_kernels()`）。
- **自动回退/阈值**：无 `navigator.gpu` → CPU；DOF < ~10⁴ → CPU（哪怕写了 `gpuCg` 也提示一句）；请求 limits 用 `adapter.limits`。
- **收敛**：GPU 上算 `rᵀr`，每 k 次回读一次；不做每迭代 `mapAsync`。
- **CI**：headless Chrome + SwiftShader（`--use-webgpu-adapter=swiftshader` + `--enable-unsafe-webgpu`）或 npm `webgpu`（dawn.node，`VK_ICD_FILENAMES` 指 lavapipe）；wgpu 自己的 CI 用 Mesa lavapipe/llvmpipe（Linux）/ WARP（Windows）。无 GPU 的 lane 只测 CPU 回退逻辑。

---

## 5. 路线图：新增 **M8 · GPU / WebGPU 后端**（后置，v0.1 不做）

| 步骤 | 内容 | 周 | Gate |
|---|---|---:|---|
| **G0 · spike** | `wgpu`+wasm 的 compute hello；在 1–2 个真实矩阵（3D 弹性 5–20 万 DOF）上跑 SpMV+PCG+cpu对比 | 1–2 | 100k DOF 上比 CPU CG 快 **≥3×**（否则先搁置） |
| **G1 · GpuCgSolver** | `feajs-gpu` 接进 `solver: "gpuCg"`；CPU f64 装配 + f32 GPU 内层 + f64 residual/迭代改进；自动回退 + DOF 阈值；benchmark | 2–3 | 解与 CPU 直接解差 ≤ 容差；加速 ≥3× @100k DOF；CPU 回退正确 |
| **G2 · 显式动力学 GPU** | batch kernels（按单元类型 SoA）+ element-by-element 显式步；`device: "gpu"` | 3–4 | vs CPU 5–20× @ ≥10 万元素；结果对拍一致 |
| G3 · backlog | 聚合 AMG 预条件、matrix-free 算子、GPU 上的材料点更新（f32） | — | — |

> v0.1（M0–M6，23 周）**不含 GPU**；G0 spike 可插在 M5 之后/M6 前后（用 1–2 周验证再决定是否投入 6–8 周）。

---

## 6. 风险与对策

| 风险 | 对策 |
|---|---|
| WGSL 无 f64，精度不够 | 混合精度 + 迭代改进；f64 残差/范数留在 CPU；容差测试；显式动力学可直接 f32 |
| 浏览器支持不全（旧 Safari/Firefox、Linux、移动） | `navigator.gpu` 检测 → CPU 回退；文档标明"GPU 可选" |
| 集显/移动 GPU 性能差 | `device:"auto"` 只在基准达标时启用；阈值；用户可视化"backend 用了谁" |
| dispatch 开销吃掉小模型 | DOF 阈值（< ~1e4 走 CPU）；合并 dispatch；不做每迭代回读 |
| 默认 limits（128 MiB binding / 256 MiB buffer）| `requestDevice({requiredLimits})` 用 adapter limits；chunk；matrix-free |
| 工程复杂度 / 工期 | 独立 crate + 独立里程碑；spike 先行（不合格就不投入）；不阻塞 v0.1 |
| wgpu 在浏览器里的开销（比直连慢 1.65–2×） | 接受（浏览器内没有更近的路）；关键内核用 wgsl 直接写、减少 pass 数 |
| WebGPU 规范/浏览器演进 | 固定 wgpu 版本；把 GPU 用法收在 `feajs-gpu` 一处 |

---

## 7. 参考（关键来源）

- gpuweb#2805 "Double precision floats (IEEE-754 binary64)"（open，2025-12-15 更新）
- web.dev: "WebGPU is now supported in major browsers"（Chrome 113+ / Firefox 141+ / Safari 26）
- Göddeke, Strzodka, Turek 2007, *Performance and accuracy of hardware-oriented native-, emulated- and mixed-precision solvers in FEM simulations*, IJPEDS 22(4)
- arXiv:2510.11379 — *Forward and backward error bounds for a mixed precision preconditioned conjugate gradient algorithm*
- Thall 2006 — *Extended-Precision Floating-Point Numbers for GPU Computation*（df64）
- luma.gl — fp64（WGSL 实现、精度与开销、Metal 上的整数 limb 方案）
- Cecka, Lew, Darve 2011 — *Assembly of finite element methods on graphics processors*（低阶单元 gather 装配）
- Kronbichler & Ljungkvist 2019 — matrix-free 高阶/低阶 GPU 算子
- arXiv:2604.02344（2026-02）— WebGPU dispatch 开销（24–71 µs）
- 前例：`andeplane/fem-lab`（Rust→wasm + WebGPU solver 的浏览器 FEM 项目）与其 research note *02-webgpu-wasm-numerics*（本节的量级估算多引自该文）
- **明确的坏消息**：OpenBLAS-in-wasm 单线程无 SIMD 比原生慢 ~10× → 不要走"把 Fortran BLAS 编成 wasm"的路。
