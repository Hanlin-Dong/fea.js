# Rust 科学计算库 vs WebGPU —— 路线对比分析

> 日期：2026-12-18 · 配套：[`02-feajs-开发计划.md`](./02-feajs-开发计划.md) §3.6 · [`05-GPU-WebGPU-加速路线.md`](./05-GPU-WebGPU-加速路线.md)
> 问题：科学计算 Rust 也支持，最好用**成熟的科学计算库**；那它和 **WebGPU** 方案怎么比？

---

## 0. 结论（先说）

1. **有，而且够用**：Rust 生态里已有成熟的纯 Rust 数值库，其中 **`faer` 是「Rust 的 LAPACK/BLAS」最接近的答案**——稀疏+稠密线性代数、直接法齐全（LU / LLT / LDLT / QR，AMD 排序、supernodal）、f64、纯 Rust、可编 wasm。
2. **它们不是二选一，是两层**：
   - **成熟 CPU 库**：f64、直接法、小到中模型、低复杂度 → **v0.1 全靠它**。
   - **WebGPU**：f32、迭代法/显式动力学、大模型 → **可选加速器，M8 后置**。
3. **v0.1 的答案：全部用成熟库（faer 为主），不碰 WebGPU。**
4. **一个立刻的简化**：用了 faer，就**不用自己写 banded LU / Cholesky / skyline**（原计划 ~600–800 行）。`bandGeneral / bandSPD / profileSPD` 直接映射到 faer 的 sparse LU / sparse LLT（带 AMD 排序）；`fullGeneral` → faer dense LU；`sparseGeneral` → faer sparse LU；`sparseSYM` → faer sparse LDLT。少写、少错。
5. **不要走原生 LAPACK 路线**：`ndarray-linalg` / `lapack` / `blas` / OpenBLAS 都是 Fortran 依赖，wasm 编不过（OpenBLAS-in-wasm 单线程无 SIMD 比原生慢 ~10×）。浏览器第一公民 → 排除。

---

## 1. Rust 科学计算生态盘点（2026-12 实测数据）

数据来源：crates.io API（版本 / 下载 / 许可）+ crates 文档 / CHANGELOG。下载量取「近期（recent）」与「累计」。

### 1.1 线性代数（核心）

| crate | 最新版（日期） | 下载 | 定位 | wasm | 结论 |
|---|---|---|---|---|---|
| **`faer`** | **0.24.4**（2026-06-24） | 2.59M 近期 / 7.2M 累计 · 408 依赖方 | 稠密 + 稀疏线性代数：LU、LLT、LDLT、Bunch-Kaufman、QR、SVD、特征值、广义特征；**稀疏 LU/LLT/LDLT/QR + AMD 排序 + supernodal**；矩阵自由迭代特征求解；CG/BiCGSTAB/LSMR（0.19 起，部分在 `unstable` feature） | ✅ 纯 Rust，可编 `wasm32-unknown-unknown` | **主力求解器**（MIT） |
| **`nalgebra`** | 0.35.0（2026-05-24） | 22.2M 近期 / 112M 累计 | 稠密 + **编译期定尺寸矩阵**（3×3/6×6/12×12/24×24）、分解、几何 | ✅ | 元素局部小矩阵/向量（Apache-2.0）——也可用自写固定尺寸数组 |
| `nalgebra-sparse` | 0.12.0（2026-05-24） | 247k 近期 / 873k 累计 | nalgebra 上的稀疏基础运算 | ✅ | 不够成熟，**不用**（faer 更全） |
| `ndarray` | 0.17.2（2026-01-10） | 45.2M 近期 / 167M 累计 | n 维数组（NumPy 风） | ✅ | fea.js 不需要（矩阵层已有 faer） |
| `ndarray-linalg` | 0.18.1（2026-01-12） | 583k 近期 | **LAPACK 绑定** | ❌ 需系统 LAPACK/Fortran | 不用（原生服务器可选 feature） |
| `lapack` / `blas` | 0.20 / 0.23 | 0.2M / 0.14M 近期 | Fortran 绑定 | ❌ | 不用 |
| `sprs` | 0.11.6（2026-10-13） | 3.08M 近期 / 11M 累计 | 稀疏矩阵（CSC/CSR/三元组） | ✅ | 不选（faer 稀疏更全、更快） |
| `pulp` / `wide` | 0.22.3 / 1.8.0 | 22.2M / 43.9M 近期 | 可移植 SIMD 抽象（fal 用 pulp；wide 支持 wasm128） | ✅ | 自写 CG/点积微内核时可选（MIT / Zlib OR Apache-2.0 OR MIT） |
| `rayon` | 1.12.0 | 208M 近期 | 数据并行 | ⚠ 仅 wasm-threads（需 COOP/COEP） | 原生可用；浏览器默认单线程 → 不依赖 |
| `num-traits` / `simba` | 0.2.19 / 0.10.2 | 1.42B / 98M 近期 | 数值 trait / SIMD 代数 | ✅ | 常规依赖 |

**faer 的注意点**（要写进 spike）：
- 并行（rayon）在浏览器用不上 → wasm 单线程；
- wasm 没有 AVX-512/AVX2，SIMD 得靠 LLVM 自动向量化到 SIMD128（或手写 `wide`）→ **性能必须实测**（faer 的 0.24 宣称纯 Rust 高性能；在 x86 上快，wasm 上可能打折）；
- API 还在 0.x（0.24）→ 锁版本 `=0.24.x`，升级走 ADR；
- 迭代解法器（CG 等）在 `unstable` feature 后面 → 需要先试；不行就自写（~100 行）。

### 1.2 其它科学计算（与 fea.js 的关系）

| crate | 版本 | 下载 | 是什么 | 结论 |
|---|---|---|---|---|
| `diffsol` | 0.20.3（2026-12-01） | 165k 累计 | ODE/DAE 求解器（用 faer 做稀疏线性代数） | 结构动力学积分器是专用的（Newmark 等），**不用**；参考/验证 |
| `fenris` | 0.0.33（2023-09） | 43.9k 累计 | 高级 FEM 框架（文档自称 “API completely unstable”） | **不作依赖**；可参考设计 |
| `cfsem` / `tpt-fem` / `RustFEA` | — | 小 | 2026 年的 Rust FEM 项目（2D 轴对称结构求解器等） | 仅参考；不作为依赖 |
| `argmin` / `levenberg-marquardt` | 0.11 / 0.15 | 6.1M / 1.7M 累计 | 优化 | v0.1 不需要（Newton 自写） |
| `rustfft` / `statrs` | 6.4 / 0.19 | 43.6M / 53.9M 近期 | FFT / 统计 | 用不上 |

### 1.3 GPU 侧（对照）

| crate | 版本 | 下载 | 说明 |
|---|---|---|---|
| `wgpu` | 31.0.1（2026-12-05） | 28.7M 近期 / 64.7M 累计 | WebGPU 的 Rust 实现；wasm 可跑浏览器 WebGPU（M8 若做 GPU 用它） |
| `cubecl` / `burn` | 0.11.4 / 0.22.1 | 1.4M / 1.5M 近期 | GPU 计算语言 / 深度学习框架（wgpu 后端）——张量框架，不匹配稀疏 FEM；不依赖 |
| — | — | — | **没有**可直接用的 Rust 稀疏 FEM GPU 求解器库（cuDSS/AmgX 是 C/CUDA，浏览器不可用） |

---

## 2. 对比：成熟 CPU 库 vs WebGPU 方案

| 维度 | **成熟 CPU 库**（faer / nalgebra / pulp） | **WebGPU**（wgpu + WGSL，混合精度） |
|---|---|---|
| 数值精度 | **f64 原生** | 只有 f32（WGSL 无 f64）；df64 模拟 ~48 bit 且慢一个量级；需 **CPU f64 外层 + GPU f32 内层**的迭代改进 |
| 最擅长的解 | **直接法**：LLT/LDLT/LU/QR（+AMD、supernodal）；稠密/稀疏 | **迭代法**：PCG/SpMV/matrix-free 算子；显式动力学；批量内核。**直接法不适合** |
| 性能（单线程 wasm） | 小到中模型（< ~5–10 万 DOF）最快、无 dispatch 开销；SIMD128 下预计原生 C 的 1.5–2.5× 以内 | 大模型 + 迭代法/显式才赢：1M DOF 3D 弹性 PCG+AMG 1–3 s（M2 级）；显式动力学 5–20×+；小模型更慢（dispatch 24–71 µs/次） |
| 成熟度 | faer 0.24（2.6M 近期下载/408 依赖方）、nalgebra（22M 近期）——社区活跃但都 0.x；**不是 30 年 LAPACK** | WebGPU 2023 才有；wgpu 31；规范还在长（f64 无期、默认 limits 小）；wgpu 在浏览器比直连慢 1.65–2×；WGSL 调试难；CI 要软渲染（SwiftShader/lavapipe） |
| wasm / 浏览器 | ✅ 纯 Rust → wasm32；无异步；无特殊部署要求 | ✅ wgpu → wasm + 浏览器 WebGPU；需 `navigator.gpu`（Safari 26 / Chrome 113+ / Firefox 141+），可能回退 |
| 工程复杂度 | **低**：`faer = "0.24"` 一条依赖；同步调用 | **高**：WGSL、buffer/limits、收敛回读策略、混合精度 refinement、回退、测试基建 |
| 工期 | 0（直接依赖）→ 在 v0.1 内 | 1–2 周 spike + 6–8 周（G1+G2） |
| 覆盖范围 | **v0.1 全部**（静力/动力/非线性/连续体） | 大模型迭代法、显式动力学、f32 可容忍的场合 |
| 逐位可复现 | 基本可以（同一 CPU 指令序） | ❌ GPU 归约顺序不定 → 只做容差对拍 |
| 失败模式 | 稀疏 LU fill-in 大 → 慢/爆内存（→ 迭代法/AMG 后置）；主元奇异可检测 | OOM（默认 128 MiB binding）、无适配器、驱动 bug；无 GPU → 回退 |
| 依赖体积 | 待测（faer 按 feature 裁剪，预计几百 KB 级） | wgpu + shader（几 MB 级）——只在 M8 可选，默认不引 |
| 许可 | 全 MIT / Apache-2.0 / Zlib（见 §5） | wgpu MIT/Apache-2.0 |

**一句话**：**CPU 成熟库解决「小而精的 f64 直接法」，WebGPU 解决「大而粗的 f32 迭代/显式」**。v0.1 的典型模型（千～几万 DOF、非线性、静力/时程）100% 落在前者；GPU 只有当模型大到几十万 DOF 的迭代或显式动力学时才值。

---

## 3. 对 fea.js 的具体影响

### 3.1 v0.1 数值栈（成熟库为主，自写极少）

| 用途 | 选择 | 说明 |
|---|---|---|
| 元素局部矩阵 | 固定尺寸数组（自写）或 `nalgebra::SMatrix` | 12×12 / 24×24，栈上；默认自写小数组（零开销）；nalgebra 可选 |
| 稠密（`fullGeneral`） | **faer** dense LU | 小系统 / 检验用 |
| 稀疏直接解 | **faer** sparse：LU（`bandGeneral`/`sparseGeneral`）、LLT（`bandSPD`/`profileSPD`）、LDLT（`sparseSYM`）+ AMD 排序 | **原来的 solver 字符串语义保留**，映射到 faer 的不同分解 |
| 对角（`diagonal`） | 自写（~10 行） | |
| 迭代（CG，后置） | 自写 ~100 行 或 faer `unstable` 的 CG | v0.1 不做；M7 视需要 |
| 特征值（M7） | 自写 Lanczos 或原生 arpack | wasm 下自写 |
| SIMD 小核 | 编译器自动向量化（先）→ `wide`（可选） | 不手写 wasm intrinsics 起步 |
| GPU（`gpuCg` 等） | **v0.1 不做**（M8，见 05 文档） | wgpu + WGSL；f32 内层 + f64 外层 |

### 3.2 对原计划的改动

1. **删掉** 自写 banded LU、banded Cholesky、skyline（原 §3.6 中的 ~600–800 行）→ 换成 faer 的 sparse LU / LLT（+AMD）。
   - `bandGeneral` / `sparseGeneral` → faer sparse LU
   - `bandSPD` / `profileSPD` → faer sparse LLT（失败回退 LDLT）
   - `sparseSYM` → faer sparse LDLT
   - `fullGeneral` → faer dense LU
   - `diagonal` → 自写
   > 若将来 profiling 证明稀疏 LU 对窄带矩阵慢（fill-in 排序差），再加专用带状实现——M7 以后。
2. **新依赖**：`faer = "0.24"`（`default-features = false` + `features = ["std", "linalg", "sparse", "sparse-linalg"]`；**不**开 `rayon`）—— 唯一的新数值依赖，MIT。
3. **`feajs-numerics` 变薄**：从「自写带状/天际线/稀疏」变为「faer 适配层 + SOE 族 + 自写对角（+ 后置 CG）」。
4. **新增风险 R10**：faer 0.x API 变动 → `=0.24` 锁版本；升级走 ADR + 全量测试；`cargo deny` 查许可（MIT ✓）。
5. **M0 增加 1–2 天 spike**：faer 上 wasm 的**体积与速度**基准——
   - `cargo tree` / `twiggy` 看体积（目标：加 faer 后 wasm 仍 ≤ 1.5 MB）；
   - 1k / 10k / 100k DOF 框架的 `bandGeneral`（faer sparse LU）vs dense 对比；是否满足 M1/M5 性能门槛。
6. **接口不变**：`solver: "bandGeneral" | "bandSPD" | "fullGeneral" | "profileSPD" | "sparseGeneral" | "sparseSYM" | "diagonal"` 仍是对外字符串；只是内部实现换成 faer。将来 `gpuCg` / `cg` 是新的可选值。

### 3.3 为什么不选「原生 LAPACK 路线」

- `ndarray-linalg` / `lapack` / `blas` / `openblas-src` 需要 Fortran/LAPACK 工具链或系统库 → **wasm 编不过**（或产物巨大）；
- OpenBLAS 编到 wasm 是单线程、无 SIMD、实测比原生慢 ~10×；
- faer 正好补位：**纯 Rust、f64、直接法齐全、可 wasm**——所以它是 fea.js 的「LAPACK」。
- 若将来有原生 CLI/服务器版，可以 feature-gate `ndarray-linalg` + MKL/OpenBLAS（native-only），**不改默认路径**。

---

## 4. 小结表（给决策用）

| 问题 | 成熟 CPU 库 | WebGPU |
|---|---|---|
| v0.1 用不用 | ✅ **用（唯一）** | ❌ 不用（M8） |
| 谁解决「小模型、非线性、直接法、f64」 | ✅ faer / nalgebra | ✗ |
| 谁解决「大模型、迭代、显式动力学」 | 慢 | ✅ |
| 风险 | 低（依赖成熟度中等，0.x） | 高（规范/浏览器/精度/工程） |
| 投入 | 0（依赖） | spike 1–2 周 + 6–8 周 |
| 是否互斥 | 不互斥：同一 `solver` 接口的两个后端 | |

---

## 5. 许可检查（`cargo deny`）

| crate | 许可 |
|---|---|
| faer | MIT |
| nalgebra | Apache-2.0 |
| ndarray | MIT OR Apache-2.0 |
| sprs | MIT OR Apache-2.0 |
| pulp | MIT |
| wide | Zlib OR Apache-2.0 OR MIT |
| wgpu | MIT OR Apache-2.0 |
| diffsol | MIT |
| num-traits | MIT OR Apache-2.0 |

全部与 MIT OR Apache-2.0（我们的发布许可）兼容。

---

## 6. 参考

- crates.io API（版本 / 下载 / 许可，2026-12-18 查询）
- faer README / CHANGELOG（codeberg.org/sarah-quinones/faer）· v0.24.4
- nalgebra / ndarray / sprs / ndarray-linalg crates 页
- [`05-GPU-WebGPU-加速路线.md`](./05-GPU-WebGPU-加速路线.md)（WebGPU 侧事实与数字）
- fem-lab research note 02（faer 0.24 wasm / 混合精度参考）
