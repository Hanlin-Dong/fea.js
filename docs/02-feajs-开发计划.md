# fea.js 开发计划（v0.2）

> 版本 v0.2 · 2026-12-18 —— **按当日最终决定重写**（v0.1 为 OpenSeesPy 兼容路线，已废）
> 产品名：**fea.js**（npm 包 `fea.js`；Rust crate 前缀 `feajs-`；内部代号 `OpenSeesRust` 不再使用）
> 配套：[`01-OpenSees-仓库分析.md`](./01-OpenSees-仓库分析.md) · [`03-商用路线-CleanRoom与改名.md`](./03-商用路线-CleanRoom与改名.md) · [`04-feajs-JS-API设计.md`](./04-feajs-JS-API设计.md) · [`05-GPU-WebGPU-加速路线.md`](./05-GPU-WebGPU-加速路线.md) · [`06-Rust科学计算库与WebGPU对比.md`](./06-Rust科学计算库与WebGPU对比.md)
> 目标基线：OpenSees `v3.8.0` 的**功能与数值**（不是它的 API）

> **v0.2 决定（2026-12-18）**
> ① 产品名 **fea.js**；对外不再出现 “OpenSees” 字样（除必要的出处引用 / “not affiliated”声明）。
> ② **只做 JS 直调类 API**（wasm-bindgen 导出的类 + 薄 TS facade）：**不做** OpenSeesPy 兼容层、**不做**命令字符串解析器、**不做** Python 绑定（PyO3 / Pyodide 全砍）。
> ③ 原 M6「Python 兼容层」取消 → 里程碑重排为 **M0–M7**（M6 = 插件体系，M6.5 = save/restore，M7 = 扩展 backlog）。**总工期 23 周**（含 20% 缓冲 ≈ 28 周）。
> ④ 测试**不再移植上游 pytest**（API 不同、也跑不了）：全部自写（Rust 单测 + vitest + wasm-bindgen-test + Playwright）；**数值**仍与 OpenSeesPy 对拍（oracle 仅开发环境，不进发布物）。
> ⑤ 商用 / clean-room / MIT OR Apache-2.0 不变（见 03 文档）。

---

## 0. 一页纸摘要

**做什么**：用 Rust 渐进式重写 OpenSees 的「可计算内核子集」→ 编译到 WASM → npm 包 **`fea.js`**：**在浏览器里 `new Model()` 就能建模、求解、取结果的有限元库**。
前端模拟器（`apps/web`）是它的第一个消费者。

**四个关键词**：

| 关键词 | 含义 |
|---|---|
| **纵向切片** | 每个里程碑交付一条「建模 → 装配 → 求解 → 查询」的完整竖切片，而不是横着铺一堆类。第一片（M1）只要 `Truss + Elastic + Static + Linear + LoadControl`。 |
| **测试阶梯 + 对拍** | 自写测试（Rust 单测 + vitest）；数值用 OpenSeesPy 生成 golden 对拍（dev-only）。上游 `tests/` 只当**场景清单**（不再移植）。 |
| **trait 为轴、插件为翼** | 8 个核心 trait（`Element`/`UniaxialMaterial`/`Section`/`NDMaterial`/`Integrator`/`SolutionAlgorithm`/`ConvergenceTest`/`TimeSeries`）是唯一扩展点；内置实现和外部插件（C dylib / WASM / JS class）走同一个工厂注册表。 |
| **JS 类 API —— 唯一对外接口** | `new Model({ ndm, ndf })` → `m.addNode(1, 0, 0)` → `new Truss({ i, j, A, material })` → `m.analysis("static", {...}).run(1)`。wasm-bindgen 导出类，`Float64Array` 返回值，`FeaError` 异常。**没有命令解析器、没有 Python 绑定。** |

**总工期**：单人全职约 **23 周（≈5.3 个月）** 到 v0.1（M0–M6）；加 20% 缓冲 ≈ **28 周**。兼职（每周 10 小时）≈ ×3.5。

**里程碑总表**：

| # | 里程碑 | 周 | 一句话交付 | 核心验收 |
|---|---|---:|---|---|
| M0 | 基础设施 | 1.5 | workspace + CI + oracle 管线 + wasm hello | `cargo test` 绿、`wasm-pack build` 成功 |
| M1 | **静力线弹性骨架** | 3 | `Model` + `Node` + `Truss` + `Elastic` + `Static` + `Linear` + `LoadControl` 贯通 | Example1.1 对拍 1e-12；NaN 守卫抛 `FeaError`；vitest 绿 |
| M2 | 梁 · 几何变换 · 纤维截面 | 4 | `ElasticBeamColumn`/`ForceBeamColumn`/`DispBeamColumn`、`FiberSection`、`NewtonRaphson`、`DisplacementControl`、`SparseGeneral` | 悬臂梁 `PL³/3EI`；Example 3.x 对拍 1e-8 |
| M3 | 动力时程 | 3 | `Newmark`/`HHT`、`UniformExcitation`、`mass`/`rayleigh`、`recorder` | 单节点质点解析解；ground motion 对拍 1e-6；1000 dof × 1000 步 < 2 s（wasm） |
| M4 | 连续体单元 | 4.5 | `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `ShellMITC4` + `ElasticIsotropic` | Example 6.1/7.1/8.1 对拍；patch test 1e-12 |
| M5 | WASM 绑定 + 前端 v0.1 | 4 | `feajs-wasm` 类 API 全量 + Worker + 3D 视图 + 示例库 | 浏览器跑通 Example1.1/3.3；wasm ≤1.5 MB raw |
| M6 | 插件体系（+ M6.5 save/restore） | 3 (+0.5–1) | registry + C ABI dylib + WASM SDK + JS class 注册 | 同一材料四种形态 → 1e-14 一致 |
| M7 | 扩展 backlog | ∞ | `ArcLength`、`eigen`、更多材料/单元 … | 按优先级滚动 |
| M8 | GPU / WebGPU 后端（**讨论中**，v0.1 不做） | 1–2（spike）+ 5–7 | 混合精度 `gpuCg`（CPU f64 外层 + GPU f32 PCG/SpMV）→ 显式动力学 batch kernels | spike: 100k DOF 比 CPU 快 ≥3× 才立项（见 05 文档） |

---

## 1. 目标与边界

### 1.1 产品定义

- **fea.js**：npm 上的 JS/TS 有限元库（WASM 内核），在浏览器 / Node 22+ 里直接跑结构分析。
  源码是一个 Rust workspace：`feajs-core` … `feajs-wasm`（wasm-bindgen 导出）+ `packages/fea.js`（npm 包 + TS 类型 facade）。
- **唯一对外接口：JS 类 API**（详见 `04-feajs-JS-API设计.md`）：

  ```js
  import { Model, Truss, Elastic } from "fea.js";
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 100, 0);
  n1.fix("ux", "uy");
  m.addElement(new Truss({ i: n1, j: n2, A: 10, material: new Elastic({ E: 29000 }) }));
  m.plainPattern().nodalLoad(n2, { fx: 10 });
  const r = m.analysis("static", { solver: "bandGeneral" }).run(1);  // → { ok:true, steps:1 }
  n2.disp();        // Float64Array(2) [ … ]
  ```

  - 浏览器（ESM / bundler）、Node 22+、Web Worker 都能用；单线程 WASM（**不需要** COOP/COEP，任何静态托管都能跑）。
  - 没有全局单例：`new Model()` 可多实例、互不影响；`model.dispose()` 释放。
  - 求解放 Worker（示例代码给出）。
- **前端模拟器**（`apps/web`）：编辑器写 JS（fea.js API）→ Worker 里跑 → Three.js 视图 + 结果图表 + 动画。
- **不是**：Python 包、OpenSeesPy 兼容层、`ops.*` 命令方言、Tcl。

### 1.2 v0.1 范围（要做的）—— 按 JS 类列

| 类别 | 类（v0.1） |
|---|---|
| **Model** | `new Model({ ndm: 1\|2\|3, ndf })` · `addNode(tag, ...coords)` → `Node` · `addElement(el)` → `Element` · `plainPattern(series?)` · `analysis(type, cfg)` · `dispose()` · `toJSON()/fromJSON()` · `describe()` |
| **Node** | `fix(...dofNames)` · `disp()` · `vel()` · `accel()` · `reaction()` · `coord()` · `mass(...)` |
| **UniaxialMaterial** | `Elastic` · `ElasticPP` · `Steel01` · `Steel02` · `Concrete01` · `Concrete02` · `Hysteretic`（+ `Parallel`/`Series` 组合器） |
| **NDMaterial** | `ElasticIsotropic` |
| **Section** | `ElasticSection` · `FiberSection`（`RectPatch`/`CircPatch` + `StraightLayer`）· `ElasticMembranePlateSection` |
| **CrdTransf** | `Linear2D` / `Linear3D` · `PDelta2D` / `PDelta3D` |
| **BeamIntegration** | `Lobatto` · `Legendre` · `NewtonCotes` · `Radau` |
| **Element** | `Truss` · `CorotTruss` · `ElasticBeamColumn2D/3D` · `ForceBeamColumn2D/3D` · `DispBeamColumn2D/3D` · `ZeroLength` · `ZeroLengthSection` · `TwoNodeLink` · `CorotationalBeam2D` · `FourNodeQuad` · `Tri31` · `SSPquad` · `Brick` · `ShellMITC4` |
| **TimeSeries** | `Constant` · `Linear` · `Path` · `Trig` |
| **LoadPattern** | `Plain`（`nodalLoad(node, {fx,…})`、`eleLoad(...)`）· `UniformExcitation` · `GroundMotion` |
| **分析配置** | 类型 `"static"` / `"transient"`；integrator：`LoadControl({stepSize})` · `DisplacementControl({node,dof,step})` · `Newmark({gamma,beta})` · `HHT({alpha})` · `TRBDF2()` · `GeneralizedAlpha({rhoInf?,alphaM?,alphaF?,gamma?,beta?})` · `ExplicitDifference()`；algorithm：`Linear()` · `NewtonRaphson({tol,maxIter})` · `ModifiedNewton(...)`；solver 字符串 `"bandGeneral" \| "bandSPD" \| "fullGeneral" \| "profileSPD" \| "sparseGeneral" \| "sparseSYM" \| "diagonal"`；numberer `"plain" \| "rcm"`；constraints `"plain" \| "transformation" \| "penalty"` |
| **结果查询** | `Node.disp()/vel()/accel()/reaction()`；`Element.force()` · `basicForce()` · `basicDeformation()` · `sectionForce()` · `sectionDeformation()`；`model.recorder(...)` |
| **工具** | `model.systemMatrix()`（`{values,rowIndices,colIndices}`，可写二进制）· `version()` |

> 类名与签名在 M1 前由 ADR 冻结（`04-feajs-JS-API设计.md` 是草案）。

### 1.3 非目标（明确不做，写进 README）

- **OpenSeesPy 兼容接口**（`ops.*` 命令、`-flag` 方言、`analyze()` 的 int 返回码）、**Python 绑定**（PyO3 / Pyodide）、Tcl/Tk。
- `_RELIABILITY`：FORM/SORM 可靠度、DDM 灵敏度（`sens*`、`parameter` 族）。
- 优化（SNOPT）、`PFEM`、`IGA`、`PML`、吸能边界、`ASDAbsorbingBoundary*`。
- 并行：`OpenSeesMP/SP`、MPI actor、`partition`、`Mumps/Petsc`。
- 接触/碰撞单元、`ZeroLengthContact*`、`Joint2D/3D` 族、`MVLEM`/剪力墙微观单元（后置）。
- `database`（MySQL）、`StripXML` 等。
- `eigen` / `responseSpectrumAnalysis`（M7 已交付：`m.eigen` / `m.responseSpectrum`；见 `specs/M7-02-eigen-modal.md`、`specs/M7-06-response-spectrum.md`）。
- 3D 实体可视化（先只做线框 + 变形；实体显示后置）。
- **GPU / WebGPU 后端**（v0.1 不做；列为 M8，先 spike 再定 —— 见 [`05-GPU-WebGPU-加速路线.md`](./05-GPU-WebGPU-加速路线.md)）。v0.1 的性能路线是 **wasm SIMD128 + faer（纯 Rust 稀疏直接解）**。

### 1.4 JS API 契约（Hard Contract）

| 维度 | 契约 |
|---|---|
| 入口 | `import { Model, Truss, Elastic, … } from "fea.js"`（ESM；Node 22+ 与浏览器 bundler 通用） |
| 构造 | 类构造一律 **选项对象**：`new Elastic({ E: 29000 })`；不接受位置参数魔法 |
| 命名 | 类 `PascalCase`；方法与属性 `camelCase`；**不要求**与 OpenSees 命令名一致 |
| 数值 | 输入 `number \| number[] \| Float64Array`；输出 `Float64Array`（矩阵行主序，文档写明） |
| 错误 | 抛 `FeaError`：`err.name === "FeaError"`，`err.code ∈ {badArgs, notFound, nonFinite, singular, convergence, unimplemented, disposed, abiMismatch}`，`err.message` 人类可读；**不返回错误码** |
| 失败语义 | `analysis.run()` 不收敛 → 抛 `FeaError(code="convergence")`；模型状态回滚到上一收敛状态（`model.revertToLastCommit()` 仍可手动调用） |
| 生命周期 | `Model` 拥有全部对象；`model.dispose()` 之后其 handle 全部失效（再用 → `FeaError("disposed")`） |
| 多实例 | 无全局状态：多个 `Model` 互不影响（测试可并行） |
| 版本 | `import { version } from "fea.js"`；wasm 与 npm 包 semver 一致 |
| 不静默 | 未知选项 / 未知类型名 → 抛 `FeaError("badArgs")`，绝不忽略 |

### 1.5 成功标准（v0.1 验收）

1. 浏览器 demo：选 Example 1.1 / 3.1 / 3.3 / 6.1 → 求解 → 3D 变形 + 图表 + 动画，全程无后端。
2. `vitest`（node 22，直接 import `dist/fea.js`）跑通全部 L1–L4 golden 断言（与 oracle 同值，容差见 golden）。
3. README 第一个示例 ≤ 20 行完成「建模 → 求解 → 取位移」。
4. 三个插件路径（Rust 内置 / dylib / wasm）同一材料结果一致 ≥1e-14（JS class 为第四形态）。
5. wasm 体积 ≤ 1.5 MB（raw）/ ≤ 500 KB（gz）；1000 DOF 静力 solve < 50 ms；1000 DOF × 1000 步 Newmark < 2 s（Chrome 单线程）；npm 包无运行时依赖。
6. `docs/MILESTONE-Mx.md` 每里程碑一份（范围 / 验收 / 已知缺口 / 对拍数字）。

---

## 2. 开发策略：以「能过的测试」为粒度做纵向切片

### 2.1 为什么不是「先把类都写出来」

OpenSees 有 318 个单元、80 个材料。若按「横向」先把 Domain/Node/Matrix 全写完再写单元，会陷入**没有可验证产出的长隧道**。本计划采用相反做法：

- **每片都是一个完整的「建模 → 装配 → 求解 → 查询」闭环**，只覆盖极少数类（M1 只有 `Truss` + `Elastic`）。
- 骨架（分析主循环、约束处理、稀疏装配）是**一次性投入、所有里程碑复用**的，所以切片顺序按「骨架需求深浅」排：线性静力 → 非线性静力 → 动力 → 连续体。
- 每片结束都有可运行 demo + 对拍数字，**可以随时停下交付**。

### 2.2 测试阶梯 L0–L6（全部自写）

| 级别 | 内容 | 工具 | 归属 |
|---|---|---|---|
| L0 | 单位级：材料/单元解析解（拉伸杆、悬臂梁 `PL³/3EI`）+ 切线有限差分检查 | `cargo test` | M1 起，每加一个类就配 |
| L1 | M1 端到端：3 杆桁架（Example1.1）、3D 桁架、多工况、4 种 solver、**NaN 守卫**（→ `FeaError("nonFinite")`） | vitest（node） | **M1** |
| L2 | M2：悬臂梁、MomentCurvature、Example 3.1/3.2 pushover、forceBeamColumn vs dispBeamColumn 对拍、`DisplacementControl` 软化段 | vitest | **M2** |
| L3 | M3：单节点质点（Newmark 解析解）、弹性梁 ground motion、recorder（文本/二进制）、系统矩阵 dump | vitest | **M3** |
| L4 | M4：`Tri31`、壳剪力墙（ShellMITC4 + `rigidDiaphragm`）、Example 6.1/7.1/8.1、patch test | vitest | **M4** |
| L5 | M6：插件四形态一致性（Rust 内置 / dylib / wasm / JS class） | vitest + Rust | **M6** |
| L6 | M5：浏览器 E2E + wasm 与 native 同值 | Playwright + wasm-bindgen-test | **M5** |

> **上游 tests 不再能直接跑**（API 不同、没有 `ops`）：只把它们当**场景清单**，用 fea.js API 重写为 vitest 用例；断言数值读 golden。
> 上游 `tests/*.py` 是 UC Regents 版权 → 只在本机对照，不进发布仓库（见 §9）。

### 2.3 Oracle 对拍（黄金值）机制

```
oracle/
  env/requirements.txt        # openseespy==3.8.0.x （dev-only，不发布）
  cases/L1_example1_1.py      # 用 OpenSeesPy 建同一个模型 → dump 关心的量
  gen.py                      # → tests/golden/<case>.json
```

- golden 结构：`{ "case": "...", "version": "3.8.0", "tolerance": {"rtol":1e-10,"atol":1e-12}, "values": {"nodeDisp": {"1":[0,0], …}, "reactions": {…}} }`。
- **oracle 只在本机 / 定时 CI 跑**（依赖 pip 的 `openseespy`）；常规 CI 只读已提交的 golden（`tests/golden/`，几百 KB，入库）。
- 消费 golden 的是 **JS 端到端测试**（`tests/js/*.test.ts`，读 `tests/golden/*.json`，跑在 node 22 上，import `dist/fea.js`）；`wasm-bindgen-test` 与 Rust 集成测试可用同一批 golden。
- **容差分级**：线性静力 `rtol=1e-10`（通常能做到 1e-13）；非线性迭代 `1e-6 ~ 1e-8`（迭代路径可能差 1 步）；动力 `1e-6`。逐 case 记在 golden 的 `tolerance` 字段里。

### 2.4 每个里程碑的 Definition of Done（DoD）

1. 本节「范围」列的**类/方法**全部可用、有错误路径处理（`FeaError`）。
2. 列出的测试全绿（L0 单测 + vitest + oracle 对拍）。
3. `wasm-pack build` 通过、体积门槛未破、`wasm-pack test --node` 绿。
4. `docs/MILESTONE-Mx.md` 写完：实现清单、对拍数字、**已知缺口**。
5. `cargo run -p feajs-cli -- examples/xx.js` 可复现（CLI 跑 JS/JSON）。
6. `git tag m{x}`；下一里程碑开工前冻结上一阶段的对外 API（0.x 也守 semver）。

---

## 3. 总体架构

### 3.1 分层

```
┌───────────────────────── 消费层 ──────────────────────────────┐
│  apps/web (TS + Three.js + Web Worker)   │  npm 用户代码        │
│  feajs-cli（原生：跑 JS / JSON 模型）    │  Node 22+           │
└───────────────▲───────────────────────────┴────────────────────┘
                │ wasm-bindgen 类导出 + 薄 TS facade（选项对象/类型）
┌───────────────┴────────────────────────────────────────────────┐
│  feajs-wasm    #[wasm_bindgen] 类：Model / Element / Material … │
│                FeaError；句柄 = Rc<RefCell<Session>> + tag       │
├────────────────────────────────────────────────────────────────┤
│  feajs-api     引擎门面 Session（add_node / add_element / …）     │
│                被 feajs-wasm 与 feajs-cli 共用；无命令解析        │
├────────────────────────────────────────────────────────────────┤
│  feajs-analysis   Analysis(Static/Transient) · Integrator ·      │
│                   SolutionAlgorithm · ConvergenceTest ·          │
│                   ConstraintHandler · Numberer · AnalysisModel ·  │
│                   FE_Element · DOF_Group                         │
├────────────────────────────────────────────────────────────────┤
│  feajs-core   Domain（Node · Element* · Material* · Section* ·   │
│               LoadPattern · TimeSeries）· trait · Response ·     │
│               FeaError · LogSink · Registry                       │
├────────────────────────────────────────────────────────────────┤
│  feajs-numerics  Vector/Matrix · banded · skyline · sparse ·     │
│                  SOE 族（BandGeneral…SparseGeneral）· LU/Chol   │
├────────────────────────────────────────────────────────────────┤
│  feajs-materials   feajs-elements   feajs-io      feajs-plugin-* │
└────────────────────────────────────────────────────────────────┘
```

### 3.2 Crate 划分（workspace）

| crate | 内容 | 预估行数 | 依赖 |
|---|---|---:|---|
| `feajs-core` | `Tag`/`Id`/`Vector`/`Matrix`、`Response`、`FeaError`、`LogSink`；`Domain`、`Node`、`LoadPattern`、`TimeSeries`、trait 定义、`Registry` | ~6k | `slotmap`, `serde` |
| `feajs-numerics` | **faer 适配层**（dense LU / sparse LU·LLT·LDLT + AMD）+ SOE 族 + `LinearSolver` + 自写对角（CG 后置）| ~1.5k | `faer =0.24` |
| `feajs-materials` | builtin：uniaxial、nD、section（fiber…） | ~6k | core, numerics |
| `feajs-elements` | builtin：truss/beam/zeroLength/quad/tri/shell/brick + beamIntegration + CrdTransf | ~12k | core, numerics, materials |
| `feajs-analysis` | Integrator、Algorithm、ConvergenceTest、Handler、Numberer、AnalysisModel、FE_Element、Analysis | ~8k | core, numerics |
| `feajs-io` | recorder、system matrix dump、模型 JSON、save/restore | ~2k | core |
| `feajs-api` | 引擎门面 `Session`（typed 方法：add_node / add_element / analysis / run …）—— wasm 与 CLI 共用 | ~2k | 全部 |
| `feajs-wasm` | `#[wasm_bindgen]`：`Model`、`NodeRef`、`ElementRef`、`Elastic`… + `FeaError` + JS 插件适配 | ~1.5k | api, wasm-bindgen, js-sys, serde-wasm-bindgen |
| `feajs-cli` | `feajs run model.js|model.json`、`feajs plugin new` | ~0.5k | api |
| `feajs-plugin-abi` | C ABI 头/结构/版本常量 | ~0.2k | — |
| `feajs-plugin-sdk` | WASM 插件 SDK（宏 + 模板） | ~0.5k | plugin-abi |
| `packages/fea.js`（npm，TS facade） | 选项对象重载、类型 `.d.ts`、`registerUniaxialMaterial` 等 JS 侧便利层 | ~1k（TS） | wasm 包 |

> 合计约 3–3.5 万行（含测试）。上游 `SRC/` 实测 **1,358,914 行** → 我们只写它的 **≈2.5%**，但覆盖 `EXAMPLES` 里 90%+ 的常用模型（附录 B 的频次实测）。
> 相比 v0.1：**删掉**命令 schema / dispatch / Value 解析（−~1.5k）与 PyO3 绑定（−0.8k），总工期 −2.5 周。

### 3.3 所有权模型：arena + tag + 上下文视图（**最关键的设计决策**）

OpenSees 里 `Element` 持有 `Node*`/`UniaxialMaterial*` 裸指针，`Domain` 又统一拥有它们 —— 这种「共享可变图」直接照搬到 Rust 会卡在借用检查器上。三个候选：

| 方案 | 结论 |
|---|---|
| `Rc<RefCell<dyn Element>>` 图 | ❌ 运行时 `BorrowMutError` 风险、非 `Send`、慢 |
| `unsafe` 裸指针（照抄 C++） | ❌ 违背重写初衷 |
| **arena（`slotmap`）+ `Tag` 索引 + 调用时传「上下文视图」** | ✅ 采用 |

```rust
pub type Tag = i32;

pub struct Model {
    pub ndm: usize, pub ndf: usize,
    pub nodes:       SlotMap<Tag, Node>,
    pub elements:    SlotMap<Tag, Box<dyn Element>>,
    pub uniaxial:    SlotMap<Tag, Box<dyn UniaxialMaterial>>,
    pub nd_mats:     SlotMap<Tag, Box<dyn NDMaterial>>,
    pub sections:    SlotMap<Tag, Box<dyn Section>>,
    pub transf:      SlotMap<Tag, Box<dyn CrdTransf>>,
    pub integrations:SlotMap<Tag, Box<dyn BeamIntegration>>,
    pub time_series: SlotMap<Tag, Box<dyn TimeSeries>>,
    pub patterns:    SlotMap<Tag, LoadPattern>,
    // ...
}

/// 元素只存 Tag（node_tags, mat_tag, sec_tag…），不存引用。
/// 分析器在遍历 elements 之前，把 Model 的**不相交字段**拆开借：
pub struct ElemCtx<'a> {
    pub nodes:    &'a mut SlotMap<Tag, Node>,
    pub uniaxial: &'a mut SlotMap<Tag, Box<dyn UniaxialMaterial>>,
    pub sections: &'a mut SlotMap<Tag, Box<dyn Section>>,
    pub transf:   &'a SlotMap<Tag, Box<dyn CrdTransf>>,
}

impl Model {
    pub fn assemble_tangent(&mut self /*, soe */) {
        let Model { nodes, elements, uniaxial, sections, transf, .. } = self;   // 字段级拆分借
        let mut ctx = ElemCtx { nodes, uniaxial, sections, transf };
        for (tag, el) in elements.iter_mut() {
            el.tangent_stiff(&mut ctx, &mut scratch);
            // soe.add_matrix(tag, &scratch)
        }
    }
}
```

要点：
- **元素不拥有节点/材料**，只记 `Tag`；`Domain` 是唯一 owner。clone 元素用「深拷贝」（`getCopy` → `clone_box`）。
- 需要 `&mut` 的上下文（材料 trial 状态要变）与 `&` 的上下文（只读查询）分成 `ElemCtx` / `ElemView`。
- `Session` 持 `Model + Analysis`；**JS 的 `Model` 对象 = `Rc<RefCell<Session>>`**（wasm-bindgen 句柄）；`new Model()` 可以有很多个，互不影响。
- 多会话（多个 `Model`）天然隔离，多线程测试 / 多个 Web Worker 都安全。

### 3.4 核心 trait（Rust 版接口草案）

```rust
pub trait UniaxialMaterial: Send {
    fn type_name(&self) -> &'static str;
    fn set_trial_strain(&mut self, strain: f64, rate: f64) -> Result<(), FeaError>;
    fn strain(&self) -> f64;
    fn stress(&self) -> f64;
    fn tangent(&self) -> f64;
    fn initial_tangent(&self) -> f64;
    fn damp_tangent(&self) -> f64 { 0.0 }
    fn rho(&self) -> f64 { 0.0 }
    fn commit_state(&mut self) -> Result<(), FeaError>;
    fn revert_to_last_commit(&mut self) -> Result<(), FeaError>;
    fn revert_to_start(&mut self) -> Result<(), FeaError>;
    fn clone_box(&self) -> Box<dyn UniaxialMaterial>;        // getCopy
    fn response(&self, path: &[&str]) -> Result<Response, FeaError> { Err(FeaError::unsupported()) }
}

pub trait Element: Send {
    fn type_name(&self) -> &'static str;
    fn node_tags(&self) -> Vec<Tag>;
    fn num_dof(&self) -> usize;                              // 常 = node_tags.len() * ndf
    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError>;
    fn initial_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError>;
    fn mass(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError>;   // 默认 0
    fn damp(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError>;   // 默认 0
    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError>;
    fn update(&mut self, ctx: &mut ElemCtx) -> Result<(), FeaError>;   // 读节点的 trial disp
    fn commit_state(&mut self) -> Result<(), FeaError>;
    fn revert_to_last_commit(&mut self) -> Result<(), FeaError>;
    fn revert_to_start(&mut self) -> Result<(), FeaError>;
    fn zero_load(&mut self);
    fn add_load(&mut self, ctx: &mut ElemCtx, load: &ElementalLoad) -> Result<(), FeaError>;
    fn set_rayleigh(&mut self, a: (f64, f64, f64, f64));      // alphaM, betaK, betaK0, betaKc
    fn response(&self, ctx: &ElemView, path: &[&str]) -> Result<Response, FeaError>;
    fn clone_box(&self) -> Box<dyn Element>;
}
```

同样风格的 `NDMaterial`、`Section`、`CrdTransf`、`BeamIntegration`、`TimeSeries`、`Integrator`、`SolutionAlgorithm`、`ConvergenceTest`、`LinearSolver`、`ConstraintHandler`。

设计细则：

- **「填缓冲」而不是返回引用**：`out: &mut Matrix/&mut Vector` 由调用方提供（scratch 复用，零分配）。
- **不移植 `*Sensitivity` 族**（DDM 不做）；可选方法给默认实现（`mass`/`damp` 默认 0）。
- `clone_box` 是 `getCopy` 的 Rust 对应物（`Box<dyn Trait>` 无法 derive Clone，用 `dyn_clone` 宏生成）。

### 3.5 分析主循环（OpenSees 的「心跳」，必须逐句对齐）

```rust
impl StaticAnalysis {
    pub fn analyze(&mut self, num_steps: usize, repo: &mut …) -> Result<(), FeaError> {
        for _ in 0..num_steps {
            self.analysis_model.analysis_step()?;
            if self.domain.stamp() != self.domain_stamp {                 // hasDomainChanged
                self.domain_stamp = self.domain.stamp();
                self.domain_changed()?;                                   // 重建 FE_Element/DOF_Group/编号/稀疏结构
            }
            if let Err(e) = self.integrator.new_step(repo) {              // LoadControl: λ += dλ; apply_load(t, λ)
                self.domain.revert_to_last_commit();
                self.integrator.revert_to_last_step();
                return Err(e);
            }
            if let Err(e) = self.algorithm.solve_current_step(repo) {     // NewtonRaphson 循环
                self.domain.revert_to_last_commit();
                self.integrator.revert_to_last_step();
                return Err(e);
            }
            self.integrator.commit(repo)?;                                 // domain.commit_state()
        }
        Ok(())
    }
}
```

`NewtonRaphson::solve_current_step` 的内部（与 `SRC/analysis/algorithm/equiSolnAlgo/NewtonRaphson.cpp` 同构）：

```
integrator.form_unbalance()                     // R = F_ext − F_int
test.start()
loop {
    integrator.form_tangent(tangent_flag)       // INITIAL_TANGENT | CURRENT_TANGENT | INITIAL_THEN_CURRENT_TANGENT
    soe.solve() -> Δu
    integrator.update(Δu)                       // node.trial_disp += Δu; element.update(ctx)
    if test.check(...) { break }                // ||R||, ||Δu||, 能量…
    if iter >= max_iter { return Err(Convergence{..}) }
}
```

**需要一并复刻的语义细节**：

- `integrator.update(Δu)` 之后调用 `domain.update()` → 每个元素 `update()`（元素读节点 trial 位移），`element.update()` 再 `section.update()` → `material.setTrialStrain(...)`。**materials 只有在 element.update() 时才推进 trial 应变**。
- `domain.commit_state()` 时：element → section → material 逐级 `commit_state()`。
- `domainChanged` 的触发：节点/单元/约束增删 → `domain.stamp` 自增 → 下个 `analyze` 步骤重建 `AnalysisModel`。
- 失败路径：`revert_to_last_commit` → 回滚到上一个收敛状态（测试：失败后 `node.disp()` 仍是上一步的值）。
- 收敛判据的读法：`analysis.lastTestNorm()` / `analysis.iterations()`（对应原 `testNorm(s)`/`testIter`）。

### 3.6 线性代数

| 层 | 方案 |
|---|---|
| 元素局部矩阵 | `Matrix` = `Vec<f64>` 行主序（与 OpenSees 列主序可互转，注意约定），常用 12×12/24×24；`Vector` = `Vec<f64>` |
| 稠密 LU（`"fullGeneral"`） | **faer** dense LU（`faer::linalg::lu::partial_pivoting`） |
| 稀疏 LU（`"bandGeneral"` / `"sparseGeneral"`） | **faer** sparse LU（+AMD 排序）；v0.1 起 `bandGeneral` 也走它（**不再自写 banded**） |
| 稀疏 LLT（`"bandSPD"` / `"profileSPD"`） | **faer** sparse LLT（+AMD）；失败回退 LDLT |
| 稀疏 LDLᵀ（`"sparseSYM"`） | **faer** sparse LDLT（对称） |
| 对角（`"diagonal"`） | 自写（10 行） |
| 迭代（CG）/ 特征值（`eigen`） | M7 后置：自写 CG（~100 行）或 faer `unstable` 的 CG；eigen 自写 Lanczos / 原生 arpack |

> **用成熟库，不自写带状/天际线**（2026-12-18 决定，分析见 [`06-Rust科学计算库与WebGPU对比.md`](./06-Rust科学计算库与WebGPU对比.md)）：原计划的 banded LU / banded Cholesky / skyline（~600–800 行）**删掉**，改用 `faer 0.24` 的 sparse LU / LLT（+AMD 排序）。规则：**能直接用 faer 就不自写**；faer 没有的才写（对角、CG、Lanczos）。faer 锁 `=0.24`（0.x API 会动）；wasm 下单线程、无 AVX → 体积/速度在 M0 做 1–2 天 spike 实测。`solver` 字符串（`bandGeneral`/`bandSPD`/`profileSPD`/…）**语义不变**，只是内部换成 faer。

> **GPU（WebGPU）**：v0.1 不做。可选后置（M8）：CPU f64 外层 + GPU f32 内层（PCG / SpMV / matrix-free / 显式动力学），自动回退、DOF 阈值。原因与数字见 [`05-GPU-WebGPU-加速路线.md`](./05-GPU-WebGPU-加速路线.md)：WGSL 无 f64，所以 GPU 只做混合精度的内层；稀疏直接分解留 CPU。

**装配接口（SOE trait）**：

```rust
pub trait LinearSoe: Send {
    fn set_size(&mut self, n: usize) -> Result<(), FeaError>;       // + 稀疏结构（nnz 模式）
    fn add_a(&mut self, rows: &[usize], cols: &[usize], v: &[f64]);// 三元组叠加（K_el 的局部→全局）
    fn add_b(&mut self, idx: &[usize], v: &[f64]);                  // 右端项
    fn zero_a(&mut self); fn zero_b(&mut self);
    fn solve(&mut self) -> Result<(), FeaError>;                    // 就地：b ← x
    fn x(&self) -> &[f64];
}
```

**容易踩的数值细节**（都是上游测试里明确考过的）：

- **NaN/Inf 守卫**：`load(nan)`、`E = NaN` → 抛 `FeaError("nonFinite")`，**不 panic、不产出 Infinity**（M1 验收点）。
- **主元容差**：LU 主元阈值（如 `1e-14 * ||A||∞`）→ 奇异 → `FeaError("singular")`。
- **对称性**：`bandSPD` 只存上三角；`sparseSYM` 只存一半 → 装配时按 `add_a` 的对称约定处理。
- **一致/集中质量**、`getMass` 的置零时机（`loadConst`、inertia）在 M3 处理。

### 3.7 JS 类 API 设计（**唯一的对外接口**，替代原「命令层」）

**定位**：`fea.js` 的公开 API = wasm-bindgen 导出的类 + 薄 TS facade（负责选项对象、重载、`.d.ts`）。
设计细节见 [`04-feajs-JS-API设计.md`](./04-feajs-JS-API设计.md)；这里是骨架。

```ts
import { Model, Steel01, Concrete01, FiberSection, RectPatch, StraightLayer,
         ForceBeamColumn2D, Linear2D, Lobatto, LoadControl, NewtonRaphson } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });          // 2D 框架：ux, uy, rz

const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 480, 0);
const n3 = m.addNode(3, 0, 144);
n1.fix("ux", "uy", "rz");

const conc  = new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
const steel = new Steel01({ fy: 60, E: 29000, b: 0.02 });

const sec = new FiberSection({
  patches: [ new RectPatch({ yI: -12, zI: -12, yJ: 12, zJ: 12, ny: 20, nz: 2, material: conc }) ],
  layers:  [ new StraightLayer({ n: 3, area: 1.0, y: 9, z: [-9, 0, 9], material: steel }) ],
});

const col = m.addElement(new ForceBeamColumn2D({
  i: n1, j: n3, section: sec,
  transform: new Linear2D(),
  integration: new Lobatto({ points: 5 }),
}));

const p = m.plainPattern();                       // 默认 Constant 时间序列
p.nodalLoad(n3, { fx: 100 });

const a = m.analysis("static", {
  integrator: new LoadControl({ stepSize: 1.0 }),
  algorithm:  new NewtonRaphson({ tol: 1e-8, maxIter: 30 }),
  solver: "bandGeneral", numberer: "rcm", constraints: "plain",
});
const res = a.run(1);                             // { ok: true, steps: 1, iterations: [4], time: 0.001 }
n3.disp();                                        // Float64Array(3)
col.basicForce();                                 // Float64Array(6)
```

**设计原则**：

1. **唯一入口 `Model`**；无全局单例（多实例互不影响，Worker 里也能用）。
2. **类 + 选项对象**：`new Elastic({ E })`；没有位置参数、没有 `'-ndm'` 字符串 flag 解析。
3. **对象即句柄**：`addNode` 返回 `Node`；`addElement(el)` 返回同一个 `el`（挂上 model 引用）。方法直调：`n.disp()`、`el.force()`。
4. **材料/截面/变换是“可复用的规格对象”**：`new Steel01({…})` 可同时传给多个单元/截面（Rust 侧按需 `clone_box`），不消耗、不绑 tag。
5. **数值一律 `Float64Array`**；矩阵行主序（文档写明）。
6. **错误即异常**：`FeaError{code}`；`analysis.run()` 不返回错误码。
7. **分析配置与运行分离**：`m.analysis(type, cfg)` → `a.run(n)`（可逐步 `a.run(1)`；`a.run(n, { onStep })` 回调给进度）。
8. **TS 类型第一等**：wasm-bindgen 生成 `.d.ts`；facade 提供宽松输入类型（`number | number[]`）。

**和原 OpenSeesPy 命令的对照**（只作理解用，不是兼容目标）：

| OpenSeesPy（已弃） | fea.js |
|---|---|
| `ops.model('basic','-ndm',2,'-ndf',3)` | `new Model({ ndm: 2, ndf: 3 })` |
| `ops.node(1, 0, 0)` | `const n1 = m.addNode(1, 0, 0)` |
| `ops.fix(1, 1, 1, 1)` | `n1.fix("ux", "uy", "rz")` |
| `ops.element('truss', 1, 1, 2, 20, 1)` | `m.addElement(new Truss({ i: n1, j: n2, A: 20, material: steel }))` |
| `ops.analyze(1)` | `a.run(1)`（不收敛抛 `FeaError`） |
| `ops.nodeDisp(2, 2)` | `n2.disp()[1]` |

### 3.8 错误、日志、返回值

```rust
pub enum FeaError {
    BadArgs(String), Unimplemented(String), NotFound { kind: &'static str, tag: Tag },
    NonFinite(String), Convergence { iter: usize, norm: f64, test: &'static str },
    Singular { stage: &'static str }, Disposed, AbiMismatch { got: u32, want: u32 },
    Io(String), Other(String),
}
```

- **跨 wasm 边界**：`Result<T, FeaError>` → `Err(JsValue)`；`From<FeaError> for JsValue` 造一个真正的 `Error` 对象：`name = "FeaError"`、`message = …`、`code = "nonFinite"` 等（`js_sys::Error::new` + 自定义属性）。JS 侧 `err instanceof Error && err.name === "FeaError"`。
- 无 int 返回码（原 OpenSees 的 −1/−2/−3 语义没了：失败就是异常；想区分原因看 `err.code`）。
- **日志**：`LogSink` trait（`console.log` / `Vec<String>`）；`model.log()` 可取回最后 N 行（dev 用）。
- `Response`：轻量值枚举（`Float`, `Vec(Vec<f64>)`, `Str`, …）用于 `el.response(path)` 一类内部查询；JS 边界转成 number / Float64Array / string。

### 3.9 序列化与 IO

- **模型 JSON**（已实现，M6.5）：`model.toJSON()` / `Model.fromJSON(json)` → `{ version: 1, ndm, ndf, time, nextElemTag, stamp, nodes:[…], elements:[{type, tag, …, state}], diaphragms:[…], patterns:[…], rayleigh, rayleighK0, rayleighKc, trbdf2 }`（可读、可 diff、可存文件；完整 committed + trial 状态；schema 见 [specs/M6-5-save-restore.md](./specs/M6-5-save-restore.md)）。
- **save/restore**（已实现，M6.5）：`model.saveBinary() → Uint8Array` / `Model.loadBinary(bytes)`；二进制帧 = 魔数 `FEAJSNAP` + 版本 1 + 48 B 头 + 每个对象 `(type_name, tag, state_bytes)` + FNV-1a-32 校验（全部 LE）；靠 `type_name` 路由表反序列化（内置材料/截面/单元/时间序列）；原生 Rust 另有 `Session::save_binary(path)/load_binary(path)` 与 `Session::{to_json_string, from_json_str, to_binary, from_binary}`；`recorders`/`envelopes` 自 M7-07 起随快照保存并恢复（规格 + 历史/包络；旧快照缺字段按空列表兼容；非有限值字符串标签）。**不支持**（明确 `unimplemented`）：`uniformExcitation` 非空、插件/JS class 自定义对象、跨版本（仅 version 1）；求解配置不保存（恢复后重新 `analysis(...)`）。
- **systemMatrix()**（原 `printA`）：返回 `{ n, values, rowIndices, colIndices }`（或稠密 `Float64Array`）；`model.writeSystemMatrix(path, {binary: true})` 写出 `int64×4` 头 + `int32 rows` + `int32 cols` + `f64 values`（保持与旧格式一致，方便对拍）。
- **recorder**：`model.recorder({ node: n2, dof: "ux" })` 之类 → `Float64Array` 历史；内部走 `OutSink` trait（文本 / 二进制）。

### 3.10 wasm-bindgen 实现要点

- **句柄**：`#[wasm_bindgen] pub struct Model { inner: Rc<RefCell<Session>> }`；`Node`/`Element`/`Material` 等句柄持 `(Rc<RefCell<Session>>, Tag)`（或 `Weak`）。**每个方法里 `borrow()` 一次**，绝不在持借时回调 JS。
- **构造/选项**：`#[wasm_bindgen(constructor)] fn new(opts: JsValue) -> Result<Model, JsError>` —— 用 `serde-wasm-bindgen` 反序列化选项对象；错误 → `FeaError("badArgs")`。
- **方法返回值**：`Vec<f64>` → JS `Float64Array`（copy，安全）；批量读接口（`node.dispMany(tags)`）减少跨界次数。
- **类层次**：wasm-bindgen **不支持类继承** → 「一个类型一个类」（`Elastic`、`Truss`、`Lobatto`…）；`addElement` 返回时用 TS facade 保留原类型（泛型签名），底层是 `ElementRef` + `typeName()`。
- **薄 TS facade**（`packages/fea.js/src/*.ts`）：选项对象、`number | number[] | Float64Array` 归一化、`.d.ts` 类型精修、`version()`、便利函数。**这一层很薄**（~1k 行），真正的逻辑在 wasm。
- **体积**：`opt-level="z"` + `lto` + `wasm-opt -Oz` + `panic="abort"`；`console_error_panic_hook` 仅 dev；默认 feature 只含 M1–M3 集合，`full` feature 全开。预算 raw ≤1.5 MB / gz ≤500 KB（M5 门槛）。
- **线程**：先单线程（无 COOP/COEP，任何静态托管都能跑）；求解放 Web Worker。`wasm-bindgen-rayon` 留以后。

### 3.11 为什么不做 Python 绑定（已取消）

- 目标用户是「在网页/Node 里写 JS 的人」；Python 用户已经有 `openseespy`（且它受 UC 非商业许可约束，不是我们的赛道）。
- 砍掉 PyO3（~0.8k 行）+ Pyodide 集成 + 一套 API 双份维护 → 少 2.5 周、少一类 bug。
- 若将来真要：核心 `feajs-api` 的 `Session` 是 typed API，包一层 PyO3 `feajs-python` 即可，**不影响核心设计**。不在 v0.1 计划内。

### 3.12 插件体系（内置与外部同一条路）

**原则**：内置 = 「编译进二进制的插件」。注册表是实例级的（每个 `Session` 一份，可覆盖、可热重载）。

```rust
pub type UniaxialFactory = Arc<dyn Fn(&MaterialArgs) -> Result<Box<dyn UniaxialMaterial>, FeaError> + Send + Sync>;

pub struct Registry { uniaxial: HashMap<String, UniaxialFactory>, elements: …, sections: …, nd_mats: …, }
impl Registry {
    pub fn register_uniaxial(&mut self, name: &str, f: UniaxialFactory);
    pub fn builtin() -> Self;                  // 所有内置（feature 裁剪）
}
```

**四种外部插件形态**：

| 形态 | 编译方式 | 加载 | 适用 | 阶段 |
|---|---|---|---|---|
| **A. Rust 内置** | 编译进 crate（feature gate） | `Registry::builtin()` | 官方内置、性能关键 | M1 起 |
| **B. 原生动态库** | `crate-type = ["cdylib"]`，C ABI | `libloading::Library::new(path)` → `feajs_plugin_entry()` | 桌面/服务器 | M6 |
| **C. WASM 插件** | 用 `feajs-plugin-sdk` 模板，`wasm32-unknown-unknown` | 浏览器 `WebAssembly.instantiateStreaming` | 浏览器运行时加载 | M6 |
| **D. JS class**（附加） | 无需编译：`feajs.registerUniaxialMaterial("MyDamper", { setTrialStrain(s){…}, stress(){…}, tangent(){…}, commit(){…}, revert(){…}, clone(){…} })` | 直接注册到 `Registry`（Rust 侧持 `js_sys::Object` 适配器） | 教学/原型 | M6 |

**C ABI（形态 B）草案**——`feajs-plugin-abi`:

```c
#define FEAJS_PLUGIN_ABI_VERSION 1

typedef struct FeajsHost FeajsHost;               /* 宿主不透明句柄 */

typedef struct FeajsPluginV1 {
    uint32_t abi_version;                         /* 必须 == FEAJS_PLUGIN_ABI_VERSION */
    const char* name;
    int  (*init)(FeajsHost* host, const FeajsHostApi* api);   /* 在 init 里调 api->register_uniaxial(...) */
    void (*shutdown)(void);
} FeajsPluginV1;

FEAJS_EXPORT const FeajsPluginV1* feajs_plugin_entry(void);
```

- `FeajsHostApi` 是函数指针表（`register_uniaxial`, `register_element`, `emit_log`, …），带 `abi_version`/`size` 字段；版本不符 → `FeaError("abiMismatch")`。
- 对象跨界用不透明指针 + `destroy` 回调；**所有对象由插件创建、插件销毁**。
- **WASM 插件（形态 C）**：「值传递 + handle」——由 `feajs-plugin-sdk` 的 `#[feajs_plugin]` 宏生成导出（`feajs_abi_version` / `feajs_create` / `feajs_destroy` / `feajs_call`），`manifest.json` 描述名称/kind/参数；宿主适配器 `WasmUniaxialMaterial` 实现 `UniaxialMaterial` → **和内置材料完全同构**（可进 `FiberSection`）。
- 跨界成本：一次 wasm→wasm 调用（经 JS 胶水）≈ 0.3–1 µs；1D 材料每步只调几次 → 可接受。3D 材料内层循环别用 wasm 插件。
- **插件优先级**：uniaxialMaterial（M6 第一批）→ NDMaterial → section → element（第二批）→ integrator/algorithm（不做）。

### 3.13 前端模拟器（纯前端）

**技术栈**：TypeScript + Vite + React + Three.js（`LineSegments2` 粗线）+ uPlot + Monaco + Web Worker。

```
apps/web/src/
  engine/   worker.ts        # 实例化 wasm，跑 fea.js 脚本 / JSON 模型
            client.ts        # 主线程 Promise RPC
  model/    script.ts        # 编辑器里的 JS 代码（fea.js API）执行 + 错误行号定位
            tree.ts          # 模型树（nodes / elements / materials）
  viewer/   scene.ts lines.ts deformed.ts contour.ts
  panels/   Editor / Results / TimeHistory / Library / Console
  examples/ *.js  *.opsr.json   # 从 EXAMPLES 移植的样例（1.1、3.1、3.3、6.1…）
```

- **写什么**：编辑器里直接写 JS（`new Model(...)`）；或加载 JSON 模型。Worker 里 `import("fea.js")` 后执行。
- **3D 视图**：节点/单元线框（粗线）、支座三角、荷载箭头、变形放大动画、结果探针。
- **结果**：`node.disp()` 时间曲线、反力表、单元 `eleForce` 探针、`systemMatrix` 调试。
- **示例库**：Example1.1 / 3.1 / 3.3 / 6.1。
- **约束**：单线程 WASM、无后端、静态托管即可；`Float64Array` 用 Transferable 零拷贝。

### 3.14 仓库目录结构（目标形态）

```
feajs/                              # 仓库根（建议 D:/feajs）
├─ Cargo.toml                       # [workspace] members = crates/*
├─ rust-toolchain.toml              # stable + wasm32-unknown-unknown
├─ crates/  (见 §3.2)
├─ packages/fea.js/                 # npm 包：dist/（wasm + js facade + d.ts）
├─ plugins/  my-damper/  truss2/    # 示例插件（Rust cdylib + wasm）
├─ oracle/  env/  cases/  gen.py    # OpenSeesPy 黄金值生成（dev-only，不发布）
├─ tests/
│   ├─ golden/  L1_*.json …         # 入库的黄金值（数值）
│   └─ js/  *.test.ts               # vitest 端到端（import dist/fea.js）
├─ apps/web/                        # 前端
├─ examples/                        # *.js / *.json（面向用户）
├─ docs/  01-… 02-… 03-… 04-…  MILESTONE-Mx.md  adr/
├─ .github/workflows/  ci.yml  wasm.yml  web.yml  oracle.yml(定时)
└─ README.md  LICENSE(MIT OR Apache-2.0)  CONTRIBUTING.md
```

---

## 4. 路线图（详细任务分解）

> 工期假设：1 名全职、熟悉 Rust + 有限元（能看懂 OpenSees 的 C++ 但**不抄**）。每周 5 天。每个里程碑最后 20% 时间用于对拍与文档。

### M0 · 基础设施（1.5 周）

**任务**
1. 装工具链：`rustup`（stable ≥ 1.80）、`rustup target add wasm32-unknown-unknown`、`wasm-pack`、`wasm-opt`（binaryen）、`pnpm`。⚠ 本机现状：**没有 rustc/cargo**（只有 node 22 / npm 10 / python 3.13）→ 先装；`pip` 指向 python3.7 而 `python3` 是 3.13 → 一律 `python3 -m pip`。
2. `cargo new` workspace（11 个 crate 空壳）+ `packages/fea.js`（npm 包骨架，`package.json` 名 `fea.js`）+ `rustfmt.toml` + `clippy` 配置。
3. CI（GitHub Actions，ubuntu）：`fmt --check`、`clippy -D warnings`、`cargo test`、`wasm-pack build crates/feajs-wasm --target web`、`wasm-pack test --node`、`cargo deny check`。
4. `feajs-core`：`Tag`、`Id`、`Vector`、`Matrix`、`FeaError`、`Response`、`LogSink`、`Registry` 空壳。
5. `feajs-wasm`：`version()` 的 wasm hello；`packages/fea.js` 能 `import { version } from "fea.js"`。
5b. **faer spike（1–2 天）**：`faer =0.24` 加 `sparse`/`sparse-linalg` feature 编 wasm → 看体积增量（`twiggy`）与 1k/10k/100k DOF 框架的 sparse LU/LLT 速度（→ 写进 `docs/adr/0002-numerics-faer.md`）。
6. oracle：`oracle/gen.py` + 第一个 case → `tests/golden/L1_*.json`（用 `openseespy` 真跑）。
7. `apps/web` hello：Vite + 一个按钮显示 `version()`。
8. ADR：`0001-ownership-arena.md`、`0002-numerics-faer.md`、`0003-js-class-api.md`（`04` 文档）、`0004-wasm-binding.md`。

**Gate**：`cargo test` 绿；`wasm-pack build` 产出 `pkg/`；`npm` 包可 import 并拿到 `version()`；hello 页能加载 wasm；golden 能读入。

### M1 · 静力线弹性骨架（3 周）— 「walking skeleton」

**JS API 范围（第一批类）**：`new Model({ndm, ndf})` · `m.addNode(tag, ...coords)` → `Node` · `n.fix(...dofNames)` · `new Elastic({E})` · `new Truss({i, j, A, material})` · `m.addElement(el)` · `new Constant()/new Linear()` 时间序列 + `m.plainPattern(series)` → `pattern.nodalLoad(node, {fx, fy, …})` · `m.analysis("static", { solver: "bandGeneral"|"bandSPD"|"fullGeneral"|"diagonal", numberer: "plain", constraints: "plain", integrator: new LoadControl({stepSize}), algorithm: new Linear() })` → `.run(n)` · `n.disp()` · `n.reaction()` · `m.reactions()` · `a.time` / `a.loadFactor` · `version()`。
（`m.analysis()` 也接受简写：`m.analysis("static")` 用默认配置 = LoadControl(1) + Linear + bandGeneral。）

**新增内部件**：`Domain`, `Node`, `Truss`（2 节点，ndm 1/2/3 通用）, `Elastic`, `LinearSeries/ConstantSeries`, `LoadPattern + NodalLoad`, `LoadControl`, `Linear`(algo), `StaticAnalysis`, `PlainHandler`, `PlainNumberer`, `DOF_Numberer`, `FE_Element`, `DOF_Group`, `AnalysisModel`, `BandGenLinSOE`（带状 LU 部分主元）, `BandSpdLinSOE`（带状 Cholesky）, `FullGenLinSOE`, `DiagonalSOE`。

**关键点**
- `fix` → `SP_Constraint` → `PlainHandler` 的「同号消去」：被约束 dof 不进方程组。
- `domainChanged` 的 stamp/编号机制（`numberer.number()` → `DOF_Group` 分配 equation number `-1` 表示固定）。
- **NaN 守卫**：`add_a/add_b/solve` 前检查 finite → `FeaError("nonFinite")`。
- 失败回滚（`revert_to_last_commit`）。

**测试**（全部自写）
- `tests/js/L1_truss_static.test.ts`：Example1.1 的 3 杆桁架（位移 + 反力）、3D 桁架、多步加载、4 种 solver 同值。
- NaN 守卫：`new Elastic({ E: NaN })` 或 `nodalLoad(node, {fx: NaN})` → `run()` 抛 `FeaError`，`code === "nonFinite"`。
- `tests/golden/L1_example1_1.json`（oracle）。
- `cargo test`：Truss 的 `PL/EA`、切线有限差分、`BandGen` 求解一个小系统。

**Gate**：vitest 绿；Example1.1 对 oracle < 1e-12；`wasm-pack test --node` 同值；`cargo run -p feajs-cli -- examples/example1_1.js` 打印位移。

### M2 · 梁 · 几何变换 · 纤维截面（4 周）

**JS API 范围**
- `Linear2D/3D`、`PDelta2D/3D`；`ElasticSection({E, A, I})` / 3D `{E, G, A, J, Iy, Iz}`；`FiberSection({patches, layers})` + `RectPatch`/`CircPatch`/`StraightLayer`
- `Lobatto`/`Legendre`/`NewtonCotes`/`Radau`：`new Lobatto({ points })`
- 单元：`ElasticBeamColumn2D/3D`、`ForceBeamColumn2D/3D`、`DispBeamColumn2D/3D`、`ZeroLength`、`ZeroLengthSection`、`TwoNodeLink`
- 材料：`ElasticPP`、`Steel01`、`Steel02`、`Concrete01`、`Concrete02`、`Hysteretic`
- 算法 `NewtonRaphson({tol, maxIter})` / `ModifiedNewton(...)`；`DisplacementControl({node, dof, step})`；`constraints: "transformation" | "penalty"`；`numberer: "rcm"`；`solver: "profileSPD" | "sparseGeneral" | "sparseSYM"`
- 查询：`el.force()`, `el.basicForce()`, `el.basicDeformation()`, `el.sectionForce()`, `el.sectionDeformation()`

**新增内部件**：`CrdTransf2d/3d`（Linear/PDelta 的 12×12/6×6 变换）；`Section` trait + `ElasticSection` + `FiberSection`（Gauss-Lobatto 积分点 + patch + layer）；`BeamIntegration`（Lobatto/Radau/Legendre/NewtonCotes）；`Element`：`ElasticBeam2d/3d`、`ForceBeamColumn2d/3d`（flexibility formulation，状态确定 `state determination` 是难点：给定节点位移 → 求基本力，需内迭代）、`DispBeamColumn2d/3d`（位移法 + 纤维截面）；`ZeroLength`、`ZeroLengthSection`、`TwoNodeLink`；`Steel01`（Giuffré-Menegotto-Pinto 滞回）、`Concrete01`（Kent-Park）、`Concrete02`（Scott 修正 + 受拉）、`Steel02`、`ElasticPP`、`Hysteretic`；`TransformationHandler` + `TransformationFE`；`PenaltyHandler`；`RCM` numberer；`ProfileSPD` 天际线求解器；`SparseGeneral`（faer 稀疏 LU）；`NewtonRaphson`/`ModifiedNewton`；`DisplacementControl`；4 个 ConvergenceTest。

**测试**
- `tests/js/L2_*.test.ts`：悬臂梁 `PL³/3EI`（`ElasticBeamColumn2D`）、MomentCurvature（`FiberSection` + `ZeroLengthSection`）、Example 3.1/3.2 pushover、`ForceBeamColumn2D` vs `DispBeamColumn2D` 对拍、`DisplacementControl` 软化段。
- oracle golden：Example2.1、3.1、3.2。

**Gate**：上述测试全绿；位移-反力对 oracle ≤1e-8 相对误差；Newton 迭代次数与 oracle 相同（±1）；`DisplacementControl` 载荷-位移曲线逐点 ≤1e-6。

### M3 · 动力时程（3 周）

**JS API 范围**
- `n.mass(...)`、`m.rayleigh({ alphaM, betaK, … })`、`m.loadConst()`、`a.time`（`setTime` 等价：`m.setTime(t)`）
- `TimeSeries`：`Constant` · `Linear` · `Path` · `Trig`；`new UniformExcitation({ direction: 1, series })`、`new GroundMotion({ series })`
- `Newmark({gamma, beta})`、`HHT({alpha})`、`TRBDF2()`；`m.analysis("transient", {...})`
- `n.vel()`、`n.accel()`；`m.recorder({...})`；`m.systemMatrix()/writeSystemMatrix()`
- 单元质量：`ElasticBeamColumn2D({ ..., mass: 0.8 })`（`consistent: true` 可选）
- `a.testNorm()`, `a.testNorms()`, `a.iterations()`

**新增内部件**：`Newmark`（含 `getVel/getAccel/update`）、`HHT`、`TransientIntegrator`、`UniformExcitation`、`GroundMotion` + `TimeSeries`（Path/Trig）；`DirectIntegrationAnalysis`；`NodeRecorder`/`ElementRecorder`/`EnvelopeRecorder`；`OutSink`（text/binary）；`systemMatrix` dump。`TRBDF2` 可归 M7。

**测试**：单节点质点（`new Model({ndm:1,ndf:1})` + `mass` + `Linear` 系列 + `Newmark` → `n.accel()` = F/m 的解析解）；弹性梁 ground motion（UniformExcitation、单元质量）；recorder（文本/二进制）；`systemMatrix` 逐位对拍。

**Gate**：上述测试全绿；Newmark 时程对 oracle ≤1e-6；`systemMatrix` 二进制逐位一致；1000 DOF × 1000 步 < 2 s（wasm，Chrome）。

### M4 · 连续体单元（4.5 周）

**JS API 范围**
- `new ElasticIsotropic({ E, nu })`；`new ElasticMembranePlateSection({ E, nu, h })`
- 单元：`FourNodeQuad`、`Tri31`、`SSPquad`、`Brick`、`SSPbrick`、`ShellMITC4`
- 面荷载/体荷载：`eleLoad` → `pattern.eleLoad(el, {...})` 或 `el.load({...})`
- 应力应变：`el.stress()`、`el.strain()`（对应原 `eleResponse` 的 stress/strain 路径）
- 另加 **`rigidDiaphragm`**（多点约束；`TransformationHandler` 已具备）→ 让壳剪力墙用例可写

**新增内部件**：2D/3D 形函数 + Gauss 积分；`NDMaterial` trait + `ElasticIsotropic`；`ShellMITC4`（MITC4 剪切锁定处理）；`SSPquad`/`SSPbrick`（稳定化单点积分）；`Brick`（8 节点三线性）；`FourNodeQuad`；`Tri31`（6 节点常应变 / 3 节点）；`RigidDiaphragm` 约束。

**测试**：`tests/js/L4_*.test.ts`：Tri31 应变、壳剪力墙（ShellMITC4 + rigidDiaphragm，手算对照）、Example6.1（2D 实体简支梁）/`7.1`（3D 壳）/`8.1`（3D 砖悬臂）、patch test（常应变场 → 位移 1e-12）。

**Gate**：Example6.1/7.1/8.1 对 oracle ≤1e-8；patch test 1e-12。

### M5 · WASM 绑定 + 前端模拟器 v0.1（4 周）

**任务**
1. `feajs-wasm` 全量类导出（`Model` + 各 `Node`/`Element`/材料/截面句柄 + `FeaError`）；`packages/fea.js` facade + `.d.ts`。
2. `apps/web`：Worker 里跑 `fea.js` 脚本；Monaco 编辑器；Three.js 视图（线框 + 支座 + 箭头）、变形动画、结果面板、示例库（Example1.1、3.1、3.3、6.1）。
3. 前端 E2E（Playwright）；`wasm-bindgen-test` 跑 L1–L3 golden。
4. 体积/性能预算（§1.5-5）。

**Gate**：浏览器里 Example1.1 与 3.3 能跑且 3D 动画正常；Playwright 绿；wasm raw ≤1.5 MB / gz ≤500 KB；L1–L3 golden 在 node 的 wasm 测试里同值通过。

### M6 · 插件体系（3 周）

**任务**（见 §3.12）
1. `Registry`（实例级）+ 所有 builtin 改为经 registry 注册（**先做这一步，再谈插件**——保证 builtin 与插件同构）。
2. `feajs-plugin-abi`（C ABI 头、版本检查、函数指针表）+ 宿主 `libloading` 加载器 + 测试插件 `plugins/my-damper`（一个 BoucWen-like 单轴材料，Rust）。
3. `feajs-plugin-sdk`（`#[feajs_plugin]` 宏 + 模板 + `feajs plugin new`）。
4. WASM 插件加载路径（浏览器 `WebAssembly.instantiateStreaming` + manifest）+ 示例 `plugins/truss2`（自定义单元）。
5. JS class 注册 API（`feajs.registerUniaxialMaterial(name, obj)`）。
6. 文档 `docs/plugins.md`：ABI 表、SDK 用法、限制（性能/沙箱）。

**Gate**：同一「自定义单轴材料」以 Rust 内置 / dylib / wasm / JS class 四种形态注册，进入同一 `FiberSection`、解同一悬臂梁 → **结果逐位一致（≤1e-14）**；浏览器 demo 运行时 fetch 并加载 `.wasm` 插件成功；ABI 版本不符有明确报错。

### M6.5 · save / restore（0.5–1 周，可并进 M6 尾）

`model.saveBinary(path)` / `Model.loadBinary(buf)`：把整套 `Model`（含每个对象的 committed state 与 trial state）序列化成二进制快照（`type_name` + 状态字节），靠 registry 反序列化。`model.toJSON()/fromJSON()` 走 JSON 路线。

### M7 · 扩展 backlog（持续，按优先级滚动）

| 优先级 | 项 | 为什么 |
|---|---|---|
| 1 | `ArcLength` / `MinUnbalDispNorm` 积分器 | 软化段 pushover 的常用手段 |
| 2 | `eigen` 特征值 + 模态（自写 Lanczos / 原生 arpack） | 模态分析 |
| 3 | `HystereticSM`、`SteelDRC(V)`、`Pinching4`、`BoucWen`、`Concrete04`、`ReinforcingSteel` | 更多材料 |
| 4 | recorder 更多类型、`save/restore` 打磨 | |
| 5 | `HHT`/`TRBDF2`/`GeneralizedAlpha`/`ExplicitDifference` 全量 | 动力时程稳定性选项 |
| 6 | `SSPquadUP`、`brickUP`/`bbarBrickUP`/`SSPbrickUP`、u-p 耦合材料 | 多孔介质 |
| 7 | `KrylovNewton`/`BFGS`/`Broyden`/`NewtonLineSearch` + `Accelerator` | 收敛困难模型 |
| 8 | `equalDOF`、`rigidLink`、`imposedMotion`、`Penalty`（已交付）/`Lagrange` 约束完善 | 建模常用 |
| 9 | `responseSpectrum`、`modalDamping` | 工程常用 |
| 10 | `ZeroLengthContact*`、`Joint2D/3D`、`MVLEM`、`ShellNLDKGQ`、`ShellMITC9`、`Tri31UP` … | 研究常用，按需 |
| 11 | `Corotational` 变换（4 个脚本用过；2D 共旋弹性梁 `CorotationalBeam2D` 已交付 M7-14，3D 共旋余）、`TwoNodeLink` 更多方向 | |
| 12 | **GPU/WebGPU 后端**（M8：G0 spike → G1 `gpuCg` → G2 显式动力学 batch；6–8 周） | 大模型加速；见 05 文档 |

> 状态（滚动）：已交付优先级 1–2（`ArcLength` / `MinUnbalDispNorm` 静力积分器与 `eigen` 特征值/模态分析；提交 `6318257` + 审查修订 `99affb2`/`4082a05`；见 [`MILESTONE-M7.md`](MILESTONE-M7.md)、[`specs/M7-01-integrators.md`](specs/M7-01-integrators.md)、[`specs/M7-02-eigen-modal.md`](specs/M7-02-eigen-modal.md)）；**优先级 3 第一批**（`BoucWen`、`Concrete04` 单轴材料；原实现已入库 `66157e2`，独立审查结论 不通过 0 Blocker / 3 Major / 2 Minor / 2 Nit → 修订完成（修订提交 `fb32cea`、docs 回填 `d369efc`）；见 [`specs/M7-03-materials-boucwen-concrete04.md`](specs/M7-03-materials-boucwen-concrete04.md)）；**优先级 7 第一批**（静力收敛算法 `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`，clean-room；原实现入库 `0a081de`，独立审查结论 不通过 1 Blocker / 1 Major / 5 Minor / 2 Nit → 审查修订完成：`ArcLength` 仅支持 `NewtonRaphson`/`ModifiedNewton`、四新算法 + `ArcLength` → `badArgs`；见 [`specs/M7-04-solvers.md`](specs/M7-04-solvers.md)）；**优先级 5**（时程积分器 `GeneralizedAlpha`（Chung–Hulbert 1993）与 `ExplicitDifference`（中心差分显式），clean-room；`rhoInf` 单参数/双参数、Rayleigh 4 项、加权外载、首步平衡 `a_0`（零质量自由 dof `a_0=0` 缩减求解）；显式对角/集中质量（合并三元组 + `1e-12·max_diag` 容差）、仅 `alphaM` 阻尼、`P(t_n)`、条件稳定 `dt<2/ω_max`；wasm/JS 类 + d.ts、Rust 26 + JS 14 tests、示例；原实现 `3e1ee52`，独立审查结论 无 Blocker / 3 Major / 7 Minor / 2 Nit → 审查修订完成（修订工作树 `<待提交>`；wasm raw 1,286,853 B / gzip 443,051 B，余量 68,949 B ≈13.5%）；见 [`specs/M7-05-transient-integrators.md`](specs/M7-05-transient-integrators.md)）；**优先级 9 前半**（`responseSpectrum` 反应谱分析，clean-room、无新依赖；基于 `eigen` 模态 + 设计反应谱 `Sa(T)` 分段线性插值（范围外端点常值外推）+ 参与系数 `Γ_i=φ_iᵀMr` / 有效模态质量 `M_eff=Γ_i²` / `M_tot=rᵀMr` / `Sd=Sa/ω²` / `Sv=Sa/ω` / 模态位移 `u_i=Γ_i φ_i Sd` / 模态基底剪力 `V_i=M_eff Sa_i` + SRSS / CQC（Der Kiureghian 1981 等阻尼 `ρ=8ζ²(1+r)r^{3/2}/((1−r²)²+4ζ²r(1+r)²)`；任务书 `(1+r²)²` 为笔误已改正确式）；`m.responseSpectrum(opts)`：`spectrum [[T,Sa],...]`（仅 `number[][]`）、`direction` 必填 0-based 每节点 dof 索引、`numModes` 默认 `min(n_free,6)`、`combine` 默认 `"SRSS"`、`damping` 默认 `0.05`、可选字段 `null`/`undefined` 取默认、未知键/非法值 `badArgs`/`nonFinite`、`eigen` 错误透传（`K` 非 SPD / `M` 全零 / 正特征值不足 / `rigidDiaphragm` → `unimplemented`）、`M_tot<=0` → `badArgs("no mass in direction")`、`toJSON()` 逐位只读；Rust 9 + JS 7 tests + 示例 `response_spectrum.js` 11/11；提交 `86834be`，独立审查通过 0 Blocker/0 Major/2 Minor → 已修订；wasm raw 1,301,234 B / gzip 447,584 B，余量 64,416 B ≈12.6%；见 [`specs/M7-06-response-spectrum.md`](specs/M7-06-response-spectrum.md)）；**优先级 4**（recorder 更多类型 + save/restore 打磨：单元记录器 `field` ∈ `axialForce`/`basicForce`/`basicDeformation`/`sectionForce`/`sectionDeformation`/`stress`/`strain` + `component`（`Envelope` 同步；旧 `ElementAxial`/`{element, field:"axialForce"}` 在不支持轴向力元素上保持 `unimplemented`，新显式字段 `badArgs`）；快照 JSON/二进制保留并恢复 `recorders`/`envelopes` 历史与规格、NaN/±∞ 字符串标签（envelope 极值/时刻只允许全 NaN 或全有限）、严格校验（含包络极值/时刻自洽）、旧快照缺字段按空列表兼容、`uniformExcitation` 仍 `unimplemented`；Rust `m7_recorders.rs` 16 + JS `m7_recorders.test.ts` 15 + 示例 `recorders_snapshot.js` 35/35；wasm raw 1,316,507 B / gzip 452,994 B，余量 59,006 B ≈11.5%；初始提交 `46c2153`，独立审查结论 不通过（0 Blocker / 1 Major / 6 Minor / 3 Nit）→ 审查修订完成（修订提交 `101e4b9`）；见 [`specs/M7-07-recorders-snapshot.md`](specs/M7-07-recorders-snapshot.md)）。**M7-08（优先级 9 后半：`modalDamping` 模态阻尼；提交 `aa5ac31`，独立审查 不通过 0 Blocker / 1 Major / 2 Minor / 0 Nit → 修订完成；Rust 500 / vitest 37·271 / examples 35 / wasm raw 1,327,053 B / gzip 456,650 B）**：`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`（`Φ`/`ω` 取自调用时刻切线 `K` 与质量 `M` 的前 `max_mode+1` 阶 M-归一自由 dof 振型，`eigen` 同源只读克隆域；`ratios = [[mode, zeta], ...]` 0-based、`0 <= ζ < 1`、重复 mode / 越界 / 空 / 非有限 → `badArgs`/`nonFinite`、`K` 非 SPD / `M` 全零 / 无自由 dof → `badArgs`、隔板 → `unimplemented`）；`Session::{set_modal_damping, clear_modal_damping, modal_damping}` + `m.modalDamping({ ratios })` / `m.clearModalDamping()` + d.ts；Newmark / HHT / TRBDF2 / GeneralizedAlpha 切线 `K_eff`（`w·a1·C_modal` / `k_h·C_modal` / `(1−α_f)·a1·C_modal`）、残差/反力 `C v`、GA 首步 `a_0` 接入（六 solver 可用）；**与 Rayleigh 互斥（后设置者生效）**；`ExplicitDifference` → `badArgs`（`run(0)` 也校验）；模态启用期间 `toJSON()`/`saveBinary()` → `unimplemented`（消息含 `modal damping`），`clearModalDamping()` 后恢复；Rust `m7_modal_damping.rs` 13 + `feajs-analysis` 单测 +2 + JS `m7_modal_damping.test.ts` 10 + 示例 `modal_damping.js` 46/46；wasm raw 1,327,053 B / gzip 456,650 B，余量 55,350 B ≈10.8%；Rust 500 / vitest 37·271 / examples 35；审查修订完成（报告 `docs/reviews/codex-independent-review-M7-08-2026-12-22.md`；修订提交 `deaa30b`）；见 [`specs/M7-08-modal-damping.md`](specs/M7-08-modal-damping.md)）。**M7-09（优先级 8 第一批：`equalDOF` 与 `rigidLink`（`bar` / `beam`）约束；clean-room、无新依赖；复用隔板主从变换 `u_full = T·u_retained`；Rust 527 / vitest 38·285 / examples 36 / wasm raw 1,350,109 B / gzip 464,128 B；提交 `31bc3be`（独立审查：不通过 0 Blocker / 1 Major / 3 Minor / 1 Nit → 审查修订完成；报告 `docs/reviews/codex-independent-review-M7-09-2026-12-22.md`））**：`Domain::{EqualDof, RigidLink, RigidLinkKind, has_constraints, add_equal_dof, add_rigid_link}`（创建校验全 `badArgs` 且失败不改状态：节点存在、`master != slave`、`dofs` 非空/`< ndf`/不重复、**同一从 dof 只允许一条约束**（含与隔板双向冲突）、`beam` 需 `(ndm,ndf) ∈ {(2,3),(3,6)}`）；`equalDOF`：`u_s[d] = u_m[d]`；`rigidLink("bar")`：从节点平动 = 主节点、转动不约束；`rigidLink("beam")`：2D `ux_s = ux_m − Δy·rz_m`、`uy_s = uy_m + Δx·rz_m`、`rz_s = rz_m`，3D `u_s = u_m + θ_m × Δx`、`θ_s = θ_m`；链由 `resolve` 递归展开、环 `badArgs`（`cyclic`）、主 dof 固定 → 从 dof 0、从 dof 已固定 → 求解期 `badArgs`；`static_analysis` 5 处路由 `has_constraints()`（与隔板同集合：`LoadControl` Linear / Newton / ModifiedNewton / 四新算法 + `MinUnbalDispNorm`），`DisplacementControl` / `ArcLength` / 5 时程积分器（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`；`Session::{equal_dof, rigid_link, equal_dof_count, rigid_link_count}` + `m.equalDOF(master, slave, dofs)`（**1-based** dofs）/ `m.rigidLink("bar"|"beam", master, slave)` + d.ts；M6.5 快照 JSON `equalDofs` / `rigidLinks` + 二进制 `EqualDof` / `RigidLink` 记录（旧快照空列表兼容；畸形 `badArgs`；`imposedMotion` 仍不支持）；Rust `m7_constraints.rs` 24 + `feajs-core` 单测 +1 + JS `m7_constraints.test.ts` 14 + 示例 `constraints_equal_dof_rigid_link.js` 35/35；wasm raw 1,350,109 B / gzip 464,128 B（余量 47,872 B ≈9.4%）；见 [`specs/M7-09-constraints-equal-dof-rigid-link.md`](specs/M7-09-constraints-equal-dof-rigid-link.md)。**M7-10（优先级 8 第二批：`imposedMotion` 规定节点位移时程，静力；clean-room、无新依赖；Rust 548 / vitest 39·301 / examples 37 / wasm raw 1,363,378 B / gzip 467,992 B；提交 `0b5d2ce`（独立审查：不通过 0 Blocker / 1 Major / 4 Minor / 3 Nit → 审查修订完成；报告 `docs/reviews/codex-independent-review-M7-10-2026-12-22.md`））**：`Session::{imposed_motion(node, dof /* 0-based */, series), imposed_motion_count, restore_imposed_motion}` + `ImposedMotion{node, dof, series}`；`m.imposedMotion({ node, dof /* 1-based */, series })`（`LinearSeries` / `ConstantSeries` / `Path` / `Trig`；未知键/缺键/裸句柄/非法 dof（字符串、小数、布尔、`null`、越界）→ `badArgs`，`NaN`/±Inf → `nonFinite`）+ d.ts；`feajs-analysis` 新增 `free_dof_map_prescribed` / `write_prescribed` / `run_static_step_prescribed` / `run_newton_step_prescribed`（既有 `run_static_step` / `run_newton_step` 不动）；仅静力 `LoadControl`（`Linear` / `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）：每步末 `t_new` 规定 dof 位移 = `series.factor_at(t_new)`，`disp == disp_commit == series(t_new)`，固定与未固定 dof 均可（未固定 dof 不进自由表、等效固定为规定值），自由 dof 解 `K_ff u_f = P_f − K_fc u_c` / Newton，`f_int` 含规定位移贡献，`reactions()` 全 dof `f_int − P`；**t=0 初始状态**：创建即 `disp = disp_commit = series(0)`、不求解/不改反力（`Path` 首值、`Constant` 常数立即生效；`Linear` 为 0）；校验：节点存在、`dof < ndf`、重复 `(node, dof)`、约束从 dof 冲突 → `badArgs`，模型有 `rigidDiaphragm`/`equalDOF`/`rigidLink` → `unimplemented`（反向已有 imposedMotion 再建三类约束 → `unimplemented`），`series` 初值或步内 `t_new` 非有限 → `nonFinite`（步内回滚），失败不改状态；`DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` / 5 种时程积分器（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（消息含 `imposedMotion`）；M6.5 快照 JSON `imposedMotions: [{node, dof, series}]`（`rigidLinks` 之后、`patterns` 之前）+ 二进制 `ImposedMotion` 记录（`RigidLink` 之后、`PlainPattern` 之前，`tag` = 序号）；旧快照缺字段/缺记录 → 空列表兼容；恢复严格校验（畸形 `badArgs`，含 `imposedMotions[i]` 路径；约束共存 `unimplemented`）；恢复不重放 `series(time)`（往返逐字节、中途恢复续算与连续逐字节）；Rust `m7_imposed_motion.rs` 20 + JS `m7_imposed_motion.test.ts` 16 + 示例 `imposed_motion.js` 34/34；见 [`specs/M7-10-imposed-motion.md`](specs/M7-10-imposed-motion.md)。**M7-11（优先级 11 第一批：`TwoNodeLink` 两节点连接单元，2D/3D 按局部方向配单轴材料，槽位可 `null`；clean-room、无新依赖；Rust 575 / vitest 40·313 / examples 38 / wasm raw 1,388,308 B / gzip 475,823 B；提交 `024cfb3`（独立审查：不通过 0 Blocker / 2 Major / 8 Minor / 3 Nit → 修订完成；报告 `docs/reviews/codex-independent-review-M7-11-2026-12-22.md`））**：`TwoNodeLink::new(tag, i, j, ndm, ndf, materials, orientation, vecxz)` + `Session::add_two_node_link(i, j, materials, orientation, vecxz)`；`new TwoNodeLink({ i, j, materials, orientation?, vecxz? })` + `m.addElement` 分派 + wasm `m.addTwoNodeLink(...)` + d.ts；零长度连接语义（节点不重合时同样，无刚体臂/长度修正，等价 OpenSees `-shearDist 1.0`，与默认 `shearDist=0.5` 不同）`d_k = t_k·(u_j − u_i)`（平动）/ `t_k·(θ_j − θ_i)`（3D 转动）/ `rz_j − rz_i`（2D 转动），`q_k = σ_k(d_k)`、`K = Σ k_k b_k b_kᵀ`、i 侧 `−q_k t_k` / j 侧 `+q_k t_k`；2D `orientation [ux,uy]` 归一化（缺省 `j−i`，重合 `[1,0]`）、y 恒为 x 逆时针 90°；3D `z = normalize(vecxz − (vecxz·x)x)`、`y = z × x`（`vecxz` 为 z 参考、缺省 `[0,0,1]`，与 `beam3d.rs` 一致；OpenSees `-orient` y 参考映射 `y_ops = normalize(vecxz × x)`；2D 拒绝 vecxz；平行 → `badArgs`）；2D 槽 0/1/2 = 轴向/剪切/转动（`ndf=2` 仅 0/1），3D 槽 0..2 平动、3..5 转动；每槽单轴材料或 `null`（不耦合，至少一非 null）；`basicForce` 空槽恒 0、`basicDeformation` 按槽位保留几何投影、`axialForce` 仅槽 0 有材料、`stress/strain/section*` → `None`；零质量、无几何非线性；OpenSeesPy 3.8.0 黑盒探针 11 项 / 协议 + `tests/golden/M7_two_node_link.json`（8 协议：线性 7 协议 `max|diff| = 6.661e-16`、Steel01 12 步 `2.220e-16`）；M6.5 快照 JSON 元素 `{type:"TwoNodeLink", tag, i, j, materials, orientation, vecxz, state}`（含 `cDeformation/cForce/cTangent`）+ 二进制 `TwoNodeLink` 记录（13 种内置单元，旧快照兼容、严格校验、空槽 state 必须 0、Steel01 中途恢复续算逐字节）；Rust 单元 5 + 集成 `m7_two_node_link.rs` 22 + JS `m7_two_node_link.test.ts` 12；golden 8 协议（非重合 2D/3D 显式 `-shearDist 1.0`，等价 OpenSees 零长度弹簧语义；`basicForce` 空槽恒 0、`basicDeformation` 全槽保留几何投影）；3D 缺省方向+缺省 `vecxz` 平行 → 创建/JSON/二进制恢复 `badArgs`；快照缺节点 `badArgs` / 空槽 `state` 必须 0；示例 `two_node_link.js` 31/31；见 [`specs/M7-11-two-node-link.md`](specs/M7-11-two-node-link.md)。**M7-12（优先级 4 余项第一批：recorder 采样定时器 `every`，每 k 个成功步采样、默认 1 逐位不变；快照保留 `every`/`stepsSinceRecord` 相位（旧快照兼容、奇/偶中途恢复续算逐字节一致）；clean-room、无新依赖；Rust 592 / vitest 41·326 / examples 39 / wasm raw 1,390,912 B / gzip 476,743 B；提交 `5b78850`（独立审查：通过 0 Blocker / 0 Major / 3 Minor / 3 Nit → 已修订；报告 `docs/reviews/codex-independent-review-M7-12-2026-12-22.md`）；见 [`specs/M7-12-recorder-sampling.md`](specs/M7-12-recorder-sampling.md)）**。**M7-13（优先级 4 余项第二批：多节点/多自由度向量 recorder `nodes × dofs`——`width = nodes.len()*dofs.len()`、`values` 扁平 `values[s*width+c]`、节点外层/dof 内层保持输入顺序/重复允许、每通道与标量 record 逐位一致；JS `m.recorder({ nodes, dofs, response?, every? })` + `Recorder.width`；Envelope 不支持向量 → `badArgs`；M6.5 快照 `kind:"nodeSet"` + `values.len()==times.len()*width` 校验 + 旧快照兼容 + 静力/transient 奇偶中断续算逐字节；clean-room、无新依赖；Rust 605 / vitest 42·342 / examples 40 / wasm raw 1,398,087 B / gzip 479,598 B；提交 `dd57218`（独立审查：通过 0 Blocker / 0 Major / 2 Minor / 0 Nit → 文档收口已修订；报告 `docs/reviews/codex-independent-review-M7-13-2026-12-22.md`）；见 [`specs/M7-13-vector-recorder.md`](specs/M7-13-vector-recorder.md)）**。**M7-14（优先级 11 第二批：`CorotationalBeam2D` 共旋弹性梁，2D 有限转动几何非线性；clean-room、无新依赖；`k_b` 长度取初始 `L0`（OpenSees `Corotational` 3.8 对拍）、相对弦角归一化主值（叉积/点积 `atan2`，`(−π, π]`；跨半周卷曲不支持）、精确一致切线（FD `1.051e-9`）、质量初始构型（变形后 OpenSees `eigen` `7.22e-15`）；静力 7 算法 / DC 6 算法 / ArcLength / MinUnbal / 时程 5 积分器 / eigen / modalDamping / responseSpectrum / recorder + Envelope；M6.5 快照第 14 种内置单元；OpenSeesPy 3.8.0 golden 7 协议 / 65 步 `max|diff| 8.527e-11`；Rust 626 / vitest 43·352 / examples 41；wasm raw 1,416,601 B / gzip 485,836 B；提交 `5a84f40`（独立审查：不通过 0 Blocker / 1 Major / 4 Minor / 3 Nit → 修订完成；报告 `docs/reviews/codex-independent-review-M7-14-2026-12-22.md`）；见 [`specs/M7-14-corot-beam2d.md`](specs/M7-14-corot-beam2d.md)）**。**M7-15（优先级 8 第三批：Penalty 罚函数约束法——`equalDOF` / `rigidLink` 可选 `method:"penalty"` + `alpha` 缺省 `1e8`；`g = bᵀu`、`f = α g b`、`K = α b bᵀ`；纯 penalty 支持 `LoadControl` 7 算法 / `MinUnbalDispNorm` / `DisplacementControl` / `ArcLength`；不可与变换法/`rigidDiaphragm` 混用；transient/eigen/modalDamping/responseSpectrum 不支持；M6.5 快照可选 `method`/`alpha`（transform 字节不变、严格校验）；clean-room、无新依赖；Rust 654 / vitest 44·368 / examples 42；wasm raw 1,430,347 B / gzip 491,552 B（余量 20,448 B ≈4.0%）；见 [`specs/M7-15-penalty-constraints.md`](specs/M7-15-penalty-constraints.md)）**。**M7-16（优先级 4 余项第三批：recorder 文件 sink——Node 入口 `m.recorder({ ..., sink })` 可选 `sink: "path" | { path, format?: "csv" | "text" }`；创建时覆盖写初文件（仅表头）；每次 `Analysis.run()` 成功后同步覆盖写完整当前内容 `rec.toCSV()`（static/transient/run(0)；run 抛错不刷新）；`Recorder.flushSink()`（无 sink no-op）；`envelopeRecorder` 无 CSV/text 导出 → 传 sink `badArgs`；非法 sink → `badArgs` 且不创建 recorder；写失败原始 Node 错误；`sink` 不进入 `toJSON()`/`saveBinary()`；浏览器入口拦截报错且不引入 `node:fs`；纯 JS facade、Rust/wasm 0 字节变化；Rust 654 / vitest 45·385 / examples 43；wasm raw 1,430,347 B / gzip 491,552 B（不变）；提交 `849923c`（独立审查：通过 0 Blocker / 0 Major / 4 Minor / 3 Nit → 修订完成；报告 `docs/reviews/codex-independent-review-M7-16-2026-12-22.md`）；见 [`specs/M7-16-recorder-file-sink.md`](specs/M7-16-recorder-file-sink.md)）**。优先级 3 剩余 `HystereticSM` / `SteelDRC(V)` / `Pinching4` / `ReinforcingSteel`、优先级 4 剩余（快照压缩可选；单元字段/采样定时器/多节点向量记录/文件 sink 已交付）、优先级 6、优先级 7 剩余 `Accelerator` 独立对象、优先级 8 第二批 `imposedMotion` 已交付（M7-10）、第三批 `Penalty` 已交付（M7-15）、剩余 `Lagrange`、优先级 11 剩余 3D 共旋/其它单元变换与 `TwoNodeLink` 更多方向、优先级 10–12 尚未实现，保留为持续 backlog（上表不变）。

---

## 5. 测试与验收体系

### 5.1 测试层

| 层 | 工具 | 位置 | 跑在哪 |
|---|---|---|---|
| Rust 单测 | `cargo test` | 各 crate `#[cfg(test)]` | CI ubuntu + windows |
| JS 端到端（L1–L5） | `vitest`（node 22，import `dist/fea.js`） | `tests/js/*.test.ts` + `tests/golden/*.json` | CI |
| wasm | `wasm-pack test --node` | `crates/feajs-wasm/tests/` | CI（node 22） |
| 浏览器 E2E | Playwright (chromium headless) | `apps/web/e2e/` | CI |
| oracle（生成 golden） | OpenSeesPy 真机 | `oracle/` | **本机 / 定时**，不入常规 CI |

### 5.2 从「上游场景」到自写测试

- 上游 `tests/*.py` 是 **Regents 版权** → **不进发布仓库**（只在本机做行为对照）。
- API 不同（没有 `ops`、没有命令）→ **不移植代码**，把 19 个上游文件当**场景清单**，用 fea.js API 重写成 `tests/js/*.test.ts`：

| 上游场景 | fea.js 测试（自写） | 级别 |
|---|---|---|
| test_bandgen_solver（NaN 守卫） | `L1_nonfinite_guard.test.ts` | M1 |
| test_force-beam-column | `L2_forceBeamColumn.test.ts` | M2 |
| test_mod_elastic_beam_loads | `L3_mod_elastic_beam.test.ts` | M3 |
| test_elastic_beam_ground_motion | `L3_ground_motion.test.ts` | M3 |
| test_binary_recorder / test_printA_binary | `L3_recorder.test.ts` / `L3_system_matrix.test.ts` | M3 |
| test_particle-dynamics | `L3_point_mass.test.ts` | M3 |
| test_tri31-strain / test_shell_shear_walls | `L4_tri31.test.ts` / `L4_shell_wall.test.ts` | M4 |
| test_hystereticsm_reconnection / test_steeldrcv_* / save_restore | M7 backlog | — |
| test_ssp-quad-up / test_brick-up-body-force | M7 backlog | — |
| 4 个 sensitivity 文件 | **不做** | — |

### 5.3 API 冒烟测试

- `tests/js/api/*.test.ts`：每个导出类——构造时给非法选项 → `FeaError("badArgs")`；合法调用正常；`dispose()` 后再用 → `FeaError("disposed")`。
- `npm pack` → 在干净目录 `npm install ./fea.js-0.1.0.tgz` → 跑一个 10 行的 smoke 脚本（验证包内容/wasm 路径都对）。

### 5.4 性能基准（`benches/`）

| 基准 | 目标（native） | 目标（wasm, Chrome 单线程） |
|---|---|---|
| 桁架 1 万 dof 静力 | < 30 ms | < 100 ms |
| 框架 1000 dof 静力（bandGeneral） | < 5 ms | < 20 ms |
| 1000 dof × 1000 步 Newmark | < 1 s | < 2 s |
| 纤维截面 100 片层 × 1000 步 | < 200 ms | < 500 ms |
| wasm 体积 | — | raw ≤1.5 MB，gz ≤500 KB |

用 `criterion`（native）+ 一个 JS `performance.now()` 基准页（wasm）。

### 5.5 CI 流水线

- `ci.yml`（push/PR）：fmt → clippy → `cargo test --workspace` → `cargo deny check` → `wasm-pack build` → `wasm-pack test --node` → `pnpm -C packages/fea.js build` → `vitest run` → 体积检查（wasm-opt 后 ≤1.5 MB 否则失败）。
- `web.yml`：`pnpm build` + Playwright。
- `oracle.yml`（每周）：装 `openseespy` → 重生成 golden → 有 diff 开 issue（**不自动合并**）。

---

## 6. 风险与对策

| # | 风险 | 概率 | 影响 | 对策 |
|---|---|---|---|---|
| R1 | **范围爆炸**：看到 318 个单元忍不住多做 | 高 | 工期 | 功能白名单 + feature gate + 每阶段硬 gate；新单元必须有 ≥2 个对拍用例才准进 |
| R2 | **数值不一致**（迭代路径分叉、BLAS 求和顺序） | 中 | 可信度 | 容差分级；golden 逐 case 定公差；线性问题先做到 1e-12；对迭代步数做「±1 步」容忍 |
| R3 | **Rust 借用模型卡壳**（M2 的 FiberSection/ForceBeamColumn 状态确定） | 中 | 进度 | M1 就用 `Truss` 把 arena+Ctx 走通；M2 前先写 ADR 验证 `Section` 的 `&mut ctx` 签名 |
| R4 | **WASM 体积/性能** | 中 | 体验 | `opt-level=z`+lto+wasm-opt；`faer` 特性裁剪；不引 C/Fortran；CI 体积门槛；性能基准入 CI |
| R5 | **许可证/商标**（§9） | 高 | 法律 | clean-room 规则写进 CONTRIBUTING；独立命名 fea.js；不复制上游代码；文档注明 "not affiliated" |
| R6 | **上游演进**（master 每周变） | 中 | 对齐 | 锁定 `v3.8.0` 的语义；每次升级用 oracle 重生成 golden 看 diff |
| R7 | **JS API 设计返工**（`Model`/句柄/选项对象的第一版不顺手） | 中 | M1/M2 | M1 前冻结 ADR-0003；先把 README 的 3 个示例写出来再实现；API 用 TS 类型表达、示例即测试 |
| R8 | **单人/时间** | 高 | 总 | 每个里程碑可独立交付；文档先行；不自研数值库（用 `faer`）；把 M7 当 backlog 不承诺 |
| R9 | **wasm 句柄生命周期**（dispose 后使用、JS 侧 GC 提前收） | 中 | 崩溃/内存 | `Rc` 句柄 + `disposed` 检查；`FinalizationRegistry` 只做警告；测试覆盖 `dispose()` 语义 |
| R10 | **faer 0.x API 变动 / wasm 性能打折** | 中 | 依赖 | 锁 `=0.24` 具体小版本；升级走 ADR + 全量测试；M0 做 faer wasm 体积/速度 spike（1–2 天）；不达标就砍特性或回退自写 |

---

## 7. 工时估算

| 里程碑 | 周 | 累计 | 备注 |
|---|---:|---:|---|
| M0 基建 | 1.5 | 1.5 | 含工具链安装/CI/oracle |
| M1 静力线弹性 | 3 | 4.5 | 最大不确定性在「第一次把借用模型走通」+ JS API 定稿 |
| M2 梁/纤维/非线性 | 4 | 8.5 | 最重的一块（ForceBeamColumn 状态确定 + FiberSection） |
| M3 动力时程 | 3 | 11.5 | |
| M4 连续体 | 4.5 | 16 | 形函数/积分/壳 |
| M5 WASM + 前端 v0.1 | 4 | 20 | |
| M6 插件（+ M6.5 save/restore 0.5–1） | 3 | 23 | |
| **小计** | **23** | | 单人全职（v0.1） |
| 缓冲 20% | 4.6 | **≈27.6** | 约 6.5 个月到 v0.1 |

- 兼职（每周 10 小时）→ ×3.5 ≈ 80 周 ≈ 18 个月。
- 两人并行：M4（连续体）与 M5（前端）可并行（接口在 M3 末冻结后）→ 省约 2–3 周。
- 成本项：无商业依赖（`faer`/`nalgebra`/`wasm-bindgen`/`three`/`vite` 全开源 MIT/Apache）。
- 相比 v0.1（25.5 周）：**−2.5 周**（砍掉 Python 兼容层）。

---

## 8. 第一周 checklist（立刻可做）

1. **装工具链**（本机现状：只有 node 22 / npm 10 / python 3.13；无 rustc/cargo/wasm-pack）：
   - rustup → `rustup target add wasm32-unknown-unknown`；`cargo install wasm-pack`；`npm i -g pnpm`
   - oracle 环境：`python3 -m venv oracle/.venv && oracle/.venv/bin/pip install openseespy`（dev-only）
   - ⚠ 本机 `pip` 指向 python 3.7（`python3` 才是 3.13）→ 一律 `python3 -m pip`。
2. `cargo new feajs --lib` 起 workspace；建 11 个 crate 空壳 + `packages/fea.js`（`"name": "fea.js"`）。
3. 写 `.github/workflows/ci.yml`（fmt / clippy / test / wasm-pack build / wasm-pack test --node / cargo-deny）。
4. 写 `docs/CONTRIBUTING.md` 的 clean-room 五条（§9）。
5. 把 `04-feajs-JS-API设计.md` 的示例落成 `examples/example1_1.js`（先当“验收样例”写）。
6. 写 `oracle/cases/example1_1.py` + `oracle/gen.py` → 第一份 golden。
7. 实现 `feajs-core` 的 `Tag`/`FeaError`，`feajs-wasm` 的 `version()`，`packages/fea.js` 的 `import { version }`，Vite 页面显示它。
8. ADR：`0001-ownership-arena.md`、`0002-numerics-faer.md`、`0003-js-class-api.md`。

---

## 9. Clean-room 与许可证（必须先读）

见分析文档 §9（含官方文档的 “free to use internally / not free to sell” 口径）。**商用路线 = 只能走 clean-room 独立实现这条路** —— 不要碰 OpenSees 源码（或它的派生），否则就要向 UC OTL 买商业许可。落到本计划的硬性规则（写进 `CONTRIBUTING.md`）：

1. **不复制、不逐行翻译** OpenSees 的 C++ 源码；只参考公开文档、论文、教科书公式。
2. 每个材料/单元的实现文件头注明**公式出处**（论文/规范/书），不引用 OpenSees 的 `.cpp`。
3. 上游 `tests/` / `EXAMPLES/` 仅作本机行为对照，不随仓库/产物分发；对外测试全部自写。
4. 对外名称：**fea.js**（crates 前缀 `feajs-`）；README 写 "not affiliated with UC Berkeley / PEER / the OpenSees project"。
5. 代码许可：**MIT OR Apache-2.0**（每个源文件 `// SPDX-License-Identifier: MIT OR Apache-2.0`）。
6. 如要商用：上线前找律师 review（见 03 文档 §4）。

---

## 附录 A · 功能覆盖清单（原 235 条 OpenSeesPy 命令 —— **只作功能核对，不是 API**）

> v0.2 起**不再做命令兼容层**；此表只用来核对「功能有没有漏」。OpenSeesPy 的名字 → fea.js 的类名见 `04-feajs-JS-API设计.md` 的对照表。

**P0 — M1 要有的功能（30）**
`uniaxialMaterial, wipe, model, node, fix, element, timeSeries, pattern, load, system, numberer, constraints, integrator, algorithm, analysis, analyze, test, reactions, nodeReaction, wipeAnalysis, getTime, getLoadFactor, printModel, testNorm, testNorms, testIter, nodeDisp, totalCPU, systemSize, version`

**P1 — M2 要有的功能（42）**
`section, fiber, patch, layer, geomTransf, beamIntegration, loadConst, eleLoad, rayleigh, setTime, mass, eleResponse, reset, initialize, printA, eleForce, nodeVel, nodeAccel, nodeCoord, getNDM, getNDF, eleNodes, eleType, nodeDOFs, nodeMass, getEleTags, getNodeTags, sectionForce, sectionDeformation, sectionStiffness, sectionFlexibility, sectionLocation, sectionWeight, sectionTag, sectionResponseType, sectionDisplacement, basicDeformation, basicForce, solveCPU, accelCPU, numFact, numIter`

**P2 — M3/M4/杂项（55）**
`eigen, modalProperties, remove, equalDOF, equationConstraint, nodeEigenvector, sp, fixX, fixY, fixZ, printB, printX, recorder, database, save, restore, eleDynamicalForce, nodeUnbalance, setNodeDisp, setNodeVel, setNodeAccel, nodeResponse, getPatterns, getFixedNodes, getFixedDOFs, getConstrainedNodes, getConstrainedDOFs, getRetainedNodes, getRetainedDOFs, updateElementDomain, classType, nodePressure, nodeBounds, start, stop, modalDamping, modalDampingQ, setElementRayleighDampingFactors, region, setPrecision, domainChange, record, defaultUnits, getCrdTransfTags, getParamTags, getParamValue, rigidLink, rigidDiaphragm, setElementRayleighFactors, parameter, getPID, getNP, barrier, getNumElements, getEleClassTags`

**P3 — 后置 / 不做（108）**
`testUniaxialMaterial, setStrain, setTrialStrain, commitState, getStrain, getStress, getTangent, getDampTangent, damping, responseSpectrumAnalysis, nDMaterial, block2D, block3D, setCreep, build, printGID, setNodeTemperature, getNodeTemperature, setNodeCoord, setNodePressure, searchPeerNGA, metaData, stripXML, convertBinaryToText, convertTextToBinary, cbdiDisplacement, basicStiffness, InitialStateAnalysis, pyversion, setMaxOpenFiles, limitCurve, imposedMotion, imposedSupportMotion, groundMotion, equalDOF_Mixed, ShallowFoundationGen, mesh, remesh, addToParameter, updateParameter, setParameter, send, recv, Bcast, frictionModel, computeGradients, sensitivityAlgorithm, sensNodeDisp, sensNodeVel, sensNodeAccel, sensLambda, sensSectionForce, sensNodePressure, getEleLoadClassTags, getEleLoadTags, getEleLoadData, getNodeLoadTags, getNodeLoadData, randomVariable, filter, modulatingFunction, spectrum, getRVTags, getRVParamTag, getRVValue, getMean, getStdv, getPDF, getCDF, getInverseCDF, correlate, performanceFunction, gradPerformanceFunction, transformUtoX, wipeReliability, updateMaterialStage, sdfResponse, probabilityTransformation, startPoint, randomNumberGenerator, reliabilityConvergenceCheck, searchDirection, meritFunctionCheck, stepSizeRule, rootFinding, functionEvaluator, gradientEvaluator, getNumThreads, setNumThreads, logFile, setStartNodeTag, hystereticBackbone, stiffnessDegradation, strengthDegradation, strengthControl, unloadingRule, partition, pressureConstraint, domainCommitTag, runFOSMAnalysis, findDesignPoint, findCurvatures, runFORMAnalysis, runSORMAnalysis, getLSFTags, runImportanceSamplingAnalysis, IGA, NDTest`

---

## 附录 B · 内置库路线（按真实脚本的「使用频次」定优先级）

> 方法：扫描 `EXAMPLES/` 全部 **183 个 `.tcl`/`.py` 脚本** + `tests/` 19 个 `.py`（共 **210 个脚本**），正则提取类型名，统计**「出现该类型名的脚本数」**。
> 选型规则：**脚本数 ≥5 ⇒ 必做；1–4 ⇒ 后备；0 ⇒ 不做，交给插件**。数字为实测。

### B.1 单元（`element`，29 个不同名字）

| 类型（脚本数） | 归属 |
|---|---|
| `truss`/`Truss` 27+6=**33** · `elasticBeamColumn` **22** · `nonlinearBeamColumn` **12** · `zeroLength` **11** · `forceBeamColumn` **6** · `dispBeamColumn` **5** | **Tier 1 → M1/M2（必做）** |
| `stdBrick`/`Brick8N`/`Brick20N` **8** · `quad`/`quad8n`/`quad9n` **5** · `tri31` **2** · `zeroLengthSection` 2 · `ShellMITC4` 1 · `twoNodeLink` 1 | **Tier 2 → M4** |
| `TripleFrictionPendulumX` 2 · `zeroLengthImpact3D` · `corotTruss` · `CoupledZeroLength` · `fTruss` · `bbarBrick` · `quad3d` · `RockingBC` · `forceBeamColumnCBDI` · `SSPquadUP` · `Truss2` · `tri6n` | Tier 3 → M7 / 插件 |

> 老名字对照：`nonlinearBeamColumn` 是 `forceBeamColumn` 的旧称；`quad` = `FourNodeQuad`；`quad8n`/`quad9n` = 8/9 节点四边形（M7）；brick 有 `stdBrick`/`Brick8N`/`Brick20N` 多名。

### B.2 单轴材料（`uniaxialMaterial`，22 个不同名字）

| 类型（脚本数） | 归属 |
|---|---|
| `Elastic` **36** · `Steel01` **30** · `Concrete01` **22** · `ElasticPP` **5** · `Concrete02` **3** · `Steel02` 1 | **Tier 1 → M1/M2（必做）** |
| `Hardening` 4（老 Fedeas 名） · `Hysteretic` · `HystereticSM` · `HystereticPoly` · `SteelDRCV` · `SteelDRC` · `ConcretewBeta` · `Concrete02IS` · `BWBN` · `BoucWenInfill` · `SteelBRB` · `ElasticBilin` · `PySimple1` · `TzSimple1` | Tier 3 → M7 / 插件 |

### B.3 其它（高频取值 · 脚本数）

| 类别 | 高频取值（脚本数） |
|---|---|
| `analysis` | Static **108** ・ Transient **40** |
| `integrator` | LoadControl **84** ・ Newmark **37** ・ DisplacementControl **20** ・ HSConstraint 2 ・ ExplicitDifference / CentralDifference / EQPath 各 1 |
| `algorithm` | Newton **77** ・ Linear **28** ・ ModifiedNewton **15** ・ NewtonLineSearch 6 ・ KrylovNewton 4 |
| `system` | BandGeneral **42** ・ ProfileSPD **18** ・ BandSPD **15** ・ SparseGeneral **13** ・ UmfPack **10** ・ Mumps 6 ・ FullGeneral **5** ・ SuperLU / Diagonal / PythonSparse / SparseSPD / BandGen 各 1 |
| `test` | NormDispIncr **51** ・ NormUnbalance **26** ・ EnergyIncr **22** ・ RelativeNormUnbalance 1 |
| `numberer` | RCM **71** ・ Plain **40** ・ ParallelPlain 2 |
| `constraints` | Plain **83** ・ Transformation **28** ・ Penalty 3 |
| `geomTransf` | Linear **35** ・ PDelta 6 ・ Corotational **4** |
| `beamIntegration` | Lobatto **10**（唯一出现） |
| `section` | Fiber **21** ・ Elastic **11** ・ ElasticMembranePlateSection **6** ・ Aggregator 3 ・ WFSection2d 2 ・ LayeredShell 1 |
| `nDMaterial` | ElasticIsotropic **23** ・ Template3Dep 15（多屈服面，**不做**） ・ PlateFiber 2 ・ 其余各 1 |

### B.4 从频次读出的 7 条修正

1. `ProfileSPD`（18）比预想重要 → M2 必须做 skyline 求解器 ✓。
2. `RCM` numberer 用得比 `Plain` 还多（71 vs 40）→ M2 做 RCM 是对的 ✓。
3. `NormDispIncr` 是最常用的收敛判据（51）→ M2 必做 ✓。
4. `NewtonLineSearch`（6）与 `KrylovNewton`（4）有真实需求 → 留在 M7 合理。
5. `Corotational` 几何变换（4）→ 记为 M7（M2 只做 Linear/PDelta）。
6. `nonlinearBeamColumn`（12）= 旧的 `forceBeamColumn`。
7. `Hysteretic`（1）与 `Steel02`（1）频次低 → 可做但不作硬 gate；`Template3Dep`（15）虽高频但属高级多屈服面 → 不做。

---

## 附录 C · 参考资料

- OpenSees 文档：<https://OpenSees.github.io/OpenSeesDocumentation>（命令参考、理论手册）
- OpenSeesPy 文档：<https://openseespydoc.readthedocs.io>（只作功能对照）
- 源码仓库（只读参考，不抄）：<https://github.com/OpenSees/OpenSees>（tag `v3.8.0`）
- 关键源文件（读语义，不抄实现）：`SRC/analysis/analysis/StaticAnalysis.cpp`、`SRC/analysis/algorithm/equiSolnAlgo/NewtonRaphson.cpp`、`SRC/analysis/integrator/LoadControl.cpp`、`SRC/element/Element.h`、`SRC/material/uniaxial/UniaxialMaterial.h`、`SRC/interpreter/PythonWrapper.cpp`
- 数值库：`faer`（<https://github.com/sarahquart/faer-rs>）、`nalgebra`、`wasm-bindgen`、`wasm-pack`、`vitest`、`three.js`
- 前例：OpenSeesRT（C++ 重打包，非 Rust）、stabileo（Rust/WASM 框架 FEA，AGPL）→ 参考 WASM 架构，**不抄代码**
