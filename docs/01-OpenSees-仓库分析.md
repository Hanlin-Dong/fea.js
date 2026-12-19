# OpenSees 仓库分析

> 对象：`OpenSees/OpenSees`（default branch `master`，最新 tag `v3.8.0`，最近一次 push 2026-12-18）
> 方法：GitHub REST API 递归文件树（6,841 个条目，非截断全量）+ 拉取 `SRC/`、`tests/`、`EXAMPLES/` 关键源文件与全部 19 个 pytest 文件
> 目的：为《OpenSeesRust 开发计划》提供事实依据。所有数字均由脚本统计得出，非估计。

---

## 0. 结论速览

1. **体量**：6,385 个文件 / 162 MB 工作树（git 仓库 96 MB）；核心框架 `SRC/` 占 4,139 文件、44.9 MB，其中 C++ 源文件 1,699 个、头文件 1,619 个，**实测代码量 1,358,914 行**（≈136 万行，`.cpp` 114 万行）。
2. **一个“框架”，不是一个“程序”**：OpenSees 是面向对象有限元框架（TaggedObject → Domain → Element/Material → Analysis 算法族 → LinearSOE/Solver），共有 **318 个 Element 类、80 个单轴材料类、177 个截面相关文件、62 个 Integrator、21 个 SolutionAlgorithm、12 个 ConvergenceTest、14 族 LinearSOE/Solver**。没有人能“全部重写”，必须做减法。
3. **对外命令面**：OpenSeesPy 暴露 **235 个命令**（`PythonWrapper.cpp` 的 `addCommand` 表），另有历史悠久的 Tcl 命令层（`SRC/tcl/commands.cpp`，320 KB 单文件）。两套解释器最终都落在同一组 `OPS_*` 命令函数上。
4. **测试资产**：`tests/` 下 19 个 pytest 文件、73 个 `def test_*`（另有 parametrize 展开）。**它们不是入门阶梯**：4 个文件（26 个测试函数）依赖 `_RELIABILITY`（DDM 灵敏度）子系统，其余多为“某个 Rust/C++ 修复的回归测试”（NaN 守卫、双重计数、save/restore、二元 recorder 格式……）。最小、最适合当作“第一块试金石”的是 `test_bandgen_solver.py`（只用到 truss + Elastic + Static + Linear + LoadControl + BandGeneral）。
5. **`EXAMPLES/ExamplePython/Example1.1 → 8.1` 是天然的课程阶梯**：弹性桁架 → 弯矩曲率（纤维截面）→ 平面框架 → 多层框架 → 三维框架 → 2D 实体 → 壳 → 3D 砖块。适合作为每个里程碑的端到端验收样例。
6. **许可证不是开源许可证**：UC Regents 非商业许可（教育/研究/非营利可用；商业分发需授权）。**不能把 C++ 源码逐行翻译成 Rust**，只能做 clean-room 重写（按公开文档/论文公式/命令规范独立实现），并且“OpenSeesRust”这个名字本身带 OpenSees 商标风险，需要单独评估（见 §9）。
7. **第三方数值库是 C/Fortran 的**（UMFPACK、SuperLU、ARPACK、LAPACK/BLAS、METIS、CSparse、ITPACK、AMGCL、Tetgen、Triangle、MUMPS），Rust 化时要逐个找纯 Rust 替代（faer / nalgebra / sprs…，见 §5），否则 WASM 化会被 C/Fortran 依赖卡死。
8. **架构上最该照着抄的是“分析主循环”**（`StaticAnalysis::analyze` → `Integrator::newStep` → `SolutionAlgorithm::solveCurrentStep` → `formUnbalance / formTangent / SOE.solve / update / ConvergenceTest` → `commit`），其余（单元、材料）是插在这个骨架上的可插拔件 —— 这正是 Rust 重写时要先立的“骨架”。

---

## 1. 仓库总览

| 项目 | 值 |
|---|---|
| 仓库 | `OpenSees/OpenSees`（GitHub），默认分支 `master` |
| 最新 release tag | `v3.8.0` |
| git 仓库大小 | 96 MB（GitHub 计量） |
| 工作树 | 6,385 文件 + 456 目录 = **162.5 MB** |
| 主语言 | C++（CMake，`CMAKE_CXX_STANDARD 17`）+ Fortran 77 + C |
| 构建系统 | CMake ≥ 3.16（根 `CMakeLists.txt` 33 KB）；另有 `Win32/ Win64/ vcxproj`、`MAKES/` 等历史产物 |
| 构建目标 | `OpenSees`（Tcl 可执行）、`OpenSeesPy`（Python ≥ 3.11，abi3 稳定 ABI）、`OpenSeesSP`、`OpenSeesMP`（并行） |
| 外部依赖（Python） | `Python 3.11+`、`numpy`（Python 包装层可选）|
| 许可证 | UC Regents 许可（非商业，详见 §9） |
| 星标/派生 | 877 ★ / 863 fork（2026-12-18） |

### 1.1 顶层目录

| 目录 | 文件数 | 大小 | 内容 |
|---|---:|---:|---|
| `SRC/` | 4,139 | 44.9 MB | **框架源码**（下文展开） |
| `OTHER/` | 981 | 13.8 MB | 第三方 C/Fortran 数值库（UMFPACK 195、LAPACK 169、AMGCL 109、ARPACK 91、SuperLU 5.1.1 67、SuperLU_DIST 66、METIS 61、CSPARSE 56、Tetgen 37、BLAS 35、AMD 24、CBLAS 22、ITPACK 13、eigenAPI 13、Triangle 8、MUMPS 6 …） |
| `EXAMPLES/` | 373 | 14.3 MB | 示例：`ExamplePython/`（1.1–8.1 等 25 个 .py）、`ExampleScripts/`（73 个 .tcl）、`verification/`、`Reliability/`、`MaterialModels/`、`ExamplesForTesting/` … |
| `Workshops/` | 313 | 51.4 MB | 教学/工作坊材料（174 个 `.at2` 地震波占大头） |
| `DEVELOPER/` | 233 | 1.3 MB | 一份给开发者阅读的框架核心副本（`core/Domain.cpp` 92 KB、`core/Node.cpp` 60 KB …） |
| `Win32/`、`Win64/` | 227 | 35.6 MB | 预编译 `.lib`（共 42 个，31.7 MB）与 Visual Studio 工程 |
| `MAKES/`、`cmake/` | 64 | 0.6 MB | 各平台 Makefile 片段、CMake 模块 |
| `tests/` | 29 | 0.1 MB | pytest 测试（19 个 `.py`）+ 若干 probe 脚本（§7） |
| `SCRIPTS/`、`docker/`、`.github/`、根文件 | 26 | 0.3 MB | `toOpenSeesPy.py` 转写脚本、Docker、CI（CMake build matrix）、CONTRIBUTING 等 |

### 1.2 文件类型

| 扩展名 | 数量 | 备注 |
|---|---:|---|
| `.h` / `.cpp` | 1,873 / 1,806 | 主体（`SRC/` 内 1,619 / 1,699） |
| `.c` / `.f` | 370 / 342 | `OTHER/` 的数值库 |
| `.tcl` / `.at2` | 277 / 238 | 示例脚本 / 地震波（56 MB，占工作树 1/3） |
| `.tex` | 189 | `SRC/doc/` 的老手册（188 个 `.tex`） |
| `.py` | 57 | 测试 19 + 示例 25 + 工具 |
| `.txt` / `.ops` / `.dat` | 277 / 45 / 20 | 数据与“ops”脚本 |

---

## 2. `SRC/` 的结构（42 个一级子目录）

| 模块 | 文件 | 大小 | 职责 / 主要内容 |
|---|---:|---:|---|
| `material/` | 1,149 | 14.3 MB | 本构：`uniaxial/`（543，80 个顶层材料类 + backbone/strength/unloading 等子族）、`nD/`（362，多轴材料，11 组）、`section/`（177，纤维截面/弹性截面/板壳截面）、`yieldSurface/`（61） |
| `element/` | 776 | 13.6 MB | 46 个组、318 个顶层 `.cpp`：`truss`、`elasticBeamColumn`、`dispBeamColumn`、`forceBeamColumn`、`zeroLength`、`twoNodeLink`、`fourNodeQuad`、`tri31`、`SSP*`、`brick`、`shell`、`joint`、`frictionBearing`、`elastomericBearing`、`mvlem`、`PFEMElement`、`IGA`、`absorbentBoundaries`、`PML` … |
| `analysis/` | 347 | 2.4 MB | 分析编排：`analysis/`（StaticAnalysis、TransientAnalysis、VariableTimeStepDirectIntegrationAnalysis、EigenAnalysis…）、`integrator/`（62）、`algorithm/`（33）、`fe_ele/`（30，含 Transformation/Penalty/Lagrange 的 FE_Element）、`dof_grp/`、`handler/`（约束处理器）、`numberer/`、`model/`（AnalysisModel）、`domainDecomp*` |
| `domain/` | 295 | 1.9 MB | `domain/`（Domain）、`node/`、`load/`、`pattern/`、`constraints/`（SP/MP/ImposedMotion）、`component/`（Parameter 体系）、`region/`、`IGA/` |
| `reliability/` | 348 | 1.9 MB | 可靠度：FORM/SORM、随机变量、**灵敏度（DDM）**、函数求值器 → **不移植** |
| `system_of_eqn/` | 310 | 1.7 MB | `linearSOE/`（256：bandGEN、bandSPD、profileSPD、fullGEN、sparseGEN、superlu、umfpack、csparse、mumps、petsc、itpack、diagonal、cg…）、`eigenSOE/`（44：Arpack/SymBand/FullGen…） |
| `runtime/` | 149 | 1.6 MB | **新的统一命令层**：`runtime/commands/{modeling,analysis,domain,utilities}/`（104 个 .cpp）、`runtime/runtime/` |
| `recorder/` | 72 | 1.1 MB | Recorder 与 Response 体系（Node/Element/Envelope/Drift…） |
| `interpreter/` | 43 | 1.0 MB | **PythonWrapper.cpp（79 KB，235 条命令）**、TclWrapper.cpp（60 KB）、OpenSeesCommands.cpp（105 KB，公用命令实现）、PythonModule/PythonModelBuilder/PythonAnalysisBuilder、TclInterpreter |
| `doc/` | 79 | 0.96 MB | 旧手册 .tex + 图 |
| `tcl/` | 35 | 0.81 MB | Tcl/Tk 外壳：`commands.cpp`（320 KB）、`tclMain.cpp`、`TclFeViewer.cpp` … |
| `coordTransformation/` | 55 | 0.71 MB | 几何变换：Linear / PDelta / Corot（2d/3d，含 warping） |
| `actor/` | 76 | 0.47 MB | 并行/远程 actor 框架（Channel、MachineBroker、Shadow）→ 不移植 |
| `matrix/` | 32 | 0.45 MB | `ID`、`Vector`、`Matrix`（自研稠密矩阵，`Matrix.cpp` 46 KB） |
| `renderer/` | 48 | 0.28 MB | 旧版 OpenGL 显示（Tk 用）→ 不移植 |
| `modelbuilder/` | 29 | 0.28 MB | `ModelBuilder` 抽象 + `tcl/TclModelBuilder`（老命令层） |
| `handler/` | 43 | 0.24 MB | 输出流：`OPS_Stream`、`FileStream`、`DataFileStream`（文本/二进制）、`XmlFileStream`、`StandardStream` |
| `graph/` | 50 | 0.20 MB | 图与编号：`numberer/{Plain,RCM(MyRCM),AMD,Metis}`、`partitioner` |
| `database/` | 23 | 0.18 MB | MySQL/文件数据库输出 → 不移植 |
| `convergenceTest/` | 31 | 0.16 MB | 12 个收敛判据 |
| `optimization/` | 32 | 0.15 MB | SNOPT 优化 → 不移植 |
| `api/` | 9 | 0.10 MB | `elementAPI.h/.cpp`（Tcl 老元素 API）、`packages` |
| `damping/` | 13 | 0.09 MB | `UniformDamping`、`SecStifDamping`、`URDDamping` |
| `damage/` | 17 | 0.09 MB | 损伤指数模型 |
| `tagged/`、`utility/`、`classTags.h` | 22 / 16 / 1 | — | TaggedObject、工具、**`classTags.h`（1,133 个 `#define`，运行时类编号）** |
| `java/` | 16 | 0.05 MB | 旧的 Java 绑定 |
| `unittest/` | 4 | 0.01 MB | 极简 C++ unittest 骨架（`unittest.cpp` 1.8 KB）+ `test_recorder.py` |

### 2.1 数量一览（“为什么必须做减法”）

| 类别 | 规模（顶层 `.cpp` 计） | 代表 |
|---|---:|---|
| Element | **318**（46 个组） | Truss、ElasticBeam2d/3d、DispBeamColumn2d/3d、ForceBeamColumn2d/3d、ZeroLength、TwoNodeLink、FourNodeQuad、Tri31、SSPquad、SSPbrick、Brick、ShellMITC4、Joint2D/3D、ElastomericBearing*、TripleFrictionPendulum、MVLEM … |
| UniaxialMaterial | **80**（+ 8 个子族目录） | Elastic、ElasticPP、Steel01、Steel02、Concrete01/02/04/06/07、Hysteretic、Pinching4、BoucWen、ReinforcingSteel、ViscousDamper … |
| NDMaterial | 362 文件 / 11 组 | ElasticIsotropic、J2Plasticity、PressureIndependentMultiYield、ASDPlasticMaterial3D … |
| Section | 177 文件 | ElasticSection、FiberSection2d/3d、ElasticMembranePlateSection、LayeredShell … |
| Integrator | **62** | LoadControl、DisplacementControl、ArcLength、Newmark、HHT、TRBDF2、GeneralizedAlpha、ExplicitDifference、CentralDifference、WilsonTheta … |
| SolutionAlgorithm | **21**（+ LineSearch/Accelerator 子族） | NewtonRaphson、ModifiedNewton、Linear、KrylovNewton、BFGS、Broyden、NewtonLineSearch、ExpressNewton … |
| ConvergenceTest | **12** | NormUnbalance、NormDispIncr、EnergyIncr、FixedNumIter、Relative*、NormDispAndUnbalance … |
| LinearSOE / Solver | ~115 `.cpp`，14 族（`bandGEN, bandSPD, profileSPD, fullGEN, sparseGEN, sparseSYM, sparsePython, umfGEN, diagonal, cg, itpack, mumps, petsc, pardiso`） | BandGeneral、BandSPD、ProfileSPD、FullGeneral、SparseGeneral(SuperLU)、UmfPack(umfGEN)、SparseSYM(CSparse)、Mumps、Petsc、Itpack、Diagonal、CG … |
| CrdTransf | 11 | LinearCrdTransf2d/3d、PDeltaCrdTransf2d/3d、CorotCrdTransf2d/3d（+warping） |
| BeamIntegration | ~24 | Lobatto、Legendre、Radau、NewtonCotes、Simpson、HingeRadau、HingeMidpoint、UserDefined … |
| Recorder | 72 文件 | ElementRecorder、NodeRecorder、EnvelopeRecorder、DriftRecorder … |

### 2.2 代码量（对 `v3.8.0` tarball 的 `wc -l` 实测）

> 说明：`v3.8.0` 的 tarball 受 `.gitattributes` 的 `export-ignore` 影响会略去少量文件（解包 6,319 个文件 vs git 树 6,385 个）；下表是解包后 `SRC/` 的实测。

| 项 | 值 |
|---|---:|
| `SRC/` 代码文件 | **3,361**（`.cpp` 1,691 · `.h` 1,609 · `.c` 23 · `.f/.f90` 32 · `.hpp` 6） |
| `SRC/` 代码行 | **1,358,914 行**（`.cpp` 1,143,807 + `.h` 188,640 + 其余 `.c/.f`） |
| 子目录数 | 252 |

| 模块 | 文件 | LOC | | 模块 | 文件 | LOC |
|---|---:|---:|---|---|---:|---:|
| `element` | 652 | 441,830 | | `tcl` | 31 | 25,433 |
| `material` | 1,029 | 433,058 | | `coordTransformation` | 31 | 17,713 |
| `analysis` | 269 | 67,780 | | `actor` | 50 | 14,128 |
| `reliability` | 288 | 57,533 | | `matrix` | 23 | 12,848 |
| `domain` | 237 | 56,285 | | `renderer` | 43 | 9,507 |
| `system_of_eqn` | 243 | 52,758 | | `handler` | 38 | 9,194 |
| `runtime` | 133 | 51,675 | | `modelbuilder` | 21 | 8,194 |
| `recorder` | 63 | 34,014 | | `database` / `graph` / `optimization` | 18 / 32 / 26 | 5,333 / 5,275 / 4,571 |
| `interpreter` | 39 | 32,725 | | `convergenceTest` / `damping` / `damage` | 24 / 11 / 15 | 4,400 / 2,872 / 2,840 |

**单文件最大**：`tcl/commands.cpp` **10,819 行** · `reliability/tcl/TclReliabilityBuilder.cpp` 8,031 · `recorder/MPCORecorder.cpp` 6,896 · `matrix/routines/invGL6.c` 5,456 · `material/nD/UWmaterials/ManzariDafalias.cpp` 5,175 · `element/RockingBC/RockingBC.cpp` 5,173。

**命名统计**（复杂度税）：文件名含 `Sensitivity` 的 28 个、含 `Thermal` 的 70 个、含 `Parallel|MPI` 的 41 个 → 全部是「不移植」的。

**换算**：v0.1 的 Rust 估算 3.5–4 万行（含测试）≈ 上游 `SRC/` 的 **3%**，但已覆盖 `EXAMPLES` 里 90%+ 的常用模型（见《开发计划》附录 B 的频次表）。


---

## 3. 核心抽象（对象模型）

```
┌───────────────────────────── Domain（tag → 对象） ─────────────────────────────┐
│  Node(tag, coords, ndf, disp/vel/accel, unbalancedLoad, mass, ...)             │
│  Element*(tag)  ──持有/引用──▶ Node*（节点 tag）、Material*/Section*/CrdTransf*  │
│  SP_Constraint / MP_Constraint / ImposedMotionSP                               │
│  LoadPattern*(tag) ──▶ TimeSeries* + NodalLoad* + ElementalLoad*               │
│  Parameter*(tag)（灵敏度用）                                                    │
│  DomainComponent ─▶ TaggedObject（tag, classTag）                              │
└────────────────────────────────────────────────────────────────────────────────┘
```

关键虚接口（摘自 `SRC/element/Element.h`、`SRC/material/uniaxial/UniaxialMaterial.h`，是 Rust trait 的蓝本）：

**`Element`（约 25 个虚函数）**
`getNumExternalNodes`, `getExternalNodes`, `getNodePtrs`, `getNumDOF`, `commitState`, `revertToLastCommit`, `revertToStart`, `update`, `getTangentStiff`, `getInitialStiff`, `getDamp`, `getMass`, `getGeometricTangentStiff`, `zeroLoad`, `addLoad(ElementalLoad*, factor)`, `addInertiaLoadToUnbalance(accel)`, `setRayleighDampingFactors`, `getResistingForce`, `getResistingForceIncInertia`, `setResponse`, `getResponse`, `addResistingForceToNodalReaction` …（另有 `*Sensitivity` 一整族，属 **DDM 子系统，不建议移植**）

**`UniaxialMaterial`（核心 11 个）**
`setTrialStrain(strain, rate)`, `getStrain`, `getStrainRate`, `getStress`, `getTangent`, `getInitialTangent`, `getDampTangent`, `getRho`, `commitState`, `revertToLastCommit`, `revertToStart`, `getCopy`（深拷贝）, `setResponse/getResponse` …
> 这一组接口就是插件 ABI 的第一优先目标（一维材料只需要 `f64 in → f64` 的数学 + 一个克隆）。

**`SectionForceDeformation` / `NDMaterial` / `CrdTransf` / `TimeSeries`** 同理。

### 3.1 一次静力分析的完整调用链（按源码转写）

```
StaticAnalysis::analyze(numSteps):
  for i in 0..numSteps:
    1. analysisModel->analysisStep()
    2. if domain->hasDomainChanged() != domainStamp:  domainChanged()
         → 重建 FE_Element、DOF_Group、编号、SOE 稀疏结构
    3. integrator->newStep()            // LoadControl: loadFactor += dLambda; domain->applyLoad(time, factor)
    4. algorithm->solveCurrentStep()     // NewtonRaphson:
         integrator->formUnbalance()     // R = F_ext − F_int（含 inertia / damping 时由 Element 提供）
         test->start()
         repeat:
             integrator->formTangent()   // 装配 K 到 SOE（Element::getTangentStiff → FE_Element::addTangent）
             SOE->solve()                // 线性求解，得到增量 u
             integrator->update(u)       // 更新节点 trial 位移 → domain->update → Element::update
             test->check()               // ||R||、||Δu||、能量…… 判收敛
         until converged or maxIter
    5. integrator->commit()              // domain->commitState() → 每个对象 commitState()
  on failure: domain->revertToLastCommit(); integrator->revertToLastStep(); 返回非 0
```

**三态状态机**：每个对象都有 *trial / lastCommit / start* 三份状态，对应 `commitState()` / `revertToLastCommit()` / `revertToStart()`。这是 OpenSees 能做“试探-回退”迭代的基础，Rust 里最自然的做法是 `#[derive(Clone)] struct State` 存两份（trial 在 `self`，committed 在 `self.committed`）。

### 3.2 约束处理（最“绕”的一块）

`ConstraintHandler`：`Plain`（只做同号消元，够用于 `fix`）、`Transformation`（变换矩阵，MP 约束必需）、`Penalty`、`Lagrange`、`Auto`。配合 `FE_Element` 子类（`TransformationFE`、`PenaltySP_FE`、`LagrangeMP_FE`…）与 `DOF_Group` 完成“固定自由度”到“方程未知量”的映射。**Rust 版建议：M1 只做 Plain；M2 做 Transformation；Penalty/Lagrange 后置**。

### 3.3 线性方程组层

`LinearSOE`（存 A、x、b；`addA/addB/setA/setB/getB`）+ `LinearSOESolver`（`solve()`、`setSize()`）。`system(...)` 命令按字符串选 SOE 家族 → 这是 Rust 里可以用 enum + 工厂 一次性替换掉的层（见《开发计划》§3.6）。

---

## 4. 解释器 / 命令层

| 入口 | 文件 | 说明 |
|---|---|---|
| Tcl | `SRC/tcl/commands.cpp`（320 KB）、`SRC/interpreter/TclWrapper.cpp` | 老接口：`OpenSees` 可执行文件 `source xxx.tcl` |
| Python | `SRC/interpreter/PythonWrapper.cpp`（79 KB）| **235 个 `addCommand("name", &Py_ops_Name)`** → 模块 `opensees`（pip 包名 `openseespy.opensees`） |
| 公用实现 | `SRC/interpreter/OpenSeesCommands.cpp`（105 KB）、`runtime/commands/**` | 新近重构后的 `OPS_*` 命令实现，Tcl / Python 共用 |
| Python 胶水 | `PythonModelBuilder.cpp` (33 KB)、`PythonAnalysisBuilder.cpp` (36 KB)、`PythonModule.cpp`、`PythonStream.cpp` | 建模/分析的 Python 侧 builder |

### 4.1 命令接口的约定（必须在 Rust 里 1:1 复刻的“方言”）

- 调用语法：`ops.<命令名>(*args)`，**参数是“字符串 flag + 数值/字符串混排”的变参**：
  `ops.model("basic", "-ndm", 2, "-ndf", 3)`；`ops.element("elasticBeamColumn", 1, 1, 2, 0.01, 2.0e11, 1.0e-4, 1)`；`ops.uniaxialMaterial("HystereticSM", 1, "-posEnv", ...)`。
- tag 是“主键”，**全局单一 Domain**（`ops.wipe()` 清空；`ops.wipeAnalysis()` 只清分析）。
- **错误语义**：参数错 → 抛 `opensees.OpenSeesError`（Python 异常）；`analyze()` → 返回 `int`（0 成功；负数失败，OpenSees 用 −1/−2/−3 区分阶段）。
- 返回值形如：`nodeDisp` → `list[float]`；`eleResponse` → `list[float]`；`printA("-sparse", 1, "-ret")` → `dict{"values": [...], "rowIndices": [...], "colIndices": [...]}`（`tests/test_printA_binary.py` 的断言）；`printA("-ret")` → 稠密矩阵按列存的一维列表。
- 二进制输出格式（`printA -binary`、binary recorder）：`int64 header(rows, cols, nnz, baseIndex)` + `int32 rows[nnz]` + `int32 cols[nnz]` + `f64 values[nnz]`（机器字节序）。
- **命名细节**：命令名是驼峰（`nodeDisp`、`eleResponse`、`eleForce`、`nDMaterial`）；类型名字符串大小写**有时**不敏感（parser 里常见 `strcasecmp`/别名，如 `Truss`/`truss`、`SparseGeneral`/`SparseGEN`）。

### 4.2 235 个命令（按“实现优先级”归类，详见《开发计划》附录 A）

| 优先级 | 数量 | 例子 |
|---|---:|---|
| P0 — 静态线弹性最小闭环 | 30 | `wipe model node fix uniaxialMaterial element timeSeries pattern load system numberer constraints integrator algorithm analysis analyze test nodeDisp reactions nodeReaction getTime getLoadFactor wipeAnalysis printModel …` |
| P1 — 梁/纤维/查询 | 42 | `section fiber patch layer geomTransf beamIntegration eleLoad loadConst rayleigh mass eleResponse eleForce nodeVel nodeAccel printA …` |
| P2 — 时程/分区/杂项 | 55 | `recorder eigen modalProperties equalDOF sp rigidLink save restore parameter updateParameter damping groundMotion imposedMotion …` |
| P3 — 后置/不移植 | 108 | 灵敏度 `sens*`、可靠度 `randomVariable/FOSM/FORM/SORM`、`partition`、`IGA`、`NDTest` … |

---

## 5. 数值库依赖（`OTHER/`）与 Rust 替代

| OpenSees 用到的库 | 用在哪 | Rust 替代（纯 Rust，可 WASM） | 阶段 |
|---|---|---|---|
| `LAPACK` / `BLAS` / `CBLAS` | BandGen/BandSPD/FullGen 的 LU/Cholesky；LAPACK 稠密 | `faer`（稠密 LU/Cholesky/QR，纯 Rust，SIMD）；小矩阵自写 | M1 |
| 自研 `ProfileSPD`（天际线） | 对称带状剖面 | 自写 skyline Cholesky | M2 |
| `SuperLU`（SparseGeneral）、`UMFPACK`（UmfPack） | 通用稀疏 LU | `faer::sparse::linalg::lu`（纯 Rust）；也可 `sprs` + 自写 | M2 |
| `CSPARSE`（SparseSYM/SparseSPD） | 对称稀疏 LDLᵀ | `faer` 稀疏 LDLᵀ | M3 |
| `ARPACK` | `eigen` 特征值 | `arpack-ng` 绑定（原生）或纯 Rust `lanczos` 自写 | M8 |
| `ITPACK`、`ConjugateGradient` | 迭代法 | 自写 CG | M8 |
| `METIS`、`AMD` | 图编号（RCM/AMD） | 自写 RCM；AMD 用 `amd` crate | M2 |
| `AMGCL`、`MUMPS`、`Petersc`、`SuperLU_DIST` | 并行/多重网格 | **不做**（并行非目标） | — |
| `Tetgen`、`Triangle` | 网格剖分（`mesh` 命令） | 不移植（前端可用 JS 网格器） | — |

> **关键判断**：只要坚持「纯 Rust 线性代数（`faer`/`nalgebra`/自研）+ 不移植 Fortran」，WASM 构建是一条直线；任何引入 C/Fortran 的念头都会在 `wasm32-unknown-unknown` 上炸掉。

---

## 6. `classTags.h` 与“运行时类型”

`SRC/classTags.h` 有 1,133 个 `#define`（`TAG_...`/`..._TAGS_...`），给每个类一个整数 `classTag`（如 `EigenSOE_TAGS_*`、`DMG_TAG_*`）。OpenSees 用它做 RTTI（`getClassTag()`）与对象工厂（`FEM_ObjectBroker`，并行/数据库反序列化用）。
→ **Rust 版不需要照抄 classTag 表**：用 `std::any::TypeId` / `&'static str` 类型名（如 `"ElasticBeam2d"`）即可，但为了兼容查询命令（`getEleClassTags()`、`classType()`）可以在 builtin 表里保留「名字 ↔ 整数 id」的对照。

---

## 7. 测试资产盘点

### 7.1 `tests/`（19 个 pytest 文件，73 个测试函数）

| 文件 | 测试数 | 依赖的单元 / 材料 | 分析类型 | 特殊能力 | 起步难度 |
|---|---:|---|---|---|---|
| `test_bandgen_solver.py` | 2 | truss / Elastic | Static + Linear + LoadControl + BandGeneral | **NaN 守卫**（`load(2, nan)` / 弹性模量 nan 必须返回非零而不是崩） | ★ ← **第一块试金石** |
| `test_force-beam-column.py` | 4 | forceBeamColumn / Section Elastic / Lobatto | Static（默认 integrator/alg） | `reactions()`、`nodeReaction()` | ★★ |
| `test_mod_elastic_beam_loads.py` | 4 | ModElasticBeam 2d/3d | Static + FullGeneral | 固端力/分布荷载一致（issue #1612 回归） | ★★ |
| `test_elastic_beam_ground_motion.py` | 3 | elasticBeamColumn & ElasticTimoshenkoBeam 2d/3d | Transient + Newmark + Newton + FullGeneral | `UniformExcitation`、单元 `-mass`（集中/一致）、惯性力 | ★★★ |
| `test_ground_motion_derivation.py` | 4 | truss / Elastic | Transient + Newmark | `UniformExcitation` + **`MultipleSupport`** 模式（多点激励） | ★★★★ |
| `test_binary_recorder.py` | 2 | truss / Elastic | Static | binary recorder 文件格式 | ★★★ |
| `test_printA_binary.py` | 5 | elasticBeamColumn / portal frame | Static（SparseGeneral/UmfPack/FullGeneral） | `printA` 的 `-sparse/-binary/-ret/-precision` 全部语义 | ★★★ |
| `test_tri31-strain.py` | 3 | tri31 + nDMaterial ElasticIsotropic | Static | 平面应变、nD 材料应变 | ★★★ |
| `test_brick-up-body-force.py` | 1 | **brickUP / bbarBrickUP / SSPbrickUP**（u-p 耦合，ndf=4）+ ElasticIsotropic | Static | 体积力（含 `-lumped` 选项顺序） | ★★★★ |
| `test_shell_shear_walls.py` | 2 | **ShellMITC4 / ASDShellQ4 / ShellDKGQ** + ElasticMembranePlateSection | Static + Linear + LoadControl + BandGeneral | `rigidDiaphragm`、剪力墙手算对照（L/T 形截面） | ★★★★ |
| `test_ssp-quad-up.py` | 3 | SSPquadUP + ElasticIsotropic | Static + Transient | u-p 耦合、Newmark | ★★★★ |
| `test_particle-dynamics.py` | 3 | **无单元**：单节点 `mass` + Linear timeSeries + `Newmark`（ndf=1 质点） | Transient（`analyze(N, dt)`） | 加速度/速度/位移解析解 → **M3 的入门级用例** | ★ |
| `test_hystereticsm_reconnection.py` | 6 | zeroLength + **HystereticSM** | Static + DisplacementControl + Newton + Transformation | 滞回材料“再接”逻辑、`eleResponse("material",…)` | ★★★ |
| `test_steeldrcv_verification.py` | 4 | Truss + **SteelDRC/SteelDRCV** | Static/Transient + Newton | 新型钢材料 | ★★★ |
| `test_steeldrcv_save_restore.py` | 1 | Truss + SteelDRCV | Static + DisplacementControl | **save/restore 状态序列化** | ★★★★ |
| `test_elastic_beam_sensitivity.py` | 6 | elasticBeamColumn | Static + Transient | **DDM 灵敏度**（`parameter`/`sensNodeDisp`） | ★★★★★（不做） |
| `test_concrete02_sensitivity.py` | 9 | dispBeamColumn + Fiber + Concrete02 | Static + Newton | DDM 灵敏度 | ★★★★★（不做） |
| `test_concrete02is_sensitivity.py` | 10 | 同上 + Concrete02IS | Static + Newton | DDM 灵敏度 | ★★★★★（不做） |
| `test_sensitivity_after_loadconst.py` | 1 | dispBeamColumn + Fiber + Concrete02/Steel01 | Static + Transient | `loadConst` 后灵敏度 | ★★★★★（不做） |

**统计结论**：19 个文件里 4 个（26 个测试函数）直接依赖 DDM 灵敏度子系统；4 个依赖“新单元”（tri31/SSPquadUP/brickUP/shell）；剩下 11 个是可以分阶段攻克的。**仓库里没有“最基础的静态桁架”独立测试**（`test_bandgen_solver` 只是碰巧建了个桁架来测 NaN 守卫），所以：

> 上游测试 = **验收题库**；入门阶梯要**自建**（用 OpenSeesPy 生成黄金值做对拍，见《开发计划》§5）。

### 7.2 其他测试资产

- `SRC/unittest/`：4 个文件，`unittest.cpp` 仅 1.8 KB（极简 C++ 断言宏）+ `test_recorder.py` → 基本可忽略。
- `tests/*.tcl`：6 个 probe（steel01_ddm_*、vtk_recorder_*）→ 依赖特定新特性，非主干。
- `EXAMPLES/ExamplePython/Example1.1 → 8.1`：**天然阶梯**（下面这张表就是《开发计划》里程碑的验收样例来源）：

| 样例 | 内容 | 需要的单元/材料 | 系统/算法 |
|---|---|---|---|
| 1.1 | 2D 3 杆弹性桁架，静力 | truss / Elastic | BandSPD、Linear、Static |
| 2.1 | 零长度纤维截面 → 弯矩-曲率 | zeroLengthSection + Fiber(Concrete01, Steel01) | BandGeneral、Static |
| 3.1–3.3 | RC 门式框架（静力 pushover → 动力） | elasticBeamColumn（+ 截面纤维）+ 分布荷载 | BandGeneral、Newton/ModifiedNewton、Static/Transient |
| 4.1 | 两层多跨 RC 框架 | 同上 | BandGeneral |
| 5.1 | 三层 3D 框架 | 3D 梁 | UmfPack、Transient |
| 6.1 | 简支梁 2D 实体 | fourNodeQuad + nDMaterial | ProfileSPD |
| 7.1 | 3D 壳屋面 | shell + ElasticMembranePlateSection | ProfileSPD / SparseGeneral |
| 8.1 | 3D 悬臂砖块 | brick + nDMaterial | ProfileSPD |

### 7.3 从测试里读出的“兼容性细节”（容易踩的坑）

1. `analyze()` 的**返回值契约**：0 成功、非 0 失败 —— 测试里 `assert ops.analyze(1) != 0`（NaN 输入必须“优雅失败”而不是崩溃或给出 Inf）。
2. **柔性参数解析**：`ops.analysis('Static','-noWarnings')`、`ops.model('basic','-ndm',2,'-ndf',3)`、`ops.test('NormUnbalance', 1.0e-8, 100)` 等，参数可以是字符串/数字混排、可缺省（默认 `LoadControl 1.0`、`Linear`、`Newton` 之类）。
3. `ops.wipe()` 后**所有状态必须归零**（全局单例语义）。
4. `eleResponse(1, "material", 1, "stress")` 这种“路径式查询”：
   元素 → 内部对象（材料/截面/积分点）→ 响应名。
5. `printA` 的 **`-ret` 返回结构**（dict/稠密 list）与**文件输出**必须逐位一致（`values == list(expected["values"])`，不允许四舍五入）。
6. `save` / `restore` 要能**跨进程恢复全部 committed 状态**（`test_steeldrcv_save_restore.py`）。

---

## 8. 版本与演进信号（读源码注释得到的）

- 代码正被逐步重构为 `SRC/runtime/commands/**` 的「统一命令层」（`OpenSeesCommands.cpp` 105 KB），Tcl/Python 只是薄壳 → **Rust 的 api 层可以只对着这层命令语义做**，不用理会 Tcl 的 `commands.cpp` 历史包袱。
- 部分新文件头是 `OpenSees/Xara Developers`、BSD-2 许可（如 `runtime/commands/analysis/solver.cpp`）→ 仓库里**许可证是混合的**（老代码 Regents 许可 + 新代码 BSD-2），重写时务必逐文件看清，不能一概而论。
- 近期在加的新东西大多带 `-WithSensitivity`（DDM）、`Hermite`/`HS` 系列积分器、`ASDPlasticMaterial3D`、`SteelDRC`、`HystereticSM` —— 都是**研究前沿**而非稳定核心，Rust 重写没有理由追。

---

## 9. 许可证：这是本计划最重要的“非技术约束”

`COPYRIGHT`（根目录）原文摘要：

> Copyright @ 1999-2026 The Regents of the University of California. … grants permission, without fee …, for (a) use, reproduction, modification, and distribution … by educational, research, and non-profit entities **for noncommercial purposes only**; and (b) use, reproduction and modification … by other entities **for internal purposes only**. … Permission to incorporate this software into products for commercial distribution may be obtained by contacting the University of California Office of Technology Licensing …

**实测：仓库里同时存在三种情况**（`SRC/` 下 `.cpp/.h/.hpp/.c` 共 3,330 个文件，按文件头扫描）：

| 文件头 | 文件数 | 说明 |
|---|---:|---|
| Regents 版权头（`(C) Copyright 1999, The Regents of the University of California … Commercial use … strictly prohibited`） | **2,769** | 老 OpenSees 主体（element、material、analysis…） |
| **BSD 2-Clause**（`Copyright (c) 2025, OpenSees/Xara Developers`） | **117** | 新 xara 代码：`runtime/commands` 76、`coordTransformation/Frame` 12、`matrix/routines` 7、`runtime/runtime` 7、`runtime/parsing` 4 … |
| 无版权头 | **444** | 未声明（默认仍受 UC 版权约束，不能当作“可自由使用”） |

- 根目录**没有 `LICENSE` 文件**，条款只写在 `COPYRIGHT` 里 → GitHub 的 license 字段识别为 `NOASSERTION`。
- `OTHER/` 下是第三方库各自的 LICENSE（AMD、AMGCL、CSPARSE、Tetgen、UMFPACK…），与 OpenSees 本身的许可无关。
- 年份小注：`v3.8.0` tarball 的 `COPYRIGHT` 写 `1999-2020`，master 上已更新为 `1999-2026`；条款本身没变。

**官方文档的补充口径**（<https://opensees.github.io/OpenSeesDocumentation/developer/license.html>，2026-12 访问）—— 比 `COPYRIGHT` 多一层白话摘要：

> - **Free to use**：任何人可为自己的内部目的使用/修改 OpenSees，包括个人探索、教育、学术研究、**商业性的工程或科研活动**；教育/科研/非营利机构可非商业再分发。
> - **Not free to sell**：**不得**把 OpenSees 源码、或由它构建的应用，用进你要**出售**的产品里（下载版应用、**付费的 Web 服务**都算）—— 要先拿到 UC Office of Technology Licensing 的商业许可。
> - No warranty：按 “as is” 提供。

另外该页所引的 license 正文在 Regents 段落之后**还附了一段 BSD-3-Clause 式的再分发条款**（"Redistribution and use in source and binary forms … permitted provided that …"），而仓库里的 `COPYRIGHT` **没有这一段** —— 官方文本本身有出入。**稳妥解读**：不依赖那段 BSD 条款，按「对外销售需要 UC OTL 商业许可」处理；内部使用（含商业性工程/科研）是允许的。

含义与对 OpenSeesRust 的影响：

| 问题 | 结论 |
|---|---|
| 能否把 OpenSees C++ 源码翻译成 Rust 并发布？ | **不能**。翻译 = 派生作品，受 Regents 许可约束（非商业限制 + 保留声明义务）。|
| 能否做「clean-room 重写」？ | **可以**（只依据公开文档、论文公式、命令规范、数学定义，不看/不复制 C++ 源码的实现细节）。要做的是**独立实现 + 来源标注**（例如 Concrete02 引用 Kent-Park / Yassin 模型原文，Steel01 引用 Giuffré-Menegotto-Pinto 原文）。|
| 测试用例能拿来用吗？ | `tests/` 也是 Regents 版权。**最稳妥**：自己写等价测试；引用上游用例仅作“行为对照”而不 redistribute 代码。若必须参考，须保留版权声明并仅用于非商业。**这条要由用户最终拍板**。|
| 名字「OpenSeesRust」能用吗？ | 有商标/署名风险（OpenSees 是 UC 的注册标识）。建议：**对外发布用一个独立名字**（如 `opsr` / `OpenSeis` / 自造词），文档中写 “API-compatible with OpenSeesPy, not affiliated with UC Berkeley / PEER”。|
| 仓库内许可证不一致？ | 是（实测：Regents 2,769 文件 · BSD-2 117 文件 · 无头 444 文件；无根 LICENSE）。逐个文件确认；clean-room 路线可绕开这个问题。|

> **建议动作**：在写第一行代码前，先把「clean-room 规则」写进 `CONTRIBUTING.md`：
> ① 不复制/不逐行翻译 OpenSees 源码；② 每份材料/单元的实现注明公式出处（论文/规范）；③ 上游 `tests/` 只作行为对照，不作为代码分发；④ 对外发布名不与 UC 商标混淆；⑤ 代码许可选 MIT/Apache-2.0（与 clean-room 兼容）。

---

## 10. 对 Rust 重写的 12 条启示

1. **先立骨架，后填血肉**：`Domain` + 「分析主循环」+ 最小 `LinearSOE` + 一个 `Truss` + `Elastic` 就能跑通 `test_bandgen_solver.py` 的建模路径；骨架跑通之后再谈第二个单元。
2. **trait 是唯一轴心**：`Element`/`UniaxialMaterial`/`Section`/`Integrator`/`SolutionAlgorithm`/`ConvergenceTest`/`LinearSolver`/`TimeSeries` 这 8 个 trait 定死，插件/内置对象都走同一套。
3. **必须消掉全局单例**：OpenSees 是 `theDomain` 单例 + `wipe()`；Rust 版做成 `Engine`（多实例）对象，`wipe()` = 重置，方便并行测试与 Web Worker。
4. **状态三态语义**要保（trial/commit/revert），否则非线性迭代的“回退”没法与 OpenSees 对拍。
5. **不要移植 `_RELIABILITY`（DDM）/优化/并行/PFEM/IGA/PML/接触/数据库/Tcl-Tk**：它们占体积 20%+ 但没人用。
6. **数值层用纯 Rust**：`faer` + 自写 banded/skyline，永远是 `f64`，写出 NaN 守卫（上游测试里就是一条明确契约）。
7. **命令层用「schema 驱动」**：一份 `commands.toml` 同时生成 JS 的 TS 类型、Python 的 `ops` 签名、文档与测试；避免手写 235 个函数三遍。
8. **`printA` / recorder / save-restore 这些“IO 细节”是测试的重灾区**：先选二进制格式（`int64×4 + int32 rows + int32 cols + f64 values`），能少走弯路。
9. **不要用 `Rc<RefCell<dyn Element>>` 图结构**：OpenSees 的 `Domain` 是“大仓库”，用 **arena + tag/handle**（`slotmap`）才能让借用检查器通过且保持 `Send`。
10. **性能别一上来就 SIMD**：先保证 `&mut` 借用不 clone、不分配（scratch buffer 复用）；WASM 的 `simd128` 靠自动向量化即可。
11. **`wipe()` 之后的「全零状态」**要测试；上游测试大量 `try/finally: ops.wipe()`。
12. **前端的“纯前端”是加分项不是约束**：WASM 单线程即可（没有 `SharedArrayBuffer`/COOP-COEP 也能跑）；求解放 Web Worker 里防止卡 UI。

---

## 附录：本次分析用到的取证文件

- GitHub API：`/repos/OpenSees/OpenSees`、`/repos/OpenSees/OpenSees/git/trees/master?recursive=1`（全区 2 MB JSON）
- 源码：`SRC/element/Element.h`、`SRC/material/uniaxial/UniaxialMaterial.h`、`SRC/analysis/analysis/StaticAnalysis.cpp`、`SRC/analysis/algorithm/equiSolnAlgo/NewtonRaphson.cpp`、`SRC/analysis/integrator/LoadControl.cpp`、`SRC/interpreter/PythonWrapper.cpp`、`PythonModule.cpp`、`CMakeLists.txt`、`COPYRIGHT`、`README.md`、`runtime/commands/**`
- 测试：`tests/*.py` 全 19 个、`tests/CMakeLists.txt`、`tests/README.md`
- 样例：`EXAMPLES/ExamplePython/Example1.1 … 8.1`（12 个）
