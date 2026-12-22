# 示例（Examples）

所有示例都是可运行的 ESM 文件，位于仓库根目录 [`examples/`](../../examples/)：

```bash
pnpm install && pnpm build:js   # 一次
node examples/example1_1.js
node examples/truss_3d.js
node examples/multistep_loadcontrol.js
node examples/queries.js
node examples/cantilever_beam2d.js
node examples/steel01_bar.js
node examples/moment_curvature.js
node examples/pushover_column.js
node examples/force_beam_pushover.js
node examples/pdelta_column.js
node examples/beam3d_frame.js
node examples/concrete02_cycle.js
node examples/sdof_newmark.js
node examples/beam2d_mass_newmark.js
node examples/uniform_excitation.js
node examples/diagnostics_recorder.js
node examples/hht_trbdf2_rayleigh.js
node examples/envelope_export.js
node examples/element_mass_3d_fiber.js
node examples/example6_1_solid_beam.js
node examples/continuum_eleload.js
node examples/example8_1_brick_cantilever.js
node examples/continuum_3d_eleload.js
node examples/example7_1_shell.js
node examples/shell_wall_diaphragm.js
node examples/js_material_damper.js
node examples/save_restore_pushover.js
node examples/arc_length_pushover.js
node examples/modal_analysis.js
node examples/two_node_link.js
node examples/recorder_sampling.js
node examples/vector_recorder.js
node examples/corotational_beam.js
node examples/penalty_constraints.js
node examples/recorder_file_sink.js
```

| 示例 | 内容 | 测试（读同一个 golden） | golden |
|---|---|---|---|
| [`example1_1.js`](../../examples/example1_1.js) | Example 1.1 · 2D 三杆桁架，`ndm=2, ndf=2` | `tests/js/l1_example1_1.test.ts` | `tests/golden/L1_example1_1.json` |
| [`truss_3d.js`](../../examples/truss_3d.js) | 3D 三脚架桁架，`ndm=3, ndf=3` | `tests/js/l1_truss_3d.test.ts` | `tests/golden/L1_truss_3d.json` |
| [`multistep_loadcontrol.js`](../../examples/multistep_loadcontrol.js) | 多步 LoadControl：`LinearSeries` / `ConstantSeries` / factor | `tests/js/l1_multistep.test.ts` | `tests/golden/L1_multistep.json` |
| [`queries.js`](../../examples/queries.js) | 查询：`isFixed` / `systemMatrix` / `force` | `tests/js/l1_queries.test.ts` | —（解析值） |
| [`cantilever_beam2d.js`](../../examples/cantilever_beam2d.js) | **M2** · `ElasticBeamColumn2D` + `Linear2D` 悬臂梁（`PL³/3EI`） | `tests/js/l2_beam2d.test.ts` | `tests/golden/L2_beam2d.json` |
| [`steel01_bar.js`](../../examples/steel01_bar.js) | **M2-02** · `Steel01` + `NewtonRaphson` 单杆 5 步拉伸 | `tests/js/l2_steel01.test.ts` | `tests/golden/L2_steel01.json` |
| [`moment_curvature.js`](../../examples/moment_curvature.js) | **M2-03** · `FiberSection`（Concrete01 + Steel01）+ `ZeroLengthSection` + `DisplacementControl` 弯矩–曲率 30 步 | `tests/js/l2_moment_curvature.test.ts` | `tests/golden/L2_moment_curvature.json` |
| [`pushover_column.js`](../../examples/pushover_column.js) | **M2-04** · `DispBeamColumn2D`（纤维截面 + `Lobatto` 5）+ `DisplacementControl` 侧向 pushover 80 步 | `tests/js/l2_pushover.test.ts` | `tests/golden/L2_pushover.json` |
| [`force_beam_pushover.js`](../../examples/force_beam_pushover.js) | **M2-05b** · `ForceBeamColumn2D`（力法纤维梁，Steel01 截面，`Lobatto` 5）+ `DisplacementControl` pushover 80 步 | `tests/js/l2_force_beam.test.ts` | `tests/golden/L2_force_beam.json` |
| [`pdelta_column.js`](../../examples/pdelta_column.js) | **M2-05b** · `PDelta2D`：`Linear2D` vs `PDelta2D` 竖柱侧移（放大比 9/8.2） | `tests/js/l2_pdelta.test.ts` | `tests/golden/L2_pdelta.json` |
| [`beam3d_frame.js`](../../examples/beam3d_frame.js) | **M2-06** · `ElasticBeamColumn3D` + `Linear3D`（vecxz）：3 杆 3D 刚架 | `tests/js/l2_beam3d.test.ts` | `tests/golden/L2_beam3d.json` |
| [`concrete02_cycle.js`](../../examples/concrete02_cycle.js) | **M2-05c** · `Concrete02` 单杆桁架位移控制循环 76 步（受拉软化 / 压缩包络 / 卸载退化 / 拉死） | `tests/js/l2_concrete02.test.ts` | `tests/golden/L2_concrete02.json` |
| [`sdof_newmark.js`](../../examples/sdof_newmark.js) | **M3-01** · SDOF 时程：Newmark + 节点质量 + Rayleigh（αM） | `tests/js/l3_newmark.test.ts` | `tests/golden/L3_newmark.json` |
| [`beam2d_mass_newmark.js`](../../examples/beam2d_mass_newmark.js) | **M3-02** · 悬臂梁单元质量（`rho` 集中 / 一致）+ Newmark | `tests/js/l3_element_mass.test.ts` | `tests/golden/L3_element_mass.json` |
| [`uniform_excitation.js`](../../examples/uniform_excitation.js) | **M3-03** · `uniformExcitation` + `Path` / `Trig` 地震动时程 | `tests/js/l3_excitation.test.ts` | `tests/golden/L3_excitation.json` |
| [`diagnostics_recorder.js`](../../examples/diagnostics_recorder.js) | **M3-04** · 诊断（`a.iterations()` / `a.testNorms()` / `a.time`）· `recorder`（disp / vel / axialForce + `toCSV()`）· `massMatrix()` | `tests/js/l3_diagnostics.test.ts` | —（解析值） |
| [`hht_trbdf2_rayleigh.js`](../../examples/hht_trbdf2_rayleigh.js) | **M3-05** · `HHT({ alpha })` / `TRBDF2()` 积分器对比 + `rayleigh` 4 项（αM / βK / βKinit / βKcomm） | `tests/js/l3_integrators.test.ts` | `tests/golden/L3_integrators.json` |
| [`envelope_export.js`](../../examples/envelope_export.js) | **M3-06** · `envelopeRecorder`（包络极值 + 首次时刻）· 二进制矩阵导出 `systemMatrix/massMatrix({ binary: true })` | `tests/js/l3_envelope_export.test.ts` | —（字节布局自洽） |
| [`element_mass_3d_fiber.js`](../../examples/element_mass_3d_fiber.js) | **M3-07** · 单元质量补全：`ElasticBeamColumn3D`（`rho` 集中 / 一致）+ 纤维梁 `DispBeamColumn2D` / `ForceBeamColumn2D`（`rho` 集中 / 一致） | `tests/js/l3_element_mass_completion.test.ts` | `tests/golden/L3_element_mass_completion.json` |
| [`example6_1_solid_beam.js`](../../examples/example6_1_solid_beam.js) | **M4-01** · Example 6.1 · 2D 实体简支梁：`FourNodeQuad`（8×2，`PlaneStrain`）+ `ElasticIsotropic` + `ConstantSeries` 节点荷载 | `tests/js/l4_continuum_2d.test.ts` | `tests/golden/L4_continuum_2d.json` |
| [`continuum_eleload.js`](../../examples/continuum_eleload.js) | **M4-01** · 2D 连续体 `eleLoad`（quad `bodyForce` + tri31 两边 `surfaceLoad`）+ `stress()/strain()` | `tests/js/l4_continuum_2d.test.ts` | `tests/golden/L4_continuum_2d.json` |
| [`example8_1_brick_cantilever.js`](../../examples/example8_1_brick_cantilever.js) | **M4-02** · Example 8.1 · 3D 砖悬臂：`Brick`（2×2×6）+ `ElasticIsotropic` + `LinearSeries` 5 步 | `tests/js/l4_continuum_3d.test.ts` | `tests/golden/L4_continuum_3d.json` |
| [`continuum_3d_eleload.js`](../../examples/continuum_3d_eleload.js) | **M4-02** · 3D 连续体 `eleLoad`（SSPbrick `bodyForce` + SSPquad `surfaceLoad edge` + Brick `surfaceLoad face`）+ `stress()/strain()` | `tests/js/l4_continuum_3d.test.ts` | `tests/golden/L4_continuum_3d.json` |
| [`example7_1_shell.js`](../../examples/example7_1_shell.js) | **M4-03** · Example 7.1 · 3D 曲面壳屋顶：`ShellMITC4`（8×2，27 节点 / 16 单元）+ `ElasticMembranePlateSection` + `LinearSeries` 5 步 | `tests/js/l4_shell.test.ts` | `tests/golden/L4_shell.json` |
| [`shell_wall_diaphragm.js`](../../examples/shell_wall_diaphragm.js) | **M4-03** · 壳剪力墙 + `rigidDiaphragm`（direction=2，xz 平面）：顶层 3 节点刚性隔板、主从位移关系、反力平衡 | `tests/js/l4_shell_wall.test.ts` | `tests/golden/L4_shell.json` |
| [`js_material_damper.js`](../../examples/js_material_damper.js) | **M6-01** · `registerUniaxialMaterial`：JS class 自定义单轴材料 `MyDamper`（弹性-理想塑性）→ `Truss` 循环 5 步 + 纤维悬臂 `DispBeamColumn2D` pushover 10 步 | `tests/js/m6_js_material.test.ts` | —（解析值） |
| [`save_restore_pushover.js`](../../examples/save_restore_pushover.js) | **M6.5** · save / restore：非线性纤维柱 pushover（Concrete02 + Steel01）连续 10 步 vs 第 5 步后 `toJSON/fromJSON`、`saveBinary/loadBinary` 恢复续 5 步；打印快照规模/往返一致/max diff | `tests/js/m6_5_save_restore.test.ts` | —（与连续路径对比） |
| [`arc_length_pushover.js`](../../examples/arc_length_pushover.js) | **M7-01** · `ArcLength`（`‖Δu‖₂=Δs`）Concrete01 受压软化桁架 15 步越过峰值（t 先升后降）+ 与 `DisplacementControl` 同 u 对照 + `MinUnbalDispNorm` 自适应 Δλ 上升段 | `tests/js/m7_integrators.test.ts` | —（解析平衡路径） |
| [`modal_analysis.js`](../../examples/modal_analysis.js) | **M7-02** · `m.eigen(3)` 2D 悬臂梁前 3 阶（Euler–Bernoulli 理论对照）+ 残差/正交性 + Steel01 屈服前后切线频率 | `tests/js/m7_eigen.test.ts` | —（解析 / 理论） |
| [`advanced_algorithms.js`](../../examples/advanced_algorithms.js) | **M7-04** · `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` 与 `NewtonRaphson` 对照：Concrete01 软化 `LoadControl 0.5×8`、BoucWen `n=10` 单步 `P=970`（`KrylovNewton` 9<10，`maxIter=9` 回滚）、`ArcLength` 仅 `NewtonRaphson`/`ModifiedNewton`：2-DOF Steel01 `Δs=0.1×8` 约束误差 ≤`1e-12` + 四新算法 + `ArcLength` → `badArgs` | `tests/js/m7_algorithms.test.ts` | —（与 Newton 对照） |

## 1. `example1_1.js` · 2D 三杆桁架

模型：节点 1 (0,0)、2 (144,0)、3 (168,0) 固定，节点 4 (72,96) 自由；三根杆 `E=3000`，`A = 10 / 5 / 5`；
节点 4 受 `(Fx, Fy) = (100, −50)`。

```js
const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 144, 0);
const n3 = m.addNode(3, 168, 0);
const n4 = m.addNode(4, 72, 96);
n1.fix("ux", "uy"); n2.fix("ux", "uy"); n3.fix("ux", "uy");

const steel = new Elastic({ E: 3000 });
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 5,  material: steel }));
const e3 = m.addElement(new Truss({ i: n3, j: n4, A: 5,  material: steel }));

const p = m.plainPattern();
p.nodalLoad(n4, { fx: 100, fy: -50 });

const a = m.analysis("static", { solver: "bandSPD" });
a.run(1);
```

**输出**（OpenSeesPy 3.8.0 对拍，rtol 1e-10）：

| 量 | 值 |
|---|---|
| `n4.disp()` | `[0.5300927771322838, −0.1778936384693177]` |
| `m.reactions()`（节点 1–3） | `(−26.361113, −35.148151)`, `(−34.527793, 46.037058)`, `(−39.111093, 39.111093)` |
| `e1/e2/e3.axialForce()` | `43.935189`（拉）, `−57.546322`（压）, `−55.311439`（压） |

## 2. `truss_3d.js` · 3D 三脚架桁架

节点 1 (0,0,0)、2 (4,0,0)、3 (0,4,0) 固定；顶点 4 (1.5,1.5,3) 自由；杆 `E=29000`，`A = 2 / 1.5 / 1.5`；
节点 4 受 `(10, −5, −20)`。

**输出**：

| 量 | 值 |
|---|---|
| `n4.disp()` | `[0.0020145866915523463, 0.0004368334087564064, −0.0013444891863884745]` |
| `e1/e2/e3.axialForce()` | `−1.530931`, `−20.916501`, `−5.229125` |
| Σ 反力 | `(−10, +5, +20)`（与荷载平衡） |

## 4. `moment_curvature.js` · 纤维截面弯矩–曲率

24×24 矩形截面（`y,z ∈ [−12,12]`）混凝土 `RectPatch(10×1)` + 上下各 3 根 `A=0.6` @ `y=±9, z=−9/0/9`；
`Concrete01(−4, −0.002, −0.5, −0.02)` · `Steel01(60, 29000, 0.01)`；两节点重合，节点 1 固定、节点 2 固定 `uy`，
`ZeroLengthSection`。先轴压 −100（Constant 序列），再 `DisplacementControl` 在 `rz` 上 30 步 × 2e-5。

**输出**：

| 量 | 值 |
|---|---|
| 轴压步 `ux` / `N` | `−4.194206e-5` / `−100.0` |
| 步 1（κ=2e-5） | `M = 1035.37`，`ux = 2.8225e-5` |
| 步 10（κ=2e-4） | `M = 3070.85`，`ux = 1.4313e-3` |
| 步 20（κ=4e-4） | `M = 3200.89`，`ux = 3.2716e-3` |
| 步 30（κ=6e-4） | `M = 3286.64`，`ux = 5.1891e-3` |

## 5. `pushover_column.js` · 纤维柱侧向 pushover

竖向悬臂柱 (0,0)–(0,100)，底固支；20×20 截面（`RectPatch 10×1` `Concrete01` + 上下各 3 根 `A=0.8` @ `y=±8` `Steel01`）；
`DispBeamColumn2D` + `Lobatto({ points: 5 })`。先轴压 −80（Constant），再 `DisplacementControl` 在 `ux` 上加 0.05 × 80 步（到 4.0）。

**输出**（Lobatto 5；golden 同值）：

| 步 | `ux` | `uy` | 基底剪力（−R1x） | `Mi` | `N` |
|---|---|---|---|---|---|
| 1 | 0.05 | −4.1426e-3 | 7.2865 | 728.65 | −80.0 |
| 10 | 0.5 | 2.9736e-2 | 32.6344 | 3263.44 | −80.0 |
| 20 | 1.0 | 7.2474e-2 | 51.7529 | 5175.29 | −80.0 |
| 40 | 2.0 | 0.19082 | 58.6298 | 5862.98 | −80.0 |
| 80 | 4.0 | 0.43829 | 60.5857 | 6058.57 | −80.0 |

## 6. `force_beam_pushover.js` · 力法纤维梁 pushover（M2-05b）

模型同 pushover 柱（竖向悬臂 (0,0)-(0,100)，底固支），但截面是**全钢** `Steel01(60, 29000, 0.01)` `RectPatch` 10×1，
单元换成力法 `ForceBeamColumn2D`（`Lobatto` 5 点）；先轴压 −80（Constant），再 `DisplacementControl` ux(2) 每步 0.05 × 80 步。
力法每步在单元内解相容方程 `g(Q) = L Σ w bᵀ e_k(Q) − q = 0`（Newton + 回溯线搜索），截面力由平衡插值 `M(ξ) = −(1−ξ)Mi + ξMj`。

关键输出（与 `tests/golden/L2_force_beam.json` 及 OpenSeesPy 一致）：

| step | ux | uy | baseV (−R1x) | Mi |
|---|---|---|---|---|
| 1 | 0.05 | −6.8966e−4 | 57.42 | 5742.0 |
| 20 | 1.00 | −7.5861e−4 | 1081.85 | 108184.61 |
| 50 | 2.50 | −3.9534e−3 | 1291.23 | 129123.43 |
| 80 | 4.00 | −4.3781e−3 | 1376.74 | 137673.94 |

## 7. `pdelta_column.js` · PDelta2D 几何软化（M2-05b）

弹性竖柱 (0,0)-(0,100)（`A=10, E=30000, I=100`），底固支；轴压 −80（Constant，`LoadControl 1.0` → t=1），
再 `Fx=1`（Linear 序列）+ `LoadControl 0.25` × 8（t 到 3.0）。同一模型分别用 `new Linear2D()` 与 `new PDelta2D()`：
`PDelta2D` 追加 `f += (N/L)Δh`、`K += (N/L) h hᵀ`（`h = [s, −c, 0, −s, c, 0]`，`Δ = h·d`）。

| t | ux(Linear) | ux(PDelta) | ratio | R1z(PDelta) |
|---|---|---|---|---|
| 1.25 | 0.1388889 | 0.1524390 | 1.09756 | 137.1951 |
| 2.00 | 0.2222222 | 0.2439024 | 1.09756 | 219.5122 |
| 3.00 | 0.3333333 | 0.3658537 | 1.09756 | 329.2683 |

解析：侧向刚度 `3EI/L³ = 9`，`N/L = −80/100 = −0.8` → `9/8.2 = 1.097561`；`uy` 不变（−2.666667e−2）。

## 8. `beam3d_frame.js` · 3D 刚架（M2-06）

`ndm=3, ndf=6`（每节点 `[ux, uy, uz, rx, ry, rz]`）；3 杆：柱 1–2（`(0,0,0)→(0,0,100)`，`vecxz=[1,0,0]`）、梁 2–3（→`(120,0,100)`）、
梁 2–4（→`(0,−80,100)`，`vecxz=[0,0,1]`），截面 `A=10, E=30000, G=12000, J=50, Iy=60, Iz=100`；节点 3 荷载 `Fy=5, Fz=−2, Mx=3`，
节点 4 荷载 `Fx=4, My=−6`；一步线性静力。

| 量 | 值（对拍 `tests/golden/L2_beam3d.json`） |
|---|---|
| disp3 | `[1.3907407, 19.9105556, −3.534, −7.6333e−3, 0.0321111, 0.1653333]` |
| R1 | `[−4, −5, 2, 497, −634, −920]`（ΣF=0、对原点 ΣM=0） |
| col localForce | `[2, 5, −4, −920, 634, 497, −2, −5, 4, 920, −234, 3]` |

`Linear3D` 局部轴：`x = (p_j−p_i)/L`，`z = normalize(vecxz − (vecxz·x)x)`，`y = z × x`；`vecxz` 平行杆轴 → `badArgs`。

## 9. `concrete02_cycle.js` · Concrete02 循环加载（M2-05c）

单杆桁架（A=1, L=1，应变 = `ux(2)`）+ 竖向 Elastic(1000) 撑；`Concrete02(fpc=−4, epsc0=−0.002, fpcu=−0.5, epsU=−0.02, λ=0.1, ft=0.4, Ets=200)`
（`E0=4000, ε_cr=0.0001, ε_tu=0.0021`）；`DisplacementControl` 分段路径 76 步：
`+0.0005 → −0.001 → −0.002 → −0.005 → +0.001 → −0.005 → −0.003 → −0.005 → +0.003`。

| step | u | N(σ) | 说明 |
|---|---|---|---|
| 1 | 1.0e−4 | 0.400 | 受拉到达 ft（ε_cr） |
| 5 | 5.0e−4 | 0.320 | 受拉软化 −Ets |
| 15 | −5.0e−4 | −1.750 | 受压抛物线包络 |
| 24 | −2.0e−3 | −4.000 | 受压峰值 |
| 30 | −5.0e−3 | −3.416667 | 下降段 |
| 35 | −2.0e−3 | +0.231939 | 卸载过零 → 平移受拉包络（ε_p=−0.00294032） |
| 40 | +1.0e−3 | 0 | 拉死（ε′ > ε_tu） |
| 50 | −5.0e−3 | −3.416667 | 反向再加载：受拉零段 → 再加载割线 → 回到 ε_c |
| 55 | −3.0e−3 | −0.049510 | 卸载 E2 段 |
| 76 | +3.0e−3 | 0 | 再次卸载到受拉，拉死 |

全部 76 步 `{u, N, t}` 与 `tests/golden/L2_concrete02.json`（openseespy 3.8.0）一致。

## 10. `example6_1_solid_beam.js` / `continuum_eleload.js` · 2D 连续体（M4-01）

- **Example 6.1**：梁 `40×10`，`8×2` 四边形（27 节点 / 16 单元），`ElasticIsotropic(E=1000, nu=0.25)`，
  `PlaneStrain`，`thickness=1`；节点 1 固定、节点 9（右下）竖向约束；节点 5（底中）与 23（顶中）各 `fy=−1`
  （`ConstantSeries`，单静力步）。
  - 底中节点 5 位移：`[1.045290e−2, −3.235626e−2]`；顶中节点 23：`[1.045290e−2, −3.235861e−2]`
  - 反力总和：`[0, +2]`（pin 1 = `[0, 1]`、roller 9 = `[0, 1]`）
  - 单元 1 GP0 应力 `[σ11, σ22, τ12] = [8.791108e−2, −2.908244e−1, −1.355968e−1]`；
    应变 `[ε11, ε22, γ12] = [1.732993e−4, −3.001201e−4, −3.389921e−4]`
- **`continuum_eleload.js`**：畸变四边形 `bodyForce [1, 0.5]`（`el.stress()`/`strain()` 4 GP）+ 三角形
  `Tri31` 在 edge 2 / edge 3 上 `surfaceLoad`；打印位移、应力、应变。

## 11. `example8_1_brick_cantilever.js` / `continuum_3d_eleload.js` · 3D 实体与 SSP（M4-02）

- **Example 8.1**：3D 砖悬臂，范围 `[-1,1]×[-1,1]×[0,10]`，`2×2×6` 六面体网格（63 节点 / 24 单元），
  `ElasticIsotropic(E=100, nu=0.25)`；z=0 面节点 1..9 全固定；节点 63 荷载 `(0.1, 0.1, 0)`，
  `LinearSeries` 5 步（末步总荷载 `(0.5, 0.5, 0)`）。
  - 端部节点 63 位移：`[9.803878e−1, 9.803878e−1, −2.919467e−1]`
  - 反力总和：`[−0.5, −0.5, 0]`
  - 单元 24 GP0 应力 `[σ11,σ22,σ33,τ12,τ23,τ31] = [7.339491e−2, 7.339491e−2, −1.093487e−1, −2.019607e−2, 1.915065e−1, 1.915065e−1]`
- **`continuum_3d_eleload.js`**：`SSPbrick` 体荷载 `[1,2,−3]`（单点应力/应变 6 元）·
  `SSPquad` 畸变四边形 `edge 2` `surfaceLoad [0.8,−0.6]`（PlaneStrain，t=1.2，3 元）·
  `Brick` 畸变六面体 `face 2` `surfaceLoad [0.3,−0.4,0.5]`（GP0 应力/应变）。

## 12. `example7_1_shell.js` / `shell_wall_diaphragm.js` · 3D 壳与刚性隔板（M4-03）

- **Example 7.1**：3D 曲面壳屋顶（3 列 × 9 行 = 27 节点 / 16 个 `ShellMITC4`），
  `ElasticMembranePlateSection(E=3000, nu=0.25, h=1.175)`；左右列在 z=20 处向内收 10、中间列 x=0，
  屋面 `y = 10·(1−((z−20)/20)²)`；z=0 与 z=40 边节点固定 `{ux,uy,uz,ry,rz}`（rx 自由）；
  节点 5/14/23 荷载 `fy = −0.25/−0.5/−0.25`，`LinearSeries` 5 步。
  - 节点 14 `uy = −1.615351e−2`；节点 5 `[ux, uy, rz] = [−1.162605e−4, −1.528358e−2, −1.596382e−4]`；
    节点 23 对称 `[+1.162605e−4, −1.528358e−2, +1.596382e−4]`
  - 反力总和 `[0, +5, 0, 0, 0, 0]`（总荷载 `[0, −5, 0]`）；5 步均 1 次迭代
  - 单元 1 前 6 个节点力 `[3.216911e−1, 4.925999e−1, 7.519210e−1, ≈0, 8.769434e−2, −1.655917e−1]`
- **`shell_wall_diaphragm.js`**：竖直 2×2 壳墙（xz 平面 y=0，E=2000, nu=0.25, h=0.1），
  底边节点 1,2,3 全固定；顶层节点 7,8,9 用 `rigidDiaphragm({ direction: 2, master: 8, nodes: [7,9] })`
  绑定（约束从节点 `ux/uz/ry`）；节点 9 `fx=1.0`、节点 7 `fy=−0.3`（`ConstantSeries`）。
  - master 节点 8 位移 `[ux, uy, uz, rx, ry, rz] = [2.752178e−2, −2.076151, ≈0, 1.559808, 1.295225e−2, 8.439680e−1]`
  - slave 关系：`ux_7 = ux_9 = ux_8`；`uz_7 = uz_8 − (x_7−x_8)·ry_8 = +1.295225e−2`；
    `uz_9 = uz_8 − (x_9−x_8)·ry_8 = −1.295225e−2`；`ry_7 = ry_9 = ry_8`
  - 反力总和 `[−1.0, +0.3, 0, −0.6, −0.2913907, −0.0336868]`（力平衡 `/ 力矩平衡`）
- 说明：OpenSees 3.8 `ShellMITC4` 的 `eleResponse('stress'|'strain')` 为空，因此 golden 比
  `u/reactions/forces`；fea.js 的 `stress()/strain()` 是 4 GP × 6 广义量（`[N11,N22,N12,M11,M22,M12]` /
  `[ε11,ε22,γ12,κ11,κ22,κ12]`），由 Rust/JS 单测及膜 patch 锁定。

## 13. `js_material_damper.js` · JS class 自定义单轴材料（M6-01）

`registerUniaxialMaterial("MyDamper", proto)` 注册一个弹性-理想塑性原型（必需
`setTrialStrain` / `stress` / `tangent` / `commit` / `revert`；可选 `getStrain` / `initialTangent` /
`revertToStart` / `clone`），然后在模型里用材料规格 `{ kind: "MyDamper", E, Fy }`。

- **Truss 循环**（`E=1000, Fy=10, εy=0.01, A=1, L=1`；位移控制 5 步）：累计位移
  `0.005 → 0.01 → 0.02 → 0.005 → −0.01`，杆轴力 `N = 5 → 10 → 10 → −5 → −10`，与解析 EPP 一致。
- **纤维悬臂梁**（`L=10`，`RectPatch ny=4` `MyDamper E=1000 Fy=5`，`DispBeamColumn2D` + `Lobatto 5`，
  tip `uy` 每步 `+0.05` × 10 步 → 0.5）：每根纤维由 `clone()` 独立拷贝状态；全部响应有限、
  可复现；末步基底弯矩 `−11.4508`。
- 验证测试 `tests/js/m6_js_material.test.ts`（含 clone 隔离逐位对照、缺方法/重名/覆盖内置/未知
  kind → `badArgs`、JS 方法抛异常 → `FeaError("other")` 不 panic）。

## 14. `save_restore_pushover.js` · save / restore（M6.5）

模型：纤维柱 `DispBeamColumn2D`（`Concrete02` + `Steel01` 截面，`Lobatto 5`）+ 轴压 −80 +
侧向位移控制（节点 2 `ux`，步长 0.05）。连续路径跑 10 步作为基准；另一模型跑 5 步后分别用
`toJSON()` 与 `saveBinary()` 保存，`Model.fromJSON(json)` / `Model.loadBinary(bytes)` 恢复
（`m.node(2)` / `m.element(1)` 取回句柄）再续 5 步，逐步比较位移/反力/基本力/截面力/迭代次数。

- 快照 @ 步 5：JSON **101,811 字符**（`version=1`, 2 节点, 1 单元）；二进制 **47,647 B**
  （`magic="FEAJSNAP"`, `version=1`）。
- 往返逐位一致：`Model.fromJSON(json).toJSON() === json`；`Model.loadBinary(bin).saveBinary() === bin`；
  `Model.loadBinary(bin).toJSON() === json`。
- 步 6–10 与连续路径 **max diff = 0.000e+0**（JSON 与 binary 均 0；阈值 1e-12），迭代次数
  每步 `[3, 4, 4, 4, 4]` 一致。
- 限制：`recorder` / `envelopeRecorder` / `uniformExcitation` 非空、插件/JS class 自定义对象 →
  `unimplemented`；求解配置（积分器/算法/步长）不保存，恢复后重新 `analysis(...)` 再 `run`。

## 15. `arc_length_pushover.js` / `modal_analysis.js` · 弧长法、自适应荷载步与模态分析（M7 首批）

- **`arc_length_pushover.js`**：
  - `ArcLength({ step: 0.003 })` + `NewtonRaphson` 单杆 `Truss`（`Concrete01(fpc=-4, epsc0=-0.002, fpcu=-0.5, epsU=-0.02)`，
    `L=10, A=2`）受压向位移 15 步。解析峰值 `t=8 @ u=-0.02`（软化段 `t` 从 `7.961111 @ u=-0.021` 降到
    `7.027778 @ u=-0.045`）；采样峰值在步 7（`Δs=0.003` 不恰好落在极值点），每步 `iterations=[1]`、残差 `0`。
  - 与 `DisplacementControl({ node, dof: "ux", step: -0.003 })` 同 15 个 `u` 点对照：`max |Δt| = 8.882e-16`。
  - `MinUnbalDispNorm({ dlambda1: 0.5, Jd: 5, maxLambda: 0.6 })` 上升段 8 步：`Δλ` 从 `0.5` 增至上限 `0.6` 后保持，
    每步 `k=4`。
- **`modal_analysis.js`**：
  - 2D 悬臂梁（8×`ElasticBeamColumn2D`，`L=10, E=1000, A=1, I=0.01, rho=1, consistent`）`m.eigen(3)`：
    `λ = [0.012362415, 0.485596465, 3.811178270]`，`ω = [0.111186397, 0.696847519, 1.952223929]` rad/s，
    与 Euler–Bernoulli 理论相对误差 `2.08e-6 / 8.00e-5 / 6.08e-4`（8 单元离散误差）。
  - 残差 `max ‖Kφ−λMφ‖/‖Kφ‖ = 9.430e-13`；`max |ΦᵀMΦ − I| = 4.313e-15`（M-归一）。
  - 1-DOF `Steel01` 硬化杆（`E=100, Fy=1, b=0.1, m=1`）：弹性 `λ=100, ω=10`；屈服后（`t=1.5, u=0.06`）切线
    `bE=10` → `λ=10, ω=3.162278`；`eigen` 不改位移/轴力（`u=0.06, N=1.5`）。
- 完整数值与限制见 [`../specs/M7-01-integrators.md`](../specs/M7-01-integrators.md)、
  [`../specs/M7-02-eigen-modal.md`](../specs/M7-02-eigen-modal.md)。

## 16. `materials_boucwen_concrete04.js` · BoucWen 与 Concrete04 单轴材料（M7-03）

- **BoucWen**（`alpha=0.02, ko=1000, n=1, beta=gamma=0.5, Ao=1, deltaA=0.05, deltaNu=0.02, deltaEta=0.02`）
  单杆 `Truss` 40 步闭环位移控制：`peak σ=46.945879`、`min σ=-47.125582`、闭环滞回耗能 `∮σ dε = 0.095365`、
  末态 `σ=5.809e-2`（退化参数降低后续环强度/刚度；隐式后向 Euler + Newton，每步 1 次迭代收敛）。
- **Concrete04**（`fpc=-4, epsc0=-0.002, epscu=-0.02, Ec0=4000, ft=0.4, etu=0.001, beta=0.5`）18 步压–拉循环：
  受压峰值 `-4.000000`（理论 −4 @ `ε=-0.002`）、受拉峰值 `0.400000`、闭环滞回耗能 `0.009177`、末态 0。
- **纤维截面压弯**：`RectPatch Concrete04` + 2×`StraightLayer BoucWen`（`DispBeamColumn2D` Lobatto3）6 步位移控制
  （`ux 0.05→0.30`）：`base Rx 8.7284→32.0174`、`N_top -347.9697→-1188.5572`、`M_base -872.2697→-3207.7215`
  （审查修订后实跑；BoucWen Newton 固定初值 `z=0.01` 使纤维截面末位略变）。
- 验证：`tests/js/m7_materials.test.ts` 10 tests（两材料 golden 114+138 点桁架逐点应力、`Ao≠1` 初始切线/零应变步、
  Concrete04 峰前卸载切线、构造/校验、`FiberSection` `{kind}` 路径、JSON+二进制快照续算 max diff 0）；完整公式/
  参数/差异见 [`../specs/M7-03-materials-boucwen-concrete04.md`](../specs/M7-03-materials-boucwen-concrete04.md)。

## 16b. `modal_damping.js` · 模态阻尼 `modalDamping`（M7-08）

- **2-DOF 串链**（`k=100, m=1`；`ω1 = 6.180339887499`、`ω2 = 16.180339887499`）：模态隔离（初态 `u = φ1`、`ζ = [0.05, 0.37]`）`max|u−u_exact| = 6.862320e-5`、`max|q2| = 1.649e-14`；模态 2 隔离 `1.219334e-3 / max|q1| = 6.534e-14`；`O(dt²)` 误差 `1.611247e-4 / 4.028279e-5 / 1.007095e-5`（比值 `4.000 / 4.000`）。
- **与 Rayleigh 2 参数等价**（`αM = 0.613049516849971`、`βK = 1.304951685e-4`）：max`|Δ(u,v,a,R_free)|` Newmark `8.881784e-16`、HHT(0.9) `1.442402e-12`、TRBDF2 `1.044498e-12`、GA(ρ∞=0.8) `2.160050e-12`、GA(ρ∞=1.0) `8.881784e-16`。
- **四积分器衰减**（`ζ = [0.06, 0.03]`，1000 步）：`6.151534e-5 / 7.727971e-5 / 1.230521e-4 / 6.496207e-5`，`iterations ≤ 2`、`norms ≤ 7.4e-17`；`run(1)` 循环 vs `run(8)` 逐位 `0`。
- **GA 首步**：`a0 = [0.005645531, 0.029134662]`（`C v0 = [1.943545e-1, −1.291347e-1]`），与独立 2×2 参考 `4.337e-19 / 1.110e-16 / 1.421e-14`；去掉 `C v0` 项 `a1` 差 `9.742e-2`；**反力**：`max|R_free − (K u + M a + C v)| = 1.077e-14`、`max|C v| = 1.796368`、固定端 `R[0] = −46.3994`。
- **互斥 / 拒绝**：`rayleigh` ↔ `modalDamping` 后设置者生效（逐位一致）；`clearModalDamping()` 回默认无阻尼；模态生效期间 `toJSON`/`saveBinary` → `unimplemented`（消息含 `modal damping`），清除后 `toJSON` 逐位恢复、`saveBinary` 往返一致；`ExplicitDifference` → `badArgs`（`run(0)`/`run(1)`）；12 类错误码。
- **悬臂梁**（一致质量 12 自由 dof，`ω1 = 1.111898e-1`、`ω2 = 6.976037e-1`）：四积分器 modal vs Rayleigh ≤ `4.05e-14`；**Steel01** 屈服后重新 `modalDamping`（`ω = √10`）vs `αM = 2ζ√10` 差 `0.000e0`。
- 验证：`tests/js/m7_modal_damping.test.ts` 10 tests + Rust `m7_modal_damping.rs` 13；完整公式/限制见 [`../specs/M7-08-modal-damping.md`](../specs/M7-08-modal-damping.md)。

## 16c. `constraints_equal_dof_rigid_link.js` · `equalDOF` 与 `rigidLink` 约束（M7-09）

- **equalDOF 1D**（三节点串联 `A=2, E=1000, k=500`，`P=30`）：`m.equalDOF(n2, n3, [1])`（1-based dof 1 = `ux`）→ `u2 = u3 = 0.06`（无约束 `u3 = 0.12`）；单元 1–2 轴力 `30`、单元 2–3 `0`；`reactions()` = `[−30, +30（主节点约束力）, −30（从节点约束力）]`、`ΣR = −30 = −ΣP`；**主节点固定**（`equalDOF(n1, n2, [1])`）→ `u2 = 0`（逐位 0）、`u3 = 0.06`；**链** `2←3←4` → `u2 = u3 = u4 = 0.06`。
- **equalDOF 2D / 3D**：两层竖柱（`H = 10, EA = 8000, EI = 200000`，`P = 12`）全 dof `[1,2,3]` → `ux2 = ux3 = 4PH³/(39EI) = 0.0061538`、`rz2 = rz3 = −0.00023077`（顶端单元等转角剪切型变形）；部分 dof `[1]` → `ux = 7PH³/(48EI) = 0.00875`、`rz2 = −0.00075`、`rz3 = +0.000375`（全 dof 更刚）；3D 双柱 `equalDOF(n2, n4, [3])` + `Fz = −10` → `uz2 = uz4 = −0.01`、`R1z = R3z = +5`、`R2z = −5`、`R4z = +5`、`ΣRz = +10`。
- **rigidLink("bar")**：上下两柱（`H1=10, H2=5`，`P=27`）`rigidLink("bar", n2, n3)` → `ux3 = ux2 = 0.005`、`rz2 = −0.00075`、`rz3 = +0.0015`（**转动不约束**、各自独立）；从节点施加 `(15, −6)` → 经约束传到主节点 `ux = 0.025`、`uy = −0.0075`、`rz2 = −0.00375`，`R3 = (−15, +6)`、`R2 = (+15, −6)`、`R1 = (−15, +6)`、`ΣFx = −15`、`ΣFy = +6`。
- **rigidLink("beam")**：2D 偏心刚臂（主节点 2 `(0,10)`，从节点 3 `(2,11)`，`F = (10, 0)`）→ `ux2 = 0.0191667`、`rz2 = −0.003`、`ux3 = ux2 − Δy·rz2 = 0.0221667`、`uy3 = uy2 + Δx·rz2 = −0.006`（杠杆项）、`rz3 = rz2`；3D（`Δ = (1.2, −0.8, 0.6)`，6 分量荷载）→ `u3 = u2 + θ2 × Δ`、`θ3 = θ2`，且主节点位移 == 无约束模型施加静力等效荷载 `(F, M + Δ×F)`。
- **P-Delta**：`PDelta2D` 竖柱 + `equalDOF(n2, n3, [1,2,3])`（从节点加载）：轴向 −80 后侧向 1.0 × 8 步 → `ux = 3.0/(3EI/H³ + N/H) = 3/8.2 = 0.365854`，与无约束同模型逐分量一致。
- **错误 / 不支持**：`dofs` 0 越界 → `badArgs`（消息含 `1-based`、`1..=3`）；`NaN` → `nonFinite`；同一从 dof 重复约束（`equalDOF` 撞 `bar`）→ `badArgs`（`already constrained`）；`rigidLink("beam")` 在 `ndf=2` → `badArgs`（`rotational`）；`transient` `run(0)` → `unimplemented`（消息含 `rigidDiaphragm`/`equalDOF`/`rigidLink`）；`eigen` / `DisplacementControl` → `unimplemented`。
- **快照**：`toJSON()` 含 `equalDofs: [{master, slave, dofs}]`（0-based）/ `rigidLinks: [{type, master, slave}]`；`fromJSON(toJSON())` 逐字节一致；`saveBinary`/`loadBinary` 往返一致；2 步中途快照 → 恢复续 3 步 == 连续 5 步；旧快照（删去两字段）→ 空约束列表；畸形（未知 `type`）→ `badArgs`。
- 验证：`tests/js/m7_constraints.test.ts` 14 tests + Rust `m7_constraints.rs` 24；完整公式/校验/支持矩阵/限制见 [`../specs/M7-09-constraints-equal-dof-rigid-link.md`](../specs/M7-09-constraints-equal-dof-rigid-link.md)。

## 16d. `imposed_motion.js` · 规定节点位移时程（M7-10）

- **轴向杆支座沉降**（三节点两杆 `A=2, E=1000, k=500`，节点 1、3 `fix("ux")`，`m.imposedMotion({ node: n1, dof: 1, series: new LinearSeries({ factor: 0.01 }) })`，3 步）：`u1 = 0.03`、`u2 = 0.015`、`N1 = N2 = −7.5`（`−250δ`）、`R = [+7.5, 0, −7.5]`、`ΣR = 0`；`disp == dispCommit == series(t)`（`toJSON()` 核对）。两端固定单杆 `Constant(0.02)` → `N = −10`、`R = [+10, −10]`；非固定 dof 规定 `0.03` → `N = +15`、`R = [−15, +15]`；7 种 `LoadControl` 算法差 ≤`1e-10`。
- **悬臂梁支座转动 / 平动 / 转动沉降**（`H=10, EA=8000, EI=200000`）：`Trig(period=4, factor=0.01)` 支座转动 t=1 → `θ=0.01`、`u2 = [−0.1, 0, 0.01]`（刚体转动）、`N = 0`、反力 0；`Path` 平动 t=1 → `u2 = [0.02, 0, 0]`、反力 0；`Trig(tEnd=2)` 窗口外 t=3,4 → 0；两端平动固定、节点 2 转动自由，`Path` 转动沉降 `θ=0.01` → `θ2 = −0.005`、`R = [−60, 0, 600, 60, 0, 0]`（`M = 3EIθ/L = 600`、`V = 3EIθ/L² = 60`、`ΣMz(0) = 0`）；梁轴向沉降 `δ=0.001` → `R1y = +0.8`、`R2y = −0.8`；同节点 `ux=0.01 + rz=0.004` → `u2 = [−0.03, 0, 0.004]`，与单 dof 叠加一致。
- **P-Delta**（`A=10, E=30000, I=100, H=100`，轴压 80，顶节点 `ux=0.02`）：`uy2 = −0.0266667`、`R2x = 8.2·0.02 = 0.164`、`R1x = −0.164`、`R1y = +80`、`R2y = 0`；与静力等效侧向荷载 `Fx = 0.164` 的位移对照一致。
- **Steel01 `Path` 循环**（`Fy=1, E=1000, b=0.02`，A=1，三角循环 ±0.008 16 步）：每步 `N = σ_Steel01`（与独立单轴参考 `max|ΔN| = 0.000e+0`）、峰值 `|σ| = 1.02`（屈服）、卸载反向；两杆串联 + 固定端支座循环（自由节点）：`u2 = u3/2`、`N1 = N2`、`KrylovNewton` / `NewtonLineSearch` 与 `NewtonRaphson` 峰值/末态一致。
- **多 imposedMotion / Constant / t=0**：4 节点链节点 1 固定 `0.01t` + 节点 4（非固定 dof）`0.04t` → `u = [0.01, 0.02, 0.03, 0.04]`、`N = 5`、`R = [−5, 0, 0, +5]`；`Path` 首值 `0.01` 创建即 `disp = dispCommit = 0.01`（不求解、反力 0），t=1 → `0.02`；`Constant(0.02)` 创建即 `u1 = 0.02`，首步 `u2 = 0.01`、`N = −5`、`R = [5, 0, −5]`。
- **错误 / 不支持**：`dof` 1-based：`0` / `ndf+1` / `1.5` / 字符串 / 布尔 / `null` → `badArgs`（消息含 `1-based`、`1..=ndf`）；`NaN` → `nonFinite`；未知键 / 缺键 / 裸句柄 / 非法 series → `badArgs`；被 `equalDOF` 约束的从 dof → `badArgs`（`already constrained`）；模型有约束 → `unimplemented`；`transient run(0)` / `DC` / `ArcLength` / `MinUnbalDispNorm` / `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（消息含 `imposedMotion`），失败不改状态。
- **快照 / recorder**：`toJSON()` 含 `imposedMotions: [{node, dof(0-based), series}]`；`fromJSON(toJSON())` 逐字节；`saveBinary`/`loadBinary` 往返；2 步中途快照（JSON/二进制）→ 恢复续 3 步 == 连续 5 步；旧快照（删字段）→ 空列表；畸形（未知 series type / dof 越界）→ `badArgs`；`recorder`/`envelopeRecorder` 逐步记录（`times = [1..5]`、包络极值/首达时刻与历史一致）。
- 验证：`tests/js/m7_imposed_motion.test.ts` 16 tests + Rust `m7_imposed_motion.rs` 20；完整公式/校验/支持矩阵/限制见 [`../specs/M7-10-imposed-motion.md`](../specs/M7-10-imposed-motion.md)。

## 16e. `two_node_link.js` · `TwoNodeLink` 两节点连接单元（M7-11）

- **2D 三槽解析**（`E=[1000,500,300]`、`orientation=[0.6,0.8]`、`F=[1.2,−0.6,0.3]`）：`bd = [0.00024, −0.00264, 0.001]`、`bf = [0.24, −1.32, 0.3]`、`u2 = [0.002256, −0.001392, 0.001]`、`force = [−1.2, 0.6, −0.3, 1.2, −0.6, 0.3]`。
- **45° 解耦**（`orientation=[1,1]`、`k=[100,200]`）：`d = [1/(100√2), −1/(200√2)]`、`K00=K11=150`、`K01=−50`；默认方向 `(3,4)→(0,0)` → `bd = [−0.022, −0.002]`。
- **null 槽位 / 平行 / 等效 Truss**：`[null, 200, 300]` → `bf = [0, 2, 0.6]`、`u2 = [0, 0.01, 0.002]`（空槽 `basicDeformation` 保留几何投影）；槽 0 空 `axialForce` → `unimplemented`；两平行单元 `u2 = [0.01, 0.03]`；等效 Truss 5 步位移/轴力/杆端力逐位一致（`N = 10s`）。
- **3D 6 槽 + vecxz**：`x=(0,0,1), vecxz=(−1,0,0)` → `bf = [3, 2, −1, 0.6, 0.5, −0.4]`、`u = [1/300, 0.01, 0.03, 0.4/600, 0.001, 0.0015]`；缺省方向 `x=(0,0.6,0.8), vecxz=[0,0,1]` → `bd = [0.036, −0.005, 0.0006667]`。
- **Steel01 循环**（`Fy=2, E=100, b=0.05`，9 步 DC）：与等效 Truss Steel01 轴力逐位一致（序列 `1, 2, 2.05, 1.05, −0.95, −1.95, −0.95, 1.05, 2.15`）。
- **分析路径**：LoadControl 7 算法、DC 6 非线性算法、ArcLength 3 步 `N=6`、MinUnbal 3 步 `N=P(t)`；时程 Newmark 自由振动 `max|u−cos(10t)| = 1.003e-3`；eigen `λ=100, ω=10`；recorder/envelope `absMax=3`。
- **校验 / 快照**：未知键 / `i==j` / 空或全 null / `NaN` orientation / 零 orientation / 2D vecxz / 3D vecxz 平行（含 3D 缺省方向沿 z + 缺省 vecxz）→ `badArgs`/`nonFinite`；Steel01 第 4 步快照 → JSON/二进制恢复续算 == 连续 9 步（逐字节）；畸形快照（缺节点、空槽 state 非零）→ `badArgs`。
- 验证：`tests/js/m7_two_node_link.test.ts` 12 tests + Rust `m7_two_node_link.rs` 22（golden 8 协议，含非重合 2D/3D 显式 `-shearDist 1.0`；等价 OpenSees 零长度弹簧语义）；完整公式/校验/支持矩阵/限制见 [`../specs/M7-11-two-node-link.md`](../specs/M7-11-two-node-link.md)。

## 16f. `recorder_sampling.js` · recorder 采样定时器 `every`（M7-12）

- **采样语义**：2D 悬臂梁 10 步 `every=1` 参考 vs `every=2/3/20` recorder 与 `every=2/3/20` envelopeRecorder：采样点 == 参考序列按 `[k-1,2k-1,…]` 过滤（`Object.is` 逐位一致）；`every=2 → [2,4,6,8,10]`、`every=3 → [3,6,9]`；`every=20 > 步数` → 空样本、envelope `count=0` 且六 getter `NaN`；单元分量 `basicForce[2]` `every=2` 同样过滤；Envelope 极值/首达时刻与采样点手算一致。
- **相位 / `run(1)` vs `run(n)` / 校验**：`rec.every` / `rec.stepsSinceRecord` / `env.every` / `env.stepsSinceRecord` 反映相位；`run(1)×7 == run(7)`（JSON 字节一致）；`every` `0`/`-1`/`1.5`/`"2"`/`true`/`2^32` → `badArgs`（消息含 `every`），`NaN`/`±Infinity` → `nonFinite`，`null` 默认 1；未知键仍 `badArgs`。
- **快照相位**：连续 6 步 vs cut=1..5（奇/偶中途）`toJSON`/`saveBinary` → 恢复续跑：`every`/`stepsSinceRecord` 保留（`cut % every`）、JSON 往返 / 二进制往返逐字节一致、恢复续跑 `toJSON()` 与二进制 == 连续运行；旧快照（删 `every`/`stepsSinceRecord`）按 1/0 兼容且重发逐字节一致；畸形快照（`every=0` / `phase>=every` / `every=1.5`）→ `badArgs`。
- 验证：`tests/js/m7_recorder_sampling.test.ts` 13 tests + Rust `m7_recorder_sampling.rs` 17；示例 `24/24 checks`；完整语义/字段/校验见 [`../specs/M7-12-recorder-sampling.md`](../specs/M7-12-recorder-sampling.md)。

## 16g. `vector_recorder.js` · 多节点/多自由度向量 recorder（M7-13）

- **布局 / 宽度**：2D 三节点悬臂梁（2 单元，`ElasticBeamColumn2D`）10 步，`m.recorder({ nodes: [n2, n3], dofs: [1, 2], response: "disp" })` → `width = 2×2 = 4`、`values().length = 10×4 = 40`、`times` 10 个；通道 `c = node_idx*dofs.len() + dof_idx`，第 s 样本第 c 通道 = `values[s*width + c]`；4 通道逐一与对应标量 recorder `Object.is` 逐位一致；非排序 `nodes=[n3,n2], dofs=[2,1]` 通道顺序保持输入顺序；重复 `nodes=[n3,n3], dofs=[2,2]` → 4 个相同通道；`n1` 固定 → 通道 2/3 为 0。
- **四响应 / every**：时程（Newmark 8 步）`disp`/`vel`/`accel`/`reaction` 向量 4 通道均与标量逐位一致且非零；静力 `every=2` → `times=[2,4,6,8,10]`、`every=3` → `[3,6,9]`、`every=20 > 步数` → 空样本（相位 10）；`values == filterVector(every=1)` 逐位；向量 `every=2` 通道 3 与标量 `every=2` 逐位一致。
- **快照**：`spec = {kind:"nodeSet", nodes:[2,3], dofs:[0,1], response:"disp"}`；连续 6 步 vs cut=1..5（奇/偶）静态 `every=2` 与连续 6 步 transient `every=2`（disp/accel）→ `toJSON`/`saveBinary` 往返逐字节、恢复续算与连续运行逐字节一致、相位 `cut % 2`；畸形 JSON（空 nodes / 缺 dofs / 越界 / 非整数 / 未知 response / 长度不符 / 未知键 / envelope nodeSet）→ `badArgs`；旧标量快照（删 `every`/`stepsSinceRecord`）默认 1/0 重发逐字节。
- **校验 / toCSV**：缺/空/非数组/非 Node 句柄/越界/0/小数/字符串/`NaN`/`Infinity`/混用键/未知键/非法 `every` → `badArgs`/`nonFinite` 且不追加；`envelopeRecorder({nodes,dofs})` → `badArgs`（含 `envelopeRecorder`/`nodeSet`）；`toCSV()` `width=4` → 表头 `time,c0,c1,c2,c3` + 每样本 5 列，`width=1` 保持 `time,value`。
- 验证：`tests/js/m7_recorder_vector.test.ts` 16 tests + Rust `m7_recorder_vector.rs` 13；示例 `34/34 checks`；完整语义/布局/校验见 [`../specs/M7-13-vector-recorder.md`](../specs/M7-13-vector-recorder.md)。

## 16h. `corotational_beam.js` · `CorotationalBeam2D` 共旋弹性梁（M7-14）

- **小变形极限 / Linear**：4 工况（端力/端弯矩/斜梁组合/轴向）vs `ElasticBeamColumn2D` `max rel ≤ 1e-9`；`Linear` 一步 = `uy = −PL³/(3EI) = −1.111110`；`m.addCorotBeam2d(i,j,A,E,I,rho,consistent)` 与 `new CorotationalBeam2D + addElement` 等价。
- **大变形 / 对拍**：端力 `Fy=−50`（4 步）`u2=[−0.15288741,−5.54426877,−0.08320593]`、`bf=[2.77210877,4992.35562934,0]`；`Fy=−400`（8 步）`u_tip/L=0.3971`、`N=158.765`；端弯矩 90° 弯卷（20 步）`θ=π/2`、`u2=[−29.28932188,70.71067812]`；斜梁组合荷载 8 步；加载→卸载可逆（残余 `<1e-10`）；两单元链 8 步；竖柱 `P=−300, H=40`：Corot `ux=6.628240` vs PΔ `6.666667`（+0.58%）/ Linear `4.444444`，几何轴压缩短 `uy=−0.319`。
- **刚体 / 切线**：刚体 30°/90°/150° + 大平移 `max |force| < 1e-8`；切线 FD `max rel ≤ 1e-6`、对称 `< 1e-8`。
- **静力 / 质量时程**：LoadControl 7 算法 / DC 6 算法 / ArcLength / MinUnbalDispNorm；一致质量 `λ₁=3.744057646126`；时程 5 积分器（Newmark/HHT/TRBDF2/GeneralizedAlpha + ExplicitDifference 集中质量）、大变形 Newmark（`u0=−20`）、modalDamping（包络 `< 0.5×` 无阻尼）、responseSpectrum（2 模态 SRSS）。
- **recorder / 校验 / 快照**：`basicForce[1]`/`basicDeformation[1]`/`axialForce` 逐位、envelope、`m.element(1)` 查询；校验错误（未知键/`A=0`/NaN/`i==j`/重合/`rho<0`/ndm 不符）失败不改状态；JSON/binary 往返逐字节、大变形第 4 步恢复续算 4 步 == 连续 8 步、旧快照兼容、畸形快照 → `badArgs`。
- 验证：`tests/js/m7_corot_beam2d.test.ts` 10 tests + Rust `m7_corot_beam2d.rs` 17（+ 单元 4；golden 7 协议 / 65 步 `max|diff|=8.527e-11`）；示例 `31/31 checks`；完整公式/约定/支持矩阵/限制见 [`../specs/M7-14-corot-beam2d.md`](../specs/M7-14-corot-beam2d.md)。

## 16i. `penalty_constraints.js` · Penalty 罚函数约束法（M7-15）

- **α 扫描 / 对照**：equalDOF 1D（`k=500, P=30`）变换法 `u2=u3=1.2`；罚函数 `α=1e4/1e6/1e8` → `|g| = 2.993e-3 / 3.000e-5 / 3.000e-7`（误差比 `99.75 / 100.10`，`∝1/α`）；`α=1e8` 位移相对差 `2.50e-7`；`α·g` 与变换法约束力一致；缺省 `alpha=1e8`；主节点固定；链 2←3←4。
- **2D/3D 与刚体运动学**：equalDOF 2D 全 dof `max rel = 2.00e-7`；3D 双柱 `1.31e-8`；bar 2D `1.31e-8`（转动自由）；beam 2D `2.32e-8`（杠杆项 `α·g_k =` 从节点外载）；beam 3D `9.44e-8`（6 约束、杠杆项、平衡）。
- **静力路径**：`LoadControl` Linear/NewtonRaphson/Broyden 与变换法 `≤1e-6`；`DisplacementControl` `u2=0.4`、`t=1/3`、`u3=0.4000001`、`ΣR=−10`；`ArcLength` `t=5.892556e-2`、`‖Δu‖₂=0.1`；失败步回滚 `toJSON()` 逐字节。
- **校验 / 混用 / 不支持**：未知 method、`alpha<=0`、`NaN`/`Inf`、transform 带 alpha、非对象/数组/多余实参 → `badArgs`/`nonFinite` 且状态不变；与变换法/`rigidDiaphragm` 混用 → `badArgs`（`cannot mix`）；transient（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（消息含 `penalty`）。
- **快照**：penalty 条目 `method:"penalty"` + `alpha`；transform 条目字节不变（无字段）；JSON/二进制往返逐字节；2 步中途恢复续 3 步 == 连续 5 步；旧快照空约束兼容；畸形快照 → `badArgs`。
- 验证：`tests/js/m7_penalty_constraints.test.ts` 16 tests + Rust `m7_penalty_constraints.rs` 26；示例 **54/54 checks**；完整公式/支持矩阵/建议见 [`../specs/M7-15-penalty-constraints.md`](../specs/M7-15-penalty-constraints.md)。

## 16j. `recorder_file_sink.js` · recorder 文件 sink（M7-16）

- **初文件 / 每 run 刷新**：2D 悬臂梁（`ElasticBeamColumn2D`）5 步，scalar/vector/text/`every=2`/元素字段 recorder 带 `sink`（Node 入口）→ 创建时初文件仅表头（`time,value\n` / 向量 `time,c0,c1\n`，已存在文件被覆盖）；每次 `Analysis.run()` 成功后文件 == `rec.toCSV()`（完整覆盖写、随样本增长；磁盘行与 `times()/values()` `Object.is` 一致；向量多列 5 列；`every=2` 仅第 2/4 步）；多 sink 独立。
- **transient / run(0) / flushSink**：Newmark 4 步文件 == `toCSV()`（times 0.02..0.08）；`run(0)` 成功且内容不变；`clear()` 不改文件、`flushSink()` 写回仅表头；无 sink recorder `flushSink()` 为 no-op（`undefined`）。
- **错误路径**：非法 sink（类型/空 path/非字符串 path/未知键/`format` 非 `csv`|`text`）→ `FeaError("badArgs")` 且不创建 recorder；`envelopeRecorder` + sink → `badArgs` 且不追加；目录不存在 → 原始 Node `ENOENT`（recorder 已创建但 sink 未登记）；`run` 抛错（`convergence`）不刷新、状态不变、后续成功 run 恢复；刷新写失败 → 原始 `ENOENT`（`run` 已推进、`rec.length=2`）。
- **快照 / 浏览器入口 / d.ts**：`toJSON()`/`saveBinary()` 不含 `sink` 或路径；`fromJSON`/`loadBinary` 往返逐字节、恢复模型 run 不写原文件、原模型仍刷新；`dist/fea.js` 含拦截消息且无 `node:fs`/`writeFileSync`，`dist/index.js` 含 `node:fs`/`writeFileSync`/`flushSink`；d.ts 含 `RecorderSink`/`sink?: RecorderSink`/`flushSink(): void`。
- 验证：`tests/js/m7_recorder_file_sink.test.ts` 17 tests（Rust 未改 654）；示例 **34/34 checks**；全部写 `os.tmpdir()` 临时目录并清理；完整语义/错误/偏差见 [`../specs/M7-16-recorder-file-sink.md`](../specs/M7-16-recorder-file-sink.md)。

## 17. 这些数字怎么来的

- `oracle/cases/L1_*.py`、`oracle/cases/M7_materials_*.py` 用 OpenSeesPy 3.8.0 建同一个模型 → `oracle/gen.py` 写出 `tests/golden/*.json`（仅开发机，不入发布物）。
- Rust 集成测试 `crates/feajs-api/tests/l1_*.rs` 与 JS 测试 `tests/js/l1_*.test.ts`（`pnpm test` / vitest）都读同一份 golden 做断言。
- 每条 golden 都带 `tolerance: { rtol, atol }` 与 `oracle: "openseespy 3.8.0"`。
