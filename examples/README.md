# fea.js examples

可运行示例（ESM，`import ... from "fea.js"`）。每个示例都有对应的 golden 对拍测试。

| 文件 | 内容 | 测试 | golden |
|---|---|---|---|
| [`example1_1.js`](example1_1.js) | Example 1.1 · 2D 三杆桁架（`ndm=2, ndf=2`），单步线弹性静力 | `tests/js/l1_example1_1.test.ts` | `tests/golden/L1_example1_1.json` |
| [`truss_3d.js`](truss_3d.js) | 3D 三脚架桁架（`ndm=3, ndf=3`），单步线弹性静力 | `tests/js/l1_truss_3d.test.ts` | `tests/golden/L1_truss_3d.json` |
| [`multistep_loadcontrol.js`](multistep_loadcontrol.js) | 多步 LoadControl：`LinearSeries`（默认）/ `ConstantSeries` / `LinearSeries({factor})` 时间序列 | `tests/js/l1_multistep.test.ts` | `tests/golden/L1_multistep.json` |
| [`queries.js`](queries.js) | 查询类 API：`n.isFixed()` · `m.systemMatrix()` · `e.force()` | `tests/js/l1_queries.test.ts` | —（解析值 + golden 反力） |
| [`cantilever_beam2d.js`](cantilever_beam2d.js) | **M2** · `ElasticBeamColumn2D` + `Linear2D`：2D 悬臂梁（`ndm=2, ndf=3`），`PL³/3EI` 闭合解 | `tests/js/l2_beam2d.test.ts` | `tests/golden/L2_beam2d.json` |
| [`steel01_bar.js`](steel01_bar.js) | **M2-02** · `Steel01` + `NewtonRaphson`：单杆 5 步拉伸（弹性 → 屈服 → 硬化），迭代次数对 OpenSees | `tests/js/l2_steel01.test.ts` | `tests/golden/L2_steel01.json` |
| [`moment_curvature.js`](moment_curvature.js) | **M2-03** · `FiberSection`(Concrete01+Steel01) + `ZeroLengthSection` + `DisplacementControl`：轴压 −100 后 30 步弯矩–曲率（κ→6e-4） | `tests/js/l2_moment_curvature.test.ts` | `tests/golden/L2_moment_curvature.json` |
| [`pushover_column.js`](pushover_column.js) | **M2-04** · `DispBeamColumn2D`(纤维截面 Concrete01+Steel01, `Lobatto` 5) + `DisplacementControl`：纤维柱侧向 pushover 80 步（ux→4.0） | `tests/js/l2_pushover.test.ts` | `tests/golden/L2_pushover.json` |
| [`force_beam_pushover.js`](force_beam_pushover.js) | **M2-05b** · `ForceBeamColumn2D`（力法纤维梁，Steel01 截面，`Lobatto` 5）+ `DisplacementControl`：全钢柱侧向 pushover 80 步（ux→4.0） | `tests/js/l2_force_beam.test.ts` | `tests/golden/L2_force_beam.json` |
| [`pdelta_column.js`](pdelta_column.js) | **M2-05b** · `PDelta2D` 几何变换：`Linear2D` vs `PDelta2D` 竖柱侧移对照（放大比 `9/8.2 = 1.097561`） | `tests/js/l2_pdelta.test.ts` | `tests/golden/L2_pdelta.json` |
| [`beam3d_frame.js`](beam3d_frame.js) | **M2-06** · `ElasticBeamColumn3D` + `Linear3D`（vecxz）：3 杆 3D 刚架（柱 + 两梁），节点位移 / 反力 / 杆端力 | `tests/js/l2_beam3d.test.ts` | `tests/golden/L2_beam3d.json` |
| [`concrete02_cycle.js`](concrete02_cycle.js) | **M2-05c** · `Concrete02`：单杆桁架位移控制循环（受拉软化 → 受压 → 卸载过零 → 拉死 → 再加载），76 步 | `tests/js/l2_concrete02.test.ts` | `tests/golden/L2_concrete02.json` |
| [`sdof_newmark.js`](sdof_newmark.js) | **M3-01** · SDOF 时程：`Newmark(0.5,0.25)` + `Node.mass` + `Model.rayleigh({ alphaM })`（恒载 F=1，dt=0.05，200 步） | `tests/js/l3_newmark.test.ts` | `tests/golden/L3_newmark.json` |
| [`beam2d_mass_newmark.js`](beam2d_mass_newmark.js) | **M3-02** · 悬臂梁时程：`ElasticBeamColumn2D({ rho })` 集中 / 一致质量 + Newmark（dt=0.05，10 步） | `tests/js/l3_element_mass.test.ts` | `tests/golden/L3_element_mass.json` |
| [`uniform_excitation.js`](uniform_excitation.js) | **M3-03** · 地震动激励：`uniformExcitation` + `Path` / `Trig`（SDOF，dt=0.05，12 步） | `tests/js/l3_excitation.test.ts` | `tests/golden/L3_excitation.json` |
| [`diagnostics_recorder.js`](diagnostics_recorder.js) | **M3-04** · 诊断（`a.iterations()` / `a.testNorms()` / `a.time`）· `m.recorder(...)`（disp / vel / axialForce，`toCSV()`）· `m.massMatrix()` | `tests/js/l3_diagnostics.test.ts` | —（解析值） |
| [`hht_trbdf2_rayleigh.js`](hht_trbdf2_rayleigh.js) | **M3-05** · 积分器对比：`HHT({ alpha: 0.9 })` / `TRBDF2()` vs `Newmark()` + Rayleigh 4 项（αM / βK / βKinit / βKcomm；SDOF，dt=0.05，40 步） | `tests/js/l3_integrators.test.ts` | `tests/golden/L3_integrators.json` |
| [`envelope_export.js`](envelope_export.js) | **M3-06** · `envelopeRecorder`（`max/min/absMax` + 首次时刻，节点 & 单元轴力）+ 二进制矩阵导出 `systemMatrix({ binary: true })` / `massMatrix({ binary: true })`（ArrayBuffer，COO） | `tests/js/l3_envelope_export.test.ts` | —（字节布局自洽） |
| [`element_mass_3d_fiber.js`](element_mass_3d_fiber.js) | **M3-07** · 单元质量补全：`ElasticBeamColumn3D` 悬臂（`rho` 集中 / 一致首步表）+ 纤维梁 `DispBeamColumn2D` / `ForceBeamColumn2D`（`rho` 集中 / 一致，响应一致） | `tests/js/l3_element_mass_completion.test.ts` | `tests/golden/L3_element_mass_completion.json` |
| [`example6_1_solid_beam.js`](example6_1_solid_beam.js) | **M4-01** · Example 6.1 · 2D 实体简支梁：`FourNodeQuad`（8×2，`PlaneStrain`）+ `ElasticIsotropic` + `ConstantSeries` 节点荷载 | `tests/js/l4_continuum_2d.test.ts` | `tests/golden/L4_continuum_2d.json` |
| [`continuum_eleload.js`](continuum_eleload.js) | **M4-01** · 2D 连续体 `eleLoad`（quad `bodyForce` + tri31 `surfaceLoad`）+ `stress()/strain()` | `tests/js/l4_continuum_2d.test.ts` | `tests/golden/L4_continuum_2d.json` |
| [`example8_1_brick_cantilever.js`](example8_1_brick_cantilever.js) | **M4-02** · Example 8.1 · 3D 砖悬臂：`Brick`（2×2×6）+ `ElasticIsotropic` + `LinearSeries` 5 步 | `tests/js/l4_continuum_3d.test.ts` | `tests/golden/L4_continuum_3d.json` |
| [`continuum_3d_eleload.js`](continuum_3d_eleload.js) | **M4-02** · 3D 连续体 `eleLoad`（SSPbrick `bodyForce` + SSPquad `surfaceLoad edge` + Brick `surfaceLoad face`）+ `stress()/strain()` | `tests/js/l4_continuum_3d.test.ts` | `tests/golden/L4_continuum_3d.json` |
| [`example7_1_shell.js`](example7_1_shell.js) | **M4-03** · Example 7.1 · 3D 曲面壳屋顶：`ShellMITC4`（8×2，27 节点 / 16 单元）+ `ElasticMembranePlateSection` + `LinearSeries` 5 步 | `tests/js/l4_shell.test.ts` | `tests/golden/L4_shell.json` |
| [`shell_wall_diaphragm.js`](shell_wall_diaphragm.js) | **M4-03** · 壳剪力墙 + `rigidDiaphragm`（direction=2，xz 平面）：顶层 3 节点刚性隔板，主从位移关系与反力平衡 | `tests/js/l4_shell_wall.test.ts` | `tests/golden/L4_shell.json` |
| [`js_material_damper.js`](js_material_damper.js) | **M6-01** · `registerUniaxialMaterial`：JS class 自定义单轴材料 `MyDamper`（弹性-理想塑性）→ `Truss` 循环 5 步对照解析 + `FiberSection`/`DispBeamColumn2D` 悬臂 pushover 10 步 | `tests/js/m6_js_material.test.ts` | —（解析值） |
| [`save_restore_pushover.js`](save_restore_pushover.js) | **M6.5** · save / restore：同一非线性纤维柱 pushover（`Concrete02`+`Steel01` 纤维截面 + `DispBeamColumn2D` Lobatto 5）连续 10 步 vs 第 5 步后 `toJSON/fromJSON` 与 `saveBinary/loadBinary` 恢复续 5 步；打印快照规模、往返一致性与 max diff | `tests/js/m6_5_save_restore.test.ts` | —（与连续路径对比） |
| [`arc_length_pushover.js`](arc_length_pushover.js) | **M7-01** · `ArcLength`（位移范数 `‖Δu‖₂=Δs`）软化路径 pushover：Concrete01 受压软化桁架（L=10, A=2）15 步越过峰值 `t=8 @ u=-0.02`（采样峰值步 7 `t=7.961111`、末步 `7.027778`）+ 与 `DisplacementControl` 同 u 对照 `max |Δt| = 8.882e-16` + `MinUnbalDispNorm` 上升段 8 步自适应 Δλ | `tests/js/m7_integrators.test.ts` | —（解析平衡路径） |
| [`modal_analysis.js`](modal_analysis.js) | **M7-02** · `eigen` 模态分析：2D 悬臂梁（8 单元 `ElasticBeamColumn2D` 一致质量）前 3 阶 `λ/ω/f/T` + Euler–Bernoulli 理论对照（一阶 ω 相对误差 2.08e-6）+ 振型摘要 + 残差 `9.43e-13` / `ΦᵀMΦ−I` `4.31e-15` + Steel01 屈服前后切线频率 λ 100→10 | `tests/js/m7_eigen.test.ts` | —（解析 / 理论） |
| [`response_spectrum.js`](response_spectrum.js) | **M7-06** · `responseSpectrum` 反应谱分析：3 层剪切型框架（串联弹簧-质量 k=1000/m=1，Truss 等效，`numModes=3`）+ 设计谱 `[[0,0.3],[0.1,0.8],[0.5,0.5],[2.0,0.1]]` → 模态 T/Γ/M_eff/ratio/Sa/Sd/V + SRSS/CQC 顶层位移/基底剪力/`massRatioSum` + 独立手算对照；1-DOF `u=Sd`、`V=m·Sa`；11/11 checks | `tests/js/m7_response_spectrum.test.ts` | —（解析 / 独立手算） |
| [`materials_boucwen_concrete04.js`](materials_boucwen_concrete04.js) | **M7-03** · `BoucWen`（Bouc–Wen–Baber–Noori 光滑滞回 + 退化，40 步闭环）与 `Concrete04`（Popovics + Karsan–Jirsa + 指数受拉，18 步循环）；纤维截面压弯（`RectPatch Concrete04 + 2×StraightLayer BoucWen` + `DispBeamColumn2D` Lobatto3，6 步） | —（解析/能量） | —（解析） |
| [`advanced_algorithms.js`](advanced_algorithms.js) | **M7-04** · 四种静力收敛算法：Concrete01 软化桁架 `LoadControl 0.5×8` 下 `NewtonRaphson` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` 迭代数与末态对照（与 Newton 差 ≤`1e-14`）；BoucWen `n=10` 单步 `P=970` 展示 `KrylovNewton` 9 次 < Newton 10 次（`maxIter=9` 时 Newton 失败并回滚、Krylov 成功）；`ArcLength` 仅支持 `NewtonRaphson`/`ModifiedNewton`：2-DOF Steel01 `Δs=0.1×8` 逐步约束误差 ≤`1e-12`、四种新算法 + `ArcLength` → `badArgs` | `tests/js/m7_algorithms.test.ts` | —（与 Newton 对照） |
| [`transient_integrators.js`](transient_integrators.js) | **M7-05** · 时程积分器：SDOF 自由振动 `Newmark` / `GeneralizedAlpha(ρ∞=1, 0.8, 0)` / `ExplicitDifference` 解析误差、能量漂移与 `ρ∞=0` 高频耗散；阶跃受迫解析；2-DOF 链 + Rayleigh 4 项 `GA(ρ∞=1)` vs Newmark；显式稳定 `dt=0.05` / 超临界 `dt=0.3` 爆炸 / 一致质量、`betaK`、零质量 `badArgs` 拒绝（`16/16 checks`） | —（解析/交叉验证） | —（解析） |
| [`recorders_snapshot.js`](recorders_snapshot.js) | **M7-07** · recorder 单元字段/分量与快照保留历史：2D 悬臂梁 `ElasticBeamColumn2D`（节点 disp/reaction、`axialForce`、`basicForce`/`basicDeformation` 分量 + Envelope）与 2D `FourNodeQuad`（`stress`/`strain` 分量 + Envelope）；连续 4 步 vs 第 2 步 `toJSON`/`saveBinary` 恢复续 2 步逐字节一致、记录与查询逐位一致、包络与历史一致（`35/35 checks`） | `tests/js/m7_recorders.test.ts` | —（与连续路径/查询对照） |
| [`modal_damping.js`](modal_damping.js) | **M7-08** · `modalDamping({ ratios: [[mode, zeta], ...] })`（`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`）：2-DOF 链解析（模态隔离 `max|q_其他|≈1e-14`、衰减包络、O(dt²) 误差比 4.000）+ 与 Rayleigh 2 参数等价（Newmark / HHT / TRBDF2 / GA(ρ∞=0.8/1)，max diff ≤2.2e-12）+ 四积分器衰减/iterations/norms + `run(1)` 循环 vs `run(n)`（差 0）+ GA 首步 `a0 = M⁻¹(P0 − C v0 − f_int(u0))` 与反力含 `C v` + 互斥/`clearModalDamping`/快照拒绝/Explicit 拒绝/错误码 + 悬臂梁一致质量 + Steel01 屈服后重新 `modalDamping`（新切线 `ω=√10`，与 `αM=2ζ√10` 等价）；`46/46 checks` | `tests/js/m7_modal_damping.test.ts` | —（解析 / Rayleigh 等价 / 独立参考） |
| [`constraints_equal_dof_rigid_link.js`](constraints_equal_dof_rigid_link.js) | **M7-09** · `equalDOF` 与 `rigidLink("bar"` / `"beam")`：equalDOF 1D 串联/主固定/链 + 2D 全 dof（`4PH³/(39EI)=0.0061538`）vs 部分 dof（`7PH³/(48EI)=0.00875`）+ 3D 双柱轴向并联；rigidLink bar 平动相等 + 转动独立（`rz2=−0.00075` / `rz3=+0.0015`）+ 从节点加载传递 + 反力平衡；beam 2D 偏心杠杆项（`ux2=0.0191667`、`ux3=0.0221667`、`uy3=−0.006`）+ 3D 刚体运动学 `u_s = u_m + θ_m × Δx` + 静力等效荷载对照；P-Delta `ux = 3/8.2`；校验错误（1-based / `NaN` → nonFinite / 冲突 / `beam+ndf=2`）与不支持路径（transient / eigen / DC → `unimplemented`）；快照往返/续算逐字节 + 旧快照兼容 + 畸形 `badArgs`；`35/35 checks` | `tests/js/m7_constraints.test.ts` | —（解析 / 刚体运动学 / 静力等效） |
| [`imposed_motion.js`](imposed_motion.js) | **M7-10** · `imposedMotion`（规定节点位移时程 / 支座位移，静力 `LoadControl`）：轴向杆支座沉降（`u1=0.03`、`u2=0.015`、`N=−7.5`、`R=[+7.5,0,−7.5]`、`ΣR=0`、`disp==dispCommit`）；悬臂梁支座转动（`Trig` 刚体运动 `u2=[−0.1,0,0.01]`、内力/反力 0）/ 平动（`Path`）/ 转动沉降（`θ2=−0.005`、`M=600`、`V=60`）；P-Delta 顶节点规定位移（`R2x=0.164=8.2δ`、与等效荷载对照）；Steel01 `Path` 循环（与独立材料参考 `max|ΔN|=0.000e+0`、峰值 `|σ|=1.02`、屈服反向）；多 imposedMotion（固定+非固定 4 节点链 `u=[0.01..0.04]`）/ `Constant` 阶跃 / `Path` 首值 t=0；校验错误（1-based / `NaN` nonFinite / 约束冲突 / 约束共存 / 未知键）与不支持路径（`transient run(0)` / `DC` / `ArcLength` / `MinUnbal` / `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`）；快照往返/续算/旧快照/畸形/recorder+envelope；`34/34 checks` | `tests/js/m7_imposed_motion.test.ts` | —（解析 / 独立材料参考 / 静力等效） |
| [`two_node_link.js`](two_node_link.js) | **M7-11** · `TwoNodeLink` 两节点连接单元（2D/3D，局部方向单轴材料槽位，`null` 不耦合）：2D 轴向/剪切/转动三槽解析（`bd=[0.00024,−0.00264,0.001]`、`bf=[0.24,−1.32,0.3]`）、45° `orientation` 解耦（`K00=K11=150, K01=−50`）、默认方向、`null` 槽位/平行单元/等效 `Truss` 逐位；3D 6 槽 + `vecxz`（`bf=[3,2,−1,0.6,0.5,−0.4]`）与缺省方向；Steel01 循环对等效 `Truss`（轴力序列 `1, 2, 2.05, 1.05, −0.95, −1.95, −0.95, 1.05, 2.15`）；LoadControl 7 算法 / DC 6 算法 / ArcLength / MinUnbalDispNorm、时程 Newmark（`max|u−cos(10t)|=1.003e-3`）、eigen、recorder/envelope；校验错误；快照往返/Steel01 中途恢复续算/畸形；`31/31 checks` | `tests/js/m7_two_node_link.test.ts` | —（OpenSees 3.8 golden `M7_two_node_link.json` 另由 Rust 测试对拍） |
| [`vector_recorder.js`](vector_recorder.js) | **M7-13** · 多节点/多自由度向量 recorder：2D 三节点悬臂梁（2 单元）10 步 `m.recorder({ nodes:[n2,n3], dofs:[1,2] })` → `width=4`、`values` 扁平 `values[s*width+c]`、节点外层/dof 内层（非排序输入保持原顺序）、重复 nodes/dofs、通道逐一与标量 recorder 逐位一致；时程四响应（disp/vel/accel/reaction）逐通道一致；`every=2/3/20` 过滤逐位；静态 + transient 奇/偶中断 `toJSON`/`saveBinary` 恢复续算逐字节；畸形 JSON / 旧快照；JS 参数矩阵（缺/空/非数组/非句柄/越界/0/负/小数/字符串/NaN/Inf/混用/未知键/every）、`envelopeRecorder` 不支持向量、`toCSV` 多列格式；`34/34 checks` | `tests/js/m7_recorder_vector.test.ts` | —（与标量/连续路径逐位对照） |
| [`corotational_beam.js`](corotational_beam.js) | **M7-14** · `CorotationalBeam2D` 共旋弹性梁（2D 有限转动几何非线性）：小变形 4 工况 vs `ElasticBeamColumn2D`（`max rel ≤1e-9`）+ `Linear` 一步切线解 + `m.addCorotBeam2d` 直接 API；竖柱 Corot vs PΔ/Linear（`P=−300, H=40`：`6.628240` vs `6.666667` vs `4.444444`，几何轴压缩短 `uy=−0.319`）；大变形悬臂端力 2 级（`Fy=−50` → `u2=[−0.15288741,−5.54426877,−0.08320593]`、`bf=[2.77210877,4992.35562934,0]`；`Fy=−400` → `u_tip/L=0.3971`、`N=158.765`）、端弯矩 90° 弯卷（`θ=π/2`、`u2=[−29.28932188,70.71067812]`）、斜梁组合荷载、加载→卸载可逆（残余 `<1e-10`）、两单元链；刚体 30°/90°/150° + 大平移零内力；切线 FD（`max rel ≤1e-6`）+ 对称；静力 LoadControl 7 算法 / DC 6 算法 / ArcLength / MinUnbalDispNorm；一致质量 `eigen λ=3.744057646126`、时程 5 积分器（含 ExplicitDifference 集中质量）、大变形 Newmark（`u0=−20`）、modalDamping、responseSpectrum；recorder `basicForce`/`basicDeformation`/`axialForce` + Envelope + `m.element(1)` 查询；校验错误（失败不改状态）+ 快照往返/大变形中途续算逐字节/旧快照/畸形；`31/31 checks` | `tests/js/m7_corot_beam2d.test.ts` | —（OpenSees 3.8 golden `M7_corot_beam2d.json` 7 协议另由 Rust 测试对拍，`max|diff|=8.527e-11`） |
| [`penalty_constraints.js`](penalty_constraints.js) | **M7-15** · Penalty 罚函数约束法（`equalDOF`/`rigidLink` 可选 `method:"penalty"` + `alpha` 缺省 `1e8`）：equalDOF 1D 变换法 vs 罚函数 `α=1e4/1e6/1e8`（`|g| = 2.993e-3/3.000e-5/3.000e-7`，误差比 `99.75/100.10`，`α=1e8` rel `2.50e-7`、`α·g` 约束力、平衡、缺省 alpha、主固定、链）；equalDOF 2D/3D、bar 2D、beam 2D 杠杆项、beam 3D 刚体运动学；静力 LoadControl（Linear/Newton/Broyden）、DisplacementControl、ArcLength、失败回滚；校验/混用/隔板/不支持路径；快照 JSON+二进制往返/续算/transform 字节不变/旧快照/畸形；`54/54 checks` | `tests/js/m7_penalty_constraints.test.ts` | —（变换法对照 / 解析） |
| [`recorder_file_sink.js`](recorder_file_sink.js) | **M7-16** · recorder 文件 sink（Node 入口 `sink` 选项，CSV/text 落盘）：2D 悬臂梁 5 步 scalar/vector/text/`every=2`/元素字段 sink 创建初文件（仅表头）+ 每次 `run` 后文件 == `rec.toCSV()`（覆盖写累积、多列/采样原样）；transient/`run(0)`/`flushSink()`；非法 sink/`envelopeRecorder`/目录不存在/`run` 抛错不刷新/刷新写失败；快照不含 sink；浏览器入口静态拦截检查 + d.ts；全部写 `os.tmpdir()` 临时目录并清理；`34/34 checks` | `tests/js/m7_recorder_file_sink.test.ts` | —（与 `toCSV()` 逐字节对照） |
| [`recorder_sampling.js`](recorder_sampling.js) | **M7-12** · recorder 采样定时器 `every`（每 k 个成功步采样）：2D 悬臂梁 10 步 `every=1` 参考 + `every=2/3/20` recorder/envelope 过滤逐位对照（Envelope 手算、空样本/NaN）、单元分量 `every=2`、`run(1)×7 == run(7)`；6 步连续 vs cut=1..5（奇/偶中途）`toJSON`/`saveBinary` 快照相位续算逐字节一致；JS 选项校验（0/负/小数/字符串/布尔/2^32 → `badArgs`；`NaN`/±Inf → `nonFinite`；`null`→1）、畸形快照（`every=0`/`phase>=every`/`1.5`）与旧快照默认 1/0；`24/24 checks` | `tests/js/m7_recorder_sampling.test.ts` | —（与 every=1 过滤/手算对照） |

## 运行

```bash
# 一次：装 JS 依赖 + 构建 wasm 包（需要 ~/.cargo/bin 在 PATH 里）
pnpm install
pnpm build:js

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
node examples/materials_boucwen_concrete04.js
node examples/advanced_algorithms.js
node examples/transient_integrators.js
node examples/recorders_snapshot.js
node examples/recorder_sampling.js
node examples/vector_recorder.js
node examples/modal_damping.js
node examples/constraints_equal_dof_rigid_link.js
node examples/imposed_motion.js
node examples/two_node_link.js
node examples/corotational_beam.js
node examples/penalty_constraints.js
node examples/recorder_file_sink.js
```

## 预期输出

```text
$ node examples/example1_1.js
run(1): ok=true steps=1 iterations=[1]
node 4 disp  : [0.530093, -0.177894]
reactions    : [-26.361113, -35.148151, -34.527793, 46.037058, -39.111093, 39.111093]  (nodes 1,2,3 × ux,uy; node 4 free ⇒ ≈0)
axial forces : [43.935189, -57.546322, -55.311439]  (tension +)
```

```
$ node examples/truss_3d.js
apex disp (ux, uy, uz): [0.002015, 0.000437, -0.001344]
reactions (nodes 1–3) : [0.625000, 0.625000, 1.250000, -12.500000, 7.500000, 15.000000, 1.875000, -3.125000, 3.750000]
axial forces          : [-1.5309, -20.9165, -5.2291]
```

```
$ node examples/multistep_loadcontrol.js
LinearSeries (default)   : [ 1, 2, 3 ]
ConstantSeries           : [ 1, 1, 1 ]
LinearSeries({factor: 2}) : [ 2, 4, 6 ]
```

```
$ node examples/queries.js
n1.isFixed('ux') = true   n1.isFixed(2) = true
n2.isFixed('ux') = false   n2.isFixed('uy') = true
systemMatrix: n=4, triplets=4
  K[0, 0] = 50
  K[0, 2] = -50
  K[2, 0] = -50
  K[2, 2] = 50
n2.disp()      = [ 1, 0 ]
e.axialForce() = 50
e.force()      = [ -50, 0, 50, 0 ]
```

```
$ node examples/cantilever_beam2d.js
run(1): ok=true steps=1 iterations=[1] time=1
node 2 disp  : [0.000000, -1.920000, -0.024000]   (uy = −PL³/3EI = −1.92, rz = −PL²/2EI = −0.024)
reactions    : [0.000000, 10.000000, 1200.000000]   (node 1; node 2 free ⇒ ≈0)
el.force()   : [0.000000, 10.000000, 1200.000000, 0.000000, -10.000000, 0.000000]   (global end forces = K_e d)
basicForce   : [0.000000, 1200.000000, 0.000000]   ([N, M_i, M_j])
basicDeform. : [0.000000, 0.016000, -0.008000]   ([δ, θ_i', θ_j'])
```

```
$ node examples/steel01_bar.js
step   P     ux        axial     iterations
   1    5  0.050000    5.0000  [2]
   2   10  0.100000   10.0000  [2]
   3   15  1.100000   15.0000  [3]
   4   20  2.100000   20.0000  [2]
   5   25  3.100000   25.0000  [2]
```

```
$ node examples/moment_curvature.js
axial step: ux=-4.194206e-5  N=-100.0000
step     kappa        M          ux        iters
   1  2.0000e-5    1035.37  2.8225e-5  [4]  (N=-100.00)
   5  1.0000e-4    2426.85  5.8054e-4  [4]  (N=-100.00)
  10  2.0000e-4    3070.85  1.4313e-3  [4]  (N=-100.00)
  15  3.0000e-4    3138.22  2.3550e-3  [4]  (N=-100.00)
  20  4.0000e-4    3200.89  3.2716e-3  [4]  (N=-100.00)
  25  5.0000e-4    3257.11  4.1843e-3  [3]  (N=-100.00)
  30  6.0000e-4    3286.64  5.1891e-3  [5]  (N=-100.00)
```

```
$ node examples/pushover_column.js
axial: uy=-4.649536e-3  R1y=80.0000
step   ux       uy        baseV     baseM      N        iters
   1  0.050  -4.1426e-3    7.2865     728.65   -80.00  [5]
  10  0.500  2.9736e-2   32.6344    3263.44   -80.00  [4]
  20  1.000  7.2474e-2   51.7529    5175.29   -80.00  [3]
  30  1.500  1.2632e-1   57.4460    5744.60   -80.00  [4]
  40  2.000  1.9082e-1   58.6298    5862.98   -80.00  [4]
  50  2.500  2.5652e-1   59.3289    5932.89   -80.00  [4]
  60  3.000  3.1824e-1   59.8058    5980.58   -80.00  [4]
  70  3.500  3.7894e-1   60.2293    6022.93   -80.00  [4]
  80  4.000  4.3829e-1   60.5857    6058.57   -80.00  [3]
section deformation (5 IPs, [eps0, kappa]): first kappa=-1.0486e-3, last kappa=-3.0277e-4
```

```
$ node examples/force_beam_pushover.js
axial: uy=-6.896552e-4  R1y=80.0000
step   ux       uy        baseV      baseM       N       iters
   1  0.050  -6.8966e-4   57.4200     5742.00   -80.00  [1]
  10  0.500  -6.8966e-4  574.2000    57420.00   -80.00  [1]
  20  1.000  -7.5861e-4  1081.8461   108184.61   -80.00  [2]
  30  1.500  -8.6730e-4  1206.7460   120674.60   -80.00  [2]
  40  2.000  -9.4404e-4  1255.3481   125534.81   -80.00  [2]
  50  2.500  -3.9534e-3  1291.2343   129123.43   -80.00  [2]
  60  3.000  -4.2265e-3  1323.4884   132348.84   -80.00  [2]
  70  3.500  -4.3781e-3  1352.0708   135207.08   -80.00  [2]
  80  4.000  -4.3781e-3  1376.7394   137673.94   -80.00  [2]
section force (5 IPs, [N, M]): tip N=-80.00 M(ξ=0)=-137673.94 M(ξ=1)=-8.53e-13
```

```
$ node examples/pdelta_column.js
  t     ux(Linear)   ux(PDelta)    ratio     rz(Linear)   rz(PDelta)   R1z(PDelta)
1.25  0.1388889   0.1524390   1.09756   -0.0020833   -0.0022866   137.1951
1.50  0.1666667   0.1829268   1.09756   -0.0025000   -0.0027439   164.6341
...
3.00  0.3333333   0.3658537   1.09756   -0.0050000   -0.0054878   329.2683
final ratio ux(PDelta)/ux(Linear) = 1.097561  (analytic 9/8.2 = 1.097561)
axial uy unchanged: Linear -2.666667e-2  PDelta -2.666667e-2
```

```
$ node examples/beam3d_frame.js
run(1): ok=true steps=1 iterations=[1]
disp2 [ux uy uz rx ry rz] :    1.3907e+0    5.5056e-1   -6.6667e-4   -8.2333e-3    2.4111e-2    1.5333e-1
disp3 [ux uy uz rx ry rz] :    1.3907e+0    1.9911e+1   -3.5340e+0   -7.6333e-3    3.2111e-2    1.6533e-1
disp4 [ux uy uz rx ry rz] :    1.3885e+1    5.5056e-1    6.5800e-1   -8.2333e-3    2.3311e-2    1.5760e-1
R1    [ux uy uz rx ry rz] :   -4.0000e+0   -5.0000e+0    2.0000e+0    4.9700e+2   -6.3400e+2   -9.2000e+2
col  localForce (12)      :    2.0000e+0    5.0000e+0   -4.0000e+0   -9.2000e+2    6.3400e+2    4.9700e+2   -2.0000e+0   -5.0000e+0    4.0000e+0    9.2000e+2   -2.3400e+2    3.0000e+0
beamX localForce (12)     :    0.0000e+0   -5.0000e+0    2.0000e+0   -3.0000e+0   -2.4000e+2   -6.0000e+2    0.0000e+0    5.0000e+0   -2.0000e+0    3.0000e+0  -2.2737e-13    3.6380e-12
beamY localForce (12)     :    0.0000e+0   -4.0000e+0   3.5527e-15   -6.0000e+0  -3.4106e-13   -3.2000e+2    0.0000e+0    4.0000e+0  -3.5527e-15    6.0000e+0   1.1369e-13    0.0000e+0
```

```
$ node examples/concrete02_cycle.js
step      u        N(σ)      t=荷载因子
   1   1.0000e-4    0.400000    0.400000
   5   5.0000e-4    0.320000    0.320000
  10  2.7105e-20    0.000000    0.000000
  15  -5.0000e-4   -1.750000   -1.750000
  20  -1.0000e-3   -3.000000   -3.000000
  24  -2.0000e-3   -4.000000   -4.000000
  30  -5.0000e-3   -3.416667   -3.416667
  35  -2.0000e-3    0.231939    0.231939
  40   1.0000e-3    0.000000    0.000000
  50  -5.0000e-3   -3.416667   -3.416667
  60  -5.0000e-3   -3.416667   -3.416667
  76   3.0000e-3    0.000000    0.000000
total steps = 76; final u = 0.003, N = 0
```

```
$ node examples/example6_1_solid_beam.js
run(1): ok=true steps=1 iterations=[1]
bottom centre (node 5) disp : [1.045290e-2, -3.235626e-2]
top centre    (node 23) disp : [1.045290e-2, -3.235861e-2]
reaction sum (all nodes)       : [-4.198031e-16, 2.000000e+0]  (total load = [0, -2])
R at pin node 1                : [-9.270362e-15, 1.000000e+0]
R at roller node 9            : [1.536965e-15, 1.000000e+0]
element 1 GP0 stress [s11,s22,t12]: [8.791108e-2, -2.908244e-1, -1.355968e-1]
element 1 GP0 strain [e11,e22,g12]: [1.732993e-4, -3.001201e-4, -3.389921e-4]
```

```
$ node examples/continuum_eleload.js
FourNodeQuad bodyForce:
  node 3 disp      : [1.167273e-3, -4.968283e-5]
  el.stress() GP0  : [8.142229e-1, 2.007370e-1, -4.570254e-2]
  el.strain() GP0  : [7.540018e-4, -4.352986e-5, -1.188266e-4]

Tri31 surfaceLoad (edge 2 + edge 3):
  node 3 disp      : [-2.220665e-4, 5.234597e-4]
  el.stress()      : [-6.708204e-1, 3.222136e-1, -8.541020e-2]
  el.strain()      : [-7.674845e-4, 5.234597e-4, -2.220665e-4]
```

```
$ node examples/example8_1_brick_cantilever.js
run(5): ok=true steps=5 iterations=[1,1,1,1,1]
tip (node 63) disp         : [9.803878e-1, 9.803878e-1, -2.919467e-1]
reaction sum (all nodes)      : [-5.000000e-1, -5.000000e-1, 9.723125e-16]  (total load = [0.5, 0.5, 0])
element 24 GP0 stress [s11,s22,s33,t12,t23,t31]: [7.339491e-2, 7.339491e-2, -1.093487e-1, -2.019607e-2, 1.915065e-1, 1.915065e-1]
element 24 GP0 strain [e11,e22,e33,g12,g23,g31]: [8.238335e-4, 8.238335e-4, -1.460461e-3, -5.049017e-4, 4.787662e-3, 4.787662e-3]
```

```
$ node examples/continuum_3d_eleload.js
SSPbrick bodyForce [1,2,-3]:
  node 7 disp      : [3.233946e-3, 5.994714e-3, -5.007539e-3]
  el.stress()      : [-1.607143e-1, -1.607143e-1, -1.500000e+0, 4.170008e-17, 1.000000e+0, 5.000000e-1]
  el.strain()      : [3.375000e-4, 3.375000e-4, -1.403571e-3, 1.084202e-19, 2.600000e-3, 1.300000e-3]

SSPquad surfaceLoad (edge 2):
  node 3 disp      : [1.080211e-3, -6.539002e-4]
  el.stress()      : [9.791551e-1, -2.236068e-1, 4.076908e-2]
  el.strain()      : [4.968272e-4, -2.248299e-4, 4.892290e-5]

Brick surfaceLoad (face 2):
  node 7 disp      : [7.193396e-4, -1.828919e-3, 8.504042e-4]
  el.stress() GP0  : [8.960820e-2, 4.026225e-2, 3.170023e-1, 1.174953e-2, -5.543466e-1, 3.138537e-1]
  el.strain() GP0  : [1.947077e-7, -4.092692e-5, 1.896898e-4, 1.958255e-5, -9.239110e-4, 5.230895e-4]
```

```text
$ node examples/example7_1_shell.js
run(5): ok=true steps=5 iterations=[1,1,1,1,1]
node 5  disp [ux uy uz rx ry rz] : [-1.162605e-4, -1.528358e-2, 5.856866e-16, -1.721175e-16, 4.310760e-19, -1.596382e-4]
node 14 disp [ux uy uz rx ry rz] : [-1.130891e-17, -1.615351e-2, 5.812407e-16, -1.288191e-16, 1.973821e-19, 5.197661e-18]
node 23 disp [ux uy uz rx ry rz] : [1.162605e-4, -1.528358e-2, 5.898213e-16, -1.731393e-16, -1.087673e-18, 1.596382e-4]
reaction sum [Fx Fy Fz Mx My Mz] : [1.665335e-16, 5.000000e+0, -9.992007e-16, -1.523720e-13, -8.965051e-15, 1.874056e-13]   (total load = [0, -5, 0, 0, 0, 0])
element 1 force (first 6)       : [3.216911e-1, 4.925999e-1, 7.519210e-1, -1.817990e-15, 8.769434e-2, -1.655917e-1]
```

```text
$ node examples/shell_wall_diaphragm.js
run(1): ok=true steps=1 iterations=[1]
master node 8 disp [ux uy uz rx ry rz] : [2.752178e-2, -2.076151e+0, -3.579277e-19, 1.559808e+0, 1.295225e-2, 8.439680e-1]
slave  node 7 disp                  : [2.752178e-2, -3.015050e+0, 1.295225e-2, 2.367621e+0, 1.295225e-2, 1.021346e+0]
slave  node 9 disp                  : [2.752178e-2, -1.299121e+0, -1.295225e-2, 1.234215e+0, 1.295225e-2, 7.051707e-1]
reaction sum [Fx Fy Fz Mx My Mz]       : [-1.000000e+0, 3.000000e-1, 1.457168e-16, -6.000000e-1, -2.913907e-1, -3.368676e-2]   (total load = [1, -0.3, 0, 0, 0, 0])
element 1 force (first 6)              : [-3.464955e-1, 1.728488e-1, -9.055652e-1, -2.098911e-1, -4.902888e-2, 2.121836e-2]
```

```text
$ node examples/js_material_damper.js
registered MyDamper (E, Fy) as JS uniaxial material

Truss cyclic (E=1000, Fy=10, εy=0.01, A=1, L=1):
step   du        ux        N(calc)   N(exact)  iterations
   1     0.005   0.005000     5.0000        5.0  [1]
   2     0.005   0.010000    10.0000       10.0  [1]
   3     0.010   0.020000    10.0000       10.0  [0]
   4    -0.015   0.005000    -5.0000       -5.0  [1]
   5    -0.015  -0.010000   -10.0000      -10.0  [1]

Fiber cantilever pushover (L=10, RectPatch ny=4 MyDamper E=1000 Fy=5):
step   uy        baseFX    baseM     iters
   1   0.050000    -0.0000    -1.8750  [1]
   2   0.100000    -0.0000    -3.7500  [1]
   4   0.200000     0.0000    -7.3594  [2]
   5   0.250000     0.0000    -8.7626  [2]
   6   0.300000    -0.0000    -9.3865  [2]
   8   0.400000    -0.0000   -10.4968  [2]
  10   0.500000    -0.0000   -11.4508  [3]
final tip uy = 0.500000, base shear = -0.0000, base moment = -11.4508

OK: JS class material solved both Truss and fiber-section cantilever.
```

```text
$ node examples/save_restore_pushover.js
snapshot @ step 5: json=101811 chars (version=1, nodes=2, elements=1), binary=47647 bytes (magic="FEAJSNAP", version=1)
roundtrip exact: JSON.toJSON==json true, binary.saveBinary==bin true, binary.toJSON==json true
step   ux      continuous uy    JSON/resume uy   binary/resume uy  iters(cont/json/bin)
   6  0.300   1.7199e-3     1.7199e-3       1.7199e-3        [3/3/3]
   7  0.350   3.9432e-3     3.9432e-3       3.9432e-3        [4/4/4]
   8  0.400   6.7219e-3     6.7219e-3       6.7219e-3        [4/4/4]
   9  0.450   9.7516e-3     9.7516e-3       9.7516e-3        [4/4/4]
  10  0.500   1.3012e-2     1.3012e-2       1.3012e-2        [4/4/4]
max diff vs continuous (steps 6..10): JSON=0.000e+0, binary=0.000e+0  (threshold 1e-12: PASS)
```

```text
$ node examples/arc_length_pushover.js
ArcLength pushover — Concrete01 softening truss (L=10, A=2, Δs=0.003)
step       u           t        t_analytic   residual    iters
   1 -3.000000e-3 2.220000000  2.220000000     0.00e+0   [1]
   2 -6.000000e-3 4.080000000  4.080000000     0.00e+0   [1]
   3 -9.000000e-3 5.580000000  5.580000000     0.00e+0   [1]
   4 -1.200000e-2 6.720000000  6.720000000     0.00e+0   [1]
   5 -1.500000e-2 7.500000000  7.500000000     0.00e+0   [1]
   6 -1.800000e-2 7.920000000  7.920000000     0.00e+0   [1]
   7 -2.100000e-2 7.961111111  7.961111111     0.00e+0   [1]
   8 -2.400000e-2 7.844444444  7.844444444     0.00e+0   [1]
   9 -2.700000e-2 7.727777778  7.727777778     0.00e+0   [1]
  10 -3.000000e-2 7.611111111  7.611111111     0.00e+0   [1]
  11 -3.300000e-2 7.494444444  7.494444444     0.00e+0   [1]
  12 -3.600000e-2 7.377777778  7.377777778     0.00e+0   [1]
  13 -3.900000e-2 7.261111111  7.261111111     0.00e+0   [1]
  14 -4.200000e-2 7.144444444  7.144444444     0.00e+0   [1]
  15 -4.500000e-2 7.027777778  7.027777778     0.00e+0   [1]
peak sampled: step 7  t=7.961111111  u=-0.021000  (analytic peak t=8.0 @ u=-0.02; sampled near peak because Δs=0.003)
final: t=7.027777778  u=-0.045000  (descending branch)
a.time = 7.027777778, iterations per step = [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1]
DisplacementControl (ux step -0.003) same 15 u points: max |Δt(ArcLength − DC)| = 8.882e-16

MinUnbalDispNorm (dlambda1=0.5, Jd=5, maxLambda=0.6) — ascending branch
step      Δλ         t      t_analytic   iters
   1 0.500000000 0.500000000  0.500000000   [4]
   2 0.600000000 1.100000000  1.100000000   [4]
   3 0.600000000 1.700000000  1.700000000   [4]
   4 0.600000000 2.300000000  2.300000000   [4]
   5 0.600000000 2.900000000  2.900000000   [4]
   6 0.600000000 3.500000000  3.500000000   [4]
   7 0.600000000 4.100000000  4.100000000   [4]
   8 0.600000000 4.700000000  4.700000000   [4]
MinUnbalDispNorm final t = 4.700000000 (peak t=8.0 not crossed by design: load-control branch only)

OK: ArcLength crosses the softening peak; MinUnbalDispNorm adapts Δλ.
```

```text
$ node examples/modal_analysis.js
2D cantilever beam — 8 ElasticBeamColumn2D elements (L=10, E=1000, A=1, I=0.01, rho=1, consistent mass)
mode    eigenvalue λ      ω (rad/s)        f (Hz)        T (s)     ω_theory     rel.err
   1      0.012362415    0.111186397   0.017695865   56.510378   0.111186165     2.08e-6
   2      0.485596465    0.696847519   0.110906727    9.016586   0.696791804     8.00e-5
   3      3.811178270    1.952223929   0.310706088    3.218476   1.951037228     6.08e-4
mode 1: max |φ| at node 9.uy = 0.632458; tip [ux,uy,rz] = [0, 0.6325, 0.08706]
mode 2: max |φ| at node 9.uy = 0.632556; tip [ux,uy,rz] = [0, 0.6326, 0.3024]
mode 3: max |φ| at node 9.uy = 0.633207; tip [ux,uy,rz] = [0, 0.6332, 0.497]
max relative residual ‖Kφ−λMφ‖ = 9.430e-13; max |ΦᵀMΦ − I| = 4.313e-15 (M-normalized)

Nonlinear tangent eigen — 1-DOF Steel01 hardening bar (E=100, Fy=1, b=0.1, m=1)
elastic:   λ=100.000000  ω=10.000000 rad/s
post-yield (t=1.5, u=0.060000): λ=10.000000  ω=3.162278 rad/s  (tangent bE=10 → λ=10)
state preserved after eigen: disp=0.060000, axial=1.500000

OK: modal analysis + tangent-stiffness eigen complete.
```


```text
$ node examples/materials_boucwen_concrete04.js
1) BoucWen 单轴滞回（alpha=0.02, ko=1000, n=1, beta=gamma=0.5, 退化 0.05/0.02/0.02）
   steps=40  peak σ=46.945879  min σ=-47.125582
   闭环滞回耗能 ∮σ dε = 0.095365（>0）  末态 σ=5.809e-2

2) Concrete04 单轴循环（Popovics + Karsan–Jirsa + 指数受拉 beta=0.5）
   steps=18  受压峰值 σ=-4.000000（理论 −4 @ ε=−0.002）  受拉峰值 σ=0.400000（ft=0.4）
   闭环滞回耗能 ∮σ dε = 0.009177（>0）  末态 σ=0.000e+0

3) 纤维截面压弯（RectPatch Concrete04 + 2×StraightLayer BoucWen，DispBeamColumn2D Lobatto3）
   step      ux        base Rx      N_top       M_base
     1    0.050000      8.7284   -347.9697    -872.2697  (t=8.728)
     2    0.100000     16.1789   -639.1274   -1614.5170  (t=16.179)
     3    0.150000     21.9573   -856.1366   -2188.6768  (t=21.957)
     4    0.200000     26.2920  -1009.4976   -2620.8037  (t=26.292)
     5    0.250000     29.5451  -1115.7054   -2949.9537  (t=29.545)
     6    0.300000     32.0174  -1188.5572   -3207.7215  (t=32.017)

materials_boucwen_concrete04: OK

$ node examples/advanced_algorithms.js
1) Concrete01 软化桁架 LoadControl（0.5 × 8 步，P=-t）
   NewtonRaphson     its=[4,4,4,4,4,4,4,4]  u_end=-5.857864e-3  N_end=-4.000000
   NewtonLineSearch   its=[4,4,4,4,4,4,4,4]  u_end=-5.857864e-3  max|Δu|=0.00e+0  max|ΔR|=0.00e+0  max|ΔN|=0.00e+0
   Broyden            its=[4,4,4,5,5,5,5,5]  u_end=-5.857864e-3  max|Δu|=5.00e-16  max|ΔR|=0.00e+0  max|ΔN|=0.00e+0
   BFGS               its=[4,4,4,5,5,5,5,5]  u_end=-5.857864e-3  max|Δu|=5.00e-16  max|ΔR|=0.00e+0  max|ΔN|=0.00e+0
   KrylovNewton       its=[4,4,4,4,4,4,4,4]  u_end=-5.857864e-3  max|Δu|=0.00e+0  max|ΔR|=0.00e+0  max|ΔN|=0.00e+0

2) BoucWen 大应变杆（n=10, P=970；NewtonLineSearch / Broyden / BFGS / KrylovNewton）
   NewtonRaphson      it=10  u=3.69417033e+0  N=970.000000
   NewtonLineSearch   it=10  u=3.69417033e+0  max|Δu|=0.00e+0  max|ΔN|=0.00e+0
   Broyden            it=13  u=3.69417033e+0  max|Δu|=1.07e-14  max|ΔN|=0.00e+0
   BFGS               it=13  u=3.69417033e+0  max|Δu|=1.07e-14  max|ΔN|=0.00e+0
   KrylovNewton       it=9  u=3.69417033e+0  max|Δu|=2.66e-15  max|ΔN|=0.00e+0
   maxIter=9: KrylovNewton OK (9 次) / NewtonRaphson → convergence（已回滚 time=0, u=0）

3) ArcLength 仅支持 NewtonRaphson / ModifiedNewton（2-DOF Steel01 Δs=0.1 × 8 步）:
   NewtonRaphson   Δs=0.1×8 t_end=16.141800340 max|‖Δu‖-Δs|=4.16e-17 maxRes=1.57e-14
   ModifiedNewton  Δs=0.1×8 its=[1,18,1,1,1,1,1,1] max|‖Δu‖-Δs|=4.16e-17 max|Δt|=3.39e-11
   四种新算法 + ArcLength：4/4 均报 badArgs（ArcLength supports only NewtonRaphson/ModifiedNewton）

advanced_algorithms: OK（15/15 checks）
```

```text
$ node examples/transient_integrators.js
1) SDOF 自由振动 u0=1, v0=0, m=1, k=100（ω=10）；dt=0.02，63 步（t=1.26）
   Newmark                : max|u−cos|=3.647e-2  max|ΔE|/E0=5.542e-15  u_end=0.999967
   GeneralizedAlpha(ρ=1)  : max|u−cos|=3.647e-2  max|ΔE|/E0=3.837e-15  u_end=0.999967
   GeneralizedAlpha(ρ=0.8): max|u−cos|=3.850e-2  max|ΔE|/E0=2.415e-4  u_end=0.999878
   GeneralizedAlpha(ρ=0)  : max|u−cos|=1.877e-1  max|ΔE|/E0=8.166e-2  u_end=0.944456
   ExplicitDifference     : max|u−cos|=1.841e-2  max|ΔE|/E0=9.995e-3  u_end=0.998503
  [ok] GA(ρ∞=1) 与 Newmark(0.5,0.25) 同解 — err=3.65e-2/3.65e-2, Δu_end=1.8e-15
  [ok] GA(ρ∞=0.8) 保持二阶精度 — 3.85e-2
  [ok] Explicit 二阶精度（离散色散） — 1.84e-2
  [ok] 无耗散方案能量近似守恒（Newmark/GA；Explicit O(dt²) 振荡） — ΔE/E0 = 5.5e-15 / 3.8e-15 / 1.0e-2
   ρ∞=0 高频耗散（Ω=2, 60 步）: |u_end|=1.384e-9（理论 ~0）；ρ∞=1 max|u|=1.000000
  [ok] ρ∞=0 数值耗散衰减 — |u|=1.38e-9
  [ok] ρ∞=1 无高频耗散（振幅≈1） — max|u|=1.000000

2) SDOF 受迫阶跃荷载 P=1（Constant）：解析 u(t) = (1−cos ωt)/k；dt=0.01，t=1.0
   Newmark                 max|u−u_exact|=5.650e-4
   GeneralizedAlpha(ρ=0.8) max|u−u_exact|=6.955e-5
   ExplicitDifference      max|u−u_exact|=3.301e-5
  [ok] 受迫振动 GA 二阶精度 — 6.95e-5
  [ok] 受迫振动 Explicit 二阶精度 — 3.30e-5
  [ok] Newton 迭代诊断（GA 首步） — iterations=[2]

3) 2-DOF 链（节点 1 固、节点 2/3 ux 自由，m=1，k=100）+ Rayleigh 4 项阻尼
   GA(ρ∞=1) vs Newmark（含 4 项阻尼，30 步）: max|Δu|=2.776e-17；末位移 u2=0.015723, u3=0.020783
  [ok] 2-DOF + Rayleigh 4 项：GA(ρ∞=1) 与 Newmark 等值 — max|Δu|=2.78e-17
  [ok] 2-DOF 响应有阻尼衰减（有限）

4) 显式条件稳定 dt < 2/ω = 0.2；一致质量 / betaK 阻尼 / 零质量拒绝
   dt=0.05（稳定）200 步: max|u|=0.999951（有界 ≈1）
  [ok] 显式稳定 dt 有界 — max|u|=0.999951
   dt=0.3（ωdt=3 > 2，超临界）8 步: |u|=2.435e+6（指数增长 6.854^n）
  [ok] 显式超临界 dt 发散 — |u|=2.44e+6
   一致质量拒绝: badArgs — bad arguments: ExplicitDifference requires diagonal/lumped mass (no off-diagon…
  [ok] 一致质量 → badArgs（diagonal/lumped mass）
   betaK 阻尼拒绝（run(0) 即校验）: badArgs — bad arguments: ExplicitDifference supports mass-proportional damping only (alp…
  [ok] betaK 阻尼 → badArgs（mass-proportional only）
   零质量拒绝: badArgs — bad arguments: ExplicitDifference: diagonal mass at free dof 2 must be > 0 (go…
  [ok] 自由 dof 零质量 → badArgs

OK: M7-05 transient integrators complete (16/16 checks).
```

```text
$ node examples/response_spectrum.js
1) 3 层剪切型框架（串联弹簧-质量：k=1000, m=1；Truss 等效）
   设计谱 [[T,Sa]] = [[0,0.3],[0.1,0.8],[0.5,0.5],[2,0.1]]；direction=0（ux）；numModes=3

mode   T (s)       Γ           M_eff       ratio       Sa          Sd           Sv           V
   1   0.446456    1.655971    2.742238    0.914079    0.540158   0.00272721   0.03838130    1.481241
   2   0.159338    0.473952    0.224631    0.074877    0.755496   0.00048586   0.01915900    0.169708
   3   0.110266   -0.182018    0.033131    0.011044    0.792301   0.00024401   0.01390434    0.026249

SRSS: 顶层 ux = 0.0033311322  baseShear = 1.4911625311  massRatioSum = 1.000000000000  combine = SRSS
CQC : 顶层 ux = 0.0033301182  baseShear = 1.4927215949  massRatioSum = 1.000000000000  damping = 0.05  combine = CQC
  [ok] 前 3 阶特征值 vs 解析 λ_j=(4k/m)sin²((2j−1)π/14) — max rel = 4.39e-16
  [ok] 各模态 Γ/M_eff/ratio/Sa/Sd/V vs 独立手算 — max |Δ| = 1.11e-16
  [ok] SRSS 顶层位移/基底剪力/massRatioSum vs 独立手算 — max |Δ| = 0.00e+0
  [ok] CQC 顶层位移/基底剪力/massRatioSum/ρ vs 独立手算 — max |Δ| = 4.44e-16
  [ok] 全 3 模态 massRatioSum = ΣM_eff/M_tot ≈ 1 — = 1.000000000000
  [ok] CQC 基底剪力 > SRSS（ρ>0 且 V_i>0） — CQC=1.492722 > SRSS=1.491163
  [ok] ρ_ij = ρ_ji（逐位）且 ρ_ii = 1 — ρ12=0.007534, ρ23=0.066862

2) 1-DOF 弹簧-质量（k=100, m=2 → λ=50；常量谱 Sa=0.3）
   λ=50.000000  ω=7.071068  T=0.888577  Γ=1.414214  M_eff=2.000000  massRatio=1.000000  Sa=0.300000  Sd=0.00600000  V=0.600000
   组合：u_ux=0.0060000000（Sa/ω²=0.0060000000） baseShear=0.6000000000（m·Sa=0.6000000000） massRatioSum=1.000000000000
  [ok] 1-DOF u = Sd = Sa/ω² — |Δ| = 1.73e-18
  [ok] 1-DOF V = m·Sa — |Δ| = 1.11e-16
  [ok] 1-DOF Γ = √m, M_eff = m, massRatio = 1
  [ok] 1-DOF T = 2π/ω — T=0.888576587632

OK: M7-06 responseSpectrum example complete (11/11 checks).
```

```text
$ node examples/modal_damping.js
1) 2-DOF 链解析：ω1 = 6.180339887, ω2 = 16.180339887；ζ1=0.05, ζ2=0.02
  [ok] eigen 与解析频率一致 — λ=[38.196601, 261.803399]
   模态隔离（初始 u=φ1，t=2.0）: max|u−u_exact|=6.862e-5, max|q2|=1.65e-14, |q1(T)|=0.519947 ≤ e^(−ζ1ω1T)=0.539003
  [ok] 模态 1 隔离（模态 2 坐标≈0） — max|q2|=1.65e-14
  [ok] 模态 1 衰减包络 — |q1(T)|=0.519947
  [ok] 解析对照（Newmark，一致 a0，O(dt²)） — max|u−u_exact|=6.86e-5
   模态 2 隔离: max|u−u_exact|=1.219e-3, max|q1|=6.53e-14
  [ok] 模态 2 隔离（模态 1 坐标≈0） — max|q1|=6.53e-14
  [ok] 模态 2 解析对照 — max|u−u_exact|=1.22e-3
   dt=0.004/0.002/0.001 误差: 1.611e-4 / 4.028e-5 / 1.007e-5（比值 4.000 / 4.000）
  [ok] O(dt²) 收敛（误差比 ≈4） — ratios=4.00/4.00

2) 与 Rayleigh 2 参数等价（ζ_i = αM/(2ω_i) + βK·ω_i/2）：四隐式积分器
   αM=0.613049516850, βK=1.304952e-4（ζ1=0.050000000000, ζ2=0.020000000000）
   Newmark      modal vs Rayleigh max|Δ(u,v,a,R_free)|=8.882e-16
  [ok] Newmark: 与等价 Rayleigh 一致（≤1e-9） — max diff=8.88e-16
   HHT(0.9)     modal vs Rayleigh max|Δ(u,v,a,R_free)|=1.442e-12
  [ok] HHT(0.9): 与等价 Rayleigh 一致（≤1e-9） — max diff=1.44e-12
   TRBDF2       modal vs Rayleigh max|Δ(u,v,a,R_free)|=1.044e-12
  [ok] TRBDF2: 与等价 Rayleigh 一致（≤1e-9） — max diff=1.04e-12
   GA(ρ∞=0.8)   modal vs Rayleigh max|Δ(u,v,a,R_free)|=2.160e-12
  [ok] GA(ρ∞=0.8): 与等价 Rayleigh 一致（≤1e-9） — max diff=2.16e-12
   GA(ρ∞=1.0)   modal vs Rayleigh max|Δ(u,v,a,R_free)|=8.882e-16
  [ok] GA(ρ∞=1.0): 与等价 Rayleigh 一致（≤1e-9） — max diff=8.88e-16

3) 四隐式积分器衰减对照解析（ζ=[0.06,0.03]，dt=0.002，1000 步 t=2.0）
   Newmark      max|u−u_exact|=6.152e-5, iterations max=2, norms max=6.13e-17, |q1(T)|=0.457530
  [ok] Newmark: 衰减与解析一致 — max|u−u_exact|=6.15e-5
  [ok] Newmark: iterations/norms 合理 — it=2, norm=6.1e-17
   HHT(0.9)     max|u−u_exact|=7.728e-5, iterations max=2, norms max=7.43e-17, |q1(T)|=0.457529
  [ok] HHT(0.9): 衰减与解析一致 — max|u−u_exact|=7.73e-5
  [ok] HHT(0.9): iterations/norms 合理 — it=2, norm=7.4e-17
   TRBDF2       max|u−u_exact|=1.231e-4, iterations max=2, norms max=6.78e-17, |q1(T)|=0.457522
  [ok] TRBDF2: 衰减与解析一致 — max|u−u_exact|=1.23e-4
  [ok] TRBDF2: iterations/norms 合理 — it=2, norm=6.8e-17
   GA(ρ∞=0.8)   max|u−u_exact|=6.496e-5, iterations max=2, norms max=6.00e-17, |q1(T)|=0.457530
  [ok] GA(ρ∞=0.8): 衰减与解析一致 — max|u−u_exact|=6.50e-5
  [ok] GA(ρ∞=0.8): iterations/norms 合理 — it=2, norm=6.0e-17
   Newmark      run(1)×8 vs run(8) max diff=0.0e+0
  [ok] Newmark: run(1) 循环 == run(n) — diff=0
   TRBDF2       run(1)×8 vs run(8) max diff=0.0e+0
  [ok] TRBDF2: run(1) 循环 == run(n) — diff=0
   GA(ρ∞=0.8)   run(1)×8 vs run(8) max diff=0.0e+0
  [ok] GA(ρ∞=0.8): run(1) 循环 == run(n) — diff=0

4) GA 首步 a0 含 C·v0（v0≠0）与反力含 C·v
   a0=[0.005646, 0.029135]（C v0=[1.944e-1, -1.291e-1]）；模型 vs 独立参考 max|Δ|=1.421e-14；a0 含/不含 C v0 的 a1 差=9.742e-2
  [ok] GA 首步 a0 含 C·v0（与独立参考 ≤1e-12） — dRef=1.42e-14
  [ok] a0 的阻尼项真实生效（a1 差>1e-2） — Δa1=9.74e-2
  [ok] GA 首步 modal vs 等价 Rayleigh（≤1e-9） — diff=1.42e-14
   反力：max|R_free − (K u + M a + C v)|=1.08e-14, max|C v|=1.7964, 固定端 R[0]=-46.3994, 自由 dof R[2]=-2.48e-11, R[4]=1.25e-12
  [ok] 反力含 C·v（自由 dof 平衡残差 ≤1e-8） — maxRes=1.08e-14
  [ok] C·v 显著（>1e-3）且固定端反力非零 — max|C v|=1.7964, R0=-46.3994

5) 互斥 / clearModalDamping / 快照拒绝 / Explicit 拒绝 / 错误码
   互斥：rayleigh→modal vs 纯 modal max|Δu|=0.0e+0；modal→rayleigh vs 纯 rayleigh=0.0e+0；modal vs 无阻尼=1.152e-2
  [ok] 互斥：后设置者生效（rayleigh→modal）
  [ok] 互斥：后设置者生效（modal→rayleigh）
  [ok] 模态阻尼真实改变响应
  [ok] clearModalDamping → 无阻尼
   快照拒绝: toJSON → unimplemented: cannot serialize session with modal damping: modalDamping…
  [ok] 快照拒绝（toJSON/saveBinary → unimplemented，消息含 modal damping）
  [ok] modalDamping 后 eigen 仍可用且不变
  [ok] clearModalDamping 后 toJSON 与设置前逐位一致（模型只读）
  [ok] 清除后 saveBinary 恢复可用并往返
  [ok] 诊断：清除后二进制快照可用 — 1514 B
   ExplicitDifference + modalDamping（run(0)/run(1)）: badArgs — bad arguments: ExplicitDifference does not support modal damping (…
  [ok] ExplicitDifference 拒绝模态阻尼（run(0) 也校验）
  [ok] set_rayleigh 后 ExplicitDifference 恢复可用
   错误码: ratios 缺失→badArgs, 未知键→badArgs, 空 ratios→badArgs, 重复 mode→badArgs, mode 越界→badArgs, 非整数 mode→badArgs, ζ<0→badArgs, ζ=1→badArgs, ζ=NaN→nonFinite, ζ=Inf→nonFinite, null 选项→badArgs, 非数组 pair→badArgs
  [ok] 错误码（12 类）全部符合预期

6) 悬臂梁（一致质量，12 自由 dof）与 Steel01 屈服后重新 modalDamping（模态基绑定调用时刻切线）
   悬臂梁 ω1=1.111898e-1, ω2=6.976037e-1（一致质量前 2 阶）
   Newmark      悬臂梁 modal vs 等价 Rayleigh max diff=3.346e-14
  [ok] Newmark: 悬臂梁（一致质量）modal vs Rayleigh ≤1e-9 — diff=3.35e-14
   HHT          悬臂梁 modal vs 等价 Rayleigh max diff=3.368e-14
  [ok] HHT: 悬臂梁（一致质量）modal vs Rayleigh ≤1e-9 — diff=3.37e-14
   TRBDF2       悬臂梁 modal vs 等价 Rayleigh max diff=4.047e-14
  [ok] TRBDF2: 悬臂梁（一致质量）modal vs Rayleigh ≤1e-9 — diff=4.05e-14
   GA(ρ∞=0.8)   悬臂梁 modal vs 等价 Rayleigh max diff=2.989e-14
  [ok] GA(ρ∞=0.8): 悬臂梁（一致质量）modal vs Rayleigh ≤1e-9 — diff=2.99e-14
   Steel01 LoadControl(1.5): t=1.5, u=0.060000000（屈服后，切线 0.1E=10）
  [ok] Steel01 屈服后 u=0.06 — u=0.06
   屈服后重新 modalDamping vs Rayleigh(αM=2ζ√10=0.316227766) 20 步 max|Δu|=0.000e+0
  [ok] 屈服后重新 modalDamping 用新切线（与 αM=2ζ√10 等价 ≤1e-9） — max|Δu|=0.00e+0

OK: M7-08 modal damping example complete (46/46 checks).
```

```text
$ node examples/constraints_equal_dof_rigid_link.js
1) equalDOF 1D：串联 / 主节点固定 / 链
  [ok] equalDOF u2 = u3 = P/k = 0.06 — u2 = u3 = 0.06
  [ok] 单元 2–3 零轴力、单元 1–2 = P
  [ok] reactions()：R = [−30, +30(master), −30(slave)]
  [ok] 主从约束力平衡：ΣR = −ΣP = −30
  [ok] 主节点固定 → u2 = 0、u3 = PL/EA = 0.06
  [ok] 链 2←3←4：u2 = u3 = u4 = 0.06
2) equalDOF 2D 全 dof vs 部分 dof；3D 双柱
  [ok] 2D 全 dof [1,2,3]：ux2 = ux3 = 4PH³/(39EI) = 0.0061538、rz2 = rz3 = −0.00023077
  [ok] 2D 部分 dof [1]：ux = 7PH³/(48EI) = 0.00875、rz2 = −0.00075、rz3 = +0.000375
  [ok] 全 dof 绑定更刚（0.00615 < 0.00875）
  [ok] 3D 轴向并联：uz2 = uz4 = −VH/(2EA) = −0.01
  [ok] 3D 反力：R1z = R3z = +5、R2z = −5、R4z = +5，ΣRz = +10 = −ΣPz
3) rigidLink('bar')：平动相等、转动自由、荷载传递
  [ok] bar：ux3 = ux2 = 27/5400 = 0.005、uy 相等
  [ok] bar：转动不约束 → rz2 = −0.00075、rz3 = +0.0015（各自独立）
  [ok] 从节点荷载传到主节点：ux = 0.025、uy = −0.0075、rz2 = −0.00375
  [ok] 从节点约束力 R3 = (−15, +6)、主节点 R2 = (+15, −6)、支座 R1 = (−15, +6)
  [ok] ΣFx = −15、ΣFy = +6（总支座反力平衡外载）
4) rigidLink('beam')：2D 偏心杠杆项 / 3D 刚体运动学
  [ok] beam 2D：主节点 ux2 = 0.0191667、rz2 = −0.003（含等效端弯矩 −e2·P）
  [ok] beam 2D 杠杆项：ux3 = ux2 − Δy·rz2 = 0.0221667、uy3 = uy2 + Δx·rz2 = −0.006、rz3 = rz2
  [ok] beam 2D 反力：R3x = −10、对原点 ΣMz = +110
  [ok] beam 3D：u_s = u_m + θ_m × Δx（三分量非零杠杆项）
  [ok] beam 3D：θ_s = θ_m
  [ok] beam 3D：主节点位移 == 无约束模型施加静力等效荷载 (F, M + Δ×F)
5) P-Delta 几何刚度 + equalDOF
  [ok] P-Delta + equalDOF：ux = 3.0/(3EI/H³ + N/H) = 3/8.2 = 0.36585… — ux = 0.365853659
  [ok] P-Delta + equalDOF 与无约束同模型逐分量一致
6) 校验错误（1-based dofs / NaN / 冲突）与不支持路径
  [ok] dofs 1-based：0 越界 → badArgs（消息含 1-based）
  [ok] dofs NaN → nonFinite
  [ok] 同一从 dof 重复约束（equalDOF 撞 bar）→ badArgs
  [ok] rigidLink('beam') 在 ndf=2（无转动）→ badArgs
  [ok] transient run(0) → unimplemented（消息含 rigidDiaphragm/equalDOF/rigidLink）
7) 快照：往返 / 续算 / 旧快照兼容
  [ok] toJSON 保留 equalDofs / rigidLinks
  [ok] fromJSON(toJSON) 逐字节一致 + 反力一致
  [ok] saveBinary/loadBinary 往返（字节与 JSON 均一致）
  [ok] 多步静力中途快照 → JSON/二进制恢复续算 == 连续运行
  [ok] 旧快照（无 equalDofs/rigidLinks 字段）兼容 → 空约束列表
  [ok] 畸形快照（rigidLink 未知 type）→ badArgs

OK: M7-09 equalDOF / rigidLink example complete (35/35 checks).
```

```text
$ node examples/imposed_motion.js
1) 轴向杆支座沉降（LinearSeries）
  [ok] t=3：u1 = 0.03、u2 = δ/2 = 0.015
  [ok] 两杆轴力 N = −250δ = −7.5（压）
  [ok] 反力 R = [+7.5, 0, −7.5]、ΣR = 0
  [ok] disp == dispCommit = series(t)
2) 悬臂梁支座转动（Trig）/ 平动（Path）/ 梁转动沉降（Path）
  [ok] Trig 转动：u2 = [−θH, 0, θ] = [−0.1, 0, 0.01]（刚体转动）
  [ok] 刚体转动内力/反力为 0
  [ok] Path 平动：u2 = [0.02, 0, 0]（刚体平动）
  [ok] 转动沉降：θ2 = −θ/2 = −0.005
  [ok] M = 3EIθ/L = 600、V = 3EIθ/L² = 60（R1 = [−60, 0, 600]，R2 = [60, 0, 0]）
  [ok] 平衡：ΣFx = 0、ΣMz(0) = 0
3) P-Delta：顶节点规定位移 + 轴向荷载
  [ok] 迭代收敛（>1 次）且 ux2 = 0.02、uy2 = NH/EA = −0.0266667
  [ok] R2x = (3EI/H³ + N/H)·δ = 8.2·0.02 = 0.164、R1x = −0.164
  [ok] 与静力等效荷载 F = 0.164 对照（位移一致）
4) Steel01 Path 循环（与独立单轴参考逐点一致）
  [ok] 16 步三角循环：N = σ_Steel01（独立参考） — max|ΔN| = 0.000e+0
  [ok] 屈服（峰值 |σ| = 1.02 > 1）并卸载反向 — peak = 1.020000
  [ok] 末态 u = 0、R = [−σ, +σ]
5) 多 imposedMotion（固定+非固定）/ Constant 阶跃 / Path 首值 t=0 语义
  [ok] 4 节点链：δ1=0.01（固定）、δ4=0.04（非固定）→ u = [0.01, 0.02, 0.03, 0.04]
  [ok] 三杆 N = 5（全拉）、R1 = −5、R4 = +5
  [ok] Path 首值非零：t=0 时 u1 = dispCommit = 0.01（不求解，反力 0）
  [ok] t=1：u1 = 0.02、u2 = 0.01、N = −5
  [ok] Constant 阶跃：创建即 u1 = 0.02；首步 u2 = 0.01、N = −5
6) 校验错误与不支持路径
  [ok] dof 1-based：0 / 2 / 1.5 / 字符串 → badArgs（消息含 1-based）
  [ok] dof NaN → nonFinite
  [ok] 缺失参数/未知键 → badArgs；失败不改状态
  [ok] transient run(0) → unimplemented（消息含 imposedMotion）
  [ok] 被 equalDOF 约束的从 dof → badArgs（already constrained）
7) 快照往返 / 续算 / 旧快照 / 畸形 / recorder
  [ok] recorder/envelope 逐步记录（times = [1..5]、包络极值/首达时刻与历史一致）
  [ok] toJSON 保留 imposedMotions（node/dof 0-based/series）
  [ok] fromJSON(toJSON) 逐字节一致 + 反力/位移一致
  [ok] saveBinary/loadBinary 往返（JSON 与字节均一致）
  [ok] 多步中途快照 → JSON/二进制恢复续算 == 连续运行
  [ok] 旧快照（无 imposedMotions 字段）兼容 → 空列表
  [ok] 畸形快照（未知 series type）→ badArgs
  [ok] 畸形快照（dof 越界）→ badArgs

OK: M7-10 imposedMotion example complete (34/34 checks).
```

```text
$ node examples/recorder_sampling.js
=== 1) 2D 悬臂梁 every=2/3/20 采样 vs every=1 过滤 ===
  [OK] reference every=1 has 10 samples
  [OK] every=2 samples == filtered every=1 (bitwise)  times=[2,4,6,8,10]
  [OK] every=3 samples == filtered every=1 (bitwise)
  [OK] every=20 > 10 steps → empty samples
  [OK] every=2 element recorder also filtered
  [OK] envelope every=2 == manual sampled extrema  max=1.5750e+0 @10
  [OK] envelope every=3 == manual sampled extrema
  [OK] envelope every=20 → count=0 / NaN getters
  [OK] getters every / stepsSinceRecord reflect phase
  [OK] run(1)×7 == run(7) (JSON bytes)
  [OK] 7 steps: every=2 → 3 samples, every=3 envelope → 2 samples (phase 1)
=== 2) 快照相位续算（JSON + binary）===
  [OK] continuous 6 steps: every=2 → 3, every=3 → 2 samples
  [OK] cut=1 (phase 1/1): fields + roundtrip + resume bytes
  [OK] cut=2 (phase 0/2): fields + roundtrip + resume bytes
  [OK] cut=3 (phase 1/0): fields + roundtrip + resume bytes
  [OK] cut=4 (phase 0/1): fields + roundtrip + resume bytes
  [OK] cut=5 (phase 1/2): fields + roundtrip + resume bytes
  [OK] odd/even mid-phase snapshots resume phase-identical
=== 3) 选项校验与快照畸形 / 旧快照 ===
  [OK] every 0/-1/1.5/'2'/true/2^32 → badArgs (messages contain every)
  [OK] every NaN/±Infinity → nonFinite
  [OK] every null → default 1
  [OK] unknown key still badArgs
  [OK] malformed snapshot every=0 / phase>=every / every=1.5 → badArgs
  [OK] old snapshot without timing fields defaults 1/0 (re-emit byte-identical)

OK: M7-12 recorder_sampling (24/24 checks).
```

```text
$ node examples/vector_recorder.js
...（1) 宽度/通道布局 vs 标量；2) 时程四响应；3) every 组合；4) 快照续算/畸形/旧快照；5) 参数矩阵/Envelope 不支持/toCSV）

OK: M7-13 vector_recorder (34/34 checks).
```

```text
$ node examples/corotational_beam.js
1) 小变形极限 vs ElasticBeamColumn2D + Linear 一步语义
...
7) 校验错误（失败不改状态）+ 快照往返/续算/旧快照/畸形

OK: M7-14 CorotationalBeam2D example complete (31/31 checks).
```

```text
$ node examples/penalty_constraints.js
1) equalDOF penalty 1D：transformation 对照 / α 扫描 1/α / 约束力 / 平衡
...
6) 快照：JSON/二进制往返、续算、transform 字节不变、畸形 badArgs

OK: M7-15 penalty constraints example complete (54/54 checks).
```

```text
$ node examples/recorder_file_sink.js
1) 初文件与每次 run 刷新（scalar/vector/text/every/元素字段）
...
5) 浏览器入口拦截（静态检查）与 d.ts

OK: M7-16 recorder file sink example complete (34/34 checks).
```

共 **43** 个示例（全部 `node examples/*.js` 可跑；`save_restore_pushover.js` 退出码 0 且末行 `PASS`）。
