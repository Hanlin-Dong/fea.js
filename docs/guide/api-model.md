# API · `Model` 与 `Node`

## `Model`

```js
const m = new Model({ ndm: 2, ndf: 2 });
```

| 选项 | 类型 | 说明 |
|---|---|---|
| `ndm` | `number` | 空间维数（1–3，整数） |
| `ndf` | `number` | 每节点自由度数（1–6，整数） |

每个 `Model` 独立（无全局单例）：多个模型互不影响。

### 方法（M1）

| 方法 | 返回 | 说明 / 错误 |
|---|---|---|
| `addNode(tag, ...coords)` | `Node` | `coords` 个数必须 = `ndm`。重复 tag → `badArgs`；坐标 `NaN`/`Inf` → `nonFinite` |
| `addElement(spec)` | `ElementRef` | `spec` 可为 `new Truss({...})` / `new ElasticBeamColumn2D({...})` / `new ElasticBeamColumn3D({...})` / `new ZeroLengthSection({...})` / `new DispBeamColumn2D({...})` / `new ForceBeamColumn2D({...})` / `new FourNodeQuad({...})` / `new Tri31({...})` / `new SSPquad({...})` / `new Brick({...})` / `new SSPbrick({...})` / `new ShellMITC4({...})`（按 `spec.kind` 分派；未知 kind → `badArgs`）；单元 tag 自动分配（1,2,3…）；引用的节点必须已存在（`notFound`） |
| `addShellMITC4(spec)` | `ElementRef` | 等价于 `addElement(new ShellMITC4({ nodes, section }))`（**M4-03**；模型须 `ndm=3, ndf=6`；壳截面须真实 `ElasticMembranePlateSection`） |
| `rigidDiaphragm({ direction, master, nodes })` | `void` | 刚性隔板主从约束（**M4-03，仅静力**）：`direction` = 平面法向轴 `1|2|3` 或 `"x"|"y"|"z"`（1=yz、2=xz、3=xy 平面）；`master` 真实 `Node` 句柄；`nodes` 非空 slave `Node[]`；校验 `ndm=3, ndf=6`、master/slave 存在、非重复、不含 master、同平面（沿法向坐标容差 `1e-9·max(1,尺度)`，否 `badArgs` 消息含 `plane`）；可从多个隔板/多层；静力 `Linear`/`Newton` 走主从变换；`transient` / `DisplacementControl` 返回 `unimplemented` |
| `equalDOF(master, slave, dofs, opts?)` | `void` | 等自由度约束（**M7-09，仅静力**；**M7-15 可选罚函数法**）：从节点 `slave` 的 `dofs`（**1-based** 整数数组，非空、每项 `1..=ndf`、同一调用内不重复）与主节点 `master` 的同号 dof 相等（`u_s[d] = u_m[d]`）。`master`/`slave` 须为真实 `Node` 句柄；`master != slave`；节点须存在。错误：缺失/非 Node 句柄/非数组/空/非数/字符串/非整数/越界 → `badArgs`（消息含 `1-based`、`1..=ndf`）；`NaN`/`±Infinity` → `nonFinite`；节点不存在/自约束/重复 dof/同一从 dof 重复约束（含与 `rigidLink` / 隔板从 dof 冲突）→ `badArgs`。主从链（`A←B←C`）允许、环在求解期 `badArgs`（`cyclic`）；主 dof 固定 → 从 dof 约束为 0；从 dof 已固定 → 求解期 `badArgs`。与 `rigidDiaphragm` 共用主从变换 `u_full = T·u_retained`：静力 `LoadControl`（`Linear` / `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）与 `MinUnbalDispNorm` 支持；`DisplacementControl` / `ArcLength` / 时程（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`。快照 `toJSON()` 的 `equalDofs: [{master, slave, dofs}]`（0-based dofs）。**罚函数法（M7-15）**：可选第 4 参数 `opts = { method?: "transformation" \| "penalty", alpha?: number }`（省略/`undefined`/`null`/`{}` → 变换法；`method:"penalty"` 时 `alpha` 缺省 `1e8`，须有限且 `> 0`；`<=0`/字符串/布尔/对象/数组 → `badArgs`，`NaN`/`±Infinity` → `nonFinite`；未知键/数组/非对象/未知 method/仅变换法却带 `alpha`/多余实参 → `badArgs`；失败不改状态）：`g = bᵀu`、`f_pen = α g b`、`K_pen = α b bᵀ`；**不可与变换法约束或 `rigidDiaphragm` 混用**（双向 `badArgs`，`cannot mix`）；纯 penalty 模型走自由 dof 路径：静力 `LoadControl` 7 算法、`MinUnbalDispNorm`、`DisplacementControl`（`Linear` 除外）、`ArcLength`（`NewtonRaphson`/`ModifiedNewton`）支持；`transient`（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（消息含 `penalty`）；`reactions()` 含罚力（`R = f_int + f_pen − P`）。快照：transform 条目形态/字节不变；penalty 条目追加 `method:"penalty"` + `alpha`（严格校验） |
| `rigidLink(type, master, slave, opts?)` | `void` | 刚性连接约束（**M7-09，仅静力**；**M7-15 可选罚函数法**）：`type` = `"bar"`（刚杆：从节点全部**平动** dof `ux,uy`（2D）/ `ux,uy,uz`（3D）/ `ux,uy`（`ndf=2`）= 主节点，**转动不约束**）或 `"beam"`（刚梁：从节点全部 dof 按主节点小转动刚体运动学：2D `ndm=2, ndf=3` → `ux_s = ux_m − (y_s−y_m)·rz_m`、`uy_s = uy_m + (x_s−x_m)·rz_m`、`rz_s = rz_m`；3D `ndm=3, ndf=6` → `u_s = u_m + θ_m × (x_s−x_m)`（`ux_s = ux_m + Δz·ry_m − Δy·rz_m` 等）、`θ_s = θ_m`）。`type` 非字符串/未知 → `badArgs`；节点不存在/自约束/同一从 dof 重复约束（含与隔板冲突）→ `badArgs`；`"beam"` 的 `(ndm, ndf)` 非 `(2,3)`/`(3,6)`（含 `ndf=2` 无转动、`(3,3)` 等）→ `badArgs`；`"bar"` 对任意 `(ndm, ndf)` 合法。支持范围 / 不支持路径同 `equalDOF`；`opts`（`{ method?: "transformation" \| "penalty", alpha? }`）同 `equalDOF`（罚函数 `g`：bar `u_s[d] − u_m[d]`；beam 2D `ux_s − ux_m + Δy·rz_m`、`uy_s − uy_m − Δx·rz_m`、`rz_s − rz_m`；beam 3D `u_s − u_m − θ_m × Δx`、`θ_s − θ_m`；`f_pen = α g b`、`K_pen = α b bᵀ`；链各行独立）；快照 `rigidLinks: [{type, master, slave}]`（penalty 条目追加 `method`/`alpha`）；旧快照缺字段 → 空列表 |
| `plainPattern(series?)` | `PlainPattern` | 新建一个 Plain 荷载模式；`series` 可选 `new LinearSeries({factor?})`（默认）/ `new ConstantSeries({factor?})` / `new Path({...})` / `new Trig({...})`；`PlainPattern` 有 `nodalLoad(node, opts)` 与 `eleLoad(el, opts)`（连续体体/边/面荷载，2D 用 `edge`、3D 用 `face`，二者同义互斥） |
| `analysis(kind, opts?)` | `Analysis` | `kind`：`"static"`（`opts = { solver?, integrator?, algorithm? }`）或 `"transient"`（`opts = { dt, solver?, integrator?: Newmark | HHT | TRBDF2, algorithm? }`，M3-01/M3-05）；见 [api-analysis](api-analysis.md) |
| `rayleigh(opts)` | `void` | Rayleigh 阻尼 `C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c`（M3-01/M3-05；`K_t` 当前切线、`K_0` 段首切线、`K_c` 上一收敛步切线）。`{ alphaM?, betaK?, betaKinit?, betaKcomm? }` 均缺省 0、须 `≥ 0`（负 → `badArgs`，非有限 → `nonFinite`）；每次调用重置 `K_0`/`K_c`；未知键 → `badArgs` |
| `imposedMotion(opts)` | `void` | 规定节点位移时程（**M7-10，仅静力 `LoadControl`**）：`{ node: Node, dof: number, series: LinearSeries \| ConstantSeries \| Path \| Trig }`。`node` 真实 `Node` 句柄；`dof` **1-based** 整数值 `1..=ndf`（固定与未固定 dof 均可；未固定 dof 视为约束 dof、不进自由表）；`series` 复用 `uniformExcitation` 的序列解析。每步末 `t_new = t_old + stepSize` 令该 dof 位移 = `series.factor_at(t_new)`（`disp == dispCommit == series(t_new)`），其余自由 dof 按平衡求解（线性 `K_ff u_f = P_f − K_fc u_c` / Newton 迭代）；`reactions()` 仍为全 dof `f_int − P`（规定 dof 反力非零且平衡）。**t=0 初始状态**：创建成功即 `disp = dispCommit = series(0)`（`Path` 首值、`Constant` 常数立即生效；`Linear` 为 0），不求解、不改反力。校验：未知键/缺键/非对象/裸 Node 句柄/非法 `series` → `badArgs`；`dof` 非数/字符串/布尔/`null`/小数/越界 → `badArgs`（消息含 `1-based`、`1..=ndf`），`NaN`/`±Infinity` → `nonFinite`；节点不存在/`dof >= ndf`/重复 `(node, dof)`/该 dof 为 `equalDOF`·`rigidLink`·`rigidDiaphragm` 从 dof → `badArgs`（`already constrained`）；模型存在任意主从约束 → `unimplemented`；`series` 初值非有限 → `nonFinite`；失败不改状态。**与 `rigidDiaphragm` / `equalDOF` / `rigidLink` 双向互斥**（已有 imposedMotion 时创建这些约束 → `unimplemented`）。支持：`LoadControl`（`Linear` / `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）；`DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` / 时程（含 `run(0)`）/ `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（消息含 `imposedMotion`）。快照 `toJSON()` 的 `imposedMotions: [{node, dof, series}]`（`dof` 0-based；旧快照缺字段按空列表兼容；恢复不重放 `series(time)`） |
| `modalDamping(opts)` | `void` | 模态阻尼（**M7-08**）：`{ ratios: [[modeIndex, zeta], ...] }` → `C_modal = M Φ diag(2 ζ_i ω_i) Φᵀ M`（自由 dof 子空间；`Φ`/`ω` 取自**调用时刻**切线 `K` 与质量 `M` 的前 `max_mode+1` 阶 M-归一振型，与 `eigen` 同源只读）。`ratios` 非空、`mode` 0-based 整数、重复 mode 拒绝、`0 ≤ ζ < 1`、`mode < n_free`；`K` 非 SPD / `M` 全零 / 无自由 dof → `badArgs`；`rigidDiaphragm` → `unimplemented`；未知键/非对象/非法 pair → `badArgs`，`ζ`/mode 非有限 → `nonFinite`。成功后**清空 Rayleigh 4 项与 `K_0`/`K_c`**（互斥、后设置者生效）；仅 `Newmark`/`HHT`/`TRBDF2`/`GeneralizedAlpha` 支持（`ExplicitDifference` → `badArgs`，`run(0)` 也校验）；启用期间 `toJSON()`/`saveBinary()` → `unimplemented`（消息含 `modal damping`）；`C_modal` 稠密 `O(n_free²)` → 小-中模型 |
| `clearModalDamping()` | `void` | 清除模态阻尼，回到默认无阻尼（快照、显式积分器恢复可用） |
| `uniformExcitation(opts)` | `void` | 地震动激励（M3-03）：`{ direction, series }`；`direction` = `1..ndm`（1 = x）或平动 dof 名 `"ux"`/`"uy"`/`"uz"`；`series` = `LinearSeries`/`ConstantSeries`/`Path`/`Trig`（其 `factor_at(t)` 即地面加速度 `a_g(t)`）；等效荷载 `P_eff(t) = −a_g(t)·(M·r_dir)`。可多次调用叠加；未知键/越界 → `badArgs` |
| `loadConst(opts?)` | `void` | 冻结**调用时已存在**的 Plain / UniformExcitation 模式（M3-03）：`loadConst()` 按当前 `time` 冻结、`time` 不变；`loadConst({ time })` 冻结后把 `time` 设为它。之后这些模式荷载不随 `t` 变（`dP/dt = 0`），`time` 仍可推进；之后新增的模式不冻结 |
| `setTime(t)` | `void` | 直接设 `time = t`（M3-03）；不改变已冻结的荷载 |
| `reactions()` | `Float64Array` | 长度 `n_nodes · ndf`，按节点 tag 升序 × dof 顺序；自由 dof 上 ≈ 0，固定 dof 上是支座反力；有主从约束（`rigidDiaphragm` / `equalDOF` / `rigidLink`）时从节点受约束 dof 与主节点被约束方向上是约束反力（全 dof `f_int − P`，总反力平衡外载） |
| `systemMatrix()` | `{ n, values, rowIndices, colIndices }` | 全局切线刚度（**完整 dof**，不消去约束；dof 编号 = 节点 tag 升序 × ndf；有主从约束（隔板 / equalDOF / rigidLink）时仍为**未凝聚**完整 `K`）。坐标格式稀疏：`values/rowIndices/colIndices` 为 `Float64Array` / `Uint32Array`（同位多条相加）；`systemMatrix({ binary: true })` → `ArrayBuffer`（M3-06，COO 字节布局） |
| `massMatrix()` | `{ n, values, rowIndices, colIndices }` | 全局**质量矩阵** `M` COO（M3-04；与 `systemMatrix()` 同形）：节点对角质量 + 单元质量（M3-02 / M3-07：`Truss` / `ElasticBeamColumn2D` / `ElasticBeamColumn3D` / `DispBeamColumn2D` / `ForceBeamColumn2D`）。`n = n_nodes · ndf`；`massMatrix({ binary: true })` → `ArrayBuffer`（M3-06） |
| `recorder(opts)` | `Recorder` | 记录器（M3-04；**M7-07** 单元字段泛化；**M7-12** 采样间隔 `every`；**M7-13** 多节点/多自由度向量）。节点：`{ node, dof, response?, every? }`（`response` = `"disp"`（默认）/`"vel"`/`"accel"`/`"reaction"`）；**多节点向量（M7-13）**：`{ nodes: Node[], dofs: Array<string|number>, response?, every? }`（`nodes` 非空 `Node` 句柄数组，`dofs` 非空 1-based 整数或 dof 名数组，`response` 缺省 `"disp"`；通道宽度 `width = nodes.len() * dofs.len()`，**第 c 通道 = `nodes[c / dofs.len()]` 的 `dofs[c % dofs.len()]`**（节点外层/dof 内层，**保持输入顺序、不排序、允许重复**）；`values` 扁平：第 s 样本第 c 通道 = `values[s*width + c]`，`values.len() == times.len()*width`，`times` 每样本 1 个；`Recorder.width` getter（标量 1）。不可与 `node`/`dof`/`element`/`field`/`component` 混用（`badArgs`）；`nodes`/`dofs` 缺失、非数组、空、元素非 `Node` 句柄 / 非法 dof / 越界 → `badArgs`（`dof` 为 `NaN`/`±Infinity` → `nonFinite`）；仅 `recorder` 支持，`envelopeRecorder({ nodes, dofs, ... })` → `badArgs`）；单元：`{ element, field, component?, every? }`，`field` ∈ `"axialForce"`（标量）/ `"basicForce"` / `"basicDeformation"` / `"sectionForce"` / `"sectionDeformation"` / `"stress"` / `"strain"`（向量按 `Element` 响应展平顺序取分量），`component` 为 0-based 非负整数（默认 0；`null`/`undefined` 视同缺省；`axialForce` 仅 0 合法）。`every` = 采样间隔（正整数 `1..=4294967295`，默认 1；`null`/`undefined` 视同缺省 1；`NaN`/`±Infinity` → `nonFinite`，`0`/负数/小数/字符串/布尔/对象/数组/超上限 → `badArgs`，消息含 `every`）：每 `every` 个成功步（第 `every`、`2·every`… 个成功步）记 `(time, value)`；失败步/`run(0)` 不推进相位。每个成功步自动计数；返回 `Recorder`：`values()` → `Float64Array`（标量逐样本 1 值；向量为扁平 `times.len()*width` 值）、`times()` → `Float64Array`（每样本 1 个时刻）、`length`（采样样本数 = `times().length`，向量时 `values().length == length*width`）、`width`（通道宽度，标量 1；只读 getter）、`every` / `stepsSinceRecord`（只读 getter）、`toCSV()` → `string`（`width=1` 为 `time,value` + 每样本一行；`width>1` 为 `time,c0,c1,...,c{width-1}` + 每样本一行 `width` 列）、`clear()`（清历史并把相位归零，`every`/`width` 不变）。未知键/未知 `field`/非负整数外 `component`/该单元不支持字段/`component` 越界/非法 `every` → `badArgs`（消息含元素 tag/field/component 或 `every`）；节点或单元不存在 → `notFound`；旧 `{ element, field: "axialForce" }`（`component` 缺省/`null`/0）对不支持轴向力的元素保持 `unimplemented`（与 `el.axialForce()` 一致）；节点选项 `component:null`/`field:null`/`response:null` 视同未给；记录时响应缺失或变短 → 记 `NaN`。**文件 sink（M7-16，仅 Node 入口 `dist/index.js`）**：可选 `sink: "path" | { path, format?: "csv" | "text" }`（缺省 `csv`；字符串 = `{ path, format: "csv" }`；对象仅 `path`/`format`，`path` 非空字符串；`sink: undefined` 视同未给；非法 sink → `FeaError("badArgs")` 且不创建 recorder）；创建时同步覆盖写初文件（仅表头文本）；**每次 `Analysis.run()` 成功后**同步覆盖写完整当前内容 `rec.toCSV()`（`static`/`transient`/`run(0)` 均刷新；`run` 抛错不刷新；`every`/向量多列原样）；`Recorder.flushSink()` 手动重写（无 sink no-op）；同 model 多 sink 独立；`envelopeRecorder` 无 CSV/text 导出 → 传 sink `badArgs`；写失败抛原始 Node 错误（创建期失败：recorder 已创建但 sink 未登记；刷新失败：run 已推进）；`sink` 不进入 `toJSON()`/`saveBinary()` 快照（恢复模型无 sink）；本库仅 `toCSV()`（无 `toText()`），`format:"text"` 写入同一文本导出；浏览器入口含 `sink` → `FeaError("badArgs")`（消息 `recorder sink is only available in the Node entry (fea.js/dist/index.js)`）且不引入 `node:fs`。详见 [api-analysis](api-analysis.md) |
| `envelopeRecorder(opts)` | `EnvelopeRecorder` | 包络记录器（M3-06；**M7-07** 同步支持单元新字段/分量；**M7-12** 同步支持 `every`；**M7-13** 不支持多节点向量 `{ nodes, dofs }` → `badArgs`，消息含 `envelopeRecorder`/`nodeSet`）：标量选项/校验同 `recorder(opts)`；每 `every` 个成功步纳入一次极值：`max()`/`min()`/`absMax()` 与首次达到时刻 `maxTime()`/`minTime()`/`absMaxTime()`（无样本 → `NaN`；NaN 样本计 `length` 不参与极值）；`length` = 采样样本数、`every` / `stepsSinceRecord`、`clear()`（清空并把相位归零）；**不支持 `sink`**（无 CSV/text 导出，传 sink → `FeaError("badArgs")`，仅 `recorder` 支持文件 sink） |
| `toJSON()` | `string` | 模型 JSON（`version: 1`，可读、字段顺序确定）：`{ version, ndm, ndf, time, nextElemTag, stamp, nodes[], elements[], diaphragms[], equalDofs[], rigidLinks[], imposedMotions[], patterns[], rayleigh, rayleighK0, rayleighKc, trbdf2, arcLengthPrevDu, recorders[], envelopes[] }`（`equalDofs: [{master, slave, dofs}]` 0-based；`rigidLinks: [{type:"bar"|"beam", master, slave}]`；`imposedMotions: [{node, dof, series}]`（`dof` 0-based；`series` 为 `Linear`/`Constant`/`Path`/`Trig` 格式）；旧快照缺这些字段按空列表兼容）（`arcLengthPrevDu` 为 `null` 或自由 dof 方向向量；旧快照缺省按 `null` 兼容）。保存**完整状态**（committed + trial：节点位移/速度/加速度/反力、材料内部历史、纤维/积分点状态、荷载冻结、Rayleigh 缓存、TRBDF2 奇偶/历史）。`recorders` / `envelopes`（**M7-07**；**M7-12** `every`/`stepsSinceRecord`；**M7-13** 向量 `nodeSet`）：`{ spec, every, stepsSinceRecord, times, values }`（`values` 扁平，长度 = `times.len()*width`；标量 `width=1` 即等长）与 `{ spec, every, stepsSinceRecord, count, max, maxTime, min, minTime, absMax, absMaxTime }`；`spec` 为 `{ kind:"node", node, dof, response }`、`{ kind:"nodeSet", nodes:[tag...], dofs:[0-based...], response }`（M7-13：`nodes`/`dofs` 非空整数数组、重复允许、`< ndf`、节点存在；`width = nodes.len()*dofs.len()`；第 s 样本第 c 通道 = `values[s*width + c]`；`envelopes` 不得为 `nodeSet`）或 `{ kind:"element", element, field, component }`（旧 `ElementAxial` 规范化为 `axialForce`/0）；`every` = 采样间隔（缺省 1）、`stepsSinceRecord` = 采样相位（`0 <= phase < every`，缺省 0；旧快照缺字段按 1/0 兼容，显式非法值 → `badArgs`）；recorder 样本值的非有限数用字符串 `"NaN"` / `"Infinity"` / `"-Infinity"` 编码；envelope 极值/时刻只允许全 `NaN`（空或全 NaN 样本）或全有限（`count>0` 的 `±Infinity` → `badArgs`），并校验 `max>=min`、`absMax` 与时刻自洽关系（`times` 必须有限）；旧快照缺这两个字段按空列表兼容。`uniformExcitation` 非空或含插件/JS class 自定义对象 → `unimplemented`（消息 `cannot serialize …`） |
| `Model.fromJSON(json)` | `Model` | 静态方法；`json` 为字符串或普通对象；重建模型与状态。恢复后重新 `analysis(...)` 配置并 `run`（求解配置不保存）；句柄用 `m.node(tag)` / `m.element(tag)` 取。非法 JSON/非有限数 → `io`；坏版本/未知 `type`/缺字段/长度不符/未知字段（顶层与所有已知对象层级，消息含路径与键名）/状态数组长度或索引越界/后续积分点截面参数与 `sections[0]` 不一致 → `badArgs`；全部在 `fromJSON` 阶段抛出（不进入续算） |
| `saveBinary()` | `Uint8Array` | 二进制快照（帧：魔数 `FEAJSNAP` + 版本 1 + 48 B 头 + 逐对象记录 `(type_name, tag, payload)` + FNV-1a-32 校验，LE；`Session` 记录含 `recorders`/`envelopes`）；比 JSON 更紧凑（pushover 示例约 0.47×）。不支持对象同 `toJSON()` → `unimplemented`（`uniformExcitation` / 自定义） |
| `Model.loadBinary(bytes)` | `Model` | 静态方法；`bytes` 为 `Uint8Array` / `ArrayBuffer` / 任意 `ArrayBufferView`（`DataView`、其他 TypedArray 按原始字节视图，尊重 `byteOffset`/`byteLength`；Node `Buffer` 可用）；facade 归一化后交给 wasm；非以上类型（`number[]`/字符串/`null` 等）→ `badArgs`。按 `type_name` 路由到内置类型表；截断/坏校验/坏负载 → `io`；坏魔数/坏版本/非 0 flags/未知 `type_name`/重复或错配 tag/未知字段/状态数组长度或索引越界/截面参数不一致 → `badArgs`；不 panic |
| `node(tag)` | `Node` | 按 tag 取节点句柄（恢复后的模型常用）；不存在 → `notFound` |
| `element(tag)` | `ElementRef` | 按 tag 取单元句柄；不存在 → `notFound` |
| `eigen(numModes?)` | `EigenResult` | 特征值 / 模态分析（**M7-02**）：自由 dof 上 `K φ = λ M φ`（当前切线刚度 `K` + 节点/单元质量 `M`）；`numModes` 正整数（缺省 1）或 `{ numModes? }`；返回 `{ numModes, eigenvalues[], frequencies[], periods[], modeShapes: Float64Array[] }`；振型 M-归一 `φᵀMφ=1`、固定 dof 为 0；真正只读（在模型克隆上装配切线，调用前后 `toJSON()` 逐位一致）。`K` 非正定 / 奇异（机构）/ 无自由 dof / `numModes` 越界 / 无质量 → `badArgs`；有主从约束（隔板 / equalDOF / rigidLink）→ `unimplemented` |
| `responseSpectrum(opts)` | `ResponseSpectrumResult` | 反应谱分析（**M7-06**）：`{ spectrum: [[T,Sa],...], direction, numModes?, combine?: "SRSS"\|"CQC", damping? }`；基于 `eigen` 模态 + `Sa(T)` 分段线性插值（范围外端点常值外推）→ 参与系数 / 有效模态质量 / 谱位移 / 模态基底剪力 → SRSS / CQC 组合；`direction` **必填** 0-based 每节点 dof 索引；返回 `{ numModes, direction, combine, damping, totalMass, modes[], combined{ displacements: Float64Array, baseShear, massRatioSum, combine }, modeCorrelation }`；只读（`toJSON()` 逐位一致）。详见下文 |

> **save / restore 支持范围**（`version = 1`）：节点全字段 · 8 内置单轴材料（`Elastic`/`ElasticPP`/`Steel01`/`Steel02`/`Concrete01`/`Concrete02`/`Concrete04`/`BoucWen`，参数 + committed/trial 全字段）· `ElasticIsotropic` · `FiberSection2D`（纤维与每纤维材料状态）· `ElasticMembranePlateSection`（随 `ShellMITC4`）· 14 内置单元（`Truss` / `ElasticBeamColumn2D/3D` / `DispBeamColumn2D` / `ForceBeamColumn2D` / `ZeroLengthSection` / `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` / `ShellMITC4` / `TwoNodeLink` / `CorotationalBeam2D`）· `PlainPattern`（`LinearSeries`/`ConstantSeries`/`Path`/`Trig` + 节点荷载与 `eleLoad` 折算后的条目 + `loadConst` 冻结因子）· 隔板 · `equalDOF` / `rigidLink` · `imposedMotions` · `time` · Rayleigh 4 项与切线缓存 · TRBDF2 奇偶/历史 · **`recorders` / `envelopes`（M7-07：规格 + 历史/包络，NaN/±Inf 用字符串标签；M7-12：`every`/`stepsSinceRecord` 采样相位；M7-13：`nodeSet` 向量规格 + 扁平 `values` 长度 `times.len()*width`，恢复后续算一致）**。
> **不支持**（明确 `unimplemented`，不静默丢弃）：`uniformExcitation` 非空；插件（原生 / WASM）与 JS class 自定义材料/单元；跨版本（仅 version 1）。`eleLoad` 只保留折算后的等价节点荷载（不保留原始体/面荷载规格）；求解器/积分器/步长等分析配置不保存。**未知 JSON 字段**严格拒绝（顶层与所有已知对象层级，`badArgs` 含路径与键名，不静默忽略）；恢复时校验全部 state 数组长度、`points/weights/sections` 与积分规则一致性、`sectionDeformations/Forces` 行数、`rayleighK0/Kc` 稀疏索引 `< ndof` 且无重复、TRBDF2 历史长度、节点/pattern 数组长度、`recorders`/`envelopes` 规格与历史（`values.len() == times.len()*width`（`nodeSet` 的 `width = nodes.len()*dofs.len()`，标量 1）、`nodes`/`dofs` 非空整数/节点存在/`< ndf`、`component`/字段合法、包络 `count`/极值自洽、`envelopes` 禁止 `nodeSet`），以及 `sections[1..]`/`materials[1..]` 的几何/材料参数与原型一致（state 可不同）。详见 [`docs/specs/M6-5-save-restore.md`](../specs/M6-5-save-restore.md)。

**示例：中断 / 恢复 pushover**

```js
const json = m.toJSON();                 // 可读 JSON（可存文件/传输）
const m2 = Model.fromJSON(json);         // 重建完整模型与状态
const n2 = m2.node(2);                   // 取回节点句柄
const el = m2.element(1);                // 取回单元句柄
m2.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
}).run(1);                               // 从保存的 trial/commit 状态继续

const bytes = m.saveBinary();            // Uint8Array
const m3 = Model.loadBinary(bytes);      // 与 JSON 恢复逐位一致
```

> 其他未实现选项：`numberer` / `constraints` 传了 → `unimplemented`（不静默忽略）；`dispose` 等见 [02 开发计划](../../02-feajs-开发计划.md)。

### 示例

```js
const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);     // tag 1，坐标 (0, 0)
const n2 = m.addNode(2, 144, 0);
const n4 = m.addNode(4, 72, 96);   // tag 不必连续
```

## `Node`

`m.addNode(tag, ...coords)` 返回的句柄。

| 成员 | 类型 | 说明 |
|---|---|---|
| `node.tag` | `number`（getter） | 节点 tag |
| `node.fix(...dofs)` | `void` | 固定 dof：`"ux" \| "uy" \| "uz" \| "rx" \| "ry" \| "rz" \| "all"` 或 1-based 数字（`1` = ux）。未知名字 / 越界 → `badArgs` |
| `node.isFixed(dof)` | `boolean` | 该 dof 是否固定（`dof`：dof 名或 1-based 数字；未知/越界 → `badArgs`） |
| `node.disp()` | `Float64Array` | 当前位移（长度 `ndf`） |
| `node.coords()` | `Float64Array` | 节点坐标（长度 `ndm`） |
| `node.mass({ ux?, uy?, uz?, rx?, ry?, rz? })` | `void` | 对角质量（M3-01；未给的 dof = 0；`< 0` → `badArgs`，NaN → `nonFinite`，未知键 → `badArgs`） |
| `node.vel()` | `Float64Array` | 速度（最近提交，长度 `ndf`；M3-01） |
| `node.accel()` | `Float64Array` | 加速度（最近提交，长度 `ndf`；M3-01） |

```js
n1.fix("ux", "uy");   // 固定两个平动
n1.fix("all");        // 固定全部 ndf 个 dof
n1.fix(1, 2);         // 1-based dof 编号，等价于 "ux","uy"
```

> 提示：固定全部 = `fix("all")`，不要写 `fix("ux","uy","uz","rx","ry","rz")`（`ndf` 小于 6 时会报越界 `badArgs`）。

### 读取结果

```js
n4.disp();            // Float64Array(2) [0.5300927771322838, -0.1778936384693177]
n4.disp()[0];         // ux
n4.disp()[1];         // uy
```

- 返回的是**拷贝**：改它不影响模型内部状态。
- 位移在 `a.run(...)` 成功后更新（= 最近一次 commit 的值）；失败时保持在上一个收敛步。

### 多 Model 共用

`Node` 句柄绑定它自己的 `Model`。把 A 模型的 `Node` 传给 B 模型的 `addElement` 不会「串模型」：
`Truss` 构造时只存 tag；`B.addElement(...)` 若在 B 里找不到该 tag → `notFound`。

## `m.systemMatrix()` 的返回

```js
const sm = m.systemMatrix();
// { n: 8, values: Float64Array, rowIndices: Uint32Array, colIndices: Uint32Array }
```

- 坐标三元组（COO）格式：第 `t` 个非零元 = `(rowIndices[t], colIndices[t], values[t])`。
- `n` = 总 dof 数 = `节点数 × ndf`；dof 编号 = **节点 tag 升序 × ndf**（与 `reactions()` 同一顺序）。
- 矩阵是**未消去约束**的全局切线刚度 `K`：固定 dof 的行/列也在（求解时实际划去）。
- 线性弹性下它是常数；以后（M2 非线性）是「当前状态」的切线刚度。
- 性质：对称；刚体平动是零能模态（每行和 = 0）；`K·u = R + P`（u=位移、R=反力、P=外载）。

## `m.eigen(numModes?)` — 特征值 / 模态（M7-02）

```js
const res = m.eigen(3);          // 或 m.eigen() / m.eigen({ numModes: 3 })
res.numModes;                    // 3
res.eigenvalues;                 // [λ1, λ2, λ3]（升序；K φ = λ M φ）
res.frequencies;                 // [ω1, ω2, ω3] rad/s（ω = √λ）
res.periods;                     // [T1, T2, T3] s（T = 2π/ω = 1/f）
res.modeShapes[0];               // Float64Array(节点数 × ndf)，固定 dof 处 0，M-归一（φᵀ M φ = 1）
```

- 自由 dof 上广义特征问题 `K φ = λ M φ`：`K` = 当前状态切线刚度（与 `m.systemMatrix()` 同一装配，未凝聚
  完整 dof 中划去固定 dof）；`M` = 质量矩阵（`m.massMatrix()` 同源：节点 `node.mass()` + 单元 `rho` /
  `consistent`）。
- 算法（自写、无新依赖）：`K` Cholesky `L Lᵀ` → `C = L⁻¹ M L⁻ᵀ` → 循环 Jacobi 对称特征分解 → 取最大 `μ = 1/λ`
  → `φ = L⁻ᵀ y`；振型按 `φᵀ M φ = 1` 归一，最大幅值分量取正号；`eigenvalues` 升序。
- 振型向量顺序：节点 tag 升序 × `[ux, uy, (uz), rx, …]`（与 `reactions()` / `systemMatrix()` 同一 dof 编号）；
  长度 = `节点数 × ndf`。
- **不修改模型状态（真正只读）**：切线/质量装配在模型克隆上进行，不 commit、不改 `time` / 位移 / 反力 / 材料
  trial/committed 状态 / 单元查询缓存（Truss `length`/`dir`）；调用前后 `toJSON()` 逐位一致（冷启动与预热均成立）；
  可随时调用，之后可继续
  `analysis(...).run()`。
- 非线性：`K` 取**当前切线**（如 `Steel01` 屈服后切线 `bE` → 频率下降）；软化 / 负切线（`K` 非正定）→ `badArgs`。
- 错误：`K` 非正定 / 奇异（机构、未约束刚体模态）→ `badArgs`（消息含 `K not positive definite`）；全固定
  （无自由 dof）/ `numModes = 0` / 超过自由 dof 数 / `M` 全零 / `M` 奇异导致可用正特征值不足 → `badArgs`；
  `rigidDiaphragm` 非空 → `unimplemented`；`numModes` 非有限 → `nonFinite`；未知选项键 / 非整数 / 负值 → `badArgs`。
- 限制：稠密 `O(n³)`（`n` = 自由 dof 数，`n ≤ 300` 可接受）；`M` 半正定（如集中质量梁转动 dof 无质量）时只返回
  有效正特征值对应模态，请求过多 → `badArgs`；无 `rigidDiaphragm` 投影；按振型阻尼见上 `m.modalDamping`；
  反应谱分析见下节 `m.responseSpectrum(opts)`。

```js
// 2D 悬臂梁（ElasticBeamColumn2D 一致质量）前 3 阶
const m = new Model({ ndm: 2, ndf: 3 });
// ... 节点 + m.addElement(new ElasticBeamColumn2D({ i, j, A, E, I, rho: 1, consistent: true })) ...
const r = m.eigen({ numModes: 3 });
console.log(r.frequencies[0], r.periods[0], r.modeShapes[0][r.modeShapes[0].length - 2]);
```

> 示例：`examples/modal_analysis.js`（悬臂梁前 3 阶 + Euler–Bernoulli 理论对照 + 残差/正交性 + Steel01 屈服前后
> 切线频率变化）。

## `m.responseSpectrum(opts)` — 反应谱分析（M7-06）

```js
const res = m.responseSpectrum({
  spectrum: [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]], // [T (s), Sa (m/s²)]
  direction: 0,          // 必填：0-based 每节点 dof 索引（ux=0, uy=1, rz=2；< ndf）
  numModes: 3,           // 可省：默认 min(自由 dof 数, 6)
  combine: "CQC",        // 可省：默认 "SRSS"
  damping: 0.05,         // 可省：默认 0.05（CQC 用；SRSS 下校验后忽略）
});
res.numModes;                    // 3
res.direction;                   // 0
res.combine;                     // "SRSS" | "CQC"
res.damping;                     // 0.05
res.totalMass;                   // M_tot = rᵀ M r（自由 dof 子空间）
res.modes[0];                    // { mode: 1, eigenvalue, omega, frequency, period, participationFactor,
                                 //   effectiveModalMass, massRatio, spectralAccel, spectralDisp,
                                 //   spectralVel, baseShear }
res.combined.displacements;      // Float64Array(节点数 × ndf)，节点 tag 升序 × ndf，固定 dof = 0
res.combined.baseShear;          // 组合基底剪力
res.combined.massRatioSum;       // Σ M_eff / M_tot
res.combined.combine;            // "SRSS" | "CQC"
res.modeCorrelation;             // number[][]：CQC 为 ρ 矩阵；SRSS 为单位阵
```

**选项**

| 选项 | 必填 | 默认 | 说明 / 校验 |
|---|---|---|---|
| `spectrum` | 是 | — | 非空 `Array` 的 `[T, Sa]` 点列（`T` 秒、`Sa` m/s²；**仅支持 `number[][]` 对**，不接受扁平数组/对象/TypedArray）。每点有限；`T >= 0` 且**严格递增**；`Sa >= 0`。空 / 负 / 重复 T / 非递增 / 形状类型错 → `badArgs`；非有限 → `nonFinite` |
| `direction` | 是 | — | **0-based 每节点 dof 索引**（如 2D 框架 `ux=0, uy=1, rz=2`；`< ndf`）。缺失/非整数/负数/越界 → `badArgs`；`NaN`/`±Inf` → `nonFinite`。注意与 `fix`/`nodalLoad` 的 1-based 或 dof 名不同 |
| `numModes` | 否 | `min(自由 dof 数, 6)` | `1..=自由 dof 数`；小数/0/负数/超界 → `badArgs`；非有限 → `nonFinite` |
| `combine` | 否 | `"SRSS"` | `"SRSS"` 或 `"CQC"`（大小写敏感）；其它/非字符串 → `badArgs` |
| `damping` | 否 | `0.05` | `0 < ζ < 1`；**SRSS 与 CQC 都校验**（非法 → `badArgs`；非有限 → `nonFinite`）；仅 CQC 组合使用，SRSS 结果与 ζ 无关 |

- 可选字段 `null` / `undefined` 视同缺省取默认；选项必须是普通对象，**未知键拒绝**（`badArgs`）。
- **插值**：分段线性；`T` 恰在谱点 → 精确取该点 `Sa`；范围外**端点常值外推**：`T <= T_min → Sa(T_min)`、
  `T >= T_max → Sa(T_max)`（不报错）。
- **计算**（只读，在模型克隆上装配 `K`/`M`，同 `eigen`）：影响向量 `r` = 每节点 `direction` dof 为 1（固定 dof 不参与）；
  `Γ_i = φ_iᵀ M r`、`M_eff_i = Γ_i²`、`M_tot = rᵀ M r`（自由 dof 子空间；固定端质量份额不计入）、`massRatio = M_eff_i / M_tot`；
  `Sa_i = interp(T_i)`、`Sd_i = Sa_i/ω_i²`、`Sv_i = Sa_i/ω_i`、`u_i = Γ_i φ_i Sd_i`（全 dof，固定 dof = 0）、
  `V_i = M_eff_i · Sa_i`（模态基底剪力，非负）。
- **SRSS**：`u[j] = sqrt(Σ_i u_i[j]²)`、`V = sqrt(Σ_i V_i²)`。
- **CQC**（Der Kiureghian 1981，等阻尼）：`ρ_ik = 8ζ²(1+r)r^{3/2}/((1−r²)² + 4ζ²r(1+r)²)`，`r = ω_i/ω_k`
  （`ρ_ii = 1`、`ρ_ik = ρ_ki`、相关矩阵正定）；`u[j] = sqrt(Σ_i Σ_k ρ_ik u_i[j]u_k[j])`、`V` 同理（负二次型截 0）。
  `ζ → 0` 时 CQC ≈ SRSS；`CQC 基底剪力 ≥ SRSS`（`ρ ≥ 0`、`V_i ≥ 0`）；位移的 CQC 与 SRSS 大小取决于各 dof 上模态贡献符号。
- **不修改模型状态（真正只读）**：`toJSON()` 调用前后逐位一致（冷启动与预热均成立）；不 commit、不改 `time`/位移/反力/材料状态；
  可随时调用，之后可继续 `analysis(...).run()`。
- **错误**：谱/选项/Damping/`numModes` 越界/`direction` 越界/全固定 → `badArgs`；非有限 → `nonFinite`；
  该方向无质量（`M_tot <= 0`，如集中质量梁的 `rz`）→ `badArgs`（消息含 `no mass in direction`）；
  `eigen` 错误透传：`K` 非正定 / 奇异（机构 / 软化负切线）→ `badArgs`（`K not positive definite`）、`M` 全零 → `badArgs`、
  可用正特征值不足（集中质量模型请求模态过多，包括默认 `numModes=min(n_free,6)` 可能触发）→ `badArgs`、
  `rigidDiaphragm` → `unimplemented`；结果溢出为非有限 → `nonFinite`。
- **限制**：仅线弹性当前切线 `K`（与 `eigen` 相同）；继承 `eigen` 限制（`K` SPD、稠密 `O(n³)`、无隔板投影、`M` 半正定/正特征值受限）；
  仅单方向 / 单点影响向量（无双向/扭转组合、无多点激励）；CQC 仅单一等阻尼 ζ；
  仅组合位移逐分量与基底剪力（不组合内力/层间位移）；无 OpenSees `responseSpectrumAnalysis` 对拍（按教材公式 clean-room）。

```js
// 3 层剪切型框架（Truss 等效每层刚度 k=1000，楼面质量 m=1）反应谱分析
const m = new Model({ ndm: 2, ndf: 2 });
const nodes = [m.addNode(1, 0, 0), m.addNode(2, 1, 0), m.addNode(3, 2, 0), m.addNode(4, 3, 0)];
nodes[0].fix("all");
for (let i = 1; i <= 3; i++) { nodes[i].fix("uy"); nodes[i].mass({ ux: 1 }); }
for (let i = 0; i < 3; i++) m.addElement(new Truss({ i: nodes[i], j: nodes[i + 1], A: 1, material: new Elastic({ E: 1000 }) }));
const spec = [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]];
console.log(m.responseSpectrum({ spectrum: spec, direction: 0, numModes: 3 }).combined.baseShear);              // SRSS
console.log(m.responseSpectrum({ spectrum: spec, direction: 0, numModes: 3, combine: "CQC" }).modeCorrelation); // ρ 矩阵
```

> 示例：`examples/response_spectrum.js`（3 层剪切型框架模态表 + SRSS/CQC 顶层位移/基底剪力/`massRatioSum` +
> 独立手算对照 + 1-DOF `u = Sd` 解析核对；11/11 checks）。
