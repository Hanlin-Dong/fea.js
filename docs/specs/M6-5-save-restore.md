# M6.5 · save / restore（模型 JSON + 二进制快照）

> 状态：**完成**（2026-12-21）—— 已入库 `25c9c0e`（M6.5 save / restore）；独立审查报告 `docs/reviews/codex-independent-review-M6.5-2026-12-21.md`（结论：1 Blocker / 1 Major / 4 Minor / 1 Nit，修订后可通过）；**历史记录**：该轮审查修订当时列在工作树（未 `git add/commit`，待父代理提交），随后已提交入库 **`9898532`**（docs 回填 `a696016`），内容：B1 快照恢复阶段精确长度/索引校验（`fromJSON`/`loadBinary` 即报 `badArgs`）、M1 多积分点截面参数与 `sections[0]` 严格一致校验、m1 `Steel02.dir ∈ {-1,0,1}`、m2 `loadBinary` 归一化 `Uint8Array`/`ArrayBuffer`/`ArrayBufferView`、m3 未知 JSON 字段路径化拒绝、m4 文档回填、n1 多步续算测试加深。
> 代码归属：`feajs-core`（`StateValue` + trait 默认 `snapshot/restore_state`）· `feajs-materials`（材料/截面状态）·
> `feajs-elements`（14 单元状态）· `feajs-io`（自写 JSON 编解码 + 二进制帧）· `feajs-api::model_io`（registry 路由与 `Session` API）·
> `feajs-wasm`（`Model.toJSON/fromJSON/saveBinary/loadBinary/node/element`）· `packages/fea.js`（facade + d.ts）。
>
> **M7-07 更新（2026-12-22）**：`recorders` / `envelopes` 从「明确不支持」移入**支持**——JSON 顶层与二进制 `Session` 记录保存
> `recorders[{spec,times,values}]` 与 `envelopes[{spec,count,max,maxTime,min,minTime,absMax,absMaxTime}]`，恢复后续算与连续运行逐字节一致；
> 旧快照缺这两个字段按空列表兼容；`uniformExcitation` 与自定义/插件对象仍 `unimplemented`。详见

> **M7-09 更新（2026-12-22）**：`equalDOF` 与 `rigidLink("bar"|"beam")` 约束从「未实现」移入**支持**——JSON 顶层 `equalDofs`
> `[{master, slave, dofs}]` / `rigidLinks` `[{type:"bar"|"beam", master, slave}]`（追加在 `diaphragms` 之后、`patterns` 之前）；
> 二进制新增记录类型 `EqualDof` / `RigidLink`（tag = 序号，位于 `Diaphragm` 之后、`PlainPattern` 之前）；旧快照缺字段/缺记录按空列表兼容；
> 恢复逐条走创建期校验（节点存在 / 自约束 / dof 范围与重复 / 同一从 dof 重复约束（含与隔板 / rigidLink 冲突）/ beam 的 ndf 要求）→ 畸形即 `badArgs`。
> **`imposedMotion` 仍未实现、仍不支持快照**（本 schema 无该对象；`uniformExcitation` 仍 `unimplemented`）。详见 §4.9 与
> [`docs/specs/M7-09-constraints-equal-dof-rigid-link.md`](M7-09-constraints-equal-dof-rigid-link.md)。（M7-10 起 `imposedMotion` 已实现并支持快照，见下）
>
> **M7-10 更新（2026-12-22）**：`imposedMotion`（规定节点位移时程）从「未实现」移入**支持**——JSON 顶层 `imposedMotions`
> `[{node, dof, series}]`（`dof` 为 0-based；`series` 复用 `Linear`/`Constant`/`Path`/`Trig` 格式；追加在 `rigidLinks` 之后、
> `patterns` 之前）；二进制新增记录类型 `ImposedMotion`（tag = 序号，位于 `RigidLink` 之后、`PlainPattern` 之前）；旧快照缺字段/缺记录
> 按空列表兼容；恢复逐条走创建校验（节点存在 / `dof < ndf` / 重复 `(node, dof)` / 与约束从 dof 冲突 → `badArgs`；模型有主从约束 →
> `unimplemented`；`series` 非法 → `badArgs`）；恢复不重放 `series(time)`（保留节点 `disp`/`dispCommit`，往返逐字节）。详见 §4.10 与
> [`docs/specs/M7-10-imposed-motion.md`](M7-10-imposed-motion.md)。`uniformExcitation` 仍 `unimplemented`。
>
> **M7-11 更新（2026-12-22）**：内置单元由 12 种增至 **13 种**——新增 `TwoNodeLink`（两节点连接单元，2D/3D，按局部方向配单轴材料，槽位可 `null` 不耦合）：
> JSON 元素条目 `{type:"TwoNodeLink", tag, i, j, materials:[材料快照|null], orientation:[…]|null, vecxz:[…]|null, state:{deformation,force,tangent,cDeformation,cForce,cTangent}}`；
> 二进制记录类型 `TwoNodeLink`（payload 同构）；旧快照不含该类型不受影响（`ELEMENT_TYPE_NAMES` 12→13，旧类型全部保留）；恢复走 `TwoNodeLink::new` 校验 +
> 以节点坐标 `validate_axes`（含 3D 缺省方向 + 有效 `vecxz` 平行 → `badArgs`）+ 材料槽位逐项 `uniaxial_from_state` + `restore_state`（槽位数量/材料类型/空槽 `null`
> 严格一致；空槽 `force/tangent/cForce/cTangent` 必须为 0，`deformation/cDeformation` 保留几何投影；未知键/畸形 → `badArgs`）。恢复路径中元素/约束引用缺失节点
> 统一包装为 `badArgs`（模式荷载引用缺失节点沿用既有 `notFound`）。详见 §4.11 与 [`docs/specs/M7-11-two-node-link.md`](M7-11-two-node-link.md)。
>
> **M7-13 更新（2026-12-22）**：`recorders[i].spec` 新增 `{kind:"nodeSet", nodes:[tag...], dofs:[0-based...], response}`
> （多节点/多自由度向量 recorder；`nodes`/`dofs` 非空整数数组、重复允许、`< ndf`、节点存在，否则 `badArgs`）；
> `values` 保持扁平且**长度必须等于 `times.len() * width`**（`width = nodes.len()*dofs.len()`；标量 `width = 1` 等价原等长校验，
> 旧消息 `must be equal` 保留）；`envelopes[i].spec` 不得为 `nodeSet`（`badArgs`）；旧快照（无 `nodeSet`/无定时字段）兼容；
> 奇/偶中断续算（静力 + transient `every=2`）与连续运行逐字节一致。详见 §4.8 与
> [`docs/specs/M7-13-vector-recorder.md`](M7-13-vector-recorder.md)。
>
> **M7-14 更新（2026-12-22）**：内置单元由 13 种增至 **14 种**——新增 `CorotationalBeam2D`（共旋弹性梁，2D 有限转动几何非线性）：
> JSON 元素条目 `{type:"CorotationalBeam2D", tag, i, j, A, E, I, rho, consistent, state:{basicDeformation:[3], basicForce:[3], forceGlobal:[6], cBasicDeformation:[3], cBasicForce:[3], cForceGlobal:[6]}}`；
> 二进制记录类型 `CorotationalBeam2D`（payload 同构）；旧快照不含该类型不受影响（`ELEMENT_TYPE_NAMES` 13→14，旧类型全部保留）；恢复走 `CorotationalBeam2D::new` 校验 +
> `with_mass` + 节点坐标零长度校验 + `restore_state`（键白名单、数组长度精确 3/3/6/3/3/6、全有限；`rho`/`consistent` 必填；`A/E/I>0`、`rho>=0`；
> 未知键/畸形 → `badArgs`）。无额外历史状态（共旋几何完全由节点坐标 + 位移决定），大变形中途恢复续算与连续运行逐字节一致。详见 §4.12 与
> [`docs/specs/M7-14-corot-beam2d.md`](M7-14-corot-beam2d.md)。
>
> **M7-15 更新（2026-12-22）**：`equalDofs[i]` / `rigidLinks[i]` 支持可选罚函数法字段——变换法条目**形态与字节完全不变**
> （`{master, slave, dofs}` / `{type, master, slave}`，无 `method`/`alpha`；旧快照兼容）；罚函数条目追加
> `method: "penalty"` + `alpha`（JSON 数值，有限且 `> 0`，快照必填）。恢复校验：键白名单加入 `method`/`alpha`；
> 未知 `method` / 非字符串、`alpha` 缺省或非法（字符串/布尔/数组/`null`/`NaN`/`Inf`/`<=0`）、transform 条目带 `alpha`、
> 同快照混用变换法与罚函数法、与 `diaphragms` 共存 → 一律 `badArgs`（混用消息含 `cannot mix`）。二进制复用同一
> `EqualDof` / `RigidLink` 记录（位置/tag 不变），payload 增 `method`/`alpha` 键。存放位置仍在 `diaphragms` 之后、
> `patterns` 之前；往返逐字节、中途恢复续算与连续运行逐字节一致。详见 §4.9 与
> [`docs/specs/M7-15-penalty-constraints.md`](M7-15-penalty-constraints.md)。

> **M7-08 更新（2026-12-22）**：会话启用 `modalDamping`（模态阻尼，`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`）期间，`toJSON()` / `toBinary()` / `saveBinary()` 明确拒绝 → `unimplemented`（消息含 `modal damping`）；`clearModalDamping()` 后恢复；模态基（`Φ`/`ω`）不序列化、不新增快照字段（version 1 schema 不变）。
> [`docs/specs/M7-07-recorders-snapshot.md`](M7-07-recorders-snapshot.md)。

## 1. 目标与非目标

**目标**

1. `m.toJSON()` → 可读、可 diff、字段顺序确定的 JSON 字符串；`Model.fromJSON(json)`（字符串或普通对象）重建**完整模型与状态**（committed + trial），恢复后可继续 `analysis(...).run(...)`，与连续运行结果一致（目标 ≤1e-12，实测 0）。
2. `m.saveBinary()` → `Uint8Array` 二进制快照；`Model.loadBinary(bytes)` 重建。格式：魔数 + 版本 + 头 + **逐对象记录 `(type_name, tag, state_bytes)`** + 校验和（FNV-1a-32 自写，零新依赖），全部 little-endian；读取时按 `type_name` 路由到内置类型表/构造器，未知 `type_name` → `badArgs` 并列出支持名单。
3. Rust 侧原生 API：`Session::to_json_string()/from_json_str()`、`to_json_value()/from_json_value()`、`to_binary()/from_binary()`、文件便捷 `save_binary(path)/load_binary(path)`（浏览器只用 bytes API）。
4. 状态完整、**不允许静默丢失**：未覆盖 `snapshot` 的自定义/插件/JS class 对象在快照时返回 `FeaError::unimplemented("cannot serialize …")`，消息含 `type_name`；`uniformExcitation` 非空同样明确报错（`recorders` / `envelopes` 自 M7-07 起支持序列化并恢复，见 §4.8）。
5. 恢复后的模型提供 `m.node(tag)` / `m.element(tag)` 取回句柄（原运行时句柄不随快照保存；缺失 → `notFound`）。

**非目标**

- 不保存求解器/分析配置（`analysis("static"|"transient", …)` 的 solver/algorithm/integrator/步长/dt）：它们在 JS 脚本层，恢复后重新 `analysis(...)` 再 `run`。
- 不保存插件/JS class 材料/单元/截面的内部状态（无状态字节协议；跨进程需用户先重新注册同名材料）。
- 不保存 `uniformExcitations`（明确报错）；`recorders` / `envelopes` 自 M7-07 起随快照保存（见 §4.8）。
- 跨版本兼容仅 `version = 1`（JSON 与二进制都是）。
- 不提供数据库/增量日志；这是「当前状态快照」，不是「操作重放」。

## 2. JSON schema（`version = 1`）

顶层对象（字段顺序固定，无多余空白；数字最短往返十进制，拒绝 NaN/Infinity）：

```json
{
  "version": 1,
  "ndm": 2,
  "ndf": 3,
  "time": 0.5,
  "nextElemTag": 2,
  "stamp": 14,
  "nodes": [
    {
      "tag": 1, "coords": [0.0, 0.0], "mass": [0.0, 0.0, 0.0],
      "fixed": [true, true, true],
      "disp": [0.0, 0.0, 0.0], "dispCommit": [0.0, 0.0, 0.0], "reaction": [3.5, -80.0, 0.0],
      "vel": [0.0, 0.0, 0.0], "velCommit": [0.0, 0.0, 0.0],
      "accel": [0.0, 0.0, 0.0], "accelCommit": [0.0, 0.0, 0.0]
    }
  ],
  "elements": [
    {
      "type": "Truss", "tag": 1, "i": 1, "j": 2,
      "A": 1.0, "rho": 0.0, "consistent": false,
      "material": { "type": "Elastic", "E": 100.0, "state": { "trialStrain": 0.0, "commitStrain": 0.0 } },
      "state": { "axial": 0.0, "elongation": 0.0, "length": 1.0, "dir": [1.0, 0.0, 0.0], "cAxial": 0.0, "cElongation": 0.0 }
    }
  ],
  "diaphragms": [{ "axis": 2, "master": 5, "slaves": [2, 3] }],
  "equalDofs": [{ "master": 2, "slave": 4, "dofs": [0, 1] }],
  "rigidLinks": [{ "type": "bar", "master": 4, "slave": 5 }],
  "imposedMotions": [{ "node": 1, "dof": 0, "series": { "type": "Linear", "factor": 0.01 } }],
  "patterns": [
    {
      "loadFactor": 1.0,
      "series": { "type": "Linear", "factor": 1.0 },
      "loads": [{ "node": 2, "values": [1.0, 0.0, 0.0] }],
      "frozen": null
    }
  ],
  "rayleigh": { "alphaM": 0.0, "betaK": 0.0, "betaKinit": 0.0, "betaKcomm": 0.0 },
  "rayleighK0": null,
  "rayleighKc": null,
  "trbdf2": { "valid": false, "parity": 0, "dt": 0.0, "prevU": [], "prevV": [] },
  "arcLengthPrevDu": null,
  "recorders": [
    { "spec": { "kind": "node", "node": 2, "dof": 0, "response": "disp" },
      "every": 1, "stepsSinceRecord": 0, "times": [1.0, 2.0], "values": [0.001, 0.002] },
    { "spec": { "kind": "element", "element": 1, "field": "basicForce", "component": 1 },
      "every": 2, "stepsSinceRecord": 1, "times": [2.0, 4.0], "values": [0.1, 0.2] }
  ],
  "envelopes": [
    { "spec": { "kind": "element", "element": 1, "field": "sectionForce", "component": 1 },
      "every": 1, "stepsSinceRecord": 0, "count": 2, "max": 0.2, "maxTime": 2.0, "min": 0.1, "minTime": 1.0,
      "absMax": 0.2, "absMaxTime": 2.0 }
  ]
}
```

约定：

- **确定性排序**：`nodes` 按 tag 升序；`elements` 按 tag 升序；`diaphragms` / `equalDofs` / `rigidLinks` / `imposedMotions` 按添加顺序；`patterns` 按添加顺序；每对象字段顺序由 `feajs-api::model_io` 固定。`Model.fromJSON(m.toJSON()).toJSON() === m.toJSON()` 逐字节成立（空模型、单节点、pushover 中断、Newmark、TRBDF2、M4 线性均实测）。
- **单位与含义**：`mass/fixed/disp/reaction/vel/accel` 长度 = `ndf`；`coords` 长度 = `ndm`。`disp`/`vel`/`accel` 与 `*Commit` 分别是 trial / committed 状态；`reaction` 保留最近一次求解写入值（继续求解会被重算覆盖）。
- **`rayleighK0` / `rayleighKc`**：`null` 或稀疏三元组数组 `[[row, col, value], …]`（Rayleigh `betaKinit`/`betaKcomm` 的切线缓存，跨 `run(1)` 调用保持）。恢复后继续时程与连续路径一致。
- **`trbdf2`**：`{valid, parity(0|1), dt, prevU, prevV}`（TRBDF2 的奇偶与上两步历史；`valid=false` 表示尚未开始/被非 TRBDF2 步打断）。
- **`arcLengthPrevDu`**（M7-01 修订）：`null` 或 `ArcLength` 上一步收敛的自由 dof 位移增量（自由 dof 缩减向量，长度 = 自由 dof 数、元素有限）。恢复后新建 `ArcLength` 分析续算沿原加载/软化分支前进（峰后 cut=6/8/10 的 JSON 与二进制恢复续算与连续路径逐位一致，max diff 0）。**旧快照**缺失该字段按 `null` 兼容（不报错）；若在峰后恢复不含该字段的旧快照，首步方向未知（按 `+1` 处理）可能沿上升支回弹——建议在峰前恢复，或使用新快照。`MinUnbalDispNorm` 的自适应步长状态仍不序列化（恢复后首步从 `dlambda1` 重新开始）。
- **`recorders` / `envelopes`（M7-07；M7-12 采样定时器；M7-13 向量 nodeSet）**：见 §4.8。`spec` 为 `{kind:"node", node, dof, response}`、`{kind:"nodeSet", nodes:[tag...], dofs:[0-based...], response}` 或 `{kind:"element", element, field, component}`（旧 `ElementAxial` 序列化为 `field:"axialForce", component:0`）；M7-12 起每个对象增 `every`（采样间隔，缺省 1）与 `stepsSinceRecord`（采样相位 `0 <= phase < every`，缺省 0），旧快照缺这两个字段按 1/0 兼容；M7-13 起 `nodeSet` 的 `values` 为扁平数组且 `values.len() == times.len() * width`（`width = nodes.len()*dofs.len()`；标量 `width = 1`）；样本值/包络极值的非有限数用字符串 `"NaN"` / `"Infinity"` / `"-Infinity"` 编码（JSON 编解码器拒绝非有限数字字面量），`times` 必须为有限数；旧快照缺 `recorders`/`envelopes` 字段按空列表兼容。
- **`imposedMotions`（M7-10）**：见 §4.10。`[{node, dof, series}]`（`dof` 0-based；`series` 同 §2 时间序列格式）；旧快照缺该字段按空列表兼容。
- **`patterns[i]`**：`PlainPattern`；`eleLoad` 已在添加时折算成等价节点荷载并入 `loads`（因此 `loads` 含节点荷载与 `eleLoad` 的全部条目，顺序为添加顺序）；`frozen: null | number` 保存 `loadConst()` 冻结的荷载因子。`series` 支持 `Linear` `Constant` `Path`(dt/values/factor/startTime/useLast) `Trig`(tStart/tEnd/period/factor/shift/zeroShift)。
- **`elements[i]`**：`type` = 内置单元 `type_name`（见 §4）；参数键 + 子对象（`material`/`materials`/`section`/`sections`）+ `state`（trial 与 `c*` committed 字段）。
- **错误**：JSON 语法/截断/非有限数/尾随字符 → `io`；`version` 非 1、未知 `type`、缺必需字段/长度不符/类型不符/重复 tag/记录与负载 `type`/`tag` 不一致/节点引用缺失 → `badArgs`（节点缺失在元素/荷载引用处可为 `notFound`）；无法序列化对象 → `unimplemented`。
- **未知字段（严格拒绝）**：顶层与所有已知对象层级（`node` / `element` / `material` / `section` / `fiber` / `series` / `pattern` / `load` / `state` / `commit` / `trial` / `rayleigh` / `trbdf2` 等）只接受 schema 已列字段；任何未知键 → `badArgs`，消息含对象路径（如 `nodes[0] (tag 1)`、`elements[0] (type ...)`、`patterns[0]`）与键名，不静默忽略/丢弃。合法旧快照（全部已知字段）不受影响。
- **快照状态校验（恢复入口即失败）**：`Model.fromJSON` / `Model.loadBinary` / `Session::from_json_str` / `from_binary` 重建阶段即校验：单元 state 变长/定长数组精确长度（`strain/stress/resisting/c*` 按 GP 数与 `ndof = n_nodes·ndf`）；梁单元 `points.len() == weights.len() == sections.len()` 且与积分规则逐值一致，`sectionDeformations/sectionForces/cSectionDeformations/cSectionForces` 行数 = 积分点数、每行 2 分量；`rayleighK0/rayleighKc` 稀疏三元组 `(row, col)` 均 `< ndof`、无重复、值有限；`trbdf2` 的 `valid/parity/dt/prevU/prevV` 组合合法（`prevU/prevV` 非空时长度 = `ndof`；`valid=false` 仅允许默认空状态）；`arcLengthPrevDu` 为 `null` 或长度 = 自由 dof 数且值有限的数组（长度不符 → `badArgs`，非有限 → `nonFinite`）；节点 `coords`/`mass`/`fixed`/`disp`/… 长度，`loads[].values` 长度 = `ndf`。失败统一 `FeaError::badArgs`（消息含字段名/期望长度/实际长度与单元 tag/type 上下文），不会把畸形状态带入续算。
- **多积分点截面/材料一致性**：`DispBeamColumn2D` / `ForceBeamColumn2D` 的 `sections[1..]` 纤维数量、每纤维 `yRel`/`area`、材料 `type` 与全部参数必须与 `sections[0]` 一致（不一致 → `badArgs`，消息含 `sections[i]` 与差异路径如 `fibers[0].material.E`）；各积分点 state 独立恢复（允许不同）。`FourNodeQuad`/`Brick` 的 `materials[1..]` GP 参数同理必须与 `materials[0]` 一致，状态独立恢复。

## 3. 二进制快照格式（`version = 1`）

全部 little-endian（LE）；`state_bytes` = 该对象状态对象的**紧凑 JSON UTF-8**（复用自写 JSON 序列化；记录负载不是自描述二进制布局，但帧本身是二进制）。

```text
头（48 B）:
  0  .. 8   magic           8 B  = "FEAJSNAP" (ASCII)
  8  .. 12  version         u32  = 1
  12 .. 16  flags           u32  = 0（保留；非 0 → badArgs）
  16 .. 20  ndm             u32
  20 .. 24  ndf             u32
  24 .. 32  time            f64
  32 .. 36  next_elem_tag   i32
  36 .. 44  stamp           u64
  44 .. 48  record_count    u32
记录 × record_count:
  type_len     u16
  type_name    [u8; type_len]  UTF-8（1..=65535 字节）
  tag          i32
  payload_len  u32
  payload      [u8; payload_len]  （紧凑 JSON UTF-8，对象状态）
尾部:
  checksum     u32 = FNV-1a-32(头 48 B + 全部记录字节)
```

FNV-1a-32：offset basis `0x811c9dc5`、prime `0x01000193`、逐字节 `h ^= b; h = h.wrapping_mul(prime)`（JS 侧用 `Math.imul`）。

**记录顺序**：`Node`（tag 升序）→ 各内置单元（`type_name` = `Element::type_name()`，tag 升序）→ `Diaphragm`（tag = 序号）→ `EqualDof`（tag = 序号）→ `RigidLink`（tag = 序号）→ `ImposedMotion`（tag = 序号）→ `PlainPattern`（tag = 序号）→ `Session`（tag = 0，负载含 `rayleigh`/`rayleighK0`/`rayleighKc`/`trbdf2`/`arcLengthPrevDu`/`recorders`/`envelopes`；旧快照缺 `recorders`/`envelopes` 按空列表兼容）。

**读取校验顺序**（任何失败都是 `FeaError`，不 panic）：

| 条件 | 错误码 | 消息要点 |
|---|---|---|
| 长度 < 52 B 或任意字段/负载/记录截断 | `io` | `binary snapshot: truncated … at offset N` |
| 魔数 != `FEAJSNAP` | `badArgs` | `binary snapshot: bad magic …` |
| `version` != 1 | `badArgs` | `binary snapshot: unsupported version 9 (supported: 1)` |
| `flags` != 0 | `badArgs` | `… flags …` |
| 校验和不匹配（先于记录解析校验） | `io` | `binary snapshot: checksum mismatch …` |
| 记录计数与实际不符 / 尾随字节 | `io`/`badArgs` | 记录截断或 `record_count`/末尾多余字节 |
| 负载不是合法 JSON 或含非有限数 | `io` | `binary snapshot: record …` |
| 未知 `type_name`（不在 `Node`/14 单元/`Diaphragm`/`EqualDof`/`RigidLink`/`ImposedMotion`/`PlainPattern`/`Session`） | `badArgs` | `unknown type_name "Xruss" … (supported: …)` |
| 缺 `Session` 记录 / 重复 `Session` / `Session.tag != 0` | `badArgs` | 明确消息 |
| 重复节点/单元 tag、payload `type`/`tag` 与记录头不一致、`Diaphragm`/`EqualDof`/`RigidLink`/`ImposedMotion`/`PlainPattern` tag != 序号 | `badArgs` | 明确消息 |
| 元素引用不存在的节点 / 荷载引用不存在节点 | `notFound` | `kind: "node"`, `tag` |

编码端校验：`version` 非 1 → `badArgs`；`time` 非有限 → `nonFinite`；记录数超 `u32`、`type_name` 空或超 65535、负载超 `u32` → `badArgs`。

**实测规模（`examples/save_restore_pushover.js`，步 5，DispBeamColumn2D 5 积分点 × 14 纤维）**：JSON 101,811 字符 ↔ 二进制 47,647 B（≈ 0.468×）；两者状态逐位等价（`Model.loadBinary(bin).toJSON() === json`，`Model.fromJSON(json).saveBinary() === bin` 逐字节）。

## 4. 对象支持矩阵与状态字段清单（`version = 1`）

### 4.1 节点（`Node`）

`tag`, `coords`, `mass`, `fixed`, `disp`, `dispCommit`, `reaction`, `vel`, `velCommit`, `accel`, `accelCommit`（全部字段）。

### 4.2 单轴材料（8 种，参数 + committed/trial 完整字段）

| `type` | 参数（JSON 键） | `state` 字段 |
|---|---|---|
| `Elastic` | `E` | `trialStrain`, `commitStrain` |
| `ElasticPP` | `E`, `epsyP`, `epsyN`, `eps0` | `commit`/`trial` 各 `{strain, stress, tangent, ep}` |
| `Steel01` | `Fy`, `E`, `b` | `commit`/`trial` 各 `{strain, stress, tangent, ep, alpha}` |
| `Steel02` | `Fy`, `E`, `b`, `R0`, `cR1`, `cR2` | `commit`/`trial` 各 `{strain, stress, tangent, epsR, sigR, dir, r, eps0, sig0, epsMax, epsMin}` |
| `Concrete01` | `fpc`, `epsc0`, `fpcu`, `epsU` | `commit`/`trial` 各 `{strain, stress, tangent, minStrain, unloadSlope, endStrain}` |
| `Concrete02` | `fpc`, `epsc0`, `fpcu`, `epsU`, `lambda`, `ft`, `Ets` | `commit`/`trial` 各 `{strain, stress, tangent, epsC, sigC, epsP, eSec, e2, epsK, zoneT, tEps, tSig, dead}` |
| `Concrete04` | `fpc`, `epsc0`, `epscu`, `Ec0`, `ft`, `etu`, `beta`（M7-03） | `commit`/`trial` 各 `{strain, stress, tangent, minStrain, minStress, epsP, crushed, tmaxStrain, tmaxStress, tfailed}` |
| `BoucWen` | `alpha`, `ko`, `n`, `gamma`, `beta`, `Ao`, `deltaA`, `deltaNu`, `deltaEta`（M7-03） | `commit`/`trial` 各 `{strain, stress, tangent, z, e}`（`e` 为滞回耗能） |

另：`JsUniaxialMaterial`（`registerUniaxialMaterial` / WASM 插件 / 原生插件材料）→ `snapshot` 默认返回 `Unimplemented("cannot serialize … JsUniaxialMaterial …")`（消息含 `type_name`）。

### 4.3 连续体材料与截面

| 对象 | 参数 / 字段 | 状态 |
|---|---|---|
| `ElasticIsotropic`（ND 材料） | `type`, `E`, `nu`, `form`（`PlaneStress`/`PlaneStrain`/`ThreeD`） | `strain`, `stress`, `tangent`, `cStrain` |
| `FiberSection2D` | `type`, `fibers: [{yRel, area, material:{…}}]`（相对面积形心坐标；每纤维内嵌该纤维材料参数与状态） | `deformation`, `force`, `tangent`, `cDeformation`, `cForce`, `cTangent` |
| `ElasticMembranePlateSection` | 不单独顶层出现；内嵌在 `ShellMITC4.section = {type:"ElasticMembranePlateSection", E, nu, h}` | —（弹性无历史） |

`FiberSection2D` 的纤维数量/顺序/每根材料 `type` 必须与重建截面一致（来自元素参数里的 `patches`/`layers` 定义）；不一致 → `badArgs`。

### 4.4 单元（14 种内置；`type` = `Element::type_name()`）

| `type` | 几何/参数键 | `state` 字段（trial；`c*` 为 committed） |
|---|---|---|
| `Truss` | `tag`, `i`, `j`, `A`, `rho`, `consistent`, `material` | `axial`, `elongation`, `length`, `dir`, `cAxial`, `cElongation` |
| `ElasticBeamColumn2D` | `tag`, `i`, `j`, `A`, `E`, `I`, `pdelta`, `rho`, `consistent` | `length`, `dirC`, `dirS`, `basicDeformation`, `basicForce`, `forceGlobal`, `cBasicDeformation`, `cBasicForce`, `cForceGlobal` |
| `ElasticBeamColumn3D` | `tag`, `i`, `j`, `A`, `E`, `G`, `J`, `Iy`, `Iz`, `vecXZ`, `rho`, `consistent` | `basicDeformation`, `basicForce`, `forceGlobal`, `cBasicDeformation`, `cBasicForce`, `cForceGlobal`（及缓存几何） |
| `DispBeamColumn2D` | `tag`, `i`, `j`, `pdelta`, `rho`, `consistent`, `integration: {type:"Legendre"|"Lobatto", points}`, `sections: [FiberSection2D …]` | `points`, `weights`, `basicDeformation`, `basicForce`, `forceGlobal`, `tangentGlobal`, `sectionDeformations`, `sectionForces` + 同名 `c*` 副本 |
| `ForceBeamColumn2D` | `tag`, `i`, `j`, `pdelta`, `rho`, `consistent`, `integration: {type, points}`, `sections: [FiberSection2D …]` | 与 `DispBeamColumn2D` 同套 `points`, `weights`, `basicDeformation`, `basicForce`, `forceGlobal`, `tangentGlobal`, `sectionDeformations`, `sectionForces` + `kB`, `cKb`（力法基本切线/收敛缓存）及同名 `c*` 副本 |
| `ZeroLengthSection` | `tag`, `i`, `j`, `section: FiberSection2D`（或兼容截面） | `deformation`, `force`, `tangent`, `cDeformation`, `cForce`, `cTangent` |
| `TwoNodeLink`（M7-11） | `tag`, `i`, `j`, `materials: [单轴材料快照 \| null]`（长度 = 槽位数 1..=ndf）, `orientation: [f64] \| null`, `vecxz: [f64;3] \| null` | `deformation`, `force`, `tangent`, `cDeformation`, `cForce`, `cTangent`（各长度 = 槽位数） |
| `CorotationalBeam2D`（M7-14） | `tag`, `i`, `j`, `A`, `E`, `I`, `rho`, `consistent` | `basicDeformation` [3], `basicForce` [3], `forceGlobal` [6], `cBasicDeformation` [3], `cBasicForce` [3], `cForceGlobal` [6]（均有限） |
| `FourNodeQuad` | `tag`, `nodes: [4]`, `thickness`, `form`, `materials: [ND × 4]` | `strain`, `stress`, `resisting` + `c*` |
| `Tri31` | `tag`, `nodes: [3]`, `thickness`, `form`, `material: ND` | `strain`, `stress`, `resisting` + `c*` |
| `SSPquad` | `tag`, `nodes: [4]`, `thickness`, `form`, `material: ND` | `strain`, `stress`, `resisting` + `c*` |
| `Brick` | `tag`, `nodes: [8]`, `materials: [ND × 8]` | `strain`, `stress`, `resisting` + `c*` |
| `SSPbrick` | `tag`, `nodes: [8]`, `material: ND` | `strain`, `stress`, `resisting` + `c*` |
| `ShellMITC4` | `tag`, `nodes: [4]`, `section: {type:"ElasticMembranePlateSection", E, nu, h}` | `strain`, `stress`, `resisting` + `c*` |

> `DispBeamColumn2D`/`ForceBeamColumn2D` 的 `sections` 含每积分点独立截面的完整纤维材料状态（`Concrete02`/`Steel01` 等的 committed + trial），因此恢复后继续 Newton/位移控制与连续运行一致。`ForceBeamColumn2D` 的 `compute_state` 缓存（`kB`/基本力/全局力）随快照保存。

### 4.5 模式、荷载、隔板、全局状态

- `PlainPattern`：`loadFactor`（pattern 缩放因子）、`series`（见 §2）、`loads`（`[{node, values}]`，节点荷载与 `eleLoad` 折算后的等价节点荷载全部包含）、`frozen`（`loadConst` 冻结因子或 `null`）。
- `diaphragms`：`[{axis, master, slaves}]`（`axis` 0-based：0=x、1=y、2=z 法向；恢复时经 `Domain::add_diaphragm` 重新校验同平面/去重/主从关系）。
- `equalDofs`（M7-09；M7-15 可选罚函数字段）：`[{master, slave, dofs}]`（变换法，形态/字节与 M7-09 一致）或追加 `method:"penalty", alpha`（罚函数法）；`dofs` 为 0-based 内部 dof 索引数组（非空、互异、每项 `< ndf`，按创建顺序保存）；恢复经 `Domain::add_equal_dof_with`（§4.9）。
- `rigidLinks`（M7-09；M7-15 可选罚函数字段）：`[{type: "bar"|"beam", master, slave}]` 或追加 `method:"penalty", alpha`；恢复经 `Domain::add_rigid_link_with`（§4.9）。
- `imposedMotions`（M7-10）：`[{node, dof, series}]`（`dof` 为 0-based 内部 dof 索引；`series` 见 §2；按创建顺序保存）；恢复经 `Session::restore_imposed_motion`（§4.10）。
- `time`、`nextElemTag`、`stamp`（`Domain.stamp` 单调计数，恢复后保持；避免拓扑缓存误判）。
- `rayleigh`：`{alphaM, betaK, betaKinit, betaKcomm}`；`rayleighK0`/`rayleighKc` 稀疏三元组或 `null`。
- `trbdf2`：`{valid, parity, dt, prevU, prevV}`。
- `arcLengthPrevDu`：`null` 或自由 dof 缩减向量 `[f64]`（`ArcLength` 方向延续；旧快照缺省按 `null`）。

### 4.6 Registry 路由

- **解码路由表**（`feajs-api::model_io`）：`UNIAXIAL_TYPE_NAMES`（8）· `ND_TYPE_NAMES`（`ElasticIsotropic`）· `SECTION_TYPE_NAMES`（`FiberSection2D`）· `ELEMENT_TYPE_NAMES`（14，见 §4.4；与 `Element::type_name()` 一致）· `SERIES_TYPE_NAMES`（`Linear`, `Constant`, `Path`, `Trig`）；记录类型另有 `Node`、`Diaphragm`、`EqualDof`（M7-09）、`RigidLink`（M7-09）、`ImposedMotion`（M7-10）、`PlainPattern`、`Session`。
- **入口**：`uniaxial_from_state` / `nd_from_state` / `section_from_state` / `element_from_state`（`pub` 导出）；通过 `StateValue` 的 `type` 字段查表，命中后构造同参数实例并调用 `restore_state` 回填状态；子对象（材料/截面/纤维材料）同样按 `type` 校验一致。
- **未知类型**：消息含未知 `type_name` 与支持名单（`unknown type_name "X" (supported: …)`）；插件/JS class 的自定义对象在**序列化**侧即失败（`unimplemented`），不会写出无法读回的记录。

### 4.7 明确拒绝（`unimplemented`，消息含 `cannot serialize` 与对象名/`type_name`）

- `uniformExcitations` 非空（`uniformExcitation(...)`）。
- **`modalDamping` 生效**（`m.modalDamping({...})` / `Session::set_modal_damping`；`Session.modal_damping.is_some()`）→ 消息 `cannot serialize session with modal damping: modalDamping is not supported by save/restore (call clearModalDamping() before snapshot, then re-apply modalDamping after restore)`；`clearModalDamping()` 后恢复。
- 非内置单轴/ND 材料、单元、截面、时间序列（`registerUniaxialMaterial` 的 JS 类、`loadWasmPlugin` 的 WASM 插件材料/单元、原生 dylib 插件材料、任何自定义 `impl Element/Section2D/TimeSeries` —— 含 `imposedMotion` 使用自定义 `TimeSeries` 时）。
- 恢复跨进程/跨引擎后，用户需先重新注册同名 JS/插件材料，再加载快照？**不支持**：含插件/JS 材料的模型无法做快照（无状态字节协议）；请改用内置材料或自行保存外部状态。

### 4.8 记录器 / 包络记录器（M7-07 新增支持；M7-12 采样定时器；M7-13 向量 `nodeSet`）

`recorders` / `envelopes` 在 JSON 顶层与二进制 `Session` 记录中均以数组保存（旧快照缺字段按空列表兼容；字段顺序追加在 `arcLengthPrevDu` 之后）：

| 对象 | 字段 | 说明 |
|---|---|---|
| `recorders[i]` | `spec`, `every`, `stepsSinceRecord`, `times`, `values` | `spec` = `{kind:"node", node, dof, response}`（`response` ∈ `disp`/`vel`/`accel`/`reaction`）、`{kind:"nodeSet", nodes:[tag...], dofs:[0-based...], response}`（M7-13：节点 tag 数组与 0-based dof 数组均非空、可重复；`width = nodes.len()*dofs.len()`）或 `{kind:"element", element, field, component}`（`field` ∈ `axialForce`/`basicForce`/`basicDeformation`/`sectionForce`/`sectionDeformation`/`stress`/`strain`；`component` 0-based 非负整数）。旧 `RecorderSpec::ElementAxial` 规范化为 `{kind:"element", field:"axialForce", component:0}`；恢复后规格为 `Element{...}` 新形态。M7-12：`every` = 采样间隔（正整数 `1..=4294967295`，缺省 1）、`stepsSinceRecord` = 采样相位（整数 `0 <= phase < every`，缺省 0）；`times` 每个样本 1 个时刻、全部有限；`values` 扁平存储，长度必须等于 `times.len() * width`（标量 `width = 1` 等价旧等长；`nodeSet` 第 s 样本第 c 通道 = `values[s*width + c]`）；`values` 每项允许任意 `f64`（非有限用下述字符串标签） |
| `envelopes[i]` | `spec`, `every`, `stepsSinceRecord`, `count`, `max`, `maxTime`, `min`, `minTime`, `absMax`, `absMaxTime` | `spec` 同上；`every`/`stepsSinceRecord` 同上。`count` = 采样样本数；`count=0` → 六个极值/时刻必须全为 `NaN`；`count>0` → 全为 `NaN`（全部样本 NaN）或全部有限且 `max >= min`、`absMax ∈ {max, min}`、`|absMax| = max(|max|,|min|)`，且时刻自洽（`max==min→maxTime==minTime`、`absMax==max→absMaxTime==maxTime`、`absMax==min→absMaxTime==minTime`；`count>0` 的 `±Infinity` 拒绝；否则 `badArgs`） |

- **非有限数编码**：JSON 编解码器拒绝 `NaN`/`Infinity` 字面量；记录器样本值与包络极值/时刻中的非有限数编码为字符串标签 `"NaN"` / `"Infinity"` / `"-Infinity"`（其他字符串 → `badArgs`）；有限数仍为 JSON 数值（最短往返十进制）。恢复后 `f64::NAN` / `±∞` 按标签还原，往返 `toJSON()`/`saveBinary()` 逐字节一致；recorder 样本允许 `±Infinity`，envelope 六字段只允许全 `NaN` 或全有限（`count>0` 的 `±Infinity` → `badArgs`）。
- **恢复校验**（`fromJSON` / `fromJsonValue` / `fromBinary` / `loadBinary` 阶段即失败，统一 `badArgs` 并含路径 `recorders[i]` / `envelopes[i]`）：对象键白名单（M7-12 起 `spec`/`every`/`stepsSinceRecord`/`times`/`values` 与 `spec`/`every`/`stepsSinceRecord`/`count`/`max`/`maxTime`/`min`/`minTime`/`absMax`/`absMaxTime`；spec 按 `kind` 白名单）；`every` 可选但显式值须为 `1..=4294967295` 整数（`0`/`-1`/`1.5`/`"2"`/`"NaN"`/`null`/布尔/数组/溢出 → `badArgs`，消息含 `every`），`stepsSinceRecord` 可选但显式值须为整数且 `0 <= phase < every`（负/`>= every`/小数/字符串/`null`/布尔 → `badArgs`，消息含 `stepsSinceRecord`）；未知 `kind`/`response`/`field`；`times.len() * width == values.len()`（`width = nodeSet 的 nodes.len()*dofs.len()`，其余规格 1；不等 → `badArgs`，标量保留 `must be equal` 消息，`nodeSet` 消息含 `width` 与 `expected`）；M7-13 `nodeSet`：`nodes`/`dofs` 必填非空整数数组（非整数/字符串/`null`/布尔/负 dof/`dof >= ndf` → `badArgs`，重复允许；缺失节点包装 `badArgs` 保留 `node <tag> not found`），`envelopes[i].spec.kind` 不得为 `nodeSet`；`times` 为数值数组（非有限 → `badArgs`/`nonFinite`）；`spec` 引用节点/元素存在（缺失 → `badArgs`）；节点 `dof < ndf`；单元支持该字段且 `component < 当前响应长度`（复用 `Session::validate_recorder_spec`；`ElementAxial` 等价 `axialForce` 长度 1）；包络 `count` 非负整数与上述极值自洽；`values` 每项为数值或三种标签字符串。
- **旧快照兼容（M7-12）**：旧 JSON/旧二进制对象缺 `every`/`stepsSinceRecord` → 默认 1/0（重新 `toJSON()` 时补写 `every: 1`、`stepsSinceRecord: 0`，`recorders`/`envelopes` 缺失仍按空列表）；只缺 `every` 且保留 `phase >= 1` → 默认 `every=1` 下越界 → `badArgs`。
- **续算语义**：恢复后 `record_step` 继续向同一 recorder 追加 `(time, value)` / 向量样本 `(time, width 个扁平值)`、向 envelope 应用 `update(t, v)`（NaN 计 `count` 不参与极值，并列保留首次），并按 `every`/`stepsSinceRecord` 从保存相位继续采样（M7-12：奇/偶中途快照恢复续跑与连续运行逐字节一致）；恢复状态与连续运行一致时续算 `toJSON()` / `saveBinary()` 逐字节一致。
- **记录时长度变化策略**：创建期已按当前元素响应校验字段/分量；若运行中某步响应为 `None` 或长度不足，该步样本写 `NaN` 并继续（不改变步成功/失败语义；包络对 NaN 计 `count` 不参与极值），文档与测试固化。



### 4.9 `equalDOF` / `rigidLink` 约束（M7-09 新增支持）

| 对象 | 字段 | 说明 |
|---|---|---|
| `equalDofs[i]` | `master`, `slave`, `dofs`, `method?`, `alpha?` | 等自由度：从节点 `slave` 的 `dofs`（**0-based** 内部 dof 索引；非空、互异、每项 `< ndf`）与主节点 `master` 同号 dof 相等；`master != slave` 且两节点均须存在。M7-15：`method?` ∈ `"transformation"`（缺省）/`"penalty"`；`"penalty"` 时 `alpha` 必填、有限 `> 0`（创建 API 缺省 `1e8`，快照总显式写出）；变换法条目不带 `method`/`alpha`（形态与旧版逐字节一致） |
| `rigidLinks[i]` | `type`, `master`, `slave`, `method?`, `alpha?` | 刚性连接：`type` ∈ `"bar"`（从节点平动 `0..min(ndm, ndf)` = 主节点，转动不约束）/ `"beam"`（从节点全部 dof 按主节点刚体运动学：2D `ndm=2, ndf=3` / 3D `ndm=3, ndf=6`；其它组合含 `ndf=2` → `badArgs`）；`master != slave` 且两节点均须存在；`method?`/`alpha?` 同 `equalDofs[i]` |

- **二进制记录**：`EqualDof`（`tag` = 序号、payload 同 `equalDofs[i]`）与 `RigidLink`（`tag` = 序号、payload 同 `rigidLinks[i]`）；写出顺序 `Diaphragm` → `EqualDof` → `RigidLink` → `PlainPattern` → `Session`；`tag` 必须等于序号（否则 `badArgs` `snapshot: equalDof record tag T must equal its index I` / `rigidLink record tag …`）。
- **旧快照兼容**：缺 `equalDofs` / `rigidLinks` 字段（JSON）或无 `EqualDof` / `RigidLink` 记录（二进制）→ 空列表；字段存在时必须是数组（否则 `badArgs`）。
- **恢复校验**（`fromJSON` / `fromJsonValue` / `fromBinary` / `loadBinary` 阶段即失败，统一 `badArgs`，含路径 `equalDofs[i]` / `rigidLinks[i]`）：键白名单（`master`/`slave`/`dofs`/`method`/`alpha`；`type`/`master`/`slave`/`method`/`alpha`）、缺字段、类型错（`dofs` 非整数 / 负数 / 非数组）、未知 `type`（消息 `unknown rigidLink type … (supported: bar, beam)`）；M7-15：未知/非字符串 `method`、`method:"penalty"` 缺 `alpha` 或 `alpha` 非数值/非有限/`<= 0`、变换法条目带 `alpha`（含显式 `"transformation"`）→ `badArgs`；语义校验逐条走创建期 `Domain::add_equal_dof_with` / `add_rigid_link_with`：节点不存在、自约束、dof 越界 / 重复 / 空、同一从 dof 重复约束（`equalDOF` 之间、`equalDOF` ↔ `rigidLink`、与隔板从 dof 冲突）、`beam` 的 `(ndm, ndf)` 要求、**变换法与罚函数法混用 / 与隔板共存**（`badArgs`，消息含 `cannot mix`）。恢复顺序 `diaphragms → equalDofs → rigidLinks`（冲突时错误落在后加入的条目上）。
- **续算语义**：约束为变换法（`u_full = T·u_retained`）或罚函数法（`f_pen = α g b`、`K_pen = α b bᵀ`，走自由 dof 路径；可用静力 `LoadControl` 全算法 / `MinUnbalDispNorm` / `DisplacementControl` / `ArcLength`），随快照恢复后 `reactions()` / 位移 / 约束力 / 后续静力步与连续运行一致（多步静力中途快照 → 恢复 → 续算 `toJSON()` 逐字节相等）；时程 / `eigen` / `modalDamping` / `responseSpectrum` 遇恢复出的约束 → `unimplemented`（罚函数模型消息含 `penalty`）；`uniformExcitation` 仍 `unimplemented`。
- 详见 `docs/specs/M7-09-constraints-equal-dof-rigid-link.md` §5 与 `docs/specs/M7-15-penalty-constraints.md` §5。

### 4.10 `imposedMotion` 规定节点位移（M7-10 新增支持）

| 对象 | 字段 | 说明 |
|---|---|---|
| `imposedMotions[i]`（JSON）/ `ImposedMotion` 记录（二进制） | `node`, `dof`, `series` | 规定节点位移时程：`node` 节点 tag（须存在）；`dof` 为 **0-based** 内部 dof 索引（`< ndf`）；`series` 为内置时间序列 `Linear`/`Constant`/`Path`/`Trig`（复用 `snapshot()`/`time_series_from_state` 格式）；同一 `(node, dof)` 不得重复；与 `rigidDiaphragm`/`equalDOF`/`rigidLink` 互斥 |

- **二进制记录**：`ImposedMotion`（`tag` = 序号、payload 同 `imposedMotions[i]`）；写出顺序 `RigidLink` → `ImposedMotion` → `PlainPattern` → `Session`；`tag` 必须等于序号（否则 `badArgs` `snapshot: imposedMotion record tag T must equal its index I`）。
- **旧快照兼容**：缺 `imposedMotions` 字段（JSON）或无 `ImposedMotion` 记录（二进制）→ 空列表；字段存在时必须是数组（否则 `badArgs`）。
- **恢复校验**（`fromJSON` / `fromJsonValue` / `fromBinary` / `loadBinary` 阶段即失败，含路径 `imposedMotions[i]` / `imposedMotions[i].series`）：键白名单（`node`/`dof`/`series`）、缺字段、类型错（`dof` 非整数 / 负数 / 溢出 `usize`（wasm32 `2^32`）/ `>= ndf`）、未知 `series.type` / 缺字段 / 未知键 / `Path`·`Trig` 参数校验；语义校验逐条走创建期校验（节点存在、重复 `(node, dof)` → `badArgs`；该 dof 已被约束从 dof 占用 → `badArgs`；模型存在主从约束 → `unimplemented`）。恢复顺序 `diaphragms → equalDofs → rigidLinks → imposedMotions → patterns`。
- **恢复不重放 `series(time)`**：节点 `disp`/`dispCommit` 按快照恢复（`restore_imposed_motion` 只做校验与登记），因此 t=0 初值（`Path` 首值 / `Constant` 常数）与 `setTime` 之后的快照均逐字节往返；中途快照 → 恢复 → 续算与连续运行 `toJSON()` 逐字节一致。
- 详见 `docs/specs/M7-10-imposed-motion.md` §4。

### 4.11 `TwoNodeLink` 两节点连接单元（M7-11 新增支持）

| 对象 | 字段 | 说明 |
|---|---|---|
| `elements[k]`（JSON，`type:"TwoNodeLink"`）/ `TwoNodeLink` 记录（二进制） | `tag`, `i`, `j`, `materials`, `orientation`, `vecxz`, `state` | 两节点连接单元（2D `ndm=2, ndf=2\|3`；3D `ndm=3, ndf=6`）；`materials` 长度 = 槽位数（1..=ndf），元素为单轴材料快照或 `null`（不耦合）；`orientation` 为 `null`（缺省，按节点 `j−i` 或 `[1,0]`/`[1,0,0]`）或 `ndm` 个分量；`vecxz` 为 `null`（缺省 `[0,0,1]`）或 3 分量（2D 必须 `null`）；`state` 含 `deformation` / `force` / `tangent` / `cDeformation` / `cForce` / `cTangent`（长度均 = 槽位数；空槽 `force/tangent/cForce/cTangent` 必须为 0，`deformation/cDeformation` 为几何投影可非零） |

- **恢复校验**：元素键白名单 `type`/`tag`/`i`/`j`/`materials`/`orientation`/`vecxz`/`state`（未知键 → `badArgs`）；`(ndm, ndf)` 须为 `(2,2)`/`(2,3)`/`(3,6)`（否则 `badArgs`）；`materials` 必须为数组且槽位数与 `state` 数组长度一致、非空、至少一个非 `null`；非 `null` 槽位按 `uniaxial_from_state` 重建并校验材料类型与 `state` 键白名单（路径含 `TwoNodeLink material slot k`），`null` 槽位必须为 `null` 且 `state.force/tangent/cForce/cTangent` 均为 0（否则 `badArgs`）；`orientation` 非 `null` 时长度 = `ndm`、有限、非零；`vecxz` 非 `null` 时长度 = 3、有限、非零；**以节点坐标解析局部 x（`orientation` 为 `null` 时 `j−i` / 重合回退）后校验 `vecxz`（缺省 `[0,0,1]`）不与 x 平行**（3D 缺省方向沿 z + 缺省 `vecxz` → `badArgs`）；`i != j`；节点存在（引用缺失节点 → `badArgs`，恢复路径统一包装；模式荷载引用缺失节点沿用既有 `notFound`）；最后 `restore_state` 写入 `deformation`/`force`/`tangent`/`cDeformation`/`cForce`/`cTangent` 与材料状态。
- **二进制记录**：`TwoNodeLink`（`tag` = 单元 tag；payload 与 JSON 条目同构）；按单元 tag 升序与其他内置单元混排。
- **旧快照兼容**：旧 JSON / 二进制快照无 `TwoNodeLink` 记录时不受影响（`ELEMENT_TYPE_NAMES` 12→13，旧类型名全部保留）；既有模型 `toJSON()` / `saveBinary()` 逐位不变。
- **续算**：Steel01 12 步循环第 4 步快照 → JSON / 二进制恢复 → 续 8 步与连续运行逐字节一致（`toJSON()` / `saveBinary()` / `basicForce()`）；`fromJSON(m.toJSON()).toJSON() === m.toJSON()`、`loadBinary(m.saveBinary()).toJSON() === m.toJSON()`、`loadBinary` 后 `saveBinary()` 字节一致。
- **畸形**：`i == j`、`i = 99`（缺失节点）、`orientation` 零/长度错/非数、2D 带 `vecxz`、`vecxz` 零/平行/长度错（含 `orientation=null` 缺省方向与 `vecxz` 均 `null`）、`materials` 缺失/空/全 `null`/槽位过多/非数组/非法材料类型、`state` 缺失/长度错/非数/未知键、空槽 `state.force/tangent/cForce/cTangent` 非零 → `badArgs`（JSON 与二进制均覆盖，二进制变异后重算 FNV 校验和）。
- 详见 `docs/specs/M7-11-two-node-link.md` §4。

### 4.12 `CorotationalBeam2D` 共旋弹性梁单元（M7-14 新增支持）

| 对象 | 字段 | 说明 |
|---|---|---|
| `elements[k]`（JSON，`type:"CorotationalBeam2D"`）/ `CorotationalBeam2D` 记录（二进制） | `tag`, `i`, `j`, `A`, `E`, `I`, `rho`, `consistent`, `state` | 2D 共旋弹性梁（`ndm=2, ndf=3`）；`A`/`E`/`I` 有限且 `> 0`；`rho` 有限且 `>= 0`（`0` 无质量）；`consistent` 布尔；`state` 含 `basicDeformation`（3）、`basicForce`（3）、`forceGlobal`（6）、`cBasicDeformation`（3）、`cBasicForce`（3）、`cForceGlobal`（6），均有限（committed + trial 缓存；无额外历史状态） |

- **恢复校验**：元素键白名单 `type`/`tag`/`i`/`j`/`A`/`E`/`I`/`rho`/`consistent`/`state`（未知键 → `badArgs`）；`(ndm, ndf)` 须为 `(2, 3)`（否则 `badArgs`）；`rho`/`consistent` 必填（缺失 → `badArgs`）；`A`/`E`/`I`/`rho` 有限且 `A,E,I > 0`、`rho >= 0`（`NaN`/±Infinity → `nonFinite`，非正 → `badArgs`）；`i != j`；节点存在（引用缺失节点 → `badArgs`，恢复路径统一包装；模式荷载引用缺失节点沿用既有 `notFound`）；节点坐标零长度（`L0 = 0`）→ `badArgs`；`state` 键白名单与精确长度（3/3/6/3/3/6），状态数组元素必须为有限数（字符串标签/非数/长度错/未知键 → `badArgs`）；最后 `restore_state` 写入 6 个状态向量。
- **二进制记录**：`CorotationalBeam2D`（`tag` = 单元 tag；payload 与 JSON 条目同构）；按单元 tag 升序与其他内置单元混排。
- **旧快照兼容**：旧 JSON / 二进制快照无 `CorotationalBeam2D` 记录时不受影响（`ELEMENT_TYPE_NAMES` 13→14，旧类型名全部保留）；既有模型 `toJSON()` / `saveBinary()` 逐位不变。
- **续算**：大变形悬臂（`Fy = −400`，8 × 0.125）第 4 步快照 → JSON / 二进制恢复 → 续 4 步与连续 8 步逐字节一致（`toJSON()` / `saveBinary()` / `basicForce()` / `force()` / `axialForce()`）；`fromJSON(m.toJSON()).toJSON() === m.toJSON()`、`loadBinary(m.saveBinary()).toJSON() === m.toJSON()`、`loadBinary` 后 `saveBinary()` 字节一致。
- **畸形**：未知 `type`、缺 `A`/`E`/`I`/`rho`/`consistent`/`i`/`j`/`state`、`A/E/I <= 0`、`rho < 0`、`consistent` 非布尔、`i == j`、`i = 99`（缺失节点）、节点坐标零长度、`state` 缺键/未知键/长度错/非数（`"NaN"` 字符串）→ `badArgs`（JSON 与二进制均覆盖，二进制变异后重算 FNV 校验和）。
- 详见 `docs/specs/M7-14-corot-beam2d.md` §6。

## 5. API 签名

Rust（`feajs-api`）：

```rust
impl Session {
    pub fn to_json_value(&self) -> Result<StateValue, FeaError>;
    pub fn to_json_string(&self) -> Result<String, FeaError>;
    pub fn from_json_str(json: &str) -> Result<Session, FeaError>;
    pub fn from_json_value(value: &StateValue) -> Result<Session, FeaError>;
    pub fn to_binary(&self) -> Result<Vec<u8>, FeaError>;
    pub fn from_binary(bytes: &[u8]) -> Result<Session, FeaError>;
    pub fn save_binary<P: AsRef<Path>>(&self, path: P) -> Result<(), FeaError>;  // 原生文件；浏览器不可用
    pub fn load_binary<P: AsRef<Path>>(path: P) -> Result<Session, FeaError>;
    // M7-10：imposedMotion 随快照保存/恢复（字段见 §4.10）
    pub fn imposed_motion(&mut self, node: Tag, dof: usize, series: Box<dyn TimeSeries>) -> Result<(), FeaError>;
    pub fn imposed_motion_count(&self) -> usize;
}
pub const MODEL_JSON_VERSION: u32 = 1;
pub fn uniaxial_from_state(v: &StateValue) -> Result<Box<dyn UniaxialMaterial>, FeaError>;
pub fn nd_from_state(v: &StateValue) -> Result<Box<dyn NDMaterial>, FeaError>;
pub fn section_from_state(v: &StateValue) -> Result<Box<dyn Section2D>, FeaError>;
pub fn element_from_state(v: &StateValue, ndm: usize, ndf: usize) -> Result<Box<dyn Element>, FeaError>;
pub const UNIAXIAL_TYPE_NAMES: &[&str]; pub const ND_TYPE_NAMES: &[&str];
pub const SECTION_TYPE_NAMES: &[&str]; pub const ELEMENT_TYPE_NAMES: &[&str]; pub const SERIES_TYPE_NAMES: &[&str];
```

Core trait 钩子（默认实现保证不破坏既有代码）：

```rust
pub trait Element {
    fn snapshot(&self) -> Result<StateValue, FeaError> { Err(FeaError::Unimplemented(format!("cannot serialize element {} …", self.type_name()))) }
    fn restore_state(&mut self, _snapshot: &StateValue) -> Result<(), FeaError> { Err(FeaError::unimplemented(…)) }
}
pub trait Section2D { fn snapshot(&self) -> Result<StateValue, FeaError> { … } fn restore_state(…) -> Result<(), FeaError> { … } }
pub trait TimeSeries { fn snapshot(&self) -> Result<StateValue, FeaError> { … } }
pub trait UniaxialMaterial { fn snapshot(&self) -> Result<StateValue, FeaError> { … } fn restore_state(…) -> Result<(), FeaError> { … } }
pub trait NDMaterial { fn snapshot(&self) -> Result<StateValue, FeaError> { … } fn restore_state(…) -> Result<(), FeaError> { … } }
```

JS（`fea.js` facade + `index.d.ts`）：

```ts
interface Model {
  toJSON(): string;
  static fromJSON(json: string | object): Model;
  saveBinary(): Uint8Array;                 // 浏览器 / Node 通用 bytes
  static loadBinary(bytes: Uint8Array | ArrayBuffer | ArrayBufferView): Model;
  node(tag: number): Node;                  // 恢复后的模型取句柄；缺失 → FeaError("notFound")
  element(tag: number): ElementRef;         // 缺失 → FeaError("notFound")
}
```

`Model.fromJSON` 接受 JSON 字符串或普通对象（内部 `JSON.stringify` 后走同一路径）；`fromJSON` 缺失/非法输入 → `badArgs`/`io`，未知字段 → `badArgs`。`saveBinary()` 返回 `Uint8Array`（`wasm-bindgen` 复制）；`Model.loadBinary(bytes)` 在 facade 统一归一化：`Uint8Array`（含 Node `Buffer`、带非零 `byteOffset`/`byteLength` 的 `subarray`）、`ArrayBuffer`、任意 `ArrayBufferView`（`DataView`、其他 TypedArray 按 `new Uint8Array(v.buffer, v.byteOffset, v.byteLength)` 原始字节视图，尊重 `byteOffset/byteLength`）；非以上类型（`number[]`、字符串、`null` 等）→ `FeaError("badArgs")`。归一化后的字节交给 wasm `loadBinary`（`&[u8]`）解码。

## 6. 错误码与语义

| 场景 | 错误码 | 说明 |
|---|---|---|
| 非法 JSON / 截断 / 非有限数 / 二进制截断 / 坏校验和 / 记录负载非法 | `io` | 不 panic；消息含偏移或记录位置 |
| 坏魔数 / 坏版本 / 非 0 flags / 未知 `type_name` / 缺字段 / 长度不符 / 重复 tag / `type`/`tag` 不一致 / 非法 `parity` / 未知 JSON 字段 / 状态数组长度或索引越界（Rayleigh）/ `sections`·`materials` 后续参数与原型不一致 / `Steel02.dir` 非 `-1,0,1` / `arcLengthPrevDu` 长度 ≠ 自由 dof 数 / `recorders`·`envelopes` 键白名单·等长·字段/分量·包络极值自洽等失败 | `badArgs` | 消息含具体字段/路径/类型/支持名单；在 `fromJSON`/`loadBinary` 重建阶段抛出 |
| 引用不存在的节点（元素或荷载） | `notFound` | `{kind:"node", tag}`；`Model.node/element` 缺失 → `{kind:"node"|"element", tag}`；记录器规格引用缺失节点/元素在恢复时按畸形快照 `badArgs` |
| `time` 非有限等非有限输入 | `nonFinite` | 编码/恢复数值守卫（含记录器 `times` 非有限） |
| `uniformExcitation` / 自定义（插件/JS）对象 | `unimplemented` | 消息以 `cannot serialize` 开头并指出对象；不静默丢状态（`recorders`/`envelopes` 自 M7-07 支持） |
| `modalDamping`（模态阻尼，M7-08） | `unimplemented`（仅启用期间；`clearModalDamping()` 后恢复） | 消息含 `modal damping`；模态基（`Φ`/`ω`、`c_trip`）不序列化；不新增字段（version 1）；`set + clear` 后 `toJSON()` 与设置前逐位一致 |

**trial / commit 语义**：每个材料的 `state` 同时保存 committed 与 trial（或 `*Strain` 与 `commitStrain`）；元素保存 trial 基本量/全局量、截面力/变形与对应 `c*` committed 字段；节点保存 `disp/vel/accel`（trial）与 `*Commit`。恢复后 `revert_to_last_commit()` 回到保存时的 committed 状态、`revert_to_start()` 回到元素/材料记录的状态，继续求解从 trial/committed 正确推进；Rust 测试覆盖「trial 未提交步保存 → 恢复 → revert/继续」与连续路径一致，JS 测试覆盖已提交多步 pushover + 时程中断续算。

**与「重放」的区别**：快照保存的是**对象状态本身**（节点位移/速度/加速度、材料内部历史变量、纤维/积分点状态、切线缓存、荷载冻结因子、Rayleigh 缓存、TRBDF2 奇偶与历史），不是脚本命令流；恢复不需要重新执行建模与加载历史，不依赖原始脚本/随机性，也不保存求解器配置。代价是体积随模型对象数线性增长（JSON/二进制均为 O(对象数 + 状态数)），跨版本仅支持 `version = 1`。

## 7. 限制与已知行为

- **不支持**：`uniformExcitation`；`modalDamping` 生效期间（M7-08，`clearModalDamping()` 后恢复）；插件（原生 dylib / WASM）与 JS class 自定义材料/单元；自定义 `impl` 对象（未覆盖 `snapshot`）；跨版本迁移（仅 version 1）。`recorders` / `envelopes` 自 M7-07 起支持（见 §4.8）；`equalDOF` / `rigidLink` 自 M7-09 起支持（见 §4.9；M7-15 起可选罚函数法 `method:"penalty"` + `alpha`，变换法条目字节不变）；`imposedMotion` 自 M7-10 起支持（见 §4.10；其 `TimeSeries` 须为内置四种之一）。
- **`eleLoad`**：不保留原始 `bodyForce/surfaceLoad` 规格，只保留已折算的等价节点荷载条目（与 `PlainPattern.loads` 既有语义一致，继续求解与冻结行为完全一致）。
- **`UniformExcitation`**：明确 `unimplemented`；需要地面运动时请重建模型或改用等效节点荷载。
- **求解配置**：不保存；恢复后需重新调用 `analysis(...)`（`dt`、`integrator`、`algorithm`、`solver` 等）。`ArcLength` 方向状态 `arcLengthPrevDu` 例外：作为模型级跨步状态随快照保存（M7-01 修订）；`MinUnbalDispNorm` 自适应步长状态不保存。旧快照缺 `arcLengthPrevDu` 字段按 `null` 恢复（峰后恢复首步方向未知，可能回弹，见 §2）。
- **句柄**：恢复得到的是新 `Model`；对旧 `Model` 的 `Node/ElementRef/Recorder` 句柄仍指向旧对象，不迁移。
- **`Rayleigh K0/Kc`**：缓存以稀疏三元组保存（含顺序），恢复后继续时程逐位一致；若模型含 `rigidDiaphragm`，`transient` 本身不支持（既有约束）。
- **JSON 体积**：字段完整无压缩（可读/diff 优先）；大批量传输建议 `saveBinary()`（示例约 0.47× JSON）。
- **原生文件 API**：`save_binary/load_binary` 只在原生 Rust 可用；浏览器/Node JS 使用 bytes（Node 可由用户自行 `fs.writeFileSync`）。

## 8. 验证（2026-12-21 实测；审查修订后）

- Rust 集成测试 `crates/feajs-api/tests/m6_5_save_restore.rs`：**24 tests**（原 17 + 审查修订 7：8 类单元畸形 state 数组在 `fromJSON` 阶段 `badArgs`、二进制畸形 state/Rayleigh 越界在 `from_binary` 阶段 `badArgs`、`rayleighK0/Kc` 越界/重复/负索引与 TRBDF2 历史/奇偶组合校验、节点/pattern 数组长度与荷载节点缺失、`DispBeamColumn2D`/`ForceBeamColumn2D` 3 积分点后续截面 `yRel/area/material.E` 篡改拒绝与 state 独立恢复、`Steel02.dir` 越界拒绝、顶层/节点/单元/material/state/fiber/section/series/pattern 未知字段拒绝；12 单元测试改为 2+2 步多步续算对比 ≤1e-12；既有 pushover/试态/时程/M4/不支持项全部保留）。
- `feajs-io` 单测：**7**（JSON 解析/序列化/拒绝非法数字与非有限数 + 二进制头布局/往返/截断/坏校验/坏负载/坏计数）。
- JS 测试 `tests/js/m6_5_save_restore.test.ts`：**9 tests**（原 6 + 3：8 类单元畸形 state 数组 `Model.fromJSON` 抛 `FeaError("badArgs")` 非 `RuntimeError`、Rayleigh 越界/重复与 TRBDF2 历史/节点/pattern 长度、M1 后续截面参数拒绝与 state 独立恢复、Steel02 `dir` 越界、未知 JSON 字段路径化拒绝、`loadBinary` 接受 `Uint8Array`/Node `Buffer`/`ArrayBuffer`/`DataView`/非零 `byteOffset` `subarray`/`Uint16Array` 且结果一致、`number[]`/字符串/`null` 拒绝；M4 分支补充 `norms`/迭代/反力/单元应力对比）。
- 示例 `examples/save_restore_pushover.js`：连续 10 步 vs 中断 5 步后 JSON/二进制恢复再 5 步，**max diff JSON = 0.000e+0 / binary = 0.000e+0**（阈值 1e-12；步 6–10 迭代次数 `[3,4,4,4,4]` 逐位一致）；快照 @步 5：JSON 101,811 字符、binary 47,647 B（magic `"FEAJSNAP"`、version 1），`roundtrip exact` 三项均为 `true`。
- 全量：`cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **366 passed / 0 failed / 2 ignored**（25c9c0e 359 + 7）；`pnpm --filter fea.js build:release` ✓（wasm-web/node raw **1,289,395 B** / Node zlib gzip-9 **446,118 B**，预算 raw ≤1,572,864 / gzip ≤512,000 ✓）；`pnpm test` **29 files / 185 tests passed**（182 + 3）；`node examples/*.js` **27/27**；`pnpm --filter feajs-web build` + `test:e2e` **11 passed / 0 failed**；`pnpm docs:build` ✓、`site/` 内部词 grep 空。
- **wasm 体积说明**：相对 25c9c0e 基线（raw 1,259,966 B / gzip 437,481 B）增长 **+29,429 B / +8,637 B**，来自恢复入口的严格校验与路径化错误上下文（长度/索引/参数一致性/未知字段白名单）；相对 M6 基线（raw 1,056,805 B / gzip 372,565 B）累计增长 +232,590 B / +73,553 B，来源是**自写 JSON/快照解析与状态序列化代码**（`feajs-io` + 各对象 `snapshot/restore_state` + `model_io` 路由）。`serde_json` 仅在 `feajs-api` / `feajs-materials` 作为 **dev-dependency**（测试用），不进入 wasm 运行时依赖（`feajs-io` 运行时仅依赖 `feajs-core`）。

## 9. 偏差与说明

- **二进制负载**采用紧凑 JSON 而非独立二进制布局：帧仍是二进制（魔数/版本/头/记录/校验和/LE），便于与 JSON 路由共享同一套 `StateValue` 校验与恢复代码，并保持 `loadBinary(bin).toJSON() === json` 与 `fromJSON(json).saveBinary() === bin` 逐字节一致；体积仍显著小于 pretty JSON（约 0.47×）。若未来需进一步压缩，可在 `version = 2` 换二进制 payload 而不改帧头语义。
- **`recorders` 快照（M7-07 修订；M7-12 采样定时器；M7-13 向量 nodeSet）**：原「`recorders`/`envelopes` 非空直接拒绝」已改为支持序列化/恢复（规格 + 历史/包络；非有限样本字符串标签；旧快照缺字段按空列表兼容）；M7-12 起每个对象增 `every`（采样间隔，缺省 1）与 `stepsSinceRecord`（采样相位，缺省 0），旧快照缺字段按 1/0 兼容，非整/越界/类型错 → `badArgs`；M7-13 起 `spec.kind:"nodeSet"` 表示 `nodes × dofs` 向量 recorder（`nodes`/`dofs` 0-based 非空整数数组、重复允许），`values` 扁平且长度必须等于 `times.len()*width`（`width = nodes.len()*dofs.len()`；标量 `width=1` 等价旧等长），`envelopes` 不接受 `nodeSet`；含相位续算（奇/偶中途恢复与连续运行逐字节一致，静力 + transient）。`uniformExcitation` 仍直接拒绝（未提供静默丢弃路径）。详见 `docs/specs/M7-07-recorders-snapshot.md`、`docs/specs/M7-12-recorder-sampling.md` 与 `docs/specs/M7-13-vector-recorder.md`。
- **M7-14 第 14 种单元**：`CorotationalBeam2D` 快照只保存配置（`A,E,I,rho,consistent`）与 6 个状态向量缓存；共旋几何由节点坐标 + 位移唯一决定，无材料历史/积分点，故恢复续算与连续运行逐字节一致；`rho`/`consistent` 必填（不提供缺省兼容，与 `ElasticBeamColumn2D` 一致）；新快照（含该类型）不能被旧解析器读取（version 仍 1）。
- **M7-15 罚函数约束字段**：仅 `ConstraintMethod::Penalty { alpha }` 的 `equalDofs[i]` / `rigidLinks[i]` 追加 `method:"penalty"` 与 `alpha`；变换法条目完全不写这两个键 → 旧 M7-09 快照与新建变换法约束的快照逐字节一致。`alpha` 在快照中必须为有限数值且 `> 0`（不用创建 API 的缺省补全：缺 `alpha` → `badArgs`），`method` 仅接受 `"transformation"` / `"penalty"`；同模型混用两法或与 `diaphragms` 共存 → `badArgs`（`cannot mix`）。新快照（含 penalty 条目）不能被旧解析器读取（version 仍 1，旧解析器会因未知键 `method` 拒绝）。
- **未提供 Node-only `saveBinary(path)`**：任务书列为可选；bytes API 已实现并覆盖 Node 与浏览器，`Session::save_binary/load_binary` 在原生 Rust 可用。
- **`Model.node/element` 为 M6.5 新增便利方法**：便于恢复后的模型取句柄；d.ts 已声明，wasm 缺失时 `notFound`。
- **独立审查与修订（历史记录）**：`25c9c0e` 已入库；独立审查报告归档于 `docs/reviews/codex-independent-review-M6.5-2026-12-21.md`（结论：1 Blocker / 1 Major / 4 Minor / 1 Nit，修复 B1 与 M1 后可通过）。该轮修订当时在工作树完成 B1/M1/m1–m4/n1：B1 恢复入口精确长度/索引/参数校验（`badArgs`，含上下文）、M1 逐积分点截面参数严格核验、m1 `Steel02.dir`、m2 `loadBinary` 视图归一化与 d.ts、m3 未知字段严格拒绝、m4 文档回填、n1 多步测试；随后已提交入库 **`9898532`**（docs 回填 `a696016`），当前工作树不再含该未提交修订。
