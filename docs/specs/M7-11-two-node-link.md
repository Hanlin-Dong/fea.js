# M7-11 · `TwoNodeLink` 两节点连接单元（2D / 3D，按局部方向配单轴材料）

> 里程碑：`docs/02-feajs-开发计划.md` §M7 优先级 11 第一批 · 状态：**完成**（clean-room，无新外部依赖；提交 `024cfb3`（独立审查：不通过 0 Blocker / 2 Major / 8 Minor / 3 Nit → 修订完成，修订提交 `de41cab`；报告 `docs/reviews/codex-independent-review-M7-11-2026-12-22.md`））· 日期：2026-12-22
> 代码：`crates/feajs-elements/src/two_node_link.rs`（单元实现 / 轴系与 `validate_axes` / 校验 / 快照 / 5 单元测试）· `crates/feajs-elements/src/lib.rs`（导出）· `crates/feajs-api/src/session.rs`（`Session::add_two_node_link`）· `crates/feajs-api/src/lib.rs`（重导出）· `crates/feajs-api/src/model_io.rs`（快照 `"TwoNodeLink"` 分支 / 恢复期 `badArgs` 包装）· `crates/feajs-wasm/src/classes.rs`（`Model.addTwoNodeLink` / `Model.addElement`）· `crates/feajs-wasm/src/js_element.rs`（类型名表）· `packages/fea.js/scripts/build.mjs`（facade `TwoNodeLink` / `addElement` 分派 / d.ts）
> 测试：`crates/feajs-api/tests/m7_two_node_link.rs`（22）· `tests/js/m7_two_node_link.test.ts`（12）· 示例 `examples/two_node_link.js`（31/31 checks）· golden `tests/golden/M7_two_node_link.json`（OpenSeesPy 3.8.0，8 协议）· 探针 `oracle/probes/probe_two_node_link.py` / 协议 `oracle/cases/M7_two_node_link.py`

## 1. 目标与范围

新增两节点连接单元 `TwoNodeLink`（OpenSees `twoNodeLink` 的公开行为参考；**clean-room**，仅以黑盒对拍校验语义，不复制源码）：

- **零长度连接语义（等价 OpenSees `-shearDist 1.0`）**：节点 `i`、`j` 必须存在且 `i != j`，**允许坐标重合**；不引入单元长度、刚体臂或几何变换，直接取节点位移/转角差在局部轴上的投影作为各方向弹簧变形（节点不重合时同样如此）；与 OpenSees 默认 `shearDist = 0.5` 的转动-平动刚体臂耦合不同（不实现 `shearDist` 参数，差异见 §7）；
- **按局部方向配单轴材料**：每个方向槽位一个 `UniaxialMaterial` 或 `null`（不耦合、无刚度/无内力贡献），至少一个非 `null`；
  - 2D（`ndm=2, ndf=2|3`）：槽 0 = 局部 x 平动、槽 1 = 局部 y 平动、槽 2 = 转动（仅 `ndf=3`，`rz_j − rz_i`）；
  - 3D（`ndm=3, ndf=6`）：槽 0..2 = 局部 x/y/z 平动、槽 3..5 = 局部 rx/ry/rz 转动（`t_k·(θ_j − θ_i)`）；
- **局部轴**：
  - 2D：`orientation: [ux, uy]` 归一化为局部 x；局部 y 恒为 x 逆时针 90°（`[−sin, cos]`）；`orientation` 缺省取 `(p_j − p_i)/|p_j − p_i|`（长度 > 0），节点重合且未给时回退 `[1, 0]`；
  - 3D：`orientation: [ux, uy, uz]` 归一化为局部 x（缺省同上，重合回退 `[1, 0, 0]`）；`vecxz` 是 **z 参考向量**（与既有 `beam3d.rs` 约定一致）：`z = normalize(vecxz − (vecxz·x)x)`、`y = z × x`；`vecxz` 缺省 `[0, 0, 1]`；`vecxz` 与解析出的 x 平行 → `badArgs`（含 3D 缺省方向沿 z + 缺省 `vecxz`，创建/JSON/二进制恢复入口均拒绝）；2D 不接受 `vecxz`；
  - `orientation` / `vecxz` 归一化使用缩放范数（先除以最大分量再求模），大有限数（如 `1e308`）与同方向普通向量等价，不溢出为 0/Inf；
- **本构/刚度/内力**：
  - 局部变形 `d_k = t_k·(u_j − u_i)`（平动槽）/ `t_k·(θ_j − θ_i)`（3D 转动槽）/ `rz_j − rz_i`（2D 转动槽）；
  - `q_k = σ_k(d_k)`（`mat.set_trial_strain(d_k)` → `stress()`；切线 `k_k = tangent()`）；
  - `K = Σ_k k_k b_k b_kᵀ`（`b_k` 为 i 端 `−t_k`、j 端 `+t_k` 的投影行；2D 转动槽为 `[−1, +1]`）；
  - i 端节点力 `−Σ q_k t_k`、j 端 `+Σ q_k t_k`；`reactions = f_int − P`；
  - 材料 trial / commit / revert 级联；单元自身零质量；`basic_force()` 长度 = **槽位数**（无材料槽恒 `0.0`）；`basic_deformation()` 长度 = 槽位数（**所有槽位保留几何投影，含无材料槽**）；`axial_force()` 仅槽 0 有材料时返回 `Some(q_0)`，否则 `None`；`stress()` / `strain()` / `section_*()` 返回 `None`；
- **Rust API**：`TwoNodeLink::new(tag, i, j, ndm, ndf, materials, orientation, vecxz)` + `validate_axes(pi, pj)` + `Session::add_two_node_link(i, j, materials, orientation: Option<&[f64]>, vecxz: Option<[f64; 3]>) -> Result<Tag, FeaError>`；`feajs_api::TwoNodeLink` 重导出；`ELEMENT_TYPE_NAMES` 新增 `"TwoNodeLink"`（13 种）；
- **JS / d.ts API**：`new TwoNodeLink({ i, j, materials, orientation?, vecxz? })` + `m.addElement(...)` 分派（`i`/`j` 须为 `Node` 句柄，否则 `badArgs`）+ wasm `m.addTwoNodeLink(i, j, materials, orientation?, vecxz?)`；`materials` 元素为单轴材料规格或 `null`；`orientation` / `vecxz` 支持 `number[]` 或 `Float64Array`；
- **快照（M6.5）**：JSON / 二进制新增 `TwoNodeLink` 元素类型（配置 + 材料状态 + 单元变形/力/切线缓存及其 `c*` committed 字段）；旧快照兼容；严格校验；中途快照续算与连续运行逐位一致；
- 不改无 `TwoNodeLink` 时既有行为与既有 golden 数值；wasm 体积控制（raw 1,388,308 B / gzip 475,823 B；较 M7-10 +24,930 / +7,831 B，审查修订 +1,866 / +457 B；预算余量 36,177 B ≈7.1%）。

## 2. 数据模型与创建校验

### 2.1 存储

```rust
pub struct TwoNodeLink {
    tag: Tag, i: Tag, j: Tag, ndm: usize, ndf: usize,
    mats: Vec<Option<Box<dyn UniaxialMaterial>>>, // 长度 = 槽位数（1..=ndf）
    orientation: Option<[f64; 3]>, // 快照原样保存（None = 默认方向）
    vecxz: Option<[f64; 3]>,       // 仅 3D；快照原样保存
    axes: [[f64; 3]; 3],           // 最近一次 update 的局部 x / y / z（2D 用前两列）
    def: Vec<f64>, force: Vec<f64>, tan: Vec<f64>,       // 当前 trial 槽位缓存
    c_def: Vec<f64>, c_force: Vec<f64>, c_tan: Vec<f64>, // committed 查询缓存
}
```

- `axes` 在每次 `update` 中重算（由 `orientation` 或节点坐标 + `vecxz`）；`validate_axes(pi, pj)` 供创建/快照恢复入口在节点坐标可用时解析局部 x（`orientation` 缺省取 `p_j − p_i`，重合回退 `[1,0]`/`[1,0,0]`）并用有效 `vecxz`（缺省 `[0,0,1]`）校验非平行；`default_x` / `axes_3d` 为 `pub` 辅助（内部缩放归一化避免大有限数溢出）。
- 每槽位 `Some(mat)` 或 `None`；`None` 槽位不调用材料、不贡献刚度/力（`force`/`tangent` 恒 0，快照 `cForce`/`cTangent` 也恒 0），但局部变形仍按几何计算并在 `basic_deformation()` 中返回（所有槽位保留几何投影）。

### 2.2 创建校验（失败不改状态：不写入、不推进 `next_elem_tag`、`toJSON()` 逐位不变）

| 条件 | 错误码 | 消息要点 |
|---|---|---|
| `i == j` | `badArgs` | `TwoNodeLink {tag}: i and j must be different nodes` |
| `(ndm, ndf)` 非 `(2,2)` / `(2,3)` / `(3,6)` | `badArgs` | `TwoNodeLink {tag}: requires (ndm=2, ndf=2\|3) or (ndm=3, ndf=6), got ndm=…, ndf=…` |
| 节点 `i` 或 `j` 不存在（创建 API） | `notFound` | 既有 `Domain` 节点错误 |
| `materials` 为空 | `badArgs` | `TwoNodeLink {tag}: materials must not be empty` |
| `materials.len() > ndf`（含 2D `ndf=2` 传 3 槽） | `badArgs` | `TwoNodeLink {tag}: too many material slots ({n} > ndf {ndf})` |
| 全部槽位为 `None` | `badArgs` | `TwoNodeLink {tag}: at least one material slot must be non-null` |
| 2D 传 `vecxz` | `badArgs` | `TwoNodeLink {tag}: vecxz is only valid for 3D models` |
| `vecxz` 非有限（NaN/Inf） | `nonFinite` | `TwoNodeLink {tag}: vecxz = {v:?}` |
| `vecxz` 为零向量 | `badArgs` | `TwoNodeLink {tag}: vecxz must be a non-zero vector` |
| `vecxz` 与局部 x 平行（显式方向，或 3D 缺省方向且节点坐标可用时） | `badArgs` | `TwoNodeLink {tag}: vecxz is parallel to the local x axis` |
| `orientation` 长度 ≠ `ndm` | `badArgs` | `TwoNodeLink: orientation must have {ndm} components, got {n}` |
| `orientation` 非有限（NaN/Inf） | `nonFinite` | `TwoNodeLink {tag}: orientation = {v:?}` |
| `orientation` 零向量 | `badArgs` | `TwoNodeLink {tag}: orientation must be a non-zero vector` |
| 未知键 / 非法材料 / `i`/`j` 非 `Node` 句柄（JS） | `badArgs` | `TwoNodeLink: unknown option "…"` / `TwoNodeLink: i and j must be Node handles` / 材料解析错误 |
| JS `materials` 非数组 / 空 / 超 `ndf` | `badArgs` | `TwoNodeLink: materials must be an array of uniaxial materials or null` / `must not be empty` / `too many material slots (n > ndf ndf)` |
| JS `orientation` / `vecxz` 非数组或含非数 | `badArgs` | `TwoNodeLink orientation: expected an array of numbers` / `must contain numbers` |
| JS `orientation` / `vecxz` 含 NaN/±Infinity | `nonFinite` | `TwoNodeLink orientation: NaN` |

- 校验顺序（单元构造 + 创建入口）：`i == j` → `(ndm,ndf)` → 槽位（空 → 数量 → 至少一非 null）→ `vecxz`（2D 拒绝 → 有限/零；3D 与显式 x 的平行校验）→ `orientation`（有限/零 → 3D 与 `vecxz` 平行校验）→ **节点存在性（缺失 → `notFound`）** → `validate_axes(pi, pj)`（解析局部 x + 有效 `vecxz` 非平行，含 3D 缺省方向沿 z）→ 写入。
- 快照恢复（`fromJSON` / `loadBinary`）契约：元素引用不存在节点 → `badArgs`（`model_io` 恢复路径统一包装，消息保留原因；创建 API 仍 `notFound`）；约束恢复缺节点 → `badArgs`；模式荷载引用不存在节点沿用既有 `notFound`（M6.5 既有测试）；恢复阶段同样执行 `validate_axes`（3D 缺省方向 + 平行 `vecxz` → `badArgs`）。
- JS 端先做形状/有限性预检（数组、长度、非有限 → `nonFinite`），再交给 `Session::add_two_node_link` 做语义校验；`new TwoNodeLink(...)` 本身只检查选项键（与既有规格对象一致），数值/材料错误在 `m.addElement(...)` 时抛出。

## 3. 单元语义与公式

### 3.1 局部轴

- 2D：
  - 显式 `orientation = [ux, uy]` → `x = (ux, uy)/√(ux²+uy²)`（缩放归一化）；`y = (−x_y, x_x)`（逆时针 90°）；
  - 缺省：`v = p_j − p_i`；`|v| > 0` → `x = v/|v|`；否则 `x = [1, 0]`；
  - **OpenSees 实测一致**：2D `-orient` 的 y 分量被忽略（非正交/未归一 y 均不影响结果）。
- 3D：
  - `x` 同上（缺省重合 → `[1, 0, 0]`）；`orientation` / `vecxz` 缩放归一化（大有限数不溢出）；
  - `vecxz` 是 **z 参考向量**：`z = normalize(vecxz − (vecxz·x)x)`，`y = z × x`；`vecxz` 缺省 `[0, 0, 1]`（与 `beam3d.rs` 一致）；
  - OpenSees `-orient` 的第二向量是 **y 参考**（`y` 对 `x` 正交化后归一，`z = x × y`）；对拍映射：给定 fea.js 的 `x` 与 `vecxz`，取 `y_ops = normalize(vecxz × x)`（与 fea.js 的 `y` 相同），golden 3D 协议按此映射给出 `-orient`；
  - `vecxz × x = 0`（平行）→ `badArgs`；非有限 → `nonFinite`；
  - **OpenSees 实测差异**：OpenSees 3D 缺省用全局 Y 正交化得到 y（`y = normalize(Y − (Y·x)x)`、`z = x × y`），而 fea.js 按 `beam3d` 约定用 `vecxz` 缺省 `[0,0,1]`；对固定 x 两者可相差绕 x 的 90°。对拍 golden 的 3D 案例均显式给出 `vecxz`（并映射为 `-orient` 的 y 参考），差异记录于 §7。

### 3.2 局部变形、恢复力与刚度

记节点位移向量（2D：`[ux, uy(, rz)]`；3D：`[ux, uy, uz, rx, ry, rz]`），`Δu = u_j − u_i`、`Δθ = θ_j − θ_i`：

- 平动槽 `k = 0..ndm`：`d_k = t_k · Δu`（`t_0 = x, t_1 = y, t_2 = z`）；
- 3D 转动槽 `k = 3..5`：`d_k = t_{k−3} · Δθ`；
- 2D 转动槽（`ndf=3`，槽 2）：`d_2 = rz_j − rz_i`；
- 材料：`σ_k = σ_k(d_k)`（`q_k`），切线 `k_k = dσ_k/dd_k`（`None` 槽位 `k_k = 0, q_k = 0`）；
- 装配：`f_i = −Σ_k q_k b_k`、`f_j = +Σ_k q_k b_k`（`b_k` 对 2D 转动槽为 `[0,0,−1]` / `[0,0,+1]`；对平动槽为 `−t_k` / `+t_k`）；
- `K = Σ_k k_k b_k b_kᵀ`（全局 dof 顺序 `[节点 i 的 ndf 个 dof, 节点 j 的 ndf 个 dof]`）；
- `force()` 返回 `[f_i, f_j]`（= `K_e·d`，零长度弹簧节点力）；`basic_force()` 返回 `[q_0, …, q_{n−1}]`（空槽恒 `0`）；`basic_deformation()` 返回 `[d_0, …, d_{n−1}]`（**所有槽位保留几何投影，含 `None` 槽位**；`None` 槽位 `q = 0`）；
- `axial_force()`：槽 0 为 `Some` 时 `Some(q_0)`，否则 `None`（`Session::axial_force` → `unimplemented`，消息 `element {tag} (TwoNodeLink) has no axialForce`）；
- `stress()` / `strain()` / `section_force()` / `section_deformation()` 均 `None`。

### 3.3 材料状态与回滚

- `update()` 中：重算 `axes` → 由节点 trial 位移/转角计算每个槽位 `d_k`（`None` 槽位仍写几何投影，`force/tan` 置 0）→ 对每个 `Some(mat)` 槽位执行 `set_trial_strain(d_k)` 并读取 `stress()` / `tangent()` 缓存；`tangent_stiff` / `resisting_force` 只按缓存装配，不再次调用材料。
- `commit_state`：先对每个 `Some(mat)` 调用 `commit_state()`，再把当前 `def/force/tan` 写入 `c_def/c_force/c_tan`；
- `revert_to_last_commit` / `revert_to_start`：把 `c_*` 写回当前缓存，并对材料调用对应 `revert_*`；
- 失败步回滚后 `toJSON()` 逐位恢复（测试覆盖）。

### 3.4 支持矩阵（实测）

| 路径 | 支持 | 说明 / 实测 |
|---|---|---|
| 静力 `LoadControl` + `Linear` / `NewtonRaphson` / `ModifiedNewton` / `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` | ✓ | 7 算法解析解 `u = [0.001, 0.004]`、`N = 1`（≤1e-8）；3 步线性 `u = 3×` |
| `DisplacementControl` + 6 非线性算法 | ✓ | 每步 `u = 0.002`、`N = 2`；Steel01 12 步循环对拍 golden |
| `ArcLength` + `NewtonRaphson` / `ModifiedNewton` | ✓ | 3 步 `N = 2s`；四新算法 + `ArcLength` 沿用既有 `badArgs` |
| `MinUnbalDispNorm` | ✓ | 3 步 `N = P(t) = 10·t`、`u = 0.01·t` |
| 时程 `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha(ρ∞=1)` / `ExplicitDifference` | ✓ | SDOF 自由振动 `u0=1, ω=10`：`max|u−cos(ωt)|` = `1.003e-3`（Newmark/GA）、`1.258e-3`（HHT）、`2.008e-3`（TRBDF2）、`8.024e-5`（Explicit，dt=0.002）；Steel01 非线性 Newmark 屈服 `max|q| > Fy`；Rayleigh `αM=2` 包络衰减 `0.4..0.65` |
| `eigen` | ✓ | `λ=100, ω=10, T=2π/10`，振型 `[0,0,1,0]`，只读（`toJSON()` 前后一致） |
| `modalDamping` / `responseSpectrum` | ✓（经通用路径） | 依赖 `K`/`M` 装配；TwoNodeLink 无质量，节点质量由 `Node.mass` 提供 |
| recorder / envelopeRecorder | ✓ | `basicForce` / `basicDeformation` 支持全部槽位，`axialForce` 槽 0 有材料时支持。槽 0 为 `null` 时：`{field:"axialForce"}` 或显式 `component: 0` 在 JS 走旧 `ElementAxial` 路径 → `unimplemented`（与 `el.axialForce()` 一致）；`component ≥ 1` 新路径 → `badArgs`；Rust `RecorderSpec::Element{field:"axialForce", component:0}`（显式新路径）→ `badArgs`。`stress`/`strain`/`section*` → `badArgs` |
| 快照 `toJSON`/`fromJSON`/`saveBinary`/`loadBinary` | ✓ | §4 |
| 约束（`rigidDiaphragm` / `equalDOF` / `rigidLink` / `imposedMotion`） | 不涉及 | 通用静力/时程路径按既有约束逻辑处理（本批未新增组合测试） |

## 4. 快照（M6.5 JSON / 二进制）

### 4.1 JSON 元素条目（`version = 1`）

```json
{
  "type": "TwoNodeLink", "tag": 1, "i": 1, "j": 2,
  "materials": [ { "type": "Steel01", "params": { … }, "state": { … } }, null ],
  "orientation": [1.0, 0.0],
  "vecxz": null,
  "state": {
    "deformation": [0.0, 0.0], "force": [0.0, 0.0], "tangent": [100.0, 0.0],
    "cDeformation": [0.0, 0.0], "cForce": [0.0, 0.0], "cTangent": [100.0, 0.0]
  }
}
```

- `materials`：长度 = 槽位数（1..=ndf），`null` 表示不耦合；非 null 项复用既有单轴材料快照格式（`uniaxial_from_state`，含材料完整 committed + trial 状态）；恢复时未知材料类型/缺字段/畸形 → `badArgs`（路径含 `TwoNodeLink material slot k`）。
- `orientation`：`null` = 缺省（由节点坐标决定）；数组长度必须 = `ndm`（2 或 3），数值有限且非零（缩放归一化）。
- `vecxz`：`null` = 缺省 `[0,0,1]`；2D 必须为 `null`（写出 `null`，非 null → `badArgs`）；3D 数组长度必须 = 3，非零有限；**恢复时结合节点坐标解析出的 x（`orientation` 为 `null` 时取 `j−i` / 重合回退）校验不与 x 平行**（3D 缺省方向沿 z + 缺省 `vecxz` → `badArgs`，`fromJSON`/`loadBinary` 即拒绝）。
- `state`：`deformation` / `force` / `tangent` / `cDeformation` / `cForce` / `cTangent` 六个数组，长度均 = 槽位数，数值有限；键白名单严格（未知键 → `badArgs`）。`materials[k] == null` 的槽位要求 `force[k]`、`tangent[k]`、`cForce[k]`、`cTangent[k]` 均为 `0`（否则 `badArgs`）；`deformation`/`cDeformation` 为几何投影，允许非零。
- 顶层元素键白名单：`type` / `tag` / `i` / `j` / `materials` / `orientation` / `vecxz` / `state`；未知键 → `badArgs`。
- 恢复顺序：`nodes` → 元素（`i`/`j` 已存在）→ `patterns`；`TwoNodeLink::new` 语义校验（维度、`i != j`、`orientation`/`vecxz`、材料槽位）在恢复时同样执行，随后以节点坐标调用 `validate_axes` 校验解析出的局部轴，再由 `restore_state` 校验/写入缓存与材料状态。恢复路径中元素/约束引用缺失节点统一包装为 `badArgs`（消息含路径与原因）；模式荷载引用缺失节点沿用既有 `notFound`。
- 旧快照兼容：不含 `TwoNodeLink` 的旧 JSON / 二进制快照不受影响（`ELEMENT_TYPE_NAMES` 由 12 → 13，旧类型名全部保留）；`toJSON()` / `saveBinary()` 对既有模型输出逐位不变。

### 4.2 二进制

- 新增记录类型 `TwoNodeLink`（`type_name = "TwoNodeLink"`，`tag` = 单元 tag），payload 与 JSON 条目同构（通过 `StateValue` 编解码）；位于其他内置单元记录之间（按 tag 升序）。
- 往返：`Model.fromJSON(m.toJSON()).toJSON() === m.toJSON()`；`Model.loadBinary(m.saveBinary()).toJSON() === m.toJSON()`；`loadBinary` 后 `saveBinary()` 与原始字节一致（含 Steel01 循环中途状态、空槽 `deformation`/`cDeformation` 非零几何投影）。
- 畸形二进制：`decode_snapshot` 后篡改 `TwoNodeLink` 记录（`i == j`、`orientation` 零、缺 `materials`、`state.force` 长度不足、`i = 99` 引用缺失节点、`vecxz` 平行且 `orientation=null` 或两者均 `null` 的 3D 缺省方向、空槽 `state.force/tangent` 非零），重算 FNV 后 `fromBinary` 均 `badArgs`；未知记录类型 / 损坏校验和沿用既有错误。
- 续算：Steel01 12 步循环在第 4 步快照 → JSON / 二进制恢复 → 续 8 步，与连续 12 步 `toJSON()` / `saveBinary()` / `basicForce()` 逐位一致。

## 5. OpenSeesPy 3.8.0 对拍（oracle）

- 探针：`oracle/probes/probe_two_node_link.py`（dev-only；11 项检查 + golden 复现 8 协议 `max|diff| = 0.000e+00`）；协议：`oracle/cases/M7_two_node_link.py`；golden：`tests/golden/M7_two_node_link.json`（`rtol=1e-10, atol=1e-12`，1 组 `protocols`，8 协议）。
- 实测结论（`probe_two_node_link.py`）：
  1. 2D `-orient` 仅使用 x（归一化）；y 恒为 x 逆时针 90°；给非正交/未归一 y 结果不变；
  2. 2D `ndf=3` 转动槽 `d = rz_j − rz_i`（直接相减，不投影）；3D 转动槽 `d_k = t_k·(θ_j − θ_i)`；
  3. 3D 局部 z = x × y（实测 `x=(0,0,1), y=(0,1,0)` → z=(−1,0,0)；`bd` 与 `u = Σ d_k t_k` 一致）；
  4. 缺省方向 = `(p_j − p_i)/|p_j − p_i|`（3D 位移沿 (1,2,3) → `bd_0 = 0.0374165739`）；
  5. 力向量 `eleForce = [−Σ q_k t_k; +Σ q_k t_k]`（i 端负、j 端正；重合节点时与 fea.js `force()` 一致）；`basicForce = q`；
  6. 节点重合且未给 `-orient` 时 OpenSees 产生零方向/NaN/奇异；fea.js 回退 `[1,0]`/`[1,0,0]`（偏差见 §7）；
  7. **非重合节点 + `shearDist`**：OpenSees 默认 `shearDist = 0.5` 含转动-平动刚体臂耦合；显式 `-shearDist 1.0`（2D）/ `-shearDist 1.0 1.0`（3D）退化为零长度弹簧语义，与 fea.js 的 `disp` / `basicDeformation` / `basicForce` 一致。实测（2D `ndf=3`、节点 (0,0)-(1,0)、x=(1,0)、Elastic [100,200,300]、Fy=1）：默认 `u2=[0, 0.005833333333, 0.001666666667]`、`bd=[0, 0.005, 0.001666666667]`、`bf=[0, 1, 0.5]`，`-shearDist 1.0` `u2=[0, 0.005, 0]`、`bd=[0, 0.005, 0]`、`bf=[0, 1, 0]`；3D `L=1`：默认 `bf=[0, 1, 0, 0, 0, 0.5]`，`-shearDist 1.0 1.0` `bf=[0, 1, 0, 0, 0, 0]`。另：非重合节点时 OpenSees `eleForce` 端力变换含局部 x 臂长 L 的力矩项（见 §7）。
- Golden 协议（8 组，既有 6 组字段与数值不变、新协议追加在末尾）：
  - `2d_elastic_2slot`、`2d_elastic_default_orient`、`2d_elastic_3slot`、`2d_steel01_cycle`（12 步 DisplacementControl，Steel01 Fy=2, E=100, b=0.05）、`3d_elastic_6slot`、`3d_elastic_rotated`；
  - 新增非重合协议：`2d_ndf3_noncoincident`（节点 (0,0)-(1,0)，`orientation [0.6,0.8]`，`-orient (0.6,0.8,0, −0.8,0.6,0)`，`-shearDist 1.0`）与 `3d_6slot_noncoincident`（节点 (0,0,0)-(0,0,2)，`orientation [0,0,1]`，`vecxz [−1,0,0]`，`-orient (0,0,1, 0,1,0)` 即 `y_ops = normalize(vecxz × x)`，`-shearDist 1.0 1.0`）；
  - Rust 对拍实测：线性 7 协议 **max|diff| = 6.661e-16**、Steel01 12 步 **max|diff| = 2.220e-16**（`disp` / `basicForce` / `basicDeformation` 全部协议；`eleForce` 对 5 个重合节点或 `ndf=2` 协议对拍；JS golden 测试同样覆盖 7 个线性协议）。
- 说明：OpenSees `basicDeformation` / `basicForce` 只按 `-dir` 列出方向；fea.js 按槽位数组长度返回，无材料槽 `basicForce = 0`、`basicDeformation` 保留几何投影（golden 中 2D/3D 协议均对完整槽位输出，`-dir` 跳过方向的槽位在 golden 中为 0）。2D `ndf=3` 转动槽与 3D 6 槽均以实测对拍为准。

## 6. 测试与验证

- Rust 单元测试（`two_node_link.rs`，**5**）：轴系/构造校验/快照往返；轴系校验缩放归一化 + 3D 缺省方向平行（`axes_validation_scaled_norm_and_parallel_default`）；空槽状态恢复必须为 0 且几何投影保留（`null_slot_state_must_be_zero_on_restore`）。
- Rust 集成测试（`crates/feajs-api/tests/m7_two_node_link.rs`，**22 tests**）：
  - golden 线性 7 协议 / Steel01 12 步；
  - 解析三槽（`E=1000/500/300`、`orientation [0.6,0.8]`、载荷 `[1.2,−0.6,0.3]` → `bd=[0.00024,−0.00264,0.001]`、`bf=[0.24,−1.32,0.3]`、`u=[0.002256,−0.001392,0.001]`、反力平衡）；
  - 45° 解耦：`K00=K11=150, K01=K10=−50`，`d0=1/(100√2)`、`d1=−1/(200√2)`；默认方向 `(3,4)→(0,0)` → `bd=[−0.022,−0.002]`；
  - null 槽位（slot0 空 / ndf=2 仅剪切 / `axialForce` 错误码与 recorder 语义 / 旋转 orientation `[null, Elastic(500)]` 几何投影 `bd=[0.008888888888888889, 0.006666666666666667]`、`bf=[0, 3.3333333333333335]`）；
  - 3D 6 槽 + `vecxz`：`u=[1/300, 0.01, 0.03, 0.4/600, 0.001, 0.0015]`、`bd=[0.03,0.01,−1/300,0.0015,0.001,−0.4/600]`、`bf=[3,2,−1,0.6,0.5,−0.4]`、`force` 12 元；缺省方向 `x=(0,0.6,0.8), vecxz=[0,0,1]` → `bd=[0.036,−0.005,0.0006667]`、`u=[0.005,0.0216−0.0008/1.5,0.0292]`；
  - 等效 Truss 5 步逐位一致（`u` / `axialForce` / `force` 位相等，`N=10s`）；
  - 静力：LoadControl 7 算法、3 步、DC 6 算法、ArcLength 2 算法 3 步、MinUnbal 3 步；
  - 时程：5 积分器 SDOF `ω=10` 误差与阻尼包络；Steel01 非线性 Newmark 屈服 + 续算快照一致；
  - eigen 只读 + 解析值；
  - recorder/envelope 5 个记录器 + 包络极值 + 错误字段/分量；
  - 校验错误全类且失败不改状态（含 3D 缺省方向沿 z + 缺省 `vecxz` → `badArgs`、沿 x 合法）；平行两单元；元素查询；
  - 快照往返/续算（Steel01 9 步，第 4 步中断）/旧快照/畸形 JSON 25+ 类（含 `i=99`、空槽 `force/tangent/cForce/cTangent` 非零）/3D 4 类/畸形二进制 7 类（含 `i=99`、空槽 state、默认方向平行）；
  - 独立审查修订回归：`default_3d_axes_validation_creation_and_snapshot_paths`（创建/JSON/二进制默认方向 + 平行 `vecxz` → `badArgs`，合法缺省通过）；`null_slot_keeps_geometric_projection_with_rotated_orientation`（几何投影 + 快照往返）；`large_finite_orientation_and_vecxz_are_scale_invariant`（`1e308` 与普通向量逐位等价）。
- JS 测试（`tests/js/m7_two_node_link.test.ts`，**12 tests**）：facade 构造与 `addTwoNodeLink` 直调、解析/45°/默认方向、null 槽位/平行/等效 Truss、null 槽位旋转 orientation 几何投影、3D 6 槽 + vecxz、Steel01 循环对等效 Truss、静力各路径、时程 5 积分器 + 阻尼 + eigen + recorder/envelope（含显式 `component:0` → `unimplemented`）、校验错误（含 3D 缺省方向沿 z → `badArgs`、沿 x 合法）、快照往返/续算/旧/畸形（含 `i=99`、空槽 state 非零、3D 默认方向平行）、golden 线性 7 协议对拍、大有限数缩放归一化。
- 示例：`examples/two_node_link.js`（31/31 checks；循环轴力序列逐项断言 `[1, 2, 2.05, 1.05, −0.95, −1.95, −0.95, 1.05, 2.15]`）。
- 全量复验数字见 `docs/MILESTONE-M7.md` §4 与最终交付报告（Rust **575 passed / 0 failed / 2 ignored**；vitest **40 files / 313 tests**；examples **38/38**；goldens **24**；wasm raw **1,388,308 B** / gzip **475,823 B**，余量 **36,177 B ≈7.1%**）。

## 7. 偏差与限制

- **非重合节点转动/平动语义（等价 OpenSees `-shearDist 1.0`）**：fea.js 始终按零长度弹簧计算 `t·(u_j − u_i)`、`rz_j − rz_i`、`t·(θ_j − θ_i)`，不引入刚体臂/长度修正；等价于 OpenSees `twoNodeLink -shearDist 1.0`（2D）/ `-shearDist 1.0 1.0`（3D）。**与 OpenSees 默认 `shearDist = 0.5` 不同**：默认含转动-平动刚体臂耦合（未实现 `shearDist` 参数）。数字（`probe_two_node_link.py` #10/#11）：2D ndf=3 节点 (0,0)-(1,0)、x=(1,0)、Elastic [100,200,300]、Fy=1 → 默认 `bd=[0, 0.005, 0.001666666667]`、`bf=[0, 1, 0.5]`；`-shearDist 1.0` `bd=[0, 0.005, 0]`、`bf=[0, 1, 0]`（fea.js 同）。3D ndf=6 L=1：默认 `bf=[0, 1, 0, 0, 0, 0.5]`，`-shearDist 1.0 1.0` `bf=[0, 1, 0, 0, 0, 0]`（fea.js 同）。非重合 golden 协议显式 `-shearDist` 对拍 `disp`/`basicForce`/`basicDeformation`。**端力附加差异**：非重合节点时 OpenSees `eleForce` 端力变换含局部 x 臂长 L 的力矩项（`M_i += −L·(x×F_j)`）：2D 新协议 `eleForce[2] = −0.9`（fea.js `force()` = `K_e d` 给 `−0.5`），3D 新协议 i 端转动分量 `(3.6, −2.5, −0.6)`（fea.js `(−0.4, −0.5, −0.6)`）；fea.js `force()` 按零长度弹簧节点力 `±q_k t_k` 输出，`eleForce` 仅对重合节点或 `ndf=2`（无转动 dof）协议对拍。
- **2D `orientation` 仅用 x**：与 OpenSees 3.8 实测一致；y 恒为 x 逆时针 90°，不接受独立 y 轴（与任务书/文档一致）。
- **3D 缺省 `vecxz` 取 `[0,0,1]`（beam3d 约定）**：OpenSees 3D 缺省用全局 Y 正交化；两者在固定 x 下可相差绕 x 的 90°（例如 `x=(0,0.6,0.8)`：fea.js `y=(−1,0,0)`，OpenSees 缺省 `y` 不同）。`vecxz` 是 z 参考向量，OpenSees `-orient` 第二向量是 y 参考；golden 3D 案例显式给出 `vecxz` 并按 `y_ops = normalize(vecxz × x)` 映射 `-orient`。后续「TwoNodeLink 更多方向」可评估是否增加 OpenSees 兼容缺省开关。
- **3D 缺省方向 + `vecxz` 平行校验**：`Session::add_two_node_link` 与 `model_io` 恢复入口在节点坐标可用时解析局部轴（缺省 `j−i` / 重合 `[1,0]`、`[1,0,0]`）并用有效 `vecxz`（缺省 `[0,0,1]`）校验非平行；`3D` 节点沿 z 且省略 `orientation`/`vecxz` 时创建即 `badArgs`（不再等到 `systemMatrix()`）；JSON/二进制同变异恢复入口即 `badArgs`。
- **重合节点且未给 `orientation`**：OpenSees 产生零方向 → 刚度/力 NaN 或奇异；fea.js 回退 `[1,0]`（2D）/ `[1,0,0]`（3D）并允许使用，便于零长度连接建模（与任务书要求一致）。
- **槽位/方向映射**：OpenSees 用 `-dir` 稀疏列出方向；fea.js 用槽位数组（长度 = 槽位数，`null` 不耦合），`basicForce` 按槽位返回（空槽恒 `0`），`basicDeformation` 所有槽位保留几何投影（含空槽）；`-dir` 顺序在 OpenSees 中影响 `basic*` 顺序，在 fea.js 中始终按局部方向固定顺序（0=轴向、1=剪切、2=转动/3D z、3..5=3D 转动）。golden 对拍使用与槽位顺序一致的 `-dir`（或按槽位对齐映射）。
- **`axialForce` 错误码**：槽 0 为 `null` 时 `Element::axial_force()` 返回 `None` → `Session::axial_force` / 旧 recorder 形态 `{field:"axialForce"}`（JS 显式 `component: 0` 亦归入旧 `ElementAxial` 路径）沿用既有 `unimplemented`（消息含 `has no axialForce`，与 `el.axialForce()` 一致）；JS `component ≥ 1` 新路径 → `badArgs`；Rust `RecorderSpec::Element{field: AxialForce, component: 0}` 显式新路径 → `badArgs`。既有兼容行为未改。
- **无质量**：单元自身不贡献质量矩阵（`has_mass() = false`；`Element::mass_matrix` 使用 trait 默认实现，**不触碰 `out`**；`Session::mass_matrix` 仅含节点质量），时程/eigen 需节点质量或其它单元质量；与 OpenSees `twoNodeLink` 无质量选项的常见用法一致。
- **无几何非线性**：仅零长度小变形连接，不含 P-Delta / 大转动 / 长度变化；不引入单元长度/刚体臂。
- **3D 局部轴约定与 `beam3d.rs` 一致**（`z = normalize(vecxz − (vecxz·x)x)`、`y = z × x`）；2D 用 `[−sin, cos]`。若既有 `beam3d.rs` 约定在后续调整，需同步复核本单元。
- **归一化与校验**：`orientation`/`vecxz`（以及缺省 `j−i` 方向）使用缩放范数，大有限数（`1e308`）与同方向普通向量等价；归一化后检查有限，避免零刚度/误判平行。
- **快照恢复错误码**：元素/约束恢复路径 `NotFound` 统一包装为 `badArgs`（消息保留原因，含 `elements[i] (...)` / `diaphragms[i]` / `equalDofs[i]` / `rigidLinks[i]` / `imposedMotions[i]` 路径）；模式荷载引用缺失节点沿用既有 `notFound`（M6.5 既有测试契约）；创建 API 节点缺失保持 `notFound`。空槽位 `state.force/tangent/cForce/cTangent` 必须为 `0`（否则 `badArgs`）；`deformation/cDeformation` 保留几何投影（允许非零，保证空槽快照往返与回滚一致）。
- **材料范围**：任一内置 `UniaxialMaterial`（Elastic / Steel01 / Steel02 / ElasticPP / Concrete01 / Concrete02 / Concrete04 / BoucWen）与 JS 注册材料均可按槽位使用；测试以 `Elastic` 与 `Steel01` 为主。
- **约束组合**：未专门测试与 `rigidDiaphragm` / `equalDOF` / `rigidLink` / `imposedMotion` 的组合；这些路径由既有通用静力/时程/约束代码处理（未新增特化）。
- **wasm 体积与预算风险**：release raw **1,388,308 B**（较 M7-10 +24,930 B；审查修订 +1,866 B）/ gzip **475,823 B**（+7,831 B；审查修订 +457 B），预算 gzip 上限 512,000 B、余量 **36,177 B（≈7.1%）**，余量偏紧；后续每批以 `pnpm --filter feajs-web check:budget` 为硬门禁（raw ≤ 1,572,864 B / gzip ≤ 512,000 B），新增 wasm 类/校验代码优先裁剪。
