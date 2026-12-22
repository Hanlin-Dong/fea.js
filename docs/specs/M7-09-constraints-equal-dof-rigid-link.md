# M7-09 · `equalDOF` 与 `rigidLink`（`bar` / `beam`）约束

> 里程碑：`docs/02-feajs-开发计划.md` §M7 优先级 8 第一批 · 状态：**完成**（clean-room，无新外部依赖；提交 `31bc3be`（独立审查：不通过 0 Blocker / 1 Major / 3 Minor / 1 Nit → 审查修订完成，修订提交 `f71688c`；报告 `docs/reviews/codex-independent-review-M7-09-2026-12-22.md`））· 日期：2026-12-22
> **M7-15 关联**：本文描述的**变换法**仍是 `equalDOF` / `rigidLink` 的默认行为（逐位不变）。M7-15 新增可选的**罚函数法**（`method: "penalty"` + `alpha`，缺省 `1e8`；`f = α g b`、`K = α b bᵀ`；与变换法/隔板不可混用；不支持路径扩充为 transient/eigen/modalDamping/responseSpectrum），详见 [`docs/specs/M7-15-penalty-constraints.md`](M7-15-penalty-constraints.md)。
> 代码：`crates/feajs-core/src/domain.rs`（`EqualDof` / `RigidLink` / `RigidLinkKind` / `has_constraints` / `add_equal_dof` / `add_rigid_link`）· `crates/feajs-analysis/src/diaphragm.rs`（`build_transform` 追加 equalDOF / rigidLink 行）· `crates/feajs-analysis/src/{static_analysis,transient,eigen,modal_damping}.rs`（`has_constraints` 路由 / 不支持路径）· `crates/feajs-api/src/session.rs`（`equal_dof` / `rigid_link` / 计数）· `crates/feajs-api/src/model_io.rs`（快照）· `crates/feajs-wasm/src/classes.rs`（`equalDOF` / `rigidLink`）· `packages/fea.js/scripts/build.mjs`（d.ts）
> 测试：`crates/feajs-api/tests/m7_constraints.rs`（24）· `feajs-core` 单测 +1 · `tests/js/m7_constraints.test.ts`（14）· 示例 `examples/constraints_equal_dof_rigid_link.js`（35/35 checks）

## 1. 目标与范围

在既有刚性隔板（`rigidDiaphragm`，M4-03）主从变换 `u_full = T·u_retained` 之上增加两类常用约束：

- **`equalDOF`**（等自由度）：从节点若干 dof 的位移等于主节点**同号** dof 的位移；
- **`rigidLink`**（刚性连接）：`"bar"`（从节点平动 = 主节点，转动不约束）；`"beam"`（从节点全部 dof 按主节点刚体运动学确定：平动含转动杠杆项、转动相等）。

行为参考：OpenSees `equalDOF(rNode, cNode, dof1..)` 与 `rigidLink("bar"|"beam", rNode, cNode)` 的**公开文档语义**（主从相等；bar 仅平动相等；beam 刚体运动学 + 转动相等）。实现为本库 clean-room 自写：复用隔板已有的 `ConstraintTransform`（`T` 稀疏行、`resolve` 递归展开与环检测、`project_triplets` / `project_vector` / `expand_vector`），未参考/复制任何上游源码。

不改：既有 `rigidDiaphragm` 行为（诊断、错误码、数值）与无约束模型行为逐位不变（既有 500 Rust / 37 files·271 vitest / 35 examples / 23 goldens 全过）；不改既有 golden 数值。

**支持范围（与 `rigidDiaphragm` 同集合）**：静力 `LoadControl`（`Linear` / `NewtonRaphson` / `ModifiedNewton` / M7-04 四种新算法）、`MinUnbalDispNorm`。**不支持**（`unimplemented`，与隔板一致并沿用其消息前缀）：`DisplacementControl`、`ArcLength`、全部时程积分器（`Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` / `ExplicitDifference`，含 `run(0)`）、`eigen`、`modalDamping`、`responseSpectrum`（内部走 `eigen`）。

## 2. 数据模型与校验（`feajs-core::Domain`）

### 2.1 存储

```rust
pub struct EqualDof { pub master: Tag, pub slave: Tag, pub dofs: Vec<usize> }   // dofs: 0-based 内部 dof 索引
pub enum RigidLinkKind { Bar, Beam }
pub struct RigidLink { pub kind: RigidLinkKind, pub master: Tag, pub slave: Tag }

pub struct Domain {
    // …既有字段…
    pub equal_dofs: Vec<EqualDof>,     // M7-09
    pub rigid_links: Vec<RigidLink>,   // M7-09
}
impl Domain {
    pub fn has_constraints(&self) -> bool;   // diaphragms | equal_dofs | rigid_links 任一非空
    pub fn constrained_slave_dofs(&self, tag: Tag) -> Vec<usize>;   // 该节点作为从节点被占用的 dof（升序去重）
    pub fn add_equal_dof(&mut self, master: Tag, slave: Tag, dofs: &[usize]) -> Result<(), FeaError>;
    pub fn add_rigid_link(&mut self, kind: RigidLinkKind, master: Tag, slave: Tag) -> Result<(), FeaError>;
}
pub fn diaphragm_slave_dofs(axis: usize) -> &'static [usize];       // axis 0 → {1,2,3}；1 → {0,2,4}；2 → {0,1,5}
pub fn rigid_link_slave_dofs(kind: RigidLinkKind, ndm: usize, ndf: usize) -> Vec<usize>;
```

- `Domain::clone` / `new` 同步复制 / 初始化新字段；
- 成功写入约束令 `Domain::stamp += 1`（结构改动计数，与隔板一致）；**失败不改状态**（不写入、不 bump stamp）；
- `dofs` 按调用顺序保存（允许乱序，不做排序/改写）；重导出：`feajs_core::{EqualDof, RigidLink, RigidLinkKind, diaphragm_slave_dofs, rigid_link_slave_dofs}`、`feajs_api::RigidLinkKind`。

### 2.2 从节点被约束的 dof 集合

| 约束 | 从节点被约束的 dof（0-based） |
|---|---|
| `rigidDiaphragm`（axis 0 = yz 平面） | `{1, 2, 3}`（`uy, uz, rx`） |
| `rigidDiaphragm`（axis 1 = xz 平面） | `{0, 2, 4}`（`ux, uz, ry`） |
| `rigidDiaphragm`（axis 2 = xy 平面） | `{0, 1, 5}`（`ux, uy, rz`） |
| `equalDOF` | 调用给定的 `dofs` |
| `rigidLink("bar")` | 平动 `0..min(ndm, ndf)`：2D → `{0,1}`；3D → `{0,1,2}`；`ndf=2` → `{0,1}`；`ndm=ndf=1` → `{0}`；**不含转动** |
| `rigidLink("beam")` | 全部 `0..ndf`（2D `ndf=3` / 3D `ndf=6`） |

### 2.3 创建校验（全部 `badArgs`，消息含具体原因；失败不改状态）

| 条件 | 错误码 | 消息要点 |
|---|---|---|
| `master` / `slave` 节点不存在 | `badArgs` | `equalDOF: master node 99 does not exist`（角色 + tag） |
| `master == slave`（自约束） | `badArgs` | `… cannot be its own slave (self-constraint)` |
| `equalDOF` `dofs` 为空 | `badArgs` | `requires at least one dof (0-based dof indices)` |
| `equalDOF` dof ≥ `ndf` | `badArgs` | `dof index 3 (0-based) out of range for ndf=3` |
| `equalDOF` 同一次调用内重复 dof | `badArgs` | `duplicate dof index 1 (0-based) in the same call` |
| 同一从 dof 已被既有约束占用（`equalDOF` / `rigidLink` / `rigidDiaphragm` 任一） | `badArgs` | `<what>: slave node 5 dof 0 (0-based) is already constrained by another constraint (rigidDiaphragm/equalDOF/rigidLink): the same slave dof may be constrained only once` |
| `rigidLink("beam")` 且 `(ndm, ndf)` 不是 `(2,3)` 或 `(3,6)`（含 `ndf=2` 无转动、`(3,3)`、`(2,4)` 等） | `badArgs` | `rigidLink("beam") requires rotational dofs: ndm=2, ndf=3 (2D, rz) or ndm=3, ndf=6 (3D, rx/ry/rz); model has ndm=2, ndf=2` |
| `add_diaphragm` 时从节点被约束 dof 已被 `equalDOF` / `rigidLink` 占用 | `badArgs` | 同上（`rigidDiaphragm: …`） |

- **同一从 dof 重复约束**：只允许一条约束占用某个 `(从节点, dof)`；不同从节点、或同一从节点的**不同** dof 可以分别被约束（例如 `equalDOF` 占从节点 2 的 `ux, rz`，`rigidLink("bar")` 仍可占该节点 `uy` 之外……bar 需要整组平动 `ux,uy`，故 `ux` 已被占时 bar 冲突；`bar` 先占 `ux,uy` 后 `equalDOF` 到 `rz` 仍合法）。
- **主节点不受限制**：主节点可同时是另一条约束的从节点（链）、可被多条约束引用为同一主节点（菱形）、其 dof 也可被固定（见 §3.3）。
- 与隔板的冲突是**双向**的：先建 `equalDOF`/`rigidLink` 再建隔板（`add_diaphragm` 检查），或先隔板再建新约束（`ensure_slave_dofs_free` 看 `Domain.diaphragms`），均 `badArgs`。隔板之间仍沿用既有**整节点**级重复检查（消息 `node S is already a slave of another rigidDiaphragm`，先于新 dof 级检查）。
- **从 dof 已被固定**：创建期不拒绝（与隔板一致——节点可在约束创建后被 `fix`）；求解期由 `build_transform` 报 `badArgs`（`<what>: constrained slave node S dof D is fixed (conflicting constraints)`）。
- **主 dof 被固定**：不冲突 → 该主项从展开中消失，从 dof 被约束为 0（与隔板一致，见 §3.3）。
- **环**：创建期不检测（与隔板一致：仅看从 dof 占用）；求解期 `resolve` 报 `badArgs`（`constraints (rigidDiaphragm/equalDOF/rigidLink): cyclic master/slave constraint dependency`，含 `cyclic`）。
- 节点不存在的错误码：M7-09 新约束用 `badArgs`（消息含 tag；任务书要求「创建时 badArgs」与「畸形约束快照引用不存在节点 → badArgs」统一），与 `rigidDiaphragm` 的 `NotFound` 不同（既有行为不改）。

## 3. 主从变换（`feajs-analysis::diaphragm::build_transform`）

`build_transform(domain, order, pos)` 依次处理 `diaphragms` → `equal_dofs` → `rigid_links`，向同一 `raw: Vec<Option<Vec<(usize, f64)>>>`（每行 = 该全 dof 对其他全 dof 的线性组合）追加行，随后：

- `resolve(g)`：固定 dof → 空行（约束为 0/不参与）；无约束自由 dof → 独立保留坐标 `[(r, 1.0)]`；有约束行 → 递归展开主项（链自动合成系数：`A←B←C` 的从 dof 行叠加为对 C 保留坐标的线性组合；**环** → `badArgs`）；
- `project_triplets`（`TᵀKT`）、`project_vector`（`Tᵀv`）、`expand_vector`（`T·u_r`）与隔板完全同构（未改实现）；
- 保留自由度 = 未固定且未被约束的自由 dof（顺序 = 全 dof 升序扫描）；`nretained == 0` 时线性/Newton 路径 `u_r = []`；
- 求解/残差/反力语义同隔板：线性静力 `u_r = K_r⁻¹ P_r`、Newton `K_r Δu_r = Tᵀ(P − f_int)`、`u ← u + T Δu_r`；收敛判据不变；**`reactions()` 仍是全部 dof 的 `f_int − P`**（固定 dof = 支座反力；从 dof 与主节点被约束方向 = 约束力；ΣR = −ΣP 恒成立）。

`ndf != 6` 的检查改为**仅当存在 `diaphragms` 时**执行（`rigidDiaphragm requires ndf=6`）；新约束对任意合法 `ndm/ndf` 生效（见 §2.2/§2.3）。`build_transform` 的 `constraint_pos` 对不存在的节点返回 `badArgs`（纵深防御，正常路径已在创建期拒绝）。

### 3.1 `equalDOF`

```text
u_full[g(slave, d)] = u_full[g(master, d)]          （d ∈ dofs，同一 dof 索引，0-based）
```

- 任意 `ndf` 的合法 dof（含固定/未用 dof 的组合只要 `d < ndf`）；`dofs` 逐项独立成行，可只绑部分 dof；
- 系数恒为 `1.0`（无杠杆项）。

### 3.2 `rigidLink("bar")`

```text
u_s[d] = u_m[d]     d ∈ 0..min(ndm, ndf)             （2D: ux, uy；3D: ux, uy, uz；ndf=2: ux, uy）
```

- **转动不约束**（从节点转动 dof 保留自身自由度 / 可被固定 / 可再被 `equalDOF` 绑定）；
- 无杠杆项（平动直传）；从节点荷载经 `TᵀP` 原样传到主节点；从节点约束力 = `−P_slave`（无单元时）。

### 3.3 `rigidLink("beam")`（小转动刚体运动学）

2D（`ndm=2, ndf=3`，`Δx = x_s − x_m`、`Δy = y_s − y_m`；与隔板 dir=3 公式相同）：

```text
ux_s = ux_m − Δy · rz_m
uy_s = uy_m + Δx · rz_m
rz_s = rz_m
```

3D（`ndm=3, ndf=6`，`Δx = (Δx, Δy, Δz)`）：

```text
u_s = u_m + θ_m × Δx
θ_s = θ_m
θ × Δx = ( ry·Δz − rz·Δy,  rz·Δx − rx·Δz,  rx·Δy − ry·Δx )
即：
ux_s = ux_m + Δz·ry_m − Δy·rz_m
uy_s = uy_m + Δx·rz_m − Δz·rx_m
uz_s = uz_m + Δy·rx_m − Δx·ry_m
rx_s = rx_m,  ry_s = ry_m,  rz_s = rz_m
```

- 与隔板公式逐项一致（隔板 dir=1/2/3 分别是 3D 刚体运动学在 `rx` / `ry` / `rz` 单轴转动时的特例：`Δy=Δz=0` 时 `ux_s = ux_m`、`uy_s = uy_m + Δx·rz` 等）；
- 零系数项（`Δx=0` 等）在 `resolve` 中跳过（不引入无关系数）；
- 只约束从节点**全部全部 dof**（`0..ndf`）；从节点无其他单元时，其荷载由 `TᵀP` 转为「主节点等效力 + 等效力矩」（`M_eq = M + Δx × F`），实现按刚体静力等效传递。

**链**：`rigidLink("beam", 2→3)` + `rigidLink("beam", 3→4)` 由 `resolve` 叠加系数：节点 4 的展开 = 主节点 2 的刚体运动学按累积偏移 `Δ23 + Δ34` 外推（测试验证与单条 `beam 2→4` 累积偏移逐分量一致）。

### 3.4 固定 / 链 / 环 / 相容量化

| 情形 | 行为 |
|---|---|
| 主 dof 被固定 | `rows[master dof] = []` → 从 dof 行相应项消失 → 从 dof 位移 = 0（约束力 = `f_int − P` 在从 dof 上） |
| 从 dof 被固定 | 求解期 `badArgs`（`… is fixed (conflicting constraints)`） |
| 链 `A←B←C` | `resolve` 递归展开（混合类型亦可：`equalDOF` + `bar`/`beam` 链、`beam` 链） |
| 环 `A→B→A` | 求解期 `badArgs`（消息含 `cyclic`）；状态不变 |
| 同一从 dof 两处 | 创建期 `badArgs`（§2.3） |
| 主节点同时为另一约束的从节点 | 允许（链） |

## 4. 静力支持矩阵（与 `rigidDiaphragm` 同集合）

| 静力路径 | 无约束 | 隔板 / equalDOF / rigidLink |
|---|---|---|
| `LoadControl` + `Linear`（`run_static_step`） | ✓ | ✓（`run_static_step_with_constraints`：`K_r = TᵀKT`） |
| `LoadControl` + `NewtonRaphson` / `ModifiedNewton`（`run_newton_step`） | ✓ | ✓（`run_newton_step_with_constraints`，收敛判据 `‖Δu‖₂`） |
| `LoadControl` + `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`（M7-04） | ✓ | ✓（`AlgoSpace::Retained`，判据 `‖T αΔu_r‖₂`） |
| `MinUnbalDispNorm`（六种非线性算法） | ✓ | ✓（`run_min_unbal_step` → `run_newton_step`） |
| `DisplacementControl` | ✓ | `unimplemented`（`DisplacementControl with rigidDiaphragm/equalDOF/rigidLink constraints is not supported (use LoadControl)`；M7-09 审查修订后 `run(0)` 也前置拒绝） |
| `ArcLength` | ✓ | `unimplemented`（`ArcLength with rigidDiaphragm/equalDOF/rigidLink constraints is not supported (use LoadControl or DisplacementControl)`；`run(0)` 也校验） |

- 5 处 `if !domain.diaphragms.is_empty()` 路由（`static_analysis.rs` 线性 / Newton / 新算法 + DC / ArcLength；`session.rs` 时程入口与 ArcLength 入口）改为 `domain.has_constraints()`；
- `transient`（5 积分器，含 `run(0)`，`Session::run_transient_integrator_into` 与 `TransientContext::new` 两处）/ `eigen` / `modalDamping` → `unimplemented`，消息 `… with rigidDiaphragm/equalDOF/rigidLink constraints is not supported…`（保留 `rigidDiaphragm` 子串以兼容既有断言）；`responseSpectrum` 经 `solve_eigen` 透传同一错误；
- P-Delta：`K` 含几何刚度时同样走 `TᵀKT`（测试：轴向 −80 + 侧向 3.0 的 `PDelta2D` 柱，约束模型 `ux = 3.0/(3EI/H³ + N/H) = 3/8.2`，与无约束同模型逐分量一致）；
- 单元力/位移查询（`element_force`、`axial_force`、`basic_force`、`node_disp`、`reactions`、`system_matrix`）语义不变（`system_matrix` 仍是未消去约束的完整 `K`）。

## 5. 快照（M6.5 JSON / 二进制）

### 5.1 JSON（`version = 1`，字段追加在 `diaphragms` 之后、`patterns` 之前）

```json
"equalDofs":  [{ "master": 2, "slave": 4, "dofs": [0, 1] }],
"rigidLinks": [{ "type": "beam", "master": 2, "slave": 3 }, { "type": "bar", "master": 4, "slave": 5 }],
```

- 输出恒写出两字段（空列表为 `[]`）；顺序 = 创建顺序；`dofs` 按创建时顺序（0-based）；
- **旧快照**（M7-09 之前生成，无这两个字段）→ 按空列表兼容（`fromJSON` / `loadBinary` 均可加载）；
- 二进制：新增记录类型 `EqualDof`（tag = 序号）与 `RigidLink`（tag = 序号），位于 `Diaphragm` 之后、`PlainPattern` 之前；payload 与 JSON 同构（`StateValue` 对象）；旧二进制无这两类记录 → 空列表。

### 5.2 恢复校验（畸形 → `badArgs`）

逐条走创建期校验（`Domain::add_equal_dof` / `add_rigid_link`），因此与 §2.3 完全同一套错误；另加严格结构校验：

| 畸形 | 错误码 | 消息要点 |
|---|---|---|
| `equalDofs` / `rigidLinks` 非数组 | `badArgs` | `snapshot: equalDofs must be an array, got …` |
| 条目未知键 | `badArgs` | `snapshot: equalDofs[0]: unknown field "extra" (supported: master, slave, dofs)` |
| 条目非对象 / 缺字段 / 类型错 | `badArgs` | `snapshot: …` / `missing field` |
| `dofs` 非数组 / 元素非整数 / 负数 | `badArgs` | `equalDofs[0].dofs[0] must be an integer` / `must be >= 0` |
| dof ≥ `ndf` / 重复 dof / 空 `dofs` | `badArgs` | `equalDofs[0]: equalDOF: dof index 3 (0-based) out of range …` 等 |
| 引用不存在节点 / 自约束 | `badArgs` | `equalDofs[0]: equalDOF: master node 99 does not exist` / `self-constraint` |
| 同一从 dof 重复 / 与 `rigidLink` / 与隔板冲突 | `badArgs` | `already constrained`（按恢复顺序 `diaphragms → equalDofs → rigidLinks` 落在后加入者上） |
| `type` 未知（非 `"bar"`/`"beam"`）或非字符串 | `badArgs` | `rigidLinks[0]: unknown rigidLink type "truss" (supported: bar, beam)` |
| `beam` 在 `ndf=2`（或 `(ndm,ndf)` 不匹配） | `badArgs` | `rigidLinks[0]: rigidLink("beam") requires rotational dofs: …` |
| 二进制记录 `EqualDof` / `RigidLink` 的 tag ≠ 序号 | `badArgs` | `snapshot: equalDof record tag 5 must equal its index 0` |
| 二进制未知记录类型 | `badArgs` | `unknown type_name "…" in binary snapshot record (tag N) (supported: Node, …, Diaphragm, EqualDof, RigidLink, PlainPattern, Session)` |

往返：`fromJSON(toJSON())` 逐字节一致（含 `equalDofs`/`rigidLinks`）；`loadBinary(saveBinary())` 逐字节一致且 `toJSON()` 与 JSON 路线一致；**多步静力中途快照 → JSON/二进制恢复 → 续算与连续运行逐分量一致**（`toJSON()` 逐字节相等）。

## 6. API

### 6.1 Rust（`Session`）

```rust
impl Session {
    /// 等自由度：从节点 slave 的 dofs（0-based）与主节点 master 同号 dof 相等；校验见 Domain::add_equal_dof。
    pub fn equal_dof(&mut self, master: Tag, slave: Tag, dofs: &[usize]) -> Result<(), FeaError>;
    /// 刚性连接：RigidLinkKind::{Bar, Beam}；校验见 Domain::add_rigid_link。
    pub fn rigid_link(&mut self, kind: RigidLinkKind, master: Tag, slave: Tag) -> Result<(), FeaError>;
    pub fn equal_dof_count(&self) -> usize;   // 查询（测试用）
    pub fn rigid_link_count(&self) -> usize;
}
```

`Session::rigid_diaphragm` 不变；`feajs_api` 重导出 `RigidLinkKind`。

### 6.2 JS / d.ts

```ts
m.equalDOF(masterNode: Node, slaveNode: Node, dofs: number[]): void   // dofs 1-based，非空，每项整数 1..=ndf
m.rigidLink(type: "bar" | "beam", masterNode: Node, slaveNode: Node): void
```

- `masterNode` / `slaveNode` 必须是 `m.addNode(...)` 返回的 `Node` 句柄（`{ tag: 1 }` 裸对象 → `badArgs`「must be a Node handle returned by addNode()」）；缺失 / `null` / `undefined` → `badArgs`（消息指名第几个参数与角色）；
- `dofs`：必须是 `Array`（非数组 → `badArgs`）；空 → `badArgs`；每项须为有限整数（`1..=ndf`）——非数/字符串/`null`/小数/越界 → `badArgs`（消息含 `1-based`、`1..=ndf`）；`NaN` / `±Infinity` → `nonFinite`（与 `fix` / `nodalLoad` 的 `single_dof` 约定一致）；重复 dof 由 Rust 校验（`badArgs`）；JS 层转成 0-based 后调用 `Session::equal_dof`；
- `type`：必须是字符串 `"bar"` / `"beam"`（非字符串 → `badArgs`；其它字符串 → `badArgs`「unknown type … (expected "bar" or "beam")」）；
- 错误统一 `FeaError`（`name = "FeaError"`、`code = badArgs | nonFinite | unimplemented | …`）。

## 7. 测试与数字（实测）

- Rust `m7_constraints.rs` **24 tests**（+`feajs-core` 单测 **+1** `constraint_storage_helpers_and_dof_sets`）+ JS `m7_constraints.test.ts` **14 tests** + 示例 **35/35 checks**；
- equalDOF 1D（k = 500，P = 30）：`u2 = u3 = 0.06`（无约束 `0.12`）；`N1 = 30`、`N2 = 0`；`R = [−30, +30, −30]`，`ΣR = −30`；主固定：`u2 = 0`、`u3 = 0.06`、`R = [0, −30, 0]`；链 `u2 = u3 = u4 = 0.06` 与菱形逐位一致；
- equalDOF 2D（H=10，EA=8000，EI=200000，P=12）：全 dof `[0,1,2]` → `ux2 = ux3 = 4PH³/(39EI) = 0.006153846153846154`、`rz2 = rz3 = −0.00023076923076923076`；部分 dof `[0]` → `ux = 7PH³/(48EI) = 0.00875`、`rz2 = −0.00075`、`rz3 = +0.000375`；无约束 `ux3 = 0.16`、`rz3 = −0.012`、`ux2 = 0.05`、`rz2 = −0.009`；
- equalDOF 3D 双柱轴向并联：`uz2 = uz4 = −VH/(2EA) = −0.01`；`R1z = R3z = +5`、`R2z = −5`、`R4z = +5`，`ΣRz = +10`；
- rigidLink bar 2D（两柱并联，P=27）：`ux = 0.005`、`rz2 = −0.00075`、`rz3 = +0.0015`（转动独立）；从节点加载 `(15, −6)`：`ux = 0.025`、`uy = −0.0075`、`rz2 = −0.00375`、`rz3 = 0`，`R3 = (−15, +6, 0)`、`R2 = (+15, −6, 0)`、`R1 = (−15, +6, 0)`，`ΣFx = −15`、`ΣFy = +6`、对原点 `ΣMz = +180`；
- rigidLink bar 3D：从节点平动 = 主节点（与无约束同模型同荷载逐分量 ≤1e-11）、从节点固定转动 = 0、主节点 `rx/ry ≠ 0`、`rz = 0`（无扭转）；`ΣF = −P`、对原点 `ΣM = −(32, −4, −14.5)`；
- rigidLink beam 2D 偏心（`Δ=(2,1)`，F=(10,0)）：`ux2 = 0.0191666667`、`rz2 = −0.003`、`ux3 = 0.0221666667`、`uy3 = −0.006`、`rz3 = −0.003`（杠杆项 `> 1e-3`）；`R3x = −10`、对原点 `ΣMz = +110`；
- rigidLink beam 3D（`Δ=(1.2,−0.8,0.6)`，6 分量荷载）：`u3 = u2 + θ2 × Δ`、`θ3 = θ2`（≤1e-10 / 1e-12）；主节点位移 == 无约束模型施加 `(F, M + Δ×F)`（≤1e-11）；`ΣF = −F`、对原点 `ΣM` 平衡；
- beam 链 `2→3→4` == 单条 `2→4`（累积偏移）逐分量 ≤1e-11；
- P-Delta：`ux = 3.0/8.2 = 0.365853659`（无 P-Δ 对照 `3/9`），约束模型与无约束孪生逐分量一致（≤1e-12）；
- 多步 `LoadControl` 0.25×4 + 7 种算法（Linear / Newton / Modified / NewtonLineSearch / Broyden / BFGS / KrylovNewton）与 `MinUnbalDispNorm` 全部 `u = 0.015·k`、`u2 == u3` 逐位；每步 `N2 = 0`；
- 校验错误：全部 `badArgs`（节点不存在 / 自约束 / 空 / 越界 / 重复 / 冲突（equal+equal、equal+bar、bar+beam、隔板双向）/ beam ndf=2 等）且失败不改状态（计数、stamp）；JS 1-based 消息 `1..=3`；`NaN`/`±Inf` → `nonFinite`；
- 不支持路径：transient 5 积分器 × `run(0)`/`run(1)` → `unimplemented`（消息含 `rigidDiaphragm`/`equalDOF`/`rigidLink`）；`eigen` / `modalDamping` / `responseSpectrum` / `DisplacementControl` / `ArcLength` → `unimplemented`；隔板 + equalDOF 混用模型正常求解且隔板运动学保持（`rz4 = rz3`、`ux4 = ux3 − Δy·rz3`、`uy4 = uy3 + Δx·rz3`）；
- 快照：JSON 往返逐字节；二进制往返逐字节；2 步中途快照 → 恢复续 3 步 == 连续 5 步（JSON / 二进制均逐位，`toJSON()` 逐字节相等）；旧快照（删去两字段）空约束兼容；畸形 28 项 JSON 变异 + 5 类二进制变异全部 `badArgs`。

## 8. 限制 / 偏差

- **仅静力**：约束存在时 `DisplacementControl` / `ArcLength` / 全部时程积分器 / `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`（与 `rigidDiaphragm` 同集合；未扩展支持范围）。
- **小转动刚体运动学**：`rigidLink("beam")` 采用线性化 `u_s = u_m + θ_m × Δx`（与隔板一致）；大转动/有限变形不适用；`bar` 无杠杆项（只平动相等）。
- **ndf 要求**：`beam` 仅 `(ndm, ndf) = (2,3)` / `(3,6)`（与隔板公式同一覆盖）；其它组合（含 `ndf=2`、`(3,3)`、`(2,4)`、`(2,6)`、`ndf=4/5`）→ `badArgs`；`bar` 对任意合法 `(ndm, ndf)` 生效（平动 `0..min(ndm, ndf)`）。
- **冲突语义**：同一 `(从节点, dof)` 只允许一条约束（创建期 `badArgs`）；从 dof 已固定 → 求解期 `badArgs`；主 dof 固定 → 从 dof 约束为 0。（既不是「约束优先」也不是「固定优先」，而是显式冲突报错，与隔板对固定从节点的处理一致。）
- **节点不存在的错误码**：新约束用 `badArgs`（与隔板既有 `NotFound` 不同，见 §2.3；既有隔板行为未改）。
- **快照字段**：`equalDofs` / `rigidLinks` 追加在 `diaphragms` 之后（`version = 1` 内向后兼容；旧快照缺字段 → 空列表）；恢复顺序 `diaphragms → equalDofs → rigidLinks`（冲突时报错落在后加入的条目上）。
- **不支持的快照对象**：`uniformExcitation` 仍 `unimplemented`；`imposedMotion` 未实现（`docs/specs/M6-5-save-restore.md` 支持矩阵：equalDOF / rigidLink 支持、`imposedMotion` 仍不支持）。
- **规模**：主从变换为稀疏行 + COO 投影（`O(nnz(T)·nnz(K)…)` 与隔板同复杂度），适用于小-中模型。
- **对拍**：约束语义为本库自写解析/刚体运动学推导 + clean-room 闭式对照（未做 OpenSees 黑盒对拍；与隔板 M4-03 的既有 golden 不受影响）。

## 9. clean-room 说明

- 公式依据：小转动刚体运动学（`u = u_m + θ × r`）、Euler–Bernoulli 梁柱刚度（与 `docs/specs/M2-01-elastic-beam-2d.md` 同源）与既有的隔板主从变换公式；`equalDOF` / `rigidLink` 的语义仅取 OpenSees 公开文档的行为描述；
- 代码为独立实现：复用本库 `diaphragm.rs::ConstraintTransform` / `resolve` / `project_*` / `expand_vector`，未引入上游源码、文件名或函数名；无新依赖。

## 10. 独立审查与修订（2026-12-22）

- 独立 codex 审查（基线 `31bc3be`，`PRE/POST 31bc3be dirty=0`）：**不通过 0 Blocker / 1 Major / 3 Minor / 1 Nit**；报告 `docs/reviews/codex-independent-review-M7-09-2026-12-22.md`。
- **Major（wasm32 截断）**：`StateValue::to_usize` 原为 `i as usize`，wasm32 上 `2^32 → 0` 会伪装成合法 0-based dof，畸形快照 `equalDofs[].dofs=[4294967296]` 被静默接受并变异为 `[0]`。修订：`usize::try_from(i)`，溢出返回 `badArgs`（`snapshot: … out of usize range`）；JS 回归覆盖 `2^32 / 2^33 / 2^32+1`（`tests/js/m7_constraints.test.ts`）。
- **Minor 1（公开 `Domain` 字段绕过校验）**：`build_transform` 增加防御性校验（`equalDOF` 空 dofs / 自约束、`rigidLink` 自约束、`beam` 维度与坐标长度、`bar` 坐标长度）→ `badArgs` 而非 panic/静默忽略；Rust 回归 `direct_domain_injection_is_rejected_as_bad_args_not_panic`。
- **Minor 2（`DisplacementControl.run(0)` 语义）**：`Session::run_displacement_control_into` 入口对 `domain.has_constraints()` 前置拒绝 → `run(0)` 与 `run(1)` 一致 `unimplemented`；Rust 回归 `displacement_control_run0_with_constraints_is_unimplemented`（含无约束对照）。
- **Minor 3（文档状态）**：回填 `31bc3be`、审查结论与修订记录；`README.md` 头行旧计数/backlog 统一为当前状态（Rust 527 / 38·285 / examples 36 / wasm raw 1,350,109 B / gzip 464,128 B）。
- **Nit（`NaN`/`±Infinity` 错误码）**：维持 `nonFinite`（与既有 `fix`/`nodalLoad` 的 `single_dof` 约定一致）；本 spec 与 guide 已写明。
- 修订后复验（父代理实测）：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **527 passed / 0 failed / 2 ignored**（`m7_constraints.rs` 26 tests）· `pnpm test` **38 files / 285 tests** · examples **36/36**（`constraints_equal_dof_rigid_link.js` 35/35）· wasm raw **1,350,109 B** / gzip-9 **464,128 B**（预算 1,572,864 / 512,000 B；gzip 余量 47,872 B ≈9.4%）· E2E **11 passed** · `pnpm docs:build` ✓ · `site/` 无内部词。
