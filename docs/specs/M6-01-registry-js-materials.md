# M6-01 · 实例级 Registry + 内置材料经 registry 注册 + JS class 单轴材料注册

> 状态：已实现 + 独立审查修订（M6-01 提交 `2e9c061`；M6-01+02+03 整体独立审查结论
> 「0 Blocker / 4 Major / 5 Minor / 3 Nit，修订 4 Major 后可通过」→ 修订已落地；本切片核心
> Registry / JS class 语义未变，仅 `js_material::copy_own_props` 追加跳过保留键 `__h`/`__proto__`，
> 并同步文档与测试）。
> 范围：`feajs-core::registry` · `feajs-materials::builtin_registry()` · `feajs-api::Session.registry` ·
> `feajs-wasm` 内置材料规格改走 registry · `fea.registerUniaxialMaterial`（JS class 单轴材料）·
> 测试 / 示例 / 文档双轨。

## 1. 目标与非目标

**目标**

1. 在 `feajs-core` 新增实例级 `Registry`（参数表 `Params` + 单轴/ND 材料工厂 + 注册/创建 API），
   内置材料与外部材料（M6-01 为 JS class；M6-02 为原生/WASM 插件）走同一条创建路径。
2. `feajs-materials` 提供 `builtin_registry()`，把全部内置单轴材料（`Elastic` · `ElasticPP` ·
   `Steel01` · `Steel02` · `Concrete01` · `Concrete02`）与内置连续体材料（`ElasticIsotropic`）
   登记为统一工厂（参数键 = 现有 JS 选项名；错误码/校验语义不变）。
3. `feajs-api::Session` 持有一份实例级 `Registry`（`new` 默认装入内置材料；`with_registry` /
   `registry()` / `registry_mut()` / `make_uniaxial()` / `make_nd()`）；现有 `add_*` 签名不变。
4. `feajs-wasm` 的内置材料规格（`MatSpec` / `NDMaterialSpec`）不再直接调用各材料构造函数，
   而是解析 JS 选项 → `Params` → 内置注册表创建；JS 侧白名单/错误行为保持不变。
5. 新增 `fea.registerUniaxialMaterial(name, proto)`：注册 JS class 单轴材料（必需
   `setTrialStrain` / `stress` / `tangent` / `commit` / `revert`，可选 `getStrain` /
   `initialTangent` / `revertToStart` / `clone`），并允许材料规格 `{ kind: "<注册名>", ...参数 }`
   用于 `Truss` 与 `FiberSection`（`RectPatch` / `CircPatch` / `StraightLayer`）→ `DispBeamColumn2D`
   等所有接受单轴材料的位置。

**非目标（本切片不做）**

- 元素/截面注册表（`Registry` 预留说明，M6 第二批）。
- 原生动态库（C ABI）与 WASM 插件加载、`feajs-plugin-abi` / `feajs-plugin-sdk`（M6-02）。
- JS class 连续体材料（`NDMaterial`）注册。
- 注册表持久化/热重载/注销（`model.saveBinary` 属 M6.5）。
- 完整 `docs/plugins.md`（M6-02）。

## 2. `feajs-core::registry`

新模块 `crates/feajs-core/src/registry.rs`（`feajs_core` 根重导出）：

```rust
pub type Params = BTreeMap<String, f64>;
pub type UniaxialFactory =
    Arc<dyn Fn(&Params) -> Result<Box<dyn UniaxialMaterial>, FeaError> + Send + Sync>;
pub type NDFactory =
    Arc<dyn Fn(&Params) -> Result<Box<dyn NDMaterial>, FeaError> + Send + Sync>;

pub struct Registry { /* uniaxial, nd: BTreeMap<String, Factory> */ }

impl Registry {
    pub fn new() -> Self;                                   // 空表
    pub fn register_uniaxial(&mut self, name: &str, f: UniaxialFactory) -> Result<(), FeaError>;
    pub fn register_nd(&mut self, name: &str, f: NDFactory) -> Result<(), FeaError>;
    pub fn create_uniaxial(&self, name: &str, params: &Params) -> Result<Box<dyn UniaxialMaterial>, FeaError>;
    pub fn create_nd(&self, name: &str, params: &Params) -> Result<Box<dyn NDMaterial>, FeaError>;
    pub fn contains_uniaxial(&self, name: &str) -> bool;
    pub fn contains_nd(&self, name: &str) -> bool;
    pub fn uniaxial_names(&self) -> Vec<String>;            // BTreeMap 键序 = 字典序
    pub fn nd_names(&self) -> Vec<String>;
}
```

- `Params` 用 `BTreeMap` 保证遍历/错误信息顺序确定；辅助函数
  `feajs_core::params_from_pairs(&[("E", 3000.0)])`，也支持 `FromIterator` / `collect()`。
- `Registry` 是 `Clone`（工厂 `Arc` 共享）且 `Send + Sync`（静态断言在 core 单测）。
- **错误语义**：
  - `register_*`：名称去空白后为空 → `badArgs`；同名已注册 → `badArgs`（不允许覆盖/重复）。
  - `create_*`：未知名称 → `badArgs`，消息含 `unknown material`（ND 为 `unknown NDMaterial`）
    与已注册名单（`registered: ...`，空表为 `(none)`）。
  - 工厂返回的错误**原样透传**（不包装、不改 code）。
- **为什么 `builtin_registry` 放在 `feajs-materials`**：`feajs-materials` 依赖 `feajs-core`
  （材料 trait/错误类型），若在 core 写 `Registry::builtin()` 会形成依赖环。core 只提供空表与
  注册/创建机制；`feajs_materials::builtin_registry() -> feajs_core::Registry` 在 materials crate
  内登记全部内置材料。`feajs-api` 与 `feajs-wasm` 都依赖两者，统一经它取得内置注册表。
- **预留扩展点**：元素/截面注册表字段不在本切片引入（M6 第二批）。

### 2.1 内置工厂清单

参数键 = 现有 JS 选项名；缺参数 → `badArgs`，NaN/Inf → `nonFinite`，越界 → `badArgs`，
校验/错误消息完全沿用各材料构造函数（工厂只做取参与可选默认值，再调用 `new`）：

| 名称 | 必需参数 | 可选参数（默认） | 构造 |
|---|---|---|---|
| `Elastic` | `E` | — | `Elastic::new(E)` |
| `ElasticPP` | `E`, `epsyP`, `epsyN` | `eps0`（`0`） | `ElasticPP::new(E, epsyP, epsyN, eps0)`（`epsyN > 0` 取相反数） |
| `Steel01` | `Fy`, `E`, `b` | — | `Steel01::new(Fy, E, b)` |
| `Steel02` | `Fy`, `E`, `b` | `R0`（`15`）, `cR1`（`0.925`）, `cR2`（`0.15`） | `Steel02::new(Fy, E, b, R0, cR1, cR2)` |
| `Concrete01` | `fpc`, `epsc0`, `fpcu`, `epsU` | — | `Concrete01::new(fpc, epsc0, fpcu, epsU)` |
| `Concrete02` | `fpc`, `epsc0`, `fpcu`, `epsU` | `lambda`（`0.1`）, `ft`（`0.1·\|fpc\|`）, `Ets`（`0.1·\|fpc\|/\|epsc0\|`） | `Concrete02::new(fpc, epsc0, fpcu, epsU, lambda, ft, Ets)` |
| `ElasticIsotropic`（ND） | `E`, `nu` | — | `ElasticIsotropic::new(E, nu)` |

## 3. `feajs-api::Session` 集成

`Session` 新增 `pub registry: Registry` 字段：

- `Session::new(ndm, ndf)` → `feajs_materials::builtin_registry()`（默认内置材料齐全）。
- `Session::with_registry(ndm, ndf, registry)` → 使用调用方给定注册表（测试/插件：可先注册自定义
  工厂再交给会话）。
- `registry() -> &Registry` / `registry_mut() -> &mut Registry`。
- `make_uniaxial(name, &Params) -> Result<Box<dyn UniaxialMaterial>, FeaError>` /
  `make_nd(name, &Params) -> Result<Box<dyn NDMaterial>, FeaError>`（查 `self.registry`，错误语义同
  `Registry::create_*`）。
- 既有 `add_truss` / `add_truss_with_mass` / `add_disp_beam2d*` 等签名全部不变（仍接受
  `Box<dyn UniaxialMaterial>` / `Box<dyn NDMaterial>`）。

## 4. `feajs-wasm` 内置材料规格改经 registry

- `MatSpec` 从「六个具体变体」改为：
  - `Builtin { kind: String, params: Params }`：`from_js` 保留原有 `get_f64` / `opt_f64` 读键逻辑
    （`E` / `Fy` / `b` / `fpc` / `epsc0` / `fpcu` / `epsU` / `epsyP` / `epsyN` / `eps0` / `lambda` /
    `ft` / `Ets` / `R0` / `cR1` / `cR2`）与缺失/类型错误消息（`bad_args`），可选参数仅在用户给出时
    写入 `Params`（缺省由内置工厂计算，与既有行为逐位一致）；随后经线程局部缓存的
    `builtin_registry()` 构造一次以保持既有错误时机/错误码（`new Truss(...)` / `addElement` 时即校验）。
    `build()` 同样经内置注册表创建。
  - `Custom { name: String, spec: JsValue }`：`kind` 非内置且已在 JS 注册表登记者；保存整个规格
    对象，`build()` 实例化 `JsUniaxialMaterial`。
  - 未知 `kind` → 保持既有 `badArgs` 消息 `material: unsupported kind "..." (expected Elastic / ...)`。
- `NDMaterialSpec::from_js` / `build`：保留原有「必须是真实 wasm `ElasticIsotropic` 实例」与
  `kind` 校验，材料创建改经 `builtin_registry().create_nd("ElasticIsotropic", {E, nu})`。
- 内置注册表缓存：`feajs-wasm::js_material::with_builtin_registry(|r| ...)`（`thread_local! Registry`，
  wasm 单线程；避免每次构造材料重复建表）。

## 5. JS class 单轴材料注册 API

### 5.1 导出与 facade

- wasm 导出：`#[wasm_bindgen(js_name = "registerUniaxialMaterial")] pub fn
  register_uniaxial_material(name: &str, proto: JsValue) -> Result<(), JsValue>`（实现在
  `crates/feajs-wasm/src/js_material.rs`，`feajs-wasm` 根重导出）。
- `packages/fea.js/scripts/build.mjs`：两入口（`dist/index.js` node / `dist/fea.js` web）re-export
  `registerUniaxialMaterial`；`dist/index.d.ts` 增 `registerUniaxialMaterial(name: string,
  proto: Record<string, any>): void` 及协议 JSDoc；新增
  `CustomUniaxialMaterial` / `UniaxialMaterialSpec` 类型用于 `Truss` / `RectPatch` /
  `StraightLayer` / `CircPatch` 的 `material` 字段。

```js
import { registerUniaxialMaterial, Model, Truss } from "fea.js";

registerUniaxialMaterial("MyDamper", {
  setTrialStrain(strain, rate) { /* this.stressValue = ... */ },
  stress() { return this.stressValue; },
  tangent() { return this.E; },
  commit() { /* ... */ },
  revert() { /* ... */ },
  // 可选：getStrain() / initialTangent() / revertToStart() / clone()
});

new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper", E: 1000, Fy: 10 } });
```

### 5.2 注册校验

- `name` 必须非空（`trim()` 后非空）；不得与内置材料名（单轴或 ND）或已注册 JS 名冲突 → `badArgs`。
- `proto` 必须是非 `null`、非数组的对象 → 否则 `badArgs`。
- 必需方法（必须为函数）：`setTrialStrain` · `stress` · `tangent` · `commit` · `revert`；
  缺失（或非函数）→ `badArgs`，消息列出缺失方法名（`prototype is missing required method(s): ...`）。
- 可选方法：`getStrain` · `initialTangent` · `revertToStart` · `clone`。

### 5.3 实例化与参数拷贝

- 材料规格 `{ kind: "<名>", ... }` 在 `MatSpec::from_js` 命中 JS 注册表 → `MatSpec::Custom`。
- `build()` 以 `Object.create(proto)` 创建实例，再遍历规格对象的自有可枚举键（`Object.keys`），
  跳过 `kind`，逐个 `Reflect::get` / `Reflect::set` 浅拷贝到实例（数值、字符串、数组、对象均按
  引用/值浅拷贝；数组共享引用 → 需要独立副本请在 `clone()` 内深拷贝）。
- 方法以 `this = 实例` 调用；**状态必须存于实例自有属性**（写 `this.x` 会遮蔽原型默认值；
  不要把可变状态放到共享的 `proto` 上）。

### 5.4 `UniaxialMaterial` 方法映射

| Rust trait | JS 调用 | 说明 |
|---|---|---|
| `type_name()` | — | 固定返回 `"JsUniaxialMaterial"` |
| `set_trial_strain(strain, rate)` | `obj.setTrialStrain(strain, rate)` | 宿主先校验 strain/rate 有限（否则 `nonFinite`）；JS 抛异常 → `FeaError("other")`，消息含材料名与方法名 |
| `strain()` | 有 `getStrain` 调之；否则返回宿主记录的最近 trial 应变 | `getStrain` 抛异常/非数值时回退宿主记录 |
| `stress()` | `obj.stress()` | 不可失败的 trait 方法：抛异常/非数值返回 `NaN`（下游求解以 `nonFinite`/不收敛报错） |
| `tangent()` | `obj.tangent()` | 同上 |
| `initial_tangent()` | 有 `initialTangent` 调之；否则 `tangent()` | |
| `commit_state()` | `obj.commit()` | 宿主把 trial 应变写入 committed；抛异常 → `FeaError("other")` |
| `revert_to_last_commit()` | `obj.revert()` | 宿主恢复 committed 应变；抛异常 → `FeaError("other")` |
| `revert_to_start()` | 有 `revertToStart` 调之（异常传播）；无则不动 JS 状态 | 宿主清零 trial/committed 记录应变 |
| `clone_box()` | 有 `clone` 调用之；否则浅拷贝实例 | `clone()` 返回值须为非 null/非数组对象且带全部必需方法；抛异常或非法值退化为 `Object.create` + 复制实例自有可枚举属性（不 panic） |

### 5.5 Send 安全实现（id 句柄 + thread_local 对象表）

`UniaxialMaterial: Send`，而 `JsValue` 非 `Send`。适配器放在 `feajs-wasm`（core 不依赖 js-sys）：

```rust
thread_local! {
    static PROTOS: RefCell<HashMap<String, JsValue>>;       // 名称 → 原型
    static OBJECTS: RefCell<HashMap<u32, JsValue>>;         // id → 实例对象
    static NEXT_ID: Cell<u32>;                              // 1-based，回绕跳过 0
}

pub struct JsUniaxialMaterial { name: String, id: u32, trial_strain: f64, commit_strain: f64 }
```

- 结构体只含 `String`/`u32`/`f64`（天然 `Send`）；JS 对象仅在调用时按 `id` 从 thread_local 表取引用，
  调用期间不持有 `RefCell` 借用（异常/重入安全）。
- `Drop` 从对象表移除句柄；`clone_box` 为克隆对象分配新 id（实例独立）。
- wasm 单线程；若未来多线程运行需改为按线程隔离的注册表（文档限制）。

## 6. 测试清单

**Rust**

- `feajs-core` `registry::tests`（5）：`new` 空表 + `Send+Sync` 静态断言；注册/创建/名单字典序；
  重名/空名/未知名 `badArgs`（消息含 `unknown material` 与已注册名单）；工厂错误原样透传
  （缺失参数/NaN/越界）；`Params` 构造（`params_from_pairs` / `FromIterator`）。
- `feajs-materials` `registry::tests`（5）：内置清单（6 单轴 + 1 ND）；逐个工厂有效参数创建 +
  `type_name()` / 基本应力；可选参数默认值与显式等价（`Steel02` / `Concrete02` / `ElasticPP`）；
  缺参数/NaN/Inf/越界错误码与构造函数一致；两次创建状态独立。
- `feajs-api` `tests/m6_01_registry.rs`（3）：`Session::new` 内置注册表 + `make_uniaxial`/`make_nd`
  + 错误码 + 建杆求解；`Session::with_registry` 自定义工厂（半刚度材料，位移加倍）；
  `registry_mut` 运行时注册 + 重复注册 `badArgs`。

**JS（`tests/js/m6_js_material.test.ts`，6 tests）**

1. `MyDamper`（弹性-理想塑性，含 `getStrain`/`initialTangent`/`revertToStart`/`clone`）用于 `Truss`：
   位移控制循环 5 步（弹性 → 恰屈服 → 屈服 → 卸载 → 反向屈服），`ux` 与 `axialForce()` 对照
   解析 EPP（`E=1000, Fy=10, A=1, L=1`：`N = 5, 10, 10, −5, −10`）。
2. 注册/规格错误：空名、空白名、重名、覆盖内置（`Elastic` / `ElasticIsotropic`）、`null`/数组/数字
   proto、缺 `revert`、缺多个必需方法（消息列出方法名）、未知 `kind`（`Truss` 与
   `FiberSection`→`ZeroLengthSection`）→ 全部 `FeaError("badArgs")`。
3. JS 方法抛异常：`setTrialStrain` 抛错 → `FeaError("other")`（消息含材料名与 `boom-trial`）；
   `commit` 抛错 → `FeaError("other")`（含 `boom-commit`）；均不 panic。
4. `FiberSection`（`RectPatch ny=4`，`MyDamper`）+ `DispBeamColumn2D`（`Lobatto 5`）悬臂梁侧向
   pushover 10 步（tip `uy` → 0.5）：全部有限、`uy` 单调、进入屈服、两次独立求解逐位可复现。
5. `clone` 独立性：`RectPatch(ny=4)`（一次 build + 每纤维 `clone_box`）与 4 个 `StraightLayer`
   （各自 build 独立对象）的等价截面逐位一致（tip/反力/单元力）。
6. 仅必需 5 方法的最小原型（无 `clone`/`getStrain`）：`Truss` 精确求解；`FiberSection` 走浅拷贝
   兜底克隆，悬臂梁结果有限且到位。

**既有回归**

- `pnpm test`：26 files / 162 tests 全过（原 25 files / 156 + 新 1 file / 6）。
- `node examples/*.js`：26/26（原 25 + 新 `examples/js_material_damper.js`）。
- `cargo test --workspace`：296 passed / 0 failed（原 283 + 新 13）。
- `cargo fmt --all -- --check`、`cargo clippy --workspace --all-targets -- -D warnings`：0 告警。

## 7. 示例

`examples/js_material_damper.js`（Node 可跑）：注册 `MyDamper`；(1) 单杆 `Truss` 循环 5 步对照解析
EPP（`N(calc)` 与 `N(exact)` 每步一致）；(2) 纤维悬臂梁 `DispBeamColumn2D`（`RectPatch ny=4`）
pushover 10 步（tip `uy = 0.5`；全部有限）。示例已登记到 `examples/README.md`、
`docs/guide/examples.md`、`site/guide/examples.md`。

## 8. 已知限制

- **性能**：每次材料调用跨越 wasm↔JS 边界（约 µs 级），比 Rust 内置材料慢；教学/原型适用，
  性能敏感模型请用内置材料或 M6-02 的原生/WASM 插件。`MatSpec::Custom` 每次 `build()` 创建新实例。
- **非安全边界**：JS 层可传入任意对象/Proxy；`registerUniaxialMaterial` 的校验防止误用，但不提供
  沙箱。`proto` 方法若修改全局状态/阻塞，宿主无法阻止。
- **错误映射粒度**：`setTrialStrain` / `commit` / `revert` / `revertToStart` 的 JS 异常映射为
  `FeaError("other")`（trait 中 `stress` / `tangent` / `strain` 不可失败，异常按 `NaN`/宿主记录
  兜底）；`clone()` 异常/非法返回值按浅拷贝兜底（不 panic）。
- **`type_name()`** 固定为 `"JsUniaxialMaterial"`，不保留 JS 注册名（错误消息保留名称）。
- **仅单轴材料**：JS class 连续体材料（ND）未支持（M6-02 之后考虑）。
- **注册表全局性**：JS 注册表为 wasm 线程局部、进程内全模型共享（不可按 `Session` 隔离/注销）；
  Rust 侧 `Session.registry` 是实例级。
- **M6-02 待办**：`feajs-plugin-abi`（C ABI）+ 原生 dylib 加载 + `feajs-plugin-sdk` + WASM 插件 +
  `docs/plugins.md`；元素/截面注册表。

## 9. 验证数字（实测）

| 项 | 结果 |
|---|---|
| `cargo test --workspace` | **296 passed / 0 failed**（原 283 + 新 13） |
| `cargo fmt --all -- --check` | ✓ |
| `cargo clippy --workspace --all-targets -- -D warnings` | ✓ 0 告警 |
| `pnpm test`（vitest） | **26 files / 162 tests passed**（新 `tests/js/m6_js_material.test.ts`） |
| `node examples/*.js` | **26/26**（新 `js_material_damper.js`） |
| `pnpm --filter fea.js build:release` | ✓（dist 恢复 release） |
| wasm 体积（raw / Node zlib gzip-9） | **1,032,464 B**（1008.3 KiB，≤ 1,572,864）· gzip **364,232 B**（355.7 KiB，≤ 512,000） |
| `pnpm --filter feajs-web check:budget` | ✓（wasm-web / wasm-node 同值） |
| `pnpm docs:build` | ✓ |
| `site/` 内部词 grep | 空（无 `codex` / `审查` / `M[0-9]-`） |
