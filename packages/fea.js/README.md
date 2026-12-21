# fea.js (npm package)

Structural analysis in the browser — a finite element library (Rust → WASM).

## 入口与导出

- **Node**：`import { Model, ... } from "fea.js"` → 条件导出 `node` 指向 `dist/index.js`（`wasm-node`）；`init()` 为异步 no-op，便于同构脚本统一 `await init()`。
- **浏览器 / 打包器**：条件导出 `default` 指向 `dist/fea.js`（`wasm-web`）；**命名导出** `init`：

  ```js
  import { init, Model, Elastic, Truss } from "fea.js";
  await init();   // 加载 wasm 并登记 facade 类（Node 入口无需等待）
  ```

- **类型**：`dist/index.d.ts` 覆盖 45 个 wasm 导出类（含 M7 的 `ArcLength` / `MinUnbalDispNorm`、`BoucWen` / `Concrete04`）+ 7 个 facade JS 规格类（`RectPatch`/`StraightLayer`/`CircPatch`/`FiberSection`/`ZeroLengthSection`/`DispBeamColumn2D`/`ForceBeamColumn2D`）+ `init` / `version` + 插件 API（`registerUniaxialMaterial` / `loadWasmPlugin` / `PluginElement`）。
- **插件**：`loadWasmPlugin(source, opts)` 运行时加载 WASM 插件（uniaxial 单轴材料 / element 自定义单元，ABI v1）；按 `kind + name + source` 缓存 Promise，重复调用幂等返回同一 `info`（同进程同名首次注册为准）；详见仓库 `docs/plugins.md`。
- **save / restore（M6.5）**：`m.toJSON()` → 可读 JSON 字符串；`Model.fromJSON(json)`（字符串或对象）；`m.saveBinary()` → `Uint8Array`；`Model.loadBinary(bytes)`（`Uint8Array` / `ArrayBuffer` / 任意 `ArrayBufferView`，含 `DataView` 与非零 `byteOffset` 的 `subarray`/TypedArray，尊重 `byteOffset`/`byteLength`；`number[]`/字符串/`null` → `FeaError("badArgs")`）；`m.node(tag)` / `m.element(tag)` 取回恢复后的句柄。状态完整（committed + trial：节点全字段、8 内置单轴材料（含 `BoucWen` / `Concrete04`）、`FiberSection2D`/`ElasticMembranePlateSection`、12 内置单元、`PlainPattern` 系列/荷载/冻结、隔板、Rayleigh 缓存、TRBDF2 历史、`ArcLength` 方向状态 `arcLengthPrevDu`（旧快照缺省按 `null`））。二进制帧 = `FEAJSNAP` + 版本 1 + 48 B 头 + 逐对象 `(type_name, tag, payload)` + FNV-1a-32 校验（LE）；未知类型/损坏数据抛 `FeaError`。**未知 JSON 字段严格拒绝**（顶层与所有已知对象层级，`badArgs` 含路径与键名）；恢复时校验全部 state 数组长度、积分点/截面数组与积分规则、`rayleighK0/Kc` 索引、TRBDF2 历史、`arcLengthPrevDu` 长度（= 自由 dof 数）与有限性、节点/pattern 数组长度，以及后续积分点/GP 截面与材料参数和原型一致（state 可不同），失败均在 `fromJSON`/`loadBinary` 阶段抛出。**不支持**（`unimplemented`）：`recorder`/`envelopeRecorder`/`uniformExcitation` 非空、插件/JS class 自定义对象、跨版本；求解配置不保存（恢复后重新 `analysis(...)`；`MinUnbalDispNorm` 自适应步长状态不保存）。详见 `docs/specs/M6-5-save-restore.md`。
- **静力积分器（M7）**：`new ArcLength({ step })` — 位移范数柱面弧长 `‖Δu‖₂ = Δs`（预测-校正 + 约束二次方程求根，越过软化/极限点；含非零初始荷载 `R0 = P(t0) − f_int(u0)` 预测；算法须用 `NewtonRaphson` / `ModifiedNewton`，**未指定 `algorithm` 时默认 `NewtonRaphson({ tol: 1e-10, maxIter: 30 })`**；显式 `Linear` / `dP/dt=0` / `rigidDiaphragm` 明确报错；`run(0)` 仍校验参数与组合）；`new MinUnbalDispNorm({ dlambda1, Jd?, minLambda?, maxLambda? })` — 自适应荷载步 `Δλ_next = sign·clamp(|Δλ|·Jd/max(k,1))`（首步固定 `dlambda1` 不裁剪，`minLambda`/`maxLambda` 仅约束后续步；算法须 `NewtonRaphson`/`ModifiedNewton`，未指定时默认 `NewtonRaphson`，显式 `Linear` → `badArgs`（避免非线性模型静默不平衡）；支持 `rigidDiaphragm`）。`r.time` 为实际荷载因子（可升后降）；失败回滚。**`r.norms` 语义按积分器/算法不同**：`ArcLength` 与 `DisplacementControl` = 最终残差 `‖R_free‖₂`（`NormUnbalance`）；`LoadControl` / `MinUnbalDispNorm` + `NewtonRaphson`/`ModifiedNewton` = 最终位移增量 `‖Δu‖₂`（`NormDispIncr`，注意是增量判据而非残差，宽松 `tol` 可能假收敛）；`Linear` 一次求解 = 自由 dof 总位移范数 `‖u_free‖₂`。
- **特征值 / 模态（M7）**：`m.eigen(numModes?)`（默认 1，或 `{ numModes }`）→ `{ numModes, eigenvalues, frequencies, periods, modeShapes: Float64Array[] }`；自由 dof 上 `K φ = λ M φ`（当前切线刚度 `K` + 节点/单元质量 `M`），自写 Cholesky + 循环 Jacobi（无新依赖；Jacobi 未收敛显式报 `convergence`），振型 M-归一 `φᵀMφ=1`、固定 dof 为 0；**真正只读**（在模型克隆上装配切线 → 调用前后 `toJSON()` 逐位一致，含冷启动 Truss `length/dir` 与材料 trial 状态）；`K` 非正定 / 奇异 / 无自由 dof / `M` 全零或正特征值不足 / 隔板 → 明确 `FeaError`。详见仓库 `docs/specs/M7-01-integrators.md` / `M7-02-eigen-modal.md`。
- **单轴材料（M7-03 新增）**：`new BoucWen({ alpha, ko, n, gamma, beta, Ao, deltaA, deltaNu, deltaEta })`（9 个必填；Bouc–Wen–Baber–Noori 光滑滞回 + 退化；`alpha∈[0,1)`、`ko/n/Ao>0`、`delta*≥0`；初始切线 `α·ko+(1−α)·ko·Ao`；每步 Newton 固定初值 `z=0.01`，未收敛/奇异/非有限返回 `FeaError("convergence"|"nonFinite")` 并回滚 trial）；`new Concrete04({ fpc, epsc0, epscu, Ec0, ft?, etu?, beta? })`（Popovics 受压 + Karsan–Jirsa 卸载/再加载（`E_un=min(σ_min/(ε_min−ε_p), Ec0)`，峰前截断重算有效 `ε_p`）+ 指数受拉软化；默认 `ft=0, etu=0, beta=0.1`；仅给 `ft` 未给 `etu` 时按 OpenSees 忽略受拉；压缩参数须为负值；`|Δε|<f64::EPSILON` 视为零增量）。两者均可用于 `Truss` / `FiberSection` 任意 `material`，并支持 `toJSON()`/`saveBinary()` 快照（保存 committed+trial 完整状态）。
- 构建：`pnpm --filter fea.js build:release`（或根目录 `pnpm build:js` 为 dev 构建）；浏览器模拟器示例见 `apps/web`。

M0：包骨架；M1 起接入 `feajs-wasm` 的 wasm 产物与 TS facade；M5 补 `init` 同构导出并修复浏览器入口重名。
