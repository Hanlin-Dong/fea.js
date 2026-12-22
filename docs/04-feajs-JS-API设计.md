# fea.js · JS 类 API 设计（v0.1 草案）

> 状态：草案 —— **ADR-0003** 的输入。M1 开工前冻结；之后按 semver 演进（0.x 也守）。
> 配套：[`02-feajs-开发计划.md`](./02-feajs-开发计划.md)（§3.7 / §3.10）

---

## 0. 定位

**fea.js 的对外接口只有一种：JS 类 API。** 没有命令字符串、没有 flag 方言、没有 Python 兼容层。
核心（Rust）→ wasm-bindgen 导出类 → 薄 TS facade（选项对象归一化 + 类型）。

```js
import { Model, Elastic, Truss } from "fea.js";
```

---

## 1. 设计原则（10 条）

1. **唯一入口 `Model`**：`new Model({ ndm, ndf })`；**无全局单例**。多个 `Model` 互不影响；`model.dispose()` 释放 wasm 内存。
2. **类 + 选项对象**：`new Elastic({ E: 29000 })`。不做位置参数魔法、不做 `'-ndm'` 字符串 flag。
3. **对象即句柄**：`addNode()` 返回 `Node`；`addElement(el)` 返回同一个 `el`。方法直调：`n.disp()`、`el.force()`。
4. **材料/截面/变换是「可复用规格对象」**：`const steel = new Steel01({…})` 可以同时传给多个单元/截面（Rust 侧 `clone_box`），**不消耗**、不绑 tag。
5. **数值一律 `Float64Array`**：输入 `number | number[] | Float64Array` 皆可；矩阵**行主序**（文档写明）。
6. **错误即异常**：`FeaError`（`name`, `code`, `message`）；`analysis.run()` 不返回错误码。
7. **配置与运行分离**：`const a = m.analysis("static", cfg)` → `a.run(n)`（可 `a.run(1)` 逐步；`a.run(n, { onStep })` 回调）。
8. **失败 = 回滚 + 抛错**：不收敛时模型回到上一收敛态，异常 `code === "convergence"`。
9. **TS 类型第一等**：`.d.ts` 由 wasm-bindgen 生成 + facade 精修；编辑器补全即文档。
10. **小步可记**：`a.iterations()` / `a.testNorms()` / `m.log()` 可读（调试用）。

---

## 2. 类总览

### 2.1 顶层 / 容器

| 类 | 构造 | 方法（v0.1） |
|---|---|---|
| `Model` | `new Model({ ndm: 1\|2\|3, ndf })` | `addNode(tag, ...coords) → Node` · `addElement(el) → el` · `rigidDiaphragm({ direction, master, nodes })`（静力）· `equalDOF(master, slave, dofs)`（静力；`dofs` 1-based；可选第 4 参数 `opts = { method?: "transformation" \| "penalty", alpha? }` 选罚函数法，`alpha` 缺省 `1e8`；不可与变换法/隔板混用）· `rigidLink("bar" \| "beam", master, slave, opts?)`（静力；`opts` 同上）· `imposedMotion({ node, dof, series })`（静力 `LoadControl`；`dof` 1-based；`series` 为 `LinearSeries`/`ConstantSeries`/`Path`/`Trig`）· `plainPattern(series?) → PlainPattern` · `addPattern(p)` · `analysis(type, cfg?) → Analysis` · `eigen(numModes?) → EigenResult` · `responseSpectrum(opts) → ResponseSpectrumResult` · `rayleigh(opts)` · `modalDamping({ ratios: [[mode, zeta], ...] })` · `clearModalDamping()` · `loadConst()` · `setTime(t)` · `reactions() → Float64Array` · `systemMatrix(opts?)` · `recorder(opts) → Recorder`（`{ node, dof, response?, every? }` / `{ nodes: Node[], dofs: Array<string|number>, response?, every? }`（多节点向量：`width = nodes.len()*dofs.len()`，`values` 扁平 `values[s*width+c]`，节点外层/dof 内层、保持输入顺序、允许重复；仅 `recorder`，`envelopeRecorder` 不支持 → `badArgs`） / `{ element, field, component?, every? }`；`every` 采样间隔默认 1；**文件 sink（M7-16，仅 Node 入口）**：可选 `sink: "path" | { path, format?: "csv" | "text" }`（缺省 `csv`；对象仅 `path`/`format`，`path` 非空字符串；非法 sink → `FeaError("badArgs")` 且不创建 recorder）；创建时覆盖写初文件（仅表头）；每次 `Analysis.run()` 成功后覆盖写完整当前内容 `rec.toCSV()`（`run` 抛错不刷新）；`Recorder.flushSink()`（无 sink no-op）；`envelopeRecorder` 不支持 sink；`sink` 不进入快照；浏览器入口含 sink → `FeaError("badArgs")` 且不引入 `node:fs`；本库仅 `toCSV()`（无 `toText()`），`format:"text"` 写入同一文本导出）· `envelopeRecorder(opts) → EnvelopeRecorder`（同步支持 `every`；`Recorder`/`EnvelopeRecorder` 含 `every`/`stepsSinceRecord` getter，`Recorder` 另含 `width` getter；`width=1` 时 `toCSV()` 为 `time,value`，`width>1` 为 `time,c0,...,c{width-1}`；不支持 `sink` → `FeaError("badArgs")`） · `toJSON() → string` · `Model.fromJSON(json) → Model` · `saveBinary() → Uint8Array` · `Model.loadBinary(bytes) → Model` · `node(tag) → Node` · `element(tag) → ElementRef` · `log()` · `dispose()` |
| `Analysis` | 由 `m.analysis()` 返回 | `run(n, {onStep}?) → Result` · `iterations() → number[]` · `testNorms() → number[]` · `time` · `loadFactor` |
| `Result` | 由 `run()` 返回 | `{ ok: true, steps: n, iterations: number[], time: number }` |

### 2.2 节点 / 边界

| 类 | 构造 | 方法 |
|---|---|---|
| `Node` | `m.addNode(tag, ...coords)` → 返回 | `fix(...dofs)`（`"ux" "uy" "rz"`… 或 `"all"`）· `mass(opts)` · `disp() → Float64Array` · `vel()` · `accel()` · `reaction()` · `coord()` · `tag` · `isFixed(dof)` |

dof 名字（按 `ndm`/`ndf`）：`"ux" "uy" "uz" "rx" "ry" "rz"`（1-based 索引：`"ux"=1, "uy"=2, …`）。

### 2.3 材料（`UniaxialMaterial`）

| 类 | 选项（主要） |
|---|---|
| `Elastic` | `{ E }` |
| `ElasticPP` | `{ E, epsy, epss? }`  (`epss` 默认 `epsy` → 只受拉/压) |
| `Steel01` | `{ fy, E, b }` |
| `Steel02` | `{ fy, E, b, R0, cR1, cR2 }` |
| `Concrete01` | `{ fpc, epsc0, fpcu, epsU }` |
| `Concrete02` | `{ fpc, epsc0, fpcu, epsU, lam, ft, Ets }` |
| `Concrete04` | `{ fpc, epsc0, epscu, Ec0, ft?, etu?, beta? }` |
| `BoucWen` | `{ alpha, ko, n, gamma, beta, Ao, deltaA, deltaNu, deltaEta }` |
| `Hysteretic` | `{ pinchX, pinchY, damage1, damage2, beta, envelopes }` |
| `Parallel` / `Series` | `{ materials: [...] }` |

材料可脱离模型单独做「应变探针」（M2 起）：

```js
const s = new Steel01({ fy: 60, E: 29000, b: 0.02 });
s.setTrialStrain(0.002); s.stress(); s.tangent();
```

### 2.4 截面 / 几何变换 / 梁积分

| 类 | 选项 |
|---|---|
| `ElasticSection` | 2D `{ E, A, I }`；3D `{ E, G, A, J, Iy, Iz }` |
| `FiberSection` | `{ patches: Patch[], layers: Layer[] }` |
| `RectPatch` | `{ yI, zI, yJ, zJ, ny, nz, material }` |
| `CircPatch` | `{ yC, zC, r, nCirc, nRad, material }` |
| `StraightLayer` | `{ n, area, y, z: number[] \| [z0, z1], material }` |
| `ElasticMembranePlateSection` | `{ E, nu, h }` |
| `Linear2D` / `Linear3D` | `{}` / `{ vecxz?: [x,y,z] }` |
| `PDelta2D` / `PDelta3D` | 同上 |
| `Lobatto` / `Legendre` / `NewtonCotes` / `Radau` | `{ points }` |

### 2.5 单元（`Element`）—— 构造选项

| 类 | 选项 |
|---|---|
| `Truss` | `{ i, j, A, material, mass?, rho? }` |
| `CorotTruss` | 同上 |
| `ElasticBeamColumn2D` | `{ i, j, A, E, I, transform, mass?, consistent? }` |
| `ElasticBeamColumn3D` | `{ i, j, A, E, G, J, Iy, Iz, transform, … }` |
| `ForceBeamColumn2D` / `3D` | `{ i, j, section, transform, integration }` |
| `DispBeamColumn2D` / `3D` | 同上 |
| `ZeroLength` | `{ i, j, materials: [{ material, dir }] }` |
| `ZeroLengthSection` | `{ i, j, section }` |
| `CorotationalBeam2D` | `{ i, j, A, E, I, rho?, consistent? }`（M7-14：2D 共旋弹性梁、有限转动几何非线性；`ndm=2, ndf=3`；`k_b` 长度取初始 `L0`；`basicForce`/`basicDeformation` `[N, M1, M2]` / `[Ln − L0, θ1 − φ, θ2 − φ]`；`axialForce` = N；`stress/strain/section*` 不支持；质量基于初始构型；`m.addCorotBeam2d(i, j, A, E, I, rho?, consistent?)` 便捷方法；快照 `state` 6 向量；OpenSees `Corotational` 3.8 golden 对拍） |
| `TwoNodeLink` | `{ i, j, materials: Array<UniaxialMaterial \| null>, orientation?: number[], vecxz?: number[] }`（M7-11：2D 槽 0/1/2 = 轴向/剪切/转动、3D 槽 0..5 = x/y/z/rx/ry/rz；`null` 不耦合、`basicForce` 空槽恒 0、`basicDeformation` 全槽保留几何投影；`orientation` 缺省节点 `j−i`；3D `vecxz` 为 z 参考、缺省 `[0,0,1]`（OpenSees `-orient` y 参考映射 `y_ops = normalize(vecxz × x)`）；2D 拒绝 `vecxz`；3D 缺省方向+缺省 `vecxz` 平行 → 创建/快照恢复 `badArgs`；零长度语义等价 OpenSees `-shearDist 1.0`，非重合节点不引入刚体臂） |
| `FourNodeQuad` / `Tri31` / `SSPquad` | `{ nodes: [n1..], material, thickness?, … }` |
| `Brick` / `SSPbrick` | `{ nodes: [n1..n8], material }` |
| `ShellMITC4` | `{ nodes: [n1..n4], section }` |

**通用方法**（`ElementRef` 句柄）：`tag` · `force() → Float64Array` · `basicForce()` · `basicDeformation()` · `axialForce()` · `sectionForce()` · `sectionDeformation()` · `stress()` / `strain()`（连续体与壳）。无 `typeName()` / `type` / `kind` / `nodes()` getter（类型名见 `Model.toJSON()` 元素条目与规格类 `kind`）；本族单元 `CorotationalBeam2D` 的 `stress()` / `strain()` / `sectionForce()` / `sectionDeformation()` → `unimplemented`。

### 2.6 荷载 / 时间序列

| 类 | 选项 |
|---|---|
| `ConstantSeries` / `LinearSeries`（TimeSeries；0.1-dev 定名：`Linear` 让给算法类） | `{ factor? }` |
| `Path` | `{ dt, values: Float64Array \| number[], factor? }` |
| `Trig` | `{ tStart, tEnd, period, factor?, shift?, … }` |
| `PlainPattern` | 由 `m.plainPattern(series?)` 获得 → `nodalLoad(node, { fx?, fy?, fz?, mx?, my?, mz? })` · `eleLoad(el, opts)` |
| `UniformExcitation` | `new UniformExcitation({ direction: "ux" \| 1, series })` → `m.addPattern(p)` |

### 2.7 分析（Integrator / Algorithm 类）

| 类 | 选项 |
|---|---|
| `LoadControl` | `{ stepSize }` |
| `DisplacementControl` | `{ node, dof: "ux" \| 1, step }` |
| `ArcLength` | `{ step }`（位移范数柱面弧长 `‖Δu‖₂ = Δs`；**仅支持 `NewtonRaphson` / `ModifiedNewton`**，未指定 `algorithm` 时默认 `NewtonRaphson`；`NewtonLineSearch`/`Broyden`/`BFGS`/`KrylovNewton` + `ArcLength` → `badArgs`（`run(0)` 同）；显式 `Linear` → `badArgs`；`r.norms` 为最终残差 `‖R_free‖₂`） |
| `MinUnbalDispNorm` | `{ dlambda1, Jd?, minLambda?, maxLambda? }`（自适应荷载步；`Δλ_next = sign·clamp(|Δλ|·Jd/max(k,1))`；需非线性算法 `NewtonRaphson`/`ModifiedNewton`/`NewtonLineSearch`/`Broyden`/`BFGS`/`KrylovNewton`，未指定时默认 `NewtonRaphson`；显式 `Linear` → `badArgs`；首步不裁剪，min/max 仅约束后续步） |
| `Newmark` | `{ gamma, beta }` |
| `HHT` | `{ alpha }` |
| `TRBDF2` | `{}` |
| `GeneralizedAlpha` | `{ rhoInf?, alphaM?, alphaF?, gamma?, beta? }`（Chung–Hulbert 广义-α；默认 `rhoInf=1` → `alphaM=alphaF=0.5, gamma=0.5, beta=0.25`，线性等价 `Newmark(0.5,0.25)`、非线性不等价；`rhoInf∈[0,1]` 或成对 `alphaM∈[-1,0.5]`、`alphaF∈[0,0.5]`、`alphaM≤alphaF`；显式 `gamma/beta` 须 `γ ≥ 1/2−α_m+α_f`、`β ≥ (γ+1/2)²/4`；与 `rhoInf` 冲突 → `badArgs`；`rhoInf` 与 `(1+alphaM)/(2−alphaM)` 交叉校验；仅给 `gamma/beta` 默认 `rhoInf=1`；`null`/`undefined` 取默认，未知键拒绝；首步 `a_0` 仅在非零质量自由 dof 子空间求解，零质量自由 dof `a_0=0`，缩减奇异 `badArgs`） |
| `ExplicitDifference` | `{}`（中心差分显式；要求对角/集中质量（先合并同位置三元组，非对角 `|M_ij| > 1e-12·max|M_kk|` → `badArgs`；旋转集中质量舍入容忍）、自由 dof 质量 `> 0`；仅 `alphaM` 质量比例阻尼（`betaK*` → `badArgs`）；外载位移推进取 `P(t_n)`（首步 `P(0)`）；条件稳定 `ω_max·dt < 2`，`dt > 2/ω_max` 发散、`dt = 2/ω_max` 中性稳定边界（`v0=0` 有界交替、`v0≠0` 有界线性漂移）；不自动调 `dt`；`iterations=[1]`、`norms=[0]`；`run(0)` 即校验质量/阻尼） |
| `Linear` | `{}`（算法） |
| `NewtonRaphson` | `{ tol?, maxIter?, test?: "normDispIncr" \| "normUnbalance" \| "energyIncr" \| "fixedNumIter" }` |
| `ModifiedNewton` | 同上（默认 `test: "normUnbalance"`） |
| `NewtonLineSearch` | `{ tol?, maxIter?, eta?, minAlpha? }`（默认 `tol=1e-10`, `maxIter=30`, `eta=0.5`, `minAlpha=1e-4`；Armijo 回溯 + 非单调 GLL 参考；仅静力） |
| `Broyden` | `{ tol?, maxIter? }`（默认同上；good Broyden 逆更新，每步 `H₀=K_t⁻¹`；仅静力） |
| `BFGS` | `{ tol?, maxIter? }`（默认同上；BFGS 逆 Hessian 更新，支持非对称增广系统；仅静力） |
| `KrylovNewton` | `{ tol?, maxIter?, maxDim? }`（默认 `maxDim=4`，整数 `1..=8`；Newton + Anderson(m) type-II 加速；仅静力） |

`m.analysis(type, cfg)` 的 `cfg` 字段：

```ts
{
  integrator?: LoadControl | DisplacementControl | ArcLength | MinUnbalDispNorm | Newmark | HHT | TRBDF2 | GeneralizedAlpha | ExplicitDifference,   // 默认: static→LoadControl(1), transient→Newmark(0.5,0.25)
  algorithm?:  Linear | NewtonRaphson | ModifiedNewton | NewtonLineSearch | Broyden | BFGS | KrylovNewton,  // 默认: Linear（新 4 种仅静力）
  solver?:     "bandGeneral" | "bandSPD" | "fullGeneral" | "profileSPD" | "sparseGeneral" | "sparseSYM" | "diagonal",  // 默认 bandGeneral
  numberer?:   "plain" | "rcm",                                            // 默认 rcm
  constraints?:"plain" | "transformation" | "penalty",                     // 默认 plain
}
```

---

## 3. 三段可运行的示例（也是验收用例）

### 3.1 M1 —— 最小：3 杆桁架

```js
import { Model, Elastic, Truss } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 120, 0);
const n3 = m.addNode(3, 240, 0);
n1.fix("ux", "uy");

const steel = new Elastic({ E: 29000 });
m.addElement(new Truss({ i: n1, j: n2, A: 10, material: steel }));
m.addElement(new Truss({ i: n2, j: n3, A: 10, material: steel }));

m.plainPattern().nodalLoad(n3, { fx: 10 });

const a = m.analysis("static");          // 默认：LoadControl(1) + Linear + bandGeneral
const r = a.run(1);                      // { ok: true, steps: 1, iterations: [1], time: 0 }
console.log(r.ok, n3.disp()[0]);         // true, 0.248…（= 2·F·L/(A·E)）
```

### 3.2 M2 —— 纤维截面 + Newton + DisplacementControl

```js
import { Model, Steel01, Concrete01, FiberSection, RectPatch, StraightLayer,
         ForceBeamColumn2D, Linear2D, Lobatto, DisplacementControl, NewtonRaphson } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });            // ux, uy, rz

const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 0, 144), n3 = m.addNode(3, 0, 288);
n1.fix("all");
n2.fix("ux");                                        // 只放开 y、rz

const conc  = new Concrete01({ fpc: -4.0, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
const steel = new Steel01({ fy: 60, E: 29000, b: 0.02 });

const sec = new FiberSection({
  patches: [ new RectPatch({ yI: -12, zI: -12, yJ: 12, zJ: 12, ny: 20, nz: 2, material: conc }) ],
  layers:  [ new StraightLayer({ n: 3, area: 1.0, y: 9, z: [-9, 0, 9], material: steel }) ],
});

for (const [i, j] of [[n1, n2], [n2, n3]]) {
  m.addElement(new ForceBeamColumn2D({
    i, j, section: sec,
    transform: new Linear2D(),
    integration: new Lobatto({ points: 5 }),
  }));
}

m.plainPattern().nodalLoad(n3, { fx: 100 });

const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: n3, dof: "ux", step: 0.01 }),
  algorithm:  new NewtonRaphson({ tol: 1e-8, maxIter: 50 }),
  solver: "bandGeneral", numberer: "rcm", constraints: "transformation",
});

for (let i = 0; i < 20; i++) {
  const r = a.run(1);
  console.log(n3.disp()[0], m.reactions()[0]);
}
```

### 3.3 M3 —— 动力时程（UniformExcitation + Newmark）

```js
import { Model, Elastic, ElasticBeamColumn2D, Linear2D, Path, UniformExcitation, Newmark } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 0, 120), n3 = m.addNode(3, 0, 240);
n1.fix("all");

const E = 29000, A = 20, I = 800;
for (const [i, j] of [[n1, n2], [n2, n3]]) {
  m.addElement(new ElasticBeamColumn2D({ i, j, A, E, I, transform: new Linear2D(), mass: 0.8 }));
}

const accel = new Float64Array(2000);                 // 一开始可以放解析/文件数据
const gm = new Path({ dt: 0.02, values: accel });
m.addPattern(new UniformExcitation({ direction: "ux", series: gm }));
m.rayleigh({ alphaM: 0.01, betaK: 0.001 });
// 或按振型给阻尼比（与 rayleigh 互斥、后设置者生效）：
// m.modalDamping({ ratios: [[0, 0.05], [1, 0.02]] });

const a = m.analysis("transient", { integrator: new Newmark({ gamma: 0.5, beta: 0.25 }) });
for (let i = 0; i < 500; i++) a.run(1);
console.log(n3.disp()[0], n3.accel()[0]);
```

---

## 4. 约定细节

| 话题 | 约定 |
|---|---|
| **tags** | `addNode(tag, ...coords)` 必带整数 tag（和数值对拍/报告一致）；`m.nextNodeTag()` 可给下一个可用号 |
| **dof 名** | `ux, uy, uz, rx, ry, rz`；也接受 1-based 数字（`"ux"=1`）；`fix("all")` = 全固定 |
| **单位** | 无内置单位检查：用户自洽（建议 N-m、kN-m 之类）；文档示例统一写清 |
| **突变参数** | 构造时校验（`E > 0`、`A > 0`、`maxIter ≥ 1`…）→ 不行抛 `FeaError("badArgs")` |
| **数值** | 所有向量返回 **新** `Float64Array`（copy，不改内部状态） |
| **矩阵** | `systemMatrix()` 返回 `{ n, values, rowIndices, colIndices }`（稀疏）或稠密 `Float64Array`（行主序） |
| **dispose** | `m.dispose()` 后所有 `Node/Element` 句柄失效 → 调用抛 `FeaError("disposed")`；重复 dispose 无害 |
| **多 model** | 互不影响；句柄各自绑定自己的 `Model`（不能拿 A 的 node 给 B 用 → `badArgs`） |
| **Worker** | 无 DOM 依赖：`new Worker(new URL("./worker.js", import.meta.url), {type:"module"})` 里直接 import |
| **版本** | `import { version } from "fea.js"`（= wasm 与 npm 包版本） |
| **错误码** | `badArgs` · `notFound` · `nonFinite` · `singular` · `convergence` · `unimplemented` · `disposed` · `abiMismatch` |
| **扩展** | `feajs.registerUniaxialMaterial(name, obj)` 等（M6） |

---

## 5. 与 OpenSeesPy 的术语对照（只作理解，不是兼容目标）

| OpenSeesPy（已弃） | fea.js |
|---|---|
| `ops.model('basic','-ndm',2,'-ndf',3)` | `new Model({ ndm: 2, ndf: 3 })` |
| `ops.node(1,0,0)` | `const n1 = m.addNode(1, 0, 0)` |
| `ops.fix(1,1,1,0)` | `n1.fix("ux","uy")` |
| `ops.uniaxialMaterial('Steel01',1,60,29000,0.02)` | `new Steel01({ fy: 60, E: 29000, b: 0.02 })` |
| `ops.section('Fiber',1)` + `ops.fiber(...)` + `ops.patch(...)` + `ops.layer(...)` | `new FiberSection({ patches:[new RectPatch({…})], layers:[new StraightLayer({…})] })` |
| `ops.geomTransf('Linear',1)` | `new Linear2D()` / `new Linear3D()` |
| `ops.beamIntegration('Lobatto',1,1,5)` | `new Lobatto({ points: 5 })` |
| `ops.element('truss',1,1,2,20,1)` | `m.addElement(new Truss({ i: n1, j: n2, A: 20, material: steel }))` |
| `ops.timeSeries('Path',1,'-dt',0.02,'-values',...)` | `new Path({ dt: 0.02, values })` |
| `ops.pattern('UniformExcitation',1,1,'-accel',1)` | `m.addPattern(new UniformExcitation({ direction: "ux", series: gm }))` |
| `ops.load(2, 10, 0, 0)` | `pattern.nodalLoad(n2, { fx: 10 })` |
| `ops.system('BandGeneral')` / `ops.numberer('RCM')` / `ops.constraints('Transformation')` | `m.analysis("static", { solver:"bandGeneral", numberer:"rcm", constraints:"transformation" })` |
| `ops.integrator('LoadControl',1)` / `ops.algorithm('Newton')` / `ops.test('NormDispIncr',1e-8,30)` | `new LoadControl({stepSize:1})` / `new NewtonRaphson({tol:1e-8,maxIter:30})` |
| `ops.analysis('Static')` + `ops.analyze(1)` | `m.analysis("static").run(1)` |
| `ops.nodeDisp(2,2)` | `n2.disp()[1]` |
| `ops.reactions()` | `m.reactions()` |
| `ops.eleForce(1)` | `el.force()` |
| `ops.printA('-ret')` | `m.systemMatrix()` |
| `ops.eigen(n)` | `m.eigen(n)` → `{ numModes, eigenvalues, frequencies, periods, modeShapes }`（当前切线 `K` + 质量 `M`；M-归一振型） |
| `ops.equalDOF(r, c, dof1, ...)`（概念对应） | `m.equalDOF(masterNode, slaveNode, [dof1, ...], opts?)`（**1-based** dofs；`u_s[d] = u_m[d]`；`opts = { method?: "transformation" \| "penalty", alpha?: number }` 可选罚函数法：缺省 `alpha = 1e8`，`g = bᵀu`、`f = α g b`、`K = α b bᵀ`；纯 penalty 模型支持 `LoadControl` 7 算法 / `MinUnbalDispNorm` / `DisplacementControl` / `ArcLength`，不可与变换法约束或 `rigidDiaphragm` 混用；transient/`eigen`/`modalDamping`/`responseSpectrum` → `unimplemented`；默认变换法支持静力 `LoadControl` 全算法 + `MinUnbalDispNorm`，`DisplacementControl`/`ArcLength`/时程/`eigen`/`modalDamping`/`responseSpectrum` → `unimplemented`） |
| `ops.rigidLink("bar" \| "beam", r, c)`（概念对应） | `m.rigidLink("bar" \| "beam", masterNode, slaveNode, opts?)`（`"bar"`：从节点平动 = 主节点、转动不约束；`"beam"`：2D `ux_s = ux_m − Δy·rz_m`、`uy_s = uy_m + Δx·rz_m`、`rz_s = rz_m`；3D `u_s = u_m + θ_m × Δx`、`θ_s = θ_m`；`"beam"` 仅 2D `ndm=2, ndf=3` / 3D `ndm=3, ndf=6`；`opts` 同 `equalDOF`（`method:"penalty"` + `alpha`）） |
| `ops.imposedMotion(node, dof, ...)`（概念对应） | `m.imposedMotion({ node, dof, series })`（规定节点位移时程 / 支座位移；`dof` **1-based** 整数值 `1..=ndf`，固定与未固定 dof 均可；`series` = `LinearSeries` / `ConstantSeries` / `Path` / `Trig`；每步末 `t_new` 规定 dof = `series.factor_at(t_new)`，其余自由 dof 按平衡求解；`reactions()` 全 dof `f_int − P`；t=0 创建即 `disp = dispCommit = series(0)`（不求解）；仅静力 `LoadControl` 全 7 算法；与 `rigidDiaphragm`/`equalDOF`/`rigidLink` 双向互斥；`DisplacementControl`/`ArcLength`/`MinUnbalDispNorm`/时程/`eigen`/`modalDamping`/`responseSpectrum` → `unimplemented`；快照 `imposedMotions: [{node, dof, series}]`） |
| `ops.modalDamping(...)`（概念对应） | `m.modalDamping({ ratios: [[mode, zeta], ...] })`（`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`；`Φ`/`ω` 取自调用时刻切线 `K` + 质量 `M`，与 `eigen` 同源只读；`mode` 0-based、`0 ≤ ζ < 1`、重复 mode 拒绝；与 `rayleigh` 互斥、后设置者生效；`ExplicitDifference` → `badArgs`；模态生效期间快照 `toJSON()`/`saveBinary()` → `unimplemented`）；`m.clearModalDamping()` 清除 |
| `ops.responseSpectrumAnalysis(...)`（概念对应） | `m.responseSpectrum({ spectrum: [[T,Sa],...], direction, numModes?, combine?: "SRSS"\|"CQC", damping? })` → `{ numModes, direction, combine, damping, totalMass, modes[], combined{ displacements, baseShear, massRatioSum, combine }, modeCorrelation }`（单方向 0-based `direction`；仅 SRSS/CQC 位移+基底剪力；clean-room 公式，不兼容 OpenSees 命令语法） |

---

## 6. 待定问题（ADR-0003 里定稿）

| # | 问题 | 候选 |
|---|---|---|
| Q1 | `addNode` 的坐标用 variadic 还是 `{x,y,z}` 对象？ | ① `addNode(tag, x, y)`（草案）② `addNode({tag, x, y})` |
| Q2 | `n.fix()` 用 dof 名还是布尔数组？ | ① `fix("ux","uy")`（草案）② `fix([1,1,0])` ③ 都支持 |
| Q3 | 收敛判据放在 `algorithm` 选项里，还是独立的 `convergence` 对象？ | 草案：放 algorithm 选项里；若有人要自定义 `convergence: {...}` 再加 |
| Q4 | 单元构造时 `i`/`j` 传 `Node` 对象还是 tag？ | 草案：传 `Node` 对象（`addElement` 时再解析成 tag） |
| Q5 | `EleLoad` 的入口：`pattern.eleLoad(el, opts)` 还是 `el.load(opts)`？ | 草案：pattern 上；`element.load` 可作糖 |
| Q6 | 时间序列是类（`new Path({...})`）还是 `pattern` 的可选项？ | 草案：类 |
