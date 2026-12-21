# 材料（Materials）

材料对象是**可复用的规格**：同一个实例可以传给多个单元 / 截面的多个 patch/layer（内部各自独立演化状态）。

```js
import { Elastic, ElasticIsotropic, ElasticMembranePlateSection, Steel01, Steel02, ElasticPP, Concrete01, Concrete02, Concrete04, BoucWen } from "fea.js";
```

所有材料的共同约定：

- 全部参数必须是有限数：`NaN` / `Infinity` → `FeaError("nonFinite")`；越界 → `FeaError("badArgs")`。
- 每个类都有 `kind` getter（如 `"Steel01"`）与各参数字段的只读 getter。
- 单轴材料（`Elastic` / `Steel01` / `Steel02` / `ElasticPP` / `Concrete01` / `Concrete02` / `Concrete04` / `BoucWen`）可作为 `Truss` 的 `material`，也可作为 `FiberSection` 的 `RectPatch` / `CircPatch` / `StraightLayer` 的 `material`。
- 连续体材料（`ElasticIsotropic`）作为 `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` 的 `material`（见[单元](elements.md)）。
- 壳截面（`ElasticMembranePlateSection`）作为 `ShellMITC4` 的 `section`（见[单元](elements.md)）。

---

## `Elastic` — 线弹性

```js
new Elastic({ E: 29000 });
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `E` | `> 0` | 弹性模量 |

`σ = E·ε`，切线恒为 `E`。

## `ElasticIsotropic` — 线弹性各向同性连续体材料

```js
new ElasticIsotropic({ E: 1000, nu: 0.25 });
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `E` | `> 0` | 弹性模量 |
| `nu` | `−1 < nu < 0.5` | 泊松比 |

getters：`E` · `nu` · `kind = "ElasticIsotropic"`。用于 2D 连续体单元（`FourNodeQuad` / `Tri31` / `SSPquad`）
与 3D 实体单元（`Brick` / `SSPbrick`）：2D 按单元选项 `type`（`"PlaneStress"` / `"PlaneStrain"`）使用对应
应力形式（3 分量 `[ε11, ε22, γ12]`，工程剪应变）；3D 使用 6 分量形式
（`[ε11, ε22, ε33, γ12, γ23, γ31]` / `[σ11, σ22, σ33, τ12, τ23, τ31]`）。每个单元/积分点持有一份独立材料状态。

## `ElasticMembranePlateSection` — 线弹性膜-板壳截面

```js
new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `E` | `> 0` | 弹性模量 |
| `nu` | `−1 < nu < 0.5` | 泊松比 |
| `h` | `> 0` | 壳厚 |

getters：`E` · `nu` · `h` · `kind = "ElasticMembranePlateSection"`。用于 `ShellMITC4` 平壳单元，定义：

- 膜（平面应力）：`N = E h/(1−ν²)·[[1,ν,0],[ν,1,0],[0,0,(1−ν)/2]]·ε_m`
- 板弯曲（Mindlin–Reissner）：`M = E h³/(12(1−ν²))·[[1,ν,0],[ν,1,0],[0,0,(1−ν)/2]]·κ`
- 横向剪切：`Q = (5/6)·G·h·γ`，`G = E/(2(1+ν))`
- 钻转稳定化系数：`G·h`

NaN/Inf → `FeaError("nonFinite")`；`E ≤ 0`、`nu ∉ (−1, 0.5)`、`h ≤ 0`、缺键/未知键 → `FeaError("badArgs")`。
同一截面对象可复用于多个壳单元。不包含质量密度（静力壳无质量）。

## `Steel01` — 双线性随动硬化钢

```js
new Steel01({ Fy: 60, E: 29000, b: 0.01 });
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `Fy` | `> 0` | 屈服强度 |
| `E` | `> 0` | 初始弹性模量 |
| `b` | `[0, 1)` | 屈服后切线刚度比：屈服后切线 = `b·E`（塑性模量 `H = bE/(1−b)`） |

两条直线（弹性段 `E` + 随动硬化段 `bE`）的经典双线性模型；反向加载时弹性卸载、再沿新的屈服点前进。

## `Steel02` — Giuffré–Menegotto–Pinto 钢（光滑过渡）

```js
new Steel02({ Fy: 60, E: 29000, b: 0.01 });                          // R0=15, cR1=0.925, cR2=0.15
new Steel02({ Fy: 60, E: 29000, b: 0.01, R0: 18, cR1: 0.9, cR2: 0.1 });
```

| 选项 | 默认 | 约束 | 说明 |
|---|---|---|---|
| `Fy` | — | `> 0` | 屈服强度 |
| `E` | — | `> 0` | 初始弹性模量 |
| `b` | — | `[0, 1)` | 硬化比 |
| `R0` | `15` | `> 0` | 过渡曲率参数（初始值） |
| `cR1` | `0.925` | `≥ 0` | `R` 退化参数 |
| `cR2` | `0.15` | `> 0`（`cR2 + ξ` 是分母） | `R` 退化参数 |

- `R(ξ) = R0 · (1 − cR1·ξ/(cR2 + ξ))`，`ξ` 为按当前最大/最小应变历史归一化的加载幅度；`R` 在每条分支起点算一次、分支内保持不变。
- 各向同性硬化参数（`a1..a4`）与初始应力 `sigInit` 当前未暴露（等同关闭）。

getters：`Fy` · `E` · `b` · `R0` · `cR1` · `cR2` · `kind = "Steel02"`。

## `ElasticPP` — 弹性-理想塑性

```js
new ElasticPP({ E: 29000, epsyP: 0.002, epsyN: -0.002 });
new ElasticPP({ E: 29000, epsyP: 0.002, epsyN: 0.002, eps0: 0.0005 });  // epsyN>0 → 自动取 −0.002
```

| 选项 | 默认 | 说明 |
|---|---|---|
| `E` | — | 弹性模量（`> 0`） |
| `epsyP` | — | 受拉屈服应变（`≠ 0`；`σ_y⁺ = E·epsyP`） |
| `epsyN` | — | 受压屈服应变（`≠ 0`；`σ_y⁻ = E·epsyN`；**传入 `> 0` 会取相反数**） |
| `eps0` | `0` | 初始应变偏置：有效应变 `ε_eff = ε − eps0` |

屈服前 `σ = E·ε_eff`，屈服后完美塑性（切线 = 0）。适合理想弹塑性钢/钢筋的简化模型。

## `Concrete01` — Kent–Scott–Park 混凝土（无受拉）

```js
new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `fpc` | `< 0` | 受压峰值强度 |
| `epsc0` | `< 0` | 峰值应变 |
| `fpcu` | `≤ 0` | 残余强度 |
| `epsU` | `< epsc0` | 残余强度对应的应变 |

受压包络：抛物线上升段（`0 ≥ ε ≥ epsc0`）→ 线性下降段（到 `(epsU, fpcu)`）→ 残余平台；
循环卸载/再加载使用 Karsan–Jirsa 规则（卸载指向内部点、再加载指向历史极值）。**受拉分支应力恒为 0**。

## `Concrete02` — Kent–Scott–Park + 线性受拉软化 + 循环退化

```js
new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02, lambda: 0.1, ft: 0.4, Ets: 200 });
new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });   // lambda=0.1, ft=0.4, Ets=200（缺省）
```

| 选项 | 默认 | 约束 | 说明 |
|---|---|---|---|
| `fpc` | — | `< 0` | 受压峰值强度 |
| `epsc0` | — | `< 0` | 峰值应变 |
| `fpcu` | — | `≤ 0` | 残余强度 |
| `epsU` | — | `< epsc0` | 残余强度对应的应变 |
| `lambda` | `0.1` | `(0, 1]` | `epsU` 处卸载斜率与初始斜率之比 |
| `ft` | `0.1·|fpc|` | `> 0` | 抗拉强度 |
| `Ets` | `0.1·|fpc|/|epsc0|` | `> 0` | 受拉软化刚度（斜率绝对值） |

本构要点：

- 受压包络 = Kent–Scott–Park（抛物线上升 → 线性下降 → 残余平台）；初始切线 `E0 = 2·fpc/epsc0`。
- 循环卸载 / 再加载：受压极值点决定残余应变 `ε_p`、再加载割线 `E_sec` 与卸载第二段 `E2 = E_sec/2`；
  卸载先 `E0` 再 `E2` 指向 `(ε_p, 0)`，折返回压先 `E0` 再沿 `E_sec(ε − ε_p)` 回到极值点。
- 受拉：线性上升 `E0` 到 `ft`（`ε_cr = ft/E0`）→ 线性软化 `−Ets` 到 0（`ε_tu = ε_cr + ft/Ets`）；受拉包络随 `ε_p` 平移；
  受拉卸载斜率 `E_tu` 跨受压循环保留；`ε − ε_p ≥ ε_tu` 之后受拉耗尽（应力恒 0）。
- 想模拟「混凝土 + 钢筋」的受拉贡献，也可把钢筋纤维单独建成 `Steel01` / `Steel02` 层。

getters：`fpc` · `epsc0` · `fpcu` · `epsU` · `lambda` · `ft` · `Ets` · `kind = "Concrete02"`。

## `Concrete04` — Popovics 混凝土 + Karsan–Jirsa 卸载/再加载 + 指数受拉软化

```js
new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000, ft: 0.4, etu: 0.001, beta: 0.5 });
new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000 });  // ft=0, etu=0, beta=0.1（缺省）
```

| 选项 | 默认 | 约束 | 说明 |
|---|---|---|---|
| `fpc` | — | `< 0` | 抗压强度（压为负） |
| `epsc0` | — | `< 0` | 峰值应变 |
| `epscu` | — | `< epsc0` | 压碎应变（应变 `< epscu` 后受压恒 0） |
| `Ec0` | — | `> 0` 且 `> fpc/epsc0` | 初始弹性模量 |
| `ft` | `0` | `≥ 0` | 抗拉强度；`0` 关闭受拉 |
| `etu` | `0` | `≥ 0` | 极限拉应变；仅给 `ft` 未给 `etu` 时受拉关闭 |
| `beta` | `0.1` | `(0, 1]` | `etu` 处残余拉应力比（指数软化） |

本构要点：
- 受压：Popovics 包络 `σ = fpc·r·x/(r−1+x^r)`（`x=ε/epsc0`、`r=Ec0/(Ec0−fpc/epsc0)`）；`initialTangent=Ec0`。
- 卸载/再加载：Karsan–Jirsa 线性规则（残余应变 `ε_p` + 卸载斜率 `E_un = min(σ_min/(ε_min−ε_p), Ec0)`；
  峰前被 `Ec0` 截断时有效 `ε_p = ε_min − σ_min/Ec0`；`ε_p<ε<0` 间隙应力 0）。
- 受拉：`ε≤ε_cr=ft/Ec0` 线性；`ε_cr<ε≤etu` 指数软化 `ft·beta^((ε−ε_cr)/(etu−ε_cr))`；`ε>etu` 受拉失效
  （此后受拉恒 0，受压仍可）；受拉卸载/再加载为过原点割线。
- 压碎（`ε<epscu`）与受拉失效互相独立、不可逆；`ε==0` 切线按到达方向与历史；
  `|Δε| < f64::EPSILON` 视为零增量（保持 committed 状态）。
- 错误：NaN/Inf → `nonFinite`；正 `fpc/epsc0/epscu`、`epscu≥epsc0`、`Ec0≤0` 或 `≤fpc/epsc0`、`ft<0`、
  `etu<0`、`beta∉(0,1]` → `badArgs`。

getters：`fpc` · `epsc0` · `epscu` · `Ec0` · `ft` · `etu` · `beta` · `kind = "Concrete04"`。

## `BoucWen` — Bouc–Wen–Baber–Noori 光滑滞回 + 退化/捏缩

```js
const bw = new BoucWen({
  alpha: 0.02, ko: 1000, n: 1, gamma: 0.5, beta: 0.5,
  Ao: 1, deltaA: 0.05, deltaNu: 0.02, deltaEta: 0.02,
});
```

| 选项 | 约束 | 说明 |
|---|---|---|
| `alpha` | `[0, 1)` | 屈服后/初始刚度比 |
| `ko` | `> 0` | 初始弹性刚度（`initialTangent = α·ko + (1−α)·ko·Ao`） |
| `n` | `> 0` | 光滑过渡指数 |
| `gamma` | 有限 | 滞回环形状参数（不限制符号） |
| `beta` | 有限 | 滞回环形状参数（不限制符号） |
| `Ao` | `> 0` | `A(0)`（切线/强度控制） |
| `deltaA` | `≥ 0` | `A` 随滞回耗能退化率 |
| `deltaNu` | `≥ 0` | 强度退化率 |
| `deltaEta` | `≥ 0` | 刚度退化率 |

9 个参数全部必填。本构：`F = α·ko·ε + (1−α)·ko·z`，
`dz/dε = [A − ν(β|dε||z|^{n−1}z + γ·dε·|z|^n)]/η`，`A=Ao−δA·e`、`ν=1+δNu·e`、`η=1+δEta·e`
（`e` 滞回耗能）；每步隐式后向 Euler + Newton（每步固定从 `z=0.01` 起算，`|Δz|≤1e-8`、最多 20 次），切线为隐函数解析微分。
初始切线 `α·ko + (1−α)·ko·Ao`（`setTrialStrain(0)` 后因 `z=0` 为 `ko`）。零增量保持应力、切线按公式重算（`z=0` 为 `ko`）。
未收敛/奇异 → `FeaError("convergence")`，非有限 → `FeaError("nonFinite")`，并回滚 trial 到 committed 状态。
缺失参数 / 越界 / 非有限 → `badArgs` / `nonFinite`。

getters：`alpha` · `ko` · `n` · `gamma` · `beta` · `Ao` · `deltaA` · `deltaNu` · `deltaEta` · `kind = "BoucWen"`。

## 自定义单轴材料（JS 类注册）

不写 Rust、不重新编译 wasm：用 `registerUniaxialMaterial(name, proto)` 注册原型对象，之后在模型里用
材料规格 `{ kind: "<注册名>", ...参数 }`（可用于 `Truss` 与 `FiberSection` 的 `RectPatch` /
`CircPatch` / `StraightLayer`）。

```js
import { registerUniaxialMaterial, Model, Truss, NewtonRaphson, DisplacementControl } from "fea.js";

const MyDamperProto = {
  trial: 0, commitStrain: 0, epsP: 0, commitEpsP: 0, sig: 0, tan: 0, commitTan: 0,
  setTrialStrain(strain) {
    this.trial = strain;
    const e = this.E, fy = this.Fy;
    let sig = e * (strain - this.epsP), tan = e;
    if (sig > fy) { sig = fy; this.epsP = strain - fy / e; tan = 0; }
    else if (sig < -fy) { sig = -fy; this.epsP = strain + fy / e; tan = 0; }
    this.sig = sig; this.tan = tan;
  },
  stress() { return this.sig; },
  tangent() { return this.tan; },
  commit() { this.commitStrain = this.trial; this.commitEpsP = this.epsP; this.commitTan = this.tan; },
  revert() { this.trial = this.commitStrain; this.epsP = this.commitEpsP; this.tan = this.commitTan; },
  clone() { const c = Object.create(MyDamperProto); Object.assign(c, this); return c; },
};

registerUniaxialMaterial("MyDamper", MyDamperProto);

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
n1.fix("all"); n2.fix("uy");
const el = m.addElement(
  new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper", E: 1000, Fy: 10 } }),
);
m.plainPattern().nodalLoad(n2, { fx: 1 });
const an = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});
an.run(2);
console.log(el.axialForce());   // 屈服后 ≈ 10
```

**必需方法**：`setTrialStrain(strain, rate)` · `stress()` · `tangent()` · `commit()` · `revert()`
（均为函数；缺失 → `FeaError("badArgs")` 并列出缺失方法名）。
**可选方法**：`getStrain()` · `initialTangent()` · `revertToStart()` · `clone()`
（`clone` 缺省按浅拷贝克隆实例；`getStrain` 缺省由宿主记录最近 trial 应变；`initialTangent` 缺省用
`tangent()`）。

**约定与错误**

- 实例由 `Object.create(proto)` 创建，材料规格中除 `kind` 外的自有可枚举属性浅拷贝到实例（数组/对象
  为引用共享；需要独立副本请在 `clone()` 内深拷贝）。方法以 `this = 实例` 调用，状态必须写在
  `this` 的自有属性上（不要放在共享的 `proto` 上）。
- 注册名必须非空且不得与内置或已注册名称重名；`proto` 必须是非 `null`、非数组对象。
- JS 方法抛异常 → `FeaError("other")`（`setTrialStrain` / `commit` / `revert` / `revertToStart`；
  消息含材料名与异常信息）；`stress()` / `tangent()` 抛异常或非数值 → `NaN`（下游 `nonFinite` /
  不收敛）；`clone()` 抛异常或返回非法对象时退化为浅拷贝，不 panic。
- 性能：每次材料调用跨越 wasm↔JS 边界，教学/原型适用；性能敏感模型请用内置材料。仅支持单轴材料。
- 完整示例见仓库 `examples/js_material_damper.js`（`Truss` 循环 + 纤维悬臂梁 pushover）。

## 自定义单元与 WASM 插件

除了 JS class 单轴材料，fea.js 还支持在浏览器 / Node 运行时加载 `.wasm` 插件：单轴材料
（`loadWasmPlugin(..., { manifest })`，如 `MyDamper`）与 2 节点 2D 自定义单元（`Truss2`，
`m.addElement({ kind: "Truss2", nodes: [i, j], ka, kt })`）。详见 [插件与自定义材料](/guide/plugins)。
