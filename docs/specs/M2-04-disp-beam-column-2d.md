# Spec M2-04 · 位移法纤维梁柱 `DispBeamColumn2D` + 梁积分规则 + `CircPatch`

> 状态：**已实现（2026-12-19）** —— M2 第四片；clean-room（公开文献公式 + OpenSeesPy 黑盒实测，不参照 OpenSees 源码）
> 配套：`docs/02-feajs-开发计划.md` §M2 · `docs/04-feajs-JS-API设计.md` §2.4–2.7
> 验收数据：`tests/golden/L2_pushover.json`（oracle：openseespy 3.8.0，dev-only）

---

## 0. 范围

**做**：

- 单元 **`DispBeamColumn2D({ i, j, section, integration?, transform? })`** — 2D 位移法纤维梁柱
  （Euler–Bernoulli，`ndm = 2, ndf = 3`，`Linear2D` 线性几何；沿杆长 `n` 个积分点，每个积分点一份独立截面状态）
- 积分规则 **`Legendre({ points })`**（Gauss–Legendre，`points = 1..=5`，默认 3）与
  **`Lobatto({ points })`**（Gauss–Lobatto，含两端，`points = 2..=5`，默认 3）
- 截面几何 **`CircPatch({ nCirc, nRad, yCenter, zCenter, intRad, extRad, material })`**（整圆环形扇区精确面积/形心；补 M2-03 的 `unimplemented`）
- 查询：`el.basicForce()` `[N, M_i, M_j]`、`el.basicDeformation()` `[δ, θ_i', θ_j']`、`el.sectionForce()`（各积分点 `[N, M]` 展平）、`el.sectionDeformation()`（各积分点 `[ε0, κ]` 展平）、`el.force()`、`el.axialForce()`（= N）
- 查询/错误：`sectionForce`/`sectionDeformation` 在无截面单元 → `unimplemented`；`transform` 只支持 `Linear2D`（`PDelta2D` → `unimplemented`）
- 测试/示例：纤维柱侧向 pushover（Concrete01 + Steel01，轴压 −80 后 `DisplacementControl` 80 步到 4.0）

**不做**：`ForceBeamColumn2D`（力法，下一片）、`PDelta2D`、3D 梁柱、`DispBeamColumn2D` 的分布荷载/质量、
`CircPatch` 部分圆弧（`startAng/endAng`）、`NewtonCotes`/`Radau`/`Trapezoidal` 规则、非棱柱（逐点不同截面）。

---

## 1. 位移法纤维梁柱（`DispBeamColumn2D`）

### 1.1 基本系统（`q = [δ, θ_i', θ_j']`）

与 `ElasticBeamColumn2D`（M2-01）相同的基本系统（`Linear2D` 变换，`c = dx/L, s = dy/L`）：

```
u_local = T · d_global                      （T：6×6，同 M2-01 transform_matrix）
δ    = u_j' − u_i'
ψ    = (v_j' − v_i') / L                    弦转角
θ_i' = θ_i − ψ ,  θ_j' = θ_j − ψ
q    = [δ, θ_i', θ_j'] = A · u_local         （A：3×6）
G    = A · T                                  （3×6：q = G d_global）
```

### 1.2 截面变形沿杆长（Hermite 三次插值）

`ξ = x/L ∈ [0, 1]`（0 = 节点 i，1 = 节点 j）；相对弦的挠度 `v_rel(ξ) = L[θ_i'(ξ − 2ξ² + ξ³) + θ_j'(−ξ² + ξ³)]`：

```
ε0(ξ) = δ / L                                                   （轴向线性插值 → 常应变）
κ(ξ)  = (1/L)[ (6ξ − 4) θ_i' + (6ξ − 2) θ_j' ]                 （= v_rel''）
e(ξ)  = B(ξ) q ,   B(ξ) = [[1/L, 0, 0], [0, (6ξ−4)/L, (6ξ−2)/L]]
```

每个积分点 `k`（`ξ_k, w_k`，`Σ w_k = 1`，`∫_0^L f dx = L Σ_k w_k f(ξ_k)`）：
`e_k = B(ξ_k) q` → `s_k = [N_k, M_k] = section_k.force`，`D_k = section_k.tangent`（2×2）。

### 1.3 基本力 / 基本切线 / 全局装配

```
Q = [N, M_i, M_j] = L · Σ_k w_k B(ξ_k)ᵀ s_k
  N   = Σ_k w_k N_k
  M_i = Σ_k w_k M_k (6ξ_k − 4)
  M_j = Σ_k w_k M_k (6ξ_k − 2)

K_b = L · Σ_k w_k B(ξ_k)ᵀ D_k B(ξ_k)          （3×3）

f_global = Gᵀ Q          （6）
K_global = Gᵀ K_b G      （6×6）
```

- 线性弹性截面（`D = diag(EA, EI)`）→ `Q = [EA/L·δ, (EI/L)(4θ_i' + 2θ_j'), (EI/L)(2θ_i' + 4θ_j')]`、
  `K_b = [[EA/L, 0, 0], [0, 4EI/L, 2EI/L], [0, 2EI/L, 4EI/L]]`（对 Gauss 规则 `n ≥ 2` / Lobatto `n ≥ 3` 精确；
  见 §5 测试）
- 符号核对（M2-01 同款状态）：悬臂 (0,0)-(120,0)，`u_2 = [0, −1.92, −0.024]` → `q = [0, 0.016, −0.008]`；
  弹性截面 `EA = EI = 2000` → `Q = [0, 0.8, 0]`（`Mi = EI/L·(4θ_i' + 2θ_j')`）；截面 `M(ξ) = EI κ(ξ) = −0.8(1−ξ)`；
  `f_global = [0, (M_i+M_j)/L, M_i, 0, −(M_i+M_j)/L, M_j]`
- **位移法状态确定 = 直接代入**（无需内迭代）：`update(ctx)` 读节点 trial 位移 → 各积分点
  `set_trial_deformation(e_k)` → 缓存 `Q, K_b, K_global, f_global, section_forces, section_deformations`；
  `commit_state` / `revert_to_last_commit` / `revert_to_start` 透传各积分点截面（`revert` 同时清缓存）

### 1.4 校验 / 错误

| 情境 | 错误 |
|---|---|
| 模型 `ndm ≠ 2` 或 `ndf ≠ 3`（add 时 / update 时） | `badArgs` |
| `i === j`（构造器）或两节点坐标重合（add 时） | `badArgs` |
| 节点不存在（add 时 → `notFound`；update 时 → `notFound`） | `notFound` |
| `integration` 非 `Legendre`/`Lobatto` 对象（或 `kind` 未知） | `badArgs` |
| `points` 非整数、`< 1` 或超范围（Legendre 1..=5；Lobatto 2..=5） | `badArgs`；NaN/Inf → `nonFinite` |
| `transform` 存在且 `kind ≠ "Linear2D"`：`PDelta2D` | `unimplemented`；其他 → `badArgs` |
| `i`/`j` 不是 `Node` 句柄（facade 检查） | `badArgs` |
| 截面非 `FiberSection` / 空截面 | `badArgs` |
| `sectionForce()` / `sectionDeformation()` 于 Truss / 梁 | `unimplemented` |

---

## 2. 梁积分规则（`Legendre` / `Lobatto`）

`IntegrationRule::{Legendre{points}, Lobatto{points}}` → `[(ξ_k, w_k)]`（`ξ ∈ [0,1]` 升序，`Σ w = 1`）：`[-1,1]` 标准表
`ξ = (x+1)/2`、`w /= 2`。

| 规则 | `n` | 代数精度 | 备注 |
|---|---|---|---|
| Gauss–Legendre | 1..=5 | `2n − 1` | 无端点；默认（`analysis` 省略 `integration` → `Legendre{points:3}`） |
| Gauss–Lobatto | 2..=5 | `2n − 3` | 含 `ξ = 0, 1`（端弯矩最大处） |

标准节点（`[-1,1]`，摘自 Abramowitz & Stegun §25.4 / Bathe §5.5.4）：

| 规则 | n | x | w（[-1,1]） |
|---|---|---|---|
| Legendre | 1 | 0 | 2 |
| Legendre | 2 | ±1/√3 | 1 |
| Legendre | 3 | 0, ±√(3/5) | 8/9, 5/9 |
| Legendre | 4 | ±0.3399810435848563, ±0.8611363115940526 | 0.6521451548625461, 0.3478548451374538 |
| Legendre | 5 | 0, ±0.5384693101056831, ±0.9061798459386640 | 0.5688888888888889, 0.4786286704993665, 0.2369268850561891 |
| Lobatto | 2 | ±1 | 1 |
| Lobatto | 3 | ±1, 0 | 1/3, 4/3 |
| Lobatto | 4 | ±1, ±1/√5 | 1/6, 5/6 |
| Lobatto | 5 | ±1, ±√(3/7), 0 | 1/10, 49/90, 32/45 |

（Lobatto 5 权重：端 1/10、±√(3/7) 49/90、0 → 32/45；映射到 `[0,1]` 再除 2：`1/20, 49/180, 16/45, 49/180, 1/20`。）

- 单测：权重和 = 1、升序、端点、精确度（Legendre `n` 精确到 `2n−1`、Lobatto 精确到 `2n−3`）、已知表值。
- `Lobatto{2}` 是对 `BᵀDB`（二次）**欠积分**的：弹性悬臂 `θ_i` 自刚度 `10EI/L`（非 `4EI/L`）——单测固化。
- 与 OpenSees：`beamIntegration('Legendre'|'Lobatto', tag, secTag, n)`（Python 版 `dispBeamColumn` 只接受该形式）。

---

## 3. `CircPatch`（整圆环形扇区）

几何：`n_circ` 个角扇区 × `n_rad` 个径向环带（`Δθ = 2π/n_circ`，`r₀..r₁` 等分 `[intRad, extRad]`），
每根纤维取**环形扇区精确面积 + 精确形心**：

```
A  = ½ (r₁² − r₀²) Δθ
k  = (2/3)·(r₁³ − r₀³)/(r₁² − r₀²)
y  = yCenter + k · (sin b − sin a)/Δθ
z  = zCenter + k · (cos a − cos b)/Δθ              （a..b = 该扇区角区间）
```

`n_circ·n_rad` 根纤维；`ΣA = π(R² − r_in²)` 精确成立。

**OpenSeesPy 实测**（`Elastic E=1000`，整圆 `r=6`，zeroLengthSection 读柔度）：`ΣA` 与 `ΣA·ŷ²`（参考轴 = 面积形心，ȳ = yCenter）：

| `(nCirc, nRad)` | `ΣA` | `ΣA·ŷ²`（实测） |
|---|---|---|
| (8, 4) | 113.097335529233 | 956.899694632517 |
| (12, 6) | 113.097335529233 | 990.307178458530 |
| (16, 8) | 113.097335529233 | 1002.273029438237 |
| 环形 (8,4) 3..6 | 84.823001646924 | 904.320052747621 |
| (8,4) `yCenter=3` | 同上 | 形心 ȳ=3（中心矩不变 956.899694632517） |

（`σ_yy = E ΣA`；`ΣA·ŷ² = 1/(E·κ)`，`κ` 为纯弯响应。本实现单测 1e-6 内一致；`tests/js/l2_pushover.test.ts`
用 `ZeroLengthSection` + `CircPatch` 端到端复测。）

**错误**：`nCirc < 1` / `nRad < 1` / `intRad < 0` / `extRad ≤ intRad` → `badArgs`；坐标 NaN → `nonFinite`；
`material` 缺失/未知 kind → `badArgs`。部分圆弧（`startAng/endAng`）未支持。

---

## 4. Oracle golden（`L2_pushover.json`）

模型：竖向悬臂柱 (0,0)–(0,100)；节点 1 固支；`ndm=2, ndf=3`；`Linear2D` 变换。
截面（20×20）：`RectPatch 10×1` `[−10,10]²` `Concrete01(−4, −0.002, −0.5, −0.02)` +
上/下 `StraightLayer` 各 3 根 `A=0.8` @ `y=±8, z=−8/0/8` `Steel01(60, 29000, 0.01)`。
单元：`dispBeamColumn`，`beamIntegration {Lobatto|Legendre} 5 pts`（同一截面）。
加载：① 轴压 `Fy = −80`（Constant 序列、`LoadControl 0.0`）；② 侧向参考 `Fx = 1`（Linear 序列）+
`DisplacementControl node 2 dof 1 step 0.05` × 80 步（tip `ux` 到 4.0）；`Newton` + `NormUnbalance 1e-9 30`。

| 量 | Lobatto 5 | Legendre 5 |
|---|---|---|
| 轴压 `uy`（COnstant） | `−4.649535840694268e-03` | 同 |
| 轴压 `R1y` | `+80.0` | 同 |
| 步 1（ux=0.05）`Mi` / `t` | `728.6470503819249` / 同 | `728.1097620416755` |
| 步 10（ux=0.5）`Mi` / `uy` | `3263.440963742075` / `0.0297357139802035` | `3262.532444162891` / `0.0297850574810777` |
| 步 20（ux=1.0）`Mi` / `uy` | `5175.285807161755` / `0.072473689818908` | `5157.556584221024` / `0.0729622863898268` |
| 步 40（ux=2.0）`Mi` / `uy` | `5862.981289507011` / `0.190818076717752` | `5859.229220307504` / `0.190055777218363` |
| 步 80（ux=4.0）`Mi` / `uy` / `rz` | `6058.568493214616` / `0.438293685638565` / `−0.0675692254554312` | `6058.114529268340` / `0.438955441546872` / `−0.0681059685742063` |
| `t`（= 侧向荷载因子 ≈ −R1x） | 步 80：`60.5856849321462` | `60.5811452926834` |
| 每步 Newton 迭代（oracle） | 2–3 | 2–3 |

**对拍结果**（本实现 vs golden，80 步 × 13 量）：

- 最大相对差（按 `max(|golden|, 1)`）：**Lobatto 5.7e-10**、**Legendre 7.6e-10**（都出现于 `Mj ≈ 1e-12` 的近零量；
  其余量 ≤ 该量级）
- `tolerance = {rtol: 1e-6, atol: 1e-9}`（位移控制路径依赖 + 软化段，留裕量）
- **迭代次数不逐点对齐**：本实现 Newton（`‖R‖₂ < tol`，含受控 dof 的 `NormUnbalance`）每步 3–5 次，
  oracle 2–3 次；解一致（上表）—— 收敛判据实现细节不同（不声称与 OpenSees `testIter()` 相同）
- Lobatto 5 vs Legendre 5 的差异（如步 80 `Mi`：6058.57 vs 6058.11，差 0.0075%）说明积分规则确实生效

---

## 5. JS API 摘要

```js
import { Model, Concrete01, Steel01, FiberSection, RectPatch, CircPatch, StraightLayer,
         DispBeamColumn2D, Lobatto, Legendre, ConstantSeries, NewtonRaphson,
         DisplacementControl } from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 0, 100);
n1.fix("all");

const sec = new FiberSection({
  patches: [
    new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 10, nz: 1, material: new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 }) }),
    // 圆截面可选：new CircPatch({ nCirc: 16, nRad: 8, yCenter: 0, zCenter: 0, intRad: 0, extRad: 12, material: ... })
  ],
  layers: [new StraightLayer({ n: 3, area: 0.8, y: 8, z: [-8, 0, 8], material: new Steel01({ Fy: 60, E: 29000, b: 0.01 }) })],
});

const el = m.addElement(new DispBeamColumn2D({
  i: n1, j: n2, section: sec,
  integration: new Lobatto({ points: 5 }),   // 省略 → Legendre({ points: 3 })
  // transform: new Linear2D()              // 仅 Linear2D；PDelta2D → unimplemented
}));

m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: -80 });
m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }) }).run(1);
m.plainPattern().nodalLoad(n2, { fx: 1 });
const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});
const res = a.run(1);
el.basicForce();          // [N, M_i, M_j]
el.basicDeformation();    // [δ, θ_i', θ_j']
el.sectionForce();        // Float64Array(2·nIP) = [N0, M0, N1, M1, …]
el.sectionDeformation();  // Float64Array(2·nIP) = [ε0_0, κ0, …]
```

| 类 | 实现位置 | 说明 |
|---|---|---|
| `Legendre` · `Lobatto` | wasm 类（构造校验 `points`） | getters `points`, `kind`；`new Legendre()` 默认 3 |
| `DispBeamColumn2D` · `CircPatch` | facade 数据类（`build.mjs` shim） | `addElement` 分派到 wasm `addDispBeam2D(i, j, section, integration)`；facade 校验 `i/j instanceof Node`、`transform` kind |
| `FiberSection.patches` | — | 接受 `RectPatch` / `CircPatch` 混合 |

---

## 6. 实现落点

- `feajs-core`：`Element` trait 增 `section_force()` / `section_deformation()`（默认 `None`，M2-04）
- `feajs-materials`：`circ_patch_fibers(n_circ, n_rad, y_center, z_center, r_in, r_out, material)`（`fiber_section.rs`）
- `feajs-elements`：`integration.rs`（`IntegrationRule`）；`disp_beam2d.rs`（`DispBeamColumn2D`；内部 `T`/`A`/`G`/`B`；缓存截面力/变形/切线）
- `feajs-api::Session`：`add_disp_beam2d(i, j, section, rule)`、`section_force(tag)`、`section_deformation(tag)`；导出 `IntegrationRule`
- `feajs-wasm`：类 `Legendre` / `Lobatto`；`Model.addDispBeam2D`；`ElementRef.sectionForce()/sectionDeformation()`；
  `parse_fiber_section` 增 `CircPatch` 分支；`parse_integration`（`null` → `Legendre{3}`）
- `packages/fea.js`：facade 类 `CircPatch` / `DispBeamColumn2D`；`addElement` 分派；d.ts 增类型

---

## 7. 测试与验收

| 层 | 内容 |
|---|---|
| Rust `feajs-elements::integration` | 4：权重和/升序/端点 · Legendre 精确度 · Lobatto 精确度 · 已知表值 · 非法 points |
| Rust `feajs-elements::disp_beam2d` | 6：弹性刚度 = Euler–Bernoulli（Legendre 2/3/5、Lobatto 3/4/5，水平+斜梁）· Lobatto 2 欠积分值 · 悬臂状态 + `basicForce/basicDeformation/sectionForce/sectionDeformation` · Steel01 轴拉状态与 revert 回滚 · 错误（i==j / 规则 / 零长度 / ndm-ndf / 缺节点）· `clone_box` 独立 |
| Rust `feajs-materials::fiber_section` | +1 `circ_patch_matches_opensees_moments`（OpenSees 实测 ΣA/ΣAŷ² 三种网格 + 环形 + 偏心 + 错误） |
| Rust `crates/feajs-api/tests/l2_pushover.rs` | 3：Lobatto 5 全 golden · Legendre 5 全 golden · `sectionForce`/`sectionDeformation` 积分一致性 + `unimplemented`/`notFound`/`badArgs` |
| JS `tests/js/l2_pushover.test.ts` | 6：Lobatto golden · Legendre golden · 截面查询一致性 · CircPatch(ZLS) 对 OpenSees 柔度 · 构造/addElement 校验（transform/integration/section/Node/零长度/ndf）· CircPatch 错误 |
| 示例 | `examples/pushover_column.js`（Lobatto 5；输出进 `examples/README.md`） |
| 文档 | 本 spec · `guide/{api-elements,api-analysis?,examples,README}` · `examples/README.md` · `docs/00` · README · ADR-0004 |

**Gate**：以上全绿 + clippy `-D warnings` + `pnpm test` + example 可跑；pushover 对 oracle ≤1e-6（实测 7.6e-10）。
