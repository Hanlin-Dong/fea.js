# M4-03 · `ShellMITC4` + `ElasticMembranePlateSection` + `rigidDiaphragm` + Example 7.1（3D 壳）+ 壳剪力墙

> 状态：**实现完成（2026-12-21）** —— M4 第 3 片（`docs/00-开发路径.md` §3g）。
> 依赖：M4-01（`stress()/strain()` / `EleLoad` 机制）、M4-02（3D `surfaceLoad` 索引约定）、M2（Newton/静态分析集成）。
> 公式出处：Bathe & Dvorkin, *International Journal for Numerical Methods in Engineering*
> 21(2):367–383 (1985)（MITC4 协变横向剪应变 tying）；Bathe, *Finite Element Procedures* (1996)
> §5.3/§5.4（板壳、Mindlin–Reissner、横向剪切修正、钻转稳定化概念）；Cook, Malkus, Plesha &
> Witt, *Concepts and Applications of Finite Element Analysis*, 4th ed. (2002) §6/§11（膜/板
> 本构、等参映射、patch test）；刚性隔板小转动主从运动学为结构力学标准刚体运动学公式。
> clean-room：以上述教材/论文公式独立实现；OpenSees 3.8 仅作**黑盒对拍**（逐列刚度提取、
> 位移/反力/单元力比较），不复制、不逐行翻译其源码。
> **命名口径（M4-03 审查修订）**：矩形/平行四边形上本单元与标准 Bathe–Dvorkin MITC4（Gauss 点 `M = J⁻¹`）一致；
> 一般**畸变四边形**采用 **OpenSees 3.8 兼容的 `M` 变体**（中心 Jacobian 行方向 + Gauss 点切向模长缩放，见 §3.3），
> 与标准 `J⁻¹` 不同（例：distorted 几何 `K22 = 28.269991942203756` vs 标准 `J⁻¹` `26.357661873240506`，**+7.255%**；
> 单测 `distorted_quad_uses_opensees_compatible_variant_not_gauss_j_inv` 锁定）；golden 与逐列刚度对拍以 OpenSees 3.8 为准，
> **不提供**独立的标准 `J⁻¹` 模式（列入非目标）。
> 验证：`tests/golden/L4_shell.json`（oracle openseespy 3.8.0，dev-only；8 case）；探针
> `oracle/probes/probe_shell_mitc4.py`（7 几何完整 24×24 刚度 + eleResponse + 隔板处理器对比）。

---

## 1. 目标 / 非目标

**目标**

- 壳截面 `ElasticMembranePlateSection`（`{ E, nu, h }`）：
  - Rust `feajs-elements::shell_section::ElasticMembranePlateSection`（`feajs-api` 重导出）；
    `E > 0`、`-1 < ν < 0.5`、`h > 0`；NaN/Inf → `nonFinite`；越界 → `badArgs`；getters、`Clone`、`PartialEq`。
  - wasm 类 `new ElasticMembranePlateSection({ E, nu, h })`（白名单键；getter `kind = "ElasticMembranePlateSection"`、`E`、`nu`、`h`）。
- 4 节点 MITC4 平壳 `ShellMITC4`（`ndm = 3, ndf = 6`；每节点 `[ux,uy,uz,rx,ry,rz]`）：
  - 膜（平面应力）+ Mindlin–Reissner 板弯曲 + MITC4 假定横向剪应变（2×2 Gauss）+ 钻转稳定化；
  - 局部正交右手系、翘曲四边形平均平面投影；
  - `stress()/strain()` 自定 4 GP × 6 广义量（见 §3.4）；
  - `body_force_load` / `surface_load`（整面 `edge/face = 1`；`∫Nᵀ b h dA` / `∫Nᵀ t dA`，仅平动 dof）；
  - `Session::add_shell_mitc4(nodes: [Tag;4], section)`；wasm `ShellMITC4` 规格对象
    `new ShellMITC4({ nodes: [n1..n4], section })`；`Model.addShellMITC4`；facade `addElement` 分派；d.ts。
- 刚性隔板约束 `Model.rigidDiaphragm({ direction, master, nodes })`（**仅静力**）：
  - `direction` = `1|2|3` 或 `"x"|"y"|"z"`（平面法向轴：1 = yz 平面、2 = xz 平面、3 = xy 平面）；
  - 小转动主从运动学（§3.6）；同平面校验；多隔板、主节点部分固定；约束反力与平衡一致；
  - 静力 LoadControl（`Linear` / `NewtonRaphson` / `ModifiedNewton`）通过主从变换求解；
    `reactions()` 保留全部 dof 的 `f_int − P`（固定 dof 为支座反力，从 dof 为约束力）；
  - 失败回滚到上一收敛步；`systemMatrix()` 仍返回未凝聚完整 `K`（文档写明）。
- Example 7.1（OpenSees primer 风格 3D 曲面壳屋顶：8×2 网格，27 节点 / 16 单元，5 步线性）
  与壳剪力墙（`ShellMITC4` + `rigidDiaphragm`）对拍；以及板弯曲、膜 patch、竖直/倾斜壳、
  整面面力/体荷载、畸变与翘曲单壳共 8 个 golden case。
- Rust/JS 测试、oracle 探针与 golden、示例、spec 与双轨文档（`docs/` 开发向、`site/` 用户向）。

**非目标**

- 不做几何/材料非线性、大变形、壳单元质量（`rho` 不进入 `ElasticMembranePlateSection`；OpenSees 3.8
  `ElasticMembranePlateSection` 的 `rho` 参数不实现）或阻尼；不跟随 OpenSees 壳 `damping`。
- 不做动力时程中的刚性隔板：`transient` 遇隔板明确返回 `unimplemented`；隔板 `DisplacementControl`
  同样 `unimplemented`（留给后续切片）。
- 不做 OpenSees `ShellMITC4` 的 `eleResponse('stress'|'strain')` 兼容（OpenSees 3.8 对壳返回空，见 §4）；
  fea.js 的 `stress()/strain()` 为自洽定义，由 Rust/JS 单测锁定。
- 不做 `ShellNLDKGQ` / 几何非线性壳 / 多层壳；不实现 `el.load(opts)` 糖（仅 `pattern.eleLoad(elRef, opts)`）。
- 不做翘曲四边形的高阶曲面修正或非平面缺陷理论：按平均平面投影（与 OpenSees 3.8 黑盒刚度一致），
  文档如实说明翘曲几何在刚体转动下有少量投影伪应变能。
- 不做 `rigidDiaphragm` 的 OpenSees `Plain` 处理器警告兼容（OpenSees `Plain` 忽略约束；fea.js
  始终使用主从变换），不做 `equalDOF` / 一般 MPC / 三节点以上主节点。
- 不提供标准 MITC4（Gauss 点 `M = J⁻¹`）的独立模式/选项：畸变四边形默认即 OpenSees 3.8 兼容变体
  （矩形/平行四边形下二者一致；差异量化见 §3.3/§4/§6）；如后续需要，可加显式选项并补畸变常剪切 patch 测试。

## 2. API

```js
import {
  Model, ElasticMembranePlateSection, ShellMITC4, ConstantSeries, LinearSeries,
} from "fea.js";

const m = new Model({ ndm: 3, ndf: 6 });

// 壳截面（可复用）
const sec = new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
sec.E; sec.nu; sec.h; sec.kind; // "ElasticMembranePlateSection"

// 4 节点平壳（节点 CCW；模型必须 ndm=3, ndf=6）
const n1 = m.addNode(1, -20, 0, 0);
const n2 = m.addNode(2, -15.625, 4.375, 5);
const n3 = m.addNode(3, -12.5, 7.5, 10);
const n4 = m.addNode(4, -10.625, 9.375, 15);
const e = m.addElement(new ShellMITC4({ nodes: [n1, n2, n3, n4], section: sec }));
// 等价：m.addShellMITC4(new ShellMITC4({ nodes, section: sec }))

e.stress();   // Float64Array(24)：4 GP × [N11, N22, N12, M11, M22, M12]
e.strain();   // Float64Array(24)：4 GP × [ε11, ε22, γ12, κ11, κ22, κ12]
e.force();    // Float64Array(24)：全局节点力 K d

// 壳 eleLoad（3D 壳：整面面力可省略 edge/face，默认整面 1）
const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
p.eleLoad(e, { type: "bodyForce", values: [0, 0, -1] });          // 单位体积力 → h·∫Nᵀ b dA
p.eleLoad(e, { type: "surfaceLoad", values: [1, 0, 0] });        // 等价 face: 1 → ∫Nᵀ t dA
p.eleLoad(e, { type: "surfaceLoad", face: 1, values: [1, 0, 0] }); // 显式整面 1（与上等价）

// 刚性隔板（仅静力；direction = 平面法向轴 1|2|3 或 "x"|"y"|"z"）
m.rigidDiaphragm({ direction: 2, master: n8, nodes: [n7, n9] }); // xz 平面：约束 ux/uz/ry
```

| 入口 | 说明 |
|---|---|
| `new ElasticMembranePlateSection({ E, nu, h })` | 白名单键；`E`/`nu`/`h` 必需且为有限数（缺键/非数 → `badArgs`；NaN/Inf → `nonFinite`）；`E ≤ 0`、`nu ∉ (-1, 0.5)`、`h ≤ 0` → `badArgs`；getter `E`、`nu`、`h`、`kind` |
| `new ShellMITC4({ nodes, section })` | 白名单键；`nodes`：长度 4 的真实 `Node` 句柄数组（`instanceof` 注册类 + 原型 getter 取 `tag`；拒 `{ __wbg_ptr: 1, … }` 鸭子对象/Proxy 伪造属性）；`section`：真实 `ElasticMembranePlateSection` 实例（`instanceof` 注册类 + 原型 getter 取 `E/nu/h`；拒鸭子对象/Proxy 伪造 E）；getter `kind = "ShellMITC4"` |
| `m.addShellMITC4(spec)` / `m.addElement(spec)` | facade 均分派到 wasm `addShellMITC4`；`addElement` 对非 `ShellMITC4` 实例（含伪造 `{kind:"ShellMITC4"}`）抛 `FeaError("badArgs")`；模型须 `ndm=3, ndf=6`（否则 `badArgs`）；节点不存在 → `notFound`；tag 重复 / 非有限坐标 / 几何非法（投影 Jacobian 非正：自交、凹、退化）→ `badArgs`；成功返回 `ElementRef`；d.ts 同时声明 `addElement(...| ShellMITC4)` 与 `addShellMITC4(el: ShellMITC4)` |
| `p.eleLoad(el, { type: "bodyForce", values })` | `values` 长度 3、有限（NaN/Inf → `nonFinite`；缺/多 → `badArgs`）；`bodyForce` 带 `face`/`edge` → `badArgs`；非壳/连续体单元不支持 → `unimplemented` |
| `p.eleLoad(el, { type: "surfaceLoad", face? | edge?, values })` | 3D `Brick`/`SSPbrick` 仍必须给面号 1..6，`Brick` 用 `face`、`SSPbrick` 用 `edge`（M4-02 行为不变）；`ShellMITC4` 可给 `face/edge = 1` 或两者都省略（默认整面 1）；两者同时给出 → `badArgs`；壳 `face/edge ≠ 1` 或 `< 1` → `badArgs`；`values` 长度 3、有限（→ `nonFinite`） |
| `m.rigidDiaphragm({ direction, master, nodes })` | 白名单键；`direction` 数值须为整数 1/2/3（0/4/小数 → `badArgs`；NaN/Inf → `nonFinite`）或字符串 `"x"|"y"|"z"`（其他 → `badArgs`）；`master` 真实 `Node` 句柄（`instanceof` 注册类 + 原型 getter，拒鸭子对象）；`nodes` 非空 `Node[]`（同样校验）；模型须 `ndm=3, ndf=6`（否则 `badArgs`）；master 不存在/从节点不存在 → `notFound`；master 混入从节点、重复从节点、跨隔板重复从节点、非共面（沿法向坐标差 > `1e-9·max(1, 尺度)`，报错含 `plane`）→ `badArgs` |
| `m.analysis("static", …)` 返回 `Analysis` | 失败（如从节点受约束 dof 被固定、隔板与约束冲突）→ `badArgs` / 求解错误；`transient` 遇隔板 → `unimplemented`（消息含 `rigidDiaphragm`）；`DisplacementControl` 遇隔板 → `unimplemented`（消息含 `DisplacementControl`） |

Rust 面：

- `feajs-elements::shell_section::ElasticMembranePlateSection::{new, e, nu, h, shear_modulus, membrane_matrix, bending_matrix, shear_stiffness, drilling_stiffness}`；`feajs-elements::{ShellMitc4, check_shell_geometry}`；`feajs-api` 重导出 `ShellMitc4`、`ElasticMembranePlateSection`。
- `feajs-elements::ShellMitc4::{new(tag, nodes, section, ndm, ndf), nodes, section, ...}`（实现 `Element`）。
- `feajs-core::Domain::{add_diaphragm(direction, master, slaves), diaphragms}`；`feajs-core::Diaphragm`；
  `Session::{add_shell_mitc4(nodes, section), rigid_diaphragm(direction, master, slaves)}`。
- `feajs-analysis::static_analysis`：隔板主从变换 `K_r = Tᵀ K T`、`P_r = Tᵀ P`；`run_static_step` / `run_newton_step`
  分派到带隔板路径；`run_disp_ctrl_step` / `TransientContext::new` 遇隔板返回 `unimplemented`。
- wasm：类 `ElasticMembranePlateSection`、`ShellMITC4`；`Model.addShellMITC4`、`Model.rigidDiaphragm`；`PlainPattern.eleLoad` 对壳面力可省略 `edge/face`；内部导出 `__feajsRegisterClass(name, ctor)` 供 facade 登记构造器（`instanceof` 校验）。**直接 import `dist/wasm-node|wasm-web/feajs_wasm.js` 而不经 `fea.js` facade 时未登记 → 所有 Node/截面句柄被拒**（文档/指南写明；JS 层非安全边界，Proxy 谎报 `__wbg_ptr` 仍属 wasm-bindgen 固有风险）。
- facade `packages/fea.js/scripts/build.mjs`：导出新类、`addElement` 分派（ShellMITC4 先 `instanceof` → `FeaError("badArgs")`）、node 入口加载即 / web 入口 `init()` 后调用 `__feajsRegisterClass("Node"|"ElasticMembranePlateSection", ctor)`、d.ts（`ElasticMembranePlateSection`、`ShellMITC4`、`Model.rigidDiaphragm`、`addElement` 联合类型 + `addShellMITC4(el: ShellMITC4)`）。

## 3. 公式

### 3.1 节点顺序、局部坐标系与几何校验

- 未知量：每节点全局 `[ux,uy,uz,rx,ry,rz]`，变换到局部 `[u,v,w,θx,θy,θz]`（`T = diag(R,R)` 每节点）。
- 局部右手正交基（4 节点全局坐标 `p1..p4`）：`d13 = p3−p1`、`d24 = p4−p2`，
  `ez = normalize(d13 × d24)`；`ex = normalize((p2−p1) − ((p2−p1)·ez) ez)`；`ey = ez × ex`。
- 局部投影坐标相对节点 1：`(x_a, y_a) = ((p_a−p1)·ex, (p_a−p1)·ey)`；翘曲四边形忽略节点局部 z 偏移
  （投影到过节点 1、法向 `ez` 的平均平面；`ez` 由两条对角线叉积确定）。
- 节点顺序约定：从局部 `+z` 看 1-2-3-4 为逆时针。由于局部 `+z` 由 `d13×d24` 定义，对凸四边形该约定
  自动满足；将节点顺序循环反向会把局部 `+z` 翻向壳面另一侧（物理上同一壳面的另一面，与 OpenSees 3.8
  相同，不报错）。**投影 Jacobian 校验**实际拒绝：自交（蝶形，对角线叉积为零 → 退化）、凹四边形
  （角点 `detJ ≤ 0`）、共线/零面积/零边（`badArgs`）。
- 校验点：4 角点 + 4 Gauss 点 `detJ > 0`（`detJ` 对双线性投影映射为 `ξ,η` 的仿射函数；仍采用
  采样校验，**不声称**保证任意内部点；与 M4-02 的诚实边界一致）。`detJ = det[[x_,ξ, y_,ξ],[x_,η, y_,η]]`。

### 3.2 截面本构（`ElasticMembranePlateSection`）

`G = E / (2(1+ν))`：

```
C_m = E h/(1−ν²)  · [[1, ν, 0], [ν, 1, 0], [0, 0, (1−ν)/2]]    （膜：N = C_m ε_m）
D_b = E h³/(12(1−ν²)) · [[1, ν, 0], [ν, 1, 0], [0, 0, (1−ν)/2]] （弯：M = D_b κ）
C_s = (5/6) G h                                               （横向剪切：Q = C_s γ）
G h                                                           （钻转稳定化系数）
```

### 3.3 `ShellMITC4` 应变、刚度与抗力

应变（局部坐标；`γ12 = u_,y + v_,x` 工程剪应变）：

```
ε_m = [u_,x, v_,y, u_,y + v_,x]ᵀ
κ   = [θy_,x, −θx_,y, θy_,y − θx_,x]ᵀ
γ   = [w_,x + θy, w_,y − θx]ᵀ
δ   = θz + ½ u_,y − ½ v_,x                     （钻转稳定化）
```

- **膜 B**（3×24）：`Bm[0,a]=N_a,x`、`Bm[1,a]=N_a,y`、`Bm[2,a]=N_a,y`、`Bm[2,a+1]=N_a,x`（局部 dof 布局 `a·6+[0..5]` = `[u,v,w,θx,θy,θz]`）。
- **弯 B**（3×24）：`Bb[0,a+4]=N_a,x`、`Bb[1,a+3]=−N_a,y`、`Bb[2,a+4]=N_a,y`、`Bb[2,a+3]=−N_a,x`。
- **钻转 B**（24）：`Bd[a]=½ N_a,y`、`Bd[a+1]=−½ N_a,x`、`Bd[a+5]=N_a`；能量 `½ G h ∫ δ² dA`。
  单位正方形（`E=1000, ν=0.3, h=0.1`）仅节点 1 的局部 `θz` 自由时 `K_{θzθz} = G h A/9 = 4.273504273504273`，
  与 OpenSees 3.8 逐列提取一致。
- **MITC4 横向剪切**（Bathe & Dvorkin 1985）：在边中点 tying 点
  `A(0,−1)`、`C(0,1)` 计算协变剪应变 `γ_ξz = w_,ξ + x_,ξ θy − y_,ξ θx`，
  在 `D(−1,0)`、`B(1,0)` 计算协变剪应变 `γ_ηz = w_,η + x_,η θy − y_,η θx`；Gauss 点 `(ξ,η)` 处插值
  `γ_ξz(ξ,η) = ½(1−η) γ_ξz^A + ½(1+η) γ_ξz^C`、
  `γ_ηz(ξ,η) = ½(1−ξ) γ_ηz^D + ½(1+ξ) γ_ηz^B`。
  变换到局部笛卡尔 `[γ_xz, γ_yz] = M [γ_ξz, γ_ηz]`。平行四边形上 `M = J⁻¹`（行/列按
  `J = [[x_,ξ, y_,ξ],[x_,η, y_,η]]` 排布）；畸变（非平行四边形）四边形上，纯 `J⁻¹` 与 OpenSees 3.8
  黑盒刚度有量级 ~2.7 的偏差。以黑盒逐列刚度对拍标定的实现形式为：取中心 Jacobian 的两行
  `a_ξ⁰, a_η⁰`（`J(0,0)` 的行）与 Gauss 点行 `a_ξ, a_η`，按模长缩放中心方向
  `ã_ξ = (‖a_ξ‖/‖a_ξ⁰‖) a_ξ⁰`、`ã_η = (‖a_η‖/‖a_η⁰‖) a_η⁰`，令
  `M = (1/detJ) [[ã_η,y, −ã_ξ,y], [−ã_η,x, ã_ξ,x]]`（即用 `[ã_ξ; ã_η]` 作有效 Jacobian 的逆）；
  7 种几何（unit/rect2x1/tilt/vertical/distorted/warped/shear_para）与 OpenSees 提取刚度逐元一致
  （探针最大相对差 `1.676e-14`，见 §4）。
  **口径提示**：该 `M` 是「OpenSees 3.8 兼容变体」，**不是**标准 MITC4 在 Gauss 点的 `J⁻¹`：
  矩形/平行四边形二者重合；对 `distorted` 几何（`[(0,0,0),(2,0,0),(1.5,1,0),(0.2,0.8,0)]`）标准 `J⁻¹`
  的 `K22 = 26.357661873240506`，本实现/OpenSees 为 `28.269991942203756`（+7.255%；`max|M·J−I| = 0.2283`
  于 4 个 Gauss 点）；单测 `distorted_quad_uses_opensees_compatible_variant_not_gauss_j_inv` 锁定。
- 刚度与抗力（2×2 Gauss 权重 1；GP 顺序 `(−,−),(+,−),(+,+),(−,+)`）：
  `K_l = Σ_gp detJ_gp (Bmᵀ C_m Bm + Bbᵀ D_b Bb + Bsᵀ C_s I₂ Bs + Bdᵀ (G h) Bd)`；
  `f_l = Σ_gp detJ_gp (Bmᵀ N + Bbᵀ M + Bsᵀ Q + Bdᵀ q_d)`；
  全局 `K = T K_l Tᵀ`、`f = T f_l`（`T = diag(R,R)`）。
- `force()` = `K d`（线性弹性；不含单元荷载项）；`Clone` / `commit_state` / `revert_to_last_commit` 完整。

### 3.4 `stress()/strain()` 定义（自洽，因 OpenSees 3.8 返回空）

4 个 2×2 Gauss 点依次展平（每点 6 元，共 24 元；局部坐标轴）：

- `strain()`：`[ε11, ε22, γ12, κ11, κ22, κ12]`（膜应变 + 板曲率；`γ12 = ∂u/∂y + ∂v/∂x` 工程剪应变）；
- `stress()`：`[N11, N22, N12, M11, M22, M12]`（膜内力合力 `N = C_m ε_m` 与弯矩合力 `M = D_b κ`，
  每单位长度）。
- 说明：横向剪力 `Q` 与钻转稳定化内力不包含在 `stress()` 中（OpenSees 3.8 `eleResponse('stress'|'strain')`
  为空，不能作为对拍 oracle）；由膜/弯 patch 解析解与单测锁定（`shell_membrane_patch`、`membrane_patch_exact_linear_field_and_stress`）。
- 未求解前为 24 个 0；非壳单元调用 → `unimplemented`。

### 3.5 壳 bodyForce / surfaceLoad

- `body_force_load`：`f_a = h Σ_gp detJ_gp N_a(ξ_gp,η_gp) b`（`b` 为全局单位体积力，2×2 Gauss，仅平动 dof；
  矩形/平行四边形精确等于 `h·A/4·b` 分给每节点）。
- `surface_load`（整面，`edge/face = 1`）：`f_a = Σ_gp detJ_gp N_a t̄`（`t̄` 为全局单位面积力，仅平动 dof；
  矩形/平行四边形精确等于 `A/4·t̄`）。
- 与 OpenSees 对拍：OpenSees 3.8 无 3D 壳体/面荷载构造参数；golden 的 `shell_surface_or_body_load`
  在 OpenSees 侧按闭式等价节点力施加，fea.js 侧走 `eleLoad`，二者位移/反力/forces 对拍。该 golden 对
  eleLoad 的“独立 oracle”仅覆盖等价节点力层面（诚实说明，同 M4-02）。

### 3.6 `rigidDiaphragm` 约束公式与主从变换

小转动运动学（`dir` = 平面法向轴；1=x 即 yz 平面，2=y 即 xz 平面，3=z 即 xy 平面）；对每个 slave `s`，
master `m`，坐标差 `dx = x_s−x_m` 等：

- `dir=1`（yz 平面）：`uy_s = uy_m − dz·rx_m`、`uz_s = uz_m + dy·rx_m`、`rx_s = rx_m`；
- `dir=2`（xz 平面）：`ux_s = ux_m + dz·ry_m`、`uz_s = uz_m − dx·ry_m`、`ry_s = ry_m`；
- `dir=3`（xy 平面）：`ux_s = ux_m − dy·rz_m`、`uy_s = uy_m + dx·rz_m`、`rz_s = rz_m`。

其余 dof（法向平动 + 面内两个转动 + 绕法向转动已在上面）自由。主节点自身所有 dof 保持自由（可被用户
`fix` 部分固定，此时从节点对应线性组合中的该主 dof 视为 0）。

实现（`feajs-analysis::diaphragm`）：

- `Domain` 保存 `diaphragms: Vec<Diaphragm>`（`axis: 0..=2`, `master`, `slaves`）；`add_diaphragm` 校验：
  模型 `ndm=3, ndf=6`、方向 1..=3、非空、master/从节点存在且坐标 ≥3 维、master ∉ slaves、slaves 去重、
  跨隔板不重复、所有从节点与 master 沿法向坐标相等（容差 `1e-9 · max(1, 坐标尺度)`，报错消息含 `plane`）。
- 求解前构造稀疏主从变换 `u_full = T u_r`（`rows[g]` 为 `(retained_index, coeff)` 列表）：
  - 固定 dof 行空；从 dof 行为主节点 1~2 个 dof 的线性组合（如上）；其余自由 dof 各自一个 retained 列；
  - 从节点若又是其他隔板的主节点则递归展开（支持多层/主从链，带环检测 → `badArgs`）；
  - 从节点被隔板约束的 dof 同时被 `fix` → `badArgs`（冲突约束）；同一从 dof 被两个隔板声明 → `badArgs`。
- 静力一步：装配完整 `K`、`P`，投影 `K_r = Tᵀ K T`、`P_r = Tᵀ P`，解 `K_r u_r = P_r`，
  `u = T u_r`；`reactions()` 在全部 dof 写 `f_int − P`（固定 dof = 支座反力；从 dof = 约束反力；
  主节点对应 dof 为从节点约束力之和，与从节点约束力自平衡——与 OpenSees 3.8 的 `nodeReaction` 一致；
  其余自由 dof ≈ 0；总反力和 = −总外载）。`systemMatrix()` 仍返回未凝聚的完整
  `n×n` `K`（`n = 节点数 × 6`），文档与测试均已标明。
- Newton / ModifiedNewton（审查修订后与无隔板路径同构）：每轮装配 `Tᵀ K_t T`、`Tᵀ(P − f_int)`，
  **先解** `K_r Δu_r = Tᵀ(P − f_int)` 并更新 `u ← u + T Δu_r`，再判 `‖Δu‖₂ < tol`（`NormDispIncr`；
  线性弹性步 = 2 次迭代；不会在求解前按力残差早退——极小荷载仍给出非零位移且 `iterations = [1]`）；
  收敛后重装 `f_int` 写反力并提交；`iterations` / `norms` 语义与无隔板一致；不收敛/奇异回滚到上一收敛步
  （`revert_to_last_commit`）；ModifiedNewton 首迭代投影切线后复用）。
- 不支持路径：`TransientContext::new` 遇 `domain.diaphragms` 非空 → `unimplemented`；
  `run_disp_ctrl_step` 遇隔板 → `unimplemented`。`Plain` 约束处理器概念不适用（fea.js 始终变换）。

### 3.7 与 OpenSees `rigidDiaphragm` 的对照

- OpenSees 3.8 `ops.rigidDiaphragm(dir, masterTag, *slaveTags)`：`dir` 1/2/3 与上述平面法向一致；
  必须为 Python varargs（传数组会报 `OpenSeesError`）；`Plain` 处理器警告并忽略约束，`Transformation`
  与 `Lagrange` 结果一致（探针：2×2 壳墙 `max|Δu| = 2.0e-13`、`max|ΔR| = 4.1e-14`）。
- 剪力墙 `shell_wall_diaphragm` golden 与 fea.js 全字段（u/reactions/forces）对拍通过；约束关系逐 dof
  与 §3.6 公式一致（分歧 < 1e-10）；反力总和 = −总外载。

## 4. 与 OpenSees 3.8 黑盒对拍结果

探针 `oracle/probes/probe_shell_mitc4.py`（`oracle/.venv` + 构建后的 `fea.js`；每列独立子进程）：

| 项目 | 结果 |
|---|---|
| 逐列提取（单位正方形 `E=1000, ν=0.3, h=0.1`） | `K00 = 52.65567765567765`，`K22 = 21.367521367521366`，`K55 = 4.273504273504273 = G h A/9`，对称误差 `3.6e-15` |
| `rect2x1` / `tilt` / `vertical` / `distorted` / `warped` / `shear_para` | 对称误差 ≤ `2.1e-14`；`K55` 分别 `8.5470085470085` / `8.6197218623193` / `5.4082722832723` / `6.6239316239316` / `6.6683309055781` / `8.5470085470085` |
| **`fea.js systemMatrix()` vs 提取完整 24×24 K（7 几何逐元）** | **最大相对差 `1.676e-14`**（≤ 1e-10 目标；各几何 `2.6e-15`–`1.7e-14`） |
| 剪切因子 | `5/6` 匹配；用 `1.0` 时规则几何刚度误差 ~4.27（已由对拍排除） |
| 刚体模态 | 平面几何 6 模态零能（`< 1e-8`）；`warped` 仅 3 平动零能（绕轴刚体转动因翘曲投影有非零能量，与 OpenSees 一致） |
| `eleResponse` 长度 | `forces = 24`；`stress = 0`；`strain = 0`（OpenSees 3.8 壳未实现 → golden 不含 stress/strain） |
| `rigidDiaphragm` 处理器 | `Transformation` vs `Lagrange`：`max|Δu| = 2.00e-13`、`max|ΔR| = 4.10e-14`；dir=2 运动学与 §3.6 一致 |
| 畸变四边形 vs 标准 MITC4 | 本实现 `K22 = 28.269991942203756`（= OpenSees 3.8）；同几何 Gauss 点标准 `M = J⁻¹` 参考 `K22 = 26.357661873240506`（`+7.255%`）；`max|M·J−I| = 0.228327`（4 GP）——量化区分「OpenSees 兼容变体」与标准 MITC4（§3.3/§6） |
| 隔板 Newton 迭代语义（审查修订） | 线性弹性步 `iterations = [2]`、最终 `‖Δu‖₂ < 1e-10`；极小荷载 `fx = 1e-12` → `iterations = [1]` 且位移与 `Linear` 一致（非零，~2.4e-14），不再求解前早退 |

Golden `tests/golden/L4_shell.json`（oracle `openseespy 3.8.0`，`tolerance = {rtol: 1e-9, atol: 1e-12}`，
8 case；字段：`ndm/ndf/E/nu/h/element_type/nodes/elements/fix/nodal_loads/ele_loads/diaphragms/series/steps/u/reactions/forces`）：

| case | 模型要点 | 对拍字段 |
|---|---|---|
| `example7_1` | 3D 曲面壳屋顶（primer Example 7.1：`block2D 8 2`，27 节点 / 16 `ShellMITC4`，E=3000, ν=0.25, h=1.175；z=0/40 边固定 `{ux,uy,uz,ry,rz}`；节点 5/14/23 荷载 fy=−0.25/−0.5/−0.25；`Linear` 5 步） | u / reactions / forces |
| `shell_plate_bending` | 2×1 悬臂板（[0,2]×[0,1]，左边界固支，端部 z 向 −0.5+−0.5） | u / reactions / forces |
| `shell_membrane_patch` | 2×2 网格 [0,2]×[0,1] 单轴拉伸 patch（σ0=5，右边界一致节点力），线性位移场精确 | u / reactions / forces |
| `shell_inclined_or_vertical` | 竖直 2×2 壳墙（xz 平面），底边固定，顶部面内 fx + 面外 fy 节点荷载 | u / reactions / forces |
| `shell_surface_or_body_load` | 单位正方形单壳，左边固支，`bodyForce (0,0,−1)` + 整面 `surfaceLoad (1,0,0)`（OpenSees 侧闭式等价节点力） | u / reactions / forces |
| `shell_wall_diaphragm` | 竖直 2×2 壳剪力墙 + `rigidDiaphragm(dir=2, master=8, nodes=[7,9])`，节点 9 fx=1、节点 7 fy=−0.3 | u / reactions / forces |
| `shell_distorted` | 单畸变平面四边形 `[(0,0),(2,0),(1.5,1),(0.2,0.8)]`，节点 1 固支，节点 2/3/4 六分量荷载 | u / reactions / forces |
| `shell_warped` | 单翘曲四边形（z 偏移 ±0.15），节点 1 固支，节点 2/3 六分量荷载 | u / reactions / forces |

说明：`sample_force_elload` 等 eleLoad case 的 OpenSees 侧以等价节点力施加（§3.5）；`forces` 为
OpenSees `eleResponse('forces')` 24 元，fea.js `el.force()` 对拍。Ex 7.1 关键值：节点 14 `uy =
−0.016153506708064674`，节点 5 `ux = −0.0001162605` / `rz = −0.0001596382`，总反力 5 步后 `[0, 5, 0,
0, 0, 0]`。

## 5. 测试清单

- Rust 单元（`feajs-elements`）：
  - `shell_section::tests`：验证/getters/矩阵/剪切/钻转/Clone/错误码（`nonFinite` / `badArgs`）。
  - `shell_mitc4::tests`（6）：截面与构造错误；几何校验（bowtie/共线/凹/畸变/竖直/翘曲）；单位正方形/矩形/倾斜/竖直/
    畸变/翘曲/剪切平行四边形刚度关键元对拍；对称/6 刚体模态（平面）与平动模态（翘曲）；膜/弯解耦；
    **`distorted_quad_uses_opensees_compatible_variant_not_gauss_j_inv`**（畸变几何 K22 28.26999 vs 标准 `J⁻¹` 26.35766，锁定 +7.255% 口径）；
    `stress()/strain()` 长度与数值；`body_force_load`/`surface_load` 等价节点力与错误码；Clone/commit/revert。
- Rust 集成（`crates/feajs-api/tests/l4_shell.rs`，12 tests）：golden 8 case 全字段；Ex 7.1 关键值与反力平衡；
  patch 精确解 + 应力/应变；OpenSees 提取刚度采样元 + 6 刚体模态（warped 仅平动）；surface/body eleLoad 与
  显式节点荷载一致 + 错误码；三方向隔板约束关系 + 多层隔板；剪力墙全 K 残差 `R = K u − P` + 主节点部分固定；
  隔板错误码/`transient`/`DisplacementControl` 未实现；壳构造/几何错误 + `K u = force` / `R = force − P`；
  **`diaphragm_newton_norm_disp_semantics_and_tiny_load`**（线性步 `iterations=[2]`、极小荷载 `[1]` 非零）；
  **`diaphragm_chain_slave_as_master_matches_single_diaphragm`**（`8←7←9` 链递归 = 单隔板；环 → `badArgs`）；
  **`transient_context_new_rejects_diaphragm_directly`**（直接 `TransientContext::new` 遇隔板 → `unimplemented`）。
- JS（`tests/js/l4_shell.test.ts` 15 tests + `tests/js/l4_shell_wall.test.ts` 7 tests = 22 tests）：
  golden 8 case 全字段 + Ex 7.1/面荷载/隔板关键值；截面 getters/错误码；`ShellMITC4` 真实句柄/白名单/几何/维度；
  `eleLoad` 省略 `edge/face` 等价 face=1 与错误码；隔板参数校验/`"z"` 别名/固定从节点/transient/DC；
  单壳 `systemMatrix` 关系；剪力墙约束语义/反力平衡/Newton 路径/主节点固定/多步 Linear/错误路径；
  **Newton 迭代语义与极小荷载**（`iterations=[2]`/`[1]`，位移与 Linear 一致）；
  **wasm 句柄 `instanceof` 校验**（伪 `__wbg_ptr` 截面向量/节点被拒 `badArgs`、伪造 `addElement` 规格 → `badArgs`、Proxy 伪造 E/tag 读真值）。
- Oracle 探针：`oracle/probes/probe_shell_mitc4.py`（可复现，含 JS 逐元比较）。
- Golden：`oracle/cases/L4_shell.py` → `tests/golden/L4_shell.json`（8 case，rtol 1e-9 / atol 1e-12）。

## 6. 已知边界与不跟随项（诚实清单）

- **OpenSees stress/strain 为空**：OpenSees 3.8 `ShellMITC4` 的 `eleResponse('stress'|'strain')` 返回空，
  golden 无法对拍；fea.js 的 4 GP × 6 膜/弯广义量是自定约定（§3.4），由膜 patch 解析解与单测锁定。
- **`surfaceLoad` / `bodyForce` 无 OpenSees 3D 壳 oracle**：OpenSees 3.8 无对应 3D 壳命令；golden 在
  OpenSees 侧用矩形/平行四边形闭式等价节点力，验证的是等价节点荷载层面的响应；`∫Nᵀ t dA` / `∫Nᵀ b h dA`
  的积分公式由 Rust/JS 测试与单壳对比锁定。
- **翘曲四边形**：按平均平面投影实现（与 OpenSees 3.8 提取刚度一致）；绕轴刚体转动会产生少量投影伪应变能。
  不适用于大翘曲/扭曲壳的几何非线性分析；`warped` case 仅 3 平动刚体模态零能。
- **几何校验**：4 角点 + 4 Gauss 点采样，非严格全局保证（双线性投影 detJ 为仿射函数，但翘曲/极端畸变
  仍建议用户检查网格）；`clockwise` 凸四边形在 3D 中与壳面翻面等价（与 OpenSees 一致，不报错）。
- **Mesh/口径：畸变四边形 MITC4 剪应变变换（审查修订披露）**：本实现在一般畸变四边形上采用 OpenSees 3.8
  兼容的 `M` 变体（§3.3），**不是**标准 Bathe–Dvorkin 在 Gauss 点的 `J⁻¹`（例：distorted 几何 K22
  `+7.255%`）；矩形/平行四边形二者一致。golden/探针以 OpenSees 3.8 为准；不提供标准 `J⁻¹` 模式（非目标），
  因此「与标准 MITC4 一致性」不做承诺；若模型全为矩形/平行四边形（如 Ex 7.1、板/墙网格）无差异。
- **`rigidDiaphragm` 仅静力**：`transient` / `DisplacementControl` 遇隔板返回 `unimplemented`；不做
  `PlainHandler` 忽略约束的兼容；不做 `Lagrange` 乘子反力单独输出（`reactions()` 为 `f_int − P` 定义）；
  `systemMatrix()` 返回未凝聚完整 `K`；不支持一般 MPC/梁端约束/刚性楼板质量。
- **壳单元类型**：仅 `ShellMITC4` 平壳（小变形、线弹性）；不做几何非线性 `ShellNLDKGQ`、多层壳、温度/重力
  初应力、壳质量/阻尼；`ElasticMembranePlateSection` 不实现 OpenSees 的 `rho` 参数（不进入质量矩阵）。
- **Example 7.1**：本题采用 OpenSees primer 的 `block2D 8 2` 网格（27 节点 / 16 单元）；OpenSees 的
  `block2D` 内部节点编号/几何由控制点生成，golden 已明确列出 27 节点坐标、16 单元连接、约束/荷载/序列；
  `rho=1.27` 未使用（静力；`ElasticMembranePlateSection` JS 构造仅 `{E,nu,h}`）。
- **剪切因子**：横向剪切采用 `5/6`（Reissner–Mindlin 常用值）与 OpenSees 一致；不做剪切锁定相关的高阶
  假定应变修正（MITC4 已处理剪切锁定）。
- **`rigidDiaphragm` 方向字符串**：`"x"→1, "y"→2, "z"→3`；数值必须为整数 1/2/3；不跟随 OpenSees 的
  其他 tag 风格。
- **wasm 句柄校验（审查修订）**：`Node` / `ElasticMembranePlateSection` 经 facade 登记的构造器做
  `instanceof`（沿原型链）+ 原型 getter 读值；拒 `{ __wbg_ptr: 1, … }` 鸭子对象与普通 Proxy 伪造属性值；
  `addElement` 对伪规格抛 `FeaError("badArgs")`。限制：**JS 层非安全边界**（Proxy 谎报 `__wbg_ptr`
  与 wasm-bindgen 自身封具同级风险）；直接 import 底层 `feajs_wasm.js` 不登记 → 句柄一律被拒；
  未做 `Node` 归属模型（`Rc::ptr_eq`）校验（跨模型按 tag 解析，与既有文档一致）。
- **热路径**：`ShellMitc4::update` 与 `tangent_stiff` 每轮各算一次几何/`M`（审查 nit，未缓存；隔板
  `project_triplets` 每轮展开；无性能回归基准，留待后续优化）。

## 7. 验证计数（审查修订后实测，详见终报）

- `cargo test --workspace`：**Rust 283 passed**（M4-03 原 15 + 审查修订 4：`shell_mitc4` +1、`l4_shell.rs` +3）；
  `cargo fmt --all -- --check`、`cargo clippy --workspace --all-targets -- -D warnings` 0 告警。
- `env -u NODE_OPTIONS pnpm test`：**vitest 25 files · 156 tests passed**（`l4_shell.test.ts` 15 +
  `l4_shell_wall.test.ts` 7；新增 2 tests：Newton 语义/极小荷载、wasm 句柄校验）。
- examples：25 个全部 `node examples/<file>` 运行成功（新增 `example7_1_shell.js`、`shell_wall_diaphragm.js`）。
- goldens：20 个（新增 `tests/golden/L4_shell.json`，8 case）。
- `env -u NODE_OPTIONS pnpm docs:build`：成功。
- 探针：`oracle/probes/probe_shell_mitc4.py` 输出 `probe_shell_mitc4: OK`，JS 逐元最大相对差 `1.676e-14`。
- 不提交 git（父代理验收后提交）。
