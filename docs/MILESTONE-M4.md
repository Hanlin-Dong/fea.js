# MILESTONE M4 — 连续体与壳（2D/3D 实体 · SSP · `ShellMITC4` · `eleLoad` · `stress()/strain()` · `rigidDiaphragm`）

> 状态：**M4 完成（2026-12-21）** —— 3 片 + 收尾（M4-01…M4-04）；每片独立 codex 审查并修订；clean-room（公式出自教材/论文 + OpenSeesPy 3.8.0 黑盒探针；不复制、不逐行翻译源码）。
> 提交链：`1d19c2a`(M4 计划) → `835debb`(M4-01) → `7d8d052`(M4-01 修订) → `b72b1eb`(M4-02) → `207c573`(M4-02 修订) → `23cba2c`(M4-03) → `ee68d21`(M4-03 修订) → 本提交（M4-04 收尾：里程碑 + 文档勾完）。

## 1. 切片总览

| 切片 | 提交 | 内容 | 规格 | 审查报告 |
|---|---|---|---|---|
| M4-01 | `835debb`（修订 `7d8d052`） | `NDMaterial` trait + `StressForm` · `ElasticIsotropic`（3D 母本 → 平面应力 / 平面应变 / 3D）· `FourNodeQuad`（2×2 Gauss）· `Tri31`（CST）· 2D `eleLoad`（`bodyForce` / `surfaceLoad`）· `stress()/strain()` · Example 6.1（2D 实体简支梁）· golden `L4_continuum_2d.json`（9 case）· `examples/example6_1_solid_beam.js` · `examples/continuum_eleload.js` | `docs/specs/M4-01-ndmaterial-2d-continuum.md` | `docs/reviews/codex-independent-review-M4-01-2026-12-20.md` |
| M4-02 | `b72b1eb`（修订 `207c573`） | 3D 实体：`Brick`（8 节点三线性 · 2×2×2 Gauss）· `SSPbrick`（单点 + 增强假定应变稳定化）· `SSPquad`（2D 单点 + 沙漏稳定化）· 3D `eleLoad`（`bodyForce` + 6 面 `surfaceLoad`）· 3D `stress()/strain()`（Brick 48 / SSPbrick 6 / SSPquad 3）· Example 8.1（3D 砖悬臂）· golden `L4_continuum_3d.json`（9 case）· `examples/example8_1_brick_cantilever.js` · `examples/continuum_3d_eleload.js` | `docs/specs/M4-02-3d-solid-ssp.md` | `docs/reviews/codex-independent-review-M4-02-2026-12-20.md` |
| M4-03 | `23cba2c`（修订 `ee68d21`） | 壳：`ElasticMembranePlateSection`（`{E,nu,h}`）· `ShellMITC4`（膜 + Mindlin–Reissner 板弯 + MITC4 假定横向剪应变 + 钻转稳定化；2×2 Gauss）· 壳 `eleLoad`（`bodyForce` / 整面 `surfaceLoad`）· `rigidDiaphragm`（静力主从变换；dir 1/2/3 或 `"x"/"y"/"z"`；多隔板/链式/环检测）· Example 7.1（3D 曲面壳屋顶，27 节点 / 16 单元，5 步）· 壳剪力墙 · golden `L4_shell.json`（8 case）· `examples/example7_1_shell.js` · `examples/shell_wall_diaphragm.js` | `docs/specs/M4-03-shell-mitc4-rigid-diaphragm.md` | `docs/reviews/codex-independent-review-M4-03-2026-12-21.md` |
| M4-04 | 本提交 | M4 收尾：本里程碑 · `docs/00` §3g 全勾 · README/guide/site 状态与计数 · 最终全量验证 | — | — |

## 2. 当前能力（M4 结束时的连续体/壳 API 面）

```js
import {
  Model, ElasticIsotropic, ElasticMembranePlateSection,
  FourNodeQuad, Tri31, Brick, SSPbrick, SSPquad, ShellMITC4,
} from "fea.js";

// 2D 连续体（M4-01；ndm=2，ndf 2..=3）
const m = new Model({ ndm: 2, ndf: 2 });
const mat = new ElasticIsotropic({ E: 3000, nu: 0.25 });          // 平面应力默认；PlaneStrain / ThreeD
const q = new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat, thickness: 1, form: "PlaneStress" });
const t = new Tri31({ nodes: [n1, n2, n3], material: mat });
m.addElement(q); m.addElement(t);

// 3D 实体（M4-02；ndm=3，ndf 3..=6）
const m3 = new Model({ ndm: 3, ndf: 3 });
m3.addElement(new Brick({ nodes: [n1..n8], material: mat }));       // 8 节点全积分
m3.addElement(new SSPbrick({ nodes: [n1..n8], material: mat }));    // 单点 + 稳定化（一阶六面体）
m3.addElement(new SSPquad({ nodes: [n1..n4], material: mat }));     // 2D 单点 + 沙漏稳定化

// 壳 + 刚性隔板（M4-03；ndm=3，ndf=6）
const ms = new Model({ ndm: 3, ndf: 6 });
const sec = new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
const sh = ms.addElement(new ShellMITC4({ nodes: [n1, n2, n3, n4], section: sec })); // 或 ms.addShellMITC4(sh)
ms.rigidDiaphragm({ direction: 2, master: n8, nodes: [n7, n9] });   // 法向 y（xz 平面）；静力

// 单元荷载 / 结果（M4）
const p = ms.plainPattern(new ConstantSeries({ factor: 1 }));
p.eleLoad(sh, { type: "bodyForce", values: [0, 0, -1] });          // 单位体积力 → h·∫Nᵀ b dA
p.eleLoad(sh, { type: "surfaceLoad", values: [1, 0, 0] });          // 壳整面（可省 edge/face，等价 1）
p.eleLoad(q, { type: "surfaceLoad", edge: 3, values: [0, -1] });    // 2D 边 1..4（乘厚度）
p.eleLoad(brickEl, { type: "surfaceLoad", face: 1, values: [0, 0, -1] }); // 3D 面 1..6
sh.stress(); sh.strain();   // 壳：4 GP × 6 广义量 [N11,N22,N12,M11,M22,M12] / [ε11,ε22,γ12,κ11,κ22,κ12]
q.stress(); t.stress(); brickEl.stress(); sspEl.stress();  // 连续体各 GP 应力展平
```

## 3. 对拍数字汇总（oracle：OpenSeesPy 3.8.0，dev-only）

| golden | case | 关键值 / 偏差 |
|---|---|---|
| `L4_continuum_2d.json` | 9 case：`example6_1` · `quad_body` · `quad_distorted` · `quad_edge_load` · `quad_edge_load_wrap` · `quad_nodal` · `tri31_body` · `tri31_planestrain` · `tri31_edge_load` | Example 6.1（8×2 quad，40×10，PlaneStrain，中心两节点 fy=−1）全字段 ≤1e-9；独立重算最大绝对误差 `1.64e-14`；rtol 1e-9 / atol 1e-12 |
| `L4_continuum_3d.json` | 9 case：`example8_1` · `brick_body_distorted` · `brick_face_load` · `sspbrick_cube_body` · `sspbrick_distorted_face` · `sspbrick_nodal_cube` · `sspquad_square_body` · `sspquad_distorted_face` · `sspquad_nodal_square` | Example 8.1（`block3D` 2×2×6，63 节点 / 24 单元，z=0 面固定，节点 63 荷载 `(0.1,0.1,0)`，`Linear` 5 步）`u(63) = [0.98038782519377, 0.98038782519381, −0.29194667209326]`；独立重算最大绝对误差 `8.991e-14`（≤1e-8 gate）；6 几何刚度提取 vs `systemMatrix()` 最大相对差 `3.752e-16`（SSPquad 畸变 `1.619e-16`、SSPbrick 畸变 `3.718e-16`） |
| `L4_shell.json` | 8 case：`example7_1` · `shell_plate_bending` · `shell_membrane_patch` · `shell_inclined_or_vertical` · `shell_surface_or_body_load` · `shell_wall_diaphragm` · `shell_distorted` · `shell_warped` | Example 7.1（`block2D 8 2`，27 节点 / 16 单元，E=3000/ν=0.25/h=1.175，z=0/40 边固定 `{ux,uy,uz,ry,rz}`，节点 5/14/23 荷载 fy=−0.25/−0.5/−0.25，`Linear` 5 步）：节点 14 `uy=−1.615351e-2`、节点 5 `ux=−1.162605e-4`/`rz=−1.596382e-4`、总反力 `[0,5,0,0,0,0]`；7 几何 `systemMatrix()` vs OpenSees 提取 24×24 K 最大相对差 `1.676e-14`；`K55 = 4.273504273504273 = G h A/9`；`rigidDiaphragm` `Transformation` vs `Lagrange` `max|Δu|=2.00e-13`、`max|ΔR|=4.10e-14` |

- patch test（闭式，≤1e-12）：`FourNodeQuad` / `Tri31` 均匀拉伸位移精确；`Brick` / `SSPbrick` / `SSPquad` 均匀拉伸位移/应力 ≤1e-12；`Brick` 8 单元畸变网格线性场 patch（应力/应变精确、中心节点力 ≤1e-10）；`ShellMITC4` 膜 patch 精确、平面几何 6 刚体模态零能（`<1e-8`；`warped` 仅 3 平动）。
- 探针：`oracle/probes/probe_continuum_3d.py`（PASS；OpenSees 逐列 K / GP 序 / 面号 / 节点权）· `oracle/probes/probe_shell_mitc4.py`（`probe_shell_mitc4: OK`；每列独立子进程避免 `wipe` 残留 SP）。

## 4. OpenSees 语义对齐（oracle 实测）与不跟随项

- **2D 连续体（M4-01）**：`quad` 的 GP 顺序 `(−,−),(+,−),(+,+),(−,+)`、应变/应力符号对齐；`pressure` 为四边且**不乘厚度** → fea.js `eleLoad surfaceLoad` 乘厚度（不跟随）；`tri31` `strain` 返回空 → fea.js 实现并单测锁定；OpenSees 单元荷载计入 `forces`（`K u − P_elem`）→ fea.js `force() = K u`（不跟随；体/面 golden 不比 forces）；顺时针在 OpenSees 给出非物理解 → fea.js 2D 单元 `badArgs`。
- **3D 实体 / SSP（M4-02）**：OpenSees 名为 `stdBrick` / `SSPbrick` / `SSPquad`（`Brick`/`sspBrick`/`sspquad` 非 OpenSees 名）；`stdBrick` 不返回 stress/strain → golden 仅比 `u`/`reactions`/`forces`；`SSPbrick` 返回 6 值、`tri31` strain 空。`SSPquad` 体荷载节点权 `t(J₀+J₁ξ_i+J₂η_i)`、`SSPbrick` 用 `polyJac` 节点权（与 OpenSees 3.8 黑盒对拍对齐；一般畸变实体上权和可能略偏离 `mVol`，按对拍约定）；`Brick` 8 GP 全积分。`Brick`/`SSPbrick` GP 展平顺序无法由 OpenSees（stress 空）验证 → 由文档定义 + 非均匀场单测锁定（ξ 外 / η 中 / ζ 内）。顺时针/退化/畸变几何 OpenSees 不报错或非物理解 → fea.js `badArgs`（`addElement` 预检 27 点规则格 + 8 Gauss + **9³ 加密网格**采样；`update` 热路径 27 点 + Gauss；采样法不保证任意内部点）。
- **壳（M4-03）**：`ShellMITC4` 的 `eleResponse('stress'|'strain')` 返回空（`forces=24`）→ golden 不含 stress/strain，fea.js 广义量自洽定义；剪切修正因子 `5/6`、钻转对角 `G h A/9`、2×2 Gauss；局部轴 `ez = normalize(d13×d24)`、`ex` 由 1–2 边投影、`ey = ez × ex`，翘曲四边形按平均平面投影（`warped` 与 OpenSees 提取刚度一致，刚性转动仅 3 平动零能）；**畸变四边形剪应变变换采用 OpenSees 3.8 兼容 `M` 变体**（中心 Jacobian 行方向 + Gauss 点切向模长缩放），非标准 Gauss 点 `J⁻¹`：distorted K22 `28.269991942203756`（=OpenSees）vs 标准 `J⁻¹` `26.357661873240506`（**+7.255%**），矩形/平行四边形二者一致；壳整面荷载与 2D/3D 面号语义区分（壳 `face/edge=1` 或省略）；`rigidDiaphragm` 方向 1=yz / 2=xz / 3=xy（`"x"/"y"/"z"` 同义），主从小转动公式与 OpenSees 一致（Transformation= Lagrange）；`rigidDiaphragm` 仅静力（`transient` / `DisplacementControl` → `unimplemented`）；OpenSees `Plain` 处理器忽略约束 → fea.js 始终变换；`systemMatrix()` 返回未凝聚完整 `K`。

## 5. 性能 / 体积

- M4 切片**未做**专门性能基准或体积回归测量（M3-08 后 wasm release raw `765,685 B` ≈ 748 KB ≤ 1.5 MB；M4 仅增加少量代码，未重测 release 尺寸）。
- 已知热路径观察（审查 n1，未改）：`ShellMitc4::update` 与 `tangent_stiff` 每轮各算一次几何/`M`；隔板 `project_triplets` 每轮展开 —— 留待后续性能切片。

## 6. 测试与验证（M4 收尾实测，2026-12-21）

- Rust **283** passed（M3 收尾 225 → +58：M4-01 **245**（+20）→ M4-02 **264**（+19）→ M4-03 **279**（+15）→ 审查修订 **283**（+4））；`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓。
  - 分片细节（`docs/00` §3g 各片）：M4-01 = materials `elastic_isotropic` 4 + elements `four_node_quad` 4 / `tri31` 3 + api `l4_continuum_2d.rs` 8 + session 1；M4-02 = elements `brick` 5 / `ssp_quad` 2 / `ssp_brick` 3 + api `l4_continuum_3d.rs` 9；M4-03 = elements `shell_section` 1 / `shell_mitc4` 5→6 + api `l4_shell.rs` 9→12；修订 = 新增 4 测（`shell_mitc4` +1、`l4_shell.rs` +3）。
- vitest **25 files / 156 tests** passed（M3 收尾 21 files / 118 → +4 files / +38 tests：M4-01 `l4_continuum_2d.test.ts` 8 → 22/126；M4-02 `l4_continuum_3d.test.ts` 8 → 23/134；M4-03 `l4_shell.test.ts` 15 + `l4_shell_wall.test.ts` 5 → 25/154；审查修订 wall +2 → 25/156）；`pnpm build:js` ✓ · `pnpm test` ✓。
- examples **25/25**（M3 收尾 19 → +6：M4-01 `example6_1_solid_beam.js` · `continuum_eleload.js`；M4-02 `example8_1_brick_cantilever.js` · `continuum_3d_eleload.js`；M4-03 `example7_1_shell.js` · `shell_wall_diaphragm.js`；`node examples/*.js` 全过）。
- goldens **20**（L1/L2 12 + L3 5 + L4 3：`L4_continuum_2d.json` 9 case · `L4_continuum_3d.json` 9 case · `L4_shell.json` 8 case）。
- `env -u NODE_OPTIONS pnpm docs:build` ✓；`grep -rn "codex\|审查\|M4-" site --include=*.md` 为空。

## 7. 已知缺口 / 推迟（诚实清单）

- **单元类型/范围**：连续体仅线弹性小变形 `ElasticIsotropic`（无塑性/损伤 NDMaterial、无几何非线性、无温度/初应力/体力重力）。
  - 2D：`FourNodeQuad`（全积分，弯曲偏刚）、`Tri31`（CST，偏刚）；不做 `SSPquad` 之外的高阶单元 / `quad8n`。
  - 3D：`Brick`（全积分，弯曲需较密网格）、`SSPbrick` / `SSPquad`（稳定化基于初始切线，仅线弹性精确）；不做 `bbarBrick`、`ShellNLDKGQ`、多孔介质 u-p 单元。
  - 壳：仅 `ShellMITC4` 平壳（小变形线弹性，无质量/阻尼）；不提供标准 Gauss 点 `J⁻¹` 模式（畸变四边形为 OpenSees 兼容变体）；不做多层壳/温度/初应力。
- **`eleLoad`**：2D 边 1..4 / 3D 面 1..6 / 壳整面（仅 `face|edge = 1` 或省略）；无壳边荷载、无任意线段/面域加载、无 `el.load(opts)` 语法糖（须 `pattern.eleLoad(elRef, opts)`）；`surfaceLoad` 2D 乘法向符号约定与 OpenSees `pressure` 不同（fea.js 乘厚度、按给定面力向量）；3D/壳的体面荷载 golden 在 OpenSees 侧用闭式等价节点力验证。
- **`stress()/strain()`**：连续体各 GP 展平（quad 12 / tri 3 / brick 48 / SSPbrick 6 / SSPquad 3）与 OpenSees 字段对齐（OpenSees 返回空者除外，见 §4）；壳为自洽 4 GP × 6 广义量（含膜力/弯矩，不含横向剪力 Q 与钻转内力），非 OpenSees 兼容量。
- **`rigidDiaphragm`**：仅静力 `LoadControl`（`Linear` / `NewtonRaphson` / `ModifiedNewton`，收敛判据 `‖Δu‖₂ < tol` 与无隔板一致）；`transient` 与 `DisplacementControl` 遇隔板 → `unimplemented`；不支持 `Plain` 忽略、一般不 MPC/`equalDOF`/`rigidLink`、三节点以上主节点、刚性楼板质量；约束从节点同时 `fix` 冲突 → `badArgs`；隔板链仅按小转动线性组合递归（环 → `badArgs`）。
- **几何校验**：quad/tri 4 角点/角点 `detJ>0` 与退化检查；brick/ssp 27 点规则格 + 8 Gauss（热路径）与 9³ 加密网格（`add` 预检）——均为**采样**，不保证任意内部点（极端非凸/自交可能漏检）；壳 4 角点 + 4 Gauss 投影检查，翘曲按平均平面投影。
- **wasm 边界**：`Node` / `ElasticMembranePlateSection` 句柄经 facade 登记构造器 `instanceof` + 原型 getter 校验（拒 `__wbg_ptr` 鸭子对象与普通 Proxy 伪造值）；**JS 层非安全边界**（Proxy 谎报 `__wbg_ptr` 属 wasm-bindgen 固有风险）；直接 import 底层 `feajs_wasm.js` 不登记 → 句柄一律被拒；未做 `Node` 归属模型的 `Rc::ptr_eq` 校验（跨模型按 tag 解析，既有约定）；`addElement` 仅对 `ShellMITC4` 在 facade 做 `instanceof → FeaError("badArgs")`，其他规格类仍由 wasm-bindgen 参数检查（裸 `TypeError`）。
- **热路径**（审查 n1）：壳几何/`M` 重复计算、隔板投影每轮展开；无 M4 性能基准。
- **文档/示例**：`examples/` 为 Node/JS 示例；浏览器交互（Worker / Monaco / Three.js）与 Playwright E2E 属 M5。

## 8. 独立审查（本机 Codex CLI，2026-12-20/21）与修订

各片报告见 `docs/reviews/`（均为只读审查，PRE/POST `dirty=0`）：

- **M4-01**（`codex-independent-review-M4-01-2026-12-20.md`，基线 `835debb`）：**基本正确，有小问题（高置信）** · 0 blocker · 1 major（`FourNodeQuad` 仅查 4 Gauss → 凹四边形 `[(0,0),(2,0),(1.5,0.1),(0,1)]` 被接受、节点 3 detJ<0）+ 2 minor（wasm 材料 duck-typing；spec 对拍字段/`surfaceLoad` golden 同源说明）+ 2 nit → 全部修于 `7d8d052`：4 角点 `detJ>0` 校验 + `concave_quad_is_rejected_at_corner_jacobian` 测；`NDMaterialSpec::from_js` 真实 `__wbg_ptr` 校验 + JS 断言；spec 字段/非目标/独立性说明。
- **M4-02**（`codex-independent-review-M4-02-2026-12-20.md`，基线 `b72b1eb`）：**基本正确，有小问题（高置信）** · 0 blocker · 1 major（Hex8 27 点+Gauss 盲区：反例 35 校验点最小 detJ +0.003320 但 `(-1,-0.6,1)` 处 −0.003911；`Brick`/`SSPbrick` 均接受）+ 2 minor（spec Brick GP 顺序「对拍一致」不可验证；`ssp_quad` 参考矩阵精度注释与容差）+ 1 nit（「照搬」措辞）→ 全部修于 `207c573`：`hex8::check_geometry` 加 **9×9×9 加密网格** + 反例测 `dense_geometry_check_rejects_interior_negative_hex`（27 点 min +0.01244 / GP +0.27141 但内部 −0.00475 → 预检 `badArgs`）；`gauss_point_order_locked_by_nonuniform_field` 非均匀场锁定 GP 顺序；注释/容差/措辞修正；guide/site/注释改「采样法不保证任意内部点」。
- **M4-03**（`codex-independent-review-M4-03-2026-12-21.md`，基线 `23cba2c`）：**基本正确，但有 3 处 major 需修订（高置信）** · 0 blocker · 3 major + 3 minor + 2 nit → 全部修于 `ee68d21`：
  1. **M1 隔板 Newton 求解前按力残差早退**（极小荷载 `fx=1e-12` → `iterations=[0]`、位移 0）→ 与无隔板统一 `NormDispIncr`（先解 `K_r Δu_r`、更新 u、再判 `‖Δu‖₂ < tol`；线性弹性步 `[2]`、极小荷载 `[1]` 非零）；新测 `diaphragm_newton_norm_disp_semantics_and_tiny_load`（Rust）+ JS 测。
  2. **M2 畸变四边形 MITC4 为 OpenSees 兼容 `M` 变体而非标准 Gauss `J⁻¹`**（distorted K22 +7.255%，`max|M·J−I|=0.2283`）→ spec/guide/site 明示口径与数值、非目标「不提供标准 `J⁻¹` 模式」；新测 `distorted_quad_uses_opensees_compatible_variant_not_gauss_j_inv` 锁定。
  3. **M3 wasm 句柄校验仅反射 `__wbg_ptr`/属性**（伪对象与 Proxy 可绕过）→ `__feajsRegisterClass` + 注册类 `instanceof`（沿原型链）+ 原型 getter（属性描述符 `get` 函数 `call(v)`）读值；facade node 入口加载即 / web 入口 `init()` 后登记；新 JS 测（伪 `__wbg_ptr` 截面向量/节点被拒 `badArgs`、Proxy 伪造 E/tag 读真值）；spec §6 写明 JS 层非安全边界。
  4. m1 顺时针注释改正（壳顺时针凸四边形等价翻面接受；2D/3D 实体仍拒绝）；m2 清理 `<待提交>`/不存在 API/测试声明，新增 `diaphragm_chain_slave_as_master_matches_single_diaphragm`（`8←7←9` 链等价单隔板；环 → `badArgs`）与 `transient_context_new_rejects_diaphragm_directly`；m3 d.ts 补 `addShellMITC4`；n2 `addElement` 伪规格 → `FeaError("badArgs")`；n1 记录为后续优化（spec §6）。

## 9. 下一步（M5 入口建议）

- `docs/02` §M5：**WASM 绑定 + 前端模拟器 v0.1**（4 周）：`feajs-wasm` 全量类导出复核 + `packages/fea.js` facade/d.ts；`apps/web`：Worker 里跑 `fea.js` 脚本、Monaco 编辑器、Three.js 视图（线框 + 支座 + 箭头）、变形动画、结果面板、示例库（Example 1.1 / 3.1 / 3.3 / 6.1）；Playwright E2E；`wasm-bindgen-test`/Node wasm 跑 L1–L3 golden；体积/性能预算（wasm raw ≤ 1.5 MB / gz ≤ 500 KB）。
- 顺带可清的技术债：M4 审查 n1（壳/隔板热路径缓存/合并装配）；标准 MITC4 `J⁻¹` 选项（如用户需要）；3D/壳 `eleLoad` 更多面域；`rigidDiaphragm` 的 `DisplacementControl`/时程支持；`apps/web` 依赖（three / monaco-editor / @playwright/test 在 npmmirror 可查；本机无 Playwright 浏览器下载，可考虑系统 Edge 通道 `msedge`）。
- 之后 M6（插件体系：`Registry` → `feajs-plugin-abi` + `plugins/my-damper` → `feajs-plugin-sdk` → wasm 插件 / JS class 注册 → `docs/plugins.md`）→ M6.5（`saveBinary/loadBinary`、`toJSON/fromJSON`）→ M7（`ArcLength`/`MinUnbalDispNorm`、`eigen`、更多材料/单元/记录器/约束等 backlog）。

## 10. M4 收尾（M4-04，2026-12-21）

- 文档：本文件 `docs/MILESTONE-M4.md`；`docs/00` §3g 全部勾选（M4-01…M4-04 完成）；`README.md` 状态头与 M4 段；`docs/guide/README.md`、`site/about.md` 当前覆盖范围；spec 验证计数同步。
- 最终全量验证（收尾提交前实测）：`cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **Rust 283 passed / 0 failed** · `env -u NODE_OPTIONS pnpm build:js` ✓ · `pnpm test` **25 files / 156 tests passed** · `node examples/*.js` **25/25** · `pnpm docs:build` ✓ · `site/` 无 `codex|审查|M4-`。
- 未 push（按约定只提交本地 git）。
