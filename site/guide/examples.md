# 示例集合

仓库 `examples/` 下有一组可以直接 `node examples/<name>.js` 跑通的脚本（在仓库根目录、已 `pnpm build:js` 之后）。
每个脚本都打印关键结果（位移 / 反力 / 杆端力 / 荷载因子），适合当模板改。

| 脚本 | 演示 |
|---|---|
| `example1_1.js` | 2D 三杆桁架（线性静力、`Truss` + `Elastic`）——第一个模型 |
| `truss_3d.js` | 3D 桁架（`ndm=3, ndf=3`） |
| `queries.js` | 结果查询：`disp()` / `reactions()` / `axialForce()` / `isFixed()` / `systemMatrix()` |
| `multistep_loadcontrol.js` | 多步 `LoadControl`：默认 `Linear` 序列 → 荷载/位移线性增长 |
| `cantilever_beam2d.js` | `ElasticBeamColumn2D` + `Linear2D`（悬臂梁） |
| `steel01_bar.js` | `Steel01` + `NewtonRaphson`（单杆拉伸进入屈服） |
| `moment_curvature.js` | `FiberSection`（`Concrete01` + `Steel01`）+ `ZeroLengthSection` + `DisplacementControl` → 弯矩–曲率 |
| `pushover_column.js` | `DispBeamColumn2D`（`Lobatto` 5 点）纤维柱 pushover：先轴压 `ConstantSeries`，再侧向位移控制 80 步 |
| `force_beam_pushover.js` | `ForceBeamColumn2D`（力法纤维梁）同题 pushover |
| `pdelta_column.js` | `Linear2D` vs `PDelta2D` 几何变换对柱侧移的放大 |
| `beam3d_frame.js` | `ElasticBeamColumn3D` + `Linear3D`（3 杆 3D 刚架） |
| `concrete02_cycle.js` | `Concrete02` 单杆桁架位移控制循环（受拉软化 / 卸载 / 再加载） |
| `sdof_newmark.js` | 单自由度时程：`Newmark` + `n.mass` + `rayleigh({ alphaM })`，恒载 F=1、dt=0.05、200 步 |
| `beam2d_mass_newmark.js` | 悬臂梁单元质量：`ElasticBeamColumn2D({ rho, consistent })` 集中 / 一致 + Newmark 时程 |
| `uniform_excitation.js` | 地震动激励：`m.uniformExcitation` + `Path` / `Trig` 时程序列 |
| `diagnostics_recorder.js` | 诊断与记录：`a.iterations()` / `a.testNorms()` / `a.time` · `m.recorder(...)`（`toCSV()`）· `m.massMatrix()` |
| `hht_trbdf2_rayleigh.js` | 积分器对比：`HHT({ alpha })` / `TRBDF2()` + `rayleigh` 4 项（αM / βK / βKinit / βKcomm） |
| `envelope_export.js` | `envelopeRecorder`（包络极值 + 首次时刻）与二进制矩阵导出（`systemMatrix/massMatrix({ binary: true })`） |
| `element_mass_3d_fiber.js` | 单元质量补全：`ElasticBeamColumn3D` 悬臂（`rho` 集中 / 一致）+ 纤维梁 `DispBeamColumn2D` / `ForceBeamColumn2D`（`rho` 集中 / 一致） |
| `example6_1_solid_beam.js` | Example 6.1 · 2D 实体简支梁：`FourNodeQuad`（8×2，`PlaneStrain`）+ `ElasticIsotropic` |
| `continuum_eleload.js` | 2D 连续体 `eleLoad`（quad `bodyForce` + tri31 `surfaceLoad`）与 `stress()` / `strain()` |
| `example8_1_brick_cantilever.js` | Example 8.1 · 3D 砖悬臂：`Brick`（2×2×6）+ `ElasticIsotropic` + 5 步线性荷载 |
| `continuum_3d_eleload.js` | 3D 连续体 `eleLoad`（`SSPbrick` 体荷载 / `SSPquad` 边面荷载 / `Brick` 面荷载）与 `stress()` / `strain()` |
| `example7_1_shell.js` | Example 7.1 · 3D 曲面壳屋顶：`ShellMITC4`（8×2，27 节点 / 16 单元）+ `ElasticMembranePlateSection` + 5 步线性荷载 |
| `shell_wall_diaphragm.js` | 壳剪力墙 + `rigidDiaphragm`（direction=2，xz 平面）：顶层 3 节点刚性隔板，展示主从位移关系与反力平衡 |
| `js_material_damper.js` | JS class 自定义单轴材料：`registerUniaxialMaterial("MyDamper", proto)` → `Truss` 循环对照解析 + 纤维悬臂梁 `DispBeamColumn2D` pushover |
| `save_restore_pushover.js` | 模型快照与恢复：连续 10 步 pushover vs 第 5 步后 `toJSON/fromJSON` 与 `saveBinary/loadBinary` 恢复续 5 步（max diff 0） |
| `arc_length_pushover.js` | 弧长法 pushover：`ArcLength({ step })` 越过 Concrete01 软化峰值（`t` 先升后降）+ 位移控制对照 + `MinUnbalDispNorm` 自适应 `Δλ` |
| `advanced_algorithms.js` | 收敛算法对照：Concrete01 软化下 `NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton` vs `NewtonRaphson`；BoucWen 大应变 `KrylovNewton` 9 次 < Newton 10 次（`maxIter=9` 回滚）；`ArcLength` 仅支持 `NewtonRaphson`/`ModifiedNewton`（2-DOF 约束误差 ≤`1e-12`） |
| `modal_analysis.js` | 模态分析：`m.eigen(3)` 悬臂梁前 3 阶频率 / 振型（Euler–Bernoulli 对照、残差/正交性）+ 屈服前后切线频率变化 |
| `modal_damping.js` | 模态阻尼 `m.modalDamping({ ratios })`：`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`；2-DOF 解析隔离/衰减/O(dt²)、与 Rayleigh 等价（四积分器）、GA 首步 `a0` 与反力、互斥/快照拒绝/显式拒绝、悬臂梁一致质量、Steel01 屈服后重新定基 |
| `constraints_equal_dof_rigid_link.js` | 主从约束 `m.equalDOF(master, slave, dofs)`（1-based dofs）与 `m.rigidLink("bar" \| "beam", master, slave)`：1D 串联/主固定/链、2D 全 dof vs 部分 dof、3D 双柱、bar 转动自由与从节点荷载传递、beam 2D 偏心杠杆项 / 3D 刚体运动学、P-Delta、校验错误与不支持路径（时程/特征值/位移控制 → `unimplemented`）、快照往返与续算 |
| `imposed_motion.js` | 规定节点位移时程 `m.imposedMotion({ node, dof, series })`（dof 1-based）：轴向杆支座沉降解析、悬臂梁支座转动（`Trig` 刚体运动）/ 平动（`Path`）/ 转动沉降（`M = 3EIθ/L`）、P-Delta 顶节点规定位移与等效荷载对照、Steel01 `Path` 循环与独立材料参考对照、多 imposedMotion（固定+非固定）/ `Constant` 阶跃 / `Path` 首值 t=0 语义、校验错误与不支持路径（时程/位移控制/弧长/自适应/特征值/模态阻尼/反应谱 → `unimplemented`）、快照往返/续算/旧快照/畸形、recorder 与包络 |
| `two_node_link.js` | 两节点连接单元 `TwoNodeLink`（2D/3D，按局部方向配单轴材料，槽位可 `null`）：2D 轴向/剪切/转动三槽解析、45° `orientation` 解耦、默认方向、`null` 槽位、平行单元、等效 `Truss` 逐点、3D 6 槽 + `vecxz` 与缺省方向、Steel01 循环对等效 `Truss`、静力 7 算法/位移控制/弧长/自适应、时程 Newmark、`eigen`、recorder/envelope、校验错误、快照往返/续算/畸形 |
| `vector_recorder.js` | 多节点/多自由度向量 recorder（`nodes × dofs`）：2D 三节点悬臂梁 10 步 `width = nodes.length*dofs.length = 4`、`values` 扁平（第 s 样本第 c 通道 = `values[s*width+c]`，节点外层/dof 内层、输入顺序保持、允许重复）、通道与标量记录器逐位一致；时程 disp/vel/accel/reaction 四响应；`every=2/3/20` 过滤；静态 + 时程奇/偶中断快照续算逐字节、畸形 JSON、旧快照；参数校验矩阵、`envelopeRecorder` 不支持向量、`toCSV` 多列（`time,c0,...,c{width-1}`） |
| `corotational_beam.js` | 共旋弹性梁 `CorotationalBeam2D`（2D 有限转动几何非线性）：小变形极限 vs `ElasticBeamColumn2D`、`Linear` 一步切线、`m.addCorotBeam2d`；大变形悬臂端力 2 级（`Fy=−50` / `−400`，`u_tip/L=0.3971`）、端弯矩 90° 弯卷、斜梁组合、加载→卸载可逆、两单元链；竖柱 Corot vs PΔ/Linear；刚体 30°/90°/150° 零内力、切线 FD；LoadControl 7 算法/DC 6 算法/ArcLength/MinUnbalDispNorm；质量/eigen/时程 5 积分器/大变形 Newmark/modalDamping/responseSpectrum；recorder/envelope、校验错误、快照往返/大变形中途续算/旧快照/畸形 |
| `recorder_sampling.js` | recorder 采样定时器 `every`（每 k 个成功步采样）：2D 悬臂梁 `every=1` 参考 vs `every=2/3/20` 过滤逐位对照、Envelope 手算、`run(1)×7 == run(7)`、6 步连续 vs 奇/偶中途 `toJSON`/`saveBinary` 快照相位续算逐字节一致、选项校验（`0`/负/小数/字符串/`NaN`/Inf/`null`）与快照畸形/旧快照兼容 |
| `penalty_constraints.js` | 罚函数约束法（`method:"penalty"` + `alpha` 缺省 `1e8`）：equalDOF 1D 变换法对照 + `α=1e4/1e6/1e8` 误差 `∝1/α`、约束力/平衡；2D/3D、bar 2D、beam 2D 杠杆项 / 3D 刚体运动学；LoadControl（Linear/Newton/Broyden）、DisplacementControl、ArcLength、失败回滚；校验/混用/隔板/不支持路径；快照 JSON+二进制往返/续算/transform 字节不变/旧快照/畸形（54/54 checks） |
| `recorder_file_sink.js` | recorder 文件 sink（Node 入口 `sink` 选项：CSV/text 落盘）：2D 悬臂梁 5 步 scalar/vector/text/`every=2`/元素字段 sink 创建初文件（仅表头）+ 每次 `Analysis.run()` 成功后文件 == `rec.toCSV()`（覆盖写累积、多列/采样原样）；transient/`run(0)`/`flushSink()`；非法 sink/`envelopeRecorder`/目录不存在/`run` 抛错不刷新/刷新写失败；快照不含 sink；浏览器入口静态拦截检查 + d.ts；写 `os.tmpdir()` 临时目录并清理（34/34 checks） |

## 示例 A：`Steel01` 单杆拉伸 + Newton 迭代

```js
import { Model, Steel01, Truss, NewtonRaphson } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 100, 0);
n1.fix("all");
n2.fix("uy");                                   // 单杆：只留 ux 自由

const bar = m.addElement(
  new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 60, E: 29000, b: 0.01 }) }),
);
m.plainPattern().nodalLoad(n2, { fx: 30 });      // Linear 序列：t = 1 → P=30, t = 2 → P=60 …

const a = m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }) });
for (let k = 1; k <= 4; k++) {
  const r = a.run(1);
  console.log(k, n2.disp()[0].toFixed(6), bar.axialForce().toFixed(4), r.iterations);
}
```

荷载小于 `Fy·A` 时位移随 `P` 线性增长；越过屈服后每步位移增量变为原来的 `1/b` 倍（`b = 0.01` → 切线刚度只有弹性的 1%）。

## 示例 B：纤维柱 pushover（位移控制）

```js
import {
  Model, Concrete01, Steel01, FiberSection, RectPatch, StraightLayer,
  DispBeamColumn2D, Lobatto, ConstantSeries, DisplacementControl, NewtonRaphson,
} from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 0, 100);                 // 悬臂柱高 100
n1.fix("all");

const conc = new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });
const sec = new FiberSection({
  patches: [new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 10, nz: 1, material: conc })],
  layers: [
    new StraightLayer({ n: 3, area: 0.8, y: 8, z: [-8, 0, 8], material: steel }),
    new StraightLayer({ n: 3, area: 0.8, y: -8, z: [-8, 0, 8], material: steel }),
  ],
});
const col = m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: sec, integration: new Lobatto({ points: 5 }) }));

// ① 轴压 −80（恒载）
const pAxial = m.plainPattern(new ConstantSeries());
pAxial.nodalLoad(n2, { fy: -80 });
m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }) }).run(1);

// ② 侧向参考荷载 Fx = 1 + 位移控制（每步 ux += 0.05，共 80 步 → 4.0）
m.plainPattern().nodalLoad(n2, { fx: 1 });
const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});
for (let k = 0; k < 80; k++) {
  const r = a.run(1);              // r.time = 参考荷载因子（= 底部剪力）
  if ((k + 1) % 10 === 0) {
    const [N, Mi] = col.basicForce();     // [轴力, 杆端弯矩…]；Mi = 底部弯矩
    console.log(n2.disp()[0].toFixed(2), r.time.toFixed(2), Mi.toFixed(1));
  }
}
```

`ForceBeamColumn2D` 的用法完全一样，只是把 `new DispBeamColumn2D(...)` 换成 `new ForceBeamColumn2D(...)`（默认积分 `Lobatto({ points: 3 })`）。

## 示例 C：Example 6.1 · 2D 实体简支梁（`FourNodeQuad`）

```js
import { Model, ElasticIsotropic, FourNodeQuad, ConstantSeries } from "fea.js";

const nx = 8, ny = 2, L = 40, H = 10;
const m = new Model({ ndm: 2, ndf: 2 });
const nodes = [];
for (let j = 0; j <= ny; j++)
  for (let i = 0; i <= nx; i++) nodes.push(m.addNode(1 + j * (nx + 1) + i, (L * i) / nx, (H * j) / ny));

nodes[0].fix("ux", "uy");          // 左下铰支
nodes[nx].fix("uy");               // 右下滚动

const mat = new ElasticIsotropic({ E: 1000, nu: 0.25 });
for (let j = 0; j < ny; j++)
  for (let i = 0; i < nx; i++) {
    const a = 1 + j * (nx + 1) + i;
    m.addElement(new FourNodeQuad({
      nodes: [nodes[a - 1], nodes[a], nodes[a + nx + 1], nodes[a + nx]],
      material: mat, thickness: 1, type: "PlaneStrain",
    }));
  }

const l1 = nx / 2 + 1, l2 = l1 + ny * (nx + 1);
const p = m.plainPattern(new ConstantSeries());
p.nodalLoad(nodes[l1 - 1], { fy: -1 });   // 底中节点 5
p.nodalLoad(nodes[l2 - 1], { fy: -1 });   // 顶中节点 23

m.analysis("static", { solver: "bandGeneral" }).run(1);
console.log(nodes[l1 - 1].disp());        // [1.045290e-2, -3.235626e-2]
console.log(m.reactions());               // 总反力 [0, +2]（每个支座 +1）
```

实体单元用 `el.stress()` / `el.strain()` 读取各 Gauss 点应力 / 应变；`p.eleLoad(el, ...)` 可施加体荷载
（`bodyForce`）或边荷载（`surfaceLoad`，`edge` 为 1-based 边号，`values` 为全局坐标面力，2D 乘厚度）。

## 示例 D：Example 8.1 · 3D 砖悬臂（`Brick`）+ 3D `eleLoad`

```js
import { Model, ElasticIsotropic, Brick, SSPbrick, SSPquad, LinearSeries, ConstantSeries } from "fea.js";

const m = new Model({ ndm: 3, ndf: 3 });
const nodes = [];
for (let k = 0; k <= 6; k++)
  for (let j = 0; j <= 2; j++)
    for (let i = 0; i <= 2; i++) {
      const tag = 1 + k * 9 + j * 3 + i;
      nodes[tag] = m.addNode(tag, -1 + i, -1 + j, (10 * k) / 6);
    }
for (let t = 1; t <= 9; t++) nodes[t].fix("ux", "uy", "uz");   // z=0 面固定

const mat = new ElasticIsotropic({ E: 100, nu: 0.25 });
for (let k = 0; k < 6; k++)
  for (let j = 0; j < 2; j++)
    for (let i = 0; i < 2; i++) {
      const b = 1 + k * 9 + j * 3 + i;
      m.addElement(new Brick({
        nodes: [nodes[b], nodes[b + 1], nodes[b + 4], nodes[b + 3],
                nodes[b + 9], nodes[b + 10], nodes[b + 13], nodes[b + 12]],
        material: mat,
      }));
    }

const p = m.plainPattern(new LinearSeries());
p.nodalLoad(nodes[63], { fx: 0.1, fy: 0.1 });                  // 5 步 → 末步总荷载 (0.5, 0.5, 0)
m.analysis("static", { solver: "bandGeneral" }).run(5);
console.log(nodes[63].disp());                                 // ≈ [0.980388, 0.980388, -0.291947]

// 3D 实体荷载（bodyForce / surfaceLoad face 1..6）
const p3 = m.plainPattern(new ConstantSeries());
p3.eleLoad(elBrick, { type: "bodyForce", values: [0, 0, -1] });
p3.eleLoad(elBrick, { type: "surfaceLoad", face: 2, values: [0, 0, -2] });
```

`SSPbrick`（单点稳定化六面体）与 `SSPquad`（2D 单点稳定化四边形）的用法分别同 `Brick` 与
`FourNodeQuad`；单点单元的 `el.stress()` / `el.strain()` 分别返回 6 元与 3 元（单积分点）。

## 示例 E：Example 7.1 · 3D 曲面壳屋顶（`ShellMITC4`）

```js
import { Model, ElasticMembranePlateSection, ShellMITC4, LinearSeries } from "fea.js";

const m = new Model({ ndm: 3, ndf: 6 });
const nodes = [];
for (let c = 0; c < 3; c++) {
  const sgn = c - 1;                       // -1, 0, +1
  for (let r = 0; r < 9; r++) {
    const z = 5 * r;
    const q = 1 - ((z - 20) / 20) ** 2;    // 0 → 1 → 0
    nodes.push(m.addNode(1 + c * 9 + r, sgn * (20 - 10 * q), 10 * q, z));
  }
}
const sec = new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
for (let c = 0; c < 2; c++)
  for (let r = 0; r < 8; r++) {
    const a = c * 9 + r;
    m.addElement(new ShellMITC4({ nodes: [nodes[a], nodes[a + 1], nodes[a + 10], nodes[a + 9]], section: sec }));
  }
for (let c = 0; c < 3; c++) for (const r of [0, 8]) nodes[c * 9 + r].fix("ux", "uy", "uz", "ry", "rz");

const p = m.plainPattern(new LinearSeries());
p.nodalLoad(nodes[4], { fy: -0.25 });
p.nodalLoad(nodes[13], { fy: -0.5 });
p.nodalLoad(nodes[22], { fy: -0.25 });
m.analysis("static", { solver: "bandGeneral" }).run(5);
console.log(nodes[13].disp());   // ≈ [0, -0.0161535, 0, 0, 0, 0]（5 步总荷载 fy = -5）
```

壳剪力墙 + 刚性隔板（`rigidDiaphragm({ direction: 2, master: n8, nodes: [n7, n9] })`，法向 y 即 xz 平面）
见 `examples/shell_wall_diaphragm.js` 与[分析](analysis.md) 中「刚性隔板」一节；完整数值表见
[示例集合](examples.md) 与 `examples/README.md`。

## 示例 F：JS class 自定义单轴材料（`js_material_damper.js`）

用 `registerUniaxialMaterial(name, proto)` 注册原型对象，再以材料规格 `{ kind, ...参数 }` 使用
（详见[材料](materials.md)「自定义单轴材料（JS 类注册）」）：

```js
import { registerUniaxialMaterial, Model, Truss, NewtonRaphson, DisplacementControl } from "fea.js";

const MyDamperProto = {
  trial: 0, epsP: 0, sig: 0, tan: 0,
  setTrialStrain(strain) {
    this.trial = strain;
    let sig = this.E * (strain - this.epsP), tan = this.E;
    if (sig > this.Fy) { sig = this.Fy; this.epsP = strain - this.Fy / this.E; tan = 0; }
    else if (sig < -this.Fy) { sig = -this.Fy; this.epsP = strain + this.Fy / this.E; tan = 0; }
    this.sig = sig; this.tan = tan;
  },
  stress() { return this.sig; },
  tangent() { return this.tan; },
  commit() { this.commitEpsP = this.epsP; },
  revert() { this.epsP = this.commitEpsP; },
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

也可放进 `FiberSection` 的 `RectPatch` / `CircPatch` / `StraightLayer` 供 `DispBeamColumn2D` 等
纤维梁使用（每根纤维独立克隆一份状态）。完整脚本（`Truss` 循环 + 纤维悬臂梁 pushover）见
仓库 `examples/js_material_damper.js`。

## 示例 G：模型快照与恢复（`save_restore_pushover.js`）

模型跑 5 步后保存，恢复后再跑 5 步；与不中断连续跑 10 步比较（位移、反力、单元基本力、截面力、迭代次数）。

```js
const json = m.toJSON();                 // 可读 JSON（可存文件/传输）
const bytes = m.saveBinary();            // Uint8Array 二进制快照（更紧凑）

const m2 = Model.fromJSON(json);         // 或 Model.loadBinary(bytes)
const n2 = m2.node(2), el = m2.element(1);
m2.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
}).run(1);                              // 从保存的 trial/commit 状态继续
```

- 快照大小（示例步 5）：JSON 101,811 字符 ↔ 二进制 47,647 B；往返逐字节一致。
- 示例连续 10 步 vs 中断恢复：步 6–10 最大差 **0.000e+0**（JSON 与二进制均 0）。
- 支持：节点全状态、8 种内置单轴材料、`ElasticIsotropic`、`FiberSection2D`、`ElasticMembranePlateSection`、
  12 种内置单元、`PlainPattern`（系列 + 节点荷载与 `eleLoad` 折算条目 + `loadConst` 冻结）、
  隔板、Rayleigh 4 项与缓存、TRBDF2 奇偶/历史。
- 不支持（明确 `unimplemented`）：`recorder`/`envelopeRecorder`/`uniformExcitation` 非空、
  插件与 JS class 自定义对象；求解器/积分器/步长等分析配置不保存（恢复后重新 `analysis(...)`）。

完整脚本见 `examples/save_restore_pushover.js`。

## 示例 H：BoucWen 与 Concrete04 单轴材料（`materials_boucwen_concrete04.js`）

两种内置单轴材料可直接用于 `Truss` 或纤维截面任意材料位置（也支持 `{ kind: "BoucWen" | "Concrete04", ... }` 规格）。

```js
const bw = new BoucWen({
  alpha: 0.02, ko: 1000, n: 1, gamma: 0.5, beta: 0.5,
  Ao: 1, deltaA: 0.05, deltaNu: 0.02, deltaEta: 0.02,
});
// 需从 "fea.js" 引入使用的类：Model / Truss / DisplacementControl / NewtonRaphson /
// FiberSection / RectPatch / StraightLayer / DispBeamColumn2D / Lobatto / BoucWen / Concrete04
const c4 = new Concrete04({
  fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000,
  ft: 0.4, etu: 0.001, beta: 0.5,
});

// 单轴循环（位移控制）
const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
n1.fix("all"); n2.fix("uy");
const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: c4 }));
m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.0002 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
}).run(10);
console.log(el.axialForce());
```

也可放进 `FiberSection` 的 `RectPatch` / `CircPatch` / `StraightLayer` 供 `DispBeamColumn2D` 等纤维梁使用：

```js
const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 0, 2);
n1.fix("all"); n2.fix("ux", "uy");
const section = new FiberSection({
  patches: [
    new RectPatch({
      yI: -0.1, zI: -0.1, yJ: 0.1, zJ: 0.1, ny: 4, nz: 4,
      material: new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000 }),
    }),
  ],
  layers: [
    new StraightLayer({
      n: 2, area: 0.001, y: 0.08, z: [-0.08, 0.08],
      material: new BoucWen({
        alpha: 0.02, ko: 1000, n: 1, gamma: 0.5, beta: 0.5,
        Ao: 1, deltaA: 0.05, deltaNu: 0.02, deltaEta: 0.02,
      }),
    }),
  ],
});
```

- `BoucWen`：Bouc–Wen–Baber–Noori 光滑滞回 + 强度/刚度退化；`F = α·ko·ε + (1−α)·ko·z`，每步隐式后向 Euler + Newton；
  9 个参数全部必填。示例 40 步闭环：`peak σ=46.945879`、`min σ=-47.125582`、闭环耗能 `0.095365`。
- `Concrete04`：Popovics 受压 + Karsan–Jirsa 卸载/再加载 + 指数受拉软化；`fpc/epsc0/epscu` 为负、`Ec0 > |fpc/epsc0|`、
  `ft≥0、etu≥0、0<beta≤1`；示例 18 步循环：受压峰值 `-4.000000`、受拉峰值 `0.400000`、闭环耗能 `0.009177`。
- 快照：两者均支持 `m.toJSON()` / `m.saveBinary()`，恢复续算与连续路径一致。
- 完整脚本：仓库 `examples/materials_boucwen_concrete04.js`（含单轴循环与纤维截面压弯三段）。
