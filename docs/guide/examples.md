# 示例（Examples）

所有示例都是可运行的 ESM 文件，位于仓库根目录 [`examples/`](../../examples/)：

```bash
pnpm install && pnpm build:js   # 一次
node examples/example1_1.js
node examples/truss_3d.js
node examples/multistep_loadcontrol.js
node examples/queries.js
node examples/cantilever_beam2d.js
node examples/steel01_bar.js
node examples/moment_curvature.js
node examples/pushover_column.js
```

| 示例 | 内容 | 测试（读同一个 golden） | golden |
|---|---|---|---|
| [`example1_1.js`](../../examples/example1_1.js) | Example 1.1 · 2D 三杆桁架，`ndm=2, ndf=2` | `tests/js/l1_example1_1.test.ts` | `tests/golden/L1_example1_1.json` |
| [`truss_3d.js`](../../examples/truss_3d.js) | 3D 三脚架桁架，`ndm=3, ndf=3` | `tests/js/l1_truss_3d.test.ts` | `tests/golden/L1_truss_3d.json` |
| [`multistep_loadcontrol.js`](../../examples/multistep_loadcontrol.js) | 多步 LoadControl：`LinearSeries` / `ConstantSeries` / factor | `tests/js/l1_multistep.test.ts` | `tests/golden/L1_multistep.json` |
| [`queries.js`](../../examples/queries.js) | 查询：`isFixed` / `systemMatrix` / `force` | `tests/js/l1_queries.test.ts` | —（解析值） |
| [`cantilever_beam2d.js`](../../examples/cantilever_beam2d.js) | **M2** · `ElasticBeamColumn2D` + `Linear2D` 悬臂梁（`PL³/3EI`） | `tests/js/l2_beam2d.test.ts` | `tests/golden/L2_beam2d.json` |
| [`steel01_bar.js`](../../examples/steel01_bar.js) | **M2-02** · `Steel01` + `NewtonRaphson` 单杆 5 步拉伸 | `tests/js/l2_steel01.test.ts` | `tests/golden/L2_steel01.json` |
| [`moment_curvature.js`](../../examples/moment_curvature.js) | **M2-03** · `FiberSection`（Concrete01 + Steel01）+ `ZeroLengthSection` + `DisplacementControl` 弯矩–曲率 30 步 | `tests/js/l2_moment_curvature.test.ts` | `tests/golden/L2_moment_curvature.json` |
| [`pushover_column.js`](../../examples/pushover_column.js) | **M2-04** · `DispBeamColumn2D`（纤维截面 + `Lobatto` 5）+ `DisplacementControl` 侧向 pushover 80 步 | `tests/js/l2_pushover.test.ts` | `tests/golden/L2_pushover.json` |

## 1. `example1_1.js` · 2D 三杆桁架

模型：节点 1 (0,0)、2 (144,0)、3 (168,0) 固定，节点 4 (72,96) 自由；三根杆 `E=3000`，`A = 10 / 5 / 5`；
节点 4 受 `(Fx, Fy) = (100, −50)`。

```js
const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 144, 0);
const n3 = m.addNode(3, 168, 0);
const n4 = m.addNode(4, 72, 96);
n1.fix("ux", "uy"); n2.fix("ux", "uy"); n3.fix("ux", "uy");

const steel = new Elastic({ E: 3000 });
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 5,  material: steel }));
const e3 = m.addElement(new Truss({ i: n3, j: n4, A: 5,  material: steel }));

const p = m.plainPattern();
p.nodalLoad(n4, { fx: 100, fy: -50 });

const a = m.analysis("static", { solver: "bandSPD" });
a.run(1);
```

**输出**（OpenSeesPy 3.8.0 对拍，rtol 1e-10）：

| 量 | 值 |
|---|---|
| `n4.disp()` | `[0.5300927771322838, −0.1778936384693177]` |
| `m.reactions()`（节点 1–3） | `(−26.361113, −35.148151)`, `(−34.527793, 46.037058)`, `(−39.111093, 39.111093)` |
| `e1/e2/e3.axialForce()` | `43.935189`（拉）, `−57.546322`（压）, `−55.311439`（压） |

## 2. `truss_3d.js` · 3D 三脚架桁架

节点 1 (0,0,0)、2 (4,0,0)、3 (0,4,0) 固定；顶点 4 (1.5,1.5,3) 自由；杆 `E=29000`，`A = 2 / 1.5 / 1.5`；
节点 4 受 `(10, −5, −20)`。

**输出**：

| 量 | 值 |
|---|---|
| `n4.disp()` | `[0.0020145866915523463, 0.0004368334087564064, −0.0013444891863884745]` |
| `e1/e2/e3.axialForce()` | `−1.530931`, `−20.916501`, `−5.229125` |
| Σ 反力 | `(−10, +5, +20)`（与荷载平衡） |

## 4. `moment_curvature.js` · 纤维截面弯矩–曲率

24×24 矩形截面（`y,z ∈ [−12,12]`）混凝土 `RectPatch(10×1)` + 上下各 3 根 `A=0.6` @ `y=±9, z=−9/0/9`；
`Concrete01(−4, −0.002, −0.5, −0.02)` · `Steel01(60, 29000, 0.01)`；两节点重合，节点 1 固定、节点 2 固定 `uy`，
`ZeroLengthSection`。先轴压 −100（Constant 序列），再 `DisplacementControl` 在 `rz` 上 30 步 × 2e-5。

**输出**：

| 量 | 值 |
|---|---|
| 轴压步 `ux` / `N` | `−4.194206e-5` / `−100.0` |
| 步 1（κ=2e-5） | `M = 1035.37`，`ux = 2.8225e-5` |
| 步 10（κ=2e-4） | `M = 3070.85`，`ux = 1.4313e-3` |
| 步 20（κ=4e-4） | `M = 3200.89`，`ux = 3.2716e-3` |
| 步 30（κ=6e-4） | `M = 3286.64`，`ux = 5.1891e-3` |

## 5. `pushover_column.js` · 纤维柱侧向 pushover

竖向悬臂柱 (0,0)–(0,100)，底固支；20×20 截面（`RectPatch 10×1` `Concrete01` + 上下各 3 根 `A=0.8` @ `y=±8` `Steel01`）；
`DispBeamColumn2D` + `Lobatto({ points: 5 })`。先轴压 −80（Constant），再 `DisplacementControl` 在 `ux` 上加 0.05 × 80 步（到 4.0）。

**输出**（Lobatto 5；golden 同值）：

| 步 | `ux` | `uy` | 基底剪力（−R1x） | `Mi` | `N` |
|---|---|---|---|---|---|
| 1 | 0.05 | −4.1426e-3 | 7.2865 | 728.65 | −80.0 |
| 10 | 0.5 | 2.9736e-2 | 32.6344 | 3263.44 | −80.0 |
| 20 | 1.0 | 7.2474e-2 | 51.7529 | 5175.29 | −80.0 |
| 40 | 2.0 | 0.19082 | 58.6298 | 5862.98 | −80.0 |
| 80 | 4.0 | 0.43829 | 60.5857 | 6058.57 | −80.0 |

## 6. 这些数字怎么来的

- `oracle/cases/L1_*.py` 用 OpenSeesPy 3.8.0 建同一个模型 → `oracle/gen.py` 写出 `tests/golden/*.json`（仅开发机，不入发布物）。
- Rust 集成测试 `crates/feajs-api/tests/l1_*.rs` 与 JS 测试 `tests/js/l1_*.test.ts`（`pnpm test` / vitest）都读同一份 golden 做断言。
- 每条 golden 都带 `tolerance: { rtol, atol }` 与 `oracle: "openseespy 3.8.0"`。
