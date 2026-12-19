# fea.js examples

可运行示例（ESM，`import ... from "fea.js"`）。每个示例都有对应的 golden 对拍测试。

| 文件 | 内容 | 测试 | golden |
|---|---|---|---|
| [`example1_1.js`](example1_1.js) | Example 1.1 · 2D 三杆桁架（`ndm=2, ndf=2`），单步线弹性静力 | `tests/js/l1_example1_1.test.ts` | `tests/golden/L1_example1_1.json` |
| [`truss_3d.js`](truss_3d.js) | 3D 三脚架桁架（`ndm=3, ndf=3`），单步线弹性静力 | `tests/js/l1_truss_3d.test.ts` | `tests/golden/L1_truss_3d.json` |
| [`multistep_loadcontrol.js`](multistep_loadcontrol.js) | 多步 LoadControl：`LinearSeries`（默认）/ `ConstantSeries` / `LinearSeries({factor})` 时间序列 | `tests/js/l1_multistep.test.ts` | `tests/golden/L1_multistep.json` |
| [`queries.js`](queries.js) | 查询类 API：`n.isFixed()` · `m.systemMatrix()` · `e.force()` | `tests/js/l1_queries.test.ts` | —（解析值 + golden 反力） |
| [`cantilever_beam2d.js`](cantilever_beam2d.js) | **M2** · `ElasticBeamColumn2D` + `Linear2D`：2D 悬臂梁（`ndm=2, ndf=3`），`PL³/3EI` 闭合解 | `tests/js/l2_beam2d.test.ts` | `tests/golden/L2_beam2d.json` |
| [`steel01_bar.js`](steel01_bar.js) | **M2-02** · `Steel01` + `NewtonRaphson`：单杆 5 步拉伸（弹性 → 屈服 → 硬化），迭代次数对 OpenSees | `tests/js/l2_steel01.test.ts` | `tests/golden/L2_steel01.json` |
| [`moment_curvature.js`](moment_curvature.js) | **M2-03** · `FiberSection`(Concrete01+Steel01) + `ZeroLengthSection` + `DisplacementControl`：轴压 −100 后 30 步弯矩–曲率（κ→6e-4） | `tests/js/l2_moment_curvature.test.ts` | `tests/golden/L2_moment_curvature.json` |
| [`pushover_column.js`](pushover_column.js) | **M2-04** · `DispBeamColumn2D`(纤维截面 Concrete01+Steel01, `Lobatto` 5) + `DisplacementControl`：纤维柱侧向 pushover 80 步（ux→4.0） | `tests/js/l2_pushover.test.ts` | `tests/golden/L2_pushover.json` |

## 运行

```bash
# 一次：装 JS 依赖 + 构建 wasm 包（需要 ~/.cargo/bin 在 PATH 里）
pnpm install
pnpm build:js

node examples/example1_1.js
node examples/truss_3d.js
node examples/cantilever_beam2d.js
node examples/steel01_bar.js
node examples/moment_curvature.js
node examples/pushover_column.js
```

## 预期输出

```text
$ node examples/example1_1.js
run(1): ok=true steps=1 iterations=[1]
node 4 disp  : [0.530093, -0.177894]
reactions    : [-26.361113, -35.148151, -34.527793, 46.037058, -39.111093, 39.111093]  (nodes 1,2,3 × ux,uy; node 4 free ⇒ ≈0)
axial forces : [43.935189, -57.546322, -55.311439]  (tension +)
```

```
$ node examples/truss_3d.js
apex disp (ux, uy, uz): [0.002015, 0.000437, -0.001344]
reactions (nodes 1–3) : [0.625000, 0.625000, 1.250000, -12.500000, 7.500000, 15.000000, 1.875000, -3.125000, 3.750000]
axial forces          : [-1.5309, -20.9165, -5.2291]
```

```
$ node examples/multistep_loadcontrol.js
LinearSeries (default)   : [ 1, 2, 3 ]
ConstantSeries           : [ 1, 1, 1 ]
LinearSeries({factor: 2}) : [ 2, 4, 6 ]
```

```
$ node examples/queries.js
n1.isFixed('ux') = true   n1.isFixed(2) = true
n2.isFixed('ux') = false   n2.isFixed('uy') = true
systemMatrix: n=4, triplets=4
  K[0, 0] = 50
  K[0, 2] = -50
  K[2, 0] = -50
  K[2, 2] = 50
n2.disp()      = [ 1, 0 ]
e.axialForce() = 50
e.force()      = [ -50, 0, 50, 0 ]
```

```
$ node examples/cantilever_beam2d.js
run(1): ok=true steps=1 iterations=[1] time=1
node 2 disp  : [0.000000, -1.920000, -0.024000]   (uy = −PL³/3EI = −1.92, rz = −PL²/2EI = −0.024)
reactions    : [0.000000, 10.000000, 1200.000000]   (node 1; node 2 free ⇒ ≈0)
el.force()   : [0.000000, 10.000000, 1200.000000, 0.000000, -10.000000, 0.000000]   (global end forces = K_e d)
basicForce   : [0.000000, 1200.000000, 0.000000]   ([N, M_i, M_j])
basicDeform. : [0.000000, 0.016000, -0.008000]   ([δ, θ_i', θ_j'])
```

```
$ node examples/steel01_bar.js
step   P     ux        axial     iterations
   1    5  0.050000    5.0000  [2]
   2   10  0.100000   10.0000  [2]
   3   15  1.100000   15.0000  [3]
   4   20  2.100000   20.0000  [2]
   5   25  3.100000   25.0000  [2]
```

```
$ node examples/moment_curvature.js
axial step: ux=-4.194206e-5  N=-100.0000
step     kappa        M          ux        iters
   1  2.0000e-5    1035.37  2.8225e-5  [4]  (N=-100.00)
   5  1.0000e-4    2426.85  5.8054e-4  [4]  (N=-100.00)
  10  2.0000e-4    3070.85  1.4313e-3  [4]  (N=-100.00)
  15  3.0000e-4    3138.22  2.3550e-3  [4]  (N=-100.00)
  20  4.0000e-4    3200.89  3.2716e-3  [4]  (N=-100.00)
  25  5.0000e-4    3257.11  4.1843e-3  [3]  (N=-100.00)
  30  6.0000e-4    3286.64  5.1891e-3  [5]  (N=-100.00)
```

```
$ node examples/pushover_column.js
axial: uy=-4.649536e-3  R1y=80.0000
step   ux       uy        baseV     baseM      N        iters
   1  0.050  -4.1426e-3    7.2865     728.65   -80.00  [5]
  10  0.500  2.9736e-2   32.6344    3263.44   -80.00  [4]
  20  1.000  7.2474e-2   51.7529    5175.29   -80.00  [3]
  30  1.500  1.2632e-1   57.4460    5744.60   -80.00  [4]
  40  2.000  1.9082e-1   58.6298    5862.98   -80.00  [4]
  50  2.500  2.5652e-1   59.3289    5932.89   -80.00  [4]
  60  3.000  3.1824e-1   59.8058    5980.58   -80.00  [4]
  70  3.500  3.7894e-1   60.2293    6022.93   -80.00  [4]
  80  4.000  4.3829e-1   60.5857    6058.57   -80.00  [3]
section deformation (5 IPs, [eps0, kappa]): first kappa=-1.0486e-3, last kappa=-3.0277e-4
```
