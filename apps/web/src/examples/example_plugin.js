// SPDX-License-Identifier: MIT OR Apache-2.0
// 示例 · WASM 插件：运行时 fetch `/plugins/my-damper/plugin.wasm`（BoucWen-like 单轴材料 MyDamper），
// 注册后进入 FiberSection + DispBeamColumn2D 悬臂梁 pushover（10 步位移控制，模型同四形态 Gate）。
const {
  Model,
  FiberSection,
  RectPatch,
  DispBeamColumn2D,
  Lobatto,
  DisplacementControl,
  NewtonRaphson,
} = fea;

// 1) 运行时加载 wasm 插件（浏览器 / Worker 内 fetch 静态资源；manifest 描述材料名）
//    路径相对 Worker 资源目录的上一级（部署在子路径如 /fea.js/demo/ 时仍指向 <base>plugins/...）。
const pluginUrl = new URL("../plugins/my-damper/plugin.wasm", self.location.href).href;
const info = await fea.loadWasmPlugin(pluginUrl, {
  manifest: {
    name: "my-damper",
    version: "0.1.0",
    abi_version: 1,
    kind: "uniaxial",
    materials: [{ name: "MyDamper", kind: "uniaxial" }],
  },
});

// 2) 悬臂梁：节点 1 (0,0) 固支、节点 2 (100,0)；纤维截面 RectPatch 4×1，材料 = 插件材料 MyDamper
const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 100, 0);
n1.fix("all");

const section = new FiberSection({
  patches: [
    new RectPatch({
      yI: -1,
      zI: -0.5,
      yJ: 1,
      zJ: 0.5,
      ny: 4,
      nz: 1,
      material: { kind: info.name },
    }),
  ],
});
const el = m.addElement(
  new DispBeamColumn2D({ i: n1, j: n2, section, integration: new Lobatto({ points: 5 }) }),
);

// 3) 参考荷载（节点 2 横向 +1）+ 位移控制：节点 2 uy 每步 +0.5，共 10 步
m.plainPattern().nodalLoad(n2, { fy: 1 });
const a = m.analysis("static", {
  solver: "bandGeneral",
  integrator: new DisplacementControl({ node: n2, dof: "uy", step: 0.5 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
});

const nodes = [n1, n2];
const snap = () => nodes.flatMap((n) => Array.from(n.disp()));
const frames = [{ label: "t = 0", u: new Array(nodes.length * 3).fill(0) }];
const iterations = [];
const steps = 10;
for (let k = 1; k <= steps; k++) {
  const res = a.run(1);
  iterations.push(...Array.from(res.iterations));
  frames.push({ label: `Step ${k} (uy = ${(0.5 * k).toFixed(1)})`, u: snap() });
}

const d2 = n2.disp();
const bf = el.basicForce();
const tFinal = a.time;
const fmt = (v) => Array.from(v, (x) => x.toFixed(6)).join(", ");

return {
  title: "WASM Plugin · MyDamper Cantilever Pushover",
  ndm: 2,
  ndf: 3,
  mesh: {
    nodes: [
      { tag: 1, x: 0, y: 0, z: 0 },
      { tag: 2, x: 100, y: 0, z: 0 },
    ],
    elements: [{ type: "beam", nodes: [1, 2], group: "Cantilever column" }],
  },
  supports: [{ node: 1, fixed: [0, 1, 2] }],
  loads: [{ node: 2, values: [0, 1, 0] }],
  frames,
  summary: {
    ok: true,
    steps,
    iterations,
    maxDisp: { value: Math.hypot(d2[0], d2[1]), node: 2 },
    extra: {
      "Plugin": `${info.name} (${info.kind}, ABI v${info.abiVersion})`,
      "Plugin source": pluginUrl,
      "Material model": "WASM plugin (MyDamper, BoucWen-like)",
      "Tip displacement [ux, uy, rz]": `[${fmt(d2)}]`,
      "Tip rotation rz": d2[2].toFixed(8),
      "End moment Mj": bf[2].toFixed(8),
      "Load factor t": tFinal.toExponential(6),
    },
  },
  logs: [
    `loaded wasm plugin ${info.name} (abi ${info.abiVersion}) from ${pluginUrl}`,
    `kind=${info.kind} materials=[${info.materials.join(", ")}]`,
    `${steps} steps completed: iterations=[${iterations}] node 2 uy=${d2[1].toFixed(6)} rz=${d2[2].toFixed(8)}`,
  ],
};
