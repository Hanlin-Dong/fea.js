// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-11 · TwoNodeLink 两节点连接单元（2D/3D，局部方向单轴材料槽位；null 槽位不耦合）示例。
//
//   node examples/two_node_link.js
//
// 1) 2D 轴向/剪切/转动三槽解析（orientation [0.6,0.8]）、45° 解耦与刚度矩阵、默认方向。
// 2) null 槽位不耦合（slot0 空 / ndf=2 仅剪切）、平行单元叠加、等效 Truss 逐位一致。
// 3) 3D 6 槽 + vecxz（x=(0,0,1), vecxz=(−1,0,0)）与缺省方向/vecxz（beam3d 约定）。
// 4) Steel01 循环（DisplacementControl）与等效 Truss Steel01 逐点一致。
// 5) 分析路径：LoadControl 全算法 / DC / ArcLength / MinUnbalDispNorm、时程 Newmark、eigen、
//    recorder / envelopeRecorder。
// 6) 校验错误（badArgs / nonFinite / 未知键）与快照往返、Steel01 中途恢复续算、旧快照、畸形。
import {
  Model,
  Elastic,
  Steel01,
  Truss,
  TwoNodeLink,
  Linear,
  NewtonRaphson,
  ModifiedNewton,
  NewtonLineSearch,
  Broyden,
  BFGS,
  KrylovNewton,
  LoadControl,
  DisplacementControl,
  ArcLength,
  MinUnbalDispNorm,
  Newmark,
  LinearSeries,
} from "fea.js";

let checks = 0;
let passed = 0;
function check(name, ok, detail) {
  checks++;
  if (!ok) throw new Error(`CHECK FAILED: ${name} — ${detail}`);
  passed++;
  console.log(`  [ok] ${name}${detail ? " — " + detail : ""}`);
}
const near = (a, b, tol = 1e-10) => Math.abs(a - b) <= tol * Math.max(Math.abs(b), 1);
const nearVec = (a, b, tol = 1e-10) => a.length === b.length && a.every((x, i) => near(x, b[i], tol));
function expectCode(fn, code, part) {
  try {
    fn();
  } catch (e) {
    if (e.name !== "FeaError") throw new Error(`expected FeaError, got ${e.name}: ${e.message}`);
    if (e.code !== code) throw new Error(`expected ${code}, got ${e.code}: ${e.message}`);
    if (part !== undefined && !String(e.message).includes(part)) {
      throw new Error(`message ${e.message} should contain ${part}`);
    }
    return e;
  }
  throw new Error(`expected FeaError(${code}) but call succeeded`);
}
const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 30 });
const runLinear = (m, steps = 1) =>
  m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() }).run(steps);

// ---------------------------------------------------------------------------
// 1) 2D 三槽解析 / 45° 解耦 / 默认方向
// ---------------------------------------------------------------------------
console.log("1) 2D 轴向/剪切/转动解析 + 45° 解耦 + 默认方向");
{
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 0);
  n1.fix("all");
  const el = m.addElement(
    new TwoNodeLink({
      i: n1,
      j: n2,
      materials: [new Elastic({ E: 1000 }), new Elastic({ E: 500 }), new Elastic({ E: 300 })],
      orientation: [0.6, 0.8],
    }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 1.2, fy: -0.6, mz: 0.3 });
  runLinear(m);
  check("basicDeformation = [0.00024, -0.00264, 0.001]", nearVec(Array.from(el.basicDeformation()), [0.00024, -0.00264, 0.001], 1e-12));
  check("basicForce = [0.24, -1.32, 0.3]、axialForce = 0.24", nearVec(Array.from(el.basicForce()), [0.24, -1.32, 0.3], 1e-12) && near(el.axialForce(), 0.24, 1e-12));
  check("u2 = [0.002256, -0.001392, 0.001]", nearVec(Array.from(n2.disp()), [0.002256, -0.001392, 0.001], 1e-12));
  check("element force = [−1.2, 0.6, −0.3, 1.2, −0.6, 0.3]", nearVec(Array.from(el.force()), [-1.2, 0.6, -0.3, 1.2, -0.6, 0.3], 1e-11));
}
{
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 0);
  n1.fix("all");
  const el = m.addElement(
    new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 100 }), new Elastic({ E: 200 })], orientation: [1, 1] }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 1 });
  runLinear(m);
  const s2 = Math.SQRT2;
  const K = m.systemMatrix();
  const at = (r, c) => {
    let s = 0;
    for (let i = 0; i < K.values.length; i++) if (K.rowIndices[i] === r && K.colIndices[i] === c) s += K.values[i];
    return s;
  };
  check("45°：d = [1/(100√2), −1/(200√2)]", nearVec(Array.from(el.basicDeformation()), [1 / (100 * s2), -1 / (200 * s2)], 1e-12));
  check("45°：K00=K11=150、K01=K10=−50", near(at(0, 0), 150, 1e-12) && near(at(0, 1), -50, 1e-12) && near(at(1, 1), 150, 1e-12));
}
{
  const m = new Model({ ndm: 2, ndf: 2 });
  const a1 = m.addNode(1, 3, 4);
  const a2 = m.addNode(2, 0, 0);
  a1.fix("all");
  const el = m.addElement(new TwoNodeLink({ i: a1, j: a2, materials: [new Elastic({ E: 100 }), new Elastic({ E: 200 })] }));
  m.plainPattern().nodalLoad(a2, { fx: 1, fy: 2 });
  runLinear(m);
  check("默认方向 j−i=(−3,−4)→x=(−0.6,−0.8)：bd = [−0.022, −0.002]", nearVec(Array.from(el.basicDeformation()), [-0.022, -0.002], 1e-12));
}

// ---------------------------------------------------------------------------
// 2) null 槽位 / 平行单元 / 等效 Truss
// ---------------------------------------------------------------------------
console.log("2) null 槽位 + 平行单元 + 等效 Truss");
{
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 0);
  n1.fix("all");
  n2.fix("ux");
  const el = m.addElement(
    new TwoNodeLink({ i: n1, j: n2, materials: [null, new Elastic({ E: 200 }), new Elastic({ E: 300 })] }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 0, fy: 2, mz: 0.6 });
  runLinear(m);
  check("slot0=null：basicForce = [0, 2, 0.6]、u2 = [0, 0.01, 0.002]", nearVec(Array.from(el.basicForce()), [0, 2, 0.6], 1e-12) && nearVec(Array.from(n2.disp()), [0, 0.01, 0.002], 1e-12));
  check("slot0=null：axialForce → unimplemented", expectCode(() => el.axialForce(), "unimplemented", "axialForce").code === "unimplemented");
}
{
  const mp = new Model({ ndm: 2, ndf: 2 });
  const p1 = mp.addNode(1, 0, 0);
  const p2 = mp.addNode(2, 0, 0);
  p1.fix("all");
  mp.addElement(new TwoNodeLink({ i: p1, j: p2, materials: [new Elastic({ E: 100 }), new Elastic({ E: 200 })] }));
  mp.addElement(new TwoNodeLink({ i: p1, j: p2, materials: [new Elastic({ E: 300 }), null] }));
  mp.plainPattern().nodalLoad(p2, { fx: 4, fy: 6 });
  runLinear(mp);
  check("平行两单元刚度叠加：u2 = [0.01, 0.03]", nearVec(Array.from(p2.disp()), [0.01, 0.03], 1e-12));
}
{
  const build = (link) => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    const el = link
      ? m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1000 })] }))
      : m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 1000 }) }));
    m.plainPattern().nodalLoad(n2, { fx: 10 });
    return { m, n2, el };
  };
  const A = build(true);
  const B = build(false);
  let ok = true;
  for (let s = 1; s <= 5; s++) {
    runLinear(A.m);
    runLinear(B.m);
    ok = ok && nearVec(Array.from(A.n2.disp()), Array.from(B.n2.disp()), 0) && A.el.axialForce() === B.el.axialForce() && near(A.el.axialForce(), 10 * s, 1e-12);
  }
  check("等效 Truss：5 步位移/轴力/杆端力逐位一致（N = 10s）", ok);
}

// ---------------------------------------------------------------------------
// 3) 3D 6 槽 + vecxz / 缺省方向
// ---------------------------------------------------------------------------
console.log("3) 3D 6 槽 + vecxz + 缺省方向/vecxz");
{
  const m = new Model({ ndm: 3, ndf: 6 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, 0, 0, 0);
  n1.fix("all");
  const el = m.addElement(
    new TwoNodeLink({
      i: n1,
      j: n2,
      materials: [100, 200, 300, 400, 500, 600].map((E) => new Elastic({ E })),
      orientation: [0, 0, 1],
      vecxz: [-1, 0, 0],
    }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 1, fy: 2, fz: 3, mx: 0.4, my: 0.5, mz: 0.6 });
  runLinear(m);
  check("3D 局部力 = [3, 2, −1, 0.6, 0.5, −0.4]", nearVec(Array.from(el.basicForce()), [3, 2, -1, 0.6, 0.5, -0.4], 1e-12));
  check("3D 全局位移 = [1/300, 0.01, 0.03, 0.4/600, 0.001, 0.0015]", nearVec(Array.from(n2.disp()), [1 / 300, 0.01, 0.03, 0.4 / 600, 0.001, 0.0015], 1e-12));
  check("3D 杆端力 = [−1,−2,−3,−0.4,−0.5,−0.6, 1,2,3,0.4,0.5,0.6]", nearVec(Array.from(el.force()), [-1, -2, -3, -0.4, -0.5, -0.6, 1, 2, 3, 0.4, 0.5, 0.6], 1e-12));
}
{
  const m = new Model({ ndm: 3, ndf: 6 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, 0, 3, 4);
  n1.fix("all");
  n2.fix("rx", "ry", "rz");
  const el = m.addElement(
    new TwoNodeLink({
      i: n1,
      j: n2,
      materials: [new Elastic({ E: 100 }), new Elastic({ E: 200 }), new Elastic({ E: 300 })],
    }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 1, fy: 2, fz: 3 });
  runLinear(m);
  check("缺省方向 x=(0,0.6,0.8)、vecxz=[0,0,1]：d = [0.036, −0.005, 0.0006667]", nearVec(Array.from(el.basicDeformation()), [0.036, -0.005, 0.2 / 300], 1e-12));
  check("缺省方向：u2 = [0.005, 0.0216−0.0008/1.5, 0.0292]", nearVec(Array.from(n2.disp()).slice(0, 3), [0.005, 0.0216 - 0.0008 / 1.5, 0.0292], 1e-12));
}

// ---------------------------------------------------------------------------
// 4) Steel01 循环
// ---------------------------------------------------------------------------
console.log("4) Steel01 循环（DisplacementControl）vs 等效 Truss Steel01");
{
  const build = (link) => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    const mat = () => new Steel01({ Fy: 2, E: 100, b: 0.05 });
    const el = link
      ? m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [mat(), null], orientation: [1, 0] }))
      : m.addElement(new Truss({ i: n1, j: n2, A: 1, material: mat() }));
    m.plainPattern().nodalLoad(n2, { fx: 1 });
    return { m, n2, el };
  };
  const A = build(true);
  const B = build(false);
  const incs = [0.01, 0.01, 0.01, -0.01, -0.02, -0.01, 0.01, 0.02, 0.03];
  const q = [];
  let ok = true;
  for (const du of incs) {
    for (const M of [A, B]) {
      M.m
        .analysis("static", { integrator: new DisplacementControl({ node: M.n2, dof: "ux", step: du }), algorithm: newton() })
        .run(1);
    }
    ok = ok && A.el.basicForce()[0] === B.el.axialForce() && A.el.axialForce() === B.el.axialForce();
    q.push(Number(A.el.axialForce().toFixed(6)));
  }
  check("9 步循环：TwoNodeLink 与 Truss Steel01 轴力逐位一致", ok);
  const wantQ = [1, 2, 2.05, 1.05, -0.95, -1.95, -0.95, 1.05, 2.15];
  check(
    "循环轴力序列（含屈服/反向/再加载）",
    q.length === wantQ.length && q.every((x, i) => near(x, wantQ[i], 1e-6)),
    q.join(", "),
  );
  check("空槽位 basicForce[1] = basicDeformation[1] = 0", A.el.basicForce()[1] === 0 && A.el.basicDeformation()[1] === 0);
}

// ---------------------------------------------------------------------------
// 5) 分析路径 / recorder / envelope
// ---------------------------------------------------------------------------
console.log("5) 静力全算法 / DC / ArcLength / MinUnbal / 时程 / eigen / recorder");
{
  const build = () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    const el = m.addElement(
      new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1000 }), new Elastic({ E: 500 })], orientation: [1, 0] }),
    );
    m.plainPattern().nodalLoad(n2, { fx: 1, fy: 2 });
    return { m, n2, el };
  };
  const algs = [
    ["Linear", new Linear()],
    ["NewtonRaphson", newton()],
    ["ModifiedNewton", new ModifiedNewton({ tol: 1e-10, maxIter: 120 })],
    ["NewtonLineSearch", new NewtonLineSearch({ tol: 1e-10, maxIter: 30 })],
    ["Broyden", new Broyden({ tol: 1e-10, maxIter: 30 })],
    ["BFGS", new BFGS({ tol: 1e-10, maxIter: 30 })],
    ["KrylovNewton", new KrylovNewton({ tol: 1e-10, maxIter: 30, maxDim: 4 })],
  ];
  let ok = true;
  for (const [name, alg] of algs) {
    const { m, n2, el } = build();
    m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: alg }).run(1);
    ok = ok && near(n2.disp()[0], 0.001, 1e-9) && near(n2.disp()[1], 0.004, 1e-9) && near(el.axialForce(), 1, 1e-8);
    if (!ok) throw new Error(`LoadControl/${name} failed`);
  }
  check("LoadControl 7 算法：u2 = [0.001, 0.004]、N = 1", ok);
  ok = true;
  for (const [name, alg] of algs.slice(1)) {
    const { m, n2, el } = build();
    n2.fix("uy");
    m.analysis("static", { integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.002 }), algorithm: alg }).run(1);
    ok = ok && near(el.axialForce(), 2, 1e-8);
    if (!ok) throw new Error(`DC/${name} failed`);
  }
  check("DisplacementControl 6 非线性算法：N = 2", ok);
  const arc = build();
  arc.n2.fix("uy");
  for (let s = 1; s <= 3; s++) arc.m.analysis("static", { integrator: new ArcLength({ step: 0.002 }), algorithm: newton() }).run(1);
  check("ArcLength 3 步：N = 6", near(arc.el.axialForce(), 6, 1e-8));
  const mu = build();
  mu.n2.fix("uy");
  const muA = mu.m.analysis("static", {
    integrator: new MinUnbalDispNorm({ dlambda1: 1, Jd: 1, minLambda: 1e-4, maxLambda: 5 }),
    algorithm: newton(),
  });
  for (let s = 1; s <= 3; s++) muA.run(1);
  check("MinUnbalDispNorm 3 步：N = P(t)、ux = 0.001·t", near(mu.el.axialForce(), muA.time, 1e-8) && near(mu.n2.disp()[0], 0.001 * muA.time, 1e-9));
}
{
  const build = () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    n2.fix("uy");
    n2.mass({ ux: 1 });
    const el = m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 100 }), null], orientation: [1, 0] }));
    return { m, n2, el };
  };
  const m = build().m;
  const j = JSON.parse(m.toJSON());
  const n = j.nodes.find((x) => x.tag === 2);
  n.disp[0] = n.dispCommit[0] = 1;
  n.accel[0] = n.accelCommit[0] = -100;
  const mv = Model.fromJSON(JSON.stringify(j));
  const nv = mv.node(2);
  const a = mv.analysis("transient", { dt: 0.005, integrator: new Newmark(), algorithm: newton() });
  let maxErr = 0;
  for (let k = 1; k <= 126; k++) {
    a.run(1);
    maxErr = Math.max(maxErr, Math.abs(nv.disp()[0] - Math.cos(10 * k * 0.005)));
  }
  check("时程 Newmark：自由振动 max|u−cos(10t)| = " + maxErr.toExponential(3), maxErr < 2e-3);
  const eig = build().m.eigen(1);
  check("eigen：λ = 100、ω = 10、T = 2π/10", near(eig.eigenvalues[0], 100, 1e-10) && near(eig.frequencies[0], 10, 1e-10));
  const me = build();
  const rAx = me.m.recorder({ element: me.el, field: "axialForce" });
  const rBd = me.m.recorder({ element: me.el, field: "basicDeformation", component: 0 });
  const env = me.m.envelopeRecorder({ element: me.el, field: "basicForce", component: 0 });
  me.m.plainPattern(new LinearSeries({ factor: 1 })).nodalLoad(me.n2, { fx: 1 });
  const ar = me.m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() });
  for (let s = 1; s <= 3; s++) ar.run(1);
  check("recorder：axialForce/basicDeformation 3 步、envelope absMax = 3", rAx.length === 3 && rBd.length === 3 && near(env.absMax(), 3, 1e-12) && rAx.values()[2] === me.el.axialForce());
}

// ---------------------------------------------------------------------------
// 6) 校验错误 / 快照
// ---------------------------------------------------------------------------
console.log("6) 校验错误 + 快照往返/续算/旧快照/畸形");
{
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 0);
  expectCode(() => new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1 })], bogus: 1 }), "badArgs");
  expectCode(() => m.addElement(new TwoNodeLink({ i: n1, j: n1, materials: [new Elastic({ E: 1 })] })), "badArgs", "i and j");
  expectCode(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [] })), "badArgs");
  expectCode(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [null, null] })), "badArgs");
  expectCode(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1 })], orientation: [NaN, 0] })), "nonFinite");
  expectCode(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1 })], orientation: [0, 0] })), "badArgs");
  expectCode(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1 })], vecxz: [0, 0, 1] })), "badArgs", "vecxz");
  check("校验错误：未知键 / i==j / 空或全 null / NaN orientation / 零 orientation / 2D vecxz", true);
  const m3 = new Model({ ndm: 3, ndf: 6 });
  const a1 = m3.addNode(1, 0, 0, 0);
  const a2 = m3.addNode(2, 0, 0, 2);
  const mats = [new Elastic({ E: 1 }), new Elastic({ E: 2 }), new Elastic({ E: 3 })];
  expectCode(() => m3.addElement(new TwoNodeLink({ i: a1, j: a2, materials: mats, vecxz: [0, 0, 1] })), "badArgs");
  expectCode(() => m3.addElement(new TwoNodeLink({ i: a1, j: a2, materials: mats, orientation: [1, 0, 0], vecxz: [2, 0, 0] })), "badArgs");
  m3.addElement(new TwoNodeLink({ i: a1, j: a2, materials: mats, vecxz: [0, 1, 0] }));
  check("3D vecxz：缺省方向平行拒绝、显式平行拒绝、合法 vecxz 通过", true);
}
{
  const build = () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    n2.fix("uy");
    m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [new Steel01({ Fy: 2, E: 100, b: 0.05 }), null], orientation: [1, 0] }));
    m.plainPattern().nodalLoad(n2, { fx: 1 });
    return m;
  };
  const step = (m, du) =>
    m.analysis("static", { integrator: new DisplacementControl({ node: m.node(2), dof: "ux", step: du }), algorithm: newton() }).run(1);
  const incs = [0.01, 0.01, 0.01, -0.01, -0.02, -0.01, 0.01, 0.02, 0.03];
  const cont = build();
  for (const du of incs) step(cont, du);
  const m = build();
  for (const du of incs.slice(0, 4)) step(m, du);
  const text = m.toJSON();
  const rj = Model.fromJSON(text);
  const bytes = m.saveBinary();
  const rb = Model.loadBinary(bytes);
  const roundtrip = rj.toJSON() === text && rb.toJSON() === text && nearVec(Array.from(rb.saveBinary()), Array.from(bytes), 0);
  for (const du of incs.slice(4)) {
    step(m, du);
    step(rj, du);
    step(rb, du);
  }
  check("快照：JSON/binary 往返逐字节一致", roundtrip);
  check("Steel01 循环第 4 步快照 → 恢复续算 == 连续运行（逐字节）", m.toJSON() === cont.toJSON() && rj.toJSON() === cont.toJSON() && rb.toJSON() === cont.toJSON());
  const bad = JSON.parse(text);
  bad.elements[0].orientation = [0, 0];
  expectCode(() => Model.fromJSON(JSON.stringify(bad)), "badArgs");
  const bad2 = JSON.parse(text);
  bad2.elements[0].materials = [null, null];
  expectCode(() => Model.fromJSON(JSON.stringify(bad2)), "badArgs");
  check("畸形快照：零 orientation / 全 null 材料 → badArgs", true);
}

console.log(`\nOK: M7-11 TwoNodeLink example complete (${passed}/${checks} checks).`);
