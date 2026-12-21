// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-10 · imposedMotion（规定节点位移时程 / 支座位移，静力 LoadControl）示例。
//
//   node examples/imposed_motion.js
//
// 1) 轴向杆支座沉降：两杆串联（k=500），固定端 δ(t)=0.01·t（LinearSeries）→ u2=δ/2、N=−250δ、反力平衡。
// 2) 悬臂梁支座转动（Trig）/ 平动（Path）刚体运动；梁转动沉降（Path）θ2=−θ/2、M=3EIθ/L、V=3EIθ/L²。
// 3) P-Delta：顶节点规定位移 δ=0.02 + 轴压 80 → R2x = (3EI/H³ + N/H)·δ = 8.2·δ，与静力等效荷载对照。
// 4) Steel01 Path 循环：单杆 ±0.008 三角循环（1.5× 屈服应变），与独立 Steel01 参考逐点一致；卸载/反向/屈服。
// 5) 多 imposedMotion：4 节点链两固定支座/一固定+一非固定、Constant 阶跃、Path 首值 t=0 语义。
// 6) 校验错误（1-based dof / NaN nonFinite / 重复 / 冲突 / 约束共存）与不支持路径（transient / eigen / DC / ArcLength → unimplemented）。
// 7) 快照：toJSON/fromJSON 逐字节、saveBinary/loadBinary 往返、多步中途恢复续算、旧快照兼容、畸形 badArgs；recorder 记录。
import {
  Model,
  Elastic,
  Steel01,
  Truss,
  ElasticBeamColumn2D,
  Linear2D,
  PDelta2D,
  LinearSeries,
  ConstantSeries,
  Path,
  Trig,
  NewtonRaphson,
  LoadControl,
  DisplacementControl,
  ArcLength,
  MinUnbalDispNorm,
  Newmark,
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

function chain(n) {
  const m = new Model({ ndm: 1, ndf: 1 });
  const nodes = [];
  for (let k = 1; k <= n; k++) nodes.push(m.addNode(k, (k - 1) * 4));
  const mat = new Elastic({ E: 1000 });
  const elems = [];
  for (let k = 1; k < n; k++) elems.push(m.addElement(new Truss({ i: nodes[k - 1], j: nodes[k], A: 2, material: mat })));
  return { m, nodes, elems };
}
function beam2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 10);
  n1.fix("all");
  const el = m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
  return { m, n1, n2, el };
}

// ---------------------------------------------------------------------------
// 1) 轴向杆支座沉降
// ---------------------------------------------------------------------------
console.log("1) 轴向杆支座沉降（LinearSeries）");
{
  const { m, nodes, elems } = chain(3);
  nodes[0].fix("ux");
  nodes[2].fix("ux");
  m.imposedMotion({ node: nodes[0], dof: 1, series: new LinearSeries({ factor: 0.01 }) });
  m.analysis("static", {}).run(3);
  check("t=3：u1 = 0.03、u2 = δ/2 = 0.015", near(nodes[0].disp()[0], 0.03, 1e-12) && near(nodes[1].disp()[0], 0.015, 1e-12));
  check("两杆轴力 N = −250δ = −7.5（压）", near(elems[0].axialForce(), -7.5) && near(elems[1].axialForce(), -7.5));
  const r = Array.from(m.reactions());
  check("反力 R = [+7.5, 0, −7.5]、ΣR = 0", near(r[0], 7.5) && near(r[1], 0) && near(r[2], -7.5) && near(r[0] + r[1] + r[2], 0));
  const v = JSON.parse(m.toJSON());
  check("disp == dispCommit = series(t)", v.nodes[0].disp[0] === 0.03 && v.nodes[0].dispCommit[0] === 0.03);
}

// ---------------------------------------------------------------------------
// 2) 悬臂梁支座转动 / 平动 + 梁转动沉降
// ---------------------------------------------------------------------------
console.log("2) 悬臂梁支座转动（Trig）/ 平动（Path）/ 梁转动沉降（Path）");
{
  const { m, n1, n2, el } = beam2d();
  m.imposedMotion({ node: n1, dof: 3, series: new Trig({ tStart: 0, tEnd: 100, period: 4, factor: 0.01 }) });
  m.analysis("static", {}).run(1); // t=1 → θ = 0.01
  const d2 = Array.from(n2.disp());
  check(
    "Trig 转动：u2 = [−θH, 0, θ] = [−0.1, 0, 0.01]（刚体转动）",
    near(d2[0], -0.1, 1e-11) && near(d2[1], 0, 1e-11) && near(d2[2], 0.01, 1e-12),
  );
  check("刚体转动内力/反力为 0", near(el.axialForce(), 0) && Array.from(m.reactions()).every((x) => near(x, 0, 1e-9)));
}
{
  const { m, n1, n2 } = beam2d();
  m.imposedMotion({ node: n1, dof: 1, series: new Path({ dt: 1, values: [0, 0.02, 0], useLast: true }) });
  m.analysis("static", {}).run(1);
  const d2 = Array.from(n2.disp());
  check("Path 平动：u2 = [0.02, 0, 0]（刚体平动）", near(d2[0], 0.02, 1e-12) && near(d2[1], 0) && near(d2[2], 0));
}
{
  const { m, n1, n2 } = beam2d();
  n1.fix("ux", "uy");
  n2.fix("ux", "uy");
  m.imposedMotion({ node: n1, dof: 3, series: new Path({ dt: 1, values: [0, 0.01, 0, -0.01], useLast: true }) });
  m.analysis("static", {}).run(1); // θ = 0.01
  const EI = 200000;
  const L = 10;
  const r = Array.from(m.reactions());
  check("转动沉降：θ2 = −θ/2 = −0.005", near(n2.disp()[2], -0.005, 1e-11));
  check(
    "M = 3EIθ/L = 600、V = 3EIθ/L² = 60（R1 = [−60, 0, 600]，R2 = [60, 0, 0]）",
    near(r[0], (-3 * EI * 0.01) / (L * L)) &&
      near(r[2], (3 * EI * 0.01) / L) &&
      near(r[3], (3 * EI * 0.01) / (L * L)) &&
      near(r[5], 0),
  );
  check("平衡：ΣFx = 0、ΣMz(0) = 0", near(r[0] + r[3], 0) && near(r[2] + r[5] - L * r[3], 0, 1e-9));
}

// ---------------------------------------------------------------------------
// 3) P-Delta
// ---------------------------------------------------------------------------
console.log("3) P-Delta：顶节点规定位移 + 轴向荷载");
{
  const build = () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 100);
    n1.fix("all");
    m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 10, E: 30000, I: 100, transform: new PDelta2D() }));
    const p = m.plainPattern(new ConstantSeries());
    p.nodalLoad(n2, { fy: -80 });
    return { m, n1, n2 };
  };
  const a = build();
  a.m.imposedMotion({ node: a.n2, dof: 1, series: new LinearSeries({ factor: 0.02 }) });
  const r = a.m.analysis("static", { algorithm: newton() }).run(1);
  const d2 = Array.from(a.n2.disp());
  const rr = Array.from(a.m.reactions());
  check("迭代收敛（>1 次）且 ux2 = 0.02、uy2 = NH/EA = −0.0266667", r.iterations[0] >= 2 && near(d2[0], 0.02, 1e-12) && near(d2[1], -80 / 3000, 1e-10));
  check("R2x = (3EI/H³ + N/H)·δ = 8.2·0.02 = 0.164、R1x = −0.164", near(rr[3], 0.164, 1e-9) && near(rr[0], -0.164, 1e-9));
  const t = build();
  const p2 = t.m.plainPattern(new ConstantSeries());
  p2.nodalLoad(t.n2, { fx: 0.164 });
  t.m.analysis("static", { algorithm: newton() }).run(1);
  const dt = Array.from(t.n2.disp());
  check("与静力等效荷载 F = 0.164 对照（位移一致）", near(d2[0], dt[0], 1e-8) && near(d2[1], dt[1], 1e-8));
}

// ---------------------------------------------------------------------------
// 4) Steel01 Path 循环
// ---------------------------------------------------------------------------
console.log("4) Steel01 Path 循环（与独立单轴参考逐点一致）");
{
  const makeRef = (Fy, E, b) => {
    const H = (b * E) / (1 - b);
    let ep = 0;
    let alpha = 0;
    return (strain) => {
      const sigTr = E * (strain - ep);
      const eta = sigTr - alpha;
      let stress = sigTr;
      if (Math.abs(eta) > Fy) {
        const s = Math.sign(eta);
        const dl = (Math.abs(eta) - Fy) / (E + H);
        ep += dl * s;
        alpha += H * dl * s;
        stress = sigTr - E * dl * s;
      }
      return stress;
    };
  };
  const disp = [0, 0.002, 0.004, 0.006, 0.008, 0.006, 0.004, 0.002, 0, -0.002, -0.004, -0.006, -0.008, -0.006, -0.004, -0.002, 0];
  const m = new Model({ ndm: 1, ndf: 1 });
  const n1 = m.addNode(1, 0);
  const n2 = m.addNode(2, 4);
  n1.fix("ux");
  const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 1, E: 1000, b: 0.02 }) }));
  m.imposedMotion({ node: n2, dof: 1, series: new Path({ dt: 1, values: disp }) });
  const ref = makeRef(1, 1000, 0.02);
  let maxDiff = 0;
  let peak = 0;
  let yielded = false;
  let reversed = false;
  let prev = 0;
  for (let k = 1; k < disp.length; k++) {
    m.analysis("static", { algorithm: newton() }).run(1);
    const sig = ref(disp[k] / 4);
    maxDiff = Math.max(maxDiff, Math.abs(el.axialForce() - sig));
    peak = Math.max(peak, Math.abs(sig));
    if (Math.abs(sig) > 0.99) yielded = true;
    if (yielded && sig * prev < 0) reversed = true;
    prev = sig;
    const r = Array.from(m.reactions());
    if (!near(r[0], -sig, 1e-9) || !near(r[1], sig, 1e-9)) throw new Error(`reaction mismatch step ${k}`);
  }
  check("16 步三角循环：N = σ_Steel01（独立参考）", maxDiff <= 1e-9, `max|ΔN| = ${maxDiff.toExponential(3)}`);
  check("屈服（峰值 |σ| = 1.02 > 1）并卸载反向", near(peak, 1.02, 1e-12) && reversed, `peak = ${peak.toFixed(6)}`);
  check("末态 u = 0、R = [−σ, +σ]", near(n2.disp()[0], 0, 1e-12) && near(Array.from(m.reactions())[0], -el.axialForce(), 1e-9));
}

// ---------------------------------------------------------------------------
// 5) 多 imposedMotion / Constant / t=0
// ---------------------------------------------------------------------------
console.log("5) 多 imposedMotion（固定+非固定）/ Constant 阶跃 / Path 首值 t=0 语义");
{
  const { m, nodes, elems } = chain(4);
  nodes[0].fix("ux");
  m.imposedMotion({ node: nodes[0], dof: 1, series: new LinearSeries({ factor: 0.01 }) });
  m.imposedMotion({ node: nodes[3], dof: 1, series: new LinearSeries({ factor: 0.04 }) });
  m.analysis("static", {}).run(1);
  const u = [0, 1, 2, 3].map((k) => nodes[k].disp()[0]);
  check(
    "4 节点链：δ1=0.01（固定）、δ4=0.04（非固定）→ u = [0.01, 0.02, 0.03, 0.04]",
    u.every((v, k) => near(v, 0.01 + 0.01 * k, 1e-12)),
  );
  check("三杆 N = 5（全拉）、R1 = −5、R4 = +5", elems.every((e) => near(e.axialForce(), 5)) && near(Array.from(m.reactions())[0], -5) && near(Array.from(m.reactions())[3], 5));
}
{
  const p = chain(3);
  p.nodes[0].fix("ux");
  p.nodes[2].fix("ux");
  p.m.imposedMotion({ node: p.nodes[0], dof: 1, series: new Path({ dt: 1, values: [0.01, 0.02, 0.03] }) });
  check("Path 首值非零：t=0 时 u1 = dispCommit = 0.01（不求解，反力 0）", p.nodes[0].disp()[0] === 0.01 && JSON.parse(p.m.toJSON()).nodes[0].dispCommit[0] === 0.01 && Array.from(p.m.reactions()).every((x) => x === 0));
  p.m.analysis("static", {}).run(1); // t=1 → values[1]=0.02
  check("t=1：u1 = 0.02、u2 = 0.01、N = −5", near(p.nodes[0].disp()[0], 0.02, 1e-12) && near(p.nodes[1].disp()[0], 0.01, 1e-12) && near(p.elems[0].axialForce(), -5));
  const c = chain(3);
  c.nodes[0].fix("ux");
  c.nodes[2].fix("ux");
  c.m.imposedMotion({ node: c.nodes[0], dof: 1, series: new ConstantSeries({ factor: 0.02 }) });
  check("Constant 阶跃：创建即 u1 = 0.02；首步 u2 = 0.01、N = −5", c.nodes[0].disp()[0] === 0.02 && (c.m.analysis("static", {}).run(1), near(c.nodes[1].disp()[0], 0.01, 1e-12) && near(c.elems[0].axialForce(), -5)));
}

// ---------------------------------------------------------------------------
// 6) 校验错误 / 不支持路径
// ---------------------------------------------------------------------------
console.log("6) 校验错误与不支持路径");
{
  const { m, nodes } = chain(3);
  nodes[0].fix("ux");
  nodes[2].fix("ux");
  const before = m.toJSON();
  const s = new LinearSeries({ factor: 0.01 });
  check("dof 1-based：0 / 2 / 1.5 / 字符串 → badArgs（消息含 1-based）", expectCode(() => m.imposedMotion({ node: nodes[0], dof: 0, series: s }), "badArgs", "1-based").message.includes("1..=1"));
  expectCode(() => m.imposedMotion({ node: nodes[0], dof: 2, series: s }), "badArgs", "1-based");
  expectCode(() => m.imposedMotion({ node: nodes[0], dof: 1.5, series: s }), "badArgs", "1-based");
  expectCode(() => m.imposedMotion({ node: nodes[0], dof: "1", series: s }), "badArgs", "1-based");
  check("dof NaN → nonFinite", expectCode(() => m.imposedMotion({ node: nodes[0], dof: Number.NaN, series: s }), "nonFinite").code === "nonFinite");
  expectCode(() => m.imposedMotion({ node: nodes[0], dof: 1, series: {} }), "badArgs", "time series");
  expectCode(() => m.imposedMotion({ node: nodes[0], dof: 1, series: { kind: "Nope" } }), "badArgs", "unknown time series");
  expectCode(() => m.imposedMotion({ node: { tag: 1 }, dof: 1, series: s }), "badArgs", "Node handle");
  check("缺失参数/未知键 → badArgs；失败不改状态", expectCode(() => m.imposedMotion({ node: nodes[0], dof: 1, series: s, x: 1 }), "badArgs", "unknown option").code === "badArgs" && m.toJSON() === before);
  m.imposedMotion({ node: nodes[0], dof: 1, series: s });
  expectCode(() => m.imposedMotion({ node: nodes[0], dof: 1, series: s }), "badArgs", "already has an imposedMotion");
  expectCode(() => m.equalDOF(nodes[1], nodes[2], [1]), "unimplemented", "imposedMotion");
  expectCode(() => m.analysis("static", { integrator: new DisplacementControl({ node: nodes[1], dof: "ux", step: 0.01 }), algorithm: newton() }).run(0), "unimplemented", "imposedMotion");
  expectCode(() => m.analysis("static", { integrator: new ArcLength({ step: 0.01 }), algorithm: newton() }).run(1), "unimplemented", "imposedMotion");
  expectCode(() => m.analysis("static", { integrator: new MinUnbalDispNorm({ dlambda1: 0.1 }), algorithm: newton() }).run(1), "unimplemented", "imposedMotion");
  nodes[1].mass({ ux: 1 });
  check("transient run(0) → unimplemented（消息含 imposedMotion）", expectCode(() => m.analysis("transient", { dt: 0.01, integrator: new Newmark() }).run(0), "unimplemented", "imposedMotion").code === "unimplemented");
  expectCode(() => m.eigen(1), "unimplemented", "imposedMotion");
  expectCode(() => m.modalDamping({ ratios: [[0, 0.05]] }), "unimplemented", "imposedMotion");
  expectCode(() => m.responseSpectrum({ spectrum: [[0, 1], [1, 1]], direction: 0 }), "unimplemented", "imposedMotion");
  const e = new Model({ ndm: 2, ndf: 3 });
  const a = e.addNode(1, 0, 0);
  const b = e.addNode(2, 0, 10);
  const c = e.addNode(3, 2, 10);
  e.equalDOF(b, c, [1]);
  check("被 equalDOF 约束的从 dof → badArgs（already constrained）", expectCode(() => e.imposedMotion({ node: c, dof: 1, series: s }), "badArgs", "already constrained").code === "badArgs");
  expectCode(() => e.imposedMotion({ node: a, dof: 1, series: s }), "unimplemented", "imposedMotion");
}

// ---------------------------------------------------------------------------
// 7) 快照 / 续算 / 旧快照 / 畸形 / recorder
// ---------------------------------------------------------------------------
console.log("7) 快照往返 / 续算 / 旧快照 / 畸形 / recorder");
{
  const build = () => {
    const c = chain(3);
    c.nodes[0].fix("ux");
    c.nodes[2].fix("ux");
    c.m.imposedMotion({ node: c.nodes[0], dof: 1, series: new Path({ dt: 1, values: [0, 0.01, 0.02, 0.01, 0, -0.01], useLast: true }) });
    c.m.imposedMotion({ node: c.nodes[1], dof: 1, series: new LinearSeries({ factor: 0.001 }) });
    return c;
  };
  const rec = build();
  const rd = rec.m.recorder({ node: rec.nodes[1], dof: "ux", response: "disp" });
  const rr = rec.m.recorder({ node: rec.nodes[0], dof: "ux", response: "reaction" });
  const env = rec.m.envelopeRecorder({ node: rec.nodes[0], dof: "ux", response: "reaction" });
  rec.m.analysis("static", { algorithm: newton() }).run(5);
  const rv = Array.from(rr.values());
  const mx = Math.max(...rv);
  const mn = Math.min(...rv);
  check(
    "recorder/envelope 逐步记录（times = [1..5]、包络极值/首达时刻与历史一致）",
    Array.from(rd.times()).every((t, k) => t === k + 1) &&
      rd.length === 5 &&
      rv.length === 5 &&
      env.length === 5 &&
      env.max() === mx &&
      env.min() === mn &&
      env.maxTime() === rv.indexOf(mx) + 1 &&
      env.minTime() === rv.indexOf(mn) + 1,
  );
  const a = build();
  a.m.analysis("static", { algorithm: newton() }).run(5);
  const text5 = a.m.toJSON();
  const parsed = JSON.parse(text5);
  check(
    "toJSON 保留 imposedMotions（node/dof 0-based/series）",
    parsed.imposedMotions.length === 2 &&
      parsed.imposedMotions[0].node === 1 &&
      parsed.imposedMotions[0].dof === 0 &&
      parsed.imposedMotions[0].series.type === "Path" &&
      parsed.imposedMotions[1].series.type === "Linear",
  );
  const back = Model.fromJSON(text5);
  check("fromJSON(toJSON) 逐字节一致 + 反力/位移一致", back.toJSON() === text5 && JSON.stringify(Array.from(back.reactions())) === JSON.stringify(Array.from(a.m.reactions())) && Array.from(back.node(2).disp()).every((v, k) => v === a.nodes[1].disp()[k]));
  const bytes = a.m.saveBinary();
  const backBin = Model.loadBinary(bytes);
  check("saveBinary/loadBinary 往返（JSON 与字节均一致）", backBin.toJSON() === text5 && JSON.stringify(Array.from(backBin.saveBinary())) === JSON.stringify(Array.from(bytes)));
  const b = build();
  b.m.analysis("static", { algorithm: newton() }).run(2);
  const mid = Model.fromJSON(b.m.toJSON());
  mid.analysis("static", { algorithm: newton() }).run(3);
  const midBin = Model.loadBinary(b.m.saveBinary());
  midBin.analysis("static", { algorithm: newton() }).run(3);
  check("多步中途快照 → JSON/二进制恢复续算 == 连续运行", mid.toJSON() === text5 && midBin.toJSON() === text5);
  const old = JSON.parse(text5);
  delete old.imposedMotions;
  const oldBack = Model.fromJSON(JSON.stringify(old));
  check("旧快照（无 imposedMotions 字段）兼容 → 空列表", JSON.parse(oldBack.toJSON()).imposedMotions.length === 0);
  const bad = JSON.parse(text5);
  bad.imposedMotions[0].series = { type: "Spline" };
  check("畸形快照（未知 series type）→ badArgs", expectCode(() => Model.fromJSON(JSON.stringify(bad)), "badArgs", "Spline").code === "badArgs");
  const bad2 = JSON.parse(text5);
  bad2.imposedMotions[0].dof = 7;
  check("畸形快照（dof 越界）→ badArgs", expectCode(() => Model.fromJSON(JSON.stringify(bad2)), "badArgs", "out of range").code === "badArgs");
}

console.log(`\nOK: M7-10 imposedMotion example complete (${passed}/${checks} checks).`);
