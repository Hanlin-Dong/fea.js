// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-10 · imposedMotion（规定节点位移时程 / 支座位移，静力 LoadControl；dof 1-based）。
// 覆盖：轴向杆支座沉降解析、悬臂梁支座转动/平动、梁转动刚度解析、P-Delta、Steel01 Path 循环
// （与独立 Steel01 参考对照）、多 imposedMotion（同/异节点、固定+非固定混合）、Constant/Path/Trig
// 首值与 t=0 语义、全部错误（badArgs/nonFinite/unimplemented）、不支持路径（run(0)/run(1)）、
// 快照往返/续算/旧快照/畸形、recorder/envelopeRecorder、d.ts。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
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
  HHT,
  TRBDF2,
  GeneralizedAlpha,
  ExplicitDifference,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));

function expectFeaError(fn: () => unknown, code: string, part?: string) {
  let err: any = null;
  try {
    fn();
  } catch (e) {
    err = e;
  }
  expect(err, `expected FeaError(${code})`).not.toBeNull();
  expect(err.name).toBe("FeaError");
  expect(err.code).toBe(code);
  if (part !== undefined) {
    expect(String(err.message)).toContain(part);
  }
  return err as Error;
}

function close(got: number, want: number, tol: number, what: string) {
  const d = Math.abs(got - want);
  const scale = Math.max(Math.abs(want), 1.0);
  expect(d, `${what}: got ${got}, want ${want} (|Δ| = ${d})`).toBeLessThanOrEqual(tol * scale);
}

const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 30 });
const algorithms = () => [
  ["Linear", new Linear()],
  ["NewtonRaphson", newton()],
  ["ModifiedNewton", new ModifiedNewton({ tol: 1e-10, maxIter: 120 })],
  ["NewtonLineSearch", new NewtonLineSearch({ tol: 1e-10, maxIter: 30 })],
  ["Broyden", new Broyden({ tol: 1e-10, maxIter: 30 })],
  ["BFGS", new BFGS({ tol: 1e-10, maxIter: 30 })],
  ["KrylovNewton", new KrylovNewton({ tol: 1e-10, maxIter: 30, maxDim: 4 })],
] as const;

/** 1D 杆链：n 节点 x = 0, 4, 8…；A=2, E=1000 → k = 500；不自动固定（测试自行 fix / 规定）。 */
function chain(n: number) {
  const m = new Model({ ndm: 1, ndf: 1 });
  const nodes = [];
  for (let k = 1; k <= n; k++) nodes.push(m.addNode(k, (k - 1) * 4));
  const mat = new Elastic({ E: 1000 });
  const elems = [];
  for (let k = 1; k < n; k++) elems.push(m.addElement(new Truss({ i: nodes[k - 1], j: nodes[k], A: 2, material: mat })));
  return { m, nodes, elems };
}

/** 2D 悬臂梁 1(0,0)–2(0,10)：EA=8000, EI=200000；节点 1 固定三 dof。 */
function beam2d(pdelta = false) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 10);
  n1.fix("all");
  const el = m.addElement(
    new ElasticBeamColumn2D({ i: n1, j: n2, A: 4, E: 2000, I: 100, transform: pdelta ? new PDelta2D() : new Linear2D() }),
  );
  return { m, n1, n2, el };
}

function jsonOf(m: any) {
  return JSON.parse(m.toJSON());
}

describe("M7-10 · imposedMotion 解析对照", () => {
  it("轴向杆支座沉降（线性）：u2 = δ/2、N = −250δ、反力平衡、disp == dispCommit", () => {
    const { m, nodes, elems } = chain(3);
    nodes[0].fix("ux");
    nodes[2].fix("ux");
    m.imposedMotion({ node: nodes[0], dof: 1, series: new LinearSeries({ factor: 0.01 }) });
    expect(nodes[0].disp()[0]).toBe(0); // LinearSeries t=0 → 0
    const r = m.analysis("static", {}).run(3);
    expect(r.ok).toBe(true);
    expect(r.steps).toBe(3);
    expect(r.time).toBe(3);
    close(nodes[0].disp()[0], 0.03, 1e-12, "u1 = series(3)");
    close(nodes[1].disp()[0], 0.015, 1e-12, "u2 = δ/2");
    close(nodes[2].disp()[0], 0, 1e-12, "u3 = 0");
    close(elems[0].axialForce(), -7.5, 1e-11, "N1 = −250δ");
    close(elems[1].axialForce(), -7.5, 1e-11, "N2 = N1");
    const rr = Array.from(m.reactions());
    close(rr[0], 7.5, 1e-11, "R1 = +250δ");
    close(rr[1], 0, 1e-11, "R2 = 0");
    close(rr[2], -7.5, 1e-11, "R3 = −250δ");
    close(rr[0] + rr[1] + rr[2], 0, 1e-10, "ΣR = 0");
    const v = jsonOf(m);
    expect(v.nodes[0].disp[0]).toBe(0.03);
    expect(v.nodes[0].dispCommit[0]).toBe(0.03);
  });

  it("两端固定单杆 / 非固定 dof 规定：N = ∓500δ、反力平衡", () => {
    // (a) 两端固定，节点 1 规定 Constant 0.02（创建即生效）→ N = −10
    const a = new Model({ ndm: 1, ndf: 1 });
    const a1 = a.addNode(1, 0);
    const a2 = a.addNode(2, 4);
    a1.fix("ux");
    a2.fix("ux");
    a.addElement(new Truss({ i: a1, j: a2, A: 2, material: new Elastic({ E: 1000 }) }));
    a.imposedMotion({ node: a1, dof: 1, series: new ConstantSeries({ factor: 0.02 }) });
    expect(a1.disp()[0]).toBe(0.02);
    expect(jsonOf(a).nodes[0].dispCommit[0]).toBe(0.02);
    expect(Array.from(a.reactions())).toEqual([0, 0]);
    a.analysis("static", {}).run(1);
    close(a1.disp()[0], 0.02, 1e-12, "u1");
    close(Array.from(a.reactions())[0], 10, 1e-11, "R1 = +10");
    close(Array.from(a.reactions())[1], -10, 1e-11, "R2 = −10");

    // (b) 节点 1 固定、节点 2 自由但被规定位移（非固定 dof）：u2 = δ、N = +500δ
    const b = new Model({ ndm: 1, ndf: 1 });
    const b1 = b.addNode(1, 0);
    const b2 = b.addNode(2, 4);
    b1.fix("ux");
    const bel = b.addElement(new Truss({ i: b1, j: b2, A: 2, material: new Elastic({ E: 1000 }) }));
    b.imposedMotion({ node: b2, dof: 1, series: new LinearSeries({ factor: 0.03 }) });
    b.analysis("static", {}).run(1);
    expect(b2.disp()[0]).toBe(0.03);
    const vb = jsonOf(b);
    expect(vb.nodes[1].disp[0]).toBe(0.03);
    expect(vb.nodes[1].dispCommit[0]).toBe(0.03);
    close(bel.axialForce(), 15, 1e-11, "N = +500δ");
    const rb = Array.from(b.reactions());
    close(rb[0], -15, 1e-11, "R1 = −15");
    close(rb[1], 15, 1e-11, "R2 = +15");
    close(rb[0] + rb[1], 0, 1e-12, "ΣR = 0");
  });

  it("LoadControl 全部 7 种算法结果一致（3 步支座沉降）", () => {
    let ref: number[] | null = null;
    for (const [name, alg] of algorithms()) {
      const { m, nodes, elems } = chain(3);
      nodes[0].fix("ux");
      nodes[2].fix("ux");
      m.imposedMotion({ node: nodes[0], dof: 1, series: new LinearSeries({ factor: 0.01 }) });
      const r = m.analysis("static", { algorithm: alg }).run(3);
      expect(r.steps, name).toBe(3);
      expect(r.time, name).toBe(3);
      close(nodes[1].disp()[0], 0.015, 1e-9, `${name}: u2(3)`);
      close(elems[0].axialForce(), -7.5, 1e-9, `${name}: N(3)`);
      const rr = Array.from(m.reactions());
      close(rr[0], 7.5, 1e-9, `${name}: R1`);
      close(rr[2], -7.5, 1e-9, `${name}: R3`);
      const snap = [nodes[0].disp()[0], nodes[1].disp()[0], ...rr];
      if (!ref) ref = snap;
      else snap.forEach((v, k) => close(v, ref![k], 1e-10, `${name}: vs ref [${k}]`));
    }
  });

  it("悬臂梁支座转动/平动（Trig/Path）→ 刚体运动、零内力；Trig 窗口内外", () => {
    const { m, n1, n2, el } = beam2d();
    m.imposedMotion({ node: n1, dof: 3, series: new Trig({ tStart: 0, tEnd: 100, period: 4, factor: 0.01 }) }); // rz 1-based=3
    for (let t = 1; t <= 4; t++) {
      m.analysis("static", { algorithm: newton() }).run(1);
      const theta = 0.01 * Math.sin((Math.PI * t) / 2);
      close(n1.disp()[2], theta, 1e-12, "θ1 = series(t)");
      const d2 = n2.disp();
      close(d2[0], -theta * 10, 1e-11, "u2x = −θH");
      close(d2[1], 0, 1e-11, "u2y = 0");
      close(d2[2], theta, 1e-12, "rz2 = θ");
      close(el.axialForce(), 0, 1e-10, "N = 0");
      for (const r of Array.from(m.reactions())) close(r, 0, 1e-9, "reaction = 0 (rigid rotation)");
    }
    // Path 平动：刚体平动 u2 = [δ, 0, 0]
    const t2 = beam2d();
    t2.m.imposedMotion({
      node: t2.n1,
      dof: 1,
      series: new Path({ dt: 1, values: [0, 0.02, 0, -0.02], useLast: true }),
    });
    for (const want of [0.02, 0, -0.02]) {
      t2.m.analysis("static", { algorithm: newton() }).run(1);
      close(t2.n1.disp()[0], want, 1e-12, "u1x = series(t)");
      const d = t2.n2.disp();
      close(d[0], want, 1e-12, "u2x = δ");
      close(d[1], 0, 1e-12, "u2y = 0");
      close(d[2], 0, 1e-12, "rz2 = 0");
      for (const r of Array.from(t2.m.reactions())) close(r, 0, 1e-8, "reaction = 0 (rigid translation)");
    }
    // Trig 窗口外（tEnd=2）：t=1 → 0.01；t=2 → 0；t=3,4 → 0
    const w = chain(3);
    w.nodes[0].fix("ux");
    w.nodes[2].fix("ux");
    w.m.imposedMotion({ node: w.nodes[0], dof: 1, series: new Trig({ tStart: 0, tEnd: 2, period: 4, factor: 0.01 }) });
    for (const [step, want] of [[1, 0.01], [2, 0], [3, 0], [4, 0]] as const) {
      w.m.analysis("static", {}).run(1);
      close(w.nodes[0].disp()[0], want, 1e-12, `Trig t=${step}`);
      close(w.nodes[1].disp()[0], want / 2, 1e-12, `u2 t=${step}`);
    }
  });

  it("梁支座转动沉降（Path）→ θ2 = −θ/2、M1 = 3EIθ/L、V = 3EIθ/L²、ΣM = 0", () => {
    const { m, n1, n2 } = beam2d();
    n1.fix("ux", "uy");
    n2.fix("ux", "uy");
    m.imposedMotion({ node: n1, dof: 3, series: new Path({ dt: 1, values: [0, 0.01, 0, -0.01], useLast: true }) });
    const EI = 200000;
    const L = 10;
    for (const theta of [0.01, 0, -0.01]) {
      m.analysis("static", { algorithm: newton() }).run(1);
      close(n1.disp()[2], theta, 1e-12, "θ1 = series(t)");
      close(n2.disp()[2], -theta / 2, 1e-11, "θ2 = −θ/2");
      const r = Array.from(m.reactions());
      close(r[0], (-3 * EI * theta) / (L * L), 1e-10, "R1x = −3EIθ/L²");
      close(r[1], 0, 1e-10, "R1y = 0");
      close(r[2], (3 * EI * theta) / L, 1e-10, "R1rz = 3EIθ/L");
      close(r[3], (3 * EI * theta) / (L * L), 1e-10, "R2x = +3EIθ/L²");
      close(r[4], 0, 1e-10, "R2y = 0");
      close(r[5], 0, 1e-10, "R2rz = 0");
      close(r[0] + r[3], 0, 1e-10, "ΣFx = 0");
      close(r[1] + r[4], 0, 1e-10, "ΣFy = 0");
      close(r[2] + r[5] - L * r[3], 0, 1e-9, "ΣMz(0) = 0");
    }
  });

  it("同节点两 dof 规定（ux + rz）线性叠加；4 节点链两固定支座 + 混合固定/非固定", () => {
    const build = (ux: number | null, rz: number | null) => {
      const b = beam2d();
      if (ux !== null) b.m.imposedMotion({ node: b.n1, dof: 1, series: new ConstantSeries({ factor: ux }) });
      if (rz !== null) b.m.imposedMotion({ node: b.n1, dof: 3, series: new ConstantSeries({ factor: rz }) });
      b.m.analysis("static", {}).run(1);
      return b;
    };
    const both = build(0.01, 0.004);
    const onlyUx = build(0.01, null);
    const onlyRz = build(null, 0.004);
    const d2 = Array.from(both.n2.disp());
    close(d2[0], 0.01 - 0.004 * 10, 1e-11, "u2x = δ − θH");
    close(d2[1], 0, 1e-11, "u2y = 0");
    close(d2[2], 0.004, 1e-12, "rz2 = θ");
    const dux = Array.from(onlyUx.n2.disp());
    const drz = Array.from(onlyRz.n2.disp());
    for (let k = 0; k < 3; k++) close(d2[k], dux[k] + drz[k], 1e-11, `superpose d2[${k}]`);

    // 4 节点链：节点 1 固定 + 规定 0.01·t；节点 4（未固定 dof）规定 0.04·t；节点 2、3 自由
    const c = chain(4);
    c.nodes[0].fix("ux");
    c.m.imposedMotion({ node: c.nodes[0], dof: 1, series: new LinearSeries({ factor: 0.01 }) });
    c.m.imposedMotion({ node: c.nodes[3], dof: 1, series: new LinearSeries({ factor: 0.04 }) });
    c.m.analysis("static", {}).run(1);
    close(c.nodes[0].disp()[0], 0.01, 1e-12, "u1");
    close(c.nodes[1].disp()[0], 0.02, 1e-12, "u2");
    close(c.nodes[2].disp()[0], 0.03, 1e-12, "u3");
    close(c.nodes[3].disp()[0], 0.04, 1e-12, "u4 (non-fixed prescribed)");
    for (const e of c.elems) close(e.axialForce(), 5, 1e-10, "N = 5");
    const rr = Array.from(c.m.reactions());
    close(rr[0], -5, 1e-10, "R1");
    close(rr[1], 0, 1e-10, "R2");
    close(rr[2], 0, 1e-10, "R3");
    close(rr[3], 5, 1e-10, "R4");
    close(rr.reduce((a, b) => a + b, 0), 0, 1e-9, "ΣR = 0");
  });

  it("P-Delta：顶节点规定位移 + 轴压 80 → R2x = (3EI/H³ + N/H)·δ 与静力等效荷载对照", () => {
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
    expect(r.ok).toBe(true);
    expect(r.iterations[0]).toBeGreaterThanOrEqual(2);
    const d2 = Array.from(a.n2.disp());
    close(d2[0], 0.02, 1e-12, "ux2 = δ");
    close(d2[1], -80 * 100 / 300000, 1e-10, "uy2 = NH/EA");
    const rr = Array.from(a.m.reactions());
    close(rr[3], 8.2 * 0.02, 1e-9, "R2x = 8.2·δ");
    close(rr[0], -8.2 * 0.02, 1e-9, "R1x = −R2x");
    close(rr[4], 0, 1e-9, "R2y = 0 (free dof)");
    close(rr[1], 80, 1e-9, "R1y = +80");
    // 静力等效荷载对照
    const t = build();
    const p2 = t.m.plainPattern(new ConstantSeries());
    p2.nodalLoad(t.n2, { fx: 0.164 });
    t.m.analysis("static", { algorithm: newton() }).run(1);
    const dt = Array.from(t.n2.disp());
    for (let k = 0; k < 3; k++) close(d2[k], dt[k], 1e-8, `twin d2[${k}]`);
  });

  it("Steel01 Path 循环：应变/应力符合单轴路径（独立参考）、卸载反向、全算法一致", () => {
    // 独立 Steel01 参考（与材料同一公式：σ_tr = E(ε−ε_p)，η = σ_tr − α；|η|>Fy 屈服）
    const makeRef = (Fy: number, E: number, b: number) => {
      const H = (b * E) / (1 - b);
      let ep = 0;
      let alpha = 0;
      return (strain: number) => {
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
    const build = () => {
      const m = new Model({ ndm: 1, ndf: 1 });
      const n1 = m.addNode(1, 0);
      const n2 = m.addNode(2, 4);
      n1.fix("ux");
      const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 1, E: 1000, b: 0.02 }) }));
      m.imposedMotion({ node: n2, dof: 1, series: new Path({ dt: 1, values: disp }) });
      return { m, n1, n2, el };
    };
    const { m, n1, n2, el } = build();
    const ref = makeRef(1, 1000, 0.02);
    let yielded = false;
    let reversed = false;
    let prev = 0;
    for (let k = 1; k < disp.length; k++) {
      m.analysis("static", { algorithm: newton() }).run(1);
      close(n2.disp()[0], disp[k], 1e-12, `step ${k}: u = Path(t)`);
      const sig = ref(disp[k] / 4);
      close(el.axialForce(), sig, 1e-9, `step ${k}: N = σ_Steel01`);
      if (Math.abs(sig) > 0.99) yielded = true;
      if (yielded && sig * prev < 0) reversed = true;
      prev = sig;
      const rr = Array.from(m.reactions());
      close(rr[0], -sig, 1e-9, `step ${k}: R1 = −N`);
      close(rr[1], sig, 1e-9, `step ${k}: R2 = +N`);
      const v = jsonOf(m);
      expect(v.nodes[1].disp[0]).toBe(n2.disp()[0]);
      expect(v.nodes[1].dispCommit[0]).toBe(n2.disp()[0]);
    }
    expect(yielded).toBe(true);
    expect(reversed).toBe(true);
    // 全部算法结果一致
    const finalSig = el.axialForce();
    for (const [name, alg] of algorithms()) {
      const b = build();
      b.m.analysis("static", { algorithm: alg }).run(disp.length - 1);
      close(b.el.axialForce(), finalSig, 1e-9, `${name}: end stress`);
      close(b.n2.disp()[0], 0, 1e-12, `${name}: end u`);
    }
  });

  it("Steel01 两杆串联 + 固定端支座循环位移（自由节点非线性求解）：u2 = u3/2、N1 = N2、公开 Steel01 一致", () => {
    const disp = [0, 0.004, 0.008, 0.012, 0.008, 0.004, 0, -0.004, -0.008, -0.012, -0.008, -0.004, 0];
    const build = () => {
      const m = new Model({ ndm: 1, ndf: 1 });
      const n1 = m.addNode(1, 0);
      const n2 = m.addNode(2, 4);
      const n3 = m.addNode(3, 8);
      n1.fix("ux");
      n3.fix("ux");
      const mat = new Steel01({ Fy: 1, E: 1000, b: 0.02 });
      const e1 = m.addElement(new Truss({ i: n1, j: n2, A: 2, material: mat }));
      const e2 = m.addElement(new Truss({ i: n2, j: n3, A: 2, material: mat }));
      m.imposedMotion({ node: n3, dof: 1, series: new Path({ dt: 1, values: disp }) });
      return { m, n1, n2, n3, e1, e2 };
    };
    const { m, n2, n3, e1, e2 } = build();
    let yielded = false;
    for (let k = 1; k < disp.length; k++) {
      m.analysis("static", { algorithm: newton() }).run(1);
      const u2 = n2.disp()[0];
      const u3 = n3.disp()[0];
      close(u3, disp[k], 1e-12, `step ${k}: u3 = Path(t)`);
      close(u2, u3 / 2, 1e-9, `step ${k}: u2 = u3/2 (对称)`);
      const n1f = e1.axialForce();
      const n2f = e2.axialForce();
      close(n1f, n2f, 1e-8, `step ${k}: N1 = N2`);
      if (Math.abs(n1f) > 1.5) yielded = true;
      const rr = Array.from(m.reactions());
      close(rr[0], -n1f, 1e-8, "R1 = −N1");
      close(rr[1], 0, 1e-8, "R2 = 0");
      close(rr[2], n2f, 1e-8, "R3 = +N2");
    }
    expect(yielded).toBe(true);
    // KrylovNewton / NewtonLineSearch 与 Newton 一致（第 3 步峰值与末态）
    const runWith = (alg: any) => {
      const b = build();
      const out: number[][] = [];
      for (let k = 1; k < disp.length; k++) {
        b.m.analysis("static", { algorithm: alg }).run(1);
        if (k === 3 || k === disp.length - 1) out.push([b.n2.disp()[0], b.e1.axialForce(), b.e2.axialForce()]);
      }
      return out;
    };
    const ref = runWith(newton());
    for (const [name, alg] of [
      ["KrylovNewton", new KrylovNewton({ tol: 1e-10, maxIter: 30, maxDim: 4 })],
      ["NewtonLineSearch", new NewtonLineSearch({ tol: 1e-10, maxIter: 30 })],
    ] as const) {
      const got = runWith(alg);
      for (let i = 0; i < 2; i++) for (let j = 0; j < 3; j++) close(got[i][j], ref[i][j], 1e-7, `${name}[${i}][${j}]`);
    }
  });

  it("Constant 阶跃 / Path 首值非零与 t=0 语义 / 多序列", () => {
    // Path 首值：创建时 disp = dispCommit = 0.01；不求解；t=1 → 0.02、t=2 → 0.03、t=3 → 0
    const p = chain(3);
    p.nodes[0].fix("ux");
    p.nodes[2].fix("ux");
    p.m.imposedMotion({ node: p.nodes[0], dof: 1, series: new Path({ dt: 1, values: [0.01, 0.02, 0.03, 0.01] }) });
    expect(p.nodes[0].disp()[0]).toBe(0.01);
    expect(jsonOf(p.m).nodes[0].dispCommit[0]).toBe(0.01);
    expect(Array.from(p.m.reactions())).toEqual([0, 0, 0]);
    for (const want of [0.02, 0.03, 0]) {
      p.m.analysis("static", {}).run(1);
      close(p.nodes[0].disp()[0], want, 1e-12, "Path u1");
      close(p.nodes[1].disp()[0], want / 2, 1e-12, "u2 = δ/2");
      close(p.elems[0].axialForce(), -250 * want, 1e-10, "N = −250δ");
    }
    // Constant 阶跃：创建即 δ=0.02；首步 u2 = 0.01、N = −5、R1 = +5、R3 = −5
    const c = chain(3);
    c.nodes[0].fix("ux");
    c.nodes[2].fix("ux");
    c.m.imposedMotion({ node: c.nodes[0], dof: 1, series: new ConstantSeries({ factor: 0.02 }) });
    expect(c.nodes[0].disp()[0]).toBe(0.02);
    c.m.analysis("static", {}).run(1);
    close(c.nodes[1].disp()[0], 0.01, 1e-12, "u2 = δ/2");
    close(c.elems[0].axialForce(), -5, 1e-10, "N = −5");
    const rr = Array.from(c.m.reactions());
    close(rr[0], 5, 1e-10, "R1 = +5");
    close(rr[2], -5, 1e-10, "R3 = −5");
    close(rr[0] + rr[1] + rr[2], 0, 1e-10, "ΣR = 0");
  });
});

describe("M7-10 · 校验错误 / 不支持路径 / 快照 / recorder / d.ts", () => {
  it("校验错误：badArgs / nonFinite / unimplemented，失败不改状态", () => {
    const { m, nodes } = chain(3);
    nodes[0].fix("ux");
    nodes[2].fix("ux");
    const before = m.toJSON();
    const series = new LinearSeries({ factor: 0.01 });
    // 缺参 / 非对象 / 未知键
    expectFeaError(() => (m as any).imposedMotion(), "badArgs", "options");
    expectFeaError(() => (m as any).imposedMotion(null), "badArgs", "options");
    expectFeaError(() => (m as any).imposedMotion(5), "badArgs", "options");
    expectFeaError(() => (m as any).imposedMotion({ node: nodes[0], dof: 1, series, extra: 1 }), "badArgs", "unknown option");
    expectFeaError(() => (m as any).imposedMotion({ dof: 1, series }), "badArgs", "node");
    expectFeaError(() => (m as any).imposedMotion({ node: nodes[0], series }), "badArgs", "dof");
    expectFeaError(() => (m as any).imposedMotion({ node: nodes[0], dof: 1 }), "badArgs", "series");
    expectFeaError(() => m.imposedMotion({ node: { tag: 1 } as any, dof: 1, series }), "badArgs", "Node handle");
    // dof 1-based：0 / 2（ndf=1）/ 小数 / 字符串 / null / true → badArgs；NaN / ±Inf → nonFinite
    const e0 = expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: 0, series }), "badArgs", "1-based");
    expect(e0.message).toContain("1..=1");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: 2, series }), "badArgs", "1-based");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: 1.5, series }), "badArgs", "1-based");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: "1" as any, series }), "badArgs", "1-based");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: null as any, series }), "badArgs", "dof");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: true as any, series }), "badArgs", "1-based");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: -1, series }), "badArgs", "1-based");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: Number.NaN, series }), "nonFinite", "dof");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: Number.POSITIVE_INFINITY, series }), "nonFinite", "dof");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: Number.NEGATIVE_INFINITY, series }), "nonFinite", "dof");
    // series 缺失 / 非法 / 未知 kind
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: 1, series: {} as any }), "badArgs", "time series");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: 1, series: { kind: "Nope" } as any }), "badArgs", "unknown time series");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: 1, series: "Linear" as any }), "badArgs", "time series");
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: 1, series: null as any }), "badArgs", "series");
    expect(m.toJSON()).toBe(before);
    // 重复 (node, dof)
    m.imposedMotion({ node: nodes[0], dof: 1, series });
    const once = m.toJSON();
    expectFeaError(() => m.imposedMotion({ node: nodes[0], dof: 1, series: new LinearSeries() }), "badArgs", "already has an imposedMotion");
    expect(m.toJSON()).toBe(once);
    // 已有 imposedMotion → 加约束 unimplemented（消息含 imposedMotion）
    expectFeaError(() => m.equalDOF(nodes[1], nodes[2], [1]), "unimplemented", "imposedMotion");
    expectFeaError(() => m.rigidLink("bar", nodes[1], nodes[2]), "unimplemented", "imposedMotion");
    expectFeaError(() => (m as any).rigidDiaphragm({ direction: 1, master: nodes[0], nodes: [nodes[1]] }), "unimplemented", "imposedMotion");
    expect(m.toJSON()).toBe(once);

    // 约束冲突：equalDOF 从 dof → badArgs（已约束）；无关 dof → unimplemented
    const c = chain(3);
    c.nodes[0].fix("ux");
    c.m.equalDOF(c.nodes[1], c.nodes[2], [1]);
    const bc = c.m.toJSON();
    expectFeaError(() => c.m.imposedMotion({ node: c.nodes[2], dof: 1, series }), "badArgs", "already constrained");
    expectFeaError(() => c.m.imposedMotion({ node: c.nodes[0], dof: 1, series }), "unimplemented", "imposedMotion");
    expect(c.m.toJSON()).toBe(bc);
    // rigidLink 从节点平动冲突 → badArgs；转动 dof 合法但模型有约束 → unimplemented
    const r = new Model({ ndm: 2, ndf: 3 });
    const r1 = r.addNode(1, 0, 0);
    const r2 = r.addNode(2, 0, 10);
    const r3 = r.addNode(3, 2, 10);
    r.rigidLink("bar", r2, r3);
    expectFeaError(() => r.imposedMotion({ node: r3, dof: 1, series }), "badArgs", "already constrained");
    expectFeaError(() => r.imposedMotion({ node: r3, dof: 3, series }), "unimplemented", "imposedMotion");
    expectFeaError(() => r.imposedMotion({ node: r1, dof: 1, series }), "unimplemented", "imposedMotion");
    // 隔板从 dof 冲突（3D ndf=6，direction=3 → xy 平面从 dof 1,2,6）
    const d = new Model({ ndm: 3, ndf: 6 });
    const d1 = d.addNode(1, 0, 0, 0);
    const d2 = d.addNode(2, 2, 0, 0);
    d.rigidDiaphragm({ direction: "z", master: d1, nodes: [d2] });
    expectFeaError(() => d.imposedMotion({ node: d2, dof: 1, series }), "badArgs", "already constrained");
    expectFeaError(() => d.imposedMotion({ node: d2, dof: 3, series }), "unimplemented", "imposedMotion");
  });

  it("不支持路径：DC/ArcLength/MinUnbal/5 时程/eigen/modalDamping/responseSpectrum → unimplemented（run(0) 也拒绝）", () => {
    const build = () => {
      const { m, nodes } = chain(3);
      nodes[0].fix("ux");
      nodes[2].fix("ux");
      m.imposedMotion({ node: nodes[0], dof: 1, series: new LinearSeries({ factor: 0.01 }) });
      m.plainPattern().nodalLoad(nodes[1], { fx: 1 });
      nodes[1].mass({ ux: 1 });
      return { m, nodes };
    };
    for (const steps of [0, 1]) {
      {
        const { m, nodes } = build();
        const before = m.toJSON();
        const err = expectFeaError(
          () => m.analysis("static", { integrator: new DisplacementControl({ node: nodes[1], dof: "ux", step: 0.01 }), algorithm: newton() }).run(steps),
          "unimplemented",
          "DisplacementControl",
        );
        expect(err.message).toContain("imposedMotion");
        expect(m.analysis("static", {}).time).toBe(0);
        expect(m.toJSON()).toBe(before);
      }
      {
        const { m } = build();
        expectFeaError(
          () => m.analysis("static", { integrator: new ArcLength({ step: 0.01 }), algorithm: newton() }).run(steps),
          "unimplemented",
          "ArcLength",
        );
      }
      {
        const { m } = build();
        expectFeaError(
          () => m.analysis("static", { integrator: new MinUnbalDispNorm({ dlambda1: 0.1 }), algorithm: newton() }).run(steps),
          "unimplemented",
          "MinUnbalDispNorm",
        );
      }
      const integs = [
        new Newmark(),
        new HHT({ alpha: 0.9 }),
        new TRBDF2(),
        new GeneralizedAlpha({ rhoInf: 0.8 }),
        new ExplicitDifference(),
      ];
      for (const integ of integs) {
        const { m } = build();
        const before = m.toJSON();
        const err = expectFeaError(
          () => m.analysis("transient", { dt: 0.01, integrator: integ }).run(steps),
          "unimplemented",
          "transient",
        );
        expect(err.message).toContain("imposedMotion");
        expect(m.toJSON()).toBe(before);
      }
    }
    {
      const { m } = build();
      const before = m.toJSON();
      expectFeaError(() => m.eigen(1), "unimplemented", "imposedMotion");
      expectFeaError(() => m.modalDamping({ ratios: [[0, 0.05]] }), "unimplemented", "imposedMotion");
      expectFeaError(
        () => m.responseSpectrum({ spectrum: [[0, 1], [1, 1]], direction: 0 }),
        "unimplemented",
        "imposedMotion",
      );
      expect(m.toJSON()).toBe(before);
      // imposedMotion 状态下快照仍可用
      expect(typeof m.toJSON()).toBe("string");
      expect(JSON.parse(m.toJSON()).imposedMotions.length).toBe(1);
    }
    // 回归：无 imposedMotion 路径正常（DC / transient）
    {
      const { m, nodes } = chain(3);
      nodes[0].fix("ux");
      nodes[2].fix("ux");
      m.plainPattern().nodalLoad(nodes[1], { fx: 0.5 });
      const r = m.analysis("static", { integrator: new DisplacementControl({ node: nodes[1], dof: "ux", step: 0.01 }), algorithm: newton() }).run(1);
      expect(r.steps).toBe(1);
      close(nodes[1].disp()[0], 0.01, 1e-12, "DC controlled disp");
    }
  });

  it("recorder / envelopeRecorder 在 imposedMotion 过程正常记录", () => {
    const { m, nodes } = chain(3);
    nodes[0].fix("ux");
    nodes[2].fix("ux");
    m.imposedMotion({ node: nodes[0], dof: 1, series: new LinearSeries({ factor: 0.01 }) });
    const rd = m.recorder({ node: nodes[1], dof: "ux", response: "disp" });
    const rr = m.recorder({ node: nodes[0], dof: "ux", response: "reaction" });
    const env = m.envelopeRecorder({ node: nodes[1], dof: "ux", response: "disp" });
    m.analysis("static", {}).run(3);
    expect(Array.from(rd.times())).toEqual([1, 2, 3]);
    [0.005, 0.01, 0.015].forEach((w, k) => close(rd.values()[k], w, 1e-11, `disp[${k}]`));
    [2.5, 5, 7.5].forEach((w, k) => close(rr.values()[k], w, 1e-10, `reaction[${k}]`));
    expect(env.length).toBe(3);
    close(env.max(), 0.015, 1e-11, "env max");
    close(env.min(), 0.005, 1e-11, "env min");
    close(env.absMax(), 0.015, 1e-11, "env absMax");
    expect(env.maxTime()).toBe(3);
    expect(env.minTime()).toBe(1);
  });

  it("快照：JSON/二进制往返、imposedMotions 结构、四种 series、中途恢复续算、旧快照兼容", () => {
    const build = () => {
      const c = chain(3);
      c.nodes[0].fix("ux");
      c.nodes[2].fix("ux");
      c.m.imposedMotion({
        node: c.nodes[0],
        dof: 1,
        series: new Path({ dt: 1, values: [0, 0.01, 0.02, 0.01, 0, -0.01], useLast: true }),
      });
      c.m.imposedMotion({ node: c.nodes[1], dof: 1, series: new LinearSeries({ factor: 0.001 }) });
      return c;
    };
    const a = build();
    a.m.analysis("static", { algorithm: newton() }).run(5);
    const text5 = a.m.toJSON();
    const parsed = JSON.parse(text5);
    expect(parsed.imposedMotions.length).toBe(2);
    expect(parsed.imposedMotions[0].node).toBe(1);
    expect(parsed.imposedMotions[0].dof).toBe(0); // 内部 0-based
    expect(parsed.imposedMotions[0].series.type).toBe("Path");
    expect(parsed.imposedMotions[1].series).toEqual({ type: "Linear", factor: 0.001 });

    const back = Model.fromJSON(text5);
    expect(back.toJSON()).toBe(text5);
    expect(Array.from(back.reactions())).toEqual(Array.from(a.m.reactions()));
    const bytes = a.m.saveBinary();
    const backBin = Model.loadBinary(bytes);
    expect(backBin.toJSON()).toBe(text5);
    expect(Array.from(backBin.saveBinary())).toEqual(Array.from(bytes));

    // 中途 2 步 → 恢复（JSON / 二进制）→ 续 3 步 == 连续 5 步
    const b = build();
    b.m.analysis("static", { algorithm: newton() }).run(2);
    const mid = Model.fromJSON(b.m.toJSON());
    mid.analysis("static", { algorithm: newton() }).run(3);
    expect(mid.toJSON()).toBe(text5);
    const midBin = Model.loadBinary(b.m.saveBinary());
    midBin.analysis("static", { algorithm: newton() }).run(3);
    expect(midBin.toJSON()).toBe(text5);
    expect(Array.from(midBin.saveBinary())).toEqual(Array.from(bytes));

    // 四种 series 往返
    const t = new Model({ ndm: 1, ndf: 1 });
    const t1 = t.addNode(1, 0);
    const t2 = t.addNode(2, 4);
    const t3 = t.addNode(3, 8);
    const t4 = t.addNode(4, 12);
    const el = new Elastic({ E: 1000 });
    t.addElement(new Truss({ i: t1, j: t2, A: 2, material: el }));
    t.addElement(new Truss({ i: t2, j: t3, A: 2, material: el }));
    t.addElement(new Truss({ i: t3, j: t4, A: 2, material: el }));
    t.imposedMotion({ node: t1, dof: 1, series: new ConstantSeries({ factor: 0.005 }) });
    t.imposedMotion({ node: t2, dof: 1, series: new LinearSeries({ factor: 0.003 }) });
    t.imposedMotion({ node: t3, dof: 1, series: new Path({ dt: 0.5, values: [0.001, 0.002, 0.003], factor: 2, startTime: 0.25, useLast: true }) });
    t.imposedMotion({ node: t4, dof: 1, series: new Trig({ tStart: 0, tEnd: 2, period: 1, factor: 0.004, shift: 0.25, zeroShift: 0.002 }) });
    const ts = t.toJSON();
    const tv = JSON.parse(ts);
    expect(tv.imposedMotions.map((e: any) => e.series.type)).toEqual(["Constant", "Linear", "Path", "Trig"]);
    const tb = Model.fromJSON(ts);
    expect(tb.toJSON()).toBe(ts);
    const tbb = Model.loadBinary(t.saveBinary());
    expect(tbb.toJSON()).toBe(ts);
    expect(Array.from(tbb.saveBinary())).toEqual(Array.from(t.saveBinary()));

    // 旧快照：删除 imposedMotions 字段 → 空列表兼容；恢复后可继续加 imposedMotion
    const old = JSON.parse(text5);
    delete old.imposedMotions;
    const oldBack = Model.fromJSON(JSON.stringify(old));
    expect(JSON.parse(oldBack.toJSON()).imposedMotions).toEqual([]);
    oldBack.imposedMotion({ node: oldBack.node(1), dof: 1, series: new ConstantSeries({ factor: 0.01 }) });
    expect(JSON.parse(oldBack.toJSON()).imposedMotions.length).toBe(1);
    // 旧二进制：去掉 ImposedMotion 记录不易在 JS 侧构造；验证空列表模型的二进制往返即可
    const empty = chain(2);
    empty.m.analysis("static", {}).run(0);
    expect(JSON.parse(empty.m.toJSON()).imposedMotions).toEqual([]);
    expect(JSON.parse(Model.loadBinary(empty.m.saveBinary()).toJSON()).imposedMotions).toEqual([]);
  });

  it("畸形快照 → badArgs / 约束共存 → unimplemented；t=0 初值往返不被重放", () => {
    const c = chain(3);
    c.nodes[0].fix("ux");
    c.nodes[2].fix("ux");
    c.m.imposedMotion({
      node: c.nodes[0],
      dof: 1,
      series: new Path({ dt: 1, values: [0.01, 0.02, 0.03, 0.01] }),
    });
    // t=0 初值（Path 首值 0.01）随快照保存；恢复不重放 series(time)
    expect(c.nodes[0].disp()[0]).toBe(0.01);
    const t0 = c.m.toJSON();
    const back0 = Model.fromJSON(t0);
    expect(back0.toJSON()).toBe(t0);
    expect(back0.node(1).disp()[0]).toBe(0.01);
    expect(Model.loadBinary(c.m.saveBinary()).toJSON()).toBe(t0);
    c.m.setTime(5);
    const t5 = c.m.toJSON();
    const back5 = Model.fromJSON(t5);
    expect(back5.toJSON()).toBe(t5);
    expect(back5.node(1).disp()[0]).toBe(0.01);

    c.m.analysis("static", {}).run(2);
    const text = c.m.toJSON();
    const v = JSON.parse(text);
    const bad = (f: (x: any) => void, needles: string[], code = "badArgs") => {
      const x = JSON.parse(text);
      f(x);
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(x)), code);
      for (const n of needles) expect(err.message).toContain(n);
    };
    bad((x) => (x.imposedMotions = {}), ["imposedMotions", "array"]);
    bad((x) => (x.imposedMotions[0].extra = 1), ["imposedMotions[0]", "extra"]);
    bad((x) => delete x.imposedMotions[0].node, ["imposedMotions[0]", "node"]);
    bad((x) => delete x.imposedMotions[0].dof, ["imposedMotions[0]", "dof"]);
    bad((x) => delete x.imposedMotions[0].series, ["imposedMotions[0]", "series"]);
    bad((x) => (x.imposedMotions[0].node = 99), ["imposedMotions[0]", "99", "does not exist"]);
    bad((x) => (x.imposedMotions[0].dof = 1), ["imposedMotions[0]", "out of range"]);
    bad((x) => (x.imposedMotions[0].dof = -1), ["imposedMotions[0]", "dof"]);
    bad((x) => (x.imposedMotions[0].dof = 1.5), ["imposedMotions[0]", "dof"]);
    // wasm32 usize 截断（2^32 → 0）必须拒绝（M7-09 审查修订同类）
    bad((x) => (x.imposedMotions[0].dof = 4294967296), ["imposedMotions[0]", "dof"]);
    bad((x) => (x.imposedMotions[1] = JSON.parse(JSON.stringify(x.imposedMotions[0]))), ["imposedMotions[1]", "already has"]);
    bad((x) => (x.imposedMotions[0].series = "Linear"), ["imposedMotions[0]", "series"]);
    bad((x) => (x.imposedMotions[0].series = { type: "Spline" }), ["imposedMotions[0].series", "Spline"]);
    bad((x) => (x.imposedMotions[0].series = { type: "Linear" }), ["imposedMotions[0].series", "factor"]);
    bad((x) => (x.imposedMotions[0].series = { type: "Linear", factor: 1, x: 2 }), ["imposedMotions[0].series", "x"]);
    bad(
      (x) => (x.imposedMotions[0].series = { type: "Path", dt: 0, values: [1], factor: 1, startTime: 0, useLast: false }),
      ["imposedMotions[0].series", "dt"],
    );
    bad(
      (x) => (x.imposedMotions[0].series = { type: "Trig", tStart: 0, tEnd: 1, period: 0, factor: 1, shift: 0, zeroShift: 0 }),
      ["imposedMotions[0].series", "period"],
    );
    // 与约束冲突 → badArgs；约束共存（无关 dof）→ unimplemented
    bad((x) => (x.equalDofs = [{ master: 2, slave: 1, dofs: [0] }]), ["imposedMotions[0]", "already constrained"]);
    bad((x) => (x.equalDofs = [{ master: 2, slave: 3, dofs: [0] }]), ["imposedMotion"], "unimplemented");
    // 原快照不变
    expect(c.m.toJSON()).toBe(text);
  });

  it("d.ts：Model.imposedMotion 声明存在（1-based dof / series 联合），运行时可用", () => {
    const dts = readFileSync(path.join(here, "../../packages/fea.js/dist/index.d.ts"), "utf8");
    expect(dts).toContain(
      "imposedMotion(opts: { node: Node; dof: number; series: LinearSeries | ConstantSeries | Path | Trig }): void;",
    );
    const m = new Model({ ndm: 2, ndf: 3 });
    expect(typeof (m as any).imposedMotion).toBe("function");
  });
});
