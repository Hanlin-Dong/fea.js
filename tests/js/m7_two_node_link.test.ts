// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-11 · TwoNodeLink 两节点连接单元（2D/3D，局部方向单轴材料槽位；null 槽位不耦合）。
// 覆盖：facade `new TwoNodeLink({...})` 与 `m.addTwoNodeLink(...)`、2D 轴向/剪切/转动解析、
// 45° orientation 解耦与刚度矩阵、默认方向、null 槽位、3D 6 槽 + vecxz、Steel01 循环、
// 等效 Truss 逐点、静力各算法/DC/ArcLength/MinUnbalDispNorm、时程 5 积分器、eigen、
// recorder/envelope、全部校验错误（badArgs/nonFinite/unknown key）、快照往返/续算/旧/畸形。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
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
  HHT,
  TRBDF2,
  GeneralizedAlpha,
  ExplicitDifference,
  ConstantSeries,
  LinearSeries,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/M7_two_node_link.json"), "utf8"));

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
  if (part !== undefined) expect(String(err.message)).toContain(part);
  return err as Error;
}

function close(got: number, want: number, tol: number, what: string) {
  const d = Math.abs(got - want);
  expect(d, `${what}: got ${got}, want ${want} (|Δ| = ${d})`).toBeLessThanOrEqual(tol * Math.max(Math.abs(want), 1));
}

function closeVec(got: ArrayLike<number>, want: number[], tol: number, what: string) {
  expect(got.length, `${what}: length`).toBe(want.length);
  for (let i = 0; i < want.length; i++) close(got[i], want[i], tol, `${what}[${i}]`);
}

const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 30 });
const algos = () => [
  ["Linear", new Linear()],
  ["NewtonRaphson", newton()],
  ["ModifiedNewton", new ModifiedNewton({ tol: 1e-10, maxIter: 120 })],
  ["NewtonLineSearch", new NewtonLineSearch({ tol: 1e-10, maxIter: 30 })],
  ["Broyden", new Broyden({ tol: 1e-10, maxIter: 30 })],
  ["BFGS", new BFGS({ tol: 1e-10, maxIter: 30 })],
  ["KrylovNewton", new KrylovNewton({ tol: 1e-10, maxIter: 30, maxDim: 4 })],
] as const;

function runStatic(m: any, steps = 1, algorithm: any = new Linear()) {
  return m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm }).run(steps);
}

function withInitial(model: any, tag: number, init: { u?: number; v?: number; a?: number }) {
  const j = JSON.parse(model.toJSON());
  const n = j.nodes.find((x: any) => x.tag === tag);
  const u = init.u ?? 0;
  const v = init.v ?? 0;
  const a = init.a ?? 0;
  n.disp[0] = n.dispCommit[0] = u;
  n.vel[0] = n.velCommit[0] = v;
  n.accel[0] = n.accelCommit[0] = a;
  return Model.fromJSON(JSON.stringify(j));
}

describe("M7-11 · TwoNodeLink 构造 / 解析 / 方向", () => {
  it("2D 轴向/剪切/转动三槽解析 + basicForce/basicDeformation/force/axialForce + 默认方向", () => {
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
    runStatic(m);
    closeVec(el.basicDeformation(), [0.00024, -0.00264, 0.001], 1e-12, "bd");
    closeVec(el.basicForce(), [0.24, -1.32, 0.3], 1e-12, "bf");
    closeVec(n2.disp(), [0.002256, -0.001392, 0.001], 1e-12, "disp");
    closeVec(el.force(), [-1.2, 0.6, -0.3, 1.2, -0.6, 0.3], 1e-11, "force");
    close(el.axialForce(), 0.24, 1e-12, "axialForce");
    expect(el.tag).toBe(1);

    // 节点非重合 (3,4) → 默认 x=(0.6,0.8)
    const m2 = new Model({ ndm: 2, ndf: 2 });
    const a1 = m2.addNode(1, 3, 4);
    const a2 = m2.addNode(2, 0, 0);
    a1.fix("all");
    const e2 = m2.addElement(
      new TwoNodeLink({
        i: a1,
        j: a2,
        materials: [new Elastic({ E: 100 }), new Elastic({ E: 200 })],
      }),
    );
    m2.plainPattern().nodalLoad(a2, { fx: 1, fy: 2 });
    runStatic(m2);
    closeVec(e2.basicDeformation(), [-0.022, -0.002], 1e-12, "default orient bd");
    closeVec(e2.basicForce(), [-2.2, -0.4], 1e-12, "default orient bf");
  });

  it("45° orientation 解耦：K = ½[[k1+k2, k1−k2],[k1−k2, k1+k2]]，d0/d1 独立", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    const el = m.addElement(
      new TwoNodeLink({
        i: n1,
        j: n2,
        materials: [new Elastic({ E: 100 }), new Elastic({ E: 200 })],
        orientation: [1, 1],
      }),
    );
    m.plainPattern().nodalLoad(n2, { fx: 1 });
    runStatic(m);
    const s2 = Math.SQRT2;
    closeVec(el.basicDeformation(), [1 / (100 * s2), -1 / (200 * s2)], 1e-12, "bd");
    closeVec(el.basicForce(), [1 / s2, -1 / s2], 1e-12, "bf");
    closeVec(n2.disp(), [(1 / (100 * s2) + 1 / (200 * s2)) / s2, (1 / (100 * s2) - 1 / (200 * s2)) / s2], 1e-12, "disp");
    const K = m.systemMatrix();
    const at = (r: number, c: number) => {
      let s = 0;
      for (let i = 0; i < K.values.length; i++) if (K.rowIndices[i] === r && K.colIndices[i] === c) s += K.values[i];
      return s;
    };
    close(at(0, 0), 150, 1e-12, "K00");
    close(at(0, 1), -50, 1e-12, "K01");
    close(at(1, 1), 150, 1e-12, "K11");
    close(at(0, 2), -150, 1e-12, "K02");
    close(at(1, 3), -150, 1e-12, "K13");
  });

  it("null 槽位不耦合（2D 槽 0 空 / ndf=2 仅剪切）+ 平行单元 + 等效 Truss 逐点", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    n2.fix("ux");
    const el = m.addElement(
      new TwoNodeLink({ i: n1, j: n2, materials: [null, new Elastic({ E: 200 }), new Elastic({ E: 300 })] }),
    );
    m.plainPattern().nodalLoad(n2, { fx: 0, fy: 2, mz: 0.6 });
    runStatic(m);
    closeVec(n2.disp(), [0, 0.01, 0.002], 1e-12, "disp");
    closeVec(el.basicForce(), [0, 2, 0.6], 1e-12, "bf");
    closeVec(el.basicDeformation(), [0, 0.01, 0.002], 1e-12, "bd");
    expectFeaError(() => el.axialForce(), "unimplemented", "axialForce");
    expectFeaError(() => m.recorder({ element: el, field: "axialForce" }), "unimplemented", "axialForce");
    expectFeaError(() => m.recorder({ element: el, field: "axialForce", component: 0 }), "unimplemented", "axialForce");
    expectFeaError(() => m.recorder({ element: el, field: "axialForce", component: 1 }), "badArgs", "axialForce");

    const m2 = new Model({ ndm: 2, ndf: 2 });
    const a1 = m2.addNode(1, 0, 0);
    const a2 = m2.addNode(2, 0, 0);
    a1.fix("all");
    a2.fix("ux");
    const e2 = m2.addElement(new TwoNodeLink({ i: a1, j: a2, materials: [null, new Elastic({ E: 500 })] }));
    m2.plainPattern().nodalLoad(a2, { fy: 5 });
    runStatic(m2);
    close(a2.disp()[1], 0.01, 1e-12, "shear uy");
    closeVec(e2.basicForce(), [0, 5], 1e-12, "shear bf");

    // 两个平行 TwoNodeLink 刚度叠加
    const mp = new Model({ ndm: 2, ndf: 2 });
    const p1 = mp.addNode(1, 0, 0);
    const p2 = mp.addNode(2, 0, 0);
    p1.fix("all");
    mp.addElement(new TwoNodeLink({ i: p1, j: p2, materials: [new Elastic({ E: 100 }), new Elastic({ E: 200 })] }));
    mp.addElement(new TwoNodeLink({ i: p1, j: p2, materials: [new Elastic({ E: 300 }), null] }));
    mp.plainPattern().nodalLoad(p2, { fx: 4, fy: 6 });
    runStatic(mp);
    closeVec(p2.disp(), [0.01, 0.03], 1e-12, "parallel disp");

    // 等效 Truss 逐点逐位一致
    const build = (link: boolean) => {
      const mm = new Model({ ndm: 2, ndf: 2 });
      const q1 = mm.addNode(1, 0, 0);
      const q2 = mm.addNode(2, 1, 0);
      q1.fix("all");
      q2.fix("uy");
      const e = link
        ? mm.addElement(new TwoNodeLink({ i: q1, j: q2, materials: [new Elastic({ E: 1000 })] }))
        : mm.addElement(new Truss({ i: q1, j: q2, A: 1, material: new Elastic({ E: 1000 }) }));
      mm.plainPattern().nodalLoad(q2, { fx: 10 });
      return { mm, q2, e };
    };
    const A = build(true);
    const B = build(false);
    for (let s = 1; s <= 5; s++) {
      runStatic(A.mm);
      runStatic(B.mm);
      expect(Array.from(A.q2.disp())).toEqual(Array.from(B.q2.disp()));
      expect(A.e.axialForce()).toBe(B.e.axialForce());
      expect(Array.from(A.e.force())).toEqual(Array.from(B.e.force()));
      close(A.e.axialForce(), 10 * s, 1e-12, "N");
    }
  });

  it("null 槽位保留几何投影：orientation [0.6,0.8]、[null, Elastic(500)] 的 basicDeformation/basicForce", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    n2.fix("ux");
    const el = m.addElement(
      new TwoNodeLink({
        i: n1,
        j: n2,
        materials: [null, new Elastic({ E: 500 })],
        orientation: [0.6, 0.8],
      }),
    );
    m.plainPattern().nodalLoad(n2, { fy: 2 });
    runStatic(m);
    closeVec(n2.disp(), [0, 2 / 180], 1e-12, "u");
    closeVec(el.basicDeformation(), [(0.8 * 2) / 180, (0.6 * 2) / 180], 1e-12, "bd（空槽为几何投影）");
    closeVec(el.basicForce(), [0, (500 * 0.6 * 2) / 180], 1e-12, "bf（空槽恒 0）");
    expectFeaError(() => el.axialForce(), "unimplemented", "axialForce");
  });

  it("3D 6 槽 + vecxz（x=(0,0,1), vecxz=(-1,0,0) → y=(0,1,0), z=(-1,0,0)）+ 缺省方向/vecxz", () => {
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
    runStatic(m);
    closeVec(n2.disp(), [1 / 300, 0.01, 0.03, 0.4 / 600, 0.001, 0.0015], 1e-12, "3D disp");
    closeVec(el.basicDeformation(), [0.03, 0.01, -1 / 300, 0.0015, 0.001, -0.4 / 600], 1e-12, "3D bd");
    closeVec(el.basicForce(), [3, 2, -1, 0.6, 0.5, -0.4], 1e-12, "3D bf");
    closeVec(
      el.force(),
      [-1, -2, -3, -0.4, -0.5, -0.6, 1, 2, 3, 0.4, 0.5, 0.6],
      1e-12,
      "3D force",
    );
    close(el.axialForce(), 3, 1e-12, "3D axialForce");

    const m3 = new Model({ ndm: 3, ndf: 6 });
    const b1 = m3.addNode(1, 0, 0, 0);
    const b2 = m3.addNode(2, 0, 3, 4);
    b1.fix("all");
    b2.fix("rx", "ry", "rz");
    const e3 = m3.addElement(
      new TwoNodeLink({
        i: b1,
        j: b2,
        materials: [new Elastic({ E: 100 }), new Elastic({ E: 200 }), new Elastic({ E: 300 })],
      }),
    );
    m3.plainPattern().nodalLoad(b2, { fx: 1, fy: 2, fz: 3 });
    runStatic(m3);
    // x=(0,0.6,0.8), z=(0,-0.8,0.6), y=(-1,0,0) → d=[3.6, -1, 0.2]
    closeVec(e3.basicDeformation(), [3.6 / 100, -1 / 200, 0.2 / 300], 1e-12, "3D default bd");
    closeVec(e3.basicForce(), [3.6, -1, 0.2], 1e-12, "3D default bf");
    closeVec(b2.disp(), [0.005, 0.0216 - 0.0008 / 1.5, 0.0292, 0, 0, 0], 1e-12, "3D default disp");
  });

  it("Steel01 循环（DisplacementControl）与等效 Truss Steel01 逐点一致", () => {
    const build = (link: boolean) => {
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
    let u = 0;
    for (const du of incs) {
      for (const M of [A, B]) {
        M.m
          .analysis("static", {
            integrator: new DisplacementControl({ node: M.n2, dof: "ux", step: du }),
            algorithm: newton(),
          })
          .run(1);
      }
      u += du;
      close(A.n2.disp()[0], u, 1e-10, "u");
      expect(A.n2.disp()[0]).toBe(B.n2.disp()[0]);
      expect(A.el.basicForce()[0]).toBe(B.el.axialForce());
      close(A.el.axialForce(), B.el.axialForce(), 1e-14, "axialForce vs Truss Steel01");
      expect(A.el.basicForce()[1]).toBe(0);
      expect(A.el.basicDeformation()[1]).toBe(0);
    }
  });
});

describe("M7-11 · TwoNodeLink 分析路径 / recorder / 快照 / 校验", () => {
  it("静力：LoadControl 全算法、DC、ArcLength、MinUnbalDispNorm", () => {
    const build = () => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 0, 0);
      n1.fix("all");
      const el = m.addElement(
        new TwoNodeLink({
          i: n1,
          j: n2,
          materials: [new Elastic({ E: 1000 }), new Elastic({ E: 500 })],
          orientation: [1, 0],
        }),
      );
      m.plainPattern().nodalLoad(n2, { fx: 1, fy: 2 });
      return { m, n2, el };
    };
    for (const [name, alg] of algos()) {
      const { m, n2, el } = build();
      const r = m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: alg }).run(1);
      expect(r.ok, name).toBe(true);
      close(n2.disp()[0], 0.001, 1e-9, `${name} ux`);
      close(n2.disp()[1], 0.004, 1e-9, `${name} uy`);
      close(el.axialForce(), 1, 1e-8, `${name} N`);
    }
    for (const [name, alg] of algos()) {
      if (name === "Linear") continue;
      const { m, n2, el } = build();
      n2.fix("uy");
      m.analysis("static", {
        integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.002 }),
        algorithm: alg,
      }).run(1);
      close(el.axialForce(), 2, 1e-8, `DC ${name}`);
    }
    const arc = build();
    arc.n2.fix("uy");
    for (let s = 1; s <= 3; s++) {
      arc.m.analysis("static", { integrator: new ArcLength({ step: 0.002 }), algorithm: newton() }).run(1);
      close(arc.el.axialForce(), 2 * s, 1e-8, "ArcLength N");
    }
    const mu = build();
    mu.n2.fix("uy");
    const muA = mu.m.analysis("static", {
      integrator: new MinUnbalDispNorm({ dlambda1: 1, Jd: 1, minLambda: 1e-4, maxLambda: 5 }),
      algorithm: newton(),
    });
    for (let s = 1; s <= 3; s++) {
      muA.run(1);
      close(mu.el.axialForce(), 1 * muA.time, 1e-8, "MinUnbal N");
      close(mu.n2.disp()[0], 0.001 * muA.time, 1e-9, "MinUnbal ux");
    }
    expect(muA.time).toBeGreaterThan(0);
  });

  it("时程：5 积分器自由振动（u0=1, ω=10）+ 质量比例阻尼；eigen；recorder/envelope", () => {
    const build = () => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 0, 0);
      n1.fix("all");
      n2.fix("uy");
      n2.mass({ ux: 1 });
      const el = m.addElement(
        new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 100 }), null], orientation: [1, 0] }),
      );
      return { m, n2, el };
    };
    const cases: Array<[string, any, number, number, number]> = [
      ["Newmark", new Newmark(), 0.005, 126, 2e-3],
      ["HHT", new HHT({ alpha: 0.9 }), 0.005, 126, 5e-3],
      ["TRBDF2", new TRBDF2(), 0.005, 126, 5e-3],
      ["GeneralizedAlpha", new GeneralizedAlpha({ rhoInf: 1 }), 0.005, 126, 2e-3],
      ["ExplicitDifference", new ExplicitDifference(), 0.002, 315, 2e-3],
    ];
    for (const [name, integ, dt, steps, tol] of cases) {
      const m = withInitial(build().m, 2, { u: 1, a: -100 });
      const nv = m.node(2);
      const a = m.analysis("transient", { dt, integrator: integ, algorithm: newton() });
      let maxErr = 0;
      for (let k = 1; k <= steps; k++) {
        a.run(1);
        maxErr = Math.max(maxErr, Math.abs(nv.disp()[0] - Math.cos(10 * k * dt)));
      }
      expect(maxErr, name).toBeLessThan(tol);
    }
    const md = withInitial(build().m, 2, { u: 1, a: -100 });
    const nd = md.node(2);
    md.rayleigh({ alphaM: 2 });
    const ad = md.analysis("transient", { dt: 0.005, integrator: new Newmark(), algorithm: new Linear() });
    let env = 0;
    for (let k = 0; k < 130; k++) {
      ad.run(1);
      if (ad.time >= 0.55) env = Math.max(env, Math.abs(nd.disp()[0]));
    }
    expect(env).toBeGreaterThan(0.4);
    expect(env).toBeLessThan(0.65);

    const { m: me, n2: ne, el: ee } = build();
    const before = me.toJSON();
    const eig = me.eigen(1);
    close(eig.eigenvalues[0], 100, 1e-10, "lambda");
    close(eig.frequencies[0], 10, 1e-10, "omega");
    expect(me.toJSON()).toBe(before);

    const rBf1 = me.recorder({ element: ee, field: "basicForce", component: 1 });
    const rAx = me.recorder({ element: ee, field: "axialForce" });
    const rBd0 = me.recorder({ element: ee, field: "basicDeformation", component: 0 });
    const envR = me.envelopeRecorder({ element: ee, field: "basicForce", component: 0 });
    me.plainPattern(new LinearSeries({ factor: 1 })).nodalLoad(ne, { fx: 1 });
    const ar = me.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() });
    for (let s = 1; s <= 3; s++) {
      ar.run(1);
      expect(rBf1.values()[s - 1]).toBe(ee.basicForce()[1]);
      expect(rAx.values()[s - 1]).toBe(ee.axialForce());
      expect(rBd0.values()[s - 1]).toBe(ee.basicDeformation()[0]);
    }
    close(envR.absMax(), 3, 1e-12, "envelope absMax");
    expect(envR.length).toBe(3);
    expectFeaError(() => me.recorder({ element: ee, field: "stress" }), "badArgs", "stress");
    expectFeaError(() => me.recorder({ element: ee, field: "basicForce", component: 2 }), "badArgs", "basicForce");
    expectFeaError(() => me.recorder({ element: ee, field: "axialForce", component: 1 }), "badArgs", "axialForce");
  });

  it("校验错误：未知键/非法材料/非 Node/i==j/缺失节点/空或全 null/槽位越界/orientation/vecxz；失败不改状态", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    expectFeaError(() => new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1 })], bogus: 1 } as any), "badArgs");
    expectFeaError(() => m.addElement({ kind: "TwoNodeLink", i: 1, j: n2, materials: [new Elastic({ E: 1 })] } as any), "badArgs", "Node");
    expectFeaError(() => m.addElement(new TwoNodeLink({ i: n1, j: n1, materials: [new Elastic({ E: 1 })] })), "badArgs");
    const n3 = m.addNode(3, 0, 0);
    const before = m.toJSON();
    expectFeaError(() => m.addElement(new TwoNodeLink({ i: n1, j: n3, materials: [] })), "badArgs");
    expectFeaError(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [null, null] })), "badArgs");
    expectFeaError(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1 }), new Elastic({ E: 2 }), new Elastic({ E: 3 })] })), "badArgs");
    expectFeaError(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1 })], orientation: [NaN, 0] })), "nonFinite");
    expectFeaError(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1 })], orientation: [0, 0] })), "badArgs");
    expectFeaError(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1 })], orientation: [1, 0, 0] })), "badArgs");
    expectFeaError(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [new Elastic({ E: 1 })], vecxz: [0, 0, 1] })), "badArgs", "vecxz");
    expectFeaError(() => m.addElement(new TwoNodeLink({ i: n1, j: n2, materials: [{ kind: "Nope" } as any] })), "badArgs");
    expect(m.toJSON()).toBe(before);
    expect(m.node(3).tag).toBe(3);

    // 直接 API：m.addTwoNodeLink(i, j, materials, orientation?, vecxz?) 与 Node 句柄校验
    const direct = (m as any).addTwoNodeLink(n1, n2, [new Elastic({ E: 100 }), null], [1, 0]);
    expect(direct.tag).toBe(1);
    expectFeaError(() => (m as any).addTwoNodeLink(n1, n1, [new Elastic({ E: 1 })]), "badArgs");

    const m3 = new Model({ ndm: 3, ndf: 6 });
    const a1 = m3.addNode(1, 0, 0, 0);
    const a2 = m3.addNode(2, 0, 0, 2);
    const mats = [new Elastic({ E: 1 }), new Elastic({ E: 2 }), new Elastic({ E: 3 })];
    expectFeaError(() => m3.addElement(new TwoNodeLink({ i: a1, j: a2, materials: mats, orientation: [1, 0, 0], vecxz: [NaN, 0, 1] })), "nonFinite");
    expectFeaError(() => m3.addElement(new TwoNodeLink({ i: a1, j: a2, materials: mats, orientation: [1, 0, 0], vecxz: [0, 0, 0] })), "badArgs");
    expectFeaError(() => m3.addElement(new TwoNodeLink({ i: a1, j: a2, materials: mats, orientation: [1, 0, 0], vecxz: [2, 0, 0] })), "badArgs");
    expectFeaError(() => m3.addElement(new TwoNodeLink({ i: a1, j: a2, materials: mats, vecxz: [0, 0, 1] })), "badArgs");
    expectFeaError(() => m3.addElement(new TwoNodeLink({ i: a1, j: a2, materials: mats, vecxz: [0, 0, 1, 0] })), "badArgs");
    const ok3 = m3.addElement(new TwoNodeLink({ i: a1, j: a2, materials: mats, vecxz: [0, 1, 0] }));
    expect(ok3.tag).toBe(1);
    // 3D 缺省方向沿 z + 缺省 vecxz=[0,0,1] → 创建期 badArgs；节点沿 x 的合法缺省通过
    expectFeaError(() => m3.addElement(new TwoNodeLink({ i: a1, j: a2, materials: mats })), "badArgs", "parallel");
    const m3x = new Model({ ndm: 3, ndf: 6 });
    const x1 = m3x.addNode(1, 0, 0, 0);
    const x2 = m3x.addNode(2, 2, 0, 0);
    const okx = m3x.addElement(new TwoNodeLink({ i: x1, j: x2, materials: mats }));
    expect(okx.tag).toBe(1);
    expectFeaError(
      () =>
        m3.addElement(
          new TwoNodeLink({ i: a1, j: a2, materials: [1, 2, 3, 4, 5, 6, 7].map((E) => new Elastic({ E })) }),
        ),
      "badArgs",
    );
  });

  it("快照：JSON/binary 往返、Steel01 循环中途恢复续算逐位一致、旧快照兼容、畸形 badArgs", () => {
    const build = () => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 0, 0);
      n1.fix("all");
      n2.fix("uy");
      m.addElement(
        new TwoNodeLink({
          i: n1,
          j: n2,
          materials: [new Steel01({ Fy: 2, E: 100, b: 0.05 }), null],
          orientation: [1, 0],
        }),
      );
      m.plainPattern().nodalLoad(n2, { fx: 1 });
      return m;
    };
    const step = (m: any, du: number) =>
      m
        .analysis("static", {
          integrator: new DisplacementControl({ node: m.node(2), dof: "ux", step: du }),
          algorithm: newton(),
        })
        .run(1);
    const incs = [0.01, 0.01, 0.01, -0.01, -0.02, -0.01, 0.01, 0.02, 0.03];
    const cont = build();
    for (const du of incs) step(cont, du);

    const m = build();
    for (const du of incs.slice(0, 4)) step(m, du);
    const json = m.toJSON();
    expect(json).toContain('"type": "TwoNodeLink"');
    const rj = Model.fromJSON(json);
    const bytes = m.saveBinary();
    const rb = Model.loadBinary(bytes);
    expect(rj.toJSON()).toBe(json);
    expect(rb.toJSON()).toBe(json);
    expect(rb.saveBinary()).toEqual(bytes);
    for (const du of incs.slice(4)) {
      step(m, du);
      step(rj, du);
      step(rb, du);
    }
    expect(m.toJSON()).toBe(cont.toJSON());
    expect(rj.toJSON()).toBe(cont.toJSON());
    expect(rb.toJSON()).toBe(cont.toJSON());
    expect(Array.from(rj.element(1).basicForce())).toEqual(Array.from(cont.element(1).basicForce()));
    expect(rj.element(1).axialForce()).toBe(cont.element(1).axialForce());

    // 旧快照（无 TwoNodeLink 字段）：Truss 模型往返不变
    const old = new Model({ ndm: 2, ndf: 2 });
    const t1 = old.addNode(1, 0, 0);
    const t2 = old.addNode(2, 1, 0);
    t1.fix("all");
    t2.fix("uy");
    old.addElement(new Truss({ i: t1, j: t2, A: 1, material: new Elastic({ E: 1000 }) }));
    old.plainPattern().nodalLoad(t2, { fx: 10 });
    runStatic(old);
    const oj = old.toJSON();
    expect(oj).not.toContain("TwoNodeLink");
    expect(Model.fromJSON(oj).toJSON()).toBe(oj);
    expect(Model.loadBinary(old.saveBinary()).toJSON()).toBe(oj);

    // 畸形快照
    const bad = (mut: (v: any) => void, code = "badArgs") => {
      const v = JSON.parse(json);
      mut(v);
      expectFeaError(() => Model.fromJSON(JSON.stringify(v)), code);
    };
    bad((v) => (v.elements[0].type = "TwoNodeLinkX"));
    bad((v) => delete v.elements[0].materials);
    bad((v) => (v.elements[0].materials = []));
    bad((v) => (v.elements[0].materials = [null, null]));
    bad((v) => (v.elements[0].materials[0].type = "Nope"));
    bad((v) => (v.elements[0].vecxz = [0, 0, 1]));
    bad((v) => (v.elements[0].orientation = [0, 0]));
    bad((v) => (v.elements[0].orientation = [1, 0, 0]));
    bad((v) => (v.elements[0].i = 2));
    bad((v) => delete v.elements[0].state);
    bad((v) => (v.elements[0].state.deformation = [0]));
    bad((v) => (v.elements[0].state.extra = 1));
    bad((v) => (v.elements[0].extra = 1));
    bad((v) => (v.elements[0].i = 99));
    bad((v) => (v.elements[0].state.force[1] = 7));
    bad((v) => (v.elements[0].state.tangent[1] = 9));
    bad((v) => (v.elements[0].state.cForce[1] = 7));
    bad((v) => (v.elements[0].state.cTangent[1] = 9));

    // 3D 缺省方向 + vecxz 平行：JSON 恢复入口拒绝（合法 base 往返通过）
    const m3 = new Model({ ndm: 3, ndf: 6 });
    const b1 = m3.addNode(1, 0, 0, 0);
    const b2 = m3.addNode(2, 0, 0, 2);
    m3.addElement(
      new TwoNodeLink({
        i: b1,
        j: b2,
        materials: [new Elastic({ E: 1 }), new Elastic({ E: 2 }), new Elastic({ E: 3 })],
        orientation: [0, 0, 1],
        vecxz: [0, 1, 0],
      }),
    );
    const base3 = m3.toJSON();
    expect(Model.fromJSON(base3).toJSON()).toBe(base3);
    const j3 = JSON.parse(base3);
    j3.elements[0].orientation = null;
    j3.elements[0].vecxz = [0, 0, 1];
    expectFeaError(() => Model.fromJSON(JSON.stringify(j3)), "badArgs", "parallel");
    j3.elements[0].vecxz = null;
    expectFeaError(() => Model.fromJSON(JSON.stringify(j3)), "badArgs", "parallel");
    j3.elements[0].vecxz = [0, 1, 0];
    expect(Model.fromJSON(JSON.stringify(j3)).toJSON()).toContain('"orientation": null');
  });
});

describe("M7-11 · TwoNodeLink golden 对拍 / 大有限数缩放归一化", () => {
  it("线性 7 协议（含非重合 2d_ndf3_noncoincident / 3d_6slot_noncoincident）与 OpenSees 3.8 golden 一致", () => {
    const rtol: number = golden.tolerance.rtol;
    const atol: number = golden.tolerance.atol;
    const closeG = (got: ArrayLike<number>, want: number[], what: string) => {
      expect(got.length, `${what} length`).toBe(want.length);
      for (let i = 0; i < want.length; i++) {
        const d = Math.abs(got[i] - want[i]);
        expect(d, `${what}[${i}]: got ${got[i]}, want ${want[i]}`).toBeLessThanOrEqual(atol + rtol * Math.max(Math.abs(got[i]), Math.abs(want[i])));
      }
    };
    const lin = golden.values.protocols.filter((p: any) => p.name !== "2d_steel01_cycle");
    expect(lin.length).toBe(7);
    const dofKeys = ["ux", "uy", "uz", "rx", "ry", "rz"];
    const loadKeys = ["fx", "fy", "mz"];
    const loadKeys3 = ["fx", "fy", "fz", "mx", "my", "mz"];
    const names = new Set<string>();
    for (const p of lin) {
      const m = new Model({ ndm: p.ndm, ndf: p.ndf });
      const n1 = m.addNode(1, ...p.coords[0]);
      const n2 = m.addNode(2, ...p.coords[1]);
      n1.fix("all");
      const fix2: string[] = [];
      p.fix2.forEach((f: number, i: number) => {
        if (f === 1) fix2.push(dofKeys[i]);
      });
      if (fix2.length > 0) n2.fix(...fix2);
      const mats = p.materials.map((mv: any) =>
        mv === null ? null : new Elastic({ E: mv.params.E }),
      );
      const opts: any = { i: n1, j: n2, materials: mats };
      if (p.orientation !== null) opts.orientation = p.orientation;
      if (p.vecxz !== null) opts.vecxz = p.vecxz;
      const el = m.addElement(new TwoNodeLink(opts));
      const keys = p.ndf === 3 ? loadKeys : p.ndf === 6 ? loadKeys3 : ["fx", "fy"];
      const load: any = {};
      p.load.forEach((v: number, i: number) => (load[keys[i]] = v));
      m.plainPattern().nodalLoad(n2, load);
      m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() }).run(1);
      closeG(n2.disp(), p.disp, `${p.name} disp`);
      closeG(el.basicDeformation(), p.basicDeformation, `${p.name} basicDeformation`);
      closeG(el.basicForce(), p.basicForce, `${p.name} basicForce`);
      const coincident = JSON.stringify(p.coords[0]) === JSON.stringify(p.coords[1]);
      if (coincident || p.ndf === 2) closeG(el.force(), p.eleForce, `${p.name} eleForce`);
      names.add(p.name);
    }
    expect(names.has("2d_ndf3_noncoincident")).toBe(true);
    expect(names.has("3d_6slot_noncoincident")).toBe(true);
  });

  it("大有限数 orientation / vecxz（1e308）缩放归一化与普通同方向向量等价", () => {
    const solve2d = (ori: number[]) => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 0, 0);
      n1.fix("all");
      const el = m.addElement(
        new TwoNodeLink({
          i: n1,
          j: n2,
          materials: [new Elastic({ E: 100 }), new Elastic({ E: 200 })],
          orientation: ori,
        }),
      );
      m.plainPattern().nodalLoad(n2, { fx: 1, fy: 2 });
      runStatic(m);
      return { u: Array.from(n2.disp()), bf: Array.from(el.basicForce()) };
    };
    const a2 = solve2d([1e308, 1e308]);
    const b2 = solve2d([1, 1]);
    closeVec(a2.u, b2.u, 1e-14, "2D big orientation u");
    closeVec(a2.bf, b2.bf, 1e-14, "2D big orientation bf");

    const solve3d = (ori: number[] | null, vecxz: number[] | null) => {
      const m = new Model({ ndm: 3, ndf: 6 });
      const n1 = m.addNode(1, 0, 0, 0);
      const n2 = m.addNode(2, 0, 0, 2);
      n1.fix("all");
      n2.fix("rx", "ry", "rz");
      const opts: any = {
        i: n1,
        j: n2,
        materials: [new Elastic({ E: 100 }), new Elastic({ E: 200 }), new Elastic({ E: 300 })],
      };
      if (ori !== null) opts.orientation = ori;
      if (vecxz !== null) opts.vecxz = vecxz;
      const el = m.addElement(new TwoNodeLink(opts));
      m.plainPattern().nodalLoad(n2, { fx: 1, fy: 2, fz: 3 });
      runStatic(m);
      return { u: Array.from(n2.disp()), bf: Array.from(el.basicForce()) };
    };
    const ao = solve3d([1e308, 1e308, 0], null);
    const bo = solve3d([1, 1, 0], null);
    closeVec(ao.u, bo.u, 1e-14, "3D big orientation u");
    closeVec(ao.bf, bo.bf, 1e-14, "3D big orientation bf");
    const av = solve3d([0, 0, 1], [1e308, 1e308, 0]);
    const bv = solve3d([0, 0, 1], [1, 1, 0]);
    closeVec(av.u, bv.u, 1e-14, "3D big vecxz u");
    closeVec(av.bf, bv.bf, 1e-14, "3D big vecxz bf");
  });
});
