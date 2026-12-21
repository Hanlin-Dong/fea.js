// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-05 · 时程积分器补全：GeneralizedAlpha（Chung–Hulbert 1993）与 ExplicitDifference（中心差分显式）。
// 解析对照（SDOF 自由/受迫振动、Rayleigh 阻尼、离散色散）、谱半径/阻尼、条件稳定、质量/阻尼校验、
// M6.5 JSON+二进制快照续算、JS facade/d.ts 入口。
import { describe, expect, it } from "vitest";
import {
  Model,
  Truss,
  Elastic,
  LinearSeries,
  ConstantSeries,
  GeneralizedAlpha,
  ExplicitDifference,
  Newmark,
  HHT,
  TRBDF2,
  ElasticBeamColumn2D,
  ElasticMembranePlateSection,
  ShellMITC4,
  Path,
  Trig,
  Linear,
  NewtonRaphson,
  ModifiedNewton,
  Broyden,
} from "fea.js";

const W = 10; // sqrt(k/m)

function expectFeaError(fn: () => unknown, code: string) {
  let err: any = null;
  try {
    fn();
  } catch (e) {
    err = e;
  }
  expect(err, `expected FeaError(${code})`).not.toBeNull();
  expect(err.name).toBe("FeaError");
  expect(err.code).toBe(code);
  return err as Error;
}

function maxDiff(a: ArrayLike<number>, b: ArrayLike<number>) {
  expect(a.length).toBe(b.length);
  let m = 0;
  for (let i = 0; i < a.length; i++) m = Math.max(m, Math.abs(a[i] - b[i]));
  return m;
}

const newton = (tol = 1e-10, maxIter = 30) => new NewtonRaphson({ tol, maxIter });

/** SDOF：节点 1 (0,0) 全固；节点 2 (1,0) uy 固定、ux 自由；Truss A=1 E=100 → k=100。 */
function buildSdof(mass = 1, opts: { elemRho?: number; consistent?: boolean } = {}) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  if (mass > 0) n2.mass({ ux: mass });
  const el = m.addElement(
    new Truss({
      i: n1,
      j: n2,
      A: 1,
      material: new Elastic({ E: 100 }),
      ...(opts.elemRho !== undefined ? { rho: opts.elemRho } : {}),
      ...(opts.consistent !== undefined ? { consistent: opts.consistent } : {}),
    }),
  );
  return { m, n1, n2, el };
}

/** 经 toJSON/fromJSON 设置初始状态（disp/vel/accel 及 commit）。 */
function withInitial(
  model: Model,
  tag: number,
  init: { u?: number; v?: number; a?: number },
): Model {
  const j = JSON.parse(model.toJSON());
  const n = j.nodes.find((x: any) => x.tag === tag);
  const u = init.u ?? 0;
  const v = init.v ?? 0;
  const a = init.a ?? 0;
  n.disp[0] = u;
  n.dispCommit[0] = u;
  n.vel[0] = v;
  n.velCommit[0] = v;
  n.accel[0] = a;
  n.accelCommit[0] = a;
  return Model.fromJSON(JSON.stringify(j));
}

/** 3-DOF 链：节点 1 全固；节点 2/3/4 仅 ux 自由、m=1；3 根 Truss；恒载 P=1 于节点 4。 */
function buildChain3() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const nodes = [];
  for (let tag = 1; tag <= 4; tag++) nodes.push(m.addNode(tag, tag - 1, 0));
  nodes[0].fix("all");
  for (let i = 1; i < 4; i++) {
    nodes[i].fix("uy");
    nodes[i].mass({ ux: 1 });
  }
  for (let i = 0; i < 3; i++) {
    m.addElement(new Truss({ i: nodes[i], j: nodes[i + 1], A: 1, material: new Elastic({ E: 100 }) }));
  }
  const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
  p.nodalLoad(nodes[3], { fx: 1 });
  return { m, nodes };
}

describe("M7-05 · GeneralizedAlpha (Chung–Hulbert)", () => {
  it("constructor: defaults, rhoInf/alphaM/alphaF mapping, null/undefined, validation", () => {
    const d = new GeneralizedAlpha();
    expect(d.rhoInf).toBe(1);
    expect(d.alphaM).toBeCloseTo(0.5, 15);
    expect(d.alphaF).toBeCloseTo(0.5, 15);
    expect(d.gamma).toBeCloseTo(0.5, 15);
    expect(d.beta).toBeCloseTo(0.25, 15);
    expect(d.kind).toBe("GeneralizedAlpha");
    // null/undefined/{} 同缺省
    for (const o of [undefined, null, {}]) {
      const g = new GeneralizedAlpha(o as any);
      expect(g.rhoInf).toBe(1);
      expect(g.alphaM).toBe(0.5);
    }
    // rhoInf=0 → alphaM=-1, alphaF=0, gamma=1.5, beta=1
    const g0 = new GeneralizedAlpha({ rhoInf: 0 });
    expect(g0.alphaM).toBeCloseTo(-1, 15);
    expect(g0.alphaF).toBeCloseTo(0, 15);
    expect(g0.gamma).toBeCloseTo(1.5, 15);
    expect(g0.beta).toBeCloseTo(1, 15);
    // rhoInf=0.5 → alphaM=0, alphaF=1/3, gamma=5/6, beta=4/9
    const g5 = new GeneralizedAlpha({ rhoInf: 0.5 });
    expect(g5.alphaM).toBeCloseTo(0, 15);
    expect(g5.alphaF).toBeCloseTo(1 / 3, 15);
    expect(g5.gamma).toBeCloseTo(5 / 6, 15);
    expect(g5.beta).toBeCloseTo(4 / 9, 15);
    // rhoInf=0.8 → alphaM=1/3, alphaF=4/9, gamma=11/18, beta=25/81
    const g8 = new GeneralizedAlpha({ rhoInf: 0.8 });
    expect(g8.alphaM).toBeCloseTo(1 / 3, 15);
    expect(g8.alphaF).toBeCloseTo(4 / 9, 15);
    expect(g8.gamma).toBeCloseTo(11 / 18, 15);
    expect(g8.beta).toBeCloseTo(25 / 81, 15);
    // 显式 alphaM/alphaF（与 rhoInf=0.5 等价）
    const ea = new GeneralizedAlpha({ alphaM: 0, alphaF: 1 / 3 });
    expect(ea.rhoInf).toBeCloseTo(0.5, 15);
    expect(ea.gamma).toBeCloseTo(5 / 6, 15);
    expect(ea.beta).toBeCloseTo(4 / 9, 15);
    // 选项键 null/undefined 视同缺省
    expect(new GeneralizedAlpha({ rhoInf: null as any }).rhoInf).toBe(1);
    expect(new GeneralizedAlpha({ rhoInf: undefined as any, gamma: null as any }).gamma).toBeCloseTo(0.5, 15);
    expect(new GeneralizedAlpha({ alphaM: null as any, alphaF: null as any }).rhoInf).toBe(1);
    // 显式 gamma/beta 合法
    const eg = new GeneralizedAlpha({ alphaM: 0, alphaF: 0, gamma: 0.6, beta: 0.3025 });
    expect(eg.gamma).toBe(0.6);
    expect(eg.beta).toBe(0.3025);

    // 非法：范围/冲突/成对/稳定性/未知键/类型
    expectFeaError(() => new GeneralizedAlpha({ rhoInf: -0.1 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ rhoInf: 1.1 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ rhoInf: NaN }), "nonFinite");
    expectFeaError(() => new GeneralizedAlpha({ rhoInf: Infinity }), "nonFinite");
    expectFeaError(() => new GeneralizedAlpha({ rhoInf: 0.8, alphaM: 0, alphaF: 0.3 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ rhoInf: 0.8, alphaM: 0 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ alphaM: 0 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ alphaF: 0.3 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ alphaM: -1.1, alphaF: 0 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ alphaM: 0, alphaF: -0.1 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ alphaM: 0.3, alphaF: 0.2 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ alphaM: 0.5, alphaF: 0.6 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ alphaM: NaN, alphaF: 0.2 }), "nonFinite");
    expectFeaError(() => new GeneralizedAlpha({ alphaM: 0, alphaF: 1 / 3, gamma: 0.8 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ alphaM: 0, alphaF: 1 / 3, beta: 0.4 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ alphaM: 0, alphaF: 1 / 3, gamma: 0.9, beta: 0.48 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ alphaM: "0.1" as any, alphaF: 0.2 }), "badArgs");
    expectFeaError(() => new GeneralizedAlpha({ rhoInf: 0.8, foo: 1 } as any), "badArgs");
    expectFeaError(() => new GeneralizedAlpha(0.8 as any), "badArgs");
    expectFeaError(() => new GeneralizedAlpha([] as any), "badArgs");

    // ExplicitDifference 构造
    const e0 = new ExplicitDifference();
    expect(e0.kind).toBe("ExplicitDifference");
    expect(new ExplicitDifference({} as any).kind).toBe("ExplicitDifference");
    expect(new ExplicitDifference(null as any).kind).toBe("ExplicitDifference");
    expect(new ExplicitDifference(undefined as any).kind).toBe("ExplicitDifference");
    expectFeaError(() => new ExplicitDifference({ foo: 1 } as any), "badArgs");
    expectFeaError(() => new ExplicitDifference(5 as any), "badArgs");
    expectFeaError(() => new ExplicitDifference([] as any), "badArgs");
  });

  it("SDOF free vibration: analytic O(dt²), rhoInf=1 equals Newmark(0.5,0.25), rhoInf=0 damps", () => {
    const dt = 0.02;
    const steps = 63;
    const tol = { 1.0: 0.05, 0.8: 0.05, 0.0: 0.25 } as Record<string, number>;
    for (const rho of [1.0, 0.8, 0.0]) {
      let m = buildSdof().m;
      m = withInitial(m, 2, { u: 1 });
      const n2 = m.node(2);
      const a = m.analysis("transient", {
        dt,
        integrator: new GeneralizedAlpha({ rhoInf: rho }),
        algorithm: newton(),
      });
      let maxErr = 0;
      for (let k = 1; k <= steps; k++) {
        const r = a.run(1);
        expect(r.ok).toBe(true);
        expect(r.steps).toBe(1);
        expect(r.iterations.length).toBe(1);
        const u = n2.disp()[0];
        maxErr = Math.max(maxErr, Math.abs(u - Math.cos(W * k * dt)));
      }
      expect(a.time).toBeCloseTo(steps * dt, 12);
      expect(maxErr, `rhoInf=${rho} error ${maxErr}`).toBeLessThan(tol[rho]);
    }

    // rhoInf=1 与 Newmark(0.5,0.25)（一致初始加速度 a0=-100）逐位级一致
    let mA = withInitial(buildSdof().m, 2, { u: 1, a: -100 });
    let mB = withInitial(buildSdof().m, 2, { u: 1, a: -100 });
    const aA = mA.analysis("transient", {
      dt,
      integrator: new GeneralizedAlpha({ rhoInf: 1 }),
      algorithm: new Linear(),
    });
    const aB = mB.analysis("transient", { dt, integrator: new Newmark(), algorithm: new Linear() });
    let maxD = 0;
    for (let k = 0; k < 30; k++) {
      aA.run(1);
      aB.run(1);
      maxD = Math.max(
        maxD,
        Math.abs(mA.node(2).disp()[0] - mB.node(2).disp()[0]),
        Math.abs(mA.node(2).vel()[0] - mB.node(2).vel()[0]),
      );
    }
    expect(maxD).toBeLessThan(1e-11);

    // rhoInf=0 高频耗散（Ω=2, dt=0.2）：长时振幅衰减；rhoInf=1 保持 ~1
    let md = withInitial(buildSdof().m, 2, { u: 1 });
    const ad = md.analysis("transient", {
      dt: 0.2,
      integrator: new GeneralizedAlpha({ rhoInf: 0 }),
      algorithm: newton(),
    });
    for (let k = 0; k < 60; k++) ad.run(1);
    expect(Math.abs(md.node(2).disp()[0])).toBeLessThan(0.01);
    let mn = withInitial(buildSdof().m, 2, { u: 1 });
    const an = mn.analysis("transient", {
      dt: 0.2,
      integrator: new GeneralizedAlpha({ rhoInf: 1 }),
      algorithm: newton(),
    });
    let maxAbs = 0;
    for (let k = 0; k < 60; k++) {
      an.run(1);
      maxAbs = Math.max(maxAbs, Math.abs(mn.node(2).disp()[0]));
    }
    expect(maxAbs).toBeGreaterThan(0.99);
    expect(maxAbs).toBeLessThan(1.001);
  });

  it("step load analytic, startup acceleration, Rayleigh 4 terms vs Newmark", () => {
    const dt = 0.01;
    const { m } = buildSdof();
    const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
    p.nodalLoad(m.node(2), { fx: 1 });
    const a = m.analysis("transient", {
      dt,
      integrator: new GeneralizedAlpha({ rhoInf: 0.8 }),
      algorithm: newton(),
    });
    let maxErr = 0;
    let maxA = 0;
    for (let k = 1; k <= 100; k++) {
      a.run(1);
      const u = m.node(2).disp()[0];
      maxErr = Math.max(maxErr, Math.abs(u - (1 - Math.cos(W * k * dt)) / 100));
      maxA = Math.max(maxA, Math.abs(m.node(2).accel()[0]));
    }
    expect(maxErr).toBeLessThan(2e-4);
    expect(maxA).toBeLessThan(1.3);
    expect(Number.isFinite(m.reactions()[2])).toBe(true);

    // Rayleigh 4 项：rhoInf=1 与 Newmark 一致（u/v ≤ 1e-10）
    const ray = { alphaM: 0.2, betaK: 0.01, betaKinit: 0.02, betaKcomm: 0.005 };
    const mk = () => {
      const m2 = withInitial(buildSdof().m, 2, { u: 1, a: -100 });
      m2.rayleigh(ray);
      return m2;
    };
    const g = mk();
    const n = mk();
    const ag = g.analysis("transient", {
      dt: 0.002,
      integrator: new GeneralizedAlpha({ rhoInf: 1 }),
      algorithm: new Linear(),
    });
    const an = n.analysis("transient", { dt: 0.002, integrator: new Newmark(), algorithm: new Linear() });
    let maxD = 0;
    for (let k = 0; k < 100; k++) {
      ag.run(1);
      an.run(1);
      maxD = Math.max(
        maxD,
        Math.abs(g.node(2).disp()[0] - n.node(2).disp()[0]),
        Math.abs(g.node(2).vel()[0] - n.node(2).vel()[0]),
      );
    }
    expect(maxD).toBeLessThan(1e-10);
    // 4 项阻尼真实衰减（末位移明显小于初始）
    expect(Math.abs(g.node(2).disp()[0])).toBeLessThan(0.95);
  });

  it("M6.5 JSON + binary snapshot interrupt/resume ≤1e-12 (GA, Rayleigh 4 terms)", () => {
    const ray = { alphaM: 0.1, betaK: 0.02, betaKinit: 0.01, betaKcomm: 0.005 };
    const mk = () => {
      const { m } = buildSdof();
      const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
      p.nodalLoad(m.node(2), { fx: 1 });
      m.rayleigh(ray);
      return m;
    };
    const dt = 0.1;
    const step = (model: Model) => {
      const r = model
        .analysis("transient", {
          dt,
          integrator: new GeneralizedAlpha({ rhoInf: 0.8 }),
          algorithm: newton(),
        })
        .run(1);
      return {
        u: Array.from(model.node(2).disp()),
        v: Array.from(model.node(2).vel()),
        a: Array.from(model.node(2).accel()),
        r: Array.from(model.reactions()),
        it: Array.from(r.iterations),
      };
    };
    const cont = mk();
    for (let i = 0; i < 3; i++) step(cont);
    const want = [] as ReturnType<typeof step>[];
    for (let i = 0; i < 3; i++) want.push(step(cont));

    const m = mk();
    for (let i = 0; i < 3; i++) step(m);
    const json = m.toJSON();
    const rj = Model.fromJSON(json);
    expect(rj.toJSON()).toBe(json);
    const rb = Model.loadBinary(m.saveBinary());
    expect(rb.toJSON()).toBe(json);
    let maxD = 0;
    for (let k = 0; k < 3; k++) {
      for (const r of [rj, rb]) {
        const s = step(r);
        const d = Math.max(
          maxDiff(s.u, want[k].u),
          maxDiff(s.v, want[k].v),
          maxDiff(s.a, want[k].a),
          maxDiff(s.r, want[k].r),
        );
        expect(d, `snapshot step ${k + 4}`).toBeLessThanOrEqual(1e-12);
        expect(s.it).toEqual(want[k].it);
        maxD = Math.max(maxD, d);
      }
    }
    expect(maxD).toBeLessThanOrEqual(1e-12);
  });

  it("run(0) and transient error semantics", () => {
    const { m } = buildSdof();
    const a0 = m
      .analysis("transient", {
        dt: 0.05,
        integrator: new GeneralizedAlpha({ rhoInf: 0.8 }),
        algorithm: newton(),
      });
    const r = a0.run(0);
    expect(r.steps).toBe(0);
    expect(a0.time).toBe(0);
    expectFeaError(
      () =>
        m.analysis("transient", {
          dt: 0,
          integrator: new GeneralizedAlpha(),
        }),
      "badArgs",
    );
    expectFeaError(
      () =>
        m.analysis("transient", {
          dt: NaN,
          integrator: new GeneralizedAlpha(),
        }),
      "nonFinite",
    );
    // M7-04 算法 + transient → unimplemented
    expectFeaError(
      () =>
        m.analysis("transient", {
          dt: 0.05,
          integrator: new GeneralizedAlpha(),
          algorithm: new Broyden() as any,
        }),
      "unimplemented",
    );
    // 裸对象冲突仍按构造规则拒绝
    expectFeaError(
      () =>
        m.analysis("transient", {
          dt: 0.05,
          integrator: { kind: "GeneralizedAlpha", rhoInf: 0.8, alphaM: 0, alphaF: 0.3 } as any,
        }),
      "badArgs",
    );
});
});

describe("M7-05 · ExplicitDifference (central difference, explicit)", () => {
  it("rejects consistent mass, zero mass and betaK damping (run(0) and run(1))", () => {
    // 一致质量（Truss consistent=true → 非对角项）
    const mc = buildSdof(1, { elemRho: 0.1, consistent: true });
    const ac0 = mc.m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference() });
    const e0 = expectFeaError(() => ac0.run(0), "badArgs");
    expect(String(e0.message)).toContain("diagonal");
    const ac1 = mc.m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference() });
    expectFeaError(() => ac1.run(1), "badArgs");
    expect(ac1.time).toBe(0);

    // 零质量（自由 dof 无质量）
    const mz = buildSdof(0);
    expectFeaError(
      () => mz.m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference() }).run(0),
      "badArgs",
    );
    expectFeaError(
      () => mz.m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference() }).run(1),
      "badArgs",
    );

    // betaK / betaKinit / betaKcomm 任一非 0 → mass-proportional damping only
    for (const ray of [
      { alphaM: 0.1, betaK: 0.01 },
      { alphaM: 0.1, betaKinit: 0.01 },
      { alphaM: 0.1, betaKcomm: 0.01 },
    ]) {
      const { m } = buildSdof();
      m.rayleigh(ray);
      const a0 = m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference() });
      const e = expectFeaError(() => a0.run(0), "badArgs");
      expect(String(e.message)).toContain("mass-proportional damping only");
      const a1 = m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference() });
      expectFeaError(() => a1.run(1), "badArgs");
      expect(a1.time).toBe(0);
    }

    // 合法：节点集中质量 + 单元集中质量（对角累加）
    const ml = buildSdof(1, { elemRho: 0.1, consistent: false });
    const al = ml.m.analysis("transient", {
      dt: 0.01,
      integrator: new ExplicitDifference(),
      algorithm: new Linear(),
    });
    expect(al.run(0).steps).toBe(0);
    ml.m.node(2); // no-op
    const m1 = withInitial(ml.m, 2, { u: 1 });
    const a1 = m1.analysis("transient", { dt: 0.01, integrator: new ExplicitDifference() });
    a1.run(1);
    const u1 = m1.node(2).disp()[0];
    expect(u1).toBeCloseTo(1 - 0.5 * 0.01 * 0.01 * 100 / 1.05, 12);
  });

  it("free vibration: exact discrete dispersion, O(dt²) analytic error, supercritical dt diverges", () => {
    const dt = 0.05;
    const theta = 2 * Math.asin((W * dt) / 2);
    const m = withInitial(buildSdof().m, 2, { u: 1 });
    const a = m.analysis("transient", {
      dt,
      integrator: new ExplicitDifference(),
      algorithm: new Linear(),
    });
    let maxErr = 0;
    let maxErrV = 0;
    for (let n = 1; n <= 200; n++) {
      const r = a.run(1);
      expect(r.iterations).toEqual([1]);
      expect(r.norms).toEqual([0]);
      const u = m.node(2).disp()[0];
      const v = m.node(2).vel()[0];
      maxErr = Math.max(maxErr, Math.abs(u - Math.cos(n * theta)));
      maxErrV = Math.max(maxErrV, Math.abs(v - (-(Math.sin(theta) / dt) * Math.sin(n * theta))));
      expect(Math.abs(m.reactions()[2])).toBeLessThan(1e-9);
    }
    expect(maxErr).toBeLessThan(1e-10);
    expect(maxErrV).toBeLessThan(1e-9);

    // 连续解析 cos(ωt) 误差 O(dt²)：dt 减半 ~4×
    let prev = 0;
    for (const dt2 of [0.02, 0.01, 0.005]) {
      const mm = withInitial(buildSdof().m, 2, { u: 1 });
      const aa = mm.analysis("transient", { dt: dt2, integrator: new ExplicitDifference() });
      const n = Math.round(1 / dt2);
      for (let k = 0; k < n; k++) aa.run(1);
      const err = Math.abs(mm.node(2).disp()[0] - Math.cos(W));
      if (prev > 0) expect(prev / err).toBeGreaterThan(3.5);
      prev = err;
    }

    // 超临界 dt=0.3（ωdt=3>2）：8 步后爆炸
    const md = withInitial(buildSdof().m, 2, { u: 1 });
    const ad = md.analysis("transient", { dt: 0.3, integrator: new ExplicitDifference() });
    let maxU = 0;
    for (let k = 0; k < 8; k++) {
      ad.run(1);
      maxU = Math.max(maxU, Math.abs(md.node(2).disp()[0]));
    }
    expect(maxU).toBeGreaterThan(1e5);

    // 长跑溢出 → nonFinite，并回滚保持有限状态
    const mo = withInitial(buildSdof().m, 2, { u: 1 });
    const ao = mo.analysis("transient", { dt: 0.3, integrator: new ExplicitDifference() });
    const e = expectFeaError(() => ao.run(400), "nonFinite");
    expect(String(e.message)).toMatch(/conditionally stable|non-finite/);
    expect(ao.time).toBeGreaterThan(0);
    expect(ao.time).toBeLessThan(120);
    expect(Number.isFinite(mo.node(2).disp()[0])).toBe(true);
    expect(() => mo.toJSON()).not.toThrow();
  });

  it("load timing P(t_n): ramp u1=0, step-load analytic; alphaM damping analytic; 3-DOF vs Newmark", () => {
    // P(t)=t（LinearSeries）→ 首步用 P_0=0 → u1=0 精确
    const { m } = buildSdof();
    const p = m.plainPattern(new LinearSeries({ factor: 1 }));
    p.nodalLoad(m.node(2), { fx: 1 });
    const a = m.analysis("transient", { dt: 0.005, integrator: new ExplicitDifference(), algorithm: newton() });
    a.run(1);
    expect(a.time).toBeCloseTo(0.005, 12);
    expect(m.node(2).disp()[0]).toBe(0);
    for (let k = 0; k < 199; k++) a.run(1);
    const uEx = 1 / 100 - Math.sin(W) / (100 * W);
    expect(Math.abs(m.node(2).disp()[0] - uEx)).toBeLessThan(5e-4);

    // 恒载阶跃解析
    const s = buildSdof();
    const ps = s.m.plainPattern(new ConstantSeries({ factor: 1 }));
    ps.nodalLoad(s.n2, { fx: 1 });
    const as = s.m.analysis("transient", { dt: 0.005, integrator: new ExplicitDifference(), algorithm: newton() });
    let maxErr = 0;
    for (let k = 1; k <= 200; k++) {
      as.run(1);
      maxErr = Math.max(
        maxErr,
        Math.abs(s.n2.disp()[0] - (1 - Math.cos(W * k * 0.005)) / 100),
      );
    }
    expect(maxErr).toBeLessThan(2e-4);

    // αM=0.5 质量比例阻尼 vs 解析衰减
    const alphaM = 0.5;
    const zeta = alphaM / (2 * W);
    const wd = W * Math.sqrt(1 - zeta * zeta);
    const md = withInitial(buildSdof().m, 2, { u: 1 });
    md.rayleigh({ alphaM });
    const ad = md.analysis("transient", { dt: 0.002, integrator: new ExplicitDifference(), algorithm: newton() });
    let maxErrD = 0;
    for (let k = 1; k <= 250; k++) {
      ad.run(1);
      const t = k * 0.002;
      const uEx = Math.exp(-zeta * W * t) * (Math.cos(wd * t) + ((zeta * W) / wd) * Math.sin(wd * t));
      maxErrD = Math.max(maxErrD, Math.abs(md.node(2).disp()[0] - uEx));
    }
    expect(maxErrD).toBeLessThan(2e-4);
    expect(Math.abs(md.node(2).disp()[0])).toBeLessThan(0.91);

    // 3-DOF 链与 Newmark（一致 a0=[0,0,1]）小 dt 对照
    const me = buildChain3();
    const mn = buildChain3();
    // 设置节点 4 初始加速度 a0=1（Newmark 一致初始加速度）
    const j = JSON.parse(mn.m.toJSON());
    const n4 = j.nodes.find((x: any) => x.tag === 4);
    n4.accel[0] = 1;
    n4.accelCommit[0] = 1;
    const mnAdj = Model.fromJSON(JSON.stringify(j));
    const ae = me.m.analysis("transient", { dt: 0.002, integrator: new ExplicitDifference(), algorithm: newton() });
    const an = mnAdj.analysis("transient", { dt: 0.002, integrator: new Newmark(), algorithm: newton(1e-12) });
    let maxD = 0;
    for (let k = 0; k < 50; k++) {
      ae.run(1);
      an.run(1);
      for (const tag of [2, 3, 4]) {
        maxD = Math.max(
          maxD,
          Math.abs(me.m.node(tag).disp()[0] - mnAdj.node(tag).disp()[0]),
        );
      }
    }
    expect(maxD).toBeLessThan(1e-6);
  });

  it("algorithms accepted/ignored, M7-04 rejected, run(0), JSON + binary snapshot ≤1e-12", () => {
    const runWith = (alg: any) => {
      const { m } = buildSdof();
      const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
      p.nodalLoad(m.node(2), { fx: 1 });
      m.rayleigh({ alphaM: 0.1 });
      const a = m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference(), algorithm: alg });
      const its: number[][] = [];
      for (let i = 0; i < 6; i++) its.push(Array.from(a.run(1).iterations));
      return {
        u: Array.from(m.node(2).disp()),
        v: Array.from(m.node(2).vel()),
        its,
      };
    };
    const rL = runWith(new Linear());
    const rN = runWith(new NewtonRaphson({ tol: 1e-12, maxIter: 1 }));
    const rM = runWith(new ModifiedNewton({ tol: 1e-12, maxIter: 1 }));
    expect(rL.u).toEqual(rN.u);
    expect(rL.v).toEqual(rN.v);
    expect(rL.u).toEqual(rM.u);
    expect(rL.its.every((x) => x.length === 1 && x[0] === 1)).toBe(true);
    expectFeaError(() => runWith(new Broyden()), "unimplemented");

    const mk = () => {
      const { m } = buildSdof();
      const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
      p.nodalLoad(m.node(2), { fx: 1 });
      m.rayleigh({ alphaM: 0.1 });
      return m;
    };
    const dt = 0.1;
    const step = (model: Model) => {
      const r = model
        .analysis("transient", { dt, integrator: new ExplicitDifference(), algorithm: newton() })
        .run(1);
      return {
        u: Array.from(model.node(2).disp()),
        v: Array.from(model.node(2).vel()),
        a: Array.from(model.node(2).accel()),
        r: Array.from(model.reactions()),
        it: Array.from(r.iterations),
      };
    };
    const cont = mk();
    for (let i = 0; i < 3; i++) step(cont);
    const want = [] as ReturnType<typeof step>[];
    for (let i = 0; i < 3; i++) want.push(step(cont));
    const m = mk();
    for (let i = 0; i < 3; i++) step(m);
    const json = m.toJSON();
    const rj = Model.fromJSON(json);
    expect(rj.toJSON()).toBe(json);
    const rb = Model.loadBinary(m.saveBinary());
    expect(rb.toJSON()).toBe(json);
    let maxD = 0;
    for (let k = 0; k < 3; k++) {
      for (const r of [rj, rb]) {
        const s = step(r);
        const d = Math.max(
          maxDiff(s.u, want[k].u),
          maxDiff(s.v, want[k].v),
          maxDiff(s.a, want[k].a),
          maxDiff(s.r, want[k].r),
        );
        expect(d, `explicit snapshot step ${k + 4}`).toBeLessThanOrEqual(1e-12);
        expect(s.it).toEqual(want[k].it);
        maxD = Math.max(maxD, d);
      }
    }
    expect(maxD).toBeLessThanOrEqual(1e-12);

    // run(0) 合法
    const r0 = mk()
      .analysis("transient", { dt: 0.1, integrator: new ExplicitDifference() })
      .run(0);
    expect(r0.steps).toBe(0);
  });
});

/** 独立标量 GA 线性 SDOF 单步参考（加权方程 + Newmark 运动学，不调用内部装配）。 */
function gaRefStep(
  ga: any,
  u: number,
  v: number,
  a: number,
  dt: number,
  m: number,
  c: number,
  k: number,
  pn: number,
  pn1: number,
): [number, number, number] {
  const { alphaM: am, alphaF: af, gamma, beta } = ga;
  const a0 = 1 / (beta * dt * dt);
  const a1 = gamma / (beta * dt);
  const a2 = 1 / (beta * dt);
  const a3 = 1 / (2 * beta) - 1;
  const cv = 1 - gamma / beta;
  const ca = dt * (1 - gamma / (2 * beta));
  const wm = 1 - am;
  const wf = 1 - af;
  const coeff = wm * a0 * m + c * wf * a1 + k * wf;
  const constPart =
    wm * (-a0 * u - a2 * v - a3 * a) * m + am * a + c * (wf * (-a1 * u + cv * v + ca * a) + af * v) + k * af * u;
  const un = (wf * pn1 + af * pn - constPart) / coeff;
  const an = a0 * (un - u) - a2 * v - a3 * a;
  const vn = a1 * (un - u) + cv * v + ca * a;
  return [un, vn, an];
}

function buildRotatedBeam(theta: number, consistent: boolean) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, Math.cos(theta), Math.sin(theta));
  n1.fix("all");
  n2.mass({ ux: 0.5, uy: 0.5, rz: 0.01 });
  m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 0.1, E: 100, I: 0.01, rho: 0.1, consistent }));
  return { m, n1, n2 };
}

function buildZeroMassRotBeam() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.mass({ ux: 0.5, uy: 0.5 }); // rz 质量 0
  m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 0.1, E: 100, I: 0.01 }));
  const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
  p.nodalLoad(n2, { fx: 1, fy: 0.2 });
  return { m, n2 };
}

function buildDiaphragmModel() {
  const m = new Model({ ndm: 3, ndf: 6 });
  const nodes = [
    m.addNode(1, 0, 0, 0),
    m.addNode(2, 1, 0, 0),
    m.addNode(3, 1, 1, 0),
    m.addNode(4, 0, 1, 0),
  ];
  const section = new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.1 });
  m.addElement(new ShellMITC4({ nodes, section }));
  m.rigidDiaphragm({ direction: 3, master: nodes[1], nodes: [nodes[2]] });
  return { m, nodes };
}

describe("M7-05 · transient integrator review contracts", () => {
  it("analysis(transient) requires registered integrator instances; bare objects and unknown keys are badArgs", () => {
    const { m } = buildSdof();
    // 合法实例：5 种积分器 run(0) 均通过
    for (const integrator of [
      new Newmark(),
      new HHT(),
      new TRBDF2(),
      new GeneralizedAlpha({ rhoInf: 0.8 }),
      new ExplicitDifference(),
    ]) {
      const r = m.analysis("transient", { dt: 0.05, integrator: integrator as any }).run(0);
      expect(r.steps).toBe(0);
    }
    // 裸 {kind} 对象 → badArgs（含 instance 提示），未知键也被拒（不静默忽略）
    const bareObjects: any[] = [
      { kind: "GeneralizedAlpha", rhoInf: 0.8 },
      { kind: "GeneralizedAlpha", rhoInf: 0.8, foo: 123 },
      { kind: "GeneralizedAlpha", alphaM: 0, alphaF: 1 / 3 },
      { kind: "GeneralizedAlpha", rhoInf: 0.8, alphaM: 0, alphaF: 0.3 },
      { kind: "ExplicitDifference" },
      { kind: "ExplicitDifference", alphaM: 0.1 },
      { kind: "ExplicitDifference", foo: 1 },
      { kind: "Newmark" },
      { kind: "HHT", alpha: 0.9 },
      { kind: "TRBDF2" },
    ];
    for (const integ of bareObjects) {
      const e = expectFeaError(
        () => m.analysis("transient", { dt: 0.05, integrator: integ }).run(0),
        "badArgs",
      );
      expect(String(e.message), JSON.stringify(integ)).toContain("instance");
    }
    // 构造器未知键仍 badArgs / 白名单保持
    expectFeaError(() => new GeneralizedAlpha({ foo: 1 } as any), "badArgs");
    expectFeaError(() => new ExplicitDifference({ foo: 1 } as any), "badArgs");
  });

  it("ExplicitDifference: rotated lumped mass rounding tolerated; consistent mass still rejected", () => {
    for (const theta of [0, Math.PI / 4, 0.3, 1.2]) {
      const { m } = buildRotatedBeam(theta, false);
      const a0 = m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference(), algorithm: new Linear() });
      expect(a0.run(0).steps).toBe(0);
      const a1 = m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference(), algorithm: new Linear() });
      expect(a1.run(1).steps).toBe(1);
      expect(Array.from(m.node(2).disp()).every((x) => Number.isFinite(x))).toBe(true);
    }
    for (const theta of [0, 0.3, 1.2]) {
      const { m } = buildRotatedBeam(theta, true);
      const e = expectFeaError(
        () =>
          m
            .analysis("transient", { dt: 0.05, integrator: new ExplicitDifference(), algorithm: new Linear() })
            .run(0),
        "badArgs",
      );
      expect(String(e.message)).toContain("diagonal");
      expect(String(e.message)).toContain("lumped");
    }
  });

  it("GeneralizedAlpha: zero-mass rotational dof beam first step succeeds and stays finite", () => {
    const { m, n2 } = buildZeroMassRotBeam();
    const a = m.analysis("transient", {
      dt: 0.01,
      integrator: new GeneralizedAlpha({ rhoInf: 0.8 }),
      algorithm: newton(),
    });
    const r = a.run(1);
    expect(r.ok).toBe(true);
    const u = Array.from(n2.disp());
    expect(u.every((x) => Number.isFinite(x))).toBe(true);
    expect(Array.from(n2.vel()).every((x) => Number.isFinite(x))).toBe(true);
    expect(Array.from(n2.accel()).every((x) => Number.isFinite(x))).toBe(true);
    expect(Math.abs(u[0]) + Math.abs(u[1])).toBeGreaterThan(1e-10);
    for (let k = 0; k < 9; k++) {
      const rk = a.run(1);
      expect(rk.ok).toBe(true);
      expect(Array.from(n2.disp()).every((x) => Number.isFinite(x))).toBe(true);
    }
  });

  it("rigidDiaphragm makes run(0) unimplemented consistently for Newmark / GeneralizedAlpha / ExplicitDifference", () => {
    for (const integrator of [
      new Newmark(),
      new GeneralizedAlpha({ rhoInf: 0.8 }),
      new ExplicitDifference(),
    ]) {
      const { m } = buildDiaphragmModel();
      const e = expectFeaError(
        () =>
          m
            .analysis("transient", { dt: 0.1, integrator: integrator as any, algorithm: new Linear() })
            .run(0),
        "unimplemented",
      );
      expect(String(e.message)).toContain("rigidDiaphragm");
    }
  });

  it("GA weighted Path/Trig loads, rhoInf=0.5 decay, run(1) loop vs run(n), dt change and time=0 reopen", () => {
    const dt = 0.05;
    const ga = new GeneralizedAlpha({ rhoInf: 0.8 });
    // Path 折点/端点加权外载 vs 独立标量递推
    {
      const { m } = buildSdof();
      const p = m.plainPattern(new Path({ dt: 0.05, values: [0, 1, 2, 1, 0], factor: 1, useLast: false }));
      p.nodalLoad(m.node(2), { fx: 1 });
      const a = m.analysis("transient", { dt, integrator: ga, algorithm: new Linear() });
      const vals = [0, 1, 2, 1, 0];
      const pathAt = (t: number) => {
        const last = 4 * 0.05;
        if (t >= last) return 0;
        const x = t / 0.05;
        const i = Math.min(Math.floor(x), vals.length - 2);
        return vals[i] + (vals[i + 1] - vals[i]) * (x - i);
      };
      let [ur, vr, ar] = [0, 0, 0];
      let maxD = 0;
      for (let k = 0; k < 6; k++) {
        const tOld = a.time;
        const tNew = tOld + dt;
        a.run(1);
        const [un, vn, an] = gaRefStep(ga, ur, vr, ar, dt, 1, 0, 100, pathAt(tOld), pathAt(tNew));
        maxD = Math.max(
          maxD,
          Math.abs(m.node(2).disp()[0] - un),
          Math.abs(m.node(2).vel()[0] - vn),
          Math.abs(m.node(2).accel()[0] - an),
        );
        [ur, vr, ar] = [un, vn, an];
      }
      expect(maxD).toBeLessThan(1e-10);
    }
    // Trig 边界/外部加权外载
    {
      const { m } = buildSdof();
      const p = m.plainPattern(new Trig({ tStart: 0, tEnd: 0.2, period: 0.2, factor: 1 }));
      p.nodalLoad(m.node(2), { fx: 1 });
      const a = m.analysis("transient", { dt, integrator: ga, algorithm: new Linear() });
      const trigAt = (t: number) => (t < 0 || t > 0.2 ? 0 : Math.sin((2 * Math.PI * t) / 0.2));
      let [ur, vr, ar] = [0, 0, 0];
      let maxD = 0;
      for (let k = 0; k < 6; k++) {
        const tOld = a.time;
        const tNew = tOld + dt;
        a.run(1);
        const [un, vn, an] = gaRefStep(ga, ur, vr, ar, dt, 1, 0, 100, trigAt(tOld), trigAt(tNew));
        maxD = Math.max(
          maxD,
          Math.abs(m.node(2).disp()[0] - un),
          Math.abs(m.node(2).vel()[0] - vn),
          Math.abs(m.node(2).accel()[0] - an),
        );
        [ur, vr, ar] = [un, vn, an];
      }
      expect(maxD).toBeLessThan(1e-10);
    }
    // rhoInf=0.5 Ω=2 时域耗散 ≈ 0.93888652（谱半径 0.9371323065）
    {
      const m = withInitial(buildSdof().m, 2, { u: 1 });
      const a = m.analysis("transient", { dt: 0.2, integrator: new GeneralizedAlpha({ rhoInf: 0.5 }), algorithm: newton() });
      const hist = [1];
      for (let k = 0; k < 120; k++) {
        a.run(1);
        hist.push(m.node(2).disp()[0]);
      }
      const amps: number[] = [];
      for (let w = 0; w < 6; w++) {
        let mx = 0;
        for (let i = w * 20; i <= (w + 1) * 20; i++) mx = Math.max(mx, Math.abs(hist[i]));
        amps.push(mx);
      }
      let ratio = 0;
      for (let w = 1; w < 5; w++) ratio += Math.pow(amps[w + 1] / amps[w], 1 / 20);
      ratio /= 4;
      expect(Math.abs(ratio - 0.9371323065)).toBeLessThan(0.005);
      expect(amps[5]).toBeLessThan(0.01);
    }
    // run(1) 循环 vs run(n)：GA Rayleigh 4 项 + 恒载
    {
      const mk = () => {
        const { m } = buildSdof();
        const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
        p.nodalLoad(m.node(2), { fx: 1 });
        m.rayleigh({ alphaM: 0.2, betaK: 0.01, betaKinit: 0.02, betaKcomm: 0.005 });
        return m;
      };
      const ma = mk();
      const mb = mk();
      const aa = ma.analysis("transient", { dt, integrator: new GeneralizedAlpha({ rhoInf: 0.8 }), algorithm: newton() });
      aa.run(6);
      for (let k = 0; k < 6; k++) {
        mb.analysis("transient", { dt, integrator: new GeneralizedAlpha({ rhoInf: 0.8 }), algorithm: newton() }).run(1);
      }
      expect(Math.abs(ma.node(2).disp()[0] - mb.node(2).disp()[0])).toBeLessThanOrEqual(1e-12);
      expect(Math.abs(ma.node(2).vel()[0] - mb.node(2).vel()[0])).toBeLessThanOrEqual(1e-12);
      expect(Math.abs(ma.node(2).accel()[0] - mb.node(2).accel()[0])).toBeLessThanOrEqual(1e-12);
    }
    // dt 变化 + time=0 重开（GA）
    {
      const { m } = buildSdof();
      const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
      p.nodalLoad(m.node(2), { fx: 1 });
      const a = m.analysis("transient", { dt: 0.02, integrator: ga, algorithm: newton() });
      a.run(2);
      const a2 = m.analysis("transient", { dt: 0.01, integrator: ga, algorithm: newton() });
      a2.run(2);
      expect(a2.time).toBeCloseTo(0.06, 12);
      m.setTime(0);
      const a3 = m.analysis("transient", { dt: 0.02, integrator: ga, algorithm: newton() });
      const r = a3.run(1);
      expect(r.ok).toBe(true);
      expect(a3.time).toBeCloseTo(0.02, 12);
      expect(Number.isFinite(m.node(2).disp()[0])).toBe(true);
    }
  });
});
