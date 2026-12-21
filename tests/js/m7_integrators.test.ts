// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-01 · 静力积分器 ArcLength（柱面弧长）与 MinUnbalDispNorm（自适应荷载步）。
// 解析对照：Concrete01 单轴包络的平衡路径（不依赖 OpenSees oracle）。
import { describe, expect, it } from "vitest";
import {
  Model,
  Truss,
  Concrete01,
  Elastic,
  ArcLength,
  MinUnbalDispNorm,
  DisplacementControl,
  LoadControl,
  NewtonRaphson,
  ModifiedNewton,
  Linear,
  ConstantSeries,
  Path,
  Trig,
} from "fea.js";

const FPC = -4, EPSC0 = -0.002, FPCU = -0.5, EPSCU = -0.02;

/** Concrete01 单调受压包络 σ(ε)。 */
function concreteSigma(eps: number): number {
  if (eps > EPSC0) {
    const eta = eps / EPSC0;
    return FPC * (2 * eta - eta * eta);
  } else if (eps > EPSCU) {
    const tan = (FPC - FPCU) / (EPSC0 - EPSCU);
    return FPC + tan * (eps - EPSC0);
  }
  return FPCU;
}

function concrete() {
  return new Concrete01({ fpc: FPC, epsc0: EPSC0, fpcu: FPCU, epsU: EPSCU });
}

const newton = (tol = 1e-10, maxIter = 30) => new NewtonRaphson({ tol, maxIter });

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

/** 1-DOF 受压软化桁架（L=10, A=2；参考荷载 fx=-1 → P = -t；峰值 t=8 @ u=-0.02）。 */
function buildSoftening1Dof() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  n1.fix("all");
  n2.fix("uy");
  const el = m.addElement(new Truss({ i: n1, j: n2, A: 2, material: concrete() }));
  const p = m.plainPattern();
  p.nodalLoad(n2, { fx: -1 });
  return { m, n1, n2, el };
}

const tAnalytic1Dof = (u: number) => -2 * concreteSigma(u / 10);

/** 2-DOF Concrete01 桁架链（L=10；A1=2, A2=1；P = (-t, -0.5t)；极限点 t=16/3 @ u2=-0.02）。 */
function buildConcreteChain() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  const n3 = m.addNode(3, 20, 0);
  n1.fix("all");
  n2.fix("uy");
  n3.fix("uy");
  const el1 = m.addElement(new Truss({ i: n1, j: n2, A: 2, material: concrete() }));
  const el2 = m.addElement(new Truss({ i: n2, j: n3, A: 1, material: concrete() }));
  const p = m.plainPattern();
  p.nodalLoad(n2, { fx: -1 });
  p.nodalLoad(n3, { fx: -0.5 });
  return { m, n1, n2, n3, el1, el2 };
}

/** 2-DOF 链上升段解析位移（t ≤ 16/3）。 */
function chainAnalyticU(t: number): [number, number] {
  const eta1 = 1 - Math.sqrt(1 - 0.1875 * t);
  const eta2 = 1 - Math.sqrt(1 - 0.125 * t);
  const u2 = -0.02 * eta1;
  return [u2, u2 - 0.02 * eta2];
}

function buildElastic1Dof() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  const p = m.plainPattern();
  p.nodalLoad(n2, { fx: 1 });
  return { m, n2 };
}

/** 1-DOF 弹性桁架（L=10, A=2, E=1000 → K = EA/L = 200；参考荷载 fx=-1 → P = -factor(t)）。 */
function buildElasticWithSeries(series: any) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  n1.fix("all");
  n2.fix("uy");
  const el = m.addElement(new Truss({ i: n1, j: n2, A: 2, material: new Elastic({ E: 1000 }) }));
  const p = m.plainPattern(series);
  p.nodalLoad(n2, { fx: -1 });
  return { m, n2, el };
}

describe("M7-01 · ArcLength (cylindrical arc-length, displacement norm)", () => {
  it("Concrete01 softening 1-DOF truss: crosses peak and matches analytic t(u)", () => {
    const step = 0.003;
    const { m, n1, n2, el } = buildSoftening1Dof();
    const a = m.analysis("static", {
      integrator: new ArcLength({ step }),
      algorithm: newton(),
    });
    expect(a.time).toBe(0);
    const ts: number[] = [];
    let prevU = 0;
    for (let k = 1; k <= 15; k++) {
      const res = a.run(1);
      const u = n2.disp()[0];
      expect(Math.abs(u - -step * k)).toBeLessThan(1e-11);
      // 约束：‖Δu‖ = Δs（1-DOF）
      expect(Math.abs(Math.abs(u - prevU) - step)).toBeLessThan(1e-12);
      // 解析平衡路径 t(u)
      expect(Math.abs(res.time - tAnalytic1Dof(-step * k)), `step ${k} t=${res.time}`).toBeLessThan(1e-9);
      // 残差 P − f_int
      const N = el.axialForce();
      expect(Math.abs(-res.time - N)).toBeLessThan(1e-9);
      expect(res.norms[0]).toBeLessThan(1e-10);
      expect(res.iterations[0]).toBeGreaterThanOrEqual(1);
      // 反力：支座 = t，自由 dof ≈ 0
      const r = m.reactions();
      expect(Math.abs(r[0] - res.time)).toBeLessThan(1e-9);
      expect(Math.abs(r[2])).toBeLessThan(1e-9);
      expect(a.time).toBe(res.time);
      ts.push(res.time);
      prevU = u;
    }
    // 峰值：t 先升后降；步 7 采样 7.961111，理论峰值 8 @ u=-0.02
    let maxIdx = 0;
    for (let i = 1; i < ts.length; i++) if (ts[i] > ts[maxIdx]) maxIdx = i;
    expect(maxIdx).toBe(6);
    expect(ts[6]).toBeGreaterThan(ts[5]);
    expect(ts[6]).toBeGreaterThan(ts[7]);
    expect(ts[6]).toBeCloseTo(7.961111111111111, 6);
    expect(ts[14]).toBeCloseTo(7.027777777777778, 6);
    expect(ts[14]).toBeLessThan(ts[6] - 0.9);
    // 诊断历史累积
    expect(a.iterations().length).toBe(15);
    expect(a.testNorms().length).toBe(15);
    expect(Math.abs(n1.disp()[0])).toBe(0);
  });

  it("matches DisplacementControl at the same u (|Δt| ≤ 1e-9)", () => {
    const step = 0.003;
    const A = buildSoftening1Dof();
    const D = buildSoftening1Dof();
    const aA = A.m.analysis("static", { integrator: new ArcLength({ step }), algorithm: newton() });
    const aD = D.m.analysis("static", {
      integrator: new DisplacementControl({ node: D.n2, dof: "ux", step: -step }),
      algorithm: newton(),
    });
    let maxDt = 0;
    for (let k = 0; k < 15; k++) {
      const ra = aA.run(1);
      const rd = aD.run(1);
      expect(Math.abs(A.n2.disp()[0] - D.n2.disp()[0])).toBeLessThan(1e-12);
      maxDt = Math.max(maxDt, Math.abs(ra.time - rd.time));
      expect(Math.abs(ra.time - rd.time), `step ${k + 1}`).toBeLessThanOrEqual(1e-9);
    }
    expect(maxDt).toBeLessThanOrEqual(1e-9);
  });

  it("2-DOF Concrete01 chain: ArcLength crosses limit point (t rises then falls)", () => {
    const step = 0.005;
    const { m, n2, n3, el1, el2 } = buildConcreteChain();
    const a = m.analysis("static", {
      integrator: new ArcLength({ step }),
      algorithm: newton(1e-9, 50),
    });
    const ts: number[] = [];
    let p2 = 0, p3 = 0;
    let maxRes = 0, maxCon = 0;
    for (let k = 1; k <= 12; k++) {
      const res = a.run(1);
      const u2 = n2.disp()[0], u3 = n3.disp()[0];
      const d = Math.hypot(u2 - p2, u3 - p3);
      maxCon = Math.max(maxCon, Math.abs(d - step));
      expect(Math.abs(d - step), `step ${k}: ‖Δu‖=${d}`).toBeLessThan(1e-10);
      const N1 = el1.axialForce();
      const N2 = el2.axialForce();
      const r2 = -res.time - (N1 - N2);
      const r3 = -0.5 * res.time - N2;
      maxRes = Math.max(maxRes, Math.abs(r2), Math.abs(r3));
      expect(Math.abs(r2), `step ${k} r2`).toBeLessThan(1e-8);
      expect(Math.abs(r3), `step ${k} r3`).toBeLessThan(1e-8);
      expect(res.norms[0]).toBeLessThan(1e-9);
      ts.push(res.time);
      p2 = u2;
      p3 = u3;
    }
    // 理论极限点 t = 16/3 ≈ 5.3333；步 7 采样 5.33055，之后单调下降
    const maxIdx = ts.indexOf(Math.max(...ts));
    expect(maxIdx).toBe(6);
    expect(ts[6]).toBeCloseTo(5.3305518, 5);
    expect(ts[6]).toBeLessThanOrEqual(16 / 3);
    for (let k = 7; k < ts.length; k++) {
      expect(ts[k], `post-peak step ${k + 1}`).toBeLessThan(ts[k - 1]);
    }
    expect(ts[11]).toBeCloseTo(4.8645657, 5);
    expect(maxRes).toBeLessThan(1e-8);
    expect(maxCon).toBeLessThan(1e-10);
  });

  it("failure (maxIter=1) rolls back state and resumes to the same path", () => {
    const step = 0.005;
    const alg = newton(1e-9, 50);
    const integ = new ArcLength({ step });
    // 连续 12 步参考
    const ref = buildConcreteChain();
    const aRef = ref.m.analysis("static", { integrator: integ, algorithm: alg });
    const refs: Array<{ t: number; u2: number; u3: number }> = [];
    for (let k = 0; k < 12; k++) {
      const r = aRef.run(1);
      refs.push({ t: r.time, u2: ref.n2.disp()[0], u3: ref.n3.disp()[0] });
    }
    // 先 6 步，再 maxIter=1 失败 → 回滚 → 续跑
    const cur = buildConcreteChain();
    const aOk = cur.m.analysis("static", { integrator: integ, algorithm: alg });
    for (let k = 0; k < 6; k++) {
      const r = aOk.run(1);
      expect(Math.abs(r.time - refs[k].t)).toBeLessThan(1e-12);
    }
    const tBefore = aOk.time;
    const u2Before = cur.n2.disp()[0];
    const u3Before = cur.n3.disp()[0];
    const n1Before = cur.el1.axialForce();
    const n2Before = cur.el2.axialForce();
    const jsonBefore = cur.m.toJSON();
    const aBad = cur.m.analysis("static", { integrator: integ, algorithm: newton(1e-9, 1) });
    expectFeaError(() => aBad.run(1), "convergence");
    expect(aBad.time).toBe(tBefore);
    expect(cur.n2.disp()[0]).toBe(u2Before);
    expect(cur.n3.disp()[0]).toBe(u3Before);
    expect(Math.abs(cur.el1.axialForce() - n1Before)).toBeLessThan(1e-15);
    expect(Math.abs(cur.el2.axialForce() - n2Before)).toBeLessThan(1e-15);
    expect(cur.m.toJSON(), "rollback toJSON bitwise").toBe(jsonBefore);
    // 换回 maxIter=50 续跑剩余 6 步
    const aResume = cur.m.analysis("static", { integrator: integ, algorithm: alg });
    for (let k = 6; k < 12; k++) {
      const r = aResume.run(1);
      expect(Math.abs(r.time - refs[k].t), `resume step ${k + 1}`).toBeLessThan(1e-9);
      expect(Math.abs(cur.n2.disp()[0] - refs[k].u2)).toBeLessThan(1e-9);
      expect(Math.abs(cur.n3.disp()[0] - refs[k].u3)).toBeLessThan(1e-9);
    }
  });

  it("ModifiedNewton matches Newton on the softening path", () => {
    const step = 0.003;
    const N = buildSoftening1Dof();
    const M = buildSoftening1Dof();
    const aN = N.m.analysis("static", { integrator: new ArcLength({ step }), algorithm: newton() });
    const aM = M.m.analysis("static", {
      integrator: new ArcLength({ step }),
      algorithm: new ModifiedNewton({ tol: 1e-10, maxIter: 30 }),
    });
    for (let k = 0; k < 15; k++) {
      const rn = aN.run(1);
      const rm = aM.run(1);
      expect(Math.abs(rn.time - rm.time), `step ${k + 1}`).toBeLessThan(1e-9);
      expect(Math.abs(N.n2.disp()[0] - M.n2.disp()[0])).toBeLessThan(1e-11);
    }
  });

  it("constructor / analysis / run(0) / combinations validation", () => {
    expect(new ArcLength({ step: 0.01 }).step).toBe(0.01);
    expect(new ArcLength({ step: 0.01 }).kind).toBe("ArcLength");
    expectFeaError(() => new ArcLength({ step: 0 }), "badArgs");
    expectFeaError(() => new ArcLength({ step: -0.01 }), "badArgs");
    expectFeaError(() => new ArcLength({ step: NaN }), "nonFinite");
    expectFeaError(() => new ArcLength({ step: Infinity }), "nonFinite");
    expectFeaError(() => new ArcLength({} as any), "badArgs");
    expectFeaError(() => new ArcLength(undefined as any), "badArgs");
    expectFeaError(() => new ArcLength({ step: 0.01, extra: 1 } as any), "badArgs");
    expectFeaError(() => new ArcLength({ step: "0.01" } as any), "badArgs");

    // Linear 算法 → badArgs（analysis 构造期即拒绝；Rust run_* 亦拒绝）
    {
      const { m, n2 } = buildSoftening1Dof();
      const err = expectFeaError(
        () => m.analysis("static", { integrator: new ArcLength({ step: 0.003 }), algorithm: new Linear() }),
        "badArgs",
      );
      expect(err.message).toContain("ArcLength");
      expect(n2.disp()[0]).toBe(0);
    }
    // 未显式给 algorithm → 默认 NewtonRaphson（不再默认 Linear）
    {
      const { m, n2 } = buildSoftening1Dof();
      const a = m.analysis("static", { integrator: new ArcLength({ step: 0.003 }) });
      const r = a.run(1);
      expect(Math.abs(r.time - tAnalytic1Dof(-0.003))).toBeLessThan(1e-9);
      expect(Math.abs(n2.disp()[0] + 0.003)).toBeLessThan(1e-11);
    }
    // Constant 系列（dP/dt = 0）→ badArgs
    {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 10, 0);
      n1.fix("all");
      n2.fix("uy");
      m.addElement(new Truss({ i: n1, j: n2, A: 2, material: concrete() }));
      m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: -1 });
      const a = m.analysis("static", { integrator: new ArcLength({ step: 0.003 }), algorithm: newton() });
      const err = expectFeaError(() => a.run(1), "badArgs");
      expect(err.message).toContain("dP/dt");
    }
    // 无荷载 → badArgs
    {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 10, 0);
      n1.fix("all");
      n2.fix("uy");
      m.addElement(new Truss({ i: n1, j: n2, A: 2, material: concrete() }));
      const a = m.analysis("static", { integrator: new ArcLength({ step: 0.003 }), algorithm: newton() });
      expectFeaError(() => a.run(1), "badArgs");
    }
    // run(0) 无变化
    {
      const { m, n2 } = buildSoftening1Dof();
      const a = m.analysis("static", { integrator: new ArcLength({ step: 0.003 }), algorithm: newton() });
      const r = a.run(0);
      expect(r.steps).toBe(0);
      expect(a.time).toBe(0);
      expect(n2.disp()[0]).toBe(0);
    }
    // run(0) 仍校验组合：rigidDiaphragm + ArcLength → unimplemented
    {
      const md = new Model({ ndm: 3, ndf: 6 });
      const n1 = md.addNode(1, 0, 0, 0);
      const n2 = md.addNode(2, 1, 0, 0);
      const n3 = md.addNode(3, 0, 0, 1);
      n1.fix("all");
      md.rigidDiaphragm({ direction: 2, master: n2, nodes: [n3] });
      md.plainPattern().nodalLoad(n3, { fx: 1 });
      const a = md.analysis("static", { integrator: new ArcLength({ step: 0.01 }), algorithm: newton() });
      const err = expectFeaError(() => a.run(0), "unimplemented");
      expect(err.message).toContain("rigidDiaphragm");
    }
  });

  it("nonzero initial load: Path([1,2]), Path([0.001,0.002]) and offset Trig converge with constraint", () => {
    const integ = new ArcLength({ step: 0.01 });
    // Path([1,2]) dt=1 useLast=true：P(0)=-1，K=200 → Δt=1、u=-0.01、P(1)=-2 = f_int
    {
      const { m, n2, el } = buildElasticWithSeries(new Path({ dt: 1, values: [1, 2], useLast: true }));
      const a = m.analysis("static", { integrator: integ, algorithm: newton() });
      const r = a.run(1);
      expect(Math.abs(r.time - 1)).toBeLessThan(1e-12);
      const u = n2.disp()[0];
      expect(Math.abs(u + 0.01)).toBeLessThan(1e-12);
      expect(Math.abs(Math.abs(u) - 0.01)).toBeLessThan(1e-12);
      expect(Math.abs(-2 - el.axialForce())).toBeLessThan(1e-12);
      expect(r.norms[0]).toBeLessThan(1e-12);
    }
    // Path([0.001,0.002]) step=1e-5
    {
      const { m, n2, el } = buildElasticWithSeries(new Path({ dt: 1, values: [0.001, 0.002], useLast: true }));
      const a = m.analysis("static", { integrator: new ArcLength({ step: 1e-5 }), algorithm: newton() });
      const r = a.run(1);
      expect(Math.abs(r.time - 1)).toBeLessThan(1e-9);
      const u = n2.disp()[0];
      expect(Math.abs(u + 1e-5)).toBeLessThan(1e-14);
      expect(Math.abs(Math.abs(u) - 1e-5)).toBeLessThan(1e-14);
      expect(Math.abs(-0.002 - el.axialForce())).toBeLessThan(1e-12);
      expect(r.norms[0]).toBeLessThan(1e-12);
    }
    // 非零偏移 Trig：zeroShift=1、factor=4、shift=0.25 → factor(0)≈1.833；步 1/2 平衡 factor=2/4
    {
      const phi = 0.25 - (1 / (2 * Math.PI)) * Math.asin(1 / 4);
      const factorAt = (t: number) => 1 + 4 * Math.sin(2 * Math.PI * t + phi);
      const { m, n2, el } = buildElasticWithSeries(
        new Trig({ tStart: 0, tEnd: 10, period: 1, factor: 4, shift: 0.25, zeroShift: 1 }),
      );
      const a = m.analysis("static", { integrator: integ, algorithm: newton() });
      let prevU = 0;
      let maxRes = 0;
      let maxCon = 0;
      const ts: number[] = [];
      for (let k = 1; k <= 2; k++) {
        const r = a.run(1);
        const u = n2.disp()[0];
        const con = Math.abs(Math.abs(u - prevU) - 0.01);
        maxCon = Math.max(maxCon, con);
        expect(con, `Trig step ${k} constraint`).toBeLessThan(1e-12);
        const res = Math.abs(-factorAt(r.time) - el.axialForce());
        maxRes = Math.max(maxRes, res);
        expect(res, `Trig step ${k} residual`).toBeLessThan(1e-9);
        expect(r.norms[0]).toBeLessThan(1e-9);
        ts.push(r.time);
        prevU = u;
      }
      expect(Math.abs(ts[0] - 0.006827)).toBeLessThan(1e-2);
      expect(maxRes).toBeLessThan(1e-9);
      expect(maxCon).toBeLessThan(1e-12);
    }
  });

  it("Path([0,1,2,1]) first two segments work; frozen segment reports badArgs", () => {
    const { m, n2 } = buildElasticWithSeries(
      new Path({ dt: 1, values: [0, 1, 2, 1], useLast: false }),
    );
    const a = m.analysis("static", { integrator: new ArcLength({ step: 0.005 }), algorithm: newton() });
    let prevU = 0;
    for (let k = 1; k <= 2; k++) {
      const r = a.run(1);
      const u = n2.disp()[0];
      expect(Math.abs(r.time - k)).toBeLessThan(1e-12);
      expect(Math.abs(Math.abs(u - prevU) - 0.005)).toBeLessThan(1e-12);
      expect(Math.abs(-r.time - (u * 200))).toBeLessThan(1e-9); // P=-t, f_int = K·u
      prevU = u;
    }
    m.setTime(3); // t >= t_last（useLast=false）→ factor=0、dP/dt=0 冻结段
    const err = expectFeaError(() => a.run(1), "badArgs");
    expect(err.message).toContain("dP/dt");
  });

  it("post-peak toJSON/saveBinary snapshot restores ArcLength direction (cut 6/8/10 bitwise ≤1e-12)", () => {
    const step = 0.003;
    const integ = new ArcLength({ step });
    const alg = newton();
    const ref = buildSoftening1Dof();
    const aRef = ref.m.analysis("static", { integrator: integ, algorithm: alg });
    const refs: Array<{ t: number; u: number }> = [];
    for (let k = 0; k < 12; k++) {
      const r = aRef.run(1);
      refs.push({ t: r.time, u: ref.n2.disp()[0] });
    }
    let maxDt = 0;
    let maxDu = 0;
    for (const cut of [6, 8, 10]) {
      // JSON
      const cur = buildSoftening1Dof();
      const a = cur.m.analysis("static", { integrator: integ, algorithm: alg });
      for (let k = 0; k < cut; k++) a.run(1);
      const json = cur.m.toJSON();
      const rj = Model.fromJSON(json);
      expect(rj.toJSON(), `cut=${cut} JSON roundtrip`).toBe(json);
      expect(JSON.parse(json).arcLengthPrevDu.length).toBe(1);
      const sj = rj.analysis("static", { integrator: integ, algorithm: alg });
      for (let k = cut; k < 12; k++) {
        const r = sj.run(1);
        const u = rj.node(2).disp()[0];
        maxDt = Math.max(maxDt, Math.abs(r.time - refs[k].t));
        maxDu = Math.max(maxDu, Math.abs(u - refs[k].u));
        expect(Math.abs(r.time - refs[k].t), `cut=${cut} JSON step ${k + 1}`).toBeLessThanOrEqual(1e-12);
        expect(Math.abs(u - refs[k].u), `cut=${cut} JSON step ${k + 1}`).toBeLessThanOrEqual(1e-12);
      }
      // binary
      const cb = buildSoftening1Dof();
      const ab = cb.m.analysis("static", { integrator: integ, algorithm: alg });
      for (let k = 0; k < cut; k++) ab.run(1);
      const rb = Model.loadBinary(cb.m.saveBinary());
      expect(rb.toJSON(), `cut=${cut} binary/JSON`).toBe(json);
      const sb = rb.analysis("static", { integrator: integ, algorithm: alg });
      for (let k = cut; k < 12; k++) {
        const r = sb.run(1);
        const u = rb.node(2).disp()[0];
        maxDt = Math.max(maxDt, Math.abs(r.time - refs[k].t));
        maxDu = Math.max(maxDu, Math.abs(u - refs[k].u));
        expect(Math.abs(r.time - refs[k].t), `cut=${cut} binary step ${k + 1}`).toBeLessThanOrEqual(1e-12);
        expect(Math.abs(u - refs[k].u), `cut=${cut} binary step ${k + 1}`).toBeLessThanOrEqual(1e-12);
      }
    }
    expect(maxDt).toBeLessThanOrEqual(1e-12);
    expect(maxDu).toBeLessThanOrEqual(1e-12);
    // 旧快照缺 arcLengthPrevDu → 按 null 兼容；畸形长度 → badArgs
    const old = buildSoftening1Dof();
    const aOld = old.m.analysis("static", { integrator: integ, algorithm: alg });
    for (let k = 0; k < 8; k++) aOld.run(1);
    const parsed = JSON.parse(old.m.toJSON());
    delete parsed.arcLengthPrevDu;
    const ro = Model.fromJSON(parsed);
    expect(JSON.parse(ro.toJSON()).arcLengthPrevDu).toBeNull();
    parsed.arcLengthPrevDu = [1, 2];
    expectFeaError(() => Model.fromJSON(parsed), "badArgs");
  });
});

describe("M7-01 · MinUnbalDispNorm (adaptive load stepping)", () => {
  it("2-DOF Concrete01 chain: Δλ follows Jd/max(k,1), residual & analytic u(t)", () => {
    const dlambda1 = 0.05, Jd = 5, minLambda = 1e-8, maxLambda = 0.3;
    const integ = new MinUnbalDispNorm({ dlambda1, Jd, minLambda, maxLambda });
    expect(integ.dlambda1).toBe(0.05);
    expect(integ.Jd).toBe(5);
    expect(integ.minLambda).toBe(1e-8);
    expect(integ.maxLambda).toBe(0.3);
    expect(integ.kind).toBe("MinUnbalDispNorm");

    const { m, n2, n3, el1, el2 } = buildConcreteChain();
    const a = m.analysis("static", { integrator: integ, algorithm: newton(1e-9, 30) });
    let tPrev = 0;
    let dlambdaPrev = dlambda1;
    let maxK = 0;
    const deltas: number[] = [];
    const ts: number[] = [];
    for (let k = 1; k <= 15; k++) {
      const res = a.run(1);
      const dt = res.time - tPrev;
      expect(Math.abs(dt - dlambdaPrev), `step ${k}: Δλ ${dt} vs ${dlambdaPrev}`).toBeLessThan(1e-12);
      if (k === 1) expect(Math.abs(dt - dlambda1)).toBeLessThan(1e-12);
      const it = res.iterations[0];
      maxK = Math.max(maxK, it);
      expect(res.norms[0]).toBeLessThan(1e-9);
      // 自适应公式核对（下一步）
      const mag = Math.min(maxLambda, Math.max(minLambda, (Math.abs(dt) * Jd) / Math.max(it, 1)));
      dlambdaPrev = dt >= 0 ? mag : -mag;
      // 残差（实际轴力）
      const N1 = el1.axialForce();
      const N2 = el2.axialForce();
      expect(Math.abs(-res.time - (N1 - N2))).toBeLessThan(1e-8);
      expect(Math.abs(-0.5 * res.time - N2)).toBeLessThan(1e-8);
      // 解析位移
      const [u2a, u3a] = chainAnalyticU(res.time);
      expect(Math.abs(n2.disp()[0] - u2a), `step ${k} u2`).toBeLessThan(1e-8);
      expect(Math.abs(n3.disp()[0] - u3a), `step ${k} u3`).toBeLessThan(1e-8);
      expect(res.time).toBeGreaterThan(tPrev);
      deltas.push(dt);
      ts.push(res.time);
      tPrev = res.time;
    }
    expect(maxK).toBeLessThanOrEqual(10);
    expect(deltas.some((d) => d > dlambda1 + 1e-6)).toBe(true);
    expect(Math.max(...deltas)).toBeLessThanOrEqual(maxLambda + 1e-12);
    expect(ts[ts.length - 1]).toBeCloseTo(3.7930555555555547, 9);
    expect(a.iterations().length).toBe(15);
    expect(a.time).toBe(ts[ts.length - 1]);

    // 批量 run(15) 与逐步 run(1) 结果一致（自适应状态持久化）
    const b = buildConcreteChain();
    const a2 = b.m.analysis("static", { integrator: integ, algorithm: newton(1e-9, 30) });
    const rBatch = a2.run(15);
    expect(rBatch.steps).toBe(15);
    expect(Math.abs(rBatch.time - ts[14])).toBeLessThan(1e-12);
    expect(Math.abs(b.n2.disp()[0] - n2.disp()[0])).toBeLessThan(1e-12);
    expect(Math.abs(b.n3.disp()[0] - n3.disp()[0])).toBeLessThan(1e-12);

    // 与固定小步长 LoadControl 在同一 t 的位移一致（≤1e-8）
    const tFinal = ts[14];
    const L = buildConcreteChain();
    const aL = L.m.analysis("static", {
      integrator: new LoadControl({ stepSize: tFinal / 10 }),
      algorithm: newton(),
    });
    for (let k = 0; k < 10; k++) aL.run(1);
    expect(Math.abs(aL.time - tFinal)).toBeLessThan(1e-10);
    expect(Math.abs(L.n2.disp()[0] - n2.disp()[0])).toBeLessThan(1e-8);
    expect(Math.abs(L.n3.disp()[0] - n3.disp()[0])).toBeLessThan(1e-8);
  });

  it("Newton on linear elastic: min/max clamps and negative sign", () => {
    // k=2 → Δλ_next = Δλ·Jd/2；minLambda=0.02 裁剪：0.1, 0.05, 0.025, 0.02, …
    const A = buildElastic1Dof();
    const a = A.m.analysis("static", {
      integrator: new MinUnbalDispNorm({ dlambda1: 0.1, Jd: 1, minLambda: 0.02, maxLambda: 1 }),
      algorithm: newton(),
    });
    const expect1 = [0.1, 0.05, 0.025, 0.02, 0.02, 0.02, 0.02, 0.02];
    let prev = 0;
    for (const de of expect1) {
      const r = a.run(1);
      expect(r.iterations).toEqual([2]);
      expect(Math.abs(r.time - prev - de)).toBeLessThan(1e-12);
      expect(Math.abs(A.n2.disp()[0] - 0.01 * r.time)).toBeLessThan(1e-12);
      prev = r.time;
    }
    // maxLambda 裁剪 + Jd=5：0.01, 0.025, 0.0625, 0.1, 0.1, 0.1
    const B = buildElastic1Dof();
    const b = B.m.analysis("static", {
      integrator: new MinUnbalDispNorm({ dlambda1: 0.01, Jd: 5, maxLambda: 0.1 }),
      algorithm: newton(),
    });
    const expect2 = [0.01, 0.025, 0.0625, 0.1, 0.1, 0.1];
    prev = 0;
    for (const de of expect2) {
      const r = b.run(1);
      expect(Math.abs(r.time - prev - de)).toBeLessThan(1e-12);
      prev = r.time;
    }
    // 负 dlambda1：符号保持
    const C = buildElastic1Dof();
    const c = C.m.analysis("static", {
      integrator: new MinUnbalDispNorm({ dlambda1: -0.1, Jd: 1, minLambda: 0.02, maxLambda: 1 }),
      algorithm: newton(),
    });
    prev = 0;
    for (const de of [-0.1, -0.05, -0.025, -0.02, -0.02]) {
      const r = c.run(1);
      expect(Math.abs(r.time - prev - de)).toBeLessThan(1e-12);
      expect(Math.abs(C.n2.disp()[0] - 0.01 * r.time)).toBeLessThan(1e-12);
      prev = r.time;
    }
  });

  it("rejects explicit Linear; omitted algorithm defaults to NewtonRaphson on nonlinear model", () => {
    // 显式 Linear → analysis 构造期 badArgs（不再允许非线性静默不平衡）
    {
      const A = buildElastic1Dof();
      const err = expectFeaError(
        () =>
          A.m.analysis("static", {
            integrator: new MinUnbalDispNorm({ dlambda1: 0.05, Jd: 3, maxLambda: 1 }),
            algorithm: new Linear(),
          }),
        "badArgs",
      );
      expect(err.message).toContain("MinUnbalDispNorm");
      expect(A.n2.disp()[0]).toBe(0);
    }
    // 未显式给 algorithm：非线性 Concrete01 默认 NewtonRaphson，5 步残差小
    {
      const { m, n2, el } = buildSoftening1Dof();
      const a = m.analysis("static", {
        integrator: new MinUnbalDispNorm({ dlambda1: 0.5, Jd: 5, minLambda: 1e-8, maxLambda: 1 }),
      });
      const ts: number[] = [];
      let maxRes = 0;
      for (let k = 0; k < 5; k++) {
        const r = a.run(1);
        expect(r.iterations.length).toBe(1);
        expect(r.iterations[0]).toBeGreaterThanOrEqual(2);
        const res = Math.abs(-r.time - el.axialForce());
        maxRes = Math.max(maxRes, res);
        expect(res, `step ${k + 1} residual`).toBeLessThan(1e-8);
        ts.push(r.time);
        expect(Math.abs(n2.disp()[0])).toBeGreaterThan(0);
      }
      expect(ts[0]).toBeCloseTo(0.5, 12);
      expect(a.iterations().length).toBe(5);
      expect(maxRes).toBeLessThan(1e-8);
    }
    // 首步固定为 dlambda1（不 clamp）；min/max 只约束后续步
    {
      const A = buildElastic1Dof();
      const a = A.m.analysis("static", {
        integrator: new MinUnbalDispNorm({ dlambda1: 0.5, Jd: 1, minLambda: 0.01, maxLambda: 0.1 }),
        algorithm: newton(),
      });
      const steps = [0.5, 0.1, 0.05];
      let prev = 0;
      for (const de of steps) {
        const r = a.run(1);
        expect(Math.abs(r.time - prev - de)).toBeLessThan(1e-12);
        prev = r.time;
      }
    }
  });

  it("failure rollback (maxIter=1 / dlambda1 beyond peak) and continue with smaller step", () => {
    // (a) maxIter=1 收敛不足 → Convergence，回滚（含 toJSON 逐位一致）
    const A = buildSoftening1Dof();
    const jsonBefore = A.m.toJSON();
    const aFail = A.m.analysis("static", {
      integrator: new MinUnbalDispNorm({ dlambda1: 5, Jd: 5, maxLambda: 100 }),
      algorithm: newton(1e-10, 1),
    });
    expectFeaError(() => aFail.run(1), "convergence");
    expect(aFail.time).toBe(0);
    expect(A.n2.disp()[0]).toBe(0);
    expect(A.el.axialForce()).toBe(0);
    expect(A.m.toJSON(), "MinUnbal rollback toJSON bitwise").toBe(jsonBefore);
    // (b) 足够迭代 → 单步 t=5 解析解
    const aOk = A.m.analysis("static", {
      integrator: new MinUnbalDispNorm({ dlambda1: 5, Jd: 5, maxLambda: 100 }),
      algorithm: newton(),
    });
    const r = aOk.run(1);
    expect(r.time).toBeCloseTo(5, 12);
    const eta = 1 - Math.sqrt(1 - 5 / 8);
    expect(Math.abs(A.n2.disp()[0] - -0.02 * eta)).toBeLessThan(1e-9);
    expect(Math.abs(A.el.axialForce() + 5)).toBeLessThan(1e-9);

    // (c) dlambda1=8.5 越过峰值（无平衡解）→ 失败回滚；小步长继续
    const B = buildSoftening1Dof();
    const bBig = B.m.analysis("static", {
      integrator: new MinUnbalDispNorm({ dlambda1: 8.5, Jd: 5, maxLambda: 100 }),
      algorithm: newton(),
    });
    let err: any = null;
    try {
      bBig.run(1);
    } catch (e) {
      err = e;
    }
    expect(err?.name).toBe("FeaError");
    expect(["convergence", "singular"]).toContain(err.code);
    expect(bBig.time).toBe(0);
    expect(B.n2.disp()[0]).toBe(0);
    expect(B.el.axialForce()).toBe(0);
    // 换小步长继续
    const bSmall = B.m.analysis("static", {
      integrator: new MinUnbalDispNorm({ dlambda1: 0.5, Jd: 1, maxLambda: 10 }),
      algorithm: newton(),
    });
    const s1 = bSmall.run(1);
    expect(s1.time).toBeCloseTo(0.5, 12);
    const eta05 = 1 - Math.sqrt(1 - 0.5 / 8);
    expect(Math.abs(B.n2.disp()[0] - -0.02 * eta05)).toBeLessThan(1e-9);
    const s2 = bSmall.run(1);
    const k1 = s1.iterations[0];
    const dt2 = s2.time - s1.time;
    expect(Math.abs(dt2 - 0.5 / k1)).toBeLessThan(1e-12);
    expect(s2.iterations[0]).toBeLessThanOrEqual(10);
  });

  it("constructor and parameter validation", () => {
    expectFeaError(() => new MinUnbalDispNorm(undefined as any), "badArgs");
    expectFeaError(() => new MinUnbalDispNorm({} as any), "badArgs");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: 0 }), "badArgs");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: NaN }), "nonFinite");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: Infinity }), "nonFinite");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: 0.1, Jd: 0 }), "badArgs");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: 0.1, Jd: 2.5 }), "badArgs");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: 0.1, Jd: NaN }), "nonFinite");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: 0.1, minLambda: 0 }), "badArgs");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: 0.1, minLambda: 2, maxLambda: 1 }), "badArgs");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: 0.1, maxLambda: NaN }), "nonFinite");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: 0.1, maxLambda: -1 }), "badArgs");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: 0.1, bogus: 1 } as any), "badArgs");
    expectFeaError(() => new MinUnbalDispNorm({ dlambda1: "0.1" } as any), "badArgs");
    // 默认值
    const d = new MinUnbalDispNorm({ dlambda1: 0.1 });
    expect(d.Jd).toBe(5);
    expect(d.minLambda).toBe(1e-8);
    expect(d.maxLambda).toBe(1e6);
  });
});
