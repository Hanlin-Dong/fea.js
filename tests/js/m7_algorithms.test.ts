// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-04 · 四种静力收敛算法（NewtonLineSearch / Broyden / BFGS / KrylovNewton）JS API 测试。
// 与 NewtonRaphson 对照（Concrete01 软化 / Steel01 杆 / BoucWen 大应变 / DisplacementControl /
// ArcLength / MinUnbalDispNorm）；构造器默认值与参数校验、错误码与旧裸对象行为兼容。
import { describe, expect, it } from "vitest";
import {
  Model,
  Truss,
  Concrete01,
  Steel01,
  BoucWen,
  LoadControl,
  DisplacementControl,
  ArcLength,
  MinUnbalDispNorm,
  NewtonRaphson,
  NewtonLineSearch,
  Broyden,
  BFGS,
  KrylovNewton,
  Linear,
} from "fea.js";

const FPC = -4, EPSC0 = -0.002, FPCU = -0.5, EPSCU = -0.02;

function concrete() {
  return new Concrete01({ fpc: FPC, epsc0: EPSC0, fpcu: FPCU, epsU: EPSCU });
}
const newton = (tol = 1e-10, maxIter = 50) => new NewtonRaphson({ tol, maxIter });
const newAlgs = () => [
  ["NewtonLineSearch", new NewtonLineSearch()],
  ["Broyden", new Broyden()],
  ["BFGS", new BFGS()],
  ["KrylovNewton", new KrylovNewton()],
] as const;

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

/** 1-DOF Concrete01 受压软化桁架（L=10, A=2；参考 fx=-1 → P=-t；峰值 t=8 @ u=-0.02）。 */
function buildConcrete1Dof() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  n1.fix("all");
  n2.fix("uy");
  const el = m.addElement(new Truss({ i: n1, j: n2, A: 2, material: concrete() }));
  m.plainPattern().nodalLoad(n2, { fx: -1 });
  return { m, n1, n2, el };
}

/** 2-DOF Concrete01 桁架链（L=10；A1=2, A2=1；P=(-t, -0.5t)；极限点 t=16/3）。 */
function buildConcreteChain() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  const n3 = m.addNode(3, 20, 0);
  n1.fix("all");
  n2.fix("uy");
  n3.fix("uy");
  m.addElement(new Truss({ i: n1, j: n2, A: 2, material: concrete() }));
  m.addElement(new Truss({ i: n2, j: n3, A: 1, material: concrete() }));
  const p = m.plainPattern();
  p.nodalLoad(n2, { fx: -1 });
  p.nodalLoad(n3, { fx: -0.5 });
  return { m, n1, n2, n3 };
}

/** 1-DOF Steel01 杆（L=10, A=1, E=1000, Fy=10, b=0.05；参考 fx=5）。 */
function buildSteel1Dof() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  n1.fix("all");
  n2.fix("uy");
  const el = m.addElement(
    new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 10, E: 1000, b: 0.05 }) }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 5 });
  return { m, n1, n2, el };
}

/** 1-DOF BoucWen 大应变杆（L=1, A=1, α=0, ko=1000, n=10, γ=β=0.5, Ao=1；参考 fx=970）。 */
function buildBoucWen1Dof(load = 970) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  const el = m.addElement(
    new Truss({
      i: n1,
      j: n2,
      A: 1,
      material: new BoucWen({
        alpha: 0,
        ko: 1000,
        n: 10,
        gamma: 0.5,
        beta: 0.5,
        Ao: 1,
        deltaA: 0,
        deltaNu: 0,
        deltaEta: 0,
      }),
    }),
  );
  m.plainPattern().nodalLoad(n2, { fx: load });
  return { m, n1, n2, el };
}

describe("M7-04 · 静力收敛算法类（NewtonLineSearch / Broyden / BFGS / KrylovNewton）", () => {
  it("constructor defaults, getters, unknown-key compatibility and validation", () => {
    const nl = new NewtonLineSearch();
    expect(nl.kind).toBe("NewtonLineSearch");
    expect(nl.tol).toBe(1e-10);
    expect(nl.maxIter).toBe(30);
    expect(nl.eta).toBe(0.5);
    expect(nl.minAlpha).toBe(1e-4);

    const nl2 = new NewtonLineSearch({ tol: 1e-9, maxIter: 40, eta: 0.25, minAlpha: 1e-3 });
    expect([nl2.tol, nl2.maxIter, nl2.eta, nl2.minAlpha]).toEqual([1e-9, 40, 0.25, 1e-3]);
    // 与既有 parse_algo_opts 一致：未知键被忽略（不报错）
    const nl3 = new NewtonLineSearch({ tolerance: 1 } as any);
    expect([nl3.tol, nl3.maxIter, nl3.eta, nl3.minAlpha]).toEqual([1e-10, 30, 0.5, 1e-4]);

    const br = new Broyden();
    expect(br.kind).toBe("Broyden");
    expect([br.tol, br.maxIter]).toEqual([1e-10, 30]);
    expect(new Broyden({ tol: 1e-8, maxIter: 51, extra: true } as any).maxIter).toBe(51);

    const bf = new BFGS();
    expect(bf.kind).toBe("BFGS");
    expect([bf.tol, bf.maxIter]).toEqual([1e-10, 30]);
    expect(new BFGS({ tol: 1e-7, maxIter: 12 }).tol).toBe(1e-7);

    const kr = new KrylovNewton();
    expect(kr.kind).toBe("KrylovNewton");
    expect([kr.tol, kr.maxIter, kr.maxDim]).toEqual([1e-10, 30, 4]);
    const kr2 = new KrylovNewton({ maxDim: 8 });
    expect(kr2.maxDim).toBe(8);
    expect(new KrylovNewton({ maxDim: 1 }).maxDim).toBe(1);

    // 参数校验
    expectFeaError(() => new NewtonLineSearch({ tol: 0 }), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ tol: -1 }), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ tol: NaN }), "nonFinite");
    expectFeaError(() => new NewtonLineSearch({ tol: Infinity }), "nonFinite");
    expectFeaError(() => new NewtonLineSearch({ maxIter: 0 }), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ maxIter: 1.5 }), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ maxIter: Infinity }), "nonFinite");
    expectFeaError(() => new NewtonLineSearch({ eta: 0 }), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ eta: 1 }), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ eta: -0.1 }), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ eta: NaN }), "nonFinite");
    expectFeaError(() => new NewtonLineSearch({ minAlpha: 0 }), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ minAlpha: 1 }), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ minAlpha: Infinity }), "nonFinite");
    expectFeaError(() => new Broyden({ tol: 0 }), "badArgs");
    expectFeaError(() => new Broyden({ tol: NaN }), "nonFinite");
    expectFeaError(() => new Broyden({ maxIter: 0 }), "badArgs");
    expectFeaError(() => new BFGS({ tol: -1 }), "badArgs");
    expectFeaError(() => new BFGS({ tol: Infinity }), "nonFinite");
    expectFeaError(() => new BFGS({ maxIter: 0 }), "badArgs");
    expectFeaError(() => new KrylovNewton({ maxDim: 0 }), "badArgs");
    expectFeaError(() => new KrylovNewton({ maxDim: 9 }), "badArgs");
    expectFeaError(() => new KrylovNewton({ maxDim: 1.5 }), "badArgs");
    expectFeaError(() => new KrylovNewton({ maxDim: NaN }), "nonFinite");
    expectFeaError(() => new KrylovNewton({ tol: 0 }), "badArgs");
    expectFeaError(() => new KrylovNewton({ maxIter: 0 }), "badArgs");
  });

  it("LoadControl Concrete01 softening: all four algorithms match NewtonRaphson (≤1e-8)", () => {
    const steps = 8;
    const step = 0.5;
    const ref = buildConcrete1Dof();
    const refAn = ref.m.analysis("static", {
      integrator: new LoadControl({ stepSize: step }),
      algorithm: newton(),
    });
    const refIts: number[] = [];
    const refUs: number[] = [];
    for (let k = 0; k < steps; k++) {
      const r = refAn.run(1);
      refIts.push(r.iterations[0]);
      refUs.push(ref.n2.disp()[0]);
    }
    const refR = ref.m.reactions();
    const refN = ref.el.axialForce();
    expect(refIts).toEqual([4, 4, 4, 4, 4, 4, 4, 4]);

    for (const [name, alg] of newAlgs()) {
      const { m, n2, el } = buildConcrete1Dof();
      const an = m.analysis("static", {
        integrator: new LoadControl({ stepSize: step }),
        algorithm: alg,
      });
      const its: number[] = [];
      let maxDu = 0;
      for (let k = 0; k < steps; k++) {
        const r = an.run(1);
        expect(r.steps, `${name} step ${k + 1}`).toBe(1);
        expect(r.norms[0], `${name} step ${k + 1} norm`).toBeLessThan(1e-10);
        its.push(r.iterations[0]);
        const u = n2.disp()[0];
        maxDu = Math.max(maxDu, Math.abs(u - refUs[k]));
        expect(Math.abs(u - refUs[k]), `${name} step ${k + 1} u`).toBeLessThan(1e-8);
      }
      expect(maxDu).toBeLessThan(1e-8);
      expect(Math.abs(el.axialForce() - refN)).toBeLessThan(1e-8);
      const r = m.reactions();
      for (let i = 0; i < r.length; i++) expect(Math.abs(r[i] - refR[i])).toBeLessThan(1e-8);
      expect(Math.abs(an.time - 4.0)).toBeLessThan(1e-12);
      // 迭代数：NLS/Krylov 与 Newton 相同；Broyden/BFGS 软化段 +1
      if (name === "NewtonLineSearch" || name === "KrylovNewton") expect(its).toEqual(refIts);
      if (name === "Broyden" || name === "BFGS") expect(its).toEqual([4, 4, 4, 5, 5, 5, 5, 5]);
      expect(an.iterations().length).toBe(steps);
      expect(an.testNorms().length).toBe(steps);
    }
  });

  it("Steel01 bar: LoadControl all algorithms match NewtonRaphson; DisplacementControl accepts all", () => {
    const ref = buildSteel1Dof();
    const refAn = ref.m.analysis("static", {
      integrator: new LoadControl({ stepSize: 1.0 }),
      algorithm: newton(),
    });
    const refIts: number[] = [];
    for (let k = 0; k < 5; k++) refIts.push(refAn.run(1).iterations[0]);
    expect(refIts).toEqual([2, 2, 3, 2, 2]);
    expect(Math.abs(ref.n2.disp()[0] - 3.1)).toBeLessThan(1e-9);

    for (const [name, alg] of newAlgs()) {
      const { m, n2, el } = buildSteel1Dof();
      const an = m.analysis("static", {
        integrator: new LoadControl({ stepSize: 1.0 }),
        algorithm: alg,
      });
      const its: number[] = [];
      for (let k = 0; k < 5; k++) its.push(an.run(1).iterations[0]);
      expect(its, name).toEqual(refIts);
      expect(Math.abs(n2.disp()[0] - ref.n2.disp()[0])).toBeLessThan(1e-8);
      expect(Math.abs(el.axialForce() - ref.el.axialForce())).toBeLessThan(1e-8);

      // DisplacementControl 4 步 step=0.2 → u=0.8，t 与 Newton 一致
      const dcRef = buildSteel1Dof();
      const dcRefAn = dcRef.m.analysis("static", {
        integrator: new DisplacementControl({ node: dcRef.n2, dof: "ux", step: 0.2 }),
        algorithm: newton(),
      });
      let refT = 0;
      for (let k = 0; k < 4; k++) refT = dcRefAn.run(1).time;
      const dc = buildSteel1Dof();
      const dcAn = dc.m.analysis("static", {
        integrator: new DisplacementControl({ node: dc.n2, dof: "ux", step: 0.2 }),
        algorithm: alg,
      });
      let t = 0;
      for (let k = 0; k < 4; k++) t = dcAn.run(1).time;
      expect(Math.abs(dc.n2.disp()[0] - 0.8)).toBeLessThan(1e-12);
      expect(Math.abs(t - refT), `${name} DC t`).toBeLessThan(1e-8);
    }
  });

  it("BoucWen large strain: all match Newton; KrylovNewton uses 9 < 10 iterations and succeeds at maxIter=9", () => {
    const load = 970;
    const ref = buildBoucWen1Dof(load);
    const refAn = ref.m.analysis("static", { algorithm: newton(1e-10, 80) });
    const refR = refAn.run(1);
    expect(refR.iterations).toEqual([10]);
    const refU = ref.n2.disp()[0];
    const refN = ref.el.axialForce();
    expect(Math.abs(refN - load)).toBeLessThan(1e-8);

    for (const [name, alg] of newAlgs()) {
      const { m, n2, el } = buildBoucWen1Dof(load);
      const an = m.analysis("static", {
        integrator: new LoadControl({ stepSize: 1.0 }),
        algorithm: alg,
      });
      const r = an.run(1);
      expect(r.norms[0], name).toBeLessThan(1e-10);
      expect(Math.abs(n2.disp()[0] - refU), name).toBeLessThan(1e-8);
      expect(Math.abs(el.axialForce() - refN), name).toBeLessThan(1e-8);
      if (name === "KrylovNewton") expect(r.iterations).toEqual([9]);
      if (name === "NewtonLineSearch") expect(r.iterations).toEqual([10]);
      if (name === "Broyden" || name === "BFGS") expect(r.iterations).toEqual([13]);
    }

    // maxIter=9：Krylov 成功、Newton 失败（convergence，状态回滚）
    {
      const { m, n2 } = buildBoucWen1Dof(load);
      const an = m.analysis("static", { algorithm: new KrylovNewton({ tol: 1e-10, maxIter: 9 }) });
      expect(an.run(1).iterations).toEqual([9]);
      expect(Math.abs(n2.disp()[0] - refU)).toBeLessThan(1e-8);
    }
    {
      const { m, n2 } = buildBoucWen1Dof(load);
      const an = m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 9 }) });
      const err = expectFeaError(() => an.run(1), "convergence");
      expect(err.message).toContain("NormDispIncr");
      expect(an.time).toBe(0);
      expect(n2.disp()[0]).toBe(0);
    }
  });

  it("DisplacementControl 2-DOF Concrete01 chain: all four match NewtonRaphson (≤1e-8)", () => {
    const steps = 8;
    const ref = buildConcreteChain();
    const refAn = ref.m.analysis("static", {
      integrator: new DisplacementControl({ node: ref.n3, dof: "ux", step: -0.003 }),
      algorithm: newton(),
    });
    const refIts: number[] = [];
    for (let k = 0; k < steps; k++) {
      const r = refAn.run(1);
      expect(r.norms[0]).toBeLessThan(1e-10);
      refIts.push(r.iterations[0]);
    }
    expect(refIts).toEqual([3, 3, 3, 3, 3, 3, 3, 3]);
    const refU2 = ref.n2.disp()[0];
    const refU3 = ref.n3.disp()[0];
    const refT = refAn.time;
    const refR = ref.m.reactions();

    for (const [name, alg] of newAlgs()) {
      const { m, n2, n3 } = buildConcreteChain();
      const an = m.analysis("static", {
        integrator: new DisplacementControl({ node: n3, dof: "ux", step: -0.003 }),
        algorithm: alg,
      });
      const its: number[] = [];
      for (let k = 0; k < steps; k++) {
        const r = an.run(1);
        expect(r.norms[0], `${name} step ${k + 1}`).toBeLessThan(1e-10);
        its.push(r.iterations[0]);
      }
      expect(Math.abs(n2.disp()[0] - refU2), `${name} u2`).toBeLessThan(1e-8);
      expect(Math.abs(n3.disp()[0] - refU3), `${name} u3`).toBeLessThan(1e-8);
      expect(Math.abs(an.time - refT), `${name} t`).toBeLessThan(1e-8);
      const r = m.reactions();
      for (let i = 0; i < r.length; i++) expect(Math.abs(r[i] - refR[i])).toBeLessThan(1e-8);
      if (name === "NewtonLineSearch" || name === "KrylovNewton") expect(its).toEqual(refIts);
      if (name === "Broyden") expect(its).toEqual([4, 4, 4, 4, 4, 4, 5, 5]);
      if (name === "BFGS") expect(its).toEqual([9, 9, 9, 9, 10, 10, 10, 11]);
    }
  });

  it("ArcLength + new algorithm and MinUnbalDispNorm + new algorithm match NewtonRaphson", () => {
    // ArcLength：Concrete01 软化 15 步（Δs=0.003）越过峰值
    const step = 0.003;
    const ref = buildConcrete1Dof();
    const refAn = ref.m.analysis("static", {
      integrator: new ArcLength({ step }),
      algorithm: newton(),
    });
    const refT: number[] = [];
    const refU: number[] = [];
    for (let k = 0; k < 15; k++) {
      const r = refAn.run(1);
      expect(r.norms[0]).toBeLessThan(1e-10);
      refT.push(r.time);
      refU.push(ref.n2.disp()[0]);
    }
    for (const [name, alg] of newAlgs()) {
      const { m, n2 } = buildConcrete1Dof();
      const an = m.analysis("static", { integrator: new ArcLength({ step }), algorithm: alg });
      let prevU = 0;
      for (let k = 0; k < 15; k++) {
        const r = an.run(1);
        expect(r.norms[0], `${name} Arc step ${k + 1}`).toBeLessThan(1e-10);
        expect(Math.abs(r.time - refT[k]), `${name} Arc t step ${k + 1}`).toBeLessThan(1e-8);
        const u = n2.disp()[0];
        expect(Math.abs(u - refU[k]), `${name} Arc u step ${k + 1}`).toBeLessThan(1e-8);
        expect(Math.abs(Math.abs(u - prevU) - step), `${name} Arc constraint`).toBeLessThan(1e-9);
        expect(r.iterations).toEqual([1]);
        prevU = u;
      }
      expect(Math.abs(an.time - 7.027777777777778)).toBeLessThan(1e-8);
    }
    // MinUnbalDispNorm：首步 dlambda1=0.5，所有新算法与 Newton 同解
    const muRef = buildConcrete1Dof();
    const muRefAn = muRef.m.analysis("static", {
      integrator: new MinUnbalDispNorm({ dlambda1: 0.5, Jd: 5, minLambda: 1e-8, maxLambda: 1.0 }),
      algorithm: newton(),
    });
    const r0 = muRefAn.run(1);
    for (const [name, alg] of newAlgs()) {
      const { m, n2 } = buildConcrete1Dof();
      const an = m.analysis("static", {
        integrator: new MinUnbalDispNorm({ dlambda1: 0.5, Jd: 5, minLambda: 1e-8, maxLambda: 1.0 }),
        algorithm: alg,
      });
      const r = an.run(1);
      expect(r.norms[0], name).toBeLessThan(1e-10);
      expect(Math.abs(r.time - r0.time), `${name} MinUnbal t`).toBeLessThan(1e-8);
      expect(Math.abs(n2.disp()[0] - muRef.n2.disp()[0]), `${name} MinUnbal u`).toBeLessThan(1e-8);
    }
  });

  it("error paths: plain objects keep unimplemented; transient rejects new algorithms; run(0) is no-op", () => {
    const { m } = buildConcrete1Dof();
    for (const kind of ["NewtonLineSearch", "Broyden", "BFGS", "KrylovNewton"]) {
      expectFeaError(() => m.analysis("static", { algorithm: { kind } as any }), "unimplemented");
    }
    expectFeaError(() => m.analysis("static", { algorithm: { kind: "Bogus" } as any }), "badArgs");
    // ArcLength / MinUnbalDispNorm 显式 Linear 仍 → badArgs；新算法可接受
    expectFeaError(
      () =>
        m.analysis("static", {
          integrator: new ArcLength({ step: 0.003 }),
          algorithm: new Linear(),
        }),
      "badArgs",
    );
    expectFeaError(
      () =>
        m.analysis("static", {
          integrator: new MinUnbalDispNorm({ dlambda1: 0.1 }),
          algorithm: new Linear(),
        }),
      "badArgs",
    );
    // transient + 新算法 → unimplemented（M7-04 仅静力）
    for (const alg of [new NewtonLineSearch(), new Broyden(), new BFGS(), new KrylovNewton()]) {
      expectFeaError(
        () => m.analysis("transient", { dt: 0.1, algorithm: alg as any }),
        "unimplemented",
      );
    }
    // valid run(0) no-op（不改变 time/位移）
    {
      const { m: m0, n2 } = buildConcrete1Dof();
      const an = m0.analysis("static", {
        integrator: new LoadControl({ stepSize: 0.5 }),
        algorithm: new KrylovNewton(),
      });
      const r = an.run(0);
      expect(r.steps).toBe(0);
      expect(an.time).toBe(0);
      expect(n2.disp()[0]).toBe(0);
      expect(an.iterations()).toEqual([]);
    }
    // transient 默认 algorithm 仍 Linear（现有行为不变）
    {
      const m3 = new Model({ ndm: 2, ndf: 2 });
      const n1 = m3.addNode(1, 0, 0);
      const n2 = m3.addNode(2, 10, 0);
      n1.fix("all");
      n2.fix("uy");
      m3.addElement(new Truss({ i: n1, j: n2, A: 2, material: concrete() }));
      const an = m3.analysis("transient", { dt: 0.1 });
      expect(an.run(1).ok).toBe(true);
    }
  });
});
