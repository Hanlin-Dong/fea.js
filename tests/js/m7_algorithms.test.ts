// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-04 · 四种静力收敛算法（NewtonLineSearch / Broyden / BFGS / KrylovNewton）JS API 测试。
// 与 NewtonRaphson 对照（Concrete01 软化 / Steel01 杆 / BoucWen 大应变 / DisplacementControl /
// MinUnbalDispNorm；ArcLength 仅 NewtonRaphson/ModifiedNewton 的 2-DOF 多步约束回归）；
// 构造器默认值（含 null/undefined）与参数校验、错误码与旧裸对象行为兼容。测试覆盖高刚度绝对步长假收敛尺度与
// 多 DOF 3×2 网格 NLS 反例。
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
  ModifiedNewton,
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
const modified = (tol = 1e-10, maxIter = 60) => new ModifiedNewton({ tol, maxIter });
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

/** 2-DOF Steel01 桁架链（L=10；A1=2, A2=1；Fy=10, E=1000, b=0.05；P=(-1, -0.5)）。 */
function buildSteelChain() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  const n3 = m.addNode(3, 20, 0);
  n1.fix("all");
  n2.fix("uy");
  n3.fix("uy");
  const steel = () => new Steel01({ Fy: 10, E: 1000, b: 0.05 });
  m.addElement(new Truss({ i: n1, j: n2, A: 2, material: steel() }));
  m.addElement(new Truss({ i: n2, j: n3, A: 1, material: steel() }));
  const p = m.plainPattern();
  p.nodalLoad(n2, { fx: -1 });
  p.nodalLoad(n3, { fx: -0.5 });
  return { m, n1, n2, n3 };
}

/** 高刚度 1-DOF Steel01 杆（L=1, A=1, Fy=1, E=1e12, b=0.05；参考 fx=2）。 */
function buildHighStiffnessSteel() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  const el = m.addElement(
    new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 1, E: 1e12, b: 0.05 }) }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 2 });
  return { m, n1, n2, el };
}

/** 3×2 网格 Steel01 桁架（4×3 节点；左侧 x=0 三节点固支；水平/竖向 A=1、斜撑 A=0.7；
 *  右侧每节点 fx=load/3、fy=0.2·load/3；Fy=10, E=1000, b=0.05）。 */
function buildSteelGrid3x2(load = 20) {
  const nx = 3;
  const ny = 2;
  const m = new Model({ ndm: 2, ndf: 2 });
  const ids: any[][] = [];
  for (let y = 0; y <= ny; y++) {
    ids.push([]);
    for (let x = 0; x <= nx; x++) ids[y].push(m.addNode(y * (nx + 1) + x + 1, x, y));
  }
  for (let y = 0; y <= ny; y++) ids[y][0].fix("all");
  const steel = () => new Steel01({ Fy: 10, E: 1000, b: 0.05 });
  const add = (a: [number, number], b: [number, number], A: number) =>
    m.addElement(new Truss({ i: ids[a[1]][a[0]], j: ids[b[1]][b[0]], A, material: steel() }));
  for (let y = 0; y <= ny; y++) for (let x = 0; x < nx; x++) add([x, y], [x + 1, y], 1);
  for (let y = 0; y < ny; y++) for (let x = 0; x <= nx; x++) add([x, y], [x, y + 1], 1);
  for (let y = 0; y < ny; y++) {
    for (let x = 0; x < nx; x++) {
      add([x, y], [x + 1, y + 1], 0.7);
      add([x + 1, y], [x, y + 1], 0.7);
    }
  }
  const p = m.plainPattern();
  for (let y = 0; y <= ny; y++) {
    p.nodalLoad(ids[y][nx], { fx: load / (ny + 1), fy: (0.2 * load) / (ny + 1) });
  }
  return { m, ids };
}

/** 2-DOF 链自由 dof（节点 2 ux / 节点 3 ux）反力残差 ‖R_free‖₂。 */
function steelChainFreeResidual(m: any) {
  const r = m.reactions();
  return Math.hypot(r[2], r[4]);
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

    // m2：null / undefined 视同缺省 → 默认值（与 convert/get_prop 风格一致）
    const nlNull = new NewtonLineSearch({
      tol: null,
      maxIter: null,
      eta: null,
      minAlpha: null,
    } as any);
    expect([nlNull.tol, nlNull.maxIter, nlNull.eta, nlNull.minAlpha]).toEqual([
      1e-10, 30, 0.5, 1e-4,
    ]);
    expect(new NewtonLineSearch({ eta: null } as any).eta).toBe(0.5);
    expect(new NewtonLineSearch({ minAlpha: null } as any).minAlpha).toBe(1e-4);
    expect(new NewtonLineSearch({ tol: null } as any).tol).toBe(1e-10);
    expect(new NewtonLineSearch({ maxIter: null } as any).maxIter).toBe(30);
    const brNull = new Broyden({ tol: null, maxIter: null } as any);
    expect([brNull.tol, brNull.maxIter]).toEqual([1e-10, 30]);
    const bfNull = new BFGS({ tol: null, maxIter: null } as any);
    expect([bfNull.tol, bfNull.maxIter]).toEqual([1e-10, 30]);
    const krNull = new KrylovNewton({ tol: null, maxIter: null, maxDim: null } as any);
    expect([krNull.tol, krNull.maxIter, krNull.maxDim]).toEqual([1e-10, 30, 4]);
    // 字符串 / 非法数仍按既有规则 badArgs/nonFinite
    expectFeaError(() => new NewtonLineSearch({ tol: "x" } as any), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ maxIter: "5" } as any), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ eta: "x" } as any), "badArgs");
    expectFeaError(() => new NewtonLineSearch({ minAlpha: "x" } as any), "badArgs");
    expectFeaError(() => new Broyden({ tol: "x" } as any), "badArgs");
    expectFeaError(() => new BFGS({ maxIter: "5" } as any), "badArgs");
    expectFeaError(() => new KrylovNewton({ maxDim: "4" } as any), "badArgs");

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

  it("MinUnbalDispNorm + new algorithms match NewtonRaphson", () => {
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

  it("ArcLength supports only NewtonRaphson/ModifiedNewton: rejection + 2-DOF Steel01/Concrete01 constraint and rollback", () => {
    // 四种新算法 + ArcLength → badArgs（analysis 构造期；消息明确）
    const { m: mr } = buildConcrete1Dof();
    for (const [name, alg] of newAlgs()) {
      const err = expectFeaError(
        () =>
          mr.analysis("static", {
            integrator: new ArcLength({ step: 0.003 }),
            algorithm: alg,
          }),
        "badArgs",
        "ArcLength supports only NewtonRaphson/ModifiedNewton",
      );
      expect(err.message, `${name} ArcLength message`).toContain(name);
    }
    expect(mr.toJSON()).toBe(buildConcrete1Dof().m.toJSON());

    // ---- 2-DOF Steel01 链 Δs=0.1：Newton / ModifiedNewton 各 8 步 ----
    const step = 0.1;
    const steps = 8;
    const mRef = buildSteelChain();
    const refAn = mRef.m.analysis("static", {
      integrator: new ArcLength({ step }),
      algorithm: newton(1e-10, 60),
    });
    const refT: number[] = [];
    const refU2: number[] = [];
    const refU3: number[] = [];
    let prev2 = 0;
    let prev3 = 0;
    let maxConN = 0;
    let maxResN = 0;
    for (let k = 0; k < steps; k++) {
      const r = refAn.run(1);
      expect(r.norms[0]).toBeLessThan(1e-10);
      const u2 = mRef.n2.disp()[0];
      const u3 = mRef.n3.disp()[0];
      const con = Math.abs(Math.hypot(u2 - prev2, u3 - prev3) - step);
      maxConN = Math.max(maxConN, con);
      expect(con, `Newton Steel01 step ${k + 1} constraint`).toBeLessThanOrEqual(1e-12);
      const res = steelChainFreeResidual(mRef.m);
      maxResN = Math.max(maxResN, res);
      expect(res).toBeLessThan(1e-8);
      expect(r.iterations).toEqual([1]);
      refT.push(r.time);
      refU2.push(u2);
      refU3.push(u3);
      prev2 = u2;
      prev3 = u3;
    }
    console.log(
      `Steel01 2-DOF ArcLength Δs=0.1 Newton×${steps}: its=[1×${steps}] t_end=${refT[steps - 1].toFixed(12)} max|con|=${maxConN.toExponential(2)} maxRes=${maxResN.toExponential(2)}`,
    );

    const mMod = buildSteelChain();
    const modAn = mMod.m.analysis("static", {
      integrator: new ArcLength({ step }),
      algorithm: modified(1e-10, 80),
    });
    let p2 = 0;
    let p3 = 0;
    let maxConM = 0;
    let maxResM = 0;
    let maxDt = 0;
    let maxDu = 0;
    const modIts: number[] = [];
    for (let k = 0; k < steps; k++) {
      const r = modAn.run(1);
      expect(r.norms[0]).toBeLessThan(1e-10);
      const u2 = mMod.n2.disp()[0];
      const u3 = mMod.n3.disp()[0];
      const con = Math.abs(Math.hypot(u2 - p2, u3 - p3) - step);
      maxConM = Math.max(maxConM, con);
      expect(con, `Modified Steel01 step ${k + 1} constraint`).toBeLessThanOrEqual(1e-12);
      const res = steelChainFreeResidual(mMod.m);
      maxResM = Math.max(maxResM, res);
      expect(res).toBeLessThan(1e-8);
      maxDt = Math.max(maxDt, Math.abs(r.time - refT[k]));
      maxDu = Math.max(maxDu, Math.abs(u2 - refU2[k]), Math.abs(u3 - refU3[k]));
      modIts.push(r.iterations[0]);
      p2 = u2;
      p3 = u3;
    }
    expect(modIts[0]).toBe(1);
    expect(modIts[1]).toBe(18);
    expect(maxDt).toBeLessThan(1e-8);
    expect(maxDu).toBeLessThan(1e-8);
    console.log(
      `Steel01 2-DOF ArcLength Δs=0.1 Modified×${steps}: its=[${modIts.join(",")}] max|Δt|=${maxDt.toExponential(2)} max|Δu|=${maxDu.toExponential(2)} max|con|=${maxConM.toExponential(2)} maxRes=${maxResM.toExponential(2)}`,
    );

    // Steel01 Δs=0.1 回滚：ModifiedNewton 第 2 步 maxIter=1 失败 → 状态逐位不变，续跑成功
    const mRb = buildSteelChain();
    mRb.m
      .analysis("static", { integrator: new ArcLength({ step }), algorithm: modified(1e-10, 80) })
      .run(1);
    const json0 = mRb.m.toJSON();
    const t0 = mRb.n2.disp()[0];
    const u0 = [mRb.n2.disp()[0], mRb.n3.disp()[0]];
    const r0 = mRb.m.reactions();
    expectFeaError(
      () =>
        mRb.m
          .analysis("static", {
            integrator: new ArcLength({ step }),
            algorithm: modified(1e-10, 1),
          })
          .run(1),
      "convergence",
      "NormUnbalance",
    );
    expect(mRb.m.toJSON(), "Steel01 Arc rollback toJSON").toBe(json0);
    expect(mRb.n2.disp()[0]).toBe(t0);
    expect([mRb.n2.disp()[0], mRb.n3.disp()[0]]).toEqual(u0);
    expect(mRb.m.reactions()).toEqual(r0);
    const anRetry = mRb.m.analysis("static", {
      integrator: new ArcLength({ step }),
      algorithm: modified(1e-10, 80),
    });
    const rRetry = anRetry.run(1);
    expect(rRetry.norms[0]).toBeLessThan(1e-10);
    expect(Math.abs(rRetry.time - refT[1])).toBeLessThan(1e-8);
    expect(Math.abs(mRb.n2.disp()[0] - refU2[1])).toBeLessThan(1e-8);
    expect(Math.abs(mRb.n3.disp()[0] - refU3[1])).toBeLessThan(1e-8);
    console.log(
      `Steel01 ArcLength rollback (Modified Δs=0.1 step 2 maxIter=1): NormUnbalance, toJSON/time/disp/reactions bitwise, retry it=${rRetry.iterations[0]}`,
    );

    // ---- 2-DOF Steel01 链 Δs=0.5：Newton 首步无实根回滚；ModifiedNewton 3 步 + 第 4 步失败回滚 ----
    const step5 = 0.5;
    const m5 = buildSteelChain();
    const json5 = m5.m.toJSON();
    expectFeaError(
      () =>
        m5.m
          .analysis("static", {
            integrator: new ArcLength({ step: step5 }),
            algorithm: newton(1e-10, 60),
          })
          .run(1),
      "convergence",
      "test=ArcLength",
    );
    expect(m5.m.toJSON(), "Steel01 Δs=0.5 Newton rollback").toBe(json5);
    expect([m5.n2.disp()[0], m5.n3.disp()[0]]).toEqual([0, 0]);

    const m5m = buildSteelChain();
    const an5m = m5m.m.analysis("static", {
      integrator: new ArcLength({ step: step5 }),
      algorithm: modified(1e-10, 60),
    });
    let q2 = 0;
    let q3 = 0;
    let maxCon5 = 0;
    let maxRes5 = 0;
    const its5: number[] = [];
    for (let k = 0; k < 3; k++) {
      const r = an5m.run(1);
      expect(r.norms[0]).toBeLessThan(1e-10);
      const u2 = m5m.n2.disp()[0];
      const u3 = m5m.n3.disp()[0];
      const con = Math.abs(Math.hypot(u2 - q2, u3 - q3) - step5);
      maxCon5 = Math.max(maxCon5, con);
      expect(con, `Modified Δs=0.5 step ${k + 1} constraint`).toBeLessThanOrEqual(1e-12);
      const res = steelChainFreeResidual(m5m.m);
      maxRes5 = Math.max(maxRes5, res);
      expect(res).toBeLessThan(1e-8);
      its5.push(r.iterations[0]);
      q2 = u2;
      q3 = u3;
    }
    expect(its5).toEqual([22, 1, 1]);
    const json5m = m5m.m.toJSON();
    const t5m = an5m.time;
    const u5m = [m5m.n2.disp()[0], m5m.n3.disp()[0]];
    const r5m = m5m.m.reactions();
    expectFeaError(
      () => an5m.run(1),
      "convergence",
      "NormUnbalance",
    );
    expect(m5m.m.toJSON(), "Steel01 Δs=0.5 Modified step4 rollback").toBe(json5m);
    expect(an5m.time).toBe(t5m);
    expect([m5m.n2.disp()[0], m5m.n3.disp()[0]]).toEqual(u5m);
    expect(m5m.m.reactions()).toEqual(r5m);
    console.log(
      `Steel01 2-DOF ArcLength Δs=0.5 Modified: its=[${its5.join(",")}] max|con|=${maxCon5.toExponential(2)} maxRes=${maxRes5.toExponential(2)}; step4 → NormUnbalance rollback=bitwise`,
    );

    // ---- 2-DOF Concrete01 链 Δs=0.01：Newton / ModifiedNewton 各 12 步 + 回滚 ----
    const cStep = 0.01;
    const cSteps = 12;
    const cRef = buildConcreteChain();
    const cRefAn = cRef.m.analysis("static", {
      integrator: new ArcLength({ step: cStep }),
      algorithm: newton(1e-10, 80),
    });
    const cRefT: number[] = [];
    const cRefU2: number[] = [];
    const cRefU3: number[] = [];
    let cp2 = 0;
    let cp3 = 0;
    let maxConC = 0;
    let maxResC = 0;
    for (let k = 0; k < cSteps; k++) {
      const r = cRefAn.run(1);
      expect(r.norms[0]).toBeLessThan(1e-10);
      const u2 = cRef.n2.disp()[0];
      const u3 = cRef.n3.disp()[0];
      const con = Math.abs(Math.hypot(u2 - cp2, u3 - cp3) - cStep);
      maxConC = Math.max(maxConC, con);
      expect(con, `Newton Concrete step ${k + 1} constraint`).toBeLessThanOrEqual(1e-12);
      const res = steelChainFreeResidual(cRef.m);
      maxResC = Math.max(maxResC, res);
      expect(res).toBeLessThan(1e-8);
      cRefT.push(r.time);
      cRefU2.push(u2);
      cRefU3.push(u3);
      cp2 = u2;
      cp3 = u3;
    }
    console.log(
      `Concrete01 2-DOF chain ArcLength Δs=0.01 Newton×${cSteps}: t_end=${cRefT[cSteps - 1].toFixed(12)} max|con|=${maxConC.toExponential(2)} maxRes=${maxResC.toExponential(2)}`,
    );

    const cMod = buildConcreteChain();
    const cModAn = cMod.m.analysis("static", {
      integrator: new ArcLength({ step: cStep }),
      algorithm: modified(1e-10, 80),
    });
    let cm2 = 0;
    let cm3 = 0;
    let maxConCm = 0;
    let maxResCm = 0;
    let maxDtC = 0;
    let maxDuC = 0;
    const cIts: number[] = [];
    for (let k = 0; k < cSteps; k++) {
      const r = cModAn.run(1);
      expect(r.norms[0]).toBeLessThan(1e-10);
      const u2 = cMod.n2.disp()[0];
      const u3 = cMod.n3.disp()[0];
      const con = Math.abs(Math.hypot(u2 - cm2, u3 - cm3) - cStep);
      maxConCm = Math.max(maxConCm, con);
      expect(con, `Modified Concrete step ${k + 1} constraint`).toBeLessThanOrEqual(1e-12);
      const res = steelChainFreeResidual(cMod.m);
      maxResCm = Math.max(maxResCm, res);
      expect(res).toBeLessThan(1e-8);
      maxDtC = Math.max(maxDtC, Math.abs(r.time - cRefT[k]));
      maxDuC = Math.max(maxDuC, Math.abs(u2 - cRefU2[k]), Math.abs(u3 - cRefU3[k]));
      cIts.push(r.iterations[0]);
      cm2 = u2;
      cm3 = u3;
    }
    expect(maxDtC).toBeLessThan(1e-8);
    expect(maxDuC).toBeLessThan(1e-8);
    console.log(
      `Concrete01 2-DOF chain ArcLength Δs=0.01 Modified×${cSteps}: its=[${cIts.join(",")}] max|Δt|=${maxDtC.toExponential(2)} max|Δu|=${maxDuC.toExponential(2)} max|con|=${maxConCm.toExponential(2)} maxRes=${maxResCm.toExponential(2)}`,
    );

    // Concrete01 回滚：Newton 第 2 步 maxIter=1 失败 → 状态逐位不变，续跑匹配参考
    const cRb = buildConcreteChain();
    cRb.m
      .analysis("static", {
        integrator: new ArcLength({ step: cStep }),
        algorithm: newton(1e-10, 80),
      })
      .run(1);
    const cJson0 = cRb.m.toJSON();
    const cDisp0 = [cRb.n2.disp()[0], cRb.n3.disp()[0]];
    const cR0 = cRb.m.reactions();
    expectFeaError(
      () =>
        cRb.m
          .analysis("static", {
            integrator: new ArcLength({ step: cStep }),
            algorithm: newton(1e-10, 1),
          })
          .run(1),
      "convergence",
      "NormUnbalance",
    );
    expect(cRb.m.toJSON(), "Concrete Arc rollback toJSON").toBe(cJson0);
    expect([cRb.n2.disp()[0], cRb.n3.disp()[0]]).toEqual(cDisp0);
    expect(cRb.m.reactions()).toEqual(cR0);
    const cRetry = cRb.m.analysis("static", {
      integrator: new ArcLength({ step: cStep }),
      algorithm: newton(1e-10, 80),
    });
    const cr = cRetry.run(1);
    expect(cr.norms[0]).toBeLessThan(1e-10);
    expect(Math.abs(cr.time - cRefT[1])).toBeLessThan(1e-8);
    expect(Math.abs(cRb.n2.disp()[0] - cRefU2[1])).toBeLessThan(1e-8);
    expect(Math.abs(cRb.n3.disp()[0] - cRefU3[1])).toBeLessThan(1e-8);
    console.log(
      `Concrete01 ArcLength rollback (Newton Δs=0.01 step 2 maxIter=1): NormUnbalance, toJSON/disp/reactions bitwise, retry it=${cr.iterations[0]}`,
    );
  });

  it("high-stiffness Steel01: absolute step tolerance false convergence documented; tightening tol resolves", () => {
    // m1：默认 tol=1e-10 下 ‖αΔu‖=2e-12 < tol 第 1 次迭代判收敛，残差 ‖f_int−P‖=0.95
    const algs = [["NewtonRaphson", newton(1e-10, 30)] as const, ...newAlgs()];
    for (const [name, alg] of algs) {
      const { m, n2, el } = buildHighStiffnessSteel();
      const an = m.analysis("static", {
        integrator: new LoadControl({ stepSize: 1 }),
        algorithm: alg,
      });
      const r = an.run(1);
      const u = n2.disp()[0];
      const n = el.axialForce();
      const res = Math.abs(n - 2);
      expect(r.iterations, `${name} high-K iterations`).toEqual([1]);
      expect(r.norms[0]).toBeLessThan(1e-10);
      expect(Math.abs(u - 2e-12)).toBeLessThan(1e-16);
      expect(Math.abs(n - 1.05)).toBeLessThan(1e-12);
      expect(Math.abs(res - 0.95)).toBeLessThan(1e-12);
      console.log(
        `${name} high-K Steel01 default tol: ok it=${r.iterations[0]} norm=${r.norms[0].toExponential(3)} u=${u.toExponential(3)} N=${n.toFixed(6)} |f_int−P|=${res.toExponential(3)}（已知假收敛）`,
      );
    }
    const { m, n2, el } = buildHighStiffnessSteel();
    const an = m.analysis("static", {
      integrator: new LoadControl({ stepSize: 1 }),
      algorithm: newton(1e-12, 50),
    });
    const r = an.run(1);
    const u = n2.disp()[0];
    const n = el.axialForce();
    const res = Math.abs(n - 2);
    expect(r.iterations).toEqual([3]);
    expect(r.norms[0]).toBeLessThan(1e-12);
    expect(Math.abs(u - 2.1e-11)).toBeLessThan(1e-16);
    expect(res).toBeLessThan(1e-9);
    console.log(
      `NewtonRaphson high-K Steel01 tol=1e-12: it=${r.iterations[0]} norm=${r.norms[0].toExponential(3)} u=${u.toExponential(3)} N=${n.toFixed(6)} |f_int−P|=${res.toExponential(3)}`,
    );
  });

  it("multi-DOF 3×2 Steel01 grid: NewtonRaphson fails while all four new algorithms converge", () => {
    // m3 反例：load=20, LoadControl step=1, 5 步, maxIter=100
    const tol = 1e-10;
    const load = 20;
    const steps = 5;
    const step = 1.0;
    const maxIter = 100;
    const nRef = buildSteelGrid3x2(load);
    const nAn = nRef.m.analysis("static", {
      integrator: new LoadControl({ stepSize: step }),
      algorithm: newton(tol, maxIter),
    });
    const nErr = expectFeaError(() => {
      for (let k = 0; k < steps; k++) nAn.run(1);
    }, "convergence", "NormDispIncr");
    expect(nErr.message).toContain("iter=100");
    expect(nErr.message).toContain("8.781189e-1");
    console.log(
      `3×2 Steel01 grid (load=20, step=1, maxIter=100): NewtonRaphson → ${nErr.message}`,
    );

    let refU: number[][] | null = null;
    const gridAlgs = [
      ["NewtonLineSearch", new NewtonLineSearch({ tol, maxIter })] as const,
      ["Broyden", new Broyden({ tol, maxIter })] as const,
      ["BFGS", new BFGS({ tol, maxIter })] as const,
      ["KrylovNewton", new KrylovNewton({ tol, maxIter })] as const,
    ];
    for (const [name, alg] of gridAlgs) {
      const { m, ids } = buildSteelGrid3x2(load);
      const an = m.analysis("static", {
        integrator: new LoadControl({ stepSize: step }),
        algorithm: alg,
      });
      const its: number[] = [];
      const norms: number[] = [];
      for (let k = 0; k < steps; k++) {
        const r = an.run(1);
        its.push(r.iterations[0]);
        norms.push(r.norms[0]);
      }
      if (name === "NewtonLineSearch") expect(its).toEqual([2, 5, 5, 3, 2]);
      expect(norms.every((v) => v < tol)).toBe(true);
      const u: number[][] = ids.map((row) =>
        row.flatMap((node) => Array.from(node.disp() as Float64Array)),
      );
      let maxDu = 0;
      if (refU === null) {
        refU = u;
      } else {
        for (let y = 0; y <= 2; y++) {
          for (let x = 0; x <= 3; x++) {
            for (let d = 0; d < 2; d++) {
              maxDu = Math.max(maxDu, Math.abs(u[y][x * 2 + d] - refU[y][x * 2 + d]));
            }
          }
        }
        expect(maxDu, `${name} grid max|Δu| vs NLS`).toBeLessThan(1e-13);
      }
      console.log(
        `${name} grid: its=[${its.join(",")}] max|Δu vs NLS|=${maxDu.toExponential(2)}`,
      );
    }
  });


  it("error paths: plain objects keep unimplemented; transient rejects new algorithms; run(0) is no-op", () => {
    const { m } = buildConcrete1Dof();
    for (const kind of ["NewtonLineSearch", "Broyden", "BFGS", "KrylovNewton"]) {
      expectFeaError(() => m.analysis("static", { algorithm: { kind } as any }), "unimplemented");
    }
    expectFeaError(() => m.analysis("static", { algorithm: { kind: "Bogus" } as any }), "badArgs");
    // ArcLength / MinUnbalDispNorm 显式 Linear 仍 → badArgs；新算法仅 MinUnbal 接受，ArcLength 拒绝
    expectFeaError(
      () =>
        m.analysis("static", {
          integrator: new ArcLength({ step: 0.003 }),
          algorithm: new Linear(),
        }),
      "badArgs",
    );
    for (const alg of [new NewtonLineSearch(), new Broyden(), new BFGS(), new KrylovNewton()]) {
      expectFeaError(
        () =>
          m.analysis("static", {
            integrator: new ArcLength({ step: 0.003 }),
            algorithm: alg as any,
          }),
        "badArgs",
        "ArcLength supports only NewtonRaphson/ModifiedNewton",
      );
    }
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
