// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-02 · eigen 特征值 / 模态（自写 Cholesky + 循环 Jacobi）。
// 解析对照：1-DOF 弹簧-质量、3-DOF 串联链、2D 悬臂梁 Euler–Bernoulli 理论 + 矩阵残差/正交性。
import { describe, expect, it } from "vitest";
import {
  Model,
  Truss,
  Elastic,
  Steel01,
  Concrete01,
  ArcLength,
  LoadControl,
  NewtonRaphson,
  ElasticBeamColumn2D,
} from "fea.js";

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

function buildSdof(mass = 2) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  n2.mass({ ux: mass });
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  return { m, n1, n2 };
}

/** COO → 稠密 n×n（同位多条相加）。 */
function denseFromCOO(coo: { n: number; values: Float64Array; rowIndices: Uint32Array; colIndices: Uint32Array }) {
  const a: number[][] = Array.from({ length: coo.n }, () => new Array(coo.n).fill(0));
  for (let t = 0; t < coo.values.length; t++) a[coo.rowIndices[t]][coo.colIndices[t]] += coo.values[t];
  return a;
}

const matVec = (a: number[][], x: number[]) => a.map((row) => row.reduce((s, v, j) => s + v * x[j], 0));

/** 校验：自由 dof 上残差 ≤1e-9、M-正交归一（非对角 ≤1e-9、对角 = 1）、λ 升序、固定 dof 为 0。 */
function checkEigenPairs(
  m: Model,
  res: { eigenvalues: number[]; modeShapes: Float64Array[] },
  free: number[],
  label: string,
) {
  const K = denseFromCOO(m.systemMatrix());
  const M = denseFromCOO(m.massMatrix());
  const ndof = K.length;
  for (let i = 1; i < res.eigenvalues.length; i++) {
    expect(res.eigenvalues[i], `${label}: ascending`).toBeGreaterThan(res.eigenvalues[i - 1]);
  }
  const eff: number[][] = [];
  res.eigenvalues.forEach((lam, mi) => {
    const phiFull = Array.from(res.modeShapes[mi]);
    expect(phiFull.length).toBe(ndof);
    for (let g = 0; g < ndof; g++) {
      if (!free.includes(g)) expect(phiFull[g], `${label}: fixed dof ${g}`).toBe(0);
    }
    const kphi = matVec(K, phiFull);
    const mphi = matVec(M, phiFull);
    let maxRes = 0, scale = 0;
    for (const g of free) {
      maxRes = Math.max(maxRes, Math.abs(kphi[g] - lam * mphi[g]));
      scale = Math.max(scale, Math.abs(kphi[g]), Math.abs(lam * mphi[g]));
    }
    expect(maxRes / Math.max(scale, 1e-300), `${label}: mode ${mi} residual`).toBeLessThanOrEqual(1e-9);
    eff.push(phiFull);
  });
  for (let a = 0; a < eff.length; a++) {
    for (let b = 0; b < eff.length; b++) {
      const mv = matVec(M, eff[b]);
      const dot = eff[a].reduce((s, v, i) => s + v * mv[i], 0);
      expect(Math.abs(dot - (a === b ? 1 : 0)), `${label}: ΦᵀMΦ[${a},${b}]`).toBeLessThanOrEqual(1e-9);
    }
  }
}

describe("M7-02 · eigen (Cholesky + cyclic Jacobi, M-normalized modes)", () => {
  it("1-DOF spring-mass analytic: λ = k/m, ω, T, M-normalized mode shape", () => {
    const { m } = buildSdof(2);
    const res = m.eigen(1);
    expect(res.numModes).toBe(1);
    expect(Array.isArray(res.eigenvalues)).toBe(true);
    expect(Array.isArray(res.frequencies)).toBe(true);
    expect(Array.isArray(res.periods)).toBe(true);
    expect(res.eigenvalues.length).toBe(1);
    const lam = res.eigenvalues[0];
    expect(Math.abs(lam - 50)).toBeLessThanOrEqual(1e-12 * 50);
    const omega = Math.sqrt(50);
    expect(Math.abs(res.frequencies[0] - omega)).toBeLessThan(1e-12);
    expect(Math.abs(res.periods[0] - (2 * Math.PI) / omega)).toBeLessThan(1e-12);
    expect(Math.abs(res.periods[0] - 1 / (omega / (2 * Math.PI)))).toBeLessThan(1e-12);
    expect(res.modeShapes[0]).toBeInstanceOf(Float64Array);
    expect(res.modeShapes[0].length).toBe(4);
    expect(Array.from(res.modeShapes[0])).toEqual([0, 0, 1 / Math.sqrt(2), 0]);
    checkEigenPairs(m, res, [2], "sdof");
    // 默认 / 对象参数
    expect(m.eigen().eigenvalues[0]).toBe(lam);
    expect(m.eigen({}).eigenvalues[0]).toBe(lam);
    expect(m.eigen({ numModes: 1 }).eigenvalues[0]).toBe(lam);
    // 越界（自由 dof = 1）
    expectFeaError(() => m.eigen(2), "badArgs");
    // 单元质量（Truss 集中 rho=2, A=1, L=1 → 每端 m/2 = 1）也进入 M：λ = 100/1
    const me = new Model({ ndm: 2, ndf: 2 });
    const a = me.addNode(1, 0, 0), b = me.addNode(2, 1, 0);
    a.fix("all");
    b.fix("uy");
    me.addElement(new Truss({ i: a, j: b, A: 1, material: new Elastic({ E: 100 }), rho: 2 }));
    const re = me.eigen(1);
    expect(Math.abs(re.eigenvalues[0] - 100)).toBeLessThan(1e-10);
  });

  it("3-DOF chain analytic eigenvalues, orthogonality and residual", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const nodes = [];
    for (let k = 0; k < 4; k++) nodes.push(m.addNode(k + 1, k, 0));
    nodes[0].fix("all");
    for (let k = 1; k < 4; k++) {
      nodes[k].fix("uy");
      nodes[k].mass({ ux: 1 });
    }
    for (let k = 0; k < 3; k++) {
      m.addElement(new Truss({ i: nodes[k], j: nodes[k + 1], A: 1, material: new Elastic({ E: 100 }) }));
    }
    const res = m.eigen(3);
    expect(res.numModes).toBe(3);
    // λ_j = 400·sin²((2j−1)π/14)
    const expectLam = [1, 2, 3].map((j) => 400 * Math.sin(((2 * j - 1) * Math.PI) / 14) ** 2);
    for (let i = 0; i < 3; i++) {
      const rel = Math.abs(res.eigenvalues[i] - expectLam[i]) / expectLam[i];
      expect(rel, `mode ${i}: λ ${res.eigenvalues[i]} vs ${expectLam[i]}`).toBeLessThan(1e-10);
      expect(Math.abs(res.frequencies[i] - Math.sqrt(res.eigenvalues[i]))).toBeLessThan(1e-12);
      expect(Math.abs(res.periods[i] - 1 / (res.frequencies[i] / (2 * Math.PI)))).toBeLessThan(1e-10);
    }
    expect(res.eigenvalues[0]).toBeLessThan(res.eigenvalues[1]);
    expect(res.eigenvalues[1]).toBeLessThan(res.eigenvalues[2]);
    // 自由 dof：node2 ux = 2, node3 ux = 4, node4 ux = 6；总 dof = 8
    expect(res.modeShapes[0].length).toBe(8);
    checkEigenPairs(m, res, [2, 4, 6], "3dof-chain");
    expectFeaError(() => m.eigen(4), "badArgs");
  });

  it("2D cantilever (consistent mass): Euler–Bernoulli frequencies converge & residual ≤1e-9", () => {
    const betaL = [1.875104068711961, 4.694091132974175, 7.854757438237613];
    const L = 10;
    const omegaTheory = betaL.map((b) => ((b * b) / (L * L)) * Math.sqrt((1000 * 0.01) / 1));
    const lamTheory = omegaTheory.map((w) => w * w);
    const build = (nEl: number) => {
      const m = new Model({ ndm: 2, ndf: 3 });
      const nodes = [];
      for (let k = 0; k <= nEl; k++) nodes.push(m.addNode(k + 1, (L * k) / nEl, 0));
      nodes[0].fix("all");
      for (let k = 0; k < nEl; k++) {
        m.addElement(
          new ElasticBeamColumn2D({
            i: nodes[k],
            j: nodes[k + 1],
            A: 1,
            E: 1000,
            I: 0.01,
            rho: 1,
            consistent: true,
          }),
        );
      }
      return m;
    };
    const errs: number[][] = [];
    for (const nEl of [4, 8]) {
      const m = build(nEl);
      const res = m.eigen(3);
      const free: number[] = [];
      for (let k = 0; k < 3 * nEl; k++) free.push(3 + k);
      checkEigenPairs(m, res, free, `cantilever-${nEl}`);
      expect(res.numModes).toBe(3);
      const rel = res.eigenvalues.map((lam, i) => Math.abs(lam - lamTheory[i]) / lamTheory[i]);
      // 8 单元一阶弯曲频率误差 < 0.2%
      if (nEl === 8) {
        expect(rel[0]).toBeLessThan(2e-3);
        expect(res.frequencies[0]).toBeGreaterThan(omegaTheory[0] * 0.998);
      }
      errs.push(rel);
    }
    // 网格加密：前三阶误差均下降
    for (let i = 0; i < 3; i++) {
      expect(errs[1][i], `mode ${i + 1} refinement`).toBeLessThan(errs[0][i]);
    }

    // 集中质量（转动 dof 无质量 → M 半正定）：最低 2 阶可求；正特征值不足时给出明确错误
    const ml = new Model({ ndm: 2, ndf: 3 });
    const nl = [ml.addNode(1, 0, 0), ml.addNode(2, 5, 0), ml.addNode(3, 10, 0)];
    nl[0].fix("all");
    for (let k = 0; k < 2; k++) {
      ml.addElement(
        new ElasticBeamColumn2D({ i: nl[k], j: nl[k + 1], A: 1, E: 1000, I: 0.01, rho: 1, consistent: false }),
      );
    }
    const rl = ml.eigen(2);
    expect(rl.eigenvalues[0]).toBeGreaterThan(0);
    expect(rl.eigenvalues[1]).toBeGreaterThan(rl.eigenvalues[0]);
    checkEigenPairs(ml, rl, [3, 4, 5, 6, 7, 8], "lumped-2el");
    const err = expectFeaError(() => ml.eigen(5), "badArgs");
    expect(err.message).toContain("positive generalized eigenvalues");
  });

  it("nonlinear tangent: frequency drops after yield; eigen does not change state", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    n2.mass({ ux: 1 });
    const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 1, E: 100, b: 0.1 }) }));
    m.plainPattern().nodalLoad(n2, { fx: 1 });
    const before = m.eigen(1);
    expect(Math.abs(before.eigenvalues[0] - 100)).toBeLessThan(1e-9);
    // 屈服后（t = 1.5 → u = 0.06；切线 bE = 10 → λ = 10）
    const a = m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 30 }) });
    const st = m.analysis("static", {
      integrator: new LoadControl({ stepSize: 1.5 }),
      algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 30 }),
    }).run(1);
    expect(st.iterations.length).toBe(1);
    const u = n2.disp()[0];
    expect(Math.abs(u - 0.06)).toBeLessThan(1e-9);
    const dispBefore = Array.from(n2.disp());
    const axialBefore = el.axialForce();
    const timeBefore = m.analysis("static").time;
    expect(a.iterations().length).toBe(0);
    const after = m.eigen(1);
    expect(Math.abs(after.eigenvalues[0] - 10)).toBeLessThan(1e-8);
    expect(Math.abs(after.frequencies[0] - Math.sqrt(10))).toBeLessThan(1e-8);
    expect(after.eigenvalues[0]).toBeLessThan(before.eigenvalues[0]);
    // 不污染状态
    expect(Array.from(n2.disp())).toEqual(dispBefore);
    expect(Math.abs(el.axialForce() - axialBefore)).toBeLessThan(1e-15);
    expect(m.analysis("static").time).toBe(timeBefore);
    // 仍可继续求解
    m.analysis("static", {
      integrator: new LoadControl({ stepSize: 0.5 }),
      algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 30 }),
    }).run(1);
    expect(Math.abs(n2.disp()[0] - 0.11)).toBeLessThan(1e-8);
  });

  it("eigen is read-only: toJSON() bitwise identical on cold start and after systemMatrix()", () => {
    const build = () => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 10, 0);
      n1.fix("all");
      n2.fix("uy");
      n2.mass({ ux: 1 });
      m.addElement(
        new Truss({
          i: n1,
          j: n2,
          A: 2,
          material: new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 }),
        }),
      );
      return m;
    };
    // 冷启动：Truss length/dir 缓存尚未更新（0 / [0,0,0]）、Concrete01 trial 未触及
    const cold = build();
    const jsonCold = cold.toJSON();
    const parsed = JSON.parse(jsonCold);
    expect(parsed.elements[0].state.length).toBe(0);
    expect(parsed.elements[0].state.dir).toEqual([0, 0, 0]);
    const r = cold.eigen(1);
    expect(r.eigenvalues[0]).toBeGreaterThan(0);
    expect(cold.toJSON(), "cold eigen toJSON bitwise").toBe(jsonCold);

    // 预热：先 systemMatrix() 同步 trial 状态，再 eigen → 仍逐位不变
    const warm = build();
    warm.systemMatrix();
    const jsonWarm = warm.toJSON();
    expect(JSON.parse(jsonWarm).elements[0].state.length).toBe(10);
    warm.eigen(1);
    expect(warm.toJSON(), "warm eigen toJSON bitwise").toBe(jsonWarm);
  });

  it("errors and option validation", () => {
    const { m } = buildSdof(1);
    expectFeaError(() => m.eigen(0), "badArgs");
    expectFeaError(() => m.eigen(-1), "badArgs");
    expectFeaError(() => m.eigen(1.5), "badArgs");
    expectFeaError(() => m.eigen(NaN), "nonFinite");
    expectFeaError(() => m.eigen(Infinity), "nonFinite");
    expectFeaError(() => m.eigen("2" as any), "badArgs");
    expectFeaError(() => m.eigen(true as any), "badArgs");
    expectFeaError(() => m.eigen([1] as any), "badArgs");
    expectFeaError(() => m.eigen({ numModes: 0 }), "badArgs");
    expectFeaError(() => m.eigen({ numModes: NaN }), "nonFinite");
    expectFeaError(() => m.eigen({ numModes: "2" } as any), "badArgs");
    expectFeaError(() => m.eigen({ bogus: 1 } as any), "badArgs");

    // 全固定（无自由 dof）
    {
      const f = new Model({ ndm: 2, ndf: 2 });
      const n = f.addNode(1, 0, 0);
      n.fix("all");
      const err = expectFeaError(() => f.eigen(1), "badArgs");
      expect(err.message).toContain("no free dofs");
    }
    // 机构 / 未约束刚体模态 → K 奇异，不 panic
    {
      const mech = new Model({ ndm: 2, ndf: 2 });
      const a = mech.addNode(1, 0, 0), b = mech.addNode(2, 1, 0);
      b.mass({ ux: 1 });
      mech.addElement(new Truss({ i: a, j: b, A: 1, material: new Elastic({ E: 100 }) }));
      const err = expectFeaError(() => mech.eigen(1), "badArgs");
      expect(err.message).toContain("not positive definite");
    }
    // 无质量 M = 0
    {
      const nm = new Model({ ndm: 2, ndf: 2 });
      const a = nm.addNode(1, 0, 0), b = nm.addNode(2, 1, 0);
      a.fix("all");
      b.fix("uy");
      nm.addElement(new Truss({ i: a, j: b, A: 1, material: new Elastic({ E: 100 }) }));
      const err = expectFeaError(() => nm.eigen(1), "badArgs");
      expect(err.message).toContain("mass matrix is zero");
    }
    // 软化后切线 K 非正定（Concrete01 越过峰值）
    {
      const ms = new Model({ ndm: 2, ndf: 2 });
      const a = ms.addNode(1, 0, 0), b = ms.addNode(2, 10, 0);
      a.fix("all");
      b.fix("uy");
      b.mass({ ux: 1 });
      ms.addElement(
        new Truss({ i: a, j: b, A: 2, material: new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 }) }),
      );
      ms.plainPattern().nodalLoad(b, { fx: -1 });
      const aArc = ms.analysis("static", {
        integrator: new ArcLength({ step: 0.003 }),
        algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 40 }),
      });
      aArc.run(7); // u = -0.021 越过峰值（K_t < 0）
      const err = expectFeaError(() => ms.eigen(1), "badArgs");
      expect(err.message).toContain("not positive definite");
    }
    // rigidDiaphragm → unimplemented
    {
      const md = new Model({ ndm: 3, ndf: 6 });
      const n1 = md.addNode(1, 0, 0, 0), n2 = md.addNode(2, 1, 0, 0), n3 = md.addNode(3, 0, 0, 1);
      n1.fix("all");
      n2.mass({ ux: 1, uy: 1, uz: 1 });
      md.rigidDiaphragm({ direction: 2, master: n2, nodes: [n3] });
      const err = expectFeaError(() => md.eigen(1), "unimplemented");
      expect(err.message).toContain("rigidDiaphragm");
    }
  });
});
