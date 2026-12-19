// SPDX-License-Identifier: MIT OR Apache-2.0
// L3 · 诊断（a.iterations() / a.testNorms() / a.time）· recorder · massMatrix 导出（M3-04）。
import { describe, expect, it } from "vitest";
import {
  Model,
  Elastic,
  Truss,
  ElasticBeamColumn2D,
  ConstantSeries,
  LinearSeries,
  Newmark,
  Steel01,
  NewtonRaphson,
  Linear,
  LoadControl,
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
}

describe("L3 · diagnostics (iterations / testNorms), recorder, massMatrix (M3-04)", () => {
  it("a.iterations() / a.testNorms() / a.time accumulate per-step histories", () => {
    // 时程 Linear：SDOF m=1, k=100, Constant F=1 → u1 = 1/1700
    {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 1, 0);
      n1.fix("all");
      n2.fix("uy");
      n2.mass({ ux: 1 });
      m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
      m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 1 });
      const a = m.analysis("transient", { dt: 0.05, integrator: new Newmark(), algorithm: new Linear() });
      expect(a.iterations()).toEqual([]);
      expect(a.testNorms()).toEqual([]);
      expect(a.time).toBe(0);
      const r3 = a.run(3);
      // res 也带本次 run 的 norms 切片（M3-04 修订）
      expect(r3.norms.length).toBe(3);
      expect(Math.abs(r3.norms[0] - 1 / 1700)).toBeLessThan(1e-14);
      expect(a.iterations()).toEqual([1, 1, 1]);
      const norms = a.testNorms();
      expect(norms.length).toBe(3);
      expect(Math.abs(norms[0] - 1 / 1700)).toBeLessThan(1e-14);
      expect(Math.abs(a.time - 0.15)).toBeLessThan(1e-15);
      a.run(1);
      expect(a.iterations()).toEqual([1, 1, 1, 1]);
      expect(a.testNorms().length).toBe(4);
    }
    // 静力 Newton（弹性）：每步 2 次迭代；最终范数 < tol
    {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 1, 0);
      n1.fix("all");
      n2.fix("uy");
      m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
      m.plainPattern(new LinearSeries()).nodalLoad(n2, { fx: 1 });
      const a = m.analysis("static", {
        integrator: new LoadControl({ stepSize: 0.5 }),
        algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
      });
      a.run(2);
      expect(a.iterations()).toEqual([2, 2]);
      const norms = a.testNorms();
      expect(norms.length).toBe(2);
      expect(norms.every((n: number) => n < 1e-10)).toBe(true);
      expect(Math.abs(a.time - 1.0)).toBeLessThan(1e-15);
      const res = a.run(1);
      expect(res.iterations).toEqual([2]);
      expect(a.iterations().length).toBe(3);
    }
  });

  it("recorder: node disp/vel/reaction + element axialForce; times; CSV; clear", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    n2.mass({ ux: 1 });
    const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
    m.uniformExcitation({ direction: "ux", series: new ConstantSeries({ factor: 1 }) });
    // 注意：UniformExcitation P = −1·M22 = −1 → u 为负；记录器分别读 disp/vel/reaction/轴力
    const rDisp = m.recorder({ node: n2, dof: "ux" });
    const rVel = m.recorder({ node: n2, dof: "ux", response: "vel" });
    const rReac = m.recorder({ node: n1, dof: "ux", response: "reaction" });
    const rAxial = m.recorder({ element: el, field: "axialForce" });
    expect(rDisp.length).toBe(0);
    const a = m.analysis("transient", { dt: 0.05, integrator: new Newmark(), algorithm: new Linear() });
    a.run(3);
    expect(rDisp.length).toBe(3);
    const d = rDisp.values();
    const t = rDisp.times();
    expect(d.length).toBe(3);
    expect(Math.abs(t[0] - 0.05)).toBeLessThan(1e-15);
    expect(Math.abs(t[2] - 0.15)).toBeLessThan(1e-15);
    expect(Math.abs(d[2] - n2.disp()[0])).toBeLessThan(1e-15);
    expect(Math.abs(rVel.values()[2] - n2.vel()[0])).toBeLessThan(1e-15);
    // 支座反力（n1.ux）：平衡 → f_int = K u = 100u；反力 = f_int + M a + C v − P
    expect(Number.isFinite(rReac.values()[2])).toBe(true);
    expect(Math.abs(rAxial.values()[2] - el.axialForce())).toBeLessThan(1e-12);

    const csv = rDisp.toCSV().trim().split("\n");
    expect(csv[0]).toBe("time,value");
    expect(csv.length).toBe(4);
    const last = csv[3].split(",");
    expect(Math.abs(Number(last[0]) - 0.15)).toBeLessThan(1e-15);
    expect(Math.abs(Number(last[1]) - d[2])).toBeLessThan(1e-15);

    rDisp.clear();
    expect(rDisp.length).toBe(0);
    a.run(1);
    expect(rDisp.length).toBe(1);
    expect(Math.abs(rDisp.times()[0] - 0.20)).toBeLessThan(1e-15);

    // 静力记录：Linear 序列 F=1、LoadControl 0.5 → [0.005, 0.01]
    const s = new Model({ ndm: 2, ndf: 2 });
    const s1 = s.addNode(1, 0, 0);
    const s2 = s.addNode(2, 1, 0);
    s1.fix("all");
    s2.fix("uy");
    s.addElement(new Truss({ i: s1, j: s2, A: 1, material: new Elastic({ E: 100 }) }));
    s.plainPattern(new LinearSeries()).nodalLoad(s2, { fx: 1 });
    const rec = s.recorder({ node: s2, dof: 1 }); // 数字 1（1-based）= ux
    const sa = s.analysis("static", { integrator: new LoadControl({ stepSize: 0.5 }), algorithm: new Linear() });
    sa.run(2);
    const vals = Array.from(rec.values());
    expect(vals.length).toBe(2);
    expect(Math.abs(vals[0] - 0.005)).toBeLessThan(1e-12);
    expect(Math.abs(vals[1] - 0.01)).toBeLessThan(1e-12);
    expect(Array.from(rec.times())).toEqual([0.5, 1]);
  });

  it("massMatrix() returns COO of node + element mass", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.mass({ uy: 0.1 });
    m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 100, I: 0.01, rho: 0.02 }));
    const mm = m.massMatrix();
    expect(mm.n).toBe(6);
    expect(mm.rowIndices.length).toBe(mm.values.length);
    expect(mm.colIndices.length).toBe(mm.values.length);
    const diag = new Float64Array(6);
    let total = 0;
    for (let k = 0; k < mm.values.length; k++) {
      total += mm.values[k];
      if (mm.rowIndices[k] === mm.colIndices[k]) diag[mm.rowIndices[k]] += mm.values[k];
    }
    // 集中梁质量：每节点每平动 dof m/2 = 0.01 + 节点 2 uy 0.1
    const want = [0.01, 0.01, 0, 0.01, 0.11, 0];
    for (let i = 0; i < 6; i++) expect(Math.abs(diag[i] - want[i])).toBeLessThan(1e-15);
    expect(Math.abs(total - 0.14)).toBeLessThan(1e-15);
  });

  it("recorder option contract", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
    expect(() => m.recorder({ node: n2, dof: "ux" })).not.toThrow();
    expect(() => m.recorder({ element: el, field: "axialForce" })).not.toThrow();
    expectFeaError(() => (m as any).recorder({}), "badArgs");
    expectFeaError(() => (m as any).recorder({ node: n2 }), "badArgs");
    expectFeaError(() => m.recorder({ node: n2, dof: "ux", response: "nope" as any }), "badArgs");
    expectFeaError(() => (m as any).recorder({ node: n2, dof: "ux", bogus: 1 }), "badArgs");
    expectFeaError(() => (m as any).recorder({ node: n2, element: el, dof: "ux", field: "axialForce" }), "badArgs");
    expectFeaError(() => (m as any).recorder({ element: el, field: "nope" }), "badArgs");
    expectFeaError(() => (m as any).recorder({ element: el }), "badArgs");
    expectFeaError(() => (m as any).recorder({ element: n2, field: "axialForce" }), "badArgs");
    expectFeaError(() => (m as any).recorder({ node: el, dof: "ux" }), "badArgs");
    expectFeaError(() => (m as any).recorder({ element: el, field: "axialForce", dof: "ux" }), "badArgs");
    expectFeaError(() => (m as any).recorder({ node: n2, dof: "uz" }), "badArgs");
    expectFeaError(() => (m as any).recorder(3), "badArgs");
  });

  it("batch run failure keeps diagnostics of already-committed steps (matches recorder)", () => {
    // Steel01 单杆（同 L2_steel01：iterations = [2,2,3,…]）；maxIter=2 → 第 3 步不收敛
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 10, 0);
    n1.fix("ux", "uy");
    n2.fix("uy");
    m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 10, E: 1000, b: 0.05 }) }));
    m.plainPattern().nodalLoad(n2, { fx: 5 });
    const rec = m.recorder({ node: n2, dof: "ux" });
    const a = m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 2 }) });
    let err: any = null;
    try {
      a.run(3);
    } catch (e) {
      err = e;
    }
    expect(err?.name).toBe("FeaError");
    expect(err?.code).toBe("convergence");
    // 前 2 步已提交：诊断历史与 recorder 一致地包含它们；第 3 步（失败）不计
    expect(a.iterations()).toEqual([2, 2]);
    expect(a.testNorms().length).toBe(2);
    expect(a.testNorms().every((v: number) => v < 1e-10)).toBe(true);
    expect(a.time).toBe(2);
    expect(rec.length).toBe(2);
    expect(Math.abs(rec.values()[1] - n2.disp()[0])).toBeLessThan(1e-15);
  });

  it("load-assembly failure leaves time unchanged; massMatrix rejects non-finite overflow", () => {
    // 零长度带质量 Truss + UniformExcitation：run 时装配 M·r 失败（badArgs）→ time 不得前移
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    n2.fix("uy");
    m.addElement(new Truss({ i: n1, j: n2, A: 1, rho: 1, material: new Elastic({ E: 100 }) }));
    m.uniformExcitation({ direction: "ux", series: new ConstantSeries({ factor: 1 }) });
    const a = m.analysis("static");
    expectFeaError(() => a.run(1), "badArgs");
    expect(a.time).toBe(0);
    expectFeaError(() => a.run(2), "badArgs");
    expect(a.time).toBe(0);

    // A = rho = 1e308 → rho·A·L 溢出 inf → massMatrix() 必须报 nonFinite
    const m2 = new Model({ ndm: 2, ndf: 2 });
    const p1 = m2.addNode(1, 0, 0);
    const p2 = m2.addNode(2, 1, 0);
    p1.fix("all");
    m2.addElement(new Truss({ i: p1, j: p2, A: 1e308, rho: 1e308, material: new Elastic({ E: 1 }) }));
    expectFeaError(() => m2.massMatrix(), "nonFinite");
  });
});
