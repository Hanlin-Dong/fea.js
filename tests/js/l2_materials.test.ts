// SPDX-License-Identifier: MIT OR Apache-2.0
// L2 · Materials ElasticPP / Steel02 — 单杆位移控制循环，对拍 tests/golden/L2_materials.json
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Truss,
  Elastic,
  ElasticPP,
  Steel02,
  DisplacementControl,
  NewtonRaphson,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L2_materials.json"), "utf8"));
const rtol: number = golden.tolerance.rtol;
const atol: number = golden.tolerance.atol;
const close = (a: number, b: number) => Math.abs(a - b) <= atol + rtol * Math.max(Math.abs(a), Math.abs(b));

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

describe("L2 · Materials ElasticPP / Steel02", () => {
  it("ElasticPP cyclic displacement control matches golden (N, u, t)", () => {
    const g = golden.values.elastic_pp;
    const m2 = new Model({ ndm: 2, ndf: 2 });
    const a1 = m2.addNode(1, 0, 0);
    const a2 = m2.addNode(2, 1, 0);
    const a3 = m2.addNode(3, 1, 1);
    a1.fix("all");
    a3.fix("all");
    const el = m2.addElement(new Truss({ i: a1, j: a2, A: 1, material: new ElasticPP({ E: 1000, epsyP: 0.01, epsyN: -0.02 }) }));
    m2.addElement(new Truss({ i: a2, j: a3, A: 1, material: new Elastic({ E: 1000 }) }));
    m2.plainPattern().nodalLoad(a2, { fx: 1 });
    let k = 0;
    for (const [du, count] of g.segments as [number, number][]) {
      const an = m2.analysis("static", {
        integrator: new DisplacementControl({ node: a2, dof: "ux", step: du }),
        algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
      });
      for (let c = 0; c < count; c++) {
        const res = an.run(1);
        const w = g.steps[k];
        expect(close(a2.disp()[0], w.u), `elastic_pp step ${k}: u`).toBe(true);
        expect(close(el.axialForce(), w.N), `elastic_pp step ${k}: N ${el.axialForce()} vs ${w.N}`).toBe(true);
        expect(close(res.time, w.t), `elastic_pp step ${k}: t`).toBe(true);
        k++;
      }
    }
    expect(k).toBe(g.steps.length);
  });

  it("Steel02 cyclic displacement control matches golden (N, u, t)", () => {
    const g = golden.values.steel02;
    const m = new Model({ ndm: 2, ndf: 2 });
    const a1 = m.addNode(1, 0, 0);
    const a2 = m.addNode(2, 1, 0);
    const a3 = m.addNode(3, 1, 1);
    a1.fix("all");
    a3.fix("all");
    const el = m.addElement(new Truss({ i: a1, j: a2, A: 1, material: new Steel02({ Fy: 60, E: 29000, b: 0.01 }) }));
    m.addElement(new Truss({ i: a2, j: a3, A: 1, material: new Elastic({ E: 1000 }) }));
    m.plainPattern().nodalLoad(a2, { fx: 1 });
    let k = 0;
    for (const [du, count] of g.segments as [number, number][]) {
      const an = m.analysis("static", {
        integrator: new DisplacementControl({ node: a2, dof: "ux", step: du }),
        algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
      });
      for (let c = 0; c < count; c++) {
        const res = an.run(1);
        const w = g.steps[k];
        expect(close(a2.disp()[0], w.u), `steel02 step ${k}: u`).toBe(true);
        expect(close(el.axialForce(), w.N), `steel02 step ${k}: N ${el.axialForce()} vs ${w.N}`).toBe(true);
        expect(close(res.time, w.t), `steel02 step ${k}: t`).toBe(true);
        k++;
      }
    }
    expect(k).toBe(g.steps.length);
  });

  it("constructors, getters and validation", () => {
    const s2 = new Steel02({ Fy: 60, E: 29000, b: 0.01 });
    expect(s2.R0).toBe(15);
    expect(s2.cR1).toBe(0.925);
    expect(s2.cR2).toBe(0.15);
    expect(s2.kind).toBe("Steel02");
    expect(s2.Fy).toBe(60);
    expect(s2.E).toBe(29000);
    expect(s2.b).toBe(0.01);
    const s2b = new Steel02({ Fy: 60, E: 29000, b: 0.01, R0: 18, cR1: 0.9, cR2: 0.1 });
    expect([s2b.R0, s2b.cR1, s2b.cR2]).toEqual([18, 0.9, 0.1]);

    const ep = new ElasticPP({ E: 1000, epsyP: 0.01, epsyN: 0.02 });
    expect(ep.kind).toBe("ElasticPP");
    expect(ep.epsyN).toBe(-0.02); // 正 epsyN 取相反数（OpenSees 行为）
    expect(ep.epsyP).toBe(0.01);
    expect(ep.eps0).toBe(0);
    expect(ep.E).toBe(1000);
    expect(new ElasticPP({ E: 1000, epsyP: 0.01, epsyN: -0.02, eps0: 0.002 }).eps0).toBe(0.002);

    expectFeaError(() => new Steel02({ Fy: -1, E: 29000, b: 0.01 }), "badArgs");
    expectFeaError(() => new Steel02({ Fy: 60, E: 0, b: 0.01 }), "badArgs");
    expectFeaError(() => new Steel02({ Fy: 60, E: 29000, b: 1 }), "badArgs");
    expectFeaError(() => new Steel02({ Fy: 60, E: 29000, b: 0.01, R0: 0 }), "badArgs");
    expectFeaError(() => new Steel02({ Fy: 60, E: 29000, b: 0.01, cR1: -1 }), "badArgs");
    expectFeaError(() => new Steel02({ Fy: NaN, E: 29000, b: 0.01 }), "nonFinite");
    expectFeaError(() => new ElasticPP({ E: 1000, epsyP: 0, epsyN: -0.02 }), "badArgs");
    expectFeaError(() => new ElasticPP({ E: 1000, epsyP: 0.01, epsyN: 0 }), "badArgs");
    expectFeaError(() => new ElasticPP({ E: 0, epsyP: 0.01, epsyN: -0.02 }), "badArgs");
    expectFeaError(() => new ElasticPP({ E: 1000, epsyP: 0.01, epsyN: -0.02, eps0: Infinity }), "nonFinite");
  });

  it("ElasticPP in truss: elastic LoadControl then perfect-plastic DisplacementControl", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 1);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    n2.fix("ux");
    const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new ElasticPP({ E: 1000, epsyP: 0.01, epsyN: -0.02 }) }));
    const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 30 });
    // 1) 弹性：Fy=−9 → u = −0.009，N = 9
    m.plainPattern().nodalLoad(n2, { fy: -9 });
    m.analysis("static", { algorithm: newton() }).run(1);
    expect(Math.abs(n2.disp()[1] + 0.009)).toBeLessThan(1e-9);
    expect(Math.abs(el.axialForce() - 9)).toBeLessThan(1e-8);
    // 2) 位移控制（单位参考 fy=−1）：u → −0.014 → 屈服 N=10；再 → −0.019 → 仍 10（理想塑性）
    m.plainPattern().nodalLoad(n2, { fy: -1 });
    const a = m.analysis("static", {
      integrator: new DisplacementControl({ node: n2, dof: "uy", step: -0.005 }),
      algorithm: newton(),
    });
    a.run(1);
    expect(Math.abs(n2.disp()[1] + 0.014)).toBeLessThan(1e-9);
    expect(Math.abs(el.axialForce() - 10)).toBeLessThan(1e-7);
    a.run(1);
    expect(Math.abs(n2.disp()[1] + 0.019)).toBeLessThan(1e-9);
    expect(Math.abs(el.axialForce() - 10)).toBeLessThan(1e-7);
    // 3) 反向卸载段（DC 反向）：u → −0.009（Δ=+0.010）→ 弹性 σ = 10 − 1000·0.010 = 0
    const a2 = m.analysis("static", {
      integrator: new DisplacementControl({ node: n2, dof: "uy", step: 0.010 }),
      algorithm: newton(),
    });
    a2.run(1);
    expect(Math.abs(n2.disp()[1] + 0.009)).toBeLessThan(1e-9);
    expect(Math.abs(el.axialForce())).toBeLessThan(1e-6);
  });
});
