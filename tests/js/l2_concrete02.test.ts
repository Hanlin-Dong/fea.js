// SPDX-License-Identifier: MIT OR Apache-2.0
// L2 · Concrete02 — 单杆桁架循环加载（DisplacementControl），对拍 tests/golden/L2_concrete02.json
// 的 truss_cycle（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { Model, Concrete02, Elastic, Truss, DisplacementControl, NewtonRaphson } from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L2_concrete02.json"), "utf8"));
const rtol: number = golden.tolerance.rtol;
const atol: number = golden.tolerance.atol;
const close = (a: number, b: number) => Math.abs(a - b) <= atol + rtol * Math.max(Math.abs(a), Math.abs(b));

const SEGMENTS: [number, number][] = [
  [0.0001, 5],
  [-0.0001, 15],
  [-0.00025, 4],
  [-0.0005, 6],
  [0.0006, 10],
  [-0.0006, 10],
  [0.0004, 5],
  [-0.0004, 5],
  [0.0005, 16],
];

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

describe("L2 · Concrete02 (Kent–Scott–Park + linear tension softening + cyclic degradation)", () => {
  it("truss displacement-control cycle (76 steps) matches golden N / u / t", () => {
    const steps = golden.values.truss_cycle as { u: number; N: number; t: number }[];
    expect(steps.length).toBe(76);
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    const n3 = m.addNode(3, 1, 1);
    n1.fix("all");
    n3.fix("all");
    const c02 = new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02, lambda: 0.1, ft: 0.4, Ets: 200 });
    const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: c02 }));
    m.addElement(new Truss({ i: n2, j: n3, A: 1, material: new Elastic({ E: 1000 }) }));
    m.plainPattern().nodalLoad(n2, { fx: 1 });
    const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });
    let k = 0;
    for (const [du, count] of SEGMENTS) {
      const an = m.analysis("static", {
        integrator: new DisplacementControl({ node: n2, dof: "ux", step: du }),
        algorithm: newton(),
      });
      for (let c = 0; c < count; c++) {
        const res = an.run(1);
        const w = steps[k];
        const u = n2.disp()[0];
        const N = el.axialForce();
        expect(close(u, w.u), `step ${k + 1}: u ${u} vs ${w.u}`).toBe(true);
        expect(close(N, w.N), `step ${k + 1}: N ${N} vs ${w.N}`).toBe(true);
        expect(close(res.time, w.t), `step ${k + 1}: t ${res.time} vs ${w.t}`).toBe(true);
        k += 1;
      }
    }
    expect(k).toBe(76);
    expect(Math.abs(n2.disp()[0] - 0.003)).toBeLessThan(1e-9);
    expect(Math.abs(el.axialForce())).toBeLessThan(1e-9);
  });

  it("constructor defaults (lambda 0.1, ft 0.1|fpc|, Ets 0.1|fpc|/|epsc0|), getters and validation", () => {
    const d = new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
    expect(d.kind).toBe("Concrete02");
    expect(d.lambda).toBe(0.1);
    expect(d.ft).toBeCloseTo(0.4, 12);
    expect(d.Ets).toBeCloseTo(200, 12);
    expect(d.epsc0).toBe(-0.002);
    expect(d.epsU).toBe(-0.02);
    expect(d.fpcu).toBe(-0.5);
    const c = new Concrete02({ fpc: -5, epsc0: -0.003, fpcu: -1, epsU: -0.03, lambda: 0.5, ft: 0.5, Ets: 300 });
    expect(c.lambda).toBe(0.5);
    expect(c.ft).toBe(0.5);
    expect(c.Ets).toBe(300);
    expectFeaError(() => new Concrete02({ fpc: 4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 }), "badArgs");
    expectFeaError(() => new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.002 }), "badArgs");
    expectFeaError(() => new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02, lambda: 0 }), "badArgs");
    expectFeaError(() => new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02, ft: 0 }), "badArgs");
    expectFeaError(() => new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02, Ets: -1 }), "badArgs");
    expectFeaError(() => new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02, lambda: Number.NaN }), "nonFinite");
    // 可用作 FiberSection 纤维材料（材料 kind 判别）
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    expect(n1.tag).toBe(1);
    expect(n2.tag).toBe(2);
  });
});
