// SPDX-License-Identifier: MIT OR Apache-2.0
// L2 · Steel01 杆 + Newton-Raphson — vitest，对拍 tests/golden/L2_steel01.json
// （oracle: openseespy 3.8.0；Steel01 10/1000/0.05，LoadControl 1.0 × 5 步，Newton + NormDispIncr 1e-10）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { Model, Truss, Steel01, NewtonRaphson, ModifiedNewton } from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L2_steel01.json"), "utf8"));
const rtol: number = golden.tolerance.rtol;
const atol: number = golden.tolerance.atol;
const close = (a: number, b: number) => Math.abs(a - b) <= atol + rtol * Math.max(Math.abs(a), Math.abs(b));
const steps: Array<{ time: number; ux: number; axial: number; iterations: number }> = golden.values.steps;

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

/** 单杆 1(0,0)–2(10,0)：A=1, Steel01(Fy=10,E=1000,b=0.05)，Fx=5 @ node 2 */
function build() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  n1.fix("ux", "uy");
  n2.fix("uy");
  const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 10, E: 1000, b: 0.05 }) }));
  m.plainPattern().nodalLoad(n2, { fx: 5 });
  return { m, n2, el };
}

describe("L2 · Steel01 + NewtonRaphson", () => {
  it("5 LoadControl steps match golden (ux / axial / iterations)", () => {
    const { m, n2, el } = build();
    const a = m.analysis("static", {
      solver: "bandGeneral",
      algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
    });
    for (let k = 0; k < steps.length; k++) {
      const res = a.run(1);
      const want = steps[k];
      expect(res.iterations, `step ${k + 1} iterations`).toEqual([want.iterations]);
      expect(close(n2.disp()[0], want.ux), `step ${k + 1}: ${n2.disp()[0]} vs ${want.ux}`).toBe(true);
      expect(close(el.axialForce(), want.axial), `step ${k + 1}: ${el.axialForce()} vs ${want.axial}`).toBe(true);
      expect(res.time).toBe(want.time);
    }
    // 解析：Yield @ u=0.1 (P=10)；之后 Et=50 → u = 0.1 + (P−10)/5 = [1.1, 2.1, 3.1]
    expect(Math.abs(n2.disp()[0] - 3.1)).toBeLessThan(1e-9);
  });

  it("NewtonRaphson defaults: tol = 1e-10, maxIter = 30", () => {
    const alg = new NewtonRaphson();
    expect(alg.tol).toBe(1e-10);
    expect(alg.maxIter).toBe(30);
    expect(alg.kind).toBe("NewtonRaphson");
    const mod = new ModifiedNewton();
    expect(mod.kind).toBe("ModifiedNewton");
    expect(mod.maxIter).toBe(30);
  });

  it("ModifiedNewton converges to the same solution (slower: linear rate 1−b)", () => {
    const { m, n2 } = build();
    const a = m.analysis("static", {
      algorithm: new ModifiedNewton({ tol: 1e-10, maxIter: 2000 }),
    });
    for (let k = 0; k < steps.length; k++) {
      const res = a.run(1);
      expect(res.ok).toBe(true);
      // 弹性步（1,2）与 Newton 一样 2 次；首个塑性步（3）线性收敛 → 远多于 Newton（~390 vs 3）；
      // 步 4/5 从屈服面塑性态出发，切线恒定 → 与 Newton 一样 2 次
      if (k < 2) expect(res.iterations).toEqual([2]);
      else if (k === 2) expect(res.iterations[0]).toBeGreaterThan(100);
      else expect(res.iterations).toEqual([2]);
    }
    expect(Math.abs(n2.disp()[0] - steps[4].ux)).toBeLessThan(1e-8);
  });

  it("non-convergence → FeaError(convergence) + rollback; retry with good algorithm works", () => {
    const { m, n2, el } = build();
    const bad = m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 1 }) });
    expectFeaError(() => bad.run(1), "convergence");
    expect(n2.disp()[0]).toBe(0);
    expect(el.axialForce()).toBe(0);

    const good = m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }) });
    const res = good.run(1);
    expect(res.iterations).toEqual([steps[0].iterations]);
    expect(Math.abs(n2.disp()[0] - steps[0].ux)).toBeLessThan(1e-12);
  });

  it("errors: Steel01 / Truss material / algorithm options", () => {
    expectFeaError(() => new Steel01({ Fy: 0, E: 1000, b: 0.05 }), "badArgs");
    expectFeaError(() => new Steel01({ Fy: 10, E: -1, b: 0.05 }), "badArgs");
    expectFeaError(() => new Steel01({ Fy: 10, E: 1000, b: 1 }), "badArgs");
    expectFeaError(() => new Steel01({ Fy: 10, E: 1000, b: -0.1 }), "badArgs");
    expectFeaError(() => new Steel01({ Fy: 10, E: 1000, b: NaN }), "nonFinite");
    expectFeaError(() => new NewtonRaphson({ tol: 0 }), "badArgs");
    expectFeaError(() => new NewtonRaphson({ tol: NaN }), "nonFinite");
    expectFeaError(() => new NewtonRaphson({ maxIter: 0 }), "badArgs");
    expectFeaError(() => new NewtonRaphson({ maxIter: 1.5 }), "badArgs");
    expectFeaError(() => new NewtonRaphson({ maxIter: Infinity }), "nonFinite");

    const { m } = build();
    expectFeaError(() => m.analysis("static", { algorithm: { kind: "KrylovNewton" } } as any), "unimplemented");
    expectFeaError(() => m.analysis("static", { algorithm: { kind: "Bogus" } } as any), "badArgs");

    const m2 = new Model({ ndm: 2, ndf: 2 });
    const a = m2.addNode(1, 0, 0);
    const b = m2.addNode(2, 1, 0);
    expectFeaError(() => new Truss({ i: a, j: b, A: 1, material: { kind: "Bogus" } as any }), "badArgs");
    expectFeaError(() => new Truss({ i: a, j: b, A: 1, material: { E: 1 } as any }), "badArgs"); // 无 kind
  });
});
