// SPDX-License-Identifier: MIT OR Apache-2.0
// L1 · Example 1.1 — fea.js JS 类 API 端到端（vitest / node，import "fea.js"）
// 对拍 tests/golden/L1_example1_1.json（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { Model, Elastic, Truss, LinearSeries } from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L1_example1_1.json"), "utf8"));
const V = golden.values;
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
  expect(err).toBeInstanceOf(Error);
}

function solveExample11(solver: string) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 144, 0);
  const n3 = m.addNode(3, 168, 0);
  const n4 = m.addNode(4, 72, 96);
  n1.fix("ux", "uy");
  n2.fix("ux", "uy");
  n3.fix("ux", "uy");

  const steel = new Elastic({ E: 3000 });
  const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
  const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 5, material: steel }));
  const e3 = m.addElement(new Truss({ i: n3, j: n4, A: 5, material: steel }));

  const p = m.plainPattern();
  p.nodalLoad(n4, { fx: 100, fy: -50 });

  const a = m.analysis("static", { solver });
  const res = a.run(1);
  expect(res.ok).toBe(true);
  expect(res.steps).toBe(1);
  expect(res.iterations).toEqual([1]);

  const u4 = n4.disp();
  expect(u4).toBeInstanceOf(Float64Array);
  return {
    u4: Array.from(u4),
    reactions: Array.from(m.reactions()),
    axial: [e1.axialForce(), e2.axialForce(), e3.axialForce()],
    e1Tag: e1.tag,
  };
}

describe("L1 · Example 1.1 (2D truss, ndm=2 ndf=2)", () => {
  const solvers = ["bandGeneral", "bandSPD", "fullGeneral", "profileSPD", "sparseGeneral", "sparseSYM"];
  const gR = [1, 2, 3].flatMap((n) => V.reactions[String(n)] as number[]);

  it.each(solvers)("solver %s matches golden (disp / reactions / axial)", (solver) => {
    const r = solveExample11(solver);
    for (let k = 0; k < 2; k++) expect(close(r.u4[k], V.nodeDisp["4"][k])).toBe(true);
    for (let k = 0; k < 6; k++) expect(close(r.reactions[k], gR[k])).toBe(true);
    for (let k = 0; k < 3; k++) expect(close(r.axial[k], V.eleAxialForce[String(k + 1)])).toBe(true);
    expect(r.e1Tag).toBe(1);
  });

  it("all solvers agree to 1e-12", () => {
    const ref = solveExample11(solvers[0]);
    for (const s of solvers.slice(1)) {
      const r = solveExample11(s);
      for (let k = 0; k < 2; k++) expect(Math.abs(r.u4[k] - ref.u4[k])).toBeLessThan(1e-12);
      for (let k = 0; k < 6; k++) expect(Math.abs(r.reactions[k] - ref.reactions[k])).toBeLessThan(1e-10);
      for (let k = 0; k < 3; k++) expect(Math.abs(r.axial[k] - ref.axial[k])).toBeLessThan(1e-10);
    }
  });

  it("equilibrium & analytic solution (K_red⁻¹ [100, −50])", () => {
    const { u4, reactions, axial } = solveExample11("bandSPD");
    let sx = 0,
      sy = 0;
    for (let k = 0; k < 6; k += 2) {
      sx += reactions[k];
      sy += reactions[k + 1];
    }
    expect(Math.abs(sx + 100)).toBeLessThan(1e-9);
    expect(Math.abs(sy - 50)).toBeLessThan(1e-9);
    expect(axial[0]).toBeGreaterThan(0); // 1 号杆受拉
    expect(axial[1]).toBeLessThan(0);
    expect(axial[2]).toBeLessThan(0);
    const k11 = 190.24271728019903,
      k12 = 4.757282719800955,
      k22 = 295.2427172801991;
    const det = k11 * k22 - k12 * k12;
    expect(Math.abs(u4[0] - (k22 * 100 + k12 * 50) / det)).toBeLessThan(1e-12);
    expect(Math.abs(u4[1] - (-k12 * 100 - k11 * 50) / det)).toBeLessThan(1e-12);
  });

  it("FeaError codes: badArgs / nonFinite / singular / unimplemented", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    expectFeaError(() => m.addNode(1, 5, 5), "badArgs"); // duplicate tag
    expectFeaError(() => m.addNode(3, NaN, 0), "nonFinite");
    expectFeaError(() => new Model({ ndm: NaN, ndf: 2 }), "nonFinite");
    expectFeaError(() => new Model({ ndm: 9, ndf: 2 }), "badArgs");
    expectFeaError(() => n1.fix(NaN), "nonFinite");
    expectFeaError(() => n1.fix(0), "badArgs");
    expectFeaError(() => new LinearSeries({ factor: NaN }), "nonFinite");
    expectFeaError(() => new Elastic({ E: NaN }), "nonFinite");
    expectFeaError(() => new Elastic({ E: 0 }), "badArgs");
    expectFeaError(() => new Elastic({ E: -5 }), "badArgs");
    expectFeaError(
      () => new Truss({ i: n1, j: n2, A: -1, material: new Elastic({ E: 1 }) }),
      "badArgs",
    );
    expectFeaError(() => n1.fix("bogus"), "badArgs");
    // M3-01：transient 已是合法分析类型（缺 dt → badArgs）；unimplemented 用仍未实现的选项演示
    expectFeaError(() => m.analysis("transient"), "badArgs");
    expectFeaError(() => m.analysis("static", { numberer: "rcm" } as any), "unimplemented");
    expectFeaError(() => m.analysis("static", { solver: "nope" }), "badArgs");
    expectFeaError(
      () => (m.analysis("static") as any).run(NaN),
      "nonFinite",
    );

    // 无约束 → singular
    const m2 = new Model({ ndm: 2, ndf: 2 });
    const a1 = m2.addNode(1, 0, 0);
    const a2 = m2.addNode(2, 1, 0);
    m2.addElement(new Truss({ i: a1, j: a2, A: 1, material: new Elastic({ E: 100 }) }));
    const pat = m2.plainPattern();
    pat.nodalLoad(a2, { fx: 1 });
    expectFeaError(() => m2.analysis("static").run(1), "singular");
  });

  it("LoadControl two steps: default Linear series → displacement doubles", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const a1 = m.addNode(1, 0, 0);
    const a2 = m.addNode(2, 2, 0);
    a1.fix("all");
    a2.fix("uy"); // 只放开 ux（杆沿 x，uy 无刚度）
    m.addElement(new Truss({ i: a1, j: a2, A: 1, material: new Elastic({ E: 100 }) }));
    const pat = m.plainPattern();
    pat.nodalLoad(a2, { fx: 50 });
    const an = m.analysis("static", { solver: "bandGeneral" });
    expect(an.run(1).iterations).toEqual([1]);
    const u1 = a2.disp()[0];
    expect(an.run(1).iterations).toEqual([1]);
    const u2 = a2.disp()[0];
    expect(Math.abs(u1 - (50 * 2) / 100)).toBeLessThan(1e-12);
    expect(Math.abs(u2 - 2 * u1)).toBeLessThan(1e-10);
  });
});
