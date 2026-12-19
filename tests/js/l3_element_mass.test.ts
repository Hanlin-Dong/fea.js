// SPDX-License-Identifier: MIT OR Apache-2.0
// L3 · 单元质量（M3-02）—— Truss / ElasticBeamColumn2D 的集中 / 一致质量矩阵。
// 对拍 tests/golden/L3_element_mass.json（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Elastic,
  Truss,
  ElasticBeamColumn2D,
  ConstantSeries,
  Newmark,
  Linear,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L3_element_mass.json"), "utf8"));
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

type N2 = { disp(): Float64Array; vel(): Float64Array; accel(): Float64Array };

function buildTruss(consistent: boolean, A = 1) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  m.addElement(new Truss({ i: n1, j: n2, A, material: new Elastic({ E: 100 }), rho: 0.02, consistent }));
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 1 });
  return { m, n2 };
}

function buildBeam(consistent: boolean, xj: number, yj: number, A = 1) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, xj, yj);
  n1.fix("all");
  m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A, E: 100, I: 0.01, rho: 0.02, consistent }));
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: 1 });
  return { m, n2 };
}

function checkCase(m: any, n2: N2, ndf: number, key: string) {
  const g = golden.values[key];
  const a = m.analysis("transient", { dt: g.dt, integrator: new Newmark(), algorithm: new Linear() });
  for (let k = 0; k < g.r.length; k++) {
    const res = a.run(1);
    expect(close(res.time, g.t[k])).toBe(true);
    const u = n2.disp();
    const v = n2.vel();
    const acc = n2.accel();
    for (let d = 0; d < ndf; d++) {
      expect(close(u[d], g.r[k][3 * d]), `${key} step ${k + 1} dof ${d} u: ${u[d]} vs ${g.r[k][3 * d]}`).toBe(true);
      expect(close(v[d], g.r[k][3 * d + 1]), `${key} step ${k + 1} dof ${d} v`).toBe(true);
      expect(close(acc[d], g.r[k][3 * d + 2]), `${key} step ${k + 1} dof ${d} a`).toBe(true);
    }
  }
}

describe("L3 · element mass (Truss / ElasticBeamColumn2D rho + consistent)", () => {
  it("truss lumped mass: matches golden; first step closed form u1 = 1/116", () => {
    const { m, n2 } = buildTruss(false);
    checkCase(m, n2, 2, "truss_lumped");
    expect(Math.abs(golden.values.truss_lumped.r[0][0] - 1 / 116)).toBeLessThan(1e-15);
  });

  it("truss consistent mass: matches golden; first step u1 = 1/(100 + 1600·m/3)", () => {
    const { m, n2 } = buildTruss(true);
    checkCase(m, n2, 2, "truss_consistent");
    expect(Math.abs(golden.values.truss_consistent.r[0][0] - 1 / (100 + (1600 * 0.02) / 3))).toBeLessThan(1e-15);
  });

  it("rho is mass density: A=2 doubles m = rho·A·L (golden truss_consistent_a2)", () => {
    const { m, n2 } = buildTruss(true, 2);
    checkCase(m, n2, 2, "truss_consistent_a2");
    // K = EA/L = 200，M22 = m/3 = 0.04/3 → u1 = 1/(200 + 1600·0.04/3)
    expect(Math.abs(golden.values.truss_consistent_a2.r[0][0] - 1 / (200 + (1600 * 0.04) / 3))).toBeLessThan(1e-15);
  });

  it("beam2d lumped / consistent / consistent inclined: match golden", () => {
    {
      const { m, n2 } = buildBeam(false, 1, 0);
      checkCase(m, n2, 3, "beam2d_lumped");
      // 集中质量首步闭式：uy = 1/19, rz = 3/38
      expect(close(golden.values.beam2d_lumped.r[0][3], 1 / 19)).toBe(true);
      expect(close(golden.values.beam2d_lumped.r[0][6], 3 / 38)).toBe(true);
    }
    {
      const { m, n2 } = buildBeam(false, 1, 0, 2);
      checkCase(m, n2, 3, "beam2d_lumped_a2");
      // A=2 集中：m = 0.04 → uy = 1/35，rz = 3/70
      expect(close(golden.values.beam2d_lumped_a2.r[0][3], 1 / 35)).toBe(true);
      expect(close(golden.values.beam2d_lumped_a2.r[0][6], 3 / 70)).toBe(true);
    }
    {
      const { m, n2 } = buildBeam(true, 1, 0);
      checkCase(m, n2, 3, "beam2d_consistent");
    }
    {
      const { m, n2 } = buildBeam(true, 3, 4);
      checkCase(m, n2, 3, "beam2d_consistent_inclined");
    }
  });

  it("mass option contract: rho / consistent / unknown keys / getters", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    const mat = () => new Elastic({ E: 100 });
    const t0 = new Truss({ i: n1, j: n2, A: 1, material: mat() });
    expect(t0.rho).toBe(0);
    expect(t0.consistent).toBe(false);
    const t1 = new Truss({ i: n1, j: n2, A: 1, material: mat(), rho: 0.5, consistent: true });
    expect(t1.rho).toBe(0.5);
    expect(t1.consistent).toBe(true);
    expectFeaError(() => new Truss({ i: n1, j: n2, A: 1, material: mat(), rho: -1 }), "badArgs");
    expectFeaError(() => new Truss({ i: n1, j: n2, A: 1, material: mat(), rho: Number.NaN }), "nonFinite");
    expectFeaError(() => new Truss({ i: n1, j: n2, A: 1, material: mat(), consistent: 1 } as any), "badArgs");
    expectFeaError(() => new Truss({ i: n1, j: n2, A: 1, material: mat(), bogus: 1 } as any), "badArgs");
    expectFeaError(() => new Truss(null as any), "badArgs");

    const bm = new Model({ ndm: 2, ndf: 3 });
    const b1 = bm.addNode(1, 0, 0);
    const b2 = bm.addNode(2, 1, 0);
    const e0 = new ElasticBeamColumn2D({ i: b1, j: b2, A: 1, E: 100, I: 0.01 });
    expect(e0.rho).toBe(0);
    expect(e0.consistent).toBe(false);
    expectFeaError(() => new ElasticBeamColumn2D({ i: b1, j: b2, A: 1, E: 100, I: 0.01, rho: -0.1 }), "badArgs");
    expectFeaError(
      () => new ElasticBeamColumn2D({ i: b1, j: b2, A: 1, E: 100, I: 0.01, consistent: "yes" } as any),
      "badArgs",
    );
    expectFeaError(
      () => new ElasticBeamColumn2D({ i: b1, j: b2, A: 1, E: 100, I: 0.01, bogus: 1 } as any),
      "badArgs",
    );
  });
});
