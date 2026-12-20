// SPDX-License-Identifier: MIT OR Apache-2.0
// L3 · 单元质量补全（M3-07）—— ElasticBeamColumn3D / DispBeamColumn2D / ForceBeamColumn2D 的 rho / consistent。
// 对拍 tests/golden/L3_element_mass_completion.json（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Elastic,
  ElasticBeamColumn2D,
  ElasticBeamColumn3D,
  Linear3D,
  DispBeamColumn2D,
  ForceBeamColumn2D,
  FiberSection,
  StraightLayer,
  Legendre,
  Lobatto,
  ConstantSeries,
  Newmark,
  Linear,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L3_element_mass_completion.json"), "utf8"));
const rtol: number = golden.tolerance.rtol;
const atol: number = golden.tolerance.atol;
const close = (a: number, b: number) => Math.abs(a - b) <= atol + rtol * Math.max(Math.abs(a), Math.abs(b));

const RHO = 0.02;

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

type N = { disp(): Float64Array; vel(): Float64Array; accel(): Float64Array };

function checkCase(m: any, n2: N, ndf: number, key: string) {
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

function fiberSection() {
  // 2 纤维 y=±1, A=1, E=1000 → ΣA=2，EA=EI=2000（与 oracle 一致）
  return new FiberSection({
    layers: [
      new StraightLayer({ n: 1, area: 1, y: 1, z: 0, material: new Elastic({ E: 1000 }) }),
      new StraightLayer({ n: 1, area: 1, y: -1, z: 0, material: new Elastic({ E: 1000 }) }),
    ],
  });
}

function buildBeam3D(
  consistent: boolean,
  j2: [number, number, number],
  vecxz: [number, number, number],
  load: Record<string, number>,
) {
  const m = new Model({ ndm: 3, ndf: 6 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, j2[0], j2[1], j2[2]);
  n1.fix("all");
  m.addElement(
    new ElasticBeamColumn3D({
      i: n1,
      j: n2,
      A: 2,
      E: 100,
      G: 50,
      J: 1,
      Iy: 2,
      Iz: 3,
      transform: new Linear3D({ vecxz }),
      rho: RHO,
      consistent,
    }),
  );
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, load);
  return { m, n2 };
}

function buildFiber(kind: "disp" | "force", consistent: boolean, rho: number | null = RHO) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 5, 0);
  n1.fix("all");
  const opts: any = { i: n1, j: n2, section: fiberSection(), consistent };
  if (rho !== null) opts.rho = rho;
  if (kind === "disp") {
    m.addElement(new DispBeamColumn2D({ ...opts, integration: new Legendre({ points: 3 }) }));
  } else {
    m.addElement(new ForceBeamColumn2D({ ...opts, integration: new Lobatto({ points: 3 }) }));
  }
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: 1 });
  return { m, n2 };
}

function buildEb2d(consistent: boolean, rho: number) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 5, 0);
  n1.fix("all");
  m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 2, E: 1000, I: 2, rho, consistent }));
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: 1 });
  return { m, n2 };
}

function expectSameCOO(a: any, b: any, what: string) {
  expect(a.n, `${what} n`).toBe(b.n);
  expect(a.values.length, `${what} nnz`).toBe(b.values.length);
  for (let i = 0; i < a.values.length; i++) {
    expect(a.rowIndices[i], `${what} row[${i}]`).toBe(b.rowIndices[i]);
    expect(a.colIndices[i], `${what} col[${i}]`).toBe(b.colIndices[i]);
    expect(Math.abs(a.values[i] - b.values[i]), `${what} val[${i}]`).toBeLessThan(1e-12);
  }
}

describe("L3 · element mass completion (EB3D / DispBeamColumn2D / ForceBeamColumn2D rho + consistent)", () => {
  it("beam3d lumped / consistent / fz / inclined match golden", () => {
    {
      const { m, n2 } = buildBeam3D(false, [5, 0, 0], [0, 0, 1], { fy: 1 });
      checkCase(m, n2, 6, "beam3d_lumped");
    }
    {
      const { m, n2 } = buildBeam3D(true, [5, 0, 0], [0, 0, 1], { fy: 1 });
      checkCase(m, n2, 6, "beam3d_consistent");
    }
    {
      const { m, n2 } = buildBeam3D(true, [5, 0, 0], [0, 0, 1], { fz: 1 });
      checkCase(m, n2, 6, "beam3d_consistent_fz");
    }
    {
      const { m, n2 } = buildBeam3D(true, [3, 4, 5], [1, 2, 3], { fy: 1 });
      checkCase(m, n2, 6, "beam3d_consistent_inclined");
    }
  });

  it("fiber beam (Disp / Force) mass matches golden", () => {
    {
      const { m, n2 } = buildFiber("disp", false);
      checkCase(m, n2, 3, "disp_beam2d_lumped");
    }
    {
      const { m, n2 } = buildFiber("disp", true);
      checkCase(m, n2, 3, "disp_beam2d_consistent");
    }
    {
      const { m, n2 } = buildFiber("force", false);
      checkCase(m, n2, 3, "force_beam2d_lumped");
    }
  });

  it("fiber beam massMatrix() equals equivalent ElasticBeamColumn2D (rho·A·L, lumped & consistent)", () => {
    for (const consistent of [false, true]) {
      for (const kind of ["disp", "force"] as const) {
        const { m: mf } = buildFiber(kind, consistent);
        const { m: me } = buildEb2d(consistent, RHO);
        expectSameCOO(mf.massMatrix(), me.massMatrix(), `${kind} consistent=${consistent}`);
      }
    }
  });

  it("ElasticBeamColumn3D option contract: rho / consistent / unknown keys / getters", () => {
    const m = new Model({ ndm: 3, ndf: 6 });
    const n1 = m.addNode(1, 0, 0, 0);
    const n2 = m.addNode(2, 5, 0, 0);
    const base = { i: n1, j: n2, A: 2, E: 100, G: 50, J: 1, Iy: 2, Iz: 3 };
    const e0 = new ElasticBeamColumn3D(base);
    expect(e0.rho).toBe(0);
    expect(e0.consistent).toBe(false);
    const e1 = new ElasticBeamColumn3D({ ...base, rho: 0.02, consistent: true });
    expect(e1.rho).toBe(0.02);
    expect(e1.consistent).toBe(true);
    expectFeaError(() => new ElasticBeamColumn3D({ ...base, rho: -1 }), "badArgs");
    expectFeaError(() => new ElasticBeamColumn3D({ ...base, rho: Number.NaN }), "nonFinite");
    expectFeaError(() => new ElasticBeamColumn3D({ ...base, rho: Number.POSITIVE_INFINITY }), "nonFinite");
    expectFeaError(() => new ElasticBeamColumn3D({ ...base, consistent: "yes" } as any), "badArgs");
    expectFeaError(() => new ElasticBeamColumn3D({ ...base, bogus: 1 } as any), "badArgs");
    expectFeaError(() => new ElasticBeamColumn3D(null as any), "badArgs");
  });

  it("DispBeamColumn2D / ForceBeamColumn2D option contract: rho / consistent validation at addElement", () => {
    const n1 = new Model({ ndm: 2, ndf: 3 });
    const a1 = n1.addNode(1, 0, 0);
    const a2 = n1.addNode(2, 5, 0);
    const sec = () => fiberSection();
    // 未知键在构造器阶段拒绝
    expectFeaError(() => new DispBeamColumn2D({ i: a1, j: a2, section: sec(), bogus: 1 } as any), "badArgs");
    expectFeaError(() => new ForceBeamColumn2D({ i: a1, j: a2, section: sec(), bogus: 1 } as any), "badArgs");
    // 非对象
    expectFeaError(() => new DispBeamColumn2D(null as any), "badArgs");
    expectFeaError(() => new ForceBeamColumn2D(42 as any), "badArgs");

    const mk = () => {
      const m = new Model({ ndm: 2, ndf: 3 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 5, 0);
      n1.fix("all");
      return { m, n1, n2 };
    };
    const cases: Array<[string, (m: any, i: any, j: any, opts: any) => void]> = [
      [
        "DispBeamColumn2D",
        (m, i, j, opts) =>
          m.addElement(new DispBeamColumn2D({ i, j, section: fiberSection(), integration: new Legendre({ points: 3 }), ...opts })),
      ],
      [
        "ForceBeamColumn2D",
        (m, i, j, opts) =>
          m.addElement(new ForceBeamColumn2D({ i, j, section: fiberSection(), integration: new Lobatto({ points: 3 }), ...opts })),
      ],
    ];
    for (const [name, add] of cases) {
      {
        const { m, n1: i, n2: j } = mk();
        expectFeaError(() => add(m, i, j, { rho: -1 }), "badArgs");
      }
      {
        const { m, n1: i, n2: j } = mk();
        expectFeaError(() => add(m, i, j, { rho: Number.NaN }), "nonFinite");
      }
      {
        const { m, n1: i, n2: j } = mk();
        expectFeaError(() => add(m, i, j, { rho: 0.02, consistent: "yes" }), "badArgs");
      }
      {
        const { m, n1: i, n2: j } = mk();
        // 合法构造 + 添加
        expect(() => add(m, i, j, { rho: 0.02, consistent: true })).not.toThrow();
        expect(m.massMatrix().values.length, `${name} mass nonzero`).toBeGreaterThan(0);
      }
    }
  });

  it("rho: 0 is equivalent to massless (EB3D / Disp / Force / EB2D)", () => {
    const dt = 0.05;
    const nm = new Newmark();
    const run10 = (m: any, n2: N) => {
      const a = m.analysis("transient", { dt, integrator: nm, algorithm: new Linear() });
      a.run(10);
      return Array.from(n2.disp());
    };
    // EB3D：省略 rho vs rho: 0
    const mk3 = (opts: any) => {
      const m = new Model({ ndm: 3, ndf: 6 });
      const n1 = m.addNode(1, 0, 0, 0);
      const n2 = m.addNode(2, 5, 0, 0);
      n1.fix("all");
      m.addElement(new ElasticBeamColumn3D({ i: n1, j: n2, A: 2, E: 100, G: 50, J: 1, Iy: 2, Iz: 3, ...opts }));
      m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: 1 });
      return { m, n2 };
    };
    {
      const { m, n2 } = mk3({});
      expect(m.massMatrix().values.length).toBe(0);
      const u0 = run10(m, n2);
      const { m: m2, n2: n22 } = mk3({ rho: 0, consistent: true });
      expect(m2.massMatrix().values.length).toBe(0);
      const u1 = run10(m2, n22);
      for (let d = 0; d < 6; d++) expect(Math.abs(u0[d] - u1[d])).toBeLessThan(1e-14);
    }
    // Disp / Force：省略 rho vs rho: 0
    for (const kind of ["disp", "force"] as const) {
      const { m, n2 } = buildFiber(kind, false, null);
      expect(m.massMatrix().values.length).toBe(0);
      const u0 = run10(m, n2);
      const { m: m2, n2: n22 } = buildFiber(kind, true, 0);
      expect(m2.massMatrix().values.length).toBe(0);
      const u1 = run10(m2, n22);
      for (let d = 0; d < 3; d++) expect(Math.abs(u0[d] - u1[d])).toBeLessThan(1e-14);
    }
    // rho > 0 必须改变响应（对拍 golden 之外的额外 sanity）
    {
      const { m, n2 } = buildFiber("disp", false, RHO);
      const u_mass = run10(m, n2);
      const { m: m0, n2: n02 } = buildFiber("disp", false, 0);
      const u_zero = run10(m0, n02);
      expect(Math.abs(u_mass[1] - u_zero[1])).toBeGreaterThan(1e-6);
    }
  });
});
