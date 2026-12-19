// SPDX-License-Identifier: MIT OR Apache-2.0
// L3 · 时程分析核心（M3-01）—— Newmark(0.5, 0.25) + 对角节点质量 + Rayleigh(αM)。
// 对拍 tests/golden/L3_newmark.json（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Elastic,
  Truss,
  ConstantSeries,
  LinearSeries,
  Newmark,
  NewtonRaphson,
  Linear,
  LoadControl,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L3_newmark.json"), "utf8"));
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

describe("L3 · Newmark transient core (mass + Rayleigh αM + Newmark)", () => {
  it("point mass, Constant force: u / v / a / time match golden", () => {
    const g = golden.values.point_mass;
    const m = new Model({ ndm: 1, ndf: 1 });
    const n1 = m.addNode(1, 0);
    const n2 = m.addNode(2, 0);
    n1.fix("all");
    n2.mass({ ux: 2 });
    m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 10 });
    const a = m.analysis("transient", { dt: g.dt, integrator: new Newmark() });
    for (let k = 0; k < g.u.length; k++) {
      const res = a.run(1);
      expect(close(res.time, g.t[k])).toBe(true);
      expect(close(n2.disp()[0], g.u[k]), `step ${k + 1} u`).toBe(true);
      expect(close(n2.vel()[0], g.v[k]), `step ${k + 1} v`).toBe(true);
      expect(close(n2.accel()[0], g.a[k]), `step ${k + 1} a`).toBe(true);
    }
    // 解析：a = F/m = 5（每步）；末步 u = 2.2625
    expect(Math.abs(n2.accel()[0] - 5)).toBeLessThan(1e-9);
    expect(Math.abs(n2.disp()[0] - 2.2625)).toBeLessThan(1e-9);
  });

  it("point mass, Linear series: load = 10·t → matches golden", () => {
    const g = golden.values.point_mass_linear;
    const m = new Model({ ndm: 1, ndf: 1 });
    const n1 = m.addNode(1, 0);
    const n2 = m.addNode(2, 0);
    n1.fix("all");
    n2.mass({ ux: 2 });
    m.plainPattern(new LinearSeries()).nodalLoad(n2, { fx: 10 });
    const a = m.analysis("transient", { dt: g.dt, integrator: new Newmark({ gamma: 0.5, beta: 0.25 }) });
    for (let k = 0; k < g.u.length; k++) {
      a.run(1);
      expect(close(n2.disp()[0], g.u[k])).toBe(true);
      expect(close(n2.vel()[0], g.v[k])).toBe(true);
      expect(close(n2.accel()[0], g.a[k])).toBe(true);
    }
    expect(close(n2.accel()[0], 0.5 * g.u.length)).toBe(true); // 末步 a = 10·(t)/2 = 5
  });

  it("SDOF truss with Rayleigh αM: matches golden; NewtonRaphson agrees with Linear", () => {
    const g = golden.values.sdof_rayleigh;
    const build = () => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 1, 0);
      n1.fix("all");
      n2.fix("uy");
      n2.mass({ ux: 1 });
      m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
      m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 1 });
      m.rayleigh({ alphaM: 0.2 });
      return { m, n2 };
    };
    {
      const { m, n2 } = build();
      const a = m.analysis("transient", { dt: g.dt, algorithm: new Linear() });
      expect(a.run(1).iterations).toEqual([1]);
      // 第 1 步：C = αM·M = 0.2 → K_eff = 100 + 1600 + 40·0.2 = 1708 → u1 = 1/1708
      expect(close(n2.disp()[0], g.u[0])).toBe(true);
      expect(Math.abs(n2.disp()[0] - 1 / 1708)).toBeLessThan(1e-15);
    }
    {
      // NewtonRaphson 迭代（线性问题 2 次迭代收敛）——数值与 golden 一致
      const { m, n2 } = build();
      const a = m.analysis("transient", {
        dt: g.dt,
        algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
      });
      for (let k = 1; k <= 30; k++) {
        const res = a.run(1);
        expect(res.iterations[0]).toBeGreaterThanOrEqual(1);
      }
      expect(close(n2.disp()[0], g.u[29])).toBe(true);
      expect(close(n2.vel()[0], g.v[29])).toBe(true);
      expect(close(n2.accel()[0], g.a[29])).toBe(true);
    }
  });

  it("βK damping enters K_eff (closed-form first step: u1 = 1/1788)", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 2);
    const n2 = m.addNode(2, 1, 2);
    n1.fix("all");
    n2.fix("uy");
    n2.mass({ ux: 1 });
    m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
    m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 1 });
    m.rayleigh({ alphaM: 0.2, betaK: 0.02 });
    const a = m.analysis("transient", { dt: 0.05 });
    a.run(1);
    expect(Math.abs(n2.disp()[0] - 1 / 1788)).toBeLessThan(1e-15);
  });

  it("transient failure rolls back disp / vel / accel / time", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    n2.mass({ ux: 1 });
    m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
    m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 1 });
    const ok = m.analysis("transient", { dt: 0.05 });
    const r0 = ok.run(2);
    expect(Math.abs(r0.time - 0.1)).toBeLessThan(1e-12);
    const u0 = Array.from(n2.disp());
    const v0 = Array.from(n2.vel());
    const a0 = Array.from(n2.accel());
    expect(Math.abs(u0[0])).toBeGreaterThan(1e-9);
    expect(Math.abs(v0[0])).toBeGreaterThan(1e-9);
    expect(Math.abs(a0[0])).toBeGreaterThan(1e-9);

    const bad = m.analysis("transient", { dt: 0.05, algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 1 }) });
    expectFeaError(() => bad.run(1), "convergence");
    expect(Array.from(n2.disp())).toEqual(u0);
    expect(Array.from(n2.vel())).toEqual(v0);
    expect(Array.from(n2.accel())).toEqual(a0);

    // 失败后继续：正常 Newton 多迭代可推进
    const again = m.analysis("transient", { dt: 0.05, algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }) });
    const r = again.run(1);
    expect(r.steps).toBe(1);
    expect(Math.abs(r.time - 0.15)).toBeLessThan(1e-12);
    expect(Array.from(n2.disp())).not.toEqual(u0);
  });

  it("validation & error contracts", () => {
    const m = new Model({ ndm: 1, ndf: 1 });
    const n1 = m.addNode(1, 0);
    const n2 = m.addNode(2, 0);
    n1.fix("all");
    // Newmark 构造
    const d = new Newmark();
    expect([d.gamma, d.beta, d.kind]).toEqual([0.5, 0.25, "Newmark"]);
    const c = new Newmark({ gamma: 0.6, beta: 0.3025 });
    expect([c.gamma, c.beta]).toEqual([0.6, 0.3025]);
    expectFeaError(() => new Newmark({ beta: 0 }), "badArgs");
    expectFeaError(() => new Newmark({ beta: -1 }), "badArgs");
    expectFeaError(() => new Newmark({ gamma: -0.1 }), "badArgs");
    expectFeaError(() => new Newmark({ gamma: Number.NaN }), "nonFinite");
    expectFeaError(() => new Newmark({ beta: Number.POSITIVE_INFINITY }), "nonFinite");
    expectFeaError(() => new Newmark({ bogus: 1 } as any), "badArgs");
    expectFeaError(() => new Newmark({ bogus: undefined } as any), "badArgs");
    expectFeaError(() => new Newmark(3 as any), "badArgs");
    expectFeaError(() => new Newmark(null as any), "badArgs");
    // analysis("transient") 校验
    expectFeaError(() => m.analysis("transient", { dt: 0 } as any), "badArgs");
    expectFeaError(() => m.analysis("transient", { dt: -0.1 } as any), "badArgs");
    expectFeaError(() => m.analysis("transient", { dt: Number.NaN } as any), "nonFinite");
    expectFeaError(() => m.analysis("transient", { dt: "0.1" } as any), "badArgs");
    expectFeaError(() => m.analysis("transient" as any, undefined as any), "badArgs");
    expectFeaError(() => m.analysis("transient", { dt: 0.1, integrator: new LoadControl() } as any), "badArgs");
    expectFeaError(() => m.analysis("static", { integrator: new Newmark() } as any), "badArgs");
    expectFeaError(() => m.analysis("static", { bogus: 1 } as any), "badArgs");
    expectFeaError(() => m.analysis("static", { dt: 0.1 } as any), "badArgs");
    expectFeaError(() => m.analysis("transient", { dt: 0.1, bogus: 1 } as any), "badArgs");
    expectFeaError(() => m.analysis("transient", { dt: 0.1, bogus: undefined } as any), "badArgs");
    expectFeaError(() => m.analysis("model" as any), "unimplemented");
    expectFeaError(() => m.analysis("transient", { dt: 0.1, integrator: { kind: "HHT", alpha: 0.6 } } as any), "unimplemented");
    // 质量 / Rayleigh 校验
    expectFeaError(() => n2.mass({ ux: -1 }), "badArgs");
    expectFeaError(() => n2.mass({ ux: Number.NaN }), "nonFinite");
    expectFeaError(() => n2.mass({ bogus: 1 } as any), "badArgs");
    n2.mass({ ux: 3 });
    expectFeaError(() => m.rayleigh({ alphaM: -0.1 }), "badArgs");
    expectFeaError(() => m.rayleigh({ betaK: Number.NaN }), "nonFinite");
    expectFeaError(() => m.rayleigh({ betaKinit: 0.01 }), "unimplemented");
    expectFeaError(() => m.rayleigh({ bogus: 1 } as any), "badArgs");
    expectFeaError(() => m.rayleigh({ bogus: undefined } as any), "badArgs");
    expectFeaError(() => (m as any).rayleigh(3), "badArgs");
    expectFeaError(() => (m as any).rayleigh(), "badArgs");
    expectFeaError(() => (n2 as any).mass(3), "badArgs");
    expectFeaError(() => (n2 as any).mass(true), "badArgs");
    m.rayleigh({ alphaM: 0.1, betaK: 0.01 });
    // 约束不足 / 无质量无刚度 → singular（新模型：节点 2 自由但无质量）
    const m2 = new Model({ ndm: 1, ndf: 1 });
    m2.addNode(1, 0).fix("all");
    m2.addNode(2, 0);
    expectFeaError(() => m2.analysis("transient", { dt: 0.1 }).run(1), "singular");
  });
});
