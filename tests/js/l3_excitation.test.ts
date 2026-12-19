// SPDX-License-Identifier: MIT OR Apache-2.0
// L3 · 地震动激励与时程序列 / loadConst / setTime（M3-03）。
// 对拍 tests/golden/L3_excitation.json（oracle: openseespy 3.8.0）。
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
  LinearSeries,
  Path,
  Trig,
  Newmark,
  NewtonRaphson,
  Linear,
  LoadControl,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L3_excitation.json"), "utf8"));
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

function sdof() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  return { m, n2 };
}

function checkTransient(m: any, n2: any, ndf: number, key: string) {
  const g = golden.values[key];
  const a = m.analysis("transient", { dt: g.dt, integrator: new Newmark(), algorithm: new Linear() });
  for (let k = 0; k < g.r.length; k++) {
    const res = a.run(1);
    expect(close(res.time, g.t[k]), `${key} step ${k + 1} time`).toBe(true);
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

describe("L3 · UniformExcitation + Path / Trig + loadConst / setTime (M3-03)", () => {
  it("SDOF UniformExcitation with Path series: matches golden; u1 = −1/850", () => {
    const { m, n2 } = sdof();
    n2.mass({ ux: 1 });
    m.uniformExcitation({
      direction: "ux",
      series: new Path({ dt: 0.05, values: [0, 1, 2, 1, 0, -1], factor: 2 }),
    });
    checkTransient(m, n2, 2, "sdof_path");
    expect(Math.abs(golden.values.sdof_path.r[0][0] + 1 / 850)).toBeLessThan(1e-15);
  });

  it("SDOF UniformExcitation with Trig series (shift + zeroShift): matches golden", () => {
    const { m, n2 } = sdof();
    n2.mass({ ux: 1 });
    m.uniformExcitation({
      direction: 1,
      series: new Trig({ tStart: 0, tEnd: 0.5, period: 0.4, factor: 2, shift: 0.3, zeroShift: 0.5 }),
    });
    checkTransient(m, n2, 2, "sdof_trig");
  });

  it("beam with nodal mass (dir 2) matches golden", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.mass({ uy: 0.1 });
    m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 100, I: 0.01 }));
    m.uniformExcitation({
      direction: "uy",
      series: new Path({ dt: 0.05, values: new Array(50).fill(1) }),
    });
    checkTransient(m, n2, 3, "beam_nodal_dir2");
  });

  it("truss element mass (A=2, rho=0.02) under dir 1 matches golden; u1 = −0.02/232", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    m.addElement(new Truss({ i: n1, j: n2, A: 2, material: new Elastic({ E: 100 }), rho: 0.02 }));
    m.uniformExcitation({
      direction: "ux",
      series: new Path({ dt: 0.05, values: Array.from({ length: 50 }, () => 1) }),
    });
    checkTransient(m, n2, 2, "truss_elem_dir1");
    expect(close(golden.values.truss_elem_dir1.r[0][0], -0.02 / 232)).toBe(true);
  });

  it("loadConst({ time }) freezes the load factor and resets time: matches golden", () => {
    const { m, n2 } = sdof();
    m.plainPattern(new LinearSeries()).nodalLoad(n2, { fx: 1 });
    const a = m.analysis("static", { integrator: new LoadControl({ stepSize: 0.5 }), algorithm: new Linear() });
    const g = golden.values.static_loadconst;
    for (let k = 0; k < 2; k++) {
      const res = a.run(1);
      expect(close(res.time, g.t[k]), `t[${k}]`).toBe(true);
      expect(close(100 * n2.disp()[0], g.f[k]), `f[${k}]`).toBe(true);
    }
    m.loadConst({ time: 0 });
    for (let k = 2; k < 4; k++) {
      const res = a.run(1);
      expect(close(res.time, g.t[k]), `t[${k}]`).toBe(true);
      expect(close(100 * n2.disp()[0], g.f[k]), `f[${k}]`).toBe(true);
    }
  });

  it("setTime(t) only changes time: matches golden", () => {
    const { m, n2 } = sdof();
    m.plainPattern(new LinearSeries()).nodalLoad(n2, { fx: 1 });
    const a = m.analysis("static", { integrator: new LoadControl({ stepSize: 0.5 }), algorithm: new Linear() });
    const g = golden.values.static_settime;
    let res = a.run(1);
    expect(close(res.time, g.t[0])).toBe(true);
    expect(close(100 * n2.disp()[0], g.f[0])).toBe(true);
    m.setTime(2.0);
    res = a.run(1);
    expect(close(res.time, g.t[1])).toBe(true);
    expect(close(100 * n2.disp()[0], g.f[1])).toBe(true);
  });

  it("loadConst freezes only existing patterns; multiple excitations + Rayleigh + NewtonRaphson agree", () => {
    // (1) loadConst 之后再新增的 Plain 模式不冻结
    {
      const { m, n2 } = sdof();
      m.plainPattern(new LinearSeries()).nodalLoad(n2, { fx: 1 });
      const a = m.analysis("static", { integrator: new LoadControl({ stepSize: 0.5 }), algorithm: new Linear() });
      a.run(2); // t=1, f=1
      m.loadConst(); // 冻结 p0 @ t=1（time 仍 1）
      m.plainPattern(new LinearSeries()).nodalLoad(n2, { fx: 1 });
      const res = a.run(1); // t=1.5：p0 f=1（冻结）+ p1 f=1.5 → u = 0.025
      expect(close(res.time, 1.5)).toBe(true);
      expect(close(n2.disp()[0], 0.025)).toBe(true);
    }
    // (2) 多激励叠加 + Rayleigh：NewtonRaphson 与 Linear 一致；阻尼改变结果
    const build = (damped: boolean) => {
      const { m, n2 } = sdof();
      n2.mass({ ux: 1 });
      if (damped) m.rayleigh({ alphaM: 0.2, betaK: 0.01 });
      m.uniformExcitation({
        direction: "ux",
        series: new Path({ dt: 0.05, values: [0, 1, 2, 1, 0, -1], factor: 2 }),
      });
      m.uniformExcitation({ direction: "ux", series: new ConstantSeries({ factor: 0.25 }) });
      return { m, n2 };
    };
    {
      const A = build(true);
      const a = A.m.analysis("transient", { dt: 0.05, algorithm: new Linear() });
      a.run(5);
      const ua = A.n2.disp()[0];
      const B = build(true);
      const b = B.m.analysis("transient", { dt: 0.05, algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }) });
      b.run(5);
      const ub = B.n2.disp()[0];
      expect(Math.abs(ua - ub)).toBeLessThan(1e-10);
      const C = build(false);
      const c = C.m.analysis("transient", { dt: 0.05, algorithm: new Linear() });
      c.run(5);
      expect(Math.abs(C.n2.disp()[0] - ua)).toBeGreaterThan(1e-6);
    }
  });

  it("option contract: Path / Trig / uniformExcitation / loadConst / setTime", () => {
    const p = new Path({ dt: 0.5, values: [1, 2, 4], factor: 2, startTime: 0.5, useLast: true });
    expect(p.kind).toBe("Path");
    expect(p.dt).toBe(0.5);
    expect(p.factor).toBe(2);
    expect(p.startTime).toBe(0.5);
    expect(p.useLast).toBe(true);
    expect(Array.from(p.values)).toEqual([1, 2, 4]);
    expect(new Path({ dt: 0.5, values: new Float64Array([1, 2]) }).kind).toBe("Path");

    const tr = new Trig({ tStart: 0, tEnd: 1, period: 0.5, factor: 2, shift: 0.1, zeroShift: 0.2 });
    expect(tr.kind).toBe("Trig");
    expect(tr.tStart).toBe(0);
    expect(tr.tEnd).toBe(1);
    expect(tr.period).toBe(0.5);
    expect(tr.factor).toBe(2);
    expect(tr.shift).toBe(0.1);
    expect(tr.zeroShift).toBe(0.2);

    expectFeaError(() => new Path({ dt: 0, values: [1] }), "badArgs");
    expectFeaError(() => new Path({ dt: 0.5, values: [] }), "badArgs");
    expectFeaError(() => new Path({ dt: 0.5, values: [1, Number.NaN] }), "nonFinite");
    expectFeaError(() => new Path({ dt: 0.5, values: [1], bogus: 1 } as any), "badArgs");
    expectFeaError(() => new Trig({ tStart: 0, tEnd: 1, period: 0 }), "badArgs");
    expectFeaError(() => new Trig({ tStart: 1, tEnd: 0, period: 1 }), "badArgs");
    expectFeaError(() => new Trig({ tStart: 0, tEnd: 1, period: 1, factor: 1, zeroShift: 2 }), "badArgs");
    expectFeaError(() => new Trig({ tStart: 0, tEnd: 1, period: 1, factor: 0, zeroShift: 1 }), "badArgs");
    expectFeaError(() => new Trig({ tStart: 0, tEnd: 1, period: 1, bogus: 1 } as any), "badArgs");

    const { m, n2 } = sdof();
    const s = () => new ConstantSeries();
    expectFeaError(() => m.uniformExcitation({ direction: "uz", series: s() }), "badArgs");
    expectFeaError(() => m.uniformExcitation({ direction: 3, series: s() }), "badArgs");
    expectFeaError(() => m.uniformExcitation({ direction: 0, series: s() }), "badArgs");
    expectFeaError(() => m.uniformExcitation({ direction: 1.5, series: s() }), "badArgs");
    expectFeaError(() => m.uniformExcitation({ direction: "nope" as any, series: s() }), "badArgs");
    expectFeaError(() => m.uniformExcitation({ direction: "ux" } as any), "badArgs");
    expectFeaError(() => m.uniformExcitation({ direction: "ux", series: {} as any }), "badArgs");
    expectFeaError(() => m.uniformExcitation({ direction: "ux", series: s(), bogus: 1 } as any), "badArgs");
    expectFeaError(() => m.uniformExcitation(3 as any), "badArgs");
    expectFeaError(() => m.loadConst({ time: Number.NaN }), "nonFinite");
    expectFeaError(() => m.loadConst({ bogus: 1 } as any), "badArgs");
    expectFeaError(() => m.loadConst(3 as any), "badArgs");
    expectFeaError(() => m.setTime(Number.NaN), "nonFinite");
    expectFeaError(() => m.setTime("x" as any), "badArgs");
    // 合法调用
    m.uniformExcitation({ direction: "ux", series: new Path({ dt: 0.1, values: [0, 1] }) });
    m.uniformExcitation({ direction: 2, series: new Trig({ tStart: 0, tEnd: 1, period: 0.5 }) });
    m.loadConst();
    m.setTime(1.25);
    expect(m.analysis("static")).toBeTruthy();
    void n2;
  });
});
