// SPDX-License-Identifier: MIT OR Apache-2.0
// L1 · multi-step LoadControl — LinearSeries vs ConstantSeries；LoadControl/Linear 对象（vitest）。
//
// OpenSees 实测（tests/golden/L1_multistep.json）：每步 t += stepSize；
// 荷载 = pattern_factor · series.factor_at(t) · p（无额外 λ 乘子）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { Model, Elastic, Truss, LinearSeries, ConstantSeries, LoadControl, Linear } from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L1_multistep.json"), "utf8"));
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

/** 单杆 1(0,0)–2(2,0)，E=100, A=1, Fx=50 @ node 2 → 单步（t=1）u = 1.0 */
function build(series?: unknown) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 2, 0);
  n1.fix("ux", "uy");
  n2.fix("uy");
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  const p = series ? m.plainPattern(series as any) : m.plainPattern();
  p.nodalLoad(n2, { fx: 50 });
  return { m, n2 };
}

function runSteps(series: unknown, n = 3, opts: Record<string, unknown> = {}) {
  const { m, n2 } = build(series);
  const a = m.analysis("static", opts as any);
  const out: number[] = [];
  for (let i = 0; i < n; i++) {
    const res = a.run(1);
    expect(res.ok).toBe(true);
    expect(res.iterations).toEqual([1]);
    out.push(n2.disp()[0]);
  }
  return out;
}

describe("L1 · multi-step LoadControl + TimeSeries", () => {
  it("default Linear series → [1, 2, 3] (matches golden)", () => {
    const got = runSteps(undefined);
    const want: number[] = golden.values.linear.dispByStep;
    expect(want).toEqual([1, 2, 3]);
    for (let k = 0; k < 3; k++) expect(close(got[k], want[k])).toBe(true);
  });

  it("ConstantSeries → [1, 1, 1] (matches golden)", () => {
    const got = runSteps(new ConstantSeries());
    const want: number[] = golden.values.constant.dispByStep;
    expect(want).toEqual([1, 1, 1]);
    for (let k = 0; k < 3; k++) expect(close(got[k], want[k])).toBe(true);
  });

  it("LinearSeries({factor: 2}) → [2, 4, 6]", () => {
    const got = runSteps(new LinearSeries({ factor: 2 }));
    for (let k = 0; k < 3; k++) expect(close(got[k], 2 * (k + 1))).toBe(true);
  });

  it("a.run(2) = two steps; iterations length 2", () => {
    const { m, n2 } = build(undefined);
    const res = m.analysis("static").run(2);
    expect(res.steps).toBe(2);
    expect(res.iterations).toEqual([1, 1]);
    expect(res.time).toBe(2);
    expect(close(n2.disp()[0], 2.0)).toBe(true);
  });

  it("integrator/algorithm objects: LoadControl stepSize 0.5 → t = u = 0.5, 1.0, 1.5", () => {
    const { m, n2 } = build(undefined);
    const a = m.analysis("static", {
      solver: "bandGeneral",
      integrator: new LoadControl({ stepSize: 0.5 }),
      algorithm: new Linear(),
    });
    const times: number[] = [];
    const disp: number[] = [];
    for (let i = 0; i < 3; i++) {
      const res = a.run(1);
      expect(res.ok).toBe(true);
      times.push(res.time);
      disp.push(n2.disp()[0]);
    }
    const want = [0.5, 1.0, 1.5];
    for (let k = 0; k < 3; k++) {
      expect(times[k]).toBeCloseTo(want[k], 12);
      expect(disp[k]).toBeCloseTo(want[k], 12);
    }
  });

  it("default stepSize = 1 (LoadControl() with no opts)", () => {
    const got = runSteps(undefined, 2, { integrator: new LoadControl() });
    expect(got[0]).toBeCloseTo(1.0, 12);
    expect(got[1]).toBeCloseTo(2.0, 12);
  });

  it("bad options → badArgs / unimplemented / nonFinite", () => {
    const { m } = build(undefined);
    // M3-01：Newmark 已是合法积分器（静力 + Newmark → badArgs）；unimplemented 用 HHT 演示
    expectFeaError(() => m.analysis("static", { integrator: { kind: "Newmark" } } as any), "badArgs");
    expectFeaError(() => m.analysis("static", { integrator: { kind: "HHT", alpha: 0.6 } } as any), "unimplemented");
    // M2-02 起 NewtonRaphson/ModifiedNewton 已支持（见 l2_steel01.test.ts）；这里用仍未实现的算法
    expectFeaError(
      () => m.analysis("static", { algorithm: { kind: "KrylovNewton" } } as any),
      "unimplemented",
    );
    expectFeaError(() => m.analysis("static", { numberer: "rcm" } as any), "unimplemented");
    expectFeaError(() => m.analysis("static", { constraints: "plain" } as any), "unimplemented");
    expectFeaError(() => m.analysis("static", { integrator: 42 } as any), "badArgs");
    expectFeaError(() => m.analysis("static", { algorithm: {} } as any), "badArgs");
    expectFeaError(() => new LoadControl({ stepSize: 0 }), "badArgs");
    expectFeaError(() => new LoadControl({ stepSize: NaN }), "nonFinite");
    const a = m.analysis("static");
    expectFeaError(() => (a as any).run(NaN), "nonFinite");
    expectFeaError(() => (a as any).run(-1), "badArgs");
    expectFeaError(() => (a as any).run(1.5), "badArgs");
  });
});
