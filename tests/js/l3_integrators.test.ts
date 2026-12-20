// SPDX-License-Identifier: MIT OR Apache-2.0
// L3 · 时程积分器补全（M3-05）—— HHT / TRBDF2 + Rayleigh 4 项。
// 对拍 tests/golden/L3_integrators.json（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Elastic,
  Steel01,
  Truss,
  ElasticBeamColumn2D,
  DispBeamColumn2D,
  FiberSection,
  RectPatch,
  Lobatto,
  ConstantSeries,
  LinearSeries,
  Newmark,
  HHT,
  TRBDF2,
  NewtonRaphson,
  Linear,
  LoadControl,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L3_integrators.json"), "utf8"));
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

function buildSdof(series: ConstantSeries | LinearSeries) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  n2.mass({ ux: 1 });
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  m.plainPattern(series).nodalLoad(n2, { fx: 1 });
  return { m, n2 };
}

/** 悬臂梁模型：ndm=2 ndf=3；(0,0)-(1,0)，A=0.1 E=100 I=0.01，节点 2 质量 (0.5,0.5,0.01)。 */
function buildBeam() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.mass({ ux: 0.5, uy: 0.5, rz: 0.01 });
  m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 0.1, E: 100, I: 0.01 }));
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: 0.2 });
  return { m, n2 };
}

/** 非线性悬臂：DispBeamColumn2D + Steel01 纤维截面（rect 4×1，Lobatto 5），节点 2 质量 ux=0.002，Fx=0.1。 */
function buildSteel() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  n2.mass({ ux: 0.002 });
  const section = new FiberSection({
    patches: [
      new RectPatch({
        yI: -0.2,
        zI: -0.1,
        yJ: 0.2,
        zJ: 0.1,
        ny: 4,
        nz: 1,
        material: new Steel01({ Fy: 1, E: 100, b: 0.01 }),
      }),
    ],
  });
  m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section, integration: new Lobatto({ points: 5 }) }));
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 0.1 });
  return { m, n2 };
}

function runGolden(
  m: Model,
  n2: ReturnType<Model["addNode"]>,
  ndf: number,
  integrator: HHT | TRBDF2 | Newmark,
  algorithm: Linear | NewtonRaphson,
  key: string,
) {
  const want = golden.values[key];
  const dt: number = want.dt;
  const a = m.analysis("transient", { dt, integrator, algorithm });
  for (let k = 0; k < want.r.length; k++) {
    const res = a.run(1);
    expect(close(res.time, want.t[k]), `${key} step ${k} t ${res.time} vs ${want.t[k]}`).toBe(true);
    const u = n2.disp();
    const v = n2.vel();
    const ac = n2.accel();
    for (let d = 0; d < ndf; d++) {
      const row = want.r[k];
      expect(close(u[d], row[3 * d]), `${key} step ${k} dof ${d} u ${u[d]} vs ${row[3 * d]}`).toBe(true);
      expect(close(v[d], row[3 * d + 1]), `${key} step ${k} dof ${d} v ${v[d]} vs ${row[3 * d + 1]}`).toBe(true);
      expect(close(ac[d], row[3 * d + 2]), `${key} step ${k} dof ${d} a ${ac[d]} vs ${row[3 * d + 2]}`).toBe(true);
    }
  }
}

describe("L3 · HHT / TRBDF2 / Rayleigh 4 terms (M3-05)", () => {
  it("HHT alpha = 0.5 / 0.9 / 0.0 / 1.0 match golden (Constant & Linear loads)", () => {
    for (const [key, alpha, linear] of [
      ["hht_a05_const", 0.5, false],
      ["hht_a09_linear", 0.9, true],
      ["hht_a00_const", 0.0, false],
      ["hht_a10_linear", 1.0, true],
    ] as const) {
      const { m, n2 } = buildSdof(linear ? new LinearSeries() : new ConstantSeries());
      runGolden(m, n2, 2, new HHT({ alpha }), new Linear(), key);
    }
  });

  it("TRBDF2 alternates trapezoid / BDF2 and matches golden (Linear & Constant loads)", () => {
    {
      const { m, n2 } = buildSdof(new LinearSeries());
      runGolden(m, n2, 2, new TRBDF2(), new Linear(), "trbdf2_linear");
    }
    {
      const { m, n2 } = buildSdof(new ConstantSeries());
      runGolden(m, n2, 2, new TRBDF2(), new Linear(), "trbdf2_const");
    }
  });

  it("Rayleigh alphaM + betaK + betaKinit + betaKcomm on an elastic cantilever (Newmark & HHT)", () => {
    {
      const { m, n2 } = buildBeam();
      m.rayleigh({ alphaM: 0.05, betaK: 0.02, betaKinit: 0.01, betaKcomm: 0.03 });
      runGolden(m, n2, 3, new Newmark(), new Linear(), "ray4_beam");
    }
    {
      const { m, n2 } = buildBeam();
      m.rayleigh({ alphaM: 0.05, betaK: 0.02, betaKinit: 0.01, betaKcomm: 0.03 });
      runGolden(m, n2, 3, new HHT({ alpha: 0.8 }), new Linear(), "ray4_hht");
    }
  });

  it("Rayleigh 4 terms on a yielding Steel01 cantilever: K_t / K_0 / K_c are distinct", () => {
    const newton = new NewtonRaphson({ tol: 1e-12, maxIter: 50 });
    for (const [key, ray] of [
      ["steel_bK", { betaK: 0.05 }],
      ["steel_bKi", { betaKinit: 0.05 }],
      ["steel_bKc", { betaKcomm: 0.05 }],
      ["steel_aM_bKi", { alphaM: 0.05, betaKinit: 0.05 }],
      ["steel_aM_bKc", { alphaM: 0.05, betaKcomm: 0.05 }],
    ] as const) {
      const { m, n2 } = buildSteel();
      m.rayleigh(ray);
      runGolden(m, n2, 3, new Newmark(), newton, key);
    }
  });

  it("HHT / TRBDF2 constructor validation and defaults", () => {
    expect(new HHT().alpha).toBeCloseTo(0.9, 15);
    expect(new HHT({ alpha: 0.7 }).alpha).toBe(0.7);
    expect(new HHT({ alpha: 0 }).kind).toBe("HHT");
    expect(new HHT({ alpha: 1 }).alpha).toBe(1);
    expect(new TRBDF2().kind).toBe("TRBDF2");
    expectFeaError(() => new HHT({ alpha: 1.1 }), "badArgs");
    expectFeaError(() => new HHT({ alpha: -0.1 }), "badArgs");
    expectFeaError(() => new HHT({ alpha: NaN }), "nonFinite");
    expectFeaError(() => new HHT({ alpha: Infinity }), "nonFinite");
    expectFeaError(() => new HHT({ bogus: 1 } as any), "badArgs");
    expectFeaError(() => new HHT(0.5 as any), "badArgs");
    expectFeaError(() => new HHT(null as any), "badArgs");
    expectFeaError(() => new (TRBDF2 as any)({ alpha: 0.5 }), "badArgs");
    expectFeaError(() => new (TRBDF2 as any)(1), "badArgs");
    expectFeaError(() => new (TRBDF2 as any)(null), "badArgs");
  });

  it("integrator kind / analysis validation", () => {
    const { m } = buildSdof(new ConstantSeries());
    // transient 拒绝静态积分器
    expectFeaError(() => m.analysis("transient", { dt: 0.05, integrator: new LoadControl() as any }), "badArgs");
    // static 拒绝时程积分器
    expectFeaError(() => m.analysis("static", { integrator: new HHT() as any }), "badArgs");
    expectFeaError(() => m.analysis("static", { integrator: new TRBDF2() as any }), "badArgs");
    expectFeaError(() => m.analysis("static", { integrator: new Newmark() as any }), "badArgs");
    // 未知键
    expectFeaError(() => m.analysis("transient", { dt: 0.05, bogus: 1 } as any), "badArgs");
    // 缺 dt
    expectFeaError(() => m.analysis("transient", {} as any), "badArgs");
  });

  it("rayleigh accepts 4 terms with validation", () => {
    const { m } = buildSdof(new ConstantSeries());
    m.rayleigh({ alphaM: 0.1, betaK: 0.01, betaKinit: 0.02, betaKcomm: 0.03 });
    expectFeaError(() => m.rayleigh({ betaKinit: -0.1 }), "badArgs");
    expectFeaError(() => m.rayleigh({ betaKcomm: -1 }), "badArgs");
    expectFeaError(() => m.rayleigh({ betaKinit: NaN }), "nonFinite");
    expectFeaError(() => m.rayleigh({ betaKcomm: Infinity }), "nonFinite");
    expectFeaError(() => m.rayleigh({ bogus: 1 } as any), "badArgs");
    expectFeaError(() => m.rayleigh({ betaK: NaN }), "nonFinite");
  });

  it("non-TRBDF2 step breaks the TRBDF2 chain: next TRBDF2 run starts with a trapezoid step", () => {
    const dt = 0.05;
    // A: TR(1) → NM(1) → TR(1)；若链未被打断，最后一步会是 BDF2（奇偶被 TR 翻成 1）
    const sa = buildSdof(new ConstantSeries());
    sa.m.analysis("transient", { dt, integrator: new TRBDF2() }).run(1);
    sa.m.analysis("transient", { dt, integrator: new Newmark() }).run(1);
    const ra = sa.m.analysis("transient", { dt, integrator: new TRBDF2() }).run(1);
    // B（等价参考）：TR(1) → NM(2)（第 3 步 Newmark 默认 = 梯形步）
    const sb = buildSdof(new ConstantSeries());
    sb.m.analysis("transient", { dt, integrator: new TRBDF2() }).run(1);
    const rb = sb.m.analysis("transient", { dt, integrator: new Newmark() }).run(2);
    expect(close(ra.time, rb.time)).toBe(true);
    for (let d = 0; d < 2; d++) {
      expect(close(sa.n2.disp()[d], sb.n2.disp()[d])).toBe(true);
      expect(close(sa.n2.vel()[d], sb.n2.vel()[d])).toBe(true);
      expect(close(sa.n2.accel()[d], sb.n2.accel()[d])).toBe(true);
    }
  });

  it("alphaM-only Rayleigh keeps the damping term in reactions (free dof residual ≈ 0)", () => {
    const { m } = buildSdof(new ConstantSeries());
    m.rayleigh({ alphaM: 0.2 });
    const a = m.analysis("transient", { dt: 0.05, integrator: new Newmark() });
    a.run(5);
    const r = m.reactions(); // 节点 tag 升序 × ndf：[n1.ux, n1.uy, n2.ux, n2.uy]
    expect(Math.abs(r[2]), `free dof reaction ${r[2]}`).toBeLessThan(1e-12);
  });
});
