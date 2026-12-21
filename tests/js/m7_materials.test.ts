// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-03 · BoucWen（Bouc–Wen–Baber–Noori 光滑滞回 + 退化）与 Concrete04（Popovics +
// Karsan–Jirsa + 指数受拉软化）JS API/求解/golden/快照恢复续算/参数校验测试。
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import {
  Model,
  Truss,
  Elastic,
  BoucWen,
  Concrete04,
  DisplacementControl,
  NewtonRaphson,
  FiberSection,
  RectPatch,
  StraightLayer,
  DispBeamColumn2D,
  Lobatto,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const goldenBw = JSON.parse(readFileSync(path.join(here, "../golden/M7_materials_boucwen.json"), "utf8"));
const goldenC04 = JSON.parse(readFileSync(path.join(here, "../golden/M7_materials_concrete04.json"), "utf8"));

function expectFeaError(fn: () => unknown, code: string): any {
  let err: any = null;
  try {
    fn();
  } catch (e) {
    err = e;
  }
  expect(err, `expected FeaError(${code})`).not.toBeNull();
  expect(err.name).toBe("FeaError");
  expect(err.code).toBe(code);
  return err;
}

const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 40 });

function makeMaterial(kind: "BoucWen" | "Concrete04", p: Record<string, number>): any {
  if (kind === "BoucWen") {
    return new BoucWen(p as any);
  }
  // 仅传 golden 中出现的可选键：5 参数（仅 ft）时类构造器按 OpenSees 3.8 忽略受拉
  return new Concrete04(p as any);
}

function buildTruss(mat: any) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  const n3 = m.addNode(3, 1, 1);
  n1.fix("all");
  n3.fix("all");
  const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: mat }));
  m.addElement(new Truss({ i: n2, j: n3, A: 1, material: new Elastic({ E: 1000 }) }));
  m.plainPattern().nodalLoad(n2, { fx: 1 });
  return { m, n2, el };
}

/** 用 1 杆桁架（A=1, L=1 → N=σ）逐点位移控制复现 golden 的应力路径。 */
function checkGolden(file: any, kind: "BoucWen" | "Concrete04") {
  const rtol: number = file.tolerance.rtol;
  const atol: number = file.tolerance.atol;
  let maxStressDiff = 0;
  let points = 0;
  const protocols = file.values.protocols as any[];
  for (const proto of protocols) {
    const { m, n2, el } = buildTruss(makeMaterial(kind, proto.params));
    const pts = proto.points as [number, number, number][];
    expect(pts[0][0]).toBe(0);
    expect(Math.abs(pts[0][1])).toBeLessThan(atol);
    let prev = pts[0][0];
    for (let i = 1; i < pts.length; i++) {
      const [e, sw] = pts[i];
      const du = e - prev;
      if (du !== 0) {
        const an = m.analysis("static", {
          integrator: new DisplacementControl({ node: n2, dof: "ux", step: du }),
          algorithm: newton(),
        });
        an.run(1);
      }
      const u = n2.disp()[0];
      expect(Math.abs(u - e), `${kind}/${proto.name} pt ${i}: u ${u} vs ${e}`).toBeLessThan(1e-9);
      const s = el.axialForce();
      const ds = Math.abs(s - sw);
      maxStressDiff = Math.max(maxStressDiff, ds);
      expect(
        ds <= atol + rtol * Math.max(Math.abs(s), Math.abs(sw)),
        `${kind}/${proto.name} pt ${i} (eps=${e}): N=${s} vs golden ${sw}`,
      ).toBe(true);
      prev = e;
      points += 1;
    }
  }
  return { points, maxStressDiff };
}

describe("M7-03 · BoucWen (Bouc–Wen–Baber–Noori smooth hysteresis + degradation)", () => {
  it("truss displacement-control golden path matches OpenSees 3.8 (stress at every point)", () => {
    const { points, maxStressDiff } = checkGolden(goldenBw, "BoucWen");
    expect(points).toBe(28 + 16 + 21 + 17 + 12 + 7 + 7 + 6 - 8);
    expect(maxStressDiff).toBeLessThan(1e-7);
  });

  it("Ao != 1: initial tangent in snapshot, setTrialStrain(0) -> ko, fromJSON roundtrip", () => {
    const matOf = (m: any) => JSON.parse(m.toJSON()).elements[0].material;
    for (const [ao, alpha, expected] of [
      [0.01, 0, 10],
      [0.01, 0.02, 29.8],
      [2, 0, 2000],
      [2, 0.02, 1980],
      [2, 0.3, 1700],
    ] as const) {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 1, 0);
      n1.fix("all");
      n2.fix("all");
      m.addElement(
        new Truss({
          i: n1,
          j: n2,
          A: 1,
          material: new BoucWen({ alpha, ko: 1000, n: 1, gamma: 0.5, beta: 0.5, Ao: ao, deltaA: 0, deltaNu: 0, deltaEta: 0 }),
        }),
      );
      const before = matOf(m);
      expect(before.state.commit.tangent).toBeCloseTo(expected, 9);
      expect(before.state.trial.tangent).toBeCloseTo(expected, 9);
      // 零外力静力步：u=0 → setTrialStrain(0) → z=0 → tangent = ko = 1000
      m.plainPattern();
      m.analysis("static", { algorithm: newton() }).run(1);
      const after = matOf(m);
      expect(after.state.trial.tangent).toBe(1000);
      expect(after.state.commit.tangent).toBe(1000);
      const r = Model.fromJSON(m.toJSON());
      expect(matOf(r).state.commit.tangent).toBe(1000);
    }
  });

  it("constructor, getters, validation and defaults", () => {
    const p = {
      alpha: 0.02,
      ko: 1000,
      n: 1,
      gamma: 0.5,
      beta: 0.5,
      Ao: 1,
      deltaA: 0.01,
      deltaNu: 0.02,
      deltaEta: 0.03,
    };
    const m = new BoucWen(p);
    expect(m.kind).toBe("BoucWen");
    expect(m.alpha).toBe(0.02);
    expect(m.ko).toBe(1000);
    expect(m.n).toBe(1);
    expect(m.gamma).toBe(0.5);
    expect(m.beta).toBe(0.5);
    expect(m.Ao).toBe(1);
    expect(m.deltaA).toBe(0.01);
    expect(m.deltaNu).toBe(0.02);
    expect(m.deltaEta).toBe(0.03);
  });

  it("rejects missing/invalid parameters with FeaError", () => {
    const base = {
      alpha: 0.02,
      ko: 1000,
      n: 1,
      gamma: 0.5,
      beta: 0.5,
      Ao: 1,
      deltaA: 0,
      deltaNu: 0,
      deltaEta: 0,
    };
    const miss: any = { ...base };
    delete miss.deltaEta;
    expectFeaError(() => new BoucWen(miss), "badArgs");
    expectFeaError(() => new BoucWen({ ...base, alpha: -0.1 }), "badArgs");
    expectFeaError(() => new BoucWen({ ...base, alpha: 1 }), "badArgs");
    expectFeaError(() => new BoucWen({ ...base, ko: 0 }), "badArgs");
    expectFeaError(() => new BoucWen({ ...base, ko: -1 }), "badArgs");
    expectFeaError(() => new BoucWen({ ...base, n: 0 }), "badArgs");
    expectFeaError(() => new BoucWen({ ...base, Ao: 0 }), "badArgs");
    expectFeaError(() => new BoucWen({ ...base, deltaA: -1 }), "badArgs");
    expectFeaError(() => new BoucWen({ ...base, deltaNu: -1 }), "badArgs");
    expectFeaError(() => new BoucWen({ ...base, deltaEta: -1 }), "badArgs");
    expectFeaError(() => new BoucWen({ ...base, ko: Number.NaN }), "nonFinite");
  });
});

describe("M7-03 · Concrete04 (Popovics + Karsan–Jirsa + exponential tension)", () => {
  it("truss displacement-control golden path matches OpenSees 3.8 (stress at every point)", () => {
    const { points, maxStressDiff } = checkGolden(goldenC04, "Concrete04");
    expect(points).toBe(42 + 16 + 7 + 13 + 17 + 9 + 13 + 10 + 11 - 9);
    expect(maxStressDiff).toBeLessThan(1e-7);
  });

  it("prepeak unloading caps tangent at Ec0 (M1): -0.001 -> -0.0005 gives sigma=-1.2, tangent=4000", () => {
    const { m, n2, el } = buildTruss(
      new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000, ft: 0.4, etu: 0.001, beta: 0.5 }),
    );
    let prev = 0;
    for (const [e, s] of [
      [-0.001, -3.2],
      [-0.0005, -1.2],
    ] as [number, number][]) {
      m.analysis("static", {
        integrator: new DisplacementControl({ node: n2, dof: "ux", step: e - prev }),
        algorithm: newton(),
      }).run(1);
      expect(Math.abs(el.axialForce() - s)).toBeLessThan(1e-9);
      prev = e;
      if (e === -0.0005) {
        const mat = JSON.parse(m.toJSON()).elements[0].material;
        expect(mat.type).toBe("Concrete04");
        expect(mat.state.trial.tangent).toBe(4000);
      }
    }
  });

  it("constructor defaults (ft=0, etu=0, beta=0.1), 5-arg quirk, getters and errors", () => {
    const d = new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000 });
    expect(d.kind).toBe("Concrete04");
    expect([d.fpc, d.epsc0, d.epscu, d.Ec0]).toEqual([-4, -0.002, -0.02, 4000]);
    expect([d.ft, d.etu, d.beta]).toEqual([0, 0, 0.1]);
    const c = new Concrete04({
      fpc: -4,
      epsc0: -0.002,
      epscu: -0.02,
      Ec0: 4000,
      ft: 0.4,
      etu: 0.001,
      beta: 0.5,
    });
    expect([c.ft, c.etu, c.beta]).toEqual([0.4, 0.001, 0.5]);
    // OpenSees 3.8 5 参数解析：仅给 ft → 受拉忽略（等价 ft=etu=0）
    const five = new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000, ft: 0.4 });
    expect([five.ft, five.etu]).toEqual([0, 0]);
    // 显式 etu=0 保留：线性受拉到 eps_cr=1e-4 后失效
    const zero = new Concrete04({ fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000, ft: 0.4, etu: 0 });
    expect(zero.etu).toBe(0);

    const base = { fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000 };
    expectFeaError(() => new Concrete04({ ...base, fpc: 4 }), "badArgs");
    expectFeaError(() => new Concrete04({ ...base, epsc0: 0.002 }), "badArgs");
    expectFeaError(() => new Concrete04({ ...base, epscu: -0.001 }), "badArgs");
    expectFeaError(() => new Concrete04({ ...base, Ec0: 0 }), "badArgs");
    expectFeaError(() => new Concrete04({ ...base, Ec0: 1000 }), "badArgs");
    expectFeaError(() => new Concrete04({ ...base, ft: -0.1, etu: 0.001 }), "badArgs");
    expectFeaError(() => new Concrete04({ ...base, ft: 0.4, etu: -0.001 }), "badArgs");
    expectFeaError(() => new Concrete04({ ...base, ft: 0.4, etu: 0.001, beta: 0 }), "badArgs");
    expectFeaError(() => new Concrete04({ ...base, ft: 0.4, etu: 0.001, beta: 1.5 }), "badArgs");
    expectFeaError(() => new Concrete04({ ...base, fpc: Number.NaN }), "nonFinite");
    const miss: any = { ...base };
    delete miss.Ec0;
    expectFeaError(() => new Concrete04(miss), "badArgs");
  });

  it("works in FiberSection via plain material spec { kind } with DispBeamColumn2D", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 100);
    n1.fix("all");
    const sec = new FiberSection({
      patches: [
        new RectPatch({
          yI: -10,
          zI: -10,
          yJ: 10,
          zJ: 10,
          ny: 6,
          nz: 1,
          material: { kind: "Concrete04", fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000, ft: 0.4, etu: 0.001, beta: 0.5 } as any,
        }),
      ],
      layers: [
        new StraightLayer({
          n: 2,
          area: 0.8,
          y: 8,
          z: [-8, 8],
          material: {
            kind: "BoucWen",
            alpha: 0.02,
            ko: 29000,
            n: 2,
            gamma: 0.5,
            beta: 0.5,
            Ao: 1,
            deltaA: 0,
            deltaNu: 0,
            deltaEta: 0,
          } as any,
        }),
      ],
    });
    const el = m.addElement(
      new DispBeamColumn2D({ i: n1, j: n2, section: sec, integration: new Lobatto({ points: 3 }) }),
    );
    const p = m.plainPattern();
    p.nodalLoad(n2, { fy: -30, fx: 1 });
    const res = m.analysis("static", { algorithm: newton() }).run(1);
    expect(Number.isFinite(res.time)).toBe(true);
    expect(Number.isFinite(n2.disp()[0])).toBe(true);
    expect(Number.isFinite(el.sectionForce()[0])).toBe(true);
    expect(Math.abs(n2.disp()[0])).toBeGreaterThan(0);
  });
});

describe("M7-03 · M6.5 snapshot save/restore continuation (JS)", () => {
  type Snap = { time: number; ux: number; N: number; reactions: number[] };
  function read(m: any, n2: any, el: any, time: number): Snap {
    return {
      time,
      ux: n2.disp()[0],
      N: el.axialForce(),
      reactions: Array.from(m.reactions()),
    };
  }
  function diff(a: Snap, b: Snap): number {
    let d = Math.max(Math.abs(a.time - b.time), Math.abs(a.ux - b.ux), Math.abs(a.N - b.N));
    for (let i = 0; i < a.reactions.length; i++) d = Math.max(d, Math.abs(a.reactions[i] - b.reactions[i]));
    return d;
  }
  function cycle(kind: "BoucWen" | "Concrete04", params: any, steps: number[], split: number, typeName: string) {
    const build = () => buildTruss(makeMaterial(kind, params));
    const mc = build();
    const cont: Snap[] = [];
    for (const du of steps) {
      const res = mc.m
        .analysis("static", {
          integrator: new DisplacementControl({ node: mc.n2, dof: "ux", step: du }),
          algorithm: newton(),
        })
        .run(1);
      cont.push(read(mc.m, mc.n2, mc.el, res.time));
    }
    const m = build();
    for (const du of steps.slice(0, split)) {
      m.m
        .analysis("static", {
          integrator: new DisplacementControl({ node: m.n2, dof: "ux", step: du }),
          algorithm: newton(),
        })
        .run(1);
    }
    const json = m.m.toJSON();
    expect(json).toContain(`"type": "${typeName}"`);
    const bin = m.m.saveBinary();
    const rj = Model.fromJSON(json);
    const rb = Model.loadBinary(bin);
    expect(rj.toJSON()).toBe(json);
    expect(rb.toJSON()).toBe(json);
    let maxDiff = 0;
    for (let i = split; i < steps.length; i++) {
      const du = steps[i];
      for (const mm of [rj, rb]) {
        const n2 = mm.node(2);
        const el = mm.element(1);
        const res = mm.analysis("static", {
          integrator: new DisplacementControl({ node: n2, dof: "ux", step: du }),
          algorithm: newton(),
        }).run(1);
        maxDiff = Math.max(maxDiff, diff(read(mm, n2, el, res.time), cont[i]));
      }
    }
    expect(maxDiff).toBeLessThanOrEqual(1e-12);
    return maxDiff;
  }

  it("BoucWen JSON + binary snapshot continuation matches continuous path", () => {
    const steps = [0.002, 0.002, 0.004, -0.003, -0.003, 0.006, -0.004, 0.003, -0.002, 0.004];
    const params = {
      alpha: 0.02,
      ko: 1000,
      n: 1,
      gamma: 0.5,
      beta: 0.5,
      Ao: 1,
      deltaA: 0.02,
      deltaNu: 0.01,
      deltaEta: 0.01,
    };
    expect(cycle("BoucWen", params, steps, 4, "BoucWen")).toBeLessThanOrEqual(1e-12);
  });

  it("Concrete04 JSON + binary snapshot continuation matches continuous path", () => {
    const steps = [0.0003, -0.0005, 0.0007, -0.001, 0.0012, -0.0005, 0.0004, -0.0006];
    const params = { fpc: -4, epsc0: -0.002, epscu: -0.02, Ec0: 4000, ft: 0.4, etu: 0.001, beta: 0.5 };
    expect(cycle("Concrete04", params, steps, 3, "Concrete04")).toBeLessThanOrEqual(1e-12);
  });
});
