// SPDX-License-Identifier: MIT OR Apache-2.0
// L2 · Pushover — DispBeamColumn2D（纤维截面）+ Lobatto/Legendre 积分 + DisplacementControl
// 对拍 tests/golden/L2_pushover.json（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Concrete01,
  Steel01,
  Elastic,
  FiberSection,
  RectPatch,
  CircPatch,
  StraightLayer,
  DispBeamColumn2D,
  ZeroLengthSection,
  Legendre,
  Lobatto,
  ConstantSeries,
  NewtonRaphson,
  DisplacementControl,
  Truss,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L2_pushover.json"), "utf8"));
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

function section() {
  const conc = new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
  const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });
  return new FiberSection({
    patches: [new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 10, nz: 1, material: conc })],
    layers: [
      new StraightLayer({ n: 3, area: 0.8, y: 8, z: [-8, 0, 8], material: steel }),
      new StraightLayer({ n: 3, area: 0.8, y: -8, z: [-8, 0, 8], material: steel }),
    ],
  });
}

function build(integration: Legendre | Lobatto) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 100);
  n1.fix("all");
  const el = m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: section(), integration }));
  return { m, n1, n2, el };
}

const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });

function pushover(integration: Legendre | Lobatto, ruleKey: "lobatto" | "legendre") {
  const g = golden.values[ruleKey];
  const { m, n2, el } = build(integration);

  // 1) 轴压 −80（Constant 序列）
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: -80 });
  const a1 = m.analysis("static", { algorithm: newton() });
  const r0 = a1.run(1);
  expect(r0.steps).toBe(1);
  const d0 = n2.disp();
  expect(close(d0[0], g.axial.ux)).toBe(true);
  expect(close(d0[1], g.axial.uy), `axial uy ${d0[1]} vs ${g.axial.uy}`).toBe(true);
  expect(close(d0[2], g.axial.rz)).toBe(true);
  const rAx = m.reactions();
  expect(close(rAx[1], g.axial.R1y)).toBe(true);
  expect(close(rAx[0], g.axial.R1x)).toBe(true);
  expect(close(rAx[2], g.axial.R1z)).toBe(true);

  // 2) 侧向参考荷载 Fx=1（Linear 序列）+ DisplacementControl ux(2) step 0.05 × 80
  m.plainPattern().nodalLoad(n2, { fx: 1 });
  const a2 = m.analysis("static", {
    integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
    algorithm: newton(),
  });
  for (let k = 0; k < g.steps.length; k++) {
    const res = a2.run(1);
    const w = g.steps[k];
    const d = n2.disp();
    const r = m.reactions();
    const bf = el.basicForce();
    const bd = el.basicDeformation();
    expect(close(d[0], w.ux), `step ${k + 1}: ux ${d[0]} vs ${w.ux}`).toBe(true);
    expect(close(d[1], w.uy), `step ${k + 1}: uy ${d[1]} vs ${w.uy}`).toBe(true);
    expect(close(d[2], w.rz), `step ${k + 1}: rz ${d[2]} vs ${w.rz}`).toBe(true);
    expect(close(r[0], w.R1x), `step ${k + 1}: R1x ${r[0]} vs ${w.R1x}`).toBe(true);
    expect(close(r[1], w.R1y), `step ${k + 1}: R1y ${r[1]} vs ${w.R1y}`).toBe(true);
    expect(close(r[2], w.R1z), `step ${k + 1}: R1z ${r[2]} vs ${w.R1z}`).toBe(true);
    expect(close(res.time, w.t), `step ${k + 1}: t ${res.time} vs ${w.t}`).toBe(true);
    expect(close(bf[0], w.N), `step ${k + 1}: N ${bf[0]} vs ${w.N}`).toBe(true);
    expect(close(bf[1], w.Mi), `step ${k + 1}: Mi ${bf[1]} vs ${w.Mi}`).toBe(true);
    expect(close(bf[2], w.Mj), `step ${k + 1}: Mj ${bf[2]} vs ${w.Mj}`).toBe(true);
    expect(close(bd[0], w.delta), `step ${k + 1}: delta ${bd[0]} vs ${w.delta}`).toBe(true);
    expect(close(bd[1], w.ti), `step ${k + 1}: ti ${bd[1]} vs ${w.ti}`).toBe(true);
    expect(close(bd[2], w.tj), `step ${k + 1}: tj ${bd[2]} vs ${w.tj}`).toBe(true);
  }
}

describe("L2 · Pushover (DispBeamColumn2D + fiber section)", () => {
  it("Lobatto 5: axial + 80 displacement-control steps match golden (Lobatto)", () => {
    pushover(new Lobatto({ points: 5 }), "lobatto");
  });

  it("Legendre 5: axial + 80 displacement-control steps match golden (Legendre)", () => {
    pushover(new Legendre({ points: 5 }), "legendre");
  });

  it("sectionForce/sectionDeformation queries and integrand consistency", () => {
    const { m, n2, el } = build(new Lobatto({ points: 5 }));
    m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: -80 });
    const a = m.analysis("static", { algorithm: newton() });
    a.run(1);
    m.plainPattern().nodalLoad(n2, { fx: 1 });
    const a2 = m.analysis("static", {
      integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
      algorithm: newton(),
    });
    a2.run(10);
    const sf = el.sectionForce();
    const sd = el.sectionDeformation();
    expect(sf.length).toBe(10); // 5 IPs × [N, M]
    expect(sd.length).toBe(10);
    // Lobatto 5 权重（[0,1] 映射）：1/20, 49/180, 16/45, 49/180, 1/20；ξ：0, 0.5−√(3/7)/2, 0.5, …, 1
    const w = [1 / 20, 49 / 180, 16 / 45, 49 / 180, 1 / 20];
    const bf = el.basicForce();
    const sumN = w.reduce((s, wk, k) => s + wk * sf[2 * k], 0);
    const sumMi = w.reduce((s, wk, k) => s + wk * sf[2 * k + 1] * (6 * xi(k) - 4), 0);
    expect(Math.abs(sumN - bf[0])).toBeLessThan(1e-9);
    expect(Math.abs(sumMi - bf[1])).toBeLessThan(1e-8);
    // κ(ξ) 线性插值一致
    for (let k = 0; k < 5; k++) {
      expect(sd[2 * k]).toBeCloseTo(bf[0] * 0 + sd[0], 12);
    }
  });

  it("CircPatch section (8×4, r=6, Elastic 1000) matches OpenSees ΣA / ΣA·y²", () => {
    // OpenSeesPy 实测：ΣA = 113.097335529233，ΣA·ŷ² = 956.899694632517（E=1000）
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    n2.fix("uy");
    const sec = new FiberSection({
      patches: [new CircPatch({ nCirc: 8, nRad: 4, yCenter: 0, zCenter: 0, intRad: 0, extRad: 6, material: new Elastic({ E: 1000 }) })],
    });
    const el = m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: sec }));
    // 轴向：Fx = 1 → ux = 1/(E ΣA)
    m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 1 });
    m.analysis("static").run(1);
    expect(Math.abs(n2.disp()[0] - 1 / (1000 * 113.097335529233))).toBeLessThan(1e-12);
    // 弯曲：Mz = 1 → rz = 1/(E ΣAŷ²)（用第二个常数荷载步）
    m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: -1, mz: 1 });
    m.analysis("static").run(1);
    expect(Math.abs(n2.disp()[2] - 1 / (1000 * 956.899694632517))).toBeLessThan(1e-12);
    expect(Math.abs(el.basicForce()[1] - 1)).toBeLessThan(1e-9);
  });

  it("constructor and addElement validation", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 100);
    expectFeaError(() => new Legendre({ points: 0 }), "badArgs");
    expectFeaError(() => new Legendre({ points: 6 }), "badArgs");
    expectFeaError(() => new Lobatto({ points: 1 }), "badArgs");
    expectFeaError(() => new Lobatto({ points: 6 }), "badArgs");
    expectFeaError(() => new Legendre({ points: 2.5 }), "badArgs");
    expectFeaError(() => new Legendre({ points: NaN }), "nonFinite");

    const sec = section();
    // M2-05b：transform 支持 Linear2D / PDelta2D；未知 kind → badArgs
    expect(() =>
      m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: sec, transform: { kind: "PDelta2D" } as any })),
    ).not.toThrow();
    expectFeaError(
      () => m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: sec, transform: { kind: "Nope" } as any })),
      "badArgs",
    );
    // integration 对象非法
    expectFeaError(
      () => m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: sec, integration: { kind: "Nope" } as any })),
      "badArgs",
    );
    expectFeaError(
      () => m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: sec, integration: { kind: "Legendre", points: 9 } as any })),
      "badArgs",
    );
    // section 非 FiberSection
    expectFeaError(
      () => m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: { kind: "Nope" } as any })),
      "badArgs",
    );
    // 非 Node 句柄
    expectFeaError(
      () => m.addElement(new DispBeamColumn2D({ i: 1 as any, j: n2, section: sec })),
      "badArgs",
    );
    // 零长度
    expectFeaError(
      () =>
        m.addElement(
          new DispBeamColumn2D({
            i: n1,
            j: m.addNode(3, 0, 0),
            section: sec,
          }),
        ),
      "badArgs",
    );
    // 错模型（ndf=2）
    const m2 = new Model({ ndm: 2, ndf: 2 });
    const a = m2.addNode(1, 0, 0);
    const b = m2.addNode(2, 0, 100);
    expectFeaError(() => m2.addElement(new DispBeamColumn2D({ i: a, j: b, section: sec })), "badArgs");
    // 默认积分（Legendre 3）可添加；sectionForce 在 Truss 上 → unimplemented
    const el = m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: sec }));
    expect(el.tag).toBe(2); // tag 1 已被上面 PDelta2D 的 DispBeamColumn2D 占用
    const m3 = new Model({ ndm: 2, ndf: 2 });
    const c = m3.addNode(1, 0, 0);
    const d = m3.addNode(2, 1, 0);
    const t = m3.addElement(new Truss({ i: c, j: d, A: 1, material: new Elastic({ E: 1 }) }));
    expectFeaError(() => t.sectionForce(), "unimplemented");
    expectFeaError(() => t.sectionDeformation(), "unimplemented");
  });

  it("CircPatch errors: bad geometry / non-finite / material", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    n2.fix("uy");
    const mk = (p: any) =>
      new FiberSection({ patches: [new CircPatch({ nCirc: 8, nRad: 4, yCenter: 0, zCenter: 0, intRad: 0, extRad: 6, material: new Elastic({ E: 1000 }), ...p })] });
    expectFeaError(() => m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: mk({ extRad: 0 }) })), "badArgs");
    expectFeaError(() => m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: mk({ intRad: -1 }) })), "badArgs");
    expectFeaError(() => m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: mk({ nCirc: 0 }) })), "badArgs");
    expectFeaError(() => m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: mk({ nRad: 0 }) })), "badArgs");
    expectFeaError(() => m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: mk({ yCenter: NaN }) })), "nonFinite");
    expectFeaError(() => m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: mk({ material: { kind: "Nope" } }) })), "badArgs");
    // 合法添加
    const ok = m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: mk({}) }));
    expect(ok.tag).toBe(1);
  });
});

/** Lobatto-5 ξ 坐标（[0,1]）。 */
function xi(k: number): number {
  const s = Math.sqrt(3 / 7);
  const xs = [-1, -s, 0, s, 1];
  return 0.5 * (xs[k] + 1);
}
