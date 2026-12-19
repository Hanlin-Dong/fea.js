// SPDX-License-Identifier: MIT OR Apache-2.0
// L2 · ForceBeamColumn2D pushover（力法纤维梁，Steel01 截面，Lobatto/Legendre 5 点）+
// DisplacementControl，对拍 tests/golden/L2_force_beam.json（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Steel01,
  FiberSection,
  RectPatch,
  ForceBeamColumn2D,
  Legendre,
  Lobatto,
  ConstantSeries,
  NewtonRaphson,
  DisplacementControl,
  PDelta2D,
  Linear2D,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L2_force_beam.json"), "utf8"));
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
  return new FiberSection({
    patches: [
      new RectPatch({
        yI: -10,
        zI: -10,
        yJ: 10,
        zJ: 10,
        ny: 10,
        nz: 1,
        material: new Steel01({ Fy: 60, E: 29000, b: 0.01 }),
      }),
    ],
  });
}

function build(integration?: Legendre | Lobatto, transform?: Linear2D | PDelta2D) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 100);
  n1.fix("all");
  const opts: any = { i: n1, j: n2, section: section() };
  if (integration) opts.integration = integration;
  if (transform) opts.transform = transform;
  const el = m.addElement(new ForceBeamColumn2D(opts));
  return { m, n1, n2, el };
}

const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });

function forcePushover(integration: Legendre | Lobatto, ruleKey: "lobatto" | "legendre") {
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

  // 2) 侧向参考 Fx=1（Linear）+ DisplacementControl ux(2) step 0.05 × 80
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
  // 末步：位移控制终点 ux = 4.0
  expect(Math.abs(n2.disp()[0] - 4.0)).toBeLessThan(1e-9);
  expect(close(el.basicForce()[1], g.steps[79].Mi)).toBe(true);
}

describe("L2 · ForceBeamColumn2D (flexibility-based fiber beam)", () => {
  it("Lobatto 5: axial + 80 displacement-control steps match golden", () => {
    forcePushover(new Lobatto({ points: 5 }), "lobatto");
  });

  it("Legendre 5: axial + 80 displacement-control steps match golden", () => {
    forcePushover(new Legendre({ points: 5 }), "legendre");
  });

  it("sectionForce = b(ξ)·Q interpolation, compatibility q = L Σ w bᵀ e, default Lobatto 3", () => {
    // 默认 integration（null）→ Lobatto{3} → 3 个积分点
    const { m: md, n2: n2d, el: eld } = build();
    md.plainPattern(new ConstantSeries()).nodalLoad(n2d, { fy: -80 });
    md.analysis("static", { algorithm: newton() }).run(1);
    md.plainPattern().nodalLoad(n2d, { fx: 1 });
    md.analysis("static", {
      integrator: new DisplacementControl({ node: n2d, dof: "ux", step: 0.05 }),
      algorithm: newton(),
    }).run(3);
    expect(eld.sectionForce().length).toBe(6); // 3 IPs × [N, M]
    expect(eld.sectionDeformation().length).toBe(6);

    const { m, n2, el } = build(new Lobatto({ points: 5 }));
    m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: -80 });
    m.analysis("static", { algorithm: newton() }).run(1);
    m.plainPattern().nodalLoad(n2, { fx: 1 });
    m.analysis("static", {
      integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
      algorithm: newton(),
    }).run(10);
    const sf = el.sectionForce();
    const sd = el.sectionDeformation();
    expect(sf.length).toBe(10);
    expect(sd.length).toBe(10);
    const s = Math.sqrt(3 / 7);
    const pts = [0, 0.5 - 0.5 * s, 0.5, 0.5 + 0.5 * s, 1];
    const w = [1 / 20, 49 / 180, 16 / 45, 49 / 180, 1 / 20];
    const bf = el.basicForce();
    const bd = el.basicDeformation();
    for (let k = 0; k < 5; k++) {
      // N(ξ) = N；M(ξ) = −(1−ξ)·Mi + ξ·Mj（平衡插值）
      expect(Math.abs(sf[2 * k] - bf[0])).toBeLessThan(1e-6 * (1 + Math.abs(bf[0])));
      const mw = -(1 - pts[k]) * bf[1] + pts[k] * bf[2];
      expect(Math.abs(sf[2 * k + 1] - mw)).toBeLessThan(1e-5 * (1 + Math.abs(mw)));
    }
    // 相容：q = L Σ w bᵀ e
    let q0 = 0, q1 = 0, q2 = 0;
    for (let k = 0; k < 5; k++) {
      const lw = 100 * w[k];
      q0 += lw * sd[2 * k];
      q1 += lw * -(1 - pts[k]) * sd[2 * k + 1];
      q2 += lw * pts[k] * sd[2 * k + 1];
    }
    expect(Math.abs(q0 - bd[0])).toBeLessThan(1e-8 * (1 + Math.abs(bd[0])));
    expect(Math.abs(q1 - bd[1])).toBeLessThan(1e-8 * (1 + Math.abs(bd[1])));
    expect(Math.abs(q2 - bd[2])).toBeLessThan(1e-8 * (1 + Math.abs(bd[2])));
    // ε0 沿杆长常数（轴力常数）
    for (let k = 1; k < 5; k++) {
      expect(Math.abs(sd[2 * k] - sd[0])).toBeLessThan(1e-9 * (1 + Math.abs(sd[0])));
    }
  });

  it("PDelta2D transform is accepted; constructor / addElement validation", () => {
    expect(new PDelta2D().kind).toBe("PDelta2D");
    expect(new Linear2D().kind).toBe("Linear2D");
    const { m, n1, n2 } = build(new Lobatto({ points: 3 }), new PDelta2D());
    // i/j 非 Node
    expectFeaError(() => m.addElement(new ForceBeamColumn2D({ i: 42 as any, j: n2, section: section() })), "badArgs");
    expectFeaError(() => m.addElement(new ForceBeamColumn2D({ i: n1, j: 7 as any, section: section() })), "badArgs");
    // transform kind 非法
    expectFeaError(
      () => m.addElement(new ForceBeamColumn2D({ i: n1, j: n2, section: section(), transform: { kind: "Nope" } as any })),
      "badArgs",
    );
    // integration 非法（点数越界）
    expectFeaError(
      () => m.addElement(new ForceBeamColumn2D({ i: n1, j: n2, section: section(), integration: { kind: "Legendre", points: 9 } as any })),
      "badArgs",
    );
  });
});
