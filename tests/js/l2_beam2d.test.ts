// SPDX-License-Identifier: MIT OR Apache-2.0
// L2 · elastic beam-column 2D（ElasticBeamColumn2D + Linear2D）— vitest，对拍
// tests/golden/L2_beam2d.json（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { Model, Elastic, Truss, ElasticBeamColumn2D, Linear2D } from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L2_beam2d.json"), "utf8"));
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

interface Spec {
  x2: number;
  y2: number;
  A: number;
  E: number;
  I: number;
  load: { fx?: number; fy?: number; mz?: number };
}

function solve(spec: Spec, solver: string) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, spec.x2, spec.y2);
  n1.fix("ux", "uy", "rz");
  const el = m.addElement(
    new ElasticBeamColumn2D({
      i: n1,
      j: n2,
      A: spec.A,
      E: spec.E,
      I: spec.I,
      transform: new Linear2D(),
    }),
  );
  m.plainPattern().nodalLoad(n2, spec.load);
  const res = m.analysis("static", { solver }).run(1);
  expect(res.iterations).toEqual([1]);
  return {
    disp2: Array.from(n2.disp()),
    reactions: Array.from(m.reactions()),
    force: Array.from(el.force()),
    basicForce: Array.from(el.basicForce()),
    basicDeformation: Array.from(el.basicDeformation()),
    axial: el.axialForce(),
    tag: el.tag,
  };
}

const SOLVERS = ["bandGeneral", "bandSPD", "fullGeneral", "profileSPD", "sparseGeneral", "sparseSYM"];

const HORIZONTAL: Spec = { x2: 120, y2: 0, A: 10, E: 30000, I: 100, load: { fy: -10 } };
const INCLINED: Spec = { x2: 3, y2: 4, A: 2, E: 1000, I: 0.5, load: { fx: 5, fy: -10, mz: 20 } };

describe("L2 · ElasticBeamColumn2D + Linear2D", () => {
  it.each([
    ["horizontal", "horizontal", HORIZONTAL],
    ["inclined", "inclined", INCLINED],
  ] as const)("%s: all solvers match golden", (_name, key, spec) => {
    const V = golden.values[key];
    const gDisp = V.nodeDisp["2"];
    const gR1 = V.reactions["1"];
    const gR2 = V.reactions["2"];
    for (const solver of SOLVERS) {
      const r = solve(spec, solver);
      for (let k = 0; k < 3; k++) {
        expect(close(r.disp2[k], gDisp[k]), `${solver} disp[${k}]: ${r.disp2[k]} vs ${gDisp[k]}`).toBe(true);
        expect(close(r.basicForce[k], V.basicForce[k])).toBe(true);
        expect(close(r.basicDeformation[k], V.basicDeformation[k])).toBe(true);
        expect(close(r.reactions[k], gR1[k])).toBe(true);
        expect(close(r.reactions[3 + k], gR2[k])).toBe(true);
      }
      for (let k = 0; k < 6; k++) {
        expect(close(r.force[k], V.eleForce[k]), `${solver} force[${k}]: ${r.force[k]} vs ${V.eleForce[k]}`).toBe(true);
      }
      expect(r.tag).toBe(1);
      expect(close(r.axial, V.basicForce[0])).toBe(true); // axialForce = N
    }
  });

  it("closed form: uy = −PL³/3EI, rz = −PL²/2EI, reactions [0, P, PL]", () => {
    const r = solve(HORIZONTAL, "bandGeneral");
    const [P, L, E, I] = [10, 120, 30000, 100];
    expect(r.disp2[0]).toBe(0);
    expect(Math.abs(r.disp2[1] + (P * L ** 3) / (3 * E * I))).toBeLessThan(1e-9);
    expect(Math.abs(r.disp2[1] + 1.92)).toBeLessThan(1e-9);
    expect(Math.abs(r.disp2[2] + (P * L ** 2) / (2 * E * I))).toBeLessThan(1e-12);
    expect(Math.abs(r.reactions[1] - 10)).toBeLessThan(1e-9);
    expect(Math.abs(r.reactions[2] - 1200)).toBeLessThan(1e-7);
    expect(Math.abs(r.basicForce[1] - 1200)).toBeLessThan(1e-7);
    expect(Math.abs(r.axial)).toBeLessThan(1e-9);
  });

  it("dof names follow ndm/ndf: rz is dof index 2 in a 2D frame model", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 10, 0);
    n1.fix("ux", "uy", "rz");
    expect(n1.isFixed("rz")).toBe(true);
    expect(n1.isFixed(3)).toBe(true);
    expect(n2.isFixed("rz")).toBe(false);
    expectFeaError(() => n2.isFixed(4), "badArgs");
    expectFeaError(() => n2.fix("rx"), "badArgs");

    const el = m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 100, I: 1 }));
    // 默认 transform = Linear2D；悬臂端受 mz=10：θ_j = ML/EI = 1，v_j = ML²/2EI = 5
    // basicForce = [N, M_i, M_j] = [0, −10, +10]
    m.plainPattern().nodalLoad(n2, { mz: 10 });
    m.analysis("static").run(1);
    expect(Math.abs(n2.disp()[2] - (10 * 10) / (100 * 1))).toBeLessThan(1e-9);
    expect(Math.abs(n2.disp()[1] - (10 * 100) / (2 * 100 * 1))).toBeLessThan(1e-9);
    expect(Math.abs(el.basicForce()[1] + 10)).toBeLessThan(1e-9);
    expect(Math.abs(el.basicForce()[2] - 10)).toBeLessThan(1e-9);
  });

  it("systemMatrix: 6×6 symmetric, rigid modes null, analytic entries", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 3, 4);
    n1.fix("ux", "uy", "rz");
    m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 2, E: 1000, I: 0.5 }));
    const sm: any = m.systemMatrix();
    expect(sm.n).toBe(6);
    const k = new Float64Array(36);
    for (let t = 0; t < sm.values.length; t++) k[sm.rowIndices[t] * 6 + sm.colIndices[t]] += sm.values[t];
    for (let r = 0; r < 6; r++)
      for (let c = 0; c < 6; c++) expect(Math.abs(k[r * 6 + c] - k[c * 6 + r])).toBeLessThan(1e-9);
    const modes = [
      [1, 0, 0, 1, 0, 0],
      [0, 1, 0, 0, 1, 0],
      [0, 0, 1, -4, 3, 1],
    ];
    for (const mode of modes) {
      for (let r = 0; r < 6; r++) {
        let f = 0;
        for (let c = 0; c < 6; c++) f += k[r * 6 + c] * mode[c];
        expect(Math.abs(f)).toBeLessThan(1e-8);
      }
    }
    // EA/L=400, a2=48, a3=120, c=0.6, s=0.8
    expect(Math.abs(k[0] - (400 * 0.36 + 48 * 0.64))).toBeLessThan(1e-9);
    expect(Math.abs(k[1] - (400 - 48) * 0.48)).toBeLessThan(1e-9);
    expect(Math.abs(k[2] + 120 * 0.8)).toBeLessThan(1e-9);
  });

  it("errors: bad args / nonFinite / unimplemented / addElement dispatch", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 3, 4);
    expectFeaError(() => new ElasticBeamColumn2D({ i: n1, j: n2, A: 0, E: 1, I: 1 }), "badArgs");
    expectFeaError(() => new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: -1, I: 1 }), "badArgs");
    expectFeaError(() => new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 1, I: NaN }), "nonFinite");
    // M2-05b：PDelta2D 已支持（几何变换在 addElement 时生效）
    expect(() => new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 1, I: 1, transform: { kind: "PDelta2D" } as any })).not.toThrow();
    expectFeaError(() => new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 1, I: 1, transform: { kind: "Bogus" } as any }), "badArgs");
    expectFeaError(() => new ElasticBeamColumn2D({ i: 42 as any, j: n2, A: 1, E: 1, I: 1 }), "badArgs");
    expectFeaError(() => m.addElement({ kind: "Nope" } as any), "badArgs");
    expectFeaError(() => m.addElement(null as any), "badArgs");

    // ndf=2 模型不能用梁
    const m2 = new Model({ ndm: 2, ndf: 2 });
    const a1 = m2.addNode(1, 0, 0);
    const a2 = m2.addNode(2, 1, 0);
    expectFeaError(() => m2.addElement(new ElasticBeamColumn2D({ i: a1, j: a2, A: 1, E: 1, I: 1 })), "badArgs");
    // ndm=3 模型不能用 2D 梁
    const m3 = new Model({ ndm: 3, ndf: 3 });
    const b1 = m3.addNode(1, 0, 0, 0);
    const b2 = m3.addNode(2, 1, 0, 0);
    expectFeaError(() => m3.addElement(new ElasticBeamColumn2D({ i: b1, j: b2, A: 1, E: 1, I: 1 })), "badArgs");

    // 零长度
    const m4 = new Model({ ndm: 2, ndf: 3 });
    const z1 = m4.addNode(1, 1, 1);
    const z2 = m4.addNode(2, 1, 1);
    expectFeaError(() => m4.addElement(new ElasticBeamColumn2D({ i: z1, j: z2, A: 1, E: 1, I: 1 })), "badArgs");

    // Truss 没有 basicForce → unimplemented
    const mt = new Model({ ndm: 2, ndf: 2 });
    const t1 = mt.addNode(1, 0, 0);
    const t2 = mt.addNode(2, 1, 0);
    const tr = mt.addElement(new Truss({ i: t1, j: t2, A: 1, material: new Elastic({ E: 100 }) }));
    expectFeaError(() => tr.basicForce(), "unimplemented");
    expectFeaError(() => tr.basicDeformation(), "unimplemented");
  });
});
