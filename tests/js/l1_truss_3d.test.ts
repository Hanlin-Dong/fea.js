// SPDX-License-Identifier: MIT OR Apache-2.0
// L1 · 3D 桁架 — JS 类 API 端到端（ndm=3, ndf=3）→ 对拍 tests/golden/L1_truss_3d.json。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { Model, Elastic, Truss } from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L1_truss_3d.json"), "utf8"));
const V = golden.values;
const rtol: number = golden.tolerance.rtol;
const atol: number = golden.tolerance.atol;
const close = (a: number, b: number) => Math.abs(a - b) <= atol + rtol * Math.max(Math.abs(a), Math.abs(b));

function solve(solver: string) {
  const m = new Model({ ndm: 3, ndf: 3 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, 4, 0, 0);
  const n3 = m.addNode(3, 0, 4, 0);
  const n4 = m.addNode(4, 1.5, 1.5, 3);
  for (const n of [n1, n2, n3]) n.fix("all");

  const steel = new Elastic({ E: 29000 });
  const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 2.0, material: steel }));
  const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 1.5, material: steel }));
  const e3 = m.addElement(new Truss({ i: n3, j: n4, A: 1.5, material: steel }));

  const pat = m.plainPattern();
  pat.nodalLoad(n4, { fx: 10, fy: -5, fz: -20 });

  const r = m.analysis("static", { solver }).run(1);
  expect(r.ok).toBe(true);
  return {
    u4: Array.from(n4.disp()),
    reactions: Array.from(m.reactions()),
    axial: [e1.axialForce(), e2.axialForce(), e3.axialForce()],
  };
}

describe("L1 · 3D truss (ndm=3 ndf=3)", () => {
  const solvers = ["bandGeneral", "bandSPD", "fullGeneral", "profileSPD", "sparseGeneral", "sparseSYM"];
  const gR = [1, 2, 3].flatMap((n) => V.reactions[String(n)] as number[]);

  it.each(solvers)("solver %s matches golden", (solver) => {
    const r = solve(solver);
    for (let k = 0; k < 3; k++) expect(close(r.u4[k], V.nodeDisp["4"][k])).toBe(true);
    for (let k = 0; k < 9; k++) expect(close(r.reactions[k], gR[k])).toBe(true);
    expect(Math.abs(r.reactions[9])).toBeLessThan(1e-9); // free dof reaction ≈ 0
    for (let k = 0; k < 3; k++) expect(close(r.axial[k], V.eleAxialForce[String(k + 1)])).toBe(true);
  });

  it("global equilibrium: ΣR + ΣP = 0", () => {
    const { reactions: R } = solve("bandGeneral");
    let sx = 0,
      sy = 0,
      sz = 0;
    for (let k = 0; k < 12; k += 3) {
      sx += R[k];
      sy += R[k + 1];
      sz += R[k + 2];
    }
    expect(Math.abs(sx + 10)).toBeLessThan(1e-8);
    expect(Math.abs(sy - 5)).toBeLessThan(1e-8);
    expect(Math.abs(sz - 20)).toBeLessThan(1e-8);
  });
});
