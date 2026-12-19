// SPDX-License-Identifier: MIT OR Apache-2.0
// L2 · PDelta2D — ElasticBeamColumn2D / DispBeamColumn2D / ForceBeamColumn2D × {Linear2D, PDelta2D}
// 对拍 tests/golden/L2_pdelta.json（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Elastic,
  FiberSection,
  RectPatch,
  ElasticBeamColumn2D,
  DispBeamColumn2D,
  ForceBeamColumn2D,
  Lobatto,
  Linear2D,
  PDelta2D,
  ConstantSeries,
  LoadControl,
  NewtonRaphson,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L2_pdelta.json"), "utf8"));
const rtol: number = golden.tolerance.rtol;
const atol: number = golden.tolerance.atol;
const close = (a: number, b: number) => Math.abs(a - b) <= atol + rtol * Math.max(Math.abs(a), Math.abs(b));

const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });

function build(kind: "elastic" | "disp" | "force", pdelta: boolean) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 100);
  n1.fix("all");
  const transform = pdelta ? new PDelta2D() : new Linear2D();
  if (kind === "elastic") {
    m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 10, E: 30000, I: 100, transform }));
  } else {
    const sec = new FiberSection({
      patches: [
        new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 10, nz: 1, material: new Elastic({ E: 30000 }) }),
      ],
    });
    const integration = new Lobatto({ points: 5 });
    if (kind === "disp") {
      m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: sec, integration, transform }));
    } else {
      m.addElement(new ForceBeamColumn2D({ i: n1, j: n2, section: sec, integration, transform }));
    }
  }
  return { m, n1, n2 };
}

function pdeltaCase(kind: "elastic" | "disp" | "force", pdelta: boolean, key: string) {
  const want = golden.values[key];
  const { m, n2 } = build(kind, pdelta);

  // 1) 轴向 −80（Constant 序列，LoadControl 1.0 → t = 1）
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: -80 });
  const r0 = m.analysis("static", { algorithm: newton() }).run(1);
  expect(close(r0.time, 1.0)).toBe(true);
  let d = n2.disp();
  let r = m.reactions();
  for (let i = 0; i < 3; i++) {
    const nm = ["ux", "uy", "rz"][i];
    expect(close(d[i], want.axial[nm]), `${key} axial ${nm} ${d[i]} vs ${want.axial[nm]}`).toBe(true);
  }
  for (let i = 0; i < 3; i++) {
    const nm = ["R1x", "R1y", "R1z"][i];
    expect(close(r[i], want.axial[nm]), `${key} axial ${nm} ${r[i]} vs ${want.axial[nm]}`).toBe(true);
  }

  // 2) 侧向 Fx=1（Linear）+ LoadControl 0.25 × 8
  m.plainPattern().nodalLoad(n2, { fx: 1 });
  const a = m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() });
  for (let k = 0; k < want.steps.length; k++) {
    const res = a.run(1);
    const w = want.steps[k];
    d = n2.disp();
    r = m.reactions();
    expect(close(res.time, w.t), `${key} step ${k + 1}: t ${res.time} vs ${w.t}`).toBe(true);
    for (let i = 0; i < 3; i++) {
      const nm = ["ux", "uy", "rz"][i];
      expect(close(d[i], w[nm]), `${key} step ${k + 1}: ${nm} ${d[i]} vs ${w[nm]}`).toBe(true);
    }
    for (let i = 0; i < 3; i++) {
      const nm = ["R1x", "R1y", "R1z"][i];
      expect(close(r[i], w[nm]), `${key} step ${k + 1}: ${nm} ${r[i]} vs ${w[nm]}`).toBe(true);
    }
  }
}

describe("L2 · PDelta2D (geometric transformation)", () => {
  for (const [kind, pdelta, key] of [
    ["elastic", false, "elastic_linear"],
    ["elastic", true, "elastic_pdelta"],
    ["disp", false, "disp_linear"],
    ["disp", true, "disp_pdelta"],
    ["force", false, "force_linear"],
    ["force", true, "force_pdelta"],
  ] as const) {
    it(`${key}: axial + 8 lateral LoadControl steps match golden`, () => {
      pdeltaCase(kind, pdelta, key);
    });
  }

  it("PDelta softens lateral stiffness by 3EI/L³ → 3EI/L³ + N/L while axial is unchanged", () => {
    const run = (pdelta: boolean) => {
      const { m, n2 } = build("elastic", pdelta);
      m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: -80 });
      m.analysis("static", { algorithm: newton() }).run(1);
      m.plainPattern().nodalLoad(n2, { fx: 1 });
      m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() }).run(8);
      return n2.disp();
    };
    const dl = run(false);
    const dp = run(true);
    expect(Math.abs(dl[1] - dp[1])).toBeLessThan(1e-12); // uy 不变
    expect(dp[0]).toBeGreaterThan(dl[0]); // 横向位移放大
    expect(Math.abs(dp[0] / dl[0] - 9 / 8.2)).toBeLessThan(1e-9); // 3EI/L³ = 9, N/L = −0.8
  });
});
