// SPDX-License-Identifier: MIT OR Apache-2.0
// L1 · 查询类 API — isFixed() / el.force() / m.systemMatrix()（vitest，node）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { Model, Elastic, Truss } from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L1_example1_1.json"), "utf8"));
const close = (a: number, b: number, tol = 1e-9) => Math.abs(a - b) <= tol * Math.max(1, Math.abs(a), Math.abs(b));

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

function dense(sm: any) {
  const { n, values, rowIndices, colIndices } = sm;
  const k = new Float64Array(n * n);
  for (let t = 0; t < values.length; t++) k[rowIndices[t] * n + colIndices[t]] += values[t];
  return k;
}

describe("L1 · query API (isFixed / force / systemMatrix)", () => {
  it("single bar: isFixed, force, systemMatrix", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 2, 0);
    n1.fix("ux", "uy");
    n2.fix("uy");
    const e = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
    m.plainPattern().nodalLoad(n2, { fx: 50 });

    // isFixed
    expect(n1.isFixed("ux")).toBe(true);
    expect(n1.isFixed(2)).toBe(true);
    expect(n2.isFixed("uy")).toBe(true);
    expect(n2.isFixed("ux")).toBe(false);
    expect(n2.isFixed(1)).toBe(false);
    expectFeaError(() => n2.isFixed("bogus"), "badArgs");
    expectFeaError(() => n2.isFixed(3), "badArgs"); // ndf=2 → dof 3 越界
    expectFeaError(() => n2.isFixed(NaN), "nonFinite");

    // systemMatrix（EA/L = 50）
    const sm: any = m.systemMatrix();
    expect(sm.n).toBe(4);
    expect(sm.values).toBeInstanceOf(Float64Array);
    expect(sm.rowIndices).toBeInstanceOf(Uint32Array);
    expect(sm.colIndices).toBeInstanceOf(Uint32Array);
    const k = dense(sm);
    const want = [50, 0, -50, 0, 0, 0, 0, 0, -50, 0, 50, 0, 0, 0, 0, 0];
    for (let i = 0; i < 16; i++) expect(Math.abs(k[i] - want[i])).toBeLessThan(1e-12);

    // run → el.force() = [-50, 0, +50, 0]
    m.analysis("static").run(1);
    const f = e.force();
    expect(f).toBeInstanceOf(Float64Array);
    expect(f.length).toBe(4);
    const wantF = [-50, 0, 50, 0];
    for (let i = 0; i < 4; i++) expect(close(f[i], wantF[i])).toBe(true);
    expect(Object.is(f[1], 0)).toBe(true); // 没有 -0
  });

  it("Example 1.1: force ↔ golden reactions; systemMatrix symmetric, row-sum 0, K·u = R + P", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 144, 0);
    const n3 = m.addNode(3, 168, 0);
    const n4 = m.addNode(4, 72, 96);
    n1.fix("ux", "uy");
    n2.fix("ux", "uy");
    n3.fix("ux", "uy");
    const steel = new Elastic({ E: 3000 });
    const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
    m.addElement(new Truss({ i: n2, j: n4, A: 5, material: steel }));
    m.addElement(new Truss({ i: n3, j: n4, A: 5, material: steel }));
    m.plainPattern().nodalLoad(n4, { fx: 100, fy: -50 });
    m.analysis("static", { solver: "bandSPD" }).run(1);

    // 节点 1 只连单元 1 且无外载 ⇒ 单元 1 i 端节点力 == golden 节点 1 反力
    const r1: number[] = golden.values.reactions["1"];
    const f = e1.force();
    expect(f.length).toBe(4);
    expect(close(f[0], r1[0])).toBe(true);
    expect(close(f[1], r1[1])).toBe(true);
    expect(close(f[2], -f[0])).toBe(true);
    expect(close(f[3], -f[1])).toBe(true);
    expect(close(Math.hypot(f[0], f[1]), Math.abs(golden.values.eleAxialForce["1"]))).toBe(true);

    const sm: any = m.systemMatrix();
    expect(sm.n).toBe(8);
    const n = sm.n;
    const k = dense(sm);
    for (let i = 0; i < n; i++) {
      let rowSum = 0;
      for (let j = 0; j < n; j++) {
        expect(Math.abs(k[i * n + j] - k[j * n + i])).toBeLessThan(1e-8);
        rowSum += k[i * n + j];
      }
      expect(Math.abs(rowSum)).toBeLessThan(1e-8); // 刚体平动零能
    }
    const u = [...n1.disp(), ...n2.disp(), ...n3.disp(), ...n4.disp()];
    const r = Array.from(m.reactions()) as number[];
    const p = [0, 0, 0, 0, 0, 0, 100, -50];
    for (let i = 0; i < n; i++) {
      let ku = 0;
      for (let j = 0; j < n; j++) ku += k[i * n + j] * u[j];
      expect(Math.abs(ku - (r[i] + p[i]))).toBeLessThan(1e-7);
    }
  });
});
