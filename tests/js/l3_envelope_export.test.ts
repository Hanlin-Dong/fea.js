// SPDX-License-Identifier: MIT OR Apache-2.0
// L3 · M3-06：EnvelopeRecorder（包络极值 + 首次时刻）与二进制矩阵导出（COO ArrayBuffer）。
import { describe, expect, it } from "vitest";
import {
  Model,
  Elastic,
  Truss,
  ConstantSeries,
  LinearSeries,
  Newmark,
  Linear,
  LoadControl,
} from "fea.js";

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

function buildSdof(series: ConstantSeries | LinearSeries = new ConstantSeries()) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  n2.mass({ ux: 1 });
  const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  m.plainPattern(series).nodalLoad(n2, { fx: 1 });
  return { m, n1, n2, el };
}

function decode(buf: ArrayBuffer) {
  const dv = new DataView(buf);
  const n = dv.getUint32(0, true);
  const nnz = dv.getUint32(4, true);
  expect(buf.byteLength).toBe(8 + 16 * nnz);
  return {
    n,
    nnz,
    values: new Float64Array(buf, 8, nnz),
    rows: new Uint32Array(buf, 8 + 8 * nnz, nnz),
    cols: new Uint32Array(buf, 8 + 12 * nnz, nnz),
  };
}

describe("L3 · EnvelopeRecorder + binary matrix export (M3-06)", () => {
  it("envelopeRecorder tracks max/min/absMax and first-occurrence times like the recorder history", () => {
    const { m, n2 } = buildSdof();
    m.rayleigh({ alphaM: 0.2 });
    const rec = m.recorder({ node: n2, dof: "ux", response: "disp" });
    const env = m.envelopeRecorder({ node: n2, dof: "ux", response: "disp" });
    expect(env.length).toBe(0);
    expect(Number.isNaN(env.max())).toBe(true);
    expect(Number.isNaN(env.min())).toBe(true);
    expect(Number.isNaN(env.absMax())).toBe(true);
    expect(Number.isNaN(env.maxTime())).toBe(true);
    const a = m.analysis("transient", { dt: 0.05, integrator: new Newmark() });
    a.run(40);
    const t = rec.times();
    const v = rec.values();
    expect(v.length).toBe(40);
    let mx = NaN;
    let mxt = NaN;
    let mn = NaN;
    let mnt = NaN;
    let ax = NaN;
    let axt = NaN;
    for (let k = 0; k < v.length; k++) {
      const val = v[k];
      const tk = t[k];
      if (Number.isNaN(mx) || val > mx) {
        mx = val;
        mxt = tk;
      }
      if (Number.isNaN(mn) || val < mn) {
        mn = val;
        mnt = tk;
      }
      if (Number.isNaN(ax) || Math.abs(val) > Math.abs(ax)) {
        ax = val;
        axt = tk;
      }
    }
    expect(env.length).toBe(40);
    expect(env.max()).toBe(mx);
    expect(env.maxTime()).toBe(mxt);
    expect(env.min()).toBe(mn);
    expect(env.minTime()).toBe(mnt);
    expect(env.absMax()).toBe(ax);
    expect(env.absMaxTime()).toBe(axt);
    expect(env.max()).toBeGreaterThan(env.min() + 1e-3);

    // clear：空包络 → NaN、length 0；后续步继续记录
    env.clear();
    expect(env.length).toBe(0);
    expect(Number.isNaN(env.max())).toBe(true);
    expect(Number.isNaN(env.minTime())).toBe(true);
    expect(Number.isNaN(env.absMax())).toBe(true);
    a.run(2);
    expect(env.length).toBe(2);
    expect(env.max()).toBe(rec.values()[41]);
  });

  it("element axialForce envelope over static steps and option contract", () => {
    const { m, n1, n2, el } = buildSdof(new LinearSeries());
    const env = m.envelopeRecorder({ element: el, field: "axialForce" });
    const a = m.analysis("static", { integrator: new LoadControl({ stepSize: 0.5 }) });
    a.run(3);
    expect(env.length).toBe(3);
    expect(env.min()).toBeCloseTo(0.5, 12);
    expect(env.max()).toBeCloseTo(1.5, 12);
    expect(env.maxTime()).toBeCloseTo(1.5, 12);
    expect(env.minTime()).toBeCloseTo(0.5, 12);
    expect(env.absMax()).toBeCloseTo(1.5, 12);

    // 校验（与 recorder 同契约）
    expect(() => m.envelopeRecorder({ node: n2, dof: "ux" })).not.toThrow();
    expect(() => m.envelopeRecorder({ element: el, field: "axialForce" })).not.toThrow();
    expectFeaError(() => (m as any).envelopeRecorder({}), "badArgs");
    expectFeaError(() => (m as any).envelopeRecorder({ node: n2 }), "badArgs");
    expectFeaError(
      () => m.envelopeRecorder({ node: n2, dof: "ux", response: "nope" as any }),
      "badArgs",
    );
    expectFeaError(() => (m as any).envelopeRecorder({ node: n2, dof: "ux", bogus: 1 }), "badArgs");
    expectFeaError(
      () => (m as any).envelopeRecorder({ node: n2, element: el, dof: "ux", field: "axialForce" }),
      "badArgs",
    );
    expectFeaError(() => (m as any).envelopeRecorder({ element: el, field: "nope" }), "badArgs");
    expectFeaError(() => (m as any).envelopeRecorder({ element: el }), "badArgs");
    expectFeaError(() => (m as any).envelopeRecorder({ node: n2, dof: "uz" }), "badArgs");
    expectFeaError(() => (m as any).envelopeRecorder(3), "badArgs");
    expectFeaError(() => (m as any).envelopeRecorder({ node: el, dof: "ux" }), "badArgs");
    expectFeaError(() => (m as any).envelopeRecorder({ element: n1, field: "axialForce" }), "badArgs");
  });

  it("systemMatrix({ binary: true }) returns the documented little-endian COO ArrayBuffer", () => {
    const { m } = buildSdof();
    const coo = m.systemMatrix();
    const buf = m.systemMatrix({ binary: true });
    expect(buf).toBeInstanceOf(ArrayBuffer);
    const d = decode(buf);
    expect(d.n).toBe(coo.n);
    expect(d.nnz).toBe(coo.values.length);
    for (let k = 0; k < d.nnz; k++) {
      expect(d.values[k]).toBe(coo.values[k]);
      expect(d.rows[k]).toBe(coo.rowIndices[k]);
      expect(d.cols[k]).toBe(coo.colIndices[k]);
    }
    // {} / binary:false → 同 COO 对象
    expect(m.systemMatrix({}).values.length).toBe(coo.values.length);
    expect(m.systemMatrix({ binary: false }).n).toBe(coo.n);
    // 默认（无参）仍是 COO 对象
    expect(coo.values).toBeInstanceOf(Float64Array);
    expect(coo.rowIndices).toBeInstanceOf(Uint32Array);
    expect(coo.colIndices).toBeInstanceOf(Uint32Array);
  });

  it("massMatrix({ binary: true }) matches massMatrix() and shares option validation", () => {
    const { m, n2 } = buildSdof();
    n2.mass({ ux: 0.5 });
    const coo = m.massMatrix();
    const buf = m.massMatrix({ binary: true });
    expect(buf).toBeInstanceOf(ArrayBuffer);
    const d = decode(buf);
    expect(d.n).toBe(coo.n);
    expect(d.nnz).toBe(coo.values.length);
    for (let k = 0; k < d.nnz; k++) {
      expect(d.values[k]).toBe(coo.values[k]);
      expect(d.rows[k]).toBe(coo.rowIndices[k]);
      expect(d.cols[k]).toBe(coo.colIndices[k]);
    }
    expect(m.massMatrix({ binary: false }).n).toBe(coo.n);

    // 选项校验
    expectFeaError(() => m.systemMatrix({ binary: "yes" } as any), "badArgs");
    expectFeaError(() => m.systemMatrix({ bogus: 1 } as any), "badArgs");
    expectFeaError(() => (m as any).systemMatrix(3), "badArgs");
    expectFeaError(() => (m as any).systemMatrix([]), "badArgs");
    expectFeaError(() => m.massMatrix({ binary: 1 } as any), "badArgs");
    expectFeaError(() => m.massMatrix({ bogus: 1 } as any), "badArgs");
    expectFeaError(() => (m as any).massMatrix("binary"), "badArgs");
    // null / undefined 边界：{ binary: null } → badArgs；{ binary: undefined } 缺省；顶层 null 视为无选项
    expectFeaError(() => m.systemMatrix({ binary: null } as any), "badArgs");
    expectFeaError(() => m.massMatrix({ binary: null } as any), "badArgs");
    expect((m.systemMatrix({ binary: undefined } as any) as any).n).toBe(coo.n);
    expect((m.systemMatrix(null as any) as any).n).toBe(coo.n);
    expect((m.massMatrix(null as any) as any).n).toBe(coo.n);
  });
});
