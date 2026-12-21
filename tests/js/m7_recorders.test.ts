// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-07 · recorder 更多单元字段（field + component）+ 快照保留 recorder / envelope 历史。
import { describe, expect, it } from "vitest";
import {
  Model,
  DispBeamColumn2D,
  Elastic,
  ElasticBeamColumn2D,
  ElasticIsotropic,
  ElasticMembranePlateSection,
  FiberSection,
  ForceBeamColumn2D,
  FourNodeQuad,
  Legendre,
  Linear,
  LoadControl,
  NewtonRaphson,
  RectPatch,
  ShellMITC4,
  Tri31,
  Truss,
  ZeroLengthSection,
} from "fea.js";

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

const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });

function runLinear(m: any, steps: number) {
  m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1 }),
    algorithm: new Linear(),
  }).run(steps);
}

function runNewton(m: any, steps: number) {
  m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1 }),
    algorithm: newton(),
  }).run(steps);
}

function arr(x: ArrayLike<number>): number[] {
  return Array.from(x);
}

// ---------------------------------------------------------------------------
// 模型
// ---------------------------------------------------------------------------

/** 2D 弹性梁（单单元）：axialForce / basicForce(3) / basicDeformation(3)。 */
function buildBeam2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 3);
  n1.fix("all");
  const el = m.addElement(
    new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 1000, I: 0.01 }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 0.2, fy: -0.1, mz: 0.05 });
  return { m, n1, n2, el };
}

/** 2D 纤维梁（位移法，Legendre 3 点）：sectionForce/sectionDeformation 6 元。 */
function buildDispBeam2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 3);
  n1.fix("all");
  const sec = new FiberSection({
    patches: [
      new RectPatch({
        yI: -1,
        zI: -1,
        yJ: 1,
        zJ: 1,
        ny: 2,
        nz: 1,
        material: new Elastic({ E: 1000 }),
      }),
    ],
    layers: [],
  });
  const el = m.addElement(
    new DispBeamColumn2D({
      i: n1,
      j: n2,
      section: sec,
      integration: new Legendre({ points: 3 }),
    }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 0.2, fy: -0.1, mz: 0.05 });
  return { m, n1, n2, el };
}

/** 2D 力法纤维梁（Legendre 3 点）：basic/basicDeformation 3 元、section* 6 元。 */
function buildForceBeam2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 3);
  n1.fix("all");
  const sec = new FiberSection({
    patches: [
      new RectPatch({
        yI: -1,
        zI: -1,
        yJ: 1,
        zJ: 1,
        ny: 2,
        nz: 1,
        material: new Elastic({ E: 1000 }),
      }),
    ],
    layers: [],
  });
  const el = m.addElement(
    new ForceBeamColumn2D({
      i: n1,
      j: n2,
      section: sec,
      integration: new Legendre({ points: 3 }),
    }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 0.2, fy: -0.1, mz: 0.05 });
  return { m, n1, n2, el };
}

/** 2D 零长度截面单元：只实现 basicForce/basicDeformation（无 axialForce）。 */
function buildZeroLengthSection() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 0);
  n1.fix("all");
  n2.fix("uy");
  const sec = new FiberSection({
    patches: [
      new RectPatch({
        yI: -1,
        zI: -1,
        yJ: 1,
        zJ: 1,
        ny: 2,
        nz: 1,
        material: new Elastic({ E: 1000 }),
      }),
    ],
    layers: [],
  });
  const el = m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: sec }));
  m.plainPattern().nodalLoad(n2, { fx: 1 });
  return { m, el };
}

/** 2D 四节点平面单元（PlaneStress，2×2 Gauss → 12 元）。 */
function buildQuad() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  const n3 = m.addNode(3, 1, 1);
  const n4 = m.addNode(4, 0, 1);
  n1.fix("ux", "uy");
  n2.fix("uy");
  n4.fix("ux");
  const el = m.addElement(
    new FourNodeQuad({
      nodes: [n1, n2, n3, n4],
      thickness: 1,
      type: "PlaneStress",
      material: new ElasticIsotropic({ E: 1000, nu: 0.3 }),
    }),
  );
  m.plainPattern().nodalLoad(n3, { fx: 1, fy: 0.5 });
  return { m, el };
}

/** 2D 三节点三角形（1 GP → 3 元）。 */
function buildTri31() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  const n3 = m.addNode(3, 0, 1);
  n1.fix("ux", "uy");
  n2.fix("uy");
  n3.fix("ux");
  const el = m.addElement(
    new Tri31({
      nodes: [n1, n2, n3],
      thickness: 1,
      type: "PlaneStrain",
      material: new ElasticIsotropic({ E: 1000, nu: 0.25 }),
    }),
  );
  m.plainPattern().nodalLoad(n2, { fy: 1 });
  m.plainPattern().nodalLoad(n3, { fx: 1 });
  return { m, el };
}

/** 3D 壳（ShellMITC4，4 GP × 6 → 24 元）。 */
function buildShell() {
  const m = new Model({ ndm: 3, ndf: 6 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, 1, 0, 0);
  const n3 = m.addNode(3, 1, 1, 0);
  const n4 = m.addNode(4, 0, 1, 0);
  n1.fix("all");
  n4.fix("all");
  const el = m.addElement(
    new ShellMITC4({
      nodes: [n1, n2, n3, n4],
      section: new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.2 }),
    }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 0.1, fz: 0.2, mz: 0.05 });
  return { m, el };
}

// ---------------------------------------------------------------------------
// 1. 字段与 ElementRef 查询一致
// ---------------------------------------------------------------------------

describe("M7-07 · recorder element fields / component", () => {
  it("beam axialForce / basicForce / basicDeformation match ElementRef queries", () => {
    const { m, el } = buildBeam2d();
    const rAx = m.recorder({ element: el, field: "axialForce" });
    const rBf = [0, 1, 2].map((c) =>
      m.recorder({ element: el, field: "basicForce", component: c }),
    );
    const rBd = [0, 1, 2].map((c) =>
      m.recorder({ element: el, field: "basicDeformation", component: c }),
    );
    runLinear(m, 2);
    expect(rAx.length).toBe(2);
    expect(rAx.times()).toEqual(new Float64Array([1, 2]));
    expect(rAx.values()[1]).toBe(el.axialForce());
    const bf = el.basicForce();
    const bd = el.basicDeformation();
    expect(bf.length).toBe(3);
    expect(bd.length).toBe(3);
    for (let c = 0; c < 3; c++) {
      expect(rBf[c].values()[1]).toBe(bf[c]);
      expect(rBd[c].values()[1]).toBe(bd[c]);
    }
    expect(rAx.values()[1]).toBe(bf[0]);
  });

  it("dispBeam sectionForce / sectionDeformation components match ElementRef", () => {
    const { m, el } = buildDispBeam2d();
    const rAx = m.recorder({ element: el, field: "axialForce" });
    const rSf0 = m.recorder({ element: el, field: "sectionForce", component: 0 });
    const rSf5 = m.recorder({ element: el, field: "sectionForce", component: 5 });
    const rSd1 = m.recorder({ element: el, field: "sectionDeformation", component: 1 });
    runNewton(m, 2);
    expect(rAx.length).toBe(2);
    expect(rSf0.length).toBe(2);
    expect(rSf0.times()).toEqual(new Float64Array([1, 2]));
    expect(rAx.values()[1]).toBe(el.axialForce());
    const sf = el.sectionForce();
    const sd = el.sectionDeformation();
    expect(sf.length).toBe(6);
    expect(sd.length).toBe(6);
    expect(rSf0.values()[1]).toBe(sf[0]);
    expect(rSf5.values()[1]).toBe(sf[5]);
    expect(rSd1.values()[1]).toBe(sd[1]);
  });

  it("stress / strain fields match ElementRef on quad, tri31, shell", () => {
    // FourNodeQuad：12 元
    {
      const { m, el } = buildQuad();
      const rS0 = m.recorder({ element: el, field: "stress", component: 0 });
      const rS11 = m.recorder({ element: el, field: "stress", component: 11 });
      const rE2 = m.recorder({ element: el, field: "strain", component: 2 });
      const rE11 = m.recorder({ element: el, field: "strain", component: 11 });
      runLinear(m, 1);
      const stress = el.stress();
      const strain = el.strain();
      expect(stress.length).toBe(12);
      expect(strain.length).toBe(12);
      expect(rS0.values()[0]).toBe(stress[0]);
      expect(rS11.values()[0]).toBe(stress[11]);
      expect(rE2.values()[0]).toBe(strain[2]);
      expect(rE11.values()[0]).toBe(strain[11]);
    }
    // Tri31：3 元
    {
      const { m, el } = buildTri31();
      const rS2 = m.recorder({ element: el, field: "stress", component: 2 });
      const rE0 = m.recorder({ element: el, field: "strain", component: 0 });
      runLinear(m, 1);
      expect(el.stress().length).toBe(3);
      expect(el.strain().length).toBe(3);
      expect(rS2.values()[0]).toBe(el.stress()[2]);
      expect(rE0.values()[0]).toBe(el.strain()[0]);
    }
    // ShellMITC4：24 元
    {
      const { m, el } = buildShell();
      const rS23 = m.recorder({ element: el, field: "stress", component: 23 });
      const rE7 = m.recorder({ element: el, field: "strain", component: 7 });
      runLinear(m, 1);
      const stress = el.stress();
      const strain = el.strain();
      expect(stress.length).toBe(24);
      expect(strain.length).toBe(24);
      expect(rS23.values()[0]).toBe(stress[23]);
      expect(rE7.values()[0]).toBe(strain[7]);
    }
  });

  // -------------------------------------------------------------------------
  // 2. 选项契约 / 校验
  // -------------------------------------------------------------------------

  it("option contract: unknown field/key, unsupported field, invalid component, overflow", () => {
    const { m, n2, el } = buildBeam2d();
    // 合法：component 缺省 / null / undefined → 0；支持字段
    expect(() => m.recorder({ element: el, field: "basicForce" })).not.toThrow();
    expect(() =>
      m.recorder({ element: el, field: "basicForce", component: 2 }),
    ).not.toThrow();
    expect(() =>
      (m as any).recorder({ element: el, field: "basicForce", component: null }),
    ).not.toThrow();
    expect(() =>
      (m as any).recorder({ element: el, field: "basicDeformation", component: undefined }),
    ).not.toThrow();
    expect(() => m.envelopeRecorder({ element: el, field: "basicForce", component: 1 })).not.toThrow();

    // 未知字段 / 未知键 / 错类型
    for (const opts of [
      { element: el, field: "nope" },
      { element: el, field: "stress" }, // 弹性梁不支持
      { element: el, field: "sectionForce" },
      { element: el, field: "basicForce", bogus: 1 },
      { element: el }, // 缺 field
      { element: el, field: 3 },
      { element: n2, field: "axialForce" }, // 错类型句柄
      { node: n2, dof: "ux", component: 0 }, // component 只属 element
      { node: n2, dof: "ux", field: "axialForce" },
      { node: n2, dof: "ux", bogus: 1 },
      {}, // 无 node/element
      { node: n2, element: el, dof: "ux", field: "axialForce" }, // 二者都给
    ]) {
      expectFeaError(() => (m as any).recorder(opts), "badArgs");
      expectFeaError(() => (m as any).envelopeRecorder(opts), "badArgs");
    }

    // component 非负整数校验
    for (const bad of [-1, 1.5, NaN, Infinity, -Infinity, "0", true, {}]) {
      expectFeaError(
        () => (m as any).recorder({ element: el, field: "basicForce", component: bad }),
        "badArgs",
      );
      expectFeaError(
        () => (m as any).envelopeRecorder({ element: el, field: "basicForce", component: bad }),
        "badArgs",
      );
    }

    // component 越界（basicForce 长 3 → 3 越界；axialForce 标量 → 1 越界）
    let e = expectFeaError(
      () => m.recorder({ element: el, field: "basicForce", component: 3 }),
      "badArgs",
    );
    expect(String(e.message)).toContain("component 3");
    expect(String(e.message)).toContain("length 3");
    e = expectFeaError(
      () => m.recorder({ element: el, field: "axialForce", component: 1 }),
      "badArgs",
    );
    expect(String(e.message)).toContain("axialForce");
    expect(String(e.message)).toContain("out of range");
    e = expectFeaError(
      () => m.envelopeRecorder({ element: el, field: "basicDeformation", component: 3 }),
      "badArgs",
    );
    expect(String(e.message)).toContain("length 3");

    // 不支持字段消息含元素 tag 与 field
    const t = new Model({ ndm: 2, ndf: 2 });
    const t1 = t.addNode(1, 0, 0);
    const t2 = t.addNode(2, 1, 0);
    t1.fix("all");
    t2.fix("uy");
    const truss = t.addElement(
      new Truss({ i: t1, j: t2, A: 1, material: new Elastic({ E: 100 }) }),
    );
    for (const field of [
      "basicForce",
      "basicDeformation",
      "sectionForce",
      "sectionDeformation",
      "stress",
      "strain",
    ]) {
      e = expectFeaError(() => t.recorder({ element: truss, field: field as any }), "badArgs");
      expect(String(e.message)).toContain("element 1");
      expect(String(e.message)).toContain(field);
      expect(String(e.message)).toContain("does not support field");
      expectFeaError(() => t.envelopeRecorder({ element: truss, field: field as any }), "badArgs");
    }
    expect(() => t.recorder({ element: truss, field: "axialForce" })).not.toThrow();
  });

  // -------------------------------------------------------------------------
  // 3. Envelope 新字段
  // -------------------------------------------------------------------------

  it("envelopeRecorder tracks new element fields and NaN getters on empty", () => {
    const { m, el } = buildDispBeam2d();
    const spec = { element: el, field: "sectionForce" as const, component: 1 };
    const rec = m.recorder(spec);
    const env = m.envelopeRecorder(spec);
    expect(env.length).toBe(0);
    expect(Number.isNaN(env.max())).toBe(true);
    expect(Number.isNaN(env.min())).toBe(true);
    expect(Number.isNaN(env.maxTime())).toBe(true);
    expect(Number.isNaN(env.minTime())).toBe(true);
    expect(Number.isNaN(env.absMax())).toBe(true);
    expect(Number.isNaN(env.absMaxTime())).toBe(true);
    runNewton(m, 4);
    expect(env.length).toBe(4);
    expect(rec.length).toBe(4);
    const ts = arr(rec.times());
    const vs = arr(rec.values());
    let mx = NaN, mxt = NaN, mn = NaN, mnt = NaN, ax = NaN, axt = NaN;
    for (let k = 0; k < ts.length; k++) {
      const t = ts[k], v = vs[k];
      if (Number.isNaN(v)) continue;
      if (Number.isNaN(mx) || v > mx) { mx = v; mxt = t; }
      if (Number.isNaN(mn) || v < mn) { mn = v; mnt = t; }
      if (Number.isNaN(ax) || Math.abs(v) > Math.abs(ax)) { ax = v; axt = t; }
    }
    expect(env.max()).toBe(mx);
    expect(env.maxTime()).toBe(mxt);
    expect(env.min()).toBe(mn);
    expect(env.minTime()).toBe(mnt);
    expect(env.absMax()).toBe(ax);
    expect(env.absMaxTime()).toBe(axt);

    env.clear();
    expect(env.length).toBe(0);
    expect(Number.isNaN(env.max())).toBe(true);
    expect(Number.isNaN(env.min())).toBe(true);
    expect(Number.isNaN(env.absMax())).toBe(true);
  });

  // -------------------------------------------------------------------------
  // 4. 快照保留 recorder / envelope 历史
  // -------------------------------------------------------------------------

  it("toJSON/fromJSON and saveBinary/loadBinary preserve history and resume identical", () => {
    const build = () => {
      const ctx = buildDispBeam2d();
      const { m, n1, n2, el } = ctx;
      m.recorder({ node: n2, dof: "ux", response: "disp" });
      m.recorder({ node: n1, dof: "uy", response: "reaction" });
      m.recorder({ element: el, field: "axialForce" });
      m.recorder({ element: el, field: "basicForce", component: 2 });
      m.recorder({ element: el, field: "sectionForce", component: 4 });
      m.envelopeRecorder({ node: n2, dof: "ux", response: "disp" });
      m.envelopeRecorder({ element: el, field: "sectionForce", component: 1 });
      return ctx;
    };

    // 连续 4 步基准
    const cont = build();
    runNewton(cont.m, 4);
    const contJson = cont.m.toJSON();

    // 中断 2 步 → JSON / 二进制 → 恢复 → 2 步
    const mid = build();
    runNewton(mid.m, 2);
    const json = mid.m.toJSON();
    const bin = mid.m.saveBinary();
    const parsed = JSON.parse(json);
    expect(parsed.recorders.length).toBe(5);
    expect(parsed.envelopes.length).toBe(2);
    expect(parsed.recorders[2].spec).toEqual({
      kind: "element",
      element: 1,
      field: "axialForce",
      component: 0,
    });
    expect(parsed.recorders[3].spec.field).toBe("basicForce");
    expect(parsed.recorders[3].spec.component).toBe(2);
    expect(parsed.recorders[4].spec.field).toBe("sectionForce");
    expect(parsed.recorders[0].spec.response).toBe("disp");
    expect(parsed.recorders[1].spec.response).toBe("reaction");
    expect(parsed.recorders[0].times).toEqual([1, 2]);
    expect(parsed.recorders[0].values.length).toBe(2);
    expect(parsed.envelopes[0].count).toBe(2);
    expect(parsed.envelopes[1].count).toBe(2);

    const rj = Model.fromJSON(json);
    const rb = Model.loadBinary(bin);
    expect(rj.toJSON()).toBe(json);
    expect(rb.toJSON()).toBe(json);
    expect(arr(rb.saveBinary())).toEqual(arr(bin));
    // 恢复历史与中断时完全一致
    const rjParsed = JSON.parse(rj.toJSON());
    expect(rjParsed.recorders).toEqual(parsed.recorders);
    expect(rjParsed.envelopes).toEqual(parsed.envelopes);

    // 续跑 2 步（恢复模型）→ 与连续 4 步逐字节一致
    runNewton(rj, 2);
    runNewton(rb, 2);
    expect(rj.toJSON()).toBe(contJson);
    expect(rb.toJSON()).toBe(contJson);
    expect(arr(rb.saveBinary())).toEqual(arr(cont.m.saveBinary()));
    const contParsed = JSON.parse(contJson);
    for (let i = 0; i < 5; i++) {
      expect(contParsed.recorders[i].times).toEqual([1, 2, 3, 4]);
      expect(contParsed.recorders[i].values.length).toBe(4);
    }
    expect(contParsed.envelopes[0].count).toBe(4);
    expect(contParsed.envelopes[1].count).toBe(4);
  });

  it("NaN/Infinity recorder values and NaN envelopes restores on JS side", () => {
    // 取一个真实快照，手工写入非有限值标签/空与全 NaN 包络
    const { m, el } = buildBeam2d();
    m.recorder({ element: el, field: "basicForce", component: 0 });
    m.envelopeRecorder({ node: m.node(2), dof: "ux", response: "disp" });
    runLinear(m, 1);
    const obj = JSON.parse(m.toJSON());
    obj.recorders[0].times = [0.5, 1, 1.5, 2, 2.5];
    obj.recorders[0].values = [1.25, "NaN", -0.5, "Infinity", "-Infinity"];
    // envelope[0] → 空包络（count 0，全 NaN）；再复制一个 count 2 的全 NaN 包络
    const nanEnv = { ...obj.envelopes[0], count: 2 };
    for (const k of ["max", "maxTime", "min", "minTime", "absMax", "absMaxTime"]) {
      obj.envelopes[0][k] = "NaN";
      nanEnv[k] = "NaN";
    }
    obj.envelopes[0].count = 0;
    obj.envelopes.push(nanEnv);

    const r = Model.fromJSON(JSON.stringify(obj));
    const out = JSON.parse(r.toJSON());
    expect(out.recorders[0].times).toEqual([0.5, 1, 1.5, 2, 2.5]);
    expect(out.recorders[0].values).toEqual([1.25, "NaN", -0.5, "Infinity", "-Infinity"]);
    expect(out.envelopes[0].count).toBe(0);
    expect(out.envelopes[0].max).toBe("NaN");
    expect(out.envelopes[1].count).toBe(2);
    expect(out.envelopes[1].absMax).toBe("NaN");
    // 往返一致（JSON 与二进制）
    const rj2 = Model.fromJSON(r.toJSON());
    expect(rj2.toJSON()).toBe(r.toJSON());
    const rb = Model.loadBinary(r.saveBinary());
    expect(rb.toJSON()).toBe(r.toJSON());
    expect(arr(rb.saveBinary())).toEqual(arr(r.saveBinary()));

    // 恢复后继续步：NaN 历史保留，追加有限样本；包络从当前状态继续
    m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() });
    r.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() }).run(1);
    const out2 = JSON.parse(r.toJSON());
    expect(out2.recorders[0].times.length).toBe(6);
    expect(out2.recorders[0].values[1]).toBe("NaN");
    expect(typeof out2.recorders[0].values[5]).toBe("number");
    expect(Number.isFinite(out2.recorders[0].values[5])).toBe(true);
    expect(out2.envelopes[0].count).toBe(1);
    expect(Number.isFinite(out2.envelopes[0].max)).toBe(true);
    expect(out2.envelopes[1].count).toBe(3);
    expect(Number.isFinite(out2.envelopes[1].max)).toBe(true);
  });

  it("malformed recorder/envelope snapshots rejected as FeaError(badArgs)", () => {
    const { m, el } = buildDispBeam2d();
    m.recorder({ node: m.node(2), dof: "ux", response: "disp" });
    m.recorder({ element: el, field: "basicForce", component: 2 });
    m.envelopeRecorder({ element: el, field: "sectionForce", component: 1 });
    runNewton(m, 2);
    const baseJson = m.toJSON();

    const reject = (mutate: (v: any) => void, needles: string[]) => {
      const v = JSON.parse(baseJson);
      mutate(v);
      const e = expectFeaError(() => Model.fromJSON(JSON.stringify(v)), "badArgs");
      for (const n of needles) expect(String(e.message)).toContain(n);
    };

    reject((v) => (v.recorders = {}), ["recorders"]);
    reject((v) => (v.envelopes = 3), ["envelopes"]);
    reject((v) => (v.recorders[0].extraRec = 1), ["recorders[0]", "extraRec"]);
    reject((v) => (v.recorders[1].spec.extraSpec = 1), ["recorders[1].spec", "extraSpec"]);
    reject((v) => (v.envelopes[0].extraEnv = 1), ["envelopes[0]", "extraEnv"]);
    reject((v) => (v.envelopes[0].spec.extraSpec = 1), ["envelopes[0].spec", "extraSpec"]);
    reject((v) => (v.recorders[0].spec.kind = "bogus"), ["recorders[0].spec", "unknown spec kind"]);
    reject((v) => (v.recorders[0].spec.response = "bogus"), ["recorders[0].spec", "unknown response"]);
    reject((v) => (v.recorders[0].spec.dof = 3), ["recorders[0].spec", "dof", "out of range"]);
    reject((v) => (v.recorders[0].spec.node = 99), ["recorders[0].spec", "node 99 not found"]);
    reject((v) => (v.recorders[1].spec.field = "bogus"), ["recorders[1].spec", "unknown field"]);
    reject((v) => (v.recorders[1].spec.field = "stress"), ["recorders[1].spec", "does not support field"]);
    reject((v) => (v.recorders[1].spec.component = 3), ["recorders[1].spec", "component 3", "out of range"]);
    reject((v) => (v.recorders[1].spec.element = 99), ["recorders[1].spec", "element 99 not found"]);
    reject((v) => v.recorders[0].times.pop(), ["recorders[0]", "times", "values", "must be equal"]);
    reject((v) => (v.recorders[0].values[0] = true), ["recorders[0].values[0]", "must be a number"]);
    reject((v) => (v.recorders[0].values[0] = "foo"), ["recorders[0].values[0]", "unknown non-finite tag"]);
    reject((v) => (v.recorders[0].times[0] = "NaN"), ["recorders[0]", "times"]);
    reject((v) => (v.envelopes[0].count = 0), ["envelopes[0]", "empty envelope"]);
    reject((v) => (v.envelopes[0].max = "NaN"), ["envelopes[0]", "all finite or all NaN"]);
    reject((v) => (v.envelopes[0].max = -100), ["envelopes[0]", "max", "min"]);
    reject((v) => (v.envelopes[0].absMax = 999), ["envelopes[0]", "absMax", "must equal max"]);
    reject(
      (v) => {
        const mn = v.envelopes[0].min;
        v.envelopes[0].max = 100;
        v.envelopes[0].absMax = mn;
      },
      ["envelopes[0]", "|absMax|"],
    );
    reject((v) => (v.envelopes[0].count = -1), ["envelopes[0]", "count"]);
    reject((v) => (v.envelopes[0].spec.field = "bogus"), ["envelopes[0]", "unknown field"]);
    reject((v) => (v.envelopes[0].spec.field = "stress"), ["envelopes[0].spec", "does not support field"]);
    reject((v) => (v.envelopes[0].max = "Bogus"), ["envelopes[0]", "unknown non-finite tag"]);
    // 合法快照不受影响
    expect(Model.fromJSON(baseJson).toJSON()).toBe(baseJson);
  });

  it("old JSON snapshots without recorders/envelopes load as empty and re-emit arrays", () => {
    const { m } = buildBeam2d();
    runLinear(m, 1);
    const json = m.toJSON();
    const parsed = JSON.parse(json);
    expect(parsed.recorders).toEqual([]);
    expect(parsed.envelopes).toEqual([]);
    delete parsed.recorders;
    delete parsed.envelopes;
    const r = Model.fromJSON(JSON.stringify(parsed));
    expect(r.toJSON()).toBe(json);
    expect(JSON.parse(r.toJSON()).recorders).toEqual([]);
    expect(JSON.parse(r.toJSON()).envelopes).toEqual([]);
  });

  // -------------------------------------------------------------------------
  // 5. 审查修订回归
  // -------------------------------------------------------------------------

  it("legacy axialForce keeps unimplemented on elements without axialForce", () => {
    for (const [build, typeName] of [
      [buildQuad, "FourNodeQuad"],
      [buildZeroLengthSection, "ZeroLengthSection"],
    ] as const) {
      const { m, el } = build();
      const msg = `unimplemented: element 1 (${typeName}) has no axialForce`;
      for (const make of [
        () => m.recorder({ element: el, field: "axialForce" }),
        () => m.recorder({ element: el, field: "axialForce", component: 0 }),
        () => (m as any).recorder({ element: el, field: "axialForce", component: null }),
        () => m.envelopeRecorder({ element: el, field: "axialForce" }),
        () => el.axialForce(),
      ]) {
        const e = expectFeaError(make, "unimplemented");
        expect(String(e.message)).toBe(msg);
      }
      // 新显式字段路径 → badArgs（显式 component > 0 不再走旧 ElementAxial）
      const e = expectFeaError(
        () => m.recorder({ element: el, field: "axialForce", component: 1 }),
        "badArgs",
      );
      expect(String(e.message)).toContain("does not support field");
      expectFeaError(() => m.recorder({ element: el, field: "sectionForce" }), "badArgs");
    }
    // ZeroLengthSection 的 basicForce/basicDeformation 可用（长 2）
    const { m, el } = buildZeroLengthSection();
    expect(() => m.recorder({ element: el, field: "basicForce", component: 1 })).not.toThrow();
    expect(() => m.recorder({ element: el, field: "basicDeformation", component: 1 })).not.toThrow();
    expect(el.basicForce().length).toBe(2);
    expect(el.basicDeformation().length).toBe(2);
  });

  it("component null and node option null are treated as absent", () => {
    const { m, n2, el } = buildBeam2d();
    const rDefault = m.recorder({ element: el, field: "basicForce" });
    const rNull = (m as any).recorder({ element: el, field: "basicForce", component: null });
    const rZero = m.recorder({ element: el, field: "basicForce", component: 0 });
    // get_prop 语义：null/undefined 视同未给
    const nCompNull = (m as any).recorder({ node: n2, dof: "ux", component: null });
    const nFieldNull = (m as any).recorder({ node: n2, dof: "ux", field: null });
    const nRespNull = (m as any).recorder({ node: n2, dof: "ux", response: null });
    expect(() => (m as any).envelopeRecorder({ element: el, field: "basicForce", component: null })).not.toThrow();
    expect(() => (m as any).envelopeRecorder({ node: n2, dof: "ux", component: null })).not.toThrow();
    // 非 null 的节点 field/component 仍拒绝
    expectFeaError(() => (m as any).recorder({ node: n2, dof: "ux", component: 0 }), "badArgs");
    expectFeaError(() => (m as any).envelopeRecorder({ node: n2, dof: "ux", field: "axialForce" }), "badArgs");
    runLinear(m, 1);
    const bf0 = el.basicForce()[0];
    expect(rDefault.values()[0]).toBe(bf0);
    expect(rNull.values()[0]).toBe(bf0);
    expect(rZero.values()[0]).toBe(bf0);
    const ux = n2.disp()[0];
    expect(nCompNull.values()[0]).toBe(ux);
    expect(nFieldNull.values()[0]).toBe(ux);
    expect(nRespNull.values()[0]).toBe(ux);
  });

  it("forceBeam basic/basicDeformation/section/sectionDeformation match ElementRef", () => {
    const { m, el } = buildForceBeam2d();
    const rAx = m.recorder({ element: el, field: "axialForce" });
    const rBf = [0, 1, 2].map((c) => m.recorder({ element: el, field: "basicForce", component: c }));
    const rBd = [0, 1, 2].map((c) =>
      m.recorder({ element: el, field: "basicDeformation", component: c }),
    );
    const rSf = [0, 1, 2, 3, 4, 5].map((c) =>
      m.recorder({ element: el, field: "sectionForce", component: c }),
    );
    const rSd = [0, 1, 2, 3, 4, 5].map((c) =>
      m.recorder({ element: el, field: "sectionDeformation", component: c }),
    );
    const env = m.envelopeRecorder({ element: el, field: "sectionForce", component: 5 });
    runNewton(m, 2);
    const bf = el.basicForce();
    const bd = el.basicDeformation();
    const sf = el.sectionForce();
    const sd = el.sectionDeformation();
    expect([bf.length, bd.length, sf.length, sd.length]).toEqual([3, 3, 6, 6]);
    expect(rAx.length).toBe(2);
    expect(rAx.values()[1]).toBe(bf[0]);
    for (let c = 0; c < 3; c++) {
      expect(rBf[c].values()[1]).toBe(bf[c]);
      expect(rBd[c].values()[1]).toBe(bd[c]);
    }
    for (let c = 0; c < 6; c++) {
      expect(rSf[c].values()[1]).toBe(sf[c]);
      expect(rSd[c].values()[1]).toBe(sd[c]);
    }
    expect(rSf[5].times()).toEqual(new Float64Array([1, 2]));
    const hist = Array.from(rSf[5].values());
    expect(env.length).toBe(2);
    expect(env.max()).toBe(Math.max(hist[0], hist[1]));
    expect(env.min()).toBe(Math.min(hist[0], hist[1]));
  });

  it("envelope time self-consistency and Infinity rejection", () => {
    const { m, el } = buildDispBeam2d();
    m.envelopeRecorder({ element: el, field: "sectionForce", component: 1 });
    runNewton(m, 2);
    const base = m.toJSON();
    const keys = ["max", "maxTime", "min", "minTime", "absMax", "absMaxTime"];
    const fill = (v: any, count: number, vals: any[]) => {
      v.envelopes[0].count = count;
      keys.forEach((k, i) => (v.envelopes[0][k] = vals[i]));
    };
    const reject = (mutate: (v: any) => void, needles: string[]) => {
      const v = JSON.parse(base);
      mutate(v);
      const e = expectFeaError(() => Model.fromJSON(JSON.stringify(v)), "badArgs");
      for (const n of needles) expect(String(e.message)).toContain(n);
    };
    reject((v) => fill(v, 3, [3, 99, -1, 1, 3, 2]), ["envelopes[0]", "absMaxTime", "maxTime"]);
    reject((v) => fill(v, 3, [3, 2, -1, 1, 3, 77]), ["envelopes[0]", "absMaxTime", "maxTime"]);
    reject((v) => fill(v, 3, [1, 1, -3, 2, -3, 77]), ["envelopes[0]", "absMaxTime", "minTime"]);
    reject((v) => fill(v, 3, [1, 1, -3, 99, -3, 2]), ["envelopes[0]", "absMaxTime", "minTime"]);
    reject((v) => fill(v, 2, [2, 1, 2, 3, 2, 1]), [
      "envelopes[0]",
      "maxTime",
      "minTime",
      "max equals min",
    ]);
    reject((v) => fill(v, 3, ["Infinity", 2, -1, 1, "Infinity", 2]), [
      "envelopes[0]",
      "all finite or all NaN",
    ]);
    reject((v) => fill(v, 3, [1, 1, "-Infinity", 2, "-Infinity", 2]), [
      "envelopes[0]",
      "all finite or all NaN",
    ]);
    const ok = JSON.parse(base);
    fill(ok, 2, [2, 1, 2, 1, 2, 1]);
    const r = Model.fromJSON(JSON.stringify(ok));
    const out = r.toJSON();
    expect(Model.fromJSON(out).toJSON()).toBe(out);
    const p = JSON.parse(out);
    expect(p.envelopes[0].max).toBe(2);
    expect(p.envelopes[0].maxTime).toBe(1);
    expect(p.envelopes[0].minTime).toBe(1);
    expect(p.envelopes[0].absMaxTime).toBe(1);
  });

  it("non-monotonic times roundtrip stable and append at end", () => {
    const { m, el } = buildBeam2d();
    m.recorder({ element: el, field: "basicForce", component: 0 });
    runLinear(m, 1);
    const obj = JSON.parse(m.toJSON());
    obj.recorders[0].times = [2, 1, 0.5, 3];
    obj.recorders[0].values = [10, 20, 30, 40];
    const rj = Model.fromJSON(JSON.stringify(obj));
    const out = rj.toJSON();
    expect(JSON.parse(out).recorders[0].times).toEqual([2, 1, 0.5, 3]);
    expect(JSON.parse(out).recorders[0].values).toEqual([10, 20, 30, 40]);
    expect(Model.fromJSON(out).toJSON()).toBe(out);
    const rb = Model.loadBinary(rj.saveBinary());
    expect(rb.toJSON()).toBe(out);
    runLinear(rj, 1);
    expect(JSON.parse(rj.toJSON()).recorders[0].times).toEqual([2, 1, 0.5, 3, 2]);
    const out2 = rj.toJSON();
    expect(Model.fromJSON(out2).toJSON()).toBe(out2);
  });

  it("restored model can add new recorder/envelope and append history", () => {
    const { m, n2, el } = buildBeam2d();
    m.recorder({ node: n2, dof: "ux", response: "disp" });
    m.envelopeRecorder({ element: el, field: "axialForce" });
    runLinear(m, 2);
    const rj = Model.fromJSON(m.toJSON());
    const rb = Model.loadBinary(m.saveBinary());
    for (const r of [rj, rb]) {
      const er = r.element(1);
      r.recorder({ element: er, field: "basicForce", component: 2 });
      r.envelopeRecorder({ element: er, field: "basicDeformation", component: 1 });
    }
    runLinear(rj, 1);
    runLinear(rb, 1);
    for (const r of [rj, rb]) {
      const p = JSON.parse(r.toJSON());
      expect(p.recorders.length).toBe(2);
      expect(p.envelopes.length).toBe(2);
      expect(p.recorders[0].times).toEqual([1, 2, 3]);
      expect(p.recorders[1].times).toEqual([3]);
      expect(p.recorders[1].values[0]).toBe(r.element(1).basicForce()[2]);
      expect(p.envelopes[0].count).toBe(3);
      expect(p.envelopes[1].count).toBe(1);
    }
    expect(rj.toJSON()).toBe(rb.toJSON());
    const out = rj.toJSON();
    expect(Model.fromJSON(out).toJSON()).toBe(out);
  });
});
