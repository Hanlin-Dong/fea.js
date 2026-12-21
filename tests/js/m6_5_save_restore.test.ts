// SPDX-License-Identifier: MIT OR Apache-2.0
// M6.5 · save / restore（JS facade）：toJSON/fromJSON、saveBinary/loadBinary（Uint8Array）、
// 状态完整（committed/trial）续算、错误路径与不支持对象。
import { beforeAll, describe, expect, it } from "vitest";
import {
  Brick,
  Concrete02,
  ConstantSeries,
  DispBeamColumn2D,
  DisplacementControl,
  Elastic,
  ElasticIsotropic,
  ElasticMembranePlateSection,
  FiberSection,
  ForceBeamColumn2D,
  FourNodeQuad,
  Lobatto,
  Model,
  Newmark,
  NewtonRaphson,
  RectPatch,
  ShellMITC4,
  SSPbrick,
  SSPquad,
  Steel01,
  Steel02,
  StraightLayer,
  TRBDF2,
  Tri31,
  Truss,
  registerUniaxialMaterial,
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

function maxDiff(a: ArrayLike<number>, b: ArrayLike<number>): number {
  expect(a.length).toBe(b.length);
  let d = 0;
  for (let i = 0; i < a.length; i++) d = Math.max(d, Math.abs(a[i] - b[i]));
  return d;
}

const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });

function section() {
  const conc = new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
  const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });
  return new FiberSection({
    patches: [new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 8, nz: 1, material: conc })],
    layers: [
      new StraightLayer({ n: 3, area: 0.8, y: 8, z: [-8, 0, 8], material: steel }),
      new StraightLayer({ n: 3, area: 0.8, y: -8, z: [-8, 0, 8], material: steel }),
    ],
  });
}

function buildPushover() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 100);
  n1.fix("all");
  const el = m.addElement(
    new DispBeamColumn2D({
      i: n1,
      j: n2,
      section: section(),
      integration: new Lobatto({ points: 5 }),
    }),
  );
  // 轴压 −80（Constant）
  const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
  p.nodalLoad(n2, { fy: -80 });
  m.analysis("static", { algorithm: newton() }).run(1);
  // 侧向参考 Fx = 1（默认 Linear）
  const p2 = m.plainPattern();
  p2.nodalLoad(n2, { fx: 1 });
  return { m, n2, el };
}

type StepState = {
  disp: number[];
  reactions: number[];
  basicForce: number[];
  sectionForce: number[];
  iterations: number[];
  norms: number[];
};

function readState(m: any, n2: any, el: any): StepState {
  return {
    disp: Array.from(n2.disp()),
    reactions: Array.from(m.reactions()),
    basicForce: Array.from(el.basicForce()),
    sectionForce: Array.from(el.sectionForce()),
    iterations: [],
    norms: [],
  };
}

function pushoverStep(m: any, n2: any, el: any): StepState {
  const res = m
    .analysis("static", {
      integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
      algorithm: newton(),
    })
    .run(1);
  return {
    disp: Array.from(n2.disp()),
    reactions: Array.from(m.reactions()),
    basicForce: Array.from(el.basicForce()),
    sectionForce: Array.from(el.sectionForce()),
    iterations: Array.from(res.iterations),
    norms: Array.from(res.norms),
  };
}

function stateDiff(a: StepState, b: StepState): number {
  return Math.max(
    maxDiff(a.disp, b.disp),
    maxDiff(a.reactions, b.reactions),
    maxDiff(a.basicForce, b.basicForce),
    maxDiff(a.sectionForce, b.sectionForce),
    maxDiff(a.norms, b.norms),
  );
}

function fnv1a32(bytes: Uint8Array): number {
  let h = 0x811c9dc5;
  for (let i = 0; i < bytes.length; i++) {
    h ^= bytes[i];
    h = Math.imul(h, 0x01000193) >>> 0;
  }
  return h >>> 0;
}

function resign(bytes: Uint8Array) {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  view.setUint32(bytes.length - 4, fnv1a32(bytes.subarray(0, bytes.length - 4)), true);
}

function findAscii(hay: Uint8Array, needle: string): number {
  const pat = Array.from(needle, (c) => c.charCodeAt(0));
  outer: for (let i = 0; i + pat.length <= hay.length; i++) {
    for (let j = 0; j < pat.length; j++) if (hay[i + j] !== pat[j]) continue outer;
    return i;
  }
  return -1;
}

function buildElement(kind: string) {
  if (kind === "FourNodeQuad" || kind === "SSPquad") {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0),
      n2 = m.addNode(2, 1, 0),
      n3 = m.addNode(3, 1, 1),
      n4 = m.addNode(4, 0, 1);
    n1.fix("ux", "uy");
    n2.fix("uy");
    n4.fix("ux");
    const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
    m.addElement(
      kind === "FourNodeQuad"
        ? new FourNodeQuad({ nodes: [n1, n2, n3, n4], thickness: 1, material: mat })
        : new SSPquad({ nodes: [n1, n2, n3, n4], thickness: 1, material: mat }),
    );
    const p = m.plainPattern();
    p.nodalLoad(n3, { fx: 1, fy: 0.5 });
    m.analysis("static", { algorithm: newton() }).run(1);
    return m;
  }
  if (kind === "Tri31") {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0),
      n2 = m.addNode(2, 1, 0),
      n3 = m.addNode(3, 0, 1);
    n1.fix("ux", "uy");
    n2.fix("uy");
    n3.fix("ux");
    m.addElement(
      new Tri31({
        nodes: [n1, n2, n3],
        thickness: 1,
        type: "PlaneStrain",
        material: new ElasticIsotropic({ E: 1000, nu: 0.25 }),
      }),
    );
    const p = m.plainPattern();
    p.nodalLoad(n2, { fy: 1 });
    p.nodalLoad(n3, { fx: 1 });
    m.analysis("static", { algorithm: newton() }).run(1);
    return m;
  }
  if (kind === "Brick" || kind === "SSPbrick") {
    const m = new Model({ ndm: 3, ndf: 3 });
    const coords = [
      [0, 0, 0],
      [1, 0, 0],
      [1, 1, 0],
      [0, 1, 0],
      [0, 0, 1],
      [1, 0, 1],
      [1, 1, 1],
      [0, 1, 1],
    ];
    const ns = coords.map(([x, y, z], i) => m.addNode(i + 1, x, y, z));
    for (let i = 0; i < 4; i++) ns[i].fix("ux", "uy", "uz");
    const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
    m.addElement(
      kind === "Brick" ? new Brick({ nodes: ns, material: mat }) : new SSPbrick({ nodes: ns, material: mat }),
    );
    const p = m.plainPattern();
    p.nodalLoad(ns[7], { fx: 1, fy: -2, fz: 0.5 });
    m.analysis("static", { algorithm: newton() }).run(1);
    return m;
  }
  if (kind === "ShellMITC4") {
    const m = new Model({ ndm: 3, ndf: 6 });
    const n1 = m.addNode(1, 0, 0, 0),
      n2 = m.addNode(2, 1, 0, 0),
      n3 = m.addNode(3, 1, 1, 0),
      n4 = m.addNode(4, 0, 1, 0);
    n1.fix("all");
    n4.fix("all");
    m.addElement(
      new ShellMITC4({
        nodes: [n1, n2, n3, n4],
        section: new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.2 }),
      }),
    );
    const p = m.plainPattern();
    p.nodalLoad(n2, { fx: 0.1, fz: 0.2, mz: 0.05 });
    m.analysis("static", { algorithm: newton() }).run(1);
    return m;
  }
  if (kind === "DispBeamColumn2D" || kind === "ForceBeamColumn2D") {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0),
      n2 = m.addNode(2, 0, 3);
    n1.fix("all");
    m.addElement(
      kind === "DispBeamColumn2D"
        ? new DispBeamColumn2D({ i: n1, j: n2, section: section(), integration: new Lobatto({ points: 3 }) })
        : new ForceBeamColumn2D({ i: n1, j: n2, section: section(), integration: new Lobatto({ points: 3 }) }),
    );
    const p = m.plainPattern();
    p.nodalLoad(n2, { fx: 0.2, fy: -0.1, mz: 0.05 });
    m.analysis("static", { algorithm: newton() }).run(1);
    return m;
  }
  throw new Error("unknown element kind " + kind);
}

function buildSteel02Truss() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0),
    n2 = m.addNode(2, 1, 0);
  n1.fix("ux", "uy");
  n2.fix("uy");
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Steel02({ Fy: 10, E: 1000, b: 0.05 }) }));
  const p = m.plainPattern();
  p.nodalLoad(n2, { fx: 2 });
  m.analysis("static", { algorithm: newton() }).run(1);
  return m;
}

const CUSTOM_PROTO: Record<string, any> = {
  trial: 0,
  commitStrain: 0,
  setTrialStrain(strain: number) {
    this.trial = strain;
    this.sig = this.E * strain;
  },
  stress() {
    return this.sig ?? 0;
  },
  tangent() {
    return this.E;
  },
  commit() {
    this.commitStrain = this.trial;
  },
  revert() {
    this.trial = this.commitStrain;
    this.sig = this.E * this.trial;
  },
};

beforeAll(() => {
  registerUniaxialMaterial("M65CustomMaterial", CUSTOM_PROTO);
});

describe("M6.5 · save / restore (JS)", () => {
  it("toJSON/fromJSON pushover interrupt/resume matches continuous ≤1e-12; structure stable", () => {
    // 连续 10 步
    const cont = buildPushover();
    for (let i = 0; i < 5; i++) pushoverStep(cont.m, cont.n2, cont.el);
    const contAt5 = readState(cont.m, cont.n2, cont.el);
    const want: StepState[] = [];
    for (let i = 0; i < 5; i++) want.push(pushoverStep(cont.m, cont.n2, cont.el));

    // 中断：5 步 → JSON → 恢复 → 5 步
    const m65 = buildPushover();
    for (let i = 0; i < 5; i++) pushoverStep(m65.m, m65.n2, m65.el);
    const json = m65.m.toJSON();
    expect(typeof json).toBe("string");
    expect(json.includes("NaN")).toBe(false);
    const parsed = JSON.parse(json);
    expect(parsed.version).toBe(1);
    expect(parsed.ndm).toBe(2);
    expect(parsed.ndf).toBe(3);
    expect(parsed.nodes.map((n: any) => n.tag)).toEqual([1, 2]);
    expect(parsed.elements[0].type).toBe("DispBeamColumn2D");
    expect(parsed.elements[0].tag).toBe(1);
    expect(parsed.elements[0].sections.length).toBe(5);
    expect(parsed.elements[0].sections[0].fibers.length).toBe(14);
    expect(parsed.patterns.length).toBe(2);
    expect(parsed.patterns[0].series.type).toBe("Constant");
    expect(parsed.patterns[1].series.type).toBe("Linear");
    expect(parsed.patterns[0].frozen).toBeNull();

    const r = Model.fromJSON(json);
    expect(r.toJSON()).toBe(json); // 往返逐位一致
    const rn2 = r.node(2);
    const rel = r.element(1);
    expect(JSON.stringify(readState(r, rn2, rel))).toBe(JSON.stringify(contAt5));
    expect(Model.fromJSON(parsed).toJSON()).toBe(json); // 对象输入等价

    let dmax = 0;
    for (let k = 0; k < 5; k++) {
      const got = pushoverStep(r, rn2, rel);
      const d = stateDiff(want[k], got);
      expect(d, `JSON step ${k + 6} diff`).toBeLessThanOrEqual(1e-12);
      expect(got.iterations).toEqual(want[k].iterations);
      dmax = Math.max(dmax, d);
    }
    expect(dmax).toBeLessThanOrEqual(1e-12);

    // 恢复模型句柄缺失 → notFound
    expectFeaError(() => r.node(99), "notFound");
    expectFeaError(() => r.element(99), "notFound");
  });

  it("saveBinary/loadBinary: Uint8Array roundtrip, byte-identical, corruption errors", () => {
    const cont = buildPushover();
    for (let i = 0; i < 5; i++) pushoverStep(cont.m, cont.n2, cont.el);
    const want: StepState[] = [];
    for (let i = 0; i < 5; i++) want.push(pushoverStep(cont.m, cont.n2, cont.el));

    const m65 = buildPushover();
    for (let i = 0; i < 5; i++) pushoverStep(m65.m, m65.n2, m65.el);
    const json = m65.m.toJSON();
    const bytes = m65.m.saveBinary();
    expect(bytes).toBeInstanceOf(Uint8Array);
    expect(bytes.length).toBeGreaterThan(52);
    const magic = String.fromCharCode(...Array.from(bytes.subarray(0, 8)));
    expect(magic).toBe("FEAJSNAP");
    const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    expect(view.getUint32(8, true)).toBe(1); // version
    expect(view.getUint32(12, true)).toBe(0); // flags
    expect(view.getUint32(16, true)).toBe(2); // ndm
    expect(view.getUint32(20, true)).toBe(3); // ndf

    const rb = Model.loadBinary(bytes);
    expect(rb.toJSON()).toBe(json); // binary 与 JSON 状态一致
    const again = rb.saveBinary();
    expect(again.length).toBe(bytes.length);
    for (let i = 0; i < bytes.length; i++) expect(again[i]).toBe(bytes[i]);
    // JSON → binary 与原始二进制逐字节一致
    const fromJsonBin = Model.fromJSON(json).saveBinary();
    expect(fromJsonBin.length).toBe(bytes.length);
    for (let i = 0; i < bytes.length; i++) expect(fromJsonBin[i]).toBe(bytes[i]);

    const bn2 = rb.node(2);
    const bel = rb.element(1);
    let dmax = 0;
    for (let k = 0; k < 5; k++) {
      const got = pushoverStep(rb, bn2, bel);
      const d = stateDiff(want[k], got);
      expect(d, `binary step ${k + 6} diff`).toBeLessThanOrEqual(1e-12);
      expect(got.iterations).toEqual(want[k].iterations);
      dmax = Math.max(dmax, d);
    }
    expect(dmax).toBeLessThanOrEqual(1e-12);

    // 截断 → io
    for (const cut of [0, 8, 40, bytes.length - 1]) {
      const e = expectFeaError(() => Model.loadBinary(bytes.slice(0, cut)), "io");
      expect(String(e.message)).toContain("binary snapshot");
    }
    // 坏魔数 → badArgs
    const badMagic = bytes.slice();
    badMagic[0] = 0x58;
    const eMagic = expectFeaError(() => Model.loadBinary(badMagic), "badArgs");
    expect(String(eMagic.message)).toContain("magic");
    // 坏版本 → badArgs
    const badVer = bytes.slice();
    new DataView(badVer.buffer, badVer.byteOffset, badVer.byteLength).setUint32(8, 9, true);
    const eVer = expectFeaError(() => Model.loadBinary(badVer), "badArgs");
    expect(String(eVer.message)).toContain("version 9");
    // 坏 flags → badArgs
    const badFlags = bytes.slice();
    new DataView(badFlags.buffer, badFlags.byteOffset, badFlags.byteLength).setUint32(12, 1, true);
    expect(expectFeaError(() => Model.loadBinary(badFlags), "badArgs").message).toContain("flags");
    // 坏校验 → io
    const badSum = bytes.slice();
    badSum[60] ^= 0x01;
    const eSum = expectFeaError(() => Model.loadBinary(badSum), "io");
    expect(String(eSum.message)).toContain("checksum");

    // 未知 type_name：简单 Truss 二进制中把 "Truss" 改为等长 "Xruss" 并重签
    const t = new Model({ ndm: 2, ndf: 2 });
    const a = t.addNode(1, 0, 0);
    const b = t.addNode(2, 1, 0);
    a.fix("ux", "uy");
    b.fix("uy");
    t.addElement(new Truss({ i: a, j: b, A: 1, material: new Elastic({ E: 100 }) }));
    const tp = t.plainPattern(new ConstantSeries());
    tp.nodalLoad(b, { fx: 1 });
    t.analysis("static").run(1);
    const tb = t.saveBinary();
    const pos = findAscii(tb, "Truss");
    expect(pos).toBeGreaterThan(0);
    const badType = tb.slice();
    for (let i = 0; i < 5; i++) badType[pos + i] = "Xruss".charCodeAt(i);
    resign(badType);
    const eType = expectFeaError(() => Model.loadBinary(badType), "badArgs");
    expect(String(eType.message)).toContain("Xruss");
    expect(String(eType.message)).toContain("unknown type_name");
  });

  it("JSON error paths and unsupported objects (uniformExcitation/custom JS material)", () => {
    const t = new Model({ ndm: 2, ndf: 2 });
    const a = t.addNode(1, 0, 0);
    const b = t.addNode(2, 1, 0);
    a.fix("ux", "uy");
    b.fix("uy");
    t.addElement(new Truss({ i: a, j: b, A: 1, material: new Elastic({ E: 100 }) }));
    const tp = t.plainPattern(new ConstantSeries());
    tp.nodalLoad(b, { fx: 1 });
    t.analysis("static").run(1);
    const json = t.toJSON();

    // 未知 type_name → badArgs + 消息含 type
    const bad = json.replace('"type": "Truss"', '"type": "Xruss"');
    expect(bad).not.toBe(json);
    const e = expectFeaError(() => Model.fromJSON(bad), "badArgs");
    expect(String(e.message)).toContain("Xruss");
    // 坏版本 → badArgs
    const badV = json.replace('"version": 1', '"version": 3');
    const eV = expectFeaError(() => Model.fromJSON(badV), "badArgs");
    expect(String(eV.message)).toContain("version 3");
    // 非法 JSON → io
    expectFeaError(() => Model.fromJSON("{"), "io");
    expectFeaError(() => Model.fromJSON("not json"), "io");
    // 语法合法但缺必需字段 → badArgs
    expectFeaError(() => Model.fromJSON({ version: 1 } as any), "badArgs");
    // fromJSON 接受对象（含坏 type → 仍报错）
    const eObj = expectFeaError(() => Model.fromJSON(JSON.parse(bad)), "badArgs");
    expect(String(eObj.message)).toContain("Xruss");

    // recorder / envelope 自 M7-07 起可序列化（JSON + 二进制）：空历史往返逐字节一致
    const r = new Model({ ndm: 2, ndf: 2 });
    const ra = r.addNode(1, 0, 0);
    const rb = r.addNode(2, 1, 0);
    ra.fix("ux", "uy");
    rb.fix("uy");
    r.addElement(new Truss({ i: ra, j: rb, A: 1, material: new Elastic({ E: 100 }) }));
    r.recorder({ node: rb, dof: "ux", response: "disp" });
    const rJson = r.toJSON();
    expect(rJson).toContain('"recorders"');
    expect(Model.fromJSON(rJson).toJSON()).toBe(rJson);
    const rBin = r.saveBinary();
    expect(Model.loadBinary(rBin).toJSON()).toBe(rJson);
    expect(Array.from(Model.loadBinary(rBin).saveBinary())).toEqual(Array.from(rBin));

    // envelopeRecorder 同样保留
    const env = new Model({ ndm: 2, ndf: 2 });
    const ea = env.addNode(1, 0, 0);
    const eb = env.addNode(2, 1, 0);
    ea.fix("ux", "uy");
    eb.fix("uy");
    env.addElement(new Truss({ i: ea, j: eb, A: 1, material: new Elastic({ E: 100 }) }));
    env.envelopeRecorder({ node: eb, dof: "ux", response: "disp" });
    const eJson = env.toJSON();
    expect(eJson).toContain('"envelopes"');
    expect(Model.fromJSON(eJson).toJSON()).toBe(eJson);
    expect(Model.loadBinary(env.saveBinary()).toJSON()).toBe(eJson);

    // uniformExcitation → unimplemented
    const ux = new Model({ ndm: 1, ndf: 1 });
    ux.addNode(1, 0);
    ux.addNode(2, 1);
    ux.uniformExcitation({ direction: "ux", series: new ConstantSeries() });
    const eU = expectFeaError(() => ux.toJSON(), "unimplemented");
    expect(String(eU.message)).toContain("cannot serialize");
    expect(String(eU.message)).toContain("uniformExcitation");
    expectFeaError(() => ux.saveBinary(), "unimplemented");

    // 自定义 JS 材料（registerUniaxialMaterial）→ unimplemented，消息含 type_name
    const c = new Model({ ndm: 2, ndf: 2 });
    const ca = c.addNode(1, 0, 0);
    const cb = c.addNode(2, 1, 0);
    ca.fix("ux", "uy");
    cb.fix("uy");
    c.addElement(
      new Truss({
        i: ca,
        j: cb,
        A: 1,
        material: { kind: "M65CustomMaterial", E: 100 } as any,
      }),
    );
    const eC = expectFeaError(() => c.toJSON(), "unimplemented");
    expect(String(eC.message)).toContain("cannot serialize");
    expect(String(eC.message)).toContain("JsUniaxialMaterial");
    expectFeaError(() => c.saveBinary(), "unimplemented");
  });

  it("transient Newmark+Rayleigh and TRBDF2 interrupt/resume ≤1e-12", () => {
    const buildSdof = () => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 1, 0);
      n1.fix("ux", "uy");
      n2.fix("uy");
      n2.mass({ ux: 1 });
      m.addElement(
        new Truss({ i: n1, j: n2, A: 1, rho: 0.1, material: new Elastic({ E: 100 }) }),
      );
      const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
      p.nodalLoad(n2, { fx: 1 });
      m.rayleigh({ alphaM: 0.1, betaK: 0.02, betaKinit: 0.01, betaKcomm: 0.005 });
      return { m, n2 };
    };
    type TState = { u: number[]; v: number[]; a: number[]; reactions: number[]; iterations: number[] };
    const readT = (m: any, n2: any): TState => ({
      u: Array.from(n2.disp()),
      v: Array.from(n2.vel()),
      a: Array.from(n2.accel()),
      reactions: Array.from(m.reactions()),
      iterations: [],
    });
    const tdiff = (a: TState, b: TState) =>
      Math.max(
        maxDiff(a.u, b.u),
        maxDiff(a.v, b.v),
        maxDiff(a.a, b.a),
        maxDiff(a.reactions, b.reactions),
      );
    const tstep = (m: any, n2: any, integrator: any): TState => {
      const res = m
        .analysis("transient", { dt: 0.1, integrator, algorithm: newton() })
        .run(1);
      return { ...readT(m, n2), iterations: Array.from(res.iterations) };
    };
    const checkCase = (integrator: any, label: string) => {
      // 连续 6 步
      const cont = buildSdof();
      for (let i = 0; i < 3; i++) tstep(cont.m, cont.n2, integrator);
      const contAt3 = readT(cont.m, cont.n2);
      const want: TState[] = [];
      for (let i = 0; i < 3; i++) want.push(tstep(cont.m, cont.n2, integrator));

      // 中断 3 步 → JSON/binary → 恢复 → 3 步
      const m65 = buildSdof();
      for (let i = 0; i < 3; i++) tstep(m65.m, m65.n2, integrator);
      const json = m65.m.toJSON();
      const r = Model.fromJSON(json);
      expect(r.toJSON(), label).toBe(json);
      const rn2 = r.node(2);
      expect(JSON.stringify(readT(r, rn2)), label).toBe(JSON.stringify(contAt3));
      const rb = Model.loadBinary(m65.m.saveBinary());
      expect(rb.toJSON(), label).toBe(json);
      const bn2 = rb.node(2);
      for (let k = 0; k < 3; k++) {
        const gj = tstep(r, rn2, integrator);
        const gb = tstep(rb, bn2, integrator);
        expect(tdiff(want[k], gj), `${label} JSON step ${k + 4}`).toBeLessThanOrEqual(1e-12);
        expect(tdiff(want[k], gb), `${label} binary step ${k + 4}`).toBeLessThanOrEqual(1e-12);
        expect(gj.iterations).toEqual(want[k].iterations);
        expect(gb.iterations).toEqual(want[k].iterations);
      }
      return json;
    };

    const nmJson = checkCase(new Newmark(), "Newmark");
    expect(nmJson).toContain('"rayleighK0"');
    expect(nmJson).toContain('"rayleigh"');
    const trJson = checkCase(new TRBDF2(), "TRBDF2");
    const parsed = JSON.parse(trJson);
    expect(parsed.trbdf2.valid).toBe(true);
    expect(parsed.trbdf2.parity).toBe(1);
    expect(parsed.trbdf2.dt).toBeCloseTo(0.1, 15);
    expect(parsed.trbdf2.prevU.length).toBeGreaterThan(0);
  });

  it("M4 linear elements/patterns: FourNodeQuad+eleLoad+loadConst, ShellMITC4+diaphragm, Brick", () => {
    // FourNodeQuad + eleLoad + Linear 序列 + loadConst
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    const n3 = m.addNode(3, 1, 1);
    const n4 = m.addNode(4, 0, 1);
    n1.fix("ux", "uy");
    n2.fix("uy");
    n4.fix("ux");
    const quad = m.addElement(
      new FourNodeQuad({
        nodes: [n1, n2, n3, n4],
        thickness: 2,
        type: "PlaneStress",
        material: new ElasticIsotropic({ E: 1000, nu: 0.3 }),
      }),
    );
    const p = m.plainPattern(); // Linear
    p.eleLoad(quad, { type: "bodyForce", values: [1, -0.5] });
    p.eleLoad(quad, { type: "surfaceLoad", edge: 2, values: [0.3, -0.7] });
    p.nodalLoad(n2, { fx: 0.25, fy: -0.4 });
    m.analysis("static", { algorithm: newton() }).run(1);
    m.loadConst();
    const json = m.toJSON();
    const parsed = JSON.parse(json);
    expect(parsed.elements[0].type).toBe("FourNodeQuad");
    expect(parsed.patterns[0].series.type).toBe("Linear");
    expect(parsed.patterns[0].loads.length).toBe(9);
    expect(parsed.patterns[0].frozen).toBeCloseTo(1, 12);
    const r = Model.fromJSON(json);
    expect(r.toJSON()).toBe(json);
    const rb = Model.loadBinary(m.saveBinary());
    expect(rb.toJSON()).toBe(json);
    // 冻结后继续一步：连续 vs 恢复（位移/反力/迭代/norms/单元力与应力）
    const rc = m.analysis("static", { algorithm: newton() }).run(1);
    const rr = r.analysis("static", { algorithm: newton() }).run(1);
    const rrb = rb.analysis("static", { algorithm: newton() }).run(1);
    expect(rr.iterations).toEqual(rc.iterations);
    expect(rrb.iterations).toEqual(rc.iterations);
    expect(maxDiff(rr.norms, rc.norms)).toBeLessThanOrEqual(1e-12);
    expect(maxDiff(rrb.norms, rc.norms)).toBeLessThanOrEqual(1e-12);
    for (let tag = 1; tag <= 4; tag++) {
      expect(maxDiff(r.node(tag).disp(), m.node(tag).disp())).toBeLessThanOrEqual(1e-12);
      expect(maxDiff(rb.node(tag).disp(), m.node(tag).disp())).toBeLessThanOrEqual(1e-12);
    }
    expect(maxDiff(r.reactions(), m.reactions())).toBeLessThanOrEqual(1e-12);
    expect(maxDiff(rb.reactions(), m.reactions())).toBeLessThanOrEqual(1e-12);
    expect(maxDiff(r.element(1).force(), m.element(1).force())).toBeLessThanOrEqual(1e-12);
    expect(maxDiff(r.element(1).stress(), m.element(1).stress())).toBeLessThanOrEqual(1e-12);
    expect(maxDiff(rb.element(1).stress(), m.element(1).stress())).toBeLessThanOrEqual(1e-12);

    // ShellMITC4 + ElasticMembranePlateSection + rigidDiaphragm
    const buildShell = () => {
      const s = new Model({ ndm: 3, ndf: 6 });
      const sn: any[] = [];
      const coords = [
        [0, 0, 0],
        [1, 0, 0],
        [2, 0, 0],
        [0, 1, 0],
        [1, 1, 0],
        [2, 1, 0],
      ];
      coords.forEach(([x, y, z], i) => sn.push(s.addNode(i + 1, x, y, z)));
      const sec = new ElasticMembranePlateSection({ E: 1500, nu: 0.3, h: 0.1 });
      s.addElement(new ShellMITC4({ nodes: [sn[0], sn[1], sn[4], sn[3]], section: sec }));
      s.addElement(new ShellMITC4({ nodes: [sn[1], sn[2], sn[5], sn[4]], section: sec }));
      sn[0].fix("all");
      sn[3].fix("all");
      s.rigidDiaphragm({ direction: 3, master: sn[4], nodes: [sn[1], sn[2]] });
      const sp = s.plainPattern();
      sp.nodalLoad(sn[5], { fx: 0.4, fy: 0.2, fz: -0.3, mz: 0.05 });
      return s;
    };
    const sh = buildShell();
    sh.analysis("static", { algorithm: newton() }).run(1);
    const sjson = sh.toJSON();
    const sparsed = JSON.parse(sjson);
    expect(sparsed.elements[0].type).toBe("ShellMITC4");
    expect(sparsed.elements[0].section.type).toBe("ElasticMembranePlateSection");
    expect(sparsed.diaphragms).toEqual([{ axis: 2, master: 5, slaves: [2, 3] }]);
    const shr = Model.fromJSON(sjson);
    expect(shr.toJSON()).toBe(sjson);
    const shb = Model.loadBinary(sh.saveBinary());
    expect(shb.toJSON()).toBe(sjson);
    const shc = sh.analysis("static", { algorithm: newton() }).run(1);
    const shrR = shr.analysis("static", { algorithm: newton() }).run(1);
    const shbR = shb.analysis("static", { algorithm: newton() }).run(1);
    expect(shrR.iterations).toEqual(shc.iterations);
    expect(shbR.iterations).toEqual(shc.iterations);
    expect(maxDiff(shrR.norms, shc.norms)).toBeLessThanOrEqual(1e-12);
    expect(maxDiff(shbR.norms, shc.norms)).toBeLessThanOrEqual(1e-12);
    expect(maxDiff(shr.reactions(), sh.reactions())).toBeLessThanOrEqual(1e-12);
    expect(maxDiff(shb.reactions(), sh.reactions())).toBeLessThanOrEqual(1e-12);
    for (let tag = 1; tag <= 6; tag++) {
      expect(maxDiff(shr.node(tag).disp(), sh.node(tag).disp())).toBeLessThanOrEqual(1e-12);
      expect(maxDiff(shb.node(tag).disp(), sh.node(tag).disp())).toBeLessThanOrEqual(1e-12);
    }
    expect(maxDiff(shr.element(1).stress(), sh.element(1).stress())).toBeLessThanOrEqual(1e-12);

    // Brick + ElasticIsotropic + surfaceLoad
    const bm = new Model({ ndm: 3, ndf: 3 });
    const bc = [
      [0, 0, 0],
      [1, 0, 0],
      [1, 1, 0],
      [0, 1, 0],
      [0, 0, 1],
      [1, 0, 1],
      [1, 1, 1],
      [0, 1, 1],
    ];
    const bn = bc.map(([x, y, z], i) => bm.addNode(i + 1, x, y, z));
    for (let i = 0; i < 4; i++) bn[i].fix("ux", "uy", "uz");
    const brick = bm.addElement(
      new Brick({ nodes: bn, material: new ElasticIsotropic({ E: 1000, nu: 0.3 }) }),
    );
    const bp = bm.plainPattern();
    bp.eleLoad(brick, { type: "surfaceLoad", face: 4, values: [1, 2, 3] });
    bm.analysis("static", { algorithm: newton() }).run(1);
    const bjson = bm.toJSON();
    expect(JSON.parse(bjson).elements[0].type).toBe("Brick");
    const br = Model.fromJSON(bjson);
    expect(br.toJSON()).toBe(bjson);
    const bbr = Model.loadBinary(bm.saveBinary());
    expect(bbr.toJSON()).toBe(bjson);
    const bcRes = bm.analysis("static", { algorithm: newton() }).run(1);
    const brRes = br.analysis("static", { algorithm: newton() }).run(1);
    const bbRes = bbr.analysis("static", { algorithm: newton() }).run(1);
    expect(brRes.iterations).toEqual(bcRes.iterations);
    expect(bbRes.iterations).toEqual(bcRes.iterations);
    expect(maxDiff(brRes.norms, bcRes.norms)).toBeLessThanOrEqual(1e-12);
    expect(maxDiff(bbRes.norms, bcRes.norms)).toBeLessThanOrEqual(1e-12);
    expect(maxDiff(br.reactions(), bm.reactions())).toBeLessThanOrEqual(1e-12);
    expect(maxDiff(bbr.reactions(), bm.reactions())).toBeLessThanOrEqual(1e-12);
    for (let tag = 1; tag <= 8; tag++) {
      expect(maxDiff(br.node(tag).disp(), bm.node(tag).disp())).toBeLessThanOrEqual(1e-12);
      expect(maxDiff(bbr.node(tag).disp(), bm.node(tag).disp())).toBeLessThanOrEqual(1e-12);
    }
    expect(maxDiff(br.element(1).stress(), bm.element(1).stress())).toBeLessThanOrEqual(1e-12);
  });

  it("empty model and single-node roundtrip; JSON structure stable", () => {
    const empty = new Model({ ndm: 2, ndf: 2 });
    const json = empty.toJSON();
    const parsed = JSON.parse(json);
    expect(parsed.version).toBe(1);
    expect(parsed.nodes).toEqual([]);
    expect(parsed.elements).toEqual([]);
    expect(parsed.patterns).toEqual([]);
    expect(parsed.rayleighK0).toBeNull();
    expect(Model.fromJSON(json).toJSON()).toBe(json);
    const bin = empty.saveBinary();
    expect(bin).toBeInstanceOf(Uint8Array);
    expect(Model.loadBinary(bin).toJSON()).toBe(json);

    const one = new Model({ ndm: 3, ndf: 6 });
    const nn = one.addNode(7, 1.5, -2.5, 3.5);
    nn.fix("ux", "uz", "rz");
    nn.mass({ ux: 1, uy: 2, uz: 3, rx: 0.1, ry: 0.2, rz: 0.3 });
    one.setTime(0.75);
    const j1 = one.toJSON();
    const p1 = JSON.parse(j1);
    expect(p1.time).toBe(0.75);
    expect(p1.nodes[0].tag).toBe(7);
    expect(p1.nodes[0].coords).toEqual([1.5, -2.5, 3.5]);
    const r1 = Model.fromJSON(j1);
    expect(r1.toJSON()).toBe(j1);
    expect(Array.from(r1.node(7).coords())).toEqual([1.5, -2.5, 3.5]);
    expect(Model.loadBinary(one.saveBinary()).toJSON()).toBe(j1);
  });

  it("B1: malformed state arrays rejected in fromJSON as FeaError badArgs (8 element types)", () => {
    type Mut = (s: any) => void;
    const cases: Array<[string, Mut, string]> = [
      ["FourNodeQuad", (s) => (s.elements[0].state.strain = []), "strain"],
      ["FourNodeQuad", (s) => s.elements[0].state.resisting.pop(), "resisting"],
      ["Tri31", (s) => (s.elements[0].state.resisting = []), "resisting"],
      ["SSPquad", (s) => (s.elements[0].state.cResisting = []), "cResisting"],
      ["Brick", (s) => (s.elements[0].state.stress = []), "stress"],
      ["SSPbrick", (s) => (s.elements[0].state.cStrain = []), "cStrain"],
      ["ShellMITC4", (s) => (s.elements[0].state.resisting = []), "resisting"],
      ["DispBeamColumn2D", (s) => (s.elements[0].state.sectionDeformations = []), "sectionDeformations"],
      ["DispBeamColumn2D", (s) => (s.elements[0].state.points = []), "points"],
      ["ForceBeamColumn2D", (s) => (s.elements[0].state.sectionForces = []), "sectionForces"],
      ["ForceBeamColumn2D", (s) => s.elements[0].state.cSectionDeformations.pop(), "cSectionDeformations"],
    ];
    for (const [kind, mutate, field] of cases) {
      const m = buildElement(kind);
      const json = m.toJSON();
      expect(Model.fromJSON(json).toJSON(), `${kind} unmodified roundtrip`).toBe(json);
      const parsed = JSON.parse(json);
      mutate(parsed);
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(parsed)), "badArgs");
      expect(err.name, `${kind}: must be FeaError, not RuntimeError/unreachable`).toBe("FeaError");
      expect(String(err.message), `${kind}/${field}`).toContain(field);
      expect(String(err.message)).toContain("expected");
    }
    // 精确字段/长度消息（quad 4 GP × 3 = 12）
    const q = buildElement("FourNodeQuad");
    const qp = JSON.parse(q.toJSON());
    qp.elements[0].state.strain = [];
    const qe = expectFeaError(() => Model.fromJSON(qp), "badArgs");
    expect(String(qe.message)).toContain("FourNodeQuad strain");
    expect(String(qe.message)).toContain("expected 12 entries, got 0");
  });

  it("B1: rayleighK0/Kc bounds, node/pattern lengths, trbdf2 history validated at fromJSON", () => {
    const buildSdof = () => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0),
        n2 = m.addNode(2, 1, 0);
      n1.fix("ux", "uy");
      n2.fix("uy");
      n2.mass({ ux: 1 });
      m.addElement(new Truss({ i: n1, j: n2, A: 1, rho: 0.1, material: new Elastic({ E: 100 }) }));
      const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
      p.nodalLoad(n2, { fx: 1 });
      m.rayleigh({ alphaM: 0.1, betaK: 0.02, betaKinit: 0.01, betaKcomm: 0.005 });
      return m;
    };
    const m = buildSdof();
    m.analysis("transient", { dt: 0.1, integrator: new Newmark(), algorithm: newton() }).run(1);
    const json = m.toJSON();
    const base = JSON.parse(json);
    expect(base.rayleighK0).not.toBeNull();
    for (const key of ["rayleighK0", "rayleighKc"]) {
      const parsed = JSON.parse(json);
      parsed[key] = [[999, 999, 1]];
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(parsed)), "badArgs");
      expect(String(err.message)).toContain(key);
      expect(String(err.message)).toContain("out of bounds");
    }
    {
      const parsed = JSON.parse(json);
      parsed.rayleighK0 = [[0, 0, 1], [0, 0, 2]];
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(parsed)), "badArgs");
      expect(String(err.message)).toContain("duplicate");
    }

    // 节点与模式荷载长度
    const t = new Model({ ndm: 2, ndf: 2 });
    const a = t.addNode(1, 0, 0),
      b = t.addNode(2, 1, 0);
    a.fix("ux", "uy");
    b.fix("uy");
    t.addElement(new Truss({ i: a, j: b, A: 1, material: new Elastic({ E: 100 }) }));
    const p = t.plainPattern(new ConstantSeries({ factor: 1 }));
    p.nodalLoad(b, { fx: 1 });
    t.analysis("static", { algorithm: newton() }).run(1);
    const tjson = t.toJSON();
    {
      const parsed = JSON.parse(tjson);
      parsed.nodes[1].disp.pop();
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(parsed)), "badArgs");
      expect(String(err.message)).toContain("disp");
      expect(String(err.message)).toContain("expected 2");
    }
    {
      const parsed = JSON.parse(tjson);
      parsed.nodes[0].coords.pop();
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(parsed)), "badArgs");
      expect(String(err.message)).toContain("coords");
    }
    {
      const parsed = JSON.parse(tjson);
      parsed.patterns[0].loads[0].values.pop();
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(parsed)), "badArgs");
      expect(String(err.message)).toContain("values");
    }
    {
      const parsed = JSON.parse(tjson);
      parsed.patterns[0].loads[0].node = 999;
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(parsed)), "notFound");
      expect(String(err.message)).toContain("999");
    }

    // TRBDF2 历史长度/奇偶
    const tb = new Model({ ndm: 2, ndf: 2 });
    const ta = tb.addNode(1, 0, 0),
      tn = tb.addNode(2, 1, 0);
    ta.fix("ux", "uy");
    tn.fix("uy");
    tn.mass({ ux: 1 });
    tb.addElement(new Truss({ i: ta, j: tn, A: 1, rho: 0.1, material: new Elastic({ E: 100 }) }));
    const tp = tb.plainPattern(new ConstantSeries({ factor: 1 }));
    tp.nodalLoad(tn, { fx: 1 });
    tb.analysis("transient", { dt: 0.1, integrator: new TRBDF2(), algorithm: newton() }).run(2);
    const tj = tb.toJSON();
    const tjp = JSON.parse(tj);
    expect(tjp.trbdf2.valid).toBe(true);
    expect(tjp.trbdf2.prevU.length).toBe(4);
    {
      const parsed = JSON.parse(tj);
      parsed.trbdf2.prevU.pop();
      parsed.trbdf2.prevV.pop();
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(parsed)), "badArgs");
      expect(String(err.message)).toContain("prevU");
      expect(String(err.message)).toContain("ndof");
    }
    {
      const parsed = JSON.parse(tj);
      parsed.trbdf2.valid = false;
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(parsed)), "badArgs");
      expect(String(err.message)).toContain("valid=false");
    }
  });

  it("M1/m1/m3: fiber point params, Steel02 dir, unknown JSON keys, loadBinary input types", () => {
    // M1：3 积分点 Disp/ForceBeam 后续截面参数被篡改 → badArgs；状态不同允许
    const elasticSection = () =>
      new FiberSection({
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
      });
    const buildBeam3 = (kind: string) => {
      const m = new Model({ ndm: 2, ndf: 3 });
      const n1 = m.addNode(1, 0, 0),
        n2 = m.addNode(2, 0, 3);
      n1.fix("all");
      m.addElement(
        kind === "DispBeamColumn2D"
          ? new DispBeamColumn2D({
              i: n1,
              j: n2,
              section: elasticSection(),
              integration: new Lobatto({ points: 3 }),
            })
          : new ForceBeamColumn2D({
              i: n1,
              j: n2,
              section: elasticSection(),
              integration: new Lobatto({ points: 3 }),
            }),
      );
      const p = m.plainPattern();
      p.nodalLoad(n2, { fx: 0.2, fy: -0.1, mz: 0.05 });
      m.analysis("static", { algorithm: newton() }).run(1);
      return m;
    };
    for (const kind of ["DispBeamColumn2D", "ForceBeamColumn2D"]) {
      const m = buildBeam3(kind);
      const json = m.toJSON();
      const parsed = JSON.parse(json);
      expect(parsed.elements[0].sections.length).toBe(3);
      expect(parsed.elements[0].sections[1].fibers[0].material.type).toBe("Elastic");
      for (const [path, value] of [
        ["yRel", 0.75],
        ["area", 2.5],
      ] as Array<[string, number]>) {
        const p = JSON.parse(json);
        p.elements[0].sections[1].fibers[0][path] = value;
        const err = expectFeaError(() => Model.fromJSON(JSON.stringify(p)), "badArgs");
        expect(String(err.message)).toContain("sections[1]");
        expect(String(err.message)).toContain("fibers[0]." + path);
      }
      {
        const p = JSON.parse(json);
        p.elements[0].sections[1].fibers[0].material.E = 2000;
        const err = expectFeaError(() => Model.fromJSON(JSON.stringify(p)), "badArgs");
        expect(String(err.message)).toContain("fibers[0].material.E");
      }
      {
        const p = JSON.parse(json);
        p.elements[0].sections[1].fibers[0].material.state.commitStrain = 0.001234;
        const rr = Model.fromJSON(JSON.stringify(p));
        const out = JSON.parse(rr.toJSON());
        expect(out.elements[0].sections[1].fibers[0].material.state.commitStrain).toBeCloseTo(0.001234, 15);
      }
      for (const [where, key, mutate] of [
        ["top", "extra", (p: any) => (p.extra = 1)],
        ["node", "extraNested", (p: any) => (p.nodes[0].extraNested = 1)],
        ["element", "extraEl", (p: any) => (p.elements[0].extraEl = 1)],
        ["fiber", "extraFiber", (p: any) => (p.elements[0].sections[0].fibers[0].extraFiber = 1)],
        ["series", "extraSeries", (p: any) => (p.patterns[0].series.extraSeries = 1)],
      ] as Array<[string, string, (p: any) => void]>) {
        const p = JSON.parse(json);
        mutate(p);
        const err = expectFeaError(() => Model.fromJSON(JSON.stringify(p)), "badArgs");
        expect(String(err.message), where).toContain(key);
      }
    }

    // m1：Steel02 dir 越界（如 257）拒绝
    const sm = buildSteel02Truss();
    const sjson = sm.toJSON();
    expect(Model.fromJSON(sjson).toJSON()).toBe(sjson);
    for (const bad of [257, 2, -2]) {
      const p = JSON.parse(sjson);
      p.elements[0].material.state.trial.dir = bad;
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(p)), "badArgs");
      expect(String(err.message)).toContain("Steel02");
      expect(String(err.message)).toContain("dir must be -1, 0 or 1");
    }

    // m3：顶层/节点未知键
    const t = new Model({ ndm: 2, ndf: 2 });
    const a = t.addNode(1, 0, 0),
      b = t.addNode(2, 1, 0);
    a.fix("ux", "uy");
    b.fix("uy");
    t.addElement(new Truss({ i: a, j: b, A: 1, material: new Elastic({ E: 100 }) }));
    const p = t.plainPattern(new ConstantSeries({ factor: 1 }));
    p.nodalLoad(b, { fx: 1 });
    t.analysis("static", { algorithm: newton() }).run(1);
    const tjson = t.toJSON();
    for (const [key, mutate] of [
      ["extra", (o: any) => (o.extra = 1)],
      ["extraNested", (o: any) => (o.nodes[0].extraNested = 1)],
    ] as Array<[string, (o: any) => void]>) {
      const o = JSON.parse(tjson);
      mutate(o);
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(o)), "badArgs");
      expect(String(err.message)).toContain(key);
    }

    // m2：loadBinary 接受 Uint8Array / Buffer / ArrayBuffer / DataView / subarray / 其他 TypedArray
    const NodeBuffer = (globalThis as any).Buffer;
    expect(NodeBuffer).toBeDefined();
    const bytes = t.saveBinary();
    expect(Model.loadBinary(bytes).toJSON()).toBe(tjson);
    expect(Model.loadBinary(NodeBuffer.from(bytes)).toJSON()).toBe(tjson);
    const ab = (bytes.buffer as ArrayBuffer).slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength);
    expect(Model.loadBinary(ab).toJSON()).toBe(tjson);
    const padded = new Uint8Array(bytes.length + 7);
    padded.set(bytes, 3);
    expect(Model.loadBinary(new DataView(padded.buffer, 3, bytes.length)).toJSON()).toBe(tjson);
    expect(Model.loadBinary(padded.subarray(3, 3 + bytes.length)).toJSON()).toBe(tjson);
    expect(Model.loadBinary(NodeBuffer.from(padded.buffer, 3, bytes.length)).toJSON()).toBe(tjson);
    // Uint16Array（选一个二进制长度为偶数的快照；偏移 4 字节，验证 byteOffset/byteLength）
    let evenJson = "";
    let evenBytes: Uint8Array | null = null;
    for (const nloads of [2, 3, 1, 4]) {
      const em = new Model({ ndm: 2, ndf: 2 });
      const ea = em.addNode(1, 0, 0),
        ebNode = em.addNode(2, 1, 0);
      ea.fix("ux", "uy");
      ebNode.fix("uy");
      em.addElement(new Truss({ i: ea, j: ebNode, A: 1, material: new Elastic({ E: 100 }) }));
      const ep = em.plainPattern(new ConstantSeries({ factor: 1 }));
      ep.nodalLoad(ebNode, { fx: 1 });
      if (nloads >= 2) ep.nodalLoad(ebNode, { fy: 0.5 });
      if (nloads >= 3) ep.nodalLoad(ea, { fx: 0.25 });
      if (nloads >= 4) ep.nodalLoad(ebNode, { fx: -0.125 });
      em.analysis("static", { algorithm: newton() }).run(1);
      const eb = em.saveBinary();
      if (eb.length % 2 === 0) {
        evenJson = em.toJSON();
        evenBytes = eb;
        break;
      }
    }
    expect(evenBytes, "need an even-length binary snapshot for Uint16Array view").not.toBeNull();
    const eb = evenBytes!;
    const eab = new ArrayBuffer(eb.length + 8);
    new Uint8Array(eab, 4, eb.length).set(eb);
    expect(Model.loadBinary(new Uint16Array(eab, 4, eb.length / 2)).toJSON()).toBe(evenJson);
    // 非字节视图 / 非法类型拒绝
    for (const bad of [Array.from(bytes), tjson, null, undefined, { length: 3 }] as any[]) {
      const err = expectFeaError(() => Model.loadBinary(bad), "badArgs");
      expect(String(err.message)).toContain("loadBinary");
    }
  });
});
