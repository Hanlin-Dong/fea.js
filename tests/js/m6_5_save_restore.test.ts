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
  FourNodeQuad,
  Lobatto,
  Model,
  Newmark,
  NewtonRaphson,
  RectPatch,
  ShellMITC4,
  Steel01,
  StraightLayer,
  TRBDF2,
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

  it("JSON error paths and unsupported objects (recorder/envelope/uniformExcitation/custom JS material)", () => {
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

    // recorder → unimplemented ("cannot serialize … recorder")
    const r = new Model({ ndm: 2, ndf: 2 });
    const ra = r.addNode(1, 0, 0);
    const rb = r.addNode(2, 1, 0);
    ra.fix("ux", "uy");
    rb.fix("uy");
    r.addElement(new Truss({ i: ra, j: rb, A: 1, material: new Elastic({ E: 100 }) }));
    r.recorder({ node: rb, dof: "ux", response: "disp" });
    const eR = expectFeaError(() => r.toJSON(), "unimplemented");
    expect(String(eR.message)).toContain("cannot serialize");
    expect(String(eR.message)).toContain("recorder");
    expectFeaError(() => r.saveBinary(), "unimplemented");

    // envelopeRecorder → unimplemented
    const env = new Model({ ndm: 2, ndf: 2 });
    const ea = env.addNode(1, 0, 0);
    const eb = env.addNode(2, 1, 0);
    ea.fix("ux", "uy");
    eb.fix("uy");
    env.addElement(new Truss({ i: ea, j: eb, A: 1, material: new Elastic({ E: 100 }) }));
    env.envelopeRecorder({ node: eb, dof: "ux", response: "disp" });
    const eEnv = expectFeaError(() => env.toJSON(), "unimplemented");
    expect(String(eEnv.message)).toContain("cannot serialize");
    expect(String(eEnv.message)).toContain("envelope");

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
    // 冻结后继续一步：连续 vs 恢复
    m.analysis("static", { algorithm: newton() }).run(1);
    r.analysis("static", { algorithm: newton() }).run(1);
    rb.analysis("static", { algorithm: newton() }).run(1);
    for (let tag = 1; tag <= 4; tag++) {
      expect(maxDiff(r.node(tag).disp(), m.node(tag).disp())).toBeLessThanOrEqual(1e-12);
      expect(maxDiff(rb.node(tag).disp(), m.node(tag).disp())).toBeLessThanOrEqual(1e-12);
    }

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
    sh.analysis("static", { algorithm: newton() }).run(1);
    shr.analysis("static", { algorithm: newton() }).run(1);
    shb.analysis("static", { algorithm: newton() }).run(1);
    for (let tag = 1; tag <= 6; tag++) {
      expect(maxDiff(shr.node(tag).disp(), sh.node(tag).disp())).toBeLessThanOrEqual(1e-12);
      expect(maxDiff(shb.node(tag).disp(), sh.node(tag).disp())).toBeLessThanOrEqual(1e-12);
    }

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
    expect(Model.fromJSON(bjson).toJSON()).toBe(bjson);
    expect(Model.loadBinary(bm.saveBinary()).toJSON()).toBe(bjson);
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
});
