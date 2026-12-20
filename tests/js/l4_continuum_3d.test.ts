// SPDX-License-Identifier: MIT OR Apache-2.0
// L4 · 3D 实体（M4-02）—— Brick / SSPbrick / SSPquad + 3D eleLoad + stress()/strain()。
// 对拍 tests/golden/L4_continuum_3d.json（oracle: openseespy 3.8.0，9 case）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Elastic,
  ElasticIsotropic,
  Brick,
  SSPbrick,
  SSPquad,
  Truss,
  ConstantSeries,
  LinearSeries,
  Linear,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L4_continuum_3d.json"), "utf8"));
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

type AnyNode = any;
type AnyElem = any;

function buildFromSpec(spec: any) {
  const m = new Model({ ndm: spec.ndm, ndf: spec.ndf });
  const names = spec.ndf === 3 ? ["ux", "uy", "uz"] : ["ux", "uy"];
  const nodes: AnyNode[] = spec.nodes.map((coords: number[], i: number) =>
    m.addNode(i + 1, ...coords),
  );
  for (const [tag, dofs] of spec.fix) {
    nodes[tag - 1].fix(...dofs.map((d: number) => names[d]));
  }
  const mat = new ElasticIsotropic({ E: spec.E, nu: spec.nu });
  const elems: AnyElem[] = spec.elements.map((el: number[]) => {
    const ns = el.map((t) => nodes[t - 1]);
    if (spec.element_type === "SSPquad") {
      return m.addElement(
        new SSPquad({ nodes: ns, material: mat, thickness: spec.thickness, type: spec.type }),
      );
    }
    if (spec.element_type === "Brick") {
      return m.addElement(new Brick({ nodes: ns, material: mat }));
    }
    if (spec.element_type === "SSPbrick") {
      return m.addElement(new SSPbrick({ nodes: ns, material: mat }));
    }
    throw new Error(`unknown element_type ${spec.element_type}`);
  });
  const series = spec.series === "Linear" ? new LinearSeries() : new ConstantSeries();
  const pat = m.plainPattern(series);
  for (const row of spec.nodal_loads) {
    const [tag, ...vals] = row;
    const opts: any = {};
    for (let d = 0; d < spec.ndf; d++) opts["f" + names[d].slice(1)] = vals[d];
    pat.nodalLoad(nodes[tag - 1], opts);
  }
  for (const ld of spec.ele_loads) {
    const elref = elems[ld.element - 1];
    if (ld.type === "bodyForce") {
      pat.eleLoad(elref, { type: "bodyForce", values: ld.values });
    } else {
      const opts: any = { type: "surfaceLoad", values: ld.values };
      if (ld.face !== undefined) opts.face = ld.face;
      else opts.edge = ld.edge;
      pat.eleLoad(elref, opts);
    }
  }
  return { m, nodes, elems };
}

function checkCase(name: string) {
  const spec = golden.values[name];
  const { m, nodes, elems } = buildFromSpec(spec);
  const a = m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
  const res = a.run(spec.steps ?? 1);
  expect(res.ok, `${name}: run ok`).toBe(true);
  spec.u.forEach((row: number[], i: number) => {
    const u = nodes[i].disp();
    for (let d = 0; d < spec.ndf; d++) {
      expect(close(u[d], row[d]), `${name}: node ${i + 1} u[${d}] = ${u[d]} vs ${row[d]}`).toBe(true);
    }
  });
  const r = m.reactions();
  spec.reactions.forEach((row: number[], i: number) => {
    for (let d = 0; d < spec.ndf; d++) {
      const got = r[i * spec.ndf + d];
      expect(close(got, row[d]), `${name}: node ${i + 1} reaction[${d}] = ${got} vs ${row[d]}`).toBe(true);
    }
  });
  if (spec.stress) {
    spec.stress.forEach((row: number[], k: number) => {
      const got = elems[k].stress();
      expect(got.length, `${name}: stress len element ${k + 1}`).toBe(row.length);
      for (let j = 0; j < row.length; j++) {
        expect(close(got[j], row[j]), `${name}: el ${k + 1} stress[${j}] = ${got[j]} vs ${row[j]}`).toBe(true);
      }
    });
  }
  if (spec.strain) {
    spec.strain.forEach((row: number[], k: number) => {
      const got = elems[k].strain();
      expect(got.length, `${name}: strain len element ${k + 1}`).toBe(row.length);
      for (let j = 0; j < row.length; j++) {
        expect(close(got[j], row[j]), `${name}: el ${k + 1} strain[${j}] = ${got[j]} vs ${row[j]}`).toBe(true);
      }
    });
  }
  if (spec.forces) {
    spec.forces.forEach((row: number[], k: number) => {
      const got = elems[k].force();
      expect(got.length, `${name}: force len element ${k + 1}`).toBe(row.length);
      for (let j = 0; j < row.length; j++) {
        expect(close(got[j], row[j]), `${name}: el ${k + 1} force[${j}] = ${got[j]} vs ${row[j]}`).toBe(true);
      }
    });
  }
  return { m, nodes, elems };
}

const cubeCoords3D = [
  [0, 0, 0],
  [1, 0, 0],
  [1, 1, 0],
  [0, 1, 0],
  [0, 0, 1],
  [1, 0, 1],
  [1, 1, 1],
  [0, 1, 1],
];

function buildCube3D() {
  const m = new Model({ ndm: 3, ndf: 3 });
  const nodes: AnyNode[] = cubeCoords3D.map(([x, y, z], i) => m.addNode(i + 1, x, y, z));
  return { m, nodes };
}

function buildModel2D() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  const n3 = m.addNode(3, 1, 1);
  const n4 = m.addNode(4, 0, 1);
  return { m, n1, n2, n3, n4, nodes: [n1, n2, n3, n4] };
}

describe("L4 · 3D solid (Brick / SSPbrick / SSPquad + 3D eleLoad + stress/strain)", () => {
  it("example 8.1 cantilever brick beam (2x2x6, 5 steps) matches golden", () => {
    const { m } = checkCase("example8_1");
    const r = m.reactions();
    let sx = 0;
    let sy = 0;
    let sz = 0;
    for (let i = 0; i < r.length; i += 3) {
      sx += r[i];
      sy += r[i + 1];
      sz += r[i + 2];
    }
    expect(Math.abs(sx + 0.5)).toBeLessThan(1e-9);
    expect(Math.abs(sy + 0.5)).toBeLessThan(1e-9);
    expect(Math.abs(sz)).toBeLessThan(1e-9);
  });

  it("brick cases (body distorted / face load) match golden", () => {
    for (const name of ["brick_body_distorted", "brick_face_load"]) checkCase(name);
  });

  it("sspbrick cases (body / distorted face / nodal) match golden", () => {
    for (const name of ["sspbrick_cube_body", "sspbrick_distorted_face", "sspbrick_nodal_cube"]) {
      checkCase(name);
    }
  });

  it("sspquad cases (square body / distorted face / nodal) match golden", () => {
    for (const name of ["sspquad_square_body", "sspquad_distorted_face", "sspquad_nodal_square"]) {
      checkCase(name);
    }
  });

  it("patch tests: uniform tension gives exact linear field (≤1e-12)", () => {
    // ---- Brick & SSPbrick：2×1×1 网格，E=1000, nu=0.3, 右端面 4 均布 σ0=5
    for (const kind of ["Brick", "SSPbrick"] as const) {
      const E = 1000;
      const nu = 0.3;
      const sigma0 = 5;
      const m = new Model({ ndm: 3, ndf: 3 });
      const tags: any[] = [];
      for (let k = 0; k < 2; k++) {
        for (let j = 0; j < 2; j++) {
          for (let i = 0; i < 3; i++) {
            const tag = 1 + i + 3 * j + 6 * k;
            tags[tag] = m.addNode(tag, i, j, k);
          }
        }
      }
      tags[1].fix("ux", "uy", "uz");
      tags[4].fix("ux", "uz");
      tags[7].fix("ux");
      tags[10].fix("ux");
      const mat = new ElasticIsotropic({ E, nu });
      const mk = (ns: AnyNode[]) =>
        kind === "Brick"
          ? m.addElement(new Brick({ nodes: ns, material: mat }))
          : m.addElement(new SSPbrick({ nodes: ns, material: mat }));
      mk([tags[1], tags[2], tags[5], tags[4], tags[7], tags[8], tags[11], tags[10]]);
      const right = mk([tags[2], tags[3], tags[6], tags[5], tags[8], tags[9], tags[12], tags[11]]);
      const p = m.plainPattern(new ConstantSeries());
      p.eleLoad(right, { type: "surfaceLoad", face: 4, values: [sigma0, 0, 0] });
      m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() }).run(1);
      const ex = sigma0 / E;
      const ey = (-nu * sigma0) / E;
      for (let i = 0; i < 3; i++) {
        for (let j = 0; j < 2; j++) {
          for (let k = 0; k < 2; k++) {
            const tag = 1 + i + 3 * j + 6 * k;
            const u = tags[tag].disp();
            expect(Math.abs(u[0] - ex * i), `${kind} ux node ${tag}`).toBeLessThan(1e-12);
            expect(Math.abs(u[1] - ey * j), `${kind} uy node ${tag}`).toBeLessThan(1e-12);
            expect(Math.abs(u[2] - ey * k), `${kind} uz node ${tag}`).toBeLessThan(1e-12);
          }
        }
      }
    }
    // ---- SSPquad：2×1 网格 PlaneStress，t=1.2，右端 edge 2 均布 σ0=5
    {
      const E = 1000;
      const nu = 0.3;
      const sigma0 = 5;
      const t = 1.2;
      const m = new Model({ ndm: 2, ndf: 2 });
      const coords = [
        [0, 0],
        [1, 0],
        [2, 0],
        [0, 1],
        [1, 1],
        [2, 1],
      ];
      const nodes = coords.map(([x, y], i) => m.addNode(i + 1, x, y));
      nodes[0].fix("ux", "uy");
      nodes[3].fix("ux");
      const mat = new ElasticIsotropic({ E, nu });
      m.addElement(new SSPquad({ nodes: [nodes[0], nodes[1], nodes[4], nodes[3]], material: mat, thickness: t }));
      const right = m.addElement(
        new SSPquad({ nodes: [nodes[1], nodes[2], nodes[5], nodes[4]], material: mat, thickness: t }),
      );
      const p = m.plainPattern(new ConstantSeries());
      p.eleLoad(right, { type: "surfaceLoad", edge: 2, values: [sigma0, 0] });
      m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() }).run(1);
      const ex = sigma0 / E;
      const ey = (-nu * sigma0) / E;
      nodes.forEach((n, i) => {
        const u = n.disp();
        expect(Math.abs(u[0] - ex * coords[i][0]), `SSPquad ux node ${i + 1}`).toBeLessThan(1e-12);
        expect(Math.abs(u[1] - ey * coords[i][1]), `SSPquad uy node ${i + 1}`).toBeLessThan(1e-12);
      });
    }
  });

  it("Brick / SSPbrick / SSPquad option contract, geometry validation, addElement errors", () => {
    const mk = () => buildCube3D();
    // 构造与 getters
    {
      const { m, nodes } = mk();
      const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
      const b = new Brick({ nodes, material: mat });
      expect(b.kind).toBe("Brick");
      const sb = new SSPbrick({ nodes, material: mat });
      expect(sb.kind).toBe("SSPbrick");
      expect(m.addElement(b).tag).toBe(1);
      expect(m.addElement(sb).tag).toBe(2);
    }
    {
      const { m, nodes } = buildModel2D();
      const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
      const q = new SSPquad({ nodes, material: mat });
      expect(q.kind).toBe("SSPquad");
      expect(q.thickness).toBe(1);
      const q2 = new SSPquad({ nodes, material: mat, thickness: 2.5, type: "PlaneStrain" });
      expect(q2.thickness).toBe(2.5);
      expect(m.addElement(q).tag).toBe(1);
      expect(m.addElement(q).tag).toBe(2);
    }
    // 错误：节点数组 / 材料 / 未知键 / 厚度 / type
    {
      const { m, nodes } = mk();
      const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
      const bad = (fn: () => unknown, code = "badArgs") => expectFeaError(fn, code);
      bad(() => new Brick({ nodes: nodes.slice(0, 7) as any, material: mat }));
      bad(() => new Brick({ nodes: [...nodes, nodes[0]] as any, material: mat }));
      bad(() => new Brick({ nodes: [nodes[0], { tag: 2 }, ...nodes.slice(2)] as any, material: mat }));
      bad(() => new Brick({ nodes: 42 as any, material: mat }));
      bad(() => new Brick({ nodes } as any));
      bad(() => new Brick({ nodes, material: new Elastic({ E: 1000 }) as any }));
      bad(() => new Brick({ nodes, material: { kind: "ElasticIsotropic", E: 1000, nu: 0.3 } as any }));
      bad(() => new Brick({ nodes, material: mat, thickness: 1 } as any));
      bad(() => new Brick({ nodes, material: mat, bogus: 1 } as any));
      bad(() => new Brick(null as any));
      bad(() => new Brick(42 as any));
      bad(() => new SSPbrick({ nodes: nodes.slice(0, 7) as any, material: mat }));
      bad(() => new SSPbrick({ nodes, material: { kind: "ElasticIsotropic", E: 1000, nu: 0.3 } as any }));
      bad(() => new SSPbrick({ nodes, material: mat, thickness: 1 } as any));
      // addElement 几何：顺时针 / 缺失节点
      const rev = [nodes[0], nodes[3], nodes[2], nodes[1], nodes[4], nodes[7], nodes[6], nodes[5]];
      bad(() => m.addElement(new Brick({ nodes: rev, material: mat })));
      bad(() => m.addElement(new SSPbrick({ nodes: rev, material: mat })));
      const other = new Model({ ndm: 3, ndf: 3 });
      const n99 = other.addNode(99, 0, 0, 0);
      expectFeaError(() => m.addElement(new Brick({ nodes: [...nodes.slice(0, 7), n99] as any, material: mat })), "notFound");
      expectFeaError(() => m.addElement(new SSPbrick({ nodes: [...nodes.slice(0, 7), n99] as any, material: mat })), "notFound");
      // 2D 模型加 3D 单元 → badArgs
      const m2 = new Model({ ndm: 2, ndf: 2 });
      const q = [m2.addNode(1, 0, 0), m2.addNode(2, 1, 0), m2.addNode(3, 1, 1), m2.addNode(4, 0, 1)];
      bad(() => m2.addElement(new Brick({ nodes: [q[0], q[1], q[2], q[3], q[0], q[1], q[2], q[3]] as any, material: mat })));
      // 3D 模型加 2D SSPquad → badArgs
      bad(() => m.addElement(new SSPquad({ nodes: [nodes[0], nodes[1], nodes[2], nodes[3]], material: mat })));
    }
    {
      const { m, nodes } = buildModel2D();
      const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
      const bad = (fn: () => unknown, code = "badArgs") => expectFeaError(fn, code);
      bad(() => new SSPquad({ nodes: nodes.slice(0, 3) as any, material: mat }));
      bad(() => new SSPquad({ nodes: [nodes[0], { tag: 2 }, nodes[2], nodes[3]] as any, material: mat }));
      bad(() => new SSPquad({ nodes, material: new Elastic({ E: 1000 }) as any }));
      bad(() => new SSPquad({ nodes, material: mat, thickness: 0 }));
      bad(() => new SSPquad({ nodes, material: mat, thickness: -1 }));
      bad(() => new SSPquad({ nodes, material: mat, thickness: Number.NaN }), "nonFinite");
      bad(() => new SSPquad({ nodes, material: mat, thickness: Number.POSITIVE_INFINITY }), "nonFinite");
      bad(() => new SSPquad({ nodes, material: mat, type: "Bogus" }));
      bad(() => new SSPquad({ nodes, material: mat, bogus: 1 } as any));
      bad(() => new SSPquad(null as any));
      const cw = [nodes[0], nodes[3], nodes[2], nodes[1]];
      bad(() => m.addElement(new SSPquad({ nodes: cw, material: mat })));
      const other = new Model({ ndm: 2, ndf: 2 });
      const n99 = other.addNode(99, 0, 0);
      expectFeaError(() => m.addElement(new SSPquad({ nodes: [nodes[0], nodes[1], nodes[2], n99], material: mat })), "notFound");
    }
  });

  it("PlainPattern.eleLoad 3D contract (face/edge synonyms, validation) and stress/strain errors", () => {
    const { m, nodes } = buildCube3D();
    nodes.slice(0, 4).forEach((n) => n.fix("ux", "uy", "uz"));
    const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
    const brick = m.addElement(new Brick({ nodes, material: mat }));
    const sspb = m.addElement(new SSPbrick({ nodes, material: mat }));
    const truss = m.addElement(
      new Truss({ i: nodes[0], j: nodes[1], A: 1, material: new Elastic({ E: 1000 }) }),
    );
    const p = m.plainPattern(new ConstantSeries());
    // 错误句柄 / 选项
    expectFeaError(() => p.eleLoad(nodes[0] as any, { type: "bodyForce", values: [1, 0, 0] }), "badArgs");
    expectFeaError(() => p.eleLoad({ tag: brick.tag } as any, { type: "bodyForce", values: [1, 0, 0] }), "badArgs");
    expectFeaError(() => p.eleLoad(brick, null as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "bodyForce", values: [1, 0, 0], bogus: 1 } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { values: [1, 0, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "nope", values: [1, 0, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "bodyForce" } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "bodyForce", values: [1, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "bodyForce", values: [1, 0, 0, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "bodyForce", values: [1, Number.NaN, 0] } as any), "nonFinite");
    expectFeaError(
      () => p.eleLoad(brick, { type: "bodyForce", values: [0, Number.POSITIVE_INFINITY, 0] } as any),
      "nonFinite",
    );
    expectFeaError(() => p.eleLoad(brick, { type: "bodyForce", values: [1, 0, 0], edge: 1 } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "bodyForce", values: [1, 0, 0], face: 1 } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "surfaceLoad", values: [1, 0, 0] } as any), "badArgs");
    expectFeaError(
      () => p.eleLoad(brick, { type: "surfaceLoad", edge: 1, face: 1, values: [1, 0, 0] } as any),
      "badArgs",
    );
    expectFeaError(() => p.eleLoad(brick, { type: "surfaceLoad", face: 0, values: [1, 0, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "surfaceLoad", face: 7, values: [1, 0, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "surfaceLoad", face: 1.5, values: [1, 0, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "surfaceLoad", face: Number.NaN, values: [1, 0, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(brick, { type: "surfaceLoad", face: 2, values: [1, 0] } as any), "badArgs");
    expectFeaError(
      () => p.eleLoad(brick, { type: "surfaceLoad", face: 2, values: [1, Number.NaN, 0] } as any),
      "nonFinite",
    );
    // face / edge 同义：3D 用 edge 亦可；2D 用 face alias 亦可（互斥）
    p.eleLoad(brick, { type: "surfaceLoad", face: 2, values: [0, 0, -1] } as any);
    p.eleLoad(brick, { type: "surfaceLoad", edge: 2, values: [0, 0, -1] } as any);
    p.eleLoad(brick, { type: "bodyForce", values: [1, 2, 3] });
    // SSPbrick 同样支持面荷载
    p.eleLoad(sspb, { type: "surfaceLoad", face: 3, values: [1, 0, 0] });
    expectFeaError(() => p.eleLoad(sspb, { type: "surfaceLoad", face: 7, values: [1, 0, 0] }) as any, "badArgs");
    // 不支持的单元 → unimplemented
    expectFeaError(() => p.eleLoad(truss, { type: "bodyForce", values: [1, 0, 0] }), "unimplemented");
    expectFeaError(() => p.eleLoad(truss, { type: "surfaceLoad", face: 1, values: [1, 0, 0] }), "unimplemented");
    expectFeaError(() => truss.stress(), "unimplemented");
    expectFeaError(() => truss.strain(), "unimplemented");
    // 未求解前 stress/strain 为 0 长度符合约定
    expect(Array.from(sspb.stress())).toEqual(new Array(6).fill(0));
    expect(Array.from(sspb.strain())).toEqual(new Array(6).fill(0));
    expect(Array.from(brick.stress())).toEqual(new Array(48).fill(0));
    expect(Array.from(brick.strain())).toEqual(new Array(48).fill(0));
    // 2D SSPquad 的 face alias 与 edge
    {
      const m2 = buildModel2D();
      const mat2 = new ElasticIsotropic({ E: 1000, nu: 0.3 });
      const q = m2.m.addElement(new SSPquad({ nodes: m2.nodes, material: mat2, thickness: 2 }));
      const p2 = m2.m.plainPattern(new ConstantSeries());
      p2.eleLoad(q, { type: "surfaceLoad", edge: 2, values: [1, 0] });
      p2.eleLoad(q, { type: "surfaceLoad", face: 2, values: [1, 0] });
      expectFeaError(() => p2.eleLoad(q, { type: "surfaceLoad", edge: 5, values: [1, 0] }), "badArgs");
      expect(Array.from(q.stress())).toEqual(new Array(3).fill(0));
      expect(Array.from(q.strain())).toEqual(new Array(3).fill(0));
    }
  });

  it("3D eleLoad follows pattern series / loadConst / setTime semantics", () => {
    const mk = () => {
      const { m, nodes } = buildCube3D();
      nodes.slice(0, 4).forEach((n) => n.fix("ux", "uy", "uz"));
      const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
      const el = m.addElement(new SSPbrick({ nodes, material: mat }));
      return { m, nodes, el };
    };
    // 默认 LinearSeries：每步 P ∝ t（t=1,2）
    {
      const { m, nodes, el } = mk();
      m.plainPattern().eleLoad(el, { type: "bodyForce", values: [1, 0, 0] });
      const a = m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
      a.run(1);
      const u1 = Array.from(nodes[4].disp());
      a.run(1);
      const u2 = Array.from(nodes[4].disp());
      for (let d = 0; d < 3; d++) {
        expect(Math.abs(u2[d] - 2 * u1[d])).toBeLessThan(1e-10);
      }
    }
    // loadConst 冻结：下一步位移不变；setTime 不改冻结
    {
      const { m, nodes, el } = mk();
      m.plainPattern().eleLoad(el, { type: "surfaceLoad", face: 2, values: [0, 0, -2] });
      const a = m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
      a.run(1);
      const u1 = Array.from(nodes[4].disp());
      m.loadConst();
      a.run(1);
      const u2 = Array.from(nodes[4].disp());
      for (let d = 0; d < 3; d++) expect(Math.abs(u2[d] - u1[d])).toBeLessThan(1e-12);
      m.setTime(100);
      a.run(1);
      const u3 = Array.from(nodes[4].disp());
      for (let d = 0; d < 3; d++) expect(Math.abs(u3[d] - u1[d])).toBeLessThan(1e-12);
    }
  });
});
