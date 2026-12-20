// SPDX-License-Identifier: MIT OR Apache-2.0
// L4 · 2D 连续体（M4-01）—— ElasticIsotropic + FourNodeQuad / Tri31 + eleLoad + stress/strain。
// 对拍 tests/golden/L4_continuum_2d.json（oracle: openseespy 3.8.0，9 case）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Elastic,
  ElasticIsotropic,
  FourNodeQuad,
  Tri31,
  Truss,
  ConstantSeries,
  Linear,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L4_continuum_2d.json"), "utf8"));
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

function buildFromSpec(spec: any) {
  const m = new Model({ ndm: spec.ndm, ndf: spec.ndf });
  const nodes: AnyNode[] = spec.nodes.map(([x, y]: [number, number], i: number) => m.addNode(i + 1, x, y));
  const names = ["ux", "uy"];
  for (const [tag, dofs] of spec.fix) {
    nodes[tag - 1].fix(...dofs.map((d: number) => names[d]));
  }
  const mat = new ElasticIsotropic({ E: spec.E, nu: spec.nu });
  const elems = spec.elements.map((el: number[]) => {
    const ns = el.map((t) => nodes[t - 1]);
    const opts = { nodes: ns, material: mat, thickness: spec.thickness, type: spec.type };
    return spec.element_type === "FourNodeQuad"
      ? m.addElement(new FourNodeQuad(opts))
      : m.addElement(new Tri31(opts));
  });
  const pat = m.plainPattern(new ConstantSeries({ factor: 1 }));
  for (const [tag, fx, fy] of spec.nodal_loads) {
    pat.nodalLoad(nodes[tag - 1], { fx, fy });
  }
  for (const ld of spec.ele_loads) {
    const elref = elems[ld.element - 1];
    if (ld.type === "bodyForce") {
      pat.eleLoad(elref, { type: "bodyForce", values: ld.values });
    } else {
      pat.eleLoad(elref, { type: "surfaceLoad", edge: ld.edge, values: ld.values });
    }
  }
  return { m, nodes, elems };
}

function checkCase(name: string) {
  const spec = golden.values[name];
  const { m, nodes, elems } = buildFromSpec(spec);
  const a = m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
  const res = a.run(1);
  expect(res.ok, `${name}: run ok`).toBe(true);
  // 位移
  spec.u.forEach((row: number[], i: number) => {
    const u = nodes[i].disp();
    for (let d = 0; d < spec.ndf; d++) {
      expect(close(u[d], row[d]), `${name}: node ${i + 1} u[${d}] = ${u[d]} vs ${row[d]}`).toBe(true);
    }
  });
  // 反力
  const r = m.reactions();
  spec.reactions.forEach((row: number[], i: number) => {
    for (let d = 0; d < spec.ndf; d++) {
      const got = r[i * spec.ndf + d];
      expect(close(got, row[d]), `${name}: node ${i + 1} reaction[${d}] = ${got} vs ${row[d]}`).toBe(true);
    }
  });
  // 应力
  spec.stress.forEach((row: number[], k: number) => {
    const got = elems[k].stress();
    expect(got.length, `${name}: stress len element ${k + 1}`).toBe(row.length);
    for (let j = 0; j < row.length; j++) {
      expect(close(got[j], row[j]), `${name}: el ${k + 1} stress[${j}] = ${got[j]} vs ${row[j]}`).toBe(true);
    }
  });
  // 应变（仅四边形——tri31 的 strain 在 OpenSees 3.8 返回空）
  if (spec.strain) {
    spec.strain.forEach((row: number[], k: number) => {
      const got = elems[k].strain();
      expect(got.length, `${name}: strain len element ${k + 1}`).toBe(row.length);
      for (let j = 0; j < row.length; j++) {
        expect(close(got[j], row[j]), `${name}: el ${k + 1} strain[${j}] = ${got[j]} vs ${row[j]}`).toBe(true);
      }
    });
  }
  // 单元力（仅纯节点/等价节点荷载 case）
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

function buildModel2D() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  const n3 = m.addNode(3, 1, 1);
  const n4 = m.addNode(4, 0, 1);
  return { m, n1, n2, n3, n4, nodes: [n1, n2, n3, n4] };
}

describe("L4 · 2D continuum (ElasticIsotropic + FourNodeQuad / Tri31 + eleLoad + stress/strain)", () => {
  it("example 6.1 solid beam (8x2 quads, plane strain) matches golden", () => {
    const { m } = checkCase("example6_1");
    // 总反力 = 总外载（两节点 fy=-1）→ ΣRy = +2
    const r = m.reactions();
    let sx = 0;
    let sy = 0;
    for (let i = 0; i < r.length; i += 2) {
      sx += r[i];
      sy += r[i + 1];
    }
    expect(Math.abs(sx)).toBeLessThan(1e-9);
    expect(Math.abs(sy - 2)).toBeLessThan(1e-9);
  });

  it("quad cases (body / distorted / edge / wrap / nodal+forces) match golden", () => {
    for (const name of [
      "quad_body_plane_stress",
      "quad_body_distorted",
      "quad_edge_load",
      "quad_edge_load_wrap",
      "quad_nodal_distorted",
    ]) {
      checkCase(name);
    }
  });

  it("tri31 cases (body / plane strain nodal+forces / edge loads) match golden", () => {
    for (const name of ["tri31_body_plane_stress", "tri31_nodal_plane_strain", "tri31_edge_load"]) {
      checkCase(name);
    }
    // tri31 的 strain() 通过平面应力反算校验（OpenSees 3.8 strain 返回空）
    const spec = golden.values.tri31_nodal_plane_strain;
    const { elems } = checkCase("tri31_nodal_plane_strain");
    const E = spec.E;
    const nu = spec.nu;
    // 平面应变 D（3×3）求逆 → ε = D^{-1} σ
    const c = E / ((1 + nu) * (1 - 2 * nu));
    const D = [c * (1 - nu), c * nu, 0, c * nu, c * (1 - nu), 0, 0, 0, E / (2 * (1 + nu))];
    const det = D[0] * D[4] - D[1] * D[3];
    spec.stress.forEach((s: number[], k: number) => {
      const eps = elems[k].strain();
      const e11 = (D[4] * s[0] - D[1] * s[1]) / det;
      const e22 = (-D[3] * s[0] + D[0] * s[1]) / det;
      const g12 = s[2] / D[8];
      expect(Math.abs(eps[0] - e11)).toBeLessThan(1e-9);
      expect(Math.abs(eps[1] - e22)).toBeLessThan(1e-9);
      expect(Math.abs(eps[2] - g12)).toBeLessThan(1e-9);
    });
  });

  it("patch test: uniform tension via surfaceLoad gives exact linear field (≤1e-12)", () => {
    // ---- quad：2×2 网格，[0,2]×[0,1]，plane stress，左边界 ux=0 + 左下 uy=0，右边界 σ0=5
    for (const kind of ["FourNodeQuad", "Tri31"] as const) {
      const m = new Model({ ndm: 2, ndf: 2 });
      const E = 1000;
      const nu = 0.3;
      const sigma0 = 5;
      const t = 1.2;
      const mat = new ElasticIsotropic({ E, nu });
      const nodes: AnyNode[] = [];
      const elems: any[] = [];
      const pat = m.plainPattern(new ConstantSeries());
      if (kind === "FourNodeQuad") {
        for (let j = 0; j < 3; j++) {
          for (let i = 0; i < 3; i++) nodes.push(m.addNode(1 + j * 3 + i, i, 0.5 * j));
        }
        for (let j = 0; j < 3; j++) nodes[j * 3].fix("ux");
        nodes[0].fix("uy");
        for (let j = 0; j < 2; j++) {
          for (let i = 0; i < 2; i++) {
            const a = 1 + j * 3 + i;
            const ns = [nodes[a - 1], nodes[a], nodes[a + 3], nodes[a + 2]];
            elems.push(m.addElement(new FourNodeQuad({ nodes: ns, material: mat, thickness: t })));
          }
        }
        // 右列单元（i=1）：elems[1], elems[3]，edge 2 = 节点 2→3（x=2）
        pat.eleLoad(elems[1], { type: "surfaceLoad", edge: 2, values: [sigma0, 0] });
        pat.eleLoad(elems[3], { type: "surfaceLoad", edge: 2, values: [sigma0, 0] });
      } else {
        const n1 = m.addNode(1, 0, 0);
        const n2 = m.addNode(2, 2, 0);
        const n3 = m.addNode(3, 2, 1);
        const n4 = m.addNode(4, 0, 1);
        nodes.push(n1, n2, n3, n4);
        n1.fix("ux", "uy");
        n4.fix("ux");
        const e1 = m.addElement(new Tri31({ nodes: [n1, n2, n3], material: mat, thickness: t }));
        elems.push(e1);
        elems.push(m.addElement(new Tri31({ nodes: [n1, n3, n4], material: mat, thickness: t })));
        pat.eleLoad(e1, { type: "surfaceLoad", edge: 2, values: [sigma0, 0] });
      }
      m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() }).run(1);
      const exx = sigma0 / E;
      const eyy = (-nu * sigma0) / E;
      for (const n of nodes) {
        const [x, y] = n.coords();
        const u = n.disp();
        expect(Math.abs(u[0] - exx * x), `${kind} ux`).toBeLessThan(1e-12);
        expect(Math.abs(u[1] - eyy * y), `${kind} uy`).toBeLessThan(1e-12);
      }
      for (const el of elems) {
        const s = el.stress();
        for (let j = 0; j < s.length; j += 3) {
          expect(Math.abs(s[j] - sigma0), `${kind} σ11`).toBeLessThan(1e-9);
          expect(Math.abs(s[j + 1]), `${kind} σ22`).toBeLessThan(1e-9);
          expect(Math.abs(s[j + 2]), `${kind} τ12`).toBeLessThan(1e-9);
        }
        const eps = el.strain();
        for (let j = 0; j < eps.length; j += 3) {
          expect(Math.abs(eps[j] - exx), `${kind} ε11`).toBeLessThan(1e-12);
          expect(Math.abs(eps[j + 1] - eyy), `${kind} ε22`).toBeLessThan(1e-12);
          expect(Math.abs(eps[j + 2]), `${kind} γ12`).toBeLessThan(1e-12);
        }
      }
    }
  });

  it("ElasticIsotropic option contract and validation", () => {
    const iso = new ElasticIsotropic({ E: 1000, nu: 0.3 });
    expect(iso.E).toBe(1000);
    expect(iso.nu).toBe(0.3);
    expect(iso.kind).toBe("ElasticIsotropic");
    expect(new ElasticIsotropic({ E: 1000, nu: -0.9 }).nu).toBe(-0.9);
    expectFeaError(() => new ElasticIsotropic({ E: 0, nu: 0.3 }), "badArgs");
    expectFeaError(() => new ElasticIsotropic({ E: -1, nu: 0.3 }), "badArgs");
    expectFeaError(() => new ElasticIsotropic({ E: Number.NaN, nu: 0.3 }), "nonFinite");
    expectFeaError(() => new ElasticIsotropic({ E: Number.POSITIVE_INFINITY, nu: 0.3 }), "nonFinite");
    expectFeaError(() => new ElasticIsotropic({ E: 1000, nu: Number.NaN }), "nonFinite");
    expectFeaError(() => new ElasticIsotropic({ E: 1000, nu: Number.NEGATIVE_INFINITY }), "nonFinite");
    expectFeaError(() => new ElasticIsotropic({ E: 1000, nu: -1 }), "badArgs");
    expectFeaError(() => new ElasticIsotropic({ E: 1000, nu: 0.5 }), "badArgs");
    expectFeaError(() => new ElasticIsotropic({ E: 1000, nu: 1.5 }), "badArgs");
    expectFeaError(() => new ElasticIsotropic({ E: 1000 } as any), "badArgs");
    expectFeaError(() => new ElasticIsotropic({ E: 1000, nu: 0.3, bogus: 1 } as any), "badArgs");
    expectFeaError(() => new ElasticIsotropic(null as any), "badArgs");
  });

  it("FourNodeQuad / Tri31 option contract, geometry validation, and addElement errors", () => {
    const mk = () => buildModel2D();
    {
      const { m, n1, n2, n3, n4 } = mk();
      const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
      const q = new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat });
      expect(q.kind).toBe("FourNodeQuad");
      expect(q.thickness).toBe(1);
      const q2 = new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat, thickness: 2.5, type: "PlaneStrain" });
      expect(q2.thickness).toBe(2.5);
      const tri = new Tri31({ nodes: [n1, n2, n3], material: mat });
      expect(tri.kind).toBe("Tri31");
      expect(tri.thickness).toBe(1);
      expect(new Tri31({ nodes: [n1, n2, n3], material: mat, thickness: 3, type: "PlaneStrain" }).thickness).toBe(3);
      // 规格对象可复用（同一 material、同一节点数组）
      const e1 = m.addElement(q);
      const e2 = m.addElement(new Tri31({ nodes: [n1, n2, n3], material: mat }));
      expect(e1.tag).toBe(1);
      expect(e2.tag).toBe(2);
    }
    {
      const { m, n1, n2, n3, n4 } = mk();
      const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
      const bad = (fn: () => unknown, code = "badArgs") => expectFeaError(fn, code);
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3] as any, material: mat }));
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4, n1] as any, material: mat }));
      bad(() => new FourNodeQuad({ nodes: [n1, { tag: 1 }, n3, n4] as any, material: mat }));
      bad(() => new FourNodeQuad({ nodes: 42 as any, material: mat }));
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4] } as any));
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: new Elastic({ E: 1000 }) as any }));
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: [mat] as any }));
      // 鸭子类型手写对象（无 __wbg_ptr，不是 wasm ElasticIsotropic 实例）→ badArgs
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: { kind: "ElasticIsotropic", E: 1000, nu: 0.3 } as any }));
      bad(() => new Tri31({ nodes: [n1, n2, n3], material: { kind: "ElasticIsotropic", E: 1000, nu: 0.3 } as any }));
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat, thickness: 0 }));
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat, thickness: -1 }));
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat, thickness: Number.NaN }), "nonFinite");
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat, thickness: Number.POSITIVE_INFINITY }), "nonFinite");
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat, type: "PlaneStress2D" }));
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat, type: 1 as any }));
      bad(() => new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat, bogus: 1 } as any));
      bad(() => new FourNodeQuad(null as any));
      bad(() => new FourNodeQuad(42 as any));
      bad(() => new Tri31({ nodes: [n1, n2] as any, material: mat }));
      bad(() => new Tri31({ nodes: [n1, { tag: 2 }, n3] as any, material: mat }));
      bad(() => new Tri31({ nodes: [n1, n2, n3], material: mat, thickness: 0 }));
      bad(() => new Tri31({ nodes: [n1, n2, n3], material: mat, thickness: Number.NaN }), "nonFinite");
      bad(() => new Tri31({ nodes: [n1, n2, n3], material: mat, type: "Bogus" }));
      bad(() => new Tri31({ nodes: [n1, n2, n3], material: mat, bogus: 1 } as any));
      // addElement 几何校验：顺时针 → badArgs；缺节点 → notFound
      bad(() => m.addElement(new FourNodeQuad({ nodes: [n1, n4, n3, n2], material: mat })));
      bad(() => m.addElement(new Tri31({ nodes: [n1, n3, n2], material: mat })));
      const other = new Model({ ndm: 2, ndf: 2 });
      const n99 = other.addNode(99, 0, 0);
      expectFeaError(() => m.addElement(new FourNodeQuad({ nodes: [n1, n2, n3, n99], material: mat })), "notFound");
      expectFeaError(() => m.addElement(new Tri31({ nodes: [n1, n2, n99], material: mat })), "notFound");
      // 模型维度不符 → badArgs（ndm=3）
      const m3 = new Model({ ndm: 3, ndf: 3 });
      const a1 = m3.addNode(1, 0, 0, 0);
      const a2 = m3.addNode(2, 1, 0, 0);
      const a3 = m3.addNode(3, 1, 1, 0);
      const a4 = m3.addNode(4, 0, 1, 0);
      expectFeaError(() => m3.addElement(new FourNodeQuad({ nodes: [a1, a2, a3, a4], material: mat })), "badArgs");
      expectFeaError(() => m3.addElement(new Tri31({ nodes: [a1, a2, a3], material: mat })), "badArgs");
    }
  });

  it("PlainPattern.eleLoad contract and stress/strain query errors", () => {
    const { m, n1, n2, n3, n4 } = buildModel2D();
    const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
    const quad = m.addElement(new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat, thickness: 2 }));
    const truss = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 1000 }) }));
    const p = m.plainPattern(new ConstantSeries());
    // 错误句柄 / 选项
    expectFeaError(() => p.eleLoad(n1 as any, { type: "bodyForce", values: [1, 0] }), "badArgs");
    expectFeaError(() => p.eleLoad({ tag: quad.tag } as any, { type: "bodyForce", values: [1, 0] }), "badArgs");
    expectFeaError(() => p.eleLoad(quad, null as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, 42 as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "bodyForce", values: [1, 0], bogus: 1 } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { values: [1, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "nope", values: [1, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "bodyForce" } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "bodyForce", values: "x" } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "bodyForce", values: [1, 0], edge: 1 } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "bodyForce", values: [1] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "bodyForce", values: [1, 0, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "bodyForce", values: [Number.NaN, 0] } as any), "nonFinite");
    expectFeaError(() => p.eleLoad(quad, { type: "bodyForce", values: [0, Number.POSITIVE_INFINITY] } as any), "nonFinite");
    expectFeaError(() => p.eleLoad(quad, { type: "surfaceLoad", values: [1, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "surfaceLoad", edge: 1, face: 1, values: [1, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "surfaceLoad", edge: 0, values: [1, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "surfaceLoad", edge: 1.5, values: [1, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "surfaceLoad", edge: Number.NaN, values: [1, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "surfaceLoad", edge: 5, values: [1, 0] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "surfaceLoad", edge: 1, values: [1] } as any), "badArgs");
    expectFeaError(() => p.eleLoad(quad, { type: "surfaceLoad", edge: 1, values: [Number.NaN, 0] } as any), "nonFinite");
    // 不支持 eleLoad 的单元 → unimplemented
    expectFeaError(() => p.eleLoad(truss, { type: "bodyForce", values: [1, 0] }), "unimplemented");
    expectFeaError(() => p.eleLoad(truss, { type: "surfaceLoad", edge: 1, values: [1, 0] }), "unimplemented");
    // 非连续体单元的 stress/strain → unimplemented
    expectFeaError(() => truss.stress(), "unimplemented");
    expectFeaError(() => truss.strain(), "unimplemented");
    // 连续体未求解前查询为 0 长度符合约定
    expect(Array.from(quad.stress())).toEqual(new Array(12).fill(0));
    expect(Array.from(quad.strain())).toEqual(new Array(12).fill(0));
  });

  it("eleLoad follows pattern series / loadConst / setTime semantics", () => {
    const mk = () => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 1, 0);
      const n3 = m.addNode(3, 1, 1);
      const n4 = m.addNode(4, 0, 1);
      n1.fix("ux", "uy");
      n4.fix("ux");
      const mat = new ElasticIsotropic({ E: 1000, nu: 0.3 });
      const el = m.addElement(new FourNodeQuad({ nodes: [n1, n2, n3, n4], material: mat, thickness: 2 }));
      return { m, n2, n3, el };
    };
    // 默认 LinearSeries：每步 P ∝ t（t=1,2）
    {
      const { m, n2, el } = mk();
      m.plainPattern().eleLoad(el, { type: "bodyForce", values: [1, 0] });
      const a = m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
      a.run(1);
      const u1 = Array.from(n2.disp());
      a.run(1);
      const u2 = Array.from(n2.disp());
      expect(Math.abs(u2[0] - 2 * u1[0])).toBeLessThan(1e-10);
      expect(Math.abs(u2[1] - 2 * u1[1])).toBeLessThan(1e-10);
    }
    // loadConst 后荷载冻结：下一步位移不变
    {
      const { m, n2, el } = mk();
      m.plainPattern().eleLoad(el, { type: "bodyForce", values: [1, 0] });
      const a = m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
      a.run(1);
      const u1 = Array.from(n2.disp());
      m.loadConst();
      a.run(1);
      const u2 = Array.from(n2.disp());
      for (let d = 0; d < 2; d++) expect(Math.abs(u2[d] - u1[d])).toBeLessThan(1e-12);
      // setTime 不改冻结荷载
      m.setTime(100);
      a.run(1);
      const u3 = Array.from(n2.disp());
      for (let d = 0; d < 2; d++) expect(Math.abs(u3[d] - u1[d])).toBeLessThan(1e-12);
    }
  });
});
