// SPDX-License-Identifier: MIT OR Apache-2.0
// L4 · 壳（M4-03）—— ElasticMembranePlateSection + ShellMITC4 + rigidDiaphragm。
// 对拍 tests/golden/L4_shell.json（oracle: openseespy 3.8.0，8 case）：
// example7_1（block2D 8×2 曲面壳屋顶 5 步）· shell_plate_bending · shell_membrane_patch ·
// shell_inclined_or_vertical · shell_surface_or_body_load · shell_wall_diaphragm ·
// shell_distorted · shell_warped；比 u / reactions / forces（OpenSees 3.8 壳 stress 为空）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Elastic,
  ElasticIsotropic,
  ElasticMembranePlateSection,
  ShellMITC4,
  Truss,
  ConstantSeries,
  LinearSeries,
  Linear,
  DisplacementControl,
  Newmark,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L4_shell.json"), "utf8"));
const rtol: number = golden.tolerance.rtol;
const atol: number = golden.tolerance.atol;
const close = (a: number, b: number) =>
  Math.abs(a - b) <= atol + rtol * Math.max(Math.abs(a), Math.abs(b));

function expectFeaError(fn: () => unknown, code: string, messagePart?: string) {
  let err: any = null;
  try {
    fn();
  } catch (e) {
    err = e;
  }
  expect(err, `expected FeaError(${code})`).not.toBeNull();
  expect(err.name).toBe("FeaError");
  expect(err.code).toBe(code);
  if (messagePart !== undefined) {
    expect(String(err.message)).toContain(messagePart);
  }
}

type AnyNode = any;
type AnyElem = any;
const DOF_NAMES = ["ux", "uy", "uz", "rx", "ry", "rz"];

function buildFromSpec(spec: any) {
  const m = new Model({ ndm: spec.ndm, ndf: spec.ndf });
  const nodes: AnyNode[] = spec.nodes.map((coords: number[], i: number) =>
    m.addNode(i + 1, ...coords),
  );
  for (const [tag, dofs] of spec.fix) {
    nodes[tag - 1].fix(...dofs.map((d: number) => DOF_NAMES[d]));
  }
  const section = new ElasticMembranePlateSection({ E: spec.E, nu: spec.nu, h: spec.h });
  const elems: AnyElem[] = spec.elements.map((el: number[]) =>
    m.addElement(new ShellMITC4({ nodes: el.map((t) => nodes[t - 1]), section })),
  );
  for (const d of spec.diaphragms) {
    m.rigidDiaphragm({
      direction: d.direction,
      master: nodes[d.master - 1],
      nodes: d.nodes.map((t: number) => nodes[t - 1]),
    });
  }
  const series = spec.series === "Linear" ? new LinearSeries() : new ConstantSeries({ factor: 1 });
  const pat = m.plainPattern(series);
  for (const row of spec.nodal_loads) {
    const [tag, fx, fy, fz, mx, my, mz] = row;
    pat.nodalLoad(nodes[tag - 1], { fx, fy, fz, mx, my, mz });
  }
  for (const ld of spec.ele_loads) {
    const elref = elems[ld.element - 1];
    if (ld.type === "bodyForce") {
      pat.eleLoad(elref, { type: "bodyForce", values: ld.values });
    } else {
      const opts: any = { type: "surfaceLoad", values: ld.values };
      if (ld.face !== undefined) opts.face = ld.face;
      else if (ld.edge !== undefined) opts.edge = ld.edge;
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
      expect(close(got, row[d]), `${name}: node ${i + 1} reaction[${d}] = ${got} vs ${row[d]}`).toBe(
        true,
      );
    }
  });
  spec.forces.forEach((row: number[], k: number) => {
    const got = elems[k].force();
    expect(got.length, `${name}: force len element ${k + 1}`).toBe(row.length);
    for (let j = 0; j < row.length; j++) {
      expect(close(got[j], row[j]), `${name}: el ${k + 1} force[${j}] = ${got[j]} vs ${row[j]}`).toBe(
        true,
      );
    }
  });
  // 壳 stress/strain：4 GP × 6 广义量
  for (const e of elems) {
    expect(e.stress().length).toBe(24);
    expect(e.strain().length).toBe(24);
  }
  return { m, nodes, elems };
}

function squareModel(ndm = 3, ndf = 6) {
  const m = new Model({ ndm, ndf });
  const nodes = [
    m.addNode(1, 0, 0, 0),
    m.addNode(2, 1, 0, 0),
    m.addNode(3, 1, 1, 0),
    m.addNode(4, 0, 1, 0),
  ];
  return { m, nodes };
}

describe("L4 · 壳（M4-03）：golden 全字段对拍", () => {
  it("example7_1（Example 7.1 3D 壳 · block2D 8×2 · 5 步）", () => {
    const { nodes } = checkCase("example7_1");
    // 5 步累积：节点 14 fy ≈ −0.0161535067，节点 5 ux ≈ −0.0001162605 / rz ≈ −0.0001596382
    const u14 = nodes[13].disp();
    expect(Math.abs(u14[1] + 0.016153506708064674)).toBeLessThan(1e-9);
    const u5 = nodes[4].disp();
    expect(Math.abs(u5[0] + 0.0001162605)).toBeLessThan(1e-8);
    expect(Math.abs(u5[5] + 0.0001596382)).toBeLessThan(1e-8);
  });
  it("shell_plate_bending", () => {
    checkCase("shell_plate_bending");
  });
  it("shell_membrane_patch（线性场精确 + 膜应力）", () => {
    const { m, elems } = checkCase("shell_membrane_patch");
    const spec = golden.values.shell_membrane_patch;
    const sigma0 = 5;
    const exx = sigma0 / spec.E;
    for (const e of elems) {
      const st = e.stress();
      const sr = e.strain();
      for (let gp = 0; gp < 4; gp++) {
        expect(Math.abs(st[gp * 6] - sigma0 * spec.h)).toBeLessThan(1e-9);
        for (const j of [1, 2, 3, 4, 5]) {
          expect(Math.abs(st[gp * 6 + j])).toBeLessThan(1e-9);
        }
        expect(Math.abs(sr[gp * 6] - exx)).toBeLessThan(1e-12);
      }
    }
    const r = m.reactions();
    let sx = 0;
    for (let i = 0; i < spec.nodes.length; i++) sx += r[i * 6];
    expect(Math.abs(sx + sigma0 * spec.h)).toBeLessThan(1e-9);
  });
  it("shell_inclined_or_vertical（竖直 3D 壳墙）", () => {
    checkCase("shell_inclined_or_vertical");
  });
  it("shell_surface_or_body_load（整面面力 + 体荷载）", () => {
    const { m, elems } = checkCase("shell_surface_or_body_load");
    const fa = elems[0].force();
    expect(fa.length).toBe(24);
    // 反力总和 = −等效总荷载 (−1, 0, +0.2)（面力 x=1 + 体荷载 z=−1·h·A）
    const r = m.reactions();
    const sum = [0, 0, 0, 0, 0, 0];
    for (let i = 0; i < 4; i++) for (let d = 0; d < 6; d++) sum[d] += r[i * 6 + d];
    expect(Math.abs(sum[0] + 1)).toBeLessThan(1e-9);
    expect(Math.abs(sum[2] - 0.2)).toBeLessThan(1e-9);
  });
  it("shell_wall_diaphragm（ShellMITC4 + rigidDiaphragm）", () => {
    const { nodes } = checkCase("shell_wall_diaphragm");
    const master = nodes[7].disp();
    for (const s of [6, 8]) {
      const us = nodes[s].disp();
      const x = golden.values.shell_wall_diaphragm.nodes[s][0];
      const xm = golden.values.shell_wall_diaphragm.nodes[7][0];
      expect(Math.abs(us[0] - master[0])).toBeLessThan(1e-10);
      expect(Math.abs(us[2] - (master[2] - (x - xm) * master[4]))).toBeLessThan(1e-10);
      expect(Math.abs(us[4] - master[4])).toBeLessThan(1e-10);
    }
  });
  it("shell_distorted", () => {
    checkCase("shell_distorted");
  });
  it("shell_warped", () => {
    checkCase("shell_warped");
  });
  it("golden 元数据完整（8 case 均含 nodes/elements/fix/u/reactions/forces）", () => {
    const names = Object.keys(golden.values);
    expect(names.length).toBe(8);
    expect(golden.tolerance).toEqual({ rtol: 1e-9, atol: 1e-12 });
    for (const name of names) {
      const c = golden.values[name];
      expect(Array.isArray(c.nodes)).toBe(true);
      expect(Array.isArray(c.elements)).toBe(true);
      expect(Array.isArray(c.u)).toBe(true);
      expect(Array.isArray(c.reactions)).toBe(true);
      expect(Array.isArray(c.forces)).toBe(true);
      expect(c.forces[0].length).toBe(24);
    }
  });
});

describe("L4 · 壳截面与规格对象契约", () => {
  it("ElasticMembranePlateSection getters / kind / 校验", () => {
    const s = new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
    expect(s.kind).toBe("ElasticMembranePlateSection");
    expect(s.E).toBe(3000);
    expect(s.nu).toBe(0.25);
    expect(s.h).toBe(1.175);
    expectFeaError(() => new ElasticMembranePlateSection({ E: 0, nu: 0.3, h: 0.1 }), "badArgs");
    expectFeaError(() => new ElasticMembranePlateSection({ E: -1, nu: 0.3, h: 0.1 }), "badArgs");
    expectFeaError(() => new ElasticMembranePlateSection({ E: 1000, nu: 0.5, h: 0.1 }), "badArgs");
    expectFeaError(() => new ElasticMembranePlateSection({ E: 1000, nu: -1, h: 0.1 }), "badArgs");
    expectFeaError(() => new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0 }), "badArgs");
    expectFeaError(
      () => new ElasticMembranePlateSection({ E: Number.NaN, nu: 0.3, h: 0.1 }),
      "nonFinite",
    );
    expectFeaError(
      () => new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: Number.POSITIVE_INFINITY }),
      "nonFinite",
    );
    expectFeaError(
      () => new ElasticMembranePlateSection({ E: 1000, nu: 0.3 } as any),
      "badArgs",
    );
    expectFeaError(
      () => new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.1, rho: 1 } as any),
      "badArgs",
    );
    expectFeaError(
      () => new ElasticMembranePlateSection({ E: "1000", nu: 0.3, h: 0.1 } as any),
      "badArgs",
    );
  });

  it("ShellMITC4 规格：真实句柄校验 / nodes 长度 / 白名单 / 重复与几何错误", () => {
    const { m, nodes } = squareModel();
    const sec = new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.1 });
    expect(new ShellMITC4({ nodes, section: sec }).kind).toBe("ShellMITC4");
    // 手写鸭子截面 / 错误 wasm 类 → badArgs
    expectFeaError(
      () => new ShellMITC4({ nodes, section: { E: 1000, nu: 0.3, h: 0.1 } as any }),
      "badArgs",
    );
    expectFeaError(
      () => new ShellMITC4({ nodes, section: new ElasticIsotropic({ E: 1000, nu: 0.3 }) as any }),
      "badArgs",
    );
    // nodes 长度 3 / 5、非数组、非真实 Node
    expectFeaError(
      () => new ShellMITC4({ nodes: nodes.slice(0, 3) as any, section: sec }),
      "badArgs",
    );
    expectFeaError(
      () => new ShellMITC4({ nodes: [...nodes, nodes[0]] as any, section: sec }),
      "badArgs",
    );
    expectFeaError(
      () => new ShellMITC4({ nodes: [1, 2, 3, 4] as any, section: sec }),
      "badArgs",
    );
    expectFeaError(
      () => new ShellMITC4({ nodes: [nodes[0], nodes[1], nodes[2], {}] as any, section: sec }),
      "badArgs",
    );
    expectFeaError(() => new ShellMITC4({ nodes, section: sec, foo: 1 } as any), "badArgs");
    expectFeaError(() => new ShellMITC4({ nodes } as any), "badArgs");
    // Model.addShellMITC4 与 addElement 同义
    const e1 = m.addShellMITC4(new ShellMITC4({ nodes, section: sec }));
    expect(e1.tag).toBe(1);
    // 重复节点 → badArgs；凹几何 → badArgs
    expectFeaError(
      () =>
        m.addElement(new ShellMITC4({ nodes: [nodes[0], nodes[0], nodes[2], nodes[3]], section: sec })),
      "badArgs",
    );
    const mc = new Model({ ndm: 3, ndf: 6 });
    const cn = [
      mc.addNode(1, 0, 0, 0),
      mc.addNode(2, 2, 0, 0),
      mc.addNode(3, 1.5, 0.1, 0),
      mc.addNode(4, 0, 1, 0),
    ];
    expectFeaError(
      () => mc.addElement(new ShellMITC4({ nodes: cn, section: sec })),
      "badArgs",
    );
    // 维度不符（ndm/ndf）
    const m2 = new Model({ ndm: 2, ndf: 2 });
    const q = [m2.addNode(1, 0, 0), m2.addNode(2, 1, 0), m2.addNode(3, 1, 1), m2.addNode(4, 0, 1)];
    expectFeaError(
      () => m2.addElement(new ShellMITC4({ nodes: q, section: sec })),
      "badArgs",
    );
    const m3 = new Model({ ndm: 3, ndf: 3 });
    const b = [
      m3.addNode(1, 0, 0, 0),
      m3.addNode(2, 1, 0, 0),
      m3.addNode(3, 1, 1, 0),
      m3.addNode(4, 0, 1, 0),
    ];
    expectFeaError(
      () => m3.addElement(new ShellMITC4({ nodes: b, section: sec })),
      "badArgs",
    );
  });

  it("eleLoad：面力对 ShellMITC4 可省略 edge/face（默认整面 1），拒绝 edge+face 与非法面号", () => {
    const make = () => {
      const { m, nodes } = squareModel();
      const sec = new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.2 });
      const el = m.addElement(new ShellMITC4({ nodes, section: sec }));
      for (const t of [1, 4]) nodes[t - 1].fix("ux", "uy", "uz", "rx", "ry", "rz");
      const pat = m.plainPattern(new ConstantSeries({ factor: 1 }));
      return { m, nodes, el, pat };
    };
    // 省略 edge/face 与显式 face:1 等价
    const A = make();
    A.pat.eleLoad(A.el, { type: "surfaceLoad", values: [1, 0, 0] });
    const a = A.m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(a.run(1).ok).toBe(true);
    const B = make();
    B.pat.eleLoad(B.el, { type: "surfaceLoad", face: 1, values: [1, 0, 0] });
    const b = B.m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(b.run(1).ok).toBe(true);
    for (let i = 0; i < 4; i++) {
      const ua = A.nodes[i].disp();
      const ub = B.nodes[i].disp();
      for (let d = 0; d < 6; d++) expect(Math.abs(ua[d] - ub[d])).toBeLessThan(1e-12);
    }
    // 错误码
    const C = make();
    expectFeaError(
      () => C.pat.eleLoad(C.el, { type: "surfaceLoad", face: 1, edge: 1, values: [1, 0, 0] } as any),
      "badArgs",
    );
    expectFeaError(
      () => C.pat.eleLoad(C.el, { type: "surfaceLoad", face: 2, values: [1, 0, 0] } as any),
      "badArgs",
    );
    expectFeaError(
      () => C.pat.eleLoad(C.el, { type: "surfaceLoad", edge: 0, values: [1, 0, 0] } as any),
      "badArgs",
    );
    expectFeaError(
      () => C.pat.eleLoad(C.el, { type: "surfaceLoad", values: [1, 0] } as any),
      "badArgs",
    );
    expectFeaError(
      () => C.pat.eleLoad(C.el, { type: "bodyForce", values: [0, Number.NaN, 0] } as any),
      "nonFinite",
    );
    expectFeaError(
      () => C.pat.eleLoad(C.el, { type: "bogus", values: [1, 0, 0] } as any),
      "badArgs",
    );
  });

  it("rigidDiaphragm 参数校验 / 字符方向 / fixed slave 错误 / transient 与 DisplacementControl 未实现", () => {
    const build = (dir: any) => {
      const m = new Model({ ndm: 3, ndf: 6 });
      const coords = [
        [0, 0, 0],
        [1, 0, 0],
        [1, 1, 0],
        [0, 1, 0],
      ];
      const nodes = coords.map(([x, y, z], i) => m.addNode(i + 1, x, y, z));
      const sec = new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.1 });
      const el = m.addElement(new ShellMITC4({ nodes, section: sec }));
      nodes[0].fix("ux", "uy", "uz", "rx", "ry", "rz");
      nodes[3].fix("ux", "uy", "uz", "rx", "ry", "rz");
      if (dir !== undefined) {
        m.rigidDiaphragm({ direction: dir, master: nodes[1], nodes: [nodes[2]] });
      }
      const pat = m.plainPattern(new ConstantSeries({ factor: 1 }));
      pat.nodalLoad(nodes[2], { fx: 0.5 });
      return { m, nodes, el, pat };
    };
    const A = build(3);
    const a = A.m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(a.run(1).ok).toBe(true);
    const B = build("z");
    const b = B.m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(b.run(1).ok).toBe(true);
    for (let i = 0; i < 4; i++) {
      const ua = A.nodes[i].disp();
      const ub = B.nodes[i].disp();
      for (let d = 0; d < 6; d++) expect(Math.abs(ua[d] - ub[d])).toBeLessThan(1e-12);
    }
    // 参数校验（在独立模型上）
    const base = () => {
      const m = new Model({ ndm: 3, ndf: 6 });
      const nodes = [
        m.addNode(1, 0, 0, 0),
        m.addNode(2, 1, 0, 0),
        m.addNode(3, 2, 0, 0.2),
      ];
      return { m, nodes };
    };
    {
      const { m, nodes } = base();
      expectFeaError(() => m.rigidDiaphragm({ direction: 0, master: nodes[0], nodes: [nodes[1]] }), "badArgs");
      expectFeaError(() => m.rigidDiaphragm({ direction: 4, master: nodes[0], nodes: [nodes[1]] }), "badArgs");
      expectFeaError(() => m.rigidDiaphragm({ direction: "w", master: nodes[0], nodes: [nodes[1]] }), "badArgs");
      expectFeaError(
        () => m.rigidDiaphragm({ direction: Number.NaN as any, master: nodes[0], nodes: [nodes[1]] }),
        "nonFinite",
      );
      expectFeaError(() => m.rigidDiaphragm({ direction: 3, master: nodes[0], nodes: [] }), "badArgs");
      expectFeaError(() => m.rigidDiaphragm({ direction: 3, master: nodes[0] } as any), "badArgs");
      expectFeaError(() => m.rigidDiaphragm({ direction: 3, nodes: [nodes[1]] } as any), "badArgs");
      expectFeaError(() => m.rigidDiaphragm({ direction: 3, master: 1 as any, nodes: [nodes[1]] }), "badArgs");
      expectFeaError(() => m.rigidDiaphragm({ direction: 3, master: nodes[0], nodes: [1 as any] }), "badArgs");
      expectFeaError(
        () => m.rigidDiaphragm({ direction: 3, master: nodes[0], nodes: [nodes[1], nodes[1]] }),
        "badArgs",
      );
      expectFeaError(
        () => m.rigidDiaphragm({ direction: 3, master: nodes[0], nodes: [nodes[0], nodes[1]] }),
        "badArgs",
      );
      expectFeaError(
        () => m.rigidDiaphragm({ direction: 3, master: nodes[0], nodes: [nodes[1], nodes[2]] }),
        "badArgs",
        "plane",
      );
      // 重复从节点（跨隔板）
      m.rigidDiaphragm({ direction: 3, master: nodes[0], nodes: [nodes[1]] });
      expectFeaError(() => m.rigidDiaphragm({ direction: 3, master: nodes[2], nodes: [nodes[1]] }), "badArgs");
    }
    // 从节点受约束 dof 被固定 → 求解时 badArgs
    {
      const m = new Model({ ndm: 3, ndf: 6 });
      const ns = [
        m.addNode(1, 0, 0, 0),
        m.addNode(2, 1, 0, 0),
        m.addNode(3, 1, 1, 0),
        m.addNode(4, 0, 1, 0),
      ];
      const sec = new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.1 });
      const el = m.addElement(new ShellMITC4({ nodes: ns, section: sec }));
      ns[0].fix("ux", "uy", "uz", "rx", "ry", "rz");
      ns[1].fix("ux"); // slave 被 dir=3 约束的 dof 已固定
      m.rigidDiaphragm({ direction: 3, master: ns[0], nodes: [ns[1]] });
      const pat = m.plainPattern();
      pat.eleLoad(el, { type: "surfaceLoad", values: [0, 0, 1] });
      const a = m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
      expectFeaError(() => a.run(1), "badArgs");
    }
    // transient 遇隔板 → unimplemented
    {
      const { m, nodes } = base();
      m.rigidDiaphragm({ direction: 3, master: nodes[0], nodes: [nodes[1]] });
      const a = m.analysis("transient", { dt: 0.1, integrator: new Newmark(), algorithm: new Linear() });
      expectFeaError(() => a.run(1), "unimplemented");
    }
    // DisplacementControl 遇隔板 → unimplemented
    {
      const W = build(3);
      const a = W.m.analysis("static", {
        solver: "bandGeneral",
        algorithm: new Linear(),
        integrator: new DisplacementControl({ node: W.nodes[2], dof: "ux", step: 0.1 }),
      });
      expectFeaError(() => a.run(1), "unimplemented");
    }
  });

  it("单壳 systemMatrix 与求逆关系：reactions = K u − P（JS 侧）", () => {
    const { m, nodes } = squareModel();
    const sec = new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.1 });
    const el = m.addElement(new ShellMITC4({ nodes, section: sec }));
    nodes[0].fix("ux", "uy", "uz", "rx", "ry", "rz");
    const pat = m.plainPattern(new ConstantSeries({ factor: 1 }));
    pat.nodalLoad(nodes[2], { fx: 0.2, fy: -0.1, fz: 0.3, mx: 0.01, my: -0.02, mz: 0.03 });
    const sm: any = m.systemMatrix();
    expect(sm.n).toBe(24);
    const K = Array.from({ length: 24 }, () => new Array(24).fill(0));
    for (let k = 0; k < sm.values.length; k++) K[sm.rowIndices[k]][sm.colIndices[k]] += sm.values[k];
    const a = m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(a.run(1).ok).toBe(true);
    const u: number[] = [];
    for (const n of nodes) u.push(...n.disp());
    const f = el.force();
    const p = new Array(24).fill(0);
    p[12] = 0.2;
    p[13] = -0.1;
    p[14] = 0.3;
    p[15] = 0.01;
    p[16] = -0.02;
    p[17] = 0.03;
    const r = m.reactions();
    for (let i = 0; i < 24; i++) {
      let ku = 0;
      for (let j = 0; j < 24; j++) ku += K[i][j] * u[j];
      expect(Math.abs(ku - f[i])).toBeLessThan(1e-8);
      expect(Math.abs(r[i] - (f[i] - p[i]))).toBeLessThan(1e-8);
    }
  });

  it("shell/truss eleLoad 错误与未实现路径", () => {
    const { m, nodes } = squareModel();
    const sec = new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.1 });
    const el = m.addElement(new ShellMITC4({ nodes, section: sec }));
    const tr = m.addElement(
      new Truss({
        i: nodes[0],
        j: nodes[1],
        A: 1,
        material: new Elastic({ E: 1000 }),
      }) as any,
    );
    const pat = m.plainPattern();
    expectFeaError(() => pat.eleLoad(tr, { type: "bodyForce", values: [1, 0, 0] } as any), "unimplemented");
    expectFeaError(() => pat.eleLoad(el, { type: "surfaceLoad", values: [1, 0, Number.NaN] } as any), "nonFinite");
  });
});
