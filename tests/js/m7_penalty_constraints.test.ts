// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-15 · Penalty 罚函数约束法（JS 类 API：equalDOF / rigidLink 可选第 4 参数 opts = { method?, alpha? }）。
// 覆盖：equalDOF no-α 缺省 1e8 / α 扫描 1/α；主固定 / 链 / 2D / 3D；rigidLink bar / beam 2D / 3D 杠杆项；
// 静力全路径（LoadControl 全算法 / MinUnbal / DC / ArcLength）与失败回滚；校验与混用矩阵；d.ts；
// 不支持路径（transient 5 积分器 / eigen / modalDamping / responseSpectrum）；快照往返 / 续算 / 旧快照 / 畸形；
// recorder / envelope / reactions / systemMatrix。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Elastic,
  Truss,
  ElasticBeamColumn2D,
  ElasticBeamColumn3D,
  Linear2D,
  Linear3D,
  Linear,
  NewtonRaphson,
  ModifiedNewton,
  NewtonLineSearch,
  Broyden,
  BFGS,
  KrylovNewton,
  LoadControl,
  DisplacementControl,
  ArcLength,
  MinUnbalDispNorm,
  Newmark,
  HHT,
  TRBDF2,
  GeneralizedAlpha,
  ExplicitDifference,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));

function expectFeaError(fn: () => unknown, code: string, part?: string) {
  let err: any = null;
  try {
    fn();
  } catch (e) {
    err = e;
  }
  expect(err, `expected FeaError(${code})`).not.toBeNull();
  expect(err.name).toBe("FeaError");
  expect(err.code).toBe(code);
  if (part !== undefined) {
    expect(String(err.message)).toContain(part);
  }
  return err as Error;
}

function close(got: number, want: number, tol: number, what: string) {
  const d = Math.abs(got - want);
  const scale = Math.max(Math.abs(want), 1.0);
  expect(d, `${what}: got ${got}, want ${want} (|Δ| = ${d})`).toBeLessThanOrEqual(tol * scale);
}

function relClose(got: number, want: number, tol: number, what: string) {
  const rel = Math.abs(got - want) / Math.max(Math.abs(want), 1e-12);
  expect(rel, `${what}: got ${got}, want ${want} (rel = ${rel})`).toBeLessThanOrEqual(tol);
}

const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 30 });
const newtonLoose = () => new NewtonRaphson({ tol: 1e-7, maxIter: 100 });
const modifiedLoose = () => new ModifiedNewton({ tol: 1e-7, maxIter: 200 });
const pen = (alpha = 1e8) => ({ method: "penalty" as const, alpha });

/** 1D 杆链（L=4, A=1, E=100 → k=25）：节点 1 固定，单元 k–k+1。 */
function chainOf(n: number) {
  const m = new Model({ ndm: 1, ndf: 1 });
  const nodes = [];
  for (let k = 1; k <= n; k++) nodes.push(m.addNode(k, (k - 1) * 4));
  nodes[0].fix("ux");
  const mat = new Elastic({ E: 100 });
  const elems = [];
  for (let k = 1; k < n; k++) {
    elems.push(m.addElement(new Truss({ i: nodes[k - 1], j: nodes[k], A: 1, material: mat })));
  }
  return { m, nodes, elems };
}

function tieChain1d(alpha?: number) {
  const c = chainOf(3);
  if (alpha === undefined) c.m.equalDOF(c.nodes[1], c.nodes[2], [1]);
  else c.m.equalDOF(c.nodes[1], c.nodes[2], [1], pen(alpha));
  c.m.plainPattern().nodalLoad(c.nodes[2], { fx: 30 });
  return c;
}

/** 2D 两层竖柱 1(0,0)–2(0,4)–3(0,8)：EA = EI = 10；节点 1 全固。 */
const H2 = 4;
function column2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, H2);
  const n3 = m.addNode(3, 0, 2 * H2);
  n1.fix("ux", "uy", "rz");
  const beam = (i: any, j: any) =>
    m.addElement(new ElasticBeamColumn2D({ i, j, A: 1, E: 10, I: 1, transform: new Linear2D() }));
  beam(n1, n2);
  beam(n2, n3);
  return { m, nodes: [n1, n2, n3] };
}

function cantilever2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, H2);
  n1.fix("ux", "uy", "rz");
  m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 10, I: 1, transform: new Linear2D() }));
  return { m, n1, n2 };
}

function twin2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, H2);
  const n3 = m.addNode(3, 1, 0);
  const n4 = m.addNode(4, 1, H2);
  n1.fix("ux", "uy", "rz");
  n3.fix("ux", "uy", "rz");
  const beam = (i: any, j: any) =>
    m.addElement(new ElasticBeamColumn2D({ i, j, A: 1, E: 10, I: 1, transform: new Linear2D() }));
  beam(n1, n2);
  beam(n3, n4);
  return { m, nodes: [n1, n2, n3, n4] };
}

/** 3D 柱 1(0,0,0) 固支 – 2(0,0,4)：A=1, E=10, G=5, J=1, Iy=Iz=1, vecxz=[0,1,0]。 */
function column3d() {
  const m = new Model({ ndm: 3, ndf: 6 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, 0, 0, H2);
  n1.fix("ux", "uy", "uz", "rx", "ry", "rz");
  m.addElement(
    new ElasticBeamColumn3D({
      i: n1,
      j: n2,
      A: 1,
      E: 10,
      G: 5,
      J: 1,
      Iy: 1,
      Iz: 1,
      transform: new Linear3D({ vecxz: [0, 1, 0] }),
    }),
  );
  return { m, n1, n2 };
}

function twin3d() {
  const m = new Model({ ndm: 3, ndf: 6 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, 0, 0, H2);
  const n3 = m.addNode(3, 2, 0, 0);
  const n4 = m.addNode(4, 2, 0, H2);
  n1.fix("ux", "uy", "uz", "rx", "ry", "rz");
  n3.fix("ux", "uy", "uz", "rx", "ry", "rz");
  const mk = (i: any, j: any) =>
    m.addElement(
      new ElasticBeamColumn3D({
        i,
        j,
        A: 1,
        E: 10,
        G: 5,
        J: 1,
        Iy: 1,
        Iz: 1,
        transform: new Linear3D({ vecxz: [0, 1, 0] }),
      }),
    );
  mk(n1, n2);
  mk(n3, n4);
  return { m, nodes: [n1, n2, n3, n4] };
}

describe("M7-15 · equalDOF penalty", () => {
  it("1D：α=1e8 与 transformation 一致（位移/约束力/反力/平衡）；α 扫描误差 ~1/α", () => {
    const tr = tieChain1d();
    tr.m.analysis("static", {}).run(1);
    const u2t = tr.nodes[1].disp()[0];
    const u3t = tr.nodes[2].disp()[0];
    close(u2t, 1.2, 1e-12, "transform u2");
    close(u3t, 1.2, 1e-12, "transform u3");
    const rt = Array.from(tr.m.reactions());
    close(rt[2], -30, 1e-12, "transform slave reaction");

    const errs: number[] = [];
    for (const alpha of [1e4, 1e6, 1e8]) {
      const c = tieChain1d(alpha);
      c.m.analysis("static", {}).run(1);
      const u2 = c.nodes[1].disp()[0];
      const u3 = c.nodes[2].disp()[0];
      const g = u3 - u2;
      const e = Math.abs(u3 - u3t);
      const rel = e / u3t;
      const fc = alpha * g;
      const r = Array.from(c.m.reactions());
      if (alpha === 1e8) {
        close(u2, 1.2, 1e-8, "penalty u2 ≈ 1.2");
        expect(rel).toBeLessThanOrEqual(1e-6);
        relClose(fc, -rt[2], 1e-6, "alpha*g vs -R_tr_slave");
        close(r[0] + r[1] + r[2], -30, 1e-6, "ΣR = −ΣP");
        expect(Math.abs(r[1])).toBeLessThanOrEqual(1e-6);
        expect(Math.abs(r[2])).toBeLessThanOrEqual(1e-6);
      }
      errs.push(e);
    }
    const r46 = errs[0] / errs[1];
    const r68 = errs[1] / errs[2];
    expect(r46).toBeGreaterThan(99);
    expect(r46).toBeLessThan(101);
    expect(r68).toBeGreaterThan(99);
    expect(r68).toBeLessThan(101);
  });

  it("opts 缺省 / null / {} / {method:'transformation'} 与旧 API 逐字节一致；penalty 缺省 alpha = 1e8", () => {
    const runIt = (opts?: any, callStyle: "omitted" | "explicit" = "explicit") => {
      const c = chainOf(3);
      if (callStyle === "omitted") c.m.equalDOF(c.nodes[1], c.nodes[2], [1]);
      else c.m.equalDOF(c.nodes[1], c.nodes[2], [1], opts);
      c.m.plainPattern().nodalLoad(c.nodes[2], { fx: 30 });
      c.m.analysis("static", {}).run(1);
      return c.m.toJSON();
    };
    const base = runIt(undefined, "omitted");
    expect(base).not.toContain('"method"');
    expect(JSON.parse(base).equalDofs).toEqual([{ master: 2, slave: 3, dofs: [0] }]);
    expect(runIt(undefined)).toBe(base);
    expect(runIt(null)).toBe(base);
    expect(runIt({})).toBe(base);
    expect(runIt({ method: "transformation" })).toBe(base);
    expect(runIt({ method: null })).toBe(base);
    const pDefault = runIt({ method: "penalty" });
    expect(pDefault).toBe(runIt({ method: "penalty", alpha: 1e8 }));
    expect(pDefault).toBe(runIt({ method: "penalty", alpha: null }));
    expect(pDefault).toBe(runIt({ method: "penalty", alpha: undefined }));
    expect(pDefault).toBe(runIt(pen(1e8)));
    const parsed = JSON.parse(pDefault);
    expect(parsed.equalDofs).toEqual([
      { master: 2, slave: 3, dofs: [0], method: "penalty", alpha: 1e8 },
    ]);
    // 自定义 alpha 写出精确值
    const pCustom = JSON.parse(runIt({ method: "penalty", alpha: 12345 }));
    expect(pCustom.equalDofs[0].alpha).toBe(12345);
  });

  it("主节点固定 → 从 dof 趋近 0，reactions 含罚力；链各自独立惩罚", () => {
    // 主固定：equalDOF(1 ← 2) penalty α=1e8
    const c = chainOf(3);
    c.m.equalDOF(c.nodes[0], c.nodes[1], [1], pen(1e8));
    c.m.plainPattern().nodalLoad(c.nodes[2], { fx: 30 });
    c.m.analysis("static", {}).run(1);
    const u2 = c.nodes[1].disp()[0];
    const u3 = c.nodes[2].disp()[0];
    const r = Array.from(c.m.reactions());
    expect(Math.abs(u2)).toBeLessThanOrEqual(1e-6);
    relClose(u3, 1.2, 1e-6, "u3");
    relClose(1e8 * u2, 30, 1e-6, "alpha*g = +30");
    close(r[0], -30, 1e-6, "R1 includes penalty force");
    expect(Math.abs(r[1])).toBeLessThanOrEqual(1e-6);
    expect(Math.abs(r[2])).toBeLessThanOrEqual(1e-6);
    close(r[0] + r[1] + r[2], -30, 1e-6, "ΣR");

    // 链：2←3、3←4 penalty vs transform
    const mk = (alpha?: number) => {
      const ch = chainOf(4);
      if (alpha === undefined) {
        ch.m.equalDOF(ch.nodes[1], ch.nodes[2], [1]);
        ch.m.equalDOF(ch.nodes[2], ch.nodes[3], [1]);
      } else {
        ch.m.equalDOF(ch.nodes[1], ch.nodes[2], [1], pen(alpha));
        ch.m.equalDOF(ch.nodes[2], ch.nodes[3], [1], pen(alpha));
      }
      ch.m.plainPattern().nodalLoad(ch.nodes[3], { fx: 30 });
      ch.m.analysis("static", {}).run(1);
      return ch;
    };
    const ctr = mk();
    const cp = mk(1e8);
    for (let tag = 2; tag <= 4; tag++) {
      relClose(cp.nodes[tag - 1].disp()[0], ctr.nodes[tag - 1].disp()[0], 1e-6, `chain u${tag}`);
    }
    const g1 = cp.nodes[2].disp()[0] - cp.nodes[1].disp()[0];
    const g2 = cp.nodes[3].disp()[0] - cp.nodes[2].disp()[0];
    expect(Math.abs(g1)).toBeLessThanOrEqual(1e-6);
    expect(Math.abs(g2)).toBeLessThanOrEqual(1e-6);
    close(Array.from(cp.m.reactions()).reduce((a, b) => a + b, 0), -30, 1e-6, "chain ΣR");
  });

  it("2D 柱全部 dof 与 3D 双柱轴向：与 transformation 一致；固定端反力/总力平衡", () => {
    const run2d = (alpha?: number) => {
      const { m, nodes } = column2d();
      if (alpha === undefined) m.equalDOF(nodes[1], nodes[2], [1, 2, 3]);
      else m.equalDOF(nodes[1], nodes[2], [1, 2, 3], pen(alpha));
      m.plainPattern().nodalLoad(nodes[2], { fx: 5, fy: -2, mz: 3 });
      m.analysis("static", {}).run(1);
      return { m, nodes };
    };
    const t2 = run2d();
    const p2 = run2d(1e8);
    for (let i = 0; i < 3; i++) {
      for (let k = 0; k < 3; k++) {
        relClose(p2.nodes[i].disp()[k], t2.nodes[i].disp()[k], 1e-6, `2D n${i + 1} d${k}`);
      }
    }
    const r2 = Array.from(p2.m.reactions());
    const rt2 = Array.from(t2.m.reactions());
    for (let k = 0; k < 3; k++) close(r2[k], rt2[k], 1e-5, `2D fixed reaction[${k}]`);
    for (let k = 3; k < 9; k++) expect(Math.abs(r2[k])).toBeLessThanOrEqual(1e-6);
    let sfx = 0;
    let sfy = 0;
    for (let i = 0; i < 3; i++) {
      sfx += r2[i * 3];
      sfy += r2[i * 3 + 1];
    }
    close(sfx, -5, 1e-5, "2D ΣFx");
    close(sfy, 2, 1e-5, "2D ΣFy");
    const d2 = p2.nodes[1].disp();
    const d3 = p2.nodes[2].disp();
    for (let k = 0; k < 3; k++) expect(Math.abs(d3[k] - d2[k])).toBeLessThanOrEqual(1e-6);

    // 3D 双柱：equalDOF(2←4, uz)（JS 1-based dof 3）
    const run3d = (alpha?: number) => {
      const { m, nodes } = twin3d();
      if (alpha === undefined) m.equalDOF(nodes[1], nodes[3], [3]);
      else m.equalDOF(nodes[1], nodes[3], [3], pen(alpha));
      m.plainPattern().nodalLoad(nodes[3], { fx: 1, fy: 0.5, fz: 10, mx: 0.2, my: -0.1, mz: 0.3 });
      m.analysis("static", {}).run(1);
      return { m, nodes };
    };
    const t3 = run3d();
    const p3 = run3d(1e8);
    for (let i = 0; i < 4; i++) {
      for (let k = 0; k < 6; k++) {
        relClose(p3.nodes[i].disp()[k], t3.nodes[i].disp()[k], 1e-6, `3D n${i + 1} d${k}`);
      }
    }
    const r3 = Array.from(p3.m.reactions());
    const rt3 = Array.from(t3.m.reactions());
    for (const base of [0, 12]) {
      for (let k = 0; k < 6; k++) close(r3[base + k], rt3[base + k], 1e-5, `3D fixed reaction[${base + k}]`);
    }
    for (let k = 6; k < 12; k++) expect(Math.abs(r3[k])).toBeLessThanOrEqual(1e-6);
    for (let k = 18; k < 24; k++) expect(Math.abs(r3[k])).toBeLessThanOrEqual(1e-6);
    const sum = [0, 0, 0];
    for (let i = 0; i < 4; i++) for (let k = 0; k < 3; k++) sum[k] += r3[i * 6 + k];
    close(sum[0], -1, 1e-5, "3D ΣFx");
    close(sum[1], -0.5, 1e-5, "3D ΣFy");
    close(sum[2], -10, 1e-5, "3D ΣFz");
    const g3 = p3.nodes[3].disp()[2] - p3.nodes[1].disp()[2];
    expect(Math.abs(g3)).toBeLessThanOrEqual(1e-6);
  });
});

describe("M7-15 · rigidLink penalty（bar / beam 2D / beam 3D）", () => {
  it("bar 2D：与 transformation 一致、转动自由、罚力/反力平衡", () => {
    const mk = (alpha?: number) => {
      const { m, nodes } = twin2d();
      if (alpha === undefined) m.rigidLink("bar", nodes[1], nodes[3]);
      else m.rigidLink("bar", nodes[1], nodes[3], pen(alpha));
      m.plainPattern().nodalLoad(nodes[3], { fx: 5, fy: -2, mz: 1.5 });
      m.analysis("static", {}).run(1);
      return { m, nodes };
    };
    const t = mk();
    const p = mk(1e8);
    for (let i = 0; i < 4; i++) {
      for (let k = 0; k < 3; k++) {
        relClose(p.nodes[i].disp()[k], t.nodes[i].disp()[k], 1e-6, `bar n${i + 1} d${k}`);
      }
    }
    const r = Array.from(p.m.reactions());
    const rt = Array.from(t.m.reactions());
    for (const base of [0, 6]) for (let k = 0; k < 3; k++) close(r[base + k], rt[base + k], 1e-5, `bar fixed[${base + k}]`);
    for (let k = 3; k < 6; k++) expect(Math.abs(r[k])).toBeLessThanOrEqual(1e-6);
    for (let k = 9; k < 12; k++) expect(Math.abs(r[k])).toBeLessThanOrEqual(1e-6);
    const d2 = Array.from(p.nodes[1].disp());
    const d4 = Array.from(p.nodes[3].disp());
    expect(Math.abs(d4[0] - d2[0])).toBeLessThanOrEqual(1e-6);
    expect(Math.abs(d4[1] - d2[1])).toBeLessThanOrEqual(1e-6);
    expect(Math.abs(d4[2] - d2[2])).toBeGreaterThan(1e-4); // 转动自由
    close(r[0] + r[3] + r[6] + r[9], -5, 1e-5, "ΣFx");
    close(r[1] + r[4] + r[7] + r[10], 2, 1e-5, "ΣFy");
  });

  it("beam 2D：杠杆项 ux_s = ux_m − Δy·rz_m 等；α·g_k = 从节点外载；反力对照", () => {
    const dx = 1;
    const dy = 0.5;
    const load = [5, -2, 1];
    const mk = (alpha?: number) => {
      const { m, n2 } = cantilever2d();
      const n3 = m.addNode(3, dx, H2 + dy);
      if (alpha === undefined) m.rigidLink("beam", n2, n3);
      else m.rigidLink("beam", n2, n3, pen(alpha));
      m.plainPattern().nodalLoad(n3, { fx: load[0], fy: load[1], mz: load[2] });
      m.analysis("static", {}).run(1);
      return { m, n2, n3 };
    };
    const t = mk();
    const p = mk(1e8);
    for (const tag of [1, 2, 3]) {
      const a = Array.from(p.m.node(tag).disp());
      const b = Array.from(t.m.node(tag).disp());
      for (let k = 0; k < 3; k++) relClose(a[k], b[k], 1e-6, `beam2d n${tag} d${k}`);
    }
    const d2 = Array.from(p.n2.disp());
    const d3 = Array.from(p.n3.disp());
    const g = [d3[0] - d2[0] + dy * d2[2], d3[1] - d2[1] - dx * d2[2], d3[2] - d2[2]];
    for (let k = 0; k < 3; k++) {
      expect(Math.abs(g[k])).toBeLessThanOrEqual(1e-6);
      relClose(1e8 * g[k], load[k], 1e-6, `alpha*g[${k}] vs P_slave`);
    }
    expect(Math.abs(d3[1] - d2[1])).toBeGreaterThan(1e-3); // 杠杆项可见
    const r = Array.from(p.m.reactions());
    const rt = Array.from(t.m.reactions());
    for (let k = 0; k < 3; k++) close(r[k], rt[k], 1e-5, `beam2d fixed[${k}]`);
    for (let k = 3; k < 9; k++) expect(Math.abs(r[k])).toBeLessThanOrEqual(1e-6);
    close(r[0] + r[3] + r[6], -load[0], 1e-5, "ΣFx");
    close(r[1] + r[4] + r[7], -load[1], 1e-5, "ΣFy");
    // 力矩平衡（beam 约束力系自平衡）
    const coords = [
      [0, 0],
      [0, H2],
      [dx, H2 + dy],
    ];
    let mz = 0;
    coords.forEach(([x, y], i) => {
      mz += r[i * 3 + 2] + x * r[i * 3 + 1] - y * r[i * 3];
    });
    const pm = load[2] + dx * load[1] - (H2 + dy) * load[0];
    close(mz, -pm, 1e-5, "ΣM(origin)");
  });

  it("beam 3D：6 dof 杠杆项 u_s = u_m + θ_m × Δ、θ_s = θ_m；约束力/反力/平衡", () => {
    const offset = [1, -0.5, 0.75];
    const load = [3, -5, 8, 1.5, -2.5, 4];
    const mk = (alpha?: number) => {
      const { m, n2 } = column3d();
      const n3 = m.addNode(3, offset[0], offset[1], H2 + offset[2]);
      if (alpha === undefined) m.rigidLink("beam", n2, n3);
      else m.rigidLink("beam", n2, n3, pen(alpha));
      m.plainPattern().nodalLoad(n3, {
        fx: load[0],
        fy: load[1],
        fz: load[2],
        mx: load[3],
        my: load[4],
        mz: load[5],
      });
      m.analysis("static", {}).run(1);
      return { m, n2, n3 };
    };
    const t = mk();
    const p = mk(1e8);
    for (const tag of [1, 2, 3]) {
      const a = Array.from(p.m.node(tag).disp());
      const b = Array.from(t.m.node(tag).disp());
      for (let k = 0; k < 6; k++) relClose(a[k], b[k], 1e-6, `beam3d n${tag} d${k}`);
    }
    const d2 = Array.from(p.n2.disp());
    const d3 = Array.from(p.n3.disp());
    const cross = [
      d2[4] * offset[2] - d2[5] * offset[1],
      d2[5] * offset[0] - d2[3] * offset[2],
      d2[3] * offset[1] - d2[4] * offset[0],
    ];
    for (let k = 0; k < 6; k++) {
      const g = k < 3 ? d3[k] - d2[k] - cross[k] : d3[k] - d2[k];
      expect(Math.abs(g)).toBeLessThanOrEqual(1e-6);
      relClose(1e8 * g, load[k], 1e-6, `beam3d alpha*g[${k}]`);
    }
    const lever = Math.max(...[0, 1, 2].map((k) => Math.abs(d3[k] - d2[k])));
    expect(lever).toBeGreaterThan(1e-3);
    const r = Array.from(p.m.reactions());
    const rt = Array.from(t.m.reactions());
    for (let k = 0; k < 6; k++) close(r[k], rt[k], 1e-5, `beam3d fixed[${k}]`);
    for (let k = 6; k < 18; k++) expect(Math.abs(r[k])).toBeLessThanOrEqual(1e-6);
    const sf = [0, 0, 0];
    for (let i = 0; i < 3; i++) for (let k = 0; k < 3; k++) sf[k] += r[i * 6 + k];
    close(sf[0], -load[0], 1e-5, "ΣFx");
    close(sf[1], -load[1], 1e-5, "ΣFy");
    close(sf[2], -load[2], 1e-5, "ΣFz");
  });
});

describe("M7-15 · 静力路径 / 回滚 / 校验 / 不支持路径", () => {
  it("LoadControl 7 算法 + MinUnbalDispNorm：penalty 与 transformation 对照", () => {
    const algs: Array<[string, any]> = [
      ["Linear", new Linear()],
      ["NewtonRaphson", newton()],
      ["ModifiedNewton", new ModifiedNewton({ tol: 1e-10, maxIter: 120 })],
      ["NewtonLineSearch", new NewtonLineSearch()],
      ["Broyden", new Broyden()],
      ["BFGS", new BFGS()],
      ["KrylovNewton", new KrylovNewton()],
    ];
    for (const [label, alg] of algs) {
      const mk = (alpha?: number) => {
        const c = tieChain1d(alpha);
        const st = c.m
          .analysis("static", { integrator: new LoadControl({ stepSize: 0.5 }), algorithm: alg })
          .run(2);
        expect(st.ok, `${label}: ok`).toBe(true);
        expect(st.steps).toBe(2);
        return c;
      };
      const t = mk();
      const p = mk(1e8);
      relClose(p.nodes[1].disp()[0], t.nodes[1].disp()[0], 1e-6, `${label} u2`);
      relClose(p.nodes[2].disp()[0], t.nodes[2].disp()[0], 1e-6, `${label} u3`);
      const r = Array.from(p.m.reactions());
      const rt = Array.from(t.m.reactions());
      close(r[0], rt[0], 1e-6, `${label} R1`);
      expect(Math.abs(r[1])).toBeLessThanOrEqual(1e-6);
      expect(Math.abs(r[2])).toBeLessThanOrEqual(1e-6);
      close(r[0] + r[1] + r[2], -30, 1e-6, `${label} ΣR`);
    }
    // MinUnbalDispNorm：验证自适应步长公式与该 t 下平衡（penalty 迭代次数受条件数影响，不逐位对照 transform）
    const c = tieChain1d(1e8);
    const res = c.m
      .analysis("static", {
        integrator: new MinUnbalDispNorm({ dlambda1: 0.5, Jd: 1, minLambda: 0.05, maxLambda: 1 }),
        algorithm: newton(),
      })
      .run(2);
    expect(res.ok).toBe(true);
    expect(res.steps).toBe(2);
    const k1 = Math.max(res.iterations[0], 1);
    const dl2 = Math.min(Math.max((0.5 * 1) / k1, 0.05), 1);
    const tWant = 0.5 + dl2;
    relClose(res.time, tWant, 1e-12, "MinUnbal adaptive time");
    const ptot = 30 * tWant;
    const u2 = c.nodes[1].disp()[0];
    const u3 = c.nodes[2].disp()[0];
    relClose(u2, ptot / 25, 1e-7, "MinUnbal u2");
    relClose(u3, ptot / 25 + ptot / (25 + 1e8), 1e-7, "MinUnbal u3");
    close(Array.from(c.m.reactions()).reduce((a, b) => a + b, 0), -ptot, 1e-6, "MinUnbal ΣR");
  });

  it("DisplacementControl / ArcLength penalty 支持（解析对照）；失败步回滚", () => {
    const k = 25;
    const p0 = 30;
    const alpha = 1e8;
    // DC：节点 2 控制 ux，每步 +0.2，2 步 → u2 = 0.4，t = k·u2/30，g = k·u2/(k+α)
    for (const [label, alg] of [
      ["NewtonRaphson", newtonLoose()],
      ["ModifiedNewton", modifiedLoose()],
      [
        "Broyden",
        new Broyden({ tol: 1e-7, maxIter: 100 }),
      ],
    ] as Array<[string, any]>) {
      const c = tieChain1d(alpha);
      const st = c.m
        .analysis("static", {
          integrator: new DisplacementControl({ node: c.nodes[1], dof: "ux", step: 0.2 }),
          algorithm: alg,
        })
        .run(2);
      expect(st.ok, `${label} DC ok`).toBe(true);
      relClose(c.nodes[1].disp()[0], 0.4, 1e-7, `${label} DC u2`);
      relClose(st.time, (k * 0.4) / p0, 1e-6, `${label} DC t`);
      const u3Want = 0.4 + (k * 0.4) / (k + alpha);
      relClose(c.nodes[2].disp()[0], u3Want, 1e-7, `${label} DC u3`);
      close(
        Array.from(c.m.reactions()).reduce((a, b) => a + b, 0),
        -st.time * p0,
        1e-6,
        `${label} DC ΣR`,
      );
    }
    // ArcLength：Δs=0.1 单步；单位 t=1 解 u2=1.2、u3=1.2+30/(25+α)
    const gUnit = p0 / (k + alpha);
    const u2u = p0 / k;
    const u3u = u2u + gUnit;
    const tWant = 0.1 / Math.hypot(u2u, u3u);
    for (const [label, alg] of [
      ["NewtonRaphson", newtonLoose()],
      ["ModifiedNewton", modifiedLoose()],
    ] as Array<[string, any]>) {
      const c = tieChain1d(alpha);
      const st = c.m
        .analysis("static", { integrator: new ArcLength({ step: 0.1 }), algorithm: alg })
        .run(1);
      expect(st.ok, `${label} ArcLength ok`).toBe(true);
      relClose(st.time, tWant, 1e-7, `${label} ArcLength t`);
      const u2 = c.nodes[1].disp()[0];
      const u3 = c.nodes[2].disp()[0];
      relClose(u2, tWant * u2u, 1e-7, `${label} ArcLength u2`);
      relClose(u3, tWant * u3u, 1e-7, `${label} ArcLength u3`);
      close(Math.hypot(u2, u3), 0.1, 1e-8, `${label} ArcLength |Δu|`);
      close(
        Array.from(c.m.reactions()).reduce((a, b) => a + b, 0),
        -p0 * st.time,
        1e-6,
        `${label} ArcLength ΣR`,
      );
    }
    // 失败回滚：maxIter=1 + tol=1e-15 → Convergence；快照逐字节回到失败前
    const c = tieChain1d(1e8);
    c.m.analysis("static", {}).run(1);
    const before = c.m.toJSON();
    const err = expectFeaError(
      () =>
        c.m
          .analysis("static", {
            integrator: new LoadControl({ stepSize: 0.5 }),
            algorithm: new NewtonRaphson({ tol: 1e-15, maxIter: 1 }),
          })
          .run(1),
      "convergence",
    );
    expect(err.message.length).toBeGreaterThan(0);
    expect(c.m.toJSON()).toBe(before);
  });

  it("参数矩阵：opts 变体 / 非法 method / alpha 值域与类型 / 数组 / 未知键 / 多余实参", () => {
    // 非法 opts：等状态不变 + 错误码/消息
    const refuseEq = (opts: any, code: string, part: string) => {
      const c = chainOf(3);
      const before = c.m.toJSON();
      expectFeaError(() => c.m.equalDOF(c.nodes[1], c.nodes[2], [1], opts), code, part);
      expect(c.m.toJSON()).toBe(before);
      expect(JSON.parse(c.m.toJSON()).equalDofs).toEqual([]);
    };
    for (const opts of [
      { method: "lagrange" },
      { method: 1 },
      { method: true },
      { method: "penalty", alpha: 0 },
      { method: "penalty", alpha: -1 },
      { method: "penalty", alpha: "1e8" },
      { method: "penalty", alpha: true },
      { method: "penalty", alpha: {} },
      { method: "penalty", alpha: [1] },
      { method: "penalty", extra: 1 },
      { alpha: 1e8 },
      { method: "transformation", alpha: 1e8 },
      [],
      5,
      "penalty",
      true,
    ]) {
      refuseEq(opts, "badArgs", "");
    }
    // M7-15 审查修订：非普通对象（自定义原型 / Date / RegExp / 类实例 / 原型链属性）→ badArgs
    class ConstraintOpts {
      method = "penalty";
      alpha = 1e6;
    }
    for (const opts of [
      new Date(),
      /penalty/,
      new ConstraintOpts(),
      Object.create({ method: "penalty", alpha: 1e6 }),
    ]) {
      refuseEq(opts, "badArgs", "plain object");
    }
    // `Object.create(null)` 的自有字段仍接受
    {
      const c = chainOf(3);
      const bare = Object.assign(Object.create(null), { method: "penalty", alpha: 1e8 });
      c.m.equalDOF(c.nodes[1], c.nodes[2], [1], bare);
      const v = JSON.parse(c.m.toJSON());
      expect(v.equalDofs[0].method).toBe("penalty");
      expect(v.equalDofs[0].alpha).toBe(1e8);
    }
    for (const a of [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY]) {
      refuseEq({ method: "penalty", alpha: a }, "nonFinite", "alpha");
    }
    refuseEq({ method: "lagrange" }, "badArgs", "unknown method");
    refuseEq({ method: "penalty", alpha: "1e8" }, "badArgs", "alpha");
    refuseEq({ method: "penalty", extra: 1 }, "badArgs", "unknown option");
    refuseEq([], "badArgs", "plain object");
    // 多余实参（>4）→ badArgs
    {
      const c = chainOf(3);
      const e = expectFeaError(
        () => (c.m as any).equalDOF(c.nodes[1], c.nodes[2], [1], pen(), 123),
        "badArgs",
        "too many",
      );
      expect(e.message).toContain("equalDOF");
      expect(JSON.parse(c.m.toJSON()).equalDofs).toEqual([]);
    }
    // rigidLink 参数矩阵（子集 + 多余实参）
    const refuseRl = (opts: any, code: string, part: string) => {
      const { m, nodes } = twin2d();
      const before = m.toJSON();
      expectFeaError(() => m.rigidLink("bar", nodes[1], nodes[3], opts), code, part);
      expect(m.toJSON()).toBe(before);
    };
    const okRl = (opts?: any) => {
      const { m, nodes } = twin2d();
      if (opts === undefined) m.rigidLink("bar", nodes[1], nodes[3]);
      else m.rigidLink("bar", nodes[1], nodes[3], opts);
      return m;
    };
    const baseRl = okRl().toJSON();
    expect(okRl(null).toJSON()).toBe(baseRl);
    expect(okRl({}).toJSON()).toBe(baseRl);
    expect(okRl({ method: "transformation" }).toJSON()).toBe(baseRl);
    const prl = JSON.parse(okRl({ method: "penalty" }).toJSON());
    expect(prl.rigidLinks).toEqual([
      { type: "bar", master: 2, slave: 4, method: "penalty", alpha: 1e8 },
    ]);
    expect(okRl({ method: "penalty", alpha: 1e6 }).toJSON()).not.toBe(baseRl);
    for (const opts of [
      { method: "bogus" },
      { method: 1 },
      { method: "penalty", alpha: 0 },
      { method: "penalty", alpha: -2 },
      { method: "penalty", alpha: "100" },
      { method: "penalty", alpha: true },
      { method: "penalty", extra: 1 },
      { alpha: 1e8 },
      { method: "transformation", alpha: 1e8 },
      [],
      1,
    ]) {
      refuseRl(opts, "badArgs", "");
    }
    for (const a of [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY]) {
      refuseRl({ method: "penalty", alpha: a }, "nonFinite", "alpha");
    }
    {
      const { m, nodes } = twin2d();
      expectFeaError(
        () => (m as any).rigidLink("bar", nodes[1], nodes[3], pen(), 9),
        "badArgs",
        "too many",
      );
      expect(JSON.parse(m.toJSON()).rigidLinks).toEqual([]);
    }
  });

  it("混用 / 隔板冲突 / 从 dof 固定冲突 → badArgs 且失败不改状态", () => {
    // 1) transform 后加 penalty / penalty 后加 transform
    {
      const { m, nodes } = twin2d();
      m.equalDOF(nodes[1], nodes[3], [1]);
      const before = m.toJSON();
      expectFeaError(
        () => m.equalDOF(nodes[0], nodes[1], [2], pen()),
        "badArgs",
        "cannot mix",
      );
      expectFeaError(
        () => m.rigidLink("bar", nodes[0], nodes[2], pen()),
        "badArgs",
        "cannot mix",
      );
      expect(m.toJSON()).toBe(before);
    }
    {
      const { m, nodes } = twin2d();
      m.equalDOF(nodes[1], nodes[3], [1], pen());
      const before = m.toJSON();
      expectFeaError(() => m.equalDOF(nodes[0], nodes[1], [1]), "badArgs", "cannot mix");
      expectFeaError(() => m.rigidLink("bar", nodes[0], nodes[2]), "badArgs", "cannot mix");
      expect(m.toJSON()).toBe(before);
    }
    // 2) 同 method 混合允许：penalty equalDOF + penalty bar（从节点 2 与 4 不同）
    {
      const { m, nodes } = twin2d();
      m.equalDOF(nodes[0], nodes[1], [1], pen());
      m.rigidLink("bar", nodes[0], nodes[3], pen(1e6));
      m.plainPattern().nodalLoad(nodes[3], { fx: 1 });
      const st = m.analysis("static", {}).run(1);
      expect(st.ok).toBe(true);
      const parsed = JSON.parse(m.toJSON());
      expect(parsed.equalDofs[0].method).toBe("penalty");
      expect(parsed.rigidLinks[0].method).toBe("penalty");
      expect(parsed.rigidLinks[0].alpha).toBe(1e6);
    }
    // 3) 3D 隔板 ↔ penalty 双向
    const build3d = () => {
      const m = new Model({ ndm: 3, ndf: 6 });
      const n1 = m.addNode(1, 0, 0, 0);
      const n2 = m.addNode(2, 1, 0, 0);
      const n3 = m.addNode(3, 1, 1, 0);
      return { m, n1, n2, n3 };
    };
    {
      const { m, n1, n2, n3 } = build3d();
      m.rigidDiaphragm({ direction: "z", master: n1, nodes: [n2, n3] });
      const before = m.toJSON();
      expectFeaError(() => m.equalDOF(n1, n2, [3], pen()), "badArgs", "cannot mix");
      expectFeaError(() => m.rigidLink("bar", n1, n2, pen()), "badArgs", "cannot mix");
      expect(m.toJSON()).toBe(before);
    }
    {
      const { m, n1, n2, n3 } = build3d();
      m.equalDOF(n1, n2, [4], pen()); // rx（隔板 axis z 不占，仍因混用被拒）
      const before = m.toJSON();
      expectFeaError(
        () => m.rigidDiaphragm({ direction: "z", master: n1, nodes: [n2, n3] }),
        "badArgs",
        "cannot mix",
      );
      expect(m.toJSON()).toBe(before);
    }
    // 4) 同一从 dof 重复 / 从 dof 固定（求解期）→ badArgs
    {
      const c = chainOf(3);
      c.nodes[2].fix("ux");
      c.m.equalDOF(c.nodes[1], c.nodes[2], [1], pen());
      c.m.plainPattern().nodalLoad(c.nodes[1], { fx: 30 });
      const before = c.m.toJSON();
      expectFeaError(() => c.m.analysis("static", {}).run(1), "badArgs", "fixed");
      expect(c.m.toJSON()).toBe(before);
      expect(c.nodes[1].disp()[0]).toBe(0);
    }
    {
      const c = chainOf(3);
      c.m.equalDOF(c.nodes[1], c.nodes[2], [1], pen());
      const before = c.m.toJSON();
      expectFeaError(
        () => c.m.equalDOF(c.nodes[0], c.nodes[2], [1], pen()),
        "badArgs",
        "already constrained",
      );
      expectFeaError(() => c.m.equalDOF(c.nodes[1], c.nodes[1], [1], pen()), "badArgs", "self");
      expect(c.m.toJSON()).toBe(before);
    }
  });

  it("不支持路径：transient 5 积分器（run(0)/run(1)）/ eigen / modalDamping / responseSpectrum → unimplemented（消息含 penalty）", () => {
    const build = () => {
      const c = tieChain1d(1e8);
      c.nodes[1].mass({ ux: 1 });
      c.nodes[2].mass({ ux: 1 });
      return c;
    };
    const integs = [
      new Newmark(),
      new HHT({ alpha: 0.9 }),
      new TRBDF2(),
      new GeneralizedAlpha({ rhoInf: 0.8 }),
      new ExplicitDifference(),
    ];
    for (const integ of integs) {
      for (const steps of [0, 1]) {
        const c = build();
        const before = c.m.toJSON();
        const err = expectFeaError(
          () => c.m.analysis("transient", { dt: 0.01, integrator: integ }).run(steps),
          "unimplemented",
          "penalty",
        );
        expect(err.message).toContain("rigidDiaphragm");
        expect(c.m.toJSON()).toBe(before);
      }
    }
    const { m } = build();
    const before = m.toJSON();
    expectFeaError(() => m.eigen(1), "unimplemented", "penalty");
    expectFeaError(() => m.modalDamping({ ratios: [[0, 0.05]] }), "unimplemented", "penalty");
    expectFeaError(
      () => m.responseSpectrum({ spectrum: [[0, 1], [1, 1]], direction: 0 }),
      "unimplemented",
      "penalty",
    );
    expect(m.toJSON()).toBe(before);
  });
});

describe("M7-15 · 快照 / recorder / d.ts", () => {
  function mixedPenalty() {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, H2);
    const n3 = m.addNode(3, 0, 2 * H2);
    const n4 = m.addNode(4, 2, H2 + 0.5);
    n1.fix("ux", "uy", "rz");
    const beam = (i: any, j: any) =>
      m.addElement(new ElasticBeamColumn2D({ i, j, A: 1, E: 10, I: 1, transform: new Linear2D() }));
    beam(n1, n2);
    beam(n2, n3);
    m.equalDOF(n2, n3, [1], pen(1e8));
    m.rigidLink("beam", n2, n4, pen(1e6));
    const pat = m.plainPattern();
    pat.nodalLoad(n3, { fx: 4, fy: -1, mz: 2 });
    pat.nodalLoad(n4, { fx: 2, fy: 1, mz: 0.5 });
    return m;
  }

  it("快照：penalty 约束 JSON/二进制往返逐字节；中途恢复续算 == 连续；transform 字节不变；旧快照兼容", () => {
    // A. transform：无 method/alpha；往返逐字节；旧快照（删字段）空约束兼容
    {
      const m = new Model({ ndm: 2, ndf: 3 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 0, H2);
      const n3 = m.addNode(3, 1, H2 + 0.5);
      const n4 = m.addNode(4, 0, 2 * H2);
      n1.fix("ux", "uy", "rz");
      const beam = (i: any, j: any) =>
        m.addElement(new ElasticBeamColumn2D({ i, j, A: 1, E: 10, I: 1, transform: new Linear2D() }));
      beam(n1, n2);
      beam(n2, n4);
      m.equalDOF(n2, n3, [3]);
      m.rigidLink("bar", n2, n3);
      m.plainPattern().nodalLoad(n4, { fx: 1 });
      m.analysis("static", {}).run(1);
      const text = m.toJSON();
      expect(text).not.toContain('"method"');
      expect(text).not.toContain('"alpha"');
      const parsed = JSON.parse(text);
      expect(parsed.equalDofs).toEqual([{ master: 2, slave: 3, dofs: [2] }]);
      expect(parsed.rigidLinks).toEqual([{ type: "bar", master: 2, slave: 3 }]);
      expect(Model.fromJSON(text).toJSON()).toBe(text);
      expect(Model.loadBinary(m.saveBinary()).toJSON()).toBe(text);
      const old: any = JSON.parse(text);
      delete old.equalDofs;
      delete old.rigidLinks;
      const back = Model.fromJSON(JSON.stringify(old));
      const pb = JSON.parse(back.toJSON());
      expect(pb.equalDofs).toEqual([]);
      expect(pb.rigidLinks).toEqual([]);
    }
    // B. penalty：字段结构 / JSON + 二进制往返 / 续算
    const a = mixedPenalty();
    a.analysis("static", { integrator: new LoadControl({ stepSize: 0.2 }), algorithm: newton() }).run(5);
    const text5 = a.toJSON();
    const parsed = JSON.parse(text5);
    expect(parsed.equalDofs).toEqual([
      { master: 2, slave: 3, dofs: [0], method: "penalty", alpha: 1e8 },
    ]);
    expect(parsed.rigidLinks).toEqual([
      { type: "beam", master: 2, slave: 4, method: "penalty", alpha: 1e6 },
    ]);
    const back = Model.fromJSON(text5);
    expect(back.toJSON()).toBe(text5);
    expect(Array.from(back.reactions())).toEqual(Array.from(a.reactions()));
    for (const tag of [1, 2, 3, 4]) {
      expect(Array.from(back.node(tag).disp())).toEqual(Array.from(a.node(tag).disp()));
    }
    const bytes = a.saveBinary();
    const backBin = Model.loadBinary(bytes);
    expect(backBin.toJSON()).toBe(text5);
    expect(backBin.saveBinary()).toEqual(bytes);
    // 中途 2 步 → 恢复 → 续 3 步 == 连续 5 步
    for (const viaBinary of [false, true]) {
      const b = mixedPenalty();
      b.analysis("static", { integrator: new LoadControl({ stepSize: 0.2 }), algorithm: newton() }).run(2);
      const mid = viaBinary ? Model.loadBinary(b.saveBinary()) : Model.fromJSON(b.toJSON());
      mid.analysis("static", { integrator: new LoadControl({ stepSize: 0.2 }), algorithm: newton() }).run(3);
      expect(mid.toJSON()).toBe(text5);
    }
  });

  it("畸形 penalty 快照（alpha 值域/类型、未知 method、缺 alpha、transform 带 alpha、混用）→ badArgs", () => {
    const m = mixedPenalty();
    const text = m.toJSON();
    const bad = (f: (v: any) => void, needles: string[]) => {
      const v: any = JSON.parse(text);
      f(v);
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(v)), "badArgs");
      for (const n of needles) expect(err.message).toContain(n);
    };
    bad((v) => (v.equalDofs[0].method = "lagrange"), ["equalDofs[0]", "unknown constraint method"]);
    bad((v) => (v.equalDofs[0].method = 1), ["equalDofs[0]", "method"]);
    bad((v) => (v.rigidLinks[0].method = "equality"), ["rigidLinks[0]", "unknown constraint method"]);
    bad((v) => delete v.equalDofs[0].alpha, ["equalDofs[0]", "alpha", "requires"]);
    bad((v) => delete v.rigidLinks[0].alpha, ["rigidLinks[0]", "alpha", "requires"]);
    for (const badA of [0, -1, "1e8", true, null, [1]]) {
      bad((v) => (v.equalDofs[0].alpha = badA), ["equalDofs[0]", "alpha"]);
      bad((v) => (v.rigidLinks[0].alpha = badA), ["rigidLinks[0]", "alpha"]);
    }
    bad((v) => (v.equalDofs[0].method = "transformation"), ["equalDofs[0]", "alpha", "only allowed"]);
    bad((v) => (v.rigidLinks[0].method = "transformation"), ["rigidLinks[0]", "alpha", "only allowed"]);
    bad((v) => delete v.equalDofs[0].method, ["equalDofs[0]", "alpha", "only allowed"]);
    bad((v) => delete v.rigidLinks[0].method, ["rigidLinks[0]", "alpha", "only allowed"]);
    bad((v) => (v.equalDofs[0].extra = 1), ["equalDofs[0]", "extra"]);
    bad((v) => (v.rigidLinks[0].extra = 1), ["rigidLinks[0]", "extra"]);
    // 混用：equalDofs[0] 改回 transform → 恢复时 rigidLinks[0] penalty 遇到 transform → badArgs
    bad(
      (v) => {
        delete v.equalDofs[0].method;
        delete v.equalDofs[0].alpha;
      },
      ["rigidLinks[0]", "cannot mix"],
    );
    bad((v) => (v.equalDofs[0].master = 99), ["equalDofs[0]", "99"]);
  });

  it("recorder / envelope / reactions / systemMatrix 在 penalty 模型上正常", () => {
    const c = tieChain1d(1e8);
    const pat = Array.from(c.m.reactions());
    expect(pat.length).toBe(3);
    // systemMatrix 含罚项：K = [[k,-k,0],[-k,2k+α,-k-α],[0,-k-α,k+α]]（k=25）
    const km = c.m.systemMatrix();
    const dense = [
      [0, 0, 0],
      [0, 0, 0],
      [0, 0, 0],
    ];
    for (let i = 0; i < km.values.length; i++) {
      dense[km.rowIndices[i]][km.colIndices[i]] += km.values[i];
    }
    const alpha = 1e8;
    const k = 25;
    relClose(dense[1][1], 2 * k + alpha, 1e-12, "K11");
    relClose(dense[1][2], -k - alpha, 1e-12, "K12");
    relClose(dense[2][2], k + alpha, 1e-12, "K22");
    // recorder + envelopeRecorder
    const rn = c.m.recorder({ node: c.nodes[2], dof: "ux" });
    const rr = c.m.recorder({ node: c.nodes[2], dof: "ux", response: "reaction" });
    const en = c.m.envelopeRecorder({ node: c.nodes[2], dof: "ux" });
    const st = c.m
      .analysis("static", { integrator: new LoadControl({ stepSize: 0.5 }), algorithm: newton() })
      .run(2);
    expect(st.ok).toBe(true);
    expect(Array.from(rn.times())).toEqual([0.5, 1.0]);
    expect(rn.length).toBe(2);
    const last = Array.from(rn.values())[1];
    close(last, c.nodes[2].disp()[0], 1e-12, "recorder value = u3");
    // 自由从 dof 的 reaction 残差 ≈ 0（罚力在 f_int 内平衡）
    expect(Math.abs(Array.from(rr.values())[1])).toBeLessThanOrEqual(1e-6);
    expect(en.length).toBe(2);
    close(en.max(), last, 1e-12, "envelope max");
    close(en.absMax(), last, 1e-12, "envelope absMax");
    expect(en.maxTime()).toBe(1.0);
    // 快照保留 recorder / envelope
    const text = c.m.toJSON();
    const ptext = JSON.parse(text);
    expect(ptext.recorders.length).toBe(2);
    expect(ptext.envelopes.length).toBe(1);
    const back = Model.fromJSON(text);
    expect(back.toJSON()).toBe(text);
  });

  it("d.ts：ConstraintOptions 与带 opts 的重载声明（保留旧签名重载）", () => {
    const dts = readFileSync(path.join(here, "../../packages/fea.js/dist/index.d.ts"), "utf8");
    expect(dts).toContain("export interface ConstraintOptions {");
    expect(dts).toContain('method?: "transformation" | "penalty";');
    expect(dts).toContain("alpha?: number;");
    expect(dts).toContain("equalDOF(master: Node, slave: Node, dofs: number[]): void;");
    expect(dts).toContain(
      "equalDOF(master: Node, slave: Node, dofs: number[], opts?: ConstraintOptions): void;",
    );
    expect(dts).toContain('rigidLink(type: "bar" | "beam", master: Node, slave: Node): void;');
    expect(dts).toContain(
      'rigidLink(type: "bar" | "beam", master: Node, slave: Node, opts?: ConstraintOptions): void;',
    );
    const m = new Model({ ndm: 2, ndf: 3 });
    expect(typeof (m as any).equalDOF).toBe("function");
    expect(typeof (m as any).rigidLink).toBe("function");
  });
});
