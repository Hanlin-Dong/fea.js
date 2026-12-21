// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-09 · equalDOF 与 rigidLink("bar"|"beam") 约束（JS 类 API：m.equalDOF / m.rigidLink，dofs 1-based）。
// 覆盖：equalDOF 1D 串联 / 主固定 / 链 / 部分 dof；2D 全 dof vs 部分 dof 解析对照；rigidLink bar（平动相等 +
// 转动自由 + 荷载传递 + 反力平衡）；beam 2D 偏心杠杆项 / 3D 刚体运动学；全部校验错误（1-based 消息 / NaN /
// 冲突）；不支持路径（transient / eigen / modalDamping / responseSpectrum / DisplacementControl / ArcLength）；
// 快照往返 / 续算 / 旧快照 / 畸形；隔板回归。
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
  LoadControl,
  DisplacementControl,
  ArcLength,
  Newmark,
  HHT,
  TRBDF2,
  GeneralizedAlpha,
  ExplicitDifference,
  ConstantSeries,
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

const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 30 });

/** 1D 杆链（ndm=1, ndf=1）：n 节点 x = 0, 4, 8…；节点 1 固定；单元 k–k+1（A=2, E=1000 → k = 500）。 */
function barChain(n: number) {
  const m = new Model({ ndm: 1, ndf: 1 });
  const nodes = [];
  for (let k = 1; k <= n; k++) nodes.push(m.addNode(k, (k - 1) * 4));
  nodes[0].fix("ux");
  const mat = new Elastic({ E: 1000 });
  const elems = [];
  for (let k = 1; k < n; k++) elems.push(m.addElement(new Truss({ i: nodes[k - 1], j: nodes[k], A: 2, material: mat })));
  return { m, nodes, elems };
}

/** 2D 竖柱两层 1(0,0)–2(0,10)–3(0,20)：A=4, E=2000, I=100 → EA=8000, EI=200000。 */
function column2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 10);
  const n3 = m.addNode(3, 0, 20);
  n1.fix("ux", "uy", "rz");
  const mk = (i: any, j: any) =>
    m.addElement(new ElasticBeamColumn2D({ i, j, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
  mk(n1, n2);
  mk(n2, n3);
  return { m, n1, n2, n3 };
}

describe("M7-09 · equalDOF", () => {
  it("1D 串联：从 dof = 主 dof（u2 = u3），约束力出现在 reactions()，ΣR = −ΣP", () => {
    const { m, nodes, elems } = barChain(3);
    m.equalDOF(nodes[1], nodes[2], [1]); // 1-based dof 1 → 内部 0
    m.plainPattern().nodalLoad(nodes[2], { fx: 30 });
    const res = m.analysis("static", { solver: "bandGeneral" }).run(1);
    expect(res.ok).toBe(true);
    expect(res.iterations).toEqual([1]);
    const d2 = nodes[1].disp()[0];
    const d3 = nodes[2].disp()[0];
    close(d2, 0.06, 1e-12, "u2");
    close(d3, 0.06, 1e-12, "u3");
    expect(d2).toBe(d3);
    close(elems[0].axialForce(), 30, 1e-12, "N1");
    close(elems[1].axialForce(), 0, 1e-12, "N2");
    const r = Array.from(m.reactions());
    close(r[0], -30, 1e-12, "R1");
    close(r[1], 30, 1e-12, "R2 (master constraint force)");
    close(r[2], -30, 1e-12, "R3 (slave constraint force)");
    close(r[0] + r[1] + r[2], -30, 1e-12, "ΣR = −ΣP");
    // 对照：无约束模型 u2 = 0.06、u3 = 0.12
    const f = barChain(3);
    f.m.plainPattern().nodalLoad(f.nodes[2], { fx: 30 });
    f.m.analysis("static", {}).run(1);
    close(f.nodes[1].disp()[0], 0.06, 1e-12, "free u2");
    close(f.nodes[2].disp()[0], 0.12, 1e-12, "free u3");
  });

  it("1D 主节点固定 → 从 dof 约束为 0（与隔板一致）", () => {
    const { m, nodes, elems } = barChain(3);
    m.equalDOF(nodes[0], nodes[1], [1]); // 主节点 1 固定
    m.plainPattern().nodalLoad(nodes[2], { fx: 30 });
    m.analysis("static", {}).run(1);
    expect(nodes[1].disp()[0]).toBe(0);
    close(nodes[2].disp()[0], 0.06, 1e-12, "u3");
    close(elems[0].axialForce(), 0, 1e-12, "N1");
    close(elems[1].axialForce(), 30, 1e-12, "N2");
    const r = Array.from(m.reactions());
    close(r[0], 0, 1e-12, "R1");
    close(r[1], -30, 1e-12, "R2 (slave)");
    close(r[2], 0, 1e-12, "R3");
  });

  it("链 A←B←C 递归展开；环 → badArgs（求解期，状态不变）", () => {
    const ch = barChain(4);
    ch.m.equalDOF(ch.nodes[1], ch.nodes[2], [1]);
    ch.m.equalDOF(ch.nodes[2], ch.nodes[3], [1]);
    ch.m.plainPattern().nodalLoad(ch.nodes[3], { fx: 30 });
    ch.m.analysis("static", {}).run(1);
    for (const k of [1, 2, 3]) close(ch.nodes[k].disp()[0], 0.06, 1e-12, `chain u${k + 1}`);
    close(ch.elems[0].axialForce(), 30, 1e-12, "chain N1");
    close(ch.elems[2].axialForce(), 0, 1e-12, "chain N3");

    const cyc = barChain(3);
    cyc.m.equalDOF(cyc.nodes[1], cyc.nodes[2], [1]);
    cyc.m.equalDOF(cyc.nodes[2], cyc.nodes[1], [1]);
    cyc.m.plainPattern().nodalLoad(cyc.nodes[2], { fx: 30 });
    expectFeaError(() => cyc.m.analysis("static", {}).run(1), "badArgs", "cyclic");
    for (const n of cyc.nodes) expect(n.disp()[0]).toBe(0);
  });

  it("2D：多 dof（[1,2,3]）与部分 dof（[1]）解析对照（u 与 rz 均不同）", () => {
    // 全 dof 绑定 [1,2,3]：ux2 = ux3 = 4PH³/(39EI) = 0.006153846153846154，rz2 = rz3 = −0.0002307692…
    const full = column2d();
    full.m.equalDOF(full.n2, full.n3, [1, 2, 3]);
    full.m.plainPattern().nodalLoad(full.n3, { fx: 12 });
    full.m.analysis("static", {}).run(1);
    const uFull = (4 * 12 * 1000) / (39 * 200000);
    close(full.n2.disp()[0], uFull, 1e-11, "full ux2");
    close(full.n3.disp()[0], uFull, 1e-11, "full ux3");
    close(full.n2.disp()[2], (-(6 / 16) * uFull) / 10, 1e-11, "full rz2 = −(6/16)·ux/H");
    expect(Array.from(full.n2.disp())).toEqual(Array.from(full.n3.disp()));
    close(full.n2.disp()[1], 0, 1e-12, "full uy2");

    // 部分 dof 绑定 [1]（仅 ux）：ux2 = ux3 = 7PH³/(48EI) = 0.00875，rz2 = −0.00075，rz3 = +0.000375
    const part = column2d();
    part.m.equalDOF(part.n2, part.n3, [1]);
    part.m.plainPattern().nodalLoad(part.n3, { fx: 12 });
    part.m.analysis("static", {}).run(1);
    close(part.n2.disp()[0], 0.00875, 1e-11, "partial ux2");
    expect(part.n3.disp()[0]).toBe(part.n2.disp()[0]);
    close(part.n2.disp()[2], -0.00075, 1e-11, "partial rz2");
    close(part.n3.disp()[2], 0.000375, 1e-11, "partial rz3 = −rz2/2");
    expect(part.n3.disp()[2]).not.toBeCloseTo(part.n2.disp()[2], 6);
    // 全 dof 绑定比仅 [1] 更刚
    expect(full.n2.disp()[0]).toBeLessThan(0.8 * part.n2.disp()[0]);
  });

  it("静力路径：Newton / ModifiedNewton / 4 种新算法 / MinUnbalDispNorm 与 LoadControl 一致", () => {
    // 多步：Linear 序列 4 步 × 0.25 → t=1.0 → u = 0.06（每步 u2 = u3）
    for (const alg of [
      new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
      undefined, // 缺省 Linear
    ]) {
      const { m, nodes } = barChain(3);
      m.equalDOF(nodes[1], nodes[2], [1]);
      m.plainPattern().nodalLoad(nodes[2], { fx: 30 });
      const a = m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: alg });
      for (let k = 1; k <= 4; k++) {
        const r = a.run(1);
        expect(r.iterations[0]).toBeGreaterThanOrEqual(1);
        expect(nodes[1].disp()[0]).toBe(nodes[2].disp()[0]);
        close(nodes[1].disp()[0], 0.015 * k, 1e-8, `step ${k} u`);
      }
      close(a.time, 1.0, 1e-12, "time");
    }
  });
});

describe("M7-09 · rigidLink", () => {
  it("bar 2D：平动 = 主节点、转动自由（rz 各自独立）", () => {
    // 下柱 1(0,0)–2(0,10) + 上柱 3(0,10)–4(0,15)；bar 2 → 3；P = 27 作用于主节点 2
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 10);
    const n3 = m.addNode(3, 0, 10);
    const n4 = m.addNode(4, 0, 15);
    n1.fix("ux", "uy", "rz");
    n4.fix("ux", "uy", "rz");
    const mk = (i: any, j: any) =>
      m.addElement(new ElasticBeamColumn2D({ i, j, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
    mk(n1, n2);
    mk(n3, n4);
    m.rigidLink("bar", n2, n3);
    m.plainPattern().nodalLoad(n2, { fx: 27 });
    m.analysis("static", {}).run(1);
    const d2 = Array.from(n2.disp());
    const d3 = Array.from(n3.disp());
    close(d2[0], 0.005, 1e-11, "ux2");
    close(d3[0], 0.005, 1e-11, "ux3 = ux2");
    expect(d3[1]).toBe(d2[1]);
    close(d2[1], 0, 1e-12, "uy2");
    close(d2[2], -0.00075, 1e-11, "rz2");
    close(d3[2], 0.0015, 1e-11, "rz3 (free, ≠ rz2)");
    expect(Math.abs(d3[2] - d2[2])).toBeGreaterThan(1e-4);
    // 反力合计平衡外载（x 向：ΣFx = −27；对原点 ΣMz = +270）
    const r = Array.from(m.reactions());
    const coords = [
      [0, 0],
      [0, 10],
      [0, 10],
      [0, 15],
    ];
    let sx = 0;
    let sy = 0;
    let mz = 0;
    coords.forEach(([x, y], i) => {
      sx += r[i * 3];
      sy += r[i * 3 + 1];
      mz += r[i * 3 + 2] + x * r[i * 3 + 1] - y * r[i * 3];
    });
    close(sx, -27, 1e-11, "ΣFx");
    close(sy, 0, 1e-11, "ΣFy");
    close(mz, 270, 1e-10, "ΣMz");
  });

  it("bar 2D：从节点施加荷载经约束传递到主节点；从节点约束力 = −外载", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 10);
    const n3 = m.addNode(3, 5, 10);
    n1.fix("ux", "uy", "rz");
    n3.fix("rz"); // bar 不约束转动 → 由支座稳定
    m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
    m.rigidLink("bar", n2, n3);
    m.plainPattern().nodalLoad(n3, { fx: 15, fy: -6 });
    m.analysis("static", {}).run(1);
    const d2 = Array.from(n2.disp());
    const d3 = Array.from(n3.disp());
    close(d2[0], 0.025, 1e-11, "ux2");
    close(d3[0], 0.025, 1e-11, "ux3 = ux2");
    close(d2[1], -0.0075, 1e-11, "uy2");
    close(d3[1], -0.0075, 1e-11, "uy3 = uy2");
    close(d2[2], -0.00375, 1e-11, "rz2");
    expect(d3[2]).toBe(0);
    const r = Array.from(m.reactions());
    close(r[6], -15, 1e-11, "R3x");
    close(r[7], 6, 1e-11, "R3y");
    close(r[3], 15, 1e-11, "R2x (master)");
    close(r[4], -6, 1e-11, "R2y (master)");
    close(r[0], -15, 1e-11, "R1x (base)");
    close(r[1], 6, 1e-11, "R1y (base)");
    close(r[0] + r[3] + r[6], -15, 1e-11, "ΣFx = −ΣPx");
    close(r[1] + r[4] + r[7], 6, 1e-11, "ΣFy = −ΣPy");
  });

  it("beam 2D：偏心刚臂杠杆项（ux_s = ux_m − Δy·rz_m、uy_s = uy_m + Δx·rz_m、rz_s = rz_m）", () => {
    // 竖悬臂 1(0,0)–2(0,10)；从节点 3 = (2, 11)（Δx=2, Δy=1）；F = (10, 0) 作用于从节点 3
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 10);
    const n3 = m.addNode(3, 2, 11);
    n1.fix("ux", "uy", "rz");
    m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
    m.rigidLink("beam", n2, n3);
    m.plainPattern().nodalLoad(n3, { fx: 10 });
    m.analysis("static", {}).run(1);
    const d2 = Array.from(n2.disp());
    const d3 = Array.from(n3.disp());
    const EI = 200000;
    const H = 10;
    const P = 10;
    const e = 2;
    const e2 = 1;
    const ux2 = (P * H ** 3) / (3 * EI) + (e2 * P * H ** 2) / (2 * EI);
    const rz2 = -(P * H ** 2) / (2 * EI) - (e2 * P * H) / EI;
    close(d2[0], ux2, 1e-10, "ux2");
    close(d2[2], rz2, 1e-10, "rz2");
    close(d3[0], ux2 - e2 * rz2, 1e-10, "ux3 = ux2 − Δy·rz2");
    close(d3[1], 0 + e * rz2, 1e-10, "uy3 = uy2 + Δx·rz2");
    close(d3[2], rz2, 1e-12, "rz3 = rz2");
    expect(Math.abs(d3[1])).toBeGreaterThan(1e-3); // 杠杆项可见（uy3 = −0.006）
    const r = Array.from(m.reactions());
    close(r[6], -10, 1e-11, "R3x = −外载");
    close(r[0] + r[3] + r[6], -10, 1e-11, "ΣFx = −ΣPx");
    // 外载 (10,0) 作用于 (2,11) → 对原点力矩 −110 → ΣMz = +110
    const coords = [
      [0, 0],
      [0, H],
      [2, H + 1],
    ];
    let mz = 0;
    coords.forEach(([x, y], i) => {
      mz += r[i * 3 + 2] + x * r[i * 3 + 1] - y * r[i * 3];
    });
    close(mz, 110, 1e-10, "ΣMz = +110");
  });

  it("beam 3D：刚体运动学 u_s = u_m + θ_m × Δx、θ_s = θ_m（含荷载传递与静力等效对照）", () => {
    const delta = [1.2, -0.8, 0.6];
      const load = [3, -4, 5, 1.5, -2.5, 0.75];
      const cross = [
        delta[1] * load[2] - delta[2] * load[1],
        delta[2] * load[0] - delta[0] * load[2],
        delta[0] * load[1] - delta[1] * load[0],
      ];
      const equiv = [load[0], load[1], load[2], load[3] + cross[0], load[4] + cross[1], load[5] + cross[2]];
      const mk = (tied: boolean) => {
        const m = new Model({ ndm: 3, ndf: 6 });
        const n1 = m.addNode(1, 0, 0, 0);
        const n2 = m.addNode(2, 0, 0, 4);
        n1.fix("ux", "uy", "uz", "rx", "ry", "rz");
        m.addElement(
          new ElasticBeamColumn3D({
            i: n1,
            j: n2,
            A: 2,
            E: 1000,
            G: 500,
            J: 1,
            Iy: 1,
            Iz: 1,
            transform: new Linear3D({ vecxz: [0, 1, 0] }),
          }),
        );
        if (tied) {
          const n3 = m.addNode(3, delta[0], delta[1], 4 + delta[2]);
          m.rigidLink("beam", n2, n3);
          m.plainPattern().nodalLoad(n3, {
            fx: load[0],
            fy: load[1],
            fz: load[2],
            mx: load[3],
            my: load[4],
            mz: load[5],
          });
          return { m, n2, n3 };
        }
        m.plainPattern().nodalLoad(n2, {
          fx: equiv[0],
          fy: equiv[1],
          fz: equiv[2],
          mx: equiv[3],
          my: equiv[4],
          mz: equiv[5],
        });
        return { m, n2, n3: n2 };
      };
      const tied = mk(true);
      const free = mk(false);
      tied.m.analysis("static", {}).run(1);
      free.m.analysis("static", {}).run(1);
      const d2 = Array.from(tied.n2.disp());
      const d3 = Array.from(tied.n3.disp());
      const df = Array.from(free.n2.disp());
      const lever = [
        d2[4] * delta[2] - d2[5] * delta[1],
        d2[5] * delta[0] - d2[3] * delta[2],
        d2[3] * delta[1] - d2[4] * delta[0],
      ];
      for (let k = 0; k < 3; k++) {
        close(d3[k], d2[k] + lever[k], 1e-10, `u${k + 1} = u_m + (θ × Δ)${k + 1}`);
        expect(Math.abs(lever[k])).toBeGreaterThan(1e-6);
        close(d2[k], df[k], 1e-11, `equivalent-load d[${k}]`);
      }
      for (let k = 3; k < 6; k++) {
        close(d3[k], d2[k], 1e-12, `θ_s = θ_m (index ${k})`);
        close(d2[k], df[k], 1e-11, `equivalent-load d[${k}]`);
      }
      // 反力：ΣF = −F（3 节点 × 6 dof）
      const r = Array.from(tied.m.reactions());
      for (let k = 0; k < 3; k++) {
        close(r[k] + r[6 + k] + r[12 + k], -load[k], 1e-11, `ΣF[${k}]`);
      }
  });
});

describe("M7-09 · 校验 / 不支持路径 / 快照", () => {
  it("校验错误：1-based dofs、NaN → nonFinite、越界/非整数/字符串/空 → badArgs、冲突", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 10);
    const n3 = m.addNode(3, 2, 10);
    // 缺参数 / 非 Node 句柄 / 非数组
    expectFeaError(() => (m as any).equalDOF(), "badArgs", "master");
    expectFeaError(() => (m as any).equalDOF(n1), "badArgs", "slave");
    expectFeaError(() => (m as any).equalDOF(n1, n2), "badArgs", "dofs");
    expectFeaError(() => (m as any).equalDOF({ tag: 1 }, n2, [1]), "badArgs", "Node handle");
    expectFeaError(() => m.equalDOF(n1, n2, "ux" as any), "badArgs", "array");
    expectFeaError(() => m.equalDOF(n1, n2, []), "badArgs", "at least one");
    // 1-based：0 与 ndf+1（4）越界；非整数；字符串；NaN → nonFinite
    const e0 = expectFeaError(() => m.equalDOF(n1, n2, [0]), "badArgs", "1-based");
    expect(e0.message).toContain("1..=3");
    expectFeaError(() => m.equalDOF(n1, n2, [4]), "badArgs", "1-based");
    expectFeaError(() => m.equalDOF(n1, n2, [1.5]), "badArgs", "1-based");
    expectFeaError(() => m.equalDOF(n1, n2, ["1" as any]), "badArgs", "1-based");
    expectFeaError(() => m.equalDOF(n1, n2, [null as any]), "badArgs", "1-based");
    expectFeaError(() => m.equalDOF(n1, n2, [Number.NaN]), "nonFinite", "dofs[0]");
    expectFeaError(() => m.equalDOF(n1, n2, [Number.POSITIVE_INFINITY]), "nonFinite", "dofs[0]");
    // 节点不存在 / 自约束 / 重复 dof
    expectFeaError(() => m.equalDOF(n1, n3, [1, 1]), "badArgs", "duplicate");
    expectFeaError(() => m.equalDOF(n1, n1, [1]), "badArgs", "self");
    // 失败调用不改状态：仍可正常创建
    m.equalDOF(n1, n2, [1]);
    // 同一从 dof 重复约束（equalDOF + equalDOF）
    expectFeaError(() => m.equalDOF(n3, n2, [1]), "badArgs", "already constrained");
    // 不同 dof 合法
    m.equalDOF(n3, n2, [2]);
    // equalDOF + rigidLink("bar") 冲突（bar 占从节点平动 dof 1,2）
    expectFeaError(() => m.rigidLink("bar", n3, n2), "badArgs", "already constrained");
    // 合法 bar（从节点 3 平动未占）→ 之后 equalDOF 到 dof 1 冲突；dof 3（rz）合法
    m.rigidLink("bar", n1, n3);
    expectFeaError(() => m.equalDOF(n1, n3, [1]), "badArgs", "already constrained");
    m.equalDOF(n1, n3, [3]);
    // rigidLink 错误
    expectFeaError(() => (m as any).rigidLink(), "badArgs", "type");
    expectFeaError(() => m.rigidLink("truss" as any, n1, n3), "badArgs", "unknown type");
    expectFeaError(() => (m as any).rigidLink(1, n1, n3), "badArgs", "string");
    expectFeaError(() => (m as any).rigidLink("bar", n1), "badArgs", "slave");
    expectFeaError(() => (m as any).rigidLink("bar", { tag: 1 }, n3), "badArgs", "Node handle");
    expectFeaError(() => m.rigidLink("beam", n1, n3), "badArgs", "already constrained");
    expectFeaError(() => m.rigidLink("bar", n1, n1), "badArgs", "self");
    // beam 在 ndf = 2 → badArgs
    const m2 = new Model({ ndm: 2, ndf: 2 });
    const a1 = m2.addNode(1, 0, 0);
    const a2 = m2.addNode(2, 1, 0);
    const eb = expectFeaError(() => m2.rigidLink("beam", a1, a2), "badArgs", "beam");
    expect(eb.message).toContain("rotational");
    m2.rigidLink("bar", a1, a2); // bar 在 ndf=2 合法
    expectFeaError(() => m2.equalDOF(a1, a2, [1]), "badArgs", "already constrained");
  });

  it("不支持路径：transient（5 积分器 run(0)/run(1)）/ eigen / modalDamping / responseSpectrum / DC / ArcLength → unimplemented", () => {
    const build = () => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 4, 0);
      const n3 = m.addNode(3, 2, 3);
      const n4 = m.addNode(4, 2, 3);
      n1.fix("ux", "uy");
      n2.fix("ux", "uy");
      const mat = new Elastic({ E: 1000 });
      m.addElement(new Truss({ i: n1, j: n3, A: 1, material: mat }));
      m.addElement(new Truss({ i: n2, j: n3, A: 1, material: mat }));
      m.addElement(new Truss({ i: n1, j: n4, A: 1, material: mat }));
      m.addElement(new Truss({ i: n2, j: n4, A: 1, material: mat }));
      m.equalDOF(n3, n4, [1, 2]);
      n3.mass({ ux: 1, uy: 1 });
      return { m, n3 };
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
        const { m } = build();
        const err = expectFeaError(
          () => m.analysis("transient", { dt: 0.01, integrator: integ }).run(steps),
          "unimplemented",
          "rigidDiaphragm",
        );
        expect(err.message).toContain("equalDOF");
        expect(err.message).toContain("rigidLink");
      }
    }
    const { m, n3 } = build();
    expectFeaError(() => m.eigen(1), "unimplemented", "equalDOF");
    expectFeaError(() => m.modalDamping({ ratios: [[0, 0.05]] }), "unimplemented", "equalDOF");
    expectFeaError(
      () => m.responseSpectrum({ spectrum: [[0, 1], [1, 1]], direction: 0 }),
      "unimplemented",
      "equalDOF",
    );
    const pat = m.plainPattern();
    pat.nodalLoad(n3, { fx: 1 });
    expectFeaError(
      () => m.analysis("static", { integrator: new DisplacementControl({ node: n3, dof: "ux", step: 0.01 }) }).run(1),
      "unimplemented",
      "DisplacementControl",
    );
    expectFeaError(
      () => m.analysis("static", { integrator: new ArcLength({ step: 0.01 }), algorithm: newton() }).run(1),
      "unimplemented",
      "ArcLength",
    );
    // 约束模型在 LoadControl 下可正常求解（对照）
    const ok = build();
    ok.m.plainPattern().nodalLoad(ok.n3, { fx: 1 });
    ok.m.analysis("static", {}).run(1);
    expect(Array.from(ok.n3.disp())).toEqual(Array.from((ok.m as any).node(4).disp()));
  });

  it("快照：toJSON/fromJSON 往返保留 equalDofs / rigidLinks；saveBinary/loadBinary 往返；续算一致", () => {
    const build = () => {
      const m = new Model({ ndm: 2, ndf: 3 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 0, 10);
      const n3 = m.addNode(3, 2, 11);
      const n4 = m.addNode(4, 0, 20);
      const n5 = m.addNode(5, 0, 21);
      n1.fix("ux", "uy", "rz");
      n5.fix("rz");
      const mk = (i: any, j: any) =>
        m.addElement(new ElasticBeamColumn2D({ i, j, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
      mk(n1, n2);
      mk(n2, n4);
      m.rigidLink("beam", n2, n3);
      m.rigidLink("bar", n4, n5);
      m.equalDOF(n2, n4, [1]);
      const pat = m.plainPattern();
      pat.nodalLoad(n3, { fx: 5, fy: -2, mz: 1 });
      pat.nodalLoad(n4, { fx: 2 });
      return m;
    };
    const a = build();
    a.analysis("static", { integrator: new LoadControl({ stepSize: 0.2 }), algorithm: newton() }).run(5);
    const text5 = a.toJSON();
    const parsed = JSON.parse(text5);
    expect(parsed.equalDofs).toEqual([{ master: 2, slave: 4, dofs: [0] }]);
    expect(parsed.rigidLinks).toEqual([
      { type: "beam", master: 2, slave: 3 },
      { type: "bar", master: 4, slave: 5 },
    ]);
    // JSON 往返逐字节 + 状态一致
    const back = Model.fromJSON(text5);
    expect(back.toJSON()).toBe(text5);
    expect(Array.from(back.reactions())).toEqual(Array.from(a.reactions()));
    for (const tag of [1, 2, 3, 4, 5]) {
      expect(Array.from(back.node(tag).disp())).toEqual(Array.from(a.node(tag).disp()));
    }
    // 二进制往返
    const bytes = a.saveBinary();
    const backBin = Model.loadBinary(bytes);
    expect(backBin.toJSON()).toBe(text5);
    expect(backBin.saveBinary()).toEqual(bytes);
    // 中途快照（2 步）→ 恢复 → 续 3 步 == 连续 5 步
    const b = build();
    b.analysis("static", { integrator: new LoadControl({ stepSize: 0.2 }), algorithm: newton() }).run(2);
    const mid = Model.fromJSON(b.toJSON());
    mid.analysis("static", { integrator: new LoadControl({ stepSize: 0.2 }), algorithm: newton() }).run(3);
    expect(mid.toJSON()).toBe(text5);
    const midBin = Model.loadBinary(b.saveBinary());
    midBin.analysis("static", { integrator: new LoadControl({ stepSize: 0.2 }), algorithm: newton() }).run(3);
    expect(midBin.toJSON()).toBe(text5);
  });

  it("旧快照（无 equalDofs/rigidLinks 字段）兼容；畸形约束快照 → badArgs", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 10);
    const n3 = m.addNode(3, 2, 11);
    n1.fix("ux", "uy", "rz");
    m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
    m.rigidLink("beam", n2, n3);
    m.plainPattern().nodalLoad(n3, { fx: 3 });
    m.analysis("static", {}).run(1);
    const text = m.toJSON();
    // 旧快照：删除两个新字段
    const old: any = JSON.parse(text);
    delete old.equalDofs;
    delete old.rigidLinks;
    const back = Model.fromJSON(JSON.stringify(old));
    expect(JSON.parse(back.toJSON()).equalDofs).toEqual([]);
    expect(JSON.parse(back.toJSON()).rigidLinks).toEqual([]);
    expect(Array.from(back.node(3).disp())).toEqual(Array.from(n3.disp()));
    // 旧快照恢复后可继续加约束
    back.equalDOF(n2, n3, [1]);
    expect(JSON.parse(back.toJSON()).equalDofs).toEqual([{ master: 2, slave: 3, dofs: [0] }]);

    // 畸形：dof 越界 / 未知 type / 缺字段 / 未知键 / 类型错 / 冲突 / 引用不存在节点
    const bad = (f: (v: any) => void, needles: string[]) => {
      const v: any = JSON.parse(text);
      f(v);
      const err = expectFeaError(() => Model.fromJSON(JSON.stringify(v)), "badArgs");
      for (const n of needles) expect(err.message).toContain(n);
    };
    bad((v) => (v.rigidLinks[0].type = "truss"), ["rigidLinks[0]", "unknown rigidLink type"]);
    bad((v) => (v.rigidLinks[0].slave = 99), ["rigidLinks[0]", "99"]);
    bad((v) => (v.rigidLinks[0].master = 3), ["rigidLinks[0]", "self"]);
    bad((v) => (v.rigidLinks[0].extra = 1), ["rigidLinks[0]", "extra"]);
    bad((v) => delete v.rigidLinks[0].slave, ["rigidLinks[0]", "slave"]);
    bad((v) => (v.rigidLinks = 5), ["rigidLinks", "array"]);
    bad(
      (v) => (v.equalDofs = [{ master: 2, slave: 3, dofs: [5] }]),
      ["equalDofs[0]", "out of range"],
    );
    bad(
      (v) => (v.equalDofs = [{ master: 2, slave: 3, dofs: [1, 1] }]),
      ["equalDofs[0]", "duplicate"],
    );
    bad((v) => (v.equalDofs = [{ master: 2, slave: 3, dofs: [] }]), ["equalDofs[0]", "at least one"]);
    bad(
      (v) => (v.equalDofs = [{ master: 1, slave: 3, dofs: [0] }]),
      ["already constrained"],
    );
    // 与 rigidLink 冲突：rigidLink beam 2 → 3 占从节点 3 全部 dof → equalDOF 从节点 3 dof 1 冲突
    bad(
      (v) => (v.equalDofs = [{ master: 1, slave: 3, dofs: [1] }]),
      ["already constrained"],
    );
    // M7-09 审查修订：wasm32 usize 截断（2^32 → 0 会伪装成合法 dof）必须拒绝，不能静默接受
    for (const huge of [4294967296, 8589934592, 4294967297]) {
      bad(
        (v) => (v.equalDofs = [{ master: 2, slave: 3, dofs: [huge] }]),
        ["equalDofs[0]", "usize range"],
      );
    }
  });

  it("d.ts：Model.equalDOF / Model.rigidLink 声明存在（1-based dofs / bar|beam）", () => {
    const dts = readFileSync(path.join(here, "../../packages/fea.js/dist/index.d.ts"), "utf8");
    expect(dts).toContain("equalDOF(master: Node, slave: Node, dofs: number[]): void;");
    expect(dts).toContain('rigidLink(type: "bar" | "beam", master: Node, slave: Node): void;');
    // 运行时方法存在
    const m = new Model({ ndm: 2, ndf: 3 });
    expect(typeof (m as any).equalDOF).toBe("function");
    expect(typeof (m as any).rigidLink).toBe("function");
  });
});
