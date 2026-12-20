// SPDX-License-Identifier: MIT OR Apache-2.0
// L4 · 壳剪力墙 + rigidDiaphragm（M4-03）—— 约束语义 / 手算平衡 / golden 关键值 / Newton 路径。
// 对拍 tests/golden/L4_shell.json 的 shell_wall_diaphragm case（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  ElasticMembranePlateSection,
  ShellMITC4,
  ConstantSeries,
  LinearSeries,
  Linear,
  NewtonRaphson,
  DisplacementControl,
  Newmark,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L4_shell.json"), "utf8"));
const rtol: number = golden.tolerance.rtol;
const atol: number = golden.tolerance.atol;
const close = (a: number, b: number) =>
  Math.abs(a - b) <= atol + rtol * Math.max(Math.abs(a), Math.abs(b));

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
  if (part !== undefined) expect(String(err.message)).toContain(part);
}

const DOF_NAMES = ["ux", "uy", "uz", "rx", "ry", "rz"];

function buildWall(opts: { direction?: any; fixMasterUx?: boolean; eleLoads?: boolean } = {}) {
  const spec = golden.values.shell_wall_diaphragm;
  const m = new Model({ ndm: 3, ndf: 6 });
  const nodes = spec.nodes.map((coords: number[], i: number) => m.addNode(i + 1, ...coords));
  for (const [tag, dofs] of spec.fix) {
    nodes[tag - 1].fix(...dofs.map((d: number) => DOF_NAMES[d]));
  }
  const section = new ElasticMembranePlateSection({ E: spec.E, nu: spec.nu, h: spec.h });
  const elems = spec.elements.map((el: number[]) =>
    m.addElement(new ShellMITC4({ nodes: el.map((t) => nodes[t - 1]), section })),
  );
  if (opts.fixMasterUx) nodes[7].fix("ux");
  m.rigidDiaphragm({
    direction: opts.direction ?? 2,
    master: nodes[7],
    nodes: [nodes[6], nodes[8]],
  });
  const pat = m.plainPattern(new ConstantSeries({ factor: 1 }));
  pat.nodalLoad(nodes[8], { fx: 1.0 });
  pat.nodalLoad(nodes[6], { fy: -0.3 });
  return { m, nodes, elems, spec, pat };
}

function checkRelations(nodes: any[], spec: any) {
  // dir=2：xz 平面（法向 y）；master = 节点 8（下标 7），slaves = 节点 7,9（下标 6,8）
  const um = nodes[7].disp();
  const xm = spec.nodes[7][0];
  const zm = spec.nodes[7][2];
  for (const s of [6, 8]) {
    const us = nodes[s].disp();
    const dx = spec.nodes[s][0] - xm;
    const dz = spec.nodes[s][2] - zm;
    // 小转动主从运动学：ux_s = ux_m + dz·ry_m；uz_s = uz_m − dx·ry_m；ry_s = ry_m
    expect(Math.abs(us[0] - (um[0] + dz * um[4]))).toBeLessThan(1e-10);
    expect(Math.abs(us[2] - (um[2] - dx * um[4]))).toBeLessThan(1e-10);
    expect(Math.abs(us[4] - um[4])).toBeLessThan(1e-10);
    // 未被隔板约束的 dof 不强制相等（一般不同）
    void us;
  }
}

describe("L4 · 壳剪力墙 + rigidDiaphragm", () => {
  it("golden 关键值 + 主从约束语义 + 反力平衡", () => {
    const spec = golden.values.shell_wall_diaphragm;
    const { m, nodes, elems } = buildWall();
    const a = m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(a.run(1).ok).toBe(true);
    checkRelations(nodes, spec);
    // 与 golden 全位移/反力/forces 对拍（关键 case）
    spec.u.forEach((row: number[], i: number) => {
      const u = nodes[i].disp();
      for (let d = 0; d < 6; d++) {
        expect(close(u[d], row[d]), `node ${i + 1} u[${d}] = ${u[d]} vs ${row[d]}`).toBe(true);
      }
    });
    const r = m.reactions();
    spec.reactions.forEach((row: number[], i: number) => {
      for (let d = 0; d < 6; d++) {
        expect(close(r[i * 6 + d], row[d]), `node ${i + 1} R[${d}]`).toBe(true);
      }
    });
    spec.forces.forEach((row: number[], k: number) => {
      const got = elems[k].force();
      for (let j = 0; j < 24; j++) {
        expect(close(got[j], row[j]), `el ${k + 1} force[${j}]`).toBe(true);
      }
    });
    // 反力和 = −总外载：节点 9 fx=1.0、节点 7 fy=−0.3
    const sum = [0, 0, 0, 0, 0, 0];
    for (let i = 0; i < 9; i++) for (let d = 0; d < 6; d++) sum[d] += r[i * 6 + d];
    expect(Math.abs(sum[0] + 1)).toBeLessThan(1e-9);
    expect(Math.abs(sum[1] - 0.3)).toBeLessThan(1e-9);
    // 顶层面内约束反力在 master 与 slaves 间自平衡（合计 ≈ 0；总反力由底部承担）
    const topFx = r[6 * 6] + r[7 * 6] + r[8 * 6];
    expect(Math.abs(topFx)).toBeLessThan(1e-9);
  });

  it("direction 可用 \"y\"（等价 1|2|3）；slaves 顺序无关", () => {
    const A = buildWall({ direction: 2 });
    const aa = A.m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(aa.run(1).ok).toBe(true);
    const B = buildWall({ direction: "y" });
    const bb = B.m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(bb.run(1).ok).toBe(true);
    for (let i = 0; i < 9; i++) {
      const ua = A.nodes[i].disp();
      const ub = B.nodes[i].disp();
      for (let d = 0; d < 6; d++) expect(Math.abs(ua[d] - ub[d])).toBeLessThan(1e-12);
    }
    // 从节点反向列出 [9,7]
    const C = new Model({ ndm: 3, ndf: 6 });
    const spec = golden.values.shell_wall_diaphragm;
    const ns = spec.nodes.map((c: number[], i: number) => C.addNode(i + 1, ...c));
    for (const [tag, dofs] of spec.fix) ns[tag - 1].fix(...dofs.map((d: number) => DOF_NAMES[d]));
    const sec = new ElasticMembranePlateSection({ E: spec.E, nu: spec.nu, h: spec.h });
    for (const el of spec.elements) {
      C.addElement(new ShellMITC4({ nodes: el.map((t: number) => ns[t - 1]), section: sec }));
    }
    C.rigidDiaphragm({ direction: 2, master: ns[7], nodes: [ns[8], ns[6]] });
    const pat = C.plainPattern(new ConstantSeries({ factor: 1 }));
    pat.nodalLoad(ns[8], { fx: 1.0 });
    pat.nodalLoad(ns[6], { fy: -0.3 });
    const ac = C.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(ac.run(1).ok).toBe(true);
    for (let i = 0; i < 9; i++) {
      const ua = A.nodes[i].disp();
      const uc = ns[i].disp();
      for (let d = 0; d < 6; d++) expect(Math.abs(ua[d] - uc[d])).toBeLessThan(1e-12);
    }
  });

  it("NewtonRaphson 路径与 Linear 一致（约束变换下残差 Tᵀ(f−P) 收敛）", () => {
    const A = buildWall();
    const aa = A.m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(aa.run(1).ok).toBe(true);
    const B = buildWall();
    const bb = B.m.analysis("static", {
      solver: "bandGeneral",
      algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 20 }),
    });
    const rb = bb.run(1);
    expect(rb.ok).toBe(true);
    for (let i = 0; i < 9; i++) {
      const ua = A.nodes[i].disp();
      const ub = B.nodes[i].disp();
      for (let d = 0; d < 6; d++) expect(Math.abs(ua[d] - ub[d])).toBeLessThan(1e-9);
    }
  });

  it("主节点部分固定 + 连续加载多步（LinearSeries）", () => {
    const W = buildWall({ fixMasterUx: true });
    const a = W.m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(a.run(1).ok).toBe(true);
    // master ux 固定 → 从节点 ux 由 ux_s = ux_m + dz·ry_m = 0（同 z）
    expect(Math.abs(W.nodes[7].disp()[0])).toBeLessThan(1e-12);
    expect(Math.abs(W.nodes[6].disp()[0])).toBeLessThan(1e-12);
    expect(Math.abs(W.nodes[8].disp()[0])).toBeLessThan(1e-12);
    checkRelations(W.nodes, W.spec);
    // 多步 Linear 等价于单步 × N（线性弹性）
    const A = buildWall();
    const aa = A.m.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(aa.run(1).ok).toBe(true);
    const spec = golden.values.shell_wall_diaphragm;
    const M = new Model({ ndm: 3, ndf: 6 });
    const ns = spec.nodes.map((c: number[], i: number) => M.addNode(i + 1, ...c));
    for (const [tag, dofs] of spec.fix) ns[tag - 1].fix(...dofs.map((d: number) => DOF_NAMES[d]));
    const sec = new ElasticMembranePlateSection({ E: spec.E, nu: spec.nu, h: spec.h });
    for (const el of spec.elements) {
      M.addElement(new ShellMITC4({ nodes: el.map((t: number) => ns[t - 1]), section: sec }));
    }
    M.rigidDiaphragm({ direction: 2, master: ns[7], nodes: [ns[6], ns[8]] });
    const pat = M.plainPattern(new LinearSeries());
    pat.nodalLoad(ns[8], { fx: 1.0 });
    pat.nodalLoad(ns[6], { fy: -0.3 });
    const am = M.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expect(am.run(4).ok).toBe(true);
    for (let i = 0; i < 9; i++) {
      const u1 = A.nodes[i].disp();
      const u4 = ns[i].disp();
      for (let d = 0; d < 6; d++) {
        expect(Math.abs(u4[d] - 4 * u1[d])).toBeLessThan(1e-9);
      }
    }
  });

  it("隔板错误（非共面 / 重复从节点 / 固定从节点 dof / 非法方向）与 transient / DisplacementControl 拒绝", () => {
    const { m, nodes, spec, pat } = buildWall();
    void pat;
    void spec;
    // 非共面从节点（独立小模型：dir=2 平面为 y=0，从节点 y=0.05）
    {
      const mc = new Model({ ndm: 3, ndf: 6 });
      const a = mc.addNode(1, 0, 0, 0);
      const b = mc.addNode(2, 1, 0, 0);
      const c = mc.addNode(3, 2, 0.05, 0);
      expectFeaError(
        () => mc.rigidDiaphragm({ direction: 2, master: a, nodes: [b, c] }),
        "badArgs",
        "plane",
      );
    }
    // 重复从节点（node9 已是隔板从节点）
    expectFeaError(
      () => m.rigidDiaphragm({ direction: 2, master: nodes[4], nodes: [nodes[8]] }),
      "badArgs",
    );
    // 非法方向
    expectFeaError(
      () => m.rigidDiaphragm({ direction: "q" as any, master: nodes[7], nodes: [nodes[6]] }),
      "badArgs",
    );
    // 固定从节点受约束 dof（dir=2 约束 ux/uz/ry；节点 1 全固定且与 master 8 不共面 → 先测平面）
    const W2 = new Model({ ndm: 3, ndf: 6 });
    const s2 = golden.values.shell_wall_diaphragm;
    const ns = s2.nodes.map((c: number[], i: number) => W2.addNode(i + 1, ...c));
    for (const [tag, dofs] of s2.fix) ns[tag - 1].fix(...dofs.map((d: number) => DOF_NAMES[d]));
    const sec = new ElasticMembranePlateSection({ E: s2.E, nu: s2.nu, h: s2.h });
    for (const el of s2.elements) {
      W2.addElement(new ShellMITC4({ nodes: el.map((t: number) => ns[t - 1]), section: sec }));
    }
    ns[8].fix("ux"); // slave 9 被 dir=2 约束的 ux 已固定
    W2.rigidDiaphragm({ direction: 2, master: ns[7], nodes: [ns[8]] });
    const p2 = W2.plainPattern(new ConstantSeries({ factor: 1 }));
    p2.nodalLoad(ns[6], { fy: -0.3 });
    const a2 = W2.analysis("static", { solver: "bandGeneral", algorithm: new Linear() });
    expectFeaError(() => a2.run(1), "badArgs");

    // transient 遇隔板 → unimplemented
    const A = buildWall();
    const at = A.m.analysis("transient", {
      dt: 0.1,
      integrator: new Newmark(),
      algorithm: new Linear(),
    });
    expectFeaError(() => at.run(1), "unimplemented", "rigidDiaphragm");

    // DisplacementControl 遇隔板 → unimplemented
    const B = buildWall();
    const ad = B.m.analysis("static", {
      solver: "bandGeneral",
      algorithm: new Linear(),
      integrator: new DisplacementControl({ node: B.nodes[8], dof: "ux", step: 0.1 }),
    });
    expectFeaError(() => ad.run(1), "unimplemented", "DisplacementControl");
  });
});
