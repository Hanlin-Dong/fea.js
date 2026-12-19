// SPDX-License-Identifier: MIT OR Apache-2.0
// L2 · 失败步回滚语义（独立审查 Major 发现的回归测试，JS 类 API 层）。
// 契约：`analysis.run()` 失败后，节点位移、材料/截面状态以及 ElementRef 查询
// （basicForce / basicDeformation / force / sectionForce / sectionDeformation / axialForce）
// 都等于最近一次收敛步——既不归零、也不保留失败 trial 值；之后继续步进不受影响。
import { describe, expect, it } from "vitest";
import {
  Model,
  Concrete01,
  Steel01,
  Steel02,
  Elastic,
  FiberSection,
  RectPatch,
  StraightLayer,
  Truss,
  DispBeamColumn2D,
  ForceBeamColumn2D,
  ZeroLengthSection,
  ElasticBeamColumn2D,
  Linear2D,
  ElasticBeamColumn3D,
  Linear3D,
  Lobatto,
  NewtonRaphson,
  DisplacementControl,
  LoadControl,
  ConstantSeries,
} from "fea.js";

const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });
const oneIter = () => new NewtonRaphson({ tol: 1e-9, maxIter: 1 });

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

function expectConvergence(fn: () => unknown) {
  expectFeaError(fn, "convergence");
}

/** 完整查询快照（纤维梁 / 零长度截面）。 */
function snapFull(el: any) {
  return {
    axial: el.axialForce(),
    bf: Array.from(el.basicForce()),
    bd: Array.from(el.basicDeformation()),
    force: Array.from(el.force()),
    sf: Array.from(el.sectionForce()),
    sd: Array.from(el.sectionDeformation()),
  };
}

/** 无截面查询的单元（弹性梁 / 桁架）。 */
function snapBasic(el: any) {
  return {
    axial: el.axialForce(),
    bf: Array.from(el.basicForce()),
    bd: Array.from(el.basicDeformation()),
    force: Array.from(el.force()),
  };
}

function compositeSection() {
  const conc = new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
  const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });
  return new FiberSection({
    patches: [new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 10, nz: 1, material: conc })],
    layers: [
      new StraightLayer({ n: 3, area: 0.8, y: 8, z: [-8, 0, 8], material: steel }),
      new StraightLayer({ n: 3, area: 0.8, y: -8, z: [-8, 0, 8], material: steel }),
    ],
  });
}

describe("L2 · failed-step rollback keeps ElementRef queries at last committed state", () => {
  it("DispBeamColumn2D: queries equal previous converged step after a Convergence error", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 100);
    n1.fix("all");
    const el = m.addElement(
      new DispBeamColumn2D({ i: n1, j: n2, section: compositeSection(), integration: new Lobatto({ points: 5 }) }),
    );
    // 轴压 −80（Constant）
    const pa = m.plainPattern(new ConstantSeries());
    pa.nodalLoad(n2, { fy: -80 });
    m.analysis("static", { algorithm: newton() }).run(1);
    // 侧向参考 Fx=1 + 位移控制 0.05，第 1 步成功
    m.plainPattern().nodalLoad(n2, { fx: 1 });
    const dc = () => new DisplacementControl({ node: n2, dof: "ux", step: 0.05 });
    const ok = m.analysis("static", { integrator: dc(), algorithm: newton() });
    ok.run(1);
    const d0 = Array.from(n2.disp());
    const q0 = snapFull(el);
    expect(Math.abs(q0.bf[1])).toBeGreaterThan(1.0); // 非平凡（弯矩非 0）
    expect(q0.sf.some((v) => Math.abs(v) > 1.0)).toBe(true);

    // 第 2 步：Newton 只给 1 次迭代 → 不收敛
    const bad = m.analysis("static", { integrator: dc(), algorithm: oneIter() });
    expectConvergence(() => bad.run(1));
    // 节点位移 + 全部 ElementRef 查询 == 上一收敛步（不是 0，也不是失败 trial 值）
    expect(Array.from(n2.disp())).toEqual(d0);
    expect(snapFull(el)).toEqual(q0);

    // 失败后仍可继续：正常一步推进到 ux = 0.10
    const res = ok.run(1);
    expect(res.steps).toBe(1);
    expect(Math.abs(n2.disp()[0] - 0.1)).toBeLessThan(1e-9);
    expect(snapFull(el).bf).not.toEqual(q0.bf);
  });

  it("ForceBeamColumn2D: queries equal previous converged step after a failed LoadControl step", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 100);
    n1.fix("all");
    const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });
    const sec = new FiberSection({
      patches: [new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 10, nz: 1, material: steel })],
    });
    const el = m.addElement(
      new ForceBeamColumn2D({ i: n1, j: n2, section: sec, integration: new Lobatto({ points: 5 }) }),
    );
    const pa = m.plainPattern(new ConstantSeries());
    pa.nodalLoad(n2, { fy: -80 });
    m.analysis("static", { algorithm: newton() }).run(1);
    m.plainPattern().nodalLoad(n2, { fx: 1 });
    const ok = m.analysis("static", {
      integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
      algorithm: newton(),
    });
    ok.run(1);
    const d0 = Array.from(n2.disp());
    const q0 = snapFull(el);
    expect(Math.abs(q0.bf[1])).toBeGreaterThan(1.0);

    // 力法单元 DC 一步即精确收敛 → 用 LoadControl + maxIter 1 强制失败
    const bad = m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: oneIter() });
    expectConvergence(() => bad.run(1));
    expect(Array.from(n2.disp())).toEqual(d0);
    expect(snapFull(el)).toEqual(q0);

    ok.run(1); // 继续：ux → 0.10
    expect(Math.abs(n2.disp()[0] - 0.1)).toBeLessThan(1e-9);
    expect(snapFull(el).bf).not.toEqual(q0.bf);
  });

  it("ZeroLengthSection: queries are the committed ones, not the failed trial values", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    n2.fix("uy");
    const el = m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: compositeSection() }));
    const pa = m.plainPattern(new ConstantSeries());
    pa.nodalLoad(n2, { fx: -100 });
    m.analysis("static", { algorithm: newton() }).run(1);
    m.plainPattern().nodalLoad(n2, { mz: 1 });
    const dc = () => new DisplacementControl({ node: n2, dof: "rz", step: 2e-5 });
    const ok = m.analysis("static", { integrator: dc(), algorithm: newton() });
    ok.run(1);
    const d0 = Array.from(n2.disp());
    const bf0 = Array.from(el.basicForce());
    const bd0 = Array.from(el.basicDeformation());
    expect(Math.abs(bf0[1])).toBeGreaterThan(100.0); // 弯矩非 0

    const bad = m.analysis("static", { integrator: dc(), algorithm: oneIter() });
    expectConvergence(() => bad.run(1));
    expect(Array.from(n2.disp())).toEqual(d0);
    expect(Array.from(el.basicForce())).toEqual(bf0);
    expect(Array.from(el.basicDeformation())).toEqual(bd0);

    ok.run(1); // rz → 4e-5
    expect(Math.abs(n2.disp()[2] - 4e-5)).toBeLessThan(1e-15);
    expect(Math.abs(el.basicForce()[1])).toBeGreaterThan(Math.abs(bf0[1]));
  });

  it("ElasticBeamColumn2D / ElasticBeamColumn3D: queries restored after failed step", () => {
    // 2D 悬臂（只留 rz 自由）
    const m2 = new Model({ ndm: 2, ndf: 3 });
    const a1 = m2.addNode(1, 0, 0);
    const a2 = m2.addNode(2, 2, 0);
    a1.fix("all");
    a2.fix("ux", "uy");
    const e2 = m2.addElement(new ElasticBeamColumn2D({ i: a1, j: a2, A: 1, E: 100, I: 1, transform: new Linear2D() }));
    m2.plainPattern().nodalLoad(a2, { mz: 1 });
    m2.analysis("static").run(1);
    const d20 = Array.from(a2.disp());
    const q20 = snapBasic(e2);
    expect(Math.abs(q20.bf[2])).toBeGreaterThan(1e-6);
    expectConvergence(() => m2.analysis("static", { algorithm: oneIter() }).run(1));
    expect(Array.from(a2.disp())).toEqual(d20);
    expect(snapBasic(e2)).toEqual(q20);
    m2.analysis("static", { algorithm: newton() }).run(1); // t=2 → 位移 2×
    expect(Math.abs(a2.disp()[2] - 2 * d20[2])).toBeLessThan(1e-9);

    // 3D 悬臂（只留 ry, rz 自由）
    const m3 = new Model({ ndm: 3, ndf: 6 });
    const b1 = m3.addNode(1, 0, 0, 0);
    const b2 = m3.addNode(2, 2, 0, 0);
    b1.fix("all");
    b2.fix("ux", "uy", "uz", "rx");
    const e3 = m3.addElement(
      new ElasticBeamColumn3D({ i: b1, j: b2, A: 1, E: 100, G: 50, J: 1, Iy: 1, Iz: 1, transform: new Linear3D({ vecxz: [0, 0, 1] }) }),
    );
    m3.plainPattern().nodalLoad(b2, { my: 1, mz: 1 });
    m3.analysis("static").run(1);
    const d30 = Array.from(b2.disp());
    const q30 = snapBasic(e3);
    expect(q30.bf.some((v) => Math.abs(v) > 1e-6)).toBe(true);
    expectConvergence(() => m3.analysis("static", { algorithm: oneIter() }).run(1));
    expect(Array.from(b2.disp())).toEqual(d30);
    expect(snapBasic(e3)).toEqual(q30);
    m3.analysis("static", { algorithm: newton() }).run(1); // t=2 → 位移 2×
    expect(Math.abs(b2.disp()[4] - 2 * d30[4])).toBeLessThan(1e-9);
  });

  it("Truss: axialForce and force restored after failed step", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 10, E: 1000, b: 0.05 }) }));
    m.plainPattern().nodalLoad(n2, { fx: 5 });
    m.analysis("static", { algorithm: newton() }).run(1);
    const d0 = Array.from(n2.disp());
    const ax0 = el.axialForce();
    const f0 = Array.from(el.force());
    expect(Math.abs(ax0 - 5)).toBeLessThan(1e-9);

    expectConvergence(() => m.analysis("static", { algorithm: oneIter() }).run(1));
    expect(Array.from(n2.disp())).toEqual(d0);
    expect(el.axialForce()).toBe(ax0);
    expect(Array.from(el.force())).toEqual(f0);
  });

  it("error contracts: bad node handles / unknown analysis option / Steel02 cR2=0 → FeaError(badArgs)", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    const sec = compositeSection();
    // 非 Node 句柄：统一 FeaError(badArgs)（ZeroLengthSection 在 facade 校验；其余在构造时校验 wasm 实例）
    expectFeaError(() => m.addElement(new ZeroLengthSection({ i: { tag: 1 } as any, j: n2, section: sec })), "badArgs");
    expectFeaError(() => m.addElement(new ZeroLengthSection({ i: n1, j: { tag: 2 } as any, section: sec })), "badArgs");
    expectFeaError(() => new Truss({ i: { tag: 1 } as any, j: n2, A: 1, material: new Elastic({ E: 1 }) }), "badArgs");
    expectFeaError(() => new ElasticBeamColumn2D({ i: { tag: 1 } as any, j: n2, A: 1, E: 1, I: 1 }), "badArgs");
    // 合法 Node 句柄仍可用
    const ref = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 1 }) }));
    expect(ref.tag).toBe(1);
    // 未知 analysis 选项 → badArgs（不再静默忽略；numberer/constraints 仍为 unimplemented）
    expectFeaError(() => m.analysis("static", { bogus: 1 } as any), "badArgs");
    expectFeaError(() => m.analysis("static", { solver: "bandGeneral", nonsense: true } as any), "badArgs");
    expectFeaError(() => m.analysis("static", { numberer: "rcm" } as any), "unimplemented");
    // Steel02：cR2 必须 > 0（cR2+ξ 是分母，ξ 首次进入弹塑性分支可为 0 → 0/0 NaN）
    expectFeaError(() => new Steel02({ Fy: 60, E: 29000, b: 0.01, cR2: 0 }), "badArgs");
    const s = new Steel02({ Fy: 60, E: 29000, b: 0.01 });
    expect(s.cR2).toBe(0.15);
  });
});
