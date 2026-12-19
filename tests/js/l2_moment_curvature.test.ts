// SPDX-License-Identifier: MIT OR Apache-2.0
// L2 · Moment–curvature — FiberSection(Concrete01+Steel01) + ZeroLengthSection + DisplacementControl
// 对拍 tests/golden/L2_moment_curvature.json（oracle: openseespy 3.8.0）。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Concrete01,
  Steel01,
  FiberSection,
  RectPatch,
  StraightLayer,
  ZeroLengthSection,
  ConstantSeries,
  NewtonRaphson,
  DisplacementControl,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L2_moment_curvature.json"), "utf8"));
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

function section() {
  const conc = new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
  const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });
  return new FiberSection({
    patches: [new RectPatch({ yI: -12, zI: -12, yJ: 12, zJ: 12, ny: 10, nz: 1, material: conc })],
    layers: [
      new StraightLayer({ n: 3, area: 0.6, y: 9, z: [-9, 0, 9], material: steel }),
      new StraightLayer({ n: 3, area: 0.6, y: -9, z: [-9, 0, 9], material: steel }),
    ],
  });
}

function build() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 0);
  n1.fix("all");
  n2.fix("uy");
  const el = m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: section() }));
  return { m, n1, n2, el };
}

const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 20 });

describe("L2 · Moment–curvature (FiberSection + ZeroLengthSection + DisplacementControl)", () => {
  it("axial step + 30 displacement-control steps match golden (κ / M / ux)", () => {
    const { m, n2, el } = build();
    // 轴压 −100：Constant 序列
    const pAxial = m.plainPattern(new ConstantSeries());
    pAxial.nodalLoad(n2, { fx: -100 });
    const a1 = m.analysis("static", { algorithm: newton() });
    const r0 = a1.run(1);
    expect(r0.steps).toBe(1);
    expect(close(n2.disp()[0], golden.values.axial.ux), `ux = ${n2.disp()[0]} vs ${golden.values.axial.ux}`).toBe(true);
    expect(close(el.basicForce()[0], golden.values.axial.N)).toBe(true);

    // 参考弯矩（默认 Linear 序列 = t）：unit Mz=1
    m.plainPattern().nodalLoad(n2, { mz: 1 });
    const a2 = m.analysis("static", {
      integrator: new DisplacementControl({ node: n2, dof: "rz", step: 2e-5 }),
      algorithm: newton(),
    });
    for (let k = 0; k < golden.values.steps.length; k++) {
      const res = a2.run(1);
      expect(res.steps).toBe(1);
      const w = golden.values.steps[k];
      const [N, M] = el.basicForce();
      const d = n2.disp();
      expect(close(d[2], w.kappa), `step ${k + 1}: kappa ${d[2]} vs ${w.kappa}`).toBe(true);
      expect(close(M, w.M), `step ${k + 1}: M ${M} vs ${w.M}`).toBe(true);
      expect(close(d[0], w.ux), `step ${k + 1}: ux ${d[0]} vs ${w.ux}`).toBe(true);
      // 伪时间 t = 参考弯矩（1.0）的荷载因子 ≈ M
      expect(Math.abs(res.time - M)).toBeLessThan(1e-6);
      expect(Number.isFinite(N)).toBe(true);
    }
    expect(Math.abs(el.basicForce()[1] - 3286.643665746356)).toBeLessThan(1e-6);
    expect(Math.abs(n2.disp()[2] - 6e-4)).toBeLessThan(1e-15);
  });

  it("section queries: basicForce / basicDeformation; reactions", () => {
    const { m, n2, el } = build();
    const pAxial = m.plainPattern(new ConstantSeries());
    pAxial.nodalLoad(n2, { fx: -100 });
    m.analysis("static", { algorithm: newton() }).run(1);
    const [N, M] = el.basicForce();
    expect(Math.abs(N + 100)).toBeLessThan(1e-9);
    expect(Math.abs(M)).toBeLessThan(1e-9);
    const [eps, kappa] = el.basicDeformation();
    expect(close(eps, golden.values.axial.ux)).toBe(true); // 截面轴向变形 = 节点相对 ux
    expect(Math.abs(kappa)).toBeLessThan(1e-12);
    // 反力：节点 1 固定 → [−N?, 0, M?]；自由 uy（已固定）为 0
    const r = m.reactions();
    expect(Math.abs(r[1])).toBeLessThan(1e-9);
    // 力平衡：ΣFx = 反力 + 外载 = 0
    expect(Math.abs(r[0] + r[3] - 100)).toBeLessThan(1e-8);
  });

  it("errors: DisplacementControl / section spec / ZeroLengthSection", () => {
    const { m, n1, n2, el } = build();
    // 无参考弯矩时 DC 仍可解（t=0 平衡）？这里只验参数错误
    expectFeaError(() => new DisplacementControl({ node: n2, dof: "rz", step: 0 }), "badArgs");
    expectFeaError(() => new DisplacementControl({ node: n2, dof: "rz", step: NaN }), "nonFinite");
    expectFeaError(() => new DisplacementControl({ node: 42 as any, dof: "rz", step: 1e-5 }), "badArgs");
    expectFeaError(
      () => m.analysis("static", { integrator: new DisplacementControl({ node: n2, dof: "bogus", step: 1e-5 }) }),
      "badArgs",
    );
    expectFeaError(() => new DisplacementControl({ node: n2, dof: 0 as any, step: 1e-5 }), "badArgs");
    expectFeaError(() => new DisplacementControl({ node: n2, dof: NaN as any, step: 1e-5 }), "nonFinite");
    expectFeaError(() => new DisplacementControl({ node: n2, dof: "rz" } as any), "badArgs");

    // analysis 时：dof 越界 / 固定 dof / Linear 算法
    expectFeaError(
      () => m.analysis("static", { integrator: new DisplacementControl({ node: n2, dof: 4, step: 1e-5 }) }),
      "badArgs",
    );
    expectFeaError(
      () => m.analysis("static", { integrator: new DisplacementControl({ node: n1, dof: "rz", step: 1e-5 }) }).run(1),
      "badArgs",
    );
    m.plainPattern().nodalLoad(n2, { mz: 1 });
    expectFeaError(
      () =>
        m
          .analysis("static", { integrator: new DisplacementControl({ node: n2, dof: "rz", step: 1e-5 }) })
          .run(1),
      "badArgs", // 默认 Linear 算法 → DC 需要 Newton
    );
    // 不收敛 → convergence + 回滚
    const bad = m.analysis("static", {
      integrator: new DisplacementControl({ node: n2, dof: "rz", step: 2e-5 }),
      algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 1 }),
    });
    expectFeaError(() => bad.run(1), "convergence");
    expect(n2.disp()[2]).toBe(0);

    // 截面规格错误（addElement 时校验）
    const mk = (patches: any[], layers: any[]) => new FiberSection({ patches, layers });
    expectFeaError(
      () => m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: mk([], []) })),
      "badArgs",
    );
    expectFeaError(
      () =>
        m.addElement(
          new ZeroLengthSection({
            i: n1,
            j: n2,
            section: mk(
              [new RectPatch({ yI: 1, zI: -1, yJ: 0, zJ: 1, ny: 1, nz: 1, material: el as any })],
              [],
            ),
          }),
        ),
      "badArgs",
    );
  });

  it("section spec errors: unknown patch / empty / bad material / non-finite / ZLS wrong model", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });

    // CircPatch 在 M2-04 已实现；缺字段 → badArgs
    expectFeaError(
      () =>
        m.addElement(
          new ZeroLengthSection({
            i: n1,
            j: n2,
            section: new FiberSection({ patches: [{ kind: "CircPatch" } as any], layers: [] }),
          }),
        ),
      "badArgs",
    );
    expectFeaError(
      () =>
        m.addElement(
          new ZeroLengthSection({
            i: n1,
            j: n2,
            section: new FiberSection({ patches: [{ kind: "Nope" } as any], layers: [] }),
          }),
        ),
      "badArgs",
    );
    expectFeaError(
      () =>
        m.addElement(
          new ZeroLengthSection({
            i: n1,
            j: n2,
            section: new FiberSection({
              patches: [
                new RectPatch({ yI: -1, zI: -1, yJ: 1, zJ: 1, ny: 2, nz: 1, material: { kind: "Nope" } as any }),
              ],
            }),
          }),
        ),
      "badArgs",
    );
    expectFeaError(
      () =>
        m.addElement(
          new ZeroLengthSection({
            i: n1,
            j: n2,
            section: new FiberSection({
              patches: [
                new RectPatch({ yI: -1, zI: -1, yJ: NaN, zJ: 1, ny: 2, nz: 1, material: steel }),
              ],
            }),
          }),
        ),
      "nonFinite",
    );
    expectFeaError(
      () =>
        m.addElement(
          new ZeroLengthSection({
            i: n1,
            j: n2,
            section: new FiberSection({
              layers: [new StraightLayer({ n: 0, area: 1, y: 0, z: 0, material: steel })],
            }),
          }),
        ),
      "badArgs",
    );
    // i==j → badArgs
    const sec = new FiberSection({
      layers: [new StraightLayer({ n: 2, area: 1, y: [-1, 1], z: 0, material: steel })],
    });
    expectFeaError(() => m.addElement(new ZeroLengthSection({ i: n1, j: n1, section: sec })), "badArgs");
    // 错误模型 ndf（ndf=2 的模型上 ZLS → badArgs）
    const m2 = new Model({ ndm: 2, ndf: 2 });
    const a = m2.addNode(1, 0, 0);
    const b = m2.addNode(2, 0, 0);
    expectFeaError(() => m2.addElement(new ZeroLengthSection({ i: a, j: b, section: sec })), "badArgs");
    // 合法添加（n=2 竖向层：y=[-1,1], z=0）
    const m3 = new Model({ ndm: 2, ndf: 3 });
    const c = m3.addNode(1, 0, 0);
    const d = m3.addNode(2, 0, 0);
    const el = m3.addElement(new ZeroLengthSection({ i: c, j: d, section: sec }));
    expect(el.tag).toBe(1);
  });
});
