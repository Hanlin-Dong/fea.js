// SPDX-License-Identifier: MIT OR Apache-2.0
// L2 · ElasticBeamColumn3D（3D 线弹性梁柱，Linear3D / vecxz）— 对拍 tests/golden/L2_beam3d.json
// （oracle: openseespy 3.8.0）。三个 case：cantilever · inclined · frame3d，线性静力一步。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { Model, ElasticBeamColumn3D, Linear3D } from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const golden = JSON.parse(readFileSync(path.join(here, "../golden/L2_beam3d.json"), "utf8"));
const rtol: number = golden.tolerance.rtol;
const atol: number = golden.tolerance.atol;
const close = (a: number, b: number) => Math.abs(a - b) <= atol + rtol * Math.max(Math.abs(a), Math.abs(b));

const PROPS = { A: 10, E: 30000, G: 12000, J: 50, Iy: 60, Iz: 100 };
const LOADS = { fx: 2, fy: 5, fz: -3, mx: 7, my: 11, mz: -13 };

function preserve(got: ArrayLike<number>, want: number[], what: string) {
  expect(got.length, `${what}: length`).toBe(want.length);
  for (let i = 0; i < want.length; i++) {
    expect(close(got[i], want[i]), `${what}[${i}]: ${got[i]} vs ${want[i]}`).toBe(true);
  }
}

function beam(m: Model, i: any, j: any, vecxz?: number[]) {
  const opts: any = { i, j, ...PROPS };
  if (vecxz) opts.transform = new Linear3D({ vecxz });
  return m.addElement(new ElasticBeamColumn3D(opts));
}

function singleCase(key: "cantilever" | "inclined", p2: number[], vecxz: number[]) {
  const want = golden.values[key];
  const m = new Model({ ndm: 3, ndf: 6 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, p2[0], p2[1], p2[2]);
  n1.fix("all");
  const el = beam(m, n1, n2, vecxz);
  m.plainPattern().nodalLoad(n2, LOADS);
  const res = m.analysis("static").run(1);
  expect(res.steps).toBe(1);
  preserve(n2.disp(), want.disp2, `${key} disp2`);
  preserve(m.reactions().slice(0, 6), want.R1, `${key} R1`);
  preserve(el.force(), want.force, `${key} force`);
  preserve(el.basicForce(), want.localForce, `${key} localForce`);
  expect(Math.abs(el.axialForce() + want.localForce[0])).toBeLessThan(1e-9);
}

describe("L2 · ElasticBeamColumn3D (3D linear elastic beam-column)", () => {
  it("cantilever: tip loads → disp/R/force/localForce match golden", () => {
    singleCase("cantilever", [100, 0, 0], [0, 0, 1]);
  });

  it("inclined member (vecxz=[1,2,3]): disp/R/force/localForce match golden", () => {
    singleCase("inclined", [30, 40, 50], [1, 2, 3]);
  });

  it("frame3d: column + two beams match golden and satisfy global equilibrium", () => {
    const want = golden.values.frame3d;
    const m = new Model({ ndm: 3, ndf: 6 });
    const n1 = m.addNode(1, 0, 0, 0);
    const n2 = m.addNode(2, 0, 0, 100);
    const n3 = m.addNode(3, 120, 0, 100);
    const n4 = m.addNode(4, 0, -80, 100);
    n1.fix("all");
    const e1 = beam(m, n1, n2, [1, 0, 0]); // 柱（沿 z）
    const e2 = beam(m, n2, n3, [0, 0, 1]); // 梁（沿 x）
    const e3 = beam(m, n2, n4, [0, 0, 1]); // 梁（沿 −y）
    const pat = m.plainPattern();
    pat.nodalLoad(n3, { fy: 5, fz: -2, mx: 3 });
    pat.nodalLoad(n4, { fx: 4, my: -6 });
    m.analysis("static").run(1);
    preserve(n2.disp(), want.disp2, "frame3d disp2");
    preserve(n3.disp(), want.disp3, "frame3d disp3");
    preserve(n4.disp(), want.disp4, "frame3d disp4");
    const r = Array.from(m.reactions()).slice(0, 6);
    preserve(r, want.R1, "frame3d R1");
    preserve(e1.basicForce(), want.localForce1, "frame3d localForce1");
    preserve(e2.basicForce(), want.localForce2, "frame3d localForce2");
    preserve(e3.basicForce(), want.localForce3, "frame3d localForce3");
    // 全局平衡
    const f3 = [0, 5, -2];
    const f4 = [4, 0, 0];
    const m3 = [3, 0, 0];
    const m4 = [0, -6, 0];
    for (let a = 0; a < 3; a++) {
      expect(Math.abs(r[a] + f3[a] + f4[a]), `force eq ${a}`).toBeLessThan(1e-8);
    }
    const cross = (rv: number[], fv: number[]) => [
      rv[1] * fv[2] - rv[2] * fv[1],
      rv[2] * fv[0] - rv[0] * fv[2],
      rv[0] * fv[1] - rv[1] * fv[0],
    ];
    const c3 = cross([120, 0, 100], f3);
    const c4 = cross([0, -80, 100], f4);
    for (let a = 0; a < 3; a++) {
      expect(Math.abs(r[3 + a] + c3[a] + c4[a] + m3[a] + m4[a]), `moment eq ${a}`).toBeLessThan(1e-7);
    }
  });

  it("Linear3D defaults and validation errors", () => {
    const l = new Linear3D();
    expect(l.kind).toBe("Linear3D");
    expect(Array.from(l.vecxz)).toEqual([0, 0, 1]);
    const l2 = new Linear3D({ vecxz: [1, 2, 3] });
    expect(Array.from(l2.vecxz)).toEqual([1, 2, 3]);

    const m = new Model({ ndm: 3, ndf: 6 });
    const n1 = m.addNode(1, 0, 0, 0);
    const n2 = m.addNode(2, 100, 0, 0);
    const tryErr = (fn: () => unknown, code: string) => {
      let err: any = null;
      try {
        fn();
      } catch (e) {
        err = e;
      }
      expect(err, `expected ${code}`).not.toBeNull();
      expect(err.code).toBe(code);
    };
    // vecxz 平行杆轴 → badArgs
    tryErr(() => beam(m, n1, n2, [1, 0, 0]), "badArgs");
    // vecxz 零向量 → badArgs；NaN → nonFinite
    tryErr(() => new Linear3D({ vecxz: [0, 0, 0] }), "badArgs");
    tryErr(() => new Linear3D({ vecxz: [0, 0, Number.NaN] }), "nonFinite");
    // 参数非正 / NaN
    tryErr(() => new ElasticBeamColumn3D({ i: n1, j: n2, ...PROPS, A: 0 }), "badArgs");
    tryErr(() => new ElasticBeamColumn3D({ i: n1, j: n2, ...PROPS, Iz: Number.NaN }), "nonFinite");
    // 未知 transform
    tryErr(() => new ElasticBeamColumn3D({ i: n1, j: n2, ...PROPS, transform: { kind: "Linear2D" } as any }), "badArgs");
    // 2D 模型不能用 3D 梁
    const m2d = new Model({ ndm: 2, ndf: 3 });
    const a1 = m2d.addNode(1, 0, 0);
    const a2 = m2d.addNode(2, 1, 0);
    tryErr(() => m2d.addElement(new ElasticBeamColumn3D({ i: a1, j: a2, ...PROPS })), "badArgs");
  });
});
