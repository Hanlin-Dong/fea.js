// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-14 · CorotationalBeam2D 共旋弹性梁单元（2D 有限转动几何非线性）。
// 覆盖：facade `new CorotationalBeam2D({...})` + `m.addElement` + `m.addCorotBeam2d(...)`；
// OpenSees 3.8 golden 7 协议 + 一致质量 eigen；小变形极限 vs ElasticBeamColumn2D；刚体大转动/大平移
// 零内力；切线 FD 与对称；静力 7 算法 / DC / ArcLength / MinUnbal / Linear 一步语义；Newton 收敛与
// 加卸载可逆；质量矩阵/eigen/时程 5 积分器/大变形 Newmark/modalDamping/responseSpectrum；
// recorder basicForce/basicDeformation/axialForce + component；校验错误（失败不改状态）；
// 快照往返/续算/旧快照/畸形；`m.element(tag)` 查询。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  CorotationalBeam2D,
  ElasticBeamColumn2D,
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
const golden = JSON.parse(readFileSync(path.join(here, "../golden/M7_corot_beam2d.json"), "utf8"));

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
  return err as Error;
}

function close(got: number, want: number, tol: number, what: string) {
  const d = Math.abs(got - want);
  expect(d, `${what}: got ${got}, want ${want} (|Δ| = ${d})`).toBeLessThanOrEqual(tol * Math.max(Math.abs(want), 1));
}

function closeVec(got: ArrayLike<number>, want: number[], tol: number, what: string) {
  expect(got.length, `${what}: length`).toBe(want.length);
  let m = 0;
  for (let i = 0; i < want.length; i++) {
    const d = Math.abs(got[i] - want[i]);
    m = Math.max(m, d);
    expect(d, `${what}[${i}]: got ${got[i]}, want ${want[i]}`).toBeLessThanOrEqual(tol * Math.max(Math.abs(want[i]), 1));
  }
  return m;
}

const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 30 });
const nonlinearAlgs = () => [
  ["NewtonRaphson", newton()],
  ["ModifiedNewton", new ModifiedNewton({ tol: 1e-10, maxIter: 120 })],
  ["NewtonLineSearch", new NewtonLineSearch({ tol: 1e-10, maxIter: 30 })],
  ["Broyden", new Broyden({ tol: 1e-10, maxIter: 30 })],
  ["BFGS", new BFGS({ tol: 1e-10, maxIter: 30 })],
  ["KrylovNewton", new KrylovNewton({ tol: 1e-10, maxIter: 30, maxDim: 4 })],
] as const;

function buildCantilever(rho = 0, consistent = false, i = 1, j = 2, L = 100) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, L, 0);
  n1.fix("ux", "uy", "rz");
  const opts: any = { i: n1, j: n2, A: 10, E: 30000, I: 100 };
  if (rho > 0) {
    opts.rho = rho;
    opts.consistent = consistent;
  }
  const el = m.addElement(new CorotationalBeam2D(opts));
  return { m, n1, n2, el };
}

function withNodeState(
  model: any,
  states: Record<number, { disp?: number[]; vel?: number[]; accel?: number[] }>,
) {
  const j = JSON.parse(model.toJSON());
  for (const n of j.nodes) {
    const s = states[n.tag];
    if (!s) continue;
    if (s.disp) {
      n.disp = s.disp.slice();
      n.dispCommit = s.disp.slice();
    }
    if (s.vel) {
      n.vel = s.vel.slice();
      n.velCommit = s.vel.slice();
    }
    if (s.accel) {
      n.accel = s.accel.slice();
      n.accelCommit = s.accel.slice();
    }
    if (s.vel) {
      n.vel = s.vel.slice();
      n.velCommit = s.vel.slice();
    }
    if (s.accel) {
      n.accel = s.accel.slice();
      n.accelCommit = s.accel.slice();
    }
  }
  return Model.fromJSON(JSON.stringify(j));
}

function dense(n: number, coo: any): number[][] {
  const k = Array.from({ length: n }, () => new Array<number>(n).fill(0));
  for (let i = 0; i < coo.values.length; i++) k[coo.rowIndices[i]][coo.colIndices[i]] += coo.values[i];
  return k;
}

describe("M7-14 · CorotationalBeam2D golden 对拍 / 基本语义", () => {
  it("OpenSees 3.8 golden 7 协议（端力 2 级 / 端弯矩 90° / 斜梁 / 加卸载 / 两单元链 / 小变形）逐值一致", () => {
    const rtol: number = golden.tolerance.rtol;
    const atol: number = golden.tolerance.atol;
    const tol = Math.max(rtol, atol);
    let maxDiff = 0;
    let nSteps = 0;
    for (const p of golden.values.protocols) {
      const m = new Model({ ndm: 2, ndf: 3 });
      const nodes = p.coords.map((c: number[], k: number) => m.addNode(k + 1, ...c));
      p.fix.forEach((f: number[], k: number) => {
        const dofs = ["ux", "uy", "rz"].filter((_, d) => f[d] === 1);
        if (dofs.length > 0) nodes[k].fix(...dofs);
      });
      const els = p.elements.map(
        (e: any) =>
          m.addElement(new CorotationalBeam2D({ i: nodes[e.i - 1], j: nodes[e.j - 1], A: e.A, E: e.E, I: e.I })),
      );
      m.plainPattern().nodalLoad(nodes[p.loadNode - 1], { fx: p.load[0], fy: p.load[1], mz: p.load[2] });
      p.increments.forEach((dl: number, s: number) => {
        m.analysis("static", { integrator: new LoadControl({ stepSize: dl }), algorithm: newton() }).run(1);
        nSteps++;
        const want = p.steps[s];
        want.nodeDisp.forEach((wd: number[], ni: number) => {
          maxDiff = Math.max(maxDiff, closeVec(nodes[ni].disp(), wd, tol, `${p.name} step ${s} node ${ni + 1}`));
        });
        want.elements.forEach((we: any, ei: number) => {
          const el = els[ei];
          maxDiff = Math.max(maxDiff, closeVec(el.force(), we.eleForce, tol, `${p.name} s${s} el${ei + 1} force`));
          maxDiff = Math.max(
            maxDiff,
            closeVec(el.basicDeformation(), we.basicDeformation, tol, `${p.name} s${s} el${ei + 1} bd`),
          );
          maxDiff = Math.max(
            maxDiff,
            closeVec(el.basicForce(), we.basicForce, tol, `${p.name} s${s} el${ei + 1} bf`),
          );
        });
      });
      // 小变形协议：端力与线性解一致
      if (p.name === "small_deflection_limit") {
        const uy = p.steps[0].nodeDisp[1][1];
        close(uy, (-0.01 * 100 ** 3) / (3 * 30000 * 100), 1e-8, "small deflection linear limit");
      }
    }
    console.log(`JS golden: ${golden.values.protocols.length} protocols / ${nSteps} steps, max|diff| = ${maxDiff.toExponential(3)}`);
    expect(maxDiff).toBeLessThan(1e-8);
  });

  it("golden 一致质量 eigen + 小变形极限 vs ElasticBeamColumn2D", () => {
    for (const ev of golden.values.mass_eigen) {
      const { m } = buildCantilever(ev.rho, ev.consistent, 1, 2, ev.L);
      const before = m.toJSON();
      const eig = m.eigen(1);
      close(eig.eigenvalues[0], ev.lambda, golden.tolerance.rtol, "eigen lambda");
      close(eig.frequencies[0], Math.sqrt(ev.lambda), 1e-12, "eigen omega");
      expect(m.toJSON()).toBe(before);
      // 与 ElasticBeamColumn2D 同参数一致
      const ml = new Model({ ndm: 2, ndf: 3 });
      const a = ml.addNode(1, 0, 0), b = ml.addNode(2, ev.L, 0);
      a.fix("all");
      ml.addElement(new ElasticBeamColumn2D({ i: a, j: b, A: 10, E: 30000, I: 100, rho: ev.rho, consistent: ev.consistent }));
      close(ml.eigen(1).eigenvalues[0], eig.eigenvalues[0], 1e-12, "eigen vs linear beam");
    }
    // 小变形极限：tip force / moment / inclined / axial 与线性梁一致（≤1e-9）
    const cases: Array<[number[], number[], number[]]> = [
      [[0, 0], [100, 0], [0, -1e-5, 0]],
      [[0, 0], [100, 0], [0, 0, 1e-5]],
      [[0, 0], [60, 80], [1e-5, -2e-5, 1e-5]],
      [[0, 0], [100, 0], [1e-4, 0, 0]],
    ];
    let maxRel = 0;
    for (const [c1, c2, load] of cases) {
      const build = (corot: boolean) => {
        const m = new Model({ ndm: 2, ndf: 3 });
        const n1 = m.addNode(1, ...c1), n2 = m.addNode(2, ...c2);
        n1.fix("all");
        if (corot) m.addElement(new CorotationalBeam2D({ i: n1, j: n2, A: 10, E: 30000, I: 100 }));
        else m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 10, E: 30000, I: 100 }));
        m.plainPattern().nodalLoad(n2, { fx: load[0], fy: load[1], mz: load[2] });
        m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() }).run(1);
        return { m, n2 };
      };
      const A = build(true), B = build(false);
      const ua = A.n2.disp(), ub = B.n2.disp();
      for (let i = 0; i < 3; i++) {
        const rel = Math.abs(ua[i] - ub[i]) / Math.max(Math.abs(ub[i]), 1e-30);
        maxRel = Math.max(maxRel, rel);
        expect(Math.abs(ua[i] - ub[i]), `u[${i}]`).toBeLessThanOrEqual(1e-9 * Math.max(Math.abs(ub[i]), 1e-12));
      }
      closeVec(A.m.reactions(), Array.from(B.m.reactions()), 1e-9, "reactions");
      closeVec(A.m.element(1).basicForce(), Array.from(B.m.element(1).basicForce()), 1e-9, "basicForce");
      closeVec(A.m.element(1).basicDeformation(), Array.from(B.m.element(1).basicDeformation()), 1e-9, "basicDeformation");
      closeVec(A.m.element(1).force(), Array.from(B.m.element(1).force()), 1e-9, "force");
    }
    console.log(`JS small-deformation vs ElasticBeamColumn2D: max rel = ${maxRel.toExponential(3)}`);
  });

  it("刚体大平移 + 大转动（30°/90°/150°）内力 ≈ 0；直接 API m.addCorotBeam2d 与 element() 查询", () => {
    let worst = 0;
    for (const deg of [0, 30, 90, 150]) {
      const theta = (deg * Math.PI) / 180;
      const c = Math.cos(theta), s = Math.sin(theta);
      const L = 100;
      const { m } = buildCantilever();
      const tx = 3.5, ty = -7.25;
      const moved = withNodeState(m, {
        1: { disp: [tx, ty, theta] },
        2: { disp: [L * (c - 1) + tx, L * s + ty, theta] },
      });
      moved.systemMatrix(); // 触发 update，刷新缓存查询
      const el = moved.element(1);
      const bd = el.basicDeformation();
      const bf = el.basicForce();
      const f = el.force();
      const ax = el.axialForce();
      for (const v of [...bd, ...bf, ...f, ax]) worst = Math.max(worst, Math.abs(v));
      for (const v of bd) expect(Math.abs(v)).toBeLessThan(1e-12);
      for (const v of [...bf, ...f]) expect(Math.abs(v)).toBeLessThan(1e-8);
      expect(Math.abs(ax)).toBeLessThan(1e-8);
    }
    console.log(`JS rigid-body motion: max |force| = ${worst.toExponential(3)}`);

    // 直接 API：m.addCorotBeam2d(i, j, A, E, I, rho?, consistent?)
    const md = new Model({ ndm: 2, ndf: 3 });
    const a = md.addNode(1, 0, 0), b = md.addNode(2, 100, 0);
    a.fix("all");
    const el2 = md.addCorotBeam2d(a, b, 10, 30000, 100, 0.01, true);
    expect(el2.tag).toBe(1);
    md.plainPattern().nodalLoad(b, { fy: -50 });
    md.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() }).run(4);
    closeVec(b.disp(), golden.values.protocols[0].steps[3].nodeDisp[1], 1e-8, "addCorotBeam2d disp");
    const json = md.toJSON();
    expect(json).toContain('"type": "CorotationalBeam2D"');
    expect(json).toContain('"rho": 0.01');
    expect(json).toContain('"consistent": true');
    expect(el2.basicForce().length).toBe(3);
    expect(el2.basicDeformation().length).toBe(3);
    expect(el2.force().length).toBe(6);
    close(el2.axialForce(), el2.basicForce()[0], 1e-14, "axialForce == N");
  });

  it("初始弦靠近 ±π（179°/181°/−179°）刚体转动零内力；179° 倾角 Newton 加载与水平梁旋转等价", () => {
    const L = 100;
    const theta = 0.5;
    const ct = Math.cos(theta), st = Math.sin(theta);
    let worst = 0;
    for (const deg of [179, 181, -179]) {
      const a0 = (deg * Math.PI) / 180;
      const c0 = Math.cos(a0), s0 = Math.sin(a0);
      const x2 = L * c0, y2 = L * s0;
      const m = new Model({ ndm: 2, ndf: 3 });
      const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, x2, y2);
      n1.fix("all");
      m.addElement(new CorotationalBeam2D({ i: n1, j: n2, A: 10, E: 30000, I: 100 }));
      const tx = 3.5, ty = -7.25;
      const moved = withNodeState(m, {
        1: { disp: [tx, ty, theta] },
        2: { disp: [x2 * ct - y2 * st - x2 + tx, x2 * st + y2 * ct - y2 + ty, theta] },
      });
      moved.systemMatrix();
      const el = moved.element(1);
      const bd = el.basicDeformation();
      const bf = el.basicForce();
      const f = el.force();
      for (const v of [...bd, ...bf, ...f]) worst = Math.max(worst, Math.abs(v));
      for (const v of bd) expect(Math.abs(v)).toBeLessThan(1e-10);
      for (const v of [...bf, ...f]) expect(Math.abs(v)).toBeLessThan(1e-10);
    }
    console.log(`JS near-π chord rigid rotation (179/181/-179 deg): max |v| = ${worst.toExponential(3)}`);

    // 179° 初始弦 + 垂直弦端力 4 步 Newton：收敛且与水平梁刚体旋转等价
    const a0 = (179 * Math.PI) / 180;
    const c0 = Math.cos(a0), s0 = Math.sin(a0);
    const solve = (inclined: boolean) => {
      const m = new Model({ ndm: 2, ndf: 3 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = inclined ? m.addNode(2, L * c0, L * s0) : m.addNode(2, L, 0);
      n1.fix("all");
      m.addElement(new CorotationalBeam2D({ i: n1, j: n2, A: 10, E: 30000, I: 100 }));
      m.plainPattern().nodalLoad(n2, inclined ? { fx: 10 * s0, fy: -10 * c0 } : { fy: -10 });
      let residual = 0;
      const iters: number[] = [];
      for (let s = 0; s < 4; s++) {
        const r = m
          .analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() })
          .run(1);
        iters.push(...Array.from(r.iterations));
        residual = r.norms[0];
        expect(r.norms[0]).toBeLessThan(1e-10);
      }
      return { u: Array.from(n2.disp()), iters, residual };
    };
    const h = solve(false), inc = solve(true);
    const local = [c0 * inc.u[0] + s0 * inc.u[1], -s0 * inc.u[0] + c0 * inc.u[1], inc.u[2]];
    let maxInv = 0;
    for (let k = 0; k < 3; k++) {
      const d = Math.abs(local[k] - h.u[k]);
      maxInv = Math.max(maxInv, d);
      expect(d).toBeLessThanOrEqual(1e-7 * Math.max(Math.abs(h.u[k]), 1));
    }
    console.log(
      `JS 179° Newton 4 steps: rotations [${inc.iters.join(",")}], residual = ${inc.residual.toExponential(3)}, ` +
        `u_local = [${local.map((x) => x.toFixed(9)).join(", ")}], max|Δvs horizontal| = ${maxInv.toExponential(3)}`,
    );
  });

  it("切线 FD（Session.systemMatrix 与 ∂force/∂u 中心差分 ≤1e-6 相对）+ 对称", () => {
    const states: Array<{ d: number[]; A: number; E: number; I: number }> = [
      { d: [0.12, -0.35, 0.28, 0.31, -0.18, -0.42], A: 2, E: 1000, I: 0.5 },
      { d: [1.2, -0.8, 0.9, 3.5, 2.0, -1.3], A: 10, E: 30000, I: 100 },
    ];
    let maxRel = 0;
    for (const st of states) {
      const mk = (d: number[]) => {
        const m = new Model({ ndm: 2, ndf: 3 });
        const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 3, 4);
        m.addElement(new CorotationalBeam2D({ i: n1, j: n2, A: st.A, E: st.E, I: st.I }));
        return withNodeState(m, { 1: { disp: d.slice(0, 3) }, 2: { disp: d.slice(3) } });
      };
      const base = mk(st.d);
      const K = dense(6, base.systemMatrix());
      const f0 = base.element(1).force();
      expect(Array.from(f0).length).toBe(6);
      for (let r = 0; r < 6; r++)
        for (let c = 0; c < 6; c++)
          expect(Math.abs(K[r][c] - K[c][r])).toBeLessThanOrEqual(1e-8 * Math.max(Math.abs(K[r][c]), 1));
      const h = 1e-6;
      for (let col = 0; col < 6; col++) {
        const dp = st.d.slice(), dm = st.d.slice();
        dp[col] += h;
        dm[col] -= h;
        // 先 systemMatrix() 触发 update，force() 缓存才对应给定位移
        const mp = mk(dp);
        mp.systemMatrix();
        const fm = mk(dm);
        fm.systemMatrix();
        const fpp = mp.element(1).force();
        const fmm = fm.element(1).force();
        for (let row = 0; row < 6; row++) {
          const fd = (fpp[row] - fmm[row]) / (2 * h);
          const rel = Math.abs(fd - K[row][col]) / Math.max(Math.abs(K[row][col]), 1);
          maxRel = Math.max(maxRel, rel);
          expect(rel, `K[${row}][${col}]: ${K[row][col]} vs fd ${fd}`).toBeLessThanOrEqual(1e-6);
        }
      }
    }
    console.log(`JS tangent FD: max rel = ${maxRel.toExponential(3)}`);
  });
});

describe("M7-14 · 分析路径 / 质量时程 / recorder / 校验 / 快照", () => {
  it("静力：LoadControl 7 算法 / DC 6 算法 / ArcLength / MinUnbal / Linear 一步语义 + Newton 收敛/可逆", () => {
    // Linear：一次切线步 = 线性梁解
    const linBuild = (corot: boolean) => {
      const m = new Model({ ndm: 2, ndf: 3 });
      const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 100, 0);
      n1.fix("all");
      if (corot) m.addElement(new CorotationalBeam2D({ i: n1, j: n2, A: 10, E: 30000, I: 100 }));
      else m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 10, E: 30000, I: 100 }));
      m.plainPattern().nodalLoad(n2, { fy: -10 });
      m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() }).run(1);
      return { m, n2 };
    };
    const A = linBuild(true), B = linBuild(false);
    closeVec(A.n2.disp(), Array.from(B.n2.disp()), 1e-9, "Linear algorithm == linear beam");
    close(A.n2.disp()[1], (-10 * 100 ** 3) / (3 * 30000 * 100), 1e-12, "Linear one tangent step");

    // 非线性参考（4 步到 Fy=-10，Newton）
    const ref = buildCantilever();
    ref.m.plainPattern().nodalLoad(ref.n2, { fy: -10 });
    for (let s = 0; s < 4; s++) {
      ref.m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() }).run(1);
    }
    const uRef = Array.from(ref.n2.disp());
    for (const [name, alg] of nonlinearAlgs()) {
      const b = buildCantilever();
      b.m.plainPattern().nodalLoad(b.n2, { fy: -10 });
      b.m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: alg }).run(1);
      closeVec(b.n2.disp(), uRef, 1e-8, `LoadControl/${name}`);
    }
    // DC 6 非线性算法：控制 uy 分 3 步到 -1.5
    for (const [name, alg] of nonlinearAlgs()) {
      const b = buildCantilever();
      b.m.plainPattern().nodalLoad(b.n2, { fy: -10 });
      for (let s = 0; s < 3; s++) {
        b.m
          .analysis("static", { integrator: new DisplacementControl({ node: b.n2, dof: "uy", step: -0.5 }), algorithm: alg })
          .run(1);
      }
      close(b.n2.disp()[1], -1.5, 1e-9, `DC/${name}`);
    }
    // ArcLength（NewtonRaphson / ModifiedNewton）：平衡 f_int(node2) = −50λ
    for (const [name, alg] of [["NewtonRaphson", newton()], ["ModifiedNewton", new ModifiedNewton({ tol: 1e-10, maxIter: 120 })]] as const) {
      const b = buildCantilever();
      b.m.plainPattern().nodalLoad(b.n2, { fy: -50 });
      for (let s = 1; s <= 3; s++) {
        const ar = b.m.analysis("static", { integrator: new ArcLength({ step: 1 }), algorithm: alg });
        ar.run(1);
        const lam = ar.time;
        expect(lam).toBeGreaterThan(0);
        close(b.el.force()[4], -50 * lam, 1e-7, `ArcLength/${name} equilibrium`);
      }
    }
    // MinUnbalDispNorm
    const mu = buildCantilever();
    mu.m.plainPattern().nodalLoad(mu.n2, { fy: -50 });
    const muA = mu.m.analysis("static", {
      integrator: new MinUnbalDispNorm({ dlambda1: 0.05, Jd: 1, minLambda: 1e-5, maxLambda: 0.2 }),
      algorithm: newton(),
    });
    for (let s = 0; s < 3; s++) {
      muA.run(1);
      close(mu.el.force()[4], -50 * muA.time, 1e-7, "MinUnbal equilibrium");
    }
    expect(muA.time).toBeGreaterThan(0);

    // 大变形 Newton 收敛（8 步到 Fy=-400）+ 加卸载可逆
    const big = buildCantilever();
    big.m.plainPattern().nodalLoad(big.n2, { fy: -400 });
    let lastIter = 0;
    for (let s = 0; s < 8; s++) {
      const r = big.m
        .analysis("static", { integrator: new LoadControl({ stepSize: 0.125 }), algorithm: newton() })
        .run(1);
      lastIter = r.iterations[0];
      expect(r.iterations[0]).toBeLessThanOrEqual(6);
      expect(r.norms[0]).toBeLessThan(1e-10);
    }
    closeVec(big.n2.disp(), golden.values.protocols[1].steps[7].nodeDisp[1], 1e-7, "large deformation tip");
    console.log(`JS Newton large deformation: last step iterations = ${lastIter}`);

    const cyc = buildCantilever();
    cyc.m.plainPattern().nodalLoad(cyc.n2, { fy: -200 });
    for (let s = 0; s < 8; s++) cyc.m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() }).run(1);
    expect(cyc.n2.disp()[1]).toBeLessThan(-20);
    for (let s = 0; s < 8; s++) cyc.m.analysis("static", { integrator: new LoadControl({ stepSize: -0.25 }), algorithm: newton() }).run(1);
    for (const k of ["ux", "uy", "rz"]) close(cyc.n2.disp()[["ux", "uy", "rz"].indexOf(k)], 0, 1e-10, `unload residual ${k}`);
  });

  it("质量：rho/consistent 矩阵与线性梁一致；eigen 只读；时程 5 积分器 + 大变形 Newmark；modalDamping/responseSpectrum", () => {
    // 质量矩阵：与 ElasticBeamColumn2D 逐项一致（集中/一致）；rho=0 → 零
    for (const consistent of [false, true]) {
      const a = buildCantilever(0.01, consistent);
      const ml = new Model({ ndm: 2, ndf: 3 });
      const n1 = ml.addNode(1, 0, 0), n2 = ml.addNode(2, 100, 0);
      n1.fix("all");
      ml.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 10, E: 30000, I: 100, rho: 0.01, consistent }));
      const ka = dense(6, a.m.massMatrix());
      const kb = dense(6, ml.massMatrix());
      for (let r = 0; r < 6; r++) for (let c = 0; c < 6; c++) close(ka[r][c], kb[r][c], 1e-12, `M[${consistent}][${r}][${c}]`);
      close(a.m.eigen(2).eigenvalues[0], ml.eigen(2).eigenvalues[0], 1e-12, "eigen vs linear");
    }
    const zero = buildCantilever();
    const mz = zero.m.massMatrix();
    for (let i = 0; i < mz.values.length; i++) expect(mz.values[i]).toBe(0);

    // 轴向 SDOF 自由振动：一致质量 ω=30 / 集中质量 ω=sqrt(600)（5 积分器；含 ExplicitDifference）
    const omegaC = 30, omegaL = Math.sqrt(600);
    const cases: Array<[string, any, boolean, number, number, number]> = [
      ["Newmark", new Newmark(), true, 0.001, 600, 2e-3],
      ["HHT", new HHT({ alpha: 0.9 }), true, 0.001, 600, 5e-3],
      ["TRBDF2", new TRBDF2(), true, 0.001, 600, 5e-3],
      ["GeneralizedAlpha", new GeneralizedAlpha({ rhoInf: 1 }), true, 0.001, 600, 2e-3],
      ["ExplicitDifference", new ExplicitDifference(), false, 0.001, 440, 2e-3],
    ];
    for (const [name, integ, consistent, dt, steps, tol] of cases) {
      const m0 = new Model({ ndm: 2, ndf: 3 });
      const n1 = m0.addNode(1, 0, 0), n2 = m0.addNode(2, 100, 0);
      n1.fix("all");
      n2.fix("uy", "rz");
      m0.addElement(new CorotationalBeam2D({ i: n1, j: n2, A: 10, E: 30000, I: 100, rho: 0.01, consistent }));
      const w = consistent ? omegaC : omegaL;
      const m = withNodeState(m0, { 2: { disp: [1, 0, 0], vel: [0, 0, 0], accel: [-w * w, 0, 0] } });
      const nv = m.node(2);
      const a = m.analysis("transient", { dt, integrator: integ, algorithm: newton() });
      let maxErr = 0;
      for (let k = 1; k <= steps; k++) {
        a.run(1);
        maxErr = Math.max(maxErr, Math.abs(nv.disp()[0] - Math.cos(w * k * dt)));
      }
      console.log(`${name}: axial SDOF max err = ${maxErr.toExponential(3)}`);
      expect(maxErr, name).toBeLessThan(tol);
    }
    // 大变形 Newmark：初始 tip uy=-20；有界且与线性梁差异显著
    const big = (corot: boolean) => {
      const m = new Model({ ndm: 2, ndf: 3 });
      const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 100, 0);
      n1.fix("all");
      const opts: any = { i: n1, j: n2, A: 10, E: 30000, I: 100, rho: 0.01, consistent: true };
      m.addElement(corot ? new CorotationalBeam2D(opts) : new ElasticBeamColumn2D(opts));
      return withNodeState(m, { 2: { disp: [0, -20, 0] } });
    };
    const bc = big(true), bl = big(false);
    const nwc = new Newmark();
    const ac = bc.analysis("transient", { dt: 0.02, integrator: nwc, algorithm: newton() });
    const al = bl.analysis("transient", { dt: 0.02, integrator: new Newmark(), algorithm: newton() });
    let maxDiff = 0;
    for (let k = 0; k < 60; k++) {
      ac.run(1);
      al.run(1);
      const a = bc.node(2).disp()[1], b = bl.node(2).disp()[1];
      expect(Number.isFinite(a)).toBe(true);
      expect(Math.abs(a)).toBeLessThan(30);
      maxDiff = Math.max(maxDiff, Math.abs(a - b));
    }
    console.log(`large-deformation Newmark: max |nonlinear-linear| = ${maxDiff.toFixed(4)}`);
    expect(maxDiff).toBeGreaterThan(0.05);

    // modalDamping（ζ=0.2）与 responseSpectrum（direction=1, SRSS）
    const env = (damped: boolean) => {
      const b = buildCantilever(0.01, true);
      const m = withNodeState(b.m, { 2: { disp: [0, -1e-3, 0] } });
      if (damped) m.modalDamping({ ratios: [[0, 0.2]] });
      const n2 = m.node(2);
      const a = m.analysis("transient", { dt: 0.02, integrator: new Newmark(), algorithm: newton() });
      let e = 0;
      let time = 0;
      for (let k = 0; k < 240; k++) {
        a.run(1);
        time = a.time;
        if (time >= 3.5) e = Math.max(e, Math.abs(n2.disp()[1]));
      }
      return e;
    };
    const free = env(false), damp = env(true);
    expect(damp).toBeLessThan(0.5 * free);
    const rsM = buildCantilever(0.01, true).m;
    const rs = rsM.responseSpectrum({ spectrum: [[0.01, 1], [10, 1]], direction: 1, numModes: 2, combine: "SRSS" });
    expect(rs.numModes).toBe(2);
    expect(rs.combined.displacements.length).toBe(6);
    expect(rs.combined.displacements[4]).not.toBe(0);
    expect(rs.combined.baseShear).toBeGreaterThan(0);
  });

  it("recorder：basicForce / basicDeformation / axialForce + component；stress/badArgs、越界 badArgs", () => {
    const { m, n2, el } = buildCantilever();
    m.plainPattern().nodalLoad(n2, { fy: -50 });
    const rb0 = m.recorder({ element: el, field: "basicForce", component: 0 });
    const rb1 = m.recorder({ element: el, field: "basicForce", component: 1 });
    const rb2 = m.recorder({ element: el, field: "basicForce", component: 2 });
    const rd0 = m.recorder({ element: el, field: "basicDeformation", component: 0 });
    const rd1 = m.recorder({ element: el, field: "basicDeformation", component: 1 });
    const rd2 = m.recorder({ element: el, field: "basicDeformation", component: 2 });
    const rax = m.recorder({ element: el, field: "axialForce" });
    const envR = m.envelopeRecorder({ element: el, field: "axialForce" });
    for (let s = 1; s <= 4; s++) {
      m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() }).run(1);
      const bf = el.basicForce(), bd = el.basicDeformation(), ax = el.axialForce();
      expect(rb0.values()[s - 1]).toBe(bf[0]);
      expect(rb1.values()[s - 1]).toBe(bf[1]);
      expect(rb2.values()[s - 1]).toBe(bf[2]);
      expect(rd0.values()[s - 1]).toBe(bd[0]);
      expect(rd1.values()[s - 1]).toBe(bd[1]);
      expect(rd2.values()[s - 1]).toBe(bd[2]);
      expect(rax.values()[s - 1]).toBe(ax);
    }
    expect(el.axialForce()).toBeGreaterThan(1);
    close(envR.absMax(), el.axialForce(), 1e-12, "envelope axialForce");
    expect(envR.length).toBe(4);
    expectFeaError(() => m.recorder({ element: el, field: "stress" }), "badArgs", "stress");
    expectFeaError(() => m.recorder({ element: el, field: "strain" }), "badArgs", "strain");
    expectFeaError(() => m.recorder({ element: el, field: "sectionForce" }), "badArgs", "sectionForce");
    expectFeaError(() => m.recorder({ element: el, field: "basicForce", component: 3 }), "badArgs", "basicForce");
    expectFeaError(() => m.recorder({ element: el, field: "axialForce", component: 1 }), "badArgs", "axialForce");
    expectFeaError(() => el.stress(), "unimplemented", "stress");
    expectFeaError(() => el.strain(), "unimplemented", "strain");
  });

  it("校验错误：未知键 / 非 Node / A,E,I≤0 / NaN / rho<0 / i==j / 重合 / 维度不符；失败不改状态", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 100, 0), n3 = m.addNode(3, 0, 0);
    expectFeaError(() => new CorotationalBeam2D({ i: n1, j: n2, A: 1, E: 1, I: 1, bogus: 1 } as any), "badArgs", "unknown");
    expectFeaError(() => new CorotationalBeam2D({ i: n1, j: n2, E: 1, I: 1 } as any), "badArgs");
    expectFeaError(() => new CorotationalBeam2D({ i: n1, j: n2, A: 0, E: 1, I: 1 }), "badArgs");
    expectFeaError(() => new CorotationalBeam2D({ i: n1, j: n2, A: 1, E: -1, I: 1 }), "badArgs");
    expectFeaError(() => new CorotationalBeam2D({ i: n1, j: n2, A: 1, E: 1, I: 1, rho: -1 }), "badArgs");
    expectFeaError(() => new CorotationalBeam2D({ i: n1, j: n2, A: 1, E: NaN, I: 1 }), "nonFinite");
    expectFeaError(() => new CorotationalBeam2D({ i: n1, j: n2, A: 1, E: 1, I: 1, rho: NaN }), "nonFinite");
    expectFeaError(() => new CorotationalBeam2D({ i: n1, j: n2, A: 1, E: 1, I: 1, consistent: 1 } as any), "badArgs");
    expectFeaError(() => new CorotationalBeam2D({ i: 1 as any, j: n2, A: 1, E: 1, I: 1 }), "badArgs", "Node");
    expectFeaError(() => m.addElement(new CorotationalBeam2D({ i: n1, j: n1, A: 1, E: 1, I: 1 })), "badArgs");
    const before = m.toJSON();
    expectFeaError(() => m.addElement(new CorotationalBeam2D({ i: n1, j: n3, A: 1, E: 1, I: 1 })), "badArgs", "zero length");
    expectFeaError(() => m.addCorotBeam2d(n1, n3, 1, 1, 1), "badArgs", "zero length");
    expectFeaError(() => m.addCorotBeam2d(n1, n2, 0, 1, 1), "badArgs");
    expectFeaError(() => m.addCorotBeam2d(n1, n2, 1, Infinity, 1), "nonFinite");
    expectFeaError(() => m.addCorotBeam2d(n1, n2, 1, 1, 1, -0.1), "badArgs");
    expect(m.toJSON()).toBe(before);
    // 维度不符
    const m3 = new Model({ ndm: 3, ndf: 6 });
    const a3 = m3.addNode(1, 0, 0, 0), b3 = m3.addNode(2, 100, 0, 0);
    const j0 = m3.toJSON();
    expectFeaError(() => m3.addCorotBeam2d(a3, b3, 1, 1, 1), "badArgs");
    expectFeaError(() => m3.addElement(new CorotationalBeam2D({ i: a3, j: b3, A: 1, E: 1, I: 1 })), "badArgs");
    expect(m3.toJSON()).toBe(j0);
    const m2 = new Model({ ndm: 2, ndf: 2 });
    const p1 = m2.addNode(1, 0, 0), p2 = m2.addNode(2, 1, 0);
    expectFeaError(() => m2.addCorotBeam2d(p1, p2, 1, 1, 1), "badArgs");
    // 成功创建
    const el = m.addCorotBeam2d(n1, n2, 10, 30000, 100);
    expect(el.tag).toBe(1);
    expect(m.toJSON()).toContain('"type": "CorotationalBeam2D"');

    // 可选字段 null 视同缺省（get_prop 风格）：rho:null / consistent:null 与缺省逐字节一致
    const mNull = new Model({ ndm: 2, ndf: 3 });
    const aN = mNull.addNode(1, 0, 0), bN = mNull.addNode(2, 100, 0);
    aN.fix("all");
    const eNull = mNull.addCorotBeam2d(aN, bN, 10, 30000, 100, null as any, null as any);
    const mDef = new Model({ ndm: 2, ndf: 3 });
    const aD = mDef.addNode(1, 0, 0), bD = mDef.addNode(2, 100, 0);
    aD.fix("all");
    const eDef = mDef.addCorotBeam2d(aD, bD, 10, 30000, 100);
    expect(eNull.tag).toBe(eDef.tag);
    expect(mNull.toJSON()).toBe(mDef.toJSON());
    const eNullJson = JSON.parse(mNull.toJSON()).elements[0];
    expect(eNullJson.rho).toBe(0);
    expect(eNullJson.consistent).toBe(false);
    // 构造器直接传 null 同样视同缺省（new CorotationalBeam2D + addElement）
    const mNull2 = new Model({ ndm: 2, ndf: 3 });
    const aN2 = mNull2.addNode(1, 0, 0), bN2 = mNull2.addNode(2, 100, 0);
    aN2.fix("all");
    mNull2.addElement(
      new CorotationalBeam2D({ i: aN2, j: bN2, A: 10, E: 30000, I: 100, rho: null as any, consistent: null as any }),
    );
    expect(mNull2.toJSON()).toBe(mDef.toJSON());
    // 非数字字符串 / 负 rho / 布尔等仍 badArgs（非数字字符串不是 nonFinite）
    expectFeaError(() => new CorotationalBeam2D({ i: aN, j: bN, A: 10, E: 30000, I: 100, rho: "0.1" as any }), "badArgs", "rho");
    expectFeaError(() => new CorotationalBeam2D({ i: aN, j: bN, A: 10, E: 30000, I: 100, rho: true as any }), "badArgs", "rho");
    expectFeaError(() => new CorotationalBeam2D({ i: aN, j: bN, A: 10, E: 30000, I: 100, rho: -0.1 }), "badArgs", "rho");
    expectFeaError(() => new CorotationalBeam2D({ i: aN, j: bN, A: 10, E: 30000, I: 100, consistent: 1 as any }), "badArgs", "consistent");
    expectFeaError(() => new CorotationalBeam2D({ i: aN, j: bN, A: 10, E: 30000, I: 100, consistent: "true" as any }), "badArgs", "consistent");

    // 跨模型节点句柄：按 tag 解析（既有 M4-03 约定；目标模型存在同 tag 节点即接受）
    const ma = new Model({ ndm: 2, ndf: 3 });
    const a1 = ma.addNode(1, 0, 0), a2 = ma.addNode(2, 100, 0);
    const mb = new Model({ ndm: 2, ndf: 3 });
    const b1 = mb.addNode(1, 0, 0), b2 = mb.addNode(2, 100, 0);
    b1.fix("all");
    const crossA = mb.addCorotBeam2d(a1, a2, 10, 30000, 100);
    expect(crossA.tag).toBe(1);
    const crossJson = JSON.parse(mb.toJSON()).elements[0];
    expect(crossJson.i).toBe(1);
    expect(crossJson.j).toBe(2);
    const mc = new Model({ ndm: 2, ndf: 3 });
    const c1 = mc.addNode(1, 0, 0), c2 = mc.addNode(2, 100, 0);
    c1.fix("all");
    const crossB = mc.addElement(new CorotationalBeam2D({ i: b1, j: b2, A: 10, E: 30000, I: 100 }));
    expect(crossB.tag).toBe(1);
    expect(mc.toJSON()).toBe(mb.toJSON());
    // 目标模型缺该 tag → notFound（按 tag 解析）
    const md = new Model({ ndm: 2, ndf: 3 });
    md.addNode(1, 0, 0);
    expectFeaError(() => md.addCorotBeam2d(a1, a2, 10, 30000, 100), "notFound", "node");
  });

  it("快照：JSON/binary 往返、大变形多步中途恢复续算逐字节一致、旧快照兼容、畸形 badArgs", () => {
    const build = () => {
      const { m, n2 } = buildCantilever(0.01, true);
      m.plainPattern().nodalLoad(n2, { fy: -400 });
      return m;
    };
    const step = (m: any) =>
      m.analysis("static", { integrator: new LoadControl({ stepSize: 0.125 }), algorithm: newton() }).run(1);

    const cont = build();
    for (let s = 0; s < 8; s++) step(cont);

    const m = build();
    for (let s = 0; s < 4; s++) step(m);
    const json = m.toJSON();
    expect(json).toContain('"type": "CorotationalBeam2D"');
    const v = JSON.parse(json);
    const e = v.elements[0];
    expect(e.A).toBe(10);
    expect(e.E).toBe(30000);
    expect(e.I).toBe(100);
    expect(e.rho).toBe(0.01);
    expect(e.consistent).toBe(true);
    for (const key of ["basicDeformation", "basicForce", "forceGlobal", "cBasicDeformation", "cBasicForce", "cForceGlobal"]) {
      expect(Array.isArray(e.state[key]), key).toBe(true);
    }
    const rj = Model.fromJSON(json);
    const bytes = m.saveBinary();
    const rb = Model.loadBinary(bytes);
    expect(rj.toJSON()).toBe(json);
    expect(rb.toJSON()).toBe(json);
    expect(rb.saveBinary()).toEqual(bytes);
    for (let s = 0; s < 4; s++) {
      step(m);
      step(rj);
      step(rb);
    }
    const cj = cont.toJSON();
    expect(m.toJSON()).toBe(cj);
    expect(rj.toJSON()).toBe(cj);
    expect(rb.toJSON()).toBe(cj);
    expect(Array.from(rj.element(1).basicForce())).toEqual(Array.from(cont.element(1).basicForce()));
    expect(Array.from(rj.element(1).force())).toEqual(Array.from(cont.element(1).force()));
    expect(rj.element(1).axialForce()).toBe(cont.element(1).axialForce());

    // 旧快照（无 CorotationalBeam2D 记录）：普通线性梁模型往返不变
    const old = new Model({ ndm: 2, ndf: 3 });
    const o1 = old.addNode(1, 0, 0), o2 = old.addNode(2, 100, 0);
    o1.fix("all");
    old.addElement(new ElasticBeamColumn2D({ i: o1, j: o2, A: 10, E: 30000, I: 100 }));
    old.plainPattern().nodalLoad(o2, { fy: -1 });
    old.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() }).run(1);
    const oj = old.toJSON();
    expect(oj).not.toContain("CorotationalBeam2D");
    expect(Model.fromJSON(oj).toJSON()).toBe(oj);
    expect(Model.loadBinary(old.saveBinary()).toJSON()).toBe(oj);

    // 畸形 JSON
    const bad = (mut: (v: any) => void, code = "badArgs", part?: string) => {
      const v = JSON.parse(json);
      mut(v);
      expectFeaError(() => Model.fromJSON(JSON.stringify(v)), code, part);
    };
    bad((v) => (v.elements[0].type = "CorotationalBeam2DX"));
    bad((v) => delete v.elements[0].A);
    bad((v) => (v.elements[0].A = 0));
    bad((v) => (v.elements[0].E = -1));
    bad((v) => (v.elements[0].I = 0));
    bad((v) => delete v.elements[0].rho);
    bad((v) => (v.elements[0].rho = -0.01));
    bad((v) => (v.elements[0].consistent = "x"));
    bad((v) => delete v.elements[0].i);
    bad((v) => delete v.elements[0].j);
    bad((v) => (v.elements[0].j = 1));
    bad((v) => (v.elements[0].i = 99));
    bad((v) => (v.nodes[1].coords = [0, 0]));
    bad((v) => delete v.elements[0].state);
    bad((v) => delete v.elements[0].state.basicForce);
    bad((v) => (v.elements[0].state.basicDeformation = [0, 0]));
    bad((v) => (v.elements[0].state.forceGlobal = [0, 0, 0, 0, 0, 0, 0]));
    bad((v) => delete v.elements[0].state.cBasicForce);
    bad((v) => (v.elements[0].state.extra = 1));
    bad((v) => (v.elements[0].extra = 1));
    bad((v) => (v.elements[0].state.basicForce[0] = "NaN"));
  });
});
