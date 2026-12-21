// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-08 · 模态阻尼（按振型指定阻尼比 C = M Φ diag(2 ζ_i ω_i) Φᵀ M）。
// 覆盖：2-DOF 链解析（模态隔离 / 衰减率 / O(dt²)）；与 Rayleigh 2 参数等价（四隐式积分器 + GA rhoInf=0.8/1）；
// 四积分器（iterations/norms）；run(1) 循环 vs run(n)、dt 变化、t=0 重开；GA 首步 a0（v0≠0）与反力 C v；
// 互斥切换 / clearModalDamping；错误与 FeaError 码；ExplicitDifference 拒绝（run(0) 也校验）；快照拒绝与
// 清除后恢复；模型只读；d.ts 入口。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import {
  Model,
  Truss,
  Elastic,
  Steel01,
  Concrete01,
  Newmark,
  HHT,
  TRBDF2,
  GeneralizedAlpha,
  ExplicitDifference,
  Linear,
  NewtonRaphson,
  ConstantSeries,
  ElasticBeamColumn2D,
  ArcLength,
} from "fea.js";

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
  return err as Error;
}

const newton = (tol = 1e-10, maxIter = 30) => new NewtonRaphson({ tol, maxIter });

function maxAbsDiff(a: ArrayLike<number>, b: ArrayLike<number>) {
  expect(a.length).toBe(b.length);
  let m = 0;
  for (let i = 0; i < a.length; i++) m = Math.max(m, Math.abs(a[i] - b[i]));
  return m;
}

const K_SPRING = 100;

/** 2-DOF 串联弹簧-质量链：节点 1 全固；节点 2/3 仅 ux 自由、m=1；两根 Truss k=100（K=[[200,-100],[-100,100]], M=I）。 */
function buildChain2() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const nodes = [];
  for (let tag = 1; tag <= 3; tag++) nodes.push(m.addNode(tag, tag - 1, 0));
  nodes[0].fix("all");
  for (const n of nodes.slice(1)) {
    n.fix("uy");
    n.mass({ ux: 1 });
  }
  for (let i = 0; i < 2; i++) {
    m.addElement(new Truss({ i: nodes[i], j: nodes[i + 1], A: 1, material: new Elastic({ E: 100 }) }));
  }
  return { m, nodes };
}

/** 2-DOF 链解析：λ = 150 ∓ 50√5；ω = √λ；M-归一振型 φ_i = [1, 2 − λ_i/100] / norm。 */
function chain2Analytic(): { omega: [number, number]; phi: [[number, number], [number, number]] } {
  const s5 = Math.sqrt(5);
  const lambda: [number, number] = [150 - 50 * s5, 150 + 50 * s5];
  const omega: [number, number] = [Math.sqrt(lambda[0]), Math.sqrt(lambda[1])];
  const phi = ([0, 1] as (0 | 1)[]).map((i) => {
    const r = 2 - lambda[i] / K_SPRING;
    const n = Math.sqrt(1 + r * r);
    return [1 / n, r / n] as [number, number];
  });
  return { omega, phi: [phi[0], phi[1]] };
}

/** 经 toJSON/fromJSON 写自由 dof（节点 2/3 的 ux）初始 disp/vel/accel（须在 modalDamping 之前调用）。 */
function withFreeState(
  model: Model,
  u: [number, number],
  v: [number, number],
  a: [number, number],
): Model {
  const j = JSON.parse(model.toJSON());
  const rows: [number, number, number][] = [
    [u[0], v[0], a[0]],
    [u[1], v[1], a[1]],
  ];
  for (let k = 0; k < 2; k++) {
    const n = j.nodes.find((x: any) => x.tag === 2 + k);
    const [uu, vv, aa] = rows[k];
    n.disp[0] = uu;
    n.dispCommit[0] = uu;
    n.vel[0] = vv;
    n.velCommit[0] = vv;
    n.accel[0] = aa;
    n.accelCommit[0] = aa;
  }
  return Model.fromJSON(JSON.stringify(j));
}

const freeDisp = (m: Model) => [m.node(2).disp()[0], m.node(3).disp()[0]] as [number, number];
const freeVel = (m: Model) => [m.node(2).vel()[0], m.node(3).vel()[0]] as [number, number];
const freeAccel = (m: Model) => [m.node(2).accel()[0], m.node(3).accel()[0]] as [number, number];

/** 解析自由振动（纯模态 q0，v0 = 0）：q_i(t) = e^{−ζ_i ω_i t} q0_i [cos ω_di t + (ζ_i ω_i/ω_di) sin ω_di t]。 */
function analyticFree(
  omega: [number, number],
  phi: [[number, number], [number, number]],
  zeta: [number, number],
  q0: [number, number],
  t: number,
): [number, number] {
  const u: [number, number] = [0, 0];
  for (let i = 0; i < 2; i++) {
    const wd = omega[i] * Math.sqrt(1 - zeta[i] * zeta[i]);
    const q =
      Math.exp(-zeta[i] * omega[i] * t) *
      q0[i] *
      (Math.cos(wd * t) + ((zeta[i] * omega[i]) / wd) * Math.sin(wd * t));
    for (let j = 0; j < 2; j++) u[j] += phi[i][j] * q;
  }
  return u;
}

type M2 = [[number, number], [number, number]];
const mmul = (a: M2, x: number[]) => [
  a[0][0] * x[0] + a[0][1] * x[1],
  a[1][0] * x[0] + a[1][1] * x[1],
];
function msolve(a: M2, b: number[]): [number, number] {
  const det = a[0][0] * a[1][1] - a[0][1] * a[1][0];
  return [(b[0] * a[1][1] - a[0][1] * b[1]) / det, (a[0][0] * b[1] - b[0] * a[1][0]) / det];
}

/** C_modal = Σ 2 ζ_i ω_i φ_i φ_iᵀ（M = I）。 */
function chain2ModalC(
  omega: [number, number],
  phi: [[number, number], [number, number]],
  zeta: [number, number],
): M2 {
  const c: M2 = [
    [0, 0],
    [0, 0],
  ];
  for (let i = 0; i < 2; i++) {
    const ck = 2 * zeta[i] * omega[i];
    for (let a = 0; a < 2; a++) for (let b = 0; b < 2; b++) c[a][b] += ck * phi[i][a] * phi[i][b];
  }
  return c;
}

/** 等价 Rayleigh 系数：ζ_i = αM/(2ω_i) + βK ω_i/2（i = 1,2）。 */
function rayleighFor(omega: [number, number], zeta: [number, number]): [number, number] {
  const [w1, w2] = omega;
  const alpha = (2 * w1 * w2 * (zeta[0] * w2 - zeta[1] * w1)) / (w2 * w2 - w1 * w1);
  const beta = (2 * (zeta[1] * w2 - zeta[0] * w1)) / (w2 * w2 - w1 * w1);
  return [alpha, beta];
}

/** 独立 2×2 GA 线性参考单步（加权方程 + Newmark 运动学；M = I）。 */
function gaRefStep2(
  ga: any,
  u: number[],
  v: number[],
  a: number[],
  dt: number,
  k: M2,
  c: M2,
  pn: number[],
  pn1: number[],
): [number[], number[], number[]] {
  const { alphaM: am, alphaF: af, gamma, beta } = ga;
  const a0 = 1 / (beta * dt * dt);
  const a1 = gamma / (beta * dt);
  const a2 = 1 / (beta * dt);
  const a3 = 1 / (2 * beta) - 1;
  const cv = 1 - gamma / beta;
  const ca = dt * (1 - gamma / (2 * beta));
  const wm = 1 - am;
  const wf = 1 - af;
  const keff: M2 = [
    [wf * k[0][0] + wf * a1 * c[0][0] + wm * a0, wf * k[0][1] + wf * a1 * c[0][1]],
    [wf * k[1][0] + wf * a1 * c[1][0], wf * k[1][1] + wf * a1 * c[1][1] + wm * a0],
  ];
  const constM = [
    wm * (-a0 * u[0] - a2 * v[0] - a3 * a[0]) + am * a[0],
    wm * (-a0 * u[1] - a2 * v[1] - a3 * a[1]) + am * a[1],
  ];
  const velConst = [-a1 * u[0] + cv * v[0] + ca * a[0], -a1 * u[1] + cv * v[1] + ca * a[1]];
  const cConst = mmul(c, velConst);
  const cv0 = mmul(c, v);
  const ku = mmul(k, u);
  const rhs = [0, 1].map((i) => wf * pn1[i] + af * pn[i] - (constM[i] + wf * cConst[i] + af * cv0[i] + af * ku[i]));
  const un = msolve(keff, rhs);
  const an = [
    a0 * (un[0] - u[0]) - a2 * v[0] - a3 * a[0],
    a0 * (un[1] - u[1]) - a2 * v[1] - a3 * a[1],
  ];
  const vn = [
    a1 * (un[0] - u[0]) + cv * v[0] + ca * a[0],
    a1 * (un[1] - u[1]) + cv * v[1] + ca * a[1],
  ];
  return [un, vn, an];
}

describe("M7-08 · modalDamping (C = M Φ diag(2 ζ_i ω_i) Φᵀ M)", () => {
  it("2-DOF analytic free vibration: modal isolation, decay envelope, O(dt²) convergence", () => {
    const { omega, phi } = chain2Analytic();
    const zeta: [number, number] = [0.05, 0.02];
    // eigen 与解析振型一致（M-归一、最大幅值取正）
    {
      const { m } = buildChain2();
      const e = m.eigen(2);
      for (let i = 0; i < 2; i++) {
        expect(Math.abs(e.modeShapes[i][2] - phi[i][0])).toBeLessThan(1e-12);
        expect(Math.abs(e.modeShapes[i][4] - phi[i][1])).toBeLessThan(1e-12);
      }
      m.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
      // 设置后 eigen 仍可用且结果不变
      const e2 = m.eigen(2);
      expect(e2.eigenvalues).toEqual(e.eigenvalues);
    }
    // 模态隔离：初始位移 = A·φ_mode（一致初始加速度 a0 = −ω_mode²·u0）
    const A = 1;
    for (const [mode, zetaHere] of [
      [0, [zeta[0], 0.37]],
      [1, [0.37, zeta[1]]],
    ] as [number, [number, number]][]) {
      const u0: [number, number] = [A * phi[mode][0], A * phi[mode][1]];
      const lam = omega[mode] * omega[mode];
      let m = withFreeState(buildChain2().m, u0, [0, 0], [-lam * u0[0], -lam * u0[1]]);
      m.modalDamping({ ratios: [[0, zetaHere[0]], [1, zetaHere[1]]] });
      const q0: [number, number] = mode === 0 ? [A, 0] : [0, A];
      const dt = 0.002;
      const steps = 1000; // t = 2.0
      let maxErr = 0;
      let maxOther = 0;
      let iters: number[] = [];
      for (let k = 0; k < steps; k++) {
        const r = m
          .analysis("transient", { dt, integrator: new Newmark(), algorithm: new Linear() })
          .run(1);
        iters.push(...Array.from(r.iterations));
        const t = (k + 1) * dt;
        const u = freeDisp(m);
        const ex = analyticFree(omega, phi, zetaHere, q0, t);
        maxErr = Math.max(maxErr, Math.abs(u[0] - ex[0]), Math.abs(u[1] - ex[1]));
        const other = 1 - mode;
        maxOther = Math.max(maxOther, Math.abs(phi[other][0] * u[0] + phi[other][1] * u[1]));
      }
      expect(iters.length).toBe(steps);
      expect(iters.every((x) => x === 1)).toBe(true);
      // mode 0（ω1=6.18）误差 ~7e-5；mode 1（ω2=16.18）~1.2e-3（Newmark 平均加速度 O(dt²)）
      expect(maxErr, `mode ${mode} analytic error ${maxErr}`).toBeLessThan(4e-3);
      expect(maxOther, `mode ${mode} other modal coordinate`).toBeLessThan(1e-10);
      // 衰减包络：|q_mode(T)| ≤ A·e^{−ζωT}·1.05
      const qEnd = phi[mode][0] * freeDisp(m)[0] + phi[mode][1] * freeDisp(m)[1];
      const env = A * Math.exp(-zetaHere[mode] * omega[mode] * 2.0);
      expect(Math.abs(qEnd)).toBeLessThanOrEqual(env * 1.05 + 1e-9);
    }
    // O(dt²) 收敛（t_end = 1.0）：dt 减半误差 ≈ 1/4
    const lam0 = omega[0] * omega[0];
    const u0: [number, number] = [phi[0][0], phi[0][1]];
    const q0: [number, number] = [1, 0];
    let prev = 0;
    const errs: number[] = [];
    for (const dt of [0.004, 0.002, 0.001]) {
      let m = withFreeState(buildChain2().m, u0, [0, 0], [-lam0 * u0[0], -lam0 * u0[1]]);
      m.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
      const n = Math.round(1.0 / dt);
      let maxErr = 0;
      for (let k = 0; k < n; k++) {
        m.analysis("transient", { dt, integrator: new Newmark(), algorithm: new Linear() }).run(1);
        const ex = analyticFree(omega, phi, zeta, q0, (k + 1) * dt);
        const u = freeDisp(m);
        maxErr = Math.max(maxErr, Math.abs(u[0] - ex[0]), Math.abs(u[1] - ex[1]));
      }
      if (prev > 0) {
        const ratio = prev / maxErr;
        expect(ratio, `dt=${dt} ratio ${ratio}`).toBeGreaterThan(3.9);
        expect(ratio).toBeLessThan(4.1);
      }
      prev = maxErr;
      errs.push(maxErr);
    }
    expect(errs[2]).toBeLessThan(errs[0]);
  });

  it("matches equivalent Rayleigh (αM, βK) for Newmark / HHT / TRBDF2 / GeneralizedAlpha", () => {
    const { omega } = chain2Analytic();
    const zeta: [number, number] = [0.05, 0.02];
    const [alphaM, betaK] = rayleighFor(omega, zeta);
    for (let i = 0; i < 2; i++) {
      const z = alphaM / (2 * omega[i]) + (betaK * omega[i]) / 2;
      expect(Math.abs(z - zeta[i])).toBeLessThan(1e-12);
    }
    const u0: [number, number] = [0.3, -0.2];
    const v0: [number, number] = [0.1, 0.05]; // 非零初速度（覆盖 HHT/GA 加权速度与 TRBDF2 速度项）
    const dt = 0.01;
    const steps = 60;
    const integrators: [string, any][] = [
      ["Newmark", new Newmark()],
      ["HHT(0.9)", new HHT({ alpha: 0.9 })],
      ["HHT(1.0)", new HHT({ alpha: 1.0 })],
      ["TRBDF2", new TRBDF2()],
      ["GA(rhoInf=0.8)", new GeneralizedAlpha({ rhoInf: 0.8 })],
      ["GA(rhoInf=1.0)", new GeneralizedAlpha({ rhoInf: 1.0 })],
    ];
    for (const [name, integ] of integrators) {
      const a = withFreeState(buildChain2().m, u0, v0, [0, 0]);
      a.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
      const b = withFreeState(buildChain2().m, u0, v0, [0, 0]);
      b.rayleigh({ alphaM, betaK });
      let maxD = 0;
      for (let k = 0; k < steps; k++) {
        const sa = a.analysis("transient", { dt, integrator: integ, algorithm: new Linear() }).run(1);
        const sb = b.analysis("transient", { dt, integrator: integ, algorithm: new Linear() }).run(1);
        expect(Array.from(sa.iterations), `${name} iterations`).toEqual(Array.from(sb.iterations));
        maxD = Math.max(
          maxD,
          maxAbsDiff(freeDisp(a), freeDisp(b)),
          maxAbsDiff(freeVel(a), freeVel(b)),
          maxAbsDiff(freeAccel(a), freeAccel(b)),
        );
        // 自由 dof 反力（≈0 残差）也一致；固定 dof 反力口径不同（Rayleigh βK·K v 全 dof 行非零，
        // 模态 C 按自由 dof 子空间在固定 dof 行为 0）→ 不比较
        const ra = a.reactions();
        const rb = b.reactions();
        maxD = Math.max(maxD, Math.abs(ra[2] - rb[2]), Math.abs(ra[4] - rb[4]));
      }
      expect(maxD, `${name}: modal vs Rayleigh-equivalent max diff ${maxD}`).toBeLessThanOrEqual(1e-9);
      // 阻尼真实生效：末态与无阻尼明显不同
      const c = withFreeState(buildChain2().m, u0, v0, [0, 0]);
      for (let k = 0; k < steps; k++) {
        c.analysis("transient", { dt, integrator: integ, algorithm: new Linear() }).run(1);
      }
      expect(maxAbsDiff(freeDisp(a), freeDisp(c)), `${name}: damping must matter`).toBeGreaterThan(1e-3);
    }
  });

  it("four implicit integrators: decay vs analytic, iterations/norms sane", () => {
    const { omega, phi } = chain2Analytic();
    const zeta: [number, number] = [0.06, 0.03];
    const lam = omega[0] * omega[0];
    const u0: [number, number] = [phi[0][0], phi[0][1]];
    const q0: [number, number] = [1, 0];
    const dt = 0.002;
    const steps = 1000; // t = 2.0
    const integrators: [string, any][] = [
      ["Newmark", new Newmark()],
      ["HHT(0.9)", new HHT({ alpha: 0.9 })],
      ["TRBDF2", new TRBDF2()],
      ["GA(rhoInf=0.8)", new GeneralizedAlpha({ rhoInf: 0.8 })],
    ];
    for (const [name, integ] of integrators) {
      let m = withFreeState(buildChain2().m, u0, [0, 0], [-lam * u0[0], -lam * u0[1]]);
      m.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
      let maxErr = 0;
      let maxIt = 0;
      let maxNorm = 0;
      let count = 0;
      for (let k = 0; k < steps; k++) {
        const r = m.analysis("transient", { dt, integrator: integ, algorithm: newton() }).run(1);
        const its = Array.from(r.iterations);
        const norms = Array.from(r.norms);
        expect(its.length).toBe(1);
        expect(norms.length).toBe(1);
        maxIt = Math.max(maxIt, its[0]);
        maxNorm = Math.max(maxNorm, Math.abs(norms[0]));
        count++;
        const ex = analyticFree(omega, phi, zeta, q0, (k + 1) * dt);
        const u = freeDisp(m);
        maxErr = Math.max(maxErr, Math.abs(u[0] - ex[0]), Math.abs(u[1] - ex[1]));
      }
      expect(count).toBe(steps);
      expect(maxIt, `${name} iterations`).toBeGreaterThanOrEqual(1);
      expect(maxIt, `${name} iterations`).toBeLessThanOrEqual(8);
      expect(maxNorm, `${name} norms`).toBeLessThan(1e-8);
      expect(maxErr, `${name} analytic error ${maxErr}`).toBeLessThan(3e-3);
      // 模态隔离 + 衰减包络
      const u = freeDisp(m);
      const q1 = phi[0][0] * u[0] + phi[0][1] * u[1];
      const q2 = phi[1][0] * u[0] + phi[1][1] * u[1];
      expect(Math.abs(q1)).toBeLessThanOrEqual(Math.exp(-zeta[0] * omega[0] * 2.0) * 1.1 + 1e-9);
      expect(Math.abs(q2)).toBeLessThan(1e-9);
    }
  });

  it("run(1) loop == run(n); dt change and time=0 reopen keep modal damping", () => {
    const zeta: [number, number] = [0.05, 0.02];
    const u0: [number, number] = [0.25, 0.1];
    const v0: [number, number] = [-0.05, 0.08];
    const dt = 0.01;
    const steps = 8;
    const integrators: [string, any][] = [
      ["Newmark", new Newmark()],
      ["HHT(0.9)", new HHT({ alpha: 0.9 })],
      ["TRBDF2", new TRBDF2()],
      ["GA(rhoInf=0.8)", new GeneralizedAlpha({ rhoInf: 0.8 })],
    ];
    for (const [name, integ] of integrators) {
      const mk = () => {
        const m = withFreeState(buildChain2().m, u0, v0, [0, 0]);
        m.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
        return m;
      };
      const a = mk();
      const ra = a.analysis("transient", { dt, integrator: integ, algorithm: newton() }).run(steps);
      expect(ra.steps).toBe(steps);
      const b = mk();
      for (let k = 0; k < steps; k++) {
        const r = b.analysis("transient", { dt, integrator: integ, algorithm: newton() }).run(1);
        expect(r.steps).toBe(1);
      }
      const d = Math.max(
        maxAbsDiff(freeDisp(a), freeDisp(b)),
        maxAbsDiff(freeVel(a), freeVel(b)),
        maxAbsDiff(freeAccel(a), freeAccel(b)),
        maxAbsDiff(a.reactions(), b.reactions()),
      );
      expect(d, `${name}: run(1)×${steps} vs run(${steps}) diff ${d}`).toBe(0);
      expect(a.analysis("transient", { dt, integrator: integ }).time).toBeCloseTo(b.analysis("transient", { dt, integrator: integ }).time, 12);

      // dt 变化 + t=0 重开
      const c = mk();
      c.analysis("transient", { dt: 0.02, integrator: integ, algorithm: newton() }).run(2);
      c.analysis("transient", { dt: 0.01, integrator: integ, algorithm: newton() }).run(2);
      expect(c.analysis("transient", { dt: 0.01, integrator: integ }).time).toBeCloseTo(0.06, 12);
      expect(freeDisp(c).every((x) => Number.isFinite(x))).toBe(true);
      c.setTime(0);
      const r3 = c.analysis("transient", { dt: 0.02, integrator: integ, algorithm: newton() }).run(1);
      expect(r3.steps).toBe(1);
      expect(c.analysis("transient", { dt: 0.02, integrator: integ }).time).toBeCloseTo(0.02, 12);
      expect(freeDisp(c).every((x) => Number.isFinite(x))).toBe(true);
    }
  });

  it("GA first-step a0 includes C·v0 (v0≠0); reactions include C·v", () => {
    const { omega, phi } = chain2Analytic();
    const zeta: [number, number] = [0.05, 0.02];
    const k: M2 = [
      [2 * K_SPRING, -K_SPRING],
      [-K_SPRING, K_SPRING],
    ];
    const cModal = chain2ModalC(omega, phi, zeta);
    const [alphaM, betaK] = rayleighFor(omega, zeta);
    const dt = 0.01;
    const ga = new GeneralizedAlpha({ rhoInf: 0.8 });
    const p0: [number, number] = [0.2, -0.1];
    const u0: [number, number] = [0, 0];
    const v0: [number, number] = [0.3, -0.2];
    const mk = (mode: "modal" | "rayleigh" | "none") => {
      let m = withFreeState(buildChain2().m, u0, v0, [0, 0]);
      const pat = m.plainPattern(new ConstantSeries({ factor: 1 }));
      pat.nodalLoad(m.node(2), { fx: p0[0] });
      pat.nodalLoad(m.node(3), { fx: p0[1] });
      if (mode === "modal") m.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
      if (mode === "rayleigh") m.rayleigh({ alphaM, betaK });
      return m;
    };
    const m = mk("modal");
    m.analysis("transient", { dt, integrator: ga, algorithm: new Linear() }).run(1);
    // 独立参考：a0 = P0 − C v0（u0 = 0、M = I）
    const cv0 = mmul(cModal, v0);
    const a0 = [p0[0] - cv0[0], p0[1] - cv0[1]];
    const [un, vn, an] = gaRefStep2(ga, u0, v0, a0, dt, k, cModal, p0, p0);
    expect(maxAbsDiff(freeDisp(m), un)).toBeLessThan(1e-12);
    expect(maxAbsDiff(freeVel(m), vn)).toBeLessThan(1e-12);
    expect(maxAbsDiff(freeAccel(m), an)).toBeLessThan(1e-12);
    // 若 a0 不含 C v0 → 首步 a1 明显不同（证明 a0 的阻尼项生效）
    const [, , an2] = gaRefStep2(ga, u0, v0, p0, dt, k, cModal, p0, p0);
    expect(maxAbsDiff(an, an2)).toBeGreaterThan(1e-2);
    // 等价 Rayleigh GA 首步一致
    const r = mk("rayleigh");
    r.analysis("transient", { dt, integrator: ga, algorithm: new Linear() }).run(1);
    const dRay = Math.max(
      maxAbsDiff(freeDisp(m), freeDisp(r)),
      maxAbsDiff(freeVel(m), freeVel(r)),
      maxAbsDiff(freeAccel(m), freeAccel(r)),
    );
    expect(dRay).toBeLessThanOrEqual(1e-9);

    // 反力含 C v：2-DOF 自由振动（无外力）40 步，自由 dof 反力 = K u + M a + C v − P ≈ 0 且与解析 C 一致
    const zeta2: [number, number] = [0.06, 0.02];
    const c2 = chain2ModalC(omega, phi, zeta2);
    const lam0 = omega[0] * omega[0];
    let f = withFreeState(
      buildChain2().m,
      [phi[0][0], phi[0][1]],
      [0, 0],
      [-lam0 * phi[0][0], -lam0 * phi[0][1]],
    );
    f.modalDamping({ ratios: [[0, zeta2[0]], [1, zeta2[1]]] });
    let maxRes = 0;
    let maxCv = 0;
    for (let step = 0; step < 40; step++) {
      f.analysis("transient", { dt: 0.002, integrator: new Newmark(), algorithm: newton() }).run(1);
      const u = freeDisp(f);
      const v = freeVel(f);
      const a = freeAccel(f);
      const ku = mmul(k, u);
      const cv = mmul(c2, v);
      const res = [ku[0] + a[0] + cv[0], ku[1] + a[1] + cv[1]];
      const rAll = f.reactions();
      maxRes = Math.max(maxRes, Math.abs(res[0] - rAll[2]), Math.abs(res[1] - rAll[4]));
      maxCv = Math.max(maxCv, Math.abs(cv[0]), Math.abs(cv[1]));
    }
    expect(maxRes, `free-dof reaction residual ${maxRes}`).toBeLessThan(1e-8);
    expect(maxCv, `C v magnitude ${maxCv}`).toBeGreaterThan(1e-3);
    expect(Math.abs(f.reactions()[0])).toBeGreaterThan(1e-3); // 固定端反力（惯性力传入基础）
  });

  it("mutual exclusion with rayleigh, clearModalDamping, and zeta=0 / ζ∈[0,1) rules", () => {
    const zeta: [number, number] = [0.05, 0.02];
    const dt = 0.01;
    const steps = 20;
    const runAll = (m: Model, integ: any) => {
      m.analysis("transient", { dt, integrator: integ, algorithm: new Linear() }).run(steps);
    };
    // 先 rayleigh（αM=0.5 重阻尼）再 modalDamping → 只保留模态阻尼（与纯模态模型逐位一致）
    const pure = withFreeState(buildChain2().m, [0.2, -0.1], [0.05, 0.02], [0, 0]);
    pure.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
    runAll(pure, new Newmark());
    const mixed = withFreeState(buildChain2().m, [0.2, -0.1], [0.05, 0.02], [0, 0]);
    mixed.rayleigh({ alphaM: 0.5 });
    mixed.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
    runAll(mixed, new Newmark());
    expect(maxAbsDiff(freeDisp(pure), freeDisp(mixed))).toBe(0);
    expect(maxAbsDiff(freeVel(pure), freeVel(mixed))).toBe(0);
    // 反之：modalDamping 后 rayleigh → 只保留 Rayleigh（与纯 Rayleigh 模型逐位一致）
    const pureRay = withFreeState(buildChain2().m, [0.2, -0.1], [0.05, 0.02], [0, 0]);
    pureRay.rayleigh({ alphaM: 0.5 });
    runAll(pureRay, new Newmark());
    const mixed2 = withFreeState(buildChain2().m, [0.2, -0.1], [0.05, 0.02], [0, 0]);
    mixed2.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
    mixed2.rayleigh({ alphaM: 0.5 });
    runAll(mixed2, new Newmark());
    expect(maxAbsDiff(freeDisp(pureRay), freeDisp(mixed2))).toBe(0);
    // 无阻尼模型 vs clearModalDamping 后 → 逐位一致（回到默认无阻尼）
    const undamped = withFreeState(buildChain2().m, [0.2, -0.1], [0.05, 0.02], [0, 0]);
    runAll(undamped, new Newmark());
    const cleared = withFreeState(buildChain2().m, [0.2, -0.1], [0.05, 0.02], [0, 0]);
    cleared.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
    cleared.clearModalDamping();
    cleared.clearModalDamping(); // 幂等
    runAll(cleared, new Newmark());
    expect(maxAbsDiff(freeDisp(undamped), freeDisp(cleared))).toBe(0);
    // ζ = 0 允许（无阻尼）；ζ = 0.99 允许；mode 1 单独允许（n_free = 2）
    const z0 = withFreeState(buildChain2().m, [0.2, -0.1], [0.05, 0.02], [0, 0]);
    z0.modalDamping({ ratios: [[0, 0], [1, 0]] });
    runAll(z0, new Newmark());
    expect(maxAbsDiff(freeDisp(undamped), freeDisp(z0))).toBe(0);
    const { m } = buildChain2();
    m.modalDamping({ ratios: [[1, 0.99]] });
    m.modalDamping({ ratios: [[1, 0.0]] });
    // 设置 modal 时清空 Rayleigh 的 K0/Kc 缓存语义：先 rayleigh({betaKinit}) 运行，再 modalDamping，快照仍拒绝
    const b = withFreeState(buildChain2().m, [0.1, 0], [0, 0], [0, 0]);
    b.rayleigh({ betaKinit: 0.01, betaKcomm: 0.01 });
    b.analysis("transient", { dt, integrator: new Newmark(), algorithm: new Linear() }).run(2);
    b.modalDamping({ ratios: [[0, 0.05]] });
    expectFeaError(() => b.toJSON(), "unimplemented");
    b.clearModalDamping();
    expect(() => b.toJSON()).not.toThrow();
  });

  it("validation errors: FeaError codes (badArgs / nonFinite / unimplemented)", () => {
    const { m } = buildChain2();
    // 选项对象契约
    for (const bad of [undefined, null, 5, "x", [], true]) {
      expectFeaError(() => m.modalDamping(bad as any), "badArgs");
    }
    expectFeaError(() => m.modalDamping({} as any), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: null } as any), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: undefined } as any), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: 1 } as any), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [] }), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [[0]] } as any), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [[0, 0.05, 0.1]] } as any), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [0, 0.05] } as any), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [[0, 0.05]], foo: 1 } as any), "badArgs");
    // mode 索引
    expectFeaError(() => m.modalDamping({ ratios: [["0", 0.05]] as any }), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [[0.5, 0.05]] }), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [[-1, 0.05]] }), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [[NaN, 0.05]] }), "nonFinite");
    expectFeaError(() => m.modalDamping({ ratios: [[Infinity, 0.05]] }), "nonFinite");
    expectFeaError(() => m.modalDamping({ ratios: [[2, 0.05]] }), "badArgs"); // 越界（n_free = 2）
    // ζ
    expectFeaError(() => m.modalDamping({ ratios: [[0, "0.05"]] as any }), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [[0, -0.01]] }), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [[0, 1]] }), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [[1, 1.5]] }), "badArgs");
    expectFeaError(() => m.modalDamping({ ratios: [[0, NaN]] }), "nonFinite");
    expectFeaError(() => m.modalDamping({ ratios: [[0, Infinity]] }), "nonFinite");
    // 重复 mode
    {
      const e = expectFeaError(() => m.modalDamping({ ratios: [[0, 0.05], [0, 0.02]] }), "badArgs");
      expect(e.message).toContain("duplicate");
    }
    expectFeaError(() => m.modalDamping({ ratios: [[0.05, 0.05]] as any }), "badArgs");
    // 校验失败不改变状态：模型仍无 modal 阻尼、快照正常
    expect(() => m.toJSON()).not.toThrow();
    // 无自由 dof（全固定）
    {
      const f = new Model({ ndm: 2, ndf: 2 });
      const n = f.addNode(1, 0, 0);
      n.fix("all");
      const e = expectFeaError(() => f.modalDamping({ ratios: [[0, 0.05]] }), "badArgs");
      expect(e.message).toContain("no free dofs");
    }
    // 机构 / 未约束刚体模态 → K 奇异 badArgs
    {
      const mech = new Model({ ndm: 2, ndf: 2 });
      const a = mech.addNode(1, 0, 0);
      const b = mech.addNode(2, 1, 0);
      b.mass({ ux: 1 });
      mech.addElement(new Truss({ i: a, j: b, A: 1, material: new Elastic({ E: 100 }) }));
      const e = expectFeaError(() => mech.modalDamping({ ratios: [[0, 0.05]] }), "badArgs");
      expect(e.message).toContain("not positive definite");
    }
    // 无质量 M = 0
    {
      const nm2 = new Model({ ndm: 2, ndf: 2 });
      const a = nm2.addNode(1, 0, 0);
      const b = nm2.addNode(2, 1, 0);
      a.fix("all");
      b.fix("uy");
      nm2.addElement(new Truss({ i: a, j: b, A: 1, material: new Elastic({ E: 100 }) }));
      const e = expectFeaError(() => nm2.modalDamping({ ratios: [[0, 0.05]] }), "badArgs");
      expect(e.message).toContain("mass matrix is zero");
    }
    // 软化后切线 K 非正定（Concrete01 越过峰值，ArcLength 7 步 → u = −0.021）
    {
      const ms = new Model({ ndm: 2, ndf: 2 });
      const a = ms.addNode(1, 0, 0);
      const b = ms.addNode(2, 10, 0);
      a.fix("all");
      b.fix("uy");
      b.mass({ ux: 1 });
      ms.addElement(
        new Truss({
          i: a,
          j: b,
          A: 2,
          material: new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 }),
        }),
      );
      ms.plainPattern().nodalLoad(b, { fx: -1 });
      ms.analysis("static", { integrator: new ArcLength({ step: 0.003 }), algorithm: newton(1e-10, 40) }).run(7);
      const e = expectFeaError(() => ms.modalDamping({ ratios: [[0, 0.05]] }), "badArgs");
      expect(e.message).toContain("not positive definite");
    }
    // rigidDiaphragm → unimplemented
    {
      const md = new Model({ ndm: 3, ndf: 6 });
      const n1 = md.addNode(1, 0, 0, 0);
      const n2 = md.addNode(2, 1, 0, 0);
      const n3 = md.addNode(3, 0, 0, 1);
      n1.fix("all");
      n2.mass({ ux: 1, uy: 1, uz: 1 });
      md.rigidDiaphragm({ direction: 2, master: n2, nodes: [n3] });
      const e = expectFeaError(() => md.modalDamping({ ratios: [[0, 0.05]] }), "unimplemented");
      expect(e.message).toContain("rigidDiaphragm");
    }
  });

  it("ExplicitDifference rejects modal damping (run(0) and run(1)); rayleigh restores it", () => {
    let m = withFreeState(buildChain2().m, [0.1, 0], [0, 0], [0, 0]);
    m.modalDamping({ ratios: [[0, 0.05]] });
    // run(0) 也校验
    const e0 = expectFeaError(
      () =>
        m
          .analysis("transient", { dt: 0.01, integrator: new ExplicitDifference(), algorithm: new Linear() })
          .run(0),
      "badArgs",
    );
    expect(e0.message).toContain("ExplicitDifference does not support modal damping");
    const e1 = expectFeaError(
      () =>
        m
          .analysis("transient", { dt: 0.01, integrator: new ExplicitDifference(), algorithm: new Linear() })
          .run(2),
      "badArgs",
    );
    expect(e1.message).toContain("ExplicitDifference does not support modal damping");
    expect(m.analysis("transient", { dt: 0.01, integrator: new ExplicitDifference() }).time).toBe(0);
    expect(freeDisp(m)).toEqual([0.1, 0]);
    // 失败后模态阻尼仍保留：快照仍拒绝
    expectFeaError(() => m.toJSON(), "unimplemented");
    // 显式 + Rayleigh（m.rayleigh 清空 modal）恢复可用
    m.rayleigh({ alphaM: 0.1 });
    const r = m
      .analysis("transient", { dt: 0.01, integrator: new ExplicitDifference(), algorithm: new Linear() })
      .run(1);
    expect(r.steps).toBe(1);
    expect(m.analysis("transient", { dt: 0.01, integrator: new ExplicitDifference() }).time).toBeCloseTo(0.01, 12);
    // 四种隐式积分器 + modal 都可用
    for (const integ of [
      new Newmark(),
      new HHT({ alpha: 0.9 }),
      new TRBDF2(),
      new GeneralizedAlpha({ rhoInf: 0.8 }),
    ]) {
      const mm = withFreeState(buildChain2().m, [0.1, 0], [0, 0], [0, 0]);
      mm.modalDamping({ ratios: [[0, 0.05]] });
      const rr = mm.analysis("transient", { dt: 0.01, integrator: integ as any, algorithm: newton() }).run(1);
      expect(rr.steps).toBe(1);
    }
  });

  it("snapshot rejected while modal damping is active; restored by clearModalDamping; model stays read-only", () => {
    const { m } = buildChain2();
    const jsonBefore = m.toJSON();
    expect(JSON.parse(jsonBefore).elements[0].state.length).toBe(0); // 冷启动（Truss 缓存未更新）
    const eigBefore = m.eigen(2);
    m.modalDamping({ ratios: [[0, 0.05], [1, 0.02]] });
    const eigAfter = m.eigen(2); // eigen 仍可用且不变
    expect(eigAfter.eigenvalues).toEqual(eigBefore.eigenvalues);
    for (let i = 0; i < 2; i++) {
      expect(Array.from(eigAfter.modeShapes[i])).toEqual(Array.from(eigBefore.modeShapes[i]));
    }
    // 快照拒绝：toJSON / saveBinary → unimplemented（消息含 modal damping）
    const ej = expectFeaError(() => m.toJSON(), "unimplemented");
    expect(ej.message).toContain("modal damping");
    const eb = expectFeaError(() => m.saveBinary(), "unimplemented");
    expect(eb.message).toContain("modal damping");
    // 时程照常可跑（快照被拒不影响求解）
    const st = m.analysis("transient", { dt: 0.01, integrator: new Newmark(), algorithm: new Linear() }).run(2);
    expect(st.steps).toBe(2);
    // set + clear 不污染模型：toJSON 逐位一致；二进制往返一致
    const c = buildChain2().m;
    const j0 = c.toJSON();
    c.modalDamping({ ratios: [[0, 0.05], [1, 0.02]] });
    expectFeaError(() => c.toJSON(), "unimplemented");
    c.clearModalDamping();
    expect(c.toJSON()).toBe(j0);
    const bin = c.saveBinary();
    expect(bin).toBeInstanceOf(Uint8Array);
    const back = Model.loadBinary(bin);
    expect(back.toJSON()).toBe(j0);
    expect(Model.fromJSON(back.toJSON()).toJSON()).toBe(j0);
    // 校验失败不污染：toJSON 仍逐位一致
    const f = buildChain2().m;
    const jf = f.toJSON();
    expectFeaError(() => f.modalDamping({ ratios: [[0, 1.5]] }), "badArgs");
    expectFeaError(() => f.modalDamping({ ratios: [[0, NaN]] }), "nonFinite");
    expect(f.toJSON()).toBe(jf);
  });

  it("nonlinear Steel01: rollback & resume, 1-DOF modal == Rayleigh(αM=2ζω), snapshot rejected", () => {
    // 1-DOF Steel01 硬化杆：E=100, Fy=1, b=0.1, A=1, L=1, m=1 → 弹性 ω=10；屈服后切线 bE=10 → ω=√10
    const buildSteel = () => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 1, 0);
      n1.fix("all");
      n2.fix("uy");
      n2.mass({ ux: 1 });
      m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 1, E: 100, b: 0.1 }) }));
      return { m, n2 };
    };
    // 回滚：恒载 P=2、首步 max_iter=1 → convergence；回滚后 time/disp/reactions 不变，modal 保留
    {
      const { m, n2 } = buildSteel();
      const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
      p.nodalLoad(n2, { fx: 2 });
      m.modalDamping({ ratios: [[0, 0.05]] });
      const before = Array.from(m.reactions());
      const a1 = m.analysis("transient", {
        dt: 0.01,
        integrator: new Newmark(),
        algorithm: newton(1e-12, 1),
      });
      expectFeaError(() => a1.run(1), "convergence");
      expect(a1.time).toBe(0);
      expect(Array.from(n2.disp())).toEqual([0, 0]);
      expect(Array.from(n2.vel())).toEqual([0, 0]);
      expect(Array.from(m.reactions())).toEqual(before);
      expectFeaError(() => m.toJSON(), "unimplemented"); // modal 仍保留
      // 续算成功（非线性 + 模态阻尼）
      const a2 = m.analysis("transient", {
        dt: 0.01,
        integrator: new Newmark(),
        algorithm: newton(),
      });
      const r = a2.run(3);
      expect(r.steps).toBe(3);
      expect(Array.from(r.iterations).every((x) => x >= 1 && x <= 10)).toBe(true);
      expect(n2.disp()[0]).toBeGreaterThan(1e-4);
      expectFeaError(() => m.toJSON(), "unimplemented");
    }
    // 1-DOF 等价：C_modal = 2ζω·m → αM = 2ζω = 1.0；小荷载保持弹性，modal == rayleigh
    {
      const zeta = 0.05;
      const alphaM = 2 * zeta * 10;
      const mk = (ray: boolean) => {
        const { m, n2 } = buildSteel();
        const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
        p.nodalLoad(n2, { fx: 0.02 });
        if (ray) m.rayleigh({ alphaM });
        else m.modalDamping({ ratios: [[0, zeta]] });
        return m;
      };
      const a = mk(false);
      const b = mk(true);
      let maxD = 0;
      for (let k = 0; k < 30; k++) {
        a.analysis("transient", { dt: 0.005, integrator: new Newmark(), algorithm: newton() }).run(1);
        b.analysis("transient", { dt: 0.005, integrator: new Newmark(), algorithm: newton() }).run(1);
        maxD = Math.max(maxD, Math.abs(a.node(2).disp()[0] - b.node(2).disp()[0]));
      }
      expect(maxD, `1-DOF modal vs Rayleigh max|Δu| = ${maxD}`).toBeLessThan(1e-9);
    }
    // d.ts 入口声明（build.mjs 生成）
    {
      const dts = readFileSync(path.join(process.cwd(), "packages", "fea.js", "dist", "index.d.ts"), "utf8");
      expect(dts).toContain("modalDamping(opts: { ratios: [number, number][] }): void;");
      expect(dts).toContain("clearModalDamping(): void;");
    }
  });
});
