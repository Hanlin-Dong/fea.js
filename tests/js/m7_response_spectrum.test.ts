// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-06 · responseSpectrum 反应谱分析（clean-room：参与系数 / 有效模态质量 / Sa 插值 / Sd /
// 模态基底剪力 / SRSS / CQC）。
// 手算对照：1-DOF u = Sa/ω²、V = m·Sa；3-DOF 串联链解析振型（SRSS/CQC/ρ 对称正定）；
// 2D 悬臂梁方向 0/1；谱插值与边界；错误校验；eigen 仍可用 + toJSON 只读。
import { describe, expect, it } from "vitest";
import { Model, Truss, Elastic, Concrete01, ElasticBeamColumn2D } from "fea.js";

const PI = Math.PI;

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

function near(actual: number, expected: number, tol: number, label: string) {
  const err = Math.abs(actual - expected);
  const scale = Math.max(Math.abs(expected), 1);
  expect(err, `${label}: actual ${actual} vs expected ${expected}`).toBeLessThanOrEqual(tol * scale);
}

/** SDOF：节点 1 全固；节点 2 ux 自由（m = mass）、uy 固定；Truss A=1 E=100 → k=100。 */
function buildSdof(mass = 2) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  n2.mass({ ux: mass });
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  return { m, n1, n2 };
}

/** 固定-自由串联链：k=100（Truss A=1 E=100 L=1），每质量 m=1；仅 ux 自由。 */
function buildChain(nMass: number) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const nodes = [];
  for (let k = 0; k <= nMass; k++) nodes.push(m.addNode(k + 1, k, 0));
  nodes[0].fix("all");
  for (let k = 1; k <= nMass; k++) {
    nodes[k].fix("uy");
    nodes[k].mass({ ux: 1 });
  }
  for (let k = 0; k < nMass; k++) {
    m.addElement(new Truss({ i: nodes[k], j: nodes[k + 1], A: 1, material: new Elastic({ E: 100 }) }));
  }
  return m;
}

/** 2D 悬臂梁：L=10, E=1000, A=1, I=0.01, rho=1；节点 1 全固。 */
function buildCantilever(nEl: number, consistent: boolean) {
  const L = 10, E = 1000, A = 1, I = 0.01, rho = 1;
  const m = new Model({ ndm: 2, ndf: 3 });
  const nodes = [];
  for (let k = 0; k <= nEl; k++) nodes.push(m.addNode(k + 1, (L * k) / nEl, 0));
  nodes[0].fix("all");
  for (let k = 0; k < nEl; k++) {
    m.addElement(
      new ElasticBeamColumn2D({ i: nodes[k], j: nodes[k + 1], A, E, I, rho, consistent }),
    );
  }
  return { m, nodes };
}

function handSa(spec: number[][], t: number) {
  if (t <= spec[0][0]) return spec[0][1];
  const last = spec.length - 1;
  if (t >= spec[last][0]) return spec[last][1];
  for (let i = 0; i < last; i++) {
    const [t0, s0] = spec[i];
    const [t1, s1] = spec[i + 1];
    if (t >= t0 && t <= t1) return s0 + ((s1 - s0) * (t - t0)) / (t1 - t0);
  }
  return spec[last][1];
}

/** 独立手算 CQC 相关系数（Der Kiureghian 1981，等阻尼）：r = ω_i/ω_j。 */
function handRho(wi: number, wj: number, z: number) {
  const r = wi / wj;
  const num = 8 * z * z * (1 + r) * Math.pow(r, 1.5);
  const den = Math.pow(1 - r * r, 2) + 4 * z * z * r * Math.pow(1 + r, 2);
  return num / den;
}

/** 最大幅值分量取正（与 eigen 符号约定一致）。 */
function maxComponentPositive(v: number[]) {
  let imax = 0;
  for (let i = 1; i < v.length; i++) if (Math.abs(v[i]) > Math.abs(v[imax])) imax = i;
  if (v[imax] < 0) for (let i = 0; i < v.length; i++) v[i] = -v[i];
}

function isPositiveDefinite(a: number[][]) {
  const n = a.length;
  const L: number[][] = Array.from({ length: n }, () => new Array(n).fill(0));
  for (let i = 0; i < n; i++) {
    for (let j = 0; j <= i; j++) {
      let s = a[i][j];
      for (let p = 0; p < j; p++) s -= L[i][p] * L[j][p];
      if (i === j) {
        if (!(s > 1e-14)) return false;
        L[i][i] = Math.sqrt(s);
      } else {
        L[i][j] = s / L[j][j];
      }
    }
  }
  return true;
}

describe("M7-06 · responseSpectrum (mode participation, Sa interpolation, SRSS/CQC)", () => {
  it("1-DOF analytic: u = Sa/ω², V = m·Sa, defaults and return field/type mapping", () => {
    const { m } = buildSdof(2);
    const res = m.responseSpectrum({ spectrum: [[0, 0.3], [10, 0.3]], direction: 0 });
    // 默认值
    expect(res.numModes).toBe(1);
    expect(res.direction).toBe(0);
    expect(res.combine).toBe("SRSS");
    expect(res.damping).toBe(0.05);
    expect(res.modes.length).toBe(1);
    expect(res.modeCorrelation).toEqual([[1]]);
    expect(res.combined.combine).toBe("SRSS");
    expect(res.combined.displacements).toBeInstanceOf(Float64Array);
    expect(res.combined.displacements.length).toBe(4);
    const md = res.modes[0];
    expect(md.mode).toBe(1);
    const lambda = 50;
    const omega = Math.sqrt(50);
    const t1 = (2 * PI) / omega;
    const sa = 0.3;
    const sd = sa / lambda;
    near(md.eigenvalue, lambda, 1e-12, "λ");
    near(md.omega, omega, 1e-12, "ω");
    near(md.frequency, omega / (2 * PI), 1e-12, "f");
    near(md.period, t1, 1e-12, "T");
    near(md.participationFactor, Math.SQRT2, 1e-12, "Γ = √m");
    near(md.effectiveModalMass, 2, 1e-12, "M_eff = m");
    near(md.massRatio, 1, 1e-12, "massRatio");
    near(md.spectralAccel, sa, 1e-12, "Sa");
    near(md.spectralDisp, sd, 1e-12, "Sd");
    near(md.spectralVel, sa / omega, 1e-12, "Sv");
    near(md.baseShear, 2 * sa, 1e-12, "V = m·Sa");
    near(res.totalMass, 2, 1e-12, "totalMass");
    // u = Sd = Sa/ω²；固定 dof = 0
    expect(Array.from(res.combined.displacements)).toEqual([
      0, 0, res.combined.displacements[2], 0,
    ]);
    near(res.combined.displacements[2], sd, 1e-12, "u = Sa/ω²");
    near(res.combined.baseShear, 0.6, 1e-12, "baseShear");
    near(res.combined.massRatioSum, 1, 1e-12, "massRatioSum");

    // 斜谱（段内线性）：Sa(T1) = 0.2 + 0.8·T1；u = Sa/λ
    const tEig = m.eigen(1).periods[0];
    const r2 = m.responseSpectrum({ spectrum: [[0, 0.2], [1, 1]], direction: 0 });
    const saHand = 0.2 + 0.8 * tEig;
    near(r2.modes[0].spectralAccel, saHand, 1e-12, "sloped Sa");
    near(r2.modes[0].spectralDisp, saHand / lambda, 1e-12, "sloped Sd");
    near(r2.modes[0].spectralVel, saHand / omega, 1e-12, "sloped Sv");
    near(r2.combined.displacements[2], saHand / lambda, 1e-12, "sloped u");
    near(r2.combined.baseShear, 2 * saHand, 1e-12, "sloped V");
  });

  it("defaults: null/undefined optional fields, explicit defaults, and spectrum interpolation boundaries", () => {
    const { m } = buildSdof(2);
    const spec: [number, number][] = [[0, 0.3], [10, 0.3]];
    const base = m.responseSpectrum({ spectrum: spec, direction: 0 });
    // null 可选字段 → 默认
    const withNull = m.responseSpectrum({
      spectrum: spec,
      direction: 0,
      numModes: null,
      combine: null,
      damping: null,
    });
    // undefined 可选字段 → 默认
    const withUndef = m.responseSpectrum({
      spectrum: spec,
      direction: 0,
      numModes: undefined,
      combine: undefined,
      damping: undefined,
    });
    const explicit = m.responseSpectrum({
      spectrum: spec,
      direction: 0,
      numModes: 1,
      combine: "SRSS",
      damping: 0.05,
    });
    for (const r of [withNull, withUndef, explicit]) {
      expect(r.numModes).toBe(1);
      expect(r.direction).toBe(0);
      expect(r.combine).toBe("SRSS");
      expect(r.damping).toBe(0.05);
      expect(Array.from(r.combined.displacements)).toEqual(
        Array.from(base.combined.displacements),
      );
      expect(r.combined.baseShear).toBe(base.combined.baseShear);
      expect(r.modes[0].participationFactor).toBe(base.modes[0].participationFactor);
    }

    // 插值边界：T 恰在谱点 → 精确取该点 Sa；范围外 → 端点常值外推；单点谱 → 取该点
    const t1 = m.eigen(1).periods[0];
    const exact = m.responseSpectrum({
      spectrum: [[0, 0.1], [t1, 0.25], [2, 0.05]],
      direction: 0,
    });
    expect(exact.modes[0].spectralAccel).toBe(0.25);
    const below = m.responseSpectrum({ spectrum: [[1.0, 0.9], [2.0, 0.1]], direction: 0 });
    expect(below.modes[0].spectralAccel).toBe(0.9);
    near(below.combined.displacements[2], 0.9 / 50, 1e-12, "T<Tmin u");
    const above = m.responseSpectrum({ spectrum: [[0, 0.9], [0.2, 0.1]], direction: 0 });
    expect(above.modes[0].spectralAccel).toBe(0.1);
    near(above.combined.displacements[2], 0.1 / 50, 1e-12, "T>Tmax u");
    const single = m.responseSpectrum({ spectrum: [[0.4, 0.33]], direction: 0 });
    expect(single.modes[0].spectralAccel).toBe(0.33);
    // 段内线性：T1 = 0.8885765876 位于 (0.5, 2.0)
    const mid = m.responseSpectrum({ spectrum: [[0, 0.2], [0.5, 0.7], [2, 0.1]], direction: 0 });
    near(mid.modes[0].spectralAccel, handSa([[0, 0.2], [0.5, 0.7], [2, 0.1]], t1), 1e-12, "linear Sa");
  });

  it("3-DOF chain hand calc: Γ, M_eff, Sa, Sd, V, SRSS/CQC, ρ symmetry & positive definiteness", () => {
    const m = buildChain(3);
    const lambda = [1, 2, 3].map((j) => 400 * Math.pow(Math.sin(((2 * j - 1) * PI) / 14), 2));
    const omega = lambda.map((l) => Math.sqrt(l));
    const spec: [number, number][] = [[0, 0.3], [0.1, 1.0], [0.5, 0.6], [2.0, 0.1]];
    const phi: number[][] = [];
    for (let j = 0; j < 3; j++) {
      const v = [0, 1, 2].map((r) => Math.sin(((2 * (j + 1) - 1) * PI * (r + 1)) / 7));
      const nrm = Math.sqrt(v.reduce((s, x) => s + x * x, 0));
      for (let r = 0; r < 3; r++) v[r] /= nrm;
      maxComponentPositive(v);
      phi.push(v);
    }
    const gamma = phi.map((p) => p[0] + p[1] + p[2]); // M = I, r = [1,1,1]
    const mEff = gamma.map((g) => g * g);
    const sa = omega.map((w) => handSa(spec, (2 * PI) / w));
    const sd = sa.map((s, j) => s / lambda[j]);
    const v = mEff.map((me, j) => me * sa[j]);
    const u = phi.map((p, j) => p.map((pr) => gamma[j] * pr * sd[j]));

    // ---- SRSS（默认 3 模态） ----
    const srss = m.responseSpectrum({ spectrum: spec, direction: 0 });
    expect(srss.numModes).toBe(3);
    expect(srss.combine).toBe("SRSS");
    expect(srss.damping).toBe(0.05);
    expect(srss.modes.length).toBe(3);
    expect(srss.modeCorrelation).toEqual([[1, 0, 0], [0, 1, 0], [0, 0, 1]]);
    near(srss.totalMass, 3, 1e-12, "M_tot");
    near(srss.combined.massRatioSum, 1, 1e-10, "massRatioSum");
    for (let j = 0; j < 3; j++) {
      const md = srss.modes[j];
      expect(md.mode).toBe(j + 1);
      near(md.eigenvalue, lambda[j], 1e-10, "λ");
      near(md.omega, omega[j], 1e-10, "ω");
      near(md.period, (2 * PI) / omega[j], 1e-10, "T");
      near(md.frequency, omega[j] / (2 * PI), 1e-10, "f");
      near(md.participationFactor, gamma[j], 1e-10, "Γ");
      near(md.effectiveModalMass, mEff[j], 1e-10, "M_eff");
      near(md.massRatio, mEff[j] / 3, 1e-10, "ratio");
      near(md.spectralAccel, sa[j], 1e-10, "Sa");
      near(md.spectralDisp, sd[j], 1e-10, "Sd");
      near(md.spectralVel, sa[j] / omega[j], 1e-10, "Sv");
      near(md.baseShear, v[j], 1e-10, "V");
    }
    const uSrss = [0, 1, 2].map((r) =>
      Math.sqrt([0, 1, 2].reduce((s, j) => s + u[j][r] * u[j][r], 0)),
    );
    for (let r = 0; r < 3; r++) {
      near(Array.from(srss.combined.displacements)[2 * (r + 1)], uSrss[r], 1e-10, "SRSS u");
    }
    const vSrss = Math.sqrt(v.reduce((s, x) => s + x * x, 0));
    near(srss.combined.baseShear, vSrss, 1e-10, "SRSS V");

    // ---- CQC ζ = 0.05 ----
    const cqc = m.responseSpectrum({ spectrum: spec, direction: 0, combine: "CQC" });
    expect(cqc.combine).toBe("CQC");
    expect(cqc.damping).toBe(0.05);
    const rhoHand: number[][] = Array.from({ length: 3 }, () => new Array(3).fill(0));
    for (let i = 0; i < 3; i++) {
      rhoHand[i][i] = 1;
      for (let k = i + 1; k < 3; k++) {
        const r = handRho(omega[i], omega[k], 0.05);
        const rRev = handRho(omega[k], omega[i], 0.05);
        expect(Math.abs(r - rRev), "ρ symmetry (independent formula)").toBeLessThanOrEqual(1e-14);
        rhoHand[i][k] = r;
        rhoHand[k][i] = r;
      }
    }
    for (let i = 0; i < 3; i++) {
      expect(cqc.modeCorrelation[i][i]).toBe(1);
      for (let k = 0; k < 3; k++) {
        expect(cqc.modeCorrelation[i][k], "stored ρ symmetric").toBe(cqc.modeCorrelation[k][i]);
        near(cqc.modeCorrelation[i][k], rhoHand[i][k], 1e-12, "ρ");
        expect(Math.abs(cqc.modeCorrelation[i][k])).toBeLessThanOrEqual(1 + 1e-15);
      }
    }
    expect(isPositiveDefinite(cqc.modeCorrelation), "CQC R positive definite").toBe(true);
    for (let r = 0; r < 3; r++) {
      let q = 0;
      for (let i = 0; i < 3; i++) for (let k = 0; k < 3; k++) q += rhoHand[i][k] * u[i][r] * u[k][r];
      near(Array.from(cqc.combined.displacements)[2 * (r + 1)], Math.sqrt(q), 1e-10, "CQC u");
    }
    let qv = 0;
    for (let i = 0; i < 3; i++) for (let k = 0; k < 3; k++) qv += rhoHand[i][k] * v[i] * v[k];
    near(cqc.combined.baseShear, Math.sqrt(qv), 1e-10, "CQC V");
    expect(cqc.combined.baseShear).toBeGreaterThan(srss.combined.baseShear);
    // 顶层模态 3 与 1/2 反号：CQC 顶层位移略小于 SRSS；底层同号：略大于
    expect(cqc.combined.displacements[6]).toBeLessThan(srss.combined.displacements[6]);
    expect(cqc.combined.displacements[2]).toBeGreaterThan(srss.combined.displacements[2]);

    // ---- 2 模态组合独立手算 ----
    const srss2 = m.responseSpectrum({ spectrum: spec, direction: 0, numModes: 2 });
    const cqc2 = m.responseSpectrum({
      spectrum: spec,
      direction: 0,
      numModes: 2,
      combine: "CQC",
      damping: 0.05,
    });
    expect(srss2.numModes).toBe(2);
    expect(cqc2.modeCorrelation.length).toBe(2);
    for (let r = 0; r < 3; r++) {
      const s2 = Math.sqrt(u[0][r] ** 2 + u[1][r] ** 2);
      near(Array.from(srss2.combined.displacements)[2 * (r + 1)], s2, 1e-10, "2-mode SRSS u");
      const q2 = u[0][r] ** 2 + u[1][r] ** 2 + 2 * rhoHand[0][1] * u[0][r] * u[1][r];
      near(Array.from(cqc2.combined.displacements)[2 * (r + 1)], Math.sqrt(q2), 1e-10, "2-mode CQC u");
    }
    near(srss2.combined.baseShear, Math.sqrt(v[0] ** 2 + v[1] ** 2), 1e-10, "2-mode SRSS V");
    near(
      cqc2.combined.baseShear,
      Math.sqrt(v[0] ** 2 + v[1] ** 2 + 2 * rhoHand[0][1] * v[0] * v[1]),
      1e-10,
      "2-mode CQC V",
    );
    expect(cqc2.combined.baseShear).toBeGreaterThan(srss2.combined.baseShear);
    near(srss2.combined.massRatioSum, (mEff[0] + mEff[1]) / 3, 1e-10, "2-mode massRatioSum");
    expect(srss2.combined.massRatioSum).toBeLessThan(1);

    // ---- SRSS 忽略合法 damping；CQC ζ→0 退化为 SRSS；ζ 越大 ρ 越大 ----
    const base = m.responseSpectrum({ spectrum: spec, direction: 0 });
    const srssDamped = m.responseSpectrum({ spectrum: spec, direction: 0, damping: 0.2 });
    expect(srssDamped.combine).toBe("SRSS");
    expect(srssDamped.damping).toBe(0.2);
    expect(Array.from(srssDamped.combined.displacements)).toEqual(
      Array.from(base.combined.displacements),
    );
    expect(srssDamped.combined.baseShear).toBe(base.combined.baseShear);
    const cqcSmall = m.responseSpectrum({
      spectrum: spec,
      direction: 0,
      combine: "CQC",
      damping: 1e-8,
    });
    near(cqcSmall.combined.baseShear, srss.combined.baseShear, 1e-10, "CQC(ζ→0) V ≈ SRSS");
    const cqc02 = m.responseSpectrum({ spectrum: spec, direction: 0, combine: "CQC", damping: 0.02 });
    expect(cqc.modeCorrelation[1][2]).toBeGreaterThan(cqc02.modeCorrelation[1][2]);
    expect(cqc.combined.baseShear).toBeGreaterThan(cqc02.combined.baseShear);
  });

  it("2D cantilever direction 0 vs 1: different results, dof pattern, out-of-range and massless direction", () => {
    const { m } = buildCantilever(2, true);
    m.node(3).mass({ ux: 1, uy: 1 });
    const spec: [number, number][] = [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]];
    const eig = m.eigen(2);
    const r0 = m.responseSpectrum({ spectrum: spec, direction: 0, numModes: 6 });
    const r1 = m.responseSpectrum({ spectrum: spec, direction: 1, numModes: 6 });
    expect(r0.numModes).toBe(6);
    expect(r1.numModes).toBe(6);
    expect(r0.direction).toBe(0);
    expect(r1.direction).toBe(1);
    for (let i = 0; i < 2; i++) {
      near(r0.modes[i].eigenvalue, eig.eigenvalues[i], 1e-12, "eigen λ");
      near(r1.modes[i].eigenvalue, eig.eigenvalues[i], 1e-12, "eigen λ");
    }
    // M_tot = rᵀMr（自由子空间）：一致质量轴向 23/3 ≈ 7.6667、弯曲 55/7 ≈ 7.8571
    near(r0.totalMass, 23 / 3, 1e-10, "M_tot dir0");
    near(r1.totalMass, 55 / 7, 1e-10, "M_tot dir1");
    expect(Math.abs(r0.totalMass - r1.totalMass)).toBeGreaterThan(0.1);
    near(r0.combined.massRatioSum, 1, 1e-9, "ratioSum dir0");
    near(r1.combined.massRatioSum, 1, 1e-9, "ratioSum dir1");
    expect(r0.combined.displacements.length).toBe(9);
    expect(r1.combined.displacements.length).toBe(9);
    // 水平梁轴向/弯曲解耦：direction=0 仅 ux 非零；direction=1 仅 uy/rz 非零
    expect(r0.combined.displacements[3]).toBeGreaterThan(0);
    expect(r0.combined.displacements[6]).toBeGreaterThan(0);
    for (const g of [4, 5, 7, 8]) expect(r0.combined.displacements[g]).toBe(0);
    expect(r1.combined.displacements[3]).toBe(0);
    expect(r1.combined.displacements[6]).toBe(0);
    expect(r1.combined.displacements[4]).toBeGreaterThan(0);
    expect(r1.combined.displacements[7]).toBeGreaterThan(0);
    let maxGammaDiff = 0;
    for (let i = 0; i < 6; i++) {
      maxGammaDiff = Math.max(
        maxGammaDiff,
        Math.abs(r0.modes[i].participationFactor - r1.modes[i].participationFactor),
      );
    }
    expect(maxGammaDiff).toBeGreaterThan(0.1);
    expect(Math.abs(r0.combined.baseShear - r1.combined.baseShear)).toBeGreaterThan(1e-3);
    expect(r1.combined.displacements[7]).toBeGreaterThan(r0.combined.displacements[6]);

    // direction 越界
    const e = expectFeaError(
      () => m.responseSpectrum({ spectrum: spec, direction: 3, numModes: 6 }),
      "badArgs",
    );
    expect(e.message).toContain("out of range");

    // 集中质量梁：转动 dof 无质量 → direction=2 报 no mass in direction
    const { m: ml } = buildCantilever(2, false);
    const rl = ml.responseSpectrum({ spectrum: spec, direction: 1, numModes: 2 });
    near(rl.totalMass, 7.5, 1e-10, "lumped M_tot y");
    const er = expectFeaError(
      () => ml.responseSpectrum({ spectrum: spec, direction: 2, numModes: 2 }),
      "badArgs",
    );
    expect(er.message).toContain("no mass in direction");
    // 默认 numModes = min(6, 6) 但集中质量只有 4 个正特征值 → eigen 错误透传
    const ep = expectFeaError(
      () => ml.responseSpectrum({ spectrum: spec, direction: 1 }),
      "badArgs",
    );
    expect(ep.message).toContain("positive generalized eigenvalues");

    // 一致质量 4 单元梁：默认 numModes = 6；计入模态质量比 < 1
    const { m: m4 } = buildCantilever(4, true);
    const r4 = m4.responseSpectrum({ spectrum: spec, direction: 1 });
    expect(r4.numModes).toBe(6);
    expect(r4.modes.length).toBe(6);
    expect(r4.combined.massRatioSum).toBeGreaterThan(0.5);
    expect(r4.combined.massRatioSum).toBeLessThan(1);
    near(r4.totalMass, 59 / 7, 1e-9, "M_tot 4el y");
  });

  it("option validation: unknown keys, non-object, spectrum/direction/numModes/combine/damping errors", () => {
    const { m } = buildSdof(1);
    const spec: [number, number][] = [[0, 0.3], [1, 0.3]];
    // 未知键 / 非对象
    expectFeaError(
      () => m.responseSpectrum({ spectrum: spec, direction: 0, extra: 1 } as any),
      "badArgs",
    );
    expectFeaError(() => m.responseSpectrum(null as any), "badArgs");
    expectFeaError(() => (m as any).responseSpectrum(), "badArgs");
    expectFeaError(() => m.responseSpectrum([] as any), "badArgs");
    expectFeaError(() => m.responseSpectrum("x" as any), "badArgs");
    // spectrum 缺失 / 形状 / 类型 / 非有限
    expectFeaError(() => m.responseSpectrum({ direction: 0 } as any), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: "x", direction: 0 } as any), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: [], direction: 0 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: [[0]] as any, direction: 0 }), "badArgs");
    expectFeaError(
      () => m.responseSpectrum({ spectrum: [[0, 0.3, 1]] as any, direction: 0 }),
      "badArgs",
    );
    expectFeaError(() => m.responseSpectrum({ spectrum: [["0", 0.3]] as any, direction: 0 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: [null] as any, direction: 0 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: [0, 0.3] as any, direction: 0 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: [[0, NaN]], direction: 0 }), "nonFinite");
    expectFeaError(
      () => m.responseSpectrum({ spectrum: [[Infinity, 0.3]], direction: 0 }),
      "nonFinite",
    );
    // 谱非法值：重复 T / 非递增 / 负 T / 负 Sa
    expectFeaError(() => m.responseSpectrum({ spectrum: [[0.1, 0.2], [0.1, 0.3]], direction: 0 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: [[0.2, 0.2], [0.1, 0.3]], direction: 0 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: [[-0.1, 0.2]], direction: 0 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: [[0.1, 0.2], [0.2, -0.1]], direction: 0 }), "badArgs");
    // direction：必填 / 类型 / 越界 / 非有限 / 无质量方向
    expectFeaError(() => m.responseSpectrum({ spectrum: spec } as any), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: "ux" } as any), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: -1 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: 1.5 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: NaN }), "nonFinite");
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: 2 }), "badArgs");
    const em = expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: 1 }), "badArgs");
    expect(em.message).toContain("no mass in direction");
    // numModes
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: 0, numModes: 0 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: 0, numModes: 2 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: 0, numModes: 1.5 }), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: 0, numModes: "1" } as any), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: 0, numModes: NaN }), "nonFinite");
    // combine
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: 0, combine: "srss" } as any), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: 0, combine: "CQC " } as any), "badArgs");
    expectFeaError(() => m.responseSpectrum({ spectrum: spec, direction: 0, combine: 1 } as any), "badArgs");
    const ec = expectFeaError(
      () => m.responseSpectrum({ spectrum: spec, direction: 0, combine: "OTHER" as any }),
      "badArgs",
    );
    expect(ec.message).toContain("combine");
    // damping（CQC 与 SRSS 都校验）
    for (const bad of [0, 1, -0.1, 1.5]) {
      expectFeaError(
        () => m.responseSpectrum({ spectrum: spec, direction: 0, combine: "CQC", damping: bad }),
        "badArgs",
      );
      expectFeaError(
        () => m.responseSpectrum({ spectrum: spec, direction: 0, damping: bad }),
        "badArgs",
      );
    }
    for (const bad of [NaN, Infinity, -Infinity]) {
      expectFeaError(
        () => m.responseSpectrum({ spectrum: spec, direction: 0, combine: "CQC", damping: bad }),
        "nonFinite",
      );
    }
    expectFeaError(
      () => m.responseSpectrum({ spectrum: spec, direction: 0, damping: "0.05" } as any),
      "badArgs",
    );
  });

  it("eigen passthrough errors: zero mass, mechanism, rigidDiaphragm, overflow → nonFinite", () => {
    // 无质量（M = 0）
    const nm = new Model({ ndm: 2, ndf: 2 });
    const a = nm.addNode(1, 0, 0), b = nm.addNode(2, 1, 0);
    a.fix("all");
    b.fix("uy");
    nm.addElement(new Truss({ i: a, j: b, A: 1, material: new Elastic({ E: 100 }) }));
    const e0 = expectFeaError(
      () => nm.responseSpectrum({ spectrum: [[0, 0.3]], direction: 0 }),
      "badArgs",
    );
    expect(e0.message).toContain("mass matrix is zero");

    // 机构（K 奇异）
    const mech = new Model({ ndm: 2, ndf: 2 });
    const c = mech.addNode(1, 0, 0), d = mech.addNode(2, 1, 0);
    d.mass({ ux: 1 });
    mech.addElement(new Truss({ i: c, j: d, A: 1, material: new Elastic({ E: 100 }) }));
    const e1 = expectFeaError(
      () => mech.responseSpectrum({ spectrum: [[0, 0.3]], direction: 0 }),
      "badArgs",
    );
    expect(e1.message).toContain("not positive definite");

    // rigidDiaphragm → unimplemented（透传）
    const md = new Model({ ndm: 3, ndf: 6 });
    const d1 = md.addNode(1, 0, 0, 0);
    const d2 = md.addNode(2, 1, 0, 0);
    const d3 = md.addNode(3, 0, 0, 1);
    d1.fix("all");
    d2.mass({ ux: 1, uy: 1, uz: 1 });
    md.rigidDiaphragm({ direction: 2, master: d2, nodes: [d3] });
    const e2 = expectFeaError(
      () => md.responseSpectrum({ spectrum: [[0, 0.3]], direction: 0 }),
      "unimplemented",
    );
    expect(e2.message).toContain("rigidDiaphragm");

    // 结果非有限 → nonFinite（Sa=1e308 → u=Sa/50 → u² 溢出）
    const { m: sdof } = buildSdof(1);
    const e3 = expectFeaError(
      () => sdof.responseSpectrum({ spectrum: [[0, 1e308]], direction: 0 }),
      "nonFinite",
    );
    expect(e3.message).toContain("responseSpectrum");
  });

  it("does not modify model state: toJSON() bitwise identical (cold & warm), eigen still works", () => {
    const build = () => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 10, 0);
      n1.fix("all");
      n2.fix("uy");
      n2.mass({ ux: 1 });
      m.addElement(
        new Truss({ i: n1, j: n2, A: 2, material: new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 }) }),
      );
      return { m, n2 };
    };
    const spec: [number, number][] = [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]];
    // 冷启动（未调用 systemMatrix）：Truss length 缓存仍为 0
    const cold = build();
    const jsonBefore = cold.m.toJSON();
    expect(JSON.parse(jsonBefore).elements[0].state.length).toBe(0);
    const rc = cold.m.responseSpectrum({ spectrum: spec, direction: 0 });
    expect(rc.modes[0].eigenvalue).toBeGreaterThan(0);
    expect(cold.m.toJSON()).toBe(jsonBefore);
    expect(Array.from(cold.n2.disp())).toEqual([0, 0]);

    // 预热（先 systemMatrix）+ eigen/responseSpectrum 前后逐位一致
    const warm = build();
    warm.m.systemMatrix();
    const jsonWarm = warm.m.toJSON();
    expect(JSON.parse(jsonWarm).elements[0].state.length).toBe(10);
    const eigBefore = warm.m.eigen(1);
    const rw = warm.m.responseSpectrum({ spectrum: spec, direction: 0 });
    const eigAfter = warm.m.eigen(1);
    expect(warm.m.toJSON()).toBe(jsonWarm);
    expect(eigAfter.eigenvalues).toEqual(eigBefore.eigenvalues);
    expect(rw.modes[0].eigenvalue).toBe(eigBefore.eigenvalues[0]);
    near(rw.modes[0].omega, eigBefore.frequencies[0], 1e-15, "ω matches eigen");
    near(rw.modes[0].period, eigBefore.periods[0], 1e-15, "T matches eigen");
  });
});
