// SPDX-License-Identifier: MIT OR Apache-2.0
// M6-03 · 四形态 Gate 的 JS 两形态（wasm 插件 / JS class）：对照 tests/golden/M6_four_forms.json（只读）。
//   - wasm 形态：loadWasmPlugin 注册 MyDamper（plugins/my-damper 的 wasm 产物）→ 材料 { kind: "MyDamper" }；
//   - JS class 形态：registerUniaxialMaterial("MyDamperJs", 同公式 proto) → 材料 { kind: "MyDamperJs" }
//     （名称加 Js 后缀仅避免同进程与 wasm 注册重名；公式/运算顺序逐字一致）。
// 同一悬臂梁（ndm=2, ndf=3；节点 1 (0,0) 固支、2 (100,0)；FiberSection2D RectPatch 4×1
// y∈[-1,1], z∈[-0.5,0.5]；DispBeamColumn2D + Lobatto 5；Plain 参考荷载节点 2 [0,1,0]；
// DisplacementControl 节点 2 uy +0.5 × 10 步；NewtonRaphson(1e-9, 30)）。
// Rust 内置 vs dylib 已在 M6-02 以同一 golden 锁定（差 0）；本文件断言 wasm 与 JS class 均 ≤1e-14，
// 并给出 wasm vs JS 的直接差（≤1e-14）。
// 容差口径：golden 记 rtol=atol=1e-14；Rust 用 atol + rtol·max(|a|,|b|)，JS 侧采用更严格的
// 绝对差 max|a−b| ≤ 1e-14（不放大相对容差；实测全为 0）。
import { beforeAll, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  FiberSection,
  RectPatch,
  DispBeamColumn2D,
  Lobatto,
  DisplacementControl,
  NewtonRaphson,
  registerUniaxialMaterial,
  loadWasmPlugin,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const repoRoot = path.resolve(here, "..", "..");
const golden = JSON.parse(readFileSync(path.join(here, "../golden/M6_four_forms.json"), "utf8"));
const MY_DAMPER_WASM = path.join(repoRoot, "apps", "web", "public", "plugins", "my-damper", "plugin.wasm");
const MY_DAMPER_MANIFEST = JSON.parse(
  readFileSync(path.join(repoRoot, "apps", "web", "public", "plugins", "my-damper", "manifest.json"), "utf8"),
);

const K0 = 100.0;
const ALPHA = 0.05;
const A = 1.0;
const BETA = 0.5;

/**
 * JS class 形态：与 plugins/my-damper（Rust / wasm）逐字同序的 BoucWen-like 单轴材料。
 * 状态（实例自有属性）：eps_commit / z_commit / trial_strain / z_trial。
 */
const MyDamperJsProto: Record<string, any> = {
  eps_commit: 0,
  z_commit: 0,
  trial_strain: 0,
  z_trial: 0,
  setTrialStrain(strain: number) {
    const de = strain - this.eps_commit;
    const ad = Math.abs(de);
    const denom = 1.0 + BETA * ad;
    const z = (this.z_commit + A * de) / denom;
    this.trial_strain = strain;
    this.z_trial = z;
  },
  getStrain() {
    return this.trial_strain;
  },
  stress() {
    return ALPHA * K0 * this.trial_strain + (1.0 - ALPHA) * K0 * this.z_trial;
  },
  tangent() {
    const de = this.trial_strain - this.eps_commit;
    const ad = Math.abs(de);
    const denom = 1.0 + BETA * ad;
    const sgn = de >= 0.0 ? 1.0 : -1.0;
    const dz = (A * denom - (this.z_commit + A * de) * BETA * sgn) / (denom * denom);
    return ALPHA * K0 + (1.0 - ALPHA) * K0 * dz;
  },
  initialTangent() {
    return K0;
  },
  commit() {
    this.eps_commit = this.trial_strain;
    this.z_commit = this.z_trial;
  },
  revert() {
    this.trial_strain = this.eps_commit;
    this.z_trial = this.z_commit;
  },
  revertToStart() {
    this.eps_commit = 0;
    this.z_commit = 0;
    this.trial_strain = 0;
    this.z_trial = 0;
  },
  clone() {
    const c = Object.create(MyDamperJsProto);
    c.eps_commit = this.eps_commit;
    c.z_commit = this.z_commit;
    c.trial_strain = this.trial_strain;
    c.z_trial = this.z_trial;
    return c;
  },
};

interface StepRecord {
  step: number;
  t: number;
  iterations: number;
  norm: number;
  u: number[];
  reactions: number[];
}

interface Outcome {
  u_final: number[];
  reactions_final: number[];
  t_final: number;
  basic_force_final: number[];
  section_force_final: number[];
  section_deformation_final: number[];
  steps: StepRecord[];
}

/** 按 golden.model 构造并求解（10 次单步 DisplacementControl；材料 kind = materialKind）。 */
function runModel(materialKind: string): Outcome {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 100, 0);
  n1.fix("all");

  const section = new FiberSection({
    patches: [
      new RectPatch({
        yI: -1,
        zI: -0.5,
        yJ: 1,
        zJ: 0.5,
        ny: 4,
        nz: 1,
        material: { kind: materialKind } as any,
      }),
    ],
  });
  const el = m.addElement(
    new DispBeamColumn2D({ i: n1, j: n2, section, integration: new Lobatto({ points: 5 }) }),
  );
  m.plainPattern().nodalLoad(n2, { fy: 1 });

  const a = m.analysis("static", {
    solver: "bandGeneral",
    integrator: new DisplacementControl({ node: n2, dof: "uy", step: 0.5 }),
    algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
  });

  const steps: StepRecord[] = [];
  for (let step = 1; step <= 10; step++) {
    const res: any = a.run(1);
    expect(res.ok).toBe(true);
    steps.push({
      step,
      t: a.time,
      iterations: Number(res.iterations[0]),
      norm: Number(res.norms[0]),
      u: [...Array.from(n1.disp()), ...Array.from(n2.disp())],
      reactions: Array.from(m.reactions()),
    });
  }

  return {
    u_final: [...Array.from(n1.disp()), ...Array.from(n2.disp())],
    reactions_final: Array.from(m.reactions()),
    t_final: a.time,
    basic_force_final: Array.from(el.basicForce()),
    section_force_final: Array.from(el.sectionForce()),
    section_deformation_final: Array.from(el.sectionDeformation()),
    steps,
  };
}

function maxAbsDiff(a: number[], b: number[]): number {
  expect(a.length).toBe(b.length);
  let mx = 0;
  for (let i = 0; i < a.length; i++) mx = Math.max(mx, Math.abs(a[i] - b[i]));
  return mx;
}

/** 与 Rust `compare_outcomes` 同口径：对照 golden（u_final / reactions / t / 内力 / 截面量 / 每步）。 */
function maxDiffVsGolden(o: Outcome, g: any): number {
  let mx = 0;
  mx = Math.max(mx, maxAbsDiff(o.u_final, g.u_final));
  mx = Math.max(mx, maxAbsDiff(o.reactions_final, g.reactions_final));
  mx = Math.max(mx, Math.abs(o.t_final - g.t_final));
  mx = Math.max(mx, maxAbsDiff(o.basic_force_final, g.basic_force_final));
  mx = Math.max(mx, maxAbsDiff(o.section_force_final, g.section_force_final));
  mx = Math.max(mx, maxAbsDiff(o.section_deformation_final, g.section_deformation_final));
  expect(o.steps.length).toBe(g.steps.length);
  for (let k = 0; k < o.steps.length; k++) {
    const os = o.steps[k];
    const gs = g.steps[k];
    expect(os.step).toBe(gs.step);
    expect(os.iterations).toBe(gs.iterations);
    mx = Math.max(mx, Math.abs(os.t - gs.t));
    mx = Math.max(mx, Math.abs(os.norm - gs.norm));
    mx = Math.max(mx, maxAbsDiff(os.u, gs.u));
    mx = Math.max(mx, maxAbsDiff(os.reactions, gs.reactions));
  }
  return mx;
}

function maxDiffBetween(a: Outcome, b: Outcome): number {
  let mx = 0;
  mx = Math.max(mx, maxAbsDiff(a.u_final, b.u_final));
  mx = Math.max(mx, maxAbsDiff(a.reactions_final, b.reactions_final));
  mx = Math.max(mx, Math.abs(a.t_final - b.t_final));
  mx = Math.max(mx, maxAbsDiff(a.basic_force_final, b.basic_force_final));
  mx = Math.max(mx, maxAbsDiff(a.section_force_final, b.section_force_final));
  mx = Math.max(mx, maxAbsDiff(a.section_deformation_final, b.section_deformation_final));
  expect(a.steps.length).toBe(b.steps.length);
  for (let k = 0; k < a.steps.length; k++) {
    const sa = a.steps[k];
    const sb = b.steps[k];
    expect(sa.step).toBe(sb.step);
    expect(sa.iterations).toBe(sb.iterations);
    mx = Math.max(mx, Math.abs(sa.t - sb.t));
    mx = Math.max(mx, Math.abs(sa.norm - sb.norm));
    mx = Math.max(mx, maxAbsDiff(sa.u, sb.u));
    mx = Math.max(mx, maxAbsDiff(sa.reactions, sb.reactions));
  }
  return mx;
}

let wasmOutcome: Outcome;
let jsOutcome: Outcome;
let maxWasmGolden = 0;
let maxJsGolden = 0;
let maxWasmJs = 0;

beforeAll(async () => {
  const info = await loadWasmPlugin(readFileSync(MY_DAMPER_WASM), { manifest: MY_DAMPER_MANIFEST });
  expect(info.name).toBe("MyDamper");
  registerUniaxialMaterial("MyDamperJs", MyDamperJsProto);
  wasmOutcome = runModel("MyDamper");
  jsOutcome = runModel("MyDamperJs");
  maxWasmGolden = maxDiffVsGolden(wasmOutcome, golden);
  maxJsGolden = maxDiffVsGolden(jsOutcome, golden);
  maxWasmJs = maxDiffBetween(wasmOutcome, jsOutcome);
  console.log(
    `[M6 four forms] wasm vs golden max |diff| = ${maxWasmGolden.toExponential(3)}; ` +
      `JS class vs golden max |diff| = ${maxJsGolden.toExponential(3)}; ` +
      `wasm vs JS class max |diff| = ${maxWasmJs.toExponential(3)}`,
  );
});

describe("M6-03 · 四形态 Gate（wasm 插件 / JS class 对照 M6_four_forms.json）", () => {
  it("golden 自检：模型参数与容差为 M6-02 锁定值（只读）", () => {
    expect(golden.case).toBe("M6_four_forms");
    expect(golden.tolerance).toEqual({ rtol: 1e-14, atol: 1e-14 });
    expect(golden.params).toEqual({ K0, ALPHA, A, BETA });
    expect(golden.model.ndm).toBe(2);
    expect(golden.model.ndf).toBe(3);
    expect(golden.steps.length).toBe(10);
    for (const s of golden.steps) expect(s.iterations).toBe(2);
  });

  it("(c) wasm 形态（kind MyDamper）：u_final / steps 等与 golden 最大绝对差 ≤ 1e-14", () => {
    expect(wasmOutcome.steps.length).toBe(10);
    expect(wasmOutcome.u_final.length).toBe(6);
    expect(maxWasmGolden).toBeLessThanOrEqual(1e-14);
    // 参考点：u_final = [0, 0, 0, −9.196640101745747e-19, 5.0, 0.07499828576360193]
    expect(wasmOutcome.u_final[4]).toBeCloseTo(5.0, 12);
    expect(wasmOutcome.u_final[5]).toBeCloseTo(0.07499828576360193, 14);
    console.log(`[M6 gate] wasm vs golden max |diff| = ${maxWasmGolden.toExponential(3)}`);
  });

  it("(d) JS class 形态（kind MyDamperJs）：与 golden ≤ 1e-14，且 wasm vs JS class ≤ 1e-14", () => {
    expect(maxJsGolden).toBeLessThanOrEqual(1e-14);
    expect(maxWasmJs).toBeLessThanOrEqual(1e-14);
    console.log(`[M6 gate] JS class vs golden max |diff| = ${maxJsGolden.toExponential(3)}`);
    console.log(`[M6 gate] wasm vs JS class max |diff| = ${maxWasmJs.toExponential(3)}`);
  });
});
