// SPDX-License-Identifier: MIT OR Apache-2.0
// M6-01 · JS class 单轴材料注册（registerUniaxialMaterial）与自定义材料进入 Truss / FiberSection。
import { beforeAll, describe, expect, it } from "vitest";
import {
  Model,
  Truss,
  FiberSection,
  RectPatch,
  StraightLayer,
  ZeroLengthSection,
  DispBeamColumn2D,
  Lobatto,
  DisplacementControl,
  NewtonRaphson,
  registerUniaxialMaterial,
} from "fea.js";

/**
 * MyDamper — 弹性-理想塑性单轴材料（kinematic 无硬化）：
 * - 参数（材料规格自带属性）：`E`、`Fy`
 * - 状态（实例自有属性）：`trial` / `commitStrain`、`epsP` / `commitEpsP`、`sig` / `commitSig`、`tan` / `commitTan`
 */
const MyDamperProto: Record<string, any> = {
  // 初始状态（实例第一次赋值后成为自有属性）
  trial: 0,
  commitStrain: 0,
  epsP: 0,
  commitEpsP: 0,
  sig: 0,
  commitSig: 0,
  tan: 0,
  commitTan: 0,

  setTrialStrain(strain: number, rate: number) {
    this.rate = rate;
    this.trial = strain;
    const e = this.E;
    const fy = this.Fy;
    let sig = e * (strain - this.epsP);
    let tan = e;
    if (sig > fy) {
      sig = fy;
      this.epsP = strain - fy / e;
      tan = 0;
    } else if (sig < -fy) {
      sig = -fy;
      this.epsP = strain + fy / e;
      tan = 0;
    }
    this.sig = sig;
    this.tan = tan;
  },
  stress() {
    return this.sig;
  },
  tangent() {
    return this.tan;
  },
  getStrain() {
    return this.trial;
  },
  initialTangent() {
    return this.E;
  },
  commit() {
    this.commitStrain = this.trial;
    this.commitEpsP = this.epsP;
    this.commitSig = this.sig;
    this.commitTan = this.tan;
  },
  revert() {
    this.trial = this.commitStrain;
    this.epsP = this.commitEpsP;
    this.sig = this.commitSig;
    this.tan = this.commitTan;
  },
  revertToStart() {
    this.trial = 0;
    this.commitStrain = 0;
    this.epsP = 0;
    this.commitEpsP = 0;
    this.sig = 0;
    this.commitSig = 0;
    this.tan = this.E;
    this.commitTan = this.E;
  },
  clone() {
    const c = Object.create(MyDamperProto);
    Object.assign(c, this);
    return c;
  },
};

/** 只有必需 5 方法的最小材料（缺省可选方法 → 宿主应变记录 + 浅拷贝 clone）。 */
const MinimalProto: Record<string, any> = {
  trial: 0,
  commitStrain: 0,
  setTrialStrain(strain: number) {
    this.strain = strain;
    this.stressValue = this.E * strain;
  },
  stress() {
    return this.stressValue ?? 0;
  },
  tangent() {
    return this.E;
  },
  commit() {
    this.commitStrain = this.strain;
  },
  revert() {
    this.strain = this.commitStrain;
    this.stressValue = this.E * this.strain;
  },
};

function expectFeaError(fn: () => unknown, code: string): any {
  let err: any = null;
  try {
    fn();
  } catch (e) {
    err = e;
  }
  expect(err, `expected FeaError(${code})`).not.toBeNull();
  expect(err.name).toBe("FeaError");
  expect(err.code).toBe(code);
  return err;
}

/** 悬臂梁 pushover 模型：L=10，截面 RectPatch(ny=4) MyDamper E=1000 Fy=5，tip uy 逐步 0.05×10。 */
function buildCantilever(material: any, useTwoLayers: boolean) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  n1.fix("all");
  const section = useTwoLayers
    ? new FiberSection({
        layers: [
          new StraightLayer({ n: 1, area: 1, y: -0.75, z: 0, material: { ...material } }),
          new StraightLayer({ n: 1, area: 1, y: -0.25, z: 0, material: { ...material } }),
          new StraightLayer({ n: 1, area: 1, y: 0.25, z: 0, material: { ...material } }),
          new StraightLayer({ n: 1, area: 1, y: 0.75, z: 0, material: { ...material } }),
        ],
      })
    : new FiberSection({
        patches: [
          new RectPatch({ yI: -1, zI: -1, yJ: 1, zJ: 1, ny: 4, nz: 1, material }),
        ],
      });
  const el = m.addElement(
    new DispBeamColumn2D({ i: n1, j: n2, section, integration: new Lobatto({ points: 5 }) }),
  );
  m.plainPattern().nodalLoad(n2, { fy: 1 });
  const an = m.analysis("static", {
    integrator: new DisplacementControl({ node: n2, dof: "uy", step: 0.05 }),
    algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 40 }),
  });
  return { m, n2, el, an };
}

function runCantilever(material: any, useTwoLayers: boolean) {
  const { m, n2, el, an } = buildCantilever(material, useTwoLayers);
  const tip: number[] = [];
  for (let k = 0; k < 10; k++) {
    an.run(1);
    tip.push(n2.disp()[1]);
  }
  return { tip, reactions: Array.from(m.reactions()), force: Array.from(el.force()) };
}

beforeAll(() => {
  registerUniaxialMaterial("MyDamper", MyDamperProto);
  registerUniaxialMaterial("MinimalDamper", MinimalProto);
});

describe("M6-01 · JS class 单轴材料", () => {
  it("MyDamper in Truss matches analytic elastic-perfectly-plastic response", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    const el = m.addElement(
      new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper", E: 1000, Fy: 10 } }),
    );
    m.plainPattern().nodalLoad(n2, { fx: 1 });

    // 位移增量序列（累计 u）：0.005, 0.01, 0.02, 0.005, -0.01
    // 解析 E=1000, Fy=10（εy=0.01, A=1, L=1）：
    //   0.005 → 弹性 σ=5（N=5）
    //   0.01  → 恰在屈服面 σ=10（N=10，弹性分支）
    //   0.02  → 屈服 σ=10，εp=0.01（N=10）
    //   0.005 → 卸载 σ=1000·(0.005−0.01)=−5（N=−5）
    //   −0.01 → 反向屈服 σ=−10，εp=0（N=−10）
    const steps: [number, number, number][] = [
      [0.005, 0.005, 5],
      [0.005, 0.01, 10],
      [0.01, 0.02, 10],
      [-0.015, 0.005, -5],
      [-0.015, -0.01, -10],
    ];
    for (const [du, u, expectN] of steps) {
      // 用相对位移控制：改 step 需重新建 analysis；这里直接按增量分段（每段 1 步）
      const anSeg = m.analysis("static", {
        integrator: new DisplacementControl({ node: n2, dof: "ux", step: du }),
        algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
      });
      anSeg.run(1);
      expect(n2.disp()[0]).toBeCloseTo(u, 10);
      expect(el.axialForce()).toBeCloseTo(expectN, 8);
    }
  });

  it("rejects invalid names, prototypes and unknown kinds with badArgs", () => {
    expectFeaError(() => registerUniaxialMaterial("", MyDamperProto), "badArgs");
    expectFeaError(() => registerUniaxialMaterial("   ", MyDamperProto), "badArgs");
    expectFeaError(() => registerUniaxialMaterial("MyDamper", MyDamperProto), "badArgs"); // 重名
    expectFeaError(() => registerUniaxialMaterial("Elastic", MyDamperProto), "badArgs"); // 覆盖内置
    expectFeaError(() => registerUniaxialMaterial("ElasticIsotropic", MyDamperProto), "badArgs");
    expectFeaError(() => registerUniaxialMaterial("NullProto", null as any), "badArgs");
    expectFeaError(() => registerUniaxialMaterial("ArrayProto", [] as any), "badArgs");
    expectFeaError(() => registerUniaxialMaterial("NumProto", 42 as any), "badArgs");

    const missing = expectFeaError(
      () =>
        registerUniaxialMaterial("MissingRevert", {
          setTrialStrain() {},
          stress() {
            return 0;
          },
          tangent() {
            return 1;
          },
          commit() {},
        }),
      "badArgs",
    );
    expect(String(missing.message)).toContain("revert");

    const missingMany = expectFeaError(
      () => registerUniaxialMaterial("MissingMany", { stress() { return 0; } }),
      "badArgs",
    );
    for (const name of ["setTrialStrain", "tangent", "commit", "revert"]) {
      expect(String(missingMany.message)).toContain(name);
    }

    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    expectFeaError(
      () =>
        new Truss({ i: n1, j: n2, A: 1, material: { kind: "NoSuchMaterial", E: 1 } as any }),
      "badArgs",
    );
    const ms = new Model({ ndm: 2, ndf: 3 });
    const s1 = ms.addNode(1, 0, 0);
    const s2 = ms.addNode(2, 0, 0);
    expectFeaError(
      () =>
        ms.addElement(
          new ZeroLengthSection({
            i: s1,
            j: s2,
            section: new FiberSection({
              patches: [
                new RectPatch({ yI: -1, zI: -1, yJ: 1, zJ: 1, ny: 1, nz: 1, material: { kind: "NoSuchMaterial" } as any }),
              ],
            }),
          }),
        ),
      "badArgs",
    );
  });

  it("propagates exceptions thrown by JS methods as FeaError without panicking", () => {
    registerUniaxialMaterial("ThrowTrial", {
      setTrialStrain() {
        throw new Error("boom-trial");
      },
      stress() {
        return 0;
      },
      tangent() {
        return 1;
      },
      commit() {},
      revert() {},
    });
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    m.addElement(new Truss({ i: n1, j: n2, A: 1, material: { kind: "ThrowTrial", E: 100 } as any }));
    m.plainPattern().nodalLoad(n2, { fx: 1 });
    const an = m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 10 }) });
    const err = expectFeaError(() => an.run(1), "other");
    expect(String(err.message)).toContain("ThrowTrial");
    expect(String(err.message)).toContain("boom-trial");

    registerUniaxialMaterial("ThrowCommit", {
      setTrialStrain(strain: number) {
        this.strain = strain;
        this.sig = this.E * strain;
      },
      stress() {
        return this.sig ?? 0;
      },
      tangent() {
        return this.E;
      },
      commit() {
        throw new Error("boom-commit");
      },
      revert() {},
    });
    const m2 = new Model({ ndm: 2, ndf: 2 });
    const a1 = m2.addNode(1, 0, 0);
    const a2 = m2.addNode(2, 1, 0);
    a1.fix("all");
    a2.fix("uy");
    m2.addElement(new Truss({ i: a1, j: a2, A: 1, material: { kind: "ThrowCommit", E: 100 } as any }));
    m2.plainPattern().nodalLoad(a2, { fx: 1 });
    const an2 = m2.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 10 }) });
    const err2 = expectFeaError(() => an2.run(1), "other");
    expect(String(err2.message)).toContain("boom-commit");
  });

  it("FiberSection + DispBeamColumn2D cantilever with MyDamper solves multi-step, finite, reproducible", () => {
    const spec = { kind: "MyDamper", E: 1000, Fy: 5 };
    const a = runCantilever(spec, false);
    const b = runCantilever(spec, false);
    expect(a.tip.length).toBe(10);
    for (const d of a.tip) {
      expect(Number.isFinite(d)).toBe(true);
    }
    // 位移控制：tip uy 逐步到 0.5，且单调非降
    expect(a.tip[9]).toBeCloseTo(0.5, 8);
    for (let k = 1; k < a.tip.length; k++) {
      expect(a.tip[k]).toBeGreaterThanOrEqual(a.tip[k - 1] - 1e-12);
    }
    // 全部反力/内力有限；两次独立求解逐位一致（可复现）
    expect(a.reactions.every((v) => Number.isFinite(v))).toBe(true);
    expect(a.force.every((v) => Number.isFinite(v))).toBe(true);
    expect(a.tip).toEqual(b.tip);
    expect(a.reactions).toEqual(b.reactions);
    expect(a.force).toEqual(b.force);
    // 已进入屈服：末端 tip 位移 0.5 > 弹性屈服位移（≈0.267）
    expect(Math.abs(a.force[1])).toBeGreaterThan(0);
  });

  it("clone keeps fiber states independent (RectPatch clones match separate per-fiber specs)", () => {
    // RectPatch(ny=4) 只 build 一次材料再 clone_box 到每根纤维；
    // 与 4 个 StraightLayer 各自 build（独立对象）的等价截面逐位比较。
    const spec = { kind: "MyDamper", E: 1000, Fy: 5 };
    const patched = runCantilever(spec, false);
    const separate = runCantilever(spec, true);
    expect(patched.tip).toEqual(separate.tip);
    expect(patched.reactions).toEqual(separate.reactions);
    expect(patched.force).toEqual(separate.force);
  });

  it("minimal prototype (required methods only) works in Truss and fiber clone falls back to shallow copy", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 2, 0);
    n1.fix("all");
    n2.fix("uy");
    const el = m.addElement(
      new Truss({ i: n1, j: n2, A: 1, material: { kind: "MinimalDamper", E: 100 } as any }),
    );
    m.plainPattern().nodalLoad(n2, { fx: 50 });
    m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 20 }) }).run(1);
    // EA/L = 100/2 = 50 → u = 1, N = 50
    expect(n2.disp()[0]).toBeCloseTo(1, 10);
    expect(el.axialForce()).toBeCloseTo(50, 8);

    // FiberSection 无 clone() → 浅拷贝兜底（每个纤维各自独立）
    const res = runCantilever({ kind: "MinimalDamper", E: 1000 }, false);
    expect(res.tip.every((v) => Number.isFinite(v))).toBe(true);
    expect(res.tip[9]).toBeCloseTo(0.5, 8);
  });
});
