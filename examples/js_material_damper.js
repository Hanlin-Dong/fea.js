// SPDX-License-Identifier: MIT OR Apache-2.0
// JS class 单轴材料注册（M6-01）：registerUniaxialMaterial + MyDamper（弹性-理想塑性）。
//
//   node examples/js_material_damper.js
//
// 1) 单杆 Truss 位移控制循环：解析 EPP 手算对照（E=1000, Fy=10, εy=0.01, A=1, L=1）。
// 2) 悬臂梁 DispBeamColumn2D + 纤维截面（RectPatch ny=4，每根纤维独立克隆一份 MyDamper）
//    侧向 pushover 10 步（tip uy 每步 +0.05 → 0.5）。
import {
  Model,
  Truss,
  FiberSection,
  RectPatch,
  DispBeamColumn2D,
  Lobatto,
  DisplacementControl,
  NewtonRaphson,
  registerUniaxialMaterial,
} from "fea.js";

// MyDamper 原型：状态全部存于实例自有属性（proto 仅放初始默认值）；方法以 this = 实例 调用。
const MyDamperProto = {
  trial: 0,
  commitStrain: 0,
  epsP: 0,
  commitEpsP: 0,
  sig: 0,
  commitSig: 0,
  tan: 0,
  commitTan: 0,

  setTrialStrain(strain, rate) {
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
    // 每个纤维/单元独立状态：Object.create 保留原型 + 复制自有数值状态
    const c = Object.create(MyDamperProto);
    Object.assign(c, this);
    return c;
  },
};

registerUniaxialMaterial("MyDamper", MyDamperProto);
console.log("registered MyDamper (E, Fy) as JS uniaxial material");

// 1) 单杆 Truss：弹性-理想塑性循环（位移控制）
{
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  const el = m.addElement(
    new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper", E: 1000, Fy: 10 } }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 1 });

  const segments = [
    [0.005, 0.005, 5],
    [0.005, 0.01, 10],
    [0.01, 0.02, 10],
    [-0.015, 0.005, -5],
    [-0.015, -0.01, -10],
  ];
  console.log("\nTruss cyclic (E=1000, Fy=10, εy=0.01, A=1, L=1):");
  console.log("step   du        ux        N(calc)   N(exact)  iterations");
  let step = 0;
  for (const [du, u, nExact] of segments) {
    const an = m.analysis("static", {
      integrator: new DisplacementControl({ node: n2, dof: "ux", step: du }),
      algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
    });
    const res = an.run(1);
    step += 1;
    const ux = n2.disp()[0];
    const n = el.axialForce();
    console.log(
      `${String(step).padStart(4)}  ${du.toFixed(3).padStart(8)}  ${ux.toFixed(6).padStart(9)}  ` +
        `${n.toFixed(4).padStart(9)}  ${nExact.toFixed(1).padStart(9)}  [${res.iterations}]`,
    );
    if (Math.abs(ux - u) > 1e-9 || Math.abs(n - nExact) > 1e-8) {
      throw new Error(`unexpected Truss response at step ${step}: ux=${ux}, N=${n}`);
    }
  }
}

// 2) 纤维悬臂梁 pushover：DispBeamColumn2D + FiberSection(RectPatch ny=4, MyDamper)
{
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  n1.fix("all");
  const sec = new FiberSection({
    patches: [
      new RectPatch({
        yI: -1,
        zI: -1,
        yJ: 1,
        zJ: 1,
        ny: 4,
        nz: 1,
        material: { kind: "MyDamper", E: 1000, Fy: 5 },
      }),
    ],
  });
  const el = m.addElement(
    new DispBeamColumn2D({ i: n1, j: n2, section: sec, integration: new Lobatto({ points: 5 }) }),
  );
  m.plainPattern().nodalLoad(n2, { fy: 1 });
  const an = m.analysis("static", {
    integrator: new DisplacementControl({ node: n2, dof: "uy", step: 0.05 }),
    algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 40 }),
  });
  console.log("\nFiber cantilever pushover (L=10, RectPatch ny=4 MyDamper E=1000 Fy=5):");
  console.log("step   uy        baseFX    baseM     iters");
  for (let k = 1; k <= 10; k++) {
    const res = an.run(1);
    if (k === 1 || k === 5 || k === 10 || k % 2 === 0) {
      const r = m.reactions();
      const f = el.force();
      console.log(
        `${String(k).padStart(4)}  ${n2.disp()[1].toFixed(6).padStart(9)}  ` +
          `${(-r[0]).toFixed(4).padStart(9)}  ${r[2].toFixed(4).padStart(9)}  [${res.iterations}]`,
      );
      void f;
    }
  }
  const tip = n2.disp()[1];
  const r = m.reactions();
  console.log(`final tip uy = ${tip.toFixed(6)}, base shear = ${(-r[0]).toFixed(4)}, base moment = ${r[2].toFixed(4)}`);
  for (const v of [tip, r[0], r[1], r[2]]) {
    if (!Number.isFinite(v)) throw new Error("non-finite response");
  }
}

console.log("\nOK: JS class material solved both Truss and fiber-section cantilever.");
