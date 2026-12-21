// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-04 · 四种静力收敛算法示例（NewtonLineSearch / Broyden / BFGS / KrylovNewton）：
//   node examples/advanced_algorithms.js
//
// 1) Concrete01 受压软化桁架（L=10, A=2；LoadControl 0.5 × 8 步，P=-t）：5 种算法逐步对照，
//    打印每算法迭代数、末态位移/轴力与相对 NewtonRaphson 最大差（应 ≤1e-8）；
// 2) BoucWen 大应变杆（L=1, A=1, α=0, ko=1000, n=10, γ=β=0.5；单步 P=970）：展示 KrylovNewton
//    Anderson 加速迭代数 9 < Newton 10（maxIter=9 时 Newton 失败、KrylovNewton 成功）；
// 3) ArcLength 仅支持 NewtonRaphson / ModifiedNewton（2-DOF Steel01 链 Δs=0.1 × 8 步）：
//    Newton 与 ModifiedNewton 逐步满足 ‖Δu‖=Δs；四种新算法 + ArcLength → badArgs。
import {
  Model,
  Truss,
  Concrete01,
  Steel01,
  BoucWen,
  LoadControl,
  ArcLength,
  NewtonRaphson,
  ModifiedNewton,
  NewtonLineSearch,
  Broyden,
  BFGS,
  KrylovNewton,
} from "fea.js";

const TOL = 1e-10;
const newton = () => new NewtonRaphson({ tol: TOL, maxIter: 50 });
const algorithms = () => [
  ["NewtonRaphson", newton()],
  ["NewtonLineSearch", new NewtonLineSearch({ tol: TOL, maxIter: 50 })],
  ["Broyden", new Broyden({ tol: TOL, maxIter: 50 })],
  ["BFGS", new BFGS({ tol: TOL, maxIter: 50 })],
  ["KrylovNewton", new KrylovNewton({ tol: TOL, maxIter: 50, maxDim: 4 })],
];

let pass = 0;
let total = 0;
function check(ok, msg) {
  total++;
  if (ok) pass++;
  else throw new Error(`FAIL: ${msg}`);
}

function buildConcrete() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  n1.fix("all");
  n2.fix("uy");
  const el = m.addElement(
    new Truss({
      i: n1,
      j: n2,
      A: 2,
      material: new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 }),
    }),
  );
  m.plainPattern().nodalLoad(n2, { fx: -1 });
  return { m, n1, n2, el };
}

function buildBoucWen(load) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  const el = m.addElement(
    new Truss({
      i: n1,
      j: n2,
      A: 1,
      material: new BoucWen({
        alpha: 0,
        ko: 1000,
        n: 10,
        gamma: 0.5,
        beta: 0.5,
        Ao: 1,
        deltaA: 0,
        deltaNu: 0,
        deltaEta: 0,
      }),
    }),
  );
  m.plainPattern().nodalLoad(n2, { fx: load });
  return { m, n1, n2, el };
}

function buildSteelChain() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  const n3 = m.addNode(3, 20, 0);
  n1.fix("all");
  n2.fix("uy");
  n3.fix("uy");
  const steel = () => new Steel01({ Fy: 10, E: 1000, b: 0.05 });
  m.addElement(new Truss({ i: n1, j: n2, A: 2, material: steel() }));
  m.addElement(new Truss({ i: n2, j: n3, A: 1, material: steel() }));
  const p = m.plainPattern();
  p.nodalLoad(n2, { fx: -1 });
  p.nodalLoad(n3, { fx: -0.5 });
  return { m, n1, n2, n3 };
}

function freeResidual(m) {
  const r = m.reactions();
  return Math.hypot(r[2], r[4]);
}

// ---------------- 1) Concrete01 软化 LoadControl ----------------
console.log("1) Concrete01 软化桁架 LoadControl（0.5 × 8 步，P=-t）");
const cRef = buildConcrete();
const cRefAn = cRef.m.analysis("static", {
  integrator: new LoadControl({ stepSize: 0.5 }),
  algorithm: newton(),
});
const cRefIts = [];
const cRefU = [];
for (let k = 0; k < 8; k++) {
  const r = cRefAn.run(1);
  cRefIts.push(r.iterations[0]);
  cRefU.push(cRef.n2.disp()[0]);
}
const cRefN = cRef.el.axialForce();
const cRefR = cRef.m.reactions();
console.log(
  `   NewtonRaphson     its=[${cRefIts.join(",")}]  u_end=${cRefU[7].toExponential(6)}  N_end=${cRefN.toFixed(6)}`,
);
for (const [name, alg] of algorithms().slice(1)) {
  const { m, n2, el } = buildConcrete();
  const an = m.analysis("static", {
    integrator: new LoadControl({ stepSize: 0.5 }),
    algorithm: alg,
  });
  const its = [];
  let maxDu = 0;
  for (let k = 0; k < 8; k++) {
    const r = an.run(1);
    its.push(r.iterations[0]);
    maxDu = Math.max(maxDu, Math.abs(n2.disp()[0] - cRefU[k]));
  }
  const R = m.reactions();
  let maxDr = 0;
  for (let i = 0; i < R.length; i++) maxDr = Math.max(maxDr, Math.abs(R[i] - cRefR[i]));
  const maxDn = Math.abs(el.axialForce() - cRefN);
  console.log(
    `   ${name.padEnd(18)} its=[${its.join(",")}]  u_end=${n2.disp()[0].toExponential(6)}  max|Δu|=${maxDu.toExponential(2)}  max|ΔR|=${maxDr.toExponential(2)}  max|ΔN|=${maxDn.toExponential(2)}`,
  );
  check(maxDu < 1e-8 && maxDr < 1e-8 && maxDn < 1e-8, `${name} Concrete01 diff`);
}

// ---------------- 2) BoucWen 大应变（Krylov 加速） ----------------
console.log("\n2) BoucWen 大应变杆（n=10, P=970；NewtonLineSearch / Broyden / BFGS / KrylovNewton）");
const bwRef = buildBoucWen(970);
const bwRefAn = bwRef.m.analysis("static", {
  integrator: new LoadControl({ stepSize: 1.0 }),
  algorithm: newton(),
});
const bwRefR = bwRefAn.run(1);
const bwU = bwRef.n2.disp()[0];
const bwN = bwRef.el.axialForce();
console.log(
  `   NewtonRaphson      it=${bwRefR.iterations[0]}  u=${bwU.toExponential(8)}  N=${bwN.toFixed(6)}`,
);
let krylovIt = 0;
for (const [name, alg] of algorithms().slice(1)) {
  const { m, n2, el } = buildBoucWen(970);
  const an = m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1.0 }),
    algorithm: alg,
  });
  const r = an.run(1);
  if (name === "KrylovNewton") krylovIt = r.iterations[0];
  const du = Math.abs(n2.disp()[0] - bwU);
  const dn = Math.abs(el.axialForce() - bwN);
  console.log(
    `   ${name.padEnd(18)} it=${r.iterations[0]}  u=${n2.disp()[0].toExponential(8)}  max|Δu|=${du.toExponential(2)}  max|ΔN|=${dn.toExponential(2)}`,
  );
  check(du < 1e-8 && dn < 1e-8, `${name} BoucWen diff`);
}
check(krylovIt < bwRefR.iterations[0], `KrylovNewton should use fewer iterations (${krylovIt} vs ${bwRefR.iterations[0]})`);
// maxIter=9：Newton 失败（需 10 次）而 KrylovNewton 成功（9 次）
{
  const { m, n2 } = buildBoucWen(970);
  const an = m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1.0 }),
    algorithm: new KrylovNewton({ tol: TOL, maxIter: 9, maxDim: 4 }),
  });
  const r = an.run(1);
  check(r.iterations[0] === 9 && Math.abs(n2.disp()[0] - bwU) < 1e-8, "Krylov maxIter=9");
}
{
  const { m, n2 } = buildBoucWen(970);
  const an = m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1.0 }),
    algorithm: new NewtonRaphson({ tol: TOL, maxIter: 9 }),
  });
  let err = null;
  try {
    an.run(1);
  } catch (e) {
    err = e;
  }
  check(err && err.code === "convergence", "Newton maxIter=9 must fail with convergence");
  check(an.time === 0 && n2.disp()[0] === 0, "Newton maxIter=9 rollback");
  console.log(
    `   maxIter=9: KrylovNewton OK (9 次) / NewtonRaphson → ${err.code}（已回滚 time=${an.time}, u=${n2.disp()[0]}）`,
  );
}

// ---------------- 3) ArcLength 仅 NewtonRaphson / ModifiedNewton ----------------
console.log("\n3) ArcLength 仅支持 NewtonRaphson / ModifiedNewton（2-DOF Steel01 Δs=0.1 × 8 步）");
const steelStep = 0.1;
const steelSteps = 8;
const steelRef = buildSteelChain();
const steelRefAn = steelRef.m.analysis("static", {
  integrator: new ArcLength({ step: steelStep }),
  algorithm: new NewtonRaphson({ tol: TOL, maxIter: 60 }),
});
const steelRefT = [];
const steelRefU2 = [];
const steelRefU3 = [];
let sp2 = 0;
let sp3 = 0;
let maxConN = 0;
let maxResN = 0;
for (let k = 0; k < steelSteps; k++) {
  const r = steelRefAn.run(1);
  const u2 = steelRef.n2.disp()[0];
  const u3 = steelRef.n3.disp()[0];
  maxConN = Math.max(maxConN, Math.abs(Math.hypot(u2 - sp2, u3 - sp3) - steelStep));
  maxResN = Math.max(maxResN, freeResidual(steelRef.m));
  steelRefT.push(r.time);
  steelRefU2.push(u2);
  steelRefU3.push(u3);
  sp2 = u2;
  sp3 = u3;
}
check(maxConN <= 1e-12 && maxResN < 1e-8, "ArcLength Newton 2-DOF constraint/residual");
console.log(
  `   NewtonRaphson   Δs=${steelStep}×${steelSteps} t_end=${steelRefT[steelSteps - 1].toFixed(9)} max|‖Δu‖-Δs|=${maxConN.toExponential(2)} maxRes=${maxResN.toExponential(2)}`,
);

const steelMod = buildSteelChain();
const steelModAn = steelMod.m.analysis("static", {
  integrator: new ArcLength({ step: steelStep }),
  algorithm: new ModifiedNewton({ tol: TOL, maxIter: 80 }),
});
let mp2 = 0;
let mp3 = 0;
let maxConM = 0;
let maxDtM = 0;
let maxDuM = 0;
const modIts = [];
for (let k = 0; k < steelSteps; k++) {
  const r = steelModAn.run(1);
  const u2 = steelMod.n2.disp()[0];
  const u3 = steelMod.n3.disp()[0];
  maxConM = Math.max(maxConM, Math.abs(Math.hypot(u2 - mp2, u3 - mp3) - steelStep));
  maxDtM = Math.max(maxDtM, Math.abs(r.time - steelRefT[k]));
  maxDuM = Math.max(maxDuM, Math.abs(u2 - steelRefU2[k]), Math.abs(u3 - steelRefU3[k]));
  modIts.push(r.iterations[0]);
  mp2 = u2;
  mp3 = u3;
}
check(maxConM <= 1e-12 && maxDtM < 1e-8 && maxDuM < 1e-8, "ArcLength Modified 2-DOF constraint");
console.log(
  `   ModifiedNewton  Δs=${steelStep}×${steelSteps} its=[${modIts.join(",")}] max|‖Δu‖-Δs|=${maxConM.toExponential(2)} max|Δt|=${maxDtM.toExponential(2)}`,
);

let rejected = 0;
for (const alg of [
  new NewtonLineSearch({ tol: TOL }),
  new Broyden({ tol: TOL }),
  new BFGS({ tol: TOL }),
  new KrylovNewton({ tol: TOL }),
]) {
  try {
    buildSteelChain().m.analysis("static", { integrator: new ArcLength({ step: steelStep }), algorithm: alg });
  } catch (e) {
    if (e && e.code === "badArgs" && String(e.message).includes("ArcLength supports only NewtonRaphson/ModifiedNewton")) {
      rejected++;
    }
  }
}
check(rejected === 4, "ArcLength + four new algorithms → badArgs");
console.log(`   四种新算法 + ArcLength：${rejected}/4 均报 badArgs（ArcLength supports only NewtonRaphson/ModifiedNewton）`);

console.log(`\nadvanced_algorithms: OK（${pass}/${total} checks）`);
