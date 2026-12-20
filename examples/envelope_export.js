// SPDX-License-Identifier: MIT OR Apache-2.0
// 包络记录器（EnvelopeRecorder）+ 二进制矩阵导出（M3-06）。
//
//   node examples/envelope_export.js
//
// 模型：SDOF（Truss A=1 E=100，节点 2 质量 m=1，uy 固定，F=1 恒载，rayleigh alphaM=0.2），dt=0.05 × 20 步。
// 演示：
//   - m.envelopeRecorder({ node, dof, response? }) → max()/maxTime()/min()/minTime()/absMax()/absMaxTime()/length/clear()
//   - m.envelopeRecorder({ element, field: "axialForce" })
//   - m.systemMatrix({ binary: true }) / m.massMatrix({ binary: true }) → ArrayBuffer（COO little-endian）
//     布局：u32 n | u32 nnz | f64 values[nnz] | u32 rows[nnz] | u32 cols[nnz]（values 偏移 8）。
import { Model, Elastic, Truss, ConstantSeries, Newmark } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 1, 0);
n1.fix("all");
n2.fix("uy");
n2.mass({ ux: 1 });
const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 1 });
m.rayleigh({ alphaM: 0.2 });

const envUx = m.envelopeRecorder({ node: n2, dof: "ux" });
const envAxial = m.envelopeRecorder({ element: el, field: "axialForce" });

const a = m.analysis("transient", { dt: 0.05, integrator: new Newmark() });
a.run(20);

console.log(`ux 采样步数: ${envUx.length}`);
console.log(`ux max = ${envUx.max().toExponential(6)} @ t=${envUx.maxTime().toFixed(2)}`);
console.log(`ux min = ${envUx.min().toExponential(6)} @ t=${envUx.minTime().toFixed(2)}`);
console.log(`ux absMax = ${envUx.absMax().toExponential(6)} @ t=${envUx.absMaxTime().toFixed(2)}`);
console.log(`axialForce max = ${envAxial.max().toExponential(6)}  min = ${envAxial.min().toExponential(6)}`);

const buf = m.systemMatrix({ binary: true });
const dv = new DataView(buf);
const n = dv.getUint32(0, true);
const nnz = dv.getUint32(4, true);
const values = new Float64Array(buf, 8, nnz);
const rows = new Uint32Array(buf, 8 + 8 * nnz, nnz);
const cols = new Uint32Array(buf, 8 + 12 * nnz, nnz);
console.log(`\nsystemMatrix(binary): n=${n} nnz=${nnz} bytes=${buf.byteLength}（= 8 + 16·nnz）`);
for (let k = 0; k < Math.min(nnz, 6); k++) {
  console.log(`  K[${rows[k]},${cols[k]}] = ${values[k].toExponential(6)}`);
}

const mbuf = m.massMatrix({ binary: true });
const mdv = new DataView(mbuf);
console.log(
  `massMatrix(binary): n=${mdv.getUint32(0, true)} nnz=${mdv.getUint32(4, true)} bytes=${mbuf.byteLength}`,
);
