// SPDX-License-Identifier: MIT OR Apache-2.0
// M6-03 · WASM 插件运行时（loadWasmPlugin：uniaxial my-damper + element truss2）+ 宿主 JsElement 适配。
// 读取已构建产物：apps/web/public/plugins/{my-damper,truss2}/{plugin.wasm,manifest.json}、
// tests/assets/plugins/bad-abi.wasm（pnpm build:plugins 生成并入库）。
import { beforeAll, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { createServer } from "node:http";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  Model,
  Elastic,
  Truss,
  DisplacementControl,
  LoadControl,
  NewtonRaphson,
  loadWasmPlugin,
} from "fea.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const repoRoot = path.resolve(here, "..", "..");
const MY_DAMPER_WASM = path.join(repoRoot, "apps", "web", "public", "plugins", "my-damper", "plugin.wasm");
const MY_DAMPER_MANIFEST = JSON.parse(
  readFileSync(path.join(repoRoot, "apps", "web", "public", "plugins", "my-damper", "manifest.json"), "utf8"),
);
const TRUSS2_WASM = path.join(repoRoot, "apps", "web", "public", "plugins", "truss2", "plugin.wasm");
const TRUSS2_MANIFEST = JSON.parse(
  readFileSync(path.join(repoRoot, "apps", "web", "public", "plugins", "truss2", "manifest.json"), "utf8"),
);
const BAD_ABI_WASM = path.join(repoRoot, "tests", "assets", "plugins", "bad-abi.wasm");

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

async function expectAsyncFeaError(p: Promise<unknown>, code: string): Promise<any> {
  let err: any = null;
  try {
    await p;
  } catch (e) {
    err = e;
  }
  expect(err, `expected FeaError(${code})`).not.toBeNull();
  expect(err.name).toBe("FeaError");
  expect(err.code).toBe(code);
  return err;
}

/** COO 导出 → 稠密 n×n（Float64Array）。 */
function denseFromSystemMatrix(coo: any): number[][] {
  const n = Number(coo.n);
  const dense: number[][] = Array.from({ length: n }, () => new Array(n).fill(0));
  const vals = coo.values;
  const rows = coo.rowIndices;
  const cols = coo.colIndices;
  for (let k = 0; k < vals.length; k++) dense[rows[k]][cols[k]] += vals[k];
  return dense;
}

let uniaxialInfo: any;
let elementInfo: any;

beforeAll(async () => {
  uniaxialInfo = await loadWasmPlugin(readFileSync(MY_DAMPER_WASM), { manifest: MY_DAMPER_MANIFEST });
  elementInfo = await loadWasmPlugin(readFileSync(TRUSS2_WASM), { manifest: TRUSS2_MANIFEST });
});

describe("M6-03 · WASM 插件运行时（my-damper uniaxial）", () => {
  it("loadWasmPlugin 加载 my-damper：元数据与 manifest 一致", () => {
    expect(uniaxialInfo).toEqual({
      name: "MyDamper",
      kind: "uniaxial",
      materials: ["MyDamper"],
      abiVersion: 1,
    });
  });

  it("MyDamper 单步（Truss + DisplacementControl）应力/切线/轴力与插件公式一致", () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    const el = m.addElement(
      new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper" } as any }),
    );
    m.plainPattern().nodalLoad(n2, { fx: 1 });

    // 初始切线 = K0 = 100（全局 2×2 轴向块）
    const k0 = denseFromSystemMatrix(m.systemMatrix());
    expect(k0[0][0]).toBeCloseTo(100, 12);
    expect(k0[0][2]).toBeCloseTo(-100, 12);
    expect(k0[1][1]).toBeCloseTo(0, 12);

    const an = m.analysis("static", {
      solver: "bandGeneral",
      integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
      algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 30 }),
    });
    const res: any = an.run(1);
    expect(res.ok).toBe(true);
    expect(res.steps).toBe(1);
    expect(n2.disp()[0]).toBeCloseTo(0.01, 12);
    // stress(0.01) = 0.9952736318407962（plugins/my-damper 公式）
    expect(el.axialForce()).toBeCloseTo(0.9952736318407962, 14);
    // 全局节点力 = [−N, 0, N, 0]
    const f = Array.from(el.force());
    expect(f[0]).toBeCloseTo(-0.9952736318407962, 12);
    expect(f[2]).toBeCloseTo(0.9952736318407962, 12);
    // 提交后 systemMatrix 切线按 M6-02 `tangent()` 语义（de = 0，z_commit = 0.01/1.005）
    const kPost = denseFromSystemMatrix(m.systemMatrix());
    const zc = 0.01 / 1.005;
    const tangentPost = 0.05 * 100 + (1 - 0.05) * 100 * (1 - zc * 0.5);
    expect(kPost[0][0]).toBeCloseTo(tangentPost, 10);
  });

  it("ABI 不匹配 / 坏字节 / 缺导出 / 非法选项：FeaError（name + code）", async () => {
    const bad = await expectAsyncFeaError(loadWasmPlugin(readFileSync(BAD_ABI_WASM)), "abiMismatch");
    expect(String(bad.message)).toContain("999");
    expect(String(bad.message)).toContain("1");

    const bytesErr = await expectAsyncFeaError(loadWasmPlugin(new Uint8Array([0, 1, 2, 3])), "abiMismatch");
    expect(String(bytesErr.message)).toMatch(/wasm/i);

    // truss2（element wasm）被当 uniaxial 加载 → 缺必需导出 feajs_create → abiMismatch
    const wrongKind = await expectAsyncFeaError(loadWasmPlugin(readFileSync(TRUSS2_WASM)), "abiMismatch");
    expect(String(wrongKind.message)).toContain("feajs_create");

    // manifest 名与插件导出名不一致 → abiMismatch
    const mismatchName = await expectAsyncFeaError(
      loadWasmPlugin(readFileSync(MY_DAMPER_WASM), {
        manifest: { name: "my-damper", abi_version: 1, kind: "uniaxial", materials: [{ name: "Other", kind: "uniaxial" }] },
      }),
      "abiMismatch",
    );
    expect(String(mismatchName.message)).toContain("MyDamper");
    expect(String(mismatchName.message)).toContain("Other");

    // manifest abi_version ≠ 1 → abiMismatch
    await expectAsyncFeaError(
      loadWasmPlugin(readFileSync(MY_DAMPER_WASM), {
        manifest: { name: "my-damper", abi_version: 2, kind: "uniaxial", materials: [{ name: "MyDamper", kind: "uniaxial" }] },
      }),
      "abiMismatch",
    );

    // 非法选项 / 非法 kind / 非法 source 类型 → badArgs
    await expectAsyncFeaError(loadWasmPlugin(readFileSync(MY_DAMPER_WASM), { foo: 1 } as any), "badArgs");
    await expectAsyncFeaError(loadWasmPlugin(readFileSync(MY_DAMPER_WASM), { kind: "truss" } as any), "badArgs");
    await expectAsyncFeaError(loadWasmPlugin(42 as any), "badArgs");

    // 同进程重复加载同名材料（registerUniaxialMaterial 原重名 badArgs）：现为幂等——
    // 缓存命中返回同一 info（仍成功、不重复注册/不抛错）。
    const dup = await loadWasmPlugin(readFileSync(MY_DAMPER_WASM), { manifest: MY_DAMPER_MANIFEST });
    expect(dup).toBe(uniaxialInfo);
    expect(dup).toEqual({
      name: "MyDamper",
      kind: "uniaxial",
      materials: ["MyDamper"],
      abiVersion: 1,
    });
  });

  it("恶意规格注入 __h（0/4/8/1053072）不能覆盖内部句柄：与无 __h 结果逐位一致", () => {
    const run = (spec: any) => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, 1, 0);
      n1.fix("all");
      n2.fix("uy");
      const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: spec }));
      m.plainPattern().nodalLoad(n2, { fx: 1 });
      const k0 = denseFromSystemMatrix(m.systemMatrix());
      const an = m.analysis("static", {
        solver: "bandGeneral",
        integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
        algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 30 }),
      });
      const res: any = an.run(1);
      expect(res.ok).toBe(true);
      return {
        k00: k0[0][0],
        k02: k0[0][2],
        k11: k0[1][1],
        axial: el.axialForce(),
        force: Array.from(el.force()),
      };
    };
    const base = run({ kind: "MyDamper" });
    expect(base.k00).toBeCloseTo(100, 12);
    expect(base.k02).toBeCloseTo(-100, 12);
    expect(base.k11).toBeCloseTo(0, 12);
    expect(base.axial).toBeCloseTo(0.9952736318407962, 14);
    for (const h of [0, 4, 8, 1053072]) {
      const got = run({ kind: "MyDamper", __h: h });
      expect(got.k00, `__h=${h}`).toBeCloseTo(base.k00, 12);
      expect(got.k02, `__h=${h}`).toBeCloseTo(base.k02, 12);
      expect(got.k11, `__h=${h}`).toBeCloseTo(base.k11, 12);
      expect(got.axial, `__h=${h}`).toBeCloseTo(base.axial, 14);
      expect(got.force, `__h=${h}`).toEqual(base.force);
    }
  });
});

describe("M6-03 · loadWasmPlugin 幂等/缓存（bytes / URL / 重名策略）", () => {
  const oneStepAxial = () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper" } as any }));
    m.plainPattern().nodalLoad(n2, { fx: 1 });
    const an = m.analysis("static", {
      solver: "bandGeneral",
      integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
      algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 30 }),
    });
    const res: any = an.run(1);
    expect(res.ok).toBe(true);
    return Array.from(el.force());
  };

  it("同一 bytes 连续两次调用：均成功、返回同一 info、数值一致；同 wasm 不同 name → abiMismatch", async () => {
    const bytes = new Uint8Array(readFileSync(MY_DAMPER_WASM));
    const before = oneStepAxial();
    const a = await loadWasmPlugin(bytes, { manifest: MY_DAMPER_MANIFEST });
    expect(a).toBe(uniaxialInfo);
    const b = await loadWasmPlugin(bytes, { manifest: MY_DAMPER_MANIFEST });
    expect(b).toBe(a);
    expect(b).toBe(uniaxialInfo);
    expect(oneStepAxial()).toEqual(before);
    // 无 manifest 名（仅按导出名）：仍命中/幂等，不重复注册、不抛错
    const c = await loadWasmPlugin(bytes, { kind: "uniaxial" });
    expect(c).toEqual({ name: "MyDamper", kind: "uniaxial", materials: ["MyDamper"], abiVersion: 1 });
    // 同一 wasm 但 manifest 要求不同 name：导出名不一致 → abiMismatch（不会注册/覆盖）
    const err = await expectAsyncFeaError(
      loadWasmPlugin(bytes, {
        manifest: { ...MY_DAMPER_MANIFEST, materials: [{ name: "Other", kind: "uniaxial" }] },
      }),
      "abiMismatch",
    );
    expect(String(err.message)).toContain("MyDamper");
    expect(String(err.message)).toContain("Other");
  });

  it("同一 URL 连续两次调用：只 fetch 一次、返回同一 info、数值一致", async () => {
    const body = readFileSync(MY_DAMPER_WASM);
    let hits = 0;
    const server = createServer((_req: any, res: any) => {
      hits++;
      res.writeHead(200, { "content-type": "application/wasm", "content-length": body.length });
      res.end(body);
    });
    await new Promise<void>((resolve) => server.listen(0, "127.0.0.1", resolve));
    const addr = server.address();
    const port = typeof addr === "object" && addr ? addr.port : 0;
    const url = `http://127.0.0.1:${port}/plugin.wasm`;
    try {
      const before = oneStepAxial();
      const a = await loadWasmPlugin(url, { manifest: MY_DAMPER_MANIFEST });
      const b = await loadWasmPlugin(url, { manifest: MY_DAMPER_MANIFEST });
      expect(b).toBe(a);
      expect(b).toEqual({ name: "MyDamper", kind: "uniaxial", materials: ["MyDamper"], abiVersion: 1 });
      expect(hits).toBe(1);
      expect(oneStepAxial()).toEqual(before);
      // 不同 name（同一 URL）：未命中缓存键 → 重新取 wasm 后发现导出名不匹配 → abiMismatch
      const err = await expectAsyncFeaError(
        loadWasmPlugin(url, {
          manifest: { ...MY_DAMPER_MANIFEST, materials: [{ name: "Other", kind: "uniaxial" }] },
        }),
        "abiMismatch",
      );
      expect(String(err.message)).toContain("Other");
    } finally {
      await new Promise<void>((resolve) => server.close(() => resolve()));
    }
  });

  it("重复加载 truss2（同一 bytes）：返回同一 info，不重复注册", async () => {
    const again = await loadWasmPlugin(readFileSync(TRUSS2_WASM), { manifest: TRUSS2_MANIFEST });
    expect(again).toBe(elementInfo);
  });
});

describe("M6-03 · 自定义单元插件 truss2（宿主 JsElement 适配）", () => {
  it("loadWasmPlugin 加载 truss2：元数据 + 注册 Truss2（kind=element）", () => {
    expect(elementInfo).toEqual({
      name: "Truss2",
      kind: "element",
      elements: ["Truss2"],
      abiVersion: 1,
    });
  });

  it("kt = 0 退化为内置 Truss；kt > 0 横向刚度生效；解析解与 systemMatrix / ElementRef.force 一致", () => {
    // (A) 水平杆 (0,0)→(2,0)，L=2，ka=100, kt=0 等价内置 Truss E*A/L=100（A=1, E=200）；
    //     横向 uy 固定（kt=0 无横向刚度，否则 2D 模型奇异）
    const ka = 100;
    const L = 2;
    const F = 10;

    const build = (kind: "Truss2" | "Truss") => {
      const m = new Model({ ndm: 2, ndf: 2 });
      const n1 = m.addNode(1, 0, 0);
      const n2 = m.addNode(2, L, 0);
      n1.fix("all");
      n2.fix("uy");
      const el =
        kind === "Truss2"
          ? m.addElement({ kind: "Truss2", nodes: [n1, n2], ka, kt: 0 })
          : m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: ka * L }) }));
      m.plainPattern().nodalLoad(n2, { fx: F });
      const an = m.analysis("static", { solver: "bandGeneral" });
      an.run(1);
      return {
        m,
        n2,
        el,
        disp: Array.from(n2.disp()),
        force: Array.from(el.force()),
        K: denseFromSystemMatrix(m.systemMatrix()),
      };
    };

    const plug0 = build("Truss2");
    const builtin = build("Truss");
    // 轴向伸长 u = F/ka = 0.1
    expect(plug0.disp[0]).toBeCloseTo(F / ka, 12);
    expect(plug0.disp[0]).toBeCloseTo(builtin.disp[0], 12);
    expect(plug0.disp[1]).toBeCloseTo(0, 12);
    // 全局节点力 = [−F, 0, F, 0]
    expect(plug0.force).toEqual(builtin.force);
    expect(plug0.force[0]).toBeCloseTo(-F, 10);
    expect(plug0.force[2]).toBeCloseTo(F, 10);
    // 4×4 K：kt=0 → ka·e·eᵀ 块（e=(1,0) → 轴向 100、横向 0）；与内置 Truss 相同
    const Kax = ka;
    for (let r = 0; r < 4; r++) {
      for (let c = 0; c < 4; c++) {
        const trans = (r === 1 || r === 3) || (c === 1 || c === 3);
        const sr = r < 2 ? 1 : -1;
        const sc = c < 2 ? 1 : -1;
        const wantK = trans ? 0 : sr * sc * Kax;
        expect(plug0.K[r][c]).toBeCloseTo(wantK, 10);
        expect(plug0.K[r][c]).toBeCloseTo(builtin.K[r][c], 9);
      }
    }

    // (B) 倾斜杆 (0,0)→(3,4)，e=(0.6,0.8), t=(−0.8,0.6)，ka=100, kt=40 > 0：
    //     A = ka e eᵀ + kt t tᵀ 满秩；f=(2,1) → u = A⁻¹ f
    const ex = 0.6;
    const ey = 0.8;
    const kt = 40;
    const tx = -ey;
    const ty = ex;
    const a00 = ka * ex * ex + kt * tx * tx;
    const a01 = ka * ex * ey + kt * tx * ty;
    const a11 = ka * ey * ey + kt * ty * ty;
    const det = a00 * a11 - a01 * a01;
    const fx = 2;
    const fy = 1;
    const ux = (a11 * fx - a01 * fy) / det;
    const uy = (-a01 * fx + a00 * fy) / det;

    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 3, 4);
    n1.fix("all");
    const el = m.addElement({ kind: "Truss2", nodes: [n1, n2], ka, kt });
    m.plainPattern().nodalLoad(n2, { fx, fy });
    const an = m.analysis("static", { solver: "bandGeneral", algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 10 }) });
    an.run(1);
    expect(n2.disp()[0]).toBeCloseTo(ux, 12);
    expect(n2.disp()[1]).toBeCloseTo(uy, 12);
    // systemMatrix 4×4 = [[A, −A], [−A, A]]
    const K = denseFromSystemMatrix(m.systemMatrix());
    const A = [
      [a00, a01],
      [a01, a11],
    ];
    for (let r = 0; r < 4; r++) {
      for (let c = 0; c < 4; c++) {
        const sr = r < 2 ? 1 : -1;
        const sc = c < 2 ? 1 : -1;
        expect(K[r][c]).toBeCloseTo(sr * sc * A[r % 2][c % 2], 10);
      }
    }
    // ElementRef.force() = K · u = [−f, +f]（u1 = 0）
    const u = [0, 0, ux, uy];
    const fEl = Array.from(el.force());
    for (let r = 0; r < 4; r++) {
      let ku = 0;
      for (let c = 0; c < 4; c++) ku += K[r][c] * u[c];
      expect(fEl[r]).toBeCloseTo(ku, 10);
    }
    expect(fEl[0]).toBeCloseTo(-fx, 10);
    expect(fEl[1]).toBeCloseTo(-fy, 10);
    expect(fEl[2]).toBeCloseTo(fx, 10);
    expect(fEl[3]).toBeCloseTo(fy, 10);
  });

  it("两单元链 + NewtonRaphson 两步：串联刚度、update/commit/revert 回调与逐级加载", () => {
    const ka = 100;
    const kt = 10;
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    const n3 = m.addNode(3, 2, 0);
    n1.fix("all");
    const e1 = m.addElement({ kind: "Truss2", nodes: [n1, n2], ka, kt });
    const e2 = m.addElement({ kind: "Truss2", nodes: [n2, n3], ka, kt });
    expect(e1.tag).toBe(1);
    expect(e2.tag).toBe(2);
    m.plainPattern().nodalLoad(n3, { fx: 1, fy: 0.5 });
    // LoadControl 默认 stepSize=1、LinearSeries：第 1 步 t=1，第 2 步 t=2
    const an = m.analysis("static", {
      solver: "bandGeneral",
      algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 20 }),
    });
    const r1: any = an.run(1);
    expect(r1.ok).toBe(true);
    // 轴向串联 k_eq = 1/(1/ka + 1/ka) = 50；横向 k_eq = 5
    const d2 = Array.from(n2.disp());
    const d3 = Array.from(n3.disp());
    expect(d2[0]).toBeCloseTo(1 / 100, 12);
    expect(d2[1]).toBeCloseTo(0.5 / 10, 12);
    expect(d3[0]).toBeCloseTo(1 / 50, 12);
    expect(d3[1]).toBeCloseTo(0.5 / 5, 12);
    // 节点 3 的单元 2 抗力 = [−1, −0.5, 1, 0.5]（节点 3 受力与外力平衡）
    const f2 = Array.from(e2.force());
    expect(f2[2]).toBeCloseTo(1, 10);
    expect(f2[3]).toBeCloseTo(0.5, 10);
    // 第 2 步荷载 ×2（commit 后继续）
    const r2: any = an.run(1);
    expect(r2.ok).toBe(true);
    expect(n3.disp()[0]).toBeCloseTo(2 / 50, 12);
    expect(n3.disp()[1]).toBeCloseTo(1 / 5, 12);
  });

  it("Truss2 addElement 规格校验：缺节点/节点数≠2/非 Node/重名节点/维度不符/缺 ka/非有限/零长度 → badArgs", () => {
    const mk = (ndm = 2, ndf = 2) => {
      const m = new Model({ ndm, ndf });
      const c1 = ndm === 3 ? [0, 0, 0] : [0, 0];
      const c2 = ndm === 3 ? [3, 4, 0] : [3, 4];
      const n1 = m.addNode(1, ...c1);
      const n2 = m.addNode(2, ...c2);
      return { m, n1, n2 };
    };
    {
      const { m, n1, n2 } = mk();
      expectFeaError(() => m.addElement({ kind: "Truss2", ka: 100, kt: 10 } as any), "badArgs");
      expectFeaError(() => m.addElement({ kind: "Truss2", nodes: [n1], ka: 100, kt: 10 } as any), "badArgs");
      expectFeaError(() => m.addElement({ kind: "Truss2", nodes: [n1, n2, n1], ka: 100, kt: 10 } as any), "badArgs");
      expectFeaError(() => m.addElement({ kind: "Truss2", nodes: [n1, n2.tag] as any, ka: 100, kt: 10 } as any), "badArgs");
      expectFeaError(() => m.addElement({ kind: "Truss2", nodes: [n1, n1], ka: 100, kt: 10 }), "badArgs");
      expectFeaError(() => m.addElement({ kind: "NoSuchElementKind", nodes: [n1, n2], ka: 1, kt: 1 } as any), "badArgs");
      expectFeaError(() => m.addElement(null as any), "badArgs");
      // ka / kt 缺失、非数、非有限
      expectFeaError(() => m.addElement({ kind: "Truss2", nodes: [n1, n2], kt: 10 } as any), "badArgs");
      expectFeaError(() => m.addElement({ kind: "Truss2", nodes: [n1, n2], ka: 100 } as any), "badArgs");
      expectFeaError(() => m.addElement({ kind: "Truss2", nodes: [n1, n2], ka: NaN, kt: 10 } as any), "badArgs");
      expectFeaError(() => m.addElement({ kind: "Truss2", nodes: [n1, n2], ka: 100, kt: Infinity } as any), "badArgs");
      expectFeaError(() => m.addElement({ kind: "Truss2", nodes: [n1, n2], ka: "100", kt: 10 } as any), "badArgs");
    }
    // 零长度（两不同节点同坐标）→ JS factory 校验 L > 1e-12 → badArgs
    {
      const { m, n1 } = mk();
      const n3 = m.addNode(3, 0, 0);
      const err = expectFeaError(
        () => m.addElement({ kind: "Truss2", nodes: [n1, n3], ka: 100, kt: 10 }),
        "badArgs",
      );
      expect(String(err.message)).toMatch(/zero-length|L =/);
    }
    // 模型维度不符：ndm/ndf 必须 = 2
    {
      const { m, n1, n2 } = mk(2, 3);
      const e = expectFeaError(() => m.addElement({ kind: "Truss2", nodes: [n1, n2], ka: 100, kt: 10 } as any), "badArgs");
      expect(String(e.message)).toContain("ndm=2, ndf=2");
    }
    {
      const { m, n1, n2 } = mk(3, 3);
      expectFeaError(() => m.addElement({ kind: "Truss2", nodes: [n1, n2], ka: 100, kt: 10 } as any), "badArgs");
    }
  });
});
