// SPDX-License-Identifier: MIT OR Apache-2.0
// Three.js 视图：节点 / 单元（梁-柱圆柱、连续体线框）/ 支座 / 荷载箭头 + 变形帧动画。
// 2D 场景在 x-y 平面（z=0）从 +z 观察；3D 场景 z 轴朝上、等轴测视角；OrbitControls 旋转缩放。
// 变形缩放自动（最大位移 ≈ 模型最大尺寸的 10%），滑杆可在 ×0–×3 间调整。
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const ELEMENT_COLORS = {
  truss: 0xfb923c,
  beam: 0x60a5fa,
  quad: 0x34d399,
  tri: 0x34d399,
  sspquad: 0x34d399,
  shell: 0x22d3ee,
  brick: 0x2dd4bf,
  sspbrick: 0x2dd4bf,
};

const TWO_NODE_TYPES = new Set(["truss", "beam"]);

function colorOf(el) {
  if (el.group === "column") return 0x818cf8;
  const key = String(el.type || "").toLowerCase();
  return ELEMENT_COLORS[key] ?? 0x93c5fd;
}

function edgesFor(count) {
  if (count === 2) return [[0, 1]];
  if (count === 3) return [[0, 1], [1, 2], [2, 0]];
  if (count === 4) return [[0, 1], [1, 2], [2, 3], [3, 0]];
  if (count === 8) {
    return [
      [0, 1], [1, 2], [2, 3], [3, 0],
      [4, 5], [5, 6], [6, 7], [7, 4],
      [0, 4], [1, 5], [2, 6], [3, 7],
    ];
  }
  const out = [];
  for (let i = 0; i < count; i++) out.push([i, (i + 1) % count]);
  return out;
}

function isSharedResource(resource) {
  return !!(resource && resource.userData && resource.userData.shared === true);
}

function disposeObject(obj) {
  if (!obj) return;
  obj.traverse((o) => {
    if (o.geometry && !isSharedResource(o.geometry)) o.geometry.dispose();
    if (o.material) {
      const mats = Array.isArray(o.material) ? o.material : [o.material];
      for (const m of mats) {
        if (m && !isSharedResource(m) && typeof m.dispose === "function") m.dispose();
      }
    }
  });
}

export function createViewer(canvas, options = {}) {
  const onTick = typeof options.onTick === "function" ? options.onTick : null;
  const container = canvas.parentElement || canvas;
  const renderer = new THREE.WebGLRenderer({
    canvas,
    antialias: true,
    alpha: true,
    powerPreference: "high-performance",
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setClearColor(0x000000, 0);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(40, 1, 0.1, 10000);

  const hemi = new THREE.HemisphereLight(0xbfdbfe, 0x1e293b, 1.2);
  scene.add(hemi);
  const keyLight = new THREE.DirectionalLight(0xffffff, 1.45);
  scene.add(keyLight);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.rotateSpeed = 0.85;
  controls.zoomSpeed = 0.9;
  controls.enablePan = true;
  controls.screenSpacePanning = true;

  // 共享几何 / 材质（viewer 生命周期内复用；清场时凭 shared 标记跳过 dispose，仅 viewer.dispose() 释放）
  const sharedSphere = new THREE.SphereGeometry(1, 10, 8);
  const sharedCylinder = new THREE.CylinderGeometry(1, 1, 1, 8, 1, false);
  const sharedCone = new THREE.ConeGeometry(1, 1, 14, 1, false);
  const sharedDisc = new THREE.CylinderGeometry(1, 1, 1, 18, 1, false);
  // Lambert 材质（无 PBR 高光）：软件 WebGL（SwiftShader）下帧率更高，视觉也足够干净。
  const supportMat = new THREE.MeshLambertMaterial({
    color: 0xf59e0b,
    emissive: 0x7c2d12,
    emissiveIntensity: 0.3,
  });
  const baseNodeMat = new THREE.MeshLambertMaterial({ color: 0x64748b });
  const deformNodeMat = new THREE.MeshLambertMaterial({
    color: 0xf1f5f9,
    emissive: 0x334155,
    emissiveIntensity: 0.35,
  });
  const baseLineMat = new THREE.LineBasicMaterial({
    color: 0x475569,
    transparent: true,
    opacity: 0.55,
    depthWrite: false,
  });
  const sharedGeometries = [sharedSphere, sharedCylinder, sharedCone, sharedDisc];
  const sharedMaterials = [supportMat, baseNodeMat, deformNodeMat, baseLineMat];
  for (const resource of [...sharedGeometries, ...sharedMaterials]) resource.userData.shared = true;

  let modelRoot = null;
  let current = null;
  let disposed = false;
  let framesRendered = 0;
  let sceneFramesRendered = 0;
  let rafId = 0;
  let lastTime = 0;

  // 当前场景数据
  let nodes = [];
  let nodeIndex = new Map();
  let ndm = 2;
  let ndf = 2;
  let is3d = false;
  let modelSize = 1;
  let maxDisplacement = 0;
  let frames = [];
  let frameCount = 0;
  let autoScale = 1;
  let scaleFactor = 1;
  let playing = false;
  let phase = 0;
  let displayPhase = 0;
  let deformed = new Float64Array(0);
  let deformNodes = [];
  let deformMembers = [];
  let deformLines = [];
  let baseCenter = new THREE.Vector3();

  function resize() {
    const w = Math.max(container.clientWidth, 1);
    const h = Math.max(container.clientHeight, 1);
    renderer.setSize(w, h, false);
    if (camera.aspect !== w / h) {
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    }
  }

  function fitCamera() {
    const radius = 0.5 * Math.hypot(modelSize, modelSize, modelSize) * 1.05;
    const fov = (camera.fov * Math.PI) / 180;
    // 竖屏/窄视口时水平 FOV 更小：按垂直/水平 FOV 较小者取景，避免横向裁切。
    const aspect = camera.aspect > 0 ? camera.aspect : 1;
    const hFov = 2 * Math.atan(Math.tan(fov / 2) * aspect);
    const fitFov = Math.min(fov, hFov);
    const dist = Math.max((radius / Math.sin(fitFov / 2)) * 1.12, modelSize * 0.6, 1e-6);
    controls.target.copy(baseCenter);
    if (is3d) {
      camera.up.set(0, 0, 1);
      const dir = new THREE.Vector3(1.05, -1.35, 0.9).normalize();
      camera.position.copy(baseCenter).addScaledVector(dir, dist);
    } else {
      camera.up.set(0, 1, 0);
      camera.position.set(baseCenter.x, baseCenter.y, baseCenter.z + dist);
    }
    camera.near = Math.max(dist / 400, 1e-6);
    camera.far = Math.max(dist * 30, 1);
    camera.updateProjectionMatrix();
    controls.minDistance = dist * 0.15;
    controls.maxDistance = dist * 6;
    controls.update();
  }

  function resetCamera() {
    if (!current) return;
    fitCamera();
  }

  function updateLights() {
    keyLight.position.set(baseCenter.x + modelSize * 1.5, baseCenter.y - modelSize * 2.0, baseCenter.z + modelSize * 2.6);
    keyLight.target.position.copy(baseCenter);
    keyLight.target.updateMatrixWorld();
  }

  function buildScene(result) {
    if (modelRoot) {
      scene.remove(modelRoot);
      disposeObject(modelRoot);
      modelRoot = null;
    }
    modelRoot = new THREE.Group();
    scene.add(modelRoot);

    const rawNodes = result.mesh.nodes;
    nodes = rawNodes.map((n) => ({
      tag: Number(n.tag),
      x: Number.isFinite(Number(n.x)) ? Number(n.x) : 0,
      y: Number.isFinite(Number(n.y)) ? Number(n.y) : 0,
      z: Number.isFinite(Number(n.z)) ? Number(n.z) : 0,
    }));
    nodeIndex = new Map();
    nodes.forEach((n, i) => nodeIndex.set(n.tag, i));

    ndm = result.ndm === 3 ? 3 : 2;
    ndf = Number.isInteger(result.ndf) && result.ndf > 0 ? result.ndf : ndm === 3 ? 6 : 2;
    frames = (result.frames || []).map((f, i) => {
      const u = f && ArrayBuffer.isView(f.u) ? Array.from(f.u) : Array.isArray(f && f.u) ? f.u : [];
      return { label: f && f.label ? String(f.label) : `Frame ${i + 1}`, u };
    });
    frameCount = frames.length;
    if (frameCount === 0) {
      frames = [{ label: "undeformed", u: new Array(nodes.length * ndf).fill(0) }];
      frameCount = 1;
    }
    // 补齐/裁剪每帧位移到 nodes.length × ndf，避免脚本少给分量时崩
    const need = nodes.length * ndf;
    frames = frames.map((f) => {
      const u = new Array(need).fill(0);
      for (let i = 0; i < Math.min(need, f.u.length); i++) {
        const v = Number(f.u[i]);
        u[i] = Number.isFinite(v) ? v : 0;
      }
      return { label: f.label, u };
    });

    const box = new THREE.Box3();
    for (const n of nodes) box.expandByPoint(new THREE.Vector3(n.x, n.y, n.z));
    const center = box.getCenter(new THREE.Vector3());
    const size = box.getSize(new THREE.Vector3());
    is3d = ndm === 3 || size.z > 1e-9;
    const rawSize = Math.max(size.x, size.y, size.z);
    // 退化模型（单节点或所有节点重合）用固定单位尺度，保证节点/相机可见。
    modelSize = rawSize > 1e-6 ? rawSize : 1;
    baseCenter = center;

    // 最大位移（平动）与自动缩放（最大位移 ≈ 模型尺寸 10%）
    let maxDisp = 0;
    const comps = Math.min(ndm, ndf);
    for (const f of frames) {
      for (let i = 0; i < nodes.length; i++) {
        const b = i * ndf;
        let s = 0;
        for (let d = 0; d < comps; d++) s += f.u[b + d] * f.u[b + d];
        const mag = Math.sqrt(s);
        if (mag > maxDisp) maxDisp = mag;
      }
    }
    maxDisplacement = maxDisp;
    autoScale = maxDisp > 1e-12 ? (0.1 * modelSize) / maxDisp : 1;

    deformed = new Float64Array(nodes.length * 3);
    for (let i = 0; i < nodes.length; i++) {
      deformed[3 * i] = nodes[i].x;
      deformed[3 * i + 1] = nodes[i].y;
      deformed[3 * i + 2] = nodes[i].z;
    }

    // 参考网格 / 坐标轴 / 静态节点
    const gridSize = modelSize * 2.4;
    const grid = new THREE.GridHelper(gridSize, 14, 0x334155, 0x1e293b);
    grid.rotation.x = Math.PI / 2;
    grid.position.set(center.x, center.y, is3d ? box.min.z : -0.002 * modelSize);
    if (grid.material) {
      grid.material.transparent = true;
      grid.material.opacity = 0.42;
      grid.material.depthWrite = false;
    }
    modelRoot.add(grid);

    const axes = new THREE.AxesHelper(modelSize * 0.14);
    axes.position.set(
      box.min.x - 0.03 * modelSize,
      box.min.y - 0.03 * modelSize,
      is3d ? box.min.z : 0,
    );
    modelRoot.add(axes);

    const rBaseNode = modelSize * 0.0045;
    for (const n of nodes) {
      const dot = new THREE.Mesh(sharedSphere, baseNodeMat);
      dot.position.set(n.x, n.y, n.z);
      dot.scale.setScalar(rBaseNode);
      modelRoot.add(dot);
    }

    // 单元解析
    const elements = [];
    const rawEls = Array.isArray(result.mesh.elements) ? result.mesh.elements : [];
    for (const el of rawEls) {
      if (!el || !Array.isArray(el.nodes)) continue;
      const tags = el.nodes.map((t) => Number(t));
      const idx = tags.map((t) => nodeIndex.get(t));
      if (idx.some((v) => v === undefined)) continue;
      elements.push({
        type: String(el.type || "beam"),
        group: el.group,
        idx,
        color: colorOf(el),
      });
    }

    // 未变形线框（淡）
    {
      const segs = [];
      for (const el of elements) {
        for (const [a, b] of edgesFor(el.idx.length)) {
          const pa = nodes[el.idx[a]];
          const pb = nodes[el.idx[b]];
          segs.push(pa.x, pa.y, pa.z, pb.x, pb.y, pb.z);
        }
      }
      if (segs.length) {
        const g = new THREE.BufferGeometry();
        g.setAttribute("position", new THREE.Float32BufferAttribute(segs, 3));
        const ghost = new THREE.LineSegments(g, baseLineMat);
        modelRoot.add(ghost);
      }
    }

    // 支座记号（小锥 + 底盘，沿被约束方向）
    const rSup = modelSize * 0.013;
    const hSup = modelSize * 0.04;
    const supports = Array.isArray(result.supports) ? result.supports : [];
    for (const sup of supports) {
      const i = nodeIndex.get(Number(sup && sup.node));
      if (i === undefined) continue;
      const n = nodes[i];
      const fixed = Array.isArray(sup.fixed) ? sup.fixed.map((d) => Number(d)) : [];
      let anchor;
      if (is3d) {
        if (fixed.includes(2)) anchor = new THREE.Vector3(0, 0, -1);
        else if (fixed.includes(1)) anchor = new THREE.Vector3(0, -1, 0);
        else if (fixed.includes(0)) anchor = new THREE.Vector3(-1, 0, 0);
        else anchor = new THREE.Vector3(0, 0, -1);
      } else {
        if (fixed.includes(1)) anchor = new THREE.Vector3(0, -1, 0);
        else if (fixed.includes(0)) anchor = new THREE.Vector3(-1, 0, 0);
        else anchor = new THREE.Vector3(0, -1, 0);
      }
      const upDir = anchor.clone().multiplyScalar(-1);
      const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), upDir);
      const p = new THREE.Vector3(n.x, n.y, n.z);

      const cone = new THREE.Mesh(sharedCone, supportMat);
      cone.quaternion.copy(q);
      cone.scale.set(rSup, hSup, rSup);
      cone.position.copy(p).addScaledVector(anchor, hSup * 0.5);
      modelRoot.add(cone);

      const disc = new THREE.Mesh(sharedDisc, supportMat);
      disc.quaternion.copy(q);
      disc.scale.set(rSup * 1.45, hSup * 0.16, rSup * 1.45);
      disc.position.copy(p).addScaledVector(anchor, hSup * 1.08);
      modelRoot.add(disc);
    }

    // 荷载箭头（箭头尖落在节点上，长度按最大荷载归一）
    const loads = Array.isArray(result.loads) ? result.loads.filter((l) => l && Array.isArray(l.values)) : [];
    let maxLoad = 0;
    const loadVecs = loads.map((l) => {
      const v = new THREE.Vector3(
        Number(l.values[0]) || 0,
        Number(l.values[1]) || 0,
        is3d ? Number(l.values[2]) || 0 : 0,
      );
      const mag = v.length();
      if (mag > maxLoad) maxLoad = mag;
      return { node: Number(l.node), v, mag };
    });
    if (maxLoad > 0) {
      const maxLen = modelSize * 0.16;
      for (const lv of loadVecs) {
        if (lv.mag <= 0) continue;
        const i = nodeIndex.get(lv.node);
        if (i === undefined) continue;
        const n = nodes[i];
        const dir = lv.v.clone().multiplyScalar(1 / lv.mag);
        const len = maxLen * (0.28 + 0.72 * (lv.mag / maxLoad));
        const origin = new THREE.Vector3(n.x, n.y, n.z).addScaledVector(dir, -len);
        const arrow = new THREE.ArrowHelper(dir, origin, len, 0xf472b6, len * 0.3, len * 0.16);
        if (arrow.line && arrow.line.material) {
          arrow.line.material.transparent = true;
          arrow.line.material.opacity = 0.9;
        }
        modelRoot.add(arrow);
      }
    }

    // 变形后的节点与单元
    deformNodes = [];
    const rDeformNode = modelSize * 0.0075;
    for (let i = 0; i < nodes.length; i++) {
      const dot = new THREE.Mesh(sharedSphere, deformNodeMat);
      dot.scale.setScalar(rDeformNode);
      modelRoot.add(dot);
      deformNodes.push(dot);
    }

    deformMembers = [];
    deformLines = [];
    for (const el of elements) {
      if (el.idx.length === 2 && TWO_NODE_TYPES.has(String(el.type).toLowerCase())) {
        const mat = new THREE.MeshLambertMaterial({
          color: el.color,
          emissive: el.color,
          emissiveIntensity: 0.16,
        });
        const mesh = new THREE.Mesh(sharedCylinder, mat);
        modelRoot.add(mesh);
        const radius = modelSize * (el.type.toLowerCase() === "truss" ? 0.0065 : 0.0115);
        deformMembers.push({ a: el.idx[0], b: el.idx[1], mesh, radius });
      } else {
        const edges = edgesFor(el.idx.length);
        const segCount = edges.length;
        const positions = new Float32Array(segCount * 6);
        const g = new THREE.BufferGeometry();
        g.setAttribute("position", new THREE.BufferAttribute(positions, 3));
        const mat = new THREE.LineBasicMaterial({ color: el.color, transparent: true, opacity: 0.95 });
        const line = new THREE.LineSegments(g, mat);
        modelRoot.add(line);
        deformLines.push({ el, edges, line, positions });
      }
    }

    updateLights();
    displayPhase = 0;
    phase = 0;
    playing = frameCount > 1;
    applyPose(0);
    resize();
    fitCamera();
  }

  function applyPose(x) {
    if (!current) return;
    const clamped = Math.min(Math.max(x, 0), Math.max(frameCount - 1, 0));
    displayPhase = clamped;
    const i0 = Math.min(Math.floor(clamped), frameCount - 1);
    const i1 = Math.min(i0 + 1, frameCount - 1);
    const t = clamped - i0;
    const u0 = frames[i0].u;
    const u1 = frames[i1].u;
    const k = autoScale * scaleFactor;

    for (let i = 0; i < nodes.length; i++) {
      const b = i * ndf;
      // 按 ndf 安全取分量：2D ndf=2 [ux,uy]；ndf=1 时只取 ux，避免读到下一节点分量
      const u0x = u0[b];
      const u1x = u1[b];
      const u0y = ndf > 1 ? u0[b + 1] : 0;
      const u1y = ndf > 1 ? u1[b + 1] : 0;
      const u0z = ndf > 2 ? u0[b + 2] : 0;
      const u1z = ndf > 2 ? u1[b + 2] : 0;
      const nx = nodes[i].x + (u0x + (u1x - u0x) * t) * k;
      const ny = nodes[i].y + (u0y + (u1y - u0y) * t) * k;
      const nz = is3d ? nodes[i].z + (u0z + (u1z - u0z) * t) * k : nodes[i].z;
      deformed[3 * i] = nx;
      deformed[3 * i + 1] = ny;
      deformed[3 * i + 2] = nz;
      if (deformNodes[i]) deformNodes[i].position.set(nx, ny, nz);
    }

    const yAxis = new THREE.Vector3(0, 1, 0);
    const va = new THREE.Vector3();
    const vb = new THREE.Vector3();
    const mid = new THREE.Vector3();
    const dir = new THREE.Vector3();
    for (const m of deformMembers) {
      va.set(deformed[3 * m.a], deformed[3 * m.a + 1], deformed[3 * m.a + 2]);
      vb.set(deformed[3 * m.b], deformed[3 * m.b + 1], deformed[3 * m.b + 2]);
      mid.copy(va).add(vb).multiplyScalar(0.5);
      dir.copy(vb).sub(va);
      const len = dir.length();
      m.mesh.position.copy(mid);
      if (len > 1e-12) {
        dir.multiplyScalar(1 / len);
        m.mesh.quaternion.setFromUnitVectors(yAxis, dir);
        m.mesh.scale.set(m.radius, len, m.radius);
      } else {
        m.mesh.scale.set(m.radius, 1e-9, m.radius);
      }
    }

    for (const dl of deformLines) {
      const idx = dl.el.idx;
      let o = 0;
      for (const [a, b] of dl.edges) {
        const ia = idx[a];
        const ib = idx[b];
        dl.positions[o++] = deformed[3 * ia];
        dl.positions[o++] = deformed[3 * ia + 1];
        dl.positions[o++] = deformed[3 * ia + 2];
        dl.positions[o++] = deformed[3 * ib];
        dl.positions[o++] = deformed[3 * ib + 1];
        dl.positions[o++] = deformed[3 * ib + 2];
      }
      const attr = dl.line.geometry.getAttribute("position");
      attr.needsUpdate = true;
      dl.line.geometry.computeBoundingSphere();
    }
  }

  function emitTick() {
    if (!onTick) return;
    onTick({
      framesRendered,
      sceneFramesRendered,
      playing,
      frameIndex: current ? Math.round(displayPhase) : 0,
      frameCount: current ? frameCount : 0,
      phase: displayPhase,
    });
  }

  function tick(now) {
    if (disposed) return;
    rafId = requestAnimationFrame(tick);
    const dt = lastTime ? Math.min((now - lastTime) / 1000, 0.25) : 0;
    lastTime = now;
    if (current && frameCount > 1 && playing) {
      const span = frameCount - 1;
      const period = 2 * span;
      phase += (dt * span) / 3.6; // 单向约 3.6 s
      if (phase >= period) phase %= period;
      const x = phase <= span ? phase : period - phase;
      applyPose(x);
    }
    controls.update();
    renderer.render(scene, camera);
    if (current) {
      framesRendered++;
      // 仅在活动场景且正在播放多帧动画时递增：暂停时冻结，恢复后继续增长。
      if (frameCount > 1 && playing) sceneFramesRendered++;
    }
    emitTick();
  }

  function setScene(result) {
    if (disposed) throw new Error("viewer disposed");
    current = result;
    buildScene(result);
    emitTick();
    return { is3d, frameCount, autoScale, nodes: nodes.length, elements: deformMembers.length + deformLines.length };
  }

  function clear() {
    if (modelRoot) {
      scene.remove(modelRoot);
      disposeObject(modelRoot);
      modelRoot = null;
    }
    current = null;
    frames = [];
    frameCount = 0;
    maxDisplacement = 0;
    playing = false;
    phase = 0;
    displayPhase = 0;
    deformNodes = [];
    deformMembers = [];
    deformLines = [];
    renderer.render(scene, camera);
  }

  function setPlaying(value) {
    if (!current || frameCount <= 1) {
      playing = false;
      emitTick();
      return playing;
    }
    playing = !!value;
    emitTick();
    return playing;
  }

  function isPlaying() {
    return playing;
  }

  function setScale(factor) {
    const f = Number(factor);
    scaleFactor = Number.isFinite(f) ? Math.min(Math.max(f, 0), 3) : 1;
    if (current) applyPose(displayPhase);
    return scaleFactor;
  }

  function getState() {
    return {
      ready: !!current,
      is3d,
      playing,
      frameIndex: current ? Math.round(displayPhase) : 0,
      frameCount: current ? frameCount : 0,
      framesRendered,
      sceneFramesRendered,
      scale: autoScale * scaleFactor,
      autoScale,
      maxDisp: current ? maxDisplacement : 0,
    };
  }

  function dispose() {
    if (disposed) return;
    disposed = true;
    cancelAnimationFrame(rafId);
    resizeObserver.disconnect();
    canvas.removeEventListener("webglcontextlost", onContextLost);
    controls.dispose();
    clear();
    for (const g of sharedGeometries) g.dispose();
    for (const m of sharedMaterials) m.dispose();
    renderer.dispose();
  }

  const resizeObserver = new ResizeObserver(() => resize());
  resizeObserver.observe(container);
  const onContextLost = (ev) => ev.preventDefault();
  canvas.addEventListener("webglcontextlost", onContextLost);

  resize();
  rafId = requestAnimationFrame(tick);

  return {
    ok: true,
    renderer,
    setScene,
    clear,
    setPlaying,
    isPlaying,
    setScale,
    resetCamera,
    getState,
    dispose,
  };
}
