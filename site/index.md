---
layout: home

hero:
  name: fea.js
  text: 浏览器里的结构有限元
  tagline: Rust 内核 → WebAssembly，对外只暴露 JS 类 API；在浏览器或 Node 里直接 import。
  actions:
    - theme: brand
      text: 快速上手
      link: /guide/getting-started
    - theme: alt
      text: 核心概念
      link: /guide/concepts

features:
  - title: 纯前端 · 一个 npm 包
    details: 不需要服务器、没有原生依赖；浏览器或 Node 里 import "fea.js" 就能建模、求解、读结果。
  - title: 类 API
    details: Model → Node → 材料 → 单元 → 分析 → 结果。n4.disp()、m.reactions()、e1.axialForce() 直接调用。
  - title: 非线性材料与纤维截面
    details: 线弹性、双线性钢、Giuffré–Menegotto–Pinto 钢、Kent–Scott–Park 混凝土（含受拉软化）、弹性-理想塑性；纤维截面梁柱（位移法 / 力法）。
  - title: 2D / 3D 梁柱、桁架、连续体与壳
    details: Truss · ElasticBeamColumn2D / 3D · DispBeamColumn2D · ForceBeamColumn2D · PDelta2D · FourNodeQuad / Tri31 / SSPquad（2D）· Brick / SSPbrick（3D 实体）· ShellMITC4 + ElasticMembranePlateSection（壳）· rigidDiaphragm（静力刚性隔板）· ElasticIsotropic · eleLoad 体/边/面荷载 · stress()/strain()。
  - title: 静力非线性分析
    details: LoadControl / DisplacementControl · ArcLength（弧长法越过软化极限点，仅支持 NewtonRaphson / ModifiedNewton）· MinUnbalDispNorm（自适应荷载步）· 7 种静力收敛算法（Linear / NewtonRaphson / ModifiedNewton / NewtonLineSearch / Broyden / BFGS / KrylovNewton）· 失败自动回滚到上一收敛步。
  - title: 特征值 / 模态分析
    details: m.eigen(numModes?) 求自由 dof 上 K φ = λ M φ：当前切线刚度 K + 节点/单元质量 M，返回特征值 / 频率 / 周期 / M-归一振型（不修改模型状态）；可用于非线性切线频率变化。
  - title: 稳定错误模型
    details: 所有错误都是 FeaError（name + 稳定 code）：badArgs / nonFinite / singular / convergence / unimplemented …
  - title: 浏览器模拟器 v0.1
    details: 自带前端模拟器：Monaco 编辑器 + Worker 里跑 wasm + Three.js 变形动画；内置 Example 1.1 / 3.1 / 3.3 / 6.1，含 2D 钢框架 pushover（Example 3.1）与 3D 空间框架线性加载（Example 3.3）的变形动画与结果面板。见「浏览器模拟器」页。
---
