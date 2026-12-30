// SPDX-License-Identifier: MIT OR Apache-2.0
// fea.js 用户文档网站（VitePress）。内容在 site/ 下；docs/ 是开发/智能体文档，不进本站。
import { defineConfig } from "vitepress";

export default defineConfig({
  // GitHub Pages 子路径部署时用 FEAJS_DOCS_BASE=/<repo>/ 覆盖；默认站点根。
  base: process.env.FEAJS_DOCS_BASE || "/",
  lang: "zh-CN",
  title: "fea.js",
  description: "在浏览器 / Node 里直接 import 的结构有限元库（Rust → WebAssembly）",
  cleanUrls: true,
  head: [["meta", { name: "theme-color", content: "#3451b2" }]],
  themeConfig: {
    nav: [
      { text: "指南", link: "/guide/getting-started", activeMatch: "/guide/" },
      { text: "示例", link: "/guide/examples" },
      { text: "关于", link: "/about" },
    ],
    sidebar: [
      {
        text: "入门",
        items: [
          { text: "快速上手", link: "/guide/getting-started" },
          { text: "核心概念", link: "/guide/concepts" },
        ],
      },
      {
        text: "API 参考",
        items: [
          { text: "Model 与 Node", link: "/guide/model" },
          { text: "材料（Materials）", link: "/guide/materials" },
          { text: "单元与截面（Elements）", link: "/guide/elements" },
          { text: "分析（Analysis）", link: "/guide/analysis" },
          { text: "插件与自定义材料", link: "/guide/plugins" },
        ],
      },
      {
        text: "更多",
        items: [
          { text: "浏览器模拟器", link: "/guide/simulator" },
          { text: "示例集合", link: "/guide/examples" },
          { text: "关于 fea.js", link: "/about" },
        ],
      },
    ],
    outline: { level: [2, 3], label: "本页目录" },
    search: { provider: "local" },
    docFooter: { prev: "上一页", next: "下一页" },
    footer: { message: "MIT OR Apache-2.0 · fea.js", copyright: "Not affiliated with OpenSees, UC Berkeley or PEER" },
  },
});
