// SPDX-License-Identifier: MIT OR Apache-2.0
// 内置示例库：以 `?raw` 导入脚本源码（函数体，由 Worker 用 AsyncFunction 执行）。
import example1_1 from "./example1_1.js?raw";
import example3_1 from "./example3_1.js?raw";
import example3_3 from "./example3_3.js?raw";
import example6_1 from "./example6_1.js?raw";
import example_plugin from "./example_plugin.js?raw";

export const EXAMPLES = [
  { id: "example1_1", label: "Example 1.1 · 2D Three-Bar Truss", code: example1_1 },
  { id: "example3_1", label: "Example 3.1 · 2D Steel Frame Pushover", code: example3_1 },
  { id: "example3_3", label: "Example 3.3 · 3D Two-Story Space Frame", code: example3_3 },
  { id: "example6_1", label: "Example 6.1 · 2D Solid Simply Supported Beam", code: example6_1 },
  { id: "example_plugin", label: "WASM Plugin · MyDamper Cantilever", code: example_plugin },
];
