// SPDX-License-Identifier: MIT OR Apache-2.0
// 内置示例库：以 `?raw` 导入脚本源码（函数体，由 Worker 用 AsyncFunction 执行）。
import example1_1 from "./example1_1.js?raw";
import example3_1 from "./example3_1.js?raw";
import example3_3 from "./example3_3.js?raw";
import example6_1 from "./example6_1.js?raw";
import example_plugin from "./example_plugin.js?raw";

export const EXAMPLES = [
  { id: "example1_1", label: "Example 1.1 · 2D 三杆桁架", code: example1_1 },
  { id: "example3_1", label: "Example 3.1 · 2D 钢框架 pushover", code: example3_1 },
  { id: "example3_3", label: "Example 3.3 · 3D 两层空间框架", code: example3_3 },
  { id: "example6_1", label: "Example 6.1 · 2D 实体简支梁", code: example6_1 },
  { id: "example_plugin", label: "WASM 插件 · MyDamper 悬臂梁", code: example_plugin },
];
