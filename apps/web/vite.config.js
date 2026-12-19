// SPDX-License-Identifier: MIT OR Apache-2.0
import { defineConfig } from "vite";

export default defineConfig({
  server: {
    // fea.js is a workspace package (symlinked): let Vite read the wasm from packages/fea.js/dist.
    fs: { allow: ["../.."] },
  },
});
