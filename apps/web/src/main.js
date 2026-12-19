// SPDX-License-Identifier: MIT OR Apache-2.0
// M0 hello: load the wasm and print its version. Real demos land in M5.
import { init, version } from "fea.js";

const out = document.querySelector("#out");
try {
  await init();
  out.textContent = `wasm loaded · fea.js ${version()}`;
  out.dataset.status = "ok";
} catch (err) {
  out.textContent = `failed: ${err}`;
  out.dataset.status = "error";
  console.error(err);
}
