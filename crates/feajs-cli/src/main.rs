// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs CLI（M0：`--version`）。M1 起 `feajs run examples/xx.js`。

#![forbid(unsafe_code)]

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "--version" || a == "-V") {
        println!("feajs {}", env!("CARGO_PKG_VERSION"));
        return;
    }
    println!(
        "feajs {} — M0 scaffold. 用法: feajs --version（M1 起: feajs run <script>）",
        env!("CARGO_PKG_VERSION")
    );
}
