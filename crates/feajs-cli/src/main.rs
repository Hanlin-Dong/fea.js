// SPDX-License-Identifier: MIT OR Apache-2.0
//! feajs CLI：`--version` / `plugin new <dir>`（生成 fea.js 插件模板）。
//!
//! 用法：
//! - `feajs --version` / `feajs -V`
//! - `feajs plugin new <dir> [--name <name>] [--material <StructName>]`
//! - `feajs --help` / `feajs -h` · `feajs plugin --help`
//!
//! `plugin new` 生成 `Cargo.toml` / `src/lib.rs` / `manifest.json` / `README.md`：
//! - `--name` 缺省从目录名推导，须匹配 `[a-z][a-z0-9_-]*`；
//! - `--material` 缺省由 `--name` 转 PascalCase（如 `my-x` → `MyX`），须为合法 Rust 标识符；
//! - `Cargo.toml` 的依赖 path 默认写 `../../crates/feajs-plugin-{sdk,abi}`，
//!   因此生成到本仓库 `plugins/<name>/` 下可直接构建（模板自带独立 `[workspace]`，
//!   不受本仓库根 `Cargo.toml` 显式 `members` 影响）：在仓库根用
//!   `cargo build --manifest-path plugins/<name>/Cargo.toml`；生成在仓库外时请按 README 改 path；
//! - 目标路径已存在且非空 → 报错退出（不覆盖）。

#![forbid(unsafe_code)]

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

const USAGE: &str = "\
feajs — fea.js 命令行工具

用法:
  feajs --version | -V          打印版本
  feajs --help | -h             显示本帮助
  feajs plugin new <dir> [--name <name>] [--material <StructName>]
                                生成单轴材料插件项目模板
                                （Cargo.toml / src/lib.rs / manifest.json / README.md）

选项（plugin new）:
  --name <name>          插件/包名（缺省从目录名推导；须匹配 [a-z][a-z0-9_-]*）
  --material <Struct>    材料结构体名（缺省由 name 转 PascalCase，如 my-x → MyX）
  --help | -h            显示 plugin new 帮助

示例:
  feajs plugin new plugins/my-widget
  feajs plugin new plugins/my-widget --name my-widget --material MyWidget";

const PLUGIN_NEW_USAGE: &str = "\
用法: feajs plugin new <dir> [--name <name>] [--material <StructName>]

在 <dir> 生成 fea.js 插件模板（Cargo.toml / src/lib.rs / manifest.json / README.md）。
模板自带独立 [workspace] 与指向 ../../crates/feajs-plugin-{sdk,abi} 的依赖 path，
生成到仓库 plugins/<name>/ 后可直接构建：
  cargo build --manifest-path <dir>/Cargo.toml
目标目录已存在且非空时拒绝覆盖。";

const LIB_RS_TEMPLATE: &str = r#"// SPDX-License-Identifier: MIT OR Apache-2.0
//! @@MATERIAL@@ — 由 `feajs plugin new` 生成的单轴材料插件骨架（fea.js 插件 C ABI v1）。
//!
//! 构建（生成到仓库 plugins/<name>/ 时，在仓库根）：
//! `cargo build --manifest-path plugins/@@NAME@@/Cargo.toml`
//! WASM：`cargo build --manifest-path plugins/@@NAME@@/Cargo.toml --target wasm32-unknown-unknown --release`

use feajs_plugin_sdk::{feajs_plugin, PluginUniaxial};

/// 示例单轴材料骨架：线性弹性 `stress = 100.0 * strain`。
///
/// 请把 `set_trial_strain` / `stress` / `tangent` 替换为你的本构公式；状态字段放进结构体。
/// `#[derive(Clone)]` 必须保留（宿主 `cloneBox` 依赖克隆语义）。
#[feajs_plugin(name = "@@MATERIAL@@", plugin = "@@NAME@@")]
#[derive(Clone)]
pub struct @@MATERIAL@@ {
    /// 当前 trial 应变。
    strain: f64,
    /// 最近一次 commit 的应变（`revert_to_last_commit` 回到这里）。
    committed_strain: f64,
}

impl PluginUniaxial for @@MATERIAL@@ {
    fn new_default() -> Self {
        Self {
            strain: 0.0,
            committed_strain: 0.0,
        }
    }

    fn set_trial_strain(&mut self, strain: f64, _rate: f64) -> Result<(), String> {
        if !strain.is_finite() {
            return Err(format!("@@MATERIAL@@: non-finite strain {strain}"));
        }
        self.strain = strain;
        Ok(())
    }

    fn strain(&self) -> f64 {
        self.strain
    }

    fn stress(&self) -> f64 {
        100.0 * self.strain
    }

    fn tangent(&self) -> f64 {
        100.0
    }

    fn initial_tangent(&self) -> f64 {
        100.0
    }

    fn commit_state(&mut self) -> Result<(), String> {
        self.committed_strain = self.strain;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), String> {
        self.strain = self.committed_strain;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), String> {
        self.strain = 0.0;
        self.committed_strain = 0.0;
        Ok(())
    }
}
"#;

const CARGO_TOML_TEMPLATE: &str = r#"# SPDX-License-Identifier: MIT OR Apache-2.0
[package]
name = "@@NAME@@"
version = "0.1.0"
edition = "2021"
rust-version = "1.84"
license = "MIT OR Apache-2.0"
publish = false
description = "fea.js 单轴材料插件 @@NAME@@（C ABI v1）"

[lib]
crate-type = ["cdylib"]

# 下面两个 path 假设本插件生成在 fea.js 仓库的 plugins/<name>/ 下（../../crates/...）。
# 若生成在仓库之外，请改成你本地 fea.js clone 中 crates 的路径（或 crates.io 版本占位）。
[dependencies]
feajs-plugin-abi = { path = "../../crates/feajs-plugin-abi" }
feajs-plugin-sdk = { path = "../../crates/feajs-plugin-sdk" }

# 独立 workspace：模板生成在 fea.js 仓库 plugins/<name>/ 下时不会被根 workspace 的显式
# members 列表拒绝；在仓库根用 `cargo build --manifest-path plugins/@@NAME@@/Cargo.toml`。
[workspace]
"#;

const MANIFEST_JSON_TEMPLATE: &str = r#"{
  "name": "@@NAME@@",
  "version": "0.1.0",
  "abi_version": 1,
  "materials": [
    { "name": "@@MATERIAL@@", "kind": "uniaxial" }
  ]
}
"#;

const README_TEMPLATE: &str = r#"# @@NAME@@ — fea.js 单轴材料插件

由 `feajs plugin new` 生成的 fea.js 插件模板（C ABI v1，`crate-type = ["cdylib"]`）。
材料 `@@MATERIAL@@` 是线性弹性骨架（`stress = 100.0 * strain`），请按需替换为本构公式。

## 构建

本模板的 `Cargo.toml` 用相对路径 `../../crates/feajs-plugin-sdk` 与 `../../crates/feajs-plugin-abi`
指向 fea.js 仓库内的 crate，并自带独立 `[workspace]`，因此默认生成在仓库 `plugins/@@NAME@@/`
下即可直接在仓库根构建（不需要修改根 `Cargo.toml` 的 members）：

```bash
# 在 fea.js 仓库根（生成到 plugins/@@NAME@@/ 时）
cargo build --manifest-path plugins/@@NAME@@/Cargo.toml
# 原生动态库：<本目录>/target/debug/@@NAME@@ 对应的 cdylib
#（Windows: @@LIB@@.dll；Linux: lib@@LIB@@.so；macOS: lib@@LIB@@.dylib）

# WASM 插件（M6-03 运行时）
cargo build --manifest-path plugins/@@NAME@@/Cargo.toml --target wasm32-unknown-unknown --release
```

若生成在 fea.js 仓库之外，请把 `Cargo.toml` 中的 `path = "../../crates/..."` 改为你本地
fea.js clone 的 crates 路径；命令同理用 `cargo build --manifest-path <本目录>/Cargo.toml`
（`[workspace]` 已使本目录独立于任何上层 workspace）。若希望在仓库根用 `cargo build -p @@NAME@@`，
可自行把本目录加入根 `Cargo.toml` 的 `workspace.members` 并移除 `[workspace]`。

## 文件

- `Cargo.toml` — cdylib 插件包定义与依赖；
- `src/lib.rs` — `#[feajs_plugin(name = "@@MATERIAL@@", plugin = "@@NAME@@")]` 材料骨架，
  宏自动生成原生 `feajs_plugin_entry` + 静态 vtable 以及 wasm32 导出；
- `manifest.json` — 插件元数据（名称/版本/ABI 版本/材料清单；M6-03 WASM 加载用）；
- `README.md` — 本文件。

## 宿主加载（Rust）

```rust
use std::path::Path;
use feajs_core::Params;
use feajs_materials::builtin_registry;
use feajs_plugin_host::LoadedPlugin;

let plugin = LoadedPlugin::load(Path::new("target/debug/@@LIB@@.dll"))?;
assert_eq!(plugin.plugin_name(), "@@NAME@@");
assert_eq!(plugin.material_names(), vec!["@@MATERIAL@@".to_string()]);

let mut registry = builtin_registry();
plugin.install(&mut registry)?;
let mut mat = registry.create_uniaxial("@@MATERIAL@@", &Params::new())?;
mat.set_trial_strain(0.01, 0.0)?;
let _ = (mat.stress(), mat.tangent());
```

## 说明

- M6-02 C ABI v1 插件材料为无参数材料（`create()` 无参数，使用默认常量）；`create_uniaxial` /
  `Registry` 工厂收到非空参数会报 `badArgs`。
- 线程安全：同一材料句柄不得跨线程并发调用；不同句柄可并发。
- 详细 ABI / SDK 文档：fea.js 仓库 `docs/plugins.md` 与 `docs/specs/M6-02-plugin-abi-dylib-sdk.md`。
"#;

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    match run(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(msg) => {
            eprintln!("错误: {msg}");
            eprintln!("{USAGE}");
            ExitCode::FAILURE
        }
    }
}

fn run(args: &[String]) -> Result<(), String> {
    let Some(first) = args.first().map(String::as_str) else {
        println!("{USAGE}");
        return Ok(());
    };
    match first {
        "--version" | "-V" => {
            println!("feajs {}", env!("CARGO_PKG_VERSION"));
            Ok(())
        }
        "--help" | "-h" => {
            println!("{USAGE}");
            Ok(())
        }
        "plugin" => plugin_command(&args[1..]),
        other => Err(format!(
            "未知命令 {other:?}（支持 --version / plugin new；见 --help）"
        )),
    }
}

fn plugin_command(args: &[String]) -> Result<(), String> {
    match args.first().map(String::as_str) {
        Some("new") => plugin_new(&args[1..]),
        Some("--help" | "-h") | None => {
            println!("{PLUGIN_NEW_USAGE}");
            Ok(())
        }
        Some(other) => Err(format!("未知 plugin 子命令 {other:?}（支持 new）")),
    }
}

fn plugin_new(args: &[String]) -> Result<(), String> {
    let mut dir: Option<PathBuf> = None;
    let mut name: Option<String> = None;
    let mut material: Option<String> = None;
    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--name" => {
                let v = args
                    .get(i + 1)
                    .ok_or_else(|| "--name 缺少参数值".to_string())?;
                name = Some(v.clone());
                i += 2;
            }
            "--material" => {
                let v = args
                    .get(i + 1)
                    .ok_or_else(|| "--material 缺少参数值".to_string())?;
                material = Some(v.clone());
                i += 2;
            }
            "--help" | "-h" => {
                println!("{PLUGIN_NEW_USAGE}");
                return Ok(());
            }
            a if a.starts_with('-') => {
                return Err(format!(
                    "未知选项 {a:?}（支持 --name / --material / --help）"
                ));
            }
            a => {
                if dir.is_some() {
                    return Err(format!(
                        "多余的位置参数 {a:?}（plugin new 只接受一个目标目录）"
                    ));
                }
                dir = Some(PathBuf::from(a));
                i += 1;
            }
        }
    }
    let dir = dir.ok_or_else(|| "plugin new 需要目标目录 <dir>".to_string())?;

    // 推导/校验插件名（= Cargo 包名 = manifest.name = FeajsPluginV1::name）
    let name = match name {
        Some(n) => n,
        None => default_name_from_dir(&dir)?,
    };
    if !is_valid_crate_name(&name) {
        return Err(format!(
            "非法插件名 {name:?}：须匹配 [a-z][a-z0-9_-]*（可用 --name 指定，如 --name my-plugin）"
        ));
    }

    // 推导/校验材料结构体名
    let material = match material {
        Some(m) => m,
        None => derive_material_name(&name),
    };
    if !is_valid_material_name(&material) {
        return Err(format!(
            "非法材料名 {material:?}：须为合法 Rust 类型标识符（字母/下划线开头，仅字母数字下划线，非关键字；可用 --material 指定，如 --material MyMaterial）"
        ));
    }

    // 覆盖保护：目标目录已存在且非空 → 拒绝
    if dir.exists() {
        if !dir.is_dir() {
            return Err(format!("目标路径已存在且不是目录: {}", dir.display()));
        }
        let mut entries =
            fs::read_dir(&dir).map_err(|e| format!("读取目标目录失败 {}: {e}", dir.display()))?;
        if entries.next().is_some() {
            return Err(format!(
                "目标目录已存在且非空，拒绝覆盖: {}（请使用空目录或新路径）",
                dir.display()
            ));
        }
    } else {
        fs::create_dir_all(&dir).map_err(|e| format!("创建目录失败 {}: {e}", dir.display()))?;
    }

    let src_dir = dir.join("src");
    fs::create_dir_all(&src_dir)
        .map_err(|e| format!("创建 src 目录失败 {}: {e}", src_dir.display()))?;

    let lib_stem = name.replace('-', "_");
    let files: [(&str, String); 4] = [
        ("Cargo.toml", CARGO_TOML_TEMPLATE.replace("@@NAME@@", &name)),
        (
            "src/lib.rs",
            LIB_RS_TEMPLATE
                .replace("@@MATERIAL@@", &material)
                .replace("@@NAME@@", &name),
        ),
        (
            "manifest.json",
            MANIFEST_JSON_TEMPLATE
                .replace("@@MATERIAL@@", &material)
                .replace("@@NAME@@", &name),
        ),
        (
            "README.md",
            README_TEMPLATE
                .replace("@@MATERIAL@@", &material)
                .replace("@@NAME@@", &name)
                .replace("@@LIB@@", &lib_stem),
        ),
    ];

    let mut written: Vec<&str> = Vec::new();
    for (rel, content) in &files {
        let path = dir.join(rel);
        fs::write(&path, content).map_err(|e| format!("写入失败 {}: {e}", path.display()))?;
        written.push(rel);
    }

    println!(
        "已生成插件「{name}」（材料 {material}）到 {}:",
        dir.display()
    );
    for rel in written {
        println!("  - {rel}");
    }
    println!(
        "下一步: cargo build --manifest-path {}/Cargo.toml",
        dir.display()
    );
    println!("（模板自带独立 [workspace]；生成位置不在仓库 plugins/ 下时，请按 README 修改 Cargo.toml 的依赖 path。）");
    Ok(())
}

fn default_name_from_dir(dir: &Path) -> Result<String, String> {
    let Some(name) = dir.file_name().and_then(|s| s.to_str()) else {
        return Err(
            "无法从目标目录名推导插件名，请使用 --name 指定（如 --name my-plugin）".to_string(),
        );
    };
    if !is_valid_crate_name(name) {
        return Err(format!(
            "无法从目录名 {name:?} 推导合法插件名（须匹配 [a-z][a-z0-9_-]*），请使用 --name 指定（如 --name my-plugin）"
        ));
    }
    Ok(name.to_string())
}

/// Cargo 包名/插件名：`[a-z][a-z0-9_-]*`。
fn is_valid_crate_name(s: &str) -> bool {
    let mut chars = s.chars();
    match chars.next() {
        Some(c) if c.is_ascii_lowercase() => {}
        _ => return false,
    }
    chars.all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-' || c == '_')
}

/// `my-widget` → `MyWidget`；`my_x` → `MyX`；`my` → `My`。
fn derive_material_name(name: &str) -> String {
    let mut out = String::new();
    for part in name.split(['-', '_']) {
        let mut chars = part.chars();
        if let Some(first) = chars.next() {
            out.push(first.to_ascii_uppercase());
            out.push_str(chars.as_str());
        }
    }
    if out.is_empty() {
        out.push_str("MyMaterial");
    }
    out
}

/// 合法 Rust 类型标识符（ASCII）：`[A-Za-z_][A-Za-z0-9_]*` 且不是关键字。
fn is_valid_material_name(s: &str) -> bool {
    let mut chars = s.chars();
    match chars.next() {
        Some(c) if c.is_ascii_alphabetic() || c == '_' => {}
        _ => return false,
    }
    if !chars.all(|c| c.is_ascii_alphanumeric() || c == '_') {
        return false;
    }
    !matches!(
        s,
        "as" | "async"
            | "await"
            | "break"
            | "const"
            | "continue"
            | "crate"
            | "dyn"
            | "else"
            | "enum"
            | "extern"
            | "false"
            | "fn"
            | "for"
            | "if"
            | "impl"
            | "in"
            | "let"
            | "loop"
            | "match"
            | "mod"
            | "move"
            | "mut"
            | "pub"
            | "ref"
            | "return"
            | "self"
            | "Self"
            | "static"
            | "struct"
            | "super"
            | "trait"
            | "true"
            | "type"
            | "unsafe"
            | "use"
            | "where"
            | "while"
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crate_name_validation() {
        for ok in ["my-damper", "my_x", "a", "damper2"] {
            assert!(is_valid_crate_name(ok), "{ok}");
        }
        for bad in [
            "",
            "My-Damper",
            "1abc",
            "-abc",
            "my damper",
            "my.damper",
            "my/x",
        ] {
            assert!(!is_valid_crate_name(bad), "{bad}");
        }
    }

    #[test]
    fn material_name_derivation_and_validation() {
        assert_eq!(derive_material_name("my-x"), "MyX");
        assert_eq!(derive_material_name("my_damper"), "MyDamper");
        assert_eq!(derive_material_name("widget"), "Widget");
        assert_eq!(derive_material_name("a-b_c"), "ABC");
        for ok in ["MyDamper", "MyX", "_Private", "Damper2"] {
            assert!(is_valid_material_name(ok), "{ok}");
        }
        for bad in ["", "123Bad", "my-bad", "fn", "Self", "a b", "类型"] {
            assert!(!is_valid_material_name(bad), "{bad}");
        }
    }
}
