// SPDX-License-Identifier: MIT OR Apache-2.0
//! M6-02 · `feajs` CLI 集成测试：`--version` 与 `plugin new` 模板生成/错误路径。
//!
//! 用 `env!("CARGO_BIN_EXE_feajs")` 调用已构建二进制；生成目录在 `<repo>/target/tmp/` 下
//! （默认测试不跑 cargo 编译；只检查文件与关键内容）。
//! 真实构建冒烟见 `#[ignore]` 测试 `plugin_new_template_builds_in_repo_plugins_dir`
//! （手动执行：`cargo test -p feajs-cli --test cli -- --ignored`；生成到
//! `plugins/_cli_smoke_tmp*` → `cargo build --manifest-path ...` → 始终清理）。

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicUsize, Ordering};

static COUNTER: AtomicUsize = AtomicUsize::new(0);

fn feajs() -> &'static str {
    env!("CARGO_BIN_EXE_feajs")
}

fn run(args: &[&str]) -> Output {
    Command::new(feajs())
        .args(args)
        .output()
        .expect("spawn feajs")
}

fn stdout(o: &Output) -> String {
    String::from_utf8_lossy(&o.stdout).into_owned()
}

fn stderr(o: &Output) -> String {
    String::from_utf8_lossy(&o.stderr).into_owned()
}

/// `<repo>/target/tmp/cli-<tag>-<pid>-<seq>`（唯一；已存在则清空）。
fn tmp_dir(tag: &str) -> PathBuf {
    let repo = Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .expect("repo root");
    let base = repo.join("target").join("tmp");
    fs::create_dir_all(&base).expect("create target/tmp");
    let seq = COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = base.join(format!("cli-{tag}-{}-{seq}", std::process::id()));
    if dir.exists() {
        fs::remove_dir_all(&dir).expect("clean tmp dir");
    }
    dir
}

fn cleanup(dir: &Path) {
    if dir.is_dir() {
        let _ = fs::remove_dir_all(dir);
    } else if dir.exists() {
        let _ = fs::remove_file(dir);
    }
}

#[test]
fn version_flags_print_version() {
    let ver = format!("feajs {}\n", env!("CARGO_PKG_VERSION"));
    for flag in ["--version", "-V"] {
        let o = run(&[flag]);
        assert!(o.status.success(), "{flag}: {}", stderr(&o));
        assert_eq!(stdout(&o), ver, "{flag}");
    }
}

#[test]
fn help_flags_exit_zero_and_mention_plugin_new() {
    for args in [&["--help"][..], &["-h"][..], &["plugin", "--help"][..]] {
        let o = run(args);
        assert!(o.status.success(), "{args:?}: {}", stderr(&o));
        let out = stdout(&o);
        assert!(out.contains("plugin new"), "{args:?}: {out}");
    }
}

#[test]
fn plugin_new_generates_project_with_explicit_flags() {
    let dir = tmp_dir("flags");
    let o = run(&[
        "plugin",
        "new",
        dir.to_str().unwrap(),
        "--name",
        "my-x",
        "--material",
        "MyX",
    ]);
    assert!(o.status.success(), "stderr: {}", stderr(&o));
    let out = stdout(&o);
    assert!(out.contains("my-x"), "{out}");
    assert!(out.contains("MyX"), "{out}");
    assert!(out.contains("cargo build --manifest-path"), "{out}");
    assert!(out.contains("Cargo.toml"), "{out}");

    for rel in ["Cargo.toml", "src/lib.rs", "manifest.json", "README.md"] {
        assert!(dir.join(rel).is_file(), "missing {rel}");
    }

    let cargo = fs::read_to_string(dir.join("Cargo.toml")).unwrap();
    assert!(cargo.contains("name = \"my-x\""), "{cargo}");
    assert!(cargo.contains("crate-type = [\"cdylib\"]"), "{cargo}");
    assert!(
        cargo.contains("feajs-plugin-sdk = { path = \"../../crates/feajs-plugin-sdk\" }"),
        "{cargo}"
    );
    assert!(
        cargo.contains("feajs-plugin-abi = { path = \"../../crates/feajs-plugin-abi\" }"),
        "{cargo}"
    );
    // 模板自带独立 workspace（避免被根 workspace 显式 members 列表拒绝）。
    assert!(cargo.contains("[workspace]"), "{cargo}");

    let lib = fs::read_to_string(dir.join("src/lib.rs")).unwrap();
    assert!(lib.contains("SPDX-License-Identifier"), "{lib}");
    assert!(
        lib.contains("#[feajs_plugin(name = \"MyX\", plugin = \"my-x\")]"),
        "{lib}"
    );
    assert!(lib.contains("pub struct MyX"), "{lib}");
    assert!(lib.contains("impl PluginUniaxial for MyX"), "{lib}");
    assert!(!lib.contains("@@"), "unreplaced placeholder in lib.rs");

    let manifest = fs::read_to_string(dir.join("manifest.json")).unwrap();
    assert!(manifest.contains("\"name\": \"my-x\""), "{manifest}");
    assert!(manifest.contains("\"abi_version\": 1"), "{manifest}");
    assert!(manifest.contains("\"name\": \"MyX\""), "{manifest}");
    assert!(manifest.contains("\"kind\": \"uniaxial\""), "{manifest}");

    let readme = fs::read_to_string(dir.join("README.md")).unwrap();
    assert!(readme.contains("my-x"), "{readme}");
    assert!(readme.contains("MyX"), "{readme}");
    assert!(
        readme.contains("cargo build --manifest-path plugins/my-x/Cargo.toml"),
        "{readme}"
    );
    cleanup(&dir);
}

#[test]
fn plugin_new_derives_name_and_material_from_directory() {
    let base = tmp_dir("derive");
    let dir = base.join("my-widget");
    let o = run(&["plugin", "new", dir.to_str().unwrap()]);
    assert!(o.status.success(), "stderr: {}", stderr(&o));

    let lib = fs::read_to_string(dir.join("src/lib.rs")).unwrap();
    assert!(
        lib.contains("#[feajs_plugin(name = \"MyWidget\", plugin = \"my-widget\")]"),
        "{lib}"
    );
    assert!(lib.contains("pub struct MyWidget"), "{lib}");
    let cargo = fs::read_to_string(dir.join("Cargo.toml")).unwrap();
    assert!(cargo.contains("name = \"my-widget\""), "{cargo}");
    let manifest = fs::read_to_string(dir.join("manifest.json")).unwrap();
    assert!(manifest.contains("\"name\": \"my-widget\""), "{manifest}");
    assert!(manifest.contains("\"name\": \"MyWidget\""), "{manifest}");
    cleanup(&dir);
    cleanup(&base);
}

#[test]
fn plugin_new_allows_existing_empty_directory() {
    let dir = tmp_dir("empty");
    fs::create_dir_all(&dir).unwrap();
    let o = run(&["plugin", "new", dir.to_str().unwrap(), "--name", "empty-ok"]);
    assert!(o.status.success(), "stderr: {}", stderr(&o));
    assert!(dir.join("Cargo.toml").is_file());
    assert!(dir.join("src/lib.rs").is_file());
    cleanup(&dir);
}

#[test]
fn plugin_new_refuses_non_empty_directory_without_overwrite() {
    let dir = tmp_dir("nonempty");
    fs::create_dir_all(&dir).unwrap();
    let keep = dir.join("keep.txt");
    fs::write(&keep, "original content").unwrap();

    let o = run(&[
        "plugin",
        "new",
        dir.to_str().unwrap(),
        "--name",
        "should-fail",
    ]);
    assert!(!o.status.success(), "must fail on non-empty dir");
    let err = stderr(&o);
    assert!(err.contains("非空") || err.contains("拒绝覆盖"), "{err}");
    assert_eq!(fs::read_to_string(&keep).unwrap(), "original content");
    assert!(!dir.join("Cargo.toml").exists(), "must not write files");
    assert!(!dir.join("src").exists(), "must not create src/");
    cleanup(&dir);
}

#[test]
fn plugin_new_bad_arguments_exit_nonzero_with_message() {
    let cases: Vec<Vec<&str>> = vec![
        vec!["plugin", "new"],
        vec!["plugin", "new", "a", "b"],
        vec!["plugin", "new", "target/tmp/x", "--bogus"],
        vec!["plugin", "new", "target/tmp/x", "--name"],
        vec!["plugin", "new", "target/tmp/x", "--name", "Bad Name"],
        vec![
            "plugin",
            "new",
            "target/tmp/x",
            "--name",
            "good-name",
            "--material",
            "123Bad",
        ],
        vec![
            "plugin",
            "new",
            "target/tmp/x",
            "--name",
            "good-name",
            "--material",
            "fn",
        ],
        vec!["plugin", "frobnicate"],
        vec!["nonsense"],
    ];
    for args in cases {
        let o = run(&args);
        assert!(!o.status.success(), "{args:?} should fail");
        let err = stderr(&o);
        assert!(!err.trim().is_empty(), "{args:?}: empty stderr");
        assert!(err.contains("错误"), "{args:?}: {err}");
    }
    // 非法参数不得创建目录
    assert!(!Path::new("target/tmp/x/Cargo.toml").exists());
}

#[test]
fn plugin_new_refuses_existing_file_path() {
    let dir = tmp_dir("filepath");
    fs::create_dir_all(dir.parent().unwrap()).unwrap();
    fs::write(&dir, "not a dir").unwrap();
    let o = run(&[
        "plugin",
        "new",
        dir.to_str().unwrap(),
        "--name",
        "file-conflict",
    ]);
    assert!(!o.status.success());
    assert!(stderr(&o).contains("不是目录"), "{}", stderr(&o));
    cleanup(&dir);
}

/// 真实构建冒烟（默认忽略，手动运行）：在仓库 `plugins/` 下生成模板（依赖 path `../../crates/...`
/// 与独立 `[workspace]` 生效）→ `cargo build --manifest-path ...` 成功。无论成功/失败都清理临时目录。
///
/// 手动执行：`cargo test -p feajs-cli --test cli -- --ignored --nocapture`
#[test]
#[ignore = "真实 cargo build 冒烟（需数秒编译）；手动执行 --ignored"]
fn plugin_new_template_builds_in_repo_plugins_dir() {
    let repo = Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .expect("repo root");
    let plugins_dir = repo.join("plugins");
    fs::create_dir_all(&plugins_dir).expect("create plugins dir");
    let dir = plugins_dir.join(format!("_cli_smoke_tmp_{}", std::process::id()));
    cleanup(&dir);
    struct Guard(PathBuf);
    impl Drop for Guard {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }
    let _guard = Guard(dir.clone());

    let o = run(&[
        "plugin",
        "new",
        dir.to_str().unwrap(),
        "--name",
        "cli-smoke-tmp",
    ]);
    assert!(o.status.success(), "plugin new failed: {}", stderr(&o));
    let manifest = dir.join("Cargo.toml");
    assert!(manifest.is_file());

    let cargo = std::env::var("CARGO").unwrap_or_else(|_| "cargo".to_string());
    let build = Command::new(&cargo)
        .args(["build", "--manifest-path", manifest.to_str().unwrap()])
        .current_dir(repo)
        .output()
        .expect("spawn cargo build");
    assert!(
        build.status.success(),
        "cargo build --manifest-path failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&build.stdout),
        String::from_utf8_lossy(&build.stderr)
    );
    let dylib = if cfg!(target_os = "windows") {
        dir.join("target/debug/cli_smoke_tmp.dll")
    } else if cfg!(target_os = "macos") {
        dir.join("target/debug/libcli_smoke_tmp.dylib")
    } else {
        dir.join("target/debug/libcli_smoke_tmp.so")
    };
    assert!(dylib.is_file(), "missing built cdylib: {}", dylib.display());
}
