//! Линкуемся с MuJoCo из sim/assets/third_party/mujoco (см. PROVENANCE.md)
//! и генерируем Rust-объявления из заголовков MuJoCo.
//!
//! macOS: `mujoco.framework`. Linux: `linux/include` и `linux/lib/libmujoco.so`.
//! Ветку выбираем по целевой ОС (`CARGO_CFG_TARGET_OS`), а не по ОС хоста.
//! Через `links = "mujoco"` зависимые crate получают `DEP_MUJOCO_FRAMEWORK_DIR` —
//! абсолютный каталог, где лежит библиотека (для их rpath).

use std::env;
use std::path::PathBuf;

fn main() {
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let base = manifest.join("../../assets/third_party/mujoco");
    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    println!("cargo:rerun-if-changed=build.rs");

    let (header, clang_args) = if target_os == "linux" {
        let root = base
            .join("linux")
            .canonicalize()
            .expect("нет sim/assets/third_party/mujoco/linux — см. sim/assets/third_party/PROVENANCE.md");
        let include = root.join("include");
        let lib = root.join("lib");
        let header = include.join("mujoco/mujoco.h");
        println!("cargo:rerun-if-changed={}", header.display());

        println!("cargo:rustc-link-search=native={}", lib.display());
        println!("cargo:rustc-link-lib=dylib=mujoco");
        // rpath абсолютный: target может лежать вне sim/ (CARGO_TARGET_DIR).
        println!("cargo:rustc-link-arg=-Wl,-rpath,{}", lib.display());
        println!("cargo:framework_dir={}", lib.display());
        (header, vec![format!("-I{}", include.display())])
    } else {
        let fw_dir = base
            .canonicalize()
            .expect("нет sim/assets/third_party/mujoco/mujoco.framework — см. sim/assets/third_party/PROVENANCE.md");
        let header = fw_dir.join("mujoco.framework/Headers/mujoco.h");
        println!("cargo:rerun-if-changed={}", header.display());

        println!("cargo:rustc-link-search=framework={}", fw_dir.display());
        println!("cargo:rustc-link-lib=framework=mujoco");
        // rpath для тестов этого crate; зависимым — через DEP_MUJOCO_FRAMEWORK_DIR.
        println!("cargo:rustc-link-arg=-Wl,-rpath,{}", fw_dir.display());
        println!("cargo:framework_dir={}", fw_dir.display());
        (header, vec![format!("-F{}", fw_dir.display())])
    };

    let bindings = bindgen::Builder::default()
        .header(header.to_str().unwrap())
        .clang_args(clang_args)
        .allowlist_function("mj_.*")
        .allowlist_function("mju_.*")
        .allowlist_function("mjs_.*")
        .allowlist_type("mj.*")
        .allowlist_var("mj.*")
        .constified_enum_module("mjt.*")
        .layout_tests(false)
        .generate_comments(false)
        .generate()
        .expect("bindgen не смог разобрать mujoco.h");
    let out = PathBuf::from(env::var("OUT_DIR").unwrap()).join("bindings.rs");
    bindings
        .write_to_file(out)
        .expect("не записать bindings.rs");
}
