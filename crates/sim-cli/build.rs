//! Путь к динамической библиотеке для программы и тестов CLI.
//! Ветку выбираем по целевой ОС (`CARGO_CFG_TARGET_OS`), а не по ОС хоста.
fn main() {
    let mujoco = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/third_party/mujoco");
    match std::env::var("CARGO_CFG_TARGET_OS").as_deref() {
        Ok("macos") => {
            println!("cargo:rustc-link-arg=-Wl,-rpath,{}", mujoco.display());
        }
        Ok("linux") => {
            let lib = mujoco.join("linux/lib");
            let lib = lib.canonicalize().unwrap_or(lib);
            println!("cargo:rustc-link-arg=-Wl,-rpath,{}", lib.display());
        }
        _ => {}
    }
}
