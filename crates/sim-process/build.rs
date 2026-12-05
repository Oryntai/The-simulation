//! Путь к библиотеке MuJoCo для тестов при транзитивной зависимости через sim-world.

fn main() {
    let mujoco = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/third_party/mujoco");
    match std::env::var("CARGO_CFG_TARGET_OS").as_deref() {
        Ok("macos") => println!("cargo:rustc-link-arg=-Wl,-rpath,{}", mujoco.display()),
        Ok("linux") => {
            let lib = mujoco.join("linux/lib");
            let lib = lib.canonicalize().unwrap_or(lib);
            println!("cargo:rustc-link-arg=-Wl,-rpath,{}", lib.display());
        }
        _ => {}
    }
}
