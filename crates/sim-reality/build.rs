fn main() {
    // Путь к той же библиотеке, с которой связывается sim-mujoco
    // (macOS — каталог фреймворка, Linux — `linux/lib`).
    let mut dir =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/third_party/mujoco");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("linux") {
        dir = dir.join("linux/lib");
        dir = dir.canonicalize().unwrap_or(dir);
    }
    println!("cargo:rustc-link-arg=-Wl,-rpath,{}", dir.display());
}
