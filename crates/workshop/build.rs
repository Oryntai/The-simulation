//! Программе нужен путь к MuJoCo во время запуска (rpath).
//! macOS: абсолютный — для этой папки, и относительный — если `sim/` перенесут вместе с `target/`.
//! Linux: только абсолютный (target может лежать вне sim/ через CARGO_TARGET_DIR,
//! тогда `$ORIGIN/../..` указал бы не туда).
fn main() {
    if let Ok(dir) = std::env::var("DEP_MUJOCO_FRAMEWORK_DIR") {
        println!("cargo:rustc-link-arg=-Wl,-rpath,{dir}");
    }
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("macos") {
        println!("cargo:rustc-link-arg=-Wl,-rpath,@executable_path/../../assets/third_party/mujoco");
    }
}
