use std::{env, path::PathBuf};

use bindgen::Builder;

fn main() {
    let mut builder = Builder::default();
    if env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("wasm32") {
        // Use Clang's built-in stdint.h instead of the host's glibc headers.
        builder = builder.clang_arg("-ffreestanding");
    }
    let bindings = builder
        .header("headers/RoboCupGameControlData.hpp")
        .parse_callbacks(Box::new(bindgen::CargoCallbacks::new()))
        .layout_tests(false)
        .fit_macro_constants(true)
        .generate()
        .expect("Unable to generate bindings");

    let out_path = PathBuf::from(env::var("OUT_DIR").unwrap());
    bindings
        .write_to_file(out_path.join("bindings.rs"))
        .expect("Failed to write bindings");
}
