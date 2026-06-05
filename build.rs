use std::env;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=wrapper.h");
    println!("cargo:rerun-if-changed=can1/can1.h");
    println!("cargo:rerun-if-changed=can1/can1.c");

    cc::Build::new()
        .file("can1/can1.c")
        .include("can1")
        .flag_if_supported("-Wno-unused-parameter")
        .compile("dbc_bindings");

    let bindings = bindgen::Builder::default()
        .header("wrapper.h")
        .allowlist_var("CAN1_.*")
        .allowlist_type("can1_can_.*")
        .allowlist_function("can1_.*")
        .generate()
        .expect("failed to generate bindings");

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("missing OUT_DIR"));
    bindings.write_to_file(out_dir.join("bindings.rs")).expect(
        "failed to write bindings",
    );
}
