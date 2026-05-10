use std::env;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=wrapper.h");
    println!("cargo:rerun-if-changed=dbc/can1_sge08.h");
    println!("cargo:rerun-if-changed=dbc/can1_sge08.c");

    cc::Build::new()
        .file("dbc/can1_sge08.c")
        .include("dbc")
        .flag_if_supported("-Wno-unused-parameter")
        .compile("dbc_bindings");

    let bindings = bindgen::Builder::default()
        .header("wrapper.h")
        .allowlist_var("CAN_ID_(VCUINV(RR|RL|FR|FL)|INVERTER(RR|RL|FR|FL)[12])")
        .allowlist_type("can_0x(184|185|188|189|283|284|285|286|287|288|289|28a)_.*")
        .allowlist_function(
            "(decode|encode)_can_0x(184|185|188|189|283|284|285|286|287|288|289|28a)_.*",
        )
        .generate()
        .expect("failed to generate bindings");

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("missing OUT_DIR"));
    bindings
        .write_to_file(out_dir.join("bindings.rs"))
        .expect("failed to write bindings");
}
