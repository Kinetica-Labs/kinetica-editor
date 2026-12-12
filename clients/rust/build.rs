// Where the linker finds kinetica_c: KE_LIB_DIR, else the repository's build/ (cmake --build build --target kinetica_c).
fn main() {
    let dir = std::env::var("KE_LIB_DIR").unwrap_or_else(|_| format!("{}/../../build", env!("CARGO_MANIFEST_DIR")));
    println!("cargo:rustc-link-search=native={dir}");
    println!("cargo:rustc-link-arg=-Wl,-rpath,{dir}");
    println!("cargo:rerun-if-env-changed=KE_LIB_DIR");
}
