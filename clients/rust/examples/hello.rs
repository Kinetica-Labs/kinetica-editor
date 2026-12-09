// The first rung from Rust, the same as examples/c/hello.c: a box falls on the floor and the answer of the measure is
// printed. Run from the repository's root: cargo run --manifest-path clients/rust/Cargo.toml --example hello
use kinetica::Scene;

fn main() {
    let mut scene = Scene::open("data").unwrap_or_else(|why| panic!("{why}"));
    let added = scene.call("scene_add", r#"{"shape":"box","role":"rigid","position":[0,1,0]}"#);
    let id: u32 = added.split("\"id\":").nth(1).and_then(|s| s.split(|c: char| !c.is_ascii_digit()).next()?.parse().ok()).unwrap_or(0);
    scene.call("sim_step", r#"{"frames":60,"state":false}"#);
    let height = scene.call("sim_measure", &format!(r#"{{"objects":[{id}]}}"#));
    println!("{height}");
    std::process::exit(if id > 0 && height.contains("\"ok\":true") { 0 } else { 1 });
}
