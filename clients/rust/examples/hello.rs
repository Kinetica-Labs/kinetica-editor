// The first rung from Rust, the same as examples/c/hello.c: a box falls on the floor and the answer of the measure is
// printed - by the operations' own structs (level 2, ops.rs). From the repository root:
// cargo run --manifest-path clients/rust/Cargo.toml --example hello
use kinetica::{ops, Scene};

fn main() {
    let mut scene = Scene::open("data").unwrap_or_else(|why| panic!("{why}"));
    let added = scene.run(&ops::SceneAdd::new("box").role("rigid").position([0.0, 1.0, 0.0]));
    let id: i64 = added.split("\"id\":").nth(1).and_then(|s| s.split(|c: char| !c.is_ascii_digit()).next()?.parse().ok()).unwrap_or(0);
    scene.run(&ops::SimStep::default().frames(60).state(false));
    let height = scene.run(&ops::SimMeasure::default().objects([id]));
    println!("{height}");
    std::process::exit(if id > 0 && height.contains("\"ok\":true") { 0 } else { 1 });
}
