// A Kinetica plugin in Rust: at the first touch of two scene objects both turn red; «Стоп» brings their colours back.
// The editor runs it with `cargo run` (Cargo.toml beside) and speaks to it on two wires of JSON lines, the same a
// Python plugin uses (docs/contracts/editor-plugin.md): the API - one call per line, answered by id - and the run's
// wire, where every frame of «Пуск» waits for the plugin's answer and brings the contacts of that frame.
use serde_json::{json, Value};
use std::collections::HashSet;
use std::io::{BufRead, BufReader, Write};
use std::net::TcpStream;

fn env(key: &str) -> String {
    std::env::var(key).unwrap_or_else(|_| panic!("{key}: the editor starts a plugin and gives it this"))
}

fn line(wire: &mut TcpStream, what: &Value) {
    wire.write_all(format!("{what}\n").as_bytes()).expect("the editor closed the wire");
}

fn main() {
    let (name, token) = (env("KE_PLUGIN_NAME"), env("KE_PLUGIN_TOKEN"));

    // The run's wire: say who we are and which events we want - each «Пуск» (a new history) and every frame, with its contacts.
    let mut run = TcpStream::connect(("127.0.0.1", env("KE_RUN_PORT").parse::<u16>().unwrap())).unwrap();
    run.set_nodelay(true).unwrap(); // the simulation waits for each answer
    line(&mut run, &json!({"name": name, "token": token, "hooks": ["play", "tick", "tick:contacts"]}));
    let mut frames = BufReader::new(run.try_clone().unwrap()).lines();
    let taken: Value = serde_json::from_str(&frames.next().unwrap().unwrap()).unwrap();
    assert!(taken["ok"] == true, "the run's wire refused the plugin: {taken}");

    // The API: the editor learns of the plugin; its answers we do not wait for - the frame must not.
    let mut api = TcpStream::connect(("127.0.0.1", env("KE_EDITOR_PORT").parse::<u16>().unwrap())).unwrap();
    api.set_nodelay(true).unwrap();
    let mut calls = 0;
    let mut call = |api: &mut TcpStream, op: &str, args: Value| {
        calls += 1;
        let mut envelope = json!({"id": calls, "op": op, "args": args, "src": format!("plugin:{name}")});
        if calls == 1 {
            envelope["token"] = json!(env("KE_API_TOKEN"));
        }
        line(api, &envelope);
    };
    call(&mut api, "plugin_register", json!({"name": name, "token": token, "file": file!(), "commands": []}));
    let answers = BufReader::new(api.try_clone().unwrap());
    std::thread::spawn(move || answers.lines().for_each(drop)); // read and let go

    let mut touched: HashSet<(u64, u64)> = HashSet::new();
    for frame in frames {
        let frame: Value = serde_json::from_str(&frame.unwrap()).unwrap();
        if frame["event"] == "play" {
            touched.clear(); // a new run, a new history
        }
        for hit in frame["args"]["contact_events"].as_array().into_iter().flatten() {
            let (a, b) = (hit["a"].as_u64().unwrap(), hit["b"].as_u64().unwrap());
            if hit["phase"] != "begin" || a == 0 || !touched.insert((a, b)) {
                continue; // only the first touch of a pair; 0 is the floor
            }
            println!("первое касание: {a} и {b} в {:.3} с, импульс {:.3} Н·с", hit["time"].as_f64().unwrap(), hit["impulse"].as_f64().unwrap_or(0.0));
            for id in [a, b] {
                call(&mut api, "scene_set", json!({"id": id, "line": "shape", "key": "color", "values": [0.95, 0.2, 0.15]}));
            }
        }
        line(&mut run, &json!({"call": frame["call"], "commands": {}, "draw": []}));
    }
}
