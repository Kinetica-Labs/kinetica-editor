// A script of the scene in Rust: the component «Перекраска при касании» on an object paints it at its first touch.
// Hung on an object in the side panel («+ Добавить компонент») like a Python script, with its colour as a field;
// «Стоп» brings the colours back. The editor runs this with `cargo run` (Cargo.toml beside) and speaks to it on two
// wires of JSON lines, the same a Python plugin uses (docs/contracts/editor-plugin.md): the API - a call per line,
// answered by its id - and the run's wire, where each frame of «Пуск» waits for the answer and brings its contacts.
use serde_json::{json, Value};
use std::collections::{HashMap, HashSet};
use std::io::{BufRead, BufReader, Lines, Write};
use std::net::TcpStream;

fn env(key: &str) -> String {
    std::env::var(key).unwrap_or_else(|_| panic!("{key}: the editor starts a plugin and gives it this"))
}

fn connect(port: &str) -> (TcpStream, Lines<BufReader<TcpStream>>) {
    let wire = TcpStream::connect(("127.0.0.1", env(port).parse::<u16>().unwrap())).unwrap();
    wire.set_nodelay(true).unwrap(); // the simulation waits for each answer
    let lines = BufReader::new(wire.try_clone().unwrap()).lines();
    (wire, lines)
}

fn say(wire: &mut TcpStream, what: &Value) {
    wire.write_all(format!("{what}\n").as_bytes()).expect("the editor closed the wire");
}

fn hear(lines: &mut Lines<BufReader<TcpStream>>) -> Value {
    serde_json::from_str(&lines.next().expect("the editor closed the wire").unwrap()).unwrap()
}

// The editor's API: one call, its answer.
struct Api {
    wire: TcpStream,
    lines: Lines<BufReader<TcpStream>>,
    calls: u64,
}

impl Api {
    fn call(&mut self, op: &str, args: Value) -> Value {
        self.calls += 1;
        let mut envelope = json!({"id": self.calls, "op": op, "args": args, "src": format!("plugin:{}", env("KE_PLUGIN_NAME"))});
        if self.calls == 1 {
            envelope["token"] = json!(env("KE_API_TOKEN"));
        }
        say(&mut self.wire, &envelope);
        hear(&mut self.lines)["result"].take()
    }
}

fn main() {
    let (name, token) = (env("KE_PLUGIN_NAME"), env("KE_PLUGIN_TOKEN"));
    let component = format!("{name}.recolor");

    // The run's wire: who we are and what we want - each «Пуск», every frame with its contacts.
    let (mut run, mut frames) = connect("KE_RUN_PORT");
    say(&mut run, &json!({"name": name, "token": token, "hooks": ["play", "tick", "tick:contacts"]}));
    let taken = hear(&mut frames);
    assert!(taken["ok"] == true, "the run's wire refused the plugin: {taken}");

    // The API: the component a person hangs on an object, its card made from these fields.
    let (wire, lines) = connect("KE_EDITOR_PORT");
    let mut api = Api { wire, lines, calls: 0 };
    let code = concat!(env!("CARGO_MANIFEST_DIR"), "/src/main.rs");
    api.call("plugin_register", json!({"name": name, "token": token, "file": code, "commands": [], "components": [{
        "name": "recolor", "label": "Перекраска при касании", "source_file": code, "source_line": 1,
        "help": "При первом касании другого объекта (не пола) объект меняет цвет; «Стоп» возвращает прежний",
        "order": ["color"],
        "fields": {"color": {"type": "vector", "default": [0.95, 0.2, 0.15], "label": "Цвет при касании"}}}]}));

    let mut painted: HashSet<u64> = HashSet::new(); // who has touched in this run
    let mut colour: HashMap<u64, Value> = HashMap::new(); // the objects carrying the component, their colour
    for frame in frames {
        let frame: Value = serde_json::from_str(&frame.unwrap()).unwrap();
        if frame["event"] == "play" {
            painted.clear();
            colour = api.call("component_list", json!({"type": component}))["components"].as_array().into_iter().flatten()
                .map(|row| (row["id"].as_u64().unwrap(), row["values"]["color"].clone())).collect();
        }
        for hit in frame["args"]["contact_events"].as_array().into_iter().flatten() {
            let (a, b) = (hit["a"].as_u64().unwrap(), hit["b"].as_u64().unwrap());
            if hit["phase"] != "begin" || a == 0 {
                continue; // a first touch only; 0 is the floor
            }
            for (me, other) in [(a, b), (b, a)] {
                if let Some(c) = colour.get(&me).filter(|_| painted.insert(me)) {
                    println!("{me} коснулся {other} в {:.3} с", hit["time"].as_f64().unwrap());
                    api.call("scene_set", json!({"id": me, "line": "shape", "key": "color", "values": c}));
                }
            }
        }
        say(&mut run, &json!({"call": frame["call"], "commands": {}, "draw": []}));
    }
}
