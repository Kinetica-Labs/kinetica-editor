//! A script of a Kinetica object in Rust: a type with the fields of its card and only the handlers it needs.
//!
//! ```ignore
//! struct Recolor { color: Value }
//! impl kinetica::Script for Recolor {
//!     const LABEL: &'static str = "Перекраска при касании";
//!     fn fields() -> Value { json!({"color": {"type": "vector", "default": [0.95, 0.2, 0.15], "label": "Цвет"}}) }
//!     fn new(values: &Value) -> Self { Recolor { color: values["color"].clone() } }
//!     fn on_contact_begin(&mut self, ctx: &mut kinetica::Ctx, _hit: &kinetica::Hit) { ctx.set_color(ctx.me, &self.color) }
//! }
//! fn main() { kinetica::run::<Recolor>() }
//! ```
//!
//! The editor starts the script's folder with `cargo run` and speaks two wires of JSON lines (docs/contracts/editor-plugin.md):
//! the API, and the run's wire where each frame of «Пуск» waits for the answer. The one `match` over the events is here, in
//! `run`; the handlers keep the names a Python script has.
use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Lines, Write};
use std::net::TcpStream;

pub use serde_json;

/// A touch of the script's object and another, as the engine saw it in this frame.
pub struct Hit {
    pub other: u64,
    /// The other is a body (rigid: moving or fixed), not an obstacle - the scene's floor, a wall with only a collider -
    /// nor the built-in floor of a scene without its own (id 0).
    pub other_is_body: bool,
    pub time: f64,      // s of the run
    pub point: Value,   // [x, y, z] m; none at the end of a touch
    pub normal: Value,  // from the object to the other
    pub impulse: f64,   // N s
}

/// What a handler may do: its object's id, and calls of the editor.
pub struct Ctx {
    pub me: u64,
    api: Api,
}

impl Ctx {
    /// Any operation of the editor, its answer (`ops_list` names them all).
    pub fn call(&mut self, op: &str, args: Value) -> Value {
        self.api.call(op, args)
    }
    /// The object it hangs under in the scene's tree (a wheel's axle); None at the root. Objects are named by their ids -
    /// handles that stay valid as the scene changes, never pointers into it.
    pub fn parent(&mut self, id: u64) -> Option<u64> {
        let block = self.call("scene_get", json!({"id": id}));
        let object = block["lines"].as_array()?.iter().find(|l| l[0] == "object")?.as_array()?.clone();
        let at = object.iter().position(|w| w == "parent")?;
        object.get(at + 1)?.as_u64().filter(|&p| p != 0)
    }
    /// What hangs right under it (an axle under its chassis).
    pub fn children(&mut self, id: u64) -> Vec<u64> {
        ids(&self.call("scene_list", json!({"parent": id})))
    }
    /// Everything anywhere under it, or only that kind of it: `descendants(car, Some("wheel"))`.
    pub fn descendants(&mut self, id: u64, kind: Option<&str>) -> Vec<u64> {
        let mut args = json!({"parent": id, "deep": true});
        if let Some(k) = kind {
            args["kind"] = json!(k);
        }
        ids(&self.call("scene_list", args))
    }
    /// The object under it by its name, or by the names down the tree joined with "/": `find(car, "Мост/Колесо 1")`.
    pub fn find(&mut self, id: u64, path: &str) -> Option<u64> {
        let mut here = id;
        for name in path.split('/') {
            let rows = self.call("scene_list", json!({"parent": here}));
            here = rows["objects"].as_array()?.iter().find(|r| r["name"] == name)?["id"].as_u64()?;
        }
        Some(here)
    }
    /// An object's colour, [r, g, b] in 0..1; while it runs, «Стоп» brings the old one back.
    pub fn set_color(&mut self, id: u64, color: &Value) {
        self.call("scene_set", json!({"id": id, "line": "shape", "key": "color", "values": color}));
    }
}

/// A script of an object. Each handler does nothing unless written.
pub trait Script: Sized {
    const LABEL: &'static str;
    /// Its card's fields: {name: {type, default, label, unit?, minimum?, maximum?}}.
    fn fields() -> Value {
        json!({})
    }
    /// One for each object carrying it at «Пуск», from the values of its card.
    fn new(values: &Value) -> Self;
    fn on_play(&mut self, _ctx: &mut Ctx) {}
    fn on_tick(&mut self, _ctx: &mut Ctx, _dt: f64) {}
    fn on_stop(&mut self, _ctx: &mut Ctx) {}
    fn on_contact_begin(&mut self, _ctx: &mut Ctx, _hit: &Hit) {}
    fn on_contact_stay(&mut self, _ctx: &mut Ctx, _hit: &Hit) {}
    fn on_contact_end(&mut self, _ctx: &mut Ctx, _hit: &Hit) {}
}

fn ids(listed: &Value) -> Vec<u64> {
    listed["objects"].as_array().into_iter().flatten().filter_map(|o| o["id"].as_u64()).collect()
}

fn env(key: &str) -> String {
    std::env::var(key).unwrap_or_else(|_| panic!("{key}: the editor starts a script and gives it this"))
}

type Wire = (TcpStream, Lines<BufReader<TcpStream>>);

fn connect(port: &str) -> Wire {
    let wire = TcpStream::connect(("127.0.0.1", env(port).parse::<u16>().unwrap())).unwrap();
    wire.set_nodelay(true).unwrap(); // the simulation waits for each answer
    let lines = BufReader::new(wire.try_clone().unwrap()).lines();
    (wire, lines)
}

fn say(wire: &mut TcpStream, what: &Value) {
    wire.write_all(format!("{what}\n").as_bytes()).expect("the editor closed the wire");
}

fn hear(lines: &mut Lines<BufReader<TcpStream>>) -> Option<Value> {
    Some(serde_json::from_str(&lines.next()?.ok()?).unwrap())
}

struct Api {
    wire: Wire,
    calls: u64,
}

impl Api {
    fn call(&mut self, op: &str, args: Value) -> Value {
        self.calls += 1;
        let mut envelope = json!({"id": self.calls, "op": op, "args": args, "src": format!("plugin:{}", env("KE_PLUGIN_NAME"))});
        if self.calls == 1 {
            envelope["token"] = json!(env("KE_API_TOKEN"));
        }
        say(&mut self.wire.0, &envelope);
        let answer = hear(&mut self.wire.1).expect("the editor closed the API");
        if answer["result"]["ok"] == false {
            eprintln!("{op}: {}", answer["result"]["error"]);
        }
        answer["result"].clone()
    }
}

/// Serve the script `S` until the editor stops it: its card, then each «Пуск» on every object carrying it.
pub fn run<S: Script>() {
    let (name, token) = (env("KE_PLUGIN_NAME"), env("KE_PLUGIN_TOKEN"));
    let (mut run, mut frames) = connect("KE_RUN_PORT");
    say(&mut run, &json!({"name": name, "token": token, "hooks": ["play", "tick", "stop", "tick:contacts"]}));
    let taken = hear(&mut frames).unwrap_or_default();
    assert!(taken["ok"] == true, "the run's wire refused the script: {taken}");

    let mut ctx = Ctx { me: 0, api: Api { wire: connect("KE_EDITOR_PORT"), calls: 0 } };
    let code = std::env::current_dir().unwrap().join("src/main.rs").display().to_string();
    let fields = S::fields();
    let order: Vec<&String> = fields.as_object().map(|f| f.keys().collect()).unwrap_or_default();
    ctx.call("plugin_register", json!({"name": name, "token": token, "file": code, "commands": [], "components": [{
        "name": "script", "label": S::LABEL, "help": "", "source_file": code, "source_line": 1, "order": order, "fields": fields}]}));

    let mut scripts: Vec<(u64, S)> = Vec::new();
    let mut bodies: Vec<u64> = Vec::new(); // the scene's bodies at «Пуск» (scene_list kind body)
    while let Some(frame) = hear(&mut frames) {
        let args = &frame["args"];
        match frame["event"].as_str().unwrap_or("") {
            "play" => {
                let listed = ctx.call("scene_list", json!({"kind": "body"}));
                bodies = ids(&listed);
                let rows = ctx.call("component_list", json!({"type": format!("{name}.script")}));
                scripts = rows["components"].as_array().into_iter().flatten()
                    .map(|row| {
                        let mut values = row["values"].clone(); // a field the card never set: its default
                        for (key, field) in fields.as_object().into_iter().flatten() {
                            if values.get(key).map_or(true, Value::is_null) {
                                values[key] = field["default"].clone();
                            }
                        }
                        (row["id"].as_u64().unwrap(), S::new(&values))
                    }).collect();
                for (me, s) in scripts.iter_mut() {
                    ctx.me = *me;
                    s.on_play(&mut ctx);
                }
            }
            "tick" => {
                for hit in args["contact_events"].as_array().into_iter().flatten() {
                    let (a, b) = (hit["a"].as_u64().unwrap_or(0), hit["b"].as_u64().unwrap_or(0));
                    for (me, s) in scripts.iter_mut().filter(|(me, _)| *me == a || *me == b) {
                        ctx.me = *me;
                        let other = if *me == a { b } else { a };
                        let h = Hit { other, other_is_body: bodies.contains(&other), time: hit["time"].as_f64().unwrap_or(0.0),
                                      point: hit["point"].clone(), normal: hit["normal"].clone(), impulse: hit["impulse"].as_f64().unwrap_or(0.0) };
                        match hit["phase"].as_str().unwrap_or("") {
                            "begin" => s.on_contact_begin(&mut ctx, &h),
                            "stay" => s.on_contact_stay(&mut ctx, &h),
                            _ => s.on_contact_end(&mut ctx, &h),
                        }
                    }
                }
                let dt = args["dt"].as_f64().unwrap_or(0.0);
                for (me, s) in scripts.iter_mut() {
                    ctx.me = *me;
                    s.on_tick(&mut ctx, dt);
                }
            }
            "stop" => {
                for (me, s) in scripts.iter_mut() {
                    ctx.me = *me;
                    s.on_stop(&mut ctx);
                }
                scripts.clear();
            }
            _ => {}
        }
        say(&mut run, &json!({"call": frame["call"], "commands": {}, "draw": []}));
    }
}
