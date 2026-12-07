// SCRIPT_LABEL - a script of the scene's objects in Rust («Скрипт ▾ → Rust» made this file). At ▶ one is made for each object
// that has it; write only the handlers you need: on_play, on_tick, on_stop, on_contact_begin, on_contact_stay,
// on_contact_end. Save the file: the editor builds it again and restarts it; println! goes to the API console.
use kinetica::serde_json::{json, Value};
use kinetica::{Ctx, Hit, Script};

struct CLASS_NAME {
    color: Value,
}

impl Script for CLASS_NAME {
    const LABEL: &'static str = "SCRIPT_LABEL";

    // The fields of its card in the side panel.
    fn fields() -> Value {
        json!({"color": {"type": "vector", "default": [0.95, 0.2, 0.15], "label": "Цвет при касании"}})
    }

    fn new(values: &Value) -> Self {
        CLASS_NAME { color: values["color"].clone() }
    }

    // Paints its object and the body it touched (hit.other; not the floor) - replace it with yours.
    fn on_contact_begin(&mut self, ctx: &mut Ctx, hit: &Hit) {
        if hit.other_is_body {
            ctx.set_color(ctx.me, &self.color);
            ctx.set_color(hit.other, &self.color);
        }
    }
}

fn main() {
    kinetica::run::<CLASS_NAME>()
}
