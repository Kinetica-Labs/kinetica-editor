// «Перекраска при касании»: hung on an object in the side panel, it paints the object at its first touch of another.
use kinetica::serde_json::{json, Value};
use kinetica::{Ctx, Hit, Script};

struct Recolor {
    color: Value,
    touched: bool,
}

impl Script for Recolor {
    const LABEL: &'static str = "Перекраска при касании";

    fn fields() -> Value {
        json!({"color": {"type": "vector", "default": [0.95, 0.2, 0.15], "label": "Цвет при касании"}})
    }

    fn new(values: &Value) -> Self {
        Recolor { color: values["color"].clone(), touched: false }
    }

    fn on_contact_begin(&mut self, ctx: &mut Ctx, hit: &Hit) {
        if hit.other_is_body && !self.touched { // the first touch of another body, not of the floor
            self.touched = true;
            println!("{} коснулся {} в {:.3} с", ctx.me, hit.other, hit.time);
            ctx.set_color(ctx.me, &self.color);
        }
    }
}

fn main() {
    kinetica::run::<Recolor>()
}
