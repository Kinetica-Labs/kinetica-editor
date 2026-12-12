//! The JSON object an operation's arguments make (ops.rs): keys in the order they are put, values written as JSON.
#[derive(Default)]
pub struct Object {
    text: String,
}

fn quoted(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

impl Object {
    fn key(&mut self, k: &str) {
        self.text.push(if self.text.is_empty() { '{' } else { ',' });
        self.text.push_str(&quoted(k));
        self.text.push(':');
    }
    pub fn str(&mut self, k: &str, v: &str) {
        self.key(k);
        self.text.push_str(&quoted(v));
    }
    pub fn int(&mut self, k: &str, v: i64) {
        self.key(k);
        self.text.push_str(&v.to_string());
    }
    pub fn real(&mut self, k: &str, v: f64) {
        self.key(k);
        self.text.push_str(&v.to_string());
    }
    pub fn bool(&mut self, k: &str, v: bool) {
        self.key(k);
        self.text.push_str(if v { "true" } else { "false" });
    }
    pub fn reals(&mut self, k: &str, v: &[f64]) {
        self.key(k);
        self.text.push_str(&format!("[{}]", v.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(",")));
    }
    pub fn ints(&mut self, k: &str, v: &[i64]) {
        self.key(k);
        self.text.push_str(&format!("[{}]", v.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(",")));
    }
    /// A value that is JSON already (an object, nested arrays): written as it is.
    pub fn json(&mut self, k: &str, v: &str) {
        self.key(k);
        self.text.push_str(v);
    }
    pub fn end(self) -> String {
        if self.text.is_empty() { "{}".to_string() } else { self.text + "}" }
    }
}
