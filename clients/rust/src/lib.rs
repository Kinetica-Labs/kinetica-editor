//! Kinetica's core from Rust: a `Scene` and `call` - an operation of ops_list by name, its arguments and its answer as
//! JSON text, as the wire and kinetica.h carry them (the C facade, src/api/kinetica.h; the C example examples/c/hello.c).
//! No JSON library is chosen for you: pass and parse the text with the one your program has.
use std::ffi::{c_char, CStr, CString};

mod json;
pub mod ops;
pub use ops::Operation;

#[repr(C)]
struct KeScene {
    _private: [u8; 0],
}

#[link(name = "kinetica_c")]
extern "C" {
    fn ke_open(data_dir: *const c_char) -> *mut KeScene;
    fn ke_call(scene: *mut KeScene, op: *const c_char, args_json: *const c_char) -> *mut c_char;
    fn ke_error(scene: *const KeScene) -> *const c_char;
    fn ke_free(answer: *mut c_char);
    fn ke_close(scene: *mut KeScene);
}

/// One scene of the core; one thread at a time (it is not Sync), one per process is the supported use.
pub struct Scene {
    raw: *mut KeScene,
}

impl Scene {
    /// A scene with the sensor tables of `<data_dir>/sensors` ("" - none); Err says why it could not open.
    pub fn open(data_dir: &str) -> Result<Scene, String> {
        let dir = CString::new(data_dir).map_err(|e| e.to_string())?;
        let raw = unsafe { ke_open(dir.as_ptr()) };
        if raw.is_null() {
            return Err(unsafe { CStr::from_ptr(ke_error(std::ptr::null())) }.to_string_lossy().into_owned());
        }
        Ok(Scene { raw })
    }

    /// An operation with its arguments as a JSON object ("" - none): its answer, `{"ok": true, ...}` or
    /// `{"ok": false, "error": ...}` - a mistake never panics and leaves the scene as it was.
    pub fn call(&mut self, op: &str, args_json: &str) -> String {
        let (op, args) = match (CString::new(op), CString::new(args_json)) {
            (Ok(op), Ok(args)) => (op, args),
            _ => return r#"{"ok":false,"error":"a NUL inside the operation's name or arguments"}"#.to_string(),
        };
        unsafe {
            let answer = ke_call(self.raw, op.as_ptr(), args.as_ptr());
            let text = CStr::from_ptr(answer).to_string_lossy().into_owned();
            ke_free(answer);
            text
        }
    }

    /// An operation of level 2 (ops.rs): `scene.run(&ops::SceneAdd::new("box").position([0.0, 1.0, 0.0]))`.
    pub fn run<O: Operation>(&mut self, op: &O) -> String {
        self.call(O::NAME, &op.args_json())
    }
}

impl Drop for Scene {
    fn drop(&mut self) {
        unsafe { ke_close(self.raw) }
    }
}
