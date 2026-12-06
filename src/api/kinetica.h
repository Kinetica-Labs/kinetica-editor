/* The C facade of the core (CApi.cpp): every operation of ops_list from any language with a C FFI - Rust, C#, Julia, Go,
   Python's ctypes - in its own process, no pipe. Four functions, because an operation is JSON in and JSON out: ke_call
   takes its name and arguments as the wire does and gives its answer as the wire does ({"ok": true, ...} or {"ok": false,
   "error": ...}). The C++ host behind it is api/Scene.h; the window's own operations (sim_play, view_*, ui_*) are not here.
   One thread per scene; the sensor tables and the probe are the process's, so one scene per process is the supported use. */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ke_scene ke_scene;

/* A scene with its sensor tables read from <data_dir>/sensors ("" - none). Null: the folder is not there - ke_error(null)
   says why. */
ke_scene* ke_open(const char* data_dir);

/* An operation by name with its arguments as a JSON object (null or "" - none): its answer as JSON, never null; free it with
   ke_free. Never throws and never exits: a mistake is {"ok": false, "error": ...} and the scene is as it was. */
char* ke_call(ke_scene* scene, const char* op, const char* args_json);

/* What ke_open could not do (null scene), else the last ke_call's error, "" when it went well; owned by the library. */
const char* ke_error(const ke_scene* scene);

void ke_free(char* answer);
void ke_close(ke_scene* scene);

#ifdef __cplusplus
}
#endif
