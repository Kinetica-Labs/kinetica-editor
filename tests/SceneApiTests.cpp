// The scene with no window (api/Scene.h). The bar is the recording of the window: every line of
// tests/data/window-transcript.jsonl that the window alone does not answer goes through a Scene and must come out as the
// window said it (the machine's timing and the operating system's words masked). Around it, what the recording cannot
// say: the operations list, a world that takes an edit and one that does not, the words of this host's own refusals, its
// files, and that two scenes given one script say one thing.
#include "devices/Lens.h"
#include "TestRunner.h"

#include "api/Scene.h"
#include "scene/Assembly.h"
#include "api/kinetica.h"
#include "core/Format.h"
#include "core/Json.h"
#include "scene/SceneEdits.h"
#include "scene/SceneOps.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <stdexcept>

namespace {

namespace fs = std::filesystem;

std::string slurp(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    std::stringstream text;
    text << file.rdbuf();
    return text.str();
}

Value fixture(const char* name) { return parseJson(slurp(std::string(KE_TEST_DATA) + "/" + name)); }

// A copy of v without the keys `drop` names, at any depth, and with every text passed through `text`.
Value rebuild(const Value& v, const std::function<bool(const std::string&)>& drop, const std::function<std::string(const std::string&)>& text) {
    switch (v.type()) {
    case Value::Type::Text: return Value(text(v.text()));
    case Value::Type::List: {
        Value out = Value::list();
        for (const Value& item : v.items()) out.push(rebuild(item, drop, text));
        return out;
    }
    case Value::Type::Map: {
        Value out = Value::map();
        for (const std::string& key : v.keys())
            if (!drop(key)) out.set(key, rebuild(v[key], drop, text));
        return out;
    }
    default: return v;
    }
}

std::string replaceAll(std::string s, const std::string& from, const std::string& to) {
    for (size_t at = s.find(from); at != std::string::npos; at = s.find(from, at + to.size())) s.replace(at, from.size(), to);
    return s;
}

// What the machine said about itself: the key and its whole value go.
bool timing(const std::string& key) { return key == "step_ms" || key == "frame_timing"; }
std::string plain(const Value& v) { return toJson(rebuild(v, timing, [](const std::string& s) { return s; })); }

// A joint's shape edited while built: the window answers until_stop and stops a frame later, the host stops at once.
Value stoppedInPlace(const Value& answer) {
    if (!answer.has("until_stop")) return answer;
    Value out = Value::map();
    for (const std::string& key : answer.keys())
        if (key != "until_stop") out.set(key, answer[key]);
    out.set("play_stopped", true);
    out.set("reload", "joints");
    return out;
}

// The keys of a map named in `keys` hold "<masked>": the operating system's words, which no host says alike.
// Two answers of a built world, recorded on one machine and computed on another: the same shape, words and whole
// numbers, and every measured number within a hundredth (of itself, and 0.01 near zero). The engine's last bits depend
// on the compiler (seen between GCC 11 and GCC 15: the eighth digit of an angle after a frame, and after 6000 frames
// the residual spin of bodies at rest, 0.003 rad/s, in its first) - one machine's own repeatability is the physics
// tests' matter (PhysicsTests.cpp), not this recording's.
bool closeAnswers(const Value& a, const Value& b) {
    if (a.type() != b.type()) return false;
    switch (a.type()) {
    case Value::Type::Number: {
        const double x = a.number(), y = b.number();
        return x == y || std::fabs(x - y) <= 1e-2 + 1e-2 * std::max(std::fabs(x), std::fabs(y));
    }
    case Value::Type::List:
    case Value::Type::Map: {
        if (a.size() != b.size() || a.keys() != b.keys()) return false;
        for (size_t i = 0; i < a.items().size(); ++i)
            if (!closeAnswers(a.items()[i], b.items()[i])) return false;
        return true;
    }
    default: return toJson(a) == toJson(b);
    }
}

Value maskKeys(const Value& v, const Value& keys) {
    Value out = Value::map();
    for (const std::string& k : v.keys()) {
        bool hit = false;
        for (const Value& masked : keys.items()) hit = hit || masked.text() == k;
        out.set(k, hit ? Value("<masked>") : v[k]);
    }
    return out;
}

// Where the window stood the light (over the point it took: 1.5 m below) or the camera (at its eye) that row `made` added
// and a later scene_get shows: the argument the window filled in.
Value placeOf(const std::vector<Value>& rows, size_t made, bool light) {
    for (size_t k = made + 1; k < rows.size(); ++k)
        if (rows[k]["request"]["op"].text() == "scene_get" && rows[k]["request"]["args"]["id"].integer() == rows[made]["answer"]["id"].integer())
            for (const Value& entry : rows[k]["answer"]["lines"].items())
                if (entry.items().size() > 4 && entry.items()[0].text() == "pose")
                    return vectorValue(Vector3(Real(entry.items()[2].number()), Real(entry.items()[3].number() - (light ? 1.5 : 0.0)), Real(entry.items()[4].number())));
    CHECK(false, "no scene_get after line %d shows where the window put it", rows[made]["n"].integer());
    return Value();
}

struct Folder {
    fs::path path;
    Folder() {
        std::error_code ec;
        path = fs::temp_directory_path(ec) / ("ke-scene-api-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        fs::create_directories(path, ec);
    }
    ~Folder() {
        std::error_code ec;
        fs::remove_all(path, ec);
    }
    std::string text() const { return path.generic_u8string(); } // forward slashes: it goes into JSON and is compared with answers
};

Value call(Scene& scene, const char* op, const char* args = "{}") { return scene.call(op, parseJson(args)); }

} // namespace

void testSceneApiTranscript() {
    Folder dir;
    Scene scene(KE_DATA);
    Value selection = Value::list(); // what the window held selected, by its selection_set lines
    int compared = 0, windowOnly = 0, raw = 0, written = 0;
    const auto inDir = [&](const std::string& s) { return replaceAll(s, "{DIR}", dir.text()); };
    const auto keep = [](const std::string&) { return false; };
    std::vector<Value> rows;
    std::istringstream lines(slurp(std::string(KE_TEST_DATA) + "/window-transcript.jsonl"));
    std::string line;
    std::getline(lines, line); // the first line explains the fields
    while (std::getline(lines, line)) rows.push_back(parseJson(line));
    for (size_t at = 0; at < rows.size(); ++at) {
        const Value& row = rows[at];
        const int n = row["n"].integer();
        if (row.has("write_file")) {
            std::ofstream(fs::u8path(inDir(row["write_file"]["path"].text())), std::ios::binary) << inDir(row["write_file"]["text"].text());
            ++written;
            continue;
        }
        if (row.has("raw")) { // a line sent as it is: its answer is the wire's, not this host's - what it does to the scene is
            ++raw;
            Value sent;
            std::string why;
            if (parseJson(row["raw"].text(), sent, why) && sent.type() == Value::Type::Map && sent["op"].type() == Value::Type::Text) scene.call(sent["op"].text(), sent["args"]);
            continue;
        }
        const Value request = row["request"];
        Value args = rebuild(request["args"], keep, inDir);
        const SceneOp* core = findSceneOp(request["op"].text());
        if (request["op"].text() == "selection_set") selection = args["ids"];
        for (const Value& key : row["filled"].items()) // where the window put what it made: read off its own scene_get of it
            if (request["op"].text().rfind("scene_add_", 0) == 0) args.set(key.text(), placeOf(rows, at, key.text() == "at"));
        if (core && core->takesIds && args.type() == Value::Type::Map && !args.has("ids") && row["filled"].type() == Value::Type::List) args.set("ids", selection); // the window's selection
        const Value got = scene.call(request["op"].text(), args);
        if (row.has("window_only")) { // run for what it does to the lines after it; its answer is the window's
            ++windowOnly;
            continue;
        }
        Value want = rebuild(row["answer"], keep, inDir);
        Value mine = got;
        if (row.has("mask")) {
            want = maskKeys(want, row["mask"]);
            mine = maskKeys(mine, row["mask"]);
        } else if (row.has("by_design")) {
            want = stoppedInPlace(want);
        }
        ++compared;
        const bool measured = scene.simulation() != nullptr; // the engine's numbers: equal to the last bit only on the machine that recorded them
        CHECK(plain(want) == plain(mine) || (measured && closeAnswers(parseJson(plain(want)), parseJson(plain(mine)))), "line %d (%s)\n    request: %s\n    window:  %s\n    host:    %s", n, row["note"].text().c_str(),
              toJson(request).c_str(), plain(want).c_str(), plain(mine).c_str());
    }
    std::printf("  transcript: %d answers compared, %d run with the answer left to the window (a selection, a view, a clock, the list of its own "
                "operations), %d raw lines run for their effect (their answers are the wire's), %d files written\n", compared, windowOnly, raw, written);
    CHECK(compared > 150, "most of the recording is compared (%d)", compared);
}

void testSceneApiOperationsList() {
    Scene scene(KE_DATA);
    const Value all = call(scene, "ops_list");
    CHECK(all["ok"].truth(), "ops_list answers");
    CHECK(all["protocol_version"].integer() == kProtocolVersion, "ops_list says the protocol's version: what a client built for it may call");
    std::map<std::string, Value> window;
    const Value recorded = fixture("ops-list.json");
    for (const Value& op : recorded["ops"].items()) window[op["name"].text()] = op;
    for (const Value& op : all["ops"].items()) {
        const std::string name = op["name"].text();
        CHECK(window.count(name) && toJson(op) == toJson(window[name]), "the entry of %s is the window's", name.c_str());
    }
    CHECK(all["ops"].items().size() == sceneOps().size() + worldOps().size() + hostOps().size(),
          "it lists the core's, the world's and the host's own operations, no other (%zu)", all["ops"].items().size());
    for (const char* absent : {"sim_play", "sim_pause", "sim_record", "selection_get", "view_screenshot"})
        CHECK(toJson(all).find(std::string("\"name\":\"") + absent + "\"") == std::string::npos, "%s is the window's alone", absent);

    const Value sim = call(scene, "ops_list", R"({"families": ["sim"]})");
    std::vector<std::string> names;
    for (const Value& op : sim["ops"].items()) names.push_back(op["name"].text());
    CHECK((names == std::vector<std::string>{"sim_contacts", "sim_impulse", "sim_measure", "sim_preview", "sim_state", "sim_step", "sim_stop"}), "the sim family is seven operations (%zu)", names.size());
    CHECK(call(scene, "ops_list", R"({"families": ["edit", "scene_x"]})")["ops"].items().size() == 2, "a family is the text before the first underscore: edit_undo, edit_redo");
    const auto brief = call(scene, "ops_list", R"({"families":["sim"],"names":["sim_step","sim_step","scene_add","sim_"],"brief":true})");
    const auto& hits = brief["ops"].items();
    CHECK(hits.size() == 1 && hits.front()["name"].text() == "sim_step" && hits.front().size() == 3 &&
          hits.front()["args"].text() == window["sim_step"]["args"].text() &&
          hits.front()["kind"].text() == "window" && brief["protocol_version"].integer() == kProtocolVersion,
          "brief exact search intersects families without duplicates or schema");
    CHECK(toJson(call(scene,"ops_list",R"({"names":["scene_add"]})")["ops"]) == "[" + toJson(window["scene_add"]) + "]",
          "exact lookup preserves the full entry by default");
    CHECK(call(scene,"ops_list",R"({"names":[]})")["ops"].items().empty(), "an empty selection cannot dump the catalog");
}

void testSceneApiBuiltWorld() {
    Scene scene(KE_DATA);
    const Value light = call(scene, "scene_add_light", R"({"kind": "point", "at": [0, 1, 0]})");
    const Value box = call(scene, "scene_add", R"({"shape": "box", "role": "rigid", "position": [0, 1, 0]})");
    CHECK(light["ok"].truth() && box["ok"].truth() && scene.mode() == PlayMode::Edit && !scene.simulation(), "a scene of a light and a box, not built");
    const std::string id = std::to_string(box["id"].integer());
    const std::string lightId = std::to_string(light["id"].integer());

    const std::string boundsArgs = "{\"ids\":[" + id + "," + id + "]}";
    const Value envelope = call(scene, "scene_bounds", boundsArgs.c_str());
    CHECK(envelope["objects"].size() == 1 && envelope["unit"].text() == "m" &&
          envelope["bounds"]["center"].items().at(1).number() == 1, "bounds measure a box once in world metres");
    for (const char* bad : {"{}", R"({"ids":[]})", R"({"ids":[-1]})", R"({"ids":[1.2]})", R"({"ids":[999]})"})
        CHECK(!call(scene, "scene_bounds", bad)["ok"].truth(), "invalid bounds input refused: %s", bad);
    const Value stepped = call(scene, "sim_step", R"({"frames": 3})");
    CHECK(stepped["ok"].truth() && stepped["frame"].integer() == 3 && scene.mode() == PlayMode::Paused && scene.simulation(), "a step builds the world and steps it in place");
    const Value state = call(scene, "sim_state");
    CHECK(state["mode"].text() == "paused" && state["frame"].integer() == 3 && !state.has("frame_timing"), "sim_state says its mode and keeps no frame timing");
    const std::string only = "{\"ids\": [" + id + "]}";
    const Value few = call(scene, "sim_state", only.c_str());
    CHECK(few["shapes"].size() == 1 && few["shapes"].items()[0]["id"].integer() == box["id"].integer() && !few.has("sensors") && !few.has("joints"), "sim_state with ids is those bodies' poses alone");

    const double was = scene.graph().lights.front().intensity;
    const Value taken = call(scene, "scene_set", ("{\"id\": " + lightId + ", \"line\": \"kind\", \"key\": \"intensity\", \"values\": [7]}").c_str());
    CHECK(taken["ok"].truth() && taken["until_stop"].text() == untilStopNote() && !taken.has("play_stopped") && scene.simulation() &&
              scene.graph().lights.front().intensity == 7,
          "a light is taken by the world on the way: until_stop, still built");
    CHECK(call(scene, "sim_step", R"({"frames": 1})")["frame"].integer() == 4, "and the world goes on");
    // until: a wait instead of a loop of polls - the box falls from y 1 to the floor; stepping until it is near y 0.2 ends
    // the wait before the frames' limit, and a point it never reaches waits the whole limit and says so.
    const std::string fall = "{\"frames\": 600, \"state\": false, \"until\": {\"body\": " + id + ", \"point\": [0, 0.2, 0], \"radius\": 0.15}}";
    const Value waited = call(scene, "sim_step", fall.c_str());
    CHECK(waited["ok"].truth() && waited["reached"].truth() && waited["completed_frames"].integer() > 0 && waited["completed_frames"].integer() < 600,
          "sim_step until stops as soon as the body is near the point: reached, %d of 600 frames", waited["completed_frames"].integer());
    const std::string far = "{\"frames\": 30, \"state\": false, \"until\": {\"body\": " + id + ", \"point\": [5, 5, 5]}}";
    const Value never = call(scene, "sim_step", far.c_str());
    CHECK(never["ok"].truth() && !never["reached"].truth() && never["completed_frames"].integer() == 30, "a point it never reaches: the whole limit, reached false");
    CHECK(!call(scene, "sim_step", R"({"until": {"body": 0, "point": [0, 0, 0]}})")["error"].text().empty() &&
              !call(scene, "sim_step", ("{\"until\": {\"body\": " + id + ", \"point\": [0, 0]}}").c_str())["error"].text().empty(),
          "a wrong until is refused in words: no body, a point of two numbers");
    CHECK(call(scene, "sim_stop")["mode"].text() == "edit" && scene.graph().lights.front().intensity == was && !scene.simulation(),
          "Stop brings the scene back: what the world took is gone");
    CHECK(call(scene, "sim_stop")["mode"].text() == "edit", "Stop in edit mode answers the mode too");

    call(scene, "sim_step", R"({"frames": 3})");
    const Value moved = call(scene, "scene_move", ("{\"ids\": [" + id + "], \"by\": [0, 0.1, 0]}").c_str());
    CHECK(moved["ok"].truth() && moved["play_stopped"].truth() && moved["reload"].text() == "bodies" && !moved.has("until_stop") &&
              scene.mode() == PlayMode::Edit && !scene.simulation(),
          "a body moved while built stops the world and keeps the edit: play_stopped, reload bodies");
    CHECK(call(scene, "sim_state")["mode"].text() == "edit", "the mode is edit");
    CHECK(call(scene, "sim_step", R"({"frames": 1})")["frame"].integer() == 1, "the next step builds a new world at frame 0");
    const Value undone = call(scene, "edit_undo");
    CHECK(undone["ok"].truth() && undone["play_stopped"].truth() && undone["reload"].text() == "bodies", "an undo while built says it the same way");
    CHECK(call(scene, "sim_state")["mode"].text() == "edit", "and the world is dropped");

    const Value force = call(scene, "scene_add_force", R"({"shape": "directional", "mode": "constant", "at": [0, 3, 0]})");
    call(scene, "sim_step", R"({"frames": 2})");
    const Value stronger = call(scene, "scene_set", ("{\"id\": " + std::to_string(force["id"].integer()) + ", \"line\": \"effect\", \"key\": \"strength\", \"values\": [20]}").c_str());
    CHECK(stronger["ok"].truth() && !stronger.has("play_stopped") && scene.simulation() && scene.mode() == PlayMode::Paused &&
              scene.simulation()->robot()->graph().forces.front().strength == 20,
          "a force's strength is taken by the running world, not rebuilt");
    CHECK(call(scene, "force_fire", ("{\"id\": " + std::to_string(force["id"].integer()) + "}").c_str())["error"].text().find("constant") != std::string::npos,
          "force_fire of a constant force is refused");

    call(scene, "sim_step", R"({"frames": 0})");
    CHECK(scene.simulation() && call(scene, "scene_new")["ok"].truth() && scene.mode() == PlayMode::Edit && scene.graph().entities.size() == 1,
          "a new scene stops a built world");
    CHECK(!call(scene, "sim_measure", R"({"scene": true})")["error"].text().empty(), "the world's own operations answer in edit mode with no world: in words");
}

void testSceneApiRefusals() {
    Scene scene(KE_DATA);
    const Value play = call(scene, "sim_play");
    CHECK(!play["ok"].truth() && play["error"].text() == "нет операции «sim_play» в kinetica-core: часов нет, время идёт по sim_step (scene.run, scene.step)",
          "sim_play says there is no clock (%s)", play["error"].text().c_str());
    CHECK(call(scene, "sim_pause")["error"].text().find("часов нет") != std::string::npos, "so does sim_pause");
    const Value other = call(scene, "selection_get");
    CHECK(other["error"].text() == "нет операции «selection_get» в kinetica-core (ops_list называет все её операции; выбор, вид, консоль, плагины и журнал есть только у окна)",
          "an operation of the window alone is named so (%s)", other["error"].text().c_str());
    CHECK(call(scene, "scene_list", R"({"nope": 1})")["error"].text().find("nope") != std::string::npos, "an unknown field is refused by the schema");
    CHECK(scene.call("scene_list", parseJson("[1]"))["ok"].truth(), "arguments that are no object act as none");
    CHECK(call(scene, "scene_delete")["error"].text() == "no objects to act on: pass ids", "no selection to fill ids from: the operation's own words");
    bool thrown = false;
    try {
        Scene gone("/no/such/folder/for/ke");
    } catch (const std::runtime_error& e) {
        thrown = std::string(e.what()).find("нет каталога data/sensors") == 0;
    }
    CHECK(thrown, "a data folder that is not there throws, in words");
    Scene none("");
    CHECK(call(none, "scene_list")["ok"].truth(), "an empty name is no tables, on purpose");
}

void testSceneApiFiles() {
    Folder dir;
    Scene scene(KE_DATA);
    const std::string base = dir.text();
    call(scene, "scene_add", R"({"shape": "box"})");
    const Value saved = scene.call("scene_save", parseJson("{\"file\": \"" + base + "/a.kscene\"}"));
    CHECK(saved["ok"].truth() && saved["file"].text() == base + "/a.kscene", "a save answers the absolute path");
    CHECK(slurp(base + "/a.kscene") == scene.graph().save() && !fs::exists(fs::path(base) / "a.kscene.part"), "the file is the scene's text, and no part is left");

    Scene other(KE_DATA);
    CHECK(other.call("scene_open", parseJson("{\"file\": \"" + base + "/a.kscene\"}"))["ok"].truth() && other.graph().save() == scene.graph().save(),
          "it opens in another host as the same scene");
    CHECK(call(other, "edit_undo")["undone"].truth() && other.graph().entities.size() == 1 + 0, "an open is one step: its undo brings the floor back");

    const auto refused = [&](const char* op, const std::string& file) {
        Value args = Value::map();
        args.set("file", file);
        return scene.call(op, args)["error"].text();
    };
    CHECK(refused("scene_open", "") == "не назван файл", "an open of no name");
    CHECK(refused("scene_save", "") == "не назван файл", "a save of no name");
    CHECK(refused("scene_open", base + "/none.kscene") == "нет файла «" + base + "/none.kscene»", "an open of a file that is not there");
    CHECK(refused("scene_open", "none-here.kscene").find("нет файла «none-here.kscene» (искали: ") == 0, "a relative name says where it looked");
    CHECK(refused("scene_open", base) == "«" + base + "» - каталог, а не файл", "an open of a folder");
    CHECK(refused("scene_save", base + "/no/x.kscene") == "нет каталога «" + base + "/no» для файла «" + base + "/no/x.kscene»", "a save into a folder that is not there");
    std::ofstream(fs::path(base) / "bad.kscene") << "this is not a scene\nfoo bar\n";
    CHECK(refused("scene_open", base + "/bad.kscene") == "line 1: cannot read 'this'", "a scene that does not parse keeps the core's words");
    CHECK(scene.graph().entities.size() == 2, "a failed open changes nothing");
    std::ofstream(fs::path(base) / "newer.kscene") << "# Kinetica scene (Kinetica 99.0.0)\nhologram size 1\n";
    CHECK(refused("scene_open", base + "/newer.kscene").find("line 2: cannot read 'hologram' - the file was written by Kinetica 99.0.0, newer than this program") == 0,
          "a word of a newer program is refused naming the program that wrote it");
    std::ofstream(fs::path(base) / "older.kscene") << "# Kinetica scene (Kinetica 0.0.1)\nhologram size 1\n";
    CHECK(refused("scene_open", base + "/older.kscene") == "line 2: cannot read 'hologram'", "an older program's file is not called newer");
    CHECK(scene.graph().save().rfind("# Kinetica scene (Kinetica ", 0) == 0, "a saved scene names the program that wrote it");

    std::ofstream(fs::path(base) / "latin.kscene", std::ios::binary) << "# Kinetica scene\nentity \"A\xE9\"\n  shape box size 1 1 1\nend\n";
    CHECK(other.call("scene_open", parseJson("{\"file\": \"" + base + "/latin.kscene\"}"))["ok"].truth() && toJson(call(other, "scene_list")).find("\\ufffd") == std::string::npos &&
              validUtf8(other.graph().entities.back().name) == other.graph().entities.back().name,
          "a name with a byte that is no UTF-8 is repaired on reading");
}

void testSceneApiTwoScenesAgree() {
    const auto script = [] {
        Scene scene(KE_DATA);
        std::string out;
        for (const auto& [op, args] : std::vector<std::pair<const char*, const char*>>{
                 {"scene_add", R"({"shape": "box", "role": "rigid", "position": [0, 1, 0]})"},
                 {"scene_add", R"({"shape": "sphere", "role": "rigid", "position": [0.3, 2, 0]})"},
                 {"sim_step", R"({"frames": 60})"},
                 {"scene_add", R"({"shape": "cone", "role": "rigid", "position": [-1, 1, 0]})"},
                 {"sim_step", R"({"frames": 30})"},
                 {"sim_state", "{}"},
                 {"scene_get", "{}"}})
            out += plain(call(scene, op, args)) + "\n";
        return out;
    };
    const std::string first = script(), second = script();
    CHECK(first == second && first.size() > 2000, "the same script on two fresh scenes says the same text, but for the machine's timing (%zu)", first.size());
}

// Hyper-operations: one scene_batch builds a robot - a box, a wheel, the hinge between them by "$1" and "$0" - and a
// reference to no step is refused with words; assembly_add puts the built-in sports car in, whole, in one call.
void testSceneApiHyperOperations() {
    Scene scene(KE_DATA);
    const Value built = call(scene, "scene_batch", R"({"ops": [
        {"op": "scene_add", "args": {"shape": "box", "position": [0, 0.3, 0], "size": [0.6, 0.05, 0.3], "role": "rigid"}},
        {"op": "scene_add", "args": {"shape": "cylinder", "position": [0, 0.3, 0.2], "size": [0.2, 0.06, 0.2], "role": "rigid"}},
        {"op": "assembly_joint", "args": {"a": "$1", "b": "$0", "type": "hinge", "anchor": [0, 0.3, 0.18], "axis": [0, 0, 1]}}]})");
    const auto& steps = built["results"].items();
    CHECK(built["ok"].truth() && steps.size() == 3 && scene.graph().joints.size() == 1 && scene.graph().joints[0].a == uint32_t(steps[1]["id"].integer()) &&
              scene.graph().joints[0].b == uint32_t(steps[0]["id"].integer()), "one batch: two shapes and the hinge between them: %s", built["error"].text("").c_str());
    const Value wrong = call(scene, "scene_batch", R"({"ops": [{"op": "assembly_joint", "args": {"a": "$4", "b": 0, "type": "hinge"}}]})");
    CHECK(!wrong["ok"].truth() && wrong["error"].text().find("no earlier step 4") != std::string::npos, "a reference to no step: %s", wrong["error"].text().c_str());
    const size_t before = scene.graph().entities.size();
    const Value car = call(scene, "assembly_add", R"({"name": "Спорткар", "position": [3, 0, 0]})");
    CHECK(car["ok"].truth() && scene.graph().entities.size() == before + 14 && scene.graph().drivers.size() == 2 && scene.graph().controllers.size() == 1,
          "the sports car in one call: %s", car["error"].text("").c_str());
    const Value bigger = call(scene, "assembly_add", R"({"name": "Спорткар", "position": [-3, 0, 0], "overrides": [{"name": "Батарея 1", "line": "cells", "key": "parallel", "values": [2]}]})");
    const auto pack = std::find_if(scene.graph().batteries.begin(), scene.graph().batteries.end(), [&](const BatteryObject& b) { return b.id == uint32_t(bigger["ids"]["31"].integer()); });
    CHECK(bigger["ok"].truth() && pack != scene.graph().batteries.end() && pack->parallel == 2, "an override changes its part as it goes in: %s", bigger["error"].text("").c_str());
    CHECK(!call(scene, "assembly_add", R"({"name": "Спорткар", "overrides": [{"name": "Нет такой", "line": "cells", "key": "parallel", "values": [2]}]})")["ok"].truth(),
          "an override of no part is refused, nothing put in");
    const std::string drivers = std::to_string(scene.graph().drivers[0].id);
    const Value notPack = scene.call("assembly_power", parseJson("{\"joint\": " + std::to_string(scene.graph().drivers[0].joint) + ", \"battery\": " + drivers + "}"));
    CHECK(!notPack["ok"].truth() && notPack["error"].text().find("is no battery") != std::string::npos, "a driver's id given for a battery is refused: %s",
          notPack["error"].text("").c_str());
    {
        const auto packs = scene.graph().batteries.size();
        const auto motors = scene.graph().drivers.size();
        const std::string start = "{\"joint\":" + std::to_string(scene.graph().drivers[0].joint);
        const auto wire = [&](const std::string& args) { return scene.call("assembly_power", parseJson(start + args + "}")); };
        const Value own = wire(",\"new_battery\":true");
        const int fresh = own["battery"].integer();
        CHECK(own["ok"].truth() && fresh > 0 && scene.graph().batteries.size() == packs + 1 &&
              int(scene.graph().batteries.back().id) == fresh && int(scene.graph().drivers.back().battery) == fresh,
              "a second robot gets an independent pack");
        const std::string use = ",\"battery\":" + std::to_string(fresh);
        CHECK(!wire(use + ",\"new_battery\":true")["ok"].truth() && scene.graph().drivers.size() == motors + 1 &&
              scene.graph().batteries.size() == packs + 1, "conflicting battery selectors leave no extra pack or driver");
        CHECK(wire(use)["battery"].integer() == fresh && scene.graph().batteries.size() == packs + 1,
              "another motor can share the new pack");
        CHECK(wire("")["battery"].integer() == int(scene.graph().batteries.front().id), "default still selects the first pack");
        for (int i = 0; i < 3; ++i) call(scene, "edit_undo");
        CHECK(scene.graph().batteries.size() == packs && scene.graph().drivers.size() == motors,
              "undo removes just the created drivers and their new pack");
    }
    const Value listed = call(scene, "assembly_list");
    bool found = false;
    for (const Value& a : listed["assemblies"].items()) found = found || a["name"].text() == "Спорткар";
    CHECK(found, "assembly_list names the built-in sports car");
    // «Файл → Импорт…» as an operation: the model a new shape named after its file, at its own size (a unit a metre),
    // standing on the floor (whose top is y = 0); a file that is not there refused, nothing put in.
    const size_t entitiesBefore = scene.graph().entities.size();
    const Value imported = scene.call("scene_import", parseJson(std::string("{\"file\": \"") + KE_EXAMPLES + "/models/house.obj\"}"));
    const Entity* house = imported["ok"].truth() ? findEntity(scene.graph(), uint32_t(imported["id"].integer())) : nullptr;
    CHECK(house && house->name == "house" && std::fabs(maxComp(house->size) - 1) < 1e-3_r && std::fabs(house->position.y - 0.5_r * house->size.y) < 1e-5_r &&
              house->shape == ShapeKind::Mesh && !imported.has("scale"),
          "scene_import: a model a shape named after its file, at its own size (the house: 1 m), standing on the floor: %s", imported["error"].text("").c_str());
    const Value huskyWheel = scene.call("scene_import", parseJson(std::string("{\"file\": \"") + KE_EXAMPLES + "/models/husky-a200/wheel.obj\"}"));
    const Entity* tyre = huskyWheel["ok"].truth() ? findEntity(scene.graph(), uint32_t(huskyWheel["id"].integer())) : nullptr;
    CHECK(tyre && std::fabs(tyre->size.x - 0.356_r) < 2e-3_r && std::fabs(tyre->size.y - 0.114_r) < 2e-3_r,
          "scene_import keeps a model's own size: the Husky wheel 0.356 m across, not 1 m: %s", toJson(huskyWheel).c_str());
    { // a wheel's model with a cylinder collider is round: its own axis is its collider's (a mesh's facet gave 15° off)
        const uint32_t id = uint32_t(huskyWheel["id"].integer());
        call(scene, "scene_set", ("{\"id\": " + std::to_string(id) + ", \"line\": \"shape\", \"key\": \"rotation\", \"values\": [90, 0, 0]}").c_str());
        Vector3 centre, axis;
        const bool bare = roundAxis(scene.graph(), id, centre, axis);
        call(scene, "scene_collider", ("{\"id\": " + std::to_string(id) + ", \"kind\": \"cylinder\"}").c_str());
        const bool round = roundAxis(scene.graph(), id, centre, axis);
        CHECK(!bare && round && std::fabs(std::fabs(axis.z) - 1) < 1e-3_r, "a model with a cylinder collider is round, about its collider's axis (z here): %g %g %g",
              double(axis.x), double(axis.y), double(axis.z));
    }
    const Value missing = call(scene, "scene_import", R"({"file": "no-such-model.obj"})");
    CHECK(!missing["ok"].truth() && scene.graph().entities.size() == entitiesBefore + 2, "a model's file that is not there is refused, nothing put in");
    // The physics engine: world_get lists those built in, the first the default; a scene names one in its physics line -
    // kept in the file -, and a word that is no engine here is refused with the list; a scene naming none writes no word.
    const Value worldNow = call(scene, "world_get", "{}");
    const std::string first = worldNow["engines"].items().empty() ? "" : worldNow["engines"].items()[0].text("");
    CHECK(first == "box3d" && worldNow["text"].text("").find("engine") == std::string::npos, "world_get lists the engines, the first box3d; none named, none written");
    const Value named = call(scene, "world_set", R"({"line": "physics", "key": "engine", "values": ["box3d"]})");
    const Value other = call(scene, "world_set", R"({"line": "physics", "key": "engine", "values": ["no_such_engine"]})");
    CHECK(named["ok"].truth() && scene.graph().world.physics.engine == "box3d" && scene.graph().save().find("physics engine box3d") != std::string::npos,
          "a scene names its engine in the physics line: %s", named["error"].text("").c_str());
    CHECK(!other["ok"].truth() && other["error"].text("").find("box3d") != std::string::npos && scene.graph().world.physics.engine == "box3d",
          "an engine not built in is refused, naming those there are: %s", other["error"].text("").c_str());
    call(scene, "world_set", R"({"line":"physics","key":"engine","values":["kinetica-physics"]})");
    SceneGraph selected;
    std::string problem;
    CHECK(call(scene, "world_set", R"({"line":"physics","key":"solver","values":["box_step"]})")["ok"].truth() &&
          selected.load(scene.graph().save(), problem) && selected.world.physics.solver == "box_step",
          "a Kinetica solver survives a scene round trip");
    CHECK(!call(scene, "world_set", R"({"line":"physics","key":"solver","values":["bad"]})")["ok"].truth() &&
          scene.graph().world.physics.solver == "box_step", "unknown solvers leave the scene unchanged");
    call(scene, "world_set", R"({"line":"physics","key":"gpu","values":[1]})");
    CHECK(scene.graph().world.physics.solver == "mass" && scene.graph().world.physics.gpu, "GPU selects the mass solver");
    call(scene, "world_set", R"({"line":"physics","key":"solver","values":["exact"]})");
    CHECK(!scene.graph().world.physics.gpu && scene.graph().world.physics.solver == "exact", "exact mode is CPU only");
    call(scene, "world_set", R"({"line":"physics","key":"engine","values":["box3d"]})");
    CHECK(scene.graph().world.physics.solver.empty(), "selecting Box3D clears the Kinetica solver");
    // The scene's plugins: world_set line plugins names them in the line 'plugins', world_get reads them back, a file keeps them; a
    // name that is no folder's is refused, and none named writes no line.
    const Value named2 = call(scene, "world_set", R"({"line": "plugins", "values": ["chess", "textures", "chess"]})");
    const Value badPlugin = call(scene, "world_set", R"({"line": "plugins", "values": ["Шахматы"]})");
    SceneGraph withPlugins;
    std::string pluginsError;
    CHECK(named2["ok"].truth() && call(scene, "world_get", "{}")["plugins"].items().size() == 2 &&
              scene.graph().save().find("\nplugins chess textures\n") != std::string::npos && !badPlugin["ok"].truth() &&
              withPlugins.load(scene.graph().save(), pluginsError) && withPlugins.world.plugins.size() == 2,
          "world_set line plugins names the scene's plugins in its line 'plugins', once each; world_get reads them; a wrong name is refused: %s", pluginsError.c_str());
    call(scene, "world_set", R"({"line": "plugins", "values": []})");
    CHECK(scene.graph().save().find("\nplugins") == std::string::npos, "a scene naming no plugin writes no line 'plugins'");
    // A camera - one lens, no depth: assembly_sensor puts it on a face looking out, its line keeps its picture's numbers.
    const Value block = call(scene, "scene_add", R"({"shape": "box", "position": [0, 0.5, 0], "size": [0.2, 0.2, 0.2]})");
    const Value lens = call(scene, "assembly_sensor", ("{\"target\": " + std::to_string(block["id"].integer()) + R"(, "kind": "camera", "face": "+x"})").c_str());
    const SensorObject* cam = nullptr;
    for (const SensorObject& o : scene.graph().sensors)
        if (lens["ok"].truth() && o.id == uint32_t(lens["id"].integer())) cam = &o;
    SceneGraph withCamera;
    std::string cameraError;
    CHECK(cam && cam->kind == SensorKind::Camera && scene.graph().save().find("  camera width 640 height 360 fov 65") != std::string::npos &&
              withCamera.load(scene.graph().save(), cameraError) && withCamera.sensors.back().kind == SensorKind::Camera,
          "a camera sensor goes on a face and its line survives a round trip: %s %s", lens["error"].text("").c_str(), cameraError.c_str());
    // Its lens: OpenCV's distortion, written only when not ideal, and the model inverts - a point distorted and undistorted is
    // where it was (a barrel of a wide lens, to the frame's corner).
    const Value bent = call(scene, "scene_set", ("{\"id\": " + std::to_string(lens["id"].integer()) + R"(, "line": "camera", "key": "distortion", "values": [-0.28, 0.07, 0.001, -0.0005, 0]})").c_str());
    const Value straightened = call(scene, "scene_set", ("{\"id\": " + std::to_string(lens["id"].integer()) + R"(, "line": "camera", "key": "rectify", "values": [0.5]})").c_str());
    SceneGraph rectified;
    std::string rectifiedError;
    CHECK(straightened["ok"].truth() && scene.graph().save().find(" rectify 0.5\n") != std::string::npos && rectified.load(scene.graph().save(), rectifiedError) &&
              rectified.sensors.back().rectify == 0.5_r,
          "a camera's picture made straight: rectify 0.5 written and read back: %s", rectifiedError.c_str());
    const LensDistortion wide{{-0.28_r, 0.07_r, 0.001_r, -0.0005_r, 0, 0, 0, 0}};
    const LensDistortion minima{{0.3603_r, -1.6285_r, -0.00067_r, -0.00109_r, 3.1132_r, 0.0861_r, 0.0828_r, -0.1237_r}}; // a factory's 8, rational
    Real mx, my, ux, uy;
    minima.distort(0.4_r, -0.3_r, mx, my);
    minima.undistort(mx, my, ux, uy);
    Real xd, yd, x, y;
    wide.distort(0.6_r, 0.45_r, xd, yd);
    wide.undistort(xd, yd, x, y);
    CHECK(bent["ok"].truth() && scene.graph().save().find(" distortion -0.28 0.07 0.001 -0.0005 0") != std::string::npos && std::fabs(double(x - 0.6_r)) < 1e-5 &&
              std::fabs(double(y - 0.45_r)) < 1e-5 && xd < 0.6_r && std::fabs(double(ux - 0.4_r)) < 1e-5 && std::fabs(double(uy + 0.3_r)) < 1e-5,
          "a camera's lens: distortion written as given, the barrel pulls the corner in (%.4f) and undistort brings it back (%.6f, %.6f); "
          "the rational model of 8 inverts too (%.6f, %.6f)", double(xd), double(x), double(y), double(ux), double(uy));
    // A fisheye (4 numbers): written as 4, read back as one; its angle mapping inverts; 80 degrees off the axis still has a
    // ray (a pinhole's tangent is 5.7 there), and its focal length puts a 160 degree field on the frame's width.
    std::string fishText = scene.graph().save();
    fishText.replace(fishText.find(" distortion -0.28 0.07 0.001 -0.0005 0"), std::string(" distortion -0.28 0.07 0.001 -0.0005 0").size(), " distortion 0.02 -0.01 0.003 -0.0004");
    SceneGraph fishBack;
    std::string fishError;
    const bool fishRead = fishBack.load(fishText, fishError) && fishBack.sensors.back().lens.fisheye &&
                          fishBack.save().find(" distortion 0.02 -0.01 0.003 -0.0004 rectify") != std::string::npos;
    LensDistortion eye;
    eye.fisheye = true, eye.D = {0.02_r, -0.01_r, 0.003_r, -0.0004_r, 0, 0, 0, 0};
    Real fx, fy, bx, by;
    eye.distort(0.9_r, -0.7_r, fx, fy);
    eye.undistort(fx, fy, bx, by);
    const Real side = eye.fisheyeAngle(ke::degToRad(80));
    const std::array<Real, 3> sideways = eye.ray(side, 0);
    const Real f160 = eye.focalFor(640, 160);
    CHECK(fishRead && std::fabs(double(bx - 0.9_r)) < 1e-5 && std::fabs(double(by + 0.7_r)) < 1e-5 && std::fabs(double(sideways[2]) - std::cos(double(ke::degToRad(80)))) < 1e-4 &&
              std::fabs(double(f160 * eye.fisheyeAngle(ke::degToRad(80))) - 320) < 1e-2,
          "a fisheye lens: 4 numbers read back as one (%s), its mapping inverts (%.6f, %.6f), a ray 80 degrees off the axis (z %.4f), "
          "f = %.1f px puts 160 degrees on 640 px", fishError.c_str(), double(bx), double(by), double(sideways[2]), double(f160));
    // The card's focal field: a calibration's fx back to the field of view - fovFor undoes focalFor, for a pinhole and a fisheye.
    LensDistortion pin;
    pin.D = {-0.28_r, 0.07_r, 0, 0, 0, 0, 0, 0};
    const Real pinBack = pin.fovFor(640, pin.focalFor(640, 70)), fishBack160 = eye.fovFor(640, f160);
    CHECK(std::fabs(double(pinBack) - 70) < 1e-3 && std::fabs(double(fishBack160) - 160) < 1e-3,
          "fovFor does not undo focalFor: a pinhole's 70 degrees back as %f, a fisheye's 160 as %f", double(pinBack), double(fishBack160));
    // scene_set on the lens: new numbers take the key's whole run - D of 3 over a fisheye's 4 is refused, not the old fourth kept;
    // 5 make a pinhole's; a field of view out of range says its range.
    SceneGraph lensed = fishBack;
    const uint32_t lensId = lensed.sensors.back().id;
    std::string short3, tooWide;
    const bool refused3 = !setField(lensed, lensId, "camera", "distortion", {"-0.3", "0.1", "0.3"}, short3);
    std::string five;
    const bool took5 = setField(lensed, lensId, "camera", "distortion", {"-0.3", "0.1", "0", "0", "0.02"}, five) && !lensed.sensors.back().lens.fisheye &&
                       std::fabs(double(lensed.sensors.back().lens.D[4]) - 0.02) < 1e-6;
    const bool refusedWide = !setField(lensed, lensId, "camera", "fov", {"200"}, tooWide) && tooWide.find("below 170") != std::string::npos;
    CHECK(refused3 && short3.find("got 3") != std::string::npos && took5 && refusedWide,
          "scene_set on a lens: D of 3 refused (%s), D of 5 a pinhole's (%s), fov 200 refused with its range (%s)", short3.c_str(), five.c_str(), tooWide.c_str());
    SceneGraph foreign;
    std::string foreignError;
    CHECK(!foreign.load("world gravity 0 -9.81 0\nphysics engine no_such_engine\n", foreignError) && foreignError.find("box3d") != std::string::npos,
          "a file naming an engine not built in is refused with the list: %s", foreignError.c_str());
    // On the graphics card: world_get names the engines that can; the key gpu is written only when on (older files read the
    // same) and survives a round trip.
    CHECK(worldNow["gpu_engines"].type() == Value::Type::List && worldNow["text"].text("").find("gpu") == std::string::npos,
          "world_get lists the engines that can run on the card; the processor writes no word");
    const Value onCard = call(scene, "world_set", R"({"line": "physics", "key": "gpu", "values": [1]})");
    SceneGraph carded;
    std::string cardError;
    CHECK(onCard["ok"].truth() && carded.load(scene.graph().save(), cardError) && carded.world.physics.gpu &&
              scene.graph().save().find(" gpu 1\n") != std::string::npos,
          "gpu 1 in the physics line survives a round trip: %s %s", onCard["error"].text("").c_str(), cardError.c_str());
    call(scene, "world_set", R"({"line": "physics", "key": "gpu", "values": [0]})");
    // An example studied before one's own is built: the ready car in words, its shock absorbers and its motors' drivers,
    // and the scene as it was; an assembly that is not there is refused, naming those there are.
    const size_t objects = scene.graph().entities.size();
    const Value studied = call(scene, "assembly_describe", R"({"name": "Спорткар"})");
    const std::string words = studied["text"].text("");
    CHECK(studied["ok"].truth() && words.find("Шасси") != std::string::npos && words.find("ползун") != std::string::npos &&
              words.find("драйвер") != std::string::npos && scene.graph().entities.size() == objects,
          "assembly_describe tells the sports car in words, the scene untouched: %s", studied["error"].text("").c_str());
    const Value none = call(scene, "assembly_describe", R"({"name": "Нет такой"})");
    CHECK(!none["ok"].truth() && none["error"].text().find("Спорткар") != std::string::npos, "an assembly not there is refused, the ones there named");
    // assembly_check: the ready car has nothing wrong; a wheel moved after its joint was made is named with how far it is off,
    // and the scene is not touched by asking.
    Scene checked(KE_DATA);
    call(checked, "assembly_add", R"({"name": "Спорткар"})");
    CHECK(call(checked, "assembly_check")["clean"].truth(), "the ready sports car passes assembly_check: %s", toJson(call(checked, "assembly_check")).c_str());
    const auto wheel = std::find_if(checked.graph().entities.begin(), checked.graph().entities.end(), [](const Entity& e) { return e.name == "Колесо ЗП"; });
    CHECK(wheel != checked.graph().entities.end(), "the sports car has the rear right wheel");
    if (wheel != checked.graph().entities.end()) {
        const uint32_t wheelId = wheel->id;
        const std::string args = "{\"body\":" + std::to_string(wheelId) +
                                 R"(, "shape":"directional", "mode":"constant", "at":[-6,1,6]})";
        const Value field = call(checked, "scene_add_force", args.c_str());
        CHECK(field["ok"].truth() && call(checked, "assembly_check")["clean"].truth(), "a force glyph on a wheel contributes no collision bounds");
        const std::string move = "{\"id\": " + std::to_string(wheelId) + R"(, "line": "shape", "key": "position", "values": [-0.35, 0.5, 0.32]})";
        CHECK(call(checked, "scene_set", move.c_str())["ok"].truth() && call(checked, "assembly_check")["clean"].truth(),
              "a wheel moved by itself takes its joint along: still clean");
        const auto joint = std::find_if(checked.graph().joints.begin(), checked.graph().joints.end(), [&](const JointObject& j) { return j.a == wheelId; });
        const std::string apart = "{\"id\": " + std::to_string(joint->id) + R"(, "line": "link", "key": "anchor_b", "values": [0, 0.5, 0]})";
        call(checked, "scene_set", apart.c_str());
        const Value off = call(checked, "assembly_check");
        const Value& first = off["problems"].items().empty() ? off : off["problems"].items()[0];
        CHECK(!off["clean"].truth() && first["kind"].text() == "joint_apart" && first["text"].text().find("mm off") != std::string::npos,
              "a joint's point set off its wheel is joint_apart, mm off: %s", toJson(off).c_str());
    }
    // A servo too weak for what hangs on it: an arm 0.5 m and 2 kg at its end need M g r = 2.62 kg 9.81 0.44 m = 11.3 N m at
    // the worst angle; 5 N m is joint_weak with that number (measured: the load falls from 1 m to 0.54 m), 20 N m is clean.
    for (const double most : {5.0, 20.0}) {
        Scene weak(KE_DATA);
        const auto add = [&](const char* json) { return std::to_string(call(weak, "scene_add", json)["id"].integer()); };
        const std::string base = add(R"({"shape": "box", "position": [0, 1, 0], "size": [0.1, 0.1, 0.1], "fixed": true})");
        const std::string arm = add(R"({"shape": "box", "position": [0.3, 1, 0], "size": [0.5, 0.05, 0.05], "role": "rigid"})");
        const std::string load = add(R"({"shape": "box", "position": [0.55, 1, 0], "size": [0.1, 0.1, 0.1], "role": "rigid", "density": 2000})");
        call(weak, "assembly_joint", ("{\"a\": " + load + ", \"b\": " + arm + ", \"type\": \"weld\"}").c_str());
        const Value servo = call(weak, "assembly_actuator", ("{\"a\": " + arm + ", \"b\": " + base + ", \"axis\": [0, 0, 1], \"anchor\": [0.05, 1, 0]}").c_str());
        call(weak, "scene_set", ("{\"id\": " + std::to_string(servo["joint"].integer()) + R"(, "line": "drive", "key": "force", "values": [)" + format("%g", most) + "]}").c_str());
        const Value told = call(weak, "assembly_check");
        const Value& p = told["problems"].items().empty() ? told : told["problems"].items()[0];
        CHECK(most < 10 ? p["kind"].text("") == "joint_weak" && std::fabs(p["off"].number(0) - 11.34) < 0.1 && p["dof"].text("") == "rx" : told["clean"].truth(),
              "a %g N m servo under 11.3 N m of load: %s", most, toJson(told).c_str());
    }
    // A double pendulum with a light first link: measured, 12 500:1 swings right (peak 3 m/s), 125 000:1 throws it at 33 m/s;
    // the check says mass_ratio past 20 000 with the light link and the ratio.
    for (const double density : {1.0, 0.1}) {
        Scene chain(KE_DATA);
        const auto add = [&](const std::string& json) { return std::to_string(call(chain, "scene_add", json.c_str())["id"].integer()); };
        const std::string base = add(R"({"shape": "box", "position": [0, 1.5, 0], "size": [0.1, 0.1, 0.1], "fixed": true})");
        const std::string light = add(R"({"shape": "box", "position": [0.25, 1.5, 0], "size": [0.3, 0.04, 0.04], "role": "rigid", "density": )" + format("%g", density) + "}");
        const std::string heavy = add(R"({"shape": "box", "position": [0.55, 1.5, 0], "size": [0.3, 0.1, 0.1], "role": "rigid", "density": 2000})");
        call(chain, "assembly_joint", ("{\"a\": " + light + ", \"b\": " + base + ", \"type\": \"hinge\"}").c_str());
        call(chain, "assembly_joint", ("{\"a\": " + heavy + ", \"b\": " + light + ", \"type\": \"hinge\"}").c_str());
        const Value told = call(chain, "assembly_check");
        const Value& p = told["problems"].items().empty() ? told : told["problems"].items()[0];
        CHECK(density > 0.5 ? told["clean"].truth()
                            : p["kind"].text("") == "mass_ratio" && std::to_string(p["with"].integer()) == light && std::fabs(p["off"].number(0) - 125000) < 100,
              "a first link of density %g under a 2000 one: %s", density, toJson(told).c_str());
    }
    // A free body with no collider falls through everything at Play (a newcomer's ball, -100 m): the check says no_collider;
    // a collider, or a joint holding it, makes it clean.
    {
        Scene loose(KE_DATA);
        const std::string ball = std::to_string(call(loose, "scene_add", R"({"shape": "sphere", "position": [0, 1, 0], "size": [0.2, 0.2, 0.2]})")["id"].integer());
        call(loose, "scene_role", ("{\"ids\": [" + ball + "], \"role\": \"rigid\", \"independent\": true}").c_str()); // «Добавить компонент → Твёрдое тело»
        const Value told = call(loose, "assembly_check");
        const Value& p = told["problems"].items().empty() ? told : told["problems"].items()[0];
        CHECK(p["kind"].text("") == "no_collider" && std::to_string(p["id"].integer()) == ball, "a free body with no collider: %s", toJson(told).c_str());
        call(loose, "scene_role", ("{\"ids\": [" + ball + "], \"role\": \"collider\"}").c_str());
        CHECK(call(loose, "assembly_check")["clean"].truth(), "the same ball with a collider is clean");
    }
    // A wheel hinged about the wrong axis spins like a weathervane (a tester's rear wheels, vertical hinges, «clean»):
    // the check says wheel_axis at that joint; the same wheel hinged along its own axis is clean.
    {
        Scene car(KE_DATA);
        const std::string body = std::to_string(call(car, "scene_add", R"({"shape": "box", "position": [0, 0.3, 0], "size": [0.8, 0.2, 0.4], "role": "rigid"})")["id"].integer());
        const std::string wheel = std::to_string(call(car, "scene_add", R"({"shape": "cylinder", "position": [0.25, 0.15, 0.25], "size": [0.3, 0.1, 0.3], "rotation": [90, 0, 0], "role": "rigid"})")["id"].integer());
        const auto hinge = [&](const char* axis) {
            return call(car, "assembly_joint", ("{\"a\": " + wheel + ", \"b\": " + body + ", \"type\": \"hinge\", \"anchor\": [0.25, 0.15, 0.25], \"axis\": " + axis + "}").c_str())["id"].integer();
        };
        const auto joint = hinge("[0, 1, 0]");
        const Value told = call(car, "assembly_check");
        bool said = false;
        for (const Value& p : told["problems"].items())
            said = said || (p["kind"].text("") == "wheel_axis" && p["id"].integer() == joint && std::to_string(p["with"].integer()) == wheel);
        CHECK(said, "a wheel hinged about the vertical: %s", toJson(told).c_str());
        // a joint named to scene_delete (Del on a selected joint) goes alone; both its links stay
        const Value deleted = call(car, "scene_delete", ("{\"ids\": [" + std::to_string(joint) + "]}").c_str());
        CHECK(deleted["ok"].truth() && car.graph().joints.empty() && findEntity(car.graph(), uint32_t(std::stoul(wheel))) &&
                  findEntity(car.graph(), uint32_t(std::stoul(body))),
              "scene_delete of a joint takes the joint alone, its links stay: %s", toJson(deleted).c_str());
        hinge("[0, 0, 1]");
        const Value again = call(car, "assembly_check");
        bool still = false; // the wheel touches the box here: an overlap may be said, a wheel_axis may not
        for (const Value& p : again["problems"].items()) still = still || p["kind"].text("") == "wheel_axis";
        CHECK(!still, "the same wheel hinged along its own axis has no wheel_axis: %s", toJson(again).c_str());
        // a round part with another joint is a column, not a wheel: a boom hinged across it is no weathervane
        const std::string post = std::to_string(call(car, "scene_add", R"({"shape": "cylinder", "position": [1, 0.5, 0], "size": [0.1, 0.8, 0.1], "role": "rigid"})")["id"].integer());
        const std::string boom = std::to_string(call(car, "scene_add", R"({"shape": "box", "position": [1.4, 0.9, 0], "size": [0.8, 0.06, 0.06], "role": "rigid"})")["id"].integer());
        call(car, "assembly_joint", ("{\"a\": " + post + ", \"b\": 0, \"type\": \"hinge\", \"anchor\": [1, 0.1, 0], \"axis\": [0, 1, 0]}").c_str());
        call(car, "assembly_joint", ("{\"a\": " + boom + ", \"b\": " + post + ", \"type\": \"hinge\", \"anchor\": [1, 0.9, 0], \"axis\": [0, 0, 1]}").c_str());
        bool column = false;
        const Value crane = call(car, "assembly_check");
        for (const Value& p : crane["problems"].items()) column = column || (p["kind"].text("") == "wheel_axis" && std::to_string(p["with"].integer()) == post);
        CHECK(!column, "a boom hinged across a cylinder column is no wheel_axis: %s", toJson(crane).c_str());
        // a rod hinged at its end - a dog's shin under its knee - is no wheel: its joint stands half its length off its middle
        const std::string shin = std::to_string(call(car, "scene_add", R"({"shape": "cylinder", "position": [-1, 0.2, 0], "size": [0.03, 0.2, 0.03], "role": "rigid"})")["id"].integer());
        call(car, "assembly_joint", ("{\"a\": " + shin + ", \"b\": " + body + ", \"type\": \"hinge\", \"anchor\": [-1, 0.3, 0], \"axis\": [0, 0, 1]}").c_str());
        bool calf = false;
        const Value dog = call(car, "assembly_check");
        for (const Value& p : dog["problems"].items()) calf = calf || (p["kind"].text("") == "wheel_axis" && std::to_string(p["with"].integer()) == shin);
        CHECK(!calf, "a shin hinged at its end is no wheel_axis: %s", toJson(dog).c_str());
    }
    // A wheel's velocity motor on a light hub that a slider holds without turning: the hub turns with what holds it, so
    // the motor gives its torque - a 64 g hub taken alone kept a tester's Husky motors at 1.25 N·m of their 10.
    {
        Scene hub(KE_DATA);
        const auto add = [&](const char* json) { return std::to_string(call(hub, "scene_add", json)["id"].integer()); };
        const std::string base = add(R"({"shape": "box", "position": [0, 0.5, 0], "size": [0.4, 0.2, 0.4], "fixed": true})");
        const std::string plate = add(R"({"shape": "box", "position": [0, 0.5, 0.25], "size": [0.1, 0.1, 0.02], "role": "rigid", "density": 300})");
        const std::string wheel = add(R"({"shape": "cylinder", "position": [0, 0.5, 0.32], "size": [0.36, 0.11, 0.36], "rotation": [90, 0, 0], "role": "rigid"})");
        call(hub, "assembly_joint", ("{\"a\": " + plate + ", \"b\": " + base + ", \"type\": \"slider\", \"anchor\": [0, 0.5, 0.25], \"axis\": [0, 1, 0]}").c_str());
        const int64_t axle = call(hub, "assembly_joint", ("{\"a\": " + wheel + ", \"b\": " + plate + ", \"type\": \"hinge\", \"anchor\": [0, 0.5, 0.3], \"axis\": [0, 0, 1]}").c_str())["id"].integer();
        std::string text = call(hub, "scene_get", ("{\"id\": " + std::to_string(axle) + "}").c_str())["text"].text("");
        text.replace(text.find("  free rx\n"), 10, "  free rx\n  drive rx stiffness 0 damping 3 target 0 velocity 10 force 10\n");
        Value put = Value::map();
        put.set("block", text);
        hub.call("scene_put", put);
        call(hub, "sim_play");
        call(hub, "sim_step", R"({"frames": 3})");
        Real effort = 0;
        const Value state = call(hub, "sim_state"); // kept: the loop reads into it
        for (const Value& j : state["joints"].items())
            if (j["id"].integer() == axle) effort = Real(j["effort"].number(0));
        CHECK(std::fabs(effort) > 9.9_r, "a wheel's motor on a hub a slider holds gives its 10 N·m, not a light hub's share: %f", double(effort));
    }
    // One rename for every kind: scene_set line name on a joint, what scene_get then reads (it once took a block's text).
    {
        Scene named(KE_DATA);
        const std::string post = std::to_string(call(named, "scene_add", R"({"shape": "cylinder", "position": [0, 0.5, 0], "role": "rigid"})")["id"].integer());
        const std::string hinge = std::to_string(call(named, "assembly_joint", ("{\"a\": " + post + ", \"b\": 0, \"type\": \"hinge\", \"anchor\": [0, 0, 0]}").c_str())["id"].integer());
        call(named, "scene_set", ("{\"id\": " + hinge + ", \"line\": \"name\", \"values\": [\"Поворот колонны\"]}").c_str());
        const Value got = call(named, "scene_get", ("{\"id\": " + hinge + "}").c_str());
        CHECK(got["name"].text("") == "Поворот колонны", "scene_set line name renames a joint: %s", toJson(got).c_str());
        // what an operation makes takes its name there: a joint with its motor, a sensor on it, a body's force
        const std::string arm = std::to_string(call(named, "scene_add", R"({"shape": "box", "position": [0, 1, 0], "role": "rigid"})")["id"].integer());
        const Value servo = call(named, "assembly_actuator", ("{\"a\": " + arm + ", \"b\": " + post + ", \"anchor\": [0, 1, 0], \"axis\": [0, 0, 1], \"name\": \"Подъём\"}").c_str());
        const Value encoder = call(named, "assembly_encoder", ("{\"joint\": " + std::to_string(servo["id"].integer()) + ", \"name\": \"Угол подъёма\"}").c_str());
        const Value push = call(named, "scene_add_force", ("{\"shape\": \"directional\", \"mode\": \"constant\", \"body\": " + arm + ", \"name\": \"Тяга\"}").c_str());
        const auto nameOf = [&](const Value& made) { return call(named, "scene_get", ("{\"id\": " + std::to_string(made["id"].integer()) + "}").c_str())["name"].text(""); };
        CHECK(nameOf(servo) == "Подъём" && nameOf(encoder) == "Угол подъёма" && nameOf(push) == "Тяга",
              "a joint, a sensor and a force take their name where they are made: %s %s %s", toJson(servo).c_str(), toJson(encoder).c_str(), toJson(push).c_str());
        Value e = named.call("scene_set", parseJson(("{\"id\": " + hinge + ", \"line\": \"name\", \"values\": [\"a\", \"b\"]}").c_str()));
        CHECK(!e["error"].text("").empty(), "line name takes one value: %s", toJson(e).c_str());
    }
    // A wheel mirrored left to right, then the pair front to back: four hinges whose axes point one way - one command turns
    // them alike (a tester's rear wheels rolled backwards on the command that drove the front).
    {
        Scene four(KE_DATA);
        const std::string body = std::to_string(call(four, "scene_add", R"({"shape": "box", "position": [0, 0.3, 0], "size": [0.8, 0.1, 0.4], "role": "rigid"})")["id"].integer());
        const std::string wheel = std::to_string(call(four, "scene_add", R"({"shape": "cylinder", "position": [0.25, 0.15, 0.25], "size": [0.3, 0.1, 0.3], "rotation": [90, 0, 0], "role": "rigid"})")["id"].integer());
        call(four, "assembly_joint", ("{\"a\": " + wheel + ", \"b\": " + body + ", \"type\": \"hinge\", \"anchor\": [0.25, 0.15, 0.25], \"axis\": [0, 0, 1]}").c_str());
        call(four, "scene_mirror", ("{\"ids\": [" + wheel + "], \"normal\": [0, 0, 1]}").c_str());
        std::string wheels;
        for (const Entity& e : four.graph().entities)
            if (e.shape == ShapeKind::Cylinder) wheels += (wheels.empty() ? "" : ", ") + std::to_string(e.id);
        call(four, "scene_mirror", ("{\"ids\": [" + wheels + "], \"normal\": [1, 0, 0]}").c_str());
        std::string axes;
        bool alike = four.graph().joints.size() == 4;
        for (const JointObject& j : four.graph().joints) {
            Vector3 at, axis;
            jointWorldFrame(four.graph(), j, at, axis);
            axes += format(" (%.2f %.2f %.2f)", double(axis.x), double(axis.y), double(axis.z));
            alike = alike && axis.z > 0.99_r;
        }
        CHECK(alike, "four mirrored wheel hinges point one way (+z):%s", axes.c_str());
    }
    Scene unsaved(KE_DATA); // a scene of no folder yet: an assembly's models keep their whole paths
    const Value arm = call(unsaved, "assembly_add", R"({"name": "Рука UR5e"})");
    CHECK(arm["ok"].truth() && unsaved.graph().joints.size() == 9 && unsaved.graph().controllers.size() == 1 &&
              std::all_of(unsaved.graph().entities.begin(), unsaved.graph().entities.end(), [](const Entity& e) { return e.meshFile.empty() || e.meshFile[0] == '/' || e.meshFile[1] == ':'; }),
          "the UR5e arm goes into a scene never saved, its models by whole paths: %s", arm["error"].text("").c_str());
    // What a weak model asked for in the bench: a crate weighed as it is made, an IMU with no face on top, names in the measure.
    const Value crate = call(scene, "scene_add", R"({"shape": "box", "name": "Ящик", "size": [0.2, 0.2, 0.2], "density": 150})");
    const Entity* box = findEntity(scene.graph(), uint32_t(crate["id"].integer()));
    CHECK(box && box->rigid.enabled && box->rigid.density == 150, "scene_add density makes a rigid body that light: %s", crate["error"].text("").c_str());
    CHECK(!call(scene, "scene_add", R"({"shape": "box", "role": "collider", "density": 150})")["ok"].truth(), "a collider has no density");
    const std::string on = std::to_string(steps[0]["id"].integer());
    CHECK(scene.call("assembly_sensor", parseJson("{\"target\": " + on + ", \"kind\": \"imu\"}"))["ok"].truth(), "an IMU with no face lies on top");
    const Value sonar = scene.call("assembly_sensor", parseJson("{\"target\": " + on + ", \"kind\": \"sonar\"}"));
    CHECK(!sonar["ok"].truth() && sonar["error"].text().find("face") != std::string::npos, "a sonar with no face asks for one: %s", sonar["error"].text("").c_str());
    call(scene, "sim_step", R"({"frames": 1})");
    const Value measured = scene.call("sim_measure", parseJson("{\"objects\": [" + std::to_string(crate["id"].integer()) + "]}"));
    CHECK(measured["names"][std::to_string(crate["id"].integer())].text() == "Ящик", "sim_measure names the bodies it measures");
}

// sim_preview: a box in the air, made a body on a copy, falls in the first second onto the floor (its centre at half its
// height, 21 places from time 0 every 1/20 s); the scene stays as authored - not a body, not built; asked without ids, the
// paths of the bodies that move - none, the box being no body; a time of none, a call that reads, an id not there: refused.
void testSceneApiPreview() {
    Scene scene(KE_DATA);
    const Value box = call(scene, "scene_add", R"({"shape": "box", "position": [0, 1, 0]})");
    const std::string id = std::to_string(box["id"].integer());
    const std::string ask = "{\"ops\": [{\"op\": \"scene_role\", \"args\": {\"ids\": [" + id + "], \"role\": \"rigid\", \"on\": true}}], \"ids\": [" + id + "]}";
    const Value seen = call(scene, "sim_preview", ask.c_str());
    const Value& path = seen["paths"][id];
    const auto y = [&](size_t k) { return path.items()[k].items()[1].number(); };
    CHECK(seen["ok"].truth() && path.size() == 21 && std::fabs(y(0) - 1.0) < 1e-6 && std::fabs(y(20) - 0.1) < 0.01 && y(5) < 0.99,
          "a box in the air made a body on a copy: it falls onto the floor in the first second (%zu places)", path.size());
    const Entity* still = findEntity(scene.graph(), uint32_t(box["id"].integer()));
    CHECK(still && !still->rigid.enabled && !scene.simulation() && scene.mode() == PlayMode::Edit, "the scene stays as authored: no body, no world built");
    CHECK(call(scene, "sim_preview")["paths"].size() == 0, "without ids: the bodies that move - none here");
    CHECK(!call(scene, "sim_preview", R"({"time": 0})")["ok"].truth() && !call(scene, "sim_preview", R"({"ops": [{"op": "scene_get", "args": {}}]})")["ok"].truth() &&
              !call(scene, "sim_preview", R"({"ids": [999]})")["ok"].truth(),
          "no time, a call that only reads, an object not there: refused");
}

// The C facade (api/kinetica.h) is the host itself behind four functions: the same calls give the same JSON, byte for byte,
// and every mistake - text that is not JSON, an unknown operation, no scene - is an answer, never a throw or an exit.
void testSceneApiCFacade() {
    Scene direct("");
    ke_scene* c = ke_open("");
    CHECK(c != nullptr, "ke_open(\"\") gives a scene");
    const auto both = [&](const char* op, const char* args) {
        char* raw = ke_call(c, op, args);
        const std::string viaC = raw;
        ke_free(raw);
        return std::make_pair(viaC, toJson(call(direct, op, args)));
    };
    for (const auto& [op, args] : std::vector<std::pair<const char*, const char*>>{
             {"scene_add", R"({"shape":"box","role":"rigid","position":[0,1,0]})"},
             {"scene_add", R"({"shape":"sphere","role":"rigid","position":[0.5,2,0]})"},
             {"sim_step", R"({"frames":60,"state":false})"},
             {"sim_measure", R"({"objects":[1,2]})"},
             {"scene_list", "{}"},
             {"no_such_op", "{}"},
             {"scene_add", R"({"shape":"bx"})"}}) {
        const auto [viaC, viaCpp] = both(op, args);
        const bool timed = std::string(op) == "sim_step"; // its step_ms is the machine's clock, not a result
        CHECK(timed ? viaC.find("\"ok\":true") != std::string::npos : viaC == viaCpp, "%s: C %s, C++ %s", op, viaC.c_str(), viaCpp.c_str());
    }
    CHECK(std::string(ke_error(c)).find("bx") != std::string::npos, "ke_error: %s", ke_error(c)); // the last call's refusal, in its words
    char* broken = ke_call(c, "scene_add", "{shape:");
    CHECK(std::string(broken).find("\"ok\":false") != std::string::npos && std::string(ke_error(c)).find("JSON") != std::string::npos, "not JSON: %s", broken);
    ke_free(broken);
    char* none = ke_call(nullptr, "scene_list", nullptr);
    CHECK(std::string(none).find("\"ok\":false") != std::string::npos, "no scene: %s", none);
    ke_free(none);
    ke_close(c);
    CHECK(ke_open("/no/such/folder") == nullptr && *ke_error(nullptr) != 0, "a missing folder: null and «%s»", ke_error(nullptr));
}

// A car of joints driven by its controller's `throttle` and `steer` in the core alone (sim/RobotCar.cpp) - no plugin, no
// window: it goes ahead, turns to the side the stick says, stops when let go; without its IMU it does not go - the turn
// is held by what its gyroscope reads, never by the truth.
void testSceneApiCarDrive() {
    const auto drive = [](bool withImu, double& ahead, double& side, double& turned, double& stopped) {
        Scene scene(KE_DATA);
        const Value car = call(scene, "assembly_add", R"({"name": "Спорткар"})");
        const std::string chassis = std::to_string(car["ids"]["3"].integer()), pult = std::to_string(car["ids"]["34"].integer());
        if (!withImu) call(scene, "scene_delete", ("{\"ids\": [" + std::to_string(car["ids"]["4"].integer()) + "]}").c_str());
        const auto at = [&](const char* channel) {
            const Value m = call(scene, "sim_measure", ("{\"objects\": [" + chassis + "]}").c_str());
            for (const Value& c : m["channels"].items())
                if (c["id"].text() == chassis + "/" + channel) return c["value"].number();
            return 0.0;
        };
        const auto input = [&](const char* values) { call(scene, "controller_input", ("{\"id\": " + pult + ", \"values\": " + values + "}").c_str()); };
        call(scene, "sim_step", R"({"frames": 90})"); // the IMU's still start
        input(R"({"throttle": 1})");
        call(scene, "sim_step", R"({"frames": 180})");
        ahead = at("centre x"), side = at("centre z");
        input(R"({"throttle": 1, "steer": -1})");
        call(scene, "sim_step", R"({"frames": 180})");
        turned = at("centre z") - side;
        input(R"({"throttle": 0, "steer": 0})");
        call(scene, "sim_step", R"({"frames": 120})");
        stopped = at("speed");
    };
    double ahead = 0, side = 0, turned = 0, stopped = 1;
    drive(true, ahead, side, turned, stopped);
    CHECK(ahead > 3 && std::fabs(side) < 0.3 && turned < -1.5 && stopped < 0.2,
          "the sport car on its throttle: %.2f m ahead in 3 s, %.2f m aside; the stick to the left: %.2f m to the left (-z); let go: %.2f m/s",
          ahead, side, turned, stopped);
    drive(false, ahead, side, turned, stopped);
    CHECK(std::fabs(ahead) < 0.2, "without its IMU the car does not go (%.2f m): the turn is held by its gyroscope, not the truth", ahead);
}

void testSceneApiDroneFly() {
    // The X500 on its sticks: up, forward, let go - it brakes and stays; without its GNSS it does not take off.
    const auto fly = [](bool withGnss, double& high, double& ahead, double& stopped, double& drift) {
        Scene scene(KE_DATA);
        call(scene, "scene_open", (std::string("{\"file\": \"") + KE_EXAMPLES + "/scenes/X500 — полёт с пульта.kscene\"}").c_str());
        if (!withGnss) call(scene, "scene_delete", R"({"ids": [32]})");
        const auto at = [&](const char* channel) {
            const Value m = call(scene, "sim_measure", R"({"objects": [3]})");
            for (const Value& c : m["channels"].items())
                if (c["id"].text() == std::string("3/") + channel) return c["value"].number();
            return 0.0;
        };
        const auto input = [&](const char* values) { call(scene, "controller_input", (std::string("{\"id\": 40, \"values\": ") + values + "}").c_str()); };
        call(scene, "sim_step", R"({"frames": 150, "state": false})"); // the IMU's still start, the first fix
        input(R"({"throttle": 1})");
        call(scene, "sim_step", R"({"frames": 120, "state": false})");
        input(R"({"throttle": 0})");
        call(scene, "sim_step", R"({"frames": 120, "state": false})");
        high = at("centre y");
        input(R"({"pitch": 1})");
        call(scene, "sim_step", R"({"frames": 120, "state": false})");
        input(R"({"pitch": 0})");
        call(scene, "sim_step", R"({"frames": 180, "state": false})");
        ahead = at("centre x"), stopped = at("speed");
        const double z = at("centre z"), y = at("centre y");
        call(scene, "sim_step", R"({"frames": 120, "state": false})");
        drift = std::sqrt(std::pow(at("centre x") - ahead, 2) + std::pow(at("centre z") - z, 2) + std::pow(at("centre y") - y, 2));
    };
    double high = 0, ahead = 0, stopped = 1, drift = 1;
    fly(true, high, ahead, stopped, drift);
    CHECK(high > 2.5 && high < 3.5 && ahead > 5 && stopped < 0.5 && drift < 0.3,
          "the X500 on its sticks: %.2f m up after 2 s of climb, %.2f m ahead after 2 s forward and 3 s let go, then %.2f m/s; "
          "it held its place 2 s more within %.2f m", high, ahead, stopped, drift);
    fly(false, high, ahead, stopped, drift);
    CHECK(high < 0.3, "without its GNSS the drone does not take off (%.2f m): it flies by its sensors, never the truth", high);

    // Its navigation is a Kalman filter of IMU, GNSS and barometer: with a plain receiver (1.5 m, fixes that wander) it still
    // holds still - it does not jump to each fix - and its height by the barometer. Taking each fix as the place, as before
    // the filter, it moved 0.84 m/s and its height wandered 0.86 m.
    Scene scene(KE_DATA);
    call(scene, "scene_open", (std::string("{\"file\": \"") + KE_EXAMPLES + "/scenes/X500 — полёт с пульта.kscene\"}").c_str());
    call(scene, "scene_set", R"({"id": 32, "line": "spec", "key": "h_acc_m", "values": [1.5]})");
    call(scene, "scene_set", R"({"id": 32, "line": "spec", "key": "v_acc_m", "values": [3.0]})");
    call(scene, "scene_set", R"({"id": 32, "line": "spec", "key": "vel_acc_m_s", "values": [0.1]})");
    call(scene, "sim_step", R"({"frames": 150, "state": false})");
    call(scene, "controller_input", R"({"id": 40, "values": {"throttle": 1}})");
    call(scene, "sim_step", R"({"frames": 120, "state": false})");
    call(scene, "controller_input", R"({"id": 40, "values": {"throttle": 0}})");
    call(scene, "sim_step", R"({"frames": 240, "state": false})");
    double square = 0, heights[100];
    for (double& h : heights) {
        call(scene, "sim_step", R"({"frames": 6, "state": false})");
        const Value m = call(scene, "sim_measure", R"({"objects": [3]})"); // kept: the loop reads into it
        for (const Value& c : m["channels"].items()) {
            if (c["id"].text() == "3/speed") square += c["value"].number() * c["value"].number();
            if (c["id"].text() == "3/centre y") h = c["value"].number();
        }
    }
    double mean = 0, spread = 0;
    for (double h : heights) mean += h / 100;
    for (double h : heights) spread += (h - mean) * (h - mean) / 100;
    const double still = std::sqrt(square / 100), level = std::sqrt(spread);
    CHECK(still < 0.4 && level < 0.15, "with a plain GNSS (1.5 m) the X500 holds still by its Kalman filter: %.2f m/s RMS over 10 s (each fix as "
          "the place: 0.84), its height within %.2f m RMS by its barometer (0.86)", still, level);
}


// A model file gone from the disk (a cache cleaned, a folder moved) once made the entity's mesh empty - bounds of
// infinities, a centre of NaN - and the window framed its camera to NaN and drew nothing. Now a box of the entity's
// size stands in for it: the scene opens, its bounds are numbers, the world steps, and assembly_check names the file.
void testSceneApiMeshMissing() {
    namespace fs = std::filesystem;
    const fs::path file = fs::temp_directory_path() / "ke-mesh-missing.kscene";
    std::ofstream(file) << "world gravity 0 -9.81 0 size 4 3 4\n"
                           "entity \"Призрак\"\n"
                           "  object id 1 visible 1 locked 0\n"
                           "  shape mesh file \"ke-no-such-dir/gone.obj\" size 0.4 0.4 0.4 position 0 0.5 0 rotation 0 0 0 color 0.5 0.5 0.5\n"
                           "  rigid density 500 friction 0.6 restitution 0 fixed 0 velocity 0 0 0 angular_velocity 0 0 0\n"
                           "  collider kind auto fit 1 size 0.2 0.2 0.2 offset 0 0 0 rotation 0 0 0\n"
                           "end\n";
    Scene s(KE_DATA);
    const Value opened = call(s, "scene_open", ("{\"file\": " + toJson(Value(file.generic_u8string())) + "}").c_str());
    fs::remove(file);
    CHECK(opened["ok"].truth() && s.graph().entities.size() == 1, "a scene whose model is gone still opens: %s", toJson(opened).c_str());
    if (s.graph().entities.size() != 1) return;
    const AABB b = entityLocalMesh(s.graph().entities[0], s.graph().baseDirectory).bounds();
    CHECK(b.valid() && isFinite(b.lo) && isFinite(b.hi) && std::fabs(b.extent().x - 0.4_r) < 1e-4_r,
          "a box of its size stands in: bounds %g..%g", double(b.lo.x), double(b.hi.x));
    const Value told = call(s, "assembly_check");
    bool said = false;
    for (const Value& p : told["problems"].items()) said = said || (p["kind"].text("") == "mesh_missing" && p["id"].integer() == 1);
    CHECK(said, "assembly_check names the missing model: %s", toJson(told).c_str());
    call(s, "sim_step", R"({"frames": 30})");
    const Value m = call(s, "sim_measure", R"({"objects": [1]})");
    double y = NAN;
    for (const Value& c : m["channels"].items())
        if (c["id"].text("") == "1/centre y") y = c["value"].number();
    CHECK(std::isfinite(y) && y > 0.15 && y < 0.5, "the stand-in falls and lands on the floor as a body: height %g m", y);
}


// A wheel's radius out of 0.002..5 m once aborted the whole core in Box3D (1e-30 m: a hull of no size; 1e5 m: an inertia
// past float) - tools/op_algebra.py --poison huge found it. Now it is refused in words; at both ends of the range the wheel
// is made and the world steps.
void testSceneApiWheelRadiusBounds() {
    for (const double radius : {1e-30, 0.001, 5.01, 1e5}) {
        Scene s(KE_DATA);
        const std::string body = std::to_string(call(s, "scene_add", R"({"shape": "box", "position": [0, 0.5, 0], "size": [0.6, 0.2, 0.4], "role": "rigid"})")["id"].integer());
        const Value a = call(s, "assembly_wheel", ("{\"target\": " + body + ", \"side\": \"front_left\", \"radius\": " + format("%g", radius) + "}").c_str());
        CHECK(!a["ok"].truth() && a["error"].text("").find("0.002 to 5 m") != std::string::npos, "a wheel of %g m is refused in words: %s", radius, toJson(a).c_str());
    }
    for (const double radius : {0.002, 5.0}) {
        Scene s(KE_DATA);
        const std::string body = std::to_string(call(s, "scene_add", R"({"shape": "box", "position": [0, 6, 0], "size": [12, 1, 8], "role": "rigid"})")["id"].integer());
        const Value a = call(s, "assembly_wheel", ("{\"target\": " + body + ", \"side\": \"front_left\", \"radius\": " + format("%g", radius) + "}").c_str());
        const Value stepped = call(s, "sim_step", R"({"frames": 30})");
        CHECK(a["ok"].truth() && a["wheel"].integer() > 0 && stepped["ok"].truth(), "a wheel of %g m is made and the world steps: %s", radius, toJson(a).c_str());
    }
}

// Numbers the core holds but no world means - a body 3e38 m away, a shape of 1e9 m, a drive of stiffness 3e38, a gravity
// of 1e20 - once aborted the core inside Box3D's step (tools/op_algebra.py --poison huge). The world keeps WorldLimits:
// what is beyond is left out with a note, the rest plays.
void testSceneApiWorldLimits() {
    Scene s(KE_DATA);
    const auto add = [&](const char* json) { return call(s, "scene_add", json)["id"].integer(); };
    add(R"({"shape": "box", "position": [3e38, 1, 0], "size": [0.2, 0.2, 0.2], "role": "rigid"})");
    add(R"({"shape": "box", "position": [0, 1, 2], "size": [1e9, 0.2, 0.2], "role": "rigid"})");
    const int64_t arm = add(R"({"shape": "box", "position": [1, 0.5, 0], "size": [0.4, 0.06, 0.06], "role": "rigid"})");
    const int64_t joint = call(s, "assembly_joint", ("{\"a\": " + std::to_string(arm) + ", \"b\": 0, \"type\": \"hinge\", \"anchor\": [0.8, 0.5, 0], \"axis\": [0, 0, 1]}").c_str())["id"].integer();
    call(s, "assembly_drive", ("{\"joint\": " + std::to_string(joint) + ", \"stiffness\": 3e38, \"target\": 0.5}").c_str());
    const int64_t box = add(R"({"shape": "box", "position": [-1, 1, 0], "size": [0.2, 0.2, 0.2], "role": "rigid"})");
    const Value stepped = call(s, "sim_step", R"({"frames": 60})");
    const Value state = call(s, "sim_state");
    std::string notes;
    for (const Value& n : state["notes"].items()) notes += n.text("") + "\n";
    const auto said = [&](const char* words) { return notes.find(words) != std::string::npos; };
    double y = NAN;
    for (const Value& b : state["shapes"].items())
        if (b["id"].integer() == box) y = b["position"].items()[1].number();
    CHECK(stepped["ok"].truth() && said("место или скорость вне мира") && said("форма больше мира") && said("привод вне мира"),
          "a body far away, a shape too big and a drive too stiff are left out with notes, the world steps:\n%s", notes.c_str());
    CHECK(std::isfinite(y) && y < 0.2, "the rest plays: the plain box fell to the floor (%g m)", y);
    Scene heavy(KE_DATA);
    call(heavy, "scene_add", R"({"shape": "box", "position": [0, 1, 0], "size": [0.2, 0.2, 0.2], "role": "rigid"})");
    call(heavy, "world_set", R"({"line": "world", "key": "gravity", "values": [0, -1e20, 0]})");
    const Value fell = call(heavy, "sim_step", R"({"frames": 60})");
    std::string why;
    for (const Value& n : fell["notes"].items()) why += n.text("");
    CHECK(fell["ok"].truth() && why.find("гравитация 1e+20 м/с²") != std::string::npos, "a gravity of 1e20 m/s² is left out with a note: %s", why.c_str());
}

// scene_pack: a model named by a path outside the scene's folder (an importer's cache, a scratch folder) lives only as long
// as that place - a cleaned cache once took a robot's meshes. Packed, it is copied with its materials into models/ beside
// the scene and named from there, one undo step (undone, the path is back; the copies stay); the outside folder gone, the
// scene saved and opened again is whole. A scene of no folder is refused in words.
void testSceneApiScenePack() {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / "ke-pack", away = root / "cache", home = root / "project";
    fs::remove_all(root);
    fs::create_directories(away), fs::create_directories(home);
    std::ofstream(away / "part.mtl") << "newmtl c0\nKd 0.2 0.4 0.6\n";
    std::ofstream(away / "part.obj") << "mtllib part.mtl\nusemtl c0\nv 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\nf 1 2 4\nf 1 3 4\nf 2 3 4\n";
    const fs::path source = home / "robot.kscene";
    std::ofstream(source) << "world gravity 0 -9.81 0 size 4 3 4\nentity \"Деталь\"\n  object id 1 visible 1 locked 0\n"
                             "  shape mesh file \"" + (away / "part.obj").generic_u8string() + "\" size 0.3 0.3 0.3 position 0 0.5 0 rotation 0 0 0 color 0.5 0.5 0.5\nend\n";
    Scene fresh(KE_DATA);
    const Value none = call(fresh, "scene_pack");
    CHECK(!none["ok"].truth() && none["error"].text("").find("save it first") != std::string::npos, "a scene of no folder is refused: %s", toJson(none).c_str());
    Scene s(KE_DATA);
    call(s, "scene_open", ("{\"file\": " + toJson(Value(source.generic_u8string())) + "}").c_str());
    const std::string before = s.graph().save();
    const Value packed = call(s, "scene_pack");
    const std::string after = s.graph().save();
    CHECK(packed["ok"].truth() && packed["copied"].items().size() == 1 && after.find("file \"models/part.obj\"") != std::string::npos &&
              fs::is_regular_file(home / "models" / "part.obj") && fs::is_regular_file(home / "models" / "part.mtl"),
          "the model and its materials are copied into models/ and named from there: %s", toJson(packed).c_str());
    const Value again = call(s, "scene_pack");
    CHECK(again["ok"].truth() && again["copied"].items().empty() && !fs::exists(home / "models" / "part-2.obj"), "packed again: nothing to copy, no copy twice");
    call(s, "edit_undo");
    CHECK(s.graph().save() == before, "undone, the scene names the outside file again");
    call(s, "edit_redo");
    call(s, "scene_save", ("{\"file\": " + toJson(Value(source.generic_u8string())) + "}").c_str());
    fs::remove_all(away); // the cache cleaned
    Scene back(KE_DATA);
    call(back, "scene_open", ("{\"file\": " + toJson(Value(source.generic_u8string())) + "}").c_str());
    bool missing = false;
    for (const Value& p : call(back, "assembly_check")["problems"].items()) missing = missing || p["kind"].text("") == "mesh_missing";
    const AABB b = back.graph().entities.empty() ? AABB() : entityLocalMesh(back.graph().entities[0], back.graph().baseDirectory).bounds();
    CHECK(!missing && b.valid() && std::fabs(b.extent().x - 0.3_r) < 1e-4_r, "its cache gone, the packed scene opens whole: %g m", double(b.extent().x));
    fs::remove_all(root);
}
