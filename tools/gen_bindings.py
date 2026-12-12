"""Level 2 of the bindings' contract (docs/contracts/bindings.md): a class per operation of the core, written from the
core's own ops_list (kinetica-core) for Rust, C# and Java alike - the same class names, the required arguments in its
constructor, the optional ones by setters, each argument typed from its schema; its help is its comment. The files it
writes are not edited by hand: a changed operation is written again by this tool, and --check (test_bindings) fails until
it is.

    python3 tools/gen_bindings.py            (after cmake --build build --target kinetica-core)
    python3 tools/gen_bindings.py --check
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "clients", "python"))
from kinetica.core import find_core  # noqa: E402

OUT = {"rust": "clients/rust/src/ops.rs", "csharp": "clients/csharp/Ops.g.cs", "java": "clients/java/kinetica/Ops.java"}
HEAD = "Written by tools/gen_bindings.py from the core's ops_list - do not edit; run it again when an operation changes."


def core_ops():
    """The core's operations as its ops_list answers them, sorted by name."""
    done = subprocess.run([find_core()], input='{"id":1,"op":"ops_list","args":{}}\n', capture_output=True, text=True, timeout=60)
    return sorted(json.loads(done.stdout.splitlines()[0])["result"]["ops"], key=lambda o: o["name"])


def kind(p):
    """An argument's type: str, int, real, bool, reals, ints, or json - what has no plain type in every language."""
    t = p.get("type")
    if "anyOf" in p or t == "object":
        return "json"
    if t == "array":
        return {"number": "reals", "integer": "ints"}.get(p.get("items", {}).get("type"), "json")
    return {"string": "str", "integer": "int", "number": "real", "boolean": "bool"}.get(t, "json")


def pascal(name):
    return "".join(w[:1].upper() + w[1:] for w in name.split("_"))


def camel(name):
    p = pascal(name)
    return p[:1].lower() + p[1:]


def fields(op):
    s = op["schema"]
    required = s.get("required", [])
    props = s.get("properties", {})
    return [(n, kind(props[n]), props[n]) for n in required] + [(n, kind(p), p) for n, p in props.items() if n not in required], len(required)


def note(p):
    """What a JSON argument holds, or an enum's words: the schema's own description."""
    if "enum" in p:
        return "one of: " + ", ".join(map(str, p["enum"]))
    return p.get("description", "")


# --- Rust -------------------------------------------------------------------------------------------------------------
RUST_KEYWORDS = set("as break const continue crate else enum extern false fn for if impl in let loop match mod move mut pub ref return "
                    "self static struct super trait true type unsafe use where while async await dyn abstract become box do final macro "
                    "override priv typeof unsized virtual yield try".split())
RUST_TYPE = {"str": "String", "int": "i64", "real": "f64", "bool": "bool", "reals": "Vec<f64>", "ints": "Vec<i64>", "json": "String"}
RUST_IN = {"str": "impl Into<String>", "int": "i64", "real": "f64", "bool": "bool", "reals": "impl Into<Vec<f64>>", "ints": "impl Into<Vec<i64>>",
           "json": "impl Into<String>"}
RUST_INTO = {"str": ".into()", "reals": ".into()", "ints": ".into()", "json": ".into()"}


def rust_id(n):
    return "r#" + n if n in RUST_KEYWORDS else n


def rust(ops):
    out = [f"// {HEAD}", "//! Level 2 of the bindings (docs/contracts/bindings.md): a struct per operation of the core; `Scene::run` sends it.",
           "#![allow(clippy::all)]", "use crate::json;", "", "/// An operation with its arguments: what `Scene::run` sends.",
           "pub trait Operation {", "    /// Its name in ops_list.", "    const NAME: &'static str;",
           "    /// Its arguments as the JSON object `ke_call` takes.", "    fn args_json(&self) -> String;", "}", ""]
    for op in ops:
        fs, nreq = fields(op)
        name = pascal(op["name"])
        out += [f"/// `{op['name']}`: " + line if i == 0 else "/// " + line for i, line in enumerate(op["help"].splitlines() or [""])]
        out.append("#[derive(Clone, Debug, Default)]" if nreq == 0 else "#[derive(Clone, Debug)]")
        out.append(f"pub struct {name} {{")
        for i, (n, k, p) in enumerate(fs):
            if note(p):
                out.append(f"    /// {note(p)}")
            out.append(f"    pub {rust_id(n)}: " + (RUST_TYPE[k] if i < nreq else f"Option<{RUST_TYPE[k]}>") + ",")
        out += ["}", "", f"impl {name} {{"]
        params = ", ".join(f"{rust_id(n)}: {RUST_IN[k]}" for n, k, _ in fs[:nreq])
        inits = [f"{rust_id(n)}: {rust_id(n)}{RUST_INTO.get(k, '')}" for n, k, _ in fs[:nreq]] + [f"{rust_id(n)}: None" for n, _, _ in fs[nreq:]]
        out.append(f"    pub fn new({params}) -> Self {{")
        out.append(f"        {name} {{ {', '.join(inits)} }}")
        out.append("    }")
        for n, k, _ in fs[nreq:]:
            out.append(f"    pub fn {rust_id(n)}(mut self, v: {RUST_IN[k]}) -> Self {{")
            out.append(f"        self.{rust_id(n)} = Some(v{RUST_INTO.get(k, '')});")
            out.append("        self")
            out.append("    }")
        out += ["}", "", f"impl Operation for {name} {{", f"    const NAME: &'static str = \"{op['name']}\";", "    fn args_json(&self) -> String {",
                "        let mut o = json::Object::default();" if fs else "        json::Object::default().end()"]
        for i, (n, k, _) in enumerate(fs):
            field = f"self.{rust_id(n)}"
            put = f'o.{k}("{n}", ' + ("&" if k in ("str", "reals", "ints", "json") else "")
            out.append(f"        {put}{field});" if i < nreq else f"        if let Some(v) = &{field} {{ {put.replace('&', '')}{'v' if k in ('str', 'reals', 'ints', 'json') else '*v'}); }}")
        out += (["        o.end()"] if fs else []) + ["    }", "}", ""]
    return "\n".join(out)


# --- C# ---------------------------------------------------------------------------------------------------------------
CS_KEYWORDS = set("abstract as base bool break byte case catch char checked class const continue decimal default delegate do double else "
                  "enum event explicit extern false finally fixed float for foreach goto if implicit in int interface internal is lock "
                  "long namespace new null object operator out override params private protected public readonly ref return sbyte "
                  "sealed short sizeof stackalloc static string struct switch this throw true try typeof uint ulong unchecked unsafe "
                  "ushort using virtual void volatile while".split())
CS_TYPE = {"str": "string", "int": "long", "real": "double", "bool": "bool", "reals": "double[]", "ints": "long[]", "json": "string"}


def cs_param(n):
    c = camel(n)
    return "@" + c if c in CS_KEYWORDS else c


def xml(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def csharp(ops):
    out = [f"// {HEAD}", "// Level 2 of the bindings (docs/contracts/bindings.md): a class per operation of the core; Scene.Run sends it.",
           "#nullable enable", "namespace Kinetica;", "", "/// <summary>An operation with its arguments: what Scene.Run sends.</summary>",
           "public abstract class Operation", "{", "    /// <summary>Its name in ops_list.</summary>", "    public abstract string OpName { get; }",
           "    /// <summary>Its arguments as the JSON object ke_call takes.</summary>", "    public abstract string ArgsJson();", "}", "",
           "/// <summary>The core's operations, one class each.</summary>", "public static class Ops", "{"]
    for op in ops:
        fs, nreq = fields(op)
        name = pascal(op["name"])
        out.append("    /// <summary><c>" + op["name"] + "</c>: " + xml(" ".join(op["help"].split())) + "</summary>")
        out.append(f"    public sealed class {name} : Operation")
        out.append("    {")
        for i, (n, k, p) in enumerate(fs):
            if note(p):
                out.append(f"        /// <summary>{xml(note(p))}</summary>")
            prop = pascal(n) + ("_" if pascal(n) in (name, "OpName", "ArgsJson") else "")
            out.append(f"        public {CS_TYPE[k]}{'' if i < nreq else '?'} {prop} {{ get; set; }}")
        params = ", ".join(f"{CS_TYPE[k]} {cs_param(n)}" for n, k, _ in fs[:nreq])
        sets = " ".join(f"{pascal(n) + ('_' if pascal(n) in (name, 'OpName', 'ArgsJson') else '')} = {cs_param(n)};" for n, _, _ in fs[:nreq])
        out.append(f"        public {name}({params}) {{ {sets} }}".replace("{  }", "{ }"))
        out.append(f'        public override string OpName => "{op["name"]}";')
        out.append("        public override string ArgsJson()")
        out.append("        {")
        out.append("            var o = new Json();")
        for n, k, _ in fs:
            prop = pascal(n) + ("_" if pascal(n) in (name, "OpName", "ArgsJson") else "")
            out.append(f'            o.{"PutJson" if k == "json" else "Put"}("{n}", {prop});')
        out += ["            return o.End();", "        }", "    }", ""]
    out[-1:] = ["}", ""]
    return "\n".join(out)


# --- Java -------------------------------------------------------------------------------------------------------------
JAVA_KEYWORDS = set("abstract assert boolean break byte case catch char class const continue default do double else enum extends final "
                    "finally float for goto if implements import instanceof int interface long native new package private protected "
                    "public return short static strictfp super switch synchronized this throw throws transient try void volatile while "
                    "true false null var record yield".split())
JAVA_TYPE = {"str": "String", "int": "long", "real": "double", "bool": "boolean", "reals": "double[]", "ints": "long[]", "json": "String"}
JAVA_BOX = {"int": "Long", "real": "Double", "bool": "Boolean"}
JAVA_IN = {**JAVA_TYPE, "reals": "double...", "ints": "long..."}


def java_id(n):
    c = camel(n)
    return c + "_" if c in JAVA_KEYWORDS or c in ("opName", "argsJson") else c


def javadoc(s):
    return " ".join(s.split()).replace("*/", "*&#47;")


def java(ops):
    out = [f"// {HEAD}", "// Level 2 of the bindings (docs/contracts/bindings.md): a class per operation of the core; Scene.run sends it.",
           "package kinetica;", "", "/** The core's operations, one class each; Scene.run sends them. */", "public final class Ops {",
           "    private Ops() {}", "", "    /** An operation with its arguments. */", "    public interface Operation {",
           "        /** Its name in ops_list. */", "        String opName();", "        /** Its arguments as the JSON object ke_call takes. */",
           "        String argsJson();", "    }", ""]
    for op in ops:
        fs, nreq = fields(op)
        name = pascal(op["name"])
        out.append(f"    /** <code>{op['name']}</code>: {javadoc(op['help'])} */")
        out.append(f"    public static final class {name} implements Operation {{")
        for i, (n, k, p) in enumerate(fs):
            if note(p):
                out.append(f"        /** {javadoc(note(p))} */")
            out.append(f"        public {JAVA_TYPE[k] if i < nreq else JAVA_BOX.get(k, JAVA_TYPE[k])} {java_id(n)};")
        params = ", ".join(f"{JAVA_TYPE[k]} {java_id(n)}" for n, k, _ in fs[:nreq])
        sets = " ".join(f"this.{java_id(n)} = {java_id(n)};" for n, _, _ in fs[:nreq])
        out.append(f"        public {name}({params}) {{ {sets} }}".replace("{  }", "{}"))
        for n, k, _ in fs[nreq:]:
            out.append(f"        public {name} {java_id(n)}({JAVA_IN[k]} v) {{ this.{java_id(n)} = v; return this; }}")
        out.append(f'        @Override public String opName() {{ return "{op["name"]}"; }}')
        out.append("        @Override public String argsJson() {")
        out.append("            Json o = new Json();")
        for n, k, _ in fs:
            out.append(f'            o.put("{n}", {java_id(n)}{", true" if k == "json" else ""});')
        out += ["            return o.end();", "        }", "    }", ""]
    out[-1:] = ["}", ""]
    return "\n".join(out)


def main(argv):
    ops = core_ops()
    stale = []
    for lang, write in (("rust", rust), ("csharp", csharp), ("java", java)):
        path = os.path.join(ROOT, OUT[lang])
        text = write(ops)
        old = open(path, encoding="utf-8").read() if os.path.isfile(path) else None
        if old != text:
            stale.append(OUT[lang])
            if "--check" not in argv:
                with open(path, "w", encoding="utf-8", newline="\n") as f:
                    f.write(text)
    if "--check" in argv:
        print("stale: " + ", ".join(stale) if stale else f"current: {len(ops)} operations in each language")
        return len(stale)
    print(f"{len(ops)} operations written to " + ", ".join(OUT.values()))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
