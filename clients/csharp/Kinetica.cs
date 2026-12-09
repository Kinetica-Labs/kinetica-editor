// Kinetica's core from C#: a Scene and Call - an operation of ops_list by name, its arguments and its answer as JSON
// text, as the wire and kinetica.h carry them (the C facade, src/api/kinetica.h; parse the answer with System.Text.Json).
// The runtime finds the shared library kinetica_c by its usual search (beside the program, LD_LIBRARY_PATH, PATH).
using System;
using System.Runtime.InteropServices;

namespace Kinetica;

/// <summary>One scene of the core; one thread at a time, one per process is the supported use.</summary>
public sealed class Scene : IDisposable
{
    const string Lib = "kinetica_c";
    [DllImport(Lib)] static extern IntPtr ke_open(byte[] dataDir);
    [DllImport(Lib)] static extern IntPtr ke_call(IntPtr scene, byte[] op, byte[] argsJson);
    [DllImport(Lib)] static extern IntPtr ke_error(IntPtr scene);
    [DllImport(Lib)] static extern void ke_free(IntPtr answer);
    [DllImport(Lib)] static extern void ke_close(IntPtr scene);

    IntPtr raw;

    static byte[] Utf8(string s) => System.Text.Encoding.UTF8.GetBytes(s + "\0");

    /// <summary>A scene with the sensor tables of dataDir/sensors ("" - none); throws with the reason when it cannot open.</summary>
    public Scene(string dataDir)
    {
        raw = ke_open(Utf8(dataDir));
        if (raw == IntPtr.Zero) throw new InvalidOperationException(Marshal.PtrToStringUTF8(ke_error(IntPtr.Zero)));
    }

    /// <summary>An operation with its arguments as a JSON object ("" - none): its answer, {"ok": true, ...} or
    /// {"ok": false, "error": ...} - a mistake never throws and leaves the scene as it was.</summary>
    public string Call(string op, string argsJson = "")
    {
        ObjectDisposedException.ThrowIf(raw == IntPtr.Zero, this);
        IntPtr answer = ke_call(raw, Utf8(op), Utf8(argsJson));
        try { return Marshal.PtrToStringUTF8(answer)!; }
        finally { ke_free(answer); }
    }

    /// <summary>An operation of level 2 (Ops.g.cs): scene.Run(new Ops.SceneAdd("box") { Position = [0, 1, 0] }).</summary>
    public string Run(Operation op) => Call(op.OpName, op.ArgsJson());

    public void Dispose()
    {
        if (raw != IntPtr.Zero) ke_close(raw);
        raw = IntPtr.Zero;
    }
}
