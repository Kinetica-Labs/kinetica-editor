// The JSON object an operation's arguments make (Ops.g.cs): keys in the order they are put, a null value left out.
using System.Globalization;
using System.Linq;
using System.Text;

namespace Kinetica;

public sealed class Json
{
    readonly StringBuilder text = new();

    static string Quoted(string s)
    {
        var o = new StringBuilder("\"");
        foreach (char c in s)
            o.Append(c switch { '"' => "\\\"", '\\' => "\\\\", < ' ' => $"\\u{(int)c:x4}", _ => c.ToString() });
        return o.Append('"').ToString();
    }

    static string Real(double v) => v.ToString("R", CultureInfo.InvariantCulture);

    void Key(string k) => text.Append(text.Length == 0 ? '{' : ',').Append(Quoted(k)).Append(':');

    public void Put(string k, string? v) { if (v != null) { Key(k); text.Append(Quoted(v)); } }
    public void Put(string k, long? v) { if (v != null) { Key(k); text.Append(v.Value.ToString(CultureInfo.InvariantCulture)); } }
    public void Put(string k, double? v) { if (v != null) { Key(k); text.Append(Real(v.Value)); } }
    public void Put(string k, bool? v) { if (v != null) { Key(k); text.Append(v.Value ? "true" : "false"); } }
    public void Put(string k, double[]? v) { if (v != null) { Key(k); text.Append('[').Append(string.Join(",", v.Select(Real))).Append(']'); } }
    public void Put(string k, long[]? v) { if (v != null) { Key(k); text.Append('[').Append(string.Join(",", v.Select(x => x.ToString(CultureInfo.InvariantCulture)))).Append(']'); } }
    /// <summary>A value that is JSON already (an object, nested arrays): written as it is.</summary>
    public void PutJson(string k, string? v) { if (v != null) { Key(k); text.Append(v); } }
    public string End() => text.Length == 0 ? "{}" : text.Append('}').ToString();
}
