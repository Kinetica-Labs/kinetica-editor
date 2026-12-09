// The first rung from C#, the same as examples/c/hello.c: a box falls on the floor and the answer of the measure is printed.
using System.Text.Json;

using var scene = new Kinetica.Scene("data");
int box = JsonDocument.Parse(scene.Call("scene_add", """{"shape":"box","role":"rigid","position":[0,1,0]}""")).RootElement.GetProperty("id").GetInt32();
scene.Call("sim_step", """{"frames":60,"state":false}""");
string height = scene.Call("sim_measure", $$"""{"objects":[{{box}}]}""");
System.Console.WriteLine(height);
return box > 0 && height.Contains("\"ok\":true") ? 0 : 1;
