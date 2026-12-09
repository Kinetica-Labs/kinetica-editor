// The first rung from C#, the same as examples/c/hello.c: a box falls on the floor and the answer of the measure is
// printed - by the operations' own classes (level 2, Ops.g.cs).
using System.Text.Json;
using Kinetica;

using var scene = new Scene("data");
long box = JsonDocument.Parse(scene.Run(new Ops.SceneAdd("box") { Role = "rigid", Position = [0, 1, 0] })).RootElement.GetProperty("id").GetInt64();
scene.Run(new Ops.SimStep { Frames = 60, State = false });
string height = scene.Run(new Ops.SimMeasure { Objects = [box] });
System.Console.WriteLine(height);
return box > 0 && height.Contains("\"ok\":true") ? 0 : 1;
