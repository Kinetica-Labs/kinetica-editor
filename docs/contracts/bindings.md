# Контракт: ядро из любого языка

Одна дверь в ядро для всех языков — фасад C `src/api/kinetica.h` в общей библиотеке `kinetica_c`. Привязка языка —
тонкая обёртка над ним, одинаковая по смыслу и по именам в каждом языке; логики своей у неё нет.

## Уровень 0 — C

Четыре функции и тип: `ke_open(data_dir)`, `ke_call(scene, op, args_json)`, `ke_error(scene)`, `ke_free(answer)`,
`ke_close(scene)`. Операция — JSON на входе, JSON на выходе, как на проводе (`docs/contracts/operations.md`).

## Уровень 1 — каждая привязка

| Смысл | C | Rust (`clients/rust`) | C# (`clients/csharp`) | Java (`clients/java`) | Python (`clients/python`, провод) |
|---|---|---|---|---|---|
| сцена с таблицами датчиков `<data_dir>/sensors` | `ke_open` | `Scene::open(&str) -> Result<Scene, String>` | `new Scene(string)` | `new Scene(String)` | `ke.Scene()` |
| операция: имя, аргументы JSON → ответ JSON | `ke_call` | `scene.call(op, args) -> String` | `scene.Call(op, args)` | `scene.call(op, args)` | `scene.ed.<op>(**args)` → `dict` |
| закрыть | `ke_close` | `Drop` | `Dispose()` | `close()` (`AutoCloseable`) | при выходе |

Правила, одни на всех:

- не открылась сцена — ошибка языка с причиной (`ke_error`); `call` не бросает никогда: ошибка — ответ
  `{"ok": false, "error": ...}`, сцена как была;
- текст через границу — UTF-8 (Java — байтами, не «модифицированным UTF-8» JNI);
- одна сцена — один поток за раз; одна сцена на процесс — поддержанное использование;
- ответ привязки — байт в байт ответ `ke_call` (Python разбирает его в `dict` — равен разобранному).

## Уровень 2 — класс на операцию

Классы операций ядра пишет один генератор `tools/gen_bindings.py` из `ops_list` самого `kinetica-core` (88 операций;
операций окна — `view_*`, `ui_*`, `sim_play` — в ядре нет): `clients/rust/src/ops.rs`, `clients/csharp/Ops.g.cs`,
`clients/java/kinetica/Ops.java`. Руками их не правят: сменилась операция — генератор ещё раз.

- имя класса — имя операции в PascalCase, одно во всех языках: `scene_add` → `SceneAdd`;
- обязательные аргументы — в конструкторе, необязательные — сеттером (Rust, Java: `.position(...)`, по имени
  аргумента в регистре языка) или свойством (C#: `Position = [...]`); незаданный не посылается;
- тип — из схемы: `integer` → `i64`/`long`, `number` → `f64`/`double`, `boolean`, строка и enum → строка (слова enum —
  в комментарии), массив чисел → массив; вложенные массивы, объекты, «или» — текст JSON как есть;
- справка операции — комментарий класса; `scene.run(op)` (C# `Run`) — то же, что `call(op.name, op.args)`.

```rust
scene.run(&ops::SceneAdd::new("box").role("rigid").position([0.0, 1.0, 0.0]));   // Rust
```
```csharp
scene.Run(new Ops.SceneAdd("box") { Role = "rigid", Position = [0, 1, 0] });      // C#
```
```java
scene.run(new Ops.SceneAdd("box").role("rigid").position(0, 1, 0));               // Java
```

## Замок

`tools/test_bindings.py`: «hello» каждого языка (`examples/c/hello.c`, `examples/csharp/hello.csproj` с `hello.cs`,
`examples/java/Hello.java`, `clients/rust/examples/hello.rs`) шлёт операции классами уровня 2 — коробка падает 60 кадров,
ответ `sim_measure` сравнивается с ответом C байт в байт, Python — разобранным; у каждой привязки — ровно имена уровня
1; классы уровня 2 — те, что генератор пишет сейчас (`gen_bindings.py --check`). Нет инструмента языка — пропуск с причиной, не молчаливый успех.
