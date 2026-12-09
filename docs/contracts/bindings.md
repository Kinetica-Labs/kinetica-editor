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

## Уровень 2 — метод на операцию (впереди)

Методы по операциям порождает один генератор из `tests/data/ops-list.json`: имя операции то же, регистр — по обычаю
языка (`scene_add` → Rust `scene_add`, C# `SceneAdd`, Java `sceneAdd`). Руками их не пишут.

## Замок

`tools/test_bindings.py`: «hello» каждого языка (`examples/c/hello.c`, `examples/csharp/hello.csproj` с `hello.cs`,
`examples/java/Hello.java`, `clients/rust/examples/hello.rs`) — коробка падает 60 кадров, ответ `sim_measure` — сравнивается с ответом C байт в байт, Python —
разобранным; у каждой привязки — ровно имена уровня 1. Нет инструмента языка — пропуск с причиной, не молчаливый успех.
