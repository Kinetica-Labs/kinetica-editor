#!/usr/bin/env python3
"""Run a trusted graph builder locally. Only its document goes to the open editor."""
import argparse
import json
import math
from pathlib import Path
import runpy
import sys
import time

import ke_editor  # Makes the SDK shipped alongside this tool importable.
import kinetica


def load(path):
    graph = runpy.run_path(str(path)).get("graph")
    if not isinstance(graph, kinetica.Graph):
        raise ValueError("Expected graph = MyGraph() with MyGraph derived from kinetica.Graph")
    return graph


def publish(editor, graph, revision, replay=0):
    """Validate first. Never take over from a newer editor revision."""
    checked = graph.compile(editor, revision=revision)
    if not replay:
        return graph.compile(editor, apply=True, revision=revision)
    partial = {"nodes": [], "wires": []}
    reply = None
    for kind, item in graph.steps():
        if reply is not None:
            time.sleep(replay)
        partial[kind + "s"].append(item)
        reply = editor.graph_compile(document=partial, revision=revision, apply=True)
        revision = reply["revision"]
    if reply is None:
        return graph.compile(editor, apply=True, revision=revision)
    if reply["document"] != checked["document"]:
        raise RuntimeError("Assembled graph differs from preview")
    return reply


def run(editor, path, *, apply=False, watch=False, replay=0, save=False):
    revision = editor.graph_compile()["revision"]
    previous = None
    while True:
        try:
            current = path.read_bytes()
            if current != previous:
                graph = load(path)
                result = (publish(editor, graph, revision, replay) if apply or watch or replay
                          else graph.compile(editor, revision=revision))
                revision = result["revision"]
                doc = result["document"]
                if save:
                    dest = path.with_suffix(".json")
                    tmp = dest.with_suffix(".json.tmp")
                    tmp.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf8")
                    tmp.replace(dest)
                print(f'{len(doc["nodes"])} узлов, {len(doc["wires"])} проводов', flush=True)
                previous = current
        except (OSError, SyntaxError, ValueError, NameError, TypeError, AttributeError, kinetica.OperationError) as exc:
            if not watch or editor.graph_compile()["revision"] != revision:
                raise
            # The file may be half-written. Keep the last valid diagram visible.
            print(exc, file=sys.stderr, flush=True)
        if not watch:
            return
        time.sleep(1.25)


def main():
    parser = argparse.ArgumentParser(description="Проверка доверенного файла Python для открытой сцены")
    parser.add_argument("file", type=Path, help="Файл *.graph.py выполняется локально")
    parser.add_argument("--port", type=int, default=ke_editor.DEFAULT_PORT)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--apply", action="store_true", help="Заменить граф сразу")
    mode.add_argument("--watch", action="store_true", help="Применять изменения файла раз в 1,25 с")
    mode.add_argument("--replay", type=float, metavar="SECONDS", help="Собрать заново по одному узлу или проводу")
    parser.add_argument("--save", action="store_true", help="Обновить соседний *.graph.json")
    args = parser.parse_args()
    if not args.file.name.endswith(".graph.py"):
        parser.error("Ожидается файл *.graph.py")
    if args.replay is not None and not (math.isfinite(args.replay) and args.replay > 0):
        parser.error("Задайте положительный интервал показа")
    with kinetica.connect(args.port) as scene:
        run(scene.editor, args.file.resolve(), apply=args.apply, watch=args.watch,
            replay=args.replay, save=args.save)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
