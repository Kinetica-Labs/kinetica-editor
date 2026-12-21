"""Interactive exploded assembly views in the editor, using only public operations."""
from kinetica.plugin import command, field, tr

from assembly_layout import _axes, layout


def _show(scene, spread, seconds, guides):
    ed = scene.ed
    rows = ed.view_get_layout()["objects"]
    objects = ed.scene_list()["objects"]
    relations = ed.relation_list()["relations"]
    camera = ed.view_get()
    try:
        offsets, count = layout(objects, relations, ed.selection_get()["ids"], rows, spread,
                                _axes(camera["eye"], camera["target"]))
    except ValueError as error:
        raise ValueError(tr(str(error))) from None
    ed.view_set_layout(offsets=offsets, glide=seconds, guides=guides, fit=True)
    return {"parts": count, "ids": [item["id"] for item in offsets]}


@command(label="Разнести детали")
def show(scene):
    """Раздвинуть детали выбранной сборки или единственного механизма сцены."""
    return _show(scene, 1.0, 1.1, True)


@command(label="Собрать обратно")
def reset(scene):
    """Вернуть детали на место в окне редактора."""
    return scene.ed.view_set_layout(offsets=[], glide=0.7)


@command(label="Настроить разнесение…")
def adjust(scene, spread=field(1.0, range=(0.1, 3.0), label="Разнос", unit="×"),
           seconds=field(1.1, range=(0.0, 10.0), label="Длительность", unit="с"),
           guides=field(True, label="Линии крепления")):
    """Показать сборку с заданными расстояниями и временем перехода."""
    return _show(scene, spread, seconds, guides)
