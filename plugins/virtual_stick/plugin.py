"""Add a standalone virtual joystick to a Kinetica signal graph."""
from kinetica.plugin import command, tr, ui


@command(label="Добавить нейроджойстик")
def add(scene):
    """Добавить узел с двумя осями. Моторы и провода остаются под контролем пользователя."""
    result = scene.ed.graph_edit(action="add", plugin="virtual_stick", file="stick.py",
                                 name=tr("Виртуальный джойстик"))
    scene.ed.graph_edit(action="frame", id=result["selected"])
    scene.ed.graph_edit(action="select", id=result["selected"])
    return result


ui.panel("Перцептрон", ui.network(), ui.button(add))
