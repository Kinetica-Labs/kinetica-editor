"""io_formats - the scene in and out of the formats the world uses, one plugin for all of them: in - «Файл → Импорт…», a
file dropped on the view, `ed.io_formats_<format>_load(path=...)`; out - «Файл → Экспорт…», `ed.io_formats_<format>_save`. A file a format (urdf.py, collada.py, gltf.py, kpkg.py) - the code
they share has one place to live as it grows. It comes with the editor; the old `urdf_load` and `gltf_load` stay as
obsolete names forwarding here (plugins/urdf, plugins/gltf: names only grow)."""
import os

from kinetica.plugin import command

import collada
import gltf
import kpkg
import urdf

ENGLISH = os.environ.get("KE_UI_LANGUAGE") == "en"


@command(label="URDF Robot" if ENGLISH else "URDF — робот", opens=[".urdf"])
def urdf_load(scene, path):
    """A robot from its URDF: links as shapes, joints as motors holding the pose they are made in, their limits."""
    return urdf.load(scene, path)


@command(label="URDF Robot" if ENGLISH else "URDF — робот", saves=[".urdf"])
def urdf_save(scene, path: str):
    """The scene's rigid bodies and joints as one URDF robot, meshes copied beside the file; the scene unchanged."""
    return urdf.save(scene, path)


@command(label="Collada Model" if ENGLISH else "Collada — модель", opens=[".dae"])
def collada_load(scene, path):
    """A Collada model (.dae, the meshes of most ROS robots) as a new shape: its triangles in metres, standing y up, its materials' colours."""
    return collada.load(scene, path)


@command(label="glTF Scene" if ENGLISH else "glTF — сцена", opens=[".gltf", ".glb"])
def gltf_load(scene, path):
    """A scene from glTF (.gltf, .glb): its node tree as groups and shapes, colours, animations of place and turn."""
    return gltf.load(scene, path)


@command(label="Kinetica Package" if ENGLISH else "Пакет Kinetica", saves=[".kpkg"])
def kpkg_save(scene, path: str):
    """The scene in one file: scene.kscene and the models and textures it refers to, zipped; the scene unchanged."""
    return kpkg.save(scene, path)


@command(label="Kinetica Package" if ENGLISH else "Пакет Kinetica", opens=[".kpkg"])
def kpkg_load(scene, path: str):
    """A package unpacked beside it into <name>-files/ and its scene opened there."""
    return kpkg.load(scene, path)
