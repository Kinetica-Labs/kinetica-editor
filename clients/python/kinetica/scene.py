"""The scene as an object: what is in it, its world, time, and undo.

    scene = kinetica.connect()
    car = scene.objects["Шасси"]          # by name, or by id: scene.objects[166]
    scene.run(1.0)                        # a second of simulation, then paused
    scene.stop()                          # back to the scene as it was before it ran
"""
import json
import threading

from .client import PROTOCOL_VERSION, Client, OperationError
from .core import Core
from .objects import (Barometer, Battery, Body, Camera, Controller, Current, Driver, Effort, Encoder, Force, Gnss, Group, Imu, Joint, Lidar, Light, OpticalFlow, PointWheel, SceneObject, Sensor, Sonar, Touch, Wrench,
                      _axis,
                      _q, _t)

_KINDS = {"entity": Body, "group": Group, "camera": Camera, "joint": Joint, "battery": Battery, "driver": Driver, "wheel": PointWheel, "controller": Controller, "force": Force, "light": Light}
_SENSORS = {"encoder": Encoder, "imu": Imu, "sonar": Sonar, "touch": Touch, "wrench": Wrench, "effort": Effort, "stereo": Sensor, "lidar": Lidar, "optical_flow": OpticalFlow, "barometer": Barometer, "gnss": Gnss, "camera": Sensor, "current": Current}


_frame_live = threading.local()  # a running component's tick on this thread: {part: {id: row}} of its frame (plugin.py)


def connect(port=None, host="127.0.0.1"):
    """The scene of the Kinetica editor serving its API on `port` (KE_EDITOR_PORT, else 47801)."""
    return Scene(Client(host, port))


class Objects:
    """The scene's objects: iterate them, or take one by id or by name."""

    def __init__(self, scene):
        self._scene = scene

    def _list(self):
        return self._scene._call("scene_list")["objects"]

    def _wrap(self, row):
        kind, id = row["kind"], row["id"]
        if kind == "sensor":
            have = {words[0] for words in self._scene._call("scene_get", id=id)["lines"]}
            word = next((w for w in _SENSORS if w in have), "encoder")
            return _SENSORS[word](self._scene, id)
        return _KINDS.get(kind, SceneObject)(self._scene, id)

    def __getitem__(self, key):
        for row in self._list():
            if row["id"] == key or row["name"] == key:
                return self._wrap(row)
        raise KeyError(key)

    def __iter__(self):
        return iter([self._wrap(row) for row in self._list()])

    def tagged(self, word):
        """The objects marked with the tag: ``for o in scene.objects.tagged("target"): ...``"""
        return [self._wrap(row) for row in self._scene._call("scene_list", tag=word)["objects"]]

    def __len__(self):
        return len(self._list())

    def __contains__(self, key):
        return any(row["id"] == key or row["name"] == key for row in self._list())


class World:
    """Gravity, the box and the physics engine's settings: the scene file's "world" and "physics" lines."""

    def __init__(self, scene):
        self._scene = scene

    def _get(self, line, key, count=1):
        values = self._scene._call("world_get", line=line, key=key, count=count)["values"]
        return values[0] if count == 1 else tuple(values)

    def _put(self, line, key, values, py):
        self._scene._call("world_set", py, line=line, key=key, values=values)

    @property
    def gravity(self):
        return self._get("world", "gravity", 3)

    @gravity.setter
    def gravity(self, g):
        self._put("world", "gravity", list(g), f"scene.world.gravity = {tuple(g)}")

    @property
    def size(self):
        """The box everything lives in, m (the floor at y = 0, the walls at +-x/2, +-z/2)."""
        return self._get("world", "size", 3)

    @size.setter
    def size(self, s):
        self._put("world", "size", list(s), f"scene.world.size = {tuple(s)}")

    @property
    def duration(self):
        """The play range's end, s (0: none): the window's play and take stop there."""
        return (self._scene._call("world_get", line="world", key="duration", count=1)["values"] or [0.0])[0]

    @duration.setter
    def duration(self, seconds):
        self._put("world", "duration", [float(seconds)], f"scene.world.duration = {float(seconds)}")

    @property
    def record_from(self):
        """Where the window's take starts, s (0: at play); before `duration` when that is set."""
        return (self._scene._call("world_get", line="world", key="record_from", count=1)["values"] or [0.0])[0]

    @record_from.setter
    def record_from(self, seconds):
        self._put("world", "record_from", [float(seconds)], f"scene.world.record_from = {float(seconds)}")

    @property
    def substeps(self):
        """The physics engine's substeps per frame of 1/60 s."""
        return int(self._get("physics", "substeps"))

    @substeps.setter
    def substeps(self, n):
        self._put("physics", "substeps", [int(n)], f"scene.world.substeps = {int(n)}")


class Editor:
    """The editor's window as objects - what exists because there is a screen and a hand: the selection
    (what an action without objects works on), the gizmo's tool and axes, the view's camera. Changing them
    changes no scene and is no undo step."""

    def __init__(self, scene):
        self.scene = scene
        self.gizmo = Gizmo(scene)
        self.view = View(scene)

    def graph_compile(self, source=None, *, document=None, apply=False, revision=None):
        """Export the open graph, or check a Python assembly string or a nodes/wires dict.

        Set apply=True to replace the graph in one undo step. Pass the revision from
        the export to reject an intervening edit. No Python node is run by this call.
        """
        if source is not None and document is None and hasattr(getattr(self.scene, "_client", None), "_graph"):
            from .node_worker import assembly
            document = assembly(source)["document"]
            source = None
        args = {"source": source, "document": document, "apply": apply, "revision": revision}
        result = self.scene._call("graph_compile", **{k: v for k, v in args.items() if v is not None})
        if "python" not in result and "document" in result:
            result["python"] = f"ed.graph_compile(document={result['document']!r}, apply=True)"
        return result

    @property
    def selection(self):
        """The selected objects, the active one last."""
        return self.scene._objects(self.scene._call("selection_get")["ids"])

    @selection.setter
    def selection(self, objects):
        self.select(*objects)

    def select(self, *objects):
        """These objects selected as clicks would, the last one active; none: nothing selected."""
        self.scene._call("selection_set", f"editor.select({Scene._refs(objects)})", ids=[o.id for o in objects])


class Gizmo:
    """The gizmo's tool (select, move, rotate, scale) and its axes (the object's own, or the world's)."""

    def __init__(self, scene):
        self.scene = scene

    def _get(self, key):
        return self.scene._call("gizmo_get")[key]

    tool = property(lambda self: self._get("tool"),
                    lambda self, v: self.scene._call("gizmo_set", f"editor.gizmo.tool = {_q(v)}", tool=v))
    local = property(lambda self: self._get("local"),
                     lambda self, v: self.scene._call("gizmo_set", f"editor.gizmo.local = {bool(v)}", local=bool(v)))


class View:
    """The view's camera: where the eye is and the point it orbits."""

    def __init__(self, scene):
        self.scene = scene

    eye = property(lambda self: tuple(self.scene._call("view_get")["eye"]))
    target = property(lambda self: tuple(self.scene._call("view_get")["target"]))

    def look(self, eye, target):
        """The eye at `eye`, looking at `target`."""
        self.scene._call("view_look", f"editor.view.look({_t(eye)}, {_t(target)})", eye=list(eye), target=list(target))

    def through(self, camera=None):
        """Look through a scene camera or a mounted eye. No camera restores the editor view."""
        return self.scene._call("view_through", camera=getattr(camera, "id", camera) if camera is not None else 0)

    def debug(self, *, colliders=None, contacts=None, sensors=None, stride=None):
        """Read or change only the extra capture layers. The stride subsamples lidar drawings."""
        options = {"colliders": colliders, "contacts": contacts, "sensors": sensors, "stride": stride}
        return self.scene._call("view_debug", **{k: v for k, v in options.items() if v is not None})

    def frame(self, obj=None):
        """The object in view, selected - or the whole scene."""
        self.scene._call("view_frame", f"editor.view.frame({obj.ref if obj else ''})", **({"id": obj.id} if obj else {}))


class Operations:
    """ed.<operation>(**args): any operation of the editor by its name - the console's ``ed`` and a plugin's ``scene.ed``
    are the same, so a line tried in the console is pasted into a plugin as it is."""

    def __init__(self, scene):
        self._scene = scene

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        return lambda **args: self._scene._call(name, **args)


class Scene:
    """The scene as objects. ``Scene()`` starts kinetica-core, a world with no window (the clock, the selection and the
    view are the editor's: their operations answer that kinetica-core has none); ``connect()`` is the scene of a window.
    ``Scene().open(path)`` begins with a file; ``close()`` or a ``with`` block ends the program."""

    def __init__(self, client=None, *, executable=None):
        if isinstance(client, str):
            raise TypeError("Scene() takes a connection or nothing; to open a file: Scene().open(path)")
        self._client = client if client is not None else Core(executable)  # the wire (client.py, core.py): a call goes through an operation's own method or `ed`, never past them
        self._contact_step = threading.local()
        self.objects = Objects(self)
        self.world = World(self)
        self.editor = Editor(self)
        self.ed = Operations(self)

    @classmethod
    def native(cls, library, data_dir):
        """Open one in-process scene via kinetica_c. Pass a trusted library path and the folder containing sensors/."""
        from ._native import NativeCore
        return cls(client=NativeCore(library, data_dir))

    def close(self):
        self._client.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _call(self, op, py=None, **args):
        try:
            return self._client.call(op, py, **args)
        except OperationError as e:
            note = self._older_program() if "нет операции «" in str(e) else ""
            if not note:
                raise
            raise OperationError(f"{e} - {note}") from None

    def _older_program(self):
        """An operation unknown to the program: whether the program is older than this package - its protocol_version
        from ops_list's smallest answer (a program before the field: 0) - said in words, or "" (then it is a typo)."""
        got = self._client.call("ops_list", None, families=["ops"]).get("protocol_version", 0)
        if got >= PROTOCOL_VERSION:
            return ""
        return (f"the program speaks protocol {got}, this kinetica package {PROTOCOL_VERSION}: the program is older - "
                "use the package that came with it, or a newer program")

    def _live(self, part, id):
        frame = getattr(_frame_live, "parts", None)  # in a component's tick: the frame's readings, no call
        if frame is not None and part in frame:
            return frame[part].get(id)
        state = self._call("sim_state")
        return next((x for x in state.get(part, []) if x.get("id") == id), None)

    def _of(self, cls):
        return [o for o in self.objects if isinstance(o, cls)]

    bodies = property(lambda self: self._of(Body))
    joints = property(lambda self: self._of(Joint))
    sensors = property(lambda self: self._of(Sensor))
    batteries = property(lambda self: self._of(Battery))
    drivers = property(lambda self: self._of(Driver))
    controllers = property(lambda self: self._of(Controller))

    def new(self):
        """An empty scene: the floor and nothing else."""
        self._call("scene_new", "scene.new()")

    def open(self, file):
        """A scene file opened (one undo step back to the scene before)."""
        self._call("scene_open", f"scene.open({json.dumps(file, ensure_ascii=False)})", file=file)

    def load_graph(self, file, *, trust_code=False, stereo=None):
        """Compile the .kscene.graph.json beside file for the current standalone scene.

        trust_code=True runs the local Python modules in this process, with full user privileges.
        Only enable it on trusted files. A camera needs a provider stereo(sensor_id, ns).
        """
        if not hasattr(self._client, "_graph"):
            raise RuntimeError("The editor owns its graph. Use scene.editor.graph_compile there.")
        from ._graph import GraphPrograms
        programs = GraphPrograms(file, trust_code, stereo, self._client._library_path)
        answer = self.ed.graph_compile(document=programs.document, apply=True)
        self._client._graph = programs if programs.sources else None
        return answer

    def save(self, file):
        self._call("scene_save", f"scene.save({json.dumps(file, ensure_ascii=False)})", file=file)

    def sessions(self):
        """The editor's journal: every session - id, start, end, lines, edits, crashed (no end, no window holds it)."""
        return self._call("journal_sessions")["sessions"]

    def restore(self, session, line=None):
        """The scene of a journal's session after its line `line` (None: its last) - after a crash, or as it was an hour
        ago; one undo step."""
        args = {"session": session} if line is None else {"session": session, "line": int(line)}
        self._call("journal_restore", f"scene.restore({_q(session)}{'' if line is None else f', {int(line)}'})", **args)

    def put(self, block):
        """An object from its block of the scene file (new, or the one of its id replaced): the object."""
        return self.objects[self._call("scene_put", block=block)["id"]]

    def _objects(self, ids):
        return [self.objects[id] for id in ids]

    @staticmethod
    def _refs(objects):
        return ", ".join(o.ref for o in objects)

    def add(self, shape="box", name=None, position=None, size=None, role=None, fixed=None, kinematic=None, rotation=None, anchor=None,
            axis=None):
        """A shape as the toolbar's button adds it - in the air over a free spot, named "Куб 2" - or with what is given:
        its body. No role: geometry that stands where it is put; role="rigid": a body that falls (fixed=True: held still
        in the world; kinematic=True: it moves as its velocity says and pushes what it meets); role="collider": an obstacle.
        rotation: Euler degrees [x, y, z]. anchor: the point it stands on, axis: where its own y looks - a face's point and normal
        stand it on the face; position or anchor, rotation or axis."""
        given = {k: v for k, v in (("name", name), ("position", position), ("anchor", anchor), ("axis", axis), ("size", size),
                                   ("rotation", rotation), ("role", role), ("fixed", fixed), ("kinematic", kinematic)) if v is not None}
        show = {"name": _q, "role": _q, "fixed": repr, "kinematic": repr}  # the rest are three numbers
        shown = "".join(f", {k}={show.get(k, tuple)(v)}" for k, v in given.items())
        return self.objects[self._call("scene_add", f"scene.add({_q(shape)}{shown})", shape=shape,
                                       **{k: v if k in show else list(v) for k, v in given.items()})["id"]]

    def add_light(self, kind="sun", at=None, position=None, target=None, name=None):
        """The sun high at a slant, a lamp ("point") or a spot ("spot") over `at` - else over the selected
        object or the scene's centre; with `position` it stands there, shining at `target`. `name`: else Лампа 1..."""
        args = {k: list(v) for k, v in (("at", at), ("position", position), ("target", target)) if v is not None}
        shown = "".join(f", {k}={_t(v)}" for k, v in args.items())
        if name is not None:
            args["name"] = name
            shown += f", name={_q(name)}"
        return self.objects[self._call("scene_add_light", f"scene.add_light({_q(kind)}{shown})", kind=kind, **args)["id"]]

    def add_force(self, shape="directional", mode="impulse", at=None, strength=None, radius=None, body=None, axis=None, space=None):
        """A force as the menu adds it, with its kind's own strength and radius unless given: it stands at `at`, else
        at the scene's centre. A directional one pushes along its +Y, a radial one outward from its place, a torque
        turns its body about its +Y. `body`: a directional force made that body's own - at its centre of mass (or at
        `at`), acting on it alone at its own point, its strength sized by the body's mass; a torque must have one.
        `axis`: its +Y in the world - where a push goes, what a torque turns about (else up). `space`: "world" - a body's
        own force keeps the world's way it had at the play however the body turns; "local" (else) - it turns with it."""
        args = {k: v for k, v in (("strength", strength), ("radius", radius), ("space", space)) if v is not None}
        shown = "".join(f", {k}={v!r}" for k, v in args.items())
        if body is not None:
            args["body"] = body.id
            shown += f", body={body.ref}"
        for key, value in (("at", at), ("axis", axis)):
            if value is not None:
                args[key] = list(value)
                shown += f", {key}={_t(value)}"
        return self.objects[self._call("scene_add_force", f"scene.add_force({_q(shape)}, {_q(mode)}{shown})", shape=shape, mode=mode,
                                       **args)["id"]]

    def add_joint(self, a, b=None, kind="hinge", anchor=(0, 0, 0), axis=None, to=None, length=None, stiffness=None, damping=None):
        """A joint between body `a` and body `b` (None: the world) at a world point `anchor`, along a world direction
        `axis`: kind "hinge", "slider", "weld", "ball", "cylinder", "universal" or "planar". A shape with no physics
        becomes a body - `a` the moving link, `b` held still. Kind "rope" or "spring" ties `anchor` on `a` to the world
        point `to` on `b` instead: a rope at most `length` m apart (else as far as they are), a spring pulled to `length`
        at rest with `stiffness` N/m and `damping` N s/m (else a's weight hangs on it at 1.5 Hz)."""
        args = {"a": a.id, "b": b.id if b is not None else 0, "type": kind, "anchor": list(anchor)}
        shown = a.ref + (f", {b.ref}" if b is not None else "") + f", kind={_q(kind)}, anchor={_t(anchor)}"
        for key, value in (("axis", axis), ("to", to)):
            if value is not None:
                args[key] = list(value)
                shown += f", {key}={_t(value)}"
        for key, value in (("length", length), ("stiffness", stiffness), ("damping", damping)):
            if value is not None:
                args[key] = value
                shown += f", {key}={value!r}"
        return self.objects[self._call("assembly_joint", f"scene.add_joint({shown})", **args)["id"]]

    def add_camera(self, eye=None, target=None, kind=None, at=None, name=None):
        """A camera at `eye` (else the editor's eye), looking at `target` (else the scene's centre). kind="target": a
        target camera that always looks there - or at object `at`, which it follows in play. `name`: else Камера 1..."""
        args = {k: list(v) for k, v in (("eye", eye), ("target", target)) if v is not None}
        shown = ", ".join(f"{k}={_t(v)}" for k, v in args.items())
        if kind is not None:
            args["kind"] = kind
            shown += (", " if shown else "") + f'kind="{kind}"'
        if at is not None:
            args["at"] = at.id
            shown += (", " if shown else "") + f"at={at.ref}"
        if name is not None:
            args["name"] = name
            shown += (", " if shown else "") + f"name={_q(name)}"
        return self.objects[self._call("scene_add_camera", f"scene.add_camera({shown})", **args)["id"]]

    def _act(self, op, method, objects):
        objects = list(objects)
        line = f"{objects[0].ref}.{method}()" if len(objects) == 1 else f"scene.{method}({self._refs(objects)})"
        return self._call(op, line, ids=[o.id for o in objects])

    def delete(self, *objects):
        """Out of the scene as Del does it: with everything under them, the joints and sensors they hold."""
        self._act("scene_delete", "delete", objects)

    def duplicate(self, *objects, by=None):
        """Copies a little above the originals (Ctrl+D), or each `by` from its original, m ((0, 0, 0): in its place):
        the copies."""
        if by is None:
            return self._objects(self._act("scene_duplicate", "duplicate", objects)["ids"])
        return self._objects(self._call("scene_duplicate", f"scene.duplicate({self._refs(objects)}, by={_t(by)})",
                                        ids=[o.id for o in objects], by=list(by))["ids"])

    def group(self, *objects):
        """A group at their centre, their poses kept in the world (Ctrl+G): the group."""
        return self.objects[self._call("scene_group", f"scene.group({self._refs(objects)})", ids=[o.id for o in objects])["id"]]

    def ungroup(self, *groups):
        """The groups dissolved, their members kept where they stand: the members."""
        return self._objects(self._act("scene_ungroup", "ungroup", groups)["ids"])

    def make_array(self, *shapes, **row):
        """Each shape becomes the hidden template of a row of copies - ``count`` of them (5), ``step`` apart (its width
        and a gap, along x): the arrays. ``scene.make_array(brick, count=10, step=(0, 0.11, 0))``."""
        shown = "".join(f", {key}={value!r}" for key, value in row.items())
        return self._objects(self._call("scene_array", f"scene.make_array({self._refs(shapes)}{shown})", ids=[o.id for o in shapes],
                                        **{key: list(value) if key == "step" else value for key, value in row.items()})["ids"])

    def show_all(self):
        """Every hidden object shown again (Alt+H)."""
        self._call("scene_show_all", "scene.show_all()")

    def move(self, *objects, by):
        """Objects moved together by a step in the world, m (a gizmo drag of several)."""
        self._call("scene_move", f"scene.move({self._refs(objects)}, by={_t(by)})", ids=[o.id for o in objects], by=list(by))

    def turn(self, *objects, axis, degrees, pivot=None):
        """Objects turned together about an axis by degrees, around the last one's centre or `pivot`."""
        extra = {"pivot": list(pivot)} if pivot is not None else {}
        shown = f", pivot={_t(pivot)}" if pivot is not None else ""
        self._call("scene_turn", f"scene.turn({self._refs(objects)}, axis={_axis(axis)}, degrees={degrees}{shown})",
                   ids=[o.id for o in objects], axis=axis if isinstance(axis, str) else list(axis), degrees=degrees, **extra)

    def scale(self, *objects, by):
        """Objects scaled together by factors along their own axes."""
        shown = by if isinstance(by, (int, float)) else _t(by)
        self._call("scene_scale", f"scene.scale({self._refs(objects)}, by={shown})", ids=[o.id for o in objects],
                   by=by if isinstance(by, (int, float)) else list(by))

    def describe(self):
        """The scene in words: the bodies as a tree of joints, their shapes, masses, roles and drives; the
        sensors and where they look; the batteries."""
        return self._call("scene_describe")["text"]

    def play(self):
        self._call("sim_play", "scene.play()")

    def pause(self):
        self._call("sim_pause", "scene.pause()")

    def stop(self):
        """The world dropped: the scene is as it was before it ran, except that an edit which stopped the world (a body
        added, a joint changed) is kept; an edit the world took while it ran is gone with it."""
        self._call("sim_stop", "scene.stop()")

    def step(self, frames=1, until=None):
        """`frames` frames of 1/60 s, then paused; the state after them. One call takes at most 6000 frames (100 s):
        more is cut to 6000 and the answer's completed_frames says how many ran. `until` = {"body": id, "point": [x, y, z],
        "radius": m (0.3)}: it stops as soon as the body stands that near the point - a wait, not a loop of polls; the
        answer's reached says whether it got there within the frames."""
        if until is None:
            return self._call("sim_step", f"scene.step({frames})", frames=frames)
        return self._call("sim_step", f"scene.step({frames}, until={until!r})", frames=frames, until=until)

    def run(self, seconds):
        """`seconds` of simulation (whole frames, at least one, at most 100 s per call), then paused; the state after them."""
        frames = max(1, round(seconds * 60))
        return self._call("sim_step", f"scene.run({seconds})", frames=frames)

    def bounds(self, ids):
        """Authored mesh bounds in metres (world axes) of the given entities, individually and together."""
        return self._call("scene_bounds", ids=[getattr(obj, "id", obj) for obj in ids])

    def contacts(self, ids=None, other=None):
        """Last physics substep, optionally filtered to pairs touching or crossing sets. For verification only."""
        groups = {"ids": ids, "other": other}
        return self._call("sim_contacts", **{key: [getattr(obj, "id", obj) for obj in group]
                                            for key, group in groups.items() if group is not None})

    def measure(self, scene=False, objects=(), group=(), joints=(), goals=()):
        """The plots' channels measured now - the physics engine's truth, for checks, not a robot's sensors: the scene's
        energy and momentum, bodies, a group of bodies as one, joints, IK goals. {channel id: value}."""
        ids = lambda xs: [getattr(x, "id", x) for x in xs]
        args = {k: v for k, v in (("objects", ids(objects)), ("group", ids(group)), ("joints", ids(joints)), ("goals", ids(goals))) if v}
        answer = self._call("sim_measure", scene=bool(scene), **args)
        return {c["id"]: c["value"] for c in answer["channels"]}

    def key(self, *objects, time=None, interp=None):
        """A key of each object at `time` s (the playhead when none) where it stands now - what the Sequencer's ◆ and its
        «◈ Автоключ» make: between keys an object goes in a line ("smooth": a curve through them, "step": held). A keyed
        body is led along its track while the scene plays and pushes what it meets; a camera or a light only moves."""
        args = {"ids": [o.id for o in objects], **({"time": float(time)} if time is not None else {}), **({"interp": interp} if interp else {})}
        shown = ", ".join([o.ref for o in objects] + ([f"time={time!r}"] if time is not None else []) + ([f"interp={_q(interp)}"] if interp else []))
        return self._call("sequence_key", f"scene.key({shown})", **args)

    def seek(self, time):
        """The sequence's playhead at `time` s: every keyed object stands where its keys have it then."""
        return self._call("sequence_seek", f"scene.seek({time!r})", time=float(time))

    def command(self, commands):
        """Commands to the running world, not edits of the scene: {joint: {"target": rad or m} or {"velocity": ...},
        driver: {"duty": -1..1}, force: {"strength": N}, body: {"force": [x, y, z], "torque": [x, y, z]}} - a joint's, a
        driver's and a force's held until commanded again, a body's force over the next frame. Stop forgets them."""
        return self._call("robot_command", commands={str(getattr(k, "id", k)): v for k, v in commands.items()})

    def is_touching(self, a, b):
        """Whether two scene objects (or ids) currently touch. Id 0 denotes the built-in floor."""
        pair = tuple(sorted((getattr(a, "id", a), getattr(b, "id", b))))
        if pair[0] == pair[1]:
            return False
        pairs = getattr(self._contact_step, "pairs", None)
        if pairs is not None:
            return pair in pairs
        return any((c["a"], c["b"]) == pair for c in self._call("sim_state").get("contacts", []))

    def push(self, body, impulse, point=None):
        """One impulse on a running body, N s (at `point`, world metres; else at its centre of mass)."""
        extra = {"point": list(point)} if point is not None else {}
        self._call("sim_impulse", f"scene.push({body.ref}, {_t(impulse)})", body=body.id, impulse=list(impulse), **extra)

    @property
    def time(self):
        return self._call("sim_state").get("time")

    def undo(self):
        self._call("edit_undo", "scene.undo()")

    def redo(self):
        self._call("edit_redo", "scene.redo()")

    def screenshot(self, file, window=False):
        return self._call("view_screenshot", file=file, window=window)
