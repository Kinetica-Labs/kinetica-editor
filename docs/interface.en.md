# Kinetica: a guide to the window

[Русский](interface.md) · **English**

<video src="images/showcase.mp4" autoplay muted loop playsinline controls width="100%">
<img src="images/showcase.gif" alt="The UR5e twirls the queen and mates, a ball on a pendulum breaks a tower of blocks">
</video>

An editor of robots: you assemble a mechanism from bodies, joints, motors and sensors, press <img src="images/ui/icons/play.png" height="22" alt=""> Play - and physics shows how it behaves.

![The Kinetica window with a UR5e arm](images/ui/en/window.png)

> **In five minutes** you will have a wall that a ball knocks down. **In half an hour** - a mechanism with a motor and a sensor.

| For whom | What you need | Checked on |
|---|---|---|
| for those who open the editor for the first time; no 3D experience needed | a running Kinetica editor | Kinetica 0.2.0, November 2026 |

## How to read this guide

1. **Do [the first five minutes](#first) with your own hands first.** Six steps, a picture for each.
2. **After that, open only the chapter you need.** Each one starts with a picture and fits on one screen.
3. **You cannot break anything.** `Ctrl+Z` undoes any edit, and <img src="images/ui/icons/stop.png" height="22" alt=""> Stop brings the scene back as it was before <img src="images/ui/icons/play.png" height="22" alt=""> Play.

## What is inside

<table>
<tr>
<td width="33%" valign="top"><a href="#first"><img src="images/ui/en/first-6-hit.png" width="260"><br><b>1. The first five minutes</b></a><br>a wall and a ball, step by step</td>
<td width="33%" valign="top"><a href="#map"><img src="images/ui/en/window.png" width="260"><br><b>2. The window: what is where</b></a><br>panels, tabs, the mouse</td>
<td width="33%" valign="top"><a href="#build"><img src="images/ui/en/shapes.png" width="260"><br><b>3. Building a scene</b></a><br>shapes, the gizmo, roles, lights</td>
</tr>
<tr>
<td width="33%" valign="top"><a href="#robot"><img src="images/ui/en/magnet-menu.png" width="260"><br><b>4. Assembling a robot</b></a><br>the magnet, joints, sensors</td>
<td width="33%" valign="top"><a href="#run"><img src="images/ui/en/graphs.png" width="260"><br><b>5. Running and watching</b></a><br>Play, plots, the Laboratory</td>
<td width="33%" valign="top"><a href="#anim"><img src="images/ui/en/sequencer.png" width="260"><br><b>6. Animation</b></a><br>the Sequencer and its keys</td>
</tr>
<tr>
<td width="33%" valign="top"><a href="#world"><img src="images/ui/en/map-world.png" width="260"><br><b>7. The world</b></a><br>gravity and physics</td>
<td width="33%" valign="top"><a href="#more"><img src="images/ui/en/search.png" width="260"><br><b>8. Faster and deeper</b></a><br>AI assistants, command search, scripts, plugins</td>
<td width="33%" valign="top"><a href="#keys"><img src="images/ui/en/map-toolbar.png" width="260"><br><b>Cheat sheet and help</b></a><br>keys; when something goes wrong</td>
</tr>
</table>
<a id="first"></a>

## 1. The first five minutes

**This is what you will get:**

![A ball knocks down a wall of bricks](images/ui/first-result.png)

Six steps, five minutes. Do them in order: at the end you will know the main loop of the work -
**add → set up → play → bring back**. Type the numbers without fear: whatever you do, `Ctrl+Z` undoes it.

### Step 1. An empty scene

Scene → New Empty Scene (`Ctrl+N`). Only the floor is left.

![An empty scene](images/ui/en/first-1-empty.png)

### Step 2. A brick

Press <img src="images/ui/icons/shape.png" height="22" alt=""> Shape **(1)**, choose Cube **(2)** and click the floor: the
first click begins the cube, its base follows the mouse, the second click sets the base, the third the height. A drag
works too: press, drag the base, release, lift the height, click. A size may be typed while its step goes: `0.24 0.2`
Enter - the base, `0.15` Enter - the height. A double click on one spot puts a ready 0.2 m cube. One shape made, the tool
ends by itself; with Shift it makes the next one. What the step sets, its size and what a click does are written by the
cursor; the status bar holds the same in one line with the keys.

![The Shape menu](images/ui/en/first-2-menu.png)

The cube appears selected, and its card opens on the right. In it, in order:

| # | Field | Value |
|---|---|---|
| 1 | Size, m | `0.24` · `0.15` · `0.2` |
| 2 | Position, m | `-0.5` · `0.075` · `0` |
| 3 | Rigid Body ▾ → Dynamic, Collider ▾ → Auto | both enabled |

![The brick and its card](images/ui/en/first-3-brick.png)

> **Did it not work?** No card - click the cube: the card shows the selected object.

### Step 3. A wall of twenty bricks

With the brick selected: Edit → Create Array…. In the array's card:

| # | Field | Value |
|---|---|---|
| 1 | Kind | Grid |
| 2 | Count | `5` · `4` · `1` |
| 3 | Distance, m | `0.25` · `0.155` · `0.3` |

![The wall and the array's card](images/ui/en/first-4-wall.png)

> **Did it not work?** The bricks stand in one line or inside each other - check Distance: the second number is the step up.

### Step 4. A ball

<img src="images/ui/icons/shape.png" height="22" alt=""> Shape → Sphere. Add Rigid Body and Collider, then set the sphere’s properties.

| # | Field | Value |
|---|---|---|
| 1 | Rigid Body ▾ → Dynamic, Collider ▾ → Auto | both enabled |
| 2 | Position, m | `0` · `0.4` · `1.7` |
| | Size, m | `0.3` · `0.3` · `0.3` |
| 3 | Density, kg/m3 | `4000` - heavy |
| | Speed, m/s - lower in the same card | `0` · `1.5` · `-7` - it flies at the wall |

You can also move the ball by hand: the arrows on it are the move gizmo.

![The ball with the move gizmo](images/ui/en/first-5-ball.png)

> **Did it not work?** The ball is not in view - press `F`: the view frames the selection.

### Step 5. Play

Press <img src="images/ui/icons/play.png" height="22" alt=""> Play (`Space`).

![The Play button](images/ui/en/first-5-play.png)

| The hit | A second later |
|---|---|
| ![The ball hits the wall](images/ui/en/first-6-hit.png) | ![The bricks fly apart](images/ui/en/first-6-after.png) |

> **Did it not work?** The ball fell short - the third number of Speed must be `-7`: the minus points at the wall.
> Nothing moves - <img src="images/ui/icons/rigid.png" height="22" alt=""> Rigid Body is not pressed on the ball or on the brick.

### Step 6. Stop

Press <img src="images/ui/icons/stop.png" height="22" alt=""> Stop (`Shift+Space`). The wall is whole again: <img src="images/ui/icons/play.png" height="22" alt=""> Play spoiled nothing.

![The Stop button](images/ui/en/first-6-stop.png)

![The scene after Stop](images/ui/en/first-7-stop.png)

> **You can already:** add a shape, set its numbers in the card, make it a body, multiply it with an array, start and
> stop physics. Everything else in the editor is a variation of this loop.

### Try it yourself

Change one number and press <img src="images/ui/icons/play.png" height="22" alt=""> Play again.

**1. Make the ball light:** density `500` instead of `4000`. Will it break the wall?

<details><summary>Answer</summary>

No: a light ball bounces off and stays in front of the wall. The speed is the same, and the mass is eight times less.

</details>

**2. Switch on the Moon:** the World tab → the Moon button. What changes?

<details><summary>Answer</summary>

The ball and the bricks fly farther and fall slower: gravity on the Moon is six times weaker. The Earth button brings
the usual one back.

</details>

<a id="map"></a>

## 2. The window: what is where

> The lesson is over. What follows is a reference by task: no need to read it in order, open what you need.

The top bar — the steps of the work left to right, each group under its name: **CREATE** (shape, light, camera) · **PLACE** (on a face, mirror) · **PHYSICS** (collider, rigid body) · **CONNECT** (joint, force) — and at the right **RUN** (▶ play, ● record, ■ stop) · **DEVICES** (sense, act, composition) · **LOGIC** (graph, script) · **FRAME** (render):

![The toolbar](images/ui/en/map-toolbar.png)

| Buttons | What for |
|---|---|
| <img src="images/ui/icons/shape.png" height="22" alt=""> Shape, <img src="images/ui/icons/light.png" height="22" alt=""> Light, <img src="images/ui/icons/camera.png" height="22" alt=""> Camera, <img src="images/ui/icons/sensor.png" height="22" alt=""> Add sensor, <img src="images/ui/icons/force.png" height="22" alt=""> Force | add to the scene |
| Joint | join two standing parts: an edge - a hinge along it, a face's centre - a shaft, a corner - a ball |
| Onto Face ▾ | draw a shape on the body under the cursor in the steps of Shape ▾ - from a point of a face, its centre, an edge or a corner - no joint |
| <img src="images/ui/icons/play.png" height="22" alt=""> Play, <img src="images/ui/icons/record.png" height="22" alt=""> Record, <img src="images/ui/icons/pause.png" height="22" alt=""> Pause, <img src="images/ui/icons/stop.png" height="22" alt=""> Stop | the scene's time |
| <img src="images/ui/icons/undo.png" height="22" alt=""> Undo, <img src="images/ui/icons/redo.png" height="22" alt=""> Redo | a step back and forward - in the Edit menu and `Ctrl+Z` / `Ctrl+Y`, not on the bar |
| Examples, Laboratory, Plots | ready scenes - File → Examples…; the instruments and plots - the layout toggles at the top right and the View menu, not on the bar |

On the right is the inspector with three tabs; under the tree of «Scene» stands the selected object's card - the tree and what is picked in it seen at once (drag the splitter between them):

| Scene: the tree of objects | Object: the card of the selection | World: gravity and physics |
|---|---|---|
| ![The Scene tab](images/ui/en/map-scene.png) | ![The Object tab](images/ui/en/map-object.png) | ![The World tab](images/ui/en/map-world.png) |

The Scene tree lists plugin components under their owners. Python components show a `.py` label. A component's object field is a list of the scene's objects; «Fill by names» on the card takes the object named as the field, or else the only object of its kind on this body. If a required field is not chosen, Play says so in the status bar.
Click a component or its editor icon to open the source. Right-click to open the source, copy the file path or show the component settings.
Choose the editor in Settings → Code Editor….
The VS Code workspace includes the plugin folder and the Kinetica Python SDK. The Python and Pylance extensions provide completion and navigation.

On the left are the tools, at the bottom the Sequencer and the console:

| Tools | The bottom panel |
|---|---|
| ![The tools](images/ui/en/map-tools.png) | ![The bottom panel](images/ui/en/map-bottom.png) |

Under the 3D view stands the mode - Edit, Play or Pause. The lowest line of the window says what the mouse does right
now. Four buttons in the top right corner hide and show the panels; `F11` leaves the 3D view alone.


![The inspector: the scene's list, a cube's card, the collider set to a sphere, the World tab](images/gif/en/inspector.gif)

*The inspector at work: Scene - a row clicked selects the object; Object - roles, place, size, components; the collider Sphere; World - the world's settings.*

In the Scene list a click on a row selects the object and keeps the list in front (`Ctrl` adds to the selection), a double
click opens its Object card, `F2` or Rename in the row's menu edits the name in the row (`Enter` keeps it, `Esc` leaves it). A row
can be dragged: onto another - the object goes inside it; to a row's edge - beside it; below the rows - to the scene's root; it
stays where it is in the world. Where it may not go (under itself, a sensor not onto a body) the cursor says so. The eye and the
lock switch at a press and leave the selection alone. The mouse in the view neither
selects nor moves a locked object - it comes back by the lock in its row, or by a right click on the row: Unlock, Show object.
On an unlocked one the right click opens the same menu as in the view.

### The mouse in the 3D view

| Action | What it does |
|---|---|
| Left button | select an object; drag from empty space - a box |
| Right button | orbit; a click - the menu; with the button held `W` `A` `S` `D` - fly |
| Middle button | pan |
| Wheel | zoom |
| `F` | frame the selection; `Home` - the whole scene |
| `Shift+F` | follow the selected body: the camera keeps it in the middle while the world plays (turned on in edit - from ▶) |

The mouse layout is chosen in Settings → Controls.

<a id="build"></a>


![The view turned by the right button, moved by the middle one, zoomed by the wheel; F frames the cylinder](images/gif/en/camera.gif)

*The right button turns the view, the middle one moves it, the wheel zooms; a click on the cylinder and `F` - the view on it.*

## 3. Building a scene

### Shapes

<img src="images/ui/icons/shape.png" height="22" alt=""> Shape adds a cube, a sphere, a cylinder, a cone or a plane - in the air over a free spot. Model takes the shape from
a file. An OBJ or STL model comes through File → Import… (Ctrl+I) as a shape of its own - named after the file, at its own
size (a unit of the file is a metre, as 3D programs read OBJ), standing on the floor; a file over 50 units is read in
millimetres (×0.001) and the window says so (an agent or a script: `scene_import {file}`). An OBJ comes with its materials - the
`.mtl` file beside it: each part of the model in its own colour and picture. A picture put on the object itself covers
the model's materials. A whole scene or a robot Import… brings
from glTF (`.gltf`, `.glb`) - nodes, meshes, colours and
animations, URDF - a robot with its joints. Back out - File → Export…: the scene's robot as URDF for ROS and Gazebo
(links, joints with their limits, masses; meshes beside it in a `<name>-meshes` folder), or the whole scene in one file -
«Kinetica Package» (`.kpkg`: the scene, its models, its textures) that Import… opens on any machine.

![The five shapes](images/ui/en/shapes.png)

![A cube drawn with the mouse: its footprint on the floor, its height up, a click; the gizmo's arrow carries it along X](images/gif/en/shapes.gif)

*A shape by mouse: Shape ▾ → Cube → drag the footprint on the floor → lift the height, click → Move → drag the X arrow: the label says how far.*

The Object inspector shows the new shape’s pose, geometry and appearance. Immediately before **Joint** on the toolbar, choose a contact shape under **Collider ▾** or a motion type under **Rigid Body ▾**. Each action adds its own card. The × on that card removes the component.

### Move, rotate, scale

Select an object and a tool on the left. An arrow, an arc or a cube leads along one axis; the small square between the
arrows - across a plane.

| <img src="images/ui/icons/move.png" height="22" alt=""> Move | <img src="images/ui/icons/rotate.png" height="22" alt=""> Rotate | <img src="images/ui/icons/scale.png" height="22" alt=""> Scale |
|---|---|---|
| ![The move gizmo](images/ui/en/gizmo-move.png) | ![The rotate gizmo](images/ui/en/gizmo-rotate.png) | ![The scale gizmo](images/ui/en/gizmo-scale.png) |

- Ruler (`M`), a group of its own under a line, measures and moves nothing: press on a point of an object or the floor, drag to another, let go - the view
  shows the line and its length in metres. The line stays until the next one; Esc or another tool takes it off. As
  code - `view_measure {point, to}`.
- A turn released near a quarter of a revolution completes itself to it.
- The three eyes at the foot of the tools show and hide what stands over the scene: <b>Cards</b> plugins and agents put in
  the frame (a building step, a title, a part's glow), <b>Formulas and labels</b> in the scene itself (formulas, leaders,
  words over the parts) and <b>Editor marks</b> (joints, sensors, lights, cameras, the gizmo, colliders' frames). All three off - a
  clean frame, as a viewer sees it; an agent: `view_show {cards, labels, marks}`.


![The ring turns the cube, the handle stretches it, the ruler measures the floor](images/gif/en/tools.gif)

*Rotate - drag the ring; Scale - drag an axis's handle; Ruler - drag along the floor: the length over the line.*


![The cube carried by the arrow; Undo brings it back, Redo carries it again](images/gif/en/undo.gif)

*Undo and Redo: the arrow carries the cube → Undo - the cube where it was → Redo - there again. Any edit is one undo: from the window, the console, a script or an AI agent.*


![The three eyes of the tools: the card, the label and the editor's marks off one by one, then back](images/gif/en/eyes.gif)

*The three eyes: Cards - the card in the frame goes; Formulas and labels - the label at the joint; Editor marks - the joints and the gizmo; a clean frame - and all back.*

### Roles: what physics knows

Select the wheel you have drawn. Choose **Collider ▾ → Cylinder** for contact along its rim. Under **Rigid Body ▾**, choose whether physics moves the wheel, its motion is prescribed, or it stays fixed. A radio indicator marks the body’s single motion type. **No collider** and **No rigid body** each remove just that component. Undo reverses one choice.

| Role | What it means |
|---|---|
| **<img src="images/ui/icons/rigid.png" height="22" alt=""> Rigid Body** | a body: density or a mass of its own, friction, restitution. The Body field chooses how it moves - see below |
| **<img src="images/ui/icons/collider.png" height="22" alt=""> Collider** | what the body collides with; drawn as a green frame. Auto takes the shape's own form; Convex parts - a model of any shape cut into convex pieces (below); Mesh - the model's own triangles with all their hollows (a track, a terrain, a room) |
| neither | geometry only: it is seen, but physics does not know it |

### Convex parts: a body of any shape

Physics collides fast only what is convex - what a film could be stretched over with no dents. A mug, a ring, a steering
wheel, a bucket are not: Convex Hull would close the mug with a lid, and a ball would lie on top. The tile <b>Convex
parts</b> of the Collider card cuts the model into convex pieces that together keep its form: the mug's hollow stays a
hollow, the ring's hole a hole. Under the tile, two fields: <b>Parts at most</b> (1-64; 32 by default) and
<b>Concavity</b> - how far a piece may stand off the model, in per cent of its size (5 % by default); the card says how
many parts came out. The body may move or stand. An agent: `scene_collider {id, kind: "convex_parts", hulls, concavity}`.


![The mug made solid, the tile Convex parts cuts it into pieces, a ball falls in and lies on the bottom](images/gif/en/convex.gif)

*The mug → Rigid Body and Collider on the toolbar → the tile Convex parts: the green frame of sixteen pieces in the view → a ball over the mug → Play: it falls in and lies on the bottom, not on a lid.*

### Three kinds of body

The Body field of the <img src="images/ui/icons/rigid.png" height="22" alt=""> Rigid Body card:

| Kind | How it behaves | Example |
|---|---|---|
| **Dynamic** | physics moves it: it falls, collides, bounces | a crate, a ball, a robot's link |
| **Kinematic** | it moves as it is set - by its velocity or by a sequence; it pushes others, and nothing pushes it | a conveyor, a door, a lift |
| **Static** | it stands still | a wall, a table |

### Glass and whatever is seen through

The Opacity field of a shape's card: `1` is solid, less is see-through. That is how glass, a screen or a safety guard
is made. It is the look only: physics takes such a shape as any other.

Use **Object → Geometry → Camera ghost** for a guide you want to move in the editor. Camera sensors and both
stereo eyes see the background behind it. It casts no shadow. Any collider stays active.
Leave this unchecked if the robot needs to detect the guide by sight.

### A zone: it notices and does not push

The Zone tick of the <img src="images/ui/icons/collider.png" height="22" alt=""> Collider card makes an area of a shape: bodies pass through it, and it tells who stands inside.
That is how a bin a part is to reach is made, or an area around a robot that nothing may enter.

![The part fell into the zone, the ball missed](images/ui/en/zone.png)

![The basket made a zone, the part falls into it, the ball misses](images/gif/en/zone.gif)

*A click on the basket → the tick zone in the Collider card → Play: the part goes into the basket, the ball falls beside it.*

```python
bin = scene.objects["Bin"]
scene.play()
scene.step(120)
print(bin.inside)        # what stands in the zone now
```

### Who does not collide with whom

A body can be taught not to notice others - by their tags:

```python
cover.tag("cover")
part.ignores = ["cover"]   # the part passes through whatever is tagged "cover"
```

The rule works both ways. The links of one robot do not collide with each other without it.

### Tags

The card of any object has a Tags field - words apart by spaces: `target`, `keep`, `robot-1`. By themselves they do
nothing: scripts and plugins find the object by them.

```python
for target in scene.objects.tagged("target"):
    print(target.name)
```

A tag goes on anything - a shape, a joint, a sensor, a light, a force.

### Lights and cameras

<img src="images/ui/icons/light.png" height="22" alt=""> Light puts a sun, a point light or a spotlight. <img src="images/ui/icons/camera.png" height="22" alt=""> Camera - a free camera or a target camera, which always looks at its
object.

![A sun, a lamp, a spot and a target camera](images/ui/en/lights.png)

![A spot set in three clicks, a push's arrow on the cube, Play throws the cube up](images/gif/en/light-force.gif)

*Light ▾ → Spot: a click - where it stands, a second - its height, a third - where it shines → select the cube → Force ▾ → Push → Play: the cube is thrown up.*

### Forces

<img src="images/ui/icons/force.png" height="22" alt=""> Force ▾ puts what pushes bodies, once or all the time, and a torque that turns a body. There are five kinds.

![The Force menu: push and thrust on a body, blast and pull round a point](images/ui/en/force-menu.png)

| | Once - an impulse | All the time - a force |
|---|---|---|
| **On one body** - an arrow | Push | Thrust |
| **A field around a point** - a sphere | Blast | Pull |

**A torque on a body.** Select a body and press Torque: it turns the body about its own +Y axis wherever on the body
it stands - a ring with an arrow shows which way; the gizmo turns the axis. Its strength is Torque, N·m; the Impulse
mode in the card makes it a single Angular impulse, N·m·s. With no body selected no torque is made: it has nothing to
turn.

**A force on a body.** Select a body with the <img src="images/ui/icons/rigid.png" height="22" alt=""> Rigid Body role and press Push or Thrust. The arrow stands at the body's
centre of mass; the force acts on that body alone and rides on it.

![A push on a cube: the orange point at the end of the arrow](images/ui/en/force-body.png)

- **The orange point at the end of the arrow is the whole vector.** Drag it: where it points the force pushes, and the
  arrow's length is its strength. A metre of arrow is 3 m/s of the body's velocity for a push and 10 m/s² of
  acceleration for a thrust; a thrust up longer than a metre lifts the body.
- **The gizmo moves the start of the arrow.** Off the centre of mass the force turns the body.
- **A push fires once** - when the scene starts or at its own Time, s - and after that its arrow is gone in play until
  the scene is stopped. A thrust acts all the time, and its arrow stays.
- On a shape with no <img src="images/ui/icons/rigid.png" height="22" alt=""> Rigid Body role the arrow is pale and the card says "no physics": give the role and the force is
  live.

**A field.** A Blast and a Pull act on every body whose centre is inside the sphere - light or heavy alike: a blast
gives the bodies a velocity (6 m/s, weaker toward the sphere's edge), a pull an acceleration toward its point
(15 m/s²). The sphere shows on the selected field; the orange point on it is the radius.

![A blast beside a barrel: the sphere shows what it will reach](images/ui/en/force-blast.png)

![Half a second after the start: the barrel is thrown](images/ui/en/force-blast-after.png)

![A blast set by a barrel, Play throws it](images/gif/en/blast.gif)

*A click on the barrel → Force ▾ → Blast: it stands at its side, the sphere showing whom it reaches → Play: the barrel is thrown.*

A Push and a Thrust made with no body selected are fields too: they push everything in their radius one way.

**The force's card** says whose it is: "Body: Cube" or "Field". A force on a body has its strength as Impulse, N s or
Strength, N; a field has Speed, m/s or Acceleration, m/s², and also Radius, Falloff (how the field weakens toward
its edge) and Acts on - only bodies with that tag. The Fire button gives the impulse now, in the running scene.

![The card of a push applied to a cube](images/ui/en/force-card.png)

A robot does not look at a force: it learns of it only through its sensors - the IMU, the encoders, the effort.

```python
push = scene.add_force("directional", "impulse", body=cube)   # a push on a body: an arrow from its centre of mass
boom = scene.add_force("radial", "impulse", at=(0, 0.5, 0), strength=6, radius=3)   # a blast: 6 m/s to all in the radius
boom.fire()                                                    # in the running world, at once
```

### Copies, groups, arrays

| Action | Key |
|---|---|
| Duplicate | `Ctrl+D` |
| Group / Ungroup | `Ctrl+G` / `Ctrl+Shift+G` |
| Hide Selection / Show Hidden Objects | `H` / `Alt+H` |
| Delete | `Delete` |

A shape's copy stands on top of the original; a force's or a sensor's copy stays in the same place on its mount. The
name takes the next free number: «Thrust 1» → «Thrust 2».

A goal's card has «Path: points by clicks»: each click in the view is the next point, at the goal's height over the spot
clicked; Esc ends. The «Loop», «Smooth» and «Face travel» boxes (the goal's front looks along the path, as a car's or a
drone's does) act at once; each click and each box is an undo step. Not only an arm has a goal: a moving body with no joints and a controller component (a drone, a cart) has «Goal - a cube its controller leads the body to» on its card.

Create Array… turns a shape into the template of a row, a grid or a circle of copies - that is how the wall of the
first lesson was made. Convert to Separate Objects in the array's card makes the copies shapes of their own.

<a id="robot"></a>

## 4. Assembling a robot

### Combining tools

Turn on Onto Face, choose a shape, then choose a kind in Joint ▾. Use Joint ▾ alone to connect two existing parts.
These actions cover all five ready-link recipes.

| Link | Shape | Joint |
|---|---|---|
| Rotation | Box | Hinge |
| Linear travel | Box | Slider |
| Wheel | Cylinder | Hinge along the cylinder axis |
| Fixed link | Box | Weld |
| Free rotation | Box | Ball |

Add Mirror for a matching part. To place a force at a specific point, combine Onto Face and Force ▾.
After placing the part, select its body or joint and add a sensor, such as an IMU on the body or an encoder on the hinge.

![A joint put by the plank's edge at the post, Play - the plank swings on it](images/gif/en/joint.gif)

*Joint → over the plank's top edge at the post: the hinge's axis and the swinging ghost → a click → a click on the post → Play: the plank falls and swings like a lid.*

Select two parts and choose a kind in Joint ▾ (or turn Joint on and press `1`-`7`): the joint stands at once where they
meet - the middle of the face they touch by, the axis along its normal - and the ghost moves. `Enter` makes it; a click on
a face, an edge or a corner of either puts it there. The tool takes no third part, will not join two fixed parts or two
joined already and says why, and warns of parts standing apart. An agent does the same: `assembly_joint {a, b, type}`
with no `anchor` and `axis`; the answer says where the joint stands.

After a joint the tool stays on for the next one, as the magnet does; `Esc` leaves it. A part with no physics becomes a
body: a fixed support only as the first part of a new mechanism (a pendulum's beam, an arm's base), a free body when it
is added to parts joined already (a wheel to its hub).

Open “Амортизатор — ползун с пружиной” in Examples. Expand “Груз” and select “Ползун”. Its vertical travel is ±12 cm. Set damping to zero and press Play to compare the oscillation with the original 6 N·s/m.

At the bottom of Joint ▾ are all the selected at once, one undo step. Connect touching puts a joint of the kind ticked
above (★: a hinge) on each pair that touches, where they meet (a wheel's or a ball's on its axis); the part already in a mechanism holds (a wheel hangs on its
hub, not the hub on the wheel). Connect as a chain joins them in the order selected, the first the support. This is
`assembly_connect {ids, type, pattern: touching|chain}`.

Mirror ▾ on the top bar makes mirror images of the selected parts with their joints, those that hold them on the body
too: a hub on its shock with a wheel on its hinge makes the same on the other side, two sides make the back axle. The
plane - Left to right, Front to back or Top to bottom - goes through the centre of what the parts hang on; a wheel's
image turns as a mirror shows, the shocks share the body's weight anew. This is `scene_mirror {ids, normal, point}`.

A joint is drawn the same while it is put, in Edit and in Play: the shape says what it allows. A turn is a ring about its
axis (between limits, an arc with end ticks) with an arrowhead where the angle grows; a travel is a double arrow (between
limits, a span with end bars), a shock's spring beside it; a weld is a small cube. A hinge is a ring, a slider an arrow,
a cylinder joint a ring and an arrow, a ball three rings, a universal two, a planar two arrows and a ring. The range
between limits is filled, a needle in it shows where the freedom is now, a blue wedge where a servo sends it. All joints
have one colour; red is a freedom stopped at its limit, a gap where the solver did not hold the joint, and in Play a whole
joint the engine cannot build: its parts go free. The selected joint shows more: its x, y, z axes (red, green, blue: the
freedoms `rx`, `tx`... are named by them). Lines are two pixels wide on a dark edge, so a joint reads on a part of its
own colour.

### Onto Face

Onto Face is a magnet with no joints: it puts a shape on a body, not on the floor. Two steps: choose the shape in Shape ▾
first, then turn the magnet on and point at any face of any body. The button's arrow (or the keys `1`-`4`) chooses the
place of the face, and the button takes its name: Onto Face - the point under the cursor; Face Centre; On Edge - the edge
nearest the cursor, the point on it under the cursor; In Corner - the nearest corner. On the point and the centre the
shape stands on the anchor along the normal; on an edge its centre is on the edge, its axis along it (a hinge's axis); in
a corner its centre is in the corner (a ball joint's). Edges and corners are found on a box's faces, the centre on a
model's too; a cylinder and a sphere have no such places. The shape's ghost (white) shows where it will stand and the
lines show why: the yellow cross in a ring is the anchor, where a joint would hold it; faint yellow - the other places of
that kind and a line from the cursor to the one taken; the teal triangle is the polygon of the mesh the mouse's ray
crossed, the faint grid of 5 cm is its plane; the green arrow is the shape's axis, the red and blue lines the other two;
the grey arc is the axis's tilt from the vertical. The anchor's coordinates and the tilt are in the status bar. A click
or a drag from the anchor draws the shape in the steps Shape ▾ takes on the floor, only in the face's plane: the base along
the face (a box's opposite corner, a cylinder's or a sphere's radius; a click or the button released - next), then the
height along the normal, a click - done. A second click on the same spot right after the first puts the ready shape of
0.2 m the ghost shows. `Backspace` steps back, `Esc` drops it and the magnet has the mouse again; it stays on, and another
shape chosen in Shape ▾ is the next one. `Esc` with nothing begun leaves. Shape ▾ with no magnet still puts on the floor
and top faces. The shape made is `scene_add {position, size, axis}`; the axis is the one a joint at that place takes, and an
agent or a script gives it as numbers, also as `{anchor, axis}` - standing on the anchor.

The magnet puts a force on a body the same way. Turn Onto Face on and choose a force in Force ▾: a click now puts it at the
place under the cursor, not at the centre of mass. Push and Thrust are that body's own forces at that point, into the face
(`Tab` - out of it); off the centre they turn the body too. Torque turns the body about the face's normal, on an edge about
the edge. Blast and Pull are a field round that point. The ghost is the mark of the very force the click puts; the status
bar says in words what and where ("Push into the face on «Cube 1»") and warns when the body has no physics yet. Every click
is one more force and one undo step; a shape chosen in Shape ▾ gives the magnet shapes again. A force at a place is
`scene_add_force {shape, mode, body, at, axis, strength, radius, space}`: `axis` is where a push goes and what a torque turns
about, in the world; `space` is `local` or `world`. A drag off the face sets the size: for Push and Thrust the arrow stretches along
the normal and the force grows with its length (the status bar gives N s or N); for Blast and Pull it is the field's radius, its
sphere drawn at once. A body's force aimed into the body is drawn outside, its tip at the point it acts on, as on a free-body
diagram; one aimed out of the body starts at the point. The card of a body's force has Direction: With body - the force turns with
the body, as an engine on it; Fixed in world - it keeps the direction it had at Play, as a wind.

While Onto Face is on, Joint and Mirror do not turn it off: they are held with it, as words of one phrase, from narrow to
wide. One button is just its own action: a shape on a face. Onto Face + a kind of Joint ▾ (or the button itself - the kind
ticked in the menu; ★ by the place: a corner a ball, else a hinge) puts the shape on that joint at once: the point on the
face under its centre, a round part's on its axis. The axis is the blue line at the cursor, one of three (the line says «axis 1 of
3», `A` the next): the likeliest by the mechanism comes first - a round part turns on its own axis, a slider travels
along the weight, a hinge next to a hinge is never coaxial with it (a steering knuckle by its wheel turns upright, a shoulder on
its turntable across it). `assembly_joint` with no `axis` takes the same order: its answer's `axes` lists all three. + a plane of Mirror ▾ makes its mirror
pair too, the plane through the centre of what it all hangs on (the body). Any of the seven kinds fits - hinge, slider, ball, weld,
cylinder, universal, planar. Only a shape takes words: while the magnet puts a force, a rope or a spring, Joint and
Mirror are grey. The order of pressing does not matter, the pressed buttons stay pressed, the status line says the phrase («Face centre · Cylinder + hinge + mirror»). All of it is one
undo step: a `scene_batch` of `scene_add`, `assembly_joint` and `scene_mirror`. The same button again lets its word go,
`Esc` turns the magnet off and lets them all go.

At the bottom of Force ▾ are Rope and Spring: they tie two points. Choosing one turns the magnet on. Press on a body's face,
drag to a support - another body's face or the air - and release: the ghost follows the mouse (a rope straight, a spring
coiled), the status bar gives the length and what holds the other end. In the air, on the floor or on a still obstacle the
world holds that end. Of two bodies the lower one hangs: a shape with no physics becomes a body, the upper one fixed,
whichever way you dragged. A rope keeps the points no further apart than its length and goes slack nearer; a spring pulls
them to its rest length, by default stiff enough for the body to bob on it at 1.5 Hz. The joint's card has Length, and for
a spring Stiffness and Damping; in Play, the length and the tension. It is `assembly_joint {a, b, type: rope|spring,
anchor, to, length, stiffness, damping}`.

### The next step

When you have made a shape - with Shape ▾, Onto Face or the menu - the editor guesses what you will most likely do next
and writes it over the shape: «Tab - make it a body» while the shape does not move yet. Beside it, how often the rule
met the step made in the edit journal («done so 29 % of the time»); under it, and as dots in the view, what Play would do
in its first second if you agree: «falls 90 cm», «slides», «stays where it is». The forecast is computed on a copy of the
scene; the scene itself does not change. Tab in the view takes the step - one line of the journal and one undo step; any
other edit or Play takes the hint away. The guess is the operation `scene_suggest {id}`, the forecast `sim_preview {ops,
ids}`: an agent gets the same ready calls and the same forecast, and `tools/suggest_eval.py` measures the shares again on
the journal.

### The trace of an edit

After every edit the editor briefly lights up what it changed beyond what you asked for, with one word: a link that went
along with a moved base is «carried along»; shapes a joint made bodies are «made a body» or «made a body, fixed». The
glow fades in a second and a half. A refusal stands in red words at the object it is about until the next edit. Who
edited does not matter - a button, the console or an agent: the window compares the scene before and after the call.
Undo and opening a file light nothing.

### Joints and actuators

A joint is an object of the scene with a card of its own: the axis and the anchor, the limit, the spring, the actuator.
A position servo is a command: it leads the joint to its target at a real servo's speed. **Spring** is no command but a
part, as a shock absorber's: stiffness, damping and the rest point where it is unloaded; at Play it holds the weight at
once. A shock absorber from **Joint ▾** sets its rest by the sag under the weight, so the body stands where it is drawn.

![The card of the UR5e's shoulder hinge](images/ui/en/joint.png)

The card shows the angle, the target and the torque after <img src="images/ui/icons/play.png" height="22" alt=""> Play: in Edit there are no motors.

### Sensors

Select a body or a joint and press <img src="images/ui/icons/sensor.png" height="22" alt=""> Add sensor. An item starts with what the sensor
measures: «Tilt and turn — IMU», «Distance to an obstacle — Sonar», «What is around — Lidar», «Feel a press — Touch»; on a
joint «Joint angle — Encoder», «Measure force and torque in a joint», «Measure how hard the motor pulls». While the cursor is on an item, the view shows where
the sensor will sit (a dot) and which way it will look (a ray).

![The Add sensor menu](images/ui/en/sensor-menu.png)

A sensor has a datasheet: a model from the table and its numbers - range, beam angle, accuracy, noise.

![A sonar on a cart and its datasheet](images/ui/en/sensors.png)

**Lidar** - one sensor whose rays are set by its numbers: Horizontal rays and Horizontal field, the same vertically.
One ray is a range finder; 360 rays over 360° - a ring around the robot; layers over 180° - a sphere; an 8 x 8 grid
in a narrow field - a flashlight. Each ray sees a surface at any angle, unlike a sonar, which a slanted wall does not
answer. On a side face its ring lies level; in play the rays reach what they hit.

With no body selected every item of the menu is grey, and its first line says why: «Select one body…».

**A datasheet is the stages of a real chip.** Each number of a datasheet switches on its stage: noise, zero offset,
sensitivity error, the axes' cross-axis sensitivity (`cross_axis_pct`), the filter, the latency (`latency_ms`), the range
and the word. No number - no stage. A lidar's noise grows with the range: Precision (3σ) in millimetres plus Plus of the
range (3σ) in percent, as the TFmini and RPLIDAR datasheets state it.

**Magnetometer** - part of the IMU, as in the 9-axis ICM-20948: its row of the table has Magnetometer: rate,
and the IMU then reads `mag` too - the Earth's field in its axes, in tesla. The scene has one field, about Kyiv's: 20 µT
toward magnetic north (+x) and 46 µT down. A 6-axis chip (MPU-6050) has the magnetometer's rate 0 - none.

**Barometer** - Height by pressure: it lies on top of a body and reads the air pressure of its height in the standard
atmosphere (sea level at the scene's floor, about −12 Pa a metre). Models MS5611, BMP388, DPS310: noise, absolute
accuracy, range and rate from their datasheets.

**GNSS** - Where on Earth: a receiver on top of a body gives its fix - latitude, longitude, height and speed. The scene is
a patch of the Earth by Kyiv: x to the north, z to the east, the floor at sea level. Before its first fix (a cold start,
about 25 s) it honestly reads nothing; its error of metres wanders slowly, as a real receiver's does. Models NEO-M8N,
NEO-M9N, ZED-F9P and ZED-F9P RTK (centimetres) from the u-blox datasheets.

**Stereo camera** - two lenses on one baseline: put on a face of a body or free where you look («+ Camera» in the Stereo panel, the
Add sensor menu). The depth is the camera's own property: its inspector card has the box «Depth in the «Stereo» panel» (on at once).
View → Stereo shows a row for every camera with that box on - its left and right pictures and the depth found from them as a heat map;
a camera without it has no row and no depth is computed. «Save the frame…» in the panel writes the camera's left and right pictures as PNG, and the status line says its focal length and baseline. Who computes the depth - an algorithm or a neural network - is chosen at the panel's top.

> A robot's control reads only such sensors - with noise, quantisation and delay, as a real device has.

<a id="run"></a>

## 5. Running and watching

### Play, Pause, Stop

| Button | Key | What it does |
|---|---|---|
| <img src="images/ui/icons/play.png" height="22" alt=""> Play | `Space` | builds a live world from the scene and starts physics |
| <img src="images/ui/icons/pause.png" height="22" alt=""> Pause | | stops time; Step in the Simulation menu moves the world one frame |
| <img src="images/ui/icons/stop.png" height="22" alt=""> Stop | `Shift+Space` | brings the scene back as it was before <img src="images/ui/icons/play.png" height="22" alt=""> Play |

After <img src="images/ui/icons/play.png" height="22" alt=""> Play the view has a frame around it. Keep Simulated Poses (`K`) carries the bodies' poses from the simulation
into the scene.

![The window on pause](images/ui/en/first-6-pause.png)

![The UR5e arm at play: keys lead the target, the arm follows, space closes the gripper](images/gif/en/robot.gif)

*A robot at play: the UR5e example → Play → D, W, F, A lead the gripper's target, the arm follows by inverse kinematics → space closes the gripper.*

![A cube made Solid, Play - it falls, the frame green; Stop - the cube in the air again](images/gif/en/play.gif)

*A cube in the air → Rigid Body and Collider on the toolbar → Play: it falls, the view's frame and the toolbar green → Stop: the cube where it stood.*

### Node editor

Press **Ctrl+Alt+G** to open the graph. Scroll to zoom around the pointer. Select a node and press **F** to frame it. Use **Show all** to return to the full graph.

Under **Scene → Graph scripts**, click a file to frame its node. Double-click or press Enter to open it. Both icons reflect your selected code editor.

**Assembly code** shows the API calls for the graph. Choose **Code · Python** and double-click the node to edit its calculation. Review the file before allowing Python to run.

### Plots

Plots (`F9`, the «Plots» button at the top right) - all that changes over time: the scene's energy, the selected
object's height and speed, the plugins' lines (the Brain's training). On the left - «What to show»,
on the right - the plots, under them - the bar with the layouts and the buttons.

| I want to | How |
|---|---|
| keep only the plots I need | on the left, in «What to show», untick the others; a section's tick («Scene», a plugin) is all its plots |
| find a plot | the «Find a plot…» line over the list keeps the plots whose name has those letters |
| zoom the time | the mouse wheel over a plot, away - closer, towards you - farther; every plot of the same axis zooms with it, so one moment stands above another |
| zoom the values | Shift + the wheel over a plot - only this plot, in height |
| move a zoomed plot | hold the left button on the plot and drag |
| **get the whole plot back** | **↺** in the plot's top right corner (there while it is zoomed) or right click → «Whole plot (↺)»; the plot then follows live again |
| **get everything back as it was** | when the view is not the plain one, the bar under the plots says in yellow what is changed («zoomed · plots hidden: 2»), and beside it **«Reset view»**: all plots, not zoomed, live |
| save a view and come back to it | the ▤ button («Layout») left of the find line → «Save as…»; later the same menu - by its name; «Delete» - remove it |
| one plot large | a double click on the plot (not on its legend); all back - another double click or «◂ All plots» |
| hide one line | a click on its name in the legend; a double click - only it |
| the plots the window's whole width | ⇔ on the bar under the plots (or «View → Full-width bottom panel») |
| the plots taller | drag up the `……` strip between the 3D view and the plots |
| the plots in a window of their own, on a second screen | a double click on the «Plots» title; back - a double click on its window's title |
| one under another / every line 0 to 1 | «Stacked» / «Normalize» on the bar; «Overlay» - back |
| add a quantity | «More Channels…» or right click → «Add Channel…» |
| save the numbers | «Save the CSV» - the plots' lines to a file |

A plugin's plots are always here, not in its panel: the plugin's panel has a «Plots ▸» button that opens this tab.

![Plots of the scene's energy and of the ball](images/ui/en/graphs.png)

![Plots: channels picked with a click, the curves grow while it plays](images/gif/en/plots.gif)

*Plots at work: pick the channels → Play - the curves grow with the scene.*

### The Laboratory

Laboratory (`F8`) shows what the engine computes right in the view: contact points, normals, forces, penetration, the
colliders of all bodies. A click on a contact point or a body opens a card with its numbers.

![The Laboratory panel](images/ui/en/laboratory.png)

![The Laboratory: the tick Center of mass marks every body](images/gif/en/laboratory.gif)

*Laboratory → Center of mass: a mark on each of the arm's links → the tick off.*

### Performance

The plate (`F3`) writes frames per second, the time of a frame and of a physics step, and the scene's speed against
real time.

![The performance plate](images/ui/en/hud.png)

### Pictures and the view's quality

The «Render ▾» button after Undo and Redo on the toolbar shows the current viewport mode. «Quick», the default, shows a cube with flat colors on each face. «Beautiful» shows the same cube with an edge highlight and a contact shadow. Below, under «For output», are the traced picture and the animation. «Beautiful» is how the live view is drawn: «beautiful» passes the same frames through a chain of shaders (shade in
the creases, a glow round highlights, smooth edges) for a few milliseconds of the card; a camera's picture does not change. «Wireframe» (`Alt+Z`) draws only the bodies' edges, no fill: what is inside the body and behind it shows, as Wireframe in
Blender and 3ds Max. A box gets its twelve edges, not the diagonals of its triangles; a sphere its whole mesh. `Alt+Z` again
brings the previous mode back.

File → Screenshot keeps three kinds of one picture: «View as on screen» (`Ctrl+P`: with marks and the gizmo), «View without marks»
(without the editor's marks, the gizmo and plates; the floor grid stays) and «Whole window» (panels too). The picture is taken the moment the item is chosen and the file name is asked after: a running scene does not move on meanwhile. Render ▾ → For output → Traced
picture… asks the width (1280, 1920 or 3840 px) and the quality (8, 32 or 128 rays a pixel) and draws the view by tracing rays: soft
shadows, reflections in lenses and on polished parts. It takes seconds to minutes a picture: the window does not wait, and the status
line says when it is done.

Render ▾ → For output → Animation… renders the active sequence frame by frame into files `frame_0001.png`, `frame_0002.png` and on in a folder you choose: lossless pictures, and any program makes the video of them. A crash loses one frame, not the whole clip. The window asks the folder, the method - «By rays» (exact, seconds to minutes a frame) or «As in the window» (fast, at the view's size) -, the width and quality, frames per second, and «Do not redo the frames already in the folder» (to go on after a break). Then a window shows the frame number, the time left and «Cancel»: while it is open the scene cannot be edited, and when it ends the scene is as it was. What is filmed is the view you have now: to have the frames come from a scene camera, look through it («Looking through»).

<a id="anim"></a>

## 6. Animation: the Sequencer

Three actions:

1. Select an object and press Key (`I`) - the sequence remembers where it stands at the playhead's moment.
2. Move the playhead and put the object elsewhere.
3. Press Key again - between the keys the object travels by itself.

Without Auto Key the order is: the playhead first, then the move, then Key - a key holds the pose the object has when it is put, and a seek puts the object back on its track. With ◈ Auto Key the order is shorter: switch it on, set the playhead and just move or turn the object - its key is put by itself (a sequence is made when there is none), and the move and its key are one undo step. The button is off by default.

![A cube travels between its keys](images/ui/en/sequencer.png)

![The Sequencer: tracks, keys, curves](images/gif/en/sequencer.gif)

*The Sequencer: the objects' tracks, keys on the scale, curves between them.*

![The cube's keys at 0 and 2 s, the playhead dragged back and forth - the cube follows its track; Preview plays it](images/gif/en/keys.gif)

*◆ Key at 0 s → the playhead to 2 s → the arrow carries the cube → ◆ Key → drag the playhead back and forth: the cube follows its track → ▶ Preview.*

The object's track and its keys - the diamonds on the time scale:

![The Sequencer panel](images/ui/en/sequencer-panel.png)

<img src="images/ui/icons/record.png" height="22" alt=""> Record (`Ctrl+R`) plays the scene and records the bodies' motion as a new sequence. The tracks of the sequence that played during the recording - a camera's keys, a light's - come along into the take: whether the camera or the physics comes first does not matter. Loop repeats the sequence.

**Playback time and the take's window.** The To field at the right of the panel is where the animation and the take end. Play without a take does not stop there: physics is not the animation, the world goes on until it is stopped, and the keys past the last one hold their pose (with Loop - repeat from the start). The From field sets where a take starts: before it the world runs and nothing is recorded, so memory goes to the part you need only. At To the take closes, the scene pauses and ▶ watches the physics on without recording; the take comes into the Sequencer with ■ Stop - a new sequence, its keys at their seconds. Both ends are grey flags on the time scale: drag them with the mouse; they never pass each other. A new scene starts with the range 0-10 s. "No end" (0): a take with no To ends by itself after two minutes.

**Closer.** Curves show one track: its place or turn along x, y, z over time; a key's dot is dragged up and down (its value) or sideways (its time). A key clicked shows its Bezier handles - the curve's slope through the key: drag a handle up or down, the other turns with it, the curve stays smooth and the segments on both sides become smooth. The place has handles; the turn has none. The gestures are the 3D view's: the wheel zooms the time about the mouse, Shift+wheel the values, the middle button moves the view, F shows the whole. The time's zoom is one for the curves and the tracks; on the tracks the wheel over the ruler, or Ctrl+wheel, zooms the time, and the plain wheel scrolls the rows.

<a id="world"></a>

## 7. The world

The World tab holds the settings of the whole scene.

| Section | What is inside |
|---|---|
| Gravity | gravitational acceleration; the buttons Earth, Moon, Zero Gravity |
| Rigid Body Contacts | substeps per frame, contact stiffness and damping, continuous collision detection |
| Joints | stiffness and damping |
| Sleeping and Damping, World Size | folded, a click opens them |

Reset Physics brings the defaults back. The picture of the tab is [in the chapter about the window](#map).


![The World tab: the Moon's gravity - the ball falls slowly](images/gif/en/world.gif)

*The World tab → Moon: gravity six times weaker → Play: the ball falls slowly → Earth.*

<a id="more"></a>

## 8. Faster and deeper

### AI assistants: Claude, ChatGPT and Codex

Kinetica is a tool for AI. <b>File → Connect AI assistants…</b> finds the Claude app, Claude Code, ChatGPT and Codex on
this computer and connects Kinetica to each with one button. Restart the assistant and ask in its chat: "build a car with
a lidar and check that it drives around a wall", "explain this pendulum with formulas". The assistant builds, runs and
measures the robot in your window: you see each of its steps, and each step is one undo and a line of the journal, so
any of its edits can be taken back. Disconnect takes Kinetica out of the assistant; the rest of its settings stay.


![The Connect AI assistants window: Claude not connected, Connect - connected, restart Claude](images/gif/en/assistants.gif)

*File → Connect AI assistants… → Claude not connected → Connect → connected: the window asks to restart Claude.*

### Find Command

`Ctrl+K` searches all the commands of the window. Type a part of a name - "group", "collider", "save" - and press
`Enter`. When you do not remember where a button is, start here.

![Command search](images/ui/en/search.png)

![Ctrl+K: a few letters - the command found, Enter runs it](images/gif/en/search.gif)

*`Ctrl+K` → «labora» → Laboratory on the first row → `Enter`: its panel open.*

### The API console

Every action of the window is an operation, and the console writes it as a line of Python. The line can be copied
into a script, and your own can be typed into the field below.

![The API console](images/ui/en/console.png)

![The API console: a line of Python calls an operation, its answer shown at once](images/gif/en/console.gif)

*The console: every action of the window stands as a line of Python; a line of your own below does the same.*

### Terminal

The «Terminal» tab beside the console is a shell on Linux and macOS (not on Windows yet). It knows its window: `python3` with
`import kinetica`, the `tools/ke_editor.py` client and an agent started in it work with this editor with nothing to set up -
the window's port is already in `KE_EDITOR_PORT`. It opens where the editor was started from, as an IDE's terminal opens in
its project; with the editor started from a menu - in the open scene's folder. While the terminal has the keyboard the window's keys (Space - Play) stay
out; the wheel scrolls back to lines gone off the top, Ctrl+Shift+V pastes. When the shell ends, Enter starts a new one.

### Scripts

File → Run Script… runs a Python file that builds or changes the scene; everything it did is one undo step. Here
`examples/scripts/ur5e_cubes.py` stacked a pyramid of cubes beside the arm. In detail - [scripts.md](scripts.md) (in
Russian).

![A pyramid built by a script](images/ui/en/script.png)

### Plugins

A plugin gives the editor a new skill. The Plugins menu makes a plugin from a template, adds a folder of plugins and
restarts them; the plugins' commands stand here too. In detail - [plugins.md](plugins.md) (in Russian).

<b>Kinetica Replay</b> (the plugin `replay`) plays a session of work back - yours, a script's or an AI agent's - as a film
of its building: the first scene, then every step in turn with a card, the part lit and the camera flying to it, and
where the session pressed Play the scene plays. The sessions come from the window's journal, the example films from
`examples/films`.

![The Plugins menu](images/ui/en/plugins-menu.png)

### Examples

Examples opens the gallery of scenes: a click on a picture opens the scene, and it can be changed and saved.

![The gallery of examples](images/ui/en/gallery.png)

![The gallery of examples: a click on a picture opens the scene](images/gif/en/examples.gif)

*Examples → a click on a picture - the scene open, to change and to save.*

### Language and settings

Settings → Language switches the window between Russian and English. The mouse scheme and Software Rendering
(requires a restart) are there too. «Agent manages the editor» plate - the orange plate over the view, the console and «[AGENT]» in the title
while an agent or a script drives the editor through the API; to record the screen, turn it off - the warning will not show either.

![The window in Russian](images/ui/en/language.png)

![Settings → Language: Русский or English](images/gif/en/language.gif)

*Settings → Language → Русский or English: the window is translated at once, no restart.*

<a id="keys"></a>

## Cheat sheet of keys

| What | Key | | What | Key |
|---|---|---|---|---|
| <img src="images/ui/icons/play.png" height="22" alt=""> Play | `Space` | | <img src="images/ui/icons/undo.png" height="22" alt=""> Undo | `Ctrl+Z` |
| <img src="images/ui/icons/stop.png" height="22" alt=""> Stop | `Shift+Space` | | <img src="images/ui/icons/redo.png" height="22" alt=""> Redo | `Ctrl+Shift+Z` |
| <img src="images/ui/icons/record.png" height="22" alt=""> Record | `Ctrl+R` | | Duplicate | `Ctrl+D` |
| Keep Simulated Poses | `K` | | Group | `Ctrl+G` |
| Find Command | `Ctrl+K` | | Delete | `Delete` |
| Frame Selection | `F` | | Hide / Show Hidden | `H` / `Alt+H` |
| Entire Scene | `Home` | | Select All | `Ctrl+A` |
| Follow Selected | `Shift+F` | | Make Parent / Clear Parent | `P` / `Shift+P` |
| A Sequencer key | `I` | | New scene | `Ctrl+N` |
| Plots | `F9` | | Open / Save | `Ctrl+O` / `Ctrl+S` |
| Laboratory | `F8` | | 3D View Only | `F11` |
| Performance | `F3` | | <img src="images/ui/icons/stop.png" height="22" alt=""> Stop / Deselect | `Esc` |
| Wireframe | `Alt+Z` | | | |

Every key and the mouse — the «Help → Keys» window (`?`): it reads them from the editor's commands by itself, by menu, with a search.

## When something goes wrong

| What you see | Why, and what to do |
|---|---|
| An object does not fall | it has no <img src="images/ui/icons/rigid.png" height="22" alt=""> Rigid Body role - or its Body field is not Dynamic |
| A body falls through another | one of them has no <img src="images/ui/icons/collider.png" height="22" alt=""> Collider role |
| After <img src="images/ui/icons/stop.png" height="22" alt=""> Stop everything came back | it is meant to. To keep it, press Keep Simulated Poses (`K`) on pause |
| You lost an object from view | `F` - to the selection, `Home` - the whole scene |
| You did the wrong thing | `Ctrl+Z`. Any edit is undone |
| You do not remember where a button is | `Ctrl+K` and the first letters of its name |

## Retaking the pictures

```sh
python3 tools/ui_guide_shots.py              # every picture, both languages, into docs/images/ui/<ru|en>/
python3 tools/ui_guide_shots.py en magnet    # one language, only the named groups
python3 tools/ui_guide_icons.py --write     # the window's icons beside the buttons' names in the guide's text
```

The script starts the editor without showing a window, does every function by its operation and photographs the
window with the `view_screenshot` operation. When the window changes, the pictures are retaken by one command.

The film at the head of the guide is the scene of the plugin `showcase` from the kinetica-plugins repository: its
panel «Витрина» has «Собрать сцену» (the arm, the chessboard, the pendulum, the tower, formulas, textures, lights, a
keyed camera), then ▶. It is shot the same way, a frame at a time: `python3 tools/showcase_film.py --plugins ../kinetica-plugins`
presses those two buttons, steps the simulation a frame and saves each - through the scene's camera (`view_through`,
`view_screenshot {clean, marks: false}`) and as the editor's window -, then cuts the video and the GIF with ffmpeg into
`build/showcase/`. Nothing is done to the picture; at the end the camera draws back out of the view to the whole window.
