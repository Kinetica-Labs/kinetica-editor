"""Resolve assembly parts from the existing scene relations, then space links in world metres."""
from collections import defaultdict, deque
import math


def _walk(graph, seeds):
    seen = set(seeds)
    queue = deque(sorted(seen))
    while queue:
        for item in graph.get(queue.popleft(), ()):
            if item not in seen:
                seen.add(item)
                queue.append(item)
    return seen


def _links(relations):
    ends = defaultdict(dict)
    for edge in relations:
        if edge["kind"] in ("link.a", "link.b"):
            ends[edge["from"]][edge["kind"]] = edge["to"]
    links = defaultdict(set)
    for pair in ends.values():
        a, b = pair.get("link.a"), pair.get("link.b")
        if a and b and a != b:  # the world must not connect every fixed machine
            links[a].add(b)
            links[b].add(a)
    return links, ends


def _parts(objects, relations, selection, meshes):
    """One mechanism by default, one selected branch of the hierarchy or a manual set."""
    links, ends = _links(relations)
    parent = {o["id"]: o["parent"] for o in objects if o.get("parent")}
    groups = {o["id"] for o in objects if o["kind"] == "group"}
    children = defaultdict(set)
    for child, owner in parent.items():
        children[owner].add(child)

    roots = set(selection)
    if not roots:
        if not links:
            raise ValueError("Выберите группу или несколько деталей.")
        roots = _walk(links, [min(links)])
        if roots != set(links):
            raise ValueError("В сцене несколько механизмов. Выберите звено нужного робота.")
    elif len(roots) == 1:
        item = next(iter(roots))
        # A pick on a decorative mesh, sensor or joint identifies its mechanism.
        while item not in links and item not in groups and item not in ends and item in parent:
            item = parent[item]
        if item in ends:
            item = ends[item].get("link.a")
        if item in links:
            roots = _walk(links, [item])
        elif item in groups:
            roots = {item}

    # A group is a container. A linked body owns its visual descendants up to the next link.
    candidates = _walk(children, roots)
    units = defaultdict(list)
    for item in sorted(candidates & meshes.keys()):
        owner = item
        while owner not in roots and owner not in links and owner in parent and parent[owner] not in groups:
            owner = parent[owner]
        if owner in roots or owner in links or owner in meshes:
            units[owner].append(item)
    return units, links


def _box(rows):
    low = [min(r["position"][i] - 0.5 * r["size"][i] for r in rows) for i in range(3)]
    high = [max(r["position"][i] + 0.5 * r["size"][i] for r in rows) for i in range(3)]
    return [(a + b) * 0.5 for a, b in zip(low, high)], [b - a for a, b in zip(low, high)]


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _axes(eye, target):
    """Horizontal and vertical screen directions of the editor's orbit camera."""
    x, y, z = [a - b for a, b in zip(eye, target)]
    radius = math.hypot(x, y, z) or 1
    flat = math.hypot(x, z)
    if flat < 1e-8:
        return (1, 0, 0), (0, 0, -1)
    return (z / flat, 0, -x / flat), (-x * y / flat / radius, flat / radius, -z * y / flat / radius)


def layout(objects, relations, selection, rows, spread=1.0, axes=((1, 0, 0), (0, 1, 0))):
    """Return absolute preview offsets. No edits and no accumulation on repeated calls."""
    meshes = {row["id"]: row for row in rows}
    units, links = _parts(objects, relations, selection, meshes)
    visible = {key: [meshes[i] for i in ids if meshes[i]["opacity"] > 0] for key, ids in units.items()}
    boxes = {key: _box(parts) for key, parts in visible.items() if parts}
    if len(boxes) < 2:
        raise ValueError("Нужны хотя бы две видимые детали. Выберите группу или звено робота.")

    def priority(key):
        fixed = any(meshes[i]["fixed"] for i in units[key])
        return fixed, len(links.get(key, ())), math.prod(boxes[key][1]), -key

    # Prefer the grounded base. Free robots spread around their most connected link.
    base = max(boxes, key=priority)
    _, size = _box([part for parts in visible.values() for part in parts])
    gap = 0.075 * max(max(size), 1e-5)
    offsets = {base: [0.0, 0.0, 0.0]}
    queue = deque([base])
    floor = min(c[1] - 0.5 * s[1] for c, s in boxes.values())
    half = {key: [0.5 * _dot(extent, list(map(abs, axis))) for axis in axes]
            for key, (_, extent) in boxes.items()}

    def separate(key, shift, anchor):
        # Broadside clearance in the user's current view. For large assemblies keep
        # this local to a joint, rather than comparing every part to every other part.
        center, extent = boxes[key]
        near = offsets if len(boxes) <= 128 else [anchor]
        for other in near:
            delta = [center[i] + shift[i] - boxes[other][0][i] - offsets[other][i] for i in range(3)]
            dx, dy = [_dot(delta, axis) for axis in axes]
            x, y = [a + b + gap * 0.65 for a, b in zip(half[key], half[other])]
            if abs(dx) >= x or abs(dy) >= y:
                continue
            horizontal = math.copysign(x, dx) - dx
            vertical = math.copysign(y, dy) - dy
            if (abs(vertical) < abs(horizontal)
                    and center[1] + shift[1] + vertical * axes[1][1] >= floor + 0.5 * extent[1]):
                shift = [s + vertical * d for s, d in zip(shift, axes[1])]
            else:
                shift = [s + horizontal * d for s, d in zip(shift, axes[0])]
        return shift

    def place(key, anchor):
        center, extent = boxes[key]
        delta = [x - y for x, y in zip(center, boxes[anchor][0])]
        distance = math.hypot(*delta)
        if distance < gap * 0.001:  # concentric parts need distinct, repeatable directions
            angle = len(offsets) * math.pi * (3 - math.sqrt(5))
            delta = [math.cos(angle), 0, math.sin(angle)]
            step = gap + 0.5 * (max(extent) + max(boxes[anchor][1]))
        else:
            step = (0.4 * distance + gap) / distance
        shift = [x + d * step for x, d in zip(offsets[anchor], delta)]
        shift[1] = max(shift[1], floor + extent[1] / 2 - center[1])
        offsets[key] = separate(key, shift, anchor)
        queue.append(key)

    # A breadth-first tree gives each part one displacement, including in closed linkages.
    for seed in [base] + sorted(boxes):
        if seed not in offsets:
            place(seed, base)
        while queue:
            anchor = queue.popleft()
            for key in sorted(links.get(anchor, ())):
                if key in boxes and key not in offsets:
                    place(key, anchor)

    result = []
    for key, by in offsets.items():
        # Keep the original bottom plane, even when the user asks for more separation.
        vertical = max(spread * by[1], floor + boxes[key][1][1] / 2 - boxes[key][0][1])
        for item in units[key]:
            result.append({"id": item, "by": [spread * by[0], vertical, spread * by[2]]})
    return result, len(offsets)
