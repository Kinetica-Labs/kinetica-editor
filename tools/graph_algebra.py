"""Audit the topology of a Kinetica signal graph without running scene code."""
import argparse
import json
from collections import defaultdict
from dataclasses import dataclass
from itertools import combinations
from pathlib import Path


@dataclass
class Graph:
    # The key is the original wire identity, even after a change of view.
    nodes: set
    edges: dict

    @classmethod
    def read(cls, document):
        nodes = {}
        for n in document["nodes"]:
            if n["type"] == "group":
                continue
            if type(n["id"]) is not int or n["id"] in nodes:
                raise ValueError("expected unique integer node IDs")
            nodes[n["id"]] = n
        edges, occupied = {}, set()
        for w in document["wires"]:
            a, b = w["from"], w["to"]
            i, j = w["out"], w["in"]
            if any(type(x) is not int for x in (a, b, i, j)) or a == b or a not in nodes or b not in nodes:
                raise ValueError(f"expected two distinct leaf nodes on wire {w}")
            if not (0 <= i < len(nodes[a]["outputs"]) and 0 <= j < len(nodes[b]["inputs"])):
                raise ValueError(f"unknown port on wire {w}")
            if (b, j) in occupied:
                raise ValueError(f"multiple writers at input {(b, j)}")
            occupied.add((b, j))
            edges[a, i, b, j] = (a, b)
        return cls(set(nodes), edges)

    def project(self, owner):
        """Contract internal wires to identities. Keep parallel boundary wires distinct."""
        if not owner.keys() <= self.nodes:
            raise ValueError("unknown group member")
        visible = {n: owner.get(n, n) for n in self.nodes}
        return Graph(set(visible.values()), {
            key: (visible[a], visible[b]) for key, (a, b) in self.edges.items()
            if visible[a] != visible[b]
        })

    def project_path(self, owner, start, wires):
        """Map a path to its visible start and wire sequence, including the empty path."""
        here = start
        if here not in self.nodes:
            raise ValueError("unknown starting node")
        result = []
        for key in wires:
            a, b = self.edges[key]
            if a != here:
                raise ValueError("discontinuous path")
            if owner.get(a, a) != owner.get(b, b):
                result.append(key)
            here = b
        return owner.get(start, start), tuple(result)

    def ranks(self):
        """Free ranks of the undirected connected components, including isolated nodes."""
        adjacent = defaultdict(list)
        for a, b in self.edges.values():
            adjacent[a].append(b)
            adjacent[b].append(a)
        remaining = set(self.nodes)
        result = []
        while remaining:
            pending = [remaining.pop()]
            vertices = degree = 0
            while pending:
                node = pending.pop()
                vertices += 1
                degree += len(adjacent[node])
                for neighbour in adjacent[node]:
                    if neighbour in remaining:
                        remaining.remove(neighbour)
                        pending.append(neighbour)
            result.append(degree // 2 - vertices + 1)
        return sorted(result, reverse=True)

    def false_turns(self, members):
        """Boundary wire pairs that cannot be joined by any directed path inside the group."""
        inside = defaultdict(set)
        entering, leaving = {}, {}
        for key, (a, b) in self.edges.items():
            if a in members and b in members:
                inside[a].add(b)
            elif b in members:
                entering[key] = b
            elif a in members:
                leaving[key] = a
        for incoming, start in entering.items():
            seen, pending = {start}, [start]
            while pending:
                for node in inside[pending.pop()] - seen:
                    seen.add(node)
                    pending.append(node)
            for outgoing, end in leaving.items():
                if end not in seen:
                    yield incoming, outgoing

    def summary(self):
        return dict(nodes=len(self.nodes), wires=len(self.edges), component_ranks=self.ranks())

    def pair_audit(self):
        """Screen every two-node fold for impossible boundary transitions."""
        adjacent = {frozenset(pair) for pair in self.edges.values()}
        flagged, linked = [], []
        for a, b in combinations(sorted(self.nodes), 2):
            if next(self.false_turns({a, b}), None) is not None:
                flagged.append((a, b))
                if frozenset((a, b)) in adjacent:
                    linked.append((a, b))
        n = len(self.nodes)
        return dict(total=n*(n-1)//2, flagged=len(flagged), adjacent=len(adjacent),
                    flagged_adjacent=linked)


def audit(graph, groups):
    owners, gaps = {}, {}
    for index, group in enumerate(groups, 1):
        label = f"G{index}"
        if not group or len(set(group)) != len(group) or owners.keys() & set(group):
            raise ValueError("each group needs distinct, unassigned members")
        owners.update(dict.fromkeys(group, label))
        gaps[label] = list(graph.false_turns(set(group)))
    return dict(expanded=graph.summary(), visible=graph.project(owners).summary(),
                disconnected_wire_pairs=gaps)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("graph", type=Path, help="Saved .kscene.graph.json, ignoring layout")
    parser.add_argument("--fold", action="append", default=[], help="Comma-separated leaf IDs per group")
    parser.add_argument("--pairs", action="store_true", help="Check every pair of original nodes (small graphs)")
    args = parser.parse_args()
    try:
        graph = Graph.read(json.loads(args.graph.read_text(encoding="utf-8")))
        result = audit(graph, [list(map(int, g.split(","))) for g in args.fold])
        if args.pairs:
            result["pairs"] = graph.pair_audit()
        print(json.dumps(result, indent=2))
    except (OSError, KeyError, ValueError, TypeError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
