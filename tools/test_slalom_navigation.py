"""Exercise the slalom's actual Python nodes without a window or a physics oracle."""
import json
import math
from graphlib import TopologicalSorter
from pathlib import Path
import runpy
import unittest

from graph_algebra import Graph, audit


SCENE = Path(__file__).resolve().parents[1] / "examples/scenes/two_wheels_challenge.kscene.graph"
DT = 1 / 60
ORIGIN = (0., .3, 0.)
UPRIGHT = (1., 0., 0., 0.)


def scan(stamp, *ranges):
    return {"sample_ns": stamp, "ranges": ranges}


class SlalomNavigation(unittest.TestCase):
    def setUp(self):
        self.module = runpy.run_path(str(SCENE / "navigate.py"))
        self.nav = self.module["Navigator"]()

    def tick(self, x, z, stamp, fix=ORIGIN, attitude=UPRIGHT):
        return self.nav.step(fix, (x, 1.12, z), scan(stamp), attitude, DT)

    def test_enclosed_goal_yields_and_never_drives_on_timeout(self):
        # The wall spans the whole permitted area. There is no gap around its ends.
        limit = self.module["LIMIT"]
        self.nav.blocked = {(15, j): 1 for j in range(-limit, limit + 1)}
        self.assertEqual(self.tick(4, 0, 0), (0., 0.))
        self.assertIsNotNone(self.nav.search)
        for i in range(1, 160):
            self.assertEqual(self.tick(4, 0, i // 10 * 166666667), (0., 0.))
            if self.nav.search is None:
                break
        self.assertIsNone(self.nav.search)
        self.assertFalse(self.nav.path)

    def test_new_goal_cancels_old_search_and_stale_scan_stops_drive(self):
        self.nav.blocked = {(15, j): 1 for j in range(-170, 171)}
        self.tick(5, 0, 0)
        pending = self.nav.search
        self.assertIsNotNone(pending)
        self.assertGreater(self.tick(1, 0, 0).throttle, 0.)
        self.assertIsNone(self.nav.search)
        for _ in range(36):
            command = self.tick(1, 0, 0)
        self.assertEqual(command, (0., 0.))
        self.assertGreater(self.tick(1, 0, 700000000).throttle, 0.)

    def test_outside_course_and_return_to_valid_target(self):
        self.assertGreater(self.tick(1, 0, 0).throttle, 0.)
        self.assertEqual(self.tick(25, 0, 1), (0., 0.))
        self.assertEqual(self.tick(1, 0, 2, (-9., .3, -61.85)), (0., 0.))
        self.assertFalse(self.nav.path)
        self.assertGreater(self.tick(1, 0, 3).throttle, 0.)

    def test_closing_speed_damps_drive_without_derivative_kick_on_goal_change(self):
        self.tick(.4, 0, 0)
        stationary = self.tick(.3, 0, 1).throttle
        self.assertAlmostEqual(stationary, .36)
        approaching = self.tick(.32, 0, 2, (.02, .3, 0.)).throttle
        self.assertGreater(approaching, 0.)
        self.assertLess(approaching, stationary)

    def test_stopping_band_and_small_reverse(self):
        self.assertEqual(self.tick(.015, 0, 0), (0., 0.))
        self.assertEqual(self.tick(.035, 0, 1), (0., 0.))
        self.assertGreater(self.tick(.06, 0, 2).throttle, 0.)
        command = self.tick(-.1, 0, 3)
        self.assertLess(command.throttle, 0.)
        self.assertAlmostEqual(command.turn, 0.)

    def test_margin_does_not_override_wheel_sweep(self):
        nav = self.module["Navigator"](clearance=.43, preferred_clearance=.50)
        nav.inflate((0, 0), 1)
        self.assertIn((3, 3), nav.blocked)
        self.assertNotIn((4, 2), nav.blocked)
        self.assertIn((4, 2), nav.caution)
        self.assertNotIn((5, 1), nav.caution)
        nav.narrow = True
        self.assertTrue(nav.can_drive((5, 2), (4, 2)))
        self.assertFalse(nav.can_drive((5, 2), (3, 3)))
        nav.inflate((0, 0), -1)
        self.assertFalse(nav.caution)
        self.assertFalse(nav.blocked)

    def test_diagonal_beside_pillar_allows_cautious_motion(self):
        nav = self.module["Navigator"](clearance=.43, preferred_clearance=.50)
        # The diagonal's endpoints are clear. One flank crosses the soft margin.
        nav.caution[(1, 0)] = 1
        nav.latest = 1
        nav.target = (10, 10)
        nav.path = [(1, 1), (2, 2), nav.target]
        nav.step(ORIGIN, (1., 0., 1.), scan(1), UPRIGHT, DT)
        self.assertTrue(nav.narrow)
        self.assertIsNotNone(nav.waypoint)
        nav.blocked[(1, 0)] = 1
        self.assertFalse(nav.can_drive((0, 0), (1, 1)))

    def test_overlapping_lidar_hits_expire_independently(self):
        def observe(stamp, r):
            self.nav.update_map(scan(stamp, 12., r), 0., 0., 0., UPRIGHT)

        observe(0, 2.1)
        observe(1_000_000_000, 2.2)
        observe(2_000_000_000, 2.2)
        self.assertEqual(self.nav.blocked[20, 0], 2)
        observe(31_500_000_000, 12.)
        self.assertEqual(self.nav.blocked[20, 0], 1)
        observe(32_000_000_001, 12.)
        self.assertFalse(self.nav.blocked)

    def test_memory_persists_through_occlusion_and_clears_on_new_evidence(self):
        nav = self.module["Navigator"](clearance=.50, history_s=4, remember=True)
        def observe(t, r):
            return nav.step(ORIGIN, (5.,0.,0.), scan(t*1_000_000_000, -1.,r), UPRIGHT,DT)
        for i in range(3):
            observe(i, 2.105)
        self.assertIn((20,0),nav.memory.confirmed)
        observe(9, 1.105)
        observe(25, -1.)
        self.assertIn((20,0),nav.blocked)
        self.assertNotIn((10,0),nav.hits)
        self.assertNotEqual(nav.waypoint[0],0.)
        for _ in range(10):
            observe(26, 4.105)
        self.assertIn((20,0),nav.blocked)
        observe(27,4.105)
        observe(28,4.105)
        self.assertNotIn((20,0),nav.blocked)
        self.assertNotIn((20,0),nav.memory.confirmed)
        self.assertEqual(nav.blocked[40,0],1)
        nav.reset_map()
        self.assertFalse(nav.memory.confirmed)
        self.assertFalse(nav.blocked)

    def test_grid_search_matches_independent_shortest_distance(self):
        from heapq import heappop, heappush
        blocked = {(x,z) for x in range(-1,26) for z in range(-9,10)
                   if x in (-1,25) or abs(z)==9}
        blocked |= {(6,z) for z in range(-8,4)} | {(15,z) for z in range(-4,9)}
        start, end = (0,0), (24,0)
        search = self.module["plan"](start,end,blocked)
        with self.assertRaises(StopIteration) as done:
            while True:
                next(search)
        route = [start]+done.exception.value
        self.assertEqual(route[-1],end)
        length = sum(math.dist(a,b) for a,b in zip(route,route[1:]))
        # Dijkstra without the planner's heuristic, diagonals cannot cut corners.
        queue, visited = [(0.,start)], set()
        while queue:
            cost, (x,z) = heappop(queue)
            if (x,z)==end:
                self.assertAlmostEqual(cost,length)
                return
            if (x,z) in visited:
                continue
            visited.add((x,z))
            for a in range(x-1,x+2):
                for b in range(z-1,z+2):
                    if (a,b) in visited or blocked.intersection(((a,b),(x,b),(a,z))):
                        continue
                    heappush(queue,(cost+math.hypot(a-x,b-z),(a,b)))
        self.fail("No path found by reference search")

    def test_heading_recovery_requires_forward_motion(self):
        nav = self.nav
        nav.heading(0., 0., UPRIGHT)
        self.assertEqual(nav.heading(-.25, 0., UPRIGHT), 0.)
        nav.forward = 1.
        self.assertAlmostEqual(nav.heading(-.25, .25, UPRIGHT), math.pi / 2)

    def test_detour_respects_clearance_and_no_corner_cutting(self):
        blocked = {(10, j) for j in range(-6, 7)}
        search = self.module["plan"]((0, 0), (20, 0), blocked)
        with self.assertRaises(StopIteration) as done:
            for _ in range(100):
                next(search)
        path = [(0, 0)] + done.exception.value
        self.assertEqual(path[-1], (20, 0))
        self.assertGreater(max(abs(z) for _, z in path), 6)
        clear = self.module["clear"]
        self.assertTrue(all(clear(a, b, blocked) for a, b in zip(path, path[1:])))
        self.assertFalse(clear((0, 0), (1, 1), {(1, 0)}))

    def test_fold_preserves_distinct_navigation_commands_and_controller_response(self):
        doc = json.loads(SCENE.with_suffix(".graph.json").read_text(encoding="utf-8"))
        g = Graph.read(doc)
        nav = [14, 17, 23, 24]
        balance = [2, 3, 7, 8, 22, 4]
        self.assertFalse(any(audit(g, [nav, balance])["disconnected_wire_pairs"].values()))
        folded = g.project({**dict.fromkeys(nav, "N"), **dict.fromkeys(balance, "B")})
        bridge = [key for key, pair in folded.edges.items() if pair == ("N", "B")]
        self.assertCountEqual(bridge, [(17, 0, 4, 0), (17, 1, 4, 1)])
        direct, grouped = [runpy.run_path(str(SCENE / "balance.py"))["compute"] for _ in range(2)]
        for i in range(120):
            command = self.tick(3., math.sin(i / 20), i // 10 * 166666667)
            inputs = {j: command[k] for _, k, _, j in bridge}
            state = (.01, .02, -.1, -.1)
            self.assertEqual(direct(*command, *state, dt=DT),
                             grouped(inputs[0], inputs[1], *state, dt=DT))

    def test_expanded_graph_has_a_causal_order_and_two_separate_actuators(self):
        doc = json.loads(SCENE.with_suffix(".graph.json").read_text(encoding="utf-8"))
        graph = Graph.read(doc)
        nodes = {n["id"]: n for n in doc["nodes"]}
        deps = {n: set() for n in graph.nodes}
        inputs = {}
        for a, out, b, port in graph.edges:
            deps[b].add(a)
            inputs[b, nodes[b]["inputs"][port]] = (a, nodes[a]["outputs"][out])
        order = list(TopologicalSorter(deps).static_order())
        self.assertTrue(all(order.index(a) < order.index(b) for a, b in graph.edges.values()))
        self.assertEqual(inputs[17, "fix"], (14, "position"))
        self.assertEqual(inputs[17, "goal"], (16, "position"))
        self.assertEqual(inputs[17, "scan"], (24, "obstacles"))
        self.assertEqual(inputs[17, "attitude"], (1, "bodyOrientation"))
        self.assertEqual(inputs[5, "angularSpeed"], (4, "left_speed"))
        self.assertEqual(inputs[6, "angularSpeed"], (4, "right_speed"))
