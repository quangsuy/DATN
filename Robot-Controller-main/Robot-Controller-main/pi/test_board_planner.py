"""Focused tests for Pi board route planning, strict line-following edges, and multi-step cooperative yielding."""

import math
import unittest

from .backend import DEFAULT_BAYS_MM, MorrisBackend
from .board_model import ADJACENCY, BOARD_NEIGHBORS, initial_heading_rad, is_valid_line_edge
from .board_planner import (
    bfs_line_route,
    find_min_obstacle_line_route,
    direct_move_trajectory,
    plan_cooperative_line_move,
    plan_node_route,
    pose_to_node_trajectory,
    route_to_trajectory,
    segment_heading_mrad,
)
from .morris_game import Move


BOARD_NODES_MM = {
    0: (0.0, 0.0),
    1: (100.0, 0.0),
    2: (200.0, 0.0),
    3: (0.0, 100.0),
    4: (100.0, 100.0),
    5: (200.0, 100.0),
    6: (0.0, 200.0),
    7: (100.0, 200.0),
    8: (200.0, 200.0),
}


class BoardPlannerTests(unittest.TestCase):
    def test_clear_column_prefers_straight_route(self):
        self.assertEqual(plan_node_route(2, 8), (2, 5, 8))
        self.assertEqual(bfs_line_route(2, 8), (2, 5, 8))
        self.assertEqual(bfs_line_route(8, 2), (8, 5, 2))
        self.assertEqual(bfs_line_route("bay_4", 8), ("bay_4", 2, 5, 8))
        self.assertEqual(find_min_obstacle_line_route("bay_4", 8, {2}), ("bay_4", 2, 5, 8))
        self.assertEqual(bfs_line_route(2, 8, [5]), (2, 4, 8))

    def test_direct_move_trajectory_requires_a_legal_board_edge(self):
        path = direct_move_trajectory(0, 4, BOARD_NODES_MM)

        self.assertEqual(path.node_ids, (0, 4))
        self.assertAlmostEqual(path.cost_mm, 141.4213, places=3)
        with self.assertRaises(ValueError):
            direct_move_trajectory(0, 8, BOARD_NODES_MM)

    def test_route_avoids_occupied_intermediate_node(self):
        route = plan_node_route(0, 8, occupied_nodes=(4,))

        self.assertEqual(route[0], 0)
        self.assertEqual(route[-1], 8)
        self.assertNotIn(4, route[1:-1])
        for u, v in zip(route, route[1:]):
            self.assertIn(v, BOARD_NEIGHBORS[u])

    def test_route_is_rejected_when_no_path_exists(self):
        with self.assertRaises(ValueError):
            plan_node_route(0, 8, occupied_nodes=(1, 3, 4))

    def test_trajectory_matches_controller_shape(self):
        path = route_to_trajectory((0, 4, 8), BOARD_NODES_MM, speed_mm_s=100.0)

        self.assertEqual(path.node_ids, (0, 4, 8))
        self.assertEqual(path.waypoints[0], (0.0, 0.0, 0.0, 0.0, 0))
        self.assertAlmostEqual(path.waypoints[-1][0], 200.0)
        self.assertAlmostEqual(path.waypoints[-1][1], 200.0)
        self.assertAlmostEqual(path.cost_mm, 282.8427, places=3)

    def test_staging_pose_creates_direct_trajectory(self):
        path = pose_to_node_trajectory((-150.0, 0.0, 0.0), 0, BOARD_NODES_MM)

        self.assertEqual(path.node_ids, (0,))
        self.assertEqual(path.waypoints[0], (-150.0, 0.0, 0.0, 0.0, 0))
        self.assertEqual(path.waypoints[-1][0:2], (0.0, 0.0))

    def test_no_non_physical_diagonal_shortcut_from_bay6_to_a2(self):
        """bay_6 -> C3 (8) -> A2 (3) must never cut directly across white space (8 -> 3 is illegal);
        it must step node-by-node along physical black lines (e.g. bay_6 -> 8 -> 4 -> 3).
        """
        positions = {
            1: "bay_1",
            2: "bay_2",
            3: "bay_3",
            4: "bay_4",
            5: "bay_5",
            6: "bay_6",
        }
        headings = {rid: initial_heading_rad(rid) for rid in range(1, 7)}
        plan = plan_cooperative_line_move(
            robot_id=6,
            start_node="bay_6",
            target_node=3,  # A2
            robot_positions=positions,
            robot_headings=headings,
            board_nodes_mm=BOARD_NODES_MM,
            bays_mm=DEFAULT_BAYS_MM,
        )
        self.assertEqual(plan.primary_route[0], "bay_6")
        self.assertEqual(plan.primary_route[1], 8)  # C3 entry node
        self.assertEqual(plan.primary_route[-1], 3)  # A2 target
        for u, v in zip(plan.primary_route, plan.primary_route[1:]):
            self.assertTrue(
                is_valid_line_edge(u, v),
                f"Illegal shortcut ({u} -> {v}) not in physical ADJACENCY",
            )

    def test_multi_step_cooperative_yielding_clears_multiple_blockers_and_restores(self):
        """When robot 6 at bay_6 needs to drop onto node 3 (A2), and both entry node 8 (C3)
        and center node 4 (B2) are occupied by in-game robots, cooperative yielding must
        move blocking robots one edge at a time before robot 6 moves, then restore them.
        """
        backend = MorrisBackend()
        backend.join_game("pvp", player_team=1, first_player=2)
        # Put robot 1 at node 8 (C3 - bay_6 entry) and robot 2 at node 4 (B2 - center)
        backend.robots[1].current_node = 8
        backend.robots[1].x_mm, backend.robots[1].y_mm = BOARD_NODES_MM[8]
        backend.robots[2].current_node = 4
        backend.robots[2].x_mm, backend.robots[2].y_mm = BOARD_NODES_MM[4]
        backend.state = backend.state.__class__(
            board=(None, None, None, None, 1, None, None, None, 1),
            current_player=2,
            phase="drop",
            turn_count=3,
        )

        plan = backend._plan_cooperative_move(backend.robots[6], Move(2, None, 3, 6))
        self.assertGreaterEqual(len(plan.pre_yield_steps), 1)
        self.assertEqual([(s.robot_id, s.from_node, s.to_node) for s in plan.post_restore_steps],
                         [(s.robot_id, s.to_node, s.from_node) for s in reversed(plan.pre_yield_steps)])
        # Every yield step must be a single valid line edge
        for step in plan.pre_yield_steps:
            self.assertTrue(is_valid_line_edge(step.from_node, step.to_node))
        # Every primary route edge must be a valid line edge
        for u, v in zip(plan.primary_route, plan.primary_route[1:]):
            self.assertTrue(is_valid_line_edge(u, v))
        # Execute full move through backend and verify blockers are restored
        backend.request_move(2, None, 3, robot_id=6)
        self.assertEqual(backend.robots[6].current_node, 3)
        self.assertEqual(backend.robots[1].current_node, 8)
        self.assertEqual(backend.robots[2].current_node, 4)


if __name__ == "__main__":
    unittest.main()
