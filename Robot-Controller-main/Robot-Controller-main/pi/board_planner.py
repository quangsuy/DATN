"""Board-level route planning, strict line-following trajectories, and multi-step cooperative yielding."""

from collections import deque
import heapq
from itertools import count
import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple, Union

from .board_model import (
    ADJACENCY,
    BAY_ENTRY_NODES,
    BOARD_NEIGHBORS,
    PHYSICAL_BOARD_NODES_MM,
    PHYSICAL_BAYS_MM,
    GraphNode,
    PointMm,
    initial_heading_rad,
    is_valid_line_edge,
    validate_node,
)

Pose = Tuple[float, float, float]
TrajectoryPoint = Tuple[float, float, float, float, int]


@dataclass(frozen=True)
class MotionPath:
    node_ids: Tuple[int, ...]
    waypoints: Tuple[TrajectoryPoint, ...]
    cost_mm: float


@dataclass(frozen=True)
class YieldStep:
    """One single-edge physical move (from_node -> to_node) along a valid line edge."""
    robot_id: int
    from_node: GraphNode
    to_node: GraphNode
    path: MotionPath
    is_restore: bool = False


@dataclass(frozen=True)
class CooperativeMovePlan:
    """Complete multi-robot schedule to move primary robot along physical lines without collision."""
    robot_id: int
    start_node: GraphNode
    target_node: int
    primary_route: Tuple[GraphNode, ...]
    primary_path: MotionPath
    pre_yield_steps: Tuple[YieldStep, ...] = ()
    post_restore_steps: Tuple[YieldStep, ...] = ()


def _distance(first: PointMm, second: PointMm) -> float:
    return math.hypot(first[0] - second[0], first[1] - second[1])


def segment_heading_rad(from_pt: PointMm, to_pt: PointMm) -> float:
    """Compute segment heading in radians: atan2(dy, dx)."""
    return math.atan2(to_pt[1] - from_pt[1], to_pt[0] - from_pt[0])


def segment_heading_mrad(from_pt: PointMm, to_pt: PointMm) -> int:
    """Compute segment heading in milliradians: int(round(atan2(dy, dx) * 1000))."""
    return int(round(segment_heading_rad(from_pt, to_pt) * 1000))


def bay_node_name(robot_id: int) -> str:
    return f"bay_{int(robot_id)}"


def parse_bay_id(node: GraphNode) -> Optional[int]:
    if isinstance(node, str) and node.startswith("bay_"):
        try:
            return int(node.split("_", 1)[1])
        except ValueError:
            return None
    return None


def resolve_graph_node_mm(
    node: GraphNode,
    board_nodes_mm: Dict[int, PointMm],
    bays_mm: Optional[Dict[int, PointMm]] = None,
) -> PointMm:
    if isinstance(node, int):
        validate_node(node)
        if node not in board_nodes_mm:
            raise ValueError("missing physical coordinate for board node %d" % node)
        return board_nodes_mm[node]
    bay_id = parse_bay_id(node)
    if bay_id is not None and bays_mm and bay_id in bays_mm:
        return bays_mm[bay_id]
    raise ValueError(f"missing physical coordinate for graph node {node!r}")


def validate_line_route(
    route: Sequence[GraphNode],
    neighbors: Optional[Dict[GraphNode, Sequence[GraphNode]]] = None,
) -> None:
    """Ensure every consecutive pair (u -> v) in route is a valid physical line edge."""
    if len(route) < 2:
        raise ValueError("route must contain at least a start and target node")
    graph = neighbors if neighbors is not None else ADJACENCY
    for u, v in zip(route, route[1:]):
        if v not in graph.get(u, ()):
            raise ValueError(f"illegal non-line shortcut edge ({u!r} -> {v!r}): robots must follow physical black lines")


def plan_node_route(
    start_node: int,
    target_node: int,
    occupied_nodes: Iterable[int] = (),
    neighbors: Optional[Dict[int, Sequence[int]]] = None,
    board_nodes_mm: Optional[Dict[int, PointMm]] = None,
) -> Tuple[int, ...]:
    """Find a legal line-graph route between board nodes without using occupied intermediate nodes."""
    validate_node(start_node)
    validate_node(target_node)
    if start_node == target_node:
        return (start_node,)
    graph = neighbors or BOARD_NEIGHBORS
    blocked = set(occupied_nodes) - {start_node, target_node}

    if board_nodes_mm is None and neighbors is None:
        board_nodes_mm = PHYSICAL_BOARD_NODES_MM
    queue: List[Tuple[float, int, int]] = [(0.0, 0, start_node)]
    came_from: Dict[int, int] = {}
    cost_so_far: Dict[int, float] = {start_node: 0.0}

    def _heuristic(node: int) -> float:
        if board_nodes_mm and node in board_nodes_mm and target_node in board_nodes_mm:
            return _distance(board_nodes_mm[node], board_nodes_mm[target_node])
        return 0.0

    while queue:
        _, hops, current = heapq.heappop(queue)
        if current == target_node:
            route = [current]
            while current in came_from:
                current = came_from[current]
                route.append(current)
            route.reverse()
            validate_line_route(route, graph)
            return tuple(route)

        for neighbor in graph[current]:
            if neighbor in blocked:
                continue
            step_cost = (
                _distance(board_nodes_mm[current], board_nodes_mm[neighbor])
                if board_nodes_mm and current in board_nodes_mm and neighbor in board_nodes_mm
                else 1.0
            )
            next_cost = cost_so_far[current] + step_cost
            if next_cost < cost_so_far.get(neighbor, math.inf):
                cost_so_far[neighbor] = next_cost
                priority = next_cost + _heuristic(neighbor)
                heapq.heappush(queue, (priority, hops + 1, neighbor))
                came_from[neighbor] = current

    raise ValueError("no route exists between the requested board nodes")


def bfs_line_route(
    start_node: GraphNode,
    target_node: GraphNode,
    blocked_nodes: Iterable[GraphNode] = (),
    allow_bays_as_intermediate: bool = False,
) -> Optional[Tuple[GraphNode, ...]]:
    """Prefer shorter physical distance among equally few free line segments."""
    blocked = set(blocked_nodes) - {start_node}
    order = count()
    queue = [(0, 0.0, next(order), (start_node,))]
    visited = set()
    while queue:
        hops, distance, _, path = heapq.heappop(queue)
        curr = path[-1]
        if curr in visited:
            continue
        if curr == target_node:
            if hops:
                validate_line_route(path)
            return path
        visited.add(curr)
        origin = resolve_graph_node_mm(curr, PHYSICAL_BOARD_NODES_MM, PHYSICAL_BAYS_MM)
        for nxt in ADJACENCY.get(curr, ()):
            if nxt in visited or nxt in blocked:
                continue
            if not allow_bays_as_intermediate and isinstance(nxt, str) and nxt != target_node:
                continue
            point = resolve_graph_node_mm(nxt, PHYSICAL_BOARD_NODES_MM, PHYSICAL_BAYS_MM)
            heapq.heappush(queue, (hops + 1, distance + _distance(origin, point),
                                   next(order), path + (nxt,)))
    return None


def find_min_obstacle_line_route(
    start_node: GraphNode,
    target_node: int,
    occupied_nodes: Set[GraphNode],
) -> Tuple[GraphNode, ...]:
    """Find a physical line path from start_node to target_node minimizing blocked intermediate nodes."""
    validate_node(target_node)
    # On this 9-node board, prefer fewer blockers, then hops, then fewer diagonals.
    queue: List[Tuple[int, int, GraphNode]] = [(0, 0, start_node)]
    came_from: Dict[GraphNode, GraphNode] = {}
    best_cost: Dict[GraphNode, Tuple[int, int]] = {start_node: (0, 0)}

    while queue:
        cost, hops, curr = heapq.heappop(queue)
        if curr == target_node:
            route: List[GraphNode] = [curr]
            while curr in came_from:
                curr = came_from[curr]
                route.append(curr)
            route.reverse()
            validate_line_route(route)
            return tuple(route)

        for nxt in ADJACENCY.get(curr, ()):
            # Do not route through other robots' staging bays as intermediate steps
            if isinstance(nxt, str):
                continue
            is_occupied = (nxt != target_node) and (nxt in occupied_nodes)
            diagonal = isinstance(curr, int) and curr // 3 != nxt // 3 and curr % 3 != nxt % 3
            next_cost = cost + (1000 if is_occupied else 0) + 10 + int(diagonal)
            next_hops = hops + 1
            if (next_cost, next_hops) < best_cost.get(nxt, (10**9, 10**9)):
                best_cost[nxt] = (next_cost, next_hops)
                came_from[nxt] = curr
                heapq.heappush(queue, (next_cost, next_hops, nxt))

    raise ValueError(f"no line graph corridor exists from {start_node!r} to {target_node!r}")


def route_to_trajectory(
    route: Sequence[int],
    board_nodes_mm: Dict[int, PointMm],
    start_pose: Optional[Pose] = None,
    speed_mm_s: float = 100.0,
    action_tag: int = 0,
    enforce_line_edges: bool = True,
) -> MotionPath:
    """Convert a node route into controller-compatible timed waypoints along physical lines."""
    if len(route) < 2 and start_pose is None:
        raise ValueError("route must contain a start and target node")
    if speed_mm_s <= 0:
        raise ValueError("speed_mm_s must be positive")

    for node in route:
        validate_node(node)
        if node not in board_nodes_mm:
            raise ValueError("missing physical coordinate for board node %d" % node)

    if enforce_line_edges and len(route) >= 2:
        validate_line_route(route, BOARD_NEIGHBORS)

    points: List[TrajectoryPoint] = []
    elapsed = 0.0
    first_node = route[0]
    first_point = board_nodes_mm[first_node]

    if start_pose is None:
        start_x, start_y, start_theta = first_point[0], first_point[1], 0.0
        points.append((start_x, start_y, start_theta, elapsed, action_tag))
        previous = (start_x, start_y)
        remaining_nodes = route[1:]
    else:
        start_x, start_y, start_theta = float(start_pose[0]), float(start_pose[1]), float(start_pose[2])
        points.append((start_x, start_y, start_theta, elapsed, action_tag))
        previous = (start_x, start_y)
        # If start_pose is away from first_node (e.g. starting in a staging bay),
        # first drive to route[0] (the entry node), then continue along route[1:]
        if _distance(previous, first_point) > 1e-3:
            remaining_nodes = route
        else:
            remaining_nodes = route[1:]

    total_cost = 0.0
    for node in remaining_nodes:
        point = board_nodes_mm[node]
        seg_dist = _distance(previous, point)
        heading = segment_heading_rad(previous, point) if seg_dist > 1e-6 else start_theta
        elapsed += seg_dist / speed_mm_s
        total_cost += seg_dist
        points.append((point[0], point[1], heading, elapsed, action_tag))
        previous = point

    return MotionPath(tuple(route), tuple(points), total_cost)


def graph_route_to_trajectory(
    route: Sequence[GraphNode],
    board_nodes_mm: Dict[int, PointMm],
    bays_mm: Dict[int, PointMm],
    start_pose: Pose,
    speed_mm_s: float = 100.0,
    action_tag: int = 0,
) -> MotionPath:
    """Convert a mixed graph route (including bay_N and board nodes 0..8) into a MotionPath.

    Every step (u -> v) is validated against ADJACENCY so the robot never cuts across
    white space without a black line.
    """
    if len(route) < 2:
        raise ValueError("graph route must contain at least 2 nodes")
    if speed_mm_s <= 0:
        raise ValueError("speed_mm_s must be positive")
    validate_line_route(route, ADJACENCY)

    points: List[TrajectoryPoint] = []
    elapsed = 0.0
    start_x, start_y, start_theta = float(start_pose[0]), float(start_pose[1]), float(start_pose[2])
    points.append((start_x, start_y, start_theta, elapsed, action_tag))
    previous = (start_x, start_y)
    total_cost = 0.0

    for node in route[1:]:
        pt = resolve_graph_node_mm(node, board_nodes_mm, bays_mm)
        seg_dist = _distance(previous, pt)
        heading = segment_heading_rad(previous, pt) if seg_dist > 1e-6 else points[-1][2]
        elapsed += seg_dist / speed_mm_s
        total_cost += seg_dist
        points.append((pt[0], pt[1], heading, elapsed, action_tag))
        previous = pt

    board_node_ids = tuple(n for n in route if isinstance(n, int))
    if not board_node_ids:
        board_node_ids = (BAY_ENTRY_NODES.get(parse_bay_id(route[-1]) or 1, 0),)
    return MotionPath(board_node_ids, tuple(points), total_cost)


def direct_move_trajectory(
    start_node: int,
    target_node: int,
    board_nodes_mm: Dict[int, PointMm],
    speed_mm_s: float = 100.0,
    action_tag: int = 0,
    start_heading_rad: Optional[float] = None,
) -> MotionPath:
    """Create a trajectory for one legal adjacent board move."""
    validate_node(start_node)
    validate_node(target_node)
    if target_node not in BOARD_NEIGHBORS[start_node]:
        raise ValueError("target node is not adjacent to the source node")
    start_pt = board_nodes_mm[start_node]
    start_pose = (start_pt[0], start_pt[1], start_heading_rad) if start_heading_rad is not None else None
    return route_to_trajectory(
        (start_node, target_node),
        board_nodes_mm,
        start_pose=start_pose,
        speed_mm_s=speed_mm_s,
        action_tag=action_tag,
    )


def pose_to_node_trajectory(
    start_pose: Pose,
    target_node: int,
    board_nodes_mm: Dict[int, PointMm],
    speed_mm_s: float = 100.0,
    action_tag: int = 0,
    entry_node: Optional[int] = None,
    occupied_nodes: Iterable[int] = (),
) -> MotionPath:
    """Create a line-following trajectory from a staging pose to a board node.

    If ``entry_node`` is provided (or inferred from the nearest connected entry node)
    and ``target_node != entry_node``, the trajectory routes step-by-step along physical
    board edges from ``entry_node`` to ``target_node`` rather than cutting diagonally
    across white space.
    """
    validate_node(target_node)
    if target_node not in board_nodes_mm:
        raise ValueError("missing physical coordinate for board node %d" % target_node)
    if speed_mm_s <= 0:
        raise ValueError("speed_mm_s must be positive")

    start_x, start_y, start_theta = float(start_pose[0]), float(start_pose[1]), float(start_pose[2])

    # Determine entry node if starting from a bay outside the board
    inferred_entry = entry_node
    if inferred_entry is None:
        # Check if start_pose is at a board node or a staging bay
        at_board_node = None
        for nid, npt in board_nodes_mm.items():
            if _distance((start_x, start_y), npt) < 1e-3:
                at_board_node = nid
                break
        if at_board_node is not None:
            inferred_entry = at_board_node
        else:
            max_board_x = max(pt[0] for pt in board_nodes_mm.values())
            if start_x < 0.0 or start_x > max_board_x:
                # Find the entry node on the same side & closest Y
                candidate_entries = [0, 3, 6] if start_x < 0.0 else [2, 5, 8]
                inferred_entry = min(
                    candidate_entries,
                    key=lambda nid: _distance((start_x, start_y), board_nodes_mm[nid]),
                )

    if inferred_entry is not None and inferred_entry != target_node:
        route = plan_node_route(inferred_entry, target_node, occupied_nodes=occupied_nodes, board_nodes_mm=board_nodes_mm)
        return route_to_trajectory(
            route,
            board_nodes_mm,
            start_pose=(start_x, start_y, start_theta),
            speed_mm_s=speed_mm_s,
            action_tag=action_tag,
        )

    target = board_nodes_mm[target_node]
    distance = _distance((start_x, start_y), target)
    heading = segment_heading_rad((start_x, start_y), target) if distance > 1e-6 else start_theta
    duration = distance / speed_mm_s
    waypoints = (
        (start_x, start_y, start_theta, 0.0, action_tag),
        (target[0], target[1], heading, duration, action_tag),
    )
    return MotionPath((target_node,), waypoints, distance)


def _find_escape_slide_chain(
    blocker_node: GraphNode,
    forbidden_nodes: Set[GraphNode],
    occupied_map: Dict[GraphNode, int],
    allow_bays: bool = True,
    fixed_node: Optional[GraphNode] = None,
) -> Optional[List[GraphNode]]:
    """BFS from blocker_node to find the shortest chain [blocker_node, ..., empty_buffer_node]
    where empty_buffer_node is unoccupied and not in forbidden_nodes (outside the main corridor).
    """
    queue: deque[List[GraphNode]] = deque([[blocker_node]])
    visited: Set[GraphNode] = {blocker_node}

    while queue:
        chain = queue.popleft()
        curr = chain[-1]
        if curr != blocker_node and curr not in occupied_map and curr not in forbidden_nodes:
            validate_line_route(chain, ADJACENCY)
            return chain

        if curr not in occupied_map:
            continue

        # Prefer board nodes over bays when expanding neighbors
        neighbors = list(ADJACENCY.get(curr, ()))
        neighbors.sort(key=lambda n: (1 if isinstance(n, str) else 0))
        for nxt in neighbors:
            if nxt in visited or nxt == fixed_node:
                continue
            if not allow_bays and isinstance(nxt, str):
                continue
            # Never slide into a node that is part of the protected corridor unless we are just passing through it to exit
            visited.add(nxt)
            queue.append(chain + [nxt])
    return None


def plan_cooperative_line_move(
    robot_id: int,
    start_node: GraphNode,
    target_node: int,
    robot_positions: Dict[int, GraphNode],
    robot_headings: Dict[int, float],
    board_nodes_mm: Dict[int, PointMm],
    bays_mm: Dict[int, PointMm],
    speed_mm_s: float = 40.0,
    in_game_robots: Optional[Set[int]] = None,
) -> CooperativeMovePlan:
    """Plan a 100% line-following move for ``robot_id`` from ``start_node`` to ``target_node``.

    - Step A: Try direct BFS on physical lines avoiding all occupied nodes.
    - Step B (Multi-step Cooperative Yielding): If all line routes are blocked by other robots:
      1. Find the line corridor with minimum blocking robots.
      2. For each blocker along the corridor, find a BFS escape chain to a nearby empty buffer
         node (or empty adjacent bay) outside the corridor and move blockers step-by-step
         along single line edges BEFORE the primary robot moves.
      3. Move the primary robot step-by-step along the cleared line corridor.
      4. Restore all in-game yielding robots back to their original board nodes in reverse (LIFO)
         order so the logical game state is 100% preserved.
    """
    validate_node(target_node)
    live_positions: Dict[int, GraphNode] = dict(robot_positions)
    live_positions[robot_id] = start_node
    live_headings: Dict[int, float] = {
        rid: float(robot_headings.get(rid, initial_heading_rad(rid)))
        for rid in range(1, 7)
    }
    in_game = set(in_game_robots) if in_game_robots is not None else {
        rid for rid, pos in live_positions.items() if rid != robot_id and isinstance(pos, int)
    }

    occupied_map: Dict[GraphNode, int] = {
        pos: rid for rid, pos in live_positions.items() if rid != robot_id and pos is not None
    }
    if target_node in occupied_map:
        raise ValueError(f"target_node {target_node} is currently occupied by robot {occupied_map[target_node]}")

    # Step A: Unobstructed route on physical lines
    free_route = bfs_line_route(
        start_node,
        target_node,
        blocked_nodes=occupied_map.keys(),
        allow_bays_as_intermediate=False,
    )
    if free_route is not None:
        start_pt = resolve_graph_node_mm(start_node, board_nodes_mm, bays_mm)
        start_pose: Pose = (start_pt[0], start_pt[1], live_headings[robot_id])
        primary_path = graph_route_to_trajectory(
            free_route,
            board_nodes_mm,
            bays_mm,
            start_pose=start_pose,
            speed_mm_s=speed_mm_s,
        )
        return CooperativeMovePlan(
            robot_id=robot_id,
            start_node=start_node,
            target_node=target_node,
            primary_route=free_route,
            primary_path=primary_path,
            pre_yield_steps=(),
            post_restore_steps=(),
        )

    # Step B: Multi-step Cooperative Yielding along the minimum-obstacle line corridor
    corridor = find_min_obstacle_line_route(start_node, target_node, set(occupied_map.keys()))
    corridor_set: Set[GraphNode] = set(corridor)

    pre_yield_steps: List[YieldStep] = []
    restore_stack: List[Tuple[int, GraphNode, GraphNode]] = []

    # Clear every occupied node on the corridor in order
    # We repeatedly inspect corridor nodes until none of corridor[1:] is in occupied_map
    max_iterations = 24
    iteration = 0
    while iteration < max_iterations:
        iteration += 1
        blockers_on_corridor = [n for n in corridor[1:] if n in occupied_map]
        if not blockers_on_corridor:
            break

        # Pick a blocker that has the shortest escape chain to a buffer node outside corridor_set
        best_chain: Optional[List[GraphNode]] = None
        for b_node in blockers_on_corridor:
            chain = _find_escape_slide_chain(
                b_node,
                forbidden_nodes=corridor_set,
                occupied_map=occupied_map,
                allow_bays=True, fixed_node=start_node,
            )
            if chain is not None and (best_chain is None or len(chain) < len(best_chain)):
                best_chain = chain

        if best_chain is None:
            # Fallback: allow sliding through another non-start/non-target node if corridor is tight
            for b_node in blockers_on_corridor:
                chain = _find_escape_slide_chain(
                    b_node,
                    forbidden_nodes={start_node, target_node},
                    occupied_map=occupied_map,
                    allow_bays=True, fixed_node=start_node,
                )
                if chain is not None:
                    best_chain = chain
                    break

        if best_chain is None:
            raise ValueError("all line paths are deadlocked; no empty buffer node available for yielding")

        # Slide robots along best_chain from the empty end back to best_chain[0]
        # Each single-edge hop moves one blocking robot into an immediately empty neighbor node!
        for idx in range(len(best_chain) - 1, 0, -1):
            u_node = best_chain[idx - 1]
            v_node = best_chain[idx]
            if u_node not in occupied_map:
                continue
            displaced_rid = occupied_map[u_node]
            u_pt = resolve_graph_node_mm(u_node, board_nodes_mm, bays_mm)
            u_pose: Pose = (u_pt[0], u_pt[1], live_headings[displaced_rid])
            step_path = graph_route_to_trajectory(
                (u_node, v_node),
                board_nodes_mm,
                bays_mm,
                start_pose=u_pose,
                speed_mm_s=speed_mm_s,
            )
            pre_yield_steps.append(
                YieldStep(
                    robot_id=displaced_rid,
                    from_node=u_node,
                    to_node=v_node,
                    path=step_path,
                    is_restore=False,
                )
            )
            if displaced_rid in in_game:
                restore_stack.append((displaced_rid, u_node, v_node))

            # Update live state
            occupied_map[v_node] = displaced_rid
            del occupied_map[u_node]
            live_positions[displaced_rid] = v_node
            live_headings[displaced_rid] = step_path.waypoints[-1][2]

    # Verify corridor is now completely clear
    if any(n in occupied_map for n in corridor[1:]):
        raise ValueError("failed to clear all blocking robots from the line corridor")

    # Build primary robot path along the cleared corridor
    start_pt = resolve_graph_node_mm(start_node, board_nodes_mm, bays_mm)
    primary_start_pose: Pose = (start_pt[0], start_pt[1], live_headings[robot_id])
    primary_path = graph_route_to_trajectory(
        corridor,
        board_nodes_mm,
        bays_mm,
        start_pose=primary_start_pose,
        speed_mm_s=speed_mm_s,
    )
    live_positions[robot_id] = target_node
    live_headings[robot_id] = primary_path.waypoints[-1][2]
    if isinstance(start_node, int) and start_node in occupied_map:
        del occupied_map[start_node]
    occupied_map[target_node] = robot_id

    # Build post-move restoration steps in LIFO order for all in-game robots
    post_restore_steps: List[YieldStep] = []
    for displaced_rid, original_node, temp_node in reversed(restore_stack):
        if original_node == target_node:
            continue
        t_pt = resolve_graph_node_mm(temp_node, board_nodes_mm, bays_mm)
        t_pose: Pose = (t_pt[0], t_pt[1], live_headings[displaced_rid])
        restore_path = graph_route_to_trajectory(
            (temp_node, original_node),
            board_nodes_mm,
            bays_mm,
            start_pose=t_pose,
            speed_mm_s=speed_mm_s,
        )
        post_restore_steps.append(
            YieldStep(
                robot_id=displaced_rid,
                from_node=temp_node,
                to_node=original_node,
                path=restore_path,
                is_restore=True,
            )
        )
        live_positions[displaced_rid] = original_node
        live_headings[displaced_rid] = restore_path.waypoints[-1][2]

    return CooperativeMovePlan(
        robot_id=robot_id,
        start_node=start_node,
        target_node=target_node,
        primary_route=corridor,
        primary_path=primary_path,
        pre_yield_steps=tuple(pre_yield_steps),
        post_restore_steps=tuple(post_restore_steps),
    )
