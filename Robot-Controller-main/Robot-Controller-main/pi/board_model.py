"""Physical and logical board model for Three Men's Morris."""

import math
from typing import Dict, List, Optional, Tuple, Union

Player = int
Board = Tuple[Optional[Player], ...]
PointMm = Tuple[float, float]
GraphNode = Union[int, str]

BOARD_SIZE = 9
PLAYERS = (1, 2)

# Thông số vật lý thực tế của sa bàn (đơn vị: mm)
ARENA_LENGTH_MM = 1362.0        # Khoảng cách tâm mã 90 -> 91
ARENA_WIDTH_MM = 1022.0         # Khoảng cách tâm mã 91 -> 92
BOARD_NODE_SPACING_MM = 450.0   # Tâm A1 đến B1 = 450 mm (bàn cờ 90x90 cm = 900x900 mm)
BOARD_SPAN_MM = 900.0           # Tâm A1 đến C1 = A1 đến A3 = 900 mm
LINE_WIDTH_MM = 30.0            # Độ rộng đường line = 3 cm (30 mm)
ROBOT_TAG_HEIGHT_MM = 60.0      # Độ cao từ mặt đất đến mã QR trên nóc xe = 6 cm (60 mm)
A1_FROM_TAG90_MM: PointMm = (230.0, -60.0)
BAY1_FROM_TAG90_MM: PointMm = (90.0, -60.0)
BAY_OFFSET_X_MM = 140.0         # Khoảng cách từ cột A/C ra tâm ô đặt xe ban đầu (230 - 90 = 140 mm)

PHYSICAL_BOARD_NODES_MM: Dict[int, PointMm] = {
    0: (0.0, 0.0),
    1: (450.0, 0.0),
    2: (900.0, 0.0),
    3: (0.0, 450.0),
    4: (450.0, 450.0),
    5: (900.0, 450.0),
    6: (0.0, 900.0),
    7: (450.0, 900.0),
    8: (900.0, 900.0),
}

PHYSICAL_BAYS_MM: Dict[int, PointMm] = {
    1: (BAY1_FROM_TAG90_MM[0] - A1_FROM_TAG90_MM[0],
        A1_FROM_TAG90_MM[1] - BAY1_FROM_TAG90_MM[1]),
    2: (-140.0, 450.0),
    3: (-140.0, 900.0),
    4: (1040.0, 0.0),
    5: (1040.0, 450.0),
    6: (1040.0, 900.0),
}
NODE_LABELS: Dict[int, str] = {
    0: "A1",
    1: "B1",
    2: "C1",
    3: "A2",
    4: "B2",
    5: "C2",
    6: "A3",
    7: "B3",
    8: "C3",
}
LABEL_TO_NODE: Dict[str, int] = {label: idx for idx, label in NODE_LABELS.items()}

WINNING_LINES: Tuple[Tuple[int, int, int], ...] = (
    (0, 1, 2),
    (3, 4, 5),
    (6, 7, 8),
    (0, 3, 6),
    (1, 4, 7),
    (2, 5, 8),
    (0, 4, 8),
    (2, 4, 6),
)

# Logical adjacency used by the game rules AND physical black tape lines on the board.
BOARD_NEIGHBORS: Dict[int, Tuple[int, ...]] = {
    0: (1, 3, 4),
    1: (0, 2, 4),
    2: (1, 4, 5),
    3: (0, 4, 6),
    4: (0, 1, 2, 3, 5, 6, 7, 8),
    5: (2, 4, 8),
    6: (3, 4, 7),
    7: (4, 6, 8),
    8: (4, 5, 7),
}

# Physical staging bays and their direct entry line connections to the board.
BAY_ENTRY_NODES: Dict[int, int] = {
    1: 0,  # bay_1 <-> A1 (0)
    2: 3,  # bay_2 <-> A2 (3)
    3: 6,  # bay_3 <-> A3 (6)
    4: 2,  # bay_4 <-> C1 (2)
    5: 5,  # bay_5 <-> C2 (5)
    6: 8,  # bay_6 <-> C3 (8)
}

# Full physical line adjacency graph including both board nodes (0..8) and staging bays ("bay_1".."bay_6").
ADJACENCY: Dict[GraphNode, Tuple[GraphNode, ...]] = {
    0: (1, 3, 4, "bay_1"),
    1: (0, 2, 4),
    2: (1, 4, 5, "bay_4"),
    3: (0, 4, 6, "bay_2"),
    4: (0, 1, 2, 3, 5, 6, 7, 8),
    5: (2, 4, 8, "bay_5"),
    6: (3, 4, 7, "bay_3"),
    7: (4, 6, 8),
    8: (4, 5, 7, "bay_6"),
    "bay_1": (0,),
    "bay_2": (3,),
    "bay_3": (6,),
    "bay_4": (2,),
    "bay_5": (5,),
    "bay_6": (8,),
}


def initial_heading_rad(robot_id: int) -> float:
    """Initial heading in board coordinates matching code_xe/config.h:
    Team 1 (robots 1..3, left bays) face +x (0.0 rad / 0 mrad).
    Team 2 (robots 4..6, right bays) face -x (pi rad / 3142 mrad).
    """
    return 0.0 if int(robot_id) <= 3 else math.pi


def initial_heading_mrad(robot_id: int) -> int:
    return int(round(initial_heading_rad(robot_id) * 1000))


def is_valid_line_edge(u: GraphNode, v: GraphNode) -> bool:
    """Return True if (u -> v) is a physical black-line edge on the arena graph."""
    return v in ADJACENCY.get(u, ())


def empty_board() -> Board:
    return (None,) * BOARD_SIZE


def validate_node(node_id: int) -> None:
    if node_id < 0 or node_id >= BOARD_SIZE:
        raise ValueError("board node must be between 0 and 8")


def validate_player(player: Player) -> None:
    if player not in PLAYERS:
        raise ValueError("player must be 1 or 2")


def count_pieces(board: Board, player: Player) -> int:
    validate_player(player)
    return sum(cell == player for cell in board)


def winner(board: Board) -> Tuple[Optional[Player], Optional[Tuple[int, int, int]]]:
    for line in WINNING_LINES:
        first, second, third = line
        if board[first] is not None and board[first] == board[second] == board[third]:
            return board[first], line
    return None, None


def legal_destinations(board: Board, source_node: int) -> List[int]:
    validate_node(source_node)
    return [node for node in BOARD_NEIGHBORS[source_node] if board[node] is None]


def board_from_mapping(mapping: Dict[int, PointMm]) -> Dict[int, PointMm]:
    """Validate and copy measured node coordinates in millimetres."""
    if set(mapping) != set(range(BOARD_SIZE)):
        raise ValueError("physical board mapping must contain nodes 0 through 8")
    return {node: (float(point[0]), float(point[1])) for node, point in mapping.items()}


def in_map_bounds(x_mm: float, y_mm: float) -> bool:
    """Padded operating rectangle, in A1-relative millimetres."""
    return -250 <= x_mm <= 1152 and -70 <= y_mm <= 992
