"""
=============================================================================
  Module 1 - Intelligent Urban Delivery Robot
  AL-2002 PROJECT 2026

  Name: Hamza afzaal
  Roll no: 24F-0698
  Section: BCS-4B
=============================================================================
"""

import math
import random
import time
import heapq
from collections import deque
from enum import Enum
from dataclasses import dataclass, field
import tkinter as tk
from tkinter import messagebox

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

GRID_SIZE       = 15
CELL_SIZE       = 40
CANVAS_SIZE     = GRID_SIZE * CELL_SIZE   # 600
ANIMATION_DELAY = 120
BASE_ROW, BASE_COL = 7, 7
NUM_DELIVERIES  = 5
BUILDING_RATIO  = 0.25
MAX_RETRIES     = 200

# All algorithms that will run in order
ALL_ALGORITHMS = [
    ("BFS",     ""),
    ("DFS",     ""),
    ("UCS",     ""),
    ("Greedy",  "euclidean"),
    ("Greedy",  "manhattan"),
    ("Astar",   "euclidean"),
    ("Astar",   "manhattan"),
]

COLOR_BUILDING = "#2c2c2c"
COLOR_ROAD     = "#d4d4d4"
COLOR_TRAFFIC  = "#f4a261"
COLOR_DELIVERY = "#2a9d8f"
COLOR_BASE     = "#e9c46a"
COLOR_PATH     = "#a8dadc"
COLOR_ROBOT    = "#e63946"
COLOR_DONE     = "#8ecae6"

# ---------------------------------------------------------------------------
# Grid Model
# ---------------------------------------------------------------------------

class CellType(Enum):
    BUILDING          = "building"
    ROAD              = "road"
    TRAFFIC_ZONE      = "traffic_zone"
    DELIVERY_LOCATION = "delivery"
    BASE_STATION      = "base_station"


@dataclass
class Cell:
    row: int
    col: int
    cell_type: CellType
    cost: int   # 0=building, 1-5=road, 10-20=traffic


class Grid:
    """Holds the 15x15 grid and exposes helper methods."""

    def __init__(self, cells):
        self.cells = cells

    def get_cell(self, row, col):
        return self.cells[row][col]

    def is_passable(self, row, col):
        return self.cells[row][col].cell_type != CellType.BUILDING

    def get_neighbors(self, row, col):
        """Return passable (row, col) neighbours in 4 directions."""
        neighbors = []
        for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            nr, nc = row + dr, col + dc
            if 0 <= nr < GRID_SIZE and 0 <= nc < GRID_SIZE:
                if self.is_passable(nr, nc):
                    neighbors.append((nr, nc))
        return neighbors


class GridGenerationError(Exception):
    pass


def generate_grid():
    """
    Build a valid 15x15 grid. Retries until all 5 delivery locations
    are reachable from the base station.
    """
    for _ in range(MAX_RETRIES):
        cells = []
        for r in range(GRID_SIZE):
            row_cells = []
            for c in range(GRID_SIZE):
                row_cells.append(Cell(r, c, CellType.ROAD, random.randint(1, 5)))
            cells.append(row_cells)

        # Place buildings (~25%)
        num_buildings = int(GRID_SIZE * GRID_SIZE * BUILDING_RATIO)
        placed = 0
        while placed < num_buildings:
            r, c = random.randint(0, GRID_SIZE - 1), random.randint(0, GRID_SIZE - 1)
            if (r, c) != (BASE_ROW, BASE_COL) and cells[r][c].cell_type == CellType.ROAD:
                cells[r][c] = Cell(r, c, CellType.BUILDING, 0)
                placed += 1

        # Upgrade some roads to traffic zones (~15%)
        for r in range(GRID_SIZE):
            for c in range(GRID_SIZE):
                if cells[r][c].cell_type == CellType.ROAD and (r, c) != (BASE_ROW, BASE_COL):
                    if random.random() < 0.15:
                        cells[r][c] = Cell(r, c, CellType.TRAFFIC_ZONE, random.randint(10, 20))

        # Place base station
        cells[BASE_ROW][BASE_COL] = Cell(BASE_ROW, BASE_COL, CellType.BASE_STATION, 1)

        # Collect passable cells for delivery placement
        passable = [
            (r, c) for r in range(GRID_SIZE) for c in range(GRID_SIZE)
            if cells[r][c].cell_type in (CellType.ROAD, CellType.TRAFFIC_ZONE)
        ]
        if len(passable) < NUM_DELIVERIES:
            continue

        delivery_spots = random.sample(passable, NUM_DELIVERIES)
        for r, c in delivery_spots:
            cells[r][c] = Cell(r, c, CellType.DELIVERY_LOCATION, random.randint(1, 5))

        grid = Grid(cells)

        # Only accept grid if all delivery spots are reachable
        if all(bfs(grid, (BASE_ROW, BASE_COL), spot).found for spot in delivery_spots):
            return grid, delivery_spots

    raise GridGenerationError(f"Could not generate a valid grid after {MAX_RETRIES} attempts.")


# ---------------------------------------------------------------------------
# Search Result & Helpers
# ---------------------------------------------------------------------------

@dataclass
class SearchResult:
    path: list
    nodes_explored: int
    total_cost: int
    found: bool


def reconstruct_path(parent, start, goal):
    """Walk parent dict backwards to build path from start to goal."""
    path, current = [], goal
    while current is not None:
        path.append(current)
        current = parent.get(current)
    path.reverse()
    return path if path and path[0] == start else []


def compute_path_cost(grid, path):
    """Sum cell costs along path, excluding the start cell."""
    return sum(grid.get_cell(r, c).cost for r, c in path[1:])


# ---------------------------------------------------------------------------
# Heuristics
# ---------------------------------------------------------------------------

def euclidean(a, b):
    """Euclidean distance between two (row, col) positions."""
    return math.sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2)


def manhattan(a, b):
    """Manhattan distance between two (row, col) positions."""
    return abs(b[0] - a[0]) + abs(b[1] - a[1])


# ---------------------------------------------------------------------------
# Search Algorithms
# ---------------------------------------------------------------------------

def bfs(grid, start, goal):
    """Breadth-First Search — shortest hop path, ignores cell costs."""
    if not grid.is_passable(*start) or not grid.is_passable(*goal):
        return SearchResult([], 0, 0, False)
    frontier = deque([start])
    parent = {start: None}
    nodes_explored = 0
    while frontier:
        current = frontier.popleft()
        nodes_explored += 1
        if current == goal:
            path = reconstruct_path(parent, start, goal)
            return SearchResult(path, nodes_explored, compute_path_cost(grid, path), True)
        for nb in grid.get_neighbors(*current):
            if nb not in parent:
                parent[nb] = current
                frontier.append(nb)
    return SearchResult([], nodes_explored, 0, False)


def dfs(grid, start, goal):
    """Depth-First Search — explores deep branches first using a stack."""
    if not grid.is_passable(*start) or not grid.is_passable(*goal):
        return SearchResult([], 0, 0, False)
    stack = [start]
    parent = {start: None}
    visited = set()
    nodes_explored = 0
    while stack:
        current = stack.pop()
        if current in visited:
            continue
        visited.add(current)
        nodes_explored += 1
        if current == goal:
            path = reconstruct_path(parent, start, goal)
            return SearchResult(path, nodes_explored, compute_path_cost(grid, path), True)
        for nb in grid.get_neighbors(*current):
            if nb not in visited:
                parent[nb] = current
                stack.append(nb)
    return SearchResult([], nodes_explored, 0, False)


def ucs(grid, start, goal):
    """Uniform Cost Search — expands by cumulative cost, finds optimal path."""
    if not grid.is_passable(*start) or not grid.is_passable(*goal):
        return SearchResult([], 0, 0, False)
    heap = [(0, start[0], start[1])]
    cost_so_far = {start: 0}
    parent = {start: None}
    nodes_explored = 0
    while heap:
        cost, r, c = heapq.heappop(heap)
        current = (r, c)
        if cost > cost_so_far.get(current, float('inf')):
            continue
        nodes_explored += 1
        if current == goal:
            path = reconstruct_path(parent, start, goal)
            return SearchResult(path, nodes_explored, compute_path_cost(grid, path), True)
        for nb in grid.get_neighbors(*current):
            new_cost = cost + grid.get_cell(*nb).cost
            if new_cost < cost_so_far.get(nb, float('inf')):
                cost_so_far[nb] = new_cost
                parent[nb] = current
                heapq.heappush(heap, (new_cost, nb[0], nb[1]))
    return SearchResult([], nodes_explored, 0, False)


def greedy_bfs(grid, start, goal, heuristic="euclidean"):
    """Greedy Best-First Search — expands by heuristic value only."""
    if not grid.is_passable(*start) or not grid.is_passable(*goal):
        return SearchResult([], 0, 0, False)
    h_fn = euclidean if heuristic == "euclidean" else manhattan
    heap = [(h_fn(start, goal), start[0], start[1])]
    parent = {start: None}
    visited = set()
    nodes_explored = 0
    while heap:
        _, r, c = heapq.heappop(heap)
        current = (r, c)
        if current in visited:
            continue
        visited.add(current)
        nodes_explored += 1
        if current == goal:
            path = reconstruct_path(parent, start, goal)
            return SearchResult(path, nodes_explored, compute_path_cost(grid, path), True)
        for nb in grid.get_neighbors(*current):
            if nb not in visited:
                parent[nb] = current
                heapq.heappush(heap, (h_fn(nb, goal), nb[0], nb[1]))
    return SearchResult([], nodes_explored, 0, False)


def astar(grid, start, goal, heuristic="euclidean"):
    """A* Search — combines actual cost g(n) and heuristic h(n) to find optimal path."""
    if not grid.is_passable(*start) or not grid.is_passable(*goal):
        return SearchResult([], 0, 0, False)
    h_fn = euclidean if heuristic == "euclidean" else manhattan
    # heap entries: (f = g + h, g, row, col)
    heap = [(h_fn(start, goal), 0, start[0], start[1])]
    g_cost = {start: 0}
    parent = {start: None}
    visited = set()
    nodes_explored = 0
    while heap:
        f, g, r, c = heapq.heappop(heap)
        current = (r, c)
        if current in visited:
            continue
        visited.add(current)
        nodes_explored += 1
        if current == goal:
            path = reconstruct_path(parent, start, goal)
            return SearchResult(path, nodes_explored, compute_path_cost(grid, path), True)
        for nb in grid.get_neighbors(*current):
            new_g = g + grid.get_cell(*nb).cost
            if new_g < g_cost.get(nb, float('inf')):
                g_cost[nb] = new_g
                parent[nb] = current
                new_f = new_g + h_fn(nb, goal)
                heapq.heappush(heap, (new_f, new_g, nb[0], nb[1]))
    return SearchResult([], nodes_explored, 0, False)


# ---------------------------------------------------------------------------
# Performance Record & Simulation Controller
# ---------------------------------------------------------------------------

@dataclass
class PerformanceRecord:
    delivery_number: int
    algorithm: str
    heuristic: str
    path_cost: int
    execution_time_ms: float
    nodes_explored: int
    path: list = field(default_factory=list)


class SimulationController:
    """Runs all 5 deliveries for one algorithm and collects metrics."""

    def __init__(self, grid, delivery_locations, algorithm, heuristic=""):
        self.grid = grid
        self.delivery_locations = delivery_locations
        self.algorithm = algorithm
        self.heuristic = heuristic
        self.current_index = 0
        self.current_pos = (BASE_ROW, BASE_COL)
        self.records = []

    def run_next_delivery(self):
        """Run search for the next delivery and return a PerformanceRecord."""
        if self.is_complete():
            return None
        goal  = self.delivery_locations[self.current_index]
        start = self.current_pos

        t0 = time.perf_counter()
        result = self._run_search(start, goal)
        elapsed_ms = (time.perf_counter() - t0) * 1000

        record = PerformanceRecord(
            delivery_number=self.current_index + 1,
            algorithm=self.algorithm,
            heuristic=self.heuristic,
            path_cost=result.total_cost,
            execution_time_ms=round(elapsed_ms, 3),
            nodes_explored=result.nodes_explored,
            path=result.path,
        )
        self.records.append(record)
        if result.found:
            self.current_pos = goal
        self.current_index += 1
        return record

    def _run_search(self, start, goal):
        if self.algorithm == "BFS":
            return bfs(self.grid, start, goal)
        elif self.algorithm == "DFS":
            return dfs(self.grid, start, goal)
        elif self.algorithm == "UCS":
            return ucs(self.grid, start, goal)
        elif self.algorithm == "Greedy":
            return greedy_bfs(self.grid, start, goal, self.heuristic)
        elif self.algorithm == "Astar":
            return astar(self.grid, start, goal, self.heuristic)
        raise ValueError(f"Unknown algorithm: {self.algorithm}")

    def is_complete(self):
        return self.current_index >= NUM_DELIVERIES

    def get_records(self):
        return list(self.records)

# ---------------------------------------------------------------------------
# GUI — Grid Canvas
# ---------------------------------------------------------------------------

class GridCanvas(tk.Canvas):
    """Draws the 15x15 grid and handles path/robot overlays."""

    def __init__(self, master, grid):
        super().__init__(master, width=CANVAS_SIZE, height=CANVAS_SIZE,
                         bg="#1a1a2e", highlightthickness=0)
        self.grid = grid
        self.robot_item = None
        self._draw_grid()

    def _cell_color(self, cell):
        return {
            CellType.BUILDING:          COLOR_BUILDING,
            CellType.ROAD:              COLOR_ROAD,
            CellType.TRAFFIC_ZONE:      COLOR_TRAFFIC,
            CellType.DELIVERY_LOCATION: COLOR_DELIVERY,
            CellType.BASE_STATION:      COLOR_BASE,
        }.get(cell.cell_type, COLOR_ROAD)

    def _draw_cell(self, r, c, override_color=None):
        x1, y1 = c * CELL_SIZE, r * CELL_SIZE
        x2, y2 = x1 + CELL_SIZE, y1 + CELL_SIZE
        color = override_color or self._cell_color(self.grid.get_cell(r, c))
        self.create_rectangle(x1, y1, x2, y2, fill=color, outline="#555555", width=1,
                              tags=f"cell_{r}_{c}")

    def _draw_grid(self):
        for r in range(GRID_SIZE):
            for c in range(GRID_SIZE):
                self._draw_cell(r, c)

    def reset_grid(self):
        """Redraw the full grid to its original state."""
        self.delete("all")
        self._draw_grid()

    def highlight_path(self, path):
        for r, c in path[1:-1]:
            cell = self.grid.get_cell(r, c)
            if cell.cell_type not in (CellType.BASE_STATION, CellType.DELIVERY_LOCATION):
                self._draw_cell(r, c, COLOR_PATH)

    def clear_path_highlight(self, path):
        for r, c in path[1:-1]:
            self._draw_cell(r, c)

    def mark_delivery_done(self, r, c):
        self._draw_cell(r, c, COLOR_DONE)

    def place_robot(self, r, c):
        if self.robot_item:
            self.delete(self.robot_item)
        x1 = c * CELL_SIZE + 6
        y1 = r * CELL_SIZE + 6
        self.robot_item = self.create_oval(
            x1, y1, x1 + CELL_SIZE - 12, y1 + CELL_SIZE - 12,
            fill=COLOR_ROBOT, outline="white", width=2, tags="robot"
        )

    def remove_robot(self):
        if self.robot_item:
            self.delete(self.robot_item)
            self.robot_item = None


# ---------------------------------------------------------------------------
# GUI — Info Panel
# ---------------------------------------------------------------------------

class InfoPanel(tk.Frame):
    """Side panel showing current algorithm run info and legend."""

    def __init__(self, master):
        super().__init__(master, bg="#16213e", width=280, padx=16, pady=16)
        self.pack_propagate(False)
        self._build_ui()

    def _build_ui(self):
        tk.Label(self, text="🤖 Delivery Robot", font=("Helvetica", 14, "bold"),
                 bg="#16213e", fg="#e9c46a").pack(pady=(0, 12))

        self.labels = {}
        fields = [
            ("run",       "Run",            "— of 5"),
            ("algorithm", "Algorithm",      "—"),
            ("delivery",  "Delivery",       "— of 5"),
            ("status",    "Status",         "Waiting..."),
            ("cost",      "Path Cost",      "—"),
            ("nodes",     "Nodes Explored", "—"),
            ("time_ms",   "Time (ms)",      "—"),
        ]
        for key, title, default in fields:
            row_frame = tk.Frame(self, bg="#16213e")
            row_frame.pack(fill="x", pady=3)
            tk.Label(row_frame, text=title + ":", font=("Helvetica", 10, "bold"),
                     bg="#16213e", fg="#a8dadc", width=16, anchor="w").pack(side="left")
            lbl = tk.Label(row_frame, text=default, font=("Helvetica", 10),
                           bg="#16213e", fg="#ffffff", anchor="w")
            lbl.pack(side="left")
            self.labels[key] = lbl

        tk.Frame(self, bg="#444", height=1).pack(fill="x", pady=10)

        tk.Label(self, text="Legend", font=("Helvetica", 10, "bold"),
                 bg="#16213e", fg="#e9c46a").pack(anchor="w")
        for color, label in [
            (COLOR_BASE,     "Base Station"),
            (COLOR_DELIVERY, "Delivery Location"),
            (COLOR_DONE,     "Completed Delivery"),
            (COLOR_ROAD,     "Road  (cost 1–5)"),
            (COLOR_TRAFFIC,  "Traffic Zone  (10–20)"),
            (COLOR_BUILDING, "Building  (obstacle)"),
            (COLOR_PATH,     "Planned Path"),
            (COLOR_ROBOT,    "Robot"),
        ]:
            row = tk.Frame(self, bg="#16213e")
            row.pack(fill="x", pady=1)
            cv = tk.Canvas(row, width=14, height=14, bg="#16213e", highlightthickness=0)
            cv.create_rectangle(1, 1, 13, 13, fill=color, outline="#888")
            cv.pack(side="left", padx=(0, 6))
            tk.Label(row, text=label, font=("Helvetica", 9),
                     bg="#16213e", fg="#cccccc").pack(side="left")

    def update_info(self, **kwargs):
        for key, value in kwargs.items():
            if key in self.labels:
                self.labels[key].config(text=str(value))

# ---------------------------------------------------------------------------
# GUI — Final Comparison Report
# ---------------------------------------------------------------------------

def show_comparison_report(parent, all_records):
    """
    Show a comparison table grouping results by algorithm.
    all_records is a list of lists — one list per algorithm run.
    """
    win = tk.Toplevel(parent)
    win.title("Algorithm Comparison Report — AL-2002")
    win.configure(bg="#1a1a2e")
    win.resizable(False, False)

    tk.Label(win, text="📊  Algorithm Comparison Report",
             font=("Helvetica", 16, "bold"), bg="#1a1a2e", fg="#e9c46a").pack(pady=(20, 4))
    tk.Label(win, text="All algorithms ran on the same grid with the same 5 deliveries",
             font=("Helvetica", 10), bg="#1a1a2e", fg="#a8dadc").pack(pady=(0, 14))

    text_frame = tk.Frame(win, bg="#0f3460", bd=2, relief="groove")
    text_frame.pack(padx=24, pady=(0, 10))

    txt = tk.Text(text_frame, font=("Courier", 10), bg="#0f3460", fg="#ffffff",
                  relief="flat", state="normal", width=80, height=32,
                  padx=10, pady=10)
    txt.pack()

    sep  = "─" * 76 + "\n"
    sep2 = "═" * 76 + "\n"

    # Per-algorithm section
    summary_rows = []
    for records in all_records:
        if not records:
            continue
        algo = records[0].algorithm
        h    = records[0].heuristic
        algo_label = f"{algo} ({h})" if h else algo

        txt.insert("end", sep2)
        txt.insert("end", f"  Algorithm: {algo_label}\n")
        txt.insert("end", sep)
        txt.insert("end", f"  {'Del#':>4}  {'Path Cost':>9}  {'Time (ms)':>10}  {'Nodes':>8}\n")
        txt.insert("end", sep)

        total_cost, total_time, total_nodes = 0, 0.0, 0
        for rec in records:
            txt.insert("end",
                f"    {rec.delivery_number:>2}    {rec.path_cost:>9}  "
                f"{rec.execution_time_ms:>10.3f}  {rec.nodes_explored:>8}\n"
            )
            total_cost  += rec.path_cost
            total_time  += rec.execution_time_ms
            total_nodes += rec.nodes_explored

        txt.insert("end", sep)
        txt.insert("end",
            f"  {'TOTAL':<8}  {total_cost:>9}  {total_time:>10.3f}  {total_nodes:>8}\n"
        )
        summary_rows.append((algo_label, total_cost, total_time, total_nodes))

    # Summary comparison table
    txt.insert("end", "\n")
    txt.insert("end", sep2)
    txt.insert("end", "  FINAL COMPARISON SUMMARY\n")
    txt.insert("end", sep2)
    txt.insert("end",
        f"  {'Algorithm':<22}  {'Total Cost':>10}  {'Total Time(ms)':>14}  {'Total Nodes':>11}\n"
    )
    txt.insert("end", sep)
    for algo_label, tc, tt, tn in summary_rows:
        txt.insert("end",
            f"  {algo_label:<22}  {tc:>10}  {tt:>14.3f}  {tn:>11}\n"
        )
    txt.insert("end", sep)

    # Highlight winners
    if summary_rows:
        best_cost  = min(summary_rows, key=lambda x: x[1])
        best_time  = min(summary_rows, key=lambda x: x[2])
        best_nodes = min(summary_rows, key=lambda x: x[3])
        txt.insert("end", "\n")
        txt.insert("end", f"  🏆 Lowest Path Cost   : {best_cost[0]}  ({best_cost[1]})\n")
        txt.insert("end", f"  ⚡ Fastest Execution  : {best_time[0]}  ({best_time[2]:.3f} ms)\n")
        txt.insert("end", f"  🔍 Fewest Nodes       : {best_nodes[0]}  ({best_nodes[3]} nodes)\n")
    txt.insert("end", sep2)

    txt.config(state="disabled")

    tk.Button(win, text="Close", font=("Helvetica", 11, "bold"),
              bg="#e63946", fg="white", relief="flat", padx=20, pady=6,
              cursor="hand2", command=win.destroy).pack(pady=(8, 20))

# ---------------------------------------------------------------------------
# GUI — Simulation Frame (runs all algorithms sequentially)
# ---------------------------------------------------------------------------

class SimulationFrame(tk.Frame):
    """
    Runs all 5 algorithms one by one on the same grid.
    Each algorithm completes all 5 deliveries before the next one starts.
    At the end, shows the comparison report.
    """

    def __init__(self, master, grid, delivery_locations):
        super().__init__(master, bg="#1a1a2e")
        self.grid = grid
        self.delivery_locations = delivery_locations

        # Build controllers for each algorithm
        self.controllers = [
            SimulationController(grid, delivery_locations, algo, h)
            for algo, h in ALL_ALGORITHMS
        ]
        self.algo_index = 0       # which algorithm we're currently running
        self.all_records = []     # collected records from all algorithms
        self.anim_path = []
        self.anim_step = 0

        self._build_ui()
        self.after(400, self._start_next_algorithm)

    def _build_ui(self):
        canvas_frame = tk.Frame(self, bg="#1a1a2e", padx=10, pady=10)
        canvas_frame.pack(side="left")

        self.grid_canvas = GridCanvas(canvas_frame, self.grid)
        self.grid_canvas.pack()

        self.info_panel = InfoPanel(self)
        self.info_panel.pack(side="left", fill="y", padx=(0, 10), pady=10)

    def _algo_label(self, controller):
        """Return a display name like 'BFS' or 'Greedy (euclidean)'."""
        if controller.heuristic:
            return f"{controller.algorithm} ({controller.heuristic})"
        return controller.algorithm

    def _start_next_algorithm(self):
        """Reset the grid and start the next algorithm."""
        if self.algo_index >= len(self.controllers):
            self._finish_all()
            return

        controller = self.controllers[self.algo_index]
        label = self._algo_label(controller)
        run_num = self.algo_index + 1

        # Reset grid visually and robot position
        self.grid_canvas.reset_grid()
        self.grid_canvas.place_robot(BASE_ROW, BASE_COL)

        self.info_panel.update_info(
            run=f"{run_num} of {len(ALL_ALGORITHMS)}",
            algorithm=label,
            delivery="— of 5",
            status="Starting...",
            cost="—", nodes="—", time_ms="—"
        )
        self.after(500, self._run_next_delivery)

    def _run_next_delivery(self):
        """Compute path for the next delivery of the current algorithm."""
        controller = self.controllers[self.algo_index]

        if controller.is_complete():
            # This algorithm is done — collect records and move to next
            self.all_records.append(controller.get_records())
            self.algo_index += 1
            self.after(700, self._start_next_algorithm)
            return

        idx = controller.current_index + 1
        self.info_panel.update_info(
            delivery=f"{idx} of {NUM_DELIVERIES}",
            status="Computing...",
            cost="—", nodes="—", time_ms="—"
        )
        self.update_idletasks()

        record = controller.run_next_delivery()

        self.info_panel.update_info(
            delivery=f"{record.delivery_number} of {NUM_DELIVERIES}",
            status="Animating..." if record.path else "No path!",
            cost=record.path_cost,
            nodes=record.nodes_explored,
            time_ms=f"{record.execution_time_ms:.3f}"
        )

        if not record.path:
            self.after(800, self._run_next_delivery)
            return

        self.grid_canvas.highlight_path(record.path)
        self.grid_canvas.place_robot(*record.path[0])
        self.anim_path = record.path
        self.anim_step = 0
        self.after(350, self._animate_step)

    def _animate_step(self):
        """Move the robot one step along the path."""
        if self.anim_step >= len(self.anim_path):
            goal = self.anim_path[-1]
            self.grid_canvas.clear_path_highlight(self.anim_path)
            self.grid_canvas.mark_delivery_done(*goal)
            self.grid_canvas.place_robot(*goal)
            self.info_panel.update_info(status="Delivered ✓")
            self.after(500, self._run_next_delivery)
            return

        r, c = self.anim_path[self.anim_step]
        self.grid_canvas.place_robot(r, c)
        self.anim_step += 1
        self.after(ANIMATION_DELAY, self._animate_step)

    def _finish_all(self):
        """All algorithms done — show the comparison report."""
        self.grid_canvas.remove_robot()
        self.info_panel.update_info(
            status="All done! Showing report...",
            run=f"{len(ALL_ALGORITHMS)} of {len(ALL_ALGORITHMS)}"
        )
        self.after(600, lambda: show_comparison_report(
            self.winfo_toplevel(), self.all_records
        ))


# ---------------------------------------------------------------------------
# GUI — Welcome / Start Screen
# ---------------------------------------------------------------------------

class WelcomeFrame(tk.Frame):
    """Simple welcome screen with a Start button."""

    def __init__(self, master, on_start):
        super().__init__(master, bg="#1a1a2e")
        self.on_start = on_start
        self._build_ui()

    def _build_ui(self):
        tk.Label(
            self, text="🤖  Intelligent Urban Delivery Robot",
            font=("Helvetica", 22, "bold"), bg="#1a1a2e", fg="#e9c46a"
        ).pack(pady=(50, 6))
        tk.Label(
            self, text="AL-2002 PROJECT 2026  |  Module 1",
            font=("Helvetica", 12), bg="#1a1a2e", fg="#a8dadc"
        ).pack(pady=(0, 30))

        info_frame = tk.Frame(self, bg="#16213e", padx=30, pady=20)
        info_frame.pack(padx=80, pady=10, fill="x")

        tk.Label(info_frame, text="How it works:", font=("Helvetica", 12, "bold"),
                 bg="#16213e", fg="#e9c46a").pack(anchor="w", pady=(0, 8))

        steps = [
            "1.  A 15×15 city grid is generated with roads, traffic zones, and buildings.",
            "2.  5 random delivery locations are placed on the grid.",
            "3.  All algorithms run one by one on the same grid:",
            "       BFS  →  DFS  →  UCS  →  Greedy (Euclidean)  →  Greedy (Manhattan)  →  A* (Euclidean)  →  A* (Manhattan)",
            "4.  Each algorithm completes all 5 deliveries with animation.",
            "5.  A final comparison report shows which algorithm performed best.",
        ]
        for step in steps:
            tk.Label(info_frame, text=step, font=("Helvetica", 10),
                     bg="#16213e", fg="#d4d4d4", justify="left").pack(anchor="w", pady=2)

        # Legend
        legend_frame = tk.Frame(self, bg="#1a1a2e")
        legend_frame.pack(pady=20)
        tk.Label(legend_frame, text="Grid Legend:", font=("Helvetica", 10, "bold"),
                 bg="#1a1a2e", fg="#a8dadc").grid(row=0, column=0, columnspan=12, pady=(0, 6))
        items = [
            (COLOR_BASE,     "Base Station"),
            (COLOR_DELIVERY, "Delivery"),
            (COLOR_ROAD,     "Road"),
            (COLOR_TRAFFIC,  "Traffic Zone"),
            (COLOR_BUILDING, "Building"),
            (COLOR_PATH,     "Path"),
        ]
        for i, (color, label) in enumerate(items):
            cv = tk.Canvas(legend_frame, width=18, height=18, bg="#1a1a2e", highlightthickness=0)
            cv.create_rectangle(2, 2, 16, 16, fill=color, outline="#555")
            cv.grid(row=1, column=i * 2, padx=(10, 2))
            tk.Label(legend_frame, text=label, font=("Helvetica", 9),
                     bg="#1a1a2e", fg="#d4d4d4").grid(row=1, column=i * 2 + 1, padx=(0, 10))

        tk.Button(
            self, text="▶   Run All Algorithms",
            font=("Helvetica", 14, "bold"), bg="#e63946", fg="white",
            activebackground="#c1121f", activeforeground="white",
            relief="flat", padx=30, pady=12, cursor="hand2",
            command=self.on_start
        ).pack(pady=30)


# ---------------------------------------------------------------------------
# Main Application
# ---------------------------------------------------------------------------

class App(tk.Tk):
    """Root Tkinter window."""

    def __init__(self):
        super().__init__()
        self.title("Intelligent Urban Delivery Robot — AL-2002")
        self.configure(bg="#1a1a2e")
        self.resizable(False, False)
        self._show_welcome()

    def _show_welcome(self):
        self._clear()
        WelcomeFrame(self, on_start=self._run_simulation).pack(fill="both", expand=True)
        self._center()

    def _run_simulation(self):
        try:
            grid, delivery_locations = generate_grid()
        except GridGenerationError as e:
            messagebox.showerror("Grid Error", str(e))
            return

        self._clear()
        SimulationFrame(self, grid, delivery_locations).pack(fill="both", expand=True)
        self._center()

    def _clear(self):
        for w in self.winfo_children():
            w.destroy()

    def _center(self):
        self.update_idletasks()
        w, h = self.winfo_width(), self.winfo_height()
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        self.geometry(f"+{(sw - w) // 2}+{(sh - h) // 2}")


# ---------------------------------------------------------------------------
# Entry Point
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    app = App()
    app.mainloop()
