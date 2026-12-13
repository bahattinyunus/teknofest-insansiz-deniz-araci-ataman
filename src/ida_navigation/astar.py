"""Enhanced A* global path planner with O(1) costmap proximity penalty.

Implements an 8-connected A* search over a precomputed ``Costmap2D``:
- Cost function: ``f(n) = g(n) + h(n)`` where each step into cell ``n`` incurs
  ``step_dist * (1.0 + obstacle_weight * normalized_cell_cost)``, using the
  precomputed inflation layer values in O(1).
- Binary min-heap (``heapq``) over flat 1D indices for low-latency Python execution.
- Strict diagonal corner-cutting prevention.
- Supercover line-of-sight path smoothing that respects lethal/inscribed cells
  and preserves obstacle safety clearance.
"""

from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field

from .costmap import Costmap2D, INSCRIBED_INFLATED_OBSTACLE

_SQRT2: float = math.sqrt(2.0)
_SQRT2_MINUS_1: float = _SQRT2 - 1.0
_MAX_TRAVERSABLE_COST: float = float(INSCRIBED_INFLATED_OBSTACLE - 1)  # 252.0

# 8-connected neighbor offsets: (dx, dy, step_dist, is_diagonal)
_NEIGHBORS_8: tuple[tuple[int, int, float, bool], ...] = (
    (1, 0, 1.0, False),
    (-1, 0, 1.0, False),
    (0, 1, 1.0, False),
    (0, -1, 1.0, False),
    (1, 1, _SQRT2, True),
    (1, -1, _SQRT2, True),
    (-1, 1, _SQRT2, True),
    (-1, -1, _SQRT2, True),
)

_NEIGHBORS_4: tuple[tuple[int, int, float, bool], ...] = (
    (1, 0, 1.0, False),
    (-1, 0, 1.0, False),
    (0, 1, 1.0, False),
    (0, -1, 1.0, False),
)


@dataclass
class PlanResult:
    """Structured result returned by ``EnhancedAStarPlanner.plan``."""

    path: list[tuple[float, float]]
    cost: float
    nodes_expanded: int
    planning_time_ms: float
    success: bool
    grid_path: list[tuple[int, int]] = field(default_factory=list)


class EnhancedAStarPlanner:
    """Risk-aware 8-connected A* planner backed by a precomputed ``Costmap2D``."""

    def __init__(
        self,
        costmap: Costmap2D,
        obstacle_weight: float = 2.0,
        allow_diagonal: bool = True,
        heuristic: str = "octile",
        smooth: bool = True,
        lethal_threshold: int = INSCRIBED_INFLATED_OBSTACLE,
    ) -> None:
        if obstacle_weight < 0.0:
            raise ValueError("obstacle_weight must be non-negative")
        if heuristic not in ("octile", "euclidean"):
            raise ValueError("heuristic must be 'octile' or 'euclidean'")

        self.costmap = costmap
        self.obstacle_weight = float(obstacle_weight)
        self.allow_diagonal = bool(allow_diagonal)
        self.heuristic = heuristic
        self.smooth = bool(smooth)
        self.lethal_threshold = int(lethal_threshold)

    def plan(
        self,
        start: tuple[float, float],
        goal: tuple[float, float],
        smooth: bool | None = None,
    ) -> PlanResult:
        """Plan a collision-free path from ``start`` to ``goal`` in world coordinates [m]."""
        t0 = time.perf_counter()

        cm = self.costmap
        master = cm.update_master_grid()
        width = cm.width_cells
        height = cm.height_cells
        lethal = self.lethal_threshold

        sx, sy = cm.world_to_grid(start[0], start[1])
        gx, gy = cm.world_to_grid(goal[0], goal[1])

        if not (0 <= sx < width and 0 <= sy < height) or not (0 <= gx < width and 0 <= gy < height):
            return PlanResult(
                path=[],
                cost=float("inf"),
                nodes_expanded=0,
                planning_time_ms=(time.perf_counter() - t0) * 1000.0,
                success=False,
            )

        if int(master[sy, sx]) >= lethal or int(master[gy, gx]) >= lethal:
            return PlanResult(
                path=[],
                cost=float("inf"),
                nodes_expanded=0,
                planning_time_ms=(time.perf_counter() - t0) * 1000.0,
                success=False,
            )

        if sx == gx and sy == gy:
            return PlanResult(
                path=[cm.grid_to_world(sx, sy)],
                cost=0.0,
                nodes_expanded=1,
                planning_time_ms=(time.perf_counter() - t0) * 1000.0,
                success=True,
                grid_path=[(sx, sy)],
            )

        # Flat uint8 bytes buffer gives O(1) native Python int indexing without NumPy scalar overhead
        cost_bytes = master.ravel().tobytes()
        size = width * height
        inf = float("inf")

        g_score = [inf] * size
        came_from = [-1] * size
        closed = bytearray(size)

        start_idx = sy * width + sx
        goal_idx = gy * width + gx

        use_octile = self.heuristic == "octile" and self.allow_diagonal
        obs_scale = self.obstacle_weight / _MAX_TRAVERSABLE_COST
        neighbors = _NEIGHBORS_8 if self.allow_diagonal else _NEIGHBORS_4

        g_score[start_idx] = 0.0
        dx0 = abs(gx - sx)
        dy0 = abs(gy - sy)
        if use_octile:
            h0 = (dx0 + dy0) + (_SQRT2 - 2.0) * (dx0 if dx0 < dy0 else dy0)
        else:
            h0 = math.hypot(dx0, dy0)

        # Heap entries: (f_score, g_score, flat_idx)
        open_heap: list[tuple[float, float, int]] = [(h0, 0.0, start_idx)]
        heappush = heapq.heappush
        heappop = heapq.heappop
        hypot = math.hypot

        nodes_expanded = 0
        found = False

        while open_heap:
            _, cur_g, cur_idx = heappop(open_heap)
            if closed[cur_idx]:
                continue
            closed[cur_idx] = 1
            nodes_expanded += 1

            if cur_idx == goal_idx:
                found = True
                break

            cy, cx = divmod(cur_idx, width)

            for dx, dy, step_dist, is_diag in neighbors:
                nx = cx + dx
                ny = cy + dy
                if not (0 <= nx < width and 0 <= ny < height):
                    continue

                n_idx = ny * width + nx
                if closed[n_idx]:
                    continue

                cell_cost = cost_bytes[n_idx]
                if cell_cost >= lethal:
                    continue

                # Prevent diagonal corner-cutting across lethal/inscribed cells
                if is_diag:
                    if cost_bytes[cy * width + nx] >= lethal or cost_bytes[ny * width + cx] >= lethal:
                        continue

                # O(1) obstacle proximity penalty from precomputed costmap
                tentative_g = cur_g + step_dist * (1.0 + obs_scale * cell_cost)

                if tentative_g < g_score[n_idx]:
                    g_score[n_idx] = tentative_g
                    came_from[n_idx] = cur_idx

                    adx = gx - nx if gx >= nx else nx - gx
                    ady = gy - ny if gy >= ny else ny - gy
                    if use_octile:
                        h = (adx + ady) + (_SQRT2 - 2.0) * (adx if adx < ady else ady)
                    else:
                        h = hypot(adx, ady)

                    heappush(open_heap, (tentative_g + h, tentative_g, n_idx))

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        if not found:
            return PlanResult(
                path=[],
                cost=float("inf"),
                nodes_expanded=nodes_expanded,
                planning_time_ms=elapsed_ms,
                success=False,
            )

        # Reconstruct grid path
        grid_path: list[tuple[int, int]] = []
        idx = goal_idx
        while idx != -1:
            py, px = divmod(idx, width)
            grid_path.append((px, py))
            idx = came_from[idx]
        grid_path.reverse()

        do_smooth = self.smooth if smooth is None else smooth
        if do_smooth and len(grid_path) > 2:
            grid_path = self.smooth_path(grid_path)

        world_path = [cm.grid_to_world(px, py) for px, py in grid_path]
        total_cost = g_score[goal_idx] * cm.resolution

        return PlanResult(
            path=world_path,
            cost=total_cost,
            nodes_expanded=nodes_expanded,
            planning_time_ms=(time.perf_counter() - t0) * 1000.0,
            success=True,
            grid_path=grid_path,
        )

    # ------------------------------------------------------------------
    # Line-of-sight path smoothing
    # ------------------------------------------------------------------

    @staticmethod
    def _supercover_line(
        x0: int,
        y0: int,
        x1: int,
        y1: int,
    ) -> list[tuple[int, int]]:
        """Return all grid cells intersected by the segment from ``(x0, y0)`` to ``(x1, y1)``.

        Unlike standard Bresenham, supercover includes both orthogonal bridge cells
        whenever the line steps diagonally, preventing corner-cutting.
        """
        cells: list[tuple[int, int]] = [(x0, y0)]
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x1 >= x0 else -1
        sy = 1 if y1 >= y0 else -1

        x, y = x0, y0
        if dx == 0:
            for _ in range(dy):
                y += sy
                cells.append((x, y))
            return cells
        if dy == 0:
            for _ in range(dx):
                x += sx
                cells.append((x, y))
            return cells

        err = dx - dy
        while x != x1 or y != y1:
            e2 = 2 * err
            step_x = e2 > -dy
            step_y = e2 < dx
            if step_x and step_y:
                # Diagonal step: also include both orthogonal neighbors to prevent corner-cutting
                cells.append((x + sx, y))
                cells.append((x, y + sy))
                x += sx
                y += sy
                err += dx - dy
            elif step_x:
                x += sx
                err -= dy
            else:
                y += sy
                err += dx
            cells.append((x, y))
        return cells

    def _has_line_of_sight(
        self,
        p0: tuple[int, int],
        p1: tuple[int, int],
        max_allowed_cost: int,
        cost_bytes: bytes | None = None,
    ) -> bool:
        """Check whether every cell on the supercover line between ``p0`` and ``p1`` is safe.

        Streams cells inline with early exit on the first violation for low latency.
        """
        cm = self.costmap
        width = cm.width_cells
        height = cm.height_cells
        buf = cost_bytes if cost_bytes is not None else cm.master_grid.ravel().tobytes()
        limit = min(self.lethal_threshold - 1, max_allowed_cost)

        x0, y0 = p0
        x1, y1 = p1
        if not (0 <= x0 < width and 0 <= y0 < height) or not (0 <= x1 < width and 0 <= y1 < height):
            return False
        if buf[y0 * width + x0] > limit or buf[y1 * width + x1] > limit:
            return False

        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x1 >= x0 else -1
        sy = 1 if y1 >= y0 else -1
        x, y = x0, y0

        if dx == 0:
            for _ in range(dy):
                y += sy
                if buf[y * width + x] > limit:
                    return False
            return True
        if dy == 0:
            row_off = y * width
            for _ in range(dx):
                x += sx
                if buf[row_off + x] > limit:
                    return False
            return True

        err = dx - dy
        while x != x1 or y != y1:
            e2 = 2 * err
            step_x = e2 > -dy
            step_y = e2 < dx
            if step_x and step_y:
                if buf[y * width + (x + sx)] > limit or buf[(y + sy) * width + x] > limit:
                    return False
                x += sx
                y += sy
                err += dx - dy
            elif step_x:
                x += sx
                err -= dy
            else:
                y += sy
                err += dx
            if buf[y * width + x] > limit:
                return False
        return True

    def smooth_path(
        self,
        grid_path: list[tuple[int, int]],
        preserve_clearance: bool = True,
    ) -> list[tuple[int, int]]:
        """Greedy line-of-sight shortcutting on a grid path.

        Never cuts through lethal or inscribed cells. When ``preserve_clearance``
        is True and ``obstacle_weight > 0``, shortcuts are also restricted from
        entering cells with higher inflation cost than the original sub-path.
        """
        n = len(grid_path)
        if n <= 2:
            return list(grid_path)

        cm = self.costmap
        width = cm.width_cells
        cost_bytes = cm.master_grid.ravel().tobytes()
        lethal_limit = self.lethal_threshold - 1
        respect_cost = preserve_clearance and self.obstacle_weight > 0.0
        path_costs = [cost_bytes[y * width + x] for x, y in grid_path]

        smoothed: list[tuple[int, int]] = [grid_path[0]]
        anchor = 0

        while anchor < n - 1:
            # Precompute running max from anchor outward in O(n - anchor)
            if respect_cost:
                run_max = [0] * (n - anchor)
                cur_m = path_costs[anchor]
                run_max[0] = cur_m
                for k in range(1, n - anchor):
                    c = path_costs[anchor + k]
                    if c > cur_m:
                        cur_m = c
                    run_max[k] = cur_m

            farthest = anchor + 1
            for candidate in range(n - 1, anchor + 1, -1):
                allowed = min(lethal_limit, run_max[candidate - anchor]) if respect_cost else lethal_limit
                if self._has_line_of_sight(grid_path[anchor], grid_path[candidate], allowed, cost_bytes):
                    farthest = candidate
                    break

            smoothed.append(grid_path[farthest])
            anchor = farthest

        return smoothed
