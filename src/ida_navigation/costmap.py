"""2D layered costmap with precomputed obstacle inflation for SUNGUR-D ASV.

Implements ROS2 Nav2-compatible costmap semantics in pure Python + NumPy:
- Separate static and dynamic occupancy layers (uint8, 0..254)
- Precomputed InflationLayer kernel (exponential or inverse-distance decay)
  so obstacle proximity penalty w(n) is stored directly in cell costs for O(1) lookup
- Marine noise decay on the dynamic layer
- Rolling-window slicing for local obstacle avoidance
"""

from __future__ import annotations

import math
from typing import Iterable, Sequence

import numpy as np

FREE_SPACE: int = 0
INSCRIBED_INFLATED_OBSTACLE: int = 253
LETHAL_OBSTACLE: int = 254


class InflationLayer:
    """Precomputed radial inflation kernel for 2D costmaps.

    Cells within ``robot_radius`` of a lethal obstacle receive
    ``INSCRIBED_INFLATED_OBSTACLE`` (253). Cells between ``robot_radius`` and
    ``inflation_radius`` decay monotonically from 252 down to 0 using either
    exponential decay (ROS2 Nav2 standard) or inverse-distance decay.
    """

    def __init__(
        self,
        resolution: float,
        robot_radius: float = 0.5,
        inflation_radius: float = 2.0,
        cost_scaling_factor: float = 3.0,
        decay_mode: str = "exponential",
    ) -> None:
        if resolution <= 0.0:
            raise ValueError("resolution must be positive")
        if robot_radius < 0.0:
            raise ValueError("robot_radius must be non-negative")
        if inflation_radius < robot_radius:
            raise ValueError("inflation_radius must be >= robot_radius")
        if cost_scaling_factor <= 0.0:
            raise ValueError("cost_scaling_factor must be positive")
        if decay_mode not in ("exponential", "inverse_distance"):
            raise ValueError("decay_mode must be 'exponential' or 'inverse_distance'")

        self.resolution = float(resolution)
        self.robot_radius = float(robot_radius)
        self.inflation_radius = float(inflation_radius)
        self.cost_scaling_factor = float(cost_scaling_factor)
        self.decay_mode = decay_mode

        self.cell_inflation_radius = int(math.ceil(self.inflation_radius / self.resolution))
        self.kernel: np.ndarray = self._build_kernel()

    def _build_kernel(self) -> np.ndarray:
        """Build the precomputed uint8 inflation kernel."""
        r = self.cell_inflation_radius
        if r == 0:
            return np.array([[LETHAL_OBSTACLE]], dtype=np.uint8)

        coords = np.arange(-r, r + 1, dtype=np.float64)
        dy, dx = np.meshgrid(coords, coords, indexing="ij")
        dist_m = np.hypot(dx, dy) * self.resolution

        kernel = np.zeros((2 * r + 1, 2 * r + 1), dtype=np.uint8)

        # Smooth decay region: robot_radius < dist <= inflation_radius
        decay_mask = (dist_m > self.robot_radius) & (dist_m <= self.inflation_radius)
        if np.any(decay_mask):
            d_excess = dist_m[decay_mask] - self.robot_radius
            max_inflated = INSCRIBED_INFLATED_OBSTACLE - 1  # 252
            if self.decay_mode == "exponential":
                costs = np.rint(max_inflated * np.exp(-self.cost_scaling_factor * d_excess))
            else:
                span = max(self.inflation_radius - self.robot_radius, 1e-6)
                taper = np.clip(1.0 - d_excess / span, 0.0, 1.0)
                inv = 1.0 / (1.0 + self.cost_scaling_factor * d_excess)
                costs = np.rint(max_inflated * inv * taper)
            kernel[decay_mask] = np.clip(costs, 0, max_inflated).astype(np.uint8)

        # Inscribed region: 0 < dist <= robot_radius
        inscribed_mask = (dist_m > 0.0) & (dist_m <= self.robot_radius)
        kernel[inscribed_mask] = INSCRIBED_INFLATED_OBSTACLE

        # Exact obstacle center
        kernel[r, r] = LETHAL_OBSTACLE
        return kernel

    def inflate(
        self,
        occupancy_grid: np.ndarray,
        lethal_threshold: int = LETHAL_OBSTACLE,
    ) -> np.ndarray:
        """Apply the precomputed inflation kernel to all lethal cells in ``occupancy_grid``.

        Non-lethal cells already present in ``occupancy_grid`` (e.g., decayed
        dynamic readings) are preserved via elementwise maximum.
        """
        r = self.cell_inflation_radius
        if r == 0:
            return occupancy_grid.copy()

        obs_y, obs_x = np.nonzero(occupancy_grid >= lethal_threshold)
        if obs_y.size == 0:
            return occupancy_grid.copy()

        padded = np.pad(occupancy_grid, r, mode="constant", constant_values=FREE_SPACE)
        k_h, k_w = self.kernel.shape
        kernel = self.kernel

        for y, x in zip(obs_y.tolist(), obs_x.tolist()):
            region = padded[y : y + k_h, x : x + k_w]
            np.maximum(region, kernel, out=region)

        return padded[r : r + occupancy_grid.shape[0], r : r + occupancy_grid.shape[1]].copy()


class Costmap2D:
    """Layered 2D costmap with static, dynamic, and precomputed inflation layers.

    Grid indexing follows ``grid[gy, gx]`` where ``gx`` maps to world ``x``
    and ``gy`` maps to world ``y``.
    """

    def __init__(
        self,
        width_m: float,
        height_m: float,
        resolution: float = 0.25,
        origin_x: float = 0.0,
        origin_y: float = 0.0,
        robot_radius: float = 0.5,
        inflation_radius: float = 2.0,
        cost_scaling_factor: float = 3.0,
        decay_mode: str = "exponential",
    ) -> None:
        if width_m <= 0.0 or height_m <= 0.0:
            raise ValueError("width_m and height_m must be positive")
        if resolution <= 0.0:
            raise ValueError("resolution must be positive")

        self.width_m = float(width_m)
        self.height_m = float(height_m)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)

        self.width_cells = max(1, int(round(self.width_m / self.resolution)))
        self.height_cells = max(1, int(round(self.height_m / self.resolution)))

        shape = (self.height_cells, self.width_cells)
        self.static_layer: np.ndarray = np.zeros(shape, dtype=np.uint8)
        self.dynamic_layer: np.ndarray = np.zeros(shape, dtype=np.uint8)

        self.inflation_layer = InflationLayer(
            resolution=self.resolution,
            robot_radius=robot_radius,
            inflation_radius=inflation_radius,
            cost_scaling_factor=cost_scaling_factor,
            decay_mode=decay_mode,
        )

        self._static_inflated: np.ndarray = np.zeros(shape, dtype=np.uint8)
        self._dynamic_inflated: np.ndarray = np.zeros(shape, dtype=np.uint8)
        self._master_grid: np.ndarray = np.zeros(shape, dtype=np.uint8)
        self._static_dirty: bool = False
        self._dynamic_dirty: bool = False

    # ------------------------------------------------------------------
    # Coordinate transforms
    # ------------------------------------------------------------------

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        """Convert world coordinates ``(x, y)`` [m] to grid indices ``(gx, gy)``."""
        gx = int(math.floor((x - self.origin_x) / self.resolution))
        gy = int(math.floor((y - self.origin_y) / self.resolution))
        return gx, gy

    def grid_to_world(self, gx: int, gy: int) -> tuple[float, float]:
        """Convert grid indices ``(gx, gy)`` to cell-center world coordinates ``(x, y)`` [m]."""
        x = self.origin_x + (gx + 0.5) * self.resolution
        y = self.origin_y + (gy + 0.5) * self.resolution
        return x, y

    def in_bounds(self, gx: int, gy: int) -> bool:
        """Return True if grid cell ``(gx, gy)`` lies inside the costmap."""
        return 0 <= gx < self.width_cells and 0 <= gy < self.height_cells

    def world_in_bounds(self, x: float, y: float) -> bool:
        """Return True if world point ``(x, y)`` lies inside the costmap."""
        gx, gy = self.world_to_grid(x, y)
        return self.in_bounds(gx, gy)

    # ------------------------------------------------------------------
    # Layer updates
    # ------------------------------------------------------------------

    def _stamp_obstacles(
        self,
        layer: np.ndarray,
        obstacles: Iterable[Sequence[float]] | np.ndarray,
        cost: int = LETHAL_OBSTACLE,
    ) -> None:
        """Mark point ``(x, y)`` or circular ``(x, y, radius)`` obstacles on ``layer``."""
        cost_val = int(np.clip(cost, FREE_SPACE, LETHAL_OBSTACLE))
        for obs in obstacles:
            n = len(obs)
            if n < 2:
                raise ValueError("Each obstacle must be (x, y) or (x, y, radius)")
            ox, oy = float(obs[0]), float(obs[1])
            radius = float(obs[2]) if n >= 3 else 0.0

            if radius <= 0.0:
                gx, gy = self.world_to_grid(ox, oy)
                if self.in_bounds(gx, gy) and cost_val > layer[gy, gx]:
                    layer[gy, gx] = cost_val
            else:
                cx, cy = self.world_to_grid(ox, oy)
                r_cells = int(math.ceil(radius / self.resolution))
                x0 = max(0, cx - r_cells)
                x1 = min(self.width_cells - 1, cx + r_cells)
                y0 = max(0, cy - r_cells)
                y1 = min(self.height_cells - 1, cy + r_cells)
                if x0 > x1 or y0 > y1:
                    continue

                xs = self.origin_x + (np.arange(x0, x1 + 1, dtype=np.float64) + 0.5) * self.resolution
                ys = self.origin_y + (np.arange(y0, y1 + 1, dtype=np.float64) + 0.5) * self.resolution
                yy, xx = np.meshgrid(ys, xs, indexing="ij")
                mask = (xx - ox) ** 2 + (yy - oy) ** 2 <= radius ** 2
                # Always mark the center cell if it is inside the map
                if self.in_bounds(cx, cy):
                    mask[cy - y0, cx - x0] = True
                region = layer[y0 : y1 + 1, x0 : x1 + 1]
                region[mask] = np.maximum(region[mask], cost_val)

    def update_static_obstacles(
        self,
        obstacles: Iterable[Sequence[float]] | np.ndarray,
        cost: int = LETHAL_OBSTACLE,
        clear_existing: bool = False,
    ) -> None:
        """Add or replace static obstacles ``(x, y)`` or ``(x, y, radius)``."""
        if clear_existing:
            self.static_layer.fill(FREE_SPACE)
        self._stamp_obstacles(self.static_layer, obstacles, cost=cost)
        self._static_dirty = True

    def update_dynamic_obstacles(
        self,
        obstacles: Iterable[Sequence[float]] | np.ndarray,
        cost: int = LETHAL_OBSTACLE,
        clear_existing: bool = False,
    ) -> None:
        """Add or replace dynamic obstacles ``(x, y)`` or ``(x, y, radius)``."""
        if clear_existing:
            self.dynamic_layer.fill(FREE_SPACE)
        self._stamp_obstacles(self.dynamic_layer, obstacles, cost=cost)
        self._dynamic_dirty = True

    def clear_static_layer(self) -> None:
        """Clear all cells in the static layer."""
        self.static_layer.fill(FREE_SPACE)
        self._static_inflated.fill(FREE_SPACE)
        self._static_dirty = False
        self._recombine_master()

    def clear_dynamic_layer(self) -> None:
        """Clear all cells in the dynamic layer."""
        self.dynamic_layer.fill(FREE_SPACE)
        self._dynamic_inflated.fill(FREE_SPACE)
        self._dynamic_dirty = False
        self._recombine_master()

    def decay_dynamic_layer(self, factor: float) -> None:
        """Decay dynamic obstacle costs by ``factor`` in ``[0.0, 1.0]`` for marine noise clearing.

        Transient wave clutter or spray detections fade over consecutive cycles
        while persistently observed obstacles remain lethal when refreshed.
        """
        if not (0.0 <= factor <= 1.0):
            raise ValueError("decay factor must be in [0.0, 1.0]")
        if factor == 0.0:
            self.clear_dynamic_layer()
            return
        if factor == 1.0:
            return

        decayed = np.floor(self.dynamic_layer.astype(np.float32) * factor).astype(np.uint8)
        self.dynamic_layer = decayed
        self._dynamic_dirty = True

    # ------------------------------------------------------------------
    # Master grid access (O(1) lookup once synchronized)
    # ------------------------------------------------------------------

    def _recombine_master(self) -> None:
        np.maximum(self._static_inflated, self._dynamic_inflated, out=self._master_grid)

    def update_master_grid(self) -> np.ndarray:
        """Synchronize inflation layers and return the combined uint8 master grid."""
        changed = False
        if self._static_dirty:
            self._static_inflated = self.inflation_layer.inflate(self.static_layer)
            self._static_dirty = False
            changed = True
        if self._dynamic_dirty:
            self._dynamic_inflated = self.inflation_layer.inflate(self.dynamic_layer)
            self._dynamic_dirty = False
            changed = True
        if changed:
            self._recombine_master()
        return self._master_grid

    @property
    def master_grid(self) -> np.ndarray:
        """Combined uint8 costmap (static + dynamic + inflation)."""
        return self.update_master_grid()

    def get_cost(self, gx: int, gy: int) -> int:
        """Return O(1) precomputed cost at grid cell ``(gx, gy)`` (254 if out of bounds)."""
        if not self.in_bounds(gx, gy):
            return LETHAL_OBSTACLE
        return int(self.master_grid[gy, gx])

    def get_cost_world(self, x: float, y: float) -> int:
        """Return precomputed cost at world coordinates ``(x, y)``."""
        gx, gy = self.world_to_grid(x, y)
        return self.get_cost(gx, gy)

    def is_traversable(
        self,
        gx: int,
        gy: int,
        lethal_threshold: int = INSCRIBED_INFLATED_OBSTACLE,
    ) -> bool:
        """Return True if cell ``(gx, gy)`` is in bounds and below ``lethal_threshold``."""
        if not self.in_bounds(gx, gy):
            return False
        return int(self.master_grid[gy, gx]) < lethal_threshold

    # ------------------------------------------------------------------
    # Rolling local window
    # ------------------------------------------------------------------

    def get_local_window(
        self,
        center_x: float,
        center_y: float,
        window_size_m: float,
    ) -> Costmap2D:
        """Extract a rolling-window ``Costmap2D`` centered around ``(center_x, center_y)``.

        Grid cell alignment and precomputed inflated costs are preserved directly
        without re-running inflation. Cells outside the global map remain free (0).
        """
        if window_size_m <= 0.0:
            raise ValueError("window_size_m must be positive")

        master = self.update_master_grid()

        half_cells = max(1, int(round((window_size_m * 0.5) / self.resolution)))
        win_cells = 2 * half_cells
        cx, cy = self.world_to_grid(center_x, center_y)

        gx0 = cx - half_cells
        gy0 = cy - half_cells
        gx1 = gx0 + win_cells
        gy1 = gy0 + win_cells

        win_origin_x = self.origin_x + gx0 * self.resolution
        win_origin_y = self.origin_y + gy0 * self.resolution

        local = Costmap2D(
            width_m=win_cells * self.resolution,
            height_m=win_cells * self.resolution,
            resolution=self.resolution,
            origin_x=win_origin_x,
            origin_y=win_origin_y,
            robot_radius=self.inflation_layer.robot_radius,
            inflation_radius=self.inflation_layer.inflation_radius,
            cost_scaling_factor=self.inflation_layer.cost_scaling_factor,
            decay_mode=self.inflation_layer.decay_mode,
        )

        # Compute overlap between [gx0, gx1) x [gy0, gy1) and [0, width) x [0, height)
        src_x0 = max(0, gx0)
        src_y0 = max(0, gy0)
        src_x1 = min(self.width_cells, gx1)
        src_y1 = min(self.height_cells, gy1)

        if src_x0 < src_x1 and src_y0 < src_y1:
            dst_x0 = src_x0 - gx0
            dst_y0 = src_y0 - gy0
            dst_x1 = dst_x0 + (src_x1 - src_x0)
            dst_y1 = dst_y0 + (src_y1 - src_y0)

            local.static_layer[dst_y0:dst_y1, dst_x0:dst_x1] = self.static_layer[
                src_y0:src_y1, src_x0:src_x1
            ]
            local.dynamic_layer[dst_y0:dst_y1, dst_x0:dst_x1] = self.dynamic_layer[
                src_y0:src_y1, src_x0:src_x1
            ]
            local._static_inflated[dst_y0:dst_y1, dst_x0:dst_x1] = self._static_inflated[
                src_y0:src_y1, src_x0:src_x1
            ]
            local._dynamic_inflated[dst_y0:dst_y1, dst_x0:dst_x1] = self._dynamic_inflated[
                src_y0:src_y1, src_x0:src_x1
            ]
            local._master_grid[dst_y0:dst_y1, dst_x0:dst_x1] = master[
                src_y0:src_y1, src_x0:src_x1
            ]

        local._static_dirty = False
        local._dynamic_dirty = False
        return local
