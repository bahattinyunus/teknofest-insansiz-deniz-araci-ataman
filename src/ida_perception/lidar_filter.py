"""2D LiDAR scan conversion and marine noise filtering utilities.

Provides pure-NumPy implementations for converting polar laser scans to
Cartesian coordinates, removing water-spray/glint outliers via Statistical
Outlier Removal (SOR), and suppressing transient wave reflections using a
temporal occupancy-grid persistence filter.
"""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np


@dataclass
class LidarScan:
    """Representation of a single 2D planar LiDAR scan in polar coordinates.

    Attributes:
        ranges: 1D array of measured distances in meters.
        angle_min: Start angle of the scan in radians (vessel frame).
        angle_increment: Angular step between consecutive measurements in radians.
        range_min: Minimum valid sensor range in meters.
        range_max: Maximum valid sensor range in meters.
    """

    ranges: np.ndarray
    angle_min: float
    angle_increment: float
    range_min: float = 0.1
    range_max: float = 50.0

    def __post_init__(self) -> None:
        self.ranges = np.asarray(self.ranges, dtype=np.float64).reshape(-1)
        if self.range_min < 0.0:
            raise ValueError(f"range_min must be non-negative, got {self.range_min}")
        if self.range_max <= self.range_min:
            raise ValueError(
                f"range_max ({self.range_max}) must be greater than range_min ({self.range_min})"
            )


def polar_to_cartesian(scan: LidarScan) -> np.ndarray:
    """Convert a 2D polar LiDAR scan into filtered Cartesian (x, y) points.

    Measurements that are non-finite (NaN, +inf, -inf), non-positive, or
    outside ``[scan.range_min, scan.range_max]`` are discarded.

    Args:
        scan: Input ``LidarScan`` instance.

    Returns:
        An ``(N, 2)`` float64 NumPy array of valid ``[x, y]`` coordinates in
        meters. Returns an empty ``(0, 2)`` array if no valid measurements exist.
    """
    n = scan.ranges.shape[0]
    if n == 0:
        return np.empty((0, 2), dtype=np.float64)

    angles = scan.angle_min + np.arange(n, dtype=np.float64) * scan.angle_increment
    valid_mask = (
        np.isfinite(scan.ranges)
        & (scan.ranges > 0.0)
        & (scan.ranges >= scan.range_min)
        & (scan.ranges <= scan.range_max)
    )

    if not np.any(valid_mask):
        return np.empty((0, 2), dtype=np.float64)

    valid_ranges = scan.ranges[valid_mask]
    valid_angles = angles[valid_mask]

    x = valid_ranges * np.cos(valid_angles)
    y = valid_ranges * np.sin(valid_angles)
    return np.column_stack((x, y))


class StatisticalOutlierRemoval:
    """Statistical Outlier Removal (SOR) filter for 2D point clouds.

    For each point, computes the mean Euclidean distance to its ``k_neighbors``
    nearest neighbors using a vectorized NumPy pairwise distance matrix. Points
    whose mean neighbor distance exceeds ``mean + std_ratio * std`` are removed
    as isolated water-spray or sun-glint outliers.
    """

    def __init__(self, k_neighbors: int = 8, std_ratio: float = 1.5) -> None:
        if k_neighbors < 1:
            raise ValueError(f"k_neighbors must be >= 1, got {k_neighbors}")
        if std_ratio < 0.0:
            raise ValueError(f"std_ratio must be >= 0.0, got {std_ratio}")
        self.k_neighbors = k_neighbors
        self.std_ratio = std_ratio

    def filter_with_mask(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Filter outliers and return both the inlier points and boolean mask.

        Args:
            points: ``(N, 2)`` array of 2D Cartesian points.

        Returns:
            A tuple ``(filtered_points, inlier_mask)`` where ``inlier_mask`` is
            a boolean array of shape ``(N,)``.
        """
        pts = np.asarray(points, dtype=np.float64)
        if pts.size == 0:
            return np.empty((0, 2), dtype=np.float64), np.empty((0,), dtype=bool)
        if pts.ndim != 2 or pts.shape[1] != 2:
            raise ValueError(f"points must have shape (N, 2), got {pts.shape}")

        n = pts.shape[0]
        if n <= 1:
            mask = np.ones((n,), dtype=bool)
            return pts.copy(), mask

        k = min(self.k_neighbors, n - 1)

        # Vectorized pairwise Euclidean distance matrix
        diff = pts[:, np.newaxis, :] - pts[np.newaxis, :, :]
        dist_matrix = np.sqrt(np.sum(diff * diff, axis=-1))
        np.fill_diagonal(dist_matrix, np.inf)

        # Extract the k smallest distances per point without full sorting
        knn_dists = np.partition(dist_matrix, k - 1, axis=1)[:, :k]
        mean_dists = np.mean(knn_dists, axis=1)

        global_mean = float(np.mean(mean_dists))
        global_std = float(np.std(mean_dists))
        threshold = global_mean + self.std_ratio * global_std

        inlier_mask = mean_dists <= threshold
        return pts[inlier_mask], inlier_mask

    def filter(self, points: np.ndarray) -> np.ndarray:
        """Remove statistical outliers from a 2D point cloud.

        Args:
            points: ``(N, 2)`` array of 2D Cartesian points.

        Returns:
            Filtered ``(M, 2)`` array containing only inlier points.
        """
        filtered_points, _ = self.filter_with_mask(points)
        return filtered_points


class TemporalPersistenceFilter:
    """Grid-based temporal persistence filter to suppress wave-reflection ghosts.

    Quantizes incoming 2D points onto a uniform Cartesian grid and tracks hit
    counts across consecutive scans. Cells observed repeatedly accumulate hits
    up to ``max_hits``; unobserved cells decay by ``decay`` each scan. Only
    points falling in cells with at least ``min_hits`` are passed through.
    """

    def __init__(
        self,
        cell_size: float = 0.25,
        min_hits: int = 3,
        max_hits: int = 10,
        decay: int = 1,
    ) -> None:
        if cell_size <= 0.0:
            raise ValueError(f"cell_size must be > 0, got {cell_size}")
        if min_hits < 1:
            raise ValueError(f"min_hits must be >= 1, got {min_hits}")
        if max_hits < min_hits:
            raise ValueError(
                f"max_hits ({max_hits}) must be >= min_hits ({min_hits})"
            )
        if decay < 0:
            raise ValueError(f"decay must be >= 0, got {decay}")

        self.cell_size = cell_size
        self.min_hits = min_hits
        self.max_hits = max_hits
        self.decay = decay
        self._cell_hits: dict[tuple[int, int], int] = {}

    def reset(self) -> None:
        """Clear all tracked grid cell hit counts."""
        self._cell_hits.clear()

    def get_persistent_cells(self) -> set[tuple[int, int]]:
        """Return the set of grid cell coordinates currently above ``min_hits``."""
        return {
            cell for cell, hits in self._cell_hits.items() if hits >= self.min_hits
        }

    def update(self, points: np.ndarray) -> np.ndarray:
        """Update temporal cell counts with a new scan and return persistent points.

        Args:
            points: ``(N, 2)`` array of 2D Cartesian points from the current scan.

        Returns:
            ``(M, 2)`` array of points belonging to persistent grid cells.
        """
        pts = np.asarray(points, dtype=np.float64)
        if pts.size == 0:
            pts = np.empty((0, 2), dtype=np.float64)
        elif pts.ndim != 2 or pts.shape[1] != 2:
            raise ValueError(f"points must have shape (N, 2), got {pts.shape}")

        observed_cells: set[tuple[int, int]] = set()
        point_cells: list[tuple[int, int]] = []

        if pts.shape[0] > 0:
            grid_coords = np.floor(pts / self.cell_size).astype(np.int64)
            for ix, iy in grid_coords:
                cell = (int(ix), int(iy))
                point_cells.append(cell)
                observed_cells.add(cell)

        # Decay previously tracked cells not seen in this scan
        if self.decay > 0:
            to_delete: list[tuple[int, int]] = []
            for cell, hits in self._cell_hits.items():
                if cell not in observed_cells:
                    new_hits = hits - self.decay
                    if new_hits <= 0:
                        to_delete.append(cell)
                    else:
                        self._cell_hits[cell] = new_hits
            for cell in to_delete:
                del self._cell_hits[cell]

        # Increment hit counts for currently observed cells
        for cell in observed_cells:
            prev = self._cell_hits.get(cell, 0)
            self._cell_hits[cell] = min(prev + 1, self.max_hits)

        if pts.shape[0] == 0:
            return np.empty((0, 2), dtype=np.float64)

        persistent_mask = np.array(
            [self._cell_hits.get(cell, 0) >= self.min_hits for cell in point_cells],
            dtype=bool,
        )
        return pts[persistent_mask]
