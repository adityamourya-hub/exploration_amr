"""ROS-free frontier analysis and exploration-completion logic.

Kept free of rclpy so it can be unit-tested with plain pytest and reused offline
(for example on a map loaded from a .pgm file).

Definitions
-----------
* free cell      : 0 <= occupancy <= free_max   (slam_toolbox publishes 0 for free)
* unknown cell   : occupancy == -1
* frontier cell  : a free cell with at least one 4-connected unknown neighbour
* frontier       : an 8-connected cluster of frontier cells

Why the explore_lite node is not enough to decide "done"
--------------------------------------------------------
explore_lite stops sending goals when it has no *reachable* frontier left, but it also
blacklists frontiers it failed to reach. A frontier behind a shelf that is 0.5 m from a
wall can stay in the map forever. So completion is declared when EITHER
  (a) no frontier cluster is larger than min_frontier_size, OR
  (b) the known area has not grown by min_area_gain for stall_timeout seconds.
(b) is what actually fires in cluttered maps, and is the honest definition of
"nothing left that this robot can reach".
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np
from scipy import ndimage

UNKNOWN = -1
DEFAULT_FREE_MAX = 25

_EIGHT_CONNECTED = np.ones((3, 3), dtype=bool)


@dataclass
class FrontierCluster:
    size_cells: int
    centroid_xy: Tuple[float, float]  # metres, map frame

    def length_m(self, resolution: float) -> float:
        """Rough frontier length: number of cells times cell size."""
        return self.size_cells * resolution


@dataclass
class MapStats:
    known_cells: int
    free_cells: int
    occupied_cells: int
    frontier_cells: int
    known_area_m2: float
    clusters: List[FrontierCluster] = field(default_factory=list)

    @property
    def n_clusters(self) -> int:
        return len(self.clusters)


def grid_from_msg_data(data, width: int, height: int) -> np.ndarray:
    """OccupancyGrid.data is row-major, row 0 at the map origin (bottom-left)."""
    return np.asarray(data, dtype=np.int8).reshape(height, width)


def find_frontier_mask(grid: np.ndarray, free_max: int = DEFAULT_FREE_MAX) -> np.ndarray:
    """Boolean mask of frontier cells. Vectorised: O(cells), no Python loops."""
    free = (grid >= 0) & (grid <= free_max)
    unknown = grid == UNKNOWN
    # Pad with "not unknown" so the map border itself never counts as a frontier.
    p = np.pad(unknown, 1, constant_values=False)
    unknown_neighbour = p[:-2, 1:-1] | p[2:, 1:-1] | p[1:-1, :-2] | p[1:-1, 2:]
    return free & unknown_neighbour


def cluster_frontiers(
    mask: np.ndarray,
    resolution: float,
    origin_xy: Tuple[float, float] = (0.0, 0.0),
    min_cells: int = 1,
) -> List[FrontierCluster]:
    """Group frontier cells into 8-connected clusters and drop the small ones."""
    labels, n = ndimage.label(mask, structure=_EIGHT_CONNECTED)
    if n == 0:
        return []
    sizes = np.bincount(labels.ravel())[1:]          # skip background label 0
    keep = np.nonzero(sizes >= min_cells)[0] + 1      # label ids to keep
    if keep.size == 0:
        return []
    centroids = ndimage.center_of_mass(mask, labels, keep.tolist())
    ox, oy = origin_xy
    clusters = []
    for label_id, (row, col) in zip(keep, centroids):
        x = ox + (col + 0.5) * resolution
        y = oy + (row + 0.5) * resolution
        clusters.append(FrontierCluster(int(sizes[label_id - 1]), (float(x), float(y))))
    clusters.sort(key=lambda c: c.size_cells, reverse=True)
    return clusters


def analyze_map(
    grid: np.ndarray,
    resolution: float,
    origin_xy: Tuple[float, float] = (0.0, 0.0),
    min_frontier_size_m: float = 0.5,
    free_max: int = DEFAULT_FREE_MAX,
) -> MapStats:
    known = grid != UNKNOWN
    free = known & (grid <= free_max)
    occupied = known & (grid > free_max)
    mask = find_frontier_mask(grid, free_max)
    min_cells = max(1, int(round(min_frontier_size_m / resolution)))
    clusters = cluster_frontiers(mask, resolution, origin_xy, min_cells)
    return MapStats(
        known_cells=int(known.sum()),
        free_cells=int(free.sum()),
        occupied_cells=int(occupied.sum()),
        frontier_cells=int(mask.sum()),
        known_area_m2=float(known.sum()) * resolution * resolution,
        clusters=clusters,
    )


class CompletionTracker:
    """Decides when exploration is finished. Pure logic: feed it (time, stats)."""

    def __init__(self, warmup_s: float = 30.0, stall_timeout_s: float = 90.0,
                 min_area_gain_m2: float = 0.5):
        self.warmup_s = warmup_s
        self.stall_timeout_s = stall_timeout_s
        self.min_area_gain_m2 = min_area_gain_m2
        self._t0: Optional[float] = None
        self._last_growth_t: Optional[float] = None
        self._best_area = 0.0
        self.done = False
        self.reason = ''

    def update(self, t: float, known_area_m2: float, n_clusters: int) -> bool:
        if self.done:
            return True
        if self._t0 is None:
            self._t0 = t
            self._last_growth_t = t
            self._best_area = known_area_m2
            return False

        if known_area_m2 >= self._best_area + self.min_area_gain_m2:
            self._best_area = known_area_m2
            self._last_growth_t = t

        if t - self._t0 < self.warmup_s:
            return False  # SLAM needs a few scans before the frontier count means anything

        if n_clusters == 0:
            self.done, self.reason = True, 'no frontiers above min size remain'
        elif t - self._last_growth_t >= self.stall_timeout_s:
            self.done = True
            self.reason = (f'map stopped growing for {t - self._last_growth_t:.0f}s '
                           f'({n_clusters} unreachable frontier(s) left)')
        return self.done
