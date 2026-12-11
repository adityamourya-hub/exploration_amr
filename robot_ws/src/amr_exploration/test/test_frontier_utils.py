"""Unit tests for frontier detection and completion logic (no ROS needed).

    cd src/amr_exploration && python3 -m pytest -q test/
"""
import numpy as np
import pytest

from amr_exploration.frontier_utils import (
    UNKNOWN, CompletionTracker, analyze_map, cluster_frontiers, find_frontier_mask)

RES = 0.05


def closed_room(n=40):
    """Fully explored room: free inside, walls around, nothing unknown."""
    g = np.zeros((n, n), dtype=np.int8)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 100
    return g


def test_fully_explored_room_has_no_frontiers():
    stats = analyze_map(closed_room(), RES)
    assert stats.frontier_cells == 0
    assert stats.n_clusters == 0


def test_half_unknown_room_gives_one_frontier_line():
    g = closed_room(40)
    g[1:-1, 20:-1] = UNKNOWN            # right half not seen yet
    mask = find_frontier_mask(g)
    # frontier = column 19 (free) next to column 20 (unknown), rows 1..38
    assert mask[:, 19].sum() == 38
    assert mask.sum() == 38
    stats = analyze_map(g, RES, min_frontier_size_m=0.5)
    assert stats.n_clusters == 1
    assert stats.clusters[0].size_cells == 38
    # centroid should be at column 19 -> x = (19 + 0.5) * 0.05
    assert stats.clusters[0].centroid_xy[0] == pytest.approx(19.5 * RES)


def test_occupied_cells_next_to_unknown_are_not_frontiers():
    g = np.full((10, 10), UNKNOWN, dtype=np.int8)
    g[5, 5] = 100                       # a wall cell seen through unknown
    assert find_frontier_mask(g).sum() == 0


def test_map_border_is_not_a_frontier():
    g = np.zeros((10, 10), dtype=np.int8)   # all free, no unknown anywhere
    assert find_frontier_mask(g).sum() == 0


def test_small_frontiers_are_filtered_by_size():
    g = closed_room(40)
    g[10, 30] = UNKNOWN                 # a single-pixel hole: scan noise around clutter
    mask = find_frontier_mask(g)
    assert mask.sum() == 4              # its 4 free neighbours
    assert cluster_frontiers(mask, RES, min_cells=1)       # found when not filtered
    assert analyze_map(g, RES, min_frontier_size_m=0.5).n_clusters == 0   # 0.5 m = 10 cells


def test_two_separate_frontiers_are_two_clusters():
    g = closed_room(60)
    g[1:20, 40:59] = UNKNOWN            # unknown pocket top-right
    g[40:59, 1:20] = UNKNOWN            # unknown pocket bottom-left
    stats = analyze_map(g, RES, min_frontier_size_m=0.5)
    assert stats.n_clusters == 2


def test_origin_offset_is_applied_to_centroid():
    g = closed_room(40)
    g[1:-1, 20:-1] = UNKNOWN
    stats = analyze_map(g, RES, origin_xy=(-10.0, -5.0))
    x, y = stats.clusters[0].centroid_xy
    assert x == pytest.approx(-10.0 + 19.5 * RES)
    assert y == pytest.approx(-5.0 + 20.0 * RES)   # rows 1..38 -> mean row 19.5 -> +0.5 cell


def test_known_area():
    g = closed_room(40)
    g[:, 20:] = UNKNOWN
    stats = analyze_map(g, RES)
    assert stats.known_area_m2 == pytest.approx(40 * 20 * RES * RES)


class TestCompletionTracker:

    def test_never_done_during_warmup_even_without_frontiers(self):
        t = CompletionTracker(warmup_s=30, stall_timeout_s=90)
        assert not t.update(0.0, 1.0, 0)
        assert not t.update(10.0, 1.0, 0)
        assert not t.update(29.0, 1.0, 0)

    def test_done_when_no_frontiers_after_warmup(self):
        t = CompletionTracker(warmup_s=30, stall_timeout_s=90)
        t.update(0.0, 1.0, 3)
        assert t.update(31.0, 50.0, 0)
        assert 'no frontiers' in t.reason

    def test_done_when_map_stalls_with_unreachable_frontiers(self):
        t = CompletionTracker(warmup_s=30, stall_timeout_s=90, min_area_gain_m2=0.5)
        t.update(0.0, 10.0, 2)
        t.update(40.0, 60.0, 2)                  # growing
        assert not t.update(100.0, 60.2, 2)      # +0.2 m^2 is below min gain: stall clock runs from t=40
        assert t.update(131.0, 60.3, 2)          # 91 s without real growth
        assert 'stopped growing' in t.reason

    def test_growth_resets_stall_clock(self):
        t = CompletionTracker(warmup_s=0, stall_timeout_s=90, min_area_gain_m2=0.5)
        t.update(0.0, 10.0, 2)
        assert not t.update(80.0, 10.0, 2)
        assert not t.update(85.0, 20.0, 2)       # growth at t=85
        assert not t.update(170.0, 20.0, 2)
        assert t.update(176.0, 20.0, 2)
