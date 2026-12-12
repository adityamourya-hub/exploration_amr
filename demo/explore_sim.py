#!/usr/bin/env python3
"""Offline 2D demo of the exploration logic in amr_exploration/frontier_utils.py.

What is real here
  * the world: every box in robot_ws/src/amr_description/worlds/cluttered_warehouse.sdf,
    rasterised at 5 cm
  * the lidar: 360 rays, 0.12-8.0 m, as in amr.urdf.xacro, spawn pose (0, 0)
  * frontier detection, clustering and the "am I done?" decision: the repo's own
    analyze_map() and CompletionTracker with the launch-file parameters
    (min_frontier_size 0.5 m, warmup 30 s, stall timeout 90 s, min area gain 0.5 m^2)
  * goal choice uses the explore.yaml scoring (potential_scale 3.0, gain_scale 1.0)

What is simplified (this is NOT Gazebo + slam_toolbox + Nav2)
  * mapping assumes perfect odometry (ray-cast occupancy grid, no scan matching)
  * navigation is grid A* on the known map, inflated by 0.22 m, at 0.3 m/s

Usage:  python3 demo/explore_sim.py --out docs/demo
Writes exploration.gif, exploration_final.png and prints a run log.
"""
import argparse
import heapq
import math
import os
import re
import sys
import time

import cv2
import numpy as np
from scipy import ndimage

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "robot_ws/src/amr_exploration"))
from amr_exploration.frontier_utils import UNKNOWN, CompletionTracker, analyze_map, find_frontier_mask  # noqa: E402

RES = 0.05
X0, Y0, X1, Y1 = -6.3, -5.3, 6.3, 5.3
W, H = int(round((X1 - X0) / RES)), int(round((Y1 - Y0) / RES))
LIDAR_MIN, LIDAR_MAX, N_RAYS = 0.12, 8.0, 360
SPEED, DT = 0.30, 0.25            # m/s, s
INFLATE_M = 0.22
POTENTIAL_SCALE, GAIN_SCALE = 3.0, 1.0


def world_to_cell(x, y):
    return int((y - Y0) / RES), int((x - X0) / RES)


def cell_to_world(r, c):
    return X0 + (c + 0.5) * RES, Y0 + (r + 0.5) * RES


def load_world(sdf_path):
    """Rasterise every <link> box of the warehouse model into a boolean occupancy grid."""
    txt = open(sdf_path).read()
    occ = np.zeros((H, W), dtype=bool)
    model = txt[txt.find('<model name="warehouse">'):]
    n = 0
    for link in re.finditer(r"<link name=\"([^\"]+)\">(.*?)</link>", model, re.S):
        body = link.group(2)
        p = re.search(r"<pose>([^<]+)</pose>", body)
        s = re.search(r"<box><size>([^<]+)</size></box>", body)
        if not (p and s):
            continue
        x, y, _, _, _, yaw = map(float, p.group(1).split())
        sx, sy, _ = map(float, s.group(1).split())
        rr, cc = np.mgrid[0:H, 0:W]
        wx, wy = X0 + (cc + 0.5) * RES - x, Y0 + (rr + 0.5) * RES - y
        lx = math.cos(yaw) * wx + math.sin(yaw) * wy
        ly = -math.sin(yaw) * wx + math.cos(yaw) * wy
        occ |= (np.abs(lx) <= sx / 2) & (np.abs(ly) <= sy / 2)
        n += 1
    return occ, n


def scan(truth, x, y, known):
    """Cast N_RAYS rays; mark free cells along each ray and the hit cell occupied."""
    angles = np.linspace(-math.pi, math.pi, N_RAYS, endpoint=False)
    steps = np.arange(LIDAR_MIN, LIDAR_MAX, RES * 0.5)
    xs = x + np.outer(np.cos(angles), steps)
    ys = y + np.outer(np.sin(angles), steps)
    rows = ((ys - Y0) / RES).astype(int)
    cols = ((xs - X0) / RES).astype(int)
    inside = (rows >= 0) & (rows < H) & (cols >= 0) & (cols < W)
    rows_c, cols_c = np.clip(rows, 0, H - 1), np.clip(cols, 0, W - 1)
    hit = truth[rows_c, cols_c] & inside
    first = np.where(hit.any(1), hit.argmax(1), len(steps))
    for i in range(N_RAYS):
        k = first[i]
        rr, cc = rows_c[i, :k][inside[i, :k]], cols_c[i, :k][inside[i, :k]]
        known[rr, cc] = np.where(known[rr, cc] == 100, 100, 0)
        if k < len(steps):
            known[rows_c[i, k], cols_c[i, k]] = 100


def astar(free, start, goal_mask):
    """4/8-connected A* on a boolean free mask to any cell in goal_mask."""
    goals = np.argwhere(goal_mask)
    if len(goals) == 0:
        return None
    gr, gc = goals.mean(0)
    h = lambda r, c: math.hypot(r - gr, c - gc) * 0.5  # noqa: E731  (admissible-ish, goal set)
    openq = [(h(*start), 0.0, start)]
    came = {start: None}
    cost = {start: 0.0}
    nb = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1), (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    while openq:
        _, g, cur = heapq.heappop(openq)
        if goal_mask[cur]:
            path = []
            while cur is not None:
                path.append(cur)
                cur = came[cur]
            return path[::-1]
        if g > cost[cur]:
            continue
        r, c = cur
        for dr, dc, w in nb:
            n = (r + dr, c + dc)
            if 0 <= n[0] < H and 0 <= n[1] < W and (free[n] or goal_mask[n]):
                ng = g + w
                if ng < cost.get(n, 1e18):
                    cost[n] = ng
                    came[n] = cur
                    heapq.heappush(openq, (ng + h(*n), ng, n))
    return None


def render(truth, known, path_xy, pose, clusters_cells, goal, t, stats, done_msg, scale=3):
    img = np.full((H, W, 3), (60, 60, 60), np.uint8)              # unknown: dark grey
    img[known == 0] = (235, 235, 235)                                # free: light
    img[known == 100] = (40, 40, 40)                                 # occupied: black
    ghost = truth & (known == UNKNOWN)
    img[ghost] = (85, 85, 95)                                        # unseen obstacles (faint)
    img[clusters_cells] = (0, 170, 255)                              # frontier cells: orange (BGR)
    img = cv2.flip(img, 0)                                           # row 0 = bottom in the map frame
    img = cv2.resize(img, (W * scale, H * scale), interpolation=cv2.INTER_NEAREST)
    to_px = lambda x, y: (int((x - X0) / RES * scale), int((H - (y - Y0) / RES) * scale))  # noqa: E731
    if len(path_xy) > 1:
        pts = np.array([to_px(x, y) for x, y in path_xy], np.int32)
        cv2.polylines(img, [pts], False, (200, 120, 30), 2, cv2.LINE_AA)
    if goal is not None:
        cv2.drawMarker(img, to_px(*goal), (60, 60, 230), cv2.MARKER_TILTED_CROSS, 18, 3, cv2.LINE_AA)
    x, y, th = pose
    cv2.circle(img, to_px(x, y), 8, (50, 160, 50), -1, cv2.LINE_AA)
    cv2.line(img, to_px(x, y), to_px(x + 0.35 * math.cos(th), y + 0.35 * math.sin(th)), (20, 90, 20), 3, cv2.LINE_AA)
    bar = np.full((100, img.shape[1], 3), (30, 30, 34), np.uint8)
    lx = 12
    for col, name in [((235, 235, 235), "free"), ((40, 40, 40), "occupied"), ((60, 60, 60), "unknown"),
                      ((0, 170, 255), "frontier"), ((200, 120, 30), "path"), ((60, 60, 230), "goal"), ((50, 160, 50), "robot")]:
        cv2.rectangle(bar, (lx, 76), (lx + 14, 90), col, -1)
        cv2.rectangle(bar, (lx, 76), (lx + 14, 90), (150, 150, 150), 1)
        cv2.putText(bar, name, (lx + 20, 89), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)
        lx += 32 + int(len(name) * 9.5)
    txt1 = f"t = {t:5.1f} s   known area {stats.known_area_m2:5.1f} m^2   frontier clusters >= 0.5 m: {stats.n_clusters}"
    cv2.putText(bar, txt1, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (230, 230, 230), 1, cv2.LINE_AA)
    txt2 = done_msg or "exploring: goal = best frontier by explore.yaml score (distance x3 - size)"
    cv2.putText(bar, txt2, (12, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (120, 220, 140) if done_msg else (180, 180, 190), 1, cv2.LINE_AA)
    return np.vstack([img, bar])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "docs/demo"))
    ap.add_argument("--max-time", type=float, default=900.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    t_wall = time.time()

    truth, nboxes = load_world(os.path.join(ROOT, "robot_ws/src/amr_description/worlds/cluttered_warehouse.sdf"))
    print(f"world: {nboxes} boxes from cluttered_warehouse.sdf -> {W}x{H} grid at {RES} m")
    known = np.full((H, W), UNKNOWN, np.int8)
    x, y, th = 0.0, 0.0, 0.0
    tracker = CompletionTracker(warmup_s=30.0, stall_timeout_s=90.0, min_area_gain_m2=0.5)
    infl = int(math.ceil(INFLATE_M / RES))
    disk = np.hypot(*np.mgrid[-infl:infl + 1, -infl:infl + 1]) <= infl
    t, path, plan, goal, blacklist = 0.0, [(x, y)], [], None, []
    frames, last_frame_t, done_msg, next_check = [], -99.0, "", 0.0
    stats = None
    n_goals = 0
    last_plan_t = 0.0
    while t < a.max_time:
        scan(truth, x, y, known)
        if t >= next_check:                                    # monitor check period 2 s
            next_check += 2.0
            stats = analyze_map(known, RES, (X0, Y0), min_frontier_size_m=0.5)
            if tracker.update(t, stats.known_area_m2, stats.n_clusters):
                done_msg = f"DONE at t = {t:.0f} s: {tracker.reason}"
                print(f"t={t:6.1f}s  CompletionTracker -> done: {tracker.reason}")
                frames.append(render(truth, known, path, (x, y, th), np.zeros_like(truth), None, t, stats, done_msg))
                break
        if not plan:
            stats = analyze_map(known, RES, (X0, Y0), min_frontier_size_m=0.5)
            occ_infl = ndimage.binary_dilation(known == 100, structure=disk)
            free = (known == 0) & ~occ_infl
            fmask = find_frontier_mask(known)
            labels, _ = ndimage.label(fmask, structure=np.ones((3, 3), bool))
            best = None
            for cl in stats.clusters:
                if any(math.hypot(cl.centroid_xy[0] - bx, cl.centroid_xy[1] - by) < 0.4 for bx, by in blacklist):
                    continue
                d = math.hypot(cl.centroid_xy[0] - x, cl.centroid_xy[1] - y)
                score = POTENTIAL_SCALE * d - GAIN_SCALE * cl.size_cells * RES  # explore_lite: both terms in metres
                if best is None or score < best[0]:
                    best = (score, cl)
            if best is None:
                t += DT
                continue
            cl = best[1]
            r, c = world_to_cell(*cl.centroid_xy)
            lab_ids = labels[max(0, r - 6):r + 7, max(0, c - 6):c + 7]
            ids = set(lab_ids[lab_ids > 0].ravel().tolist()) or set(np.unique(labels[labels > 0]).tolist())
            target = np.isin(labels, list(ids)) & ~occ_infl
            target = ndimage.binary_dilation(target, iterations=2) & free
            start = world_to_cell(x, y)
            # the robot may already sit inside the inflation band next to a wall: let it drive out
            sr, sc = start
            k = infl + 2
            win = (slice(max(0, sr - k), sr + k + 1), slice(max(0, sc - k), sc + k + 1))
            lethal = ndimage.binary_dilation(known == 100, iterations=3)  # 0.15 m inscribed radius
            free[win] |= (known[win] == 0) & ~lethal[win]
            free[start] = True
            cells = astar(free, start, target)
            if cells is None or len(cells) < 2:
                blacklist.append(cl.centroid_xy)
                print(f"t={t:6.1f}s  frontier at ({cl.centroid_xy[0]:+.1f}, {cl.centroid_xy[1]:+.1f}) unreachable -> blacklisted")
                continue
            plan = [cell_to_world(*rc) for rc in cells[1:]]
            last_plan_t = t
            if goal is not None and math.hypot(goal[0] - cl.centroid_xy[0], goal[1] - cl.centroid_xy[1]) < 0.6:
                goal = cl.centroid_xy
                continue
            goal = cl.centroid_xy
            n_goals += 1
            print(f"t={t:6.1f}s  goal #{n_goals}: frontier of {cl.size_cells} cells at ({goal[0]:+.1f}, {goal[1]:+.1f}), path {len(plan) * RES:.1f} m")
        # drive along the plan
        step = SPEED * DT
        while plan and step > 0:
            px, py = plan[0]
            d = math.hypot(px - x, py - y)
            if d <= step:
                x, y = px, py
                plan.pop(0)
                step -= d
            else:
                th = math.atan2(py - y, px - x)
                x += step * math.cos(th)
                y += step * math.sin(th)
                step = 0
        path.append((x, y))
        if t - last_plan_t >= 4.0:   # explore_lite planner_frequency 0.25 Hz: re-pick the frontier every 4 s
            plan = []
        t += DT
        if t - last_frame_t >= 2.0:
            fm = find_frontier_mask(known)
            frames.append(render(truth, known, path, (x, y, th), fm, goal, t, stats, ""))
            last_frame_t = t

    final = frames[-1]
    cv2.imwrite(os.path.join(a.out, "exploration_final.png"), final)
    rr, cc = np.mgrid[0:H, 0:W]
    inside = (np.abs(X0 + (cc + 0.5) * RES) < 5.95) & (np.abs(Y0 + (rr + 0.5) * RES) < 4.95)
    floor = inside & ~truth
    seen = floor & (known == 0)
    print(f"mapped {seen.sum() * RES * RES:.1f} of {floor.sum() * RES * RES:.1f} m^2 of obstacle-free floor inside the walls "
          f"({100.0 * seen.sum() / floor.sum():.1f} %); path length "
          f"{sum(math.hypot(b[0] - a_[0], b[1] - a_[1]) for a_, b in zip(path, path[1:])):.1f} m; "
          f"{n_goals} frontier goals")
    # GIF: half-size frames, hold the last one
    from PIL import Image
    pil = [Image.fromarray(cv2.cvtColor(cv2.resize(f, (f.shape[1] * 3 // 4, f.shape[0] * 3 // 4), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)) for f in frames]
    pil += [pil[-1]] * 12
    pil[0].save(os.path.join(a.out, "exploration.gif"), save_all=True, append_images=pil[1:], duration=120, loop=0)
    print(f"wrote {len(frames)} frames -> {a.out}/exploration.gif, exploration_final.png  (wall time {time.time() - t_wall:.0f} s)")


if __name__ == "__main__":
    main()
