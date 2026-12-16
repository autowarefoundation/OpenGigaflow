"""Render one randomly chosen policy vehicle of a .replay.zlib as an mp4: a north-up top view following its slot for the whole episode, with its speed trace below."""

import argparse
import sys
import zlib
from pathlib import Path

import numpy as np


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("replay_path", type=Path)
    parser.add_argument("output_mp4", type=Path)
    parser.add_argument("seed", type=int)
    parser.add_argument("dt_s", type=float)
    return parser.parse_args()


REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))
from opengigaflow import viz  # noqa: E402

F_X, F_Y, F_Z, F_HEADING, F_LENGTH, F_WIDTH, F_SPEED = range(7)
I_TYPE, I_VALID, I_ACTIVE, I_REMOVED = 1, 2, 3, 5
T_STATE = 2
VEHICLE, PEDESTRIAN, CYCLIST = 1, 2, 3
TRAFFIC_LIGHT_TYPE = 1
ROAD_LANE, ROAD_LINE, ROAD_EDGE = 0, 1, 2

PAGE_PX = 800
PANEL_PX = 160
MARGIN_LEFT_PX, MARGIN_TOP_PX, MARGIN_RIGHT_PX, MARGIN_BOTTOM_PX = 70, 85, 20, 55
DPI = 100
POINTS_PER_PX = 72.0 / DPI
VIEW_HALF_M = 50.0
VIEW_PAD_M = 15.0
VIDEO_FPS = 10
TRAIL_S = 2.0
# a slot that moves farther than this in one frame was respawned elsewhere
JUMP_M = 10.0
# the sim ignores roads and agents this far above or below an agent (Z_BUFFER)
LEVEL_GAP_M = 4.0
OTHER_LEVEL_ALPHA = 0.25
OTHER_LEVEL_DASH = (0, (3, 3))
KMH_PER_MPS = 3.6

BACKGROUND = "#e6edf5"
AXES = "#f4f8fc"
GRID = "#c3d0e0"
LANE_CENTER = "#a9bdd6"
LANE_BORDER = "#5d7fa6"
ROAD_BORDER = "#d62728"
STOP_LINE = "#e8562a"
EGO = "#1a3d8f"
GOAL = "#ffc107"
PARKED = "#8d6e63"
PEDESTRIAN_COLOR = "#7e57c2"
CYCLIST_COLOR = "#26c6da"
VEHICLE_COLORS = ("#4a90d9", "#5c6bc0", "#3949ab", "#7986cb", "#42a5f5", "#607d8b", "#8e9bd6", "#2e86ab")
LIGHT_COLOR_BY_STATE = {0: "#6b7280", 1: "#d50000", 2: "#f9a825", 3: "#2e7d32", 4: "#6b7280"}
ROAD_PENS = {ROAD_LANE: (LANE_CENTER, 0.6, 0.7), ROAD_LINE: (LANE_BORDER, 1.1, 0.8), ROAD_EDGE: (ROAD_BORDER, 2.0, 0.9)}
MIN_ARROW_M = 2.5
ARROW_HEAD_FRACTION = 0.35
ARROW_HEAD_MAX_PX = 9.0
ARROW_HEAD_HALF_WIDTH = 0.45


def px(width_px):
    return width_px * POINTS_PER_PX


def to_rgb(color):
    return tuple(int(color[i : i + 2], 16) / 255.0 for i in (1, 3, 5))


def agent_colors(agent_i32, subject):
    agent_type, active = agent_i32[:, I_TYPE], agent_i32[:, I_ACTIVE]
    colors = np.array(
        [VEHICLE_COLORS[zlib.crc32(f"slot{slot}".encode()) % len(VEHICLE_COLORS)] for slot in range(len(agent_type))],
        dtype=object,
    )
    colors[(agent_type == VEHICLE) & (active == 0)] = PARKED
    colors[agent_type == PEDESTRIAN] = PEDESTRIAN_COLOR
    colors[agent_type == CYCLIST] = CYCLIST_COLOR
    colors[subject] = EGO
    return colors


def box_corners(x, y, heading, length, width):
    cos_h, sin_h = np.cos(heading)[:, None], np.sin(heading)[:, None]
    along = np.array([0.5, 0.5, -0.5, -0.5])[None] * length[:, None]
    across = np.array([0.5, -0.5, -0.5, 0.5])[None] * width[:, None]
    return np.stack([x[:, None] + along * cos_h - across * sin_h, y[:, None] + along * sin_h + across * cos_h], -1)


def heading_arrows(x, y, heading, length_m, meters_per_px):
    """Shaft segments (N, 2, 2) and head triangles (N, 3, 2) of arrows from (x, y) of length max(length_m, MIN_ARROW_M)."""
    arrow_m = np.maximum(length_m, MIN_ARROW_M)
    unit = np.stack([np.cos(heading), np.sin(heading)], -1)
    side = np.stack([-unit[:, 1], unit[:, 0]], -1)
    tail = np.stack([x, y], -1)
    tip = tail + unit * arrow_m[:, None]
    head_m = np.minimum(ARROW_HEAD_FRACTION * arrow_m, ARROW_HEAD_MAX_PX * meters_per_px)[:, None]
    base = tip - unit * head_m
    shafts = np.stack([tail, base], 1)
    heads = np.stack(
        [tip, base + side * head_m * ARROW_HEAD_HALF_WIDTH, base - side * head_m * ARROW_HEAD_HALF_WIDTH], 1
    )
    return shafts, heads


def render_clip(chunks, replay_name, subject, dt_s, output):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    from matplotlib.collections import LineCollection, PolyCollection

    agent_f32, agent_i32 = chunks["agent_f32"], chunks["agent_i32"]
    alive_all = (agent_i32[:, :, I_VALID] == 1) & (agent_i32[:, :, I_REMOVED] == 0)
    frames = np.flatnonzero(alive_all[:, subject])
    assert len(frames) > 0, f"agent {subject} is never alive in {replay_name}"
    trail_frames = int(TRAIL_S / dt_s)
    page_h = PAGE_PX + PANEL_PX
    plot_w, plot_h = PAGE_PX - MARGIN_LEFT_PX - MARGIN_RIGHT_PX, PAGE_PX - MARGIN_TOP_PX - MARGIN_BOTTOM_PX
    half_x_m = VIEW_HALF_M * plot_w / plot_h
    meters_per_px = 2.0 * VIEW_HALF_M / plot_h
    figure = plt.figure(figsize=(PAGE_PX / DPI, page_h / DPI), facecolor=BACKGROUND)
    axis_map = figure.add_axes(
        [MARGIN_LEFT_PX / PAGE_PX, (PANEL_PX + MARGIN_BOTTOM_PX) / page_h, plot_w / PAGE_PX, plot_h / page_h],
        facecolor=AXES,
    )
    axis_speed = figure.add_axes(
        [MARGIN_LEFT_PX / PAGE_PX, 0.045, plot_w / PAGE_PX, (PANEL_PX - 60) / page_h], facecolor=AXES
    )
    for spine in axis_map.spines.values():
        spine.set_color("black")
    axis_map.tick_params(labelsize=8)
    axis_map.set_xlabel("x [m]", fontsize=8)
    axis_map.set_ylabel("y [m]", fontsize=8)
    points = chunks["road_points"]
    offsets = np.concatenate([[0], np.cumsum(chunks["road_lengths"])])
    path = agent_f32[frames[::VIDEO_FPS], subject, F_X : F_Y + 1]
    near = np.zeros(len(points), dtype=bool)
    for path_x, path_y in path:
        near |= np.hypot(points[:, 0] - path_x, points[:, 1] - path_y) < 2.0 * VIEW_HALF_M
    road_segments, road_mid_z, road_rgb, road_alpha, road_widths = [], [], [], [], []
    for road in np.argsort(chunks["road_types"], kind="stable"):
        start, end = offsets[road], offsets[road + 1]
        if end - start < 2 or not near[start:end].any():
            continue
        color, width_px, alpha = ROAD_PENS[int(chunks["road_types"][road])]
        xy = points[start:end, :2]
        road_segments.extend(np.stack([xy[:-1], xy[1:]], 1))
        road_mid_z.append(0.5 * (points[start : end - 1, 2] + points[start + 1 : end, 2]))
        road_rgb.extend([to_rgb(color)] * (end - start - 1))
        road_alpha.extend([alpha] * (end - start - 1))
        road_widths.extend([px(width_px)] * (end - start - 1))
    road_mid_z = np.concatenate(road_mid_z) if road_mid_z else np.zeros(0)
    road_collection = LineCollection(road_segments, linewidths=road_widths, zorder=2, capstyle="round")
    axis_map.add_collection(road_collection)
    road_other_level = None
    lines = chunks["traffic_stop_lines"]
    is_light = chunks["traffic_types"] == TRAFFIC_LIGHT_TYPE
    line_mid_z = 0.5 * (lines[:, 2] + lines[:, 5])
    line_collection = LineCollection(
        np.stack([lines[:, 0:2], lines[:, 3:5]], 1), linewidths=np.where(is_light, px(2.5), px(1.5)), zorder=5
    )
    axis_map.add_collection(line_collection)
    trail_collection = LineCollection([], linewidths=px(0.9), linestyles=(0, (4, 3)), zorder=6)
    box_collection = PolyCollection([], linewidths=px(1.0), zorder=7)
    shaft_collection = LineCollection([], linewidths=px(1.2), zorder=8)
    head_collection = PolyCollection([], linewidths=0.0, zorder=8)
    ego_box = PolyCollection([], facecolors=[(*to_rgb(EGO), 0.85)], edgecolors=[EGO], linewidths=px(2.0), zorder=10)
    ego_shaft = LineCollection([], colors=[EGO], linewidths=px(1.6), zorder=11)
    ego_head = PolyCollection([], facecolors=[EGO], linewidths=0.0, zorder=11)
    for collection in (
        trail_collection,
        box_collection,
        shaft_collection,
        head_collection,
        ego_box,
        ego_shaft,
        ego_head,
    ):
        axis_map.add_collection(collection)
    (goal_markers,) = axis_map.plot(
        [],
        [],
        linestyle="none",
        marker="*",
        markersize=18 * POINTS_PER_PX * 1.4,
        color=GOAL,
        markeredgecolor="black",
        markeredgewidth=px(1.0),
        zorder=12,
    )
    axis_map.set_aspect("equal")
    axis_map.grid(True, color=GRID, alpha=0.4, linewidth=px(1.0))
    axis_map.set_axisbelow(True)
    axis_map.ticklabel_format(useOffset=False, style="plain")
    title = figure.text(0.5, 1.0 - 22 / page_h, "", ha="center", va="center", fontsize=11)
    readout = figure.text(0.5, 1.0 - 48 / page_h, "", ha="center", va="center", fontsize=10)
    speed = agent_f32[:, subject, F_SPEED]
    seconds = np.arange(len(speed)) * dt_s
    axis_speed.plot(seconds, np.where(alive_all[:, subject], speed, np.nan), color=EGO, linewidth=px(1.8))
    axis_speed.set_xlim(seconds[frames[0]], seconds[frames[-1]])
    axis_speed.set_ylabel("v [m/s]", fontsize=8)
    axis_speed.set_xlabel("t [s]", fontsize=8)
    axis_speed.tick_params(labelsize=7)
    axis_speed.grid(True, color=GRID, alpha=0.4)
    cursor = axis_speed.axvline(0.0, color="black", linewidth=0.8)
    map_name = replay_name.split("__seed_")[0]
    xy_all = agent_f32[:, :, F_X : F_Y + 1].copy()
    xy_all[~alive_all] = np.nan
    jumped = np.zeros(alive_all.shape, dtype=bool)
    jumped[1:] = np.hypot(*(xy_all[1:] - xy_all[:-1]).transpose(2, 0, 1)) > JUMP_M
    heading_all = np.unwrap(agent_f32[:, subject, F_HEADING])
    playback = VIDEO_FPS * dt_s
    writer = FFMpegWriter(fps=VIDEO_FPS, codec="libx264", extra_args=["-pix_fmt", "yuv420p"])
    with writer.saving(figure, str(output), dpi=DPI):
        for frame in frames:
            colors_by_slot = agent_colors(agent_i32[frame], subject)
            follow_x, follow_y = agent_f32[frame, subject, F_X], agent_f32[frame, subject, F_Y]
            axis_map.set_xlim(follow_x - half_x_m, follow_x + half_x_m)
            axis_map.set_ylim(follow_y - VIEW_HALF_M, follow_y + VIEW_HALF_M)
            x_all, y_all = agent_f32[frame, :, F_X], agent_f32[frame, :, F_Y]
            in_view = (
                alive_all[frame]
                & (np.abs(x_all - follow_x) < half_x_m + VIEW_PAD_M)
                & (np.abs(y_all - follow_y) < VIEW_HALF_M + VIEW_PAD_M)
            )
            others = np.flatnonzero(in_view & (np.arange(len(in_view)) != subject))
            subject_z = agent_f32[frame, subject, F_Z]
            other_level = np.abs(agent_f32[frame, others, F_Z] - subject_z) >= LEVEL_GAP_M
            rgbs = [to_rgb(color) for color in colors_by_slot[others]]
            fade = np.where(other_level, OTHER_LEVEL_ALPHA, 1.0)
            level_styles = [OTHER_LEVEL_DASH if other else "solid" for other in other_level]
            road_level = np.abs(road_mid_z - subject_z) >= LEVEL_GAP_M
            if road_other_level is None or not np.array_equal(road_level, road_other_level):
                road_other_level = road_level
                road_collection.set_colors(
                    [
                        (*rgb, alpha * (OTHER_LEVEL_ALPHA if other else 1.0))
                        for rgb, alpha, other in zip(road_rgb, road_alpha, road_level)
                    ]
                )
                road_collection.set_linestyles([OTHER_LEVEL_DASH if other else "solid" for other in road_level])
            heading = agent_f32[frame, others, F_HEADING]
            length, width = agent_f32[frame, others, F_LENGTH], agent_f32[frame, others, F_WIDTH]
            box_collection.set_verts(list(box_corners(x_all[others], y_all[others], heading, length, width)))
            box_collection.set_facecolors([(*rgb, 0.0 if other else 0.55) for rgb, other in zip(rgbs, other_level)])
            box_collection.set_edgecolors([(*rgb, alpha) for rgb, alpha in zip(rgbs, fade)])
            box_collection.set_linestyles(level_styles)
            shafts, heads = heading_arrows(x_all[others], y_all[others], heading, length, meters_per_px)
            shaft_collection.set_segments(list(shafts))
            shaft_collection.set_colors([(*rgb, alpha) for rgb, alpha in zip(rgbs, fade)])
            head_collection.set_verts(list(heads))
            head_collection.set_facecolors([(*rgb, alpha) for rgb, alpha in zip(rgbs, fade)])
            first = max(frame - trail_frames, 0)
            trail = xy_all[first : frame + 1, others].copy()
            trail[jumped[first : frame + 1, others]] = np.nan
            trail_collection.set_segments(list(trail.transpose(1, 0, 2)))
            trail_collection.set_colors([(*rgb, 0.5 * alpha) for rgb, alpha in zip(rgbs, fade)])
            ego_heading = agent_f32[frame, subject : subject + 1, F_HEADING]
            ego_length, ego_width = (
                agent_f32[frame, subject : subject + 1, F_LENGTH],
                agent_f32[frame, subject : subject + 1, F_WIDTH],
            )
            ego_box.set_verts(
                list(box_corners(np.array([follow_x]), np.array([follow_y]), ego_heading, ego_length, ego_width))
            )
            shafts, heads = heading_arrows(
                np.array([follow_x]), np.array([follow_y]), ego_heading, ego_length, meters_per_px
            )
            ego_shaft.set_segments(list(shafts))
            ego_head.set_verts(list(heads))
            line_fade = np.where(np.abs(line_mid_z - subject_z) >= LEVEL_GAP_M, OTHER_LEVEL_ALPHA, 0.9)
            line_collection.set_colors(
                [
                    (*to_rgb(LIGHT_COLOR_BY_STATE[int(state)] if light else STOP_LINE), alpha)
                    for state, light, alpha in zip(chunks["traffic_i16"][frame, :, T_STATE], is_light, line_fade)
                ]
            )
            goals = chunks["goals_f32"][frame, subject].reshape(-1, 2)
            goals = goals[np.any(goals != 0.0, axis=1)]
            goal_markers.set_data(goals[:, 0], goals[:, 1])
            cursor.set_xdata([seconds[frame], seconds[frame]])
            previous, following = max(frame - 1, 0), min(frame + 1, len(speed) - 1)
            accel = (speed[following] - speed[previous]) / ((following - previous) * dt_s)
            yaw_rate = (heading_all[following] - heading_all[previous]) / ((following - previous) * dt_s)
            goal_text = (
                f"  goal_d={np.hypot(goals[0, 0] - follow_x, goals[0, 1] - follow_y):.1f} m" if len(goals) else ""
            )
            title.set_text(
                f"{map_name[:40]}  agent {subject}  {ego_length[0]:.1f}x{ego_width[0]:.1f} m  t={seconds[frame]:.1f} s (x{playback:g} playback)"
            )
            readout.set_text(
                f"v={speed[frame]:.1f} m/s ({speed[frame] * KMH_PER_MPS:.0f} km/h)  a={accel:+.2f} m/s²  yawrate={np.degrees(yaw_rate):+.1f}°/s{goal_text}"
            )
            writer.grab_frame()
    plt.close(figure)


def main():
    import matplotlib

    matplotlib.use("Agg")
    args = parse_args()
    _, chunks = viz.read_replay_zlib(str(args.replay_path))
    agent_i32 = chunks["agent_i32"]
    policy_vehicles = np.flatnonzero((agent_i32[0, :, I_TYPE] == VEHICLE) & (agent_i32[0, :, I_ACTIVE] == 1))
    assert len(policy_vehicles) > 0, f"no policy vehicle in {args.replay_path}"
    subject = int(np.random.default_rng(args.seed).choice(policy_vehicles))
    args.output_mp4.parent.mkdir(parents=True, exist_ok=True)
    render_clip(chunks, args.replay_path.name, subject, args.dt_s, args.output_mp4)
    print(args.output_mp4, f"agent {subject}", flush=True)


if __name__ == "__main__":
    main()
