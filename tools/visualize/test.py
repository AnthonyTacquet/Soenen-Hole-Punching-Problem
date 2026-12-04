import argparse
import json
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

# Default JSON (the provided toy2 instance) so the script can run standalone
DEFAULT_DATA = {
    "beams": [
        {
            "beam_time": 37000,
            "strokes": [
                {"beam_x": 16125, "hits": [{"hole_id": 2, "punch_id": 0}], "holder_position": {"x": 0, "y": -375}, "press": "PW", "start_time": 0},
                {"beam_x": 16125, "hits": [{"hole_id": 6, "punch_id": 11}], "holder_position": {"x": -1570, "y": -375}, "press": "PWX", "start_time": 0},
                {"beam_x": 16125, "hits": [{"hole_id": 3, "punch_id": 12}], "holder_position": {"x": 0, "y": 375}, "press": "PW", "start_time": 9000},
                {"beam_x": 16125, "hits": [{"hole_id": 7, "punch_id": 23}], "holder_position": {"x": -1570, "y": 375}, "press": "PWX", "start_time": 9000},
                {"beam_x": 20125, "hits": [{"hole_id": 0, "punch_id": 0}], "holder_position": {"x": 0, "y": -375}, "press": "PW", "start_time": 20500},
                {"beam_x": 20125, "hits": [{"hole_id": 4, "punch_id": 11}], "holder_position": {"x": -1570, "y": -375}, "press": "PWX", "start_time": 20500},
                {"beam_x": 20125, "hits": [{"hole_id": 1, "punch_id": 12}], "holder_position": {"x": 0, "y": 375}, "press": "PW", "start_time": 29500},
                {"beam_x": 20125, "hits": [{"hole_id": 5, "punch_id": 23}], "holder_position": {"x": -1570, "y": 375}, "press": "PWX", "start_time": 29500},
            ],
        },
        {
            "beam_time": 39000,
            "strokes": [
                {"beam_x": 17125, "hits": [{"hole_id": 2, "punch_id": 12}], "holder_position": {"x": 0, "y": -625}, "press": "PW", "start_time": 0},
                {"beam_x": 17125, "hits": [{"hole_id": 7, "punch_id": 11}], "holder_position": {"x": -1570, "y": 625}, "press": "PWX", "start_time": 0},
                {"beam_x": 17125, "hits": [{"hole_id": 3, "punch_id": 0}], "holder_position": {"x": 0, "y": 625}, "press": "PW", "start_time": 10000},
                {"beam_x": 17125, "hits": [{"hole_id": 6, "punch_id": 23}], "holder_position": {"x": -1570, "y": -625}, "press": "PWX", "start_time": 10000},
                {"beam_x": 21125, "hits": [{"hole_id": 0, "punch_id": 12}], "holder_position": {"x": 0, "y": -625}, "press": "PW", "start_time": 21500},
                {"beam_x": 21125, "hits": [{"hole_id": 5, "punch_id": 11}], "holder_position": {"x": -1570, "y": 625}, "press": "PWX", "start_time": 21500},
                {"beam_x": 21125, "hits": [{"hole_id": 1, "punch_id": 0}], "holder_position": {"x": 0, "y": 625}, "press": "PW", "start_time": 31500},
                {"beam_x": 21125, "hits": [{"hole_id": 4, "punch_id": 23}], "holder_position": {"x": -1570, "y": -625}, "press": "PWX", "start_time": 31500},
            ],
        },
    ],
    "instance": "toy2",
    "press_configs": [{"press_name": "PW"}, {"press_name": "PWX"}],
    "total_time": 76000,
}

STATE_COLORS = {
    "moving": "#2b8cbe",
    "locked_punching": "#d7301f",
    "locked_during_punch": "#fc8d59",
    "locked_idle": "#969696",
}

STATE_LABELS = {
    "moving": "Moving",
    "locked_punching": "Locked (Punching)",
    "locked_during_punch": "Locked (During Punch)",
    "locked_idle": "Locked (Idle / Not Moving)",
}


def merge_intervals(intervals):
    if not intervals:
        return []
    sorted_iv = sorted(intervals)
    merged = [list(sorted_iv[0])]
    for start, end in sorted_iv[1:]:
        if start <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], end)
        else:
            merged.append([start, end])
    return [(s, e) for s, e in merged]


def subtract_intervals(window, blockers):
    """Return sub-intervals of `window` = (w0, w1) not covered by `blockers`."""
    w0, w1 = window
    free = []
    cur = w0
    for b0, b1 in merge_intervals(blockers):
        if b1 <= cur:
            continue
        if b0 >= w1:
            break
        if b0 > cur:
            free.append((cur, min(b0, w1)))
        cur = max(cur, b1)
        if cur >= w1:
            break
    if cur < w1:
        free.append((cur, w1))
    return free


def infer_punch_duration(data):
    candidates = []
    for beam in data.get("beams", []):
        strokes = beam.get("strokes", [])
        if strokes:
            last_start = max(s["start_time"] for s in strokes)
            diff = beam["beam_time"] - last_start
            if diff > 0:
                candidates.append(diff)
    return min(candidates) if candidates else 7500


def build_beam_timeline(data, beam_idx, punch_duration, feeder_speed, holder_x_speed, holder_y_speed):
    beams = data.get("beams", [])
    if not (0 <= beam_idx < len(beams)):
        raise ValueError(f"Invalid beam index {beam_idx}; available range is 0..{len(beams) - 1}")

    beam = beams[beam_idx]
    beam_time = beam["beam_time"]
    strokes = sorted(beam.get("strokes", []), key=lambda s: (s["start_time"], s["press"]))

    press_names = [p["press_name"] for p in data.get("press_configs", [])]
    for s in strokes:
        if s["press"] not in press_names:
            press_names.append(s["press"])

    resources = ["Feeder"] + press_names
    segments = {r: [] for r in resources}
    trajectories = {
        "Feeder": [],
        **{p: [] for p in press_names},
    }

    all_punches = merge_intervals(
        [(s["start_time"], min(s["start_time"] + punch_duration, beam_time)) for s in strokes]
    )

    # --- 1. Press timelines ---
    for p_name in press_names:
        p_strokes = [s for s in strokes if s["press"] == p_name]
        if not p_strokes:
            segments[p_name].append((0, beam_time, "locked_idle", "No strokes"))
            continue

        cur_t = 0
        first_s = p_strokes[0]
        if first_s["start_time"] > 0:
            for b0, b1 in all_punches:
                if b0 < first_s["start_time"] and b1 > cur_t:
                    if b0 > cur_t:
                        segments[p_name].append((cur_t, b0, "locked_idle", "Waiting"))
                    ov0, ov1 = max(cur_t, b0), min(first_s["start_time"], b1)
                    segments[p_name].append((ov0, ov1, "locked_during_punch", "Other press punching"))
                    cur_t = ov1
            if cur_t < first_s["start_time"]:
                segments[p_name].append((cur_t, first_s["start_time"], "locked_idle", "Waiting"))

        for idx, s in enumerate(p_strokes):
            p_start = s["start_time"]
            p_end = min(p_start + punch_duration, beam_time)
            hx, hy = s["holder_position"]["x"], s["holder_position"]["y"]
            holes = ",".join(str(h["hole_id"]) for h in s.get("hits", []))

            trajectories[p_name].append((p_start, hx, hy))
            trajectories[p_name].append((p_end, hx, hy))
            segments[p_name].append((p_start, p_end, "locked_punching", f"Punch h[{holes}]"))

            if idx + 1 < len(p_strokes):
                nxt = p_strokes[idx + 1]
                gap_end = nxt["start_time"]
                dx = nxt["holder_position"]["x"] - hx
                dy = nxt["holder_position"]["y"] - hy
                move_dur = max(
                    abs(dx) / holder_x_speed if holder_x_speed > 0 else 0,
                    abs(dy) / holder_y_speed if holder_y_speed > 0 else 0,
                )
                move_dur = min(move_dur, max(0, gap_end - p_end))
                move_end = p_end + move_dur

                if move_dur > 0:
                    label_parts = []
                    if dx != 0:
                        label_parts.append(f"Δx={dx:+g}")
                    if dy != 0:
                        label_parts.append(f"Δy={dy:+g}")
                    segments[p_name].append((p_end, move_end, "moving", " ".join(label_parts)))
                    trajectories[p_name].append((move_end, nxt["holder_position"]["x"], nxt["holder_position"]["y"]))

                if move_end < gap_end:
                    rem_start = move_end
                    for b0, b1 in all_punches:
                        if b1 <= rem_start or b0 >= gap_end:
                            continue
                        if b0 > rem_start:
                            segments[p_name].append((rem_start, b0, "locked_idle", "Waiting"))
                        ov0, ov1 = max(rem_start, b0), min(gap_end, b1)
                        segments[p_name].append((ov0, ov1, "locked_during_punch", "Other press punching"))
                        rem_start = ov1
                    if rem_start < gap_end:
                        segments[p_name].append((rem_start, gap_end, "locked_idle", "Waiting"))
            elif p_end < beam_time:
                segments[p_name].append((p_end, beam_time, "locked_idle", "End of beam"))

    # --- 2. Feeder timeline ---
    if not strokes:
        segments["Feeder"].append((0, beam_time, "locked_idle", "No strokes"))
    else:
        for b0, b1 in all_punches:
            segments["Feeder"].append((b0, b1, "locked_during_punch", "Punch active"))

        free_windows = subtract_intervals((0, beam_time), all_punches)

        transitions = []
        prev_x = strokes[0]["beam_x"]
        prev_end = min(strokes[0]["start_time"] + punch_duration, beam_time)
        trajectories["Feeder"].append((strokes[0]["start_time"], prev_x))

        for s in strokes[1:]:
            if s["beam_x"] != prev_x:
                transitions.append((prev_end, s["start_time"], prev_x, s["beam_x"]))
            else:
                trajectories["Feeder"].append((s["start_time"], s["beam_x"]))
            prev_x = s["beam_x"]
            prev_end = max(prev_end, min(s["start_time"] + punch_duration, beam_time))
        trajectories["Feeder"].append((beam_time, prev_x))

        for fw0, fw1 in free_windows:
            cur = fw0
            for t_start, t_end, x0, x1 in transitions:
                if t_end <= cur or t_start >= fw1:
                    continue
                ov0 = max(cur, t_start)
                ov1 = min(fw1, t_end)
                if ov0 > cur:
                    segments["Feeder"].append((cur, ov0, "locked_idle", f"x={x0}"))
                req_dur = abs(x1 - x0) / feeder_speed if feeder_speed > 0 else 0
                move_dur = min(req_dur, ov1 - ov0)
                if move_dur > 0:
                    trajectories["Feeder"].append((ov0, x0))
                    trajectories["Feeder"].append((ov0 + move_dur, x1))
                    segments["Feeder"].append((ov0, ov0 + move_dur, "moving", f"Δx={x1 - x0:+g}"))
                cur = ov0 + move_dur
            if cur < fw1:
                segments["Feeder"].append((cur, fw1, "locked_idle", "Stationary"))

    for r in resources:
        segments[r].sort(key=lambda seg: seg[0])
    for k in trajectories:
        trajectories[k].sort(key=lambda pt: pt[0])

    return resources, segments, trajectories, beam_time


def print_summary(resources, segments, beam_idx, beam_time):
    print(f"\n=== Lock / Move Summary — Beam {beam_idx} (beam_time: {beam_time}) ===")
    for r in resources:
        totals = {k: 0.0 for k in STATE_COLORS}
        for start, end, state, _ in segments[r]:
            totals[state] += end - start
        locked_total = totals["locked_punching"] + totals["locked_during_punch"] + totals["locked_idle"]
        print(
            f"{r:8s} | Moving: {totals['moving']:7.0f} ({100*totals['moving']/beam_time:5.1f}%) | "
            f"Locked Total: {locked_total:7.0f} ({100*locked_total/beam_time:5.1f}%) "
            f"[Punching: {totals['locked_punching']:.0f}, "
            f"During Punch: {totals['locked_during_punch']:.0f}, "
            f"Idle: {totals['locked_idle']:.0f}]"
        )


def visualize(data, beam_idx, punch_duration, feeder_speed, holder_x_speed, holder_y_speed, out_path=None, no_show=False):
    resources, segments, trajectories, beam_time = build_beam_timeline(
        data, beam_idx, punch_duration, feeder_speed, holder_x_speed, holder_y_speed
    )
    print_summary(resources, segments, beam_idx, beam_time)

    fig, (ax_gantt, ax_pos) = plt.subplots(
        2, 1, figsize=(14, 8), sharex=True, gridspec_kw={"height_ratios": [1.5, 1.0]}
    )
    fig.suptitle(
        f"Press & Feeder Lock Timeline — Instance '{data.get('instance', 'unknown')}' | "
        f"Beam {beam_idx} (beam_time={beam_time}, punch_duration={punch_duration})",
        fontsize=13,
        fontweight="bold",
    )

    # --- Panel 1: Gantt Chart ---
    y_positions = list(range(len(resources)))[::-1]
    bar_height = 0.62

    for y_pos, res in zip(y_positions, resources):
        for start, end, state, note in segments[res]:
            dur = end - start
            if dur <= 0:
                continue
            ax_gantt.broken_barh(
                [(start, dur)],
                (y_pos - bar_height / 2, bar_height),
                facecolors=STATE_COLORS[state],
                edgecolors="white",
                linewidth=0.8,
            )
            if dur >= beam_time * 0.035 and note:
                ax_gantt.text(
                    start + dur / 2,
                    y_pos,
                    note,
                    ha="center",
                    va="center",
                    fontsize=8,
                    color="white" if state in ("moving", "locked_punching") else "black",
                    fontweight="bold" if state == "locked_punching" else "normal",
                )

    ax_gantt.set_yticks(y_positions)
    ax_gantt.set_yticklabels(resources, fontsize=10, fontweight="bold")
    ax_gantt.set_ylim(-0.6, len(resources) - 0.3)
    ax_gantt.set_ylabel("Component")
    ax_gantt.grid(axis="x", linestyle=":", alpha=0.5)

    legend_handles = [Patch(facecolor=STATE_COLORS[k], edgecolor="white", label=STATE_LABELS[k]) for k in STATE_COLORS]
    ax_gantt.legend(handles=legend_handles, loc="upper right", ncol=4, fontsize=8.5, frameon=True)

    # --- Panel 2: Axis Positions ---
    ax_pos_y = ax_pos.twinx()

    feeder_pts = trajectories["Feeder"]
    if feeder_pts:
        f_t, f_x = zip(*feeder_pts)
        l1 = ax_pos.plot(f_t, f_x, color="#1f78b4", linewidth=2.0, marker="o", markersize=3.5, label="Feeder beam_x")
    else:
        l1 = []

    press_colors = ["#6a3d9a", "#33a02c", "#b15928"]
    press_lines = []
    for idx, p_name in enumerate([r for r in resources if r != "Feeder"]):
        pts = trajectories[p_name]
        if pts:
            pt, _, py = zip(*pts)
            c = press_colors[idx % len(press_colors)]
            press_lines += ax_pos_y.plot(
                pt, py, color=c, linewidth=1.8, linestyle="-" if idx == 0 else "--", marker="s", markersize=3.5, label=f"{p_name} holder_y"
            )

    ax_pos.set_xlabel("Time")
    ax_pos.set_ylabel("Feeder beam_x", color="#1f78b4", fontweight="bold")
    ax_pos_y.set_ylabel("Press holder_y", fontweight="bold")
    ax_pos.set_xlim(0, beam_time)
    ax_pos.grid(axis="both", linestyle=":", alpha=0.5)

    all_lines = l1 + press_lines
    ax_pos.legend(all_lines, [l.get_label() for l in all_lines], loc="upper left", fontsize=8.5, frameon=True)
    ax_pos.set_title("Axis Positions (Flat segments = Stationary / Locked)", fontsize=10)

    plt.tight_layout()
    if out_path:
        plt.savefig(out_path, dpi=150, bbox_inches="tight")
        print(f"Saved visualization to: {out_path}")
    if not no_show:
        plt.show()


def main():
    parser = argparse.ArgumentParser(description="Visualize press and feeder lock timeline for a single beam.")
    parser.add_argument("json_file", nargs="?", help="Path to schedule JSON (uses embedded toy2 JSON if omitted)")
    parser.add_argument("--beam", type=int, default=0, help="0-based index of the beam to plot (default: 0)")
    parser.add_argument("--punch-duration", type=float, default=None, help="Punch duration (auto-inferred if omitted)")
    parser.add_argument("--feeder-speed", type=float, default=1.0, help="Feeder x speed in units/time (default: 1.0)")
    parser.add_argument("--holder-x-speed", type=float, default=0.5, help="Holder x speed in units/time (default: 0.5)")
    parser.add_argument("--holder-y-speed", type=float, default=0.5, help="Holder y speed in units/time (default: 0.5)")
    parser.add_argument("--out", type=str, default=None, help="Optional output image path (e.g., beam0.png)")
    parser.add_argument("--no-show", action="store_true", help="Do not open interactive window")
    args = parser.parse_args()

    data = json.loads(Path(args.json_file).read_text()) if args.json_file else DEFAULT_DATA
    punch_duration = args.punch_duration if args.punch_duration is not None else infer_punch_duration(data)

    visualize(
        data,
        beam_idx=args.beam,
        punch_duration=punch_duration,
        feeder_speed=args.feeder_speed,
        holder_x_speed=args.holder_x_speed,
        holder_y_speed=args.holder_y_speed,
        out_path=args.out,
        no_show=args.no_show,
    )


if __name__ == "__main__":
    main()