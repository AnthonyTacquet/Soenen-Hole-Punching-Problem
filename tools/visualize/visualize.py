#!/usr/bin/env python3
"""Visualizer for the hole punching problem.

usage:
    python3 visualize.py [instance.json] [solution.json]
    python3 visualize.py inst.json sol.json --beam 1 --step 3 --save frame.png   (no window)

Without arguments file dialogs open (needs tkinter), or you are asked on the console.
Requires: matplotlib  (pip install matplotlib)

Controls
    left / right   previous / next stop         slider "stop"
    up / down      previous / next beam         slider "beam"
    space          play / pause                 buttons "Open instance" / "Open solution"

What you see
    top      machine view: beam (tan) with holes, both punch holders (blue, dashed = travel
             range of the holder), punches as circles. Holes: grey = still to do,
             green = done, red = punched in this stop. Red punches are the ones stroking.
    middle   the punch layout of each holder (centred holder coordinates), active punches red
    bottom   timeline of the strokes per press, current stop highlighted
A "stop" = all strokes with the same start_time (both presses may stroke simultaneously).
"""
import argparse
import json
import os
import sys
from collections import defaultdict

import matplotlib

if "--save" in sys.argv:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from matplotlib.patches import Circle, Rectangle
from matplotlib.widgets import Button, Slider

PRESS_COLORS = ["#2b6cb0", "#c05621", "#2f855a", "#805ad5"]


# --------------------------------------------------------------------------- data
class Data:
    def __init__(self, inst, sol):
        self.inst, self.sol = inst, sol
        self.presses = inst["presses"]
        L = inst["inter_press_distance"]
        self.base = {p["press_name"]: i * L for i, p in enumerate(self.presses)}
        self.pidx = {p["press_name"]: i for i, p in enumerate(self.presses)}
        self.pspec = {p["press_name"]: p for p in self.presses}
        self.tau = inst["punch_time"]
        self.punches = {c["press_name"]: c["punches"] for c in sol["press_configs"]}
        # stops per beam: strokes grouped by start_time
        self.stops = []
        for b in sol["beams"]:
            g = defaultdict(list)
            for s in b["strokes"]:
                g[s["start_time"]].append(s)
            self.stops.append([g[t] for t in sorted(g)])
        # fixed view limits over the whole solution
        xs_lo, xs_hi = [0], []
        for p in self.presses:
            xs_hi.append(self.base[p["press_name"]] + p["punch_holder_width"] + p["delta_x"] / 2)
        for bi, b in enumerate(inst["beams"]):
            for stop in self.stops[bi] if bi < len(self.stops) else []:
                a = stop[0]["beam_x"]
                xs_lo.append(a - b["beam_length"])
                xs_hi.append(a)
        self.xlim = (min(xs_lo) - 600, max(xs_hi) + 600)
        ymax = max([b["beam_height"] / 2 for b in inst["beams"]] +
                   [p["delta_y"] / 2 + p["punch_holder_height"] / 2 for p in self.presses])
        self.ylim = (-ymax - 300, ymax + 300)

    def holder_center(self, press, stops, k):
        """machine position of the holder centre after stop k (last stroke of that press)"""
        sp = self.pspec[press]
        ox = oy = 0
        for s in stops[: k + 1]:
            for st in s:
                if st["press"] == press:
                    ox, oy = st["holder_position"]["x"], st["holder_position"]["y"]
        return self.base[press] + sp["punch_holder_width"] / 2 + ox, oy


# --------------------------------------------------------------------------- viewer
class Viewer:
    def __init__(self, data=None):
        self.data = data
        self.beam = 0
        self.step = 0
        self.playing = False
        self.fig = plt.figure(figsize=(17, 9.5))
        self.fig.canvas.manager.set_window_title("Hole punching visualizer") if self.fig.canvas.manager else None
        gs = GridSpec(3, 2, figure=self.fig, height_ratios=[3.0, 2.0, 1.5], hspace=0.38, wspace=0.12,
                      left=0.045, right=0.985, top=0.95, bottom=0.17)
        self.ax_m = self.fig.add_subplot(gs[0, :])
        self.ax_h = [self.fig.add_subplot(gs[1, 0]), self.fig.add_subplot(gs[1, 1])]
        self.ax_t = self.fig.add_subplot(gs[2, :])
        ax_b = self.fig.add_axes([0.10, 0.095, 0.30, 0.025])
        ax_s = self.fig.add_axes([0.10, 0.055, 0.30, 0.025])
        self.sl_beam = Slider(ax_b, "beam", 0, 1, valinit=0, valstep=1, valfmt="%d")
        self.sl_step = Slider(ax_s, "stop", 0, 1, valinit=0, valstep=1, valfmt="%d")
        self.sl_beam.on_changed(self._on_beam)
        self.sl_step.on_changed(self._on_step)
        bx = [self.fig.add_axes([0.46 + 0.105 * i, 0.055, 0.1, 0.05]) for i in range(3)]
        self.b_inst = Button(bx[0], "Open instance")
        self.b_sol = Button(bx[1], "Open solution")
        self.b_play = Button(bx[2], "Play / pause")
        self.b_inst.on_clicked(lambda _: self.open_file("instance"))
        self.b_sol.on_clicked(lambda _: self.open_file("solution"))
        self.b_play.on_clicked(lambda _: self.toggle_play())
        self.info = self.fig.text(0.80, 0.045, "", fontsize=8, family="monospace", va="bottom")
        self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        self.timer = self.fig.canvas.new_timer(interval=700)
        self.timer.add_callback(self._tick)
        self.inst_path = self.sol_path = None
        self.inst_json = self.sol_json = None
        self.render()

    # ---- loading
    def load(self, inst_path=None, sol_path=None):
        try:
            if inst_path:
                self.inst_json = json.load(open(inst_path))
                self.inst_path = inst_path
            if sol_path:
                self.sol_json = json.load(open(sol_path))
                self.sol_path = sol_path
            if self.inst_json and self.sol_json:
                self.data = Data(self.inst_json, self.sol_json)
                self.beam = self.step = 0
                self._sync_sliders()
        except Exception as e:  # show problems in the window instead of crashing
            print("error loading file:", e, file=sys.stderr)
            self.data = None
            self.error = str(e)
        self.render()

    def open_file(self, what):
        path = ask_file("Select " + what + " JSON")
        if path:
            self.load(path if what == "instance" else None, path if what == "solution" else None)

    # ---- navigation
    def nsteps(self):
        return len(self.data.stops[self.beam]) if self.data and self.beam < len(self.data.stops) else 0

    def _sync_sliders(self):
        nb = len(self.data.inst["beams"]) if self.data else 1
        self.sl_beam.valmax = max(nb - 1, 1)
        self.sl_beam.ax.set_xlim(0, self.sl_beam.valmax)
        self.sl_step.valmax = max(self.nsteps() - 1, 1)
        self.sl_step.ax.set_xlim(0, self.sl_step.valmax)

    def set_beam(self, b):
        if not self.data:
            return
        b = max(0, min(len(self.data.inst["beams"]) - 1, b))
        self.beam, self.step = b, 0
        self._sync_sliders()
        self.sl_beam.eventson = False
        self.sl_beam.set_val(b)
        self.sl_step.eventson = False
        self.sl_step.set_val(0)
        self.sl_beam.eventson = self.sl_step.eventson = True
        self.render()

    def set_step(self, k):
        n = self.nsteps()
        self.step = max(0, min(n - 1, k)) if n else 0
        self.sl_step.eventson = False
        self.sl_step.set_val(self.step)
        self.sl_step.eventson = True
        self.render()

    def _on_beam(self, v):
        self.set_beam(int(v))

    def _on_step(self, v):
        self.set_step(int(v))

    def _on_key(self, e):
        if e.key == "right":
            self.set_step(self.step + 1)
        elif e.key == "left":
            self.set_step(self.step - 1)
        elif e.key == "up":
            self.set_beam(self.beam - 1)
        elif e.key == "down":
            self.set_beam(self.beam + 1)
        elif e.key == " ":
            self.toggle_play()

    def toggle_play(self):
        self.playing = not self.playing
        (self.timer.start if self.playing else self.timer.stop)()

    def _tick(self):
        if self.step + 1 < self.nsteps():
            self.set_step(self.step + 1)
        elif self.beam + 1 < len(self.data.inst["beams"]):
            self.set_beam(self.beam + 1)
        else:
            self.toggle_play()

    # ---- drawing
    def render(self):
        for ax in [self.ax_m, self.ax_t] + self.ax_h:
            ax.clear()
        d = self.data
        if not d:
            self.ax_m.axis("off")
            self.ax_m.text(0.5, 0.5, "Open an instance and a solution JSON\n(buttons below)", ha="center", va="center", fontsize=16)
            for ax in [self.ax_t] + self.ax_h:
                ax.axis("off")
            self.fig.canvas.draw_idle()
            return
        beam = d.inst["beams"][self.beam]
        stops = d.stops[self.beam]
        k = self.step
        cur = stops[k] if stops else []
        a = cur[0]["beam_x"] if cur else 0
        # hole states
        done, now = set(), {}
        for s in stops[:k]:
            for st in s:
                for h in st["hits"]:
                    done.add(h["hole_id"])
        active = defaultdict(set)                      # press -> punch ids stroking now
        for st in cur:
            for h in st["hits"]:
                now[h["hole_id"]] = (st["press"], h["punch_id"])
                active[st["press"]].add(h["punch_id"])

        # ---- machine view
        ax = self.ax_m
        ax.add_patch(Rectangle((a - beam["beam_length"], -beam["beam_height"] / 2), beam["beam_length"],
                               beam["beam_height"], fc="#e9d8b4", ec="#8a6d3b", lw=1.5, zorder=1))
        for i, h in enumerate(beam["holes"]):
            col = "#e53e3e" if i in now else ("#38a169" if i in done else "#cbd5e0")
            ax.add_patch(Circle((h["x"] + a, h["y"]), h["diameter"] / 2, fc=col, ec="#2d3748", lw=0.8, zorder=3))
            if len(beam["holes"]) <= 60:
                ax.text(h["x"] + a, h["y"] + h["diameter"] / 2 + 80, str(i), fontsize=6, ha="center", color="#4a5568", zorder=4)
        for pi, sp in enumerate(d.presses):
            name = sp["press_name"]
            col = PRESS_COLORS[pi % len(PRESS_COLORS)]
            W, H = sp["punch_holder_width"], sp["punch_holder_height"]
            ax.add_patch(Rectangle((d.base[name] - sp["delta_x"] / 2, -sp["delta_y"] / 2 - H / 2),
                                   W + sp["delta_x"], sp["delta_y"] + H, fill=False, ec=col, ls="--", lw=1, zorder=0))
            cx, cy = d.holder_center(name, stops, k)
            stroking = any(st["press"] == name for st in cur)
            ax.add_patch(Rectangle((cx - W / 2, cy - H / 2), W, H, fc=col, alpha=0.30 if stroking else 0.14,
                                   ec=col, lw=2.2 if stroking else 1.2, zorder=2))
            ax.text(cx - W / 2, cy + H / 2 + 60, name, color=col, fontsize=9, weight="bold", va="bottom")
            for j, p in enumerate(d.punches[name]):
                on = j in active[name]
                ax.add_patch(Circle((cx + p["x"], cy + p["y"]), p["diameter"] / 2, fc="#e53e3e" if on else "white",
                                    ec=col, lw=1.2, zorder=5))
            for j in active[name]:                     # line from punch to the hole it hits
                p = d.punches[name][j]
                for hid, (pn, pj) in now.items():
                    if pn == name and pj == j:
                        h = beam["holes"][hid]
                        ax.plot([cx + p["x"], h["x"] + a], [cy + p["y"], h["y"]], color="#e53e3e", lw=0.8, zorder=4)
        ax.set_xlim(*d.xlim)
        ax.set_ylim(*d.ylim)
        ax.set_aspect("equal", adjustable="box")
        ax.axvline(0, color="#a0aec0", lw=0.5, ls=":")
        ax.set_title(f"{d.inst.get('name', '')}  |  beam {self.beam}: {beam['name']}  |  stop {k + 1}/{len(stops)}  |  "
                     f"beam_x = {a}", fontsize=11)
        ax.tick_params(labelsize=7)

        # ---- holder layouts
        for pi, sp in enumerate(d.presses[:2]):
            name = sp["press_name"]
            col = PRESS_COLORS[pi % len(PRESS_COLORS)]
            axh = self.ax_h[pi]
            W, H = sp["punch_holder_width"], sp["punch_holder_height"]
            axh.add_patch(Rectangle((-W / 2, -H / 2), W, H, fill=False, ec=col, lw=1.5))
            for j, p in enumerate(d.punches[name]):
                on = j in active[name]
                axh.add_patch(Circle((p["x"], p["y"]), p["diameter"] / 2, fc="#e53e3e" if on else "white", ec=col, lw=1.2))
                axh.text(p["x"], p["y"], str(j), fontsize=7, ha="center", va="center", color="white" if on else col)
            axh.set_xlim(-W / 2 - 150, W / 2 + 150)
            axh.set_ylim(-H / 2 - 150, H / 2 + 150)
            axh.set_aspect("equal", adjustable="box")
            axh.set_title(f"{name} punches ({len(d.punches[name])}), W={W} H={H}", fontsize=9, color=col)
            axh.tick_params(labelsize=7)

        # ---- timeline
        axt = self.ax_t
        for pi, sp in enumerate(d.presses):
            col = PRESS_COLORS[pi % len(PRESS_COLORS)]
            for si, s in enumerate(stops):
                for st in s:
                    if st["press"] == sp["press_name"]:
                        hl = si == k
                        axt.barh(pi, d.tau, left=st["start_time"], height=0.6, color=col, alpha=1.0 if hl else 0.45,
                                 ec="black" if hl else col, lw=1.5 if hl else 0.5)
                        axt.text(st["start_time"] + d.tau / 2, pi, str(len(st["hits"])), ha="center", va="center",
                                 color="white", fontsize=7)
        axt.set_yticks(range(len(d.presses)))
        axt.set_yticklabels([p["press_name"] for p in d.presses])
        axt.set_ylim(-0.6, len(d.presses) - 0.4)
        axt.invert_yaxis()
        btime = d.sol["beams"][self.beam].get("beam_time", 0)
        axt.set_xlim(-0.01 * btime, max(btime, 1) * 1.01)
        axt.set_xlabel(f"time (0.1 ms)   -   beam_time {btime}   -   number in bar = holes punched by that stroke", fontsize=8)
        axt.tick_params(labelsize=7)

        # ---- text
        lines = [f"total_time {d.sol.get('total_time')}"]
        for st in cur:
            lines.append(f"{st['press']}: t={st['start_time']} holder=({st['holder_position']['x']},"
                         f"{st['holder_position']['y']}) holes {[h['hole_id'] for h in st['hits']]}")
        self.info.set_text("\n".join(lines))
        self.fig.canvas.draw_idle()


# --------------------------------------------------------------------------- files
def ask_file(title):
    try:
        import tkinter as tk
        from tkinter import filedialog
        root = None
        if tk._default_root is None:
            root = tk.Tk()
            root.withdraw()
        path = filedialog.askopenfilename(title=title, filetypes=[("JSON", "*.json"), ("all files", "*.*")])
        if root:
            root.destroy()
        return path or None
    except Exception:
        try:
            p = input(title + " (path, empty = cancel): ").strip()
            return p or None
        except EOFError:
            return None


def main():
    ap = argparse.ArgumentParser(description="Hole punching visualizer")
    ap.add_argument("instance", nargs="?")
    ap.add_argument("solution", nargs="?")
    ap.add_argument("--beam", type=int, default=0)
    ap.add_argument("--step", type=int, default=0)
    ap.add_argument("--save", help="write a PNG of the selected beam/stop and exit (no window)")
    args = ap.parse_args()

    inst, sol = args.instance, args.solution
    if not args.save:
        inst = inst or ask_file("Select instance JSON")
        sol = sol or ask_file("Select solution JSON")
    v = Viewer()
    v.load(inst, sol)
    if v.data:
        v.set_beam(args.beam)
        v.set_step(args.step)
    if args.save:
        v.fig.savefig(args.save, dpi=110)
        print("saved", args.save)
        return
    plt.show()


if __name__ == "__main__":
    main()
