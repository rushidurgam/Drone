"""Live risk-map window: fire/smoke heat-map, buildings, no-fly zones, planned route and drone."""
from __future__ import annotations

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.lines import Line2D

RISK_CMAP = LinearSegmentedColormap.from_list("risk", ["#FFFFFF", "#FDE3C8", "#F5A15B", "#D9622B", "#8B1E1E"])
NAVY = "#1F4E9C"


class LiveView:
    def __init__(self, world, title="Emergency Route Finder", every=1, save_path=None):
        self.w = world
        self.every = every
        self.k = 0
        self.save_path = save_path
        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(7.5, 7.5))
        try:
            self.fig.canvas.manager.set_window_title(title)
        except Exception:
            pass
        self.img = self.ax.imshow(np.zeros((world.n, world.n)), cmap=RISK_CMAP, vmin=0, vmax=1, origin="lower")
        obst = np.ma.masked_where(~world.blocked, world.blocked)
        self.ax.imshow(obst, cmap=LinearSegmentedColormap.from_list("o", ["#4A4A4A", "#4A4A4A"]), origin="lower")
        for r in world.rects:
            if r.kind == "nfz":
                self.ax.add_patch(plt.Rectangle((r.c0 - 0.5, r.r0 - 0.5), r.c1 - r.c0, r.r1 - r.r0,
                                                fill=False, hatch="///", ec="#222222", lw=1.2))
        s, g = world.start, world.goal
        self.ax.plot(s[1], s[0], "o", color="black", ms=9)
        self.ax.text(s[1] + 1, s[0] - 2, "Base", fontweight="bold")
        self.ax.plot(g[1], g[0], "*", color="black", ms=16)
        self.ax.text(g[1] - 6, g[0] + 1.5, "Victims", fontweight="bold")
        (self.route_line,) = self.ax.plot([], [], "-", color=NAVY, lw=2.5, label="current planned route")
        # path flown, coloured by the risk at the drone's position AT THE MOMENT it was there
        self.trail_cmap = LinearSegmentedColormap.from_list("exposure", ["#1E8C45", "#E0A800", "#C0392B"])
        self.trail_line = LineCollection([], cmap=self.trail_cmap, norm=plt.Normalize(0, 1), linewidths=3.5, zorder=4)
        self.ax.add_collection(self.trail_line)
        (self.drone_dot,) = self.ax.plot([], [], "o", color=NAVY, mec="white", mew=2, ms=11)
        self.info = self.ax.text(0.01, 0.99, "", transform=self.ax.transAxes, va="top", fontsize=10,
                                 bbox=dict(fc="white", ec="#999999", alpha=0.9))
        self.ax.legend(handles=[Line2D([], [], color=NAVY, lw=2.5, label="current planned route"),
                                Line2D([], [], color="#1E8C45", lw=3.5, label="path flown: green = safe when flown"),
                                Line2D([], [], color="#E0A800", lw=3.5, label="path flown: amber = smoke when flown")],
                       loc="lower right", fontsize=9, framealpha=0.9)
        self.ax.set_xticks([])
        self.ax.set_yticks([])
        self.ax.set_title("Live risk map  (white = safe, dark red = fire;  grey = collapsed, hatched = no-fly)", fontsize=10)
        cb = self.fig.colorbar(self.img, ax=self.ax, fraction=0.04, pad=0.02)
        cb.set_label("Risk R(x)")
        self.fig.tight_layout()
        plt.show(block=False)

    def update(self, t, R, route, idx, trail, replans, drone, final=None, risks=None):
        self.k += 1
        if final is None and self.k % self.every:
            return
        self.img.set_data(R)
        rc = [self.w.local_to_cell(p) for p in trail]
        if rc:
            pts = np.array([[p[1], p[0]] for p in rc])
            if len(pts) > 1:
                self.trail_line.set_segments(np.stack([pts[:-1], pts[1:]], axis=1))
                if risks is not None and len(risks) >= len(pts):
                    self.trail_line.set_array(np.asarray(risks[1:len(pts)], dtype=float))
            self.drone_dot.set_data([rc[-1][1]], [rc[-1][0]])
        rest = ([rc[-1]] if rc else []) + list(route[idx:])
        self.route_line.set_data([p[1] for p in rest], [p[0] for p in rest])
        mode = "GUIDED" if getattr(drone, "guided", True) else "AUTO"
        txt = f"t = {t:5.1f} s   re-plans: {replans}   mode: {mode}"
        if final is not None:
            txt += f"\n{final.reason.upper()}  |  flight {final.flight_time_s:.0f} s  |  mission value M = {final.mission_score:.2f}"
            txt += f"\nhighest risk the drone met: {final.peak_risk:.2f}  (fire core = 1.0)"
            txt += "\nthe fire kept spreading after the drone had passed"
        self.info.set_text(txt)
        self.fig.canvas.draw_idle()
        plt.pause(0.001)
        if final is not None and self.save_path:
            self.fig.savefig(self.save_path, dpi=150, bbox_inches="tight")

    def hold(self):
        plt.ioff()
        plt.show()


def headless():
    matplotlib.use("Agg")
