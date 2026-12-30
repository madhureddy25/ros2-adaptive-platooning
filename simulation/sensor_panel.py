#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sensor_panel.py - live "Sensor & V2V telemetry" pop-up window for the PLATOON-X Chrono scenarios.

The scenario starts this file as a separate process (scene_dress.TelemetryLink) and streams one JSON
line per rendered frame on stdin. The panel runs its own window loop, so dragging/resizing it never
stalls the physics, and closing it never stops the simulation.

Layout (dark theme):
  * status banner   NORMAL (green) / WARNING (amber) / CRITICAL (red) + sim time; the window pops to the
                    front when the status turns CRITICAL (e.g. a V2V blackout)
  * sensor table    one column per vehicle: LiDAR return vs Chrono ground truth, alpha-beta tracker,
                    V2V information age + link band, time gap, speed, acceleration, commanded accel,
                    envelope limit ... (whatever rows the scenario sends)
  * strip charts    last ~20 s of the configured series (e.g. true vs LiDAR gap, info age with the
                    WARNING / CRITICAL / fallback thresholds, speeds)

Message protocol (one JSON object per line):
  {"type":"config", "title":..., "subtitle":..., "window":20, "footnote":...,
   "charts":[{"title":..,"unit":..,"series":[[key,label,colour,"line"|"dots"],..],
              "hlines":[[value,colour,label],..], "ymin":0, "ymax_min":600}, ..]}
  {"type":"data", "t":31.2, "status":"...", "level":"ok|warn|crit",
   "table":{"columns":["LEADER","F1","F2"], "rows":[[label,[text,level],[text,level],..],..]},
   "series":{key:value,..}, "flags":{"shade":true}}
  {"type":"end"}

Also used OFF-SCREEN by make_mp4.py (render_panel_frames) to put the same panel next to each frame of
a recorded / ray-traced video. Needs only matplotlib (+ Tk for the live window, standard on Windows).
"""
import io
import json
import math
import queue
import sys
import threading
from collections import deque

BG = "#0d1520"
CARD = "#142131"
FG = "#e8eef6"
DIM = "#8ea3ba"
GRID = "#24364b"
LEVEL_FG = {"ok": "#46e08a", "warn": "#ffbe2e", "crit": "#ff6156", "info": "#6ec1ff", "": FG, None: FG}
BANNER_BG = {"ok": "#123f2a", "warn": "#5c4300", "crit": "#6e1616", "": "#1b2a3c", None: "#1b2a3c"}
MAX_ROWS = 18
MAX_COLS = 4


class PanelFigure:
    """Builds the panel on a given matplotlib Figure and updates it from pushed messages."""

    def __init__(self, config, fig, scale=1.0):
        from matplotlib.patches import FancyBboxPatch
        self.cfg = config or {}
        self.fig = fig
        self.s = float(scale)
        self.window = float(self.cfg.get("window", 20.0))
        self.charts = self.cfg.get("charts", [])[:3]
        self.hist = {}                       # key -> deque[(t, value)]
        self.shade = deque(maxlen=4000)      # (t, flag)
        self.last = None
        self.finished = False
        fig.patch.set_facecolor(BG)
        n = len(self.charts)
        hr = [0.62, 3.9] + [1.55] * n + [0.22]
        gs = fig.add_gridspec(len(hr), 1, height_ratios=hr, left=0.03, right=0.97, top=0.985, bottom=0.02,
                              hspace=0.42)
        fs = lambda v: v * self.s            # noqa: E731  (font scaling)
        # ---- banner
        self.ax_b = fig.add_subplot(gs[0])
        self.ax_b.set_axis_off()
        self.ax_b.set_xlim(0, 1)
        self.ax_b.set_ylim(0, 1)
        self.banner = FancyBboxPatch((0.0, 0.05), 1.0, 0.9, boxstyle="round,pad=0.0,rounding_size=0.08",
                                     transform=self.ax_b.transAxes, fc=BANNER_BG[""], ec="none")
        self.ax_b.add_patch(self.banner)
        self.t_title = self.ax_b.text(0.03, 0.70, self.cfg.get("title", "PLATOON-X telemetry"), color=FG,
                                      fontsize=fs(9.5), fontweight="bold", va="center", ha="left")
        self.t_status = self.ax_b.text(0.03, 0.30, "waiting for data ...", color=FG, fontsize=fs(9.0),
                                       va="center", ha="left")
        self.t_time = self.ax_b.text(0.97, 0.70, "", color=FG, fontsize=fs(10.5), fontweight="bold",
                                     va="center", ha="right", family="monospace")
        self.t_sub = self.ax_b.text(0.97, 0.30, self.cfg.get("subtitle", ""), color=DIM, fontsize=fs(7.0),
                                    va="center", ha="right")
        # ---- sensor table
        self.ax_t = fig.add_subplot(gs[1])
        self.ax_t.set_axis_off()
        self.ax_t.set_xlim(0, 1)
        self.ax_t.set_ylim(0, 1)
        self.ax_t.add_patch(FancyBboxPatch((0, 0), 1, 1, boxstyle="round,pad=0.0,rounding_size=0.02",
                                           transform=self.ax_t.transAxes, fc=CARD, ec="none"))
        self.col_x = [0.03, 0.40, 0.60, 0.80]
        self.head = [self.ax_t.text(0, 0.955, "", color=DIM, fontsize=fs(8.2), fontweight="bold",
                                    va="center", ha="left") for _ in range(MAX_COLS)]
        self.cells = []
        for r in range(MAX_ROWS):
            row = []
            for c in range(MAX_COLS + 1):
                row.append(self.ax_t.text(0, 0, "", color=FG, fontsize=fs(7.6 if c else 7.4), va="center",
                                          ha="left", family="monospace" if c else None))
            self.cells.append(row)
        # ---- strip charts
        self.axes = []
        self.lines = []
        self.spans = []
        for i, ch in enumerate(self.charts):
            ax = fig.add_subplot(gs[2 + i])
            pos = ax.get_position()                     # room for y ticks (left) and threshold labels (right)
            ax.set_position([0.12, pos.y0, 0.76, pos.height])
            ax.set_facecolor(CARD)
            for sp in ax.spines.values():
                sp.set_color(GRID)
            ax.tick_params(colors=DIM, labelsize=fs(6.5), length=2)
            ax.grid(True, color=GRID, lw=0.6)
            ax.set_title("%s  [%s]" % (ch.get("title", ""), ch.get("unit", "")), color=FG, fontsize=fs(7.6),
                         loc="left", pad=fs(3))
            ls = []
            for key, label, col, style in ch.get("series", []):
                if style == "dots":
                    (ln,) = ax.plot([], [], ls="none", marker="o", ms=fs(1.6), color=col, label=label, alpha=0.9)
                else:
                    (ln,) = ax.plot([], [], lw=fs(1.3), color=col, label=label)
                ls.append((key, ln))
            for val, col, lab in ch.get("hlines", []):
                ax.axhline(val, color=col, lw=fs(0.8), ls="--", alpha=0.85)
                ax.text(1.0, val, " " + lab, color=col, fontsize=fs(5.8), va="center", ha="left",
                        transform=ax.get_yaxis_transform(), clip_on=False)
            leg = ax.legend(loc="upper left", fontsize=fs(6.0), ncol=4, frameon=False, labelcolor=DIM,
                            handlelength=1.2, columnspacing=0.8, borderaxespad=0.2)
            if leg is not None:
                for txt in leg.get_texts():
                    txt.set_color(DIM)
            self.axes.append(ax)
            self.lines.append(ls)
            self.spans.append([])
        self.ax_f = fig.add_subplot(gs[-1])
        self.ax_f.set_axis_off()
        self.ax_f.text(0.0, 0.5, self.cfg.get("footnote", ""), color=DIM, fontsize=fs(5.8), va="center",
                       ha="left", transform=self.ax_f.transAxes)

    # ----------------------------------------------------------------------------------
    def push(self, msg):
        t = float(msg.get("t", 0.0))
        for k, v in (msg.get("series") or {}).items():
            d = self.hist.get(k)
            if d is None:
                d = self.hist[k] = deque(maxlen=6000)
            d.append((t, float("nan") if v is None else float(v)))
        self.shade.append((t, bool((msg.get("flags") or {}).get("shade", False))))
        self.last = msg

    def set_finished(self):
        self.finished = True

    def render(self):
        m = self.last
        if m is None:
            return
        t = float(m.get("t", 0.0))
        lvl = m.get("level", "")
        self.banner.set_facecolor(BANNER_BG.get(lvl, BANNER_BG[""]))
        self.t_status.set_text(("SIMULATION FINISHED  |  " if self.finished else "") + str(m.get("status", "")))
        self.t_status.set_color(LEVEL_FG.get(lvl, FG) if lvl in ("warn", "crit") else FG)
        self.t_time.set_text("t = %6.2f s" % t)
        # ---- table
        tab = m.get("table") or {}
        cols = (tab.get("columns") or [])[:MAX_COLS - 1]
        rows = (tab.get("rows") or [])[:MAX_ROWS]
        ncol = len(cols)
        xs = [0.03] + [0.40 + i * (0.57 / max(1, ncol)) for i in range(ncol)]
        for c in range(MAX_COLS):
            h = self.head[c]
            if c == 0:
                h.set_text("SIGNAL")
                h.set_x(xs[0])
            elif c - 1 < ncol:
                h.set_text(str(cols[c - 1]))
                h.set_x(xs[c])
            else:
                h.set_text("")
        top, bottom = 0.90, 0.03
        dy = (top - bottom) / max(1, len(rows)) if rows else 0.05
        dy = min(dy, 0.075)
        for r in range(MAX_ROWS):
            for c in range(MAX_COLS + 1):
                cell = self.cells[r][c]
                if r < len(rows) and c <= ncol:
                    y = top - (r + 0.5) * dy
                    item = rows[r][c] if c < len(rows[r]) else ""
                    if c == 0:
                        cell.set_text(str(item))
                        cell.set_color(DIM)
                        cell.set_position((xs[0], y))
                    else:
                        txt, lv = (item if isinstance(item, (list, tuple)) else (item, ""))
                        cell.set_text(str(txt))
                        cell.set_color(LEVEL_FG.get(lv, FG))
                        cell.set_position((xs[c], y))
                else:
                    cell.set_text("")
        # ---- charts
        t0 = t - self.window
        sh = [(tt, f) for (tt, f) in self.shade if tt >= t0]
        intervals = []
        start = None
        for tt, f in sh:
            if f and start is None:
                start = tt
            elif not f and start is not None:
                intervals.append((start, tt))
                start = None
        if start is not None:
            intervals.append((start, t))
        for i, ch in enumerate(self.charts):
            ax = self.axes[i]
            lo, hi = math.inf, -math.inf
            for key, ln in self.lines[i]:
                d = self.hist.get(key)
                if not d:
                    ln.set_data([], [])
                    continue
                xs_ = [p[0] for p in d if p[0] >= t0]
                ys_ = [p[1] for p in d if p[0] >= t0]
                ln.set_data(xs_, ys_)
                for v in ys_:
                    if v == v:
                        lo = min(lo, v)
                        hi = max(hi, v)
            for sp in self.spans[i]:
                sp.remove()
            self.spans[i] = [ax.axvspan(a, b, color="#ff3b30", alpha=0.13, lw=0) for (a, b) in intervals]
            ax.set_xlim(t0, max(t, t0 + 1e-3))
            if lo <= hi:
                ymin = ch.get("ymin", lo - 0.08 * max(1e-3, hi - lo) - 0.2)
                ymax = max(hi + 0.10 * max(1e-3, hi - lo) + 0.2, ch.get("ymax_min", -math.inf))
                if "ymax_cap" in ch:
                    ymax = min(ymax, ch["ymax_cap"])
                if ymax <= ymin:
                    ymax = ymin + 1.0
                ax.set_ylim(ymin, ymax)


# --------------------------------------------------------------------------------------
def render_panel_frames(config, messages, width, height):
    """Off-screen: yield one PIL image (width x height) per message, cumulative history."""
    import matplotlib
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from PIL import Image
    dpi = 100.0
    fig = Figure(figsize=(width / dpi, height / dpi), dpi=dpi)
    canvas = FigureCanvasAgg(fig)
    panel = PanelFigure(config, fig, scale=height / 900.0)
    del matplotlib
    for msg in messages:
        if msg is not None:
            panel.push(msg)
            panel.render()
        canvas.draw()
        buf = canvas.buffer_rgba()
        yield Image.frombuffer("RGBA", canvas.get_width_height(), bytes(buf), "raw", "RGBA", 0, 1).convert("RGB")


# --------------------------------------------------------------------------------------
def _reader(q):
    stream = io.TextIOWrapper(sys.stdin.buffer, encoding="utf-8", errors="replace")
    for line in stream:
        line = line.strip()
        if not line:
            continue
        try:
            q.put(json.loads(line))
        except Exception:
            pass
    q.put({"type": "end"})


def _pick_backend():
    """TkAgg (standard on Windows), else Qt, else Agg (headless: process the stream, no window)."""
    import matplotlib
    try:
        import tkinter  # noqa: F401
        matplotlib.use("TkAgg", force=True)
        return "TkAgg"
    except Exception:
        pass
    for be in ("QtAgg", "Qt5Agg"):
        try:
            matplotlib.use(be, force=True)
            import matplotlib.pyplot as plt
            plt.close(plt.figure())
            return be
        except Exception:
            continue
    matplotlib.use("Agg", force=True)
    return "Agg"


def main():
    try:                                    # Ctrl+C in the console is meant for the simulation: the panel
        import signal                       # ignores it and closes when the simulation ends its stream
        signal.signal(signal.SIGINT, signal.SIG_IGN)
    except Exception:
        pass
    backend = _pick_backend()
    import matplotlib.pyplot as plt
    q = queue.Queue()
    threading.Thread(target=_reader, args=(q,), daemon=True).start()
    cfg = None
    pending = []
    while cfg is None:
        try:
            m = q.get(timeout=60.0)
        except queue.Empty:
            return 0
        if m.get("type") == "config":
            cfg = m
        elif m.get("type") == "end":
            return 0
        else:
            pending.append(m)
    plt.rcParams["toolbar"] = "None"
    fig = plt.figure(figsize=(5.4, 8.6), dpi=100)
    try:
        fig.canvas.manager.set_window_title("PLATOON-X  |  Sensor & V2V telemetry")
    except Exception:
        pass
    win = None
    try:                                    # Tk: right edge of the screen, always on top (pop-up style)
        win = fig.canvas.manager.window
        sw = win.winfo_screenwidth()
        win.wm_geometry("+%d+%d" % (max(0, sw - 560), 30))
        win.attributes("-topmost", True)
    except Exception:
        win = None
    panel = PanelFigure(cfg, fig, scale=1.0)
    for m in pending:
        if m.get("type") == "data":
            panel.push(m)
    if backend == "Agg":                      # no display available: consume the stream, then exit
        n = 0
        while True:
            m = q.get()
            if m.get("type") == "data":
                panel.push(m)
                n += 1
                if n % 25 == 0:
                    panel.render()
                    fig.canvas.draw()
            elif m.get("type") == "end":
                panel.render()
                fig.canvas.draw()
                print("[panel] headless: %d messages processed (no display)" % n)
                return 0
    plt.show(block=False)
    last_level = None
    dirty = True
    while plt.fignum_exists(fig.number):
        try:
            while True:
                m = q.get_nowait()
                typ = m.get("type")
                if typ == "data":
                    panel.push(m)
                    dirty = True
                elif typ == "end":
                    panel.set_finished()
                    dirty = True
        except queue.Empty:
            pass
        if dirty and panel.last is not None:
            panel.render()
            lvl = panel.last.get("level")
            if lvl == "crit" and last_level != "crit" and win is not None:
                try:                         # pop the panel to the front when things turn CRITICAL
                    win.deiconify()
                    win.lift()
                except Exception:
                    pass
            last_level = lvl
            fig.canvas.draw_idle()
            dirty = False
        plt.pause(0.08)
    return 0


if __name__ == "__main__":
    try:
        rc = main()
    except Exception as e:                    # never leave a traceback storm in the simulation console
        print("[panel] stopped:", e)
        rc = 1
    sys.stdout.flush()
    import os
    os._exit(rc or 0)                         # skip interpreter shutdown (reader thread may block on stdin)
