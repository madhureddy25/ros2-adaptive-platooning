#!/usr/bin/env python3
"""
lab_gui.py - operator window for the rover lab (replaces p4_estop_gui.py for P5-P9; the E-stop packet is identical).

    python laptop/lab_gui.py

  * E-STOP ALL (or the SPACE bar anywhere in the window) - 8x UDP burst, exactly as p4_estop_gui.py; per-rover E-stop.
  * Heartbeat ARMED - the rovers stop (OPERATOR_LINK_LOST) within 1 s if this window / laptop / Wi-Fi goes away.
  * STOP ALL - controlled stop (the leader brakes to rest, followers follow).
  * Live status of R1-R3 (phase, safety state + reason, CACC/ACC/BLEND, link band, time gap, speed, LiDAR gap,
    predecessor age, battery).
  * Plan runner - pick a plan (P5 ... P9, T-tests), select a run, read its SETUP line, press Launch: the run is started
    over SSH exactly like `orchestrator.py plan`, logs are copied to lab_logs/, the result is shown below.
"""
from __future__ import annotations

import io
import os
import queue
import sys
import threading
import tkinter as tk
from tkinter import ttk

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import campaigns as CP  # noqa: E402
import orchestrator as OR  # noqa: E402

COLS = ("phase", "state", "reason", "mode", "band", "h", "v", "gap", "pred_age", "batt")


class _Tee(io.TextIOBase):
    def __init__(self, q):
        self.q = q

    def write(self, s):
        if s:
            self.q.put(s)
        return len(s)


class LabGUI:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.cfg = OR.load_cfg()
        self.op = OR.Operator(self.cfg)
        self.q: "queue.Queue[str]" = queue.Queue()
        self.runs = []
        self.busy = False
        root.title("PLATOON-X lab operator")
        top = ttk.Frame(root, padding=6)
        top.pack(fill="x")
        b = tk.Button(top, text="E-STOP ALL  (space)", bg="#c00000", fg="white", font=("Arial", 18, "bold"),
                      command=self.estop_all, height=2, width=20)
        b.pack(side="left", padx=4)
        for r in self.cfg["rovers"]:
            tk.Button(top, text=f"E-stop {r}", bg="#e06060", command=lambda r=r: self.op.estop([r])).pack(
                side="left", padx=2)
        self.hb = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="Heartbeat ARMED", variable=self.hb, command=self.toggle_hb).pack(side="left", padx=12)
        ttk.Button(top, text="STOP ALL (controlled)", command=lambda: self.op.send(dict(type="STOP", target="ALL"))
                   ).pack(side="left", padx=4)
        self.op.hb_on = True
        self.tree = ttk.Treeview(root, columns=COLS, height=3)
        self.tree.heading("#0", text="rover")
        self.tree.column("#0", width=50)
        for c in COLS:
            self.tree.heading(c, text=c)
            self.tree.column(c, width=170 if c == "reason" else 70, anchor="center")
        for r in self.cfg["rovers"]:
            self.tree.insert("", "end", iid=r, text=r, values=["-"] * len(COLS))
        self.tree.pack(fill="x", padx=6)
        pf = ttk.Frame(root, padding=6)
        pf.pack(fill="x")
        ttk.Label(pf, text="plan").pack(side="left")
        self.plan = ttk.Combobox(pf, values=CP.PLANS, width=8, state="readonly")
        self.plan.set("P5")
        self.plan.pack(side="left", padx=4)
        ttk.Label(pf, text="seeds").pack(side="left")
        self.seeds = ttk.Entry(pf, width=8)
        self.seeds.insert(0, "1-5")
        self.seeds.pack(side="left", padx=4)
        ttk.Label(pf, text="rovers (solo plans)").pack(side="left")
        self.rovers = ttk.Entry(pf, width=10)
        self.rovers.insert(0, "R1,R2,R3")
        self.rovers.pack(side="left", padx=4)
        ttk.Button(pf, text="Load plan", command=self.load_plan).pack(side="left", padx=4)
        ttk.Button(pf, text="Launch selected run", command=self.launch).pack(side="left", padx=4)
        mid = ttk.Frame(root, padding=6)
        mid.pack(fill="both", expand=True)
        self.lb = tk.Listbox(mid, width=34, height=18)
        self.lb.pack(side="left", fill="y")
        self.lb.bind("<<ListboxSelect>>", self.show_note)
        right = ttk.Frame(mid)
        right.pack(side="left", fill="both", expand=True, padx=6)
        self.note = ttk.Label(right, text="", wraplength=700, foreground="#003399", font=("Arial", 11, "bold"))
        self.note.pack(fill="x")
        self.out = tk.Text(right, height=20, font=("Consolas", 9))
        self.out.pack(fill="both", expand=True)
        root.bind_all("<space>", lambda e: self.estop_all())
        sys.stdout = _Tee(self.q)
        self.tick()

    def estop_all(self) -> None:
        self.op.estop()
        self.q.put("\n*** E-STOP ALL sent ***\n")

    def toggle_hb(self) -> None:
        self.op.hb_on = self.hb.get()

    def load_plan(self) -> None:
        try:
            self.runs = CP.plan(self.plan.get(), seeds=OR.parse_seeds(self.seeds.get()),
                                rovers=[r.strip() for r in self.rovers.get().split(",") if r.strip()],
                                distance=self.cfg.get("distance"))
        except Exception as e:
            self.q.put(f"plan error: {e}\n")
            return
        self.lb.delete(0, "end")
        for r in self.runs:
            self.lb.insert("end", r.run_id)
        if self.runs:
            self.lb.selection_set(0)
            self.show_note()

    def show_note(self, *_):
        sel = self.lb.curselection()
        if sel:
            r = self.runs[sel[0]]
            self.note.config(text=f"SETUP: {r.note}   rovers {','.join(r.rovers)}")

    def launch(self) -> None:
        sel = self.lb.curselection()
        if not sel or self.busy:
            return
        run = self.runs[sel[0]]
        self.busy = True

        def work():
            try:
                OR.run_one(self.cfg, self.op, run, yes=True)
            except Exception as e:
                print(f"ERROR {e!r}")
            finally:
                self.busy = False
                self.op.hb_on = self.hb.get()
                nxt = sel[0] + 1
                if nxt < len(self.runs):
                    self.root.after(0, lambda: (self.lb.selection_clear(0, "end"), self.lb.selection_set(nxt),
                                                self.lb.see(nxt), self.show_note()))
        threading.Thread(target=work, daemon=True).start()

    def tick(self) -> None:
        for r in self.cfg["rovers"]:
            s = self.op.status.get(r)
            if s:
                vals = [s.get("phase"), s.get("state"), str(s.get("reason", ""))[:40], s.get("mode"), s.get("band"),
                        s.get("h"), s.get("v"), s.get("gap"), s.get("pred_age"), s.get("batt")]
                self.tree.item(r, values=[("" if v is None else v) for v in vals])
        try:
            while True:
                self.out.insert("end", self.q.get_nowait())
                self.out.see("end")
        except queue.Empty:
            pass
        self.root.after(200, self.tick)


def main() -> None:
    root = tk.Tk()
    LabGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
