#!/usr/bin/env python3
"""
campaign_gui.py - one window for the controller campaign (plan P9NL by default): no terminal needed.

    python laptop/campaign_gui.py

  1. E-STOP ALL (SPACE anywhere), per-rover E-stop, heartbeat, controlled STOP, live status of R1-R3.
  2. Campaign table: every run (round-robin: all strategies for seed 1, then seed 2, ...), its status and results.
  3. PRE-CHECK (no motion): R2/R3 LiDAR gap to the rover ahead (0.75-1.05 m, aim 0.90), R1 path clear >= 4 m,
     last known batteries. It tells you which rover to move and by how much.
  4. RUN SELECTED / RUN NEXT: asks you to confirm the floor, runs the selected run exactly like
     `orchestrator.py plan ...`, then analyses it, writes it to PLATOON-X_RESULTS_LOG.md and updates the table.
  5. VARIATION panel: mean +- 95 % CI per (strategy, condition) and the extra-runs verdict (seed_check rule).

Do not run orchestrator.py or lab_gui.py at the same time (they use the same status port, UDP 5010).

2026-12-07: works for every plan, not only P9NL. Run states know the plan's expectations (an expected STOP of P8 / T10
is "AS EXPECTED"; a controller STOP is a result; a start-gate failure or an operator / hardware stop is INVALID and is
offered again). "Select NEXT pending" skips finished runs and, above seed 3, the cells whose variation verdict is OK or
ALL STOPPED - so with seeds 1-5 it offers exactly the extra seeds the rule asks for. The counterbalanced battery order
now applies to the arms of every plan (P6: the four arms rotate per seed); P9NL keeps its order. Solo / bench plans do
not need the platoon pre-check.
"""
from __future__ import annotations

import io
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import campaign_tools as CT  # noqa: E402
import campaigns as CP  # noqa: E402
import orchestrator as OR  # noqa: E402

LIVE_COLS = ("phase", "state", "reason", "mode", "band", "h", "v", "gap", "pred_age", "batt")
RUN_COLS = ("status", "R2 RMS", "R3 RMS", "R2 min", "R3 min", "batt min")
VAR_COLS = ("cond", "n", "R2 mean", "R2 +-CI", "R3 mean", "R3 +-CI", "verdict", "CI overlaps (same cond)")
PRECHECK_VALID_S = 600
CLOCK_RETRY_S = 30          # retry the R1 clock sync after a failure
CLOCK_RESYNC_S = 600        # re-sync the R1 clock every 10 min (drift)
COLOURS = {"ok": "#d9f2d9", "bad": "#f8d0d0", "warn": "#fff1c2", "none": "#ffffff"}
# 2026-12-10: P9NL is closed (n = 5, 2026-12-09); the window opens on P6 (thesis 2x2), seeds 1-3 as the P9NL rule.
DEFAULT_PLAN = "ELECT"         # 2026-12-21: Group B done (49/49); Group C scenarios 1/5/6 (election: drop, cascade, flap x 3 seeds = 9 runs)
DEFAULT_SEEDS = {"P9NLX": "4-5", "P9NL": "1-5", "P6": "1-3", "T10": "1", "F1": "1-3", "W2": "1-3", "T2": "1", "T1": "1",
                 "P5": "1-3", "T5N": "1-5", "P8": "1-5", "P7": "1-3", "T8": "1-3", "T6": "1-5"}       # seeds box per plan (P9NLX ignores it: its runs are fixed)
STATS_PLAN = {"P9NLX": ("P9NL", list(range(1, 11)))}   # variation panel: pool the extra seeds with seeds 1-3


class _Tee(io.TextIOBase):
    def __init__(self, q: "queue.Queue[str]") -> None:
        self.q = q

    def write(self, s: str) -> int:
        if s:
            self.q.put(s)
        return len(s)


def strategy_position(strategy: str, seed: int) -> int:
    """Counterbalanced order inside a seed round (P9NL strategies); kept for old scripts - the GUI uses
    campaigns.ordered(), which gives the same order for P9NL and also orders the arms of every other plan."""
    return CP.arm_position(strategy, seed, CP.STRATEGIES) if strategy in CP.STRATEGIES else 99


def _fmt(x, nd: int = 3) -> str:
    return f"{x:.{nd}f}" if isinstance(x, (int, float)) else ""


class CampaignGUI:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.cfg = OR.load_cfg()
        self.logs = self.cfg["logs_dir"]
        self.op = OR.Operator(self.cfg)
        self.op.hb_on = True
        self.q: "queue.Queue[str]" = queue.Queue()
        self.ui_q: "queue.Queue" = queue.Queue()        # callables from worker threads, run in tick()
        self.runs: list = []
        self.busy = False
        self.checks: list[CT.Check] = []
        self.check_time = 0.0
        self.live_batt: dict[str, float | None] = {}     # read from the ESP32 now; cleared after a run
        root.title("PLATOON-X controller campaign")
        root.geometry("1500x930")
        self._build_top()
        self._build_live()
        self._build_controls()
        self._build_middle()
        root.bind_all("<space>", lambda e: self.estop_all())
        sys.stdout = _Tee(self.q)
        self.load_plan()
        self.read_batteries()
        self.tick()

    # ------------------------------------------------------------------ layout
    def _build_top(self) -> None:
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        tk.Button(top, takefocus=0, text="E-STOP ALL  (SPACE)", bg="#c00000", fg="white", font=("Arial", 18, "bold"),
                  command=self.estop_all, height=2, width=20).pack(side="left", padx=4)
        for r in self.cfg["rovers"]:
            tk.Button(top, takefocus=0, text=f"E-stop {r}", bg="#e06060", fg="white",
                      command=lambda r=r: self.op.estop([r])).pack(side="left", padx=2)
        self.hb = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, takefocus=0, text="Heartbeat ARMED", variable=self.hb,
                        command=lambda: setattr(self.op, "hb_on", self.hb.get())).pack(side="left", padx=12)
        ttk.Button(top, takefocus=0, text="STOP ALL (controlled)",
                   command=lambda: self.op.send(dict(type="STOP", target="ALL"))).pack(side="left", padx=4)
        # batteries get their own row so a long reading never squeezes the R1 clock (2026-12-17)
        batt_row = ttk.Frame(self.root, padding=(6, 0))
        batt_row.pack(fill="x")
        self.batt = ttk.Label(batt_row, text="batteries: -", font=("Arial", 11, "bold"))
        self.batt.pack(side="right", padx=8)
        # R1 clock = the clock of every log row (`t`). Film this for ~1 s at the start of each video.
        self.r1_offset: float | None = None
        self.clock = tk.Label(top, text="R1 clock: syncing ...", font=("Consolas", 20, "bold"), fg="#111827",
                              bg="#fde68a", padx=8)
        self.clock.pack(side="right", padx=8)
        self.clock.bind("<Button-1>", lambda e: self.start_clock_sync())     # click = sync now
        self._clock_syncing = False
        self.start_clock_sync()

    def _build_live(self) -> None:
        self.live = ttk.Treeview(self.root, columns=LIVE_COLS, height=3)
        self.live.heading("#0", text="rover")
        self.live.column("#0", width=50)
        for c in LIVE_COLS:
            self.live.heading(c, text=c)
            self.live.column(c, width=220 if c == "reason" else 80, anchor="center")
        for r in self.cfg["rovers"]:
            self.live.insert("", "end", iid=r, text=r, values=["-"] * len(LIVE_COLS))
        self.live.pack(fill="x", padx=6)

    def _build_controls(self) -> None:
        f = ttk.Frame(self.root, padding=6)
        f.pack(fill="x")
        ttk.Label(f, text="plan").pack(side="left")
        self.plan = ttk.Combobox(f, values=CP.PLANS, width=7, state="readonly")
        self.plan.set(DEFAULT_PLAN)
        self.plan.pack(side="left", padx=3)
        self.plan.bind("<<ComboboxSelected>>", lambda e: self._plan_changed())
        ttk.Label(f, text="seeds").pack(side="left")
        self.seeds = ttk.Entry(f, width=6)
        self.seeds.insert(0, DEFAULT_SEEDS.get(DEFAULT_PLAN, "1-3"))
        self.seeds.pack(side="left", padx=3)
        ttk.Button(f, takefocus=0, text="Load / refresh", command=self.load_plan).pack(side="left", padx=4)
        tk.Button(f, takefocus=0, text="1. PRE-CHECK (no motion)", bg="#2563eb", fg="white", font=("Arial", 11, "bold"),
                  command=self.precheck).pack(side="left", padx=8)
        tk.Button(f, takefocus=0, text="2. RUN SELECTED", bg="#059669", fg="white", font=("Arial", 11, "bold"),
                  command=self.run_selected).pack(side="left", padx=4)
        tk.Button(f, takefocus=0, text="Select NEXT pending", command=self.select_next).pack(side="left", padx=4)
        self.override = tk.BooleanVar(value=False)
        ttk.Checkbutton(f, takefocus=0, text="allow run without a passed pre-check", variable=self.override).pack(
            side="left", padx=10)
        ttk.Button(f, takefocus=0, text="Variation check", command=self.refresh_variation).pack(side="left", padx=4)
        ttk.Button(f, takefocus=0, text="Read batteries (live)", command=self.read_batteries).pack(side="left", padx=4)
        self.progress = ttk.Label(f, text="", font=("Arial", 11, "bold"), foreground="#003399")
        self.progress.pack(side="left", padx=10)

    def _build_middle(self) -> None:
        mid = ttk.Frame(self.root, padding=6)
        mid.pack(fill="both", expand=True)
        left = ttk.Frame(mid)
        left.pack(side="left", fill="y")
        self.table = ttk.Treeview(left, columns=RUN_COLS, height=26)
        self.table.heading("#0", text="run")
        self.table.column("#0", width=230)
        for c in RUN_COLS:
            self.table.heading(c, text=c)
            self.table.column(c, width=78, anchor="center")
        for tag, col in (("DONE", COLOURS["ok"]), ("AS EXPECTED", COLOURS["ok"]), ("STOP", COLOURS["warn"]),
                         ("CHECK", COLOURS["warn"]), ("INVALID", COLOURS["bad"]), ("INCOMPLETE", COLOURS["bad"]),
                         ("PROBLEM", COLOURS["bad"]), ("", COLOURS["none"])):
            self.table.tag_configure(tag or "pending", background=col)
        self.table.pack(side="left", fill="y")
        self.table.bind("<<TreeviewSelect>>", self.show_setup)
        sb = ttk.Scrollbar(left, orient="vertical", command=self.table.yview)
        sb.pack(side="left", fill="y")
        self.table.configure(yscrollcommand=sb.set)

        right = ttk.Frame(mid)
        right.pack(side="left", fill="both", expand=True, padx=8)
        self.setup = ttk.Label(right, text="", wraplength=640, foreground="#003399", font=("Arial", 11, "bold"))
        self.setup.pack(fill="x")
        pc = ttk.LabelFrame(right, text="Pre-check (rovers on their marks, nobody in the lane)", padding=4)
        pc.pack(fill="x", pady=4)
        self.pc_labels = {}
        for r in ("R1", "R2", "R3"):
            lab = tk.Label(pc, text=f"{r}: not checked", anchor="w", bg=COLOURS["none"], font=("Consolas", 10))
            lab.pack(fill="x", pady=1)
            self.pc_labels[r] = lab
        vf = ttk.LabelFrame(right, text="Variation per (strategy, condition): V2V/odometry RMS gap error, "
                                        "95 % CI; rule: CI <= 1 cm and <= 25 % of mean", padding=4)
        vf.pack(fill="x", pady=4)
        self.var = ttk.Treeview(vf, columns=VAR_COLS, height=7)
        self.var.heading("#0", text="strategy")
        self.var.column("#0", width=90)
        for c in VAR_COLS:
            self.var.heading(c, text=c)
            self.var.column(c, width={"verdict": 100, "CI overlaps (same cond)": 230}.get(c, 70), anchor="center")
        for tag, col in (("OK", COLOURS["ok"]), ("ADD SEEDS", COLOURS["bad"]), ("NEED", COLOURS["warn"])):
            self.var.tag_configure(tag, background=col)
        self.var.pack(fill="x")
        self.out = tk.Text(right, height=14, font=("Consolas", 9))
        self.out.pack(fill="both", expand=True, pady=4)

    # ------------------------------------------------------------------ actions
    def estop_all(self) -> None:
        self.op.estop()
        self.q.put("\n*** E-STOP ALL sent ***\n")

    def load_plan(self) -> None:
        try:
            runs = CP.plan(self.plan.get(), seeds=OR.parse_seeds(self.seeds.get().replace(" ", "")), distance=self.cfg.get("distance"))
        except Exception as e:  # noqa: BLE001
            self.q.put(f"plan error: {e}\n")
            return
        self.runs = CP.ordered(runs)          # seed rounds; counterbalanced arm order (P9NL: unchanged order)
        self.refresh_table()
        self.refresh_variation()

    def _plan_changed(self) -> None:
        self.seeds.delete(0, "end")
        self.seeds.insert(0, DEFAULT_SEEDS.get(self.plan.get(), "1-3"))
        self.load_plan()

    def stats_runs(self) -> list:
        """Runs whose cells the variation panel shows: for P9NLX the whole P9NL (seeds 1-3 + the extra seeds)."""
        name, seeds = STATS_PLAN.get(self.plan.get(), (None, None))
        if name is None:
            return list(self.runs)
        return CP.plan(name, seeds=seeds, distance=self.cfg.get("distance"))

    def refresh_table(self) -> None:
        sel = self.table.selection()
        self.table.delete(*self.table.get_children())
        finished = 0
        for run in self.runs:
            st = CT.run_state(self.logs, run)
            finished += st in CT.FINISHED
            vals = [st or "pending", "", "", "", "", ""]
            if st and len(run.rovers) > 1:
                met = CT.run_metrics(self.logs, run.run_id)
                if met:
                    g, s = met["gap"], met["summaries"]
                    batts = [v.get("battery_end_v") for v in s.values() if v.get("battery_end_v")]
                    vals = [st, _fmt(g["R2"]["v2v_odo"].get("rms")), _fmt(g["R3"]["v2v_odo"].get("rms")),
                            _fmt(g["R2"]["v2v_odo"].get("min_gap")), _fmt(g["R3"]["v2v_odo"].get("min_gap")),
                            _fmt(min(batts), 2) if batts else ""]
            self.table.insert("", "end", iid=run.run_id, text=run.run_id, values=vals, tags=(st or "pending",))
        if sel and self.table.exists(sel[0]):
            self.table.selection_set(sel[0])
        self.progress.config(text=f"{self.plan.get()}: {finished} / {len(self.runs)} runs done")
        self.update_batteries()

    def batteries(self) -> tuple[dict[str, float], str]:
        """Live readings if we have them (since the last run), otherwise the values at the end of the last run."""
        live = {r: v for r, v in self.live_batt.items() if v is not None}
        if live:
            return live, "LIVE"
        return CT.last_batteries(self.logs), "end of last run"

    def update_batteries(self) -> None:
        b, src = self.batteries()
        low = min(b.values()) if b else None
        missing = [r for r, v in self.live_batt.items() if v is None]
        txt = f"batteries ({src}): " + "  ".join(f"{r} {v:.2f} V" for r, v in sorted(b.items()))
        if missing:
            txt += f"   ({', '.join(missing)} unreadable)"
        if low is not None and low < CT.BATT_BLOCK:
            txt += "   -> CHARGE NOW"
        elif low is not None and low < CT.BATT_WARN:
            txt += "   -> charge soon"
        self.batt.config(text=txt, foreground="#b00000" if low is not None and low < CT.BATT_WARN else "#006000")

    def read_batteries(self) -> None:
        if self.busy:
            self.q.put("\nbusy (run or pre-check in progress) - read batteries afterwards\n")
            return
        self.batt.config(text="batteries: reading live ...", foreground="#555555")
        threading.Thread(target=lambda: self._apply_batteries(self._read_live()), daemon=True).start()

    def _read_live(self) -> dict[str, float | None]:
        res: dict[str, float | None] = {}
        threads = [threading.Thread(target=lambda r=r: res.__setitem__(r, CT.live_battery(self.cfg, r)))
                   for r in self.cfg["rovers"]]
        for th in threads:
            th.start()
        for th in threads:
            th.join()
        return res

    def _apply_batteries(self, res: dict[str, float | None]) -> None:
        def ui():
            self.live_batt = res
            self.update_batteries()
            readings = "  ".join(f"{r} {v:.2f} V" if v is not None else f"{r} ?" for r, v in sorted(res.items()))
            self.q.put(f"\nlive batteries: {readings}\n")
        self.ui_q.put(ui)

    def refresh_variation(self) -> None:
        runs = self.stats_runs()

        def work():
            rows = CT.cell_stats(self.logs, runs)
            self.ui_q.put(lambda: self._fill_variation(rows))
        threading.Thread(target=work, daemon=True).start()

    def _fill_variation(self, rows: list[dict]) -> None:
        self.var.delete(*self.var.get_children())
        for r in rows:
            tag = "NEED" if r["verdict"].startswith("NEED") else r["verdict"]
            self.var.insert("", "end", text=r["strategy"], tags=(tag,), values=[
                r["cond"], r["n"], _fmt(r["R2_mean"]), _fmt(r["R2_ci"]), _fmt(r["R3_mean"]), _fmt(r["R3_ci"]),
                r["verdict"], ", ".join(r.get("overlaps") or []) or "-"])
        extra = [f"{r['strategy']}/{r['cond']}" for r in rows if r["verdict"].startswith("ADD SEEDS")]
        if self.plan.get() == "P9NLX":
            pass        # the extra seeds ARE this plan; once all 22 are done the panel shows the n = 5 verdicts
        elif extra:
            self.q.put(f"\nVARIATION HIGH -> add seeds 4-5 for: {', '.join(extra)} (set seeds to 1-5, Load)\n")

    def show_setup(self, *_) -> None:
        run = self._selected()
        if run:
            self.setup.config(text=f"{run.run_id}:  SETUP {run.note}")

    def _selected(self):
        sel = self.table.selection()
        return next((r for r in self.runs if sel and r.run_id == sel[0]), None)

    def select_next(self) -> None:
        """Next run that is still needed (not run, or INVALID); above seed 3 only in cells that need more seeds."""
        runs = list(self.runs)

        def work():
            run, skipped = CT.next_needed(self.logs, runs)
            self.ui_q.put(lambda: self._show_next(run, skipped))
        threading.Thread(target=work, daemon=True).start()

    def _show_next(self, run, skipped: dict) -> None:
        for why, ids in skipped.items():
            if ids:
                self.q.put(f"\nskipped ({why}): {len(ids)} run(s), e.g. {', '.join(ids[:4])}\n")
        if run is None:
            self.q.put("\nNothing left to run in this plan / seed range (finished, or cells complete by the rule).\n")
            return
        if self.table.exists(run.run_id):
            self.table.selection_set(run.run_id)
            self.table.see(run.run_id)
            self.show_setup()

    def precheck(self) -> None:
        if self.busy:
            return
        self.busy = True
        for lab in self.pc_labels.values():
            lab.config(text=lab.cget("text").split(":")[0] + ": checking ...", bg=COLOURS["warn"])

        def work():
            res: dict[str, CT.Check] = {}
            threads = [threading.Thread(target=lambda r=r: res.__setitem__(r, CT.check_follower(self.cfg, r)))
                       for r in ("R2", "R3")]
            threads.append(threading.Thread(target=lambda: res.__setitem__("R1", CT.check_leader(self.cfg))))
            batt: dict[str, float | None] = {}
            threads.append(threading.Thread(target=lambda: batt.update(self._read_live())))
            for t in threads:
                t.start()
            for t in threads:
                t.join()
            self._apply_batteries(batt)
            self.ui_q.put(lambda: self._show_checks([res[r] for r in ("R1", "R2", "R3")]))
        threading.Thread(target=work, daemon=True).start()

    def _show_checks(self, checks: list[CT.Check]) -> None:
        self.busy = False
        self.checks, self.check_time = checks, time.time()
        for c in checks:
            self.pc_labels[c.rover].config(text=f"{c.rover}: {'OK  ' if c.ok else 'FAIL'} {c.text}",
                                           bg=COLOURS["ok"] if c.ok else COLOURS["bad"])
        self.q.put("\nPRE-CHECK " + ("PASSED - ready to run\n" if all(c.ok for c in checks) else
                                     "FAILED - fix the red lines, then PRE-CHECK again\n"))

    def run_selected(self) -> None:
        run = self._selected()
        if run is None or self.busy:
            return
        fresh = self.checks and all(c.ok for c in self.checks) and time.time() - self.check_time < PRECHECK_VALID_S
        solo = len(run.rovers) == 1                          # bench / solo plans: the platoon pre-check does not apply
        if not fresh and not solo and not self.override.get():
            messagebox.showwarning("Pre-check needed", "Run PRE-CHECK first (it must pass, and is valid for "
                                   f"{PRECHECK_VALID_S // 60} min), or tick 'allow run without a passed pre-check'.")
            return
        b, src = self.batteries()
        if b and min(b.values()) < CT.BATT_BLOCK and not messagebox.askyesno(
                "Battery low", f"Battery ({src}) {min(b.values()):.2f} V (< {CT.BATT_BLOCK} V; the rovers refuse to "
                               "start below 10.4 V). Charging is recommended.\n\nRun anyway?",
                default=messagebox.NO):
            return
        state = CT.run_state(self.logs, run)
        if state in CT.FINISHED and not messagebox.askyesno(
                "Repeat?", f"{run.run_id} already has a result ({state}). Run it again (the old files go to _prev/)?"
                           + ("\n\nA safety STOP is a result of this controller and link: it is not repeated until "
                              "a run 'succeeds'." if state == "STOP" else ""),
                default=messagebox.NO):
            return
        if not messagebox.askokcancel("Start run", f"{run.run_id}\n\nSETUP: {run.note}\n\n"
                                      "Rovers on their marks?  Lane clear?  Someone on SPACE (E-stop)?\n\nOK = START",
                                      default=messagebox.CANCEL, icon=messagebox.WARNING):
            return
        self.busy = True
        checks = list(self.checks)
        self.checks = []                                    # a new pre-check is needed for the next run
        for lab in self.pc_labels.values():
            lab.config(bg=COLOURS["none"])

        def work():
            try:
                res = OR.run_one(self.cfg, self.op, run, yes=True)
                met = CT.run_metrics(self.logs, run.run_id, refresh=True) if not res.get("skipped") else None
                CT.append_log(CT.log_entry(run.run_id, res, met, checks))
                print(f"\nlogged to {CT.RESULTS_LOG}")
            except Exception as e:  # noqa: BLE001
                print(f"\nERROR {e!r}")
            finally:
                self.busy = False
                self.op.hb_on = self.hb.get()
                self.ui_q.put(self._after_run)
        threading.Thread(target=work, daemon=True).start()

    def _after_run(self) -> None:
        self.live_batt = {}                                 # stale after driving: show end-of-run values again
        self.refresh_table()
        self.refresh_variation()
        self.select_next()

    # ------------------------------------------------------------------ loop
    def start_clock_sync(self) -> None:
        if self._clock_syncing:
            return
        self._clock_syncing = True
        threading.Thread(target=self._sync_r1_clock, daemon=True).start()

    def _sync_r1_clock(self) -> None:
        """offset = R1 wall clock - laptop clock, from up to 5 SSH reads (the one with the shortest round trip).
        Retries every CLOCK_RETRY_S after a failure, re-syncs every CLOCK_RESYNC_S; the label shows the state."""
        best, err = None, None
        for _ in range(5):
            try:
                t0 = time.time()
                out = CT._ssh(self.cfg, "R1", "date +%s.%N")
                t1 = time.time()
                cand = (t1 - t0, float(out.strip()) - (t0 + t1) / 2)
                best = cand if best is None or cand[0] < best[0] else best
            except Exception as e:  # noqa: BLE001 - keep the readings we already have
                err = e
        if best is None:
            self.q.put(f"R1 clock sync failed ({err}); retrying in {CLOCK_RETRY_S} s - or click the clock\n")
            self.ui_q.put(lambda: (self.clock.config(text="R1 clock: sync failed - retrying (click)", bg="#f8d0d0"),
                                   self.root.after(CLOCK_RETRY_S * 1000, self.start_clock_sync)))
        else:
            self.r1_offset = best[1]
            self.q.put(f"R1 clock synced: offset to this laptop {1000 * best[1]:+.0f} ms (SSH round trip "
                       f"{1000 * best[0]:.0f} ms; shown clock good to about +-{500 * best[0]:.0f} ms)\n")
            self.ui_q.put(lambda: (self.clock.config(bg="#fde68a"),
                                   self.root.after(CLOCK_RESYNC_S * 1000, self.start_clock_sync)))
        self._clock_syncing = False

    def tick(self) -> None:
        """UI heartbeat (every 200 ms). 2026-12-09: always reschedules - an error in one update used to stop the
        R1 clock, the live rows and the output panel for good (the window still responded)."""
        try:
            self._tick_once()
        except Exception as e:  # noqa: BLE001 - shown in the output panel, the loop keeps running
            self._tick_errors = getattr(self, "_tick_errors", 0) + 1
            if self._tick_errors <= 5:
                import traceback
                self.out.insert("end", f"\n[GUI update error, continuing] {e!r}\n{traceback.format_exc(limit=3)}\n")
                self.out.see("end")
        finally:
            self.root.after(200, self.tick)

    def _tick_once(self) -> None:
        if self.r1_offset is not None:
            t = time.time() + self.r1_offset
            self.clock.config(text="R1 clock " + time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t * 10) % 10}")
        for r in self.cfg["rovers"]:
            s = self.op.status.get(r)
            if s:
                vals = [s.get(k) for k in ("phase", "state")] + [str(s.get("reason", ""))[:40]] + \
                       [s.get(k) for k in ("mode", "band", "h", "v", "gap", "pred_age", "batt")]
                self.live.item(r, values=[("" if v is None else v) for v in vals])
        try:
            while True:
                self.ui_q.get_nowait()()
        except queue.Empty:
            pass
        try:
            while True:
                self.out.insert("end", self.q.get_nowait())
                self.out.see("end")
        except queue.Empty:
            pass


def main() -> None:
    root = tk.Tk()
    CampaignGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
