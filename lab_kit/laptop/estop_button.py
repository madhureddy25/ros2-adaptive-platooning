"""
estop_button.py - stand-alone EMERGENCY STOP window for PLATOON-X (no other dependencies).

Sends the same packet as gui/p4_estop_gui.py: {"type": "ESTOP", "target": "ALL"|"R1"|..., "ts_ns": ...}
to UDP 5005 of every rover, 8 times. It never binds the status port (UDP 5010), so it can run at the
same time as `orchestrator.py plan ...`.

    python laptop/estop_button.py          SPACE / ESC / big red button = stop all rovers
"""
from __future__ import annotations

import json
import os
import socket
import time
import tkinter as tk

HERE = os.path.dirname(os.path.abspath(__file__))
ESTOP_PORT = 5005
REPEATS = 8
DEFAULT_ROVERS = {"R1": "172.17.80.170", "R2": "172.17.80.126", "R3": "172.17.80.171"}


def load_rovers() -> dict[str, str]:
    try:
        with open(os.path.join(HERE, "lab_config.json"), encoding="utf-8") as fh:
            return dict(json.load(fh).get("rovers") or DEFAULT_ROVERS)
    except (OSError, ValueError):
        return dict(DEFAULT_ROVERS)


class EStopApp:
    def __init__(self, root: tk.Tk, rovers: dict[str, str]) -> None:
        self.root, self.rovers = root, rovers
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        root.title("PLATOON-X E-STOP")
        root.geometry("460x300")
        root.configure(bg="#111827")
        root.attributes("-topmost", True)
        tk.Button(root, text="EMERGENCY STOP ALL\n[SPACE / ESC]", font=("Segoe UI", 18, "bold"),
                  fg="white", bg="#dc2626", activebackground="#991b1b", bd=4, height=3, width=22,
                  command=lambda: self.estop("ALL")).pack(pady=(18, 8))
        row = tk.Frame(root, bg="#111827")
        row.pack()
        for rid in rovers:
            tk.Button(row, text=f"STOP {rid}", font=("Segoe UI", 10, "bold"), fg="white", bg="#b45309",
                      width=9, command=lambda r=rid: self.estop(r)).pack(side=tk.LEFT, padx=5)
        self.status = tk.Label(root, text="ARMED - keep this window focused", font=("Segoe UI", 11),
                               fg="#34d399", bg="#111827")
        self.status.pack(pady=12)
        root.bind("<space>", lambda _e: self.estop("ALL"))
        root.bind("<Escape>", lambda _e: self.estop("ALL"))

    def estop(self, target: str) -> None:
        ips = list(self.rovers.values()) if target == "ALL" else [self.rovers[target]]
        payload = json.dumps({"type": "ESTOP", "target": target, "ts_ns": time.monotonic_ns()}).encode()
        sent, errors = 0, 0
        for _ in range(REPEATS):
            for ip in ips:
                try:
                    self.sock.sendto(payload, (ip, ESTOP_PORT))
                    sent += 1
                except OSError:
                    errors += 1
            time.sleep(0.005)
        colour = "#f87171" if errors == 0 else "#fbbf24"
        self.status.config(text=f"E-STOP SENT -> {target} at {time.strftime('%H:%M:%S')} "
                                f"({sent} pkts, {errors} errors)", fg=colour)


def main() -> None:
    root = tk.Tk()
    EStopApp(root, load_rovers())
    root.mainloop()


if __name__ == "__main__":
    main()
